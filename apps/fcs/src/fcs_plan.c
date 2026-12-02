/**
 * @file fcs_plan.c
 * @brief Path planner of the flight management (see fcs_plan.h).
 *
 * The job is a state machine: each unit of work (one obstacle test, one node of a search, one
 * candidate of an expansion) moves it on, and fcs_plan_step runs units until its operation
 * budget is spent. Every loop is bounded by the route, the obstacle map or the node count.
 * Every constant is in fcs_plan_params.h (and the FMS's in fcs_fms_params.h).
 */
#include <math.h>
#include <string.h>

#include "fcs_plan.h"
#include "azos/azos.h"
#include "fcs_fms.h"

/** Stages of the job. */
enum {
    ST_CHECK = 0,  /**< Waypoints against the obstacle margins. */
    ST_LEG,        /**< Start of a route leg. */
    ST_LEG_END,    /**< Leg planned: add it to the path. */
    ST_FIN_DIRECT, /**< Final: the straight leg to the landing point. */
    ST_FIN_DIR,    /**< Final: one final approach direction. */
    ST_FIN_END,    /**< Final: leg to the final approach point planned. */
    ST_STEEP,      /**< Final: height of the steep approach. */
    ST_STEEP_END,  /**< Final: leg to the steep approach point planned. */
    ST_LJ_DIRECT,  /**< Leg: the straight leg. */
    ST_LJ_A_END,   /**< Leg: path at the leg's altitude found. */
    ST_LJ_B_END,   /**< Leg: path with a climb found. */
    ST_SV_BUILD,   /**< Search: add the vertices of new obstacles as nodes. */
    ST_SV_RESET,   /**< Search: restart. */
    ST_SV_PICK,    /**< Search: next node to expand. */
    ST_SV_EXPAND,  /**< Search: one candidate of the expansion. */
    ST_SV_PATH,    /**< Search: walk the path back. */
    ST_SV_VERIFY,  /**< Search: the path against the obstacles left out. */
    ST_SV_CLIMB,   /**< Search: the climb over the obstacles flown over. */
    ST_TURNS,      /**< Turn type of each point. */
    ST_CRC         /**< CRC of the path. */
};

/** Search node states. */
enum { N_NEW = 0, N_OPEN, N_CLOSED };

/** Search nodes: the leg start, the leg end, then the obstacle vertices. */
enum { NODE_START = 0, NODE_END, NODE_FIRST };

/** No node. */
#define NO_NODE AZOS_U16_MAX

/**
 * @brief Count operations.
 *
 * @llr LLR-FCS-PLN-001 count shall add operations to the plan's count, saturating at the largest
 *      32-bit value.
 * @trace HLR-FCS-144
 */
static void count(fcs_plan_t *p, azos_u32 n)
{
    p->ops = (p->ops > (AZOS_U32_MAX - n)) ? AZOS_U32_MAX : (p->ops + n);
}

/**
 * @brief Bit of an obstacle in a set.
 *
 * @llr LLR-FCS-PLN-002 bit shall return the 32-bit word with only the obstacle's bit set.
 * @trace HLR-FCS-142
 */
static azos_u32 bit(azos_u32 j)
{
    return (azos_u32)1u << j;
}

/**
 * @brief Smaller of two values.
 *
 * @llr LLR-FCS-PLN-003 minf shall return the smaller of two values.
 * @trace HLR-FCS-142
 */
static azos_f32 minf(azos_f32 a, azos_f32 b)
{
    return (a < b) ? a : b;
}

/**
 * @brief Larger of two values.
 *
 * @llr LLR-FCS-PLN-004 maxf shall return the larger of two values.
 * @trace HLR-FCS-142
 */
static azos_f32 maxf(azos_f32 a, azos_f32 b)
{
    return (a > b) ? a : b;
}

/**
 * @brief Obstacles in the map.
 *
 * @llr LLR-FCS-PLN-005 nob shall return the number of obstacles of the map, at most PLN_OBST_MAX.
 * @trace HLR-FCS-142
 */
static azos_u32 nob(const fcs_plan_t *p)
{
    return ((azos_u32)p->map->n < PLN_OBST_MAX) ? (azos_u32)p->map->n : PLN_OBST_MAX;
}

/**
 * @brief Position of a route waypoint.
 *
 * @llr LLR-FCS-PLN-006 wpt_pt shall return the north and east of a route waypoint.
 * @trace HLR-FCS-142
 */
static fcs_pt_t wpt_pt(const fcs_plan_t *p, azos_u32 k)
{
    fcs_pt_t q;
    q.n = p->req.route.wpt[k].n;
    q.e = p->req.route.wpt[k].e;
    return q;
}

/**
 * @brief End the plan with a failure.
 *
 * @llr LLR-FCS-PLN-007 fail shall end a plan that is running with the failed state, the reason
 *      and the route waypoint at fault; a plan already ended shall keep its result.
 * @trace HLR-FCS-143
 */
static void fail(fcs_plan_t *p, fcs_plan_err_t e, azos_u32 bad)
{
    if (p->state == (azos_u8)PLN_BUSY) {
        p->state = (azos_u8)PLN_FAILED;
        p->err = (azos_u8)e;
        p->bad = (azos_u8)bad;
    }
}

/**
 * @brief Level of the leg to a route waypoint.
 *
 * @llr LLR-FCS-PLN-008 level shall return, like the FMS (LLR-FCS-FMS-016), the previous
 *      waypoint's altitude on the leg to the landing point (the landing point's plus FMS_MA_HGT
 *      when it is the only waypoint) and the waypoint's own altitude otherwise.
 * @trace HLR-FCS-142
 */
static azos_f32 level(const fcs_plan_t *p, azos_u32 k)
{
    const hal_route_t *r = &p->req.route;
    azos_f32 l = r->wpt[k].alt;
    if (r->wpt[k].type == (azos_u8)HAL_WPT_LAND) {
        l = (k == 0u) ? (r->wpt[k].alt + FMS_MA_HGT) : r->wpt[k - 1u].alt;
    }
    return l;
}

/**
 * @brief Lowest descent ceiling at a waypoint from the waypoints after it.
 *
 * @llr LLR-FCS-PLN-009 ceil_after shall return the lowest, over the waypoints after the given
 *      one, of their altitude plus FMS_TAN_DESC times the straight route distance to them (for
 *      the landing point its altitude plus fcs_fms_app_height of it), PLN_INF when there is none:
 *      the straight distances make it a lower bound of the FMS's descent ceilings (LLR-FCS-FMS-017).
 * @trace HLR-FCS-142
 */
static azos_f32 ceil_after(const fcs_plan_t *p, azos_u32 k)
{
    const hal_route_t *r = &p->req.route;
    azos_f32 h = PLN_INF;
    azos_f32 d = 0.0f;
    azos_u32 j;
    for (j = k + 1u; j < (azos_u32)r->n; j++) {
        azos_f32 c;
        d = d + fcs_pt_dist(wpt_pt(p, j - 1u), wpt_pt(p, j));
        if (r->wpt[j].type == (azos_u8)HAL_WPT_LAND) {
            c = r->wpt[j].alt + fcs_fms_app_height(d);
        } else {
            c = r->wpt[j].alt + (d * FMS_TAN_DESC);
        }
        h = minf(h, c);
    }
    return h;
}

/**
 * @brief Append a point to the path.
 *
 * @llr LLR-FCS-PLN-010 emit shall append a point (position, altitude, speed, type, flags, route
 *      waypoint and the obstacles relevant to the leg to it) and make it the path's tail; with
 *      PLN_PATH_MAX points already it shall fail the plan (PLN_E_FULL) instead.
 * @trace HLR-FCS-142, HLR-FCS-143
 */
static void emit(fcs_plan_t *p, fcs_pt_t q, azos_f32 alt, azos_f32 spd, azos_u8 type, azos_u8 flags, azos_u32 wpt,
                 azos_u32 rel)
{
    if ((azos_u32)p->n < PLN_PATH_MAX) {
        fcs_plan_pt_t *x = &p->path[p->n];
        x->n = q.n;
        x->e = q.e;
        x->alt = alt;
        x->spd = spd;
        x->type = type;
        x->flags = flags;
        x->wpt = (azos_u8)wpt;
        x->pad = 0u;
        p->rel_pt[p->n] = rel;
        p->n = (azos_u8)(p->n + 1u);
        p->tail = q;
    } else {
        fail(p, PLN_E_FULL, wpt);
    }
}

/**
 * @brief Append a route waypoint to the path.
 *
 * @llr LLR-FCS-PLN-011 emit_wpt shall append the route waypoint with its own altitude, speed and
 *      type.
 * @trace HLR-FCS-142
 */
static void emit_wpt(fcs_plan_t *p, azos_u32 k, azos_u32 rel)
{
    const hal_wpt_t *w = &p->req.route.wpt[k];
    emit(p, wpt_pt(p, k), w->alt, w->spd, w->type, 0u, k, rel);
}

/**
 * @brief Append the inside points of the planned leg.
 *
 * @llr LLR-FCS-PLN-012 emit_leg shall append the points between the start and the end of the
 *      leg's best path, fly-by, at min(leg speed, PLN_AVOID_SPD), flagged PLN_F_AVOID, at the climb
 *      altitude (PLN_F_CLIMB) up to the climb's end and at the leg level after it. The climb's end
 *      (where the last obstacle flown over is left) shall be a point of its own (PLN_F_HOLD) unless
 *      within PLN_TOUCH of an inside point, which then carries PLN_F_HOLD. When the first inside
 *      point is more than PLN_SLOW_D + PLN_PT_MIN from the start and the leg speed above
 *      PLN_AVOID_SPD, a point PLN_SLOW_D before it (PLN_F_SLOW, leg speed) shall come first, unless
 *      the climb ends before it.
 * @trace HLR-FCS-142
 */
static void emit_leg(fcs_plan_t *p)
{
    const fcs_plan_leg_t *l = &p->lj;
    azos_u32 nb = (azos_u32)l->nb;
    azos_u32 last = (nb > 0u) ? (nb - 1u) : 0u;
    azos_f32 slow = minf(l->spd, PLN_AVOID_SPD);
    azos_u32 hold = NO_NODE;
    azos_bool c2 = l->climb;
    fcs_pt_t c2p = l->q[0];
    azos_u32 top_i = 0u;
    azos_u32 s;

    count(p, nb);
    if (l->climb) {
        azos_u32 cs = (azos_u32)l->c2s;
        fcs_pt_t a = l->q[cs];
        fcs_pt_t b = l->q[cs + 1u];
        c2p.n = a.n + (l->c2t * (b.n - a.n));
        c2p.e = a.e + (l->c2t * (b.e - a.e));
        if (((cs + 1u) < last) && (fcs_pt_dist(c2p, b) < PLN_TOUCH)) {
            hold = cs + 1u;
            c2 = false;
        } else if ((cs >= 1u) && (fcs_pt_dist(c2p, a) < PLN_TOUCH)) {
            hold = cs;
            c2 = false;
        } else {
            /* the climb ends between two points */
        }
        top_i = (hold != NO_NODE) ? hold : cs;
    }
    if ((nb > (azos_u32)NODE_FIRST) && (l->spd > PLN_AVOID_SPD) && !(c2 && (l->c2s == 0u))) {
        azos_f32 d = fcs_pt_dist(l->q[0], l->q[1]);
        if (d > (PLN_SLOW_D + PLN_PT_MIN)) {
            fcs_pt_t sp;
            azos_bool up = l->climb;
            sp.n = l->q[1].n - (((l->q[1].n - l->q[0].n) / d) * PLN_SLOW_D);
            sp.e = l->q[1].e - (((l->q[1].e - l->q[0].e) / d) * PLN_SLOW_D);
            emit(p, sp, up ? l->best_h : l->level, l->spd, (azos_u8)HAL_WPT_FLYBY,
                 (azos_u8)(PLN_F_AVOID | PLN_F_SLOW | (up ? PLN_F_CLIMB : 0u)), l->wpt, l->rel_lo);
        }
    }
    for (s = 0u; (s < last) && (s < PLN_PATH_MAX); s++) {
        if (s >= 1u) {
            azos_bool up = l->climb && (s <= top_i);
            azos_u32 fl = PLN_F_AVOID | (up ? PLN_F_CLIMB : 0u) | ((s == hold) ? PLN_F_HOLD : 0u);
            emit(p, l->q[s], up ? l->best_h : l->level, slow, (azos_u8)HAL_WPT_FLYBY, (azos_u8)fl, l->wpt, l->rel_lo);
        }
        if (c2 && (s == (azos_u32)l->c2s)) {
            emit(p, c2p, l->best_h, ((s + 1u) < last) ? slow : l->spd, (azos_u8)HAL_WPT_FLYBY,
                 (azos_u8)(PLN_F_AVOID | PLN_F_CLIMB | PLN_F_HOLD), l->wpt, l->rel_lo);
        }
    }
}

/**
 * @brief Lowest altitude at the end of the leg just planned.
 *
 * @llr LLR-FCS-PLN-013 arrive shall set the lowest altitude at the path's tail to the smallest of
 *      the leg level, the altitude at the leg start plus the climb gradient times the leg's path
 *      length, and the given descent ceiling.
 * @trace HLR-FCS-142
 */
static void arrive(fcs_plan_t *p, azos_f32 ceil)
{
    const fcs_plan_leg_t *l = &p->lj;
    p->z_tail = minf(minf(l->level, l->z_a + (l->best_len * l->grad)), ceil);
}

/**
 * @brief Start planning one leg.
 *
 * @llr LLR-FCS-PLN-014 lj_begin shall plan a leg from the path's tail to the given point with its
 *      level, lowest altitude and route speed, counting on the climb gradient PLN_CLIMB_K times the
 *      FMS climb rate over max(speed, FMS_CLIMB_V), and start with the straight leg.
 * @trace HLR-FCS-142
 */
static void lj_begin(fcs_plan_t *p, fcs_pt_t t, azos_f32 lvl, azos_f32 z_lo, azos_f32 spd, azos_u32 wpt, azos_u8 ret)
{
    fcs_plan_leg_t *l = &p->lj;
    l->a = p->tail;
    l->t = t;
    l->z_a = p->z_tail;
    l->level = lvl;
    l->z_lo = z_lo;
    l->spd = spd;
    l->grad = (PLN_CLIMB_K * p->req.climb) / maxf(spd, FMS_CLIMB_V);
    l->hb = lvl;
    l->cost = PLN_INF;
    l->best_len = 0.0f;
    l->best_h = lvl;
    l->c2t = 0.0f;
    l->rel_lo = 0u;
    l->esc = 0u;
    l->hit = 0u;
    l->c2s = 0u;
    l->nb = 0u;
    l->ret = ret;
    l->wpt = (azos_u8)wpt;
    l->allow_b = true;
    l->climb = false;
    l->ok = false;
    l->full = false;
    p->j = 0u;
    p->st = (azos_u8)ST_LJ_DIRECT;
}

/**
 * @brief Start a search.
 *
 * @llr LLR-FCS-PLN-015 sv_begin shall start a search of the leg with the obstacles flown round, the
 *      obstacles flown over, its altitude and the first obstacles whose vertices are nodes; the
 *      leg start and end shall be nodes 0 and 1.
 * @trace HLR-FCS-142
 */
static void sv_begin(fcs_plan_t *p, azos_u32 rel, azos_u32 band, azos_f32 h, azos_u32 set0, azos_u8 ret)
{
    fcs_plan_sv_t *sv = &p->sv;
    sv->rel = rel;
    sv->band = band;
    sv->h = h;
    sv->set = set0;
    sv->add = set0;
    sv->ret = ret;
    sv->np[0] = p->lj.a;
    sv->np[1] = p->lj.t;
    sv->nn = (azos_u16)NODE_FIRST;
    sv->bo = 0u;
    sv->bv = 0u;
    sv->ok = false;
    sv->crossed = false;
    sv->len = 0.0f;
    p->st = (azos_u8)ST_SV_BUILD;
}

/**
 * @brief Keep the search's path when it is the best of the leg.
 *
 * @llr LLR-FCS-PLN-016 take shall keep the path found as the leg's best when its cost (length,
 *      plus PLN_CLIMB_W per metre of climb above the leg level for a path that flies over
 *      obstacles) is lower than the best so far; a path of more than PLN_PATH_MAX points shall
 *      only be noted.
 * @trace HLR-FCS-142
 */
static void take(fcs_plan_t *p, azos_bool climb)
{
    fcs_plan_sv_t *sv = &p->sv;
    fcs_plan_leg_t *l = &p->lj;
    azos_f32 cost = sv->len + (climb ? (PLN_CLIMB_W * (l->hb - l->level)) : 0.0f);
    azos_u32 i;
    count(p, (azos_u32)sv->m);
    if ((azos_u32)sv->m > PLN_PATH_MAX) {
        l->full = true;
    } else if (cost < l->cost) {
        for (i = 0u; i < (azos_u32)sv->m; i++) {
            l->q[i] = sv->np[sv->seq[i]];
        }
        l->nb = (azos_u8)sv->m;
        l->cost = cost;
        l->best_len = sv->len;
        l->best_h = climb ? l->hb : l->level;
        l->climb = climb;
        l->c2s = sv->c2s;
        l->c2t = sv->c2t;
    } else {
        /* a better path is kept */
    }
}

/**
 * @brief Leg stage: the straight leg.
 *
 * @llr LLR-FCS-PLN-017 For each obstacle whose raised top is above the leg's lowest altitude,
 *      lj_direct shall note it as relevant and, when its margin holds the leg start, as one the
 *      leg may leave across its margin, else test whether the straight leg crosses it. With no
 *      crossing the straight leg shall be the leg's path; otherwise a search at the leg's lowest
 *      altitude shall start from the obstacles crossed.
 * @trace HLR-FCS-142
 */
static void lj_direct(fcs_plan_t *p)
{
    fcs_plan_leg_t *l = &p->lj;
    if ((azos_u32)p->j < nob(p)) {
        const fcs_obst_poly_t *o = &p->map->p[p->j];
        azos_u32 b = bit(p->j);
        if (o->top > l->z_lo) {
            l->rel_lo = l->rel_lo | b;
            if (fcs_obst_inside(o, l->a, &p->ops)) {
                l->esc = l->esc | b;
            } else if (fcs_obst_seg_hits(o, l->a, l->t, &p->ops)) {
                l->hit = l->hit | b;
            } else {
                /* clear */
            }
        }
        p->j = (azos_u8)(p->j + 1u);
    } else if (l->hit == 0u) {
        l->q[0] = l->a;
        l->q[1] = l->t;
        l->nb = (azos_u8)NODE_FIRST;
        l->best_len = fcs_pt_dist(l->a, l->t);
        l->cost = l->best_len;
        l->ok = true;
        p->st = l->ret;
    } else {
        sv_begin(p, l->rel_lo, 0u, l->z_lo, l->hit, (azos_u8)ST_LJ_A_END);
    }
}

/**
 * @brief Leg stage: path at the leg's altitude found (or not).
 *
 * @llr LLR-FCS-PLN-018 lj_a_end shall keep the path found, then set the climb altitude to the
 *      highest of the leg level and the raised tops of the obstacles the straight leg crosses that
 *      are not above max(PLN_ALT_MAX, leg level); when it is above the leg's lowest altitude a
 *      second search shall fly round the obstacles above it and over the others above the lowest
 *      altitude, else the leg shall end.
 * @trace HLR-FCS-142
 */
static void lj_a_end(fcs_plan_t *p)
{
    fcs_plan_leg_t *l = &p->lj;
    azos_f32 cap = maxf(PLN_ALT_MAX, l->level);
    azos_u32 rel_h = 0u;
    azos_u32 j;
    if (p->sv.ok) {
        take(p, false);
    }
    l->hb = l->level;
    for (j = 0u; j < nob(p); j++) {
        azos_f32 top = p->map->p[j].top;
        if (((l->hit & bit(j)) != 0u) && (top <= cap)) {
            l->hb = maxf(l->hb, top);
        }
    }
    for (j = 0u; j < nob(p); j++) {
        if (p->map->p[j].top > l->hb) {
            rel_h = rel_h | bit(j);
        }
    }
    count(p, nob(p));
    if (l->allow_b && (l->hb > l->z_lo)) {
        sv_begin(p, rel_h, l->rel_lo & ~rel_h, l->hb, l->hit & rel_h, (azos_u8)ST_LJ_B_END);
    } else {
        l->ok = l->nb > 0u;
        p->st = l->ret;
    }
}

/**
 * @brief Leg stage: path with a climb found (or not).
 *
 * @llr LLR-FCS-PLN-019 lj_b_end shall keep the climbing path when it costs less, and end the leg.
 * @trace HLR-FCS-142
 */
static void lj_b_end(fcs_plan_t *p)
{
    fcs_plan_leg_t *l = &p->lj;
    if (p->sv.ok) {
        take(p, p->sv.crossed);
    }
    l->ok = l->nb > 0u;
    p->st = l->ret;
}

/**
 * @brief Search stage: add the vertices of new obstacles.
 *
 * @llr LLR-FCS-PLN-020 For each vertex of each obstacle to add, sv_build shall place a node
 *      PLN_NODE_OFS outside it along the bisector of its two edge normals and keep it when it is
 *      inside no obstacle flown round and fewer than PLN_NODES nodes exist; then the search shall
 *      restart.
 * @trace HLR-FCS-142
 */
static void sv_build(fcs_plan_t *p)
{
    fcs_plan_sv_t *sv = &p->sv;
    if (((azos_u32)sv->bo < nob(p)) && ((sv->add & bit(sv->bo)) == 0u)) {
        sv->bo = (azos_u8)(sv->bo + 1u);
        sv->bv = 0u;
    } else if ((azos_u32)sv->bo < nob(p)) {
        const fcs_obst_poly_t *o = &p->map->p[sv->bo];
        azos_u32 v = sv->bv;
        azos_u32 pv = (v + (azos_u32)o->nv - 1u) % (azos_u32)o->nv;
        azos_f32 bn = o->nrm[pv].n + o->nrm[v].n;
        azos_f32 be = o->nrm[pv].e + o->nrm[v].e;
        azos_f32 bl = sqrtf((bn * bn) + (be * be));
        fcs_pt_t q;
        azos_bool free = true;
        azos_u32 j;
        q.n = o->v[v].n + ((bl > 0.0f) ? ((bn / bl) * PLN_NODE_OFS) : 0.0f);
        q.e = o->v[v].e + ((bl > 0.0f) ? ((be / bl) * PLN_NODE_OFS) : 0.0f);
        for (j = 0u; free && (j < nob(p)); j++) {
            if ((sv->rel & bit(j)) != 0u) {
                free = !fcs_obst_inside(&p->map->p[j], q, &p->ops);
            }
        }
        if (free && ((azos_u32)sv->nn < PLN_NODES)) {
            sv->np[sv->nn] = q;
            sv->nn = (azos_u16)(sv->nn + 1u);
        }
        sv->bv = (azos_u8)(sv->bv + 1u);
        if ((azos_u32)sv->bv >= (azos_u32)o->nv) {
            sv->bv = 0u;
            sv->bo = (azos_u8)(sv->bo + 1u);
        }
    } else {
        sv->add = 0u;
        p->st = (azos_u8)ST_SV_RESET;
    }
}

/**
 * @brief Search stage: restart.
 *
 * @llr LLR-FCS-PLN-021 sv_reset shall make every node new with no path, then open the leg start
 *      with a path length of 0.
 * @trace HLR-FCS-142
 */
static void sv_reset(fcs_plan_t *p)
{
    fcs_plan_sv_t *sv = &p->sv;
    azos_u32 i;
    for (i = 0u; i < (azos_u32)sv->nn; i++) {
        sv->ng[i] = PLN_INF;
        sv->npar[i] = NO_NODE;
        sv->nst[i] = (azos_u8)N_NEW;
    }
    count(p, (azos_u32)sv->nn);
    sv->ng[0] = 0.0f;
    sv->nst[0] = (azos_u8)N_OPEN;
    p->st = (azos_u8)ST_SV_PICK;
}

/**
 * @brief Search stage: next node to expand.
 *
 * @llr LLR-FCS-PLN-022 sv_pick shall take the open node of lowest path length plus straight
 *      distance to the leg end (the lowest index on a tie); with none the search shall fail, the
 *      leg end shall end it with a path, and any other node shall be closed and expanded.
 * @trace HLR-FCS-142
 */
static void sv_pick(fcs_plan_t *p)
{
    fcs_plan_sv_t *sv = &p->sv;
    azos_u32 best = NO_NODE;
    azos_f32 bf = PLN_INF;
    azos_u32 i;
    for (i = 0u; i < (azos_u32)sv->nn; i++) {
        if (sv->nst[i] == (azos_u8)N_OPEN) {
            azos_f32 f = sv->ng[i] + fcs_pt_dist(sv->np[i], sv->np[1]);
            if (f < bf) {
                bf = f;
                best = i;
            }
        }
    }
    count(p, (azos_u32)sv->nn);
    if (best == NO_NODE) {
        sv->ok = false;
        p->st = sv->ret;
    } else if (best == 1u) {
        p->st = (azos_u8)ST_SV_PATH;
    } else {
        sv->nst[best] = (azos_u8)N_CLOSED;
        sv->u = (azos_u16)best;
        sv->cand = 0u;
        p->st = (azos_u8)ST_SV_EXPAND;
    }
}

/**
 * @brief Whether two nodes see each other.
 *
 * @llr LLR-FCS-PLN-023 visible shall return true when the segment between two nodes crosses none
 *      of the search's obstacles, leaving out, for a segment from the leg start, the obstacles
 *      whose margin holds it.
 * @trace HLR-FCS-142
 */
static azos_bool visible(fcs_plan_t *p, azos_u32 u, azos_u32 v)
{
    const fcs_plan_sv_t *sv = &p->sv;
    azos_u32 esc = ((u == 0u) || (v == 0u)) ? p->lj.esc : 0u;
    azos_bool vis = true;
    azos_u32 j;
    for (j = 0u; vis && (j < nob(p)); j++) {
        if (((sv->set & bit(j)) != 0u) && ((esc & bit(j)) == 0u)) {
            vis = !fcs_obst_seg_hits(&p->map->p[j], sv->np[u], sv->np[v], &p->ops);
        }
    }
    return vis;
}

/**
 * @brief Search stage: one candidate of the expansion.
 *
 * @llr LLR-FCS-PLN-024 sv_expand shall give a node that is not closed, not the expanded one, and
 *      that the expanded node sees (visible) with a shorter path through it, that path and open it;
 *      after the last candidate the next node shall be picked.
 * @trace HLR-FCS-142
 */
static void sv_expand(fcs_plan_t *p)
{
    fcs_plan_sv_t *sv = &p->sv;
    azos_u32 u = sv->u;
    azos_u32 v = sv->cand;
    sv->cand = (azos_u16)(sv->cand + 1u);
    if ((v != u) && (v < (azos_u32)sv->nn) && (sv->nst[v] != (azos_u8)N_CLOSED)) {
        azos_f32 t = sv->ng[u] + fcs_pt_dist(sv->np[u], sv->np[v]);
        if ((t < sv->ng[v]) && visible(p, u, v)) {
            sv->ng[v] = t;
            sv->npar[v] = (azos_u16)u;
            sv->nst[v] = (azos_u8)N_OPEN;
        }
    }
    if ((azos_u32)sv->cand >= (azos_u32)sv->nn) {
        p->st = (azos_u8)ST_SV_PICK;
    }
}

/**
 * @brief Search stage: walk the path back.
 *
 * @llr LLR-FCS-PLN-025 sv_path shall list the nodes of the path from the leg start to its end and
 *      its length, and go on to check it against the obstacles left out of the search.
 * @trace HLR-FCS-142
 */
static void sv_path(fcs_plan_t *p)
{
    fcs_plan_sv_t *sv = &p->sv;
    azos_u32 x = 1u;
    azos_u32 m = 1u;
    azos_u32 g;
    for (g = 0u; (g < (azos_u32)sv->nn) && (x != 0u) && (x < (azos_u32)sv->nn); g++) {
        x = sv->npar[x];
        m++;
    }
    count(p, m);
    if (x != 0u) {
        sv->ok = false;
        p->st = sv->ret;
    } else {
        x = 1u;
        sv->len = 0.0f;
        for (g = m; g > 0u; g--) {
            sv->seq[g - 1u] = (azos_u16)x;
            if (g < m) {
                sv->len = sv->len + fcs_pt_dist(sv->np[x], sv->np[sv->seq[g]]);
            }
            x = (x < (azos_u32)sv->nn) ? sv->npar[x] : 0u;
        }
        sv->m = (azos_u16)m;
        sv->s = 0u;
        sv->j = 0u;
        sv->add = 0u;
        p->st = (azos_u8)ST_SV_VERIFY;
    }
}

/**
 * @brief Search stage: the path against the obstacles left out.
 *
 * @llr LLR-FCS-PLN-026 sv_verify shall test each segment of the path against each obstacle flown
 *      round that is not yet in the search (leaving out, for the first segment, those whose
 *      margin holds the leg start); the obstacles crossed shall be added to the search, which
 *      shall then run again; with none the climb shall be checked.
 * @trace HLR-FCS-142
 */
static void sv_verify(fcs_plan_t *p)
{
    fcs_plan_sv_t *sv = &p->sv;
    if (((azos_u32)sv->s + 1u) < (azos_u32)sv->m) {
        if ((azos_u32)sv->j < nob(p)) {
            azos_u32 b = bit(sv->j);
            azos_u32 esc = (sv->s == 0u) ? p->lj.esc : 0u;
            if (((sv->rel & b) != 0u) && (((sv->set | sv->add | esc) & b) == 0u) &&
                fcs_obst_seg_hits(&p->map->p[sv->j], sv->np[sv->seq[sv->s]], sv->np[sv->seq[sv->s + 1u]], &p->ops)) {
                sv->add = sv->add | b;
            }
            sv->j = (azos_u8)(sv->j + 1u);
        } else {
            sv->j = 0u;
            sv->s = (azos_u16)(sv->s + 1u);
        }
    } else if (sv->add != 0u) {
        sv->set = sv->set | sv->add;
        sv->bo = 0u;
        sv->bv = 0u;
        p->st = (azos_u8)ST_SV_BUILD;
    } else {
        sv->s = 0u;
        sv->j = 0u;
        sv->cum = 0.0f;
        sv->c2s = 0u;
        sv->c2t = 0.0f;
        sv->crossed = false;
        sv->ok = true;
        p->st = (azos_u8)ST_SV_CLIMB;
    }
}

/**
 * @brief Search stage: the climb over the obstacles flown over.
 *
 * @llr LLR-FCS-PLN-027 sv_climb shall find, segment by segment, where the path enters each
 *      obstacle flown over: the lowest altitude there, min(search altitude, altitude at the leg
 *      start + climb gradient x path length to it), below the obstacle's raised top shall fail the
 *      search; the last point where the path leaves one shall be the climb's end.
 * @trace HLR-FCS-142
 */
static void sv_climb(fcs_plan_t *p)
{
    fcs_plan_sv_t *sv = &p->sv;
    if ((sv->band == 0u) || (((azos_u32)sv->s + 1u) >= (azos_u32)sv->m)) {
        p->st = sv->ret;
    } else {
        fcs_pt_t a = sv->np[sv->seq[sv->s]];
        fcs_pt_t b = sv->np[sv->seq[sv->s + 1u]];
        azos_f32 len = fcs_pt_dist(a, b);
        if ((azos_u32)sv->j < nob(p)) {
            const fcs_obst_poly_t *o = &p->map->p[sv->j];
            azos_f32 t0 = 0.0f;
            azos_f32 t1 = 0.0f;
            if (((sv->band & bit(sv->j)) != 0u) && fcs_obst_clip(o, a, b, &t0, &t1, &p->ops) &&
                (((t1 - t0) * len) > PLN_TOUCH)) {
                azos_f32 z = minf(sv->h, p->lj.z_a + (p->lj.grad * (sv->cum + (t0 * len))));
                if (z < o->top) {
                    sv->ok = false;
                    p->st = sv->ret;
                } else if (!sv->crossed || (sv->s > sv->c2s) || ((sv->s == sv->c2s) && (t1 > sv->c2t))) {
                    sv->c2s = sv->s;
                    sv->c2t = t1;
                } else {
                    /* left earlier than the last exit found */
                }
                sv->crossed = true;
            }
            sv->j = (azos_u8)(sv->j + 1u);
        } else {
            sv->j = 0u;
            sv->cum = sv->cum + len;
            sv->s = (azos_u16)(sv->s + 1u);
        }
    }
}

/**
 * @brief Stage: waypoints against the obstacle margins.
 *
 * @llr LLR-FCS-PLN-028 st_check shall fail the plan (PLN_E_GOAL, the waypoint) when a route
 *      waypoint from the first one to fly to lies inside the margin of any obstacle, whatever its
 *      height; then the first leg shall be planned.
 * @trace HLR-FCS-143, HLR-FCS-145
 */
static void st_check(fcs_plan_t *p)
{
    if ((azos_u32)p->i < (azos_u32)p->req.route.n) {
        if ((azos_u32)p->j < nob(p)) {
            if (fcs_obst_inside(&p->map->p[p->j], wpt_pt(p, p->i), &p->ops)) {
                fail(p, PLN_E_GOAL, p->i);
            }
            p->j = (azos_u8)(p->j + 1u);
        } else {
            p->j = 0u;
            p->i = (azos_u8)(p->i + 1u);
        }
    } else {
        p->st = (azos_u8)ST_LEG;
    }
}

/**
 * @brief Stage: start of a route leg.
 *
 * @llr LLR-FCS-PLN-029 st_leg shall plan the leg to the next route waypoint from the path's tail,
 *      with the lowest altitude on it min(lowest altitude at the tail, leg level, ceil_after of
 *      the waypoint); the leg to a landing point shall start with the straight final; after the
 *      last waypoint the turn types shall be set.
 * @trace HLR-FCS-142, HLR-FCS-145
 */
static void st_leg(fcs_plan_t *p)
{
    const hal_route_t *r = &p->req.route;
    azos_u32 k = p->k;
    if (k >= (azos_u32)r->n) {
        p->i = 1u;
        p->j = 0u;
        p->st = (azos_u8)ST_TURNS;
    } else if (r->wpt[k].type == (azos_u8)HAL_WPT_LAND) {
        p->j = 0u;
        p->flag = false;
        p->fin_rel = 0u;
        p->st = (azos_u8)ST_FIN_DIRECT;
    } else {
        azos_f32 lvl = level(p, k);
        count(p, HAL_ROUTE_MAX);
        lj_begin(p, wpt_pt(p, k), lvl, minf(minf(p->z_tail, lvl), ceil_after(p, k)), r->wpt[k].spd, k,
                 (azos_u8)ST_LEG_END);
    }
}

/**
 * @brief Stage: leg planned.
 *
 * @llr LLR-FCS-PLN-030 st_leg_end shall fail the plan (PLN_E_NO_PATH, or PLN_E_FULL when only too
 *      long a path was found) without a path for the leg; otherwise it shall append the leg's
 *      inside points and the waypoint, set the lowest altitude there and plan the next leg.
 * @trace HLR-FCS-142, HLR-FCS-143
 */
static void st_leg_end(fcs_plan_t *p)
{
    azos_u32 k = p->k;
    if (!p->lj.ok) {
        fail(p, p->lj.full ? PLN_E_FULL : PLN_E_NO_PATH, k);
    } else {
        emit_leg(p);
        emit_wpt(p, k, p->lj.rel_lo);
        count(p, HAL_ROUTE_MAX);
        arrive(p, ceil_after(p, k));
        p->k = (azos_u8)(k + 1u);
        p->st = (azos_u8)ST_LEG;
    }
}

/**
 * @brief Lowest altitude of the approach over an obstacle.
 *
 * @llr LLR-FCS-PLN-031 fin_floor shall return min(lowest altitude at the tail, level of the leg
 *      to the landing point, landing point altitude + fcs_fms_app_height of the obstacle's
 *      distance from the landing point).
 * @trace HLR-FCS-145
 */
static azos_f32 fin_floor(const fcs_plan_t *p, const fcs_obst_poly_t *o)
{
    azos_u32 k = p->k;
    azos_f32 app = p->req.route.wpt[k].alt + fcs_fms_app_height(fcs_obst_dist(o, wpt_pt(p, k)));
    return minf(minf(p->z_tail, level(p, k)), app);
}

/**
 * @brief Stage: the straight leg to the landing point.
 *
 * @llr LLR-FCS-PLN-032 st_fin_direct shall test the straight leg from the tail to the landing
 *      point against every obstacle whose raised top is above fin_floor (leaving out those whose
 *      margin holds the tail); clear, the landing point shall end the path, else the final
 *      approach directions shall be tried.
 * @trace HLR-FCS-145
 */
static void st_fin_direct(fcs_plan_t *p)
{
    azos_u32 k = p->k;
    fcs_pt_t land = wpt_pt(p, k);
    if ((azos_u32)p->j < nob(p)) {
        const fcs_obst_poly_t *o = &p->map->p[p->j];
        count(p, PLN_POLY_MAX);
        if (o->top > fin_floor(p, o)) {
            p->fin_rel = p->fin_rel | bit(p->j);
            if (!fcs_obst_inside(o, p->tail, &p->ops) && fcs_obst_seg_hits(o, p->tail, land, &p->ops)) {
                p->flag = true;
            }
        }
        p->j = (azos_u8)(p->j + 1u);
    } else if (!p->flag) {
        emit_wpt(p, k, p->fin_rel);
        p->i = 1u;
        p->j = 0u;
        p->st = (azos_u8)ST_TURNS;
    } else {
        p->c = 0u;
        p->j = 0u;
        p->flag = false;
        p->st = (azos_u8)ST_FIN_DIR;
    }
}

/**
 * @brief Final approach point of a direction.
 *
 * @llr LLR-FCS-PLN-033 fin_point shall set the final approach point PLN_FINAL_LEN before the
 *      landing point on the course of the direction tried: 0 along the last leg (from the tail),
 *      1 into the wind when stronger than PLN_WIND_MIN, then the last leg's course turned by
 *      +1, -1, +2, -2 ... times PLN_FINAL_STEP; it shall return false when the direction does not
 *      exist (no wind, or the tail on the landing point for direction 0).
 * @trace HLR-FCS-145
 */
static azos_bool fin_point(fcs_plan_t *p)
{
    fcs_pt_t land = wpt_pt(p, p->k);
    azos_f32 dn = land.n - p->tail.n;
    azos_f32 de = land.e - p->tail.e;
    azos_f32 dl = sqrtf((dn * dn) + (de * de));
    azos_f32 w = sqrtf((p->req.wind.n * p->req.wind.n) + (p->req.wind.e * p->req.wind.e));
    azos_f32 un = (dl > FMS_EPS_D) ? (dn / dl) : 1.0f;
    azos_f32 ue = (dl > FMS_EPS_D) ? (de / dl) : 0.0f;
    azos_bool ok = true;
    if (p->c == 0u) {
        ok = dl > FMS_EPS_D;
    } else if (p->c == 1u) {
        ok = w > PLN_WIND_MIN;
        un = (w > 0.0f) ? (-p->req.wind.n / w) : un;
        ue = (w > 0.0f) ? (-p->req.wind.e / w) : ue;
    } else {
        azos_u32 r = (azos_u32)p->c - 1u;
        azos_f32 steps = (azos_f32)((r + 1u) >> 1u);
        azos_f32 ang = (((r & 1u) != 0u) ? steps : -steps) * PLN_FINAL_STEP;
        azos_f32 ca = cosf(ang);
        azos_f32 sa = sinf(ang);
        azos_f32 rn = (un * ca) - (ue * sa);
        azos_f32 re = (ue * ca) + (un * sa);
        un = rn;
        ue = re;
    }
    p->f.n = land.n - (un * PLN_FINAL_LEN);
    p->f.e = land.e - (ue * PLN_FINAL_LEN);
    return ok;
}

/**
 * @brief Start the steep approach.
 *
 * @llr LLR-FCS-PLN-034 steep_begin shall start the steep approach at the landing point altitude
 *      plus PLN_STEEP_HGT.
 * @trace HLR-FCS-145
 */
static void steep_begin(fcs_plan_t *p)
{
    p->hs = p->req.route.wpt[p->k].alt + PLN_STEEP_HGT;
    p->j = 0u;
    p->st = (azos_u8)ST_STEEP;
}

/**
 * @brief Stage: one final approach direction.
 *
 * @llr LLR-FCS-PLN-035 st_fin_dir shall refuse a direction whose final approach point lies inside
 *      an obstacle's margin, or whose final (approach point to landing point) crosses an obstacle
 *      whose raised top is above fin_floor; for a direction kept, the leg to the approach point
 *      shall be planned at the level of the leg to the landing point, its lowest altitude also
 *      limited to the landing point altitude + fcs_fms_app_height(PLN_FINAL_LEN). After the
 *      last direction (PLN_FINAL_DIRS + 1 of them) the steep approach shall be tried.
 * @trace HLR-FCS-145
 */
static void st_fin_dir(fcs_plan_t *p)
{
    azos_u32 k = p->k;
    fcs_pt_t land = wpt_pt(p, k);
    if ((azos_u32)p->c > PLN_FINAL_DIRS) {
        steep_begin(p);
    } else {
        if (p->j == 0u) {
            p->flag = !fin_point(p);
            p->fin_rel = 0u;
        }
        if (!p->flag && ((azos_u32)p->j < nob(p))) {
            const fcs_obst_poly_t *o = &p->map->p[p->j];
            count(p, PLN_POLY_MAX);
            if (fcs_obst_inside(o, p->f, &p->ops)) {
                p->flag = true;
            } else if (o->top > fin_floor(p, o)) {
                p->fin_rel = p->fin_rel | bit(p->j);
                p->flag = fcs_obst_seg_hits(o, p->f, land, &p->ops);
            } else {
                /* below the approach */
            }
            p->j = (azos_u8)(p->j + 1u);
        } else if (!p->flag) {
            azos_f32 lvl = level(p, k);
            azos_f32 z = minf(minf(p->z_tail, lvl), p->req.route.wpt[k].alt + fcs_fms_app_height(PLN_FINAL_LEN));
            lj_begin(p, p->f, lvl, z, p->req.route.wpt[k].spd, k, (azos_u8)ST_FIN_END);
        } else {
            p->c = (azos_u8)(p->c + 1u);
            p->j = 0u;
        }
    }
}

/**
 * @brief Stage: leg to the final approach point planned.
 *
 * @llr LLR-FCS-PLN-036 st_fin_end shall, with a path, append the leg's inside points, the final
 *      approach point (fly-by, PLN_F_FINAL, at the leg level and the landing leg's speed) and the
 *      landing point; without one the next direction shall be tried.
 * @trace HLR-FCS-145
 */
static void st_fin_end(fcs_plan_t *p)
{
    azos_u32 k = p->k;
    if (p->lj.ok) {
        emit_leg(p);
        emit(p, p->f, p->lj.level, p->req.route.wpt[k].spd, (azos_u8)HAL_WPT_FLYBY, (azos_u8)PLN_F_FINAL, k,
             p->lj.rel_lo);
        emit_wpt(p, k, p->fin_rel);
        p->i = 1u;
        p->j = 0u;
        p->st = (azos_u8)ST_TURNS;
    } else {
        p->c = (azos_u8)(p->c + 1u);
        p->j = 0u;
        p->st = (azos_u8)ST_FIN_DIR;
    }
}

/**
 * @brief Stage: height of the steep approach.
 *
 * @llr LLR-FCS-PLN-037 st_steep shall raise the steep approach height to the raised top of every
 *      obstacle closer than PLN_LAND_RING to the landing point; above max(PLN_ALT_MAX, level of the
 *      leg to the landing point) the plan shall fail (PLN_E_NO_PATH), else the leg to the point
 *      above the landing point shall be planned at that height.
 * @trace HLR-FCS-145
 */
static void st_steep(fcs_plan_t *p)
{
    azos_u32 k = p->k;
    fcs_pt_t land = wpt_pt(p, k);
    if ((azos_u32)p->j < nob(p)) {
        const fcs_obst_poly_t *o = &p->map->p[p->j];
        count(p, PLN_POLY_MAX);
        if (fcs_obst_dist(o, land) < PLN_LAND_RING) {
            p->hs = maxf(p->hs, o->top);
        }
        p->j = (azos_u8)(p->j + 1u);
    } else if (p->hs > maxf(PLN_ALT_MAX, level(p, k))) {
        fail(p, PLN_E_NO_PATH, k);
    } else {
        lj_begin(p, land, p->hs, minf(p->z_tail, p->hs), p->req.route.wpt[k].spd, k, (azos_u8)ST_STEEP_END);
    }
}

/**
 * @brief Stage: leg to the steep approach point planned.
 *
 * @llr LLR-FCS-PLN-038 st_steep_end shall, with a path, append the leg's inside points, a hover
 *      point above the landing point at the steep approach height (PLN_F_STEEP, PLN_F_HOLD) and
 *      the landing point; without one it shall fail the plan (PLN_E_NO_PATH or PLN_E_FULL).
 * @trace HLR-FCS-145
 */
static void st_steep_end(fcs_plan_t *p)
{
    azos_u32 k = p->k;
    if (p->lj.ok) {
        emit_leg(p);
        emit(p, wpt_pt(p, k), p->hs, p->req.route.wpt[k].spd, (azos_u8)HAL_WPT_HOVER,
             (azos_u8)(PLN_F_STEEP | PLN_F_HOLD), k, p->lj.rel_lo);
        emit_wpt(p, k, 0u);
        p->i = 1u;
        p->j = 0u;
        p->st = (azos_u8)ST_TURNS;
    } else {
        fail(p, p->lj.full ? PLN_E_FULL : PLN_E_NO_PATH, k);
    }
}

/**
 * @brief Stage: turn type of each point.
 *
 * @llr LLR-FCS-PLN-039 For each fly-by point between two legs, st_turns shall make it fly-over
 *      when the triangle of the point and the points FMS_TURN_LEAD_FRAC of the shorter leg back
 *      along the leg in and on along the leg out (where every fly-by turn of the FMS lies)
 *      overlaps an obstacle relevant to either leg; then the CRC shall be computed.
 * @trace HLR-FCS-142
 */
static void st_turns(fcs_plan_t *p)
{
    azos_u32 i = p->i;
    if ((i + 1u) < (azos_u32)p->n) {
        fcs_plan_pt_t *x = &p->path[i];
        if (p->j == 0u) {
            const fcs_plan_pt_t *a = &p->path[i - 1u];
            const fcs_plan_pt_t *b = &p->path[i + 1u];
            fcs_pt_t pa;
            fcs_pt_t pb;
            fcs_pt_t px;
            azos_f32 l1;
            azos_f32 l2;
            azos_f32 cap;
            pa.n = a->n;
            pa.e = a->e;
            pb.n = b->n;
            pb.e = b->e;
            px.n = x->n;
            px.e = x->e;
            l1 = fcs_pt_dist(pa, px);
            l2 = fcs_pt_dist(px, pb);
            cap = FMS_TURN_LEAD_FRAC * minf(l1, l2);
            p->tri_b = px;
            p->tri_a.n = px.n - ((l1 > 0.0f) ? (((px.n - pa.n) / l1) * cap) : 0.0f);
            p->tri_a.e = px.e - ((l1 > 0.0f) ? (((px.e - pa.e) / l1) * cap) : 0.0f);
            p->tri_c.n = px.n + ((l2 > 0.0f) ? (((pb.n - px.n) / l2) * cap) : 0.0f);
            p->tri_c.e = px.e + ((l2 > 0.0f) ? (((pb.e - px.e) / l2) * cap) : 0.0f);
            p->flag = x->type != (azos_u8)HAL_WPT_FLYBY;
        }
        if (!p->flag && ((azos_u32)p->j < nob(p))) {
            azos_u32 mask = p->rel_pt[i] | p->rel_pt[i + 1u];
            if (((mask & bit(p->j)) != 0u) &&
                fcs_obst_tri_hits(&p->map->p[p->j], p->tri_a, p->tri_b, p->tri_c, &p->ops)) {
                x->type = (azos_u8)HAL_WPT_FLYOVER;
                p->flag = true;
            }
            p->j = (azos_u8)(p->j + 1u);
        } else {
            p->i = (azos_u8)(i + 1u);
            p->j = 0u;
        }
    } else {
        p->st = (azos_u8)ST_CRC;
    }
}

/**
 * @brief Stage: CRC of the path; the plan is done.
 *
 * @llr LLR-FCS-PLN-040 st_crc shall compute the CRC-32 (azos_crc32) of every point's position,
 *      altitude, speed, type, flags and route waypoint, in path order, and end the plan done.
 * @trace HLR-FCS-142
 */
static void st_crc(fcs_plan_t *p)
{
    azos_u32 crc = 0u;
    azos_u32 i;
    for (i = 0u; i < (azos_u32)p->n; i++) {
        const fcs_plan_pt_t *x = &p->path[i];
        crc = azos_crc32(crc, &x->n, sizeof(x->n));
        crc = azos_crc32(crc, &x->e, sizeof(x->e));
        crc = azos_crc32(crc, &x->alt, sizeof(x->alt));
        crc = azos_crc32(crc, &x->spd, sizeof(x->spd));
        crc = azos_crc32(crc, &x->type, sizeof(x->type));
        crc = azos_crc32(crc, &x->flags, sizeof(x->flags));
        crc = azos_crc32(crc, &x->wpt, sizeof(x->wpt));
    }
    count(p, (azos_u32)p->n);
    p->crc = crc;
    p->state = (azos_u8)PLN_DONE;
}

/**
 * @brief One unit of work.
 *
 * @llr LLR-FCS-PLN-041 unit shall count one operation and run the stage the job is in.
 * @trace HLR-FCS-144
 */
static void unit(fcs_plan_t *p)
{
    count(p, 1u);
    switch (p->st) {
    case ST_CHECK: st_check(p); break;
    case ST_LEG: st_leg(p); break;
    case ST_LEG_END: st_leg_end(p); break;
    case ST_FIN_DIRECT: st_fin_direct(p); break;
    case ST_FIN_DIR: st_fin_dir(p); break;
    case ST_FIN_END: st_fin_end(p); break;
    case ST_STEEP: st_steep(p); break;
    case ST_STEEP_END: st_steep_end(p); break;
    case ST_LJ_DIRECT: lj_direct(p); break;
    case ST_LJ_A_END: lj_a_end(p); break;
    case ST_LJ_B_END: lj_b_end(p); break;
    case ST_SV_BUILD: sv_build(p); break;
    case ST_SV_RESET: sv_reset(p); break;
    case ST_SV_PICK: sv_pick(p); break;
    case ST_SV_EXPAND: sv_expand(p); break;
    case ST_SV_PATH: sv_path(p); break;
    case ST_SV_VERIFY: sv_verify(p); break;
    case ST_SV_CLIMB: sv_climb(p); break;
    case ST_TURNS: st_turns(p); break;
    case ST_CRC: st_crc(p); break;
    default: fail(p, PLN_E_WORK, p->k); break;
    }
}

/**
 * @brief Clear the planner.
 *
 * @llr LLR-FCS-PLN-042 fcs_plan_reset shall clear the job: no plan (PLN_IDLE), no path.
 * @trace HLR-FCS-144
 */
void fcs_plan_reset(fcs_plan_t *p)
{
    (void)memset(p, 0, sizeof(*p));
}

/**
 * @brief Start a plan.
 *
 * @llr LLR-FCS-PLN-043 fcs_plan_start shall clear the job, keep the request and the obstacle map,
 *      make the start the path's first point (PLN_F_START, its altitude the lowest at the tail)
 *      and begin with the waypoint check from the first waypoint to fly to.
 * @trace HLR-FCS-142, HLR-FCS-144
 */
void fcs_plan_start(fcs_plan_t *p, const fcs_plan_req_t *req, const fcs_obst_map_t *map)
{
    fcs_plan_reset(p);
    p->req = *req;
    if (p->req.route.n > (azos_u8)HAL_ROUTE_MAX) {
        p->req.route.n = (azos_u8)HAL_ROUTE_MAX;
    }
    p->map = map;
    p->state = (azos_u8)PLN_BUSY;
    p->z_tail = req->start_alt;
    emit(p, req->start, req->start_alt, 0.0f, (azos_u8)HAL_WPT_FLYBY, (azos_u8)PLN_F_START, req->first, 0u);
    p->k = req->first;
    p->i = req->first;
    p->j = 0u;
    p->st = (azos_u8)ST_CHECK;
}

/**
 * @brief Run the plan for one FMS step.
 *
 * @llr LLR-FCS-PLN-044 fcs_plan_step shall run units of work while the plan is running: the first
 *      always, each next one only while the operations of this step plus PLN_UNIT_OPS (the most a
 *      unit does) stay within the budget, so that a step does at most max(budget, PLN_UNIT_OPS)
 *      operations; it shall fail the plan (PLN_E_WORK) past PLN_OPS_MAX operations, and count the
 *      step and its operations.
 * @trace HLR-FCS-143, HLR-FCS-144
 */
void fcs_plan_step(fcs_plan_t *p, azos_u32 budget)
{
    azos_u32 start = p->ops;
    azos_u32 it;
    if (p->state == (azos_u8)PLN_BUSY) {
        p->steps++;
    }
    for (it = 0u; (it < budget) && (p->state == (azos_u8)PLN_BUSY) &&
                  ((it == 0u) || (((p->ops - start) + PLN_UNIT_OPS) <= budget));
         it++) {
        unit(p);
        if (p->ops > PLN_OPS_MAX) {
            fail(p, PLN_E_WORK, p->k);
        }
    }
    p->ops_step = p->ops - start;
}
