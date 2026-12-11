/**
 * @file route_plan.c
 * @brief Flight planning of the simulator's mission data loader: minimum safe altitudes from the
 *        terrain grids, the climb-out and the descent against the terrain, and performance from
 *        the helicopter model (see route_plan.h; docs/design/mission-planning.md).
 */
#include "route_plan.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "drivetrain.h"
#include "fcs_drivetrain_params.h"
#include "fcs_engine_params.h"
#include "fcs_fms.h"
#include "fcs_plan_params.h"
#include "heli.h"
#include "terrain.h"

/** The terrain of one piece of a corridor. */
typedef struct {
    double h_max, h_min; /**< Highest and lowest ground, m above the origin's elevation. */
    double n, e;         /**< Where the highest is. */
    bool any;            /**< The grids hold some of it. */
} piece_t;

double route_plan_wpt_msl(const world_t *w, const sim_wpt_t *p)
{
    return p->msl ? p->alt : w->env.elev + p->alt;
}

/** A point of the simulator's frame as a height above mean sea level: the terrain grids hold
    heights above the origin's elevation, the field elevation in use. */
static double terrain_msl(const world_t *w, double h)
{
    return w->env.elev + h;
}

/** Look at one piece of a corridor and add what was seen to the leg's count of points. */
static void look(const world_t *w, double n0, double e0, double n1, double e1, double half, bool caps, piece_t *out,
                 long *samples, long *covered)
{
    terrain_corridor_t c;
    terrain_corridor(&w->terrain, n0, e0, n1, e1, half, RPL_STEP_M, caps, &c);
    out->any = c.covered > 0;
    out->h_max = c.h_max;
    out->h_min = c.h_min;
    out->n = c.n_max;
    out->e = c.e_max;
    *samples += c.samples;
    *covered += c.covered;
}

/**
 * The minimum safe altitude of the leg from (n0, e0) to (n1, e1): its corridor in pieces of at
 * most RPL_CHUNK_M, with the round of the corridor at each end that is a waypoint between two
 * en-route legs. A piece is mountainous when the terrain of it and of its two neighbours spans
 * more than RPL_RELIEF_M; its requirement is its highest terrain plus the clearance of its kind,
 * and the leg's minimum is the highest requirement.
 */
static void leg_msa(const world_t *w, double n0, double e0, double n1, double e1, bool cap0, bool cap1, plan_leg_t *L)
{
    double len = hypot(n1 - n0, e1 - e0);
    int nc = (int)ceil(len / RPL_CHUNK_M);
    int np, i;
    piece_t *pc;
    long samples = 0, covered = 0;
    double best = 0.0;
    bool have = false;
    if (nc < 1) nc = 1;
    np = nc + (cap0 ? 1 : 0) + (cap1 ? 1 : 0);
    pc = (piece_t *)calloc((size_t)np, sizeof(*pc));
    L->cover = 0.0;
    L->has_msa = false;
    if (pc == NULL) return;
    for (i = 0; i < np; i++) {
        int c = i - (cap0 ? 1 : 0); /* piece of the leg, or a round at an end */
        if (c < 0) {
            look(w, n0, e0, n0, e0, RPL_CORRIDOR_M, true, &pc[i], &samples, &covered);
        } else if (c >= nc) {
            look(w, n1, e1, n1, e1, RPL_CORRIDOR_M, true, &pc[i], &samples, &covered);
        } else {
            double f0 = (double)c / (double)nc, f1 = (double)(c + 1) / (double)nc;
            look(w, n0 + f0 * (n1 - n0), e0 + f0 * (e1 - e0), n0 + f1 * (n1 - n0), e0 + f1 * (e1 - e0), RPL_CORRIDOR_M,
                 false, &pc[i], &samples, &covered);
        }
    }
    for (i = 0; i < np; i++) {
        double hi, lo, clr, req;
        int j;
        if (!pc[i].any) continue;
        hi = pc[i].h_max;
        lo = pc[i].h_min;
        for (j = i - 1; j <= i + 1; j++) {
            if (j < 0 || j >= np || !pc[j].any) continue;
            if (pc[j].h_max > hi) hi = pc[j].h_max;
            if (pc[j].h_min < lo) lo = pc[j].h_min;
        }
        clr = (hi - lo > RPL_RELIEF_M) ? RPL_CLR_MTN_M : RPL_CLR_M;
        req = pc[i].h_max + clr;
        if (!have || req > best) {
            have = true;
            best = req;
            L->terrain = terrain_msl(w, pc[i].h_max);
            L->t_n = pc[i].n;
            L->t_e = pc[i].e;
            L->mountainous = clr > RPL_CLR_M;
            L->clearance = clr;
        }
    }
    free(pc);
    L->cover = (samples > 0) ? (double)covered / (double)samples : 0.0;
    if (have && L->cover >= RPL_COVER_MIN) {
        L->has_msa = true;
        L->msa = ceil(terrain_msl(w, best) / RPL_MSA_ROUND_M) * RPL_MSA_ROUND_M;
        world_geo_deg(w, L->t_n, L->t_e, &L->t_lat, &L->t_lon);
    }
}

/** One flight condition on the helicopter model: trimmed at the mass on board in the atmosphere
    of an altitude, in calm air. */
static void perf(const world_t *w, double alt_msl, double tas, double vs, double height, plan_perf_t *out)
{
    static heli_t h; /* too large for the stack of the server thread; the planner is not re-entrant */
    heli_in_t env;
    heli_start_t s;
    double avail, power = 0.0, ff = 0.0;
    int i;
    memset(&env, 0, sizeof(env));
    memset(&s, 0, sizeof(s));
    memset(out, 0, sizeof(*out));
    world_atmosphere(&w->env, alt_msl - w->env.elev, &env.sigma, &env.delta, &env.theta);
    env.mass = drivetrain_mass(&w->dt);
    s.height = height;
    s.speed = tas;
    s.vs = vs;
    s.rotor = true;
    out->done = true;
    out->alt = alt_msl;
    out->tas = tas;
    out->vs = vs;
    out->trim = heli_start(&h, &s, &env);
    for (i = 0; i < HELI_ENGINES; i++) {
        power += h.eng[i].power;
        ff += heli_trim_wf(h.eng[i].n1, &env) * DT_FF_MAX_KGH;
    }
    avail = fmin((double)FCS_ENG_AEO_TQ_MAX / PHYS_PERCENT * HELI_P_TQ100,
                 heli_engine_power((double)FCS_ENG_AEO_N1_MAX, &env)) * HELI_ENGINES;
    out->torque = h.eng[0].torque;
    out->power_kw = power / RPL_W_PER_KW;
    out->avail_kw = avail / RPL_W_PER_KW;
    out->margin = (avail > 0.0) ? PHYS_PERCENT * (1.0 - power / avail) : -PHYS_PERCENT;
    out->ff_kgh = ff;
}

/** True airspeed that gives a ground speed along a course (simulator frame, deg) in the wind. */
static double tas_for(const world_t *w, double gs, double course_deg)
{
    double c = course_deg * PHYS_D2R, f = w->wind_from * PHYS_D2R;
    /* the forecast is the simulator's mean wind aloft: the wind set, with its profile above the
       surface layer; it blows from f, so its velocity is toward f + 180 deg */
    double ws = w->wind_speed * world_wind_factor(&w->env, RPL_PERF_HEIGHT_M);
    double an = gs * cos(c) + ws * cos(f);
    double ae = gs * sin(c) + ws * sin(f);
    return hypot(an, ae);
}

/** Point of the route d m back from the landing point along its legs (pts[0] the aircraft). */
static void back_along(const double pts[][AX_N], int n, double d, double *pn, double *pe)
{
    int k;
    *pn = pts[n - 1][AX_X];
    *pe = pts[n - 1][AX_Y];
    for (k = n - 1; k > 0; k--) {
        double dn = pts[k - 1][AX_X] - pts[k][AX_X], de = pts[k - 1][AX_Y] - pts[k][AX_Y];
        double L = hypot(dn, de);
        if (d <= L || k == 1) {
            double f = (L > 0.0) ? ((d < L) ? d / L : 1.0) : 0.0;
            *pn = pts[k][AX_X] + f * dn;
            *pe = pts[k][AX_Y] + f * de;
            return;
        }
        d -= L;
    }
}

/** Keep the least margin of a profile check. */
static void least(plan_profile_t *p, double margin, double at_m, double terrain, double alt)
{
    if (!p->done || margin < p->margin) {
        p->margin = margin;
        p->at_km = at_m / RPL_M_PER_KM;
        p->terrain = terrain;
        p->alt = alt;
    }
    p->done = true;
}

/** The climb-out on the first leg: from RPL_DEP_SKIP_M after the departure until the minimum (or
    the level) of the leg is reached, the terrain within RPL_TERM_CORRIDOR_M must stay under the
    climb by RPL_DEP_MOC of the distance flown (at most RPL_TERM_CLR_M). */
static void climb_out(const world_t *w, const double a[AX_N], const double b[AX_N], const plan_leg_t *L, double grad,
                      plan_profile_t *p)
{
    double len = L->len_m;
    double top = L->has_msa ? fmin(L->msa, L->level) : L->level;
    double end = (grad > 0.0) ? fmin(len, (top - L->entry) / grad) : 0.0;
    double s;
    memset(p, 0, sizeof(*p));
    if (!(len > 0.0)) return;
    for (s = RPL_DEP_SKIP_M; s < end; s += RPL_PROFILE_STEP_M) {
        double s1 = fmin(s + RPL_PROFILE_STEP_M, end);
        terrain_corridor_t c;
        double alt = L->entry + grad * s;
        double moc = fmin(RPL_DEP_MOC * s, RPL_TERM_CLR_M);
        terrain_corridor(&w->terrain, a[AX_X] + (b[AX_X] - a[AX_X]) * s / len, a[AX_Y] + (b[AX_Y] - a[AX_Y]) * s / len,
                         a[AX_X] + (b[AX_X] - a[AX_X]) * s1 / len, a[AX_Y] + (b[AX_Y] - a[AX_Y]) * s1 / len,
                         RPL_TERM_CORRIDOR_M, RPL_STEP_M, false, &c);
        if (c.samples == 0 || (double)c.covered < RPL_COVER_MIN * (double)c.samples) {
            p->done = false; /* a hole in the grids: not checked */
            return;
        }
        least(p, alt - moc - terrain_msl(w, c.h_max), s, terrain_msl(w, c.h_max), alt);
        p->len_km = s1 / RPL_M_PER_KM;
    }
}

/** The descent: from the landing point back along the route while the flight management's
    approach path is below the altitude it is joined from, the terrain within RPL_TERM_CORRIDOR_M
    must stay under the path by RPL_APP_CLR_FRAC of its height above the landing point (at most
    RPL_TERM_CLR_M). */
static void descent(const world_t *w, const double pts[][AX_N], int n, double land_msl, double from_msl, double dist,
                    plan_profile_t *p)
{
    double d;
    memset(p, 0, sizeof(*p));
    for (d = RPL_APP_SKIP_M; d < dist; d += RPL_PROFILE_STEP_M) {
        double d1 = fmin(d + RPL_PROFILE_STEP_M, dist);
        double hgt = (double)fcs_fms_app_height((float)d);
        double alt = land_msl + hgt;
        double clr = fmin(RPL_APP_CLR_FRAC * hgt, RPL_TERM_CLR_M);
        double n0, e0, n1, e1;
        terrain_corridor_t c;
        if (alt >= from_msl) break; /* the path has reached the level it is joined from */
        back_along(pts, n, d, &n0, &e0);
        back_along(pts, n, d1, &n1, &e1);
        terrain_corridor(&w->terrain, n0, e0, n1, e1, RPL_TERM_CORRIDOR_M, RPL_STEP_M, false, &c);
        if (c.samples == 0 || (double)c.covered < RPL_COVER_MIN * (double)c.samples) {
            p->done = false;
            return;
        }
        least(p, alt - clr - terrain_msl(w, c.h_max), d, terrain_msl(w, c.h_max), alt);
        p->len_km = d1 / RPL_M_PER_KM;
    }
}

/** The go-around terrain minimum (HLR-FCS-343): the highest terrain under any racetrack of a
    go-around on the final from the previous point to the landing point l, on either side: the
    strip along the final from the far fix (FMS_FIX_DIST before l) less a radius to the longest
    climb-out (PLN_GA_LEN beyond l) plus a radius, twice the radius in RPL_GA_WIND_MS plus
    PLN_MARGIN either side; plus RPL_GA_CLR_M, rounded up to RPL_MSA_ROUND_M. Not done when the
    grids do not hold RPL_COVER_MIN of the strip. */
static void go_around(const world_t *w, const double a[AX_N], const double l[AX_N], route_plan_t *p)
{
    double dn = l[AX_X] - a[AX_X], de = l[AX_Y] - a[AX_Y];
    double len = hypot(dn, de);
    double r = (double)fcs_fms_ga_radius((float)RPL_GA_WIND_MS);
    double un, ue, back, fwd;
    terrain_corridor_t c;
    p->ga_done = false;
    p->ga_half_m = r + r + (double)PLN_MARGIN; /* the outbound leg is two radii beside the final */
    if (len < 1.0) return;
    un = dn / len;
    ue = de / len;
    back = (double)FMS_FIX_DIST + r;
    fwd = (double)PLN_GA_LEN + r;
    terrain_corridor(&w->terrain, l[AX_X] - un * back, l[AX_Y] - ue * back, l[AX_X] + un * fwd, l[AX_Y] + ue * fwd,
                     p->ga_half_m, RPL_STEP_M, false, &c);
    if (c.samples == 0 || (double)c.covered < RPL_COVER_MIN * (double)c.samples) return;
    p->ga_terrain = terrain_msl(w, c.h_max);
    p->ga_msa = ceil((p->ga_terrain + RPL_GA_CLR_M) / RPL_MSA_ROUND_M) * RPL_MSA_ROUND_M;
    p->ga_done = true;
}

static void fuel(const world_t *w, route_plan_t *p);

void route_plan(const world_t *w, const sim_route_t *r, route_plan_t *p)
{
    double pts[HAL_ROUTE_MAX + 1][AX_N];
    uint32_t token = p->token;
    uint8_t n = (r->n > HAL_ROUTE_MAX) ? (uint8_t)HAL_ROUTE_MAX : r->n;
    double field = w->env.elev + heli_height(&w->heli); /* where the aircraft is now */
    double top = field;
    double low = 0.0, crs_top = 0.0, crs_low = 0.0, v_max = 0.0;
    bool cruise_ok = true, any = false;
    int k;
    memset(p, 0, sizeof(*p));
    p->token = token;
    p->worst = -1;
    p->n = n;
    p->terrain = w->terrain.loaded;
    p->mass_kg = drivetrain_mass(&w->dt);
    p->oat_c = w->env.oat;
    if (n == 0u) return;
    memset(pts, 0, sizeof(pts));
    pts[0][AX_X] = w->heli.pos[AX_X];
    pts[0][AX_Y] = w->heli.pos[AX_Y];
    for (k = 0; k < (int)n; k++) {
        pts[k + 1][AX_X] = r->wpt[k].n;
        pts[k + 1][AX_Y] = r->wpt[k].e;
    }
    p->covered = true;
    p->safe = true;
    for (k = 0; k < (int)n; k++) {
        plan_leg_t *L = &p->leg[k];
        const sim_wpt_t *wp = &r->wpt[k];
        double dn = pts[k + 1][AX_X] - pts[k][AX_X], de = pts[k + 1][AX_Y] - pts[k][AX_Y];
        double grad;
        L->len_m = hypot(dn, de);
        L->course = fmod(atan2(de, dn) / PHYS_D2R + PHYS_DEG_REV, PHYS_DEG_REV);
        L->spd = wp->spd;
        L->land = wp->type == (uint8_t)HAL_WPT_LAND;
        L->entry = (k == 0) ? field : route_plan_wpt_msl(w, &r->wpt[k - 1]);
        L->level = L->land ? L->entry : route_plan_wpt_msl(w, wp);
        L->level_land = route_plan_wpt_msl(w, wp);
        p->dist_m += L->len_m;
        if (!L->land) {
            /* the round of the corridor at a waypoint between two en-route legs: not at the
               departure, and not at the end of the last en-route leg (the approach begins) */
            bool cap0 = k > 0;
            bool cap1 = (k + 1 < (int)n) && (r->wpt[k + 1].type != (uint8_t)HAL_WPT_LAND);
            leg_msa(w, pts[k][AX_X], pts[k][AX_Y], pts[k + 1][AX_X], pts[k + 1][AX_Y], cap0, cap1, L);
            if (!L->has_msa) {
                p->covered = false;
            } else {
                double low = (k > 0 && L->entry < L->level) ? L->entry : L->level;
                L->low = low < L->msa;
                if (L->msa > p->msa_max) p->msa_max = L->msa;
                if (L->low && (p->worst < 0 || L->msa - low > p->short_m)) {
                    p->worst = k;
                    p->short_m = L->msa - low;
                }
            }
            if (L->level > top) top = L->level;
        }
        /* the FMS climbs at its climb speed, or the leg's when that is lower (HLR-FCS-259) */
        grad = (L->spd > 0.0) ? (double)FMS_CLIMB_MAX / fmin(L->spd, (double)FMS_V_CLIMB) : 0.0;
        L->climb_m = (L->level > L->entry && grad > 0.0) ? (L->level - L->entry) / grad : 0.0;
        L->climb_short = !L->land && L->climb_m > L->len_m;
        if (k == 0) {
            p->climb_grad = grad;
            p->climb_spd = fmin(L->spd, (double)FMS_V_CLIMB);
        }
    }
    p->safe = p->covered && p->worst < 0;

    /* the two stretches below the en-route minimum */
    if (!p->leg[0].land) {
        climb_out(w, pts[0], pts[1], &p->leg[0], p->climb_grad, &p->climb);
    }
    if (p->leg[n - 1u].land) {
        double land_msl = route_plan_wpt_msl(w, &r->wpt[n - 1u]);
        descent(w, pts, (int)n + 1, land_msl, p->leg[n - 1u].entry, p->dist_m, &p->descent);
        go_around(w, pts[n - 1u], pts[n], p);
    }

    /* performance: hover at both ends, the climb arriving at the highest level, each cruise */
    p->perf_ok = true;
    perf(w, field, 0.0, 0.0, RPL_HOVER_HEIGHT_M, &p->hover_dep);
    perf(w, route_plan_wpt_msl(w, &r->wpt[n - 1u]), 0.0, 0.0, RPL_HOVER_HEIGHT_M, &p->hover_dest);
    for (k = 0; k < (int)n; k++) {
        plan_leg_t *L = &p->leg[k];
        if (L->land) continue;
        perf(w, L->level, tas_for(w, L->spd, L->course), 0.0, RPL_PERF_HEIGHT_M, &L->cruise);
        if (!L->cruise.trim || L->cruise.margin < RPL_MARGIN_MIN) cruise_ok = false;
        if (L->level >= top && !p->climb_top.done) {
            perf(w, L->level, tas_for(w, fmin(L->spd, (double)FMS_V_CLIMB), L->course), (double)FMS_CLIMB_MAX,
                 RPL_PERF_HEIGHT_M, &p->climb_top);
            crs_top = L->course;
        }
        if (k == 0 && L->level > L->entry) {
            perf(w, L->entry, tas_for(w, fmin(L->spd, (double)FMS_V_CLIMB), L->course), (double)FMS_CLIMB_MAX,
                 RPL_PERF_HEIGHT_M, &p->climb_low);
        }
        if (!any || L->level < low) {
            low = L->level;
            crs_low = L->course;
        }
        if (L->spd > v_max) v_max = L->spd;
        any = true;
    }
    if (!cruise_ok) {
        /* the speed that the power allows: slower costs less up to the speed of least power */
        double v;
        p->perf_ok = false;
        for (v = v_max - RPL_SPD_STEP; any && v >= RPL_SPD_MIN && p->spd_ok <= 0.0; v -= RPL_SPD_STEP) {
            plan_perf_t a, b;
            perf(w, low, tas_for(w, v, crs_low), 0.0, RPL_PERF_HEIGHT_M, &a);
            perf(w, top, tas_for(w, v, crs_top), 0.0, RPL_PERF_HEIGHT_M, &b);
            if (a.trim && b.trim && a.margin >= RPL_MARGIN_MIN && b.margin >= RPL_MARGIN_MIN) {
                p->spd_ok = v;
            }
        }
    }
    /* the climb is at the climb speed whatever the cruise's: a slower cruise does not help it */
    if (p->climb_top.done && (!p->climb_top.trim || p->climb_top.margin < RPL_MARGIN_MIN)) p->perf_ok = false;
    if (p->climb_low.done && (!p->climb_low.trim || p->climb_low.margin < RPL_MARGIN_MIN)) p->perf_ok = false;
    if (!p->hover_dep.trim || p->hover_dep.margin < RPL_MARGIN_MIN || !p->hover_dest.trim ||
        p->hover_dest.margin < RPL_MARGIN_MIN) {
        p->perf_ok = false;
    }
    fuel(w, p);
    p->valid = true;
}

/**
 * The fuel of the route against the fuel on board (docs/design/mission-planning.md section 8):
 * the take-off allowance at the hover's fuel flow, every en-route leg at its cruise's fuel flow
 * for its length over its ground speed (the forecast wind is in the airspeed trimmed) with the
 * extra of its climb, the leg to the landing point and the landing hover, and the final reserve
 * of the flight computers (FMS_FUEL_RESERVE_S) at the last cruise's fuel flow.
 */
static void fuel(const world_t *w, route_plan_t *p)
{
    plan_fuel_t *f = &p->fuel;
    double last_ff = p->hover_dest.ff_kgh; /* a route without an en-route leg: the hover's */
    double last_spd = 0.0, last_level = 0.0, en_route_m = 0.0;
    int k;
    memset(f, 0, sizeof(*f));
    f->done = p->hover_dep.done && p->hover_dest.done;
    f->taxi_kg = p->hover_dep.ff_kgh * RPL_FUEL_TO_S / RPL_S_PER_H;
    f->time_s = RPL_FUEL_TO_S + RPL_FUEL_LAND_S;
    for (k = 0; k < (int)p->n; k++) {
        plan_leg_t *L = &p->leg[k];
        double t = (L->spd > 0.0) ? L->len_m / L->spd : 0.0;
        f->time_s += t;
        if (L->land) {
            f->app_kg += last_ff * t / RPL_S_PER_H;
            continue;
        }
        if (!L->cruise.done) {
            f->done = false;
            continue;
        }
        L->fuel_kg = L->cruise.ff_kgh * t / RPL_S_PER_H;
        if (L->level > L->entry && L->spd > 0.0) {
            /* the climb is flown at the climb speed (HLR-FCS-259): the time it takes, the distance
               it covers, and its fuel flow trimmed at the altitude halfway; the rest of the leg
               at the cruise's */
            plan_perf_t cl;
            double vc = fmin(L->spd, (double)FMS_V_CLIMB);
            double tc = fmin((L->level - L->entry) / (double)FMS_CLIMB_MAX, L->len_m / vc);
            double rest = (L->len_m - vc * tc) / L->spd;
            perf(w, (L->level + L->entry) / RPL_HALF_DIV, tas_for(w, vc, L->course), (double)FMS_CLIMB_MAX,
                 RPL_PERF_HEIGHT_M, &cl);
            f->time_s += tc + rest - t;
            L->fuel_kg = (cl.ff_kgh * tc + L->cruise.ff_kgh * rest) / RPL_S_PER_H;
        }
        if (L->level < L->entry && L->spd > (double)FMS_V_DESC) {
            /* the descent to a lower level is flown down the 4 deg path at the descent speed */
            double dd = fmin((L->entry - L->level) / (double)FMS_TAN_DESC, L->len_m);
            double extra = dd / (double)FMS_V_DESC - dd / L->spd;
            f->time_s += extra;
            L->fuel_kg += L->cruise.ff_kgh * extra / RPL_S_PER_H;
        }
        f->trip_kg += L->fuel_kg;
        last_ff = L->cruise.ff_kgh;
        last_spd = L->spd;
        last_level = L->level;
        en_route_m += L->len_m;
    }
    if (p->n > 0u && p->leg[p->n - 1u].land && last_spd > (double)FMS_V_DESC) {
        /* the descent for the landing: the part of the approach path before the landing leg, as
           far back as the last level reaches (and the en-route legs go), at the descent speed */
        double drop = last_level - p->leg[p->n - 1u].level_land;
        double far = (drop - (double)FMS_HOVER_HGT - (double)FMS_D_FAF * (double)FMS_TAN_APP) / (double)FMS_TAN_DESC +
                     (double)FMS_D_FAF - p->leg[p->n - 1u].len_m;
        double dd = fmax(fmin(far, en_route_m), 0.0);
        double extra = dd / (double)FMS_V_DESC - dd / last_spd;
        f->time_s += extra;
        f->app_kg += last_ff * extra / RPL_S_PER_H;
    }
    f->app_kg += p->hover_dest.ff_kgh * RPL_FUEL_LAND_S / RPL_S_PER_H;
    f->reserve_kg = last_ff * (double)FMS_FUEL_RESERVE_S / RPL_S_PER_H;
    f->reserve_min = (double)FMS_FUEL_RESERVE_S / RPL_S_PER_MIN;
    f->required_kg = f->taxi_kg + f->trip_kg + f->app_kg + f->reserve_kg;
    f->onboard_kg = fmax(drivetrain_fuel(&w->dt) - (double)FCS_DRV_UNUSABLE_KG, 0.0);
    f->margin_kg = f->onboard_kg - f->required_kg;
    f->landing_kg = f->onboard_kg - (f->required_kg - f->reserve_kg);
    f->ok = f->done && f->margin_kg >= 0.0;
}

/* ---- Report ----------------------------------------------------------------------------------- */

#define PUT(...)                                                                         \
    do {                                                                                 \
        int r_ = snprintf(out + k, (k < size) ? size - k : 0u, __VA_ARGS__);             \
        if (r_ > 0) k += (size_t)r_;                                                     \
    } while (0)

static size_t perf_json(const char *name, const plan_perf_t *f, char *out, size_t size)
{
    size_t k = 0;
    if (!f->done) {
        PUT("\"%s\":null", name);
    } else {
        PUT("\"%s\":{\"trim\":%s,\"alt\":%.0f,\"tas\":%.1f,\"vs\":%.1f,\"torque\":%.1f,\"power_kw\":%.0f,"
            "\"avail_kw\":%.0f,\"margin\":%.1f,\"ff_kgh\":%.1f}",
            name, f->trim ? "true" : "false", f->alt, f->tas, f->vs, f->torque, f->power_kw, f->avail_kw, f->margin,
            f->ff_kgh);
    }
    return k;
}

static size_t profile_json(const char *name, const plan_profile_t *f, char *out, size_t size)
{
    size_t k = 0;
    if (!f->done) {
        PUT("\"%s\":null", name);
    } else {
        PUT("\"%s\":{\"margin\":%.0f,\"at_km\":%.1f,\"terrain\":%.0f,\"alt\":%.0f,\"len_km\":%.1f}", name, f->margin,
            f->at_km, f->terrain, f->alt, f->len_km);
    }
    return k;
}

size_t route_plan_json(const route_plan_t *p, char *out, size_t size)
{
    size_t k = 0;
    int i;
    if (size == 0u) return 0u;
    out[0] = '\0';
    if (!p->valid) {
        PUT("null");
        return k;
    }
    PUT("{\"token\":%u,\"km\":%.1f,\"terrain\":%s,\"covered\":%s,\"safe\":%s,\"worst\":%d,\"short\":%.0f,"
        "\"msa_max\":%.0f,\"climb_grad\":%.4f,\"mass\":%.0f,\"oat\":%.1f,\"perf_ok\":%s,\"spd_ok\":%.0f,"
        "\"corridor_km\":%.1f,\"margin_min\":%.0f,\"grad_min\":%.4f,",
        (unsigned)p->token, p->dist_m / RPL_M_PER_KM, p->terrain ? "true" : "false", p->covered ? "true" : "false",
        p->safe ? "true" : "false", p->worst, p->short_m, p->msa_max, p->climb_grad, p->mass_kg, p->oat_c,
        p->perf_ok ? "true" : "false", p->spd_ok, RPL_CORRIDOR_M / RPL_M_PER_KM, RPL_MARGIN_MIN, (double)FMS_MSA_CLIMB_GRAD);
    if (k < size) k += profile_json("climb", &p->climb, out + k, size - k);
    PUT(",");
    if (k < size) k += profile_json("descent", &p->descent, out + k, size - k);
    if (p->ga_done) {
        PUT(",\"go_around\":{\"msa\":%.0f,\"terrain\":%.0f,\"half_km\":%.2f}", p->ga_msa, p->ga_terrain,
            p->ga_half_m / RPL_M_PER_KM);
    } else {
        PUT(",\"go_around\":null");
    }
    PUT(",");
    if (k < size) k += perf_json("hover_dep", &p->hover_dep, out + k, size - k);
    PUT(",");
    if (k < size) k += perf_json("hover_dest", &p->hover_dest, out + k, size - k);
    PUT(",");
    if (k < size) k += perf_json("climb_low", &p->climb_low, out + k, size - k);
    PUT(",");
    if (k < size) k += perf_json("climb_top", &p->climb_top, out + k, size - k);
    PUT(",\"climb_spd\":%.1f", p->climb_spd);
    if (p->fuel.done) {
        PUT(",\"fuel\":{\"taxi\":%.1f,\"trip\":%.1f,\"approach\":%.1f,\"reserve\":%.1f,\"required\":%.1f,"
            "\"onboard\":%.1f,\"margin\":%.1f,\"landing\":%.1f,\"time_s\":%.0f,\"reserve_min\":%.0f,\"ok\":%s}",
            p->fuel.taxi_kg, p->fuel.trip_kg, p->fuel.app_kg, p->fuel.reserve_kg, p->fuel.required_kg, p->fuel.onboard_kg,
            p->fuel.margin_kg, p->fuel.landing_kg, p->fuel.time_s, p->fuel.reserve_min, p->fuel.ok ? "true" : "false");
    } else {
        PUT(",\"fuel\":null");
    }
    PUT(",\"legs\":[");
    for (i = 0; i < (int)p->n; i++) {
        const plan_leg_t *L = &p->leg[i];
        PUT("%s{\"km\":%.2f,\"crs\":%.1f,\"spd\":%.1f,\"level\":%.0f,\"entry\":%.0f,\"land\":%s,\"cover\":%.3f,",
            i ? "," : "", L->len_m / RPL_M_PER_KM, L->course, L->spd, L->level, L->entry, L->land ? "true" : "false",
            L->cover);
        if (L->has_msa) {
            PUT("\"msa\":%.0f,\"terrain\":%.0f,\"t_lat\":%.5f,\"t_lon\":%.5f,\"mtn\":%s,\"clr\":%.0f,\"low\":%s,",
                L->msa, L->terrain, L->t_lat, L->t_lon, L->mountainous ? "true" : "false", L->clearance,
                L->low ? "true" : "false");
        } else {
            PUT("\"msa\":null,");
        }
        PUT("\"climb_km\":%.1f,\"climb_short\":%s,\"fuel\":%.1f,", L->climb_m / RPL_M_PER_KM,
            L->climb_short ? "true" : "false", L->fuel_kg);
        if (k < size) k += perf_json("cruise", &L->cruise, out + k, size - k);
        PUT("}");
    }
    PUT("]}");
    if (k >= size) {
        k = size - 1u;
        out[k] = '\0';
    }
    return k;
}
#undef PUT
