/**
 * @file test_vision_missions.c
 * @brief Missions with the vision computer: obstacles the flight computers were not told of
 *        (hidden=1: in the world and in the camera pictures, not in the uploaded list) are found
 *        by the simulated vision unit, checked, exchanged and voted by the three lanes, kept, and
 *        flown round; an obstacle appearing inside the stopping distance; a camera failing in
 *        flight; false detections; first sightings much nearer than expected; a detection and
 *        the unit toggling at the thresholds. Each case prints its numbers (with how often each
 *        caution came, its voice messages and the plans) and checks them against numeric pass
 *        criteria. Requirements: HLR-FCS-300 to HLR-FCS-311 (docs/do178c/SRS-HLR.md section 24);
 *        design and safety argument: docs/design/sensed-obstacles.md.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "aural.h"
#include "commands.h"
#include "fcs_internal.h"
#include "mission.h"
#include "obstacles.h"
#include "phys_params.h"
#include "scenario.h"
#include "terrain.h"
#include "ut.h"
#include "world.h"

void suite_vision_missions(void);

static world_t W;

/** What a mission with sensed obstacles saw. */
typedef struct {
    double t;            /**< Time flown, s. */
    bool crashed;
    bool collided;       /**< The simulator reported a collision. */
    bool landed;         /**< The mission ended in LANDED. */
    double td_dist;      /**< Touchdown distance from the landing point, m (-1: none). */
    double closest;      /**< Least clearance of any part of the helicopter from an obstacle, m. */
    double kept_at;      /**< Clearance when lane A first kept a sensed obstacle, m (-1: never). */
    double kept_t;       /**< Time it did, s (-1: never). */
    double avoid_t;      /**< Time lane A started a plan round a sensed obstacle, s (-1: never). */
    double ready_t;      /**< Time the first such plan's path was ready, s (-1: never). */
    bool held;           /**< The FMS held a hover while avoiding (stopping short). */
    double held_gs;      /**< Least ground speed while that hold was kept, m/s. */
    double ahead_t;      /**< Time OBSTACLE AHEAD was first shown, s (-1: never). */
    double fail_t;       /**< Time VISION FAIL was first shown, s (-1: never). */
    bool no_path;        /**< FMS NO PATH shown. */
    bool vote_fault;     /**< FLT_VIS_VOTE seen in a lane. */
    bool set_differs;    /**< The lanes' kept sets differed for more than 1 s. */
    bool path_differs;   /**< The lanes' path CRCs differed while all were READY. */
    uint8_t kept_max;    /**< Most sensed obstacles kept by lane A. */
    double avoid_spd;    /**< Ground speed when the first plan round a sensed obstacle started, m/s. */
    double t_act[4];     /**< Time each command of the flight ran, s (0: not yet). */
    double stop_t;       /**< Stop the flight when the first command has run (fly), unless negative. */
    double gap_n;        /**< North where the aircraft crossed east 1800 m (the wall's line), m. */
    bool crossed;        /**< It has. */
    bool ghost;          /**< Watch the distance from the injected false obstacle. */
    bool target;         /**< Measure the range at which a box over the target is first kept. */
    double tgt_n, tgt_e; /**< The target's centre, m. */
    double tgt_half;     /**< Its largest half size, m. */
    double tgt_at;       /**< Distance from the aircraft to its near side when first kept, m (-1: never). */
    double tgt_t;        /**< Time it was, s (-1: never). */
    double tgt_out0;     /**< How far the target's footprint reached outside the kept boxes then, m (-1: never kept). */
    double tgt_out;      /**< The least it did afterwards, m: what the last plan round it had (-1: never kept). */
    uint8_t other_max;   /**< Most boxes kept by lane A that are over no obstacle of the world. */
    bool json_ok;        /**< The mission status's sensed object gave a box over the target. */
    double ghost_d;      /**< Least horizontal distance from its footprint, m. */
    bool ghost_kept;     /**< Lane A kept a box over the injected false obstacle. */
    bool prox;           /**< The FMS held its proximity hover (only the crew ends it). */
    uint8_t off_ids[32]; /**< Identities of the boxes lane A kept over no obstacle, a bit each. */
    unsigned off_n;      /**< How many identities: false obstacles kept in the whole flight. */
    double off_top;      /**< The highest top of one of them, m above mean sea level (-1e9: none). */
    unsigned close_n;    /**< Identities lane A found much nearer than expected (HLR-FCS-310). */
    uint8_t close_ids[32]; /**< Which, a bit each. */
    bool ghost_close;    /**< The injected false obstacle was one. */
    bool tgt_close;      /**< A box kept over the target came from one. */
    unsigned tgt_need;   /**< The pictures that identity had to be counted in. */
    unsigned ahead_n;    /**< Times OBSTACLE AHEAD came on (lane A). */
    double ahead_last;   /**< When it last came on, s (-1: never). */
    unsigned fail_n;     /**< Times VISION FAIL came on. */
    unsigned voice_n;    /**< Voice messages of those two cautions (sim/aural.c, as the cockpit sounds them). */
    unsigned plan_n;     /**< Planner jobs started by lane A's FMS. */
    bool was_ahead, was_fail, was_busy; /**< Their state at the last step. */
    aural_t aural;       /**< The aural sequencer fed with lane A's alerts. */
} vrun_t;

static void run(double s)
{
    uint64_t n = (uint64_t)(s * WORLD_STEPS_PER_S + 0.5);
    while (n-- > 0u) {
        world_step(&W);
        sim_tick(&W);
    }
}

static const fcs_fms_t *fms(int lane)
{
    return &W.lane[lane].fcs.p0.fms;
}

static const fcs_vis_t *vis(int lane)
{
    return &W.lane[lane].fcs.p0.vis;
}

static double gs(void)
{
    return hypot(W.heli.vel_ned[0], W.heli.vel_ned[1]);
}

static bool has_cas(int lane, int c)
{
    const msg_tlm_health_t *h = &W.lane[lane].tlm.health;
    int i;
    for (i = 0; i < h->n_cas && i < (int)FCS_CAS_MAX; i++) {
        if (h->cas[i] == (uint8_t)c) return true;
    }
    return false;
}

static bool fault_seen(int lane, fcs_fault_t code)
{
    const fcs_p2_t *p2 = &W.lane[lane].fcs.p2;
    uint8_t i;
    for (i = 0u; i < p2->n_faults; i++) {
        if (p2->faults[i].code == (uint16_t)code) return true;
    }
    return false;
}

/** The event ring holds an event containing this text. */
static int has_event(const char *text)
{
    uint32_t i;
    for (i = 0u; i < WORLD_EVENTS; i++) {
        if (strstr(W.ev[i].text, text) != NULL) return 1;
    }
    return 0;
}

static void cmd(const char *c)
{
    if (!sim_command(&W, c)) {
        printf("    command refused: %s\n", c);
        UT_ASSERT(0);
    }
}

/** Collective in the detent, then press FMS. */
static void engage(void)
{
    cmd("in 0 0 0.5 0");
    run(1.0);
    cmd("route engage");
}

/** Whether a mission flies with the obstacle lidar: as asked (lidar), or as the environment
    AZOS_VIS_LIDAR=on|off says, for the comparison of the missions with and without it
    (docs/design/night-sensing.md section 10). The aircraft is flown as fitted, the lidar on; a
    few missions fly the cameras alone, as the degraded mode after a lidar failure. */
static bool lidar_wanted(bool lidar)
{
    const char *e = getenv("AZOS_VIS_LIDAR");
    bool on = lidar;
    if (e != NULL && strcmp(e, "on") == 0) on = true;
    if (e != NULL && strcmp(e, "off") == 0) on = false;
    return on;
}

/** On the ground, heading east, the vision computer on, the lidar switched on or off
    (lidar_wanted), light and weather of a condition (clear, rain, dusk or dark, the evaluation's:
    tests/eval/vis_eval.c; night, 23:00 without a moon; rain_night, the rain at 23:00), an uploaded
    obstacle (pre: its command, NULL for none), the route loaded. */
static void setup_with(const char *cond, const char *pre, const char *route, bool lidar)
{
    char c[256];
    world_init(&W, "");
    cmd("start ground_run hdg=90");
    cmd("env cloud 1500 0");
    if (strcmp(cond, "rain") == 0 || strcmp(cond, "rain_night") == 0) {
        cmd("env cloud 600 0.9");
        cmd("env rain 1");
        cmd("env vis 4000");
        if (strcmp(cond, "rain_night") == 0) cmd("env time 23");
    } else if (strcmp(cond, "night") == 0) {
        cmd("env time 23");
    } else if (strcmp(cond, "dusk") == 0) {
        cmd("env time 19.3");
    } else if (strcmp(cond, "dark") == 0) {
        cmd("env time 19.6");
    } else {
        /* clear noon */
    }
    if (pre != NULL) cmd(pre);
    cmd("vision on");
    if (!lidar_wanted(lidar)) cmd("lidar off");
    (void)snprintf(c, sizeof(c), "route load %s", route);
    cmd(c);
    run(6.0); /* the unit starts and the lanes plan */
}

/** setup_with as fitted: the lidar on. */
static void setup(const char *cond, const char *pre, const char *route)
{
    setup_with(cond, pre, route, true);
}

static void vrun_reset(vrun_t *r)
{
    memset(r, 0, sizeof(*r));
    r->td_dist = -1.0;
    r->closest = 1e9;
    r->kept_at = -1.0;
    r->kept_t = -1.0;
    r->avoid_t = -1.0;
    r->ready_t = -1.0;
    r->held_gs = 1e9;
    r->ahead_t = -1.0;
    r->ahead_last = -1.0;
    r->fail_t = -1.0;
    r->ghost_d = 1e9;
    r->stop_t = -1.0;
    r->tgt_at = -1.0;
    r->tgt_t = -1.0;
    r->tgt_out0 = -1.0;
    r->off_top = -1e9;
    r->tgt_out = -1.0;
    aural_init(&r->aural);
}

/** A kept box of lane A is over an obstacle of the world (centre within its half size plus the
    box's and 20 m). */
static bool box_on(const fcs_vis_box_t *b, double n0, double e0, double half)
{
    double n, e;
    world_geo_local(&W, (double)b->pos.lat * SVU_DEG_PER_CODE, (double)b->pos.lon * SVU_DEG_PER_CODE, &n, &e);
    return hypot(n - n0, e - e0) <= half + (double)fmaxf(b->half_len, b->half_wid) + 20.0;
}

/** How far the target's footprint reaches outside the boxes lane A keeps: the largest distance of
    one of its corners from the nearest box, m (0: every corner is inside a box). The target is
    the obstacle of the world nearest to n0, e0, with its own length, width and heading (a wire: a
    line). The hidden space behind the face a sensor saw must be inside the boxes
    (docs/design/night-sensing.md section 5). */
static double target_outside(double n0, double e0)
{
    const fcs_vis_set_t *s = &vis(0)->set;
    const sim_obst_t *o = NULL;
    double worst = 0.0;
    uint16_t k;
    int c;
    for (k = 0u; k < W.obs.n; k++) {
        if (o == NULL || hypot(W.obs.o[k].n - n0, W.obs.o[k].e - e0) < hypot(o->n - n0, o->e - e0)) o = &W.obs.o[k];
    }
    if (o == NULL) return -1.0;
    for (c = 0; c < 4; c++) {
        const double al0 = ((c & 1) != 0) ? o->half_len : -o->half_len;
        const double ac0 = ((c & 2) != 0) ? o->half_wid : -o->half_wid;
        const double pn = o->n + al0 * o->c - ac0 * o->s;
        const double pe = o->e + al0 * o->s + ac0 * o->c;
        double best = 1e9;
        uint8_t i;
        for (i = 0u; i < s->n; i++) {
            const fcs_vis_box_t *b = &s->box[i];
            const double h = (double)b->hdg_deg * PHYS_D2R;
            double bn, be, al, ac, d;
            world_geo_local(&W, (double)b->pos.lat * SVU_DEG_PER_CODE, (double)b->pos.lon * SVU_DEG_PER_CODE, &bn, &be);
            al = fabs((pn - bn) * cos(h) + (pe - be) * sin(h)) - (double)b->half_len;
            ac = fabs(-(pn - bn) * sin(h) + (pe - be) * cos(h)) - (double)b->half_wid;
            d = hypot(al > 0.0 ? al : 0.0, ac > 0.0 ? ac : 0.0);
            if (d < best) best = d;
        }
        if (best > worst) worst = best;
    }
    return worst;
}

/** Boxes kept by lane A over no obstacle of the world; their identities recorded in r. */
static uint8_t boxes_off(vrun_t *r)
{
    const fcs_vis_set_t *s = &vis(0)->set;
    uint8_t i, n = 0u;
    for (i = 0u; i < s->n; i++) {
        bool on = false;
        uint16_t k;
        for (k = 0u; k < W.obs.n && !on; k++) {
            const sim_obst_t *o = &W.obs.o[k];
            on = box_on(&s->box[i], o->n, o->e, fmax(o->half_len, o->half_wid));
        }
        if (!on) {
            const uint8_t id = s->box[i].id;
            n++;
            if ((r->off_ids[id / 8u] & (uint8_t)(1u << (id % 8u))) == 0u) {
                double bn, be;
                r->off_ids[id / 8u] = (uint8_t)(r->off_ids[id / 8u] | (1u << (id % 8u)));
                r->off_n++;
                if ((double)s->box[i].top > r->off_top) r->off_top = (double)s->box[i].top;
                world_geo_local(&W, (double)s->box[i].pos.lat * SVU_DEG_PER_CODE, (double)s->box[i].pos.lon * SVU_DEG_PER_CODE,
                                &bn, &be);
                printf("    false obstacle %u at %.1f s: N %.0f E %.0f, %.0f x %.0f m, top %.0f m%s; aircraft N %.0f E %.0f "
                       "at %.0f m\n",
                       (unsigned)id, r->t, bn, be, 2.0 * (double)s->box[i].half_len, 2.0 * (double)s->box[i].half_wid,
                       (double)s->box[i].top, s->box[i].open ? " (open)" : "", W.heli.pos[AX_X], W.heli.pos[AX_Y],
                       -W.heli.pos[AX_Z]);
            }
        }
        if (W.vis.ghost_s > 0.0 && box_on(&s->box[i], W.vis.ghost_n, W.vis.ghost_e, SVU_GHOST_HALF_M)) r->ghost_kept = true;
    }
    return n;
}

/** One step watched. */
static void watch(vrun_t *r, double *set_bad_s)
{
    const double dt = 1.0 / WORLD_STEPS_PER_S;
    const fcs_fms_t *f = fms(0);
    bool ready = true;
    bool same = true;
    int i;
    if (W.heli.crashed) r->crashed = true;
    if (W.obs.collided) r->collided = true;
    if (!isnan(W.obs.closest) && W.obs.closest < r->closest) r->closest = W.obs.closest;
    if (vis(0)->set.n > 0u && r->kept_t < 0.0) {
        r->kept_t = r->t;
        r->kept_at = isnan(W.obs.closest) ? -1.0 : W.obs.closest;
    }
    if (vis(0)->set.n > r->kept_max) r->kept_max = vis(0)->set.n;
    if (f->sen_avoid && r->avoid_t < 0.0) {
        r->avoid_t = r->t;
        r->avoid_spd = gs();
    }
    if (r->avoid_t >= 0.0 && r->ready_t < 0.0 && !f->sen_avoid && f->pstate == PATH_READY) r->ready_t = r->t;
    if (f->sen_avoid && f->ph_hold == FMS_PH_PLAN) {
        r->held = true;
        if (gs() < r->held_gs) r->held_gs = gs();
    }
    if (has_cas(0, CAS_OBST_AHEAD) && r->ahead_t < 0.0) r->ahead_t = r->t;
    if (has_cas(0, CAS_VISION_FAIL) && r->fail_t < 0.0) r->fail_t = r->t;
    if (has_cas(0, CAS_OBST_AHEAD) && !r->was_ahead) {
        r->ahead_n++;
        r->ahead_last = r->t;
    }
    if (has_cas(0, CAS_VISION_FAIL) && !r->was_fail) r->fail_n++;
    if (f->plan.state == (uint8_t)PLN_BUSY && !r->was_busy) r->plan_n++;
    r->was_ahead = has_cas(0, CAS_OBST_AHEAD);
    r->was_fail = has_cas(0, CAS_VISION_FAIL);
    r->was_busy = f->plan.state == (uint8_t)PLN_BUSY;
    {
        /* the voice messages, as sim/sitl_main.c feeds the sequencer from the lane's alerts */
        const msg_tlm_health_t *hl = &W.lane[0].tlm.health;
        aural_cas_t cas[FCS_CAS_MAX];
        int n = 0;
        for (i = 0; i < (int)hl->n_cas && i < (int)FCS_CAS_MAX; i++) {
            if (hl->cas[i] < (uint8_t)CAS_COUNT) {
                cas[n].msg = hl->cas[i];
                cas[n].level = (uint8_t)fcs_cas_table()[hl->cas[i]].level;
                cas[n].unack = (hl->cas_unack & (1u << i)) != 0u;
                n++;
            }
        }
        if (aural_step(&r->aural, r->t, false, (W.annunc.aural <= (uint8_t)CAS_COUNT) ? W.annunc.aural : 0u, cas, n) &&
            (r->aural.msg == (uint8_t)CAS_OBST_AHEAD || r->aural.msg == (uint8_t)CAS_VISION_FAIL)) {
            r->voice_n++;
        }
    }
    if (has_cas(0, CAS_FMS_NO_PATH)) r->no_path = true;
    if (f->ph_hold == (uint8_t)FMS_PH_PROX) r->prox = true;
    for (i = 0; i < (int)FVS_TRK_MAX; i++) {
        const fcs_vis_trk_t *k = &vis(0)->trk[i];
        if (k->id == 0u || k->close == 0u) continue;
        if ((r->close_ids[k->id / 8u] & (uint8_t)(1u << (k->id % 8u))) == 0u) {
            r->close_ids[k->id / 8u] = (uint8_t)(r->close_ids[k->id / 8u] | (1u << (k->id % 8u)));
            r->close_n++;
        }
        if (k->id == (uint8_t)SVU_GHOST_ID) r->ghost_close = true;
        if (r->target && k->box != 0u && k->box <= vis(0)->set.n &&
            box_on(&vis(0)->set.box[k->box - 1u], r->tgt_n, r->tgt_e, r->tgt_half)) {
            r->tgt_close = true;
            r->tgt_need = k->need;
        }
    }
    for (i = 0; i < (int)HAL_LANES; i++) {
        if (fault_seen(i, FLT_VIS_VOTE)) r->vote_fault = true;
        ready = ready && fms(i)->pstate == PATH_READY;
        same = same && vis(i)->set.crc == vis(0)->set.crc;
    }
    if (ready) {
        for (i = 1; i < (int)HAL_LANES; i++) {
            if (fms(i)->path_crc != f->path_crc) r->path_differs = true;
        }
    }
    *set_bad_s = same ? 0.0 : *set_bad_s + dt;
    if (*set_bad_s > 1.0) r->set_differs = true;
    if (!r->crossed && W.heli.pos[AX_Y] >= 1800.0) {
        r->crossed = true;
        r->gap_n = W.heli.pos[AX_X];
    }
    if (r->target && r->tgt_t >= 0.0 && !r->json_ok) {
        /* the station's view: read as it reads the status, every step */
        static char js[2048];
        const char *b;
        (void)sim_vision_sensed_json(&W, 0u, js, sizeof(js));
        b = strstr(js, "\"boxes\":[{");
        while (b != NULL && !r->json_ok) {
            unsigned id;
            double n, e;
            if (sscanf(b + 1, "%*[^{]{\"id\":%u,\"n\":%lf,\"e\":%lf", &id, &n, &e) == 3 &&
                hypot(n - r->tgt_n, e - r->tgt_e) < r->tgt_half + 60.0) {
                r->json_ok = true;
            }
            b = strstr(b + 1, "},{");
        }
    }
    if (r->target && r->tgt_t < 0.0) {
        const fcs_vis_set_t *s = &vis(0)->set;
        uint8_t i;
        for (i = 0u; i < s->n; i++) {
            if (box_on(&s->box[i], r->tgt_n, r->tgt_e, r->tgt_half)) {
                r->tgt_t = r->t;
                r->tgt_at = hypot(W.heli.pos[AX_X] - r->tgt_n, W.heli.pos[AX_Y] - r->tgt_e) - r->tgt_half;
                break;
            }
        }
    }
    if (r->target && r->tgt_t >= 0.0 && vis(0)->set.n > 0u) {
        const double out = target_outside(r->tgt_n, r->tgt_e);
        if (r->tgt_out0 < 0.0) r->tgt_out0 = out;
        if (r->tgt_out < 0.0 || out < r->tgt_out) r->tgt_out = out;
    }
    {
        uint8_t off = boxes_off(r);
        if (off > r->other_max) r->other_max = off;
    }
    if (r->ghost && W.vis.ghost_s > 0.0) {
        double dn = fabs(W.heli.pos[AX_X] - W.vis.ghost_n) - SVU_GHOST_HALF_M;
        double de = fabs(W.heli.pos[AX_Y] - W.vis.ghost_e) - SVU_GHOST_HALF_M;
        double d = hypot(dn > 0.0 ? dn : 0.0, de > 0.0 ? de : 0.0);
        if (d < r->ghost_d) r->ghost_d = d;
    }
}

/** A command run in a flight. */
typedef struct {
    double t;            /**< Time from the engagement, s (or, with at_e > 0, when east passes at_e). */
    double at_e;         /**< Run when the aircraft passes this east, m (0: at the time). */
    const char *cmd;
} vact_t;

/** Fly until LANDED, a crash or tmax (from the start of the run, s), running the commands when
    their time or place comes; with stop_t not negative, stop once the first has run. */
static void fly(vrun_t *r, double tmax, const vact_t *act, int n_act)
{
    const double dt = 1.0 / WORLD_STEPS_PER_S;
    double set_bad = 0.0;
    bool was_air = !W.heli.wow;
    int done = 0;
    while (r->t < tmax) {
        const fcs_fms_t *f = fms(0);
        world_step(&W);
        sim_tick(&W);
        r->t += dt;
        while (done < n_act && ((act[done].at_e > 0.0) ? (W.heli.pos[AX_Y] >= act[done].at_e) : (r->t >= act[done].t))) {
            printf("    %.1f s, east %.0f m, %.1f m/s: %s\n", r->t, W.heli.pos[AX_Y], gs(), act[done].cmd);
            cmd(act[done].cmd);
            if (done < (int)UT_COUNT(r->t_act)) r->t_act[done] = r->t;
            done++;
        }
        watch(r, &set_bad);
        if (r->crashed) break;
        if (done > 0 && r->stop_t >= 0.0) break;
        if (!W.heli.wow) was_air = true;
        if (was_air && W.heli.wow && f->phase == FMS_LANDED) {
            const fcs_wpt_t *lp = &f->route.wpt[f->route.n - 1u];
            r->landed = true;
            r->td_dist = hypot(W.heli.pos[AX_X] - lp->n, W.heli.pos[AX_Y] - lp->e);
            break;
        }
    }
}

static void report(const char *name, const vrun_t *r)
{
    printf("    %s: %.0f s%s%s, closest %.1f m, kept at %.0f m (%.1f s, at most %u kept), plan round at %.1f s from "
           "%.1f m/s (path at %.1f s), %s, least speed in it %.1f m/s, OBSTACLE AHEAD %.1f s, VISION FAIL %.1f s, "
           "touchdown %.1f m%s%s%s%s\n",
           name, r->t, r->crashed ? ", CRASHED" : "", r->collided ? ", COLLIDED" : "", r->closest > 1e8 ? -1.0 : r->closest,
           r->kept_at, r->kept_t, (unsigned)r->kept_max, r->avoid_t, r->avoid_spd, r->ready_t,
           r->held ? "held a hover" : "no hold", r->held_gs > 1e8 ? -1.0 : r->held_gs, r->ahead_t, r->fail_t,
           r->td_dist, r->no_path ? ", FMS NO PATH" : "", r->vote_fault ? ", VISION VOTE" : "",
           r->set_differs ? ", kept sets differ" : "", r->path_differs ? ", paths differ" : "");
    if (r->target) {
        printf("    target kept at %.0f m from its near side (%.1f s); its footprint outside the kept boxes by %.1f m then, "
               "%.1f m at the least\n",
               r->tgt_at, r->tgt_t, r->tgt_out0, r->tgt_out);
    }
    printf("    false obstacles kept: %u in the flight, at most %u at once; FMS proximity hover: %s; first sightings much "
           "nearer than expected: %u\n",
           r->off_n, (unsigned)r->other_max, r->prox ? "yes" : "no", r->close_n);
    printf("    OBSTACLE AHEAD came %u times (the last at %.1f s), VISION FAIL %u times, their voice messages %u; planner "
           "jobs %u\n",
           r->ahead_n, r->ahead_last, r->fail_n, r->voice_n, r->plan_n);
}

/** The checks every mission that should reach its landing point passes. */
static void check_reached(const vrun_t *r, double clear_min)
{
    UT_ASSERT(!r->crashed);
    UT_ASSERT(!r->collided);
    UT_ASSERT(r->landed);
    UT_ASSERT(r->td_dist >= 0.0 && r->td_dist < 3.0);
    UT_ASSERT(r->closest >= clear_min);
    UT_ASSERT(!r->vote_fault);
    UT_ASSERT(!r->set_differs);
    UT_ASSERT(!r->path_differs);
}

/* ---- Cases ------------------------------------------------------------------------------------ */

/** The route of the missions: 100 m up, 30 m/s, east to a landing 4.5 km away. */
#define ROUTE_EAST "0,3000,100,30,flyby 0,4500,0,20,land"

/**
 * A 40 m block 160 m high, hidden from the flight computers, on the route 1.8 km east, in a
 * condition: the vision computer finds it, the lanes keep it, the FMS plans round it and lands.
 * Pass: no collision; clearance from it at least 20 m; kept at least kept_min m before it;
 * OBSTACLE AHEAD shown; no VISION FAIL; the lanes agree; landed within 3 m, without the FMS's
 * proximity hover.
 */
static void hidden_block(const char *cond, double kept_min, bool lidar)
{
    vrun_t r;
    char name[64];
    setup_with(cond, NULL, ROUTE_EAST, lidar);
    cmd("obs add block n=0 e=1800 len=40 wid=40 height=160 hidden=1");
    UT_EQ(W.mis.obst_up.n, 0);
    engage();
    vrun_reset(&r);
    r.target = true;
    r.tgt_n = 0.0;
    r.tgt_e = 1800.0;
    r.tgt_half = 20.0;
    (void)snprintf(name, sizeof(name), "hidden block, %s%s", cond, lidar_wanted(lidar) ? "" : ", cameras alone");
    fly(&r, 500.0, NULL, 0);
    report(name, &r);
    check_reached(&r, 20.0);
    UT_ASSERT(!r.prox);
    UT_ASSERT(r.tgt_at >= kept_min);
    /* with the lidar the hidden space behind the face it saw is in the box from the first report:
       the box is never smaller than what has not been seen (night-sensing.md section 5) */
    if (lidar_wanted(lidar)) UT_ASSERT(r.tgt_out0 >= 0.0 && r.tgt_out0 <= 1.0);
    UT_ASSERT(r.json_ok); /* the mission status showed it (TE-VIS-008) */
    UT_ASSERT(r.avoid_t >= 0.0);
    UT_ASSERT(r.ahead_t >= 0.0);
    UT_ASSERT(r.fail_t < 0.0);
    UT_ASSERT(!r.no_path);
    UT_ASSERT(!has_event("Vision computer reset"));
}

/**
 * @verifies HLR-FCS-300 HLR-FCS-301 HLR-FCS-302 HLR-FCS-303 HLR-FCS-304 HLR-FCS-305 HLR-FCS-307
 *           HLR-HAL-102
 * Clear noon: the block is kept 250 m or more before it (the evaluation's first report of a 20 m
 * building at 30 m/s: 526 m; the lanes add 3 pictures).
 */
static void s_block_clear(void)
{
    hidden_block("clear", 250.0, true);
}

/**
 * @verifies HLR-FCS-302 HLR-FCS-305 HLR-FCS-310
 * Rain (cloud at 600 m, 4 km visibility): the reports come later (the evaluation: 346 m for a 20 m
 * building at 30 m/s), so the kept range asked is 200 m. Rain's false obstacles depend on the
 * platform's rounding; before HLR-FCS-310, on the Linux build, one first reported 40 m ahead on
 * the descent was kept and held the aircraft in the FMS's proximity hover. It must now land.
 */
static void s_block_rain(void)
{
    hidden_block("rain", 200.0, true);
}

/**
 * @verifies HLR-FCS-302 HLR-FCS-305
 * Dusk (19:18, the sun low): kept 200 m or more before it.
 */
static void s_block_dusk(void)
{
    hidden_block("dusk", 200.0, true);
}

/**
 * @verifies HLR-FCS-308 HLR-FCS-300
 * Too dark (19:36), the lidar switched off: the pictures fail the vision computer's picture check
 * from the start, so its reports are never valid: VISION FAIL comes on before take-off, 10 s
 * after the unit's first report (FVS_START_MS) plus 1 s; nothing is kept. Pass: VISION FAIL from
 * 10 to 14 s after the unit is switched on. (With the lidar on: s_dark_lidar.)
 */
static void s_too_dark(void)
{
    double t, on = -1.0;
    world_init(&W, "");
    cmd("start ground_run hdg=90");
    cmd("env cloud 1500 0");
    cmd("env time 19.6");
    cmd("vision on");
    cmd("lidar off");
    for (t = 0.0; t < 20.0 && on < 0.0; t += 0.1) {
        run(0.1);
        if (has_cas(0, CAS_VISION_FAIL)) on = t + 0.1;
    }
    {
        const hal_vis_report_t *rp = sim_vision_report(&W, 0u);
        printf("    VISION FAIL %.1f s after the unit was switched on; unit running %d, link A %u reports (%u refused), "
               "last status 0x%02x; lane A heard %d, voted %d, valid %d, kept %u, lane state %u\n",
               on, W.vis.running ? 1 : 0, (unsigned)W.vis.link[0].good, (unsigned)W.vis.link[0].bad,
               rp != NULL ? (unsigned)rp->status : 0u, vis(0)->heard ? 1 : 0, vis(0)->talked ? 1 : 0,
               vis(0)->seen ? 1 : 0, (unsigned)vis(0)->set.n, (unsigned)W.lane[0].fcs.p0.state);
    }
    UT_ASSERT(on >= 10.0 && on <= 14.0);
    UT_ASSERT(!vis(0)->seen);
    UT_EQ(vis(0)->set.n, 0u);
}

/**
 * @verifies HLR-FCS-303 HLR-FCS-304 HLR-FCS-305
 * A wall 160 m high across the route 1.8 km east, two hidden halves with a 160 m gap from 10 m
 * south of the route's line to 150 m north of it: the end of the southern half, widened by the
 * sensed box's error (vision.md section 2: 16 to 53 m at these ranges) and the planner's 25 m
 * margin, lies across the path, so the FMS plans again, through the gap. Pass: a plan round a
 * sensed obstacle; OBSTACLE AHEAD; through the gap (crossing the wall's line at least 15 m from
 * either end); no collision; clearance from the walls at least 15 m; landed within 3 m; the
 * lanes agree.
 */
static void s_wall_gap(void)
{
    vrun_t r;
    setup("clear", NULL, ROUTE_EAST);
    cmd("obs add wall n1=-400 e1=1800 n2=-10 e2=1800 thick=5 height=160 hidden=1");
    cmd("obs add wall n1=150 e1=1800 n2=500 e2=1800 thick=5 height=160 hidden=1");
    engage();
    vrun_reset(&r);
    fly(&r, 600.0, NULL, 0);
    report("wall with a gap", &r);
    printf("    crossed the wall's line %.0f m north of the route's line (the gap: -10 to 150 m)\n", r.gap_n);
    check_reached(&r, 15.0);
    UT_ASSERT(r.gap_n >= -10.0 + 15.0 && r.gap_n <= 150.0 - 15.0);
    UT_ASSERT(r.avoid_t >= 0.0);
    UT_ASSERT(r.ahead_t >= 0.0);
}

/**
 * @verifies HLR-FCS-306 HLR-FCS-305 HLR-FCS-307
 * An obstacle appearing 250 m ahead in cruise at 30 m/s, inside the stopping distance (30 + 300
 * + 30 m): the FMS holds a hover while it plans and flies the new path from where it is. Pass: no
 * collision; clearance from it at least 10 m; OBSTACLE AHEAD within 3 s of its appearing; the
 * plan round it started within 3 s; landed within 3 m.
 */
static void s_late_obstacle(void)
{
    static const vact_t act[] = { { 0.0, 1200.0, "obs add block n=0 e=1465 len=30 wid=30 height=160 hidden=1" } };
    vrun_t r;
    double t_add;
    setup("clear", NULL, ROUTE_EAST);
    engage();
    vrun_reset(&r);
    fly(&r, 500.0, act, (int)UT_COUNT(act));
    report("late obstacle", &r);
    t_add = r.t_act[0];
    printf("    appeared at %.1f s: kept after %.1f s, plan after %.1f s, OBSTACLE AHEAD after %.1f s\n", t_add,
           r.kept_t - t_add, r.avoid_t - t_add, r.ahead_t - t_add);
    check_reached(&r, 10.0);
    UT_ASSERT(t_add > 0.0);
    UT_ASSERT(r.ahead_t >= t_add && r.ahead_t - t_add <= 3.0);
    UT_ASSERT(r.avoid_t >= t_add && r.avoid_t - t_add <= 3.0);
}

/**
 * @verifies HLR-FCS-308 HLR-FCS-303 HLR-FCS-304
 * The lidar switched off; the left camera fails in cruise after a hidden block 2.4 km east has
 * been kept, with an uploaded block 300 m south of the route: VISION FAIL comes on; the kept
 * block and the uploaded one stay in every lane's map and the FMS still flies round the kept one.
 * Pass: VISION FAIL within 2 s of the failure; kept and uploaded obstacles in the map the same
 * after it; no collision; clearance from the hidden block at least 20 m; landed within 3 m. (With
 * the lidar on: s_camera_fail_lidar.)
 */
static void s_camera_fail(void)
{
    static const vact_t act[] = { { 0.0, 2150.0, "cam fault left fail" } };
    vrun_t r;
    uint8_t kept, up, map_n;
    uint32_t crc;
    double t_fail;
    int i;
    setup_with("clear", "obs add block n=-300 e=1500 len=60 wid=60 height=150", ROUTE_EAST, false);
    cmd("lidar off"); /* whatever AZOS_VIS_LIDAR says: the cameras' failure is the subject */
    UT_EQ(W.mis.obst_up.n, 1);
    cmd("obs add block n=0 e=2400 len=40 wid=40 height=160 hidden=1");
    engage();
    vrun_reset(&r);
    r.stop_t = 0.0;
    fly(&r, 200.0, act, (int)UT_COUNT(act)); /* stops when the camera has failed */
    t_fail = r.t_act[0];
    UT_ASSERT(t_fail > 0.0);
    kept = vis(0)->set.n;
    crc = vis(0)->set.crc;
    up = fms(0)->map_up;
    map_n = fms(0)->map.n;
    printf("    at the failure: %u kept, %u uploaded in the map, %u in all\n", (unsigned)kept, (unsigned)up,
           (unsigned)map_n);
    UT_ASSERT(kept >= 1u);
    UT_EQ(up, 1u);
    r.stop_t = -1.0;
    fly(&r, r.t + 5.0, NULL, 0);
    printf("    5 s after it: VISION FAIL %.1f s after the failure; kept %u (set CRC %s), map %u (%u uploaded)\n",
           r.fail_t - t_fail, (unsigned)vis(0)->set.n, vis(0)->set.crc == crc ? "the same" : "changed",
           (unsigned)fms(0)->map.n, (unsigned)fms(0)->map_up);
    UT_ASSERT(r.fail_t >= t_fail && r.fail_t - t_fail <= 2.0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_EQ(vis(i)->set.n, kept);
        UT_EQ(vis(i)->set.crc, crc);
        UT_EQ(fms(i)->map_up, up);
        UT_EQ(fms(i)->map.n, map_n);
        UT_ASSERT(fault_seen(i, FLT_VIS_FAIL));
    }
    fly(&r, 600.0, NULL, 0);
    report("camera failure", &r);
    check_reached(&r, 20.0);
}

/**
 * @verifies HLR-FCS-302
 * A false obstacle 350 m ahead in the reports for 0.25 s (two or three pictures, under 300 ms):
 * never confirmed. Pass: nothing kept; no plan round it; no OBSTACLE AHEAD; the path the same;
 * landed within 3 m.
 */
static void s_ghost_brief(void)
{
    static const vact_t act[] = { { 0.0, 1200.0, "vision ghost 350 0.25" } };
    vrun_t r;
    uint32_t crc;
    setup("clear", NULL, ROUTE_EAST);
    engage();
    crc = fms(0)->path_crc;
    vrun_reset(&r);
    fly(&r, 500.0, act, (int)UT_COUNT(act));
    report("brief false detection", &r);
    printf("    false obstacle in %u reports\n", (unsigned)W.vis.ghost_sent);
    UT_ASSERT(W.vis.ghost_sent > 0u);
    UT_ASSERT(has_event("Vision false obstacle"));
    check_reached(&r, 0.0);
    UT_EQ(r.kept_max, 0u);
    UT_ASSERT(r.avoid_t < 0.0);
    UT_ASSERT(r.ahead_t < 0.0);
    UT_EQ(fms(0)->path_crc, crc);
}

/**
 * @verifies HLR-FCS-302 HLR-FCS-303 HLR-FCS-305
 * A false obstacle 380 m ahead that stays in the reports for 20 s: the lanes cannot tell it from
 * a real one, so they keep it and fly round it (the careful side). Pass: kept; plan round it;
 * OBSTACLE AHEAD; the aircraft's least distance from its footprint at least 20 m; landed within
 * 3 m; the lanes agree.
 */
static void s_ghost_persistent(void)
{
    static const vact_t act[] = { { 0.0, 1200.0, "vision ghost 380 20" } };
    vrun_t r;
    setup("clear", NULL, ROUTE_EAST);
    engage();
    vrun_reset(&r);
    r.ghost = true;
    fly(&r, 500.0, act, (int)UT_COUNT(act));
    report("lasting false detection", &r);
    printf("    least distance from the false obstacle's footprint %.1f m\n", r.ghost_d);
    check_reached(&r, 0.0);
    UT_ASSERT(r.kept_max >= 1u);
    UT_ASSERT(r.avoid_t >= 0.0);
    UT_ASSERT(r.ahead_t >= 0.0);
    UT_ASSERT(r.ghost_d >= 20.0);
}

/**
 * @verifies HLR-FCS-310 HLR-FCS-302
 * The rain finding as a regression mission: rain, no obstacle; on the descent a false obstacle
 * 40 m ahead with the confidence of a map cell just confirmed (50 %) that does not rise, as rain's
 * false obstacles do, lasting the rest of the flight (the simulator's injected one, so that it
 * comes on every platform). It comes much nearer than the unit sees at, so the lanes ask for a
 * confidence of 60 % and do not believe it. Pass: no box kept over it; no FMS proximity hover; no
 * collision; landed within 3 m; the lanes agree.
 */
static void s_rain_descent(void)
{
    static const vact_t act[] = { { 0.0, 3600.0, "vision ghost 40 300 50" } }; /* on the descent, at 20 m/s */
    vrun_t r;
    setup("rain", NULL, ROUTE_EAST);
    engage();
    vrun_reset(&r);
    r.ghost = true;
    fly(&r, 500.0, act, (int)UT_COUNT(act));
    report("rain on the descent, a weak false obstacle close ahead", &r);
    printf("    false obstacle in %u reports; much nearer than expected: %s; least distance from its footprint %.1f m; "
           "kept over it: %s\n",
           (unsigned)W.vis.ghost_sent, r.ghost_close ? "yes" : "no", r.ghost_d, r.ghost_kept ? "yes" : "no");
    UT_ASSERT(r.t_act[0] > 0.0);
    UT_ASSERT(W.vis.ghost_sent > 0u);
    UT_ASSERT(r.ghost_close);
    UT_ASSERT(!r.ghost_kept);
    UT_ASSERT(!r.prox);
    check_reached(&r, 0.0);
}

/** The close-obstacle mission in a condition, the block moved d m along the route (east) and n m
    north. */
static void close_real(const char *name, const char *cond, double d, double n, bool lidar)
{
    static char cmd[96];
    vact_t act[1];
    vrun_t r;
    double t_add;
    (void)snprintf(cmd, sizeof(cmd), "obs add block n=%.1f e=%.1f len=30 wid=30 height=160 hidden=1", n, 3850.0 + d);
    act[0].t = 0.0;
    act[0].at_e = 3685.0 + d;
    act[0].cmd = cmd;
    setup_with(cond, NULL, ROUTE_EAST, lidar);
    engage();
    vrun_reset(&r);
    r.target = true;
    r.tgt_n = n;
    r.tgt_e = 3850.0 + d;
    r.tgt_half = 15.0;
    fly(&r, 500.0, act, (int)UT_COUNT(act));
    report(name, &r);
    t_add = r.t_act[0];
    printf("    appeared at %.1f s: kept after %.1f s (from a first sighting much nearer than expected: %s, %u pictures "
           "asked), plan after %.1f s, OBSTACLE AHEAD after %.1f s\n",
           t_add, r.kept_t - t_add, r.tgt_close ? "yes" : "no", r.tgt_need, r.avoid_t - t_add, r.ahead_t - t_add);
    UT_ASSERT(t_add > 0.0);
    UT_ASSERT(r.tgt_close);
    UT_ASSERT(r.kept_t >= t_add && r.kept_t - t_add <= 2.0);
    UT_ASSERT(r.avoid_t >= t_add);
    UT_ASSERT(r.ahead_t >= t_add);
    check_reached(&r, PLN_PROX_D);
}

/**
 * @verifies HLR-FCS-310 HLR-FCS-305 HLR-FCS-306
 * A real obstacle appearing close ahead on the descent (as from behind another, or over a
 * crest): a 30 m block 160 m high appears, hidden from the flight computers, its near side 150 m
 * ahead at 20 m/s, in clear air. It comes much nearer than the unit sees at, so the lanes ask for
 * a confidence of 60 %: the unit keeps seeing it, so it is believed as soon as it would have been
 * and flown round. Pass: kept within 2 s of appearing; a plan round it; OBSTACLE AHEAD; no
 * collision; clearance at least PLN_PROX_D (15 m, no proximity hover); landed within 3 m.
 * AZOS_CLOSE_D and AZOS_CLOSE_N (m) move the block along and across the route, for
 * tools/obstacle_sweep.py.
 */
static void s_close_real(void)
{
    const char *d = getenv("AZOS_CLOSE_D");
    const char *n = getenv("AZOS_CLOSE_N");
    close_real("an obstacle appearing close ahead on the descent", "clear", (d != NULL) ? strtod(d, NULL) : 0.0,
               (n != NULL) ? strtod(n, NULL) : 0.0, true);
}

/**
 * @verifies HLR-FCS-305 HLR-FCS-306 HLR-FCS-125
 * The same, the block 8 m nearer along the route. Planned from where the aircraft was, with the
 * L1 point before a small turn run on round the turn's circle, this one was flown 13 m inside its
 * path and stopped in the proximity hover 10.7 m from the block (tools/obstacle_sweep.py). Pass:
 * as the case above.
 */
static void s_close_nearer(void)
{
    close_real("an obstacle appearing close ahead on the descent, 8 m nearer", "clear", -8.0, 0.0, true);
}

/* ---- Night: the obstacle lidar (docs/design/night-sensing.md) ------------------------------------ */

/**
 * @verifies HLR-FCS-302 HLR-FCS-305 HLR-VIS-052 HLR-VIS-057 HLR-VIS-058
 * The hidden block at night (23:00, no moon): the cameras see nothing, the lidar finds it. Pass: as
 * in daylight, kept 250 m or more before it.
 */
static void s_block_night(void)
{
    hidden_block("night", 250.0, true);
}

/**
 * @verifies HLR-FCS-302 HLR-FCS-305
 * Degraded mode: the hidden block at clear noon with the cameras alone (the lidar off or failed).
 * Pass: as with both sensors.
 */
static void s_block_clear_cams(void)
{
    hidden_block("clear", 250.0, false);
}

/**
 * @verifies HLR-FCS-302 HLR-FCS-305 HLR-FCS-310
 * Degraded mode: the hidden block in the rain with the cameras alone. Pass: as with both sensors.
 */
static void s_block_rain_cams(void)
{
    hidden_block("rain", 200.0, false);
}

/**
 * @verifies HLR-FCS-302 HLR-FCS-305
 * Degraded mode: the hidden block at dusk (19:18) with the cameras alone, as the dusk mission was
 * flown before the lidar. Pass: as with both sensors.
 */
static void s_block_dusk_cams(void)
{
    hidden_block("dusk", 200.0, false);
}

/**
 * @verifies HLR-FCS-302 HLR-FCS-305 HLR-VIS-053 HLR-VIS-055
 * The hidden block at night in the rain (cloud at 600 m, 4 km visibility): the lidar's reach is
 * shorter and its drops are not obstacles. Pass: kept 200 m or more before it, no false obstacle
 * held the aircraft (no proximity hover).
 */
static void s_block_rain_night(void)
{
    hidden_block("rain_night", 200.0, true);
}

/**
 * @verifies HLR-FCS-310 HLR-FCS-305 HLR-FCS-306 HLR-VIS-052 HLR-VIS-057
 * The obstacle appearing close ahead on the descent, at night: the lidar alone. Pass: as in
 * daylight.
 */
static void s_close_night(void)
{
    close_real("an obstacle appearing close ahead on the descent, at night", "night", 0.0, 0.0, true);
}

/**
 * @verifies HLR-FCS-308 HLR-FCS-361 HLR-VIS-056 HLR-VIS-058
 * Too dark for the cameras (19:36) with the lidar on: the reports are valid by the lidar, so
 * neither VISION FAIL nor LIDAR FAIL comes in 20 s on the pad; the lanes take the unit as seen and
 * the telemetry says the lidar is used, not the cameras.
 */
static void s_dark_lidar(void)
{
    double t;
    bool fail = false;
    world_init(&W, "");
    cmd("start ground_run hdg=90");
    cmd("env cloud 1500 0");
    cmd("env time 19.6");
    cmd("vision on");
    for (t = 0.0; t < 20.0; t += 0.1) {
        run(0.1);
        if (has_cas(0, CAS_VISION_FAIL) || has_cas(0, CAS_LIDAR_FAIL)) fail = true;
    }
    {
        const hal_vis_report_t *rp = sim_vision_report(&W, 0u);
        fcs_vis_tlm_t tl;
        fcs_vis_tlm(vis(0), &tl);
        printf("    20 s at 19:36 with the lidar: an alert %s; last status 0x%02x; lane A valid %d, telemetry flags 0x%02x\n",
               fail ? "came" : "did not come", rp != NULL ? (unsigned)rp->status : 0u, vis(0)->seen ? 1 : 0, (unsigned)tl.flags);
        UT_ASSERT(!fail);
        UT_ASSERT(vis(0)->seen);
        UT_ASSERT(rp != NULL && (rp->status & HAL_VIS_ST_LIDAR) != 0u && (rp->status & HAL_VIS_ST_VALID) != 0u);
        UT_ASSERT((tl.flags & FVS_TLM_LIDAR) != 0u);
        UT_EQ(tl.flags & FVS_TLM_CAMS, 0u);
    }
}

/**
 * @verifies HLR-FCS-308 HLR-FCS-303 HLR-VIS-057 HLR-VIS-058
 * s_camera_fail with the lidar on (daylight): the left camera fails after the hidden block has
 * been kept; the reports stay valid by the lidar, so VISION FAIL does not come; the kept block
 * stays and is flown round. Pass: no VISION FAIL or LIDAR FAIL; no collision; clearance at least
 * 20 m; landed within 3 m.
 */
static void s_camera_fail_lidar(void)
{
    static const vact_t act[] = { { 0.0, 2150.0, "cam fault left fail" } };
    vrun_t r;
    setup_with("clear", "obs add block n=-300 e=1500 len=60 wid=60 height=150", ROUTE_EAST, true);
    cmd("obs add block n=0 e=2400 len=40 wid=40 height=160 hidden=1");
    engage();
    vrun_reset(&r);
    fly(&r, 600.0, act, (int)UT_COUNT(act));
    report("camera failure, the lidar on", &r);
    check_reached(&r, 20.0);
    UT_ASSERT(r.t_act[0] > 0.0);
    UT_ASSERT(r.fail_t < 0.0);
    UT_ASSERT(!fault_seen(0, FLT_VIS_LIDAR));
    UT_ASSERT(r.avoid_t >= 0.0);
}

/**
 * @verifies HLR-FCS-308 HLR-FCS-361 HLR-FCS-303 HLR-VIS-054 HLR-VIS-057
 * At night the lidar fails in cruise after the hidden block 2.4 km east has been kept: with the
 * cameras blind in the dark, LIDAR FAIL and VISION FAIL both come; the kept block stays and is
 * flown round. Pass: both within 2 s of the failure; the kept set unchanged by it; no collision;
 * clearance at least 20 m; landed within 3 m.
 */
static void s_lidar_fail_night(void)
{
    static const vact_t act[] = { { 0.0, 2150.0, "lidar fault fail" } };
    vrun_t r;
    double t_fail, t_lid = -1.0;
    uint8_t kept;
    uint32_t crc;
    setup_with("night", NULL, ROUTE_EAST, true);
    cmd("obs add block n=0 e=2400 len=40 wid=40 height=160 hidden=1");
    engage();
    vrun_reset(&r);
    r.stop_t = 0.0;
    fly(&r, 200.0, act, (int)UT_COUNT(act));
    t_fail = r.t_act[0];
    UT_ASSERT(t_fail > 0.0);
    kept = vis(0)->set.n;
    crc = vis(0)->set.crc;
    UT_ASSERT(kept >= 1u);
    r.stop_t = -1.0;
    while (r.t < t_fail + 5.0) {
        fly(&r, r.t + 0.1, NULL, 0);
        if (t_lid < 0.0 && has_cas(0, CAS_LIDAR_FAIL)) t_lid = r.t;
    }
    printf("    lidar failed at %.1f s: LIDAR FAIL after %.1f s, VISION FAIL after %.1f s; kept %u (set CRC %s)\n", t_fail,
           t_lid - t_fail, r.fail_t - t_fail, (unsigned)vis(0)->set.n, vis(0)->set.crc == crc ? "the same" : "changed");
    UT_ASSERT(t_lid >= t_fail && t_lid - t_fail <= 2.0);
    UT_ASSERT(r.fail_t >= t_fail && r.fail_t - t_fail <= 2.0);
    UT_EQ(vis(0)->set.n, kept);
    UT_EQ(vis(0)->set.crc, crc);
    fly(&r, 600.0, NULL, 0);
    report("lidar failure at night", &r);
    check_reached(&r, 20.0);
}

/** A power line hidden from the flight computers: a 25 mm wire 300 m long across the route
    2 km east, at the cruise height (100 m), in a condition. The lidar sees its top, so the
    planner may climb over it (15 m above the top for the aircraft's reference point, PLN_V_CLR:
    the skids hang about 2 m below it and the altitude hold is good to a few metres, as that
    parameter's rationale says) or go round its seen ends (25 m, PLN_MARGIN). Pass: kept at
    least kept_min m before it; a plan for it; OBSTACLE AHEAD; no collision; clearance of every
    part of the helicopter at least PLN_V_CLR less 5 m; no proximity hover; landed within 3 m;
    the lanes agree; and, when the lidar looks alone (cams false), no false obstacle (by day the
    cameras' own false detections are theirs: vision.md section 8, 15 an hour over flat ground). */
static void wire_across(const char *name, const char *cond, double kept_min, bool cams)
{
    vrun_t r;
    setup_with(cond, NULL, ROUTE_EAST, true);
    cmd("obs add wire n1=-150 e1=2000 n2=150 e2=2000 height=100 hidden=1");
    engage();
    vrun_reset(&r);
    r.target = true;
    r.tgt_n = 0.0;
    r.tgt_e = 2000.0;
    r.tgt_half = 150.0;
    fly(&r, 600.0, NULL, 0);
    report(name, &r);
    printf("    the wire kept at %.0f m (from its nearest point on the route's line: %.0f m); passed %.1f m from it\n", r.tgt_at,
           r.tgt_at + 150.0, r.closest);
    check_reached(&r, (double)PLN_V_CLR - 5.0);
    UT_ASSERT(r.tgt_at + 150.0 >= kept_min);
    UT_ASSERT(r.avoid_t >= 0.0);
    UT_ASSERT(r.ahead_t >= 0.0);
    UT_ASSERT(!r.prox);
    if (!cams) UT_EQ(r.off_n, 0u);
}

/**
 * @verifies HLR-FCS-302 HLR-FCS-305 HLR-VIS-052 HLR-VIS-053 HLR-VIS-055
 * The power line at night: the lidar alone (its reach for the reference wire about 440 m). Pass:
 * kept 250 m or more before it, flown round.
 */
static void s_wire_night(void)
{
    wire_across("a wire across the route, night", "night", 250.0, false);
}

/**
 * @verifies HLR-FCS-302 HLR-FCS-305 HLR-VIS-052 HLR-VIS-055
 * The power line at noon: both sensors; the cameras do not see a 25 mm wire at these ranges, the
 * lidar does (its reach about 390 m in daylight). Pass: kept 250 m or more before it, flown round.
 */
static void s_wire_day(void)
{
    wire_across("a wire across the route, clear noon", "clear", 250.0, true);
}

/* Hills made in memory for the hilly route: the field flat to 500 m east, then three ridges
   across the track 80 m high and 800 m apart (slopes up to 31 %, rising and falling 20 m across
   the track), flat again from 2.9 km east; 50 m spacing, 2 km either side of the track. */
#define HG_SP 50.0
#define HG_N0 (-2000.0)
#define HG_E0 (-1000.0)
#define HG_NX 141
#define HG_NY 81
static float g_hg[HG_NX * HG_NY];

/** The hilly route in a condition, nothing on it, 150 m above the field (50 m above the highest
    ground, 100 m). Pass: no OBSTACLE AHEAD, no VISION FAIL, no plan round anything; landed within
    3 m; and with the lidar alone (cams false) no false obstacle kept. With the cameras looking
    (cams true) their flat-ground limit stands, with the lidar or without: they take ground rising
    faster than 3 % for an obstacle (vision.md section 12, the safe side), so the ridges are kept
    as boxes; then no such box is higher than the ridges (10 m allowed), which is why the flight
    50 m above them is not disturbed. */
static void hilly(const char *name, const char *cond, bool cams)
{
    vrun_t r;
    int i, j;
    for (j = 0; j < HG_NY; j++) {
        for (i = 0; i < HG_NX; i++) {
            const double e = HG_E0 + i * HG_SP, n = HG_N0 + j * HG_SP;
            double h = 0.0;
            if (e > 500.0 && e < 2900.0) {
                h = 40.0 * (1.0 - cos(2.0 * 3.14159265358979323846 * (e - 500.0) / 800.0)) +
                    10.0 * (1.0 + sin(2.0 * 3.14159265358979323846 * n / 700.0)) * sin(3.14159265358979323846 * (e - 500.0) / 2400.0);
            }
            g_hg[j * HG_NX + i] = (float)h;
        }
    }
    setup_with(cond, NULL, "0,3000,150,30,flyby 0,4500,0,20,land", true);
    UT_ASSERT(terrain_set(&W.terrain, HG_NX, HG_NY, HG_SP, HG_N0, HG_E0, g_hg));
    engage();
    vrun_reset(&r);
    fly(&r, 600.0, NULL, 0);
    report(name, &r);
    check_reached(&r, 0.0);
    if (cams) {
        printf("    the cameras' boxes on the ridges: %u, the highest top %.0f m (the ridges reach 100 m)\n", r.off_n,
               (r.off_n > 0u) ? r.off_top - W.geo_elev : 0.0);
        UT_ASSERT(r.off_n == 0u || r.off_top - W.geo_elev <= 110.0);
    } else {
        UT_EQ(r.off_n, 0u);
    }
    UT_ASSERT(r.ahead_t < 0.0);
    UT_ASSERT(r.fail_t < 0.0);
    UT_ASSERT(r.avoid_t < 0.0);
}

/**
 * @verifies HLR-VIS-052 HLR-VIS-053 HLR-FCS-302
 * The hilly route at night: the lidar follows the ground over the ridges and keeps none of it as
 * an obstacle.
 */
static void s_hilly_night(void)
{
    hilly("a hilly route at night", "night", false);
}

/**
 * @verifies HLR-VIS-052 HLR-FCS-302
 * The hilly route at noon, both sensors: the lidar keeps none of the ground, the cameras' boxes
 * on the ridges are no higher than the ridges and do not disturb the flight (28 boxes with the
 * cameras alone, 31 with both: the lidar does not yet give the cameras its ground).
 */
static void s_hilly_day(void)
{
    hilly("a hilly route at noon", "clear", true);
}

/**
 * @verifies HLR-FCS-311 HLR-FCS-302 HLR-FCS-305 HLR-FCS-307 HLR-FCS-308
 * A detection and the unit toggling at the thresholds, in cruise in clear air. A false obstacle
 * 380 m ahead comes and goes at the persistence threshold: in the reports for 0.3 s (three
 * pictures, one short of the lanes' persistence), out for 0.4 s, for 25 s. Later the unit's
 * reports fail and recover at the VISION FAIL timeout: none for 1.2 s, then 0.6 s of them, six
 * times. Pass: the false obstacle is kept once and flown round once (one planner job, no
 * proximity hover); OBSTACLE AHEAD and VISION FAIL each come once, with one voice message each;
 * no collision; landed within 3 m; the lanes agree.
 */
static void s_toggle(void)
{
    static const vact_t act[] = {
        { 0.0, 1200.0, "vision blink 0.3 0.4" },
        { 0.0, 1200.0, "vision ghost 380 25 70" },
        { 0.0, 2600.0, "vision link all off" },
        { 0.0, 2636.0, "vision link all ok" },
        { 0.0, 2654.0, "vision link all off" },
        { 0.0, 2690.0, "vision link all ok" },
        { 0.0, 2708.0, "vision link all off" },
        { 0.0, 2744.0, "vision link all ok" },
        { 0.0, 2762.0, "vision link all off" },
        { 0.0, 2798.0, "vision link all ok" },
        { 0.0, 2816.0, "vision link all off" },
        { 0.0, 2852.0, "vision link all ok" },
        { 0.0, 2870.0, "vision link all off" },
        { 0.0, 2906.0, "vision link all ok" },
    };
    vrun_t r;
    setup("clear", NULL, ROUTE_EAST);
    engage();
    vrun_reset(&r);
    r.ghost = true;
    fly(&r, 500.0, act, (int)UT_COUNT(act));
    report("a detection and the unit toggling at the thresholds", &r);
    printf("    false obstacle in %u reports; least distance from its footprint %.1f m\n", (unsigned)W.vis.ghost_sent,
           r.ghost_d);
    check_reached(&r, 0.0);
    UT_ASSERT(W.vis.ghost_sent > 0u);
    UT_ASSERT(r.ghost_kept);
    UT_EQ(r.plan_n, 1u);
    UT_ASSERT(!r.prox);
    UT_ASSERT(r.ghost_d >= 20.0);
    UT_EQ(r.ahead_n, 1u);
    UT_EQ(r.fail_n, 1u);
    UT_EQ(r.voice_n, 2u);
}

void suite_vision_missions(void)
{
    static const ut_case_t cases[] = {
        { "vision missions: a hidden block on the route, clear noon", s_block_clear },
        { "vision missions: a hidden block on the route, rain", s_block_rain },
        { "vision missions: a hidden block on the route, dusk", s_block_dusk },
        { "vision missions: too dark to see, VISION FAIL before take-off", s_too_dark },
        { "vision missions: a hidden wall with a gap", s_wall_gap },
        { "vision missions: an obstacle appearing inside the stopping distance", s_late_obstacle },
        { "vision missions: camera failure in flight, the obstacles kept", s_camera_fail },
        { "vision missions: a brief false detection, ignored", s_ghost_brief },
        { "vision missions: a lasting false detection, flown round", s_ghost_persistent },
        { "vision missions: rain on the descent, a weak false obstacle close ahead", s_rain_descent },
        { "vision missions: an obstacle appearing close ahead on the descent, believed", s_close_real },
        { "vision missions: an obstacle appearing close ahead on the descent, 8 m nearer", s_close_nearer },
        { "vision missions: a detection and the unit toggling at the thresholds", s_toggle },
        { "vision missions: a hidden block on the route, night", s_block_night },
        { "vision missions: a hidden block on the route, clear noon, cameras alone", s_block_clear_cams },
        { "vision missions: a hidden block on the route, rain, cameras alone", s_block_rain_cams },
        { "vision missions: a hidden block on the route, dusk, cameras alone", s_block_dusk_cams },
        { "vision missions: a hidden block on the route, rain at night", s_block_rain_night },
        { "vision missions: an obstacle appearing close ahead on the descent, at night", s_close_night },
        { "vision missions: too dark for the cameras, the lidar sees", s_dark_lidar },
        { "vision missions: camera failure in flight, the lidar on", s_camera_fail_lidar },
        { "vision missions: lidar failure at night", s_lidar_fail_night },
        { "vision missions: a wire across the route, night", s_wire_night },
        { "vision missions: a wire across the route, clear noon", s_wire_day },
        { "vision missions: a hilly route at night", s_hilly_night },
        { "vision missions: a hilly route at noon", s_hilly_day },
    };
    (void)ut_run("Missions with the vision computer", cases, UT_COUNT(cases));
}
