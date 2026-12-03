/**
 * @file test_obstacle_missions.c
 * @brief Closed-loop missions among obstacles: the three lanes plan a path round, over or through
 *        the obstacles uploaded with the route and fly it to the landing point without coming
 *        near them; a point landing in a courtyard by a steep approach; an obstacle appearing
 *        beside the aircraft (OBSTACLE caution, shaker, hover); a route without a path in flight
 *        (FMS NO PATH caution, hover).
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "commands.h"
#include "fcs_internal.h"
#include "mission.h"
#include "obst_icd.h"
#include "obstacles.h"
#include "phys_params.h"
#include "scenario.h"
#include "ut.h"
#include "world.h"

void suite_obstacle_missions(void);

static world_t W;

/** What a run among obstacles saw. */
typedef struct {
    double t;              /**< Time flown, s. */
    bool crashed;
    bool collided;         /**< The rotor disc reached an obstacle below its top. */
    bool touched;          /**< Touched down after being airborne. */
    double td_dist;        /**< Touchdown distance from the landing point, m. */
    double clr_h;          /**< Least distance of the aircraft from an obstacle's footprint below its top, m. */
    double clr_v;          /**< Least height above an obstacle's top over its footprint (rotor disc), m. */
    double sink_steep;     /**< Largest sink rate on the vertical descent of a steep approach, m/s. */
    bool cas_obstacle;     /**< OBSTACLE shown. */
    bool cas_no_path;      /**< FMS NO PATH shown. */
    bool path_differs;     /**< The lanes' path CRCs differed while all were READY. */
    bool landed;           /**< The mission ended in LANDED. */
    double win_e0;         /**< East window watched (win_e0 < east < win_e1), m; empty when equal. */
    double win_e1;
    double win_n_min;      /**< Least and largest distance north or south of the route's line in it, m. */
    double win_n_max;
    double closest;        /**< Least clearance of any part of the helicopter from an obstacle (simulator), m. */
} orun_t;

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

/** Collective in the detent, then press FMS. */
static void engage(void)
{
    UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
    run(1.0);
    UT_ASSERT(sim_command(&W, "route engage"));
}

/** Upload a route ("route load ..." arguments) with these obstacles (bottom 0). */
static void upload(const char *route, const hal_obst_t *ob, int n)
{
    char cmd[256];
    hal_obstacles_t *up = &W.mis.obst_up;
    (void)snprintf(cmd, sizeof(cmd), "route load %s", route);
    UT_ASSERT(sim_command(&W, cmd));
    up->n = (uint8_t)n;
    memset(up->obst, 0, sizeof(up->obst));
    if (n > 0) memcpy(up->obst, ob, (size_t)n * sizeof(*ob));
    up->crc = obst_icd_crc(up);
}

static hal_obst_t box(double n, double e, double hl, double hw, double hdg, double top)
{
    hal_obst_t o;
    memset(&o, 0, sizeof(o));
    o.kind = (uint8_t)HAL_OBST_BOX;
    o.n = (float)n;
    o.e = (float)e;
    o.half_len = (float)hl;
    o.half_wid = (float)hw;
    o.hdg_deg = (float)hdg;
    o.top = (float)top;
    return o;
}

static hal_obst_t cyl(double n, double e, double r, double top)
{
    hal_obst_t o = box(n, e, r, r, 0.0, top);
    o.kind = (uint8_t)HAL_OBST_CYLINDER;
    return o;
}

/** Horizontal distance from a point to the footprint of an obstacle (0 inside), m. */
static double foot_dist(const hal_obst_t *o, double n, double e)
{
    double dn = n - o->n;
    double de = e - o->e;
    double d;
    if (o->kind == (uint8_t)HAL_OBST_CYLINDER) {
        d = hypot(dn, de) - o->half_len;
    } else {
        double h = o->hdg_deg * PHYS_D2R;
        double along = fabs(dn * cos(h) + de * sin(h)) - o->half_len;
        double across = fabs(-dn * sin(h) + de * cos(h)) - o->half_wid;
        d = hypot(along > 0.0 ? along : 0.0, across > 0.0 ? across : 0.0);
    }
    return d > 0.0 ? d : 0.0;
}

/** Wait on the ground for the plan of every lane, reading the mission status as the station does. */
static void wait_plan(char *json, size_t size)
{
    int k;
    for (k = 0; k < 24; k++) {
        run(0.25);
        (void)sim_mission_json(&W, json, size);
    }
}

/** Every lane has a READY path, all the same. */
static bool lanes_ready_same(void)
{
    bool ok = true;
    int i;
    for (i = 0; i < (int)HAL_LANES; i++) {
        ok = ok && fms(i)->pstate == PATH_READY && fms(i)->path_crc == fms(0)->path_crc && fms(i)->avail;
    }
    return ok;
}

/** The path of lane A has a point with this flag. */
static bool path_has(uint8_t flag)
{
    const fcs_fms_t *f = fms(0);
    uint8_t i;
    for (i = 0u; i < f->np; i++) {
        if ((f->pt[i].flags & flag) != 0u) return true;
    }
    return false;
}

static void orun_reset(orun_t *r)
{
    memset(r, 0, sizeof(*r));
    r->td_dist = -1.0;
    r->clr_h = 1e9;
    r->clr_v = 1e9;
    r->win_n_min = 1e9;
    r->closest = 1e9;
}

/** One step of a run among obstacles, watching the distance to the uploaded obstacles; false
 *  when the run ends (crashed, or landed and one more second flown). */
static bool step_watch(orun_t *r, bool *was_air)
{
    const double dt = 1.0 / WORLD_STEPS_PER_S;
    {
        const fcs_fms_t *f = fms(0);
        const hal_obstacles_t *ob = &W.mis.obst_up;
        double h = heli_height(&W.heli);
        uint8_t k;
        int i;
        bool ready = true;
        world_step(&W);
        sim_tick(&W);
        r->t += dt;
        if (W.heli.crashed) {
            r->crashed = true;
            return false;
        }
        for (k = 0u; k < ob->n; k++) {
            const hal_obst_t *o = &ob->obst[k];
            double d = foot_dist(o, W.heli.pos[0], W.heli.pos[1]);
            if (h < o->top && d < r->clr_h) r->clr_h = d;
            if (d < HELI_R_MR && (h - o->top) < r->clr_v) r->clr_v = h - o->top;
            if (d < HELI_R_MR && h < o->top) r->collided = true;
        }
        if (W.heli.pos[1] > r->win_e0 && W.heli.pos[1] < r->win_e1) {
            double an = fabs(W.heli.pos[0]);
            if (an < r->win_n_min) r->win_n_min = an;
            if (an > r->win_n_max) r->win_n_max = an;
        }
        if (!isnan(W.obs.closest) && W.obs.closest < r->closest) r->closest = W.obs.closest;
        if (f->steep && !W.heli.wow && W.heli.vel_ned[2] > r->sink_steep) r->sink_steep = W.heli.vel_ned[2];
        if (has_cas(0, CAS_OBSTACLE)) r->cas_obstacle = true;
        if (has_cas(0, CAS_FMS_NO_PATH)) r->cas_no_path = true;
        for (i = 0; i < (int)HAL_LANES; i++) ready = ready && fms(i)->pstate == PATH_READY;
        if (ready) {
            for (i = 1; i < (int)HAL_LANES; i++) {
                if (fms(i)->path_crc != f->path_crc) r->path_differs = true;
            }
        }
        if (!W.heli.wow) *was_air = true;
        if (*was_air && W.heli.wow && !r->touched) {
            const fcs_wpt_t *lp = &f->route.wpt[f->route.n - 1u];
            r->touched = true;
            r->td_dist = hypot(W.heli.pos[0] - lp->n, W.heli.pos[1] - lp->e);
        }
        if (r->touched && f->phase == FMS_LANDED) {
            r->landed = true;
            run(1.0);
            return false;
        }
    }
    return true;
}

/** Fly until LANDED (or tmax), watching the distance to the uploaded obstacles. */
static void fly(orun_t *r, double tmax)
{
    bool was_air = !W.heli.wow;
    while (r->t < tmax && step_watch(r, &was_air)) {
    }
}

static void report(const char *name, const orun_t *r)
{
    printf("    %s: %.0f s, path %u points (%s), clearance %.1f m beside, %.1f m above, touchdown %.2f m%s%s\n",
           name, r->t, (unsigned)fms(0)->np, r->path_differs ? "lanes differ" : "same in the lanes",
           r->clr_h > 1e8 ? -1.0 : r->clr_h, r->clr_v > 1e8 ? -1.0 : r->clr_v, r->td_dist,
           r->cas_obstacle ? ", OBSTACLE shown" : "", r->cas_no_path ? ", FMS NO PATH shown" : "");
}

/** The checks of a mission flown to its landing point among obstacles. */
static void check_reached(const orun_t *r)
{
    int i;
    UT_ASSERT(!r->crashed);
    UT_ASSERT(!r->collided);
    UT_ASSERT(r->landed);
    UT_ASSERT(r->touched && r->td_dist >= 0.0 && r->td_dist < 3.0);
    UT_ASSERT(r->clr_h > PLN_PROX_D);
    UT_ASSERT(!r->cas_obstacle);
    UT_ASSERT(!r->cas_no_path);
    UT_ASSERT(!r->path_differs);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT(!fault_seen(i, FLT_FMS_PROXIMITY));
        UT_ASSERT(!fault_seen(i, FLT_FMS_NO_PATH));
        UT_ASSERT(!fault_seen(i, FLT_FMS_DISAGREE));
    }
}

/* ---- Cases ------------------------------------------------------------------------------------ */

/**
 * A wall 1 km long and 320 m high across the route: too high to climb over, the path goes round
 * its end; the mission status gives the path and the planner's settings.
 * @verifies HLR-FCS-140 HLR-FCS-141 HLR-FCS-142 HLR-FCS-146 LLR-FCS-FMS-075 LLR-FCS-FMS-076 LLR-FCS-FMP-010
 *           LLR-FCS-FMP-013 LLR-FCS-FMP-026 LLR-FCS-CTL-602 LLR-FCS-FMS-071
 */
static void s_obst_wall(void)
{
    static char json[SIM_MISSION_JSON_MAX];
    const hal_obst_t ob[] = { box(0.0, 1500.0, 500.0, 3.0, 0.0, 320.0) };
    orun_t r;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start ground_run hdg=90"));
    upload("0,3000,100,30,flyby 0,4500,0,20,land", ob, 1);
    wait_plan(json, sizeof(json));
    UT_ASSERT(lanes_ready_same());
    UT_EQ(fms(0)->map.n, 1u);
    UT_ASSERT(path_has(PLN_F_AVOID));
    UT_ASSERT(strstr(json, "\"plan\":\"READY\"") != NULL);
    UT_ASSERT(strstr(json, "\"path\":[{") != NULL);
    UT_ASSERT(strstr(json, "\"avoid\"") != NULL);
    UT_ASSERT(strstr(json, "\"plan_cfg\":{\"margin_m\":25.0") != NULL);
    engage();
    orun_reset(&r);
    fly(&r, 600.0);
    report("wall", &r);
    check_reached(&r);
}

/**
 * A tall block (a 300 m square tower block, 400 m high) on the route and a round tower beside it:
 * round them.
 * @verifies HLR-FCS-141 HLR-FCS-142 HLR-FCS-146
 */
static void s_obst_tall_block(void)
{
    static char json[SIM_MISSION_JSON_MAX];
    const hal_obst_t ob[] = { box(30.0, 1800.0, 150.0, 150.0, 20.0, 400.0), cyl(-330.0, 2500.0, 40.0, 350.0) };
    orun_t r;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start ground_run hdg=90"));
    upload("0,3500,120,30,flyby 0,5000,0,20,land", ob, (int)UT_COUNT(ob));
    wait_plan(json, sizeof(json));
    UT_ASSERT(lanes_ready_same());
    UT_ASSERT(path_has(PLN_F_AVOID));
    UT_ASSERT(!path_has(PLN_F_CLIMB));
    engage();
    orun_reset(&r);
    fly(&r, 700.0);
    report("tall block", &r);
    check_reached(&r);
}

/**
 * A low block 4 km wide and 60 m high across a route at 50 m: the path climbs over it with the
 * vertical clearance and descends after it.
 * @verifies HLR-FCS-141 HLR-FCS-142 HLR-FCS-146 LLR-FCS-FMS-017 LLR-FCS-FMS-018
 */
static void s_obst_low_block(void)
{
    static char json[SIM_MISSION_JSON_MAX];
    const hal_obst_t ob[] = { box(0.0, 1800.0, 2000.0, 100.0, 0.0, 60.0) };
    orun_t r;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start ground_run hdg=90"));
    upload("0,3500,50,30,flyby 0,5000,0,20,land", ob, 1);
    wait_plan(json, sizeof(json));
    UT_ASSERT(lanes_ready_same());
    UT_ASSERT(path_has(PLN_F_CLIMB));
    UT_ASSERT(path_has(PLN_F_HOLD));
    engage();
    orun_reset(&r);
    fly(&r, 700.0);
    report("low block", &r);
    check_reached(&r);
    UT_ASSERT(r.clr_v > 5.0);
    UT_ASSERT(r.clr_v < PLN_V_CLR + 20.0); /* over it, not round it */
}

/**
 * A channel: a 400 m high wall across the route with an 80 m gap off the route's line, two walls
 * along the gap. The path turns into the channel, flies through it and back to the route.
 * @verifies HLR-FCS-141 HLR-FCS-142 HLR-FCS-146
 */
static void s_obst_channel(void)
{
    static char json[SIM_MISSION_JSON_MAX];
    const hal_obst_t ob[] = {
        box(-1355.0, 1500.0, 1615.0, 5.0, 0.0, 400.0), /* the wall south of the gap, from n -2970 to 260 */
        box(1655.0, 1500.0, 1315.0, 5.0, 0.0, 400.0),  /* north of it, from n 340 to 2970 */
        box(255.0, 1500.0, 300.0, 5.0, 90.0, 400.0),   /* the channel's walls, 600 m long */
        box(345.0, 1500.0, 300.0, 5.0, 90.0, 400.0),
    };
    const fcs_fms_t *f;
    bool through = false;
    uint8_t i;
    orun_t r;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start ground_run hdg=90"));
    upload("0,3000,100,30,flyby 0,4500,0,20,land", ob, (int)UT_COUNT(ob));
    wait_plan(json, sizeof(json));
    UT_ASSERT(lanes_ready_same());
    f = fms(0);
    for (i = 1u; i < f->np; i++) {
        double mn = 0.5 * (f->pt[i - 1u].n + f->pt[i].n);
        double me = 0.5 * (f->pt[i - 1u].e + f->pt[i].e);
        if (mn > 260.0 && mn < 340.0 && me > 1200.0 && me < 1800.0) through = true;
    }
    UT_ASSERT(through);
    engage();
    orun_reset(&r);
    fly(&r, 700.0);
    report("channel", &r);
    check_reached(&r);
}

/**
 * A point landing in a courtyard: four blocks round the landing point leave no straight final;
 * the FMS hovers above the highest block plus the vertical clearance, then descends vertically no
 * faster than PLN_STEEP_VS and lands on the point.
 * @verifies HLR-FCS-145 HLR-FCS-146 LLR-FCS-FMS-073 LLR-FCS-FMS-074
 */
static void s_obst_courtyard(void)
{
    static char json[SIM_MISSION_JSON_MAX];
    const double ln = 3000.0;
    const hal_obst_t ob[] = {
        box(ln + 100.0, 0.0, 30.0, 100.0, 0.0, 40.0),
        box(ln - 100.0, 0.0, 30.0, 100.0, 0.0, 40.0),
        box(ln, 100.0, 100.0, 30.0, 0.0, 35.0),
        box(ln, -100.0, 100.0, 30.0, 0.0, 35.0),
    };
    const fcs_fms_t *f;
    orun_t r;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start ground_run hdg=0"));
    upload("1500,0,150,40,flyby 3000,0,0,30,land", ob, (int)UT_COUNT(ob));
    wait_plan(json, sizeof(json));
    UT_ASSERT(lanes_ready_same());
    f = fms(0);
    UT_ASSERT(f->np >= 2u);
    UT_EQ(f->pt[f->np - 2u].flags & PLN_F_STEEP, PLN_F_STEEP);
    UT_NEAR(f->pt[f->np - 2u].alt, 40.0 + PLN_V_CLR, 1e-3);
    engage();
    orun_reset(&r);
    fly(&r, 700.0);
    report("courtyard", &r);
    printf("    steep approach: largest sink %.2f m/s\n", r.sink_steep);
    check_reached(&r);
    UT_ASSERT(r.sink_steep > 0.5);
    UT_ASSERT(r.sink_steep < PLN_STEEP_VS + 0.5);
}

/**
 * An obstacle appears 13 m beside the aircraft in cruise (a new upload): OBSTACLE caution, the
 * shaker, and the FMS stops in a hover.
 * @verifies HLR-FCS-148 LLR-FCS-FMP-022 LLR-FCS-FMP-023 LLR-FCS-FMP-024 LLR-FCS-CAS-604
 *           LLR-FCS-HLT-201 LLR-FCS-CUE-030
 */
static void s_obst_proximity(void)
{
    static char json[SIM_MISSION_JSON_MAX];
    hal_obst_t ob[1];
    bool shaker = false;
    bool cas = false;
    double t;
    int i;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start ground_run hdg=90"));
    upload("0,6000,100,30,flyby 0,9000,0,20,land", NULL, 0);
    wait_plan(json, sizeof(json));
    UT_ASSERT(lanes_ready_same());
    engage();
    run(90.0);
    UT_ASSERT(fms(0)->phase == FMS_CRUISE || fms(0)->phase == FMS_CLIMB);
    UT_ASSERT(gs() > 20.0);
    /* a wall along the track, its face 13 m north of the aircraft, 3 km long ahead */
    ob[0] = box(W.heli.pos[0] + 15.0, W.heli.pos[1] + 1500.0, 1500.0, 2.0, 90.0, 300.0);
    upload("0,6000,100,30,flyby 0,9000,0,20,land", ob, 1);
    for (t = 0.0; t < 40.0; t += 0.25) {
        const hal_inceptor_cue_t *c = &W.lane[0].fcs.p0.cue.own;
        run(0.25);
        if ((c->shaker_src & HAL_CUE_SRC_OBST) != 0u && c->shaker >= PLN_PROX_CUE) shaker = true;
        if (has_cas(0, CAS_OBSTACLE)) cas = true;
    }
    printf("    proximity: hold %s, ground speed %.1f m/s, %.0f m beside the wall, stopped %.0f m from where "
           "the hold started; OBSTACLE %s, shaker %s\n",
           fms(0)->ph_hold == FMS_PH_PROX ? "PROX" : "other", gs(), foot_dist(&ob[0], W.heli.pos[0], W.heli.pos[1]),
           hypot(W.heli.pos[0] - fms(0)->hold_n, W.heli.pos[1] - fms(0)->hold_e), cas ? "shown" : "not shown",
           shaker ? "on" : "off");
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT(fault_seen(i, FLT_FMS_PROXIMITY));
        UT_EQ(fms(i)->ph_hold, FMS_PH_PROX);
        UT_EQ(fms(i)->tlm.path_state, PATH_HOLD);
    }
    UT_ASSERT(cas);
    UT_ASSERT(shaker);
    UT_ASSERT(gs() < 2.0);
    UT_ASSERT(hypot(W.heli.pos[0] - fms(0)->hold_n, W.heli.pos[1] - fms(0)->hold_e) < 400.0); /* from 30 m/s */
    UT_ASSERT(foot_dist(&ob[0], W.heli.pos[0], W.heli.pos[1]) > HELI_R_MR);
    UT_ASSERT(!W.heli.crashed);
    UT_ASSERT((W.lane[0].fcs.p0.ap & AP_FMS) != 0u);
    UT_EQ(has_cas(0, CAS_OBSTACLE), fms(0)->prox != 0u);
}

/**
 * A new route uploaded in cruise whose obstacles wall the aircraft in: no path; the FMS stops in
 * a hover with the caution FMS NO PATH, and is not available for a new mission.
 * @verifies HLR-FCS-147 LLR-FCS-FMP-014 LLR-FCS-FMP-019 LLR-FCS-CAS-604 LLR-FCS-HLT-201
 */
static void s_obst_no_path(void)
{
    static char json[SIM_MISSION_JSON_MAX];
    hal_obst_t ob[4];
    double n0, e0;
    int i;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start ground_run hdg=90"));
    upload("0,6000,100,30,flyby 0,9000,0,20,land", NULL, 0);
    wait_plan(json, sizeof(json));
    engage();
    run(90.0);
    n0 = W.heli.pos[0];
    e0 = W.heli.pos[1] + 200.0; /* the box round where the aircraft will be */
    ob[0] = box(n0 + 700.0, e0, 900.0, 2.0, 90.0, 400.0);
    ob[1] = box(n0 - 700.0, e0, 900.0, 2.0, 90.0, 400.0);
    ob[2] = box(n0, e0 + 700.0, 900.0, 2.0, 0.0, 400.0);
    ob[3] = box(n0, e0 - 700.0, 900.0, 2.0, 0.0, 400.0);
    upload("0,6000,100,30,flyby 0,9000,0,20,land", ob, 4);
    run(45.0);
    (void)sim_mission_json(&W, json, sizeof(json));
    printf("    no path: hold %u, ground speed %.1f m/s, FMS NO PATH %s\n", (unsigned)fms(0)->ph_hold, gs(),
           has_cas(0, CAS_FMS_NO_PATH) ? "shown" : "not shown");
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_EQ(fms(i)->pstate, PATH_FAILED);
        UT_ASSERT(fault_seen(i, FLT_FMS_NO_PATH));
        UT_EQ(fms(i)->ph_hold, FMS_PH_NOPATH);
        UT_ASSERT(!fms(i)->avail);
    }
    UT_ASSERT(has_cas(0, CAS_FMS_NO_PATH));
    UT_ASSERT(!has_cas(0, CAS_OBSTACLE));
    UT_ASSERT(gs() < 2.0);
    UT_ASSERT(!W.heli.crashed);
    UT_ASSERT(strstr(json, "\"plan\":\"HOLD\"") != NULL);
    UT_ASSERT(strstr(json, "\"plan_err\":\"NO_PATH\"") != NULL);
}

/** What the planner does in an example scenario of the SCENARIOS tab. */
typedef enum { EX_ROUND_OR_OVER, EX_ROUND, EX_OVER, EX_THROUGH, EX_ROUND_CHANNEL } ex_way_t;

/**
 * The five example scenarios (scenarios/obstacles_*.scn, category Obstacles), loaded as the
 * SCENARIOS tab loads them, the obstacles and the route sent by the simulator: each is planned
 * the expected way (round, over or through), flown to its landing point 2 km east with the
 * planner's clearance kept, and both of the file's checks (no collision, landed within 30 m)
 * pass.
 * @verifies HLR-FCS-140 HLR-FCS-141 HLR-FCS-142 HLR-FCS-145 HLR-FCS-146
 */
static void s_obst_examples(void)
{
    static const struct {
        const char *id;
        ex_way_t way;
        double e0, e1; /* the obstacle's extent east, m */
        double face;   /* a channel: its walls' face nearest the route's line, north or south of it, m */
    } ex[] = {
        { "obstacles_wall", EX_ROUND_OR_OVER, 795.0, 805.0, 0.0 },
        { "obstacles_tall_block", EX_ROUND, 960.0, 1040.0, 0.0 },
        { "obstacles_low_block", EX_OVER, 950.0, 1050.0, 0.0 },
        { "obstacles_channel", EX_THROUGH, 600.0, 1400.0, 45.0 },
        { "obstacles_narrow_channel", EX_ROUND_CHANNEL, 600.0, 1400.0, 25.0 },
    };
    static char json[SIM_MISSION_JSON_MAX];
    size_t i;
    UT_ASSERT(scn_load_dir("scenarios") > 0);
    for (i = 0u; i < UT_COUNT(ex); i++) {
        const scenario_t *sc = scn_find(ex[i].id);
        orun_t r;
        double t;
        uint8_t k;
        UT_ASSERT(sc != NULL);
        if (sc == NULL) continue;
        world_init(&W, "");
        UT_ASSERT(sim_scenario_run(&W, sc));
        for (t = 0.0; t < 20.0 && W.scn_t0 < 0.0; t += 0.25) run(0.25); /* the aircraft released */
        UT_ASSERT(W.scn_t0 >= 0.0);
        wait_plan(json, sizeof(json));
        UT_ASSERT(W.mis.obst_up.n > 0u);
        UT_ASSERT(lanes_ready_same());
        UT_EQ(fms(0)->map.n, W.mis.obst_up.n);
        UT_ASSERT(strstr(json, "\"plan\":\"READY\"") != NULL);
        switch (ex[i].way) {
        case EX_ROUND:
        case EX_ROUND_CHANNEL:
            UT_ASSERT(path_has(PLN_F_AVOID));
            UT_ASSERT(!path_has(PLN_F_CLIMB));
            break;
        case EX_OVER:
            UT_ASSERT(path_has(PLN_F_CLIMB));
            break;
        case EX_THROUGH:
            UT_ASSERT(!path_has(PLN_F_CLIMB));
            break;
        default:
            UT_ASSERT(path_has(PLN_F_AVOID) || path_has(PLN_F_CLIMB));
            break;
        }
        engage();
        orun_reset(&r);
        r.win_e0 = ex[i].e0;
        r.win_e1 = ex[i].e1;
        fly(&r, 400.0);
        report(ex[i].id, &r);
        printf("      %s, %.1f m from the route's line by the obstacle, closest part %.1f m from it\n",
               path_has(PLN_F_CLIMB) ? "over" : (path_has(PLN_F_AVOID) ? "round" : "straight on"),
               r.win_n_max, r.closest);
        check_reached(&r);
        UT_ASSERT(r.closest > PLN_PROX_D - HELI_R_MR);
        if (ex[i].way == EX_OVER) UT_ASSERT(r.clr_v > 5.0 && r.clr_v < PLN_V_CLR + 20.0);
        if (ex[i].way == EX_THROUGH) UT_ASSERT(r.win_n_max < ex[i].face - PLN_MARGIN); /* inside the margins */
        if (ex[i].way == EX_ROUND_CHANNEL) UT_ASSERT(r.win_n_min > ex[i].face + PLN_PROX_D); /* round it */
        for (k = 0u; k < W.obs.n_checks; k++) UT_EQ(W.obs.checks[k].res, OBS_RES_PASS);
        UT_EQ(W.obs.n_checks, 2);
    }
}

/** What a go-around saw (the final track runs east along north 0 to the landing point at east
 *  7000 m). Lines marked "racetrack" read the state of the go-around racetrack. */
typedef struct {
    orun_t r;
    double ga_t, ga_n, ga_e; /**< When and where the go-around began, s and m. */
    double td_t;             /**< Touchdown, s (0: none). */
    double dist;             /**< Horizontal distance flown from the go-around to touchdown, m. */
    double lat_max;          /**< Greatest distance from the final line from the go-around to touchdown, m. */
    int dir;                 /**< Side of the first turn: 1 right (south), -1 left (north), 0 none. */
    double e_max;            /**< Farthest east from the go-around to the turn back east, m. */
    double e_min;            /**< Farthest west from the go-around to touchdown, m. */
    double alt_max;          /**< Highest height above the landing point in GO_AROUND, m. */
    double fix_e;            /**< East of the re-entry fix, m. */
    double rejoin_e;         /**< East where the aircraft, flying east again, was first within 15 m of the final line, m. */
    double hold_t;           /**< When the go-around ended in a hover, s (0: never). */
    bool back;               /**< Has flown west since the go-around. */
    bool cas_straight;       /**< FMS GA STRAIGHT shown. */
    bool no_terr;            /**< FLT_FMS_GA_NO_TERRAIN recorded. */
    bool other;              /**< FLT_FMS_GA_OTHER recorded. */
    char status[96];         /**< The mission status's go-around, once its way is known (racetrack). */
    int way;                 /**< The go-around planned in lane A (FMS_GA_*). */
} garun_t;

/** The go-around's measures, from the go-around until touchdown (or a hover held 60 s). */
static void ga_watch(garun_t *g)
{
    const fcs_fms_t *f = fms(0);
    double n = W.heli.pos[0];
    double e = W.heli.pos[1];
    double hl = -W.heli.pos[2] - (double)f->alt_msl[f->np - 1u];
    double v = gs();
    if (g->td_t > 0.0) return;
    if (g->r.touched) {
        g->td_t = g->r.t;
        return;
    }
    g->dist += v / WORLD_STEPS_PER_S;
    if (fabs(n) > g->lat_max) {
        g->lat_max = fabs(n);
        if (g->lat_max > 100.0) g->dir = (n < 0.0) ? 1 : -1; /* the final runs east: right is south */
    }
    if (e < g->e_min) g->e_min = e;
    if (!g->back && e > g->e_max) g->e_max = e;
    if (W.heli.vel_ned[1] < -0.5 * v && v > 10.0) g->back = true;
    if (g->back && g->rejoin_e > 1e8 && W.heli.vel_ned[1] > 0.9 * v && fabs(n) <= 15.0) g->rejoin_e = e;
    if (f->phase == FMS_GO_AROUND && hl > g->alt_max) g->alt_max = hl;
    if (f->phase == FMS_GO_AROUND && f->ga_hold && g->hold_t <= 0.0) g->hold_t = g->r.t;
    if (has_cas(0, CAS_FMS_GA_STRAIGHT)) g->cas_straight = true; /* racetrack */
    if (fault_seen(0, FLT_FMS_GA_NO_TERRAIN)) g->no_terr = true; /* racetrack */
    if (fault_seen(0, FLT_FMS_GA_OTHER)) g->other = true; /* racetrack */
    if (f->phase == FMS_GO_AROUND && f->ga_way != FMS_GA_NONE) g->way = f->ga_way; /* racetrack */
    if (f->phase == FMS_GO_AROUND && f->ga_way != FMS_GA_NONE && g->status[0] == '\0') { /* racetrack */
        static char js[SIM_MISSION_JSON_MAX];
        const char *p;
        size_t k = 0u;
        (void)sim_mission_json(&W, js, sizeof(js));
        p = strstr(js, "\"go_around\":{");
        while (p != NULL && p[k] != '\0' && p[k] != '}' && k + 1u < sizeof(g->status)) {
            g->status[k] = p[k];
            k++;
        }
        g->status[k] = '\0';
    }
    if (f->phase == FMS_GO_AROUND && f->ga_way != FMS_GA_NONE) g->fix_e = 7000.0 - (double)f->ga_fix; /* racetrack */
}

/**
 * The go-around of the mission "unstable approach" (test_missions.c), with these obstacles and
 * this wind (from, m/s): a route east to a landing point at east 7000 m; a 60 m jump of the
 * satellite position in all three lanes as the gates arm makes the approach unstable; the jump
 * is cleared at the go-around. Flown until LANDED, a hover held 60 s, or tmax.
 */
static void fly_ga(garun_t *g, const hal_obst_t *ob, int n, double wind_from, double wind, double tmax)
{
    static char json[SIM_MISSION_JSON_MAX];
    char cmd[64];
    bool was_air;
    bool gates = false;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start air n=0 e=1500 height=250 hdg=90 speed=40"));
    (void)snprintf(cmd, sizeof(cmd), "env wind %.0f %.1f 0", wind_from, wind);
    UT_ASSERT(sim_command(&W, cmd));
    upload("0,2500,250,40,flyby 0,7000,0,30,land", ob, n);
    wait_plan(json, sizeof(json));
    UT_ASSERT(lanes_ready_same());
    engage();
    memset(g, 0, sizeof(*g));
    orun_reset(&g->r);
    g->e_min = 1e9;
    g->rejoin_e = 1e9;
    g->fix_e = 4000.0;
    was_air = !W.heli.wow;
    while (g->r.t < tmax && step_watch(&g->r, &was_air)) {
        const fcs_fms_t *f = fms(0);
        if (f->gates && !gates) {
            gates = true;
            UT_ASSERT(sim_command(&W, "fault gnss A bias 60"));
            UT_ASSERT(sim_command(&W, "fault gnss B bias 60"));
            UT_ASSERT(sim_command(&W, "fault gnss C bias 60"));
        }
        if (f->phase == FMS_GO_AROUND && g->ga_t <= 0.0) {
            g->ga_t = g->r.t;
            g->ga_n = W.heli.pos[0];
            g->ga_e = W.heli.pos[1];
            UT_ASSERT(sim_command(&W, "fault clear"));
        }
        if (g->ga_t > 0.0) ga_watch(g);
        if (g->hold_t > 0.0 && g->r.t > g->hold_t + 60.0) break;
    }
}

/** One row of the go-around table (docs/design/obstacle-avoidance.md section 7). */
static void ga_report(const char *name, const garun_t *g)
{
    char td[32];
    char rj[32];
    if (g->td_t > 0.0) {
        (void)snprintf(td, sizeof(td), "%.0f s", g->td_t - g->ga_t);
    } else {
        (void)snprintf(td, sizeof(td), "none (hover)");
    }
    if (g->rejoin_e < 1e8) {
        (void)snprintf(rj, sizeof(rj), "%+.0f m", g->rejoin_e - g->fix_e);
    } else {
        (void)snprintf(rj, sizeof(rj), "never");
    }
    printf("    GA | %-28s | way %d turn %-5s | lateral %4.0f m | to touchdown %-12s | flown %5.0f m | "
           "east to %4.0f, west to %4.0f | rejoins the final %s from the fix at %4.0f | highest %3.0f m%s%s%s\n",
           name, g->way, g->dir > 0 ? "right" : (g->dir < 0 ? "left" : "none"), g->lat_max, td, g->dist, g->e_max,
           g->e_min, rj, g->fix_e, g->alt_max, g->r.collided ? " | THROUGH AN OBSTACLE" : "",
           g->cas_straight ? " | FMS GA STRAIGHT" : "", g->hold_t > 0.0 ? " | hover" : "");
    report(name, &g->r);
}

/** Boxes inside the first turn of a go-around to the right (south) and to the left of this mission. */
static hal_obst_t ga_turn_box(int side)
{
    /* across both the old reversal (east to 6180) and the racetrack's first turn (east to 6448,
       about the go-around point 61 m north: the FMS's position with the GNSS bias); mirrored
       about that line */
    return box(61.0 - 351.0 * side, 6310.0, 30.0, 160.0, 0.0, 250.0);
}

/**
 * A go-around with no obstacle near, calm: the racetrack to the right, back on the final at the fix.
 * @verifies HLR-FCS-129 HLR-FCS-340 HLR-FCS-343
 */
static void s_ga_open(void)
{
    garun_t g;
    fly_ga(&g, NULL, 0, 0.0, 0.0, 900.0);
    ga_report("calm, nothing near", &g);
    UT_ASSERT(g.r.landed);
    UT_EQ(g.way, FMS_GA_RIGHT); /* racetrack */
    UT_EQ(g.dir, 1);
    UT_ASSERT(g.rejoin_e <= g.fix_e + 1.0);
    UT_ASSERT(g.lat_max < 2.0 * fcs_fms_ga_radius(0.0f) + 40.0);
    UT_ASSERT(g.no_terr); /* racetrack: the route has no go-around minimum */
    /* the status the ground station shows after the phase (racetrack) */
    UT_ASSERT(strcmp(g.status, "\"go_around\":{\"way\":\"right\",\"near\":false,\"terrain\":false") == 0);
}

/**
 * An obstacle inside the right turn: the racetrack to the left, clear of it.
 * @verifies HLR-FCS-149 HLR-FCS-340 HLR-FCS-341
 */
static void s_ga_right_blocked(void)
{
    garun_t g;
    hal_obst_t ob[1];
    ob[0] = ga_turn_box(1);
    fly_ga(&g, ob, 1, 0.0, 0.0, 900.0);
    ga_report("obstacle in the right turn", &g);
    UT_ASSERT(g.r.landed);
    UT_ASSERT(!g.r.collided);
    UT_EQ(g.way, FMS_GA_LEFT); /* racetrack */
    UT_EQ(g.dir, -1);
    UT_ASSERT(g.r.clr_h > PLN_MARGIN - 10.0);
    UT_ASSERT(g.other); /* racetrack */
    UT_ASSERT(strstr(g.status, "\"way\":\"left\"") != NULL); /* racetrack */
}

/**
 * An obstacle inside the left turn: the racetrack to the right, as without it.
 * @verifies HLR-FCS-149 HLR-FCS-340 HLR-FCS-341
 */
static void s_ga_left_blocked(void)
{
    garun_t g;
    hal_obst_t ob[1];
    ob[0] = ga_turn_box(-1);
    fly_ga(&g, ob, 1, 0.0, 0.0, 900.0);
    ga_report("obstacle in the left turn", &g);
    UT_ASSERT(g.r.landed);
    UT_ASSERT(!g.r.collided);
    UT_EQ(g.way, FMS_GA_RIGHT); /* racetrack */
    UT_EQ(g.dir, 1);
    UT_ASSERT(g.r.clr_h > PLN_MARGIN - 10.0);
}

/**
 * Obstacles inside both turns: straight ahead, above them, a hover, FMS GA STRAIGHT.
 * @verifies HLR-FCS-149 HLR-FCS-342
 */
static void s_ga_both_blocked(void)
{
    garun_t g;
    hal_obst_t ob[2];
    ob[0] = ga_turn_box(1);
    ob[1] = ga_turn_box(-1);
    fly_ga(&g, ob, 2, 0.0, 0.0, 900.0);
    ga_report("obstacles in both turns", &g);
    UT_ASSERT(!g.r.collided);
    UT_EQ(g.way, FMS_GA_STRAIGHT); /* racetrack */
    UT_ASSERT(g.cas_straight);
    UT_ASSERT(strstr(g.status, "\"way\":\"straight\"") != NULL);
    UT_ASSERT(g.hold_t > 0.0);
    /* straight along the final as the FMS had it at the go-around (61 m north of the true one:
       the GNSS jump that made the approach unstable), hovering at the climb-out's end */
    UT_ASSERT(g.lat_max < 30.0 + fabs((double)fms(0)->ga_ua.n));
    UT_ASSERT(fabs(W.heli.pos[0] - (double)fms(0)->ga_ua.n) < 15.0);
    UT_ASSERT(-W.heli.pos[2] > 250.0 + PLN_V_CLR - 10.0); /* climbed above them */
}

/**
 * The racetrack in a crosswind of 10 and 20 m/s from either side: flown within its radius, back on
 * the final at or before the fix.
 * @verifies HLR-FCS-340
 */
static void s_ga_wind(void)
{
    static const double k_wind[4][2] = { { 0.0, 10.0 }, { 180.0, 10.0 }, { 0.0, 20.0 }, { 180.0, 20.0 } };
    garun_t g;
    int i;
    for (i = 0; i < 4; i++) {
        char name[48];
        (void)snprintf(name, sizeof(name), "crosswind %.0f m/s from %s", k_wind[i][1], k_wind[i][0] < 90.0 ? "north" : "south");
        fly_ga(&g, NULL, 0, k_wind[i][0], k_wind[i][1], 900.0);
        ga_report(name, &g);
        UT_ASSERT(g.r.landed);
        UT_ASSERT(g.rejoin_e <= g.fix_e + 1.0);
        UT_ASSERT(g.lat_max < 2.0 * fcs_fms_ga_radius((float)k_wind[i][1]) + 60.0); /* racetrack */
    }
}

void suite_obstacle_missions(void)
{
    static const ut_case_t cases[] = {
        { "obstacles: round a wall too high to climb", s_obst_wall },
        { "obstacles: round a tall block", s_obst_tall_block },
        { "obstacles: over a low block", s_obst_low_block },
        { "obstacles: through a channel", s_obst_channel },
        { "obstacles: point landing in a courtyard, steep approach", s_obst_courtyard },
        { "obstacles: an obstacle beside the aircraft, OBSTACLE and hover", s_obst_proximity },
        { "obstacles: no path in flight, FMS NO PATH and hover", s_obst_no_path },
        { "obstacles: the five example scenarios, planned and flown", s_obst_examples },
        { "go-around: nothing near, the racetrack to the right", s_ga_open },
        { "go-around: an obstacle in the right turn, the racetrack to the left", s_ga_right_blocked },
        { "go-around: an obstacle in the left turn, the racetrack to the right", s_ga_left_blocked },
        { "go-around: obstacles in both turns, straight ahead and FMS GA STRAIGHT", s_ga_both_blocked },
        { "go-around: crosswind 10 and 20 m/s either side, back on the final at the fix", s_ga_wind },
    };
    (void)ut_run("Missions among obstacles", cases, UT_COUNT(cases));
}
