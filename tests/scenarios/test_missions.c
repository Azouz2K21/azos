/**
 * @file test_missions.c
 * @brief Closed-loop mission tests: the flight-management system of the three lanes flies
 *        complete routes on the helicopter model (take-off, climb, cruise, descent, approach,
 *        landing), with wind, an unstable approach, an engine failure and a pilot override,
 *        and rejects bad route uploads.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "commands.h"
#include "fcs_internal.h"
#include "mission.h"
#include "ut.h"
#include "world.h"

void suite_missions(void);

static world_t W;

/** What a mission run saw. */
typedef struct {
    double t;              /**< Time flown, s. */
    double max_xte;        /**< Largest cross-track error on straight legs, en route, m. */
    double max_xte_fo;     /**< Largest one within 1500 m after a fly-over waypoint, m. */
    double max_dev_crz;    /**< Largest altitude error in CRUISE (after 10 s in it), m. */
    double max_dev_app;    /**< Largest altitude error in APPROACH, m. */
    double max_lane_diff;  /**< Largest difference of the FMS commands between lanes. */
    bool lane_mismatch;    /**< Phase or active leg differed between lanes. */
    bool touched;          /**< Touched down after being airborne. */
    double td_dist, td_vs; /**< Touchdown distance from the landing point (m), sink rate (m/s). */
    bool crashed;
    uint8_t order[24];     /**< Phases in the order they were entered. */
    int n_order;
    double dwell_s;        /**< Longest hover at a hover point, s. */
    double dwell_dist;     /**< Largest distance from the point during it, m. */
    double max_gs_oei;     /**< Largest ground speed 30 s after an engine failure, m/s. */
    double ga_t;           /**< Time of the first go-around (-1 if none), s. */
} mis_t;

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

static uint16_t ap(int lane)
{
    return W.lane[lane].fcs.p0.ap;
}

static double gs(void)
{
    return hypot(W.heli.vel_ned[0], W.heli.vel_ned[1]);
}

/** A fault with this code was tracked (raised) by the health partition of the lane. */
static bool fault_seen(int lane, fcs_fault_t code)
{
    const fcs_p2_t *p2 = &W.lane[lane].fcs.p2;
    uint8_t i;
    for (i = 0u; i < p2->n_faults; i++) {
        if (p2->faults[i].code == (uint8_t)code) return true;
    }
    return false;
}

static bool all_engaged(void)
{
    return W.lane[0].relay && W.lane[1].relay && W.lane[2].relay;
}

/** Collective in the detent (as the crew does before engaging), then press FMS. */
static void engage(void)
{
    UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
    run(1.0);
    UT_ASSERT(sim_command(&W, "route engage"));
}

static void mis_reset(mis_t *m)
{
    memset(m, 0, sizeof(*m));
    m->td_dist = -1.0;
    m->ga_t = -1.0;
}

/**
 * Fly until the mission ends in LANDED (or tmax), recording the tracking figures. stop_at > 0
 * ends the run at that time instead. on_ga, when set, is run once at the first go-around.
 */
static void fly(mis_t *m, double tmax, double fail_t, const char *on_ga)
{
    const double dt = 1.0 / WORLD_STEPS_PER_S;
    bool was_air = !W.heli.wow;
    double t_crz = 0.0;
    double dwell = 0.0;
    double dwell_far = 0.0;
    while (m->t < tmax) {
        const fcs_fms_t *f = fms(0);
        const fcs_fms_tlm_t *tl = &f->tlm;
        int i;
        world_step(&W);
        sim_tick(&W);
        m->t += dt;
        if (W.heli.crashed) {
            m->crashed = true;
            break;
        }
        if (m->n_order == 0 || m->order[m->n_order - 1] != f->phase) {
            if (m->n_order < (int)sizeof(m->order)) m->order[m->n_order++] = f->phase;
        }
        for (i = 1; i < (int)HAL_LANES; i++) {
            const fcs_fms_t *o = fms(i);
            double d = fabs(o->cmd.phi_cmd - f->cmd.phi_cmd) + fabs(o->cmd.hdot_cmd - f->cmd.hdot_cmd) +
                       fabs(o->cmd.spd_cmd - f->cmd.spd_cmd) + fabs(o->cmd.vn_cmd - f->cmd.vn_cmd) +
                       fabs(o->cmd.ve_cmd - f->cmd.ve_cmd);
            if (d > m->max_lane_diff) m->max_lane_diff = d;
            if (o->phase != f->phase || o->to != f->to) m->lane_mismatch = true;
        }
        if (f->started && f->phase >= FMS_CRUISE && f->phase <= FMS_APPROACH && !f->turn && f->ga == 0u) {
            const hal_wpt_t *p = (f->to > 0u) ? &f->route.wpt[f->to - 1u] : NULL;
            bool after_fo = (p != NULL) && (p->type == HAL_WPT_FLYOVER) &&
                            (hypot(W.heli.pos[0] - p->n, W.heli.pos[1] - p->e) < 1500.0);
            double *mx = after_fo ? &m->max_xte_fo : &m->max_xte;
            if (fabs(tl->xte) > *mx) *mx = fabs(tl->xte);
        }
        t_crz = (f->phase == FMS_CRUISE) ? t_crz + dt : 0.0;
        if (t_crz > 10.0 && !f->turn && fabs(tl->path_dev) > m->max_dev_crz) m->max_dev_crz = fabs(tl->path_dev);
        if (f->phase == FMS_APPROACH && f->ga == 0u && fabs(tl->path_dev) > m->max_dev_app) {
            m->max_dev_app = fabs(tl->path_dev);
        }
        if (f->dwell) {
            const hal_wpt_t *w = &f->route.wpt[f->to];
            double d = hypot(W.heli.pos[0] - w->n, W.heli.pos[1] - w->e);
            dwell += dt;
            if (d > dwell_far) dwell_far = d;
            if (dwell > m->dwell_s) {
                m->dwell_s = dwell;
                m->dwell_dist = dwell_far;
            }
        } else {
            dwell = 0.0;
            dwell_far = 0.0;
        }
        if (fail_t >= 0.0 && m->t > fail_t + 30.0 && gs() > m->max_gs_oei) m->max_gs_oei = gs();
        if (f->phase == FMS_GO_AROUND && m->ga_t < 0.0) {
            m->ga_t = m->t;
            if (on_ga != NULL) UT_ASSERT(sim_command(&W, on_ga));
        }
        if (!W.heli.wow) was_air = true;
        if (was_air && W.heli.wow && !m->touched) {
            const hal_wpt_t *lp = &f->route.wpt[f->route.n - 1u];
            m->touched = true;
            m->td_dist = hypot(W.heli.pos[0] - lp->n, W.heli.pos[1] - lp->e);
            m->td_vs = W.heli.vel_ned[2];
        }
        if (m->touched && f->phase == FMS_LANDED) {
            run(1.0);
            break;
        }
    }
}

static void print_order(const mis_t *m)
{
    int i;
    printf("    phases:");
    for (i = 0; i < m->n_order; i++) printf(" %s", sim_fms_phase_names[m->order[i]]);
    printf("\n");
}

/** The phases contain this sequence in order (not necessarily adjacent). */
static bool phases_in_order(const mis_t *m, const uint8_t *seq, int n)
{
    int i, k = 0;
    for (i = 0; i < m->n_order && k < n; i++) {
        if (m->order[i] == seq[k]) k++;
    }
    return k == n;
}

/* ---- Cases ------------------------------------------------------------------------------------ */

/**
 * Portland International (KPDX) to Troutdale (KTTD), 16 km, calm air: the FMS takes off, climbs
 * to 300 m, flies two legs with a fly-by turn, descends at the top of descent, flies the 7 deg
 * approach, decelerates to a hover 15 m above the landing point and lands. All three lanes
 * compute the same commands.
 * @verifies HLR-FCS-120 HLR-FCS-124 HLR-FCS-125 HLR-FCS-126 HLR-FCS-127 HLR-FCS-128
 *           HLR-FCS-131 HLR-FCS-133
 */
static void s_mission_calm(void)
{
    static const uint8_t k_seq[] = { FMS_TAKEOFF, FMS_CLIMB, FMS_CRUISE, FMS_DESCENT,
                                     FMS_APPROACH, FMS_LANDING, FMS_LANDED };
    mis_t m;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "env elev 9"));
    UT_ASSERT(sim_command(&W, "start ground_run hdg=90"));
    UT_ASSERT(sim_command(&W, "route clear"));
    UT_ASSERT(sim_command(&W, "route add -1500 6000 300 50 flyby"));
    UT_ASSERT(sim_command(&W, "route add -5045 12364 300 50 flyby"));
    UT_ASSERT(sim_command(&W, "route add -4370 15287 3 30 land"));
    UT_ASSERT(sim_command(&W, "route activate"));
    run(2.0);
    UT_EQ(fms(0)->stat, ROUTE_OK);
    UT_ASSERT(fms(0)->avail && fms(1)->avail && fms(2)->avail);
    engage();
    run(0.1);
    UT_ASSERT((ap(0) & AP_FMS) != 0u && (ap(0) & AP_AUTO_TO) != 0u);
    mis_reset(&m);
    fly(&m, 700.0, -1.0, NULL);
    print_order(&m);
    printf("    KPDX-KTTD calm: %.0f s, max xte %.1f m, alt error cruise %.1f m approach %.1f m, "
           "touchdown %.2f m from the point at %.2f m/s, lane difference %.1e\n",
           m.t, m.max_xte, m.max_dev_crz, m.max_dev_app, m.td_dist, m.td_vs, m.max_lane_diff);
    UT_ASSERT(!m.crashed);
    UT_ASSERT(phases_in_order(&m, k_seq, (int)UT_COUNT(k_seq)));
    UT_EQ(m.order[m.n_order - 1], FMS_LANDED);
    UT_ASSERT(m.max_xte < 15.0);
    UT_ASSERT(m.max_dev_crz < 3.0);
    UT_ASSERT(m.max_dev_app < 5.0);
    UT_ASSERT(m.touched && m.td_dist >= 0.0 && m.td_dist < 3.0);
    UT_ASSERT(m.td_vs < 1.0);
    UT_ASSERT(m.max_lane_diff < 1e-6);
    UT_ASSERT(!m.lane_mismatch);
    UT_ASSERT(all_engaged());
    UT_EQ(fms(0)->flt.active, 0);
    UT_EQ(ap(0) & AP_FMS, 0);
}

/**
 * Wind 200 deg / 10 m/s with turbulence and gusts, a fly-over point, a hover point (10 s hover)
 * and the landing point.
 * @verifies HLR-FCS-124 HLR-FCS-125 HLR-FCS-127 HLR-FCS-128
 */
static void s_mission_wind(void)
{
    static const uint8_t k_seq[] = { FMS_TAKEOFF, FMS_CLIMB, FMS_APPROACH, FMS_LANDING, FMS_LANDED };
    mis_t m;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "env wind 200 10 0.3"));
    UT_ASSERT(sim_command(&W, "env gust 5 20"));
    UT_ASSERT(sim_command(&W, "start ground_run hdg=90"));
    UT_ASSERT(sim_command(&W, "route load 0,1500,150,35,flyover 1500,4000,150,35,hover 1500,7000,0,30,land"));
    run(2.0);
    engage();
    mis_reset(&m);
    fly(&m, 700.0, -1.0, NULL);
    print_order(&m);
    printf("    wind 200/10 gusting: %.0f s, max xte %.1f m (%.1f m after the fly-over), alt error approach %.1f m, "
           "hover %.1f s within %.1f m, touchdown %.2f m at %.2f m/s\n",
           m.t, m.max_xte, m.max_xte_fo, m.max_dev_app, m.dwell_s, m.dwell_dist, m.td_dist, m.td_vs);
    UT_ASSERT(!m.crashed);
    UT_ASSERT(phases_in_order(&m, k_seq, (int)UT_COUNT(k_seq)));
    UT_ASSERT(m.max_xte < 25.0);
    UT_ASSERT(m.max_xte_fo > 10.0 && m.max_xte_fo < 80.0); /* fly-over: overshoot, then back */
    UT_ASSERT(m.max_dev_app < 10.0);
    UT_ASSERT(m.dwell_s > 9.5 && m.dwell_dist < 6.0);
    UT_ASSERT(m.touched && m.td_dist < 3.0);
    UT_ASSERT(m.td_vs < 1.0);
    UT_ASSERT(!m.lane_mismatch);
    UT_ASSERT(all_engaged());
}

/**
 * A microburst on short final pushes the aircraft off the glide path below the gate height:
 * the FMS reports the unstable approach, goes around (climb to the missed-approach altitude,
 * back to a fix 3 km out on the final track) and lands from the second approach.
 * @verifies HLR-FCS-129 HLR-FCS-132
 */
static void s_mission_go_around(void)
{
    mis_t m;
    int i;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start air n=0 e=1500 height=250 hdg=90 speed=40"));
    UT_ASSERT(sim_command(&W, "route load 0,2500,250,40,flyby 0,7000,0,30,land"));
    UT_ASSERT(sim_command(&W, "env microburst 0 6200 400 15"));
    run(2.0);
    engage();
    mis_reset(&m);
    fly(&m, 900.0, -1.0, "env microburst off");
    print_order(&m);
    printf("    go-around at %.0f s (gates %02x), %u go-around(s), touchdown %.2f m at %.2f m/s after %.0f s\n",
           m.ga_t, fms(0)->flt.detail[FMS_FLT_UNSTABLE], (unsigned)fms(0)->ga, m.td_dist, m.td_vs, m.t);
    UT_ASSERT(!m.crashed);
    UT_ASSERT(m.ga_t > 0.0);
    UT_EQ(fms(0)->ga, 1);
    for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT(fault_seen(i, FLT_FMS_UNSTABLE));
    UT_ASSERT(m.touched && m.td_dist < 3.0);
    UT_ASSERT(m.td_vs < 1.0);
    UT_EQ(m.order[m.n_order - 1], FMS_LANDED);
    UT_ASSERT(!m.lane_mismatch);
}

/**
 * Engine 1 flames out in cruise: the FMS reports OEI, slows to the safe single-engine speed,
 * continues the route and lands with its own gentle descent.
 * @verifies HLR-FCS-130
 */
static void s_mission_oei(void)
{
    mis_t m;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start air n=0 e=0 height=300 hdg=90 speed=50"));
    UT_ASSERT(sim_command(&W, "route load 0,3000,300,50,flyby 2000,8000,0,30,land"));
    UT_ASSERT(sim_command(&W, "at 20 fault eng 1 flameout"));
    run(2.0);
    engage();
    mis_reset(&m);
    fly(&m, 30.0, -1.0, NULL);
    UT_ASSERT((fms(0)->tlm.flags & FMS_F_OEI) != 0u);
    UT_ASSERT(fms(0)->tlm.spd_tgt <= FMS_V_OEI);
    fly(&m, 700.0, 20.0, NULL);
    print_order(&m);
    printf("    OEI in cruise: speed after 30 s at most %.1f m/s, touchdown %.2f m at %.2f m/s after %.0f s\n",
           m.max_gs_oei, m.td_dist, m.td_vs, m.t);
    UT_ASSERT(!m.crashed);
    UT_ASSERT(m.max_gs_oei < FMS_V_OEI + 3.0);
    UT_ASSERT(m.touched && m.td_dist < 3.0);
    UT_ASSERT(m.td_vs < 1.0);
    UT_EQ(m.order[m.n_order - 1], FMS_LANDED);
}

/**
 * The pilot moves the cyclic: the FMS drops out in every lane and the aircraft leaves the path.
 * Pressing FMS again resumes the mission on the same leg and the path is intercepted.
 * @verifies HLR-FCS-123
 */
static void s_mission_pilot_override(void)
{
    mis_t m;
    double xte_off;
    int i;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start air n=0 e=0 height=300 hdg=90 speed=50"));
    UT_ASSERT(sim_command(&W, "route load 0,4000,300,50,flyby 3000,9000,300,50,flyby 3000,14000,0,30,land"));
    run(2.0);
    engage();
    run(15.0);
    for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT((ap(i) & AP_FMS) != 0u);
    UT_ASSERT(sim_command(&W, "in 0 0.4 0.5 0"));
    run(4.0);
    UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
    for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT((ap(i) & AP_FMS) == 0u);
    run(15.0);
    xte_off = fabs(fms(0)->tlm.xte);
    UT_ASSERT(xte_off > 50.0);
    UT_EQ(fms(0)->phase, FMS_CRUISE);
    UT_ASSERT(sim_command(&W, "btn fms"));
    run(0.5);
    for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT((ap(i) & AP_FMS) != 0u);
    mis_reset(&m);
    fly(&m, 60.0, -1.0, NULL);
    printf("    override: %.0f m off the path, back within %.1f m 60 s after re-engagement, leg %u\n", xte_off,
           fabs(fms(0)->tlm.xte), (unsigned)fms(0)->to);
    UT_ASSERT(!m.crashed);
    UT_ASSERT(fabs(fms(0)->tlm.xte) < 10.0);
    UT_ASSERT(fms(0)->started);
    UT_EQ(fms(0)->flt.active & (1u << FMS_FLT_BANK_LIMIT), 0);
    for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT((ap(i) & AP_FMS) != 0u);
}

/**
 * Bad uploads are rejected with a reason and a fault, in every lane: a final leg too short, a
 * corrupted CRC, and a CRC corrupted in one lane only (the lanes disagree). The FMS cannot be
 * engaged; a good upload is then accepted.
 * @verifies HLR-FCS-121 HLR-FCS-122 HLR-FCS-131 HLR-FCS-132
 */
static void s_route_rejection(void)
{
    char json[SIM_MISSION_JSON_MAX];
    int i;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start ground_run"));
    UT_ASSERT(!sim_command(&W, "route add 1 2 3"));
    UT_ASSERT(!sim_command(&W, "route add 0 1000 100 30 sideways"));
    UT_ASSERT(sim_command(&W, "route load 0,2000,100,30,flyby 0,2300,0,20,land"));
    run(2.0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_EQ(fms(i)->stat, ROUTE_E_FINAL);
        UT_ASSERT(!fms(i)->loaded && !fms(i)->avail);
        UT_ASSERT(fault_seen(i, FLT_FMS_ROUTE_FINAL));
    }
    (void)sim_mission_json(&W, json, sizeof(json));
    UT_ASSERT(strstr(json, "\"route\":\"FINAL\"") != NULL);
    UT_ASSERT(strstr(json, "final approach leg too short (waypoint 2)") != NULL);
    engage();
    run(0.5);
    UT_EQ(ap(0) & AP_FMS, 0);

    UT_ASSERT(sim_command(&W, "route load 0,2000,100,30,flyby 0,4000,0,20,land"));
    UT_ASSERT(sim_command(&W, "route corrupt"));
    run(2.0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_EQ(fms(i)->stat, ROUTE_E_CRC);
        UT_ASSERT(fault_seen(i, FLT_FMS_ROUTE_CRC));
    }

    UT_ASSERT(sim_command(&W, "route corrupt B"));
    run(0.3);
    UT_EQ(fms(0)->stat, ROUTE_PENDING);
    run(2.0);
    UT_EQ(fms(0)->stat, ROUTE_E_MISMATCH);
    UT_EQ(fms(1)->stat, ROUTE_E_CRC);
    UT_EQ(fms(2)->stat, ROUTE_E_MISMATCH);
    UT_ASSERT(fault_seen(0, FLT_FMS_ROUTE_MISMATCH) && fault_seen(2, FLT_FMS_ROUTE_MISMATCH));
    for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT(!fms(i)->loaded);
    engage();
    run(0.5);
    UT_EQ(ap(0) & AP_FMS, 0);

    UT_ASSERT(sim_command(&W, "route activate"));
    run(2.0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_EQ(fms(i)->stat, ROUTE_OK);
        UT_ASSERT(fms(i)->loaded && fms(i)->avail);
        UT_EQ(fms(i)->route.id, W.mis.up.id);
        UT_EQ(fms(i)->route.crc, W.mis.up.crc);
    }
    (void)sim_mission_json(&W, json, sizeof(json));
    UT_ASSERT(strstr(json, "\"route\":\"OK\"") != NULL);
    UT_ASSERT(strstr(json, "\"phase\":\"PREFLIGHT\"") != NULL);
    UT_ASSERT(strstr(json, "\"type\":\"land\"") != NULL);
}

void suite_missions(void)
{
    static const ut_case_t cases[] = {
        { "route rejection: short final, CRC, lanes disagree", s_route_rejection },
        { "mission KPDX to KTTD in calm air", s_mission_calm },
        { "mission in wind with fly-over and hover points", s_mission_wind },
        { "mission: unstable approach, go-around and second approach", s_mission_go_around },
        { "mission: engine failure in cruise", s_mission_oei },
        { "mission: pilot override and re-engagement", s_mission_pilot_override },
    };
    (void)ut_run("Missions", cases, UT_COUNT(cases));
}
