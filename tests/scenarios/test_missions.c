/**
 * @file test_missions.c
 * @brief Closed-loop mission tests: the flight-management system of the three lanes flies
 *        complete routes on the helicopter model (take-off, climb, cruise, descent, approach,
 *        landing), with wind, an unstable approach, an engine failure and a pilot override,
 *        rejects bad route uploads, and sends the obstacle list with the route.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "commands.h"
#include "drivetrain.h"
#include "fcs_geo.h"
#include "fcs_internal.h"
#include "mission.h"
#include "obst_icd.h"
#include "pad_sim.h"
#include "route_plan_params.h"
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
    const char *on_gates;  /**< Command run once when the approach gates are first armed. */
    bool gates_seen;       /**< The gates have been armed. */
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
        if (p2->faults[i].code == (uint16_t)code) return true;
    }
    return false;
}

/** A fault with this code (and detail, 0xFF: any) is active in the health partition of the lane. */
static bool fault_on(int lane, fcs_fault_t code, uint8_t detail)
{
    const fcs_p2_t *p2 = &W.lane[lane].fcs.p2;
    uint8_t i;
    for (i = 0u; i < p2->n_faults; i++) {
        const fcs_fault_entry_t *f = &p2->faults[i];
        if (f->active && (f->code == (uint16_t)code) && ((detail == 0xFFu) || (f->detail == detail))) return true;
    }
    return false;
}

/** The crew alert is shown by the lane. */
static bool has_cas(int lane, int c)
{
    const msg_tlm_health_t *h = &W.lane[lane].tlm.health;
    int i;
    for (i = 0; i < h->n_cas && i < (int)FCS_CAS_MAX; i++) {
        if (h->cas[i] == (uint8_t)c) return true;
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

/** Run simulator commands separated by ';'. */
static void commands(const char *list)
{
    char buf[256];
    char *p, *next;
    (void)snprintf(buf, sizeof(buf), "%s", list);
    for (p = buf; p != NULL; p = next) {
        next = strchr(p, ';');
        if (next != NULL) *next++ = '\0';
        UT_ASSERT(sim_command(&W, p));
    }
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
            const fcs_wpt_t *p = (f->to > 0u) ? &f->route.wpt[f->to - 1u] : NULL;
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
            const fcs_wpt_t *w = &f->route.wpt[f->to];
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
        if (f->gates && !m->gates_seen) {
            m->gates_seen = true;
            if (m->on_gates != NULL) commands(m->on_gates);
        }
        if (f->phase == FMS_GO_AROUND && m->ga_t < 0.0) {
            m->ga_t = m->t;
            if (on_ga != NULL) commands(on_ga);
        }
        if (!W.heli.wow) was_air = true;
        if (was_air && W.heli.wow && !m->touched) {
            const fcs_wpt_t *lp = &f->route.wpt[f->route.n - 1u];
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
 * The same 16 km mission flown 406 km from the route's reference point (the simulator's origin,
 * 52 N), where the meridians have converged by 4 deg: the receivers give WGS-84 positions and
 * true velocities, the AHRS a true heading; the lanes navigate from an anchor near the aircraft
 * and fly each leg in the frame of its end. Tracking, the approach and the touchdown are as at
 * the origin, and the lanes compute the same commands.
 * @verifies HLR-FCS-250 HLR-FCS-251 HLR-FCS-252 HLR-FCS-253 LLR-FCS-FMS-254 LLR-FCS-FMS-255
 *           LLR-FCS-FMS-256 LLR-FCS-FMS-257 LLR-FCS-FMS-258 LLR-FCS-FMS-250 LLR-FCS-FMS-251
 *           LLR-FCS-FMS-253 LLR-FCS-GUI-250 LLR-FCS-SER-250 LLR-FCS-SER-251 LLR-HAL-BUS-250
 *           LLR-HAL-BUS-172 LLR-HAL-BUS-173
 */
static void s_mission_far(void)
{
    static const uint8_t k_seq[] = { FMS_TAKEOFF, FMS_CLIMB, FMS_CRUISE, FMS_DESCENT,
                                     FMS_APPROACH, FMS_LANDING, FMS_LANDED };
    const double n0 = 250000.0, e0 = -320000.0;
    const fcs_p0_t *p0 = &W.lane[0].fcs.p0;
    mis_t m;
    char cmd[160];
    double conv, lat, lon, dn, de;
    hal_geo_t anchor0;
    int i;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "env elev 9"));
    (void)snprintf(cmd, sizeof(cmd), "start ground_run n=%.0f e=%.0f hdg=90", n0, e0);
    UT_ASSERT(sim_command(&W, cmd));
    UT_ASSERT(sim_command(&W, "route clear"));
    (void)snprintf(cmd, sizeof(cmd), "route add %.0f %.0f 300 50 flyby", n0 - 1500.0, e0 + 6000.0);
    UT_ASSERT(sim_command(&W, cmd));
    (void)snprintf(cmd, sizeof(cmd), "route add %.0f %.0f 300 50 flyby", n0 - 5045.0, e0 + 12364.0);
    UT_ASSERT(sim_command(&W, cmd));
    (void)snprintf(cmd, sizeof(cmd), "route add %.0f %.0f 3 30 land", n0 - 4370.0, e0 + 15287.0);
    UT_ASSERT(sim_command(&W, cmd));
    UT_ASSERT(sim_command(&W, "route activate"));
    run(3.0);
    /* where the aircraft is: 4 deg of grid convergence; the lanes read a true heading */
    conv = W.geo_conv * 57.29577951;
    printf("    406 km from the origin: grid convergence %.2f deg, lane heading %.2f deg true (simulator 90.00)\n",
           conv, (double)p0->nav.psi * 57.29577951);
    UT_ASSERT(fabs(conv) > 3.5 && fabs(conv) < 4.5);
    UT_NEAR((double)p0->nav.psi * 57.29577951, 90.0 + conv, 0.3);
    /* the navigation position is the aircraft's WGS-84 position, to the receivers' error */
    world_geo_deg(&W, W.heli.pos[0], W.heli.pos[1], &lat, &lon);
    UT_ASSERT(p0->nav.vel_ok);
    UT_NEAR((double)p0->nav.pos.lat / 2147483648.0 * 180.0, lat, 5.0 / 111000.0);
    UT_NEAR((double)p0->nav.pos.lon / 2147483648.0 * 180.0, lon, 5.0 / 65000.0);
    /* the anchor is at the aircraft, not at the origin 406 km away */
    UT_ASSERT(fabsf(p0->navf.pn) <= FNP_ANCHOR_D && fabsf(p0->navf.pe) <= FNP_ANCHOR_D);
    anchor0 = p0->navf.anchor;
    /* the route is the one uploaded: waypoints in the coordinates of the route, 406 km out */
    UT_EQ(fms(0)->stat, ROUTE_OK);
    UT_NEAR(fms(0)->route.wpt[2].n, n0 - 4370.0, 0.5);
    UT_NEAR(fms(0)->route.wpt[2].e, e0 + 15287.0, 0.5);
    /* the leg on the Earth: the simulator's plane (the sphere of its origin's radius, 0.07 %
       stretched across the line from the origin here) and the lanes' sphere of the local
       radius differ by 0.02 % */
    UT_NEAR(fms(0)->len[1], hypot(3545.0, 6364.0), 4.0);
    UT_ASSERT(fms(0)->avail && fms(1)->avail && fms(2)->avail);
    engage();
    run(0.1);
    UT_ASSERT((ap(0) & AP_FMS) != 0u && (ap(0) & AP_AUTO_TO) != 0u);
    mis_reset(&m);
    fly(&m, 700.0, -1.0, NULL);
    print_order(&m);
    printf("    mission 406 km out: %.0f s, max xte %.1f m, alt error cruise %.1f m approach %.1f m, "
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
    /* the anchor followed the aircraft over the 16 km, the same in every lane to a few metres */
    UT_ASSERT(!fcs_geo_same(anchor0, p0->navf.anchor));
    for (i = 1; i < (int)HAL_LANES; i++) {
        float an, ae;
        fcs_geo_delta(p0->navf.anchor, W.lane[i].fcs.p0.navf.anchor, &an, &ae);
        UT_ASSERT(hypotf(an, ae) < 2.0f * FNP_ANCHOR_D);
        fcs_geo_delta(p0->nav.pos, W.lane[i].fcs.p0.nav.pos, &an, &ae);
        UT_ASSERT(hypotf(an, ae) < 0.05f); /* the lanes' positions agree to centimetres */
    }
    /* the touchdown in WGS-84: the landing point as it was uploaded */
    world_geo_local(&W, (double)fms(0)->up.wpt[2].pos.lat / 2147483648.0 * 180.0,
                    (double)fms(0)->up.wpt[2].pos.lon / 2147483648.0 * 180.0, &dn, &de);
    UT_NEAR(hypot(W.heli.pos[0] - dn, W.heli.pos[1] - de), m.td_dist, 0.5);
    /* the no-fault record: no navigation, sensor or FMS fault in any lane */
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT(!fault_seen(i, FLT_SENSOR));
        UT_ASSERT(!fault_seen(i, FLT_FMS_DISAGREE));
        UT_ASSERT(!fault_seen(i, FLT_INPUT));
    }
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
 * A 60 m jump of the satellite position and altitude in all three lanes as the approach gates
 * arm puts the aircraft off the final track and the glide path below the gate height: the FMS
 * reports the unstable approach, goes around (climb to the missed-approach altitude, back to
 * a fix 3 km out on the final track) and lands from the second approach once the error has
 * gone.
 * @verifies HLR-FCS-129 HLR-FCS-132
 */
static void s_mission_go_around(void)
{
    mis_t m;
    int i;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start air n=0 e=1500 height=250 hdg=90 speed=40"));
    UT_ASSERT(sim_command(&W, "route load 0,2500,250,40,flyby 0,7000,0,30,land"));
    run(2.0);
    engage();
    mis_reset(&m);
    m.on_gates = "fault gnss A bias 60;fault gnss B bias 60;fault gnss C bias 60";
    fly(&m, 900.0, -1.0, "fault clear");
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
 * Regression of the stop at the start of the descent seen once in an interactive KLAX to KSFO
 * flight (pull request #85): the same transition flown as the simulator flies it interactively,
 * with the forward cameras and the vision computer on and the collective lever in its detent,
 * cruising above the radar altimeter's range. From the start of the descent the mission goes on:
 * FMS engaged in every lane, no autopilot mode dropped, no hover or stop (ground speed kept), no
 * FMS fault, no HEIGHT INVALID, no sensed obstacle; the descent goes on for 150 s. (The
 * interactive stop was the simulator process ending, not the flight software:
 * docs/design/mission-planning.md.)
 * @verifies HLR-FCS-126 HLR-FCS-131 HLR-FCS-351
 */
static void s_mission_descent_start(void)
{
    mis_t m;
    const fcs_p0_t *p = &W.lane[0].fcs.p0;
    double t_des = -1.0, alt_des = 0.0, min_gs = 1e9;
    bool dropped = false, stopped = false, hgt = false;
    int i;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start air n=0 e=0 height=1500 hdg=90 speed=60"));
    UT_ASSERT(sim_command(&W, "route load 0,3000,1500,60,flyby 0,26000,0,30,land"));
    UT_ASSERT(sim_command(&W, "vision on"));
    run(2.0);
    engage();
    mis_reset(&m);
    while (m.t < 900.0 && !m.crashed && (t_des < 0.0 || m.t < t_des + 150.0)) {
        fly(&m, m.t + 0.5, -1.0, NULL);
        if (t_des < 0.0 && fms(0)->phase == FMS_DESCENT) {
            t_des = m.t;
            alt_des = (double)p->nav.alt;
        }
        if (t_des >= 0.0) {
            for (i = 0; i < (int)HAL_LANES; i++) {
                if ((ap(i) & AP_FMS) == 0u || W.lane[i].fcs.p0.ap_disc_timer != 0u) dropped = true;
                if (W.lane[i].fcs.p0.nav.hgt_inv) hgt = true;
            }
            if (fms(0)->phase < FMS_APPROACH && gs() < min_gs) min_gs = gs();
            if (fms(0)->dwell || fms(0)->flt.active != 0u) stopped = true;
        }
    }
    print_order(&m);
    printf("    descent started after %.0f s at %.0f m; 150 s on: phase %u, %.0f m lower, "
           "ground speed at least %.1f m/s before the approach, vision %s\n",
           t_des, alt_des, (unsigned)fms(0)->phase, alt_des - (double)p->nav.alt, min_gs,
           W.vis.running ? "running" : "OFF");
    UT_ASSERT(!m.crashed);
    UT_ASSERT(t_des > 0.0);
    UT_ASSERT(W.cam.on && W.vis.running);
    UT_ASSERT(!dropped && !stopped && !hgt);
    UT_ASSERT(min_gs > 25.0);
    UT_ASSERT(fms(0)->phase == FMS_DESCENT || fms(0)->phase == FMS_APPROACH);
    UT_ASSERT(alt_des - (double)p->nav.alt > 200.0);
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

/** The reason the FMS mode is not engaged, as the lanes report it and the ground station shows it. */
static uint8_t why(int lane)
{
    return W.lane[lane].fcs.p0.fms_why;
}

/** Poll the game controller module for dt seconds from t (wall-clock seconds of the module). */
static void pad_poll_for(double t, double dt)
{
    double end = t + dt;
    for (; t < end; t += 0.005) {
        pad_sim_poll(&W, t, false, NULL);
    }
}

/**
 * ENGAGE with the collective out of the hold detent: the FMS engages and drops out in the same
 * frame, and every lane says why (collective); the mission JSON carries the reason. With the lever
 * back in the detent ENGAGE works and the reason clears; a cyclic input then drops the mode with
 * its own reason; a refused button without a route says "route"; the crew's own disengagement
 * clears the reason. With a game controller (the virtual one here) ENGAGE puts its lever in the
 * detent first, so one press is enough.
 * @verifies HLR-FCS-216 LLR-FCS-MOD-203 LLR-FCS-OUT-201
 */
static void s_engage_reasons(void)
{
    char json[SIM_MISSION_JSON_MAX];
    int i;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start air n=0 e=0 height=300 hdg=90 speed=50"));
    UT_ASSERT(sim_command(&W, "btn fms")); /* no route yet: refused */
    run(0.3);
    for (i = 0; i < (int)HAL_LANES; i++) UT_EQ(why(i), FMS_WHY_ROUTE);
    (void)sim_mission_json(&W, json, sizeof(json));
    UT_ASSERT(strstr(json, "\"why\":\"route\"") != NULL);
    UT_ASSERT(strstr(json, "\"why_text\":\"no route uploaded\"") != NULL);
    UT_ASSERT(sim_command(&W, "route load 0,4000,300,50,flyby 3000,9000,300,50,flyby 3000,14000,0,30,land"));
    run(2.0);
    UT_ASSERT(sim_command(&W, "in 0 0 0.62 0")); /* lever above the detent */
    run(1.0);
    UT_ASSERT(sim_command(&W, "route engage"));
    run(0.3);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_EQ(ap(i) & AP_FMS, 0);
        UT_EQ(why(i), FMS_WHY_COLL);
    }
    (void)sim_mission_json(&W, json, sizeof(json));
    UT_ASSERT(strstr(json, "\"engaged\":false") != NULL);
    UT_ASSERT(strstr(json, "\"why\":\"coll\"") != NULL);
    UT_ASSERT(strstr(json, "collective out of the hold detent") != NULL);
    engage(); /* lever to the detent, then ENGAGE */
    run(0.3);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT((ap(i) & AP_FMS) != 0u);
        UT_EQ(why(i), FMS_WHY_NONE);
    }
    (void)sim_mission_json(&W, json, sizeof(json));
    UT_ASSERT(strstr(json, "\"why\":\"\"") != NULL);
    UT_ASSERT(sim_command(&W, "in 0.4 0 0.5 0")); /* cyclic forward */
    run(1.0);
    UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
    run(0.5);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_EQ(ap(i) & AP_FMS, 0);
        UT_EQ(why(i), FMS_WHY_CYCLIC);
    }
    UT_ASSERT(sim_command(&W, "btn fms"));
    run(1.0);
    UT_ASSERT((ap(0) & AP_FMS) != 0u);
    UT_ASSERT(sim_command(&W, "btn fms")); /* the crew disengages: no reason */
    run(1.0);
    UT_EQ(ap(0) & AP_FMS, 0);
    UT_EQ(why(0), FMS_WHY_NONE);
    /* the game controller holds the lever above the detent: ENGAGE moves it there first */
    pad_sim_init(&W, "", false);
    UT_ASSERT(pad_sim_command(&W, "pad press l1")); /* the controller takes the inceptors */
    pad_poll_for(100.0, 0.2);
    UT_ASSERT(pad_sim_active());
    UT_ASSERT(pad_sim_command(&W, "pad axis ry -1")); /* lever up */
    pad_poll_for(100.2, 1.0);
    UT_ASSERT(pad_sim_command(&W, "pad axis ry 0"));
    pad_poll_for(101.2, 0.05);
    UT_ASSERT(W.ck.coll > 0.56);
    run(0.5);
    UT_ASSERT(sim_command(&W, "route engage"));
    UT_NEAR(W.ck.coll, 0.5, 1e-9);
    UT_EQ(ap(0) & AP_FMS, 0); /* the button follows when the lever has settled */
    run(1.0);
    pad_poll_for(101.3, 0.2);
    UT_NEAR(W.ck.coll, 0.5, 1e-9); /* it stays there */
    UT_ASSERT((ap(0) & AP_FMS) != 0u);
    UT_EQ(why(0), FMS_WHY_NONE);
    UT_ASSERT(pad_sim_command(&W, "pad virtual off"));
    pad_sim_shutdown(&W);
}

/**
 * Bad uploads are rejected with a reason and a fault, in every lane: a final leg too short, a
 * corrupted CRC, and a CRC corrupted in one lane only (the lanes disagree). The FMS cannot be
 * engaged; a good upload is then accepted.
 * @verifies HLR-FCS-121 HLR-FCS-122 HLR-FCS-131 HLR-FCS-132 HLR-HAL-065 LLR-HAL-BUS-171 LLR-HAL-BUS-172
 *           LLR-HAL-BUS-173 LLR-HAL-BUS-174 LLR-HAL-BUS-184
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

/**
 * The obstacle list goes up with every route, under the route's upload number, over the mission
 * data loader's CAN-B segments to the HAL of every lane: the empty list first, then a list of
 * three obstacles; a CRC corrupted in lane B's copy is refused there only (fault 0x0213), and the
 * status JSON shows the list.
 * @verifies HLR-HAL-068 HLR-HAL-069 LLR-HAL-BUS-186 LLR-HAL-BUS-187 LLR-HAL-OBST-010
 */
static void s_obstacle_uplink(void)
{
    static hal_obstacles_t got;
    static char json[SIM_MISSION_JSON_MAX];
    hal_obstacles_t *up = &W.mis.obst_up;
    int i;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start ground_run"));
    run(0.5);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_EQ(hal_sitl_obstacles_read(&W.lane[i].io, &got), HAL_E_INVALID);
    }
    UT_ASSERT(sim_command(&W, "route load 0,2000,100,30,flyby 0,4000,0,20,land"));
    run(0.5);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_EQ(hal_sitl_obstacles_read(&W.lane[i].io, &got), HAL_OK);
        UT_EQ(got.id, W.mis.up.id);
        UT_EQ(got.n, 0u);
        UT_EQ(got.crc, up->crc);
    }
    /* three obstacles: a wall across the route, a cylinder and a raised block */
    up->n = 3u;
    up->obst[0].kind = (uint8_t)HAL_OBST_BOX;
    up->obst[0].n = 0.0f;
    up->obst[0].e = 1500.0f;
    up->obst[0].half_len = 200.0f;
    up->obst[0].half_wid = 2.0f;
    up->obst[0].hdg_deg = 0.0f;
    up->obst[0].top = 80.0f;
    up->obst[1].kind = (uint8_t)HAL_OBST_CYLINDER;
    up->obst[1].n = 300.0f;
    up->obst[1].e = 1000.0f;
    up->obst[1].half_len = 40.0f;
    up->obst[1].half_wid = 40.0f;
    up->obst[1].top = 150.0f;
    up->obst[2].kind = (uint8_t)HAL_OBST_BOX;
    up->obst[2].group = 1u;
    up->obst[2].n = -200.0f;
    up->obst[2].e = 2500.0f;
    up->obst[2].half_len = 50.0f;
    up->obst[2].half_wid = 30.0f;
    up->obst[2].hdg_deg = 90.0f;
    up->obst[2].bottom = 40.0f;
    up->obst[2].top = 60.0f;
    up->crc = obst_icd_crc(up);
    run(0.5);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_EQ(hal_sitl_obstacles_read(&W.lane[i].io, &got), HAL_OK);
        UT_EQ(got.id, W.mis.up.id);
        UT_ASSERT(memcmp(&got, up, sizeof(got)) == 0);
    }
    W.mis.obst_corrupt = 2u; /* lane B */
    run(0.5);
    UT_EQ(hal_sitl_obstacles_read(&W.lane[0].io, &got), HAL_OK);
    UT_EQ(hal_sitl_obstacles_read(&W.lane[1].io, &got), HAL_E_INVALID);
    UT_EQ(hal_sitl_obstacles_read(&W.lane[2].io, &got), HAL_OK);
    UT_ASSERT(hal_sitl_fault_count(&W.lane[1].io.drv, BP_FLT_CAN_OBST_CRC) > 0u);
    UT_EQ(hal_sitl_fault_count(&W.lane[0].io.drv, BP_FLT_CAN_OBST_CRC), 0u);
    W.mis.obst_corrupt = 0u;
    run(0.5);
    UT_EQ(hal_sitl_obstacles_read(&W.lane[1].io, &got), HAL_OK);
    (void)sim_mission_json(&W, json, sizeof(json));
    UT_ASSERT(strstr(json, "\"obst\":{\"id\":") != NULL);
    UT_ASSERT(strstr(json, "\"n\":3,") != NULL);
    /* a new upload replaces it (the list here is empty again) under the new number */
    UT_ASSERT(sim_command(&W, "route activate"));
    run(0.5);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_EQ(hal_sitl_obstacles_read(&W.lane[i].io, &got), HAL_OK);
        UT_EQ(got.id, W.mis.up.id);
        UT_EQ(got.n, 0u);
    }
}

/** Seattle-Tacoma (KSEA): aerodrome reference point and elevation (132 m). */
#define TEST_GEO_KSEA "geo origin 47.46380 -122.30800 132 KSEA"

/**
 * The PFD's radar height field as the simulator sends it (signal fcs.ra in sim/sitl_main.c, from
 * the P0 telemetry of the lane shown): the radar height, or NaN (shown as RA ---) unless ra_ok.
 */
static double ra_field(void)
{
    const sim_lane_t *SL = &W.lane[world_fcs_lane(&W)];
    bool ok = SL->tlm_ok && SL->run == LP_RUNNING;
    return (ok && SL->tlm.fcs.nav.ra_ok) ? (double)SL->tlm.fcs.nav.ra : NAN;
}

/**
 * Radar altimeter accuracy allowed against the true height: 1 m plus 2 % of the height, the
 * radar model's scale, offset and noise at about 3 sigma (sim/noise_params.h NZP_RA_*).
 */
static double ra_tol(void)
{
    return 1.0 + (0.02 * world_agl(&W));
}

/** The navigation of every lane gives this height source; lane 0's estimate within tol of truth. */
static void check_agl(uint8_t src, double tol)
{
    int i;
    for (i = 0; i < (int)HAL_LANES; i++) {
        const fcs_nav_t *n = &W.lane[i].fcs.p0.nav;
        UT_EQ(n->agl_src, src);
        UT_EQ(n->agl_ok, src != (uint8_t)AGL_NONE);
        UT_EQ(n->ra_ok, src == (uint8_t)AGL_RADAR);
        if (src == (uint8_t)AGL_RADAR) {
            UT_NEAR(n->agl, W.lane[i].fcs.p0.v.radalt.height, 1e-4); /* the voted radar height */
        }
    }
    if (src != (uint8_t)AGL_NONE) {
        UT_NEAR(W.lane[0].fcs.p0.nav.agl, world_agl(&W), tol);
    } else {
        UT_NEAR(W.lane[0].fcs.p0.nav.agl, 0.0, 1e-6);
    }
    /* the radar height field shows a number only with the radar in range */
    if (src == (uint8_t)AGL_RADAR) {
        UT_NEAR(ra_field(), world_agl(&W), ra_tol());
    } else {
        UT_ASSERT(isnan(ra_field()));
    }
}

/**
 * Height above ground at an elevated field: Seattle-Tacoma (`geo origin`, 132 m). Learned from
 * the radar altimeter at 300 m and held after a climb above the radar's 400 m range (no longer
 * the height above sea level), with the radar height field blank; started at 500 m with nothing
 * learned it is invalid (and does not make the phase LANDING) until a flight plan gives the
 * aerodrome elevation, and the radar takes over again below 400 m; a radar ground elevation 50 m
 * off the plan's at the departure trips the monitor.
 * @verifies HLR-FCS-134
 */
static void s_agl_elevated_field(void)
{
    int i;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, TEST_GEO_KSEA));
    UT_NEAR(W.env.elev, 132.0, 1e-9);
    UT_ASSERT(sim_command(&W, "start air height=300 speed=0"));
    run(3.0);
    check_agl((uint8_t)AGL_RADAR, ra_tol());
    UT_ASSERT(W.lane[0].fcs.p0.nav.gnd_ok);
    UT_NEAR(W.lane[0].fcs.p0.nav.gnd_elev, 132.0, 1.5);
    UT_ASSERT(sim_command(&W, "sel alt 700"));
    UT_ASSERT(sim_command(&W, "btn ap_alt"));
    run(1.0);
    for (i = 0; i < 240 && world_agl(&W) < 520.0; i++) run(1.0);
    run(5.0);
    printf("    KSEA: learned ground %.1f m; at %.0f m above ground the estimate is %.1f m (altitude %.1f m), "
           "RA field %s\n", W.lane[0].fcs.p0.nav.gnd_elev, world_agl(&W), W.lane[0].fcs.p0.nav.agl,
           W.lane[0].fcs.p0.nav.alt, isnan(ra_field()) ? "---" : "a number");
    UT_ASSERT(world_agl(&W) > 480.0);
    check_agl((uint8_t)AGL_HELD, 3.0);
    UT_ASSERT(W.lane[0].fcs.p0.nav.agl < W.lane[0].fcs.p0.nav.alt - 100.0);

    /* started above the radar's range: nothing learned, no estimate */
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, TEST_GEO_KSEA));
    UT_ASSERT(sim_command(&W, "start air height=500 speed=0"));
    run(3.0);
    check_agl((uint8_t)AGL_NONE, 0.0);
    UT_ASSERT(sim_command(&W, "in 0 0 0.3 0"));
    run(4.0);
    UT_ASSERT(W.heli.vel_ned[2] > 0.5);
    for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT(W.lane[i].fcs.p0.phase != PH_LANDING);
    UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
    /* a flight plan gives the departure elevation */
    UT_ASSERT(sim_command(&W, "route load 0,3000,500,40,flyby 0,6000,0,30,land"));
    run(3.0);
    check_agl((uint8_t)AGL_PLAN, 3.0);
    /* down into the radar's range: the radar again */
    UT_ASSERT(sim_command(&W, "in 0 0 0.3 0"));
    for (i = 0; i < 120 && world_agl(&W) > 360.0; i++) run(1.0);
    UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
    run(2.0);
    check_agl((uint8_t)AGL_RADAR, ra_tol());

    /* the radar sees the departure 50 m above the plan's elevation: monitor trips. The field is
       at 182 m from the start: on the ground the radar-aided navigation holds its ground
       elevation (LLR-FCS-NAV-116), so a step of the field under a parked aircraft is not seen. */
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, TEST_GEO_KSEA));
    UT_ASSERT(sim_command(&W, "route load 0,3000,300,40,flyby 0,6000,0,30,land")); /* plan: 132 m */
    UT_ASSERT(sim_command(&W, "env elev 182"));
    UT_ASSERT(sim_command(&W, "start ground_run"));
    run(8.0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT(!fms(i)->elev_ok);
        UT_ASSERT(fault_seen(i, FLT_FMS_ELEV));
        UT_EQ(fms(i)->flt.detail[FMS_FLT_ELEV], FMS_ELEV_AT_DEP);
    }
    UT_ASSERT(sim_command(&W, "route activate")); /* uploaded again with the new elevation */
    run(3.0);
    for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT(fms(i)->elev_ok && fms(i)->elev_timer == 0u);
}

/** Degrees per radian. */
#define TEST_R2D (180.0 / 3.14159265358979)

/** Air-relative sideslip of the aircraft, deg (wind in body axes, small pitch and bank). */
static double sideslip_deg(void)
{
    const heli_t *h = &W.heli;
    double c = cos(h->psi), sn = sin(h->psi);
    double u = h->vel[0] - ((h->wind[0] * c) + (h->wind[1] * sn));
    double v = h->vel[1] - ((-h->wind[0] * sn) + (h->wind[1] * c));
    return atan2(v, u) * TEST_R2D;
}

/** Heading minus the reference, deg in -180..180. */
static double heading_err_deg(double ref)
{
    return remainder(W.heli.psi * TEST_R2D - ref, 360.0);
}

/**
 * Ten minutes of autopilot cruise (ALT, HDG, SPD) at 50 m/s in calm air, then a turn to a new
 * heading and back: the sideslip stays below 3 deg throughout and the heading within 1 deg of
 * the selected heading once established (it used to build up 15 deg of sideslip in 200 s).
 * @verifies HLR-FCS-135
 */
static void s_ap_cruise_sideslip(void)
{
    double t0, beta_max = 0.0, hdg_max = 0.0;
    int i;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start air height=300 hdg=90 speed=50"));
    UT_ASSERT(sim_command(&W, "sel hdg 90"));
    UT_ASSERT(sim_command(&W, "sel spd 50"));
    UT_ASSERT(sim_command(&W, "sel alt 300"));
    run(1.0);
    UT_ASSERT(sim_command(&W, "btn ap_alt"));
    UT_ASSERT(sim_command(&W, "btn ap_hdg"));
    UT_ASSERT(sim_command(&W, "btn ap_spd"));
    run(1.0);
    for (i = 0; i < (int)HAL_LANES; i++) UT_EQ(ap(i) & (AP_ALT | AP_HDG | AP_SPD), AP_ALT | AP_HDG | AP_SPD);
    t0 = W.heli.t;
    while (W.heli.t - t0 < 600.0) {
        run(1.0);
        if (fabs(sideslip_deg()) > beta_max) beta_max = fabs(sideslip_deg());
        if ((W.heli.t - t0 > 60.0) && (fabs(heading_err_deg(90.0)) > hdg_max)) hdg_max = fabs(heading_err_deg(90.0));
    }
    printf("    10 min cruise: sideslip at most %.2f deg, heading within %.2f deg, speed %.1f m/s\n", beta_max,
           hdg_max, W.lane[0].fcs.p0.nav.vx);
    UT_ASSERT(beta_max < 3.0);
    UT_ASSERT(hdg_max < 1.0);
    UT_NEAR(W.lane[0].fcs.p0.nav.vx, 50.0, 1.0);
    UT_NEAR(heli_height(&W.heli), 300.0, 5.0);
    /* a turn to 180 and back */
    UT_ASSERT(sim_command(&W, "sel hdg 180"));
    beta_max = 0.0;
    for (i = 0; i < 90; i++) {
        run(1.0);
        if (fabs(sideslip_deg()) > beta_max) beta_max = fabs(sideslip_deg());
    }
    UT_ASSERT(fabs(heading_err_deg(180.0)) < 1.0);
    UT_ASSERT(sim_command(&W, "sel hdg 90"));
    for (i = 0; i < 90; i++) {
        run(1.0);
        if (fabs(sideslip_deg()) > beta_max) beta_max = fabs(sideslip_deg());
    }
    printf("    turns to 180 and back: sideslip at most %.2f deg, heading error %.2f deg\n", beta_max,
           heading_err_deg(90.0));
    UT_ASSERT(beta_max < 3.0);
    UT_ASSERT(fabs(heading_err_deg(90.0)) < 1.0);
}

/**
 * Cross-lane equalisation in flight: lane B's active leg is upset (as by a memory upset) while the
 * FMS steers, and B takes the leg of lanes A and C back after FMS_EQ_MS, with no alert. Then, with
 * the FMS no longer steering (pilot override, mission state kept), B's leg is held upset and its
 * equalisation held off: after FMS_DISAGREE_MS lanes A and C report FMS DISAGREE naming lane B and
 * B names A and C (fault and caution); everything clears once the upset ends.
 * @verifies HLR-FCS-212 HLR-FCS-213 LLR-FCS-FMS-071 LLR-FCS-CTL-602 LLR-FCS-CAS-603
 */
static void s_fms_equalisation(void)
{
    fcs_fms_t *b = &W.lane[1].fcs.p0.fms;
    const uint8_t lane_b = 1u << 1;
    const uint8_t lanes_ac = (1u << 0) | (1u << 2);
    uint8_t wrong;
    int i, k;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start air n=0 e=0 height=300 hdg=90 speed=50"));
    UT_ASSERT(sim_command(&W, "route load 0,4000,300,50,flyby 3000,9000,300,50,flyby 3000,14000,0,30,land"));
    run(2.0);
    engage();
    run(10.0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT((ap(i) & AP_FMS) != 0u);
        UT_EQ(fms(i)->to, fms(0)->to);
        UT_EQ(fms(i)->phase, fms(0)->phase);
        UT_EQ(fms(i)->eq_count, 0);
        UT_ASSERT(!fault_seen(i, FLT_FMS_DISAGREE));
    }
    /* one upset while the FMS steers: B is equalised within FMS_EQ_MS plus a step */
    wrong = (uint8_t)(fms(0)->to + 1u);
    b->to = wrong;
    run(0.4);
    UT_EQ(fms(1)->to, fms(0)->to);
    UT_EQ(fms(1)->phase, fms(0)->phase);
    UT_EQ(fms(1)->eq_count, 1);
    UT_EQ(fms(0)->eq_count, 0);
    UT_EQ(fms(2)->eq_count, 0);
    for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT(!fault_seen(i, FLT_FMS_DISAGREE));
    UT_ASSERT(all_engaged());
    /* the pilot takes over: the FMS stops steering and keeps its mission state */
    UT_ASSERT(sim_command(&W, "in 0 0.4 0.5 0"));
    run(1.0);
    UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
    run(0.5);
    for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT((ap(i) & AP_FMS) == 0u);
    /* B's leg held upset and its equalisation held off for 1.5 s */
    for (k = 0; k < (int)(1.5 * WORLD_STEPS_PER_S); k++) {
        b->to = wrong;
        b->eq_timer = 0u;
        run(1.0 / WORLD_STEPS_PER_S);
    }
    UT_ASSERT(fault_on(0, FLT_FMS_DISAGREE, lane_b));
    UT_ASSERT(fault_on(2, FLT_FMS_DISAGREE, lane_b));
    UT_ASSERT(fault_on(1, FLT_FMS_DISAGREE, lanes_ac));
    UT_ASSERT(has_cas(0, CAS_FMS_DISAGREE));
    UT_ASSERT(all_engaged());
    UT_ASSERT(!W.heli.crashed);
    /* the upset ends: B is equalised and the fault and the caution clear */
    run(1.0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT(!fault_on(i, FLT_FMS_DISAGREE, 0xFFu));
        UT_EQ(fms(i)->to, fms(0)->to);
    }
    UT_EQ(fms(1)->eq_count, 2);
    run(1.0); /* the caution goes CAS_OFF_DELAY (1 s) after its condition */
    UT_ASSERT(!has_cas(0, CAS_FMS_DISAGREE));
    UT_ASSERT(all_engaged());
}

/* ---- Terrain-safe routes ----------------------------------------------------------------------- */

/* Ground made in memory for the terrain missions (no elevation data, no network): flat at the
   origin's elevation, with a ridge 400 m high and 1 km wide on top across the track 14 km east
   of the origin. 200 m spacing, 10 km either side of the track, 10 km west to 60 km east. */
#define TG_SP 200.0
#define TG_N0 (-10000.0)
#define TG_E0 (-10000.0)
#define TG_NX 351
#define TG_NY 101
#define TG_RIDGE_E 14000.0
#define TG_RIDGE_H 400.0
static float g_tg[TG_NX * TG_NY];

/** The world on the ground at the origin (field elevation 20 m) over the ridge ground, the
    routes uploaded with their minimum safe altitudes. */
static void terrain_world(void)
{
    int r, c;
    for (r = 0; r < TG_NY; r++) {
        for (c = 0; c < TG_NX; c++) {
            double d = fabs(TG_E0 + c * TG_SP - TG_RIDGE_E);
            g_tg[r * TG_NX + c] = (float)(d < 500.0 ? TG_RIDGE_H : (d < 2500.0 ? TG_RIDGE_H * (2500.0 - d) / 2000.0 : 0.0));
        }
    }
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "env elev 20"));
    UT_ASSERT(terrain_set(&W.terrain, TG_NX, TG_NY, TG_SP, TG_N0, TG_E0, g_tg));
    UT_ASSERT(sim_command(&W, "route terrain on"));
}

/** Height of the aircraft above the ground under it, m. */
static double above_ground(void)
{
    return -W.heli.pos[2] - terrain_height(&W.terrain, W.heli.pos[0], W.heli.pos[1]);
}

/**
 * A route across a ridge, below its minimum safe altitude: the simulator's mission data loader
 * computes the minimum of the leg from its terrain grid (the ridge of 420 m above mean sea level
 * within 8 km of the track, plus 300 m) and sends it with the route; every lane refuses the
 * route (TERRAIN, fault 260), the FMS cannot be engaged, and the status says which leg, at what
 * altitude, the minimum and the terrain. Raised to the minimum the route is accepted and flown
 * from the take-off to the landing: 300 m over the ridge, never below the minimum that applies.
 * The landing point carries the go-around terrain minimum (HLR-FCS-343).
 * @verifies HLR-FCS-255 HLR-FCS-256 HLR-FCS-257 HLR-FCS-343 LLR-FCS-FMS-258 LLR-FCS-FMS-260
 *           LLR-FCS-FMS-261 LLR-FCS-FMS-262 LLR-FCS-FMS-263 LLR-FCS-FMS-264 LLR-FCS-FMS-266
 */
static void s_terrain_route(void)
{
    static char js[SIM_MISSION_JSON_MAX];
    double t = 0.0, clr_ridge = 1e9, low = 1e9, max_xte = 0.0, td;
    bool air = false;
    int i;
    terrain_world();
    UT_ASSERT(sim_command(&W, "start ground_run hdg=90"));
    /* 300 m above the field (320 m): 400 m below the leg's minimum */
    UT_ASSERT(sim_command(&W, "route load 0,26000,300,50,flyby 0,29000,0,30,land"));
    UT_EQ(W.mis.up.wpt[0].msa_cm, 72000);
    /* the landing point's: the go-around terrain minimum, level ground there (20 m) + 50 m */
    UT_NEAR(RPL_GA_CLR_M, 50.0, 1e-9);
    UT_EQ(W.mis.up.wpt[1].msa_cm, 7000);
    run(3.0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_EQ(fms(i)->stat, ROUTE_E_TERRAIN);
        UT_EQ(fms(i)->bad, 0);
        UT_ASSERT(!fms(i)->loaded && !fms(i)->avail);
        UT_ASSERT(fault_seen(i, FLT_FMS_ROUTE_TERRAIN));
    }
    UT_ASSERT(sim_mission_json(&W, js, sizeof(js)) > 0u);
    UT_ASSERT(strstr(js, "\"route\":\"TERRAIN\"") != NULL);
    UT_ASSERT(strstr(js, "rejected: leg 1 at 320 m is below its minimum safe altitude 720 m (terrain 420 m + 300 m)") != NULL);
    UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
    run(1.0);
    (void)sim_command(&W, "route engage");
    run(1.0);
    for (i = 0; i < (int)HAL_LANES; i++) UT_EQ(ap(i) & AP_FMS, 0);

    /* at its minimum: accepted by every lane, and flown */
    UT_ASSERT(sim_command(&W, "route load 0,26000,700,50,flyby 0,29000,0,30,land"));
    UT_ASSERT(W.mis.up_plan.safe);
    run(3.0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_EQ(fms(i)->stat, ROUTE_OK);
        UT_ASSERT(fms(i)->msa_ok[0] && !fms(i)->msa_ok[1]);
        UT_NEAR(fms(i)->msa[0], 720.0, 1e-3);
    }
    engage();
    run(0.1);
    UT_ASSERT((ap(0) & AP_FMS) != 0u);
    while (t < 1500.0 && fms(0)->phase != (uint8_t)FMS_LANDED && !W.heli.crashed) {
        double e = W.heli.pos[1], alt = 20.0 - W.heli.pos[2];
        run(0.25);
        t += 0.25;
        if (!W.heli.wow) air = true;
        if (fabs(e - TG_RIDGE_E) < 2500.0 && above_ground() < clr_ridge) clr_ridge = above_ground();
        if (air && fms(0)->min_alt > 0.0f && alt - (double)fms(0)->min_alt < low) low = alt - (double)fms(0)->min_alt;
        if (fms(0)->phase == (uint8_t)FMS_CRUISE && fabs((double)fms(0)->tlm.xte) > max_xte) max_xte = fabs((double)fms(0)->tlm.xte);
    }
    td = hypot(W.heli.pos[0] - 0.0, W.heli.pos[1] - 29000.0);
    printf("    over the ridge: %.0f s, %.0f m above the ridge, never more than %.0f m under the minimum that applies, "
           "max xte %.1f m, touchdown %.2f m from the point\n", t, clr_ridge, (low < 0.0) ? -low : 0.0, max_xte, td);
    UT_ASSERT(!W.heli.crashed);
    UT_EQ(fms(0)->phase, FMS_LANDED);
    UT_ASSERT(air && W.heli.wow);
    UT_ASSERT(td < 3.0);
    UT_ASSERT(clr_ridge > 285.0 && clr_ridge < 330.0); /* 300 m over the 400 m ridge, at the leg's minimum */
    UT_ASSERT(low > -(double)FMS_MSA_TOL);
    UT_ASSERT(max_xte < 15.0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT(!fault_seen(i, FLT_FMS_BELOW_MSA));
        UT_ASSERT(!has_cas(i, CAS_BELOW_MSA));
    }
    UT_ASSERT(all_engaged());
}

/**
 * Below the active leg's minimum safe altitude in flight: with the mission under way toward the
 * ridge the crew takes over and descends; more than 30 m under the minimum for 3 s every lane
 * raises the BELOW MSA caution (fault 261; a caution is spoken once), the status says so, and
 * the caution clears when the FMS, engaged again, has climbed back.
 * @verifies HLR-FCS-257 LLR-FCS-FMS-264 LLR-FCS-FMS-265 LLR-FCS-FMS-266 LLR-FCS-FMS-046
 */
static void s_below_msa(void)
{
    static char js[SIM_MISSION_JSON_MAX];
    double t;
    int i;
    terrain_world();
    UT_ASSERT(sim_command(&W, "start air n=0 e=4000 height=700 hdg=90 speed=50")); /* the ridge is ahead */
    UT_ASSERT(sim_command(&W, "route load 0,45000,700,50,flyby 0,48000,0,30,land"));
    run(2.0);
    engage();
    run(10.0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT((ap(i) & AP_FMS) != 0u);
        UT_NEAR(fms(i)->tlm.msa, 720.0, 1e-3);
        UT_NEAR(fms(i)->min_alt, 720.0, 1e-3); /* joined in flight at the minimum, far from the approach */
        UT_ASSERT(!fault_seen(i, FLT_FMS_BELOW_MSA));
    }
    /* the crew lowers the lever: the FMS drops out, the aircraft descends */
    UT_ASSERT(sim_command(&W, "in 0 0 0.3 0"));
    for (t = 0.0; t < 90.0 && 20.0 - W.heli.pos[2] > 720.0 - 60.0; t += 0.5) run(0.5);
    UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
    UT_ASSERT(20.0 - W.heli.pos[2] <= 720.0 - 60.0);
    UT_EQ(ap(0) & AP_FMS, 0);
    UT_ASSERT(fms(0)->started);
    run(4.0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT(fault_on(i, FLT_FMS_BELOW_MSA, 0u));
        UT_ASSERT(has_cas(i, CAS_BELOW_MSA));
        UT_ASSERT((fms(i)->tlm.flags2 & FMS_F2_BELOW_MSA) != 0u);
    }
    UT_ASSERT(sim_mission_json(&W, js, sizeof(js)) > 0u);
    UT_ASSERT(strstr(js, "\"msa\":{\"leg\":720,\"min\":720,\"below\":true}") != NULL);
    printf("    below the minimum: %.0f m under 720 m after %.0f s of descent, caution in every lane\n",
           720.0 - (20.0 - W.heli.pos[2]), t);
    /* the FMS again: it climbs back to the leg's level, and the caution goes */
    UT_ASSERT(sim_command(&W, "btn fms"));
    run(0.5);
    UT_ASSERT((ap(0) & AP_FMS) != 0u);
    for (t = 0.0; t < 90.0 && fault_on(0, FLT_FMS_BELOW_MSA, 0xFFu); t += 0.5) run(0.5);
    run(2.0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT(!fault_on(i, FLT_FMS_BELOW_MSA, 0xFFu));
        UT_ASSERT(!has_cas(i, CAS_BELOW_MSA));
    }
    UT_ASSERT(20.0 - W.heli.pos[2] > 720.0 - (double)FMS_MSA_TOL);
    UT_ASSERT(!W.heli.crashed);
}

/**
 * A fast cruise does not take the climb away: with a 70 m/s leg at 1000 m above a field at sea
 * level the FMS takes off, climbs at the climb speed (50 m/s) at its full rate, and accelerates
 * to 70 m/s when the level is reached. The gradient over the first 10 km is well above the 3.3 %
 * the climb-out is planned and monitored with (at 70 m/s from the start the same aircraft climbs
 * at 1.5 %).
 * @verifies HLR-FCS-259 LLR-FCS-FMS-280 LLR-FCS-FMS-281
 */
static void s_climb_speed(void)
{
    double t, alt10 = -1.0, t_level = -1.0, gs_climb = 0.0, vs_sum = 0.0, alt_min = 1e9;
    int n_vs = 0;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "env elev 0"));
    UT_ASSERT(sim_command(&W, "start ground_run hdg=90"));
    UT_ASSERT(sim_command(&W, "route load 0,60000,1000,70,flyby 0,63000,0,30,land"));
    run(3.0);
    engage();
    for (t = 0.0; t < 600.0 && !W.heli.crashed; t += 0.5) {
        double e = W.heli.pos[1], alt = -W.heli.pos[2];
        run(0.5);
        if (alt10 < 0.0 && e >= 10000.0) alt10 = alt;
        if (alt > 300.0 && alt < 900.0) {
            if (gs() > gs_climb) gs_climb = gs();
            vs_sum += -W.heli.vel_ned[2];
            n_vs++;
        }
        if (t_level < 0.0 && alt > 985.0) t_level = t;
        if (t_level >= 0.0 && t > t_level + 15.0 && -W.heli.pos[2] < alt_min) alt_min = -W.heli.pos[2];
        if (t_level >= 0.0 && t > t_level + 120.0) break;
    }
    printf("    70 m/s leg to 1000 m: %.0f m gained in the first 10 km (%.1f %%), %.1f m/s at %.0f m/s in the climb, "
           "level after %.0f s, then %.1f m/s with the altitude never under %.0f m\n", alt10, alt10 / 100.0,
           (n_vs > 0) ? vs_sum / n_vs : 0.0, gs_climb, t_level, gs(), alt_min);
    UT_ASSERT(!W.heli.crashed);
    UT_ASSERT(alt10 > 600.0);                 /* more than 6 % over the first 10 km, the take-off included */
    UT_ASSERT(n_vs > 0 && vs_sum / n_vs > 3.5); /* the full climb rate */
    UT_ASSERT(gs_climb < 53.0);               /* at the climb speed */
    UT_ASSERT(t_level > 0.0 && t_level < 330.0);
    UT_ASSERT(gs() > 68.0 && gs() < 72.0);    /* and then the cruise's, 80 s later */
    UT_ASSERT(alt_min > 1000.0 - 15.0);       /* without giving up the level for it */
    UT_ASSERT(fabs(-W.heli.pos[2] - 1000.0) < 10.0);
    UT_EQ(fms(0)->phase, FMS_CRUISE);
    UT_EQ(fms(0)->flt.active, 0);
}

/**
 * Not enough fuel for the route and the final reserve: in cruise on a 70 km mission with 150 kg
 * on board the FMS predicts less at the destination than 30 minutes of the present burn, and
 * after 30 s every lane raises the DEST FUEL LOW caution (fault 262; a caution is spoken once);
 * the status carries the prediction. With the tanks filled the caution clears.
 * @verifies HLR-FCS-258 LLR-FCS-FMS-270 LLR-FCS-FMS-271 LLR-FCS-FMS-272
 */
static void s_dest_fuel(void)
{
    static char js[SIM_MISSION_JSON_MAX];
    double t, dest, burn;
    int i;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "env fuel 150"));
    UT_ASSERT(sim_command(&W, "start air n=0 e=0 height=300 hdg=90 speed=50"));
    UT_ASSERT(sim_command(&W, "route load 0,67000,300,50,flyby 0,70000,0,30,land"));
    run(2.0);
    engage();
    /* into the cruise, and the fuel filters settled */
    for (t = 0.0; t < 60.0 && fms(0)->phase != (uint8_t)FMS_CRUISE; t += 0.5) run(0.5);
    UT_EQ(fms(0)->phase, FMS_CRUISE);
    run(20.0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT((fms(i)->tlm.flags2 & FMS_F2_FUEL) != 0u);
        UT_ASSERT(!fault_seen(i, FLT_FMS_FUEL_DEST)); /* not before its 30 s */
    }
    /* the prediction against the simulator's own numbers: fuel on board less the burn over the
       time to go; the reserve is half an hour of the burn */
    burn = (double)W.lane[0].fcs.p0.eng.fuel.burn_kgh;
    dest = drivetrain_fuel(&W.dt) - 3.0 - burn * (double)fms(0)->tlm.eta / 3600.0;
    printf("    150 kg on board, %.0f kg/h, %.0f s to go: %.0f kg predicted at the destination, reserve %.0f kg\n",
           burn, (double)fms(0)->tlm.eta, (double)fms(0)->tlm.fuel_dest, (double)fms(0)->tlm.fuel_res);
    UT_ASSERT(burn > 120.0 && burn < 320.0);
    UT_NEAR(fms(0)->tlm.fuel_dest, dest, 3.0);
    UT_NEAR(fms(0)->tlm.fuel_res, burn * 0.5, 2.0);
    UT_ASSERT(fms(0)->tlm.fuel_dest < fms(0)->tlm.fuel_res);
    run(20.0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT(fault_on(i, FLT_FMS_FUEL_DEST, 0xFFu));
        UT_ASSERT(has_cas(i, CAS_DEST_FUEL));
        UT_ASSERT((fms(i)->tlm.flags2 & FMS_F2_FUEL_LOW) != 0u);
    }
    UT_ASSERT(sim_mission_json(&W, js, sizeof(js)) > 0u);
    UT_ASSERT(strstr(js, "\"fuel\":{\"dest\":") != NULL && strstr(js, "\"low\":true}") != NULL);
    /* the mission goes on: the crew decides */
    UT_ASSERT((ap(0) & AP_FMS) != 0u);
    /* fuel enough (the tanks filled, as a test does): the caution goes */
    UT_ASSERT(sim_command(&W, "env fuel 500"));
    for (t = 0.0; t < 60.0 && fault_on(0, FLT_FMS_FUEL_DEST, 0xFFu); t += 0.5) run(0.5);
    run(2.0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT(!fault_on(i, FLT_FMS_FUEL_DEST, 0xFFu));
        UT_ASSERT(!has_cas(i, CAS_DEST_FUEL));
    }
    UT_ASSERT(fms(0)->tlm.fuel_dest > fms(0)->tlm.fuel_res + FMS_FUEL_HYST);
    UT_ASSERT(!W.heli.crashed);
}

void suite_missions(void)
{
    static const ut_case_t cases[] = {
        { "route rejection: short final, CRC, lanes disagree", s_route_rejection },
        { "obstacle list uplink with the route, CRC refused in one lane", s_obstacle_uplink },
        { "FMS equalisation across lanes and the disagreement monitor", s_fms_equalisation },
        { "mission KPDX to KTTD in calm air", s_mission_calm },
        { "mission 406 km from the route's reference point", s_mission_far },
        { "terrain: a route below its minimum is refused; at its minimum it is flown over the ridge", s_terrain_route },
        { "terrain: below the minimum safe altitude in flight, caution and recovery", s_below_msa },
        { "mission: climb at the climb speed, then the 70 m/s cruise", s_climb_speed },
        { "fuel: predicted below the final reserve at the destination, caution and recovery", s_dest_fuel },
        { "mission in wind with fly-over and hover points", s_mission_wind },
        { "mission: unstable approach, go-around and second approach", s_mission_go_around },
        { "mission: engine failure in cruise", s_mission_oei },
        { "mission: through the start of the descent as flown interactively (KLAX-KSFO stop)", s_mission_descent_start },
        { "mission: pilot override and re-engagement", s_mission_pilot_override },
        { "mission: why the FMS did not engage, one-press ENGAGE with a controller", s_engage_reasons },
        { "height above ground at Seattle-Tacoma (132 m), above the radar range", s_agl_elevated_field },
        { "autopilot cruise: sideslip and heading over 10 minutes", s_ap_cruise_sideslip },
    };
    (void)ut_run("Missions", cases, UT_COUNT(cases));
}
