/**
 * @file test_scenarios.c
 * @brief Closed-loop scenario tests: the three AZOS flight-control lanes fly the helicopter
 *        model through the simulator backplane (sim/world.c), with faults injected the way the
 *        ground station injects them. Each case checks the outcome at aircraft level.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <dirent.h>

#include "bcu_host.h"
#include "commands.h"
#include "ecu_host.h"
#include "fcs_engine_params.h"
#include "fcs_envelope_params.h"
#include "fcs_guid_params.h"
#include "fcs_internal.h"
#include "scenario.h"
#include "mon_watch.h"
#include "ut.h"
#include "world.h"

#define D2R (3.14159265358979323846 / 180.0)
#define R2D (180.0 / 3.14159265358979323846)

/** Position of the case name on the command line of one case ("--case NAME"). */
#define EXCEED_ARG_NAME 2
/** One line of the exceedance survey: largest value over the active limit, longest time over it
    and longest time over the lanes' alert threshold, for torque, N1 and TOT, then the case. */
#define EXCEED_PRINT(f, x, name) \
    fprintf((f), "tq %.2f %.3f %.3f n1 %.2f %.3f %.3f tot %.1f %.3f %.3f | %s\n", (x)->over[ECUX_TQ], \
            (x)->longest_s[ECUX_TQ], (x)->alert_s[ECUX_TQ], (x)->over[ECUX_N1], (x)->longest_s[ECUX_N1], \
            (x)->alert_s[ECUX_N1], (x)->over[ECUX_TOT], (x)->longest_s[ECUX_TOT], (x)->alert_s[ECUX_TOT], (name))

static world_t W;

void suite_act_scenarios(void); /* test_act_scenarios.c */
void suite_bit_scenarios(void); /* test_bit_scenarios.c */
void suite_elec_scenarios(void); /* test_elec_scenarios.c */
void suite_backup_scenarios(void); /* test_backup_scenarios.c */
void suite_monitor_scenarios(void); /* test_backup_scenarios.c */
void suite_ecu_scenarios(void);     /* test_ecu_scenarios.c */
void suite_handling_scenarios(void); /* test_handling_scn.c */
static uint32_t g_rep_seen;

void suite_missions(void); /* test_missions.c */
void suite_long_flights(void); /* test_long_flights.c */
void suite_radalt_scenarios(void); /* test_radalt_scn.c */
void suite_obstacle_missions(void); /* test_obstacle_missions.c */
void suite_obstacle_flights(void);  /* test_obstacle_flights.c */
void suite_vision_flights(void);    /* test_vision_flights.c */
void suite_vision_missions(void);   /* test_vision_missions.c */

static void replies_mark(void);
void suite_noise_scenarios(void);

/** Start the simulator with the sensor-noise level of the AZOS_NOISE environment variable
 *  (off, nominal or high; the simulator default, nominal, when unset). */
static void init_world(void)
{
    const char *lvl = getenv("AZOS_NOISE");
    world_init(&W, "");
    if ((lvl != NULL) && (lvl[0] != '\0')) {
        (void)sensors_set_level(&W, lvl);
    }
}

/* ---- Helpers ---------------------------------------------------------------------------------- */

static void run(double s)
{
    uint64_t n = (uint64_t)(s * WORLD_STEPS_PER_S + 0.5);
    while (n-- > 0u) {
        world_step(&W);
        sim_tick(&W);
    }
}

static void boot(heli_reset_t mode)
{
    init_world();
    if (mode != HELI_RESET_GROUND) {
        world_reset(&W, mode);
    }
    replies_mark();
    run(2.0);
}

static const fcs_bus_msg_t *tlm(int lane)
{
    return &W.lane[lane].tlm;
}

static int engaged_count(void)
{
    int i, n = 0;
    for (i = 0; i < (int)HAL_LANES; i++) {
        n += W.lane[i].relay ? 1 : 0;
    }
    return n;
}

static bool has_cas(int lane, fcs_cas_t c)
{
    int i;
    const msg_tlm_health_t *h = &tlm(lane)->health;
    for (i = 0; i < h->n_cas && i < (int)FCS_CAS_MAX; i++) {
        if (h->cas[i] == (uint8_t)c) return true;
    }
    return false;
}

static double alt(void)
{
    return heli_height(&W.heli);
}

static double gs(void)
{
    return hypot(W.heli.vel_ned[0], W.heli.vel_ned[1]);
}

static double hdg_deg(void)
{
    return fmod(W.heli.psi * R2D + 720.0, 360.0);
}

static double hdg_diff(double a, double b)
{
    double d = fmod(a - b + 540.0, 360.0) - 180.0;
    return fabs(d);
}

/** Forget the maintenance replies received so far. */
static void replies_mark(void)
{
    g_rep_seen = W.rep_count;
}

/** True when a maintenance reply since the last replies_mark() contains the text. */
static bool reply_contains(const char *text)
{
    uint32_t i = g_rep_seen;
    if (W.rep_count - i > WORLD_REPLIES) i = W.rep_count - WORLD_REPLIES;
    for (; i != W.rep_count; i++) {
        if (strstr(W.rep[i % WORLD_REPLIES].text, text) != NULL) return true;
    }
    return false;
}

/** No lane has latched any of its cross-lane inputs failed (healthy aircraft). */
static bool no_input_failures(void)
{
    int i, g;
    for (i = 0; i < (int)HAL_LANES; i++) {
        for (g = 0; g < (int)IN_COUNT; g++) {
            if (W.lane[i].fcs.p0.in_failed[g] != 0u) return false;
        }
    }
    return true;
}

/** Fly, recording the largest attitude and the extreme heights. */
typedef struct {
    double max_att_deg, min_alt, max_alt;
    bool crashed;
} watch_t;

static void fly(double s, watch_t *wt)
{
    uint64_t n = (uint64_t)(s * WORLD_STEPS_PER_S + 0.5);
    while (n-- > 0u) {
        double a;
        world_step(&W);
        sim_tick(&W);
        a = fmax(fabs(W.heli.phi), fabs(W.heli.theta)) * R2D;
        if (a > wt->max_att_deg) wt->max_att_deg = a;
        if (alt() < wt->min_alt) wt->min_alt = alt();
        if (alt() > wt->max_alt) wt->max_alt = alt();
        if (W.heli.crashed) wt->crashed = true;
    }
}

static void watch_reset(watch_t *wt)
{
    wt->max_att_deg = 0.0;
    wt->min_alt = 1e9;
    wt->max_alt = -1e9;
    wt->crashed = false;
}

static void start_engines(void)
{
    W.ck.eng_sw[0] = W.ck.eng_sw[1] = HAL_ENG_SW_FLY;
    run(45.0);
}

/* ---- Power-up and start ----------------------------------------------------------------------- */

/* @verifies HLR-FCS-001 HLR-FCS-002 HLR-FCS-003 HLR-FCS-010 HLR-FCS-016 HLR-FCS-060 HLR-AZOS-003 HLR-AZOS-004 HLR-AZOS-017 */
static void s_power_up(void)
{
    int i;
    boot(HELI_RESET_GROUND);
    UT_EQ(engaged_count(), 3);
    for (i = 0; i < (int)HAL_LANES; i++) {
        azos_process_stats_t fast, half, major;
        UT_EQ(tlm(i)->health.pbit, BIT_PASS);
        UT_EQ(tlm(i)->fcs.lane_state, LS_OPERATE);
        UT_EQ(tlm(i)->fcs.phase, PH_GROUND_OFF);
        UT_EQ(tlm(i)->fcs.ccdl_ok, 7);
        /* three rate groups: 160 Hz (minor frame), 80 Hz, and 40 Hz (major frame). Budget
         * overruns are not checked: execution time on a desktop host is not deterministic. */
        UT_EQ(azos_process_stats(&W.lane[i].os, PROC_INPUT, &fast), AZOS_OK);
        UT_EQ(azos_process_stats(&W.lane[i].os, PROC_CBIT, &half), AZOS_OK);
        UT_EQ(azos_process_stats(&W.lane[i].os, PROC_OS_HEALTH, &major), AZOS_OK);
        UT_ASSERT(fast.releases > 100u);
        UT_ASSERT(abs((int)fast.releases - 2 * (int)half.releases) <= 2);
        UT_ASSERT(abs((int)fast.releases - (int)AZOS_MINORS_PER_MAJOR * (int)major.releases) <=
                  (int)AZOS_MINORS_PER_MAJOR);
        UT_ASSERT(abs((int)(W.us / AZOS_MINOR_US) - (int)fast.releases) <= 100); /* 160 Hz */
    }
}

/* @verifies HLR-FCS-031 HLR-FCS-050 HLR-FCS-051 HLR-FCS-052 HLR-FCS-053 HLR-FCS-072 */
static void s_engine_start(void)
{
    double tot_peak = 0.0, tq_peak = 0.0, nr_peak = 0.0;
    int k;
    int order = 0; /* phases seen in order: CRANK, LIGHTOFF, ACCEL, FLY (IDLE lasts one frame) */
    bool starting_cas = false;
    boot(HELI_RESET_GROUND);
    W.ck.eng_sw[0] = W.ck.eng_sw[1] = HAL_ENG_SW_FLY;
    for (k = 0; k < 450; k++) {
        static const uint8_t seq[4] = { ENG_CRANK, ENG_LIGHTOFF, ENG_ACCEL, ENG_FLY };
        run(0.1);
        tot_peak = fmax(tot_peak, fmax(W.heli.eng[0].tot, W.heli.eng[1].tot));
        tq_peak = fmax(tq_peak, fmax(W.heli.eng[0].torque, W.heli.eng[1].torque));
        nr_peak = fmax(nr_peak, heli_nr(&W.heli));
        if ((order < 4) && (tlm(0)->eng.state[0] == seq[order])) {
            order++;
        }
        starting_cas = starting_cas || has_cas(0, CAS_ENG1_START);
    }
    UT_EQ(order, 4);
    UT_ASSERT(starting_cas);
    UT_EQ(tlm(0)->eng.abort_reason[0], ABORT_NONE);
    UT_EQ(tlm(0)->eng.state[0], ENG_FLY);
    UT_EQ(tlm(0)->eng.state[1], ENG_FLY);
    UT_ASSERT(heli_nr(&W.heli) > 97.0 && heli_nr(&W.heli) < 103.0);
    UT_ASSERT(tot_peak < 850.0);
    /* rotor run-up on the governor reference ramp: no overtorque, no overspeed */
    UT_ASSERT(tq_peak < 100.0);
    UT_ASSERT(nr_peak < 104.0);
    UT_EQ(tlm(0)->fcs.phase, PH_GROUND_RUN);
    UT_ASSERT(!W.heli.crashed);
    UT_ASSERT(no_input_failures()); /* switches moved and lanes agreed */
}

/* @verifies HLR-FCS-053 HLR-FCS-054 */
static void s_rotor_governing(void)
{
    double lo = 1e9, hi = -1e9, tq = 0.0;
    int k;
    /* one engine straight from OFF to FLY drives the rotor up alone */
    boot(HELI_RESET_GROUND);
    W.ck.eng_sw[0] = HAL_ENG_SW_FLY;
    for (k = 0; k < 400; k++) {
        run(0.1);
        tq = fmax(tq, W.heli.eng[0].torque);
        hi = fmax(hi, heli_nr(&W.heli));
    }
    UT_EQ(tlm(0)->eng.state[0], ENG_FLY);
    UT_ASSERT(tq < 100.0);
    UT_ASSERT(hi < 104.0);
    /* steady hover: rotor speed held within +-0.5 % */
    boot(HELI_RESET_HOVER);
    run(10.0);
    hi = -1e9;
    for (k = 0; k < 2000; k++) {
        run(0.01);
        lo = fmin(lo, heli_nr(&W.heli));
        hi = fmax(hi, heli_nr(&W.heli));
    }
    printf("    hover NR %.2f..%.2f %%, single-engine run-up torque peak %.1f %%\n", lo, hi, tq);
    UT_ASSERT(lo > 99.5 && hi < 100.5);
}

/* @verifies HLR-FCS-030 HLR-FCS-031 HLR-FCS-033 HLR-FCS-036 HLR-FCS-041 HLR-FCS-044 HLR-FCS-046 */
static void s_takeoff_and_hover(void)
{
    watch_t wt;
    boot(HELI_RESET_GROUND);
    start_engines();
    watch_reset(&wt);
    W.ck.coll = 0.8;
    fly(3.0, &wt);
    W.ck.coll = 0.5;
    fly(25.0, &wt);
    UT_ASSERT(!wt.crashed);
    UT_ASSERT(alt() > 4.0);
    UT_ASSERT(fabs(W.heli.vel_ned[2]) < 0.3);
    UT_ASSERT(gs() < 1.0);
    UT_ASSERT(wt.max_att_deg < 12.0);
    UT_EQ(engaged_count(), 3);
    UT_EQ(tlm(0)->fcs.phase, PH_HOVER);
    UT_EQ(tlm(0)->fcs.law, LAW_NORMAL);
}

/** Weight on wheels of the aircraft and as lane A takes it: the time of the last change of each,
 *  and the delay of lane A's last change after the aircraft's change before it, s. */
static struct {
    double t, t_skids, lift, touch;
    bool skids, lane;
} g_wow;

/** run(), watching the weight on wheels. */
static void run_wow(double s)
{
    uint64_t n = (uint64_t)(s * WORLD_STEPS_PER_S + 0.5);
    while (n-- > 0u) {
        world_step(&W);
        sim_tick(&W);
        g_wow.t += 1.0 / WORLD_STEPS_PER_S;
        if (W.heli.wow != g_wow.skids) {
            g_wow.skids = W.heli.wow;
            g_wow.t_skids = g_wow.t;
        }
        if (W.lane[0].fcs.p0.v.wow != g_wow.lane) {
            g_wow.lane = W.lane[0].fcs.p0.v.wow;
            if (g_wow.lane) {
                g_wow.touch = g_wow.t - g_wow.t_skids;
            } else {
                g_wow.lift = g_wow.t - g_wow.t_skids;
            }
        }
    }
}

/* AUTO T/O from the ground with the rotor running and the lever in its detent: climb at 1.5 m/s
 * to AUTO_TO_HEIGHT (10 m, radar height) and hold it; AUTO LAND: descend at 1 m/s above 5 m and
 * 0.5 m/s below, to touchdown. Rates are those reached once the vertical-speed loop has settled.
 * The lanes take the lift-off and the touchdown within 0.1 s of the skids.
 * @verifies HLR-FCS-038 HLR-FCS-335 */
static void s_auto_takeoff_landing(void)
{
    const fcs_nav_t *nav = &W.lane[0].fcs.p0.nav;
    double up_max = 0.0, hi = 0.0, lo = 0.0;
    int n_hi = 0, n_lo = 0, k;
    boot(HELI_RESET_GROUND);
    start_engines();
    W.ck.coll = FCS_LEVER_DETENT_POS;
    run(1.0);
    memset(&g_wow, 0, sizeof(g_wow));
    g_wow.skids = W.heli.wow;
    g_wow.lane = W.lane[0].fcs.p0.v.wow;
    world_button(&W, HAL_BTN_AUTO_TO);
    for (k = 0; k < 300; k++) {
        run_wow(0.1);
        if (nav->agl > 4.0 && nav->agl < 9.5 && (W.lane[0].fcs.p0.ap & AP_AUTO_TO) != 0u) {
            up_max = fmax(up_max, -W.heli.vel_ned[2]);
        }
    }
    printf("    AUTO T/O: climb rate %.2f m/s, radar height %.1f m after 30 s\n", up_max, (double)nav->agl);
    UT_NEAR(up_max, GUI_AUTO_TO_RATE, 0.2);
    UT_NEAR(nav->agl, GUI_AUTO_TO_HEIGHT, 1.5);
    UT_ASSERT(fabs(W.heli.vel_ned[2]) < 0.3);
    UT_EQ(W.lane[0].fcs.p0.ap & AP_AUTO_TO, 0u);
    world_button(&W, HAL_BTN_AUTO_LAND);
    for (k = 0; k < 600 && !W.heli.wow; k++) {
        run_wow(0.1);
        if (nav->agl > 6.0 && nav->agl < 8.0) {
            hi += W.heli.vel_ned[2];
            n_hi++;
        } else if (nav->agl > 1.0 && nav->agl < 3.5) {
            lo += W.heli.vel_ned[2];
            n_lo++;
        }
    }
    hi /= (n_hi > 0) ? n_hi : 1;
    lo /= (n_lo > 0) ? n_lo : 1;
    printf("    AUTO LAND: descent %.2f m/s above 5 m, %.2f m/s below\n", hi, lo);
    UT_ASSERT(n_hi > 0 && n_lo > 0);
    UT_NEAR(hi, GUI_AUTOLAND_SINK, 0.2);
    UT_NEAR(lo, GUI_AUTOLAND_SINK_LOW, 0.15);
    run_wow(3.0);
    UT_ASSERT(W.heli.wow);
    UT_ASSERT(!W.heli.crashed);
    /* lift-off and touchdown as the lanes take them: after the skids by the debounce
       (VOT_WOW_DEBOUNCE, HLR-FCS-335) and the transport, well within 0.1 s */
    printf("    weight on wheels: lane A takes the lift-off %.1f ms and the touchdown %.1f ms after the skids\n",
           g_wow.lift * 1000.0, g_wow.touch * 1000.0);
    UT_ASSERT(g_wow.lane && (g_wow.lift > 0.0) && (g_wow.touch > 0.0));
    UT_ASSERT((g_wow.lift < 0.1) && (g_wow.touch < 0.1));
}

/* ---- Handling ------------------------------------------------------------------------------------ */

/* @verifies HLR-FCS-021 HLR-FCS-033 HLR-FCS-036 */
static void s_hover_hold_in_wind(void)
{
    double n0, e0, a0;
    watch_t wt;
    boot(HELI_RESET_HOVER);
    W.wind_from = 270.0;
    W.wind_speed = 8.0;
    W.turb = 0.3;
    run(15.0);
    n0 = W.heli.pos[0];
    e0 = W.heli.pos[1];
    a0 = alt();
    watch_reset(&wt);
    fly(30.0, &wt);
    UT_ASSERT(!wt.crashed);
    UT_ASSERT(hypot(W.heli.pos[0] - n0, W.heli.pos[1] - e0) < 5.0);
    UT_ASSERT(wt.max_alt - a0 < 2.0 && a0 - wt.min_alt < 2.0);
}

/* @verifies HLR-FCS-030 HLR-FCS-033 */
static void s_translational_rate(void)
{
    double vx;
    boot(HELI_RESET_HOVER);
    W.ck.lon = 0.5;
    run(12.0);
    vx = W.heli.vel_ned[0] * cos(W.heli.psi) + W.heli.vel_ned[1] * sin(W.heli.psi);
    UT_ASSERT(vx > 7.0 && vx < 10.0); /* (0.5 - 0.05) / 0.95 x 18 m/s = 8.5 m/s */
    W.ck.lon = 0.0;
    run(25.0);
    UT_ASSERT(gs() < 0.5);
    UT_ASSERT(!W.heli.crashed);
}

/* @verifies HLR-FCS-031 HLR-FCS-034 HLR-FCS-035 HLR-FCS-036 */
static void s_cruise_speed_and_heading(void)
{
    double h0, h1;
    watch_t wt;
    boot(HELI_RESET_CRUISE);
    watch_reset(&wt);
    fly(20.0, &wt);
    UT_EQ(tlm(0)->fcs.phase, PH_FORWARD_FLIGHT);
    UT_ASSERT(fabs(W.heli.tas - 40.0) < 3.0);
    UT_ASSERT(wt.max_alt - wt.min_alt < 10.0);
    h0 = hdg_deg();
    W.ck.lat = 0.5;
    run(6.0);
    W.ck.lat = 0.0;
    run(4.0);
    h1 = hdg_deg();
    UT_ASSERT(hdg_diff(h1, h0) > 20.0); /* turned right */
    run(10.0);
    UT_ASSERT(hdg_diff(hdg_deg(), h1) < 5.0); /* heading hold after the turn */
    UT_ASSERT(!W.heli.crashed);
}

/* @verifies HLR-FCS-037 HLR-FCS-048 */
static void s_auto_hover_from_cruise(void)
{
    double a0, n0, e0;
    watch_t wt;
    int t;
    boot(HELI_RESET_CRUISE);
    run(5.0);
    UT_EQ(tlm(0)->fcs.phase, PH_FORWARD_FLIGHT);
    a0 = alt();
    world_button(&W, HAL_BTN_HOVER);
    watch_reset(&wt);
    fly(5.0, &wt);
    UT_ASSERT((tlm(0)->fcs.ap & AP_HOVER) != 0u);
    UT_EQ(tlm(0)->fcs.hover_phase, HOVER_DECEL);
    UT_ASSERT(W.heli.tas < 36.0); /* already slowing */
    for (t = 0; t < 60 && tlm(0)->fcs.hover_phase != HOVER_HOLD; t++) {
        fly(1.0, &wt);
    }
    UT_EQ(tlm(0)->fcs.hover_phase, HOVER_HOLD);
    UT_ASSERT(t < 45); /* about 40 m/s / 1.5 m/s^2 = 27 s, plus the capture */
    fly(10.0, &wt);
    n0 = W.heli.pos[0];
    e0 = W.heli.pos[1];
    fly(10.0, &wt);
    UT_ASSERT(gs() < 0.5);
    UT_ASSERT(hypot(W.heli.pos[0] - n0, W.heli.pos[1] - e0) < 2.0);
    UT_EQ(tlm(0)->fcs.phase, PH_HOVER);
    UT_ASSERT(!wt.crashed);
    UT_ASSERT(wt.max_att_deg < 12.0); /* a steady ~8 deg nose up, no step at the hand-over */
    UT_ASSERT(fabs(wt.max_alt - a0) < 5.0 && fabs(a0 - wt.min_alt) < 5.0);
    printf("    hover after %d s, altitude %.1f..%.1f m (start %.1f), max attitude %.1f deg\n", t + 5,
           wt.min_alt, wt.max_alt, a0, wt.max_att_deg);
    UT_ASSERT(no_input_failures()); /* buttons pressed and lanes agreed */
}

/* ---- Redundancy management ---------------------------------------------------------------------- */

/* @verifies HLR-FCS-014 HLR-FCS-015 HLR-FCS-016 HLR-FCS-072 HLR-HAL-005 */
static void s_lane_hardover(void)
{
    watch_t wt;
    boot(HELI_RESET_HOVER);
    run(5.0);
    W.lane[1].lane_fault = LF_HARDOVER;
    watch_reset(&wt);
    fly(1.0, &wt);
    UT_ASSERT(!W.lane[1].relay);
    UT_ASSERT(W.lane[0].relay && W.lane[2].relay);
    fly(10.0, &wt);
    UT_ASSERT(!wt.crashed);
    UT_ASSERT(wt.max_att_deg < 15.0);
    UT_ASSERT(wt.max_alt - wt.min_alt < 5.0);
    UT_ASSERT(has_cas(0, CAS_LANE_B));
}

/* @verifies HLR-AZOS-014 HLR-FCS-014 HLR-FCS-015 HLR-FCS-072 */
static void s_lane_halt(void)
{
    watch_t wt;
    boot(HELI_RESET_HOVER);
    run(5.0);
    W.lane[2].lane_fault = LF_HALT;
    watch_reset(&wt);
    fly(1.0, &wt);
    UT_ASSERT(!W.lane[2].relay); /* watchdog opened the relay */
    UT_ASSERT(W.lane[0].relay && W.lane[1].relay);
    fly(10.0, &wt);
    UT_ASSERT(!wt.crashed);
    UT_ASSERT(wt.max_att_deg < 10.0);
    UT_ASSERT(has_cas(0, CAS_LANE_C));
}

/* @verifies HLR-FCS-003 HLR-FCS-015 HLR-FCS-017 HLR-FCS-018 */
static void s_lane_power_cycle_and_reset(void)
{
    watch_t wt;
    boot(HELI_RESET_HOVER);
    run(5.0);
    world_lane_power(&W, 0, false);
    watch_reset(&wt);
    fly(5.0, &wt);
    UT_EQ(engaged_count(), 2);
    world_lane_power(&W, 0, true);
    fly(5.0, &wt);
    /* the other lanes voted it out while it was off: it stays out until the pilot resets */
    UT_EQ(tlm(0)->fcs.lane_state, LS_FAILED);
    UT_ASSERT(!W.lane[0].relay);
    world_button(&W, HAL_BTN_FCC_RESET);
    fly(4.0, &wt);
    UT_EQ(engaged_count(), 3);
    UT_ASSERT(!wt.crashed);
    UT_ASSERT(wt.max_att_deg < 10.0);
}

/* @verifies HLR-FCS-010 HLR-FCS-011 HLR-FCS-012 HLR-FCS-072 */
static void s_single_sensor_bias(void)
{
    watch_t wt;
    boot(HELI_RESET_HOVER);
    run(3.0);
    W.lane[1].sf[SF_AHRS].mode = FM_BIAS;
    W.lane[1].sf[SF_AHRS].value = 10.0;
    watch_reset(&wt);
    fly(10.0, &wt);
    UT_ASSERT((tlm(0)->fcs.sens_failed[SG_AHRS] & 2u) != 0u); /* lane B's AHRS excluded */
    UT_EQ(engaged_count(), 3);
    UT_EQ(tlm(0)->fcs.law, LAW_NORMAL);
    UT_ASSERT(wt.max_att_deg < 8.0);
    UT_ASSERT(has_cas(0, CAS_SENSOR_DEGRADED));
}

/* @verifies HLR-FCS-012 HLR-FCS-020 HLR-FCS-032 HLR-FCS-042 HLR-FCS-072 */
static void s_attitude_loss_reversion(void)
{
    int i;
    watch_t wt;
    boot(HELI_RESET_HOVER);
    run(3.0);
    for (i = 0; i < (int)HAL_LANES; i++) W.lane[i].sf[SF_AHRS].mode = FM_INVALID;
    watch_reset(&wt);
    fly(5.0, &wt);
    UT_EQ(tlm(0)->fcs.law, LAW_DEGRADED);
    UT_ASSERT(has_cas(0, CAS_FCS_DEGRADED));
    UT_ASSERT(!wt.crashed);
    UT_ASSERT(wt.max_att_deg < 20.0);
}

/* @verifies HLR-FCS-010 HLR-FCS-015 HLR-FCS-072 HLR-HAL-006 */
static void s_ccdl_babble(void)
{
    watch_t wt;
    boot(HELI_RESET_HOVER);
    run(3.0);
    W.lane[1].lane_fault = LF_BABBLE;
    watch_reset(&wt);
    fly(8.0, &wt);
    UT_ASSERT((tlm(0)->fcs.ccdl_ok & 2u) == 0u);
    UT_ASSERT((tlm(2)->fcs.ccdl_ok & 2u) == 0u);
    UT_ASSERT(W.lane[0].relay && W.lane[2].relay);
    UT_ASSERT(has_cas(0, CAS_LANE_B));
    UT_ASSERT(!wt.crashed);
    UT_ASSERT(wt.max_att_deg < 10.0);
}

/* ---- Engines ---------------------------------------------------------------------------------- */

/* @verifies HLR-FCS-054 HLR-FCS-055 HLR-FCS-056 HLR-FCS-058 HLR-FCS-072 */
static void s_one_engine_inoperative(void)
{
    watch_t wt;
    boot(HELI_RESET_CRUISE);
    run(5.0);
    W.eng_flameout[0] = true;
    watch_reset(&wt);
    fly(3.0, &wt);
    /* the automatic relight is tried first; the flame-out is permanent so it fails */
    UT_EQ(tlm(0)->eng.state[0], ENG_RELIGHT);
    UT_EQ(tlm(0)->eng.state[1], ENG_OEI);
    UT_ASSERT(has_cas(0, CAS_ENG1_FAIL));
    UT_ASSERT(has_cas(0, CAS_ENG1_RELIGHT));
    fly(15.0, &wt);
    UT_EQ(tlm(0)->eng.state[0], ENG_FAILED);
    UT_EQ(tlm(0)->eng.state[1], ENG_OEI);
    UT_ASSERT(has_cas(0, CAS_ENG1_FAIL));
    UT_ASSERT(!has_cas(0, CAS_ENG1_RELIGHT));
    UT_ASSERT(heli_nr(&W.heli) > 95.0);
    UT_ASSERT(!wt.crashed);
    UT_ASSERT(300.0 - wt.min_alt < 30.0);
}

/* @verifies HLR-FCS-055 HLR-FCS-056 HLR-FCS-059 HLR-FCS-061 HLR-FCS-072 */
static void s_engine_relight(void)
{
    watch_t wt;
    bool relight_seen = false;
    bool cas_seen = false;
    int k;
    boot(HELI_RESET_HOVER);
    run(5.0);
    W.eng_blowout[0] = 200; /* the flame goes out for 0.2 s */
    watch_reset(&wt);
    for (k = 0; k < 40; k++) {
        fly(0.25, &wt);
        relight_seen = relight_seen || (tlm(0)->eng.state[0] == ENG_RELIGHT);
        cas_seen = cas_seen || has_cas(0, CAS_ENG1_RELIGHT);
    }
    UT_ASSERT(relight_seen);
    UT_ASSERT(cas_seen);
    UT_EQ(tlm(0)->eng.state[0], ENG_FLY);
    UT_EQ(tlm(0)->eng.state[1], ENG_FLY);
    UT_EQ(tlm(0)->eng.relights[0], 1);
    UT_ASSERT(!has_cas(0, CAS_ENG1_FAIL));
    UT_ASSERT(!wt.crashed);
    UT_ASSERT(wt.min_alt > 10.0);
    UT_ASSERT(heli_nr(&W.heli) > 95.0);
}

/* @verifies HLR-FCS-050 HLR-FCS-051 HLR-FCS-052 HLR-FCS-072 */
static void s_engine_hung_start(void)
{
    double tot_peak = 0.0;
    bool motor_seen = false;
    int k;
    boot(HELI_RESET_GROUND);
    W.eng_hungstart[0] = true;
    W.ck.eng_sw[0] = HAL_ENG_SW_IDLE;
    for (k = 0; k < 400; k++) {
        run(0.1);
        tot_peak = fmax(tot_peak, W.heli.eng[0].tot);
        motor_seen = motor_seen || (tlm(0)->eng.state[0] == ENG_MOTOR);
    }
    UT_ASSERT(motor_seen);
    UT_EQ(tlm(0)->eng.state[0], ENG_ABORT);
    UT_EQ(tlm(0)->eng.abort_reason[0], ABORT_HUNG);
    UT_ASSERT(has_cas(0, CAS_ENG1_START_ABORT));
    UT_ASSERT(tot_peak < 850.0);
    UT_ASSERT(W.heli.eng[0].n1 < 5.0);
    W.ck.eng_sw[0] = HAL_ENG_SW_OFF;
    run(0.5);
    UT_EQ(tlm(0)->eng.state[0], ENG_OFF);
}

/** run(), saying whether engine 1's fuel valve was shut or its flame out at any step. */
static bool run_eng1_cut(double s)
{
    bool cut = false;
    uint64_t n = (uint64_t)(s * WORLD_STEPS_PER_S + 0.5);
    while (n-- > 0u) {
        world_step(&W);
        sim_tick(&W);
        cut = cut || !W.hin.fuel_valve[0] || !W.heli.eng[0].lit;
    }
    return cut;
}

/* A break-before-make engine switch moved from FLY to IDLE, and a bounce at OFF, do not shut the
 * engine down; a move to OFF does, VOT_ENG_SW_DEBOUNCE later.
 * @verifies HLR-FCS-335 HLR-FCS-050 */
static void s_engine_switch_transit(void)
{
    const double step = 1.0 / WORLD_STEPS_PER_S;
    bool cut;
    double t = 0.0;
    boot(HELI_RESET_GROUND);
    start_engines();
    UT_EQ(tlm(0)->eng.state[0], ENG_FLY);
    /* FLY to IDLE with 5 ms of neither contact (read as OFF) on the way */
    W.ck.eng_sw[0] = HAL_ENG_SW_OFF;
    cut = run_eng1_cut(0.005);
    W.ck.eng_sw[0] = HAL_ENG_SW_IDLE;
    cut = run_eng1_cut(3.0) || cut;
    UT_ASSERT(!cut);
    UT_EQ(tlm(0)->eng.state[0], ENG_IDLE);
    /* a 20 ms bounce at OFF */
    W.ck.eng_sw[0] = HAL_ENG_SW_OFF;
    cut = run_eng1_cut(0.020);
    W.ck.eng_sw[0] = HAL_ENG_SW_IDLE;
    cut = run_eng1_cut(2.0) || cut;
    UT_ASSERT(!cut);
    UT_EQ(tlm(0)->eng.state[0], ENG_IDLE);
    /* moved to OFF: the fuel valve shuts about 0.1 s later */
    W.ck.eng_sw[0] = HAL_ENG_SW_OFF;
    while (W.hin.fuel_valve[0] && (t < 1.0)) {
        run(step);
        t += step;
    }
    printf("    engine 1 switch at OFF: fuel valve shut %.1f ms later\n", t * 1000.0);
    UT_ASSERT((t >= 0.09) && (t <= 0.15));
    run(1.0);
    UT_ASSERT(tlm(0)->eng.state[0] == ENG_SHUTDOWN || tlm(0)->eng.state[0] == ENG_OFF);
    UT_EQ(tlm(0)->eng.state[1], ENG_FLY);
}

/* @verifies HLR-FCS-031 HLR-FCS-039 HLR-FCS-055 HLR-FCS-072 */
static void s_autorotation_entry(void)
{
    watch_t wt;
    boot(HELI_RESET_CRUISE);
    run(5.0);
    W.eng_flameout[0] = W.eng_flameout[1] = true;
    watch_reset(&wt);
    fly(2.0, &wt);
    UT_EQ(tlm(0)->fcs.phase, PH_AUTOROTATION);
    UT_ASSERT(has_cas(0, CAS_DUAL_ENG_OUT));
    fly(10.0, &wt);
    UT_ASSERT(heli_nr(&W.heli) > 90.0 && heli_nr(&W.heli) < 110.0);
    UT_ASSERT(!wt.crashed);
}

/* ---- Crew alerting ------------------------------------------------------------------------------ */

/* @verifies HLR-FCS-072 HLR-FCS-074 HLR-HAL-004 HLR-HAL-008 */
static void s_master_warning_caution(void)
{
    /* in cruise, so that one engine keeps the rotor speed and no other warning joins in */
    boot(HELI_RESET_CRUISE);
    run(3.0);
    UT_ASSERT(!W.annunc.master_warning);
    UT_ASSERT(!W.annunc.master_caution);
    UT_EQ(W.annunc.aural, 0);
    /* a caution lights MASTER CAUTION until the crew presses it; the message stays listed */
    W.hyd_fail[0] = true;
    run(1.5);
    UT_ASSERT(has_cas(0, CAS_HYD1));
    UT_ASSERT(W.annunc.master_caution);
    UT_ASSERT(!W.annunc.master_warning);
    UT_ASSERT(tlm(0)->health.cas_unack != 0u);
    world_button(&W, HAL_BTN_MC_ACK);
    run(0.3);
    UT_ASSERT(!W.annunc.master_caution);
    UT_ASSERT(has_cas(0, CAS_HYD1));
    UT_EQ(tlm(0)->health.cas_unack, 0);
    /* a warning lights MASTER WARNING and sounds its aural alert; MASTER CAUTION does not
     * acknowledge it, MASTER WARNING does */
    W.eng_flameout[0] = true;
    run(3.0);
    UT_ASSERT(has_cas(0, CAS_ENG1_FAIL));
    UT_ASSERT(W.annunc.master_warning);
    UT_EQ(W.annunc.aural, CAS_ENG1_FAIL + 1);
    world_button(&W, HAL_BTN_MC_ACK);
    run(0.3);
    UT_ASSERT(W.annunc.master_warning);
    world_button(&W, HAL_BTN_MW_ACK);
    run(0.3);
    UT_ASSERT(!W.annunc.master_warning);
    UT_EQ(W.annunc.aural, 0);
    UT_ASSERT(has_cas(0, CAS_ENG1_FAIL));
    /* when the condition clears and comes back, the alert is new again */
    W.hyd_fail[0] = false;
    run(1.5);
    UT_ASSERT(!has_cas(0, CAS_HYD1));
    W.hyd_fail[0] = true;
    run(1.5);
    UT_ASSERT(W.annunc.master_caution);
}

/* ---- Maintenance and BIT ------------------------------------------------------------------------ */

/* @verifies HLR-FCS-080 HLR-FCS-081 HLR-FCS-082 HLR-FCS-083 */
static void s_maintenance_and_rigging(void)
{
    int i;
    boot(HELI_RESET_GROUND);
    W.ck.maint_sw = true;
    run(1.0);
    UT_EQ(tlm(0)->health.maint_active, 1);
    UT_EQ(tlm(0)->fcs.phase, PH_MAINTENANCE);
    for (i = 0; i < (int)HAL_LANES; i++) world_maint(&W, (uint8_t)i, "rig fwd 0.5");
    run(3.0);
    UT_NEAR(W.heli.act[HAL_ACT_FWD], 0.5, 0.05);
    UT_NEAR(W.heli.act[HAL_ACT_LEFT], 0.0, 0.05);
    /* engine start is inhibited in maintenance mode */
    W.ck.eng_sw[0] = HAL_ENG_SW_IDLE;
    run(5.0);
    UT_EQ(tlm(0)->eng.state[0], ENG_OFF);
    UT_ASSERT(W.heli.eng[0].n1 < 1.0);
    W.ck.eng_sw[0] = HAL_ENG_SW_OFF;
    for (i = 0; i < (int)HAL_LANES; i++) world_maint(&W, (uint8_t)i, "rig off");
    W.ck.maint_sw = false;
    run(1.0);
    UT_EQ(tlm(0)->health.maint_active, 0);
    UT_ASSERT(no_input_failures());
}

/* @verifies HLR-FCS-080 HLR-FCS-082 */
static void s_maintenance_interlocks(void)
{
    boot(HELI_RESET_HOVER);
    W.ck.maint_sw = true;
    world_maint(&W, 0, "rig fwd 0.5");
    run(1.0);
    UT_EQ(tlm(0)->health.maint_active, 0);
    UT_ASSERT(reply_contains("REJECTED"));
    UT_ASSERT(!W.heli.crashed);
}

/* @verifies HLR-FCS-001 HLR-FCS-081 */
static void s_health_partition_cannot_drive_servos_in_flight(void)
{
    int i;
    watch_t wt;
    boot(HELI_RESET_HOVER);
    run(3.0);
    /* corrupt the DAL B health partition of every lane: it now asks P0 to drive the forward
     * servo hard over and to open the engage relay, as if an IBIT were running */
    for (i = 0; i < (int)HAL_LANES; i++) {
        W.lane[i].fcs.p2.ibit_drive = true;
        W.lane[i].fcs.p2.ibit_cmd[HAL_ACT_FWD] = 1.0f;
        W.lane[i].fcs.p2.ibit_disengage = true;
    }
    watch_reset(&wt);
    fly(5.0, &wt);
    UT_ASSERT(W.heli.act[HAL_ACT_FWD] < 0.5);
    UT_ASSERT(!wt.crashed);
    UT_ASSERT(wt.max_att_deg < 10.0);
    UT_EQ(engaged_count(), 3);
}

/* @verifies HLR-FCS-065 */
static void s_ibit(void)
{
    int k;
    boot(HELI_RESET_GROUND);
    world_button(&W, HAL_BTN_IBIT);
    for (k = 0; k < 300 && tlm(0)->health.ibit != BIT_PASS && tlm(0)->health.ibit != BIT_FAIL; k++) run(0.1);
    UT_EQ(tlm(0)->health.ibit, BIT_PASS);
    UT_EQ(engaged_count(), 3); /* relays closed again after the engage test */

    boot(HELI_RESET_GROUND);
    W.act_fault[HAL_ACT_FWD] = HELI_ACTF_JAM;
    world_button(&W, HAL_BTN_IBIT);
    for (k = 0; k < 300 && tlm(0)->health.ibit != BIT_PASS && tlm(0)->health.ibit != BIT_FAIL; k++) run(0.1);
    UT_EQ(tlm(0)->health.ibit, BIT_FAIL);
}

/* @verifies HLR-FCS-061 HLR-FCS-062 HLR-HAL-007 */
static void s_fault_log_survives_power_cycle(void)
{
    uint16_t logged;
    boot(HELI_RESET_GROUND);
    W.lane[0].sf[SF_AHRS].mode = FM_INVALID;
    run(2.0);
    W.lane[0].sf[SF_AHRS].mode = FM_NONE;
    run(1.0);
    logged = tlm(0)->health.faults_logged;
    UT_ASSERT(logged > 0u);
    world_lane_power(&W, 0, false);
    run(1.0);
    world_lane_power(&W, 0, true);
    run(3.0);
    /* the old records are kept and the restart adds at least one (the lane was voted out while
     * off); host timing can add budget-overrun records, so the count is a lower bound */
    UT_ASSERT(tlm(0)->health.faults_logged >= logged + 1u);
    replies_mark();
    world_maint(&W, 0, "faultlog");
    run(0.5);
    UT_ASSERT(reply_contains("POWER CYCLE 2"));
    UT_ASSERT(reply_contains(" PC2 T+0."));
    UT_ASSERT(reply_contains("s 31 LANE VOTED OUT CAUTION DETAIL "));
    UT_ASSERT(reply_contains("PC1"));
    UT_ASSERT(reply_contains("SENSOR"));
    /* each record's second line: the site of the detection */
    UT_ASSERT(reply_contains("  SRC A/P2/"));
    UT_ASSERT(reply_contains(" FILE apps/fcs/src/"));
    UT_ASSERT(reply_contains(" FUNC 0x"));
}

/** True when lane l has tracked a fault event with the code and detail (0xFF: any detail). */
static bool tracked(int lane, fcs_fault_t code, unsigned detail)
{
    const fcs_p2_t *p2 = &W.lane[lane].fcs.p2;
    unsigned i;
    for (i = 0; i < p2->n_faults; i++) {
        const fcs_fault_entry_t *f = &p2->faults[i];
        if (f->code == (uint8_t)code && (detail == 0xFFu || f->detail == detail)) return true;
    }
    return false;
}

/** Records with the AZOS fault code and a detail of at least min_detail in lane l's RAM log. */
static unsigned os_records(int lane, azos_u16 code, int32_t min_detail)
{
    azos_t *os = &W.lane[lane].os;
    uint32_t n = azos_fault_count(os);
    uint32_t k;
    unsigned found = 0;
    if (n > AZOS_FAULT_LOG_DEPTH) n = AZOS_FAULT_LOG_DEPTH;
    for (k = 0; k < n; k++) {
        azos_fault_record_t r;
        if (azos_fault_read(os, k, &r) == AZOS_OK && r.code == code && r.detail >= min_detail) found++;
    }
    return found;
}

/** Step until lane l's IMU read has taken the timing injection (at most one major frame). The
    release of the input process that took it is then the lane's last one. */
static bool injection_taken(int l)
{
    int k;
    for (k = 0; k < (int)(AZOS_MAJOR_US / WORLD_STEP_US); k++) {
        if (W.lane[l].io.inject_cpu_us == 0u && W.lane[l].io.inject_wait_us == 0u) return true;
        world_step(&W);
        sim_tick(&W);
    }
    return false;
}

/** Injections of lane A's burn the scenario OS timing faults makes before it takes a lane B or C
    release that measured as much as a fault: host steal time hits about 1 release in 100 on
    WSL 2 (os-timing.md section 6), a burn charged to the wrong lane would hit every one. */
#define OS_TIMING_TRIES 4

/** Inject 3 ms of processor time into lane A's input process and step to the release that took
    it: only lane A's injection is set and lane A's release measured the burn. True when lanes B
    and C measured less than the burn at that step. */
static bool burn_lane_a_only(void)
{
    const uint32_t least = 3000u - AZOS_PORT_HOST_EXEC_ERR_US;
    UT_ASSERT(sim_command(&W, "fault os A overrun 3000"));
    UT_EQ(W.lane[0].io.inject_cpu_us, 3000u);
    UT_EQ(W.lane[1].io.inject_cpu_us, 0u);
    UT_EQ(W.lane[2].io.inject_cpu_us, 0u);
    UT_ASSERT(injection_taken(0));
    printf("    overrun 3000: input took A %u, B %u, C %u us\n",
           (unsigned)W.lane[0].os.proc[PROC_INPUT].last_us,
           (unsigned)W.lane[1].os.proc[PROC_INPUT].last_us,
           (unsigned)W.lane[2].os.proc[PROC_INPUT].last_us);
    /* measured to within the execution clock's error bound (steal time only adds) */
    UT_ASSERT(W.lane[0].os.proc[PROC_INPUT].last_us >= least);
    return (W.lane[1].os.proc[PROC_INPUT].last_us < least) &&
           (W.lane[2].os.proc[PROC_INPUT].last_us < least);
}

/**
 * Timing faults injected the way the ground station injects them. Processor time spent past a
 * budget is an overrun of that process on that lane only; real time spent without the processor
 * (a stall) is not, but it misses the frame deadline when the backplane runs in real time; the
 * processor known-answer check still ends in a module reset.
 *
 * The release that takes the injection is checked, not the overrun counts: on a loaded test host
 * other releases can overrun too (in a virtual machine such as WSL 2 the thread's processor time
 * includes the time the host takes the virtual processor away). That lanes B and C were not
 * injected is checked twice: the command sets lane A's injection only (exact), and lanes B and C
 * measured less than the burn at the release that took it, the burn injected again (up to
 * OS_TIMING_TRIES times) while host steal time makes one of them read more (os-timing.md
 * sections 6 and 7). A stall is checked not to be charged as execution time: charged, it would
 * read 60 000 us, while steal time adds at most about 15 ms, so the bound is half the stall.
 */
/* @verifies LLR-HAL-SITL-701 LLR-FCS-HLT-007 HLR-AZOS-070 HLR-AZOS-071 HLR-AZOS-072 HLR-AZOS-073 HLR-FCS-202 HLR-FCS-061 */
static void s_os_timing_faults(void)
{
    uint32_t in[HAL_LANES];
    uint32_t boots;
    int l;
    int tries = 1;
    boot(HELI_RESET_HOVER);
    run(3.0);
    for (l = 0; l < (int)HAL_LANES; l++) in[l] = W.lane[l].os.proc[PROC_INPUT].overruns;
    printf("    input overruns before the injections (host): A %u, B %u, C %u\n", (unsigned)in[0],
           (unsigned)in[1], (unsigned)in[2]);
    /* malformed injections are refused */
    UT_ASSERT(!sim_command(&W, "fault os A overrun"));
    UT_ASSERT(!sim_command(&W, "fault os A overrun 0"));
    UT_ASSERT(!sim_command(&W, "fault os A stall 1000001"));
    UT_ASSERT(!sim_command(&W, "fault os D stall 1000"));
    /* 3 ms of processor time in lane A's input process (budget 300 us), lane A only */
    while (!burn_lane_a_only()) {
        UT_ASSERT(tries < OS_TIMING_TRIES);
        if (tries >= OS_TIMING_TRIES) break;
        tries++;
        run(0.2);
    }
    if (tries > 1) printf("    lanes B and C below the burn at try %d (host steal time)\n", tries);
    UT_ASSERT(W.lane[0].os.proc[PROC_INPUT].overruns >= in[0] + (uint32_t)tries);
    run(0.5);
    UT_ASSERT(tracked(0, FLT_OS_BUDGET, PROC_INPUT));
    UT_ASSERT(os_records(0, AZOS_FLT_BUDGET, 0) >= 1u);
    /* 60 ms of real time without the processor, backplane not in real time: no deadline, and
       the stall is not execution time (charged, it would be 60 000 us) */
    UT_ASSERT(sim_command(&W, "fault os A stall 60000"));
    UT_ASSERT(injection_taken(0));
    printf("    stall 60000: input took %u us\n", (unsigned)W.lane[0].os.proc[PROC_INPUT].last_us);
    UT_ASSERT(W.lane[0].os.proc[PROC_INPUT].last_us < 60000u / 2u);
    run(0.5);
    UT_EQ(W.lane[0].os.deadline_misses, 0);
    /* the same with the backplane in real time: lane A misses its frame deadline (50 ms) with
       the stall. Real time is real here: on a loaded test host the scheduler can hold any lane
       for 50 ms, so the other lanes are only reported, and the window is kept short. */
    W.realtime = true;
    UT_ASSERT(sim_command(&W, "fault os A stall 60000"));
    UT_ASSERT(injection_taken(0));
    W.realtime = false;
    printf("    deadline misses: A %u, B %u, C %u\n", (unsigned)W.lane[0].os.deadline_misses,
           (unsigned)W.lane[1].os.deadline_misses, (unsigned)W.lane[2].os.deadline_misses);
    UT_ASSERT(W.lane[0].os.deadline_misses >= 1u);
    UT_ASSERT(os_records(0, AZOS_FLT_DEADLINE, 60000) >= 1u);
    UT_ASSERT(W.lane[0].os.proc[PROC_INPUT].last_us < 60000u / 2u);
    run(0.5);
    UT_ASSERT(tracked(0, FLT_OS_DEADLINE, AZOS_ERR_FRAME_OVERRUN));
    UT_EQ(engaged_count(), 3);                 /* logged: the lanes keep flying */
    replies_mark();
    world_maint(&W, 0, "faultlog");
    run(0.5);
    UT_ASSERT(reply_contains("OS DEADLINE"));
    UT_ASSERT(reply_contains("OS BUDGET"));
    /* the processor check forced to fail still ends in a module reset of lane A */
    boots = W.lane[0].boots;
    UT_ASSERT(sim_command(&W, "fault os A cpu"));
    run(3.0);
    UT_ASSERT(W.lane[0].boots > boots);
    UT_EQ(W.lane[1].boots, 1u);
}


/* ---- Start anywhere, scenarios, weather -------------------------------------------------------- */

/** Run until the aircraft is released to the lanes (at most 10 s); false when it is not. */
static bool released(void)
{
    int k;
    for (k = 0; k < 100 && W.hold; k++) run(0.1);
    return !W.hold;
}

/** Number of *.scn files in a directory. */
static int scn_files(const char *dir)
{
    DIR *d = opendir(dir);
    struct dirent *de;
    int n = 0;
    if (d == NULL) return 0;
    while ((de = readdir(d)) != NULL) {
        size_t L = strlen(de->d_name);
        if (L > 4u && strcmp(de->d_name + L - 4u, ".scn") == 0) n++;
    }
    closedir(d);
    return n;
}

/** The aircraft starts trimmed at any height, heading, speed and vertical speed, is released to
    the lanes and flies on steadily. */
static void s_start_anywhere(void)
{
    static const struct { double h, spd, hdg, vs; } k_cases[] = {
        { 30.0, 0.0, 0.0, 0.0 },  { 60.0, 5.0, 135.0, 0.0 }, { 300.0, 40.0, 0.0, 0.0 },
        { 300.0, 60.0, 225.0, 0.0 }, { 500.0, 30.0, 90.0, -3.0 }, { 200.0, 25.0, 300.0, 2.5 },
    };
    unsigned i;
    init_world();
    for (i = 0; i < UT_COUNT(k_cases); i++) {
        char cmd[128];
        watch_t wt;
        heli_start_t st;
        double v;
        memset(&st, 0, sizeof(st));
        st.height = k_cases[i].h;
        st.speed = k_cases[i].spd;
        st.hdg_deg = k_cases[i].hdg;
        st.vs = k_cases[i].vs;
        st.n = 1000.0;
        st.e = -2000.0;
        UT_ASSERT(world_start(&W, &st));
        UT_NEAR(hdg_deg(), k_cases[i].hdg, 0.01);
        UT_NEAR(gs(), k_cases[i].spd, 0.01);
        UT_NEAR(-W.heli.vel_ned[2], k_cases[i].vs, 0.01);
        UT_NEAR(W.heli.pos[0], 1000.0, 1e-9);
        UT_ASSERT(released());
        watch_reset(&wt);
        fly(8.0, &wt);
        v = gs();
        snprintf(cmd, sizeof(cmd), "case %u: %.0f m %.0f m/s hdg %.0f vs %.1f -> gs %.1f hdg %.0f att %.1f", i,
                 k_cases[i].h, k_cases[i].spd, k_cases[i].hdg, k_cases[i].vs, v, hdg_deg(), wt.max_att_deg);
        if (wt.crashed || wt.max_att_deg > 25.0 || hdg_diff(hdg_deg(), k_cases[i].hdg) > 10.0 ||
            fabs(v - k_cases[i].spd) > 8.0) {
            printf("    %s\n", cmd);
        }
        UT_ASSERT(!wt.crashed);
        UT_ASSERT(wt.max_att_deg < 25.0);
        UT_ASSERT(hdg_diff(hdg_deg(), k_cases[i].hdg) < 10.0);
        UT_ASSERT(fabs(v - k_cases[i].spd) < 8.0);
        UT_ASSERT(fabs(alt() - k_cases[i].h) < 40.0);
    }
    /* the start command, and a ground run with the rotor turning */
    UT_ASSERT(sim_command(&W, "start ground_run hdg=45"));
    UT_ASSERT(released());
    run(3.0);
    UT_ASSERT(W.heli.wow);
    UT_ASSERT(heli_nr(&W.heli) > 95.0);
    UT_EQ(tlm(0)->eng.state[0], ENG_FLY);
    UT_EQ(tlm(0)->eng.state[1], ENG_FLY);
    UT_ASSERT(!sim_command(&W, "start air height=1"));
    UT_ASSERT(!sim_command(&W, "start orbit"));
}

/** Every scenario file parses, starts, releases and runs its first events without a crash. */
/** True when a scenario injects an engine failure (or a random one, which may be). */
static bool engine_fault_scenario(const scenario_t *sc)
{
    int k;
    for (k = 0; k < sc->n_ev; k++) {
        if (strstr(sc->ev[k].cmd, "fault eng") != NULL || strstr(sc->ev[k].cmd, "fault random") != NULL) {
            return true;
        }
    }
    return false;
}

/** Whether a scenario injects a drive-train, engine oil or fuel failure (or a random one). */
static bool drivetrain_fault_scenario(const scenario_t *sc)
{
    static const char *const k_cmds[] = { "fault fuel", "fault oil", "fault chip", "fault freewheel", "fault vib",
                                          "fault random" };
    int k;
    unsigned c;
    for (k = 0; k < sc->n_ev; k++) {
        for (c = 0; c < UT_COUNT(k_cmds); c++) {
            if (strstr(sc->ev[k].cmd, k_cmds[c]) != NULL) return true;
        }
    }
    return false;
}

const char *drivetrain_alert(const world_t *w); /* test_drivetrain_scn.c */

/**
 * Every scenario starts, flies 12 s without a crash, and, unless it injects an engine failure,
 * without any engine relighting or failing; unless it injects a drive-train, engine oil or fuel
 * failure, without any such alert.
 * @verifies HLR-FCS-049 HLR-FCS-164
 */
static void s_scenario_library(void)
{
    int i, n = scn_load_dir("scenarios");
    UT_ASSERT(n >= 20);
    UT_EQ(n, scn_files("scenarios"));
    init_world();
    for (i = 0; i < n; i++) {
        const scenario_t *sc = scn_get(i);
        watch_t wt;
        UT_ASSERT(sim_scenario_run(&W, sc));
        UT_ASSERT(W.scn_active);
        UT_ASSERT(released());
        watch_reset(&wt);
        {
            int rl0 = tlm(0)->eng.relights[0] + tlm(0)->eng.relights[1];
            bool bad = false;
            const char *dt_alert = NULL;
            uint64_t k, steps = (uint64_t)(12.0 * WORLD_STEPS_PER_S + 0.5);
            for (k = 0; k < steps; k += 160u) {
                fly(160.0 / WORLD_STEPS_PER_S, &wt);
                bad = bad || (tlm(0)->eng.state[0] == ENG_RELIGHT) || (tlm(0)->eng.state[1] == ENG_RELIGHT) ||
                      (tlm(0)->eng.state[0] == ENG_FAILED) || (tlm(0)->eng.state[1] == ENG_FAILED);
                if (dt_alert == NULL) dt_alert = drivetrain_alert(&W);
            }
            if (dt_alert != NULL && !drivetrain_fault_scenario(sc)) printf("    scenario %s: %s\n", sc->id, dt_alert);
            UT_ASSERT(dt_alert == NULL || drivetrain_fault_scenario(sc));
            bad = bad || (tlm(0)->eng.relights[0] + tlm(0)->eng.relights[1] != rl0);
            if (bad && !engine_fault_scenario(sc)) printf("    scenario %s: an engine relit or failed\n", sc->id);
            UT_ASSERT(!bad || engine_fault_scenario(sc));
        }
        UT_ASSERT(W.scn_t0 >= 0.0);
        if (wt.crashed) printf("    scenario %s crashed: %s\n", sc->id, W.heli.crash_reason);
        UT_ASSERT(!wt.crashed);
        if ((strcmp(sc->id, "monitor_runaway_cruise") == 0) || (strcmp(sc->id, "backup_runaway_cruise") == 0)) {
            /* the two common runaways (50 %/s and 5 %/s): the three monitors trip, the backup has
               the actuators */
            int l;
            for (l = 0; l < (int)HAL_LANES; l++) UT_ASSERT(W.mon[l].mon.tripped);
            UT_ASSERT(bcu_host_engaged(&W));
            mon_watch_expect();
        } else {
            int l;
            for (l = 0; l < (int)HAL_LANES; l++) {
                if (W.mon[l].mon.tripped) printf("    scenario %s: lane monitor %c tripped\n", sc->id, 'A' + l);
                UT_ASSERT(!W.mon[l].mon.tripped);
            }
        }
    }
    /* order: category, then order within it */
    UT_ASSERT(strcmp(scn_get(0)->category, "Normal") == 0);
    UT_ASSERT(scn_find("cold_start") != NULL && scn_find("no_such") == NULL);
    UT_ASSERT(sim_command(&W, "scn run eng1_fail_cruise"));
    UT_ASSERT(!sim_command(&W, "scn run no_such"));
    {
        scenario_t sc;
        char err[128];
        UT_ASSERT(!scn_parse("name x\n", "x", &sc, err, sizeof(err)));             /* no start */
        UT_ASSERT(!scn_parse("start air speed=99\n", "x", &sc, err, sizeof(err))); /* too fast */
        UT_ASSERT(!scn_parse("start air\nat -1 btn hover\n", "x", &sc, err, sizeof(err)));
        UT_ASSERT(!scn_parse("start air\nscn run x\n", "x", &sc, err, sizeof(err)));
        UT_ASSERT(scn_parse("name A\ndesc one\ndesc two\nstart air height=50 # comment\nenv wind 90 5 0\n"
                            "btn hover\nat 3..9 fault random\n", "a", &sc, err, sizeof(err)));
        UT_ASSERT(strcmp(sc.desc, "one two") == 0);
        UT_EQ(sc.n_env, 1);
        UT_EQ(sc.n_ev, 2);
        UT_NEAR(sc.start.height, 50.0, 1e-9);
        UT_NEAR(sc.ev[1].t2, 9.0, 1e-9);
        /* geo lines are set-up lines too, kept in order with the env lines */
        UT_ASSERT(scn_parse("start ground\ngeo origin 45.5 -122.5 9 KPDX\nenv elev 9\nbtn hover\n", "g", &sc, err,
                            sizeof(err)));
        UT_EQ(sc.n_env, 2);
        UT_EQ(sc.n_ev, 1);
        UT_ASSERT(strncmp(sc.env[0], "geo origin", strlen("geo origin")) == 0);
    }
    /* the KPDX mission sets its origin before the start: the map, the 3D world and the IG open there */
    UT_ASSERT(sim_command(&W, "geo origin 10 10 0 ELSEWHERE"));
    UT_ASSERT(sim_command(&W, "scn run mission_kpdx_kttd"));
    UT_NEAR(W.geo_lat, 45.588699, 1e-9);
    UT_NEAR(W.geo_lon, -122.598, 1e-9);
    UT_NEAR(W.geo_elev, 9.4, 1e-9);
    UT_ASSERT(strcmp(W.geo_name, "KPDX") == 0);
    UT_NEAR(W.env.elev, 9.4, 1e-9);
    UT_ASSERT(W.scn_active);
    UT_ASSERT(released());
}

/**
 * Strong headwind start: 40 m/s through the air but 12 m/s over the ground, so the hover law
 * decelerates and the air drives the rotor. Both engines stay at or above flight idle in FLY,
 * with the rotor above them, instead of falling below the failure threshold.
 * @verifies HLR-FCS-049
 */
static void s_flight_idle_floor(void)
{
    double n1_min = 200.0, nr_max = 0.0;
    bool bad = false;
    int k;
    init_world();
    UT_ASSERT(sim_command(&W, "env wind 230 28 0"));
    UT_ASSERT(sim_command(&W, "start air height=400 speed=40 hdg=230"));
    UT_ASSERT(released());
    for (k = 0; k < 120; k++) {
        int e;
        run(0.1);
        for (e = 0; e < 2; e++) {
            n1_min = fmin(n1_min, W.heli.eng[e].n1);
            bad = bad || (tlm(0)->eng.state[e] != ENG_FLY);
        }
        nr_max = fmax(nr_max, heli_nr(&W.heli));
    }
    printf("    40 m/s into a 28 m/s headwind: N1 min %.1f %%, NR max %.1f %%, engines %s\n", n1_min, nr_max,
           bad ? "LEFT FLY" : "in FLY");
    UT_ASSERT(!bad);
    UT_ASSERT(n1_min > 60.0);
    UT_ASSERT(nr_max < 106.0);
    UT_ASSERT(tlm(0)->eng.relights[0] == 0 && tlm(0)->eng.relights[1] == 0);
    UT_ASSERT(!W.heli.crashed);
}

/** Timed commands run at their time; a random failure injects exactly one failure. */
static void s_timed_and_random_failures(void)
{
    int faults = 0, i;
    boot(HELI_RESET_CRUISE);
    run(4.0);
    UT_ASSERT(sim_command(&W, "at 2 fault eng 1 flameout"));
    UT_ASSERT(sim_command(&W, "at 1..3 fault random"));
    UT_ASSERT(!sim_command(&W, "at 5..2 btn hover"));
    UT_ASSERT(!sim_command(&W, "at x btn hover"));
    UT_EQ(W.n_sched, 2);
    run(1.95);
    UT_ASSERT(!W.eng_flameout[0] || W.n_sched == 1u); /* the random one may have been engine 1 */
    run(1.2);
    UT_EQ(W.n_sched, 0);
    UT_ASSERT(W.eng_flameout[0]);
    for (i = 0; i < (int)HAL_LANES; i++) {
        int g;
        for (g = 0; g < SF_COUNT; g++) faults += (W.lane[i].sf[g].mode != FM_NONE) ? 1 : 0;
        faults += (W.lane[i].lane_fault != LF_NONE) ? 1 : 0;
    }
    faults += W.eng_flameout[1] ? 1 : 0;
    faults += W.eng_blowout[0] > 0 ? 1 : 0;
    faults += (W.hyd_fail[0] ? 1 : 0) + (W.hyd_fail[1] ? 1 : 0) + (W.tr_drive_fail ? 1 : 0);
    for (i = 0; i < HELI_ACTS; i++) faults += (W.act_fault[i] != HELI_ACTF_NONE) ? 1 : 0;
    {
        char dt[DT_INJ_MAX][DT_INJ_TEXT];
        faults += drivetrain_injected(&W.dt, dt, DT_INJ_MAX);
    }
    /* engine 1 flame-out picked at random again, or exactly one other failure */
    UT_ASSERT(faults <= 1);
    UT_ASSERT(sim_command(&W, "at 30 btn hover"));
    UT_ASSERT(sim_command(&W, "at clear"));
    UT_EQ(W.n_sched, 0);
    UT_ASSERT(sim_command(&W, "fault clear"));
    UT_ASSERT(!W.eng_flameout[0]);
    {
        char dt[DT_INJ_MAX][DT_INJ_TEXT];
        UT_EQ(drivetrain_injected(&W.dt, dt, DT_INJ_MAX), 0);
    }
}

/** Hot and high: less dense air, so more power for the same hover, and less power available. */
static void s_hot_and_high(void)
{
    double p_sl, tot_sl, p_hh, tot_hh, da, h0, h4, h9, h10;
    init_world();
    UT_ASSERT(sim_command(&W, "start air height=30"));
    UT_ASSERT(released());
    run(10.0);
    UT_NEAR(W.env.sigma, 0.997, 0.002);
    p_sl = W.heli.power_req;
    tot_sl = W.heli.eng[0].tot;
    UT_ASSERT(sim_command(&W, "env preset hot_high"));
    UT_ASSERT(sim_command(&W, "start air height=30"));
    UT_ASSERT(released());
    run(10.0);
    da = sim_density_altitude(W.env.sigma);
    p_hh = W.heli.power_req;
    tot_hh = W.heli.eng[0].tot;
    printf("    hover power %.0f kW at sea level, %.0f kW at density altitude %.0f m; TOT %.0f -> %.0f deg C\n",
           p_sl / 1000.0, p_hh / 1000.0, da, tot_sl, tot_hh);
    UT_ASSERT(da > 2800.0 && da < 3100.0);
    UT_ASSERT(p_hh > 1.04 * p_sl);
    UT_ASSERT(tot_hh > tot_sl + 50.0 && tot_hh < FCS_ENG_AEO_TOT_MAX);
    UT_ASSERT(fabs(alt() - 30.0) < 3.0);
    UT_ASSERT(!W.heli.crashed);
    UT_ASSERT(heli_nr(&W.heli) > 98.5 && heli_nr(&W.heli) < 101.5); /* still governed close to the N1 limit */
    /* altitudes are now above sea level */
    UT_NEAR(tlm(0)->fcs.nav.alt, 2030.0, 5.0);
    /* 2500 m on a 40 deg C day: the N1 limit (take-off rating, type certificate) leaves too little
       power to hover out of ground effect; the engines reach it below the TOT limit */
    UT_ASSERT(sim_command(&W, "env elev 2500"));
    UT_ASSERT(sim_command(&W, "env temp 40"));
    UT_ASSERT(sim_command(&W, "start air height=60"));
    UT_ASSERT(released());
    run(2.0);
    h0 = alt();
    run(4.0);
    h4 = h0 - alt();
    run(5.0);
    h9 = h0 - alt();
    run(1.0);
    h10 = h0 - alt();
    printf("    40 deg C at 2500 m: %.1f m lost in 4 s, %.1f m in 10 s, %.2f m/s down at the end; N1 %.1f %%, TOT %.0f deg C, "
           "torque %.0f %%, NR %.1f %%\n", h4, h10, h10 - h9, W.heli.eng[0].n1, W.heli.eng[0].tot,
           W.heli.eng[0].torque, heli_nr(&W.heli));
    /* the engines sit on their N1 limit (within 0.5 %), not over it, and below the TOT and torque
       limits */
    UT_ASSERT(fabs(W.heli.eng[0].n1 - FCS_ENG_AEO_N1_MAX) < 0.5 && fabs(W.heli.eng[1].n1 - FCS_ENG_AEO_N1_MAX) < 0.5);
    UT_ASSERT(W.heli.eng[0].tot < FCS_ENG_AEO_TOT_MAX && W.heli.eng[0].torque < FCS_ENG_AEO_TQ_MAX);
    /* and the aircraft cannot hold the hover: it is still going down after 10 s, and the height
       lost keeps growing. How fast depends on the engine control: 5.5 m in 4 s with the lanes'
       own, which stopped 0.3 % of N1 short of the limit (99.7 %); 0.8 m in 4 s with the engine
       control units, which hold the limit (100.0 %) */
    UT_ASSERT(h10 > 2.0 && h10 > h4 && (h10 - h9) > 0.05);
    UT_ASSERT(sim_command(&W, "env reset"));
    UT_NEAR(W.env.oat, 15.0, 1e-9);
}

/** A microburst: downdraft in the core, outflow around it; the FCS holds the hover with power. */
static void s_microburst(void)
{
    watch_t wt;
    double peak_down = 0.0;
    int k;
    double p0, peak_p = 0.0;
    init_world();
    UT_ASSERT(sim_command(&W, "start air height=150"));
    UT_ASSERT(released());
    run(5.0);
    p0 = W.heli.power_req;
    UT_ASSERT(sim_command(&W, "env microburst ahead 0 400 6"));
    watch_reset(&wt);
    for (k = 0; k < 100; k++) {
        fly(0.1, &wt);
        if (W.heli.wind[2] > peak_down) peak_down = W.heli.wind[2];
        if (W.heli.power_req > peak_p) peak_p = W.heli.power_req;
    }
    printf("    microburst: downdraft %.1f m/s, hover power %.0f -> %.0f kW, height %.1f..%.1f m\n", peak_down,
           p0 / 1000.0, peak_p / 1000.0, wt.min_alt, wt.max_alt);
    UT_ASSERT(peak_down > 4.5);
    /* altitude hold climbs against the downdraft (rotor in a 6 m/s climb through the air) */
    UT_ASSERT(peak_p > 1.2 * p0);
    UT_ASSERT(wt.min_alt > 140.0);
    UT_ASSERT(!wt.crashed);
    /* the outflow near the ground at the edge of the core */
    UT_ASSERT(sim_command(&W, "start air height=20 n=0 e=0"));
    UT_ASSERT(sim_command(&W, "env microburst 400 0 400 6"));
    run(0.1);
    UT_ASSERT(W.heli.wind[0] < -5.0); /* blowing out of the core, here towards the south */
    UT_ASSERT(sim_command(&W, "env microburst off"));
    UT_ASSERT(!sim_command(&W, "env microburst 1"));
}

/** Gusts and shear change the wind at the aircraft. */
static void s_gusts_and_shear(void)
{
    double peak = 0.0;
    int k;
    init_world();
    UT_ASSERT(sim_command(&W, "env wind 270 10 0"));
    UT_ASSERT(sim_command(&W, "env shear 0.2"));
    UT_ASSERT(sim_command(&W, "start air height=300 speed=30 hdg=270"));
    UT_ASSERT(released());
    run(1.0);
    /* wind from the west at 300 m is 10 x 30^0.2 = 19.7 m/s */
    UT_NEAR(W.heli.wind[1], 10.0 * pow(30.0, 0.2), 0.3);
    /* the start speed is airspeed: 30 m/s through the air, about 10 m/s over the ground */
    UT_NEAR(W.heli.tas, 30.0, 2.5);
    UT_NEAR(gs(), 30.0 - 10.0 * pow(30.0, 0.2), 3.0);
    /* no stronger above the 300 m surface layer */
    UT_ASSERT(sim_command(&W, "start air height=700 speed=30 hdg=270"));
    UT_ASSERT(released());
    UT_NEAR(W.heli.wind[1], 10.0 * pow(30.0, 0.2), 0.3);
    UT_ASSERT(sim_command(&W, "env shear 0"));
    UT_ASSERT(sim_command(&W, "env gust 10 2"));
    for (k = 0; k < 200; k++) {
        double g;
        run(0.1);
        g = hypot(W.heli.wind[0], W.heli.wind[1] - 10.0);
        if (g > peak) peak = g;
    }
    UT_ASSERT(peak > 4.0 && peak < 12.0);
    UT_ASSERT(!W.heli.crashed);
}

/** An engine blow-out in a low hover: the other engine holds the hover on its OEI rating, which it
    keeps until the relit engine carries its share again. */
/* @verifies HLR-FCS-056 HLR-FCS-059 */
static void s_blowout_low_hover(void)
{
    watch_t wt;
    bool out = false, relit = false, oei_after_relight = false;
    int k, k_oei = -1;
    init_world();
    UT_ASSERT(sim_command(&W, "start air height=10"));
    UT_ASSERT(released());
    run(4.0);
    UT_ASSERT(sim_command(&W, "fault eng 1 blowout"));
    watch_reset(&wt);
    for (k = 0; k < 200; k++) {
        const msg_tlm_eng_t *e = &tlm(0)->eng;
        fly(0.1, &wt);
        if (k_oei < 0 && e->state[1] == ENG_OEI) k_oei = k;
        if (e->state[0] == ENG_RELIGHT) out = true;
        if (out && e->state[0] == ENG_FLY && !relit) {
            relit = true;
            /* just relit: engine 1 has little torque yet, engine 2 keeps its OEI rating */
            oei_after_relight = (e->state[1] == ENG_OEI);
        }
    }
    printf("    blow-out at 10 m: height %.1f..%.1f m, engine 2 %s after the relight\n", wt.min_alt, wt.max_alt,
           oei_after_relight ? "kept OEI" : "lost OEI");
    UT_ASSERT(out && relit);
    /* armed from the torque and N1 split, well before the flame-out is declared */
    UT_ASSERT(k_oei >= 0 && k_oei <= 5);
    UT_ASSERT(oei_after_relight);
    UT_EQ(tlm(0)->eng.state[0], ENG_FLY);
    UT_EQ(tlm(0)->eng.state[1], ENG_FLY); /* both share the load again */
    UT_ASSERT(!wt.crashed);
    UT_ASSERT(wt.min_alt > 5.0);
    UT_ASSERT(fabs(W.heli.eng[0].torque - W.heli.eng[1].torque) < 15.0);
}

/** Tail rotor drive failure: no anti-torque; in cruise the fin keeps the aircraft flying. */
static void s_tail_rotor_drive_failure(void)
{
    watch_t wt;
    double h0;
    init_world();
    UT_ASSERT(sim_command(&W, "start air height=300 speed=50 hdg=90"));
    UT_ASSERT(released());
    run(3.0);
    h0 = hdg_deg();
    UT_ASSERT(sim_command(&W, "fault tr drive"));
    watch_reset(&wt);
    {
        double t0 = W.heli.tr_thrust;
        fly(0.3, &wt);
        UT_ASSERT(W.heli.tr_spd < 0.5); /* the fan runs down behind the broken shaft */
        UT_ASSERT(W.heli.r > 0.1);      /* the nose yaws right */
        fly(1.7, &wt);
        UT_ASSERT(W.heli.tr_spd < 0.01);
        UT_ASSERT(fabs(W.heli.tr_thrust) < 0.02 * fabs(t0) + 5.0);
    }
    /* the crew lowers the collective: a gentle descent keeps the torque within what the fin holds */
    UT_ASSERT(sim_command(&W, "in 0 0 0.25 0"));
    fly(25.0, &wt);
    printf("    tail rotor drive failure at 50 m/s, collective lowered: heading %.0f -> %.0f, "
           "max attitude %.0f deg, %.0f m lost\n", h0, hdg_deg(), wt.max_att_deg, 300.0 - alt());
    UT_ASSERT(!wt.crashed);
    UT_ASSERT(hdg_diff(hdg_deg(), h0) < 20.0);
    UT_ASSERT(wt.max_att_deg < 30.0);
    UT_ASSERT(W.heli.vel_ned[2] > 0.5); /* descending */
    UT_ASSERT(sim_command(&W, "fault tr none"));
    UT_ASSERT(!W.tr_drive_fail);
}

/* ---- Real-world terrain --------------------------------------------------------------------------- */

#define TERRAIN_TMP "scn_terrain_tmp.azt"

/** Hill for the terrain case: 80 m above the origin's elevation at the origin, rising 7 % to
    the east and 3 % to the north (a 4.3 deg slope). */
static double hill(double n, double e)
{
    return 80.0 + 0.07 * e + 0.03 * n;
}

static void put_le(FILE *f, uint64_t u, int bytes)
{
    int i;
    for (i = 0; i < bytes; i++) fputc((int)((u >> (8 * i)) & 0xFFu), f);
}

static void put_dbl(FILE *f, double v)
{
    uint64_t u;
    memcpy(&u, &v, sizeof(u));
    put_le(f, u, 8);
}

/** Write the hill as a terrain grid file (the format of tools/build_terrain.py) for an origin. */
static bool write_hill(const char *path, double lat, double lon, double elev)
{
    enum { N = 81 };
    const double sp = 25.0, c0 = -1000.0;
    FILE *f = fopen(path, "wb");
    int r, c;
    if (f == NULL) return false;
    fwrite("AZOSTER1", 1, 8, f);
    put_dbl(f, lat);
    put_dbl(f, lon);
    put_dbl(f, elev);
    put_dbl(f, sp);
    put_dbl(f, c0);
    put_dbl(f, c0);
    put_le(f, N, 4);
    put_le(f, N, 4);
    for (r = 0; r < N; r++) {
        for (c = 0; c < N; c++) {
            float v = (float)hill(c0 + r * sp, c0 + c * sp);
            uint32_t u;
            memcpy(&u, &v, sizeof(u));
            put_le(f, u, 4);
        }
    }
    fclose(f);
    return true;
}

/**
 * Real-world terrain: "geo origin" finds the grid made for the origin and puts the aircraft on
 * the sloping ground, where it stays without creeping; the radar altimeter measures the height
 * above the terrain in a hover over the hill; a descent lands on the slope without a crash, and
 * "geo terrain off" gives the flat ground back.
 */
static void s_terrain_landing(void)
{
    watch_t wt;
    double n0, e0, g, t;
    char cmd[160];
    world_init(&W, "");
    snprintf(W.terrain_dir, sizeof(W.terrain_dir), "%s", ".");
    UT_ASSERT(write_hill(TERRAIN_TMP, 46.5, 7.5, 1200.0));
    /* an origin with no grid: flat */
    UT_ASSERT(sim_command(&W, "geo origin 46.6 7.5 1200 Nowhere"));
    UT_ASSERT(!W.terrain.loaded);
    UT_NEAR(W.env.elev, 1200.0, 1e-9);
    /* the origin the grid was made for, 2 m lower than the grid's own datum */
    UT_ASSERT(sim_command(&W, "geo origin 46.5 7.5 1198 Test hill"));
    UT_ASSERT(W.terrain.loaded);
    UT_ASSERT(strcmp(W.geo_name, "Test hill") == 0);
    UT_NEAR(W.geo_lat, 46.5, 1e-12);
    UT_NEAR(world_ground(&W, 0.0, 0.0), hill(0.0, 0.0) + 2.0, 1e-3);
    UT_NEAR(world_ground(&W, 300.0, -200.0), hill(300.0, -200.0) + 2.0, 1e-3);
    /* on the skids at the origin, along the slope, engines off: it stays where it is */
    run(3.0);
    n0 = W.heli.pos[0];
    e0 = W.heli.pos[1];
    run(5.0);
    printf("    on the hill: alt %.2f m (ground %.2f), pitch %.2f roll %.2f deg, moved %.3f m\n", alt(),
           world_ground(&W, 0.0, 0.0), W.heli.theta * R2D, W.heli.phi * R2D,
           hypot(W.heli.pos[0] - n0, W.heli.pos[1] - e0));
    UT_ASSERT(!W.heli.crashed);
    UT_ASSERT(W.heli.wow);
    UT_NEAR(world_agl(&W), 0.0, 0.15);
    UT_NEAR(W.heli.theta * R2D, atan(0.03) * R2D, 0.5); /* heading north: nose up the 3 % */
    UT_NEAR(W.heli.phi * R2D, -atan(0.07) * R2D, 0.5);  /* ground rising to the right */
    UT_ASSERT(hypot(W.heli.pos[0] - n0, W.heli.pos[1] - e0) < 0.02);
    /* hover 30 m over the hill: radar altimeter and AGL over the terrain */
    UT_ASSERT(sim_command(&W, "start air n=200 e=300 height=30 hdg=60"));
    g = world_ground(&W, 200.0, 300.0);
    UT_NEAR(alt() - g, 30.0, 1e-6);
    UT_ASSERT(released());
    watch_reset(&wt);
    fly(15.0, &wt);
    printf("    hover over the hill: ground %.1f m, height above it %.1f m, FCS AGL %.1f m\n", g,
           alt() - world_ground(&W, W.heli.pos[0], W.heli.pos[1]), tlm(0)->fcs.nav.agl);
    UT_ASSERT(!wt.crashed);
    UT_NEAR(world_agl(&W), 30.0 - 1.534, 3.0);
    UT_NEAR(tlm(0)->fcs.nav.agl, world_agl(&W), 1.0);
    UT_ASSERT(tlm(0)->fcs.nav.agl_ok);
    /* descend and land on the slope */
    W.ck.coll = 0.3;
    watch_reset(&wt);
    for (t = 0.0; t < 60.0 && !W.heli.wow; t += 0.1) fly(0.1, &wt);
    W.ck.coll = 0.0;
    fly(8.0, &wt);
    n0 = W.heli.pos[0];
    e0 = W.heli.pos[1];
    fly(5.0, &wt);
    printf("    landed after %.0f s at N %.0f E %.0f: AGL %.2f m, pitch %.1f roll %.1f deg, moved %.3f m\n", t, n0, e0,
           world_agl(&W), W.heli.theta * R2D, W.heli.phi * R2D, hypot(W.heli.pos[0] - n0, W.heli.pos[1] - e0));
    UT_ASSERT(!wt.crashed);
    UT_ASSERT(W.heli.wow);
    UT_ASSERT(t < 60.0);
    UT_NEAR(world_agl(&W), 0.0, 0.2);
    UT_ASSERT(alt() > 100.0); /* on the hill, well above the origin's elevation */
    UT_ASSERT(hypot(W.heli.pos[0] - n0, W.heli.pos[1] - e0) < 0.1);
    UT_ASSERT(fabs(W.heli.phi) < 8.0 * D2R && fabs(W.heli.theta) < 8.0 * D2R);
    /* beyond the grid (1 km each way): reported, ground held at the edge height */
    UT_ASSERT(!W.off_grid);
    UT_ASSERT(sim_command(&W, "start air n=1500 e=0 height=50"));
    run(0.1);
    UT_ASSERT(W.off_grid);
    UT_ASSERT(strstr(W.ev[(W.ev_head + WORLD_EVENTS - 1u) % WORLD_EVENTS].text, "left the terrain grid") != NULL ||
              strstr(W.ev[(W.ev_head + WORLD_EVENTS - 2u) % WORLD_EVENTS].text, "left the terrain grid") != NULL);
    UT_NEAR(world_ground(&W, 1500.0, 0.0), hill(1000.0, 0.0) + 2.0, 1e-3);
    UT_ASSERT(sim_command(&W, "start ground"));
    run(0.1);
    UT_ASSERT(!W.off_grid);
    /* a grid made for another origin is refused; off gives the flat ground back */
    UT_ASSERT(write_hill(TERRAIN_TMP, 10.0, 10.0, 0.0));
    snprintf(cmd, sizeof(cmd), "geo terrain %s", TERRAIN_TMP);
    UT_ASSERT(!sim_command(&W, cmd));
    UT_ASSERT(W.terrain.loaded);
    UT_ASSERT(sim_command(&W, "geo terrain off"));
    UT_ASSERT(!W.terrain.loaded);
    UT_NEAR(world_ground(&W, 200.0, 300.0), 0.0, 0.0);
    UT_ASSERT(W.heli.wow); /* on the ground: put back on the flat ground at the origin */
    UT_NEAR(alt(), 1.6 - 2700.0 * 9.80665 / 400000.0, 0.01);
    UT_ASSERT(!sim_command(&W, "geo origin 95 7 0"));
    UT_ASSERT(!sim_command(&W, "geo"));
    remove(TERRAIN_TMP);
    world_init(&W, "");
}

void suite_drivetrain_scenarios(void); /* test_drivetrain_scn.c */
void suite_bus_faults(void); /* test_bus_faults.c */
void suite_cue_scenarios(void);
void suite_safety_scenarios(void); /* test_safety_scn.c */

/** With AZOS_ECU_EXCEED naming a file: one line added to it with the engine limit exceedances of
    this run under the engine control units (sim/ecu_host.c), for the survey over the whole suite
    (docs/design/engine-control-units.md section 10.5). */
static void exceed_log(int argc, char **argv)
{
    const char *path = getenv("AZOS_ECU_EXCEED");
    const ecu_host_exceed_t *x = ecu_host_exceed();
    FILE *f = (path != NULL) ? fopen(path, "a") : NULL;
    if (f != NULL) {
        EXCEED_PRINT(f, x, (argc > EXCEED_ARG_NAME) ? argv[EXCEED_ARG_NAME] : "all");
        fclose(f);
    }
}

int main(int argc, char **argv)
{
    static const ut_case_t cases[] = {
        { "power-up: PBIT passes and all lanes engage", s_power_up },
        { "engine start to governed rotor speed", s_engine_start },
        { "rotor governing: run-up without overtorque, hover band", s_rotor_governing },
        { "take-off and hover hold", s_takeoff_and_hover },
        { "automatic take-off and landing: climb and descent rates", s_auto_takeoff_landing },
        { "hover position and height hold in wind", s_hover_hold_in_wind },
        { "translational-rate command and stop", s_translational_rate },
        { "cruise speed hold, turn and heading hold", s_cruise_speed_and_heading },
        { "lane hardover: 2oo3 disconnect, flight continues", s_lane_hardover },
        { "lane halt: watchdog disengages it", s_lane_halt },
        { "lane power cycle and FCC reset re-engage", s_lane_power_cycle_and_reset },
        { "single AHRS bias excluded by the vote", s_single_sensor_bias },
        { "loss of attitude: reversion to DEGRADED law", s_attitude_loss_reversion },
        { "CCDL babble: link rejected", s_ccdl_babble },
        { "one engine inoperative in cruise", s_one_engine_inoperative },
        { "dual engine failure: autorotation entry", s_autorotation_entry },
        { "maintenance mode, rigging and start inhibit", s_maintenance_and_rigging },
        { "maintenance interlocks in flight", s_maintenance_interlocks },
        { "health partition fault cannot move servos or disengage lanes in flight",
          s_health_partition_cannot_drive_servos_in_flight },
        { "engine blow-out in a hover: automatic relight", s_engine_relight },
        { "HOVER from cruise: decelerate and hold position", s_auto_hover_from_cruise },
        { "master warning, master caution and aural alert", s_master_warning_caution },
        { "hung start: abort, dry motoring", s_engine_hung_start },
        { "engine switch: FLY to IDLE through neither contact, a bounce at OFF, then OFF", s_engine_switch_transit },
        { "IBIT passes, and fails with a jammed actuator", s_ibit },
        { "fault log survives a power cycle", s_fault_log_survives_power_cycle },
        { "OS timing faults: processor overrun, real-time stall, processor check", s_os_timing_faults },
        { "start anywhere: trimmed at any height, heading, speed, climb", s_start_anywhere },
        { "scenario library: every scenario starts and runs", s_scenario_library },
        { "timed commands and random failures", s_timed_and_random_failures },
        { "hot and high: density altitude, power and TOT", s_hot_and_high },
        { "microburst: downdraft and outflow", s_microburst },
        { "gusts and wind shear", s_gusts_and_shear },
        { "tail rotor drive failure: lower the collective, the fin holds", s_tail_rotor_drive_failure },
        { "engine blow-out in a low hover: OEI kept through the relight", s_blowout_low_hover },
        { "flight idle: a rotor driven by the air does not fake an engine failure", s_flight_idle_floor },
        { "real-world terrain: on a slope, radar altimeter over a hill, landing on it", s_terrain_landing },
    };
    int failures;
    mon_watch_install(); /* no lane monitor trips unless a case expects it */
    if (ut_args(argc, argv) != 0) {
        return 2;
    }
    (void)ut_run("Closed-loop scenarios", cases, UT_COUNT(cases));
    suite_bus_faults();
    suite_drivetrain_scenarios();
    suite_cue_scenarios();
    suite_act_scenarios();
    suite_bit_scenarios();
    suite_elec_scenarios();
    suite_backup_scenarios();
    suite_monitor_scenarios();
    suite_ecu_scenarios();
    suite_handling_scenarios();
    suite_noise_scenarios(); /* test_noise_scn.c */
    suite_missions();
    suite_long_flights();
    suite_obstacle_missions();
    suite_obstacle_flights();
    suite_vision_flights();
    suite_vision_missions();
    suite_safety_scenarios();
    suite_radalt_scenarios();
    exceed_log(argc, argv);
    failures = ut_total_failures();
    return (failures > 100) ? 100 : failures;
}
