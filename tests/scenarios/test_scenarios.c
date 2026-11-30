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

#include "fcs_internal.h"
#include "ut.h"
#include "world.h"

#define D2R (3.14159265358979323846 / 180.0)
#define R2D (180.0 / 3.14159265358979323846)

static world_t W;
static uint32_t g_rep_seen;

static void replies_mark(void);

/* ---- Helpers ---------------------------------------------------------------------------------- */

static void run(double s)
{
    uint64_t n = (uint64_t)(s * WORLD_STEPS_PER_S + 0.5);
    while (n-- > 0u) {
        world_step(&W);
    }
}

static void boot(heli_reset_t mode)
{
    world_init(&W, "");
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
    W.act_fault[HAL_ACT_FWD] = 1; /* jammed */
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
    UT_ASSERT(reply_contains("PC2 T+0s LANE VOTED OUT"));
    UT_ASSERT(reply_contains("PC1"));
    UT_ASSERT(reply_contains("SENSOR"));
}

int main(void)
{
    static const ut_case_t cases[] = {
        { "power-up: PBIT passes and all lanes engage", s_power_up },
        { "engine start to governed rotor speed", s_engine_start },
        { "rotor governing: run-up without overtorque, hover band", s_rotor_governing },
        { "take-off and hover hold", s_takeoff_and_hover },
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
        { "IBIT passes, and fails with a jammed actuator", s_ibit },
        { "fault log survives a power cycle", s_fault_log_survives_power_cycle },
    };
    int failures;
    (void)ut_run("Closed-loop scenarios", cases, UT_COUNT(cases));
    failures = ut_total_failures();
    return (failures > 100) ? 100 : failures;
}
