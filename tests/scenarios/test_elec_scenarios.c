/**
 * @file test_elec_scenarios.c
 * @brief Closed-loop scenario tests of the electrical power system: every injectable failure in
 *        flight (generator, bus short, battery only, power interrupts) and the worst allowed
 *        combination, with the bus voltages, the lanes kept and lost, the crew alerts and the
 *        transient on the aircraft; and the restart of a lane in flight with its automatic
 *        re-engagement. Failures are injected with the ground-station commands
 *        ("fault elec ...", docs/icd/ground-station-protocol.md). Design and the measured numbers:
 *        docs/design/electrical-power.md.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "commands.h"
#include "fcs_elec.h"
#include "fcs_internal.h"
#include "fcs_power.h"
#include "fcs_vote_params.h"
#include "mon_watch.h"
#include "ut.h"
#include "world.h"

#define R2D (180.0 / 3.14159265358979323846)

static world_t W;

/* ---- Helpers ---------------------------------------------------------------------------------- */

/** What a flight segment showed. */
typedef struct {
    double att0[2];      /**< Roll and pitch at the start, deg. */
    double alt0;         /**< Height at the start, m. */
    double max_att;      /**< Largest change of roll or pitch, deg. */
    double max_alt;      /**< Largest change of height, m. */
    double min_v[EL_BUS_COUNT]; /**< Lowest voltage of each bus, V. */
    double low_s[EL_BUS_COUNT]; /**< Time each bus spent below PWR_INT_V, s. */
    double max_step;     /**< Largest change of a voted servo command between two frames of lane ref (half strokes). */
    double max_rate;     /**< Largest roll, pitch or yaw rate, deg/s. */
    double t_step;       /**< Simulation time of the largest command step, s. */
    int a_step;          /**< Its actuator. */
    double cmd_prev[HELI_ACTS];
    int ref;             /**< Lane whose voted command is watched. */
    int min_engaged;     /**< Fewest lanes engaged. */
    bool crashed;
} watch_t;

static int engaged_lanes(void)
{
    int i, n = 0;
    for (i = 0; i < (int)HAL_LANES; i++) n += W.lane[i].relay ? 1 : 0;
    return n;
}

static void watch_reset(watch_t *wt)
{
    int i;
    memset(wt, 0, sizeof(*wt));
    wt->att0[0] = W.heli.phi * R2D;
    wt->att0[1] = W.heli.theta * R2D;
    wt->alt0 = heli_height(&W.heli);
    wt->min_engaged = engaged_lanes();
    for (i = 0; i < EL_BUS_COUNT; i++) wt->min_v[i] = W.elec.v[i];
    wt->ref = W.lane[1].relay ? 1 : 2;
    for (i = 0; i < HELI_ACTS; i++) wt->cmd_prev[i] = W.lane[wt->ref].fcs.p0.servo_voted[i];
}

static void step(watch_t *wt)
{
    int i;
    world_step(&W);
    sim_tick(&W);
    if (wt != NULL) {
        double a = fmax(fabs(W.heli.phi * R2D - wt->att0[0]), fabs(W.heli.theta * R2D - wt->att0[1]));
        double h = fabs(heli_height(&W.heli) - wt->alt0);
        int n = engaged_lanes();
        if (a > wt->max_att) wt->max_att = a;
        if (h > wt->max_alt) wt->max_alt = h;
        if (n < wt->min_engaged) wt->min_engaged = n;
        for (i = 0; i < EL_BUS_COUNT; i++) {
            if (W.elec.v[i] < wt->min_v[i]) wt->min_v[i] = W.elec.v[i];
            if (W.elec.v[i] < (double)PWR_INT_V) wt->low_s[i] += 1.0 / (double)WORLD_STEPS_PER_S;
        }
        for (i = 0; i < HELI_ACTS; i++) {
            double c = W.lane[wt->ref].fcs.p0.servo_voted[i];
            double d = fabs(c - wt->cmd_prev[i]);
            if (d > wt->max_step) {
                wt->max_step = d;
                wt->t_step = world_time(&W);
                wt->a_step = i;
            }
            wt->cmd_prev[i] = c;
        }
        {
            double r = fmax(fabs(W.heli.p), fmax(fabs(W.heli.q), fabs(W.heli.r))) * R2D;
            if (r > wt->max_rate) wt->max_rate = r;
        }
        wt->crashed = wt->crashed || W.heli.crashed;
    }
}

static void fly(double s, watch_t *wt)
{
    long n = (long)(s * WORLD_STEPS_PER_S + 0.5);
    while (n-- > 0) step(wt);
}

static void boot(heli_reset_t mode)
{
    world_init(&W, "");
    if (mode != HELI_RESET_GROUND) {
        world_reset(&W, mode);
    }
    fly(15.0, NULL); /* lanes engaged, the hover or cruise settled */
}

static const fcs_bus_msg_t *tlm(int lane)
{
    return &W.lane[lane].tlm;
}

static bool has_cas(int lane, int c)
{
    const msg_tlm_health_t *h = &tlm(lane)->health;
    int i;
    for (i = 0; i < h->n_cas && i < (int)FCS_CAS_MAX; i++) {
        if (h->cas[i] == (uint8_t)c) return true;
    }
    return false;
}

static bool fault_on(int lane, fcs_fault_t code, int detail)
{
    const fcs_p2_t *p2 = &W.lane[lane].fcs.p2;
    int i;
    for (i = 0; i < p2->n_faults; i++) {
        if (p2->faults[i].code == (fcs_fault_code_t)code && p2->faults[i].active &&
            (detail < 0 || p2->faults[i].detail == (azos_u8)detail)) return true;
    }
    return false;
}

/** Detections of a fault (code, any detail) since the lane's P2 started. */
static int fault_seen(int lane, fcs_fault_t code)
{
    const fcs_p2_t *p2 = &W.lane[lane].fcs.p2;
    int i, n = 0;
    for (i = 0; i < p2->n_faults; i++) {
        if (p2->faults[i].code == (fcs_fault_code_t)code) n += p2->faults[i].occurrences;
    }
    return n;
}

static void cmd(const char *c)
{
    UT_ASSERT(sim_command(&W, c));
}

static void say(const char *what, const watch_t *wt)
{
    if (!ut_listing()) {
        printf("    %s: buses min %.1f / %.1f / %.1f / %.1f V (1, 2, BATT, ESS), below 16 V for %.0f / %.0f / %.0f / %.0f ms, "
               "lanes engaged min %d, attitude %.2f deg, height %.2f m\n",
               what, wt->min_v[EL_BUS_1], wt->min_v[EL_BUS_2], wt->min_v[EL_BUS_BATT], wt->min_v[EL_BUS_ESS],
               wt->low_s[EL_BUS_1] * 1000.0, wt->low_s[EL_BUS_2] * 1000.0, wt->low_s[EL_BUS_BATT] * 1000.0,
               wt->low_s[EL_BUS_ESS] * 1000.0, wt->min_engaged, wt->max_att, wt->max_alt);
    }
}

/* ---- Cases ------------------------------------------------------------------------------------ */

/* @verifies HLR-FCS-270 HLR-FCS-275 HLR-FCS-277 HLR-FCS-278 HLR-HAL-080 HLR-HAL-081 LLR-FCS-VOT-801 LLR-FCS-INP-801
   LLR-FCS-OUT-801 LLR-HAL-ELEC-002 */
static void s_nominal(void)
{
    watch_t wt;
    int l;
    boot(HELI_RESET_HOVER);
    watch_reset(&wt);
    fly(20.0, &wt);
    say("nominal hover", &wt);
    UT_EQ(engaged_lanes(), 3);
    UT_ASSERT(wt.min_v[EL_BUS_1] > 27.0 && wt.min_v[EL_BUS_2] > 27.0 && wt.min_v[EL_BUS_ESS] > 26.5);
    UT_ASSERT(elec_gen_online(&W.elec, EL_GEN_1) && elec_gen_online(&W.elec, EL_GEN_2));
    UT_ASSERT(W.elec.bat_a <= 0.0); /* charging or full, never discharging */
    for (l = 0; l < (int)HAL_LANES; l++) {
        const fcs_elec_tlm_t *e = &tlm(l)->health.elec;
        UT_ASSERT(e->ok != 0u);
        UT_EQ(e->det, 0);
        UT_NEAR(e->d.bus_volts[HAL_ELEC_BUS1], W.elec.v[EL_BUS_1], 0.05);
        UT_NEAR(e->d.bus_volts[HAL_ELEC_ESS], W.elec.v[EL_BUS_ESS], 0.05);
        UT_NEAR(tlm(l)->fcs.bus_lane[l], elec_volts(&W.elec, (uint8_t)l), 0.5);
        UT_ASSERT(e->endurance_min < 0.0f);
        UT_ASSERT(!fault_on(l, FLT_POWER_LOW, -1));
        UT_EQ(tlm(l)->fcs.pwr_interrupts, 0);
        UT_EQ(tlm(l)->health.n_cas, 0);
    }
}

static void lanes_say(const char *what)
{
    int l;
    if (ut_listing()) return;
    printf("    %s:", what);
    for (l = 0; l < (int)HAL_LANES; l++) {
        printf(" %c %s%s %.1f V int %u", 'A' + l, W.lane[l].powered ? "on" : "OFF", W.lane[l].relay ? " eng" : "",
               (double)tlm(l)->fcs.bus_lane[l], (unsigned)W.lane[l].fcs.p0.pwr.interrupts);
    }
    printf("\n");
}

/* @verifies HLR-FCS-275 HLR-FCS-277 LLR-FCS-ELC-006 LLR-FCS-ELC-007 LLR-FCS-ELC-008 */
static void s_gen_fail(void)
{
    watch_t wt;
    boot(HELI_RESET_HOVER);
    watch_reset(&wt);
    cmd("fault elec gen 1 fail");
    fly(5.0, &wt);
    say("generator 1 failure", &wt);
    lanes_say("generator 1 failure");
    UT_EQ(wt.min_engaged, 3);
    UT_ASSERT(has_cas(0, CAS_GEN1_DISCON) && has_cas(1, CAS_GEN1_DISCON) && has_cas(2, CAS_GEN1_DISCON));
    UT_ASSERT(!has_cas(0, CAS_GEN2_DISCON));
    UT_ASSERT(fault_on(0, FLT_ELEC_GEN_OFF, 0) && !fault_on(0, FLT_ELEC_GEN_OFF, 1));
    UT_ASSERT(wt.min_v[EL_BUS_1] > 26.0 && wt.min_v[EL_BUS_2] > 26.0 && wt.min_v[EL_BUS_ESS] > 26.0);
    UT_ASSERT(W.elec.gen_a[EL_GEN_1] == 0.0 && W.elec.gen_a[EL_GEN_2] > 100.0 && W.elec.gen_a[EL_GEN_2] < ELEC_GEN_I_RATED);
    UT_ASSERT(W.elec.k_on[EL_K_SBC1] && W.elec.k_on[EL_K_SBC2]); /* one generator keeps the shed buses */
    UT_EQ(fault_seen(0, FLT_PWR_INTERRUPT) + fault_seen(1, FLT_PWR_INTERRUPT) + fault_seen(2, FLT_PWR_INTERRUPT), 0);
    UT_ASSERT(wt.max_att < 1.0 && wt.max_alt < 0.5);
    if (!ut_listing()) printf("    generator 2 carries %.0f A\n", W.elec.gen_a[EL_GEN_2]);
}

/** A bus short in a hover: what is lost, what rides through. lost is the lane that goes, or -1. */
static void bus_short(const char *bus, int lost, int cas, int detail)
{
    watch_t wt;
    char c[64];
    int l;
    boot(HELI_RESET_HOVER);
    watch_reset(&wt);
    snprintf(c, sizeof(c), "fault elec bus %s short", bus);
    cmd(c);
    fly(4.0, &wt);
    say(c, &wt);
    lanes_say(c);
    UT_ASSERT(!wt.crashed);
    UT_EQ(engaged_lanes(), (lost < 0) ? 3 : 2);
    for (l = 0; l < (int)HAL_LANES; l++) {
        if (l == lost) {
            UT_ASSERT(!W.lane[l].powered && !W.lane[l].relay);
        } else {
            UT_ASSERT(W.lane[l].relay);
            UT_ASSERT(W.lane[l].fcs.p0.voted_out == 0u); /* nobody was voted failed */
            /* a lane 28 V away from the others while it ran on its hold-up is not a failed input */
            UT_EQ(W.lane[l].fcs.p0.in_failed[IN_BUS], 0);
            UT_ASSERT(!fault_on(l, FLT_INPUT, -1));
            UT_ASSERT(W.lane[l].fcs.p0.pwr.interrupts >= 1u); /* the dip was seen and ridden through */
            UT_ASSERT(fault_seen(l, FLT_PWR_INTERRUPT) >= 1);
            if (cas >= 0) UT_ASSERT(has_cas(l, cas));
            if (detail >= 0) UT_ASSERT(fault_on(l, FLT_ELEC_BUS_OFF, detail));
            if (lost >= 0) {
                UT_ASSERT(has_cas(l, CAS_LANE_A + lost) && has_cas(l, CAS_POWER));
                UT_ASSERT(fault_on(l, FLT_PWR_LANE_AWAY, lost));
            }
        }
    }
    UT_ASSERT(wt.max_att < 2.0 && wt.max_alt < 1.0);
}

/* @verifies HLR-FCS-271 HLR-FCS-272 HLR-FCS-273 HLR-FCS-275 HLR-FCS-277 LLR-FCS-MON-801 LLR-FCS-HLT-802
   LLR-FCS-VOT-801 */
static void s_bus1_short(void)
{
    bus_short("1", 0, CAS_BUS1_OFF, HAL_ELEC_BUS1);
    UT_ASSERT(has_cas(1, CAS_GEN1_DISCON));
    UT_ASSERT(W.elec.k_trip[EL_K_BTC1] && W.elec.k_trip[EL_K_GC1] && !W.elec.k_trip[EL_K_BTC2]);
}

/* @verifies HLR-FCS-271 HLR-FCS-272 HLR-FCS-273 HLR-FCS-275 HLR-FCS-277 */
static void s_bus2_short(void)
{
    bus_short("2", 1, CAS_BUS2_OFF, HAL_ELEC_BUS2);
    UT_ASSERT(has_cas(0, CAS_GEN2_DISCON));
}

/* @verifies HLR-FCS-271 HLR-FCS-272 HLR-FCS-273 HLR-FCS-275 HLR-FCS-277 */
static void s_ess_short(void)
{
    bus_short("ess", 2, CAS_ESS_OFF, HAL_ELEC_ESS);
    UT_ASSERT(elec_gen_online(&W.elec, EL_GEN_1) && elec_gen_online(&W.elec, EL_GEN_2));
}

/* @verifies HLR-FCS-271 HLR-FCS-275 HLR-FCS-277 */
static void s_batt_short(void)
{
    bus_short("batt", -1, CAS_BATT_DISCON, -1);
    UT_ASSERT(has_cas(0, CAS_BUS_TIE_OPEN));
    UT_ASSERT(W.elec.v[EL_BUS_1] > 27.0 && W.elec.v[EL_BUS_2] > 27.0 && W.elec.v[EL_BUS_ESS] > 26.5);
}

/* @verifies HLR-FCS-275 HLR-FCS-276 HLR-FCS-277 HLR-FCS-074 */
static void s_battery_only(void)
{
    watch_t wt;
    double e0, e1, amps;
    int i;
    boot(HELI_RESET_HOVER);
    watch_reset(&wt);
    cmd("fault elec battonly");
    fly(5.0, &wt);
    say("battery only", &wt);
    lanes_say("battery only");
    UT_EQ(wt.min_engaged, 3);
    UT_ASSERT(has_cas(0, CAS_BATT_ONLY) && has_cas(1, CAS_BATT_ONLY) && has_cas(2, CAS_BATT_ONLY));
    UT_ASSERT(has_cas(0, CAS_GEN1_DISCON) && has_cas(0, CAS_GEN2_DISCON));
    UT_ASSERT(W.annunc.master_warning);
    UT_EQ(W.annunc.aural, CAS_BATT_ONLY + 1);
    UT_ASSERT(!W.elec.k_on[EL_K_SBC1] && !W.elec.k_on[EL_K_SBC2]); /* the shed buses are dropped */
    UT_ASSERT(wt.min_v[EL_BUS_1] > 22.5 && wt.min_v[EL_BUS_ESS] > 22.5);
    UT_ASSERT(!fault_on(0, FLT_POWER_LOW, -1));
    amps = W.elec.bat_a;
    e0 = tlm(0)->health.elec.endurance_min;
    UT_NEAR(e0, elec_endurance_min(&W.elec), 0.5); /* the flight computers' figure against the model's */
    UT_ASSERT(e0 > 20.0 && e0 < 45.0);
    fly(60.0, &wt);
    e1 = tlm(0)->health.elec.endurance_min;
    UT_NEAR(e0 - e1, 1.0, 0.15); /* one minute less after one minute */
    if (!ut_listing()) printf("    battery only: %.0f A, endurance %.1f min, %.1f min one minute later, %.1f V\n", amps, e0, e1, W.elec.v[EL_BUS_BATT]);
    UT_ASSERT(!has_cas(0, CAS_BATT_LOW));
    /* SHED BUS to EMERG gives the shed buses back, on the battery */
    cmd("elec sw shed emer");
    fly(1.0, &wt);
    UT_ASSERT(W.elec.k_on[EL_K_SBC1] && W.elec.bat_a > amps + 20.0);
    cmd("elec sw shed norm");
    /* nearly empty: BATT LOW below 5 min */
    cmd("elec soc 14");
    fly(3.0, &wt);
    UT_ASSERT(has_cas(0, CAS_BATT_LOW) && tlm(0)->health.elec.endurance_min < 5.0f);
    UT_EQ(engaged_lanes(), 3);
    UT_ASSERT(!wt.crashed && wt.max_att < 2.0);
    for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT(!W.mon[i].mon.tripped);
    /* Empty: every lane stops, at the same time. Some seconds before, the aircraft is lost (the yaw
       rate passes 90 deg/s against full pedal) while the lanes still run and command full
       authority on every axis; the band takes that for a wrong command, and a monitor may trip.
       It changes nothing then: lane-monitor.md section 13. */
    mon_watch_expect();
    cmd("elec soc 0.4");
    fly(40.0, NULL);
    lanes_say("battery empty");
    if (!ut_listing()) printf("    battery empty: %.1f V, state of charge %.2f %%\n", W.elec.v[EL_BUS_BATT], W.elec.soc * 100.0);
    UT_EQ(engaged_lanes(), 0);
}

/** True when a record of the lane's NVM fault log names the fault. */
static bool nvm_log_has(int lane, const char *name)
{
    char line[HAL_MAINT_MAX];
    azos_u16 age;
    for (age = 0u; age < W.lane[lane].fcs.p2.log_count; age++) {
        if (!fcs_log_read(&W.lane[lane].fcs, age, line, (azos_u32)sizeof(line))) break;
        if (strstr(line, name) != NULL) return true;
    }
    return false;
}

/**
 * Fly until lane `lane` is engaged again (at most limit s), then one more second. before gets the
 * second before the re-engagement, after the second that starts with it; returns the time to the
 * re-engagement, s.
 */
static double rejoin(int lane, double limit, watch_t *before, watch_t *after)
{
    double t = 0.0;
    watch_t all;
    watch_reset(&all);
    watch_reset(before);
    while (t < limit && !W.lane[lane].relay) {
        if (before->max_alt >= 0.0 && (t - floor(t)) < 0.5 / (double)WORLD_STEPS_PER_S && t > 0.5) {
            watch_reset(before); /* a fresh window every second */
        }
        step(before);
        t += 1.0 / (double)WORLD_STEPS_PER_S;
    }
    watch_reset(after);
    fly(1.0, after);
    return t;
}

/* @verifies HLR-FCS-271 HLR-FCS-272 HLR-FCS-273 HLR-FCS-274 LLR-FCS-ENG-801 LLR-FCS-HLT-803 */
static void s_interrupts(void)
{
    watch_t wt, before, after;
    double t;
    boot(HELI_RESET_HOVER);
    /* 100 ms on DC BUS 1: lane A rides through */
    watch_reset(&wt);
    cmd("fault elec interrupt 1 100");
    fly(2.0, &wt);
    say("interrupt 100 ms on DC BUS 1", &wt);
    UT_EQ(wt.min_engaged, 3);
    UT_EQ(W.lane[0].fcs.p0.pwr.interrupts, 1);
    UT_NEAR(W.lane[0].fcs.p0.pwr.last_frames * 6.25, 100.0, 13.0);
    UT_EQ(fault_seen(0, FLT_PWR_INTERRUPT), 1);
    UT_EQ(W.lane[1].fcs.p0.pwr.interrupts + W.lane[2].fcs.p0.pwr.interrupts, 0);
    UT_ASSERT(wt.max_att < 0.5 && wt.max_step < 0.01);
    /* 170 ms: lane A shuts down in order, its power supply survives, it re-engages by itself */
    cmd("fault elec interrupt 1 170");
    fly(0.25, NULL);
    UT_ASSERT(W.lane[0].powered && !W.lane[0].relay);
    UT_ASSERT(fcs_pwr_away(&W.lane[1].fcs.p0.pwr, 0u) && fcs_pwr_away(&W.lane[2].fcs.p0.pwr, 0u));
    UT_ASSERT(has_cas(1, CAS_POWER) && has_cas(1, CAS_LANE_A));
    t = rejoin(0, 5.0, &before, &after) + 0.25;
    if (!ut_listing()) {
        printf("    interrupt 170 ms: lane A re-engaged %.2f s after the interrupt began; voted command step %.4f before, %.4f at "
               "re-engagement; attitude change %.2f deg, rate %.2f deg/s (before: %.2f deg, %.2f deg/s)\n",
               t, before.max_step, after.max_step, after.max_att, after.max_rate, before.max_att, before.max_rate);
    }
    UT_EQ(engaged_lanes(), 3);
    UT_EQ(W.lane[0].boots, 1);
    UT_ASSERT(t < 1.5);
    UT_ASSERT(W.lane[1].fcs.p0.voted_out == 0u && W.lane[1].fcs.p0.pwr.rejoins[0] == 1u);
    UT_ASSERT(after.max_step < 0.01 && after.max_att < 0.5);
    fly(1.1, NULL); /* the alerts go CAS_OFF_DELAY (1 s) after their conditions */
    UT_ASSERT(!fault_on(1, FLT_PWR_LANE_AWAY, -1) && !has_cas(1, CAS_POWER) && !has_cas(1, CAS_LANE_A));
    UT_ASSERT(nvm_log_has(0, "PWR SHUTDOWN"));
    /* 1 s: lane A stops, restarts, passes its power-up BIT and re-engages by itself */
    cmd("fault elec interrupt 1 1000");
    fly(0.5, NULL);
    UT_ASSERT(!W.lane[0].powered);
    UT_ASSERT(has_cas(1, CAS_POWER) && has_cas(1, CAS_LANE_A));
    t = rejoin(0, 20.0, &before, &after) + 0.5;
    if (!ut_listing()) {
        printf("    interrupt 1 s: lane A re-engaged %.2f s after the interrupt began; voted command step %.4f before, %.4f at "
               "re-engagement; attitude change %.2f deg, rate %.2f deg/s (before: %.2f deg, %.2f deg/s)\n",
               t, before.max_step, after.max_step, after.max_att, after.max_rate, before.max_att, before.max_rate);
    }
    UT_EQ(engaged_lanes(), 3);
    UT_EQ(W.lane[0].boots, 2);
    UT_ASSERT(t < 5.0);
    UT_ASSERT(W.lane[1].fcs.p0.voted_out == 0u && W.lane[1].fcs.p0.pwr.rejoins[0] == 2u);
    UT_ASSERT(fault_seen(1, FLT_PWR_REJOIN) >= 1);
    UT_ASSERT(after.max_step < 0.01 && after.max_att < 0.5);
    UT_ASSERT(nvm_log_has(0, "PWR SHUTDOWN")); /* the restarted lane knows why it stopped */
    fly(2.0, &after);
    UT_EQ(tlm(1)->health.n_cas, 0); /* every alert is gone */
    UT_ASSERT(!after.crashed);
}

/* @verifies HLR-FCS-270 HLR-FCS-272 HLR-FCS-273 HLR-FCS-275 HLR-FCS-276 HLR-FCS-277 */
static void s_worst_combination(void)
{
    watch_t wt;
    double spd0, hdg0;
    boot(HELI_RESET_CRUISE);
    spd0 = hypot(W.heli.vel_ned[0], W.heli.vel_ned[1]);
    hdg0 = W.heli.psi;
    watch_reset(&wt);
    cmd("fault elec bus 1 short");
    fly(5.0, &wt);
    UT_EQ(engaged_lanes(), 2);
    cmd("fault elec bus 2 short");
    fly(5.0, &wt);
    say("DC BUS 1 then DC BUS 2 short in cruise", &wt);
    lanes_say("both DC buses lost");
    /* lane C alone, from the essential bus, on the battery */
    UT_EQ(engaged_lanes(), 1);
    UT_ASSERT(W.lane[2].relay && !W.lane[0].powered && !W.lane[1].powered);
    UT_ASSERT(!elec_gen_online(&W.elec, EL_GEN_1) && !elec_gen_online(&W.elec, EL_GEN_2));
    UT_ASSERT(W.elec.v[EL_BUS_ESS] > 23.5 && W.elec.bat_a > 15.0);
    UT_EQ(tlm(2)->fcs.law, LAW_NORMAL);
    UT_ASSERT(has_cas(2, CAS_BATT_ONLY) && has_cas(2, CAS_BUS1_OFF) && has_cas(2, CAS_BUS2_OFF));
    UT_ASSERT(has_cas(2, CAS_GEN1_DISCON) && has_cas(2, CAS_GEN2_DISCON));
    UT_ASSERT(has_cas(2, CAS_LANE_A) && has_cas(2, CAS_LANE_B) && has_cas(2, CAS_POWER));
    UT_ASSERT(W.annunc.master_warning && W.annunc.master_caution);
    UT_ASSERT(tlm(2)->health.elec.endurance_min > 60.0f);
    UT_ASSERT(elec_powered(&W.elec, EL_C_PFD) && elec_powered(&W.elec, EL_C_CAS) && elec_powered(&W.elec, EL_C_STBY));
    /* it still flies: a 30 deg heading change on the single lane, then level */
    W.ck.lat = 0.4;
    fly(4.0, &wt);
    W.ck.lat = 0.0;
    fly(20.0, &wt);
    if (!ut_listing()) {
        printf("    one lane on the battery: endurance %.0f min at %.0f A; height kept within %.1f m, speed %.1f -> %.1f m/s, "
               "heading changed by %.0f deg\n", (double)tlm(2)->health.elec.endurance_min, W.elec.bat_a, wt.max_alt, spd0,
               hypot(W.heli.vel_ned[0], W.heli.vel_ned[1]), fabs(W.heli.psi - hdg0) * R2D);
    }
    UT_ASSERT(!wt.crashed);
    UT_EQ(engaged_lanes(), 1);
    UT_ASSERT(wt.max_alt < 10.0);
    UT_NEAR(hypot(W.heli.vel_ned[0], W.heli.vel_ned[1]), spd0, 3.0);
    UT_ASSERT(fabs(W.heli.psi - hdg0) * R2D > 5.0);
    UT_ASSERT(fabs(W.heli.phi) * R2D < 3.0 && fabs(W.heli.theta) * R2D < 6.0);
}

/* @verifies HLR-FCS-273 HLR-FCS-018 */
static void s_rejoin_limit(void)
{
    watch_t before, after;
    unsigned k;
    boot(HELI_RESET_HOVER);
    /* three losses of DC BUS 1: lane A rejoins by itself each time */
    for (k = 1u; k <= PWR_REJOIN_MAX; k++) {
        cmd("fault elec interrupt 1 400");
        fly(0.3, NULL);
        UT_ASSERT(!W.lane[0].relay);
        (void)rejoin(0, 10.0, &before, &after);
        UT_EQ(engaged_lanes(), 3);
        UT_EQ(W.lane[1].fcs.p0.pwr.rejoins[0], k);
    }
    fly(1.0, NULL);
    UT_ASSERT(fault_on(1, FLT_PWR_REJOIN_LIMIT, 0) && fault_on(2, FLT_PWR_REJOIN_LIMIT, 0));
    UT_ASSERT(!fault_on(1, FLT_PWR_REJOIN_LIMIT, 1));
    /* the fourth: its announcement is no longer taken, the silent lane is voted failed */
    cmd("fault elec interrupt 1 400");
    fly(6.0, NULL);
    UT_ASSERT(W.lane[0].powered && !W.lane[0].relay);
    UT_ASSERT((W.lane[1].fcs.p0.voted_out & 1u) != 0u && !fcs_pwr_away(&W.lane[1].fcs.p0.pwr, 0u));
    UT_EQ(tlm(0)->fcs.lane_state, LS_FAILED);
    UT_ASSERT(has_cas(1, CAS_LANE_A));
    /* the crew's FCC RESET takes it back */
    world_button(&W, HAL_BTN_FCC_RESET);
    fly(4.0, NULL);
    UT_EQ(engaged_lanes(), 3);
}

/* @verifies HLR-FCS-270 HLR-FCS-277 LLR-FCS-HLT-801 LLR-FCS-CAS-802 */
static void s_supply_low(void)
{
    watch_t wt;
    int l;
    boot(HELI_RESET_HOVER);
    cmd("fault elec battonly");
    cmd("elec soc 3"); /* below the knee of the discharge curve: about 19 V on the buses */
    watch_reset(&wt);
    fly(2.0, &wt);
    say("battery nearly empty", &wt);
    UT_EQ(engaged_lanes(), 3);
    UT_ASSERT(wt.min_v[EL_BUS_1] < 22.0 && wt.min_v[EL_BUS_1] > 16.5);
    for (l = 0; l < (int)HAL_LANES; l++) {
        UT_ASSERT(fault_on(l, FLT_POWER_LOW, 0) && fault_on(l, FLT_POWER_LOW, 1) && fault_on(l, FLT_POWER_LOW, 2));
        UT_ASSERT(has_cas(l, CAS_POWER) && has_cas(l, CAS_BATT_LOW));
        UT_ASSERT(tlm(l)->fcs.bus_lane[l] < 22.0f);
        UT_EQ(tlm(l)->fcs.pwr_state, FCS_PWR_OK); /* low, not interrupted */
    }
}

void suite_elec_scenarios(void);

void suite_elec_scenarios(void)
{
    static const ut_case_t cases[] = {
        { "elec: nominal flight, no alert, lanes on three buses", s_nominal },
        { "elec: generator failure, the other carries both buses", s_gen_fail },
        { "elec: DC BUS 1 short, lane A lost, the others ride through", s_bus1_short },
        { "elec: DC BUS 2 short, lane B lost, the others ride through", s_bus2_short },
        { "elec: essential bus short, lane C lost, the others ride through", s_ess_short },
        { "elec: battery bus short, no lane lost", s_batt_short },
        { "elec: battery only, endurance counts down to the end", s_battery_only },
        { "elec: power interrupts, ride-through, shutdown, restart and rejoin", s_interrupts },
        { "elec: worst combination, both DC buses lost, one lane on the battery", s_worst_combination },
        { "elec: a lane that keeps losing its power is voted failed after three rejoins", s_rejoin_limit },
        { "elec: lane supply low on a nearly empty battery", s_supply_low },
    };
    (void)ut_run("Electrical power scenarios", cases, UT_COUNT(cases));
}
