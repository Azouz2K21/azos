/**
 * @file test_elec.c
 * @brief Unit tests of the electrical power system: the simulator model (sim/elec.c: network,
 *        protection, battery, hold-up, the feed table under every single failure and every pair
 *        of failures, commands), the HAL read of the electrical data, and the flight software
 *        (apps/fcs/src/fcs_power.c: ride-through, shutdown, lanes away and rejoin;
 *        apps/fcs/src/fcs_elec.c: monitors, endurance, alerts and telemetry).
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "commands.h"
#include "elec.h"
#include "fcs_elec.h"
#include "fcs_internal.h"
#include "fcs_power.h"
#include "ut.h"
#include "world.h"

#define DT (1.0 / 1600.0)

/* ---- Simulator model -------------------------------------------------------------------------- */

static elec_t E;
static const double k_n1_fly[EL_GENS] = { 90.0, 90.0 };

/** What a run of the model showed. */
typedef struct {
    double min_v[EL_BUS_COUNT]; /**< Lowest voltage of each bus, V. */
    double low_s[EL_BUS_COUNT]; /**< Time each bus spent below ELEC_UV_V, s. */
    int max_solves;             /**< Most solutions of the network in a step. */
} run_t;

static void run(double s, run_t *r)
{
    long k, n = (long)(s / DT + 0.5);
    int b;
    if (r != NULL) {
        memset(r, 0, sizeof(*r));
        for (b = 0; b < EL_BUS_COUNT; b++) r->min_v[b] = 1.0e9;
    }
    for (k = 0; k < n; k++) {
        elec_step(&E, k_n1_fly, false, DT);
        if (r != NULL) {
            for (b = 0; b < EL_BUS_COUNT; b++) {
                if (E.v[b] < r->min_v[b]) r->min_v[b] = E.v[b];
                if (E.v[b] < ELEC_UV_V) r->low_s[b] += DT;
            }
            if (E.solves > r->max_solves) r->max_solves = E.solves;
        }
    }
}

static void start_flight(void)
{
    elec_init(&E);
    elec_start(&E, true);
    run(1.0, NULL);
}

static int lanes_powered(void)
{
    int l, n = 0;
    for (l = 0; l < (int)HAL_LANES; l++) n += elec_powered(&E, (uint8_t)l) ? 1 : 0;
    return n;
}

static double loads_total(void)
{
    int b;
    double a = 0.0;
    for (b = 0; b < EL_BUS_COUNT; b++) a += E.load_a[b];
    return a;
}

/* @verifies HLR-HAL-080 */
static void t_model_nominal(void)
{
    run_t r;
    int c;
    start_flight();
    run(5.0, &r);
    UT_ASSERT(elec_gen_online(&E, EL_GEN_1) && elec_gen_online(&E, EL_GEN_2));
    UT_NEAR(E.gen_a[EL_GEN_1], E.gen_a[EL_GEN_2], 1.0); /* the paralleled generators share the load */
    UT_ASSERT(E.gen_a[EL_GEN_1] > 50.0 && E.gen_a[EL_GEN_1] < ELEC_GEN_I_RATED);
    UT_ASSERT(r.min_v[EL_BUS_1] > 27.5 && r.min_v[EL_BUS_2] > 27.5 && r.min_v[EL_BUS_BATT] > 27.5);
    UT_NEAR(E.v[EL_BUS_ESS], E.v[EL_BUS_1] - ELEC_V_DIODE, 0.2); /* behind the feeder diodes */
    UT_ASSERT(E.bat_a <= 0.0 && E.bat_a >= -ELEC_BAT_CHARGE_MAX_A); /* charging, within the limit */
    /* Kirchhoff: what the sources deliver is what the loads and the battery take */
    UT_NEAR(E.gen_a[EL_GEN_1] + E.gen_a[EL_GEN_2] + E.bat_a + E.epu_a, loads_total(), 0.05);
    UT_NEAR(E.feed_a[EL_FEED_1] + E.feed_a[EL_FEED_2] + E.feed_a[EL_FEED_BATT], E.load_a[EL_BUS_ESS], 0.05);
    UT_ASSERT(E.k_on[EL_K_SBC1] && E.k_on[EL_K_SBC2] && !E.k_on[EL_K_EPU]);
    for (c = 0; c < EL_C_COUNT; c++) UT_ASSERT(elec_powered(&E, (uint8_t)c));
    UT_ASSERT(r.max_solves <= 3);
    UT_ASSERT(elec_endurance_min(&E) < 0.0);
    UT_EQ(elec_status(&E), HAL_ELEC_ST_GEN1 | HAL_ELEC_ST_GEN2 | HAL_ELEC_ST_BAT | HAL_ELEC_ST_TIE1 | HAL_ELEC_ST_TIE2 |
                               HAL_ELEC_ST_SHED1 | HAL_ELEC_ST_SHED2);
    UT_EQ(elec_injected(&E, -1, NULL, 0u), 0);
}

/* @verifies HLR-HAL-080 */
static void t_model_ground(void)
{
    static const double n1_off[EL_GENS] = { 0.0, 0.0 };
    static const double n1_idle[EL_GENS] = { 70.0, 0.0 };
    long k;
    elec_init(&E);
    elec_start(&E, false);
    for (k = 0; k < 1600; k++) elec_step(&E, n1_off, true, DT);
    /* engines off on the ground: external power feeds everything and charges the battery */
    UT_ASSERT(E.k_on[EL_K_EPU] && E.epu_a > 50.0 && E.bat_a <= 0.0);
    UT_ASSERT(!elec_gen_online(&E, EL_GEN_1) && !elec_gen_online(&E, EL_GEN_2));
    UT_ASSERT(E.v[EL_BUS_1] > 27.0 && E.v[EL_BUS_ESS] > 26.5);
    UT_ASSERT((elec_status(&E) & HAL_ELEC_ST_EPU) != 0u);
    UT_EQ(lanes_powered(), 3);
    /* engine 1 started: its generator comes on line above ELEC_GEN_CUTIN_N1, external power leaves */
    for (k = 0; k < 1600; k++) elec_step(&E, n1_idle, true, DT);
    UT_ASSERT(elec_gen_online(&E, EL_GEN_1) && !elec_gen_online(&E, EL_GEN_2));
    UT_ASSERT(!E.k_on[EL_K_EPU] && !E.sw_epu);
    UT_ASSERT(E.v[EL_BUS_2] > 27.0); /* through the bus ties */
    /* battery alone on the ground: every bus but the shed buses */
    elec_start(&E, false);
    E.sw_epu = false;
    for (k = 0; k < 1600; k++) elec_step(&E, n1_off, true, DT);
    UT_ASSERT(E.bat_a > 50.0 && !E.k_on[EL_K_SBC1] && !E.k_on[EL_K_SBC2]);
    UT_ASSERT(E.v[EL_BUS_1] > 23.0 && E.v[EL_BUS_1] < 25.0);
    UT_EQ(lanes_powered(), 3);
}

/* @verifies HLR-HAL-080 */
static void t_model_gen_failure(void)
{
    run_t r;
    start_flight();
    E.f_gen[EL_GEN_1] = true;
    run(2.0, &r);
    UT_ASSERT(!elec_gen_online(&E, EL_GEN_1) && !E.k_on[EL_K_GC1] && !E.k_trip[EL_K_GC1]);
    UT_ASSERT(E.gen_a[EL_GEN_2] > 100.0 && E.gen_a[EL_GEN_2] < ELEC_GEN_I_RATED); /* one generator carries all */
    UT_ASSERT(r.min_v[EL_BUS_1] > 26.5 && r.min_v[EL_BUS_ESS] > 26.0);
    UT_ASSERT(E.k_on[EL_K_SBC1] && E.k_on[EL_K_SBC2]);
    UT_EQ(lanes_powered(), 3);
    /* the second one too: the battery alone, shed buses dropped */
    E.f_gen[EL_GEN_2] = true;
    run(2.0, &r);
    UT_ASSERT(E.bat_a > 50.0 && E.bat_a < 90.0);
    UT_ASSERT(!E.k_on[EL_K_SBC1] && !E.k_on[EL_K_SBC2]);
    UT_ASSERT(r.min_v[EL_BUS_1] > 22.5 && r.min_v[EL_BUS_ESS] > 22.5);
    UT_EQ(lanes_powered(), 3);
    UT_ASSERT(elec_endurance_min(&E) > 20.0 && elec_endurance_min(&E) < 45.0);
    UT_EQ(elec_status(&E), HAL_ELEC_ST_BAT | HAL_ELEC_ST_TIE1 | HAL_ELEC_ST_TIE2);
    /* SHED BUS to EMERG gives the shed buses back */
    E.sw_shed_emer = true;
    run(0.5, NULL);
    UT_ASSERT(E.k_on[EL_K_SBC1] && E.k_on[EL_K_SBC2] && E.bat_a > 100.0);
}

/* @verifies HLR-FCS-271 */
static void t_model_bus_shorts(void)
{
    run_t r;
    /* DC BUS 1: its tie trips first, then its generator; the others are back in 30 ms */
    start_flight();
    E.f_short[EL_BUS_1] = true;
    run(1.0, &r);
    UT_ASSERT(E.k_trip[EL_K_BTC1] && E.k_trip[EL_K_GC1]);
    UT_ASSERT(!E.k_trip[EL_K_BTC2] && !E.k_trip[EL_K_GC2] && !E.k_trip[EL_K_BC] && !E.k_trip[EL_K_EF2] && !E.k_trip[EL_K_EBC]);
    UT_ASSERT(E.v[EL_BUS_1] < 1.0 && E.v[EL_BUS_2] > 27.0 && E.v[EL_BUS_BATT] > 27.0 && E.v[EL_BUS_ESS] > 26.5);
    UT_ASSERT(r.low_s[EL_BUS_2] > 0.020 && r.low_s[EL_BUS_2] < 0.040);
    UT_NEAR(r.low_s[EL_BUS_ESS], r.low_s[EL_BUS_2], 0.002);
    UT_ASSERT(!elec_powered(&E, EL_C_LANE_A) && elec_powered(&E, EL_C_LANE_B) && elec_powered(&E, EL_C_LANE_C));
    UT_ASSERT(!elec_powered(&E, EL_C_ENG) && elec_powered(&E, EL_C_PFD) && elec_powered(&E, EL_C_ND));
    UT_ASSERT((elec_status(&E) & HAL_ELEC_ST_TRIP) != 0u && (elec_status(&E) & HAL_ELEC_ST_GEN1) == 0u);
    UT_ASSERT(r.max_solves <= ELEC_SOLVE_ITERS);
    if (!ut_listing()) printf("    DC BUS 1 short: the other buses below %.0f V for %.0f ms\n", ELEC_UV_V, r.low_s[EL_BUS_2] * 1000.0);
    /* the fault repaired and the protection reset: everything comes back */
    E.f_short[EL_BUS_1] = false;
    elec_reset(&E);
    run(1.0, NULL);
    UT_ASSERT(elec_gen_online(&E, EL_GEN_1) && E.v[EL_BUS_1] > 27.0 && elec_powered(&E, EL_C_LANE_A));
    /* essential bus: its three feeders trip; DC BUS 1 and 2 are back in 30 ms */
    start_flight();
    E.f_short[EL_BUS_ESS] = true;
    run(1.0, &r);
    UT_ASSERT(E.k_trip[EL_K_EF1] && E.k_trip[EL_K_EF2] && E.k_trip[EL_K_EBC]);
    UT_ASSERT(!E.k_trip[EL_K_BTC1] && !E.k_trip[EL_K_BTC2] && !E.k_trip[EL_K_GC1] && !E.k_trip[EL_K_GC2] && !E.k_trip[EL_K_BC]);
    UT_ASSERT(E.v[EL_BUS_ESS] < 1.0 && E.v[EL_BUS_1] > 27.0 && E.v[EL_BUS_2] > 27.0);
    UT_ASSERT(r.low_s[EL_BUS_1] > 0.020 && r.low_s[EL_BUS_1] < 0.040 && r.low_s[EL_BUS_2] < 0.040);
    UT_ASSERT(elec_powered(&E, EL_C_LANE_A) && elec_powered(&E, EL_C_LANE_B) && !elec_powered(&E, EL_C_LANE_C));
    UT_ASSERT(!elec_powered(&E, EL_C_PFD) && !elec_powered(&E, EL_C_CAS) && elec_powered(&E, EL_C_ND) && elec_powered(&E, EL_C_ENG));
    /* battery bus: neither tie sees more than a generator's limit, so the second stage separates
       the system after 50 ms; the battery contactor trips; the essential bus stays on its diodes */
    start_flight();
    E.f_short[EL_BUS_BATT] = true;
    run(1.0, &r);
    UT_ASSERT(E.k_trip[EL_K_BTC1] && E.k_trip[EL_K_BTC2] && E.k_trip[EL_K_BC]);
    UT_ASSERT(!E.k_trip[EL_K_GC1] && !E.k_trip[EL_K_GC2] && !E.k_trip[EL_K_EF1] && !E.k_trip[EL_K_EF2]);
    UT_ASSERT(E.v[EL_BUS_1] > 27.0 && E.v[EL_BUS_2] > 27.0 && E.v[EL_BUS_ESS] > 26.5 && E.v[EL_BUS_BATT] < 1.0);
    UT_ASSERT(r.low_s[EL_BUS_1] > 0.050 && r.low_s[EL_BUS_1] < 0.075);
    UT_EQ(lanes_powered(), 3);
    UT_ASSERT(!elec_powered(&E, EL_C_STBY));
    if (!ut_listing()) printf("    BATT BUS short: DC BUS 1 and 2 below %.0f V for %.0f ms\n", ELEC_UV_V, r.low_s[EL_BUS_1] * 1000.0);
}

/* @verifies HLR-FCS-276 */
static void t_model_battery(void)
{
    double soc0, amps;
    UT_NEAR(elec_bat_ocv(1.0), ELEC_BAT_V_FULL, 1e-9);
    UT_NEAR(elec_bat_ocv(ELEC_BAT_SOC_KNEE), ELEC_BAT_V_KNEE, 1e-9);
    UT_NEAR(elec_bat_ocv(0.0), ELEC_BAT_V_EMPTY, 1e-9);
    UT_NEAR(elec_bat_ocv(0.55), 0.5 * (ELEC_BAT_V_FULL + ELEC_BAT_V_KNEE), 1e-9);
    UT_NEAR(elec_bat_ocv(2.0), ELEC_BAT_V_FULL, 1e-9);
    UT_NEAR(elec_bat_ocv(-1.0), ELEC_BAT_V_EMPTY, 1e-9);
    /* discharge: the charge falls by current x time; the endurance is the charge above the knee */
    start_flight();
    E.f_gen[EL_GEN_1] = E.f_gen[EL_GEN_2] = true;
    run(1.0, NULL);
    soc0 = E.soc;
    amps = E.bat_a;
    run(36.0, NULL); /* 0.01 h */
    UT_NEAR(soc0 - E.soc, amps * 0.01 / ELEC_BAT_CAP_AH, 2.0e-5);
    UT_NEAR(elec_endurance_min(&E), (E.soc - ELEC_BAT_SOC_KNEE) * ELEC_BAT_CAP_AH / E.bat_a * 60.0, 1e-6);
    /* at the knee the endurance is 0 and the voltage is still above the lanes' minimum */
    E.soc = ELEC_BAT_SOC_KNEE;
    run(0.1, NULL);
    UT_NEAR(elec_endurance_min(&E), 0.0, 0.05);
    UT_ASSERT(E.v[EL_BUS_1] > ELEC_PSU_MIN_V + 4.0);
    /* empty: nothing is delivered, and every consumer stops when its hold-up has run out */
    E.soc = 1.0e-5;
    run(1.0, NULL);
    UT_ASSERT(E.soc == 0.0 && E.bat_a == 0.0 && E.v[EL_BUS_BATT] < 0.01);
    UT_EQ(lanes_powered(), 0);
    /* a generator back: the battery takes charge again, limited, with ELEC_BAT_CHARGE_EFF */
    E.f_gen[EL_GEN_1] = false;
    run(1.0, NULL);
    UT_NEAR(E.bat_a, -ELEC_BAT_CHARGE_MAX_A, 1e-6);
    soc0 = E.soc;
    run(36.0, NULL);
    UT_NEAR(E.soc - soc0, ELEC_BAT_CHARGE_EFF * ELEC_BAT_CHARGE_MAX_A * 0.01 / ELEC_BAT_CAP_AH, 2.0e-5);
    UT_EQ(lanes_powered(), 3);
    /* nearly full: the charging current tapers to nothing */
    E.soc = 1.0 - 0.5 * ELEC_BAT_TAPER;
    run(0.1, NULL);
    UT_NEAR(E.bat_a, -0.5 * ELEC_BAT_CHARGE_MAX_A, 0.5);
    E.soc = 1.0;
    run(0.1, NULL);
    UT_NEAR(E.bat_a, 0.0, 1e-6);
    /* a failed battery is not there */
    E.f_bat = true;
    run(0.1, NULL);
    UT_ASSERT(E.bat_a == 0.0 && (elec_status(&E) & HAL_ELEC_ST_BAT) == 0u);
}

/* @verifies HLR-FCS-271 HLR-FCS-272 */
static void t_model_holdup(void)
{
    double t;
    start_flight();
    /* 150 ms without DC BUS 1: lane A stays up on its hold-up energy; the display does not */
    E.intr_s[EL_BUS_1] = 0.150;
    run(0.149, NULL);
    UT_ASSERT(E.v[EL_BUS_1] < 0.01 && elec_volts(&E, EL_C_LANE_A) < 0.01);
    UT_ASSERT(elec_powered(&E, EL_C_LANE_A) && !elec_powered(&E, EL_C_ENG));
    UT_ASSERT(E.v[EL_BUS_2] > 27.0 && E.v[EL_BUS_ESS] > 26.5); /* the other buses do not see it */
    run(0.1, NULL);
    UT_ASSERT(E.v[EL_BUS_1] > 27.0 && elec_powered(&E, EL_C_LANE_A) && elec_powered(&E, EL_C_ENG));
    UT_ASSERT(!E.k_trip[EL_K_GC1] && !E.k_trip[EL_K_BTC1]);
    /* the reservoir is not full yet: a second interrupt of 150 ms at once is too long */
    E.intr_s[EL_BUS_1] = 0.150;
    run(0.149, NULL);
    UT_ASSERT(!elec_powered(&E, EL_C_LANE_A));
    run(2.0, NULL);
    UT_ASSERT(elec_powered(&E, EL_C_LANE_A));
    /* 1 s: lane A stops ELEC_FCC_HOLDUP_S after the loss and starts ELEC_PSU_START_S after the return */
    E.intr_s[EL_BUS_1] = 1.0;
    for (t = 0.0; t < 0.5 && elec_powered(&E, EL_C_LANE_A); t += DT) elec_step(&E, k_n1_fly, false, DT);
    UT_NEAR(t, ELEC_FCC_HOLDUP_S, 2.0 * DT);
    run(1.0 - t, NULL);
    for (t = 0.0; t < 0.5 && !elec_powered(&E, EL_C_LANE_A); t += DT) elec_step(&E, k_n1_fly, false, DT);
    UT_NEAR(t, ELEC_PSU_START_S, 3.0 * DT);
    UT_EQ(lanes_powered(), 3);
}

/** The failures of the feed table analysis. */
enum { F_GEN1 = 0, F_GEN2, F_BUS1, F_BUS2, F_BATT_BUS, F_ESS, F_BATTERY, F_TIE1, F_TIE2, F_COUNT };
static const char *const k_fail_names[F_COUNT] = { "GEN 1", "GEN 2", "DC BUS 1 short", "DC BUS 2 short", "BATT BUS short",
                                                   "ESS BUS short", "battery", "bus tie 1 open", "bus tie 2 open" };

static void inject(int f)
{
    switch (f) {
    case F_GEN1: E.f_gen[EL_GEN_1] = true; break;
    case F_GEN2: E.f_gen[EL_GEN_2] = true; break;
    case F_BUS1: E.f_short[EL_BUS_1] = true; break;
    case F_BUS2: E.f_short[EL_BUS_2] = true; break;
    case F_BATT_BUS: E.f_short[EL_BUS_BATT] = true; break;
    case F_ESS: E.f_short[EL_BUS_ESS] = true; break;
    case F_BATTERY: E.f_bat = true; break;
    case F_TIE1: E.f_tie_open[EL_GEN_1] = true; break;
    default: E.f_tie_open[EL_GEN_2] = true; break;
    }
}

/* @verifies HLR-FCS-270 */
static void t_feed_table(void)
{
    int f, g, worst = 3, n_worst = 0;
    /* the three lanes are on three different buses, and so are the displays the crew needs */
    UT_EQ(elec_consumers[EL_C_LANE_A].bus, EL_BUS_1);
    UT_EQ(elec_consumers[EL_C_LANE_B].bus, EL_BUS_2);
    UT_EQ(elec_consumers[EL_C_LANE_C].bus, EL_BUS_ESS);
    UT_EQ(elec_consumers[EL_C_PFD].bus, EL_BUS_ESS);
    UT_EQ(elec_consumers[EL_C_CAS].bus, EL_BUS_ESS);
    UT_EQ(elec_consumers[EL_C_ENG].bus, EL_BUS_1);
    UT_EQ(elec_consumers[EL_C_ND].bus, EL_BUS_2);
    UT_EQ(elec_consumers[EL_C_STBY].bus, EL_BUS_BATT);
    for (f = 0; f < (int)HAL_LANES; f++) UT_NEAR(elec_consumers[f].holdup_s, ELEC_FCC_HOLDUP_S, 1e-12);
    /* no single failure removes more than one lane */
    for (f = 0; f < F_COUNT; f++) {
        int n;
        start_flight();
        inject(f);
        run(2.0, NULL);
        n = lanes_powered();
        if (!ut_listing()) printf("    %-15s: %d lane(s) powered%s\n", k_fail_names[f], n, elec_powered(&E, EL_C_PFD) ? "" : ", PFD off");
        UT_ASSERT(n >= 2);
        UT_ASSERT(elec_powered(&E, EL_C_PFD) || elec_powered(&E, EL_C_STBY)); /* an attitude display is left */
    }
    /* no pair of failures removes every lane */
    for (f = 0; f < F_COUNT; f++) {
        for (g = f + 1; g < F_COUNT; g++) {
            int n;
            start_flight();
            inject(f);
            inject(g);
            run(2.0, NULL);
            n = lanes_powered();
            UT_ASSERT(n >= 1);
            if (n < worst) {
                worst = n;
                n_worst = 0;
            }
            if (n == worst) {
                n_worst++;
                if (!ut_listing() && n == 1) printf("    %s + %s: 1 lane powered\n", k_fail_names[f], k_fail_names[g]);
            }
        }
    }
    UT_EQ(worst, 1);
    UT_EQ(n_worst, 3); /* DC BUS 1 + DC BUS 2, DC BUS 1 + ESS BUS, DC BUS 2 + ESS BUS */
    /* the worst one for the sources: both DC buses shorted, lane C alone on the battery */
    start_flight();
    inject(F_BUS1);
    inject(F_BUS2);
    run(2.0, NULL);
    UT_ASSERT(elec_powered(&E, EL_C_LANE_C) && !elec_gen_online(&E, EL_GEN_1) && !elec_gen_online(&E, EL_GEN_2));
    UT_ASSERT(E.bat_a > 15.0 && E.v[EL_BUS_ESS] > 23.5 && elec_endurance_min(&E) > 60.0);
}

/* ---- Commands and HAL -------------------------------------------------------------------------- */

static world_t W;

static void wrun(double s)
{
    long n = (long)(s * WORLD_STEPS_PER_S + 0.5);
    while (n-- > 0) world_step(&W);
}

/* @verifies HLR-HAL-080 HLR-HAL-081 LLR-HAL-ELEC-001 LLR-HAL-ELEC-002 LLR-HAL-ELEC-003 */
static void t_commands_and_hal(void)
{
    static const char *const bad[] = {
        "elec", "elec sw", "elec sw bat", "elec sw bat maybe", "elec sw nosuch on", "elec sw shed on", "elec soc", "elec soc 101",
        "elec soc -1", "elec reset now", "fault elec", "fault elec gen 3 fail", "fault elec gen 1 break", "fault elec bus 9 short",
        "fault elec bus 1 open", "fault elec batt", "fault elec batt maybe", "fault elec tie 1 short", "fault elec interrupt 1 0",
        "fault elec interrupt 1 70000", "fault elec interrupt x 100", "fault elec nosuch 1 fail",
    };
    hal_elec_t d;
    hal_power_t pw;
    const hal_t *hal;
    hal_sitl_io_t *io;
    char text[64];
    unsigned i;
    world_init(&W, "");
    world_reset(&W, HELI_RESET_HOVER);
    wrun(3.0);
    hal = &W.lane[0].hal;
    io = &W.lane[0].io;
    for (i = 0; i < UT_COUNT(bad); i++) {
        if (sim_command(&W, bad[i])) {
            ut_note_int(bad[i], 1, 0);
            UT_ASSERT(false);
        }
    }
    /* the electrical data reach the lane over CAN-B with their scaling */
    UT_EQ(hal->ops->elec_read(hal->ctx, NULL), HAL_E_PARAM);
    UT_EQ(hal_sitl_fault_count(&io->drv, BP_FLT_NULL_ELEC), 1u);
    memset(&d, 0, sizeof(d));
    UT_EQ(hal->ops->elec_read(hal->ctx, &d), HAL_OK);
    UT_NEAR(d.bus_volts[HAL_ELEC_BUS1], W.elec.v[EL_BUS_1], 0.03);
    UT_NEAR(d.bus_volts[HAL_ELEC_BUS2], W.elec.v[EL_BUS_2], 0.03);
    UT_NEAR(d.bus_volts[HAL_ELEC_ESS], W.elec.v[EL_BUS_ESS], 0.03);
    UT_NEAR(d.gen_amps[0], W.elec.gen_a[EL_GEN_1], 0.6);
    UT_NEAR(d.gen_amps[1], W.elec.gen_a[EL_GEN_2], 0.6);
    UT_NEAR(d.bat_amps, W.elec.bat_a, 0.6);
    UT_NEAR(d.bat_volts, W.elec.v[EL_BUS_BATT], 0.03);
    UT_NEAR(d.bat_soc, W.elec.soc * 100.0, 0.05);
    UT_EQ(d.status, elec_status(&W.elec));
    /* the lane's own supply voltage is its bus's: lane A DC BUS 1, lane C the essential bus */
    UT_EQ(hal->ops->power_read(hal->ctx, &pw), HAL_OK);
    UT_NEAR(pw.bus_volts, W.elec.v[EL_BUS_1], 0.5);
    UT_EQ(W.lane[2].hal.ops->power_read(W.lane[2].hal.ctx, &pw), HAL_OK);
    UT_NEAR(pw.bus_volts, W.elec.v[EL_BUS_ESS], 0.5);
    /* switches */
    UT_ASSERT(sim_command(&W, "elec sw gen1 off"));
    wrun(0.5);
    UT_ASSERT(!elec_gen_online(&W.elec, EL_GEN_1) && elec_gen_online(&W.elec, EL_GEN_2));
    UT_ASSERT(sim_command(&W, "elec sw gen1 on"));
    UT_ASSERT(sim_command(&W, "elec sw tie1 off"));
    wrun(0.5);
    UT_ASSERT(elec_gen_online(&W.elec, EL_GEN_1) && !W.elec.k_on[EL_K_BTC1] && W.elec.tie_a[EL_GEN_1] == 0.0);
    UT_ASSERT(sim_command(&W, "elec sw tie1 norm"));
    UT_ASSERT(sim_command(&W, "elec sw bat off"));
    wrun(0.5);
    UT_ASSERT(!W.elec.k_on[EL_K_BC] && W.elec.bat_a == 0.0 && W.elec.v[EL_BUS_BATT] > 27.0);
    UT_ASSERT(sim_command(&W, "elec sw bat on"));
    UT_ASSERT(sim_command(&W, "elec sw shed emer") && W.elec.sw_shed_emer);
    UT_ASSERT(sim_command(&W, "elec sw shed norm") && !W.elec.sw_shed_emer);
    UT_ASSERT(!sim_command(&W, "elec sw epu on")); /* not in flight */
    UT_ASSERT(sim_command(&W, "elec soc 50"));
    UT_NEAR(W.elec.soc, 0.5, 1e-9);
    /* failures, their names in the list of injected failures, and their removal */
    UT_ASSERT(sim_command(&W, "fault elec gen 2 fail") && W.elec.f_gen[EL_GEN_2]);
    UT_ASSERT(sim_command(&W, "fault elec tie 1 open") && W.elec.f_tie_open[EL_GEN_1]);
    UT_ASSERT(sim_command(&W, "fault elec batt fail") && W.elec.f_bat);
    UT_ASSERT(sim_command(&W, "fault elec bus ess short") && W.elec.f_short[EL_BUS_ESS]);
    UT_ASSERT(sim_command(&W, "fault elec interrupt 2 250"));
    UT_NEAR(W.elec.intr_s[EL_BUS_2], 0.25, 1e-9);
    UT_EQ(elec_injected(&W.elec, -1, NULL, 0u), 5);
    UT_EQ(elec_injected(&W.elec, 0, text, sizeof(text)), 5);
    UT_ASSERT(strcmp(text, "elec tie 1 open") == 0);
    (void)elec_injected(&W.elec, 4, text, sizeof(text));
    UT_ASSERT(strcmp(text, "elec batt fail") == 0);
    wrun(0.5);
    UT_ASSERT(W.elec.k_trip[EL_K_EF1]);
    UT_ASSERT(sim_command(&W, "elec reset") && !W.elec.k_trip[EL_K_EF1]);
    UT_ASSERT(sim_command(&W, "fault elec gen both fail") && W.elec.f_gen[EL_GEN_1] && W.elec.f_gen[EL_GEN_2]);
    UT_ASSERT(sim_command(&W, "fault elec gen both none") && !W.elec.f_gen[EL_GEN_1] && !W.elec.f_gen[EL_GEN_2]);
    UT_ASSERT(sim_command(&W, "fault elec battonly") && W.elec.f_gen[EL_GEN_1] && W.elec.f_gen[EL_GEN_2]);
    UT_ASSERT(sim_command(&W, "fault elec none"));
    UT_EQ(elec_injected(&W.elec, -1, NULL, 0u), 0);
    UT_ASSERT(sim_command(&W, "fault elec bus 1 short"));
    UT_ASSERT(sim_command(&W, "fault clear") && !W.elec.f_short[EL_BUS_1]);
    /* a new start removes the failures and recharges the battery */
    UT_ASSERT(sim_command(&W, "fault elec batt fail"));
    world_reset(&W, HELI_RESET_HOVER);
    UT_ASSERT(!W.elec.f_bat);
    UT_NEAR(W.elec.soc, ELEC_BAT_SOC_START, 1e-9);
}

/* ---- Flight software: lane power supply -------------------------------------------------------- */

/* @verifies LLR-FCS-PWR-001 LLR-FCS-PWR-002 LLR-FCS-PWR-003 LLR-FCS-PWR-004 HLR-FCS-271 HLR-FCS-272 */
static void t_pwr_step(void)
{
    fcs_pwr_t p;
    unsigned k;
    memset(&p, 0, sizeof(p));
    for (k = 0; k < 100u; k++) fcs_pwr_step(&p, 28.0f, true);
    UT_EQ(p.state, FCS_PWR_OK);
    UT_EQ(p.interrupts, 0);
    /* just above the threshold is not an interrupt; just below is */
    fcs_pwr_step(&p, PWR_INT_V, true);
    UT_EQ(p.state, FCS_PWR_OK);
    for (k = 0; k < 10u; k++) fcs_pwr_step(&p, PWR_INT_V - 0.01f, true);
    UT_EQ(p.state, FCS_PWR_INTERRUPT);
    UT_EQ(p.lost_frames, 10);
    UT_ASSERT(!fcs_pwr_down(&p));
    /* an invalid reading changes nothing */
    fcs_pwr_step(&p, 28.0f, false);
    fcs_pwr_step(&p, 0.0f, false);
    UT_EQ(p.state, FCS_PWR_INTERRUPT);
    UT_EQ(p.lost_frames, 10);
    /* back: ridden through, with its length */
    fcs_pwr_step(&p, 27.0f, true);
    UT_EQ(p.state, FCS_PWR_OK);
    UT_EQ(p.interrupts, 1);
    UT_EQ(p.last_frames, 10);
    UT_EQ(p.lost_frames, 0);
    /* one frame short of PWR_SHUTDOWN_MS: still riding through; the next frame: down */
    UT_EQ(PWR_SHUTDOWN_FRAMES, 24u); /* 150 ms of 6.25 ms frames */
    UT_ASSERT(PWR_SHUTDOWN_MS < PWR_HOLDUP_MS);
    for (k = 0; k < PWR_SHUTDOWN_FRAMES - 1u; k++) fcs_pwr_step(&p, 0.0f, true);
    UT_EQ(p.state, FCS_PWR_INTERRUPT);
    fcs_pwr_step(&p, 0.0f, true);
    UT_EQ(p.state, FCS_PWR_DOWN);
    UT_ASSERT(fcs_pwr_down(&p));
    for (k = 0; k < 70000u; k++) fcs_pwr_step(&p, 0.0f, true);
    UT_EQ(p.lost_frames, 65535); /* saturated */
    /* the supply back before the hold-up ended: OK again, not counted as ridden through */
    fcs_pwr_step(&p, 28.0f, true);
    UT_EQ(p.state, FCS_PWR_OK);
    UT_ASSERT(!fcs_pwr_down(&p));
    UT_EQ(p.interrupts, 1);
    UT_EQ(p.lost_frames, 0);
}

/* @verifies LLR-FCS-PWR-005 LLR-FCS-PWR-006 LLR-FCS-PWR-007 LLR-FCS-PWR-008 HLR-FCS-273 HLR-FCS-274 */
static void t_pwr_peer(void)
{
    fcs_pwr_t p;
    unsigned k;
    memset(&p, 0, sizeof(p));
    UT_ASSERT(!fcs_pwr_away(&p, 0u) && !fcs_pwr_away(&p, 1u) && !fcs_pwr_away(&p, 2u));
    /* only a fresh message that says OFF marks the lane away */
    fcs_pwr_peer(&p, 1u, false, (azos_u8)LS_OFF, false);
    fcs_pwr_peer(&p, 1u, true, (azos_u8)LS_FAILED, false);
    fcs_pwr_peer(&p, (azos_u8)HAL_LANES, true, (azos_u8)LS_OFF, false);
    UT_EQ(p.away, 0);
    fcs_pwr_peer(&p, 1u, true, (azos_u8)LS_OFF, false);
    UT_ASSERT(fcs_pwr_away(&p, 1u) && !fcs_pwr_away(&p, 0u) && !fcs_pwr_away(&p, 2u));
    UT_ASSERT(!fcs_pwr_away(&p, (azos_u8)HAL_LANES));
    /* it stays away while silent, in PBIT, or in OPERATE but not yet engaged */
    fcs_pwr_peer(&p, 1u, false, (azos_u8)LS_OPERATE, true);
    fcs_pwr_peer(&p, 1u, true, (azos_u8)LS_PBIT, false);
    fcs_pwr_peer(&p, 1u, true, (azos_u8)LS_OPERATE, false);
    fcs_pwr_peer(&p, 1u, true, (azos_u8)LS_FAILED, true);
    UT_ASSERT(fcs_pwr_away(&p, 1u));
    UT_EQ(p.rejoins[1], 0);
    /* engaged in OPERATE: rejoined */
    fcs_pwr_peer(&p, 1u, true, (azos_u8)LS_OPERATE, true);
    UT_ASSERT(!fcs_pwr_away(&p, 1u));
    UT_EQ(p.rejoins[1], 1);
    fcs_pwr_peer(&p, 1u, true, (azos_u8)LS_OPERATE, true);
    UT_EQ(p.rejoins[1], 1);
    /* PWR_REJOIN_MAX rejoins are accepted; the next power-down is not an announcement any more */
    for (k = 1; k < PWR_REJOIN_MAX; k++) {
        fcs_pwr_peer(&p, 1u, true, (azos_u8)LS_OFF, false);
        UT_ASSERT(fcs_pwr_away(&p, 1u));
        fcs_pwr_peer(&p, 1u, true, (azos_u8)LS_OPERATE, true);
    }
    UT_EQ(p.rejoins[1], PWR_REJOIN_MAX);
    fcs_pwr_peer(&p, 1u, true, (azos_u8)LS_OFF, false);
    UT_ASSERT(!fcs_pwr_away(&p, 1u));
    /* the other lanes have their own count */
    fcs_pwr_peer(&p, 2u, true, (azos_u8)LS_OFF, false);
    UT_ASSERT(fcs_pwr_away(&p, 2u));
    UT_EQ(p.rejoins[2], 0);
}

/* ---- Flight software: electrical monitoring ---------------------------------------------------- */

static hal_elec_t healthy(void)
{
    hal_elec_t d;
    memset(&d, 0, sizeof(d));
    d.bus_volts[HAL_ELEC_BUS1] = 27.9f;
    d.bus_volts[HAL_ELEC_BUS2] = 27.9f;
    d.bus_volts[HAL_ELEC_ESS] = 27.4f;
    d.gen_amps[0] = d.gen_amps[1] = 70.0f;
    d.bat_amps = -8.0f;
    d.bat_volts = 27.8f;
    d.bat_soc = 95.0f;
    d.status = (azos_u16)(HAL_ELEC_ST_GEN1 | HAL_ELEC_ST_GEN2 | HAL_ELEC_ST_BAT | HAL_ELEC_ST_TIE1 | HAL_ELEC_ST_TIE2 |
                          HAL_ELEC_ST_SHED1 | HAL_ELEC_ST_SHED2);
    return d;
}

/* @verifies LLR-FCS-ELC-001 HLR-FCS-276 */
static void t_endurance(void)
{
    hal_elec_t d = healthy();
    UT_NEAR(fcs_elec_endurance(&d), ELC_ENDURANCE_MAX_MIN, 1e-3); /* charging */
    d.bat_amps = 68.0f;
    UT_NEAR(fcs_elec_endurance(&d), (0.85 * 40.0 / 68.0) * 60.0, 0.01); /* 30.0 min */
    d.bat_soc = 50.0f;
    UT_NEAR(fcs_elec_endurance(&d), (0.40 * 40.0 / 68.0) * 60.0, 0.01);
    d.bat_soc = ELC_SOC_RESERVE;
    UT_NEAR(fcs_elec_endurance(&d), 0.0, 1e-6);
    d.bat_soc = 3.0f;
    UT_NEAR(fcs_elec_endurance(&d), 0.0, 1e-6);
    d.bat_soc = 100.0f;
    d.bat_amps = ELC_BAT_DISCH_A; /* not above the threshold: not discharging */
    UT_NEAR(fcs_elec_endurance(&d), ELC_ENDURANCE_MAX_MIN, 1e-3);
    d.bat_amps = 2.1f; /* a very small current: limited to the largest figure */
    UT_NEAR(fcs_elec_endurance(&d), ELC_ENDURANCE_MAX_MIN, 1e-3);
}

/** Run the monitor n times on the same sample. */
static void mon(fcs_elec_t *e, const hal_elec_t *d, bool valid, bool run1, bool run2, bool airborne, unsigned n)
{
    azos_bool run[HAL_ENGINES];
    unsigned k;
    run[0] = run1;
    run[1] = run2;
    for (k = 0; k < n; k++) fcs_elec_monitor(e, d, valid, run, airborne);
}

static unsigned detections(const fcs_elec_t *e)
{
    unsigned m, bits = 0u;
    for (m = 0; m < (unsigned)ELC_M_COUNT; m++) bits |= e->det[m] ? (1u << m) : 0u;
    return bits;
}

/** One monitor: nothing one run before its persistence, itself alone at it, gone when the cause is. */
static void one_monitor(const hal_elec_t *bad, bool run1, bool run2, bool airborne, fcs_elec_mon_t m, unsigned limit,
                        unsigned also)
{
    fcs_elec_t e;
    hal_elec_t ok = healthy();
    memset(&e, 0, sizeof(e));
    mon(&e, &ok, true, true, true, true, 1000u);
    UT_EQ(detections(&e), 0u);
    mon(&e, bad, true, run1, run2, airborne, limit - 1u);
    UT_ASSERT(!e.det[m]);
    mon(&e, bad, true, run1, run2, airborne, 1u);
    UT_ASSERT(e.det[m]);
    mon(&e, bad, true, run1, run2, airborne, 1000u);
    UT_EQ(detections(&e), (1u << (unsigned)m) | also);
    mon(&e, &ok, true, true, true, true, 1u);
    UT_EQ(detections(&e), 0u);
}

/* @verifies LLR-FCS-ELC-002 LLR-FCS-ELC-003 LLR-FCS-ELC-004 LLR-FCS-ELC-005 HLR-FCS-275 HLR-FCS-276 */
static void t_monitors(void)
{
    fcs_elec_t e;
    hal_elec_t d = healthy();
    hal_elec_t ok = healthy();
    const unsigned gen_both = (1u << ELC_M_GEN1) | (1u << ELC_M_GEN2);
    UT_EQ(ELC_PERSIST_BUS, 40u); /* 0.5 s of 80 Hz runs */
    UT_EQ(ELC_PERSIST_GEN, 80u);
    UT_EQ(ELC_PERSIST_DISCH, 800u);
    /* generators: off line counts only while the engine runs */
    d.status = (azos_u16)(ok.status & ~(unsigned)HAL_ELEC_ST_GEN1);
    one_monitor(&d, true, true, true, ELC_M_GEN1, ELC_PERSIST_GEN, 0u);
    memset(&e, 0, sizeof(e));
    mon(&e, &d, true, false, true, false, 1000u);
    UT_EQ(detections(&e), 0u);
    d.status = (azos_u16)(ok.status & ~(unsigned)HAL_ELEC_ST_GEN2);
    one_monitor(&d, true, true, true, ELC_M_GEN2, ELC_PERSIST_GEN, 0u);
    /* buses */
    d = ok;
    d.bus_volts[HAL_ELEC_BUS1] = ELC_BUS_OFF_V - 0.1f;
    one_monitor(&d, true, true, true, ELC_M_BUS1, ELC_PERSIST_BUS, 0u);
    d.bus_volts[HAL_ELEC_BUS1] = ELC_BUS_OFF_V; /* at the threshold: not off */
    memset(&e, 0, sizeof(e));
    mon(&e, &d, true, true, true, true, 1000u);
    UT_EQ(detections(&e), 0u);
    d = ok;
    d.bus_volts[HAL_ELEC_BUS2] = 3.0f;
    one_monitor(&d, true, true, true, ELC_M_BUS2, ELC_PERSIST_BUS, 0u);
    d = ok;
    d.bus_volts[HAL_ELEC_ESS] = 0.0f;
    one_monitor(&d, true, true, true, ELC_M_ESS, ELC_PERSIST_BUS, 0u);
    /* battery off line, bus ties */
    d = ok;
    d.status = (azos_u16)(ok.status & ~(unsigned)HAL_ELEC_ST_BAT);
    d.bat_amps = 0.0f;
    one_monitor(&d, true, true, true, ELC_M_BATT_OFF, ELC_PERSIST_BATT, 0u);
    d = ok;
    d.status = (azos_u16)(ok.status & ~(unsigned)HAL_ELEC_ST_TIE1);
    one_monitor(&d, true, true, true, ELC_M_TIE1, ELC_PERSIST_BATT, 0u);
    d.status = (azos_u16)(ok.status & ~(unsigned)HAL_ELEC_ST_TIE2);
    one_monitor(&d, true, true, true, ELC_M_TIE2, ELC_PERSIST_BATT, 0u);
    /* battery discharging with a generator on line: 10 s */
    d = ok;
    d.bat_amps = 30.0f;
    one_monitor(&d, true, true, true, ELC_M_BATT_DISCH, ELC_PERSIST_DISCH, 0u);
    /* battery only: no generator, no external power, discharging, in flight or an engine running */
    d = ok;
    d.status = (azos_u16)(HAL_ELEC_ST_BAT | HAL_ELEC_ST_TIE1 | HAL_ELEC_ST_TIE2);
    d.bat_amps = 68.0f;
    one_monitor(&d, true, true, true, ELC_M_BATT_ONLY, ELC_PERSIST_BATT, gen_both);
    one_monitor(&d, false, false, true, ELC_M_BATT_ONLY, ELC_PERSIST_BATT, 0u); /* engines out in flight */
    memset(&e, 0, sizeof(e));
    mon(&e, &d, true, false, false, false, 1000u); /* on the ground with the engines off: normal */
    UT_EQ(detections(&e), 0u);
    UT_NEAR(e.endurance_min, 30.0, 0.01); /* the endurance is shown all the same */
    mon(&e, &ok, true, false, false, false, 1u);
    UT_NEAR(e.endurance_min, ELC_ENDURANCE_NONE, 1e-6);
    d.status = (azos_u16)(d.status | HAL_ELEC_ST_EPU); /* on external power the battery is not alone */
    memset(&e, 0, sizeof(e));
    mon(&e, &d, true, false, false, true, ELC_PERSIST_BATT + 10u);
    UT_ASSERT(!e.det[ELC_M_BATT_ONLY]);
    UT_NEAR(e.endurance_min, ELC_ENDURANCE_NONE, 1e-6);
    /* battery low: less than ELC_ENDURANCE_LOW_MIN left */
    d.status = (azos_u16)(HAL_ELEC_ST_BAT | HAL_ELEC_ST_TIE1 | HAL_ELEC_ST_TIE2);
    d.bat_soc = 10.0f + 68.0f * 4.9f / 60.0f / 40.0f * 100.0f; /* 4.9 min at 68 A */
    memset(&e, 0, sizeof(e));
    mon(&e, &d, true, false, false, true, ELC_PERSIST_BATT - 1u);
    UT_ASSERT(!e.det[ELC_M_BATT_LOW] && !e.det[ELC_M_BATT_ONLY]);
    mon(&e, &d, true, false, false, true, 1u);
    UT_ASSERT(e.det[ELC_M_BATT_LOW] && e.det[ELC_M_BATT_ONLY]);
    d.bat_soc = 10.0f + 68.0f * 5.1f / 60.0f / 40.0f * 100.0f; /* 5.1 min */
    mon(&e, &d, true, false, false, true, 1u);
    UT_ASSERT(!e.det[ELC_M_BATT_LOW] && e.det[ELC_M_BATT_ONLY]);
    /* data lost: confirmed after 1 s, and the other detections hold meanwhile */
    UT_ASSERT(e.ok);
    mon(&e, &ok, false, false, false, true, ELC_PERSIST_DATA - 1u);
    UT_ASSERT(!e.det[ELC_M_DATA] && e.det[ELC_M_BATT_ONLY] && !e.ok);
    UT_NEAR(e.d.bat_amps, 68.0, 1e-6); /* the last valid data are kept */
    mon(&e, &ok, false, false, false, true, 1u);
    UT_ASSERT(e.det[ELC_M_DATA] && e.det[ELC_M_BATT_ONLY]);
    mon(&e, &ok, true, true, true, true, 1u);
    UT_EQ(detections(&e), 0u);
    UT_ASSERT(e.ok);
}

/* @verifies LLR-FCS-ELC-009 LLR-FCS-ELC-010 LLR-FCS-CAS-801 HLR-FCS-277 HLR-FCS-278 */
static void t_alerts_and_telemetry(void)
{
    static const struct { fcs_elec_mon_t m; fcs_cas_t cas; const char *text; fcs_cas_level_t level; } map[] = {
        { ELC_M_GEN1, CAS_GEN1_DISCON, "GEN 1 DISCON", CAS_CAUTION }, { ELC_M_GEN2, CAS_GEN2_DISCON, "GEN 2 DISCON", CAS_CAUTION },
        { ELC_M_BUS1, CAS_BUS1_OFF, "DC BUS 1 OFF", CAS_CAUTION },     { ELC_M_BUS2, CAS_BUS2_OFF, "DC BUS 2 OFF", CAS_CAUTION },
        { ELC_M_ESS, CAS_ESS_OFF, "ESS BUS OFF", CAS_CAUTION },        { ELC_M_BATT_ONLY, CAS_BATT_ONLY, "BATT ONLY", CAS_WARNING },
        { ELC_M_BATT_LOW, CAS_BATT_LOW, "BATT LOW", CAS_WARNING },     { ELC_M_BATT_OFF, CAS_BATT_DISCON, "BATT DISCON", CAS_CAUTION },
        { ELC_M_BATT_DISCH, CAS_BATT_DISCH, "BATT DISCH", CAS_CAUTION }, { ELC_M_TIE1, CAS_BUS_TIE_OPEN, "BUS TIE OPEN", CAS_ADVISORY },
        { ELC_M_TIE2, CAS_BUS_TIE_OPEN, "BUS TIE OPEN", CAS_ADVISORY },
    };
    static fcs_p2_t p2;
    const fcs_cas_def_t *tab = fcs_cas_table();
    azos_bool cond[CAS_COUNT];
    fcs_elec_tlm_t t;
    unsigned i, c;
    for (i = 0; i < UT_COUNT(map); i++) {
        memset(&p2, 0, sizeof(p2));
        memset(cond, 0, sizeof(cond));
        p2.elec.det[map[i].m] = true;
        p2.elec.ok = true;
        p2.elec.endurance_min = 12.5f;
        p2.elec.d = healthy();
        fcs_elec_cas(&p2, cond);
        for (c = 0; c < (unsigned)CAS_COUNT; c++) UT_EQ(cond[c], c == (unsigned)map[i].cas);
        UT_ASSERT(strcmp(tab[map[i].cas].text, map[i].text) == 0);
        UT_EQ(tab[map[i].cas].level, map[i].level);
        memset(&t, 0xFF, sizeof(t));
        fcs_elec_tlm(&p2.elec, &t);
        UT_EQ(t.det, 1u << (unsigned)map[i].m);
        UT_EQ(t.ok, 1);
        UT_EQ(t.pad, 0);
        UT_NEAR(t.endurance_min, 12.5, 1e-6);
        UT_NEAR(t.d.bus_volts[HAL_ELEC_ESS], 27.4, 1e-5);
    }
    /* "data" has no alert of its own */
    memset(&p2, 0, sizeof(p2));
    memset(cond, 0, sizeof(cond));
    p2.elec.det[ELC_M_DATA] = true;
    fcs_elec_cas(&p2, cond);
    for (c = 0; c < (unsigned)CAS_COUNT; c++) UT_ASSERT(!cond[c]);
    fcs_elec_tlm(&p2.elec, &t);
    UT_EQ(t.det, 1u << (unsigned)ELC_M_DATA);
    UT_EQ(t.ok, 0);
}

void suite_elec(void);

void suite_elec(void)
{
    static const ut_case_t cases[] = {
        { "elec model: two generators share the load, battery charges", t_model_nominal },
        { "elec model: external power on the ground, first generator, battery alone", t_model_ground },
        { "elec model: generator failures, shed buses, SHED BUS EMERG", t_model_gen_failure },
        { "elec model: bus shorts isolated, the other buses back in 30 and 60 ms", t_model_bus_shorts },
        { "elec model: battery voltage, discharge, endurance, empty, charge", t_model_battery },
        { "elec model: hold-up of the lanes, start after the supply returns", t_model_holdup },
        { "elec feed table: one failure removes at most one lane, two never all", t_feed_table },
        { "elec commands, injected failures and the HAL electrical data", t_commands_and_hal },
        { "FCS power: ride-through, shutdown after 150 ms, supply back", t_pwr_step },
        { "FCS power: lanes away after an announced power-down, rejoin limit", t_pwr_peer },
        { "FCS elec: battery endurance", t_endurance },
        { "FCS elec: every monitor with its persistence", t_monitors },
        { "FCS elec: crew alerts and telemetry", t_alerts_and_telemetry },
    };
    (void)ut_run("Electrical power", cases, UT_COUNT(cases));
}
