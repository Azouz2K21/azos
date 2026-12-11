/**
 * @file test_drivetrain_scn.c
 * @brief Closed-loop tests of the drive-train, engine-oil and fuel failures: each failure is
 *        injected with the ground-station fault command into the simulator, the three lanes
 *        detect it from their own sensors, and the test checks the detection time, the crew
 *        alert, the fault code and the physical consequence. Slow physics (minutes) is preset
 *        in the model state to keep the runs short; its timing is tested in the unit tests.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "commands.h"
#include "drivetrain_params.h"
#include "fcs_drivetrain_params.h"
#include "fcs_health_params.h"
#include "fcs_internal.h"
#include "ut.h"
#include "world.h"

static world_t W;

/** Alerts of the drive train, engine oil and fuel (and SENSOR DEGRADED, which they may raise). */
static const fcs_cas_t k_dt_cas[] = {
    CAS_ENG1_OIL_PRESS, CAS_ENG2_OIL_PRESS, CAS_MGB_OIL_PRESS, CAS_MGB_OIL_TEMP, CAS_ENG1_OVSPD,
    CAS_ENG2_OVSPD, CAS_ENG1_OIL_TEMP, CAS_ENG2_OIL_TEMP, CAS_ENG1_CHIP, CAS_ENG2_CHIP, CAS_MGB_CHIP,
    CAS_TGB_CHIP, CAS_TGB_OIL_TEMP, CAS_FUEL_LOW, CAS_FUEL1_PRESS, CAS_FUEL2_PRESS, CAS_FUEL1_FILTER,
    CAS_FUEL2_FILTER, CAS_FUEL1_PUMP, CAS_FUEL2_PUMP, CAS_XFER_PUMP, CAS_FUEL_LEAK, CAS_VIBRATION,
    CAS_SENSOR_DEGRADED, CAS_ROTOR_BRAKE,
};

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
    world_init(&W, "");
    if (mode != HELI_RESET_GROUND) {
        world_reset(&W, mode);
    }
    run(2.0);
}

static bool cmd(const char *c)
{
    return sim_command(&W, c);
}

static bool lists_cas(const world_t *w, int lane, fcs_cas_t c)
{
    const msg_tlm_health_t *h = &w->lane[lane].tlm.health;
    int i;
    for (i = 0; i < h->n_cas && i < (int)FCS_CAS_MAX; i++) {
        if (h->cas[i] == (uint8_t)c) return true;
    }
    return false;
}

static bool has_cas(int lane, fcs_cas_t c)
{
    return lists_cas(&W, lane, c);
}

/**
 * The first drive-train, engine oil or fuel alert (SENSOR DEGRADED excepted, as other sensor
 * failures raise it too) listed by any lane of a world, or NULL; used by the scenario library
 * test to check that no scenario raises one unless it injects such a failure.
 */
const char *drivetrain_alert(const world_t *w);
const char *drivetrain_alert(const world_t *w)
{
    int i;
    unsigned k;
    for (i = 0; i < (int)HAL_LANES; i++) {
        for (k = 0; k < UT_COUNT(k_dt_cas); k++) {
            if (k_dt_cas[k] != CAS_SENSOR_DEGRADED && lists_cas(w, i, k_dt_cas[k])) {
                return fcs_cas_table()[k_dt_cas[k]].text;
            }
        }
    }
    return NULL;
}

/** The alert is listed by every lane. */
static bool all_cas(fcs_cas_t c)
{
    int i;
    for (i = 0; i < (int)HAL_LANES; i++) {
        if (!has_cas(i, c)) return false;
    }
    return true;
}

/** Any drive-train alert on any lane; prints the first one found. */
static bool any_dt_cas(const char *where)
{
    int i;
    unsigned k;
    for (i = 0; i < (int)HAL_LANES; i++) {
        for (k = 0; k < UT_COUNT(k_dt_cas); k++) {
            if (has_cas(i, k_dt_cas[k])) {
                printf("    %s: lane %c shows %s\n", where, 'A' + i, fcs_cas_table()[k_dt_cas[k]].text);
                return true;
            }
        }
    }
    return false;
}

/** The fault (code, detail) has been reported in lane 0 (it stays tracked once seen). */
static bool fault_seen(fcs_fault_t code, uint8_t detail)
{
    const fcs_p2_t *p2 = &W.lane[0].fcs.p2;
    uint8_t i;
    for (i = 0u; i < p2->n_faults; i++) {
        if (p2->faults[i].code == (uint16_t)code && p2->faults[i].detail == detail) return true;
    }
    return false;
}

/** Fly until every lane lists the alert, at most max_s; returns the time taken, or -1. */
static double time_to_cas(fcs_cas_t c, double max_s)
{
    double t = 0.0;
    while (t < max_s) {
        if (all_cas(c)) return t;
        run(0.05);
        t += 0.05;
    }
    return all_cas(c) ? t : -1.0;
}

static double nr(void)
{
    return heli_nr(&W.heli);
}

/* @verifies HLR-FCS-150 HLR-FCS-163 HLR-FCS-164 HLR-FCS-167 HLR-FCS-168 HLR-HAL-002 LLR-FCS-DRV-004
 * LLR-FCS-DRV-006 LLR-FCS-ENG-506 LLR-FCS-ENG-507 LLR-FCS-CAS-503 LLR-FCS-HLT-502 HLR-HAL-061
 * LLR-HAL-BUS-180 LLR-HAL-BUS-181 LLR-HAL-BUS-182 */
static void d_no_false_alerts(void)
{
    const fcs_dt_tlm_t *d;
    double m0, burn, truth_end;
    /* on the ground, rotor stopped and engines off */
    boot(HELI_RESET_GROUND);
    run(3.0);
    UT_ASSERT(!any_dt_cas("ground, engines off"));
    /* in the hover and in cruise, with every sensor read by every lane */
    boot(HELI_RESET_HOVER);
    run(8.0);
    UT_ASSERT(!any_dt_cas("hover"));
    boot(HELI_RESET_CRUISE);
    m0 = drivetrain_mass(&W.dt);
    run(20.0);
    UT_ASSERT(!any_dt_cas("cruise"));
    d = &W.lane[1].tlm.eng.dt;
    UT_EQ(d->st.eng[0] | d->st.eng[1] | d->st.sys, 0);
    /* N2 locked to the rotor; the cruise burn of the class; the mass follows the fuel */
    UT_NEAR(d->n2[0], nr(), 0.5);
    UT_NEAR(d->n2[1], nr(), 0.5);
    burn = W.dt.ff_kgh[0] + W.dt.ff_kgh[1];
    printf("    cruise at 40 m/s: burn %.0f kg/h (FCS %.0f), fuel %.1f kg, endurance %.0f min, mass %.1f kg\n",
           burn, (double)d->st.fuel.burn_kgh, (double)d->st.fuel.qty_kg, (double)d->st.fuel.endurance_min,
           drivetrain_mass(&W.dt));
    UT_ASSERT(burn > 200.0 && burn < 280.0);
    UT_NEAR(d->st.fuel.burn_kgh, burn, 0.05 * burn);
    UT_ASSERT(drivetrain_mass(&W.dt) < m0 - 1.0);
    UT_NEAR(W.hin.mass, drivetrain_mass(&W.dt), 1e-9);
    /* the FCS fuel state against the truth */
    truth_end = (drivetrain_fuel(&W.dt) - FCS_DRV_UNUSABLE_KG) / burn * 60.0;
    UT_ASSERT(d->st.fuel.valid && d->st.fuel.endurance_ok);
    UT_NEAR(d->st.fuel.qty_kg, drivetrain_fuel(&W.dt), 0.03 * drivetrain_fuel(&W.dt));
    UT_NEAR(d->st.fuel.endurance_min, truth_end, 0.06 * truth_end);
    /* P0 receives the same fuel state */
    UT_NEAR(W.lane[0].fcs.p0.eng.fuel.qty_kg, W.lane[0].tlm.eng.dt.st.fuel.qty_kg, 1.0);
}

/* @verifies HLR-FCS-055 HLR-FCS-056 HLR-FCS-157 HLR-FCS-164 HLR-FCS-166 */
static void d_fuel_starvation(void)
{
    double t;
    boot(HELI_RESET_CRUISE);
    run(2.0);
    UT_ASSERT(cmd("fault fuel 1 starve"));
    t = time_to_cas(CAS_FUEL1_PRESS, 3.0);
    printf("    starvation: FUEL 1 PRESS after %.2f s\n", t);
    UT_ASSERT(t > 0.5 && t < 2.0);
    UT_ASSERT(!W.dt.fuel_out[0]); /* the caution comes before the flame-out */
    UT_ASSERT(fault_seen(FLT_FUEL_PRESS, 0u));
    t = time_to_cas(CAS_ENG1_FAIL, 5.0);
    printf("    starvation: ENG 1 FAIL after %.2f s more\n", t);
    UT_ASSERT(t > 0.0);
    UT_ASSERT(W.dt.fuel_out[0] && !W.heli.eng[0].lit);
    run(2.0);
    UT_EQ(W.lane[0].tlm.eng.state[1], ENG_OEI); /* engine 2 takes the load */
    UT_ASSERT(nr() > 95.0);
    UT_ASSERT(!W.heli.crashed);
}

/* @verifies HLR-FCS-157 HLR-FCS-158 HLR-FCS-159 HLR-FCS-164 HLR-FCS-166 */
static void d_fuel_pumps_and_filter(void)
{
    double t;
    boot(HELI_RESET_CRUISE);
    UT_ASSERT(cmd("fault fuel 2 pump"));
    UT_ASSERT(cmd("fault fuel 1 xfer"));
    t = time_to_cas(CAS_FUEL2_PUMP, 4.0);
    printf("    boost pump 2: FUEL 2 PUMP after %.2f s\n", t);
    UT_ASSERT(t > 1.5 && t < 3.0);
    UT_ASSERT(all_cas(CAS_FUEL2_PRESS)); /* suction feed: low pressure */
    UT_ASSERT(all_cas(CAS_XFER_PUMP));
    UT_ASSERT(!has_cas(0, CAS_FUEL1_PUMP) && !has_cas(0, CAS_FUEL1_PRESS));
    UT_ASSERT(fault_seen(FLT_FUEL_PUMP, 1u) && fault_seen(FLT_FUEL_PRESS, 1u) && fault_seen(FLT_FUEL_XFER, 0u));
    run(5.0);
    UT_EQ(W.lane[0].tlm.eng.state[1], ENG_FLY); /* engine 2 keeps running on suction at 300 m */
    UT_ASSERT(W.heli.eng[1].lit);
    /* contaminated fuel: the filter clogs toward its bypass */
    UT_ASSERT(cmd("fault fuel 1 filter"));
    W.dt.clog[0] = 0.72; /* 29 s of clogging */
    t = time_to_cas(CAS_FUEL1_FILTER, 6.0);
    printf("    filter 1: FUEL 1 FILTER %.2f s after the impending bypass was 1.2 s away\n", t);
    UT_ASSERT(t > 2.5 && t < 4.5);
    UT_ASSERT(fault_seen(FLT_FUEL_FILTER, 0u));
    UT_ASSERT(W.heli.eng[0].lit);
}

/* @verifies HLR-FCS-153 HLR-FCS-164 HLR-FCS-166 HLR-FCS-074 */
static void d_mgb_oil_loss(void)
{
    double t, temp0;
    boot(HELI_RESET_CRUISE);
    temp0 = W.dt.mgb_temp;
    UT_ASSERT(cmd("fault oil mgb loss"));
    t = time_to_cas(CAS_MGB_OIL_PRESS, 5.0);
    printf("    MGB oil loss: MGB OIL PRESS after %.2f s\n", t);
    UT_ASSERT(t > 2.0 && t < 4.0);
    UT_ASSERT(W.annunc.master_warning);
    UT_EQ(W.annunc.aural, CAS_MGB_OIL_PRESS + 1);
    UT_ASSERT(fault_seen(FLT_MGB_OIL_PRESS, 0u));
    run(5.0);
    UT_ASSERT(W.dt.mgb_temp > temp0 + 0.5); /* heating without oil */
    /* minutes later (preset): over temperature, then the gearbox fails and the drive is lost */
    W.dt.mgb_temp = FCS_DRV_MGB_OIL_T_MAX + 1.0;
    t = time_to_cas(CAS_MGB_OIL_TEMP, 4.0);
    UT_ASSERT(t > 1.5 && t < 3.0);
    UT_ASSERT(fault_seen(FLT_MGB_OIL_TEMP, 0u));
    W.dt.mgb_temp = DT_MGB_T_SEIZE - 0.05;
    run(1.0);
    UT_ASSERT(W.dt.mgb_failed && W.hin.drive_lost[0] && W.hin.drive_lost[1] && W.hin.tr_drive_fail);
}

/* @verifies HLR-FCS-152 HLR-FCS-164 HLR-FCS-166 */
static void d_chip_lights(void)
{
    double t;
    boot(HELI_RESET_CRUISE);
    UT_ASSERT(cmd("fault chip eng1 on"));
    UT_ASSERT(cmd("fault chip mgb on"));
    UT_ASSERT(cmd("fault chip tgb on"));
    t = time_to_cas(CAS_MGB_CHIP, 3.0);
    printf("    chip detectors: MGB CHIP after %.2f s\n", t);
    UT_ASSERT(t > 0.9 && t < 1.6);
    UT_ASSERT(all_cas(CAS_ENG1_CHIP) && all_cas(CAS_TGB_CHIP) && !has_cas(0, CAS_ENG2_CHIP));
    UT_ASSERT(W.annunc.master_caution && !W.annunc.master_warning);
    UT_ASSERT(fault_seen(FLT_ENG_CHIP, 0u) && fault_seen(FLT_MGB_CHIP, 0u) && fault_seen(FLT_TGB_CHIP, 0u));
    UT_ASSERT(cmd("fault chip mgb none"));
    run(1.3); /* the alert goes CAS_OFF_DELAY (1 s) after its condition */
    UT_ASSERT(!has_cas(0, CAS_MGB_CHIP) && has_cas(0, CAS_TGB_CHIP));
}

/* @verifies HLR-FCS-151 HLR-FCS-055 HLR-FCS-164 HLR-FCS-166 */
static void d_engine_oil(void)
{
    double t;
    boot(HELI_RESET_CRUISE);
    /* engine 2 oil leak, nearly empty (preset) */
    UT_ASSERT(cmd("fault oil 2 leak"));
    W.dt.oil_qty[1] = DT_OIL_QTY_EMPTY_L + 0.1;
    t = time_to_cas(CAS_ENG2_OIL_PRESS, 6.0);
    printf("    engine 2 oil leak: ENG 2 OIL PRESS after %.2f s\n", t);
    UT_ASSERT(t > 2.0 && t < 5.0);
    UT_ASSERT(W.annunc.master_warning);
    UT_ASSERT(fault_seen(FLT_ENG_OIL_PRESS, 1u));
    /* run dry for a minute (preset): the engine seizes */
    W.dt.dry_t[1] = DT_OIL_DRY_RUN_S - 0.5;
    t = time_to_cas(CAS_ENG2_FAIL, 4.0);
    UT_ASSERT(t > 0.0);
    UT_ASSERT(W.dt.seized[1] && !W.heli.eng[1].lit);
    run(1.0);
    UT_EQ(W.lane[0].tlm.eng.state[0], ENG_OEI);
    /* engine 1 oil cooler failed, oil near its limit (preset) */
    UT_ASSERT(cmd("fault oil 1 hot"));
    W.dt.oil_temp[0] = FCS_DRV_ENG_OIL_T_MAX + 1.0;
    t = time_to_cas(CAS_ENG1_OIL_TEMP, 4.0);
    UT_ASSERT(t > 1.5 && t < 3.0);
    UT_ASSERT(fault_seen(FLT_ENG_OIL_TEMP, 0u));
    UT_ASSERT(!W.heli.crashed);
}

/* @verifies HLR-FCS-155 HLR-FCS-056 HLR-FCS-164 HLR-FCS-166 LLR-FCS-ENG-504 LLR-FCS-ENG-505 */
static void d_freewheel_overspeed(void)
{
    double n2_max = 0.0, t = 0.0;
    int k;
    boot(HELI_RESET_CRUISE);
    UT_ASSERT(cmd("fault freewheel 1 slip"));
    for (k = 0; k < 800; k++) { /* 0.5 s, every simulation step */
        run(1.0 / WORLD_STEPS_PER_S);
        n2_max = fmax(n2_max, W.dt.n2[0]);
        if (t <= 0.0 && W.lane[0].tlm.eng.state[0] == ENG_FAILED) t = (k + 1) / (double)WORLD_STEPS_PER_S;
    }
    printf("    freewheel 1 slipping: N2 peak %.1f %%, engine 1 shut down after %.3f s\n", n2_max, t);
    UT_ASSERT(t > 0.0 && t < 0.1);
    UT_ASSERT(n2_max > FCS_DRV_N2_TRIP && n2_max < 140.0);
    UT_ASSERT(!W.hin.fuel_valve[0]); /* the voted fuel valve is closed */
    run(1.0);
    UT_ASSERT(all_cas(CAS_ENG1_OVSPD) && all_cas(CAS_ENG1_FAIL));
    UT_ASSERT(fault_seen(FLT_ENG_OSP_TRIP, 0u));
    UT_EQ(W.lane[0].tlm.eng.state[1], ENG_OEI);
    UT_ASSERT(W.dt.n2[0] < 100.0);
    run(2.0);
    UT_ASSERT(nr() > 95.0);
    UT_ASSERT(!W.heli.crashed);
}

/* @verifies HLR-FCS-163 HLR-FCS-165 HLR-FCS-164 HLR-FCS-168 */
static void d_low_fuel(void)
{
    double t, truth_end;
    const fcs_fuel_state_t *f;
    world_init(&W, "");
    UT_ASSERT(cmd("env fuel 48"));
    world_reset(&W, HELI_RESET_CRUISE);
    t = time_to_cas(CAS_FUEL_LOW, 14.0);
    printf("    48 kg on board: FUEL LOW %.1f s after the start\n", t);
    UT_ASSERT(t > 9.0 && t < 13.0);
    f = &W.lane[0].tlm.eng.dt.st.fuel;
    truth_end = (drivetrain_fuel(&W.dt) - FCS_DRV_UNUSABLE_KG) / (W.dt.ff_kgh[0] + W.dt.ff_kgh[1]) * 60.0;
    printf("    endurance: FCS %.1f min, truth %.1f min\n", (double)f->endurance_min, truth_end);
    UT_ASSERT(f->low && f->endurance_ok);
    UT_NEAR(f->endurance_min, truth_end, 1.0);
    UT_ASSERT(W.annunc.master_caution);
    UT_ASSERT(fault_seen(FLT_FUEL_LOW_QTY, 0u));
    /* the main tank is empty: transfer pumps not delivering is not an alert */
    UT_ASSERT(!has_cas(0, CAS_XFER_PUMP) && !has_cas(0, CAS_FUEL1_PUMP));
    UT_ASSERT(cmd("env fuel 560"));
    UT_ASSERT(cmd("env reset"));
}

/* @verifies HLR-FCS-165 HLR-FCS-164 HLR-FCS-166 */
static void d_fuel_leak(void)
{
    double t, q0;
    boot(HELI_RESET_CRUISE);
    q0 = drivetrain_fuel(&W.dt);
    UT_ASSERT(cmd("fault fuel main leak 600"));
    t = time_to_cas(CAS_FUEL_LEAK, 70.0);
    printf("    600 kg/h leak: FUEL LEAK after %.1f s, %.1f kg lost\n", t, q0 - drivetrain_fuel(&W.dt));
    UT_ASSERT(t > 40.0 && t < 65.0);
    UT_ASSERT(fault_seen(FLT_FUEL_LEAK, 0u));
    UT_ASSERT(W.dt.leaked_kg > 5.0);
}

/* @verifies HLR-FCS-161 HLR-FCS-164 HLR-FCS-166 */
static void d_vibration(void)
{
    double t;
    boot(HELI_RESET_CRUISE);
    UT_ASSERT(cmd("fault vib mr on"));
    t = time_to_cas(CAS_VIBRATION, 7.0);
    printf("    main rotor out of track: VIBRATION after %.2f s\n", t);
    UT_ASSERT(t > 4.5 && t < 6.0);
    UT_ASSERT(fault_seen(FLT_VIB_MR_1R, 0u) && !fault_seen(FLT_VIB_TR_SHAFT, 0u));
    UT_ASSERT(cmd("fault vib mr none"));
    run(1.3); /* the alert goes CAS_OFF_DELAY (1 s) after its condition */
    UT_ASSERT(!has_cas(0, CAS_VIBRATION));
    /* tail shaft hanger bearing, two and a half minutes into its failure (preset) */
    UT_ASSERT(cmd("fault vib tr on"));
    W.dt.tr_shaft_t = 150.0;
    t = time_to_cas(CAS_VIBRATION, 7.0);
    UT_ASSERT(t > 4.5 && t < 6.0);
    UT_ASSERT(fault_seen(FLT_VIB_TR_SHAFT, 0u));
    UT_ASSERT(!W.hin.tr_drive_fail);
    /* flown on, the shaft fails: tail rotor drive lost */
    W.dt.tr_shaft_t = (DT_VIB_TR_FAIL - DT_VIB_TR_BASE) / DT_VIB_TR_GROWTH - 0.5;
    run(1.0);
    UT_ASSERT(W.dt.tr_shaft_failed && W.hin.tr_drive_fail);
}


/** ROTOR BRAKE shown by no lane. */
static bool no_rbrk_cas(void)
{
    int i;
    for (i = 0; i < (int)HAL_LANES; i++) {
        if (has_cas(i, CAS_ROTOR_BRAKE)) return false;
    }
    return true;
}

/** Engines off at 100 % NR; returns the time to NR below lim, -1 if not within max_s. */
static double run_down_to(double lim, double max_s)
{
    double t = 0.0;
    while (t < max_s && nr() >= lim) {
        run(0.05);
        t += 0.05;
    }
    return (nr() < lim) ? t : -1.0;
}

/* @verifies HLR-FCS-407 HLR-FCS-408 LLR-FCS-HLT-408 LLR-FCS-OUT-407 LLR-FCS-HLT-410 */
static void d_rotor_brake_shutdown(void)
{
    double t_free, t_brk, t;
    int i;
    /* free run-down from 100 % after both engines are shut down */
    boot(HELI_RESET_GROUND);
    UT_ASSERT(cmd("start ground_run"));
    run(5.0);
    UT_ASSERT(cmd("sw eng1 OFF") && cmd("sw eng2 OFF"));
    t_free = run_down_to(DT_NR_STOPPED, 200.0);
    /* the same with the brake applied below the limit */
    boot(HELI_RESET_GROUND);
    UT_ASSERT(cmd("start ground_run"));
    run(5.0);
    UT_ASSERT(cmd("sw eng1 OFF") && cmd("sw eng2 OFF"));
    t = run_down_to(HLT_RBRK_NR_MAX - 5.0, 100.0);
    UT_ASSERT(t > 0.0);
    UT_ASSERT(cmd("sw rbrk ON"));
    t_brk = 0.0;
    while (t_brk < 60.0 && nr() > 0.0) {
        UT_ASSERT(no_rbrk_cas());
        run(0.05);
        t_brk += 0.05;
    }
    printf("    free run-down to %.0f %%: %.1f s; brake at %.0f %% NR after %.1f s: stopped %.1f s later, disc %.0f deg C\n",
           DT_NR_STOPPED, t_free, W.dt.rbrk_nr_applied, t, t_brk, W.dt.rbrk_temp);
    /* AAIB-28975: 20 to 40 s from 50 % NR to a stop */
    UT_ASSERT(t_brk >= 20.0 && t_brk <= 40.0);
    UT_ASSERT(t + t_brk < t_free);
    UT_ASSERT(!W.dt.rbrk_damaged && W.dt.rbrk_temp < DT_RBRK_T_DAMAGE);
    /* the rotor stays still, every lane sees the lever, no alert, no fault */
    run(10.0);
    UT_NEAR(nr(), 0.0, 1e-9);
    for (i = 0; i < (int)HAL_LANES; i++) UT_EQ(W.lane[i].tlm.health.rbrk, 1u);
    UT_ASSERT(no_rbrk_cas());
    UT_ASSERT(!fault_seen(FLT_RBRK_NR_HIGH, 0u) && !fault_seen(FLT_RBRK_ENG_RUN, 0u) && !fault_seen(FLT_RBRK_ENG_RUN, 1u));
}

/* @verifies HLR-FCS-408 HLR-FCS-409 LLR-FCS-HLT-408 LLR-FCS-CAS-408 LLR-FCS-BIT-409 LLR-ECU-FCS-001 */
static void d_rotor_brake_start(void)
{
    double t;
    boot(HELI_RESET_GROUND);
    UT_ASSERT(cmd("sw rbrk ON"));
    run(1.0);
    UT_ASSERT(no_rbrk_cas());
    /* a start with the brake on: inhibited, ROTOR BRAKE */
    UT_ASSERT(cmd("sw eng1 IDLE"));
    t = time_to_cas(CAS_ROTOR_BRAKE, 3.0);
    printf("    ROTOR BRAKE %.2f s after ENG 1 IDLE with the brake on\n", t);
    UT_ASSERT(t >= 0.0 && t < 1.0);
    UT_ASSERT(fault_seen(FLT_RBRK_START, 0u));
    run(5.0);
    UT_EQ(W.lane[0].tlm.eng.state[0], (uint8_t)ENG_OFF);
    UT_ASSERT(W.lane[0].fcs.p1.health.inhibit_start);
    UT_ASSERT(W.heli.eng[0].n1 < 1.0);
    UT_NEAR(nr(), 0.0, 1e-9);
    /* released: the start goes on and the caution goes out */
    UT_ASSERT(cmd("sw rbrk OFF"));
    run(2.0);
    UT_ASSERT(W.lane[0].tlm.eng.state[0] != (uint8_t)ENG_OFF);
    run(2.0); /* CAS_OFF_DELAY is 1 s */
    UT_ASSERT(no_rbrk_cas());
    run(30.0);
    UT_EQ(W.lane[0].tlm.eng.state[0], (uint8_t)ENG_IDLE);
    UT_ASSERT(!fault_seen(FLT_RBRK_ENG_RUN, 0u));
}

/* @verifies HLR-FCS-408 HLR-FCS-409 LLR-FCS-HLT-408 LLR-FCS-CAS-408 LLR-FCS-BIT-409 */
static void d_rotor_brake_misuse(void)
{
    double t;
    /* applied at 100 % NR with both engines flying: caution, faults, the disc overheats */
    boot(HELI_RESET_GROUND);
    UT_ASSERT(cmd("start ground_run"));
    run(5.0);
    UT_ASSERT(cmd("sw rbrk ON"));
    t = time_to_cas(CAS_ROTOR_BRAKE, 3.0);
    printf("    ROTOR BRAKE %.2f s after the brake at %.0f %% NR\n", t, nr());
    UT_ASSERT(t >= 0.0 && t < 1.0);
    UT_ASSERT(fault_seen(FLT_RBRK_NR_HIGH, 0u) && fault_seen(FLT_RBRK_ENG_RUN, 0u) && fault_seen(FLT_RBRK_ENG_RUN, 1u));
    t = 0.0;
    while (t < 60.0 && !W.dt.rbrk_damaged) {
        run(0.1);
        t += 0.1;
    }
    printf("    disc damaged %.1f s after, NR %.1f %%\n", t, nr());
    UT_ASSERT(W.dt.rbrk_damaged && t < 30.0);
    UT_ASSERT(nr() > 95.0); /* the engines hold the rotor against the brake */
    run(30.0);
    UT_ASSERT(W.dt.rbrk_failed);
    UT_NEAR(W.hin.rotor_brake_nm, 0.0, 1e-12);
    /* in the hover the brake does not inhibit a start, but ROTOR BRAKE is shown */
    boot(HELI_RESET_HOVER);
    UT_ASSERT(cmd("sw rbrk ON"));
    UT_ASSERT(time_to_cas(CAS_ROTOR_BRAKE, 3.0) >= 0.0);
    UT_ASSERT(!W.lane[0].fcs.p1.health.inhibit_start);
}

void suite_drivetrain_scenarios(void);
void suite_drivetrain_scenarios(void)
{
    static const ut_case_t cases[] = {
        { "drive train: no false alerts on the ground, in the hover and in cruise", d_no_false_alerts },
        { "fuel starvation: FUEL PRESS, flame-out, OEI", d_fuel_starvation },
        { "boost and transfer pumps, filter clogging", d_fuel_pumps_and_filter },
        { "MGB oil pressure loss: warning, heating, failure", d_mgb_oil_loss },
        { "chip lights: engine, MGB, TGB", d_chip_lights },
        { "engine oil: pressure loss and seizure, over-temperature", d_engine_oil },
        { "freewheel slip: N2 overspeed trip, OEI", d_freewheel_overspeed },
        { "low fuel: FUEL LOW and endurance", d_low_fuel },
        { "fuel leak detection", d_fuel_leak },
        { "rotor and tail shaft vibration", d_vibration },
        { "rotor brake: normal shut-down, the rotor stops and stays still", d_rotor_brake_shutdown },
        { "rotor brake: start inhibited with the brake on, ROTOR BRAKE", d_rotor_brake_start },
        { "rotor brake: applied at 100 % NR with the engines on, overheat and failure", d_rotor_brake_misuse },
    };
    (void)ut_run("Closed-loop drive train, engine oil and fuel", cases, UT_COUNT(cases));
}
