/**
 * @file test_drivetrain.c
 * @brief Unit tests of the drive-train, engine-oil and fuel functions: the simulator model
 *        (sim/drivetrain.c: physics and failure consequences, run open loop with a fixed
 *        aircraft state) and the flight software monitoring (apps/fcs/src/fcs_drivetrain.c:
 *        persistence, limits, sensor failures, fuel state, leak, overspeed, faults and alerts).
 */
#include <math.h>
#include <string.h>

#include "drivetrain.h"
#include "drivetrain_params.h"
#include "fcs_drivetrain.h"
#include "fcs_drivetrain_params.h"
#include "fcs_internal.h"
#include "ut.h"

/* ---- Simulator model ------------------------------------------------------------------------- */

/** Cruise at 40 m/s: rotor at 100 %, both engines lit at 220 kW, fuel demand 0.61 (122 kg/h). */
static void cruise(heli_t *h, heli_in_t *in)
{
    int i;
    memset(h, 0, sizeof(*h));
    memset(in, 0, sizeof(*in));
    h->omega = DT_OMEGA0;
    h->tas = 40.0;
    for (i = 0; i < HELI_ENGINES; i++) {
        h->eng[i].n1 = 88.0;
        h->eng[i].power = 220000.0;
        h->eng[i].lit = true;
        in->wf[i] = 0.61;
        in->fuel_valve[i] = true;
    }
    in->sigma = in->delta = in->theta = 1.0;
}

static drivetrain_t g_d;

static void model_start(heli_t *h, heli_in_t *in, double load_kg)
{
    cruise(h, in);
    drivetrain_init(&g_d);
    drivetrain_set_load(&g_d, load_kg, true);
    drivetrain_start(&g_d, h, in);
}

/** Advance the model for s seconds in steps of dt and apply its consequences to in. */
static void model_run(const heli_t *h, heli_in_t *in, double s, double dt)
{
    long k, n = (long)(s / dt + 0.5);
    for (k = 0; k < n; k++) {
        drivetrain_step(&g_d, h, in, dt);
    }
    drivetrain_apply(&g_d, in);
}

static void t_model_cruise(void)
{
    heli_t h;
    heli_in_t in;
    double f0;
    model_start(&h, &in, DT_FUEL_DEFAULT_KG);
    f0 = drivetrain_fuel(&g_d);
    UT_NEAR(f0, 560.0, 1e-9);
    UT_NEAR(drivetrain_mass(&g_d), 2700.0, 1e-9);
    model_run(&h, &in, 60.0, 0.01);
    /* total burn 244 kg/h in cruise (the class figure is 200 to 280 kg/h) */
    UT_NEAR(g_d.ff_kgh[0] + g_d.ff_kgh[1], 244.0, 1e-6);
    UT_NEAR(f0 - drivetrain_fuel(&g_d), 244.0 / 60.0, 0.05);
    UT_NEAR(in.mass, 2700.0 - 244.0 / 60.0, 0.05);
    /* transfer keeps the supply tanks full; the main tank pays */
    UT_NEAR(g_d.tank[HAL_TANK_SUPPLY1], DT_SUPPLY_CAP_KG, 0.01);
    UT_NEAR(g_d.tank[HAL_TANK_SUPPLY2], DT_SUPPLY_CAP_KG, 0.01);
    UT_ASSERT(g_d.tank[HAL_TANK_MAIN] < DT_MAIN_CAP_KG - 4.0);
    /* N2 locked to the rotor, healthy pressures and temperatures, nothing failed */
    UT_NEAR(g_d.n2[0], 100.0, 1e-9);
    UT_ASSERT(g_d.engaged[0] && g_d.engaged[1]);
    UT_ASSERT(g_d.fuel_press[0] > 1.0 && g_d.oil_press[0] > 3.0 && g_d.mgb_press > 3.5);
    UT_ASSERT(g_d.oil_temp[0] > 50.0 && g_d.oil_temp[0] < 100.0);
    UT_ASSERT(g_d.mgb_temp > 50.0 && g_d.mgb_temp < 100.0);
    UT_ASSERT(g_d.vib_1r < 0.5 && g_d.vib_nr < 1.0 && g_d.vib_tr < 0.75);
    UT_ASSERT(!in.flameout[0] && !in.flameout[1] && !in.drive_lost[0] && !in.tr_drive_fail);
}

static void t_model_starvation(void)
{
    heli_t h;
    heli_in_t in;
    model_start(&h, &in, DT_FUEL_DEFAULT_KG);
    g_d.f.starve[0] = true;
    model_run(&h, &in, 1.0, 0.001);
    UT_ASSERT(g_d.fuel_press[0] < 0.1); /* the pressure goes first */
    UT_ASSERT(!g_d.fuel_out[0]);
    model_run(&h, &in, DT_STARVE_DELAY_S - 1.0 - 0.05, 0.001);
    UT_ASSERT(!g_d.fuel_out[0] && !in.flameout[0]);
    model_run(&h, &in, 0.1, 0.001);
    UT_ASSERT(g_d.fuel_out[0] && in.flameout[0]); /* flame-out 3 s after the feed stopped */
    UT_NEAR(g_d.ff_kgh[0], 0.0, 1e-9);
    UT_ASSERT(!g_d.fuel_out[1] && !in.flameout[1]);
}

static void t_model_boost_pump(void)
{
    heli_t h;
    heli_in_t in;
    model_start(&h, &in, DT_FUEL_DEFAULT_KG);
    g_d.f.boost_fail[1] = true;
    model_run(&h, &in, 10.0, 0.01);
    /* suction feed at sea level: low pressure, but the engine runs */
    UT_ASSERT(g_d.fuel_press[1] < 0.5 && g_d.fuel_press[1] > 0.1);
    UT_ASSERT(!g_d.fuel_out[1]);
    /* at altitude (pressure ratio 0.6, about 4500 m) suction cannot lift the fuel */
    in.delta = 0.6;
    model_run(&h, &in, 3.5, 0.01);
    UT_ASSERT(g_d.fuel_out[1] && in.flameout[1]);
    UT_ASSERT(!g_d.fuel_out[0]);
}

static void t_model_filter_and_transfer(void)
{
    heli_t h;
    heli_in_t in;
    hal_engine_mon_t mon[HAL_ENGINES];
    hal_drivetrain_t dt;
    hal_fuel_t fu;
    model_start(&h, &in, DT_FUEL_DEFAULT_KG);
    g_d.f.filter_clog[0] = true;
    g_d.f.xfer_fail[1] = true;
    model_run(&h, &in, 25.0, 0.01);
    drivetrain_sensors(&g_d, 0u, &h, mon, &dt, &fu);
    UT_ASSERT(!mon[0].filter_bypass);
    UT_ASSERT(!fu.xfer_press[1] && fu.xfer_press[0]);
    model_run(&h, &in, 7.0, 0.01);
    drivetrain_sensors(&g_d, 0u, &h, mon, &dt, &fu);
    UT_ASSERT(mon[0].filter_bypass);   /* impending bypass about 30 s after clogging started */
    UT_ASSERT(g_d.fuel_press[0] > 0.5); /* the engine is still fed */
    /* supply tank 2 drains at the burn of engine 2 */
    UT_NEAR(g_d.tank[HAL_TANK_SUPPLY2], DT_SUPPLY_CAP_KG - 122.0 * 32.0 / 3600.0, 0.05);
}

static void t_model_low_level_and_empty(void)
{
    heli_t h;
    heli_in_t in;
    hal_engine_mon_t mon[HAL_ENGINES];
    hal_drivetrain_t dt;
    hal_fuel_t fu;
    model_start(&h, &in, 44.0); /* the supply tanks are filled first: 22 kg each, main empty */
    UT_NEAR(g_d.tank[HAL_TANK_MAIN], 0.0, 1e-9);
    drivetrain_sensors(&g_d, 1u, &h, mon, &dt, &fu);
    UT_ASSERT(!fu.low_level[0] && !fu.xfer_press[0]);
    model_run(&h, &in, 90.0, 0.01);
    drivetrain_sensors(&g_d, 1u, &h, mon, &dt, &fu);
    UT_ASSERT(fu.low_level[0] && fu.low_level[1]);
    /* 22 kg at 122 kg/h: empty after 649 s, flame-out 3 s later */
    model_run(&h, &in, 640.0 - 90.0, 0.01);
    UT_ASSERT(!in.flameout[0]);
    model_run(&h, &in, 15.0, 0.01);
    UT_ASSERT(in.flameout[0] && in.flameout[1]);
    UT_NEAR(drivetrain_fuel(&g_d), 0.0, 1e-9);
}

static void t_model_freewheel(void)
{
    heli_t h;
    heli_in_t in;
    double t;
    model_start(&h, &in, DT_FUEL_DEFAULT_KG);
    /* flight idle with the rotor driven by the air: the freewheel overruns, N2 splits below NR */
    h.eng[0].power = 3000.0;
    model_run(&h, &in, 5.0, 0.001);
    UT_ASSERT(!g_d.engaged[0]);
    UT_ASSERT(g_d.n2[0] < 95.0);
    UT_ASSERT(!in.drive_lost[0]);
    h.eng[0].power = 220000.0; /* power back: N2 rejoins the rotor and the drive engages */
    model_run(&h, &in, 1.0, 0.001);
    UT_ASSERT(g_d.engaged[0]);
    UT_NEAR(g_d.n2[0], 100.0, 1e-9);
    /* freewheel slipping at cruise power: the unloaded power turbine runs away */
    g_d.f.freewheel[1] = true;
    for (t = 0.0; t < 0.1; t += 0.001) {
        drivetrain_step(&g_d, &h, &in, 0.001);
    }
    drivetrain_apply(&g_d, &in);
    UT_ASSERT(g_d.n2[1] > 118.0);
    UT_ASSERT(in.drive_lost[1] && !in.drive_lost[0]);
}

static void t_model_engine_oil(void)
{
    heli_t h;
    heli_in_t in;
    model_start(&h, &in, DT_FUEL_DEFAULT_KG);
    g_d.f.oil_leak[0] = true;
    g_d.f.oil_hot[1] = true;
    model_run(&h, &in, 60.0, 0.01);
    UT_ASSERT(g_d.oil_press[0] > FCS_DRV_ENG_OIL_P_MIN); /* 4 l left: pressure still normal */
    model_run(&h, &in, 90.0, 0.01);
    UT_ASSERT(g_d.oil_press[0] < FCS_DRV_ENG_OIL_P_MIN); /* below the low quantity */
    UT_ASSERT(!g_d.seized[0]);
    model_run(&h, &in, 120.0, 0.01);
    UT_ASSERT(g_d.seized[0] && in.flameout[0]); /* run dry for a minute: seized */
    /* the failed oil cooler takes engine 2 over its oil temperature limit */
    UT_ASSERT(g_d.oil_temp[1] > FCS_DRV_ENG_OIL_T_MAX);
    UT_ASSERT(!g_d.seized[1]);
}

static void t_model_mgb_oil_loss(void)
{
    heli_t h;
    heli_in_t in;
    double t = 0.0, t_hot = -1.0, t_fail = -1.0;
    model_start(&h, &in, DT_FUEL_DEFAULT_KG);
    h.eng[0].power = h.eng[1].power = 216000.0; /* 432 kW: maximum continuous power of one engine */
    g_d.f.mgb_oil_loss = true;
    model_run(&h, &in, 3.0, 0.01);
    UT_ASSERT(g_d.mgb_press < FCS_DRV_MGB_OIL_P_MIN);
    while (t < 3600.0 && t_fail < 0.0) {
        model_run(&h, &in, 1.0, 0.01);
        t += 1.0;
        if (t_hot < 0.0 && g_d.mgb_temp > FCS_DRV_MGB_OIL_T_MAX) t_hot = t;
        if (g_d.mgb_failed) t_fail = t;
    }
    printf("    MGB oil loss at 432 kW: %.0f deg C after %.0f s, gearbox failed after %.0f s\n",
           FCS_DRV_MGB_OIL_T_MAX, t_hot, t_fail);
    /* limited time to land: the temperature limit within minutes, failure some minutes later */
    UT_ASSERT(t_hot > 60.0 && t_hot < 420.0);
    UT_ASSERT(t_fail > t_hot + 240.0 && t_fail < 1500.0);
    UT_ASSERT(in.drive_lost[0] && in.drive_lost[1] && in.tr_drive_fail);
}

static void t_model_chips(void)
{
    heli_t h;
    heli_in_t in;
    hal_engine_mon_t mon[HAL_ENGINES];
    hal_drivetrain_t dt;
    hal_fuel_t fu;
    model_start(&h, &in, DT_FUEL_DEFAULT_KG);
    g_d.f.chip_eng[1] = true;
    g_d.f.chip_mgb = true;
    g_d.f.chip_tgb = true;
    model_run(&h, &in, 0.1, 0.01);
    drivetrain_sensors(&g_d, 2u, &h, mon, &dt, &fu);
    UT_ASSERT(mon[1].chip && !mon[0].chip && dt.mgb_chip && dt.tgb_chip);
    UT_ASSERT(!g_d.bearing_failed[1] && !g_d.mgb_pump_failed && !g_d.tgb_failed);
    /* flown on, the distress progresses: tail gearbox, engine bearing, then gearbox oil pump */
    model_run(&h, &in, DT_TGB_CHIP_FAIL_S + 5.0, 0.05);
    UT_ASSERT(g_d.tgb_failed && in.tr_drive_fail);
    UT_ASSERT(g_d.bearing_failed[1]); /* 900 s */
    UT_ASSERT(g_d.oil_press[1] < FCS_DRV_ENG_OIL_P_MIN);
    model_run(&h, &in, DT_MGB_CHIP_FAIL_S - DT_TGB_CHIP_FAIL_S + 5.0, 0.05);
    UT_ASSERT(g_d.mgb_pump_failed && g_d.mgb_press < FCS_DRV_MGB_OIL_P_MIN);
}

static void t_model_vibration(void)
{
    heli_t h;
    heli_in_t in;
    model_start(&h, &in, DT_FUEL_DEFAULT_KG);
    model_run(&h, &in, 1.0, 0.01);
    UT_ASSERT(g_d.vib_1r < FCS_DRV_VIB_1R_MAX && g_d.vib_nr < FCS_DRV_VIB_NR_MAX);
    g_d.f.vib_mr = true;
    model_run(&h, &in, 1.0, 0.01);
    UT_ASSERT(g_d.vib_1r > FCS_DRV_VIB_1R_MAX);
    g_d.f.vib_tr = true;
    model_run(&h, &in, 60.0, 0.01);
    UT_ASSERT(g_d.vib_tr < FCS_DRV_VIB_TR_MAX); /* the bearing degrades over minutes */
    model_run(&h, &in, 60.0, 0.01);
    UT_ASSERT(g_d.vib_tr > FCS_DRV_VIB_TR_MAX);
    UT_ASSERT(!in.tr_drive_fail);
    model_run(&h, &in, 300.0, 0.01);
    UT_ASSERT(g_d.tr_shaft_failed && in.tr_drive_fail); /* then the shaft fails */
}

/* Simulator rotor brake model (drivetrain.c rbrk_step). */
static void t_drivetrain_rotor_brake(void)
{
    heli_t h;
    heli_in_t in;
    double e;
    model_start(&h, &in, DT_FUEL_DEFAULT_KG);
    UT_NEAR(g_d.rbrk_temp, 15.0, 0.5); /* ISA sea level */
    model_run(&h, &in, 1.0, 0.01);
    UT_NEAR(in.rotor_brake_nm, 0.0, 1e-12);
    /* applied: the pads follow the lever, full torque cold */
    drivetrain_rotor_brake(&g_d, true);
    model_run(&h, &in, 5.0 * DT_RBRK_APPLY_TAU_S, 0.01);
    UT_NEAR(in.rotor_brake_nm, DT_RBRK_Q_MAX_NM, 0.01 * DT_RBRK_Q_MAX_NM);
    UT_NEAR(g_d.rbrk_nr_applied, 100.0, 0.5);
    /* the slip power heats the disc: Q w / C */
    e = g_d.rbrk_temp;
    model_run(&h, &in, 1.0, 0.01);
    UT_NEAR(g_d.rbrk_temp - e, DT_RBRK_Q_MAX_NM * DT_OMEGA0 / DT_RBRK_DISC_J_PER_K, 1.0);
    /* against a turning rotor it overheats: damaged, faded, then failed */
    model_run(&h, &in, 60.0, 0.01);
    UT_ASSERT(g_d.rbrk_damaged && g_d.rbrk_failed);
    UT_NEAR(in.rotor_brake_nm, 0.0, 1e-12);
    /* released and repaired: no torque, damage cleared */
    drivetrain_rotor_brake(&g_d, false);
    drivetrain_clear_faults(&g_d);
    model_run(&h, &in, 5.0 * DT_RBRK_APPLY_TAU_S, 0.01);
    UT_ASSERT(!g_d.rbrk_damaged && !g_d.rbrk_failed);
    UT_ASSERT(in.rotor_brake_nm < 0.01 * DT_RBRK_Q_MAX_NM);
    /* rotor stopped: the brake holds without heating */
    h.omega = 0.0;
    drivetrain_rotor_brake(&g_d, true);
    e = g_d.rbrk_temp;
    model_run(&h, &in, 5.0, 0.01);
    UT_NEAR(in.rotor_brake_nm, DT_RBRK_Q_MAX_NM, 0.02 * DT_RBRK_Q_MAX_NM);
    UT_ASSERT(g_d.rbrk_temp <= e);
}

static void t_model_sensors_and_leak(void)
{
    heli_t h;
    heli_in_t in;
    hal_engine_mon_t mon[HAL_ENGINES];
    hal_drivetrain_t dt;
    hal_fuel_t fu;
    uint8_t lane;
    double f0;
    model_start(&h, &in, DT_FUEL_DEFAULT_KG);
    model_run(&h, &in, 1.0, 0.01);
    for (lane = 0u; lane < HAL_LANES; lane++) {
        int k;
        drivetrain_sensors(&g_d, lane, &h, mon, &dt, &fu);
        UT_NEAR(mon[0].n2, 100.0, 0.5);
        UT_NEAR(mon[1].fuel_flow, 122.0, 8.0);
        UT_NEAR(mon[0].fuel_press, g_d.fuel_press[0], 0.1);
        UT_NEAR(mon[1].oil_temp, g_d.oil_temp[1], 2.0);
        UT_NEAR(dt.mgb_oil_press, g_d.mgb_press, 0.1);
        UT_NEAR(dt.mgb_torque, g_d.mgb_tq, 1.0);
        for (k = 0; k < (int)HAL_FUEL_TANKS; k++) UT_NEAR(fu.qty[k], g_d.tank[k], 0.05 * g_d.tank[k] + 2.0);
        UT_ASSERT(fu.boost_press[0] && fu.boost_press[1] && fu.xfer_press[0] && !fu.low_level[0]);
        UT_ASSERT(!mon[0].chip && !mon[0].filter_bypass && !dt.mgb_chip);
    }
    /* a main tank leak adds to the burn */
    f0 = drivetrain_fuel(&g_d);
    g_d.f.leak_kgh = 600.0;
    model_run(&h, &in, 60.0, 0.01);
    UT_NEAR(f0 - drivetrain_fuel(&g_d), (244.0 + 600.0) / 60.0, 0.1);
    UT_NEAR(g_d.leaked_kg, 10.0, 0.05);
    drivetrain_clear_faults(&g_d);
    UT_NEAR(g_d.f.leak_kgh, 0.0, 1e-12);
}

/* ---- Flight software monitoring --------------------------------------------------------------- */

static fcs_dt_t g_m;
static fcs_dt_ctx_t g_c;
static fcs_p2_t g_p2;

/** Healthy readings in cruise: both engines running, 140 kg of fuel, 240 kg/h. */
static void mon_healthy(void)
{
    uint8_t i;
    memset(&g_m, 0, sizeof(g_m));
    memset(&g_c, 0, sizeof(g_c));
    for (i = 0u; i < HAL_ENGINES; i++) {
        g_m.mon[i].n2 = 100.0f;
        g_m.mon[i].fuel_flow = 120.0f;
        g_m.mon[i].fuel_press = 1.15f;
        g_m.mon[i].oil_temp = 75.0f;
        g_m.mon_ok[i] = true;
        g_m.fuel.boost_press[i] = true;
        g_m.fuel.xfer_press[i] = true;
        g_c.running[i] = true;
        g_c.n1[i] = 88.0f;
        g_c.oil_press[i] = 3.9f;
        g_c.eng_ok[i] = true;
    }
    g_m.dt.mgb_oil_press = 4.0f;
    g_m.dt.mgb_oil_temp = 75.0f;
    g_m.dt.tgb_oil_temp = 45.0f;
    g_m.dt.mgb_torque = 45.0f;
    g_m.dt.vib_1r = 0.1f;
    g_m.dt.vib_nr = 0.3f;
    g_m.dt.vib_tr_shaft = 0.1f;
    g_m.dt.tr_speed = 100.0f;
    g_m.dt_ok = true;
    g_m.fuel.qty[HAL_TANK_MAIN] = 80.0f;
    g_m.fuel.qty[HAL_TANK_SUPPLY1] = 30.0f;
    g_m.fuel.qty[HAL_TANK_SUPPLY2] = 30.0f;
    g_m.fuel_ok = true;
    g_c.nr = 100.0f;
    g_c.nr_ok = true;
}

/** Run the monitoring for n half-rate frames. */
static void mon_run(uint32_t n)
{
    uint32_t k;
    for (k = 0u; k < n; k++) {
        fcs_dt_evaluate(&g_m, &g_c);
    }
}

static bool cas_of(const fcs_dt_status_t *s, fcs_cas_t c)
{
    bool cond[CAS_COUNT];
    memset(cond, 0, sizeof(cond));
    fcs_dt_cas(s, true, cond);
    return cond[c];
}

static bool fault_on(fcs_fault_t code, uint8_t detail)
{
    uint8_t i;
    for (i = 0u; i < g_p2.n_faults; i++) {
        if (g_p2.faults[i].code == (uint16_t)code && g_p2.faults[i].detail == detail) return g_p2.faults[i].active;
    }
    return false;
}

/** One abnormal condition and what it must give. */
typedef struct {
    const char *name;
    void (*set)(void);
    uint8_t eng;          /**< Engine of a per-engine detection, 0xFF for an aircraft one. */
    uint8_t det;          /**< DTE_* or DTS_*. */
    uint32_t persist_ms;  /**< Persistence time. */
    fcs_fault_t fault;    /**< Fault code. */
    fcs_cas_t cas;        /**< Crew alert. */
} mon_case_t;

static void set_oil_press(void) { g_c.oil_press[0] = 1.0f; }
static void set_oil_temp(void) { g_m.mon[1].oil_temp = 116.0f; }
static void set_chip(void) { g_m.mon[0].chip = true; }
static void set_n2_high(void) { g_m.mon[1].n2 = 111.0f; g_c.nr = 107.0f; }
static void set_freewheel(void) { g_m.mon[0].n2 = 106.0f; }
static void set_fuel_press(void) { g_m.mon[1].fuel_press = 0.4f; }
static void set_filter(void) { g_m.mon[0].filter_bypass = true; }
static void set_pump(void) { g_m.fuel.boost_press[1] = false; }
static void set_xfer(void) { g_m.fuel.xfer_press[0] = false; }
static void set_low_level(void) { g_m.fuel.low_level[1] = true; }
static void set_mon_invalid(void) { g_m.mon_ok[0] = false; }
static void set_mon_range(void) { g_m.mon[1].oil_temp = NAN; }
static void set_mgb_press(void) { g_m.dt.mgb_oil_press = 1.4f; }
static void set_mgb_temp(void) { g_m.dt.mgb_oil_temp = 111.0f; }
static void set_mgb_chip(void) { g_m.dt.mgb_chip = true; }
static void set_tgb_chip(void) { g_m.dt.tgb_chip = true; }
static void set_tgb_temp(void) { g_m.dt.tgb_oil_temp = 111.0f; }
static void set_vib_1r(void) { g_m.dt.vib_1r = 0.6f; }
static void set_vib_nr(void) { g_m.dt.vib_nr = 1.1f; }
static void set_vib_tr(void) { g_m.dt.vib_tr_shaft = 0.8f; }
static void set_tr_speed(void) { g_m.dt.tr_speed = 100.0f - FCS_DRV_TR_SPD_DIFF - 1.0f; }
static void set_dt_invalid(void) { g_m.dt_ok = false; }
static void set_dt_range(void) { g_m.dt.mgb_torque = 250.0f; }
static void set_fuel_invalid(void) { g_m.fuel_ok = false; }
static void set_fuel_range(void) { g_m.fuel.qty[HAL_TANK_MAIN] = -20.0f; }

static const mon_case_t k_mon_cases[] = {
    { "ENG 1 OIL PRESS", set_oil_press, 0u, DTE_OIL_PRESS, FCS_DRV_ENG_OIL_P_MS, FLT_ENG_OIL_PRESS, CAS_ENG1_OIL_PRESS },
    { "ENG 2 OIL TEMP", set_oil_temp, 1u, DTE_OIL_TEMP, FCS_DRV_TEMP_MS, FLT_ENG_OIL_TEMP, CAS_ENG2_OIL_TEMP },
    { "ENG 1 CHIP", set_chip, 0u, DTE_CHIP, FCS_DRV_CHIP_MS, FLT_ENG_CHIP, CAS_ENG1_CHIP },
    { "ENG 2 N2 high", set_n2_high, 1u, DTE_N2_HIGH, FCS_DRV_N2_HIGH_MS, FLT_ENG_N2_HIGH, CAS_ENG2_OVSPD },
    { "ENG 1 freewheel", set_freewheel, 0u, DTE_FREEWHEEL, FCS_DRV_FREEWHEEL_MS, FLT_ENG_FREEWHEEL, CAS_COUNT },
    { "FUEL 2 PRESS", set_fuel_press, 1u, DTE_FUEL_PRESS, FCS_DRV_FUEL_P_MS, FLT_FUEL_PRESS, CAS_FUEL2_PRESS },
    { "FUEL 1 FILTER", set_filter, 0u, DTE_FUEL_FILTER, FCS_DRV_DISCRETE_MS, FLT_FUEL_FILTER, CAS_FUEL1_FILTER },
    { "FUEL 2 PUMP", set_pump, 1u, DTE_FUEL_PUMP, FCS_DRV_DISCRETE_MS, FLT_FUEL_PUMP, CAS_FUEL2_PUMP },
    { "XFER PUMP 1", set_xfer, 0u, DTE_XFER_PUMP, FCS_DRV_DISCRETE_MS, FLT_FUEL_XFER, CAS_XFER_PUMP },
    { "supply 2 low level", set_low_level, 1u, DTE_LOW_LEVEL, FCS_DRV_LOW_LEVEL_MS, FLT_FUEL_LOW_LEVEL, CAS_FUEL_LOW },
    { "ENG 1 sensors invalid", set_mon_invalid, 0u, DTE_SENS_INVALID, FCS_DRV_DISCRETE_MS, FLT_ENG_MON_INVALID, CAS_SENSOR_DEGRADED },
    { "ENG 2 reading out of range", set_mon_range, 1u, DTE_SENS_RANGE, FCS_DRV_DISCRETE_MS, FLT_ENG_MON_RANGE, CAS_SENSOR_DEGRADED },
    { "MGB OIL PRESS", set_mgb_press, 0xFFu, DTS_MGB_OIL_PRESS, FCS_DRV_TEMP_MS, FLT_MGB_OIL_PRESS, CAS_MGB_OIL_PRESS },
    { "MGB OIL TEMP", set_mgb_temp, 0xFFu, DTS_MGB_OIL_TEMP, FCS_DRV_TEMP_MS, FLT_MGB_OIL_TEMP, CAS_MGB_OIL_TEMP },
    { "MGB CHIP", set_mgb_chip, 0xFFu, DTS_MGB_CHIP, FCS_DRV_CHIP_MS, FLT_MGB_CHIP, CAS_MGB_CHIP },
    { "TGB CHIP", set_tgb_chip, 0xFFu, DTS_TGB_CHIP, FCS_DRV_CHIP_MS, FLT_TGB_CHIP, CAS_TGB_CHIP },
    { "TGB OIL TEMP", set_tgb_temp, 0xFFu, DTS_TGB_OIL_TEMP, FCS_DRV_TEMP_MS, FLT_TGB_OIL_TEMP, CAS_TGB_OIL_TEMP },
    { "1/rev vibration", set_vib_1r, 0xFFu, DTS_VIB_1R, FCS_DRV_VIB_MS, FLT_VIB_MR_1R, CAS_VIBRATION },
    { "blade-passage vibration", set_vib_nr, 0xFFu, DTS_VIB_NR, FCS_DRV_VIB_MS, FLT_VIB_MR_NR, CAS_VIBRATION },
    { "tail shaft vibration", set_vib_tr, 0xFFu, DTS_VIB_TR, FCS_DRV_VIB_MS, FLT_VIB_TR_SHAFT, CAS_VIBRATION },
    { "tail gearbox speed below the rotor speed", set_tr_speed, 0xFFu, DTS_TR_SPEED, FCS_DRV_TR_SPD_MS, FLT_TR_SPEED_LOW, CAS_TAIL_ROTOR },
    { "transmission sensors invalid", set_dt_invalid, 0xFFu, DTS_DT_SENS_INVALID, FCS_DRV_DISCRETE_MS, FLT_DT_SENS_INVALID, CAS_SENSOR_DEGRADED },
    { "transmission reading out of range", set_dt_range, 0xFFu, DTS_DT_SENS_RANGE, FCS_DRV_DISCRETE_MS, FLT_DT_SENS_RANGE, CAS_SENSOR_DEGRADED },
    { "fuel sensors invalid", set_fuel_invalid, 0xFFu, DTS_FUEL_SENS_INVALID, FCS_DRV_DISCRETE_MS, FLT_FUEL_SENS_INVALID, CAS_SENSOR_DEGRADED },
    { "fuel quantity out of range", set_fuel_range, 0xFFu, DTS_FUEL_SENS_RANGE, FCS_DRV_DISCRETE_MS, FLT_FUEL_SENS_RANGE, CAS_SENSOR_DEGRADED },
};

/* @verifies HLR-FCS-150 HLR-FCS-151 HLR-FCS-152 HLR-FCS-153 HLR-FCS-154 HLR-FCS-155 HLR-FCS-157
 * HLR-FCS-158 HLR-FCS-159 HLR-FCS-160 HLR-FCS-161 HLR-FCS-162 HLR-FCS-164 HLR-FCS-166
 * LLR-FCS-DRV-001 LLR-FCS-DRV-002 LLR-FCS-DRV-003 LLR-FCS-DRV-005 LLR-FCS-DRV-007 LLR-FCS-DRV-008
 * LLR-FCS-DRV-009 LLR-FCS-DRV-010 LLR-FCS-DRV-011 LLR-FCS-DRV-012 LLR-FCS-DRV-013 LLR-FCS-DRV-014
 * LLR-FCS-DRV-015 LLR-FCS-HLT-501 LLR-FCS-CAS-501 LLR-FCS-CAS-502 LLR-FCS-DRV-240 HLR-FCS-230 */
static void t_monitors(void)
{
    unsigned k;
    /* healthy readings: nothing detected, however long */
    mon_healthy();
    mon_run(FCS_HALF_FRAMES(20000u));
    UT_EQ(g_m.st.eng[0] | g_m.st.eng[1] | g_m.st.sys, 0);
    for (k = 0; k < UT_COUNT(k_mon_cases); k++) {
        const mon_case_t *mc = &k_mon_cases[k];
        uint32_t n = FCS_HALF_FRAMES(mc->persist_ms);
        uint16_t bit = (uint16_t)(1u << mc->det);
        uint16_t got;
        mon_healthy();
        mc->set();
        mon_run(n - 1u);
        got = (mc->eng == 0xFFu) ? g_m.st.sys : g_m.st.eng[mc->eng];
        if (got != 0u) printf("    %s: detected before its persistence time\n", mc->name);
        UT_EQ(got, 0);
        mon_run(1u);
        got = (mc->eng == 0xFFu) ? g_m.st.sys : g_m.st.eng[mc->eng];
        if (got != bit) printf("    %s: detections 0x%04x, expected 0x%04x\n", mc->name, got, bit);
        UT_EQ(got, bit);
        /* the other engine (or the engines, for an aircraft detection) see nothing */
        if (mc->eng == 0xFFu) {
            UT_EQ(g_m.st.eng[0] | g_m.st.eng[1], 0);
        } else {
            UT_EQ(g_m.st.eng[1u - mc->eng] | g_m.st.sys, 0);
        }
        /* P2: its own fault code, and its crew alert */
        memset(&g_p2, 0, sizeof(g_p2));
        fcs_dt_report_faults(&g_p2, &g_m.st);
        UT_EQ(g_p2.n_faults, 1);
        UT_ASSERT(fault_on(mc->fault, (mc->eng == 0xFFu) ? 0u : mc->eng));
        if (mc->cas != CAS_COUNT) {
            if (!cas_of(&g_m.st, mc->cas)) printf("    %s: no crew alert\n", mc->name);
            UT_ASSERT(cas_of(&g_m.st, mc->cas));
        }
        /* back to normal: the detection and the fault clear */
        mon_healthy();
        fcs_dt_evaluate(&g_m, &g_c);
        fcs_dt_report_faults(&g_p2, &g_m.st);
        UT_ASSERT(!fault_on(mc->fault, (mc->eng == 0xFFu) ? 0u : mc->eng));
    }
}

/* @verifies HLR-FCS-151 HLR-FCS-153 HLR-FCS-157 HLR-FCS-164 LLR-FCS-DRV-009 LLR-FCS-DRV-013 LLR-FCS-CAS-501 */
static void t_monitor_inhibits(void)
{
    /* engine not running (start, shut down, failed): no oil or fuel pressure alert */
    mon_healthy();
    g_c.running[0] = false;
    g_c.oil_press[0] = 0.0f;
    g_m.mon[0].fuel_press = 0.0f;
    g_m.mon[0].n2 = 30.0f; /* a stopped power turbine is not a freewheel failure either */
    mon_run(FCS_HALF_FRAMES(5000u));
    UT_EQ(g_m.st.eng[0], 0);
    /* running below the monitoring N1 (run-down) */
    mon_healthy();
    g_c.n1[0] = 55.0f;
    g_c.oil_press[0] = 0.5f;
    mon_run(FCS_HALF_FRAMES(5000u));
    UT_EQ(g_m.st.eng[0], 0);
    /* rotor not driven: no gearbox oil pressure alert */
    mon_healthy();
    g_c.nr = 50.0f;
    g_m.dt.mgb_oil_press = 0.5f;
    mon_run(FCS_HALF_FRAMES(5000u));
    UT_EQ(g_m.st.sys, 0);
    /* the main tank nearly empty: the transfer pumps run dry, no alert */
    mon_healthy();
    g_m.fuel.qty[HAL_TANK_MAIN] = 10.0f;
    g_m.fuel.xfer_press[0] = g_m.fuel.xfer_press[1] = false;
    mon_run(FCS_HALF_FRAMES(5000u));
    UT_EQ(g_m.st.eng[0] | g_m.st.eng[1], 0);
    /* engine status not available: no alert at all */
    {
        bool cond[CAS_COUNT];
        fcs_dt_status_t s;
        memset(&s, 0xFF, sizeof(s));
        memset(cond, 0, sizeof(cond));
        fcs_dt_cas(&s, false, cond);
        UT_ASSERT(!cond[CAS_MGB_OIL_PRESS] && !cond[CAS_FUEL_LOW] && !cond[CAS_SENSOR_DEGRADED]);
    }
}

/* @verifies HLR-FCS-163 HLR-FCS-165 HLR-FCS-168 LLR-FCS-FUEL-001 LLR-FCS-FUEL-002 LLR-FCS-FUEL-003
 * LLR-FCS-FUEL-004 LLR-FCS-FUEL-005 */
static void t_fuel_state(void)
{
    const fcs_fuel_state_t *f = &g_m.st.fuel;
    mon_healthy();
    mon_run(1u);
    UT_ASSERT(f->valid && f->endurance_ok && !f->low);
    UT_NEAR(f->qty_kg, 140.0, 1e-4);
    UT_NEAR(f->burn_kgh, 240.0, 1e-4);
    UT_NEAR(f->endurance_min, (140.0 - FCS_DRV_UNUSABLE_KG) / 240.0 * 60.0, 1e-3);
    /* the quantity is filtered: a 20 kg step is followed with a 5 s time constant */
    g_m.fuel.qty[HAL_TANK_MAIN] = 60.0f;
    mon_run(FCS_HALF_FRAMES(5000u));
    UT_NEAR(f->qty_kg, 120.0 + 20.0 * exp(-1.0), 0.3);
    /* the burn is filtered with 10 s */
    g_m.mon[0].fuel_flow = 60.0f;
    mon_run(FCS_HALF_FRAMES(10000u));
    UT_NEAR(f->burn_kgh, 180.0 + 60.0 * exp(-1.0), 0.6);
    /* engines stopped: no endurance */
    g_m.mon[0].fuel_flow = g_m.mon[1].fuel_flow = 0.0f;
    mon_run(FCS_HALF_FRAMES(60000u));
    UT_ASSERT(f->valid && !f->endurance_ok);
    UT_NEAR(f->endurance_min, 0.0, 1e-9);
    /* a flowmeter out of range: no endurance; quantity reading invalid: quantity not valid */
    mon_healthy();
    g_m.mon[1].fuel_flow = 999.0f;
    mon_run(2u);
    UT_ASSERT(f->valid && !f->endurance_ok);
    mon_healthy();
    g_m.fuel_ok = false;
    mon_run(2u);
    UT_ASSERT(!f->valid && !f->endurance_ok);
    /* endurance limited to 999 min */
    mon_healthy();
    g_m.mon[0].fuel_flow = g_m.mon[1].fuel_flow = 10.5f;
    g_m.fuel.qty[HAL_TANK_MAIN] = 500.0f;
    mon_run(1u);
    UT_NEAR(f->endurance_min, FCS_DRV_ENDURANCE_MAX_MIN, 1e-3);
    /* FUEL LOW: below 50 kg for 10 s */
    mon_healthy();
    g_m.fuel.qty[HAL_TANK_MAIN] = 0.0f;
    g_m.fuel.qty[HAL_TANK_SUPPLY1] = g_m.fuel.qty[HAL_TANK_SUPPLY2] = 24.0f;
    mon_run(FCS_HALF_FRAMES(FCS_DRV_FUEL_LOW_MS) - 1u);
    UT_ASSERT(!f->low);
    mon_run(1u);
    UT_ASSERT(f->low && (g_m.st.sys == (1u << DTS_FUEL_LOW)));
    UT_ASSERT(cas_of(&g_m.st, CAS_FUEL_LOW));
    UT_NEAR(f->endurance_min, (48.0 - FCS_DRV_UNUSABLE_KG) / 240.0 * 60.0, 1e-3);
}

/* @verifies HLR-FCS-165 LLR-FCS-FUEL-006 LLR-FCS-DRV-013 */
static void t_fuel_leak(void)
{
    const float burn = 240.0f;
    const float dt = FCS_DT_HALF;
    float q = 140.0f;
    uint32_t k;
    bool seen = false;
    /* fuel used at the measured burn only: no leak, however long */
    mon_healthy();
    for (k = 0u; k < FCS_HALF_FRAMES(120000u); k++) {
        q -= burn * dt / 3600.0f;
        g_m.fuel.qty[HAL_TANK_MAIN] = q - 60.0f;
        fcs_dt_evaluate(&g_m, &g_c);
        seen = seen || ((g_m.st.sys & (1u << DTS_FUEL_LEAK)) != 0u);
    }
    UT_ASSERT(!seen);
    /* 150 kg/h more than the engines burn: confirmed after three 15 s windows */
    mon_healthy();
    q = 140.0f;
    for (k = 0u; k < FCS_HALF_FRAMES(70000u) && !seen; k++) {
        q -= (burn + 150.0f) * dt / 3600.0f;
        g_m.fuel.qty[HAL_TANK_MAIN] = q - 60.0f;
        fcs_dt_evaluate(&g_m, &g_c);
        seen = (g_m.st.sys & (1u << DTS_FUEL_LEAK)) != 0u;
    }
    printf("    150 kg/h leak confirmed after %.1f s\n", (double)k * (double)dt);
    UT_ASSERT(seen);
    /* three windows in a row: 45 s, or 60 s when the first window is still in the filter lag */
    UT_ASSERT((float)k * dt > 2.5f * FCS_DRV_LEAK_WINDOW_S && (float)k * dt < 4.0f * FCS_DRV_LEAK_WINDOW_S + 0.1f);
    UT_ASSERT(cas_of(&g_m.st, CAS_FUEL_LEAK));
}

/* @verifies HLR-FCS-155 HLR-FCS-156 LLR-FCS-ENG-501 LLR-FCS-ENG-502 LLR-FCS-ENG-503 LLR-FCS-DRV-005 */
static void t_overspeed_and_topping(void)
{
    uint32_t frames = FCS_FRAMES(FCS_DRV_N2_TRIP_MS);
    uint32_t k;
    mon_healthy();
    /* below the trip: never */
    g_m.mon[0].n2 = 117.0f;
    for (k = 0u; k < 100u; k++) UT_ASSERT(!fcs_dt_overspeed(&g_m, 0u, true, false));
    /* above it: on the frame its persistence is reached, once */
    g_m.mon[0].n2 = 119.0f;
    for (k = 1u; k < frames; k++) UT_ASSERT(!fcs_dt_overspeed(&g_m, 0u, true, false));
    UT_ASSERT(fcs_dt_overspeed(&g_m, 0u, true, false));
    UT_ASSERT(!fcs_dt_overspeed(&g_m, 0u, true, false));
    UT_ASSERT(g_m.osp_trip[0]);
    mon_run(1u);
    UT_ASSERT((g_m.st.eng[0] & (1u << DTE_OSP_TRIP)) != 0u);
    UT_ASSERT(cas_of(&g_m.st, CAS_ENG1_OVSPD));
    /* the latch clears in OFF */
    (void)fcs_dt_overspeed(&g_m, 0u, false, true);
    UT_ASSERT(!g_m.osp_trip[0]);
    /* not armed (last engine in flight), or N2 not usable: no trip */
    for (k = 0u; k < 100u; k++) UT_ASSERT(!fcs_dt_overspeed(&g_m, 0u, false, false));
    g_m.mon_ok[1] = false;
    g_m.mon[1].n2 = 150.0f;
    for (k = 0u; k < 100u; k++) UT_ASSERT(!fcs_dt_overspeed(&g_m, 1u, true, false));
    g_m.mon_ok[1] = true;
    g_m.mon[1].n2 = 200.0f; /* out of range */
    for (k = 0u; k < 100u; k++) UT_ASSERT(!fcs_dt_overspeed(&g_m, 1u, true, false));
    UT_ASSERT(!fcs_dt_overspeed(&g_m, 2u, true, false));
    /* N2 topping: no limit at or below 108 %, then the fuel comes down */
    g_m.mon[1].n2 = 108.0f;
    UT_NEAR(fcs_dt_n2_topping(&g_m, 1u, 0.6f), FCS_DRV_WF_MAX, 1e-9);
    g_m.mon[1].n2 = 110.0f;
    UT_NEAR(fcs_dt_n2_topping(&g_m, 1u, 0.6f), 0.6f - 2.0f * FCS_DRV_K_N2_TOP, 1e-6);
    g_m.mon_ok[1] = false;
    UT_NEAR(fcs_dt_n2_topping(&g_m, 1u, 0.6f), FCS_DRV_WF_MAX, 1e-9);
}

/* @verifies HLR-FCS-166 HLR-FCS-167 LLR-FCS-HLT-501 LLR-FCS-DRV-016 */
static void t_fault_codes_and_telemetry(void)
{
    fcs_dt_status_t s;
    fcs_dt_tlm_t t;
    const float oil[HAL_ENGINES] = { 3.9f, 1.0f };
    uint8_t i, j;
    /* every detection at once: each has its own fault (code, detail) */
    memset(&s, 0, sizeof(s));
    s.eng[0] = s.eng[1] = (uint16_t)((1u << DTE_COUNT) - 1u);
    s.sys = (uint16_t)((1u << DTS_COUNT) - 1u);
    memset(&g_p2, 0, sizeof(g_p2));
    fcs_dt_report_faults(&g_p2, &s);
    UT_EQ(g_p2.n_faults, 2 * DTE_COUNT + DTS_COUNT);
    for (i = 0u; i < g_p2.n_faults; i++) {
        UT_ASSERT(g_p2.faults[i].active);
        UT_ASSERT((g_p2.faults[i].code >= 150u && g_p2.faults[i].code <= 183u) ||
                  (g_p2.faults[i].code == (fcs_fault_code_t)FLT_TR_SPEED_LOW)); /* the drive-train codes, and 242 */
        for (j = (uint8_t)(i + 1u); j < g_p2.n_faults; j++) {
            UT_ASSERT(g_p2.faults[i].code != g_p2.faults[j].code || g_p2.faults[i].detail != g_p2.faults[j].detail);
        }
    }
    memset(&s, 0, sizeof(s));
    fcs_dt_report_faults(&g_p2, &s);
    for (i = 0u; i < g_p2.n_faults; i++) UT_ASSERT(!g_p2.faults[i].active);
    /* telemetry: readings, discretes and the result */
    mon_healthy();
    g_m.mon[1].chip = true;
    g_m.dt.tgb_chip = true;
    g_m.fuel.low_level[0] = true;
    g_m.fuel.boost_press[1] = false;
    mon_run(1u);
    fcs_dt_telemetry(&g_m, oil, &t);
    UT_NEAR(t.n2[0], 100.0, 1e-6);
    UT_NEAR(t.oil_press[1], 1.0, 1e-6);
    UT_NEAR(t.mgb_press, 4.0, 1e-6);
    UT_NEAR(t.vib[1], 0.3, 1e-6);
    UT_NEAR(t.qty[HAL_TANK_MAIN], 80.0, 1e-6);
    UT_EQ(t.discretes, DTD_CHIP_ENG2 | DTD_CHIP_TGB | DTD_BOOST1 | DTD_XFER1 | DTD_XFER2 | DTD_LOW1);
    UT_NEAR(t.st.fuel.qty_kg, 140.0, 1e-4);
}

void suite_drivetrain(void);
void suite_drivetrain(void)
{
    static const ut_case_t cases[] = {
        { "drive train model: cruise burn, transfer, mass", t_model_cruise },
        { "drive train model: starvation flames the engine out", t_model_starvation },
        { "drive train model: boost pump failure, suction feed", t_model_boost_pump },
        { "drive train model: filter clogging, transfer pump failure", t_model_filter_and_transfer },
        { "drive train model: low level, tanks run dry", t_model_low_level_and_empty },
        { "drive train model: freewheel overrun and slip", t_model_freewheel },
        { "drive train model: engine oil leak and seizure, oil cooler", t_model_engine_oil },
        { "drive train model: MGB oil loss, time to failure", t_model_mgb_oil_loss },
        { "drive train model: chip detectors and distress", t_model_chips },
        { "drive train model: rotor and tail shaft vibration", t_model_vibration },
        { "drive train model: rotor brake torque, heating, damage and failure", t_drivetrain_rotor_brake },
        { "drive train model: sensors and fuel leak", t_model_sensors_and_leak },
        { "drive train monitors: persistence, faults, alerts", t_monitors },
        { "drive train monitors: inhibits", t_monitor_inhibits },
        { "fuel state: quantity, burn, endurance, FUEL LOW", t_fuel_state },
        { "fuel leak detection", t_fuel_leak },
        { "N2 overspeed trip and topping", t_overspeed_and_topping },
        { "drive train fault codes and telemetry", t_fault_codes_and_telemetry },
    };
    (void)ut_run("Drive train, engine oil and fuel", cases, UT_COUNT(cases));
}
