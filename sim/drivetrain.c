/**
 * @file drivetrain.c
 * @brief Drive-train, engine-oil and fuel-system model. See drivetrain.h; constants with their
 *        units and sources are in drivetrain_params.h.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "drivetrain.h"
#include "drivetrain_params.h"
#include "phys_params.h"

static double clampd(double v, double lo, double hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

/** Uniform random number in (0, 1) (xorshift32). */
static double rnd01(uint32_t *s)
{
    uint32_t x = *s;
    x ^= x << SIM_XS32_A;
    x ^= x >> SIM_XS32_B;
    x ^= x << SIM_XS32_C;
    *s = (x != 0u) ? x : DT_RNG_SEED;
    return ((double)(x >> SIM_XS32_DROP) + SIM_XS32_MID) / SIM_XS32_SCALE;
}

/** Standard normal random number (Box-Muller). */
static double gauss(uint32_t *s)
{
    double u1 = rnd01(s);
    double u2 = rnd01(s);
    return sqrt(-SIM_BOX_MULLER_K * log(u1)) * cos(PHYS_TWO_PI * u2);
}

/** Outside air temperature at the aircraft from the temperature ratio of the inputs, deg C. */
static double oat_of(const heli_in_t *in)
{
    double theta = (in->theta > 0.0) ? in->theta : 1.0;
    return theta * DT_ISA_T0_K - DT_C_TO_K;
}

/** Supply tank of an engine. */
static int supply(int i)
{
    return (i == 0) ? HAL_TANK_SUPPLY1 : HAL_TANK_SUPPLY2;
}

/** Put kg of fuel on board: supply tanks first (the transfer pumps keep them full), the rest in
    the main tank. */
static void fill_tanks(drivetrain_t *d, double kg)
{
    double sup = clampd((1.0 / DT_SUPPLY_TANKS) * kg, 0.0, DT_SUPPLY_CAP_KG);
    d->tank[HAL_TANK_SUPPLY1] = sup;
    d->tank[HAL_TANK_SUPPLY2] = sup;
    d->tank[HAL_TANK_MAIN] = clampd(kg - DT_SUPPLY_TANKS * sup, 0.0, DT_MAIN_CAP_KG);
}

/** Power absorbed by an unloaded power turbine at n2 %, W. */
static double pt_drag(double n2)
{
    double r = n2 / PHYS_PERCENT;
    return DT_PT_DRAG_W * r * r * r;
}

/** Filter differential pressure, bar. */
static double filter_dp(const drivetrain_t *d, int i)
{
    return DT_FILTER_DP_CLEAN + (DT_FILTER_DP_BYPASS - DT_FILTER_DP_CLEAN) * d->clog[i];
}

/** Engine oil temperature the oil tends to, deg C. */
static double oil_t_eq(const drivetrain_t *d, int i, double n1, double power, double oat, double f_qty)
{
    double t = oat;
    if (n1 > DT_OIL_LEAK_N1) {
        t += DT_OIL_T_RISE_IDLE * clampd(n1 / DT_OIL_T_IDLE_N1, 0.0, 1.0) +
             DT_OIL_T_RISE_POWER * power / DT_OIL_P_REF_W + DT_OIL_T_DISTRESS * d->eng_distress[i] +
             DT_OIL_T_DRY * (1.0 - f_qty);
        if (d->f.oil_hot[i]) {
            t += DT_OIL_T_COOLER_FAIL;
        }
    }
    return t;
}

/** Main gearbox oil temperature the oil tends to with oil pressure, deg C. */
static double mgb_t_eq(const drivetrain_t *d, double nrf, double p_total, double oat)
{
    return oat + DT_MGB_T_RISE_IDLE * nrf + DT_MGB_T_RISE_POWER * p_total / DT_MGB_P_REF_W +
           DT_MGB_T_DISTRESS * d->mgb_distress;
}

/** Tail gearbox oil temperature the oil tends to, deg C. */
static double tgb_t_eq(const drivetrain_t *d, double nrf, double p_total, double oat)
{
    return oat + DT_TGB_T_RISE_IDLE * nrf + DT_TGB_T_RISE_POWER * p_total / DT_MGB_P_REF_W +
           DT_TGB_T_DISTRESS * d->tgb_distress;
}

void drivetrain_init(drivetrain_t *d)
{
    int l, k;
    memset(d, 0, sizeof(*d));
    d->rng = DT_RNG_SEED;
    for (l = 0; l < (int)HAL_LANES; l++) {
        for (k = 0; k < DT_BIAS_N; k++) {
            d->lane_bias[l][k] = gauss(&d->rng);
        }
    }
    d->load_kg = DT_FUEL_DEFAULT_KG;
    fill_tanks(d, d->load_kg);
}

void drivetrain_set_load(drivetrain_t *d, double kg, bool now)
{
    d->load_kg = clampd(kg, 0.0, DT_FUEL_DEFAULT_KG);
    if (now) {
        fill_tanks(d, d->load_kg);
    }
}

void drivetrain_clear_faults(drivetrain_t *d)
{
    int i;
    memset(&d->f, 0, sizeof(d->f));
    for (i = 0; i < HELI_ENGINES; i++) {
        d->clog[i] = 0.0;
        d->starve_t[i] = 0.0;
        d->fuel_out[i] = false;
        d->oil_qty[i] = DT_OIL_QTY_FULL_L;
        d->dry_t[i] = 0.0;
        d->eng_distress[i] = 0.0;
        d->bearing_failed[i] = false;
        d->seized[i] = false;
    }
    d->mgb_distress = 0.0;
    d->tgb_distress = 0.0;
    d->mgb_pump_failed = false;
    d->mgb_failed = false;
    d->tgb_failed = false;
    d->tr_shaft_t = 0.0;
    d->tr_shaft_failed = false;
    d->rbrk_damaged = false;
    d->rbrk_failed = false;
    d->rbrk_temp = d->rbrk_oat; /* new disc and pads */
}

void drivetrain_start(drivetrain_t *d, const heli_t *h, const heli_in_t *in)
{
    double oat = oat_of(in);
    double nr = heli_nr(h);
    double nrf = clampd(nr / PHYS_PERCENT, 0.0, DT_NR_MAX_FRAC);
    double p_total = 0.0;
    int i;
    drivetrain_clear_faults(d);
    fill_tanks(d, d->load_kg);
    d->used_kg = 0.0;
    d->leaked_kg = 0.0;
    for (i = 0; i < HELI_ENGINES; i++) {
        const heli_engine_t *e = &h->eng[i];
        d->n2[i] = e->lit ? nr : 0.0;
        d->engaged[i] = e->lit || (nr < DT_NR_STOPPED);
        /* a running engine starts at its trimmed fuel flow, so the first EIU frames report it */
        d->ff_kgh[i] = (e->lit && in->fuel_valve[i]) ? clampd(in->wf[i], 0.0, 1.0) * DT_FF_MAX_KGH : 0.0;
        d->xfer_kgh[i] = 0.0;
        d->fuel_press[i] = DT_BOOST_PRESS_BAR - DT_FILTER_DP_CLEAN;
        d->oil_press[i] = e->lit ? DT_OIL_PRESS_PER_N1 * e->n1 / PHYS_PERCENT : 0.0;
        d->oil_temp[i] = e->lit ? oil_t_eq(d, i, e->n1, e->power, oat, 1.0) : oat;
        p_total += e->power;
    }
    d->mgb_press = DT_MGB_PRESS_BAR * nrf;
    d->mgb_temp = (nr > DT_NR_STOPPED) ? mgb_t_eq(d, nrf, p_total, oat) : oat;
    d->tgb_temp = (nr > DT_NR_STOPPED) ? tgb_t_eq(d, nrf, p_total, oat) : oat;
    d->mgb_tq = 0.0;
    d->vib_1r = d->vib_nr = d->vib_tr = 0.0;
    d->rbrk_apply = d->rbrk_lever ? 1.0 : 0.0;
    d->rbrk_nm = 0.0;
    d->rbrk_temp = oat;
    d->rbrk_oat = oat;
    d->rbrk_energy_j = 0.0;
    d->rbrk_nr_applied = 0.0;
}

void drivetrain_rotor_brake(drivetrain_t *d, bool applied)
{
    d->rbrk_lever = applied;
}

/** Fuel feed, fuel flow, tank contents, transfer and leak. */
static void fuel_step(drivetrain_t *d, const heli_in_t *in, double dt)
{
    double delta = (in->delta > 0.0) ? in->delta : 1.0;
    int i;
    for (i = 0; i < HELI_ENGINES; i++) {
        int s = supply(i);
        bool boost = !d->f.boost_fail[i] && (d->tank[s] > 0.0);
        bool feed = (d->tank[s] > 0.0) && !d->f.starve[i] && (boost || (delta >= DT_SUCTION_DELTA_MIN));
        double demand = in->fuel_valve[i] ? clampd(in->wf[i], 0.0, 1.0) : 0.0;
        double p_tgt = 0.0;
        double burn;
        if (d->f.filter_clog[i]) {
            d->clog[i] = clampd(d->clog[i] + dt / DT_FILTER_CLOG_S, 0.0, 1.0);
        }
        if (feed) {
            p_tgt = (boost ? DT_BOOST_PRESS_BAR : DT_SUCTION_PRESS_BAR) - filter_dp(d, i);
            p_tgt = (p_tgt > 0.0) ? p_tgt : 0.0;
            d->starve_t[i] = 0.0;
        } else if (demand > 0.0) {
            d->starve_t[i] += dt;
        } else {
            /* no flow: the line keeps its fuel */
        }
        d->fuel_press[i] += (p_tgt - d->fuel_press[i]) * dt / DT_FUEL_PRESS_TAU_S;
        d->fuel_out[i] = !feed && (d->starve_t[i] >= DT_STARVE_DELAY_S);
        d->ff_kgh[i] = (d->fuel_out[i] || d->seized[i]) ? 0.0 : demand * DT_FF_MAX_KGH;
        burn = d->ff_kgh[i] * dt / PHYS_S_PER_H;
        burn = (burn < d->tank[s]) ? burn : d->tank[s];
        d->tank[s] -= burn;
        d->used_kg += burn;
    }
    for (i = 0; i < HELI_ENGINES; i++) {
        int s = supply(i);
        double q = 0.0;
        if (!d->f.xfer_fail[i] && (d->tank[HAL_TANK_MAIN] > DT_MAIN_UNUSABLE_KG)) {
            q = DT_XFER_CAP_KGH * dt / PHYS_S_PER_H;
            q = (q < DT_SUPPLY_CAP_KG - d->tank[s]) ? q : DT_SUPPLY_CAP_KG - d->tank[s];
            q = (q < d->tank[HAL_TANK_MAIN] - DT_MAIN_UNUSABLE_KG) ? q : d->tank[HAL_TANK_MAIN] - DT_MAIN_UNUSABLE_KG;
            q = (q > 0.0) ? q : 0.0;
        }
        d->tank[HAL_TANK_MAIN] -= q;
        d->tank[s] += q;
        d->xfer_kgh[i] = q * PHYS_S_PER_H / dt;
    }
    if (d->f.leak_kgh > 0.0) {
        double q = d->f.leak_kgh * dt / PHYS_S_PER_H;
        q = (q < d->tank[HAL_TANK_MAIN]) ? q : d->tank[HAL_TANK_MAIN];
        d->tank[HAL_TANK_MAIN] -= q;
        d->leaked_kg += q;
    }
}

/** Power turbines and freewheels. */
static void n2_step(drivetrain_t *d, const heli_t *h, double nr, double dt)
{
    int i;
    for (i = 0; i < HELI_ENGINES; i++) {
        double p = h->eng[i].power;
        bool slip = d->f.freewheel[i] || d->mgb_failed;
        if (d->engaged[i] && (slip || (p < pt_drag(nr)))) {
            d->engaged[i] = false;
        }
        if (d->engaged[i]) {
            d->n2[i] = nr;
        } else {
            double w = d->n2[i] / PHYS_PERCENT * DT_OMEGA0;
            double wmin = DT_PT_OMEGA_MIN_FRAC * DT_OMEGA0;
            double acc = (p - pt_drag(d->n2[i])) / (DT_PT_INERTIA * ((w > wmin) ? w : wmin));
            d->n2[i] = clampd(d->n2[i] + acc * dt * PHYS_PERCENT / DT_OMEGA0, 0.0, DT_N2_MAX);
            if (!slip && (d->n2[i] >= nr) && (p >= pt_drag(nr))) {
                d->n2[i] = nr;
                d->engaged[i] = true;
            }
        }
    }
}

/** Engine oil systems, bearing distress and seizure. */
static void oil_step(drivetrain_t *d, const heli_t *h, double oat, double dt)
{
    int i;
    for (i = 0; i < HELI_ENGINES; i++) {
        double n1 = h->eng[i].n1;
        bool turning = n1 > DT_OIL_LEAK_N1;
        double f_qty, f_t, p_tgt, t_eq;
        if (d->f.oil_leak[i] && turning) {
            d->oil_qty[i] = clampd(d->oil_qty[i] - DT_OIL_LEAK_LPM / PHYS_S_PER_MIN * dt, 0.0,
                                   DT_OIL_QTY_FULL_L);
        }
        if (d->f.chip_eng[i] && turning && !d->bearing_failed[i]) {
            d->eng_distress[i] = clampd(d->eng_distress[i] + dt / DT_ENG_CHIP_FAIL_S, 0.0, 1.0);
            d->bearing_failed[i] = d->eng_distress[i] >= 1.0;
        }
        f_qty = clampd((d->oil_qty[i] - DT_OIL_QTY_EMPTY_L) / (DT_OIL_QTY_LOW_L - DT_OIL_QTY_EMPTY_L), 0.0, 1.0);
        if (d->bearing_failed[i]) {
            f_qty = 0.0;
        }
        f_t = clampd(1.0 - DT_OIL_P_TEMP_COEF * (d->oil_temp[i] - DT_OIL_T_VISC), DT_OIL_P_TEMP_MIN, 1.0);
        p_tgt = d->seized[i] ? 0.0
                             : DT_OIL_PRESS_PER_N1 * clampd(n1, 0.0, PHYS_PERCENT * DT_NR_MAX_FRAC) / PHYS_PERCENT *
                                   f_qty * f_t;
        d->oil_press[i] += (p_tgt - d->oil_press[i]) * dt / DT_OIL_PRESS_TAU_S;
        t_eq = oil_t_eq(d, i, n1, h->eng[i].power, oat, f_qty);
        d->oil_temp[i] += (t_eq - d->oil_temp[i]) * dt / (turning ? DT_OIL_T_TAU_S : DT_OIL_T_TAU_COOL_S);
        if ((n1 > DT_OIL_DRY_N1) && (d->oil_press[i] < DT_OIL_P_DRY_BAR)) {
            d->dry_t[i] += dt;
        }
        if (d->dry_t[i] >= DT_OIL_DRY_RUN_S) {
            d->seized[i] = true;
        }
    }
}

/** Main and tail gearboxes and vibration. */
static void gearbox_step(drivetrain_t *d, const heli_t *h, double nr, double oat, double dt)
{
    double nrf = clampd(nr / PHYS_PERCENT, 0.0, DT_NR_MAX_FRAC);
    double om = h->omega;
    double p_total = 0.0;
    bool lost;
    double p_tgt, v, vr, nr2;
    int i;
    for (i = 0; i < HELI_ENGINES; i++) {
        if (!d->f.freewheel[i] && !d->mgb_failed) {
            p_total += h->eng[i].power;
        }
    }
    om = (om > HELI_OMEGA_ENG_MIN_FRAC * DT_OMEGA0) ? om : HELI_OMEGA_ENG_MIN_FRAC * DT_OMEGA0;
    /* 100 %: both engines at maximum continuous power */
    d->mgb_tq = PHYS_PERCENT * (p_total / om) / (HELI_ENGINES * DT_P_MCP_W / DT_OMEGA0);
    if (d->f.chip_mgb && (nr > DT_NR_TURNING) && !d->mgb_pump_failed) {
        d->mgb_distress = clampd(d->mgb_distress + dt / DT_MGB_CHIP_FAIL_S, 0.0, 1.0);
        d->mgb_pump_failed = d->mgb_distress >= 1.0;
    }
    lost = d->f.mgb_oil_loss || d->mgb_pump_failed;
    p_tgt = DT_MGB_PRESS_BAR * nrf * (lost ? DT_MGB_PRESS_LOSS : 1.0);
    d->mgb_press += (p_tgt - d->mgb_press) * dt / DT_MGB_PRESS_TAU_S;
    if (lost && (nr > DT_NR_STOPPED)) {
        double t_eq = oat + DT_MGB_T_RISE_IDLE * nrf + DT_MGB_T_DRY_RISE * p_total / DT_MGB_P_REF_W;
        d->mgb_temp += (t_eq - d->mgb_temp) * dt / DT_MGB_T_DRY_TAU_S;
    } else {
        d->mgb_temp += (mgb_t_eq(d, nrf, p_total, oat) - d->mgb_temp) * dt / DT_MGB_T_TAU_S;
    }
    if (d->mgb_temp >= DT_MGB_T_SEIZE) {
        d->mgb_failed = true;
    }
    if (d->f.chip_tgb && (nr > DT_NR_TURNING) && !d->tgb_failed) {
        d->tgb_distress = clampd(d->tgb_distress + dt / DT_TGB_CHIP_FAIL_S, 0.0, 1.0);
        d->tgb_failed = d->tgb_distress >= 1.0;
    }
    d->tgb_temp += (tgb_t_eq(d, nrf, p_total, oat) - d->tgb_temp) * dt / DT_TGB_T_TAU_S;

    v = h->tas;
    vr = v / DT_VIB_V_REF;
    nr2 = nrf * nrf;
    d->vib_1r = nr2 * (DT_VIB_1R_BASE + DT_VIB_1R_SPEED * vr * vr + (d->f.vib_mr ? DT_VIB_1R_FAULT : 0.0));
    d->vib_nr = nr2 * (DT_VIB_NR_BASE +
                       DT_VIB_NR_TRANS * exp(-((v - DT_VIB_V_TRANS) / DT_VIB_TRANS_WIDTH) *
                                             ((v - DT_VIB_V_TRANS) / DT_VIB_TRANS_WIDTH)) +
                       DT_VIB_NR_SPEED * vr * vr);
    if (d->f.vib_tr && !d->tr_shaft_failed && (nr > DT_NR_TURNING)) {
        d->tr_shaft_t += dt;
    }
    d->vib_tr = nr2 * (DT_VIB_TR_BASE + DT_VIB_TR_GROWTH * d->tr_shaft_t + DT_VIB_TR_DISTRESS * d->tgb_distress);
    if (d->vib_tr >= DT_VIB_TR_FAIL) {
        d->tr_shaft_failed = true;
    }
}

/** Rotor brake: pads, torque from the disc temperature, heating by the slip power, cooling. */
static void rbrk_step(drivetrain_t *d, const heli_t *h, double nr, double oat, double dt)
{
    double target = d->rbrk_lever ? 1.0 : 0.0;
    double fade, q;
    bool was = d->rbrk_apply > DT_RBRK_APPLIED;
    d->rbrk_oat = oat;
    d->rbrk_apply += (target - d->rbrk_apply) * clampd(dt / DT_RBRK_APPLY_TAU_S, 0.0, 1.0);
    if (!was && (d->rbrk_apply > DT_RBRK_APPLIED)) {
        d->rbrk_nr_applied = nr;
    }
    fade = 1.0 - (1.0 - DT_RBRK_FADE_MIN) *
                     clampd((d->rbrk_temp - DT_RBRK_T_FADE) / (DT_RBRK_T_FADE_END - DT_RBRK_T_FADE), 0.0, 1.0);
    q = DT_RBRK_Q_MAX_NM * d->rbrk_apply * fade;
    if (d->rbrk_damaged) {
        q *= DT_RBRK_DAMAGED_FRAC;
    }
    d->rbrk_nm = d->rbrk_failed ? 0.0 : q;
    /* slip power heats the disc; it cools to the outside air */
    d->rbrk_energy_j += d->rbrk_nm * h->omega * dt;
    d->rbrk_temp += (d->rbrk_nm * h->omega / DT_RBRK_DISC_J_PER_K - (d->rbrk_temp - oat) / DT_RBRK_COOL_TAU_S) * dt;
    d->rbrk_damaged = d->rbrk_damaged || (d->rbrk_temp >= DT_RBRK_T_DAMAGE);
    d->rbrk_failed = d->rbrk_failed || (d->rbrk_temp >= DT_RBRK_T_FAIL);
}

void drivetrain_step(drivetrain_t *d, const heli_t *h, const heli_in_t *in, double dt)
{
    double oat = oat_of(in);
    double nr = heli_nr(h);
    fuel_step(d, in, dt);
    n2_step(d, h, nr, dt);
    oil_step(d, h, oat, dt);
    gearbox_step(d, h, nr, oat, dt);
    rbrk_step(d, h, nr, oat, dt);
}

void drivetrain_apply(const drivetrain_t *d, heli_in_t *in)
{
    int i;
    in->mass = drivetrain_mass(d);
    for (i = 0; i < HELI_ENGINES; i++) {
        in->flameout[i] = in->flameout[i] || d->fuel_out[i] || d->seized[i];
        in->drive_lost[i] = d->f.freewheel[i] || d->mgb_failed;
    }
    in->tr_drive_fail = in->tr_drive_fail || d->tgb_failed || d->tr_shaft_failed || d->mgb_failed;
    in->rotor_brake_nm = d->rbrk_nm;
}

double drivetrain_fuel(const drivetrain_t *d)
{
    return d->tank[HAL_TANK_MAIN] + d->tank[HAL_TANK_SUPPLY1] + d->tank[HAL_TANK_SUPPLY2];
}

double drivetrain_mass(const drivetrain_t *d)
{
    return DT_ZFM_KG + drivetrain_fuel(d);
}

int drivetrain_injected(const drivetrain_t *d, char out[][DT_INJ_TEXT], int max)
{
    const dt_faults_t *f = &d->f;
    int n = 0, i;
#define DT_ADD(...)                                                  \
    do {                                                             \
        if (n < max) snprintf(out[n++], DT_INJ_TEXT, __VA_ARGS__);   \
    } while (0)
    if (f->leak_kgh > 0.0) DT_ADD("fuel main leak %.0f", f->leak_kgh);
    for (i = 0; i < HELI_ENGINES; i++) {
        if (f->boost_fail[i]) DT_ADD("fuel %d pump", i + 1);
        if (f->xfer_fail[i]) DT_ADD("fuel %d xfer", i + 1);
        if (f->filter_clog[i]) DT_ADD("fuel %d filter", i + 1);
        if (f->starve[i]) DT_ADD("fuel %d starve", i + 1);
        if (f->oil_leak[i]) DT_ADD("oil %d leak", i + 1);
        if (f->oil_hot[i]) DT_ADD("oil %d hot", i + 1);
        if (f->chip_eng[i]) DT_ADD("chip eng%d on", i + 1);
        if (f->freewheel[i]) DT_ADD("freewheel %d slip", i + 1);
    }
    if (f->mgb_oil_loss) DT_ADD("oil mgb loss");
    if (f->chip_mgb) DT_ADD("chip mgb on");
    if (f->chip_tgb) DT_ADD("chip tgb on");
    if (f->vib_mr) DT_ADD("vib mr on");
    if (f->vib_tr) DT_ADD("vib tr on");
#undef DT_ADD
    return n;
}

void drivetrain_sensors(drivetrain_t *d, uint8_t lane, const heli_t *h, hal_engine_mon_t mon[HAL_ENGINES],
                        hal_drivetrain_t *dt, hal_fuel_t *fuel)
{
    const double *b = d->lane_bias[(lane < HAL_LANES) ? lane : 0u];
    uint32_t *r = &d->rng;
    int i, k;
    for (i = 0; i < HELI_ENGINES; i++) {
        double ff = d->ff_kgh[i] * (1.0 + DT_SB_FF * b[DT_BIAS_FF]) + DT_SN_FF * gauss(r);
        mon[i].n2 = (float)(d->n2[i] + DT_SN_N2 * gauss(r));
        mon[i].fuel_flow = (float)((ff > 0.0) ? ff : 0.0);
        mon[i].fuel_press = (float)(d->fuel_press[i] + DT_SN_PRESS * gauss(r));
        mon[i].oil_temp = (float)(d->oil_temp[i] + DT_SN_TEMP * gauss(r));
        mon[i].chip = d->f.chip_eng[i];
        mon[i].filter_bypass = filter_dp(d, i) > DT_FILTER_DP_IMPENDING;
    }
    dt->mgb_oil_press = (float)(d->mgb_press + DT_SN_MGB_PRESS * gauss(r));
    dt->mgb_oil_temp = (float)(d->mgb_temp + DT_SN_TEMP * gauss(r));
    dt->tgb_oil_temp = (float)(d->tgb_temp + DT_SN_TEMP * gauss(r));
    dt->mgb_torque = (float)(d->mgb_tq + DT_SN_TQ * gauss(r));
    dt->vib_1r = (float)fabs(d->vib_1r + DT_SN_VIB * gauss(r));
    dt->vib_nr = (float)fabs(d->vib_nr + DT_SN_VIB * gauss(r));
    dt->vib_tr_shaft = (float)fabs(d->vib_tr + DT_SN_VIB * gauss(r));
    dt->tr_speed = (float)fabs(heli_nr(h) * h->tr_spd + DT_SN_N2 * gauss(r));
    dt->mgb_chip = d->f.chip_mgb;
    dt->tgb_chip = d->f.chip_tgb;
    for (k = 0; k < (int)HAL_FUEL_TANKS; k++) {
        fuel->qty[k] = (float)(d->tank[k] * (1.0 + DT_SB_QTY * b[DT_BIAS_QTY]) + DT_SN_QTY * gauss(r));
    }
    for (i = 0; i < HELI_ENGINES; i++) {
        int s = supply(i);
        fuel->low_level[i] = d->tank[s] < DT_LOW_LEVEL_KG;
        fuel->boost_press[i] = !d->f.boost_fail[i] && (d->tank[s] > 0.0);
        fuel->xfer_press[i] = !d->f.xfer_fail[i] && (d->tank[HAL_TANK_MAIN] > DT_MAIN_UNUSABLE_KG);
    }
}
