/**
 * @file elec.c
 * @brief Electrical power system model (see elec.h and docs/design/electrical-power.md).
 *
 * Each step:
 * 1. the control logic commands every contactor from the switches, the generator speeds, the
 *    trips and the injected failures; a contactor follows its command after ELEC_CONTACTOR_S;
 * 2. the network of the four buses is solved for its voltages (nodal analysis, with the feeder
 *    diodes and the limits of the sources as states that are iterated until they settle);
 * 3. the protection timers run on the currents and voltages found and trip contactors;
 * 4. the battery is charged or discharged;
 * 5. the power supply of each consumer follows its input voltage, with its hold-up time.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "commands_params.h"
#include "elec.h"
#include "hal.h"
#include "world.h"

#define N_OF(a) ((int)(sizeof(a) / sizeof((a)[0])))

const char *const elec_bus_names[EL_BUS_COUNT] = { "DC BUS 1", "DC BUS 2", "BATT BUS", "ESS BUS" };
const char *const elec_bus_keys[EL_BUS_COUNT] = { "bus1", "bus2", "batt", "ess" };
const char *const elec_contactor_names[EL_K_COUNT] = { "gc1", "gc2", "btc1", "btc2", "bc", "ef1", "ef2",
                                                        "ebc", "sbc1", "sbc2", "epu" };

/** The feed table: which bus feeds each consumer (docs/design/electrical-power.md section 2). */
const elec_consumer_def_t elec_consumers[EL_C_COUNT] = {
    { "FCC LANE A", "lane_a", EL_BUS_1, EL_K_COUNT, ELEC_LOAD_LANE_A, ELEC_FCC_HOLDUP_S },
    { "FCC LANE B", "lane_b", EL_BUS_2, EL_K_COUNT, ELEC_LOAD_LANE_A, ELEC_FCC_HOLDUP_S },
    { "FCC LANE C", "lane_c", EL_BUS_ESS, EL_K_COUNT, ELEC_LOAD_LANE_A, ELEC_FCC_HOLDUP_S },
    { "BACKUP UNIT", "bcu", EL_BUS_ESS, EL_K_COUNT, ELEC_LOAD_BCU_A, ELEC_FCC_HOLDUP_S },
    { "PFD", "pfd", EL_BUS_ESS, EL_K_COUNT, ELEC_LOAD_PFD_A, ELEC_DISP_HOLDUP_S },
    { "ND", "nd", EL_BUS_2, EL_K_COUNT, ELEC_LOAD_ND_A, ELEC_DISP_HOLDUP_S },
    { "ENG DISPLAY", "eng", EL_BUS_1, EL_K_COUNT, ELEC_LOAD_ENG_A, ELEC_DISP_HOLDUP_S },
    { "CAS DISPLAY", "cas", EL_BUS_ESS, EL_K_COUNT, ELEC_LOAD_CAS_A, ELEC_DISP_HOLDUP_S },
    { "STANDBY", "stby", EL_BUS_BATT, EL_K_COUNT, ELEC_LOAD_STBY_A, 0.0 },
    { "ESSENTIAL LOADS", "ess", EL_BUS_ESS, EL_K_COUNT, ELEC_LOAD_ESS_A, 0.0 },
    { "BUS 1 LOADS", "main1", EL_BUS_1, EL_K_COUNT, ELEC_LOAD_MAIN_A, 0.0 },
    { "BUS 2 LOADS", "main2", EL_BUS_2, EL_K_COUNT, ELEC_LOAD_MAIN_A, 0.0 },
    { "SHED BUS 1", "shed1", EL_BUS_1, EL_K_SBC1, ELEC_LOAD_SHED_A, 0.0 },
    { "SHED BUS 2", "shed2", EL_BUS_2, EL_K_SBC2, ELEC_LOAD_SHED_A, 0.0 }
};

/** Bus each generator feeds, its contactor, its bus tie and its essential bus feeder. */
static const uint8_t k_gen_bus[EL_GENS] = { EL_BUS_1, EL_BUS_2 };
static const uint8_t k_gc[EL_GENS] = { EL_K_GC1, EL_K_GC2 };
static const uint8_t k_btc[EL_GENS] = { EL_K_BTC1, EL_K_BTC2 };
static const uint8_t k_sbc[EL_GENS] = { EL_K_SBC1, EL_K_SBC2 };
/** Source bus and contactor of each essential bus feeder. */
static const uint8_t k_feed_bus[EL_FEEDS] = { EL_BUS_1, EL_BUS_2, EL_BUS_BATT };
static const uint8_t k_feed_k[EL_FEEDS] = { EL_K_EF1, EL_K_EF2, EL_K_EBC };

/** Names of the buses in the commands ("fault elec bus <1|2|batt|ess> short"). */
static const char *const k_bus_units[EL_BUS_COUNT] = { "1", "2", "batt", "ess" };
static const char *const k_sw_names[] = { "bat", "gen1", "gen2", "tie1", "tie2", "shed", "epu" };
enum { SW_BAT = 0, SW_GEN1, SW_GEN2, SW_TIE1, SW_TIE2, SW_SHED, SW_EPU };

/* ---- Battery ---------------------------------------------------------------------------------- */

double elec_bat_ocv(double soc)
{
    double s = (soc < 0.0) ? 0.0 : ((soc > 1.0) ? 1.0 : soc);
    if (s >= ELEC_BAT_SOC_KNEE) {
        return ELEC_BAT_V_KNEE + (ELEC_BAT_V_FULL - ELEC_BAT_V_KNEE) * (s - ELEC_BAT_SOC_KNEE) / (1.0 - ELEC_BAT_SOC_KNEE);
    }
    return ELEC_BAT_V_EMPTY + (ELEC_BAT_V_KNEE - ELEC_BAT_V_EMPTY) * s / ELEC_BAT_SOC_KNEE;
}

/** Largest charging current at a state of charge, A: it tapers over the last ELEC_BAT_TAPER. */
static double charge_limit(double soc)
{
    double f = (1.0 - soc) / ELEC_BAT_TAPER;
    return ELEC_BAT_CHARGE_MAX_A * ((f < 0.0) ? 0.0 : ((f > 1.0) ? 1.0 : f));
}

/* ---- Start ------------------------------------------------------------------------------------ */

void elec_reset(elec_t *e)
{
    memset(e->k_trip, 0, sizeof(e->k_trip));
    memset(e->trip_t, 0, sizeof(e->trip_t));
    memset(e->uv_t, 0, sizeof(e->uv_t));
}

void elec_faults_clear(elec_t *e)
{
    memset(e->f_gen, 0, sizeof(e->f_gen));
    memset(e->f_short, 0, sizeof(e->f_short));
    memset(e->f_tie_open, 0, sizeof(e->f_tie_open));
    memset(e->intr_s, 0, sizeof(e->intr_s));
    e->f_bat = false;
    elec_reset(e);
}

void elec_init(elec_t *e)
{
    int g;
    memset(e, 0, sizeof(*e));
    e->sw_bat = true;
    for (g = 0; g < EL_GENS; g++) {
        e->sw_gen[g] = true;
        e->sw_tie[g] = true;
    }
    e->soc = ELEC_BAT_SOC_START;
    elec_start(e, false);
}

void elec_start(elec_t *e, bool engines_running)
{
    int i;
    elec_faults_clear(e);
    e->sw_bat = true;
    e->sw_shed_emer = false;
    e->sw_epu = !engines_running;
    e->soc = ELEC_BAT_SOC_START;
    for (i = 0; i < EL_GENS; i++) {
        e->sw_gen[i] = true;
        e->sw_tie[i] = true;
        e->gen_ready[i] = engines_running;
        e->gen_mode[i] = EL_SRC_VOLT;
    }
    e->bat_mode = EL_SRC_VOLT;
    for (i = 0; i < EL_FEEDS; i++) {
        e->d_on[i] = true;
    }
    /* contactors as the control logic will command them, already closed: no start-up transient */
    for (i = 0; i < EL_K_COUNT; i++) {
        e->k_on[i] = true;
        e->k_cmd[i] = true;
        e->k_t[i] = 0.0;
    }
    e->k_on[EL_K_EPU] = e->k_cmd[EL_K_EPU] = e->sw_epu;
    for (i = 0; i < EL_GENS; i++) {
        e->k_on[k_gc[i]] = e->k_cmd[k_gc[i]] = engines_running;
    }
    for (i = 0; i < EL_BUS_COUNT; i++) {
        e->v[i] = ELEC_V_NOM;
    }
    for (i = 0; i < EL_C_COUNT; i++) {
        e->c_on[i] = true;
        e->c_hold[i] = elec_consumers[i].holdup_s;
        e->c_start[i] = 0.0;
    }
}

/* ---- Control logic ---------------------------------------------------------------------------- */

static bool cut(const elec_t *e, uint8_t bus)
{
    return e->intr_s[bus] > 0.0;
}

/** Command of every contactor from the switches, the sources, the trips and the failures. */
static void control(elec_t *e, const double n1[EL_GENS], bool on_ground)
{
    int g;
    bool any_gen = false;
    for (g = 0; g < EL_GENS; g++) {
        if (n1[g] >= ELEC_GEN_CUTIN_N1) {
            e->gen_ready[g] = true;
        } else if (n1[g] < ELEC_GEN_CUTOUT_N1) {
            e->gen_ready[g] = false;
        }
        e->k_cmd[k_gc[g]] = e->sw_gen[g] && !e->f_gen[g] && e->gen_ready[g] && !e->k_trip[k_gc[g]];
        e->k_cmd[k_btc[g]] = e->sw_tie[g] && !e->f_tie_open[g] && !e->k_trip[k_btc[g]];
        any_gen = any_gen || e->k_on[k_gc[g]];
    }
    if (!on_ground || any_gen) {
        e->sw_epu = false; /* the ground crew disconnects external power once a generator is on line */
    }
    e->k_cmd[EL_K_EPU] = e->sw_epu;
    e->k_cmd[EL_K_BC] = e->sw_bat && !e->f_bat && !e->k_trip[EL_K_BC];
    e->k_cmd[EL_K_EF1] = !e->k_trip[EL_K_EF1];
    e->k_cmd[EL_K_EF2] = !e->k_trip[EL_K_EF2];
    e->k_cmd[EL_K_EBC] = !e->k_trip[EL_K_EBC];
    for (g = 0; g < EL_GENS; g++) {
        /* the shed buses stay on with one generator or external power; EMERG gives them the battery */
        e->k_cmd[k_sbc[g]] = any_gen || e->k_on[EL_K_EPU] || e->sw_shed_emer;
    }
}

static void contactors(elec_t *e, double dt)
{
    int k;
    for (k = 0; k < EL_K_COUNT; k++) {
        if (e->k_cmd[k] == e->k_on[k]) {
            e->k_t[k] = 0.0;
        } else {
            e->k_t[k] += dt;
            if (e->k_t[k] >= ELEC_CONTACTOR_S) {
                e->k_on[k] = e->k_cmd[k];
                e->k_t[k] = 0.0;
            }
        }
    }
}

/* ---- Network ---------------------------------------------------------------------------------- */

/** A conductance g between buses a and b. */
static void stamp(double G[EL_BUS_COUNT][EL_BUS_COUNT], uint8_t a, uint8_t b, double g)
{
    G[a][a] += g;
    G[b][b] += g;
    G[a][b] -= g;
    G[b][a] -= g;
}

/** Solve G v = b in place (Gaussian elimination; G is symmetric and positive definite). */
static void gauss_solve(double G[EL_BUS_COUNT][EL_BUS_COUNT], double b[EL_BUS_COUNT], double v[EL_BUS_COUNT])
{
    int i, j, k;
    for (k = 0; k < EL_BUS_COUNT; k++) {
        for (i = k + 1; i < EL_BUS_COUNT; i++) {
            double f = G[i][k] / G[k][k];
            for (j = k; j < EL_BUS_COUNT; j++) {
                G[i][j] -= f * G[k][j];
            }
            b[i] -= f * b[k];
        }
    }
    for (i = EL_BUS_COUNT - 1; i >= 0; i--) {
        double s = b[i];
        for (j = i + 1; j < EL_BUS_COUNT; j++) {
            s -= G[i][j] * v[j];
        }
        v[i] = s / G[i][i];
    }
}

static bool consumer_connected(const elec_t *e, int c)
{
    const elec_consumer_def_t *d = &elec_consumers[c];
    return (d->via == EL_K_COUNT) || e->k_on[d->via];
}

static bool tie_closed(const elec_t *e, int g)
{
    return e->k_on[k_btc[g]] && !cut(e, k_gen_bus[g]) && !cut(e, EL_BUS_BATT);
}

static bool feed_closed(const elec_t *e, int f)
{
    return e->k_on[k_feed_k[f]] && !cut(e, k_feed_bus[f]) && !cut(e, EL_BUS_ESS);
}

static bool gen_connected(const elec_t *e, int g)
{
    return e->k_on[k_gc[g]] && !cut(e, k_gen_bus[g]);
}

static bool bat_connected(const elec_t *e)
{
    return e->k_on[EL_K_BC] && !e->f_bat && !cut(e, EL_BUS_BATT);
}

/** One solution with the present diode and source states. */
static void solve_once(elec_t *e, const double emf[EL_GENS], double ocv)
{
    double G[EL_BUS_COUNT][EL_BUS_COUNT];
    double b[EL_BUS_COUNT];
    int i, g, f;
    memset(G, 0, sizeof(G));
    memset(b, 0, sizeof(b));
    for (i = 0; i < EL_BUS_COUNT; i++) {
        G[i][i] += ELEC_G_LEAK;
        if (e->f_short[i]) {
            G[i][i] += 1.0 / ELEC_R_SHORT;
        }
    }
    for (i = 0; i < EL_C_COUNT; i++) {
        if (consumer_connected(e, i)) {
            G[elec_consumers[i].bus][elec_consumers[i].bus] += elec_consumers[i].amps / ELEC_V_NOM;
        }
    }
    for (g = 0; g < EL_GENS; g++) {
        uint8_t n = k_gen_bus[g];
        if (tie_closed(e, g)) {
            stamp(G, n, EL_BUS_BATT, 1.0 / ELEC_R_TIE);
        }
        if (gen_connected(e, g)) {
            if (e->gen_mode[g] == EL_SRC_VOLT) {
                G[n][n] += 1.0 / ELEC_GEN_R;
                b[n] += emf[g] / ELEC_GEN_R;
            } else if (e->gen_mode[g] == EL_SRC_LIMIT) {
                b[n] += ELEC_GEN_I_LIMIT;
            }
        }
    }
    for (f = 0; f < EL_FEEDS; f++) {
        if (feed_closed(e, f) && e->d_on[f]) {
            double gd = 1.0 / ELEC_R_FEED;
            stamp(G, k_feed_bus[f], EL_BUS_ESS, gd);
            b[k_feed_bus[f]] += gd * ELEC_V_DIODE;
            b[EL_BUS_ESS] -= gd * ELEC_V_DIODE;
        }
    }
    if (bat_connected(e)) {
        if (e->bat_mode == EL_SRC_VOLT) {
            G[EL_BUS_BATT][EL_BUS_BATT] += 1.0 / ELEC_BAT_R;
            b[EL_BUS_BATT] += ocv / ELEC_BAT_R;
        } else if (e->bat_mode == EL_SRC_LIMIT) {
            b[EL_BUS_BATT] -= charge_limit(e->soc);
        }
    }
    if (e->k_on[EL_K_EPU] && !cut(e, EL_BUS_BATT)) {
        G[EL_BUS_BATT][EL_BUS_BATT] += 1.0 / ELEC_EPU_R;
        b[EL_BUS_BATT] += ELEC_EPU_V / ELEC_EPU_R;
    }
    gauss_solve(G, b, e->v);
}

/** Bring the diode and source states in line with the solution; true when one changed. */
static bool update_states(elec_t *e, const double emf[EL_GENS], double ocv)
{
    bool changed = false;
    int g, f;
    for (g = 0; g < EL_GENS; g++) {
        double v = e->v[k_gen_bus[g]];
        uint8_t mode = e->gen_mode[g];
        if (!gen_connected(e, g)) {
            mode = EL_SRC_VOLT;
        } else if (mode == EL_SRC_VOLT) {
            double i = (emf[g] - v) / ELEC_GEN_R;
            mode = (i > ELEC_GEN_I_LIMIT) ? EL_SRC_LIMIT : ((i < 0.0) ? EL_SRC_OFF : EL_SRC_VOLT);
        } else if (mode == EL_SRC_LIMIT) {
            if (v > emf[g] - ELEC_GEN_I_LIMIT * ELEC_GEN_R) {
                mode = EL_SRC_VOLT;
            }
        } else if (v < emf[g]) {
            mode = EL_SRC_VOLT;
        }
        changed = changed || (mode != e->gen_mode[g]);
        e->gen_mode[g] = mode;
    }
    {
        double v = e->v[EL_BUS_BATT];
        uint8_t mode = e->bat_mode;
        double charge = (v - ocv) / ELEC_BAT_R;
        if (!bat_connected(e)) {
            mode = EL_SRC_VOLT;
        } else if (mode == EL_SRC_VOLT) {
            if (charge > charge_limit(e->soc)) {
                mode = EL_SRC_LIMIT;
            } else if (charge < 0.0 && e->soc <= 0.0) {
                mode = EL_SRC_OFF; /* an empty battery delivers nothing */
            }
        } else if (mode == EL_SRC_LIMIT) {
            if (charge < charge_limit(e->soc)) {
                mode = EL_SRC_VOLT;
            }
        } else if (charge > 0.0) {
            mode = EL_SRC_VOLT; /* empty, and a source can charge it again */
        }
        changed = changed || (mode != e->bat_mode);
        e->bat_mode = mode;
    }
    for (f = 0; f < EL_FEEDS; f++) {
        bool on = e->d_on[f];
        double dv = e->v[k_feed_bus[f]] - e->v[EL_BUS_ESS] - ELEC_V_DIODE;
        if (!feed_closed(e, f)) {
            on = true;
        } else {
            on = dv > 0.0; /* conducting: the current is dv / R; blocked: forward biased again */
        }
        changed = changed || (on != e->d_on[f]);
        e->d_on[f] = on;
    }
    return changed;
}

/** Currents of the solution. */
static void currents(elec_t *e, const double emf[EL_GENS], double ocv)
{
    int i, g, f;
    memset(e->load_a, 0, sizeof(e->load_a));
    for (i = 0; i < EL_C_COUNT; i++) {
        if (consumer_connected(e, i)) {
            e->load_a[elec_consumers[i].bus] += e->v[elec_consumers[i].bus] * elec_consumers[i].amps / ELEC_V_NOM;
        }
    }
    for (g = 0; g < EL_GENS; g++) {
        uint8_t n = k_gen_bus[g];
        e->tie_a[g] = tie_closed(e, g) ? (e->v[n] - e->v[EL_BUS_BATT]) / ELEC_R_TIE : 0.0;
        if (!gen_connected(e, g) || e->gen_mode[g] == EL_SRC_OFF) {
            e->gen_a[g] = 0.0;
        } else if (e->gen_mode[g] == EL_SRC_LIMIT) {
            e->gen_a[g] = ELEC_GEN_I_LIMIT;
        } else {
            e->gen_a[g] = (emf[g] - e->v[n]) / ELEC_GEN_R;
        }
    }
    for (f = 0; f < EL_FEEDS; f++) {
        e->feed_a[f] = (feed_closed(e, f) && e->d_on[f])
                           ? (e->v[k_feed_bus[f]] - e->v[EL_BUS_ESS] - ELEC_V_DIODE) / ELEC_R_FEED : 0.0;
    }
    if (!bat_connected(e) || e->bat_mode == EL_SRC_OFF) {
        e->bat_a = 0.0;
    } else if (e->bat_mode == EL_SRC_LIMIT) {
        e->bat_a = -charge_limit(e->soc);
    } else {
        e->bat_a = (ocv - e->v[EL_BUS_BATT]) / ELEC_BAT_R;
    }
    e->epu_a = (e->k_on[EL_K_EPU] && !cut(e, EL_BUS_BATT)) ? (ELEC_EPU_V - e->v[EL_BUS_BATT]) / ELEC_EPU_R : 0.0;
}

/* ---- Protection ------------------------------------------------------------------------------- */

/** Run a protection timer: true when the condition has lasted limit s. */
static bool timer(double *t, bool cond, double dt, double limit)
{
    *t = cond ? *t + dt : 0.0;
    return *t >= limit;
}

static void protection(elec_t *e, double dt)
{
    int g, f;
    bool limit = (e->bat_a > ELEC_BAT_TRIP_A);
    for (g = 0; g < EL_GENS; g++) {
        limit = limit || (gen_connected(e, g) && e->gen_mode[g] == EL_SRC_LIMIT);
    }
    for (g = 0; g < EL_GENS; g++) {
        uint8_t n = k_gen_bus[g];
        bool low = (e->v[n] < ELEC_UV_V) || (e->v[EL_BUS_BATT] < ELEC_UV_V);
        /* first stage: the tie next to a fault carries the other generator and the battery */
        if (timer(&e->trip_t[k_btc[g]], tie_closed(e, g) && fabs(e->tie_a[g]) > ELEC_TIE_TRIP_A, dt, ELEC_TIE_TRIP_S)) {
            e->k_trip[k_btc[g]] = true;
        }
        /* second stage: a source is in its limit and the tied buses stay collapsed: separate */
        if (timer(&e->uv_t[g], tie_closed(e, g) && limit && low, dt, ELEC_TIE_UV_TRIP_S)) {
            e->k_trip[k_btc[g]] = true;
        }
        /* a generator still feeding a fault on its own bus */
        if (timer(&e->trip_t[k_gc[g]],
                  gen_connected(e, g) && e->gen_mode[g] == EL_SRC_LIMIT && e->v[n] < ELEC_UV_V, dt, ELEC_GEN_TRIP_S)) {
            e->k_trip[k_gc[g]] = true;
        }
    }
    if (timer(&e->trip_t[EL_K_BC], e->bat_a > ELEC_BAT_TRIP_A, dt, ELEC_BAT_TRIP_S)) {
        e->k_trip[EL_K_BC] = true;
    }
    for (f = 0; f < EL_FEEDS; f++) {
        if (timer(&e->trip_t[k_feed_k[f]], e->feed_a[f] > ELEC_FEED_TRIP_A, dt, ELEC_FEED_TRIP_S)) {
            e->k_trip[k_feed_k[f]] = true;
        }
    }
}

/* ---- Consumers -------------------------------------------------------------------------------- */

double elec_volts(const elec_t *e, uint8_t c)
{
    if (c >= EL_C_COUNT || !consumer_connected(e, c)) {
        return 0.0;
    }
    return e->v[elec_consumers[c].bus];
}

bool elec_powered(const elec_t *e, uint8_t c)
{
    return (c < EL_C_COUNT) && e->c_on[c];
}

static void consumers(elec_t *e, double dt)
{
    int c;
    for (c = 0; c < EL_C_COUNT; c++) {
        double vin = elec_volts(e, (uint8_t)c);
        double full = elec_consumers[c].holdup_s;
        if (e->c_on[c]) {
            if (vin >= ELEC_PSU_MIN_V) {
                /* the reservoir recharges */
                e->c_hold[c] += full * dt / ELEC_PSU_RECHARGE_S;
                if (e->c_hold[c] > full) {
                    e->c_hold[c] = full;
                }
            } else {
                e->c_hold[c] -= dt;
                if (e->c_hold[c] <= 0.0) {
                    e->c_hold[c] = 0.0;
                    e->c_on[c] = false;
                    e->c_start[c] = 0.0;
                }
            }
        } else if (vin >= ELEC_PSU_START_V) {
            e->c_start[c] += dt;
            if (e->c_start[c] >= ELEC_PSU_START_S) {
                e->c_on[c] = true;
                e->c_hold[c] = 0.0;
            }
        } else {
            e->c_start[c] = 0.0;
        }
    }
}

/* ---- Step ------------------------------------------------------------------------------------- */

void elec_step(elec_t *e, const double n1[EL_GENS], bool on_ground, double dt)
{
    double emf[EL_GENS];
    double ocv = elec_bat_ocv(e->soc);
    int g, i;
    e->t += dt;
    for (i = 0; i < EL_BUS_COUNT; i++) {
        if (e->intr_s[i] > 0.0) {
            e->intr_s[i] = (e->intr_s[i] > dt) ? e->intr_s[i] - dt : 0.0;
        }
    }
    control(e, n1, on_ground);
    contactors(e, dt);
    for (g = 0; g < EL_GENS; g++) {
        emf[g] = (e->gen_ready[g] && !e->f_gen[g]) ? ELEC_GEN_V : 0.0;
    }
    e->solves = 0;
    do {
        solve_once(e, emf, ocv);
        e->solves++;
    } while (update_states(e, emf, ocv) && e->solves < ELEC_SOLVE_ITERS);
    currents(e, emf, ocv);
    protection(e, dt);
    /* battery charge: discharge at its current, charge with ELEC_BAT_CHARGE_EFF */
    if (e->bat_a > 0.0) {
        e->soc -= e->bat_a * dt / (ELEC_BAT_CAP_AH * ELEC_S_PER_H);
    } else {
        e->soc -= ELEC_BAT_CHARGE_EFF * e->bat_a * dt / (ELEC_BAT_CAP_AH * ELEC_S_PER_H);
    }
    e->soc = (e->soc < 0.0) ? 0.0 : ((e->soc > 1.0) ? 1.0 : e->soc);
    consumers(e, dt);
}

/* ---- Views ------------------------------------------------------------------------------------ */

bool elec_gen_online(const elec_t *e, uint8_t g)
{
    return (g < EL_GENS) && gen_connected(e, g) && e->gen_ready[g] && !e->f_gen[g];
}

double elec_endurance_min(const elec_t *e)
{
    double usable = (e->soc - ELEC_BAT_SOC_KNEE) * ELEC_BAT_CAP_AH;
    if (e->bat_a <= 1.0 || elec_gen_online(e, EL_GEN_1) || elec_gen_online(e, EL_GEN_2)) {
        return -1.0;
    }
    return (usable > 0.0) ? usable / e->bat_a * ELEC_MIN_PER_H : 0.0;
}

uint16_t elec_status(const elec_t *e)
{
    uint16_t s = 0u;
    int k;
    bool trip = false;
    s = (uint16_t)(s | (elec_gen_online(e, EL_GEN_1) ? HAL_ELEC_ST_GEN1 : 0u));
    s = (uint16_t)(s | (elec_gen_online(e, EL_GEN_2) ? HAL_ELEC_ST_GEN2 : 0u));
    s = (uint16_t)(s | (bat_connected(e) ? HAL_ELEC_ST_BAT : 0u));
    s = (uint16_t)(s | (tie_closed(e, EL_GEN_1) ? HAL_ELEC_ST_TIE1 : 0u));
    s = (uint16_t)(s | (tie_closed(e, EL_GEN_2) ? HAL_ELEC_ST_TIE2 : 0u));
    s = (uint16_t)(s | (e->k_on[EL_K_SBC1] ? HAL_ELEC_ST_SHED1 : 0u));
    s = (uint16_t)(s | (e->k_on[EL_K_SBC2] ? HAL_ELEC_ST_SHED2 : 0u));
    s = (uint16_t)(s | (e->k_on[EL_K_EPU] ? HAL_ELEC_ST_EPU : 0u));
    for (k = 0; k < EL_K_COUNT; k++) {
        trip = trip || e->k_trip[k];
    }
    s = (uint16_t)(s | (trip ? HAL_ELEC_ST_TRIP : 0u));
    return s;
}

void elec_monitor(const elec_t *e, hal_elec_t *out)
{
    int g;
    out->bus_volts[HAL_ELEC_BUS1] = (float)e->v[EL_BUS_1];
    out->bus_volts[HAL_ELEC_BUS2] = (float)e->v[EL_BUS_2];
    out->bus_volts[HAL_ELEC_ESS] = (float)e->v[EL_BUS_ESS];
    for (g = 0; g < EL_GENS; g++) {
        out->gen_amps[g] = (float)e->gen_a[g];
    }
    out->bat_amps = (float)e->bat_a;
    out->bat_volts = (float)e->v[EL_BUS_BATT];
    out->bat_soc = (float)(e->soc * ELEC_PCT);
    out->status = elec_status(e);
}

int elec_injected(const elec_t *e, int i, char *out, size_t size)
{
    int n = 0, g, b;
    char text[ELEC_NAME_LEN + ELEC_NAME_LEN];
    for (g = 0; g < EL_GENS; g++) {
        if (e->f_gen[g]) {
            snprintf(text, sizeof(text), "elec gen %d fail", g + 1);
            if (n == i && out != NULL) snprintf(out, size, "%s", text);
            n++;
        }
        if (e->f_tie_open[g]) {
            snprintf(text, sizeof(text), "elec tie %d open", g + 1);
            if (n == i && out != NULL) snprintf(out, size, "%s", text);
            n++;
        }
    }
    for (b = 0; b < EL_BUS_COUNT; b++) {
        if (e->f_short[b]) {
            snprintf(text, sizeof(text), "elec bus %s short", k_bus_units[b]);
            if (n == i && out != NULL) snprintf(out, size, "%s", text);
            n++;
        }
        if (e->intr_s[b] > 0.0) {
            snprintf(text, sizeof(text), "elec interrupt %s", k_bus_units[b]);
            if (n == i && out != NULL) snprintf(out, size, "%s", text);
            n++;
        }
    }
    if (e->f_bat) {
        if (n == i && out != NULL) snprintf(out, size, "elec batt fail");
        n++;
    }
    return n;
}

/* ---- Commands --------------------------------------------------------------------------------- */

static int find(const char *const *t, int n, const char *s)
{
    int i;
    for (i = 0; s != NULL && i < n; i++) {
        if (strcmp(t[i], s) == 0) return i;
    }
    return -1;
}

static bool num(const char *s, double *v)
{
    char *end;
    if (s == NULL) return false;
    *v = strtod(s, &end);
    return end != s && *end == '\0' && isfinite(*v);
}

/** Index 0 or 1 of a unit written "1" or "2"; -1 otherwise. */
static int one_or_two(const char *s)
{
    if (s == NULL || s[1] != '\0' || s[0] < '1' || s[0] >= '1' + EL_GENS) return -1;
    return s[0] - '1';
}

/**
 * fault elec gen <1|2|both> <fail|none>
 * fault elec bus <1|2|batt|ess> <short|none>
 * fault elec batt <fail|none>            (4 words)
 * fault elec tie <1|2> <open|none>
 * fault elec interrupt <1|2|batt|ess> <ms>
 * fault elec battonly                    (3 words: both generators fail)
 * fault elec none                        (3 words: remove every electrical failure)
 */
static bool fault_command(world_t *w, char **tok, int n)
{
    elec_t *e = &w->elec;
    const char *unit = (n > ELEC_CMD_UNIT) ? tok[ELEC_CMD_UNIT] : "";
    const char *which = (n > ELEC_CMD_WHICH) ? tok[ELEC_CMD_WHICH] : "";
    const char *mode = (n > ELEC_CMD_MODE) ? tok[ELEC_CMD_MODE] : "";
    double v;
    int g, b;
    if (n == ELEC_CMD_WORDS_SOC && strcmp(unit, "none") == 0) {
        elec_faults_clear(e);
        world_event(w, "INFO", "Injected: electrical failures removed, contactors reset");
        return true;
    }
    if (n == ELEC_CMD_WORDS_SOC && strcmp(unit, "battonly") == 0) {
        e->f_gen[EL_GEN_1] = e->f_gen[EL_GEN_2] = true;
        world_event(w, "WARN", "Injected: both generators failed (battery only)");
        return true;
    }
    if (n == ELEC_CMD_WORDS_SW && strcmp(unit, "batt") == 0) {
        if (strcmp(which, "fail") != 0 && strcmp(which, "none") != 0) return false;
        e->f_bat = strcmp(which, "fail") == 0;
        if (!e->f_bat) e->k_trip[EL_K_BC] = false;
        world_event(w, e->f_bat ? "WARN" : "INFO", "Injected: battery %s", which);
        return true;
    }
    if (n != ELEC_CMD_WORDS_FAULT) return false;
    if (strcmp(unit, "gen") == 0) {
        bool fail = strcmp(mode, "fail") == 0;
        bool both = strcmp(which, "both") == 0;
        g = one_or_two(which);
        if ((g < 0 && !both) || (!fail && strcmp(mode, "none") != 0)) return false;
        for (b = 0; b < EL_GENS; b++) {
            if (both || b == g) {
                e->f_gen[b] = fail;
                if (!fail) e->k_trip[k_gc[b]] = false;
            }
        }
        world_event(w, fail ? "WARN" : "INFO", "Injected: generator %s %s", which, mode);
        return true;
    }
    if (strcmp(unit, "tie") == 0) {
        g = one_or_two(which);
        if (g < 0 || (strcmp(mode, "open") != 0 && strcmp(mode, "none") != 0)) return false;
        e->f_tie_open[g] = strcmp(mode, "open") == 0;
        world_event(w, e->f_tie_open[g] ? "WARN" : "INFO", "Injected: bus tie %s %s", which, mode);
        return true;
    }
    b = find(k_bus_units, EL_BUS_COUNT, which);
    if (b < 0) return false;
    if (strcmp(unit, "bus") == 0) {
        if (strcmp(mode, "short") != 0 && strcmp(mode, "none") != 0) return false;
        e->f_short[b] = strcmp(mode, "short") == 0;
        if (!e->f_short[b]) elec_reset(e); /* the fault is repaired: the protection is reset */
        world_event(w, e->f_short[b] ? "WARN" : "INFO", "Injected: %s %s", elec_bus_names[b], mode);
        return true;
    }
    if (strcmp(unit, "interrupt") == 0) {
        if (!num(mode, &v) || v <= 0.0 || v > ELEC_INTR_MAX_MS) return false;
        e->intr_s[b] = v / ELEC_MS_PER_S;
        world_event(w, "WARN", "Injected: %s power interrupt of %.0f ms", elec_bus_names[b], v);
        return true;
    }
    return false;
}

/**
 * elec sw <bat|gen1|gen2|tie1|tie2|shed|epu> <on|off|norm|emer>
 * elec reset                   reset the tripped contactors
 * elec soc <percent>           set the battery's state of charge
 */
bool elec_command(world_t *w, char **tok, int n, int first)
{
    elec_t *e = &w->elec;
    double v;
    if (first != 0) {
        return fault_command(w, tok, n);
    }
    if (n == CMD_WORDS_NOARG && strcmp(tok[1], "reset") == 0) {
        elec_reset(e);
        world_event(w, "INFO", "Electrical: tripped contactors reset");
        return true;
    }
    if (n == ELEC_CMD_WORDS_SOC && strcmp(tok[1], "soc") == 0 && num(tok[CMD_ARG1], &v) && v >= 0.0 &&
        v <= ELEC_SOC_CMD_MAX) {
        e->soc = v / ELEC_PCT;
        world_event(w, "INFO", "Electrical: battery state of charge %.0f %%", v);
        return true;
    }
    if (n == ELEC_CMD_WORDS_SW && strcmp(tok[1], "sw") == 0) {
        int s = find(k_sw_names, N_OF(k_sw_names), tok[CMD_ARG1]);
        const char *pos = tok[CMD_ARG2];
        bool on = strcmp(pos, "on") == 0 || strcmp(pos, "norm") == 0;
        bool off = strcmp(pos, "off") == 0;
        if (s == SW_SHED) {
            if (strcmp(pos, "norm") != 0 && strcmp(pos, "emer") != 0) return false;
            e->sw_shed_emer = strcmp(pos, "emer") == 0;
        } else if (s < 0 || (!on && !off)) {
            return false;
        } else if (s == SW_BAT) {
            e->sw_bat = on;
        } else if (s == SW_GEN1 || s == SW_GEN2) {
            e->sw_gen[s - SW_GEN1] = on;
            if (on) e->k_trip[k_gc[s - SW_GEN1]] = false; /* OFF then ON resets the generator */
        } else if (s == SW_TIE1 || s == SW_TIE2) {
            e->sw_tie[s - SW_TIE1] = on;
            if (on) e->k_trip[k_btc[s - SW_TIE1]] = false;
        } else {
            if (on && !w->heli.wow) return false; /* external power: on the ground only */
            e->sw_epu = on;
        }
        world_event(w, "INFO", "Electrical: switch %s %s", tok[CMD_ARG1], pos);
        return true;
    }
    return false;
}
