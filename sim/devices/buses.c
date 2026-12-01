/**
 * @file buses.c
 * @brief Avionics bus models: lane hooks, fault injection, placeholder raw signals and the
 *        helpers shared by the device models. See buses.h.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "buses.h"
#include "world.h"

const char *const buses_bus_names[BUS_N] = { "ahrs", "adc", "ra", "gnss", "wrap", "can", "ccdl",
                                             "imu", "ain", "mag", "i2c", "board", "din" };
const char *const buses_fault_names[BF_N] = { "none", "ber", "drop", "babble", "stuck", "label", "ssm",
                                              "sdi", "off", "busoff", "crc", "rci", "dlc", "echo",
                                              "nack", "temp", "volt", "current", "fram", "switch" };

#define FB(k) (1u << (k))
/** Faults each bus accepts. */
static const uint32_t k_allowed[BUS_N] = {
    FB(BF_BER) | FB(BF_DROP) | FB(BF_BABBLE) | FB(BF_LABEL) | FB(BF_SSM) | FB(BF_SDI) | FB(BF_OFF), /* ahrs */
    FB(BF_BER) | FB(BF_DROP) | FB(BF_BABBLE) | FB(BF_LABEL) | FB(BF_SSM) | FB(BF_SDI) | FB(BF_OFF), /* adc */
    FB(BF_BER) | FB(BF_DROP) | FB(BF_BABBLE) | FB(BF_LABEL) | FB(BF_SSM) | FB(BF_SDI) | FB(BF_OFF), /* ra */
    FB(BF_BER) | FB(BF_DROP) | FB(BF_BABBLE) | FB(BF_LABEL) | FB(BF_SSM) | FB(BF_SDI) | FB(BF_OFF), /* gnss */
    FB(BF_BER) | FB(BF_DROP) | FB(BF_OFF),                                                          /* wrap */
    FB(BF_BER) | FB(BF_DROP) | FB(BF_BABBLE) | FB(BF_STUCK) | FB(BF_CRC) | FB(BF_RCI) | FB(BF_DLC) |
        FB(BF_OFF) | FB(BF_BUSOFF) | FB(BF_ECHO),                                                   /* can */
    FB(BF_BER) | FB(BF_DROP) | FB(BF_BABBLE) | FB(BF_OFF),                                          /* ccdl */
    FB(BF_BER) | FB(BF_OFF) | FB(BF_STUCK),                                                         /* imu */
    FB(BF_BER) | FB(BF_OFF),                                                                        /* ain */
    FB(BF_BER) | FB(BF_OFF),                                                                        /* mag */
    FB(BF_BER) | FB(BF_NACK),                                                                       /* i2c */
    FB(BF_TEMP) | FB(BF_VOLT) | FB(BF_CURRENT) | FB(BF_FRAM),                                       /* board */
    FB(BF_SWITCH)                                                                                   /* din */
};

/* ---- Helpers -------------------------------------------------------------------------------- */

bool dev_cmd_fresh(uint64_t now_us, uint64_t at_us)
{
    return (at_us >= now_us) || ((now_us - at_us) <= BP_CMD_TMO_US);
}

double dev_rand(sim_buses_t *b)
{
    b->rng = b->rng * DP_LCG_MUL + DP_LCG_ADD;
    return (double)(b->rng >> DP_RAND_SHIFT) / DP_RAND_SCALE;
}

bool dev_hit(sim_buses_t *b, double p)
{
    return (p >= 1.0) || ((p > 0.0) && (dev_rand(b) < p));
}

/** Flip each of the first nbits bits with probability ber; returns the bits flipped. */
uint32_t dev_flip_bits(sim_buses_t *b, double ber, uint8_t *data, uint32_t nbits)
{
    uint32_t flips = 0u;
    if (ber <= 0.0) {
        return 0u;
    }
    /* Fast path: chance that the whole block is clean. */
    if (dev_rand(b) < pow(1.0 - ber, (double)nbits)) {
        return 0u;
    }
    {
        /* At least one error: place the first uniformly, then the others independently. */
        uint32_t first = (uint32_t)(dev_rand(b) * (double)nbits);
        uint32_t i;
        if (first >= nbits) {
            first = nbits - 1u;
        }
        data[first / DP_BYTE_BITS] ^= (uint8_t)(1u << (first % DP_BYTE_BITS));
        flips++;
        for (i = first + 1u; i < nbits; i++) {
            if (dev_rand(b) < ber) {
                data[i / DP_BYTE_BITS] ^= (uint8_t)(1u << (i % DP_BYTE_BITS));
                flips++;
            }
        }
    }
    return flips;
}

/** Bit rate of a bus, bit/s. */
static double bus_bps(uint8_t bus)
{
    switch (bus) {
    case BUS_RA: return (double)BP_A429_LS_BPS;
    case BUS_AHRS: case BUS_ADC: case BUS_GNSS: case BUS_WRAP: return (double)BP_A429_HS_BPS;
    case BUS_CAN: return (double)BP_CAN_BPS;
    case BUS_CCDL: return (double)BP_CCDL_BPS;
    case BUS_IMU: return (double)BP_SPI_IMU_HZ;
    case BUS_AIN: return (double)BP_SPI_AIN_HZ;
    case BUS_MAG: return (double)BP_SPI_MAG_HZ;
    default: return (double)BP_I2C_HZ;
    }
}

/** Close the statistics window of a bus when it has run its length. */
static void stat_roll(dev_stat_t *s, uint8_t bus, uint64_t now_us)
{
    uint64_t len = now_us - s->win_us;
    if (len >= DP_MON_WINDOW_US) {
        double secs = (double)len / DP_US_PER_S;
        s->load = (double)s->bits / (bus_bps(bus) * secs);
        s->fps = (double)s->win_frames / secs;
        s->bits = 0u;
        s->win_frames = 0u;
        s->win_us = now_us;
    }
}

void dev_stat(dev_lane_t *d, uint8_t bus, uint32_t bits, bool err)
{
    dev_stat_t *s = &d->st[bus];
    s->frames++;
    s->win_frames++;
    s->bits += bits;
    if (err) {
        s->errors++;
    }
}

/* ---- Placeholder raw signals ---------------------------------------------------------------- */

/** Raw air data, magnetic field, actuator, engine and drive-train values from the aircraft truth. */
static void raw_update(world_t *w, uint8_t lane)
{
    dev_lane_t *d = &w->bus.lane[lane];
    dev_raw_t *x = &d->raw;
    const heli_t *h = &w->heli;
    const sim_lane_t *L = &w->lane[lane];
    double v = h->tas;
    double rho = DP_ISA_RHO0 * w->env.sigma;
    double nr = heli_nr(h);
    double sf = sin(h->phi), cf = cos(h->phi), st = sin(h->theta), ct = cos(h->theta);
    double sp = sin(h->psi), cp = cos(h->psi);
    double n = DP_MAG_N_NT, e = DP_MAG_E_NT, dn = DP_MAG_D_NT;
    uint8_t a, k;
    x->p_static_pa = DP_ISA_P0_PA * w->env.delta;
    x->p_total_pa = x->p_static_pa + DP_HALF * rho * v * v;
    x->sat_c = DP_ISA_T0_K * w->env.theta - DP_K_TO_C;
    x->tat_c = x->sat_c + DP_TAT_RECOVERY * DP_HALF * v * v / DP_CP_AIR;
    x->probe_dis = BP_DIS_PITOT_HEAT;
    /* Earth field into body axes (3-2-1 Euler rotation). */
    x->mag_nt[0] = ct * cp * n + ct * sp * e - st * dn;
    x->mag_nt[1] = (sf * st * cp - cf * sp) * n + (sf * st * sp + cf * cp) * e + sf * ct * dn;
    x->mag_nt[2] = (cf * st * cp + sf * sp) * n + (cf * st * sp - sf * cp) * e + cf * ct * dn;
    x->mag_temp_c = DP_MAG_TEMP_C;
    x->imu_temp_c = DP_IMU_TEMP_C;
    for (a = 0; a < HAL_ACTS; a++) {
        double err = fabs(L->drive[a] - h->act[a]);
        double cur = DP_MCE_I_IDLE_A + DP_MCE_I_PER_ERR_A * err;
        double others = 0.0;
        uint8_t j, n_others = 0u;
        x->act_current[a] = (cur > DP_MCE_I_MAX_A) ? DP_MCE_I_MAX_A : cur;
        x->act_temp[a] = DP_MCE_TEMP_C + DP_MCE_TEMP_PER_A * x->act_current[a];
        /* Force fight: this channel pushing against the other engaged channels on the same ram. */
        for (j = 0; j < HAL_LANES; j++) {
            if (j != lane && w->lane[j].relay) {
                others += w->lane[j].drive[a];
                n_others++;
            }
        }
        x->act_force[a] = (L->relay && n_others > 0u)
                              ? fmin(DP_FF_PCT_MAX, DP_FF_PCT_PER_UNIT * fabs(L->drive[a] - others / (double)n_others))
                              : 0.0;
    }
    for (k = 0; k < HAL_ENGINES; k++) {
        const heli_engine_t *g = &h->eng[k];
        x->eng_oil_temp[k] = g->lit ? DP_OIL_TEMP_BASE_C + DP_OIL_TEMP_PER_PCT * g->torque : w->env.oat;
        x->eng_vib[k] = DP_ENG_VIB_BASE_IPS + DP_ENG_VIB_PER_PCT * g->n1;
        x->eng_chip[k] = false;
        x->eng_n2[k] = g->lit ? nr : 0.0;
        x->eng_ff[k] = g->lit ? DP_FF_IDLE_KG_H + DP_SFC_KG_PER_KWH * g->power / DP_W_PER_KW : 0.0;
        x->eng_fuel_p[k] = w->hin.fuel_valve[k] ? DP_FUEL_P_BAR : 0.0;
    }
    x->mgb_oil_p = DP_MGB_OIL_P_BAR * fmin(1.0, nr / DP_PCT);
    x->mgb_oil_t = DP_MGB_OIL_T_C;
    x->tgb_oil_t = DP_TGB_OIL_T_C;
    x->tgb_oil_p = DP_TGB_OIL_P_BAR * fmin(1.0, nr / DP_PCT);
    x->mgb_vib = DP_GB_VIB_PER_PCT * nr;
    x->tgb_vib = DP_GB_VIB_PER_PCT * nr;
    x->chips = 0u;
    x->fuel_temp = DP_FUEL_TEMP_C;
    x->board_temp_c = (d->f[BUS_BOARD].kind == BF_TEMP) ? d->f[BUS_BOARD].value : DP_BOARD_TEMP_C;
    x->lane_current_a = (d->f[BUS_BOARD].kind == BF_CURRENT) ? d->f[BUS_BOARD].value : DP_LANE_CURRENT_A;
}

/* ---- Lane hooks ----------------------------------------------------------------------------- */

static void discretes(world_t *w, uint8_t lane);

void buses_init(sim_buses_t *b, void *world)
{
    uint8_t i;
    memset(b, 0, sizeof(*b));
    b->watch = -1;
    b->rng = DP_RNG_SEED;
    for (i = 0; i < HAL_LANES; i++) {
        b->lane[i].world = world;
        b->lane[i].lane = i;
    }
    buses_restart(b);
}

void buses_restart(sim_buses_t *b)
{
    uint8_t e;
    buses_fault_clear(b);
    for (e = 0; e < HAL_ENGINES; e++) {
        b->fuel_kg[e] = DP_FUEL_TANK_KG;
    }
}

void buses_lane_boot(void *world, uint8_t lane)
{
    world_t *w = (world_t *)world;
    dev_lane_t *d = &w->bus.lane[lane];
    hal_sitl_io_t *io = &w->lane[lane].io;
    memset(d->a429, 0, sizeof(d->a429));
    d->a429_inited = false;
    d->imu_have = false;
    d->ina_ptr = 0u;
    d->tmp_ptr = 0u;
    hdlc_rx_reset(&d->ccdl_mon);
    io->hw.time_us = (uint32_t)w->us;
    io->hw.spi = dev_spi_xfer;
    io->hw.i2c = dev_i2c_xfer;
    io->hw.dev = d;
    raw_update(w, lane);
    discretes(w, lane);
    dev_a429_prime(world, lane);
    dev_can_boot(world, lane);
}

/** Discrete inputs and rotor speed capture from the lane's device values. */
static void discretes(world_t *w, uint8_t lane)
{
    hal_sitl_io_t *io = &w->lane[lane].io;
    const bus_fault_t *f = &w->bus.lane[lane].f[BUS_DIN];
    static const uint8_t k_idle[HAL_ENGINES] = { BP_DIN_ENG1_IDLE, BP_DIN_ENG2_IDLE };
    static const uint8_t k_fly[HAL_ENGINES] = { BP_DIN_ENG1_FLY, BP_DIN_ENG2_FLY };
    uint8_t din = 0u;
    uint8_t e;
    din = (uint8_t)(din | (io->cockpit.wow ? BP_DIN_WOW : 0u));
    din = (uint8_t)(din | (io->cockpit.maint_switch ? BP_DIN_MAINT : 0u));
    din = (uint8_t)(din | (io->cockpit.direct_law ? BP_DIN_DIRECT : 0u));
    din = (uint8_t)(din | (io->act_fb.engaged ? BP_DIN_RELAY : 0u));
    for (e = 0; e < HAL_ENGINES; e++) {
        if (io->cockpit.eng_switch[e] == (uint8_t)HAL_ENG_SW_IDLE) {
            din = (uint8_t)(din | k_idle[e]);
        } else if (io->cockpit.eng_switch[e] == (uint8_t)HAL_ENG_SW_FLY) {
            din = (uint8_t)(din | k_fly[e]);
        }
        if (f->kind == BF_SWITCH && (uint8_t)(f->value - 1.0) == e) {
            din = (uint8_t)(din | k_idle[e] | k_fly[e]);
        }
    }
    io->hw.din = din;
    if (!io->rotor_ok) {
        io->hw.nr_capture = BP_NR_NO_SIGNAL;
    } else {
        double counts = (double)BP_NR_TIMER_HZ / (double)BP_NR_TOOTH_HZ * DP_PCT;
        double cap = (io->rotor.nr > 0.0f) ? counts / (double)io->rotor.nr : (double)BP_NR_OVERFLOW;
        io->hw.nr_capture = (cap >= (double)BP_NR_OVERFLOW) ? BP_NR_OVERFLOW : (uint32_t)(cap + DP_HALF);
        if (io->hw.nr_capture == BP_NR_NO_SIGNAL) {
            io->hw.nr_capture = 1u;
        }
    }
}

void buses_lane_pre(void *world, uint8_t lane)
{
    world_t *w = (world_t *)world;
    hal_sitl_io_t *io = &w->lane[lane].io;
    dev_lane_t *d = &w->bus.lane[lane];
    bus_fault_t *fb = &d->f[BUS_BOARD];
    io->hw.time_us = (uint32_t)w->us;
    raw_update(w, lane);
    if (fb->kind == BF_FRAM && !fb->done) {
        uint32_t page = (fb->value > 0.0) ? (uint32_t)fb->value : DP_FRAM_PAGE_DEFAULT;
        uint32_t at = ((page % BP_FRAM_PAGES) * BP_FRAM_PAGE) + (BP_FRAM_PAGE / 2u);
        io->nvm[at] ^= DP_FRAM_FLIP;
        fb->done = true;
    }
    discretes(w, lane);
    dev_a429_pre(world, lane);
    dev_can_pre(world, lane);
}

void buses_step(void *world)
{
    world_t *w = (world_t *)world;
    uint8_t i, b, e;
    double dt = (double)WORLD_STEP_US / DP_US_PER_S;
    for (i = 0; i < HAL_LANES; i++) {
        sim_lane_t *L = &w->lane[i];
        dev_can_step(world, i);
        if (L->powered && (L->run == LP_RUNNING || L->run == LP_HALTED)) {
            dev_a429_out(world, i);
        }
        L->io.act_cmd.aux_pump = (L->io.hw.dout & BP_DOUT_AUX_PUMP) != 0u;
        for (b = 0; b < BUS_N; b++) {
            stat_roll(&w->bus.lane[i].st[b], b, w->us);
        }
    }
    dev_ccdl_step(world);
    for (e = 0; e < HAL_ENGINES; e++) {
        double ff = w->bus.lane[0].raw.eng_ff[e];
        w->bus.fuel_kg[e] = fmax(0.0, w->bus.fuel_kg[e] - ff / DP_S_PER_H * dt);
    }
}

bool buses_eiu_channel_ok(const void *world, uint8_t lane)
{
    const world_t *w = (const world_t *)world;
    const dev_can_t *c = &w->bus.lane[lane].can;
    uint8_t e;
    bool ok = true;
    for (e = 0; e < HAL_ENGINES; e++) {
        ok = ok && c->eiu[e].have && dev_cmd_fresh(w->us, c->eiu[e].cmd_us);
    }
    return ok;
}

/* ---- Fault injection ------------------------------------------------------------------------ */

void buses_fault_clear(sim_buses_t *b)
{
    uint8_t i;
    for (i = 0; i < HAL_LANES; i++) {
        memset(b->lane[i].f, 0, sizeof(b->lane[i].f));
    }
}

bool buses_fault_text(const sim_buses_t *b, uint32_t i, char *buf, size_t size)
{
    uint32_t k = 0u;
    uint8_t l, g;
    for (l = 0; l < HAL_LANES; l++) {
        for (g = 0; g < BUS_N; g++) {
            const bus_fault_t *f = &b->lane[l].f[g];
            if (f->kind == BF_NONE) {
                continue;
            }
            if (k++ == i) {
                if (f->value != 0.0) {
                    snprintf(buf, size, "bus %s %c %s %g", buses_bus_names[g], 'A' + l,
                             buses_fault_names[f->kind], f->value);
                } else {
                    snprintf(buf, size, "bus %s %c %s", buses_bus_names[g], 'A' + l, buses_fault_names[f->kind]);
                }
                return true;
            }
        }
    }
    return false;
}

static int find_name(const char *const *t, int n, const char *s)
{
    int i;
    for (i = 0; s != NULL && i < n; i++) {
        if (strcmp(t[i], s) == 0) {
            return i;
        }
    }
    return -1;
}

static int lane_arg(const char *s)
{
    if (s == NULL || s[0] == '\0' || s[1] != '\0') return -1;
    if (s[0] >= 'A' && s[0] <= 'C') return s[0] - 'A';
    if (s[0] >= 'a' && s[0] <= 'c') return s[0] - 'a';
    return -1;
}

/** Default value of a fault given without one. */
static double fault_default(uint8_t kind)
{
    switch (kind) {
    case BF_BER: return DP_BER_DEFAULT;
    case BF_DROP: return DP_DROP_DEFAULT;
    case BF_BABBLE: return DP_CAN_BABBLE_P;
    case BF_NACK: return DP_NACK_DEFAULT;
    case BF_TEMP: return DP_TEMP_FAULT_C;
    case BF_VOLT: return DP_VOLT_FAULT_V;
    case BF_CURRENT: return DP_CURRENT_FAULT_A;
    case BF_SWITCH: return 1.0;
    default: return 0.0;
    }
}

bool buses_command(void *world, char **tok, int n)
{
    world_t *w = (world_t *)world;
    int bus, lane, kind;
    double v = 0.0;
    if (n == 2 && strcmp(tok[1], "clear") == 0) {
        buses_fault_clear(&w->bus);
        world_event(w, "INFO", "All bus faults removed");
        return true;
    }
    if (n == 3 && strcmp(tok[1], "watch") == 0) {
        if (strcmp(tok[2], "off") == 0) {
            w->bus.watch = -1;
            return true;
        }
        lane = lane_arg(tok[2]);
        if (lane < 0) return false;
        w->bus.watch = (int8_t)lane;
        return true;
    }
    if (n < 4 || n > 5) return false;
    bus = find_name(buses_bus_names, BUS_N, tok[1]);
    lane = lane_arg(tok[2]);
    kind = find_name(buses_fault_names, BF_N, tok[3]);
    if (bus < 0 || lane < 0 || kind < 0) return false;
    if (kind != BF_NONE && (k_allowed[bus] & FB(kind)) == 0u) return false;
    if (n == 5) {
        char *end;
        v = strtod(tok[4], &end);
        if (end == tok[4] || *end != '\0' || !isfinite(v) || v < 0.0) return false;
    } else {
        v = fault_default((uint8_t)kind);
    }
    if (kind == BF_SWITCH && (v < 1.0 || v > (double)HAL_ENGINES)) return false;
    {
        bus_fault_t *f = &w->bus.lane[lane].f[bus];
        f->kind = (uint8_t)kind;
        f->value = (kind == BF_NONE) ? 0.0 : v;
        f->done = false;
    }
    if (kind == BF_NONE) {
        world_event(w, "INFO", "Injected: bus %s %c restored", tok[1], 'A' + lane);
    } else {
        world_event(w, "WARN", "Injected: bus %s %c %s %g", tok[1], 'A' + lane, tok[3], v);
    }
    return true;
}
