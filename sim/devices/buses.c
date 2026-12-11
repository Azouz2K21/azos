/**
 * @file buses.c
 * @brief Avionics bus models: lane hooks, fault injection and the helpers shared by the device
 *        models. See buses.h.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "buses.h"
#include "commands_params.h"
#include "world.h"

const char *const buses_bus_names[BUS_N] = { "ahrs", "adc", "ra", "gnss", "wrap", "can", "canb", "ccdl",
                                             "imu", "ain", "mag", "i2c", "board", "din", "cane" };
const char *const buses_fault_names[BF_N] = { "none", "ber", "drop", "babble", "stuck", "label", "ssm",
                                              "sdi", "off", "busoff", "crc", "rci", "dlc", "echo",
                                              "nack", "temp", "volt", "current", "fram", "switch", "ncd" };

#define FB(k) (1u << (k))
/** Faults each bus accepts. */
static const uint32_t k_allowed[BUS_N] = {
    FB(BF_BER) | FB(BF_DROP) | FB(BF_BABBLE) | FB(BF_LABEL) | FB(BF_SSM) | FB(BF_SDI) | FB(BF_OFF) |
        FB(BF_NCD),                                                                                 /* ahrs */
    FB(BF_BER) | FB(BF_DROP) | FB(BF_BABBLE) | FB(BF_LABEL) | FB(BF_SSM) | FB(BF_SDI) | FB(BF_OFF) |
        FB(BF_NCD),                                                                                 /* adc */
    FB(BF_BER) | FB(BF_DROP) | FB(BF_BABBLE) | FB(BF_LABEL) | FB(BF_SSM) | FB(BF_SDI) | FB(BF_OFF) |
        FB(BF_NCD),                                                                                 /* ra */
    FB(BF_BER) | FB(BF_DROP) | FB(BF_BABBLE) | FB(BF_LABEL) | FB(BF_SSM) | FB(BF_SDI) | FB(BF_OFF) |
        FB(BF_NCD),                                                                                 /* gnss */
    FB(BF_BER) | FB(BF_DROP) | FB(BF_OFF),                                                          /* wrap */
    FB(BF_BER) | FB(BF_DROP) | FB(BF_BABBLE) | FB(BF_STUCK) | FB(BF_CRC) | FB(BF_RCI) | FB(BF_DLC) |
        FB(BF_OFF) | FB(BF_BUSOFF) | FB(BF_ECHO),                                                   /* can (CAN-A) */
    FB(BF_BER) | FB(BF_DROP) | FB(BF_BABBLE) | FB(BF_STUCK) | FB(BF_CRC) | FB(BF_RCI) | FB(BF_DLC) |
        FB(BF_OFF) | FB(BF_BUSOFF) | FB(BF_ECHO),                                                   /* canb (CAN-B) */
    FB(BF_BER) | FB(BF_DROP) | FB(BF_BABBLE) | FB(BF_OFF),                                          /* ccdl */
    FB(BF_BER) | FB(BF_OFF) | FB(BF_STUCK),                                                         /* imu */
    FB(BF_BER) | FB(BF_OFF),                                                                        /* ain */
    FB(BF_BER) | FB(BF_OFF),                                                                        /* mag */
    FB(BF_BER) | FB(BF_NACK),                                                                       /* i2c */
    FB(BF_TEMP) | FB(BF_VOLT) | FB(BF_CURRENT) | FB(BF_FRAM),                                       /* board */
    FB(BF_SWITCH),                                                                                  /* din */
    FB(BF_BER) | FB(BF_DROP) | FB(BF_BABBLE) | FB(BF_STUCK) | FB(BF_CRC) | FB(BF_RCI) | FB(BF_DLC) |
        FB(BF_OFF) | FB(BF_BUSOFF) | FB(BF_ECHO)                                                    /* cane (CAN-E) */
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
    case BUS_CAN: return (double)BP_CAN_A_BPS;
    case BUS_CANB: return (double)BP_CAN_B_BPS;
    case BUS_CANE: return (double)BP_CAN_E_BPS;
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

/* ---- Board values ------------------------------------------------------------------------- */

/** Lane board temperature and supply current read by the I2C sensors (an injected board fault
 *  replaces the nominal value). */
static void board_update(world_t *w, uint8_t lane)
{
    dev_lane_t *d = &w->bus.lane[lane];
    d->board_temp_c = (d->f[BUS_BOARD].kind == BF_TEMP) ? d->f[BUS_BOARD].value : DP_BOARD_TEMP_C;
    d->lane_current_a = (d->f[BUS_BOARD].kind == BF_CURRENT) ? d->f[BUS_BOARD].value : DP_LANE_CURRENT_A;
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
    buses_fault_clear(b);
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
    board_update(w, lane);
    discretes(w, lane);
    dev_a429_prime(world, lane);
    dev_can_boot(world, lane);
}

/** Discrete inputs and rotor speed capture from the lane's device values. */
static void discretes(world_t *w, uint8_t lane)
{
    hal_sitl_io_t *io = &w->lane[lane].io;
    const bus_fault_t *f = &w->bus.lane[lane].f[BUS_DIN];
    static const uint16_t k_idle[HAL_ENGINES] = { BP_DIN_ENG1_IDLE, BP_DIN_ENG2_IDLE };
    static const uint16_t k_fly[HAL_ENGINES] = { BP_DIN_ENG1_FLY, BP_DIN_ENG2_FLY };
    uint16_t din = 0u;
    uint8_t e;
    din = (uint16_t)(din | (io->cockpit.wow ? BP_DIN_WOW : 0u));
    din = (uint16_t)(din | (io->cockpit.maint_switch ? BP_DIN_MAINT : 0u));
    din = (uint16_t)(din | (io->cockpit.direct_law ? BP_DIN_DIRECT : 0u));
    din = (uint16_t)(din | (io->act_fb.engaged ? BP_DIN_RELAY : 0u));
    din = (uint16_t)(din | (io->cockpit.rotor_brake ? BP_DIN_RBRK_ON : BP_DIN_RBRK_OFF));
    for (e = 0; e < HAL_ENGINES; e++) {
        if (io->cockpit.eng_switch[e] == (uint8_t)HAL_ENG_SW_IDLE) {
            din = (uint16_t)(din | k_idle[e]);
        } else if (io->cockpit.eng_switch[e] == (uint8_t)HAL_ENG_SW_FLY) {
            din = (uint16_t)(din | k_fly[e]);
        }
        if (f->kind == BF_SWITCH && (uint8_t)(f->value - 1.0) == e) {
            din = (uint16_t)(din | k_idle[e] | k_fly[e]);
        }
    }
    if (f->kind == BF_SWITCH && (uint8_t)(f->value - 1.0) == HAL_ENGINES) {
        din = (uint16_t)(din | BP_DIN_RBRK_OFF | BP_DIN_RBRK_ON); /* rotor brake lever: both contacts */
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
    board_update(w, lane);
    if (fb->kind == BF_FRAM && !fb->done) {
        uint32_t page = (fb->value > 0.0) ? (uint32_t)fb->value : DP_FRAM_PAGE_DEFAULT;
        uint32_t at = ((page % BP_FRAM_PAGES) * BP_FRAM_PAGE) + DP_FRAM_FLIP_AT;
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
    uint8_t i, b;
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
    /* bus clear | bus watch <lane|off> | bus <bus> <lane> <fault> [value], the words of a failure */
    if (n == CMD_WORDS_NOARG && strcmp(tok[1], "clear") == 0) {
        buses_fault_clear(&w->bus);
        world_event(w, "INFO", "All bus faults removed");
        return true;
    }
    if (n == CMD_WORDS_1ARG && strcmp(tok[1], "watch") == 0) {
        if (strcmp(tok[CMD_ARG1], "off") == 0) {
            w->bus.watch = -1;
            return true;
        }
        lane = lane_arg(tok[CMD_ARG1]);
        if (lane < 0) return false;
        w->bus.watch = (int8_t)lane;
        return true;
    }
    if (n < CMD_FAULT_WORDS || n > CMD_FAULT_WORDS_VALUE) return false;
    bus = find_name(buses_bus_names, BUS_N, tok[1]);
    lane = lane_arg(tok[CMD_FAULT_UNIT]);
    kind = find_name(buses_fault_names, BF_N, tok[CMD_FAULT_MODE]);
    if (bus < 0 || lane < 0 || kind < 0) return false;
    if (kind != BF_NONE && (k_allowed[bus] & FB(kind)) == 0u) return false;
    if (n == CMD_FAULT_WORDS_VALUE) {
        char *end;
        v = strtod(tok[CMD_FAULT_VALUE], &end);
        if (end == tok[CMD_FAULT_VALUE] || *end != '\0' || !isfinite(v) || v < 0.0) return false;
    } else {
        v = fault_default((uint8_t)kind);
    }
    if (kind == BF_SWITCH && (v < 1.0 || v > (double)HAL_ENGINES + 1.0)) return false; /* last: rotor brake */
    {
        bus_fault_t *f = &w->bus.lane[lane].f[bus];
        f->kind = (uint8_t)kind;
        f->value = (kind == BF_NONE) ? 0.0 : v;
        f->done = false;
    }
    if (kind == BF_NONE) {
        world_event(w, "INFO", "Injected: bus %s %c restored", tok[1], 'A' + lane);
    } else {
        world_event(w, "WARN", "Injected: bus %s %c %s %g", tok[1], 'A' + lane, tok[CMD_FAULT_MODE], v);
    }
    return true;
}
