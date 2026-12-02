/**
 * @file bcu_host.c
 * @brief The backup control unit's computer in the simulator (see bcu_host.h).
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "actuator.h"
#include "bcu_host.h"
#include "bcu_link.h"
#include "commands_params.h"
#include "noise.h"
#include "world.h"

/* the unit's frame is a whole number of simulator steps */
AZOS_STATIC_ASSERT((BCUH_TICKS_PER_FRAME * WORLD_STEP_US) == BCU_FRAME_US, bcu_frame_is_whole_steps);

const char *const bcu_host_fault_names[BCUF_COUNT] = { "none", "halt", "gyro", "incept", "erroneous" };

static const char *const k_levels[] = { "INFO", "INFO", "WARN", "ALERT", "ALERT" };

/** A value as sensor counts: rounded, limited to 16 bits. */
static int16_t counts(double v)
{
    double r = floor(v + BCUH_ROUND);
    if (r > (double)INT16_MAX) r = (double)INT16_MAX;
    if (r < (double)INT16_MIN) r = (double)INT16_MIN;
    return (int16_t)r;
}

static void draw_errors(bcu_host_t *h)
{
    nz_rng_t r;
    int i;
    nz_seed(&r, BCUH_SEED);
    for (i = 0; i < BCU_GYROS; i++) {
        h->gyro_bias[i] = BCUH_GYRO_BIAS_DPS * nz_gauss(&r);
    }
    for (i = 0; i < BCU_AXES; i++) {
        h->incept_off[i] = BCUH_INCEPT_OFFSET * nz_gauss(&r);
    }
    h->rng = r;
}

void bcu_host_init(world_t *w)
{
    bcu_host_t *h = &w->bcu;
    memset(h, 0, sizeof(*h));
    draw_errors(h);
    bcu_init(&h->bcu, &h->io);
}

void bcu_host_start(world_t *w)
{
    bcu_host_t *h = &w->bcu;
    nz_rng_t rng = h->rng;
    double gb[BCU_GYROS], io[BCU_AXES];
    memcpy(gb, h->gyro_bias, sizeof(gb));
    memcpy(io, h->incept_off, sizeof(io));
    memset(h, 0, sizeof(*h));
    memcpy(h->gyro_bias, gb, sizeof(gb));
    memcpy(h->incept_off, io, sizeof(io));
    h->rng = rng;
    bcu_init(&h->bcu, &h->io);
}

/** The unit's own sensors and discretes from the aircraft and the cockpit. */
static void sensors(world_t *w)
{
    bcu_host_t *h = &w->bcu;
    bcu_io_t *io = &h->io;
    const double rate[BCU_GYROS] = { w->heli.p, w->heli.q, w->heli.r };
    const double pos[BCU_AXES] = { w->ck.coll, w->ck.lon, w->ck.lat, w->ck.ped };
    uint8_t din = 0u;
    int i;
    for (i = 0; i < BCU_GYROS; i++) {
        double dps = rate[i] / PHYS_D2R + h->gyro_bias[i] + BCUH_GYRO_NOISE_DPS * nz_gauss(&h->rng);
        io->gyro[i] = counts(dps * (double)BCU_GYRO_LSB_PER_DPS);
    }
    io->gyro_seq++;
    io->gyro_status = (h->fault == BCUF_GYRO) ? BCUH_GYRO_FAIL_STATUS : 0u;
    for (i = 0; i < BCU_AXES; i++) {
        double v = pos[i] + h->incept_off[i] + BCUH_INCEPT_NOISE * nz_gauss(&h->rng);
        io->incept[i] = counts(v * (double)BCU_INCEPT_FS);
    }
    if (h->fault != BCUF_INCEPT) {
        io->incept_seq++;
    }
    din = (uint8_t)(din | (h->sw ? BCU_DIN_SWITCH : 0u));
    din = (uint8_t)(din | (w->heli.wow ? BCU_DIN_WOW : 0u));
    din = (uint8_t)(din | ((h->reset_left > 0.0) ? BCU_DIN_RESET : 0u));
    io->din = din;
}

/** The status frames the motor control electronics send back on the backup link. */
static void link_in(world_t *w)
{
    bcu_io_t *io = &w->bcu.io;
    uint8_t a, k;
    for (a = 0; a < BCU_ACTS; a++) {
        for (k = 0; k < BCU_MCE_CH; k++) {
            uint8_t f[BCU_STS_BYTES];
            if (act_sys_backup_status(&w->acts, a, k, f)) {
                memcpy(io->rx[a][k], f, sizeof(f));
                io->rx_count[a][k]++;
            }
        }
    }
}

/** The command frame of this frame, to every channel; a unit with the "erroneous" failure sends
    engaged frames with every servo hard over instead. */
static void link_out(world_t *w)
{
    bcu_host_t *h = &w->bcu;
    if (h->fault == BCUF_ERRONEOUS) {
        bcu_cmd_frame_t c;
        uint8_t f[BCU_CMD_BYTES];
        int a;
        c.seq = ++h->seq_err;
        c.flags = (uint8_t)BCU_CMD_F_ENGAGE;
        for (a = 0; a < BCU_ACTS; a++) {
            c.pos[a] = (int16_t)BCU_Q15_ONE;
        }
        bcu_link_cmd_encode(&c, f);
        act_sys_backup_cmd(&w->acts, f);
    } else if (h->io.tx_count != h->tx_seen) {
        h->tx_seen = h->io.tx_count;
        act_sys_backup_cmd(&w->acts, h->io.tx);
    }
}

/** New fault records of the unit as events of the ground station. */
static void events(world_t *w)
{
    bcu_host_t *h = &w->bcu;
    while (h->log_seen != h->bcu.log_count) {
        const bcu_fault_rec_t *r = &h->bcu.log[h->log_seen % BCU_LOG_N];
        world_event(w, k_levels[r->severity % (sizeof(k_levels) / sizeof(k_levels[0]))], "Backup control unit: %s (%s line %u, detail %u)",
                    bcu_fault_text(r->code), r->func, (unsigned)r->line, (unsigned)r->detail);
        h->log_seen++;
    }
}

void bcu_host_step(world_t *w)
{
    bcu_host_t *h = &w->bcu;
    bool on = elec_powered(&w->elec, EL_C_BCU);
    if (on && !h->powered) {
        /* power-up: the software starts from nothing */
        bcu_init(&h->bcu, &h->io);
        h->ticks = 0u;
        h->log_seen = 0u;
        h->tx_seen = h->io.tx_count;
    }
    h->powered = on;
    act_sys_backup_switch(&w->acts, h->sw);
    if (h->reset_left > 0.0) {
        h->reset_left -= (double)WORLD_STEP_US * PHYS_S_PER_US;
    }
    if (!on) {
        h->engaged = false;
        return;
    }
    h->ticks++;
    if (h->ticks < BCUH_TICKS_PER_FRAME) {
        return;
    }
    h->ticks = 0u;
    sensors(w);
    link_in(w);
    if (h->fault != BCUF_HALT) {
        bcu_step(&h->bcu);
        link_out(w);
        events(w);
    }
    h->engaged = (h->fault != BCUF_HALT) && ((h->io.dout & BCU_DOUT_ENGAGED) != 0u);
    if (!h->engaged) {
        h->acked = false;
    }
}

bool bcu_host_engaged(const world_t *w)
{
    return w->bcu.powered && w->bcu.engaged;
}

const char *bcu_host_state(const world_t *w)
{
    const bcu_host_t *h = &w->bcu;
    if (!h->powered) return "OFF";
    if (h->fault == BCUF_HALT) return "HALTED";
    return (h->bcu.state == (uint8_t)BCU_ST_ENGAGED) ? "ENGAGED" : "STANDBY";
}

const char *bcu_host_fault_text(const world_t *w)
{
    return (w->bcu.fault != BCUF_NONE) ? bcu_host_fault_names[w->bcu.fault] : NULL;
}

bool bcu_host_command(world_t *w, char **tok, int n, int first)
{
    bcu_host_t *h = &w->bcu;
    int i;
    if (first != 0) {
        /* fault bcu <halt|gyro|incept|erroneous|none> */
        if (n != CMD_WORDS_1ARG) return false;
        for (i = 0; i < BCUF_COUNT; i++) {
            if (strcmp(tok[CMD_ARG1], bcu_host_fault_names[i]) == 0) break;
        }
        if (i == BCUF_COUNT) return false;
        if (h->fault == BCUF_HALT && i != BCUF_HALT) {
            bcu_init(&h->bcu, &h->io); /* its watchdog restarts it */
            h->log_seen = 0u;
            h->tx_seen = h->io.tx_count;
        }
        h->fault = (uint8_t)i;
        world_event(w, i ? "WARN" : "INFO", "Injected: backup control unit %s", tok[CMD_ARG1]);
        return true;
    }
    if (n == CMD_WORDS_NOARG && strcmp(tok[1], "reset") == 0) {
        h->reset_left = BCUH_RESET_HOLD_S;
        world_event(w, "INFO", "BACKUP RESET pressed");
        return true;
    }
    if (n == CMD_WORDS_1ARG && strcmp(tok[1], "sw") == 0) {
        bool on = strcmp(tok[CMD_ARG1], "on") == 0;
        if (!on && strcmp(tok[CMD_ARG1], "off") != 0) return false;
        h->sw = on;
        world_event(w, on ? "WARN" : "INFO", "BACKUP FCS switch %s", on ? "ON (guard lifted)" : "OFF");
        return true;
    }
    return false;
}
