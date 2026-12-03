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

const char *const bcu_host_fault_names[BCUF_COUNT] = { "none",  "halt",  "gyro",   "incept",    "erroneous",  "upset",
                                                       "clock", "arith", "arith1", "link_tail", "link_tail_a" };

/** A known-answer table with one wrong answer: what a processor that computes wrongly would find. */
static const bcu_kat_t k_wrong_kat = {
    { BCU_KAT_STICK_COLL, BCU_KAT_STICK_LON, BCU_KAT_STICK_LAT, BCU_KAT_STICK_PED },
    { BCU_KAT_RATE_P, BCU_KAT_RATE_Q, BCU_KAT_RATE_R },
    { BCU_KAT_LAW_COLL, BCU_KAT_LAW_LON, BCU_KAT_LAW_LAT + 1, BCU_KAT_LAW_PED },
    { BCU_KAT_MIX_FWD, BCU_KAT_MIX_LEFT, BCU_KAT_MIX_RIGHT, BCU_KAT_MIX_TAIL },
    { BCU_KAT_UNMIX_COLL, BCU_KAT_UNMIX_LON, BCU_KAT_UNMIX_LAT, BCU_KAT_UNMIX_PED }
};

/** Start the unit's software: at power-up, after a restart by the watchdog, and when a failure is removed. */
static void software_start(bcu_host_t *h)
{
    bcu_init(&h->bcu, &h->io);
    if (h->fault == BCUF_ARITH || h->fault == BCUF_ARITH_ONCE) {
        h->bcu.kat = &k_wrong_kat;
    }
    h->ticks = 0u;
    h->log_seen = 0u;
    h->tx_seen = h->io.tx_count;
    h->wdg_last = h->io.wdg;
    h->wdg_ticks = 0u;
}

/** Power-up of the unit and of its watchdog: no restart counted yet, one allowed until the software says. */
static void power_up(bcu_host_t *h)
{
    h->io.restarts = 0u;
    h->io.wdg_budget = (uint8_t)BCU_RESTARTS_STANDBY;
    h->restart_left = 0u;
    h->locked = false;
    software_start(h);
}

/** The injected opens of the backup link, given to the actuator model when the failure changes. */
static void link_faults(world_t *w)
{
    uint8_t k;
    for (k = 0; k < BCU_MCE_CH; k++) {
        bool open = (w->bcu.fault == BCUF_LINK_TAIL) || ((w->bcu.fault == BCUF_LINK_TAIL_A) && (k == 0u));
        act_sys_backup_open(&w->acts, (uint8_t)BCU_ACT_TAIL, k, open);
    }
}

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
    power_up(h);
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
    power_up(h);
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

/** The unit's watchdog (hardware): one simulator step. True while it lets the software run. */
static bool watchdog(world_t *w)
{
    bcu_host_t *h = &w->bcu;
    h->osc += (uint32_t)WORLD_STEP_US; /* its 1 MHz oscillator */
    h->io.osc = (uint16_t)(h->osc & UINT16_MAX);
    if (h->locked) {
        return false;
    }
    if (h->restart_left > 0u) {
        h->restart_left--;
        if (h->restart_left == 0u) {
            if (h->fault == BCUF_UPSET || h->fault == BCUF_ARITH_ONCE) {
                h->fault = BCUF_NONE; /* a single upset: gone with the restart */
            }
            software_start(h);
        }
        return false;
    }
    if (h->io.wdg != h->wdg_last) {
        h->wdg_last = h->io.wdg;
        h->wdg_ticks = 0u;
    } else if (++h->wdg_ticks >= BCUH_WDG_TICKS) {
        h->wdg_ticks = 0u;
        if (h->io.restarts < h->io.wdg_budget) {
            h->io.restarts++;
            h->n_restarts++;
            h->restart_left = BCUH_RESTART_TICKS;
            world_event(w, "WARN", "Backup control unit: its watchdog restarts it (restart %u of %u allowed)",
                        (unsigned)h->io.restarts, (unsigned)h->io.wdg_budget);
        } else {
            h->locked = true;
            h->io.dout = (uint8_t)BCU_DOUT_FAULT; /* the watchdog holds the fault output */
            world_event(w, "ALERT", "Backup control unit: stopped for good, its watchdog has used its %u restart(s)",
                        (unsigned)h->io.wdg_budget);
        }
        return false;
    } else {
        /* toggled in time */
    }
    return true;
}

void bcu_host_step(world_t *w)
{
    bcu_host_t *h = &w->bcu;
    bool on = elec_powered(&w->elec, EL_C_BCU);
    bool runs;
    if (on && !h->powered) {
        power_up(h); /* the software starts from nothing, and the watchdog counts from 0 */
    }
    h->powered = on;
    act_sys_backup_switch(&w->acts, h->sw);
    if (h->reset_left > 0.0) {
        h->reset_left -= (double)WORLD_STEP_US * PHYS_S_PER_US;
    }
    if (!on || !watchdog(w)) {
        h->engaged = false;
        h->acked = false;
        return;
    }
    h->ticks++;
    if (h->ticks < BCUH_TICKS_PER_FRAME + ((h->fault == BCUF_CLOCK) ? BCUH_CLOCK_SLOW_TICKS : 0u)) {
        return;
    }
    h->ticks = 0u;
    sensors(w);
    link_in(w);
    runs = (h->fault != BCUF_HALT) && (h->fault != BCUF_UPSET);
    if (runs) {
        bcu_step(&h->bcu);
        link_out(w);
        events(w);
    }
    h->engaged = runs && !h->bcu.halted && ((h->io.dout & BCU_DOUT_ENGAGED) != 0u);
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
    if (h->fault == BCUF_HALT || h->fault == BCUF_UPSET || h->locked || h->restart_left > 0u || h->bcu.halted) return "HALTED";
    return (h->bcu.state == (uint8_t)BCU_ST_ENGAGED) ? "ENGAGED" : "STANDBY";
}

const char *bcu_host_fault_text(const world_t *w)
{
    return (w->bcu.fault != BCUF_NONE) ? bcu_host_fault_names[w->bcu.fault] : NULL;
}

void bcu_host_fault_clear(world_t *w)
{
    bcu_host_t *h = &w->bcu;
    bool was_stopped = (h->fault == BCUF_HALT) || h->locked || h->bcu.halted;
    h->fault = BCUF_NONE;
    link_faults(w);
    if (was_stopped && h->restart_left == 0u) {
        power_up(h); /* the failure removed (the unit repaired): it starts as at power-up */
    }
}

bool bcu_host_command(world_t *w, char **tok, int n, int first)
{
    bcu_host_t *h = &w->bcu;
    int i;
    if (first != 0) {
        /* fault bcu <halt|gyro|incept|erroneous|upset|clock|arith|arith1|link_tail|link_tail_a|none> */
        if (n != CMD_WORDS_1ARG) return false;
        for (i = 0; i < BCUF_COUNT; i++) {
            if (strcmp(tok[CMD_ARG1], bcu_host_fault_names[i]) == 0) break;
        }
        if (i == BCUF_COUNT) return false;
        if (i == BCUF_NONE) {
            bcu_host_fault_clear(w);
        } else {
            h->fault = (uint8_t)i;
            link_faults(w);
            if (i == BCUF_ARITH || i == BCUF_ARITH_ONCE) {
                h->bcu.kat = &k_wrong_kat; /* found by the known-answer test of the next frame */
            }
        }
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
