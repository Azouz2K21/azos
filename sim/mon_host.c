/**
 * @file mon_host.c
 * @brief The lane monitors' computers in the simulator (see mon_host.h).
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "actuator.h"
#include "commands_params.h"
#include "mon_host.h"
#include "mon_link.h"
#include "world.h"

/* a monitor's frame is a whole number of simulator steps */
AZOS_STATIC_ASSERT((MONH_TICKS_PER_FRAME * WORLD_STEP_US) == MON_FRAME_US, mon_frame_is_whole_steps);
AZOS_STATIC_ASSERT(HAL_ACTS == MON_ACTS, mon_acts_are_the_lanes_acts);

const char *const mon_host_fault_names[MONF_COUNT] = { "none", "halt", "frozen", "gyro", "clock", "relay" };

static const char *const k_levels[] = { "INFO", "INFO", "WARN", "ALERT", "ALERT" };
static const char *const k_axes[MON_AXES] = { "collective", "longitudinal", "lateral", "pedal" };

/* measurement (verification only): shared by every world of the process */
static mon_host_stats_t g_stats;
static int g_measure = -1;

/** True when AZOS_MON_MEASURE asks for trips to be counted, not acted on. */
static bool measuring(void)
{
    if (g_measure < 0) {
        const char *e = getenv("AZOS_MON_MEASURE");
        g_measure = (e != NULL && e[0] != '\0' && e[0] != '0') ? 1 : 0;
    }
    return g_measure == 1;
}

/** A value as sensor counts: rounded, limited to 16 bits. */
static int16_t counts(double v)
{
    double r = floor(v + MONH_ROUND);
    if (r > (double)INT16_MAX) r = (double)INT16_MAX;
    if (r < (double)INT16_MIN) r = (double)INT16_MIN;
    return (int16_t)r;
}

/** The software starts from nothing (power-up or its watchdog), with the discretes as they are. */
static void restart(world_t *w, uint8_t lane)
{
    mon_unit_t *u = &w->mon[lane];
    uint8_t din = u->closed ? 0u : MON_DIN_OPEN;
    din = (uint8_t)(din | (w->heli.wow ? MON_DIN_GROUND : 0u));
    din = (uint8_t)(din | (w->ck.direct_sw ? MON_DIN_DIRECT : 0u));
    u->io.din = din;
    mon_init(&u->mon, &u->io);
    u->ticks = 0u;
    u->log_seen = 0u;
    u->tx_seen = u->io.tx_count;
    u->wdg_ok = true;
    u->wdg_same = 0u;
    u->wdg_last = u->io.wdg;
    memset(u->e_have, 0, sizeof(u->e_have));
}

void mon_host_init(world_t *w)
{
    uint8_t i;
    for (i = 0; i < HAL_LANES; i++) {
        mon_unit_t *u = &w->mon[i];
        memset(u, 0, sizeof(*u));
        u->closed = true; /* powers up in the first step, with its lane */
    }
    w->mon_reset_left = 0.0;
}

void mon_host_start(world_t *w)
{
    mon_host_init(w);
}

/** The monitor's inputs: its lane's sensors as the lane's sensor model gives them, through its own
    receivers, and its discretes. A lane sensor whose output is frozen repeats its messages. */
static void sensors(world_t *w, uint8_t lane)
{
    mon_unit_t *u = &w->mon[lane];
    mon_io_t *io = &u->io;
    const sim_lane_t *L = &w->lane[lane];
    const hal_sitl_io_t *li = &L->io;
    const double rate[MON_GYROS] = { li->imu.p, li->imu.q, li->imu.r };
    const double pos[MON_AXES] = { li->inc.coll, li->inc.lon, li->inc.lat, li->inc.ped };
    bool gyro_frozen = (u->fault == MONF_GYRO) || (L->sf[SF_IMU].mode == FM_FREEZE);
    bool live = (L->run == LP_RUNNING); /* the sensor models run with the lane (sim/sensors.c) */
    uint8_t din = (uint8_t)(io->din & MON_DIN_OPEN);
    int i;
    if (live && li->imu_ok) {
        for (i = 0; i < MON_GYROS; i++) {
            io->gyro[i] = counts(rate[i] / PHYS_D2R * (double)MON_GYRO_LSB_PER_DPS);
        }
        io->gyro_rx++;
        if (!gyro_frozen) {
            io->gyro_seq++;
        }
    }
    io->gyro_status = (li->imu.status != 0u) ? 1u : 0u;
    if (live && li->inc_ok) {
        for (i = 0; i < MON_AXES; i++) {
            io->incept[i] = counts(pos[i] * (double)MON_INCEPT_FS);
        }
        io->incept_rx++;
        if (L->sf[SF_INCEPT].mode != FM_FREEZE) {
            io->incept_ref = (io->incept_ref == (int16_t)MON_INCEPT_REF_LO) ? (int16_t)MON_INCEPT_REF_HI : (int16_t)MON_INCEPT_REF_LO;
        }
    }
    din = (uint8_t)(din | (w->heli.wow ? MON_DIN_GROUND : 0u));
    din = (uint8_t)(din | (w->ck.direct_sw ? MON_DIN_DIRECT : 0u));
    din = (uint8_t)(din | ((w->mon_reset_left > 0.0) ? MON_DIN_RESET : 0u));
    io->din = din;
    u->osc += (double)MON_OSC_PER_FRAME * ((u->fault == MONF_CLOCK) ? MONH_CLOCK_FAULT : 1.0);
    io->osc = (uint16_t)((uint32_t)fmod(u->osc, (double)(UINT16_MAX + 1u)));
}

/** The tap frames of the lane's four MCE channels; a "frozen" monitor gets the kept ones again. */
static void link_in(world_t *w, uint8_t lane)
{
    mon_unit_t *u = &w->mon[lane];
    uint8_t a;
    for (a = 0; a < MON_ACTS; a++) {
        uint8_t f[MON_TAP_BYTES];
        if (act_sys_mon_tap(&w->acts, a, lane, f)) {
            if (u->fault != MONF_FROZEN) {
                memcpy(u->frozen[a], f, sizeof(f));
            }
            memcpy(u->io.rx[a], u->frozen[a], sizeof(f));
            u->io.rx_count[a]++;
        }
    }
}

/** The relay coils: driven only by a powered monitor whose watchdog has not bitten. The relay
    latches; the trip coil wins. In measurement a trip does not drive it (measure() takes it off);
    the relay test at start still does. */
static void coils(mon_unit_t *u)
{
    bool trip = u->powered && u->wdg_ok && ((u->io.dout & MON_DOUT_TRIP) != 0u);
    bool close = u->powered && u->wdg_ok && ((u->io.dout & MON_DOUT_CLOSE) != 0u);
    if (trip && (u->fault != MONF_RELAY)) {
        u->closed = false;
    } else if (close && !trip) {
        u->closed = true;
    } else {
        /* latched */
    }
    u->io.din = (uint8_t)((u->io.din & ~MON_DIN_OPEN) | (u->closed ? 0u : MON_DIN_OPEN));
}

/** New fault records of the monitor as events of the ground station. */
static void events(world_t *w, uint8_t lane)
{
    mon_unit_t *u = &w->mon[lane];
    while (u->log_seen != u->mon.log_count) {
        const mon_fault_rec_t *r = &u->mon.log[u->log_seen % MON_LOG_N];
        world_event(w, k_levels[r->severity % (sizeof(k_levels) / sizeof(k_levels[0]))], "Lane %c monitor: %s (%s line %u, detail %u)",
                    'A' + lane, mon_fault_text(r->code), r->func, (unsigned)r->line, (unsigned)r->detail);
        u->log_seen++;
    }
}

/** Measurement: the deviations against the band edges, and trips counted and cleared. */
static void measure(world_t *w, uint8_t lane)
{
    mon_unit_t *u = &w->mon[lane];
    mon_t *m = &u->mon;
    unsigned x;
    for (x = 0; x < MON_AXES; x++) {
        double e = (double)(m->meas[x] - m->center[x]);
        bool live = m->watched[x] && (m->settle[x] == 0u);
        if (live) {
            double edge = (m->dev[x] >= 0) ? (double)m->lim_hi[x] : -(double)m->lim_lo[x];
            double r = (edge > 0.0) ? fabs((double)m->dev[x]) / edge : 0.0;
            if (r > g_stats.peak[x]) g_stats.peak[x] = r;
            if (m->count[x] > g_stats.count[x]) g_stats.count[x] = m->count[x];
            if (u->e_have[x]) {
                double s = fabs(e - u->e_prev[x]) / (double)MON_RATE_MAX;
                if (s > g_stats.rate[x]) g_stats.rate[x] = s;
            }
        }
        u->e_prev[x] = e;
        u->e_have[x] = live;
    }
    if (m->tripped && (m->trip_why != (uint8_t)MON_WHY_NONE) && (m->state == (uint8_t)MON_ST_RUN)) {
        if (g_stats.trips == 0u) {
            snprintf(g_stats.first, sizeof(g_stats.first), "lane %c %s %s t=%.2f", 'A' + lane, k_axes[m->trip_axis % MON_AXES],
                     (m->trip_why == (uint8_t)MON_WHY_SIZE) ? "size" : "rate", (double)(w->ms - w->epoch_ms) / PHYS_MS_PER_S);
        }
        g_stats.trips++;
        if (measuring()) {
            m->tripped = false; /* test equipment: keep measuring */
            m->trip_why = (uint8_t)MON_WHY_NONE;
            u->io.dout = (uint8_t)(u->io.dout & ~MON_DOUT_TRIP); /* and keep the lane in */
        }
    }
}

/* trace (verification only): AZOS_MON_TRACE=<file> writes lane A's band inputs every frame */
static FILE *g_trace;
static int g_trace_on = -1;

/** Write one frame of lane A's band inputs to the trace file, when one is asked for. */
static void trace(world_t *w, uint8_t lane)
{
    const mon_t *m = &w->mon[lane].mon;
    unsigned x;
    if (g_trace_on < 0) {
        const char *e = getenv("AZOS_MON_TRACE");
        g_trace_on = 0;
        if (e != NULL && e[0] != 0) {
            g_trace = fopen(e, "a");
            g_trace_on = (g_trace != NULL) ? 1 : 0;
        }
    }
    if (g_trace_on != 1 || lane != 0u) return;
    fprintf(g_trace, "%.3f %u %u", (double)(w->ms - w->epoch_ms) / PHYS_MS_PER_S, (unsigned)m->io->din, (unsigned)m->state);
    for (x = 0; x < MON_AXES; x++) {
        fprintf(g_trace, " %u %ld %ld %ld", m->watched[x] ? 1u : 0u, (long)m->meas[x], (long)m->center[x], (long)m->incept.used[x]);
    }
    for (x = 0; x < MON_GYROS; x++) {
        fprintf(g_trace, " %ld", (long)m->gyro.used[x]);
    }
    fputc('\n', g_trace);
}

void mon_host_trace_mark(const char *name)
{
    if (g_trace_on == 1 && g_trace != NULL) {
        fprintf(g_trace, "# %s\n", name);
        fflush(g_trace);
    }
}

mon_host_stats_t mon_host_stats_take(void)
{
    mon_host_stats_t s = g_stats;
    memset(&g_stats, 0, sizeof(g_stats));
    return s;
}

/** One frame of lane's monitor. */
static void frame(world_t *w, uint8_t lane)
{
    mon_unit_t *u = &w->mon[lane];
    bool tripped_before = u->mon.tripped;
    sensors(w, lane);
    link_in(w, lane);
    if (u->fault != MONF_HALT) {
        mon_step(&u->mon);
        if (u->io.tx_count != u->tx_seen) {
            u->tx_seen = u->io.tx_count;
            if (u->wdg_ok) {
                act_sys_mon_status(&w->acts, lane, u->io.tx);
            }
        }
        events(w, lane);
        measure(w, lane);
        trace(w, lane);
        if (u->mon.tripped && !tripped_before && !measuring()) {
            world_event(w, "ALERT", "Lane %c monitor tripped (%s): lane cut off", 'A' + lane, k_axes[u->mon.trip_axis % MON_AXES]);
        }
    }
    if (u->io.wdg != u->wdg_last) {
        u->wdg_last = u->io.wdg;
        u->wdg_same = 0u;
    } else if (++u->wdg_same >= MONH_WDG_FRAMES && u->wdg_ok) {
        u->wdg_ok = false;
        world_event(w, "WARN", "Lane %c monitor: watchdog timeout, trip coil disabled", 'A' + lane);
    }
}

void mon_host_step(world_t *w)
{
    uint8_t i;
    if (w->mon_reset_left > 0.0) {
        w->mon_reset_left -= (double)WORLD_STEP_US * PHYS_S_PER_US;
    }
    for (i = 0; i < HAL_LANES; i++) {
        mon_unit_t *u = &w->mon[i];
        bool on = w->lane[i].powered;
        if (on && !u->powered) {
            u->powered = true;
            restart(w, i); /* power-up: the software starts from nothing, the relay as it was left */
        }
        u->powered = on;
        if (on) {
            u->ticks++;
            if (u->ticks >= MONH_TICKS_PER_FRAME) {
                u->ticks = 0u;
                frame(w, i);
            }
        }
        coils(u);
    }
}

bool mon_host_closed(const world_t *w, uint8_t lane)
{
    return (lane < HAL_LANES) && w->mon[lane].closed;
}

const char *mon_host_state(const world_t *w, uint8_t lane)
{
    const mon_unit_t *u;
    if (lane >= HAL_LANES) return "OFF";
    u = &w->mon[lane];
    if (!u->powered) return "OFF";
    if (u->fault == MONF_HALT || !u->wdg_ok) return "HALTED";
    if (u->mon.tripped || !u->closed) return "TRIPPED";
    if (u->mon.state == (uint8_t)MON_ST_PBIT) return "PBIT";
    if (u->mon.state == (uint8_t)MON_ST_FAILED) return "FAILED";
    return u->mon.ok ? "OK" : "NO CHECK";
}

const char *mon_host_fault_text(const world_t *w, uint8_t lane)
{
    return (lane < HAL_LANES && w->mon[lane].fault != MONF_NONE) ? mon_host_fault_names[w->mon[lane].fault] : NULL;
}

void mon_host_fault_clear(world_t *w)
{
    uint8_t l;
    for (l = 0; l < HAL_LANES; l++) {
        mon_unit_t *u = &w->mon[l];
        if (u->fault == MONF_HALT && u->powered) {
            restart(w, l);
        }
        u->fault = MONF_NONE;
    }
}

bool mon_host_command(world_t *w, char **tok, int n, int first)
{
    int i, lo, hi, l;
    if (first != 0) {
        /* fault mon <A|B|C|all> <halt|frozen|gyro|clock|relay|none> */
        const char *who;
        if (n != CMD_WORDS_2ARG) return false;
        who = tok[CMD_ARG1];
        if (strcmp(who, "all") == 0) {
            lo = 0;
            hi = HAL_LANES - 1;
        } else if (who[0] != '\0' && who[1] == '\0' && ((who[0] >= 'A' && who[0] <= 'C') || (who[0] >= 'a' && who[0] <= 'c'))) {
            lo = hi = (who[0] >= 'a') ? who[0] - 'a' : who[0] - 'A';
        } else {
            return false;
        }
        for (i = 0; i < MONF_COUNT; i++) {
            if (strcmp(tok[CMD_ARG2], mon_host_fault_names[i]) == 0) break;
        }
        if (i == MONF_COUNT) return false;
        for (l = lo; l <= hi; l++) {
            mon_unit_t *u = &w->mon[l];
            if (u->fault == MONF_HALT && i != MONF_HALT && u->powered) {
                restart(w, (uint8_t)l); /* its watchdog restarts it */
            }
            u->fault = (uint8_t)i;
            world_event(w, i ? "WARN" : "INFO", "Injected: lane %c monitor %s", 'A' + l, tok[CMD_ARG2]);
        }
        return true;
    }
    if (n == CMD_WORDS_NOARG && strcmp(tok[1], "reset") == 0) {
        w->mon_reset_left = MONH_RESET_HOLD_S;
        world_event(w, "INFO", "MON RESET pressed");
        return true;
    }
    return false;
}
