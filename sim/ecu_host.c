/**
 * @file ecu_host.c
 * @brief The engine control units in the simulator (see ecu_host.h).
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "buses.h"
#include "commands_params.h"
#include "ecu_host.h"
#include "fcs_engine_params.h"
#include "noise_params.h"
#include "world.h"

/* a channel's frame is a whole number of simulator steps */
AZOS_STATIC_ASSERT((ECUH_TICKS_PER_FRAME * WORLD_STEP_US) == ECU_FRAME_US, ecu_frame_is_whole_steps);
AZOS_STATIC_ASSERT(ECU_LANES == HAL_LANES, ecu_lanes_are_the_lanes);
AZOS_STATIC_ASSERT(ECU_CHANNELS == BP_ECU_CH_PER_ENG, ecu_channels_are_the_bus_channels);
AZOS_STATIC_ASSERT(ECU_CAN_BYTES == BP_CAN_DATA_MAX, ecu_payload_is_a_can_payload);

const char *const ecu_host_fault_names[ECUF_COUNT] = { "none", "halt", "n1", "n2", "lever", "xch",
                                                       "xeng", "bus", "switch", "coil", "rx" };
const char *const ecu_host_fmu_fault_names[FMUF_COUNT] = { "none", "revstuck", "revheld", "revline" };
static const char *const k_levels[] = { "INFO", "INFO", "WARN", "ALERT", "ALERT" };
static const uint8_t k_sts_def[ECU_STS_MSGS] = { (uint8_t)BC_ECU_STS1, (uint8_t)BC_ECU_STS2 };

/* comparison with the lanes (verification only): shared by every world of the process */
static ecu_host_stats_t g_stats;

/* exceedances of the engine limits while the engines deliver power, whoever governs (verification only) */
static ecu_host_exceed_t g_exceed;
static double g_exc_run[HAL_ENGINES][ECUX_N];   /* time continuously above the limit, s */
static double g_exc_alert[HAL_ENGINES][ECUX_N]; /* time continuously above the alert threshold, s */

const ecu_host_exceed_t *ecu_host_exceed(void)
{
    return &g_exceed;
}

ecu_host_exceed_t ecu_host_exceed_take(void)
{
    ecu_host_exceed_t x = g_exceed;
    memset(&g_exceed, 0, sizeof(g_exceed));
    memset(g_exc_run, 0, sizeof(g_exc_run));
    memset(g_exc_alert, 0, sizeof(g_exc_alert));
    return x;
}

/** Whether a lane has logged one of its engine exceedance faults (looked at every ECUH_LANE_SCAN
    frames of a channel). */
static void lane_exceedance_faults(const world_t *w)
{
    static const fcs_fault_t k_code[ECUX_N] = { FLT_ENG_OVERTORQUE, FLT_ENG_N1_HIGH, FLT_ENG_OVERTEMP };
    unsigned l, i, q;
    for (l = 0; l < HAL_LANES; l++) {
        const fcs_p2_t *p2 = &w->lane[l].fcs.p2;
        for (i = 0; i < p2->n_faults; i++) {
            for (q = 0; q < (unsigned)ECUX_N; q++) {
                if (p2->faults[i].code == (fcs_fault_code_t)k_code[q]) g_exceed.lane_faults |= 1u << q;
            }
        }
    }
}

/** The engine against its active limits while its unit governs it. */
static void exceedances(const world_t *w, uint8_t e, const ecu_t *u)
{
    /* the OEI limits apply from the moment the other engine stops delivering power (its torque
       below ECU_ENGAGE_TQ), not only once the unit has entered its OEI state: the engine is
       physically alone for the fraction of a second the detection takes */
    const heli_engine_t *o = &w->heli.eng[1u - e];
    bool oei = ((u->e.state == (uint8_t)ECU_ENG_OEI) && (u->train == (uint8_t)ECU_TRAIN_NONE)) || !o->lit ||
               (o->torque < (double)ECU_ENGAGE_TQ);
    const double v[ECUX_N] = { w->heli.eng[e].torque, w->heli.eng[e].n1, w->heli.eng[e].tot };
    const double lim[ECUX_N] = { oei ? (double)ECU_OEI_TQ_MAX : (double)ECU_AEO_TQ_MAX,
                                 oei ? (double)ECU_OEI_N1_MAX : (double)ECU_AEO_N1_MAX,
                                 oei ? (double)ECU_OEI_TOT_MAX : (double)ECU_AEO_TOT_MAX };
    const double alert[ECUX_N] = { (double)ECU_TQ_TRANS_BAND, 0.0, 0.0 };
    int k;
    if (e == 0u && (u->frame % ECUH_LANE_SCAN) == 0u) {
        lane_exceedance_faults(w);
    }
    for (k = 0; k < ECUX_N; k++) {
        double over = v[k] - lim[k];
        g_exc_run[e][k] = (over > 0.0) ? (g_exc_run[e][k] + (double)ECU_DT) : 0.0;
        g_exc_alert[e][k] = (over > alert[k]) ? (g_exc_alert[e][k] + (double)ECU_DT) : 0.0;
        if (over > g_exceed.over[k]) g_exceed.over[k] = over;
        if (g_exc_run[e][k] > g_exceed.longest_s[k]) g_exceed.longest_s[k] = g_exc_run[e][k];
        if (g_exc_alert[e][k] > g_exceed.alert_s[k]) g_exceed.alert_s[k] = g_exc_alert[e][k];
    }
}

/** The partner channel's index. */
static uint8_t other(uint8_t c)
{
    return (uint8_t)(1u - c);
}

/** True while the channel's computer runs and its watchdog lets its outputs through. */
static bool alive(const ecu_chan_t *u)
{
    return u->powered && u->wdg_ok && (u->fault != (uint8_t)ECUF_HALT);
}

/** The channel's HEALTHY discrete as the selection hardware and its partner see it. */
static bool healthy_out(const ecu_chan_t *u)
{
    return alive(u) && ((u->io.dout & ECU_DOUT_HEALTHY) != 0u);
}

/** Current flows in the channel's coil of the torque motor. */
static bool drives(const ecu_chan_t *u)
{
    return alive(u) && ((u->io.dout & ECU_DOUT_DRIVE) != 0u) && (u->fault != (uint8_t)ECUF_COIL);
}

/** The channel's power: its aircraft bus (A: DC BUS 1, B: DC BUS 2) or the engine's alternator. */
static bool powered(const world_t *w, uint8_t e, uint8_t c)
{
    uint8_t consumer = (c == 0u) ? (uint8_t)EL_C_MAIN1 : (uint8_t)EL_C_MAIN2;
    return elec_powered(&w->elec, consumer) || (w->heli.eng[e].n1 >= ECUH_PMA_N1);
}

/** The channel's torquemeter reading: the torque through the lag of the torquemeter and its input
    filter, with the white noise and the resolution of the torquemeter channel of the sensor error
    models, at the noise level set in the simulator (off: the torque itself). Assumed
    (docs/design/assumed-data.md): no data of the unit's torquemeter exists. The other readings of
    the unit (N1, N2, TOT, lever) are still ideal. */
static float torquemeter(world_t *w, uint8_t e, uint8_t c)
{
    ecu_chan_t *u = &w->ecu.ch[e][c];
    double tq = w->heli.eng[e].torque;
    double gain = sensors_gain(w, NZ_ENG, NZC_RANDOM);
    double tau = (double)ECUH_TQ_TAU_MS / PHYS_MS_PER_S;
    if (gain <= 0.0) {
        u->tq_primed = false;
        return (float)tq;
    }
    if (!u->tq_primed) {
        u->tq_primed = true;
        u->tq_lag = tq;
        nz_seed(&u->tq_rng, nz_mix((uint64_t)w->sens.cfg.seed, (uint64_t)ECUH_TQ_STREAM + (uint64_t)(ECU_CHANNELS * e) + c));
    }
    u->tq_lag = nz_lag(u->tq_lag, tq, tau, (double)ECU_DT);
    return (float)nz_quant(u->tq_lag + gain * NZP_TQ_WHITE * nz_gauss(&u->tq_rng), NZP_TQ_LSB);
}

/** The channel's inputs: its engine's sensors, lever, switch, ground contact, selection, partner,
    pin programming, the metering valve and its coil current. */
static void inputs(world_t *w, uint8_t e, uint8_t c)
{
    ecu_chan_t *u = &w->ecu.ch[e][c];
    ecu_io_t *io = &u->io;
    const ecu_chan_t *p = &w->ecu.ch[e][other(c)];
    uint8_t sw = w->ck.eng_sw[e];
    uint32_t din = 0u;
    uint32_t wire = 0u;
    uint8_t s;
    io->sens[ECU_S_N1] = (float)w->heli.eng[e].n1;
    io->sens[ECU_S_N2] = (float)w->dt.n2[e];
    io->sens[ECU_S_TOT] = (float)w->heli.eng[e].tot;
    io->sens[ECU_S_TQ] = torquemeter(w, e, c);
    io->sens[ECU_S_LEVER] = (float)w->ck.coll;
    for (s = 0; s < (uint8_t)ECU_SENS; s++) {
        io->sens_rx[s]++;
    }
    wire |= (u->fault == (uint8_t)ECUF_N1) ? (1u << ECU_S_N1) : 0u;
    wire |= (u->fault == (uint8_t)ECUF_N2) ? (1u << ECU_S_N2) : 0u;
    wire |= (u->fault == (uint8_t)ECUF_LEVER) ? (1u << ECU_S_LEVER) : 0u;
    io->sens_wire = (uint8_t)wire;
    if (u->fault == (uint8_t)ECUF_SWITCH) {
        din |= ECU_DIN_SW_IDLE | ECU_DIN_SW_FLY;
    } else if (sw == (uint8_t)HAL_ENG_SW_FLY) {
        din |= ECU_DIN_SW_FLY;
    } else if (sw == (uint8_t)HAL_ENG_SW_IDLE) {
        din |= ECU_DIN_SW_IDLE;
    } else {
        /* OFF: neither contact */
    }
    din |= w->heli.wow ? ECU_DIN_WOW : 0u;
    din |= (w->ecu.sel[e] == c) ? ECU_DIN_SELECTED : 0u;
    din |= healthy_out(p) ? ECU_DIN_PARTNER_OK : 0u;
    din |= (e != 0u) ? ECU_DIN_ENG2 : 0u;
    din |= (c != 0u) ? ECU_DIN_CHB : 0u;
    din |= ecu_host_lamp_line(w, e) ? ECU_DIN_REV : 0u;
    io->din = (uint8_t)din;
    io->fmv = (float)w->ecu.fmv[e];
    io->coil_fb = drives(u) ? io->coil : 0.0f;
}

/** The software starts from nothing (power-up or its watchdog), with the inputs as they are. */
static void restart(world_t *w, uint8_t e, uint8_t c)
{
    ecu_chan_t *u = &w->ecu.ch[e][c];
    uint8_t m;
    inputs(w, e, c);
    ecu_init(&u->ecu, &u->io);
    u->ticks = 0u;
    u->log_seen = 0u;
    for (m = 0; m < (uint8_t)ECU_STS_MSGS; m++) {
        u->sts_seen[m] = u->io.sts_count[m];
    }
    u->xch_seen = u->io.xch_tx_count;
    u->xeng_seen = u->io.xeng_tx_count;
    u->wdg_ok = true;
    u->wdg_same = 0u;
    u->wdg_last = u->io.wdg;
    u->mode_seen = u->ecu.mode;
    if (w->ecu.tested[e] && !u->booted) {
        /* a simulator start with the engine running stands for a start done on the ground: the
           reversion test of that start has passed */
        u->ecu.rev.passed = true;
        u->ecu.rev.due = false;
    }
    u->booted = true;
}

void ecu_host_init(world_t *w)
{
    memset(&w->ecu, 0, sizeof(w->ecu));
    w->ecu.authority = true; /* the units drive the fuel metering units */
}

bool ecu_host_lamp_line(const world_t *w, uint8_t e)
{
    return e < HAL_ENGINES && w->ecu.rev[e] && w->ecu.fmu_fault[e] != (uint8_t)FMUF_LINE;
}

/** The engine annunciator: the FUEL REV lamp from the position switch, the ECU lamp from the
    caution discretes, and its input of MASTER CAUTION. While a channel of the unit holds its TEST
    discrete, on the ground, for at most ECUH_TEST_HOLD_MS, the FUEL REV lamp does not light
    MASTER CAUTION. */
static void annunciator(world_t *w)
{
    uint8_t e, c;
    bool mc = false;
    for (e = 0; e < HAL_ENGINES; e++) {
        ecu_lamps_t *l = &w->ecu.lamp[e];
        bool rev = ecu_host_lamp_line(w, e);
        bool ecu = false, test = false;
        for (c = 0; c < ECU_CHANNELS; c++) {
            const ecu_chan_t *u = &w->ecu.ch[e][c];
            ecu = ecu || (alive(u) && (u->io.dout & ECU_DOUT_CAUTION) != 0u);
            test = test || (alive(u) && (u->io.dout & ECU_DOUT_TEST) != 0u);
        }
        l->test_us = test ? (l->test_us + WORLD_STEP_US) : 0u;
        l->test = test;
        l->hold = test && w->heli.wow && l->test_us <= ECUH_TEST_HOLD_MS * PHYS_US_PER_MS;
        if (rev != l->fuel_rev) {
            world_event(w, rev && !l->hold ? "WARN" : "INFO", "ENG %u FUEL REV lamp %s%s", (unsigned)(e + 1u),
                        rev ? "on" : "off", rev && l->hold ? " (reversion test)" : "");
        }
        if (ecu != l->ecu) {
            world_event(w, ecu ? "WARN" : "INFO", "ENG %u ECU lamp %s", (unsigned)(e + 1u), ecu ? "on" : "off");
        }
        l->fuel_rev = rev;
        l->ecu = ecu;
        mc = mc || (rev && !l->hold) || ecu;
    }
    w->ecu.master_caution = mc;
}

void ecu_host_start(world_t *w)
{
    bool authority = w->ecu.authority;
    uint8_t e;
    ecu_host_init(w);
    w->ecu.authority = authority; /* a configuration of the simulator, kept across starts */
    for (e = 0; e < HAL_ENGINES; e++) {
        w->ecu.tested[e] = w->heli.eng[e].lit;
    }
}

/** New fault records and mode changes of a channel as events. */
static void events(world_t *w, uint8_t e, uint8_t c)
{
    ecu_chan_t *u = &w->ecu.ch[e][c];
    const ecu_t *x = &u->ecu;
    while (u->log_seen != x->log_count) {
        uint16_t back = (uint16_t)(x->log_count - u->log_seen);
        const ecu_fault_rec_t *r;
        if (back > (uint16_t)ECU_LOG_N) {
            u->log_seen = (uint16_t)(x->log_count - (uint16_t)ECU_LOG_N);
            back = (uint16_t)ECU_LOG_N;
        }
        r = &x->log[((uint32_t)x->log_head + ECU_LOG_N - back) % ECU_LOG_N];
        world_event(w, (r->severity <= (uint8_t)ECU_AZOS_SEV_FATAL) ? k_levels[r->severity] : "ALERT",
                    "ENG %u ECU %c: %s (detail %lu)",
                    (unsigned)(e + 1u), 'A' + c, ecu_fault_text(r->code), (unsigned long)r->detail);
        u->log_seen++;
    }
    if (x->mode != u->mode_seen) {
        u->mode_seen = x->mode;
        if (x->mode == (uint8_t)ECU_MODE_SUPERVISED && x->frame > ECU_LANES_BACK_FRAMES) {
            world_event(w, "INFO", "ENG %u ECU %c: lanes heard again, supervised", (unsigned)(e + 1u), 'A' + c);
        }
    }
}

/** Comparison of the channel in control with what is metered. */
static void measure(world_t *w, uint8_t e, uint8_t c)
{
    const ecu_chan_t *u = &w->ecu.ch[e][c];
    double d;
    if (!drives(u) || !ecu_delivering(u->ecu.e.state)) {
        return;
    }
    exceedances(w, e, &u->ecu);
    d = fabs((double)u->io.coil - w->ecu.fmv[e]);
    g_stats.frames++;
    g_stats.sum_dwf += d;
    if (d > g_stats.max_dwf) {
        g_stats.max_dwf = d;
    }
    if (d > ECUH_SHADOW_WF_TOL) {
        if (g_stats.over == 0u) {
            snprintf(g_stats.first, sizeof(g_stats.first), "ENG %u ECU %c wf %.3f metered %.3f t=%.2f",
                     (unsigned)(e + 1u), 'A' + c, (double)u->io.coil, w->ecu.fmv[e],
                     (double)(w->ms - w->epoch_ms) / PHYS_MS_PER_S);
        }
        g_stats.over++;
    }
    if (u->ecu.mode == (uint8_t)ECU_MODE_AUTONOMOUS) {
        g_stats.autonomous++;
    }
}

/** Status payloads written by the channel onto the three engine buses. */
static void status_out(world_t *w, uint8_t e, uint8_t c)
{
    ecu_chan_t *u = &w->ecu.ch[e][c];
    uint8_t m, l;
    for (m = 0; m < (uint8_t)ECU_STS_MSGS; m++) {
        if (u->io.sts_count[m] != u->sts_seen[m]) {
            u->sts_seen[m] = u->io.sts_count[m];
            for (l = 0; alive(u) && (u->fault != (uint8_t)ECUF_BUS) && l < HAL_LANES; l++) {
                dev_can_ecu_send(w, l, k_sts_def[m], (uint8_t)((e * ECU_CHANNELS) + c), u->io.sts[m][l]);
            }
        }
    }
}

/** One frame of a channel. */
static void frame(world_t *w, uint8_t e, uint8_t c)
{
    ecu_chan_t *u = &w->ecu.ch[e][c];
    inputs(w, e, c);
    if (u->fault != (uint8_t)ECUF_HALT) {
        ecu_step(&u->ecu);
        status_out(w, e, c);
        events(w, e, c);
        measure(w, e, c);
    }
    if (u->io.wdg != u->wdg_last) {
        u->wdg_last = u->io.wdg;
        u->wdg_same = 0u;
    } else if (++u->wdg_same >= ECUH_WDG_FRAMES && u->wdg_ok) {
        u->wdg_ok = false;
        world_event(w, "WARN", "ENG %u ECU %c: watchdog timeout, outputs off", (unsigned)(e + 1u), 'A' + c);
    }
}

/** The cross-channel links inside each unit and the cross-engine link between the units (from the
    channel the selection has in control). */
static void links(world_t *w)
{
    uint8_t e, c, k;
    for (e = 0; e < HAL_ENGINES; e++) {
        for (c = 0; c < ECU_CHANNELS; c++) {
            ecu_chan_t *u = &w->ecu.ch[e][c];
            ecu_chan_t *p = &w->ecu.ch[e][other(c)];
            if (u->io.xch_tx_count != u->xch_seen) {
                u->xch_seen = u->io.xch_tx_count;
                if (alive(u) && u->fault != (uint8_t)ECUF_XCH && p->fault != (uint8_t)ECUF_XCH) {
                    memcpy(p->io.xch, u->io.xch_tx, sizeof(p->io.xch));
                    p->io.xch_count++;
                }
            }
            if (u->io.xeng_tx_count != u->xeng_seen) {
                u->xeng_seen = u->io.xeng_tx_count;
                for (k = 0; w->ecu.sel[e] == c && alive(u) && u->fault != (uint8_t)ECUF_XENG && k < ECU_CHANNELS; k++) {
                    ecu_chan_t *o = &w->ecu.ch[other(e)][k];
                    if (o->fault != (uint8_t)ECUF_XENG) {
                        memcpy(o->io.xeng, u->io.xeng_tx, sizeof(o->io.xeng));
                        o->io.xeng_count++;
                    }
                }
            }
        }
    }
}

/** The selection hardware of each unit: control passes to the other channel when the one in
    control is not healthy and the other is; never back by itself. */
static void selection(world_t *w)
{
    uint8_t e;
    for (e = 0; e < HAL_ENGINES; e++) {
        uint8_t s = w->ecu.sel[e];
        if (!healthy_out(&w->ecu.ch[e][s]) && healthy_out(&w->ecu.ch[e][other(s)])) {
            w->ecu.sel[e] = other(s);
            g_stats.changeovers++;
            world_event(w, "WARN", "ENG %u ECU: channel %c in control", (unsigned)(e + 1u), 'A' + other(s));
        }
        if (w->ecu.authority && !drives(&w->ecu.ch[e][w->ecu.sel[e]]) && w->heli.eng[e].lit) {
            g_stats.reversion++;
        }
    }
}

void ecu_host_step(world_t *w)
{
    uint8_t e, c;
    bool any = false;
    for (e = 0; e < HAL_ENGINES; e++) {
        for (c = 0; c < ECU_CHANNELS; c++) {
            ecu_chan_t *u = &w->ecu.ch[e][c];
            bool on = powered(w, e, c);
            if (on && !u->powered) {
                u->powered = true;
                restart(w, e, c); /* power-up: the software starts from nothing */
            }
            u->powered = on;
            if (on) {
                u->ticks++;
                if (u->ticks >= ECUH_TICKS_PER_FRAME) {
                    u->ticks = 0u;
                    frame(w, e, c);
                    any = true;
                }
            }
        }
    }
    if (any) {
        links(w);
        selection(w);
    }
    annunciator(w);
}

void ecu_host_sup(world_t *w, uint8_t lane, uint8_t eng, uint32_t id, uint8_t dlc, const uint8_t *data)
{
    uint8_t c;
    if (lane >= HAL_LANES || eng >= HAL_ENGINES) {
        return;
    }
    for (c = 0; c < ECU_CHANNELS; c++) {
        ecu_chan_t *u = &w->ecu.ch[eng][c];
        if (alive(u) && u->fault != (uint8_t)ECUF_BUS && u->fault != (uint8_t)ECUF_RX) {
            u->io.sup_id[lane] = id;
            u->io.sup_dlc[lane] = dlc;
            memcpy(u->io.sup[lane], data, sizeof(u->io.sup[lane]));
            u->io.sup_count[lane]++;
        }
    }
}

bool ecu_host_engine(const world_t *w, uint8_t e, hal_engine_cmd_t *cmd)
{
    const ecu_chan_t *u;
    if (e >= HAL_ENGINES) {
        return false;
    }
    u = &w->ecu.ch[e][w->ecu.sel[e]];
    if (!drives(u)) {
        return false;
    }
    cmd->wf[e] = (u->io.coil < 0.0f) ? 0.0f : ((u->io.coil > 1.0f) ? 1.0f : u->io.coil);
    cmd->fuel_valve[e] = (u->io.dout & ECU_DOUT_VALVE) != 0u;
    cmd->ignition[e] = (u->io.dout & ECU_DOUT_IGN) != 0u;
    cmd->starter[e] = (u->io.dout & ECU_DOUT_STARTER) != 0u;
    return true;
}

const char *ecu_host_state(const world_t *w, uint8_t e)
{
    const ecu_chan_t *u;
    if (e >= HAL_ENGINES) return "OFF";
    u = &w->ecu.ch[e][w->ecu.sel[e]];
    if (!w->ecu.ch[e][0].powered && !w->ecu.ch[e][1].powered) return "OFF";
    if (alive(u) && u->ecu.state == (uint8_t)ECU_ST_PBIT) return "PBIT";
    if (!drives(u)) return "NONE";
    if (u->ecu.mode == (uint8_t)ECU_MODE_AUTONOMOUS) return (w->ecu.sel[e] == 0u) ? "A AUTO" : "B AUTO";
    return (w->ecu.sel[e] == 0u) ? "A" : "B";
}

const char *ecu_host_fault_text(const world_t *w, uint8_t e, uint8_t ch)
{
    if (e >= HAL_ENGINES || ch >= ECU_CHANNELS || w->ecu.ch[e][ch].fault == (uint8_t)ECUF_NONE) {
        return NULL;
    }
    return ecu_host_fault_names[w->ecu.ch[e][ch].fault];
}

void ecu_host_fault_clear(world_t *w)
{
    uint8_t e, c;
    for (e = 0; e < HAL_ENGINES; e++) {
        for (c = 0; c < ECU_CHANNELS; c++) {
            ecu_chan_t *u = &w->ecu.ch[e][c];
            if ((u->fault == (uint8_t)ECUF_HALT || !u->wdg_ok) && u->powered) {
                restart(w, e, c);
            }
            u->fault = (uint8_t)ECUF_NONE;
        }
        w->ecu.fmu_fault[e] = (uint8_t)FMUF_NONE;
    }
}

/** Range of a "1|2|all" or "A|B|both" argument; false when not understood. */
static bool range_of(const char *s, const char *one, const char *two, const char *all, int *lo, int *hi)
{
    if (strcmp(s, all) == 0) {
        *lo = 0;
        *hi = 1;
    } else if (strcmp(s, one) == 0) {
        *lo = *hi = 0;
    } else if (strcmp(s, two) == 0) {
        *lo = *hi = 1;
    } else {
        return false;
    }
    return true;
}

ecu_host_stats_t ecu_host_stats_take(void)
{
    ecu_host_stats_t s = g_stats;
    memset(&g_stats, 0, sizeof(g_stats));
    return s;
}

bool ecu_host_command(world_t *w, char **tok, int n, int first)
{
    int e0, e1, c0, c1, e, c, k;
    if (first != 0) {
        /* fault ecu <1|2|all> <A|B|both> <halt|n1|n2|lever|xch|xeng|bus|switch|coil|rx|revstuck|revheld|revline|none> */
        if (n != CMD_WORDS_3ARG) return false;
        if (!range_of(tok[CMD_ARG1], "1", "2", "all", &e0, &e1)) return false;
        if (!range_of(tok[CMD_ARG2], "A", "B", "both", &c0, &c1) &&
            !range_of(tok[CMD_ARG2], "a", "b", "both", &c0, &c1)) return false;
        for (k = 1; k < FMUF_COUNT; k++) {
            if (strcmp(tok[CMD_ARG3], ecu_host_fmu_fault_names[k]) == 0) {
                /* a failure of the engine's fuel metering unit: the channel argument is not used */
                for (e = e0; e <= e1; e++) {
                    w->ecu.fmu_fault[e] = (uint8_t)k;
                    world_event(w, "WARN", "Injected: ENG %d fuel metering unit %s", e + 1, tok[CMD_ARG3]);
                }
                return true;
            }
        }
        for (k = 0; k < ECUF_COUNT; k++) {
            if (strcmp(tok[CMD_ARG3], ecu_host_fault_names[k]) == 0) break;
        }
        if (k == ECUF_COUNT) return false;
        for (e = e0; k == ECUF_NONE && e <= e1; e++) {
            w->ecu.fmu_fault[e] = (uint8_t)FMUF_NONE;
        }
        for (e = e0; e <= e1; e++) {
            for (c = c0; c <= c1; c++) {
                ecu_chan_t *u = &w->ecu.ch[e][c];
                if ((u->fault == (uint8_t)ECUF_HALT || !u->wdg_ok) && k != ECUF_HALT && u->powered) {
                    restart(w, (uint8_t)e, (uint8_t)c); /* its watchdog restarts it */
                }
                u->fault = (uint8_t)k;
                world_event(w, k ? "WARN" : "INFO", "Injected: ENG %d ECU %c %s", e + 1, 'A' + c, tok[CMD_ARG3]);
            }
        }
        return true;
    }
    if (n == CMD_WORDS_1ARG && strcmp(tok[1], "authority") == 0) {
        if (strcmp(tok[CMD_ARG1], "on") == 0) {
            w->ecu.authority = true;
        } else if (strcmp(tok[CMD_ARG1], "off") == 0) {
            w->ecu.authority = false;
        } else {
            return false;
        }
        world_event(w, "INFO", "Engine control units %s", w->ecu.authority ? "drive the fuel metering units"
                                                                           : "in shadow: the lanes drive the fuel metering units");
        return true;
    }
    return false;
}
