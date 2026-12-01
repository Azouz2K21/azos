/**
 * @file dev_can.c
 * @brief CAN bus of a lane (1 Mbit/s, ARINC 825): bit-accurate frame times with stuff bits,
 *        identifier arbitration, bit errors detected by the receivers' stuff, form and CRC checks,
 *        error frames, transmit and receive error counters, bus-off, and the remote nodes: the
 *        lane's channel of each actuator MCE, the engine interface units, the drive-train
 *        monitoring unit and the fuel quantity unit. See buses.h.
 */
#include <math.h>
#include <string.h>

#include "buses.h"
#include "world.h"

static void node_message(world_t *w, uint8_t lane, uint8_t def, uint8_t inst, uint64_t ready, bool direct);

/** True while the lane's CAN controller is powered and out of reset. */
static bool fcc_on(const world_t *w, uint8_t lane)
{
    const sim_lane_t *L = &w->lane[lane];
    return L->powered && (L->run == LP_RUNNING || L->run == LP_HALTED);
}

/** First transmission time of a node message: the next whole period plus the instance phase. */
static uint64_t first_tx(uint64_t now, uint32_t period, uint8_t inst)
{
    return ((now / period) + 1u) * period + (uint64_t)inst * DP_NODE_PHASE_US;
}

void dev_can_boot(void *world, uint8_t lane)
{
    world_t *w = (world_t *)world;
    dev_can_t *c = &w->bus.lane[lane].can;
    uint8_t def, i;
    c->dlv_head = 0u;
    c->dlv_n = 0u;
    c->recover_us = 0u;
    if (!c->inited) {
        c->inited = true;
        c->bus_us = w->us;
        for (def = 0; def < (uint8_t)BC_N; def++) {
            const bus_can_def_t *d = &bus_can_defs[def];
            for (i = 0; d->rx != 0u && i < d->count; i++) {
                c->next_us[d->first + i] = first_tx(w->us, d->period_us, i);
            }
        }
        for (i = 0; i < HAL_ACTS; i++) {
            c->mce[i].state = BP_MCE_STANDBY;
        }
    }
    /* The controller was enabled by the boot ROM before the application started: it holds the
     * latest frame of every node message (the nodes transmit continuously). */
    if (w->bus.lane[lane].f[BUS_CAN].kind != BF_OFF && w->bus.lane[lane].f[BUS_CAN].kind != BF_BUSOFF) {
        for (def = 0; def < (uint8_t)BC_N; def++) {
            const bus_can_def_t *d = &bus_can_defs[def];
            for (i = 0; d->rx != 0u && i < d->count; i++) {
                node_message(w, lane, def, i, w->us, true);
            }
        }
    }
}

/** Queue a frame for the lane's controller (delivered at its next tick at or after t_end). */
static void to_fcc(dev_can_t *c, const can_frame_t *f, uint64_t t_end)
{
    if (c->dlv_n < DP_CAN_DELIVER) {
        uint8_t at = (uint8_t)((c->dlv_head + c->dlv_n) % DP_CAN_DELIVER);
        c->dlv[at].f = *f;
        c->dlv[at].t_end = t_end;
        c->dlv_n++;
    }
}

void dev_can_pre(void *world, uint8_t lane)
{
    world_t *w = (world_t *)world;
    dev_lane_t *d = &w->bus.lane[lane];
    dev_can_t *c = &d->can;
    hal_sitl_can_hw_t *hw = &w->lane[lane].io.hw.can;
    const bus_fault_t *f = &d->f[BUS_CAN];
    if (f->kind == BF_BUSOFF && !hw->bus_off) {
        hw->tec = BP_CAN_ERR_BUSOFF;
        hw->bus_off = true;
        hw->tx_n = 0u;
        c->recover_us = 0u;
    }
    if (hw->bus_off && f->kind != BF_BUSOFF) {
        if (c->recover_us == 0u) {
            c->recover_us = w->us + DP_CAN_RECOVER_US;
        } else if (w->us >= c->recover_us) {
            hw->bus_off = false;
            hw->tec = 0u;
            hw->rec = 0u;
            c->recover_us = 0u;
        }
    }
    while (c->dlv_n > 0u && c->dlv[c->dlv_head].t_end <= w->us) {
        const dev_can_dlv_t *q = &c->dlv[c->dlv_head];
        if (!hw->bus_off && f->kind != BF_OFF) {
            (void)hal_sitl_can_rx_push(&w->lane[lane].io.hw, &q->f, (uint32_t)q->t_end);
        }
        c->dlv_head = (uint8_t)((c->dlv_head + 1u) % DP_CAN_DELIVER);
        c->dlv_n--;
    }
}

/* ---- Remote nodes ----------------------------------------------------------------------------- */

/** Build, protect and queue one node message instance (direct: straight into the lane's receive FIFO). */
static void node_send(world_t *w, uint8_t lane, uint8_t def, uint8_t inst, const float *v, uint8_t flags,
                      uint64_t ready, bool direct)
{
    dev_lane_t *d = &w->bus.lane[lane];
    dev_can_t *c = &d->can;
    const bus_fault_t *f = &d->f[BUS_CAN];
    uint8_t idx = (uint8_t)(bus_can_defs[def].first + inst);
    uint8_t rci = lane;
    e2e_tx_t keep = c->tx[idx];
    can_frame_t fr;
    if (f->kind == BF_RCI) {
        rci = (uint8_t)((lane + 1u) % HAL_LANES);
    }
    fr.id = bus_can_id(def, inst, rci);
    fr.ext = 1u;
    fr.dlc = bus_can_defs[def].dlc;
    bus_can_pack(def, v, flags, fr.data);
    e2e_protect(&c->tx[idx], bus_can_data_id(def, inst, lane), fr.data, fr.dlc);
    if (f->kind == BF_STUCK) {
        c->tx[idx] = keep;
    } else if (f->kind == BF_CRC) {
        fr.data[BP_E2E_CRC_BYTE] ^= DP_FRAM_FLIP;
    } else if (f->kind == BF_DLC) {
        fr.dlc = (uint8_t)(fr.dlc - 1u);
    }
    if (f->kind == BF_DROP && dev_hit(&w->bus, f->value)) {
        return; /* lost: the counter still advanced */
    }
    if (direct) {
        (void)hal_sitl_can_rx_push(&w->lane[lane].io.hw, &fr, (uint32_t)ready);
    } else if (c->n_pend < DP_CAN_PENDING) {
        c->pend[c->n_pend].f = fr;
        c->pend[c->n_pend].ready_us = ready;
        c->pend[c->n_pend].fcc = false;
        c->n_pend++;
    }
}

/** Sample and queue a node message instance. */
static void node_message(world_t *w, uint8_t lane, uint8_t def, uint8_t inst, uint64_t ready, bool direct)
{
    const hal_sitl_io_t *io = &w->lane[lane].io;
    const dev_lane_t *d = &w->bus.lane[lane];
    const dev_raw_t *x = &d->raw;
    const dev_mce_t *m = &d->can.mce[inst % HAL_ACTS];
    float v[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
    uint8_t flags = 0u;
    uint8_t e = (uint8_t)(inst % HAL_ENGINES);
    switch (def) {
    case BC_ACT_STS1:
        v[0] = io->act_fb.pos[inst];
        v[1] = io->act_fb.wrap[inst];
        v[2] = (float)x->act_force[inst];
        flags = (uint8_t)((m->state == BP_MCE_ACTIVE) ? BP_F_ACT_ACTIVE : 0u);
        flags = (uint8_t)(flags | (io->act_fb_ok ? BP_F_ACT_LVDT_OK : 0u));
        flags = (uint8_t)(flags | ((m->bit != 0u) ? BP_F_ACT_FAULT : 0u));
        break;
    case BC_ACT_STS2:
        v[0] = (float)x->act_current[inst];
        v[1] = (float)x->act_temp[inst];
        v[2] = (float)m->bit;
        flags = (uint8_t)(m->state << BP_MCE_STATE_SHIFT);
        break;
    case BC_ENG_DAT1:
        v[0] = io->eng[e].n1;
        v[1] = io->eng[e].tot;
        v[2] = io->eng[e].torque;
        flags = io->eng_ok[e] ? BP_F_VALID : 0u;
        break;
    case BC_ENG_DAT2:
        v[0] = io->eng[e].oil_press;
        v[1] = (float)x->eng_oil_temp[e];
        v[2] = (float)x->eng_vib[e];
        flags = (uint8_t)((io->eng_ok[e] ? BP_F_VALID : 0u) | (x->eng_chip[e] ? BP_F_CHIP1 : 0u));
        break;
    case BC_ENG_DAT3:
        v[0] = (float)x->eng_n2[e];
        v[1] = (float)x->eng_ff[e];
        v[2] = (float)x->eng_fuel_p[e];
        flags = io->eng_ok[e] ? BP_F_VALID : 0u;
        break;
    case BC_DRV1:
        v[0] = (float)x->mgb_oil_p;
        v[1] = (float)x->mgb_oil_t;
        v[2] = (float)x->tgb_oil_t;
        flags = (uint8_t)(BP_F_VALID | x->chips);
        break;
    case BC_DRV2:
        v[0] = (float)x->mgb_vib;
        v[1] = (float)x->tgb_vib;
        v[2] = (float)x->tgb_oil_p;
        flags = BP_F_VALID;
        break;
    case BC_FUEL:
    default:
        v[0] = (float)w->bus.fuel_kg[0];
        v[1] = (float)w->bus.fuel_kg[1];
        v[2] = (float)x->fuel_temp;
        flags = BP_F_VALID;
        flags = (uint8_t)(flags | ((w->bus.fuel_kg[0] < DP_FUEL_LOW_KG) ? BP_F_CHIP1 : 0u));
        flags = (uint8_t)(flags | ((w->bus.fuel_kg[1] < DP_FUEL_LOW_KG) ? BP_F_CHIP2 : 0u));
        break;
    }
    node_send(w, lane, def, inst, v, flags, ready, direct);
}

/** Schedule the node messages due before the end of the window. */
static void node_schedule(world_t *w, uint8_t lane, uint64_t end)
{
    dev_can_t *c = &w->bus.lane[lane].can;
    uint8_t def, i;
    for (def = 0; def < (uint8_t)BC_N; def++) {
        const bus_can_def_t *d = &bus_can_defs[def];
        for (i = 0; d->rx != 0u && i < d->count; i++) {
            uint64_t *next = &c->next_us[d->first + i];
            while (*next < end) {
                node_message(w, lane, def, i, *next, false);
                *next += d->period_us;
            }
        }
    }
}

/** A command frame from the lane reaches its MCE or EIU. */
static void node_receive(world_t *w, uint8_t lane, const can_frame_t *f, uint64_t t_end)
{
    dev_can_t *c = &w->bus.lane[lane].can;
    uint8_t def = 0u, inst = 0u;
    float v[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
    bool ok;
    if (!bus_can_lookup(f->id, &def, &inst) || bus_can_defs[def].rx != 0u ||
        (uint8_t)(f->id & BP_A825_RCI_MASK) != lane || f->dlc != bus_can_defs[def].dlc) {
        return;
    }
    if (def == BC_ACT_CMD) {
        dev_mce_t *m = &c->mce[inst];
        ok = e2e_accept(e2e_check(&m->rx, bus_can_data_id(def, inst, lane), f->data, f->dlc, BP_E2E_MAX_DELTA));
        m->bit = (uint16_t)(ok ? (m->bit & (uint16_t)~BP_MCE_BIT_E2E) : (m->bit | BP_MCE_BIT_E2E));
        if (ok) {
            bus_can_unpack(def, f->data, v);
            m->pos = v[0];
            m->engage = (f->data[BP_E2E_CTR_BYTE] & BP_F_ACT_ENGAGE) != 0u;
            m->cmd_us = t_end;
            m->have = true;
        }
    } else if (def == BC_ENG_CMD) {
        dev_eiu_t *e = &c->eiu[inst];
        ok = e2e_accept(e2e_check(&e->rx, bus_can_data_id(def, inst, lane), f->data, f->dlc, BP_E2E_MAX_DELTA));
        if (ok) {
            bus_can_unpack(def, f->data, v);
            e->wf = v[0];
            e->flags = (uint8_t)(f->data[BP_E2E_CTR_BYTE] & BP_E2E_FLAGS_MASK);
            e->cmd_us = t_end;
            e->have = true;
        }
    }
}

/** MCE and EIU channel states, and the commands they apply into the lane's registers. */
static void node_outputs(world_t *w, uint8_t lane)
{
    hal_sitl_io_t *io = &w->lane[lane].io;
    dev_can_t *c = &w->bus.lane[lane].can;
    bool all = true;
    uint8_t a, e;
    for (a = 0; a < HAL_ACTS; a++) {
        dev_mce_t *m = &c->mce[a];
        bool fresh = m->have && (w->us - m->cmd_us) <= BP_CMD_TMO_US;
        m->bit = (uint16_t)(fresh ? (m->bit & (uint16_t)~BP_MCE_BIT_CMD_TMO) : (m->bit | BP_MCE_BIT_CMD_TMO));
        m->bit = (uint16_t)(io->act_fb_ok ? (m->bit & (uint16_t)~BP_MCE_BIT_LVDT) : (m->bit | BP_MCE_BIT_LVDT));
        if (!m->have) {
            m->bit = (uint16_t)(m->bit & (uint16_t)~BP_MCE_BIT_CMD_TMO);
        }
        m->state = (fresh && m->engage) ? BP_MCE_ACTIVE : BP_MCE_STANDBY;
        all = all && (m->state == BP_MCE_ACTIVE);
        io->act_cmd.pos[a] = m->pos;
    }
    io->act_cmd.engage = all && ((io->hw.dout & BP_DOUT_ENGAGE) != 0u);
    for (e = 0; e < HAL_ENGINES; e++) {
        const dev_eiu_t *u = &c->eiu[e];
        io->eng_cmd.wf[e] = u->wf;
        io->eng_cmd.starter[e] = (u->flags & BP_F_ENG_STARTER) != 0u;
        io->eng_cmd.ignition[e] = (u->flags & BP_F_ENG_IGN) != 0u;
        io->eng_cmd.fuel_valve[e] = (u->flags & BP_F_ENG_VALVE) != 0u;
    }
}

/* ---- Bus ------------------------------------------------------------------------------------ */

/** Babbling node: a highest-priority frame with an identifier outside the catalogue. */
static void babble_frame(world_t *w, uint8_t lane, can_frame_t *f)
{
    a825_id_t a;
    uint8_t k;
    a.lcc = BP_A825_LCC_EEC;
    a.fid = BP_FID_MCE;
    a.lcl = BP_CAN_LCL;
    a.pvt = 0u;
    a.doc = DP_CAN_BABBLE_DOC;
    a.rci = lane;
    f->id = a825_id(&a);
    f->ext = 1u;
    f->dlc = BP_CAN_DATA_MAX;
    for (k = 0; k < BP_CAN_DATA_MAX; k++) {
        f->data[k] = (uint8_t)(dev_rand(&w->bus) * DP_BYTE_RANGE);
    }
}

/**
 * Send the frame through the bit-error channel: returns the bit at which a receiver detected an
 * error (0: none). Undetected corruption is delivered as received.
 */
static uint16_t channel(world_t *w, double ber, can_frame_t *f)
{
    uint8_t bits[BP_CAN_BITS_MAX];
    uint16_t n = can_encode_bits(f, bits, (uint16_t)BP_CAN_BITS_MAX);
    uint16_t i, err = 0u;
    bool any = false;
    can_frame_t got;
    if (n == 0u || dev_rand(&w->bus) < pow(1.0 - ber, (double)n)) {
        return 0u;
    }
    for (i = 0; i < n; i++) {
        if (dev_rand(&w->bus) < ber) {
            bits[i] ^= 1u;
            any = true;
        }
    }
    if (!any) {
        bits[(uint16_t)(dev_rand(&w->bus) * (double)n) % n] ^= 1u;
    }
    if (can_decode_bits(bits, n, &got, &err) != CAN_RX_OK) {
        return (uint16_t)(err + 1u);
    }
    *f = got;
    return 0u;
}

/** Raise a CAN error counter, saturating. */
static void cnt_up(uint16_t *c, uint16_t by, uint16_t max)
{
    *c = (uint16_t)((*c + by > max) ? max : *c + by);
}

void dev_can_step(void *world, uint8_t lane)
{
    world_t *w = (world_t *)world;
    dev_lane_t *d = &w->bus.lane[lane];
    dev_can_t *c = &d->can;
    hal_sitl_can_hw_t *hw = &w->lane[lane].io.hw.can;
    const bus_fault_t *f = &d->f[BUS_CAN];
    uint64_t now = w->us;
    uint64_t end = now + WORLD_STEP_US;
    uint64_t t = (c->bus_us > now) ? c->bus_us : now;
    bool on = fcc_on(w, lane);
    bool attached = on && f->kind != BF_OFF;
    node_schedule(w, lane, end);
    if (!on) {
        hw->tx_n = 0u;
    }
    /* A controller cut off the bus gets no acknowledgement: error passive, frames kept. */
    if (on && f->kind == BF_OFF && hw->tx_n > 0u && !hw->bus_off && hw->tec < BP_CAN_ERR_PASSIVE) {
        uint32_t tries = WORLD_STEP_US / can_frame_bits(&hw->tx[0]);
        cnt_up(&hw->tec, (uint16_t)(tries * DP_CAN_TEC_ERR), BP_CAN_ERR_PASSIVE);
    }
    while (t < end) {
        int best = -1;
        bool from_fcc = false;
        bool babble = false;
        can_frame_t fr;
        uint16_t bits, eb;
        uint64_t soonest = UINT64_MAX;
        uint32_t best_id = UINT32_MAX;
        uint8_t k;
        if (f->kind == BF_BABBLE && dev_hit(&w->bus, f->value)) {
            babble = true;
        } else {
            for (k = 0; k < c->n_pend; k++) {
                if (c->pend[k].ready_us <= t) {
                    if (c->pend[k].f.id < best_id) {
                        best = k;
                        best_id = c->pend[k].f.id;
                    }
                } else if (c->pend[k].ready_us < soonest) {
                    soonest = c->pend[k].ready_us;
                }
            }
            if (attached && !hw->bus_off) {
                for (k = 0; k < hw->tx_n; k++) {
                    if (hw->tx[k].id < best_id) {
                        best = k;
                        best_id = hw->tx[k].id;
                        from_fcc = true;
                    }
                }
            }
        }
        if (!babble && best < 0) {
            if (soonest >= end) {
                break;
            }
            t = soonest;
            continue;
        }
        if (babble) {
            babble_frame(w, lane, &fr);
        } else {
            fr = from_fcc ? hw->tx[best] : c->pend[best].f;
        }
        bits = can_frame_bits(&fr);
        eb = (f->kind == BF_BER) ? channel(w, f->value, &fr) : 0u;
        if (eb != 0u) {
            /* Error frame: the frame stays queued and is sent again. */
            t += (uint64_t)eb + DP_CAN_ERRFRAME_BITS;
            if (from_fcc || attached) {
                hw->bus_errors++;
            }
            if (from_fcc) {
                cnt_up(&hw->tec, DP_CAN_TEC_ERR, BP_CAN_ERR_BUSOFF);
                if (hw->tec >= BP_CAN_ERR_BUSOFF) {
                    hw->bus_off = true;
                    hw->tx_n = 0u;
                }
            } else if (attached) {
                cnt_up(&hw->rec, DP_CAN_REC_ERR, DP_CAN_CNT_MAX);
            }
            dev_stat(d, BUS_CAN, eb + DP_CAN_ERRFRAME_BITS, true);
            busmon_add(&w->bus, t, lane, BUS_CAN, fr.id, fr.data, fr.dlc, true);
            continue;
        }
        t += bits;
        dev_stat(d, BUS_CAN, bits, false);
        busmon_add(&w->bus, t, lane, BUS_CAN, fr.id, fr.data, fr.dlc, false);
        if (from_fcc) {
            uint8_t k2;
            for (k2 = (uint8_t)best; k2 + 1u < hw->tx_n; k2++) {
                hw->tx[k2] = hw->tx[k2 + 1u];
            }
            hw->tx_n--;
            if (f->kind != BF_ECHO) {
                hw->echo = fr;
                hw->echo_count++;
            }
            hw->tx_bits += bits;
            hw->tec = (uint16_t)((hw->tec > 0u) ? hw->tec - 1u : 0u);
            node_receive(w, lane, &fr, t);
        } else {
            if (!babble) {
                c->pend[best] = c->pend[c->n_pend - 1u];
                c->n_pend--;
            }
            if (attached && !hw->bus_off) {
                to_fcc(c, &fr, t);
                hw->rec = (uint16_t)((hw->rec > 0u) ? hw->rec - 1u : 0u);
            }
        }
    }
    c->bus_us = (t > now) ? t : now;
    node_outputs(w, lane);
}
