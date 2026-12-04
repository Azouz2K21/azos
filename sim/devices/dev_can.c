/**
 * @file dev_can.c
 * @brief The two CAN buses of a lane (ARINC 825): bit-accurate frame times with stuff bits,
 *        identifier arbitration, bit errors detected by the receivers' stuff, form and CRC checks,
 *        error frames, transmit and receive error counters, bus-off, and the remote nodes.
 *        CAN-A (1 Mbit/s, actuator bus): the lane's channel of each actuator MCE, whose firmware
 *        (sim/mce.c) takes the servo command frames and sends its two status frames through the
 *        shared encoder hal/drivers/mce_icd.c. CAN-B (500 kbit/s, engine and airframe bus): the
 *        engine interface units, the drive-train monitoring unit, the fuel quantity unit and the
 *        mission data loader (route and obstacle list). Message catalogue: bus_icd.c; see buses.h.
 */
#include <math.h>
#include <string.h>

#include "buses.h"
#include "mce_icd.h"
#include "obst_icd.h"
#include "world.h"

/** Fields 0, 1, 2 of a CAN data message (docs/icd/avionics-buses.md, bytes 2-3, 4-5, 6-7). */
enum { CAN_F0 = 0, CAN_F1, CAN_F2 };

static void node_message(world_t *w, uint8_t lane, uint8_t def, uint8_t inst, uint64_t ready, bool direct);

/** Fault entry of a CAN bus (BUS_CAN: CAN-A, BUS_CANB: CAN-B, BUS_CANE: CAN-E). */
static uint8_t fault_bus(uint8_t bus)
{
    uint8_t fb = (uint8_t)BUS_CANB;
    if (bus == BP_CAN_A) {
        fb = (uint8_t)BUS_CAN;
    } else if (bus == BP_CAN_E) {
        fb = (uint8_t)BUS_CANE;
    }
    return fb;
}

/** The ECU status messages: sent by the engine control units when their frame writes them
 *  (ecu_host.c, dev_can_ecu_send), not on the node schedule. */
static bool ecu_def(uint8_t def)
{
    return def == (uint8_t)BC_ECU_STS1 || def == (uint8_t)BC_ECU_STS2;
}

/** Duration of n bit times on a CAN bus, us. */
static uint64_t bit_us(uint8_t bus, uint64_t n)
{
    return n * (uint64_t)DP_US_PER_S_U / (uint64_t)bus_can_bps(bus);
}

/** True while the lane's CAN controllers are powered and out of reset. */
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
    uint8_t def, i, b;
    for (b = 0; b < BP_CAN_BUSES; b++) {
        c->bus[b].dlv_head = 0u;
        c->bus[b].dlv_n = 0u;
        c->bus[b].recover_us = 0u;
    }
    if (!c->inited) {
        c->inited = true;
        for (b = 0; b < BP_CAN_BUSES; b++) {
            c->bus[b].bus_us = w->us;
        }
        for (def = 0; def < (uint8_t)BC_N; def++) {
            const bus_can_def_t *d = &bus_can_defs[def];
            for (i = 0; d->rx != 0u && i < d->count; i++) {
                c->next_us[d->first + i] = ecu_def(def) ? UINT64_MAX : first_tx(w->us, d->period_us, i);
            }
        }
    }
    /* The controllers were enabled by the boot ROM before the application started: each holds the
     * latest frame of every node message on its bus (the nodes transmit continuously). */
    for (def = 0; def < (uint8_t)BC_N; def++) {
        const bus_can_def_t *d = &bus_can_defs[def];
        uint8_t k = w->bus.lane[lane].f[fault_bus(d->bus)].kind;
        for (i = 0; d->rx != 0u && !ecu_def(def) && k != BF_OFF && k != BF_BUSOFF && i < d->count; i++) {
            node_message(w, lane, def, i, w->us, true);
        }
    }
}

/** Queue a frame for the lane's controller on a bus (delivered at its next tick at or after t_end). */
static void to_fcc(dev_can_bus_t *c, const can_frame_t *f, uint64_t t_end)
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
    uint8_t b;
    for (b = 0; b < BP_CAN_BUSES; b++) {
        dev_can_bus_t *c = &d->can.bus[b];
        hal_sitl_can_hw_t *hw = &w->lane[lane].io.hw.can[b];
        const bus_fault_t *f = &d->f[fault_bus(b)];
        if (f->kind == BF_BUSOFF && !hw->bus_off) {
            hw->tec = BP_CAN_ERR_BUSOFF;
            hw->bus_off = true;
            hw->tx_n = 0u;
            c->recover_us = 0u;
        }
        if (hw->bus_off && f->kind != BF_BUSOFF) {
            if (c->recover_us == 0u) {
                c->recover_us = w->us + bit_us(b, DP_CAN_RECOVER_BITS);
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
                (void)hal_sitl_can_rx_push(&w->lane[lane].io.hw, b, &q->f, (uint32_t)q->t_end);
            }
            c->dlv_head = (uint8_t)((c->dlv_head + 1u) % DP_CAN_DELIVER);
            c->dlv_n--;
        }
    }
}

/* ---- Remote nodes ----------------------------------------------------------------------------- */

/** Apply the bus's injected fault to a protected node frame and queue it (direct: straight into
 *  the lane's receive FIFO). */
static void node_send(world_t *w, uint8_t lane, uint8_t def, uint8_t inst, const uint8_t *data, uint64_t ready,
                      bool direct)
{
    dev_lane_t *d = &w->bus.lane[lane];
    dev_can_t *c = &d->can;
    uint8_t bus = bus_can_defs[def].bus;
    dev_can_bus_t *cb = &c->bus[bus];
    const bus_fault_t *f = &d->f[fault_bus(bus)];
    uint8_t idx = (uint8_t)(bus_can_defs[def].first + inst);
    uint8_t rci = lane;
    uint16_t did = bus_can_data_id(def, inst, lane);
    can_frame_t fr;
    if (f->kind == BF_RCI) {
        rci = (uint8_t)((lane + 1u) % HAL_LANES);
    }
    fr.id = bus_can_id(def, inst, rci);
    fr.ext = 1u;
    fr.dlc = bus_can_defs[def].dlc;
    memcpy(fr.data, data, BP_CAN_DATA_MAX);
    if (f->kind == BF_STUCK) {
        /* stuck sender: the alive counter no longer advances */
        fr.data[BP_E2E_CTR_BYTE] = (uint8_t)((fr.data[BP_E2E_CTR_BYTE] & (uint8_t)~BP_NIBBLE_MASK) | c->last_ctr[idx]);
        fr.data[BP_E2E_CRC_BYTE] = e2e_crc(did, fr.data, fr.dlc);
    } else {
        c->last_ctr[idx] = (uint8_t)(fr.data[BP_E2E_CTR_BYTE] & BP_NIBBLE_MASK);
    }
    if (f->kind == BF_CRC) {
        fr.data[BP_E2E_CRC_BYTE] ^= DP_FRAM_FLIP;
    } else if (f->kind == BF_DLC) {
        fr.dlc = (uint8_t)(fr.dlc - 1u);
    }
    if (f->kind == BF_DROP && dev_hit(&w->bus, f->value)) {
        return; /* lost: the counter still advanced */
    }
    if (direct) {
        (void)hal_sitl_can_rx_push(&w->lane[lane].io.hw, bus, &fr, (uint32_t)ready);
    } else if (cb->n_pend < DP_CAN_PENDING) {
        cb->pend[cb->n_pend].f = fr;
        cb->pend[cb->n_pend].ready_us = ready;
        cb->pend[cb->n_pend].fcc = false;
        cb->n_pend++;
    }
}

/** Little-endian bytes of a 32-bit value. */
static uint16_t put_u32le(uint8_t *b, uint16_t at, uint32_t v)
{
    uint8_t k;
    for (k = 0; k < BP_U32_BYTES; k++) {
        b[at + k] = (uint8_t)(v >> (DP_BYTE_BITS * k));
    }
    return (uint16_t)(at + BP_U32_BYTES);
}

/** Mission data loader: serialise a route in the order of docs/icd/avionics-buses.md (the order
 *  of the route CRC, then the CRC). Returns the length. */
static uint16_t route_serialise(const hal_route_t *r, uint8_t *b)
{
    uint8_t n = (r->n > HAL_ROUTE_MAX) ? (uint8_t)HAL_ROUTE_MAX : r->n;
    uint16_t at = 0u;
    uint8_t i;
    memset(b, 0, BP_ROUTE_BYTES_MAX);
    at = put_u32le(b, at, r->id);
    b[at++] = n;
    at = put_u32le(b, at, (uint32_t)r->ref.lat);
    at = put_u32le(b, at, (uint32_t)r->ref.lon);
    at = put_u32le(b, at, (uint32_t)r->ref_elev_cm);
    for (i = 0; i < n; i++) {
        at = put_u32le(b, at, (uint32_t)r->wpt[i].pos.lat);
        at = put_u32le(b, at, (uint32_t)r->wpt[i].pos.lon);
        at = put_u32le(b, at, (uint32_t)r->wpt[i].alt_cm);
        at = put_u32le(b, at, (uint32_t)r->wpt[i].msa_cm);
        b[at++] = (uint8_t)(r->wpt[i].spd_cms & BP_BYTE_MASK);
        b[at++] = (uint8_t)(r->wpt[i].spd_cms >> BP_BITS_PER_BYTE);
        b[at++] = r->wpt[i].type;
    }
    return put_u32le(b, at, r->crc);
}

/** Next route segment of the mission data loader: a new cycle takes the loader's present route;
 *  without one, segment 0 with the valid flag clear. */
static void route_message(world_t *w, uint8_t lane, uint8_t *data)
{
    const hal_sitl_io_t *io = &w->lane[lane].io;
    dev_can_t *c = &w->bus.lane[lane].can;
    uint16_t at;
    uint8_t k;
    if (c->route_seg == 0u) {
        c->route_valid = io->route_ok;
        c->route_len = c->route_valid ? route_serialise(&io->route, c->route_buf) : 0u;
        c->route_nseg = (uint8_t)((c->route_len + BP_ROUTE_SEG_LEN - 1u) / BP_ROUTE_SEG_LEN);
    }
    memset(data, 0, BP_CAN_DATA_MAX);
    data[BP_E2E_CTR_BYTE] = c->route_valid ? BP_F_VALID : 0u;
    data[BP_ROUTE_SEG_BYTE] = c->route_seg;
    at = (uint16_t)((uint16_t)c->route_seg * BP_ROUTE_SEG_LEN);
    for (k = 0; k < BP_ROUTE_SEG_LEN && (at + k) < c->route_len; k++) {
        data[BP_ROUTE_DATA_BYTE + k] = c->route_buf[at + k];
    }
    c->route_seg = (c->route_valid && (uint8_t)(c->route_seg + 1u) < c->route_nseg) ? (uint8_t)(c->route_seg + 1u) : 0u;
}

/** Next obstacle segment of the mission data loader: a new cycle takes the loader's present
 *  obstacle list (serialised by obst_icd_encode); without one, segment 0 with the valid flag clear. */
static void obst_message(world_t *w, uint8_t lane, uint8_t *data)
{
    const hal_sitl_io_t *io = &w->lane[lane].io;
    dev_can_t *c = &w->bus.lane[lane].can;
    uint16_t at;
    uint8_t k;
    if (c->obst_seg == 0u) {
        c->obst_valid = io->obst_ok;
        c->obst_len = c->obst_valid ? obst_icd_encode(&io->obst, c->obst_buf, (uint16_t)sizeof(c->obst_buf)) : 0u;
        c->obst_valid = c->obst_valid && (c->obst_len > 0u);
        c->obst_nseg = (uint8_t)((c->obst_len + BP_ROUTE_SEG_LEN - 1u) / BP_ROUTE_SEG_LEN);
    }
    memset(data, 0, BP_CAN_DATA_MAX);
    data[BP_E2E_CTR_BYTE] = c->obst_valid ? BP_F_VALID : 0u;
    data[BP_ROUTE_SEG_BYTE] = c->obst_seg;
    at = (uint16_t)((uint16_t)c->obst_seg * BP_ROUTE_SEG_LEN);
    for (k = 0; k < BP_ROUTE_SEG_LEN && (at + k) < c->obst_len; k++) {
        data[BP_ROUTE_DATA_BYTE + k] = c->obst_buf[at + k];
    }
    c->obst_seg = (c->obst_valid && (uint8_t)(c->obst_seg + 1u) < c->obst_nseg) ? (uint8_t)(c->obst_seg + 1u) : 0u;
}

/** Fuel switch word of the fuel quantity unit. */
static uint16_t fuel_switches(const hal_fuel_t *f)
{
    uint16_t sw = 0u;
    uint8_t e;
    for (e = 0; e < HAL_ENGINES; e++) {
        sw = (uint16_t)(sw | (f->low_level[e] ? (BP_FUEL_LOW_BIT << e) : 0u));
        sw = (uint16_t)(sw | (f->boost_press[e] ? (BP_FUEL_BOOST_BIT << e) : 0u));
        sw = (uint16_t)(sw | (f->xfer_press[e] ? (BP_FUEL_XFER_BIT << e) : 0u));
    }
    return sw;
}

/** Sample, build, protect and queue a node message instance. */
static void node_message(world_t *w, uint8_t lane, uint8_t def, uint8_t inst, uint64_t ready, bool direct)
{
    const hal_sitl_io_t *io = &w->lane[lane].io;
    dev_can_t *c = &w->bus.lane[lane].can;
    float v[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
    uint8_t data[BP_CAN_DATA_MAX];
    uint8_t flags = 0u;
    uint8_t e = (uint8_t)(inst % HAL_ENGINES);
    uint8_t idx = (uint8_t)(bus_can_defs[def].first + inst);
    switch (def) {
    case BC_ACT_STS1:
    case BC_ACT_STS2:
        /* the MCE firmware encodes and protects its own status */
        if (act_sys_bus_status(&w->acts, lane, inst, def, io->act_fb.pos[inst], io->act_fb_ok, data)) {
            node_send(w, lane, def, inst, data, ready, direct);
        }
        return;
    case BC_ENG_DAT1:
        v[CAN_F0] = io->eng[e].n1;
        v[CAN_F1] = io->eng[e].tot;
        v[CAN_F2] = io->eng[e].torque;
        flags = io->eng_ok[e] ? BP_F_VALID : 0u;
        break;
    case BC_ENG_DAT2:
        v[CAN_F0] = io->eng[e].oil_press;
        v[CAN_F1] = io->eng_mon[e].oil_temp;
        flags = (uint8_t)((io->eng_ok[e] ? BP_F_VALID : 0u) | (io->eng_mon_ok[e] ? BP_F_ENG_MON_VALID : 0u) |
                          (io->eng_mon[e].chip ? BP_F_ENG_CHIP : 0u) |
                          (io->eng_mon[e].filter_bypass ? BP_F_ENG_FILTER : 0u));
        break;
    case BC_ENG_DAT3:
        v[CAN_F0] = io->eng_mon[e].n2;
        v[CAN_F1] = io->eng_mon[e].fuel_flow;
        v[CAN_F2] = io->eng_mon[e].fuel_press;
        flags = (uint8_t)((io->eng_mon_ok[e] ? BP_F_VALID : 0u) | (io->eng_mon[e].fuel_rev ? BP_F_ENG_REV : 0u));
        break;
    case BC_DRV1:
        v[CAN_F0] = io->drivetrain.mgb_oil_press;
        v[CAN_F1] = io->drivetrain.mgb_oil_temp;
        v[CAN_F2] = io->drivetrain.tgb_oil_temp;
        flags = (uint8_t)((io->drivetrain_ok ? BP_F_VALID : 0u) | (io->drivetrain.mgb_chip ? BP_F_MGB_CHIP : 0u) |
                          (io->drivetrain.tgb_chip ? BP_F_TGB_CHIP : 0u));
        break;
    case BC_DRV2:
        v[CAN_F0] = io->drivetrain.vib_1r;
        v[CAN_F1] = io->drivetrain.vib_nr;
        v[CAN_F2] = io->drivetrain.vib_tr_shaft;
        flags = io->drivetrain_ok ? BP_F_VALID : 0u;
        break;
    case BC_DRV3:
        v[CAN_F0] = io->drivetrain.mgb_torque;
        v[CAN_F1] = io->drivetrain.tr_speed;
        flags = io->drivetrain_ok ? BP_F_VALID : 0u;
        break;
    case BC_FUEL1:
        v[CAN_F0] = io->fuel.qty[HAL_TANK_MAIN];
        v[CAN_F1] = io->fuel.qty[HAL_TANK_SUPPLY1];
        v[CAN_F2] = io->fuel.qty[HAL_TANK_SUPPLY2];
        flags = io->fuel_ok ? BP_F_VALID : 0u;
        break;
    case BC_FUEL2:
        v[CAN_F0] = (float)fuel_switches(&io->fuel);
        flags = io->fuel_ok ? BP_F_VALID : 0u;
        break;
    case BC_ELEC_V:
        v[CAN_F0] = (inst == BP_ELEC_V_BATT) ? io->elec.bat_volts : io->elec.bus_volts[inst];
        flags = io->elec_ok ? BP_F_VALID : 0u;
        break;
    case BC_ELEC_A:
        v[CAN_F0] = (inst == BP_ELEC_A_BAT) ? io->elec.bat_amps : io->elec.gen_amps[inst];
        flags = io->elec_ok ? BP_F_VALID : 0u;
        break;
    case BC_ELEC_SOC:
        v[CAN_F0] = io->elec.bat_soc;
        flags = io->elec_ok ? BP_F_VALID : 0u;
        break;
    case BC_ELEC_ST:
        v[CAN_F0] = (float)io->elec.status;
        flags = io->elec_ok ? BP_F_VALID : 0u;
        break;
    case BC_OBST:
        obst_message(w, lane, data);
        e2e_protect(&c->tx[idx], bus_can_data_id(def, inst, lane), data, bus_can_defs[def].dlc);
        node_send(w, lane, def, inst, data, ready, direct);
        return;
    case BC_ROUTE:
    default:
        route_message(w, lane, data);
        e2e_protect(&c->tx[idx], bus_can_data_id(def, inst, lane), data, bus_can_defs[def].dlc);
        node_send(w, lane, def, inst, data, ready, direct);
        return;
    }
    bus_can_pack(def, v, flags, data);
    e2e_protect(&c->tx[idx], bus_can_data_id(def, inst, lane), data, bus_can_defs[def].dlc);
    node_send(w, lane, def, inst, data, ready, direct);
}

/** Schedule the node messages of a bus due before the end of the window. */
static void node_schedule(world_t *w, uint8_t lane, uint8_t bus, uint64_t end)
{
    dev_can_t *c = &w->bus.lane[lane].can;
    uint8_t def, i;
    for (def = 0; def < (uint8_t)BC_N; def++) {
        const bus_can_def_t *d = &bus_can_defs[def];
        for (i = 0; d->rx != 0u && d->bus == bus && !ecu_def(def) && i < d->count; i++) {
            uint64_t *next = &c->next_us[d->first + i];
            while (*next < end) {
                node_message(w, lane, def, i, *next, false);
                *next += d->period_us;
            }
        }
    }
}

/** A servo command frame reaches the lane's channel of an actuator MCE. A lane with the
 *  "hardover" fault computes a wrong but well-formed command for the first actuator. The bus
 *  interface keeps the intact commands for the engage interlock; the frame goes to the MCE's
 *  controller, and a channel that takes it sends its status frames at fixed delays after it. */
static void mce_receive(world_t *w, uint8_t lane, uint8_t inst, const can_frame_t *f, uint64_t t_end)
{
    dev_can_t *c = &w->bus.lane[lane].can;
    dev_mce_if_t *m = &c->mce[inst];
    uint16_t did = bus_can_data_id((uint8_t)BC_ACT_CMD, inst, lane);
    uint8_t data[BP_CAN_DATA_MAX];
    hal_mce_cmd_t cmd;
    memcpy(data, f->data, BP_CAN_DATA_MAX);
    if (w->lane[lane].lane_fault == LF_HARDOVER && inst == 0u && e2e_crc(did, data, f->dlc) == data[BP_E2E_CRC_BYTE]) {
        uint8_t ctr = (uint8_t)(data[BP_E2E_CTR_BYTE] & BP_NIBBLE_MASK);
        (void)mce_icd_cmd_decode(data, &cmd);
        cmd.pos = 1.0f;
        mce_icd_cmd_encode(&cmd, data);
        data[BP_E2E_CTR_BYTE] = (uint8_t)(data[BP_E2E_CTR_BYTE] | ctr);
        data[BP_E2E_CRC_BYTE] = e2e_crc(did, data, f->dlc);
    }
    if ((w->common_fault == CF_FREEZE || w->common_fault == CF_RAMP) &&
        e2e_crc(did, data, f->dlc) == data[BP_E2E_CRC_BYTE] && mce_icd_cmd_decode(data, &cmd)) {
        /* a common software error: every lane sends the same wrong command, well formed, and its
           own wrap-around check passes (the echo is what the lane meant to send) */
        uint8_t ctr = (uint8_t)(data[BP_E2E_CTR_BYTE] & BP_NIBBLE_MASK);
        act_sys_echo(&w->acts, lane, inst, true, (double)cmd.pos);
        cmd.pos = (float)world_common_cmd(w, inst);
        mce_icd_cmd_encode(&cmd, data);
        data[BP_E2E_CTR_BYTE] = (uint8_t)(data[BP_E2E_CTR_BYTE] | ctr);
        data[BP_E2E_CRC_BYTE] = e2e_crc(did, data, f->dlc);
    } else {
        act_sys_echo(&w->acts, lane, inst, false, 0.0);
    }
    if (e2e_accept(e2e_check(&m->rx, did, data, f->dlc, BP_E2E_MAX_DELTA)) && mce_icd_cmd_decode(data, &cmd)) {
        m->pos = cmd.pos;
        m->engage = cmd.engage != 0u;
        m->cmd_us = t_end;
        m->have = true;
    }
    if (act_sys_bus_cmd(&w->acts, lane, inst, data, f->dlc)) {
        c->next_us[BR_ACT_STS1 + inst] = t_end + BP_ACT_STS1_DELAY_US;
        c->next_us[BR_ACT_STS2 + inst] = t_end + BP_ACT_STS2_DELAY_US;
    }
}

/** A command frame from the lane reaches its MCE or EIU. */
static void node_receive(world_t *w, uint8_t lane, const can_frame_t *f, uint64_t t_end)
{
    dev_can_t *c = &w->bus.lane[lane].can;
    uint8_t def = 0u, inst = 0u;
    float v[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
    if (!bus_can_lookup(f->id, &def, &inst) || bus_can_defs[def].rx != 0u ||
        (uint8_t)(f->id & BP_A825_RCI_MASK) != lane || f->dlc != bus_can_defs[def].dlc) {
        return;
    }
    if (def == BC_ACT_CMD) {
        mce_receive(w, lane, inst, f, t_end);
    } else if (def == BC_ECU_SUP) {
        ecu_host_sup(w, lane, inst, f->id, f->dlc, f->data);
    } else if (def == BC_ENG_CMD) {
        dev_eiu_t *e = &c->eiu[inst];
        if (e2e_accept(e2e_check(&e->rx, bus_can_data_id(def, inst, lane), f->data, f->dlc, BP_E2E_MAX_DELTA))) {
            bus_can_unpack(def, f->data, v);
            e->wf = v[CAN_F0];
            e->flags = (uint8_t)(f->data[BP_E2E_CTR_BYTE] & BP_E2E_FLAGS_MASK);
            e->cmd_us = t_end;
            e->have = true;
        }
    }
}

/** Engage interlock of the MCE bus interfaces and the EIU commands, into the lane's registers.
 *  The lane's ENGAGE output reaches its relay only while every one of its four MCE bus
 *  interfaces receives fresh servo commands (a lane that loses CAN-A drops its own drive); a
 *  channel the lane commands to standby (the per-channel engage flag) does not open the loop. */
static void node_outputs(world_t *w, uint8_t lane)
{
    hal_sitl_io_t *io = &w->lane[lane].io;
    dev_can_t *c = &w->bus.lane[lane].can;
    bool all = true;
    uint8_t a, e;
    for (a = 0; a < HAL_ACTS; a++) {
        const dev_mce_if_t *m = &c->mce[a];
        all = all && m->have && dev_cmd_fresh(w->us, m->cmd_us);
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
static void babble_frame(world_t *w, uint8_t lane, uint8_t bus, can_frame_t *f)
{
    a825_id_t a;
    uint8_t k;
    a.lcc = BP_A825_LCC_EEC;
    a.fid = (bus == BP_CAN_A) ? BP_FID_MCE : ((bus == BP_CAN_E) ? BP_FID_ECU : BP_FID_EIU);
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

/** One world step of one CAN bus of a lane. */
static void bus_step(world_t *w, uint8_t lane, uint8_t b)
{
    dev_lane_t *d = &w->bus.lane[lane];
    dev_can_bus_t *c = &d->can.bus[b];
    hal_sitl_can_hw_t *hw = &w->lane[lane].io.hw.can[b];
    uint8_t fb = fault_bus(b);
    const bus_fault_t *f = &d->f[fb];
    uint64_t now = w->us;
    uint64_t end = now + WORLD_STEP_US;
    uint64_t t = (c->bus_us > now) ? c->bus_us : now;
    bool on = fcc_on(w, lane);
    bool attached = on && f->kind != BF_OFF;
    node_schedule(w, lane, b, end);
    if (!on) {
        hw->tx_n = 0u;
    }
    /* A controller cut off the bus gets no acknowledgement: error passive, frames kept. */
    if (on && f->kind == BF_OFF && hw->tx_n > 0u && !hw->bus_off && hw->tec < BP_CAN_ERR_PASSIVE) {
        uint32_t tries = (uint32_t)(WORLD_STEP_US / bit_us(b, can_frame_bits(&hw->tx[0])));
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
            babble_frame(w, lane, b, &fr);
        } else {
            fr = from_fcc ? hw->tx[best] : c->pend[best].f;
        }
        bits = can_frame_bits(&fr);
        eb = (f->kind == BF_BER) ? channel(w, f->value, &fr) : 0u;
        if (eb != 0u) {
            /* Error frame: the frame stays queued and is sent again. */
            t += bit_us(b, (uint64_t)eb + DP_CAN_ERRFRAME_BITS);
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
            dev_stat(d, fb, eb + DP_CAN_ERRFRAME_BITS, true);
            busmon_add(&w->bus, t, lane, fb, fr.id, fr.data, fr.dlc, true);
            continue;
        }
        t += bit_us(b, bits);
        dev_stat(d, fb, bits, false);
        busmon_add(&w->bus, t, lane, fb, fr.id, fr.data, fr.dlc, false);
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
}

void dev_can_ecu_send(void *world, uint8_t lane, uint8_t def, uint8_t inst, const uint8_t *data)
{
    world_t *w = (world_t *)world;
    const bus_can_def_t *d = &bus_can_defs[def];
    if (ecu_def(def) && inst < d->count && fcc_on(w, lane)) {
        node_send(w, lane, def, inst, data, w->us, false);
    }
}

void dev_can_step(void *world, uint8_t lane)
{
    world_t *w = (world_t *)world;
    uint8_t b;
    for (b = 0; b < BP_CAN_BUSES; b++) {
        bus_step(w, lane, b);
    }
    node_outputs(w, lane);
}
