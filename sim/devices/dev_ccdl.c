/**
 * @file dev_ccdl.c
 * @brief Cross-channel data link: each lane's RS-422 transmitter (10 Mbit/s, 8N1) is wired to a
 *        receiver in each of the other two lanes. Every tick the UART moves at most 625 bytes from
 *        the transmit FIFO onto the wire; injected faults corrupt, lose or add bytes; the bytes
 *        reach the partners' receive FIFOs for their next tick. A monitor deframer shows the
 *        frames on the wire. See buses.h.
 */
#include <string.h>

#include "buses.h"
#include "world.h"

/** True while a lane's UART is powered and out of reset. */
static bool uart_on(const world_t *w, uint8_t lane)
{
    const sim_lane_t *L = &w->lane[lane];
    return L->powered && (L->run == LP_RUNNING || L->run == LP_HALTED);
}

/** Put one byte on lane i's wire: monitor, then the partners' receivers. */
static void wire_byte(world_t *w, uint8_t i, uint8_t b, uint64_t t)
{
    dev_lane_t *d = &w->bus.lane[i];
    hdlc_event_t ev = hdlc_rx_byte(&d->ccdl_mon, b);
    uint8_t j;
    if (ev == HDLC_FRAME) {
        const hdlc_rx_t *m = &d->ccdl_mon;
        uint16_t n = (uint16_t)(m->len - BP_HDLC_HDR);
        uint32_t id = ((uint32_t)(m->buf[BP_HDLC_IDX_ADDR] & BP_NIBBLE_MASK) << BP_BITS_PER_BYTE) | m->buf[BP_HDLC_IDX_CH];
        busmon_add(&w->bus, t, i, BUS_CCDL, id, &m->buf[BP_HDLC_HDR], (uint8_t)((n > DP_LEN_MAX) ? DP_LEN_MAX : n), false);
        dev_stat(d, BUS_CCDL, 0u, false);
    } else if (ev != HDLC_NONE) {
        busmon_add(&w->bus, t, i, BUS_CCDL, (uint32_t)i << BP_BITS_PER_BYTE, d->ccdl_mon.buf, 0u, true);
        dev_stat(d, BUS_CCDL, 0u, true);
    } else {
        /* frame in progress */
    }
    d->st[BUS_CCDL].bits += DP_UART_BITS;
    for (j = 0; j < HAL_LANES; j++) {
        if (j != i && uart_on(w, j)) {
            (void)hal_sitl_fifo_push(&w->lane[j].io.hw.ccdl_rx[i], b);
        }
    }
}

void dev_ccdl_step(void *world)
{
    world_t *w = (world_t *)world;
    uint8_t i;
    for (i = 0; i < HAL_LANES; i++) {
        sim_lane_t *L = &w->lane[i];
        dev_lane_t *d = &w->bus.lane[i];
        const bus_fault_t *f = &d->f[BUS_CCDL];
        bool babble = (f->kind == BF_BABBLE) || (L->lane_fault == LF_BABBLE);
        uint32_t sent = 0u;
        uint8_t b = 0u;
        if (!uart_on(w, i)) {
            continue;
        }
        while (sent < DP_CCDL_BYTES_STEP && hal_sitl_fifo_pop(&L->io.hw.ccdl_tx, &b)) {
            uint64_t t = w->us + ((uint64_t)sent * DP_CCDL_BYTE_NS) / DP_NS_PER_US;
            sent++;
            if (f->kind == BF_OFF || (f->kind == BF_DROP && dev_hit(&w->bus, f->value))) {
                continue;
            }
            if (f->kind == BF_BER) {
                (void)dev_flip_bits(&w->bus, f->value, &b, DP_BYTE_BITS);
            }
            if (babble && dev_hit(&w->bus, DP_CCDL_BABBLE_P)) {
                b = (uint8_t)(dev_rand(&w->bus) * DP_BYTE_RANGE);
            }
            wire_byte(w, i, b, t);
        }
        while (babble && f->kind != BF_OFF && sent < DP_CCDL_BYTES_STEP) {
            uint64_t t = w->us + ((uint64_t)sent * DP_CCDL_BYTE_NS) / DP_NS_PER_US;
            sent++;
            wire_byte(w, i, (uint8_t)(dev_rand(&w->bus) * DP_BYTE_RANGE), t);
        }
    }
}
