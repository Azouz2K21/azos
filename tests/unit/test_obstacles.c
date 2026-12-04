/**
 * @file test_obstacles.c
 * @brief Unit tests of the obstacle list interface: the serialisation, CRC-32 and checks of
 *        hal/drivers/obst_icd.c, and the SITL HAL assembling the list from its CAN-B segments
 *        (hal_sitl_bus.c obst_segment, hal_sitl_obstacles_read) and refusing bad lists.
 *
 * The reference bytes and CRC-32 below were computed by an independent Python implementation
 * written from the ICD (docs/icd/avionics-buses.md section 3, obstacle segments: struct.pack
 * '<I', '<7f' and zlib.crc32), not from this code.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "bus_icd.h"
#include "can.h"
#include "e2e.h"
#include "hal_sitl.h"
#include "obst_icd.h"
#include "ut.h"

/** The two-obstacle list of the reference: a box (a wall at 45 deg) and a raised cylinder. */
static void ref_list(hal_obstacles_t *o)
{
    memset(o, 0, sizeof(*o));
    o->id = 7u;
    o->n = 2u;
    o->obst[0].kind = (uint8_t)HAL_OBST_BOX;
    o->obst[0].group = 3u;
    o->obst[0].n = 100.0f;
    o->obst[0].e = -50.0f;
    o->obst[0].half_len = 20.0f;
    o->obst[0].half_wid = 2.5f;
    o->obst[0].hdg_deg = 45.0f;
    o->obst[0].bottom = 0.0f;
    o->obst[0].top = 60.0f;
    o->obst[1].kind = (uint8_t)HAL_OBST_CYLINDER;
    o->obst[1].n = -300.5f;
    o->obst[1].e = 400.25f;
    o->obst[1].half_len = 15.0f;
    o->obst[1].half_wid = 15.0f;
    o->obst[1].hdg_deg = 0.0f;
    o->obst[1].bottom = 10.0f;
    o->obst[1].top = 120.0f;
    o->crc = obst_icd_crc(o);
}

/** Serialised reference list (69 bytes), from the independent implementation. */
static const uint8_t k_ref[] = {
    0x07, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0xc8, 0x42, 0x00, 0x00, 0x48, 0xc2, 0x00, 0x00,
    0xa0, 0x41, 0x00, 0x00, 0x20, 0x40, 0x00, 0x00, 0x34, 0x42, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x70, 0x42, 0x03, 0x01, 0x00, 0x40, 0x96, 0xc3, 0x00, 0x20, 0xc8, 0x43, 0x00, 0x00, 0x70, 0x41,
    0x00, 0x00, 0x70, 0x41, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x41, 0x00, 0x00, 0xf0, 0x42,
    0x00, 0x6d, 0xbe, 0xed, 0x3f,
};

/**
 * Serialisation, CRC-32 and decoding of a list against the independent reference, the empty list
 * and the longest list; the encoder refuses a NULL list, a short buffer and too many obstacles.
 * @verifies HLR-HAL-069 LLR-HAL-OBST-001 LLR-HAL-OBST-002 LLR-HAL-OBST-003 LLR-HAL-OBST-004
 *           LLR-HAL-OBST-005 LLR-HAL-OBST-006 LLR-HAL-OBST-007 LLR-HAL-OBST-009 LLR-HAL-OBST-010
 *           LLR-HAL-OBST-011 LLR-HAL-OBST-013
 */
static void t_obst_round_trip(void)
{
    static hal_obstacles_t o;
    static hal_obstacles_t back;
    static uint8_t buf[BP_OBST_BYTES_MAX];
    uint8_t bad = 0xFFu;
    uint16_t len;
    uint8_t i;
    UT_EQ(sizeof(hal_obst_t), 32u);
    UT_EQ(obst_icd_len(0u), 9u);
    UT_EQ(obst_icd_len(2u), 69u);
    UT_EQ(obst_icd_len((uint8_t)HAL_OBST_MAX), BP_OBST_BYTES_MAX);
    UT_EQ((BP_OBST_BYTES_MAX + BP_ROUTE_SEG_LEN - 1u) / BP_ROUTE_SEG_LEN, BP_OBST_SEGS_MAX);
    ref_list(&o);
    UT_EQ(o.crc, 0x3fedbe6dUL);
    len = obst_icd_encode(&o, buf, sizeof(buf));
    UT_EQ(len, sizeof(k_ref));
    UT_ASSERT(memcmp(buf, k_ref, sizeof(k_ref)) == 0);
    UT_EQ(obst_icd_decode(k_ref, (uint16_t)sizeof(k_ref), &back, &bad), OBST_ICD_OK);
    UT_EQ(bad, 0u);
    UT_ASSERT(memcmp(&back, &o, sizeof(o)) == 0);
    /* the pad bytes and unused entries do not count */
    o.obst[0].pad[1] = 0x55u;
    o.obst[5].top = 99.0f;
    UT_EQ(obst_icd_crc(&o), 0x3fedbe6dUL);
    /* the empty list: header and CRC only (CRC-32 of 01 00 00 00 00) */
    memset(&o, 0, sizeof(o));
    o.id = 1u;
    o.crc = obst_icd_crc(&o);
    UT_EQ(o.crc, 0xfb42deadUL);
    UT_EQ(obst_icd_encode(&o, buf, sizeof(buf)), 9u);
    UT_EQ(obst_icd_decode(buf, 9u, &back, NULL), OBST_ICD_OK);
    UT_EQ(back.id, 1u);
    UT_EQ(back.n, 0u);
    /* the longest list */
    o.n = (uint8_t)HAL_OBST_MAX;
    for (i = 0u; i < o.n; i++) {
        o.obst[i].kind = (uint8_t)(i % HAL_OBST_KIND_COUNT);
        o.obst[i].group = i;
        o.obst[i].n = (float)i * 100.0f;
        o.obst[i].e = -(float)i * 50.0f;
        o.obst[i].half_len = 5.0f + (float)i;
        o.obst[i].half_wid = 5.0f + (float)i;
        o.obst[i].hdg_deg = (float)i * 10.0f;
        o.obst[i].bottom = (float)i;
        o.obst[i].top = 50.0f + (float)i;
    }
    o.crc = obst_icd_crc(&o);
    UT_EQ(obst_icd_encode(&o, buf, sizeof(buf)), BP_OBST_BYTES_MAX);
    UT_EQ(obst_icd_decode(buf, BP_OBST_BYTES_MAX, &back, NULL), OBST_ICD_OK);
    UT_ASSERT(memcmp(&back, &o, sizeof(o)) == 0);
    /* nothing written: NULL, short buffer, too many obstacles */
    UT_EQ(obst_icd_encode(NULL, buf, sizeof(buf)), 0u);
    UT_EQ(obst_icd_encode(&o, NULL, sizeof(buf)), 0u);
    UT_EQ(obst_icd_encode(&o, buf, (uint16_t)(BP_OBST_BYTES_MAX - 1u)), 0u);
    o.n = (uint8_t)(HAL_OBST_MAX + 1u);
    UT_EQ(obst_icd_encode(&o, buf, sizeof(buf)), 0u);
    UT_EQ(obst_icd_crc(NULL), 0u);
}

/** Decode a copy of the reference list with one obstacle field changed (CRC recomputed). */
static obst_icd_result_t check_changed(uint8_t which, float *field_of(hal_obst_t *), float v, uint8_t *bad)
{
    static hal_obstacles_t o;
    static hal_obstacles_t back;
    static uint8_t buf[BP_OBST_BYTES_MAX];
    uint16_t len;
    ref_list(&o);
    *field_of(&o.obst[which]) = v;
    o.crc = obst_icd_crc(&o);
    len = obst_icd_encode(&o, buf, sizeof(buf));
    return obst_icd_decode(buf, len, &back, bad);
}

static float *f_n(hal_obst_t *p) { return &p->n; }
static float *f_e(hal_obst_t *p) { return &p->e; }
static float *f_len(hal_obst_t *p) { return &p->half_len; }
static float *f_wid(hal_obst_t *p) { return &p->half_wid; }
static float *f_hdg(hal_obst_t *p) { return &p->hdg_deg; }
static float *f_bot(hal_obst_t *p) { return &p->bottom; }
static float *f_top(hal_obst_t *p) { return &p->top; }

/**
 * Each check refuses its own fault with the index of the obstacle: count, CRC, kind, position,
 * size, heading and heights, NaN and infinity included, and a list shorter than its count.
 * @verifies HLR-HAL-069 LLR-HAL-OBST-008 LLR-HAL-OBST-012 LLR-HAL-OBST-013
 */
static void t_obst_checks(void)
{
    static const struct {
        float *(*field)(hal_obst_t *);
        float v;
        obst_icd_result_t r;
    } k_cases[] = {
        { f_n, 4000000.0f, OBST_ICD_OK },      { f_n, 4000001.0f, OBST_ICD_E_POS },
        { f_e, -4000001.0f, OBST_ICD_E_POS },  { f_e, NAN, OBST_ICD_E_POS },
        { f_n, INFINITY, OBST_ICD_E_POS },     { f_len, 0.0f, OBST_ICD_E_SIZE },
        { f_len, 5000.0f, OBST_ICD_OK },       { f_len, 5001.0f, OBST_ICD_E_SIZE },
        { f_wid, -1.0f, OBST_ICD_E_SIZE },     { f_wid, NAN, OBST_ICD_E_SIZE },
        { f_hdg, 359.9f, OBST_ICD_OK },        { f_hdg, 360.0f, OBST_ICD_E_HDG },
        { f_hdg, -0.5f, OBST_ICD_E_HDG },      { f_hdg, NAN, OBST_ICD_E_HDG },
        { f_bot, -1000.0f, OBST_ICD_OK },      { f_bot, -1001.0f, OBST_ICD_E_HEIGHT },
        { f_top, 10000.0f, OBST_ICD_OK },      { f_top, 10001.0f, OBST_ICD_E_HEIGHT },
        { f_top, 10.0f, OBST_ICD_E_HEIGHT },   { f_bot, NAN, OBST_ICD_E_HEIGHT },
        { f_top, INFINITY, OBST_ICD_E_HEIGHT },
    };
    static hal_obstacles_t o;
    static hal_obstacles_t back;
    static uint8_t buf[BP_OBST_BYTES_MAX];
    uint8_t bad = 0u;
    uint16_t len;
    unsigned i;
    for (i = 0u; i < UT_COUNT(k_cases); i++) {
        bad = 0xFFu;
        UT_EQ(check_changed(1u, k_cases[i].field, k_cases[i].v, &bad), k_cases[i].r);
        UT_EQ(bad, (k_cases[i].r == OBST_ICD_OK) ? 0u : 1u);
    }
    /* the first obstacle failing is the one reported */
    UT_EQ(check_changed(0u, f_top, -5.0f, &bad), OBST_ICD_E_HEIGHT);
    UT_EQ(bad, 0u);
    /* kind */
    ref_list(&o);
    o.obst[1].kind = (uint8_t)HAL_OBST_KIND_COUNT;
    UT_EQ(obst_icd_check(&o, &bad), OBST_ICD_E_KIND);
    UT_EQ(bad, 1u);
    o.crc = obst_icd_crc(&o);
    len = obst_icd_encode(&o, buf, sizeof(buf));
    UT_EQ(obst_icd_decode(buf, len, &back, &bad), OBST_ICD_E_KIND);
    /* CRC: one bit of a field or of the CRC itself */
    ref_list(&o);
    len = obst_icd_encode(&o, buf, sizeof(buf));
    buf[10] ^= 0x01u;
    UT_EQ(obst_icd_decode(buf, len, &back, &bad), OBST_ICD_E_CRC);
    buf[10] ^= 0x01u;
    buf[len - 1u] ^= 0x80u;
    UT_EQ(obst_icd_decode(buf, len, &back, &bad), OBST_ICD_E_CRC);
    buf[len - 1u] ^= 0x80u;
    /* count above the maximum, and fewer bytes than announced */
    UT_EQ(obst_icd_decode(buf, (uint16_t)(len - 1u), &back, &bad), OBST_ICD_E_LENGTH);
    UT_EQ(obst_icd_decode(buf, 4u, &back, &bad), OBST_ICD_E_LENGTH);
    UT_EQ(obst_icd_decode(NULL, len, &back, &bad), OBST_ICD_E_LENGTH);
    UT_EQ(obst_icd_decode(buf, len, NULL, &bad), OBST_ICD_E_LENGTH);
    buf[BP_OBST_N_BYTE] = (uint8_t)(HAL_OBST_MAX + 1u);
    UT_EQ(obst_icd_decode(buf, sizeof(buf), &back, &bad), OBST_ICD_E_COUNT);
    UT_EQ(bad, HAL_OBST_MAX + 1u);
    UT_EQ(back.n, 0u);
    o.n = (uint8_t)(HAL_OBST_MAX + 1u);
    UT_EQ(obst_icd_check(&o, &bad), OBST_ICD_E_COUNT);
    UT_EQ(obst_icd_check(NULL, NULL), OBST_ICD_E_COUNT);
}

/* ---- the SITL HAL fed with CAN-B frames ---------------------------------------------------- */

static hal_sitl_io_t g_io;
static hal_t g_hal;
static e2e_tx_t g_tx;

/** Advance the lane's clock by one obstacle period and run its bus service. */
static void tick(void)
{
    g_io.hw.time_us += BP_OBST_PERIOD_US;
    hal_sitl_bus_service(&g_io);
}

/** Send obstacle segments first..last of a serialised list (valid flag as given), one per tick. */
static void send_segs(const uint8_t *buf, uint16_t len, uint8_t first, uint8_t last, bool valid)
{
    uint8_t seg;
    for (seg = first; seg <= last; seg++) {
        can_frame_t f;
        uint16_t at = (uint16_t)(seg * BP_ROUTE_SEG_LEN);
        uint8_t k;
        memset(&f, 0, sizeof(f));
        f.id = bus_can_id(BC_OBST, 0u, g_io.lane_id);
        f.ext = 1u;
        f.dlc = (uint8_t)BP_DLC_FULL;
        f.data[BP_E2E_CTR_BYTE] = valid ? (uint8_t)BP_F_VALID : 0u;
        f.data[BP_ROUTE_SEG_BYTE] = seg;
        for (k = 0u; k < BP_ROUTE_SEG_LEN && (at + k) < len; k++) {
            f.data[BP_ROUTE_DATA_BYTE + k] = buf[at + k];
        }
        e2e_protect(&g_tx, bus_can_data_id(BC_OBST, 0u, g_io.lane_id), f.data, f.dlc);
        UT_ASSERT(hal_sitl_can_rx_push(&g_io.hw, BP_CAN_B, &f, g_io.hw.time_us));
        tick();
    }
}

/** Send a whole serialised list. */
static void send_list(const uint8_t *buf, uint16_t len)
{
    send_segs(buf, len, 0u, (uint8_t)((len + BP_ROUTE_SEG_LEN - 1u) / BP_ROUTE_SEG_LEN - 1u), true);
}

/** Detail of the latest fault record of a code (0xFFFFFFFF: none in the ring). */
static uint32_t detail_of(uint16_t code)
{
    uint32_t detail = 0xFFFFFFFFu;
    unsigned k;
    for (k = 1u; k <= BP_FLT_LOG; k++) {
        const hal_sitl_fault_t *f = &g_io.drv.log[(g_io.drv.log_head + BP_FLT_LOG - k) % BP_FLT_LOG];
        if (f->code == code) {
            detail = f->detail;
            break;
        }
    }
    return detail;
}

/**
 * The HAL assembles the list from its CAN-B segments and gives it while fresh; a segment out of
 * turn restarts the assembly (the last list kept); a list with too many obstacles, a wrong CRC or
 * a bad value is refused with its own fault and the read returns HAL_E_INVALID until a good list
 * arrives; the valid flag clear forgets the list; the empty list is a valid upload; a NULL output
 * is a fault.
 * @verifies HLR-HAL-068 HLR-HAL-002 LLR-HAL-BUS-185 LLR-HAL-BUS-186 LLR-HAL-BUS-187
 */
static void t_obst_hal_segments(void)
{
    static hal_obstacles_t o;
    static hal_obstacles_t got;
    static uint8_t buf[BP_OBST_BYTES_MAX];
    const hal_ops_t *ops;
    uint16_t len;
    memset(&g_io, 0, sizeof(g_io));
    memset(&g_tx, 0, sizeof(g_tx));
    hal_sitl_bind(&g_hal, &g_io);
    ops = g_hal.ops;
    g_io.lane_id = 1u;
    g_io.hw.time_us = 1000u;
    hal_sitl_bus_service(&g_io);
    /* NULL output */
    UT_EQ(ops->obstacles_read(g_hal.ctx, NULL), HAL_E_PARAM);
    UT_EQ(hal_sitl_fault_count(&g_io.drv, BP_FLT_NULL_OBST), 1u);
    /* nothing received */
    UT_EQ(ops->obstacles_read(g_hal.ctx, &got), HAL_E_INVALID);
    /* the reference list, 14 segments */
    ref_list(&o);
    len = obst_icd_encode(&o, buf, sizeof(buf));
    send_segs(buf, len, 0u, 12u, true);
    UT_EQ(ops->obstacles_read(g_hal.ctx, &got), HAL_E_INVALID); /* not complete */
    send_segs(buf, len, 13u, 13u, true);
    UT_EQ(ops->obstacles_read(g_hal.ctx, &got), HAL_OK);
    UT_ASSERT(memcmp(&got, &o, sizeof(o)) == 0);
    /* out of turn: restart, the last list kept */
    send_segs(buf, len, 0u, 3u, true);
    send_segs(buf, len, 6u, 6u, true);
    UT_EQ(hal_sitl_fault_count(&g_io.drv, BP_FLT_CAN_OBST), 1u);
    UT_EQ(detail_of(BP_FLT_CAN_OBST), (6u << BP_DETAIL_CH_SHIFT) | 4u);
    UT_EQ(ops->obstacles_read(g_hal.ctx, &got), HAL_OK);
    UT_EQ(got.id, 7u);
    /* stale: no segment for more than three periods */
    tick();
    tick();
    tick();
    tick();
    UT_EQ(ops->obstacles_read(g_hal.ctx, &got), HAL_E_INVALID);
    send_list(buf, len);
    UT_EQ(ops->obstacles_read(g_hal.ctx, &got), HAL_OK);
    /* a wrong CRC: refused, then a good list accepted again */
    buf[len - 2u] ^= 0x04u;
    send_list(buf, len);
    UT_EQ(hal_sitl_fault_count(&g_io.drv, BP_FLT_CAN_OBST_CRC), 1u);
    UT_EQ(detail_of(BP_FLT_CAN_OBST_CRC), 7u);
    UT_EQ(ops->obstacles_read(g_hal.ctx, &got), HAL_E_INVALID);
    UT_EQ(g_io.drv.obst.refused, OBST_ICD_E_CRC);
    buf[len - 2u] ^= 0x04u;
    send_list(buf, len);
    UT_EQ(ops->obstacles_read(g_hal.ctx, &got), HAL_OK);
    UT_EQ(g_io.drv.obst.refused, OBST_ICD_OK);
    /* a bad value: obstacle 1 with its top below its bottom */
    o.obst[1].top = 5.0f;
    o.crc = obst_icd_crc(&o);
    len = obst_icd_encode(&o, buf, sizeof(buf));
    send_list(buf, len);
    UT_EQ(hal_sitl_fault_count(&g_io.drv, BP_FLT_CAN_OBST_VALUE), 1u);
    UT_EQ(detail_of(BP_FLT_CAN_OBST_VALUE), (1u << BP_DETAIL_CH_SHIFT) | (uint32_t)OBST_ICD_E_HEIGHT);
    UT_EQ(ops->obstacles_read(g_hal.ctx, &got), HAL_E_INVALID);
    /* too many obstacles: refused at segment 0 */
    buf[BP_OBST_N_BYTE] = (uint8_t)(HAL_OBST_MAX + 1u);
    send_segs(buf, len, 0u, 0u, true);
    UT_EQ(hal_sitl_fault_count(&g_io.drv, BP_FLT_CAN_OBST_LEN), 1u);
    UT_EQ(detail_of(BP_FLT_CAN_OBST_LEN), HAL_OBST_MAX + 1u);
    UT_EQ(ops->obstacles_read(g_hal.ctx, &got), HAL_E_INVALID);
    /* the empty list (two segments) is a valid upload */
    memset(&o, 0, sizeof(o));
    o.id = 9u;
    o.crc = obst_icd_crc(&o);
    len = obst_icd_encode(&o, buf, sizeof(buf));
    send_list(buf, len);
    UT_EQ(ops->obstacles_read(g_hal.ctx, &got), HAL_OK);
    UT_EQ(got.id, 9u);
    UT_EQ(got.n, 0u);
    /* the loader holds no list */
    send_segs(buf, len, 0u, 0u, false);
    UT_EQ(ops->obstacles_read(g_hal.ctx, &got), HAL_E_INVALID);
    printf("    obstacle list over CAN-B: %u fault records\n", (unsigned)g_io.drv.log_count);
}

void suite_obstacles(void);
void suite_obstacles(void)
{
    static const ut_case_t cases[] = {
        { "obstacles: serialisation and CRC-32 against the reference", t_obst_round_trip },
        { "obstacles: value checks, count, CRC and length refusals", t_obst_checks },
        { "obstacles: SITL HAL assembly from CAN-B segments and refusals", t_obst_hal_segments },
    };
    (void)ut_run("Obstacle list interface", cases, UT_COUNT(cases));
}
