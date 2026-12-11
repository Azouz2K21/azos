/**
 * @file test_buses.c
 * @brief Unit tests of the avionics bus drivers (hal/drivers): CRCs, ARINC 429, CAN 2.0B and
 *        ARINC 825, end-to-end protection, HDLC framing, SPI device frames and I2C devices, and
 *        the fault records of the SITL HAL operations' argument checks.
 *
 * The expected values are standard check values (CRC catalogue, "123456789") or were computed
 * by an independent Python implementation written from the standards, not from this code.
 */
#include <stdio.h>
#include <string.h>

#include "a429.h"
#include "azos/azos_limits.h"
#include "bus_icd.h"
#include "can.h"
#include "crc.h"
#include "e2e.h"
#include "fcs_ccdl_params.h"
#include "fcs_vis_params.h"
#include "hal_sitl.h"
#include "hdlc.h"
#include "i2c.h"
#include "spi.h"
#include "ut.h"

static const uint8_t k_check[] = { '1', '2', '3', '4', '5', '6', '7', '8', '9' };

/* @verifies LLR-HAL-CRC-001 LLR-HAL-CRC-002 LLR-HAL-CRC-003 LLR-HAL-CRC-004 LLR-HAL-CRC-005 LLR-HAL-CRC-006 LLR-HAL-CRC-007 LLR-HAL-CRC-008 HLR-HAL-034 */
static void t_crc_check_values(void)
{
    uint8_t bits[72];
    unsigned i;
    UT_EQ(hal_crc16_ccitt(k_check, 9u), 0x29B1);
    UT_EQ(hal_crc32(k_check, 9u), 0xCBF43926u);
    UT_EQ(hal_crc8_j1850(k_check, 9u), 0x4B);
    UT_EQ(hal_crc15_can(k_check, 9u), 0x059E);
    /* the same CRC-15 from the bits one per byte, and the CRC-32 in two parts */
    for (i = 0; i < 72u; i++) {
        bits[i] = (uint8_t)((k_check[i / 8u] >> (7u - i % 8u)) & 1u);
    }
    UT_EQ(hal_crc15_can_bits(bits, 72u), 0x059E);
    UT_EQ(hal_crc32_update(hal_crc32_update(0u, k_check, 4u), &k_check[4], 5u), 0xCBF43926u);
    UT_EQ(hal_crc8_j1850_update(0xFFu, k_check, 9u) ^ 0xFFu, 0x4B);
}

/* @verifies LLR-HAL-A429-001 LLR-HAL-A429-002 LLR-HAL-A429-003 LLR-HAL-A429-004 LLR-HAL-A429-005 LLR-HAL-A429-006 LLR-HAL-A429-007 LLR-HAL-A429-008 LLR-HAL-A429-009 LLR-HAL-A429-010 LLR-HAL-A429-011 LLR-HAL-BUS-001 LLR-HAL-BUS-003 LLR-HAL-BUS-004 HLR-HAL-020 HLR-HAL-021 */
static void t_a429_bnr(void)
{
    /* label 203 (pressure altitude), 1000 ft, 17 bits of 1 ft, SSM normal operation */
    uint32_t w = a429_word(0203, 0u, a429_bnr_bits(a429_bnr_quantize(1000.0f, 1.0f, 17u), 17u), 3u);
    UT_EQ(w, 0x601F40C1u);
    UT_EQ(bus_a429_bnr_word(BA_PALT, 1000.0f, 0u, BP_A429_SSM_NO), 0x601F40C1u);
    UT_EQ(a429_reverse8(0x83u), 0xC1u);
    UT_EQ(a429_label(w), 0203);
    UT_EQ(a429_sdi(w), 0);
    UT_EQ(a429_ssm(w), 3);
    UT_ASSERT(a429_parity_ok(w));
    UT_ASSERT(!a429_parity_ok(w ^ 0x00000400u)); /* any single bit error */
    UT_ASSERT(!a429_parity_ok(w ^ 0x80000000u));
    UT_NEAR(a429_bnr_value(w, 17u, 1.0f), 1000.0, 1e-6);
    UT_NEAR(bus_a429_bnr(BA_PALT, w), 1000.0, 1e-6);
    /* negative values in two's complement, the sign in bit 28 */
    w = bus_a429_bnr_word(BA_PALT, -1000.0f, 2u, BP_A429_SSM_NO);
    UT_EQ(a429_bnr_code(w, 17u), -1000);
    UT_EQ((w >> 28) & 1u, 1);
    UT_EQ(a429_sdi(w), 2);
    UT_ASSERT(a429_parity_ok(w));
    /* out-of-range values are limited to the field */
    UT_EQ(a429_bnr_quantize(1.0e6f, 1.0f, 17u), 131071);
    UT_EQ(a429_bnr_quantize(-1.0e6f, 1.0f, 17u), -131072);
    /* the catalogue: label 203 on the air data receiver, unknown labels and receivers */
    UT_EQ(bus_a429_find(BP_A429_CH_ADC, 0203), BA_PALT);
    UT_EQ(bus_a429_find(BP_A429_CH_AHRS, 0203), BA_N);
    UT_EQ(bus_a429_find(BP_A429_CH_ADC, 0377), BA_N);
    UT_EQ(bus_a429_find(BP_A429_CH_WRAP, 0350), BA_MAINT);
}

/* @verifies LLR-HAL-A429-012 LLR-HAL-A429-013 LLR-HAL-A429-014 LLR-HAL-A429-015 LLR-HAL-BUS-002 HLR-HAL-020 HLR-HAL-021 HLR-HAL-033 */
static void t_a429_bcd_fields(void)
{
    static const uint8_t utc[5] = { 1u, 2u, 3u, 4u, 5u }; /* 12:34.5 */
    uint8_t g[5] = { 9u, 9u, 9u, 9u, 9u };
    uint32_t bits = a429_bcd_bits(utc, 5u);
    uint32_t w;
    int32_t code;
    UT_EQ(bits, (1u << 26) | (2u << 22) | (3u << 18) | (4u << 14) | (5u << 10));
    w = a429_word(0150, 1u, bits, BP_A429_BCD_PLUS);
    UT_ASSERT(a429_bcd_digits(w, 5u, g));
    UT_EQ(g[0], 1);
    UT_EQ(g[1], 2);
    UT_EQ(g[2], 3);
    UT_EQ(g[3], 4);
    UT_EQ(g[4], 5);
    /* a digit above 9 is detected */
    UT_ASSERT(!a429_bcd_digits(w | (0xFu << 14), 5u, g));
    /* GNSS latitude 52.5 deg: 32-bit code 0x25555555, coarse 20 bits + sign, fine 11 bits */
    code = 0x25555555;
    w = a429_word(0110, 0u, a429_bnr_bits(code >> 11, BP_POS_SIG), BP_A429_SSM_NO);
    UT_EQ(a429_bnr_code(w, BP_POS_SIG), 0x04AAAA);
    w = a429_word(0120, 1u, (uint32_t)(code & 0x7FF) << BP_POS_FINE_LSB, BP_A429_SSM_NO);
    UT_EQ(a429_field(w, BP_POS_FINE_LSB, BP_POS_FINE_BITS), 0x555);
    UT_EQ(a429_field(w, 30u, 8u), 0); /* field beyond bit 31 */
    /* refresh timeouts: three transmit intervals */
    UT_EQ(bus_a429_timeout_us(BA_PITCH), 3u * bus_a429_defs[BA_PITCH].period_us);
    UT_EQ(bus_a429_timeout_us(BA_N), 0);
}

/** A frame with up to 8 data bytes. */
static can_frame_t frame(uint8_t ext, uint32_t id, const uint8_t *data, uint8_t dlc)
{
    can_frame_t f;
    memset(&f, 0, sizeof(f));
    f.ext = ext;
    f.id = id;
    f.dlc = dlc;
    if (dlc > 0u) {
        memcpy(f.data, data, dlc);
    }
    return f;
}

/* @verifies LLR-HAL-CAN-003 LLR-HAL-CAN-004 LLR-HAL-CAN-005 LLR-HAL-CAN-006 LLR-HAL-CAN-007 LLR-HAL-CAN-008 LLR-HAL-CAN-009 HLR-HAL-022 HLR-HAL-034 */
static void t_can_stuffing(void)
{
    static const uint8_t seq[8] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88 };
    static const uint8_t zeros[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
    static const uint8_t ones[8] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    static const uint8_t mix[8] = { 0xAA, 0x55, 0x00, 0xFF, 0x0F, 0xF0, 0x3C, 0xC3 };
    /* frame lengths in bit times, stuff bits and intermission included (independent reference) */
    struct { uint8_t ext; uint32_t id; const uint8_t *d; uint8_t dlc; uint16_t bits; } v[] = {
        { 0u, 0x000u, zeros, 0u, 53u },
        { 0u, 0x123u, seq, 8u, 112u },
        { 1u, 0x0D8A0004u, zeros, 8u, 147u },
        { 1u, 0x1FFFFFFFu, ones, 8u, 149u },
        { 1u, 0x12345678u, mix, 8u, 137u },
    };
    uint8_t bits[BP_CAN_BITS_MAX];
    unsigned i;
    UT_EQ(can_frame_bits_max(1u, 8u), 160);
    UT_EQ(can_frame_bits_max(0u, 8u), 135);
    for (i = 0; i < UT_COUNT(v); i++) {
        can_frame_t f = frame(v[i].ext, v[i].id, v[i].d, v[i].dlc);
        can_frame_t g;
        uint16_t n, err = 0u, k, run = 0u;
        UT_EQ(can_frame_bits(&f), v[i].bits);
        UT_ASSERT(can_frame_bits(&f) <= can_frame_bits_max(v[i].ext, v[i].dlc));
        n = can_encode_bits(&f, bits, (uint16_t)sizeof(bits));
        UT_EQ(n + 3u, v[i].bits);
        /* never six equal bits before the CRC delimiter */
        for (k = 1u; k < n - 10u; k++) {
            run = (bits[k] == bits[k - 1u]) ? (uint16_t)(run + 1u) : 0u;
            UT_ASSERT(run < 5u);
        }
        memset(&g, 0, sizeof(g));
        UT_EQ(can_decode_bits(bits, n, &g, &err), CAN_RX_OK);
        UT_EQ(g.id, f.id);
        UT_EQ(g.ext, f.ext);
        UT_EQ(g.dlc, f.dlc);
        UT_ASSERT(memcmp(g.data, f.data, f.dlc) == 0);
        /* any single bit error in the stuffed part is detected */
        for (k = 1u; k < n - 10u; k++) {
            bits[k] ^= 1u;
            UT_ASSERT(can_decode_bits(bits, n, &g, &err) != CAN_RX_OK);
            bits[k] ^= 1u;
        }
    }
    /* the stream does not fit */
    {
        can_frame_t f = frame(1u, 0x12345678u, mix, 8u);
        UT_EQ(can_encode_bits(&f, bits, 50u), 0);
    }
}

/* @verifies LLR-HAL-CAN-001 LLR-HAL-CAN-002 LLR-HAL-CAN-010 LLR-HAL-CAN-011 LLR-HAL-BUS-005 LLR-HAL-BUS-006 LLR-HAL-BUS-007 LLR-HAL-BUS-008 LLR-HAL-BUS-009 LLR-HAL-BUS-010 LLR-HAL-BUS-011 HLR-HAL-022 HLR-HAL-024 HLR-HAL-032 HLR-HAL-039 */
static void t_arinc825(void)
{
    a825_id_t f = { 2u, 27u, 1u, 0u, 0x200u, 1u };
    a825_id_t g;
    uint8_t def = 0xFFu, inst = 0xFFu;
    uint8_t d[8];
    float v[3] = { -0.5f, 0.25f, 12.0f };
    float u[3] = { 0.0f, 0.0f, 0.0f };
    uint32_t id = a825_id(&f);
    UT_EQ(id, 0x08DA0801u);
    a825_fields(id, &g);
    UT_EQ(g.lcc, 2);
    UT_EQ(g.fid, 27);
    UT_EQ(g.lcl, 1);
    UT_EQ(g.pvt, 0);
    UT_EQ(g.doc, 0x200);
    UT_EQ(g.rci, 1);
    /* the servo command of actuator 0 sent by lane B */
    UT_EQ(bus_can_id(BC_ACT_CMD, 0u, 1u), 0x08DA0801u);
    UT_EQ(bus_can_data_id(BC_ACT_CMD, 0u, 1u), 0x200u | (1u << 14));
    UT_EQ(bus_can_id(BC_N, 0u, 0u), 0);
    /* lookup of every received message instance */
    for (def = 0; def < BC_N; def++) {
        for (inst = 0; inst < bus_can_defs[def].count; inst++) {
            uint8_t a = 0xFFu, b = 0xFFu;
            UT_ASSERT(bus_can_lookup(bus_can_id(def, inst, 2u), &a, &b));
            UT_EQ(a, def);
            UT_EQ(b, inst);
        }
    }
    UT_ASSERT(!bus_can_lookup(0x00DA0801u, &def, &inst)); /* exception channel */
    UT_ASSERT(!bus_can_lookup(0x08DA0001u, &def, &inst)); /* DOC 0 */
    UT_EQ(bus_can_timeout_us(BC_ENG_DAT1), 3u * bus_can_defs[BC_ENG_DAT1].period_us);
    /* big-endian fields */
    can_put_u16(d, 0xA1B2u);
    UT_EQ(d[0], 0xA1);
    UT_EQ(d[1], 0xB2);
    UT_EQ(can_get_u16(d), 0xA1B2);
    /* pack and unpack the MCE statuses within one LSB (status 1 positions, status 2 current) */
    bus_can_pack(BC_ACT_STS1, v, 0x10u, d);
    UT_EQ(d[1] & 0xF0u, 0x10);
    bus_can_unpack(BC_ACT_STS1, d, u);
    UT_NEAR(u[0], v[0], bus_can_defs[BC_ACT_STS1].f[0].lsb);
    UT_NEAR(u[1], v[1], bus_can_defs[BC_ACT_STS1].f[1].lsb);
    bus_can_pack(BC_ACT_STS2, v, 0u, d);
    bus_can_unpack(BC_ACT_STS2, d, u);
    UT_NEAR(u[2], v[2], bus_can_defs[BC_ACT_STS2].f[2].lsb);
    /* unsigned fields saturate at zero */
    v[0] = -5.0f;
    bus_can_pack(BC_ENG_DAT1, v, 0u, d);
    bus_can_unpack(BC_ENG_DAT1, d, u);
    UT_NEAR(u[0], 0.0, 1e-6);
}

/* @verifies LLR-HAL-E2E-001 LLR-HAL-E2E-002 LLR-HAL-E2E-003 LLR-HAL-E2E-004 HLR-HAL-023 */
static void t_e2e(void)
{
    uint8_t p[8] = { 0u, 0x50u, 1u, 2u, 3u, 4u, 5u, 6u };
    uint8_t q[8];
    e2e_tx_t tx = { 0u };
    e2e_rx_t rx;
    unsigned i;
    memset(&rx, 0, sizeof(rx));
    UT_EQ(e2e_crc(0x1234u, p, 8u), 0x96); /* independent reference */
    e2e_protect(&tx, 0x1234u, p, 8u);
    UT_EQ(p[0], 0x96);
    UT_EQ(p[1], 0x50); /* counter 0, flags kept */
    UT_EQ(tx.counter, 1);
    UT_EQ(e2e_check(&rx, 0x1234u, p, 8u, 2u), E2E_INITIAL);
    UT_EQ(e2e_check(&rx, 0x1234u, p, 8u, 2u), E2E_REPEATED);    /* stuck counter */
    UT_EQ(e2e_check(&rx, 0x1235u, p, 8u, 2u), E2E_WRONG_CRC);   /* another message's data ID */
    memcpy(q, p, sizeof(q));
    q[5] ^= 0x04u;
    UT_EQ(e2e_check(&rx, 0x1234u, q, 8u, 2u), E2E_WRONG_CRC);   /* corrupt */
    e2e_protect(&tx, 0x1234u, p, 8u);
    UT_EQ(e2e_check(&rx, 0x1234u, p, 8u, 2u), E2E_OK);
    e2e_protect(&tx, 0x1234u, p, 8u); /* lost */
    e2e_protect(&tx, 0x1234u, p, 8u);
    UT_EQ(e2e_check(&rx, 0x1234u, p, 8u, 2u), E2E_OK_SOME_LOST);
    for (i = 0; i < 3u; i++) {
        e2e_protect(&tx, 0x1234u, p, 8u);
    }
    UT_EQ(e2e_check(&rx, 0x1234u, p, 8u, 2u), E2E_WRONG_SEQ);
    e2e_protect(&tx, 0x1234u, p, 8u);
    UT_EQ(e2e_check(&rx, 0x1234u, p, 8u, 2u), E2E_OK); /* resynchronised */
    /* the counter wraps from 14 to 0 */
    for (i = 0; i < 30u; i++) {
        e2e_protect(&tx, 0x1234u, p, 8u);
        UT_ASSERT((p[1] & 0x0Fu) <= 14u);
        UT_EQ(e2e_check(&rx, 0x1234u, p, 8u, 2u), E2E_OK);
    }
    UT_ASSERT(e2e_accept(E2E_OK) && e2e_accept(E2E_OK_SOME_LOST) && e2e_accept(E2E_INITIAL));
    UT_ASSERT(!e2e_accept(E2E_REPEATED) && !e2e_accept(E2E_WRONG_SEQ) && !e2e_accept(E2E_WRONG_CRC));
}

/** Feed bytes to the receiver; give the last event other than none. */
static hdlc_event_t hdlc_feed(hdlc_rx_t *rx, const uint8_t *b, unsigned n)
{
    hdlc_event_t last = HDLC_NONE;
    unsigned i;
    for (i = 0; i < n; i++) {
        hdlc_event_t e = hdlc_rx_byte(rx, b[i]);
        if (e != HDLC_NONE) {
            last = e;
        }
    }
    return last;
}

/* @verifies LLR-HAL-HDLC-001 LLR-HAL-HDLC-002 LLR-HAL-HDLC-003 LLR-HAL-HDLC-004 LLR-HAL-HDLC-005 HLR-HAL-025 HLR-HAL-034 */
static void t_hdlc(void)
{
    static const uint8_t msg[3] = { 0x7E, 0x7D, 0x11 };
    /* independent reference: flag, A1 03 00, 7E and 7D escaped, 11, CRC-32 8A6C7B2B LSB first, flag */
    static const uint8_t wire[] = { 0x7E, 0xA1, 0x03, 0x00, 0x7D, 0x5E, 0x7D, 0x5D, 0x11,
                                    0x2B, 0x7B, 0x6C, 0x8A, 0x7E };
    static const uint8_t noise[] = { 0x11, 0x22, 0x7D };
    static const uint8_t shortf[] = { 0x7E, 0x01, 0x02, 0x7E };
    static const uint8_t abortf[] = { 0x7E, 0x01, 0x02, 0x03, 0x7D, 0x7E };
    uint8_t out[BP_HDLC_WIRE_MAX];
    uint8_t big[300];
    hdlc_rx_t rx;
    uint16_t n = hdlc_encode(0xA1u, 0u, msg, 3u, out, (uint16_t)sizeof(out));
    unsigned i;
    UT_EQ(n, sizeof(wire));
    UT_ASSERT(memcmp(out, wire, sizeof(wire)) == 0);
    UT_EQ(hdlc_encode(0xA1u, 0u, msg, 3u, out, 10u), 0);       /* does not fit */
    UT_EQ(hdlc_encode(0xA1u, 0u, NULL, 3u, out, 100u), 0);
    hdlc_rx_reset(&rx);
    UT_EQ(hdlc_feed(&rx, noise, sizeof(noise)), HDLC_NONE);     /* ignored before a flag */
    UT_EQ(hdlc_feed(&rx, wire, sizeof(wire)), HDLC_FRAME);
    UT_EQ(rx.len, 6);
    UT_EQ(rx.buf[0], 0xA1);
    UT_EQ(rx.buf[1], 0x03);
    UT_EQ(rx.buf[2], 0x00);
    UT_ASSERT(memcmp(&rx.buf[3], msg, 3u) == 0);
    /* a single bit error anywhere in the frame is detected */
    for (i = 1u; i + 1u < sizeof(wire); i++) {
        uint8_t bad[sizeof(wire)];
        hdlc_event_t e;
        memcpy(bad, wire, sizeof(wire));
        bad[i] ^= 0x08u;
        hdlc_rx_reset(&rx);
        e = hdlc_feed(&rx, bad, sizeof(bad));
        UT_ASSERT(e != HDLC_FRAME);
    }
    hdlc_rx_reset(&rx);
    UT_EQ(hdlc_feed(&rx, shortf, sizeof(shortf)), HDLC_SHORT);
    hdlc_rx_reset(&rx);
    UT_EQ(hdlc_feed(&rx, abortf, sizeof(abortf)), HDLC_ABORT);
    memset(big, 0x11, sizeof(big));
    big[0] = 0x7E;
    big[sizeof(big) - 1u] = 0x7E;
    hdlc_rx_reset(&rx);
    UT_EQ(hdlc_feed(&rx, big, sizeof(big)), HDLC_TOO_LONG);
    /* back-to-back frames sharing a flag */
    hdlc_rx_reset(&rx);
    UT_EQ(hdlc_feed(&rx, wire, sizeof(wire)), HDLC_FRAME);
    UT_EQ(hdlc_feed(&rx, &wire[1], sizeof(wire) - 1u), HDLC_FRAME);
}

/* @verifies LLR-HAL-SPI-001 LLR-HAL-SPI-002 LLR-HAL-SPI-005 LLR-HAL-SPI-006 LLR-HAL-SPI-007 LLR-HAL-SPI-008 LLR-HAL-SPI-013 LLR-HAL-SPI-014 HLR-HAL-026 HLR-HAL-039 */
static void t_spi_imu_mag(void)
{
    adis_burst_t b, c;
    mag_frame_t m, k;
    uint8_t rx[BP_ADIS_LEN], tx[BP_ADIS_LEN], seq[18], mf[BP_MAG_LEN];
    unsigned i;
    for (i = 0; i < 18u; i++) {
        seq[i] = (uint8_t)(i + 1u);
    }
    UT_EQ(adis_checksum(seq), 0x00AB);
    adis_burst_request(tx);
    UT_EQ(tx[0], 0x68);
    UT_EQ(tx[1], 0x00);
    b.diag = 0x0002u;
    b.gyro[0] = -1234;
    b.gyro[1] = 0;
    b.gyro[2] = 32767;
    b.accl[0] = -32768;
    b.accl[1] = 100;
    b.accl[2] = -4000;
    b.temp = 450;
    b.cntr = 0xBEEFu;
    adis_burst_encode(&b, rx);
    UT_EQ(rx[2], 0x00);
    UT_EQ(rx[3], 0x02);              /* DIAG_STAT big-endian after the two command bytes */
    UT_EQ(spi_get_u16(&rx[4]), 0xFB2E); /* -1234 */
    UT_ASSERT(adis_burst_decode(rx, &c));
    UT_EQ(c.gyro[0], -1234);
    UT_EQ(c.gyro[2], 32767);
    UT_EQ(c.accl[0], -32768);
    UT_EQ(c.temp, 450);
    UT_EQ(c.cntr, 0xBEEF);
    UT_EQ(c.diag, 2);
    rx[9] ^= 0x01u;
    UT_ASSERT(!adis_burst_decode(rx, &c));
    spi_put_u16(tx, 0x1234u);
    UT_EQ(tx[0], 0x12);
    UT_EQ(tx[1], 0x34);
    m.status = BP_MAG_ST_DRDY;
    m.xyz[0] = 17000;
    m.xyz[1] = -2500;
    m.xyz[2] = 45000;
    m.temp = 2550;
    mag_frame_encode(&m, mf);
    UT_ASSERT(mag_frame_decode(mf, &k));
    UT_EQ(k.xyz[0], 17000);
    UT_EQ(k.xyz[1], -2500);
    UT_EQ(k.xyz[2], 45000);
    UT_EQ(k.temp, 2550);
    UT_EQ(spi_get_u16(&mf[BP_MAG_CRC]), hal_crc16_ccitt(&mf[1], BP_MAG_CRC_BYTES));
    mf[5] ^= 0x80u;
    UT_ASSERT(!mag_frame_decode(mf, &k));
}

/* @verifies LLR-HAL-SPI-003 LLR-HAL-SPI-004 LLR-HAL-SPI-009 LLR-HAL-SPI-010 LLR-HAL-SPI-011 LLR-HAL-SPI-012 HLR-HAL-027 */
static void t_spi_adc(void)
{
    ads_frame_t f, g;
    uint8_t rx[BP_ADS_LEN], b[3];
    unsigned i;
    spi_put_i24(b, -2);
    UT_EQ(b[0], 0xFF);
    UT_EQ(b[1], 0xFF);
    UT_EQ(b[2], 0xFE);
    UT_EQ(spi_get_i24(b), -2);
    UT_EQ(ads_code(0.6f), 4194304);         /* half of full scale 1.2 V */
    UT_EQ(ads_code(-2.0f), -8388608);       /* limited */
    UT_NEAR(ads_volts(4194304), 0.6, 1e-6);
    memset(&f, 0, sizeof(f));
    f.status = 0x0500u;
    for (i = 0; i < BP_ADS_CH; i++) {
        f.ch[i] = (int32_t)(i * 100000u) - 300000;
    }
    ads_frame_encode(&f, rx);
    UT_EQ(rx[0], 0x05);
    UT_EQ(spi_get_u16(&rx[BP_ADS_CRC_AT]), hal_crc16_ccitt(rx, BP_ADS_CRC_BYTES));
    UT_ASSERT(ads_frame_decode(rx, &g));
    UT_EQ(g.status, 0x0500);
    for (i = 0; i < BP_ADS_CH; i++) {
        UT_EQ(g.ch[i], f.ch[i]);
    }
    rx[10] ^= 0x10u;
    UT_ASSERT(!ads_frame_decode(rx, &g));
}

/* @verifies LLR-HAL-I2C-001 LLR-HAL-I2C-002 LLR-HAL-I2C-003 LLR-HAL-I2C-004 LLR-HAL-I2C-005 LLR-HAL-I2C-006 LLR-HAL-I2C-007 LLR-HAL-I2C-008 HLR-HAL-028 HLR-HAL-038 */
static void t_i2c_devices(void)
{
    hal_i2c_msg_t m[2];
    uint8_t ptr = BP_TMP117_TEMP, data[2], hdr[2], page[64];
    UT_EQ(tmp117_raw(25.0f), 0x0C80);
    UT_EQ(tmp117_raw(-40.0f), 0xEC00);
    UT_NEAR(tmp117_celsius(0x0C80u), 25.0, 1e-6);
    UT_NEAR(tmp117_celsius(0xEC00u), -40.0, 1e-6);
    UT_EQ(ina226_raw_volts(28.0f), 0x5780);
    UT_NEAR(ina226_volts(0x5780u), 28.0, 1e-4);
    UT_EQ(ina226_raw_amps(1.2f), 0x2EE0);
    UT_NEAR(ina226_amps(0x2EE0u), 1.2, 1e-4);
    UT_NEAR(ina226_amps(0xFFFFu), -0.0001, 1e-7); /* two's complement */
    UT_EQ(ina226_raw_volts(-1.0f), 0);
    UT_EQ(ina226_raw_volts(100.0f), 0x7FFF); /* full scale 40.96 V */
    i2c_reg_read_msgs(m, BP_I2C_ADDR_TMP117, &ptr, data);
    UT_EQ(m[0].addr, 0x48);
    UT_EQ(m[0].len, 1);
    UT_EQ(m[0].flags, 0);
    UT_EQ(m[0].buf[0], BP_TMP117_TEMP);
    UT_EQ(m[1].flags, BP_I2C_RD);
    UT_EQ(m[1].len, 2);
    i2c_fram_msgs(m, hdr, 0x1A40u, page, 64u, false);
    UT_EQ(hdr[0], 0x1A);
    UT_EQ(hdr[1], 0x40);
    UT_EQ(m[0].addr, 0x50);
    UT_EQ(m[1].flags, 0);
    UT_EQ(m[1].len, 64);
}

/* Worst-case load of every bus from the schedule tables: the ARINC 429 label catalogue, the CAN
 * message catalogue and the CCDL messages; each must stay within the design limit.
 * @verifies HLR-HAL-066 LLR-HAL-BUS-012 LLR-HAL-BUS-013 LLR-HAL-BUS-014 LLR-HAL-BUS-015
 *           LLR-HAL-BUS-016 LLR-HAL-HDLC-006 */
static void t_bus_load(void)
{
    static const uint16_t k_ccdl[] = { FCS_CCDL_SENS_BYTES, FCS_CCDL_CMD_BYTES };
    static const uint16_t k_ccdl_vis[] = { FVS_MSG_BYTES }; /* channel 2, every major frame */
    static const char *const k_a429[] = { "AHRS", "ADC", "RA", "GNSS", "FCC TX" };
    uint8_t ch;
    float pct;
    /* independent reference values */
    UT_EQ(hdlc_wire_max(0u), 16);
    UT_EQ(hdlc_wire_max(BP_HDLC_INFO_MAX), BP_HDLC_WIRE_MAX);
    UT_EQ(bus_a429_bps(BP_A429_CH_RA), 12500u);
    UT_EQ(bus_a429_bps(BP_A429_CH_AHRS), 100000u);
    UT_NEAR(bus_a429_load_pct(BP_A429_CH_AHRS), (2.0 * 100.0 + 50.0) * 36.0 / 1000.0, 1e-3);
    UT_NEAR(bus_a429_load_pct(BP_A429_CH_RA), 50.0 * 36.0 / 125.0, 1e-3);
    UT_NEAR(bus_ccdl_load_pct(k_ccdl, 1u, 1000000u), 522.0 * 10.0 / 100000.0, 1e-4);
    UT_NEAR(bus_ccdl_load_pct(k_ccdl, 0u, 6250u), 0.0, 1e-9);
    UT_NEAR(bus_ccdl_load_pct(k_ccdl, 2u, 0u), 0.0, 1e-9);
    UT_EQ(bus_can_bps(BP_CAN_A), 1000000u);
    UT_EQ(bus_can_bps(BP_CAN_B), 500000u);
    UT_EQ(bus_can_bps(BP_CAN_E), 500000u);
    /* every bus within the limit */
    for (ch = 0u; ch <= BP_A429_CH_WRAP; ch++) {
        pct = bus_a429_load_pct(ch);
        printf("    ARINC 429 %-6s %5.1f %%\n", k_a429[ch], (double)pct);
        UT_ASSERT(pct > 0.0f);
        UT_ASSERT(pct <= (float)BP_BUS_LOAD_MAX_PCT);
    }
    pct = bus_can_load_pct(BP_CAN_A);
    printf("    CAN-A            %5.1f %%\n", (double)pct);
    UT_ASSERT(pct > 0.0f && pct <= (float)BP_BUS_LOAD_MAX_PCT);
    pct = bus_can_load_pct(BP_CAN_B);
    printf("    CAN-B            %5.1f %%\n", (double)pct);
    UT_ASSERT(pct > 0.0f && pct <= (float)BP_BUS_LOAD_MAX_PCT);
    pct = bus_can_load_pct(BP_CAN_E);
    printf("    CAN-E            %5.1f %%\n", (double)pct);
    /* docs/icd/engine-bus.md section 1.4: two supervision messages every 6.25 ms, four status 1
       every 10 ms and four status 2 every 20 ms, 160 bits each at most, at 500 kbit/s */
    UT_NEAR(pct, (2.0 * 160.0 * 160.0 + 4.0 * 100.0 * 160.0 + 4.0 * 50.0 * 160.0) * 100.0 / 500000.0, 1e-3);
    UT_ASSERT(pct <= (float)BP_BUS_LOAD_MAX_PCT);
    pct = bus_ccdl_load_pct(k_ccdl, (uint8_t)UT_COUNT(k_ccdl), BP_CCDL_PERIOD_US) +
          bus_ccdl_load_pct(k_ccdl_vis, (uint8_t)UT_COUNT(k_ccdl_vis), AZOS_MAJOR_US);
    printf("    CCDL (per lane)  %5.1f %%\n", (double)pct);
    UT_NEAR(pct, ((522.0 + 362.0) * 160.0 + 526.0 * 40.0) * 10.0 / 100000.0, 1e-3);
    UT_ASSERT(pct <= (float)BP_BUS_LOAD_MAX_PCT);
}

/* @verifies LLR-HAL-SITL-019 LLR-HAL-SITL-021 LLR-HAL-SITL-024 LLR-HAL-SITL-025 LLR-HAL-SITL-026 */
/* @verifies LLR-HAL-SITL-033 LLR-HAL-BUS-143 LLR-HAL-BUS-144 LLR-HAL-BUS-145 LLR-HAL-BUS-146 */
/* @verifies LLR-HAL-BUS-147 LLR-HAL-BUS-148 LLR-HAL-BUS-149 LLR-HAL-BUS-150 LLR-HAL-BUS-151 */
/* @verifies LLR-HAL-BUS-152 LLR-HAL-BUS-153 LLR-HAL-BUS-154 LLR-HAL-BUS-155 LLR-HAL-BUS-156 */
/* @verifies LLR-HAL-BUS-157 LLR-HAL-BUS-158 LLR-HAL-BUS-161 LLR-HAL-BUS-162 HLR-HAL-035 */
static void t_sitl_argument_faults(void)
{
    static const struct {
        uint16_t code;
    } k_once[] = {
        { BP_FLT_NULL_IMU }, { BP_FLT_NULL_AHRS }, { BP_FLT_NULL_AIR }, { BP_FLT_NULL_RADALT },
        { BP_FLT_NULL_GNSS }, { BP_FLT_NULL_INCEPTORS }, { BP_FLT_NULL_ROTOR }, { BP_FLT_NULL_ACT_FB },
        { BP_FLT_NULL_POWER }, { BP_FLT_NULL_COCKPIT }, { BP_FLT_NULL_ACT_CMD },
        { BP_FLT_NULL_ENGINE_CMD }, { BP_FLT_NULL_ANNUNC }, { BP_FLT_BUS_SEND_PARAM },
        { BP_FLT_MAINT_SEND_PARAM }, { BP_FLT_MAINT_FULL }, { BP_FLT_BIT_RAM },
        { BP_FLT_BIT_ROM_PARAM }, { BP_FLT_BIT_WDG }, { BP_FLT_BIT_IO }, { BP_FLT_CUE_REJECT },
        { BP_FLT_CCDL_RX_SIZE },
    };
    static hal_sitl_io_t io;
    static hal_t hal;
    const hal_ops_t *o;
    const hal_sitl_fault_t *f;
    uint8_t buf[HAL_CCDL_MAX];
    uint16_t n = 0u;
    uint32_t crc = 0u;
    size_t i;
    memset(&io, 0, sizeof(io));
    hal_sitl_bind(&hal, &io);
    o = hal.ops;
    io.hw.time_us = 1000u;
    /* each NULL output or command: HAL_E_PARAM and one record of its own code */
    UT_EQ(o->imu_read(hal.ctx, NULL), HAL_E_PARAM);
    UT_EQ(o->ahrs_read(hal.ctx, NULL), HAL_E_PARAM);
    UT_EQ(o->air_read(hal.ctx, NULL), HAL_E_PARAM);
    UT_EQ(o->radalt_read(hal.ctx, NULL), HAL_E_PARAM);
    UT_EQ(o->gnss_read(hal.ctx, NULL), HAL_E_PARAM);
    UT_EQ(o->inceptors_read(hal.ctx, NULL), HAL_E_PARAM);
    UT_EQ(o->rotor_read(hal.ctx, NULL), HAL_E_PARAM);
    UT_EQ(o->act_fb_read(hal.ctx, NULL), HAL_E_PARAM);
    UT_EQ(o->power_read(hal.ctx, NULL), HAL_E_PARAM);
    UT_EQ(o->cockpit_read(hal.ctx, NULL), HAL_E_PARAM);
    UT_EQ(o->act_write(hal.ctx, NULL), HAL_E_PARAM);
    UT_EQ(o->engine_write(hal.ctx, NULL), HAL_E_PARAM);
    UT_EQ(o->annunc_write(hal.ctx, NULL), HAL_E_PARAM);
    UT_EQ(o->bus_send(hal.ctx, NULL, 4u), HAL_E_PARAM);
    UT_EQ(o->maint_send(hal.ctx, NULL, 4u), HAL_E_PARAM);
    UT_EQ(o->bit_rom(hal.ctx, &crc, NULL), HAL_E_PARAM);
    UT_EQ(o->inceptor_cue_write(hal.ctx, NULL), HAL_E_PARAM);
    UT_EQ(io.cue_rejects, 1u);
    /* the engine, CCDL and NVM checks give the engine, length, lane or address as detail */
    UT_EQ(o->engine_read(hal.ctx, (uint8_t)HAL_ENGINES, NULL), HAL_E_PARAM);
    UT_EQ(hal_sitl_fault_count(&io.drv, BP_FLT_NULL_ENGINE), 1u);
    f = &io.drv.log[(io.drv.log_head + BP_FLT_LOG - 1u) % BP_FLT_LOG];
    UT_EQ(f->code, BP_FLT_NULL_ENGINE);
    UT_EQ(f->detail, HAL_ENGINES);
    UT_EQ(f->src, BP_SRC_HAL);
    UT_EQ(f->t_us, 1000u);
    UT_ASSERT(f->file != NULL && strstr(f->file, "hal_sitl_bus.c") != NULL);
    UT_ASSERT(f->func != NULL && strcmp(f->func, "hal_sitl_engine_read") == 0);
    UT_EQ(o->ccdl_send(hal.ctx, 0u, buf, (uint16_t)(HAL_CCDL_MAX + 1u)), HAL_E_PARAM);
    UT_EQ(hal_sitl_fault_count(&io.drv, BP_FLT_CCDL_SEND_PARAM), 1u);
    UT_EQ(o->ccdl_recv(hal.ctx, (uint8_t)HAL_LANES, 0u, buf, sizeof(buf), &n), HAL_E_PARAM);
    UT_EQ(hal_sitl_fault_count(&io.drv, BP_FLT_CCDL_RECV_PARAM), 1u);
    UT_EQ(o->nvm_read(hal.ctx, 16u, NULL, 4u), HAL_E_PARAM);
    UT_EQ(hal_sitl_fault_count(&io.drv, BP_FLT_NULL_NVM), 1u);
    /* a full maintenance reply buffer and injected processor BIT failures */
    io.maint_out_n = HAL_SITL_MAINT_LINES;
    UT_EQ(o->maint_send(hal.ctx, "x", 1u), HAL_E_HW);
    io.fail_ram = true;
    io.fail_wdg = true;
    io.fail_io = true;
    UT_EQ(o->bit_ram(hal.ctx), HAL_E_HW);
    UT_EQ(o->bit_wdg(hal.ctx), HAL_E_HW);
    UT_EQ(o->bit_io(hal.ctx), HAL_E_HW);
    /* CCDL receive: nothing yet is no fault; a message larger than the buffer is one */
    UT_EQ(o->ccdl_recv(hal.ctx, 1u, 0u, buf, sizeof(buf), &n), HAL_E_INVALID);
    io.ccdl_rx[1][0].len = 8u;
    UT_EQ(o->ccdl_recv(hal.ctx, 1u, 0u, buf, 4u, &n), HAL_E_INVALID);
    UT_EQ(n, 0u);
    UT_EQ(o->ccdl_recv(hal.ctx, 1u, 0u, buf, 8u, &n), HAL_OK);
    UT_EQ(n, 8u);
    for (i = 0u; i < UT_COUNT(k_once); i++) {
        UT_EQ(hal_sitl_fault_count(&io.drv, k_once[i].code), 1u);
    }
}

/* @verifies LLR-HAL-BUS-153 HLR-HAL-031 HLR-FCS-335 */
static void t_sitl_engine_switch(void)
{
    static hal_sitl_io_t io;
    static hal_t hal;
    const hal_ops_t *o;
    hal_cockpit_t ck;
    uint32_t i;
    memset(&io, 0, sizeof(io));
    hal_sitl_bind(&hal, &io);
    o = hal.ops;
    io.hw.time_us = 1000u;
    /* FLY, IDLE and neither (OFF) are taken as they read */
    io.hw.din = BP_DIN_ENG1_FLY | BP_DIN_ENG2_IDLE;
    UT_EQ(o->cockpit_read(hal.ctx, &ck), HAL_OK);
    UT_EQ(ck.eng_switch[0], HAL_ENG_SW_FLY);
    UT_EQ(ck.eng_switch[1], HAL_ENG_SW_IDLE);
    io.hw.din = BP_DIN_ENG2_IDLE;
    UT_EQ(o->cockpit_read(hal.ctx, &ck), HAL_OK);
    UT_EQ(ck.eng_switch[0], HAL_ENG_SW_OFF);
    /* both contacts closed, chattering: the last valid position, nothing reported */
    io.hw.din = BP_DIN_ENG1_IDLE | BP_DIN_ENG2_IDLE;
    (void)o->cockpit_read(hal.ctx, &ck);
    for (i = 0u; i < 4u * BP_DIN_BOTH_READS; i++) {
        io.hw.din = (uint8_t)(BP_DIN_ENG2_IDLE | BP_DIN_ENG1_IDLE | (((i % 3u) != 2u) ? BP_DIN_ENG1_FLY : 0u));
        UT_EQ(o->cockpit_read(hal.ctx, &ck), HAL_OK);
        UT_EQ(ck.eng_switch[0], HAL_ENG_SW_IDLE);
    }
    io.hw.din = BP_DIN_ENG1_IDLE | BP_DIN_ENG2_IDLE;
    (void)o->cockpit_read(hal.ctx, &ck);
    UT_EQ(hal_sitl_fault_count(&io.drv, BP_FLT_DIN_SWITCH), 0u);
    /* closed for BP_DIN_BOTH_READS reads in a row: reported once, with the engine, and held */
    io.hw.din = BP_DIN_ENG1_IDLE | BP_DIN_ENG1_FLY | BP_DIN_ENG2_IDLE;
    for (i = 0u; i + 1u < BP_DIN_BOTH_READS; i++) (void)o->cockpit_read(hal.ctx, &ck);
    UT_EQ(hal_sitl_fault_count(&io.drv, BP_FLT_DIN_SWITCH), 0u);
    (void)o->cockpit_read(hal.ctx, &ck);
    UT_EQ(hal_sitl_fault_count(&io.drv, BP_FLT_DIN_SWITCH), 1u);
    UT_EQ(io.drv.log[(io.drv.log_head + BP_FLT_LOG - 1u) % BP_FLT_LOG].detail, 0u);
    for (i = 0u; i < 300u; i++) (void)o->cockpit_read(hal.ctx, &ck);
    UT_EQ(hal_sitl_fault_count(&io.drv, BP_FLT_DIN_SWITCH), 1u);
    UT_EQ(ck.eng_switch[0], HAL_ENG_SW_IDLE);
    UT_EQ(ck.eng_switch[1], HAL_ENG_SW_IDLE);
}

/* @verifies LLR-HAL-BUS-164 HLR-HAL-103 */
static void t_sitl_rotor_brake_lever(void)
{
    static hal_sitl_io_t io;
    static hal_t hal;
    const hal_ops_t *o;
    hal_cockpit_t ck;
    uint32_t i;
    memset(&io, 0, sizeof(io));
    hal_sitl_bind(&hal, &io);
    o = hal.ops;
    io.hw.time_us = 1000u;
    /* released at power-up, then each valid code as it reads */
    io.hw.din = BP_DIN_RBRK_OFF;
    UT_EQ(o->cockpit_read(hal.ctx, &ck), HAL_OK);
    UT_EQ(ck.rotor_brake, false);
    io.hw.din = BP_DIN_RBRK_ON;
    UT_EQ(o->cockpit_read(hal.ctx, &ck), HAL_OK);
    UT_EQ(ck.rotor_brake, true);
    /* in transit (neither contact) the last valid position is kept, nothing reported */
    io.hw.din = 0u;
    for (i = 0u; i + 1u < BP_DIN_RBRK_BAD_READS; i++) {
        (void)o->cockpit_read(hal.ctx, &ck);
        UT_EQ(ck.rotor_brake, true);
    }
    UT_EQ(hal_sitl_fault_count(&io.drv, BP_FLT_DIN_RBRK), 0u);
    io.hw.din = BP_DIN_RBRK_OFF;
    (void)o->cockpit_read(hal.ctx, &ck);
    UT_EQ(ck.rotor_brake, false);
    /* both contacts for BP_DIN_RBRK_BAD_READS reads: reported once with the contacts, held */
    io.hw.din = BP_DIN_RBRK_OFF | BP_DIN_RBRK_ON;
    for (i = 0u; i < 3u * BP_DIN_RBRK_BAD_READS; i++) {
        (void)o->cockpit_read(hal.ctx, &ck);
        UT_EQ(ck.rotor_brake, false);
    }
    UT_EQ(hal_sitl_fault_count(&io.drv, BP_FLT_DIN_RBRK), 1u);
    UT_EQ(io.drv.log[(io.drv.log_head + BP_FLT_LOG - 1u) % BP_FLT_LOG].detail, BP_DIN_RBRK_OFF | BP_DIN_RBRK_ON);
}

void suite_buses(void);
void suite_buses(void)
{
    static const ut_case_t cases[] = {
        { "buses: CRC check values (CRC-8/15/16/32)", t_crc_check_values },
        { "buses: ARINC 429 BNR word, parity, label catalogue", t_a429_bnr },
        { "buses: ARINC 429 BCD, discrete and GNSS fine fields", t_a429_bcd_fields },
        { "buses: CAN bit stuffing, frame length, error detection", t_can_stuffing },
        { "buses: ARINC 825 identifiers and message catalogue", t_arinc825 },
        { "buses: end-to-end CRC and counter", t_e2e },
        { "buses: HDLC byte stuffing and FCS-32", t_hdlc },
        { "buses: SPI IMU burst and magnetometer frames", t_spi_imu_mag },
        { "buses: SPI analogue-input frame", t_spi_adc },
        { "buses: I2C power monitor, temperature sensor, FRAM", t_i2c_devices },
        { "buses: worst-case load of every bus within 50 %", t_bus_load },
        { "buses: SITL HAL argument checks and BIT failures recorded", t_sitl_argument_faults },
        { "buses: SITL engine switch, both contacts closed held and reported after a persistence", t_sitl_engine_switch },
        { "buses: SITL rotor brake lever, invalid codes held and reported after a persistence", t_sitl_rotor_brake_lever },
    };
    (void)ut_run("Avionics bus drivers", cases, UT_COUNT(cases));
}
