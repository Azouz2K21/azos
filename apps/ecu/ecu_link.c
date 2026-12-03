/**
 * @file ecu_link.c
 * @brief Frames of the engine control units. See ecu_link.h.
 */
#include <stddef.h>

#include "ecu_link.h"

/**
 * @brief CRC-8 of a byte string, continued from a start value.
 *
 * @llr LLR-ECU-LNK-001 ecu_crc8 shall return the CRC-8 of the bytes with the polynomial
 *      ECU_CRC_POLY, most significant bit first, from the start value given, without reflection
 *      and without final inversion (the start value for no bytes).
 * @trace HLR-ECU-005, HLR-ECU-014
 */
azos_u8 ecu_crc8(azos_u8 start, const azos_u8 *data, azos_u32 len)
{
    azos_u32 crc = (azos_u32)start;
    azos_u32 i;
    azos_u32 k;
    for (i = 0u; i < len; i++) {
        crc ^= (azos_u32)data[i];
        for (k = 0u; k < ECU_BYTE_BITS; k++) {
            crc = ((crc & ECU_CRC_TOP) != 0u) ? (((crc << 1u) ^ ECU_CRC_POLY) & ECU_BYTE_MASK)
                                              : ((crc << 1u) & ECU_BYTE_MASK);
        }
    }
    return (azos_u8)crc;
}

/**
 * @brief End-to-end CRC of an engine bus payload.
 *
 * @llr LLR-ECU-LNK-002 ecu_e2e_crc shall return the CRC-8/SAE-J1850 (ecu_crc8 from ECU_CRC_INIT,
 *      then XOR ECU_CRC_XOROUT) of the data ID, low byte first, followed by the payload bytes from
 *      ECU_E2E_CTR_BYTE to the end; 0 for a payload shorter than ECU_E2E_DATA_BYTE.
 * @trace HLR-ECU-005, HLR-ECU-015
 */
azos_u8 ecu_e2e_crc(azos_u16 data_id, const azos_u8 *p, azos_u8 len)
{
    azos_u8 crc = 0u;
    if ((p != NULL) && ((azos_u32)len >= ECU_E2E_DATA_BYTE)) {
        azos_u8 id[ECU_E2E_ID_BYTES];
        azos_u8 reg;
        id[0] = (azos_u8)((azos_u32)data_id & ECU_BYTE_MASK);
        id[1] = (azos_u8)(((azos_u32)data_id >> ECU_BYTE_BITS) & ECU_BYTE_MASK);
        reg = ecu_crc8((azos_u8)ECU_CRC_INIT, id, ECU_E2E_ID_BYTES);
        reg = ecu_crc8(reg, &p[ECU_E2E_CTR_BYTE], (azos_u32)len - ECU_E2E_CTR_BYTE);
        crc = (azos_u8)((azos_u32)reg ^ ECU_CRC_XOROUT);
    }
    return crc;
}

/**
 * @brief End-to-end data ID of a message instance on a lane's bus.
 *
 * @llr LLR-ECU-LNK-003 ecu_data_id shall return the data object code (DOC + instance) OR the lane
 *      shifted left by ECU_E2E_ID_RCI_SHIFT.
 * @trace HLR-ECU-005, HLR-ECU-015
 */
azos_u16 ecu_data_id(azos_u16 doc, azos_u8 lane)
{
    return (azos_u16)((azos_u32)doc | ((azos_u32)lane << ECU_E2E_ID_RCI_SHIFT));
}

/**
 * @brief 29-bit CAN identifier of a message instance on a lane's bus.
 *
 * @llr LLR-ECU-LNK-004 ecu_can_id shall return the sender's base plus the data object code
 *      (DOC + instance) shifted left by ECU_A825_DOC_SHIFT plus the lane.
 * @trace HLR-ECU-005, HLR-ECU-015
 */
azos_u32 ecu_can_id(azos_u32 base, azos_u16 doc, azos_u8 lane)
{
    return base + ((azos_u32)doc << ECU_A825_DOC_SHIFT) + (azos_u32)lane;
}

/**
 * @brief Check the end-to-end protection of a received payload.
 *
 * @llr LLR-ECU-LNK-005 ecu_e2e_check shall return ECU_E2E_BAD_CRC for a length other than
 *      ECU_CAN_BYTES, an alive counter above ECU_E2E_COUNTER_MAX or a CRC (LLR-ECU-LNK-002) that
 *      does not match; otherwise ECU_E2E_INITIAL when no payload was accepted before,
 *      ECU_E2E_REPEATED when the counter equals the last accepted one, ECU_E2E_OK when it moved by
 *      1 to ECU_E2E_MAX_DELTA (modulo ECU_E2E_COUNTER_MOD) and ECU_E2E_BAD_SEQ otherwise.
 * @trace HLR-ECU-005
 */
ecu_e2e_t ecu_e2e_check(azos_u16 data_id, const azos_u8 *p, azos_u8 len, azos_bool synced, azos_u8 last)
{
    ecu_e2e_t st = ECU_E2E_BAD_CRC;
    if ((p != NULL) && ((azos_u32)len == ECU_CAN_BYTES)) {
        azos_u32 ctr = (azos_u32)p[ECU_E2E_CTR_BYTE] & ECU_NIBBLE_MASK;
        if ((ctr <= ECU_E2E_COUNTER_MAX) && (p[ECU_E2E_CRC_BYTE] == ecu_e2e_crc(data_id, p, len))) {
            azos_u32 d = (ctr + ECU_E2E_COUNTER_MOD - (azos_u32)last) % ECU_E2E_COUNTER_MOD;
            if (!synced) {
                st = ECU_E2E_INITIAL;
            } else if (d == 0u) {
                st = ECU_E2E_REPEATED;
            } else if (d <= ECU_E2E_MAX_DELTA) {
                st = ECU_E2E_OK;
            } else {
                st = ECU_E2E_BAD_SEQ;
            }
        }
    }
    return st;
}

/**
 * @brief Protect a payload to send: counter and CRC.
 *
 * @llr LLR-ECU-LNK-006 ecu_e2e_protect shall write the counter (0 when above ECU_E2E_COUNTER_MAX)
 *      into the low nibble of the counter byte, keeping its flags, then the CRC of LLR-ECU-LNK-002
 *      into the CRC byte, and advance the counter, from ECU_E2E_COUNTER_MAX back to 0.
 * @trace HLR-ECU-015
 */
void ecu_e2e_protect(azos_u16 data_id, azos_u8 *ctr, azos_u8 p[ECU_CAN_BYTES])
{
    if (*ctr > (azos_u8)ECU_E2E_COUNTER_MAX) {
        *ctr = 0u;
    }
    p[ECU_E2E_CTR_BYTE] = (azos_u8)(((azos_u32)p[ECU_E2E_CTR_BYTE] & ECU_E2E_FLAGS_MASK) | (azos_u32)*ctr);
    p[ECU_E2E_CRC_BYTE] = ecu_e2e_crc(data_id, p, (azos_u8)ECU_CAN_BYTES);
    *ctr = (*ctr >= (azos_u8)ECU_E2E_COUNTER_MAX) ? 0u : (azos_u8)(*ctr + 1u);
}

/**
 * @brief Write one byte.
 *
 * @llr LLR-ECU-LNK-007 ecu_put_u8 shall write the byte at the writer's position and advance it.
 * @trace HLR-ECU-014, HLR-ECU-015
 */
void ecu_put_u8(ecu_wr_t *w, azos_u8 v)
{
    w->b[w->n] = v;
    w->n++;
}

/**
 * @brief Write a 16-bit value, most significant byte first.
 *
 * @llr LLR-ECU-LNK-008 ecu_put_u16 shall write the high byte, then the low byte (LLR-ECU-LNK-007).
 * @trace HLR-ECU-014, HLR-ECU-015
 */
void ecu_put_u16(ecu_wr_t *w, azos_u16 v)
{
    ecu_put_u8(w, (azos_u8)(((azos_u32)v >> ECU_BYTE_BITS) & ECU_BYTE_MASK));
    ecu_put_u8(w, (azos_u8)((azos_u32)v & ECU_BYTE_MASK));
}

/**
 * @brief Read one byte.
 *
 * @llr LLR-ECU-LNK-009 ecu_get_u8 shall return the byte at the reader's position and advance it.
 * @trace HLR-ECU-005, HLR-ECU-014
 */
azos_u8 ecu_get_u8(ecu_rd_t *r)
{
    azos_u8 v = r->b[r->n];
    r->n++;
    return v;
}

/**
 * @brief Read a 16-bit value, most significant byte first.
 *
 * @llr LLR-ECU-LNK-010 ecu_get_u16 shall return the next two bytes as high and low byte.
 * @trace HLR-ECU-005, HLR-ECU-014
 */
azos_u16 ecu_get_u16(ecu_rd_t *r)
{
    azos_u32 hi = (azos_u32)ecu_get_u8(r);
    azos_u32 lo = (azos_u32)ecu_get_u8(r);
    return (azos_u16)((hi << ECU_BYTE_BITS) | lo);
}

/**
 * @brief Unsigned 16-bit code of a value.
 *
 * @llr LLR-ECU-LNK-011 ecu_code_u shall return the value divided by the LSB, rounded to the nearest
 *      count and limited to 0..ECU_U16_MAX.
 * @trace HLR-ECU-014, HLR-ECU-015
 */
azos_u16 ecu_code_u(azos_f32 v, azos_f32 lsb)
{
    azos_f32 c = ecu_clamp((v / lsb) + ECU_ROUND, 0.0f, (azos_f32)ECU_U16_MAX);
    return (azos_u16)c;
}

/**
 * @brief Two's complement 16-bit code of a value.
 *
 * @llr LLR-ECU-LNK-012 ecu_code_s shall return the value divided by the LSB, rounded to the nearest
 *      count and limited to -ECU_S16_MAX..ECU_S16_MAX, as a two's complement 16-bit code.
 * @trace HLR-ECU-014, HLR-ECU-015
 */
azos_u16 ecu_code_s(azos_f32 v, azos_f32 lsb)
{
    azos_f32 c = ecu_clamp(v / lsb, -(azos_f32)ECU_S16_MAX, (azos_f32)ECU_S16_MAX);
    azos_s32 n = (c >= 0.0f) ? (azos_s32)(c + ECU_ROUND) : -(azos_s32)(ECU_ROUND - c);
    return (azos_u16)(azos_s16)n;
}

/**
 * @brief Value of a two's complement 16-bit code.
 *
 * @llr LLR-ECU-LNK-013 ecu_value_s shall return the code read as a two's complement 16-bit number
 *      times the LSB.
 * @trace HLR-ECU-005, HLR-ECU-014
 */
azos_f32 ecu_value_s(azos_u16 code, azos_f32 lsb)
{
    return (azos_f32)(azos_s16)code * lsb;
}

/**
 * @brief Fields of a supervision payload.
 *
 * @llr LLR-ECU-LNK-014 ecu_sup_decode shall give the flags (high nibble of the counter byte), the
 *      collective (field 0, unsigned, ECU_SCALE_FRAC), the NR reference (field 1, unsigned,
 *      ECU_SCALE_PCT) and the selection word (field 2).
 * @trace HLR-ECU-005
 */
void ecu_sup_decode(const azos_u8 p[ECU_CAN_BYTES], ecu_sup_frame_t *s)
{
    ecu_rd_t r;
    r.b = p;
    r.n = ECU_E2E_DATA_BYTE;
    s->flags = (azos_u8)((azos_u32)p[ECU_E2E_CTR_BYTE] & ECU_E2E_FLAGS_MASK);
    s->coll = (azos_f32)ecu_get_u16(&r) * ECU_SCALE_FRAC;
    s->nr_ref = (azos_f32)ecu_get_u16(&r) * ECU_SCALE_PCT;
    s->sel = ecu_get_u16(&r);
}

/**
 * @brief Code of a reading for a link frame: the value, or the "not usable" code.
 *
 * @llr LLR-ECU-LNK-015 sens_code shall return ECU_U16_NONE for an unusable unsigned reading and
 *      ECU_S16_NONE for an unusable signed one; otherwise the code of LLR-ECU-LNK-011 or 012.
 * @trace HLR-ECU-012, HLR-ECU-014
 */
static azos_u16 sens_code(azos_f32 v, azos_bool ok, azos_f32 lsb, azos_bool sgn)
{
    azos_u16 c;
    if (!ok) {
        c = sgn ? (azos_u16)ECU_S16_NONE : (azos_u16)ECU_U16_NONE;
    } else if (sgn) {
        c = ecu_code_s(v, lsb);
    } else {
        c = ecu_code_u(v, lsb);
        if ((azos_u32)c == ECU_U16_NONE) {
            c = (azos_u16)(ECU_U16_NONE - 1u);
        }
    }
    return c;
}

/** LSBs and signs of the readings in a cross-channel frame, in ECU_S_* order. */
static const azos_f32 k_sens_lsb[ECU_SENS] = { ECU_SCALE_PCT, ECU_SCALE_PCT, ECU_SCALE_TEMP, ECU_SCALE_PCT,
                                               ECU_SCALE_FRAC };
static const azos_bool k_sens_sgn[ECU_SENS] = { AZOS_FALSE, AZOS_FALSE, AZOS_TRUE, AZOS_TRUE, AZOS_FALSE };

/**
 * @brief Serialise a cross-channel frame.
 *
 * @llr LLR-ECU-LNK-016 ecu_xch_encode shall write, in the order of docs/icd/engine-bus.md
 *      section 2: the sync byte ECU_SYNC_XCH, the sequence number, the flags, the engine state,
 *      the abort reason and the relights (one nibble each), the fuel demand (ECU_SCALE_FRAC), the
 *      governor integrator (ECU_SCALE_GOV, signed), the N2 reference (ECU_SCALE_PCT), the five
 *      readings (LLR-ECU-LNK-015), the start timer, the reversion byte, and the CRC-8 from ECU_CRC_INIT
 *      of the bytes before it.
 * @trace HLR-ECU-014
 */
void ecu_xch_encode(const ecu_xch_t *x, azos_u8 out[ECU_XCH_BYTES])
{
    ecu_wr_t w;
    azos_u32 s;
    w.b = out;
    w.n = 0u;
    ecu_put_u8(&w, (azos_u8)ECU_SYNC_XCH);
    ecu_put_u8(&w, x->seq);
    ecu_put_u8(&w, x->flags);
    ecu_put_u8(&w, x->state);
    ecu_put_u8(&w, (azos_u8)(((azos_u32)x->abort_reason & ECU_NIBBLE_MASK) |
                             (((azos_u32)x->relights & ECU_NIBBLE_MASK) << ECU_NIBBLE_BITS)));
    ecu_put_u16(&w, ecu_code_u(x->wf, ECU_SCALE_FRAC));
    ecu_put_u16(&w, ecu_code_s(x->gov_int, ECU_SCALE_GOV));
    ecu_put_u16(&w, ecu_code_u(x->nr_ref, ECU_SCALE_PCT));
    for (s = 0u; s < (azos_u32)ECU_SENS; s++) {
        ecu_put_u16(&w, sens_code(x->sens[s], x->sens_ok[s], k_sens_lsb[s], k_sens_sgn[s]));
    }
    ecu_put_u8(&w, x->start_s);
    ecu_put_u8(&w, x->rev);
    out[w.n] = ecu_crc8((azos_u8)ECU_CRC_INIT, out, w.n);
}

/**
 * @brief Check and read a cross-channel frame.
 *
 * @llr LLR-ECU-LNK-017 ecu_xch_decode shall return false, leaving the output as it is, when the
 *      sync byte is not ECU_SYNC_XCH or the CRC-8 of the bytes before the last does not match the
 *      last; otherwise it shall give every field of LLR-ECU-LNK-016, a reading coded as "not
 *      usable" giving 0 and not usable, and return true.
 * @trace HLR-ECU-014
 */
azos_bool ecu_xch_decode(const azos_u8 in[ECU_XCH_BYTES], ecu_xch_t *x)
{
    azos_u32 last = ECU_XCH_BYTES - 1u;
    azos_bool ok = (in[0] == (azos_u8)ECU_SYNC_XCH) && (ecu_crc8((azos_u8)ECU_CRC_INIT, in, last) == in[last]);
    if (ok) {
        ecu_rd_t r;
        azos_u32 s;
        azos_u8 b;
        r.b = in;
        r.n = 1u;
        x->seq = ecu_get_u8(&r);
        x->flags = ecu_get_u8(&r);
        x->state = ecu_get_u8(&r);
        b = ecu_get_u8(&r);
        x->abort_reason = (azos_u8)((azos_u32)b & ECU_NIBBLE_MASK);
        x->relights = (azos_u8)(((azos_u32)b >> ECU_NIBBLE_BITS) & ECU_NIBBLE_MASK);
        x->wf = (azos_f32)ecu_get_u16(&r) * ECU_SCALE_FRAC;
        x->gov_int = ecu_value_s(ecu_get_u16(&r), ECU_SCALE_GOV);
        x->nr_ref = (azos_f32)ecu_get_u16(&r) * ECU_SCALE_PCT;
        for (s = 0u; s < (azos_u32)ECU_SENS; s++) {
            azos_u16 c = ecu_get_u16(&r);
            azos_u32 none = k_sens_sgn[s] ? ECU_S16_NONE : ECU_U16_NONE;
            x->sens_ok[s] = ((azos_u32)c != none);
            if (!x->sens_ok[s]) {
                x->sens[s] = 0.0f;
            } else if (k_sens_sgn[s]) {
                x->sens[s] = ecu_value_s(c, k_sens_lsb[s]);
            } else {
                x->sens[s] = (azos_f32)c * k_sens_lsb[s];
            }
        }
        x->start_s = ecu_get_u8(&r);
        x->rev = ecu_get_u8(&r);
    }
    return ok;
}

/**
 * @brief Serialise a cross-engine frame.
 *
 * @llr LLR-ECU-LNK-018 ecu_xeng_encode shall write, in the order of docs/icd/engine-bus.md
 *      section 3: the sync byte ECU_SYNC_XENG, the sequence number, the flags, the engine state,
 *      N1 (ECU_SCALE_PCT), torque (ECU_SCALE_PCT, signed), N2 (ECU_SCALE_PCT), the engine number
 *      and the CRC-8 from ECU_CRC_INIT of the bytes before it.
 * @trace HLR-ECU-010
 */
void ecu_xeng_encode(const ecu_xeng_t *x, azos_u8 out[ECU_XENG_BYTES])
{
    ecu_wr_t w;
    w.b = out;
    w.n = 0u;
    ecu_put_u8(&w, (azos_u8)ECU_SYNC_XENG);
    ecu_put_u8(&w, x->seq);
    ecu_put_u8(&w, x->flags);
    ecu_put_u8(&w, x->state);
    ecu_put_u16(&w, ecu_code_u(x->n1, ECU_SCALE_PCT));
    ecu_put_u16(&w, ecu_code_s(x->tq, ECU_SCALE_PCT));
    ecu_put_u16(&w, ecu_code_u(x->n2, ECU_SCALE_PCT));
    ecu_put_u8(&w, x->eng);
    out[w.n] = ecu_crc8((azos_u8)ECU_CRC_INIT, out, w.n);
}

/**
 * @brief Check and read a cross-engine frame.
 *
 * @llr LLR-ECU-LNK-019 ecu_xeng_decode shall return false, leaving the output as it is, when the
 *      sync byte is not ECU_SYNC_XENG or the CRC-8 does not match; otherwise it shall give every
 *      field of LLR-ECU-LNK-018 and return true.
 * @trace HLR-ECU-010
 */
azos_bool ecu_xeng_decode(const azos_u8 in[ECU_XENG_BYTES], ecu_xeng_t *x)
{
    azos_u32 last = ECU_XENG_BYTES - 1u;
    azos_bool ok = (in[0] == (azos_u8)ECU_SYNC_XENG) && (ecu_crc8((azos_u8)ECU_CRC_INIT, in, last) == in[last]);
    if (ok) {
        ecu_rd_t r;
        r.b = in;
        r.n = 1u;
        x->seq = ecu_get_u8(&r);
        x->flags = ecu_get_u8(&r);
        x->state = ecu_get_u8(&r);
        x->n1 = (azos_f32)ecu_get_u16(&r) * ECU_SCALE_PCT;
        x->tq = ecu_value_s(ecu_get_u16(&r), ECU_SCALE_PCT);
        x->n2 = (azos_f32)ecu_get_u16(&r) * ECU_SCALE_PCT;
        x->eng = ecu_get_u8(&r);
    }
    return ok;
}
