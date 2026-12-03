/**
 * @file mon_link.c
 * @brief Frames between a lane monitor and its lane's MCE channels. See mon_link.h.
 */
#include "mon_link.h"

/**
 * @brief CRC-8 of a byte string.
 *
 * @llr LLR-MON-LNK-001 mon_crc8 shall return the CRC-8 of the bytes with the polynomial
 *      MON_CRC_POLY, most significant bit first, start value MON_CRC_INIT, no reflection and no
 *      final inversion (MON_CRC_INIT for no bytes).
 * @trace HLR-MON-004
 */
azos_u8 mon_crc8(const azos_u8 *data, azos_u32 len)
{
    azos_u32 crc = MON_CRC_INIT;
    azos_u32 i;
    azos_u32 k;
    for (i = 0u; i < len; i++) {
        crc ^= (azos_u32)data[i];
        for (k = 0u; k < MON_BYTE_BITS; k++) {
            crc = ((crc & MON_CRC_TOP) != 0u) ? (((crc << 1u) ^ MON_CRC_POLY) & MON_BYTE_MASK)
                                              : ((crc << 1u) & MON_BYTE_MASK);
        }
    }
    return (azos_u8)crc;
}

/**
 * @brief Serialise a tap frame.
 *
 * @llr LLR-MON-LNK-002 mon_tap_encode shall write the sync byte MON_SYNC_TAP, the identity
 *      actuator x MON_TAP_ID_ACT + (counter AND MON_TAP_CTR_MASK), the flags, the command as a
 *      two's complement 16-bit value, most significant byte first, and the CRC-8 of the bytes
 *      before it, at the offsets MON_TAP_O_*.
 * @trace HLR-MON-004
 */
void mon_tap_encode(const mon_tap_frame_t *t, azos_u8 out[MON_TAP_BYTES])
{
    azos_u32 u = (azos_u32)(azos_u16)t->cmd;
    out[0] = (azos_u8)MON_SYNC_TAP;
    out[MON_TAP_O_ID] = (azos_u8)(((azos_u32)t->act * MON_TAP_ID_ACT) + ((azos_u32)t->ctr & MON_TAP_CTR_MASK));
    out[MON_TAP_O_FLAGS] = t->flags;
    out[MON_TAP_O_CMD] = (azos_u8)((u >> MON_BYTE_BITS) & MON_BYTE_MASK);
    out[MON_TAP_O_CMD + 1u] = (azos_u8)(u & MON_BYTE_MASK);
    out[MON_TAP_O_CRC] = mon_crc8(out, MON_TAP_O_CRC);
}

/**
 * @brief Check and read a tap frame.
 *
 * @llr LLR-MON-LNK-003 mon_tap_decode shall return false, leaving the output as it is, when the
 *      sync byte is not MON_SYNC_TAP, the CRC-8 does not match or the identity names an actuator
 *      not below MON_LINK_ACTS; otherwise it shall give the actuator, counter, flags and command
 *      and return true.
 * @trace HLR-MON-004
 */
azos_bool mon_tap_decode(const azos_u8 in[MON_TAP_BYTES], mon_tap_frame_t *t)
{
    azos_u32 act = (azos_u32)in[MON_TAP_O_ID] / MON_TAP_ID_ACT;
    azos_bool ok = (in[0] == (azos_u8)MON_SYNC_TAP) && (mon_crc8(in, MON_TAP_O_CRC) == in[MON_TAP_O_CRC]) &&
                   (act < MON_LINK_ACTS);
    if (ok) {
        azos_u32 u = ((azos_u32)in[MON_TAP_O_CMD] << MON_BYTE_BITS) | (azos_u32)in[MON_TAP_O_CMD + 1u];
        t->act = (azos_u8)act;
        t->ctr = (azos_u8)((azos_u32)in[MON_TAP_O_ID] % MON_TAP_ID_ACT);
        t->flags = in[MON_TAP_O_FLAGS];
        t->cmd = (azos_s16)(azos_u16)u;
    }
    return ok;
}

/**
 * @brief Serialise a status frame.
 *
 * @llr LLR-MON-LNK-004 mon_sts_encode shall write the sync byte MON_SYNC_STS, the sequence number,
 *      the flags and the CRC-8 of the bytes before it, at the offsets MON_STS_O_*.
 * @trace HLR-MON-004
 */
void mon_sts_encode(const mon_sts_frame_t *s, azos_u8 out[MON_STS_BYTES])
{
    out[0] = (azos_u8)MON_SYNC_STS;
    out[MON_STS_O_SEQ] = s->seq;
    out[MON_STS_O_FLAGS] = s->flags;
    out[MON_STS_O_CRC] = mon_crc8(out, MON_STS_O_CRC);
}

/**
 * @brief Check and read a status frame.
 *
 * @llr LLR-MON-LNK-005 mon_sts_decode shall return false, leaving the output as it is, when the
 *      sync byte is not MON_SYNC_STS or the CRC-8 does not match; otherwise it shall give the
 *      sequence number and flags and return true.
 * @trace HLR-MON-004
 */
azos_bool mon_sts_decode(const azos_u8 in[MON_STS_BYTES], mon_sts_frame_t *s)
{
    azos_bool ok = (in[0] == (azos_u8)MON_SYNC_STS) && (mon_crc8(in, MON_STS_O_CRC) == in[MON_STS_O_CRC]);
    if (ok) {
        s->seq = in[MON_STS_O_SEQ];
        s->flags = in[MON_STS_O_FLAGS];
    }
    return ok;
}
