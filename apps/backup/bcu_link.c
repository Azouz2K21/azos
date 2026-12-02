/**
 * @file bcu_link.c
 * @brief Frames of the backup link. See bcu_link.h.
 */
#include "bcu_link.h"

/**
 * @brief CRC-8 of a byte string.
 *
 * @llr LLR-BCU-LNK-001 bcu_crc8 shall return the CRC-8 of the bytes with the polynomial
 *      BCU_CRC_POLY, most significant bit first, start value BCU_CRC_INIT, no reflection and no
 *      final inversion (0xFF for no bytes).
 * @trace HLR-BCU-006
 */
azos_u8 bcu_crc8(const azos_u8 *data, azos_u32 len)
{
    azos_u32 crc = BCU_CRC_INIT;
    azos_u32 i;
    azos_u32 k;
    for (i = 0u; i < len; i++) {
        crc ^= (azos_u32)data[i];
        for (k = 0u; k < BCU_BYTE_BITS; k++) {
            if ((crc & BCU_CRC_TOP) != 0u) {
                crc = ((crc << 1u) ^ BCU_CRC_POLY) & BCU_BYTE_MASK;
            } else {
                crc = (crc << 1u) & BCU_BYTE_MASK;
            }
        }
    }
    return (azos_u8)crc;
}

/**
 * @brief Write a 16-bit value, most significant byte first.
 *
 * @llr LLR-BCU-LNK-002 put_s16 shall write the two's complement value as two bytes, the most
 *      significant first.
 * @trace HLR-BCU-006
 */
static void put_s16(azos_u8 *out, azos_s16 v)
{
    azos_u32 u = (azos_u32)(azos_u16)v;
    out[0] = (azos_u8)((u >> BCU_BYTE_BITS) & BCU_BYTE_MASK);
    out[1] = (azos_u8)(u & BCU_BYTE_MASK);
}

/**
 * @brief Read a 16-bit value written by put_s16.
 *
 * @llr LLR-BCU-LNK-003 get_s16 shall return the two's complement value of two bytes, the most
 *      significant first.
 * @trace HLR-BCU-006
 */
static azos_s16 get_s16(const azos_u8 *in)
{
    azos_u32 u = ((azos_u32)in[0] << BCU_BYTE_BITS) | (azos_u32)in[1];
    return (azos_s16)(azos_u16)u;
}

/**
 * @brief Serialise a command frame.
 *
 * @llr LLR-BCU-LNK-004 bcu_link_cmd_encode shall write the sync byte BCU_SYNC_CMD, the sequence
 *      number, the flags, the four positions (LLR-BCU-LNK-002) and the CRC-8 of the bytes before
 *      it, at the offsets BCU_CMD_O_*.
 * @trace HLR-BCU-006
 */
void bcu_link_cmd_encode(const bcu_cmd_frame_t *c, azos_u8 out[BCU_CMD_BYTES])
{
    azos_u32 a;
    out[0] = (azos_u8)BCU_SYNC_CMD;
    out[BCU_CMD_O_SEQ] = c->seq;
    out[BCU_CMD_O_FLAGS] = c->flags;
    for (a = 0u; a < BCU_LINK_ACTS; a++) {
        put_s16(&out[BCU_CMD_O_POS + (a + a)], c->pos[a]);
    }
    out[BCU_CMD_O_CRC] = bcu_crc8(out, BCU_CMD_O_CRC);
}

/**
 * @brief Check and read a command frame.
 *
 * @llr LLR-BCU-LNK-005 bcu_link_cmd_decode shall return false, leaving the output as it is, when
 *      the sync byte is not BCU_SYNC_CMD or the CRC-8 does not match; otherwise it shall give the
 *      sequence number, flags and positions and return true.
 * @trace HLR-BCU-006
 */
azos_bool bcu_link_cmd_decode(const azos_u8 in[BCU_CMD_BYTES], bcu_cmd_frame_t *c)
{
    azos_bool ok = (in[0] == (azos_u8)BCU_SYNC_CMD) && (bcu_crc8(in, BCU_CMD_O_CRC) == in[BCU_CMD_O_CRC]);
    if (ok) {
        azos_u32 a;
        c->seq = in[BCU_CMD_O_SEQ];
        c->flags = in[BCU_CMD_O_FLAGS];
        for (a = 0u; a < BCU_LINK_ACTS; a++) {
            c->pos[a] = get_s16(&in[BCU_CMD_O_POS + (a + a)]);
        }
    }
    return ok;
}

/**
 * @brief Serialise a status frame.
 *
 * @llr LLR-BCU-LNK-006 bcu_link_sts_encode shall write the sync byte BCU_SYNC_STS, the identity
 *      actuator x BCU_STS_ID_ACT + channel, the sequence number, the flags, the position
 *      (LLR-BCU-LNK-002) and the CRC-8 of the bytes before it, at the offsets BCU_STS_O_*.
 * @trace HLR-BCU-006
 */
void bcu_link_sts_encode(const bcu_sts_frame_t *s, azos_u8 out[BCU_STS_BYTES])
{
    out[0] = (azos_u8)BCU_SYNC_STS;
    out[BCU_STS_O_ID] = (azos_u8)(((azos_u32)s->act * BCU_STS_ID_ACT) + (azos_u32)s->ch);
    out[BCU_STS_O_SEQ] = s->seq;
    out[BCU_STS_O_FLAGS] = s->flags;
    put_s16(&out[BCU_STS_O_POS], s->pos);
    out[BCU_STS_O_CRC] = bcu_crc8(out, BCU_STS_O_CRC);
}

/**
 * @brief Check and read a status frame.
 *
 * @llr LLR-BCU-LNK-007 bcu_link_sts_decode shall return false, leaving the output as it is, when
 *      the sync byte is not BCU_SYNC_STS, the CRC-8 does not match, or the identity names an
 *      actuator not below BCU_LINK_ACTS or a channel not below BCU_MCE_CH; otherwise it shall
 *      give the actuator, channel, sequence number, flags and position and return true.
 * @trace HLR-BCU-006
 */
azos_bool bcu_link_sts_decode(const azos_u8 in[BCU_STS_BYTES], bcu_sts_frame_t *s)
{
    azos_u32 act = (azos_u32)in[BCU_STS_O_ID] / BCU_STS_ID_ACT;
    azos_u32 ch = (azos_u32)in[BCU_STS_O_ID] % BCU_STS_ID_ACT;
    azos_bool ok = (in[0] == (azos_u8)BCU_SYNC_STS) && (bcu_crc8(in, BCU_STS_O_CRC) == in[BCU_STS_O_CRC]) &&
                   (act < BCU_LINK_ACTS) && (ch < BCU_MCE_CH);
    if (ok) {
        s->act = (azos_u8)act;
        s->ch = (azos_u8)ch;
        s->seq = in[BCU_STS_O_SEQ];
        s->flags = in[BCU_STS_O_FLAGS];
        s->pos = get_s16(&in[BCU_STS_O_POS]);
    }
    return ok;
}
