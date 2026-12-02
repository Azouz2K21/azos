/**
 * @file fcs_ser.c
 * @brief Byte-wise serialisation of wire and NVM data. See fcs_ser.h.
 */
#include "fcs_ser.h"

#include "azos/azos.h"

/** Bit-pattern view of a single-precision value. */
typedef union {
    azos_f32 f; /**< Value. */
    azos_u32 u; /**< Its IEEE-754 bits. */
} fcs_f32_bits_t;

/**
 * @brief Start writing into a buffer.
 *
 * @llr LLR-FCS-SER-001 fcs_wr_init shall set the writer on the buffer with its size, no byte
 *      written and no overflow.
 * @trace HLR-FCS-210, HLR-FCS-214
 */
void fcs_wr_init(fcs_wr_t *w, azos_u8 *b, azos_u16 cap)
{
    w->b = b;
    w->cap = (b != NULL) ? cap : 0u;
    w->n = 0u;
    w->ovf = AZOS_FALSE;
}

/**
 * @brief Whether size more bytes fit; marks the overflow otherwise.
 *
 * @llr LLR-FCS-SER-002 room shall return true when size more bytes fit in the writer's buffer
 *      and otherwise set its overflow flag and return false.
 * @trace HLR-FCS-210, HLR-FCS-214
 */
static azos_bool room(fcs_wr_t *w, azos_u16 size)
{
    azos_bool ok = ((azos_u32)w->n + (azos_u32)size) <= (azos_u32)w->cap;
    if (!ok) {
        w->ovf = AZOS_TRUE;
    }
    return ok;
}

/**
 * @brief Write one byte.
 *
 * @llr LLR-FCS-SER-003 fcs_wr_u8 shall write the byte after the bytes already written, when it
 *      fits (LLR-FCS-SER-002).
 * @trace HLR-FCS-210, HLR-FCS-214
 */
void fcs_wr_u8(fcs_wr_t *w, azos_u8 v)
{
    if (room(w, (azos_u16)sizeof(azos_u8))) {
        w->b[w->n] = v;
        w->n = (azos_u16)(w->n + sizeof(azos_u8));
    }
}

/**
 * @brief Write a 16-bit value, little-endian.
 *
 * @llr LLR-FCS-SER-011 fcs_wr_u16 shall write the value little-endian (least significant byte
 *      first) after the bytes already written, when it fits (LLR-FCS-SER-002).
 * @trace HLR-FCS-210, HLR-FCS-214
 */
void fcs_wr_u16(fcs_wr_t *w, azos_u16 v)
{
    if (room(w, (azos_u16)sizeof(azos_u16))) {
        azos_store_le16(&w->b[w->n], v);
        w->n = (azos_u16)(w->n + sizeof(azos_u16));
    }
}

/**
 * @brief Write a 32-bit value, little-endian.
 *
 * @llr LLR-FCS-SER-012 fcs_wr_u32 shall write the value little-endian (least significant byte
 *      first) after the bytes already written, when it fits (LLR-FCS-SER-002).
 * @trace HLR-FCS-210, HLR-FCS-214
 */
void fcs_wr_u32(fcs_wr_t *w, azos_u32 v)
{
    if (room(w, (azos_u16)sizeof(azos_u32))) {
        azos_store_le32(&w->b[w->n], v);
        w->n = (azos_u16)(w->n + sizeof(azos_u32));
    }
}

/**
 * @brief Write a signed 32-bit value, little-endian two's complement.
 *
 * @llr LLR-FCS-SER-250 fcs_wr_s32 shall write the two's-complement pattern of the value as
 *      fcs_wr_u32.
 * @trace HLR-FCS-210, HLR-FCS-250
 */
void fcs_wr_s32(fcs_wr_t *w, azos_s32 v)
{
    fcs_wr_u32(w, (azos_u32)v);
}

/**
 * @brief Write the IEEE-754 bits of a single-precision value, little-endian.
 *
 * @llr LLR-FCS-SER-004 fcs_wr_f32 shall write the IEEE-754 bits of the value as fcs_wr_u32.
 * @trace HLR-FCS-210
 */
void fcs_wr_f32(fcs_wr_t *w, azos_f32 v)
{
    fcs_f32_bits_t x;
    x.f = v;
    fcs_wr_u32(w, x.u);
}

/**
 * @brief Write an array of single-precision values.
 *
 * @llr LLR-FCS-SER-013 fcs_wr_f32s shall write the count values in order with fcs_wr_f32.
 * @trace HLR-FCS-210
 */
void fcs_wr_f32s(fcs_wr_t *w, const azos_f32 *v, azos_u16 count)
{
    azos_u16 i;
    for (i = 0u; i < count; i++) {
        fcs_wr_f32(w, v[i]);
    }
}

/**
 * @brief Append the CRC-32 of the bytes written.
 *
 * @llr LLR-FCS-SER-005 fcs_wr_crc shall write azos_crc32 from 0 over every byte written so far,
 *      as fcs_wr_u32.
 * @trace HLR-FCS-210, HLR-FCS-214
 */
void fcs_wr_crc(fcs_wr_t *w)
{
    azos_u32 crc = (w->n > 0u) ? azos_crc32(0u, w->b, (azos_size)w->n) : 0u;
    fcs_wr_u32(w, crc);
}

/**
 * @brief Start reading a buffer.
 *
 * @llr LLR-FCS-SER-006 fcs_rd_init shall set the reader on the buffer with its length, no byte
 *      read and no overflow.
 * @trace HLR-FCS-210, HLR-FCS-214
 */
void fcs_rd_init(fcs_rd_t *r, const azos_u8 *b, azos_u16 len)
{
    r->b = b;
    r->len = (b != NULL) ? len : 0u;
    r->n = 0u;
    r->ovf = AZOS_FALSE;
}

/**
 * @brief Whether size more bytes can be read; marks the overflow otherwise.
 *
 * @llr LLR-FCS-SER-007 avail shall return true when size more bytes remain in the reader's
 *      buffer and otherwise set its overflow flag and return false.
 * @trace HLR-FCS-210, HLR-FCS-214
 */
static azos_bool avail(fcs_rd_t *r, azos_u16 size)
{
    azos_bool ok = ((azos_u32)r->n + (azos_u32)size) <= (azos_u32)r->len;
    if (!ok) {
        r->ovf = AZOS_TRUE;
    }
    return ok;
}

/**
 * @brief Read one byte.
 *
 * @llr LLR-FCS-SER-008 fcs_rd_u8 shall return the byte after the bytes already read, or 0 when
 *      it is not available (LLR-FCS-SER-007).
 * @trace HLR-FCS-210, HLR-FCS-214
 */
azos_u8 fcs_rd_u8(fcs_rd_t *r)
{
    azos_u8 v = 0u;
    if (avail(r, (azos_u16)sizeof(azos_u8))) {
        v = r->b[r->n];
        r->n = (azos_u16)(r->n + sizeof(azos_u8));
    }
    return v;
}

/**
 * @brief Read a 16-bit value, little-endian.
 *
 * @llr LLR-FCS-SER-014 fcs_rd_u16 shall return the little-endian 16-bit value after the bytes
 *      already read, or 0 when it is not available (LLR-FCS-SER-007).
 * @trace HLR-FCS-210, HLR-FCS-214
 */
azos_u16 fcs_rd_u16(fcs_rd_t *r)
{
    azos_u16 v = 0u;
    if (avail(r, (azos_u16)sizeof(azos_u16))) {
        v = azos_load_le16(&r->b[r->n]);
        r->n = (azos_u16)(r->n + sizeof(azos_u16));
    }
    return v;
}

/**
 * @brief Read a 32-bit value, little-endian.
 *
 * @llr LLR-FCS-SER-015 fcs_rd_u32 shall return the little-endian 32-bit value after the bytes
 *      already read, or 0 when it is not available (LLR-FCS-SER-007).
 * @trace HLR-FCS-210, HLR-FCS-214
 */
azos_u32 fcs_rd_u32(fcs_rd_t *r)
{
    azos_u32 v = 0u;
    if (avail(r, (azos_u16)sizeof(azos_u32))) {
        v = azos_load_le32(&r->b[r->n]);
        r->n = (azos_u16)(r->n + sizeof(azos_u32));
    }
    return v;
}

/**
 * @brief Read a signed 32-bit value, little-endian two's complement.
 *
 * @llr LLR-FCS-SER-251 fcs_rd_s32 shall return the signed value whose two's-complement pattern
 *      is fcs_rd_u32.
 * @trace HLR-FCS-210, HLR-FCS-250
 */
azos_s32 fcs_rd_s32(fcs_rd_t *r)
{
    azos_u32 u = fcs_rd_u32(r);
    azos_s32 s;
    if (u <= (azos_u32)AZOS_S32_MAX) {
        s = (azos_s32)u;
    } else {
        s = -(azos_s32)(~u) - 1;
    }
    return s;
}

/**
 * @brief Read a single-precision value.
 *
 * @llr LLR-FCS-SER-009 fcs_rd_f32 shall return the value whose IEEE-754 bits fcs_rd_u32 reads.
 * @trace HLR-FCS-210
 */
azos_f32 fcs_rd_f32(fcs_rd_t *r)
{
    fcs_f32_bits_t x;
    x.u = fcs_rd_u32(r);
    return x.f;
}

/**
 * @brief Read an array of single-precision values.
 *
 * @llr LLR-FCS-SER-016 fcs_rd_f32s shall read count values in order with fcs_rd_f32.
 * @trace HLR-FCS-210
 */
void fcs_rd_f32s(fcs_rd_t *r, azos_f32 *v, azos_u16 count)
{
    azos_u16 i;
    for (i = 0u; i < count; i++) {
        v[i] = fcs_rd_f32(r);
    }
}

/**
 * @brief Check the CRC-32 trailer of a serialised block.
 *
 * @llr LLR-FCS-SER-010 fcs_crc_ok shall return true when the block is longer than its 4-byte
 *      trailer and the trailer, little-endian, equals azos_crc32 from 0 over the bytes before it.
 * @trace HLR-FCS-211, HLR-FCS-214
 */
azos_bool fcs_crc_ok(const azos_u8 *b, azos_u16 len)
{
    azos_bool ok = AZOS_FALSE;
    if ((b != NULL) && (len > (azos_u16)sizeof(azos_u32))) {
        azos_u16 body = (azos_u16)(len - sizeof(azos_u32));
        ok = azos_load_le32(&b[body]) == azos_crc32(0u, b, (azos_size)body);
    }
    return ok;
}
