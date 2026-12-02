/**
 * @file obst_icd.c
 * @brief Obstacle list serialisation, CRC and check. See obst_icd.h.
 */
#include <stddef.h>
#include <string.h>

#include "crc.h"
#include "obst_icd.h"

/**
 * @brief Write a 32-bit value into a serialised list.
 *
 * @llr LLR-HAL-OBST-001 put_u32 shall write the four bytes of the value at the offset, least
 *      significant first, and return the offset after them.
 * @trace HLR-HAL-069
 */
static azos_u16 put_u32(azos_u8 *b, azos_u16 at, azos_u32 v)
{
    azos_u8 k;
    for (k = 0u; k < BP_U32_BYTES; k++) {
        b[at + k] = (azos_u8)((v >> (BP_BITS_PER_BYTE * k)) & BP_BYTE_MASK);
    }
    return (azos_u16)(at + BP_U32_BYTES);
}

/**
 * @brief Write a float into a serialised list.
 *
 * @llr LLR-HAL-OBST-002 put_f32 shall write the IEEE-754 bit pattern of the float with put_u32
 *      and return the offset after it.
 * @trace HLR-HAL-069
 */
static azos_u16 put_f32(azos_u8 *b, azos_u16 at, azos_f32 f)
{
    azos_u32 u;
    (void)memcpy(&u, &f, sizeof(u));
    return put_u32(b, at, u);
}

/**
 * @brief Read a 32-bit value of a serialised list.
 *
 * @llr LLR-HAL-OBST-003 get_u32 shall return the four bytes at the offset, least significant
 *      first.
 * @trace HLR-HAL-069
 */
static azos_u32 get_u32(const azos_u8 *b, azos_u16 at)
{
    azos_u32 v = 0u;
    azos_u8 k;
    for (k = 0u; k < BP_U32_BYTES; k++) {
        v |= (azos_u32)b[at + k] << (BP_BITS_PER_BYTE * k);
    }
    return v;
}

/**
 * @brief Read a float of a serialised list.
 *
 * @llr LLR-HAL-OBST-004 get_f32 shall return the float whose IEEE-754 bit pattern is get_u32 at
 *      the offset.
 * @trace HLR-HAL-069
 */
static azos_f32 get_f32(const azos_u8 *b, azos_u16 at)
{
    azos_u32 u = get_u32(b, at);
    azos_f32 f;
    (void)memcpy(&f, &u, sizeof(f));
    return f;
}

/**
 * @brief Serialise the header of an obstacle list.
 *
 * @llr LLR-HAL-OBST-005 encode_hdr shall write the upload number (put_u32) and then the obstacle
 *      count byte, BP_OBST_HDR_BYTES in all.
 * @trace HLR-HAL-069
 */
static void encode_hdr(const hal_obstacles_t *o, azos_u8 *b)
{
    (void)put_u32(b, 0u, o->id);
    b[BP_OBST_N_BYTE] = o->n;
}

/**
 * @brief Serialise one obstacle.
 *
 * @llr LLR-HAL-OBST-006 encode_rec shall write the kind byte, then north, east, half length,
 *      half width, heading, bottom and top (put_f32), then the group byte, BP_OBST_REC_BYTES in
 *      all; the pad bytes shall not be written.
 * @trace HLR-HAL-069
 */
static void encode_rec(const hal_obst_t *p, azos_u8 *b)
{
    azos_u16 at = 0u;
    b[at] = p->kind;
    at++;
    at = put_f32(b, at, p->n);
    at = put_f32(b, at, p->e);
    at = put_f32(b, at, p->half_len);
    at = put_f32(b, at, p->half_wid);
    at = put_f32(b, at, p->hdg_deg);
    at = put_f32(b, at, p->bottom);
    at = put_f32(b, at, p->top);
    b[at] = p->group;
}

/**
 * @brief Read one serialised obstacle.
 *
 * @llr LLR-HAL-OBST-007 decode_rec shall give the kind, north, east, half length, half width,
 *      heading, bottom, top and group of the obstacle serialised at the bytes given
 *      (LLR-HAL-OBST-006), with the pad bytes zero.
 * @trace HLR-HAL-069
 */
static void decode_rec(const azos_u8 *b, hal_obst_t *p)
{
    azos_u16 at = 0u;
    (void)memset(p, 0, sizeof(*p));
    p->kind = b[at];
    at++;
    p->n = get_f32(b, at);
    at = (azos_u16)(at + BP_U32_BYTES);
    p->e = get_f32(b, at);
    at = (azos_u16)(at + BP_U32_BYTES);
    p->half_len = get_f32(b, at);
    at = (azos_u16)(at + BP_U32_BYTES);
    p->half_wid = get_f32(b, at);
    at = (azos_u16)(at + BP_U32_BYTES);
    p->hdg_deg = get_f32(b, at);
    at = (azos_u16)(at + BP_U32_BYTES);
    p->bottom = get_f32(b, at);
    at = (azos_u16)(at + BP_U32_BYTES);
    p->top = get_f32(b, at);
    at = (azos_u16)(at + BP_U32_BYTES);
    p->group = b[at];
}

/**
 * @brief Whether a value lies in a closed range (false for NaN).
 *
 * @llr LLR-HAL-OBST-008 in_range shall return true when lo <= x <= hi, and false otherwise,
 *      for a NaN and for an infinite value outside the range.
 * @trace HLR-HAL-069
 */
static azos_bool in_range(azos_f32 x, azos_f32 lo, azos_f32 hi)
{
    return (x >= lo) && (x <= hi);
}

/**
 * @brief Serialised length of an obstacle list.
 *
 * @llr LLR-HAL-OBST-009 obst_icd_len shall return BP_OBST_HDR_BYTES + n x BP_OBST_REC_BYTES +
 *      BP_OBST_CRC_BYTES.
 * @trace HLR-HAL-069
 */
azos_u16 obst_icd_len(azos_u8 n)
{
    return (azos_u16)(BP_OBST_HDR_BYTES + ((azos_u32)n * BP_OBST_REC_BYTES) + BP_OBST_CRC_BYTES);
}

/**
 * @brief Serialise an obstacle list.
 *
 * @llr LLR-HAL-OBST-010 obst_icd_encode shall return 0 and write nothing for a NULL list or
 *      buffer, a count above HAL_OBST_MAX or a buffer shorter than obst_icd_len(count); otherwise
 *      it shall write the header (LLR-HAL-OBST-005), each used obstacle in order
 *      (LLR-HAL-OBST-006) and the list's CRC field as given (put_u32), and return the length.
 * @trace HLR-HAL-068, HLR-HAL-069
 */
azos_u16 obst_icd_encode(const hal_obstacles_t *o, azos_u8 *buf, azos_u16 size)
{
    azos_u16 len = 0u;
    if ((o != NULL) && (buf != NULL) && (o->n <= HAL_OBST_MAX) && (size >= obst_icd_len(o->n))) {
        azos_u16 at = BP_OBST_HDR_BYTES;
        azos_u8 i;
        encode_hdr(o, buf);
        for (i = 0u; i < o->n; i++) {
            encode_rec(&o->obst[i], &buf[at]);
            at = (azos_u16)(at + BP_OBST_REC_BYTES);
        }
        len = put_u32(buf, at, o->crc);
    }
    return len;
}

/**
 * @brief CRC-32 of an obstacle list.
 *
 * @llr LLR-HAL-OBST-011 obst_icd_crc shall return the CRC-32 (hal_crc32_update from 0) of the
 *      serialised header (LLR-HAL-OBST-005) and of each used obstacle, at most HAL_OBST_MAX
 *      (LLR-HAL-OBST-006), in order: the CRC of every serialised byte before the CRC field; 0 for
 *      a NULL list. Pad bytes and unused entries shall not count.
 * @trace HLR-HAL-069
 */
azos_u32 obst_icd_crc(const hal_obstacles_t *o)
{
    azos_u32 c = 0u;
    if (o != NULL) {
        azos_u8 hdr[BP_OBST_HDR_BYTES];
        azos_u8 rec[BP_OBST_REC_BYTES];
        azos_u8 n = (o->n > HAL_OBST_MAX) ? (azos_u8)HAL_OBST_MAX : o->n;
        azos_u8 i;
        encode_hdr(o, hdr);
        c = hal_crc32_update(c, hdr, BP_OBST_HDR_BYTES);
        for (i = 0u; i < n; i++) {
            encode_rec(&o->obst[i], rec);
            c = hal_crc32_update(c, rec, BP_OBST_REC_BYTES);
        }
    }
    return c;
}

/**
 * @brief Check the values of an obstacle list.
 *
 * @llr LLR-HAL-OBST-012 obst_icd_check shall return, checking in this order: OBST_ICD_E_COUNT
 *      for a count above HAL_OBST_MAX (bad = the count); then for each used obstacle in order
 *      (bad = its index): OBST_ICD_E_KIND for a kind not below HAL_OBST_KIND_COUNT,
 *      OBST_ICD_E_POS for a north or east outside -BP_OBST_POS_MAX to BP_OBST_POS_MAX or not
 *      finite, OBST_ICD_E_SIZE for a half length or half width not above 0 or above
 *      BP_OBST_SIZE_MAX, OBST_ICD_E_HDG for a heading not in 0 to below BP_OBST_HDG_MAX, and
 *      OBST_ICD_E_HEIGHT for a bottom below BP_OBST_ALT_MIN, a top above BP_OBST_ALT_MAX or a top
 *      not above the bottom (any of them not finite included); OBST_ICD_OK otherwise (bad = 0).
 *      A NULL list shall give OBST_ICD_E_COUNT; bad may be NULL. The CRC is not checked here.
 * @trace HLR-HAL-069
 */
obst_icd_result_t obst_icd_check(const hal_obstacles_t *o, azos_u8 *bad)
{
    obst_icd_result_t r = OBST_ICD_OK;
    azos_u8 at = 0u;
    if ((o == NULL) || (o->n > HAL_OBST_MAX)) {
        r = OBST_ICD_E_COUNT;
        at = (o != NULL) ? o->n : 0u;
    } else {
        azos_u8 i;
        for (i = 0u; (i < o->n) && (r == OBST_ICD_OK); i++) {
            const hal_obst_t *p = &o->obst[i];
            at = i;
            if (p->kind >= (azos_u8)HAL_OBST_KIND_COUNT) {
                r = OBST_ICD_E_KIND;
            } else if (!in_range(p->n, -BP_OBST_POS_MAX, BP_OBST_POS_MAX) ||
                       !in_range(p->e, -BP_OBST_POS_MAX, BP_OBST_POS_MAX)) {
                r = OBST_ICD_E_POS;
            } else if (!(p->half_len > 0.0f) || !(p->half_len <= BP_OBST_SIZE_MAX) || !(p->half_wid > 0.0f) ||
                       !(p->half_wid <= BP_OBST_SIZE_MAX)) {
                r = OBST_ICD_E_SIZE;
            } else if (!(p->hdg_deg >= 0.0f) || !(p->hdg_deg < BP_OBST_HDG_MAX)) {
                r = OBST_ICD_E_HDG;
            } else if (!(p->bottom >= BP_OBST_ALT_MIN) || !(p->top <= BP_OBST_ALT_MAX) || !(p->top > p->bottom)) {
                r = OBST_ICD_E_HEIGHT;
            } else {
                /* accepted */
            }
        }
        if (r == OBST_ICD_OK) {
            at = 0u;
        }
    }
    if (bad != NULL) {
        *bad = at;
    }
    return r;
}

/**
 * @brief Decode and check a serialised obstacle list.
 *
 * @llr LLR-HAL-OBST-013 obst_icd_decode shall clear the output and return: OBST_ICD_E_LENGTH for
 *      a NULL buffer or output or fewer bytes than the header; OBST_ICD_E_COUNT for a count byte
 *      above HAL_OBST_MAX (bad = the count); OBST_ICD_E_LENGTH for fewer bytes than
 *      obst_icd_len(count); otherwise it shall decode the upload number, the count, each obstacle
 *      (LLR-HAL-OBST-007) and the CRC field, and return OBST_ICD_E_CRC when hal_crc32 of the
 *      bytes before the CRC field differs from it, else the result of obst_icd_check
 *      (LLR-HAL-OBST-012) with its bad index. bad may be NULL.
 * @trace HLR-HAL-068, HLR-HAL-069
 */
obst_icd_result_t obst_icd_decode(const azos_u8 *buf, azos_u16 len, hal_obstacles_t *out, azos_u8 *bad)
{
    obst_icd_result_t r = OBST_ICD_E_LENGTH;
    azos_u8 at = 0u;
    if (out != NULL) {
        (void)memset(out, 0, sizeof(*out));
    }
    if ((buf != NULL) && (out != NULL) && (len >= BP_OBST_HDR_BYTES)) {
        azos_u8 n = buf[BP_OBST_N_BYTE];
        if (n > HAL_OBST_MAX) {
            r = OBST_ICD_E_COUNT;
            at = n;
        } else if (len >= obst_icd_len(n)) {
            azos_u16 pos = BP_OBST_HDR_BYTES;
            azos_u8 i;
            out->id = get_u32(buf, 0u);
            out->n = n;
            for (i = 0u; i < n; i++) {
                decode_rec(&buf[pos], &out->obst[i]);
                pos = (azos_u16)(pos + BP_OBST_REC_BYTES);
            }
            out->crc = get_u32(buf, pos);
            if (hal_crc32(buf, pos) != out->crc) {
                r = OBST_ICD_E_CRC;
            } else {
                r = obst_icd_check(out, &at);
            }
        } else {
            /* fewer bytes than the count announces: OBST_ICD_E_LENGTH */
        }
    }
    if (bad != NULL) {
        *bad = at;
    }
    return r;
}
