/**
 * @file vis_icd.c
 * @brief Sensed-obstacle report serialisation, CRC and check. See vis_icd.h.
 */
#include <stddef.h>
#include <string.h>

#include "bus_params.h"
#include "crc.h"
#include "vis_icd.h"

/**
 * @brief Write the low bytes of a value into a serialised report.
 *
 * @llr LLR-HAL-VIS-001 put_le shall write the n low bytes of the value at the offset, least
 *      significant first, and return the offset after them.
 * @trace HLR-HAL-100
 */
static azos_u16 put_le(azos_u8 *b, azos_u16 at, azos_u32 v, azos_u8 n)
{
    azos_u8 k;
    for (k = 0u; k < n; k++) {
        b[at + k] = (azos_u8)((v >> (BP_BITS_PER_BYTE * k)) & BP_BYTE_MASK);
    }
    return (azos_u16)(at + n);
}

/**
 * @brief Write a float into a serialised report.
 *
 * @llr LLR-HAL-VIS-002 put_f32 shall write the IEEE-754 bit pattern of the float with put_le
 *      (four bytes) and return the offset after it.
 * @trace HLR-HAL-100
 */
static azos_u16 put_f32(azos_u8 *b, azos_u16 at, azos_f32 f)
{
    azos_u32 u;
    (void)memcpy(&u, &f, sizeof(u));
    return put_le(b, at, u, BP_U32_BYTES);
}

/**
 * @brief Read bytes of a serialised report as a value.
 *
 * @llr LLR-HAL-VIS-003 get_le shall return the n bytes at the offset, least significant first.
 * @trace HLR-HAL-100
 */
static azos_u32 get_le(const azos_u8 *b, azos_u16 at, azos_u8 n)
{
    azos_u32 v = 0u;
    azos_u8 k;
    for (k = 0u; k < n; k++) {
        v |= (azos_u32)b[at + k] << (BP_BITS_PER_BYTE * k);
    }
    return v;
}

/**
 * @brief Read a float of a serialised report.
 *
 * @llr LLR-HAL-VIS-004 get_f32 shall return the float whose IEEE-754 bit pattern is the four
 *      bytes at the offset (get_le).
 * @trace HLR-HAL-100
 */
static azos_f32 get_f32(const azos_u8 *b, azos_u16 at)
{
    azos_u32 u = get_le(b, at, BP_U32_BYTES);
    azos_f32 f;
    (void)memcpy(&f, &u, sizeof(f));
    return f;
}

/**
 * @brief A 32-bit pattern as a two's-complement code.
 *
 * @llr LLR-HAL-VIS-005 as_s32 shall return the signed 32-bit value whose two's-complement
 *      pattern is the given unsigned value.
 * @trace HLR-HAL-100
 */
static azos_s32 as_s32(azos_u32 u)
{
    azos_s32 s;
    if (u <= (azos_u32)AZOS_S32_MAX) {
        s = (azos_s32)u;
    } else {
        s = -(azos_s32)(~u) - 1;
    }
    return s;
}

/**
 * @brief Serialise the header of a report.
 *
 * @llr LLR-HAL-VIS-006 encode_hdr shall write the version byte, the message counter, the picture
 *      counter and the exposure time (four bytes each), the age (two bytes), the status byte and
 *      the obstacle count byte, HAL_VIS_RPT_HDR_BYTES in all.
 * @trace HLR-HAL-100
 */
static void encode_hdr(const hal_vis_report_t *r, azos_u8 *b)
{
    azos_u16 at = 0u;
    b[at] = r->version;
    at++;
    at = put_le(b, at, r->count, BP_U32_BYTES);
    at = put_le(b, at, r->seq, BP_U32_BYTES);
    at = put_le(b, at, r->t_ms, BP_U32_BYTES);
    at = put_le(b, at, r->age_ms, BP_U16_BYTES);
    b[at] = r->status;
    at++;
    b[at] = r->n;
}

/**
 * @brief Serialise one obstacle.
 *
 * @llr LLR-HAL-VIS-007 encode_rec shall write the identity, confidence, flags and age bytes, the
 *      latitude and longitude codes (four bytes each), then the half length, half width, heading
 *      and top (put_f32), HAL_VIS_RPT_REC_BYTES in all.
 * @trace HLR-HAL-100
 */
static void encode_rec(const hal_vis_obst_t *p, azos_u8 *b)
{
    azos_u16 at = 0u;
    b[at] = p->id;
    at++;
    b[at] = p->conf;
    at++;
    b[at] = p->flags;
    at++;
    b[at] = p->age;
    at++;
    at = put_le(b, at, (azos_u32)p->pos.lat, BP_U32_BYTES);
    at = put_le(b, at, (azos_u32)p->pos.lon, BP_U32_BYTES);
    at = put_f32(b, at, p->half_len);
    at = put_f32(b, at, p->half_wid);
    at = put_f32(b, at, p->hdg_deg);
    (void)put_f32(b, at, p->top);
}

/**
 * @brief Read one serialised obstacle.
 *
 * @llr LLR-HAL-VIS-008 decode_rec shall give the fields of the obstacle serialised at the bytes
 *      given (LLR-HAL-VIS-007).
 * @trace HLR-HAL-100
 */
static void decode_rec(const azos_u8 *b, hal_vis_obst_t *p)
{
    azos_u16 at = 0u;
    p->id = b[at];
    at++;
    p->conf = b[at];
    at++;
    p->flags = b[at];
    at++;
    p->age = b[at];
    at++;
    p->pos.lat = as_s32(get_le(b, at, BP_U32_BYTES));
    at = (azos_u16)(at + BP_U32_BYTES);
    p->pos.lon = as_s32(get_le(b, at, BP_U32_BYTES));
    at = (azos_u16)(at + BP_U32_BYTES);
    p->half_len = get_f32(b, at);
    at = (azos_u16)(at + BP_U32_BYTES);
    p->half_wid = get_f32(b, at);
    at = (azos_u16)(at + BP_U32_BYTES);
    p->hdg_deg = get_f32(b, at);
    at = (azos_u16)(at + BP_U32_BYTES);
    p->top = get_f32(b, at);
}

/**
 * @brief Serialised length of a report.
 *
 * @llr LLR-HAL-VIS-009 vis_icd_len shall return HAL_VIS_RPT_HDR_BYTES + n x HAL_VIS_RPT_REC_BYTES
 *      + HAL_VIS_RPT_CRC_BYTES.
 * @trace HLR-HAL-100
 */
azos_u16 vis_icd_len(azos_u8 n)
{
    return (azos_u16)(HAL_VIS_RPT_HDR_BYTES + ((azos_u32)n * HAL_VIS_RPT_REC_BYTES) + HAL_VIS_RPT_CRC_BYTES);
}

/**
 * @brief Serialise a report.
 *
 * @llr LLR-HAL-VIS-010 vis_icd_encode shall return 0 and write nothing for a NULL report or
 *      buffer, a count above HAL_VIS_OBST_MAX or a buffer shorter than vis_icd_len(count);
 *      otherwise it shall write the header (LLR-HAL-VIS-006), each used obstacle in order
 *      (LLR-HAL-VIS-007) and the report's CRC field as given (four bytes), and return the length.
 * @trace HLR-HAL-100
 */
azos_u16 vis_icd_encode(const hal_vis_report_t *r, azos_u8 *buf, azos_u16 size)
{
    azos_u16 len = 0u;
    if ((r != NULL) && (buf != NULL) && (r->n <= HAL_VIS_OBST_MAX) && (size >= vis_icd_len(r->n))) {
        azos_u16 at = HAL_VIS_RPT_HDR_BYTES;
        azos_u8 i;
        encode_hdr(r, buf);
        for (i = 0u; i < r->n; i++) {
            encode_rec(&r->obst[i], &buf[at]);
            at = (azos_u16)(at + HAL_VIS_RPT_REC_BYTES);
        }
        len = put_le(buf, at, r->crc, BP_U32_BYTES);
    }
    return len;
}

/**
 * @brief CRC-32 of a report.
 *
 * @llr LLR-HAL-VIS-011 vis_icd_crc shall return the CRC-32 (hal_crc32_update from 0) of the
 *      serialised header (LLR-HAL-VIS-006) and of each used obstacle, at most HAL_VIS_OBST_MAX
 *      (LLR-HAL-VIS-007), in order: the CRC of every serialised byte before the CRC field; 0 for
 *      a NULL report. Pad bytes and unused entries shall not count.
 * @trace HLR-HAL-100
 */
azos_u32 vis_icd_crc(const hal_vis_report_t *r)
{
    azos_u32 c = 0u;
    if (r != NULL) {
        azos_u8 hdr[HAL_VIS_RPT_HDR_BYTES];
        azos_u8 rec[HAL_VIS_RPT_REC_BYTES];
        azos_u8 n = (r->n > HAL_VIS_OBST_MAX) ? (azos_u8)HAL_VIS_OBST_MAX : r->n;
        azos_u8 i;
        encode_hdr(r, hdr);
        c = hal_crc32_update(c, hdr, HAL_VIS_RPT_HDR_BYTES);
        for (i = 0u; i < n; i++) {
            encode_rec(&r->obst[i], rec);
            c = hal_crc32_update(c, rec, HAL_VIS_RPT_REC_BYTES);
        }
    }
    return c;
}

/**
 * @brief Check the values of one obstacle of a report.
 *
 * @llr LLR-HAL-VIS-012 check_rec shall return, checking in this order: VIS_ICD_E_ID for an
 *      identity 0; VIS_ICD_E_POS for a latitude code beyond +-HAL_VIS_LAT_MAX (the poles);
 *      VIS_ICD_E_SIZE for a half length or half width not above 0 or above HAL_VIS_SIZE_MAX;
 *      VIS_ICD_E_HDG for a heading not in 0 to below HAL_VIS_HDG_MAX; VIS_ICD_E_TOP for a top
 *      below HAL_VIS_TOP_MIN or above HAL_VIS_TOP_MAX; VIS_ICD_E_CONF for a confidence above
 *      HAL_VIS_CONF_MAX or a flag bit other than HAL_VIS_OF_OPEN and HAL_VIS_OF_NEW; and
 *      VIS_ICD_OK otherwise. A value that is not finite shall fail its check.
 * @trace HLR-HAL-101
 */
static vis_icd_result_t check_rec(const hal_vis_obst_t *p)
{
    vis_icd_result_t r = VIS_ICD_OK;
    azos_u8 known = (azos_u8)((azos_u32)HAL_VIS_OF_OPEN | (azos_u32)HAL_VIS_OF_NEW);
    if (p->id == 0u) {
        r = VIS_ICD_E_ID;
    } else if ((p->pos.lat > HAL_VIS_LAT_MAX) || (p->pos.lat < -HAL_VIS_LAT_MAX)) {
        r = VIS_ICD_E_POS;
    } else if (!(p->half_len > 0.0f) || !(p->half_len <= HAL_VIS_SIZE_MAX) || !(p->half_wid > 0.0f) ||
               !(p->half_wid <= HAL_VIS_SIZE_MAX)) {
        r = VIS_ICD_E_SIZE;
    } else if (!(p->hdg_deg >= 0.0f) || !(p->hdg_deg < HAL_VIS_HDG_MAX)) {
        r = VIS_ICD_E_HDG;
    } else if (!(p->top >= HAL_VIS_TOP_MIN) || !(p->top <= HAL_VIS_TOP_MAX)) {
        r = VIS_ICD_E_TOP;
    } else if ((p->conf > HAL_VIS_CONF_MAX) || ((p->flags & (azos_u8)~known) != 0u)) {
        r = VIS_ICD_E_CONF;
    } else {
        /* accepted */
    }
    return r;
}

/**
 * @brief Check the values of a report.
 *
 * @llr LLR-HAL-VIS-013 vis_icd_check shall return, checking in this order: VIS_ICD_E_VERSION for
 *      a version other than HAL_VIS_RPT_VERSION (bad = 0); VIS_ICD_E_COUNT for a count above
 *      HAL_VIS_OBST_MAX (bad = the count); then for each used obstacle in order the result of
 *      check_rec (bad = its index), and VIS_ICD_E_ID when its identity is that of an obstacle
 *      before it; VIS_ICD_OK otherwise (bad = 0). A NULL report shall give VIS_ICD_E_COUNT; bad
 *      may be NULL. The CRC is not checked here.
 * @trace HLR-HAL-101, HLR-FCS-360
 */
vis_icd_result_t vis_icd_check(const hal_vis_report_t *r, azos_u8 *bad)
{
    vis_icd_result_t res = VIS_ICD_OK;
    azos_u8 at = 0u;
    if ((r == NULL) || (r->n > HAL_VIS_OBST_MAX)) {
        res = VIS_ICD_E_COUNT;
        at = (r != NULL) ? r->n : 0u;
    } else if (r->version != HAL_VIS_RPT_VERSION) {
        res = VIS_ICD_E_VERSION;
    } else {
        azos_u8 i, j;
        for (i = 0u; (i < r->n) && (res == VIS_ICD_OK); i++) {
            at = i;
            res = check_rec(&r->obst[i]);
            for (j = 0u; (j < i) && (res == VIS_ICD_OK); j++) {
                if (r->obst[j].id == r->obst[i].id) {
                    res = VIS_ICD_E_ID;
                }
            }
        }
        if (res == VIS_ICD_OK) {
            at = 0u;
        }
    }
    if (bad != NULL) {
        *bad = at;
    }
    return res;
}

/**
 * @brief Decode and check a serialised report.
 *
 * @llr LLR-HAL-VIS-014 vis_icd_decode shall clear the output and return: VIS_ICD_E_LENGTH for a
 *      NULL buffer or output or fewer bytes than the header; VIS_ICD_E_COUNT for a count byte
 *      above HAL_VIS_OBST_MAX (bad = the count); VIS_ICD_E_LENGTH for a length other than
 *      vis_icd_len(count); otherwise it shall decode the header, each obstacle
 *      (LLR-HAL-VIS-008) and the CRC field, and return VIS_ICD_E_CRC when hal_crc32 of the bytes
 *      before the CRC field differs from it, else the result of vis_icd_check (LLR-HAL-VIS-013)
 *      with its bad index. bad may be NULL.
 * @trace HLR-HAL-100, HLR-HAL-101
 */
vis_icd_result_t vis_icd_decode(const azos_u8 *buf, azos_u16 len, hal_vis_report_t *out, azos_u8 *bad)
{
    vis_icd_result_t r = VIS_ICD_E_LENGTH;
    azos_u8 at = 0u;
    if (out != NULL) {
        (void)memset(out, 0, sizeof(*out));
    }
    if ((buf != NULL) && (out != NULL) && (len >= HAL_VIS_RPT_HDR_BYTES)) {
        azos_u8 n = buf[HAL_VIS_RPT_N_BYTE];
        if (n > HAL_VIS_OBST_MAX) {
            r = VIS_ICD_E_COUNT;
            at = n;
        } else if (len == vis_icd_len(n)) {
            azos_u16 pos = 0u;
            azos_u8 i;
            out->version = buf[pos];
            pos++;
            out->count = get_le(buf, pos, BP_U32_BYTES);
            pos = (azos_u16)(pos + BP_U32_BYTES);
            out->seq = get_le(buf, pos, BP_U32_BYTES);
            pos = (azos_u16)(pos + BP_U32_BYTES);
            out->t_ms = get_le(buf, pos, BP_U32_BYTES);
            pos = (azos_u16)(pos + BP_U32_BYTES);
            out->age_ms = (azos_u16)get_le(buf, pos, BP_U16_BYTES);
            pos = (azos_u16)(pos + BP_U16_BYTES);
            out->status = buf[pos];
            out->n = n;
            pos = HAL_VIS_RPT_HDR_BYTES;
            for (i = 0u; i < n; i++) {
                decode_rec(&buf[pos], &out->obst[i]);
                pos = (azos_u16)(pos + HAL_VIS_RPT_REC_BYTES);
            }
            out->crc = get_le(buf, pos, BP_U32_BYTES);
            if (hal_crc32(buf, pos) != out->crc) {
                r = VIS_ICD_E_CRC;
            } else {
                r = vis_icd_check(out, &at);
            }
        } else {
            /* not the length the count gives: VIS_ICD_E_LENGTH */
        }
    }
    if (bad != NULL) {
        *bad = at;
    }
    return r;
}
