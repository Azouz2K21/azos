/**
 * @file fcs_ser.h
 * @brief Byte-wise serialisation of wire and NVM data of the flight software: a bounded writer
 *        and reader of integers and IEEE-754 single-precision values, little-endian, and
 *        the CRC-32 trailer. Used by the CCDL messages (fcs_ccdl.c) and the fault log
 *        (fcs_maint.c), so no structure is ever copied to a link or a memory as it lies in RAM.
 */
#ifndef FCS_SER_H
#define FCS_SER_H

#include "azos/azos_types.h"

/** Writer over a byte buffer. */
typedef struct {
    azos_u8 *b;       /**< Buffer. */
    azos_u16 cap;     /**< Its size, bytes. */
    azos_u16 n;       /**< Bytes written. */
    azos_bool ovf;    /**< A write did not fit (nothing written past cap). */
} fcs_wr_t;

/** Reader over a byte buffer. */
typedef struct {
    const azos_u8 *b; /**< Buffer. */
    azos_u16 len;     /**< Bytes available. */
    azos_u16 n;       /**< Bytes read. */
    azos_bool ovf;    /**< A read went past len (it returned 0). */
} fcs_rd_t;

void fcs_wr_init(fcs_wr_t *w, azos_u8 *b, azos_u16 cap);
void fcs_wr_u8(fcs_wr_t *w, azos_u8 v);
void fcs_wr_u16(fcs_wr_t *w, azos_u16 v);
void fcs_wr_u32(fcs_wr_t *w, azos_u32 v);
void fcs_wr_s32(fcs_wr_t *w, azos_s32 v);
void fcs_wr_f32(fcs_wr_t *w, azos_f32 v);
void fcs_wr_f32s(fcs_wr_t *w, const azos_f32 *v, azos_u16 count);
void fcs_wr_crc(fcs_wr_t *w);
void fcs_rd_init(fcs_rd_t *r, const azos_u8 *b, azos_u16 len);
azos_u8 fcs_rd_u8(fcs_rd_t *r);
azos_u16 fcs_rd_u16(fcs_rd_t *r);
azos_u32 fcs_rd_u32(fcs_rd_t *r);
azos_s32 fcs_rd_s32(fcs_rd_t *r);
azos_f32 fcs_rd_f32(fcs_rd_t *r);
void fcs_rd_f32s(fcs_rd_t *r, azos_f32 *v, azos_u16 count);
azos_bool fcs_crc_ok(const azos_u8 *b, azos_u16 len);

#endif /* FCS_SER_H */
