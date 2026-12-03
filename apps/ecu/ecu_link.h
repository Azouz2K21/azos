/**
 * @file ecu_link.h
 * @brief Frames of the engine control units (docs/icd/engine-bus.md): the end-to-end protection
 *        and the fields of the engine bus payloads (CAN-E), the cross-channel frame inside a unit
 *        and the cross-engine frame between the units. Serialised byte by byte, most significant
 *        byte first.
 *
 * The unit's own implementation: it shares no source with the lanes' HAL (hal/drivers/e2e.c,
 * bus_icd.c), which encodes the same payloads on the lanes' side; the unit test "ECU link: lane and
 * unit agree on the engine bus" checks that the two agree.
 */
#ifndef ECU_LINK_H
#define ECU_LINK_H

#include "azos/azos_types.h"
#include "ecu.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Results of the end-to-end check of a received payload. */
typedef enum {
    ECU_E2E_OK = 0,     /**< Next counter (or one lost). */
    ECU_E2E_INITIAL,    /**< First payload since the start: taken as it is. */
    ECU_E2E_REPEATED,   /**< Same counter as the last one: not new data. */
    ECU_E2E_BAD_CRC,    /**< Wrong CRC, length or counter value. */
    ECU_E2E_BAD_SEQ     /**< Counter jumped by more than ECU_E2E_MAX_DELTA. */
} ecu_e2e_t;

/** A supervision payload, decoded (no check of its meaning). */
typedef struct {
    azos_u8 flags;      /**< ECU_SUP_F_*. */
    azos_f32 coll;      /**< Collective output, 0..1. */
    azos_f32 nr_ref;    /**< NR reference, %. */
    azos_u16 sel;       /**< Selection word. */
} ecu_sup_frame_t;

/** Byte writer and reader of a frame. */
typedef struct {
    azos_u8 *b;         /**< Buffer. */
    azos_u32 n;         /**< Next byte. */
} ecu_wr_t;

typedef struct {
    const azos_u8 *b;   /**< Buffer. */
    azos_u32 n;         /**< Next byte. */
} ecu_rd_t;

azos_u8 ecu_crc8(azos_u8 start, const azos_u8 *data, azos_u32 len);
azos_u8 ecu_e2e_crc(azos_u16 data_id, const azos_u8 *p, azos_u8 len);
azos_u16 ecu_data_id(azos_u16 doc, azos_u8 lane);
azos_u32 ecu_can_id(azos_u32 base, azos_u16 doc, azos_u8 lane);
ecu_e2e_t ecu_e2e_check(azos_u16 data_id, const azos_u8 *p, azos_u8 len, azos_bool synced, azos_u8 last);
void ecu_e2e_protect(azos_u16 data_id, azos_u8 *ctr, azos_u8 p[ECU_CAN_BYTES]);
void ecu_put_u8(ecu_wr_t *w, azos_u8 v);
void ecu_put_u16(ecu_wr_t *w, azos_u16 v);
azos_u8 ecu_get_u8(ecu_rd_t *r);
azos_u16 ecu_get_u16(ecu_rd_t *r);
azos_u16 ecu_code_u(azos_f32 v, azos_f32 lsb);
azos_u16 ecu_code_s(azos_f32 v, azos_f32 lsb);
azos_f32 ecu_value_s(azos_u16 code, azos_f32 lsb);
void ecu_sup_decode(const azos_u8 p[ECU_CAN_BYTES], ecu_sup_frame_t *s);
void ecu_xch_encode(const ecu_xch_t *x, azos_u8 out[ECU_XCH_BYTES]);
azos_bool ecu_xch_decode(const azos_u8 in[ECU_XCH_BYTES], ecu_xch_t *x);
void ecu_xeng_encode(const ecu_xeng_t *x, azos_u8 out[ECU_XENG_BYTES]);
azos_bool ecu_xeng_decode(const azos_u8 in[ECU_XENG_BYTES], ecu_xeng_t *x);

#ifdef __cplusplus
}
#endif

#endif /* ECU_LINK_H */
