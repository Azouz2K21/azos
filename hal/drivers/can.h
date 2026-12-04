/**
 * @file can.h
 * @brief CAN 2.0B frames, ARINC 825 identifiers and the CAN bit stream.
 *
 * ARINC 825 29-bit identifier of a one-to-many (broadcast) message:
 *
 * | Bits  | Field | Meaning |
 * |-------|-------|---------|
 * | 28-26 | LCC   | Logical communication channel (2 = normal operation, NOC) |
 * | 25-19 | FID   | Function code of the transmitting function |
 * | 18    | RSD   | Reserved, 0 |
 * | 17    | LCL   | Local: the message stays on its bus (never gatewayed) |
 * | 16    | PVT   | Private: not defined by ARINC 825 |
 * | 15-2  | DOC   | Data object code |
 * | 1-0   | RCI   | Redundancy channel identifier (the lane: A = 0, B = 1, C = 2) |
 *
 * The bit stream functions model the physical layer: SOF to end of frame with stuff bits
 * (after five equal bits from SOF to the end of the CRC sequence), the CRC-15 sequence, CRC
 * delimiter, ACK slot (dominant: acknowledged), ACK delimiter and seven end-of-frame bits.
 * A bit is 0 when dominant and 1 when recessive. Constants: bus_params.h (BP_CAN_*, BP_A825_*).
 * Requirements: HLR-HAL-022.
 */
#ifndef HAL_CAN_H
#define HAL_CAN_H

#include "azos/azos_types.h"

#include "bus_params.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Results of receiving a bit stream. */
typedef enum {
    CAN_RX_OK = 0,   /**< Frame received intact. */
    CAN_RX_STUFF,    /**< Six equal bits where a stuff bit was due. */
    CAN_RX_FORM,     /**< A fixed-form bit (SOF, delimiters, end of frame) was wrong, or the stream ended. */
    CAN_RX_CRC       /**< The CRC sequence did not match. */
} can_rx_t;

/** A CAN frame. */
typedef struct {
    azos_u32 id;                   /**< Identifier (29 bits when extended, 11 otherwise). */
    azos_u8 ext;                   /**< 1 for an extended (29-bit) identifier. */
    azos_u8 dlc;                   /**< Data length code, 0..8. */
    azos_u8 data[BP_CAN_DATA_MAX]; /**< Data bytes. */
} can_frame_t;

/** Fields of an ARINC 825 one-to-many identifier. */
typedef struct {
    azos_u8 lcc;   /**< Logical communication channel. */
    azos_u8 fid;   /**< Function code. */
    azos_u8 lcl;   /**< Local bit. */
    azos_u8 pvt;   /**< Private bit. */
    azos_u16 doc;  /**< Data object code. */
    azos_u8 rci;   /**< Redundancy channel identifier. */
} a825_id_t;

azos_u32 a825_id(const a825_id_t *f);
void a825_fields(azos_u32 id, a825_id_t *f);
azos_u16 can_encode_bits(const can_frame_t *f, azos_u8 *bits, azos_u16 max);
azos_u16 can_frame_bits(const can_frame_t *f);
azos_u16 can_frame_bits_max(azos_u8 ext, azos_u8 dlc);
can_rx_t can_decode_bits(const azos_u8 *bits, azos_u16 n, can_frame_t *f, azos_u16 *err_bit);
azos_u16 can_get_u16(const azos_u8 *p);
void can_put_u16(azos_u8 *p, azos_u16 v);

#ifdef __cplusplus
}
#endif

#endif /* HAL_CAN_H */
