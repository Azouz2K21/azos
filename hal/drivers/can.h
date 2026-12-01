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

#include <stdbool.h>
#include <stdint.h>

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
    uint32_t id;                   /**< Identifier (29 bits when extended, 11 otherwise). */
    uint8_t ext;                   /**< 1 for an extended (29-bit) identifier. */
    uint8_t dlc;                   /**< Data length code, 0..8. */
    uint8_t data[BP_CAN_DATA_MAX]; /**< Data bytes. */
} can_frame_t;

/** Fields of an ARINC 825 one-to-many identifier. */
typedef struct {
    uint8_t lcc;   /**< Logical communication channel. */
    uint8_t fid;   /**< Function code. */
    uint8_t lcl;   /**< Local bit. */
    uint8_t pvt;   /**< Private bit. */
    uint16_t doc;  /**< Data object code. */
    uint8_t rci;   /**< Redundancy channel identifier. */
} a825_id_t;

uint32_t a825_id(const a825_id_t *f);
void a825_fields(uint32_t id, a825_id_t *f);
uint16_t can_encode_bits(const can_frame_t *f, uint8_t *bits, uint16_t max);
uint16_t can_frame_bits(const can_frame_t *f);
uint16_t can_frame_bits_max(uint8_t ext, uint8_t dlc);
can_rx_t can_decode_bits(const uint8_t *bits, uint16_t n, can_frame_t *f, uint16_t *err_bit);
uint16_t can_get_u16(const uint8_t *p);
void can_put_u16(uint8_t *p, uint16_t v);

#ifdef __cplusplus
}
#endif

#endif /* HAL_CAN_H */
