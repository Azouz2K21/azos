/**
 * @file hdlc.h
 * @brief HDLC-like framing (RFC 1662 octet stuffing) of the cross-channel data link.
 *
 * Frame on the wire (each lane's RS-422 transmitter, UART 8N1, 10 Mbit/s):
 *
 * | Field   | Bytes | Content |
 * |---------|-------|---------|
 * | Flag    | 1     | 0x7E |
 * | Address | 1     | 0xA0 + sending lane |
 * | Control | 1     | 0x03 (unnumbered information) |
 * | Channel | 1     | CCDL channel (0 sensors, 1 commands) |
 * | Message | 0-256 | Application message |
 * | FCS     | 4     | CRC-32 (ISO-HDLC) of address .. message, least significant byte first |
 * | Flag    | 1     | 0x7E |
 *
 * Between the flags every 0x7E or 0x7D is sent as 0x7D followed by the byte XOR 0x20 (an
 * asynchronous control-character map of zero: no other byte is escaped). 0x7D 0x7E aborts the
 * frame. Constants: bus_params.h (BP_HDLC_*). Requirements: HLR-HAL-025.
 */
#ifndef HAL_HDLC_H
#define HAL_HDLC_H

#include "azos/azos_types.h"

#include "bus_params.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Result of receiving one byte. */
typedef enum {
    HDLC_NONE = 0,  /**< No frame ended. */
    HDLC_FRAME,     /**< A frame ended with a good FCS; buf[0..len-1] holds address .. message. */
    HDLC_FCS_ERR,   /**< A frame ended with a wrong FCS. */
    HDLC_ABORT,     /**< A frame was aborted (escape followed by a flag). */
    HDLC_TOO_LONG,  /**< A frame was longer than the largest frame. */
    HDLC_SHORT      /**< A frame was shorter than header and FCS. */
} hdlc_event_t;

/** Receiver state. */
typedef struct {
    azos_u8 buf[BP_HDLC_RAW_MAX]; /**< Unstuffed bytes of the frame in progress (or the last frame). */
    azos_u16 n;                   /**< Bytes in the frame in progress. */
    azos_u16 len;                 /**< Length of the last good frame without the FCS. */
    azos_u8 esc;                  /**< The previous byte was an escape. */
    azos_u8 open;                 /**< A flag was seen: bytes belong to a frame. */
    azos_u8 overflow;             /**< The frame in progress is too long. */
} hdlc_rx_t;

azos_u16 hdlc_encode(azos_u8 addr, azos_u8 ch, const azos_u8 *msg, azos_u16 len, azos_u8 *out, azos_u16 max);
azos_u16 hdlc_wire_max(azos_u16 len);
void hdlc_rx_reset(hdlc_rx_t *s);
hdlc_event_t hdlc_rx_byte(hdlc_rx_t *s, azos_u8 b);

#ifdef __cplusplus
}
#endif

#endif /* HAL_HDLC_H */
