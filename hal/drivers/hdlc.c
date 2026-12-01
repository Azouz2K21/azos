/**
 * @file hdlc.c
 * @brief HDLC-like framing of the cross-channel data link. See hdlc.h.
 */
#include <stddef.h>

#include "crc.h"
#include "hdlc.h"

/**
 * @brief Append one byte, escaped when needed.
 *
 * @llr LLR-HAL-HDLC-001 put_stuffed shall append 0x7D and the byte XOR 0x20 for 0x7E and 0x7D,
 *      and the byte itself otherwise, and return false (appending nothing) when the output would
 *      exceed max.
 * @trace HLR-HAL-025
 */
static bool put_stuffed(uint8_t *out, uint16_t *n, uint16_t max, uint8_t b)
{
    bool ok;
    if ((b == BP_HDLC_FLAG) || (b == BP_HDLC_ESC)) {
        ok = ((uint32_t)*n + 2u) <= (uint32_t)max;
        if (ok) {
            out[*n] = BP_HDLC_ESC;
            out[*n + 1u] = (uint8_t)(b ^ BP_HDLC_XOR);
            *n = (uint16_t)(*n + 2u);
        }
    } else {
        ok = *n < max;
        if (ok) {
            out[*n] = b;
            *n = (uint16_t)(*n + 1u);
        }
    }
    return ok;
}

/**
 * @brief Frame a message for the wire.
 *
 * @llr LLR-HAL-HDLC-002 hdlc_encode shall write a flag, then stuffed per LLR-HAL-HDLC-001 the
 *      address, the control byte 0x03, the channel, the message and the four bytes of the CRC-32
 *      of address .. message (least significant byte first), then a flag, and return the number
 *      of bytes; it shall return 0 for a NULL output, a NULL message with a non-zero length, a
 *      message longer than 256 bytes or an output longer than max.
 * @trace HLR-HAL-025
 */
uint16_t hdlc_encode(uint8_t addr, uint8_t ch, const uint8_t *msg, uint16_t len, uint8_t *out, uint16_t max)
{
    uint8_t hdr[BP_HDLC_HDR];
    uint16_t n = 0u;
    uint16_t i;
    uint32_t fcs;
    bool ok = (out != NULL) && ((msg != NULL) || (len == 0u)) && (len <= BP_HDLC_INFO_MAX) && (max > 0u);
    if (ok) {
        hdr[BP_HDLC_IDX_ADDR] = addr;
        hdr[BP_HDLC_IDX_CTRL] = BP_HDLC_CTRL_UI;
        hdr[BP_HDLC_IDX_CH] = ch;
        fcs = hal_crc32_update(0u, hdr, BP_HDLC_HDR);
        fcs = hal_crc32_update(fcs, msg, len);
        out[n] = BP_HDLC_FLAG;
        n++;
        for (i = 0u; ok && (i < BP_HDLC_HDR); i++) {
            ok = put_stuffed(out, &n, max, hdr[i]);
        }
        for (i = 0u; ok && (i < len); i++) {
            ok = put_stuffed(out, &n, max, msg[i]);
        }
        for (i = 0u; ok && (i < BP_HDLC_FCS); i++) {
            ok = put_stuffed(out, &n, max, (uint8_t)((fcs >> (BP_BITS_PER_BYTE * i)) & BP_BYTE_MASK));
        }
        ok = ok && (n < max);
        if (ok) {
            out[n] = BP_HDLC_FLAG;
            n++;
        }
    }
    return ok ? n : 0u;
}

/**
 * @brief Longest wire frame of a message.
 *
 * @llr LLR-HAL-HDLC-006 hdlc_wire_max shall return the wire length in bytes of the frame of a
 *      message of len bytes when every byte between the flags is escaped: BP_HDLC_FLAGS +
 *      BP_HDLC_STUFF_MAX x (BP_HDLC_HDR + len + BP_HDLC_FCS).
 * @trace HLR-HAL-066
 */
azos_u16 hdlc_wire_max(azos_u16 len)
{
    return (azos_u16)(BP_HDLC_FLAGS + (BP_HDLC_STUFF_MAX * (BP_HDLC_HDR + (azos_u32)len + BP_HDLC_FCS)));
}

/**
 * @brief Reset a receiver.
 *
 * @llr LLR-HAL-HDLC-003 hdlc_rx_reset shall clear the receiver so that bytes are ignored until a
 *      flag is received.
 * @trace HLR-HAL-025
 */
void hdlc_rx_reset(hdlc_rx_t *s)
{
    if (s != NULL) {
        s->n = 0u;
        s->len = 0u;
        s->esc = 0u;
        s->open = 0u;
        s->overflow = 0u;
    }
}

/**
 * @brief Check the frame ended by a flag.
 *
 * @llr LLR-HAL-HDLC-004 frame_end shall return HDLC_ABORT when an escape preceded the flag,
 *      HDLC_TOO_LONG when the frame overflowed, HDLC_SHORT when it holds fewer than 7 bytes,
 *      HDLC_FCS_ERR when its last four bytes (least significant first) differ from the CRC-32 of
 *      the bytes before them, and otherwise set the frame length to the bytes before the FCS and
 *      return HDLC_FRAME.
 * @trace HLR-HAL-025
 */
static hdlc_event_t frame_end(hdlc_rx_t *s)
{
    hdlc_event_t ev;
    if (s->esc != 0u) {
        ev = HDLC_ABORT;
    } else if (s->overflow != 0u) {
        ev = HDLC_TOO_LONG;
    } else if (s->n < (BP_HDLC_HDR + BP_HDLC_FCS)) {
        ev = HDLC_SHORT;
    } else {
        uint16_t body = (uint16_t)(s->n - BP_HDLC_FCS);
        uint32_t rx = 0u;
        uint16_t i;
        for (i = 0u; i < BP_HDLC_FCS; i++) {
            rx |= (uint32_t)s->buf[body + i] << (BP_BITS_PER_BYTE * i);
        }
        if (rx == hal_crc32(s->buf, body)) {
            s->len = body;
            ev = HDLC_FRAME;
        } else {
            ev = HDLC_FCS_ERR;
        }
    }
    return ev;
}

/**
 * @brief Receive one byte from the wire.
 *
 * @llr LLR-HAL-HDLC-005 hdlc_rx_byte shall, for a flag, end the frame in progress (when it holds
 *      any byte or an escape) with the result of LLR-HAL-HDLC-004 and start a new frame; for an
 *      escape, remember it; for any other byte inside a frame, store it (XOR 0x20 after an
 *      escape) or mark the frame too long when 263 bytes are stored; bytes before the first flag
 *      shall be ignored. It shall return HDLC_NONE unless a frame ended.
 * @trace HLR-HAL-025
 */
hdlc_event_t hdlc_rx_byte(hdlc_rx_t *s, uint8_t b)
{
    hdlc_event_t ev = HDLC_NONE;
    if (s != NULL) {
        if (b == BP_HDLC_FLAG) {
            if ((s->open != 0u) && ((s->n > 0u) || (s->esc != 0u) || (s->overflow != 0u))) {
                ev = frame_end(s);
            }
            s->n = 0u;
            s->esc = 0u;
            s->overflow = 0u;
            s->open = 1u;
        } else if (s->open == 0u) {
            /* outside a frame: ignored */
        } else if (b == BP_HDLC_ESC) {
            s->esc = 1u;
        } else {
            uint8_t v = (s->esc != 0u) ? (uint8_t)(b ^ BP_HDLC_XOR) : b;
            s->esc = 0u;
            if (s->n < BP_HDLC_RAW_MAX) {
                s->buf[s->n] = v;
                s->n++;
            } else {
                s->overflow = 1u;
            }
        }
    }
    return ev;
}
