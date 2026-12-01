/**
 * @file can.c
 * @brief CAN 2.0B frames, ARINC 825 identifiers and the CAN bit stream. See can.h.
 */
#include <stddef.h>

#include "can.h"
#include "crc.h"

/** Bits after the CRC sequence: CRC delimiter, ACK slot (dominant), ACK delimiter, end of frame. */
static const uint8_t k_tail[BP_CAN_TAIL_BITS] = { 1u, 0u, 1u, 1u, 1u, 1u, 1u, 1u, 1u, 1u };

/**
 * @brief Build an ARINC 825 one-to-many identifier.
 *
 * @llr LLR-HAL-CAN-001 a825_id shall return LCC in bits 26-28, FID in bits 19-25, LCL in bit 17,
 *      PVT in bit 16, DOC in bits 2-15 and RCI in bits 0-1 (each field masked to its width, bit
 *      18 zero), or 0 for a NULL pointer.
 * @trace HLR-HAL-022
 */
uint32_t a825_id(const a825_id_t *f)
{
    uint32_t id = 0u;
    if (f != NULL) {
        id = (((uint32_t)f->lcc & BP_A825_LCC_MASK) << BP_A825_LCC_SHIFT) |
             (((uint32_t)f->fid & BP_A825_FID_MASK) << BP_A825_FID_SHIFT) |
             (((uint32_t)f->lcl & 1u) << BP_A825_LCL_SHIFT) | (((uint32_t)f->pvt & 1u) << BP_A825_PVT_SHIFT) |
             (((uint32_t)f->doc & BP_A825_DOC_MASK) << BP_A825_DOC_SHIFT) | ((uint32_t)f->rci & BP_A825_RCI_MASK);
    }
    return id;
}

/**
 * @brief Split an ARINC 825 one-to-many identifier into its fields.
 *
 * @llr LLR-HAL-CAN-002 a825_fields shall give the fields of LLR-HAL-CAN-001 from the identifier.
 * @trace HLR-HAL-022
 */
void a825_fields(uint32_t id, a825_id_t *f)
{
    if (f != NULL) {
        f->lcc = (uint8_t)((id >> BP_A825_LCC_SHIFT) & BP_A825_LCC_MASK);
        f->fid = (uint8_t)((id >> BP_A825_FID_SHIFT) & BP_A825_FID_MASK);
        f->lcl = (uint8_t)((id >> BP_A825_LCL_SHIFT) & 1u);
        f->pvt = (uint8_t)((id >> BP_A825_PVT_SHIFT) & 1u);
        f->doc = (uint16_t)((id >> BP_A825_DOC_SHIFT) & BP_A825_DOC_MASK);
        f->rci = (uint8_t)(id & BP_A825_RCI_MASK);
    }
}

/**
 * @brief Append the low bits of a value, most significant first.
 *
 * @llr LLR-HAL-CAN-003 put_bits shall append the low n bits of v, most significant first, to the
 *      bit array at its count and advance the count.
 * @trace HLR-HAL-022
 */
static void put_bits(uint8_t *u, uint16_t *nu, uint32_t v, uint8_t n)
{
    uint8_t i;
    for (i = n; i > 0u; i--) {
        u[*nu] = (uint8_t)((v >> (i - 1u)) & 1u);
        *nu = (uint16_t)(*nu + 1u);
    }
}

/**
 * @brief Read bits as an unsigned value, most significant first.
 *
 * @llr LLR-HAL-CAN-004 get_bits shall return the n bits from index at as an unsigned value, the
 *      first bit most significant.
 * @trace HLR-HAL-022
 */
static uint32_t get_bits(const uint8_t *u, uint16_t at, uint8_t n)
{
    uint32_t v = 0u;
    uint8_t i;
    for (i = 0u; i < n; i++) {
        v = (v << 1) | (uint32_t)u[at + i];
    }
    return v;
}

/**
 * @brief Unstuffed bits of a data frame from SOF to the end of the CRC sequence.
 *
 * @llr LLR-HAL-CAN-005 raw_bits shall give SOF (0); for an extended frame identifier bits 28-18,
 *      SRR (1), IDE (1), identifier bits 17-0, RTR (0), r1 (0), r0 (0); for a standard frame
 *      identifier bits 10-0, RTR (0), IDE (0), r0 (0); then the 4-bit DLC, min(DLC, 8) data bytes
 *      most significant bit first, and the CRC-15/CAN of all these bits; it shall return the count.
 * @trace HLR-HAL-022
 */
static uint16_t raw_bits(const can_frame_t *f, uint8_t *u)
{
    uint16_t n = 0u;
    uint8_t nd = (f->dlc > BP_CAN_DATA_MAX) ? (uint8_t)BP_CAN_DATA_MAX : f->dlc;
    uint8_t k;
    put_bits(u, &n, 0u, 1u);
    if (f->ext != 0u) {
        put_bits(u, &n, f->id >> BP_CAN_ID_B_BITS, BP_CAN_ID_A_BITS);
        put_bits(u, &n, BP_CAN_SRR_IDE, BP_CAN_SRR_IDE_BITS);
        put_bits(u, &n, f->id, BP_CAN_ID_B_BITS);
    } else {
        put_bits(u, &n, f->id, BP_CAN_ID_A_BITS);
    }
    put_bits(u, &n, 0u, BP_CAN_CTRL_BITS);
    put_bits(u, &n, f->dlc, BP_CAN_DLC_BITS);
    for (k = 0u; k < nd; k++) {
        put_bits(u, &n, f->data[k], BP_BITS_PER_BYTE);
    }
    put_bits(u, &n, hal_crc15_can_bits(u, n), BP_CAN_CRC_BITS);
    return n;
}

/**
 * @brief Bit stream of a data frame on the bus.
 *
 * @llr LLR-HAL-CAN-006 can_encode_bits shall write the bits of LLR-HAL-CAN-005, inserting after
 *      every five consecutive equal bits (stuff bits included in the count) a bit of the opposite
 *      value, followed by the CRC delimiter (1), the ACK slot (0), the ACK delimiter (1) and seven
 *      end-of-frame bits (1); it shall return the number of bits, or 0 when a pointer is NULL or
 *      the stream would exceed max.
 * @trace HLR-HAL-022
 */
uint16_t can_encode_bits(const can_frame_t *f, uint8_t *bits, uint16_t max)
{
    uint8_t u[BP_CAN_RAW_MAX];
    uint16_t nu;
    uint16_t i;
    uint16_t n = 0u;
    uint8_t last = 0u;
    uint8_t run = 0u;
    bool ok = (f != NULL) && (bits != NULL);
    if (ok) {
        nu = raw_bits(f, u);
        for (i = 0u; ok && (i < nu); i++) {
            ok = (n < max);
            if (ok) {
                bits[n] = u[i];
                n++;
                run = ((run > 0u) && (u[i] == last)) ? (uint8_t)(run + 1u) : 1u;
                last = u[i];
                if (run == BP_CAN_STUFF_RUN) {
                    ok = (n < max);
                    if (ok) {
                        last = (uint8_t)(1u - last);
                        bits[n] = last;
                        n++;
                        run = 1u;
                    }
                }
            }
        }
        ok = ok && (((uint32_t)n + BP_CAN_TAIL_BITS) <= (uint32_t)max);
        if (ok) {
            for (i = 0u; i < BP_CAN_TAIL_BITS; i++) {
                bits[n] = k_tail[i];
                n++;
            }
        }
    }
    return ok ? n : 0u;
}

/**
 * @brief Bus time of a data frame in bit times.
 *
 * @llr LLR-HAL-CAN-007 can_frame_bits shall return the number of bits of the stream of
 *      LLR-HAL-CAN-006 plus the three intermission bits, or 0 for a NULL pointer.
 * @trace HLR-HAL-022
 */
uint16_t can_frame_bits(const can_frame_t *f)
{
    uint8_t bits[BP_CAN_BITS_MAX];
    uint16_t n = can_encode_bits(f, bits, (uint16_t)BP_CAN_BITS_MAX);
    return (n > 0u) ? (uint16_t)(n + BP_CAN_IFS_BITS) : 0u;
}

/**
 * @brief Worst-case bus time of a data frame in bit times.
 *
 * @llr LLR-HAL-CAN-008 can_frame_bits_max shall return g + 8 s + floor((g + 8 s - 1) / 4) + 13,
 *      where s = min(dlc, 8) and g = 54 for an extended frame and 34 for a standard frame
 *      (stuffable bits, the largest number of stuff bits, tail and intermission).
 * @trace HLR-HAL-022
 */
uint16_t can_frame_bits_max(uint8_t ext, uint8_t dlc)
{
    uint16_t s = (dlc > BP_CAN_DATA_MAX) ? (uint16_t)BP_CAN_DATA_MAX : (uint16_t)dlc;
    uint16_t g = (ext != 0u) ? BP_CAN_STUFFABLE_EXT : BP_CAN_STUFFABLE_STD;
    uint16_t len = (uint16_t)(g + (BP_BITS_PER_BYTE * s));
    return (uint16_t)(len + ((len - 1u) / BP_CAN_STUFF_DIV) + BP_CAN_TAIL_BITS + BP_CAN_IFS_BITS);
}

/**
 * @brief Receive a bit stream: remove the stuff bits and check the frame.
 *
 * @llr LLR-HAL-CAN-009 can_decode_bits shall remove the stuff bits of the stream and report
 *      CAN_RX_STUFF at a sixth equal bit; it shall read the frame fields of LLR-HAL-CAN-005 (no
 *      data for a remote frame, at most 8 data bytes), report CAN_RX_FORM when SOF is recessive,
 *      the stream ends early or the CRC delimiter, ACK delimiter or an end-of-frame bit is
 *      dominant, report CAN_RX_CRC when the CRC sequence differs from the CRC-15 of the received
 *      bits, and otherwise give the frame and return CAN_RX_OK; err_bit (when not NULL) shall be
 *      the stream index at which the error was found.
 * @trace HLR-HAL-022
 */
can_rx_t can_decode_bits(const uint8_t *bits, uint16_t n, can_frame_t *f, uint16_t *err_bit)
{
    uint8_t u[BP_CAN_RAW_MAX];
    uint16_t nu = 0u;
    uint16_t i = 0u;
    uint16_t need = BP_CAN_TO_IDE;
    uint16_t dlc_end = 0u;
    uint8_t last = 0u;
    uint8_t run = 0u;
    uint8_t ext = 0u;
    can_rx_t st = CAN_RX_OK;

    if ((bits == NULL) || (f == NULL)) {
        st = CAN_RX_FORM;
    }
    while ((st == CAN_RX_OK) && (nu < need)) {
        if (i >= n) {
            st = CAN_RX_FORM;
        } else {
            uint8_t b = (bits[i] != 0u) ? 1u : 0u;
            if (run == BP_CAN_STUFF_RUN) {
                if (b == last) {
                    st = CAN_RX_STUFF;
                } else {
                    last = b;
                    run = 1u;
                    i++;
                }
            } else {
                run = ((run > 0u) && (b == last)) ? (uint8_t)(run + 1u) : 1u;
                last = b;
                u[nu] = b;
                nu++;
                i++;
                if ((nu == 1u) && (b != 0u)) {
                    st = CAN_RX_FORM;
                } else if (nu == BP_CAN_TO_IDE) {
                    ext = u[BP_CAN_IDX_IDE];
                    need = (ext != 0u) ? BP_CAN_TO_DLC_EXT : BP_CAN_TO_DLC_STD;
                    dlc_end = need;
                } else if ((dlc_end != 0u) && (nu == dlc_end)) {
                    uint8_t dlc = (uint8_t)get_bits(u, (uint16_t)(nu - BP_CAN_DLC_BITS), BP_CAN_DLC_BITS);
                    uint8_t rtr = (ext != 0u) ? u[BP_CAN_IDX_RTR_EXT] : u[BP_CAN_IDX_RTR_STD];
                    uint8_t nd = (rtr != 0u) ? 0u : ((dlc > BP_CAN_DATA_MAX) ? (uint8_t)BP_CAN_DATA_MAX : dlc);
                    need = (uint16_t)(need + (BP_BITS_PER_BYTE * nd) + BP_CAN_CRC_BITS);
                    dlc_end = 0u;
                } else {
                    /* identifier, control, data or CRC bit */
                }
            }
        }
    }
    if ((st == CAN_RX_OK) && (run == BP_CAN_STUFF_RUN)) {
        /* a stuff bit follows five equal bits at the end of the CRC sequence */
        if (i >= n) {
            st = CAN_RX_FORM;
        } else if (((bits[i] != 0u) ? 1u : 0u) == last) {
            st = CAN_RX_STUFF;
        } else {
            i++;
        }
    }
    if (st == CAN_RX_OK) {
        uint16_t crc_at = (uint16_t)(nu - BP_CAN_CRC_BITS);
        uint16_t crc = (uint16_t)get_bits(u, crc_at, BP_CAN_CRC_BITS);
        uint16_t k;
        if (((uint32_t)i + BP_CAN_TAIL_BITS) > (uint32_t)n) {
            st = CAN_RX_FORM;
        } else if (bits[i] == 0u) {
            st = CAN_RX_FORM;
        } else if (crc != hal_crc15_can_bits(u, crc_at)) {
            st = CAN_RX_CRC;
        } else {
            for (k = BP_CAN_ACK_DELIM; (k < BP_CAN_TAIL_BITS) && (st == CAN_RX_OK); k++) {
                if (bits[i + k] == 0u) {
                    st = CAN_RX_FORM;
                    i = (uint16_t)(i + k);
                }
            }
        }
    }
    if (st == CAN_RX_OK) {
        uint16_t k;
        uint16_t at = (ext != 0u) ? BP_CAN_IDX_DLC_EXT : BP_CAN_IDX_DLC_STD;
        uint8_t nd;
        f->ext = ext;
        f->id = get_bits(u, 1u, BP_CAN_ID_A_BITS);
        if (ext != 0u) {
            f->id = (f->id << BP_CAN_ID_B_BITS) | get_bits(u, BP_CAN_IDX_ID_B, BP_CAN_ID_B_BITS);
        }
        f->dlc = (uint8_t)get_bits(u, at, BP_CAN_DLC_BITS);
        nd = (uint8_t)(((uint16_t)(nu - BP_CAN_CRC_BITS) - (uint16_t)(at + BP_CAN_DLC_BITS)) / BP_BITS_PER_BYTE);
        for (k = 0u; k < BP_CAN_DATA_MAX; k++) {
            f->data[k] = (k < nd) ? (uint8_t)get_bits(u, (uint16_t)(at + BP_CAN_DLC_BITS + (BP_BITS_PER_BYTE * k)),
                                                      BP_BITS_PER_BYTE)
                                  : 0u;
        }
    }
    if (err_bit != NULL) {
        *err_bit = i;
    }
    return st;
}

/**
 * @brief Big-endian 16-bit value from two bytes.
 *
 * @llr LLR-HAL-CAN-010 can_get_u16 shall return byte 0 times 256 plus byte 1.
 * @trace HLR-HAL-022
 */
uint16_t can_get_u16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << BP_BITS_PER_BYTE) | (uint16_t)p[1]);
}

/**
 * @brief Store a 16-bit value big-endian.
 *
 * @llr LLR-HAL-CAN-011 can_put_u16 shall store the high byte of v in byte 0 and the low byte in
 *      byte 1.
 * @trace HLR-HAL-022
 */
void can_put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> BP_BITS_PER_BYTE);
    p[1] = (uint8_t)(v & BP_BYTE_MASK);
}
