/**
 * @file can.c
 * @brief CAN 2.0B frames, ARINC 825 identifiers and the CAN bit stream. See can.h.
 */
#include <stddef.h>

#include "can.h"
#include "crc.h"

/** Bits after the CRC sequence: CRC delimiter, ACK slot (dominant), ACK delimiter, end of frame. */
static const azos_u8 k_tail[BP_CAN_TAIL_BITS] = { 1u, 0u, 1u, 1u, 1u, 1u, 1u, 1u, 1u, 1u };

/**
 * @brief Build an ARINC 825 one-to-many identifier.
 *
 * @llr LLR-HAL-CAN-001 a825_id shall return LCC in bits 26-28, FID in bits 19-25, LCL in bit 17,
 *      PVT in bit 16, DOC in bits 2-15 and RCI in bits 0-1 (each field masked to its width, bit
 *      18 zero), or 0 for a NULL pointer.
 * @trace HLR-HAL-022
 */
azos_u32 a825_id(const a825_id_t *f)
{
    azos_u32 id = 0u;
    if (f != NULL) {
        id = (((azos_u32)f->lcc & BP_A825_LCC_MASK) << BP_A825_LCC_SHIFT) |
             (((azos_u32)f->fid & BP_A825_FID_MASK) << BP_A825_FID_SHIFT) |
             (((azos_u32)f->lcl & 1u) << BP_A825_LCL_SHIFT) | (((azos_u32)f->pvt & 1u) << BP_A825_PVT_SHIFT) |
             (((azos_u32)f->doc & BP_A825_DOC_MASK) << BP_A825_DOC_SHIFT) | ((azos_u32)f->rci & BP_A825_RCI_MASK);
    }
    return id;
}

/**
 * @brief Split an ARINC 825 one-to-many identifier into its fields.
 *
 * @llr LLR-HAL-CAN-002 a825_fields shall give the fields of LLR-HAL-CAN-001 from the identifier.
 * @trace HLR-HAL-022
 */
void a825_fields(azos_u32 id, a825_id_t *f)
{
    if (f != NULL) {
        f->lcc = (azos_u8)((id >> BP_A825_LCC_SHIFT) & BP_A825_LCC_MASK);
        f->fid = (azos_u8)((id >> BP_A825_FID_SHIFT) & BP_A825_FID_MASK);
        f->lcl = (azos_u8)((id >> BP_A825_LCL_SHIFT) & 1u);
        f->pvt = (azos_u8)((id >> BP_A825_PVT_SHIFT) & 1u);
        f->doc = (azos_u16)((id >> BP_A825_DOC_SHIFT) & BP_A825_DOC_MASK);
        f->rci = (azos_u8)(id & BP_A825_RCI_MASK);
    }
}

/**
 * @brief Append the low bits of a value, most significant first.
 *
 * @llr LLR-HAL-CAN-003 put_bits shall append the low n bits of v, most significant first, to the
 *      bit array at its count and advance the count.
 * @trace HLR-HAL-022
 */
static void put_bits(azos_u8 *u, azos_u16 *nu, azos_u32 v, azos_u8 n)
{
    azos_u8 i;
    for (i = n; i > 0u; i--) {
        u[*nu] = (azos_u8)((v >> (i - 1u)) & 1u);
        *nu = (azos_u16)(*nu + 1u);
    }
}

/**
 * @brief Read bits as an unsigned value, most significant first.
 *
 * @llr LLR-HAL-CAN-004 get_bits shall return the n bits from index at as an unsigned value, the
 *      first bit most significant.
 * @trace HLR-HAL-022
 */
static azos_u32 get_bits(const azos_u8 *u, azos_u16 at, azos_u8 n)
{
    azos_u32 v = 0u;
    azos_u8 i;
    for (i = 0u; i < n; i++) {
        v = (v << 1) | (azos_u32)u[at + i];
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
static azos_u16 raw_bits(const can_frame_t *f, azos_u8 *u)
{
    azos_u16 n = 0u;
    azos_u8 nd = (f->dlc > BP_CAN_DATA_MAX) ? (azos_u8)BP_CAN_DATA_MAX : f->dlc;
    azos_u8 k;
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
azos_u16 can_encode_bits(const can_frame_t *f, azos_u8 *bits, azos_u16 max)
{
    azos_u8 u[BP_CAN_RAW_MAX];
    azos_u16 nu;
    azos_u16 i;
    azos_u16 n = 0u;
    azos_u8 last = 0u;
    azos_u8 run = 0u;
    azos_bool ok = (f != NULL) && (bits != NULL);
    if (ok) {
        nu = raw_bits(f, u);
        for (i = 0u; ok && (i < nu); i++) {
            ok = (n < max);
            if (ok) {
                bits[n] = u[i];
                n++;
                run = ((run > 0u) && (u[i] == last)) ? (azos_u8)(run + 1u) : 1u;
                last = u[i];
                if (run == BP_CAN_STUFF_RUN) {
                    ok = (n < max);
                    if (ok) {
                        last = (azos_u8)(1u - last);
                        bits[n] = last;
                        n++;
                        run = 1u;
                    }
                }
            }
        }
        ok = ok && (((azos_u32)n + BP_CAN_TAIL_BITS) <= (azos_u32)max);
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
azos_u16 can_frame_bits(const can_frame_t *f)
{
    azos_u8 bits[BP_CAN_BITS_MAX];
    azos_u16 n = can_encode_bits(f, bits, (azos_u16)BP_CAN_BITS_MAX);
    return (n > 0u) ? (azos_u16)(n + BP_CAN_IFS_BITS) : 0u;
}

/**
 * @brief Worst-case bus time of a data frame in bit times.
 *
 * @llr LLR-HAL-CAN-008 can_frame_bits_max shall return g + 8 s + floor((g + 8 s - 1) / 4) + 13,
 *      where s = min(dlc, 8) and g = 54 for an extended frame and 34 for a standard frame
 *      (stuffable bits, the largest number of stuff bits, tail and intermission).
 * @trace HLR-HAL-022
 */
azos_u16 can_frame_bits_max(azos_u8 ext, azos_u8 dlc)
{
    azos_u16 s = (dlc > BP_CAN_DATA_MAX) ? (azos_u16)BP_CAN_DATA_MAX : (azos_u16)dlc;
    azos_u16 g = (ext != 0u) ? BP_CAN_STUFFABLE_EXT : BP_CAN_STUFFABLE_STD;
    azos_u16 len = (azos_u16)(g + (BP_BITS_PER_BYTE * s));
    return (azos_u16)(len + ((len - 1u) / BP_CAN_STUFF_DIV) + BP_CAN_TAIL_BITS + BP_CAN_IFS_BITS);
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
can_rx_t can_decode_bits(const azos_u8 *bits, azos_u16 n, can_frame_t *f, azos_u16 *err_bit)
{
    azos_u8 u[BP_CAN_RAW_MAX];
    azos_u16 nu = 0u;
    azos_u16 i = 0u;
    azos_u16 need = BP_CAN_TO_IDE;
    azos_u16 dlc_end = 0u;
    azos_u8 last = 0u;
    azos_u8 run = 0u;
    azos_u8 ext = 0u;
    can_rx_t st = CAN_RX_OK;

    if ((bits == NULL) || (f == NULL)) {
        st = CAN_RX_FORM;
    }
    while ((st == CAN_RX_OK) && (nu < need)) {
        if (i >= n) {
            st = CAN_RX_FORM;
        } else {
            azos_u8 b = (bits[i] != 0u) ? 1u : 0u;
            if (run == BP_CAN_STUFF_RUN) {
                if (b == last) {
                    st = CAN_RX_STUFF;
                } else {
                    last = b;
                    run = 1u;
                    i++;
                }
            } else {
                run = ((run > 0u) && (b == last)) ? (azos_u8)(run + 1u) : 1u;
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
                    azos_u8 dlc = (azos_u8)get_bits(u, (azos_u16)(nu - BP_CAN_DLC_BITS), BP_CAN_DLC_BITS);
                    azos_u8 rtr = (ext != 0u) ? u[BP_CAN_IDX_RTR_EXT] : u[BP_CAN_IDX_RTR_STD];
                    azos_u8 nd = (rtr != 0u) ? 0u : ((dlc > BP_CAN_DATA_MAX) ? (azos_u8)BP_CAN_DATA_MAX : dlc);
                    need = (azos_u16)(need + (BP_BITS_PER_BYTE * nd) + BP_CAN_CRC_BITS);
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
        azos_u16 crc_at = (azos_u16)(nu - BP_CAN_CRC_BITS);
        azos_u16 crc = (azos_u16)get_bits(u, crc_at, BP_CAN_CRC_BITS);
        azos_u16 k;
        if (((azos_u32)i + BP_CAN_TAIL_BITS) > (azos_u32)n) {
            st = CAN_RX_FORM;
        } else if (bits[i] == 0u) {
            st = CAN_RX_FORM;
        } else if (crc != hal_crc15_can_bits(u, crc_at)) {
            st = CAN_RX_CRC;
        } else {
            for (k = BP_CAN_ACK_DELIM; (k < BP_CAN_TAIL_BITS) && (st == CAN_RX_OK); k++) {
                if (bits[i + k] == 0u) {
                    st = CAN_RX_FORM;
                    i = (azos_u16)(i + k);
                }
            }
        }
    }
    if (st == CAN_RX_OK) {
        azos_u16 k;
        azos_u16 at = (ext != 0u) ? BP_CAN_IDX_DLC_EXT : BP_CAN_IDX_DLC_STD;
        azos_u8 nd;
        f->ext = ext;
        f->id = get_bits(u, 1u, BP_CAN_ID_A_BITS);
        if (ext != 0u) {
            f->id = (f->id << BP_CAN_ID_B_BITS) | get_bits(u, BP_CAN_IDX_ID_B, BP_CAN_ID_B_BITS);
        }
        f->dlc = (azos_u8)get_bits(u, at, BP_CAN_DLC_BITS);
        nd = (azos_u8)(((azos_u16)(nu - BP_CAN_CRC_BITS) - (azos_u16)(at + BP_CAN_DLC_BITS)) / BP_BITS_PER_BYTE);
        for (k = 0u; k < BP_CAN_DATA_MAX; k++) {
            f->data[k] = (k < nd) ? (azos_u8)get_bits(u, (azos_u16)(at + BP_CAN_DLC_BITS + (BP_BITS_PER_BYTE * k)),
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
azos_u16 can_get_u16(const azos_u8 *p)
{
    return (azos_u16)(((azos_u16)p[0] << BP_BITS_PER_BYTE) | (azos_u16)p[1]);
}

/**
 * @brief Store a 16-bit value big-endian.
 *
 * @llr LLR-HAL-CAN-011 can_put_u16 shall store the high byte of v in byte 0 and the low byte in
 *      byte 1.
 * @trace HLR-HAL-022
 */
void can_put_u16(azos_u8 *p, azos_u16 v)
{
    p[0] = (azos_u8)(v >> BP_BITS_PER_BYTE);
    p[1] = (azos_u8)(v & BP_BYTE_MASK);
}
