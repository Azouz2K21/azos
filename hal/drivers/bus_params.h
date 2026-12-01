/* GENERATED from params/hal_bus.ini by tools/gen_params.py - do not edit. */
/**
 * @file bus_params.h
 * @brief Parameters of the avionics data buses: protocol formats, the message catalogue of the
 *        interface control document (docs/icd/avionics-buses.md), scalings, rates, timeouts, device
 *        registers, continuous built-in test limits and the HAL bus fault codes.
 *
 * Every constant of the bus drivers (hal/drivers) and of the SITL bus HAL (hal/sitl/hal_sitl_bus.c)
 * is defined here with its unit and meaning. The simulator's device models use the same
 * catalogue (sim/devices/dev_params.h holds the simulator-only values). Real literals are float.
 * Requirements: HLR-HAL-020 to HLR-HAL-039.
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/hal_bus.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-HAL-BUS-001 bus_params.h shall define each parameter of params/hal_bus.ini with the
 *      value and type written there, and the compilation shall stop when an integer parameter is
 *      outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef BUS_PARAMS_H
#define BUS_PARAMS_H

#include "azos/azos_types.h"

/* ---- General --------------------------------------------------------------------------------- */

/**
 * Bits in a byte.
 *
 * Source: definition. Status: imported.
 */
#define BP_BITS_PER_BYTE 8u

/**
 * Mask of the low byte, mask.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_BYTE_MASK 0xFFu

/**
 * Most significant bit of a byte, count.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_BYTE_MSB 0x80u

/**
 * Offset of the second byte of a multi-byte field.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_BYTE1 1u

/**
 * Offset of the third byte of a multi-byte field.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_BYTE2 2u

/**
 * Mask of the low nibble, mask.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_NIBBLE_MASK 0x0Fu

/**
 * Bits in a nibble, bits.
 *
 * Source: definition. Status: imported.
 */
#define BP_NIBBLE_BITS 4u

/**
 * Bits in a 16-bit word, bits.
 *
 * Source: definition. Status: imported.
 */
#define BP_WORD16_BITS 16u

/**
 * Bits in a 32-bit word, bits.
 *
 * Source: definition. Status: imported.
 */
#define BP_WORD32_BITS 32u

/**
 * Microseconds per millisecond.
 *
 * Source: definition. Status: assumed.
 */
#define BP_US_PER_MS 1000u

/**
 * Microseconds per second.
 *
 * Source: definition. Status: assumed.
 */
#define BP_US_PER_SEC 1000000u

/**
 * Percent per unit.
 *
 * integer. Source: definition. Status: assumed.
 */
#define BP_PCT_U 100u

/**
 * Saturation of 8-bit counters.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_COUNT_MAX 255u

/**
 * Percent per unit, %.
 *
 * Source: definition. Status: imported.
 */
#define BP_PCT 100.0f

/**
 * Metres per foot.
 *
 * Source: definition. Status: assumed.
 */
#define BP_FT_TO_M 0.3048f

/**
 * Metres per second per knot.
 *
 * Source: definition. Status: assumed.
 */
#define BP_KT_TO_MPS 0.514444444f

/**
 * Metres per second per foot per minute.
 *
 * Source: definition. Status: assumed.
 */
#define BP_FPM_TO_MPS 0.00508f

/**
 * Two pi, rad.
 *
 * Source: definition. Status: imported.
 */
#define BP_TWO_PI_F 6.28318531f

/**
 * Radians per degree.
 *
 * Source: definition. Status: assumed.
 */
#define BP_DEG_TO_RAD 0.0174532925f

/**
 * Standard gravity, m/s^2 per g.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_G_MPS2 9.80665f

/**
 * One half.
 *
 * rounding. Source: definition. Status: assumed.
 */
#define BP_HALF 0.5f

/**
 * Tenths per unit.
 *
 * fault details. Source: definition. Status: assumed.
 */
#define BP_TENTHS 10.0f

/* ---- CRC parameters (catalogue model: width, poly, init, refin, refout, xorout) -------------- */

/**
 * CRC-8/SAE-J1850 polynomial x^8+x^4+x^3+x^2+1.
 *
 * Source: standard: CRC-8/SAE-J1850 polynomial x^8+x^4+x^3+x^2+1. Status: assumed.
 */
#define BP_CRC8_POLY 0x1Du

/**
 * CRC-8/SAE-J1850 initial register.
 *
 * Source: standard: CRC-8/SAE-J1850 initial register. Status: imported.
 */
#define BP_CRC8_INIT 0xFFu

/**
 * CRC-8/SAE-J1850 final XOR.
 *
 * Source: standard: CRC-8/SAE-J1850 final XOR. Status: assumed.
 */
#define BP_CRC8_XOROUT 0xFFu

/**
 * CRC-15/CAN polynomial x^15+x^14+x^10+x^8+x^7+x^4+x^3+1.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CRC15_POLY 0x4599u

/**
 * CRC-15 register mask, mask.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CRC15_MASK 0x7FFFu

/**
 * CRC-15 register top bit position.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CRC15_TOP 14u

/**
 * CRC-16/CCITT polynomial x^16+x^12+x^5+1.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CRC16_POLY 0x1021u

/**
 * CRC-16/CCITT-FALSE initial register.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CRC16_INIT 0xFFFFu

/**
 * CRC-16 register top bit.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CRC16_TOP 0x8000u

/* ---- ARINC 429 word format (integer bit = ARINC bit - 1) ------------------------------------- */

/**
 * Bits 0-7: label, bit-reversed.
 *
 * Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status: imported.
 */
#define BP_A429_LABEL_MASK 0xFFu

/**
 * Bits 8-9: SDI, bit.
 *
 * Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status: imported.
 */
#define BP_A429_SDI_SHIFT 8u

/**
 * SDI field mask, mask.
 *
 * Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status: imported.
 */
#define BP_A429_SDI_MASK 3u

/**
 * Bits 8-28: SDI and data, mask.
 *
 * 20-bit BNR fields use bits 8-9. Source: standard: ARINC 429 word format (integer bit = ARINC bit
 * - 1). Status: imported.
 */
#define BP_A429_DATA_MASK 0x1FFFFF00u

/**
 * Bits 29-30: SSM, bit.
 *
 * Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status: imported.
 */
#define BP_A429_SSM_SHIFT 29u

/**
 * SSM field mask, mask.
 *
 * Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status: imported.
 */
#define BP_A429_SSM_MASK 3u

/**
 * Bit 31: parity, set for odd parity.
 *
 * Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status: imported.
 */
#define BP_A429_PARITY 0x80000000u

/**
 * BNR sign bit.
 *
 * ARINC bit 29. Source: standard: ARINC bit 29. Status: imported.
 */
#define BP_A429_SIGN_BIT 28u

/**
 * Largest BNR significant bits.
 *
 * Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status: imported.
 */
#define BP_A429_SIG_MAX 20u

/**
 * Discrete words: first data bit.
 *
 * ARINC bit 11. Source: standard: ARINC bit 11. Status: imported.
 */
#define BP_A429_DIS_LSB 10u

/**
 * BCD digit 0 (most significant, 3 bits) at bits 26-28, bit.
 *
 * Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status: imported.
 */
#define BP_A429_BCD_MSD_SHIFT 26u

/**
 * BCD digit 0 mask, mask.
 *
 * Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status: imported.
 */
#define BP_A429_BCD_MSD_MASK 7u

/**
 * BCD digit 1-4 mask, mask.
 *
 * Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status: imported.
 */
#define BP_A429_BCD_DIGIT_MASK 15u

/**
 * Largest valid BCD digit.
 *
 * Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status: assumed.
 */
#define BP_A429_BCD_MAX_DIGIT 9u

/**
 * Largest number of BCD digits, count.
 *
 * Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status: imported.
 */
#define BP_A429_BCD_DIGITS 5u

/**
 * Bit times per word on the bus: 32 bits and a 4-bit gap, bits.
 *
 * Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status: imported.
 */
#define BP_A429_WORD_BITS 36u

/**
 * BNR SSM failure warning.
 *
 * Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status: imported.
 */
#define BP_A429_SSM_FW 0u

/**
 * BNR SSM no computed data.
 *
 * Source: analysis: BNR SSM no computed data. Status: imported.
 */
#define BP_A429_SSM_NCD 1u

/**
 * BNR SSM functional test.
 *
 * Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status: imported.
 */
#define BP_A429_SSM_FT 2u

/**
 * BNR SSM normal operation.
 *
 * Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status: imported.
 */
#define BP_A429_SSM_NO 3u

/**
 * Discrete and BCD SSM: normal.
 *
 * plus. Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status: imported.
 */
#define BP_A429_DIS_NO 0u

/**
 * Discrete and BCD SSM: no computed data.
 *
 * Source: analysis: Discrete and BCD SSM: no computed data. Status: imported.
 */
#define BP_A429_DIS_NCD 1u

/**
 * Discrete and BCD SSM: functional test.
 *
 * Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status: imported.
 */
#define BP_A429_DIS_FT 2u

/**
 * Discrete SSM: failure warning.
 *
 * BCD: minus. Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status:
 * imported.
 */
#define BP_A429_DIS_FW 3u

/**
 * BCD SSM: plus, north, east, right, to, above.
 *
 * Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status: imported.
 */
#define BP_A429_BCD_PLUS 0u

/**
 * BCD SSM: minus, south, west, left, from, below.
 *
 * Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status: imported.
 */
#define BP_A429_BCD_MINUS 3u

/**
 * Catalogue format: binary.
 *
 * Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status: imported.
 */
#define BP_A429_FMT_BNR 0u

/**
 * Catalogue format: binary-coded decimal.
 *
 * Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status: imported.
 */
#define BP_A429_FMT_BCD 1u

/**
 * Catalogue format: discrete bits.
 *
 * Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status: imported.
 */
#define BP_A429_FMT_DIS 2u

/**
 * Catalogue format: fine part of a position.
 *
 * unsigned field. Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status:
 * imported.
 */
#define BP_A429_FMT_FINE 3u

/**
 * Label corruption used by fault injection.
 *
 * XOR, octal. Source: standard: ARINC 429 word format (integer bit = ARINC bit - 1). Status:
 * imported.
 */
#define BP_A429_LABEL_FAULT 0200u

/* ---- CAN 2.0B frame format and ARINC 825 identifier ------------------------------------------ */

/**
 * Largest data length of a classic CAN frame, bytes.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_CAN_DATA_MAX 8u

/**
 * Bit buffer for one frame stream.
 *
 * longest: 157 bits. Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status:
 * imported.
 */
#define BP_CAN_BITS_MAX 160u

/**
 * Intermission between frames, bit times.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_CAN_IFS_BITS 3u

/**
 * Equal bits after which a stuff bit is inserted.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_CAN_STUFF_RUN 5u

/**
 * Base identifier bits, bits.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_CAN_ID_A_BITS 11u

/**
 * Identifier extension bits, bits.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_CAN_ID_B_BITS 18u

/**
 * Data length code bits, bits.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_CAN_DLC_BITS 4u

/**
 * CRC sequence bits, bits.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_CAN_CRC_BITS 15u

/**
 * CRC delimiter, ACK slot, ACK delimiter and 7 end-of-frame bits, bits.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_CAN_TAIL_BITS 10u

/**
 * Unstuffed bits SOF..CRC, extended frame with 8 bytes.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_CAN_RAW_MAX 118u

/**
 * Unstuffed index of RTR, standard frame.
 *
 * Source: standard: Unstuffed index of RTR, standard frame. Status: imported.
 */
#define BP_CAN_IDX_RTR_STD 12u

/**
 * Unstuffed index of IDE.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_CAN_IDX_IDE 13u

/**
 * Unstuffed index of the identifier extension.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_CAN_IDX_ID_B 14u

/**
 * Unstuffed index of RTR, extended frame.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_CAN_IDX_RTR_EXT 32u

/**
 * Unstuffed index of the DLC, standard frame.
 *
 * Source: standard: Unstuffed index of the DLC, standard frame. Status: imported.
 */
#define BP_CAN_IDX_DLC_STD 15u

/**
 * Unstuffed index of the DLC, extended frame.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_CAN_IDX_DLC_EXT 35u

/**
 * Unstuffed bits up to and including IDE.
 *
 * Source: definition. Status: imported.
 */
#define BP_CAN_TO_IDE 14u

/**
 * Unstuffed bits up to the end of the DLC, standard frame.
 *
 * Source: definition. Status: imported.
 */
#define BP_CAN_TO_DLC_STD 19u

/**
 * Unstuffed bits up to the end of the DLC, extended frame.
 *
 * Source: definition. Status: imported.
 */
#define BP_CAN_TO_DLC_EXT 39u

/**
 * Stuffable bits besides data, standard frame.
 *
 * Source: standard: Stuffable bits besides data, standard frame. Status: imported.
 */
#define BP_CAN_STUFFABLE_STD 34u

/**
 * Stuffable bits besides data, extended frame.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_CAN_STUFFABLE_EXT 54u

/**
 * Worst case: one stuff bit per 4 bits after the first.
 *
 * Source: analysis: Worst case: one stuff bit per 4 bits after the first. Status: imported.
 */
#define BP_CAN_STUFF_DIV 4u

/**
 * SRR and IDE of an extended frame.
 *
 * both recessive. Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status:
 * assumed.
 */
#define BP_CAN_SRR_IDE 3u

/**
 * Bits of SRR and IDE, bits.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_CAN_SRR_IDE_BITS 2u

/**
 * RTR, r1, r0 (extended) or RTR, IDE, r0 (standard), all dominant, bits.
 *
 * Source: standard. Status: imported.
 */
#define BP_CAN_CTRL_BITS 3u

/**
 * Index of the ACK delimiter after the CRC sequence.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_CAN_ACK_DELIM 2u

/**
 * LCC: bits 26-28, bit.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_A825_LCC_SHIFT 26u

/**
 * LCC mask, mask.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_A825_LCC_MASK 7u

/**
 * FID: bits 19-25, bit.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_A825_FID_SHIFT 19u

/**
 * FID mask, mask.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_A825_FID_MASK 0x7Fu

/**
 * LCL: bit 17, bit.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_A825_LCL_SHIFT 17u

/**
 * PVT: bit 16, bit.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_A825_PVT_SHIFT 16u

/**
 * DOC: bits 2-15, bit.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_A825_DOC_SHIFT 2u

/**
 * DOC mask, mask.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_A825_DOC_MASK 0x3FFFu

/**
 * RCI: bits 0-1, mask.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_A825_RCI_MASK 3u

/**
 * Logical channel: exception event.
 *
 * highest priority. Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status:
 * imported.
 */
#define BP_A825_LCC_EEC 0u

/**
 * Logical channel: normal operation.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_A825_LCC_NOC 2u

/**
 * Logical channel: node service.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_A825_LCC_NSC 4u

/**
 * Logical channel: test and maintenance.
 *
 * Source: standard: CAN 2.0B frame format and ARINC 825 identifier. Status: imported.
 */
#define BP_A825_LCC_TMC 6u

/* ---- End-to-end protection (CAN payloads) ---------------------------------------------------- */

/**
 * Payload byte holding the CRC-8.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_E2E_CRC_BYTE 0u

/**
 * Payload byte holding the counter (low nibble) and flags.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_E2E_CTR_BYTE 1u

/**
 * First data byte.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_E2E_DATA_BYTE 2u

/**
 * Shortest protected payload, bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_E2E_MIN_LEN 2u

/**
 * Data ID bytes covered by the CRC, bytes.
 *
 * low byte first. Source: assumed. Status: assumed.
 */
#define BP_E2E_ID_BYTES 2u

/**
 * Counter range 0..14.
 *
 * 15 never sent. Source: assumed. Status: assumed.
 */
#define BP_E2E_COUNTER_MAX 14u

/**
 * Counter modulus.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_E2E_COUNTER_MOD 15u

/**
 * Message flags in the high nibble of byte 1, mask.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_E2E_FLAGS_MASK 0xF0u

/**
 * Largest accepted counter jump.
 *
 * one message lost. Source: assumed. Status: assumed.
 */
#define BP_E2E_MAX_DELTA 2u

/**
 * Data ID = DOC | RCI << 14, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_E2E_ID_RCI_SHIFT 14u

/* ---- HDLC framing of the cross-channel data link --------------------------------------------- */

/**
 * Frame delimiter.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_HDLC_FLAG 0x7Eu

/**
 * Control escape.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_HDLC_ESC 0x7Du

/**
 * An escaped byte is XORed with this value.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_HDLC_XOR 0x20u

/**
 * Control field: unnumbered information frame.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_HDLC_CTRL_UI 0x03u

/**
 * Address field: 0xA0 + sending lane.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_HDLC_ADDR_BASE 0xA0u

/**
 * Address, control and channel bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_HDLC_HDR 3u

/**
 * Index of the address byte.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_HDLC_IDX_ADDR 0u

/**
 * Index of the control byte.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_HDLC_IDX_CTRL 1u

/**
 * Index of the channel byte.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_HDLC_IDX_CH 2u

/**
 * Frame check sequence: CRC-32, least significant byte first.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_HDLC_FCS 4u

/**
 * Largest message (HAL_CCDL_MAX), bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_HDLC_INFO_MAX 256u

/**
 * Unstuffed frame: header, message and FCS, bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_HDLC_RAW_MAX 263u

/**
 * Stuffed frame with two flags, bytes.
 *
 * every byte escaped. Source: assumed. Status: assumed.
 */
#define BP_HDLC_WIRE_MAX 528u

/**
 * Flags per frame.
 *
 * opening and closing. Source: assumed. Status: assumed.
 */
#define BP_HDLC_FLAGS 2u

/**
 * Wire bytes per frame byte at worst.
 *
 * every byte escaped. Source: assumed. Status: assumed.
 */
#define BP_HDLC_STUFF_MAX 2u

/* ---- Bus rates ------------------------------------------------------------------------------- */

/**
 * ARINC 429 high speed, bit/s.
 *
 * Source: standard: ARINC 429 high speed, bit/s. Status: imported.
 */
#define BP_A429_HS_BPS 100000u

/**
 * ARINC 429 low speed, bit/s.
 *
 * Source: standard: ARINC 429 low speed, bit/s. Status: imported.
 */
#define BP_A429_LS_BPS 12500u

/**
 * Lane actuator bus CAN-A (MCE channels only), bit/s.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CAN_A_BPS 1000000u

/**
 * Lane engine and airframe bus CAN-B (EIU, DMU, FQU, MDL), bit/s.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CAN_B_BPS 500000u

/**
 * CCDL RS-422 link, bit/s.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CCDL_BPS 10000000u

/**
 * UART 8N1: start, 8 data, stop.
 *
 * Source: definition. Status: imported.
 */
#define BP_CCDL_BITS_PER_BYTE 10u

/**
 * IMU SPI clock in burst mode, Hz.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_SPI_IMU_HZ 2000000u

/**
 * Analogue-input ADC SPI clock, Hz.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_SPI_AIN_HZ 8000000u

/**
 * Magnetometer SPI clock, Hz.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_SPI_MAG_HZ 1000000u

/**
 * Board I2C clock (fast mode), Hz.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_I2C_HZ 400000u

/**
 * I2C: 8 data bits and the acknowledge bit.
 *
 * Source: definition. Status: imported.
 */
#define BP_I2C_BITS_PER_BYTE 9u

/**
 * I2C: START and STOP conditions, bits.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_I2C_FRAME_BITS 2u

/**
 * Each lane sends its sensor and command messages once per minor frame, us.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CCDL_PERIOD_US 6250u

/**
 * Design limit of the worst-case load of every bus and link, %.
 *
 * Source: design: Design limit of the worst-case load of every bus and link, %. Status: imported.
 */
#define BP_BUS_LOAD_MAX_PCT 50u

/* ---- ARINC 429 receivers and transmitter of a lane ------------------------------------------- */

/**
 * Receiver 0: AHRS, high speed.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: assumed.
 */
#define BP_A429_CH_AHRS 0u

/**
 * Receiver 1: air data computer, high speed.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: assumed.
 */
#define BP_A429_CH_ADC 1u

/**
 * Receiver 2: radar altimeter, low speed.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: assumed.
 */
#define BP_A429_CH_RA 2u

/**
 * Receiver 3: GNSS receiver, high speed.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: assumed.
 */
#define BP_A429_CH_GNSS 3u

/**
 * Receiver 4: wrap-around of the lane's own transmitter.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: assumed.
 */
#define BP_A429_CH_WRAP 4u

/**
 * Receivers per lane.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: assumed.
 */
#define BP_A429_RX_CH 5u

/**
 * Receive FIFO per receiver, words.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_A429_FIFO 32u

/**
 * Transmit FIFO, words.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_A429_TX_FIFO 8u

/**
 * SDI of lane A's LRU (installation 1); lane B 2, lane C 3.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: assumed.
 */
#define BP_A429_SDI_BASE 1u

/**
 * Pitch angle, BNR, deg, + nose up.
 *
 * Source: definition. Status: assumed.
 */
#define BP_L_PITCH 0324u

/**
 * Roll angle, BNR, deg, + right wing down.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: assumed.
 */
#define BP_L_ROLL 0325u

/**
 * True heading, BNR, deg, -180..180.
 *
 * 0..360 clockwise. Source: standard: ARINC 429 receivers and transmitter of a lane. Status:
 * imported.
 */
#define BP_L_THDG 0314u

/**
 * Pitch and roll significant bits.
 *
 * Source: definition. Status: imported.
 */
#define BP_ATT_SIG 14u

/**
 * Pitch and roll resolution, deg (180 / 2^14).
 *
 * Source: definition. Status: imported.
 */
#define BP_ATT_RES 0.010986328f

/**
 * Heading significant bits.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_HDG_SIG 15u

/**
 * Heading resolution, deg (180 / 2^15).
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_HDG_RES 0.005493164f

/**
 * Pitch and roll transmit interval, us (100 Hz).
 *
 * Source: definition. Status: imported.
 */
#define BP_ATT_PERIOD_US 10000u

/**
 * Heading transmit interval, us (50 Hz).
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_HDG_PERIOD_US 20000u

/**
 * Pressure altitude, BNR, ft.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_L_PALT 0203u

/**
 * Computed airspeed, BNR, kt.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_L_CAS 0206u

/**
 * Altitude rate, BNR, ft/min, + up.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: assumed.
 */
#define BP_L_ALT_RATE 0212u

/**
 * Pressure altitude significant bits.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_PALT_SIG 17u

/**
 * Pressure altitude resolution, ft.
 *
 * range 131072. Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_PALT_RES 1.0f

/**
 * Computed airspeed significant bits.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_CAS_SIG 14u

/**
 * Computed airspeed resolution, kt.
 *
 * range 1024. Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_CAS_RES 0.0625f

/**
 * Altitude rate significant bits.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_ALTR_SIG 11u

/**
 * Altitude rate resolution, ft/min.
 *
 * range 32768. Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_ALTR_RES 16.0f

/**
 * Computed air data interval, us (50 Hz).
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_ADC_PERIOD_US 20000u

/**
 * Total (pitot) pressure, BNR, hPa.
 *
 * mbar. Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_L_PT 0242u

/**
 * Static pressure, uncorrected, BNR, hPa.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_L_PS 0246u

/**
 * Total air temperature, BNR, deg C.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_L_TAT 0211u

/**
 * Pitot probe heater current, BNR, A.
 *
 * Source: definition. Status: imported.
 */
#define BP_L_PITOT_HEAT 0263u

/**
 * Air temperature probe heater current, BNR, A.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_L_TAT_HEAT 0264u

/**
 * Pressure significant bits.
 *
 * sign in bit 29, data bits 9-28. Source: standard: ARINC 429 receivers and transmitter of a lane.
 * Status: imported.
 */
#define BP_PRESS_SIG 20u

/**
 * Pressure resolution, hPa.
 *
 * range 2048 hPa; 0.195 Pa. Source: standard: ARINC 429 receivers and transmitter of a lane.
 * Status: imported.
 */
#define BP_PRESS_RES 0.001953125f

/**
 * Air temperature significant bits.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_TEMP_SIG 11u

/**
 * Air temperature resolution, deg C.
 *
 * range 512. Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_TEMP_RES 0.25f

/**
 * Heater current significant bits.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_HEAT_SIG 12u

/**
 * Heater current resolution, A.
 *
 * range 32 A. Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_HEAT_RES 0.0078125f

/**
 * Pressure interval, us (50 Hz).
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_PRESS_PERIOD_US 20000u

/**
 * Air temperature interval, us (10 Hz).
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_TEMP_PERIOD_US 100000u

/**
 * Heater current interval, us (5 Hz).
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_HEAT_PERIOD_US 200000u

/**
 * Pascal per hectopascal.
 *
 * Source: definition. Status: assumed.
 */
#define BP_HPA_TO_PA 100.0f

/**
 * Radio height, BNR, ft.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_L_RALT 0164u

/**
 * Radio height significant bits.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_RALT_SIG 16u

/**
 * Radio height resolution, ft.
 *
 * range 8192. Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_RALT_RES 0.125f

/**
 * Radio height interval, us.
 *
 * 50 Hz, low speed. Source: standard: ARINC 429 receivers and transmitter of a lane. Status:
 * imported.
 */
#define BP_RALT_PERIOD_US 20000u

/**
 * GNSS latitude: top 21 bits of the position code, BNR 20 + sign.
 *
 * no SDI. Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_L_GLAT 0110u

/**
 * GNSS longitude: top 21 bits of the position code.
 *
 * no SDI. Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_L_GLON 0111u

/**
 * GNSS latitude fine: next 11 bits of the position code.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_L_GLAT_F 0120u

/**
 * GNSS longitude fine.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: assumed.
 */
#define BP_L_GLON_F 0121u

/**
 * GNSS altitude (MSL), BNR, 20 bits, ft.
 *
 * no SDI. Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_L_GALT 0076u

/**
 * GNSS north-south velocity, BNR, kt, + north.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: assumed.
 */
#define BP_L_GVNS 0166u

/**
 * GNSS east-west velocity, BNR, kt, + east.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: assumed.
 */
#define BP_L_GVEW 0174u

/**
 * GNSS vertical velocity, BNR, ft/min, + up.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: assumed.
 */
#define BP_L_GVZ 0165u

/**
 * UTC hours, minutes, tenths of minutes, BCD.
 *
 * 5 digits. Source: standard: ARINC 429 receivers and transmitter of a lane. Status: assumed.
 */
#define BP_L_UTC 0125u

/**
 * Coarse latitude and longitude significant bits.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_POS_SIG 20u

/**
 * Fine latitude and longitude bits, bits.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_POS_FINE_BITS 11u

/**
 * Integer bit of the least significant fine bit.
 *
 * bits 18-28. Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_POS_FINE_LSB 18u

/**
 * Fine part of the 32-bit position code, mask.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_POS_FINE_MASK 0x7FFu

/**
 * GNSS altitude significant bits.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_GALT_SIG 20u

/**
 * GNSS altitude resolution, ft.
 *
 * range 131072. Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_GALT_RES 0.125f

/**
 * Horizontal velocity significant bits.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_GVH_SIG 15u

/**
 * Horizontal velocity resolution, kt.
 *
 * range 4096. Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_GVH_RES 0.125f

/**
 * Vertical velocity significant bits.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_GVZ_SIG 15u

/**
 * Vertical velocity resolution, ft/min.
 *
 * range 32768. Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_GVZ_RES 1.0f

/**
 * UTC BCD digits: h h m m tenth.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: assumed.
 */
#define BP_UTC_DIGITS 5u

/**
 * GNSS fix output interval, us (10 Hz).
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_GNSS_PERIOD_US 100000u

/**
 * UTC output interval, us (1 Hz).
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_UTC_PERIOD_US 1000000u

/**
 * All words of one fix arrive within this time, us.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_GNSS_BURST_US 5000u

/**
 * Radians per position code count (pi / 2^31), rad.
 *
 * Source: definition. Status: imported.
 */
#define BP_POS_LSB_RAD 1.46291808e-9f

/**
 * Navigation origin latitude 52 deg N as a position code.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_NAV_LAT0_CODE 620622816

/**
 * Navigation origin longitude 5 deg E as a position code.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_NAV_LON0_CODE 59652323

/**
 * Mean Earth radius of the local projection, m.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_EARTH_R_M 6371008.8f

/**
 * cos(52 deg): metres east per metre of longitude arc.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: assumed.
 */
#define BP_COS_LAT0 0.615661475f

/**
 * FCC maintenance word: CBIT result page, discrete.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_L_MAINT 0350u

/**
 * Maintenance word interval, us.
 *
 * 20 Hz: each page at 10 Hz. Source: standard: ARINC 429 receivers and transmitter of a lane.
 * Status: imported.
 */
#define BP_MAINT_PERIOD_US 50000u

/**
 * Sequence counter in data bits 0-1, mask.
 *
 * +1 every word. Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_MAINT_SEQ_MASK 3u

/**
 * Page number in data bit 2, bit.
 *
 * 0: tests 0-15, 1: tests 16-31. Source: standard: ARINC 429 receivers and transmitter of a lane.
 * Status: imported.
 */
#define BP_MAINT_PAGE_SHIFT 2u

/**
 * Page number field, mask.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_MAINT_PAGE_MASK 1u

/**
 * Pages sent in turn.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: assumed.
 */
#define BP_MAINT_PAGES 2u

/**
 * CBIT failure bits of the page from data bit 3, bit.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_MAINT_FAIL_SHIFT 3u

/**
 * CBIT failure bits per page (16), mask.
 *
 * Source: standard: ARINC 429 receivers and transmitter of a lane. Status: imported.
 */
#define BP_MAINT_FAIL_MASK 0xFFFFu

/**
 * CBIT tests per page.
 *
 * page p carries tests 16 p .. 16 p + 15. Source: standard: ARINC 429 receivers and transmitter of
 * a lane. Status: assumed.
 */
#define BP_MAINT_PAGE_TESTS 16u

/**
 * Data bits of the maintenance word, bits.
 *
 * sequence, page, 16 results. Source: standard: ARINC 429 receivers and transmitter of a lane.
 * Status: imported.
 */
#define BP_MAINT_DATA_BITS 19u

/**
 * Timeout in transmit intervals.
 *
 * two words may be lost. Source: standard: ARINC 429 receivers and transmitter of a lane. Status:
 * assumed.
 */
#define BP_TMO_PERIODS 3u

/* ---- CAN message catalogue ------------------------------------------------------------------- */

/*
 * Each lane has two CAN buses, both ARINC 825 one-to-many identifiers (LCC = NOC, LCL = 1, PVT = 0,
 * RCI = lane), data big-endian, E2E bytes 0-1: CAN-A (BP_CAN_A, 1 Mbit/s): the actuator bus, the
 * lane channel of each actuator MCE only; CAN-B (BP_CAN_B, 500 kbit/s): the engine and airframe
 * bus, the engine interface units (EIU), drive-train monitoring unit (DMU), fuel quantity unit
 * (FQU) and mission data loader (MDL). Worst-case load of each bus from this table:
 * bus_can_load_pct() (limit BP_BUS_LOAD_MAX_PCT).
 */

/**
 * CAN buses per lane.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_CAN_BUSES 2u

/**
 * Bus index of CAN-A, the actuator bus.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_CAN_A 0u

/**
 * Bus index of CAN-B, the engine and airframe bus.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_CAN_B 1u

/* ---- CAN message catalogue (bus CAN-x of lane x: 1 Mbit/s, ARINC 825 one-to-many identifiers, LCC = NOC, LCL = 1, PVT = 0, RCI = lane, data big-endian, E2E bytes 0-1) ---- */

/**
 * Function code of the flight control computer.
 *
 * ATA 27. Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825.
 * Status: imported.
 */
#define BP_FID_FCC 27u

/**
 * Function code of the fuel quantity unit.
 *
 * ATA 28. Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825.
 * Status: imported.
 */
#define BP_FID_FQU 28u

/**
 * Function code of the mission data loader.
 *
 * ATA 46. Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825.
 * Status: imported.
 */
#define BP_FID_MDL 46u

/**
 * Function code of the drive-train monitoring unit.
 *
 * ATA 63. Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825.
 * Status: imported.
 */
#define BP_FID_DMU 63u

/**
 * Function code of the actuator motor control electronics.
 *
 * ATA 67. Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825.
 * Status: imported.
 */
#define BP_FID_MCE 67u

/**
 * Function code of the engine interface units.
 *
 * ATA 73. Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825.
 * Status: imported.
 */
#define BP_FID_EIU 73u

/**
 * Local bit set: lane buses are never gatewayed.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_CAN_LCL 1u

/**
 * CAN-A, FCC -> MCE: servo command (position, engage, reset), + actuator.
 *
 * 0 FWD .. 3 TAIL. Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC
 * 825. Status: imported.
 */
#define BP_DOC_ACT_CMD 0x200u

/**
 * CAN-A, MCE -> FCC: status 1 (LVDT position, command echo, current), + actuator.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_DOC_ACT_STS1 0x280u

/**
 * CAN-A, MCE -> FCC: status 2 (discretes, BIT word, state and link), + actuator.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_DOC_ACT_STS2 0x2A0u

/**
 * CAN-B, FCC -> EIU: engine command, + engine (0, 1).
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_DOC_ENG_CMD 0x300u

/**
 * CAN-B, EIU -> FCC: N1, TOT, torque, + engine.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_DOC_ENG_DAT1 0x380u

/**
 * CAN-B, EIU -> FCC: oil pressure and temperature, chip, filter bypass, + engine.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_DOC_ENG_DAT2 0x390u

/**
 * CAN-B, EIU -> FCC: N2, fuel flow, fuel pressure, + engine.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_DOC_ENG_DAT3 0x3A0u

/**
 * CAN-B, DMU -> FCC: gearbox oil pressure and temperatures, chips.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_DOC_DRV1 0x3C0u

/**
 * CAN-B, DMU -> FCC: rotor 1/rev, n/rev and tail shaft vibration.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_DOC_DRV2 0x3C1u

/**
 * CAN-B, DMU -> FCC: main gearbox input torque.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_DOC_DRV3 0x3C2u

/**
 * CAN-B, FQU -> FCC: fuel quantity of the three tanks.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_DOC_FUEL1 0x3D0u

/**
 * CAN-B, FQU -> FCC: low-level, boost and transfer pump switches.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_DOC_FUEL2 0x3D1u

/**
 * CAN-B, MDL -> FCC: flight-management route, one segment per frame.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_DOC_ROUTE 0x3E0u

/**
 * Commands: CRC, counter/flags, one 16-bit field.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_DLC_CMD 4u

/**
 * Data: CRC, counter/flags, two 16-bit fields.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_DLC_SHORT 6u

/**
 * Data: CRC, counter/flags, three 16-bit fields.
 *
 * or a route segment. Source: standard: CAN message catalogue Each lane has two CAN buses, both
 * ARINC 825. Status: imported.
 */
#define BP_DLC_FULL 8u

/**
 * Commands: once per minor frame, us (160 Hz).
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_CMD_PERIOD_US 6250u

/**
 * MCE statuses 1 and 2: once per minor frame, us (160 Hz).
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_ACT_STS_PERIOD_US 6250u

/**
 * MCE status 1 is sent this long after each command is received, us.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_ACT_STS1_DELAY_US 2500u

/**
 * MCE status 2 is sent this long after each command is received, us.
 *
 * both arrive before the next input tick of the lane, 3.75 ms after its output tick. Source:
 * standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status: imported.
 */
#define BP_ACT_STS2_DELAY_US 3050u

/**
 * Engine data 1, us (200 Hz).
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_ENG_DAT1_PERIOD_US 5000u

/**
 * Engine data 2, us (50 Hz).
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_ENG_DAT2_PERIOD_US 20000u

/**
 * Engine data 3, us.
 *
 * 200 Hz: N2 feeds the overspeed protection. Source: standard: CAN message catalogue Each lane has
 * two CAN buses, both ARINC 825. Status: imported.
 */
#define BP_ENG_DAT3_PERIOD_US 5000u

/**
 * Drive-train data 1 to 3, us (10 Hz).
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_DRV_PERIOD_US 100000u

/**
 * Fuel data 1 and 2, us (5 Hz).
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_FUEL_PERIOD_US 200000u

/**
 * Route segment, us.
 *
 * 200 Hz: a 16-waypoint route every 0.29 s. Source: standard: CAN message catalogue Each lane has
 * two CAN buses, both ARINC 825. Status: imported.
 */
#define BP_ROUTE_PERIOD_US 5000u

/**
 * A node drops a lane command channel after 3 minor frames, us.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_CMD_TMO_US 18750u

/**
 * Servo command: lane requests engagement of this channel.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_F_ACT_ENGAGE 0x10u

/**
 * Servo command: reset latched MCE faults and repeat the self-test.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_F_ACT_RESET 0x20u

/**
 * MCE status 1: LVDT position valid.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_F_ACT_LVDT_OK 0x10u

/**
 * MCE status 2: discretes HAL_MCE_DISC_* in the flag nibble, bit.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_MCE_DISC_SHIFT 4u

/**
 * MCE status 2: discrete bits, mask.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_MCE_DISC_MASK 0x0Fu

/**
 * MCE status 2 link word: channels heard on the intra-actuator link, bits 0-2.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_MCE_XALIVE_MASK 0x07u

/**
 * Engine command: starter.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_F_ENG_STARTER 0x10u

/**
 * Engine command: igniters.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_F_ENG_IGN 0x20u

/**
 * Engine command: fuel shut-off valve open.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_F_ENG_VALVE 0x40u

/**
 * Sensor data messages: data valid; route segment: a route is loaded.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_F_VALID 0x10u

/**
 * Engine data 2: engine chip detector bridged.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_F_ENG_CHIP 0x20u

/**
 * Engine data 2: fuel filter impending bypass.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_F_ENG_FILTER 0x40u

/**
 * Engine data 2: monitoring data (oil temperature, chip, filter) valid.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_F_ENG_MON_VALID 0x80u

/**
 * Drive-train data 1: main gearbox chip detector bridged.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_F_MGB_CHIP 0x20u

/**
 * Drive-train data 1: tail gearbox chip detector bridged.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_F_TGB_CHIP 0x40u

/**
 * Fuel data 2 switch word: supply tank 1 low level.
 *
 * tank 2: << 1. Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC
 * 825. Status: imported.
 */
#define BP_FUEL_LOW_BIT 0x0001u

/**
 * Fuel data 2 switch word: boost pump 1 pressure.
 *
 * pump 2: << 1. Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC
 * 825. Status: imported.
 */
#define BP_FUEL_BOOST_BIT 0x0004u

/**
 * Fuel data 2 switch word: transfer pump 1 pressure.
 *
 * pump 2: << 1. Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC
 * 825. Status: imported.
 */
#define BP_FUEL_XFER_BIT 0x0010u

/**
 * Byte holding the segment index.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_ROUTE_SEG_BYTE 2u

/**
 * First route byte of a segment.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_ROUTE_DATA_BYTE 3u

/**
 * Route bytes per segment.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_ROUTE_SEG_LEN 5u

/**
 * Serialised route header: id, n, elev, bytes.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_ROUTE_HDR_BYTES 9u

/**
 * Serialised waypoint: n, e, alt, spd, type, bytes.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_ROUTE_WPT_BYTES 17u

/**
 * Serialised CRC, bytes.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_ROUTE_CRC_BYTES 4u

/**
 * Longest serialised route.
 *
 * HAL_ROUTE_MAX waypoints. Source: standard: CAN message catalogue Each lane has two CAN buses,
 * both ARINC 825. Status: assumed.
 */
#define BP_ROUTE_BYTES_MAX 285u

/**
 * Segments of the longest route.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_ROUTE_SEGS_MAX 57u

/**
 * Offset of the waypoint count in the serialised route.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_ROUTE_N_BYTE 4u

/**
 * Offset of the elevation.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_ROUTE_ELEV_BYTE 5u

/**
 * Bytes of a 32-bit value, bytes.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_U32_BYTES 4u

/**
 * MCE status 2 link word: channel state HAL_MCE_ST_* in bits 8-9, bit.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_MCE_STATE_SHIFT 8u

/**
 * MCE status 2 link word: state field, mask.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_MCE_STATE_MASK 3u

/**
 * MCE status 2: HAL_MCE_BIT_* bits carried, mask.
 *
 * bits 0-15. Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825.
 * Status: imported.
 */
#define BP_MCE_BIT_MASK 0xFFFFu

/**
 * An MCE rejects a decoded position command beyond this, normalised.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_MCE_CMD_RANGE 1.05f

/**
 * MCE field index: position.
 *
 * command, status 1 LVDT. Source: standard: CAN message catalogue Each lane has two CAN buses, both
 * ARINC 825. Status: imported.
 */
#define BP_MCE_F_POS 0u

/**
 * MCE field index: status 1 command echo.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_MCE_F_CMD 1u

/**
 * MCE field index: status 2 current.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_MCE_F_CUR 2u

/**
 * MCE field index: status 2 BIT word.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_MCE_F_BIT 0u

/**
 * MCE field index: status 2 link word.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_MCE_F_LINK 1u

/**
 * Largest number of 16-bit fields in a message, count.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_CAN_FIELDS_MAX 3u

/**
 * Bytes per field, bytes.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_CAN_FIELD_BYTES 2u

/**
 * Fields of a command.
 *
 * BP_DLC_CMD. Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825.
 * Status: imported.
 */
#define BP_NF_CMD 1u

/**
 * Fields of a short data message.
 *
 * BP_DLC_SHORT. Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC
 * 825. Status: assumed.
 */
#define BP_NF_SHORT 2u

/**
 * Fields of a full data message.
 *
 * BP_DLC_FULL. Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825.
 * Status: assumed.
 */
#define BP_NF_FULL 3u

/**
 * Fields of a route segment.
 *
 * bytes, not fields. Source: standard: CAN message catalogue Each lane has two CAN buses, both
 * ARINC 825. Status: assumed.
 */
#define BP_NF_SEGMENT 0u

/**
 * Servo position and command echo LSB.
 *
 * int16, 1 / 32767. Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC
 * 825. Status: assumed.
 */
#define BP_SCALE_POS 3.05185095e-5f

/**
 * MCE coil or winding current LSB, A.
 *
 * int16. Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825.
 * Status: imported.
 */
#define BP_SCALE_CUR 0.001f

/**
 * Temperature LSB, deg C.
 *
 * int16. Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825.
 * Status: imported.
 */
#define BP_SCALE_TEMP 0.1f

/**
 * Bit word: unsigned bits.
 *
 * uint16. Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825.
 * Status: assumed.
 */
#define BP_SCALE_BITW 1.0f

/**
 * Fuel flow demand LSB, fraction of maximum.
 *
 * uint16, 1 / 65535. Source: standard: CAN message catalogue Each lane has two CAN buses, both
 * ARINC 825. Status: imported.
 */
#define BP_SCALE_WF 1.52590219e-5f

/**
 * N1, N2, torque LSB, %.
 *
 * uint16 / int16. Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC
 * 825. Status: imported.
 */
#define BP_SCALE_PCT 0.01f

/**
 * Oil and fuel pressure LSB, bar.
 *
 * uint16. Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825.
 * Status: imported.
 */
#define BP_SCALE_PRESS 0.01f

/**
 * Vibration LSB, in/s peak.
 *
 * uint16. Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825.
 * Status: imported.
 */
#define BP_SCALE_VIB 0.001f

/**
 * Fuel flow LSB, kg/h.
 *
 * uint16. Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825.
 * Status: imported.
 */
#define BP_SCALE_FF 0.1f

/**
 * Fuel quantity LSB, kg.
 *
 * uint16. Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825.
 * Status: imported.
 */
#define BP_SCALE_QTY 0.1f

/**
 * Largest int16 code.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_I16_MAX 32767.0f

/**
 * Smallest int16 code.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_I16_MIN (-32768.0f)

/**
 * Largest uint16 code.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_U16_MAX 65535.0f

/**
 * 2^16, for sign extension.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_U16_RANGE 65536

/**
 * Sign bit of a 16-bit field.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_I16_SIGN 0x8000u

/**
 * Messages received by a lane: 4 + 4 MCE, 3 x 2 EIU, 3 DMU, 2 FQU, 1 MDL.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_CAN_RX_N 20u

/**
 * Messages sent by a lane: 4 servo and 2 engine commands.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_CAN_TX_N 6u

/**
 * Message definitions.
 *
 * each with its instances. Source: standard: CAN message catalogue Each lane has two CAN buses,
 * both ARINC 825. Status: assumed.
 */
#define BP_CAN_DEFS 13u

/**
 * CAN controller receive FIFO, frames.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_CAN_RX_FIFO 64u

/**
 * CAN controller transmit queue, frames.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_CAN_TX_QUEUE 16u

/**
 * Error count at which a node is error passive.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_CAN_ERR_PASSIVE 128u

/**
 * Transmit error count at which a node goes bus-off.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * assumed.
 */
#define BP_CAN_ERR_BUSOFF 256u

/* ---- Cross-channel data link ----------------------------------------------------------------- */

/**
 * UART FIFO per direction and partner, bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CCDL_FIFO 1024u

/* ---- SPI devices ----------------------------------------------------------------------------- */

/**
 * Chip select of the IMU.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_SPI_CS_IMU 0u

/**
 * Chip select of the analogue-input ADC.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_SPI_CS_AIN 1u

/**
 * Chip select of the magnetometer.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_SPI_CS_MAG 2u

/**
 * Longest SPI transfer, bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_SPI_MAX 32u

/**
 * Burst read command word.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADIS_CMD_BURST 0x6800u

/**
 * Write GLOB_CMD low byte = 0x04: start the sensor self test.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADIS_CMD_STEST_LO 0xE804u

/**
 * Write GLOB_CMD high byte = 0x00.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADIS_CMD_STEST_HI 0xE900u

/**
 * Words after the command: DIAG_STAT, 3 gyro, 3 accel, TEMP, DATA_CNTR, CHECKSUM.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADIS_WORDS 10u

/**
 * Bytes clocked per burst: command word and 10 words.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADIS_LEN 22u

/**
 * Byte offset of DIAG_STAT in the received bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADIS_DATA 2u

/**
 * Bytes covered by the checksum, bytes.
 *
 * DIAG_STAT .. DATA_CNTR. Source: assumed. Status: assumed.
 */
#define BP_ADIS_SUM_BYTES 18u

/**
 * Word index: DIAG_STAT.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADIS_W_DIAG 0u

/**
 * Word index: X_GYRO.
 *
 * Y, Z follow. Source: assumed. Status: assumed.
 */
#define BP_ADIS_W_GYRO 1u

/**
 * Word index: X_ACCL.
 *
 * Y, Z follow. Source: assumed. Status: assumed.
 */
#define BP_ADIS_W_ACCL 4u

/**
 * Word index: TEMP_OUT.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADIS_W_TEMP 7u

/**
 * Word index: DATA_CNTR.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADIS_W_CNTR 8u

/**
 * Word index: CHECKSUM.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADIS_W_SUM 9u

/**
 * Axes per sensor.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADIS_AXES 3u

/**
 * Gyro LSB, deg/s.
 *
 * range +-819 deg/s. Source: assumed. Status: assumed.
 */
#define BP_ADIS_GYRO_LSB_DPS 0.025f

/**
 * Accelerometer LSB, g.
 *
 * range +-8 g. Source: assumed. Status: assumed.
 */
#define BP_ADIS_ACCL_LSB_G 0.00025f

/**
 * Temperature LSB, deg C.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADIS_TEMP_LSB_C 0.1f

/**
 * DIAG_STAT: data path overrun.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADIS_DIAG_OVERRUN 0x0002u

/**
 * DIAG_STAT: SPI communication error.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADIS_DIAG_SPI 0x0008u

/**
 * DIAG_STAT: sensor failure.
 *
 * also the self-test result. Source: assumed. Status: assumed.
 */
#define BP_ADIS_DIAG_SENSOR 0x0020u

/**
 * DIAG_STAT: memory failure.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADIS_DIAG_MEMORY 0x0040u

/**
 * DIAG_STAT: clock error.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADIS_DIAG_CLOCK 0x0080u

/**
 * DIAG_STAT bits that invalidate the data, mask.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADIS_DIAG_MASK 0x00EEu

/**
 * DIAG_STAT (this unit's status bits 8-13): a gyro outside its input range.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADIS_DIAG_GYRO_SAT 0x0100u

/**
 * DIAG_STAT: an accelerometer outside its input range.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADIS_DIAG_ACCL_SAT 0x0200u

/**
 * DIAG_STAT: sensor temperature outside the operating range.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADIS_DIAG_TEMP 0x0400u

/**
 * DIAG_STAT: internal continuous BIT failed.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADIS_DIAG_CBIT 0x0800u

/**
 * DIAG_STAT: power-on self-test completed.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADIS_DIAG_ST_DONE 0x1000u

/**
 * DIAG_STAT: power-on self-test failed.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADIS_DIAG_ST_FAIL 0x2000u

/**
 * Output data interval, us.
 *
 * 2000 samples/s. Source: assumed. Status: assumed.
 */
#define BP_ADIS_SAMPLE_US 500u

/**
 * Data invalid when DATA_CNTR has not changed for this long, us.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_IMU_STALE_US 5000u

/**
 * NULL command: read the conversion data.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADS_CMD_NULL 0x0000u

/**
 * Channels.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADS_CH 8u

/**
 * Bytes per word.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADS_WORD 3u

/**
 * Bytes per frame: 10 words.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADS_LEN 30u

/**
 * Bytes covered by the CRC: STATUS and channel words, bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADS_CRC_BYTES 27u

/**
 * Byte offset of the CRC word.
 *
 * CRC in its top 16 bits. Source: assumed. Status: assumed.
 */
#define BP_ADS_CRC_AT 27u

/**
 * STATUS: data-ready bits of the eight channels.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADS_DRDY 0x00FFu

/**
 * STATUS: the device saw a corrupt command.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADS_CRC_ERR 0x1000u

/**
 * Full-scale input, V.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADS_FS_V 1.2f

/**
 * Code at full scale (2^23).
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADS_FS_CODE 8388608.0f

/**
 * 24-bit sign bit.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADS_SIGN 0x00800000u

/**
 * 2^24, for sign extension.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADS_RANGE 0x01000000

/**
 * Largest 24-bit code.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADS_CODE_MAX 8388607.0f

/**
 * Smallest 24-bit code.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_ADS_CODE_MIN (-8388608.0f)

/**
 * Channel: cyclic longitudinal RVDT demodulator, V = position.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_AIN_LON 0u

/**
 * Channel: cyclic lateral RVDT demodulator.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_AIN_LAT 1u

/**
 * Channel: collective RVDT demodulator, V = lever 0..1.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_AIN_COLL 2u

/**
 * Channel: pedal RVDT demodulator.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_AIN_PED 3u

/**
 * Channel: hydraulic system 1 pressure transducer.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_AIN_HYD1 4u

/**
 * Channel: hydraulic system 2 pressure transducer.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_AIN_HYD2 5u

/**
 * Channel: RVDT excitation monitor.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_AIN_EXC 6u

/**
 * Inceptor demodulator output, V per unit position.
 *
 * Source: definition. Status: imported.
 */
#define BP_AIN_VOLT_PER_UNIT 1.0f

/**
 * Pressure transducer scale, bar per V.
 *
 * Source: definition. Status: imported.
 */
#define BP_AIN_BAR_PER_V 300.0f

/**
 * Excitation monitor, lowest valid, V.
 *
 * nominal 0.9 V. Source: assumed. Status: assumed.
 */
#define BP_AIN_EXC_MIN_V 0.8f

/**
 * Excitation monitor, highest valid, V.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_AIN_EXC_MAX_V 1.0f

/**
 * Millivolts per volt.
 *
 * and milliamps per amp. Source: definition. Status: assumed.
 */
#define BP_MV_PER_V 1000.0f

/**
 * Burst read command byte.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_MAG_CMD_READ 0xA4u

/**
 * Bytes per frame: command, status, 3 x 3, 2, CRC 2.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_MAG_LEN 15u

/**
 * Byte offset of STATUS.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_MAG_STATUS 1u

/**
 * Byte offset of X.
 *
 * Y and Z follow, 3 bytes each. Source: assumed. Status: assumed.
 */
#define BP_MAG_X 2u

/**
 * Byte offset of TEMP.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_MAG_TEMP 11u

/**
 * Byte offset of the CRC.
 *
 * over STATUS .. TEMP. Source: assumed. Status: assumed.
 */
#define BP_MAG_CRC 13u

/**
 * Bytes covered by the CRC, bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_MAG_CRC_BYTES 12u

/**
 * Field LSB, nT.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_MAG_LSB_NT 1.0f

/**
 * Temperature LSB, deg C.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_MAG_TEMP_LSB_C 0.01f

/**
 * STATUS: new data.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_MAG_ST_DRDY 0x01u

/**
 * STATUS: overflow.
 *
 * field out of range. Source: assumed. Status: assumed.
 */
#define BP_MAG_ST_OVF 0x02u

/**
 * STATUS: self-test failed.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_MAG_ST_FAIL 0x04u

/**
 * Magnetometer read interval, us (100 Hz).
 *
 * Source: assumed. Status: assumed.
 */
#define BP_MAG_PERIOD_US 10000u

/**
 * mag_read: field valid while its last good frame is at most this old, us.
 *
 * 3 reads. Source: assumed. Status: assumed.
 */
#define BP_MAG_FRESH_US 30000u

/* ---- I2C devices on the lane board ----------------------------------------------------------- */

/**
 * Message flag: read.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_I2C_RD 1u

/**
 * Power monitor address.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_I2C_ADDR_INA226 0x40u

/**
 * Temperature sensor address.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_I2C_ADDR_TMP117 0x48u

/**
 * FRAM (8 KiB, FM24CL64-like) address.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_I2C_ADDR_FRAM 0x50u

/**
 * Current register.
 *
 * calibrated. Source: assumed. Status: assumed.
 */
#define BP_INA226_CURRENT 0x04u

/**
 * Bus voltage register.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_INA226_VBUS 0x02u

/**
 * Manufacturer ID register.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_INA226_MFG 0xFEu

/**
 * Manufacturer ID ("TI").
 *
 * Source: assumed. Status: assumed.
 */
#define BP_INA226_MFG_ID 0x5449u

/**
 * Bus voltage LSB, V.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_INA226_VBUS_LSB 0.00125f

/**
 * Current LSB with the board calibration, A.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_INA226_CUR_LSB 0.0001f

/**
 * Temperature register.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_TMP117_TEMP 0x00u

/**
 * Device ID register.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_TMP117_ID 0x0Fu

/**
 * Device ID.
 *
 * low 12 bits. Source: assumed. Status: assumed.
 */
#define BP_TMP117_DEV_ID 0x0117u

/**
 * Device ID mask, mask.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_TMP117_ID_MASK 0x0FFFu

/**
 * Temperature LSB, deg C.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_TMP117_LSB_C 0.0078125f

/**
 * FRAM size, bytes.
 *
 * HAL_NVM_SIZE. Source: assumed. Status: assumed.
 */
#define BP_FRAM_SIZE 8192u

/**
 * Bytes per FRAM transaction.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_FRAM_CHUNK 64u

/**
 * FRAM memory address bytes, bytes.
 *
 * big-endian. Source: assumed. Status: assumed.
 */
#define BP_FRAM_ADDR_BYTES 2u

/**
 * NVM page checked by one CBIT run, bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_FRAM_PAGE 1024u

/**
 * NVM pages.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_FRAM_PAGES 8u

/**
 * Retries of a transaction that was not acknowledged.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_I2C_RETRIES 2u

/**
 * Bytes per device register, bytes.
 *
 * big-endian. Source: assumed. Status: assumed.
 */
#define BP_REG_BYTES 2u

/**
 * Messages per transaction.
 *
 * write register, read data. Source: assumed. Status: assumed.
 */
#define BP_I2C_MSG_MAX 2u

/**
 * Highest plausible bus voltage, V.
 *
 * INA226 range. Source: assumed. Status: assumed.
 */
#define BP_VBUS_MAX_V 36.0f

/**
 * Two consecutive bus voltage reads must agree within this, V.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_VBUS_AGREE_V 0.25f

/**
 * Lowest plausible board temperature, deg C.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_TEMP_MIN_C (-55.0f)

/**
 * Highest plausible board temperature, deg C.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_TEMP_MAX_C 150.0f

/* ---- Discretes and frequency input ----------------------------------------------------------- */

/**
 * Input: weight on wheels.
 *
 * closed on the ground. Source: assumed. Status: assumed.
 */
#define BP_DIN_WOW 0x01u

/**
 * Input: engine 1 switch IDLE contact.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_DIN_ENG1_IDLE 0x02u

/**
 * Input: engine 1 switch FLY contact.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_DIN_ENG1_FLY 0x04u

/**
 * Input: engine 2 switch IDLE contact.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_DIN_ENG2_IDLE 0x08u

/**
 * Input: engine 2 switch FLY contact.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_DIN_ENG2_FLY 0x10u

/**
 * Input: ground maintenance switch.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_DIN_MAINT 0x20u

/**
 * Input: direct-law switch.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_DIN_DIRECT 0x40u

/**
 * Input: servo engage relay auxiliary contact.
 *
 * read back. Source: assumed. Status: assumed.
 */
#define BP_DIN_RELAY 0x80u

/**
 * Output: servo engage relay coil.
 *
 * through the MCE interlock loop. Source: assumed. Status: assumed.
 */
#define BP_DOUT_ENGAGE 0x01u

/**
 * Output: electric hydraulic pump.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_DOUT_AUX_PUMP 0x02u

/**
 * Output: MASTER WARNING lamp.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_DOUT_MW 0x04u

/**
 * Output: MASTER CAUTION lamp.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_DOUT_MC 0x08u

/**
 * Rotor speed capture timer clock, Hz.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_NR_TIMER_HZ 10000000.0f

/**
 * Phonic wheel tooth frequency at 100 % NR, Hz.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_NR_TOOTH_HZ 1000.0f

/**
 * Capture register: no signal.
 *
 * open circuit. Source: assumed. Status: assumed.
 */
#define BP_NR_NO_SIGNAL 0u

/**
 * Capture register: period too long.
 *
 * rotor stopped. Source: assumed. Status: assumed.
 */
#define BP_NR_OVERFLOW 0x00FFFFFFu

/* ---- Continuous built-in test (CBIT): test identities, periods, limits and persistence ------- */

/**
 * ARINC 429 parity error rate per receiver.
 *
 * Source: standard: ARINC 429 parity error rate per receiver. Status: assumed.
 */
#define BP_CB_A429_PARITY 0u

/**
 * ARINC 429 failure-warning / test SSM rate.
 *
 * Source: standard: ARINC 429 failure-warning / test SSM rate. Status: imported.
 */
#define BP_CB_A429_SSM 1u

/**
 * ARINC 429 label refresh.
 *
 * timeout of any catalogue label. Source: standard: ARINC 429 label refresh. Status: imported.
 */
#define BP_CB_A429_REFRESH 2u

/**
 * ARINC 429 transmitter wrap-around.
 *
 * Source: standard: ARINC 429 transmitter wrap-around. Status: assumed.
 */
#define BP_CB_A429_WRAP 3u

/**
 * CAN controller error state.
 *
 * active, passive, bus-off. Source: assumed. Status: assumed.
 */
#define BP_CB_CAN_STATE 4u

/**
 * CAN end-to-end error rate.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_CAN_E2E 5u

/**
 * CAN message refresh.
 *
 * timeout of any catalogue message. Source: assumed. Status: assumed.
 */
#define BP_CB_CAN_REFRESH 6u

/**
 * CAN bus load.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_CAN_LOAD 7u

/**
 * CAN transmit self-reception wrap-around.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_CAN_WRAP 8u

/**
 * CCDL HDLC frame check and framing error rate.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_CCDL 9u

/**
 * IMU SPI checksum failures.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_SPI_IMU 10u

/**
 * Analogue-input SPI CRC failures.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_SPI_AIN 11u

/**
 * Magnetometer SPI CRC failures.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_SPI_MAG 12u

/**
 * I2C acknowledge failures and timeouts.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_I2C 13u

/**
 * Board temperature.
 *
 * TMP117. Source: assumed. Status: assumed.
 */
#define BP_CB_BRD_TEMP 14u

/**
 * Power rail voltage and current.
 *
 * INA226. Source: assumed. Status: assumed.
 */
#define BP_CB_BRD_POWER 15u

/**
 * FRAM page read-back CRC.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_NVM_CRC 16u

/**
 * Number of CBIT tests, count.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_N 17u

/**
 * Fast test period, us (100 Hz).
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_FAST_US 10000u

/**
 * Medium test period, us (10 Hz).
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_MED_US 100000u

/**
 * Slow test period (statistics window), us (1 Hz).
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_SLOW_US 1000000u

/**
 * Persistence: one failing run.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_PERSIST_1 1u

/**
 * Persistence: two consecutive failing runs.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_PERSIST_2 2u

/**
 * Persistence: three consecutive failing runs.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_PERSIST_3 3u

/**
 * ARINC 429 parity errors above this per million words fail (1 %).
 *
 * Source: standard: ARINC 429 parity errors above this per million words fail. Status: assumed.
 */
#define BP_CB_PARITY_PPM 10000u

/**
 * ... and at least this many errors in the window.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_PARITY_MIN 3u

/**
 * Failure-warning or test SSM words per window that fail.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_SSM_MAX 10u

/**
 * CAN E2E errors per window that fail.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_E2E_MAX 5u

/**
 * Measured load of a CAN bus above this fails, %.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_LOAD_PCT 70u

/**
 * CCDL frame errors per partner per window that fail.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_CCDL_MAX 5u

/**
 * SPI check failures per window that fail.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_SPI_MAX 3u

/**
 * I2C failures per window that fail.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_I2C_MAX 3u

/**
 * Board temperature warning limit, deg C.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_TEMP_WARN_C 85.0f

/**
 * Board temperature failure limit, deg C.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_TEMP_FAIL_C 105.0f

/**
 * Power rail low warning, V.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_VOLT_WARN_LO 24.0f

/**
 * Power rail high warning, V.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_VOLT_WARN_HI 30.5f

/**
 * Power rail low failure, V.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_VOLT_FAIL_LO 22.0f

/**
 * Power rail high failure, V.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_VOLT_FAIL_HI 32.0f

/**
 * Lane current warning, A.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_CUR_WARN_A 2.5f

/**
 * Lane current failure, A.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_CUR_FAIL_A 3.0f

/**
 * A wrap-around word must return within this many periods.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_WRAP_PERIODS 3u

/**
 * Parts per million.
 *
 * Source: definition. Status: assumed.
 */
#define BP_PPM 1000000u

/**
 * CBIT detail: channel or partner in the high half, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_DETAIL_SHIFT 16u

/**
 * CBIT result: pass.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_LEVEL_PASS 0u

/**
 * CBIT result: warning limit exceeded.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_LEVEL_WARN 1u

/**
 * CBIT result: failure.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_LEVEL_FAIL 2u

/**
 * CBIT detail: the device could not be read.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_CB_UNREADABLE 0xFFFFu

/**
 * Fault detail: channel or index in bits 8-15, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_DETAIL_CH_SHIFT 8u

/**
 * Fault detail: SSM in bits 12-13, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_DETAIL_SSM_SHIFT 12u

/**
 * Fault and CBIT detail: value in bits 0-15, mask.
 *
 * with the bus index above. Source: assumed. Status: assumed.
 */
#define BP_DETAIL_LOW_MASK 0xFFFFu

/**
 * Fault and CBIT detail: CAN bus index (BP_CAN_A, BP_CAN_B) in bits 16-23, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_DETAIL_BUS_SHIFT 16u

/* ---- HAL bus fault codes: one per detection site --------------------------------------------- */

/*
 * Reported through hal_sitl_bus_fault() with the time, severity, source, file, function, line and a
 * detail word.
 */

/**
 * Severity: information.
 *
 * recovered. Source: assumed. Status: assumed.
 */
#define BP_SEV_INFO 0u

/**
 * Severity: one message lost or rejected; data still valid.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_SEV_WARNING 1u

/**
 * Severity: data invalid.
 *
 * stale, failed or unavailable. Source: assumed. Status: assumed.
 */
#define BP_SEV_FAULT 2u

/**
 * Source: HAL interface.
 *
 * call with a NULL output. Source: assumed. Status: assumed.
 */
#define BP_SRC_HAL 0u

/**
 * Source: ARINC 429 receiver or transmitter.
 *
 * Source: standard: Source: ARINC 429 receiver or transmitter. Status: assumed.
 */
#define BP_SRC_A429 1u

/**
 * Source: CAN controller.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_SRC_CAN 2u

/**
 * Source: CCDL UART.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_SRC_CCDL 3u

/**
 * Source: SPI devices.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_SRC_SPI 4u

/**
 * Source: I2C devices.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_SRC_I2C 5u

/**
 * Source: discretes and frequency input.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_SRC_DIO 6u

/**
 * Source: continuous built-in test.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_SRC_CBIT 7u

/**
 * Fault code: group in the high byte, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_FLT_GROUP_SHIFT 8u

/**
 * Fault code: groups 1..7, mask.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_FLT_GROUP_MASK 7u

/**
 * Fault code: index in group 0..31, mask.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_FLT_INDEX_MASK 0x1Fu

/**
 * Fault counters per group.
 *
 * Source: assumed. Status: assumed.
 */
#define BP_FLT_GROUP_SLOTS 32u

/**
 * Fault counters.
 *
 * 8 groups x 32. Source: assumed. Status: assumed.
 */
#define BP_FLT_SLOTS 256u

/**
 * Fault records kept.
 *
 * oldest overwritten. Source: assumed. Status: assumed.
 */
#define BP_FLT_LOG 64u

/**
 * A repeat of the same code is logged at most this often, us.
 *
 * always counted. Source: assumed. Status: assumed.
 */
#define BP_FLT_REPEAT_US 100000u

/* ---- CAN message fields (docs/icd/avionics-buses.md section 3, message catalogue) ------------ */

/**
 * Engine data 1 field index: N1.
 *
 * Valid range 0 .. 2. Source: icd: docs/icd/avionics-buses.md section 3, message catalogue, field
 * order of engine data 1. Status: imported.
 */
#define BP_ENG1_F_N1 0u

/**
 * Engine data 1 field index: turbine outlet temperature.
 *
 * Valid range 0 .. 2. Source: icd: docs/icd/avionics-buses.md section 3, message catalogue, field
 * order of engine data 1. Status: imported.
 */
#define BP_ENG1_F_TOT 1u

/**
 * Engine data 1 field index: torque.
 *
 * Valid range 0 .. 2. Source: icd: docs/icd/avionics-buses.md section 3, message catalogue, field
 * order of engine data 1. Status: imported.
 */
#define BP_ENG1_F_TORQUE 2u

/**
 * Engine data 2 field index: oil pressure.
 *
 * Valid range 0 .. 2. Source: icd: docs/icd/avionics-buses.md section 3, message catalogue, field
 * order of engine data 2. Status: imported.
 */
#define BP_ENG2_F_OIL_PRESS 0u

/**
 * Engine data 2 field index: oil temperature.
 *
 * Valid range 0 .. 2. Source: icd: docs/icd/avionics-buses.md section 3, message catalogue, field
 * order of engine data 2. Status: imported.
 */
#define BP_ENG2_F_OIL_TEMP 1u

/**
 * Engine data 3 field index: N2.
 *
 * Valid range 0 .. 2. Source: icd: docs/icd/avionics-buses.md section 3, message catalogue, field
 * order of engine data 3. Status: imported.
 */
#define BP_ENG3_F_N2 0u

/**
 * Engine data 3 field index: fuel flow.
 *
 * Valid range 0 .. 2. Source: icd: docs/icd/avionics-buses.md section 3, message catalogue, field
 * order of engine data 3. Status: imported.
 */
#define BP_ENG3_F_FUEL_FLOW 1u

/**
 * Engine data 3 field index: fuel pressure.
 *
 * Valid range 0 .. 2. Source: icd: docs/icd/avionics-buses.md section 3, message catalogue, field
 * order of engine data 3. Status: imported.
 */
#define BP_ENG3_F_FUEL_PRESS 2u

/**
 * Drive train 1 field index: MGB oil pressure.
 *
 * Valid range 0 .. 2. Source: icd: docs/icd/avionics-buses.md section 3, message catalogue, field
 * order of drive train 1. Status: imported.
 */
#define BP_DRV1_F_MGB_OIL_PRESS 0u

/**
 * Drive train 1 field index: MGB oil temperature.
 *
 * Valid range 0 .. 2. Source: icd: docs/icd/avionics-buses.md section 3, message catalogue, field
 * order of drive train 1. Status: imported.
 */
#define BP_DRV1_F_MGB_OIL_TEMP 1u

/**
 * Drive train 1 field index: TGB oil temperature.
 *
 * Valid range 0 .. 2. Source: icd: docs/icd/avionics-buses.md section 3, message catalogue, field
 * order of drive train 1. Status: imported.
 */
#define BP_DRV1_F_TGB_OIL_TEMP 2u

/**
 * Drive train 2 field index: 1/rev vibration.
 *
 * Valid range 0 .. 2. Source: icd: docs/icd/avionics-buses.md section 3, message catalogue, field
 * order of drive train 2. Status: imported.
 */
#define BP_DRV2_F_VIB_1R 0u

/**
 * Drive train 2 field index: N/rev vibration.
 *
 * Valid range 0 .. 2. Source: icd: docs/icd/avionics-buses.md section 3, message catalogue, field
 * order of drive train 2. Status: imported.
 */
#define BP_DRV2_F_VIB_NR 1u

/**
 * Drive train 2 field index: tail-rotor shaft vibration.
 *
 * Valid range 0 .. 2. Source: icd: docs/icd/avionics-buses.md section 3, message catalogue, field
 * order of drive train 2. Status: imported.
 */
#define BP_DRV2_F_VIB_TR_SHAFT 2u

/**
 * Drive train 3 field index: MGB input torque.
 *
 * Valid range 0 .. 2. Source: icd: docs/icd/avionics-buses.md section 3, message catalogue, field
 * order of drive train 3. Status: imported.
 */
#define BP_DRV3_F_MGB_TORQUE 0u

/* ---- Inertial sensor axes -------------------------------------------------------------------- */

/**
 * Index of the X axis in the gyro and accelerometer words of an IMU burst.
 *
 * Valid range 0 .. 2. Source: datasheet: ADIS16470 burst read, X, Y, Z order of the gyro and
 * accelerometer outputs. Status: imported.
 */
#define BP_ADIS_X 0u

/**
 * Index of the Y axis in the gyro and accelerometer words of an IMU burst.
 *
 * Valid range 0 .. 2. Source: datasheet: ADIS16470 burst read, X, Y, Z order of the gyro and
 * accelerometer outputs. Status: imported.
 */
#define BP_ADIS_Y 1u

/**
 * Index of the Z axis in the gyro and accelerometer words of an IMU burst.
 *
 * Valid range 0 .. 2. Source: datasheet: ADIS16470 burst read, X, Y, Z order of the gyro and
 * accelerometer outputs. Status: imported.
 */
#define BP_ADIS_Z 2u

/* ---- HDLC escape and SITL buffers ------------------------------------------------------------ */

/**
 * Bytes an escaped byte takes on the wire: BP_HDLC_ESC and the byte XOR BP_HDLC_XOR, bytes.
 *
 * Valid range 2 .. 2 bytes. Source: standard: RFC 1662 section 4.2 (octet stuffing), as ISO/IEC
 * 13239. Status: imported.
 */
#define BP_HDLC_ESC_BYTES 2u

/**
 * Maintenance reply lines the SITL HAL buffers for the simulator, count.
 *
 * Valid range 1 .. 1024 count. Source: design: longest maintenance reply (the fault log read-out,
 * one line per record) collected once per simulator step. Status: imported.
 */
#define HAL_SITL_MAINT_LINES 64u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT((BP_ENG1_F_N1) <= 2u, prm_BP_ENG1_F_N1);
AZOS_STATIC_ASSERT((BP_ENG1_F_TOT) <= 2u, prm_BP_ENG1_F_TOT);
AZOS_STATIC_ASSERT((BP_ENG1_F_TORQUE) <= 2u, prm_BP_ENG1_F_TORQUE);
AZOS_STATIC_ASSERT((BP_ENG2_F_OIL_PRESS) <= 2u, prm_BP_ENG2_F_OIL_PRESS);
AZOS_STATIC_ASSERT((BP_ENG2_F_OIL_TEMP) <= 2u, prm_BP_ENG2_F_OIL_TEMP);
AZOS_STATIC_ASSERT((BP_ENG3_F_N2) <= 2u, prm_BP_ENG3_F_N2);
AZOS_STATIC_ASSERT((BP_ENG3_F_FUEL_FLOW) <= 2u, prm_BP_ENG3_F_FUEL_FLOW);
AZOS_STATIC_ASSERT((BP_ENG3_F_FUEL_PRESS) <= 2u, prm_BP_ENG3_F_FUEL_PRESS);
AZOS_STATIC_ASSERT((BP_DRV1_F_MGB_OIL_PRESS) <= 2u, prm_BP_DRV1_F_MGB_OIL_PRESS);
AZOS_STATIC_ASSERT((BP_DRV1_F_MGB_OIL_TEMP) <= 2u, prm_BP_DRV1_F_MGB_OIL_TEMP);
AZOS_STATIC_ASSERT((BP_DRV1_F_TGB_OIL_TEMP) <= 2u, prm_BP_DRV1_F_TGB_OIL_TEMP);
AZOS_STATIC_ASSERT((BP_DRV2_F_VIB_1R) <= 2u, prm_BP_DRV2_F_VIB_1R);
AZOS_STATIC_ASSERT((BP_DRV2_F_VIB_NR) <= 2u, prm_BP_DRV2_F_VIB_NR);
AZOS_STATIC_ASSERT((BP_DRV2_F_VIB_TR_SHAFT) <= 2u, prm_BP_DRV2_F_VIB_TR_SHAFT);
AZOS_STATIC_ASSERT((BP_DRV3_F_MGB_TORQUE) <= 2u, prm_BP_DRV3_F_MGB_TORQUE);
AZOS_STATIC_ASSERT((BP_ADIS_X) <= 2u, prm_BP_ADIS_X);
AZOS_STATIC_ASSERT((BP_ADIS_Y) <= 2u, prm_BP_ADIS_Y);
AZOS_STATIC_ASSERT((BP_ADIS_Z) <= 2u, prm_BP_ADIS_Z);
AZOS_STATIC_ASSERT(((BP_HDLC_ESC_BYTES) >= 2u) && ((BP_HDLC_ESC_BYTES) <= 2u), prm_BP_HDLC_ESC_BYTES);
AZOS_STATIC_ASSERT(((HAL_SITL_MAINT_LINES) >= 1u) && ((HAL_SITL_MAINT_LINES) <= 1024u), prm_HAL_SITL_MAINT_LINES);

#include "bus_faults.h"

#endif /* BUS_PARAMS_H */
