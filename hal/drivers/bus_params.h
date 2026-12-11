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
 * Source: definition: the eight bits of a byte. Status: imported.
 */
#define BP_BYTE_MASK 0xFFu

/**
 * Most significant bit of a byte, count.
 *
 * Source: definition: bit 7, the most significant bit of a byte. Status: imported.
 */
#define BP_BYTE_MSB 0x80u

/**
 * Offset of the second byte of a multi-byte field.
 *
 * Source: definition: offset of the second byte of a field. Status: imported.
 */
#define BP_BYTE1 1u

/**
 * Offset of the third byte of a multi-byte field.
 *
 * Source: definition: offset of the third byte of a field. Status: imported.
 */
#define BP_BYTE2 2u

/**
 * Mask of the low nibble, mask.
 *
 * Source: definition: the four bits of a nibble. Status: imported.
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
 * Microseconds per second.
 *
 * Source: definition: SI prefix micro. Status: imported.
 */
#define BP_US_PER_SEC 1000000u

/**
 * Percent per unit.
 *
 * integer. Source: definition: per cent. Status: imported.
 */
#define BP_PCT_U 100u

/**
 * Saturation of 8-bit counters.
 *
 * Source: definition: largest value of an 8-bit unsigned counter. Status: imported.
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
 * Source: definition: international foot (1959), exactly 0.3048 m. Status: imported.
 */
#define BP_FT_TO_M 0.3048f

/**
 * Metres per second per knot.
 *
 * Source: definition: knot: one international nautical mile (1852 m) per hour. Status: imported.
 */
#define BP_KT_TO_MPS 0.514444444f

/**
 * Metres per second per foot per minute.
 *
 * Source: definition: 0.3048 m per 60 s. Status: imported.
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
 * Source: definition: pi / 180. Status: imported.
 */
#define BP_DEG_TO_RAD 0.0174532925f

/**
 * Standard gravity, m/s^2 per g.
 *
 * Source: standard: standard acceleration of gravity, 3rd CGPM (1901), ISO 80000-3. Status:
 * imported.
 */
#define BP_G_MPS2 9.80665f

/**
 * One half.
 *
 * rounding. Source: definition: one half (rounding to nearest). Status: imported.
 */
#define BP_HALF 0.5f

/**
 * Tenths per unit.
 *
 * fault details. Source: definition: tenths per unit. Status: imported.
 */
#define BP_TENTHS 10.0f

/* ---- CRC parameters (catalogue model: width, poly, init, refin, refout, xorout) -------------- */

/**
 * CRC-8/SAE-J1850 polynomial x^8+x^4+x^3+x^2+1.
 *
 * Source: standard: CRC catalogue CRC-8/SAE-J1850 (poly 0x1D, init 0xFF, xorout 0xFF); icd:
 * docs/icd/avionics-buses.md section 3, payload and end-to-end protection. Status: imported.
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
 * Source: standard: CRC catalogue CRC-8/SAE-J1850 (xorout 0xFF); icd: docs/icd/avionics-buses.md
 * section 3, payload and end-to-end protection. Status: imported.
 */
#define BP_CRC8_XOROUT 0xFFu

/**
 * CRC-15/CAN polynomial x^15+x^14+x^10+x^8+x^7+x^4+x^3+1.
 *
 * Source: standard: Bosch CAN Specification 2.0 part B and ISO 11898-1, CRC field (generator
 * x^15+x^14+x^10+x^8+x^7+x^4+x^3+1). Status: imported.
 */
#define BP_CRC15_POLY 0x4599u

/**
 * CRC-15 register mask, mask.
 *
 * Source: standard: Bosch CAN Specification 2.0 part B and ISO 11898-1, 15-bit CRC sequence.
 * Status: imported.
 */
#define BP_CRC15_MASK 0x7FFFu

/**
 * CRC-15 register top bit position.
 *
 * Source: standard: Bosch CAN Specification 2.0 part B and ISO 11898-1, 15-bit CRC register (top
 * bit 14). Status: imported.
 */
#define BP_CRC15_TOP 14u

/**
 * CRC-16/CCITT polynomial x^16+x^12+x^5+1.
 *
 * Source: standard: CRC catalogue CRC-16/IBM-3740 (CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF,
 * check 0x29B1); icd: docs/icd/avionics-buses.md section 5. Status: imported.
 */
#define BP_CRC16_POLY 0x1021u

/**
 * CRC-16/CCITT-FALSE initial register.
 *
 * Source: standard: CRC catalogue CRC-16/IBM-3740 (CRC-16/CCITT-FALSE: init 0xFFFF); icd:
 * docs/icd/avionics-buses.md section 5. Status: imported.
 */
#define BP_CRC16_INIT 0xFFFFu

/**
 * CRC-16 register top bit.
 *
 * Source: definition: bit 15, the top bit of a 16-bit CRC register. Status: imported.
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
 * Source: definition: binary-coded decimal digit 0-9; icd: docs/icd/avionics-buses.md section 2,
 * receive validation. Status: imported.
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
 * both recessive. Source: standard: Bosch CAN Specification 2.0 part B, extended frame (SRR and IDE
 * recessive). Status: imported.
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

/* ---- End-to-end protection (CAN payloads) ---------------------------------------------------- */

/**
 * Payload byte holding the CRC-8.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, payload and end-to-end protection (byte 0
 * CRC-8). Status: imported.
 */
#define BP_E2E_CRC_BYTE 0u

/**
 * Payload byte holding the counter (low nibble) and flags.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, payload and end-to-end protection (byte 1
 * counter and flags). Status: imported.
 */
#define BP_E2E_CTR_BYTE 1u

/**
 * First data byte.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, payload and end-to-end protection (fields from
 * byte 2). Status: imported.
 */
#define BP_E2E_DATA_BYTE 2u

/**
 * Shortest protected payload, bytes.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, payload and end-to-end protection (bytes 0-1
 * always present). Status: imported.
 */
#define BP_E2E_MIN_LEN 2u

/**
 * Data ID bytes covered by the CRC, bytes.
 *
 * low byte first. Source: icd: docs/icd/avionics-buses.md section 3, payload and end-to-end
 * protection (16-bit data ID, low byte first). Status: imported.
 */
#define BP_E2E_ID_BYTES 2u

/**
 * Counter range 0..14.
 *
 * 15 never sent. Source: icd: docs/icd/avionics-buses.md section 3, payload and end-to-end
 * protection (counter 0..14). Status: imported.
 */
#define BP_E2E_COUNTER_MAX 14u

/**
 * Counter modulus.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, payload and end-to-end protection (counter
 * 0..14, 15 never sent). Status: imported.
 */
#define BP_E2E_COUNTER_MOD 15u

/**
 * Message flags in the high nibble of byte 1, mask.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, payload and end-to-end protection (flags in
 * bits 4-7). Status: imported.
 */
#define BP_E2E_FLAGS_MASK 0xF0u

/**
 * Largest accepted counter jump.
 *
 * one message lost. Source: icd: docs/icd/avionics-buses.md section 3, payload and end-to-end
 * protection (jump of more than 2 rejected). Status: imported.
 */
#define BP_E2E_MAX_DELTA 2u

/**
 * Data ID = DOC | RCI << 14, bit.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, payload and end-to-end protection (data ID DOC
 * | RCI << 14). Status: imported.
 */
#define BP_E2E_ID_RCI_SHIFT 14u

/* ---- HDLC framing of the cross-channel data link --------------------------------------------- */

/**
 * Frame delimiter.
 *
 * Source: standard: RFC 1662 section 4.2 and ISO/IEC 13239 (flag sequence); icd:
 * docs/icd/avionics-buses.md section 4, HDLC frame. Status: imported.
 */
#define BP_HDLC_FLAG 0x7Eu

/**
 * Control escape.
 *
 * Source: standard: RFC 1662 section 4.2 (control escape); icd: docs/icd/avionics-buses.md section
 * 4, HDLC frame. Status: imported.
 */
#define BP_HDLC_ESC 0x7Du

/**
 * An escaped byte is XORed with this value.
 *
 * Source: standard: RFC 1662 section 4.2 (escaped octet XOR 0x20); icd: docs/icd/avionics-buses.md
 * section 4, HDLC frame. Status: imported.
 */
#define BP_HDLC_XOR 0x20u

/**
 * Control field: unnumbered information frame.
 *
 * Source: standard: ISO/IEC 13239 unnumbered information command, P/F 0; icd:
 * docs/icd/avionics-buses.md section 4, HDLC frame. Status: imported.
 */
#define BP_HDLC_CTRL_UI 0x03u

/**
 * Address field: 0xA0 + sending lane.
 *
 * Source: icd: docs/icd/avionics-buses.md section 4, HDLC frame (address 0xA0 + sending lane).
 * Status: imported.
 */
#define BP_HDLC_ADDR_BASE 0xA0u

/**
 * Address, control and channel bytes.
 *
 * Source: icd: docs/icd/avionics-buses.md section 4, HDLC frame (address, control, channel).
 * Status: imported.
 */
#define BP_HDLC_HDR 3u

/**
 * Index of the address byte.
 *
 * Source: icd: docs/icd/avionics-buses.md section 4, HDLC frame (field order). Status: imported.
 */
#define BP_HDLC_IDX_ADDR 0u

/**
 * Index of the control byte.
 *
 * Source: icd: docs/icd/avionics-buses.md section 4, HDLC frame (field order). Status: imported.
 */
#define BP_HDLC_IDX_CTRL 1u

/**
 * Index of the channel byte.
 *
 * Source: icd: docs/icd/avionics-buses.md section 4, HDLC frame (field order). Status: imported.
 */
#define BP_HDLC_IDX_CH 2u

/**
 * Frame check sequence: CRC-32, least significant byte first.
 *
 * Source: icd: docs/icd/avionics-buses.md section 4, HDLC frame (FCS: CRC-32, least significant
 * byte first). Status: imported.
 */
#define BP_HDLC_FCS 4u

/**
 * Largest message (HAL_CCDL_MAX), bytes.
 *
 * Source: icd: docs/icd/avionics-buses.md section 4, HDLC frame (information 1-256 bytes). Status:
 * imported.
 */
#define BP_HDLC_INFO_MAX 256u

/**
 * Unstuffed frame: header, message and FCS, bytes.
 *
 * Source: icd: docs/icd/avionics-buses.md section 4, HDLC frame (3 header, 256 information and 4
 * FCS bytes). Status: imported.
 */
#define BP_HDLC_RAW_MAX 263u

/**
 * Stuffed frame with two flags, bytes.
 *
 * every byte escaped. Source: icd: docs/icd/avionics-buses.md section 4, HDLC frame (263 bytes,
 * each stuffed to 2, and 2 flags). Status: imported.
 */
#define BP_HDLC_WIRE_MAX 528u

/**
 * Flags per frame.
 *
 * opening and closing. Source: icd: docs/icd/avionics-buses.md section 4, HDLC frame (opening and
 * closing flag). Status: imported.
 */
#define BP_HDLC_FLAGS 2u

/**
 * Wire bytes per frame byte at worst.
 *
 * every byte escaped. Source: standard: RFC 1662 section 4.2 (an escaped octet is sent as two).
 * Status: imported.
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
 * Source: icd: docs/icd/avionics-buses.md section 1 and 3 (CAN-A 1 Mbit/s). Status: imported.
 */
#define BP_CAN_A_BPS 1000000u

/**
 * Lane engine and airframe bus CAN-B (EIU, DMU, FQU, MDL), bit/s.
 *
 * Source: icd: docs/icd/avionics-buses.md section 1 and 3 (CAN-B 500 kbit/s). Status: imported.
 */
#define BP_CAN_B_BPS 500000u

/**
 * Lane engine bus CAN-E (the four engine control unit channels), bit/s.
 *
 * 29 % worst-case load at 500 kbit/s (docs/icd/engine-bus.md section 1.4); the same rate as CAN-B
 * keeps the cable length and the stub rules of the engine area. Valid range 125000 .. 1000000
 * bit/s. Source: icd: docs/icd/engine-bus.md section 1.
 */
#define BP_CAN_E_BPS 500000u

/**
 * CCDL RS-422 link, bit/s.
 *
 * Source: icd: docs/icd/avionics-buses.md section 1 and 4 (RS-422 10 Mbit/s). Status: imported.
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
 * Source: icd: docs/icd/avionics-buses.md section 5 (IMU SPI 2 MHz). Status: imported.
 */
#define BP_SPI_IMU_HZ 2000000u

/**
 * Analogue-input ADC SPI clock, Hz.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (ADC SPI 8 MHz). Status: imported.
 */
#define BP_SPI_AIN_HZ 8000000u

/**
 * Magnetometer SPI clock, Hz.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (magnetometer SPI 1 MHz). Status: imported.
 */
#define BP_SPI_MAG_HZ 1000000u

/**
 * Board I2C clock (fast mode), Hz.
 *
 * Source: standard: NXP UM10204 I2C-bus specification, fast mode; icd: docs/icd/avionics-buses.md
 * section 6. Status: imported.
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
 * Source: standard: NXP UM10204 I2C-bus specification (START and STOP conditions). Status:
 * imported.
 */
#define BP_I2C_FRAME_BITS 2u

/**
 * Each lane sends its sensor and command messages once per minor frame, us.
 *
 * Source: icd: docs/icd/avionics-buses.md section 2 and 4 (one message per channel each 160 Hz
 * minor frame). Status: imported.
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
 * Source: icd: avionics-buses.md section 1 (bus load table: AHRS on receiver 0).
 */
#define BP_A429_CH_AHRS 0u

/**
 * Receiver 1: air data computer, high speed.
 *
 * Source: icd: avionics-buses.md section 1 (bus load table: ADC on receiver 1).
 */
#define BP_A429_CH_ADC 1u

/**
 * Receiver 2: radar altimeter, low speed.
 *
 * Source: icd: avionics-buses.md section 1 (bus load table: RA on receiver 2).
 */
#define BP_A429_CH_RA 2u

/**
 * Receiver 3: GNSS receiver, high speed.
 *
 * Source: icd: avionics-buses.md section 1 (bus load table: GNSS on receiver 3).
 */
#define BP_A429_CH_GNSS 3u

/**
 * Receiver 4: wrap-around of the lane's own transmitter.
 *
 * Source: icd: docs/icd/avionics-buses.md section 1 (wrap-around receiver 4). Status: imported.
 */
#define BP_A429_CH_WRAP 4u

/**
 * Receivers per lane, count.
 *
 * Source: icd: avionics-buses.md section 1 (receivers 0 to 3, and the transmitter looped to
 * receiver 4).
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
 * Source: icd: docs/icd/avionics-buses.md section 2, word format (SDI: lane A 1, B 2, C 3). Status:
 * imported.
 */
#define BP_A429_SDI_BASE 1u

/**
 * Pitch angle, BNR, deg, + nose up.
 *
 * Source: icd: docs/icd/avionics-buses.md section 2, label catalogue (ARINC 429 label 324, pitch
 * angle). Status: imported.
 */
#define BP_L_PITCH 0324u

/**
 * Roll angle, BNR, deg, + right wing down.
 *
 * Source: icd: docs/icd/avionics-buses.md section 2, label catalogue (ARINC 429 label 325, roll
 * angle). Status: imported.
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
 * Source: icd: docs/icd/avionics-buses.md section 2, label catalogue (ARINC 429 label 212, altitude
 * rate). Status: imported.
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
 * Source: definition: SI prefix hecto. Status: imported.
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
 * Source: icd: docs/icd/avionics-buses.md section 2, label catalogue (label 121, GNSS longitude
 * fine). Status: imported.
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
 * Source: icd: docs/icd/avionics-buses.md section 2, label catalogue (label 166, GNSS N-S
 * velocity). Status: imported.
 */
#define BP_L_GVNS 0166u

/**
 * GNSS east-west velocity, BNR, kt, + east.
 *
 * Source: icd: docs/icd/avionics-buses.md section 2, label catalogue (label 174, GNSS E-W
 * velocity). Status: imported.
 */
#define BP_L_GVEW 0174u

/**
 * GNSS vertical velocity, BNR, ft/min, + up.
 *
 * Source: icd: docs/icd/avionics-buses.md section 2, label catalogue (label 165, GNSS vertical
 * velocity). Status: imported.
 */
#define BP_L_GVZ 0165u

/**
 * Magnetic variation at the present position, BNR, deg, east positive, -180..180.
 *
 * Sent with every fix, in the heading format (BP_HDG_SIG, BP_HDG_RES); the flight software turns
 * the magnetic heading into a true heading with it (LLR-FCS-NAV-113). Source: icd:
 * docs/icd/avionics-buses.md section 2, label catalogue (label 147, magnetic variation, BNR).
 */
#define BP_L_MVAR 0147u

/**
 * UTC hours, minutes, tenths of minutes, BCD.
 *
 * 5 digits. Source: icd: docs/icd/avionics-buses.md section 2, label catalogue (label 125, UTC,
 * BCD). Status: imported.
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
 * Source: icd: docs/icd/avionics-buses.md section 2, label catalogue (label 125: hh mm.m, 5 BCD
 * digits). Status: imported.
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
 * Source: icd: docs/icd/avionics-buses.md section 2, maintenance word label 350 (two pages in
 * turn). Status: imported.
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
 * page p carries tests 16 p .. 16 p + 15. Source: icd: docs/icd/avionics-buses.md section 2,
 * maintenance word label 350 (page 0 tests 0-15, page 1 tests 16-31). Status: imported.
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
 * two words may be lost. Source: icd: docs/icd/avionics-buses.md section 2, receive validation
 * (refreshed within 3 transmit intervals). Status: imported.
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
 * CAN buses per lane: CAN-A, CAN-B and the engine bus CAN-E, count.
 *
 * Valid range 3 .. 3 count. Source: icd: docs/icd/avionics-buses.md section 3 (CAN-A and CAN-B of
 * each lane) and docs/icd/engine-bus.md section 1 (CAN-E).
 */
#define BP_CAN_BUSES 3u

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

/**
 * Bus index of CAN-E, the engine bus to the engine control units.
 *
 * Valid range 0 .. 2. Source: icd: docs/icd/engine-bus.md section 1.
 */
#define BP_CAN_E 2u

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
 * Source: icd: docs/icd/avionics-buses.md section 3, message catalogue (engine data 1). Status:
 * imported.
 */
#define BP_DOC_ENG_DAT1 0x380u

/**
 * CAN-B, EIU -> FCC: oil pressure and temperature, chip, filter bypass, + engine.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, message catalogue (engine data 2). Status:
 * imported.
 */
#define BP_DOC_ENG_DAT2 0x390u

/**
 * CAN-B, EIU -> FCC: N2, fuel flow, fuel pressure, + engine.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, message catalogue (engine data 3). Status:
 * imported.
 */
#define BP_DOC_ENG_DAT3 0x3A0u

/**
 * CAN-B, DMU -> FCC: gearbox oil pressure and temperatures, chips.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, message catalogue (drive train 1). Status:
 * imported.
 */
#define BP_DOC_DRV1 0x3C0u

/**
 * CAN-B, DMU -> FCC: rotor 1/rev, n/rev and tail shaft vibration.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, message catalogue (drive train 2). Status:
 * imported.
 */
#define BP_DOC_DRV2 0x3C1u

/**
 * CAN-B, DMU -> FCC: main gearbox input torque, tail gearbox output speed.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, message catalogue (drive train 3). Status:
 * imported.
 */
#define BP_DOC_DRV3 0x3C2u

/**
 * CAN-B, FQU -> FCC: fuel quantity of the three tanks.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, message catalogue (fuel quantity). Status:
 * imported.
 */
#define BP_DOC_FUEL1 0x3D0u

/**
 * CAN-B, FQU -> FCC: low-level, boost and transfer pump switches.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, message catalogue (fuel switches). Status:
 * imported.
 */
#define BP_DOC_FUEL2 0x3D1u

/**
 * CAN-B, MDL -> FCC: flight-management route, one segment per frame.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, message catalogue (route segment). Status:
 * imported.
 */
#define BP_DOC_ROUTE 0x3E0u

/**
 * CAN-B, MDL -> FCC: obstacle list, one segment per frame.
 *
 * The next data object code of the mission data loader after the route segment. Valid range 0 ..
 * 0x3FFF. Source: icd: docs/icd/avionics-buses.md section 3, message catalogue (obstacle segment).
 */
#define BP_DOC_OBST 0x3E1u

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
 * Obstacle segment, us.
 *
 * 100 Hz: a full list of HAL_OBST_MAX obstacles (194 segments) every 1.94 s, an empty list every 20
 * ms; 3.2 % of CAN-B, so the bus stays within its 50 % design load (46.8 %). Valid range 5000 ..
 * 1000000 us. Source: analysis: docs/icd/avionics-buses.md section 3, bus load and message
 * catalogue.
 */
#define BP_OBST_PERIOD_US 10000u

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
 * Sensor data messages: data valid; route segment: a route is loaded; obstacle segment: an obstacle
 * list is loaded.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, message catalogue (flags, byte 1 bits 4-7).
 * Status: imported.
 */
#define BP_F_VALID 0x10u

/**
 * Engine data 2: engine chip detector bridged.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, message catalogue (engine data 2 flags).
 * Status: imported.
 */
#define BP_F_ENG_CHIP 0x20u

/**
 * Engine data 2: fuel filter impending bypass.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, message catalogue (engine data 2 flags).
 * Status: imported.
 */
#define BP_F_ENG_FILTER 0x40u

/**
 * Engine data 3: the transfer valve of the fuel metering unit is on its reversion governor.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, message catalogue (engine data 3 flags).
 */
#define BP_F_ENG_REV 0x20u

/**
 * Engine data 2: monitoring data (oil temperature, chip, filter) valid.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, message catalogue (engine data 2 flags).
 * Status: imported.
 */
#define BP_F_ENG_MON_VALID 0x80u

/**
 * Drive-train data 1: main gearbox chip detector bridged.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, message catalogue (drive train 1 flags).
 * Status: imported.
 */
#define BP_F_MGB_CHIP 0x20u

/**
 * Drive-train data 1: tail gearbox chip detector bridged.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, message catalogue (drive train 1 flags).
 * Status: imported.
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
 * Byte holding the segment index (route and obstacle segments).
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_ROUTE_SEG_BYTE 2u

/**
 * First route or obstacle list byte of a segment.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_ROUTE_DATA_BYTE 3u

/**
 * Route or obstacle list bytes per segment.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, route segments (five route bytes per segment).
 * Status: imported.
 */
#define BP_ROUTE_SEG_LEN 5u

/**
 * Serialised route header: id, n, reference latitude, longitude and elevation, bytes.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, route segments.
 */
#define BP_ROUTE_HDR_BYTES 17u

/**
 * Serialised waypoint: latitude, longitude, altitude, minimum safe altitude, speed, type, bytes.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, route segments.
 */
#define BP_ROUTE_WPT_BYTES 19u

/**
 * Serialised CRC, bytes.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_ROUTE_CRC_BYTES 4u

/**
 * Longest serialised route, bytes.
 *
 * HAL_ROUTE_MAX waypoints. Source: icd: docs/icd/avionics-buses.md section 3, route segments
 * (16-waypoint route, 325 bytes).
 */
#define BP_ROUTE_BYTES_MAX 325u

/**
 * Offset of the waypoint count in the serialised route.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_ROUTE_N_BYTE 4u

/**
 * Offset of the reference elevation.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, route segments.
 */
#define BP_ROUTE_ELEV_BYTE 13u

/**
 * Offset of the reference point (latitude, then longitude) in the serialised route.
 *
 * Source: icd: docs/icd/avionics-buses.md section 3, route segments.
 */
#define BP_ROUTE_REF_BYTE 5u

/**
 * Serialised obstacle list header: upload number (4), obstacle count (1), bytes.
 *
 * Valid range 5 .. 5 bytes. Source: icd: docs/icd/avionics-buses.md section 3, obstacle segments.
 */
#define BP_OBST_HDR_BYTES 5u

/**
 * Offset of the obstacle count in the serialised obstacle list.
 *
 * Valid range 4 .. 4. Source: icd: docs/icd/avionics-buses.md section 3, obstacle segments.
 */
#define BP_OBST_N_BYTE 4u

/**
 * Serialised obstacle: kind (1), north, east, half length, half width, heading, bottom, top (4
 * each), group (1), bytes.
 *
 * Valid range 30 .. 30 bytes. Source: icd: docs/icd/avionics-buses.md section 3, obstacle segments.
 */
#define BP_OBST_REC_BYTES 30u

/**
 * Serialised CRC-32 of the obstacle list, bytes.
 *
 * Valid range 4 .. 4 bytes. Source: icd: docs/icd/avionics-buses.md section 3, obstacle segments.
 */
#define BP_OBST_CRC_BYTES 4u

/**
 * Longest serialised obstacle list, bytes.
 *
 * 5 + HAL_OBST_MAX x 30 + 4. Valid range 969 .. 969 bytes. Source: icd: docs/icd/avionics-buses.md
 * section 3, obstacle segments (32 obstacles, 969 bytes).
 */
#define BP_OBST_BYTES_MAX 969u

/**
 * Segments of the longest obstacle list (five bytes each); the segment index is one byte, count.
 *
 * Valid range 1 .. 255 count. Source: icd: docs/icd/avionics-buses.md section 3, obstacle segments
 * (194 segments).
 */
#define BP_OBST_SEGS_MAX 194u

/**
 * Largest distance of an obstacle centre from the route's reference point, north or east, m.
 *
 * The range the flight management accepts for a waypoint (FMS_POS_MAX, 4000 km: what
 * single-precision metres resolve to 0.25 m), so that obstacles can stand at the destination of a
 * long route. Valid range 1000.0 .. 8.0e6 m. Source: design: same limit as the route waypoints
 * (HLR-FCS-252).
 */
#define BP_OBST_POS_MAX 4.0e6f

/**
 * Largest half length or half width (radius) of an obstacle, m.
 *
 * A 10 km wall or block; anything larger is an area, not an obstacle. Valid range 1.0 .. 100000.0
 * m. Source: design: obstacle model, docs/icd/avionics-buses.md section 3.
 */
#define BP_OBST_SIZE_MAX 5000.0f

/**
 * Lowest bottom of an obstacle above the route's origin elevation, m.
 *
 * An obstacle standing in a valley below the origin. Valid range -10000.0 .. 0.0 m. Source: design:
 * obstacle model, docs/icd/avionics-buses.md section 3.
 */
#define BP_OBST_ALT_MIN (-1000.0f)

/**
 * Highest top of an obstacle above the route's origin elevation, m.
 *
 * Valid range 100.0 .. 20000.0 m. Source: design: obstacle model, docs/icd/avionics-buses.md
 * section 3.
 */
#define BP_OBST_ALT_MAX 10000.0f

/**
 * Heading of an obstacle's length axis: from 0 to below this value, deg.
 *
 * Valid range 360.0 .. 360.0 deg. Source: definition: a full turn.
 */
#define BP_OBST_HDG_MAX 360.0f

/**
 * Bytes of a 32-bit value, bytes.
 *
 * Source: standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825. Status:
 * imported.
 */
#define BP_U32_BYTES 4u

/**
 * Bytes of a 16-bit value, bytes.
 *
 * Valid range 2 .. 2 bytes. Source: definition.
 */
#define BP_U16_BYTES 2u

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
 * MCE status 2 link word: the channel is in backup mode (HAL_MCE_DISC_BACKUP), mask.
 *
 * bit 10, the first free bit above the state field. Valid range 0 .. 65535 mask. Source: icd:
 * docs/icd/avionics-buses.md section 3, message catalogue (MCE status 2).
 */
#define BP_MCE_LINK_BACKUP 0x0400u

/**
 * MCE status 2 link word: the channel hears the backup control unit (HAL_MCE_DISC_BK_LINK), mask.
 *
 * bit 11. Valid range 0 .. 65535 mask. Source: icd: docs/icd/avionics-buses.md section 3, message
 * catalogue (MCE status 2).
 */
#define BP_MCE_LINK_BK_LINK 0x0800u

/**
 * MCE status 2 link word: the lane's monitor is heard, able to check and hears this channel
 * (HAL_MCE_DISC_MON_OK), mask.
 *
 * bit 12, after the two bits of the backup control unit. Valid range 0 .. 65535 mask. Source: icd:
 * docs/icd/avionics-buses.md section 3, message catalogue (MCE status 2).
 */
#define BP_MCE_LINK_MON_OK 0x1000u

/**
 * MCE status 2 link word: the lane's monitor has tripped (HAL_MCE_DISC_MON_TRIP), mask.
 *
 * bit 13. Valid range 0 .. 65535 mask. Source: icd: docs/icd/avionics-buses.md section 3, message
 * catalogue (MCE status 2).
 */
#define BP_MCE_LINK_MON_TRIP 0x2000u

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
 * Source: icd: docs/icd/avionics-buses.md section 3, MCE protocol (position beyond +-1.05
 * rejected). Status: imported.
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
 * BP_DLC_SHORT. Source: icd: docs/icd/avionics-buses.md section 3, payload (fields in bytes 2-5 of
 * a 6-byte message). Status: imported.
 */
#define BP_NF_SHORT 2u

/**
 * Fields of a full data message.
 *
 * BP_DLC_FULL. Source: icd: docs/icd/avionics-buses.md section 3, payload (fields 0, 1, 2 in bytes
 * 2-7). Status: imported.
 */
#define BP_NF_FULL 3u

/**
 * Fields of a route or obstacle segment.
 *
 * bytes, not fields. Source: icd: docs/icd/avionics-buses.md section 3, message catalogue (route
 * segment: bytes, no 16-bit fields). Status: imported.
 */
#define BP_NF_SEGMENT 0u

/**
 * Servo position and command echo LSB.
 *
 * int16, 1 / 32767. Source: icd: docs/icd/avionics-buses.md section 3, message catalogue (position
 * int16, 1/32767). Status: imported.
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
 * uint16. Source: icd: docs/icd/avionics-buses.md section 3, message catalogue (BIT word uint16,
 * one bit per flag). Status: imported.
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
 * Source: definition: largest 16-bit two's-complement code. Status: imported.
 */
#define BP_I16_MAX 32767.0f

/**
 * Smallest int16 code.
 *
 * Source: definition: smallest 16-bit two's-complement code. Status: imported.
 */
#define BP_I16_MIN (-32768.0f)

/**
 * Largest uint16 code.
 *
 * Source: definition: largest 16-bit unsigned code. Status: imported.
 */
#define BP_U16_MAX 65535.0f

/**
 * 2^16, for sign extension.
 *
 * Source: definition: 2^16. Status: imported.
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
 * Source: standard: ISO 11898-1 fault confinement (error passive at 128); icd:
 * docs/icd/avionics-buses.md section 3, frame length and bus timing. Status: imported.
 */
#define BP_CAN_ERR_PASSIVE 128u

/**
 * Transmit error count at which a node goes bus-off.
 *
 * Source: standard: ISO 11898-1 fault confinement (bus-off at a transmit error count of 256); icd:
 * docs/icd/avionics-buses.md section 3, frame length and bus timing. Status: imported.
 */
#define BP_CAN_ERR_BUSOFF 256u

/* ---- Cross-channel data link ----------------------------------------------------------------- */

/**
 * UART FIFO per direction and partner, bytes.
 *
 * No UART part chosen; holds several of the largest CCDL frames. Source: assumed. Status: assumed.
 */
#define BP_CCDL_FIFO 1024u

/* ---- SPI devices ----------------------------------------------------------------------------- */

/**
 * Chip select of the IMU.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (chip select 0). Status: imported.
 */
#define BP_SPI_CS_IMU 0u

/**
 * Chip select of the analogue-input ADC.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (chip select 1). Status: imported.
 */
#define BP_SPI_CS_AIN 1u

/**
 * Chip select of the magnetometer.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (chip select 2). Status: imported.
 */
#define BP_SPI_CS_MAG 2u

/**
 * Burst read command word.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (burst command 0x6800). Status: imported.
 */
#define BP_ADIS_CMD_BURST 0x6800u

/**
 * Words after the command: DIAG_STAT, 3 gyro, 3 accel, TEMP, DATA_CNTR, CHECKSUM.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (DIAG_STAT, 3 gyro, 3 accel, TEMP_OUT,
 * DATA_CNTR, CHECKSUM). Status: imported.
 */
#define BP_ADIS_WORDS 10u

/**
 * Bytes clocked per burst: command word and 10 words.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (22-byte burst). Status: imported.
 */
#define BP_ADIS_LEN 22u

/**
 * Byte offset of DIAG_STAT in the received bytes.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (DIAG_STAT follows the 2-byte command word).
 * Status: imported.
 */
#define BP_ADIS_DATA 2u

/**
 * Bytes covered by the checksum, bytes.
 *
 * DIAG_STAT .. DATA_CNTR. Source: icd: docs/icd/avionics-buses.md section 5 (16-bit sum of the 18
 * bytes DIAG_STAT..DATA_CNTR). Status: imported.
 */
#define BP_ADIS_SUM_BYTES 18u

/**
 * Word index: DIAG_STAT.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (burst word order). Status: imported.
 */
#define BP_ADIS_W_DIAG 0u

/**
 * Word index: X_GYRO.
 *
 * Y, Z follow. Source: icd: docs/icd/avionics-buses.md section 5 (burst word order). Status:
 * imported.
 */
#define BP_ADIS_W_GYRO 1u

/**
 * Word index: X_ACCL.
 *
 * Y, Z follow. Source: icd: docs/icd/avionics-buses.md section 5 (burst word order). Status:
 * imported.
 */
#define BP_ADIS_W_ACCL 4u

/**
 * Word index: TEMP_OUT.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (burst word order). Status: imported.
 */
#define BP_ADIS_W_TEMP 7u

/**
 * Word index: DATA_CNTR.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (burst word order). Status: imported.
 */
#define BP_ADIS_W_CNTR 8u

/**
 * Word index: CHECKSUM.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (burst word order). Status: imported.
 */
#define BP_ADIS_W_SUM 9u

/**
 * Axes per sensor.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (X/Y/Z gyro and accelerometer). Status:
 * imported.
 */
#define BP_ADIS_AXES 3u

/**
 * Gyro LSB, deg/s.
 *
 * range +-819 deg/s. Source: icd: docs/icd/avionics-buses.md section 5, IMU details (gyro LSB 0.025
 * deg/s). Status: imported.
 */
#define BP_ADIS_GYRO_LSB_DPS 0.025f

/**
 * Accelerometer LSB, g.
 *
 * range +-8 g. Source: icd: docs/icd/avionics-buses.md section 5, IMU details (accelerometer LSB
 * 0.25 mg). Status: imported.
 */
#define BP_ADIS_ACCL_LSB_G 0.00025f

/**
 * Temperature LSB, deg C.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5, IMU details (temperature LSB 0.1 deg C).
 * Status: imported.
 */
#define BP_ADIS_TEMP_LSB_C 0.1f

/**
 * DIAG_STAT: sensor failure.
 *
 * also the self-test result. Source: icd: docs/icd/avionics-buses.md section 5, IMU details
 * (DIAG_STAT 0x20 sensor failure). Status: imported.
 */
#define BP_ADIS_DIAG_SENSOR 0x0020u

/**
 * DIAG_STAT bits that invalidate the data, mask.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5, IMU details (data invalid for mask 0x00EE).
 * Status: imported.
 */
#define BP_ADIS_DIAG_MASK 0x00EEu

/**
 * DIAG_STAT (this unit's status bits 8-13): a gyro outside its input range.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5, IMU details (status bit 8). Status: imported.
 */
#define BP_ADIS_DIAG_GYRO_SAT 0x0100u

/**
 * DIAG_STAT: an accelerometer outside its input range.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5, IMU details (status bit 9). Status: imported.
 */
#define BP_ADIS_DIAG_ACCL_SAT 0x0200u

/**
 * DIAG_STAT: sensor temperature outside the operating range.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5, IMU details (status bit 10). Status: imported.
 */
#define BP_ADIS_DIAG_TEMP 0x0400u

/**
 * DIAG_STAT: internal continuous BIT failed.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5, IMU details (status bit 11). Status: imported.
 */
#define BP_ADIS_DIAG_CBIT 0x0800u

/**
 * DIAG_STAT: power-on self-test completed.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5, IMU details (self-test done, bit 12). Status:
 * imported.
 */
#define BP_ADIS_DIAG_ST_DONE 0x1000u

/**
 * DIAG_STAT: power-on self-test failed.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5, IMU details (self-test failed, bit 13).
 * Status: imported.
 */
#define BP_ADIS_DIAG_ST_FAIL 0x2000u

/**
 * Output data interval, us.
 *
 * 2000 samples/s. Source: icd: docs/icd/avionics-buses.md section 5 (device output 2 kHz). Status:
 * imported.
 */
#define BP_ADIS_SAMPLE_US 500u

/**
 * Data invalid when DATA_CNTR has not changed for this long, us.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5, IMU details (stopped sample counter: invalid
 * after 5 ms). Status: imported.
 */
#define BP_IMU_STALE_US 5000u

/**
 * Channels.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (CH0..CH7). Status: imported.
 */
#define BP_ADS_CH 8u

/**
 * Bytes per word.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (24-bit words). Status: imported.
 */
#define BP_ADS_WORD 3u

/**
 * Bytes per frame: 10 words.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (30-byte frame). Status: imported.
 */
#define BP_ADS_LEN 30u

/**
 * Bytes covered by the CRC: STATUS and channel words, bytes.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (CRC over 27 bytes). Status: imported.
 */
#define BP_ADS_CRC_BYTES 27u

/**
 * Byte offset of the CRC word.
 *
 * CRC in its top 16 bits. Source: icd: docs/icd/avionics-buses.md section 5 (CRC in word 9, bytes
 * 27-29). Status: imported.
 */
#define BP_ADS_CRC_AT 27u

/**
 * STATUS: data-ready bits of the eight channels.
 *
 * Source: datasheet: TI ADS131M08, STATUS register DRDY7..DRDY0 (bits 7-0). Status: imported.
 */
#define BP_ADS_DRDY 0x00FFu

/**
 * STATUS: the device saw a corrupt command.
 *
 * Source: datasheet: TI ADS131M08, STATUS register CRC_ERR (bit 12). Status: imported.
 */
#define BP_ADS_CRC_ERR 0x1000u

/**
 * Full-scale input, V.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (full scale 1.2 V). Status: imported.
 */
#define BP_ADS_FS_V 1.2f

/**
 * Code at full scale (2^23).
 *
 * Source: definition: 2^23, full scale of a 24-bit two's-complement code. Status: imported.
 */
#define BP_ADS_FS_CODE 8388608.0f

/**
 * 24-bit sign bit.
 *
 * Source: definition: sign bit of a 24-bit two's-complement code. Status: imported.
 */
#define BP_ADS_SIGN 0x00800000u

/**
 * 2^24, for sign extension.
 *
 * Source: definition: 2^24. Status: imported.
 */
#define BP_ADS_RANGE 0x01000000

/**
 * Largest 24-bit code.
 *
 * Source: definition: largest 24-bit two's-complement code. Status: imported.
 */
#define BP_ADS_CODE_MAX 8388607.0f

/**
 * Smallest 24-bit code.
 *
 * Source: definition: smallest 24-bit two's-complement code. Status: imported.
 */
#define BP_ADS_CODE_MIN (-8388608.0f)

/**
 * Channel: cyclic longitudinal RVDT demodulator, V = position.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (inceptors on CH0-3). Status: imported.
 */
#define BP_AIN_LON 0u

/**
 * Channel: cyclic lateral RVDT demodulator.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (inceptors on CH0-3). Status: imported.
 */
#define BP_AIN_LAT 1u

/**
 * Channel: collective RVDT demodulator, V = lever 0..1.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (inceptors on CH0-3). Status: imported.
 */
#define BP_AIN_COLL 2u

/**
 * Channel: pedal RVDT demodulator.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (inceptors on CH0-3). Status: imported.
 */
#define BP_AIN_PED 3u

/**
 * Channel: hydraulic system 1 pressure transducer.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (hydraulics on CH4-5). Status: imported.
 */
#define BP_AIN_HYD1 4u

/**
 * Channel: hydraulic system 2 pressure transducer.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (hydraulics on CH4-5). Status: imported.
 */
#define BP_AIN_HYD2 5u

/**
 * Channel: RVDT excitation monitor.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (RVDT excitation on CH6). Status: imported.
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
 * nominal 0.9 V. Source: icd: docs/icd/avionics-buses.md section 5 (RVDT excitation valid 0.8-1.0
 * V). Status: imported.
 */
#define BP_AIN_EXC_MIN_V 0.8f

/**
 * Excitation monitor, highest valid, V.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (RVDT excitation valid 0.8-1.0 V). Status:
 * imported.
 */
#define BP_AIN_EXC_MAX_V 1.0f

/**
 * Millivolts per volt.
 *
 * and milliamps per amp. Source: definition: SI prefix milli. Status: imported.
 */
#define BP_MV_PER_V 1000.0f

/**
 * Burst read command byte.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (magnetometer command 0xA4). Status: imported.
 */
#define BP_MAG_CMD_READ 0xA4u

/**
 * Bytes per frame: command, status, 3 x 3, 2, CRC 2.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (15-byte magnetometer frame). Status: imported.
 */
#define BP_MAG_LEN 15u

/**
 * Byte offset of STATUS.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (magnetometer frame order). Status: imported.
 */
#define BP_MAG_STATUS 1u

/**
 * Byte offset of X.
 *
 * Y and Z follow, 3 bytes each. Source: icd: docs/icd/avionics-buses.md section 5 (magnetometer
 * frame order). Status: imported.
 */
#define BP_MAG_X 2u

/**
 * Byte offset of TEMP.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (magnetometer frame order). Status: imported.
 */
#define BP_MAG_TEMP 11u

/**
 * Byte offset of the CRC.
 *
 * over STATUS .. TEMP. Source: icd: docs/icd/avionics-buses.md section 5 (magnetometer frame
 * order). Status: imported.
 */
#define BP_MAG_CRC 13u

/**
 * Bytes covered by the CRC, bytes.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (CRC over STATUS..TEMP, 12 bytes). Status:
 * imported.
 */
#define BP_MAG_CRC_BYTES 12u

/**
 * Field LSB, nT.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (X/Y/Z int24 nT). Status: imported.
 */
#define BP_MAG_LSB_NT 1.0f

/**
 * Temperature LSB, deg C.
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (TEMP int16 0.01 deg C). Status: imported.
 */
#define BP_MAG_TEMP_LSB_C 0.01f

/**
 * STATUS: new data.
 *
 * No magnetometer part chosen; the HAL driver and the simulated device share these bits. Source:
 * assumed. Status: assumed.
 */
#define BP_MAG_ST_DRDY 0x01u

/**
 * STATUS: overflow.
 *
 * Field out of range. No magnetometer part chosen; the HAL driver and the simulated device share
 * these bits. Source: assumed. Status: assumed.
 */
#define BP_MAG_ST_OVF 0x02u

/**
 * STATUS: self-test failed.
 *
 * No magnetometer part chosen; the HAL driver and the simulated device share these bits. Source:
 * assumed. Status: assumed.
 */
#define BP_MAG_ST_FAIL 0x04u

/**
 * Magnetometer read interval, us (100 Hz).
 *
 * Source: icd: docs/icd/avionics-buses.md section 5 (read interval 10 ms). Status: imported.
 */
#define BP_MAG_PERIOD_US 10000u

/**
 * mag_read: field valid while its last good frame is at most this old, us.
 *
 * 3 reads. Source: icd: docs/icd/avionics-buses.md section 5 (valid while the last good frame is at
 * most 30 ms old). Status: imported.
 */
#define BP_MAG_FRESH_US 30000u

/* ---- I2C devices on the lane board ----------------------------------------------------------- */

/**
 * Message flag: read.
 *
 * Source: standard: NXP UM10204 I2C-bus specification (R/W bit 1: read). Status: imported.
 */
#define BP_I2C_RD 1u

/**
 * Power monitor address.
 *
 * Source: icd: docs/icd/avionics-buses.md section 6. Status: imported.
 */
#define BP_I2C_ADDR_INA226 0x40u

/**
 * Temperature sensor address.
 *
 * Source: icd: docs/icd/avionics-buses.md section 6. Status: imported.
 */
#define BP_I2C_ADDR_TMP117 0x48u

/**
 * FRAM (8 KiB, FM24CL64-like) address.
 *
 * Source: icd: docs/icd/avionics-buses.md section 6. Status: imported.
 */
#define BP_I2C_ADDR_FRAM 0x50u

/**
 * Current register.
 *
 * calibrated. Source: icd: docs/icd/avionics-buses.md section 6; datasheet: TI INA226 register map.
 * Status: imported.
 */
#define BP_INA226_CURRENT 0x04u

/**
 * Bus voltage register.
 *
 * Source: icd: docs/icd/avionics-buses.md section 6; datasheet: TI INA226 register map. Status:
 * imported.
 */
#define BP_INA226_VBUS 0x02u

/**
 * Manufacturer ID register.
 *
 * Source: icd: docs/icd/avionics-buses.md section 6; datasheet: TI INA226 register map. Status:
 * imported.
 */
#define BP_INA226_MFG 0xFEu

/**
 * Manufacturer ID ("TI").
 *
 * Source: icd: docs/icd/avionics-buses.md section 6; datasheet: TI INA226 manufacturer ID. Status:
 * imported.
 */
#define BP_INA226_MFG_ID 0x5449u

/**
 * Bus voltage LSB, V.
 *
 * Source: icd: docs/icd/avionics-buses.md section 6; datasheet: TI INA226 bus voltage LSB 1.25 mV.
 * Status: imported.
 */
#define BP_INA226_VBUS_LSB 0.00125f

/**
 * Current LSB with the board calibration, A.
 *
 * Source: icd: docs/icd/avionics-buses.md section 6 (current int16 x 0.1 mA with the board
 * calibration). Status: imported.
 */
#define BP_INA226_CUR_LSB 0.0001f

/**
 * Temperature register.
 *
 * Source: icd: docs/icd/avionics-buses.md section 6; datasheet: TI TMP117 register map. Status:
 * imported.
 */
#define BP_TMP117_TEMP 0x00u

/**
 * Device ID register.
 *
 * Source: icd: docs/icd/avionics-buses.md section 6; datasheet: TI TMP117 register map. Status:
 * imported.
 */
#define BP_TMP117_ID 0x0Fu

/**
 * Device ID.
 *
 * low 12 bits. Source: icd: docs/icd/avionics-buses.md section 6; datasheet: TI TMP117 device ID.
 * Status: imported.
 */
#define BP_TMP117_DEV_ID 0x0117u

/**
 * Device ID mask, mask.
 *
 * Source: icd: docs/icd/avionics-buses.md section 6 (device ID in the low 12 bits). Status:
 * imported.
 */
#define BP_TMP117_ID_MASK 0x0FFFu

/**
 * Temperature LSB, deg C.
 *
 * Source: icd: docs/icd/avionics-buses.md section 6; datasheet: TI TMP117 temperature LSB 7.8125 m
 * deg C. Status: imported.
 */
#define BP_TMP117_LSB_C 0.0078125f

/**
 * FRAM size, bytes.
 *
 * HAL_NVM_SIZE. Source: icd: docs/icd/avionics-buses.md section 6 (FRAM 8 KiB). Status: imported.
 */
#define BP_FRAM_SIZE 8192u

/**
 * Bytes per FRAM transaction.
 *
 * Source: icd: docs/icd/avionics-buses.md section 6 (64-byte chunks). Status: imported.
 */
#define BP_FRAM_CHUNK 64u

/**
 * FRAM memory address bytes, bytes.
 *
 * big-endian. Source: icd: docs/icd/avionics-buses.md section 6 (2-byte address). Status: imported.
 */
#define BP_FRAM_ADDR_BYTES 2u

/**
 * NVM page checked by one CBIT run, bytes.
 *
 * Source: icd: docs/icd/avionics-buses.md section 6 (CBIT checks one 1 KiB page per second).
 * Status: imported.
 */
#define BP_FRAM_PAGE 1024u

/**
 * NVM pages.
 *
 * Source: icd: docs/icd/avionics-buses.md section 6 (8 KiB in 1 KiB pages). Status: imported.
 */
#define BP_FRAM_PAGES 8u

/**
 * Retries of a transaction that was not acknowledged.
 *
 * Source: icd: docs/icd/avionics-buses.md section 6 (a transaction not acknowledged is retried
 * twice). Status: imported.
 */
#define BP_I2C_RETRIES 2u

/**
 * Bytes per device register, bytes.
 *
 * big-endian. Source: icd: docs/icd/avionics-buses.md section 6 (16-bit registers). Status:
 * imported.
 */
#define BP_REG_BYTES 2u

/**
 * Messages per transaction, count.
 *
 * write register, read data. Source: standard: NXP UM10204 I2C-bus specification, combined format
 * (write the register, repeated START, read the data).
 */
#define BP_I2C_MSG_MAX 2u

/**
 * Highest plausible bus voltage, V.
 *
 * INA226 range. Source: datasheet: TI INA226 (SBOS547), bus voltage 0 to 36 V.
 */
#define BP_VBUS_MAX_V 36.0f

/**
 * Two consecutive bus voltage reads must agree within this, V.
 *
 * Source: icd: docs/icd/avionics-buses.md section 6 (two reads must agree within 0.25 V). Status:
 * imported.
 */
#define BP_VBUS_AGREE_V 0.25f

/**
 * Lowest plausible board temperature, deg C.
 *
 * Source: datasheet: TI TMP117 (SNOSD82), operating range -55 to 150 deg C.
 */
#define BP_TEMP_MIN_C (-55.0f)

/**
 * Highest plausible board temperature, deg C.
 *
 * Source: datasheet: TI TMP117 (SNOSD82), operating range -55 to 150 deg C.
 */
#define BP_TEMP_MAX_C 150.0f

/* ---- Discretes and frequency input ----------------------------------------------------------- */

/**
 * Input: weight on wheels.
 *
 * closed on the ground. Source: icd: docs/icd/avionics-buses.md section 7. Status: imported.
 */
#define BP_DIN_WOW 0x01u

/**
 * Input: engine 1 switch IDLE contact.
 *
 * Source: icd: docs/icd/avionics-buses.md section 7. Status: imported.
 */
#define BP_DIN_ENG1_IDLE 0x02u

/**
 * Input: engine 1 switch FLY contact.
 *
 * Source: icd: docs/icd/avionics-buses.md section 7. Status: imported.
 */
#define BP_DIN_ENG1_FLY 0x04u

/**
 * Input: engine 2 switch IDLE contact.
 *
 * Source: icd: docs/icd/avionics-buses.md section 7. Status: imported.
 */
#define BP_DIN_ENG2_IDLE 0x08u

/**
 * Input: engine 2 switch FLY contact.
 *
 * Source: icd: docs/icd/avionics-buses.md section 7. Status: imported.
 */
#define BP_DIN_ENG2_FLY 0x10u

/**
 * Input: ground maintenance switch.
 *
 * Source: icd: docs/icd/avionics-buses.md section 7. Status: imported.
 */
#define BP_DIN_MAINT 0x20u

/**
 * Input: direct-law switch.
 *
 * Source: icd: docs/icd/avionics-buses.md section 7. Status: imported.
 */
#define BP_DIN_DIRECT 0x40u

/**
 * Input: servo engage relay auxiliary contact.
 *
 * read back. Source: icd: docs/icd/avionics-buses.md section 7. Status: imported.
 */
#define BP_DIN_RELAY 0x80u

/**
 * Input: rotor brake lever released contact (closed with the lever fully released).
 *
 * two contacts, one per end position, so that a broken wire or a stuck contact gives an invalid
 * code. Source: icd: docs/icd/avionics-buses.md section 7. Status: imported.
 */
#define BP_DIN_RBRK_OFF 0x100u

/**
 * Input: rotor brake lever applied contact (closed with the lever away from released).
 *
 * Source: icd: docs/icd/avionics-buses.md section 7. Status: imported.
 */
#define BP_DIN_RBRK_ON 0x200u

/**
 * Consecutive reads of the rotor brake lever with neither or both contacts closed before
 * BP_FLT_DIN_RBRK is reported (1 s at the lanes' 160 Hz), reads.
 *
 * both contacts open is normal while the lever travels; the last valid position is kept at once.
 * Valid range 1 .. 255 reads. Source: design: docs/design/robustness.md section 6. Status:
 * imported.
 */
#define BP_DIN_RBRK_BAD_READS 160u

/**
 * Consecutive reads of an engine switch with both its IDLE and FLY contacts closed before
 * BP_FLT_DIN_SWITCH is reported (100 ms at the lanes' 160 Hz), reads.
 *
 * both contacts closed is an invalid code: the last valid position is kept at once; it is reported
 * only when it lasts longer than the bounce of a make-before-break transit, so that a switch moved
 * quickly is not logged (robustness.md section 6). Valid range 1 .. 255 reads. Source: design:
 * docs/design/robustness.md section 6.
 */
#define BP_DIN_BOTH_READS 16u

/**
 * Output: servo engage relay coil.
 *
 * through the MCE interlock loop. Source: icd: docs/icd/avionics-buses.md section 7. Status:
 * imported.
 */
#define BP_DOUT_ENGAGE 0x01u

/**
 * Output: electric hydraulic pump.
 *
 * Source: icd: docs/icd/avionics-buses.md section 7. Status: imported.
 */
#define BP_DOUT_AUX_PUMP 0x02u

/**
 * Output: MASTER WARNING lamp.
 *
 * Source: icd: docs/icd/avionics-buses.md section 7. Status: imported.
 */
#define BP_DOUT_MW 0x04u

/**
 * Output: MASTER CAUTION lamp.
 *
 * Source: icd: docs/icd/avionics-buses.md section 7. Status: imported.
 */
#define BP_DOUT_MC 0x08u

/**
 * Rotor speed capture timer clock, Hz.
 *
 * Source: icd: docs/icd/avionics-buses.md section 7 (10 MHz capture timer). Status: imported.
 */
#define BP_NR_TIMER_HZ 10000000.0f

/**
 * Phonic wheel tooth frequency at 100 % NR, Hz.
 *
 * Source: icd: docs/icd/avionics-buses.md section 7 (1 kHz at 100 % NR). Status: imported.
 */
#define BP_NR_TOOTH_HZ 1000.0f

/**
 * Capture register: no signal.
 *
 * open circuit. Source: icd: docs/icd/avionics-buses.md section 7 (0 means no signal). Status:
 * imported.
 */
#define BP_NR_NO_SIGNAL 0u

/**
 * Capture register: period too long.
 *
 * rotor stopped. Source: icd: docs/icd/avionics-buses.md section 7 (0xFFFFFF means stopped).
 * Status: imported.
 */
#define BP_NR_OVERFLOW 0x00FFFFFFu

/* ---- Continuous built-in test (CBIT): test identities, periods, limits and persistence ------- */

/**
 * ARINC 429 parity error rate per receiver.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (test 0). Status: imported.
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
 * Source: icd: docs/icd/avionics-buses.md section 9 (test 3). Status: imported.
 */
#define BP_CB_A429_WRAP 3u

/**
 * CAN controller error state.
 *
 * active, passive, bus-off. Source: icd: docs/icd/avionics-buses.md section 9 (test 4). Status:
 * imported.
 */
#define BP_CB_CAN_STATE 4u

/**
 * CAN end-to-end error rate.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (test 5). Status: imported.
 */
#define BP_CB_CAN_E2E 5u

/**
 * CAN message refresh.
 *
 * timeout of any catalogue message. Source: icd: docs/icd/avionics-buses.md section 9 (test 6).
 * Status: imported.
 */
#define BP_CB_CAN_REFRESH 6u

/**
 * CAN bus load.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (test 7). Status: imported.
 */
#define BP_CB_CAN_LOAD 7u

/**
 * CAN transmit self-reception wrap-around.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (test 8). Status: imported.
 */
#define BP_CB_CAN_WRAP 8u

/**
 * CCDL HDLC frame check and framing error rate.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (test 9). Status: imported.
 */
#define BP_CB_CCDL 9u

/**
 * IMU SPI checksum failures.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (test 10). Status: imported.
 */
#define BP_CB_SPI_IMU 10u

/**
 * Analogue-input SPI CRC failures.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (test 11). Status: imported.
 */
#define BP_CB_SPI_AIN 11u

/**
 * Magnetometer SPI CRC failures.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (test 12). Status: imported.
 */
#define BP_CB_SPI_MAG 12u

/**
 * I2C acknowledge failures and timeouts.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (test 13). Status: imported.
 */
#define BP_CB_I2C 13u

/**
 * Board temperature.
 *
 * TMP117. Source: icd: docs/icd/avionics-buses.md section 9 (test 14). Status: imported.
 */
#define BP_CB_BRD_TEMP 14u

/**
 * Power rail voltage and current.
 *
 * INA226. Source: icd: docs/icd/avionics-buses.md section 9 (test 15). Status: imported.
 */
#define BP_CB_BRD_POWER 15u

/**
 * FRAM page read-back CRC.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (test 16). Status: imported.
 */
#define BP_CB_NVM_CRC 16u

/**
 * Number of CBIT tests, count.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (17 tests). Status: imported.
 */
#define BP_CB_N 17u

/**
 * Fast test period, us (100 Hz).
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (period 10 ms). Status: imported.
 */
#define BP_CB_FAST_US 10000u

/**
 * Medium test period, us (10 Hz).
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (period 100 ms). Status: imported.
 */
#define BP_CB_MED_US 100000u

/**
 * Slow test period (statistics window), us (1 Hz).
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (period 1 s). Status: imported.
 */
#define BP_CB_SLOW_US 1000000u

/**
 * Persistence: one failing run.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (persistence 1). Status: imported.
 */
#define BP_CB_PERSIST_1 1u

/**
 * Persistence: two consecutive failing runs.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (persistence 2). Status: imported.
 */
#define BP_CB_PERSIST_2 2u

/**
 * ARINC 429 parity errors above this per million words fail (1 %).
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (parity errors above 1 % of words). Status:
 * imported.
 */
#define BP_CB_PARITY_PPM 10000u

/**
 * ... and at least this many errors in the window.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (and at least 3 errors). Status: imported.
 */
#define BP_CB_PARITY_MIN 3u

/**
 * Failure-warning or test SSM words per window that fail.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (10 failure or test words). Status: imported.
 */
#define BP_CB_SSM_MAX 10u

/**
 * CAN E2E errors per window that fail.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (5 E2E errors on a bus). Status: imported.
 */
#define BP_CB_E2E_MAX 5u

/**
 * Measured load of a CAN bus above this fails, %.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (load above 70 %). Status: imported.
 */
#define BP_CB_LOAD_PCT 70u

/**
 * CCDL frame errors per partner per window that fail.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (5 frame errors from a partner). Status:
 * imported.
 */
#define BP_CB_CCDL_MAX 5u

/**
 * SPI check failures per window that fail.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (3 checksum, CRC or transfer failures). Status:
 * imported.
 */
#define BP_CB_SPI_MAX 3u

/**
 * I2C failures per window that fail.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (3 failed transactions). Status: imported.
 */
#define BP_CB_I2C_MAX 3u

/**
 * Board temperature warning limit, deg C.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (warning above 85 deg C). Status: imported.
 */
#define BP_CB_TEMP_WARN_C 85.0f

/**
 * Board temperature failure limit, deg C.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (failure above 105 deg C). Status: imported.
 */
#define BP_CB_TEMP_FAIL_C 105.0f

/**
 * Power rail low warning, V.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (voltage warning outside 24-30.5 V). Status:
 * imported.
 */
#define BP_CB_VOLT_WARN_LO 24.0f

/**
 * Power rail high warning, V.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (voltage warning outside 24-30.5 V). Status:
 * imported.
 */
#define BP_CB_VOLT_WARN_HI 30.5f

/**
 * Power rail low failure, V.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (voltage failure outside 22-32 V). Status:
 * imported.
 */
#define BP_CB_VOLT_FAIL_LO 22.0f

/**
 * Power rail high failure, V.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (voltage failure outside 22-32 V). Status:
 * imported.
 */
#define BP_CB_VOLT_FAIL_HI 32.0f

/**
 * Lane current warning, A.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (current warning above 2.5 A). Status:
 * imported.
 */
#define BP_CB_CUR_WARN_A 2.5f

/**
 * Lane current failure, A.
 *
 * Source: icd: docs/icd/avionics-buses.md section 9 (current failure above 3.0 A). Status:
 * imported.
 */
#define BP_CB_CUR_FAIL_A 3.0f

/**
 * Parts per million.
 *
 * Source: definition: parts per million. Status: imported.
 */
#define BP_PPM 1000000u

/**
 * CBIT detail: channel or partner in the high half, bit.
 *
 * Source: design: faults/hal_bus.ini (detail partner << 16 | errors).
 */
#define BP_CB_DETAIL_SHIFT 16u

/**
 * CBIT result: pass.
 *
 * Source: definition: CBIT results pass, warn and fail in rising order (avionics-buses.md section
 * 9).
 */
#define BP_CB_LEVEL_PASS 0u

/**
 * CBIT result: warning limit exceeded.
 *
 * Source: definition: CBIT results pass, warn and fail in rising order (avionics-buses.md section
 * 9).
 */
#define BP_CB_LEVEL_WARN 1u

/**
 * CBIT result: failure.
 *
 * Source: definition: CBIT results pass, warn and fail in rising order (avionics-buses.md section
 * 9).
 */
#define BP_CB_LEVEL_FAIL 2u

/**
 * CBIT detail: the device could not be read.
 *
 * Source: definition: above every detail a reading gives (at most 36000 mV).
 */
#define BP_CB_UNREADABLE 0xFFFFu

/**
 * Fault detail: channel or index in bits 8-15, bit.
 *
 * Source: design: faults/hal_bus.ini (detail channel << 8 | label).
 */
#define BP_DETAIL_CH_SHIFT 8u

/**
 * Fault detail: SSM in bits 12-13, bit.
 *
 * Source: design: faults/hal_bus.ini (detail SSM << 12 | channel << 8 | label).
 */
#define BP_DETAIL_SSM_SHIFT 12u

/**
 * Fault and CBIT detail: value in bits 0-15, mask.
 *
 * with the bus index above. Source: design: faults/hal_bus.ini (detail bus << 16 | TEC << 8 | REC).
 */
#define BP_DETAIL_LOW_MASK 0xFFFFu

/**
 * Fault and CBIT detail: CAN bus index (BP_CAN_A, BP_CAN_B) in bits 16-23, bit.
 *
 * Source: design: faults/hal_bus.ini (detail bus << 16 | TEC << 8 | REC).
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
 * recovered. Source: icd: docs/icd/avionics-buses.md section 8 (severity 0 info). Status: imported.
 */
#define BP_SEV_INFO 0u

/**
 * Severity: one message lost or rejected; data still valid.
 *
 * Source: icd: docs/icd/avionics-buses.md section 8 (severity 1 warning). Status: imported.
 */
#define BP_SEV_WARNING 1u

/**
 * Severity: data invalid.
 *
 * stale, failed or unavailable. Source: icd: docs/icd/avionics-buses.md section 8 (severity 2
 * fault). Status: imported.
 */
#define BP_SEV_FAULT 2u

/**
 * Source: HAL interface.
 *
 * call with a NULL output. Source: icd: docs/icd/avionics-buses.md section 8 (code group 0x00xx).
 * Status: imported.
 */
#define BP_SRC_HAL 0u

/**
 * Source: ARINC 429 receiver or transmitter.
 *
 * Source: icd: docs/icd/avionics-buses.md section 8 (code group 0x01xx). Status: imported.
 */
#define BP_SRC_A429 1u

/**
 * Source: CAN controller.
 *
 * Source: icd: docs/icd/avionics-buses.md section 8 (code group 0x02xx). Status: imported.
 */
#define BP_SRC_CAN 2u

/**
 * Source: CCDL UART.
 *
 * Source: icd: docs/icd/avionics-buses.md section 8 (code group 0x03xx). Status: imported.
 */
#define BP_SRC_CCDL 3u

/**
 * Source: SPI devices.
 *
 * Source: icd: docs/icd/avionics-buses.md section 8 (code group 0x04xx). Status: imported.
 */
#define BP_SRC_SPI 4u

/**
 * Source: I2C devices.
 *
 * Source: icd: docs/icd/avionics-buses.md section 8 (code group 0x05xx). Status: imported.
 */
#define BP_SRC_I2C 5u

/**
 * Source: discretes and frequency input.
 *
 * Source: icd: docs/icd/avionics-buses.md section 8 (code group 0x06xx). Status: imported.
 */
#define BP_SRC_DIO 6u

/**
 * Source: continuous built-in test.
 *
 * Source: icd: docs/icd/avionics-buses.md section 8 (code group 0x07xx). Status: imported.
 */
#define BP_SRC_CBIT 7u

/**
 * Fault code: group in the high byte, bit.
 *
 * Source: icd: docs/icd/avionics-buses.md section 8 (the group in the high byte of the code).
 * Status: imported.
 */
#define BP_FLT_GROUP_SHIFT 8u

/**
 * Fault code: groups 1..7, mask.
 *
 * Source: icd: avionics-buses.md section 8 (code groups 0x00xx to 0x07xx).
 */
#define BP_FLT_GROUP_MASK 7u

/**
 * Fault code: index in group 0..63, mask.
 *
 * Source: design: fault-catalogue.md (hal_bus: index 0-63 in the low byte).
 */
#define BP_FLT_INDEX_MASK 0x3Fu

/**
 * Fault counters per group, count.
 *
 * Source: design: fault-catalogue.md (hal_bus: index 0-63 in the low byte).
 */
#define BP_FLT_GROUP_SLOTS 64u

/**
 * Fault counters, count.
 *
 * 8 groups x 64. Source: design: fault-catalogue.md (8 groups of 64 codes).
 */
#define BP_FLT_SLOTS 512u

/**
 * Fault records kept.
 *
 * oldest overwritten. Source: icd: docs/icd/avionics-buses.md section 8 (the last 64 records are
 * kept). Status: imported.
 */
#define BP_FLT_LOG 64u

/**
 * A repeat of the same code is logged at most this often, us.
 *
 * always counted. Source: icd: docs/icd/avionics-buses.md section 8 (a code is recorded at most
 * every 100 ms). Status: imported.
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

/**
 * Drive train 3 field index: tail gearbox output speed.
 *
 * Valid range 0 .. 2. Source: icd: docs/icd/avionics-buses.md section 3, message catalogue, field
 * order of drive train 3. Status: imported.
 */
#define BP_DRV3_F_TR_SPEED 1u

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

/* ---- Electrical power monitor on CAN-B (electrical voltage, current, battery charge, status) ---- */

/**
 * Function code of the electrical power monitor.
 *
 * 100 + ATA 24: above every other function code of CAN-B, so that the slow electrical data have the
 * lowest priority and delay no engine, drive-train or fuel message (ATA 24 itself would put them
 * above the engine commands). Valid range 74 .. 127. Source: icd: docs/icd/avionics-buses.md
 * section 3, message catalogue (electrical data).
 */
#define BP_FID_EPM 124u

/**
 * CAN-B, EPM -> FCC: bus voltage; instances DC BUS 1, DC BUS 2, essential bus, battery bus.
 *
 * next free data object codes after the mission data loader. Valid range 0 .. 0x3FFF. Source: icd:
 * docs/icd/avionics-buses.md section 3, message catalogue (electrical data).
 */
#define BP_DOC_ELEC_V 0x3F0u

/**
 * CAN-B, EPM -> FCC: current; instances generator 1, generator 2, battery (positive: discharging).
 *
 * after the voltages, with room for four more. Valid range 0 .. 0x3FFF. Source: icd:
 * docs/icd/avionics-buses.md section 3, message catalogue (electrical data).
 */
#define BP_DOC_ELEC_A 0x3F8u

/**
 * CAN-B, EPM -> FCC: battery state of charge.
 *
 * after the currents. Valid range 0 .. 0x3FFF. Source: icd: docs/icd/avionics-buses.md section 3,
 * message catalogue (electrical data).
 */
#define BP_DOC_ELEC_SOC 0x3FCu

/**
 * CAN-B, EPM -> FCC: status word (HAL_ELEC_ST_*).
 *
 * after the state of charge. Valid range 0 .. 0x3FFF. Source: icd: docs/icd/avionics-buses.md
 * section 3, message catalogue (electrical data).
 */
#define BP_DOC_ELEC_ST 0x3FDu

/**
 * Electrical data messages, us (5 Hz).
 *
 * slow data: the alerts have persistence times of 0.5 s and more; nine 4-byte frames at 5 Hz add
 * 1.1 % to the CAN-B load. Valid range 6250 .. 1000000 us (5 Hz). Source: icd:
 * docs/icd/avionics-buses.md section 3, message catalogue (electrical data).
 */
#define BP_ELEC_PERIOD_US 200000u

/**
 * Voltage LSB, V.
 *
 * uint16: 0 to 655 V. Valid range 0.0 .. 1.0 V. Source: icd: docs/icd/avionics-buses.md section 3,
 * message catalogue (electrical data).
 */
#define BP_SCALE_VOLT 0.01f

/**
 * Current LSB, A.
 *
 * int16: -3276 to 3276 A, above the current into a bus fault. Valid range 0.0 .. 10.0 A. Source:
 * icd: docs/icd/avionics-buses.md section 3, message catalogue (electrical data).
 */
#define BP_SCALE_AMP 0.1f

/**
 * Instances of the electrical voltage message, count.
 *
 * DC BUS 1, DC BUS 2, essential bus, battery bus. Valid range 4 .. 4 count. Source: icd:
 * docs/icd/avionics-buses.md section 3, message catalogue (electrical data).
 */
#define BP_ELEC_V_COUNT 4u

/**
 * Electrical voltage instance: DC BUS 1.
 *
 * instance order of the message. Valid range 0 .. 3. Source: icd: docs/icd/avionics-buses.md
 * section 3, message catalogue (electrical data).
 */
#define BP_ELEC_V_BUS1 0u

/**
 * Electrical voltage instance: DC BUS 2.
 *
 * instance order of the message. Valid range 0 .. 3. Source: icd: docs/icd/avionics-buses.md
 * section 3, message catalogue (electrical data).
 */
#define BP_ELEC_V_BUS2 1u

/**
 * Electrical voltage instance: essential bus.
 *
 * instance order of the message. Valid range 0 .. 3. Source: icd: docs/icd/avionics-buses.md
 * section 3, message catalogue (electrical data).
 */
#define BP_ELEC_V_ESS 2u

/**
 * Electrical voltage instance: battery bus.
 *
 * instance order of the message. Valid range 0 .. 3. Source: icd: docs/icd/avionics-buses.md
 * section 3, message catalogue (electrical data).
 */
#define BP_ELEC_V_BATT 3u

/**
 * Instances of the electrical current message, count.
 *
 * generator 1, generator 2, battery. Valid range 3 .. 3 count. Source: icd:
 * docs/icd/avionics-buses.md section 3, message catalogue (electrical data).
 */
#define BP_ELEC_A_COUNT 3u

/**
 * Electrical current instance: generator 1.
 *
 * instance order of the message. Valid range 0 .. 2. Source: icd: docs/icd/avionics-buses.md
 * section 3, message catalogue (electrical data).
 */
#define BP_ELEC_A_GEN1 0u

/**
 * Electrical current instance: generator 2.
 *
 * instance order of the message. Valid range 0 .. 2. Source: icd: docs/icd/avionics-buses.md
 * section 3, message catalogue (electrical data).
 */
#define BP_ELEC_A_GEN2 1u

/**
 * Electrical current instance: battery (positive: discharging).
 *
 * instance order of the message. Valid range 0 .. 2. Source: icd: docs/icd/avionics-buses.md
 * section 3, message catalogue (electrical data).
 */
#define BP_ELEC_A_BAT 2u

/* ---- Engine bus CAN-E (docs/icd/engine-bus.md) ----------------------------------------------- */

/**
 * ARINC 825 function code of the engine control units (ATA 76, engine controls).
 *
 * Valid range 0 .. 127. Source: icd: docs/icd/engine-bus.md section 1.1.
 */
#define BP_FID_ECU 76u

/**
 * Data object code of the supervision of engine 1 (engine 2: + 1), sent by the lanes.
 *
 * Valid range 0 .. 0x3FFF. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_DOC_ECU_SUP 0x500u

/**
 * Data object code of ECU status 1 of engine 1 channel A (+ 2 x engine + channel).
 *
 * Valid range 0 .. 0x3FFF. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_DOC_ECU_STS1 0x580u

/**
 * Data object code of ECU status 2 of engine 1 channel A (+ 2 x engine + channel).
 *
 * Valid range 0 .. 0x3FFF. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_DOC_ECU_STS2 0x590u

/**
 * Instances of an ECU status message: two engines x two channels (instance 2 x engine + channel),
 * count.
 *
 * Valid range 4 .. 4 count. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_ECU_CHANNELS 4u

/**
 * Channels of an engine control unit (A, B), count.
 *
 * Valid range 2 .. 2 count. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_ECU_CH_PER_ENG 2u

/**
 * Transmit interval of ECU status 1, us.
 *
 * Valid range 5000 .. 100000 us. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_ECU_STS1_PERIOD_US 10000u

/**
 * Transmit interval of ECU status 2, us.
 *
 * Valid range 5000 .. 100000 us. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_ECU_STS2_PERIOD_US 20000u

/**
 * Supervision flag: on ground.
 *
 * Valid range 0x20 .. 0x20. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_F_ECU_GROUND 0x20u

/**
 * Supervision flag: idle request.
 *
 * Valid range 0x40 .. 0x40. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_F_ECU_IDLE 0x40u

/**
 * Supervision flag: start inhibit.
 *
 * Valid range 0x80 .. 0x80. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_F_ECU_INHIBIT 0x80u

/**
 * Status 1 flag: the channel is in control.
 *
 * Valid range 0x20 .. 0x20. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_F_ECU_CONTROL 0x20u

/**
 * Status 1 flag: the channel is healthy.
 *
 * Valid range 0x40 .. 0x40. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_F_ECU_HEALTHY 0x40u

/**
 * Status 1 flag: the channel governs alone (AUTONOMOUS).
 *
 * Valid range 0x80 .. 0x80. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_F_ECU_AUTO 0x80u

/**
 * Status 2 flag: a topping limit acts.
 *
 * Valid range 0x20 .. 0x20. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_F_ECU_LIMIT 0x20u

/**
 * Status 2 flag: the reversion test has passed since power-up.
 *
 * Valid range 0x40 .. 0x40. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_F_ECU_REV_PASS 0x40u

/**
 * Status 2 flag: the reversion test failed.
 *
 * Valid range 0x80 .. 0x80. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_F_ECU_REV_FAIL 0x80u

/**
 * State word of status 1: bits of the engine state.
 *
 * Valid range 0x0F .. 0x0F. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_ECU_STATE_MASK 0x0Fu

/**
 * State word of status 1: shift of the abort reason (4 bits), bits.
 *
 * Valid range 4 .. 4 bits. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_ECU_ABORT_SHIFT 4u

/**
 * State word of status 1: shift of the relight count (4 bits), bits.
 *
 * Valid range 8 .. 8 bits. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_ECU_RELIGHT_SHIFT 8u

/**
 * State word of status 1: OEI ratings in use.
 *
 * Valid range 0x1000 .. 0x1000. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_ECU_SW_OEI 0x1000u

/**
 * State word of status 1: failure latched.
 *
 * Valid range 0x2000 .. 0x2000. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_ECU_SW_FAILED 0x2000u

/**
 * State word of status 1: N2 overspeed trip latched.
 *
 * Valid range 0x4000 .. 0x4000. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_ECU_SW_OSP 0x4000u

/**
 * State word of status 1: start inhibited.
 *
 * Valid range 0x8000 .. 0x8000. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_ECU_SW_INHIBIT 0x8000u

/**
 * Information word of status 2: the transfer valve reports the reversion.
 *
 * Valid range 0x2000 .. 0x2000. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_ECU_INFO_REV 0x2000u

/**
 * Information word of status 2: the reversion test runs.
 *
 * Valid range 0x4000 .. 0x4000. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_ECU_INFO_TEST 0x4000u

/**
 * Field of the supervision that holds the selection word (OEI training in bits 0-1).
 *
 * Valid range 2 .. 2. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_ECU_SUP_F_SEL 2u

/**
 * Field of ECU status 1 (state word) and status 2 (fault word).
 *
 * Valid range 0 .. 0. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_ECU_STS_F_WORD 0u

/**
 * Field of ECU status 1 (fuel demand) and status 2 (information word).
 *
 * Valid range 1 .. 1. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_ECU_STS_F_WF 1u

/**
 * Field of ECU status 1 (N2 reference) and status 2 (torque margin).
 *
 * Valid range 2 .. 2. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define BP_ECU_STS_F_REF 2u

/**
 * Detail of BP_FLT_NULL_ENG_MON from ecu_read: this value + 2 x engine + channel.
 *
 * above any engine number, so that the two callers are told apart. Valid range 0x100 .. 0x100.
 * Source: definition.
 */
#define BP_ECU_DETAIL_READ 0x100u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((BP_CAN_E_BPS) >= 125000u) && ((BP_CAN_E_BPS) <= 1000000u), prm_BP_CAN_E_BPS);
AZOS_STATIC_ASSERT(((BP_CAN_BUSES) >= 3u) && ((BP_CAN_BUSES) <= 3u), prm_BP_CAN_BUSES);
AZOS_STATIC_ASSERT((BP_CAN_E) <= 2u, prm_BP_CAN_E);
AZOS_STATIC_ASSERT((BP_DOC_OBST) <= (0x3FFF), prm_BP_DOC_OBST);
AZOS_STATIC_ASSERT(((BP_OBST_PERIOD_US) >= 5000u) && ((BP_OBST_PERIOD_US) <= 1000000u), prm_BP_OBST_PERIOD_US);
AZOS_STATIC_ASSERT(((BP_OBST_HDR_BYTES) >= 5u) && ((BP_OBST_HDR_BYTES) <= 5u), prm_BP_OBST_HDR_BYTES);
AZOS_STATIC_ASSERT(((BP_OBST_N_BYTE) >= 4u) && ((BP_OBST_N_BYTE) <= 4u), prm_BP_OBST_N_BYTE);
AZOS_STATIC_ASSERT(((BP_OBST_REC_BYTES) >= 30u) && ((BP_OBST_REC_BYTES) <= 30u), prm_BP_OBST_REC_BYTES);
AZOS_STATIC_ASSERT(((BP_OBST_CRC_BYTES) >= 4u) && ((BP_OBST_CRC_BYTES) <= 4u), prm_BP_OBST_CRC_BYTES);
AZOS_STATIC_ASSERT(((BP_OBST_BYTES_MAX) >= 969u) && ((BP_OBST_BYTES_MAX) <= 969u), prm_BP_OBST_BYTES_MAX);
AZOS_STATIC_ASSERT(((BP_OBST_SEGS_MAX) >= 1u) && ((BP_OBST_SEGS_MAX) <= 255u), prm_BP_OBST_SEGS_MAX);
AZOS_STATIC_ASSERT(((BP_U16_BYTES) >= 2u) && ((BP_U16_BYTES) <= 2u), prm_BP_U16_BYTES);
AZOS_STATIC_ASSERT((BP_MCE_LINK_BACKUP) <= 65535u, prm_BP_MCE_LINK_BACKUP);
AZOS_STATIC_ASSERT((BP_MCE_LINK_BK_LINK) <= 65535u, prm_BP_MCE_LINK_BK_LINK);
AZOS_STATIC_ASSERT((BP_MCE_LINK_MON_OK) <= 65535u, prm_BP_MCE_LINK_MON_OK);
AZOS_STATIC_ASSERT((BP_MCE_LINK_MON_TRIP) <= 65535u, prm_BP_MCE_LINK_MON_TRIP);
AZOS_STATIC_ASSERT(((BP_DIN_RBRK_BAD_READS) >= 1u) && ((BP_DIN_RBRK_BAD_READS) <= 255u), prm_BP_DIN_RBRK_BAD_READS);
AZOS_STATIC_ASSERT(((BP_DIN_BOTH_READS) >= 1u) && ((BP_DIN_BOTH_READS) <= 255u), prm_BP_DIN_BOTH_READS);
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
AZOS_STATIC_ASSERT((BP_DRV3_F_TR_SPEED) <= 2u, prm_BP_DRV3_F_TR_SPEED);
AZOS_STATIC_ASSERT((BP_ADIS_X) <= 2u, prm_BP_ADIS_X);
AZOS_STATIC_ASSERT((BP_ADIS_Y) <= 2u, prm_BP_ADIS_Y);
AZOS_STATIC_ASSERT((BP_ADIS_Z) <= 2u, prm_BP_ADIS_Z);
AZOS_STATIC_ASSERT(((BP_HDLC_ESC_BYTES) >= 2u) && ((BP_HDLC_ESC_BYTES) <= 2u), prm_BP_HDLC_ESC_BYTES);
AZOS_STATIC_ASSERT(((HAL_SITL_MAINT_LINES) >= 1u) && ((HAL_SITL_MAINT_LINES) <= 1024u), prm_HAL_SITL_MAINT_LINES);
AZOS_STATIC_ASSERT(((BP_FID_EPM) >= 74u) && ((BP_FID_EPM) <= 127u), prm_BP_FID_EPM);
AZOS_STATIC_ASSERT((BP_DOC_ELEC_V) <= (0x3FFF), prm_BP_DOC_ELEC_V);
AZOS_STATIC_ASSERT((BP_DOC_ELEC_A) <= (0x3FFF), prm_BP_DOC_ELEC_A);
AZOS_STATIC_ASSERT((BP_DOC_ELEC_SOC) <= (0x3FFF), prm_BP_DOC_ELEC_SOC);
AZOS_STATIC_ASSERT((BP_DOC_ELEC_ST) <= (0x3FFF), prm_BP_DOC_ELEC_ST);
AZOS_STATIC_ASSERT(((BP_ELEC_PERIOD_US) >= 6250u) && ((BP_ELEC_PERIOD_US) <= 1000000u), prm_BP_ELEC_PERIOD_US);
AZOS_STATIC_ASSERT(((BP_ELEC_V_COUNT) >= 4u) && ((BP_ELEC_V_COUNT) <= 4u), prm_BP_ELEC_V_COUNT);
AZOS_STATIC_ASSERT((BP_ELEC_V_BUS1) <= 3u, prm_BP_ELEC_V_BUS1);
AZOS_STATIC_ASSERT((BP_ELEC_V_BUS2) <= 3u, prm_BP_ELEC_V_BUS2);
AZOS_STATIC_ASSERT((BP_ELEC_V_ESS) <= 3u, prm_BP_ELEC_V_ESS);
AZOS_STATIC_ASSERT((BP_ELEC_V_BATT) <= 3u, prm_BP_ELEC_V_BATT);
AZOS_STATIC_ASSERT(((BP_ELEC_A_COUNT) >= 3u) && ((BP_ELEC_A_COUNT) <= 3u), prm_BP_ELEC_A_COUNT);
AZOS_STATIC_ASSERT((BP_ELEC_A_GEN1) <= 2u, prm_BP_ELEC_A_GEN1);
AZOS_STATIC_ASSERT((BP_ELEC_A_GEN2) <= 2u, prm_BP_ELEC_A_GEN2);
AZOS_STATIC_ASSERT((BP_ELEC_A_BAT) <= 2u, prm_BP_ELEC_A_BAT);
AZOS_STATIC_ASSERT((BP_FID_ECU) <= 127u, prm_BP_FID_ECU);
AZOS_STATIC_ASSERT((BP_DOC_ECU_SUP) <= (0x3FFF), prm_BP_DOC_ECU_SUP);
AZOS_STATIC_ASSERT((BP_DOC_ECU_STS1) <= (0x3FFF), prm_BP_DOC_ECU_STS1);
AZOS_STATIC_ASSERT((BP_DOC_ECU_STS2) <= (0x3FFF), prm_BP_DOC_ECU_STS2);
AZOS_STATIC_ASSERT(((BP_ECU_CHANNELS) >= 4u) && ((BP_ECU_CHANNELS) <= 4u), prm_BP_ECU_CHANNELS);
AZOS_STATIC_ASSERT(((BP_ECU_CH_PER_ENG) >= 2u) && ((BP_ECU_CH_PER_ENG) <= 2u), prm_BP_ECU_CH_PER_ENG);
AZOS_STATIC_ASSERT(((BP_ECU_STS1_PERIOD_US) >= 5000u) && ((BP_ECU_STS1_PERIOD_US) <= 100000u), prm_BP_ECU_STS1_PERIOD_US);
AZOS_STATIC_ASSERT(((BP_ECU_STS2_PERIOD_US) >= 5000u) && ((BP_ECU_STS2_PERIOD_US) <= 100000u), prm_BP_ECU_STS2_PERIOD_US);
AZOS_STATIC_ASSERT(((BP_F_ECU_GROUND) >= (0x20)) && ((BP_F_ECU_GROUND) <= (0x20)), prm_BP_F_ECU_GROUND);
AZOS_STATIC_ASSERT(((BP_F_ECU_IDLE) >= (0x40)) && ((BP_F_ECU_IDLE) <= (0x40)), prm_BP_F_ECU_IDLE);
AZOS_STATIC_ASSERT(((BP_F_ECU_INHIBIT) >= (0x80)) && ((BP_F_ECU_INHIBIT) <= (0x80)), prm_BP_F_ECU_INHIBIT);
AZOS_STATIC_ASSERT(((BP_F_ECU_CONTROL) >= (0x20)) && ((BP_F_ECU_CONTROL) <= (0x20)), prm_BP_F_ECU_CONTROL);
AZOS_STATIC_ASSERT(((BP_F_ECU_HEALTHY) >= (0x40)) && ((BP_F_ECU_HEALTHY) <= (0x40)), prm_BP_F_ECU_HEALTHY);
AZOS_STATIC_ASSERT(((BP_F_ECU_AUTO) >= (0x80)) && ((BP_F_ECU_AUTO) <= (0x80)), prm_BP_F_ECU_AUTO);
AZOS_STATIC_ASSERT(((BP_F_ECU_LIMIT) >= (0x20)) && ((BP_F_ECU_LIMIT) <= (0x20)), prm_BP_F_ECU_LIMIT);
AZOS_STATIC_ASSERT(((BP_F_ECU_REV_PASS) >= (0x40)) && ((BP_F_ECU_REV_PASS) <= (0x40)), prm_BP_F_ECU_REV_PASS);
AZOS_STATIC_ASSERT(((BP_F_ECU_REV_FAIL) >= (0x80)) && ((BP_F_ECU_REV_FAIL) <= (0x80)), prm_BP_F_ECU_REV_FAIL);
AZOS_STATIC_ASSERT(((BP_ECU_STATE_MASK) >= (0x0F)) && ((BP_ECU_STATE_MASK) <= (0x0F)), prm_BP_ECU_STATE_MASK);
AZOS_STATIC_ASSERT(((BP_ECU_ABORT_SHIFT) >= 4u) && ((BP_ECU_ABORT_SHIFT) <= 4u), prm_BP_ECU_ABORT_SHIFT);
AZOS_STATIC_ASSERT(((BP_ECU_RELIGHT_SHIFT) >= 8u) && ((BP_ECU_RELIGHT_SHIFT) <= 8u), prm_BP_ECU_RELIGHT_SHIFT);
AZOS_STATIC_ASSERT(((BP_ECU_SW_OEI) >= (0x1000)) && ((BP_ECU_SW_OEI) <= (0x1000)), prm_BP_ECU_SW_OEI);
AZOS_STATIC_ASSERT(((BP_ECU_SW_FAILED) >= (0x2000)) && ((BP_ECU_SW_FAILED) <= (0x2000)), prm_BP_ECU_SW_FAILED);
AZOS_STATIC_ASSERT(((BP_ECU_SW_OSP) >= (0x4000)) && ((BP_ECU_SW_OSP) <= (0x4000)), prm_BP_ECU_SW_OSP);
AZOS_STATIC_ASSERT(((BP_ECU_SW_INHIBIT) >= (0x8000)) && ((BP_ECU_SW_INHIBIT) <= (0x8000)), prm_BP_ECU_SW_INHIBIT);
AZOS_STATIC_ASSERT(((BP_ECU_INFO_REV) >= (0x2000)) && ((BP_ECU_INFO_REV) <= (0x2000)), prm_BP_ECU_INFO_REV);
AZOS_STATIC_ASSERT(((BP_ECU_INFO_TEST) >= (0x4000)) && ((BP_ECU_INFO_TEST) <= (0x4000)), prm_BP_ECU_INFO_TEST);
AZOS_STATIC_ASSERT(((BP_ECU_SUP_F_SEL) >= 2u) && ((BP_ECU_SUP_F_SEL) <= 2u), prm_BP_ECU_SUP_F_SEL);
AZOS_STATIC_ASSERT((BP_ECU_STS_F_WORD) <= 0u, prm_BP_ECU_STS_F_WORD);
AZOS_STATIC_ASSERT(((BP_ECU_STS_F_WF) >= 1u) && ((BP_ECU_STS_F_WF) <= 1u), prm_BP_ECU_STS_F_WF);
AZOS_STATIC_ASSERT(((BP_ECU_STS_F_REF) >= 2u) && ((BP_ECU_STS_F_REF) <= 2u), prm_BP_ECU_STS_F_REF);
AZOS_STATIC_ASSERT(((BP_ECU_DETAIL_READ) >= (0x100)) && ((BP_ECU_DETAIL_READ) <= (0x100)), prm_BP_ECU_DETAIL_READ);

#include "bus_faults.h"

#endif /* BUS_PARAMS_H */
