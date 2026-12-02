/* GENERATED from params/fcs_maint.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_maint_params.h
 * @brief Parameters of the NVM fault log and of the maintenance replies (fcs_maint.c), each with
 *        its unit and source.
 *
 * Source "layout" means the value is fixed by the fault-log format in NVM (version LOG_VERSION,
 * docs/icd/avionics-buses.md, section "Fault log in NVM"); "sized" means chosen here for the
 * stated purpose.
 *
 * Domain: airborne, DAL B. Every value, its unit, range and source is defined in params/fcs_maint.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-MAINT-001 fcs_maint_params.h shall define each parameter of params/fcs_maint.ini
 *      with the value and type written there, and the compilation shall stop when an integer
 *      parameter is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_MAINT_PARAMS_H
#define FCS_MAINT_PARAMS_H

#include "fcs_lane_params.h"
#include "hal.h"
#include "azos/azos_types.h"

/* ---- Fault log ------------------------------------------------------------------------------- */

/**
 * Fault-log header marker.
 *
 * "AZFL". Layout. Source: icd: avionics-buses.md NVM fault log, layout version 3.
 */
#define LOG_MAGIC 0x4C465A41u

/**
 * Fault-log format version: 3, byte-wise records with 16-bit fault codes and the site of the
 * detection (source, file, function-name CRC, line).
 *
 * Layout. Source: icd: avionics-buses.md NVM fault log, layout version 3.
 */
#define LOG_VERSION 3u

/**
 * Format version 1 (8-bit fault codes, records as laid out in RAM): at power-up its power-cycle
 * count and sequence number are kept and its records erased.
 *
 * Layout. Source: icd: avionics-buses.md NVM fault log, layout version 3.
 */
#define LOG_VERSION_V1 1u

/**
 * Format version 2 (20-byte records without the site of the detection): at power-up its power-cycle
 * count and sequence number are kept and its records erased.
 *
 * Layout. Source: icd: avionics-buses.md NVM fault log, layout version 3.
 */
#define LOG_VERSION_V2 2u

/**
 * NVM address of the fault-log header.
 *
 * Layout. Source: icd: avionics-buses.md NVM fault log, layout version 3.
 */
#define LOG_HDR_ADDR 0u

/**
 * Header: marker (4), version (2), record count (2), head (2), power cycles (2), next sequence
 * number (4) and CRC-32 of these (4) bytes, little-endian, bytes.
 *
 * Layout. Source: icd: avionics-buses.md NVM fault log, layout version 3.
 */
#define LOG_HDR_BYTES 20u

/**
 * NVM address of the first fault record.
 *
 * Layout. Source: icd: avionics-buses.md NVM fault log, layout version 3.
 */
#define LOG_REC_ADDR 64u

/**
 * Record: sequence number (4), time since power-up in 10 ms (4), power cycle (2), fault code (2),
 * detail, flight phase, law and lane (1 each), source (2), file ID (2), function-name CRC (2), line
 * (2) and CRC-32 of these (4) bytes, little-endian, bytes.
 *
 * Layout. Source: icd: avionics-buses.md NVM fault log, layout version 3.
 */
#define LOG_REC_BYTES 28u

/**
 * Fault records held, count.
 *
 * The oldest record is overwritten. Sized: the records (LOG_REC_ADDR + LOG_CAP * LOG_REC_BYTES =
 * 5664 bytes) end before the AZOS fault-log window (FCS_NVM_AZOS_LOG_ADDR, 6400). Source: icd:
 * avionics-buses.md NVM fault log, layout version 3 (records 0..199).
 */
#define LOG_CAP 200u

/**
 * Records listed by the faultlog command.
 *
 * Sized. Source: analysis. Status: imported.
 */
#define LOG_LIST 20u

/**
 * Time stamp unit of a record: 10 ms per count, us.
 *
 * Layout. Source: icd: avionics-buses.md NVM fault log, layout version 3 (time since power-up in 10
 * ms).
 */
#define LOG_US_PER_CS 10000u

/**
 * Time stamp counts per second, count.
 *
 * Layout. Source: icd: avionics-buses.md NVM fault log, layout version 3 (time since power-up in 10
 * ms).
 */
#define LOG_CS_PER_S 100u

/**
 * Fault detail that matches any detail when asking whether a fault is active.
 *
 * AZOS_U8_MAX, kept out of the details the FCS faults report, so that it can stand for any detail.
 * Source: definition.
 */
#define FCS_DETAIL_ANY 0xFFu

/* ---- Maintenance replies --------------------------------------------------------------------- */

/**
 * Fault lines of the status reply at most, count.
 *
 * The reply queue (maint_rsp) holds LNP_MAINT_RSP_DEPTH lines: the two status lines, the line of
 * faults not listed and END take the other four. Valid range 1 .. 255 count. Source: design:
 * control-law-design.md 2.4.
 */
#define MNT_STATUS_FAULT_LINES (LNP_MAINT_RSP_DEPTH - 4u)

/**
 * Reply lines that the maintenance I/O process (P3) passes to the maintenance port per run, count.
 *
 * At 80 Hz a full reply queue (LNP_MAINT_RSP_DEPTH lines) drains in six runs, 75 ms. Valid range 1
 * .. LNP_MAINT_RSP_DEPTH count. Source: design: fcs_io.c fcs_proc_maint_io.
 */
#define MNT_LINES_PER_FRAME 8u

/**
 * Actuator index meaning that no actuator is being rigged.
 *
 * Outside the actuator indices 0 .. 3 (fwd, left, right, tail). Valid range 0xFF .. 0xFF. Source:
 * definition: fcs_lane.h fcs_p2_t.rig_act, fcs_types.h msg_tlm_health_t.rig_act.
 */
#define MNT_RIG_NONE 0xFFu

/* ---- Text of the maintenance replies --------------------------------------------------------- */

/**
 * Base of the decimal numbers in the replies.
 *
 * Valid range 10 .. 10. Source: definition.
 */
#define MNT_DEC_BASE 10u

/**
 * Decimal digits of the largest azos_u32 (4294967295), count.
 *
 * Valid range 10 .. 10 count. Source: definition.
 */
#define MNT_U32_DIGITS 10u

/**
 * Characters of a one-digit string: the digit and the terminator, bytes.
 *
 * Valid range 2 .. 2 bytes. Source: definition.
 */
#define MNT_DIGIT_STR 2u

/**
 * Scale of a number written with three decimals (put_f3).
 *
 * Three decimals show servo positions and rigging commands to 0.001 of the travel. Valid range 1000
 * .. 1000. Source: definition.
 */
#define MNT_F3_SCALE 1000u

/**
 * Largest magnitude written with three decimals; larger values are written as this.
 *
 * Its scaled value (MNT_F3_SCALE) fits an azos_u32 with room for rounding. Valid range 0 ..
 * 4294967.0. Source: definition.
 */
#define MNT_F3_MAX 999999.0f

/**
 * Added before the conversion to an integer, which truncates, to round to the nearest.
 *
 * Valid range 0.5 .. 0.5. Source: definition.
 */
#define MNT_ROUND_HALF 0.5f

/**
 * Weight of the first decimal of a number typed in a command (parse_num); each further decimal is
 * MNT_DEC_STEP times smaller.
 *
 * Valid range 0 .. 1. Source: definition.
 */
#define MNT_DEC_STEP 0.1f

/**
 * Hexadecimal digits of an azos_u32 (put_x), count.
 *
 * Valid range 8 .. 8 count. Source: definition.
 */
#define MNT_HEX_DIGITS 8u

/**
 * Hexadecimal digits of an azos_u16 (put_x): the function-name CRC of a fault record, count.
 *
 * Valid range 1 .. MNT_HEX_DIGITS count. Source: definition: 16 bits at 4 bits per hexadecimal
 * digit.
 */
#define MNT_HEX16_DIGITS 4u

/**
 * Characters of the hexadecimal prefix "0x", count.
 *
 * Valid range 2 .. 2 count. Source: definition.
 */
#define MNT_HEX_PREFIX 2u

/**
 * Bits of one hexadecimal digit, bits.
 *
 * Valid range 4 .. 4 bits. Source: definition.
 */
#define MNT_NIBBLE_BITS 4u

/**
 * Mask of one hexadecimal digit.
 *
 * Valid range 0xF .. 0xF. Source: definition.
 */
#define MNT_NIBBLE_MASK 0xFu

/**
 * Buffer of the command word of a maintenance line, with its terminator, bytes.
 *
 * Longer than the longest command (clearlog, 8 characters); a longer word is cut and is then
 * unknown. Valid range 9 .. HAL_MAINT_MAX bytes. Source: design: fcs_maint.c fcs_maint_command.
 */
#define MNT_CMD_CHARS 16u

/**
 * Buffer of the actuator word of the rig command, with its terminator, bytes.
 *
 * Longer than the longest actuator name (right, 5 characters). Valid range 6 .. HAL_MAINT_MAX
 * bytes. Source: design: fcs_maint.c cmd_rig.
 */
#define MNT_ACT_CHARS 8u

/**
 * Buffer of the position word of the rig command, with its terminator, bytes.
 *
 * Room for a sign, digits and decimals of a position in -1 .. 1. Valid range 8 .. HAL_MAINT_MAX
 * bytes. Source: design: fcs_maint.c cmd_rig.
 */
#define MNT_NUM_CHARS 16u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((MNT_STATUS_FAULT_LINES) >= 1u) && ((MNT_STATUS_FAULT_LINES) <= 255u), prm_MNT_STATUS_FAULT_LINES);
AZOS_STATIC_ASSERT(((MNT_LINES_PER_FRAME) >= 1u) && ((MNT_LINES_PER_FRAME) <= (LNP_MAINT_RSP_DEPTH)), prm_MNT_LINES_PER_FRAME);
AZOS_STATIC_ASSERT((MNT_RIG_NONE) >= (0xFF), prm_MNT_RIG_NONE);
AZOS_STATIC_ASSERT(((MNT_DEC_BASE) >= 10u) && ((MNT_DEC_BASE) <= 10u), prm_MNT_DEC_BASE);
AZOS_STATIC_ASSERT(((MNT_U32_DIGITS) >= 10u) && ((MNT_U32_DIGITS) <= 10u), prm_MNT_U32_DIGITS);
AZOS_STATIC_ASSERT(((MNT_DIGIT_STR) >= 2u) && ((MNT_DIGIT_STR) <= 2u), prm_MNT_DIGIT_STR);
AZOS_STATIC_ASSERT(((MNT_F3_SCALE) >= 1000u) && ((MNT_F3_SCALE) <= 1000u), prm_MNT_F3_SCALE);
AZOS_STATIC_ASSERT(((MNT_HEX_DIGITS) >= 8u) && ((MNT_HEX_DIGITS) <= 8u), prm_MNT_HEX_DIGITS);
AZOS_STATIC_ASSERT(((MNT_HEX16_DIGITS) >= 1u) && ((MNT_HEX16_DIGITS) <= (MNT_HEX_DIGITS)), prm_MNT_HEX16_DIGITS);
AZOS_STATIC_ASSERT(((MNT_HEX_PREFIX) >= 2u) && ((MNT_HEX_PREFIX) <= 2u), prm_MNT_HEX_PREFIX);
AZOS_STATIC_ASSERT(((MNT_NIBBLE_BITS) >= 4u) && ((MNT_NIBBLE_BITS) <= 4u), prm_MNT_NIBBLE_BITS);
AZOS_STATIC_ASSERT(((MNT_NIBBLE_MASK) >= (0xF)) && ((MNT_NIBBLE_MASK) <= (0xF)), prm_MNT_NIBBLE_MASK);
AZOS_STATIC_ASSERT(((MNT_CMD_CHARS) >= 9u) && ((MNT_CMD_CHARS) <= (HAL_MAINT_MAX)), prm_MNT_CMD_CHARS);
AZOS_STATIC_ASSERT(((MNT_ACT_CHARS) >= 6u) && ((MNT_ACT_CHARS) <= (HAL_MAINT_MAX)), prm_MNT_ACT_CHARS);
AZOS_STATIC_ASSERT(((MNT_NUM_CHARS) >= 8u) && ((MNT_NUM_CHARS) <= (HAL_MAINT_MAX)), prm_MNT_NUM_CHARS);

#endif /* FCS_MAINT_PARAMS_H */
