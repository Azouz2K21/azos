/* GENERATED from params/fcs_ccdl.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_ccdl_params.h
 * @brief Parameters of the cross-channel data link messages (fcs_ccdl.c, fcs_p0_io.c and the CCDL
 *        faults of fcs_health.c), each with its unit and source.
 *
 * Source "ICD" means the value is fixed by the CCDL message layout (docs/icd/avionics-buses.md,
 * section "CCDL messages"); "sized" means chosen here for the stated purpose.
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/fcs_ccdl.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-CCDL-001 fcs_ccdl_params.h shall define each parameter of params/fcs_ccdl.ini
 *      with the value and type written there, and the compilation shall stop when an integer
 *      parameter is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_CCDL_PARAMS_H
#define FCS_CCDL_PARAMS_H

#include "azos/azos_types.h"

/* ---- Layout ---------------------------------------------------------------------------------- */

/**
 * Layout version in byte 0 of every message.
 *
 * A receiver rejects any other version. Version 4: positions as WGS-84 position codes (GNSS,
 * selected waypoint, position-hold reference). Version 5: tail rotor drive flags at the end of the
 * command message. Version 6: channel 2, the vision message (fcs_vis.c, FVS_MSG_*). Version 7:
 * FCS_CCDL_RA_NCD in the sensor message's validity word. Version 8: the rotor brake lever in the
 * sensor message's discretes. Source: icd. Status: imported.
 */
#define FCS_CCDL_VERSION 8u

/**
 * Bit of the sensor message's validity word: this lane's radar altimeter sends no computed data
 * (HAL_E_NCD); its valid bit (SG_RADALT) is then clear.
 *
 * The top bit; bits 0 to SG_COUNT - 1 are the groups' valid bits. Every lane must know whether
 * another lane's radar is out of track or failed (HLR-FCS-136). Valid range 0 .. 65535. Source:
 * icd. Status: imported.
 */
#define FCS_CCDL_RA_NCD 0x8000u

/**
 * Message type in byte 1: lane sensor message (channel 0), ASCII 'S'.
 *
 * ICD. Source: icd. Status: imported.
 */
#define FCS_CCDL_TYPE_SENSORS 0x53u

/**
 * Message type in byte 1: lane command message (channel 1), ASCII 'C'.
 *
 * ICD. Source: icd. Status: imported.
 */
#define FCS_CCDL_TYPE_COMMANDS 0x43u

/**
 * Header: version, type, lane, lane state (one byte each), sequence number, bytes.
 *
 * 4 bytes. ICD. Source: icd. Status: imported.
 */
#define FCS_CCDL_HDR_BYTES 8u

/**
 * Trailer: CRC-32 of every byte before it, little-endian, bytes.
 *
 * ICD. Source: icd. Status: imported.
 */
#define FCS_CCDL_CRC_BYTES 4u

/**
 * Byte offsets of the header fields.
 *
 * ICD. Source: icd. Status: imported.
 */
#define FCS_CCDL_OFF_VERSION 0u

/**
 * Byte offsets of the header fields.
 *
 * ICD. Source: icd. Status: imported.
 */
#define FCS_CCDL_OFF_TYPE 1u

/**
 * Byte offsets of the header fields.
 *
 * ICD. Source: icd. Status: imported.
 */
#define FCS_CCDL_OFF_LANE 2u

/**
 * Payload of the sensor message: validity (2), IMU (31), AHRS (12), air data (32), radar altimeter
 * (4), GNSS (28), inceptors (16), rotor (4), engines (32), magnetometer (12), servo positions (16),
 * hydraulics (8), bus voltage (4), selections (12), selected waypoint (8), buttons (4), discretes
 * (8), route upload (8) bytes, bytes.
 *
 * Sum of the fields of ccdl_sensor_msg_t as serialised by fcs_ccdl.c. Source: icd:
 * ccdl_sensor_msg_t (fcs_types.h), serialised by fcs_ccdl.c. Status: imported.
 */
#define FCS_CCDL_SENS_PAYLOAD 241u

/**
 * Whole sensor message, bytes.
 *
 * HAL_CCDL_MAX at most. ICD. Source: icd. Status: imported.
 */
#define FCS_CCDL_SENS_BYTES (FCS_CCDL_HDR_BYTES + FCS_CCDL_SENS_PAYLOAD + FCS_CCDL_CRC_BYTES)

/**
 * Payload of the command message: state bytes and modes (6), servo commands (16), integrators (16),
 * guidance states (44), position-hold reference (8), cue bytes (3), cue values (12), MCE channel
 * records (32), FMS state (10), obstacle list and path (13), tail rotor drive flags (1) bytes.
 *
 * ICD. Source: icd. Status: imported.
 */
#define FCS_CCDL_CMD_PAYLOAD 161u

/**
 * Whole command message, bytes.
 *
 * HAL_CCDL_MAX at most. ICD. Source: icd. Status: imported.
 */
#define FCS_CCDL_CMD_BYTES (FCS_CCDL_HDR_BYTES + FCS_CCDL_CMD_PAYLOAD + FCS_CCDL_CRC_BYTES)

/**
 * Control-law integrators carried in the command message.
 *
 * ccdl_cmd_msg_t::integ. ICD. Source: icd. Status: imported.
 */
#define FCS_CCDL_INTEG_N 4u

/**
 * Cockpit selections carried in the sensor message, count.
 *
 * One per autopilot selection, ccdl_sensor_msg_t::sel[SEL_COUNT]; checked against the message by a
 * static assertion in fcs_ccdl.c. Valid range 3 .. 3 count. Source: icd: ccdl_sensor_msg_t::sel
 * (fcs_types.h). Status: imported.
 */
#define FCS_CCDL_SEL_N 3u

/* ---- Reception ------------------------------------------------------------------------------- */

/**
 * A counter less than this ahead of the last accepted one (modulo 2^32) is newer.
 *
 * Half the range of the 32-bit sequence counter: serial number arithmetic, so a counter that has
 * wrapped is still recognised as newer. Source: standard: RFC 1982 (serial number arithmetic).
 * Status: imported.
 */
#define FCS_CCDL_SEQ_HALF 0x80000000u

/**
 * Frames a rejected-message indication is held for fault management, frames.
 *
 * 100 ms: CBIT (80 Hz) samples it every 12.5 ms, so it is seen at least eight times. Valid range 1
 * .. 255 frames. Source: analysis: CBIT sampling period (fcs_health.c, 80 Hz). Status: imported.
 */
#define FCS_CCDL_REJ_HOLD 16u

/**
 * Fault detail of a rejected message: channel * stride + sending lane.
 *
 * Larger than the lanes, so channel and sending lane read back from one detail byte; the same
 * stride as FCS_ACT_DETAIL_STRIDE. Source: definition. Status: imported.
 */
#define FCS_CCDL_DETAIL_STRIDE 16u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT((FCS_CCDL_RA_NCD) <= 65535u, prm_FCS_CCDL_RA_NCD);
AZOS_STATIC_ASSERT(((FCS_CCDL_SEL_N) >= 3u) && ((FCS_CCDL_SEL_N) <= 3u), prm_FCS_CCDL_SEL_N);
AZOS_STATIC_ASSERT(((FCS_CCDL_REJ_HOLD) >= 1u) && ((FCS_CCDL_REJ_HOLD) <= 255u), prm_FCS_CCDL_REJ_HOLD);

#endif /* FCS_CCDL_PARAMS_H */
