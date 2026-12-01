/**
 * @file fcs_ccdl_params.h
 * @brief Parameters of the cross-channel data link messages (fcs_ccdl.c, fcs_p0_io.c and the
 *        CCDL faults of fcs_health.c), each with its unit and source.
 *
 * Source "ICD" means the value is fixed by the CCDL message layout (docs/icd/avionics-buses.md,
 * section "CCDL messages"); "sized" means chosen here for the stated purpose.
 */
#ifndef FCS_CCDL_PARAMS_H
#define FCS_CCDL_PARAMS_H

/* ---- Layout ---------------------------------------------------------------------------------- */

/** Layout version in byte 0 of every message. A receiver rejects any other version. ICD. */
#define FCS_CCDL_VERSION 1u
/** Message type in byte 1: lane sensor message (channel 0), ASCII 'S'. ICD. */
#define FCS_CCDL_TYPE_SENSORS 0x53u
/** Message type in byte 1: lane command message (channel 1), ASCII 'C'. ICD. */
#define FCS_CCDL_TYPE_COMMANDS 0x43u
/** Header: version, type, lane, lane state (one byte each), sequence number (4 bytes). ICD. */
#define FCS_CCDL_HDR_BYTES 8u
/** Trailer: CRC-32 of every byte before it, little-endian. ICD. */
#define FCS_CCDL_CRC_BYTES 4u
/** Byte offsets of the header fields. ICD. */
#define FCS_CCDL_OFF_VERSION 0u
#define FCS_CCDL_OFF_TYPE 1u
#define FCS_CCDL_OFF_LANE 2u
/** Payload of the sensor message: validity (2), IMU (31), AHRS (12), air data (32), radar
    altimeter (4), GNSS (24), inceptors (16), rotor (4), engines (32), magnetometer (12), servo
    positions (16), hydraulics (8), bus voltage (4), selections (20), buttons (4), discretes (7),
    route upload (8) bytes. ICD. */
#define FCS_CCDL_SENS_PAYLOAD 236u
/** Whole sensor message, bytes (HAL_CCDL_MAX at most). ICD. */
#define FCS_CCDL_SENS_BYTES (FCS_CCDL_HDR_BYTES + FCS_CCDL_SENS_PAYLOAD + FCS_CCDL_CRC_BYTES)
/** Payload of the command message: state bytes and modes (6), servo commands (16), integrators
    (16), guidance states (52), cue bytes (3), cue values (12), MCE channel records (32), FMS state
    (10) bytes. ICD. */
#define FCS_CCDL_CMD_PAYLOAD 147u
/** Whole command message, bytes (HAL_CCDL_MAX at most). ICD. */
#define FCS_CCDL_CMD_BYTES (FCS_CCDL_HDR_BYTES + FCS_CCDL_CMD_PAYLOAD + FCS_CCDL_CRC_BYTES)
/** Control-law integrators carried in the command message (ccdl_cmd_msg_t::integ). ICD. */
#define FCS_CCDL_INTEG_N 4u
/** Cockpit selections carried in the sensor message (ccdl_sensor_msg_t::sel). ICD. */
#define FCS_CCDL_SEL_N 5u

/* ---- Reception ------------------------------------------------------------------------------- */

/** A counter less than this ahead of the last accepted one (modulo 2^32) is newer. */
#define FCS_CCDL_SEQ_HALF 0x80000000u
/** Frames a rejected-message indication is held for fault management (100 ms: CBIT samples it
    every 12.5 ms). Sized. */
#define FCS_CCDL_REJ_HOLD 16u
/** Fault detail of a rejected message: channel * stride + sending lane (as the other FCS
    faults). */
#define FCS_CCDL_DETAIL_STRIDE 16u

#endif /* FCS_CCDL_PARAMS_H */
