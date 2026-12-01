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
#include "azos/azos_types.h"

/* ---- Fault log ------------------------------------------------------------------------------- */

/**
 * Fault-log header marker.
 *
 * "AZFL". Layout. Source: assumed. Status: assumed.
 */
#define LOG_MAGIC 0x4C465A41u

/**
 * Fault-log format version: 2, byte-wise records with 16-bit fault codes.
 *
 * Layout. Source: assumed. Status: assumed.
 */
#define LOG_VERSION 2u

/**
 * Format version 1 (8-bit fault codes, records as laid out in RAM): at power-up its power-cycle
 * count and sequence number are kept and its records erased.
 *
 * Layout. Source: assumed. Status: assumed.
 */
#define LOG_VERSION_V1 1u

/**
 * NVM address of the fault-log header.
 *
 * Layout. Source: assumed. Status: assumed.
 */
#define LOG_HDR_ADDR 0u

/**
 * Header: marker (4), version (2), record count (2), head (2), power cycles (2), next sequence
 * number (4) and CRC-32 of these (4) bytes, little-endian, bytes.
 *
 * Layout. Source: assumed. Status: assumed.
 */
#define LOG_HDR_BYTES 20u

/**
 * NVM address of the first fault record.
 *
 * Layout. Source: assumed. Status: assumed.
 */
#define LOG_REC_ADDR 64u

/**
 * Record: sequence number (4), time since power-up in 10 ms (4), power cycle (2), fault code (2),
 * detail, flight phase, law and lane (1 each) and CRC-32 of these (4) bytes, little-endian, bytes.
 *
 * Layout. Source: assumed. Status: assumed.
 */
#define LOG_REC_BYTES 20u

/**
 * Fault records held.
 *
 * oldest overwritten. Sized. Source: analysis. Status: assumed.
 */
#define LOG_CAP 256u

/**
 * Records listed by the faultlog command.
 *
 * Sized. Source: analysis. Status: imported.
 */
#define LOG_LIST 20u

/**
 * Time stamp unit of a record: 10 ms per count.
 *
 * Layout. Source: definition. Status: assumed.
 */
#define LOG_US_PER_CS 10000u

/**
 * Time stamp counts per second.
 *
 * Layout. Source: definition. Status: assumed.
 */
#define LOG_CS_PER_S 100u

/**
 * Fault detail that matches any detail when asking whether a fault is active.
 *
 * Source: assumed. Status: assumed.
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

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((MNT_STATUS_FAULT_LINES) >= 1u) && ((MNT_STATUS_FAULT_LINES) <= 255u), prm_MNT_STATUS_FAULT_LINES);
AZOS_STATIC_ASSERT(((MNT_LINES_PER_FRAME) >= 1u) && ((MNT_LINES_PER_FRAME) <= (LNP_MAINT_RSP_DEPTH)), prm_MNT_LINES_PER_FRAME);
AZOS_STATIC_ASSERT((MNT_RIG_NONE) >= (0xFF), prm_MNT_RIG_NONE);

#endif /* FCS_MAINT_PARAMS_H */
