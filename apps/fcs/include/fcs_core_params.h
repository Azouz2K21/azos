/* GENERATED from params/fcs_core.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_core_params.h
 * @brief Core constants of the flight control software: frame timing, physical constants, the sizes
 *        of the inter-partition messages and of the partition tables (fcs_types.h, fcs_lane.h).
 *
 * The values were the hand-written constants of fcs_types.h and fcs_lane.h. Frame counts
 * are derived from times through FCS_FRAMES() (full rate, 160 Hz) and FCS_HALF_FRAMES() (80 Hz).
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/fcs_core.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-CORE-001 fcs_core_params.h shall define each parameter of params/fcs_core.ini
 *      with the value and type written there, and the compilation shall stop when an integer
 *      parameter is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_CORE_PARAMS_H
#define FCS_CORE_PARAMS_H

#include "azos/azos_limits.h"
#include "azos/azos_types.h"

/* ---- Frame timing ---------------------------------------------------------------------------- */

/**
 * Rate of the full-rate processes, which run every minor frame (160), Hz.
 *
 * One minor frame of the AZOS schedule (AZOS_MINOR_US); 1000000 us per second. Valid range 1 ..
 * 1000000 Hz. Source: definition. Status: imported.
 */
#define FCS_RATE_HZ (1000000u / AZOS_MINOR_US)

/**
 * Period of the full-rate processes (6.25 ms), s.
 *
 * One minor frame; 1e-6 s per us. Valid range 0 .. 1 s. Source: definition. Status: imported.
 */
#define FCS_DT ((azos_f32)AZOS_MINOR_US * 1.0e-6f)

/**
 * Period of the half-rate processes, which run in alternate minor frames (12.5 ms), s.
 *
 * Two minor frames. Valid range 0 .. 1 s. Source: definition. Status: imported.
 */
#define FCS_DT_HALF (2.0f * FCS_DT)

/**
 * Full-rate frames in a time given in milliseconds, to the nearest frame, frames.
 *
 * 1000 us per ms; half a frame added to round to the nearest. Source: definition. Status: imported.
 */
#define FCS_FRAMES(ms) ((((azos_u32)(ms) * 1000u) + (AZOS_MINOR_US / 2u)) / AZOS_MINOR_US)

/**
 * Half-rate frames in a time given in milliseconds, to the nearest frame, frames.
 *
 * A half-rate frame is two minor frames; one minor frame added to round to the nearest. Source:
 * definition. Status: imported.
 */
#define FCS_HALF_FRAMES(ms) ((((azos_u32)(ms) * 1000u) + AZOS_MINOR_US) / (2u * AZOS_MINOR_US))

/* ---- Physical and mathematical constants ----------------------------------------------------- */

/**
 * Gravity, m/s^2.
 *
 * Standard acceleration of gravity. Valid range 9.8 .. 9.81 m/s^2. Source: standard: ISO 80000-3
 * (standard acceleration of free fall). Status: imported.
 */
#define FCS_G 9.80665f

/**
 * Pi.
 *
 * To single precision. Valid range 3.14159 .. 3.1416. Source: definition. Status: imported.
 */
#define FCS_PI 3.14159265f

/**
 * Degrees to radians, rad/deg.
 *
 * 180 degrees per pi radians. Valid range 0 .. 1 rad/deg. Source: definition. Status: imported.
 */
#define FCS_D2R (FCS_PI / 180.0f)

/* ---- Maintenance interlock ------------------------------------------------------------------- */

/**
 * Rotor speed below which maintenance mode, rigging and the initiated BIT are allowed, %.
 *
 * Rotor stopped (HLR-FCS-065, HLR-FCS-080): a rotor turning slowly in the wind stays below 5 %,
 * while any engine-driven rotation is far above it. Valid range 0 .. 100 %. Source: design:
 * HLR-FCS-065, HLR-FCS-080 (docs/do178c/SRS-HLR.md). Status: imported.
 */
#define FCS_MAINT_NR_MAX 5.0f

/* ---- Message layouts ------------------------------------------------------------------------- */

/**
 * Serialised record of one MCE channel (fcs_act.c), bytes.
 *
 * State, flags, link bits and discretes (1 byte each), BIT word and current (2 bytes each). Valid
 * range 8 .. 8 bytes. Source: design: docs/design/actuators-mce.md (channel record). Status:
 * imported.
 */
#define FCS_ACT_REC_BYTES 8u

/**
 * Serialised record of one actuator (fcs_act.c), bytes.
 *
 * Equalisation offset (2 bytes), force-fight level and actuator flags (1 byte each). Valid range 4
 * .. 4 bytes. Source: design: docs/design/actuators-mce.md (actuator record). Status: imported.
 */
#define FCS_ACT_UNIT_BYTES 4u

/**
 * Marker of a telemetry frame on the display data bus (fcs_bus_msg_t::magic).
 *
 * ASCII "AZOS". Source: icd: fcs_bus_msg_t (fcs_types.h), decoded by the simulator. Status:
 * imported.
 */
#define FCS_BUS_MAGIC 0x415A4F53u

/**
 * Alignment bytes after the sending lane in a telemetry frame (fcs_bus_msg_t::pad), bytes.
 *
 * The marker and the counter take 8 bytes and the lane one: 3 more bytes start the P0 telemetry on
 * a 4-byte boundary. Valid range 3 .. 3 bytes. Source: icd: fcs_bus_msg_t (fcs_types.h). Status:
 * imported.
 */
#define FCS_BUS_PAD_BYTES 3u

/**
 * Size of a control-law state (largest implementation, apps/fcs/lanes), bytes.
 *
 * Room for the largest of the three control-law states; a multiple of 8 for the 64-bit aligned
 * storage in fcs_p0_t. Valid range 8 .. 65535 bytes. Source: design. Status: imported.
 */
#define FCS_CLAW_STATE_BYTES 256u

/* ---- Tables of the partitions ---------------------------------------------------------------- */

/**
 * Largest number of crew-alerting messages shown at once, count.
 *
 * At most 16: msg_tlm_health_t::cas_unack holds one bit per message shown. Valid range 1 .. 16
 * count. Source: design. Status: imported.
 */
#define FCS_CAS_MAX 16u

/**
 * Largest number of faults tracked at once by partition P2, count.
 *
 * At most 255: fcs_p2_t::n_faults and the pending log indices are 8 bits. Valid range 1 .. 255
 * count. Source: design. Status: imported.
 */
#define FCS_FAULTS_MAX 48u

/**
 * Telemetry: bit of msg_tlm_fcs_t backup that says the backup link is heard (bit 0: backup mode).
 *
 * bit 1. Valid range 2 .. 2. Source: design: docs/design/backup-fcs.md section 5.
 */
#define FCS_TLM_BACKUP_LINK 2u

/**
 * Persistence counters of the CBIT monitors of partition P2 (fcs_p2_t::persist), count.
 *
 * At least the monitors of fcs_health.c (PS_COUNT, 17), with room for more. Valid range 1 .. 255
 * count. Source: design. Status: imported.
 */
#define FCS_CBIT_PERSIST_MAX 20u

/**
 * Faults waiting to be written to the NVM fault log (fcs_p2_t::pending), count.
 *
 * One record is written per frame of the fault process, so a few entries cover a burst of new
 * faults; at most 255 (fcs_p2_t::n_pending is 8 bits). Valid range 1 .. 255 count. Source: design.
 * Status: imported.
 */
#define FCS_LOG_PENDING_MAX 8u

/**
 * 32-bit words of the P2 RAM test region (fcs_p2_t::scrub), words.
 *
 * March C- test region of the power-up, initiated and background RAM tests. Valid range 1 .. 65535
 * words. Source: design. Status: imported.
 */
#define FCS_SCRUB_WORDS 16u

/**
 * Slack processes a lane can configure (fcs_lane_t::slack), count.
 *
 * One is used (the P2 background checks); at most AZOS_MAX_SLACK. Valid range 1 .. AZOS_MAX_SLACK
 * count. Source: design. Status: imported.
 */
#define FCS_SLACK_MAX 2u

/* ---- NVM layout ------------------------------------------------------------------------------ */

/**
 * NVM address of the AZOS fault log window, bytes.
 *
 * After the FCS fault log (bytes 0 to 5663) and before the NVM BIT test word (HAL_NVM_SIZE - 8);
 * the processor port gives AZOS this window only. Valid range 0 .. 8191 bytes. Source: design: NVM
 * map in fcs_lane.h and fcs_maint_params.h. Status: imported.
 */
#define FCS_NVM_AZOS_LOG_ADDR 6400u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((FCS_RATE_HZ) >= 1u) && ((FCS_RATE_HZ) <= 1000000u), prm_FCS_RATE_HZ);
AZOS_STATIC_ASSERT(((FCS_ACT_REC_BYTES) >= 8u) && ((FCS_ACT_REC_BYTES) <= 8u), prm_FCS_ACT_REC_BYTES);
AZOS_STATIC_ASSERT(((FCS_ACT_UNIT_BYTES) >= 4u) && ((FCS_ACT_UNIT_BYTES) <= 4u), prm_FCS_ACT_UNIT_BYTES);
AZOS_STATIC_ASSERT(((FCS_BUS_PAD_BYTES) >= 3u) && ((FCS_BUS_PAD_BYTES) <= 3u), prm_FCS_BUS_PAD_BYTES);
AZOS_STATIC_ASSERT(((FCS_CLAW_STATE_BYTES) >= 8u) && ((FCS_CLAW_STATE_BYTES) <= 65535u), prm_FCS_CLAW_STATE_BYTES);
AZOS_STATIC_ASSERT(((FCS_CAS_MAX) >= 1u) && ((FCS_CAS_MAX) <= 16u), prm_FCS_CAS_MAX);
AZOS_STATIC_ASSERT(((FCS_FAULTS_MAX) >= 1u) && ((FCS_FAULTS_MAX) <= 255u), prm_FCS_FAULTS_MAX);
AZOS_STATIC_ASSERT(((FCS_TLM_BACKUP_LINK) >= 2u) && ((FCS_TLM_BACKUP_LINK) <= 2u), prm_FCS_TLM_BACKUP_LINK);
AZOS_STATIC_ASSERT(((FCS_CBIT_PERSIST_MAX) >= 1u) && ((FCS_CBIT_PERSIST_MAX) <= 255u), prm_FCS_CBIT_PERSIST_MAX);
AZOS_STATIC_ASSERT(((FCS_LOG_PENDING_MAX) >= 1u) && ((FCS_LOG_PENDING_MAX) <= 255u), prm_FCS_LOG_PENDING_MAX);
AZOS_STATIC_ASSERT(((FCS_SCRUB_WORDS) >= 1u) && ((FCS_SCRUB_WORDS) <= 65535u), prm_FCS_SCRUB_WORDS);
AZOS_STATIC_ASSERT(((FCS_SLACK_MAX) >= 1u) && ((FCS_SLACK_MAX) <= (AZOS_MAX_SLACK)), prm_FCS_SLACK_MAX);
AZOS_STATIC_ASSERT((FCS_NVM_AZOS_LOG_ADDR) <= 8191u, prm_FCS_NVM_AZOS_LOG_ADDR);

#endif /* FCS_CORE_PARAMS_H */
