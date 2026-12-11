/* GENERATED from params/fcs_health.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_health_params.h
 * @brief Parameters of partition P2: the FCS fault record (fcs_fault_log.h) and the continuous BIT
 *        monitors (fcs_health.c).
 *
 * Units are those of the signals the monitors read: bar, V, % of nominal rotor speed, ms.
 *
 * Domain: airborne, DAL B. Every value, its unit, range and source is defined in params/fcs_health.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-HLT-001 fcs_health_params.h shall define each parameter of params/fcs_health.ini
 *      with the value and type written there, and the compilation shall stop when an integer
 *      parameter is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_HEALTH_PARAMS_H
#define FCS_HEALTH_PARAMS_H

#include "fcs_types.h"
#include "azos/azos_types.h"

/* ---- FCS fault record (fcs_fault_log.h) ------------------------------------------------------ */

/**
 * Weight of the fault code in the detail of an FLT_FAULT_CLEARED record.
 *
 * The fault's own detail takes the byte below it: fcs_fault_entry_t.detail is 8 bits (AZOS_U8_MAX +
 * 1). Valid range 256 .. 256. Source: definition: faults/fcs.ini FLT_FAULT_CLEARED.
 */
#define FLR_DETAIL_SCALE 256u

/**
 * Weight of the occurrence count in the detail of an FLT_FAULT_CLEARED record.
 *
 * The code takes the 15 bits above the detail byte: FCS codes are 1 .. 24575 (faults/fcs.ini
 * code_max), below 32768. Valid range 8388608 .. 8388608. Source: definition: faults/fcs.ini
 * FLT_FAULT_CLEARED.
 */
#define FLR_OCC_SCALE (FLR_DETAIL_SCALE * 32768u)

/**
 * Largest occurrence count written in an FLT_FAULT_CLEARED record (the count saturates there),
 * count.
 *
 * 255 * FLR_OCC_SCALE + FLR_OCC_SCALE - 1 = 2^31 - 1: the detail stays a positive azos_s32. Valid
 * range 255 .. 255 count. Source: definition: faults/fcs.ini FLT_FAULT_CLEARED.
 */
#define FLR_OCC_MAX 255u

/* ---- Continuous BIT monitors (fcs_proc_cbit) ------------------------------------------------- */

/**
 * Hydraulic pressure below which a driven system is low, and above which servo tracking is
 * monitored, bar.
 *
 * Valid range 0 .. inf bar. Source: design: control-law-design.md 7.2.
 */
#define HLT_HYD_LOW_BAR 100.0f

/**
 * Rotor speed above which the gearbox-driven pumps must give pressure (hydraulic-low monitor
 * armed), %.
 *
 * Below it the pumps turn too slowly for full pressure: a low pressure on the ground at low rotor
 * speed is no fault. Valid range 0 .. 120 %. Source: design: control-law-design.md 7.2.
 */
#define HLT_HYD_DRIVEN_NR 60.0f

/**
 * Lane supply voltage below which the FCC power is low, V.
 *
 * the lower limit of the normal steady-state voltage of a 28 V DC system; a healthy battery alone
 * holds the buses above it until it is nearly empty. Valid range 0 .. inf V. Source: standard:
 * MIL-STD-704F 28 V DC normal steady state 22 to 29 V.
 */
#define HLT_BUS_LOW_V 22.0f

/**
 * Rotor speed below which, airborne with an engine delivering power, the rotor-low fault is set, %.
 *
 * The power-on minimum. Valid range 0 .. HLT_NR_HIGH %. Source: datasheet: UK CAA TCDS
 * UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009), section 15 EC135 T2+, page
 * 119, III.9.
 */
#define HLT_NR_LOW 97.0f

/**
 * Rotor speed below which, airborne with no engine delivering power, the rotor-low fault is set, %.
 *
 * The power-off minimum above 1 900 kg (80 % up to 1 900 kg); the simulated aircraft weighs 2 700
 * kg with full tanks and 2 140 kg with empty ones, so the higher value applies. Valid range 0 ..
 * HLT_NR_LOW %. Source: datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation
 * of EASA.R.009), section 15 EC135 T2+, page 119, III.9.
 */
#define HLT_NR_LOW_OFF 85.0f

/**
 * Rotor speed above which the rotor-high fault is set, %.
 *
 * The power-off maximum, the highest rotor speed allowed at all. With power on the governor holds
 * 100 % and the 104 % power-on maximum is passed only in transients (flight manual, not public),
 * for example when the air drives the rotor in a flare. Valid range 100 .. 120 %. Source:
 * datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009),
 * section 15 EC135 T2+, page 119, III.9.
 */
#define HLT_NR_HIGH 106.0f

/**
 * Servo tracking error (position against the voted command, fraction of the -1 .. 1 travel) that
 * counts as a fault.
 *
 * Valid range 0 .. 2. Source: design: control-law-design.md 7.2.
 */
#define HLT_ACT_TRACK_ERR 0.15f

/**
 * Persistence of a hydraulic-low condition, 0.2 s in 80 Hz runs of the CBIT process, frames.
 *
 * Valid range 1 .. 65535 frames. Source: design: control-law-design.md 7.2.
 */
#define HLT_PERSIST_HYD FCS_HALF_FRAMES(200u)

/**
 * Persistence of a bus-low condition, 0.2 s in 80 Hz runs, frames.
 *
 * Valid range 1 .. 65535 frames. Source: design: control-law-design.md 7.2.
 */
#define HLT_PERSIST_POWER FCS_HALF_FRAMES(200u)

/**
 * Persistence of "a lane monitor is not able to check", 1 s in 80 Hz runs, frames.
 *
 * longer than the monitor's power-up test (200 ms) and the start of its link, and than a single
 * lost status frame; short enough that the crew knows within a second. Valid range 1 .. 65535
 * frames. Source: design: docs/design/lane-monitor.md section 10.
 */
#define HLT_PERSIST_MON FCS_HALF_FRAMES(1000u)

/**
 * Persistence of "the backup control unit is not heard", 1 s in 80 Hz runs, frames.
 *
 * longer than a power interrupt the unit rides through and than its start after power-up. Valid
 * range 1 .. 65535 frames. Source: design: docs/design/backup-fcs.md section 5.
 */
#define HLT_PERSIST_BACKUP FCS_HALF_FRAMES(1000u)

/**
 * Persistence of a rotor-low condition, 0.5 s in 80 Hz runs, frames.
 *
 * Longer than rotor-high: a short droop in a manoeuvre recovers through the governor. Valid range 1
 * .. 65535 frames. Source: design: control-law-design.md 7.2.
 */
#define HLT_PERSIST_NR_LOW FCS_HALF_FRAMES(500u)

/**
 * Persistence of a rotor-high condition, 0.2 s in 80 Hz runs, frames.
 *
 * Valid range 1 .. 65535 frames. Source: design: control-law-design.md 7.2.
 */
#define HLT_PERSIST_NR_HIGH FCS_HALF_FRAMES(200u)

/**
 * Persistence of a servo tracking error, 0.5 s in 80 Hz runs, frames.
 *
 * Valid range 1 .. 65535 frames. Source: design: control-law-design.md 7.2.
 */
#define HLT_PERSIST_ACT FCS_HALF_FRAMES(500u)

/**
 * Persistence of a disagreement between this lane's engaged state and the engage discrete its MCE
 * channels see, 0.1 s in 80 Hz runs, frames.
 *
 * longer than the time the relay takes to move and the channels' next status frames to report it (a
 * few frames), short enough to find a failed relay in the flight it fails. Valid range 1 .. 65535
 * frames. Source: design: docs/design/robustness.md section 6.
 */
#define HLT_PERSIST_RELAY FCS_HALF_FRAMES(100u)

/**
 * Persistence of the rotor brake applied with an engine running or the rotor above HLT_RBRK_NR_MAX,
 * 0.5 s in 80 Hz runs, frames.
 *
 * longer than the voted rotor speed and engine state take to settle after a lever movement. Valid
 * range 1 .. 65535 frames. Source: assumed. Status: assumed.
 */
#define HLT_PERSIST_RBRK FCS_HALF_FRAMES(500u)

/**
 * Highest rotor speed at which the rotor brake may be applied (above it: FLT_RBRK_NR_HIGH), %.
 *
 * Airbus rotor brake: apply only with the engines shut down and below 50 % NR; above it, an
 * emergency use, the brake needs a maintenance assessment (AAIB bulletin AAIB-28975, EC175 B
 * G-MCSH, 2025). EC135/H135: apply only with both engines shut down (Airbus Helicopters SIN
 * 2868-S-00); the 50 % for the EC135 is from secondary sources only. Valid range 0 .. 100 %.
 * Source: datasheet: AAIB-28975 (EC175 flight manual); Airbus Helicopters SIN 2868-S-00 (EC135).
 * Status: imported.
 */
#define HLT_RBRK_NR_MAX 50.0f

/**
 * Runs a crew alert stays listed after its condition has cleared, 1 s in 80 Hz runs, frames.
 *
 * a condition at the edge of its threshold must not make its message, the master caution or warning
 * and the voice come and go faster than the crew can read them; 1 s is about the time to read a
 * message, and a message is never late on: it still lights in the run its condition becomes true
 * (robustness.md section 6). Valid range 1 .. 255 frames. Source: design: docs/design/robustness.md
 * section 6.
 */
#define CAS_OFF_DELAY FCS_HALF_FRAMES(1000u)

/**
 * Weight of the group in the detail of a sensor or input fault: group * HLT_GROUP_DETAIL + lane.
 *
 * The lane (0 .. HAL_LANES - 1) takes the low nibble, readable in hexadecimal; every group index
 * stays below 16, so the detail fits its byte. Valid range 4 .. 64. Source: definition:
 * faults/fcs.ini FLT_SENSOR, FLT_SENSOR_INVALID, FLT_INPUT.
 */
#define HLT_GROUP_DETAIL 16u

/* ---- Background memory test (fcs_slack_health) ----------------------------------------------- */

/**
 * Words of the background RAM test region (March C- in slack time), words.
 *
 * Small enough for one slack run to test the whole region. Valid range 1 .. 4294967295 words.
 * Source: design: control-law-design.md 2.2.
 */
#define HLT_SCRUB_WORDS 16u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((FLR_DETAIL_SCALE) >= 256u) && ((FLR_DETAIL_SCALE) <= 256u), prm_FLR_DETAIL_SCALE);
AZOS_STATIC_ASSERT(((FLR_OCC_SCALE) >= 8388608u) && ((FLR_OCC_SCALE) <= 8388608u), prm_FLR_OCC_SCALE);
AZOS_STATIC_ASSERT(((FLR_OCC_MAX) >= 255u) && ((FLR_OCC_MAX) <= 255u), prm_FLR_OCC_MAX);
AZOS_STATIC_ASSERT(((HLT_PERSIST_HYD) >= 1u) && ((HLT_PERSIST_HYD) <= 65535u), prm_HLT_PERSIST_HYD);
AZOS_STATIC_ASSERT(((HLT_PERSIST_POWER) >= 1u) && ((HLT_PERSIST_POWER) <= 65535u), prm_HLT_PERSIST_POWER);
AZOS_STATIC_ASSERT(((HLT_PERSIST_MON) >= 1u) && ((HLT_PERSIST_MON) <= 65535u), prm_HLT_PERSIST_MON);
AZOS_STATIC_ASSERT(((HLT_PERSIST_BACKUP) >= 1u) && ((HLT_PERSIST_BACKUP) <= 65535u), prm_HLT_PERSIST_BACKUP);
AZOS_STATIC_ASSERT(((HLT_PERSIST_NR_LOW) >= 1u) && ((HLT_PERSIST_NR_LOW) <= 65535u), prm_HLT_PERSIST_NR_LOW);
AZOS_STATIC_ASSERT(((HLT_PERSIST_NR_HIGH) >= 1u) && ((HLT_PERSIST_NR_HIGH) <= 65535u), prm_HLT_PERSIST_NR_HIGH);
AZOS_STATIC_ASSERT(((HLT_PERSIST_ACT) >= 1u) && ((HLT_PERSIST_ACT) <= 65535u), prm_HLT_PERSIST_ACT);
AZOS_STATIC_ASSERT(((HLT_PERSIST_RELAY) >= 1u) && ((HLT_PERSIST_RELAY) <= 65535u), prm_HLT_PERSIST_RELAY);
AZOS_STATIC_ASSERT(((HLT_PERSIST_RBRK) >= 1u) && ((HLT_PERSIST_RBRK) <= 65535u), prm_HLT_PERSIST_RBRK);
AZOS_STATIC_ASSERT(((CAS_OFF_DELAY) >= 1u) && ((CAS_OFF_DELAY) <= 255u), prm_CAS_OFF_DELAY);
AZOS_STATIC_ASSERT(((HLT_GROUP_DETAIL) >= 4u) && ((HLT_GROUP_DETAIL) <= 64u), prm_HLT_GROUP_DETAIL);
AZOS_STATIC_ASSERT((HLT_SCRUB_WORDS) >= 1u, prm_HLT_SCRUB_WORDS);

#endif /* FCS_HEALTH_PARAMS_H */
