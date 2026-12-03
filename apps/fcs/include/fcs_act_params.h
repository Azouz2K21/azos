/* GENERATED from params/fcs_act.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_act_params.h
 * @brief Parameters of actuator management (fcs_act.c, fcs_act_health.c and the actuator steps of
 *        fcs_bit.c), each with its unit and source.
 *
 * Source "MCE" means the value follows from the Motor Control Electronics interface or loop gains
 * (hal.h, docs/design/actuators-mce.md); "sized" means chosen here for the stated purpose.
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/fcs_act.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-ACT-001 fcs_act_params.h shall define each parameter of params/fcs_act.ini with
 *      the value and type written there, and the compilation shall stop when an integer parameter
 *      is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_ACT_PARAMS_H
#define FCS_ACT_PARAMS_H

#include "fcs_types.h"
#include "azos/azos_types.h"

/* ---- Status acceptance ----------------------------------------------------------------------- */

/**
 * Frames without a fresh, intact MCE status before the channel counts as lost.
 *
 * 18.75 ms; the MCE sends its status frames once per FCC frame, docs/icd/avionics-buses.md. Sized.
 * Source: icd: the MCE sends its status frames once per FCC frame,. Status: imported.
 */
#define FCS_ACT_STALE_FRAMES 3u

/**
 * Consecutive status frames rejected by their end-to-end check before the status counts as invalid.
 *
 * Sized. Source: analysis. Status: imported.
 */
#define FCS_ACT_BAD_FRAMES 3u

/**
 * Fault detail of a channel: actuator * FCS_ACT_DETAIL_STRIDE + lane.
 *
 * Larger than the lanes, so actuator and lane read back from one detail byte. Source: design:
 * docs/design/actuators-mce.md section 5 (faults). Status: imported.
 */
#define FCS_ACT_DETAIL_STRIDE 16u

/**
 * Largest value of the saturating frame counters, frames.
 *
 * The frame counters of fcs_act_p0_t are 8 bits (AZOS_U8_MAX). Valid range 0 .. 255 frames. Source:
 * definition. Status: imported.
 */
#define FCS_ACT_COUNT_MAX 255u

/* ---- Commands -------------------------------------------------------------------------------- */

/**
 * Frames the reset request is held after an FCC reset, frames.
 *
 * Gives the MCE one clean rising edge of the reset request. Valid range 1 .. 255 frames. Source:
 * design: docs/design/actuators-mce.md section 5. Status: imported.
 */
#define FCS_ACT_RESET_FRAMES 4u

/**
 * Value of msg_health_to_fcs_t::act_solo when no channel test runs.
 *
 * Not a lane number (lanes 0 to 2) and fits the 8-bit field. Valid range 0 .. 255. Source:
 * definition. Status: imported.
 */
#define FCS_ACT_SOLO_NONE 0xFFu

/* ---- Force-fight equalisation and monitor ---------------------------------------------------- */

/**
 * Rated current of a DDV coil channel, A.
 *
 * Current limit of the MCE DDV power stage (DDV_IMAX of the simulated MCE). Valid range 0 .. inf A.
 * Source: design: docs/design/actuators-mce.md section 3, params/sim_actuator.ini DDV_IMAX. Status:
 * imported.
 */
#define FCS_ACT_RATED_DDV_A 2.0f

/**
 * Rated current of an EMA winding-set channel, A.
 *
 * Current limit of the MCE EMA power stage (EMA_IMAX of the simulated MCE). Valid range 0 .. inf A.
 * Source: design: docs/design/actuators-mce.md section 3, params/sim_actuator.ini EMA_IMAX. Status:
 * imported.
 */
#define FCS_ACT_RATED_EMA_A 12.0f

/**
 * Equalisation gain, normalised command per A of current above the median per s, 1/(A s).
 *
 * DDV. Sized: the channel current changes by 33 A per unit of command (MCE loop gains), so the
 * equalisation time constant is 1 s. Valid range 0 .. inf 1/(A s). Source: analysis:
 * docs/design/actuators-mce.md section 5 (equalisation). Status: imported.
 */
#define FCS_ACT_EQ_GAIN_DDV 0.03f

/**
 * Equalisation gain (EMA): 362 A per unit of command, 1 s time constant, 1/(A s).
 *
 * Sized like the DDV gain for the EMA loop gain. Valid range 0 .. inf 1/(A s). Source: analysis:
 * docs/design/actuators-mce.md section 5 (equalisation). Status: imported.
 */
#define FCS_ACT_EQ_GAIN_EMA 0.0028f

/**
 * Largest equalisation offset, normalised.
 *
 * 0.45 mm on a main servo: ten times the LVDT calibration spread. Sized. Valid range 0 .. inf.
 * Source: analysis: docs/design/actuators-mce.md section 5 (equalisation). Status: imported.
 */
#define FCS_ACT_EQ_LIMIT 0.01f

/**
 * Force-fight limit: own channel current minus the median, fraction of the rated current.
 *
 * Sized (a healthy channel stays below 0.1; a channel overpowered by the others reaches 1). Valid
 * range 0 .. 1. Source: design: docs/design/actuators-mce.md section 5 (force-fight monitor).
 * Status: imported.
 */
#define FCS_ACT_FF_LIMIT 0.5f

/**
 * Engaged channels needed to compare currents (force-fight level and equalisation), count.
 *
 * A current is compared with the others only when there is another; with three the median, with two
 * the mean is the reference (LLR-FCS-ACT-016, LLR-FCS-ACT-017). Valid range 2 .. 3 count. Source:
 * definition. Status: imported.
 */
#define FCS_ACT_FF_MIN_CH 2u

/**
 * Force-fight level of an actuator as a fraction of the spread of its engaged channels' currents.
 *
 * Half the spread: how far the extreme channels are from their mid-value (LLR-FCS-ACT-016). Valid
 * range 0 .. 1. Source: definition. Status: imported.
 */
#define FCS_ACT_FF_SPREAD 0.5f

/**
 * Force-fight persistence before the own channel is disengaged (500 ms), frames.
 *
 * Sized. Source: analysis. Status: imported.
 */
#define FCS_ACT_FF_FRAMES FCS_FRAMES(500u)

/**
 * Percent per unit, %.
 *
 * Source: definition. Status: imported.
 */
#define FCS_ACT_PCT 100.0f

/**
 * Largest force-fight level reported, percent, %.
 *
 * The force-fight level is one byte of the actuator record. Valid range 0 .. 255 %. Source:
 * definition. Status: imported.
 */
#define FCS_ACT_PCT_MAX 255.0f

/* ---- Actuator-level monitors ----------------------------------------------------------------- */

/**
 * System pressure above which an open bypass valve is uncommanded, bar.
 *
 * the valve closes above 60 bar. Sized. Source: analysis. Status: imported.
 */
#define FCS_ACT_BYPASS_BAR 100.0f

/**
 * Persistence of the bypass and no-channel monitors (200 ms), frames.
 *
 * Sized. Source: analysis. Status: imported.
 */
#define FCS_ACT_UNIT_FRAMES FCS_FRAMES(200u)

/* ---- Serialisation --------------------------------------------------------------------------- */

/**
 * Current scale of the records, mA per A.
 *
 * Source: definition. Status: imported.
 */
#define FCS_ACT_MA_PER_A 1000.0f

/**
 * Byte of the channel state (FCS_CH_*) in a channel record, bytes.
 *
 * Valid range 0 .. 7 bytes. Source: design: docs/design/actuators-mce.md section 2 (channel
 * record). Status: imported.
 */
#define FCS_ACT_REC_STATE 0u

/**
 * Byte of the lane flags (FCS_ACTF_*) in a channel record, bytes.
 *
 * Valid range 0 .. 7 bytes. Source: design: docs/design/actuators-mce.md section 2 (channel
 * record). Status: imported.
 */
#define FCS_ACT_REC_FLAGS 1u

/**
 * Byte of the cross-channel link bits in a channel record, bytes.
 *
 * Valid range 0 .. 7 bytes. Source: design: docs/design/actuators-mce.md section 2 (channel
 * record). Status: imported.
 */
#define FCS_ACT_REC_XALIVE 2u

/**
 * Byte of the discretes (HAL_MCE_DISC_*) in a channel record, bytes.
 *
 * Valid range 0 .. 7 bytes. Source: design: docs/design/actuators-mce.md section 2 (channel
 * record). Status: imported.
 */
#define FCS_ACT_REC_DISC 3u

/**
 * First byte of the BIT word (16 bits, little-endian) in a channel record, bytes.
 *
 * Valid range 0 .. 6 bytes. Source: design: docs/design/actuators-mce.md section 2 (channel
 * record). Status: imported.
 */
#define FCS_ACT_REC_BIT 4u

/**
 * First byte of the current (signed 16 bits in mA, little-endian) in a channel record, bytes.
 *
 * Valid range 0 .. 6 bytes. Source: design: docs/design/actuators-mce.md section 2 (channel
 * record). Status: imported.
 */
#define FCS_ACT_REC_CURRENT 6u

/**
 * First byte of the equalisation offset (signed 16 bits, FCS_ACT_EQ_SCALE) in an actuator record,
 * bytes.
 *
 * Valid range 0 .. 2 bytes. Source: design: docs/design/actuators-mce.md section 2 (actuator
 * record). Status: imported.
 */
#define FCS_ACT_UNIT_EQ 0u

/**
 * Byte of the force-fight level (percent) in an actuator record, bytes.
 *
 * Valid range 0 .. 3 bytes. Source: design: docs/design/actuators-mce.md section 2 (actuator
 * record). Status: imported.
 */
#define FCS_ACT_UNIT_FF 2u

/**
 * Byte of the actuator flags (FCS_ACTU_*) in an actuator record, bytes.
 *
 * Valid range 0 .. 3 bytes. Source: design: docs/design/actuators-mce.md section 2 (actuator
 * record). Status: imported.
 */
#define FCS_ACT_UNIT_FLAGS 3u

/**
 * Equalisation scale of the records, 1e-4 per unit, 1/unit.
 *
 * Resolution 1e-4 of the normalised command in a signed 16-bit field. Valid range 0 .. inf 1/unit.
 * Source: design: docs/design/actuators-mce.md section 2 (records). Status: imported.
 */
#define FCS_ACT_EQ_SCALE 10000.0f

/**
 * Limits of a signed 16-bit record field, counts.
 *
 * Largest signed 16-bit value. Source: definition. Status: imported.
 */
#define FCS_ACT_I16_MAX 32767.0f

/**
 * Limits of a signed 16-bit record field, counts.
 *
 * Symmetric to FCS_ACT_I16_MAX, so every field value has its opposite. Source: definition. Status:
 * imported.
 */
#define FCS_ACT_I16_MIN (-32767.0f)

/* ---- Built-in test --------------------------------------------------------------------------- */

/**
 * IBIT channel test: time each lane's channels drive alone (1.5 s), frames.
 *
 * Sized: the 0.3 stroke takes 0.3 s with one coil, the rest is settling. Source: analysis: Sized:
 * the 0.3 stroke takes 0.3 s with one coil, the rest is settling. Status: imported.
 */
#define FCS_ACT_IBIT_SLOT_FRAMES FCS_FRAMES(1500u)

/**
 * IBIT channel test: frames at the start of a slot before the position is checked (1.2 s), frames.
 *
 * The 0.3 stroke takes 0.3 s on one lane's channels; checked after 1.2 s of settling. Source:
 * design: docs/design/actuators-mce.md section 5 (BIT). Status: imported.
 */
#define FCS_ACT_IBIT_CHECK_FRAMES FCS_FRAMES(1200u)

/**
 * IBIT channel test: stroke commanded with one lane's channels alone, normalised.
 *
 * Sized. Valid range -1 .. 1. Source: design: docs/design/actuators-mce.md section 5 (BIT). Status:
 * imported.
 */
#define FCS_ACT_IBIT_STROKE 0.3f

/**
 * IBIT channel test: position tolerance, normalised.
 *
 * Same as the IBIT stroke test. Valid range 0 .. 1. Source: design: docs/design/actuators-mce.md
 * section 5 (BIT). Status: imported.
 */
#define FCS_ACT_IBIT_TOL 0.1f

/**
 * IBIT progress shown during the channel test, percent, plus the lane in test, %.
 *
 * Display only: between the stroke step (up to 80 %) and the engage step (85 %). Valid range 0 ..
 * 100 %. Source: design: display of the IBIT progress (fcs_bit.c). Status: imported.
 */
#define FCS_ACT_IBIT_PROGRESS 80u

/* ---- Backup link as the lanes see it --------------------------------------------------------- */

/**
 * A channel in the record of channels that do not hear the backup control unit, and in the detail
 * of FLT_BACKUP_DEGRADED: actuator x this + lane.
 *
 * the identity of the status frames of the backup link (BCU_STS_ID_ACT, written again here: the
 * lanes include nothing of the backup control unit), so that the lanes and the unit name a channel
 * alike; four actuators give 16 bits. Valid range 3 .. 4. Source: icd: docs/icd/avionics-buses.md
 * section 11 (backup link).
 */
#define FCS_ACT_BK_ID 4u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT((FCS_ACT_COUNT_MAX) <= 255u, prm_FCS_ACT_COUNT_MAX);
AZOS_STATIC_ASSERT(((FCS_ACT_RESET_FRAMES) >= 1u) && ((FCS_ACT_RESET_FRAMES) <= 255u), prm_FCS_ACT_RESET_FRAMES);
AZOS_STATIC_ASSERT((FCS_ACT_SOLO_NONE) <= 255u, prm_FCS_ACT_SOLO_NONE);
AZOS_STATIC_ASSERT(((FCS_ACT_FF_MIN_CH) >= 2u) && ((FCS_ACT_FF_MIN_CH) <= 3u), prm_FCS_ACT_FF_MIN_CH);
AZOS_STATIC_ASSERT((FCS_ACT_REC_STATE) <= 7u, prm_FCS_ACT_REC_STATE);
AZOS_STATIC_ASSERT((FCS_ACT_REC_FLAGS) <= 7u, prm_FCS_ACT_REC_FLAGS);
AZOS_STATIC_ASSERT((FCS_ACT_REC_XALIVE) <= 7u, prm_FCS_ACT_REC_XALIVE);
AZOS_STATIC_ASSERT((FCS_ACT_REC_DISC) <= 7u, prm_FCS_ACT_REC_DISC);
AZOS_STATIC_ASSERT((FCS_ACT_REC_BIT) <= 6u, prm_FCS_ACT_REC_BIT);
AZOS_STATIC_ASSERT((FCS_ACT_REC_CURRENT) <= 6u, prm_FCS_ACT_REC_CURRENT);
AZOS_STATIC_ASSERT((FCS_ACT_UNIT_EQ) <= 2u, prm_FCS_ACT_UNIT_EQ);
AZOS_STATIC_ASSERT((FCS_ACT_UNIT_FF) <= 3u, prm_FCS_ACT_UNIT_FF);
AZOS_STATIC_ASSERT((FCS_ACT_UNIT_FLAGS) <= 3u, prm_FCS_ACT_UNIT_FLAGS);
AZOS_STATIC_ASSERT((FCS_ACT_IBIT_PROGRESS) <= 100u, prm_FCS_ACT_IBIT_PROGRESS);
AZOS_STATIC_ASSERT(((FCS_ACT_BK_ID) >= 3u) && ((FCS_ACT_BK_ID) <= 4u), prm_FCS_ACT_BK_ID);

#endif /* FCS_ACT_PARAMS_H */
