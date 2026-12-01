/**
 * @file fcs_act_params.h
 * @brief Parameters of actuator management (fcs_act.c, fcs_act_health.c and the actuator steps
 *        of fcs_bit.c), each with its unit and source.
 *
 * Source "MCE" means the value follows from the Motor Control Electronics interface or loop gains
 * (hal.h, docs/design/actuators-mce.md); "sized" means chosen here for the stated purpose.
 */
#ifndef FCS_ACT_PARAMS_H
#define FCS_ACT_PARAMS_H

#include "fcs_types.h"

/* ---- Status acceptance ---------------------------------------------------------------------- */

/** Frames without a fresh, intact MCE status before the channel counts as lost (18.75 ms; the MCE
    refreshes its status every 625 us). Sized. */
#define FCS_ACT_STALE_FRAMES 3u
/** Consecutive status words failing their check word before the status counts as invalid. Sized. */
#define FCS_ACT_BAD_FRAMES 3u
/** Fault detail of a channel: actuator * FCS_ACT_DETAIL_STRIDE + lane (as the other FCS faults). */
#define FCS_ACT_DETAIL_STRIDE 16u
/** Largest value of the saturating frame counters. */
#define FCS_ACT_COUNT_MAX 255u

/* ---- Commands -------------------------------------------------------------------------------- */

/** Command flag bits of the check-word serialisation (hal.h hal_mce_cmd_t). MCE interface. */
#define FCS_ACT_FLAG_ENGAGE 0x01u
#define FCS_ACT_FLAG_RESET 0x02u
/** Frames the reset request is held after an FCC reset (one rising edge at the MCE). Sized. */
#define FCS_ACT_RESET_FRAMES 4u
/** Value of msg_health_to_fcs_t::act_solo when no channel test runs. */
#define FCS_ACT_SOLO_NONE 0xFFu

/* ---- Force-fight equalisation and monitor ----------------------------------------------------- */

/** Rated current of a DDV coil channel, A. MCE (DDV_IMAX). */
#define FCS_ACT_RATED_DDV_A 2.0f
/** Rated current of an EMA winding-set channel, A. MCE (EMA_IMAX). */
#define FCS_ACT_RATED_EMA_A 12.0f
/** Equalisation gain, normalised command per A of current above the median per s (DDV). Sized:
    the channel current changes by 33 A per unit of command (MCE loop gains), so the equalisation
    time constant is 1 s. */
#define FCS_ACT_EQ_GAIN_DDV 0.03f
/** Equalisation gain (EMA): 362 A per unit of command, 1 s time constant. Sized. */
#define FCS_ACT_EQ_GAIN_EMA 0.0028f
/** Largest equalisation offset, normalised (0.45 mm on a main servo: ten times the LVDT
    calibration spread). Sized. */
#define FCS_ACT_EQ_LIMIT 0.01f
/** Force-fight limit: own channel current minus the median, fraction of the rated current. Sized
    (a healthy channel stays below 0.1; a channel overpowered by the others reaches 1). */
#define FCS_ACT_FF_LIMIT 0.5f
/** Force-fight persistence before the own channel is disengaged (500 ms). Sized. */
#define FCS_ACT_FF_FRAMES FCS_FRAMES(500u)
/** Percent per unit. */
#define FCS_ACT_PCT 100.0f
/** Largest force-fight level reported, percent. */
#define FCS_ACT_PCT_MAX 255.0f

/* ---- Actuator-level monitors ------------------------------------------------------------------ */

/** System pressure above which an open bypass valve is uncommanded, bar (the valve closes above
    60 bar). Sized. */
#define FCS_ACT_BYPASS_BAR 100.0f
/** Persistence of the bypass and no-channel monitors (200 ms). Sized. */
#define FCS_ACT_UNIT_FRAMES FCS_FRAMES(200u)

/* ---- Serialisation ------------------------------------------------------------------------------ */

/** Current scale of the records, mA per A. */
#define FCS_ACT_MA_PER_A 1000.0f
/** Equalisation scale of the records, 1e-4 per unit. */
#define FCS_ACT_EQ_SCALE 10000.0f
/** Limits of a signed 16-bit record field. */
#define FCS_ACT_I16_MAX 32767.0f
#define FCS_ACT_I16_MIN (-32767.0f)

/* ---- Built-in test ------------------------------------------------------------------------------ */

/** IBIT channel test: time each lane's channels drive alone (1.5 s). Sized: the 0.3 stroke
    takes 0.3 s with one coil, the rest is settling. */
#define FCS_ACT_IBIT_SLOT_FRAMES FCS_FRAMES(1500u)
/** IBIT channel test: frames at the start of a slot before the position is checked (1.2 s). */
#define FCS_ACT_IBIT_CHECK_FRAMES FCS_FRAMES(1200u)
/** IBIT channel test: stroke commanded with one lane's channels alone, normalised. Sized. */
#define FCS_ACT_IBIT_STROKE 0.3f
/** IBIT channel test: position tolerance, normalised. Same as the IBIT stroke test. */
#define FCS_ACT_IBIT_TOL 0.1f
/** IBIT progress shown during the channel test, percent, plus the lane in test. Display only:
    between the stroke step (up to 80 %) and the engage step (85 %). */
#define FCS_ACT_IBIT_PROGRESS 80u

#endif /* FCS_ACT_PARAMS_H */
