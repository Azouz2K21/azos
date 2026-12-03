/* GENERATED from params/fcs_vote.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_vote_params.h
 * @brief Cross-lane voting and monitoring: sensor and input voting (fcs_vote.c), output voting,
 *        lane monitoring, engagement and equalisation (fcs_p0_io.c).
 *
 * docs/design/control-law-design.md sections 2.6 to 2.8 describe the voting, the monitors
 * and the equalisation that use these values. Persistence times are in minor frames (FCS_FRAMES
 * of a time in ms); thresholds are in the unit of the value compared.
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/fcs_vote.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-VOT-001 fcs_vote_params.h shall define each parameter of params/fcs_vote.ini
 *      with the value and type written there, and the compilation shall stop when an integer
 *      parameter is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_VOTE_PARAMS_H
#define FCS_VOTE_PARAMS_H

#include "fcs_types.h"
#include "azos/azos_types.h"

/* ---- Voting (control-law-design.md 2.6) ------------------------------------------------------ */

/**
 * Used values voted by their median (mid-value select), count.
 *
 * One value of a triplex, however wrong, cannot get through the median. Valid range 3 .. 3 count.
 * Source: design: control-law-design.md 2.6.
 */
#define VOT_MEDIAN_VALUES 3u

/**
 * Used values voted by their mean (one lane of the triplex excluded), count.
 *
 * Valid range 2 .. 2 count. Source: design: control-law-design.md 2.6.
 */
#define VOT_MEAN_VALUES (VOT_MEDIAN_VALUES - 1u)

/**
 * Used values needed to monitor a sensor group or input, that is to count a lane's miscompares with
 * the vote, count.
 *
 * With three values the median shows which lane is wrong; with two, a miscompare cannot say which
 * of them it is. Valid range 3 .. 3 count. Source: design: control-law-design.md 2.6.
 */
#define VOT_MONITOR_VALUES VOT_MEDIAN_VALUES

/**
 * Largest number of values in a sensor group (GNSS: seven), count.
 *
 * Valid range 1 .. 255 count. Source: definition: fcs_vote.c k_groups.
 */
#define VOT_GROUP_MAX 7u

/**
 * Added to the voted engine-switch position before it is truncated to a position.
 *
 * Below 0.5: an exact position (HAL_ENG_SW_OFF, IDLE, FLY) stays itself, and the mean of two
 * adjacent positions (x.5) goes to the lower one, toward HAL_ENG_SW_OFF. Valid range 0 .. 0.5.
 * Source: design: control-law-design.md 2.6.
 */
#define VOT_ENG_SW_ROUND 0.25f

/**
 * Bits of the button word voted one by one (bit-wise majority), bits.
 *
 * Holds every HAL_BTN_* bit (bits 0 .. 12, hal.h) with room for three more; higher bits are not
 * used. Valid range 13 .. 32 bits. Source: icd: hal.h HAL_BTN_*.
 */
#define VOT_BUTTON_BITS 16u

/**
 * The voted bits of the button word.
 *
 * Source: icd: hal.h HAL_BTN_*.
 */
#define VOT_BUTTON_MASK ((1u << VOT_BUTTON_BITS) - 1u)

/* ---- Sensor monitoring (control-law-design.md 2.6) ------------------------------------------- */

/**
 * Consecutive miscompare frames before a sensor, or a monitored input value, is latched failed (100
 * ms, 16 frames), frames.
 *
 * Below AZOS_U8_MAX, where the miscompare counters saturate. Valid range 1 .. 255 frames. Source:
 * design: control-law-design.md 2.6.
 */
#define VOT_SENSOR_PERSIST FCS_FRAMES(100u)

/**
 * Consecutive miscompare frames before a lane's discrete, engine switch or button word is latched
 * failed (1 s, 160 frames), frames.
 *
 * Below AZOS_U8_MAX, where the miscompare counters saturate. Valid range 1 .. 255 frames. Source:
 * design: control-law-design.md 2.6.
 */
#define VOT_DISCRETE_PERSIST FCS_FRAMES(1000u)

/**
 * Miscompare threshold of the IMU body rates p, q, r, rad/s.
 *
 * Valid range 0 .. inf rad/s. Source: design: control-law-design.md 2.6.
 */
#define VOT_THR_RATE 0.06f

/**
 * Miscompare threshold of the IMU accelerations ax, ay, az, m/s^2.
 *
 * Valid range 0 .. inf m/s^2. Source: design: control-law-design.md 2.6.
 */
#define VOT_THR_ACCEL 2.0f

/**
 * Miscompare threshold of the AHRS bank and pitch angles, rad.
 *
 * Valid range 0 .. inf rad. Source: design: control-law-design.md 2.6.
 */
#define VOT_THR_ATT 0.06f

/**
 * Miscompare threshold of the AHRS heading (compared on the circle), rad.
 *
 * Valid range 0 .. inf rad. Source: design: control-law-design.md 2.6.
 */
#define VOT_THR_HDG 0.10f

/**
 * Miscompare threshold of the indicated airspeed, m/s.
 *
 * Valid range 0 .. inf m/s. Source: design: control-law-design.md 2.6.
 */
#define VOT_THR_IAS 4.0f

/**
 * Miscompare threshold of the barometric altitude, m.
 *
 * Valid range 0 .. inf m. Source: design: control-law-design.md 2.6.
 */
#define VOT_THR_BARO_ALT 20.0f

/**
 * Miscompare threshold of the barometric vertical speed, m/s.
 *
 * Valid range 0 .. inf m/s. Source: design: control-law-design.md 2.6.
 */
#define VOT_THR_BARO_RATE 2.5f

/**
 * Miscompare threshold of the radar-altimeter height near the ground (it grows with height by
 * FCP_RADALT_THR_K), m.
 *
 * Valid range 0 .. inf m. Source: design: control-law-design.md 2.6.
 */
#define VOT_THR_RADALT 4.0f

/**
 * Miscompare threshold of the GNSS position north, east and altitude, m.
 *
 * Valid range 0 .. inf m. Source: design: control-law-design.md 2.6.
 */
#define VOT_THR_GNSS_POS 20.0f

/**
 * Miscompare threshold of the GNSS magnetic variation, rad (1 deg).
 *
 * Every receiver computes the variation from the same world magnetic model at positions within
 * VOT_THR_GNSS_POS of each other, where it differs by far less than 0.01 deg; 1 deg is a receiver
 * fault, and a tenth of the heading monitor's FNP_HDG_DIFF. Valid range 0 .. inf rad (1 deg).
 * Source: design: control-law-design.md 2.6.
 */
#define VOT_THR_GNSS_MVAR 0.01745329f

/**
 * Miscompare threshold of the GNSS velocities north, east and down, m/s.
 *
 * Valid range 0 .. inf m/s. Source: design: control-law-design.md 2.6.
 */
#define VOT_THR_GNSS_VEL 1.5f

/**
 * Miscompare threshold of the inceptor positions (fraction of full travel).
 *
 * Valid range 0 .. 2. Source: design: control-law-design.md 2.6.
 */
#define VOT_THR_INCEPT 0.08f

/**
 * Miscompare threshold of the rotor speed, %.
 *
 * Valid range 0 .. inf %. Source: design: control-law-design.md 2.6.
 */
#define VOT_THR_NR 3.0f

/**
 * Miscompare threshold of an engine's gas-generator speed N1, %.
 *
 * Valid range 0 .. inf %. Source: design: control-law-design.md 2.6.
 */
#define VOT_THR_N1 4.0f

/**
 * Miscompare threshold of an engine's turbine outlet temperature, degC.
 *
 * Valid range 0 .. inf degC. Source: design: control-law-design.md 2.6.
 */
#define VOT_THR_TOT 40.0f

/**
 * Miscompare threshold of an engine's torque, %.
 *
 * Valid range 0 .. inf %. Source: design: control-law-design.md 2.6.
 */
#define VOT_THR_TORQUE 6.0f

/**
 * Miscompare threshold of an engine's oil pressure, bar.
 *
 * Valid range 0 .. inf bar. Source: design: control-law-design.md 2.6.
 */
#define VOT_THR_OIL 1.5f

/**
 * Miscompare threshold of the servo positions (LVDTs, fraction of the -1 .. 1 travel).
 *
 * Valid range 0 .. 2. Source: design: control-law-design.md 2.6.
 */
#define VOT_THR_LVDT 0.08f

/* ---- Monitored inputs voted one by one (control-law-design.md 2.6) --------------------------- */

/**
 * Miscompare threshold of the hydraulic pressures, bar.
 *
 * Valid range 0 .. inf bar. Source: design: control-law-design.md 2.6.
 */
#define VOT_THR_HYD 20.0f

/**
 * Miscompare threshold of the selected heading (2 deg), rad.
 *
 * Valid range 0 .. inf rad. Source: design: control-law-design.md 2.6.
 */
#define VOT_THR_SEL_HDG 0.035f

/**
 * Miscompare threshold of the selected altitude, m.
 *
 * Valid range 0 .. inf m. Source: design: control-law-design.md 2.6.
 */
#define VOT_THR_SEL_ALT 5.0f

/**
 * Miscompare threshold of the selected speed, m/s.
 *
 * Valid range 0 .. inf m/s. Source: design: control-law-design.md 2.6.
 */
#define VOT_THR_SEL_SPD 1.0f

/**
 * Miscompare threshold of the waypoint position north and east, m.
 *
 * Valid range 0 .. inf m. Source: design: control-law-design.md 2.6.
 */
#define VOT_THR_SEL_WP 5.0f

/* ---- Debounce of the voted switches (docs/design/robustness.md section 6) -------------------- */

/**
 * Frames a new voted weight-on-wheels state must be steady before it is taken, both ways (50 ms),
 * frames.
 *
 * the oleo switches bounce for some tens of ms at touchdown and in ground resonance, and the three
 * lanes' switches do not close together; 50 ms is longer than one bounce and short against every
 * use of the ground state (law, engines, FMS, auto take-off and landing, the autorotative
 * touchdown): none of them needs it faster than 0.1 s (robustness.md section 6). Valid range 1 ..
 * 255 frames. Source: design: docs/design/robustness.md section 6.
 */
#define VOT_WOW_DEBOUNCE FCS_FRAMES(50u)

/**
 * Frames a new voted DIRECT LAW or maintenance switch state must be steady before it is taken, both
 * ways (50 ms), frames.
 *
 * contact bounce of a toggle switch lasts a few ms to some tens of ms; 50 ms takes it out and is
 * not felt by the pilot selecting the direct law. Valid range 1 .. 255 frames. Source: design:
 * docs/design/robustness.md section 6.
 */
#define VOT_SWITCH_DEBOUNCE FCS_FRAMES(50u)

/**
 * Frames a new voted engine switch position must be steady before it is taken (100 ms), frames.
 *
 * a break-before-make switch moved between FLY and IDLE reads neither contact (OFF) for a few ms,
 * and its contacts bounce for some tens of ms; an OFF read in the transit must not shut the engine
 * down. 100 ms is longer than the transit and the bounce, and short against the seconds of a start
 * or a shutdown. Valid range 1 .. 255 frames. Source: design: docs/design/robustness.md section 6.
 */
#define VOT_ENG_SW_DEBOUNCE FCS_FRAMES(100u)

/* ---- Output voting, lane monitoring and engagement (control-law-design.md 2.7) --------------- */

/**
 * Consecutive stale frames before a CCDL link is declared down (30 ms, 5 frames), frames.
 *
 * Valid range 1 .. 65535 frames. Source: design: control-law-design.md 2.5.
 */
#define VOT_CCDL_STALE_LIMIT FCS_FRAMES(30u)

/**
 * Servo command difference from the vote that counts as a miscompare (fraction of the -1 .. 1
 * travel).
 *
 * The agreement HLR-FCS-047 asks of the three dissimilar control laws; the unit tests require 0.02.
 * Valid range 0 .. 2. Source: design: control-law-design.md 3.9.
 */
#define VOT_OUTPUT_THRESHOLD 0.06f

/**
 * Consecutive miscompare frames before a lane puts another lane in its ballot, or counts its own
 * fault (50 ms, 8 frames), frames.
 *
 * Below AZOS_U8_MAX, where the miscompare counters saturate. Valid range 1 .. 255 frames. Source:
 * design: control-law-design.md 2.7.
 */
#define VOT_OUTPUT_PERSIST FCS_FRAMES(50u)

/**
 * Used commands needed to count output miscompares, count.
 *
 * With one used command the vote is that command: there is nothing to compare it with. Valid range
 * 2 .. 3 count. Source: design: control-law-design.md 2.7.
 */
#define VOT_COMPARE_MIN 2u

/**
 * Ballots from fresh command messages that vote a lane out, count.
 *
 * Both other lanes of the triplex must agree: a single lane cannot vote another out. Valid range 2
 * .. 2 count. Source: design: control-law-design.md 2.7.
 */
#define VOT_BALLOTS_OUT (HAL_LANES - 1u)

/**
 * Difference between the servo drive read back and the command sent that counts as a wrap-around
 * fault (fraction of the -1 .. 1 travel).
 *
 * Valid range 0 .. 2. Source: design: control-law-design.md 2.7.
 */
#define VOT_WRAP_THRESHOLD 0.05f

/**
 * Consecutive wrap-around fault frames before the lane counts its own fault and disengages (30 ms,
 * 5 frames), frames.
 *
 * Below AZOS_U8_MAX, where the wrap-around counters saturate. Valid range 1 .. 255 frames. Source:
 * design: control-law-design.md 2.7.
 */
#define VOT_WRAP_PERSIST FCS_FRAMES(30u)

/**
 * Frames of agreement with the vote needed to engage after a reset or start, while another lane is
 * engaged (1 s, 160 frames), frames.
 *
 * Below AZOS_U16_MAX, where the agreement counter saturates. Valid range 1 .. 65535 frames. Source:
 * design: control-law-design.md 2.7.
 */
#define VOT_REENGAGE_FRAMES FCS_FRAMES(1000u)

/**
 * Consecutive frames a CCDL link must be healthy again before the ballot it caused is withdrawn (1
 * s, 160 frames), frames.
 *
 * Two link gaps that have nothing to do with each other must not add up to a vote-out (review
 * R1-010), while a link that flaps faster than this keeps its ballot. The same time a lane must
 * agree before it re-engages (VOT_REENGAGE_FRAMES). Below AZOS_U16_MAX, where the counter
 * saturates. Valid range 1 .. 65535 frames. Source: design: control-law-design.md 2.7.
 */
#define VOT_LINK_CONFIRM FCS_FRAMES(1000u)

/**
 * Difference from the vote recorded for a command that is not a finite number: the whole -1 .. 1
 * servo travel.
 *
 * Telemetry and the re-engagement agreement need a finite number above VOT_OUTPUT_THRESHOLD; no two
 * finite commands inside the travel differ by more. Valid range 0.1 .. 2. Source: design:
 * control-law-design.md 2.7.
 */
#define VOT_MISCOMPARE_NAN 2.0f

/* ---- Equalisation (control-law-design.md 2.8) ------------------------------------------------ */

/**
 * Used lanes needed to set the control-law integrators (and, while disengaged, the guidance states)
 * to their vote, count.
 *
 * A vote of one lane is that lane's own value: the lanes would copy it, and any fault in it,
 * instead of following a vote. Valid range 2 .. 3 count. Source: design: control-law-design.md 2.8.
 */
#define VOT_EQUALIZE_MIN 2u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((VOT_MEDIAN_VALUES) >= 3u) && ((VOT_MEDIAN_VALUES) <= 3u), prm_VOT_MEDIAN_VALUES);
AZOS_STATIC_ASSERT(((VOT_MEAN_VALUES) >= 2u) && ((VOT_MEAN_VALUES) <= 2u), prm_VOT_MEAN_VALUES);
AZOS_STATIC_ASSERT(((VOT_MONITOR_VALUES) >= 3u) && ((VOT_MONITOR_VALUES) <= 3u), prm_VOT_MONITOR_VALUES);
AZOS_STATIC_ASSERT(((VOT_GROUP_MAX) >= 1u) && ((VOT_GROUP_MAX) <= 255u), prm_VOT_GROUP_MAX);
AZOS_STATIC_ASSERT(((VOT_BUTTON_BITS) >= 13u) && ((VOT_BUTTON_BITS) <= 32u), prm_VOT_BUTTON_BITS);
AZOS_STATIC_ASSERT(((VOT_SENSOR_PERSIST) >= 1u) && ((VOT_SENSOR_PERSIST) <= 255u), prm_VOT_SENSOR_PERSIST);
AZOS_STATIC_ASSERT(((VOT_DISCRETE_PERSIST) >= 1u) && ((VOT_DISCRETE_PERSIST) <= 255u), prm_VOT_DISCRETE_PERSIST);
AZOS_STATIC_ASSERT(((VOT_WOW_DEBOUNCE) >= 1u) && ((VOT_WOW_DEBOUNCE) <= 255u), prm_VOT_WOW_DEBOUNCE);
AZOS_STATIC_ASSERT(((VOT_SWITCH_DEBOUNCE) >= 1u) && ((VOT_SWITCH_DEBOUNCE) <= 255u), prm_VOT_SWITCH_DEBOUNCE);
AZOS_STATIC_ASSERT(((VOT_ENG_SW_DEBOUNCE) >= 1u) && ((VOT_ENG_SW_DEBOUNCE) <= 255u), prm_VOT_ENG_SW_DEBOUNCE);
AZOS_STATIC_ASSERT(((VOT_CCDL_STALE_LIMIT) >= 1u) && ((VOT_CCDL_STALE_LIMIT) <= 65535u), prm_VOT_CCDL_STALE_LIMIT);
AZOS_STATIC_ASSERT(((VOT_OUTPUT_PERSIST) >= 1u) && ((VOT_OUTPUT_PERSIST) <= 255u), prm_VOT_OUTPUT_PERSIST);
AZOS_STATIC_ASSERT(((VOT_COMPARE_MIN) >= 2u) && ((VOT_COMPARE_MIN) <= 3u), prm_VOT_COMPARE_MIN);
AZOS_STATIC_ASSERT(((VOT_BALLOTS_OUT) >= 2u) && ((VOT_BALLOTS_OUT) <= 2u), prm_VOT_BALLOTS_OUT);
AZOS_STATIC_ASSERT(((VOT_WRAP_PERSIST) >= 1u) && ((VOT_WRAP_PERSIST) <= 255u), prm_VOT_WRAP_PERSIST);
AZOS_STATIC_ASSERT(((VOT_REENGAGE_FRAMES) >= 1u) && ((VOT_REENGAGE_FRAMES) <= 65535u), prm_VOT_REENGAGE_FRAMES);
AZOS_STATIC_ASSERT(((VOT_LINK_CONFIRM) >= 1u) && ((VOT_LINK_CONFIRM) <= 65535u), prm_VOT_LINK_CONFIRM);
AZOS_STATIC_ASSERT(((VOT_EQUALIZE_MIN) >= 2u) && ((VOT_EQUALIZE_MIN) <= 3u), prm_VOT_EQUALIZE_MIN);

/* ---- Consistency checks ---------------------------------------------------------------------- */

#if HAL_LANES != VOT_MEDIAN_VALUES
#error "the voting and the monitors are written for three lanes"
#endif

#endif /* FCS_VOTE_PARAMS_H */
