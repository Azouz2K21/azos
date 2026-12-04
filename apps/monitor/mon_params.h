/* GENERATED from params/mon.ini by tools/gen_params.py - do not edit. */
/**
 * @file mon_params.h
 * @brief Parameters of the lane monitor (apps/monitor): frame, sensor scaling and checks, the
 *        direct law at the centre of the band, the band, its debounce and masks, the self-tests and
 *        the monitor link frames.
 *
 * The lane monitor computes in integers only. Axis and servo values are Q15 (MON_Q15_ONE
 * is 1.0); a gain G is stored as G x 256 and applied as (value x gain) / 256. Design:
 * docs/design/lane-monitor.md.
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/mon.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-MON-001 mon_params.h shall define each parameter of params/mon.ini with the value
 *      and type written there, and the compilation shall stop when an integer parameter is outside
 *      its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef MON_PARAMS_H
#define MON_PARAMS_H

#include "azos/azos_types.h"

/* ---- Frame and number formats ---------------------------------------------------------------- */

/**
 * Frame of the lane monitor (200 Hz), us.
 *
 * eight 625 us ticks of the simulator, as the backup control unit; not the 6.25 ms frame of the
 * lanes it checks, so the two never share a timing error. Valid range 1000 .. 20000 us. Source:
 * design: docs/design/lane-monitor.md section 2.
 */
#define MON_FRAME_US 5000u

/**
 * MON_FRAME_US in milliseconds, for the time stamp of fault records, ms.
 *
 * unit conversion. Valid range 1 .. 20 ms. Source: design: docs/design/lane-monitor.md section 2.
 */
#define MON_FRAME_MS 5u

/**
 * 1.0 as a Q15 axis or servo value, Q15.
 *
 * largest positive 16-bit value. Valid range 32767 .. 32767 Q15. Source: definition: Q15 format.
 */
#define MON_Q15_ONE 32767

/**
 * 0.5 as a Q15 value (collective at mid travel), Q15.
 *
 * half of 32768. Valid range 16384 .. 16384 Q15. Source: definition: Q15 format.
 */
#define MON_Q15_HALF 16384

/**
 * Gain of 1.0: gains are stored times 256, 1/256.
 *
 * eight fractional bits: 0.4 % resolution, and every product of a gain and a 16-bit value fits 32
 * bits. Valid range 256 .. 256 1/256. Source: design: docs/design/lane-monitor.md section 4.
 */
#define MON_GAIN_ONE 256

/**
 * Two: the number of items in a pair (the two side servos, the two coils, half of a value), count.
 *
 * definition. Valid range 2 .. 2 count. Source: definition: arithmetic.
 */
#define MON_PAIR 2

/**
 * Bits in a byte, bits.
 *
 * definition. Valid range 8 .. 8 bits. Source: definition: byte.
 */
#define MON_BYTE_BITS 8u

/**
 * Mask of the low byte, mask.
 *
 * definition. Valid range 1 .. 255 mask. Source: definition: byte.
 */
#define MON_BYTE_MASK 0xFFu

/**
 * Samples in the median of each input and read-back, samples.
 *
 * the middle of three removes a single wild sample (a converter spike, one corrupted frame) at the
 * cost of one frame of delay. Valid range 3 .. 3 samples. Source: design:
 * docs/design/lane-monitor.md section 5.
 */
#define MON_MEDIAN_N 3u

/**
 * Extra fractional bits of the filtered read-back, 1/16.
 *
 * keeps the remainder of the first-order filter: 1/16 of a Q15 count. Valid range 1 .. 256 1/16.
 * Source: design: docs/design/lane-monitor.md section 5.
 */
#define MON_FILT_ONE 16

/**
 * Time constant of the read-back filter, frames: it moves by 1/MON_FILT_DIV of its error per frame,
 * frames.
 *
 * about 10 ms: smooths the steps of the lanes' 6.25 ms commands sampled every 5 ms without delaying
 * a hardover by more than two frames. Valid range 1 .. 64 frames. Source: design:
 * docs/design/lane-monitor.md section 5.
 */
#define MON_FILT_DIV 2

/**
 * Extra fractional bits of the trim, 1/256.
 *
 * keeps the remainder of the trim follower; 2 x 32767 x 256 fits 32 bits. Valid range 1 .. 1024
 * 1/256. Source: design: docs/design/lane-monitor.md section 6.
 */
#define MON_TRIM_ONE 256

/* ---- Sensors (the lane's own rate gyros and inceptor sensors, read through the monitor's own interfaces) ---- */

/**
 * Gyro counts per deg/s, counts/(deg/s).
 *
 * 0.02 deg/s per count, +-600 deg/s in +-30000 counts: the scaling of the backup unit's gyros, so
 * one tested law serves both. Valid range 1 .. 1000 counts/(deg/s). Source: assumed. Status:
 * assumed.
 */
#define MON_GYRO_LSB_PER_DPS 50

/**
 * Gyro count at or beyond which a rate is at the end of its range, counts.
 *
 * above the +-30000 counts of the measuring range; a lane gyro hard over at its end makes the
 * monitor unable to check, not trip. Valid range 1000 .. 32767 counts. Source: assumed. Status:
 * assumed.
 */
#define MON_GYRO_SAT 32000

/**
 * Largest change of a used rate from one frame to the next (10 deg/s in 5 ms), counts/frame.
 *
 * 2000 deg/s^2, ten times the largest angular acceleration of the airframe in the scenarios; the
 * median removes single spikes first, so only a gyro that jumps and stays (a hardover inside the
 * range) passes. Valid range 50 .. 32767 counts/frame. Source: design: docs/design/lane-monitor.md
 * section 5. Status: assumed.
 */
#define MON_GYRO_STEP_MAX 500

/**
 * Gyro messages in a row with the same sequence number after which the gyros are frozen, samples.
 *
 * the gyro unit advances its sequence number with every sample; three repeats are no jitter but a
 * stuck output stage. Valid range 2 .. 255 samples. Source: design: docs/design/lane-monitor.md
 * section 5.
 */
#define MON_GYRO_FROZEN_FRAMES 3u

/**
 * Counts of the inceptor sensors at full travel, counts.
 *
 * leaves room above full travel to tell an open or shorted sensor from a stick on its stop (the
 * scaling of the backup unit). Valid range 1000 .. 32767 counts. Source: assumed. Status: assumed.
 */
#define MON_INCEPT_FS 30000

/**
 * Counts beyond full travel still taken as valid, counts.
 *
 * 5 % of travel for rigging and sensor tolerance. Valid range 0 .. 2767 counts. Source: assumed.
 * Status: assumed.
 */
#define MON_INCEPT_TOL 1500

/**
 * Low level of the converter's reference channel, counts.
 *
 * the converter reads a reference divider switched between two levels in turn, so that a converter
 * repeating its last conversion is seen. Valid range 0 .. 32767 counts. Source: design:
 * docs/design/lane-monitor.md section 5.
 */
#define MON_INCEPT_REF_LO 6000

/**
 * High level of the converter's reference channel, counts.
 *
 * see MON_INCEPT_REF_LO. Valid range 0 .. 32767 counts. Source: design: docs/design/lane-monitor.md
 * section 5.
 */
#define MON_INCEPT_REF_HI 24000

/**
 * Tolerance of the reference levels, counts.
 *
 * 2 % of full scale for the divider and converter. Valid range 0 .. 9000 counts. Source: assumed.
 * Status: assumed.
 */
#define MON_INCEPT_REF_TOL 600

/**
 * Conversions in a row with the same reference level after which the inceptor converter is frozen,
 * samples.
 *
 * the level alternates with every conversion; three repeats are a stuck converter. Valid range 2 ..
 * 255 samples. Source: design: docs/design/lane-monitor.md section 5.
 */
#define MON_REF_FROZEN_FRAMES 3u

/**
 * Frames without a new sample after which a sensor group is stale (20 ms), frames.
 *
 * the gyros and the converter give a new sample in every frame; four frames is beyond any jitter.
 * Valid range 1 .. 255 frames. Source: design: docs/design/lane-monitor.md section 5.
 */
#define MON_STALE_FRAMES 4u

/* ---- Direct law: the centre of the band (fixed gains, as gain x 256) ------------------------- */

/**
 * Stick and pedal gain: axis per unit of inceptor travel, 1/256.
 *
 * 0.6 of the axis travel at full inceptor travel, as the direct law of the lanes (CLAW_KDIR), times
 * 32767 / 30000 for the sensor scaling. Valid range 0 .. 32767 1/256. Source: design:
 * docs/design/lane-monitor.md section 4.
 */
#define MON_KS 168

/**
 * Pitch rate damping of the direct law: longitudinal axis (Q15) per gyro count, 1/256.
 *
 * 0.5 s/rad as the lanes' direct law (CLAW_KQD): 0.5 x 32767 / (50 x 57.296) x 256. Valid range 0
 * .. 32767 1/256. Source: design: docs/design/lane-monitor.md section 4.
 */
#define MON_KQ 1464

/**
 * Roll rate damping of the direct law: lateral axis (Q15) per gyro count, 1/256.
 *
 * 0.3 s/rad (CLAW_KPD). Valid range 0 .. 32767 1/256. Source: design: docs/design/lane-monitor.md
 * section 4.
 */
#define MON_KP 878

/**
 * Yaw rate damping of the direct law: pedal axis (Q15) per gyro count, 1/256.
 *
 * 0.5 s/rad (CLAW_KRD). Valid range 0 .. 32767 1/256. Source: design: docs/design/lane-monitor.md
 * section 4.
 */
#define MON_KR 1464

/**
 * Collective to pedal feed-forward of the direct law, 1/256.
 *
 * 0.6 (CLAW_KCP_DIR) x 256: the torque of a collective change met by the tail rotor. Valid range 0
 * .. 32767 1/256. Source: design: docs/design/lane-monitor.md section 4.
 */
#define MON_KFF 154

/**
 * Collective share of the swashplate mixing (0.6), Q15.
 *
 * the lanes' mixing z0 = 0.6 (2 coll - 1) (MIX_COLL), used here to turn the three swashplate servos
 * back into axes. Valid range 1 .. 32767 Q15. Source: design: docs/design/lane-monitor.md section
 * 4.
 */
#define MON_MIX_COLL 19660

/**
 * Cyclic share of the swashplate mixing (0.4), Q15.
 *
 * the lanes' mixing (MIX_CYC). Valid range 2 .. 32767 Q15. Source: design:
 * docs/design/lane-monitor.md section 4.
 */
#define MON_MIX_CYC 13107

/* ---- Band: what the augmentation may add to the direct law ----------------------------------- */

/**
 * Half-width of the band of the collective axis (0.60), Q15.
 *
 * measured: the largest deviation of a correct lane from the trimmed direct law is 0.53 (the lever
 * through the soft stop at the hover ceiling, the flight computers holding the collective down);
 * 0.60 keeps every scenario inside. Valid range 0 .. 32767 Q15. Source: analysis:
 * docs/design/lane-monitor.md section 13 (every scenario traced frame by frame).
 */
#define MON_BAND_COLL 19660

/**
 * Half-width of the longitudinal band: 0.2 of full authority, Q15.
 *
 * the lanes keep their output within CLAW_ENV_CYC (0.14) of the same follower of it the monitor's
 * trim is (control-law-design.md 3.10); 0.2 leaves 0.06 for the monitor's own sensors, read-back
 * filter and timing. Narrow enough that the reference runaway (0.05/s of the forward servo, 0.125/s
 * on this axis) trips the monitors in 1.2 to 1.4 s. Valid range 0 .. 32767 Q15. Source: analysis:
 * docs/design/lane-monitor.md section 13 (every scenario traced frame by frame).
 */
#define MON_BAND_LON 6554

/**
 * Half-width of the lateral band: 0.2 of full authority, Q15.
 *
 * as MON_BAND_LON: the lanes keep their roll output within CLAW_ENV_CYC (0.14) of the same follower
 * of it the monitor's trim is; 0.2 leaves 0.06 for the monitor's own sensors, read-back filter and
 * timing. Valid range 0 .. 32767 Q15. Source: analysis: docs/design/lane-monitor.md section 13
 * (every scenario traced frame by frame).
 */
#define MON_BAND_LAT 6554

/**
 * Half-width of the band of the pedal axis on the side that pushes the aircraft (0.60), Q15.
 *
 * measured: the normal law steps its attitude reference, so a correct command leaves the direct law
 * by up to 1.0 for up to 0.3 s (go-around, flight on the fin, a heading step); 0.60 with the trip
 * persistence keeps every scenario inside with a margin of 1.6 in time. Valid range 0 .. 32767 Q15.
 * Source: analysis: docs/design/lane-monitor.md section 13 (every scenario traced frame by frame).
 */
#define MON_BAND_PED 19660

/**
 * Largest fall of the widening of a band edge in one frame (2 per second), Q15 per frame.
 *
 * the read-back of the servos lags the lanes' command by 10 to 20 ms; in a roll reversal the rate
 * widening fell by 0.36 in 0.09 s and the read-back, still where the lanes had put it inside the
 * wider band, came within 0.01 of the edge (lane-monitor.md section 13.1). Falling at no more than
 * 0.01 per frame keeps the edge where the command was a few frames ago; a rotation that stops gives
 * a wrong command that much more room for a fraction of a second. Valid range 1 .. 32767 Q15 per
 * frame. Source: analysis: docs/design/lane-monitor.md section 13.1. Status: assumed.
 */
#define MON_WIDEN_FALL 328

/**
 * Widening of the longitudinal band on the stabilising side per pitch rate count (0.03 per deg/s),
 * 1/256.
 *
 * the normal law may oppose a rotation with all its authority (a yaw after an engine failure takes
 * the pedal to its stop); at 30 deg/s the stabilising side is 0.9 wider: 0.03 x 32767 / 50 x 256.
 * Valid range 0 .. 32767 1/256. Source: analysis: docs/design/lane-monitor.md section 13 (every
 * scenario traced frame by frame).
 */
#define MON_WQ 5033

/**
 * Widening of the lateral band on the stabilising side per roll rate count (0.03 per deg/s), 1/256.
 *
 * the normal law may oppose a rotation with all its authority (a yaw after an engine failure takes
 * the pedal to its stop); at 30 deg/s the stabilising side is 0.9 wider: 0.03 x 32767 / 50 x 256.
 * Valid range 0 .. 32767 1/256. Source: analysis: docs/design/lane-monitor.md section 13 (every
 * scenario traced frame by frame).
 */
#define MON_WP 5033

/**
 * Widening of the pedal band on the stabilising side per yaw rate count (0.03 per deg/s), 1/256.
 *
 * the normal law may oppose a rotation with all its authority (a yaw after an engine failure takes
 * the pedal to its stop); at 30 deg/s the stabilising side is 0.9 wider: 0.03 x 32767 / 50 x 256.
 * Valid range 0 .. 32767 1/256. Source: analysis: docs/design/lane-monitor.md section 13 (every
 * scenario traced frame by frame).
 */
#define MON_WR 5033

/**
 * Widening of the cyclic and pedal bands on the side of the pilot's input, per inceptor count (0.6
 * of authority per unit of travel, the direct law's stick gain), 1/256.
 *
 * the centre leaves the stick out unless DIRECT LAW is selected: the direct law a lane may have
 * taken by itself (body rates lost), and what the normal and degraded laws add toward what the
 * pilot asks for, stay inside; a wrong command with the pilot's hands off gets no widening: MON_KS.
 * Valid range 0 .. 32767 1/256. Source: design: control-law-design.md 3.10, lane-monitor.md section
 * 6. Status: assumed.
 */
#define MON_WSTICK 168

/**
 * Hysteresis: an axis out of the band comes back in only this far inside its edge (0.02), Q15.
 *
 * larger than the noise of the deviation (below 0.01 at the high sensor noise), so that an axis on
 * the edge does not chatter. Valid range 0 .. 8192 Q15. Source: analysis:
 * docs/design/lane-monitor.md section 13 (every scenario traced frame by frame).
 */
#define MON_HYST 655

/**
 * Largest change of the deviation from the direct law in one frame (0.1 in 5 ms), Q15/frame.
 *
 * a correct lane's deviation jumps by more than this only in single frames (the normal law steps
 * its attitude reference); a command that keeps shaking by more than 0.1 per frame, inside the band
 * or not, counts towards the trip as an excursion does. Valid range 1 .. 32767 Q15/frame. Source:
 * analysis: docs/design/lane-monitor.md section 13 (every scenario traced frame by frame).
 */
#define MON_RATE_MAX 3277

/**
 * Time constant of the trim of the collective and pedal axes, frames: it follows the deviation by
 * 1/MON_TRIM_DIV per frame while in the band (2 s), frames.
 *
 * absorbs the trim the normal law holds and the slow work of the autopilot and the integrators;
 * held while out of the band, so a runaway cannot drag it. 2 s: a runaway faster than 0.30/s (band
 * / time constant) is out of the band; a faster trim (1 s) gains no scenario. Valid range 1 ..
 * 32767 frames. Source: analysis: docs/design/lane-monitor.md section 13 (every scenario traced
 * frame by frame).
 */
#define MON_TRIM_DIV 400

/* ---- Debounce, arming and masks -------------------------------------------------------------- */

/**
 * Largest step of the trim of the longitudinal and lateral axes in one frame (0.035/s), 1/256 Q15
 * per frame.
 *
 * the lanes follow their own outputs at the same rate (CLAW_ENV_RATE) and keep within CLAW_ENV_CYC
 * of that, so the two followers keep their difference; much slower than the reference runaway
 * (0.125/s on the longitudinal axis): 0.035 x 0.005 x 32767 x 256. Valid range 1 .. 1000000 1/256
 * Q15 per frame. Source: design: control-law-design.md 3.10, lane-monitor.md section 6. Status:
 * assumed.
 */
#define MON_TRIM_STEP_CYC 1468

/**
 * Widening of the longitudinal and lateral bands per unit of measured collective away from the
 * followed collective (1.5), 1/256.
 *
 * the lanes' envelope widens the same way (CLAW_AUG_KC): at speed the cyclic trim moves with the
 * collective faster than a trim can follow; 1.5 x 256. Valid range 0 .. 32767 1/256. Source:
 * design: control-law-design.md 3.10, lane-monitor.md section 6. Status: assumed.
 */
#define MON_KC 384

/**
 * Time constant with which the band follows the measured collective (3 s), frames.
 *
 * CLAW_AUG_TC of the lanes, in monitor frames: 3 s / 5 ms. Valid range 1 .. 32767 frames. Source:
 * design: control-law-design.md 3.10. Status: assumed.
 */
#define MON_COLL_DIV 600

/**
 * Confirmation count that trips the monitor (125 ms out of the band), frames.
 *
 * the narrow band of a bounded law: a correct lane counts to at most 5 frames, the hand-over when
 * the vote disconnects a lane (lane-monitor.md section 13.1); 125 ms brings the trip on the
 * reference runaway to 1.4 s, before the pilot's 1.5 s, and on a fast runaway to 0.18 s. Valid
 * range 1 .. 65535 frames. Source: analysis: docs/design/lane-monitor.md section 13 (every scenario
 * traced frame by frame).
 */
#define MON_TRIP_FRAMES 25u

/**
 * Confirmation count reported as an excursion (half of the trip, rounded down), frames.
 *
 * records how close a correct lane came to a trip, for the margins. Valid range 1 .. 65535 frames.
 * Source: design: docs/design/lane-monitor.md section 7.
 */
#define MON_EXCURSION_FRAMES 12u

/**
 * Frames an axis newly watched is re-centred before it is checked (100 ms), frames.
 *
 * after the lane engages or comes back from the backup unit the read-back settles; the mask of
 * engagement and handover. Valid range 0 .. 65535 frames. Source: design:
 * docs/design/lane-monitor.md section 8.
 */
#define MON_SETTLE_FRAMES 20u

/**
 * Frames off the ground before the band is checked (2 s), frames.
 *
 * on the ground and in the first seconds of a lift-off the command is the pilot's on a rotor not
 * yet flying; a weight-on-wheels bounce does not arm. Valid range 0 .. 65535 frames. Source:
 * design: docs/design/lane-monitor.md section 8.
 */
#define MON_AIR_FRAMES 400u

/**
 * Frames the band is not checked after the DIRECT LAW switch changes (2 s), frames.
 *
 * the lanes fade between the laws in 1 s (CLAW_FADE_TAU); twice that. Valid range 0 .. 65535
 * frames. Source: design: docs/design/lane-monitor.md section 8.
 */
#define MON_MASK_LAW_FRAMES 400u

/**
 * Frames of the power-up self-test (200 ms), frames.
 *
 * the relay test (two times MON_RTEST_FRAMES) and eight known-answer tests fit in it. Valid range 1
 * .. 65535 frames. Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_PBIT_FRAMES 40u

/**
 * Frames each coil is driven in the relay test at start (50 ms), frames.
 *
 * five times the 10 ms operate time of a latching relay. Valid range 2 .. 255 frames. Source:
 * design: docs/design/lane-monitor.md section 9. Status: assumed.
 */
#define MON_RTEST_FRAMES 10u

/**
 * Frames the relay contact may disagree with its coils (50 ms), frames.
 *
 * as MON_RTEST_FRAMES. Valid range 1 .. 255 frames. Source: design: docs/design/lane-monitor.md
 * section 9. Status: assumed.
 */
#define MON_RELAY_FRAMES 10u

/**
 * Frames MON RESET must be held on the ground to clear a trip (0.5 s), frames.
 *
 * a deliberate action: a bounce or a brush of the button does not reset. Valid range 1 .. 65535
 * frames. Source: design: docs/design/lane-monitor.md section 8.
 */
#define MON_RESET_FRAMES 100u

/**
 * Frames the closing coil is pulsed by a reset (50 ms), frames.
 *
 * as MON_RTEST_FRAMES. Valid range 1 .. 255 frames. Source: design: docs/design/lane-monitor.md
 * section 8.
 */
#define MON_CLOSE_FRAMES 10u

/**
 * Frames the MON RESET discrete may stay closed before it is reported stuck (5 s), frames.
 *
 * ten times the deliberate press of MON_RESET_FRAMES: no crew holds it that long; as
 * BCU_RESET_STUCK_FRAMES for BACKUP RESET (robustness.md). Valid range 1 .. 65535 frames. Source:
 * design: docs/design/robustness.md section 6.
 */
#define MON_RESET_STUCK_FRAMES 1000u

/**
 * Frames a new state of the monitor's weight-on-wheels discrete must be steady before it is taken,
 * both ways (50 ms), frames.
 *
 * as the lanes' VOT_WOW_DEBOUNCE: longer than an oleo bounce; one ground glitch in flight would
 * otherwise restart the MON_AIR_FRAMES count and disarm the monitor for 2 s. Valid range 1 .. 255
 * frames. Source: design: docs/design/robustness.md section 6.
 */
#define MON_GROUND_FRAMES 10u

/* ---- Clock check against the independent oscillator ------------------------------------------ */

/**
 * Counts of the 1 MHz oscillator in one frame, counts.
 *
 * 1 MHz x 5 ms. Valid range 1 .. 65535 counts. Source: design: docs/design/lane-monitor.md section
 * 9.
 */
#define MON_OSC_PER_FRAME 5000u

/**
 * Tolerance of the counts in one frame (5 %), counts.
 *
 * above the jitter of the frame start and the tolerance of two crystals; well below a clock that
 * runs 10 % wrong. Valid range 0 .. 5000 counts. Source: design: docs/design/lane-monitor.md
 * section 9. Status: assumed.
 */
#define MON_OSC_TOL 250u

/**
 * Net frames out of tolerance that fail the clock (up one per frame out, down one per frame in),
 * frames.
 *
 * a single late frame is not a clock failure. Valid range 1 .. 65535 frames. Source: design:
 * docs/design/lane-monitor.md section 9.
 */
#define MON_CLOCK_FRAMES 4u

/* ---- Discretes ------------------------------------------------------------------------------- */

/**
 * Discrete input: weight on wheels (on the ground), bit.
 *
 * one bit of the discrete register. Valid range 1 .. 255 bit. Source: design:
 * docs/design/lane-monitor.md section 3.
 */
#define MON_DIN_GROUND 0x01u

/**
 * Discrete input: DIRECT LAW switch selected, bit.
 *
 * one bit of the discrete register. Valid range 1 .. 255 bit. Source: design:
 * docs/design/lane-monitor.md section 3.
 */
#define MON_DIN_DIRECT 0x02u

/**
 * Discrete input: MON RESET pressed, bit.
 *
 * one bit of the discrete register. Valid range 1 .. 255 bit. Source: design:
 * docs/design/lane-monitor.md section 3.
 */
#define MON_DIN_RESET 0x04u

/**
 * Discrete input: auxiliary contact of the relay reads open, bit.
 *
 * one bit of the discrete register. Valid range 1 .. 255 bit. Source: design:
 * docs/design/lane-monitor.md section 3.
 */
#define MON_DIN_OPEN 0x08u

/**
 * Discrete output: drive the trip coil (opens the relay), bit.
 *
 * one bit of the discrete register. Valid range 1 .. 255 bit. Source: design:
 * docs/design/lane-monitor.md section 3.
 */
#define MON_DOUT_TRIP 0x01u

/**
 * Discrete output: drive the closing coil, bit.
 *
 * one bit of the discrete register. Valid range 1 .. 255 bit. Source: design:
 * docs/design/lane-monitor.md section 3.
 */
#define MON_DOUT_CLOSE 0x02u

/* ---- Monitor link frames (RS-422: a tap frame from each MCE channel and a status frame back, every 5 ms) ---- */

/**
 * Length of a tap frame, bytes.
 *
 * sync, identity and counter, flags, command (2), CRC. Valid range 6 .. 6 bytes. Source: icd:
 * docs/icd/avionics-buses.md section 12.
 */
#define MON_TAP_BYTES 6u

/**
 * Tap frame: offset of the identity and counter, byte.
 *
 * after the sync byte. Valid range 1 .. 1 byte. Source: icd: docs/icd/avionics-buses.md section 12.
 */
#define MON_TAP_O_ID 1u

/**
 * Tap frame: offset of the flags, byte.
 *
 * layout. Valid range 2 .. 2 byte. Source: icd: docs/icd/avionics-buses.md section 12.
 */
#define MON_TAP_O_FLAGS 2u

/**
 * Tap frame: offset of the command (two bytes, most significant first), byte.
 *
 * layout. Valid range 3 .. 3 byte. Source: icd: docs/icd/avionics-buses.md section 12.
 */
#define MON_TAP_O_CMD 3u

/**
 * Tap frame: offset of the CRC, byte.
 *
 * layout. Valid range 5 .. 5 byte. Source: icd: docs/icd/avionics-buses.md section 12.
 */
#define MON_TAP_O_CRC 5u

/**
 * Tap frame identity: actuator x MON_TAP_ID_ACT + counter, count.
 *
 * the counter takes the low four bits. Valid range 16 .. 16 count. Source: icd:
 * docs/icd/avionics-buses.md section 12.
 */
#define MON_TAP_ID_ACT 16u

/**
 * Mask of the counter in the identity byte, mask.
 *
 * four bits. Valid range 1 .. 255 mask. Source: icd: docs/icd/avionics-buses.md section 12.
 */
#define MON_TAP_CTR_MASK 0x0Fu

/**
 * Tap flag: the channel's lane drives it (the command is the lane's), bit.
 *
 * flag. Valid range 1 .. 255 bit. Source: icd: docs/icd/avionics-buses.md section 12.
 */
#define MON_TAP_F_DRIVEN 0x01u

/**
 * Tap flag: the channel is in backup mode (the command is the backup unit's), bit.
 *
 * flag. Valid range 1 .. 255 bit. Source: icd: docs/icd/avionics-buses.md section 12.
 */
#define MON_TAP_F_BACKUP 0x02u

/**
 * Actuators on the monitor link, count.
 *
 * the four servos, one channel each for this lane. Valid range 4 .. 4 count. Source: icd:
 * docs/icd/avionics-buses.md section 12.
 */
#define MON_LINK_ACTS 4u

/**
 * Sync byte of a tap frame, byte.
 *
 * differs from the other frames of the MCE (backup link 0xB5). Valid range 1 .. 255 byte. Source:
 * icd: docs/icd/avionics-buses.md section 12.
 */
#define MON_SYNC_TAP 0xA7u

/**
 * Length of a status frame, bytes.
 *
 * sync, sequence, flags, CRC. Valid range 4 .. 4 bytes. Source: icd: docs/icd/avionics-buses.md
 * section 12.
 */
#define MON_STS_BYTES 4u

/**
 * Status frame: offset of the sequence number, byte.
 *
 * layout. Valid range 1 .. 1 byte. Source: icd: docs/icd/avionics-buses.md section 12.
 */
#define MON_STS_O_SEQ 1u

/**
 * Status frame: offset of the flags, byte.
 *
 * layout. Valid range 2 .. 2 byte. Source: icd: docs/icd/avionics-buses.md section 12.
 */
#define MON_STS_O_FLAGS 2u

/**
 * Status frame: offset of the CRC, byte.
 *
 * layout. Valid range 3 .. 3 byte. Source: icd: docs/icd/avionics-buses.md section 12.
 */
#define MON_STS_O_CRC 3u

/**
 * Status flags: bit a, the read-back of actuator a is heard and valid, mask.
 *
 * four actuators. Valid range 1 .. 255 mask. Source: icd: docs/icd/avionics-buses.md section 12.
 */
#define MON_STS_HEARD_MASK 0x0Fu

/**
 * Status flag: the monitor is able to check, bit.
 *
 * flag. Valid range 1 .. 255 bit. Source: icd: docs/icd/avionics-buses.md section 12.
 */
#define MON_STS_F_OK 0x10u

/**
 * Status flag: the monitor has tripped, bit.
 *
 * flag. Valid range 1 .. 255 bit. Source: icd: docs/icd/avionics-buses.md section 12.
 */
#define MON_STS_F_TRIP 0x20u

/**
 * Sync byte of a status frame, byte.
 *
 * differs from the tap frame. Valid range 1 .. 255 byte. Source: icd: docs/icd/avionics-buses.md
 * section 12.
 */
#define MON_SYNC_STS 0xA9u

/**
 * Polynomial of the frame CRC-8 (x^8 + x^5 + x^3 + x^2 + x + 1), most significant bit first,
 * polynomial.
 *
 * the AUTOSAR CRC-8H2F: Hamming distance 4 up to 119 bits; not the backup link's polynomial. Valid
 * range 1 .. 255 polynomial. Source: icd: docs/icd/avionics-buses.md section 12.
 */
#define MON_CRC_POLY 0x2Fu

/**
 * Start value of the frame CRC-8, byte.
 *
 * a frame of zeros does not give a zero CRC. Valid range 1 .. 255 byte. Source: icd:
 * docs/icd/avionics-buses.md section 12.
 */
#define MON_CRC_INIT 0xFFu

/**
 * Top bit of the CRC register, bit.
 *
 * most significant bit first. Valid range 1 .. 255 bit. Source: icd: docs/icd/avionics-buses.md
 * section 12.
 */
#define MON_CRC_TOP 0x80u

/**
 * Frames without a valid tap frame after which a read-back is lost (20 ms), frames.
 *
 * one tap frame per frame; four is beyond any jitter. Valid range 1 .. 255 frames. Source: design:
 * docs/design/lane-monitor.md section 5.
 */
#define MON_RB_STALE_FRAMES 4u

/**
 * Tap frames in a row with the same lane command counter, the lane driving, after which the
 * read-back is frozen (50 ms), frames.
 *
 * the lanes send a new command every 6.25 ms, so at most one tap frame in five repeats the counter;
 * the MCE drops a lane silent for 25 ms (MCE_CMD_TIMEOUT), so a halted lane is not a frozen
 * read-back. Valid range 1 .. 255 frames. Source: design: docs/design/lane-monitor.md section 5.
 */
#define MON_RB_FROZEN_FRAMES 10u

/* ---- Fault records --------------------------------------------------------------------------- */

/**
 * Fault records kept in the ring, records.
 *
 * the last sixteen findings, read by the maintenance equipment. Valid range 1 .. 255 records.
 * Source: design: docs/design/lane-monitor.md section 10.
 */
#define MON_LOG_N 16u

/**
 * Fault codes tracked as active (one bit each), count.
 *
 * the codes of faults/mon.ini fit a 32-bit word. Valid range 19 .. 32 count. Source: design:
 * docs/design/lane-monitor.md section 10.
 */
#define MON_FAULT_CODES 32u

/**
 * Detail of a trip: axis x MON_DETAIL_AXIS + reason (1 size, 2 rate), count.
 *
 * keeps both in one number. Valid range 16 .. 16 count. Source: design: docs/design/lane-monitor.md
 * section 10.
 */
#define MON_DETAIL_AXIS 16u

/**
 * Detail of a trip found at start: the relay was open, code.
 *
 * the relay latches through a power cycle. Valid range 255 .. 255 code. Source: design:
 * docs/design/lane-monitor.md section 10.
 */
#define MON_DETAIL_RESTORED 255u

/**
 * Detail of a relay failure: tripped but the contact stays closed, code.
 *
 * code. Valid range 1 .. 1 code. Source: design: docs/design/lane-monitor.md section 10.
 */
#define MON_DETAIL_NOT_OPEN 1u

/**
 * Detail of a relay failure: open without a trip, code.
 *
 * code. Valid range 2 .. 2 code. Source: design: docs/design/lane-monitor.md section 10.
 */
#define MON_DETAIL_OPEN 2u

/**
 * Detail of a relay failure: did not open in the test at start, code.
 *
 * code. Valid range 3 .. 3 code. Source: design: docs/design/lane-monitor.md section 10.
 */
#define MON_DETAIL_TEST_OPEN 3u

/**
 * Detail of a relay failure: did not close again in the test at start, code.
 *
 * code. Valid range 4 .. 4 code. Source: design: docs/design/lane-monitor.md section 10.
 */
#define MON_DETAIL_TEST_CLOSE 4u

/**
 * Detail of an inceptor range fault: the reference channel, code.
 *
 * after the four axes 0 to 3. Valid range 4 .. 4 code. Source: design: docs/design/lane-monitor.md
 * section 10.
 */
#define MON_DETAIL_REF 4u

/* ---- Known-answer test (power-up and every frame) -------------------------------------------- */

/**
 * Known-answer test: collective at mid travel, counts.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the unmixing and the median is exercised with both signs. Valid range 15000 .. 15000
 * counts. Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_KAT_STICK_COLL 15000

/**
 * Known-answer test: longitudinal stick, counts.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the unmixing and the median is exercised with both signs. Valid range 6000 .. 6000
 * counts. Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_KAT_STICK_LON 6000

/**
 * Known-answer test: lateral stick, counts.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the unmixing and the median is exercised with both signs. Valid range -3000 .. -3000
 * counts. Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_KAT_STICK_LAT (-3000)

/**
 * Known-answer test: pedal, counts.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the unmixing and the median is exercised with both signs. Valid range 9000 .. 9000
 * counts. Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_KAT_STICK_PED 9000

/**
 * Known-answer test: roll rate, counts.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the unmixing and the median is exercised with both signs. Valid range 500 .. 500 counts.
 * Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_KAT_RATE_P 500

/**
 * Known-answer test: pitch rate, counts.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the unmixing and the median is exercised with both signs. Valid range -800 .. -800
 * counts. Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_KAT_RATE_Q (-800)

/**
 * Known-answer test: yaw rate, counts.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the unmixing and the median is exercised with both signs. Valid range 250 .. 250 counts.
 * Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_KAT_RATE_R 250

/**
 * Known-answer test: expected collective of the law, Q15.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the unmixing and the median is exercised with both signs. Valid range 16383 .. 16383
 * Q15. Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_KAT_EXP_COLL 16383

/**
 * Known-answer test: expected longitudinal axis of the law, Q15.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the unmixing and the median is exercised with both signs. Valid range -637 .. -637 Q15.
 * Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_KAT_EXP_LON (-637)

/**
 * Known-answer test: expected lateral axis of the law, Q15.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the unmixing and the median is exercised with both signs. Valid range -3683 .. -3683
 * Q15. Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_KAT_EXP_LAT (-3683)

/**
 * Known-answer test: expected pedal axis of the law, Q15.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the unmixing and the median is exercised with both signs. Valid range 4477 .. 4477 Q15.
 * Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_KAT_EXP_PED 4477

/**
 * Known-answer test: forward servo, Q15.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the unmixing and the median is exercised with both signs. Valid range 4000 .. 4000 Q15.
 * Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_KAT_SERVO_FWD 4000

/**
 * Known-answer test: left servo, Q15.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the unmixing and the median is exercised with both signs. Valid range 9000 .. 9000 Q15.
 * Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_KAT_SERVO_LEFT 9000

/**
 * Known-answer test: right servo, Q15.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the unmixing and the median is exercised with both signs. Valid range -2000 .. -2000
 * Q15. Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_KAT_SERVO_RIGHT (-2000)

/**
 * Known-answer test: tail servo, Q15.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the unmixing and the median is exercised with both signs. Valid range -5000 .. -5000
 * Q15. Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_KAT_SERVO_TAIL (-5000)

/**
 * Known-answer test: expected collective of the unmixing, Q15.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the unmixing and the median is exercised with both signs. Valid range 19300 .. 19300
 * Q15. Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_KAT_EXP_UCOLL 19300

/**
 * Known-answer test: expected longitudinal axis of the unmixing, Q15.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the unmixing and the median is exercised with both signs. Valid range -1250 .. -1250
 * Q15. Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_KAT_EXP_ULON (-1250)

/**
 * Known-answer test: expected lateral axis of the unmixing, Q15.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the unmixing and the median is exercised with both signs. Valid range 13750 .. 13750
 * Q15. Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_KAT_EXP_ULAT 13750

/**
 * Known-answer test: expected pedal axis of the unmixing, Q15.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the unmixing and the median is exercised with both signs. Valid range -5000 .. -5000
 * Q15. Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_KAT_EXP_UPED (-5000)

/**
 * Known-answer test: first value of the median, count.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the unmixing and the median is exercised with both signs. Valid range 7 .. 7 count.
 * Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_KAT_MED_A 7

/**
 * Known-answer test: second value of the median, count.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the unmixing and the median is exercised with both signs. Valid range -3 .. -3 count.
 * Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_KAT_MED_B (-3)

/**
 * Known-answer test: third value of the median, count.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the unmixing and the median is exercised with both signs. Valid range 12 .. 12 count.
 * Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_KAT_MED_C 12

/**
 * Known-answer test: expected median, count.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the unmixing and the median is exercised with both signs. Valid range 7 .. 7 count.
 * Source: design: docs/design/lane-monitor.md section 9.
 */
#define MON_KAT_EXP_MED 7

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((MON_FRAME_US) >= 1000u) && ((MON_FRAME_US) <= 20000u), prm_MON_FRAME_US);
AZOS_STATIC_ASSERT(((MON_FRAME_MS) >= 1u) && ((MON_FRAME_MS) <= 20u), prm_MON_FRAME_MS);
AZOS_STATIC_ASSERT(((MON_Q15_ONE) >= 32767) && ((MON_Q15_ONE) <= 32767), prm_MON_Q15_ONE);
AZOS_STATIC_ASSERT(((MON_Q15_HALF) >= 16384) && ((MON_Q15_HALF) <= 16384), prm_MON_Q15_HALF);
AZOS_STATIC_ASSERT(((MON_GAIN_ONE) >= 256) && ((MON_GAIN_ONE) <= 256), prm_MON_GAIN_ONE);
AZOS_STATIC_ASSERT(((MON_PAIR) >= 2) && ((MON_PAIR) <= 2), prm_MON_PAIR);
AZOS_STATIC_ASSERT(((MON_BYTE_BITS) >= 8u) && ((MON_BYTE_BITS) <= 8u), prm_MON_BYTE_BITS);
AZOS_STATIC_ASSERT(((MON_BYTE_MASK) >= 1u) && ((MON_BYTE_MASK) <= 255u), prm_MON_BYTE_MASK);
AZOS_STATIC_ASSERT(((MON_MEDIAN_N) >= 3u) && ((MON_MEDIAN_N) <= 3u), prm_MON_MEDIAN_N);
AZOS_STATIC_ASSERT(((MON_FILT_ONE) >= 1) && ((MON_FILT_ONE) <= 256), prm_MON_FILT_ONE);
AZOS_STATIC_ASSERT(((MON_FILT_DIV) >= 1) && ((MON_FILT_DIV) <= 64), prm_MON_FILT_DIV);
AZOS_STATIC_ASSERT(((MON_TRIM_ONE) >= 1) && ((MON_TRIM_ONE) <= 1024), prm_MON_TRIM_ONE);
AZOS_STATIC_ASSERT(((MON_GYRO_LSB_PER_DPS) >= 1) && ((MON_GYRO_LSB_PER_DPS) <= 1000), prm_MON_GYRO_LSB_PER_DPS);
AZOS_STATIC_ASSERT(((MON_GYRO_SAT) >= 1000) && ((MON_GYRO_SAT) <= 32767), prm_MON_GYRO_SAT);
AZOS_STATIC_ASSERT(((MON_GYRO_STEP_MAX) >= 50) && ((MON_GYRO_STEP_MAX) <= 32767), prm_MON_GYRO_STEP_MAX);
AZOS_STATIC_ASSERT(((MON_GYRO_FROZEN_FRAMES) >= 2u) && ((MON_GYRO_FROZEN_FRAMES) <= 255u), prm_MON_GYRO_FROZEN_FRAMES);
AZOS_STATIC_ASSERT(((MON_INCEPT_FS) >= 1000) && ((MON_INCEPT_FS) <= 32767), prm_MON_INCEPT_FS);
AZOS_STATIC_ASSERT(((MON_INCEPT_TOL) >= 0) && ((MON_INCEPT_TOL) <= 2767), prm_MON_INCEPT_TOL);
AZOS_STATIC_ASSERT(((MON_INCEPT_REF_LO) >= 0) && ((MON_INCEPT_REF_LO) <= 32767), prm_MON_INCEPT_REF_LO);
AZOS_STATIC_ASSERT(((MON_INCEPT_REF_HI) >= 0) && ((MON_INCEPT_REF_HI) <= 32767), prm_MON_INCEPT_REF_HI);
AZOS_STATIC_ASSERT(((MON_INCEPT_REF_TOL) >= 0) && ((MON_INCEPT_REF_TOL) <= 9000), prm_MON_INCEPT_REF_TOL);
AZOS_STATIC_ASSERT(((MON_REF_FROZEN_FRAMES) >= 2u) && ((MON_REF_FROZEN_FRAMES) <= 255u), prm_MON_REF_FROZEN_FRAMES);
AZOS_STATIC_ASSERT(((MON_STALE_FRAMES) >= 1u) && ((MON_STALE_FRAMES) <= 255u), prm_MON_STALE_FRAMES);
AZOS_STATIC_ASSERT(((MON_KS) >= 0) && ((MON_KS) <= 32767), prm_MON_KS);
AZOS_STATIC_ASSERT(((MON_KQ) >= 0) && ((MON_KQ) <= 32767), prm_MON_KQ);
AZOS_STATIC_ASSERT(((MON_KP) >= 0) && ((MON_KP) <= 32767), prm_MON_KP);
AZOS_STATIC_ASSERT(((MON_KR) >= 0) && ((MON_KR) <= 32767), prm_MON_KR);
AZOS_STATIC_ASSERT(((MON_KFF) >= 0) && ((MON_KFF) <= 32767), prm_MON_KFF);
AZOS_STATIC_ASSERT(((MON_MIX_COLL) >= 1) && ((MON_MIX_COLL) <= 32767), prm_MON_MIX_COLL);
AZOS_STATIC_ASSERT(((MON_MIX_CYC) >= 2) && ((MON_MIX_CYC) <= 32767), prm_MON_MIX_CYC);
AZOS_STATIC_ASSERT(((MON_BAND_COLL) >= 0) && ((MON_BAND_COLL) <= 32767), prm_MON_BAND_COLL);
AZOS_STATIC_ASSERT(((MON_BAND_LON) >= 0) && ((MON_BAND_LON) <= 32767), prm_MON_BAND_LON);
AZOS_STATIC_ASSERT(((MON_BAND_LAT) >= 0) && ((MON_BAND_LAT) <= 32767), prm_MON_BAND_LAT);
AZOS_STATIC_ASSERT(((MON_BAND_PED) >= 0) && ((MON_BAND_PED) <= 32767), prm_MON_BAND_PED);
AZOS_STATIC_ASSERT(((MON_WIDEN_FALL) >= 1) && ((MON_WIDEN_FALL) <= 32767), prm_MON_WIDEN_FALL);
AZOS_STATIC_ASSERT(((MON_WQ) >= 0) && ((MON_WQ) <= 32767), prm_MON_WQ);
AZOS_STATIC_ASSERT(((MON_WP) >= 0) && ((MON_WP) <= 32767), prm_MON_WP);
AZOS_STATIC_ASSERT(((MON_WR) >= 0) && ((MON_WR) <= 32767), prm_MON_WR);
AZOS_STATIC_ASSERT(((MON_WSTICK) >= 0) && ((MON_WSTICK) <= 32767), prm_MON_WSTICK);
AZOS_STATIC_ASSERT(((MON_HYST) >= 0) && ((MON_HYST) <= 8192), prm_MON_HYST);
AZOS_STATIC_ASSERT(((MON_RATE_MAX) >= 1) && ((MON_RATE_MAX) <= 32767), prm_MON_RATE_MAX);
AZOS_STATIC_ASSERT(((MON_TRIM_DIV) >= 1) && ((MON_TRIM_DIV) <= 32767), prm_MON_TRIM_DIV);
AZOS_STATIC_ASSERT(((MON_TRIM_STEP_CYC) >= 1) && ((MON_TRIM_STEP_CYC) <= 1000000), prm_MON_TRIM_STEP_CYC);
AZOS_STATIC_ASSERT(((MON_KC) >= 0) && ((MON_KC) <= 32767), prm_MON_KC);
AZOS_STATIC_ASSERT(((MON_COLL_DIV) >= 1) && ((MON_COLL_DIV) <= 32767), prm_MON_COLL_DIV);
AZOS_STATIC_ASSERT(((MON_TRIP_FRAMES) >= 1u) && ((MON_TRIP_FRAMES) <= 65535u), prm_MON_TRIP_FRAMES);
AZOS_STATIC_ASSERT(((MON_EXCURSION_FRAMES) >= 1u) && ((MON_EXCURSION_FRAMES) <= 65535u), prm_MON_EXCURSION_FRAMES);
AZOS_STATIC_ASSERT((MON_SETTLE_FRAMES) <= 65535u, prm_MON_SETTLE_FRAMES);
AZOS_STATIC_ASSERT((MON_AIR_FRAMES) <= 65535u, prm_MON_AIR_FRAMES);
AZOS_STATIC_ASSERT((MON_MASK_LAW_FRAMES) <= 65535u, prm_MON_MASK_LAW_FRAMES);
AZOS_STATIC_ASSERT(((MON_PBIT_FRAMES) >= 1u) && ((MON_PBIT_FRAMES) <= 65535u), prm_MON_PBIT_FRAMES);
AZOS_STATIC_ASSERT(((MON_RTEST_FRAMES) >= 2u) && ((MON_RTEST_FRAMES) <= 255u), prm_MON_RTEST_FRAMES);
AZOS_STATIC_ASSERT(((MON_RELAY_FRAMES) >= 1u) && ((MON_RELAY_FRAMES) <= 255u), prm_MON_RELAY_FRAMES);
AZOS_STATIC_ASSERT(((MON_RESET_FRAMES) >= 1u) && ((MON_RESET_FRAMES) <= 65535u), prm_MON_RESET_FRAMES);
AZOS_STATIC_ASSERT(((MON_CLOSE_FRAMES) >= 1u) && ((MON_CLOSE_FRAMES) <= 255u), prm_MON_CLOSE_FRAMES);
AZOS_STATIC_ASSERT(((MON_RESET_STUCK_FRAMES) >= 1u) && ((MON_RESET_STUCK_FRAMES) <= 65535u), prm_MON_RESET_STUCK_FRAMES);
AZOS_STATIC_ASSERT(((MON_GROUND_FRAMES) >= 1u) && ((MON_GROUND_FRAMES) <= 255u), prm_MON_GROUND_FRAMES);
AZOS_STATIC_ASSERT(((MON_OSC_PER_FRAME) >= 1u) && ((MON_OSC_PER_FRAME) <= 65535u), prm_MON_OSC_PER_FRAME);
AZOS_STATIC_ASSERT((MON_OSC_TOL) <= 5000u, prm_MON_OSC_TOL);
AZOS_STATIC_ASSERT(((MON_CLOCK_FRAMES) >= 1u) && ((MON_CLOCK_FRAMES) <= 65535u), prm_MON_CLOCK_FRAMES);
AZOS_STATIC_ASSERT(((MON_DIN_GROUND) >= 1u) && ((MON_DIN_GROUND) <= 255u), prm_MON_DIN_GROUND);
AZOS_STATIC_ASSERT(((MON_DIN_DIRECT) >= 1u) && ((MON_DIN_DIRECT) <= 255u), prm_MON_DIN_DIRECT);
AZOS_STATIC_ASSERT(((MON_DIN_RESET) >= 1u) && ((MON_DIN_RESET) <= 255u), prm_MON_DIN_RESET);
AZOS_STATIC_ASSERT(((MON_DIN_OPEN) >= 1u) && ((MON_DIN_OPEN) <= 255u), prm_MON_DIN_OPEN);
AZOS_STATIC_ASSERT(((MON_DOUT_TRIP) >= 1u) && ((MON_DOUT_TRIP) <= 255u), prm_MON_DOUT_TRIP);
AZOS_STATIC_ASSERT(((MON_DOUT_CLOSE) >= 1u) && ((MON_DOUT_CLOSE) <= 255u), prm_MON_DOUT_CLOSE);
AZOS_STATIC_ASSERT(((MON_TAP_BYTES) >= 6u) && ((MON_TAP_BYTES) <= 6u), prm_MON_TAP_BYTES);
AZOS_STATIC_ASSERT(((MON_TAP_O_ID) >= 1u) && ((MON_TAP_O_ID) <= 1u), prm_MON_TAP_O_ID);
AZOS_STATIC_ASSERT(((MON_TAP_O_FLAGS) >= 2u) && ((MON_TAP_O_FLAGS) <= 2u), prm_MON_TAP_O_FLAGS);
AZOS_STATIC_ASSERT(((MON_TAP_O_CMD) >= 3u) && ((MON_TAP_O_CMD) <= 3u), prm_MON_TAP_O_CMD);
AZOS_STATIC_ASSERT(((MON_TAP_O_CRC) >= 5u) && ((MON_TAP_O_CRC) <= 5u), prm_MON_TAP_O_CRC);
AZOS_STATIC_ASSERT(((MON_TAP_ID_ACT) >= 16u) && ((MON_TAP_ID_ACT) <= 16u), prm_MON_TAP_ID_ACT);
AZOS_STATIC_ASSERT(((MON_TAP_CTR_MASK) >= 1u) && ((MON_TAP_CTR_MASK) <= 255u), prm_MON_TAP_CTR_MASK);
AZOS_STATIC_ASSERT(((MON_TAP_F_DRIVEN) >= 1u) && ((MON_TAP_F_DRIVEN) <= 255u), prm_MON_TAP_F_DRIVEN);
AZOS_STATIC_ASSERT(((MON_TAP_F_BACKUP) >= 1u) && ((MON_TAP_F_BACKUP) <= 255u), prm_MON_TAP_F_BACKUP);
AZOS_STATIC_ASSERT(((MON_LINK_ACTS) >= 4u) && ((MON_LINK_ACTS) <= 4u), prm_MON_LINK_ACTS);
AZOS_STATIC_ASSERT(((MON_SYNC_TAP) >= 1u) && ((MON_SYNC_TAP) <= 255u), prm_MON_SYNC_TAP);
AZOS_STATIC_ASSERT(((MON_STS_BYTES) >= 4u) && ((MON_STS_BYTES) <= 4u), prm_MON_STS_BYTES);
AZOS_STATIC_ASSERT(((MON_STS_O_SEQ) >= 1u) && ((MON_STS_O_SEQ) <= 1u), prm_MON_STS_O_SEQ);
AZOS_STATIC_ASSERT(((MON_STS_O_FLAGS) >= 2u) && ((MON_STS_O_FLAGS) <= 2u), prm_MON_STS_O_FLAGS);
AZOS_STATIC_ASSERT(((MON_STS_O_CRC) >= 3u) && ((MON_STS_O_CRC) <= 3u), prm_MON_STS_O_CRC);
AZOS_STATIC_ASSERT(((MON_STS_HEARD_MASK) >= 1u) && ((MON_STS_HEARD_MASK) <= 255u), prm_MON_STS_HEARD_MASK);
AZOS_STATIC_ASSERT(((MON_STS_F_OK) >= 1u) && ((MON_STS_F_OK) <= 255u), prm_MON_STS_F_OK);
AZOS_STATIC_ASSERT(((MON_STS_F_TRIP) >= 1u) && ((MON_STS_F_TRIP) <= 255u), prm_MON_STS_F_TRIP);
AZOS_STATIC_ASSERT(((MON_SYNC_STS) >= 1u) && ((MON_SYNC_STS) <= 255u), prm_MON_SYNC_STS);
AZOS_STATIC_ASSERT(((MON_CRC_POLY) >= 1u) && ((MON_CRC_POLY) <= 255u), prm_MON_CRC_POLY);
AZOS_STATIC_ASSERT(((MON_CRC_INIT) >= 1u) && ((MON_CRC_INIT) <= 255u), prm_MON_CRC_INIT);
AZOS_STATIC_ASSERT(((MON_CRC_TOP) >= 1u) && ((MON_CRC_TOP) <= 255u), prm_MON_CRC_TOP);
AZOS_STATIC_ASSERT(((MON_RB_STALE_FRAMES) >= 1u) && ((MON_RB_STALE_FRAMES) <= 255u), prm_MON_RB_STALE_FRAMES);
AZOS_STATIC_ASSERT(((MON_RB_FROZEN_FRAMES) >= 1u) && ((MON_RB_FROZEN_FRAMES) <= 255u), prm_MON_RB_FROZEN_FRAMES);
AZOS_STATIC_ASSERT(((MON_LOG_N) >= 1u) && ((MON_LOG_N) <= 255u), prm_MON_LOG_N);
AZOS_STATIC_ASSERT(((MON_FAULT_CODES) >= 19u) && ((MON_FAULT_CODES) <= 32u), prm_MON_FAULT_CODES);
AZOS_STATIC_ASSERT(((MON_DETAIL_AXIS) >= 16u) && ((MON_DETAIL_AXIS) <= 16u), prm_MON_DETAIL_AXIS);
AZOS_STATIC_ASSERT(((MON_DETAIL_RESTORED) >= 255u) && ((MON_DETAIL_RESTORED) <= 255u), prm_MON_DETAIL_RESTORED);
AZOS_STATIC_ASSERT(((MON_DETAIL_NOT_OPEN) >= 1u) && ((MON_DETAIL_NOT_OPEN) <= 1u), prm_MON_DETAIL_NOT_OPEN);
AZOS_STATIC_ASSERT(((MON_DETAIL_OPEN) >= 2u) && ((MON_DETAIL_OPEN) <= 2u), prm_MON_DETAIL_OPEN);
AZOS_STATIC_ASSERT(((MON_DETAIL_TEST_OPEN) >= 3u) && ((MON_DETAIL_TEST_OPEN) <= 3u), prm_MON_DETAIL_TEST_OPEN);
AZOS_STATIC_ASSERT(((MON_DETAIL_TEST_CLOSE) >= 4u) && ((MON_DETAIL_TEST_CLOSE) <= 4u), prm_MON_DETAIL_TEST_CLOSE);
AZOS_STATIC_ASSERT(((MON_DETAIL_REF) >= 4u) && ((MON_DETAIL_REF) <= 4u), prm_MON_DETAIL_REF);
AZOS_STATIC_ASSERT(((MON_KAT_STICK_COLL) >= 15000) && ((MON_KAT_STICK_COLL) <= 15000), prm_MON_KAT_STICK_COLL);
AZOS_STATIC_ASSERT(((MON_KAT_STICK_LON) >= 6000) && ((MON_KAT_STICK_LON) <= 6000), prm_MON_KAT_STICK_LON);
AZOS_STATIC_ASSERT(((MON_KAT_STICK_LAT) >= (-3000)) && ((MON_KAT_STICK_LAT) <= (-3000)), prm_MON_KAT_STICK_LAT);
AZOS_STATIC_ASSERT(((MON_KAT_STICK_PED) >= 9000) && ((MON_KAT_STICK_PED) <= 9000), prm_MON_KAT_STICK_PED);
AZOS_STATIC_ASSERT(((MON_KAT_RATE_P) >= 500) && ((MON_KAT_RATE_P) <= 500), prm_MON_KAT_RATE_P);
AZOS_STATIC_ASSERT(((MON_KAT_RATE_Q) >= (-800)) && ((MON_KAT_RATE_Q) <= (-800)), prm_MON_KAT_RATE_Q);
AZOS_STATIC_ASSERT(((MON_KAT_RATE_R) >= 250) && ((MON_KAT_RATE_R) <= 250), prm_MON_KAT_RATE_R);
AZOS_STATIC_ASSERT(((MON_KAT_EXP_COLL) >= 16383) && ((MON_KAT_EXP_COLL) <= 16383), prm_MON_KAT_EXP_COLL);
AZOS_STATIC_ASSERT(((MON_KAT_EXP_LON) >= (-637)) && ((MON_KAT_EXP_LON) <= (-637)), prm_MON_KAT_EXP_LON);
AZOS_STATIC_ASSERT(((MON_KAT_EXP_LAT) >= (-3683)) && ((MON_KAT_EXP_LAT) <= (-3683)), prm_MON_KAT_EXP_LAT);
AZOS_STATIC_ASSERT(((MON_KAT_EXP_PED) >= 4477) && ((MON_KAT_EXP_PED) <= 4477), prm_MON_KAT_EXP_PED);
AZOS_STATIC_ASSERT(((MON_KAT_SERVO_FWD) >= 4000) && ((MON_KAT_SERVO_FWD) <= 4000), prm_MON_KAT_SERVO_FWD);
AZOS_STATIC_ASSERT(((MON_KAT_SERVO_LEFT) >= 9000) && ((MON_KAT_SERVO_LEFT) <= 9000), prm_MON_KAT_SERVO_LEFT);
AZOS_STATIC_ASSERT(((MON_KAT_SERVO_RIGHT) >= (-2000)) && ((MON_KAT_SERVO_RIGHT) <= (-2000)), prm_MON_KAT_SERVO_RIGHT);
AZOS_STATIC_ASSERT(((MON_KAT_SERVO_TAIL) >= (-5000)) && ((MON_KAT_SERVO_TAIL) <= (-5000)), prm_MON_KAT_SERVO_TAIL);
AZOS_STATIC_ASSERT(((MON_KAT_EXP_UCOLL) >= 19300) && ((MON_KAT_EXP_UCOLL) <= 19300), prm_MON_KAT_EXP_UCOLL);
AZOS_STATIC_ASSERT(((MON_KAT_EXP_ULON) >= (-1250)) && ((MON_KAT_EXP_ULON) <= (-1250)), prm_MON_KAT_EXP_ULON);
AZOS_STATIC_ASSERT(((MON_KAT_EXP_ULAT) >= 13750) && ((MON_KAT_EXP_ULAT) <= 13750), prm_MON_KAT_EXP_ULAT);
AZOS_STATIC_ASSERT(((MON_KAT_EXP_UPED) >= (-5000)) && ((MON_KAT_EXP_UPED) <= (-5000)), prm_MON_KAT_EXP_UPED);
AZOS_STATIC_ASSERT(((MON_KAT_MED_A) >= 7) && ((MON_KAT_MED_A) <= 7), prm_MON_KAT_MED_A);
AZOS_STATIC_ASSERT(((MON_KAT_MED_B) >= (-3)) && ((MON_KAT_MED_B) <= (-3)), prm_MON_KAT_MED_B);
AZOS_STATIC_ASSERT(((MON_KAT_MED_C) >= 12) && ((MON_KAT_MED_C) <= 12), prm_MON_KAT_MED_C);
AZOS_STATIC_ASSERT(((MON_KAT_EXP_MED) >= 7) && ((MON_KAT_EXP_MED) <= 7), prm_MON_KAT_EXP_MED);

#endif /* MON_PARAMS_H */
