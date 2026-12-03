/* GENERATED from params/bcu.ini by tools/gen_params.py - do not edit. */
/**
 * @file bcu_params.h
 * @brief Parameters of the backup control unit (apps/backup): frame, sensor scaling and checks, the
 *        fixed gains of its direct law, mixing, trim, engagement logic and the backup link frames.
 *
 * The backup control unit computes in integers only. Axis and servo values are Q15
 * (BCU_Q15_ONE is 1.0); a gain G is stored as G x 256 and applied as (value x gain) >> 8. Design:
 * docs/design/backup-fcs.md.
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/bcu.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-BCU-001 bcu_params.h shall define each parameter of params/bcu.ini with the value
 *      and type written there, and the compilation shall stop when an integer parameter is outside
 *      its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef BCU_PARAMS_H
#define BCU_PARAMS_H

#include "azos/azos_types.h"

/* ---- Frame and number formats ---------------------------------------------------------------- */

/**
 * Frame of the backup control unit (200 Hz), us.
 *
 * eight 625 us ticks of the simulator; not the 6.25 ms frame of the primary lanes, so the two never
 * share a timing error. Valid range 1000 .. 20000 us. Source: design: docs/design/backup-fcs.md
 * section 3.
 */
#define BCU_FRAME_US 5000u

/**
 * BCU_FRAME_US in milliseconds, for the time stamp of fault records, ms.
 *
 * unit conversion. Valid range 1 .. 20 ms. Source: design: docs/design/backup-fcs.md section 3.
 */
#define BCU_FRAME_MS 5u

/**
 * Full scale of an axis or servo value (1.0 in Q15).
 *
 * largest 16-bit value. Valid range 32767 .. 32767. Source: definition.
 */
#define BCU_Q15_ONE 32767

/**
 * Half of full scale: the middle of the collective.
 *
 * definition. Valid range 16384 .. 16384. Source: definition.
 */
#define BCU_Q15_HALF 16384

/**
 * A gain of 1: gains are stored times this.
 *
 * a resolution of 1/256. Valid range 256 .. 256. Source: design: docs/design/backup-fcs.md section
 * 3.
 */
#define BCU_GAIN_ONE 256

/**
 * Two: the servos of a pair, the factor of a mean of two.
 *
 * definition. Valid range 2 .. 2. Source: definition.
 */
#define BCU_PAIR 2

/**
 * Actuators: FWD, LEFT, RIGHT, TAIL, count.
 *
 * three swashplate servos and the tail rotor actuator. Valid range 4 .. 4 count. Source: design:
 * docs/design/actuators-mce.md section 1.
 */
#define BCU_LINK_ACTS 4u

/**
 * Bits per byte, bits.
 *
 * definition. Valid range 8 .. 8 bits. Source: definition.
 */
#define BCU_BYTE_BITS 8u

/**
 * Mask of one byte.
 *
 * definition. Valid range 0xFF .. 0xFF. Source: definition.
 */
#define BCU_BYTE_MASK 0xFFu

/**
 * Motor control electronics channels per actuator, count.
 *
 * one per primary lane (docs/design/actuators-mce.md). Valid range 3 .. 3 count. Source: design:
 * docs/design/actuators-mce.md section 1.
 */
#define BCU_MCE_CH 3u

/* ---- Sensors --------------------------------------------------------------------------------- */

/**
 * Counts of the backup rate gyros per deg/s, 1/(deg/s).
 *
 * 0.02 deg/s per count, +-600 deg/s in +-30000 counts; no gyro chosen. Valid range 1 .. 1000
 * 1/(deg/s). Source: assumed. Status: assumed.
 */
#define BCU_GYRO_LSB_PER_DPS 50

/**
 * Gyro count at or beyond which a rate is at the end of its range, counts.
 *
 * above the +-30000 counts of the measuring range. Valid range 1000 .. 32767 counts. Source:
 * assumed. Status: assumed.
 */
#define BCU_GYRO_SAT 32000

/**
 * Counts of the backup inceptor sensors at full travel, counts.
 *
 * leaves room above full travel to tell an open or shorted sensor (it reads the end of the
 * converter) from a stick on its stop. Valid range 1000 .. 32767 counts. Source: assumed. Status:
 * assumed.
 */
#define BCU_INCEPT_FS 30000

/**
 * Counts beyond full travel still taken as valid, counts.
 *
 * 5 % of travel for rigging and sensor tolerance. Valid range 0 .. 2767 counts. Source: assumed.
 * Status: assumed.
 */
#define BCU_INCEPT_TOL 1500

/**
 * Frames without a new sample after which a sensor is stale (20 ms), frames.
 *
 * the gyros and the inceptor converter give a new sample in every frame; four frames is beyond any
 * jitter. Valid range 1 .. 255 frames. Source: design: docs/design/backup-fcs.md section 3.
 */
#define BCU_STALE_FRAMES 4u

/* ---- Direct law with rate damping (fixed gains, as gain x 256) ------------------------------- */

/**
 * Stick and pedal gain: axis per unit of inceptor travel, 1/256.
 *
 * 0.6 of the axis travel at full inceptor travel, as the direct law of the primary lanes
 * (CLAW_KDIR), times 32767 / 30000 for the sensor scaling. Valid range 0 .. 32767 1/256. Source:
 * design: docs/design/backup-fcs.md section 4.
 */
#define BCU_KS 168

/**
 * Pitch rate damping: longitudinal axis (Q15) per gyro count, 1/256.
 *
 * 0.5 s/rad as the direct law of the primary lanes (CLAW_KQD): 0.5 x 32767 / (50 x 57.296) x 256.
 * Valid range 0 .. 32767 1/256. Source: design: docs/design/backup-fcs.md section 4.
 */
#define BCU_KQ 1464

/**
 * Roll rate damping: lateral axis (Q15) per gyro count, 1/256.
 *
 * 0.3 s/rad (CLAW_KPD). Valid range 0 .. 32767 1/256. Source: design: docs/design/backup-fcs.md
 * section 4.
 */
#define BCU_KP 878

/**
 * Yaw rate damping: pedal axis (Q15) per gyro count, 1/256.
 *
 * 0.5 s/rad (CLAW_KRD). Valid range 0 .. 32767 1/256. Source: design: docs/design/backup-fcs.md
 * section 4.
 */
#define BCU_KR 1464

/**
 * Collective to pedal feedforward: pedal per unit of collective above the middle, 1/256.
 *
 * 0.6 (CLAW_KPED_FF): the tail rotor follows the torque when the lever moves. Valid range 0 ..
 * 32767 1/256. Source: design: docs/design/backup-fcs.md section 4.
 */
#define BCU_KFF 154

/**
 * Servo travel used by the collective (0.6), Q15.
 *
 * the geometry of the swashplate: the same number as the primary mixing (CLAW_MIX_COLL), written
 * again here. Valid range 0 .. 32767 Q15. Source: design: docs/design/control-law-design.md section
 * 5 (mixing).
 */
#define BCU_MIX_COLL 19660

/**
 * Servo travel used by the cyclic (0.4), Q15.
 *
 * the geometry of the swashplate (CLAW_MIX_CYC). Valid range 0 .. 32767 Q15. Source: design:
 * docs/design/control-law-design.md section 5 (mixing).
 */
#define BCU_MIX_CYC 13107

/**
 * Trim follow-up while in standby: the trim moves by 1 / this of its error per frame, frames.
 *
 * a time constant of 512 frames, 2.56 s: long against a manoeuvre, short against a change of flight
 * condition. Valid range 1 .. 32767 frames. Source: design: docs/design/backup-fcs.md section 4.
 */
#define BCU_TRIM_DIV 512

/**
 * Scale of the trim states: a trim is kept as Q15 times this.
 *
 * so that the follow-up has a dead band of 2 counts of Q15 and not of 512. Valid range 1 .. 32767.
 * Source: design: docs/design/backup-fcs.md section 4.
 */
#define BCU_TRIM_ONE 256

/* ---- Engagement ------------------------------------------------------------------------------ */

/**
 * Frames with every actuator driven by a primary lane before automatic engagement is armed (1 s),
 * frames.
 *
 * the unit does not engage at power-up, before the primary lanes have engaged. Valid range 1 ..
 * 65535 frames. Source: design: docs/design/backup-fcs.md section 3.
 */
#define BCU_ARM_FRAMES 200u

/**
 * Frames with no actuator driven by a primary lane before the unit engages by itself (50 ms),
 * frames.
 *
 * longer than the 25 ms a motor control channel waits for its lane (its command timeout), shorter
 * than the 200 ms after which a lane reports ACT NO CHANNEL. Valid range 1 .. 65535 frames. Source:
 * design: docs/design/backup-fcs.md section 3.
 */
#define BCU_ENGAGE_FRAMES 10u

/**
 * Frames without a valid status frame after which a channel is not heard (25 ms), frames.
 *
 * five status intervals. Valid range 1 .. 255 frames. Source: design: docs/design/backup-fcs.md
 * section 3.
 */
#define BCU_LINK_TIMEOUT_FRAMES 5u

/**
 * Frames the guarded switch must be closed (20 ms), frames.
 *
 * contact bounce. Valid range 1 .. 255 frames. Source: design: docs/design/backup-fcs.md section 3.
 */
#define BCU_SWITCH_FRAMES 4u

/**
 * Frames the guarded switch must read differently at the unit and at the MCE channels before it is
 * reported (200 ms), frames.
 *
 * longer than the 20 ms of the engagement and than a status frame cycle. Valid range 2 .. 2000
 * frames. Source: design: docs/design/backup-fcs.md section 3.
 */
#define BCU_SWITCH_DIS_FRAMES 40u

/**
 * Frames the reset discrete must be closed on the ground (0.5 s), frames.
 *
 * a deliberate press. Valid range 1 .. 65535 frames. Source: design: docs/design/backup-fcs.md
 * section 3.
 */
#define BCU_RESET_FRAMES 100u

/**
 * Command frames that carry the reset flag after a reset (50 ms), frames.
 *
 * every channel takes it even with frames lost. Valid range 1 .. 255 frames. Source: design:
 * docs/design/backup-fcs.md section 3.
 */
#define BCU_RESET_SEND_FRAMES 10u

/* ---- Input and monitor robustness (docs/design/robustness.md) -------------------------------- */

/**
 * Frames the weight-on-wheels discrete must read a new state, in a row, before the unit takes it
 * (100 ms), frames.
 *
 * the oleo switch bounces at touchdown and in ground resonance for some tens of ms; 100 ms is
 * longer than that and short against the 50 ms + 1 s the automatic engagement needs anyway. The
 * unit starts on the ground: a restart in flight confirms airborne after 100 ms, well inside the 1
 * s of arming. Valid range 1 .. 255 frames. Source: design: docs/design/robustness.md section 3.
 */
#define BCU_WOW_FRAMES 20u

/**
 * Frames in a row with a gyro sample out of range or with a failure status, or an inceptor position
 * out of range, before the sensor is failed and its fault reported (20 ms), frames.
 *
 * as BCU_STALE_FRAMES: one bad sample is held, not acted on; four in a row is a failure, still
 * short against the 0.2 s a held rate or stick matters in. Valid range 1 .. 255 frames. Source:
 * design: docs/design/robustness.md section 3.
 */
#define BCU_SEN_BAD_FRAMES 4u

/**
 * Frames in a row without the condition before a failed gyro set is used again, and before any
 * fault indication of the unit clears (200 ms), frames.
 *
 * ten times the set time: an intermittent sensor or link does not switch the rate damping or the
 * fault output on and off at the frame rate (a fault output that chatters makes the backup
 * available and unavailable to the MCE every few frames). Valid range 1 .. 2000 frames. Source:
 * design: docs/design/robustness.md section 3.
 */
#define BCU_SEN_OK_FRAMES 40u

/**
 * Failures of the gyro set after which it stays failed until the unit is powered again, count.
 *
 * a gyro set that fails and recovers again and again gives the pilot a law whose damping comes and
 * goes; after the third time the unit flies without damping rather than with an intermittent one.
 * Valid range 1 .. 255 count. Source: design: docs/design/robustness.md section 3.
 */
#define BCU_GYRO_TRIPS 3u

/**
 * Change of an inceptor position in one frame beyond which the sample is held until the next one
 * confirms it (10 % of travel in 5 ms), counts.
 *
 * a hand moves a stick through its full travel in no less than about 0.2 s (750 counts per frame);
 * 3000 counts per frame is four times that, so only a spike or a step of the sensor is held. Valid
 * range 1 .. 60000 counts. Source: design: docs/design/robustness.md section 3.
 */
#define BCU_INCEPT_JUMP 3000

/**
 * Window over which the held inceptor samples are counted (1 s), frames.
 *
 * the window of the primary lanes' spike monitor (FCP_SPIKE_WINDOW). Valid range 1 .. 65535 frames.
 * Source: design: docs/design/robustness.md section 3.
 */
#define BCU_SPIKE_WINDOW 200u

/**
 * More held inceptor samples than this in a window: intermittent inceptor sensor, count.
 *
 * the limit of the primary lanes' spike monitor (FCP_SPIKE_MAX). Valid range 1 .. 65535 count.
 * Source: design: docs/design/robustness.md section 3.
 */
#define BCU_SPIKE_MAX 8u

/**
 * Frames in a row in which a status frame is refused before the backup link fault is reported (20
 * ms), frames.
 *
 * a single refused frame is noise on a serial link and is simply not used; a channel that sends
 * only bad frames is reported in 20 ms. Valid range 1 .. 255 frames. Source: design:
 * docs/design/robustness.md section 3.
 */
#define BCU_LINK_BAD_FRAMES 4u

/**
 * Frames the BACKUP RESET discrete is closed without a break before it is reported stuck (5 s),
 * frames.
 *
 * as a stuck cockpit button of the lanes (FCP_BTN_STUCK): a press is a fraction of a second. Valid
 * range 1 .. 65535 frames. Source: design: docs/design/robustness.md section 3.
 */
#define BCU_RESET_STUCK_FRAMES 1000u

/**
 * Frames a heard MCE channel may still report backup mode with the unit in standby, after the reset
 * flag, before the hand-back is reported failed (200 ms), frames.
 *
 * a channel leaves backup mode at the first frame with the reset flag (IR-MCE-05) and says so in
 * its next status frame; 200 ms covers the ten frames of the flag and the link timeout four times.
 * Valid range 1 .. 2000 frames. Source: design: docs/design/robustness.md section 3.
 */
#define BCU_HANDBACK_FRAMES 40u

/**
 * Frames after the start of the unit in which it takes the engagement back from the MCE channels (1
 * s), frames.
 *
 * a unit that restarts while engaged (watchdog, power interrupt) finds every actuator in backup
 * mode and none driven by a lane: the MCE stand by until it sends engaged frames again. 1 s covers
 * the link timeout and the 50 ms of BCU_ENGAGE_FRAMES many times; after it, only the reset on the
 * ground takes the channels out of backup mode. Valid range 1 .. 65535 frames. Source: design:
 * docs/design/robustness.md section 3.
 */
#define BCU_RESUME_FRAMES 200u

/**
 * Frames in a row with every actuator latched in backup mode and none driven by a lane before a
 * unit that has just started takes the engagement back (20 ms), frames.
 *
 * the rams are not driven while the unit is away and drift under their loads (0.065 of the half
 * stroke at the tail in 141 ms in the hover), so every frame counts. The 50 ms of BCU_ENGAGE_FRAMES
 * are there to outlast the 25 ms an MCE channel waits for its lane; here the channels are latched,
 * which is not a matter of timing. Four frames, as for the guarded switch: one, two or three status
 * frames that pass their CRC with wrong flags, from all twelve channels at once, engage nothing.
 * Valid range 2 .. 200 frames. Source: design: docs/design/robustness.md section 3.
 */
#define BCU_RESUME_CONFIRM_FRAMES 4u

/* ---- Discretes ------------------------------------------------------------------------------- */

/**
 * Discrete input: guarded BACKUP FCS switch closed.
 *
 * bit 0. Valid range 1 .. 255. Source: icd: docs/icd/avionics-buses.md section 11 (backup link).
 */
#define BCU_DIN_SWITCH 0x01u

/**
 * Discrete input: weight on wheels (the unit's own switch).
 *
 * bit 1. Valid range 1 .. 255. Source: icd: docs/icd/avionics-buses.md section 11 (backup link).
 */
#define BCU_DIN_WOW 0x02u

/**
 * Discrete input: BACKUP RESET pressed.
 *
 * bit 2. Valid range 1 .. 255. Source: icd: docs/icd/avionics-buses.md section 11 (backup link).
 */
#define BCU_DIN_RESET 0x04u

/**
 * Discrete output: backup engaged (BACKUP FCS warning and master warning).
 *
 * bit 0. Valid range 1 .. 255. Source: icd: docs/icd/avionics-buses.md section 11 (backup link).
 */
#define BCU_DOUT_ENGAGED 0x01u

/**
 * Discrete output: the unit has an active fault.
 *
 * bit 1. Valid range 1 .. 255. Source: icd: docs/icd/avionics-buses.md section 11 (backup link).
 */
#define BCU_DOUT_FAULT 0x02u

/* ---- Backup link frames (RS-422, one command frame per 5 ms to every channel, one status frame back from each) ---- */

/**
 * Length of the command frame, bytes.
 *
 * sync, sequence, flags, four positions of 2 bytes, CRC. Valid range 12 .. 12 bytes. Source: icd:
 * docs/icd/avionics-buses.md section 11 (backup link).
 */
#define BCU_CMD_BYTES 12u

/**
 * Length of a status frame, bytes.
 *
 * sync, identity, sequence, flags, position of 2 bytes, CRC. Valid range 7 .. 7 bytes. Source: icd:
 * docs/icd/avionics-buses.md section 11 (backup link).
 */
#define BCU_STS_BYTES 7u

/**
 * First byte of a command frame.
 *
 * a value with mixed bits. Valid range 0 .. 255. Source: icd: docs/icd/avionics-buses.md section 11
 * (backup link).
 */
#define BCU_SYNC_CMD 0xB5u

/**
 * First byte of a status frame.
 *
 * the nibbles of the command sync swapped. Valid range 0 .. 255. Source: icd:
 * docs/icd/avionics-buses.md section 11 (backup link).
 */
#define BCU_SYNC_STS 0x5Bu

/**
 * Command frame: offset of the sequence number.
 *
 * frame layout. Valid range 1 .. 1. Source: icd: docs/icd/avionics-buses.md section 11 (backup
 * link).
 */
#define BCU_CMD_O_SEQ 1u

/**
 * Command frame: offset of the flags.
 *
 * frame layout. Valid range 2 .. 2. Source: icd: docs/icd/avionics-buses.md section 11 (backup
 * link).
 */
#define BCU_CMD_O_FLAGS 2u

/**
 * Command frame: offset of the first position (FWD, LEFT, RIGHT, TAIL, 2 bytes each, most
 * significant first).
 *
 * frame layout. Valid range 3 .. 3. Source: icd: docs/icd/avionics-buses.md section 11 (backup
 * link).
 */
#define BCU_CMD_O_POS 3u

/**
 * Command frame: offset of the CRC.
 *
 * frame layout. Valid range 11 .. 11. Source: icd: docs/icd/avionics-buses.md section 11 (backup
 * link).
 */
#define BCU_CMD_O_CRC 11u

/**
 * Command flag: the backup is engaged.
 *
 * bit 0. Valid range 1 .. 255. Source: icd: docs/icd/avionics-buses.md section 11 (backup link).
 */
#define BCU_CMD_F_ENGAGE 0x01u

/**
 * Command flag: reset on the ground, go back to the lanes.
 *
 * bit 1. Valid range 1 .. 255. Source: icd: docs/icd/avionics-buses.md section 11 (backup link).
 */
#define BCU_CMD_F_RESET 0x02u

/**
 * Command flag: the unit has an active sensor or link fault (it is degraded).
 *
 * bit 2. Valid range 1 .. 255. Source: icd: docs/icd/avionics-buses.md section 11 (backup link).
 */
#define BCU_CMD_F_FAULT 0x04u

/**
 * Status frame: offset of the identity (actuator x 4 + channel).
 *
 * frame layout. Valid range 1 .. 1. Source: icd: docs/icd/avionics-buses.md section 11 (backup
 * link).
 */
#define BCU_STS_O_ID 1u

/**
 * Status frame: offset of the sequence number.
 *
 * frame layout. Valid range 2 .. 2. Source: icd: docs/icd/avionics-buses.md section 11 (backup
 * link).
 */
#define BCU_STS_O_SEQ 2u

/**
 * Status frame: offset of the flags.
 *
 * frame layout. Valid range 3 .. 3. Source: icd: docs/icd/avionics-buses.md section 11 (backup
 * link).
 */
#define BCU_STS_O_FLAGS 3u

/**
 * Status frame: offset of the ram position (2 bytes, most significant first).
 *
 * frame layout. Valid range 4 .. 4. Source: icd: docs/icd/avionics-buses.md section 11 (backup
 * link).
 */
#define BCU_STS_O_POS 4u

/**
 * Status frame: offset of the CRC.
 *
 * frame layout. Valid range 6 .. 6. Source: icd: docs/icd/avionics-buses.md section 11 (backup
 * link).
 */
#define BCU_STS_O_CRC 6u

/**
 * Status identity: actuator x this + channel.
 *
 * frame layout. Valid range 4 .. 4. Source: icd: docs/icd/avionics-buses.md section 11 (backup
 * link).
 */
#define BCU_STS_ID_ACT 4u

/**
 * Status flag: the primary lane of the channel drives it (relay closed, fresh commands, no channel
 * failure).
 *
 * bit 0. Valid range 1 .. 255. Source: icd: docs/icd/avionics-buses.md section 11 (backup link).
 */
#define BCU_STS_F_LANE 0x01u

/**
 * Status flag: the channel is in backup mode (it follows the backup link).
 *
 * bit 1. Valid range 1 .. 255. Source: icd: docs/icd/avionics-buses.md section 11 (backup link).
 */
#define BCU_STS_F_BACKUP 0x02u

/**
 * Status flag: the channel has a latched hardware failure.
 *
 * bit 2. Valid range 1 .. 255. Source: icd: docs/icd/avionics-buses.md section 11 (backup link).
 */
#define BCU_STS_F_FAILED 0x04u

/**
 * Status flag: the channel sees the guarded switch closed.
 *
 * bit 3. Valid range 1 .. 255. Source: icd: docs/icd/avionics-buses.md section 11 (backup link).
 */
#define BCU_STS_F_SWITCH 0x08u

/**
 * Status flag: the channel is latched in backup mode, whether its power stage is on (it follows the
 * backup link) or it stands by waiting for engaged frames.
 *
 * bit 4, added in revision 2 of the status frame (review finding R1-001): BCU_STS_F_BACKUP is set
 * only while the power stage is on, so a unit that restarted while engaged could not see that the
 * channels wait for it. Valid range 1 .. 255. Source: icd: docs/icd/avionics-buses.md section 11
 * (backup link).
 */
#define BCU_STS_F_LATCH 0x10u

/**
 * Polynomial of the frame CRC-8 (x^8 + x^7 + x^4 + x^3 + x + 1), most significant bit first.
 *
 * not the polynomial of the end-to-end protection of the primary buses. Valid range 1 .. 255.
 * Source: icd: docs/icd/avionics-buses.md section 11 (backup link).
 */
#define BCU_CRC_POLY 0x9Bu

/**
 * Start value of the frame CRC-8.
 *
 * a frame of zeros does not pass. Valid range 0 .. 255. Source: icd: docs/icd/avionics-buses.md
 * section 11 (backup link).
 */
#define BCU_CRC_INIT 0xFFu

/**
 * Most significant bit of the CRC register.
 *
 * definition. Valid range 0x80 .. 0x80. Source: definition.
 */
#define BCU_CRC_TOP 0x80u

/* ---- Self-test: known answers, frame clock, restarts (docs/design/backup-fcs.md section 10) ---- */

/**
 * Known-answer test: lever at 0.7 of its travel, counts.
 *
 * worked out by hand with the integer rules of the C language (truncating division); every term of
 * the law, the mixing and its inverse is exercised, the cyclic and pedal terms with both signs.
 * Valid range 21000 .. 21000 counts. Source: design: docs/design/backup-fcs.md section 10.
 */
#define BCU_KAT_STICK_COLL 21000

/**
 * Known-answer test: longitudinal stick, counts.
 *
 * see BCU_KAT_STICK_COLL. Valid range 9000 .. 9000 counts. Source: design:
 * docs/design/backup-fcs.md section 10.
 */
#define BCU_KAT_STICK_LON 9000

/**
 * Known-answer test: lateral stick, counts.
 *
 * see BCU_KAT_STICK_COLL. Valid range -12000 .. -12000 counts. Source: design:
 * docs/design/backup-fcs.md section 10.
 */
#define BCU_KAT_STICK_LAT (-12000)

/**
 * Known-answer test: pedals, counts.
 *
 * see BCU_KAT_STICK_COLL. Valid range 6000 .. 6000 counts. Source: design:
 * docs/design/backup-fcs.md section 10.
 */
#define BCU_KAT_STICK_PED 6000

/**
 * Known-answer test: roll rate (14 deg/s), counts.
 *
 * see BCU_KAT_STICK_COLL. Valid range 700 .. 700 counts. Source: design: docs/design/backup-fcs.md
 * section 10.
 */
#define BCU_KAT_RATE_P 700

/**
 * Known-answer test: pitch rate (-8 deg/s), counts.
 *
 * see BCU_KAT_STICK_COLL. Valid range -400 .. -400 counts. Source: design:
 * docs/design/backup-fcs.md section 10.
 */
#define BCU_KAT_RATE_Q (-400)

/**
 * Known-answer test: yaw rate (18 deg/s), counts.
 *
 * see BCU_KAT_STICK_COLL. Valid range 900 .. 900 counts. Source: design: docs/design/backup-fcs.md
 * section 10.
 */
#define BCU_KAT_RATE_R 900

/**
 * Known answer of bcu_law: collective, Q15.
 *
 * 21000 x 32767 / 30000 = 22936.9, truncated. Valid range 22936 .. 22936 Q15. Source: design:
 * docs/design/backup-fcs.md section 10.
 */
#define BCU_KAT_LAW_COLL 22936

/**
 * Known answer of bcu_law: longitudinal, Q15.
 *
 * (168 x 9000 + 1464 x -400) / 256 = 926400 / 256 = 3618.75, truncated. Valid range 3618 .. 3618
 * Q15. Source: design: docs/design/backup-fcs.md section 10.
 */
#define BCU_KAT_LAW_LON 3618

/**
 * Known answer of bcu_law: lateral, Q15.
 *
 * (168 x -12000 - 878 x 700) / 256 = -2630600 / 256 = -10275.8, truncated towards zero. Valid range
 * -10275 .. -10275 Q15. Source: design: docs/design/backup-fcs.md section 10.
 */
#define BCU_KAT_LAW_LAT (-10275)

/**
 * Known answer of bcu_law: pedal, Q15.
 *
 * (168 x 6000 - 1464 x 900 - 154 x (22936 - 16384)) / 256 = -1318608 / 256 = -5150.8, truncated
 * towards zero. Valid range -5150 .. -5150 Q15. Source: design: docs/design/backup-fcs.md section
 * 10.
 */
#define BCU_KAT_LAW_PED (-5150)

/**
 * Known answer of bcu_mix of the law's answers: forward servo, Q15.
 *
 * z0 = 19660 x (2 x 22936 - 32767) / 32767 = 7862; 13107 x 3618 / 32767 = 1447; 7862 - 1447. Valid
 * range 6415 .. 6415 Q15. Source: design: docs/design/backup-fcs.md section 10.
 */
#define BCU_KAT_MIX_FWD 6415

/**
 * Known answer of bcu_mix: left servo, Q15.
 *
 * 13107 x -10275 / 32767 = -4110; 7862 - 4110. Valid range 3752 .. 3752 Q15. Source: design:
 * docs/design/backup-fcs.md section 10.
 */
#define BCU_KAT_MIX_LEFT 3752

/**
 * Known answer of bcu_mix: right servo, Q15.
 *
 * 7862 + 4110. Valid range 11972 .. 11972 Q15. Source: design: docs/design/backup-fcs.md section
 * 10.
 */
#define BCU_KAT_MIX_RIGHT 11972

/**
 * Known answer of bcu_mix: tail servo, Q15.
 *
 * the pedal axis. Valid range -5150 .. -5150 Q15. Source: design: docs/design/backup-fcs.md section
 * 10.
 */
#define BCU_KAT_MIX_TAIL (-5150)

/**
 * Known answer of bcu_unmix of the mixed servos: collective, Q15.
 *
 * z0 = (3752 + 11972) / 2 = 7862; 7862 x 16384 / 19660 = 6551; 6551 + 16384 (one count below the
 * law's answer: the two truncations). Valid range 22935 .. 22935 Q15. Source: design:
 * docs/design/backup-fcs.md section 10.
 */
#define BCU_KAT_UNMIX_COLL 22935

/**
 * Known answer of bcu_unmix: longitudinal, Q15.
 *
 * (7862 - 6415) x 16384 / 6553 = 3617.8, truncated. Valid range 3617 .. 3617 Q15. Source: design:
 * docs/design/backup-fcs.md section 10.
 */
#define BCU_KAT_UNMIX_LON 3617

/**
 * Known answer of bcu_unmix: lateral, Q15.
 *
 * (3752 - 11972) x 16384 / 13107 = -10275.2, truncated towards zero. Valid range -10275 .. -10275
 * Q15. Source: design: docs/design/backup-fcs.md section 10.
 */
#define BCU_KAT_UNMIX_LAT (-10275)

/**
 * Known answer of bcu_unmix: pedal, Q15.
 *
 * the tail servo. Valid range -5150 .. -5150 Q15. Source: design: docs/design/backup-fcs.md section
 * 10.
 */
#define BCU_KAT_UNMIX_PED (-5150)

/**
 * Counts of the watchdog's independent 1 MHz oscillator in one frame, counts.
 *
 * 1 MHz x 5 ms. Valid range 1 .. 65535 counts. Source: design: docs/design/backup-fcs.md section
 * 10. Status: assumed.
 */
#define BCU_OSC_PER_FRAME 5000u

/**
 * Tolerance of the counts in one frame (10 %), counts.
 *
 * far above the jitter of the frame start and the tolerance of two crystals; a frame 10 % long or
 * short changes the trim follow-up and every confirmation time by 10 % and the damping not at all,
 * so the law flies the same inside it. Valid range 0 .. 5000 counts. Source: design:
 * docs/design/backup-fcs.md section 10. Status: assumed.
 */
#define BCU_OSC_TOL 500u

/**
 * Restarts the unit allows its watchdog, in all since power-up, while it stands by, count.
 *
 * one restart clears a single upset; a unit that stops a second time is not fit to be a backup and
 * stays stopped with its fault output set (no restart loop). Valid range 0 .. 255 count. Source:
 * design: docs/design/backup-fcs.md section 10.
 */
#define BCU_RESTARTS_STANDBY 1u

/**
 * Restarts the unit allows its watchdog, in all since power-up, while it is engaged or about to
 * take the engagement back, count.
 *
 * nothing else flies the aircraft, so a restart is tried more than once; each must pass the
 * self-test before a frame is sent. Three is a small number that still ends: beyond it a recovery
 * is not credible. Valid range 1 .. 255 count. Source: design: docs/design/backup-fcs.md section
 * 10. Status: assumed.
 */
#define BCU_RESTARTS_ENGAGED 3u

/* ---- Fault log ------------------------------------------------------------------------------- */

/**
 * Fault records kept (the oldest is overwritten), records.
 *
 * one of each code and room to spare. Valid range 4 .. 255 records. Source: assumed. Status:
 * assumed.
 */
#define BCU_LOG_N 16u

/**
 * Fault codes tracked as active (one bit each), count.
 *
 * the codes of faults/bcu.ini fit a 32-bit word. Valid range 13 .. 32 count. Source: design:
 * docs/design/backup-fcs.md section 3.
 */
#define BCU_FAULT_CODES 32u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((BCU_FRAME_US) >= 1000u) && ((BCU_FRAME_US) <= 20000u), prm_BCU_FRAME_US);
AZOS_STATIC_ASSERT(((BCU_FRAME_MS) >= 1u) && ((BCU_FRAME_MS) <= 20u), prm_BCU_FRAME_MS);
AZOS_STATIC_ASSERT(((BCU_Q15_ONE) >= 32767) && ((BCU_Q15_ONE) <= 32767), prm_BCU_Q15_ONE);
AZOS_STATIC_ASSERT(((BCU_Q15_HALF) >= 16384) && ((BCU_Q15_HALF) <= 16384), prm_BCU_Q15_HALF);
AZOS_STATIC_ASSERT(((BCU_GAIN_ONE) >= 256) && ((BCU_GAIN_ONE) <= 256), prm_BCU_GAIN_ONE);
AZOS_STATIC_ASSERT(((BCU_PAIR) >= 2) && ((BCU_PAIR) <= 2), prm_BCU_PAIR);
AZOS_STATIC_ASSERT(((BCU_LINK_ACTS) >= 4u) && ((BCU_LINK_ACTS) <= 4u), prm_BCU_LINK_ACTS);
AZOS_STATIC_ASSERT(((BCU_BYTE_BITS) >= 8u) && ((BCU_BYTE_BITS) <= 8u), prm_BCU_BYTE_BITS);
AZOS_STATIC_ASSERT(((BCU_BYTE_MASK) >= (0xFF)) && ((BCU_BYTE_MASK) <= (0xFF)), prm_BCU_BYTE_MASK);
AZOS_STATIC_ASSERT(((BCU_MCE_CH) >= 3u) && ((BCU_MCE_CH) <= 3u), prm_BCU_MCE_CH);
AZOS_STATIC_ASSERT(((BCU_GYRO_LSB_PER_DPS) >= 1) && ((BCU_GYRO_LSB_PER_DPS) <= 1000), prm_BCU_GYRO_LSB_PER_DPS);
AZOS_STATIC_ASSERT(((BCU_GYRO_SAT) >= 1000) && ((BCU_GYRO_SAT) <= 32767), prm_BCU_GYRO_SAT);
AZOS_STATIC_ASSERT(((BCU_INCEPT_FS) >= 1000) && ((BCU_INCEPT_FS) <= 32767), prm_BCU_INCEPT_FS);
AZOS_STATIC_ASSERT(((BCU_INCEPT_TOL) >= 0) && ((BCU_INCEPT_TOL) <= 2767), prm_BCU_INCEPT_TOL);
AZOS_STATIC_ASSERT(((BCU_STALE_FRAMES) >= 1u) && ((BCU_STALE_FRAMES) <= 255u), prm_BCU_STALE_FRAMES);
AZOS_STATIC_ASSERT(((BCU_KS) >= 0) && ((BCU_KS) <= 32767), prm_BCU_KS);
AZOS_STATIC_ASSERT(((BCU_KQ) >= 0) && ((BCU_KQ) <= 32767), prm_BCU_KQ);
AZOS_STATIC_ASSERT(((BCU_KP) >= 0) && ((BCU_KP) <= 32767), prm_BCU_KP);
AZOS_STATIC_ASSERT(((BCU_KR) >= 0) && ((BCU_KR) <= 32767), prm_BCU_KR);
AZOS_STATIC_ASSERT(((BCU_KFF) >= 0) && ((BCU_KFF) <= 32767), prm_BCU_KFF);
AZOS_STATIC_ASSERT(((BCU_MIX_COLL) >= 0) && ((BCU_MIX_COLL) <= 32767), prm_BCU_MIX_COLL);
AZOS_STATIC_ASSERT(((BCU_MIX_CYC) >= 0) && ((BCU_MIX_CYC) <= 32767), prm_BCU_MIX_CYC);
AZOS_STATIC_ASSERT(((BCU_TRIM_DIV) >= 1) && ((BCU_TRIM_DIV) <= 32767), prm_BCU_TRIM_DIV);
AZOS_STATIC_ASSERT(((BCU_TRIM_ONE) >= 1) && ((BCU_TRIM_ONE) <= 32767), prm_BCU_TRIM_ONE);
AZOS_STATIC_ASSERT(((BCU_ARM_FRAMES) >= 1u) && ((BCU_ARM_FRAMES) <= 65535u), prm_BCU_ARM_FRAMES);
AZOS_STATIC_ASSERT(((BCU_ENGAGE_FRAMES) >= 1u) && ((BCU_ENGAGE_FRAMES) <= 65535u), prm_BCU_ENGAGE_FRAMES);
AZOS_STATIC_ASSERT(((BCU_LINK_TIMEOUT_FRAMES) >= 1u) && ((BCU_LINK_TIMEOUT_FRAMES) <= 255u), prm_BCU_LINK_TIMEOUT_FRAMES);
AZOS_STATIC_ASSERT(((BCU_SWITCH_FRAMES) >= 1u) && ((BCU_SWITCH_FRAMES) <= 255u), prm_BCU_SWITCH_FRAMES);
AZOS_STATIC_ASSERT(((BCU_SWITCH_DIS_FRAMES) >= 2u) && ((BCU_SWITCH_DIS_FRAMES) <= 2000u), prm_BCU_SWITCH_DIS_FRAMES);
AZOS_STATIC_ASSERT(((BCU_RESET_FRAMES) >= 1u) && ((BCU_RESET_FRAMES) <= 65535u), prm_BCU_RESET_FRAMES);
AZOS_STATIC_ASSERT(((BCU_RESET_SEND_FRAMES) >= 1u) && ((BCU_RESET_SEND_FRAMES) <= 255u), prm_BCU_RESET_SEND_FRAMES);
AZOS_STATIC_ASSERT(((BCU_WOW_FRAMES) >= 1u) && ((BCU_WOW_FRAMES) <= 255u), prm_BCU_WOW_FRAMES);
AZOS_STATIC_ASSERT(((BCU_SEN_BAD_FRAMES) >= 1u) && ((BCU_SEN_BAD_FRAMES) <= 255u), prm_BCU_SEN_BAD_FRAMES);
AZOS_STATIC_ASSERT(((BCU_SEN_OK_FRAMES) >= 1u) && ((BCU_SEN_OK_FRAMES) <= 2000u), prm_BCU_SEN_OK_FRAMES);
AZOS_STATIC_ASSERT(((BCU_GYRO_TRIPS) >= 1u) && ((BCU_GYRO_TRIPS) <= 255u), prm_BCU_GYRO_TRIPS);
AZOS_STATIC_ASSERT(((BCU_INCEPT_JUMP) >= 1) && ((BCU_INCEPT_JUMP) <= 60000), prm_BCU_INCEPT_JUMP);
AZOS_STATIC_ASSERT(((BCU_SPIKE_WINDOW) >= 1u) && ((BCU_SPIKE_WINDOW) <= 65535u), prm_BCU_SPIKE_WINDOW);
AZOS_STATIC_ASSERT(((BCU_SPIKE_MAX) >= 1u) && ((BCU_SPIKE_MAX) <= 65535u), prm_BCU_SPIKE_MAX);
AZOS_STATIC_ASSERT(((BCU_LINK_BAD_FRAMES) >= 1u) && ((BCU_LINK_BAD_FRAMES) <= 255u), prm_BCU_LINK_BAD_FRAMES);
AZOS_STATIC_ASSERT(((BCU_RESET_STUCK_FRAMES) >= 1u) && ((BCU_RESET_STUCK_FRAMES) <= 65535u), prm_BCU_RESET_STUCK_FRAMES);
AZOS_STATIC_ASSERT(((BCU_HANDBACK_FRAMES) >= 1u) && ((BCU_HANDBACK_FRAMES) <= 2000u), prm_BCU_HANDBACK_FRAMES);
AZOS_STATIC_ASSERT(((BCU_RESUME_FRAMES) >= 1u) && ((BCU_RESUME_FRAMES) <= 65535u), prm_BCU_RESUME_FRAMES);
AZOS_STATIC_ASSERT(((BCU_RESUME_CONFIRM_FRAMES) >= 2u) && ((BCU_RESUME_CONFIRM_FRAMES) <= 200u), prm_BCU_RESUME_CONFIRM_FRAMES);
AZOS_STATIC_ASSERT(((BCU_DIN_SWITCH) >= 1u) && ((BCU_DIN_SWITCH) <= 255u), prm_BCU_DIN_SWITCH);
AZOS_STATIC_ASSERT(((BCU_DIN_WOW) >= 1u) && ((BCU_DIN_WOW) <= 255u), prm_BCU_DIN_WOW);
AZOS_STATIC_ASSERT(((BCU_DIN_RESET) >= 1u) && ((BCU_DIN_RESET) <= 255u), prm_BCU_DIN_RESET);
AZOS_STATIC_ASSERT(((BCU_DOUT_ENGAGED) >= 1u) && ((BCU_DOUT_ENGAGED) <= 255u), prm_BCU_DOUT_ENGAGED);
AZOS_STATIC_ASSERT(((BCU_DOUT_FAULT) >= 1u) && ((BCU_DOUT_FAULT) <= 255u), prm_BCU_DOUT_FAULT);
AZOS_STATIC_ASSERT(((BCU_CMD_BYTES) >= 12u) && ((BCU_CMD_BYTES) <= 12u), prm_BCU_CMD_BYTES);
AZOS_STATIC_ASSERT(((BCU_STS_BYTES) >= 7u) && ((BCU_STS_BYTES) <= 7u), prm_BCU_STS_BYTES);
AZOS_STATIC_ASSERT((BCU_SYNC_CMD) <= 255u, prm_BCU_SYNC_CMD);
AZOS_STATIC_ASSERT((BCU_SYNC_STS) <= 255u, prm_BCU_SYNC_STS);
AZOS_STATIC_ASSERT(((BCU_CMD_O_SEQ) >= 1u) && ((BCU_CMD_O_SEQ) <= 1u), prm_BCU_CMD_O_SEQ);
AZOS_STATIC_ASSERT(((BCU_CMD_O_FLAGS) >= 2u) && ((BCU_CMD_O_FLAGS) <= 2u), prm_BCU_CMD_O_FLAGS);
AZOS_STATIC_ASSERT(((BCU_CMD_O_POS) >= 3u) && ((BCU_CMD_O_POS) <= 3u), prm_BCU_CMD_O_POS);
AZOS_STATIC_ASSERT(((BCU_CMD_O_CRC) >= 11u) && ((BCU_CMD_O_CRC) <= 11u), prm_BCU_CMD_O_CRC);
AZOS_STATIC_ASSERT(((BCU_CMD_F_ENGAGE) >= 1u) && ((BCU_CMD_F_ENGAGE) <= 255u), prm_BCU_CMD_F_ENGAGE);
AZOS_STATIC_ASSERT(((BCU_CMD_F_RESET) >= 1u) && ((BCU_CMD_F_RESET) <= 255u), prm_BCU_CMD_F_RESET);
AZOS_STATIC_ASSERT(((BCU_CMD_F_FAULT) >= 1u) && ((BCU_CMD_F_FAULT) <= 255u), prm_BCU_CMD_F_FAULT);
AZOS_STATIC_ASSERT(((BCU_STS_O_ID) >= 1u) && ((BCU_STS_O_ID) <= 1u), prm_BCU_STS_O_ID);
AZOS_STATIC_ASSERT(((BCU_STS_O_SEQ) >= 2u) && ((BCU_STS_O_SEQ) <= 2u), prm_BCU_STS_O_SEQ);
AZOS_STATIC_ASSERT(((BCU_STS_O_FLAGS) >= 3u) && ((BCU_STS_O_FLAGS) <= 3u), prm_BCU_STS_O_FLAGS);
AZOS_STATIC_ASSERT(((BCU_STS_O_POS) >= 4u) && ((BCU_STS_O_POS) <= 4u), prm_BCU_STS_O_POS);
AZOS_STATIC_ASSERT(((BCU_STS_O_CRC) >= 6u) && ((BCU_STS_O_CRC) <= 6u), prm_BCU_STS_O_CRC);
AZOS_STATIC_ASSERT(((BCU_STS_ID_ACT) >= 4u) && ((BCU_STS_ID_ACT) <= 4u), prm_BCU_STS_ID_ACT);
AZOS_STATIC_ASSERT(((BCU_STS_F_LANE) >= 1u) && ((BCU_STS_F_LANE) <= 255u), prm_BCU_STS_F_LANE);
AZOS_STATIC_ASSERT(((BCU_STS_F_BACKUP) >= 1u) && ((BCU_STS_F_BACKUP) <= 255u), prm_BCU_STS_F_BACKUP);
AZOS_STATIC_ASSERT(((BCU_STS_F_FAILED) >= 1u) && ((BCU_STS_F_FAILED) <= 255u), prm_BCU_STS_F_FAILED);
AZOS_STATIC_ASSERT(((BCU_STS_F_SWITCH) >= 1u) && ((BCU_STS_F_SWITCH) <= 255u), prm_BCU_STS_F_SWITCH);
AZOS_STATIC_ASSERT(((BCU_STS_F_LATCH) >= 1u) && ((BCU_STS_F_LATCH) <= 255u), prm_BCU_STS_F_LATCH);
AZOS_STATIC_ASSERT(((BCU_CRC_POLY) >= 1u) && ((BCU_CRC_POLY) <= 255u), prm_BCU_CRC_POLY);
AZOS_STATIC_ASSERT((BCU_CRC_INIT) <= 255u, prm_BCU_CRC_INIT);
AZOS_STATIC_ASSERT(((BCU_CRC_TOP) >= (0x80)) && ((BCU_CRC_TOP) <= (0x80)), prm_BCU_CRC_TOP);
AZOS_STATIC_ASSERT(((BCU_KAT_STICK_COLL) >= 21000) && ((BCU_KAT_STICK_COLL) <= 21000), prm_BCU_KAT_STICK_COLL);
AZOS_STATIC_ASSERT(((BCU_KAT_STICK_LON) >= 9000) && ((BCU_KAT_STICK_LON) <= 9000), prm_BCU_KAT_STICK_LON);
AZOS_STATIC_ASSERT(((BCU_KAT_STICK_LAT) >= (-12000)) && ((BCU_KAT_STICK_LAT) <= (-12000)), prm_BCU_KAT_STICK_LAT);
AZOS_STATIC_ASSERT(((BCU_KAT_STICK_PED) >= 6000) && ((BCU_KAT_STICK_PED) <= 6000), prm_BCU_KAT_STICK_PED);
AZOS_STATIC_ASSERT(((BCU_KAT_RATE_P) >= 700) && ((BCU_KAT_RATE_P) <= 700), prm_BCU_KAT_RATE_P);
AZOS_STATIC_ASSERT(((BCU_KAT_RATE_Q) >= (-400)) && ((BCU_KAT_RATE_Q) <= (-400)), prm_BCU_KAT_RATE_Q);
AZOS_STATIC_ASSERT(((BCU_KAT_RATE_R) >= 900) && ((BCU_KAT_RATE_R) <= 900), prm_BCU_KAT_RATE_R);
AZOS_STATIC_ASSERT(((BCU_KAT_LAW_COLL) >= 22936) && ((BCU_KAT_LAW_COLL) <= 22936), prm_BCU_KAT_LAW_COLL);
AZOS_STATIC_ASSERT(((BCU_KAT_LAW_LON) >= 3618) && ((BCU_KAT_LAW_LON) <= 3618), prm_BCU_KAT_LAW_LON);
AZOS_STATIC_ASSERT(((BCU_KAT_LAW_LAT) >= (-10275)) && ((BCU_KAT_LAW_LAT) <= (-10275)), prm_BCU_KAT_LAW_LAT);
AZOS_STATIC_ASSERT(((BCU_KAT_LAW_PED) >= (-5150)) && ((BCU_KAT_LAW_PED) <= (-5150)), prm_BCU_KAT_LAW_PED);
AZOS_STATIC_ASSERT(((BCU_KAT_MIX_FWD) >= 6415) && ((BCU_KAT_MIX_FWD) <= 6415), prm_BCU_KAT_MIX_FWD);
AZOS_STATIC_ASSERT(((BCU_KAT_MIX_LEFT) >= 3752) && ((BCU_KAT_MIX_LEFT) <= 3752), prm_BCU_KAT_MIX_LEFT);
AZOS_STATIC_ASSERT(((BCU_KAT_MIX_RIGHT) >= 11972) && ((BCU_KAT_MIX_RIGHT) <= 11972), prm_BCU_KAT_MIX_RIGHT);
AZOS_STATIC_ASSERT(((BCU_KAT_MIX_TAIL) >= (-5150)) && ((BCU_KAT_MIX_TAIL) <= (-5150)), prm_BCU_KAT_MIX_TAIL);
AZOS_STATIC_ASSERT(((BCU_KAT_UNMIX_COLL) >= 22935) && ((BCU_KAT_UNMIX_COLL) <= 22935), prm_BCU_KAT_UNMIX_COLL);
AZOS_STATIC_ASSERT(((BCU_KAT_UNMIX_LON) >= 3617) && ((BCU_KAT_UNMIX_LON) <= 3617), prm_BCU_KAT_UNMIX_LON);
AZOS_STATIC_ASSERT(((BCU_KAT_UNMIX_LAT) >= (-10275)) && ((BCU_KAT_UNMIX_LAT) <= (-10275)), prm_BCU_KAT_UNMIX_LAT);
AZOS_STATIC_ASSERT(((BCU_KAT_UNMIX_PED) >= (-5150)) && ((BCU_KAT_UNMIX_PED) <= (-5150)), prm_BCU_KAT_UNMIX_PED);
AZOS_STATIC_ASSERT(((BCU_OSC_PER_FRAME) >= 1u) && ((BCU_OSC_PER_FRAME) <= 65535u), prm_BCU_OSC_PER_FRAME);
AZOS_STATIC_ASSERT((BCU_OSC_TOL) <= 5000u, prm_BCU_OSC_TOL);
AZOS_STATIC_ASSERT((BCU_RESTARTS_STANDBY) <= 255u, prm_BCU_RESTARTS_STANDBY);
AZOS_STATIC_ASSERT(((BCU_RESTARTS_ENGAGED) >= 1u) && ((BCU_RESTARTS_ENGAGED) <= 255u), prm_BCU_RESTARTS_ENGAGED);
AZOS_STATIC_ASSERT(((BCU_LOG_N) >= 4u) && ((BCU_LOG_N) <= 255u), prm_BCU_LOG_N);
AZOS_STATIC_ASSERT(((BCU_FAULT_CODES) >= 13u) && ((BCU_FAULT_CODES) <= 32u), prm_BCU_FAULT_CODES);

#endif /* BCU_PARAMS_H */
