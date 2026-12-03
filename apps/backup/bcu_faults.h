/* GENERATED from faults/bcu.ini by tools/gen_faults.py - do not edit. */
/**
 * @file bcu_faults.h
 * @brief Fault codes of the backup control unit (apps/backup).
 *
 * Code space: fault log of the backup control unit (bcu_fault, BCU_FAULT): codes 1-255, its own
 * log, not shared with the flight computer lanes. Every code, its severity, text, detection, crew
 * alert and maintenance message is defined in faults/bcu.ini; change it there and run python
 * tools/gen_faults.py (docs/design/fault-catalogue.md).
 */
#ifndef BCU_FAULTS_H
#define BCU_FAULTS_H

/* ---- Sensors of the backup control unit ------------------------------------------------------ */

/** Backup rate gyros: no new sample for 20 ms. Detail: frames without a new sample. */
#define BCU_FLT_GYRO_STALE 1u
/** Backup rate gyros: a rate at the end of the range. Detail: axis (0 roll, 1 pitch, 2 yaw). */
#define BCU_FLT_GYRO_RANGE 2u
/** Backup rate gyros: the unit reports a failure. Detail: status word of the gyro unit. */
#define BCU_FLT_GYRO_STATUS 3u
/**
 * Backup inceptor sensors: no new conversion for 20 ms. Detail: frames without a new conversion.
 */
#define BCU_FLT_INCEPT_STALE 4u
/**
 * Backup inceptor sensors: a position outside its range. Detail: axis (0 collective, 1
 * longitudinal, 2 lateral, 3 pedal).
 */
#define BCU_FLT_INCEPT_RANGE 5u

/* ---- Backup link to the motor control electronics -------------------------------------------- */

/**
 * No motor control electronics channel of an actuator answers on the backup link. Detail: actuator
 * (0 FWD, 1 LEFT, 2 RIGHT, 3 TAIL).
 */
#define BCU_FLT_LINK_NONE 6u
/**
 * A status frame of the backup link failed its check (sync, identity or CRC). Detail: actuator x 4
 * + channel.
 */
#define BCU_FLT_LINK_CRC 7u
/**
 * Backup engaged and no channel of an actuator follows it. Detail: actuator (0 FWD, 1 LEFT, 2
 * RIGHT, 3 TAIL).
 */
#define BCU_FLT_NO_CHANNEL 8u

/* ---- Engagement ------------------------------------------------------------------------------ */

/**
 * Backup engaged by itself: no primary lane drives any actuator. Detail: frames since the primary
 * system was last seen driving.
 */
#define BCU_FLT_ENGAGE_AUTO 9u
/** Backup engaged by the guarded BACKUP FCS switch. Detail: 0. */
#define BCU_FLT_ENGAGE_PILOT 10u
/** Backup disengaged by the reset on the ground. Detail: 0. */
#define BCU_FLT_RESET 11u
/** A service of the backup control unit was called with a NULL argument. Detail: 0. */
#define BCU_FLT_PARAM 12u
/**
 * Guarded switch: the unit and the MCE channels read it differently for 200 ms. Detail: 1: closed
 * at the unit only; 2: closed at an MCE channel only.
 */
#define BCU_FLT_SWITCH 13u

/* ---- Robustness of the inputs and of the hand-over ------------------------------------------- */

/** BACKUP RESET discrete closed for 5 s without a break. Detail: 0. */
#define BCU_FLT_RESET_STUCK 14u
/**
 * Backup rate gyros failed three times: not used until the unit is powered again. Detail: failures
 * counted.
 */
#define BCU_FLT_GYRO_LATCH 15u
/** Backup inceptor sensors: more than 8 samples held in 1 s. Detail: samples held in the window. */
#define BCU_FLT_INCEPT_SPIKE 16u
/**
 * Backup in standby and an MCE channel still in backup mode. Detail: actuator (0 FWD, 1 LEFT, 2
 * RIGHT, 3 TAIL).
 */
#define BCU_FLT_HANDBACK 17u
/**
 * Backup engaged again after a restart: every actuator was in backup mode. Detail: frames since the
 * start of the unit.
 */
#define BCU_FLT_ENGAGE_RESUME 18u

/* ---- Command direction of the backup link, self-test and restarts ---------------------------- */

/**
 * One MCE channel does not take the backup unit's command frames; its actuator has another that
 * does. Detail: actuator x 4 + channel.
 */
#define BCU_FLT_LINK_CHAN 19u
/**
 * No MCE channel of an actuator takes the backup unit's command frames. Detail: actuator (0 FWD, 1
 * LEFT, 2 RIGHT, 3 TAIL).
 */
#define BCU_FLT_LINK_ACT 20u
/**
 * Backup control unit: the known-answer test of its arithmetic failed; the unit has stopped.
 * Detail: 0.
 */
#define BCU_FLT_SELFTEST 21u
/**
 * Backup control unit: frame time off by more than 10 % against the watchdog's oscillator. Detail:
 * oscillator counts in the last frame.
 */
#define BCU_FLT_CLOCK 22u
/** Backup rate gyros: more than 8 samples held in 1 s. Detail: samples held in the window. */
#define BCU_FLT_GYRO_SPIKE 23u
/** Backup control unit restarted by its watchdog. Detail: restarts since power-up. */
#define BCU_FLT_RESTART 24u

/**
 * The codes above as X(name, code, severity, text).
 *
 * @llr LLR-BCU-CAT-001 The BCU_FLT_* codes and BCU_FAULTS shall define every fault of
 *      faults/bcu.ini with the code written there, and BCU_FAULTS shall list them in its order with
 *      their severity and text. BCU_FAULTS_MAINT shall list the same faults in the same order with
 *      their maintenance message.
 * @trace HLR-BCU-011
 */
#define BCU_FAULTS(X)                                                                              \
    X(BCU_FLT_GYRO_STALE, 1u, AZOS_SEV_CAUTION, "Backup rate gyros: no new sample for 20 ms")      \
    X(BCU_FLT_GYRO_RANGE, 2u, AZOS_SEV_CAUTION,                                                    \
      "Backup rate gyros: a rate at the end of the range")                                         \
    X(BCU_FLT_GYRO_STATUS, 3u, AZOS_SEV_CAUTION, "Backup rate gyros: the unit reports a failure")  \
    X(BCU_FLT_INCEPT_STALE, 4u, AZOS_SEV_CAUTION,                                                  \
      "Backup inceptor sensors: no new conversion for 20 ms")                                      \
    X(BCU_FLT_INCEPT_RANGE, 5u, AZOS_SEV_CAUTION,                                                  \
      "Backup inceptor sensors: a position outside its range")                                     \
    X(BCU_FLT_LINK_NONE, 6u, AZOS_SEV_CAUTION,                                                     \
      "No motor control electronics channel of an actuator answers on the backup link")            \
    X(BCU_FLT_LINK_CRC, 7u, AZOS_SEV_CAUTION,                                                      \
      "A status frame of the backup link failed its check (sync, identity or CRC)")                \
    X(BCU_FLT_NO_CHANNEL, 8u, AZOS_SEV_WARNING,                                                    \
      "Backup engaged and no channel of an actuator follows it")                                   \
    X(BCU_FLT_ENGAGE_AUTO, 9u, AZOS_SEV_WARNING,                                                   \
      "Backup engaged by itself: no primary lane drives any actuator")                             \
    X(BCU_FLT_ENGAGE_PILOT, 10u, AZOS_SEV_WARNING,                                                 \
      "Backup engaged by the guarded BACKUP FCS switch")                                           \
    X(BCU_FLT_RESET, 11u, AZOS_SEV_INFO, "Backup disengaged by the reset on the ground")           \
    X(BCU_FLT_PARAM, 12u, AZOS_SEV_CAUTION,                                                        \
      "A service of the backup control unit was called with a NULL argument")                      \
    X(BCU_FLT_SWITCH, 13u, AZOS_SEV_CAUTION,                                                       \
      "Guarded switch: the unit and the MCE channels read it differently for 200 ms")              \
    X(BCU_FLT_RESET_STUCK, 14u, AZOS_SEV_ADVISORY,                                                 \
      "BACKUP RESET discrete closed for 5 s without a break")                                      \
    X(BCU_FLT_GYRO_LATCH, 15u, AZOS_SEV_CAUTION,                                                   \
      "Backup rate gyros failed three times: not used until the unit is powered again")            \
    X(BCU_FLT_INCEPT_SPIKE, 16u, AZOS_SEV_CAUTION,                                                 \
      "Backup inceptor sensors: more than 8 samples held in 1 s")                                  \
    X(BCU_FLT_HANDBACK, 17u, AZOS_SEV_CAUTION,                                                     \
      "Backup in standby and an MCE channel still in backup mode")                                 \
    X(BCU_FLT_ENGAGE_RESUME, 18u, AZOS_SEV_WARNING,                                                \
      "Backup engaged again after a restart: every actuator was in backup mode")                   \
    X(BCU_FLT_LINK_CHAN, 19u, AZOS_SEV_ADVISORY,                                                   \
      "One MCE channel does not take the backup unit's command frames; its actuator has "          \
      "another that does")                                                                         \
    X(BCU_FLT_LINK_ACT, 20u, AZOS_SEV_CAUTION,                                                     \
      "No MCE channel of an actuator takes the backup unit's command frames")                      \
    X(BCU_FLT_SELFTEST, 21u, AZOS_SEV_FATAL,                                                       \
      "Backup control unit: the known-answer test of its arithmetic failed; the unit has "         \
      "stopped")                                                                                   \
    X(BCU_FLT_CLOCK, 22u, AZOS_SEV_CAUTION,                                                        \
      "Backup control unit: frame time off by more than 10 % against the watchdog's oscillator")   \
    X(BCU_FLT_GYRO_SPIKE, 23u, AZOS_SEV_CAUTION,                                                   \
      "Backup rate gyros: more than 8 samples held in 1 s")                                        \
    X(BCU_FLT_RESTART, 24u, AZOS_SEV_ADVISORY, "Backup control unit restarted by its watchdog")

/**
 * The codes above as X(name, code, maintenance message): the name the maintenance port, the
 * maintenance page and the bus monitor show (maint in faults/bcu.ini).
 */
#define BCU_FAULTS_MAINT(X)                                                                        \
    X(BCU_FLT_GYRO_STALE, 1u, "BCU GYRO STALE")                                                    \
    X(BCU_FLT_GYRO_RANGE, 2u, "BCU GYRO RANGE")                                                    \
    X(BCU_FLT_GYRO_STATUS, 3u, "BCU GYRO STATUS")                                                  \
    X(BCU_FLT_INCEPT_STALE, 4u, "BCU INCEPTOR STALE")                                              \
    X(BCU_FLT_INCEPT_RANGE, 5u, "BCU INCEPTOR RANGE")                                              \
    X(BCU_FLT_LINK_NONE, 6u, "BCU LINK NONE")                                                      \
    X(BCU_FLT_LINK_CRC, 7u, "BCU LINK CRC")                                                        \
    X(BCU_FLT_NO_CHANNEL, 8u, "BCU NO CHANNEL")                                                    \
    X(BCU_FLT_ENGAGE_AUTO, 9u, "BCU ENGAGE AUTO")                                                  \
    X(BCU_FLT_ENGAGE_PILOT, 10u, "BCU ENGAGE PILOT")                                               \
    X(BCU_FLT_RESET, 11u, "BCU RESET")                                                             \
    X(BCU_FLT_PARAM, 12u, "BCU PARAM")                                                             \
    X(BCU_FLT_SWITCH, 13u, "BCU SWITCH DISAGREE")                                                  \
    X(BCU_FLT_RESET_STUCK, 14u, "BCU RESET STUCK")                                                 \
    X(BCU_FLT_GYRO_LATCH, 15u, "BCU GYRO LATCHED")                                                 \
    X(BCU_FLT_INCEPT_SPIKE, 16u, "BCU INCEPTOR SPIKE")                                             \
    X(BCU_FLT_HANDBACK, 17u, "BCU HANDBACK")                                                       \
    X(BCU_FLT_ENGAGE_RESUME, 18u, "BCU ENGAGE RESUME")                                             \
    X(BCU_FLT_LINK_CHAN, 19u, "BCU LINK CHANNEL")                                                  \
    X(BCU_FLT_LINK_ACT, 20u, "BCU LINK ACTUATOR")                                                  \
    X(BCU_FLT_SELFTEST, 21u, "BCU SELFTEST")                                                       \
    X(BCU_FLT_CLOCK, 22u, "BCU CLOCK")                                                             \
    X(BCU_FLT_GYRO_SPIKE, 23u, "BCU GYRO SPIKE")                                                   \
    X(BCU_FLT_RESTART, 24u, "BCU RESTART")

#endif /* BCU_FAULTS_H */
