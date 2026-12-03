/* GENERATED from faults/mon.ini by tools/gen_faults.py - do not edit. */
/**
 * @file mon_faults.h
 * @brief Fault codes of the lane monitor (apps/monitor).
 *
 * Code space: fault log of each lane monitor (mon_fault, MON_FAULT): codes 1-31, its own log, not
 * shared with the lanes or the backup control unit. Every code, its severity, text, detection, crew
 * alert and maintenance message is defined in faults/mon.ini; change it there and run python
 * tools/gen_faults.py (docs/design/fault-catalogue.md).
 */
#ifndef MON_FAULTS_H
#define MON_FAULTS_H

/* ---- Inputs of the monitor: the lane's sensors ----------------------------------------------- */

/** Monitor gyros: no new sample for 20 ms. Detail: frames without a new sample. */
#define MON_FLT_GYRO_STALE 1u
/** Monitor gyros: a rate at the end of the range. Detail: axis (0 roll, 1 pitch, 2 yaw). */
#define MON_FLT_GYRO_RANGE 2u
/** Monitor gyros: the unit reports a failure. Detail: status of the gyro unit. */
#define MON_FLT_GYRO_STATUS 3u
/**
 * Monitor gyros: the messages repeat (sequence number stuck). Detail: messages in a row with the
 * same sequence number.
 */
#define MON_FLT_GYRO_FROZEN 4u
/**
 * Monitor gyros: a rate jumped faster than the aircraft can turn. Detail: axis (0 roll, 1 pitch, 2
 * yaw).
 */
#define MON_FLT_GYRO_JUMP 5u
/**
 * Monitor inceptor sensors: no new conversion for 20 ms. Detail: frames without a new conversion.
 */
#define MON_FLT_INCEPT_STALE 6u
/**
 * Monitor inceptor sensors: a reading beyond full travel. Detail: axis (0 collective, 1
 * longitudinal, 2 lateral, 3 pedal, 4 the reference channel).
 */
#define MON_FLT_INCEPT_RANGE 7u
/**
 * Monitor inceptor sensors: the converter repeats its conversion. Detail: conversions in a row with
 * the same reference level.
 */
#define MON_FLT_INCEPT_FROZEN 8u

/* ---- Read-back of the commands the lane's MCE channels took ---------------------------------- */

/**
 * Monitor read-back: no valid tap frame from an MCE channel for 20 ms. Detail: actuator (0 FWD, 1
 * LEFT, 2 RIGHT, 3 TAIL).
 */
#define MON_FLT_RB_STALE 9u
/** Monitor read-back: a tap frame refused. Detail: actuator (0 FWD, 1 LEFT, 2 RIGHT, 3 TAIL). */
#define MON_FLT_RB_CRC 10u
/**
 * Monitor read-back: the lane command counter of a channel stuck for 50 ms. Detail: actuator (0
 * FWD, 1 LEFT, 2 RIGHT, 3 TAIL).
 */
#define MON_FLT_RB_FROZEN 11u

/* ---- Self-tests of the monitor --------------------------------------------------------------- */

/** Monitor: the known-answer test of its arithmetic failed. Detail: none. */
#define MON_FLT_KAT 12u
/**
 * Monitor: its frame clock disagrees with the independent oscillator. Detail: oscillator counts in
 * the last frame.
 */
#define MON_FLT_CLOCK 13u
/**
 * Monitor: its relay does not follow its coils. Detail: 1 tripped but closed, 2 open without a
 * trip, 3 did not open in the test at start, 4 did not close again in the test.
 */
#define MON_FLT_RELAY 14u

/* ---- Events ---------------------------------------------------------------------------------- */

/**
 * Monitor: the lane's command stayed out of the band; relay opened. Detail: axis x 16 + reason (1
 * size, 2 rate); 255 relay found open at start.
 */
#define MON_FLT_TRIP 15u
#define MON_FLT_RESET 16u               /**< Monitor: trip reset on the ground. Detail: none. */
/** Monitor: MON RESET closed for 5 s: stuck, or held; a reset needs it open first. Detail: none. */
#define MON_FLT_RESET_STUCK 19u
/** Monitor: started without its device registers. Detail: none. */
#define MON_FLT_PARAM 17u
/**
 * Monitor: the lane's command was out of the band for half the trip time. Detail: axis (0
 * collective, 1 longitudinal, 2 lateral, 3 pedal).
 */
#define MON_FLT_EXCURSION 18u

/**
 * The codes above as X(name, code, severity, text).
 *
 * @llr LLR-MON-CAT-001 The MON_FLT_* codes and MON_FAULTS shall define every fault of
 *      faults/mon.ini with the code written there, and MON_FAULTS shall list them in its order with
 *      their severity and text. MON_FAULTS_MAINT shall list the same faults in the same order with
 *      their maintenance message.
 * @trace HLR-MON-015
 */
#define MON_FAULTS(X)                                                                              \
    X(MON_FLT_GYRO_STALE, 1u, AZOS_SEV_CAUTION, "Monitor gyros: no new sample for 20 ms")          \
    X(MON_FLT_GYRO_RANGE, 2u, AZOS_SEV_CAUTION, "Monitor gyros: a rate at the end of the range")   \
    X(MON_FLT_GYRO_STATUS, 3u, AZOS_SEV_CAUTION, "Monitor gyros: the unit reports a failure")      \
    X(MON_FLT_GYRO_FROZEN, 4u, AZOS_SEV_CAUTION,                                                   \
      "Monitor gyros: the messages repeat (sequence number stuck)")                                \
    X(MON_FLT_GYRO_JUMP, 5u, AZOS_SEV_CAUTION,                                                     \
      "Monitor gyros: a rate jumped faster than the aircraft can turn")                            \
    X(MON_FLT_INCEPT_STALE, 6u, AZOS_SEV_CAUTION,                                                  \
      "Monitor inceptor sensors: no new conversion for 20 ms")                                     \
    X(MON_FLT_INCEPT_RANGE, 7u, AZOS_SEV_CAUTION,                                                  \
      "Monitor inceptor sensors: a reading beyond full travel")                                    \
    X(MON_FLT_INCEPT_FROZEN, 8u, AZOS_SEV_CAUTION,                                                 \
      "Monitor inceptor sensors: the converter repeats its conversion")                            \
    X(MON_FLT_RB_STALE, 9u, AZOS_SEV_CAUTION,                                                      \
      "Monitor read-back: no valid tap frame from an MCE channel for 20 ms")                       \
    X(MON_FLT_RB_CRC, 10u, AZOS_SEV_ADVISORY, "Monitor read-back: a tap frame refused")            \
    X(MON_FLT_RB_FROZEN, 11u, AZOS_SEV_CAUTION,                                                    \
      "Monitor read-back: the lane command counter of a channel stuck for 50 ms")                  \
    X(MON_FLT_KAT, 12u, AZOS_SEV_CAUTION,                                                          \
      "Monitor: the known-answer test of its arithmetic failed")                                   \
    X(MON_FLT_CLOCK, 13u, AZOS_SEV_CAUTION,                                                        \
      "Monitor: its frame clock disagrees with the independent oscillator")                        \
    X(MON_FLT_RELAY, 14u, AZOS_SEV_CAUTION, "Monitor: its relay does not follow its coils")        \
    X(MON_FLT_TRIP, 15u, AZOS_SEV_WARNING,                                                         \
      "Monitor: the lane's command stayed out of the band; relay opened")                          \
    X(MON_FLT_RESET, 16u, AZOS_SEV_INFO, "Monitor: trip reset on the ground")                      \
    X(MON_FLT_RESET_STUCK, 19u, AZOS_SEV_ADVISORY,                                                 \
      "Monitor: MON RESET closed for 5 s: stuck, or held; a reset needs it open first")            \
    X(MON_FLT_PARAM, 17u, AZOS_SEV_CAUTION, "Monitor: started without its device registers")       \
    X(MON_FLT_EXCURSION, 18u, AZOS_SEV_INFO,                                                       \
      "Monitor: the lane's command was out of the band for half the trip time")

/**
 * The codes above as X(name, code, maintenance message): the name the maintenance port, the
 * maintenance page and the bus monitor show (maint in faults/mon.ini).
 */
#define MON_FAULTS_MAINT(X)                                                                        \
    X(MON_FLT_GYRO_STALE, 1u, "MON GYRO STALE")                                                    \
    X(MON_FLT_GYRO_RANGE, 2u, "MON GYRO RANGE")                                                    \
    X(MON_FLT_GYRO_STATUS, 3u, "MON GYRO STATUS")                                                  \
    X(MON_FLT_GYRO_FROZEN, 4u, "MON GYRO FROZEN")                                                  \
    X(MON_FLT_GYRO_JUMP, 5u, "MON GYRO JUMP")                                                      \
    X(MON_FLT_INCEPT_STALE, 6u, "MON INCEPT STALE")                                                \
    X(MON_FLT_INCEPT_RANGE, 7u, "MON INCEPT RANGE")                                                \
    X(MON_FLT_INCEPT_FROZEN, 8u, "MON INCEPT FROZEN")                                              \
    X(MON_FLT_RB_STALE, 9u, "MON RB STALE")                                                        \
    X(MON_FLT_RB_CRC, 10u, "MON RB CRC")                                                           \
    X(MON_FLT_RB_FROZEN, 11u, "MON RB FROZEN")                                                     \
    X(MON_FLT_KAT, 12u, "MON KAT")                                                                 \
    X(MON_FLT_CLOCK, 13u, "MON CLOCK")                                                             \
    X(MON_FLT_RELAY, 14u, "MON RELAY")                                                             \
    X(MON_FLT_TRIP, 15u, "MON TRIP")                                                               \
    X(MON_FLT_RESET, 16u, "MON RESET")                                                             \
    X(MON_FLT_RESET_STUCK, 19u, "MON RESET STUCK")                                                 \
    X(MON_FLT_PARAM, 17u, "MON PARAM")                                                             \
    X(MON_FLT_EXCURSION, 18u, "MON EXCURSION")

#endif /* MON_FAULTS_H */
