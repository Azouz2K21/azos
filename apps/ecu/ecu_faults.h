/* GENERATED from faults/ecu.ini by tools/gen_faults.py - do not edit. */
/**
 * @file ecu_faults.h
 * @brief Fault codes of an engine control unit channel (apps/ecu).
 *
 * Code space: fault log of each engine control unit channel (ecu_fault, ECU_FAULT): codes 1-31, its
 * own log, not shared with the lanes, the monitors, the backup control unit or the other channel.
 * Every code, its severity, text, detection, crew alert and maintenance message is defined in
 * faults/ecu.ini; change it there and run python tools/gen_faults.py
 * (docs/design/fault-catalogue.md).
 */
#ifndef ECU_FAULTS_H
#define ECU_FAULTS_H

/* ---- Self-test ------------------------------------------------------------------------------- */

/** ECU self-test: known-answer test failed. Detail: the CRC computed. */
#define ECU_FLT_KAT 1u

/* ---- Sensors --------------------------------------------------------------------------------- */

/**
 * ECU N1 sensor not usable. Detail: sensor x 16 + causes (1 out of range, 2 no new conversion, 4
 * wire break).
 */
#define ECU_FLT_SENS_N1 2u
/**
 * ECU N2 sensor not usable. Detail: sensor x 16 + causes (1 out of range, 2 no new conversion, 4
 * wire break).
 */
#define ECU_FLT_SENS_N2 3u
/**
 * ECU TOT sensor not usable. Detail: sensor x 16 + causes (1 out of range, 2 no new conversion, 4
 * wire break).
 */
#define ECU_FLT_SENS_TOT 4u
/**
 * ECU torque sensor not usable. Detail: sensor x 16 + causes (1 out of range, 2 no new conversion,
 * 4 wire break).
 */
#define ECU_FLT_SENS_TQ 5u
/**
 * ECU collective lever sensor not usable. Detail: sensor x 16 + causes (1 out of range, 2 no new
 * conversion, 4 wire break).
 */
#define ECU_FLT_SENS_LEVER 6u

/* ---- Engine switch --------------------------------------------------------------------------- */

/** ECU engine switch: both contacts closed. Detail: frames with both contacts closed. */
#define ECU_FLT_SW_BOTH 7u

/* ---- Supervision by the lanes ---------------------------------------------------------------- */

/**
 * ECU supervision: end-to-end check failed. Detail: lanes whose last new frame was refused (bit l).
 */
#define ECU_FLT_SUP_E2E 8u
/**
 * ECU supervision: value out of range or not valid. Detail: lanes whose last new frame was refused
 * (bit l).
 */
#define ECU_FLT_SUP_RANGE 9u
/** ECU: no lane heard, governing alone. Detail: frames without a fresh lane. */
#define ECU_FLT_LANES_LOST 10u

/* ---- Links ----------------------------------------------------------------------------------- */

/** ECU cross-channel link lost. Detail: frames since the last frame of the partner. */
#define ECU_FLT_XCH 11u
/** ECU cross-engine link lost. Detail: frames since the last frame of the other unit. */
#define ECU_FLT_XENG 12u

/* ---- Channel health and change-over ---------------------------------------------------------- */

/** ECU coil drive: current differs from the demand. Detail: frames of difference. */
#define ECU_FLT_DRIVE 13u
/** ECU channel change-over: this channel took control. Detail: engine state at the change-over. */
#define ECU_FLT_CHANGEOVER 14u
/** ECU channel not healthy. Detail: causes (1 N1 not usable, 2 N2 not usable, 4 coil drive). */
#define ECU_FLT_UNHEALTHY 15u
/** ECU partner channel not healthy. Detail: frames the partner has not been healthy. */
#define ECU_FLT_PARTNER 19u

/* ---- Engine ---------------------------------------------------------------------------------- */

#define ECU_FLT_OVERSPEED 16u           /**< ECU N2 overspeed trip. Detail: N2 at the trip, %. */
/** ECU engine failed. Detail: engine state at the detection. */
#define ECU_FLT_ENG_FAIL 17u
/**
 * ECU start aborted. Detail: reason (1 switch, 2 crank, 3 no light-off, 4 hot, 5 hung, 6 timeout).
 */
#define ECU_FLT_START_ABORT 18u

/* ---- Reversion ------------------------------------------------------------------------------- */

/**
 * ECU reversion test failed. Detail: cause (5 N1 below the floor, 6 the transfer valve or its lamp
 * line did not report the reversion, 7 the transfer valve did not come back).
 */
#define ECU_FLT_REV_TEST 20u
/** ECU reversion test passed. Detail: N1 dip during the test, 0.01 %. */
#define ECU_FLT_REV_PASS 21u
/**
 * ECU reversion test aborted. Detail: cause (1 engine switch left IDLE, 2 fault of the unit, 3
 * weight off wheels, 4 lever raised).
 */
#define ECU_FLT_REV_ABORT 22u
/**
 * ECU start taken to FLY without a reversion test. Detail: starts in a row taken to FLY on the
 * ground without a passed test (at most 15).
 */
#define ECU_FLT_REV_SKIP 23u

/**
 * The codes above as X(name, code, severity, text).
 *
 * @llr LLR-ECU-CAT-001 The ECU_FLT_* codes and ECU_FAULTS shall define every fault of
 *      faults/ecu.ini with the code written there, and ECU_FAULTS shall list them in its order with
 *      their severity and text. ECU_FAULTS_MAINT shall list the same faults in the same order with
 *      their maintenance message.
 * @trace HLR-ECU-015
 */
#define ECU_FAULTS(X)                                                                              \
    X(ECU_FLT_KAT, 1u, AZOS_SEV_FATAL, "ECU self-test: known-answer test failed")                  \
    X(ECU_FLT_SENS_N1, 2u, AZOS_SEV_CAUTION, "ECU N1 sensor not usable")                           \
    X(ECU_FLT_SENS_N2, 3u, AZOS_SEV_CAUTION, "ECU N2 sensor not usable")                           \
    X(ECU_FLT_SENS_TOT, 4u, AZOS_SEV_CAUTION, "ECU TOT sensor not usable")                         \
    X(ECU_FLT_SENS_TQ, 5u, AZOS_SEV_CAUTION, "ECU torque sensor not usable")                       \
    X(ECU_FLT_SENS_LEVER, 6u, AZOS_SEV_CAUTION, "ECU collective lever sensor not usable")          \
    X(ECU_FLT_SW_BOTH, 7u, AZOS_SEV_CAUTION, "ECU engine switch: both contacts closed")            \
    X(ECU_FLT_SUP_E2E, 8u, AZOS_SEV_ADVISORY, "ECU supervision: end-to-end check failed")          \
    X(ECU_FLT_SUP_RANGE, 9u, AZOS_SEV_ADVISORY,                                                    \
      "ECU supervision: value out of range or not valid")                                          \
    X(ECU_FLT_LANES_LOST, 10u, AZOS_SEV_CAUTION, "ECU: no lane heard, governing alone")            \
    X(ECU_FLT_XCH, 11u, AZOS_SEV_CAUTION, "ECU cross-channel link lost")                           \
    X(ECU_FLT_XENG, 12u, AZOS_SEV_CAUTION, "ECU cross-engine link lost")                           \
    X(ECU_FLT_DRIVE, 13u, AZOS_SEV_WARNING, "ECU coil drive: current differs from the demand")     \
    X(ECU_FLT_CHANGEOVER, 14u, AZOS_SEV_CAUTION,                                                   \
      "ECU channel change-over: this channel took control")                                        \
    X(ECU_FLT_UNHEALTHY, 15u, AZOS_SEV_CAUTION, "ECU channel not healthy")                         \
    X(ECU_FLT_PARTNER, 19u, AZOS_SEV_CAUTION, "ECU partner channel not healthy")                   \
    X(ECU_FLT_OVERSPEED, 16u, AZOS_SEV_WARNING, "ECU N2 overspeed trip")                           \
    X(ECU_FLT_ENG_FAIL, 17u, AZOS_SEV_WARNING, "ECU engine failed")                                \
    X(ECU_FLT_START_ABORT, 18u, AZOS_SEV_INFO, "ECU start aborted")                                \
    X(ECU_FLT_REV_TEST, 20u, AZOS_SEV_CAUTION, "ECU reversion test failed")                        \
    X(ECU_FLT_REV_PASS, 21u, AZOS_SEV_INFO, "ECU reversion test passed")                           \
    X(ECU_FLT_REV_ABORT, 22u, AZOS_SEV_INFO, "ECU reversion test aborted")                         \
    X(ECU_FLT_REV_SKIP, 23u, AZOS_SEV_INFO, "ECU start taken to FLY without a reversion test")

/**
 * The codes above as X(name, code, maintenance message): the name the maintenance port, the
 * maintenance page and the bus monitor show (maint in faults/ecu.ini).
 */
#define ECU_FAULTS_MAINT(X)                                                                        \
    X(ECU_FLT_KAT, 1u, "ECU BIT FAIL")                                                             \
    X(ECU_FLT_SENS_N1, 2u, "ECU N1 SENSOR")                                                        \
    X(ECU_FLT_SENS_N2, 3u, "ECU N2 SENSOR")                                                        \
    X(ECU_FLT_SENS_TOT, 4u, "ECU TOT SENSOR")                                                      \
    X(ECU_FLT_SENS_TQ, 5u, "ECU TQ SENSOR")                                                        \
    X(ECU_FLT_SENS_LEVER, 6u, "ECU LEVER SENSOR")                                                  \
    X(ECU_FLT_SW_BOTH, 7u, "ECU ENG SW BOTH")                                                      \
    X(ECU_FLT_SUP_E2E, 8u, "ECU SUP E2E")                                                          \
    X(ECU_FLT_SUP_RANGE, 9u, "ECU SUP RANGE")                                                      \
    X(ECU_FLT_LANES_LOST, 10u, "ECU LANES LOST")                                                   \
    X(ECU_FLT_XCH, 11u, "ECU XCH LINK")                                                            \
    X(ECU_FLT_XENG, 12u, "ECU XENG LINK")                                                          \
    X(ECU_FLT_DRIVE, 13u, "ECU COIL DRIVE")                                                        \
    X(ECU_FLT_CHANGEOVER, 14u, "ECU CHANGEOVER")                                                   \
    X(ECU_FLT_UNHEALTHY, 15u, "ECU UNHEALTHY")                                                     \
    X(ECU_FLT_PARTNER, 19u, "ECU PARTNER")                                                         \
    X(ECU_FLT_OVERSPEED, 16u, "ECU N2 OVERSPEED")                                                  \
    X(ECU_FLT_ENG_FAIL, 17u, "ECU ENG FAIL")                                                       \
    X(ECU_FLT_START_ABORT, 18u, "ECU START ABORT")                                                 \
    X(ECU_FLT_REV_TEST, 20u, "ECU REV TEST")                                                       \
    X(ECU_FLT_REV_PASS, 21u, "ECU REV PASS")                                                       \
    X(ECU_FLT_REV_ABORT, 22u, "ECU REV ABORT")                                                     \
    X(ECU_FLT_REV_SKIP, 23u, "ECU REV SKIPPED")

#endif /* ECU_FAULTS_H */
