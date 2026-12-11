/* GENERATED from params/sim_status.ini by tools/gen_params.py - do not edit. */
/**
 * @file status_params.h
 * @brief Constants of the simulator's main loop and of its messages to the ground station
 *        (sim/sitl_main.c, sim/os_json.c): rates, buffer and text sizes, unit conversions and the
 *        OS view limits. Test equipment, host only.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_status.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_STATUS_PARAMS_H
#define SIM_STATUS_PARAMS_H

#include "drivetrain_params.h"
#include "azos/azos_types.h"

/* ---- Main loop (sim/sitl_main.c) ------------------------------------------------------------- */

/*
 * The simulator runs the lanes and the aircraft in real time and sends the ground station a frame
 * of every signal, the status message and the bus monitor at the rates below
 * (docs/icd/ground-station-protocol.md).
 */

/**
 * Rate of the frame messages (every signal's value) to the ground station, Hz.
 *
 * smooth instruments and plots in the browser. Valid range 1 .. 100 Hz. Source: icd:
 * docs/icd/ground-station-protocol.md (schema rate_hz). Status: imported.
 */
#define ST_FRAME_HZ 30.0

/**
 * Rate of the status messages (modes, lanes, faults, weather, OS view), Hz.
 *
 * text panels and lists need no more. Valid range 0.5 .. 30 Hz. Source: icd:
 * docs/icd/ground-station-protocol.md. Status: imported.
 */
#define ST_STATUS_HZ 4.0

/**
 * Rate of the bus monitor messages while the BUS tab watches a lane, Hz.
 *
 * Valid range 0.5 .. 30 Hz. Source: icd: docs/icd/ground-station-protocol.md. Status: imported.
 */
#define ST_BUS_HZ 5.0

/**
 * Most simulation steps run in one pass of the main loop, count.
 *
 * 250 ms of simulated time at 1600 steps/s (WORLD_STEPS_PER_S); bounds the time between two
 * services of the ground station and the game controller when the host falls behind. Valid range 1
 * .. 100000 count. Source: design. Status: imported.
 */
#define ST_MAX_STEPS 400u

/**
 * Longest real time counted between two passes of the main loop, s.
 *
 * after a stall of the host (debugger, sleep) the simulation goes on instead of running the missed
 * time at once. Valid range 0.001 .. 1 s. Source: design. Status: imported.
 */
#define ST_DT_MAX_S 0.1

/**
 * Seconds per nanosecond (POSIX clock), s/ns.
 *
 * Valid range 1e-09 .. 1e-09 s/ns. Source: definition. Status: imported.
 */
#define ST_S_PER_NS 1e-09

/**
 * Milliseconds per second, ms/s.
 *
 * Valid range 1000 .. 1000 ms/s. Source: definition. Status: imported.
 */
#define ST_MS_PER_S 1000.0

/**
 * Exit status of azos_sitl for a wrong command line or an unknown --scenario.
 *
 * the usual status of command-line tools for a usage error. Valid range 2 .. 2. Source: definition:
 * exit status 2 for incorrect usage (Bash builtins, GNU tools). Status: imported.
 */
#define ST_EXIT_USAGE 2

/**
 * Longest folder path azos_sitl creates for the lane NVM, with its terminating NUL, bytes.
 *
 * Valid range 64 .. 4096 bytes. Source: definition: MAX_PATH of the Win32 API. Status: imported.
 */
#define ST_PATH_TEXT 260

/**
 * Size of the ground station address opened in the browser (http://localhost:<port>/), bytes.
 *
 * Valid range 32 .. 256 bytes. Source: design. Status: imported.
 */
#define ST_URL_TEXT 64

/**
 * Size of the command that opens the browser on Linux and macOS, bytes.
 *
 * Valid range 64 .. 1024 bytes. Source: design. Status: imported.
 */
#define ST_SHELL_TEXT 128

/**
 * Words of a ground station command looked at by the main loop's own commands (sim, scn list); the
 * whole line goes on to sim_command (CMD_TOKENS_MAX words), count.
 *
 * Valid range 4 .. 64 count. Source: design. Status: imported.
 */
#define ST_CMD_TOKENS 12

/* ---- Messages to the ground station (sim/sitl_main.c) ---------------------------------------- */

/**
 * Values from this size up are sent with two decimals instead of six significant digits.
 *
 * positions 450 km from the origin kept to the centimetre (six digits give 1 m there, 10 m beyond
 * 1000 km). Valid range 1.0e3 .. 1.0e9. Source: design.
 */
#define ST_NUM_FIXED_ABOVE 1.0e5

/**
 * First size of the message buffer (it doubles when a message does not fit), bytes.
 *
 * the buffer grows on demand; the first size only saves reallocations. Valid range 1024 .. 16777216
 * bytes. Source: design. Status: imported.
 */
#define ST_JSON_INITIAL (128u * 1024u)

/**
 * Factor by which the message buffer grows.
 *
 * Valid range 2 .. 2. Source: design. Status: imported.
 */
#define ST_JSON_GROWTH 2u

/**
 * First character code that a JSON string may hold unescaped; codes below are written as \u00XX.
 *
 * Valid range 32 .. 32. Source: standard: RFC 8259 section 7 (control characters U+0000 to U+001F
 * must be escaped). Status: imported.
 */
#define ST_JSON_CTRL_END 0x20u

/**
 * Longest signal name built in the schema (act.<actuator>.<channel>.<field>), with its terminating
 * NUL, bytes.
 *
 * Valid range 16 .. 256 bytes. Source: design. Status: imported.
 */
#define ST_SIGNAL_NAME_TEXT 48

/**
 * Size of a signal group name built for each lane ("Raw sensors A"), bytes.
 *
 * Valid range 16 .. 256 bytes. Source: design. Status: imported.
 */
#define ST_GROUP_TEXT 24

/**
 * Size of the signal group name of a lane ("Lane A"), bytes.
 *
 * Valid range 8 .. 256 bytes. Source: design. Status: imported.
 */
#define ST_LANE_GROUP_TEXT 8

/**
 * Size of one line of the status message's list of injected failures, bytes.
 *
 * Valid range 32 .. 1024 bytes. Source: design. Status: imported.
 */
#define ST_INJECTED_TEXT 96

/**
 * Size of the rigging text of the status message (actuator and position), bytes.
 *
 * Valid range 16 .. 256 bytes. Source: design. Status: imported.
 */
#define ST_RIG_TEXT 32

/**
 * Size of the bus CBIT list of the status message (busmon_cbit_json), bytes.
 *
 * Valid range 1024 .. 1048576 bytes. Source: design. Status: imported.
 */
#define ST_CBIT_JSON 32768

/**
 * Size of the sensor noise settings of the status message (sensors_json), bytes.
 *
 * Valid range 256 .. 65536 bytes. Source: design. Status: imported.
 */
#define ST_NOISE_JSON 2048

/**
 * Pi.
 *
 * Valid range 3.14159 .. 3.1416. Source: definition. Status: imported.
 */
#define ST_PI 3.14159265358979323846

/**
 * Degrees per radian (angles are sent in degrees), deg/rad.
 *
 * Valid range 57.29 .. 57.3 deg/rad. Source: definition. Status: imported.
 */
#define ST_DEG_PER_RAD (180.0 / ST_PI)

/**
 * Degrees in a full turn, deg.
 *
 * Valid range 360 .. 360 deg. Source: definition. Status: imported.
 */
#define ST_TURN_DEG 360.0

/**
 * Two full turns added to a heading before it is wrapped to 0 .. 360 deg, so that fmod sees a
 * positive angle for any heading down to -720 deg, deg.
 *
 * Valid range 720 .. 720 deg. Source: definition. Status: imported.
 */
#define ST_WRAP_OFFSET_DEG (2.0 * ST_TURN_DEG)

/**
 * Standard acceleration of gravity (load factor nz in g), m/s^2.
 *
 * Valid range 9.80665 .. 9.80665 m/s^2. Source: standard: 3rd CGPM (1901), standard acceleration of
 * gravity gn. Status: imported.
 */
#define ST_G0 9.80665

/**
 * Temperature lapse rate of the ISA troposphere (outside air temperature at the aircraft from the
 * temperature at the field), K/m.
 *
 * Valid range 0.0065 .. 0.0065 K/m. Source: standard: ICAO Doc 7488/3, Manual of the ICAO Standard
 * Atmosphere (troposphere). Status: imported.
 */
#define ST_ISA_LAPSE_K_PER_M 0.0065

/**
 * SI prefix kilo (N to kN, W to kW).
 *
 * Valid range 1000 .. 1000. Source: definition. Status: imported.
 */
#define ST_KILO 1000.0

/**
 * Tenths of a percent per percent (lane CPU load in the telemetry, cpu_pct10).
 *
 * Valid range 10 .. 10. Source: icd: apps/fcs/include/fcs_types.h, msg_tlm_t cpu_pct10 in 0.1 %.
 * Status: imported.
 */
#define ST_PCT10_PER_PCT 10.0

/**
 * Fuel flow shown for a fuel demand (wf) of 1 of the FCS engine telemetry, kg/h.
 *
 * the fuel flow of the drive-train model at full demand, so that the demand shown in kg/h is the
 * flow the model then meters. Valid range 0 .. inf kg/h. Source: design: DT_FF_MAX_KGH
 * (params/sim_drivetrain.ini). Status: imported.
 */
#define ST_WF_TO_KGH DT_FF_MAX_KGH

/**
 * Bit of bypass valve 1 in the signal act.<actuator>.bypass.
 *
 * Valid range 1 .. 1. Source: icd: docs/icd/ground-station-protocol.md (act.<actuator>.bypass: bit
 * 0, half 1). Status: imported.
 */
#define ST_BYPASS1_BIT 1

/**
 * Bit of bypass valve 2 in the signal act.<actuator>.bypass.
 *
 * Valid range 2 .. 2. Source: icd: docs/icd/ground-station-protocol.md (act.<actuator>.bypass: bit
 * 1, half 2). Status: imported.
 */
#define ST_BYPASS2_BIT 2

/* ---- OS view of the lanes (sim/os_json.c) ---------------------------------------------------- */

/*
 * Message layout: docs/icd/ground-station-protocol.md, "OS view".
 */

/**
 * Size of each OS view text buffer (os_config message, os array of the status message), bytes.
 *
 * a whole message must fit: the client rejects a truncated one. Valid range 4096 .. 16777216 bytes.
 * Source: design. Status: imported.
 */
#define OS_JSON_CAP (128u * 1024u)

/**
 * Records of each lane's RAM fault log given in the status message, count.
 *
 * limits the size of the status message, sent ST_STATUS_HZ times a second. Valid range 1 .. 256
 * count. Source: design. Status: imported.
 */
#define OS_JSON_FAULTS 12u

/**
 * Records of each lane's NVM fault log (kept across resets) given in the status message, count.
 *
 * Valid range 1 .. 256 count. Source: design. Status: imported.
 */
#define OS_JSON_NVM_FAULTS 6u

/**
 * Multiplier of the hash of the lanes' boot counts and run states that tells when to resend the OS
 * tables.
 *
 * an odd prime spreads the keys (as in Java's String.hashCode). Valid range 3 .. 4294967295.
 * Source: design. Status: imported.
 */
#define OS_JSON_HASH_MUL 31u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((ST_MAX_STEPS) >= 1u) && ((ST_MAX_STEPS) <= 100000u), prm_ST_MAX_STEPS);
AZOS_STATIC_ASSERT(((ST_EXIT_USAGE) >= 2) && ((ST_EXIT_USAGE) <= 2), prm_ST_EXIT_USAGE);
AZOS_STATIC_ASSERT(((ST_PATH_TEXT) >= 64) && ((ST_PATH_TEXT) <= 4096), prm_ST_PATH_TEXT);
AZOS_STATIC_ASSERT(((ST_URL_TEXT) >= 32) && ((ST_URL_TEXT) <= 256), prm_ST_URL_TEXT);
AZOS_STATIC_ASSERT(((ST_SHELL_TEXT) >= 64) && ((ST_SHELL_TEXT) <= 1024), prm_ST_SHELL_TEXT);
AZOS_STATIC_ASSERT(((ST_CMD_TOKENS) >= 4) && ((ST_CMD_TOKENS) <= 64), prm_ST_CMD_TOKENS);
AZOS_STATIC_ASSERT(((ST_JSON_INITIAL) >= 1024u) && ((ST_JSON_INITIAL) <= 16777216u), prm_ST_JSON_INITIAL);
AZOS_STATIC_ASSERT(((ST_JSON_GROWTH) >= 2u) && ((ST_JSON_GROWTH) <= 2u), prm_ST_JSON_GROWTH);
AZOS_STATIC_ASSERT(((ST_JSON_CTRL_END) >= 32u) && ((ST_JSON_CTRL_END) <= 32u), prm_ST_JSON_CTRL_END);
AZOS_STATIC_ASSERT(((ST_SIGNAL_NAME_TEXT) >= 16) && ((ST_SIGNAL_NAME_TEXT) <= 256), prm_ST_SIGNAL_NAME_TEXT);
AZOS_STATIC_ASSERT(((ST_GROUP_TEXT) >= 16) && ((ST_GROUP_TEXT) <= 256), prm_ST_GROUP_TEXT);
AZOS_STATIC_ASSERT(((ST_LANE_GROUP_TEXT) >= 8) && ((ST_LANE_GROUP_TEXT) <= 256), prm_ST_LANE_GROUP_TEXT);
AZOS_STATIC_ASSERT(((ST_INJECTED_TEXT) >= 32) && ((ST_INJECTED_TEXT) <= 1024), prm_ST_INJECTED_TEXT);
AZOS_STATIC_ASSERT(((ST_RIG_TEXT) >= 16) && ((ST_RIG_TEXT) <= 256), prm_ST_RIG_TEXT);
AZOS_STATIC_ASSERT(((ST_CBIT_JSON) >= 1024) && ((ST_CBIT_JSON) <= 1048576), prm_ST_CBIT_JSON);
AZOS_STATIC_ASSERT(((ST_NOISE_JSON) >= 256) && ((ST_NOISE_JSON) <= 65536), prm_ST_NOISE_JSON);
AZOS_STATIC_ASSERT(((ST_BYPASS1_BIT) >= 1) && ((ST_BYPASS1_BIT) <= 1), prm_ST_BYPASS1_BIT);
AZOS_STATIC_ASSERT(((ST_BYPASS2_BIT) >= 2) && ((ST_BYPASS2_BIT) <= 2), prm_ST_BYPASS2_BIT);
AZOS_STATIC_ASSERT(((OS_JSON_CAP) >= 4096u) && ((OS_JSON_CAP) <= 16777216u), prm_OS_JSON_CAP);
AZOS_STATIC_ASSERT(((OS_JSON_FAULTS) >= 1u) && ((OS_JSON_FAULTS) <= 256u), prm_OS_JSON_FAULTS);
AZOS_STATIC_ASSERT(((OS_JSON_NVM_FAULTS) >= 1u) && ((OS_JSON_NVM_FAULTS) <= 256u), prm_OS_JSON_NVM_FAULTS);
AZOS_STATIC_ASSERT((OS_JSON_HASH_MUL) >= 3u, prm_OS_JSON_HASH_MUL);

#endif /* SIM_STATUS_PARAMS_H */
