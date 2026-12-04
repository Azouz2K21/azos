/* GENERATED from params/sim_mission.ini by tools/gen_params.py - do not edit. */
/**
 * @file mission_params.h
 * @brief Constants of the simulator's mission data loader (sim/mission.c), in one block.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_mission.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_MISSION_PARAMS_H
#define SIM_MISSION_PARAMS_H

/**
 * Size of the mission JSON object written by sim_mission_json, bytes.
 *
 * Holds the route of HAL_ROUTE_MAX waypoints (about 160 bytes each), the planned path of
 * PLN_PATH_MAX points (about 120 bytes each) and the plan of the route (about 450 bytes a leg) with
 * margin. Source: assumed. Status: assumed.
 */
#define SIM_MISSION_JSON_MAX 32768u

/**
 * Bit flipped in a lane's route CRC by `route corrupt`.
 *
 * Implementation setting of the route commands. Source: assumed. Status: assumed.
 */
#define SIM_MISSION_CRC_FLIP 1u

/**
 * Longest waypoint text of `route load` (n,e,alt,spd,type), bytes.
 *
 * Implementation setting of the route commands. Source: assumed. Status: assumed.
 */
#define SIM_MISSION_WPT_TEXT 128

/**
 * Longest route-status reason in the mission JSON, bytes.
 *
 * Implementation setting of the route commands. Source: assumed. Status: assumed.
 */
#define SIM_MISSION_REASON_MAX 160

/**
 * Degrees per radian, deg/rad.
 *
 * Source: definition: 180 / pi degrees per radian.
 */
#define SIM_MISSION_R2D (180.0 / 3.14159265358979)

/**
 * Degrees in a full turn, deg.
 *
 * Source: definition: a full turn.
 */
#define SIM_MISSION_DEG_TURN 360.0

/**
 * Position of the first argument in a `route` command.
 *
 * route, subcommand, arguments. Source: assumed. Status: assumed.
 */
#define SIM_MISSION_ARG 2

/**
 * "route engage" with the game controller: from putting its lever in the detent to the FMS button,
 * s.
 *
 * The flight computers filter the lever (HLR-FCS-101): the detent is seen settled after a few
 * tenths of a second; the ground station waits 250 ms for its own lever (mission.js). Valid range
 * 0.1 .. 2.0 s. Source: design. Status: assumed.
 */
#define SIM_MISSION_ENGAGE_DELAY_S 0.5

/**
 * An uploaded route is checked against the simulator's terrain grids every this many metres, m.
 *
 * The grids are 20 km patches or more; 500 m finds every gap of interest in a 500 km route with
 * some 1000 checks. Valid range 10.0 .. 5000.0 m. Source: design. Status: assumed.
 */
#define SIM_MISSION_TERRAIN_STEP_M 500.0

/**
 * Fraction along each checked piece of a route where the terrain grids are looked up (its middle).
 *
 * Valid range 0.5 .. 0.5. Source: definition. Status: assumed.
 */
#define SIM_MISSION_TERRAIN_MID 0.5

/**
 * Metres per kilometre, m/km.
 *
 * Valid range 1000 .. 1000 m/km. Source: definition. Status: assumed.
 */
#define SIM_MISSION_M_PER_KM 1000.0

/**
 * Units of the uploaded altitudes (cm) and speeds (cm/s) per metre (per m/s), cm/m.
 *
 * Valid range 100 .. 100 cm/m. Source: icd: docs/icd/avionics-buses.md section 3, route segments.
 */
#define SIM_MISSION_CM_PER_M 100.0

/**
 * Lowest value of a signed 32-bit field of the route.
 *
 * Valid range -2147483648.0 .. -2147483648.0. Source: definition.
 */
#define SIM_MISSION_S32_MIN (-2147483648.0)

/**
 * Highest value of a signed 32-bit field of the route.
 *
 * Valid range 2147483647.0 .. 2147483647.0. Source: definition.
 */
#define SIM_MISSION_S32_MAX 2147483647.0

/**
 * Highest value of the 16-bit speed field of the route (655.35 m/s).
 *
 * Valid range 65535.0 .. 65535.0. Source: definition.
 */
#define SIM_MISSION_U16_MAX 65535.0

/**
 * Highest number of a plan request (`route plan <number>`).
 *
 * Valid range 4294967295.0 .. 4294967295.0. Source: definition.
 */
#define SIM_MISSION_U32_MAX 4294967295.0

/**
 * Per cent of a ratio, %.
 *
 * Valid range 100 .. 100 %. Source: definition.
 */
#define SIM_MISSION_PERCENT 100.0

/**
 * "route engage" leaves the game controller's lever alone when it is this close to the detent.
 *
 * Valid range 0.0 .. 0.05. Source: design. Status: assumed.
 */
#define SIM_MISSION_DETENT_TOL 0.01

#endif /* SIM_MISSION_PARAMS_H */
