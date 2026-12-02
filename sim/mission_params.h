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
 * Holds the route of HAL_ROUTE_MAX waypoints (about 80 bytes each) and the planned path of
 * PLN_PATH_MAX points (about 120 bytes each) with margin. Source: assumed. Status: assumed.
 */
#define SIM_MISSION_JSON_MAX 16384u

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

#endif /* SIM_MISSION_PARAMS_H */
