/**
 * @file mission.h
 * @brief Mission data loader of the simulator: builds a flight-management route from `route`
 *        commands, uploads it to every lane through the HAL route register (with a CRC) and
 *        reports the mission for the ground station.
 *
 *  - `route clear`: empty the route being entered.
 *  - `route add <n> <e> <alt> <spd> [flyby|flyover|hover|land]`: append a waypoint (north and
 *    east of the origin, m; altitude above the origin elevation, m; ground speed on the leg to
 *    it, m/s; type, fly-by when omitted).
 *  - `route activate` (or `route upload`): upload the route to the lanes with the present field
 *    elevation (`env elev`) as origin elevation and a new upload number.
 *  - `route load <n,e,alt,spd[,type]> ...`: clear, add each waypoint and upload, in one line.
 *  - `route engage`: press the FMS button (same as `btn fms`).
 *  - `route corrupt [A|B|C]`: upload with a corrupted CRC in every lane or in one lane (fault
 *    injection: the lanes reject it, or disagree).
 */
#ifndef SIM_MISSION_H
#define SIM_MISSION_H

#include <stdbool.h>
#include <stddef.h>

#include "world.h"

/* ---- Simulator mission constants (one block) ------------------------------------------------ */

/** Size of the mission JSON object written by sim_mission_json, bytes. */
#define SIM_MISSION_JSON_MAX 4096u
/** Bit flipped in a lane's route CRC by `route corrupt`. */
#define SIM_MISSION_CRC_FLIP 1u
/** Longest waypoint text of `route load` (n,e,alt,spd,type), bytes. */
#define SIM_MISSION_WPT_TEXT 128
/** Most fields in a waypoint of `route load`. */
#define SIM_MISSION_WPT_FIELDS 5
/** Degrees per radian. */
#define SIM_MISSION_R2D (180.0 / 3.14159265358979)

extern const char *const sim_fms_phase_names[FMS_PHASE_COUNT]; /**< Mission phase names. */
extern const char *const sim_route_stat_names[ROUTE_STAT_COUNT]; /**< Route status names. */
extern const char *const sim_wpt_type_names[4];                 /**< flyby, flyover, hover, land. */

/** Execute a `route` command (tok[0] is "route"); false when it is not understood. */
bool sim_mission_command(world_t *w, char **tok, int n);
/** Write the "mission" JSON object for the status message; returns the length. */
size_t sim_mission_json(const world_t *w, char *out, size_t size);

#endif /* SIM_MISSION_H */
