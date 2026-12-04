/**
 * @file mission.h
 * @brief Mission data loader of the simulator: builds a flight-management route from `route`
 *        commands, uploads it to every lane through the HAL route register (with a CRC) and
 *        reports the mission for the ground station.
 *
 *  - `route clear`: empty the route being entered.
 *  - `route add <n> <e> <alt> <spd> [flyby|flyover|hover|land]`: append a waypoint (north and
 *    east of the origin, m; altitude above the origin elevation, m, or `gnd` for the ground
 *    under the point (a landing point picked on the map); ground speed on the leg to it, m/s;
 *    type, fly-by when omitted).
 *  - `route addgeo <lat> <lon> <alt> <spd> [type] [msa|none]`: the same by latitude and
 *    longitude (deg WGS-84), with the altitude above mean sea level (m, or `gnd`) and, after the
 *    type, the minimum safe altitude of the leg to the waypoint (m above mean sea level).
 *  - `route activate` (or `route upload`): upload the route to the lanes as WGS-84 positions
 *    (scaled integers, docs/icd/avionics-buses.md section 3), with the simulator's origin and
 *    the present field elevation (`env elev`) as its reference point and a new upload number,
 *    with the obstacle list of the world (sim/obstacles.h; an empty list after `obs know off`).
 *  - `route load <n,e,alt,spd[,type]> ...`: clear, add each waypoint and upload, in one line.
 *  - `route engage`: press the FMS button (same as `btn fms`).
 *  - `route corrupt [A|B|C]`: upload with a corrupted CRC in every lane or in one lane (fault
 *    injection: the lanes reject it, or disagree).
 */
#ifndef SIM_MISSION_H
#define SIM_MISSION_H

#include <stdbool.h>
#include <stddef.h>

#include "mission_params.h"
#include "world.h"

extern const char *const sim_fms_phase_names[FMS_PHASE_COUNT]; /**< Mission phase names. */
extern const char *const sim_route_stat_names[ROUTE_STAT_COUNT]; /**< Route status names. */
extern const char *const sim_fms_why_names[FMS_WHY_COUNT];       /**< Why the FMS is not engaged (fcs_fms_why_t). */
extern const char *const sim_wpt_type_names[HAL_WPT_COUNT];     /**< flyby, flyover, hover, land. */

/** Execute a `route` command (tok[0] is "route"); false when it is not understood. */
bool sim_mission_command(world_t *w, char **tok, int n);
/** Write the "mission" JSON object for the status message; returns the length. */
size_t sim_mission_json(const world_t *w, char *out, size_t size);

/** Why the FMS mode is not engaged, in words ("" for none or an unknown value). */
const char *sim_fms_why_text(uint8_t why);

#endif /* SIM_MISSION_H */
