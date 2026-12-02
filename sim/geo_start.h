/**
 * @file geo_start.h
 * @brief Start location of the simulator: the last geo origin the user set (`geo origin` from the
 *        ground station), kept in a small file next to the NVM folder and set again at the next
 *        start; Seattle-Tacoma (KSEA, GEO_START_*) when none was kept. Test equipment, not
 *        airborne software.
 *
 * The file (GEO_SAVE_FILE) holds one `geo origin <lat> <lon> <elev> [name]` command line. Only a
 * line that starts with `geo origin` and that the command language accepts is used.
 *
 * Start spot: the reference point of an airport is no place to stand (at a large airport it is
 * among the terminal buildings). When the geo origin is the reference point of an airport in the
 * table of start spots (GEO_SPOT_FILE in the ground station folder, tools/gen_airport_spots.py:
 * a helipad, else the low end of the longest runway), a start that names no place (a reset, `start
 * ground` without n= and e=, the start after `geo origin`, the simulator's own start) is on that
 * spot, heading along the runway. The origin itself stays where it was set: routes, obstacles,
 * terrain grids and the mission page measure from it. Scenario files start where they say.
 */
#ifndef SIM_GEO_START_H
#define SIM_GEO_START_H

#include <stdbool.h>
#include <stddef.h>

#include "terrain_params.h"
#include "world.h"

/** The start spot of a geo origin. */
typedef struct {
    bool found;               /**< The origin is the reference point of an airport that has a spot. */
    double n, e;              /**< The spot from the origin, m (the simulator's north and east). */
    double hdg;               /**< Heading there, deg from the simulator's north (along the runway). */
    char name[GEO_SPOT_TEXT]; /**< "KLAX RWY 7L". */
} geo_spot_t;

/** Path of the start-location file: GEO_SAVE_FILE in the folder that holds the NVM folder (the
    current folder for a bare name). False, and out empty, without an NVM folder: nothing kept. */
bool geo_start_path(const char *nvm_dir, char *out, size_t size);

/** Whether a command line sets the geo origin (`geo origin ...`). */
bool geo_start_is_origin(const char *line);

/** Keep the world's geo origin in the file as a `geo origin` line; false when it cannot be
    written (or path is empty). */
bool geo_start_save(const world_t *w, const char *path);

/** Set the start location: the origin kept in the file when it holds a valid `geo origin` line,
    else KSEA (GEO_START_*). True when the kept origin was used. */
bool geo_start_apply(world_t *w, const char *path);

/** Path of the table of start spots: GEO_SPOT_FILE in the ground station folder; false, and out
    empty, when it does not fit. */
bool geo_start_spot_path(const char *root, char *out, size_t size);

/** The start spot of the world's geo origin: looked up in the table when the origin is new, kept
    until it changes. Never NULL; found is false when the origin is no airport's reference point,
    the airport has no spot or there is no table. */
const geo_spot_t *geo_start_spot(const world_t *w, const char *file);

/** Reset as world_reset, on the start spot of the origin (at the origin when it has none): on the
    ground, in the hover or in the cruise above it, heading along the runway. */
void geo_start_reset(world_t *w, const char *file, heli_reset_t mode);

/** A `start` command that names no place (no n= and no e=): the same line with the start spot's
    north and east, and its heading when the line gives none. False, and out the line as it is,
    when it names a place, is no start command, or the origin has no spot. */
bool geo_start_rewrite(const world_t *w, const char *file, const char *line, char *out, size_t size);

/** Say in the event log where the start spot of the origin is (nothing when it has none). */
void geo_start_say(world_t *w, const char *file);

#endif
