/**
 * @file geo_start.h
 * @brief Start location of the simulator: the last geo origin the user set (`geo origin` from the
 *        ground station), kept in a small file next to the NVM folder and set again at the next
 *        start; Seattle-Tacoma (KSEA, GEO_START_*) when none was kept. Test equipment, not
 *        airborne software.
 *
 * The file (GEO_SAVE_FILE) holds one `geo origin <lat> <lon> <elev> [name]` command line. Only a
 * line that starts with `geo origin` and that the command language accepts is used.
 */
#ifndef SIM_GEO_START_H
#define SIM_GEO_START_H

#include <stdbool.h>
#include <stddef.h>

#include "world.h"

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

#endif
