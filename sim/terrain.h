/**
 * @file terrain.h
 * @brief Terrain heights about the geo-reference origin, for the simulator's skid contact, radar
 *        altimeter and wind near the ground (test equipment, not airborne software).
 *
 * A regular grid in the simulator's flat frame (north and east from the origin, the
 * azimuthal-equidistant projection of groundstation/js/geo.js): rows go north, columns go east,
 * at a fixed spacing. Heights are metres above the origin's elevation, so the simulator's
 * altitude (height above the origin's elevation) and the terrain share one datum. Between grid
 * points the height is bilinear; outside the grid it is the nearest edge value. With no grid
 * loaded the ground is flat at height 0, exactly as without this module.
 *
 * File format (".azt", little-endian), written by tools/build_terrain.py:
 *
 *     offset  type        field
 *          0  char[8]     magic "AZOSTER1"
 *          8  double      lat      origin latitude, deg WGS84
 *         16  double      lon      origin longitude, deg WGS84
 *         24  double      elev     origin elevation the heights are relative to, m above MSL
 *         32  double      spacing  grid spacing, m
 *         40  double      n0       north of grid point (row 0, column 0), m: the south-west corner
 *         48  double      e0       east of that grid point, m
 *         56  uint32      nx       columns (eastward)
 *         60  uint32      ny       rows (northward)
 *         64  float[ny][nx]        heights above elev, m; row 0 is the southernmost
 */
#ifndef SIM_TERRAIN_H
#define SIM_TERRAIN_H

#include <stdbool.h>
#include <stddef.h>

#include "terrain_params.h"

/** Outcome of terrain_find. */
typedef enum {
    TERRAIN_FOUND = 0,     /**< A grid for the origin was found. */
    TERRAIN_NONE,          /**< The folder holds no grid for the origin. */
    TERRAIN_NO_FOLDER      /**< The folder cannot be read (missing, or no folder configured). */
} terrain_find_t;

/** A terrain grid, or flat ground when not loaded. */
typedef struct {
    bool loaded;         /**< A grid is present. */
    double lat, lon;     /**< Origin the grid was made for, deg. */
    double elev;         /**< Elevation the stored heights are relative to, m above MSL. */
    double offset;       /**< Added to every stored height (file elev - origin elevation in use). */
    double spacing;      /**< Grid spacing, m. */
    double n0, e0;       /**< Position of grid point (0, 0), m. */
    int nx, ny;          /**< Columns (east) and rows (north). */
    float *h;            /**< Heights, row-major, row 0 south (owned, malloc). */
    double h_min, h_max; /**< Lowest and highest height in the grid (with offset), m. */
    char path[TERRAIN_PATH_LEN]; /**< File it came from ("" when made in memory). */
    double corr;         /**< Added to every height: the image generator's ground minus this grid's
                              under the aircraft (sim/ig_host.c, slewed in world_step), m; 0
                              without an image generator. */
    bool corr_on;        /**< corr is in use: the ground is the terrain path even without a grid. */
} terrain_t;

/** Flat ground (no grid). Does not free: use on zeroed or freed storage. */
void terrain_init(terrain_t *t);

/** Release the grid; the ground is flat at 0 again. */
void terrain_free(terrain_t *t);

/**
 * Load a grid file. Heights become relative to origin_elev (the elevation of the origin in use):
 * offset = file elev - origin_elev. false (and err filled, the previous grid kept) when the
 * file cannot be read or is not a terrain grid.
 */
bool terrain_load(terrain_t *t, const char *path, double origin_elev, char *err, size_t err_size);

/**
 * Make a grid from heights in memory (copied): nx columns east by ny rows north, spacing m, point
 * (0, 0) at (n0, e0). For tests and synthetic terrain. false when the size is not acceptable.
 */
bool terrain_set(terrain_t *t, int nx, int ny, double spacing, double n0, double e0, const float *h);

/**
 * Look in a folder for a grid file (*.azt) made for the origin (lat, lon), within
 * TERRAIN_ORIGIN_TOL_DEG. TERRAIN_FOUND and path filled with the first match; TERRAIN_NONE when
 * the folder has none; TERRAIN_NO_FOLDER when the folder cannot be read. *skipped counts the
 * grid files that could not be read (corrupt or unreadable), so the caller can report them.
 */
terrain_find_t terrain_find(const char *dir, double lat, double lon, char *path, size_t path_size, int *skipped);

/**
 * true when the ground is not the plain flat ground at height 0: a grid is loaded, or the image
 * generator's correction is in use. Without either the simulator keeps its flat-ground model.
 */
bool terrain_active(const terrain_t *t);

/** Ground height without the image generator's correction (corr), m. */
double terrain_height_raw(const terrain_t *t, double n, double e);

/** true when (north, east) is inside the grid (false when no grid is loaded). */
bool terrain_inside(const terrain_t *t, double n, double e);

/** Ground height above the origin's elevation at (north, east), m, with corr; corr alone when no
    grid is loaded. */
double terrain_height(const terrain_t *t, double n, double e);

/**
 * Ground height and its slope at (north, east): dh_dn and dh_de are the rise per metre north
 * and east (0 outside the grid along that axis and when no grid is loaded).
 */
double terrain_sample(const terrain_t *t, double n, double e, double *dh_dn, double *dh_de);

#endif /* SIM_TERRAIN_H */
