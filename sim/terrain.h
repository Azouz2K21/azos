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
 * An origin can have several grids, all in its frame: the grid round the origin and patches along
 * routes flown from it (tools/build_terrain.py --route). The first grid holding a point gives its
 * height (the first loaded, then the others in file name order); a point outside them all takes
 * the nearest grid's edge value. At most TERRAIN_MAX_GRIDS grids and TERRAIN_MAX_TOTAL_POINTS
 * heights are held.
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

/** A further grid for the same origin (a patch along a route). */
typedef struct {
    double offset;       /**< Added to its stored heights (file elev - origin elevation in use). */
    double spacing;      /**< Grid spacing, m. */
    double n0, e0;       /**< Position of grid point (0, 0), m. */
    int nx, ny;          /**< Columns (east) and rows (north). */
    float *h;            /**< Heights, row-major, row 0 south (owned, malloc). */
} terrain_patch_t;

/** What terrain_load_dir found and loaded. */
typedef struct {
    int found;           /**< Grid files made for the origin. */
    int loaded;          /**< Of them loaded. */
    int refused;         /**< Of them not loaded: unreadable, or over the limits. */
    int skipped;         /**< Files in the folder that are no grids (corrupt or unreadable). */
    char err[TERRAIN_FIND_PATH_LEN]; /**< The first refusal ("" without). */
} terrain_dir_report_t;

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
    terrain_patch_t *patch; /**< Further grids for the origin, checked after this one (owned, malloc). */
    int n_patch;         /**< Their number. */
    size_t points;       /**< Heights held in all the grids. */
} terrain_t;

/** The ground in a corridor round a line (terrain_corridor). */
typedef struct {
    double h_max;        /**< Highest ground found, m above the origin's elevation (without the
                              image generator's correction); 0 when nothing is covered. */
    double h_min;        /**< Lowest ground found, m. */
    double n_max, e_max; /**< Where the highest ground is, m north and east of the origin. */
    long samples;        /**< Points of the corridor looked at. */
    long covered;        /**< Of them inside a grid: only these have a height. */
} terrain_corridor_t;

/** Flat ground (no grid). Does not free: use on zeroed or freed storage. */
void terrain_init(terrain_t *t);

/** Release the grids; the ground is flat at 0 again. */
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
 * Add a further grid from a file made for the same origin as the first (within
 * TERRAIN_ORIGIN_TOL_DEG); without a first grid, as terrain_load. false (err filled, the grids
 * kept) when it cannot be read, is for another origin, or is over TERRAIN_MAX_GRIDS or
 * TERRAIN_MAX_TOTAL_POINTS.
 */
bool terrain_add(terrain_t *t, const char *path, double origin_elev, char *err, size_t err_size);

/** Add a further grid from heights in memory (copied), as terrain_set; for tests. */
bool terrain_add_set(terrain_t *t, int nx, int ny, double spacing, double n0, double e0, const float *h);

/**
 * Load every grid file in a folder made for the origin (lat, lon), in file name order, the
 * grids held before released (corr kept). TERRAIN_FOUND when at least one loaded; TERRAIN_NONE
 * when none did; TERRAIN_NO_FOLDER when the folder cannot be read. rep (may be NULL) says what
 * was found, loaded and refused.
 */
terrain_find_t terrain_load_dir(terrain_t *t, const char *dir, double lat, double lon, double origin_elev,
                                terrain_dir_report_t *rep);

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

/** true when (north, east) is inside one of the grids (false when no grid is loaded). */
bool terrain_inside(const terrain_t *t, double n, double e);

/**
 * The highest and lowest ground of the grids within half_width m of the line from (n0, e0) to
 * (n1, e1): every point of a lattice of step m along and across the line, and round its two
 * ends with caps (a point farther than half_width from the line is left out). Points outside
 * every grid have no height: they are counted in samples and not in covered, so the caller knows
 * how much of the corridor the grids hold. For the minimum safe altitudes of a route
 * (sim/route_plan.h).
 */
void terrain_corridor(const terrain_t *t, double n0, double e0, double n1, double e1, double half_width, double step,
                      bool caps, terrain_corridor_t *out);

/** Ground height above the origin's elevation at (north, east), m, with corr; corr alone when no
    grid is loaded. */
double terrain_height(const terrain_t *t, double n, double e);

/**
 * Ground height and its slope at (north, east): dh_dn and dh_de are the rise per metre north
 * and east (0 outside the grid along that axis and when no grid is loaded).
 */
double terrain_sample(const terrain_t *t, double n, double e, double *dh_dn, double *dh_de);

#endif /* SIM_TERRAIN_H */
