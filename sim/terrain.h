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

#define TERRAIN_MAGIC "AZOSTER1"
#define TERRAIN_HEADER 64
#define TERRAIN_MAX_POINTS 4000 /**< Largest grid side accepted (points). */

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
    char path[200];      /**< File it came from ("" when made in memory). */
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
 * Look in a folder for a grid file (*.azt) made for the origin (lat, lon), within about 10 m.
 * true and path filled with the first match; false when there is none (or no such folder).
 */
bool terrain_find(const char *dir, double lat, double lon, char *path, size_t path_size);

/** Ground height above the origin's elevation at (north, east), m; 0 when no grid is loaded. */
double terrain_height(const terrain_t *t, double n, double e);

/**
 * Ground height and its slope at (north, east): dh_dn and dh_de are the rise per metre north
 * and east (0 outside the grid along that axis and when no grid is loaded).
 */
double terrain_sample(const terrain_t *t, double n, double e, double *dh_dn, double *dh_de);

#endif /* SIM_TERRAIN_H */
