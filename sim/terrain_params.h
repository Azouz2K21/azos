/* GENERATED from params/sim_terrain.ini by tools/gen_params.py - do not edit. */
/**
 * @file terrain_params.h
 * @brief Constants of the real-world terrain and geo-reference in the simulator (sim/terrain.c,
 *        sim/commands.c "geo", sim/heli.c terrain contact, sim/world.c), with units and meaning.
 *        Test equipment, not airborne software.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_terrain.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_TERRAIN_PARAMS_H
#define SIM_TERRAIN_PARAMS_H

/* ---- Grid file (tools/build_terrain.py writes it; format in terrain.h) ----------------------- */

/**
 * File signature, 8 characters, first bytes of every grid file.
 *
 * Source: assumed. Status: assumed.
 */
#define TERRAIN_MAGIC "AZOSTER1"

/**
 * Length of the signature, bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define TERRAIN_MAGIC_LEN 8

/**
 * Header size, bytes: signature, 6 doubles, 2 uint32.
 *
 * Source: assumed. Status: assumed.
 */
#define TERRAIN_HEADER 64

/**
 * File name extension of grid files searched in the terrain folder.
 *
 * Source: assumed. Status: assumed.
 */
#define TERRAIN_EXT ".azt"

/**
 * Largest grid side accepted, points.
 *
 * 4000 x 4000 floats = 64 MB. Source: assumed. Status: assumed.
 */
#define TERRAIN_MAX_POINTS 4000

/**
 * Smallest grid side accepted, points.
 *
 * bilinear needs 2. Source: assumed. Status: assumed.
 */
#define TERRAIN_MIN_POINTS 2

/**
 * Finest grid spacing accepted, m.
 *
 * Source: assumed. Status: assumed.
 */
#define TERRAIN_MIN_SPACING_M 1.0

/**
 * Coarsest grid spacing accepted, m.
 *
 * Source: assumed. Status: assumed.
 */
#define TERRAIN_MAX_SPACING_M 10000.0

/**
 * A grid belongs to an origin when its origin is within this, deg.
 *
 * 1e-4 deg is about 11 m. Source: analysis: 1e-4 deg is about 11 m. Status: imported.
 */
#define TERRAIN_ORIGIN_TOL_DEG 1e-4

/**
 * Default folder searched for a grid after "geo origin".
 *
 * relative to the working directory. Source: assumed. Status: assumed.
 */
#define TERRAIN_DEFAULT_DIR "terrain_cache"

/* ---- Geo-reference ("geo origin") ------------------------------------------------------------ */

/**
 * Default origin latitude, deg: the simulator's own pad.
 *
 * groundstation/js/geo.js DEFAULT_ORIGIN. Source: assumed. Status: assumed.
 */
#define GEO_DEFAULT_LAT 52.0

/**
 * Default origin longitude, deg.
 *
 * Source: assumed. Status: assumed.
 */
#define GEO_DEFAULT_LON 5.0

/**
 * Default origin name.
 *
 * Source: assumed. Status: assumed.
 */
#define GEO_DEFAULT_NAME "AZOS pad"

/**
 * Largest origin latitude accepted, deg.
 *
 * the flat frame degenerates at the poles. Source: assumed. Status: assumed.
 */
#define GEO_MAX_LAT_DEG 89.0

/**
 * Largest origin longitude magnitude accepted, deg.
 *
 * Source: assumed. Status: assumed.
 */
#define GEO_MAX_LON_DEG 180.0

/**
 * Lowest origin elevation accepted, m above MSL.
 *
 * the Dead Sea shore is about -430 m. Source: analysis: the Dead Sea shore is about -430 m. Status:
 * imported.
 */
#define GEO_MIN_ELEV_M (-500.0)

/**
 * Highest origin elevation accepted, m above MSL.
 *
 * Source: assumed. Status: assumed.
 */
#define GEO_MAX_ELEV_M 9000.0

/**
 * Field elevation range of the atmosphere model ("env elev"), m: the origin elevation is clamped to
 * it.
 *
 * Source: assumed. Status: assumed.
 */
#define GEO_ENV_ELEV_MIN_M (-400.0)

/**
 * Field elevation range of the atmosphere model ("env elev"), m: the origin elevation is clamped to
 * it.
 *
 * Source: assumed. Status: assumed.
 */
#define GEO_ENV_ELEV_MAX_M 5000.0

/* ---- Ground station local settings (sim/server.c) -------------------------------------------- */

/**
 * URL of the optional, gitignored ground-station settings file.
 *
 * groundstation/local_config.json, e.g. the Google Map Tiles API key. When it does not exist the
 * server answers "{}" instead of 404, so the browser does not log a failed request on every start.
 * Source: assumed. Status: assumed.
 */
#define GS_LOCAL_CONFIG_URL "/local_config.json"

/* ---- Skid contact and crash checks on terrain (sim/heli.c, only with a grid loaded) ---------- */

/**
 * Tangential stiffness of a stuck skid (static friction spring), N/m.
 *
 * Source: assumed. Status: assumed.
 */
#define TERRAIN_SKID_KT 60000.0

/**
 * Points round the main rotor disc edge checked against the ground for a rotor strike.
 *
 * Source: assumed. Status: assumed.
 */
#define TERRAIN_ROTOR_CHECK_POINTS 8

#endif /* SIM_TERRAIN_PARAMS_H */
