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

#include "azos/azos_types.h"

/* ---- Grid file (tools/build_terrain.py writes it; format in terrain.h) ----------------------- */

/**
 * File signature, 8 characters, first bytes of every grid file.
 *
 * Source: icd: terrain grid file format (sim/terrain.h, tools/build_terrain.py). Status: imported.
 */
#define TERRAIN_MAGIC "AZOSTER1"

/**
 * Length of the signature, bytes.
 *
 * Valid range 8 .. 8 bytes. Source: icd: terrain grid file format (sim/terrain.h,
 * tools/build_terrain.py). Status: imported.
 */
#define TERRAIN_MAGIC_LEN 8

/**
 * Size of a double field of the header (IEEE 754 binary64, little-endian), bytes.
 *
 * Valid range 8 .. 8 bytes. Source: icd: terrain grid file format (sim/terrain.h,
 * tools/build_terrain.py). Status: imported.
 */
#define TERRAIN_F64_SIZE 8

/**
 * Size of a uint32 field of the header (little-endian), bytes.
 *
 * Valid range 4 .. 4 bytes. Source: icd: terrain grid file format (sim/terrain.h,
 * tools/build_terrain.py). Status: imported.
 */
#define TERRAIN_U32_SIZE 4

/**
 * Size of one height after the header (IEEE 754 binary32, little-endian), bytes.
 *
 * Valid range 4 .. 4 bytes. Source: icd: terrain grid file format (sim/terrain.h,
 * tools/build_terrain.py). Status: imported.
 */
#define TERRAIN_H_SIZE 4u

/**
 * Header offset: Origin latitude (double, deg WGS 84), bytes.
 *
 * Valid range 8 .. 8 bytes. Source: icd: terrain grid file format (sim/terrain.h,
 * tools/build_terrain.py). Status: imported.
 */
#define TERRAIN_OFS_LAT TERRAIN_MAGIC_LEN

/**
 * Header offset: Origin longitude (double, deg WGS 84), bytes.
 *
 * Valid range 16 .. 16 bytes. Source: icd: terrain grid file format (sim/terrain.h,
 * tools/build_terrain.py). Status: imported.
 */
#define TERRAIN_OFS_LON (TERRAIN_OFS_LAT + TERRAIN_F64_SIZE)

/**
 * Header offset: Elevation the heights are relative to (double, m above MSL), bytes.
 *
 * Valid range 24 .. 24 bytes. Source: icd: terrain grid file format (sim/terrain.h,
 * tools/build_terrain.py). Status: imported.
 */
#define TERRAIN_OFS_ELEV (TERRAIN_OFS_LON + TERRAIN_F64_SIZE)

/**
 * Header offset: Grid spacing (double, m), bytes.
 *
 * Valid range 32 .. 32 bytes. Source: icd: terrain grid file format (sim/terrain.h,
 * tools/build_terrain.py). Status: imported.
 */
#define TERRAIN_OFS_SPACING (TERRAIN_OFS_ELEV + TERRAIN_F64_SIZE)

/**
 * Header offset: North of grid point (0, 0) (double, m), bytes.
 *
 * Valid range 40 .. 40 bytes. Source: icd: terrain grid file format (sim/terrain.h,
 * tools/build_terrain.py). Status: imported.
 */
#define TERRAIN_OFS_N0 (TERRAIN_OFS_SPACING + TERRAIN_F64_SIZE)

/**
 * Header offset: East of grid point (0, 0) (double, m), bytes.
 *
 * Valid range 48 .. 48 bytes. Source: icd: terrain grid file format (sim/terrain.h,
 * tools/build_terrain.py). Status: imported.
 */
#define TERRAIN_OFS_E0 (TERRAIN_OFS_N0 + TERRAIN_F64_SIZE)

/**
 * Header offset: Columns, eastward (uint32), bytes.
 *
 * Valid range 56 .. 56 bytes. Source: icd: terrain grid file format (sim/terrain.h,
 * tools/build_terrain.py). Status: imported.
 */
#define TERRAIN_OFS_NX (TERRAIN_OFS_E0 + TERRAIN_F64_SIZE)

/**
 * Header offset: Rows, northward (uint32), bytes.
 *
 * Valid range 60 .. 60 bytes. Source: icd: terrain grid file format (sim/terrain.h,
 * tools/build_terrain.py). Status: imported.
 */
#define TERRAIN_OFS_NY (TERRAIN_OFS_NX + TERRAIN_U32_SIZE)

/**
 * Header size: signature, 6 doubles, 2 uint32; the heights follow, bytes.
 *
 * Valid range 64 .. 64 bytes. Source: icd: terrain grid file format (sim/terrain.h,
 * tools/build_terrain.py). Status: imported.
 */
#define TERRAIN_HEADER (TERRAIN_OFS_NY + TERRAIN_U32_SIZE)

/**
 * Largest latitude magnitude a grid file may give (a larger one is a bad header), deg.
 *
 * Valid range 90.0 .. 90.0 deg. Source: definition: WGS 84 latitude range. Status: imported.
 */
#define TERRAIN_FILE_LAT_MAX 90.0

/**
 * Largest longitude magnitude a grid file may give (a larger one is a bad header), deg.
 *
 * Valid range 180.0 .. 180.0 deg. Source: definition: WGS 84 longitude range. Status: imported.
 */
#define TERRAIN_FILE_LON_MAX 180.0

/**
 * Size of the file name kept with a loaded grid, with its terminating zero, bytes.
 *
 * Valid range 64 .. 4096 bytes. Source: design. Status: imported.
 */
#define TERRAIN_PATH_LEN 200

/**
 * Size of a candidate path (folder, file name, terminating zero) while searching a folder, bytes.
 *
 * Valid range 260 .. 4096 bytes. Source: design. Status: imported.
 */
#define TERRAIN_FIND_PATH_LEN 400

/**
 * Grid points of one cell along an axis: the last cell of a side of n points starts at point n -
 * TERRAIN_CELL_POINTS, points.
 *
 * Valid range 2 .. 2 points. Source: definition: bilinear interpolation between the two
 * neighbouring points of each axis. Status: imported.
 */
#define TERRAIN_CELL_POINTS 2

/**
 * Start of the search for the lowest and highest grid height (beyond any real height), m.
 *
 * Valid range 1e30 .. 1e30 m. Source: design: numerical guard. Status: imported.
 */
#define TERRAIN_H_SENTINEL 1e30

/**
 * File name extension of grid files searched in the terrain folder.
 *
 * Implementation setting of the terrain grid. Source: assumed. Status: assumed.
 */
#define TERRAIN_EXT ".azt"

/**
 * Largest grid side accepted, points.
 *
 * 4000 x 4000 floats = 64 MB. Source: assumed. Status: assumed.
 */
#define TERRAIN_MAX_POINTS 4000

/**
 * Most grids loaded for one origin: the origin's grid and the patches along routes, grids.
 *
 * A 540 km route makes some 60 patches of 20 km (tools/build_terrain.py --route); 256 leaves room
 * for several routes from one origin. Valid range 1 .. 4096 grids. Source: design. Status: assumed.
 */
#define TERRAIN_MAX_GRIDS 256

/**
 * Most heights held in all the grids of an origin together, points.
 *
 * 32 M floats = 128 MB: the 40 km grid at 30 m (1.8 M points) and some 280 route patches of 20 km
 * at 60 m (111 k points each). Grids beyond it are not loaded (reported). Valid range 16 ..
 * 200000000 points. Source: design. Status: assumed.
 */
#define TERRAIN_MAX_TOTAL_POINTS 32000000

/**
 * Smallest grid side accepted, points.
 *
 * bilinear needs 2. Source: assumed. Status: assumed.
 */
#define TERRAIN_MIN_POINTS 2

/**
 * Finest grid spacing accepted, m.
 *
 * Implementation setting of the terrain grid. Source: assumed. Status: assumed.
 */
#define TERRAIN_MIN_SPACING_M 1.0

/**
 * Coarsest grid spacing accepted, m.
 *
 * Implementation setting of the terrain grid. Source: assumed. Status: assumed.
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
 * Latitude of the simulator's start location when no origin was saved (sim/geo_start.c):
 * Seattle-Tacoma (KSEA), deg.
 *
 * The pad of GEO_DEFAULT_LAT/LON is open country; a real airport is a better first start. Valid
 * range -90.0 .. 90.0 deg. Source: design: KSEA, runway 16L area. Status: assumed.
 */
#define GEO_START_LAT 47.46380

/**
 * Longitude of the start location when no origin was saved, deg.
 *
 * Valid range -180.0 .. 180.0 deg. Source: design: KSEA, runway 16L area. Status: assumed.
 */
#define GEO_START_LON (-122.30800)

/**
 * Field elevation of the start location when no origin was saved, m.
 *
 * Valid range GEO_MIN_ELEV_M .. GEO_MAX_ELEV_M m. Source: design: KSEA field elevation, 433 ft.
 * Status: assumed.
 */
#define GEO_START_ELEV_M 132.0

/**
 * Name of the start location when no origin was saved.
 *
 * Source: design. Status: assumed.
 */
#define GEO_START_NAME "KSEA"

/**
 * File, next to the NVM folder, that keeps the last geo origin the user set, as a "geo origin"
 * command line; read at the next start.
 *
 * Source: design. Status: assumed.
 */
#define GEO_SAVE_FILE "geo_origin.cfg"

/**
 * Table of airport start spots in the ground station folder (tools/gen_airport_spots.py): a
 * helipad, or the low end of the longest runway, of each airport that has one with coordinates.
 *
 * Source: design. Status: assumed.
 */
#define GEO_SPOT_FILE "data/airport_spots.txt"

/**
 * A geo origin this near an airport's reference point is that airport: a start at the origin is a
 * start on the airport's spot (sim/geo_start.c), m.
 *
 * The pages send the reference point to 0.1 m; the reference point of a large airport is in its
 * terminal area, among the buildings. Valid range 1.0 .. 1000.0 m. Source: design. Status: assumed.
 */
#define GEO_SPOT_ARP_M 30.0

/**
 * Name of a start spot with its terminating zero ("KLAX RWY 7L"), bytes.
 *
 * Valid range 24 .. 64 bytes. Source: design. Status: assumed.
 */
#define GEO_SPOT_TEXT 32u

/**
 * Longest line of the start spot table, bytes.
 *
 * Valid range 96 .. 1024 bytes. Source: design. Status: assumed.
 */
#define GEO_SPOT_LINE_MAX 160u

/**
 * Fields of a line of the start spot table, count.
 *
 * Valid range 8 .. 8 count. Source: design: tools/gen_airport_spots.py. Status: assumed.
 */
#define GEO_SPOT_FIELDS 8

/**
 * Compass points used to say where a start spot is from the reference point, count.
 *
 * Valid range 8 .. 8 count. Source: definition.
 */
#define GEO_SPOT_DIRS 8u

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
 * Implementation setting of the terrain grid. Source: assumed. Status: assumed.
 */
#define TERRAIN_SKID_KT 60000.0

/**
 * Points round the main rotor disc edge checked against the ground for a rotor strike.
 *
 * Implementation setting of the terrain grid. Source: assumed. Status: assumed.
 */
#define TERRAIN_ROTOR_CHECK_POINTS 8

/* ---- Terrain built by the simulator (sim/terrain_job.c) -------------------------------------- */

/**
 * The terrain tool, relative to the folder that holds the ground-station folder.
 *
 * Source: design: mission-planning.md section 5.
 */
#define TJ_TOOL "tools/build_terrain.py"

/**
 * Python 3 interpreter started on Windows when AZOS_PYTHON is not set.
 *
 * Source: design: mission-planning.md section 5.
 */
#define TJ_PYTHON_WIN "python"

/**
 * Python 3 interpreter started on other systems when AZOS_PYTHON is not set.
 *
 * Source: design: mission-planning.md section 5.
 */
#define TJ_PYTHON_POSIX "python3"

/**
 * Environment variable that names the Python 3 interpreter.
 *
 * Source: design: mission-planning.md section 5.
 */
#define TJ_ENV_PYTHON "AZOS_PYTHON"

/**
 * Environment variable that names the terrain tool (a test puts a stand-in there).
 *
 * Source: design: mission-planning.md section 5.
 */
#define TJ_ENV_TOOL "AZOS_TERRAIN_TOOL"

/**
 * The tool's progress file in the terrain folder.
 *
 * Source: design: mission-planning.md section 5.
 */
#define TJ_LOG_NAME "build_terrain.log"

/**
 * Room for a line of progress or the reason of a failure, bytes.
 *
 * Valid range 40 .. 1000 bytes. Source: definition.
 */
#define TJ_TEXT_LEN 200

/**
 * Room for the path of the tool and of its log, bytes.
 *
 * Valid range 64 .. 4096 bytes. Source: definition.
 */
#define TJ_PATH_LEN 512

/**
 * Room for the command that starts the tool, bytes.
 *
 * A route of 17 points of 24 characters, three paths and the options. Valid range 512 .. 32000
 * bytes. Source: definition.
 */
#define TJ_CMD_LEN 4096

/**
 * Room for one line of the tool's log, bytes.
 *
 * Valid range 64 .. 4096 bytes. Source: definition.
 */
#define TJ_LINE_LEN 512

/**
 * Numbers of a PROGRESS line: steps done and in all, count.
 *
 * Valid range 2 .. 2 count. Source: definition.
 */
#define TJ_PROGRESS_FIELDS 2

/**
 * Exit status of a shell that did not find the program.
 *
 * Valid range 127 .. 127. Source: standard: POSIX sh.
 */
#define TJ_EXIT_NO_EXEC 127

/**
 * Exit status of the Windows command processor that did not find the program.
 *
 * Valid range 9009 .. 9009. Source: definition.
 */
#define TJ_EXIT_NO_PYTHON 9009

/**
 * Time between two looks at the tool's progress, s.
 *
 * Valid range 0.05 .. 10.0 s. Source: design: mission-planning.md section 5.
 */
#define TJ_POLL_S 0.5

/**
 * Room for one point "lat,lon/" of the route given to the tool, bytes.
 *
 * Valid range 24 .. 100 bytes. Source: definition.
 */
#define TJ_ROUTE_POINT_LEN 40

/**
 * The aircraft farther than this from the origin is a point of the route given to the terrain tool,
 * m.
 *
 * After a start at an airport the aircraft stands on a helipad or a runway end up to 3 km from the
 * origin: the first leg, and its corridor, start there. Valid range 1.0 .. 1000.0 m. Source:
 * design: mission-planning.md section 5.
 */
#define TJ_START_OFF_M 50.0

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((TERRAIN_MAGIC_LEN) >= 8) && ((TERRAIN_MAGIC_LEN) <= 8), prm_TERRAIN_MAGIC_LEN);
AZOS_STATIC_ASSERT(((TERRAIN_F64_SIZE) >= 8) && ((TERRAIN_F64_SIZE) <= 8), prm_TERRAIN_F64_SIZE);
AZOS_STATIC_ASSERT(((TERRAIN_U32_SIZE) >= 4) && ((TERRAIN_U32_SIZE) <= 4), prm_TERRAIN_U32_SIZE);
AZOS_STATIC_ASSERT(((TERRAIN_H_SIZE) >= 4u) && ((TERRAIN_H_SIZE) <= 4u), prm_TERRAIN_H_SIZE);
AZOS_STATIC_ASSERT(((TERRAIN_OFS_LAT) >= 8) && ((TERRAIN_OFS_LAT) <= 8), prm_TERRAIN_OFS_LAT);
AZOS_STATIC_ASSERT(((TERRAIN_OFS_LON) >= 16) && ((TERRAIN_OFS_LON) <= 16), prm_TERRAIN_OFS_LON);
AZOS_STATIC_ASSERT(((TERRAIN_OFS_ELEV) >= 24) && ((TERRAIN_OFS_ELEV) <= 24), prm_TERRAIN_OFS_ELEV);
AZOS_STATIC_ASSERT(((TERRAIN_OFS_SPACING) >= 32) && ((TERRAIN_OFS_SPACING) <= 32), prm_TERRAIN_OFS_SPACING);
AZOS_STATIC_ASSERT(((TERRAIN_OFS_N0) >= 40) && ((TERRAIN_OFS_N0) <= 40), prm_TERRAIN_OFS_N0);
AZOS_STATIC_ASSERT(((TERRAIN_OFS_E0) >= 48) && ((TERRAIN_OFS_E0) <= 48), prm_TERRAIN_OFS_E0);
AZOS_STATIC_ASSERT(((TERRAIN_OFS_NX) >= 56) && ((TERRAIN_OFS_NX) <= 56), prm_TERRAIN_OFS_NX);
AZOS_STATIC_ASSERT(((TERRAIN_OFS_NY) >= 60) && ((TERRAIN_OFS_NY) <= 60), prm_TERRAIN_OFS_NY);
AZOS_STATIC_ASSERT(((TERRAIN_HEADER) >= 64) && ((TERRAIN_HEADER) <= 64), prm_TERRAIN_HEADER);
AZOS_STATIC_ASSERT(((TERRAIN_PATH_LEN) >= 64) && ((TERRAIN_PATH_LEN) <= 4096), prm_TERRAIN_PATH_LEN);
AZOS_STATIC_ASSERT(((TERRAIN_FIND_PATH_LEN) >= 260) && ((TERRAIN_FIND_PATH_LEN) <= 4096), prm_TERRAIN_FIND_PATH_LEN);
AZOS_STATIC_ASSERT(((TERRAIN_CELL_POINTS) >= 2) && ((TERRAIN_CELL_POINTS) <= 2), prm_TERRAIN_CELL_POINTS);
AZOS_STATIC_ASSERT(((TERRAIN_MAX_GRIDS) >= 1) && ((TERRAIN_MAX_GRIDS) <= 4096), prm_TERRAIN_MAX_GRIDS);
AZOS_STATIC_ASSERT(((TERRAIN_MAX_TOTAL_POINTS) >= 16) && ((TERRAIN_MAX_TOTAL_POINTS) <= 200000000), prm_TERRAIN_MAX_TOTAL_POINTS);
AZOS_STATIC_ASSERT(((GEO_SPOT_TEXT) >= 24u) && ((GEO_SPOT_TEXT) <= 64u), prm_GEO_SPOT_TEXT);
AZOS_STATIC_ASSERT(((GEO_SPOT_LINE_MAX) >= 96u) && ((GEO_SPOT_LINE_MAX) <= 1024u), prm_GEO_SPOT_LINE_MAX);
AZOS_STATIC_ASSERT(((GEO_SPOT_FIELDS) >= 8) && ((GEO_SPOT_FIELDS) <= 8), prm_GEO_SPOT_FIELDS);
AZOS_STATIC_ASSERT(((GEO_SPOT_DIRS) >= 8u) && ((GEO_SPOT_DIRS) <= 8u), prm_GEO_SPOT_DIRS);
AZOS_STATIC_ASSERT(((TJ_TEXT_LEN) >= 40) && ((TJ_TEXT_LEN) <= 1000), prm_TJ_TEXT_LEN);
AZOS_STATIC_ASSERT(((TJ_PATH_LEN) >= 64) && ((TJ_PATH_LEN) <= 4096), prm_TJ_PATH_LEN);
AZOS_STATIC_ASSERT(((TJ_CMD_LEN) >= 512) && ((TJ_CMD_LEN) <= 32000), prm_TJ_CMD_LEN);
AZOS_STATIC_ASSERT(((TJ_LINE_LEN) >= 64) && ((TJ_LINE_LEN) <= 4096), prm_TJ_LINE_LEN);
AZOS_STATIC_ASSERT(((TJ_PROGRESS_FIELDS) >= 2) && ((TJ_PROGRESS_FIELDS) <= 2), prm_TJ_PROGRESS_FIELDS);
AZOS_STATIC_ASSERT(((TJ_EXIT_NO_EXEC) >= 127) && ((TJ_EXIT_NO_EXEC) <= 127), prm_TJ_EXIT_NO_EXEC);
AZOS_STATIC_ASSERT(((TJ_EXIT_NO_PYTHON) >= 9009) && ((TJ_EXIT_NO_PYTHON) <= 9009), prm_TJ_EXIT_NO_PYTHON);
AZOS_STATIC_ASSERT(((TJ_ROUTE_POINT_LEN) >= 24) && ((TJ_ROUTE_POINT_LEN) <= 100), prm_TJ_ROUTE_POINT_LEN);

#endif /* SIM_TERRAIN_PARAMS_H */
