/* GENERATED from params/sim_scenario.ini by tools/gen_params.py - do not edit. */
/**
 * @file scenario_params.h
 * @brief Constants of the simulator's scenario files (sim/scenario.c): library and text sizes,
 *        directive limits and the limits of a start condition. Test equipment, host only.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_scenario.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_SCENARIO_PARAMS_H
#define SIM_SCENARIO_PARAMS_H

#include "azos/azos_types.h"

/* ---- Library and text sizes ------------------------------------------------------------------ */

/**
 * Scenarios in the library (more files are not loaded), count.
 *
 * the scenarios/ folder holds a few dozen files. Valid range 1 .. 1024 count. Source: design.
 * Status: imported.
 */
#define SCN_MAX 64

/**
 * Setup lines (env, geo) and timed events of one scenario, each, count.
 *
 * Valid range 1 .. 1024 count. Source: design. Status: imported.
 */
#define SCN_LINES 40

/**
 * Longest command of a scenario line or of a timed command, with its terminating NUL, bytes.
 *
 * Valid range 16 .. 4096 bytes. Source: design. Status: imported.
 */
#define SCN_CMD 128

/**
 * Longest scenario identifier (file name without .scn), with its terminating NUL, bytes.
 *
 * Valid range 8 .. 256 bytes. Source: design. Status: imported.
 */
#define SCN_ID_TEXT 40

/**
 * Longest title, with its terminating NUL, bytes.
 *
 * Valid range 16 .. 1024 bytes. Source: design. Status: imported.
 */
#define SCN_NAME_TEXT 96

/**
 * Longest category (group in the ground station), with its terminating NUL, bytes.
 *
 * Valid range 8 .. 256 bytes. Source: design. Status: imported.
 */
#define SCN_CATEGORY_TEXT 24

/**
 * Longest description (desc lines joined), with its terminating NUL, bytes.
 *
 * Valid range 32 .. 4096 bytes. Source: design. Status: imported.
 */
#define SCN_DESC_TEXT 480

/**
 * Longest line of a scenario file, with its terminating NUL (a longer line is an error), bytes.
 *
 * Valid range 64 .. 4096 bytes. Source: design. Status: imported.
 */
#define SCN_LINE_TEXT 512

/**
 * Most words of a scenario line (more are ignored), count.
 *
 * Valid range 4 .. 256 count. Source: design. Status: imported.
 */
#define SCN_TOKENS 24

/**
 * Largest scenario file read (the rest is ignored), bytes.
 *
 * Valid range 1024 .. 1048576 bytes. Source: design. Status: imported.
 */
#define SCN_FILE_MAX 32768

/**
 * Longest path of a scenario file, with its terminating NUL, bytes.
 *
 * Valid range 64 .. 4096 bytes. Source: design. Status: imported.
 */
#define SCN_PATH_TEXT 512

/**
 * Size of the error text of a scenario that does not parse, bytes.
 *
 * Valid range 32 .. 1024 bytes. Source: design. Status: imported.
 */
#define SCN_ERR_TEXT 160

/**
 * Longest key of a start condition (n, e, height, hdg, speed, vs), with its terminating NUL, bytes.
 *
 * Valid range 8 .. 64 bytes. Source: design. Status: imported.
 */
#define SCN_KEY_TEXT 16

/**
 * Longest first time of a time window (`at T1..T2`), with its terminating NUL, bytes.
 *
 * Valid range 8 .. 64 bytes. Source: design. Status: imported.
 */
#define SCN_TIME_TEXT 32

/**
 * Room each word needs when words are joined into a command, besides its own characters: the
 * separating space and the terminating NUL, bytes.
 *
 * Valid range 2 .. 2 bytes. Source: definition. Status: imported.
 */
#define SCN_JOIN_EXTRA 2u

/**
 * File name extension of a scenario file.
 *
 * Source: definition: scenario file format (sim/scenario.h). Status: imported.
 */
#define SCN_EXT ".scn"

/* ---- Directives ------------------------------------------------------------------------------ */

/**
 * Position of a scenario in its category when the file has no order line.
 *
 * the middle of the range, so that a file can be put before or after the ones without order. Valid
 * range 0 .. 999. Source: definition: scenario file format (sim/scenario.h). Status: imported.
 */
#define SCN_ORDER_DEFAULT 50

/**
 * Largest position given by an order line.
 *
 * Valid range 0 .. 999. Source: definition: scenario file format (sim/scenario.h). Status:
 * imported.
 */
#define SCN_ORDER_MAX 999.0

/**
 * Words of an order line: order and the position, count.
 *
 * Valid range 2 .. 2 count. Source: definition: scenario file format (sim/scenario.h). Status:
 * imported.
 */
#define SCN_ORDER_WORDS 2

/**
 * Position of the first word of the command in an `at <time> <command>` line.
 *
 * Valid range 2 .. 2. Source: definition: scenario file format (sim/scenario.h). Status: imported.
 */
#define SCN_AT_COMMAND 2

/**
 * Fewest words of an at line: at, the time and a one-word command, count.
 *
 * Valid range 3 .. 3 count. Source: definition: scenario file format (sim/scenario.h). Status:
 * imported.
 */
#define SCN_AT_WORDS_MIN (SCN_AT_COMMAND + 1)

/**
 * Latest time of a timed command after the release, s.
 *
 * 10 h, longer than any flight with the fuel on board. Valid range 1 .. 86400 s. Source: design.
 * Status: imported.
 */
#define SCN_TIME_MAX_S 36000.0

/**
 * Sort rank of a category that is not one of the known ones (Normal, Emergencies, Systems, Weather,
 * Training): after them.
 *
 * any value above the number of known categories. Valid range 5 .. 1000. Source: design. Status:
 * imported.
 */
#define SCN_RANK_OTHER 99

/* ---- Start condition (start ground|ground_run|air ...) --------------------------------------- */

/**
 * Height of an air start without height=, m.
 *
 * a hover out of ground effect. Valid range 3 .. 3000 m. Source: design. Status: imported.
 */
#define SCN_AIR_HEIGHT_M 30.0

/**
 * Largest distance north (n=) or east (e=) of a start from the origin, m.
 *
 * 2000 km: far beyond any terrain grid; a mistyped value is refused. Valid range 0 .. inf m.
 * Source: design. Status: imported.
 */
#define SCN_POS_MAX_M 2000000.0

/**
 * Degrees in a full turn (hdg= is wrapped to 0 .. 360), deg.
 *
 * Valid range 360 .. 360 deg. Source: definition. Status: imported.
 */
#define SCN_TURN_DEG 360.0

/**
 * Lowest height of an air start (height=), m.
 *
 * skids clear of the ground. Valid range 0 .. 3000 m. Source: design. Status: imported.
 */
#define SCN_HEIGHT_MIN_M 3.0

/**
 * Highest height of an air start (height=), m.
 *
 * from a hover to cruise heights; higher starts are not trimmed. Valid range 3 .. inf m. Source:
 * design. Status: imported.
 */
#define SCN_HEIGHT_MAX_M 3000.0

/**
 * Highest speed of an air start (speed=), m/s.
 *
 * the highest leg speed of the FMS (FMS_SPD_MAX). Valid range 0 .. inf m/s. Source: design. Status:
 * imported.
 */
#define SCN_SPEED_MAX_MPS 75.0

/**
 * Largest vertical speed of an air start (vs=), up or down, m/s.
 *
 * about 1600 ft/min, a steep but trimmable climb or descent. Valid range 0 .. inf m/s. Source:
 * design. Status: imported.
 */
#define SCN_VS_MAX_MPS 8.0

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((SCN_MAX) >= 1) && ((SCN_MAX) <= 1024), prm_SCN_MAX);
AZOS_STATIC_ASSERT(((SCN_LINES) >= 1) && ((SCN_LINES) <= 1024), prm_SCN_LINES);
AZOS_STATIC_ASSERT(((SCN_CMD) >= 16) && ((SCN_CMD) <= 4096), prm_SCN_CMD);
AZOS_STATIC_ASSERT(((SCN_ID_TEXT) >= 8) && ((SCN_ID_TEXT) <= 256), prm_SCN_ID_TEXT);
AZOS_STATIC_ASSERT(((SCN_NAME_TEXT) >= 16) && ((SCN_NAME_TEXT) <= 1024), prm_SCN_NAME_TEXT);
AZOS_STATIC_ASSERT(((SCN_CATEGORY_TEXT) >= 8) && ((SCN_CATEGORY_TEXT) <= 256), prm_SCN_CATEGORY_TEXT);
AZOS_STATIC_ASSERT(((SCN_DESC_TEXT) >= 32) && ((SCN_DESC_TEXT) <= 4096), prm_SCN_DESC_TEXT);
AZOS_STATIC_ASSERT(((SCN_LINE_TEXT) >= 64) && ((SCN_LINE_TEXT) <= 4096), prm_SCN_LINE_TEXT);
AZOS_STATIC_ASSERT(((SCN_TOKENS) >= 4) && ((SCN_TOKENS) <= 256), prm_SCN_TOKENS);
AZOS_STATIC_ASSERT(((SCN_FILE_MAX) >= 1024) && ((SCN_FILE_MAX) <= 1048576), prm_SCN_FILE_MAX);
AZOS_STATIC_ASSERT(((SCN_PATH_TEXT) >= 64) && ((SCN_PATH_TEXT) <= 4096), prm_SCN_PATH_TEXT);
AZOS_STATIC_ASSERT(((SCN_ERR_TEXT) >= 32) && ((SCN_ERR_TEXT) <= 1024), prm_SCN_ERR_TEXT);
AZOS_STATIC_ASSERT(((SCN_KEY_TEXT) >= 8) && ((SCN_KEY_TEXT) <= 64), prm_SCN_KEY_TEXT);
AZOS_STATIC_ASSERT(((SCN_TIME_TEXT) >= 8) && ((SCN_TIME_TEXT) <= 64), prm_SCN_TIME_TEXT);
AZOS_STATIC_ASSERT(((SCN_JOIN_EXTRA) >= 2u) && ((SCN_JOIN_EXTRA) <= 2u), prm_SCN_JOIN_EXTRA);
AZOS_STATIC_ASSERT(((SCN_ORDER_DEFAULT) >= 0) && ((SCN_ORDER_DEFAULT) <= 999), prm_SCN_ORDER_DEFAULT);
AZOS_STATIC_ASSERT(((SCN_ORDER_WORDS) >= 2) && ((SCN_ORDER_WORDS) <= 2), prm_SCN_ORDER_WORDS);
AZOS_STATIC_ASSERT(((SCN_AT_COMMAND) >= 2) && ((SCN_AT_COMMAND) <= 2), prm_SCN_AT_COMMAND);
AZOS_STATIC_ASSERT(((SCN_AT_WORDS_MIN) >= 3) && ((SCN_AT_WORDS_MIN) <= 3), prm_SCN_AT_WORDS_MIN);
AZOS_STATIC_ASSERT(((SCN_RANK_OTHER) >= 5) && ((SCN_RANK_OTHER) <= 1000), prm_SCN_RANK_OTHER);

#endif /* SIM_SCENARIO_PARAMS_H */
