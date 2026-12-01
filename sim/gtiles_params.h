/* GENERATED from params/sim_gtiles.ini by tools/gen_params.py - do not edit. */
/**
 * @file gtiles_params.h
 * @brief Parameters of the shared Google Photorealistic 3D Tiles budget (sim/gtiles.c).
 *
 * Test equipment: not airborne software. Design: docs/design/google-tiles-budget.md.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_gtiles.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_GTILES_PARAMS_H
#define SIM_GTILES_PARAMS_H

/* ---- Usage file ------------------------------------------------------------------------------ */

/**
 * Folder of the usage file under %LOCALAPPDATA% (Windows), shared with the Unreal IG.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_DIR_WINDOWS "AzosIG"

/**
 * Folder of the usage file under $XDG_STATE_HOME, or under $HOME/GTILES_HOME_STATE.
 *
 * other systems. Source: assumed. Status: assumed.
 */
#define GTILES_DIR_XDG "azos"

/**
 * State folder under the home folder when $XDG_STATE_HOME is not set.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_HOME_STATE ".local/state"

/**
 * Name of the usage file.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_FILE_NAME "google_tiles_usage.json"

/**
 * Suffix of the temporary file written before it is renamed over the usage file.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_TMP_SUFFIX ".tmp"

/**
 * Format version written in the file.
 *
 * "version". Source: assumed. Status: assumed.
 */
#define GTILES_FORMAT_VERSION 1

/**
 * UTC days kept in the file ("days"), most recent first.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_KEEP_DAYS 62

/**
 * UTC months kept in the file ("months"), most recent first.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_KEEP_MONTHS 24

/**
 * Largest usage file read, bytes.
 *
 * 62 days and 24 months take about 2 kB. Source: analysis: 62 days and 24 months take about 2 kB.
 * Status: imported.
 */
#define GTILES_FILE_MAX 16384u

/**
 * Characters of a day key "YYYY-MM-DD" and of a month key "YYYY-MM".
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_DAY_CHARS 10u

/**
 * Characters of a day key "YYYY-MM-DD" and of a month key "YYYY-MM".
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_MONTH_CHARS 7u

/**
 * Room for a day key and its terminating NUL.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_KEY_MAX 12u

/**
 * Longest path of the usage file and of the settings file.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_PATH_MAX 520u

/**
 * Attempts to read or replace the usage file while another program (the IG) holds it.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_TRIES 20

/**
 * ... and the wait between two attempts, ms.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_RETRY_MS 10u

/**
 * Nanoseconds per millisecond.
 *
 * POSIX sleep. Source: definition. Status: assumed.
 */
#define GTILES_NS_PER_MS 1000000L

/**
 * Hexadecimal digits of a JSON \u escape.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_JSON_U_DIGITS 4

/**
 * Deepest nesting of JSON values skipped.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_JSON_DEPTH 16

/**
 * Room for a note about the caps.
 *
 * Source: analysis: Room for a note about the caps. Status: assumed.
 */
#define GTILES_NOTE_MAX 160u

/* ---- Caps (groundstation/local_config.json) -------------------------------------------------- */

/**
 * Monthly cap when "googleTilesMonthlyCap" is absent: below Google's 1,000 free requests a month.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_MONTHLY_CAP_DEFAULT 900

/**
 * No daily cap.
 *
 * "googleTilesDailyCap" absent. Source: assumed. Status: assumed.
 */
#define GTILES_NO_CAP (-1)

/**
 * Largest cap accepted.
 *
 * int32. Source: assumed. Status: assumed.
 */
#define GTILES_CAP_MAX 2147483647.0

/**
 * Field names in local_config.json.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_FIELD_MONTHLY "googleTilesMonthlyCap"

/**
 * Field names in local_config.json.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_FIELD_DAILY "googleTilesDailyCap"

/* ---- HTTP endpoint (sim/server.c) ------------------------------------------------------------ */

/**
 * Path of the endpoint: GET reads the counts and caps, POST {"delta": n} adds n requests.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_URL "/api/google-tiles"

/**
 * Largest request body accepted, bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_BODY_MAX 1024u

/**
 * Largest delta accepted in one POST.
 *
 * requests. Source: assumed. Status: assumed.
 */
#define GTILES_DELTA_MAX 100000.0

/**
 * Largest answer, bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_REPLY_MAX 640u

/**
 * Host headers accepted.
 *
 * the server listens on loopback only; other names are DNS rebinding. Source: assumed. Status:
 * assumed.
 */
#define GTILES_HOST_LOCALHOST "localhost:"

/**
 * Host headers accepted.
 *
 * the server listens on loopback only; other names are DNS rebinding. Source: assumed. Status:
 * assumed.
 */
#define GTILES_HOST_LOOPBACK "127.0.0.1:"

/**
 * Origin headers accepted.
 *
 * pages of the ground station served on loopback. Source: assumed. Status: assumed.
 */
#define GTILES_ORIGIN_LOCALHOST "http://" GTILES_HOST_LOCALHOST

/**
 * Origin headers accepted.
 *
 * pages of the ground station served on loopback. Source: assumed. Status: assumed.
 */
#define GTILES_ORIGIN_LOOPBACK "http://" GTILES_HOST_LOOPBACK

/**
 * HTTP status codes of the endpoint.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_HTTP_OK 200

/**
 * HTTP status codes of the endpoint.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_HTTP_BAD_REQUEST 400

/**
 * HTTP status codes of the endpoint.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_HTTP_FORBIDDEN 403

/**
 * HTTP status codes of the endpoint.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_HTTP_NOT_ALLOWED 405

/**
 * HTTP status codes of the endpoint.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_HTTP_TOO_LARGE 413

/**
 * HTTP status codes of the endpoint.
 *
 * Source: assumed. Status: assumed.
 */
#define GTILES_HTTP_UNAVAILABLE 503

#endif /* SIM_GTILES_PARAMS_H */
