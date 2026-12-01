/**
 * @file gtiles_params.h
 * @brief Parameters of the shared Google Photorealistic 3D Tiles budget (sim/gtiles.c).
 *
 * Test equipment: not airborne software. Design: docs/design/google-tiles-budget.md.
 */
#ifndef SIM_GTILES_PARAMS_H
#define SIM_GTILES_PARAMS_H

/* ---- Usage file ------------------------------------------------------------------------------- */

/** Folder of the usage file under %LOCALAPPDATA% (Windows), shared with the Unreal IG. */
#define GTILES_DIR_WINDOWS "AzosIG"
/** Folder of the usage file under $XDG_STATE_HOME, or under $HOME/GTILES_HOME_STATE (other systems). */
#define GTILES_DIR_XDG "azos"
/** State folder under the home folder when $XDG_STATE_HOME is not set. */
#define GTILES_HOME_STATE ".local/state"
/** Name of the usage file. */
#define GTILES_FILE_NAME "google_tiles_usage.json"
/** Suffix of the temporary file written before it is renamed over the usage file. */
#define GTILES_TMP_SUFFIX ".tmp"
/** Format version written in the file ("version"). */
#define GTILES_FORMAT_VERSION 1
/** UTC days kept in the file ("days"), most recent first. */
#define GTILES_KEEP_DAYS 62
/** UTC months kept in the file ("months"), most recent first. */
#define GTILES_KEEP_MONTHS 24
/** Largest usage file read, bytes (62 days and 24 months take about 2 kB). */
#define GTILES_FILE_MAX 16384u
/** Characters of a day key "YYYY-MM-DD" and of a month key "YYYY-MM". */
#define GTILES_DAY_CHARS 10u
#define GTILES_MONTH_CHARS 7u
/** Room for a day key and its terminating NUL. */
#define GTILES_KEY_MAX 12u
/** Longest path of the usage file and of the settings file. */
#define GTILES_PATH_MAX 520u
/** Attempts to read or replace the usage file while another program (the IG) holds it ... */
#define GTILES_TRIES 20
/** ... and the wait between two attempts, ms. */
#define GTILES_RETRY_MS 10u
/** Nanoseconds per millisecond (POSIX sleep). */
#define GTILES_NS_PER_MS 1000000L
/** Hexadecimal digits of a JSON \u escape. */
#define GTILES_JSON_U_DIGITS 4
/** Deepest nesting of JSON values skipped. */
#define GTILES_JSON_DEPTH 16
/** Room for a note about the caps. */
#define GTILES_NOTE_MAX 160u

/* ---- Caps (groundstation/local_config.json) ---------------------------------------------------- */

/** Monthly cap when "googleTilesMonthlyCap" is absent: below Google's 1,000 free requests a month. */
#define GTILES_MONTHLY_CAP_DEFAULT 900
/** No daily cap ("googleTilesDailyCap" absent). */
#define GTILES_NO_CAP (-1)
/** Largest cap accepted (int32). */
#define GTILES_CAP_MAX 2147483647.0
/** Field names in local_config.json. */
#define GTILES_FIELD_MONTHLY "googleTilesMonthlyCap"
#define GTILES_FIELD_DAILY "googleTilesDailyCap"

/* ---- HTTP endpoint (sim/server.c) ------------------------------------------------------------- */

/** Path of the endpoint: GET reads the counts and caps, POST {"delta": n} adds n requests. */
#define GTILES_URL "/api/google-tiles"
/** Largest request body accepted, bytes. */
#define GTILES_BODY_MAX 1024u
/** Largest delta accepted in one POST (requests). */
#define GTILES_DELTA_MAX 100000.0
/** Largest answer, bytes. */
#define GTILES_REPLY_MAX 640u
/** Host headers accepted (the server listens on loopback only; other names are DNS rebinding). */
#define GTILES_HOST_LOCALHOST "localhost:"
#define GTILES_HOST_LOOPBACK "127.0.0.1:"
/** Origin headers accepted (pages of the ground station served on loopback). */
#define GTILES_ORIGIN_LOCALHOST "http://" GTILES_HOST_LOCALHOST
#define GTILES_ORIGIN_LOOPBACK "http://" GTILES_HOST_LOOPBACK
/** HTTP status codes of the endpoint. */
#define GTILES_HTTP_OK 200
#define GTILES_HTTP_BAD_REQUEST 400
#define GTILES_HTTP_FORBIDDEN 403
#define GTILES_HTTP_NOT_ALLOWED 405
#define GTILES_HTTP_TOO_LARGE 413
#define GTILES_HTTP_UNAVAILABLE 503

#endif /* SIM_GTILES_PARAMS_H */
