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

#include "server_params.h"
#include "azos/azos_types.h"

/* ---- Usage file ------------------------------------------------------------------------------ */

/**
 * Folder of the usage file under %LOCALAPPDATA% (Windows), shared with the Unreal IG.
 *
 * Implementation setting of the Google 3D Tiles usage budget (google-tiles-budget.md). Source:
 * assumed. Status: assumed.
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
 * Implementation setting of the Google 3D Tiles usage budget (google-tiles-budget.md). Source:
 * assumed. Status: assumed.
 */
#define GTILES_HOME_STATE ".local/state"

/**
 * Name of the usage file.
 *
 * Implementation setting of the Google 3D Tiles usage budget (google-tiles-budget.md). Source:
 * assumed. Status: assumed.
 */
#define GTILES_FILE_NAME "google_tiles_usage.json"

/**
 * Suffix of the temporary file written before it is renamed over the usage file.
 *
 * Implementation setting of the Google 3D Tiles usage budget (google-tiles-budget.md). Source:
 * assumed. Status: assumed.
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
 * Implementation setting of the Google 3D Tiles usage budget (google-tiles-budget.md). Source:
 * assumed. Status: assumed.
 */
#define GTILES_KEEP_DAYS 62

/**
 * UTC months kept in the file ("months"), most recent first.
 *
 * Implementation setting of the Google 3D Tiles usage budget (google-tiles-budget.md). Source:
 * assumed. Status: assumed.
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
 * Characters of a day key "YYYY-MM-DD" and of a month key "YYYY-MM", count.
 *
 * Source: standard: ISO 8601 calendar date YYYY-MM-DD, 10 characters.
 */
#define GTILES_DAY_CHARS 10u

/**
 * Characters of a day key "YYYY-MM-DD" and of a month key "YYYY-MM", count.
 *
 * Source: standard: ISO 8601 year and month YYYY-MM, 7 characters.
 */
#define GTILES_MONTH_CHARS 7u

/**
 * Room for a day key and its terminating NUL.
 *
 * Implementation setting of the Google 3D Tiles usage budget (google-tiles-budget.md). Source:
 * assumed. Status: assumed.
 */
#define GTILES_KEY_MAX 12u

/**
 * Longest path of the usage file and of the settings file.
 *
 * Implementation setting of the Google 3D Tiles usage budget (google-tiles-budget.md). Source:
 * assumed. Status: assumed.
 */
#define GTILES_PATH_MAX 520u

/**
 * Attempts to read or replace the usage file while another program (the IG) holds it.
 *
 * Implementation setting of the Google 3D Tiles usage budget (google-tiles-budget.md). Source:
 * assumed. Status: assumed.
 */
#define GTILES_TRIES 20

/**
 * ... and the wait between two attempts, ms.
 *
 * Implementation setting of the Google 3D Tiles usage budget (google-tiles-budget.md). Source:
 * assumed. Status: assumed.
 */
#define GTILES_RETRY_MS 10u

/**
 * Nanoseconds per millisecond, ns/ms.
 *
 * POSIX sleep. Source: definition: 1 ms = 10^6 ns.
 */
#define GTILES_NS_PER_MS 1000000L

/**
 * Hexadecimal digits of a JSON \u escape, count.
 *
 * Source: standard: RFC 8259 section 7, \u escape with four hexadecimal digits.
 */
#define GTILES_JSON_U_DIGITS 4

/**
 * Deepest nesting of JSON values skipped.
 *
 * Implementation setting of the Google 3D Tiles usage budget (google-tiles-budget.md). Source:
 * assumed. Status: assumed.
 */
#define GTILES_JSON_DEPTH 16

/**
 * Room for a note about the caps.
 *
 * Implementation setting of the Google 3D Tiles usage budget (google-tiles-budget.md). Source:
 * analysis: Room for a note about the caps. Status: assumed.
 */
#define GTILES_NOTE_MAX 160u

/* ---- Caps (groundstation/local_config.json) -------------------------------------------------- */

/**
 * Monthly cap when "googleTilesMonthlyCap" is absent: below Google's 1,000 free requests a month.
 *
 * Implementation setting of the Google 3D Tiles usage budget (google-tiles-budget.md). Source:
 * assumed. Status: assumed.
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
 * int32. Source: definition: largest 32-bit signed integer, 2^31 - 1.
 */
#define GTILES_CAP_MAX 2147483647.0

/**
 * Field names in local_config.json.
 *
 * Implementation setting of the Google 3D Tiles usage budget (google-tiles-budget.md). Source:
 * assumed. Status: assumed.
 */
#define GTILES_FIELD_MONTHLY "googleTilesMonthlyCap"

/**
 * Field names in local_config.json.
 *
 * Implementation setting of the Google 3D Tiles usage budget (google-tiles-budget.md). Source:
 * assumed. Status: assumed.
 */
#define GTILES_FIELD_DAILY "googleTilesDailyCap"

/* ---- HTTP endpoint (sim/server.c) ------------------------------------------------------------ */

/**
 * Path of the endpoint: GET reads the counts and caps, POST {"delta": n} adds n requests.
 *
 * Implementation setting of the Google 3D Tiles usage budget (google-tiles-budget.md). Source:
 * assumed. Status: assumed.
 */
#define GTILES_URL "/api/google-tiles"

/**
 * Largest request body accepted, bytes.
 *
 * Implementation setting of the Google 3D Tiles usage budget (google-tiles-budget.md). Source:
 * assumed. Status: assumed.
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
 * Implementation setting of the Google 3D Tiles usage budget (google-tiles-budget.md). Source:
 * assumed. Status: assumed.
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
 * HTTP status of the endpoint for success (GET, or POST accepted).
 *
 * Valid range 100 .. 599. Source: standard: RFC 9110 section 15 (SRV_HTTP_OK, sim/server_params.h).
 * Status: imported.
 */
#define GTILES_HTTP_OK (SRV_HTTP_OK)

/**
 * HTTP status of the endpoint for a malformed POST body.
 *
 * Valid range 100 .. 599. Source: standard: RFC 9110 section 15 (SRV_HTTP_BAD_REQUEST,
 * sim/server_params.h). Status: imported.
 */
#define GTILES_HTTP_BAD_REQUEST (SRV_HTTP_BAD_REQUEST)

/**
 * HTTP status of the endpoint for a request from a page of another site.
 *
 * Valid range 100 .. 599. Source: standard: RFC 9110 section 15 (SRV_HTTP_FORBIDDEN,
 * sim/server_params.h). Status: imported.
 */
#define GTILES_HTTP_FORBIDDEN (SRV_HTTP_FORBIDDEN)

/**
 * HTTP status of the endpoint for a method other than GET or POST.
 *
 * Valid range 100 .. 599. Source: standard: RFC 9110 section 15 (SRV_HTTP_NOT_ALLOWED,
 * sim/server_params.h). Status: imported.
 */
#define GTILES_HTTP_NOT_ALLOWED (SRV_HTTP_NOT_ALLOWED)

/**
 * HTTP status of the endpoint for a body over GTILES_BODY_MAX.
 *
 * Valid range 100 .. 599. Source: standard: RFC 9110 section 15 (SRV_HTTP_TOO_LARGE,
 * sim/server_params.h). Status: imported.
 */
#define GTILES_HTTP_TOO_LARGE (SRV_HTTP_TOO_LARGE)

/**
 * HTTP status of the endpoint when there is no folder for the usage file, or the file cannot be
 * read or written.
 *
 * Valid range 100 .. 599. Source: standard: RFC 9110 section 15 (SRV_HTTP_UNAVAILABLE,
 * sim/server_params.h). Status: imported.
 */
#define GTILES_HTTP_UNAVAILABLE (SRV_HTTP_UNAVAILABLE)

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((GTILES_HTTP_OK) >= 100) && ((GTILES_HTTP_OK) <= 599), prm_GTILES_HTTP_OK);
AZOS_STATIC_ASSERT(((GTILES_HTTP_BAD_REQUEST) >= 100) && ((GTILES_HTTP_BAD_REQUEST) <= 599), prm_GTILES_HTTP_BAD_REQUEST);
AZOS_STATIC_ASSERT(((GTILES_HTTP_FORBIDDEN) >= 100) && ((GTILES_HTTP_FORBIDDEN) <= 599), prm_GTILES_HTTP_FORBIDDEN);
AZOS_STATIC_ASSERT(((GTILES_HTTP_NOT_ALLOWED) >= 100) && ((GTILES_HTTP_NOT_ALLOWED) <= 599), prm_GTILES_HTTP_NOT_ALLOWED);
AZOS_STATIC_ASSERT(((GTILES_HTTP_TOO_LARGE) >= 100) && ((GTILES_HTTP_TOO_LARGE) <= 599), prm_GTILES_HTTP_TOO_LARGE);
AZOS_STATIC_ASSERT(((GTILES_HTTP_UNAVAILABLE) >= 100) && ((GTILES_HTTP_UNAVAILABLE) <= 599), prm_GTILES_HTTP_UNAVAILABLE);

#endif /* SIM_GTILES_PARAMS_H */
