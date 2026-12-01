/**
 * @file gtiles.h
 * @brief Shared budget of Google Photorealistic 3D Tiles requests (Google bills them per
 *        request): the usage file common to the ground station and the Unreal image generator,
 *        the caps from groundstation/local_config.json, and the ground station's endpoint.
 *
 * Usage file (one for every client on the computer, docs/design/google-tiles-budget.md):
 *   Windows  %LOCALAPPDATA%\AzosIG\google_tiles_usage.json
 *   others   $XDG_STATE_HOME/azos/google_tiles_usage.json, or ~/.local/state/azos/...
 *   {"version":1,"days":{"YYYY-MM-DD":n,...},"months":{"YYYY-MM":n,...}}
 * UTC days and months; the last GTILES_KEEP_DAYS days and GTILES_KEEP_MONTHS months are kept. A
 * count is added by reading the file, adding, writing a temporary file and renaming it over the
 * file, retrying while another program holds it.
 *
 * Caps, from local_config.json: "googleTilesMonthlyCap" (GTILES_MONTHLY_CAP_DEFAULT when absent;
 * 0 = Google 3D disabled) and "googleTilesDailyCap" (no daily limit when absent; 0 = disabled).
 * Only these two fields are read; the API key in the same file is never read, copied or logged.
 *
 * Endpoint (GTILES_URL): GET answers the counts and caps; POST {"delta": n} adds n and answers
 * the new counts:
 *   {"utcDay":"2026-12-01","utcMonth":"2026-12","day":12,"month":345,"dailyCap":null,
 *    "monthlyCap":900,"capNote":"","stored":true}
 *
 * Test equipment: not airborne software.
 */
#ifndef SIM_GTILES_H
#define SIM_GTILES_H

#include <stdbool.h>
#include <stddef.h>
#include <time.h>

#include "gtiles_params.h"

/** One day or month of the usage file. */
typedef struct {
    char key[GTILES_KEY_MAX]; /**< "YYYY-MM-DD" or "YYYY-MM". */
    double n;                 /**< Requests counted. */
} gtiles_entry_t;

/** The usage file in memory, most recent entry first. */
typedef struct {
    gtiles_entry_t days[GTILES_KEEP_DAYS];     /**< UTC days. */
    int n_days;                                /**< Days used. */
    gtiles_entry_t months[GTILES_KEEP_MONTHS]; /**< UTC months. */
    int n_months;                              /**< Months used. */
} gtiles_usage_t;

/** Caps from local_config.json. */
typedef struct {
    int monthly;    /**< Requests per UTC month (0: Google 3D disabled). */
    int daily;      /**< Requests per UTC day, GTILES_NO_CAP for none (0: disabled). */
    char note[GTILES_NOTE_MAX]; /**< Why a value was not used (invalid field), or "". */
} gtiles_caps_t;

/** Use this usage file instead of the shared one (tests, "azos_sitl --tile-usage"). */
void gtiles_set_path(const char *path);
/** The usage file in use ("" when no folder is known). */
const char *gtiles_path(void);

/** UTC day "YYYY-MM-DD" and month "YYYY-MM" of a time. */
void gtiles_utc_keys(time_t t, char day[GTILES_KEY_MAX], char month[GTILES_KEY_MAX]);

/** Parse a usage file (also the IG's first format {"utcDate": d, "requests": n}). False when it is not one. */
bool gtiles_parse(const char *text, gtiles_usage_t *u);
/** Requests of a day or month key (0 when absent). */
double gtiles_count(const gtiles_usage_t *u, const char *key);
/** Add requests to a day and its month; keeps the newest GTILES_KEEP_DAYS days and GTILES_KEEP_MONTHS months. */
void gtiles_add(gtiles_usage_t *u, const char *day, const char *month, double delta);
/** Write the usage file's JSON text. Returns its length (0 when it does not fit). */
size_t gtiles_format(const gtiles_usage_t *u, char *buf, size_t size);

/** Read a usage file; a missing file is an empty usage. False when it exists but cannot be read or parsed. */
bool gtiles_load(const char *path, gtiles_usage_t *u);
/** Write a usage file (temporary file, then rename over it; creates the folder). */
bool gtiles_store(const char *path, const gtiles_usage_t *u);

/** Caps from the JSON text of local_config.json (NULL or unreadable: defaults). */
void gtiles_caps_parse(const char *text, gtiles_caps_t *c);
/** Caps from a local_config.json file. */
void gtiles_caps_load(const char *config_path, gtiles_caps_t *c);

/**
 * Handle a request to GTILES_URL at time now: method "GET" or "POST" (body {"delta": n}).
 * Writes the JSON answer and returns the HTTP status.
 */
int gtiles_http(const char *method, const char *body, const char *config_path, time_t now, char *out, size_t size);

#endif /* SIM_GTILES_H */
