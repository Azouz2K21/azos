/**
 * @file app_tables.h
 * @brief Data tables of the app host (app_tables.c). Test equipment, not airborne software.
 */
#ifndef SIM_APP_TABLES_H
#define SIM_APP_TABLES_H

#include "app_params.h"

/** A page `ui open` knows. */
typedef struct {
    const char *name;   /**< Name in `ui open <name>`. */
    const char *title;  /**< Window title: the page's title. */
    const char *path;   /**< Address path, with its query. */
} app_page_def_t;

/** Where a browser is installed: an environment variable holding a folder, and the path in it. */
typedef struct {
    const char *env;
    const char *rel;
} app_browser_def_t;

/** A GUID, laid out as the Windows GUID structure. */
typedef struct {
    unsigned long d1;
    unsigned short d2, d3;
    unsigned char d4[8]; /**< The last eight bytes (RFC 4122). */
} app_guid_t;

/** Worlds the IG may be started with. */
#define APP_WORLD_NAMES 3

extern const app_page_def_t app_pages[APP_PAGE_COUNT];
extern const char *const app_world_names[APP_WORLD_NAMES];
extern const app_browser_def_t app_browsers[]; /**< Ends with { 0, 0 }. */
extern const app_guid_t app_iid_property_store;
extern const app_guid_t app_pkey_aumid_fmtid;
extern const unsigned long app_pkey_aumid_pid;
extern const unsigned short app_vt_lpwstr;
extern const unsigned long app_process_query_limited;

#endif /* SIM_APP_TABLES_H */
