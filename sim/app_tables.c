/**
 * @file app_tables.c
 * @brief Data tables of the app host (sim/app_host.c): the pages `ui open` knows, the browsers it
 *        looks for and the Windows Shell identifiers it uses. Data only. Test equipment, not
 *        airborne software.
 */
#include "app_tables.h"

/* name, window title (the page's <title>, or the one its script sets), address path; app=1: the
   page is an app window (it closes itself when AZOS quits) */
const app_page_def_t app_pages[APP_PAGE_COUNT] = {
    { "launcher", "AZOS", "/launcher.html?app=1" },
    { "telemetry", "AZOS Telemetry", "/telemetry.html?app=1" },
    { "groundstation", "AZOS Ground Station", "/?app=1" },
    { "mission", "AZOS Mission & Obstacles", "/?tab=mis&view=off&app=1" },
    { "scenarios", "AZOS Scenarios", "/?tab=scn&view=off&app=1" },
};

/* worlds of the IG (-AzosWorld=), in app_world_t order: free Cesium first (the default) */
const char *const app_world_names[APP_WORLD_NAMES] = { "cesium", "google", "flat" };

/* Edge first (always on Windows 10 and 11), then Chrome: environment folder, path in it */
const app_browser_def_t app_browsers[] = {
    { "ProgramFiles(x86)", "Microsoft\\Edge\\Application\\msedge.exe" },
    { "ProgramFiles", "Microsoft\\Edge\\Application\\msedge.exe" },
    { "LOCALAPPDATA", "Microsoft\\Edge\\Application\\msedge.exe" },
    { "ProgramFiles", "Google\\Chrome\\Application\\chrome.exe" },
    { "ProgramFiles(x86)", "Google\\Chrome\\Application\\chrome.exe" },
    { "LOCALAPPDATA", "Google\\Chrome\\Application\\chrome.exe" },
    { 0, 0 },
};

/* IID_IPropertyStore {886D8EEB-8CF2-4446-8D02-CDBA1DBDCF99} (propsys.h) */
const app_guid_t app_iid_property_store = { 0x886D8EEBu, 0x8CF2u, 0x4446u, { 0x8Du, 0x02u, 0xCDu, 0xBAu, 0x1Du, 0xBDu, 0xCFu, 0x99u } };

/* PKEY_AppUserModel_ID {9F4C2855-9F79-4B39-A8D0-E1D42DE1D5F3}, 5 (propkey.h) */
const app_guid_t app_pkey_aumid_fmtid = { 0x9F4C2855u, 0x9F79u, 0x4B39u, { 0xA8u, 0xD0u, 0xE1u, 0xD4u, 0x2Du, 0xE1u, 0xD5u, 0xF3u } };
const unsigned long app_pkey_aumid_pid = 5u;

/* VT_LPWSTR (wtypes.h): a property value that is a wide string */
const unsigned short app_vt_lpwstr = 31u;

/* PROCESS_QUERY_LIMITED_INFORMATION (winnt.h, Windows Vista and later): enough to read another
   process's exit code and image name */
const unsigned long app_process_query_limited = 0x1000u;
