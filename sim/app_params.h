/* GENERATED from params/sim_app.ini by tools/gen_params.py - do not edit. */
/**
 * @file app_params.h
 * @brief Parameters of the AZOS desktop app host (sim/app_host.c): the pages the simulator opens in
 *        app windows (ui open), the Unreal image generator it starts and stops (ig start, ig stop),
 *        the app settings kept next to local_config.json, the instance file the Start-menu starter
 *        reads, and the monitors. Test equipment: not airborne software.
 *
 * The pages, commands and files are described in docs/icd/ground-station-protocol.md,
 * section "AZOS app"; the starter and the Start-menu entry in tools/app/.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_app.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_APP_PARAMS_H
#define SIM_APP_PARAMS_H

#include "azos/azos_types.h"

/* ---- Pages and app windows ------------------------------------------------------------------- */

/**
 * Pages "ui open" knows: launcher, telemetry, groundstation, mission, scenarios, count.
 *
 * the launcher's buttons and the Unreal Esc menu. Valid range 1 .. 16 count. Source: design.
 * Status: assumed.
 */
#define APP_PAGE_COUNT 5

/**
 * Longest window title of an app page, with its terminating NUL, bytes.
 *
 * "AZOS Mission & Obstacles" is the longest. Valid range 16 .. 256 bytes. Source: design. Status:
 * assumed.
 */
#define APP_TITLE_MAX 64

/**
 * Longest address of an app page (http://localhost:<port>/<page>?<query>), with its NUL, bytes.
 *
 * Valid range 64 .. 1024 bytes. Source: design. Status: assumed.
 */
#define APP_URL_MAX 160

/**
 * Longest file path the app host builds (browser, profile, IG executable, settings), with its NUL,
 * bytes.
 *
 * twice MAX_PATH of the Win32 API: room for a long repository path. Valid range 260 .. 4096 bytes.
 * Source: definition: MAX_PATH of the Win32 API. Status: assumed.
 */
#define APP_PATH_MAX 520

/**
 * Longest command line the app host starts (browser or image generator), with its NUL, bytes.
 *
 * CreateProcess accepts 32767 characters; four paths and the options fit in 4 KiB. Valid range 1024
 * .. 32768 bytes. Source: design. Status: assumed.
 */
#define APP_CMDLINE_MAX 4096

/**
 * Width of the launcher window, px.
 *
 * the status, eight buttons and the settings in one column at 100 % zoom. Valid range 400 .. 4096
 * px. Source: design. Status: assumed.
 */
#define APP_LAUNCHER_W 820

/**
 * Height of the launcher window, px.
 *
 * fits a 1920 x 1080 monitor with the taskbar. Valid range 300 .. 4096 px. Source: design. Status:
 * assumed.
 */
#define APP_LAUNCHER_H 860

/**
 * The launcher window is centred: (monitor size - window size) / APP_LAUNCHER_MARGIN from the
 * monitor's corner, count.
 *
 * Valid range 1 .. 8 count. Source: definition: halves centre the window. Status: assumed.
 */
#define APP_LAUNCHER_MARGIN 2

/**
 * How long the app host looks for a new app window to give it the AZOS taskbar identity, s.
 *
 * a cold browser start on a busy computer takes a few seconds; a page shows its title after
 * loading. Valid range 1.0 .. 300.0 s. Source: design. Status: assumed.
 */
#define APP_TAG_TIMEOUT_S 30.0

/**
 * Period of the search for new app windows while one is awaited, s.
 *
 * Valid range 0.05 .. 5.0 s. Source: design. Status: assumed.
 */
#define APP_TAG_POLL_S 0.25

/**
 * App windows awaited at once, count.
 *
 * Valid range 1 .. 32 count. Source: design. Status: assumed.
 */
#define APP_TAG_PENDING 8

/**
 * Application User Model ID of the AZOS Start-menu shortcut and of the app windows, so the taskbar
 * groups them under the pinned AZOS entry (tools/app/install.ps1 uses the same).
 *
 * Source: design. Status: assumed.
 */
#define APP_AUMID "Azouz2K21.AZOS"

/**
 * Window class of a Chromium (Edge, Chrome) top-level window: only such windows are tagged or
 * raised.
 *
 * Source: definition: Chromium's top-level window class on Windows. Status: assumed.
 */
#define APP_WINDOW_CLASS "Chrome_WidgetWin_1"

/**
 * Browser profile of the app windows, under %LOCALAPPDATA%: the user's own browser profile is left
 * alone, and the windows open without tabs, address bar or first-run pages.
 *
 * Source: design. Status: assumed.
 */
#define APP_PROFILE_DIR "AZOS\\browser"

/**
 * Environment variable that gives another browser profile folder (tests).
 *
 * Source: design. Status: assumed.
 */
#define APP_ENV_PROFILE "AZOS_BROWSER_PROFILE"

/**
 * Environment variable that names the browser executable (Edge or Chrome) to use.
 *
 * Source: design. Status: assumed.
 */
#define APP_ENV_BROWSER "AZOS_BROWSER"

/* ---- App files ------------------------------------------------------------------------------- */

/**
 * The app settings, in the ground station folder next to local_config.json (gitignored).
 *
 * Source: design. Status: assumed.
 */
#define APP_SETTINGS_FILE "app_settings.json"

/**
 * The running simulator's process ID and port, next to its NVM folder (beside geo_origin.cfg), for
 * the Start-menu starter; removed when the simulator stops.
 *
 * Source: design. Status: assumed.
 */
#define APP_INSTANCE_FILE "sitl_instance.json"

/**
 * First HTTP port the simulator started by the AZOS app (--app) tries when --port is not given.
 *
 * other programs come back to 8080 after the simulator has taken it (the WSL relay of a web
 * application in WSL binds 127.0.0.1:8080 alongside); 8090 is the port the user runs the simulator
 * on by hand. Valid range 1024 .. 65535. Source: design. Status: assumed.
 */
#define APP_PORT_FIRST 8090

/**
 * HTTP ports tried by the simulator started by the AZOS app, from APP_PORT_FIRST up (8090 to 8099);
 * tools/app/azos_app.pyw looks for a running simulator on 8080 to 8099, count.
 *
 * Valid range 1 .. 1000 count. Source: design. Status: assumed.
 */
#define APP_PORT_COUNT 10

/**
 * Largest settings file read, bytes.
 *
 * Valid range 256 .. 65536 bytes. Source: design. Status: assumed.
 */
#define APP_FILE_MAX 2048

/**
 * Largest "app" object of the status message (settings, monitors, IG process), bytes.
 *
 * eight monitors of about 110 bytes, the settings and the IG process state. Valid range 512 ..
 * 65536 bytes. Source: design. Status: assumed.
 */
#define APP_JSON_MAX 3072

/**
 * Longest last-action message of the app host shown by the launcher, bytes.
 *
 * Valid range 64 .. 1024 bytes. Source: design. Status: assumed.
 */
#define APP_MSG_MAX 200

/* ---- Monitors -------------------------------------------------------------------------------- */

/**
 * Monitors listed; a monitor number is 1 to this, count.
 *
 * Valid range 1 .. 32 count. Source: design. Status: assumed.
 */
#define APP_MONITORS_MAX 8

/**
 * Period of the monitor enumeration (a monitor plugged in or out appears in the list), s.
 *
 * Valid range 0.5 .. 60.0 s. Source: design. Status: assumed.
 */
#define APP_MONITOR_POLL_S 5.0

/**
 * Base of the numbers in monitor device names and command arguments.
 *
 * Valid range 10 .. 10. Source: definition.
 */
#define APP_DECIMAL 10

/* ---- Image generator process ----------------------------------------------------------------- */

/**
 * UDP port the IG listens on for CIGI when started by the app (CigiPort in the IG's
 * DefaultGame.ini).
 *
 * Valid range 1024 .. 65535. Source: icd: docs/icd/cigi-ig.md. Status: assumed.
 */
#define APP_CIGI_PORT_DEFAULT 47100

/**
 * Highest UDP or TCP port number.
 *
 * Valid range 65535 .. 65535. Source: standard: RFC 793 and RFC 768, 16-bit port field.
 */
#define APP_PORT_MAX 65535

/**
 * Address the simulator sends CIGI to after starting the IG on this computer.
 *
 * Source: design. Status: assumed.
 */
#define APP_IG_HOST "127.0.0.1"

/**
 * Environment variable of the packaged IG folder (as ig/unreal/run_ig.bat).
 *
 * Source: design. Status: assumed.
 */
#define APP_ENV_IG_PACKAGE "AZOS_IG_PACKAGE"

/**
 * Packaged IG folder when AZOS_IG_PACKAGE is not set (ig/unreal/build.ps1, run_ig.bat).
 *
 * Source: design. Status: assumed.
 */
#define APP_IG_PACKAGE_DEFAULT "D:\\AzosIG\\package"

/**
 * The packaged IG's executable in its folder.
 *
 * Source: design. Status: assumed.
 */
#define APP_IG_PACKAGE_EXE "Windows\\AzosIG.exe"

/**
 * The packaged IG's user folder (-userdir) in its folder, as run_ig.bat.
 *
 * Source: design. Status: assumed.
 */
#define APP_IG_PACKAGE_USER "user"

/**
 * Environment variable of the Unreal Engine folder (as run_ig.bat).
 *
 * Source: design. Status: assumed.
 */
#define APP_ENV_UE_DIR "AZOS_UE_DIR"

/**
 * Unreal Engine folder when AZOS_UE_DIR is not set.
 *
 * Source: design. Status: assumed.
 */
#define APP_UE_DIR_DEFAULT "D:\\Epic Games\\UE_5.8"

/**
 * The editor executable in the engine folder (the IG runs in its game mode, -game).
 *
 * Source: design. Status: assumed.
 */
#define APP_UE_EDITOR_EXE "Engine\\Binaries\\Win64\\UnrealEditor.exe"

/**
 * Environment variable of the IG's work folder (caches, project user folder; as run_ig.bat).
 *
 * Source: design. Status: assumed.
 */
#define APP_ENV_WORK_DIR "AZOS_WORK_DIR"

/**
 * IG work folder when AZOS_WORK_DIR is not set (ig/unreal/setup.ps1).
 *
 * Source: design. Status: assumed.
 */
#define APP_WORK_DIR_DEFAULT "D:\\AzosIG"

/**
 * The IG's Unreal project in the repository.
 *
 * Source: design. Status: assumed.
 */
#define APP_UPROJECT "ig\\unreal\\AzosIG\\AzosIG.uproject"

/**
 * After app quit, how long the simulator keeps serving so the app windows get the quit message
 * before it stops, s.
 *
 * Valid range 0.1 .. 5.0 s. Source: design. Status: assumed.
 */
#define APP_QUIT_LINGER_S 0.5

/**
 * A simulator started by the AZOS app quits after this long with no window, no ground station and
 * no IG, s.
 *
 * no orphan stays alive frozen in the background; long enough for a browser window to start or be
 * reopened. Valid range 10.0 .. 86400.0 s. Source: design.
 */
#define APP_ORPHAN_QUIT_S 120.0

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((APP_PAGE_COUNT) >= 1) && ((APP_PAGE_COUNT) <= 16), prm_APP_PAGE_COUNT);
AZOS_STATIC_ASSERT(((APP_TITLE_MAX) >= 16) && ((APP_TITLE_MAX) <= 256), prm_APP_TITLE_MAX);
AZOS_STATIC_ASSERT(((APP_URL_MAX) >= 64) && ((APP_URL_MAX) <= 1024), prm_APP_URL_MAX);
AZOS_STATIC_ASSERT(((APP_PATH_MAX) >= 260) && ((APP_PATH_MAX) <= 4096), prm_APP_PATH_MAX);
AZOS_STATIC_ASSERT(((APP_CMDLINE_MAX) >= 1024) && ((APP_CMDLINE_MAX) <= 32768), prm_APP_CMDLINE_MAX);
AZOS_STATIC_ASSERT(((APP_LAUNCHER_W) >= 400) && ((APP_LAUNCHER_W) <= 4096), prm_APP_LAUNCHER_W);
AZOS_STATIC_ASSERT(((APP_LAUNCHER_H) >= 300) && ((APP_LAUNCHER_H) <= 4096), prm_APP_LAUNCHER_H);
AZOS_STATIC_ASSERT(((APP_LAUNCHER_MARGIN) >= 1) && ((APP_LAUNCHER_MARGIN) <= 8), prm_APP_LAUNCHER_MARGIN);
AZOS_STATIC_ASSERT(((APP_TAG_PENDING) >= 1) && ((APP_TAG_PENDING) <= 32), prm_APP_TAG_PENDING);
AZOS_STATIC_ASSERT(((APP_PORT_FIRST) >= 1024) && ((APP_PORT_FIRST) <= 65535), prm_APP_PORT_FIRST);
AZOS_STATIC_ASSERT(((APP_PORT_COUNT) >= 1) && ((APP_PORT_COUNT) <= 1000), prm_APP_PORT_COUNT);
AZOS_STATIC_ASSERT(((APP_FILE_MAX) >= 256) && ((APP_FILE_MAX) <= 65536), prm_APP_FILE_MAX);
AZOS_STATIC_ASSERT(((APP_JSON_MAX) >= 512) && ((APP_JSON_MAX) <= 65536), prm_APP_JSON_MAX);
AZOS_STATIC_ASSERT(((APP_MSG_MAX) >= 64) && ((APP_MSG_MAX) <= 1024), prm_APP_MSG_MAX);
AZOS_STATIC_ASSERT(((APP_MONITORS_MAX) >= 1) && ((APP_MONITORS_MAX) <= 32), prm_APP_MONITORS_MAX);
AZOS_STATIC_ASSERT(((APP_DECIMAL) >= 10) && ((APP_DECIMAL) <= 10), prm_APP_DECIMAL);
AZOS_STATIC_ASSERT(((APP_CIGI_PORT_DEFAULT) >= 1024) && ((APP_CIGI_PORT_DEFAULT) <= 65535), prm_APP_CIGI_PORT_DEFAULT);
AZOS_STATIC_ASSERT(((APP_PORT_MAX) >= 65535) && ((APP_PORT_MAX) <= 65535), prm_APP_PORT_MAX);

#endif /* SIM_APP_PARAMS_H */
