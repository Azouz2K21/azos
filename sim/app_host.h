/**
 * @file app_host.h
 * @brief The AZOS desktop app's side in the simulator: pages opened in app windows (`ui open`),
 *        the Unreal image generator started and stopped by the app (`ig start`, `ig stop`), the
 *        app settings (`app set`), `app quit`, the monitors, the instance file the Start-menu
 *        starter reads, the app endpoint, and what every window shows of the pilot guidance
 *        (`ui help`, `ui advice`). Test equipment, not airborne software.
 *
 * Interface: docs/icd/ground-station-protocol.md, section "AZOS app". The starter and the
 * Start-menu entry are in tools/app/.
 *
 * - App windows are browser windows without tabs or address bar (Edge, else Chrome: `--app=`),
 *   on their own browser profile, placed on a monitor, and given the AZOS Application User Model
 *   ID (APP_AUMID) so the taskbar groups them under the pinned AZOS entry. A page already open in
 *   an app window is brought to the front instead of being opened twice.
 * - The IG is started like ig/unreal/run_ig.bat starts it (the packaged build, else the editor in
 *   its game mode) with -AzosMonitor, -AzosWorld and -CigiPort, and without a console window;
 *   the app host keeps its process handle and stops only that process (never a program found by
 *   its name).
 * - Settings (Unreal and telemetry monitors, Unreal sound, scenery, alert advice on the flying
 *   view) are kept in APP_SETTINGS_FILE in the ground station folder, next to local_config.json.
 * - `ui help on|off|toggle` shows or hides the controls and help card in every window (the
 *   overlay of the flying view, the ground station, the telemetry window); it is not kept.
 *   `ui advice on|off` shows or hides the advice card of the newest alert there; it is kept in the
 *   settings. Both are in the status ("app": "ui"), so every window follows.
 * - Monitor n is the n-th of the monitors sorted by their Windows device number (\\.\DISPLAYn),
 *   1-based; 0 in a setting means "choose": Unreal on the primary monitor, the other windows on the
 *   first monitor that is not Unreal's.
 *
 * On other systems than Windows the pages open in the default browser and the IG is not started.
 */
#ifndef SIM_APP_HOST_H
#define SIM_APP_HOST_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "app_params.h"
#include "ig_host.h"
#include "world.h"

/** Pages `ui open` knows (APP_PAGE_COUNT). */
typedef enum {
    APP_PAGE_LAUNCHER = 0,
    APP_PAGE_TELEMETRY,
    APP_PAGE_GROUNDSTATION,
    APP_PAGE_MISSION,
    APP_PAGE_SCENARIOS
} app_page_t;

/** Worlds the IG may be started with (APP_WORLDS). */
typedef enum { APP_WORLD_CESIUM = 0, APP_WORLD_GOOGLE, APP_WORLD_FLAT } app_world_t;

/** One monitor, in virtual-screen pixels. */
typedef struct {
    int x, y, w, h;                     /**< Rectangle. */
    bool primary;                       /**< The primary monitor. */
    int device;                         /**< Number of its device name \\.\DISPLAYn (sort key). */
} app_monitor_t;

/** The app settings (APP_SETTINGS_FILE). */
typedef struct {
    int unreal_monitor;                 /**< 1..n, 0 = choose (the primary). */
    int telemetry_monitor;              /**< 1..n, 0 = choose (another than Unreal's). */
    bool sound;                         /**< Unreal's sound on (off: -nosound). */
    app_world_t world;                  /**< Scenery of the IG: cesium (default) or google (opt-in). */
    bool advice;                        /**< The advice card of the newest alert is shown (`ui advice`). */
} app_settings_t;

/** Starts a program; returns true and its process handle and ID, or false. Replaced in tests. */
typedef bool (*app_launch_fn)(void *ctx, const char *cmdline, uintptr_t *handle, unsigned long *pid);

/** The IG process started by the app host. */
typedef struct {
    bool running;                       /**< Started and not seen to exit. */
    uintptr_t handle;                   /**< Process handle (Windows), 0 in tests. */
    unsigned long pid;                  /**< Process ID. */
    int monitor;                        /**< Monitor it was put on (1-based). */
    app_world_t world;                  /**< World it was started with. */
    int cigi_port;                      /**< UDP port it listens on. */
    bool editor;                        /**< The editor's game mode (false: the packaged build). */
} app_ig_proc_t;

/** App window awaited to be given the AZOS taskbar identity. */
typedef struct {
    bool used;
    char title[APP_TITLE_MAX];          /**< Exact window title (the page's title). */
    double deadline;                    /**< Wall time after which it is no longer looked for, s. */
} app_tag_t;

/** State of the app host. */
typedef struct {
    uint16_t port;                      /**< The simulator's HTTP port, 0 before it listens. */
    unsigned long pid;                  /**< The simulator's process ID. */
    bool by_app;                        /**< Started by the AZOS app (--app): app quit stops it. */
    bool quit;                          /**< app quit asked for: the simulator stops. */
    bool close_pages;                   /**< app quit asked for: tell the pages to close (sitl_main). */
    char root[APP_PATH_MAX];            /**< Ground station folder, absolute. */
    char repo[APP_PATH_MAX];            /**< Repository: the folder above it. */
    char settings_path[APP_PATH_MAX];   /**< APP_SETTINGS_FILE in the ground station folder. */
    char instance_path[APP_PATH_MAX];   /**< APP_INSTANCE_FILE next to the NVM folder ("" = none). */
    app_settings_t set;
    app_monitor_t mon[APP_MONITORS_MAX];
    int n_mon;
    double next_mon_t;                  /**< Next monitor enumeration, wall time s. */
    app_ig_proc_t ig;
    app_tag_t tag[APP_TAG_PENDING];
    double next_tag_t;                  /**< Next search for awaited windows, wall time s. */
    char browser[APP_PATH_MAX];         /**< Edge or Chrome executable ("" = default browser). */
    char msg[APP_MSG_MAX];              /**< Last action, for the launcher. */
    app_launch_fn launch;               /**< Process launcher (the real one by default). */
    void *launch_ctx;
    bool no_windows;                    /**< Tests: never look for or move real windows. */
    bool help;                          /**< The controls and help card is shown (`ui help`). */
    unsigned clients;                   /**< Ground station connections now (set by the simulator loop). */
    double alone_t0;                    /**< Wall time since which nothing watches this simulator (0: not yet). */
} app_host_t;

/** Set up: paths from the ground station folder and the NVM folder, settings read, monitors
    listed, browser found. by_app: the simulator was started by the AZOS app. */
void app_host_init(app_host_t *a, const char *root, const char *nvm_dir, bool by_app);

/** The simulator listens on port: write the instance file. */
void app_host_listening(app_host_t *a, uint16_t port);

/** PID and port from the text of an instance file ({"app":"azos_sitl","pid":..,"port":..});
    false when the text is not one. */
bool app_instance_parse(const char *text, unsigned long *pid, unsigned *port);

/** Another AZOS simulator runs with this NVM folder: the instance file names a running
    azos_sitl process that is not this one. Its PID and port, or false (no file, this process,
    a process that has ended, or another program that got the number). */
bool app_host_other_instance(const app_host_t *a, unsigned long *pid, unsigned *port);

/** The simulator stops: stop the IG the app host started, remove the instance file. */
void app_host_shutdown(app_host_t *a, world_t *w, ig_host_t *ig);

/** Whether a command line is the app host's: `ui ...` (open, help, advice), `app ...`,
    `ig start ...`, `ig stop`. */
bool app_host_is_command(const char *line);

/** Run an app host command; false when it is not understood. Outcomes are in the event log and
    in a->msg. */
bool app_host_command(app_host_t *a, world_t *w, ig_host_t *ig, const char *line, double now_s);

/** Open a page in an app window (or bring its window to the front). */
bool app_host_open(app_host_t *a, world_t *w, app_page_t page, double now_s);

/** Periodic work: awaited windows, monitor list, the IG process's exit. */
void app_host_poll(app_host_t *a, world_t *w, ig_host_t *ig, double now_s);

/** The "app" object of the status message. Returns its length (0 when it does not fit). */
size_t app_host_status_json(const app_host_t *a, char *buf, size_t size);

/** The instance object: {"app":"azos_sitl","pid":..,"port":..,"by_app":..}. */
size_t app_host_instance_json(const app_host_t *a, char *buf, size_t size);

/** The app endpoint: GET answers the instance object; POST "open <page>" opens a page. Returns the HTTP status. */
int app_host_http(app_host_t *a, world_t *w, const char *method, const char *body, char *out, size_t size, double now_s);

/* ---- Pure helpers (unit tests) ---------------------------------------------------------------- */

/** Page of a name (launcher, telemetry, groundstation, mission, scenarios), or -1. */
int app_page_find(const char *name);
/** Name, window title and address path (with its query) of a page. */
const char *app_page_name(app_page_t p);
const char *app_page_title(app_page_t p);
const char *app_page_path(app_page_t p);

/** World of a name (cesium, google, flat), or -1; and the name of a world. */
int app_world_find(const char *name);
const char *app_world_name(app_world_t w);

/** Default settings. */
void app_settings_default(app_settings_t *s);
/** Settings from the JSON text of the settings file (missing or bad fields keep their defaults). */
void app_settings_parse(const char *text, app_settings_t *s);
/** The settings file's JSON text. Returns its length (0 when it does not fit). */
size_t app_settings_format(const app_settings_t *s, char *buf, size_t size);

/** Sort monitors by device number and return the index (0-based) of monitor n (1-based), or of
    the choice for 0 / an unknown number: Unreal's (primary), or another than avoid (0-based, -1 none). */
int app_monitor_pick(const app_monitor_t *m, int n_mon, int n, int avoid);
/** Sort monitors by their device number. */
void app_monitor_sort(app_monitor_t *m, int n_mon);

/** Monitor (0-based) of the IG and of the other windows for the settings. */
int app_unreal_monitor(const app_host_t *a);
int app_windows_monitor(const app_host_t *a);

/** The IG's command line: exe (packaged AzosIG.exe or UnrealEditor.exe), uproject ("" for the
    packaged build), user folder ("" for none), local_config.json, monitor (1-based) and its
    rectangle, world, CIGI port and sound. Returns its length (0 when it does not fit). */
size_t app_ig_cmdline(char *buf, size_t size, const char *exe, const char *uproject, const char *userdir,
                      const char *config, int monitor, const app_monitor_t *rect, app_world_t world, int cigi_port,
                      bool sound);

/** The browser command line of an app window: URL, profile folder, monitor rectangle, centred
    window of w x h (0: maximised). Returns its length (0 when it does not fit). */
size_t app_browser_cmdline(char *buf, size_t size, const char *browser, const char *url, const char *profile,
                           const app_monitor_t *rect, int w, int h);

#endif /* SIM_APP_HOST_H */
