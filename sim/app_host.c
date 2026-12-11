/**
 * @file app_host.c
 * @brief The AZOS desktop app's side in the simulator (app_host.h). Test equipment, not airborne
 *        software.
 */
#ifdef _WIN32
#include <winsock2.h>
#include <windows.h>
#include <objbase.h>
#include <shellapi.h>
#else
#include <errno.h>
#include <netinet/in.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>
#endif

#include "app_host.h"
#include "app_tables.h"
#include "commands_params.h"
#include "scenario.h"
#include "server_params.h"

#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/** Words of the commands: "ui open <page>", "ui help on|off|toggle", "ui advice on|off",
    "app set <key> <value>", "app quit", "ig start ...". */
enum { TOK_VERB = 0, TOK_SUB = 1 };

/* ---- Small helpers ----------------------------------------------------------------------------- */

/** Keep the last action for the launcher and put it in the event log. */
static void say(app_host_t *a, world_t *w, const char *level, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(a->msg, sizeof(a->msg), fmt, ap);
    va_end(ap);
    if (w != NULL) world_event(w, level, "%s", a->msg);
}

static bool is_sep(char c)
{
    return c == '/' || c == '\\';
}

/** The folder above a path (without its separator); "" when there is none. */
static void parent_of(const char *path, char *out, size_t size)
{
    size_t n;
    snprintf(out, size, "%s", path);
    n = strlen(out);
    while (n > 1u && is_sep(out[n - 1u])) out[--n] = '\0';
    while (n > 0u && !is_sep(out[n - 1u])) n--;
    while (n > 1u && is_sep(out[n - 1u])) n--;
    out[n] = '\0';
}

/** dir + separator + name. */
static void join(char *out, size_t size, const char *dir, const char *name)
{
#ifdef _WIN32
    static const char sep[] = "\\";
#else
    static const char sep[] = "/";
#endif
    if (dir[0] == '\0') snprintf(out, size, "%s", name);
    else snprintf(out, size, "%s%s%s", dir, is_sep(dir[strlen(dir) - 1u]) ? "" : sep, name);
}

#ifdef _WIN32
static bool file_exists(const char *path)
{
    FILE *f = (path[0] != '\0') ? fopen(path, "rb") : NULL;
    if (f == NULL) return false;
    fclose(f);
    return true;
}
#endif

/** Absolute form of a path (the path itself when it cannot be resolved). */
static void absolute(const char *path, char *out, size_t size)
{
#ifdef _WIN32
    if (_fullpath(out, path, size) == NULL) snprintf(out, size, "%s", path);
#else
    char *r = realpath(path, NULL);
    snprintf(out, size, "%s", (r != NULL) ? r : path);
    free(r);
#endif
}

/** Whole number of a word, false when it is not one. */
static bool whole(const char *s, long *v)
{
    char *end;
    if (s == NULL || *s == '\0') return false;
    *v = strtol(s, &end, APP_DECIMAL);
    return *end == '\0';
}

/* ---- Pages, worlds, settings ------------------------------------------------------------------- */

int app_page_find(const char *name)
{
    int i;
    for (i = 0; name != NULL && i < APP_PAGE_COUNT; i++) {
        if (strcmp(name, app_pages[i].name) == 0) return i;
    }
    return -1;
}

const char *app_page_name(app_page_t p)
{
    return ((int)p >= 0 && (int)p < APP_PAGE_COUNT) ? app_pages[p].name : "";
}

const char *app_page_title(app_page_t p)
{
    return ((int)p >= 0 && (int)p < APP_PAGE_COUNT) ? app_pages[p].title : "";
}

const char *app_page_path(app_page_t p)
{
    return ((int)p >= 0 && (int)p < APP_PAGE_COUNT) ? app_pages[p].path : "/";
}

int app_world_find(const char *name)
{
    int i;
    for (i = 0; name != NULL && i < APP_WORLD_NAMES; i++) {
        if (strcmp(name, app_world_names[i]) == 0) return i;
    }
    return -1;
}

const char *app_world_name(app_world_t w)
{
    return ((int)w >= 0 && (int)w < APP_WORLD_NAMES) ? app_world_names[w] : app_world_names[APP_WORLD_CESIUM];
}

void app_settings_default(app_settings_t *s)
{
    memset(s, 0, sizeof(*s));
    s->unreal_monitor = 0;
    s->telemetry_monitor = 0;
    s->sound = true;
    s->world = APP_WORLD_CESIUM; /* free; Google 3D is billed per tile and only chosen by the user */
    s->advice = true;            /* the advice card of the newest alert is shown until it is turned off */
}

/** Text after "key": in a JSON object (spaces skipped), or NULL. */
static const char *json_value(const char *text, const char *key)
{
    char pat[APP_TITLE_MAX];
    const char *p;
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    p = strstr(text, pat);
    if (p == NULL) return NULL;
    p += strlen(pat);
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
    if (*p != ':') return NULL;
    p++;
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
    return p;
}

static void json_monitor(const char *text, const char *key, int *v)
{
    const char *p = json_value(text, key);
    char *end;
    long n;
    if (p == NULL) return;
    n = strtol(p, &end, APP_DECIMAL);
    if (end != p && n >= 0 && n <= APP_MONITORS_MAX) *v = (int)n;
}

void app_settings_parse(const char *text, app_settings_t *s)
{
    const char *p;
    if (text == NULL) return;
    json_monitor(text, "unreal_monitor", &s->unreal_monitor);
    json_monitor(text, "telemetry_monitor", &s->telemetry_monitor);
    p = json_value(text, "sound");
    if (p != NULL && strncmp(p, "true", strlen("true")) == 0) s->sound = true;
    if (p != NULL && strncmp(p, "false", strlen("false")) == 0) s->sound = false;
    p = json_value(text, "advice");
    if (p != NULL && strncmp(p, "true", strlen("true")) == 0) s->advice = true;
    if (p != NULL && strncmp(p, "false", strlen("false")) == 0) s->advice = false;
    p = json_value(text, "scenery");
    if (p != NULL && *p == '"') {
        char name[APP_TITLE_MAX];
        size_t k = 0;
        int wld;
        p++;
        while (*p != '"' && *p != '\0' && k + 1u < sizeof(name)) name[k++] = *p++;
        name[k] = '\0';
        wld = app_world_find(name);
        if (wld >= 0 && wld != (int)APP_WORLD_FLAT) s->world = (app_world_t)wld;
    }
}

size_t app_settings_format(const app_settings_t *s, char *buf, size_t size)
{
    int n = snprintf(buf, size, "{\"unreal_monitor\":%d,\"telemetry_monitor\":%d,\"sound\":%s,\"scenery\":\"%s\","
                     "\"advice\":%s}",
                     s->unreal_monitor, s->telemetry_monitor, s->sound ? "true" : "false", app_world_name(s->world),
                     s->advice ? "true" : "false");
    return (n > 0 && (size_t)n < size) ? (size_t)n : 0u;
}

static void settings_load(app_host_t *a)
{
    char text[APP_FILE_MAX];
    FILE *f;
    size_t got;
    app_settings_default(&a->set);
    f = (a->settings_path[0] != '\0') ? fopen(a->settings_path, "rb") : NULL;
    if (f == NULL) return;
    got = fread(text, 1u, sizeof(text) - 1u, f);
    text[got] = '\0';
    fclose(f);
    app_settings_parse(text, &a->set);
}

static bool settings_save(app_host_t *a)
{
    char text[APP_FILE_MAX];
    size_t n = app_settings_format(&a->set, text, sizeof(text));
    FILE *f;
    bool ok;
    if (n == 0u || a->settings_path[0] == '\0') return false;
    f = fopen(a->settings_path, "wb");
    if (f == NULL) return false;
    ok = fwrite(text, 1u, n, f) == n;
    return (fclose(f) == 0) && ok;
}

/* ---- Monitors ---------------------------------------------------------------------------------- */

void app_monitor_sort(app_monitor_t *m, int n_mon)
{
    int i, j;
    for (i = 1; i < n_mon; i++) { /* insertion sort: a handful of monitors */
        app_monitor_t t = m[i];
        for (j = i; j > 0 && m[j - 1].device > t.device; j--) m[j] = m[j - 1];
        m[j] = t;
    }
}

int app_monitor_pick(const app_monitor_t *m, int n_mon, int n, int avoid)
{
    int i;
    if (n_mon <= 0) return -1;
    if (n >= 1 && n <= n_mon) return n - 1;
    if (avoid < 0) {
        for (i = 0; i < n_mon; i++) {
            if (m[i].primary) return i;
        }
        return 0;
    }
    for (i = 0; i < n_mon; i++) {
        if (i != avoid) return i;
    }
    return avoid;
}

int app_unreal_monitor(const app_host_t *a)
{
    return app_monitor_pick(a->mon, a->n_mon, a->set.unreal_monitor, -1);
}

int app_windows_monitor(const app_host_t *a)
{
    int unreal = a->ig.running ? a->ig.monitor - 1 : app_unreal_monitor(a); /* where the IG is, else will be */
    return app_monitor_pick(a->mon, a->n_mon, a->set.telemetry_monitor, unreal);
}

#ifdef _WIN32
/** Monitor (0-based) of a page's window: the launcher on the primary monitor unless the IG the
    app started is there, every other page on the telemetry monitor. */
static int page_monitor(const app_host_t *a, app_page_t p)
{
    int primary = app_monitor_pick(a->mon, a->n_mon, 0, -1);
    if (p == APP_PAGE_LAUNCHER && !(a->ig.running && a->ig.monitor - 1 == primary)) return primary;
    return app_windows_monitor(a);
}

/** Number at the end of a device name (\\.\DISPLAY3 is 3). */
static int device_number(const char *name)
{
    const char *p = name + strlen(name);
    while (p > name && isdigit((unsigned char)p[-1])) p--;
    return (int)strtol(p, NULL, APP_DECIMAL);
}

static BOOL CALLBACK monitor_cb(HMONITOR hm, HDC dc, LPRECT r, LPARAM lp)
{
    app_host_t *a = (app_host_t *)lp;
    MONITORINFOEXA mi;
    (void)dc;
    (void)r;
    if (a->n_mon >= APP_MONITORS_MAX) return FALSE;
    memset(&mi, 0, sizeof(mi));
    mi.cbSize = sizeof(mi);
    if (GetMonitorInfoA(hm, (LPMONITORINFO)&mi)) {
        app_monitor_t *m = &a->mon[a->n_mon++];
        m->x = mi.rcMonitor.left;
        m->y = mi.rcMonitor.top;
        m->w = mi.rcMonitor.right - mi.rcMonitor.left;
        m->h = mi.rcMonitor.bottom - mi.rcMonitor.top;
        m->primary = (mi.dwFlags & MONITORINFOF_PRIMARY) != 0u;
        m->device = device_number(mi.szDevice);
    }
    return TRUE;
}
#endif

static void list_monitors(app_host_t *a)
{
    a->n_mon = 0;
#ifdef _WIN32
    EnumDisplayMonitors(NULL, NULL, monitor_cb, (LPARAM)a);
#endif
    app_monitor_sort(a->mon, a->n_mon);
}

/* ---- Command lines ------------------------------------------------------------------------------ */

size_t app_ig_cmdline(char *buf, size_t size, const char *exe, const char *uproject, const char *userdir,
                      const char *config, int monitor, const app_monitor_t *rect, app_world_t world, int cigi_port,
                      bool sound)
{
    int n = snprintf(buf, size, "\"%s\"%s%s%s%s -AzosConfig=\"%s\" -AzosMonitor=%d -windowed -WinX=%d -WinY=%d "
                     "-ResX=%d -ResY=%d -AzosWorld=%s -CigiPort=%d%s%s%s%s",
                     exe, uproject[0] ? " \"" : "", uproject, uproject[0] ? "\"" : "", uproject[0] ? " -game" : "",
                     config, monitor, rect->x, rect->y, rect->w, rect->h, app_world_name(world), cigi_port,
                     sound ? "" : " -nosound", userdir[0] ? " -userdir=\"" : "", userdir, userdir[0] ? "\"" : "");
    return (n > 0 && (size_t)n < size) ? (size_t)n : 0u;
}

size_t app_browser_cmdline(char *buf, size_t size, const char *browser, const char *url, const char *profile,
                           const app_monitor_t *rect, int w, int h)
{
    int x = rect->x, y = rect->y, ww = rect->w, hh = rect->h;
    int n;
    if (w > 0 && h > 0) {
        ww = (w < rect->w) ? w : rect->w;
        hh = (h < rect->h) ? h : rect->h;
        x = rect->x + (rect->w - ww) / APP_LAUNCHER_MARGIN;
        y = rect->y + (rect->h - hh) / APP_LAUNCHER_MARGIN;
    }
    n = snprintf(buf, size, "\"%s\" --app=%s --user-data-dir=\"%s\" --no-first-run --no-default-browser-check "
                 "--window-position=%d,%d --window-size=%d,%d%s",
                 browser, url, profile, x, y, ww, hh, (w > 0 && h > 0) ? "" : " --start-maximized");
    return (n > 0 && (size_t)n < size) ? (size_t)n : 0u;
}

/* ---- Processes and windows (Windows) ----------------------------------------------------------- */

#ifdef _WIN32
static bool launch_real(void *ctx, const char *cmdline, uintptr_t *handle, unsigned long *pid)
{
    STARTUPINFOA si;
    PROCESS_INFORMATION pi;
    static char buf[APP_CMDLINE_MAX];
    (void)ctx;
    memset(&si, 0, sizeof(si));
    si.cb = sizeof(si);
    snprintf(buf, sizeof(buf), "%s", cmdline);
    /* no handles inherited (the simulator's sockets stay its own), no console */
    if (!CreateProcessA(NULL, buf, NULL, NULL, FALSE, DETACHED_PROCESS, NULL, NULL, &si, &pi)) return false;
    CloseHandle(pi.hThread);
    if (handle != NULL) *handle = (uintptr_t)pi.hProcess;
    else CloseHandle(pi.hProcess);
    if (pid != NULL) *pid = (unsigned long)pi.dwProcessId;
    return true;
}

/** A visible Chromium top-level window with exactly this title, or NULL. */
typedef struct {
    const char *title;
    HWND found;
} find_t;

static BOOL CALLBACK find_cb(HWND h, LPARAM lp)
{
    find_t *f = (find_t *)lp;
    char cls[APP_TITLE_MAX], t[APP_TITLE_MAX];
    if (!IsWindowVisible(h)) return TRUE;
    if (GetClassNameA(h, cls, (int)sizeof(cls)) == 0 || strcmp(cls, APP_WINDOW_CLASS) != 0) return TRUE;
    if (GetWindowTextA(h, t, (int)sizeof(t)) == 0 || strcmp(t, f->title) != 0) return TRUE;
    f->found = h;
    return FALSE;
}

static HWND find_window(const char *title)
{
    find_t f;
    f.title = title;
    f.found = NULL;
    EnumWindows(find_cb, (LPARAM)&f);
    return f.found;
}

/** The Shell's property store of a window (IPropertyStore, propsys.h), as far as it is used here. */
typedef struct {
    app_guid_t fmtid;
    DWORD pid;
} propkey_t;
typedef struct {
    unsigned short vt, r1, r2, r3;
    void *p;
    void *pad; /* the rest of the PROPVARIANT union */
} propvar_t;
typedef struct ps ps_t;
typedef struct {
    HRESULT(WINAPI *query)(ps_t *, const void *, void **);
    ULONG(WINAPI *add_ref)(ps_t *);
    ULONG(WINAPI *release)(ps_t *);
    HRESULT(WINAPI *get_count)(ps_t *, DWORD *);
    HRESULT(WINAPI *get_at)(ps_t *, DWORD, void *);
    HRESULT(WINAPI *get_value)(ps_t *, const propkey_t *, propvar_t *);
    HRESULT(WINAPI *set_value)(ps_t *, const propkey_t *, const propvar_t *);
    HRESULT(WINAPI *commit)(ps_t *);
} ps_vtbl_t;
struct ps {
    const ps_vtbl_t *v;
};
typedef HRESULT(WINAPI *store_for_window_t)(HWND, const void *, void **);

/** Give a window the AZOS Application User Model ID: the taskbar groups it under the AZOS entry. */
static bool tag_window(HWND h)
{
    HMODULE sh = LoadLibraryA("shell32.dll");
    store_for_window_t fn = (sh != NULL) ? (store_for_window_t)(void (*)(void))GetProcAddress(sh, "SHGetPropertyStoreForWindow") : NULL;
    ps_t *ps = NULL;
    propkey_t key;
    propvar_t pv;
    wchar_t id[APP_TITLE_MAX];
    bool ok = false;
    if (fn == NULL || FAILED(fn(h, &app_iid_property_store, (void **)&ps)) || ps == NULL) return false;
    key.fmtid = app_pkey_aumid_fmtid;
    key.pid = app_pkey_aumid_pid;
    memset(&pv, 0, sizeof(pv));
    pv.vt = app_vt_lpwstr;
    if (MultiByteToWideChar(CP_UTF8, 0, APP_AUMID, -1, id, (int)(sizeof(id) / sizeof(id[0]))) > 0) {
        pv.p = id;
        ok = SUCCEEDED(ps->v->set_value(ps, &key, &pv));
        (void)ps->v->commit(ps);
    }
    ps->v->release(ps);
    return ok;
}

/** Put a window on a monitor: centred at w x h, or maximised there when w is 0. */
static void place_window(HWND h, const app_monitor_t *m, int w, int hgt)
{
    if (IsIconic(h) || IsZoomed(h)) ShowWindow(h, SW_RESTORE);
    if (w > 0 && hgt > 0) {
        int ww = (w < m->w) ? w : m->w, hh = (hgt < m->h) ? hgt : m->h;
        SetWindowPos(h, NULL, m->x + (m->w - ww) / APP_LAUNCHER_MARGIN, m->y + (m->h - hh) / APP_LAUNCHER_MARGIN, ww, hh,
                     SWP_NOZORDER | SWP_NOACTIVATE);
    } else {
        SetWindowPos(h, NULL, m->x, m->y, m->w, m->h, SWP_NOZORDER | SWP_NOACTIVATE);
        ShowWindow(h, SW_MAXIMIZE);
    }
}

/** Bring a window to the front (a background process may only flash it: the starter allows it). */
static void raise_window(HWND h)
{
    if (IsIconic(h)) ShowWindow(h, SW_RESTORE);
    if (!SetForegroundWindow(h)) SwitchToThisWindow(h, TRUE);
    BringWindowToTop(h);
}

/** Whether a UDP port is bound by another program (an IG listening for CIGI). */
static bool udp_busy(int port)
{
    SOCKET s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    struct sockaddr_in sa;
    int one = 1;
    bool busy;
    if (s == INVALID_SOCKET) return false;
    setsockopt(s, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, (const char *)&one, sizeof(one));
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_port = htons((u_short)port);
    sa.sin_addr.s_addr = htonl(INADDR_ANY);
    busy = bind(s, (struct sockaddr *)&sa, sizeof(sa)) != 0;
    closesocket(s);
    return busy;
}

/** An environment variable's value, or the default. */
static void env_or(const char *name, const char *dflt, char *out, size_t size)
{
    DWORD n = GetEnvironmentVariableA(name, out, (DWORD)size);
    if (n == 0u || n >= size) snprintf(out, size, "%s", dflt);
}
#else
/** A shell command (the default browser); the IG is not started on these systems. */
static bool launch_real(void *ctx, const char *cmdline, uintptr_t *handle, unsigned long *pid)
{
    (void)ctx;
    if (handle != NULL) *handle = 0u;
    if (pid != NULL) *pid = 0u;
    return system(cmdline) == 0;
}
#endif

/* ---- Set-up and files -------------------------------------------------------------------------- */

void app_host_init(app_host_t *a, const char *root, const char *nvm_dir, bool by_app)
{
    char nvm_parent[APP_PATH_MAX];
    memset(a, 0, sizeof(*a));
    a->by_app = by_app;
    a->launch = launch_real;
#ifdef _WIN32
    a->pid = (unsigned long)GetCurrentProcessId();
    {
        /* monitor rectangles in real pixels on scaled monitors, as the IG and the browser use them */
        typedef BOOL(WINAPI * dpi_aware_t)(void);
        HMODULE u = LoadLibraryA("user32.dll");
        dpi_aware_t fn = (u != NULL) ? (dpi_aware_t)(void (*)(void))GetProcAddress(u, "SetProcessDPIAware") : NULL;
        if (fn != NULL) (void)fn();
    }
    (void)CoInitializeEx(NULL, COINIT_APARTMENTTHREADED);
#else
    a->pid = (unsigned long)getpid();
#endif
    absolute(root, a->root, sizeof(a->root));
    parent_of(a->root, a->repo, sizeof(a->repo));
    join(a->settings_path, sizeof(a->settings_path), a->root, APP_SETTINGS_FILE);
    if (nvm_dir != NULL && nvm_dir[0] != '\0') {
        char nvm_abs[APP_PATH_MAX];
        absolute(nvm_dir, nvm_abs, sizeof(nvm_abs));
        parent_of(nvm_abs, nvm_parent, sizeof(nvm_parent));
        join(a->instance_path, sizeof(a->instance_path), nvm_parent, APP_INSTANCE_FILE);
    }
    settings_load(a);
    list_monitors(a);
#ifdef _WIN32
    {
        char env[APP_PATH_MAX];
        int i;
        if (GetEnvironmentVariableA(APP_ENV_BROWSER, env, (DWORD)sizeof(env)) > 0u && file_exists(env)) {
            snprintf(a->browser, sizeof(a->browser), "%s", env);
        }
        for (i = 0; a->browser[0] == '\0' && app_browsers[i].env != NULL; i++) {
            char dir[APP_PATH_MAX], exe[APP_PATH_MAX];
            DWORD n = GetEnvironmentVariableA(app_browsers[i].env, dir, (DWORD)sizeof(dir));
            if (n == 0u || n >= sizeof(dir)) continue;
            join(exe, sizeof(exe), dir, app_browsers[i].rel);
            if (file_exists(exe)) snprintf(a->browser, sizeof(a->browser), "%s", exe);
        }
    }
#endif
}

size_t app_host_instance_json(const app_host_t *a, char *buf, size_t size)
{
    int n = snprintf(buf, size, "{\"app\":\"azos_sitl\",\"pid\":%lu,\"port\":%u,\"by_app\":%s,\"url\":\"http://localhost:%u/\"}",
                     a->pid, (unsigned)a->port, a->by_app ? "true" : "false", (unsigned)a->port);
    return (n > 0 && (size_t)n < size) ? (size_t)n : 0u;
}

void app_host_listening(app_host_t *a, uint16_t port)
{
    char text[APP_FILE_MAX];
    size_t n;
    FILE *f;
    a->port = port;
    n = app_host_instance_json(a, text, sizeof(text));
    if (n == 0u || a->instance_path[0] == '\0') return;
    f = fopen(a->instance_path, "wb");
    if (f == NULL) return;
    (void)fwrite(text, 1u, n, f);
    (void)fclose(f);
}

bool app_instance_parse(const char *text, unsigned long *pid, unsigned *port)
{
    static const char k_app[] = "\"azos_sitl\"";
    const char *p = json_value(text, "app");
    char *end;
    unsigned long v, q;
    if (p == NULL || strncmp(p, k_app, strlen(k_app)) != 0) return false;
    p = json_value(text, "pid");
    if (p == NULL) return false;
    v = strtoul(p, &end, APP_DECIMAL);
    if (end == p || v == 0u) return false;
    p = json_value(text, "port");
    if (p == NULL) return false;
    q = strtoul(p, &end, APP_DECIMAL);
    if (end == p || q == 0u || q > APP_PORT_MAX) return false;
    if (pid != NULL) *pid = v;
    if (port != NULL) *port = (unsigned)q;
    return true;
}

/** Whether process pid runs an AZOS simulator (not another program that got the number). */
static bool sim_running(unsigned long pid)
{
    static const char k_image[] = "azos_sitl";
#ifdef _WIN32
    typedef BOOL(WINAPI * image_name_t)(HANDLE, DWORD, LPSTR, PDWORD);
    HMODULE k = GetModuleHandleA("kernel32.dll");
    image_name_t image_name = (k != NULL) ? (image_name_t)(void (*)(void))GetProcAddress(k, "QueryFullProcessImageNameA") : NULL;
    HANDLE h = OpenProcess((DWORD)app_process_query_limited, FALSE, (DWORD)pid);
    char path[APP_PATH_MAX];
    DWORD n = (DWORD)sizeof(path), code = 0;
    bool yes = false;
    if (h == NULL) return false;
    if (GetExitCodeProcess(h, &code) && code == STILL_ACTIVE) {
        yes = true; /* without the image name (old Windows), a running process is taken as one */
        if (image_name != NULL && image_name(h, 0, path, &n)) {
            const char *base = path;
            size_t i;
            for (i = 0; path[i] != '\0'; i++) {
                if (is_sep(path[i])) base = &path[i + 1u];
            }
            yes = (_strnicmp(base, k_image, strlen(k_image)) == 0);
        }
    }
    CloseHandle(h);
    return yes;
#else
    char path[APP_PATH_MAX], name[APP_TITLE_MAX];
    FILE *f;
    if (kill((pid_t)pid, 0) != 0 && errno != EPERM) return false;
    snprintf(path, sizeof(path), "/proc/%lu/comm", pid);
    f = fopen(path, "r");
    if (f == NULL) return true; /* no /proc (macOS): a running process is taken as one */
    name[0] = '\0';
    if (fgets(name, (int)sizeof(name), f) == NULL) name[0] = '\0';
    (void)fclose(f);
    return strncmp(name, k_image, strlen(k_image)) == 0;
#endif
}

bool app_host_other_instance(const app_host_t *a, unsigned long *pid, unsigned *port)
{
    char text[APP_FILE_MAX];
    unsigned long p = 0u;
    unsigned q = 0u;
    size_t n;
    FILE *f;
    if (a->instance_path[0] == '\0') return false;
    f = fopen(a->instance_path, "rb");
    if (f == NULL) return false;
    n = fread(text, 1u, sizeof(text) - 1u, f);
    (void)fclose(f);
    text[n] = '\0';
    if (!app_instance_parse(text, &p, &q) || p == a->pid || !sim_running(p)) return false;
    if (pid != NULL) *pid = p;
    if (port != NULL) *port = q;
    return true;
}

/* ---- The IG process ---------------------------------------------------------------------------- */

static void ig_forget(app_host_t *a)
{
#ifdef _WIN32
    if (a->ig.handle != 0u) CloseHandle((HANDLE)a->ig.handle);
#endif
    memset(&a->ig, 0, sizeof(a->ig));
}

/** Stop the IG the app host started (by its process handle); true when there was one. */
static bool ig_stop(app_host_t *a, world_t *w, ig_host_t *ig)
{
    if (!a->ig.running) return false;
#ifdef _WIN32
    if (a->ig.handle != 0u) (void)TerminateProcess((HANDLE)a->ig.handle, 0);
#endif
    say(a, w, "INFO", "Unreal IG stopped (PID %lu, started by AZOS)", a->ig.pid);
    ig_forget(a);
    if (ig != NULL && ig->enabled) ig_host_disconnect(ig, w);
    return true;
}

/** "ig start [<monitor>] [<udp port>]": start the IG like run_ig.bat and connect to it. */
static bool ig_start(app_host_t *a, world_t *w, ig_host_t *ig, char **tok, int n)
{
    long mon_arg = 0, port = APP_CIGI_PORT_DEFAULT;
    char addr[APP_TITLE_MAX];
    int mi;
    if (n > CMD_WORDS_2ARG || (n >= CMD_WORDS_1ARG && !whole(tok[CMD_ARG1], &mon_arg)) ||
        (n == CMD_WORDS_2ARG && !whole(tok[CMD_ARG2], &port))) {
        return false;
    }
    if (mon_arg < 0 || mon_arg > APP_MONITORS_MAX || port < 1 || port > APP_PORT_MAX) return false;
    snprintf(addr, sizeof(addr), "%s:%ld", APP_IG_HOST, port);
    if (a->ig.running) {
        say(a, w, "INFO", "Unreal IG already running (PID %lu, started by AZOS)", a->ig.pid);
        if (ig != NULL && !ig->enabled) (void)ig_host_connect(ig, w, addr, 0u);
        return true;
    }
    if (ig != NULL && ig->connected) {
        say(a, w, "INFO", "An IG is already connected (%s): not starting another", ig->addr_text);
        return true;
    }
    mi = app_monitor_pick(a->mon, a->n_mon, (mon_arg > 0) ? (int)mon_arg : a->set.unreal_monitor, -1);
#ifdef _WIN32
    if (!a->no_windows && udp_busy((int)port)) {
        say(a, w, "INFO", "UDP port %ld is in use (an IG started by hand?): connecting to it instead of starting another", port);
        if (ig != NULL) (void)ig_host_connect(ig, w, addr, 0u);
        return true;
    }
    {
        char pkg[APP_PATH_MAX], exe[APP_PATH_MAX], user[APP_PATH_MAX], ue[APP_PATH_MAX], work[APP_PATH_MAX];
        char proj[APP_PATH_MAX], config[APP_PATH_MAX], cmd[APP_CMDLINE_MAX], tmp[APP_PATH_MAX];
        bool editor = false;
        app_monitor_t whole_screen;
        const app_monitor_t *rect;
        env_or(APP_ENV_IG_PACKAGE, APP_IG_PACKAGE_DEFAULT, pkg, sizeof(pkg));
        env_or(APP_ENV_UE_DIR, APP_UE_DIR_DEFAULT, ue, sizeof(ue));
        env_or(APP_ENV_WORK_DIR, APP_WORK_DIR_DEFAULT, work, sizeof(work));
        join(exe, sizeof(exe), pkg, APP_IG_PACKAGE_EXE);
        join(user, sizeof(user), pkg, APP_IG_PACKAGE_USER);
        proj[0] = '\0';
        if (!file_exists(exe)) {
            join(exe, sizeof(exe), ue, APP_UE_EDITOR_EXE);
            join(proj, sizeof(proj), a->repo, APP_UPROJECT);
            join(tmp, sizeof(tmp), work, "project");
            snprintf(user, sizeof(user), "%s", tmp);
            {
                DWORD at = GetFileAttributesA(tmp);
                if (at == INVALID_FILE_ATTRIBUTES || (at & FILE_ATTRIBUTE_DIRECTORY) == 0u) user[0] = '\0';
            }
            editor = true;
            if (!file_exists(exe) || !file_exists(proj)) {
                say(a, w, "WARN", "No Unreal IG found: no packaged IG in %s and no Unreal Engine in %s (docs/unreal.md; "
                                  "or set AZOS_IG_PACKAGE / AZOS_UE_DIR)", pkg, ue);
                return true;
            }
        }
        /* the engine's caches on the work drive, as run_ig.bat (unless already set) */
        join(tmp, sizeof(tmp), work, "DDC");
        if (GetEnvironmentVariableA("UE-LocalDataCachePath", NULL, 0) == 0u) SetEnvironmentVariableA("UE-LocalDataCachePath", tmp);
        join(tmp, sizeof(tmp), work, "Zen");
        if (GetEnvironmentVariableA("UE-ZenDataPath", NULL, 0) == 0u) SetEnvironmentVariableA("UE-ZenDataPath", tmp);
        join(config, sizeof(config), a->root, "local_config.json");
        if (mi >= 0) {
            rect = &a->mon[mi];
        } else {
            memset(&whole_screen, 0, sizeof(whole_screen));
            whole_screen.w = GetSystemMetrics(SM_CXSCREEN);
            whole_screen.h = GetSystemMetrics(SM_CYSCREEN);
            rect = &whole_screen;
        }
        if (app_ig_cmdline(cmd, sizeof(cmd), exe, proj, user, config, mi + 1, rect, a->set.world, (int)port,
                           a->set.sound) == 0u) {
            say(a, w, "WARN", "Unreal IG not started: its command line is too long");
            return true;
        }
        if (!a->launch(a->launch_ctx, cmd, &a->ig.handle, &a->ig.pid)) {
            say(a, w, "WARN", "Unreal IG could not be started (%s)", exe);
            return true;
        }
        a->ig.running = true;
        a->ig.monitor = mi + 1;
        a->ig.world = a->set.world;
        a->ig.cigi_port = (int)port;
        a->ig.editor = editor;
        say(a, w, "INFO", "Unreal IG starting on monitor %d (%s world, %s, PID %lu); the picture comes in about %s",
            mi + 1, app_world_name(a->set.world), editor ? "editor game mode" : "packaged build", a->ig.pid,
            editor ? "a minute" : "20 s");
        if (ig != NULL) (void)ig_host_connect(ig, w, addr, 0u);
    }
#else
    (void)mi;
    say(a, w, "WARN", "ig start: the Unreal IG is started on Windows only (ig/unreal/run_ig.bat)");
#endif
    return true;
}

/* ---- App windows ------------------------------------------------------------------------------- */

bool app_host_open(app_host_t *a, world_t *w, app_page_t page, double now_s)
{
    char url[APP_URL_MAX];
    if ((int)page < 0 || (int)page >= APP_PAGE_COUNT) return false;
    snprintf(url, sizeof(url), "http://localhost:%u%s", (unsigned)a->port, app_page_path(page));
#ifdef _WIN32
    {
        HWND h = a->no_windows ? NULL : find_window(app_page_title(page));
        int mi = page_monitor(a, page);
        char profile[APP_PATH_MAX], cmd[APP_CMDLINE_MAX];
        app_monitor_t whole_screen;
        const app_monitor_t *rect;
        int i;
        if (h != NULL) {
            raise_window(h);
            say(a, w, "INFO", "%s window brought to the front", app_page_title(page));
            return true;
        }
        for (i = 0; i < APP_TAG_PENDING; i++) {
            const app_tag_t *t = &a->tag[i];
            if (t->used && now_s <= t->deadline && strcmp(t->title, app_page_title(page)) == 0) {
                /* asked again before its window is up (two clicks): it comes to the front when it is */
                say(a, w, "INFO", "%s window is opening", app_page_title(page));
                return true;
            }
        }
        if (a->browser[0] == '\0') {
            ShellExecuteA(NULL, "open", url, NULL, NULL, SW_SHOWNORMAL);
            say(a, w, "INFO", "%s opened in the default browser (no Edge or Chrome found for an app window)", url);
            return true;
        }
        if (GetEnvironmentVariableA(APP_ENV_PROFILE, profile, (DWORD)sizeof(profile)) == 0u) {
            char local[APP_PATH_MAX], dir[APP_PATH_MAX];
            if (GetEnvironmentVariableA("LOCALAPPDATA", local, (DWORD)sizeof(local)) == 0u) local[0] = '\0';
            join(profile, sizeof(profile), local, APP_PROFILE_DIR);
            parent_of(profile, dir, sizeof(dir));
            (void)CreateDirectoryA(dir, NULL);
        }
        if (mi >= 0) {
            rect = &a->mon[mi];
        } else {
            memset(&whole_screen, 0, sizeof(whole_screen));
            whole_screen.w = GetSystemMetrics(SM_CXSCREEN);
            whole_screen.h = GetSystemMetrics(SM_CYSCREEN);
            rect = &whole_screen;
        }
        if (app_browser_cmdline(cmd, sizeof(cmd), a->browser, url, profile, rect,
                                page == APP_PAGE_LAUNCHER ? APP_LAUNCHER_W : 0,
                                page == APP_PAGE_LAUNCHER ? APP_LAUNCHER_H : 0) == 0u ||
            !a->launch(a->launch_ctx, cmd, NULL, NULL)) {
            ShellExecuteA(NULL, "open", url, NULL, NULL, SW_SHOWNORMAL);
            say(a, w, "WARN", "%s opened in the default browser (the app window could not be started)", url);
            return true;
        }
        for (i = 0; i < APP_TAG_PENDING; i++) {
            app_tag_t *t = &a->tag[i];
            if (t->used && strcmp(t->title, app_page_title(page)) != 0) continue;
            t->used = true;
            snprintf(t->title, sizeof(t->title), "%s", app_page_title(page));
            t->deadline = now_s + APP_TAG_TIMEOUT_S;
            break;
        }
        a->next_tag_t = now_s;
        say(a, w, "INFO", "%s opening on monitor %d", app_page_title(page), mi + 1);
    }
#else
    {
        char cmd[APP_CMDLINE_MAX];
        (void)now_s;
#ifdef __APPLE__
        snprintf(cmd, sizeof(cmd), "open '%s'", url);
#else
        snprintf(cmd, sizeof(cmd), "xdg-open '%s' >/dev/null 2>&1 &", url);
#endif
        if (a->launch(a->launch_ctx, cmd, NULL, NULL)) say(a, w, "INFO", "%s opened in the browser", url);
        else say(a, w, "INFO", "Open %s in a browser", url);
    }
#endif
    return true;
}

/* ---- Commands ---------------------------------------------------------------------------------- */

bool app_host_is_command(const char *line)
{
    char buf[CMD_LINE_MAX];
    char *tok[CMD_TOKENS_MAX];
    int n;
    snprintf(buf, sizeof(buf), "%s", line);
    n = scn_split(buf, tok, CMD_TOKENS_MAX);
    if (n == 0) return false;
    if (strcmp(tok[TOK_VERB], "ui") == 0 || strcmp(tok[TOK_VERB], "app") == 0) return true;
    return strcmp(tok[TOK_VERB], "ig") == 0 && n >= CMD_WORDS_NOARG &&
           (strcmp(tok[TOK_SUB], "start") == 0 || strcmp(tok[TOK_SUB], "stop") == 0);
}

/** "app set <key> <value>". */
static bool app_set(app_host_t *a, world_t *w, const char *key, const char *val)
{
    long v;
    if (strcmp(key, "unreal_monitor") == 0 || strcmp(key, "telemetry_monitor") == 0) {
        if (!whole(val, &v) || v < 0 || v > APP_MONITORS_MAX) return false;
        if (key[0] == 'u') a->set.unreal_monitor = (int)v;
        else a->set.telemetry_monitor = (int)v;
    } else if (strcmp(key, "sound") == 0) {
        if (strcmp(val, "on") == 0) a->set.sound = true;
        else if (strcmp(val, "off") == 0) a->set.sound = false;
        else return false;
    } else if (strcmp(key, "scenery") == 0) {
        int wld = app_world_find(val);
        if (wld < 0 || wld == (int)APP_WORLD_FLAT) return false;
        a->set.world = (app_world_t)wld;
    } else {
        return false;
    }
    if (!settings_save(a)) {
        say(a, w, "WARN", "Cannot write %s: the setting is kept until the simulator stops", a->settings_path);
    }
    return true;
}

/** "ui help on|off|toggle" and "ui advice on|off": what every window shows of the pilot guidance. */
static bool ui_show(app_host_t *a, world_t *w, const char *what, const char *arg)
{
    bool on = strcmp(arg, "on") == 0;
    if (strcmp(what, "help") == 0) {
        if (strcmp(arg, "toggle") == 0) a->help = !a->help;
        else if (on || strcmp(arg, "off") == 0) a->help = on;
        else return false;
        return true;
    }
    if (strcmp(what, "advice") == 0 && (on || strcmp(arg, "off") == 0)) {
        a->set.advice = on;
        say(a, w, "INFO", "Alert advice card %s", on ? "on" : "off (the alerts still show; \"ui advice on\" brings it back)");
        if (!settings_save(a)) {
            say(a, w, "WARN", "Cannot write %s: the setting is kept until the simulator stops", a->settings_path);
        }
        return true;
    }
    return false;
}

bool app_host_command(app_host_t *a, world_t *w, ig_host_t *ig, const char *line, double now_s)
{
    char buf[CMD_LINE_MAX];
    char *tok[CMD_TOKENS_MAX];
    int n;
    snprintf(buf, sizeof(buf), "%s", line);
    n = scn_split(buf, tok, CMD_TOKENS_MAX);
    if (n < CMD_WORDS_NOARG) return false;
    if (strcmp(tok[TOK_VERB], "ui") == 0) {
        int p;
        if (n != CMD_WORDS_1ARG) return false;
        if (strcmp(tok[TOK_SUB], "open") != 0) return ui_show(a, w, tok[TOK_SUB], tok[CMD_ARG1]);
        p = app_page_find(tok[CMD_ARG1]);
        return (p >= 0) && app_host_open(a, w, (app_page_t)p, now_s);
    }
    if (strcmp(tok[TOK_VERB], "ig") == 0) {
        if (strcmp(tok[TOK_SUB], "start") == 0) return ig_start(a, w, ig, tok, n);
        if (strcmp(tok[TOK_SUB], "stop") == 0 && n == CMD_WORDS_NOARG) {
            if (!ig_stop(a, w, ig)) say(a, w, "INFO", "ig stop: AZOS has not started an IG (an IG started by hand is closed in its own window)");
            return true;
        }
        return false;
    }
    if (strcmp(tok[TOK_VERB], "app") == 0) {
        if (strcmp(tok[TOK_SUB], "set") == 0 && n == CMD_WORDS_2ARG) return app_set(a, w, tok[CMD_ARG1], tok[CMD_ARG2]);
        if (strcmp(tok[TOK_SUB], "quit") == 0 && n == CMD_WORDS_NOARG) {
            (void)ig_stop(a, w, ig);
            a->close_pages = true;
            if (a->by_app) {
                say(a, w, "INFO", "AZOS quits: the simulator stops");
                a->quit = true;
            } else {
                say(a, w, "INFO", "AZOS app closed; the simulator keeps running (it was not started by the AZOS app)");
            }
            return true;
        }
    }
    return false;
}

/* ---- Periodic work, status, endpoint ----------------------------------------------------------- */

/** An app simulator nobody watches (no window, no ground station, no IG) quits after APP_ORPHAN_QUIT_S. */
static void orphan_service(app_host_t *a, world_t *w, const ig_host_t *ig, double now_s)
{
    bool watched = (a->clients > 0u) || a->ig.running || ((ig != NULL) && ig->enabled && ig->connected);
    if (!a->by_app || a->quit) return;
    if (watched || (a->alone_t0 <= 0.0)) {
        a->alone_t0 = now_s;
        return;
    }
    if (now_s - a->alone_t0 >= APP_ORPHAN_QUIT_S) {
        say(a, w, "INFO", "AZOS quits: no window, ground station or IG for %.0f s (the AZOS app starts a new one)", APP_ORPHAN_QUIT_S);
        a->quit = true;
    }
}

void app_host_poll(app_host_t *a, world_t *w, ig_host_t *ig, double now_s)
{
    orphan_service(a, w, ig, now_s);
    if (now_s >= a->next_mon_t) {
        a->next_mon_t = now_s + APP_MONITOR_POLL_S;
        if (!a->no_windows) list_monitors(a);
    }
#ifdef _WIN32
    {
        /* COM's hidden window of this thread (single-threaded apartment): answered, so Windows
           never sees the simulator as not responding */
        MSG m;
        while (PeekMessageA(&m, NULL, 0, 0, PM_REMOVE)) {
            TranslateMessage(&m);
            DispatchMessageA(&m);
        }
    }
    if (a->ig.running && a->ig.handle != 0u && WaitForSingleObject((HANDLE)a->ig.handle, 0) == WAIT_OBJECT_0) {
        DWORD code = 0;
        (void)GetExitCodeProcess((HANDLE)a->ig.handle, &code);
        say(a, w, "INFO", "Unreal IG closed (PID %lu, exit code %lu)", a->ig.pid, (unsigned long)code);
        ig_forget(a);
        if (ig != NULL && ig->enabled) ig_host_disconnect(ig, w);
    }
    if (!a->no_windows && now_s >= a->next_tag_t) {
        int i;
        a->next_tag_t = now_s + APP_TAG_POLL_S;
        for (i = 0; i < APP_TAG_PENDING; i++) {
            app_tag_t *t = &a->tag[i];
            HWND h;
            if (!t->used) continue;
            if (now_s > t->deadline) {
                t->used = false;
                continue;
            }
            h = find_window(t->title);
            if (h != NULL) {
                int p = APP_PAGE_LAUNCHER;
                int mi;
                while (p < APP_PAGE_COUNT && strcmp(app_page_title((app_page_t)p), t->title) != 0) p++;
                mi = page_monitor(a, (app_page_t)p);
                (void)tag_window(h);
                if (mi >= 0) {
                    place_window(h, &a->mon[mi], p == APP_PAGE_LAUNCHER ? APP_LAUNCHER_W : 0,
                                 p == APP_PAGE_LAUNCHER ? APP_LAUNCHER_H : 0);
                }
                raise_window(h);
                t->used = false;
            }
        }
    }
#else
    (void)w;
    (void)ig;
#endif
}

size_t app_host_status_json(const app_host_t *a, char *buf, size_t size)
{
    size_t len = 0u;
    int i, n;
#define ADD(...)                                                                 \
    do {                                                                         \
        n = snprintf(buf + len, (len < size) ? size - len : 0u, __VA_ARGS__);    \
        if (n < 0 || len + (size_t)n >= size) return 0u;                         \
        len += (size_t)n;                                                        \
    } while (0)
    ADD("{\"port\":%u,\"pid\":%lu,\"by_app\":%s,\"browser\":%s,\"monitors\":[", (unsigned)a->port, a->pid,
        a->by_app ? "true" : "false", a->browser[0] ? "true" : "false");
    for (i = 0; i < a->n_mon; i++) {
        const app_monitor_t *m = &a->mon[i];
        ADD("%s{\"n\":%d,\"x\":%d,\"y\":%d,\"w\":%d,\"h\":%d,\"primary\":%s}", i ? "," : "", i + 1, m->x, m->y, m->w,
            m->h, m->primary ? "true" : "false");
    }
    ADD("],\"unreal_monitor\":%d,\"windows_monitor\":%d", app_unreal_monitor(a) + 1, app_windows_monitor(a) + 1);
    ADD(",\"settings\":{\"unreal_monitor\":%d,\"telemetry_monitor\":%d,\"sound\":%s,\"scenery\":\"%s\",\"advice\":%s}",
        a->set.unreal_monitor, a->set.telemetry_monitor, a->set.sound ? "true" : "false", app_world_name(a->set.world),
        a->set.advice ? "true" : "false");
    ADD(",\"ui\":{\"help\":%s,\"advice\":%s}", a->help ? "true" : "false", a->set.advice ? "true" : "false");
    ADD(",\"ig_proc\":{\"running\":%s,\"pid\":%lu,\"monitor\":%d,\"world\":\"%s\",\"cigi_port\":%d,\"editor\":%s}",
        a->ig.running ? "true" : "false", a->ig.pid, a->ig.monitor, a->ig.running ? app_world_name(a->ig.world) : "",
        a->ig.cigi_port, a->ig.editor ? "true" : "false");
    ADD(",\"msg\":\"");
    for (i = 0; a->msg[i] != '\0'; i++) {
        char c = a->msg[i];
        if (c == '"' || c == '\\') ADD("\\%c", c);
        else if ((unsigned char)c >= (unsigned char)' ') ADD("%c", c);
    }
    ADD("\"}");
#undef ADD
    return len;
}

int app_host_http(app_host_t *a, world_t *w, const char *method, const char *body, char *out, size_t size, double now_s)
{
    static const char k_open[] = "open ";
    if (strcmp(method, "GET") == 0) {
        (void)app_host_instance_json(a, out, size);
        return SRV_HTTP_OK;
    }
    if (strcmp(method, "POST") == 0 && body != NULL && strncmp(body, k_open, strlen(k_open)) == 0) {
        char name[APP_TITLE_MAX];
        size_t k = 0;
        const char *p = body + strlen(k_open);
        int page;
        while (*p != '\0' && *p != '\r' && *p != '\n' && *p != ' ' && k + 1u < sizeof(name)) name[k++] = *p++;
        name[k] = '\0';
        page = app_page_find(name);
        if (page < 0) {
            snprintf(out, size, "{\"error\":\"no page %.40s\"}", name);
            return SRV_HTTP_BAD_REQUEST;
        }
        (void)app_host_open(a, w, (app_page_t)page, now_s);
        snprintf(out, size, "{\"ok\":true,\"page\":\"%s\"}", app_page_name((app_page_t)page));
        return SRV_HTTP_OK;
    }
    snprintf(out, size, "{\"error\":\"GET, or POST open <page>\"}");
    return (strcmp(method, "POST") == 0) ? SRV_HTTP_BAD_REQUEST : SRV_HTTP_NOT_ALLOWED;
}

void app_host_shutdown(app_host_t *a, world_t *w, ig_host_t *ig)
{
    (void)ig_stop(a, w, ig);
    if (a->instance_path[0] != '\0') (void)remove(a->instance_path);
}
