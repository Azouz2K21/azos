/**
 * @file test_app.c
 * @brief Unit tests of the AZOS desktop app host (sim/app_host.c) and of the simulator's
 *        automatic port (sim/server.c): pages, settings file, monitor choice, the IG's and the
 *        browser's command lines, the commands (with a fake process launcher: no program is
 *        started, no window touched), the instance file and the app endpoint.
 *        The simulator is test equipment: no requirement IDs.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#include <direct.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

#include "app_host.h"
#include "server.h"
#include "server_params.h"
#include "ut.h"

#define TMP_DIR "ut_app_tmp"
#define TMP_ROOT TMP_DIR "/groundstation"
#define TMP_NVM TMP_DIR "/nvm"
#define TMP_PKG TMP_DIR "/pkg"

/* the user's three monitors, listed out of order as Windows may list them */
static const app_monitor_t k_mons[3] = {
    { 671, -1440, 2560, 1440, false, 3 },
    { 0, 0, 1920, 1080, true, 1 },
    { 1920, 0, 1920, 1080, false, 2 },
};

static void make_dir(const char *p)
{
#ifdef _WIN32
    (void)_mkdir(p);
#else
    (void)mkdir(p, 0755);
#endif
}

static void remove_dir(const char *p)
{
#ifdef _WIN32
    (void)_rmdir(p);
#else
    (void)rmdir(p);
#endif
}

/* The test folders are left empty by the cases; remove them. */
static void clean_up(void)
{
    (void)remove(TMP_ROOT "/app_settings.json");
    (void)remove(TMP_DIR "/sitl_instance.json");
    (void)remove(TMP_PKG "/Windows/AzosIG.exe");
    remove_dir(TMP_PKG "/Windows");
    remove_dir(TMP_PKG);
    remove_dir(TMP_ROOT);
    remove_dir(TMP_DIR);
}

static bool read_file(const char *path, char *buf, size_t n)
{
    FILE *f = fopen(path, "rb");
    size_t got;
    if (f == NULL) return false;
    got = fread(buf, 1u, n - 1u, f);
    buf[got] = '\0';
    fclose(f);
    return true;
}

/* ---- fake launcher -------------------------------------------------------------------------- */

typedef struct {
    int calls;
    char last[APP_CMDLINE_MAX];
    bool fail;
} fake_t;

static bool fake_launch(void *ctx, const char *cmdline, uintptr_t *handle, unsigned long *pid)
{
    fake_t *f = (fake_t *)ctx;
    f->calls++;
    snprintf(f->last, sizeof(f->last), "%s", cmdline);
    if (handle != NULL) *handle = 0u;
    if (pid != NULL) *pid = 4242u;
    return !f->fail;
}

static void host_for_test(app_host_t *a, fake_t *f, bool by_app)
{
    make_dir(TMP_DIR);
    make_dir(TMP_ROOT);
    (void)remove(TMP_ROOT "/app_settings.json");
    app_host_init(a, TMP_ROOT, TMP_NVM, by_app);
    memset(f, 0, sizeof(*f));
    a->launch = fake_launch;
    a->launch_ctx = f;
    a->no_windows = true;
    snprintf(a->browser, sizeof(a->browser), "%s", "C:\\fake\\msedge.exe");
    memcpy(a->mon, k_mons, sizeof(k_mons));
    a->n_mon = 3;
    app_monitor_sort(a->mon, a->n_mon);
    a->next_mon_t = 1e9; /* keep the test's monitors */
}

/* ---- cases ------------------------------------------------------------------------------------ */

static void t_pages(void)
{
    UT_EQ(app_page_find("launcher"), APP_PAGE_LAUNCHER);
    UT_EQ(app_page_find("telemetry"), APP_PAGE_TELEMETRY);
    UT_EQ(app_page_find("groundstation"), APP_PAGE_GROUNDSTATION);
    UT_EQ(app_page_find("mission"), APP_PAGE_MISSION);
    UT_EQ(app_page_find("scenarios"), APP_PAGE_SCENARIOS);
    UT_EQ(app_page_find("Telemetry"), -1);
    UT_EQ(app_page_find(""), -1);
    UT_ASSERT(strcmp(app_page_path(APP_PAGE_TELEMETRY), "/telemetry.html?app=1") == 0);
    UT_ASSERT(strcmp(app_page_path(APP_PAGE_LAUNCHER), "/launcher.html?app=1") == 0);
    UT_ASSERT(strcmp(app_page_path(APP_PAGE_GROUNDSTATION), "/?app=1") == 0);
    UT_ASSERT(strstr(app_page_path(APP_PAGE_MISSION), "view=off") != NULL);
    /* the window titles are the pages' titles: the host finds an open window by it */
    UT_ASSERT(strcmp(app_page_title(APP_PAGE_LAUNCHER), "AZOS") == 0);
    UT_ASSERT(strcmp(app_page_title(APP_PAGE_TELEMETRY), "AZOS Telemetry") == 0);
    UT_EQ(app_world_find("cesium"), APP_WORLD_CESIUM);
    UT_EQ(app_world_find("google"), APP_WORLD_GOOGLE);
    UT_EQ(app_world_find("mars"), -1);
}

static void t_settings(void)
{
    app_settings_t s, r;
    char text[256];
    app_settings_default(&s);
    UT_EQ(s.world, APP_WORLD_CESIUM); /* free scenery unless the user opts in to Google */
    UT_ASSERT(s.sound);
    UT_ASSERT(s.advice); /* the advice card of the newest alert is shown unless it was turned off */
    UT_EQ(s.unreal_monitor, 0);
    s.advice = false;
    s.unreal_monitor = 3;
    s.telemetry_monitor = 2;
    s.sound = false;
    s.world = APP_WORLD_GOOGLE;
    UT_ASSERT(app_settings_format(&s, text, sizeof(text)) > 0u);
    app_settings_default(&r);
    app_settings_parse(text, &r);
    UT_EQ(r.unreal_monitor, 3);
    UT_EQ(r.telemetry_monitor, 2);
    UT_ASSERT(!r.sound);
    UT_ASSERT(!r.advice);
    UT_EQ(r.world, APP_WORLD_GOOGLE);
    /* a settings file written before the advice setting: the card is on */
    app_settings_default(&r);
    app_settings_parse("{\"unreal_monitor\":1,\"telemetry_monitor\":2,\"sound\":true,\"scenery\":\"cesium\"}", &r);
    UT_ASSERT(r.advice);
    /* bad fields keep the defaults; spaces and other keys are fine */
    app_settings_default(&r);
    app_settings_parse("{ \"unreal_monitor\" : 99, \"other\": 1, \"scenery\" : \"flat\", \"sound\": maybe }", &r);
    UT_EQ(r.unreal_monitor, 0);
    UT_EQ(r.world, APP_WORLD_CESIUM);
    UT_ASSERT(r.sound);
    UT_EQ(app_settings_format(&s, text, 8u), 0u); /* does not fit */
}

static void t_monitors(void)
{
    app_monitor_t m[3];
    memcpy(m, k_mons, sizeof(m));
    app_monitor_sort(m, 3);
    UT_EQ(m[0].device, 1);
    UT_EQ(m[1].x, 1920);
    UT_EQ(m[2].w, 2560);
    UT_EQ(app_monitor_pick(m, 3, 2, -1), 1);   /* monitor 2 */
    UT_EQ(app_monitor_pick(m, 3, 0, -1), 0);   /* choose for Unreal: the primary */
    UT_EQ(app_monitor_pick(m, 3, 9, -1), 0);   /* unknown number: as 0 */
    UT_EQ(app_monitor_pick(m, 3, 0, 0), 1);    /* choose for telemetry: not Unreal's */
    UT_EQ(app_monitor_pick(m, 3, 0, 1), 0);
    UT_EQ(app_monitor_pick(m, 1, 0, 0), 0);    /* one monitor: shared */
    UT_EQ(app_monitor_pick(m, 0, 1, -1), -1);
}

static void t_ig_cmdline(void)
{
    char b[APP_CMDLINE_MAX];
    app_monitor_t r = { 1920, 0, 1920, 1080, false, 2 };
    UT_ASSERT(app_ig_cmdline(b, sizeof(b), "D:\\AzosIG\\package\\Windows\\AzosIG.exe", "", "D:\\AzosIG\\package\\user",
                             "C:\\repo\\groundstation\\local_config.json", 2, &r, APP_WORLD_CESIUM, 47102, false) > 0u);
    UT_ASSERT(strncmp(b, "\"D:\\AzosIG\\package\\Windows\\AzosIG.exe\" -AzosConfig=", strlen("\"D:\\AzosIG\\package\\Windows\\AzosIG.exe\" -AzosConfig=")) == 0);
    UT_ASSERT(strstr(b, " -AzosMonitor=2 ") != NULL);
    UT_ASSERT(strstr(b, " -WinX=1920 -WinY=0 -ResX=1920 -ResY=1080 ") != NULL);
    UT_ASSERT(strstr(b, " -AzosWorld=cesium ") != NULL);
    UT_ASSERT(strstr(b, " -CigiPort=47102") != NULL);
    UT_ASSERT(strstr(b, " -nosound") != NULL);
    UT_ASSERT(strstr(b, " -userdir=\"D:\\AzosIG\\package\\user\"") != NULL);
    UT_ASSERT(strstr(b, " -game") == NULL);
    UT_ASSERT(strstr(b, "-log") == NULL); /* no console window */
    /* the editor's game mode, with sound, no user folder */
    UT_ASSERT(app_ig_cmdline(b, sizeof(b), "E:\\UE\\UnrealEditor.exe", "C:\\repo\\AzosIG.uproject", "", "cfg.json", 1, &r,
                             APP_WORLD_GOOGLE, 47100, true) > 0u);
    UT_ASSERT(strstr(b, "\"E:\\UE\\UnrealEditor.exe\" \"C:\\repo\\AzosIG.uproject\" -game -AzosConfig=\"cfg.json\"") == b);
    UT_ASSERT(strstr(b, "-nosound") == NULL);
    UT_ASSERT(strstr(b, "-userdir") == NULL);
    UT_ASSERT(strstr(b, "-AzosWorld=google") != NULL);
    UT_EQ(app_ig_cmdline(b, 16u, "x.exe", "", "", "c", 1, &r, APP_WORLD_CESIUM, 1, true), 0u);
}

static void t_browser_cmdline(void)
{
    char b[APP_CMDLINE_MAX];
    app_monitor_t r = { 0, 0, 1920, 1080, true, 1 };
    UT_ASSERT(app_browser_cmdline(b, sizeof(b), "C:\\e\\msedge.exe", "http://localhost:8143/launcher.html", "C:\\p", &r,
                                  820, 860) > 0u);
    UT_ASSERT(strstr(b, "\"C:\\e\\msedge.exe\" --app=http://localhost:8143/launcher.html --user-data-dir=\"C:\\p\"") == b);
    UT_ASSERT(strstr(b, "--window-position=550,110 --window-size=820,860") != NULL); /* centred */
    UT_ASSERT(strstr(b, "--start-maximized") == NULL);
    r.x = 1920;
    UT_ASSERT(app_browser_cmdline(b, sizeof(b), "e.exe", "http://localhost:8143/telemetry.html", "p", &r, 0, 0) > 0u);
    UT_ASSERT(strstr(b, "--window-position=1920,0 --window-size=1920,1080 --start-maximized") != NULL);
}

static void t_commands(void)
{
    static app_host_t a;
    fake_t f;
    char text[512];
    host_for_test(&a, &f, true);
    UT_ASSERT(app_host_is_command("ui open telemetry"));
    UT_ASSERT(app_host_is_command("app quit"));
    UT_ASSERT(app_host_is_command("ig start 2"));
    UT_ASSERT(app_host_is_command("ig stop"));
    UT_ASSERT(!app_host_is_command("ig connect 127.0.0.1:47100"));
    UT_ASSERT(!app_host_is_command("ig view chase"));
    UT_ASSERT(!app_host_is_command("sim pause"));

    /* settings: kept in the file next to local_config.json */
    UT_ASSERT(app_host_command(&a, NULL, NULL, "app set unreal_monitor 3", 0.0));
    UT_ASSERT(app_host_command(&a, NULL, NULL, "app set telemetry_monitor 2", 0.0));
    UT_ASSERT(app_host_command(&a, NULL, NULL, "app set sound off", 0.0));
    UT_ASSERT(app_host_command(&a, NULL, NULL, "app set scenery google", 0.0));
    UT_ASSERT(!app_host_command(&a, NULL, NULL, "app set scenery flat", 0.0));
    UT_ASSERT(!app_host_command(&a, NULL, NULL, "app set unreal_monitor 99", 0.0));
    UT_ASSERT(!app_host_command(&a, NULL, NULL, "app set volume 3", 0.0));
    UT_ASSERT(read_file(TMP_ROOT "/app_settings.json", text, sizeof(text)));
    UT_ASSERT(strstr(text, "\"unreal_monitor\":3") != NULL);
    UT_ASSERT(strstr(text, "\"scenery\":\"google\"") != NULL);
    UT_EQ(app_unreal_monitor(&a), 2);
    UT_EQ(app_windows_monitor(&a), 1);
    UT_ASSERT(app_host_command(&a, NULL, NULL, "app set scenery cesium", 0.0));

    /* ui help: shown in every window, not kept; ui advice: kept in the settings; both in the status */
    {
        static char st[APP_JSON_MAX];
        static app_host_t again;
        UT_ASSERT(app_host_is_command("ui help toggle"));
        UT_ASSERT(app_host_is_command("ui advice off"));
        UT_ASSERT(!a.help && a.set.advice);
        UT_ASSERT(app_host_status_json(&a, st, sizeof(st)) > 0u);
        UT_ASSERT(strstr(st, "\"ui\":{\"help\":false,\"advice\":true}") != NULL);
        UT_ASSERT(app_host_command(&a, NULL, NULL, "ui help on", 0.0));
        UT_ASSERT(a.help);
        UT_ASSERT(app_host_command(&a, NULL, NULL, "ui help toggle", 0.0));
        UT_ASSERT(!a.help);
        UT_ASSERT(app_host_command(&a, NULL, NULL, "ui help toggle", 0.0));
        UT_ASSERT(a.help);
        UT_ASSERT(app_host_command(&a, NULL, NULL, "ui advice off", 0.0));
        UT_ASSERT(!a.set.advice);
        UT_ASSERT(app_host_status_json(&a, st, sizeof(st)) > 0u);
        UT_ASSERT(strstr(st, "\"ui\":{\"help\":true,\"advice\":false}") != NULL);
        UT_ASSERT(strstr(st, "\"scenery\":\"cesium\",\"advice\":false}") != NULL);
        UT_ASSERT(read_file(TMP_ROOT "/app_settings.json", text, sizeof(text)));
        UT_ASSERT(strstr(text, "\"advice\":false") != NULL);
        /* the next start reads the setting back; the help card starts hidden */
        app_host_init(&again, TMP_ROOT, TMP_NVM, true);
        UT_ASSERT(!again.set.advice);
        UT_ASSERT(!again.help);
    }
    UT_ASSERT(app_host_command(&a, NULL, NULL, "ui help off", 0.0));
    UT_ASSERT(app_host_command(&a, NULL, NULL, "ui advice on", 0.0));
    UT_ASSERT(!a.help && a.set.advice);
    UT_ASSERT(!app_host_command(&a, NULL, NULL, "ui help maybe", 0.0));
    UT_ASSERT(!app_host_command(&a, NULL, NULL, "ui advice toggle", 0.0));
    UT_ASSERT(!app_host_command(&a, NULL, NULL, "ui advice", 0.0));
    UT_ASSERT(!app_host_command(&a, NULL, NULL, "ui notes on", 0.0));

    /* ui open: an app window on the telemetry monitor (maximised), the launcher centred on the primary */
    a.port = 8143u;
    UT_ASSERT(app_host_command(&a, NULL, NULL, "ui open telemetry", 0.0));
    UT_EQ(f.calls, 1);
#ifdef _WIN32
    UT_ASSERT(strstr(f.last, "--app=http://localhost:8143/telemetry.html?app=1") != NULL);
    UT_ASSERT(strstr(f.last, "--window-position=1920,0 --window-size=1920,1080 --start-maximized") != NULL);
    /* asked again before the window is up: no second window; once the wait is over, a new one */
    UT_ASSERT(app_host_command(&a, NULL, NULL, "ui open telemetry", 1.0));
    UT_EQ(f.calls, 1);
    UT_ASSERT(app_host_command(&a, NULL, NULL, "ui open telemetry", APP_TAG_TIMEOUT_S + 1.0));
    UT_EQ(f.calls, 2);
    UT_ASSERT(app_host_command(&a, NULL, NULL, "ui open launcher", 0.0));
    UT_ASSERT(strstr(f.last, "--app=http://localhost:8143/launcher.html?app=1") != NULL);
    UT_ASSERT(strstr(f.last, "--window-size=820,860") != NULL);
    UT_ASSERT(strstr(f.last, "--window-position=550,110") != NULL);
#else
    UT_ASSERT(strstr(f.last, "http://localhost:8143/telemetry.html") != NULL);
#endif
    UT_ASSERT(!app_host_command(&a, NULL, NULL, "ui open cockpit", 0.0));
    UT_ASSERT(!app_host_command(&a, NULL, NULL, "ui close telemetry", 0.0));
    /* the status object */
    {
        static char st[APP_JSON_MAX];
        UT_ASSERT(app_host_status_json(&a, st, sizeof(st)) > 0u);
        UT_ASSERT(strstr(st, "\"port\":8143") != NULL);
        UT_ASSERT(strstr(st, "{\"n\":2,\"x\":1920,\"y\":0,\"w\":1920,\"h\":1080,\"primary\":false}") != NULL);
        UT_ASSERT(strstr(st, "\"unreal_monitor\":3,\"windows_monitor\":2") != NULL);
        UT_EQ(app_host_status_json(&a, st, 32u), 0u);
    }
    /* app quit: the pages are told, the simulator started by the app stops */
    UT_ASSERT(app_host_command(&a, NULL, NULL, "app quit", 0.0));
    UT_ASSERT(a.quit);
    UT_ASSERT(a.close_pages);
    host_for_test(&a, &f, false);
    UT_ASSERT(app_host_command(&a, NULL, NULL, "app quit", 0.0));
    UT_ASSERT(!a.quit); /* started by hand: keeps running */
    UT_ASSERT(a.close_pages);
    (void)remove(TMP_ROOT "/app_settings.json");
}

static void t_ig_process(void)
{
    static app_host_t a;
    fake_t f;
    host_for_test(&a, &f, true);
    UT_ASSERT(!app_host_command(&a, NULL, NULL, "ig start x", 0.0));
    UT_ASSERT(!app_host_command(&a, NULL, NULL, "ig start 2 47102 9", 0.0));
    UT_ASSERT(!app_host_command(&a, NULL, NULL, "ig start 2 70000", 0.0));
    UT_ASSERT(!app_host_command(&a, NULL, NULL, "ig stop now", 0.0));
#ifdef _WIN32
    {
        FILE *exe;
        make_dir(TMP_PKG);
        make_dir(TMP_PKG "/Windows");
        exe = fopen(TMP_PKG "/Windows/AzosIG.exe", "wb");
        UT_ASSERT(exe != NULL);
        if (exe != NULL) fclose(exe);
        UT_ASSERT(_putenv("AZOS_IG_PACKAGE=" TMP_PKG) == 0);
    }
    UT_ASSERT(app_host_command(&a, NULL, NULL, "ig start 2 47102", 0.0));
    UT_EQ(f.calls, 1);
    UT_ASSERT(a.ig.running);
    UT_EQ(a.ig.pid, 4242);
    UT_EQ(a.ig.monitor, 2);
    UT_EQ(a.ig.cigi_port, 47102);
    UT_ASSERT(!a.ig.editor);
    UT_ASSERT(strstr(f.last, "AzosIG.exe\" -AzosConfig=") != NULL);
    UT_ASSERT(strstr(f.last, "-AzosMonitor=2 -windowed -WinX=1920 -WinY=0 -ResX=1920 -ResY=1080 -AzosWorld=cesium -CigiPort=47102") != NULL);
    /* never a second IG */
    UT_ASSERT(app_host_command(&a, NULL, NULL, "ig start", 0.0));
    UT_EQ(f.calls, 1);
    /* the launcher moves off the IG's monitor */
    a.port = 8143u;
    UT_ASSERT(app_host_command(&a, NULL, NULL, "ig stop", 0.0));
    UT_ASSERT(!a.ig.running);
    UT_ASSERT(app_host_command(&a, NULL, NULL, "ig start 1", 0.0));
    UT_EQ(f.calls, 2);
    UT_ASSERT(app_host_command(&a, NULL, NULL, "ui open launcher", 0.0));
    UT_ASSERT(strstr(f.last, "--window-position=2470,110") != NULL);
    /* a failed start keeps no process */
    UT_ASSERT(app_host_command(&a, NULL, NULL, "ig stop", 0.0));
    f.fail = true;
    UT_ASSERT(app_host_command(&a, NULL, NULL, "ig start", 0.0));
    UT_ASSERT(!a.ig.running);
    f.fail = false;
    /* app quit stops the IG it started */
    UT_ASSERT(app_host_command(&a, NULL, NULL, "ig start", 0.0));
    UT_ASSERT(a.ig.running);
    UT_ASSERT(app_host_command(&a, NULL, NULL, "app quit", 0.0));
    UT_ASSERT(!a.ig.running);
    (void)_putenv("AZOS_IG_PACKAGE=");
    (void)remove(TMP_PKG "/Windows/AzosIG.exe");
#else
    UT_ASSERT(app_host_command(&a, NULL, NULL, "ig start", 0.0)); /* not on this system: said, not started */
    UT_EQ(f.calls, 0);
    UT_ASSERT(!a.ig.running);
#endif
}

static void t_orphan(void)
{
    static app_host_t a;
    fake_t f;
    const double q = APP_ORPHAN_QUIT_S;
    host_for_test(&a, &f, true);
    a.clients = 1u;
    app_host_poll(&a, NULL, NULL, 10.0); /* last seen watched */
    a.clients = 0u;
    app_host_poll(&a, NULL, NULL, 11.0);
    app_host_poll(&a, NULL, NULL, 9.0 + q);
    UT_ASSERT(!a.quit);
    a.clients = 1u; /* a window again: the count starts over */
    app_host_poll(&a, NULL, NULL, 9.5 + q);
    a.clients = 0u;
    app_host_poll(&a, NULL, NULL, 9.0 + 2.0 * q);
    UT_ASSERT(!a.quit);
    app_host_poll(&a, NULL, NULL, 10.0 + 2.0 * q);
    UT_ASSERT(a.quit);
    UT_ASSERT(strstr(a.msg, "no window, ground station or IG") != NULL);
    /* a simulator started by hand never quits by itself */
    host_for_test(&a, &f, false);
    app_host_poll(&a, NULL, NULL, 10.0);
    app_host_poll(&a, NULL, NULL, 10.0 + 10.0 * q);
    UT_ASSERT(!a.quit);
}

static void t_instance_and_endpoint(void)
{
    static app_host_t a;
    fake_t f;
    char text[512], out[SRV_APP_REPLY_MAX];
    host_for_test(&a, &f, true);
    app_host_listening(&a, 8145u);
    UT_ASSERT(read_file(TMP_DIR "/sitl_instance.json", text, sizeof(text)));
    UT_ASSERT(strstr(text, "\"app\":\"azos_sitl\"") != NULL);
    UT_ASSERT(strstr(text, "\"port\":8145") != NULL);
    UT_ASSERT(strstr(text, "\"by_app\":true") != NULL);
    {
        /* the instance file: this simulator's own is not another one; nor is a process of
           another program that has the number (PID 4 is Windows' System, 1 is init) */
        unsigned long pid = 0u;
        unsigned port = 0u;
        FILE *fo;
        UT_ASSERT(app_instance_parse(text, &pid, &port));
        UT_EQ(pid, a.pid);
        UT_EQ(port, 8145u);
        UT_ASSERT(!app_instance_parse("{\"app\":\"other\",\"pid\":7,\"port\":8090}", &pid, &port));
        UT_ASSERT(!app_instance_parse("{\"app\":\"azos_sitl\",\"pid\":7}", &pid, &port));
        UT_ASSERT(!app_instance_parse("{\"app\":\"azos_sitl\",\"pid\":7,\"port\":0}", &pid, &port));
        UT_ASSERT(!app_instance_parse("{\"app\":\"azos_sitl\",\"pid\":\"x\",\"port\":8090}", &pid, &port));
        UT_ASSERT(!app_instance_parse("", &pid, &port));
        UT_ASSERT(!app_host_other_instance(&a, &pid, &port));
#ifdef _WIN32
        static const char k_other[] = "{\"app\":\"azos_sitl\",\"pid\":4,\"port\":8090}";
#else
        static const char k_other[] = "{\"app\":\"azos_sitl\",\"pid\":1,\"port\":8090}";
#endif
        fo = fopen(TMP_DIR "/sitl_instance.json", "wb");
        UT_ASSERT(fo != NULL);
        fputs(k_other, fo);
        fclose(fo);
        UT_ASSERT(!app_host_other_instance(&a, &pid, &port));
        app_host_listening(&a, 8145u);
    }
    UT_EQ(app_host_http(&a, NULL, "GET", "", out, sizeof(out), 0.0), SRV_HTTP_OK);
    UT_ASSERT(strcmp(out, text) == 0);
    UT_EQ(app_host_http(&a, NULL, "POST", "open launcher", out, sizeof(out), 0.0), SRV_HTTP_OK);
    UT_EQ(f.calls, 1);
    UT_EQ(app_host_http(&a, NULL, "POST", "open nothing", out, sizeof(out), 0.0), SRV_HTTP_BAD_REQUEST);
    UT_EQ(app_host_http(&a, NULL, "POST", "quit", out, sizeof(out), 0.0), SRV_HTTP_BAD_REQUEST);
    UT_EQ(app_host_http(&a, NULL, "DELETE", "", out, sizeof(out), 0.0), SRV_HTTP_NOT_ALLOWED);
    UT_EQ(f.calls, 1);
    app_host_shutdown(&a, NULL, NULL);
    UT_ASSERT(!read_file(TMP_DIR "/sitl_instance.json", text, sizeof(text)));
}

static void release_port(uintptr_t s)
{
#ifdef _WIN32
    closesocket((SOCKET)s);
#else
    close((int)s);
#endif
}

/** Whether nothing holds port on any address (a wildcard bind of either family that excludes
    others works), as the simulator's own test; an unavailable family counts as free. */
static bool port_free(uint16_t port)
{
    static const int k_fam[2] = { AF_INET, AF_INET6 };
    int i, one = 1;
    for (i = 0; i < 2; i++) {
        struct sockaddr_in a4;
        struct sockaddr_in6 a6;
        int r;
#ifdef _WIN32
        SOCKET s = socket(k_fam[i], SOCK_STREAM, 0);
        if (s == INVALID_SOCKET) continue;
        setsockopt(s, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, (const char *)&one, sizeof(one));
#else
        int s = socket(k_fam[i], SOCK_STREAM, 0);
        if (s < 0) continue;
        setsockopt(s, SOL_SOCKET, SO_REUSEADDR, (const char *)&one, sizeof(one));
#endif
        memset(&a4, 0, sizeof(a4));
        memset(&a6, 0, sizeof(a6));
        a4.sin_family = AF_INET;
        a4.sin_port = htons(port);
        a4.sin_addr.s_addr = htonl(INADDR_ANY);
        a6.sin6_family = AF_INET6;
        a6.sin6_port = htons(port);
        a6.sin6_addr = in6addr_any;
        r = (k_fam[i] == AF_INET) ? bind(s, (struct sockaddr *)&a4, sizeof(a4)) : bind(s, (struct sockaddr *)&a6, sizeof(a6));
        release_port((uintptr_t)s);
        if (r != 0) return false;
    }
    return true;
}

/** Hold a loopback port the way another program would: returns its socket and the port. The
    port and the 8 above it are free (fixed ports below the ephemeral range: other programs'
    outgoing connections do not take them). */
static uintptr_t hold_port(uint16_t *port)
{
    struct sockaddr_in a;
#ifdef _WIN32
    SOCKET s;
#else
    int s;
#endif
    uint16_t p, k;
    for (p = 18143u; p < 18143u + 64u * 16u; p = (uint16_t)(p + 16u)) {
        for (k = 0; k < 9u && port_free((uint16_t)(p + k)); k++) {
        }
        if (k == 9u) break;
    }
    s = socket(AF_INET, SOCK_STREAM, 0);
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    a.sin_port = htons(p);
    UT_ASSERT(bind(s, (struct sockaddr *)&a, sizeof(a)) == 0);
    UT_ASSERT(listen(s, 1) == 0);
    *port = p;
    return (uintptr_t)s;
}

/** Hold port the way a program that does not exclude others would (no exclusive use), on the
    wildcard address or the loopback of IPv4 or IPv6; false when that cannot be done here. */
static bool hold_other(int family, bool loopback, uint16_t port, uintptr_t *sock)
{
#ifdef _WIN32
    SOCKET s = socket(family, SOCK_STREAM, 0);
    if (s == INVALID_SOCKET) return false;
#else
    int s = socket(family, SOCK_STREAM, 0);
    if (s < 0) return false;
#endif
    if (family == AF_INET) {
        struct sockaddr_in a;
        memset(&a, 0, sizeof(a));
        a.sin_family = AF_INET;
        a.sin_port = htons(port);
        a.sin_addr.s_addr = htonl(loopback ? INADDR_LOOPBACK : INADDR_ANY);
        if (bind(s, (struct sockaddr *)&a, sizeof(a)) != 0 || listen(s, 1) != 0) {
            release_port((uintptr_t)s);
            return false;
        }
    } else {
        struct sockaddr_in6 a;
        memset(&a, 0, sizeof(a));
        a.sin6_family = AF_INET6;
        a.sin6_port = htons(port);
        a.sin6_addr = loopback ? in6addr_loopback : in6addr_any;
        if (bind(s, (struct sockaddr *)&a, sizeof(a)) != 0 || listen(s, 1) != 0) {
            release_port((uintptr_t)s);
            return false;
        }
    }
    *sock = (uintptr_t)s;
    return true;
}

static void t_port_search(void)
{
    static const struct {
        int family;
        bool loopback;
    } k_holders[] = { { AF_INET, false }, { AF_INET6, true }, { AF_INET6, false } };
    uint16_t held = 0, chosen = 0, other;
    uintptr_t s, h;
    size_t i;
#ifdef _WIN32
    WSADATA wd;
    UT_ASSERT(WSAStartup(MAKEWORD(2, 2), &wd) == 0);
#endif
    s = hold_port(&held);
    /* the port given is in use: an error */
    UT_EQ(server_open(held, TMP_DIR), -1);
    /* no port given: the next free one */
    UT_EQ(server_open_search(held, 8, TMP_DIR, &chosen), 0);
    UT_ASSERT(chosen > held && chosen < held + 8);
    server_close();
    /* only the busy port to try: an error */
    UT_EQ(server_open_search(held, 1, TMP_DIR, &chosen), -1);
    release_port(s);
    /* a program on 0.0.0.0, [::1] or [::] of the port, which the simulator could bind beside
       (localhost may reach it instead): the port is in use */
    other = (uint16_t)(held + 1u);
    for (i = 0; i < sizeof(k_holders) / sizeof(k_holders[0]); i++) {
        if (!hold_other(k_holders[i].family, k_holders[i].loopback, other, &h)) continue; /* no IPv6 here */
        UT_EQ(server_open_search(other, 1, TMP_DIR, &chosen), -1);
        UT_EQ(server_open_search(other, 4, TMP_DIR, &chosen), 0);
        UT_ASSERT(chosen != other);
        server_close();
        release_port(h);
    }
#ifdef _WIN32
    WSACleanup();
#endif
}

void suite_app(void);
void suite_app(void)
{
    static const ut_case_t cases[] = {
        { "pages and worlds", t_pages },
        { "settings file round trip", t_settings },
        { "monitor numbers and choice", t_monitors },
        { "IG command line", t_ig_cmdline },
        { "app window command line", t_browser_cmdline },
        { "ui open, ui help, ui advice, app set, app quit", t_commands },
        { "IG started and stopped by its process", t_ig_process },
        { "an app simulator nobody watches quits", t_orphan },
        { "instance file and app endpoint", t_instance_and_endpoint },
        { "automatic port", t_port_search },
    };
    (void)ut_run("AZOS app host", cases, UT_COUNT(cases));
    clean_up();
}
