/**
 * @file terrain_job.c
 * @brief The terrain-building job of the simulator (see terrain_job.h): starts
 *        tools/build_terrain.py --route without a window, reads its progress from its log file.
 */
#include "terrain_job.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#include <windows.h>
#else
#include <signal.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

/** The interpreter started when AZOS_PYTHON does not name one. */
#ifdef _WIN32
#define TJ_PYTHON TJ_PYTHON_WIN
#else
#define TJ_PYTHON TJ_PYTHON_POSIX
#endif

/** Tags of the lines the tool writes (tools/build_terrain.py --progress). */
static const char k_progress[] = "PROGRESS ";
static const char k_done[] = "DONE ";
static const char k_failed[] = "FAILED ";

void terrain_job_init(terrain_job_t *j)
{
    memset(j, 0, sizeof(*j));
}

/** The value of an environment variable, or the default. */
static const char *env_or(const char *name, const char *dflt)
{
    const char *v = getenv(name);
    return (v != NULL && v[0] != '\0') ? v : dflt;
}

size_t terrain_job_cmdline(char *buf, size_t size, const char *www_root, const char *out_dir, const char *route,
                           const char *log)
{
    char tool[TJ_PATH_LEN];
    const char *t = getenv(TJ_ENV_TOOL);
    int n;
    if (t != NULL && t[0] != '\0') {
        n = snprintf(tool, sizeof(tool), "%s", t);
    } else if (www_root != NULL && www_root[0] != '\0') {
        n = snprintf(tool, sizeof(tool), "%s/../%s", www_root, TJ_TOOL);
    } else {
        n = snprintf(tool, sizeof(tool), "%s", TJ_TOOL);
    }
    if (n <= 0 || (size_t)n >= sizeof(tool)) return 0u;
    n = snprintf(buf, size, "\"%s\" \"%s\" --route=%s --out \"%s\" --progress --log \"%s\"", env_or(TJ_ENV_PYTHON, TJ_PYTHON),
                 tool, route, out_dir, log);
    return (n > 0 && (size_t)n < size) ? (size_t)n : 0u;
}

/** Start a command without a window and without the simulator's handles; the process in *handle. */
static bool spawn(const char *cmd, uintptr_t *handle)
{
#ifdef _WIN32
    STARTUPINFOA si;
    PROCESS_INFORMATION pi;
    static char buf[TJ_CMD_LEN];
    memset(&si, 0, sizeof(si));
    si.cb = sizeof(si);
    snprintf(buf, sizeof(buf), "%s", cmd);
    if (!CreateProcessA(NULL, buf, NULL, NULL, FALSE, CREATE_NO_WINDOW, NULL, NULL, &si, &pi)) return false;
    CloseHandle(pi.hThread);
    *handle = (uintptr_t)pi.hProcess;
    return true;
#else
    pid_t pid = fork();
    if (pid < 0) return false;
    if (pid == 0) {
        execl("/bin/sh", "sh", "-c", cmd, (char *)NULL);
        _exit(TJ_EXIT_NO_EXEC);
    }
    *handle = (uintptr_t)pid;
    return true;
#endif
}

/** Whether the process has ended; its exit status in *code. */
static bool ended(uintptr_t handle, int *code)
{
#ifdef _WIN32
    DWORD c = 0u;
    if (WaitForSingleObject((HANDLE)handle, 0u) != WAIT_OBJECT_0) return false;
    (void)GetExitCodeProcess((HANDLE)handle, &c);
    CloseHandle((HANDLE)handle);
    *code = (int)c;
    return true;
#else
    int st = 0;
    if (waitpid((pid_t)handle, &st, WNOHANG) == 0) return false;
    *code = WIFEXITED(st) ? WEXITSTATUS(st) : TJ_EXIT_NO_EXEC;
    return true;
#endif
}

bool terrain_job_start(terrain_job_t *j, const char *www_root, const char *out_dir, const char *route, double lat,
                       double lon)
{
    FILE *f;
    if (j->state == TJ_RUNNING) return false;
    j->done = 0;
    j->total = 0;
    j->pos = 0;
    j->line_n = 0u;
    j->saw_done = false;
    j->lat = lat;
    j->lon = lon;
    j->state = TJ_FAILED;
    if (out_dir == NULL || out_dir[0] == '\0') {
        snprintf(j->text, sizeof(j->text), "no terrain folder is set (azos_sitl --terrain <folder>)");
        return false;
    }
    if (snprintf(j->log, sizeof(j->log), "%s/%s", out_dir, TJ_LOG_NAME) >= (int)sizeof(j->log) ||
        terrain_job_cmdline(j->cmd, sizeof(j->cmd), www_root, out_dir, route, j->log) == 0u) {
        snprintf(j->text, sizeof(j->text), "the route is too long for one command");
        return false;
    }
    /* an old log must not be read as this job's: the tool starts it empty, and so do we when we can */
    f = fopen(j->log, "wb");
    if (f != NULL) fclose(f);
    if (!spawn(j->cmd, &j->handle)) {
        snprintf(j->text, sizeof(j->text), "cannot start %s (Python 3 on the PATH?)", env_or(TJ_ENV_PYTHON, TJ_PYTHON));
        return false;
    }
    j->runs++;
    j->state = TJ_RUNNING;
    snprintf(j->text, sizeof(j->text), "starting");
    return true;
}

void terrain_job_line(terrain_job_t *j, const char *s)
{
    if (strncmp(s, k_progress, sizeof(k_progress) - 1u) == 0) {
        int d = 0, t = 0, used = 0;
        if (sscanf(s + sizeof(k_progress) - 1u, "%d %d %n", &d, &t, &used) >= TJ_PROGRESS_FIELDS && d >= 0 && t >= d) {
            j->done = d;
            j->total = t;
            snprintf(j->text, sizeof(j->text), "%s", s + sizeof(k_progress) - 1u + (size_t)used);
        }
    } else if (strncmp(s, k_done, sizeof(k_done) - 1u) == 0) {
        j->saw_done = true;
        snprintf(j->text, sizeof(j->text), "%s", s + sizeof(k_done) - 1u);
    } else if (strncmp(s, k_failed, sizeof(k_failed) - 1u) == 0) {
        snprintf(j->text, sizeof(j->text), "%s", s + sizeof(k_failed) - 1u);
    } else {
        /* the tool's own messages for a person: not ours */
    }
}

/** Read what the tool has added to its log. */
static void read_log(terrain_job_t *j)
{
    FILE *f = fopen(j->log, "rb");
    int c;
    if (f == NULL) return;
    if (fseek(f, j->pos, SEEK_SET) == 0) {
        while ((c = fgetc(f)) != EOF) {
            j->pos++;
            if (c == '\n' || c == '\r') {
                j->line[j->line_n] = '\0';
                if (j->line_n > 0u) terrain_job_line(j, j->line);
                j->line_n = 0u;
            } else if (j->line_n + 1u < sizeof(j->line)) {
                j->line[j->line_n++] = (char)c;
            } else {
                /* an overlong line: its end is dropped */
            }
        }
    }
    fclose(f);
}

bool terrain_job_poll(terrain_job_t *j)
{
    int code = 0;
    if (j->state != TJ_RUNNING) return false;
    read_log(j);
    if (!ended(j->handle, &code)) return false;
    read_log(j); /* what it wrote last */
    j->handle = 0u;
    if (code == 0 && j->saw_done) {
        j->state = TJ_DONE;
        return true;
    }
    j->state = TJ_FAILED;
    if (code == TJ_EXIT_NO_PYTHON || code == TJ_EXIT_NO_EXEC) {
        snprintf(j->text, sizeof(j->text), "cannot run %s (Python 3 on the PATH?)", env_or(TJ_ENV_PYTHON, TJ_PYTHON));
    } else if (j->text[0] == '\0' || strcmp(j->text, "starting") == 0) {
        snprintf(j->text, sizeof(j->text), "the terrain tool stopped (exit status %d)", code);
    } else {
        /* the tool said why */
    }
    return false;
}

void terrain_job_cancel(terrain_job_t *j)
{
    if (j->state != TJ_RUNNING) return;
#ifdef _WIN32
    (void)TerminateProcess((HANDLE)j->handle, 1u);
    CloseHandle((HANDLE)j->handle);
#else
    (void)kill((pid_t)j->handle, SIGTERM);
    (void)waitpid((pid_t)j->handle, NULL, 0);
#endif
    j->handle = 0u;
    j->state = TJ_FAILED;
    snprintf(j->text, sizeof(j->text), "stopped");
}

size_t terrain_job_json(const terrain_job_t *j, char *out, size_t size)
{
    static const char *const k_state[] = { "idle", "running", "done", "failed" };
    char text[TJ_TEXT_LEN];
    size_t i, n = 0u;
    int r;
    /* the text is the tool's: keep what a JSON string can hold as it is */
    for (i = 0u; j->text[i] != '\0' && n + 1u < sizeof(text); i++) {
        char c = j->text[i];
        text[n++] = (c == '"' || c == '\\' || (unsigned char)c < (unsigned char)' ') ? ' ' : c;
    }
    text[n] = '\0';
    r = snprintf(out, size, "{\"state\":\"%s\",\"done\":%d,\"total\":%d,\"text\":\"%s\",\"runs\":%u}", k_state[j->state],
                 j->done, j->total, text, (unsigned)j->runs);
    return (r > 0) ? (size_t)r : 0u;
}
