/**
 * @file scenario.c
 * @brief Scenario files. See scenario.h.
 */
#include <ctype.h>
#include <dirent.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "scenario.h"

static scenario_t g_lib[SCN_MAX];
static int g_n;

static const char *const k_order[] = { "Normal", "Emergencies", "Systems", "Electrical", "Backup", "Weather", "Training" };

/** Separator of the two times of a window (`at 20..90`). */
static const char k_window[] = "..";

int scn_split(char *line, char **tok, int max)
{
    int n = 0;
    char *p = line;
    while (*p != '\0' && n < max) {
        while (*p != '\0' && isspace((unsigned char)*p)) *p++ = '\0';
        if (*p == '\0') break;
        tok[n++] = p;
        while (*p != '\0' && !isspace((unsigned char)*p)) p++;
    }
    return n;
}

/** True when s starts with prefix. */
static bool starts(const char *s, const char *prefix)
{
    return strncmp(s, prefix, strlen(prefix)) == 0;
}

static bool number(const char *s, double *v)
{
    char *end;
    *v = strtod(s, &end);
    return end != s && *end == '\0' && isfinite(*v);
}

bool scn_parse_start(char **tok, int n, heli_start_t *s)
{
    int i;
    memset(s, 0, sizeof(*s));
    if (n < 1) return false;
    if (strcmp(tok[0], "ground") == 0) {
        s->rotor = false;
    } else if (strcmp(tok[0], "ground_run") == 0) {
        s->rotor = true;
    } else if (strcmp(tok[0], "air") == 0) {
        s->height = SCN_AIR_HEIGHT_M;
        s->rotor = true;
    } else {
        return false;
    }
    for (i = 1; i < n; i++) {
        char key[SCN_KEY_TEXT];
        const char *eq = strchr(tok[i], '=');
        double v;
        size_t k;
        if (eq == NULL) return false;
        k = (size_t)(eq - tok[i]);
        if (k == 0u || k >= sizeof(key) || !number(eq + 1, &v)) return false;
        memcpy(key, tok[i], k);
        key[k] = '\0';
        if (strcmp(key, "n") == 0 && fabs(v) <= SCN_POS_MAX_M) s->n = v;
        else if (strcmp(key, "e") == 0 && fabs(v) <= SCN_POS_MAX_M) s->e = v;
        else if (strcmp(key, "hdg") == 0) s->hdg_deg = fmod(fmod(v, SCN_TURN_DEG) + SCN_TURN_DEG, SCN_TURN_DEG);
        else if (strcmp(key, "height") == 0 && v >= SCN_HEIGHT_MIN_M && v <= SCN_HEIGHT_MAX_M && strcmp(tok[0], "air") == 0) s->height = v;
        else if (strcmp(key, "speed") == 0 && v >= 0.0 && v <= SCN_SPEED_MAX_MPS && strcmp(tok[0], "air") == 0) s->speed = v;
        else if (strcmp(key, "vs") == 0 && fabs(v) <= SCN_VS_MAX_MPS && strcmp(tok[0], "air") == 0) s->vs = v;
        else return false;
    }
    return true;
}

/** "15" or "20..90" (seconds after the release). */
static bool parse_time(const char *s, double *t, double *t2)
{
    char a[SCN_TIME_TEXT];
    const char *dots = strstr(s, k_window);
    if (dots == NULL) {
        if (!number(s, t) || *t < 0.0 || *t > SCN_TIME_MAX_S) return false;
        *t2 = *t;
        return true;
    }
    if ((size_t)(dots - s) >= sizeof(a)) return false;
    memcpy(a, s, (size_t)(dots - s));
    a[dots - s] = '\0';
    return number(a, t) && number(dots + strlen(k_window), t2) && *t >= 0.0 && *t2 > *t && *t2 <= SCN_TIME_MAX_S;
}

static void copy_rest(char *dst, size_t size, char **tok, int from, int n)
{
    int i;
    dst[0] = '\0';
    for (i = from; i < n; i++) {
        if (strlen(dst) + strlen(tok[i]) + SCN_JOIN_EXTRA > size) break;
        if (i > from) strcat(dst, " ");
        strcat(dst, tok[i]);
    }
}

bool scn_parse(const char *text, const char *id, scenario_t *s, char *err, size_t errlen)
{
    char line[SCN_LINE_TEXT];
    const char *p = text;
    int ln = 0;
    bool have_start = false;
    memset(s, 0, sizeof(*s));
    snprintf(s->id, sizeof(s->id), "%s", id);
    snprintf(s->name, sizeof(s->name), "%s", id);
    snprintf(s->category, sizeof(s->category), "Training");
    s->order = SCN_ORDER_DEFAULT;
    while (*p != '\0') {
        const char *nl = strchr(p, '\n');
        size_t len = (nl != NULL) ? (size_t)(nl - p) : strlen(p);
        char *tok[SCN_TOKENS];
        char *hash;
        int n;
        ln++;
        if (len >= sizeof(line)) {
            snprintf(err, errlen, "line %d: too long", ln);
            return false;
        }
        memcpy(line, p, len);
        line[len] = '\0';
        p += len + ((nl != NULL) ? 1u : 0u);
        hash = strchr(line, '#');
        if (hash != NULL) *hash = '\0';
        if (starts(line, "name ") || starts(line, "desc ") || starts(line, "category ")) {
            char *v = strchr(line, ' ') + 1;
            size_t L = strlen(v);
            while (L > 0u && isspace((unsigned char)v[L - 1u])) v[--L] = '\0';
            while (*v == ' ') v++;
            if (line[0] == 'n') {
                snprintf(s->name, sizeof(s->name), "%s", v);
            } else if (line[0] == 'c') {
                snprintf(s->category, sizeof(s->category), "%s", v);
            } else {
                size_t have = strlen(s->desc);
                if (have > 0u && have + 1u < sizeof(s->desc)) strcat(s->desc, " ");
                strncat(s->desc, v, sizeof(s->desc) - strlen(s->desc) - 1u);
            }
            continue;
        }
        n = scn_split(line, tok, SCN_TOKENS);
        if (n == 0) continue;
        if (strcmp(tok[0], "order") == 0) {
            double v;
            if (n != SCN_ORDER_WORDS || !number(tok[1], &v) || v < 0.0 || v > SCN_ORDER_MAX) {
                snprintf(err, errlen, "line %d: bad order", ln);
                return false;
            }
            s->order = (int)v;
        } else if (strcmp(tok[0], "start") == 0) {
            if (have_start || !scn_parse_start(tok + 1, n - 1, &s->start)) {
                snprintf(err, errlen, "line %d: bad or second start", ln);
                return false;
            }
            have_start = true;
        } else if (strcmp(tok[0], "at") == 0) {
            scn_event_t *e;
            if (n < SCN_AT_WORDS_MIN || s->n_ev >= SCN_LINES) {
                snprintf(err, errlen, "line %d: bad at line or too many events", ln);
                return false;
            }
            e = &s->ev[s->n_ev];
            if (!parse_time(tok[1], &e->t, &e->t2)) {
                snprintf(err, errlen, "line %d: bad time %s", ln, tok[1]);
                return false;
            }
            copy_rest(e->cmd, sizeof(e->cmd), tok, SCN_AT_COMMAND, n);
            s->n_ev++;
        } else if (strcmp(tok[0], "env") == 0 || strcmp(tok[0], "geo") == 0 || strcmp(tok[0], "obs") == 0) {
            /* the weather, the place and the obstacles: set before the start, in the order written */
            if (s->n_env >= SCN_LINES) {
                snprintf(err, errlen, "line %d: too many env, geo and obs lines", ln);
                return false;
            }
            copy_rest(s->env[s->n_env++], SCN_CMD, tok, 0, n);
        } else if (strcmp(tok[0], "check") == 0) {
            if (s->n_checks >= OBS_CHECKS_MAX || !sim_obstacles_check_parse(tok + 1, n - 1, &s->checks[s->n_checks])) {
                snprintf(err, errlen, "line %d: bad check or too many checks", ln);
                return false;
            }
            s->n_checks++;
        } else if (strcmp(tok[0], "scn") == 0) {
            snprintf(err, errlen, "line %d: %s is not allowed in a scenario", ln, tok[0]);
            return false;
        } else {
            scn_event_t *e;
            if (s->n_ev >= SCN_LINES) {
                snprintf(err, errlen, "line %d: too many events", ln);
                return false;
            }
            e = &s->ev[s->n_ev++];
            e->t = e->t2 = 0.0;
            copy_rest(e->cmd, sizeof(e->cmd), tok, 0, n);
        }
    }
    if (!have_start) {
        snprintf(err, errlen, "no start line");
        return false;
    }
    return true;
}

static int category_rank(const char *c)
{
    int i;
    for (i = 0; i < (int)(sizeof(k_order) / sizeof(k_order[0])); i++) {
        if (strcmp(c, k_order[i]) == 0) return i;
    }
    return SCN_RANK_OTHER;
}

static int compare(const void *a, const void *b)
{
    const scenario_t *x = (const scenario_t *)a;
    const scenario_t *y = (const scenario_t *)b;
    int d = category_rank(x->category) - category_rank(y->category);
    if (d == 0) d = x->order - y->order;
    return (d != 0) ? d : strcmp(x->id, y->id);
}

int scn_load_dir(const char *dir)
{
    DIR *d = opendir(dir);
    struct dirent *de;
    static char text[SCN_FILE_MAX];
    g_n = 0;
    if (d == NULL) {
        return 0;
    }
    while ((de = readdir(d)) != NULL && g_n < SCN_MAX) {
        const char *name = de->d_name;
        size_t L = strlen(name);
        const size_t ext = strlen(SCN_EXT);
        char path[SCN_PATH_TEXT], id[SCN_ID_TEXT], err[SCN_ERR_TEXT];
        FILE *f;
        size_t got;
        if (L <= ext || strcmp(name + L - ext, SCN_EXT) != 0 || L - ext >= sizeof(id)) continue;
        memcpy(id, name, L - ext);
        id[L - ext] = '\0';
        snprintf(path, sizeof(path), "%s/%s", dir, name);
        f = fopen(path, "rb");
        if (f == NULL) continue;
        got = fread(text, 1, sizeof(text) - 1u, f);
        fclose(f);
        text[got] = '\0';
        for (L = 0; L < got; L++) {
            if (text[L] == '\r') text[L] = ' ';
        }
        if (scn_parse(text, id, &g_lib[g_n], err, sizeof(err))) {
            g_n++;
        } else {
            fprintf(stderr, "scenario %s: %s\n", path, err);
        }
    }
    closedir(d);
    qsort(g_lib, (size_t)g_n, sizeof(g_lib[0]), compare);
    return g_n;
}

int scn_count(void)
{
    return g_n;
}

const scenario_t *scn_get(int i)
{
    return (i >= 0 && i < g_n) ? &g_lib[i] : NULL;
}

const scenario_t *scn_find(const char *id)
{
    int i;
    for (i = 0; i < g_n; i++) {
        if (strcmp(g_lib[i].id, id) == 0) return &g_lib[i];
    }
    return NULL;
}
