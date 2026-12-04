/**
 * @file gtiles.c
 * @brief Shared budget of Google Photorealistic 3D Tiles requests. See gtiles.h.
 *
 * Test equipment: not airborne software.
 */
#include "gtiles.h"

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#include <windows.h>
#else
#include <sys/stat.h>
#include <unistd.h>
#endif

static char g_path[GTILES_PATH_MAX];
static bool g_path_set = false;

/* ---- Small JSON reader ------------------------------------------------------------------------ */

typedef struct {
    const char *p;
} jp_t;

static void jp_ws(jp_t *j)
{
    while ((*j->p == ' ') || (*j->p == '\t') || (*j->p == '\n') || (*j->p == '\r')) {
        j->p++;
    }
}

/** A string into out (size n; NULL to skip it). Escapes keep the escaped character. */
static bool jp_str(jp_t *j, char *out, size_t n)
{
    size_t k = 0u;
    jp_ws(j);
    if (*j->p != '"') {
        return false;
    }
    j->p++;
    while (*j->p != '"') {
        char c = *j->p;
        if (c == '\0') {
            return false;
        }
        if (c == '\\') {
            j->p++;
            c = *j->p;
            if (c == '\0') {
                return false;
            }
            if (c == 'u') {
                int i;
                for (i = 0; i < GTILES_JSON_U_DIGITS; i++) {
                    if (j->p[1] == '\0') {
                        return false;
                    }
                    j->p++;
                }
                c = '?';
            }
        }
        if ((out != NULL) && (k + 1u < n)) {
            out[k++] = c;
        }
        j->p++;
    }
    j->p++;
    if ((out != NULL) && (n > 0u)) {
        out[k] = '\0';
    }
    return true;
}

static bool jp_num(jp_t *j, double *v)
{
    char *end;
    jp_ws(j);
    *v = strtod(j->p, &end);
    if ((end == j->p) || !isfinite(*v)) {
        return false;
    }
    j->p = end;
    return true;
}

static bool jp_word(jp_t *j, const char *w)
{
    size_t n = strlen(w);
    if (strncmp(j->p, w, n) != 0) {
        return false;
    }
    j->p += n;
    return true;
}

static bool jp_skip(jp_t *j, int depth);

/** Calls item(ctx, key, j) for each member of an object; item must read the value. */
static bool jp_object(jp_t *j, bool (*item)(void *ctx, const char *key, jp_t *j), void *ctx)
{
    jp_ws(j);
    if (*j->p != '{') {
        return false;
    }
    j->p++;
    jp_ws(j);
    if (*j->p == '}') {
        j->p++;
        return true;
    }
    for (;;) {
        char key[GTILES_PATH_MAX];
        if (!jp_str(j, key, sizeof(key))) {
            return false;
        }
        jp_ws(j);
        if (*j->p != ':') {
            return false;
        }
        j->p++;
        if (!item(ctx, key, j)) {
            return false;
        }
        jp_ws(j);
        if (*j->p == ',') {
            j->p++;
        } else if (*j->p == '}') {
            j->p++;
            return true;
        } else {
            return false;
        }
    }
}

static bool skip_item(void *ctx, const char *key, jp_t *j)
{
    (void)key;
    return jp_skip(j, *(const int *)ctx + 1);
}

static bool jp_skip(jp_t *j, int depth)
{
    double v;
    jp_ws(j);
    if (depth > GTILES_JSON_DEPTH) {
        return false;
    }
    if (*j->p == '"') {
        return jp_str(j, NULL, 0u);
    }
    if (*j->p == '{') {
        return jp_object(j, skip_item, &depth);
    }
    if (*j->p == '[') {
        j->p++;
        jp_ws(j);
        if (*j->p == ']') {
            j->p++;
            return true;
        }
        for (;;) {
            if (!jp_skip(j, depth + 1)) {
                return false;
            }
            jp_ws(j);
            if (*j->p == ',') {
                j->p++;
            } else if (*j->p == ']') {
                j->p++;
                return true;
            } else {
                return false;
            }
        }
    }
    if (jp_word(j, "true") || jp_word(j, "false") || jp_word(j, "null")) {
        return true;
    }
    return jp_num(j, &v);
}

static bool jp_end(jp_t *j)
{
    jp_ws(j);
    return *j->p == '\0';
}

/* ---- Usage in memory -------------------------------------------------------------------------- */

static bool digits(const char *s, size_t from, size_t to)
{
    size_t i;
    for (i = from; i < to; i++) {
        if ((s[i] < '0') || (s[i] > '9')) {
            return false;
        }
    }
    return true;
}

/** "YYYY-MM-DD" (day) or "YYYY-MM" (month). */
static bool valid_key(const char *k, bool day)
{
    static const char k_day[] = "YYYY-MM-DD";
    size_t year = (size_t)(strchr(k_day, '-') - k_day);
    size_t n = strlen(k);
    if (n != (day ? GTILES_DAY_CHARS : GTILES_MONTH_CHARS) || (k[year] != '-') || !digits(k, 0u, year)) {
        return false;
    }
    if (!digits(k, year + 1u, GTILES_MONTH_CHARS) || (day && ((k[GTILES_MONTH_CHARS] != '-') ||
                                                               !digits(k, GTILES_MONTH_CHARS + 1u, n)))) {
        return false;
    }
    return true;
}

/** Set (add false) or add to the entry of key, newest first, dropping the oldest beyond cap. */
static void put(gtiles_entry_t *arr, int *n, int cap, const char *key, double v, bool add)
{
    int i;
    for (i = 0; i < *n; i++) {
        if (strcmp(arr[i].key, key) == 0) {
            arr[i].n = add ? arr[i].n + v : v;
            return;
        }
    }
    for (i = 0; (i < *n) && (strcmp(arr[i].key, key) > 0); i++) {
        /* find the place */
    }
    if (i >= cap) {
        return; /* older than everything kept */
    }
    if (*n == cap) {
        (*n)--;
    }
    memmove(&arr[i + 1], &arr[i], (size_t)(*n - i) * sizeof(arr[0]));
    snprintf(arr[i].key, sizeof(arr[i].key), "%s", key);
    arr[i].n = v;
    (*n)++;
}

typedef struct {
    gtiles_usage_t *u;
    bool day;              /* reading "days" (else "months") */
    bool has_new;          /* "days" or "months" seen */
    char old_date[GTILES_KEY_MAX];
    double old_requests;
    bool has_old_date, has_old_requests;
} parse_ctx_t;

static bool entry_item(void *ctx, const char *key, jp_t *j)
{
    parse_ctx_t *c = (parse_ctx_t *)ctx;
    double v;
    if (!jp_num(j, &v)) {
        return false;
    }
    if (valid_key(key, c->day)) {
        v = (v > 0.0) ? floor(v) : 0.0;
        if (c->day) {
            put(c->u->days, &c->u->n_days, GTILES_KEEP_DAYS, key, v, false);
        } else {
            put(c->u->months, &c->u->n_months, GTILES_KEEP_MONTHS, key, v, false);
        }
    }
    return true;
}

static bool usage_item(void *ctx, const char *key, jp_t *j)
{
    parse_ctx_t *c = (parse_ctx_t *)ctx;
    int depth = 0;
    if ((strcmp(key, "days") == 0) || (strcmp(key, "months") == 0)) {
        c->day = (key[0] == 'd');
        c->has_new = true;
        return jp_object(j, entry_item, c);
    }
    if (strcmp(key, "utcDate") == 0) {
        c->has_old_date = jp_str(j, c->old_date, sizeof(c->old_date));
        return c->has_old_date;
    }
    if (strcmp(key, "requests") == 0) {
        c->has_old_requests = jp_num(j, &c->old_requests);
        return c->has_old_requests;
    }
    return jp_skip(j, depth);
}

bool gtiles_parse(const char *text, gtiles_usage_t *u)
{
    jp_t j = { text };
    parse_ctx_t c;
    memset(u, 0, sizeof(*u));
    memset(&c, 0, sizeof(c));
    c.u = u;
    if (!jp_object(&j, usage_item, &c) || !jp_end(&j)) {
        memset(u, 0, sizeof(*u));
        return false;
    }
    if (!c.has_new && c.has_old_date && c.has_old_requests && valid_key(c.old_date, true)) {
        /* the IG's first format: one day's count, which is also at least its month's */
        char month[GTILES_KEY_MAX];
        double v = (c.old_requests > 0.0) ? floor(c.old_requests) : 0.0;
        snprintf(month, sizeof(month), "%.*s", (int)GTILES_MONTH_CHARS, c.old_date);
        put(u->days, &u->n_days, GTILES_KEEP_DAYS, c.old_date, v, false);
        put(u->months, &u->n_months, GTILES_KEEP_MONTHS, month, v, false);
    }
    return true;
}

double gtiles_count(const gtiles_usage_t *u, const char *key)
{
    int i;
    for (i = 0; i < u->n_days; i++) {
        if (strcmp(u->days[i].key, key) == 0) {
            return u->days[i].n;
        }
    }
    for (i = 0; i < u->n_months; i++) {
        if (strcmp(u->months[i].key, key) == 0) {
            return u->months[i].n;
        }
    }
    return 0.0;
}

void gtiles_add(gtiles_usage_t *u, const char *day, const char *month, double delta)
{
    put(u->days, &u->n_days, GTILES_KEEP_DAYS, day, delta, true);
    put(u->months, &u->n_months, GTILES_KEEP_MONTHS, month, delta, true);
}

static void fmt_add(char *buf, size_t size, size_t *len, const char *fmt, const char *key, double v)
{
    int r;
    if (*len >= size) {
        return;
    }
    r = snprintf(buf + *len, size - *len, fmt, key, v);
    *len = (r > 0) ? *len + (size_t)r : size;
}

size_t gtiles_format(const gtiles_usage_t *u, char *buf, size_t size)
{
    size_t len = 0u;
    int i;
    int r = snprintf(buf, size, "{\"version\":%d,\"days\":{", GTILES_FORMAT_VERSION);
    len = (r > 0) ? (size_t)r : size;
    for (i = u->n_days - 1; i >= 0; i--) {
        fmt_add(buf, size, &len, (i == u->n_days - 1) ? "\"%s\":%.0f" : ",\"%s\":%.0f", u->days[i].key, u->days[i].n);
    }
    fmt_add(buf, size, &len, "%s},\"months\":{", "", 0.0);
    for (i = u->n_months - 1; i >= 0; i--) {
        fmt_add(buf, size, &len, (i == u->n_months - 1) ? "\"%s\":%.0f" : ",\"%s\":%.0f", u->months[i].key,
                u->months[i].n);
    }
    fmt_add(buf, size, &len, "%s}}\n", "", 0.0);
    if (len >= size) {
        if (size > 0u) {
            buf[0] = '\0';
        }
        return 0u;
    }
    return len;
}

/* ---- Files ------------------------------------------------------------------------------------ */

static void pause_ms(unsigned ms)
{
#ifdef _WIN32
    Sleep(ms);
#else
    struct timespec ts;
    ts.tv_sec = 0;
    ts.tv_nsec = (long)ms * GTILES_NS_PER_MS;
    (void)nanosleep(&ts, NULL);
#endif
}

static bool make_dir(const char *p)
{
#ifdef _WIN32
    return CreateDirectoryA(p, NULL) || (GetLastError() == ERROR_ALREADY_EXISTS);
#else
    return (mkdir(p, S_IRWXU) == 0) || (errno == EEXIST);
#endif
}

/** Create the folders above a file. */
static bool make_parents(const char *path)
{
    char p[GTILES_PATH_MAX];
    size_t i;
    size_t n = strlen(path);
    if (n >= sizeof(p)) {
        return false;
    }
    memcpy(p, path, n + 1u);
    for (i = 1u; i < n; i++) {
        if (((p[i] == '/') || (p[i] == '\\')) && (p[i - 1u] != ':')) {
            char c = p[i];
            p[i] = '\0';
            if (!make_dir(p)) {
                return false;
            }
            p[i] = c;
        }
    }
    return true;
}

void gtiles_set_path(const char *path)
{
    snprintf(g_path, sizeof(g_path), "%s", (path != NULL) ? path : "");
    g_path_set = (path != NULL);
}

const char *gtiles_path(void)
{
    if (!g_path_set) {
        const char *base;
        g_path[0] = '\0';
#ifdef _WIN32
        base = getenv("LOCALAPPDATA");
        if ((base != NULL) && (base[0] != '\0')) {
            snprintf(g_path, sizeof(g_path), "%s\\%s\\%s", base, GTILES_DIR_WINDOWS, GTILES_FILE_NAME);
        }
#else
        base = getenv("XDG_STATE_HOME");
        if ((base != NULL) && (base[0] == '/')) {
            snprintf(g_path, sizeof(g_path), "%s/%s/%s", base, GTILES_DIR_XDG, GTILES_FILE_NAME);
        } else {
            base = getenv("HOME");
            if ((base != NULL) && (base[0] != '\0')) {
                snprintf(g_path, sizeof(g_path), "%s/%s/%s/%s", base, GTILES_HOME_STATE, GTILES_DIR_XDG,
                         GTILES_FILE_NAME);
            }
        }
#endif
        g_path_set = true;
    }
    return g_path;
}

/** Whole file into buf; *missing when it does not exist. Retries while another program holds it. */
static bool read_text(const char *path, char *buf, size_t size, bool *missing)
{
    int t;
    *missing = false;
    for (t = 0; t < GTILES_TRIES; t++) {
        FILE *f = fopen(path, "rb");
        if (f != NULL) {
            size_t n = fread(buf, 1u, size - 1u, f);
            bool whole = (feof(f) != 0) || (n < size - 1u);
            fclose(f);
            buf[n] = '\0';
            return whole;
        }
        if (errno == ENOENT) {
            *missing = true;
            return true;
        }
        pause_ms(GTILES_RETRY_MS);
    }
    return false;
}

bool gtiles_load(const char *path, gtiles_usage_t *u)
{
    static char text[GTILES_FILE_MAX];
    bool missing;
    memset(u, 0, sizeof(*u));
    if (!read_text(path, text, sizeof(text), &missing)) {
        return false;
    }
    return missing || gtiles_parse(text, u);
}

bool gtiles_store(const char *path, const gtiles_usage_t *u)
{
    static char text[GTILES_FILE_MAX];
    char tmp[GTILES_PATH_MAX + GTILES_KEY_MAX + GTILES_KEY_MAX]; /* path "." pid GTILES_TMP_SUFFIX */
    size_t n = gtiles_format(u, text, sizeof(text));
    FILE *f;
    bool ok;
    int t;
#ifdef _WIN32
    unsigned long pid = (unsigned long)GetCurrentProcessId();
#else
    unsigned long pid = (unsigned long)getpid();
#endif
    if ((n == 0u) || !make_parents(path)) {
        return false;
    }
    snprintf(tmp, sizeof(tmp), "%s.%lu%s", path, pid, GTILES_TMP_SUFFIX);
    f = fopen(tmp, "wb");
    if (f == NULL) {
        return false;
    }
    ok = (fwrite(text, 1u, n, f) == n);
    ok = (fclose(f) == 0) && ok;
    for (t = 0; ok && (t < GTILES_TRIES); t++) {
#ifdef _WIN32
        if (MoveFileExA(tmp, path, MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH)) {
            return true;
        }
#else
        if (rename(tmp, path) == 0) {
            return true;
        }
#endif
        pause_ms(GTILES_RETRY_MS); /* the other program has the file open: try again */
    }
    (void)remove(tmp);
    return false;
}

/* ---- Caps ------------------------------------------------------------------------------------- */

static bool caps_item(void *ctx, const char *key, jp_t *j)
{
    gtiles_caps_t *c = (gtiles_caps_t *)ctx;
    bool monthly = (strcmp(key, GTILES_FIELD_MONTHLY) == 0);
    double v;
    int depth = 0;
    if (!monthly && (strcmp(key, GTILES_FIELD_DAILY) != 0)) {
        return jp_skip(j, depth); /* the key and every other field: not read */
    }
    jp_ws(j);
    if (jp_num(j, &v)) {
        if ((v >= 0.0) && (v <= GTILES_CAP_MAX) && (v == floor(v))) {
            if (monthly) {
                c->monthly = (int)v;
            } else {
                c->daily = (int)v;
            }
            return true;
        }
    } else if (!jp_skip(j, depth)) {
        return false;
    }
    snprintf(c->note, sizeof(c->note), "%s must be a whole number >= 0: %s", key,
             monthly ? "default monthly cap used" : "no daily cap");
    return true;
}

void gtiles_caps_parse(const char *text, gtiles_caps_t *c)
{
    jp_t j = { text };
    memset(c, 0, sizeof(*c));
    c->monthly = GTILES_MONTHLY_CAP_DEFAULT;
    c->daily = GTILES_NO_CAP;
    if (text == NULL) {
        return;
    }
    if (!jp_object(&j, caps_item, c) || !jp_end(&j)) {
        memset(c, 0, sizeof(*c));
        c->monthly = GTILES_MONTHLY_CAP_DEFAULT;
        c->daily = GTILES_NO_CAP;
        snprintf(c->note, sizeof(c->note), "local_config.json is not valid JSON: default caps");
    }
}

void gtiles_caps_load(const char *config_path, gtiles_caps_t *c)
{
    static char text[GTILES_FILE_MAX];
    bool missing = true;
    bool ok = (config_path != NULL) && read_text(config_path, text, sizeof(text), &missing);
    gtiles_caps_parse((ok && !missing) ? text : NULL, c);
}

/* ---- Endpoint --------------------------------------------------------------------------------- */

void gtiles_utc_keys(time_t t, char day[GTILES_KEY_MAX], char month[GTILES_KEY_MAX])
{
    struct tm g;
#ifdef _WIN32
    (void)gmtime_s(&g, &t);
#else
    (void)gmtime_r(&t, &g);
#endif
    (void)strftime(day, GTILES_KEY_MAX, "%Y-%m-%d", &g);
    (void)strftime(month, GTILES_KEY_MAX, "%Y-%m", &g);
}

static bool delta_item(void *ctx, const char *key, jp_t *j)
{
    double *d = (double *)ctx;
    int depth = 0;
    if (strcmp(key, "delta") == 0) {
        return jp_num(j, d);
    }
    return jp_skip(j, depth);
}

static int reply(char *out, size_t size, int status, const char *day, const char *month, const gtiles_usage_t *u,
                 const gtiles_caps_t *c, bool stored, const char *error)
{
    char daily[GTILES_KEY_MAX + GTILES_KEY_MAX];
    if (c->daily == GTILES_NO_CAP) {
        snprintf(daily, sizeof(daily), "null");
    } else {
        snprintf(daily, sizeof(daily), "%d", c->daily);
    }
    snprintf(out, size,
             "{\"utcDay\":\"%s\",\"utcMonth\":\"%s\",\"day\":%.0f,\"month\":%.0f,\"dailyCap\":%s,\"monthlyCap\":%d,"
             "\"capNote\":\"%s\",\"stored\":%s,\"error\":\"%s\"}",
             day, month, gtiles_count(u, day), gtiles_count(u, month), daily, c->monthly, c->note,
             stored ? "true" : "false", error);
    return status;
}

int gtiles_http(const char *method, const char *body, const char *config_path, time_t now, char *out, size_t size)
{
    gtiles_caps_t caps;
    gtiles_usage_t u;
    char day[GTILES_KEY_MAX], month[GTILES_KEY_MAX];
    const char *path = gtiles_path();
    bool post = (strcmp(method, "POST") == 0);
    double delta = 0.0;
    gtiles_caps_load(config_path, &caps);
    gtiles_utc_keys(now, day, month);
    memset(&u, 0, sizeof(u));
    if (!post && (strcmp(method, "GET") != 0)) {
        return reply(out, size, GTILES_HTTP_NOT_ALLOWED, day, month, &u, &caps, false, "GET or POST only");
    }
    if (post) {
        jp_t j = { (body != NULL) ? body : "" };
        if (!jp_object(&j, delta_item, &delta) || !jp_end(&j) || (delta < 0.0) || (delta > GTILES_DELTA_MAX) ||
            (delta != floor(delta))) {
            return reply(out, size, GTILES_HTTP_BAD_REQUEST, day, month, &u, &caps, false,
                         "the body must be {\\\"delta\\\": n}, n a whole number of requests");
        }
    }
    if (path[0] == '\0') {
        return reply(out, size, GTILES_HTTP_UNAVAILABLE, day, month, &u, &caps, false,
                     "no folder for the usage file (LOCALAPPDATA, XDG_STATE_HOME or HOME not set)");
    }
    if (!gtiles_load(path, &u)) {
        return reply(out, size, GTILES_HTTP_UNAVAILABLE, day, month, &u, &caps, false,
                     "the usage file cannot be read or is not valid: fix or delete it");
    }
    if (post && (delta > 0.0)) {
        gtiles_add(&u, day, month, delta);
        if (!gtiles_store(path, &u)) {
            return reply(out, size, GTILES_HTTP_UNAVAILABLE, day, month, &u, &caps, false,
                         "the usage file cannot be written");
        }
    }
    return reply(out, size, GTILES_HTTP_OK, day, month, &u, &caps, true, "");
}
