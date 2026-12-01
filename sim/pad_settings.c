/**
 * @file pad_settings.c
 * @brief Settings of the native game controller, kept by the simulator in a text file in the NVM
 *        folder (controller.cfg): one `key=value` per line, the same keys as `pad set <key> <value>`.
 *
 *   intensity=0.70        master intensity 0..1
 *   native=1              use the native controller (0: the browser reads it)
 *   coll=stick            collective on the right stick (stick) or on R2 (r2)
 *   pedal_feel=2          pedal trigger resistance 0..8
 *   calm=0,48,64          lightbar colour without alerts
 *   select=<name>         preferred controller (empty: the first one)
 *   fx.<effect>=0|1       effect switches (pad_fx_names)
 *   out.<output>=0|1      output switches (pad_out_names)
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pad.h"

#define FX_PREFIX "fx."
#define OUT_PREFIX "out."

void pad_settings_default(pad_settings_t *s)
{
    int i;
    memset(s, 0, sizeof(*s));
    s->intensity = PAD_INTENSITY_DEFAULT;
    for (i = 0; i < PAD_FX_COUNT; i++) {
        s->fx[i] = true;
    }
    for (i = 0; i < PAD_OUT_COUNT; i++) {
        s->out[i] = true;
    }
    s->coll_mode = PAD_COLL_STICK;
    s->pedal_feel = PAD_PEDAL_FEEL_DEFAULT;
    memcpy(s->calm, pad_colours[PAD_COL_CALM], PAD_RGB);
    s->native = true;
}

static bool parse_bool(const char *v, bool *out)
{
    if (strcmp(v, "1") == 0 || strcmp(v, "on") == 0 || strcmp(v, "true") == 0) {
        *out = true;
        return true;
    }
    if (strcmp(v, "0") == 0 || strcmp(v, "off") == 0 || strcmp(v, "false") == 0) {
        *out = false;
        return true;
    }
    return false;
}

static bool parse_num(const char *v, double lo, double hi, double *out)
{
    char *end;
    double x = strtod(v, &end);
    if (end == v || *end != '\0' || !(x >= lo && x <= hi)) {
        return false;
    }
    *out = x;
    return true;
}

static int find(const char *const *names, int n, const char *key)
{
    int i;
    for (i = 0; i < n; i++) {
        if (strcmp(names[i], key) == 0) {
            return i;
        }
    }
    return -1;
}

bool pad_settings_set(pad_settings_t *s, const char *key, const char *value)
{
    double x;
    int i;
    if (strcmp(key, "intensity") == 0) {
        if (!parse_num(value, 0.0, 1.0, &x)) return false;
        s->intensity = x;
        return true;
    }
    if (strcmp(key, "native") == 0) {
        return parse_bool(value, &s->native);
    }
    if (strcmp(key, "coll") == 0) {
        i = find(pad_coll_names, PAD_COLL_COUNT, value);
        if (i < 0) return false;
        s->coll_mode = i;
        return true;
    }
    if (strcmp(key, "pedal_feel") == 0) {
        if (!parse_num(value, 0.0, PAD_TRIG_STRENGTH_MAX, &x) || x != (double)(int)x) return false;
        s->pedal_feel = (int)x;
        return true;
    }
    if (strcmp(key, "calm") == 0) {
        int c[PAD_RGB];
        char tail;
        if (sscanf(value, "%d,%d,%d%c", &c[0], &c[1], &c[PAD_RGB - 1], &tail) != PAD_RGB) return false;
        for (i = 0; i < PAD_RGB; i++) {
            if (c[i] < 0 || c[i] > UINT8_MAX) return false;
        }
        for (i = 0; i < PAD_RGB; i++) {
            s->calm[i] = (uint8_t)c[i];
        }
        return true;
    }
    if (strcmp(key, "select") == 0) {
        if (strlen(value) >= sizeof(s->select)) return false;
        snprintf(s->select, sizeof(s->select), "%s", value);
        return true;
    }
    if (strncmp(key, FX_PREFIX, strlen(FX_PREFIX)) == 0) {
        i = find(pad_fx_names, PAD_FX_COUNT, key + strlen(FX_PREFIX));
        return i >= 0 && parse_bool(value, &s->fx[i]);
    }
    if (strncmp(key, OUT_PREFIX, strlen(OUT_PREFIX)) == 0) {
        i = find(pad_out_names, PAD_OUT_COUNT, key + strlen(OUT_PREFIX));
        return i >= 0 && parse_bool(value, &s->out[i]);
    }
    return false;
}

bool pad_settings_load(pad_settings_t *s, const char *path)
{
    char line[PAD_LINE_LEN];
    FILE *f = fopen(path, "r");
    if (f == NULL) {
        return false;
    }
    while (fgets(line, sizeof(line), f) != NULL) {
        char *eq = strchr(line, '=');
        size_t n = strlen(line);
        while (n > 0u && (line[n - 1u] == '\n' || line[n - 1u] == '\r')) {
            line[--n] = '\0';
        }
        if (line[0] == '#' || eq == NULL) {
            continue;
        }
        *eq = '\0';
        (void)pad_settings_set(s, line, eq + 1); /* unknown or bad lines keep the default */
    }
    fclose(f);
    return true;
}

bool pad_settings_save(const pad_settings_t *s, const char *path)
{
    FILE *f = fopen(path, "w");
    int i;
    bool ok;
    if (f == NULL) {
        return false;
    }
    fprintf(f, "# AZOS simulator: game controller settings (pad set <key> <value>)\n");
    fprintf(f, "intensity=%.2f\nnative=%d\ncoll=%s\npedal_feel=%d\ncalm=%u,%u,%u\nselect=%s\n", s->intensity,
            s->native ? 1 : 0, pad_coll_names[s->coll_mode], s->pedal_feel, s->calm[0], s->calm[1],
            s->calm[PAD_RGB - 1], s->select);
    for (i = 0; i < PAD_FX_COUNT; i++) {
        fprintf(f, FX_PREFIX "%s=%d\n", pad_fx_names[i], s->fx[i] ? 1 : 0);
    }
    for (i = 0; i < PAD_OUT_COUNT; i++) {
        fprintf(f, OUT_PREFIX "%s=%d\n", pad_out_names[i], s->out[i] ? 1 : 0);
    }
    ok = (ferror(f) == 0);
    return (fclose(f) == 0) && ok;
}

void pad_put(char *out, size_t n, int *len, const char *fmt, ...)
{
    va_list ap;
    int k;
    if ((size_t)*len >= n) {
        return;
    }
    va_start(ap, fmt);
    k = vsnprintf(out + *len, n - (size_t)*len, fmt, ap);
    va_end(ap);
    if (k > 0) {
        *len += k;
        if ((size_t)*len >= n) {
            *len = (int)n - 1;
        }
    }
}

void pad_put_str(char *out, size_t n, int *len, const char *v)
{
    pad_put(out, n, len, "\"");
    for (; *v != '\0'; v++) {
        if (*v == '"' || *v == '\\') {
            pad_put(out, n, len, "\\%c", *v);
        } else if ((unsigned char)*v < ' ') {
            pad_put(out, n, len, " ");
        } else {
            pad_put(out, n, len, "%c", *v);
        }
    }
    pad_put(out, n, len, "\"");
}

int pad_settings_json(const pad_settings_t *s, char *out, size_t n)
{
    int len = 0;
    int i;
    if (n == 0u) {
        return 0;
    }
    out[0] = '\0';
    pad_put(out, n, &len, "{\"intensity\":%.2f,\"native\":%s,\"coll\":\"%s\",\"pedal_feel\":%d,\"calm\":[%u,%u,%u],\"select\":",
            s->intensity, s->native ? "true" : "false", pad_coll_names[s->coll_mode], s->pedal_feel, s->calm[0],
            s->calm[1], s->calm[PAD_RGB - 1]);
    pad_put_str(out, n, &len, s->select);
    pad_put(out, n, &len, ",\"fx\":{");
    for (i = 0; i < PAD_FX_COUNT; i++) {
        pad_put(out, n, &len, "%s\"%s\":%s", i ? "," : "", pad_fx_names[i], s->fx[i] ? "true" : "false");
    }
    pad_put(out, n, &len, "},\"out\":{");
    for (i = 0; i < PAD_OUT_COUNT; i++) {
        pad_put(out, n, &len, "%s\"%s\":%s", i ? "," : "", pad_out_names[i], s->out[i] ? "true" : "false");
    }
    pad_put(out, n, &len, "}}");
    return len;
}
