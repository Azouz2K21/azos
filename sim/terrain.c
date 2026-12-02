/**
 * @file terrain.c
 * @brief Terrain height grid with bilinear lookup. See terrain.h.
 */
#include <math.h>
#include <dirent.h>
#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "terrain.h"

/** Bytes of a little-endian word, lowest first. */
enum { BYTE0 = 0, BYTE1, BYTE2, BYTE3 };

void terrain_init(terrain_t *t)
{
    memset(t, 0, sizeof(*t));
}

void terrain_free(terrain_t *t)
{
    double corr = t->corr;
    bool on = t->corr_on;
    free(t->h);
    terrain_init(t);
    t->corr = corr; /* the image generator's correction outlives a grid change (world_step slews it) */
    t->corr_on = on;
}

bool terrain_active(const terrain_t *t)
{
    return (t != NULL) && (t->loaded || t->corr_on);
}

static void min_max(terrain_t *t)
{
    size_t i, n = (size_t)t->nx * (size_t)t->ny;
    t->h_min = TERRAIN_H_SENTINEL;
    t->h_max = -TERRAIN_H_SENTINEL;
    for (i = 0; i < n; i++) {
        double v = (double)t->h[i] + t->offset;
        if (v < t->h_min) t->h_min = v;
        if (v > t->h_max) t->h_max = v;
    }
}

static bool size_ok(int nx, int ny, double spacing)
{
    return nx >= TERRAIN_MIN_POINTS && ny >= TERRAIN_MIN_POINTS && nx <= TERRAIN_MAX_POINTS &&
           ny <= TERRAIN_MAX_POINTS && isfinite(spacing) && spacing >= TERRAIN_MIN_SPACING_M &&
           spacing <= TERRAIN_MAX_SPACING_M;
}

bool terrain_set(terrain_t *t, int nx, int ny, double spacing, double n0, double e0, const float *h)
{
    size_t n, i;
    float *copy;
    if (!size_ok(nx, ny, spacing) || h == NULL || !isfinite(n0) || !isfinite(e0)) return false;
    n = (size_t)nx * (size_t)ny;
    copy = (float *)malloc(n * sizeof(float));
    if (copy == NULL) return false;
    for (i = 0; i < n; i++) {
        copy[i] = isfinite(h[i]) ? h[i] : 0.0f;
    }
    terrain_free(t);
    t->h = copy;
    t->nx = nx;
    t->ny = ny;
    t->spacing = spacing;
    t->n0 = n0;
    t->e0 = e0;
    t->loaded = true;
    min_max(t);
    return true;
}

static double rd_f64(const unsigned char *p)
{
    uint64_t u = 0;
    double d;
    int i;
    for (i = TERRAIN_F64_SIZE - 1; i >= 0; i--) u = (u << CHAR_BIT) | p[i];
    memcpy(&d, &u, sizeof(d));
    return d;
}

static uint32_t rd_u32(const unsigned char *p)
{
    return (uint32_t)p[BYTE0] | ((uint32_t)p[BYTE1] << (BYTE1 * CHAR_BIT)) |
           ((uint32_t)p[BYTE2] << (BYTE2 * CHAR_BIT)) | ((uint32_t)p[BYTE3] << (BYTE3 * CHAR_BIT));
}

bool terrain_load(terrain_t *t, const char *path, double origin_elev, char *err, size_t err_size)
{
    unsigned char hdr[TERRAIN_HEADER];
    unsigned char *raw = NULL;
    float *h = NULL;
    FILE *f;
    double lat = 0.0, lon = 0.0, elev = 0.0, spacing = 0.0, n0 = 0.0, e0 = 0.0;
    uint32_t nx = 0u, ny = 0u;
    size_t n = 0u, i;
    const char *why = NULL;

    f = fopen(path, "rb");
    if (f == NULL) {
        snprintf(err, err_size, "cannot open %s", path);
        return false;
    }
    if (fread(hdr, 1, sizeof(hdr), f) != sizeof(hdr) || memcmp(hdr, TERRAIN_MAGIC, TERRAIN_MAGIC_LEN) != 0) {
        why = "not a terrain grid (no AZOSTER1 header)";
    } else {
        lat = rd_f64(hdr + TERRAIN_OFS_LAT);
        lon = rd_f64(hdr + TERRAIN_OFS_LON);
        elev = rd_f64(hdr + TERRAIN_OFS_ELEV);
        spacing = rd_f64(hdr + TERRAIN_OFS_SPACING);
        n0 = rd_f64(hdr + TERRAIN_OFS_N0);
        e0 = rd_f64(hdr + TERRAIN_OFS_E0);
        nx = rd_u32(hdr + TERRAIN_OFS_NX);
        ny = rd_u32(hdr + TERRAIN_OFS_NY);
        if (!(fabs(lat) <= TERRAIN_FILE_LAT_MAX) || !(fabs(lon) <= TERRAIN_FILE_LON_MAX) || !isfinite(elev) ||
            !isfinite(n0) || !isfinite(e0) ||
            nx > (uint32_t)TERRAIN_MAX_POINTS || ny > (uint32_t)TERRAIN_MAX_POINTS ||
            !size_ok((int)nx, (int)ny, spacing)) {
            why = "bad terrain header";
        }
    }
    if (why == NULL) {
        n = (size_t)nx * (size_t)ny;
        raw = (unsigned char *)malloc(n * TERRAIN_H_SIZE);
        h = (float *)malloc(n * sizeof(float));
        if (raw == NULL || h == NULL) {
            why = "out of memory";
        } else if (fread(raw, TERRAIN_H_SIZE, n, f) != n) {
            why = "terrain grid truncated";
        } else {
            for (i = 0; i < n; i++) {
                uint32_t u = rd_u32(raw + TERRAIN_H_SIZE * i);
                float v;
                memcpy(&v, &u, sizeof(v));
                h[i] = isfinite(v) ? v : 0.0f;
            }
        }
    }
    fclose(f);
    free(raw);
    if (why != NULL) {
        free(h);
        snprintf(err, err_size, "%s: %s", path, why);
        return false;
    }
    terrain_free(t);
    t->h = h;
    t->nx = (int)nx;
    t->ny = (int)ny;
    t->lat = lat;
    t->lon = lon;
    t->elev = elev;
    t->offset = elev - origin_elev;
    t->spacing = spacing;
    t->n0 = n0;
    t->e0 = e0;
    t->loaded = true;
    snprintf(t->path, sizeof(t->path), "%s", path);
    min_max(t);
    return true;
}

terrain_find_t terrain_find(const char *dir, double lat, double lon, char *path, size_t path_size, int *skipped)
{
    DIR *d;
    struct dirent *de;
    terrain_find_t res = TERRAIN_NONE;
    const size_t ext = strlen(TERRAIN_EXT);
    if (skipped != NULL) *skipped = 0;
    if (dir == NULL || dir[0] == '\0') return TERRAIN_NO_FOLDER;
    d = opendir(dir);
    if (d == NULL) return TERRAIN_NO_FOLDER;
    while (res != TERRAIN_FOUND && (de = readdir(d)) != NULL) {
        size_t L = strlen(de->d_name);
        unsigned char hdr[TERRAIN_HEADER];
        char p[TERRAIN_FIND_PATH_LEN];
        FILE *f;
        if (L <= ext || strcmp(de->d_name + L - ext, TERRAIN_EXT) != 0) continue;
        snprintf(p, sizeof(p), "%s/%s", dir, de->d_name);
        f = fopen(p, "rb");
        if (f == NULL) {
            if (skipped != NULL) (*skipped)++;
            continue;
        }
        if (fread(hdr, 1, sizeof(hdr), f) != sizeof(hdr) || memcmp(hdr, TERRAIN_MAGIC, TERRAIN_MAGIC_LEN) != 0) {
            if (skipped != NULL) (*skipped)++; /* not a grid, or truncated: the caller reports it */
        } else if (fabs(rd_f64(hdr + TERRAIN_OFS_LAT) - lat) < TERRAIN_ORIGIN_TOL_DEG &&
                   fabs(rd_f64(hdr + TERRAIN_OFS_LON) - lon) < TERRAIN_ORIGIN_TOL_DEG) {
            snprintf(path, path_size, "%s", p);
            res = TERRAIN_FOUND;
        }
        fclose(f);
    }
    closedir(d);
    return res;
}

bool terrain_inside(const terrain_t *t, double n, double e)
{
    double x, y;
    if (t == NULL || !t->loaded) return false;
    x = (e - t->e0) / t->spacing;
    y = (n - t->n0) / t->spacing;
    return x >= 0.0 && y >= 0.0 && x <= (double)(t->nx - 1) && y <= (double)(t->ny - 1);
}

/** Cell index and fraction along one axis, clamped to the grid; *inside: not clamped. */
static int axis(double x, int n, double *frac, bool *inside)
{
    int i;
    *inside = true;
    if (!(x > 0.0)) {
        *inside = false;
        *frac = 0.0;
        return 0;
    }
    if (x >= (double)(n - 1)) {
        *inside = false;
        *frac = 1.0;
        return n - TERRAIN_CELL_POINTS; /* the last cell */
    }
    i = (int)x;
    if (i > n - TERRAIN_CELL_POINTS) i = n - TERRAIN_CELL_POINTS;
    *frac = x - (double)i;
    return i;
}

double terrain_sample(const terrain_t *t, double n, double e, double *dh_dn, double *dh_de)
{
    double fx, fy, h00, h10, h01, h11;
    bool in_x, in_y;
    int i, j;
    const float *r0, *r1;
    if (dh_dn != NULL) *dh_dn = 0.0;
    if (dh_de != NULL) *dh_de = 0.0;
    if (t == NULL) return 0.0;
    if (!t->loaded) return t->corr;
    i = axis((e - t->e0) / t->spacing, t->nx, &fx, &in_x);
    j = axis((n - t->n0) / t->spacing, t->ny, &fy, &in_y);
    r0 = t->h + (size_t)j * (size_t)t->nx;
    r1 = r0 + t->nx;
    h00 = (double)r0[i];
    h10 = (double)r0[i + 1];
    h01 = (double)r1[i];
    h11 = (double)r1[i + 1];
    if (dh_de != NULL && in_x) *dh_de = ((1.0 - fy) * (h10 - h00) + fy * (h11 - h01)) / t->spacing;
    if (dh_dn != NULL && in_y) *dh_dn = ((1.0 - fx) * (h01 - h00) + fx * (h11 - h10)) / t->spacing;
    return (1.0 - fy) * ((1.0 - fx) * h00 + fx * h10) + fy * ((1.0 - fx) * h01 + fx * h11) + t->offset + t->corr;
}

double terrain_height_raw(const terrain_t *t, double n, double e)
{
    return (t == NULL) ? 0.0 : terrain_sample(t, n, e, NULL, NULL) - t->corr;
}

double terrain_height(const terrain_t *t, double n, double e)
{
    return terrain_sample(t, n, e, NULL, NULL);
}
