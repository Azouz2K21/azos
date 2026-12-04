/**
 * @file terrain.c
 * @brief Terrain height grids with bilinear lookup. See terrain.h.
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

/** A grid file as read: its origin and its grid (offset not yet set). */
typedef struct {
    double lat, lon, elev;
    terrain_patch_t g;
} grid_file_t;

void terrain_init(terrain_t *t)
{
    memset(t, 0, sizeof(*t));
}

void terrain_free(terrain_t *t)
{
    double corr = t->corr;
    bool on = t->corr_on;
    int k;
    for (k = 0; k < t->n_patch; k++) {
        free(t->patch[k].h);
    }
    free(t->patch);
    free(t->h);
    terrain_init(t);
    t->corr = corr; /* the image generator's correction outlives a grid change (world_step slews it) */
    t->corr_on = on;
}

bool terrain_active(const terrain_t *t)
{
    return (t != NULL) && (t->loaded || t->corr_on);
}

/** The first grid seen as a patch. */
static terrain_patch_t first_grid(const terrain_t *t)
{
    terrain_patch_t g;
    g.offset = t->offset;
    g.spacing = t->spacing;
    g.n0 = t->n0;
    g.e0 = t->e0;
    g.nx = t->nx;
    g.ny = t->ny;
    g.h = t->h;
    return g;
}

/** Widen [*lo, *hi] to the heights of a grid (with its offset). */
static void grid_min_max(const terrain_patch_t *g, double *lo, double *hi)
{
    size_t i, n = (size_t)g->nx * (size_t)g->ny;
    for (i = 0; i < n; i++) {
        double v = (double)g->h[i] + g->offset;
        if (v < *lo) *lo = v;
        if (v > *hi) *hi = v;
    }
}

static void min_max(terrain_t *t)
{
    terrain_patch_t g = first_grid(t);
    t->h_min = TERRAIN_H_SENTINEL;
    t->h_max = -TERRAIN_H_SENTINEL;
    grid_min_max(&g, &t->h_min, &t->h_max);
}

static bool size_ok(int nx, int ny, double spacing)
{
    return nx >= TERRAIN_MIN_POINTS && ny >= TERRAIN_MIN_POINTS && nx <= TERRAIN_MAX_POINTS &&
           ny <= TERRAIN_MAX_POINTS && isfinite(spacing) && spacing >= TERRAIN_MIN_SPACING_M &&
           spacing <= TERRAIN_MAX_SPACING_M;
}

/** Heights copied, non-finite ones as 0; NULL when out of memory. */
static float *copy_heights(const float *h, size_t n)
{
    size_t i;
    float *copy = (float *)malloc(n * sizeof(float));
    if (copy == NULL) return NULL;
    for (i = 0; i < n; i++) {
        copy[i] = isfinite(h[i]) ? h[i] : 0.0f;
    }
    return copy;
}

bool terrain_set(terrain_t *t, int nx, int ny, double spacing, double n0, double e0, const float *h)
{
    float *copy;
    if (!size_ok(nx, ny, spacing) || h == NULL || !isfinite(n0) || !isfinite(e0)) return false;
    copy = copy_heights(h, (size_t)nx * (size_t)ny);
    if (copy == NULL) return false;
    terrain_free(t);
    t->h = copy;
    t->nx = nx;
    t->ny = ny;
    t->spacing = spacing;
    t->n0 = n0;
    t->e0 = e0;
    t->loaded = true;
    t->points = (size_t)nx * (size_t)ny;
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

/** Read a grid file; false (err filled, nothing allocated) when it cannot be read or is no grid. */
static bool read_grid(const char *path, grid_file_t *out, char *err, size_t err_size)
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
    out->lat = lat;
    out->lon = lon;
    out->elev = elev;
    out->g.offset = 0.0;
    out->g.spacing = spacing;
    out->g.n0 = n0;
    out->g.e0 = e0;
    out->g.nx = (int)nx;
    out->g.ny = (int)ny;
    out->g.h = h;
    return true;
}

bool terrain_load(terrain_t *t, const char *path, double origin_elev, char *err, size_t err_size)
{
    grid_file_t g;
    if (!read_grid(path, &g, err, err_size)) return false;
    terrain_free(t);
    t->h = g.g.h;
    t->nx = g.g.nx;
    t->ny = g.g.ny;
    t->lat = g.lat;
    t->lon = g.lon;
    t->elev = g.elev;
    t->offset = g.elev - origin_elev;
    t->spacing = g.g.spacing;
    t->n0 = g.g.n0;
    t->e0 = g.g.e0;
    t->loaded = true;
    t->points = (size_t)g.g.nx * (size_t)g.g.ny;
    snprintf(t->path, sizeof(t->path), "%s", path);
    min_max(t);
    return true;
}

/** Append a further grid (its heights taken over); false (err filled) over the limits. */
static bool push_patch(terrain_t *t, const terrain_patch_t *g, const char *what, char *err, size_t err_size)
{
    size_t pts = (size_t)g->nx * (size_t)g->ny;
    terrain_patch_t *more;
    if (t->n_patch + 1 >= TERRAIN_MAX_GRIDS) {
        snprintf(err, err_size, "%s: more than %d grids for this origin", what, TERRAIN_MAX_GRIDS);
        return false;
    }
    if (t->points + pts > (size_t)TERRAIN_MAX_TOTAL_POINTS) {
        snprintf(err, err_size, "%s: more than %d heights in the grids of this origin", what, TERRAIN_MAX_TOTAL_POINTS);
        return false;
    }
    more = (terrain_patch_t *)realloc(t->patch, (size_t)(t->n_patch + 1) * sizeof(terrain_patch_t));
    if (more == NULL) {
        snprintf(err, err_size, "%s: out of memory", what);
        return false;
    }
    t->patch = more;
    t->patch[t->n_patch++] = *g;
    t->points += pts;
    grid_min_max(g, &t->h_min, &t->h_max);
    return true;
}

bool terrain_add(terrain_t *t, const char *path, double origin_elev, char *err, size_t err_size)
{
    grid_file_t g;
    if (!t->loaded) return terrain_load(t, path, origin_elev, err, err_size);
    if (!read_grid(path, &g, err, err_size)) return false;
    if (fabs(g.lat - t->lat) > TERRAIN_ORIGIN_TOL_DEG || fabs(g.lon - t->lon) > TERRAIN_ORIGIN_TOL_DEG) {
        snprintf(err, err_size, "%s was made for %.5f %.5f, the first grid for %.5f %.5f", path, g.lat, g.lon, t->lat,
                 t->lon);
        free(g.g.h);
        return false;
    }
    g.g.offset = g.elev - origin_elev;
    if (!push_patch(t, &g.g, path, err, err_size)) {
        free(g.g.h);
        return false;
    }
    return true;
}

bool terrain_add_set(terrain_t *t, int nx, int ny, double spacing, double n0, double e0, const float *h)
{
    terrain_patch_t g;
    char err[TERRAIN_FIND_PATH_LEN];
    if (!t->loaded) return terrain_set(t, nx, ny, spacing, n0, e0, h);
    if (!size_ok(nx, ny, spacing) || h == NULL || !isfinite(n0) || !isfinite(e0)) return false;
    g.h = copy_heights(h, (size_t)nx * (size_t)ny);
    if (g.h == NULL) return false;
    g.offset = 0.0;
    g.spacing = spacing;
    g.n0 = n0;
    g.e0 = e0;
    g.nx = nx;
    g.ny = ny;
    if (!push_patch(t, &g, "grid", err, sizeof(err))) {
        free(g.h);
        return false;
    }
    return true;
}

static int cmp_names(const void *a, const void *b)
{
    return strcmp(*(char *const *)a, *(char *const *)b);
}

static void free_names(char **names, int n)
{
    int i;
    for (i = 0; i < n; i++) {
        free(names[i]);
    }
    free(names);
}

/**
 * The grid files in a folder made for (lat, lon), as paths sorted by name (*out, n returned; free
 * with free_names); -1 when the folder cannot be read. *skipped counts the files that are no grids.
 */
static int scan_dir(const char *dir, double lat, double lon, char ***out, int *skipped)
{
    DIR *d;
    struct dirent *de;
    char **names = NULL;
    int n = 0;
    const size_t ext = strlen(TERRAIN_EXT);
    *out = NULL;
    *skipped = 0;
    if (dir == NULL || dir[0] == '\0') return -1;
    d = opendir(dir);
    if (d == NULL) return -1;
    while ((de = readdir(d)) != NULL) {
        size_t L = strlen(de->d_name);
        unsigned char hdr[TERRAIN_HEADER];
        char p[TERRAIN_FIND_PATH_LEN];
        bool match = false;
        FILE *f;
        if (L <= ext || strcmp(de->d_name + L - ext, TERRAIN_EXT) != 0) continue;
        snprintf(p, sizeof(p), "%s/%s", dir, de->d_name);
        f = fopen(p, "rb");
        if (f == NULL) {
            (*skipped)++;
            continue;
        }
        if (fread(hdr, 1, sizeof(hdr), f) != sizeof(hdr) || memcmp(hdr, TERRAIN_MAGIC, TERRAIN_MAGIC_LEN) != 0) {
            (*skipped)++; /* not a grid, or truncated: the caller reports it */
        } else {
            match = fabs(rd_f64(hdr + TERRAIN_OFS_LAT) - lat) < TERRAIN_ORIGIN_TOL_DEG &&
                    fabs(rd_f64(hdr + TERRAIN_OFS_LON) - lon) < TERRAIN_ORIGIN_TOL_DEG;
        }
        fclose(f);
        if (match) {
            char **more = (char **)realloc(names, (size_t)(n + 1) * sizeof(char *));
            char *s = (char *)malloc(strlen(p) + 1u);
            if (more == NULL || s == NULL) {
                free(s);
                if (more != NULL) names = more;
                break; /* out of memory: the ones listed so far */
            }
            names = more;
            memcpy(s, p, strlen(p) + 1u);
            names[n++] = s;
        }
    }
    closedir(d);
    if (n > 1) qsort(names, (size_t)n, sizeof(char *), cmp_names);
    *out = names;
    return n;
}

terrain_find_t terrain_find(const char *dir, double lat, double lon, char *path, size_t path_size, int *skipped)
{
    char **names;
    int sk = 0;
    int n = scan_dir(dir, lat, lon, &names, &sk);
    if (skipped != NULL) *skipped = sk;
    if (n < 0) return TERRAIN_NO_FOLDER;
    if (n == 0) return TERRAIN_NONE;
    snprintf(path, path_size, "%s", names[0]);
    free_names(names, n);
    return TERRAIN_FOUND;
}

terrain_find_t terrain_load_dir(terrain_t *t, const char *dir, double lat, double lon, double origin_elev,
                                terrain_dir_report_t *rep)
{
    terrain_dir_report_t local;
    char **names;
    char err[TERRAIN_FIND_PATH_LEN];
    int n, i;
    if (rep == NULL) rep = &local;
    memset(rep, 0, sizeof(*rep));
    terrain_free(t);
    n = scan_dir(dir, lat, lon, &names, &rep->skipped);
    if (n < 0) return TERRAIN_NO_FOLDER;
    rep->found = n;
    for (i = 0; i < n; i++) {
        if (terrain_add(t, names[i], origin_elev, err, sizeof(err))) {
            rep->loaded++;
        } else {
            if (rep->refused == 0) snprintf(rep->err, sizeof(rep->err), "%s", err);
            rep->refused++;
        }
    }
    free_names(names, n);
    return (rep->loaded > 0) ? TERRAIN_FOUND : TERRAIN_NONE;
}

static bool grid_inside(const terrain_patch_t *g, double n, double e)
{
    double x = (e - g->e0) / g->spacing;
    double y = (n - g->n0) / g->spacing;
    return x >= 0.0 && y >= 0.0 && x <= (double)(g->nx - 1) && y <= (double)(g->ny - 1);
}

bool terrain_inside(const terrain_t *t, double n, double e)
{
    terrain_patch_t g;
    int k;
    if (t == NULL || !t->loaded) return false;
    g = first_grid(t);
    if (grid_inside(&g, n, e)) return true;
    for (k = 0; k < t->n_patch; k++) {
        if (grid_inside(&t->patch[k], n, e)) return true;
    }
    return false;
}

/** Squared distance from (n, e) to a grid's area, m^2 (0 on or inside it). */
static double grid_dist2(const terrain_patch_t *g, double n, double e)
{
    double n1 = g->n0 + (double)(g->ny - 1) * g->spacing;
    double e1 = g->e0 + (double)(g->nx - 1) * g->spacing;
    double dn = (n < g->n0) ? g->n0 - n : ((n > n1) ? n - n1 : 0.0);
    double de = (e < g->e0) ? g->e0 - e : ((e > e1) ? e - e1 : 0.0);
    return dn * dn + de * de;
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

/** Bilinear height in one grid (with its offset), the nearest edge value outside it. */
static double grid_sample(const terrain_patch_t *g, double n, double e, double *dh_dn, double *dh_de)
{
    double fx, fy, h00, h10, h01, h11;
    bool in_x, in_y;
    int i, j;
    const float *r0, *r1;
    i = axis((e - g->e0) / g->spacing, g->nx, &fx, &in_x);
    j = axis((n - g->n0) / g->spacing, g->ny, &fy, &in_y);
    r0 = g->h + (size_t)j * (size_t)g->nx;
    r1 = r0 + g->nx;
    h00 = (double)r0[i];
    h10 = (double)r0[i + 1];
    h01 = (double)r1[i];
    h11 = (double)r1[i + 1];
    if (dh_de != NULL && in_x) *dh_de = ((1.0 - fy) * (h10 - h00) + fy * (h11 - h01)) / g->spacing;
    if (dh_dn != NULL && in_y) *dh_dn = ((1.0 - fx) * (h01 - h00) + fx * (h11 - h10)) / g->spacing;
    return (1.0 - fy) * ((1.0 - fx) * h00 + fx * h10) + fy * ((1.0 - fx) * h01 + fx * h11) + g->offset;
}

double terrain_sample(const terrain_t *t, double n, double e, double *dh_dn, double *dh_de)
{
    terrain_patch_t g0;
    const terrain_patch_t *best;
    double best_d;
    int k;
    if (dh_dn != NULL) *dh_dn = 0.0;
    if (dh_de != NULL) *dh_de = 0.0;
    if (t == NULL) return 0.0;
    if (!t->loaded) return t->corr;
    g0 = first_grid(t);
    best = &g0;
    best_d = (t->n_patch > 0) ? grid_dist2(&g0, n, e) : 0.0;
    /* the first grid holding the point, else the nearest one */
    for (k = 0; k < t->n_patch && best_d > 0.0; k++) {
        double d = grid_dist2(&t->patch[k], n, e);
        if (d < best_d) {
            best_d = d;
            best = &t->patch[k];
        }
    }
    return grid_sample(best, n, e, dh_dn, dh_de) + t->corr;
}

/** The grid holding (n, e): the one that held the last point when it still does, else the first
    that does (the origin's grid, then the patches); NULL when none does. *hint: -1 the origin's
    grid, k >= 0 patch k; kept for the next point (a corridor is searched point by point). */
static const terrain_patch_t *grid_holding(const terrain_t *t, const terrain_patch_t *g0, double n, double e, int *hint)
{
    const terrain_patch_t *g = NULL;
    int k;
    if (*hint >= 0 && *hint < t->n_patch && grid_inside(&t->patch[*hint], n, e)) {
        g = &t->patch[*hint];
    } else if (grid_inside(g0, n, e)) {
        g = g0;
        *hint = -1;
    } else {
        for (k = 0; k < t->n_patch && g == NULL; k++) {
            if (grid_inside(&t->patch[k], n, e)) {
                g = &t->patch[k];
                *hint = k;
            }
        }
    }
    return g;
}

void terrain_corridor(const terrain_t *t, double n0, double e0, double n1, double e1, double half_width, double step,
                      bool caps, terrain_corridor_t *out)
{
    double len = hypot(n1 - n0, e1 - e0);
    double un = (len > 0.0) ? (n1 - n0) / len : 1.0;
    double ue = (len > 0.0) ? (e1 - e0) / len : 0.0;
    double a0 = caps ? -half_width : 0.0;
    double a1 = caps ? len + half_width : len;
    long na, nc, i, j;
    terrain_patch_t g0;
    int hint = -1;
    memset(out, 0, sizeof(*out));
    memset(&g0, 0, sizeof(g0));
    if (!(step > 0.0) || !(half_width >= 0.0)) return;
    na = (long)ceil((a1 - a0) / step);
    nc = (long)ceil(half_width / step);
    if (t != NULL && t->loaded) g0 = first_grid(t);
    for (i = 0; i <= na; i++) {
        double a = (na > 0) ? a0 + (a1 - a0) * (double)i / (double)na : a0;
        double over = (a < 0.0) ? -a : ((a > len) ? a - len : 0.0); /* beyond an end of the line */
        for (j = -nc; j <= nc; j++) {
            double x = (nc > 0) ? half_width * (double)j / (double)nc : 0.0;
            double n, e;
            const terrain_patch_t *g;
            if (over > 0.0 && hypot(over, x) > half_width) continue; /* outside the round cap */
            n = n0 + un * a - ue * x;
            e = e0 + ue * a + un * x;
            out->samples++;
            g = (t != NULL && t->loaded) ? grid_holding(t, &g0, n, e, &hint) : NULL;
            if (g != NULL) {
                double hgt = grid_sample(g, n, e, NULL, NULL);
                if (out->covered == 0 || hgt > out->h_max) {
                    out->h_max = hgt;
                    out->n_max = n;
                    out->e_max = e;
                }
                if (out->covered == 0 || hgt < out->h_min) out->h_min = hgt;
                out->covered++;
            }
        }
    }
}

double terrain_height_raw(const terrain_t *t, double n, double e)
{
    return (t == NULL) ? 0.0 : terrain_sample(t, n, e, NULL, NULL) - t->corr;
}

double terrain_height(const terrain_t *t, double n, double e)
{
    return terrain_sample(t, n, e, NULL, NULL);
}
