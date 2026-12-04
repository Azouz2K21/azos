/**
 * @file geo_start.c
 * @brief Start location of the simulator (geo_start.h). Test equipment, not airborne software.
 */
#include "geo_start.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "commands.h"
#include "commands_params.h"
#include "ig_geo.h"
#include "phys_params.h"
#include "terrain_params.h"

/** The command that sets the geo origin, with the space before its arguments. */
static const char k_origin[] = "geo origin ";

/** Whether c separates the parts of a path. */
static bool is_sep(char c)
{
    return c == '/' || c == '\\';
}

bool geo_start_path(const char *nvm_dir, char *out, size_t size)
{
    char dir[CMD_LINE_MAX];
    size_t n;
    if (out == NULL || size == 0u) return false;
    out[0] = '\0';
    if (nvm_dir == NULL || nvm_dir[0] == '\0') return false;
    snprintf(dir, sizeof(dir), "%s", nvm_dir);
    n = strlen(dir);
    while (n > 1u && is_sep(dir[n - 1u])) dir[--n] = '\0'; /* "build/nvm/" is "build/nvm" */
    while (n > 0u && !is_sep(dir[n - 1u])) n--;              /* its parent, with the separator */
    dir[n] = '\0';
    return snprintf(out, size, "%s%s", dir, GEO_SAVE_FILE) < (int)size;
}

bool geo_start_is_origin(const char *line)
{
    return line != NULL && strncmp(line, k_origin, strlen(k_origin)) == 0;
}

bool geo_start_save(const world_t *w, const char *path)
{
    FILE *f;
    bool ok;
    if (path == NULL || path[0] == '\0') return false;
    f = fopen(path, "w");
    if (f == NULL) return false;
    ok = fprintf(f, "%s%.7f %.7f %.1f%s%s\n", k_origin, w->geo_lat, w->geo_lon, w->geo_elev,
                 w->geo_name[0] ? " " : "", w->geo_name) > 0;
    return (fclose(f) == 0) && ok;
}

/** The kept `geo origin` line of the file, without its line end; false when there is none. */
static bool read_line(const char *path, char *line, size_t size)
{
    FILE *f;
    bool ok = false;
    line[0] = '\0';
    if (path == NULL || path[0] == '\0') return false;
    f = fopen(path, "r");
    if (f == NULL) return false;
    if (fgets(line, (int)size, f) != NULL) {
        size_t n = strlen(line);
        while (n > 0u && (line[n - 1u] == '\n' || line[n - 1u] == '\r' || line[n - 1u] == ' ')) line[--n] = '\0';
        ok = geo_start_is_origin(line);
    }
    fclose(f);
    return ok;
}

/* ---- Start spot ------------------------------------------------------------------------------- */

/** Where a spot is from the reference point, in words. */
static const char *const k_dirs[GEO_SPOT_DIRS] = { "north", "north-east", "east", "south-east",
                                                  "south", "south-west", "west", "north-west" };

/** The spot of the origin last looked up. */
static struct {
    bool valid;
    double lat, lon;
    geo_spot_t spot;
} g_spot;

bool geo_start_spot_path(const char *root, char *out, size_t size)
{
    if (out == NULL || size == 0u) return false;
    out[0] = '\0';
    if (root == NULL || root[0] == '\0') return false;
    if (snprintf(out, size, "%s/%s", root, GEO_SPOT_FILE) >= (int)size) {
        out[0] = '\0';
        return false;
    }
    return true;
}

/** Look the origin up in the table: the airport whose reference point is within GEO_SPOT_ARP_M. */
static void lookup(const char *file, double lat, double lon, geo_spot_t *out)
{
    char line[GEO_SPOT_LINE_MAX];
    ig_geo_origin_t o;
    double tol_deg;
    FILE *f;
    memset(out, 0, sizeof(*out));
    if (file == NULL || file[0] == '\0') return;
    f = fopen(file, "r");
    if (f == NULL) return;
    ig_geo_set_origin(&o, lat, lon, 0.0);
    tol_deg = GEO_SPOT_ARP_M / (o.radius * PHYS_D2R);
    while (fgets(line, (int)sizeof(line), f) != NULL) {
        char ident[GEO_SPOT_TEXT], tag[GEO_SPOT_TEXT];
        double alat, alon, elev, slat, slon, hdg, n, e;
        if (line[0] == '#') continue;
        if (sscanf(line, "%15[^,],%lf,%lf,%lf,%lf,%lf,%lf,%15[^\r\n]", ident, &alat, &alon, &elev, &slat, &slon, &hdg,
                   tag) != GEO_SPOT_FIELDS) {
            continue;
        }
        if (fabs(alat - lat) > tol_deg) continue; /* far north or south of it: most lines */
        ig_geo_to_local(&o, alat, alon, &n, &e);
        if (hypot(n, e) > GEO_SPOT_ARP_M) continue;
        ig_geo_to_local(&o, slat, slon, &out->n, &out->e);
        /* the runway's true heading in the simulator's frame */
        out->hdg = fmod(fmod(hdg - ig_geo_grid_convergence(&o, out->n, out->e), PHYS_DEG_REV) + PHYS_DEG_REV, PHYS_DEG_REV);
        snprintf(out->name, sizeof(out->name), "%.15s %.15s", ident, tag); /* (as read: 15 characters each) */
        out->found = true;
        break;
    }
    fclose(f);
}

const geo_spot_t *geo_start_spot(const world_t *w, const char *file)
{
    if (!g_spot.valid || g_spot.lat != w->geo_lat || g_spot.lon != w->geo_lon) {
        lookup(file, w->geo_lat, w->geo_lon, &g_spot.spot);
        g_spot.valid = true;
        g_spot.lat = w->geo_lat;
        g_spot.lon = w->geo_lon;
    }
    return &g_spot.spot;
}

void geo_start_reset(world_t *w, const char *file, heli_reset_t mode)
{
    const geo_spot_t *sp = geo_start_spot(w, file);
    heli_start_t s;
    if (!sp->found) {
        world_reset(w, mode);
        return;
    }
    memset(&s, 0, sizeof(s));
    s.n = sp->n;
    s.e = sp->e;
    s.hdg_deg = sp->hdg;
    if (mode == HELI_RESET_HOVER) {
        s.height = HELI_HOVER_HEIGHT;
    } else if (mode == HELI_RESET_CRUISE) {
        s.height = HELI_CRUISE_HEIGHT;
        s.speed = HELI_CRUISE_SPEED;
    }
    (void)world_start(w, &s);
}

/** Whether a word of the line starts with the key (" n=", " e=", " hdg="). */
static bool has_key(const char *line, const char *key)
{
    const char *p = line;
    size_t k = strlen(key);
    while ((p = strstr(p, key)) != NULL) {
        if (p > line && p[-1] == ' ') return true;
        p += k;
    }
    return false;
}

bool geo_start_rewrite(const world_t *w, const char *file, const char *line, char *out, size_t size)
{
    static const char k_start[] = "start ";
    const geo_spot_t *sp;
    int len;
    snprintf(out, size, "%s", line);
    if (strncmp(line, k_start, strlen(k_start)) != 0 || has_key(line, "n=") || has_key(line, "e=")) return false;
    sp = geo_start_spot(w, file);
    if (!sp->found) return false;
    if (has_key(line, "hdg=")) {
        len = snprintf(out, size, "%s n=%.1f e=%.1f", line, sp->n, sp->e);
    } else {
        len = snprintf(out, size, "%s n=%.1f e=%.1f hdg=%.1f", line, sp->n, sp->e, sp->hdg);
    }
    if (len < 0 || (size_t)len >= size) {
        snprintf(out, size, "%s", line); /* no room: as it was */
        return false;
    }
    return true;
}

void geo_start_say(world_t *w, const char *file)
{
    const geo_spot_t *sp = geo_start_spot(w, file);
    double brg, step = PHYS_DEG_REV / (double)GEO_SPOT_DIRS;
    unsigned dir;
    if (!sp->found) return;
    brg = fmod(atan2(sp->e, sp->n) / PHYS_D2R + PHYS_DEG_REV, PHYS_DEG_REV);
    dir = (unsigned)lround(brg / step) % GEO_SPOT_DIRS;
    world_event(w, "INFO", "Start spot %s: %.0f m %s of the airport reference point, heading %03.0f (not the reference point itself)",
                sp->name, hypot(sp->n, sp->e), k_dirs[dir], sp->hdg);
}

bool geo_start_apply(world_t *w, const char *path)
{
    char line[CMD_LINE_MAX];
    if (read_line(path, line, sizeof(line))) {
        if (sim_command(w, line)) return true;
        world_event(w, "WARN", "Start location in %s refused: %s", path, line);
    }
    snprintf(line, sizeof(line), "%s%.5f %.5f %.1f %s", k_origin, GEO_START_LAT, GEO_START_LON, GEO_START_ELEV_M,
             GEO_START_NAME);
    (void)sim_command(w, line);
    return false;
}
