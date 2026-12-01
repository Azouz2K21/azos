/**
 * @file geo_start.c
 * @brief Start location of the simulator (geo_start.h). Test equipment, not airborne software.
 */
#include "geo_start.h"

#include <stdio.h>
#include <string.h>

#include "commands.h"
#include "commands_params.h"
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
