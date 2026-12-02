/**
 * @file test_terrain.c
 * @brief Unit tests of the simulator's terrain grid (sim/terrain.c): flat ground without a grid,
 *        bilinear heights and slopes, clamping outside the grid, the file format and the search
 *        for a grid made for an origin; the start location kept next to the NVM folder
 *        (sim/geo_start.c). The simulator is test equipment: no requirement IDs.
 */
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "commands.h"
#include "geo_start.h"
#include "terrain.h"
#include "terrain_params.h"
#include "ut.h"
#include "world.h"

#define TMP_GRID "ut_terrain_tmp.azt"
#define TMP_GEO "ut_geo_origin_tmp.cfg"

static world_t W;

static void put_f64(FILE *f, double v)
{
    uint64_t u;
    unsigned char b[8];
    int i;
    memcpy(&u, &v, sizeof(u));
    for (i = 0; i < 8; i++) b[i] = (unsigned char)(u >> (8 * i));
    fwrite(b, 1, 8, f);
}

static void put_u32(FILE *f, uint32_t u)
{
    unsigned char b[4];
    int i;
    for (i = 0; i < 4; i++) b[i] = (unsigned char)(u >> (8 * i));
    fwrite(b, 1, 4, f);
}

/** Write a grid file as tools/build_terrain.py does. */
static void write_grid(const char *path, double lat, double lon, double elev, double sp, double n0, double e0, int nx,
                       int ny, const float *h)
{
    FILE *f = fopen(path, "wb");
    int i;
    UT_ASSERT(f != NULL);
    if (f == NULL) return;
    fwrite(TERRAIN_MAGIC, 1, 8, f);
    put_f64(f, lat);
    put_f64(f, lon);
    put_f64(f, elev);
    put_f64(f, sp);
    put_f64(f, n0);
    put_f64(f, e0);
    put_u32(f, (uint32_t)nx);
    put_u32(f, (uint32_t)ny);
    for (i = 0; i < nx * ny; i++) {
        uint32_t u;
        memcpy(&u, &h[i], sizeof(u));
        put_u32(f, u);
    }
    fclose(f);
}

/** No grid: the ground is flat at 0 everywhere, with no slope. */
static void t_flat_without_grid(void)
{
    terrain_t t;
    double dn = 9.0, de = 9.0;
    terrain_init(&t);
    UT_ASSERT(!t.loaded);
    UT_NEAR(terrain_height(&t, 0.0, 0.0), 0.0, 0.0);
    UT_NEAR(terrain_height(&t, -12345.0, 6789.0), 0.0, 0.0);
    UT_NEAR(terrain_sample(&t, 10.0, 10.0, &dn, &de), 0.0, 0.0);
    UT_NEAR(dn, 0.0, 0.0);
    UT_NEAR(de, 0.0, 0.0);
    UT_NEAR(terrain_height(NULL, 1.0, 1.0), 0.0, 0.0);
    terrain_free(&t);
    UT_ASSERT(!t.loaded);
}

/** Heights at grid points, bilinear between them, slopes, and the edge value outside. */
static void t_bilinear_lookup(void)
{
    /* 3 columns east x 2 rows north, 10 m apart, point (0, 0) at n = -5, e = -10 */
    static const float h[6] = { 0.0f, 10.0f, 30.0f,    /* row 0: n = -5  */
                                4.0f, 14.0f, 50.0f };  /* row 1: n = +5  */
    terrain_t t;
    double dn, de;
    terrain_init(&t);
    UT_ASSERT(!terrain_set(&t, 1, 2, 10.0, 0.0, 0.0, h)); /* too small */
    UT_ASSERT(!terrain_set(&t, 3, 2, 0.0, 0.0, 0.0, h));  /* no spacing */
    UT_ASSERT(terrain_set(&t, 3, 2, 10.0, -5.0, -10.0, h));
    UT_ASSERT(t.loaded);
    UT_NEAR(t.h_min, 0.0, 1e-9);
    UT_NEAR(t.h_max, 50.0, 1e-9);
    /* grid points */
    UT_NEAR(terrain_height(&t, -5.0, -10.0), 0.0, 1e-9);
    UT_NEAR(terrain_height(&t, -5.0, 0.0), 10.0, 1e-9);
    UT_NEAR(terrain_height(&t, 5.0, 10.0), 50.0, 1e-9);
    UT_NEAR(terrain_height(&t, 5.0, -10.0), 4.0, 1e-9);
    /* middle of the first cell: mean of its corners; slopes from the edges */
    UT_NEAR(terrain_sample(&t, 0.0, -5.0, &dn, &de), (0.0 + 10.0 + 4.0 + 14.0) / 4.0, 1e-9);
    UT_NEAR(de, 1.0, 1e-9);  /* 10 m rise over 10 m east */
    UT_NEAR(dn, 0.4, 1e-9);  /* 4 m rise over 10 m north */
    /* a quarter into the second cell */
    UT_NEAR(terrain_sample(&t, -2.5, 2.5, &dn, &de),
            0.75 * (0.75 * 10.0 + 0.25 * 30.0) + 0.25 * (0.75 * 14.0 + 0.25 * 50.0), 1e-9);
    UT_NEAR(de, (0.75 * 20.0 + 0.25 * 36.0) / 10.0, 1e-9);
    UT_NEAR(dn, (0.75 * 4.0 + 0.25 * 20.0) / 10.0, 1e-9);
    /* outside: the nearest edge value, and no slope across the edge */
    UT_NEAR(terrain_sample(&t, -500.0, -500.0, &dn, &de), 0.0, 1e-9);
    UT_NEAR(dn, 0.0, 0.0);
    UT_NEAR(de, 0.0, 0.0);
    UT_NEAR(terrain_height(&t, 900.0, 900.0), 50.0, 1e-9);
    UT_NEAR(terrain_sample(&t, 0.0, 400.0, &dn, &de), 40.0, 1e-9); /* east edge, half way north */
    UT_NEAR(de, 0.0, 0.0);
    UT_NEAR(dn, 2.0, 1e-9);
    /* continuous across a cell boundary */
    UT_NEAR(terrain_height(&t, 1.0, -1e-7), terrain_height(&t, 1.0, 1e-7), 1e-5);
    terrain_free(&t);
    UT_ASSERT(!t.loaded);
    UT_NEAR(terrain_height(&t, 0.0, 0.0), 0.0, 0.0);
}

/** The image generator's ground: corr added to every height (also with no grid, where the ground
    becomes the plane at corr), slewed slowly on the skids and fast in the air, back to 0 without
    the IG; nothing changes without an IG. */
static void t_ig_correction(void)
{
    static const float h[4] = { 0.0f, 10.0f, 0.0f, 10.0f };
    world_t *w = &W;
    int i;
    memset(w, 0, sizeof(*w));
    terrain_init(&w->terrain);
    UT_ASSERT(!terrain_active(&w->terrain));
    for (i = 0; i < 100; i++) world_ground_corr_step(w, 0.01); /* no IG: nothing */
    UT_ASSERT(!terrain_active(&w->terrain));
    UT_NEAR(world_ground(w, 5.0, 5.0), 0.0, 0.0);
    /* the IG says the ground is 12 m higher: in the air it follows within one HOT period */
    w->ground_ig = true;
    w->ground_ig_corr = 12.0;
    w->heli.wow = false;
    world_ground_corr_step(w, 0.1);
    UT_ASSERT(terrain_active(&w->terrain));
    UT_NEAR(w->terrain.corr, 6.0, 1e-9); /* 60 m/s x 0.1 s */
    world_ground_corr_step(w, 0.1);
    UT_NEAR(world_ground(w, 100.0, -50.0), 12.0, 1e-9); /* flat plane at the IG's height */
    UT_NEAR(terrain_height_raw(&w->terrain, 100.0, -50.0), 0.0, 0.0);
    /* with a grid: the correction is added to it; the raw height leaves it out */
    UT_ASSERT(terrain_set(&w->terrain, 2, 2, 10.0, 0.0, 0.0, h));
    UT_NEAR(w->terrain.corr, 12.0, 1e-9); /* kept across a grid change */
    UT_NEAR(world_ground(w, 5.0, 5.0), 5.0 + 12.0, 1e-9);
    UT_NEAR(terrain_height_raw(&w->terrain, 5.0, 5.0), 5.0, 1e-9);
    /* on the skids: 0.5 m/s */
    w->heli.wow = true;
    w->ground_ig_corr = 11.0;
    world_ground_corr_step(w, 1.0);
    UT_NEAR(w->terrain.corr, 11.5, 1e-9);
    /* the IG goes away: back to the simulator's own terrain */
    w->ground_ig = false;
    for (i = 0; i < 300; i++) world_ground_corr_step(w, 0.1); /* 11.5 m at 0.5 m/s */
    UT_NEAR(w->terrain.corr, 0.0, 0.0);
    UT_ASSERT(!w->terrain.corr_on);
    terrain_free(&w->terrain);
    UT_ASSERT(!terrain_active(&w->terrain));
}

/** A grid file loads with its heights moved to the origin elevation in use; a bad file leaves the
    previous grid in place; the search finds a grid by its origin. */
static void t_file_and_search(void)
{
    static const float h[4] = { 100.0f, 110.0f, 120.0f, 130.0f };
    terrain_t t;
    char err[256], path[256];
    FILE *f;
    int skipped = -1;
    terrain_init(&t);
    write_grid(TMP_GRID, 47.4479, -122.3103, 130.0, 30.0, -15.0, -15.0, 2, 2, h);
    UT_ASSERT(terrain_load(&t, TMP_GRID, 125.0, err, sizeof(err)));
    UT_NEAR(t.lat, 47.4479, 1e-12);
    UT_NEAR(t.lon, -122.3103, 1e-12);
    UT_NEAR(t.elev, 130.0, 0.0);
    UT_NEAR(t.offset, 5.0, 1e-12); /* the grid is relative to 130 m, the origin is at 125 m */
    UT_EQ(t.nx, 2);
    UT_EQ(t.ny, 2);
    UT_NEAR(terrain_height(&t, 0.0, 0.0), 115.0 + 5.0, 1e-6);
    UT_NEAR(terrain_height(&t, -15.0, 15.0), 110.0 + 5.0, 1e-6);
    UT_NEAR(t.h_min, 105.0, 1e-6);
    UT_NEAR(t.h_max, 135.0, 1e-6);
    UT_EQ(terrain_find(".", 47.44791, -122.31032, path, sizeof(path), &skipped), TERRAIN_FOUND);
    UT_ASSERT(strstr(path, TMP_GRID) != NULL);
    UT_EQ(terrain_find(".", 47.46, -122.3103, path, sizeof(path), &skipped), TERRAIN_NONE);
    UT_EQ(terrain_find("no_such_folder", 47.4479, -122.3103, path, sizeof(path), &skipped), TERRAIN_NO_FOLDER);
    UT_EQ(terrain_find("", 47.4479, -122.3103, path, sizeof(path), &skipped), TERRAIN_NO_FOLDER);
    /* not a grid: refused, previous grid kept */
    f = fopen(TMP_GRID, "wb");
    UT_ASSERT(f != NULL);
    if (f != NULL) {
        fputs("this is not a terrain grid at all, it is only some text...........................", f);
        fclose(f);
    }
    UT_ASSERT(!terrain_load(&t, TMP_GRID, 0.0, err, sizeof(err)));
    UT_ASSERT(strstr(err, "not a terrain grid") != NULL);
    UT_ASSERT(t.loaded);
    UT_NEAR(terrain_height(&t, 0.0, 0.0), 120.0, 1e-6);
    /* the search counts the corrupt file, so it can be reported */
    UT_EQ(terrain_find(".", 47.4479, -122.3103, path, sizeof(path), &skipped), TERRAIN_NONE);
    UT_ASSERT(skipped >= 1);
    /* inside and outside the grid */
    UT_ASSERT(terrain_inside(&t, 0.0, 0.0));
    UT_ASSERT(terrain_inside(&t, -15.0, 15.0));
    UT_ASSERT(!terrain_inside(&t, -15.1, 0.0));
    UT_ASSERT(!terrain_inside(&t, 0.0, 40.0));
    /* truncated heights: the header says 3 columns, the file holds 2 x 2 heights */
    write_grid(TMP_GRID, 1.0, 2.0, 0.0, 30.0, 0.0, 0.0, 2, 2, h);
    f = fopen(TMP_GRID, "r+b");
    if (f != NULL) {
        fseek(f, 56, SEEK_SET);
        put_u32(f, 3u);
        fclose(f);
    }
    UT_ASSERT(!terrain_load(&t, TMP_GRID, 0.0, err, sizeof(err)));
    UT_ASSERT(strstr(err, "truncated") != NULL);
    UT_ASSERT(!terrain_load(&t, "no_such_file.azt", 0.0, err, sizeof(err)));
    UT_NEAR(terrain_height(&t, 0.0, 0.0), 120.0, 1e-6);
    terrain_free(&t);
    remove(TMP_GRID);
}

/** A fresh world with no terrain folder (flat ground whatever the origin). */
static void fresh_world(void)
{
    world_init(&W, "");
    W.terrain_dir[0] = '\0';
}

/** The start location: the file next to the NVM folder keeps the last origin set; without one, or
    with one that does not hold a valid origin, the start is KSEA; world_init alone keeps the pad. */
static void t_geo_start(void)
{
    char path[256];
    FILE *f;
    /* the file is next to the NVM folder */
    UT_ASSERT(geo_start_path("build/nvm", path, sizeof(path)));
    UT_ASSERT(strcmp(path, "build/geo_origin.cfg") == 0);
    UT_ASSERT(geo_start_path("build/nvm/", path, sizeof(path)));
    UT_ASSERT(strcmp(path, "build/geo_origin.cfg") == 0);
    UT_ASSERT(geo_start_path("C:\\sim\\nvm", path, sizeof(path)));
    UT_ASSERT(strcmp(path, "C:\\sim\\geo_origin.cfg") == 0);
    UT_ASSERT(geo_start_path("nvm", path, sizeof(path)));
    UT_ASSERT(strcmp(path, GEO_SAVE_FILE) == 0);
    UT_ASSERT(!geo_start_path("", path, sizeof(path)));
    UT_ASSERT(path[0] == '\0');
    UT_ASSERT(!geo_start_path(NULL, path, sizeof(path)));
    /* nothing kept: KSEA, on the ground */
    remove(TMP_GEO);
    fresh_world();
    UT_NEAR(W.geo_lat, GEO_DEFAULT_LAT, 0.0);
    UT_ASSERT(!geo_start_apply(&W, TMP_GEO));
    UT_NEAR(W.geo_lat, 47.46380, 1e-9);
    UT_NEAR(W.geo_lon, -122.30800, 1e-9);
    UT_NEAR(W.geo_elev, 132.0, 1e-9);
    UT_ASSERT(strcmp(W.geo_name, "KSEA") == 0);
    UT_ASSERT(W.heli.wow);
    UT_ASSERT(!geo_start_apply(&W, "")); /* no file at all (no NVM folder) */
    UT_ASSERT(strcmp(W.geo_name, "KSEA") == 0);
    /* only "geo origin" lines are kept */
    UT_ASSERT(geo_start_is_origin("geo origin 45.5886990 -122.5980000 9.4 KPDX"));
    UT_ASSERT(!geo_start_is_origin("geo terrain off"));
    UT_ASSERT(!geo_start_is_origin("at 5 geo origin 1 2 3"));
    UT_ASSERT(!geo_start_is_origin(NULL));
    /* an origin the user set is kept and is the next start location, name and all */
    UT_ASSERT(sim_command(&W, "geo origin 45.5886990 -122.5980000 9.4 KPDX 28L"));
    UT_ASSERT(geo_start_save(&W, TMP_GEO));
    UT_ASSERT(!geo_start_save(&W, ""));
    fresh_world();
    UT_ASSERT(geo_start_apply(&W, TMP_GEO));
    UT_NEAR(W.geo_lat, 45.588699, 1e-7);
    UT_NEAR(W.geo_lon, -122.598, 1e-7);
    UT_NEAR(W.geo_elev, 9.4, 1e-9);
    UT_ASSERT(strcmp(W.geo_name, "KPDX 28L") == 0);
    /* without a name */
    UT_ASSERT(sim_command(&W, "geo origin -33.9461 151.1772 6"));
    UT_ASSERT(geo_start_save(&W, TMP_GEO));
    fresh_world();
    UT_ASSERT(geo_start_apply(&W, TMP_GEO));
    UT_NEAR(W.geo_lat, -33.9461, 1e-7);
    UT_ASSERT(W.geo_name[0] == '\0');
    /* a kept line the command language refuses, or another line: KSEA */
    f = fopen(TMP_GEO, "w");
    UT_ASSERT(f != NULL);
    if (f != NULL) {
        fputs("geo origin 95 0 0 nowhere\n", f);
        fclose(f);
    }
    fresh_world();
    UT_ASSERT(!geo_start_apply(&W, TMP_GEO));
    UT_ASSERT(strcmp(W.geo_name, "KSEA") == 0);
    f = fopen(TMP_GEO, "w");
    if (f != NULL) {
        fputs("env wind 270 10 0\n", f);
        fclose(f);
    }
    fresh_world();
    UT_ASSERT(!geo_start_apply(&W, TMP_GEO));
    UT_ASSERT(strcmp(W.geo_name, "KSEA") == 0);
    UT_NEAR(W.wind_speed, 0.0, 0.0); /* the other line is not run */
    remove(TMP_GEO);
}

void suite_terrain(void);
void suite_terrain(void)
{
    static const ut_case_t cases[] = {
        { "no grid: flat ground at 0", t_flat_without_grid },
        { "bilinear heights, slopes and edges", t_bilinear_lookup },
        { "image generator ground correction", t_ig_correction },
        { "grid file, origin elevation and search", t_file_and_search },
        { "start location: kept origin, else KSEA", t_geo_start },
    };
    (void)ut_run("Simulator terrain", cases, UT_COUNT(cases));
}
