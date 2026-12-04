/**
 * @file test_terrain.c
 * @brief Unit tests of the simulator's terrain grid (sim/terrain.c): flat ground without a grid,
 *        bilinear heights and slopes, clamping outside the grid, the file format and the search
 *        for a grid made for an origin, several grids for one origin (patches along a route, and
 *        their limits); the start location kept next to the NVM folder
 *        (sim/geo_start.c). The simulator is test equipment: no requirement IDs.
 */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#ifdef _WIN32
#include <direct.h>
#else
#include <sys/stat.h>
#include <unistd.h>
#endif

#include "commands.h"
#include "geo_start.h"
#include "ig_geo.h"
#include "phys_params.h"
#include "terrain.h"
#include "terrain_params.h"
#include "ut.h"
#include "world.h"

#define TMP_GRID "ut_terrain_tmp.azt"
#define TMP_DIR "ut_terrain_dir"
#define TMP_GEO "ut_geo_origin_tmp.cfg"
#define TMP_SPOTS "ut_airport_spots_tmp.csv"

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

/** An event with this text among the last ones. */
static int event_has(const world_t *w, const char *text)
{
    uint32_t i;
    for (i = 0u; i < WORLD_EVENTS; i++) {
        if (strstr(w->ev[i].text, text) != NULL) return 1;
    }
    return 0;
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

/** Further grids for one origin: the first grid holding a point gives its height, else the nearest
    grid's edge; inside any of them counts as inside; the height range covers them all; the limits
    on the number of grids hold; free releases them all. */
static void t_patches(void)
{
    /* the first grid: 3 x 3 points 10 m apart round the origin, all at 5 m */
    static const float a[9] = { 5.0f, 5.0f, 5.0f, 5.0f, 5.0f, 5.0f, 5.0f, 5.0f, 5.0f };
    /* a patch east of it, 100 m to 120 m east: a slope of 1 m per metre east, 100 m at its west edge */
    static const float b[6] = { 100.0f, 110.0f, 120.0f, 100.0f, 110.0f, 120.0f };
    /* a patch overlapping the first grid: never seen there */
    static const float c[4] = { 900.0f, 900.0f, 900.0f, 900.0f };
    terrain_t t;
    double dn, de;
    int k;
    terrain_init(&t);
    UT_ASSERT(terrain_add_set(&t, 3, 3, 10.0, -10.0, -10.0, a)); /* no grid yet: the first */
    UT_EQ(t.n_patch, 0);
    UT_ASSERT(terrain_add_set(&t, 3, 2, 10.0, -5.0, 100.0, b));
    UT_ASSERT(terrain_add_set(&t, 2, 2, 10.0, 0.0, 0.0, c));
    UT_EQ(t.n_patch, 2);
    UT_EQ((int)t.points, 9 + 6 + 4);
    UT_NEAR(t.h_min, 5.0, 1e-9);
    UT_NEAR(t.h_max, 900.0, 1e-9);
    /* in the first grid: its height, also where the third overlaps it */
    UT_NEAR(terrain_height(&t, 0.0, 0.0), 5.0, 1e-9);
    UT_NEAR(terrain_height(&t, 5.0, 5.0), 5.0, 1e-9);
    /* in the east patch: its heights and slope */
    UT_NEAR(terrain_sample(&t, 0.0, 115.0, &dn, &de), 115.0, 1e-9);
    UT_NEAR(de, 1.0, 1e-9);
    UT_NEAR(dn, 0.0, 1e-9);
    UT_ASSERT(terrain_inside(&t, 0.0, 115.0));
    UT_ASSERT(terrain_inside(&t, 8.0, 8.0));
    /* between them: off every grid, the nearest one's edge (60 m east: the first grid's 50 m off,
       the patch 40 m off) */
    UT_ASSERT(!terrain_inside(&t, 0.0, 60.0));
    UT_NEAR(terrain_height(&t, 0.0, 60.0), 100.0, 1e-9);
    UT_NEAR(terrain_height(&t, 0.0, 40.0), 5.0, 1e-9);
    UT_NEAR(terrain_height(&t, 0.0, 500.0), 120.0, 1e-9); /* far east: the patch's east edge */
    UT_NEAR(terrain_height(&t, 0.0, -500.0), 5.0, 1e-9);
    /* the image generator's correction applies to every grid */
    t.corr = 2.0;
    UT_NEAR(terrain_height(&t, 0.0, 115.0), 117.0, 1e-9);
    UT_NEAR(terrain_height_raw(&t, 0.0, 115.0), 115.0, 1e-9);
    /* a bad patch is refused, the others kept */
    UT_ASSERT(!terrain_add_set(&t, 1, 2, 10.0, 0.0, 0.0, b));
    UT_EQ(t.n_patch, 2);
    /* at most TERRAIN_MAX_GRIDS grids */
    for (k = t.n_patch + 1; k < TERRAIN_MAX_GRIDS; k++) {
        UT_ASSERT(terrain_add_set(&t, 2, 2, 10.0, 1000.0 * k, 0.0, c));
    }
    UT_EQ(t.n_patch + 1, TERRAIN_MAX_GRIDS);
    UT_ASSERT(!terrain_add_set(&t, 2, 2, 10.0, -1000.0, 0.0, c));
    UT_EQ(t.n_patch + 1, TERRAIN_MAX_GRIDS);
    UT_NEAR(terrain_height(&t, 0.0, 115.0), 117.0, 1e-9);
    terrain_free(&t);
    UT_ASSERT(!t.loaded);
    UT_EQ(t.n_patch, 0);
    UT_ASSERT(t.patch == NULL);
    UT_NEAR(t.corr, 2.0, 0.0); /* kept, as with one grid */
}

/** All the grid files of an origin load, in file name order, whatever the folder lists first; one
    for another origin is left out; a corrupt one is counted; the heights follow the origin
    elevation in use; "geo origin" loads them and reports them. */
static void t_patch_files(void)
{
    static const float g[4] = { 10.0f, 10.0f, 10.0f, 10.0f };
    static const float p[4] = { 300.0f, 300.0f, 300.0f, 300.0f };
    static const float q[4] = { 700.0f, 700.0f, 700.0f, 700.0f };
    terrain_t t;
    terrain_dir_report_t rep;
    FILE *f;
    make_dir(TMP_DIR);
    write_grid(TMP_DIR "/10.00000_20.00000_n+001_e+000.azt", 10.0, 20.0, 100.0, 100.0, 1000.0, -50.0, 2, 2, p);
    write_grid(TMP_DIR "/10.00000_20.00000.azt", 10.0, 20.0, 100.0, 100.0, -50.0, -50.0, 2, 2, g);
    write_grid(TMP_DIR "/10.00000_20.00000_n+002_e+000.azt", 10.0, 20.0, 50.0, 100.0, 2000.0, -50.0, 2, 2, q);
    write_grid(TMP_DIR "/11.00000_20.00000.azt", 11.0, 20.0, 0.0, 100.0, -50.0, -50.0, 2, 2, q);
    f = fopen(TMP_DIR "/broken.azt", "wb");
    if (f != NULL) {
        fputs("AZOS", f);
        fclose(f);
    }
    terrain_init(&t);
    UT_EQ(terrain_load_dir(&t, TMP_DIR, 10.00001, 20.0, 110.0, &rep), TERRAIN_FOUND);
    UT_EQ(rep.found, 3);
    UT_EQ(rep.loaded, 3);
    UT_EQ(rep.refused, 0);
    UT_EQ(rep.skipped, 1);
    UT_EQ(t.n_patch, 2);
    UT_ASSERT(strstr(t.path, "10.00000_20.00000.azt") != NULL); /* the origin's grid is the first */
    UT_NEAR(terrain_height(&t, 0.0, 0.0), 10.0 - 10.0, 1e-6);       /* made at 100 m, origin at 110 m */
    UT_NEAR(terrain_height(&t, 1020.0, 0.0), 300.0 - 10.0, 1e-6);
    UT_NEAR(terrain_height(&t, 2020.0, 0.0), 700.0 - 60.0, 1e-6);    /* made at 50 m */
    UT_EQ(terrain_load_dir(&t, TMP_DIR, 12.0, 20.0, 0.0, &rep), TERRAIN_NONE);
    UT_ASSERT(!t.loaded);
    UT_EQ(terrain_load_dir(&t, "no_such_folder", 10.0, 20.0, 0.0, NULL), TERRAIN_NO_FOLDER);
    /* through the command */
    world_init(&W, "");
    snprintf(W.terrain_dir, sizeof(W.terrain_dir), "%s", TMP_DIR);
    UT_ASSERT(sim_command(&W, "geo origin 10.0 20.0 100 TEST"));
    UT_ASSERT(W.terrain.loaded);
    UT_EQ(W.terrain.n_patch, 2);
    UT_NEAR(world_ground(&W, 2020.0, 0.0), 650.0, 1e-6);
    UT_ASSERT(event_has(&W, "2 further grid(s)"));
    terrain_free(&W.terrain);
    remove(TMP_DIR "/10.00000_20.00000_n+001_e+000.azt");
    remove(TMP_DIR "/10.00000_20.00000.azt");
    remove(TMP_DIR "/10.00000_20.00000_n+002_e+000.azt");
    remove(TMP_DIR "/11.00000_20.00000.azt");
    remove(TMP_DIR "/broken.azt");
    remove_dir(TMP_DIR);
}

/** An uploaded route is checked against the grids: the part off them is reported (status and an
    event), none when the grids cover it, all of it without grids. */
static void t_route_coverage(void)
{
    static const float a[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    world_init(&W, "");
    W.terrain_dir[0] = '\0';
    /* no grid: the whole 10 km off them */
    UT_ASSERT(sim_command(&W, "route load 0,4000,100,30,flyby 0,10000,gnd,20,land"));
    UT_NEAR(W.mis.terrain_km, 10.0, 1e-6);
    UT_NEAR(W.mis.terrain_off_km, 10.0, 1e-6);
    UT_ASSERT(event_has(&W, "10 of 10 km off the simulator's terrain grids"));
    /* a grid over the first 4 km (north and east -1..4 km) and a patch from 6 km to 10 km east */
    UT_ASSERT(terrain_set(&W.terrain, 2, 2, 5000.0, -1000.0, -1000.0, a));
    UT_ASSERT(terrain_add_set(&W.terrain, 2, 2, 4000.0, -1000.0, 6000.0, a));
    UT_ASSERT(sim_command(&W, "route upload"));
    UT_NEAR(W.mis.terrain_off_km, 2.0, 1e-6); /* 4 km to 6 km east */
    /* a patch over the gap: nothing off */
    UT_ASSERT(terrain_add_set(&W.terrain, 2, 2, 2000.0, -1000.0, 4000.0, a));
    UT_ASSERT(sim_command(&W, "route upload"));
    UT_NEAR(W.mis.terrain_off_km, 0.0, 0.0);
    terrain_free(&W.terrain);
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

/** The start spot: when the geo origin is the reference point of an airport in the table, a start
    that names no place is on the airport's spot (a helipad, or the low end of its longest runway),
    heading along the runway; the origin stays; other origins and starts that name a place are as
    they were; without a table nothing changes. */
static void t_geo_spot(void)
{
    char path[256], line[256];
    const geo_spot_t *sp;
    FILE *f;
    double n, e, lat, lon;
    ig_geo_origin_t o;
    UT_ASSERT(geo_start_spot_path("groundstation", path, sizeof(path)));
    UT_ASSERT(strcmp(path, "groundstation/" GEO_SPOT_FILE) == 0);
    UT_ASSERT(!geo_start_spot_path("", path, sizeof(path)) && path[0] == '\0');
    UT_ASSERT(!geo_start_spot_path(NULL, path, sizeof(path)));
    f = fopen(TMP_SPOTS, "w");
    UT_ASSERT(f != NULL);
    if (f == NULL) return;
    fputs("# test table\n", f);
    fputs("KLAX,33.942501,-118.407997,38.1,33.935556,-118.422089,83.0,RWY 7L\n", f);
    fputs("broken line\n", f);
    fputs("KNKX,32.868401,-117.142998,145.4,32.864566,-117.164848,75.0,H 1\n", f);
    fclose(f);
    /* at the reference point of KLAX (as the pages send it): the low end of runway 7L, 1.5 km away */
    fresh_world();
    UT_ASSERT(sim_command(&W, "geo origin 33.9425010 -118.4079970 38.1 KLAX"));
    sp = geo_start_spot(&W, TMP_SPOTS);
    UT_ASSERT(sp->found);
    UT_ASSERT(strcmp(sp->name, "KLAX RWY 7L") == 0);
    ig_geo_set_origin(&o, W.geo_lat, W.geo_lon, W.geo_elev);
    ig_geo_to_local(&o, 33.935556, -118.422089, &n, &e);
    UT_NEAR(sp->n, n, 1e-6);
    UT_NEAR(sp->e, e, 1e-6);
    UT_ASSERT(sp->n < -700.0 && sp->n > -800.0 && sp->e < -1250.0 && sp->e > -1350.0); /* south-west of the terminals */
    UT_NEAR(sp->hdg, 83.0, 0.05); /* the runway's heading (the grid convergence 1.5 km away is 0.01 deg) */
    /* a reset is there, on the ground, along the runway; the origin has not moved */
    geo_start_reset(&W, TMP_SPOTS, HELI_RESET_GROUND);
    UT_NEAR(W.heli.pos[0], sp->n, 1e-9);
    UT_NEAR(W.heli.pos[1], sp->e, 1e-9);
    UT_NEAR(W.heli.psi / PHYS_D2R, sp->hdg, 1e-6);
    UT_ASSERT(heli_height(&W.heli) < 3.0);
    UT_NEAR(W.geo_lat, 33.942501, 1e-9);
    ig_geo_to_geo(&o, W.heli.pos[0], W.heli.pos[1], &lat, &lon);
    UT_NEAR(lat, 33.935556, 1e-7); /* the aircraft stands on the threshold */
    UT_NEAR(lon, -118.422089, 1e-7);
    /* hover and cruise resets start above the spot */
    geo_start_reset(&W, TMP_SPOTS, HELI_RESET_HOVER);
    UT_NEAR(W.heli.pos[0], sp->n, 1e-9);
    UT_NEAR(heli_height(&W.heli), HELI_HOVER_HEIGHT, 1e-6);
    geo_start_reset(&W, TMP_SPOTS, HELI_RESET_CRUISE);
    UT_NEAR(W.heli.pos[1], sp->e, 1e-9);
    UT_NEAR(heli_height(&W.heli), HELI_CRUISE_HEIGHT, 1e-6);
    /* a start command that names no place gets the spot, and its heading unless it gives one */
    UT_ASSERT(geo_start_rewrite(&W, TMP_SPOTS, "start ground_run", line, sizeof(line)));
    printf("    start ground_run at KLAX: %s\n", line);
    UT_ASSERT(strncmp(line, "start ground_run n=-7", 21) == 0 && strstr(line, " e=-1299.") != NULL && strstr(line, " hdg=83.0") != NULL);
    UT_ASSERT(sim_command(&W, line));
    UT_NEAR(W.heli.pos[0], sp->n, 0.06);
    UT_ASSERT(geo_start_rewrite(&W, TMP_SPOTS, "start ground hdg=250", line, sizeof(line)));
    UT_ASSERT(strstr(line, "hdg=250 n=-7") != NULL && strstr(line, "hdg=83") == NULL);
    UT_ASSERT(geo_start_rewrite(&W, TMP_SPOTS, "start air height=100 speed=30", line, sizeof(line)));
    UT_ASSERT(sim_command(&W, line));
    UT_NEAR(W.heli.pos[1], sp->e, 0.06);
    /* a start that names a place, and other commands: as they are */
    UT_ASSERT(!geo_start_rewrite(&W, TMP_SPOTS, "start ground n=10 e=20", line, sizeof(line)));
    UT_ASSERT(strcmp(line, "start ground n=10 e=20") == 0);
    UT_ASSERT(!geo_start_rewrite(&W, TMP_SPOTS, "start ground_run e=5", line, sizeof(line)));
    UT_ASSERT(!geo_start_rewrite(&W, TMP_SPOTS, "sim reset ground", line, sizeof(line)));
    UT_ASSERT(!geo_start_rewrite(&W, TMP_SPOTS, "starter", line, sizeof(line)));
    geo_start_say(&W, TMP_SPOTS);
    UT_ASSERT(strstr(W.ev[(W.ev_count - 1u) % WORLD_EVENTS].text, "Start spot KLAX RWY 7L: 1") != NULL);
    UT_ASSERT(strstr(W.ev[(W.ev_count - 1u) % WORLD_EVENTS].text, "m west of the airport reference point, heading 083") != NULL ||
              strstr(W.ev[(W.ev_count - 1u) % WORLD_EVENTS].text, "m south-west of the airport reference point, heading 083") != NULL);
    /* 31 m from the reference point is no longer the airport: no spot, a reset at the origin */
    UT_ASSERT(sim_command(&W, "geo origin 33.9427800 -118.4079970 38.1 near"));
    sp = geo_start_spot(&W, TMP_SPOTS);
    UT_ASSERT(!sp->found);
    geo_start_reset(&W, TMP_SPOTS, HELI_RESET_GROUND);
    UT_NEAR(hypot(W.heli.pos[0], W.heli.pos[1]), 0.0, 1e-9);
    UT_ASSERT(!geo_start_rewrite(&W, TMP_SPOTS, "start ground", line, sizeof(line)));
    /* a helipad line, a runway end chosen in the launcher (not the reference point), no table */
    UT_ASSERT(sim_command(&W, "geo origin 32.868401 -117.142998 145.4 KNKX"));
    UT_ASSERT(geo_start_spot(&W, TMP_SPOTS)->found && strcmp(geo_start_spot(&W, TMP_SPOTS)->name, "KNKX H 1") == 0);
    UT_ASSERT(sim_command(&W, "geo origin 33.935556 -118.422089 38.1 KLAX RWY 7L"));
    UT_ASSERT(!geo_start_spot(&W, TMP_SPOTS)->found);
    UT_ASSERT(sim_command(&W, "geo origin 33.9425010 -118.4079970 38.1 KLAX"));
    UT_ASSERT(!geo_start_spot(&W, "no_such_table.csv")->found);
    UT_ASSERT(sim_command(&W, "geo origin 33.9425011 -118.4079970 38.1 KLAX"));
    UT_ASSERT(!geo_start_spot(&W, "")->found);
    remove(TMP_SPOTS);
}

void suite_terrain(void);
void suite_terrain(void)
{
    static const ut_case_t cases[] = {
        { "no grid: flat ground at 0", t_flat_without_grid },
        { "bilinear heights, slopes and edges", t_bilinear_lookup },
        { "image generator ground correction", t_ig_correction },
        { "grid file, origin elevation and search", t_file_and_search },
        { "several grids for one origin", t_patches },
        { "the grid files of an origin, in name order", t_patch_files },
        { "an uploaded route against the grids", t_route_coverage },
        { "start location: kept origin, else KSEA", t_geo_start },
        { "start spot: an airport's runway end or helipad, never its reference point", t_geo_spot },
    };
    (void)ut_run("Simulator terrain", cases, UT_COUNT(cases));
}
