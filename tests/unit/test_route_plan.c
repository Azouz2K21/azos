/**
 * @file test_route_plan.c
 * @brief Unit tests of the simulator's flight planning (sim/route_plan.c), the terrain corridor
 *        it reads (sim/terrain.c terrain_corridor), the upload with minimum safe altitudes
 *        (sim/mission.c, `route terrain on`) and the terrain-building job (sim/terrain_job.c,
 *        `terrain build`) against terrain made in memory and a stand-in for the terrain tool: no
 *        network, no elevation data. The simulator is test equipment: its requirements are
 *        TE-PLAN-* in docs/design/mission-planning.md, not HLRs.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "commands.h"
#include "drivetrain.h"
#include "mission.h"
#include "route_plan.h"
#include "terrain.h"
#include "terrain_job.h"
#include "ut.h"
#include "world.h"

#ifdef _WIN32
#include <direct.h>
#include <windows.h>
#define RMDIR(p) _rmdir(p)
#define MKDIR(p) _mkdir(p)
#define SLEEP_MS(ms) Sleep(ms)
#define PUTENV(k, v) _putenv_s(k, v)
#else
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#define RMDIR(p) rmdir(p)
#define MKDIR(p) mkdir(p, 0777)
#define SLEEP_MS(ms) sleep_ms(ms)
#define PUTENV(k, v) setenv(k, v, 1)

/** Wait some milliseconds (nanosleep: usleep is not in POSIX.1-2008). */
static void sleep_ms(int ms)
{
    struct timespec ts;
    ts.tv_sec = ms / 1000;
    ts.tv_nsec = (long)(ms % 1000) * 1000000L;
    (void)nanosleep(&ts, NULL);
}
#endif

#define TMP_DIR "ut_plan_tmp"
#define STUB TMP_DIR "/stub_tool.py"

/* The test ground: 200 m spacing, 20 km south to 20 km north and 10 km west to 70 km east of the
   origin, flat at the origin's elevation but for the hills the tests put on it. */
#define G_SP 200.0
#define G_N0 (-20000.0)
#define G_E0 (-10000.0)
#define G_NX 401 /* east */
#define G_NY 201 /* north */

static world_t W;
static float g_h[G_NX * G_NY];

static int has_event(const char *text)
{
    uint32_t i;
    for (i = 0u; i < WORLD_EVENTS; i++) {
        if (strstr(W.ev[i].text, text) != NULL) return 1;
    }
    return 0;
}

static void ground_flat(void)
{
    memset(g_h, 0, sizeof(g_h));
}

/** A hill with a flat top of 600 m by 600 m at height h, centred north and east of the origin. */
static void hill(double n, double e, float h)
{
    int r0 = (int)lround((n - G_N0) / G_SP), c0 = (int)lround((e - G_E0) / G_SP), r, c;
    for (r = r0 - 1; r <= r0 + 1; r++) {
        for (c = c0 - 1; c <= c0 + 1; c++) g_h[r * G_NX + c] = h;
    }
}

/** The world on the ground at the origin, field elevation 100 m, over the test ground. */
static void world_on(int nx)
{
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "env elev 100"));
    UT_ASSERT(terrain_set(&W.terrain, nx, G_NY, G_SP, G_N0, G_E0, g_h));
    world_reset(&W, HELI_RESET_GROUND);
}

/* ---- The corridor ----------------------------------------------------------------------------- */

static void t_corridor(void)
{
    terrain_t t;
    terrain_corridor_t c;
    ground_flat();
    hill(5000.0, 20000.0, 500.0f);  /* 5 km left of the line: inside 8 km */
    hill(-9000.0, 30000.0, 900.0f); /* 9 km right of it: outside */
    hill(0.0, 46000.0, 700.0f);     /* 6 km beyond its end: inside only with the round of the end */
    g_h[(100 - 20) * G_NX + 150] = -40.0f; /* a pit 4 km right of the line, 20 km along */
    terrain_init(&t);
    UT_ASSERT(terrain_set(&t, G_NX, G_NY, G_SP, G_N0, G_E0, g_h));
    terrain_corridor(&t, 0.0, 0.0, 0.0, 40000.0, 8000.0, 60.0, false, &c);
    UT_ASSERT(c.samples > 100000);
    UT_EQ(c.covered, c.samples);
    UT_NEAR(c.h_max, 500.0, 1e-6);
    UT_ASSERT(fabs(c.n_max - 5000.0) <= 200.0 && fabs(c.e_max - 20000.0) <= 200.0);
    UT_ASSERT(c.h_min < -20.0 && c.h_min >= -40.0);
    /* the rounds at the ends take in what is within the half width of an end */
    terrain_corridor(&t, 0.0, 0.0, 0.0, 40000.0, 8000.0, 60.0, true, &c);
    UT_NEAR(c.h_max, 700.0, 1e-6);
    UT_EQ(c.covered, c.samples);
    /* a wider corridor finds the hill 9 km away */
    terrain_corridor(&t, 0.0, 0.0, 0.0, 40000.0, 10000.0, 60.0, false, &c);
    UT_NEAR(c.h_max, 900.0, 1e-6);
    /* a point: the round alone */
    terrain_corridor(&t, 4000.0, 20000.0, 4000.0, 20000.0, 2000.0, 60.0, true, &c);
    UT_NEAR(c.h_max, 500.0, 1e-6);
    UT_ASSERT(c.samples > 1000);
    /* beyond the grid nothing has a height, and the count says how much */
    terrain_corridor(&t, 0.0, 40000.0, 0.0, 100000.0, 8000.0, 60.0, false, &c);
    UT_ASSERT(c.covered > 0 && c.covered < c.samples);
    UT_NEAR((double)c.covered / (double)c.samples, 0.5, 0.02); /* the grid ends 70 km east */
    terrain_corridor(&t, 0.0, 200000.0, 0.0, 240000.0, 8000.0, 60.0, false, &c);
    UT_EQ(c.covered, 0);
    UT_NEAR(c.h_max, 0.0, 0.0);
    terrain_free(&t);
    /* no grid at all */
    terrain_init(&t);
    terrain_corridor(&t, 0.0, 0.0, 0.0, 40000.0, 8000.0, 60.0, false, &c);
    UT_EQ(c.covered, 0);
    UT_ASSERT(c.samples > 0);
    terrain_free(&t);
}

/* ---- Minimum safe altitudes -------------------------------------------------------------------- */

static void t_plan_msa(void)
{
    const route_plan_t *p = &W.mis.plan;
    char js[8192];
    ground_flat();
    hill(5000.0, 20000.0, 500.0f);
    world_on(G_NX);
    /* 40 km east at 300 m above the field (400 m above mean sea level), then down to land */
    UT_ASSERT(sim_command(&W, "route clear"));
    UT_ASSERT(sim_command(&W, "route add 0 40000 300 50 flyby"));
    UT_ASSERT(sim_command(&W, "route add 0 60000 300 50 flyby"));
    UT_ASSERT(sim_command(&W, "route add 0 63000 0 30 land"));
    UT_ASSERT(sim_command(&W, "route plan 41"));
    UT_ASSERT(p->valid);
    UT_EQ(p->token, 41);
    UT_EQ(p->n, 3);
    UT_ASSERT(p->terrain && p->covered && !p->safe);
    /* leg 1: the hill of 500 m (600 m above mean sea level) 5 km from the track, in ground whose
       relief is under 900 m: 300 m above it */
    UT_ASSERT(p->leg[0].has_msa && !p->leg[0].mountainous);
    UT_NEAR(p->leg[0].terrain, 600.0, 1e-6);
    UT_NEAR(p->leg[0].clearance, 300.0, 1e-9);
    UT_NEAR(p->leg[0].msa, 900.0, 1e-9);
    UT_ASSERT(p->leg[0].low);
    UT_NEAR(p->leg[0].cover, 1.0, 1e-9);
    UT_NEAR(p->leg[0].level, 400.0, 1e-6);
    UT_ASSERT(fabs(p->leg[0].t_n - 5000.0) <= 200.0 && fabs(p->leg[0].t_e - 20000.0) <= 200.0);
    /* leg 2 over flat ground: 300 m above the field; the leg to the landing point has none */
    UT_ASSERT(p->leg[1].has_msa && !p->leg[1].low);
    UT_NEAR(p->leg[1].msa, 400.0, 1e-9);
    UT_ASSERT(p->leg[2].land && !p->leg[2].has_msa);
    UT_EQ(p->worst, 0);
    UT_NEAR(p->short_m, 500.0, 1e-6);
    UT_NEAR(p->msa_max, 900.0, 1e-9);
    UT_NEAR(p->dist_m, 63000.0, 1.0);
    /* the report */
    UT_ASSERT(route_plan_json(p, js, sizeof(js)) > 100u);
    UT_ASSERT(strstr(js, "\"token\":41") != NULL && strstr(js, "\"safe\":false") != NULL);
    UT_ASSERT(strstr(js, "\"msa\":900,\"terrain\":600") != NULL && strstr(js, "\"worst\":0,\"short\":500") != NULL);
    UT_ASSERT(strstr(js, "\"msa\":null") != NULL); /* the landing leg */
    /* flown at 900 m the route is safe; a second leg entered from 900 m and flown at 400 m too */
    UT_ASSERT(sim_command(&W, "route clear"));
    UT_ASSERT(sim_command(&W, "route add 0 40000 800 50 flyby"));
    UT_ASSERT(sim_command(&W, "route add 0 60000 300 50 flyby"));
    UT_ASSERT(sim_command(&W, "route add 0 63000 0 30 land"));
    UT_ASSERT(sim_command(&W, "route plan"));
    UT_ASSERT(p->safe && p->worst < 0);
    UT_ASSERT(!p->leg[0].low && !p->leg[1].low);
    /* a leg entered below its minimum is low although its end is above: the step climb must be
       made on the leg before */
    UT_ASSERT(sim_command(&W, "route clear"));
    UT_ASSERT(sim_command(&W, "route add 0 10000 300 50 flyby")); /* its end is 11 km from the hill */
    UT_ASSERT(sim_command(&W, "route add 0 40000 800 50 flyby"));
    UT_ASSERT(sim_command(&W, "route plan"));
    UT_ASSERT(!p->safe);
    UT_ASSERT(!p->leg[0].low && p->leg[1].low);
    UT_NEAR(p->leg[1].entry, 400.0, 1e-6);
    UT_EQ(p->worst, 1);

    /* mountains: relief above 900 m gives 600 m, where it is */
    ground_flat();
    hill(-3000.0, 20000.0, 1500.0f);
    world_on(G_NX);
    UT_ASSERT(sim_command(&W, "route clear"));
    UT_ASSERT(sim_command(&W, "route add 0 40000 300 50 flyby"));
    UT_ASSERT(sim_command(&W, "route add 0 60000 300 50 flyby"));
    UT_ASSERT(sim_command(&W, "route plan"));
    UT_ASSERT(p->leg[0].has_msa && p->leg[0].mountainous);
    UT_NEAR(p->leg[0].clearance, 600.0, 1e-9);
    UT_NEAR(p->leg[0].msa, 100.0 + 1500.0 + 600.0, 1e-9);
    /* the round of the corridor at the waypoint between the two legs: the second leg's begins
       8 km before the waypoint, 12 km from the hill, and its ground is flat */
    UT_ASSERT(p->leg[1].has_msa && !p->leg[1].mountainous);
    UT_NEAR(p->leg[1].msa, 400.0, 1e-9);

    /* grids that do not hold the corridor: no minimum, and the plan says which leg */
    ground_flat();
    world_on(G_NX);
    UT_ASSERT(sim_command(&W, "route clear"));
    UT_ASSERT(sim_command(&W, "route add 0 40000 300 50 flyby"));
    UT_ASSERT(sim_command(&W, "route add 0 90000 300 50 flyby")); /* the ground ends 70 km east */
    UT_ASSERT(sim_command(&W, "route plan"));
    UT_ASSERT(p->leg[0].has_msa && !p->leg[1].has_msa);
    UT_ASSERT(p->leg[1].cover > 0.3 && p->leg[1].cover < 0.8);
    UT_ASSERT(!p->covered && !p->safe);
    /* without any grid the plan is not covered either */
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "route clear"));
    UT_ASSERT(sim_command(&W, "route add 0 40000 300 50 flyby"));
    UT_ASSERT(sim_command(&W, "route plan 3"));
    UT_ASSERT(p->valid && !p->terrain && !p->covered);
    /* no route: no plan */
    UT_ASSERT(sim_command(&W, "route clear"));
    UT_ASSERT(sim_command(&W, "route plan"));
    UT_ASSERT(!p->valid);
    UT_EQ(route_plan_json(p, js, sizeof(js)), 4u);
    UT_ASSERT(strcmp(js, "null") == 0);
    UT_ASSERT(!sim_command(&W, "route plan x"));
    UT_ASSERT(!sim_command(&W, "route terrain maybe"));
}

/* ---- The first leg starts where the aircraft stands -------------------------------------------- */

static void t_plan_from_aircraft(void)
{
    const route_plan_t *p = &W.mis.plan;
    ground_flat();
    hill(11000.0, 3000.0, 400.0f); /* 11 km north of the origin's track east: outside its corridor */
    world_on(G_NX);
    UT_ASSERT(sim_command(&W, "route clear"));
    UT_ASSERT(sim_command(&W, "route add 0 40000 300 50 flyby"));
    UT_ASSERT(sim_command(&W, "route plan"));
    UT_NEAR(p->leg[0].msa, 400.0, 1e-9);
    UT_NEAR(p->leg[0].len_m, 40000.0, 1.0);
    /* the aircraft on a spot 3 km north of the origin: the first leg, and its corridor, start
       there, and the hill is 8 km from it */
    UT_ASSERT(sim_command(&W, "start ground n=3000 e=0 hdg=90"));
    UT_ASSERT(sim_command(&W, "route plan"));
    UT_NEAR(p->leg[0].len_m, hypot(3000.0, 40000.0), 1.0);
    UT_NEAR(p->leg[0].msa, 100.0 + 400.0 + 300.0, 1e-9);
    UT_NEAR(p->leg[0].entry, 100.0, 3.0); /* the altitude of the aircraft on the ground */
}

/* ---- Climb-out, descent and performance -------------------------------------------------------- */

/** The world over the test ground with a route of two legs at 600 m above the field and the
    landing leg, planned. */
static void profile_route(void)
{
    world_on(G_NX);
    UT_ASSERT(sim_command(&W, "route clear"));
    UT_ASSERT(sim_command(&W, "route add 0 40000 600 50 flyby"));
    UT_ASSERT(sim_command(&W, "route add 0 60000 600 50 flyby"));
    UT_ASSERT(sim_command(&W, "route add 0 63000 0 30 land"));
    UT_ASSERT(sim_command(&W, "route plan"));
}

static void t_plan_profiles(void)
{
    const route_plan_t *p = &W.mis.plan;
    ground_flat();
    profile_route();
    UT_ASSERT(p->safe);
    /* the climb at the flight management's rate: 4 m/s at 50 m/s, 8 %; 600 m take 7.5 km, of
       which the stretch below the minimum (400 m: 300 m of climb) is 3.75 km */
    UT_NEAR(p->climb_grad, 0.08, 1e-6);
    UT_NEAR(p->leg[0].climb_m, 7500.0, 50.0); /* from the aircraft's own altitude on its skids */
    UT_ASSERT(!p->leg[0].climb_short);
    UT_ASSERT(p->climb.done && p->climb.margin > 0.0);
    UT_NEAR(p->climb.len_km, 3.75, 0.3);
    UT_ASSERT(p->descent.done && p->descent.margin > 0.0);
    /* a hill in the climb-out, 2 km from the departure and 250 m high: the climb is at 160 m there */
    hill(0.0, 2000.0, 250.0f);
    profile_route();
    UT_ASSERT(p->climb.done && p->climb.margin < -50.0);
    UT_NEAR(p->climb.terrain, 350.0, 1e-6);
    UT_ASSERT(p->climb.at_km > 1.0 && p->climb.at_km < 3.0);
    /* and one under the approach path, 1.5 km before the landing point and 200 m high */
    ground_flat();
    hill(0.0, 61400.0, 200.0f);
    profile_route();
    UT_ASSERT(p->climb.margin > 0.0);
    UT_ASSERT(p->descent.done && p->descent.margin < 0.0);
    UT_NEAR(p->descent.terrain, 300.0, 1e-6);
    /* the go-around terrain minimum (HLR-FCS-343): the highest terrain under any racetrack plus
       RPL_GA_CLR_M, rounded up. Level ground: the field's 100 m. The racetrack in RPL_GA_WIND_MS
       reaches twice its radius (534 m) and the margin to the side of the final */
    ground_flat();
    profile_route();
    UT_ASSERT(p->ga_done);
    UT_NEAR(p->ga_terrain, 100.0, 1e-6);
    UT_NEAR(p->ga_msa, 150.0, 1e-6);
    UT_NEAR(p->ga_half_m, 2.0 * (double)fcs_fms_ga_radius((float)RPL_GA_WIND_MS) + (double)PLN_MARGIN, 1e-6);
    UT_NEAR(p->ga_half_m, 1093.0, 1.0);
    /* a hill 1 km beside the landing point, 1 km beyond it (the racetrack's first turn): 233 m */
    hill(-1000.0, 64000.0, 233.0f);
    profile_route();
    UT_ASSERT(p->ga_done);
    UT_NEAR(p->ga_terrain, 333.0, 1e-6);
    UT_NEAR(p->ga_msa, 390.0, 1e-6);
    /* the same hill 1.6 km beside the final, beyond any racetrack: not counted */
    ground_flat();
    hill(-1600.0, 64000.0, 233.0f);
    profile_route();
    UT_NEAR(p->ga_terrain, 100.0, 1e-6);
    /* a leg too short for its climb */
    ground_flat();
    world_on(G_NX);
    UT_ASSERT(sim_command(&W, "route clear"));
    UT_ASSERT(sim_command(&W, "route add 0 5000 600 50 flyby"));
    UT_ASSERT(sim_command(&W, "route add 0 40000 600 50 flyby"));
    UT_ASSERT(sim_command(&W, "route plan"));
    UT_ASSERT(p->leg[0].climb_short && !p->leg[1].climb_short);

    /* performance from the helicopter model at the mass on board: the hover out of ground effect
       and a 50 m/s cruise have power in hand at the field's 15 deg C; 78 m/s at low level, near
       the never-exceed speed, takes more than the transmission's limit (75 m/s is within it, as
       the type's 137 kt at maximum continuous power says), and the plan says which speed does not */
    UT_ASSERT(p->hover_dep.done && p->hover_dep.trim);
    UT_ASSERT(p->hover_dep.margin > 5.0 && p->hover_dep.margin < 50.0);
    UT_ASSERT(p->hover_dep.power_kw > 300.0 && p->hover_dep.power_kw < p->hover_dep.avail_kw);
    UT_ASSERT(p->leg[1].cruise.done && p->leg[1].cruise.trim && p->leg[1].cruise.margin > 5.0);
    UT_ASSERT(p->leg[1].cruise.ff_kgh > 100.0 && p->leg[1].cruise.ff_kgh < 400.0);
    UT_ASSERT(p->climb_top.done && p->climb_top.trim);
    UT_ASSERT(p->climb_top.power_kw > p->leg[1].cruise.power_kw); /* climbing takes more */
    UT_ASSERT(p->climb_low.done && p->climb_low.trim && p->climb_low.margin > 5.0);
    UT_NEAR(p->climb_low.tas, 50.0, 1e-6);
    UT_NEAR(p->climb_spd, 50.0, 1e-9);
    UT_ASSERT(p->perf_ok);
    UT_NEAR(p->spd_ok, 0.0, 0.0);
    UT_NEAR(p->mass_kg, 2700.0, 300.0);
    UT_ASSERT(sim_command(&W, "route clear"));
    UT_ASSERT(sim_command(&W, "route add 0 40000 600 78 flyby"));
    UT_ASSERT(sim_command(&W, "route plan"));
    UT_ASSERT(!p->perf_ok);
    UT_ASSERT(p->leg[0].cruise.margin < 5.0);
    UT_ASSERT(p->spd_ok >= 30.0 && p->spd_ok <= 75.0);
    /* the climb is at the FMS's climb speed whatever the cruise's: 4 m/s at 50 m/s, 8 %, with
       power in hand at the departure and at the top */
    UT_NEAR(p->climb_grad, 0.08, 1e-6);
    UT_NEAR(p->climb_spd, 50.0, 1e-9);
    UT_NEAR(p->climb_top.tas, 50.0, 1e-6);
    UT_ASSERT(p->climb_low.trim && p->climb_low.margin > 5.0 && p->climb_top.margin > 5.0);
    UT_NEAR(p->leg[0].climb_m, 7500.0, 50.0);
    /* hot and high: less power in hand in the hover than at the field in the cold */
    {
        double cold = p->hover_dep.margin;
        UT_ASSERT(sim_command(&W, "env elev 2000"));
        UT_ASSERT(sim_command(&W, "env temp 30"));
        world_reset(&W, HELI_RESET_GROUND);
        UT_ASSERT(sim_command(&W, "route plan"));
        UT_ASSERT(p->hover_dep.margin < cold - 5.0);
        UT_NEAR(p->oat_c, 30.0, 1e-9);
    }
}

/* ---- Fuel -------------------------------------------------------------------------------------- */

static void t_plan_fuel(void)
{
    const route_plan_t *p = &W.mis.plan;
    const plan_fuel_t *f = &p->fuel;
    char js[8192];
    double calm, onboard;
    ground_flat();
    profile_route(); /* 40 km and 20 km at 50 m/s and 700 m, 3 km at 30 m/s to the landing */
    UT_ASSERT(f->done);
    /* the take-off: 3 minutes at the hover's fuel flow; the landing: the leg and 2 minutes of hover */
    UT_NEAR(f->taxi_kg, p->hover_dep.ff_kgh * 180.0 / 3600.0, 1e-6);
    UT_NEAR(f->app_kg, p->leg[1].cruise.ff_kgh * 100.0 / 3600.0 + p->hover_dest.ff_kgh * 120.0 / 3600.0, 1e-6);
    /* a level leg: its cruise's fuel flow for its length over its speed */
    UT_NEAR(p->leg[1].fuel_kg, p->leg[1].cruise.ff_kgh * 400.0 / 3600.0, 1e-6);
    /* the first leg climbs 600 m in 150 s: more than its cruise alone, by less than 5 kg */
    UT_ASSERT(p->leg[0].fuel_kg > p->leg[0].cruise.ff_kgh * 800.0 / 3600.0 + 0.1);
    UT_ASSERT(p->leg[0].fuel_kg < p->leg[0].cruise.ff_kgh * 800.0 / 3600.0 + 5.0);
    UT_NEAR(f->trip_kg, p->leg[0].fuel_kg + p->leg[1].fuel_kg, 1e-9);
    /* the final reserve: 30 minutes at the last cruise's fuel flow (14 CFR 91.167, helicopters) */
    UT_NEAR(f->reserve_min, 30.0, 1e-9);
    UT_NEAR(f->reserve_kg, p->leg[1].cruise.ff_kgh * 0.5, 1e-6);
    UT_NEAR(f->required_kg, f->taxi_kg + f->trip_kg + f->app_kg + f->reserve_kg, 1e-9);
    /* on board: the simulator's tanks less the unusable fuel */
    onboard = drivetrain_fuel(&W.dt) - 3.0;
    UT_NEAR(f->onboard_kg, onboard, 1e-6);
    UT_ASSERT(onboard > 500.0);
    UT_NEAR(f->margin_kg, onboard - f->required_kg, 1e-9);
    UT_NEAR(f->landing_kg, onboard - f->taxi_kg - f->trip_kg - f->app_kg, 1e-9);
    UT_NEAR(f->time_s, 180.0 + 800.0 + 400.0 + 100.0 + 120.0, 1e-6);
    UT_ASSERT(f->ok);
    UT_ASSERT(f->required_kg > 150.0 && f->required_kg < 260.0); /* 63 km and the reserve */
    UT_ASSERT(route_plan_json(p, js, sizeof(js)) > 100u);
    UT_ASSERT(strstr(js, "\"fuel\":{\"taxi\":") != NULL && strstr(js, "\"reserve_min\":30,\"ok\":true}") != NULL);
    calm = f->trip_kg;
    /* a headwind: the same ground speed takes more airspeed, and more fuel */
    UT_ASSERT(sim_command(&W, "env wind 90 12 0"));
    UT_ASSERT(sim_command(&W, "route plan"));
    UT_ASSERT(p->leg[1].cruise.tas > 61.0);
    UT_ASSERT(f->trip_kg > calm + 2.0);
    UT_ASSERT(sim_command(&W, "env wind 90 0 0"));
    /* 150 kg on board: short, and the plan says by how much */
    UT_ASSERT(sim_command(&W, "env fuel 150"));
    UT_ASSERT(sim_command(&W, "route plan"));
    UT_NEAR(f->onboard_kg, 147.0, 0.5);
    UT_ASSERT(!f->ok && f->margin_kg < 0.0);
    UT_NEAR(f->margin_kg, 147.0 - f->required_kg, 0.5);
    UT_ASSERT(f->landing_kg > 0.0 && f->landing_kg < f->reserve_kg); /* it gets there, into the reserve */
    UT_ASSERT(route_plan_json(p, js, sizeof(js)) > 100u);
    UT_ASSERT(strstr(js, "\"ok\":false}") != NULL);
}

/* ---- Upload with minimum safe altitudes -------------------------------------------------------- */

static void t_upload_msa(void)
{
    uint32_t id;
    char js[SIM_MISSION_JSON_MAX];
    ground_flat();
    hill(5000.0, 20000.0, 500.0f);
    world_on(G_NX);
    UT_ASSERT(!W.mis.msa_on); /* off until asked for: routes go up as they always did */
    UT_ASSERT(sim_command(&W, "route clear"));
    UT_ASSERT(sim_command(&W, "route add 0 40000 300 50 flyby"));
    UT_ASSERT(sim_command(&W, "route add 0 60000 300 50 flyby"));
    UT_ASSERT(sim_command(&W, "route add 0 63000 0 30 land"));
    UT_ASSERT(sim_command(&W, "route activate"));
    UT_EQ(W.mis.up.wpt[0].msa_cm, HAL_ROUTE_MSA_NONE);
    /* on: every en-route leg carries its minimum, the landing point the go-around terrain minimum
       (level ground there: 100 m + RPL_GA_CLR_M), under the route's CRC */
    UT_ASSERT(sim_command(&W, "route terrain on"));
    UT_ASSERT(W.mis.msa_on);
    id = W.mis.up.id;
    UT_ASSERT(sim_command(&W, "route activate"));
    UT_EQ(W.mis.up.id, id + 1u);
    UT_EQ(W.mis.up.wpt[0].msa_cm, 90000);
    UT_EQ(W.mis.up.wpt[1].msa_cm, 40000);
    UT_EQ(W.mis.up.wpt[2].msa_cm, 15000);
    UT_NEAR(W.mis.loc.wpt[0].msa, 900.0, 1e-9);
    UT_ASSERT(has_event("leg 1 is 500 m below its minimum safe altitude 900 m (terrain 600 m + 300 m)"));
    UT_ASSERT(W.mis.up_plan.valid && W.mis.up_plan.worst == 0);
    UT_ASSERT(sim_mission_json(&W, js, sizeof(js)) > 0u);
    UT_ASSERT(strstr(js, "\"terrain_check\":true") != NULL);
    UT_ASSERT(strstr(js, "\"plan\":{\"token\":") != NULL);
    UT_ASSERT(strstr(js, "\"terrain_job\":{\"state\":\"idle\"") != NULL);
    /* a corridor the grids do not hold: not uploaded, and the lanes keep the route they have */
    UT_ASSERT(sim_command(&W, "route clear"));
    UT_ASSERT(sim_command(&W, "route add 0 90000 300 50 flyby"));
    id = W.mis.up.id;
    UT_ASSERT(!sim_command(&W, "route activate"));
    UT_EQ(W.mis.up.id, id);
    UT_ASSERT(has_event("Route not uploaded: the terrain grids hold"));
    /* off again: uploaded without minima */
    UT_ASSERT(sim_command(&W, "route terrain off"));
    UT_ASSERT(sim_command(&W, "route activate"));
    UT_EQ(W.mis.up.id, id + 1u);
    UT_EQ(W.mis.up.wpt[0].msa_cm, HAL_ROUTE_MSA_NONE);
    /* on, with the go-around's area off the grids (the landing point 300 m inside their east
       edge): the route goes up, its landing point with none (the go-around's terrain not checked) */
    UT_ASSERT(sim_command(&W, "route terrain on"));
    UT_ASSERT(sim_command(&W, "route clear"));
    UT_ASSERT(sim_command(&W, "route add 0 40000 300 50 flyby"));
    UT_ASSERT(sim_command(&W, "route add 0 69700 0 30 land"));
    UT_ASSERT(sim_command(&W, "route activate"));
    UT_EQ(W.mis.up.id, id + 2u);
    UT_EQ(W.mis.up.wpt[0].msa_cm, 90000);
    UT_EQ(W.mis.up.wpt[1].msa_cm, HAL_ROUTE_MSA_NONE);
    UT_ASSERT(!W.mis.up_plan.ga_done);
}

/* ---- The terrain-building job ------------------------------------------------------------------ */

static void write_stub(const char *body)
{
    FILE *f = fopen(STUB, "w");
    UT_ASSERT(f != NULL);
    if (f == NULL) return;
    fputs("import sys, time\n"
          "log = sys.argv[sys.argv.index('--log') + 1]\n"
          "route = [a for a in sys.argv if a.startswith('--route=')][0]\n"
          "def say(s):\n"
          "    with open(log, 'a') as f:\n"
          "        f.write(s + '\\n')\n", f);
    fputs(body, f);
    fclose(f);
}

/** Poll the job until it is no longer running (at most 60 s). true when it finished well. */
static bool job_wait(terrain_job_t *j)
{
    bool done = false;
    int i;
    for (i = 0; i < 1200 && j->state == TJ_RUNNING; i++) {
        SLEEP_MS(50);
        if (terrain_job_poll(j)) done = true;
    }
    return done;
}

static void t_terrain_job(void)
{
    terrain_job_t j;
    char cmd[TJ_CMD_LEN], js[512];
    (void)MKDIR(TMP_DIR);
    /* the lines of the tool */
    terrain_job_init(&j);
    UT_EQ(j.state, TJ_IDLE);
    terrain_job_line(&j, "PROGRESS 3 63 patch 4 of 63, 31 tiles downloaded");
    UT_EQ(j.done, 3);
    UT_EQ(j.total, 63);
    UT_ASSERT(strcmp(j.text, "patch 4 of 63, 31 tiles downloaded") == 0);
    terrain_job_line(&j, "  KLAX: row 100 of 334"); /* the tool's own messages: not ours */
    terrain_job_line(&j, "PROGRESS 70 63 too many");
    terrain_job_line(&j, "PROGRESS x");
    UT_EQ(j.done, 3);
    UT_ASSERT(!j.saw_done);
    terrain_job_line(&j, "DONE 63 patches made, 0 already there, 543 km, 512 tiles downloaded");
    UT_ASSERT(j.saw_done);
    UT_ASSERT(strncmp(j.text, "63 patches made", 15) == 0);
    terrain_job_line(&j, "FAILED no network");
    UT_ASSERT(strcmp(j.text, "no network") == 0);
    j.text[2] = '"'; /* the text is another program's: nothing of it may end the JSON string */
    UT_ASSERT(terrain_job_json(&j, js, sizeof(js)) > 0u);
    UT_ASSERT(strstr(js, "{\"state\":\"idle\",\"done\":3,\"total\":63,\"text\":\"no network\",\"runs\":0}") != NULL);

    /* the command: the tool next to the ground-station folder, or the one the environment names */
    (void)PUTENV(TJ_ENV_TOOL, "");
    UT_ASSERT(terrain_job_cmdline(cmd, sizeof(cmd), "some/gs", "D:/cache", "34.0,-118.4/37.6,-122.3", "D:/cache/x.log") > 0u);
    UT_ASSERT(strstr(cmd, "\"some/gs/../tools/build_terrain.py\" --route=34.0,-118.4/37.6,-122.3 --out \"D:/cache\" "
                          "--progress --log \"D:/cache/x.log\"") != NULL);
    UT_EQ(terrain_job_cmdline(cmd, 40u, "some/gs", "D:/cache", "34.0,-118.4/37.6,-122.3", "x.log"), 0u);
    (void)PUTENV(TJ_ENV_TOOL, STUB);
    UT_ASSERT(terrain_job_cmdline(cmd, sizeof(cmd), "some/gs", "out", "1,2/3,4", "out/x.log") > 0u);
    UT_ASSERT(strstr(cmd, "\"" STUB "\" --route=1,2/3,4") != NULL);

    /* no folder: not started, and the job says why */
    UT_ASSERT(!terrain_job_start(&j, "", "", "1,2/3,4", 1.0, 2.0));
    UT_EQ(j.state, TJ_FAILED);
    UT_ASSERT(strstr(j.text, "no terrain folder") != NULL);

    /* a stand-in tool that reports two steps and finishes */
    write_stub("say('PROGRESS 0 2 patch 1 of 2')\n"
               "say('PROGRESS 1 2 patch 2 of 2')\n"
               "say('PROGRESS 2 2 done')\n"
               "say('DONE 2 patches made for ' + route)\n");
    UT_ASSERT(terrain_job_start(&j, "", TMP_DIR, "1.5,2.5/3.5,4.5", 1.5, 2.5));
    UT_EQ(j.state, TJ_RUNNING);
    UT_EQ(j.runs, 1);
    UT_ASSERT(!terrain_job_start(&j, "", TMP_DIR, "1.5,2.5/3.5,4.5", 1.5, 2.5)); /* one at a time */
    UT_EQ(j.state, TJ_RUNNING);
    UT_ASSERT(job_wait(&j));
    UT_EQ(j.state, TJ_DONE);
    UT_EQ(j.done, 2);
    UT_EQ(j.total, 2);
    UT_ASSERT(strcmp(j.text, "2 patches made for --route=1.5,2.5/3.5,4.5") == 0);
    UT_ASSERT(!terrain_job_poll(&j)); /* reported once */
    /* one that fails (no network), and one that dies without a word */
    write_stub("say('PROGRESS 0 2 patch 1 of 2')\n"
               "say('FAILED <urlopen error [Errno 11001] getaddrinfo failed>')\n"
               "sys.exit(1)\n");
    UT_ASSERT(terrain_job_start(&j, "", TMP_DIR, "1,2/3,4", 1.0, 2.0));
    UT_ASSERT(!job_wait(&j));
    UT_EQ(j.state, TJ_FAILED);
    UT_ASSERT(strstr(j.text, "getaddrinfo failed") != NULL);
    write_stub("sys.exit(3)\n");
    UT_ASSERT(terrain_job_start(&j, "", TMP_DIR, "1,2/3,4", 1.0, 2.0));
    UT_ASSERT(!job_wait(&j));
    UT_EQ(j.state, TJ_FAILED);
    UT_ASSERT(strstr(j.text, "exit status 3") != NULL);
    /* one that is stopped: only the process the job started */
    write_stub("say('PROGRESS 0 9 patch 1 of 9')\n"
               "time.sleep(60)\n"
               "say('DONE late')\n");
    UT_ASSERT(terrain_job_start(&j, "", TMP_DIR, "1,2/3,4", 1.0, 2.0));
    SLEEP_MS(300);
    (void)terrain_job_poll(&j);
    UT_EQ(j.state, TJ_RUNNING);
    terrain_job_cancel(&j);
    UT_EQ(j.state, TJ_FAILED);
    UT_ASSERT(strcmp(j.text, "stopped") == 0);
    terrain_job_cancel(&j); /* nothing running: nothing done */
    UT_EQ(j.runs, 4);

    /* `terrain build` in the simulator: the route from the origin, through where the aircraft
       stands when that is elsewhere, to the waypoints being entered; the status follows it */
    write_stub("say('PROGRESS 1 1 done')\n"
               "say('DONE built ' + route)\n");
    world_init(&W, "");
    W.terrain_dir[0] = (char)0;
    UT_ASSERT(!sim_command(&W, "terrain build")); /* no route */
    UT_ASSERT(has_event("Terrain not built: no route"));
    UT_ASSERT(sim_command(&W, "route clear"));
    UT_ASSERT(sim_command(&W, "route add 0 40000 300 50 flyby"));
    UT_ASSERT(!sim_command(&W, "terrain build")); /* no folder */
    UT_ASSERT(has_event("Terrain not built: no terrain folder is set"));
    snprintf(W.terrain_dir, sizeof(W.terrain_dir), "%s", TMP_DIR);
    UT_ASSERT(sim_command(&W, "start ground n=2000 e=-1500 hdg=90"));
    UT_ASSERT(sim_command(&W, "terrain build"));
    UT_EQ(W.tj.state, TJ_RUNNING);
    {
        double t = 0.0, lat, lon;
        char want[96];
        int i;
        for (i = 0; i < 1200 && W.tj.state == TJ_RUNNING; i++) {
            SLEEP_MS(50);
            t += 1.0;
            sim_terrain_poll(&W, t);
        }
        UT_EQ(W.tj.state, TJ_DONE);
        UT_ASSERT(has_event("Terrain built: built --route="));
        /* three points: the origin, the aircraft 2.5 km from it, the waypoint */
        snprintf(want, sizeof(want), "--route=%.6f,%.6f/", W.geo_lat, W.geo_lon);
        UT_ASSERT(strstr(W.tj.cmd, want) != NULL);
        world_geo_deg(&W, 2000.0, -1500.0, &lat, &lon);
        snprintf(want, sizeof(want), "/%.6f,%.6f/", lat, lon);
        UT_ASSERT(strstr(W.tj.cmd, want) != NULL);
        world_geo_deg(&W, 0.0, 40000.0, &lat, &lon);
        snprintf(want, sizeof(want), "/%.6f,%.6f --out", lat, lon);
        UT_ASSERT(strstr(W.tj.cmd, want) != NULL);
    }
    UT_ASSERT(!sim_command(&W, "terrain"));
    UT_ASSERT(!sim_command(&W, "terrain destroy"));
    UT_ASSERT(sim_command(&W, "terrain cancel"));
    (void)PUTENV(TJ_ENV_TOOL, "");
    remove(STUB);
    remove(TMP_DIR "/" TJ_LOG_NAME);
    (void)RMDIR(TMP_DIR);
}

void suite_route_plan(void)
{
    static const ut_case_t cases[] = {
        { "terrain corridor: highest ground, the rounds of the ends, what the grids hold", t_corridor },
        { "plan: minimum safe altitudes, mountainous ground, legs below, uncovered corridors", t_plan_msa },
        { "plan: the first leg starts where the aircraft stands", t_plan_from_aircraft },
        { "plan: climb-out and descent against the terrain, performance from the model", t_plan_profiles },
        { "plan: fuel required against the fuel on board, the reserve, the wind", t_plan_fuel },
        { "upload with minimum safe altitudes, refused without terrain data", t_upload_msa },
        { "terrain built by the simulator: progress, result, failure, stop (stand-in tool)", t_terrain_job },
    };
    (void)ut_run("Mission planning (simulator)", cases, UT_COUNT(cases));
}
