/**
 * @file test_obstacle_flights.c
 * @brief Closed-loop flights among the simulator's obstacles: the example scenarios load their
 *        obstacles and checks; a route flown with the planner not told of a wall ends in the
 *        wall (COLLISION event, crash, failed checks); a route to a landing point picked on the
 *        map ends with the landing check passed. The simulator is test equipment: its
 *        requirements are TE-OBS-* in docs/design/obstacles.md.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "commands.h"
#include "fcs_internal.h"
#include "mission.h"
#include "obstacles.h"
#include "scenario.h"
#include "ut.h"
#include "world.h"

void suite_obstacle_flights(void);

static world_t W;

static void run(double s)
{
    uint64_t n = (uint64_t)(s * WORLD_STEPS_PER_S + 0.5);
    while (n-- > 0u) {
        world_step(&W);
        sim_tick(&W);
    }
}

/** The event ring holds an event containing this text. */
static int has_event(const char *text)
{
    uint32_t i;
    for (i = 0u; i < WORLD_EVENTS; i++) {
        if (strstr(W.ev[i].text, text) != NULL) return 1;
    }
    return 0;
}

/** Run until the scenario's aircraft is released to the flight control system, then 1 s more. */
static void release(void)
{
    double t;
    for (t = 0.0; t < 20.0 && W.scn_t0 < 0.0; t += 0.25) run(0.25);
    UT_ASSERT(W.scn_t0 >= 0.0);
    run(1.0);
}

/** Collective in the detent, then the FMS button (as ENGAGE on the MISSION tab). */
static void engage(void)
{
    UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
    run(1.0);
    UT_ASSERT(sim_command(&W, "route engage"));
}

/** Fly until the aircraft crashes, the FMS reports LANDED, or tmax. */
static void fly_until_done(double tmax)
{
    double t;
    for (t = 0.0; t < tmax && !W.heli.crashed; t += 0.5) {
        run(0.5);
        if (W.lane[0].fcs.p0.fms.phase == FMS_LANDED && W.heli.wow) break;
    }
    run(1.0);
}

/**
 * The example scenarios: their obstacles, destination and checks; each is flown to the end with
 * the FMS engaged. A check that is not pending must pass; a pending one (its behaviour not built
 * yet) is reported only (docs/design/obstacles.md section 6).
 */
static void s_example_scenarios(void)
{
    static const char *const ids[] = { "obstacles_wall", "obstacles_tall_block", "obstacles_low_block",
                                       "obstacles_channel", "obstacles_narrow_channel" };
    static const uint8_t parts[] = { 1u, 1u, 1u, 2u, 2u };
    size_t i;
    uint8_t k;
    UT_ASSERT(scn_load_dir("scenarios") > 0);
    world_init(&W, "");
    for (i = 0u; i < sizeof(ids) / sizeof(ids[0]); i++) {
        const scenario_t *sc = scn_find(ids[i]);
        UT_ASSERT(sc != NULL);
        if (sc == NULL) continue;
        UT_ASSERT(strcmp(sc->category, "Obstacles") == 0);
        UT_EQ(sc->n_checks, 2);
        UT_ASSERT(sim_scenario_run(&W, sc));
        UT_EQ(W.obs.n, parts[i]);
        UT_EQ(W.obs.n_checks, 2);
        release();
        UT_ASSERT(W.mis.uploaded);
        UT_EQ(W.mis.obst_up.n, parts[i]);
        UT_NEAR(W.mis.loc.wpt[W.mis.loc.n - 1u].e, 2000.0, 1e-3);
        UT_ASSERT(!W.heli.crashed && !W.obs.collided);
        UT_EQ(W.obs.checks[1].res, OBS_RES_WAIT);
        engage();
        fly_until_done(300.0);
        for (k = 0u; k < W.obs.n_checks; k++) {
            const obs_check_t *c = &W.obs.checks[k];
            printf("    %s: %s %s%s: %s\n", ids[i], (c->kind == OBS_CHECK_LANDED) ? "landed" : "no_collision",
                   (c->res == OBS_RES_PASS) ? "PASS" : ((c->res == OBS_RES_FAIL) ? "FAIL" : "WAIT"),
                   c->pending ? " (pending)" : "", c->text);
            UT_ASSERT(c->pending || (c->res == OBS_RES_PASS));
        }
    }
}

/**
 * The wall scenario with the planner not told of the wall: the route is flown straight into
 * it. The collision model stops the aircraft at the wall: COLLISION event, crash, both checks
 * failed.
 */
static void s_wall_collision(void)
{
    const scenario_t *sc;
    UT_ASSERT(scn_load_dir("scenarios") > 0);
    sc = scn_find("obstacles_wall");
    UT_ASSERT(sc != NULL);
    if (sc == NULL) return;
    world_init(&W, "");
    UT_ASSERT(sim_scenario_run(&W, sc));
    UT_ASSERT(sim_command(&W, "obs know off")); /* before the route goes up at the release */
    release();
    UT_ASSERT(W.mis.uploaded);
    UT_EQ(W.mis.obst_up.n, 0);
    engage();
    fly_until_done(240.0);
    printf("    %s at N %.0f E %.0f, %.0f m up, after %.0f s\n", W.obs.hit, W.heli.pos[AX_X], W.heli.pos[AX_Y],
           -W.heli.pos[AX_Z], world_time(&W));
    UT_ASSERT(W.obs.collided && W.heli.crashed);
    UT_EQ(W.obs.hit_id, 1);
    UT_ASSERT(has_event("COLLISION: "));
    UT_ASSERT(strncmp(W.heli.crash_reason, "Collision: ", strlen("Collision: ")) == 0);
    /* it hit the wall's near face, 797.5 m east, within the helicopter's reach */
    UT_ASSERT(W.heli.pos[AX_Y] > 797.5 - 8.0 && W.heli.pos[AX_Y] < 797.5);
    UT_EQ(W.obs.checks[0].res, OBS_RES_FAIL);
    UT_EQ(W.obs.checks[1].res, OBS_RES_FAIL);
    UT_ASSERT(W.obs.closest == 0.0);
}

/** A route to a landing point on the ground, no obstacle: both checks pass. */
static void s_landed_check(void)
{
    obs_check_t c[2];
    char *tok[2];
    char nc[] = "no_collision", ld[] = "landed", r[] = "30";
    world_init(&W, "");
    tok[0] = nc;
    UT_ASSERT(sim_obstacles_check_parse(tok, 1, &c[0]));
    tok[0] = ld;
    tok[1] = r;
    UT_ASSERT(sim_obstacles_check_parse(tok, 2, &c[1]));
    UT_ASSERT(sim_command(&W, "start air height=40 speed=0 hdg=90"));
    sim_obstacles_set_checks(&W, c, 2u);
    run(3.0);
    UT_ASSERT(sim_command(&W, "route load 0,400,40,25,flyby 0,2000,gnd,25,land"));
    engage();
    fly_until_done(300.0);
    printf("    landed at N %.1f E %.1f after %.0f s: %s; %s\n", W.heli.pos[AX_X], W.heli.pos[AX_Y], world_time(&W),
           W.obs.checks[0].text, W.obs.checks[1].text);
    UT_ASSERT(!W.heli.crashed);
    UT_EQ(W.obs.checks[0].res, OBS_RES_PASS);
    UT_EQ(W.obs.checks[1].res, OBS_RES_PASS);
    UT_ASSERT(hypot(W.heli.pos[AX_X], W.heli.pos[AX_Y] - 2000.0) < 30.0);
}

void suite_obstacle_flights(void)
{
    static const ut_case_t cases[] = {
        { "obstacle scenarios: obstacles, destination, pending checks", s_example_scenarios },
        { "obstacles: planner not told, the route flown into a wall", s_wall_collision },
        { "obstacles: landing check at a landing point on the map", s_landed_check },
    };
    (void)ut_run("Obstacle flights", cases, UT_COUNT(cases));
}
