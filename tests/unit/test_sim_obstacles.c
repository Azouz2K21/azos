/**
 * @file test_sim_obstacles.c
 * @brief Unit tests of the simulator's obstacles (sim/obstacles.c): the obs commands and the
 *        shapes they make, the helicopter's collision model against distances worked out by
 *        hand, the collision itself (event, crash, scenario checks), the upload with the route,
 *        the status JSON, the saved sets and the scenario lines. The simulator is test
 *        equipment: its requirements are TE-OBS-* in docs/design/obstacles.md, not HLRs.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "commands.h"
#include "mission.h"
#include "obst_icd.h"
#include "obstacles.h"
#include "scenario.h"
#include "ut.h"
#include "world.h"

#ifdef _WIN32
#include <direct.h>
#define RMDIR(p) _rmdir(p)
#else
#include <unistd.h>
#define RMDIR(p) rmdir(p)
#endif

#define TMP_DIR "ut_obs_tmp"

static world_t W;

/** The event ring holds an event containing this text. */
static int has_event(const char *text)
{
    uint32_t i;
    for (i = 0u; i < WORLD_EVENTS; i++) {
        if (strstr(W.ev[i].text, text) != NULL) return 1;
    }
    return 0;
}

static const sim_obst_t *find(uint16_t id)
{
    uint8_t i;
    for (i = 0u; i < W.obs.n; i++) {
        if (W.obs.o[i].id == id) return &W.obs.o[i];
    }
    return NULL;
}

/** Aircraft at a pose: north, east, height (m), roll, pitch, heading (deg). */
static void pose(double n, double e, double hgt, double phi, double theta, double psi)
{
    const double d2r = 3.14159265358979323846 / 180.0;
    W.heli.pos[AX_X] = n;
    W.heli.pos[AX_Y] = e;
    W.heli.pos[AX_Z] = -hgt;
    W.heli.phi = phi * d2r;
    W.heli.theta = theta * d2r;
    W.heli.psi = psi * d2r;
}

static void t_commands(void)
{
    const sim_obst_t *o;
    int walls = 0, roofs = 0;
    uint8_t i;
    world_init(&W, "");
    UT_EQ(W.obs.n, 0);
    UT_ASSERT(W.obs.know);
    UT_ASSERT(sim_command(&W, "obs add block n=500 e=20 len=40 wid=20 hdg=30 height=60"));
    UT_ASSERT(sim_command(&W, "obs add box n=0 e=0 len=10 wid=10 height=20 base=5"));
    UT_ASSERT(sim_command(&W, "obs add cyl n=100 e=-50 r=15 height=120"));
    UT_ASSERT(sim_command(&W, "obs add wall n1=0 e1=800 n2=300 e2=800 thick=4 height=80"));
    UT_EQ(W.obs.n, 4);
    o = find(1);
    UT_ASSERT(o != NULL && o->shape == OBS_SHAPE_BLOCK);
    UT_NEAR(o->n, 500.0, 1e-6);
    UT_NEAR(o->e, 20.0, 1e-6);
    UT_NEAR(o->half_len, 20.0, 1e-9);
    UT_NEAR(o->half_wid, 10.0, 1e-9);
    UT_NEAR(o->hdg, 30.0, 1e-9);
    UT_NEAR(o->bottom, 0.0, 1e-9);
    UT_NEAR(o->top, 60.0, 1e-9);
    o = find(2);
    UT_ASSERT(o != NULL);
    UT_NEAR(o->bottom, 5.0, 1e-9);
    UT_NEAR(o->top, 25.0, 1e-9);
    o = find(3);
    UT_ASSERT(o != NULL && o->shape == OBS_SHAPE_CYL);
    UT_NEAR(o->half_len, 15.0, 1e-9);
    UT_NEAR(o->half_wid, 15.0, 1e-9);
    UT_NEAR(o->hdg, 0.0, 1e-9);
    o = find(4); /* wall: centre between the points, length along the line from point 1 to 2 */
    UT_ASSERT(o != NULL && o->shape == OBS_SHAPE_WALL);
    UT_NEAR(o->n, 150.0, 1e-6);
    UT_NEAR(o->e, 800.0, 1e-6);
    UT_NEAR(o->half_len, 150.0, 1e-6);
    UT_NEAR(o->half_wid, 2.0, 1e-9);
    UT_NEAR(o->hdg, 0.0, 1e-6);

    /* refused: unknown or repeated key, key of another shape, missing size, out of range */
    UT_ASSERT(!sim_command(&W, "obs add block n=0 e=0 len=10 wid=10 colour=3"));
    UT_ASSERT(!sim_command(&W, "obs add block n=0 n=0 e=0 len=10 wid=10"));
    UT_ASSERT(!sim_command(&W, "obs add block n=0 e=0 len=10 wid=10 r=4"));
    UT_ASSERT(!sim_command(&W, "obs add block n=0 e=0 len=10"));
    UT_ASSERT(!sim_command(&W, "obs add cyl n=0 e=0 r=0.2"));
    UT_ASSERT(!sim_command(&W, "obs add cyl n=0 e=0 r=5 base=-3"));
    UT_ASSERT(!sim_command(&W, "obs add cyl n=0 e=0 r=5 height=0"));
    UT_ASSERT(!sim_command(&W, "obs add cyl n=0 e=0 r=5 height=50 top_msl=80"));
    UT_ASSERT(!sim_command(&W, "obs add wall n1=0 e1=0 thick=3"));
    UT_ASSERT(!sim_command(&W, "obs add tower n=0 e=0 r=5"));
    UT_ASSERT(!sim_command(&W, "obs add channel n1=0 e1=0 n2=0 e2=500 gap=1"));
    UT_EQ(W.obs.n, 4);

    /* channel: two walls either side of the centreline, a roof over the gap and the walls */
    UT_ASSERT(sim_command(&W, "obs add channel n1=0 e1=600 n2=0 e2=1400 gap=90 thick=5 height=150 roof=1"));
    UT_EQ(W.obs.n_ch, 1);
    UT_EQ(W.obs.ch[0].g, 1);
    UT_EQ(W.obs.n, 7);
    for (i = 0u; i < W.obs.n; i++) {
        o = &W.obs.o[i];
        if (o->group != 1u) continue;
        UT_NEAR(o->e, 1000.0, 1e-6);
        UT_NEAR(o->half_len, 400.0, 1e-6);
        UT_NEAR(o->hdg, 90.0, 1e-6);
        UT_NEAR(o->top, 150.0, 1e-6);
        if (o->shape == OBS_SHAPE_WALL) {
            walls++;
            UT_NEAR(fabs(o->n), 47.5, 1e-6);
            UT_NEAR(o->half_wid, 2.5, 1e-9);
            UT_NEAR(o->bottom, 0.0, 1e-9);
        } else if (o->shape == OBS_SHAPE_ROOF) {
            roofs++;
            UT_NEAR(o->n, 0.0, 1e-6);
            UT_NEAR(o->half_wid, 50.0, 1e-9);
            UT_NEAR(o->bottom, 150.0 - OBS_ROOF_THICK_M, 1e-9);
        }
    }
    UT_EQ(walls, 2);
    UT_EQ(roofs, 1);

    /* move: shift, resize, rotate; a channel member moves its channel */
    UT_ASSERT(sim_command(&W, "obs move 1 dn=10 de=-5 len=60 hdg=-90 height=40"));
    o = find(1);
    UT_ASSERT(o != NULL);
    UT_NEAR(o->n, 510.0, 1e-6);
    UT_NEAR(o->e, 15.0, 1e-6);
    UT_NEAR(o->half_len, 30.0, 1e-9);
    UT_NEAR(o->hdg, 270.0, 1e-9);
    UT_NEAR(o->top, 40.0, 1e-9);
    UT_ASSERT(sim_command(&W, "obs move 2 base=10"));
    UT_NEAR(find(2)->bottom, 10.0, 1e-9);
    UT_NEAR(find(2)->top, 30.0, 1e-9); /* the height is kept */
    UT_ASSERT(!sim_command(&W, "obs move 99 dn=1"));
    UT_ASSERT(!sim_command(&W, "obs move 3 len=5")); /* a cylinder has a radius */
    UT_ASSERT(sim_command(&W, "obs move 4 len=200 hdg=90")); /* a wall turns about its middle */
    o = find(4);
    UT_ASSERT(o != NULL);
    UT_NEAR(o->n, 150.0, 1e-6);
    UT_NEAR(o->e, 800.0, 1e-6);
    UT_NEAR(o->half_len, 100.0, 1e-9);
    UT_NEAR(o->hdg, 90.0, 1e-9);
    UT_ASSERT(!sim_command(&W, "obs move 4 wid=8"));
    UT_ASSERT(sim_command(&W, "obs move g1 roof=0 gap=40"));
    UT_EQ(W.obs.n, 6); /* the roof is gone */
    UT_NEAR(W.obs.ch[0].gap, 40.0, 1e-9);
    UT_ASSERT(sim_command(&W, "obs move g1 de=100"));
    for (i = 0u; i < W.obs.n; i++) {
        if (W.obs.o[i].group == 1u) UT_NEAR(W.obs.o[i].e, 1100.0, 1e-6);
    }

    /* delete: one obstacle, a channel by its group or by one of its walls */
    UT_ASSERT(sim_command(&W, "obs del 3"));
    UT_ASSERT(find(3) == NULL);
    UT_EQ(W.obs.n, 5);
    for (i = 0u; i < W.obs.n && W.obs.o[i].group == 0u; i++) {
    }
    UT_ASSERT(i < W.obs.n);
    {
        char cmd[32];
        (void)snprintf(cmd, sizeof(cmd), "obs del %u", (unsigned)W.obs.o[i].id);
        UT_ASSERT(sim_command(&W, cmd));
    }
    UT_EQ(W.obs.n_ch, 0);
    UT_EQ(W.obs.n, 3);
    UT_ASSERT(!sim_command(&W, "obs del g1"));
    UT_ASSERT(sim_command(&W, "obs list"));
    UT_ASSERT(sim_command(&W, "obs know off"));
    UT_ASSERT(!W.obs.know);
    UT_ASSERT(!sim_command(&W, "obs know maybe"));
    UT_ASSERT(sim_command(&W, "obs clear"));
    UT_EQ(W.obs.n, 0);

    /* full list: 32 obstacles, then refused */
    for (i = 0u; i < HAL_OBST_MAX; i++) {
        char cmd[64];
        (void)snprintf(cmd, sizeof(cmd), "obs add cyl n=%u e=0 r=2", (unsigned)(i * 10u));
        UT_ASSERT(sim_command(&W, cmd));
    }
    UT_ASSERT(!sim_command(&W, "obs add cyl n=0 e=500 r=2"));
    UT_ASSERT(has_event("list is full"));
}

static void t_clearance(void)
{
    const char *part = NULL;
    world_init(&W, "");
    /* level, heading north, 50 m up; a 2 m thick block 20 m ahead: the main rotor tip (5.1 m) */
    UT_ASSERT(sim_command(&W, "obs add block n=20 e=0 len=2 wid=40 height=100"));
    pose(0.0, 0.0, 50.0, 0.0, 0.0, 0.0);
    UT_NEAR(sim_obstacles_clearance(&W, &W.obs.o[0], &part), 20.0 - 1.0 - 5.1, 1e-4);
    UT_ASSERT(part != NULL && strcmp(part, "main rotor") == 0);
    /* the same seen heading east, the block turned with it */
    UT_ASSERT(sim_command(&W, "obs clear"));
    UT_ASSERT(sim_command(&W, "obs add block n=0 e=20 len=2 wid=40 hdg=90 height=100"));
    pose(0.0, 0.0, 50.0, 0.0, 0.0, 90.0);
    UT_NEAR(sim_obstacles_clearance(&W, &W.obs.o[0], &part), 13.9, 1e-4);
    /* behind: the fin, 7.0 m aft of the reference point, comes first */
    UT_ASSERT(sim_command(&W, "obs clear"));
    UT_ASSERT(sim_command(&W, "obs add block n=-12 e=0 len=2 wid=40 height=100"));
    pose(0.0, 0.0, 50.0, 0.0, 0.0, 0.0);
    UT_NEAR(sim_obstacles_clearance(&W, &W.obs.o[0], &part), 12.0 - 1.0 - 7.0, 1e-4);
    UT_ASSERT(strcmp(part, "fin") == 0);
    /* below: the skids, 1.7 m under the reference point */
    UT_ASSERT(sim_command(&W, "obs clear"));
    UT_ASSERT(sim_command(&W, "obs add block n=0 e=0 len=100 wid=100 height=30"));
    UT_NEAR(sim_obstacles_clearance(&W, &W.obs.o[0], &part), 50.0 - 1.7 - 30.0, 1e-4);
    UT_ASSERT(strstr(part, "skid") != NULL);
    /* a cylinder on the left; then banked 30 deg right: the hub leans right, the tip comes in */
    UT_ASSERT(sim_command(&W, "obs clear"));
    UT_ASSERT(sim_command(&W, "obs add cyl n=0 e=-20 r=5 height=100"));
    UT_NEAR(sim_obstacles_clearance(&W, &W.obs.o[0], &part), 20.0 - 5.0 - 5.1, 1e-4);
    pose(0.0, 0.0, 50.0, 30.0, 0.0, 0.0);
    UT_NEAR(sim_obstacles_clearance(&W, &W.obs.o[0], &part), 15.0 + 1.5 * 0.5 - 5.1 * cos(30.0 * 3.14159265358979323846 / 180.0), 1e-4);
    UT_ASSERT(strcmp(part, "main rotor") == 0);
    /* inside: no clearance */
    pose(0.0, -20.0, 50.0, 0.0, 0.0, 0.0);
    UT_ASSERT(sim_obstacles_clearance(&W, &W.obs.o[0], &part) <= 0.0);
}

static void t_collision_and_checks(void)
{
    obs_check_t c[2];
    char *tok[3];
    char a[] = "no_collision", b[] = "landed", r[] = "30", p[] = "pending";
    int k;
    world_init(&W, "");
    tok[0] = b;
    tok[1] = r;
    tok[2] = p;
    UT_ASSERT(sim_obstacles_check_parse(tok, 3, &c[1]));
    UT_ASSERT(c[1].kind == OBS_CHECK_LANDED && c[1].pending);
    UT_NEAR(c[1].radius, 30.0, 1e-9);
    tok[0] = a;
    UT_ASSERT(sim_obstacles_check_parse(tok, 1, &c[0]));
    UT_ASSERT(c[0].kind == OBS_CHECK_NO_COLLISION && !c[0].pending);
    UT_ASSERT(!sim_obstacles_check_parse(tok, 2, &c[0]));
    tok[0] = b;
    tok[1] = a;
    UT_ASSERT(!sim_obstacles_check_parse(tok, 2, &c[0]));
    tok[0] = a;
    UT_ASSERT(sim_obstacles_check_parse(tok, 1, &c[0]));

    UT_ASSERT(sim_command(&W, "start air height=30 speed=0"));
    sim_obstacles_set_checks(&W, c, 2u);
    UT_ASSERT(sim_command(&W, "obs add cyl n=60 e=0 r=10 height=200"));
    for (k = 0; k < 400; k++) world_step(&W);
    UT_ASSERT(!W.obs.collided);
    UT_NEAR(W.obs.closest, 60.0 - 10.0 - 5.1, 0.5);
    UT_EQ(W.obs.closest_id, 1);
    UT_EQ(W.obs.checks[0].res, OBS_RES_WAIT);
    UT_ASSERT(sim_command(&W, "obs move 1 n=3"));
    for (k = 0; k < 60; k++) world_step(&W);
    UT_ASSERT(W.obs.collided && W.obs.crashed && W.heli.crashed);
    UT_EQ(W.obs.hit_id, 1);
    UT_ASSERT(has_event("COLLISION: "));
    UT_ASSERT(has_event("CRASH: Collision: "));
    UT_EQ(W.obs.checks[0].res, OBS_RES_FAIL);
    UT_EQ(W.obs.checks[1].res, OBS_RES_FAIL);
    UT_ASSERT(strstr(W.obs.hit, "obstacle 1") != NULL);
    /* a new start clears it; the checks wait again */
    world_reset(&W, HELI_RESET_GROUND);
    UT_ASSERT(!W.obs.collided && !W.obs.crashed && !W.heli.crashed);
    UT_EQ(W.obs.checks[0].res, OBS_RES_WAIT);
    /* any other crash fails the checks too */
    UT_ASSERT(sim_command(&W, "obs clear"));
    heli_crash(&W.heli, "Ground impact");
    world_step(&W);
    UT_EQ(W.obs.checks[0].res, OBS_RES_FAIL);
    UT_ASSERT(strstr(W.obs.checks[0].text, "Ground impact") != NULL);
    sim_scenario_clear(&W);
    UT_EQ(W.obs.n_checks, 0);
}

static void t_upload_and_json(void)
{
    static char js[OBS_JSON_MAX];
    const hal_obst_t *h;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "env elev 100"));
    UT_ASSERT(sim_command(&W, "obs add block n=500 e=20 len=40 wid=20 hdg=30 height=60 base=5"));
    UT_ASSERT(sim_command(&W, "obs add channel n1=0 e1=600 n2=0 e2=1400 gap=90"));
    UT_ASSERT(sim_command(&W, "route load 0,2000,100,30,flyby 0,4000,gnd,20,land"));
    UT_EQ(W.mis.up.n, 2);
    UT_NEAR(W.mis.loc.wpt[1].alt, 0.0, 1e-6); /* gnd: flat ground at the origin's elevation */
    UT_EQ(W.mis.obst_up.n, 3);
    UT_EQ(W.mis.obst_up.id, W.mis.up.id);
    UT_EQ(W.mis.obst_up.crc, obst_icd_crc(&W.mis.obst_up));
    UT_EQ(obst_icd_check(&W.mis.obst_up, NULL), OBST_ICD_OK);
    h = &W.mis.obst_up.obst[0];
    UT_EQ(h->kind, HAL_OBST_BOX);
    UT_EQ(h->group, 0);
    UT_NEAR(h->n, 500.0, 1e-3);
    UT_NEAR(h->half_len, 20.0, 1e-6);
    UT_NEAR(h->hdg_deg, 30.0, 1e-5);
    /* heights above the route's origin elevation (env elev), the world's above the geo origin */
    UT_NEAR(h->bottom, 5.0 + W.geo_elev - 100.0, 1e-3);
    UT_NEAR(h->top, 65.0 + W.geo_elev - 100.0, 1e-3);
    UT_EQ(W.mis.obst_up.obst[1].group, 1);
    UT_EQ(W.obs.up_rev, W.obs.rev);
    UT_ASSERT(has_event("2 waypoints, 3 obstacles"));
    /* the planner not told: an empty list with the next upload */
    UT_ASSERT(sim_command(&W, "obs know off"));
    UT_ASSERT(W.obs.up_rev != W.obs.rev);
    UT_ASSERT(sim_command(&W, "route activate"));
    UT_EQ(W.mis.obst_up.n, 0);
    UT_EQ(W.mis.obst_up.crc, obst_icd_crc(&W.mis.obst_up));
    UT_ASSERT(sim_command(&W, "obs know on"));
    /* an obstacle beyond the uplink's range from the origin (4000 km) is not sent */
    W.obs.o[0].lat -= 45.0;
    W.obs.org_ok = false;
    UT_ASSERT(sim_command(&W, "route activate"));
    UT_EQ(W.mis.obst_up.n, 2);
    UT_ASSERT(has_event("not sent to the flight computers"));
    UT_EQ(W.obs.n_up, 2);
    UT_EQ(W.obs.up_id[0], 2); /* the block (1) dropped: the planner's first is the channel's wall 2 */
    UT_EQ(W.obs.up_id[1], 3);

    UT_ASSERT(sim_obstacles_json(&W, js, sizeof(js)) > 0u);
    UT_ASSERT(strstr(js, "\"list\":[{\"id\":1,\"shape\":\"block\",\"g\":0,") != NULL);
    UT_ASSERT(strstr(js, "\"shape\":\"wall\",\"g\":1,") != NULL);
    UT_ASSERT(strstr(js, "\"ch\":[{\"g\":1,\"roof\":false,\"n1\":") != NULL);
    UT_ASSERT(strstr(js, "\"e1\":600.00,") != NULL);
    UT_ASSERT(strstr(js, "\"know\":true") != NULL);
    UT_ASSERT(strstr(js, "\"up_ids\":[2,3]") != NULL);
    UT_ASSERT(strstr(js, "\"dest\":{\"n\":0.00,\"e\":4000.00}") != NULL);
    UT_ASSERT(js[strlen(js) - 1u] == '}');
}

static void t_saved_sets(void)
{
    sim_obst_t before[HAL_OBST_MAX];
    sim_channel_t ch;
    uint8_t n, i;
    char path[64];
    world_init(&W, "");
    sim_obstacles_set_dir(&W.obs, TMP_DIR);
    UT_ASSERT(sim_command(&W, "obs add block n=500 e=20 len=40 wid=20 hdg=30 height=60 base=5"));
    UT_ASSERT(sim_command(&W, "obs add cyl n=100 e=-50 r=15 height=120"));
    UT_ASSERT(sim_command(&W, "obs add wall n1=0 e1=800 n2=300 e2=900 thick=4 height=80"));
    UT_ASSERT(sim_command(&W, "obs add channel n1=0 e1=600 n2=0 e2=1400 gap=90 roof=1"));
    n = W.obs.n;
    memcpy(before, W.obs.o, sizeof(before));
    ch = W.obs.ch[0];
    UT_ASSERT(!sim_command(&W, "obs save ../escape"));
    UT_ASSERT(!sim_command(&W, "obs save"));
    UT_ASSERT(sim_command(&W, "obs save ut_set"));
    UT_EQ(W.obs.n_sets, 1);
    UT_ASSERT(strcmp(W.obs.sets[0], "ut_set") == 0);
    UT_ASSERT(sim_command(&W, "obs clear"));
    UT_ASSERT(!sim_command(&W, "obs load no_such_set"));
    UT_ASSERT(sim_command(&W, "obs load ut_set"));
    UT_EQ(W.obs.n, n);
    UT_EQ(W.obs.n_ch, 1);
    UT_NEAR(W.obs.ch[0].gap, ch.gap, 1e-6);
    UT_ASSERT(W.obs.ch[0].roof);
    for (i = 0u; i < n; i++) {
        const sim_obst_t *a = &before[i], *b = &W.obs.o[i];
        UT_EQ(a->shape, b->shape);
        UT_NEAR(a->n, b->n, 0.02);
        UT_NEAR(a->e, b->e, 0.02);
        UT_NEAR(a->half_len, b->half_len, 0.01);
        UT_NEAR(a->half_wid, b->half_wid, 0.01);
        UT_NEAR(a->bottom, b->bottom, 0.01);
        UT_NEAR(a->top, b->top, 0.01);
        UT_NEAR(fmod(a->hdg - b->hdg + 540.0, 360.0) - 180.0, 0.0, 0.01);
    }
    (void)snprintf(path, sizeof(path), "%s/ut_set%s", TMP_DIR, OBS_EXT);
    UT_EQ(remove(path), 0);
    UT_EQ(RMDIR(TMP_DIR), 0);
}

static void t_scenario_lines(void)
{
    static scenario_t s;
    char err[128];
    UT_ASSERT(scn_parse("name T\nstart air height=40\nobs add cyl n=0 e=500 r=10\n"
                        "route load 0,2000,gnd,25,land\ncheck no_collision\ncheck landed 25 pending\n",
                        "t", &s, err, sizeof(err)));
    UT_EQ(s.n_env, 1);
    UT_ASSERT(strncmp(s.env[0], "obs add cyl", strlen("obs add cyl")) == 0);
    UT_EQ(s.n_ev, 1);
    UT_EQ(s.n_checks, 2);
    UT_ASSERT(!s.checks[0].pending && s.checks[1].pending);
    UT_NEAR(s.checks[1].radius, 25.0, 1e-9);
    UT_ASSERT(!scn_parse("start air\ncheck landed\n", "t", &s, err, sizeof(err)));
    UT_ASSERT(!scn_parse("start air\ncheck nothing\n", "t", &s, err, sizeof(err)));
    /* run: the obstacle lines start from an empty set, the checks wait */
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "obs add cyl n=0 e=-500 r=10"));
    UT_ASSERT(scn_parse("name T\nstart air height=40\nobs add cyl n=0 e=500 r=10\ncheck landed 25\n", "t", &s, err,
                        sizeof(err)));
    UT_ASSERT(sim_scenario_run(&W, &s));
    UT_EQ(W.obs.n, 1);
    UT_NEAR(W.obs.o[0].e, 500.0, 1e-6);
    UT_EQ(W.obs.n_checks, 1);
    UT_EQ(W.obs.checks[0].res, OBS_RES_WAIT);
}

void suite_sim_obstacles(void);
void suite_sim_obstacles(void)
{
    static const ut_case_t cases[] = {
        { "obs commands: shapes, channels, move, delete, full list", t_commands },
        { "collision model: clearance of each part by hand", t_clearance },
        { "collision: event, crash, scenario checks, restart", t_collision_and_checks },
        { "upload with the route, planner told or not, status JSON", t_upload_and_json },
        { "saved sets: save, list, load, names", t_saved_sets },
        { "scenario lines: obs and check", t_scenario_lines },
    };
    (void)ut_run("Simulator obstacles", cases, UT_COUNT(cases));
}
