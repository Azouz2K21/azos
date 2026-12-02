/**
 * @file test_vision_flights.c
 * @brief The vision computer in the closed loop: the simulated unit (sim/vision_unit.c) runs AZOS
 *        and the vision application on the rendered camera pictures, and its reports reach the
 *        lanes' links. Requirements: HLR-VIS-* (docs/do178c/SRS-HLR.md section 22) and the
 *        test-equipment requirements TE-VIS-* (docs/design/vision.md section 10).
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "commands.h"
#include "ut.h"
#include "world.h"

void suite_vision_flights(void);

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

/** Place of a reported obstacle in the simulator's frame, m. */
static void place(const hal_vis_obst_t *o, double *n, double *e)
{
    world_geo_local(&W, (double)o->pos.lat * SVU_DEG_PER_CODE, (double)o->pos.lon * SVU_DEG_PER_CODE, n, e);
}

/**
 * @verifies HLR-VIS-001 HLR-VIS-030 HLR-VIS-031 HLR-VIS-040 HLR-HAL-100
 * Hovering 40 m up, heading east, with a 20 m block 300 m ahead that the planner is not told of:
 * the unit starts with its cameras, every lane's link carries valid reports at 40 Hz (no refused
 * frame), and within 3 s the block is reported where it is.
 */
static void s_hover_block(void)
{
    const hal_vis_report_t *r;
    double n, e, best = 1e9;
    uint8_t i, l;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start air height=40 speed=0 hdg=90"));
    UT_ASSERT(sim_command(&W, "obs add block n=0 e=300 len=20 wid=20 height=60 hidden=1"));
    UT_ASSERT(sim_command(&W, "vision on"));
    UT_ASSERT(W.cam.on);
    run(3.0);
    UT_ASSERT(W.vis.running);
    UT_EQ(W.vis.boots, 1);
    for (l = 0u; l < HAL_LANES; l++) {
        r = sim_vision_report(&W, l);
        UT_ASSERT(r != NULL);
        if (r == NULL) return;
        UT_EQ(W.vis.link[l].bad, 0);
        UT_ASSERT(W.vis.link[l].good >= 3u * 40u - 10u);
        UT_ASSERT((r->status & HAL_VIS_ST_VALID) != 0u);
    }
    r = sim_vision_report(&W, 0u);
    printf("    %u pictures, %u dropped, outcome %u, %u obstacles, cpu %.1f ms/picture\n", (unsigned)W.vis.app.sense.msg.pictures,
           (unsigned)W.vis.app.sense.msg.dropped, (unsigned)W.vis.app.sense.msg.outcome, (unsigned)r->n, W.vis.cpu_ms);
    for (i = 0u; i < r->n; i++) {
        place(&r->obst[i], &n, &e);
        printf("    id %u at N %.1f E %.1f, %.1f x %.1f m, top %.1f m MSL, conf %u, age %u\n", (unsigned)r->obst[i].id, n, e,
               2.0 * (double)r->obst[i].half_len, 2.0 * (double)r->obst[i].half_wid, (double)r->obst[i].top,
               (unsigned)r->obst[i].conf, (unsigned)r->obst[i].age);
        if (hypot(n - 0.0, e - 300.0) < best) best = hypot(n - 0.0, e - 300.0);
    }
    UT_ASSERT(best < 15.0);
    UT_ASSERT(!has_event("Vision computer reset"));
}

void suite_vision_flights(void)
{
    static const ut_case_t cases[] = {
        { "vision: hover, a hidden block ahead reported on every link", s_hover_block },
    };
    (void)ut_run("Vision flights", cases, UT_COUNT(cases));
}
