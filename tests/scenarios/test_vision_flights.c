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

/** The application holds fault code detected now (any of its fault states). */
static int vis_fault(uint32_t code)
{
    const vis_app_t *a = &W.vis.app;
    uint32_t f = 0u;
    int i;
    for (i = 0; i < (int)HAL_VIS_EYES; i++) f |= a->sense.flt[i];
    for (i = 0; i < (int)HAL_LANES; i++) f |= a->out.flt[i];
    return (f >> code) & 1u;
}

/** Status bits of the newest report on lane a's link (0 when none). */
static uint8_t status_now(void)
{
    const hal_vis_report_t *r = sim_vision_report(&W, 0u);
    return (r == NULL) ? 0u : r->status;
}

/** Hovering 40 m up heading east, the unit on and its map placed. */
static void hover_on(void)
{
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start air height=40 speed=0 hdg=90"));
    UT_ASSERT(sim_command(&W, "vision on"));
    run(2.0);
    UT_ASSERT((status_now() & HAL_VIS_ST_VALID) != 0u);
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

/**
 * @verifies HLR-VIS-011 HLR-VIS-013 HLR-VIS-041 HLR-VIS-005
 * A frozen left camera: within 0.5 s the CAM_FROZEN fault is held and the reports lose the left
 * camera's bit and VALID; when the failure is removed they come back within 1 s. A camera that
 * gives no picture: CAM_LOST after VIS_CAM_TIMEOUT_US, and the reports are not valid.
 */
static void s_camera_failures(void)
{
    hover_on();
    UT_ASSERT(sim_command(&W, "cam fault left freeze"));
    run(0.5);
    UT_ASSERT(vis_fault(VIS_FLT_CAM_FROZEN));
    UT_EQ(status_now() & (HAL_VIS_ST_CAM_L | HAL_VIS_ST_VALID), 0u);
    UT_ASSERT((status_now() & HAL_VIS_ST_CAM_R) != 0u);
    UT_ASSERT(sim_command(&W, "cam fault left none"));
    run(1.0);
    UT_ASSERT(!vis_fault(VIS_FLT_CAM_FROZEN));
    UT_ASSERT((status_now() & HAL_VIS_ST_VALID) != 0u);
    UT_ASSERT(sim_command(&W, "cam fault right fail"));
    run(0.5);
    UT_ASSERT(vis_fault(VIS_FLT_CAM_LOST));
    UT_EQ(status_now() & (HAL_VIS_ST_CAM_R | HAL_VIS_ST_VALID), 0u);
    UT_ASSERT(sim_command(&W, "cam fault right none"));
    run(1.0);
    UT_ASSERT((status_now() & HAL_VIS_ST_VALID) != 0u);
    UT_ASSERT(!has_event("Vision computer reset"));
}

/**
 * @verifies HLR-VIS-004 HLR-VIS-012 HLR-VIS-041
 * One navigation source failed: the other is used, the NAV_SOURCE fault is held and the reports
 * stay valid. The two sources 10 deg apart in heading: NAV_DISAGREE, no navigation bit, not valid.
 * A camera turned on its mounting: ALIGN, not valid.
 */
static void s_nav_and_alignment(void)
{
    hover_on();
    UT_ASSERT(sim_command(&W, "vision nav 1 fail"));
    run(0.5);
    UT_ASSERT(vis_fault(VIS_FLT_NAV_SOURCE));
    UT_ASSERT((status_now() & HAL_VIS_ST_VALID) != 0u);
    UT_ASSERT(sim_command(&W, "vision nav 1 ok"));
    UT_ASSERT(sim_command(&W, "vision nav 2 hdg 10"));
    run(0.5);
    UT_ASSERT(vis_fault(VIS_FLT_NAV_DISAGREE));
    UT_EQ(status_now() & (HAL_VIS_ST_NAV | HAL_VIS_ST_VALID), 0u);
    UT_ASSERT(sim_command(&W, "vision nav 2 ok"));
    run(0.5);
    UT_ASSERT((status_now() & HAL_VIS_ST_VALID) != 0u);
    UT_ASSERT(sim_command(&W, "cam fault right shift"));
    run(1.0);
    UT_ASSERT(vis_fault(VIS_FLT_ALIGN));
    UT_EQ(status_now() & (HAL_VIS_ST_ALIGN | HAL_VIS_ST_VALID), 0u);
    UT_ASSERT(sim_command(&W, "cam fault right none"));
    run(1.0);
    UT_ASSERT((status_now() & HAL_VIS_ST_VALID) != 0u);
}

/**
 * @verifies HLR-VIS-042 HLR-HAL-101
 * A link that flips a bit in every frame: every frame on it is refused (by the frame check), the
 * other links are clean; a cut link carries nothing more. Removed: reports flow again.
 */
static void s_links(void)
{
    uint32_t good_b, good_c, good_a;
    hover_on();
    UT_ASSERT(sim_command(&W, "vision link b corrupt"));
    UT_ASSERT(sim_command(&W, "vision link c off"));
    good_a = W.vis.link[0].good;
    good_b = W.vis.link[1].good;
    good_c = W.vis.link[2].good;
    run(1.0);
    UT_ASSERT(W.vis.link[0].good >= good_a + 35u);
    UT_EQ(W.vis.link[0].bad, 0u);
    UT_ASSERT(W.vis.link[1].good <= good_b + 1u);
    UT_ASSERT(W.vis.link[1].bad >= 30u);
    UT_EQ(W.vis.link[1].last_err, 0u); /* refused by the frame check (HDLC FCS) before the report's own CRC */
    UT_ASSERT(W.vis.link[2].good <= good_c + 1u);
    UT_ASSERT(sim_command(&W, "fault clear"));
    good_b = W.vis.link[1].good;
    run(0.5);
    UT_ASSERT(W.vis.link[1].good >= good_b + 15u);
}

/**
 * @verifies HLR-VIS-001 HLR-VIS-005 HLR-VIS-043
 * A calibration memory that fails its check at a start: CALIB held, the reports keep coming but
 * are never valid (no pictures are worked). With a good memory the next start is valid again.
 * Power removed: no report.
 */
static void s_calibration_and_power(void)
{
    uint32_t good;
    hover_on();
    UT_ASSERT(sim_command(&W, "vision calib fail"));
    UT_ASSERT(sim_command(&W, "vision reset"));
    run(2.0);
    UT_EQ(W.vis.boots, 2u);
    UT_ASSERT(vis_fault(VIS_FLT_CALIB));
    UT_EQ(status_now() & (HAL_VIS_ST_ALIGN | HAL_VIS_ST_VALID), 0u);
    UT_ASSERT(sim_command(&W, "vision calib ok"));
    UT_ASSERT(sim_command(&W, "vision reset"));
    run(2.0);
    UT_EQ(W.vis.boots, 3u);
    UT_ASSERT(!vis_fault(VIS_FLT_CALIB));
    UT_ASSERT((status_now() & HAL_VIS_ST_VALID) != 0u);
    UT_ASSERT(sim_command(&W, "vision off"));
    good = W.vis.link[0].good;
    run(0.5);
    UT_EQ(W.vis.link[0].good, good);
    UT_ASSERT(!W.vis.running);
}

void suite_vision_flights(void)
{
    static const ut_case_t cases[] = {
        { "vision: hover, a hidden block ahead reported on every link", s_hover_block },
        { "vision: camera failures", s_camera_failures },
        { "vision: navigation sources and alignment", s_nav_and_alignment },
        { "vision: links to the lanes", s_links },
        { "vision: calibration memory and power", s_calibration_and_power },
    };
    (void)ut_run("Vision flights", cases, UT_COUNT(cases));
}
