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
#include "obstacles.h"
#include "scenario.h"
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
 * @verifies HLR-VIS-011 HLR-VIS-013 HLR-VIS-041 HLR-VIS-005 HLR-VIS-051 HLR-VIS-058
 * A frozen left camera: within 0.5 s the CAM_FROZEN fault is held and the reports lose the left
 * camera's bit; the lidar keeps them valid (its bit set); when the failure is removed the camera's
 * bit comes back within 1 s. With the lidar switched off (LID_LOST, no lidar bit), a camera that
 * gives no picture: CAM_LOST after VIS_CAM_TIMEOUT_US, and the reports are not valid; valid again
 * within 1 s of the camera's return.
 */
static void s_camera_failures(void)
{
    hover_on();
    UT_ASSERT((status_now() & HAL_VIS_ST_LIDAR) != 0u);
    UT_ASSERT(sim_command(&W, "cam fault left freeze"));
    run(0.5);
    UT_ASSERT(vis_fault(VIS_FLT_CAM_FROZEN));
    UT_EQ(status_now() & HAL_VIS_ST_CAM_L, 0u);
    UT_EQ(status_now() & (HAL_VIS_ST_VALID | HAL_VIS_ST_LIDAR), HAL_VIS_ST_VALID | HAL_VIS_ST_LIDAR);
    UT_ASSERT((status_now() & HAL_VIS_ST_CAM_R) != 0u);
    UT_ASSERT(sim_command(&W, "cam fault left none"));
    run(1.0);
    UT_ASSERT(!vis_fault(VIS_FLT_CAM_FROZEN));
    UT_ASSERT((status_now() & HAL_VIS_ST_CAM_L) != 0u);
    UT_ASSERT(sim_command(&W, "lidar off"));
    run(0.5);
    UT_ASSERT(vis_fault(VIS_FLT_LID_LOST));
    UT_EQ(status_now() & HAL_VIS_ST_LIDAR, 0u);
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
 * @verifies HLR-VIS-004 HLR-VIS-012 HLR-VIS-041 HLR-VIS-058
 * One navigation source failed: the other is used, the NAV_SOURCE fault is held and the reports
 * stay valid. The two sources 10 deg apart in heading: NAV_DISAGREE, no navigation bit, not valid
 * (the lidar does not help without navigation). A camera turned on its mounting: ALIGN, still
 * valid by the lidar; not valid once the lidar is switched off.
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
    UT_EQ(status_now() & (HAL_VIS_ST_ALIGN | HAL_VIS_ST_VALID | HAL_VIS_ST_LIDAR), HAL_VIS_ST_VALID | HAL_VIS_ST_LIDAR);
    UT_ASSERT(sim_command(&W, "lidar off"));
    run(0.5);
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

/** Distance from a point to the nearest obstacle of the simulator's list (its footprint), m. */
static double to_truth(double n, double e)
{
    double best = 1e9;
    uint8_t i;
    for (i = 0u; i < W.obs.n; i++) {
        const sim_obst_t *o = &W.obs.o[i];
        double dn = n - o->n, de = e - o->e, along, across, d;
        if (o->shape == OBS_SHAPE_CYL) {
            d = hypot(dn, de) - o->half_len;
        } else {
            along = fabs(dn * o->c + de * o->s) - o->half_len;
            across = fabs(-dn * o->s + de * o->c) - o->half_wid;
            d = hypot(fmax(along, 0.0), fmax(across, 0.0));
        }
        if (d < best) best = d;
    }
    return best;
}

/** Distance from a point to a reported obstacle's box (0 inside), m. */
static double to_box(const hal_vis_obst_t *o, double bn, double be, double n, double e)
{
    double a = (double)o->hdg_deg * 3.14159265358979323846 / 180.0 - W.geo_conv;
    double dn = n - bn, de = e - be;
    double along = fabs(dn * cos(a) + de * sin(a)) - (double)o->half_len;
    double across = fabs(-dn * sin(a) + de * cos(a)) - (double)o->half_wid;
    return hypot(fmax(along, 0.0), fmax(across, 0.0));
}

/** Distance from a reported obstacle's box to the nearest real footprint, m (0: they meet). */
static double box_to_truth(const hal_vis_obst_t *r, double bn, double be)
{
    double best = to_truth(bn, be);
    uint8_t i;
    int k;
    for (i = 0u; i < W.obs.n; i++) {
        const sim_obst_t *o = &W.obs.o[i];
        for (k = 0; k < 32; k++) {
            double t = k * 2.0 * 3.14159265358979323846 / 32.0, pn, pe;
            if (o->shape == OBS_SHAPE_CYL) {
                pn = o->n + o->half_len * cos(t);
                pe = o->e + o->half_len * sin(t);
            } else {
                double u = (k % 8) / 4.0 - 1.0, sa, sb;
                int side = k / 8;
                sa = (side == 0) ? u : ((side == 1) ? 1.0 : ((side == 2) ? -u : -1.0));
                sb = (side == 0) ? -1.0 : ((side == 1) ? u : ((side == 2) ? 1.0 : -u));
                pn = o->n + sa * o->half_len * o->c - sb * o->half_wid * o->s;
                pe = o->e + sa * o->half_len * o->s + sb * o->half_wid * o->c;
            }
            best = fmin(best, to_box(r, bn, be, pn, pe));
        }
    }
    return best;
}

/**
 * @verifies HLR-VIS-021 HLR-VIS-031 HLR-VIS-032
 * The wall scenario's hover at Portland (flat ground) with three hidden obstacles 230 to 520 m
 * ahead and the wall at 800 m: over 10 s every reported obstacle's box comes within 10 m and
 * 10 % of its range of a real obstacle: no false detection, also at the picture's edges; and
 * none is reported beyond VIS_RPT_RANGE_MAX_M.
 */
static void s_no_false_detection(void)
{
    const scenario_t *sc;
    double t, worst = 0.0, far = 0.0;
    int reports = 0;
    UT_ASSERT(scn_load_dir("scenarios") > 0);
    sc = scn_find("obstacles_wall");
    UT_ASSERT(sc != NULL);
    if (sc == NULL) return;
    world_init(&W, "");
    UT_ASSERT(sim_scenario_run(&W, sc));
    run(1.0);
    UT_ASSERT(sim_command(&W, "obs add cyl n=-45 e=230 r=8 height=70 hidden=1"));
    UT_ASSERT(sim_command(&W, "obs add block n=35 e=340 len=30 wid=40 hdg=10 height=55 hidden=1"));
    UT_ASSERT(sim_command(&W, "obs add block n=-10 e=520 len=20 wid=60 height=40 hidden=1"));
    UT_ASSERT(sim_command(&W, "vision on"));
    run(2.0);
    for (t = 0.0; t < 10.0; t += 0.5) {
        const hal_vis_report_t *r = sim_vision_report(&W, 0u);
        uint8_t i;
        run(0.5);
        if (r == NULL) continue;
        for (i = 0u; i < r->n; i++) {
            double n, e, range, d;
            place(&r->obst[i], &n, &e);
            range = hypot(n - W.heli.pos[AX_X], e - W.heli.pos[AX_Y]);
            d = box_to_truth(&r->obst[i], n, e);
            reports++;
            if (d > 10.0 + 0.10 * range) {
                printf("    t %.1f: id %u at N %.0f E %.0f (range %.0f m) is %.0f m from every obstacle\n", world_time(&W), (unsigned)r->obst[i].id,
                       n, e, range, d);
            }
            worst = fmax(worst, d - (10.0 + 0.10 * range));
            far = fmax(far, range - fmax((double)r->obst[i].half_len, (double)r->obst[i].half_wid));
        }
    }
    printf("    %d obstacle reports; worst excess over the allowance %.0f m; farthest near side %.0f m\n", reports, worst, far);
    UT_ASSERT(reports > 20);
    UT_ASSERT(worst <= 0.0);
    UT_ASSERT(far <= (double)VIS_RPT_RANGE_MAX_M + 10.0);
}

void suite_vision_flights(void)
{
    static const ut_case_t cases[] = {
        { "vision: hover, a hidden block ahead reported on every link", s_hover_block },
        { "vision: camera failures", s_camera_failures },
        { "vision: navigation sources and alignment", s_nav_and_alignment },
        { "vision: links to the lanes", s_links },
        { "vision: calibration memory and power", s_calibration_and_power },
        { "vision: no false detection in the wall scenario", s_no_false_detection },
    };
    (void)ut_run("Vision flights", cases, UT_COUNT(cases));
}
