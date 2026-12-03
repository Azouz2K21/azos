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
#include "fcs_internal.h"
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

/** Lane A lists the crew alert c. */
static bool has_cas(int c)
{
    const msg_tlm_health_t *h = &W.lane[0].tlm.health;
    int i;
    for (i = 0; i < h->n_cas && i < (int)FCS_CAS_MAX; i++) {
        if (h->cas[i] == (uint8_t)c) return true;
    }
    return false;
}

/** Lane A's vision use holds the fault f. */
static bool lane_flt(fcs_vis_flt_t f)
{
    return (W.lane[0].fcs.p0.vis.flt.active & (1u << f)) != 0u;
}

/** What a stretch of time showed of the two cautions. */
typedef struct {
    double fail_t;  /**< When VISION FAIL was first listed, s from the start of the stretch (-1: never). */
    double lidar_t; /**< When LIDAR FAIL was first listed (-1: never). */
    double both_s;  /**< How long LIDAR FAIL was listed while the lane held the no-report fault. */
    double first_t; /**< When lane A first took the unit as talking (-1: it did not, or already had). */
} cautions_t;

/** Run s seconds, watching VISION FAIL and LIDAR FAIL of lane A. */
static void watch_cautions(double s, cautions_t *c)
{
    const double dt = 1.0 / WORLD_STEPS_PER_S;
    const bool talked0 = W.lane[0].fcs.p0.vis.talked;
    double t;
    c->fail_t = -1.0;
    c->lidar_t = -1.0;
    c->both_s = 0.0;
    c->first_t = -1.0;
    for (t = 0.0; t < s; t += dt) {
        run(dt);
        if (!talked0 && c->first_t < 0.0 && W.lane[0].fcs.p0.vis.talked) c->first_t = t;
        if (c->fail_t < 0.0 && has_cas(CAS_VISION_FAIL)) c->fail_t = t;
        if (c->lidar_t < 0.0 && has_cas(CAS_LIDAR_FAIL)) c->lidar_t = t;
        if (has_cas(CAS_LIDAR_FAIL) && lane_flt(FVS_FLT_NOREP)) c->both_s += dt;
    }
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

/**
 * @verifies HLR-FCS-308 HLR-FCS-363 HLR-FCS-073 HLR-HAL-102 LLR-FCS-CAS-010 LLR-FCS-CAS-830
 * One caution per cause. On the ground at noon, every link corrupt before the unit is switched
 * on (each frame fails the link's frame check in the lane's HAL): VISION FAIL comes 10 s after
 * the first frame (FVS_START_MS), alone; the lane holds the no-report fault with the reason
 * "frame" and its LIDAR FAIL fault, which is not shown. The links good again: VISION FAIL ends
 * and LIDAR FAIL is never shown. The lidar switched off, the reports still accepted (valid by
 * the cameras): LIDAR FAIL alone. Every link cut (the unit no longer heard): VISION FAIL comes
 * and LIDAR FAIL goes with it, at once. The links back, the lidar still off: when VISION FAIL's
 * fault ends LIDAR FAIL is shown again. A unit powered with every link cut (silent from power-up): no caution,
 * for 15 s (no configuration tells the lanes that it is fitted).
 */
static void s_no_report(void)
{
    cautions_t c;
    double first, fail;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start ground_run hdg=90"));
    UT_ASSERT(sim_command(&W, "env cloud 1500 0"));
    UT_ASSERT(sim_command(&W, "vision link all corrupt"));
    UT_ASSERT(sim_command(&W, "vision on"));
    watch_cautions(14.0, &c);
    first = c.first_t;
    fail = c.fail_t;
    printf("    links corrupt from power-up: the first frame %.2f s after the switch, VISION FAIL %.2f s after it, LIDAR FAIL "
           "%s; refused by the HAL %u, reports accepted %u\n",
           first, fail - first, (c.lidar_t < 0.0) ? "never" : "SHOWN", (unsigned)W.vis.link[0].bad, (unsigned)W.vis.link[0].good);
    UT_ASSERT(first >= 0.0);
    UT_ASSERT(fail - first >= (double)FVS_START_MS / 1000.0 && fail - first <= (double)FVS_START_MS / 1000.0 + 0.2);
    UT_ASSERT(c.lidar_t < 0.0);
    UT_ASSERT(lane_flt(FVS_FLT_FAIL) && lane_flt(FVS_FLT_NOREP) && lane_flt(FVS_FLT_LIDAR));
    UT_EQ(W.lane[0].fcs.p0.vis.flt.detail[FVS_FLT_NOREP], FVS_REF_FRAME);
    UT_ASSERT(!lane_flt(FVS_FLT_REPORT)); /* the HAL's refusals are not the lane's */
    UT_ASSERT(!W.lane[0].fcs.p0.vis.heard);
    UT_EQ(W.vis.link[0].good, 0u);
    /* the links good: VISION FAIL ends (on at least FVS_FAIL_MIN_ON_MS), LIDAR FAIL never shown */
    UT_ASSERT(sim_command(&W, "vision link all ok"));
    watch_cautions(8.0, &c);
    UT_ASSERT(!has_cas(CAS_VISION_FAIL) && !has_cas(CAS_LIDAR_FAIL));
    UT_ASSERT(c.lidar_t < 0.0);
    UT_ASSERT(!lane_flt(FVS_FLT_NOREP) && !lane_flt(FVS_FLT_LIDAR));
    UT_ASSERT((status_now() & (HAL_VIS_ST_VALID | HAL_VIS_ST_LIDAR)) == (HAL_VIS_ST_VALID | HAL_VIS_ST_LIDAR));
    /* the lidar lost while the reports are accepted: LIDAR FAIL alone */
    UT_ASSERT(sim_command(&W, "lidar off"));
    watch_cautions(4.0, &c);
    printf("    lidar off, the reports accepted: LIDAR FAIL %.2f s after the switch, VISION FAIL %s\n", c.lidar_t,
           (c.fail_t < 0.0) ? "never" : "SHOWN");
    UT_ASSERT(c.lidar_t >= 0.0 && c.lidar_t < 2.5);
    UT_ASSERT(c.fail_t < 0.0);
    UT_ASSERT(has_cas(CAS_LIDAR_FAIL));
    /* every link cut (as a unit that stops sending): VISION FAIL, and LIDAR FAIL goes with it */
    UT_ASSERT(sim_command(&W, "vision link all off"));
    watch_cautions(4.0, &c);
    printf("    links cut: VISION FAIL %.2f s after it; LIDAR FAIL shown with the no-report fault for %.3f s\n", c.fail_t,
           c.both_s);
    UT_ASSERT(c.fail_t >= (double)FVS_FAIL_MS / 1000.0 && c.fail_t < (double)FVS_FAIL_MS / 1000.0 + 0.3);
    UT_ASSERT(has_cas(CAS_VISION_FAIL) && !has_cas(CAS_LIDAR_FAIL));
    UT_ASSERT(c.both_s <= 0.05); /* gone in the fault-management run that showed VISION FAIL, not after the off-delay */
    UT_ASSERT(lane_flt(FVS_FLT_NOREP) && lane_flt(FVS_FLT_LIDAR));
    UT_EQ(W.lane[0].fcs.p0.vis.flt.detail[FVS_FLT_NOREP], 0u); /* silent */
    /* the links back, the lidar still off: LIDAR FAIL again once the reports are accepted again
       and the no-report fault has ended with VISION FAIL's */
    UT_ASSERT(sim_command(&W, "vision link all ok"));
    watch_cautions(10.0, &c);
    printf("    links back, the lidar off: LIDAR FAIL %.2f s after it; shown with the no-report fault for %.3f s\n",
           c.lidar_t, c.both_s);
    UT_ASSERT(!has_cas(CAS_VISION_FAIL) && has_cas(CAS_LIDAR_FAIL));
    UT_ASSERT(c.both_s <= 0.05);
    UT_ASSERT(!lane_flt(FVS_FLT_NOREP) && !lane_flt(FVS_FLT_FAIL));
    /* a unit that never sends a frame: nothing */
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start ground_run hdg=90"));
    UT_ASSERT(sim_command(&W, "vision link all off"));
    UT_ASSERT(sim_command(&W, "vision on"));
    watch_cautions(15.0, &c);
    printf("    every link cut from power-up, 15 s: VISION FAIL %s, LIDAR FAIL %s (the unit runs: %s)\n",
           (c.fail_t < 0.0) ? "never" : "shown", (c.lidar_t < 0.0) ? "never" : "shown", W.vis.running ? "yes" : "no");
    UT_ASSERT(W.vis.running);
    UT_ASSERT(c.fail_t < 0.0 && c.lidar_t < 0.0);
    UT_ASSERT(!W.lane[0].fcs.p0.vis.talked);
    UT_EQ(W.lane[0].fcs.p0.vis.flt.active, 0u);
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
        { "vision: no report accepted, VISION FAIL alone", s_no_report },
        { "vision: no false detection in the wall scenario", s_no_false_detection },
    };
    (void)ut_run("Vision flights", cases, UT_COUNT(cases));
}
