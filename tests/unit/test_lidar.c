/**
 * @file test_lidar.c
 * @brief Unit tests of the simulated obstacle lidar (sim/lidar.c) and of the wire obstacles
 *        (sim/obstacles.c): the beams against ranges worked out by hand, an obstacle and a wire,
 *        the air at 1.55 um, rain, day and night, the sun, the scan timing with the cameras',
 *        the injected failures, the commands and the time a scan takes. The simulator is test
 *        equipment: its requirements are TE-LID-* in docs/design/night-sensing.md and TE-OBS-*
 *        in docs/design/obstacles.md, not HLRs.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "azos_port_host.h"
#include "commands.h"
#include "lidar.h"
#include "scenario.h"
#include "terrain.h"
#include "ut.h"
#include "world.h"

#define D2R (3.14159265358979323846 / 180.0)

static world_t W;

static void pose(double n, double e, double hgt, double phi, double theta, double psi)
{
    W.heli.pos[AX_X] = n;
    W.heli.pos[AX_Y] = e;
    W.heli.pos[AX_Z] = -(hgt + world_ground(&W, n, e));
    W.heli.phi = phi * D2R;
    W.heli.theta = theta * D2R;
    W.heli.psi = psi * D2R;
}

/** A clear, cloudless night (or noon with day). */
static void clear_world(int day)
{
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "env cloud 1500 0"));
    UT_ASSERT(sim_command(&W, "env vis 20000"));
    UT_ASSERT(sim_command(&W, day ? "env time 12" : "env time 23"));
}

static const hal_vis_beam_t *beam(int row, int col)
{
    return &W.lid.beam[W.lid.cur][row * LID_COLS + col];
}

static double range_of(const hal_vis_echo_t *e)
{
    return (double)e->range * (double)HAL_VIS_LID_LSB_M;
}

/** Elevation of a beam row relative to the boresight, rad. */
static double row_el(int row)
{
    return ((LID_ROWS - 1) * 0.5 - row) * LID_STEP_DEG * D2R;
}

/* TE-LID-001 TE-LID-002 */
static void t_flat_ground(void)
{
    const double h = 40.0 - LID_POS_Z_M;
    int r, bad = 0, n = 0;
    clear_world(0);
    pose(0.0, 0.0, 40.0, 0.0, 0.0, 0.0);
    sim_lidar_capture(&W);
    UT_EQ(W.lid.d_seq, 1u);
    UT_ASSERT(W.lid.d_valid);
    /* the middle column, every row that sees the ground within reach (730 m): h / sin(depression) */
    for (r = 0; r < LID_ROWS; r++) {
        const double dep = LID_TILT_DEG * D2R - row_el(r);
        const hal_vis_beam_t *b = beam(r, LID_COLS / 2);
        if (dep > 3.5 * D2R) {
            const double want = h / sin(dep);
            n++;
            /* within 0.4 %, and what a mounting error of 0.075 deg makes of a slanting beam */
            if (b->first.range == 0u || fabs(range_of(&b->first) - want) > want * (0.004 + 0.0013 / tan(dep)) + 0.3) bad++;
        } else if (dep < 0.0) {
            UT_EQ(b->first.range, 0u); /* sky */
        }
    }
    printf("    40 m above flat ground: %d rows of the middle column checked, %d off by more than 0.4 %%\n", n, bad);
    UT_ASSERT(n > 40);
    UT_EQ(bad, 0);
    /* one echo: first and last the same */
    UT_EQ(beam(LID_ROWS - 1, LID_COLS / 2)->first.range, beam(LID_ROWS - 1, LID_COLS / 2)->last.range);
    UT_EQ(W.lid.d_obst, 0u);
    UT_EQ(W.lid.d_wire, 0u);
}

/* TE-LID-002 TE-LID-003 */
static void t_slope(void)
{
    static float h[81 * 81];
    const double hl = 60.0 - LID_POS_Z_M;
    int i, j, r, n = 0, bad = 0;
    double amp_lo = 1e9;
    clear_world(0);
    /* a plane rising 25 % (14 deg) to the north */
    for (j = 0; j < 81; j++) {
        for (i = 0; i < 81; i++) h[j * 81 + i] = (float)(0.25 * (-2000.0 + 50.0 * j));
    }
    UT_ASSERT(terrain_set(&W.terrain, 81, 81, 50.0, -2000.0, -2000.0, h));
    pose(0.0, 0.0, 60.0, 0.0, 0.0, 0.0);
    sim_lidar_capture(&W);
    /* the middle column: every row looking down by more than 2 deg meets the slope, facing it, at
       (height - 0.25 x forward place) / (sin(depression) + 0.25 cos(depression)) */
    for (r = 0; r < LID_ROWS; r++) {
        const double dep = LID_TILT_DEG * D2R - row_el(r);
        const hal_vis_beam_t *b = beam(r, LID_COLS / 2);
        if (dep > 2.0 * D2R) {
            const double want = (hl - 0.25 * LID_POS_X_M) / (sin(dep) + 0.25 * cos(dep));
            n++;
            if (b->last.range == 0u || fabs(range_of(&b->last) - want) > want * 0.01 + 0.5) bad++;
            if (b->last.range != 0u && (double)b->last.amp < amp_lo) amp_lo = (double)b->last.amp;
        }
    }
    printf("    a 25 %% slope facing the lidar from 60 m: %d rows of the middle column checked, %d without the right "
           "echo, the weakest %.1f dB above the threshold\n",
           n, bad, amp_lo / (double)HAL_VIS_LID_AMP_PER_DB);
    UT_ASSERT(n > 40);
    UT_EQ(bad, 0);
    /* facing the lidar 70 to 250 m away, every beam returns well above the threshold */
    UT_ASSERT(amp_lo >= 10.0 * (double)HAL_VIS_LID_AMP_PER_DB);
}

/* TE-LID-002 TE-LID-003 */
static void t_block_and_wire(void)
{
    int r, c, wire_cols = 0, near_ok = 0;
    char cmd[64];
    clear_world(0);
    pose(0.0, 0.0, 30.0, 0.0, 0.0, 0.0);
    /* a block 20 m wide and 60 m high whose near face is 200 m ahead */
    UT_ASSERT(sim_command(&W, "obs add block n=210 e=0 len=20 wid=20 height=60 hidden=1"));
    sim_lidar_capture(&W);
    for (r = 0; r < LID_ROWS; r++) {
        for (c = 0; c < LID_COLS; c++) {
            const hal_vis_beam_t *b = beam(r, c);
            const double a = (c - (LID_COLS - 1) * 0.5) * LID_STEP_DEG * D2R;
            if (fabs(a) < 2.0 * D2R && fabs(row_el(r) - LID_TILT_DEG * D2R) < 4.0 * D2R && b->first.range > 0u &&
                fabs(range_of(&b->first) * cos(a) - (200.0 - LID_POS_X_M)) < 1.0) {
                near_ok++;
            }
        }
    }
    printf("    block 200 m ahead: %d beams on its near face, %u obstacle beams\n", near_ok, (unsigned)W.lid.d_obst);
    UT_ASSERT(near_ok > 200);
    UT_ASSERT(W.lid.d_obst > 300u);
    /* a 25 mm wire across the track, its top 30 m up: 300 m ahead seen in every column at night */
    UT_ASSERT(sim_command(&W, "obs clear"));
    UT_ASSERT(sim_command(&W, "obs add wire n1=300 e1=-300 n2=300 e2=300 height=30 hidden=1"));
    UT_NEAR(W.obs.o[0].half_wid, 0.0125, 1e-9);
    sim_lidar_capture(&W);
    for (c = 0; c < LID_COLS; c++) {
        for (r = 0; r < LID_ROWS; r++) {
            const hal_vis_beam_t *b = beam(r, c);
            const double a = (c - (LID_COLS - 1) * 0.5) * LID_STEP_DEG * D2R;
            if (b->first.range > 0u && fabs(range_of(&b->first) * cos(a) - (300.0 - LID_POS_X_M)) < 1.0) {
                wire_cols++;
                break;
            }
        }
    }
    printf("    25 mm wire 300 m ahead at night: in %d of %d columns\n", wire_cols, LID_COLS);
    UT_EQ(wire_cols, LID_COLS);
    UT_ASSERT(W.lid.d_wire >= (uint32_t)LID_COLS);
    /* 600 m ahead: beyond its reach (about 420 m) */
    snprintf(cmd, sizeof(cmd), "obs move %u dn=300", (unsigned)W.obs.o[0].id);
    UT_ASSERT(sim_command(&W, cmd));
    sim_lidar_capture(&W);
    UT_EQ(W.lid.d_wire, 0u);
    /* 400 m ahead: seen at night, not at noon (the daylight raises the threshold) */
    snprintf(cmd, sizeof(cmd), "obs move %u dn=-200", (unsigned)W.obs.o[0].id);
    UT_ASSERT(sim_command(&W, cmd));
    sim_lidar_capture(&W);
    printf("    wire 400 m ahead: %u beams at night", (unsigned)W.lid.d_wire);
    UT_ASSERT(W.lid.d_wire > 100u);
    UT_ASSERT(sim_command(&W, "env time 12"));
    sim_lidar_capture(&W);
    printf(", %u at noon\n", (unsigned)W.lid.d_wire);
    UT_EQ(W.lid.d_wire, 0u);
}

/* TE-LID-004 */
static void t_weather(void)
{
    uint32_t clear, fog;
    double s20 = sim_lidar_sigma(20000.0, 0.0, false), s3 = sim_lidar_sigma(3000.0, 0.0, false);
    double s300 = sim_lidar_sigma(300.0, 0.0, false);
    /* Kim: haze is seen through far better at 1.55 um, fog not */
    UT_NEAR(s20, 3.912 / 20000.0 * pow(1550.0 / 550.0, -1.3), 1e-3 * s20);
    UT_NEAR(s3, 3.912 / 3000.0 * pow(1550.0 / 550.0, -(0.16 * 3.0 + 0.34)), 1e-3 * s3);
    UT_NEAR(s300, 3.912 / 300.0, 1e-9);
    UT_NEAR(sim_lidar_sigma(300.0, 1.0, false) - s300, CAM_RAIN_EXT, 1e-12);
    UT_NEAR(sim_lidar_sigma(300.0, 0.0, true) - s300, 3.912 / CAM_CLOUD_VIS_M, 1e-9);
    clear_world(0);
    pose(0.0, 0.0, 30.0, 0.0, 0.0, 0.0);
    sim_lidar_capture(&W);
    clear = W.lid.d_echoes;
    UT_EQ(W.lid.d_rain, 0u);
    UT_ASSERT(sim_command(&W, "env vis 300"));
    sim_lidar_capture(&W);
    fog = W.lid.d_echoes;
    UT_NEAR(W.lid.d_sigma, 3.912 / 300.0, 3.912 / 300.0 * 4.0 * LID_EXT_ERR);
    printf("    ground echoes 30 m up at night: %u in clear air, %u in fog of 300 m\n", (unsigned)clear, (unsigned)fog);
    UT_ASSERT(fog * 2u < clear);
    /* heavy rain: weak echoes of drops, near, in about LID_RAIN_P of the beams */
    UT_ASSERT(sim_command(&W, "env vis 20000"));
    UT_ASSERT(sim_command(&W, "env rain 1"));
    sim_lidar_capture(&W);
    printf("    heavy rain: %u beams with a drop's echo first (%.1f %%)\n", (unsigned)W.lid.d_rain,
           100.0 * W.lid.d_rain / (double)(LID_ROWS * LID_COLS));
    UT_ASSERT(W.lid.d_rain > (uint32_t)(0.5 * LID_RAIN_P * LID_ROWS * LID_COLS));
    UT_ASSERT(W.lid.d_rain < (uint32_t)(1.5 * LID_RAIN_P * LID_ROWS * LID_COLS));
    {
        /* every echo that near is a drop's (the ground is 116 m away at the nearest) */
        int k;
        uint32_t near = 0u;
        for (k = 0; k < LID_ROWS * LID_COLS; k++) {
            const hal_vis_beam_t *b = &W.lid.beam[W.lid.cur][k];
            if (b->first.range > 0u && range_of(&b->first) < LID_RAIN_FAR_M + 1.0) near++;
        }
        UT_EQ(near, W.lid.d_rain);
    }
}

/* TE-LID-005 */
static void t_day_night_and_sun(void)
{
    uint32_t night, noon;
    cam_scene_t *cs = (cam_scene_t *)calloc(1u, sizeof(cam_scene_t));
    double az, el;
    int c, r, hit_far = 0, hit_sun = 0;
    clear_world(0);
    pose(0.0, 0.0, 30.0, 0.0, 0.0, 0.0);
    sim_lidar_capture(&W);
    night = W.lid.d_echoes;
    UT_NEAR(W.lid.d_bg, 0.0, 1e-3);
    UT_ASSERT(sim_command(&W, "env time 12"));
    sim_lidar_capture(&W);
    noon = W.lid.d_echoes;
    printf("    ground echoes 30 m up: %u at night, %u at noon (background %.2f)\n", (unsigned)night, (unsigned)noon, W.lid.d_bg);
    UT_ASSERT(W.lid.d_bg > 0.5);
    UT_ASSERT(noon < night);
    /* a low sun straight ahead: a wire across it is lost in the beams round the sun only */
    UT_ASSERT(sim_command(&W, "env time 18.6"));
    cam_scene_latch(&W, NULL, cs);
    UT_ASSERT(cs->sun_el > 2.0 * D2R && cs->sun_el < 9.0 * D2R);
    az = atan2(cs->sun[AX_Y], cs->sun[AX_X]);
    el = cs->sun_el;
    free(cs);
    pose(0.0, 0.0, 30.0, 0.0, 0.0, az / D2R);
    {
        char cmd[160];
        const double d = 200.0, ln = 30.0 - LID_POS_Z_M + d * tan(el);
        snprintf(cmd, sizeof(cmd), "obs add wire n1=%.2f e1=%.2f n2=%.2f e2=%.2f top_msl=%.2f hidden=1",
                 d * cos(az) - 300.0 * sin(az), d * sin(az) + 300.0 * cos(az), d * cos(az) + 300.0 * sin(az),
                 d * sin(az) - 300.0 * cos(az), W.geo_elev + ln + 0.0125);
        UT_ASSERT(sim_command(&W, cmd));
    }
    sim_lidar_capture(&W);
    for (c = 0; c < LID_COLS; c++) {
        const double a = (c - (LID_COLS - 1) * 0.5) * LID_STEP_DEG;
        int seen = 0;
        for (r = 0; r < LID_ROWS && row_el(r) > LID_TILT_DEG * D2R; r++) { /* above the horizon: not the ground */
            const hal_vis_beam_t *b = beam(r, c);
            if (b->first.range > 0u && fabs(range_of(&b->first) * cos(a * D2R) - (200.0 - LID_POS_X_M)) < 2.0) seen = 1;
        }
        if (fabs(a) < 0.5 && seen) hit_sun++;
        if (fabs(a) > 5.0 && seen) hit_far++;
    }
    printf("    wire across a low sun: seen in %d columns away from the sun, %d within half a degree of it\n", hit_far, hit_sun);
    UT_EQ(hit_sun, 0);
    UT_ASSERT(hit_far > 100);
}

/* TE-LID-006 */
static void t_timing(void)
{
    uint32_t k, seq0;
    clear_world(0);
    pose(0.0, 0.0, 30.0, 0.0, 0.0, 0.0);
    UT_ASSERT(sim_command(&W, "vision on"));
    UT_ASSERT(W.lid.enabled);
    for (k = 0u; k < (uint32_t)LID_PERIOD_STEPS * 2u && !(W.lid.busy && W.lid.phase == 0u); k++) world_step(&W);
    UT_ASSERT(W.lid.on && W.lid.busy); /* the sync: the cameras expose, the lidar starts its scan */
    seq0 = W.lid.seq;
    for (k = 1u; k < (uint32_t)LID_LATENCY_STEPS; k++) world_step(&W);
    UT_EQ(W.lid.d_seq, seq0 - 1u);
    world_step(&W);
    UT_EQ(W.lid.d_seq, seq0);
    UT_ASSERT(!W.lid.busy);
    /* the scan and the cameras' frame of the same sync carry the same time */
    UT_EQ(W.lid.d_t_us, sim_camera_frame(&W)->t_us);
    for (k = 0u; k < (uint32_t)LID_PERIOD_STEPS; k++) world_step(&W);
    UT_EQ(W.lid.d_seq, seq0 + 1u);
    /* switched off: no scans; the vision computer off: none either */
    UT_ASSERT(sim_command(&W, "lidar off"));
    for (k = 0u; k < (uint32_t)LID_PERIOD_STEPS; k++) world_step(&W);
    UT_ASSERT(!W.lid.on);
    UT_EQ(W.lid.d_seq, 0u);
    UT_ASSERT(sim_command(&W, "lidar on"));
    UT_ASSERT(sim_command(&W, "vision off"));
    for (k = 0u; k < (uint32_t)LID_PERIOD_STEPS * 2u; k++) world_step(&W);
    UT_ASSERT(!W.lid.on);
    UT_EQ(W.lid.d_seq, 0u);
}

/* TE-LID-007 */
static void t_failures(void)
{
    static hal_vis_beam_t keep[LID_ROWS * LID_COLS];
    int k, sat = 1, win = 1, leak = 0;
    uint32_t echoes;
    clear_world(0);
    pose(0.0, 0.0, 30.0, 0.0, 0.0, 0.0);
    sim_lidar_capture(&W);
    echoes = W.lid.d_echoes;
    memcpy(keep, W.lid.beam[W.lid.cur], sizeof(keep));
    /* frozen: the same echoes, the counter running */
    UT_ASSERT(sim_command(&W, "lidar fault freeze"));
    pose(50.0, 0.0, 60.0, 0.0, 5.0, 10.0);
    sim_lidar_capture(&W);
    UT_EQ(W.lid.d_seq, 2u);
    UT_ASSERT(memcmp(keep, W.lid.beam[W.lid.cur], sizeof(keep)) == 0);
    /* failed: not delivered */
    UT_ASSERT(sim_command(&W, "lidar fault fail"));
    sim_lidar_capture(&W);
    UT_ASSERT(!W.lid.d_valid);
    /* bloom: every echo saturated, spread across */
    UT_ASSERT(sim_command(&W, "lidar fault bloom"));
    pose(0.0, 0.0, 30.0, 0.0, 0.0, 0.0);
    UT_ASSERT(sim_command(&W, "obs add cyl n=150 e=0 r=1 height=60 hidden=1"));
    sim_lidar_capture(&W);
    UT_ASSERT(W.lid.d_valid);
    for (k = 0; k < LID_ROWS * LID_COLS; k++) {
        const hal_vis_beam_t *b = &W.lid.beam[W.lid.cur][k];
        if (b->first.range > 0u && b->first.amp != HAL_VIS_LID_AMP_SAT) sat = 0;
    }
    UT_ASSERT(sat);
    /* blind: the window's echo first everywhere, a few beams see past it */
    UT_ASSERT(sim_command(&W, "lidar fault blind"));
    sim_lidar_capture(&W);
    for (k = 0; k < LID_ROWS * LID_COLS; k++) {
        const hal_vis_beam_t *b = &W.lid.beam[W.lid.cur][k];
        if (fabs(range_of(&b->first) - LID_WINDOW_M) > 0.05) win = 0;
        if (b->last.range != b->first.range) leak++;
    }
    printf("    blind: %d of %u beams with an echo see past the window\n", leak, (unsigned)echoes);
    UT_ASSERT(win);
    UT_ASSERT(leak > 0 && leak < (int)echoes / 4);
    /* bit: the scans come, the test says failed */
    UT_ASSERT(sim_command(&W, "lidar fault bit"));
    sim_lidar_capture(&W);
    UT_ASSERT(W.lid.d_valid);
    UT_EQ(W.lid.d_bit, 1u);
    UT_ASSERT(sim_command(&W, "fault clear"));
    UT_EQ(W.lid.fault, LID_FAULT_NONE);
}

/* TE-LID-008 */
static void t_commands_and_status(void)
{
    char t[64];
    static char js[LID_JSON_MAX];
    clear_world(0);
    UT_ASSERT(!sim_lidar_fault_text(&W, t, sizeof(t)));
    UT_ASSERT(sim_command(&W, "lidar fault blind"));
    UT_ASSERT(sim_lidar_fault_text(&W, t, sizeof(t)));
    UT_ASSERT(strcmp(t, "lidar fault blind") == 0);
    UT_ASSERT(!sim_command(&W, "lidar fault smoke"));
    UT_EQ(W.lid.fault, LID_FAULT_BLIND);
    UT_ASSERT(!sim_command(&W, "lidar"));
    UT_ASSERT(!sim_command(&W, "lidar dim"));
    UT_ASSERT(sim_command(&W, "lidar off"));
    UT_ASSERT(!W.lid.enabled);
    UT_ASSERT(sim_lidar_fault_text(&W, t, sizeof(t)));
    UT_ASSERT(strcmp(t, "lidar off") == 0);
    UT_ASSERT(sim_command(&W, "fault clear"));
    UT_ASSERT(W.lid.enabled);
    UT_ASSERT(sim_lidar_json(&W, js, sizeof(js)) > 0u);
    UT_ASSERT(strstr(js, "\"enabled\":true") != NULL);
    UT_ASSERT(strstr(js, "\"cols\":160") != NULL);
    UT_ASSERT(strstr(js, "\"fault\":\"none\"") != NULL);
}

/* TE-OBS-001 (wires) */
static void t_wire_obstacles(void)
{
    hal_obstacles_t up;
    const sim_obst_t *o;
    clear_world(0);
    UT_ASSERT(sim_command(&W, "obs add wire n1=100 e1=-50 n2=100 e2=50"));
    o = &W.obs.o[0];
    UT_EQ(o->shape, OBS_SHAPE_WIRE);
    UT_NEAR(o->half_len, 50.0, 1e-6);
    UT_NEAR(o->half_wid, OBS_WIRE_DIA_M * 0.5, 1e-9);
    UT_NEAR(o->top - o->ground, OBS_WIRE_HEIGHT_M, 1e-6);
    UT_NEAR(o->top - o->bottom, OBS_WIRE_DIA_M, 1e-9);
    UT_ASSERT(sim_command(&W, "obs add wire n1=200 e1=-50 n2=200 e2=50 dia=0.01 height=40 hidden=1"));
    UT_NEAR(W.obs.o[1].half_wid, 0.005, 1e-9);
    UT_ASSERT(!sim_command(&W, "obs add wire n1=200 e1=-50 n2=200 e2=50 dia=0.5"));
    UT_ASSERT(!sim_command(&W, "obs add wire n=200 e=0 dia=0.02"));
    UT_ASSERT(!sim_command(&W, "obs add wire n1=200 e1=-50 n2=200 e2=50 thick=2"));
    UT_ASSERT(sim_command(&W, "obs move 1 height=35 dia=0.03"));
    UT_NEAR(W.obs.o[0].top - W.obs.o[0].ground, 35.0, 1e-6);
    UT_NEAR(W.obs.o[0].half_wid, 0.015, 1e-9);
    /* uploaded (not hidden) as a box at least OBS_HALF_MIN_M wide, hanging at its height */
    sim_obstacles_upload(&W, &up, 1u, W.geo_elev);
    UT_EQ(up.n, 1u);
    UT_NEAR(up.obst[0].half_wid, OBS_HALF_MIN_M, 1e-6);
    UT_NEAR(up.obst[0].top - up.obst[0].bottom, 0.03, 1e-3);
    /* touched within OBS_HALF_MIN_M */
    pose(100.0, 0.0, 35.0 + 0.2, 0.0, 0.0, 0.0);
    UT_ASSERT(sim_obstacles_clearance(&W, &W.obs.o[0], NULL) <= 0.0);
}

/* TE-LID-009 */
static void t_time_of_a_scan(void)
{
    enum { N = 10 };
    double ms_flat, ms_hills;
    int i, j;
    static float h[81 * 81];
    clear_world(0);
    pose(0.0, 0.0, 60.0, 0.0, 0.0, 0.0);
    UT_ASSERT(sim_command(&W, "obs add block n=300 e=20 len=20 wid=20 height=60 hidden=1"));
    UT_ASSERT(sim_command(&W, "obs add wire n1=250 e1=-200 n2=250 e2=200 height=40 hidden=1"));
    {
        const uint32_t t0 = azos_port_host_cpu_us();
        for (i = 0; i < N; i++) sim_lidar_capture(&W);
        ms_flat = (double)(uint32_t)(azos_port_host_cpu_us() - t0) / 1000.0 / N;
    }
    for (j = 0; j < 81; j++) {
        for (i = 0; i < 81; i++) h[j * 81 + i] = (float)(60.0 * sin(0.37 * i) * cos(0.23 * j) + 3.0 * i);
    }
    UT_ASSERT(terrain_set(&W.terrain, 81, 81, 500.0, -20000.0, -20000.0, h));
    pose(0.0, 0.0, 60.0, 0.0, 0.0, 0.0);
    {
        const uint32_t t0 = azos_port_host_cpu_us();
        for (i = 0; i < N; i++) sim_lidar_capture(&W);
        ms_hills = (double)(uint32_t)(azos_port_host_cpu_us() - t0) / 1000.0 / N;
    }
    printf("    processor time of a scan: %.2f ms over flat ground, %.2f ms over the hills (10 a second)\n", ms_flat, ms_hills);
    UT_ASSERT(W.lid.d_echoes > 1000u);
    UT_ASSERT(ms_hills < 60.0);
}

/* TE-LID-010: the interactive simulator's default (world_t.vis_auto, sim/sitl_main.c) */
static void t_fitted_default(void)
{
    static scenario_t sc;
    char err[128];
    /* the tests' world: nothing is switched on by itself, a scenario changes nothing */
    world_init(&W, "");
    UT_ASSERT(!W.vis_auto && !W.vis.on);
    UT_ASSERT(scn_parse("name T\nstart air height=40\n", "t", &sc, err, sizeof(err)));
    UT_ASSERT(sim_scenario_run(&W, &sc));
    UT_ASSERT(!W.vis.on);
    UT_ASSERT(sim_command(&W, "scn stop"));
    UT_ASSERT(!W.vis.on);
    UT_ASSERT(sim_command(&W, "vision on"));
    UT_ASSERT(sim_scenario_run(&W, &sc));
    UT_ASSERT(W.vis.on); /* not touched */
    /* as the interactive simulator starts: the vision computer on, the lidar with it */
    world_init(&W, "");
    W.vis_auto = true;
    UT_ASSERT(sim_command(&W, "vision on"));
    UT_ASSERT(sim_command(&W, "start air height=60 speed=0 hdg=0"));
    {
        int k;
        for (k = 0; k < (int)(2.0 * WORLD_STEPS_PER_S); k++) world_step(&W);
    }
    UT_ASSERT(W.vis.on && W.vis.running);
    UT_ASSERT(W.lid.enabled && W.lid.on);
    /* a scenario that does not say so runs without it, as the scenario tests run it */
    UT_ASSERT(sim_scenario_run(&W, &sc));
    UT_ASSERT(!W.vis.on);
    /* stopped, or another start: free flying again, the vision computer on */
    UT_ASSERT(sim_command(&W, "scn stop"));
    UT_ASSERT(W.vis.on);
    UT_ASSERT(sim_scenario_run(&W, &sc));
    UT_ASSERT(!W.vis.on);
    UT_ASSERT(sim_command(&W, "start air height=60 speed=0 hdg=0"));
    UT_ASSERT(W.vis.on);
    /* a scenario that asks for it has it (its line runs at the scenario's time 0) */
    UT_ASSERT(scn_parse("name T\nstart air height=40\nvision on\n", "t", &sc, err, sizeof(err)));
    UT_ASSERT(sim_scenario_run(&W, &sc));
    UT_ASSERT(!W.vis.on);
    {
        int k;
        W.hold = false; /* the flight released: the scenario's time runs */
        for (k = 0; k < (int)(0.5 * WORLD_STEPS_PER_S); k++) {
            world_step(&W);
            sim_tick(&W);
        }
    }
    UT_ASSERT(W.vis.on);
    /* switched off by the crew in free flying: stays off (a start is not a scenario's end) */
    UT_ASSERT(sim_command(&W, "scn stop"));
    UT_ASSERT(sim_command(&W, "vision off"));
    UT_ASSERT(sim_command(&W, "start air height=60 speed=0 hdg=0"));
    UT_ASSERT(!W.vis.on);
}

void suite_lidar(void)
{
    static const ut_case_t cases[] = {
        { "lidar: beams over flat ground", t_flat_ground },
        { "lidar: a block and a wire", t_block_and_wire },
        { "lidar: a slope facing it", t_slope },
        { "lidar: haze, fog and rain at 1.55 um", t_weather },
        { "lidar: day, night and a low sun", t_day_night_and_sun },
        { "lidar: scan rate and latency with the cameras", t_timing },
        { "lidar: failed, frozen, bloomed, blinded, BIT", t_failures },
        { "lidar: commands and status", t_commands_and_status },
        { "lidar: on with the vision computer in free flying, a scenario says itself", t_fitted_default },
        { "obstacles: wires", t_wire_obstacles },
        { "lidar: time of a scan", t_time_of_a_scan },
    };
    (void)ut_run("Obstacle lidar and wires (simulator)", cases, UT_COUNT(cases));
}
