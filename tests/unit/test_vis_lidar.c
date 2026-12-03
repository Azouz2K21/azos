/**
 * @file test_vis_lidar.c
 * @brief Unit tests of the vision computer's lidar path (apps/vision/src/vis_lidar.c and its use in
 *        vis_pipe.c and vis_app.c): the ground followed over flat ground and hills, a block and a
 *        wire standing above it, rain left out, the scan's own check, the reach in the weather,
 *        the hysteresis of the choice of sensors, and exposures with the lidar alone, the cameras
 *        alone and both. The scans are the simulated lidar's (sim/lidar.c).
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "camera.h"
#include "commands.h"
#include "lidar.h"
#include "terrain.h"
#include "ut.h"
#include "vis_app.h"
#include "vis_lidar.h"
#include "vis_pipe.h"
#include "vision_unit.h"
#include "world.h"

void suite_vis_lidar(void);

#define D2R (3.14159265358979323846 / 180.0)
/** Releases the step processes have for one picture: 8 per minor frame, 16 minor frames in 100 ms. */
#define RELEASES_PER_PICTURE (VIS_STEPS * 16u)

static world_t W;
static vis_pipe_t P;
/** Rows of the scan made to return nothing (a dropout) before the vision computer works on it:
    drop0 to drop1, none when drop0 < 0. */
static int g_drop0 = -1;
static int g_drop1 = -1;

/* ---- Helpers ---------------------------------------------------------------------------------- */

static void calib_of(int eye, hal_vis_calib_t *c)
{
    cam_lens_t L;
    int i;
    sim_camera_lens(eye, &L);
    memset(c, 0, sizeof(*c));
    c->width = CAM_W;
    c->height = CAM_H;
    c->fx = (float)L.fx;
    c->fy = (float)L.fy;
    c->cx = (float)L.cx;
    c->cy = (float)L.cy;
    c->k1 = (float)L.k1;
    c->k2 = (float)L.k2;
    c->p1 = (float)L.p1;
    c->p2 = (float)L.p2;
    for (i = 0; i < AX_N; i++) {
        c->pos[i] = (float)L.pos[i];
        c->rot[i] = (float)L.rot[i];
    }
    c->tilt = (float)(CAM_TILT_DEG * D2R);
}

/** A cloudless night (day: noon), the cameras on and the pipeline ready with the lidar fitted. */
static void scene(int day)
{
    hal_vis_calib_t c[HAL_VIS_EYES];
    hal_vis_lid_cal_t lc;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "env cloud 1500 0"));
    UT_ASSERT(sim_command(&W, "env vis 20000"));
    UT_ASSERT(sim_command(&W, day ? "env time 12" : "env time 23"));
    UT_ASSERT(sim_command(&W, "cam on"));
    calib_of(CAM_LEFT, &c[HAL_VIS_LEFT]);
    calib_of(CAM_RIGHT, &c[HAL_VIS_RIGHT]);
    UT_ASSERT(vis_pipe_init(&P, c));
    sim_lidar_calib(&lc);
    UT_ASSERT(vis_pipe_lidar(&P, &lc));
}

static void pose(double n, double e, double hgt, double phi, double theta, double psi)
{
    W.heli.pos[AX_X] = n;
    W.heli.pos[AX_Y] = e;
    W.heli.pos[AX_Z] = -(hgt + world_ground(&W, n, e));
    W.heli.phi = phi * D2R;
    W.heli.theta = theta * D2R;
    W.heli.psi = psi * D2R;
}

static void fix_of(vis_fix_t *f)
{
    double psi = fmod(W.heli.psi + W.geo_conv + 4.0 * 3.14159265358979323846, 2.0 * 3.14159265358979323846);
    memset(f, 0, sizeof(*f));
    f->phi = (float)W.heli.phi;
    f->theta = (float)W.heli.theta;
    f->psi = (float)psi;
    f->pos = world_geo(&W, W.heli.pos[AX_X], W.heli.pos[AX_Y]);
    f->alt = (float)(W.geo_elev - W.heli.pos[AX_Z]);
    f->height = (float)(-W.heli.pos[AX_Z] - world_ground(&W, W.heli.pos[AX_X], W.heli.pos[AX_Y]));
    f->valid = AZOS_TRUE;
}

/** One exposure now: a scan (and a picture pair when pair), the pipeline run on it to the end;
    the outcome. */
static uint8_t exposure(int pair, int use_cams, int trust)
{
    const cam_frame_t *f = NULL;
    vis_fix_t fix;
    uint32_t guard = 0u;
    sim_lidar_capture(&W);
    if (g_drop0 >= 0) {
        int r;
        for (r = g_drop0; r <= g_drop1; r++) {
            memset(&W.lid.beam[W.lid.cur][r * (int)HAL_VIS_LID_COLS], 0, HAL_VIS_LID_COLS * sizeof(hal_vis_beam_t));
        }
    }
    if (pair) {
        sim_camera_capture(&W, NULL, NULL);
        f = sim_camera_frame(&W);
    }
    fix_of(&fix);
    vis_pipe_start_with(&P, pair ? f->px[CAM_LEFT] : NULL, pair ? f->px[CAM_RIGHT] : NULL, W.lid.beam[W.lid.cur],
                        use_cams ? AZOS_TRUE : AZOS_FALSE, trust ? AZOS_TRUE : AZOS_FALSE, &fix);
    while (P.stage != (azos_u8)VIS_ST_IDLE && guard++ < 10000u) (void)vis_pipe_step(&P);
    UT_ASSERT(P.stage == (azos_u8)VIS_ST_IDLE);
    return P.outcome;
}

/** Lidar-only exposures until the map is placed; then n more. */
static void scans(int n)
{
    int k = 0;
    while (k < 40 && exposure(0, 0, 1) == (azos_u8)VIS_OUT_PLACE) k++;
    UT_EQ(P.outcome, VIS_OUT_MAPPED);
    for (k = 0; k < n; k++) UT_EQ(exposure(0, 0, 1), VIS_OUT_MAPPED);
}

/** Place of a map obstacle in the simulator's frame (north, east, m). */
static void obj_place(const vis_obj_t *o, double *n, double *e)
{
    world_geo_local(&W, (double)o->pos.lat * 180.0 / 2147483648.0, (double)o->pos.lon * 180.0 / 2147483648.0, n, e);
}

/* ---- Cases ------------------------------------------------------------------------------------ */

/**
 * @verifies HLR-VIS-052 HLR-VIS-053 LLR-VIS-LID-001 LLR-VIS-LID-002 LLR-VIS-LID-003 LLR-VIS-LID-004
 *           LLR-VIS-LID-005 LLR-VIS-LID-006 LLR-VIS-LID-007 LLR-VIS-LID-008 LLR-VIS-LID-009
 *           LLR-VIS-LID-010 LLR-VIS-LID-011 LLR-VIS-LID-014 LLR-VIS-LID-016 LLR-VIS-RCT-015
 * Flat ground at night, 60 m up, level and banked 10 deg and pitched 5 deg down: every echo is
 * ground, no obstacle echo is kept and the map holds no obstacle. Hills (slopes up to about 30 %)
 * flown toward from 80 m up in four headings: no obstacle echo kept, no obstacle. The hilly
 * mission's ridge 200 m ahead, from 100 m up, the lowest row of the scan on its face too high for
 * the first-ground rule: with the three rows above it returning nothing, still no obstacle echo
 * kept (the run rule looks past them).
 */
static void t_lid_ground(void)
{
    static float h[121 * 121];
    int i, j, k;
    scene(0);
    pose(0.0, 0.0, 60.0, 0.0, 0.0, 0.0);
    scans(4);
    printf("    flat, level: %u echoes, %u ground, %u obstacle echoes, %u kept\n", (unsigned)P.lid.st.echoes,
           (unsigned)P.lid.st.ground, (unsigned)P.lid.st.obst, (unsigned)P.lid.st.kept);
    UT_ASSERT(P.lid.st.echoes > 5000u);
    UT_EQ(P.lid.st.ground, P.lid.st.echoes);
    UT_EQ(P.lid.st.kept, 0u);
    UT_EQ(P.map.n_obj, 0u);
    pose(0.0, 0.0, 60.0, 10.0, -5.0, 30.0);
    scans(4);
    UT_EQ(P.lid.st.kept, 0u);
    UT_EQ(P.map.n_obj, 0u);
    /* hills: a 50 m grid, 40 m bumps and a 25 % rise to the east */
    for (j = 0; j < 121; j++) {
        for (i = 0; i < 121; i++) {
            h[j * 121 + i] = (float)(40.0 * sin(0.3 * i) * cos(0.2 * j) + 0.25 * 50.0 * (i > 60 ? i - 60 : 0));
        }
    }
    UT_ASSERT(terrain_set(&W.terrain, 121, 121, 50.0, -3000.0, -3000.0, h));
    for (k = 0; k < 4; k++) {
        uint32_t kept = 0u;
        pose(0.0, 0.0, 80.0, 0.0, 0.0, 90.0 * k);
        vis_map_reset(&P.map);
        scans(4);
        kept = P.lid.st.kept;
        printf("    hills, heading %3d: %u echoes, %u ground, %u obstacle echoes, %u kept, %u obstacles\n", 90 * k,
               (unsigned)P.lid.st.echoes, (unsigned)P.lid.st.ground, (unsigned)P.lid.st.obst, (unsigned)kept,
               (unsigned)P.map.n_obj);
        UT_ASSERT(P.lid.st.echoes > 3000u);
        UT_EQ(kept, 0u);
        UT_EQ(P.map.n_obj, 0u);
    }
    /* the hilly mission's ridges (tests/scenarios/test_vision_missions.c, hilly) */
    for (j = 0; j < 121; j++) {
        for (i = 0; i < 121; i++) {
            const double e = -3000.0 + 50.0 * i, n = -3000.0 + 50.0 * j;
            double v = 0.0;
            if (e > 500.0 && e < 2900.0) {
                v = 40.0 * (1.0 - cos(2.0 * 3.14159265358979323846 * (e - 500.0) / 800.0)) +
                    10.0 * (1.0 + sin(2.0 * 3.14159265358979323846 * n / 700.0)) * sin(3.14159265358979323846 * (e - 500.0) / 2400.0);
            }
            h[j * 121 + i] = (float)v;
        }
    }
    UT_ASSERT(terrain_set(&W.terrain, 121, 121, 50.0, -3000.0, -3000.0, h));
    pose(-4.0, 581.0, 102.0, 0.0, -3.0, 90.0);
    g_drop0 = HAL_VIS_LID_ROWS - 4;
    g_drop1 = HAL_VIS_LID_ROWS - 2;
    vis_map_reset(&P.map);
    scans(4);
    g_drop0 = -1;
    printf("    the ridge, rows %u to %u returning nothing: %u echoes, %u ground, %u obstacle echoes, %u kept\n",
           (unsigned)HAL_VIS_LID_ROWS - 4u, (unsigned)HAL_VIS_LID_ROWS - 2u, (unsigned)P.lid.st.echoes,
           (unsigned)P.lid.st.ground, (unsigned)P.lid.st.obst, (unsigned)P.lid.st.kept);
    UT_ASSERT(P.lid.st.echoes > 3000u);
    UT_EQ(P.lid.st.kept, 0u);
    UT_EQ(P.map.n_obj, 0u);
}

/**
 * @verifies HLR-VIS-052 HLR-VIS-053 LLR-VIS-LID-006 LLR-VIS-LID-008 LLR-VIS-LID-010 LLR-VIS-LID-011
 *           LLR-VIS-PIP-014 LLR-VIS-PIP-016 LLR-VIS-PIP-017
 * At night, 60 m up: a 40 m block 80 m high 250 m ahead is in the map, the near side of its box
 * within 6 m of the block's near face and the box reaching past its unseen back, 41 to 70 m behind
 * the face (the hidden space taken as occupied: VIS_LID_SHADOW_HALF_M), its top within 3 m; a 25 mm wire 25 m up across the
 * way 300 m ahead is in the map as a long obstacle, the near side of its box within 6 m of the
 * wire, its top within 3 m.
 */
static void t_lid_block_and_wire(void)
{
    uint8_t i;
    int found = 0;
    scene(0);
    pose(0.0, 0.0, 60.0, 0.0, 0.0, 0.0);
    UT_ASSERT(sim_command(&W, "obs add block n=270 e=0 len=40 wid=40 height=80 hidden=1"));
    scans(6);
    for (i = 0u; i < P.map.n_obj; i++) {
        const vis_obj_t *o = &P.map.obj[i];
        double n, e;
        obj_place(o, &n, &e);
        printf("    block: obstacle %u at N %.1f E %.1f, %.1f x %.1f m, top %.1f m MSL, range %.1f m\n", (unsigned)o->id, n, e,
               2.0 * (double)o->half_len, 2.0 * (double)o->half_wid, (double)o->top, (double)o->range);
        const double dep = (double)fminf(o->half_len, o->half_wid);
        if (fabs(n - dep - 250.0) < 6.0 && fabs(e) < 6.0 && o->half_len > 15.0f && 2.0 * dep >= 41.0 && 2.0 * dep <= 70.0 &&
            fabs((double)o->top - (W.geo_elev + 80.0)) < 3.0) {
            found = 1;
        }
    }
    UT_ASSERT(found);
    scene(0);
    pose(0.0, 0.0, 60.0, 0.0, 0.0, 0.0);
    UT_ASSERT(sim_command(&W, "obs add wire n1=300 e1=-150 n2=300 e2=150 height=25 hidden=1"));
    scans(6);
    found = 0;
    for (i = 0u; i < P.map.n_obj; i++) {
        const vis_obj_t *o = &P.map.obj[i];
        double n, e;
        obj_place(o, &n, &e);
        printf("    wire: obstacle %u at N %.1f E %.1f, %.1f x %.1f m, top %.1f m MSL, range %.1f m\n", (unsigned)o->id, n, e,
               2.0 * (double)o->half_len, 2.0 * (double)o->half_wid, (double)o->top, (double)o->range);
        const double dep = (double)fminf(o->half_len, o->half_wid);
        if (fabs(n - dep - 300.0) < 6.0 && fmaxf(o->half_len, o->half_wid) > 40.0f && fabs((double)o->top - (W.geo_elev + 25.0)) < 3.0) {
            found = 1;
        }
    }
    printf("    wire: %u obstacle echoes kept in the last scan\n", (unsigned)P.lid.st.kept);
    UT_ASSERT(found);
}

/**
 * @verifies HLR-VIS-053 LLR-VIS-LID-008 LLR-VIS-LID-014
 * Heavy rain at night, nothing ahead, 60 m up: the drops' echoes are obstacle echoes but none is
 * kept; at least nine in ten are counted as isolated (the few others have a farther drop in the
 * beam next above and pass as ground by the run rule; the rule's look-past is not made nearer
 * than VIS_LID_RAIN_M, where it took one drop in ten for ground and with it whatever stood above
 * it in the column: 443 of 495 isolated with it, 484 without); the map holds no obstacle. On the
 * pad with the rotor turning, in the rain mission's weather (the lidar 0.8 m above the ground, the
 * drops close): fewer than one echo a scan kept over 60 scans and no obstacle.
 */
static void t_lid_rain(void)
{
    scene(0);
    UT_ASSERT(sim_command(&W, "env rain 1"));
    UT_ASSERT(sim_command(&W, "env vis 4000"));
    pose(0.0, 0.0, 60.0, 0.0, 0.0, 0.0);
    scans(8);
    printf("    heavy rain: %u beams with a drop first, %u obstacle echoes, %u kept, %u isolated\n", (unsigned)W.lid.d_rain,
           (unsigned)P.lid.st.obst, (unsigned)P.lid.st.kept, (unsigned)P.lid.st.isolated);
    UT_ASSERT(W.lid.d_rain > 100u);
    UT_ASSERT(P.lid.st.isolated >= W.lid.d_rain * 9u / 10u);
    UT_EQ(P.lid.st.kept, 0u);
    UT_EQ(P.map.n_obj, 0u);
    /* on the pad, the rotor turning, in the rain mission's weather */
    scene(0);
    UT_ASSERT(sim_command(&W, "start ground_run hdg=90"));
    UT_ASSERT(sim_command(&W, "env cloud 600 0.9"));
    UT_ASSERT(sim_command(&W, "env rain 1"));
    UT_ASSERT(sim_command(&W, "env vis 4000"));
    {
        int k;
        uint32_t kept_any = 0u;
        for (k = 0; k < 60; k++) {
            (void)exposure(0, 0, 1);
            kept_any += P.lid.st.kept;
        }
        printf("    on the pad in heavy rain: height %.2f m, %u echoes, %u ground, %u obstacle echoes, %u kept in 60 scans, "
               "%u isolated, %u obstacles\n",
               (double)P.lid.height, (unsigned)P.lid.st.echoes, (unsigned)P.lid.st.ground, (unsigned)P.lid.st.obst,
               (unsigned)kept_any, (unsigned)P.lid.st.isolated, (unsigned)P.map.n_obj);
        for (k = 0; k < (int)P.map.n_obj; k++) {
            const vis_obj_t *o = &P.map.obj[k];
            double n, e;
            obj_place(o, &n, &e);
            printf("      obstacle %u at N %.1f E %.1f, %.1f x %.1f m, top %.1f m MSL, range %.1f m\n", (unsigned)o->id, n, e,
                   2.0 * (double)o->half_len, 2.0 * (double)o->half_wid, (double)o->top, (double)o->range);
        }
        UT_ASSERT(kept_any < 60u);
        UT_EQ(P.map.n_obj, 0u);
    }
}

/**
 * @verifies HLR-VIS-054 LLR-VIS-LID-005 LLR-VIS-LID-015 LLR-VIS-PIP-016
 * The scan's own check: clean scans pass; the same echoes again are frozen (not with fewer than
 * VIS_LID_ECHO_MIN echoes); a bloomed receiver and an obscured window are found; an untrusted or
 * unclean scan adds nothing (outcome VIS_OUT_LIDAR).
 */
static void t_lid_checks(void)
{
    vis_lid_stats_t st;
    scene(0);
    pose(0.0, 0.0, 60.0, 0.0, 0.0, 0.0);
    scans(2);
    UT_EQ(P.lchk, 0u);
    memset(&st, 0, sizeof(st));
    st.echoes = VIS_LID_ECHO_MIN;
    st.sig = 1234u;
    UT_EQ(vis_lid_check(&st, AZOS_TRUE, 1234u), VIS_LCHK_FROZEN);
    UT_EQ(vis_lid_check(&st, AZOS_FALSE, 1234u), 0u);
    st.echoes = VIS_LID_ECHO_MIN - 1u;
    UT_EQ(vis_lid_check(&st, AZOS_TRUE, 1234u), 0u);
    UT_ASSERT(sim_command(&W, "lidar fault freeze"));
    UT_EQ(exposure(0, 0, 1), VIS_OUT_LIDAR); /* the first frozen scan is the last good one again */
    UT_EQ(P.lchk, VIS_LCHK_FROZEN);
    UT_ASSERT(sim_command(&W, "lidar fault bloom"));
    UT_EQ(exposure(0, 0, 1), VIS_OUT_LIDAR);
    printf("    bloom: %u of %u beams saturated\n", (unsigned)P.lid.st.sat, (unsigned)P.lid.st.echoes);
    UT_ASSERT((P.lchk & VIS_LCHK_BLOOM) != 0u);
    UT_ASSERT(sim_command(&W, "lidar fault blind"));
    UT_EQ(exposure(0, 0, 1), VIS_OUT_LIDAR);
    printf("    blind: %u of %u beams see the window\n", (unsigned)P.lid.st.window, (unsigned)HAL_VIS_LID_BEAMS);
    UT_ASSERT((P.lchk & VIS_LCHK_BLIND) != 0u);
    UT_EQ(P.lid.st.kept, 0u);
    UT_ASSERT(sim_command(&W, "lidar fault none"));
    UT_EQ(exposure(0, 0, 1), VIS_OUT_MAPPED);
    UT_EQ(P.lchk, 0u);
    UT_EQ(exposure(0, 0, 0), VIS_OUT_LIDAR); /* not trusted */
    UT_EQ(P.lchk, 0u);
    UT_ASSERT(P.lchk_done);
    UT_ASSERT(!P.lid_use);
    /* on the ground the near ground saturates part of the beams, not most of them */
    pose(0.0, 0.0, 1.5, 0.0, 0.0, 0.0);
    UT_EQ(exposure(0, 0, 1), VIS_OUT_MAPPED);
    printf("    on the ground: %u of %u beams saturated\n", (unsigned)P.lid.st.sat, (unsigned)P.lid.st.echoes);
    UT_EQ(P.lchk, 0u);
}

/**
 * @verifies HLR-VIS-055 LLR-VIS-LID-012 LLR-VIS-LID-013
 * The reach of the 25 mm reference wire from the calibration: about 445 m at night and 390 m at
 * noon in clear air (the simulator's wire is seen at 400 m at night, not at noon); short in fog of
 * 300 m; shorter in heavy rain; the search's ends.
 */
static void t_lid_reach(void)
{
    hal_vis_lid_cal_t c;
    float night, noon, fog, rain;
    sim_lidar_calib(&c);
    night = vis_lid_reach(&c, (float)sim_lidar_sigma(20000.0, 0.0, false), 0.0f);
    noon = vis_lid_reach(&c, (float)sim_lidar_sigma(20000.0, 0.0, false), 1.0f);
    fog = vis_lid_reach(&c, (float)sim_lidar_sigma(300.0, 0.0, false), 0.0f);
    rain = vis_lid_reach(&c, (float)sim_lidar_sigma(4000.0, 1.0, false), 0.0f);
    printf("    reach of the reference wire: night %.0f m, noon %.0f m, fog of 300 m %.0f m, heavy rain %.0f m\n", (double)night,
           (double)noon, (double)fog, (double)rain);
    UT_ASSERT(night > 400.0f && night < 460.0f);
    UT_ASSERT(noon > 360.0f && noon < 400.0f);
    UT_ASSERT(fog < VIS_REACH_SHORT_M);
    UT_ASSERT(rain < night);
    UT_ASSERT(vis_lid_reach(&c, -1.0f, -1.0f) == vis_lid_reach(&c, 0.0f, 0.0f)); /* negative measures taken as 0 */
    c.r0 = 1.0e-3f;
    UT_EQ(vis_lid_reach(&c, 0.0f, 0.0f), 0.0f); /* nothing even at the window */
    sim_lidar_calib(&c);
    c.rho_ref = 1.0e-12f;
    UT_EQ(vis_lid_reach(&c, 0.0f, 0.0f), c.r0); /* beyond the reference range */
}

/**
 * @verifies HLR-VIS-055 HLR-VIS-056 LLR-VIS-APP-026
 * The state with hysteresis: it changes once its condition has held for the time, a break starts
 * the time again, a zero time changes it at once.
 */
static void t_vis_hyst(void)
{
    vis_hyst_t h;
    memset(&h, 0, sizeof(h));
    vis_hyst_step(&h, AZOS_TRUE, AZOS_FALSE, 1000u, 500u, 300u);
    UT_ASSERT(!h.on);
    vis_hyst_step(&h, AZOS_TRUE, AZOS_FALSE, 1400u, 500u, 300u);
    UT_ASSERT(!h.on);
    vis_hyst_step(&h, AZOS_FALSE, AZOS_FALSE, 1450u, 500u, 300u); /* a break */
    vis_hyst_step(&h, AZOS_TRUE, AZOS_FALSE, 1500u, 500u, 300u);
    vis_hyst_step(&h, AZOS_TRUE, AZOS_FALSE, 1999u, 500u, 300u);
    UT_ASSERT(!h.on);
    vis_hyst_step(&h, AZOS_TRUE, AZOS_FALSE, 2000u, 500u, 300u);
    UT_ASSERT(h.on);
    vis_hyst_step(&h, AZOS_TRUE, AZOS_TRUE, 2100u, 500u, 300u); /* the clear condition now */
    vis_hyst_step(&h, AZOS_FALSE, AZOS_TRUE, 2399u, 500u, 300u);
    UT_ASSERT(h.on);
    vis_hyst_step(&h, AZOS_FALSE, AZOS_TRUE, 2400u, 500u, 300u);
    UT_ASSERT(!h.on);
    vis_hyst_step(&h, AZOS_TRUE, AZOS_FALSE, 2500u, 0u, 300u);
    UT_ASSERT(h.on);
}

/**
 * @verifies HLR-VIS-051 HLR-VIS-057 HLR-VIS-059 LLR-VIS-PIP-001 LLR-VIS-PIP-002 LLR-VIS-PIP-011
 *           LLR-VIS-PIP-013 LLR-VIS-PIP-014 LLR-VIS-PIP-015 LLR-VIS-PIP-016
 * The exposures: at noon both sensors are mapped, in at most 121 releases (VIS_Q_LGND and
 * VIS_Q_LSIGHT); with the cameras not used the pair is still checked and the lidar maps alone; at
 * night the flat pictures fail their check and the lidar goes on (camera bits set, outcome mapped);
 * without a scan a failed pair ends VIS_OUT_CAMERA; a scan without a fix ends VIS_OUT_NOFIX after
 * its check; a lidar refused at fitting is not used.
 */
static void t_lid_pipe(void)
{
    hal_vis_lid_cal_t lc;
    vis_fix_t fix;
    uint32_t guard = 0u;
    scene(1);
    pose(0.0, 0.0, 60.0, 0.0, 0.0, 0.0);
    scans(1);
    UT_EQ(exposure(1, 1, 1), VIS_OUT_MAPPED);
    printf("    noon, both sensors: %u releases (of %u), cameras %s, lidar %s\n", (unsigned)P.units_last,
           (unsigned)RELEASES_PER_PICTURE, P.cams_done ? "mapped" : "not", P.lid_use ? "mapped" : "not");
    UT_ASSERT(P.cams_done && P.lid_use && P.aligned);
    UT_ASSERT(P.units_last <= 121u);
    UT_EQ(exposure(1, 0, 1), VIS_OUT_MAPPED);
    UT_ASSERT(P.pair && !P.cams && !P.cams_done && P.lid_use && !P.aligned);
    UT_EQ(P.cam[HAL_VIS_LEFT], 0u);
    UT_EQ(exposure(1, 1, 0), VIS_OUT_MAPPED); /* the lidar not trusted: the cameras alone */
    UT_ASSERT(P.cams_done && !P.lid_use && P.lchk_done);
    scene(0);
    pose(0.0, 0.0, 60.0, 0.0, 0.0, 0.0);
    scans(1);
    UT_EQ(exposure(1, 1, 1), VIS_OUT_MAPPED);
    printf("    night, cameras asked: camera bits %u %u, outcome of their part %u, %u releases\n", (unsigned)P.cam[HAL_VIS_LEFT],
           (unsigned)P.cam[HAL_VIS_RIGHT], (unsigned)P.cam_out, (unsigned)P.units_last);
    UT_ASSERT(P.cam[HAL_VIS_LEFT] != 0u);
    UT_EQ(P.cam_out, VIS_OUT_CAMERA);
    UT_ASSERT(P.lid_use && !P.cams_done);
    /* the cameras alone, a failed pair: VIS_OUT_CAMERA */
    sim_camera_capture(&W, NULL, NULL);
    fix_of(&fix);
    vis_pipe_start(&P, sim_camera_frame(&W)->px[CAM_LEFT], sim_camera_frame(&W)->px[CAM_RIGHT], &fix);
    while (P.stage != (azos_u8)VIS_ST_IDLE && guard++ < 10000u) (void)vis_pipe_step(&P);
    UT_EQ(P.outcome, VIS_OUT_CAMERA);
    UT_ASSERT(!P.scan && !P.lchk_done);
    /* a scan without a fix: checked, then no fix */
    sim_lidar_capture(&W);
    fix.valid = AZOS_FALSE;
    vis_pipe_start_with(&P, NULL, NULL, W.lid.beam[W.lid.cur], AZOS_FALSE, AZOS_TRUE, &fix);
    guard = 0u;
    while (P.stage != (azos_u8)VIS_ST_IDLE && guard++ < 10000u) (void)vis_pipe_step(&P);
    UT_EQ(P.outcome, VIS_OUT_NOFIX);
    UT_ASSERT(P.lchk_done);
    /* a calibration that does not fit: refused, a scan alone starts nothing */
    sim_lidar_calib(&lc);
    lc.cols = (azos_u16)(lc.cols - 1u);
    UT_ASSERT(!vis_pipe_lidar(&P, &lc));
    sim_lidar_calib(&lc);
    lc.step = 0.0f;
    UT_ASSERT(!vis_pipe_lidar(&P, &lc));
    fix.valid = AZOS_TRUE;
    vis_pipe_start_with(&P, NULL, NULL, W.lid.beam[W.lid.cur], AZOS_FALSE, AZOS_TRUE, &fix);
    UT_EQ(P.stage, VIS_ST_IDLE);
}

/** Run the whole simulation (the vision computer in it) for s seconds. */
static void wrun(double s)
{
    int k;
    const int n = (int)(s * (double)WORLD_STEPS_PER_S + 0.5);
    for (k = 0; k < n; k++) {
        world_step(&W);
        sim_tick(&W);
    }
}

/** The last report's status on link A (0: none yet). */
static uint8_t st_now(void)
{
    const hal_vis_report_t *r = sim_vision_report(&W, 0u);
    return (r != NULL) ? r->status : 0u;
}

/** Run in pictures until cond() holds or tmax seconds; the time it took (-1: never). */
static double until(int (*cond)(void), double tmax)
{
    double t = 0.0;
    while (t < tmax) {
        if (cond()) return t;
        wrun(0.1);
        t += 0.1;
    }
    return cond() ? t : -1.0;
}

static int eg_low(void) { return W.vis.app.sense.eg >= VIS_LIGHT_LOW_EG; }
static int is_low(void) { return W.vis.app.sense.low.on; }
static int eg_day(void) { return W.vis.app.sense.eg <= VIS_LIGHT_DAY_EG; }
static int is_day(void) { return !W.vis.app.sense.low.on; }
static int reach_short(void) { return W.vis.app.sense.reach < VIS_REACH_SHORT_M; }
static int is_short(void) { return W.vis.app.sense.shrt.on; }
static int reach_ok(void) { return W.vis.app.sense.reach >= VIS_REACH_OK_M; }
static int is_long(void) { return !W.vis.app.sense.shrt.on; }

/**
 * @verifies HLR-VIS-051 HLR-VIS-055 HLR-VIS-056 HLR-VIS-057 HLR-VIS-058 LLR-VIS-APP-013 LLR-VIS-APP-014
 *           LLR-VIS-APP-015 LLR-VIS-APP-026 LLR-VIS-APP-027 LLR-VIS-APP-029 LLR-VIS-APP-030
 * The whole simulated unit on the pad: at noon both sensors are used and the report has both
 * cameras, the alignment and the lidar; at dusk (19:18), the light low but the pictures still
 * passing their check, both are still used; at night the light is low VIS_LIGHT_LOW_US after the
 * exposure's product passes VIS_LIGHT_LOW_EG, the pictures fail their check and the lidar alone is
 * used, the report VALID by the lidar; back at noon the light is day VIS_LIGHT_DAY_US after the
 * product falls to VIS_LIGHT_DAY_EG and both are used again once the pictures pass; at night with the lidar off the cameras are tried and
 * the report is not VALID; in fog of 300 m the reach is short VIS_REACH_SHORT_US after it falls
 * below VIS_REACH_SHORT_M and the lidar bit goes; in clear air again it is long VIS_REACH_OK_US
 * after it reaches VIS_REACH_OK_M and the bit comes back.
 */
static void t_lid_select(void)
{
    const vis_sense_t *s = &W.vis.app.sense;
    const uint8_t cams = (uint8_t)(HAL_VIS_ST_CAM_L | HAL_VIS_ST_CAM_R | HAL_VIS_ST_ALIGN);
    double a, b;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start ground_run hdg=90"));
    UT_ASSERT(sim_command(&W, "env cloud 1500 0"));
    UT_ASSERT(sim_command(&W, "vision on"));
    wrun(8.0);
    printf("    noon: product %.2f, light %s, used %u, status 0x%02x, reach %.0f m\n", (double)s->eg, s->low.on ? "low" : "day",
           (unsigned)s->msg.used, (unsigned)st_now(), (double)s->reach);
    UT_ASSERT(!s->low.on && !s->shrt.on);
    UT_EQ(s->msg.used, VIS_USED_CAMS | VIS_USED_LIDAR);
    UT_EQ(st_now() & (cams | HAL_VIS_ST_LIDAR | HAL_VIS_ST_VALID), cams | HAL_VIS_ST_LIDAR | HAL_VIS_ST_VALID);
    /* dusk: the cameras still valid are kept, whatever the light */
    UT_ASSERT(sim_command(&W, "env time 19.3"));
    wrun(8.0);
    printf("    dusk: product %.1f, light %s, cameras' checks %d %d, used %u, status 0x%02x\n", (double)s->eg,
           s->low.on ? "low" : "day", s->cam[HAL_VIS_LEFT].ok ? 1 : 0, s->cam[HAL_VIS_RIGHT].ok ? 1 : 0, (unsigned)s->msg.used,
           (unsigned)st_now());
    UT_ASSERT(s->cam[HAL_VIS_LEFT].ok && s->cam[HAL_VIS_RIGHT].ok);
    UT_EQ(s->msg.used, VIS_USED_CAMS | VIS_USED_LIDAR);
    UT_ASSERT(sim_command(&W, "env time 12"));
    wrun(8.0);
    /* night */
    UT_ASSERT(sim_command(&W, "env time 23"));
    a = until(eg_low, 20.0);
    b = a + until(is_low, 5.0);
    printf("    night: product at %.1f after %.1f s, light low after %.1f s more\n", (double)s->eg, a, b - a);
    UT_ASSERT(a >= 0.0);
    UT_ASSERT(b - a >= (double)VIS_LIGHT_LOW_US * 1e-6 - 0.1 && b - a <= (double)VIS_LIGHT_LOW_US * 1e-6 + 0.25);
    wrun(1.0);
    printf("    night: used %u, status 0x%02x, reach %.0f m\n", (unsigned)s->msg.used, (unsigned)st_now(), (double)s->reach);
    UT_EQ(s->msg.used, VIS_USED_LIDAR);
    UT_EQ(st_now() & (HAL_VIS_ST_LIDAR | HAL_VIS_ST_VALID), HAL_VIS_ST_LIDAR | HAL_VIS_ST_VALID);
    /* day again */
    UT_ASSERT(sim_command(&W, "env time 12"));
    a = until(eg_day, 20.0);
    b = a + until(is_day, 5.0);
    printf("    noon again: product at %.2f after %.1f s, light day after %.1f s more\n", (double)s->eg, a, b - a);
    UT_ASSERT(a >= 0.0);
    UT_ASSERT(b - a >= (double)VIS_LIGHT_DAY_US * 1e-6 - 0.1 && b - a <= (double)VIS_LIGHT_DAY_US * 1e-6 + 0.25);
    wrun(1.0);
    UT_EQ(s->msg.used, VIS_USED_CAMS | VIS_USED_LIDAR);
    /* night, the lidar off: the cameras are tried, nothing valid */
    UT_ASSERT(sim_command(&W, "lidar off"));
    UT_ASSERT(sim_command(&W, "env time 23"));
    wrun(8.0);
    printf("    night, lidar off: light %s, used %u, status 0x%02x\n", s->low.on ? "low" : "day", (unsigned)s->msg.used,
           (unsigned)st_now());
    UT_ASSERT(s->low.on);
    UT_EQ(s->msg.used & VIS_USED_LIDAR, 0u);
    UT_EQ(st_now() & (HAL_VIS_ST_LIDAR | HAL_VIS_ST_VALID), 0u);
    /* fog at noon, the lidar on */
    UT_ASSERT(sim_command(&W, "lidar on"));
    UT_ASSERT(sim_command(&W, "env time 12"));
    wrun(8.0);
    UT_ASSERT((st_now() & HAL_VIS_ST_LIDAR) != 0u);
    UT_ASSERT(sim_command(&W, "env vis 300"));
    a = until(reach_short, 5.0);
    b = a + until(is_short, 5.0);
    printf("    fog: reach %.0f m after %.1f s, short after %.1f s more; status 0x%02x\n", (double)s->reach, a, b - a,
           (unsigned)st_now());
    UT_ASSERT(a >= 0.0);
    UT_ASSERT(b - a >= (double)VIS_REACH_SHORT_US * 1e-6 - 0.1 && b - a <= (double)VIS_REACH_SHORT_US * 1e-6 + 0.25);
    wrun(0.5);
    UT_EQ(st_now() & HAL_VIS_ST_LIDAR, 0u);
    UT_ASSERT(sim_command(&W, "env vis 20000"));
    a = until(reach_ok, 5.0);
    b = a + until(is_long, 5.0);
    printf("    clear again: reach %.0f m after %.1f s, long after %.1f s more\n", (double)s->reach, a, b - a);
    UT_ASSERT(a >= 0.0);
    UT_ASSERT(b - a >= (double)VIS_REACH_OK_US * 1e-6 - 0.1 && b - a <= (double)VIS_REACH_OK_US * 1e-6 + 0.25);
    wrun(0.5);
    UT_ASSERT((st_now() & HAL_VIS_ST_LIDAR) != 0u);
}

void suite_vis_lidar(void)
{
    static const ut_case_t cases[] = {
        { "vision lidar: ground followed over flat ground and hills", t_lid_ground },
        { "vision lidar: a block and a wire in the map", t_lid_block_and_wire },
        { "vision lidar: rain left out", t_lid_rain },
        { "vision lidar: the scan's own check", t_lid_checks },
        { "vision lidar: reach of the reference wire", t_lid_reach },
        { "vision lidar: hysteresis of the choice", t_vis_hyst },
        { "vision lidar: the choice of sensors in the unit", t_lid_select },
        { "vision lidar: exposures with one sensor or both", t_lid_pipe },
    };
    (void)ut_run("Vision computer: the obstacle lidar", cases, UT_COUNT(cases));
}
