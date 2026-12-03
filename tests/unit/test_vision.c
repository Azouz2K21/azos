/**
 * @file test_vision.c
 * @brief Unit tests of the vision computer (apps/vision) and of the sensed-obstacle report codec
 *        (hal/drivers/vis_icd.c). The picture cases run the pipeline on pictures the simulator's
 *        camera renders (sim/camera.c) with the truth it gives: the distance of every pixel, what
 *        it shows, and the obstacles' places. Requirements: HLR-VIS-* (docs/do178c/SRS-HLR.md
 *        section 22), HLR-HAL-100 and HLR-HAL-101.
 *
 * With the environment variable AZOS_VIS_DUMP set to a folder, the picture cases write the left
 * picture and the disparity picture there as PGM files.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "camera.h"
#include "commands.h"
#include "crc.h"
#include "ut.h"
#include "vis_app.h"
#include "vis_geo.h"
#include "vis_icd.h"
#include "vis_pipe.h"
#include "vis_rect.h"
#include "vis_stereo.h"
#include "world.h"

void suite_vision(void);

#define D2R (3.14159265358979323846 / 180.0)
#define NPIX (CAM_W * CAM_H)
/** Releases the step processes have for one picture: 8 per minor frame, 16 minor frames in 100 ms. */
#define RELEASES_PER_PICTURE (VIS_STEPS * 16u)

static world_t W;
static vis_pipe_t P;
static float g_depth[CAM_EYES][NPIX];
static uint8_t g_id[CAM_EYES][NPIX];
static uint8_t g_frozen[CAM_EYES][NPIX];

/* ---- Helpers ---------------------------------------------------------------------------------- */

/** The calibration a camera's memory holds: its lens and mounting as built. */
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

static void calibs(hal_vis_calib_t c[HAL_VIS_EYES])
{
    calib_of(CAM_LEFT, &c[HAL_VIS_LEFT]);
    calib_of(CAM_RIGHT, &c[HAL_VIS_RIGHT]);
}

/** A cloudless noon (sensor noise as built) and the pipeline ready. */
static void scene(void)
{
    hal_vis_calib_t c[HAL_VIS_EYES];
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "env cloud 1500 0"));
    UT_ASSERT(sim_command(&W, "cam on"));
    calibs(c);
    UT_ASSERT(vis_pipe_init(&P, c));
}

/** Aircraft at north, east (m), height above the ground there (m), roll, pitch, heading (deg). */
static void pose(double n, double e, double hgt, double phi, double theta, double psi)
{
    W.heli.pos[AX_X] = n;
    W.heli.pos[AX_Y] = e;
    W.heli.pos[AX_Z] = -(hgt + world_ground(&W, n, e));
    W.heli.phi = phi * D2R;
    W.heli.theta = theta * D2R;
    W.heli.psi = psi * D2R;
}

/** The fix of the present pose, as the navigation sources would give it without error. */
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

/** Render a pair now (with the truth) and run the whole pipeline on it; the outcome. */
static uint8_t picture(const vis_fix_t *fix_in)
{
    float *d[CAM_EYES] = { g_depth[CAM_LEFT], g_depth[CAM_RIGHT] };
    uint8_t *i[CAM_EYES] = { g_id[CAM_LEFT], g_id[CAM_RIGHT] };
    const cam_frame_t *f;
    vis_fix_t fix;
    uint32_t guard = 0u;
    sim_camera_capture(&W, d, i);
    f = sim_camera_frame(&W);
    if (fix_in != NULL) fix = *fix_in;
    else fix_of(&fix);
    vis_pipe_start(&P, f->px[CAM_LEFT], f->px[CAM_RIGHT], &fix);
    while (P.stage != (azos_u8)VIS_ST_IDLE && guard++ < 10000u) (void)vis_pipe_step(&P);
    UT_ASSERT(P.stage == (azos_u8)VIS_ST_IDLE);
    return P.outcome;
}

/** Pictures at the present pose until the map, emptied at the start, is placed (VIS_MAP_N /
    VIS_MAP_CLEAR_ROWS pictures); the number of pictures it took. */
static int warm(void)
{
    int k = 0;
    while (k < 40 && picture(NULL) == (azos_u8)VIS_OUT_PLACE) k++;
    UT_EQ(P.outcome, VIS_OUT_MAPPED);
    return k;
}

/** Write a picture as a PGM file when AZOS_VIS_DUMP names a folder. */
static void dump(const char *name, const uint8_t *px, int w, int h)
{
    const char *dir = getenv("AZOS_VIS_DUMP");
    char path[512];
    FILE *f;
    if (dir == NULL || dir[0] == '\0') return;
    snprintf(path, sizeof(path), "%s/%s.pgm", dir, name);
    f = fopen(path, "wb");
    if (f == NULL) return;
    fprintf(f, "P5\n%d %d\n255\n", w, h);
    fwrite(px, 1u, (size_t)(w * h), f);
    fclose(f);
}

/** The disparity picture as grey levels (4 per px; 0 where none). */
static void dump_disp(const char *name)
{
    static uint8_t g[VIS_PIX];
    int i;
    for (i = 0; i < (int)VIS_PIX; i++) {
        int d = P.disp[i];
        g[i] = (uint8_t)((d == VIS_DISP_NONE) ? 0 : ((d * 4 / VIS_SUB) > 255 ? 255 : 1 + (d * 4 / VIS_SUB)));
    }
    dump(name, g, VIS_W, VIS_H);
}

/** Place of a map obstacle in the simulator's frame, m. */
static void obj_place(const vis_obj_t *o, double *n, double *e)
{
    world_geo_local(&W, (double)o->pos.lat * SVU_DEG_PER_CODE, (double)o->pos.lon * SVU_DEG_PER_CODE, n, e);
}

/** A report with n obstacles of known values. */
static void report_fill(hal_vis_report_t *r, azos_u8 n)
{
    azos_u8 i;
    memset(r, 0, sizeof(*r));
    r->version = (azos_u8)HAL_VIS_RPT_VERSION;
    r->status = (azos_u8)(HAL_VIS_ST_CAM_L | HAL_VIS_ST_CAM_R | HAL_VIS_ST_ALIGN | HAL_VIS_ST_NAV | HAL_VIS_ST_PACE | HAL_VIS_ST_VALID);
    r->n = n;
    r->count = 0x11223344u;
    r->seq = 0x55667788u;
    r->t_ms = 0x99AABBCCu;
    r->age_ms = 0xDDEEu;
    for (i = 0u; i < n; i++) {
        hal_vis_obst_t *o = &r->obst[i];
        o->id = (azos_u8)(i + 1u);
        o->conf = (azos_u8)(50u + i);
        o->flags = (i == 0u) ? (azos_u8)HAL_VIS_OF_NEW : (azos_u8)HAL_VIS_OF_OPEN;
        o->age = (azos_u8)(3u + i);
        o->pos.lat = (azos_s32)(400000000 + (int)i * 1000);
        o->pos.lon = (azos_s32)(-1400000000 - (int)i * 1000);
        o->half_len = 10.5f + (float)i;
        o->half_wid = 3.25f;
        o->hdg_deg = 45.0f + (float)i;
        o->top = 312.5f - (float)i;
    }
    r->crc = vis_icd_crc(r);
}

/* ---- Report codec ----------------------------------------------------------------------------- */

/**
 * @verifies HLR-HAL-100 LLR-HAL-VIS-001 LLR-HAL-VIS-002 LLR-HAL-VIS-003 LLR-HAL-VIS-004
 * @verifies LLR-HAL-VIS-005 LLR-HAL-VIS-006 LLR-HAL-VIS-007 LLR-HAL-VIS-008 LLR-HAL-VIS-009
 * @verifies LLR-HAL-VIS-010 LLR-HAL-VIS-011 LLR-HAL-VIS-014
 * The layout byte by byte (little-endian, ICD avionics-buses.md section 12), the length for 0 and
 * 8 obstacles, the CRC-32 over the header and records, a round trip of every field, and the ICD's
 * verified vector (version 2, the lidar bit set).
 */
static void t_icd_layout_round_trip(void)
{
    static const azos_u8 vec[] = { 0x02, 0x07, 0x00, 0x00, 0x00, 0x2A, 0x00, 0x00, 0x00, 0x40, 0xE2, 0x01, 0x00, 0x96, 0x00,
                                   0xBF, 0x01, 0x03, 0x50, 0x02, 0x05, 0x3A, 0x21, 0x6A, 0x20, 0x67, 0xEE, 0xCA, 0xA8, 0x00,
                                   0x00, 0x48, 0x41, 0x00, 0x00, 0x80, 0x40, 0x00, 0x00, 0xB4, 0x42, 0x00, 0x00, 0xBF, 0x42,
                                   0x5F, 0xB6, 0x18, 0xC2 };
    hal_vis_report_t r, d;
    azos_u8 buf[HAL_VIS_RPT_MAX_BYTES + 8u];
    azos_u8 bad = 0xFFu;
    azos_u16 len;
    azos_u32 crc;
    UT_EQ(vis_icd_len(0u), 21u);
    UT_EQ(vis_icd_len((azos_u8)HAL_VIS_OBST_MAX), 245u);
    UT_EQ(HAL_VIS_RPT_MAX_BYTES, 245u);
    report_fill(&r, (azos_u8)HAL_VIS_OBST_MAX);
    len = vis_icd_encode(&r, buf, (azos_u16)sizeof(buf));
    UT_EQ(len, 245u);
    UT_EQ(buf[0], HAL_VIS_RPT_VERSION);
    UT_EQ(buf[1], 0x44u); /* count, least significant byte first */
    UT_EQ(buf[4], 0x11u);
    UT_EQ(buf[5], 0x88u); /* seq */
    UT_EQ(buf[9], 0xCCu); /* t_ms */
    UT_EQ(buf[13], 0xEEu); /* age_ms */
    UT_EQ(buf[14], 0xDDu);
    UT_EQ(buf[15], r.status);
    UT_EQ(buf[HAL_VIS_RPT_N_BYTE], 8u);
    UT_EQ(buf[17], 1u);  /* first record: id, conf, flags, age */
    UT_EQ(buf[18], 50u);
    UT_EQ(buf[19], HAL_VIS_OF_NEW);
    UT_EQ(buf[20], 3u);
    UT_EQ(buf[21], (azos_u8)(400000000 & 0xFF)); /* latitude code */
    UT_EQ(buf[17 + 28], 2u);                     /* second record */
    crc = hal_crc32(buf, (azos_u32)(len - 4u));
    UT_EQ(crc, r.crc);
    UT_EQ(buf[len - 4u], (azos_u8)(crc & 0xFFu));
    UT_EQ(buf[len - 1u], (azos_u8)(crc >> 24));
    UT_EQ(vis_icd_decode(buf, len, &d, &bad), VIS_ICD_OK);
    UT_EQ(d.count, r.count);
    UT_EQ(d.seq, r.seq);
    UT_EQ(d.t_ms, r.t_ms);
    UT_EQ(d.age_ms, r.age_ms);
    UT_EQ(d.status, r.status);
    UT_EQ(d.n, 8u);
    UT_EQ(d.crc, r.crc);
    UT_ASSERT(memcmp(d.obst, r.obst, sizeof(r.obst)) == 0);
    /* no obstacle; a buffer too short; too many obstacles */
    report_fill(&r, 0u);
    UT_EQ(vis_icd_encode(&r, buf, (azos_u16)sizeof(buf)), 21u);
    UT_EQ(vis_icd_decode(buf, 21u, &d, &bad), VIS_ICD_OK);
    UT_EQ(d.n, 0u);
    UT_EQ(vis_icd_encode(&r, buf, 20u), 0u);
    r.n = (azos_u8)(HAL_VIS_OBST_MAX + 1u);
    UT_EQ(vis_icd_encode(&r, buf, (azos_u16)sizeof(buf)), 0u);
    UT_EQ(vis_icd_encode(NULL, buf, (azos_u16)sizeof(buf)), 0u);
    /* the ICD's vector */
    memset(&r, 0, sizeof(r));
    r.version = (azos_u8)HAL_VIS_RPT_VERSION;
    r.count = 7u;
    r.seq = 42u;
    r.t_ms = 123456u;
    r.age_ms = 150u;
    r.status = 0xBFu;
    r.n = 1u;
    r.obst[0].id = 3u;
    r.obst[0].conf = 80u;
    r.obst[0].flags = HAL_VIS_OF_NEW;
    r.obst[0].age = 5u;
    r.obst[0].pos.lat = 543826234;
    r.obst[0].pos.lon = -1463095705;
    r.obst[0].half_len = 12.5f;
    r.obst[0].half_wid = 4.0f;
    r.obst[0].hdg_deg = 90.0f;
    r.obst[0].top = 95.5f;
    r.crc = vis_icd_crc(&r);
    len = vis_icd_encode(&r, buf, (azos_u16)sizeof(buf));
    UT_EQ(len, (azos_u16)sizeof(vec));
    UT_ASSERT(memcmp(buf, vec, sizeof(vec)) == 0);
}

/**
 * @verifies HLR-HAL-101 HLR-FCS-360 LLR-HAL-VIS-012 LLR-HAL-VIS-013 LLR-HAL-VIS-014
 * Every one-bit error of a frame is refused (CRC-32, or the length or count it changes); a short
 * or long frame, an unknown version (the version 1 of a unit without the lidar bit, and 3), too
 * many obstacles, and each implausible field (with the record it is in), each with the right
 * reason.
 */
static void t_icd_checks(void)
{
    hal_vis_report_t r, d;
    azos_u8 buf[HAL_VIS_RPT_MAX_BYTES], b2[HAL_VIS_RPT_MAX_BYTES];
    azos_u8 bad;
    azos_u16 len, i;
    int k, accepted = 0;
    report_fill(&r, 3u);
    len = vis_icd_encode(&r, buf, (azos_u16)sizeof(buf));
    for (i = 0u; i < len; i++) {
        for (k = 0; k < 8; k++) {
            memcpy(b2, buf, len);
            b2[i] = (azos_u8)(b2[i] ^ (1u << k));
            if (vis_icd_decode(b2, len, &d, &bad) == VIS_ICD_OK) accepted++;
        }
    }
    UT_EQ(accepted, 0);
    UT_EQ(vis_icd_decode(buf, (azos_u16)(len - 1u), &d, &bad), VIS_ICD_E_LENGTH);
    UT_EQ(d.n, 0u); /* refused: the output is cleared */
    UT_EQ(vis_icd_decode(buf, 10u, &d, &bad), VIS_ICD_E_LENGTH);
    UT_EQ(vis_icd_decode(NULL, len, &d, &bad), VIS_ICD_E_LENGTH);
    memcpy(b2, buf, len);
    b2[HAL_VIS_RPT_N_BYTE] = (azos_u8)(HAL_VIS_OBST_MAX + 1u);
    UT_EQ(vis_icd_decode(b2, len, &d, &bad), VIS_ICD_E_COUNT);
    /* field checks: on a report with a correct CRC */
#define CHECK_FIELD(stmt, res, rec)                                                                \
    do {                                                                                           \
        report_fill(&r, 3u);                                                                       \
        stmt;                                                                                      \
        r.crc = vis_icd_crc(&r);                                                                   \
        len = vis_icd_encode(&r, buf, (azos_u16)sizeof(buf));                                      \
        bad = 0xFFu;                                                                               \
        UT_EQ(vis_icd_decode(buf, len, &d, &bad), res);                                            \
        UT_EQ(bad, rec);                                                                           \
        UT_EQ(vis_icd_check(&r, &bad), res);                                                       \
    } while (0)
    UT_EQ(HAL_VIS_RPT_VERSION, 2u);
    CHECK_FIELD(r.version = 1u, VIS_ICD_E_VERSION, 0u);
    CHECK_FIELD(r.version = 3u, VIS_ICD_E_VERSION, 0u);
    CHECK_FIELD(r.obst[1].id = 0u, VIS_ICD_E_ID, 1u);
    CHECK_FIELD(r.obst[2].id = 1u, VIS_ICD_E_ID, 2u);
    CHECK_FIELD(r.obst[1].pos.lat = (azos_s32)HAL_VIS_LAT_MAX + 1, VIS_ICD_E_POS, 1u);
    CHECK_FIELD(r.obst[2].half_len = 0.0f, VIS_ICD_E_SIZE, 2u);
    CHECK_FIELD(r.obst[0].half_wid = (float)HAL_VIS_SIZE_MAX + 1.0f, VIS_ICD_E_SIZE, 0u);
    CHECK_FIELD(r.obst[0].half_wid = (float)NAN, VIS_ICD_E_SIZE, 0u);
    CHECK_FIELD(r.obst[1].hdg_deg = (float)HAL_VIS_HDG_MAX, VIS_ICD_E_HDG, 1u);
    CHECK_FIELD(r.obst[1].hdg_deg = -0.5f, VIS_ICD_E_HDG, 1u);
    CHECK_FIELD(r.obst[2].top = (float)HAL_VIS_TOP_MAX + 1.0f, VIS_ICD_E_TOP, 2u);
    CHECK_FIELD(r.obst[2].top = (float)INFINITY, VIS_ICD_E_TOP, 2u);
    CHECK_FIELD(r.obst[0].conf = (azos_u8)(HAL_VIS_CONF_MAX + 1u), VIS_ICD_E_CONF, 0u);
    CHECK_FIELD(r.obst[0].flags = 0x80u, VIS_ICD_E_CONF, 0u);
#undef CHECK_FIELD
    UT_EQ(vis_icd_check(NULL, &bad), VIS_ICD_E_COUNT);
}

/* ---- Positions -------------------------------------------------------------------------------- */

/**
 * @verifies LLR-VIS-GEO-001 LLR-VIS-GEO-002 LLR-VIS-GEO-003 LLR-VIS-GEO-004
 * Code differences across the date line, metres per code against the simulator's own geodesy,
 * and a code moved by a number of codes.
 */
static void t_geo(void)
{
    azos_f32 kn, ke;
    hal_geo_t a, b;
    double dn, de;
    UT_EQ(vis_geo_diff(5, -5), 10);
    UT_EQ(vis_geo_diff(-2147483600, 2147483600), 96); /* across 180 deg */
    UT_EQ(vis_geo_diff(2147483600, -2147483600), -96);
    world_init(&W, "");
    a = world_geo(&W, 0.0, 0.0);
    b = world_geo(&W, 1000.0, 1000.0);
    vis_geo_scale(a.lat, &kn, &ke);
    dn = (double)vis_geo_diff(b.lat, a.lat) * kn;
    de = (double)vis_geo_diff(b.lon, a.lon) * ke;
    printf("    1000 m N, 1000 m E (simulator) = %.2f m N, %.2f m E (vision)\n", dn, de);
    /* the simulator's north is grid north; turn it by the convergence */
    UT_NEAR(hypot(dn, de), hypot(1000.0, 1000.0), 2.0);
    UT_EQ(vis_geo_code(100, 2.6f), 103);
    UT_EQ(vis_geo_code(100, -2.6f), 97);
}

/* ---- Rectification ---------------------------------------------------------------------------- */

/**
 * @verifies HLR-VIS-010 LLR-VIS-RCT-001 LLR-VIS-RCT-002 LLR-VIS-RCT-003 LLR-VIS-RCT-004
 * @verifies LLR-VIS-RCT-005 LLR-VIS-RCT-006 LLR-VIS-RCT-007 LLR-VIS-RCT-008 LLR-VIS-PIP-001
 * The lens model gives the simulator's pixels (to 0.01 px); the tables are built from the
 * as-built calibrations with a common rectangle that is most of the picture and the baseline of
 * the mounting; calibrations of another size, without a focal length or with cameras at the same
 * place are refused, and the pipeline then does not start.
 */
static void t_lens_and_rect(void)
{
    static vis_rect_t R;
    hal_vis_calib_t c[HAL_VIS_EYES];
    cam_lens_t L;
    int e, k;
    double worst = 0.0;
    calibs(c);
    for (e = 0; e < CAM_EYES; e++) {
        sim_camera_lens(e, &L);
        for (k = 0; k < 25; k++) {
            double p[AX_N] = { -0.45 + 0.225 * (k % 5), -0.25 + 0.125 * (k / 5), 1.0 };
            azos_f32 q[VIS_AXES] = { (azos_f32)p[0], (azos_f32)p[1], (azos_f32)p[2] };
            double sx, sy;
            azos_f32 x, y;
            UT_ASSERT(cam_lens_project(&L, p, &sx, &sy));
            UT_ASSERT(vis_lens_project(&c[e], q, &x, &y));
            worst = fmax(worst, hypot((double)x - sx, (double)y - sy));
        }
    }
    printf("    lens model: largest difference from the simulator %.4f px\n", worst);
    UT_ASSERT(worst < 0.01);
    UT_ASSERT(vis_rect_build(&R, c));
    UT_ASSERT(R.ok);
    UT_NEAR(R.base, CAM_BASELINE_M, 0.01);
    printf("    common rectangle x %u..%u, y %u..%u of %u x %u\n", (unsigned)R.x0, (unsigned)R.x1, (unsigned)R.y0, (unsigned)R.y1,
           (unsigned)VIS_W, (unsigned)VIS_H);
    UT_ASSERT((unsigned)(R.x1 - R.x0) > (VIS_W * 8u) / 10u && (unsigned)(R.y1 - R.y0) > (VIS_H * 8u) / 10u);
    calibs(c);
    c[HAL_VIS_RIGHT].width = 640u;
    UT_ASSERT(!vis_rect_build(&R, c));
    calibs(c);
    c[HAL_VIS_LEFT].fx = 0.0f;
    UT_ASSERT(!vis_rect_build(&R, c));
    calibs(c);
    memcpy(c[HAL_VIS_RIGHT].pos, c[HAL_VIS_LEFT].pos, sizeof(c[0].pos));
    UT_ASSERT(!vis_rect_build(&R, c));
    UT_ASSERT(!vis_pipe_init(&P, c));
    vis_pipe_start(&P, g_frozen[0], g_frozen[1], NULL);
    UT_EQ(P.stage, VIS_ST_IDLE);
}

/* ---- Stereo ----------------------------------------------------------------------------------- */

/** Disparity error statistics of the present picture against the truth depth of the left camera,
    for pixels showing what `want` selects (0: ground, 1: obstacles) up to max_m. */
static void disp_errors(int want, double max_m, int *n, double *within_half, double *within_one, double *median_abs)
{
    static float errs[VIS_PIX];
    int i, m = 0, h = 0, o = 0;
    for (i = 0; i < (int)VIS_PIX; i++) {
        azos_u32 e = P.rect.lut[HAL_VIS_LEFT][i];
        azos_u32 idx;
        double z, truth, got;
        uint8_t id;
        if (P.disp[i] == VIS_DISP_NONE || e == VIS_LUT_NONE) continue;
        idx = e >> VIS_LUT_POS_SHIFT;
        id = g_id[CAM_LEFT][idx];
        if ((want == 0) != (id == CAM_ID_GROUND) || id == CAM_ID_SKY) continue;
        z = g_depth[CAM_LEFT][idx];
        if (z > max_m) continue;
        truth = (double)VIS_F_PX * P.rect.base / z;
        got = (double)P.disp[i] / VIS_SUB;
        errs[m] = (float)fabs(got - truth);
        h += errs[m] <= 0.5f;
        o += errs[m] <= 1.0f;
        m++;
    }
    *n = m;
    *within_half = m ? (double)h / m : 0.0;
    *within_one = m ? (double)o / m : 0.0;
    /* median by counting: smallest e with at least half the errors not above it */
    *median_abs = 0.0;
    if (m > 0) {
        double lo = 0.0, hi = 64.0;
        int it;
        for (it = 0; it < 30; it++) {
            double mid = 0.5 * (lo + hi);
            int c = 0;
            for (i = 0; i < m; i++) c += errs[i] <= mid;
            if (2 * c >= m) hi = mid;
            else lo = mid;
        }
        *median_abs = hi;
    }
}

/**
 * @verifies HLR-VIS-020 LLR-VIS-RCT-009 LLR-VIS-RCT-010 LLR-VIS-RCT-011 LLR-VIS-STM-001
 * @verifies LLR-VIS-STM-002 LLR-VIS-STM-003 LLR-VIS-STM-004 LLR-VIS-STM-005 LLR-VIS-STM-006
 * @verifies LLR-VIS-STM-007 LLR-VIS-STM-008 LLR-VIS-STM-009 LLR-VIS-PIP-004 LLR-VIS-PIP-005
 * @verifies LLR-VIS-PIP-006 LLR-VIS-PIP-007 LLR-VIS-PIP-008
 * On a rendered pair (30 m up, a block 120 m ahead and one 60 m ahead to the right), the matched
 * disparities against the truth distances of the pixels: on the obstacles at least 85 % within
 * 1 px and the median error under 0.35 px; on the ground up to 200 m at least 80 % within 1 px
 * (fewer ground pixels are matched since the windows dominated by near-horizontal edges are
 * refused: the ground's texture, foreshortened, has many).
 */
static void t_stereo_against_truth(void)
{
    int n;
    double h, o, med;
    scene();
    UT_ASSERT(sim_command(&W, "obs add block n=0 e=120 len=20 wid=30 height=50"));
    UT_ASSERT(sim_command(&W, "obs add cyl n=25 e=60 r=4 height=40"));
    pose(0.0, 0.0, 30.0, 0.0, 0.0, 90.0);
    (void)warm();
    pose(0.0, 1.0, 30.0, 0.0, 0.0, 90.0);
    UT_EQ(picture(NULL), VIS_OUT_MAPPED);
    dump("stereo_left", sim_camera_frame(&W)->px[CAM_LEFT], CAM_W, CAM_H);
    dump_disp("stereo_disp");
    UT_ASSERT(P.mstats[VIS_LV_FULL].valid > 0u && P.mstats[VIS_LV_HALF].valid > 0u && P.mstats[VIS_LV_QUARTER].valid > 0u);
    disp_errors(1, 1000.0, &n, &h, &o, &med);
    printf("    obstacles: %d px matched, %.0f %% within 0.5 px, %.0f %% within 1 px, median %.2f px\n", n, 100.0 * h, 100.0 * o, med);
    UT_ASSERT(n > 1000);
    UT_ASSERT(o >= 0.85);
    UT_ASSERT(med < 0.35);
    disp_errors(0, 200.0, &n, &h, &o, &med);
    printf("    ground to 200 m: %d px matched, %.0f %% within 0.5 px, %.0f %% within 1 px, median %.2f px\n", n, 100.0 * h, 100.0 * o, med);
    UT_ASSERT(n > 2500);
    UT_ASSERT(o >= 0.80);
}

/** Size of the synthetic pictures of the edge-direction case. */
#define EDGE_W 64u
#define EDGE_H 48u

/** Match a synthetic pair over every row (8 disparities); the disparities of row y go to out. Without
    check, the edge-direction picture is VIS_PRE_CAP everywhere (sums of 0: nothing refused as edge). */
static void edge_match(const azos_u8 *l, const azos_u8 *r, int check, azos_s16 out[EDGE_H][EDGE_W], vis_match_stats_t *st)
{
    static vis_match_t m;
    static azos_u8 pl[EDGE_W * EDGE_H], pr[EDGE_W * EDGE_H], z[EDGE_W * EDGE_H];
    azos_u32 y;
    vis_pre_rows(l, (azos_u16)EDGE_W, (azos_u16)EDGE_H, 0u, (azos_u16)EDGE_H, pl);
    vis_pre_rows(r, (azos_u16)EDGE_W, (azos_u16)EDGE_H, 0u, (azos_u16)EDGE_H, pr);
    vis_hz_rows(l, (azos_u16)EDGE_W, (azos_u16)EDGE_H, 0u, (azos_u16)EDGE_H, z);
    if (!check) memset(z, VIS_PRE_CAP, sizeof(z));
    vis_match_begin(&m, (azos_u16)EDGE_W, (azos_u16)EDGE_H, 0u, (azos_u16)(EDGE_W - 1u), 0u, (azos_u16)(EDGE_H - 1u), 8u);
    for (y = 0u; y < EDGE_H; y++) {
        azos_u32 x;
        for (x = 0u; x < EDGE_W; x++) out[y][x] = (azos_s16)VIS_DISP_NONE;
    }
    for (y = VIS_WIN_R; vis_match_row(&m, pl, pr, z, out[y]); y++) {
    }
    *st = m.stats;
}

/**
 * @verifies HLR-VIS-020 LLR-VIS-RCT-014 LLR-VIS-STM-002 LLR-VIS-STM-005 LLR-VIS-STM-006 LLR-VIS-STM-007
 * The aperture problem: a sky-ground edge slanted 10 deg (as the horizon in a turn) whose right
 * picture lies half a pixel lower than the left (a misalignment within the alignment check) and
 * whose true disparity is 0: without the edge-direction check the windows on the edge would match
 * about 3 px away (0.5 / tan 10 deg); with it every window on the edge is refused (edge) and none
 * gives a disparity. A random texture shifted by 3 px is still matched at 3 px.
 */
static void t_edge_direction(void)
{
    static azos_u8 l[EDGE_W * EDGE_H], r[EDGE_W * EDGE_H];
    static azos_s16 out[EDGE_H][EDGE_W];
    vis_match_stats_t st;
    const double slope = tan(10.0 * D2R);
    azos_u32 x, y;
    int valid = 0, right = 0;
    for (y = 0u; y < EDGE_H; y++) {
        for (x = 0u; x < EDGE_W; x++) {
            double el = (double)y - (16.0 + slope * (double)x);       /* below the edge: positive */
            double er = (double)y - (16.5 + slope * (double)x);
            double al = el < -0.5 ? 0.0 : (el > 0.5 ? 1.0 : el + 0.5); /* area below the edge */
            double ar = er < -0.5 ? 0.0 : (er > 0.5 ? 1.0 : er + 0.5);
            l[y * EDGE_W + x] = (azos_u8)(170.0 - 110.0 * al + 0.5);
            r[y * EDGE_W + x] = (azos_u8)(170.0 - 110.0 * ar + 0.5);
        }
    }
    edge_match(l, r, 0, out, &st);
    for (y = 0u; y < EDGE_H; y++) {
        for (x = 0u; x < EDGE_W; x++) {
            if (out[y][x] != (azos_s16)VIS_DISP_NONE) {
                valid++;
                right += (out[y][x] >= 2 * VIS_SUB) ? 1 : 0;
            }
        }
    }
    printf("    slanted edge without the check: %d disparities, %d of them 2 px or more (truth 0)\n", valid, right);
    UT_ASSERT(valid > 50);
    UT_ASSERT(right * 2 > valid);
    edge_match(l, r, 1, out, &st);
    valid = 0;
    right = 0;
    for (y = 0u; y < EDGE_H; y++) {
        for (x = 0u; x < EDGE_W; x++) valid += (out[y][x] != (azos_s16)VIS_DISP_NONE) ? 1 : 0;
    }
    printf("    slanted edge: %u windows tried, %u refused as edge, %u flat, %d disparities\n", (unsigned)st.tried,
           (unsigned)st.edge, (unsigned)st.flat, valid);
    UT_ASSERT(st.edge > 100u);
    UT_EQ(valid, 0);
    srand(7u);
    for (y = 0u; y < EDGE_H; y++) {
        for (x = 0u; x < EDGE_W; x++) l[y * EDGE_W + x] = (azos_u8)(40 + rand() % 160);
    }
    for (y = 0u; y < EDGE_H; y++) {
        for (x = 0u; x < EDGE_W; x++) r[y * EDGE_W + x] = l[y * EDGE_W + ((x + 3u < EDGE_W) ? x + 3u : EDGE_W - 1u)];
    }
    edge_match(l, r, 1, out, &st);
    valid = 0;
    for (y = 0u; y < EDGE_H; y++) {
        for (x = 0u; x < EDGE_W; x++) {
            if (out[y][x] != (azos_s16)VIS_DISP_NONE) {
                valid++;
                right += (abs(out[y][x] - 3 * VIS_SUB) <= VIS_SUB / 4) ? 1 : 0;
            }
        }
    }
    printf("    random texture 3 px: %u windows tried, %u refused as edge, %d disparities, %d at 3 px\n", (unsigned)st.tried,
           (unsigned)st.edge, valid, right);
    UT_ASSERT(st.edge * 20u < st.tried);
    UT_ASSERT(valid > 1000);
    UT_ASSERT(right * 10 >= valid * 9);
}

/* ---- Ground, map and obstacles ---------------------------------------------------------------- */

/**
 * @verifies HLR-VIS-021 HLR-VIS-030 LLR-VIS-GND-001 LLR-VIS-GND-002 LLR-VIS-GND-003
 * @verifies LLR-VIS-GND-004 LLR-VIS-GND-005 LLR-VIS-GND-006 LLR-VIS-GND-007 LLR-VIS-PIP-009
 * @verifies LLR-VIS-PIP-010 LLR-VIS-MAP-006
 * Flying over the example terrain without obstacles (20 pictures, 40 m up, 20 m/s, turning and
 * pitching): most matched pixels are on the ground, and no obstacle is reported.
 */
static void t_ground_no_obstacle(void)
{
    hal_vis_obst_t out[HAL_VIS_OBST_MAX];
    azos_bool more;
    int k, reported = 0;
    scene();
    pose(200.0, -300.0, 40.0, 0.0, -3.0, 70.0);
    (void)warm();
    for (k = 0; k < 20; k++) {
        pose(200.0 + 2.0 * k, -300.0 + 0.5 * k, 40.0, 4.0 * sin(k * 0.4), -3.0 + 2.0 * cos(k * 0.3), 70.0 + k);
        UT_EQ(picture(NULL), VIS_OUT_MAPPED);
        reported += vis_obst_take(&P.map, out, &more);
    }
    printf("    last picture: %u placed, %u on the ground, %u above, %u below, %u out; %d obstacles reported\n",
           (unsigned)P.cells.valid, (unsigned)P.cells.ground, (unsigned)P.cells.above, (unsigned)P.cells.below,
           (unsigned)P.cells.out, reported);
    UT_ASSERT(P.cells.ground * 10u >= P.cells.valid * 8u);
    UT_EQ(reported, 0);
}

/**
 * @verifies HLR-VIS-002 HLR-VIS-022 HLR-VIS-030 HLR-VIS-031 HLR-VIS-032 LLR-VIS-PIP-002
 * @verifies LLR-VIS-PIP-011 LLR-VIS-MAP-001 LLR-VIS-MAP-002 LLR-VIS-MAP-003 LLR-VIS-MAP-004
 * @verifies LLR-VIS-MAP-005 LLR-VIS-MAP-007 LLR-VIS-MAP-008 LLR-VIS-MAP-009 LLR-VIS-MAP-012
 * @verifies LLR-VIS-MAP-013 LLR-VIS-MAP-014 LLR-VIS-MAP-015 LLR-VIS-APP-011
 * Approaching a block 20 m deep and 30 m wide, 50 m high, at 10 m/s from 190 m, 30 m up: it keeps
 * its identity and is reported (new once) after VIS_RPT_AGE_MIN pictures. The box is
 * conservative: it holds the block's width and reaches its near face (not beyond it by more than
 * a cell), its near face is at most 30 m early (the distance error of 2 sigma at 190 m spread
 * along the line of sight), it is at most 12 m wider than the block (a cell's reach on each
 * side), and its top is within 4 m. Each picture fits in the releases the schedule has for it.
 */
static void t_block_approach(void)
{
    hal_vis_obst_t out[HAL_VIS_OBST_MAX];
    azos_bool more;
    azos_u8 id = 0u;
    int k, news = 0;
    double worst_face = 0.0, worst_side = 0.0, worst_wid = 0.0, worst_top = 0.0, beyond = -1e9, inside = 1e9;
    double top_true;
    azos_u32 units_max = 0u;
    clock_t t0;
    double cpu = 0.0;
    scene();
    UT_ASSERT(sim_command(&W, "obs add block n=0 e=200 len=20 wid=30 height=50 hdg=90"));
    top_true = W.obs.o[0].top;
    pose(0.0, 0.0, 30.0, 0.0, 2.0, 270.0);
    (void)warm();
    for (k = 0; k < 12; k++) {
        azos_u8 n;
        pose(0.0, 1.0 * k, 30.0, 0.0, 2.0, 90.0);
        t0 = clock();
        UT_EQ(picture(NULL), VIS_OUT_MAPPED);
        cpu += (double)(clock() - t0) / CLOCKS_PER_SEC;
        units_max = (P.units_last > units_max) ? P.units_last : units_max;
        n = vis_obst_take(&P.map, out, &more);
        UT_ASSERT(!more);
        if (k + 1 < (int)VIS_RPT_AGE_MIN) UT_EQ(n, 0u);
        if (n > 0u) {
            double on, oe, face, side;
            const vis_obj_t *o = &P.map.obj[0];
            UT_EQ(n, 1u);
            if (id == 0u) id = out[0].id;
            UT_EQ(out[0].id, id);
            news += (out[0].flags & HAL_VIS_OF_NEW) != 0u;
            obj_place(o, &on, &oe);
            /* the block's near face is at E 190; the line of sight is east */
            face = oe - (double)fabsf(o->half_len * sinf(o->hdg)) - (double)fabsf(o->half_wid * cosf(o->hdg));
            side = on;
            worst_face = fmax(worst_face, fabs(face - 190.0));
            worst_side = fmax(worst_side, fabs(side));
            {   /* across the line of sight (north): the box's half extent */
                double across = fabs(o->half_len * cosf(o->hdg)) + fabs(o->half_wid * sinf(o->hdg));
                worst_wid = fmax(worst_wid, 2.0 * across - 30.0);
                inside = fmin(inside, across - fabs(side) - 15.0); /* >= 0: the block's width is inside */
            }
            beyond = fmax(beyond, face - 190.0);
            worst_top = fmax(worst_top, fabs((double)o->top - top_true));
            if (getenv("AZOS_VIS_VERBOSE") != NULL) {
                printf("      k %d range %.0f: N %.1f E %.1f, %.1f x %.1f m at %.0f deg, face err %.1f, cells %u\n", k, 190.0 - k, on, oe,
                       2.0 * o->half_len, 2.0 * o->half_wid, (double)o->hdg / D2R, face - 190.0, (unsigned)o->cells);
            }
            if (k == 11) {
                printf("    picture %d: id %u at N %.1f E %.1f, %.1f x %.1f m at %.0f deg, top %.1f (truth %.1f), conf %u, age %u\n", k,
                       (unsigned)o->id, on, oe, 2.0 * o->half_len, 2.0 * o->half_wid, (double)o->hdg / D2R, (double)o->top,
                       top_true, (unsigned)o->conf, (unsigned)o->age);
            }
        }
    }
    dump("block_left", sim_camera_frame(&W)->px[CAM_LEFT], CAM_W, CAM_H);
    dump_disp("block_disp");
    printf("    worst: near face %.1f m early, centre %.1f m aside, %.1f m wider, top %.1f m; %u releases of %u; %.1f ms a picture\n",
           worst_face, worst_side, worst_wid, worst_top, (unsigned)units_max, (unsigned)RELEASES_PER_PICTURE, 1000.0 * cpu / 12.0);
    UT_ASSERT(id != 0u);
    UT_EQ(news, 1);
    UT_ASSERT(beyond <= (double)VIS_MAP_CELL_M);
    UT_ASSERT(worst_face <= 30.0);
    UT_ASSERT(inside >= 0.0);
    UT_ASSERT(worst_side < 4.0);
    UT_ASSERT(worst_wid <= 12.0);
    UT_ASSERT(worst_top < 4.0);
    UT_ASSERT(units_max <= RELEASES_PER_PICTURE);
}

/**
 * @verifies HLR-VIS-030 HLR-VIS-031 LLR-VIS-MAP-004 LLR-VIS-PIP-011
 * The map emptied at the start takes VIS_MAP_N / VIS_MAP_CLEAR_ROWS pictures; a picture whose
 * fix is not valid is not mapped (NOFIX) and leaves the map as it was; a jump of 3 km empties
 * the map again.
 */
static void t_map_window_and_fix(void)
{
    vis_fix_t fix;
    azos_u8 n_before;
    scene();
    UT_ASSERT(sim_command(&W, "obs add block n=0 e=150 len=20 wid=20 height=50"));
    pose(0.0, 0.0, 30.0, 0.0, 0.0, 90.0);
    UT_EQ(warm(), VIS_MAP_N / VIS_MAP_CLEAR_ROWS);
    pose(0.0, 1.0, 30.0, 0.0, 0.0, 90.0);
    (void)picture(NULL);
    pose(0.0, 2.0, 30.0, 0.0, 0.0, 90.0);
    (void)picture(NULL);
    n_before = P.map.n_obj;
    UT_ASSERT(n_before >= 1u);
    fix_of(&fix);
    fix.valid = AZOS_FALSE;
    pose(0.0, 3.0, 30.0, 0.0, 0.0, 90.0);
    UT_EQ(picture(&fix), VIS_OUT_NOFIX);
    UT_EQ(P.map.n_obj, n_before);
    pose(3000.0, 0.0, 30.0, 0.0, 0.0, 270.0);
    UT_EQ(picture(NULL), VIS_OUT_PLACE); /* a jump: the map is emptied again */
    UT_EQ(P.map.n_obj, 0u);
    UT_EQ(warm(), VIS_MAP_N / VIS_MAP_CLEAR_ROWS);
}

/**
 * Work a rendered pair with its disparities replaced, before the ground is taken away, by those of
 * flat ground plus a patch of the columns x0 to x0 + 19 at forward distance fwd whose points lie
 * from h0 to h1 m above the ground: as the matcher would give them for such a thing. The pixels of
 * the patch above the ground's own ray are replaced (a thing in front of the ground).
 */
static void picture_patch(double fwd, double h0, double h1, uint32_t x0)
{
    const cam_frame_t *f;
    vis_fix_t fix;
    vis_view_t v;
    uint32_t x, y, guard = 0u;
    sim_camera_capture(&W, NULL, NULL);
    f = sim_camera_frame(&W);
    fix_of(&fix);
    vis_pipe_start(&P, f->px[CAM_LEFT], f->px[CAM_RIGHT], &fix);
    while (P.stage != (azos_u8)VIS_ST_CELLS && P.stage != (azos_u8)VIS_ST_IDLE && guard++ < 10000u) (void)vis_pipe_step(&P);
    UT_EQ(P.stage, VIS_ST_CELLS);
    vis_view_set(&v, &P.rect, fix.phi, fix.theta, fix.height);
    for (y = 0u; y < VIS_H; y++) {
        double by = ((double)y - (double)VIS_CY) / (double)VIS_F_PX;
        for (x = 0u; x < VIS_W; x++) {
            double cf = v.fwd[VIS_AX_X] * v.ax[x] + v.fwd[VIS_AX_Y] * by + v.fwd[VIS_AX_Z];
            double cd = v.down[VIS_AX_X] * v.ax[x] + v.down[VIS_AX_Y] * by + v.down[VIS_AX_Z];
            double d = (cd > 1e-3) ? v.fb * cd / v.cam_h : 0.0; /* the ground */
            if (x >= x0 && x < x0 + 20u && cf > 0.3) {
                double h = v.cam_h - fwd / cf * cd; /* the ray's height at the patch's distance */
                if (h >= h0 && h <= h1) d = v.fb * cf / fwd;
            }
            P.disp[y * VIS_W + x] = (d * VIS_SUB >= 1.0) ? (azos_s16)(d * VIS_SUB + 0.5) : (azos_s16)VIS_DISP_NONE;
        }
    }
    while (P.stage != (azos_u8)VIS_ST_IDLE && guard++ < 10000u) (void)vis_pipe_step(&P);
    UT_EQ(P.outcome, VIS_OUT_MAPPED);
}

/** The level columns whose nearest kept sighting is between a and b m ahead. */
static int columns_at(double a, double b)
{
    int u, n = 0;
    for (u = 0; u < (int)VIS_UW; u++) {
        if (P.nearest[u] >= a && P.nearest[u] <= b) n++;
    }
    return n;
}

/**
 * @verifies HLR-VIS-022 LLR-VIS-PIP-009 LLR-VIS-GND-002 LLR-VIS-GND-005
 * 85 m above flat ground: a patch 244 m ahead hanging 74 to 82 m above the ground (what the far,
 * faint ground near the horizon gave in the evaluation) is refused as floating and leaves no
 * sighting; the same patch reaching down to the ground (a wall) is kept; one reaching down out of
 * the bottom of the picture (a tall thing whose foot is not in view) is kept too. (A level column
 * at the patch's edge may take only some of its rows, as at the edge of any obstacle, and be
 * refused: at most 2.)
 */
static void t_floating(void)
{
    int hang, wall, tall;
    scene();
    pose(0.0, 0.0, 85.0, 0.0, 0.0, 90.0);
    (void)warm();
    picture_patch(244.0, 74.0, 82.0, 150u);
    hang = columns_at(230.0, 260.0);
    printf("    hanging 74-82 m: %u refused, %d columns with a sighting at 230-260 m\n", (unsigned)P.floating, hang);
    UT_ASSERT(P.floating >= 10u);
    UT_EQ(hang, 0);
    picture_patch(244.0, -1.0, 82.0, 150u);
    wall = columns_at(230.0, 260.0);
    printf("    standing 0-82 m: %u refused, %d columns with a sighting at 230-260 m\n", (unsigned)P.floating, wall);
    UT_ASSERT(P.floating <= 2u);
    UT_ASSERT(wall >= 10);
    pose(0.0, 0.0, 150.0, 0.0, 0.0, 90.0);
    (void)warm();
    picture_patch(150.0, -200.0, 140.0, 150u);
    tall = columns_at(140.0, 160.0);
    printf("    150 m up, 150 m ahead, its foot below the picture: %u refused, %d columns with a sighting\n", (unsigned)P.floating, tall);
    UT_ASSERT(P.floating <= 2u);
    UT_ASSERT(tall >= 10);
}

/** One picture's map work with no pixel matched (nothing fades): the sightings given, then every
 *  map stage over all rows. */
static void map_picture(vis_map_t *m, int fragment)
{
    static const azos_u8 seen[VIS_UW];
    static const azos_f32 nearest[VIS_UW], sigma[VIS_UW];
    vis_look_t look;
    azos_u16 r;
    azos_f32 n, e;
    look.cpsi = 1.0f;
    look.spsi = 0.0f;
    look.seen = seen;
    look.nearest = nearest;
    look.sigma = sigma;
    for (n = 202.0f; n < 240.0f; n += 4.0f) { /* a block 40 m square, 200 to 240 m north */
        for (e = -18.0f; e < 20.0f; e += 4.0f) vis_map_sight(m, m->ac_n + n, m->ac_e + e, 1.0f, 0.0f, 0.0f, 100.0f, AZOS_FALSE);
    }
    if (fragment) vis_map_sight(m, m->ac_n + 190.0f, m->ac_e + 2.0f, 1.0f, 0.0f, 0.0f, 100.0f, AZOS_FALSE); /* 12 m in front */
    for (r = 0u; r < (azos_u16)VIS_MAP_N; r = (azos_u16)(r + VIS_Q_MAP)) vis_map_fade_rows(m, r, (azos_u16)VIS_Q_MAP, &look);
    for (r = 0u; r < (azos_u16)VIS_MAP_N; r = (azos_u16)(r + VIS_Q_MAP)) vis_map_label_rows(m, r, (azos_u16)VIS_Q_MAP);
    for (r = 0u; r < (azos_u16)VIS_MAP_N; r = (azos_u16)(r + VIS_Q_MAP)) vis_map_group_rows(m, r, (azos_u16)VIS_Q_MAP);
    vis_map_objects(m);
}

/**
 * @verifies HLR-VIS-031 LLR-VIS-MAP-013 LLR-VIS-MAP-014
 * A block reported for some pictures, then a fragment of one cell in front of it, nearer and
 * within the block's gate: the block keeps its identity and its age (the largest obstacle is
 * given its identity first); the fragment gets a new one.
 */
static void t_identity_largest_first(void)
{
    static vis_map_t m;
    hal_geo_t pos;
    int k;
    azos_u8 id = 0u;
    pos.lat = 542900000;
    pos.lon = -1460000000;
    vis_map_reset(&m);
    for (k = 0; k < 40 && !vis_map_place(&m, pos); k++) {
    }
    UT_ASSERT(m.placed);
    for (k = 0; k < 4; k++) map_picture(&m, 0);
    UT_EQ(m.n_obj, 1u);
    id = m.obj[0].id;
    UT_EQ(m.obj[0].age, 2u);
    for (k = 0; k < 3; k++) map_picture(&m, 1);
    printf("    %u obstacles: ", (unsigned)m.n_obj);
    for (k = 0; k < (int)m.n_obj; k++) {
        printf("id %u (%u cells, age %u, %.0f m) ", (unsigned)m.obj[k].id, (unsigned)m.obj[k].cells, (unsigned)m.obj[k].age,
               (double)m.obj[k].range);
    }
    printf("\n");
    UT_EQ(m.n_obj, 2u);
    UT_ASSERT(m.obj[0].cells == 1u && m.obj[1].cells > 1u); /* the fragment is the nearer */
    UT_EQ(m.obj[1].id, id);
    UT_EQ(m.obj[1].age, 5u);
    UT_ASSERT(m.obj[0].id != id);
    UT_EQ(m.obj[0].age, 1u);
}

/* ---- Picture and alignment checks ------------------------------------------------------------- */

/**
 * @verifies HLR-VIS-011 LLR-VIS-MON-001 LLR-VIS-MON-002 LLR-VIS-MON-003 LLR-VIS-PIP-012
 * A picture that is the same as the one before is frozen; a picture without contrast (a blinded
 * camera, or one of a single grey) is flat; either ends the picture with the camera outcome and
 * leaves the map alone; good pictures pass.
 */
static void t_picture_checks(void)
{
    const cam_frame_t *f;
    vis_fix_t fix;
    vis_pic_t s;
    scene();
    pose(0.0, 0.0, 30.0, 0.0, 0.0, 90.0);
    (void)warm();
    UT_EQ(P.cam[0] | P.cam[1], 0u);
    /* the same pictures again */
    f = sim_camera_frame(&W);
    memcpy(g_frozen, f->px, sizeof(g_frozen));
    fix_of(&fix);
    vis_pipe_start(&P, g_frozen[0], g_frozen[1], &fix);
    while (P.stage != (azos_u8)VIS_ST_IDLE) (void)vis_pipe_step(&P);
    UT_EQ(P.outcome, VIS_OUT_CAMERA);
    UT_ASSERT((P.cam[0] & VIS_CAM_FROZEN) != 0u && (P.cam[1] & VIS_CAM_FROZEN) != 0u);
    /* the right camera blinded */
    UT_ASSERT(sim_command(&W, "cam fault right blind"));
    UT_EQ(picture(NULL), VIS_OUT_CAMERA);
    printf("    blinded: left bits %u, right bits %u\n", (unsigned)P.cam[0], (unsigned)P.cam[1]);
    UT_EQ(P.cam[0], 0u);
    UT_ASSERT((P.cam[1] & VIS_CAM_FLAT) != 0u);
    UT_ASSERT(sim_command(&W, "cam fault both none"));
    UT_EQ(picture(NULL), VIS_OUT_MAPPED);
    /* the measures by hand: one grey level */
    memset(g_frozen[0], 128, sizeof(g_frozen[0]));
    vis_pic_clear(&s);
    vis_pic_rows(&s, g_frozen[0], 0u, CAM_H);
    UT_EQ(s.n, (azos_u32)((NPIX + VIS_SAMPLE_STEP - 1u) / VIS_SAMPLE_STEP));
    UT_EQ(vis_pic_check(&s, AZOS_FALSE, 0u), VIS_CAM_FLAT);
    UT_EQ(vis_pic_check(&s, AZOS_TRUE, s.sig), VIS_CAM_FLAT | VIS_CAM_FROZEN);
}

/**
 * @verifies HLR-VIS-012 LLR-VIS-MON-004 LLR-VIS-MON-005 LLR-VIS-MON-006 LLR-VIS-MON-007
 * A camera turned 0.5 deg on its mounting (`cam fault shift`) puts the rows of the pair out by
 * about 4 px: the check finds it and the picture ends with the alignment outcome; the pair as
 * calibrated passes, over the example terrain and with an obstacle in view.
 */
static void t_alignment(void)
{
    int k;
    scene();
    UT_ASSERT(sim_command(&W, "obs add block n=0 e=150 len=20 wid=20 height=50"));
    pose(0.0, 0.0, 30.0, 0.0, 0.0, 90.0);
    (void)warm();
    for (k = 0; k < 4; k++) {
        pose(0.0, (double)k, 30.0 + k, 0.0, 0.0, 90.0);
        UT_EQ(picture(NULL), VIS_OUT_MAPPED);
        UT_ASSERT(P.align.tested >= VIS_AL_MIN_TESTED);
        UT_ASSERT(!vis_align_bad(&P.align));
    }
    printf("    calibrated: %u patches tested, %u offset\n", (unsigned)P.align.tested, (unsigned)P.align.off);
    UT_ASSERT(sim_command(&W, "cam fault right shift"));
    for (k = 0; k < 4; k++) {
        pose(0.0, 4.0 + k, 30.0, 0.0, 0.0, 90.0);
        UT_EQ(picture(NULL), VIS_OUT_ALIGN);
    }
    printf("    shifted: %u patches tested, %u offset\n", (unsigned)P.align.tested, (unsigned)P.align.off);
    UT_ASSERT(vis_align_bad(&P.align));
    vis_align_clear(&P.align);
    UT_EQ(P.align.tested, 0u);
    UT_ASSERT(!vis_align_bad(&P.align));
}

/* ---- Application ------------------------------------------------------------------------------ */

/** A navigation source's words for the present pose. */
static void nav_of(hal_vis_nav_t *v)
{
    vis_fix_t f;
    fix_of(&f);
    memset(v, 0, sizeof(*v));
    v->phi = f.phi;
    v->theta = f.theta;
    v->psi = f.psi;
    v->pos = f.pos;
    v->alt = f.alt;
    v->height = f.height;
    v->valid = (azos_u8)(HAL_VIS_NAV_ATT | HAL_VIS_NAV_POS | HAL_VIS_NAV_HGT);
}

/**
 * @verifies HLR-VIS-004 LLR-VIS-APP-005 LLR-VIS-APP-006
 * Two sources that agree: source 1. Roll, heading (also across north), position and height
 * disagreements beyond their tolerances: no fix, with the reason. One source without a validity
 * bit: the other. Neither: none.
 */
static void t_nav_choose(void)
{
    hal_vis_nav_t nav[HAL_VIS_NAV_SOURCES];
    vis_fix_t fix;
    world_init(&W, "");
    pose(0.0, 0.0, 100.0, 1.0, 2.0, 359.8);
    nav_of(&nav[0]);
    nav[1] = nav[0];
    nav[1].psi = (azos_f32)(0.5 * D2R); /* 0.7 deg the other side of north */
    nav[1].pos.lat += 50;
    UT_EQ(vis_nav_choose(nav, &fix), VIS_NAV_GOOD);
    UT_ASSERT(fix.valid);
    UT_EQ(fix.pos.lat, nav[0].pos.lat);
    nav[1].phi += (azos_f32)(VIS_NAV_ATT_TOL_RAD * 1.5f);
    UT_EQ(vis_nav_choose(nav, &fix), VIS_NAV_ATT);
    UT_ASSERT(!fix.valid);
    nav[1].phi = nav[0].phi;
    nav[1].psi = (azos_f32)(nav[0].psi - VIS_NAV_HDG_TOL_RAD * 1.5f);
    UT_EQ(vis_nav_choose(nav, &fix), VIS_NAV_HDG);
    nav[1].psi = nav[0].psi;
    nav[1].pos = world_geo(&W, 40.0, 0.0);
    UT_EQ(vis_nav_choose(nav, &fix), VIS_NAV_POS);
    nav[1].pos = nav[0].pos;
    nav[1].height = nav[0].height + 25.0f; /* 100 m up: the tolerance is the larger of 10 m and 10 % */
    UT_EQ(vis_nav_choose(nav, &fix), VIS_NAV_HGT);
    nav[1].height = nav[0].height + 9.0f;
    UT_EQ(vis_nav_choose(nav, &fix), VIS_NAV_GOOD);
    nav[0].valid = (azos_u8)(HAL_VIS_NAV_ATT | HAL_VIS_NAV_POS);
    nav[1].height = 77.0f;
    UT_EQ(vis_nav_choose(nav, &fix), VIS_NAV_GOOD);
    UT_NEAR(fix.height, 77.0, 1e-4);
    nav[1].valid = 0u;
    UT_EQ(vis_nav_choose(nav, &fix), VIS_NAV_NONE);
    UT_ASSERT(!fix.valid);
}

/**
 * @verifies HLR-VIS-003 LLR-VIS-APP-007 LLR-VIS-APP-008
 * The navigation at an exposure between two readings is mixed in proportion (heading across
 * north the shorter way); at or just after the newest it is the newest up to VIS_NAV_GAP_US;
 * before the oldest, after the gap, or with no history there is none.
 */
static void t_nav_at(void)
{
    static vis_nav_sample_t ring[VIS_NAV_RING];
    vis_nav_sample_t out;
    int k;
    memset(ring, 0, sizeof(ring));
    for (k = 0; k < 10; k++) {
        vis_nav_sample_t *s = &ring[(VIS_NAV_RING - 5 + k) % VIS_NAV_RING]; /* wraps round the ring */
        s->t_us = 1000000u + 25000u * (azos_u64)k;
        s->nav[0].phi = 0.01f * (float)k;
        s->nav[0].psi = (float)(fmod(359.0 + 0.5 * k, 360.0) * D2R);
        s->nav[0].pos.lat = 1000 * k;
        s->nav[0].height = 50.0f + (float)k;
        s->nav[0].valid = (azos_u8)(HAL_VIS_NAV_ATT | HAL_VIS_NAV_POS | HAL_VIS_NAV_HGT);
        s->nav[1] = s->nav[0];
    }
    UT_ASSERT(vis_nav_at(ring, 5u, 10u, 1000000u + 25000u * 3u + 10000u, &out));
    UT_NEAR(out.nav[0].phi, 0.034, 1e-5);
    UT_NEAR(out.nav[0].height, 53.4, 1e-4);
    UT_EQ(out.nav[0].pos.lat, 3400);
    UT_ASSERT(vis_nav_at(ring, 5u, 10u, 1000000u + 25000u * 1u + 12500u, &out));
    /* 359.5 to 0.0 deg: half way is 359.75 */
    UT_NEAR(fmod(out.nav[0].psi / D2R + 360.0, 360.0), 359.75, 1e-3);
    UT_ASSERT(vis_nav_at(ring, 5u, 10u, 1000000u + 25000u * 9u + VIS_NAV_GAP_US, &out));
    UT_NEAR(out.nav[0].height, 59.0, 1e-4);
    UT_ASSERT(!vis_nav_at(ring, 5u, 10u, 1000000u + 25000u * 9u + VIS_NAV_GAP_US + 1u, &out));
    UT_ASSERT(!vis_nav_at(ring, 5u, 10u, 999999u, &out));
    UT_ASSERT(!vis_nav_at(ring, 5u, 0u, 1000000u, &out));
}

/**
 * @verifies HLR-VIS-013 LLR-VIS-APP-004
 * A check goes bad after VIS_CHK_BAD_N bad results in a row and good again only after
 * VIS_CHK_GOOD_N good ones in a row; a single result of the other kind starts the count again.
 */
static void t_check_persistence(void)
{
    vis_check_t c;
    azos_u8 k;
    memset(&c, 0, sizeof(c));
    for (k = 0u; k < VIS_CHK_GOOD_N; k++) {
        UT_ASSERT(!c.ok);
        vis_check_update(&c, AZOS_TRUE);
    }
    UT_ASSERT(c.ok);
    for (k = 0u; k + 1u < VIS_CHK_BAD_N; k++) vis_check_update(&c, AZOS_FALSE);
    UT_ASSERT(c.ok);
    vis_check_update(&c, AZOS_TRUE);
    vis_check_update(&c, AZOS_FALSE);
    UT_ASSERT(c.ok);
    for (k = 0u; k + 1u < VIS_CHK_BAD_N; k++) vis_check_update(&c, AZOS_FALSE);
    UT_ASSERT(!c.ok);
    for (k = 0u; k + 1u < VIS_CHK_GOOD_N; k++) vis_check_update(&c, AZOS_TRUE);
    UT_ASSERT(!c.ok);
    vis_check_update(&c, AZOS_TRUE);
    UT_ASSERT(c.ok);
}

/**
 * @verifies HLR-VIS-032 HLR-VIS-040 HLR-VIS-041 HLR-VIS-043 LLR-VIS-APP-011 LLR-VIS-APP-018
 * Obstacles of the map are given only from VIS_RPT_AGE_MIN pictures on and up to
 * VIS_RPT_RANGE_MAX_M, new on the first, the
 * heading in degrees (0 to below 180) and the top limited; the report's status: VALID only with
 * both cameras, the alignment, the navigation and the pace; no sensing bits when the sensing
 * message is not fresh; PACE lost when the exposure is older than VIS_PACE_MAX_US; the age
 * saturated; and the CRC of the fields.
 */
static void t_take_and_report(void)
{
    static vis_map_t m;
    static vis_msg_sense_t s;
    hal_vis_obst_t out[HAL_VIS_OBST_MAX];
    hal_vis_report_t r;
    azos_bool more = AZOS_TRUE;
    azos_u8 bad = 0u;
    const azos_u8 all = (azos_u8)(HAL_VIS_ST_CAM_L | HAL_VIS_ST_CAM_R | HAL_VIS_ST_ALIGN | HAL_VIS_ST_NAV);
    memset(&m, 0, sizeof(m));
    m.n_obj = 3u;
    m.obj[0].id = 7u;
    m.obj[0].age = (azos_u8)(VIS_RPT_AGE_MIN - 1u);
    m.obj[1].id = 8u;
    m.obj[1].age = (azos_u8)VIS_RPT_AGE_MIN;
    m.obj[1].hdg = (azos_f32)(3.14159265358979323846 - 1e-7);
    m.obj[1].top = 20000.0f;
    m.obj[1].half_len = 5.0f;
    m.obj[1].half_wid = 2.0f;
    m.obj[1].flags = VIS_F_OPEN;
    m.obj[2].id = 9u;
    m.obj[2].age = 40u;
    m.obj[2].hdg = (azos_f32)(30.0 * D2R);
    m.obj[2].top = 123.0f;
    m.obj[2].half_len = 5.0f;
    m.obj[2].half_wid = 2.0f;
    m.obj[2].range = (azos_f32)VIS_RPT_RANGE_MAX_M;
    m.obj[3] = m.obj[2];
    m.obj[3].id = 10u;
    m.obj[3].range = (azos_f32)VIS_RPT_RANGE_MAX_M + 1.0f; /* too far to be reported */
    m.n_obj = 4u;
    UT_EQ(vis_obst_take(&m, out, &more), 2u);
    UT_ASSERT(!more);
    UT_EQ(out[0].id, 8u);
    UT_EQ(out[0].flags, HAL_VIS_OF_NEW | HAL_VIS_OF_OPEN);
    UT_ASSERT(out[0].hdg_deg >= 0.0f && out[0].hdg_deg < (float)HAL_VIS_HDG_MAX);
    UT_NEAR(out[0].top, HAL_VIS_TOP_MAX, 1e-3);
    UT_EQ(out[1].flags, 0u);
    UT_NEAR(out[1].hdg_deg, 30.0, 1e-3);
    m.more = AZOS_TRUE;
    (void)vis_obst_take(&m, out, &more);
    UT_ASSERT(more);
    /* report status */
    memset(&s, 0, sizeof(s));
    s.seq = 42u;
    s.t_us = 5000000u;
    s.status = all;
    s.n = 2u;
    memcpy(s.obst, out, sizeof(out));
    vis_report_build(&s, AZOS_TRUE, 5000000u + 150000u, 9u, &r);
    UT_EQ(r.version, HAL_VIS_RPT_VERSION);
    UT_EQ(r.count, 9u);
    UT_EQ(r.seq, 42u);
    UT_EQ(r.t_ms, 5000u);
    UT_EQ(r.age_ms, 150u);
    UT_EQ(r.status, all | HAL_VIS_ST_PACE | HAL_VIS_ST_VALID);
    UT_EQ(r.n, 2u);
    UT_EQ(r.crc, vis_icd_crc(&r));
    UT_EQ(vis_icd_check(&r, &bad), VIS_ICD_OK);
    s.status = (azos_u8)(all & ~HAL_VIS_ST_CAM_R);
    vis_report_build(&s, AZOS_TRUE, 5000000u + 150000u, 9u, &r);
    UT_EQ(r.status, s.status | HAL_VIS_ST_PACE);
    s.status = all;
    vis_report_build(&s, AZOS_FALSE, 5000000u + 150000u, 9u, &r);
    UT_EQ(r.status, 0u);
    vis_report_build(&s, AZOS_TRUE, 5000000u + VIS_PACE_MAX_US + 1000u, 9u, &r);
    UT_EQ(r.status, all);
    vis_report_build(&s, AZOS_TRUE, 5000000u + 100000000u, 9u, &r);
    UT_EQ(r.age_ms, 0xFFFFu);
    s.seq = 0u;
    s.more = 1u;
    vis_report_build(&s, AZOS_TRUE, 5000000u + 1000u, 9u, &r);
    UT_EQ(r.age_ms, 0xFFFFu);
    UT_EQ(r.status, all | HAL_VIS_ST_MORE);
}

/**
 * @verifies HLR-VIS-005 LLR-VIS-APP-001
 * The fault catalogue: VIS_FLT_COUNT entries in code order, each with a name and a text, all
 * codes below 32 (they are bits of the fault states).
 */
static void t_catalogue(void)
{
    azos_u16 n = 0u, i;
    const azos_fault_def_t *c = vis_fault_catalogue(&n);
    UT_ASSERT(c != NULL);
    UT_ASSERT(n >= 13u);
    for (i = 0u; c != NULL && i < n; i++) {
        UT_ASSERT(c[i].name != NULL && c[i].meaning != NULL);
        UT_ASSERT(c[i].code >= AZOS_FAULT_APP_FIRST && c[i].code < AZOS_FAULT_APP_FIRST + 32u);
        if (i > 0u) UT_ASSERT(c[i].code > c[i - 1u].code);
    }
}

void suite_vision(void)
{
    static const ut_case_t cases[] = {
        { "vision report: layout, CRC and round trip", t_icd_layout_round_trip },
        { "vision report: every bit error and implausible field refused", t_icd_checks },
        { "vision: position codes", t_geo },
        { "vision: lens model and rectification", t_lens_and_rect },
        { "vision: stereo disparity against the rendered truth", t_stereo_against_truth },
        { "vision: windows on near-horizontal edges refused (aperture problem)", t_edge_direction },
        { "vision: ground removed over the example terrain, no obstacle", t_ground_no_obstacle },
        { "vision: block approach, place, size, identity and time", t_block_approach },
        { "vision: map window and a picture without a fix", t_map_window_and_fix },
        { "vision: a sighting hanging above the ground refused, a standing one kept", t_floating },
        { "vision: identities given to the largest obstacle first", t_identity_largest_first },
        { "vision: frozen and flat pictures", t_picture_checks },
        { "vision: alignment check with a shifted camera", t_alignment },
        { "vision: choice of the navigation source", t_nav_choose },
        { "vision: navigation at the exposure", t_nav_at },
        { "vision: persistence of the camera checks", t_check_persistence },
        { "vision: obstacles taken and the report built", t_take_and_report },
        { "vision: fault catalogue", t_catalogue },
    };
    (void)ut_run("Vision computer", cases, UT_COUNT(cases));
}
