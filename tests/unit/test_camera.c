/**
 * @file test_camera.c
 * @brief Unit tests of the forward stereo cameras and their renderer (sim/camera.c,
 *        sim/cam_render.c, sim/cam_stream.c) and of the hidden obstacles (sim/obstacles.c): the
 *        lens model, the ground, the terrain and the obstacles against positions worked out by
 *        hand, the same point in both pictures, the weather and the light, the sensor, the frame
 *        timing, the injected failures, the commands, and the time a frame takes. The simulator
 *        is test equipment: its requirements are TE-CAM-* in docs/design/camera.md and TE-OBS-*
 *        in docs/design/obstacles.md, not HLRs.
 *
 * With the environment variable AZOS_CAM_DUMP set to a folder, the cases write their pictures
 * there as PGM files (the pictures of docs/design/camera.md come from them).
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cam_stream.h"
#include "camera.h"
#include "commands.h"
#include "obst_icd.h"
#include "terrain.h"
#include "ut.h"
#include "world.h"

#ifdef _WIN32
#include <direct.h>
#define RMDIR(p) _rmdir(p)
#else
#include <unistd.h>
#define RMDIR(p) rmdir(p)
#endif

#define D2R (3.14159265358979323846 / 180.0)
#define NPIX (CAM_W * CAM_H)
#define TMP_DIR "ut_cam_tmp"

static world_t W;
static float g_depth[CAM_EYES][NPIX];
static uint8_t g_id[CAM_EYES][NPIX];
static uint8_t g_keep[CAM_EYES][NPIX];

/* ---- Helpers ---------------------------------------------------------------------------------- */

/** Aircraft at a pose: north, east, height (m), roll, pitch, heading (deg). */
static void pose(double n, double e, double hgt, double phi, double theta, double psi)
{
    W.heli.pos[AX_X] = n;
    W.heli.pos[AX_Y] = e;
    W.heli.pos[AX_Z] = -hgt;
    W.heli.phi = phi * D2R;
    W.heli.theta = theta * D2R;
    W.heli.psi = psi * D2R;
}

/** A clear, cloudless noon without sensor noise: pictures that depend on the geometry alone. */
static void clear_day(void)
{
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "env cloud 1500 0"));
    UT_ASSERT(sim_command(&W, "cam noise 0"));
}

/** Expose and draw a frame now, with the truth maps. */
static const cam_frame_t *shoot(void)
{
    float *d[CAM_EYES] = { g_depth[CAM_LEFT], g_depth[CAM_RIGHT] };
    uint8_t *i[CAM_EYES] = { g_id[CAM_LEFT], g_id[CAM_RIGHT] };
    sim_camera_capture(&W, d, i);
    return sim_camera_frame(&W);
}

/** The same after n frames more, so that the automatic exposure has settled. */
static const cam_frame_t *shoot_settled(int n)
{
    while (n-- > 0) sim_camera_capture(&W, NULL, NULL);
    return shoot();
}

/** Write a picture as a PGM file when AZOS_CAM_DUMP names a folder. */
static void dump(const char *name, const uint8_t *px)
{
    const char *dir = getenv("AZOS_CAM_DUMP");
    char path[512];
    FILE *f;
    if (dir == NULL || dir[0] == '\0') return;
    snprintf(path, sizeof(path), "%s/%s.pgm", dir, name);
    f = fopen(path, "wb");
    if (f == NULL) return;
    fprintf(f, "P5\n%d %d\n255\n", CAM_W, CAM_H);
    fwrite(px, 1u, (size_t)NPIX, f);
    fclose(f);
}

static void dump_pair(const char *name, const cam_frame_t *f)
{
    char n[128];
    snprintf(n, sizeof(n), "%s_left", name);
    dump(n, f->px[CAM_LEFT]);
    snprintf(n, sizeof(n), "%s_right", name);
    dump(n, f->px[CAM_RIGHT]);
}

/** Mean and standard deviation of the grey levels of a rectangle (x1, y1 not included). */
static void stats(const uint8_t *px, int x0, int y0, int x1, int y1, double *mean, double *sd)
{
    double s = 0.0, q = 0.0;
    int x, y, n = 0;
    for (y = y0; y < y1; y++) {
        for (x = x0; x < x1; x++) {
            const double v = px[y * CAM_W + x];
            s += v;
            q += v * v;
            n++;
        }
    }
    *mean = s / n;
    *sd = sqrt(fmax(q / n - (*mean) * (*mean), 0.0));
}

/** Radiance a noise-free grey level stands for at the present exposure. */
static double radiance(double dn)
{
    return (dn - CAM_BLACK_DN) / (double)W.cam.dn_gain;
}

/** Ray of a pixel in camera axes (x, y, 1): the lens model inverted on the pixel error. */
static void pixel_ray(const cam_lens_t *L, double px, double py, double r[AX_N])
{
    double x = (px - L->cx) / L->fx, y = (py - L->cy) / L->fy;
    int k;
    for (k = 0; k < 40; k++) {
        double p[AX_N] = { x, y, 1.0 }, qx, qy;
        (void)cam_lens_project(L, p, &qx, &qy);
        x += (px - qx) / L->fx;
        y += (py - qy) / L->fy;
    }
    r[AX_X] = x;
    r[AX_Y] = y;
    r[AX_Z] = 1.0;
}

/** Direction (north, east, down; 1 along the optical axis) of a pixel's ray. */
static void pixel_dir(const cam_frame_t *f, int eye, double px, double py, double d[AX_N])
{
    cam_lens_t L;
    double r[AX_N];
    int i;
    sim_camera_lens(eye, &L);
    pixel_ray(&L, px, py, r);
    for (i = 0; i < AX_N; i++) d[i] = f->view[eye].r[i][AX_X] * r[AX_X] + f->view[eye].r[i][AX_Y] * r[AX_Y] + f->view[eye].r[i][AX_Z];
}

/** Pixel where a camera shows a point of the world (north, east, up); false when behind it. */
static bool project(const cam_frame_t *f, int eye, double n, double e, double up, double *px, double *py)
{
    cam_lens_t L;
    double p[AX_N] = { n, e, -up }, pc[AX_N];
    sim_camera_lens(eye, &L);
    cam_view_point(&f->view[eye], p, pc);
    return cam_lens_project(&L, pc, px, py);
}

/** Grey level at a place between pixel centres (bilinear). */
static double sample(const uint8_t *px, double x, double y)
{
    const int xi = (int)floor(x), yi = (int)floor(y);
    const double a = x - xi, b = y - yi;
    const uint8_t *p = px + yi * CAM_W + xi;
    return (p[0] * (1.0 - a) + p[1] * a) * (1.0 - b) + (p[CAM_W] * (1.0 - a) + p[CAM_W + 1] * a) * b;
}

/** Number of pixels of a picture that show obstacle i of the scene. */
static int count_id(int eye, int i)
{
    int k, n = 0;
    for (k = 0; k < NPIX; k++) n += (g_id[eye][k] == (uint8_t)(CAM_ID_OBST + i)) ? 1 : 0;
    return n;
}

/** Centre of the pixels of a picture that show obstacle i. */
static void centre_id(int eye, int i, double *cx, double *cy)
{
    double sx = 0.0, sy = 0.0;
    int x, y, n = 0;
    for (y = 0; y < CAM_H; y++) {
        for (x = 0; x < CAM_W; x++) {
            if (g_id[eye][y * CAM_W + x] == (uint8_t)(CAM_ID_OBST + i)) {
                sx += x;
                sy += y;
                n++;
            }
        }
    }
    *cx = (n > 0) ? sx / n : -1.0;
    *cy = (n > 0) ? sy / n : -1.0;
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

/* ---- Lens, ground and obstacles --------------------------------------------------------------- */

/* TE-CAM-001 TE-CAM-002 */
static void t_lens_and_ground(void)
{
    const cam_frame_t *f;
    cam_lens_t L, R;
    double worst = 0.0;
    int e, x, y, n_sky = 0;
    clear_day();
    sim_camera_lens(CAM_LEFT, &L);
    sim_camera_lens(CAM_RIGHT, &R);
    UT_NEAR(R.pos[AX_Y] - L.pos[AX_Y], CAM_BASELINE_M, 1e-12);
    UT_NEAR(L.fx, CAM_F_PX, 5.0);
    /* a pixel's ray goes back to the pixel through the lens model, corners included */
    for (y = 0; y < CAM_H; y += 67) {
        for (x = 0; x < CAM_W; x += 79) {
            double r[AX_N], qx, qy;
            pixel_ray(&R, x, y, r);
            UT_ASSERT(cam_lens_project(&R, r, &qx, &qy));
            UT_NEAR(qx, x, 1e-6);
            UT_NEAR(qy, y, 1e-6);
        }
    }
    /* barrel distortion: the corner pixel looks further out than a pinhole of the same focal length */
    {
        double r[AX_N];
        pixel_ray(&L, 0.0, 0.0, r);
        UT_ASSERT(fabs(r[AX_X]) > (L.cx / L.fx) * 1.02);
    }
    /* flat ground, the aircraft banked and pitched: every ground pixel at the distance of its own ray */
    pose(120.0, -40.0, 55.0, 12.0, -6.0, 33.0);
    f = shoot();
    UT_EQ(f->seq, 1);
    UT_ASSERT(f->valid[CAM_LEFT] && f->valid[CAM_RIGHT]);
    for (e = 0; e < CAM_EYES; e++) {
        const double alt = -f->view[e].pos[AX_Z];
        for (y = 3; y < CAM_H; y += 11) {
            for (x = 2; x < CAM_W; x += 13) {
                double d[AX_N];
                const float t = g_depth[e][y * CAM_W + x];
                pixel_dir(f, e, x, y, d);
                if (d[AX_Z] > 1e-3) {
                    const double want = alt / d[AX_Z];
                    UT_EQ(g_id[e][y * CAM_W + x], CAM_ID_GROUND);
                    worst = fmax(worst, fabs(t - want) / want);
                } else if (d[AX_Z] < -1e-3) {
                    UT_EQ(g_id[e][y * CAM_W + x], CAM_ID_SKY);
                    UT_ASSERT(t >= (float)CAM_T_SKY);
                    n_sky++;
                }
            }
        }
    }
    printf("    flat ground: largest distance error %.2e of the distance\n", worst);
    UT_ASSERT(worst < 2e-4);
    UT_ASSERT(n_sky > 50);
    /* the two cameras are exposed together, CAM_BASELINE_M apart along the aircraft's right */
    {
        const double *a = f->view[CAM_LEFT].pos, *b = f->view[CAM_RIGHT].pos;
        UT_NEAR(sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2])), CAM_BASELINE_M, 1e-9);
    }
    dump_pair("ground_banked", f);
}

/* TE-CAM-002 TE-CAM-003 */
static void t_obstacle_outline(void)
{
    const cam_frame_t *f;
    double xl, xr, yt, yb, y_dummy, sky, body;
    int e, x, y, n;
    clear_day();
    /* a block 30 m wide, its near face 400 m ahead, taller than the camera is high: seen against the sky */
    UT_ASSERT(sim_command(&W, "obs add block n=420 e=3.3 len=40 wid=30 height=120"));
    pose(0.0, 0.0, 40.0, 0.0, 0.0, 0.0);
    f = shoot();
    for (e = 0; e < CAM_EYES; e++) {
        const uint8_t *px = f->px[e];
        const int row0 = 40, row1 = 110; /* rows above the horizon, across the face */
        double cov_l = 0.0, cov_r = 0.0;
        UT_ASSERT(project(f, e, 400.0, 3.3 - 15.0, 60.0, &xl, &y_dummy));
        UT_ASSERT(project(f, e, 400.0, 3.3 + 15.0, 60.0, &xr, &y_dummy));
        UT_ASSERT(project(f, e, 400.0, 3.3, 120.0, &y_dummy, &yt));
        /* the truth map: the face between its two edges, to the pixel */
        y = 80;
        for (x = 0; x < CAM_W; x++) {
            const bool in = g_id[e][y * CAM_W + x] == (uint8_t)CAM_ID_OBST;
            if ((double)x < xl - 0.6 || (double)x > xr + 0.6) UT_ASSERT(!in);
            if ((double)x > xl + 0.6 && (double)x < xr - 0.6) UT_ASSERT(in);
        }
        {
            /* the near face is the plane north = 400: the distance along the optical axis of the pixel's own ray */
            double d[AX_N];
            x = (int)((xl + xr) * 0.5);
            pixel_dir(f, e, x, 80, d);
            UT_NEAR(g_depth[e][80 * CAM_W + x], (400.0 - f->view[e].pos[AX_X]) / d[AX_X], 0.02);
        }
        /* the edge pixel is a blend of sky and concrete in the share the edge cuts it: the mean
           over many rows gives the share, and with it the edge's place to a tenth of a pixel */
        sky = body = 0.0;
        n = 0;
        for (y = row0; y < row1; y++) {
            sky += px[y * CAM_W + (int)floor(xl + 0.5) - 3] + px[y * CAM_W + (int)floor(xr + 0.5) + 3];
            body += px[y * CAM_W + (int)floor(xl + 0.5) + 3] + px[y * CAM_W + (int)floor(xr + 0.5) - 3];
            cov_l += px[y * CAM_W + (int)floor(xl + 0.5)];
            cov_r += px[y * CAM_W + (int)floor(xr + 0.5)];
            n++;
        }
        sky /= 2.0 * n;
        body /= 2.0 * n;
        UT_ASSERT(fabs(body - sky) > 20.0); /* concrete in the sun against the sky */
        cov_l = (cov_l / n - sky) / (body - sky);
        cov_r = (cov_r / n - sky) / (body - sky);
        printf("    camera %d: edges at x %.2f and %.2f; edge pixels %.2f and %.2f concrete (expected %.2f and %.2f)\n", e, xl, xr,
               cov_l, cov_r, floor(xl + 0.5) + 0.5 - xl, xr - (floor(xr + 0.5) - 0.5));
        UT_NEAR(cov_l, floor(xl + 0.5) + 0.5 - xl, 0.12);
        UT_NEAR(cov_r, xr - (floor(xr + 0.5) - 0.5), 0.12);
        /* the top edge, across the rows */
        {
            const int yi = (int)floor(yt + 0.5), xm0 = (int)xl + 4, xm1 = (int)xr - 4;
            double top = 0.0, up = 0.0, down = 0.0;
            n = 0;
            for (x = xm0; x < xm1; x++) {
                top += px[yi * CAM_W + x];
                up += px[(yi - 3) * CAM_W + x];
                down += px[(yi + 3) * CAM_W + x];
                n++;
            }
            UT_NEAR((top - up) / (down - up), (double)yi + 0.5 - yt, 0.15);
        }
    }
    /* seen from the two cameras the face is 1000 px m / 400 m = 2.5 px apart (the lenses differ a little) */
    UT_ASSERT(project(f, CAM_LEFT, 400.0, 3.3, 60.0, &xl, &yt));
    UT_ASSERT(project(f, CAM_RIGHT, 400.0, 3.3, 60.0, &xr, &yb));
    UT_NEAR((xl - 241.3) - (xr - 237.4), CAM_F_PX * CAM_BASELINE_M / (400.0 - CAM_POS_X_M), 1.5);
    dump_pair("block_400m", f);
}

/* TE-CAM-003 */
static void t_same_point_both_cameras(void)
{
    const cam_frame_t *f;
    static const double pts[][3] = {
        /* on the block's near face (north 300), on the cylinder's side, on the ground: north, east, up */
        { 300.0, -8.0, 30.0 }, { 300.0, 6.0, 55.0 }, { 300.0, 11.0, 18.0 }, { 300.0, -13.0, 70.0 },
        { 150.0, -10.0, 0.0 }, { 220.0, 25.0, 0.0 }, { 400.0, -60.0, 0.0 }, { 120.0, 8.0, 0.0 },
    };
    double worst = 0.0;
    unsigned k;
    clear_day();
    UT_ASSERT(sim_command(&W, "obs add block n=320 e=0 len=40 wid=40 height=90"));
    pose(0.0, 0.0, 45.0, 2.0, -3.0, 1.0);
    f = shoot();
    for (k = 0; k < UT_COUNT(pts); k++) {
        double xl, yl, xr, yr, sa = 0.0, sb = 0.0, saa = 0.0, sbb = 0.0, sab = 0.0, rms = 0.0, corr;
        int i, j, n = 0;
        UT_ASSERT(project(f, CAM_LEFT, pts[k][0], pts[k][1], pts[k][2], &xl, &yl));
        UT_ASSERT(project(f, CAM_RIGHT, pts[k][0], pts[k][1], pts[k][2], &xr, &yr));
        UT_ASSERT(xl > 6.0 && xl < CAM_W - 7.0 && yl > 6.0 && yl < CAM_H - 7.0);
        for (j = -3; j <= 3; j++) {
            for (i = -3; i <= 3; i++) {
                const double a = sample(f->px[CAM_LEFT], xl + i, yl + j), b = sample(f->px[CAM_RIGHT], xr + i, yr + j);
                sa += a;
                sb += b;
                saa += a * a;
                sbb += b * b;
                sab += a * b;
                rms += (a - b) * (a - b);
                n++;
            }
        }
        rms = sqrt(rms / n);
        corr = (sab - sa * sb / n) / sqrt(fmax((saa - sa * sa / n) * (sbb - sb * sb / n), 1e-9));
        printf("    point %u: left (%.1f, %.1f) right (%.1f, %.1f), patches differ by %.2f grey levels rms, correlation %.3f\n", k, xl, yl,
               xr, yr, rms, corr);
        worst = fmax(worst, rms);
        UT_ASSERT(rms < 2.5);
        UT_ASSERT(corr > 0.9);
    }
    UT_ASSERT(worst > 0.0);
    dump_pair("same_point", f);
}

/* TE-CAM-004 */
static void t_terrain(void)
{
    enum { N = 81 };
    static float h[N * N];
    const cam_frame_t *f;
    const double spacing = 100.0, slope = 0.04; /* an inclined plane rising to the north, 4 m in 100 m */
    double worst = 0.0, px, py;
    int e, x, y, i, j, checked = 0;
    clear_day();
    for (j = 0; j < N; j++) {
        for (i = 0; i < N; i++) h[j * N + i] = (float)(slope * (j * spacing - 2000.0));
    }
    UT_ASSERT(terrain_set(&W.terrain, N, N, spacing, -2000.0, -4000.0, h));
    pose(0.0, 0.0, 60.0, 4.0, 2.0, 5.0);
    f = shoot();
    for (e = 0; e < CAM_EYES; e++) {
        const double *c = f->view[e].pos;
        for (y = 4; y < CAM_H; y += 9) {
            for (x = 3; x < CAM_W; x += 17) {
                double d[AX_N];
                const float t = g_depth[e][y * CAM_W + x];
                pixel_dir(f, e, x, y, d);
                /* the ray meets the plane up = slope * north where -down - t dd = slope (north + t dn) */
                if (g_id[e][y * CAM_W + x] == (uint8_t)CAM_ID_GROUND) {
                    const double want = (-c[AX_Z] - slope * c[AX_X]) / (d[AX_Z] + slope * d[AX_X]);
                    if (want > 0.0 && want < 5000.0) {
                        worst = fmax(worst, fabs(t - want) / want);
                        checked++;
                    }
                }
            }
        }
        /* the skyline is the far edge of the grid, 6 km north and 240 m up: where the lens puts it */
        UT_ASSERT(project(f, e, 6000.0, 6000.0 * tan(5.0 * D2R), 240.0, &px, &py));
        x = (int)(px + 0.5);
        y = (int)(py + 0.5);
        UT_EQ(g_id[e][(y - 2) * CAM_W + x], CAM_ID_SKY);
        UT_EQ(g_id[e][(y + 2) * CAM_W + x], CAM_ID_GROUND);
    }
    printf("    terrain: %d pixels, largest distance error %.2e of the distance\n", checked, worst);
    UT_ASSERT(checked > 300);
    UT_ASSERT(worst < 0.01);
    dump_pair("terrain_slope", f);
    terrain_free(&W.terrain);
}

/* ---- Weather, light and sensor ---------------------------------------------------------------- */

/** Share of the light the lens lets through to a pixel (vignetting). */
static double vignette(int eye, double px, double py)
{
    cam_lens_t L;
    double r[AX_N], v;
    sim_camera_lens(eye, &L);
    pixel_ray(&L, px, py, r);
    v = 1.0 / (1.0 + CAM_VIGNETTE * (r[AX_X] * r[AX_X] + r[AX_Y] * r[AX_Y]));
    return v * v;
}

/** Radiance of the middle of the face of the block 400 m ahead, and of the sky beside it. */
static void face_and_sky(const cam_frame_t *f, double *face, double *sky)
{
    double xc, yc, m, sd;
    UT_ASSERT(project(f, CAM_LEFT, 400.0, 0.0, 80.0, &xc, &yc));
    stats(f->px[CAM_LEFT], (int)xc - 12, (int)yc - 10, (int)xc + 12, (int)yc + 10, &m, &sd);
    *face = radiance(m) / vignette(CAM_LEFT, xc, yc);
    stats(f->px[CAM_LEFT], (int)xc - 120, (int)yc - 10, (int)xc - 90, (int)yc + 10, &m, &sd);
    *sky = radiance(m) / vignette(CAM_LEFT, xc - 105.0, yc);
}

/* TE-CAM-005 */
static void t_weather(void)
{
    static const double vis[] = { 5000.0, 2000.0, 1000.0, 600.0, 300.0 };
    const cam_frame_t *f;
    double face0, sky0, face, sky;
    float exp0;
    unsigned k;
    clear_day();
    UT_ASSERT(sim_command(&W, "obs add block n=440 e=0 len=80 wid=80 height=200"));
    pose(0.0, 0.0, 40.0, 0.0, 0.0, 0.0);
    UT_ASSERT(sim_command(&W, "env vis 50000"));
    f = shoot_settled(8);
    face_and_sky(f, &face0, &sky0);
    dump("weather_clear", f->px[CAM_LEFT]);
    UT_ASSERT(face0 - sky0 > 0.05);
    UT_ASSERT(sky0 < CAM_SKY_HOR - 0.02); /* a clear sky is darker above the horizon */
    /* fog: the face's contrast against the horizon falls as exp(-3.912 distance / visibility) */
    for (k = 0; k < UT_COUNT(vis); k++) {
        char cmd[64];
        double want, got;
        snprintf(cmd, sizeof(cmd), "env vis %.0f", vis[k]);
        UT_ASSERT(sim_command(&W, cmd));
        f = shoot_settled(8);
        face_and_sky(f, &face, &sky);
        want = exp(-CAM_KOSCHMIEDER * (400.0 - CAM_POS_X_M) * (1.0 / vis[k] - 1.0 / 50000.0));
        got = (face - CAM_SKY_HOR) / (face0 - CAM_SKY_HOR);
        printf("    visibility %5.0f m: contrast of a face 400 m away %.3f of the clear day's (expected %.3f)\n", vis[k], got, want);
        UT_NEAR(got, want, 0.04);
        if (vis[k] == 600.0) dump("weather_fog600", f->px[CAM_LEFT]);
        if (vis[k] == 300.0) UT_NEAR(sky, CAM_SKY_HOR, 0.01); /* in fog the sky is the fog */
    }
    /* overcast: no sun on the face, which is now darker than the sky; the exposure is longer */
    UT_ASSERT(sim_command(&W, "env vis 50000"));
    UT_ASSERT(sim_command(&W, "env cloud 1500 1"));
    exp0 = f->exp_ms;
    f = shoot_settled(8);
    face_and_sky(f, &face0, &sky0);
    UT_ASSERT(face0 < CAM_SKY_OVERCAST - 0.05);
    UT_ASSERT(f->exp_ms > 1.5f * exp0);
    dump("weather_overcast", f->px[CAM_LEFT]);
    /* rain: more extinction and less light still; streaks that differ in the two pictures */
    exp0 = f->exp_ms;
    UT_ASSERT(sim_command(&W, "env rain 1"));
    f = shoot_settled(8);
    face_and_sky(f, &face, &sky);
    printf("    heaviest rain: contrast of the face %.3f of the dry overcast day's (expected %.3f), exposure %.2f ms\n",
           (face - CAM_SKY_OVERCAST) / (face0 - CAM_SKY_OVERCAST), exp(-CAM_RAIN_EXT * 398.0), (double)f->exp_ms);
    UT_NEAR((face - CAM_SKY_OVERCAST) / (face0 - CAM_SKY_OVERCAST), exp(-CAM_RAIN_EXT * (400.0 - CAM_POS_X_M)), 0.06);
    UT_ASSERT(f->exp_ms > 1.5f * exp0);
    UT_ASSERT(memcmp(f->px[CAM_LEFT], f->px[CAM_RIGHT], (size_t)NPIX) != 0);
    dump("weather_rain", f->px[CAM_LEFT]);
    /* low cloud: an aircraft above the base of a broken layer is in cloud, and sees 80 m */
    UT_ASSERT(sim_command(&W, "env rain 0"));
    UT_ASSERT(sim_command(&W, "env cloud 30 0.9"));
    f = shoot_settled(8);
    face_and_sky(f, &face, &sky);
    UT_ASSERT(fabs(face - sky) < 0.004);
    dump("weather_in_cloud", f->px[CAM_LEFT]);
    /* the same block at sunset and at dusk (the light itself is the next case's) */
    UT_ASSERT(sim_command(&W, "env cloud 1500 0"));
    UT_ASSERT(sim_command(&W, "cam noise 1"));
    UT_ASSERT(sim_command(&W, "env time 19.0"));
    f = shoot_settled(14);
    UT_ASSERT(f->gain > 2.0f);
    dump("weather_sunset", f->px[CAM_LEFT]);
    UT_ASSERT(sim_command(&W, "env time 19.6"));
    f = shoot_settled(14);
    UT_NEAR(f->gain, CAM_GAIN_MAX, 1e-3);
    dump("weather_dusk", f->px[CAM_LEFT]);
}

/* TE-CAM-006 TE-CAM-007 */
static void t_light_and_noise(void)
{
    const cam_frame_t *f;
    double m, sd, noon_noise, dusk_noise, want;
    long long sq = 0;
    int k;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "env cloud 1500 0"));
    pose(0.0, 0.0, 40.0, 0.0, 0.0, 0.0);
    /* noon: a short exposure at gain 1, the mean on the target */
    f = shoot_settled(10);
    stats(f->px[CAM_LEFT], 0, 0, CAM_W, CAM_H, &m, &sd);
    printf("    noon: exposure %.3f ms, gain %.1f, mean %.1f\n", (double)f->exp_ms, (double)f->gain, m);
    UT_NEAR(m, CAM_AE_TARGET_DN + CAM_BLACK_DN, 10.0);
    UT_NEAR(f->gain, 1.0, 1e-6);
    UT_ASSERT(f->exp_ms < 1.5f && f->exp_ms > 0.1f);
    dump("light_noon", f->px[CAM_LEFT]);
    /* the noise of the still scene: two frames differ by the noise of two frames */
    memcpy(g_keep[CAM_LEFT], f->px[CAM_LEFT], (size_t)NPIX);
    f = shoot();
    want = 0.0;
    for (k = 0; k < NPIX; k++) {
        const int d = (int)f->px[CAM_LEFT][k] - (int)g_keep[CAM_LEFT][k];
        const double s = W.cam.sig[f->px[CAM_LEFT][k] > 4 ? f->px[CAM_LEFT][k] - 4 : 0];
        sq += d * d;
        want += s * s;
    }
    noon_noise = sqrt((double)sq / NPIX / 2.0);
    want = sqrt(want / NPIX + 1.0 / 12.0);
    printf("    noon: noise %.2f grey levels rms (the sensor model gives %.2f)\n", noon_noise, want);
    UT_NEAR(noon_noise, want, 0.2 * want);
    /* sunset: the exposure is at its longest and the gain has come up; the noise with it */
    UT_ASSERT(sim_command(&W, "env time 19.0"));
    f = shoot_settled(14);
    stats(f->px[CAM_LEFT], 0, 0, CAM_W, CAM_H, &m, &sd);
    printf("    sunset (19:00): exposure %.2f ms, gain %.1f, mean %.1f\n", (double)f->exp_ms, (double)f->gain, m);
    UT_NEAR(m, CAM_AE_TARGET_DN + CAM_BLACK_DN, 15.0);
    UT_NEAR(f->exp_ms, CAM_EXP_MAX_MS, 1e-3);
    UT_ASSERT(f->gain > 2.0f);
    memcpy(g_keep[CAM_LEFT], f->px[CAM_LEFT], (size_t)NPIX);
    dump("light_sunset", f->px[CAM_LEFT]);
    f = shoot();
    sq = 0;
    for (k = 0; k < NPIX; k++) {
        const int d = (int)f->px[CAM_LEFT][k] - (int)g_keep[CAM_LEFT][k];
        sq += d * d;
    }
    dusk_noise = sqrt((double)sq / NPIX / 2.0);
    printf("    sunset: noise %.2f grey levels rms\n", dusk_noise);
    UT_ASSERT(dusk_noise > 1.8 * noon_noise);
    /* dusk: full gain is not enough any more, the picture darkens */
    UT_ASSERT(sim_command(&W, "env time 19.6"));
    f = shoot_settled(14);
    stats(f->px[CAM_LEFT], 0, 0, CAM_W, CAM_H, &m, &sd);
    printf("    dusk (19:36): exposure %.2f ms, gain %.1f, mean %.1f\n", (double)f->exp_ms, (double)f->gain, m);
    UT_NEAR(f->gain, CAM_GAIN_MAX, 1e-3);
    UT_ASSERT(m < 0.5 * CAM_AE_TARGET_DN);
    dump("light_dusk", f->px[CAM_LEFT]);
    /* night: nothing but the black level and the read noise */
    UT_ASSERT(sim_command(&W, "env preset night"));
    f = shoot_settled(14);
    stats(f->px[CAM_LEFT], 0, 0, CAM_W, CAM_H, &m, &sd);
    printf("    night: mean %.1f, standard deviation %.1f\n", m, sd);
    UT_NEAR(m, CAM_BLACK_DN, 1.5);
    dump("light_night", f->px[CAM_LEFT]);
}

/* TE-CAM-007 */
static void t_same_run_same_pictures(void)
{
    const cam_frame_t *f;
    int run, k;
    for (run = 0; run < 2; run++) {
        world_init(&W, "");
        UT_ASSERT(sim_command(&W, "obs add cyl n=250 e=-20 r=10 height=70"));
        UT_ASSERT(sim_command(&W, "env rain 0.5"));
        pose(0.0, 0.0, 30.0, -3.0, 4.0, 0.0);
        f = shoot_settled(3);
        if (run == 0) {
            memcpy(g_keep[CAM_LEFT], f->px[CAM_LEFT], (size_t)NPIX);
            memcpy(g_keep[CAM_RIGHT], f->px[CAM_RIGHT], (size_t)NPIX);
        } else {
            UT_ASSERT(memcmp(g_keep[CAM_LEFT], f->px[CAM_LEFT], (size_t)NPIX) == 0);
            UT_ASSERT(memcmp(g_keep[CAM_RIGHT], f->px[CAM_RIGHT], (size_t)NPIX) == 0);
        }
    }
    /* without noise a still scene gives the same picture frame after frame (the exposure settled) */
    UT_ASSERT(sim_command(&W, "env rain 0"));
    UT_ASSERT(sim_command(&W, "cam noise 0"));
    f = shoot_settled(30);
    memcpy(g_keep[CAM_LEFT], f->px[CAM_LEFT], (size_t)NPIX);
    f = shoot();
    for (k = 0; k < NPIX; k++) UT_ASSERT(abs((int)f->px[CAM_LEFT][k] - (int)g_keep[CAM_LEFT][k]) <= 1);
}

/* TE-CAM-011 */
static void t_sun_glare(void)
{
    const cam_frame_t *f;
    double m_to, m_away, sd, sx, sy;
    float exp_to;
    int k, white = 0;
    clear_day();
    /* 18:36: the sun 5 deg up in the west-north-west (bearing 287 deg) */
    UT_ASSERT(sim_command(&W, "env time 18.6"));
    pose(0.0, 0.0, 40.0, 0.0, 0.0, 286.7);
    f = shoot_settled(12);
    exp_to = f->exp_ms * f->gain;
    UT_ASSERT(W.cam.scene.sun_el > 3.0 * D2R && W.cam.scene.sun_el < 8.0 * D2R);
    UT_ASSERT(project(f, CAM_LEFT, 1.0e6 * W.cam.scene.sun[AX_X], 1.0e6 * W.cam.scene.sun[AX_Y], -1.0e6 * W.cam.scene.sun[AX_Z], &sx, &sy));
    UT_ASSERT(sx > 200.0 && sx < 280.0 && sy > 20.0 && sy < 130.0);
    UT_EQ(f->px[CAM_LEFT][(int)sy * CAM_W + (int)sx], 255);
    for (k = 0; k < NPIX; k++) white += (f->px[CAM_LEFT][k] == 255u) ? 1 : 0;
    UT_ASSERT(white > 30);
    stats(f->px[CAM_LEFT], 0, 200, CAM_W, CAM_H, &m_to, &sd);
    dump("glare_into_sun", f->px[CAM_LEFT]);
    /* turned away from it: no white, and the exposure is longer */
    pose(0.0, 0.0, 40.0, 0.0, 0.0, 106.7);
    f = shoot_settled(12);
    white = 0;
    for (k = 0; k < NPIX; k++) white += (f->px[CAM_LEFT][k] == 255u) ? 1 : 0;
    UT_EQ(white, 0);
    UT_ASSERT(f->exp_ms * f->gain > 1.05f * exp_to);
    stats(f->px[CAM_LEFT], 0, 200, CAM_W, CAM_H, &m_away, &sd);
    printf("    low sun: exposure x gain %.2f ms into it, %.2f ms away from it\n", (double)exp_to, (double)(f->exp_ms * f->gain));
    dump("glare_away", f->px[CAM_LEFT]);
    /* behind a wall the sun does not reach the lens */
    UT_ASSERT(sim_command(&W, "obs add wall n1=30 e1=-300 n2=150 e2=-300 thick=3 height=200"));
    pose(0.0, 0.0, 40.0, 0.0, 0.0, 286.7);
    f = shoot_settled(12);
    white = 0;
    for (k = 0; k < NPIX; k++) white += (f->px[CAM_LEFT][k] == 255u) ? 1 : 0;
    UT_EQ(white, 0);
}

/* ---- The camera as a unit --------------------------------------------------------------------- */

/* TE-CAM-008 */
static void t_frame_timing(void)
{
    uint32_t seq = 0u, frames = 0u, unit = 0u;
    uint64_t step;
    world_init(&W, "");
    UT_ASSERT(!W.cam.on);
    for (step = 0u; step < 400u; step++) world_step(&W);
    UT_EQ(sim_camera_frame(&W)->seq, 0); /* off: no frame */
    UT_ASSERT(sim_command(&W, "cam on"));
    UT_ASSERT(has_event("Cameras on"));
    for (step = 0u; step < 2u * WORLD_STEPS_PER_S + CAM_LATENCY_STEPS; step++) {
        const cam_frame_t *f;
        world_step(&W);
        f = sim_camera_frame(&W);
        if (W.cam.busy) {
            UT_ASSERT(W.cam.unit <= unit + 1u || W.cam.unit == 0u); /* one piece of work a step */
            unit = W.cam.unit;
        } else {
            unit = 0u;
        }
        if (f->seq != seq) {
            /* delivered CAM_LATENCY_STEPS after an exposure on a multiple of CAM_PERIOD_STEPS */
            UT_EQ(f->seq, seq + 1u);
            UT_EQ(f->t_us % ((uint64_t)CAM_PERIOD_STEPS * WORLD_STEP_US), 0);
            UT_EQ(W.us - f->t_us, (uint64_t)CAM_LATENCY_STEPS * WORLD_STEP_US);
            UT_ASSERT(f->valid[CAM_LEFT] && f->valid[CAM_RIGHT]);
            seq = f->seq;
            frames++;
        }
    }
    UT_EQ(frames, 2u * WORLD_STEPS_PER_S / CAM_PERIOD_STEPS);
    UT_ASSERT(CAM_LATENCY_STEPS < CAM_PERIOD_STEPS);
    printf("    %u frames in 2 s; a frame took %.1f ms of processor time, its longest piece %.2f ms\n", (unsigned)frames, W.cam.frame_ms,
           W.cam.slice_ms);
    /* a new start: the counter starts again; off: no more frames */
    world_reset(&W, HELI_RESET_HOVER);
    UT_EQ(sim_camera_frame(&W)->seq, 0);
    UT_ASSERT(W.cam.on);
    UT_ASSERT(sim_command(&W, "cam off"));
    for (step = 0u; step < 400u; step++) world_step(&W);
    UT_EQ(sim_camera_frame(&W)->seq, 0);
}

/* TE-CAM-009 */
static void t_failures(void)
{
    const cam_frame_t *f;
    double cx0, cy0, cx1, cy1, m, sd, sd0;
    int k, same = 0;
    clear_day();
    UT_ASSERT(sim_command(&W, "obs add block n=300 e=0 len=30 wid=30 height=100"));
    pose(0.0, 0.0, 40.0, 0.0, 0.0, 0.0);
    f = shoot_settled(8);
    centre_id(CAM_RIGHT, 0, &cx0, &cy0);
    stats(f->px[CAM_LEFT], 0, 0, CAM_W, CAM_H, &m, &sd0);
    memcpy(g_keep[CAM_LEFT], f->px[CAM_LEFT], (size_t)NPIX);
    /* fail: no picture from that camera */
    UT_ASSERT(sim_command(&W, "cam fault right fail"));
    f = shoot();
    UT_ASSERT(f->valid[CAM_LEFT] && !f->valid[CAM_RIGHT]);
    for (k = 0; k < NPIX; k++) UT_EQ(f->px[CAM_RIGHT][k], 0);
    UT_ASSERT(has_event("Camera right: fail"));
    /* freeze: the same picture again while the aircraft moves and the counter runs */
    UT_ASSERT(sim_command(&W, "cam fault right none"));
    f = shoot();
    memcpy(g_keep[CAM_RIGHT], f->px[CAM_RIGHT], (size_t)NPIX);
    UT_ASSERT(sim_command(&W, "cam fault right freeze"));
    pose(60.0, 10.0, 45.0, 0.0, 0.0, 5.0);
    k = (int)f->seq;
    f = shoot();
    UT_EQ(f->seq, k + 1);
    UT_ASSERT(f->valid[CAM_RIGHT]);
    UT_ASSERT(memcmp(f->px[CAM_RIGHT], g_keep[CAM_RIGHT], (size_t)NPIX) == 0);
    UT_ASSERT(memcmp(f->px[CAM_LEFT], g_keep[CAM_LEFT], (size_t)NPIX) != 0);
    /* shift: the right camera turned 0.5 deg about its x and y axes: the block moves 4.4 px */
    UT_ASSERT(sim_command(&W, "cam fault right shift"));
    pose(0.0, 0.0, 40.0, 0.0, 0.0, 0.0);
    f = shoot();
    centre_id(CAM_RIGHT, 0, &cx1, &cy1);
    printf("    shift: the block moved %.2f px sideways and %.2f px down in the right picture\n", cx1 - cx0, cy1 - cy0);
    UT_NEAR(cx1 - cx0, -CAM_F_PX * CAM_SHIFT_DEG * D2R, 0.7);
    UT_NEAR(cy1 - cy0, CAM_F_PX * CAM_SHIFT_DEG * D2R, 2.0);
    /* blind: the left camera flooded with stray light: next to no contrast left */
    UT_ASSERT(sim_command(&W, "fault clear"));
    UT_EQ(W.cam.fault[CAM_RIGHT], CAM_FAULT_NONE);
    UT_ASSERT(sim_command(&W, "cam fault left blind"));
    f = shoot_settled(12);
    stats(f->px[CAM_LEFT], 0, 0, CAM_W, CAM_H, &m, &sd);
    printf("    blind: standard deviation %.2f grey levels (%.1f healthy), mean %.0f\n", sd, sd0, m);
    UT_ASSERT(sd < 0.15 * sd0);
    dump("fault_blind", f->px[CAM_LEFT]);
    for (k = 0; k < NPIX; k++) same += (f->px[CAM_LEFT][k] == f->px[CAM_LEFT][0]) ? 1 : 0;
    UT_ASSERT(same > NPIX / 4);
    UT_ASSERT(sim_command(&W, "cam fault both none"));
    UT_EQ(W.cam.fault[CAM_LEFT], CAM_FAULT_NONE);
}

/* TE-CAM-010 TE-CAM-014 */
static void t_commands_status_and_stream(void)
{
    static char js[CAM_JSON_MAX];
    static uint8_t msg[CAM_STREAM_HEAD + NPIX];
    char t[64];
    const cam_frame_t *f;
    size_t n;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "cam on"));
    UT_ASSERT(W.cam.on);
    UT_ASSERT(sim_command(&W, "cam off"));
    UT_ASSERT(!W.cam.on);
    UT_ASSERT(!sim_command(&W, "cam"));
    UT_ASSERT(!sim_command(&W, "cam up"));
    UT_ASSERT(!sim_command(&W, "cam on now"));
    UT_ASSERT(!sim_command(&W, "cam fault left"));
    UT_ASSERT(!sim_command(&W, "cam fault middle fail"));
    UT_ASSERT(!sim_command(&W, "cam fault left melted"));
    UT_ASSERT(!sim_command(&W, "cam noise"));
    UT_ASSERT(!sim_command(&W, "cam noise -1"));
    UT_ASSERT(!sim_command(&W, "cam noise 11"));
    UT_ASSERT(!sim_command(&W, "cam noise loud"));
    UT_EQ(W.cam.fault[CAM_LEFT], CAM_FAULT_NONE);
    UT_NEAR(W.cam.noise, 1.0, 1e-12);
    UT_ASSERT(sim_command(&W, "cam noise 2.5"));
    UT_NEAR(W.cam.noise, 2.5, 1e-12);
    UT_ASSERT(sim_command(&W, "cam fault both blind"));
    UT_EQ(W.cam.fault[CAM_LEFT], CAM_FAULT_BLIND);
    UT_EQ(W.cam.fault[CAM_RIGHT], CAM_FAULT_BLIND);
    UT_ASSERT(sim_command(&W, "cam fault left freeze"));
    UT_ASSERT(sim_camera_fault_text(&W, CAM_LEFT, t, sizeof(t)));
    UT_ASSERT(strcmp(t, "cam left freeze") == 0);
    UT_ASSERT(sim_camera_fault_text(&W, CAM_RIGHT, t, sizeof(t)));
    UT_ASSERT(!sim_camera_fault_text(&W, CAM_EYES, t, sizeof(t)));
    UT_ASSERT(sim_command(&W, "fault clear"));
    UT_ASSERT(!sim_camera_fault_text(&W, CAM_LEFT, t, sizeof(t)));
    /* status */
    UT_ASSERT(sim_command(&W, "cam on"));
    UT_ASSERT(sim_command(&W, "cam fault right fail"));
    pose(0.0, 0.0, 30.0, 0.0, 0.0, 0.0);
    f = shoot();
    n = sim_camera_json(&W, js, sizeof(js));
    UT_ASSERT(n > 0u && n < sizeof(js));
    UT_ASSERT(strstr(js, "\"on\":true") != NULL);
    UT_ASSERT(strstr(js, "\"w\":480,\"h\":270,\"hz\":10.00,\"latency_ms\":60.0,\"baseline_m\":2.00") != NULL);
    UT_ASSERT(strstr(js, "\"seq\":1,") != NULL);
    UT_ASSERT(strstr(js, "\"valid\":[true,false]") != NULL);
    UT_ASSERT(strstr(js, "\"fault\":[\"none\",\"fail\"]") != NULL);
    UT_ASSERT(js[0] == '{' && js[n - 1u] == '}');
    UT_EQ(sim_camera_json(&W, js, 8u), 2u); /* too small: an empty object */
    /* the picture message of the ground station's camera window */
    UT_EQ(cam_stream_pack(&W, f, CAM_LEFT, msg, sizeof(msg) - 1u), 0u);
    UT_EQ(cam_stream_pack(&W, f, CAM_EYES, msg, sizeof(msg)), 0u);
    n = cam_stream_pack(&W, f, CAM_LEFT, msg, sizeof(msg));
    UT_EQ(n, (size_t)CAM_STREAM_HEAD + NPIX);
    UT_ASSERT(memcmp(msg, "AZCM", 4u) == 0);
    UT_EQ(msg[4], CAM_STREAM_VERSION);
    UT_EQ(msg[5], CAM_LEFT);
    UT_EQ(msg[6], CAM_STREAM_F_VALID | CAM_STREAM_F_ON);
    UT_EQ(msg[7], CAM_FAULT_NONE);
    UT_EQ(msg[8] | (msg[9] << 8) | (msg[10] << 16) | ((uint32_t)msg[11] << 24), f->seq);
    UT_EQ(msg[16] | (msg[17] << 8), CAM_W);
    UT_EQ(msg[18] | (msg[19] << 8), CAM_H);
    UT_NEAR((msg[20] | (msg[21] << 8) | (msg[22] << 16) | ((uint32_t)msg[23] << 24)) / 1000.0, f->exp_ms, 0.002);
    UT_NEAR((msg[24] | (msg[25] << 8)) / 100.0, f->gain, 0.011);
    UT_EQ(msg[26], (uint8_t)f->mean[CAM_LEFT]);
    UT_ASSERT(memcmp(msg + CAM_STREAM_HEAD, f->px[CAM_LEFT], (size_t)NPIX) == 0);
    n = cam_stream_pack(&W, f, CAM_RIGHT, msg, sizeof(msg));
    UT_EQ(msg[5], CAM_RIGHT);
    UT_EQ(msg[6], CAM_STREAM_F_ON);
    UT_EQ(msg[7], CAM_FAULT_FAIL);
    /* nobody watches without a connection */
    UT_ASSERT(!cam_stream_watch(0, "on"));
    UT_ASSERT(cam_stream_watch(0, "off"));
    UT_ASSERT(!cam_stream_watch(0, "maybe"));
    UT_EQ(cam_stream_watchers(), 0);
    cam_stream_poll(&W);
}

/* TE-CAM-013 */
static void t_time_of_a_frame(void)
{
    double open = 1e9, piece = 1e9, wall = 1e9, hills = 1e9;
    enum { N = 41 };
    static float h[N * N];
    int k, i, j;
    world_init(&W, "");
    pose(0.0, 0.0, 40.0, 3.0, -4.0, 0.0);
    for (k = 0; k < 25; k++) {
        pose(4.0 * k, 0.0, 40.0, 3.0, -4.0, 0.0);
        sim_camera_capture(&W, NULL, NULL);
        open = fmin(open, W.cam.frame_ms);
        piece = fmin(piece, W.cam.slice_ms);
    }
    /* the worst picture: 40 m from a wall that fills it, between two more */
    UT_ASSERT(sim_command(&W, "obs add wall n1=140 e1=-400 n2=140 e2=400 thick=5 height=300"));
    UT_ASSERT(sim_command(&W, "obs add channel n1=-200 e1=0 n2=130 e2=0 gap=60 height=200 roof=1"));
    for (k = 0; k < 15; k++) {
        sim_camera_capture(&W, NULL, NULL);
        wall = fmin(wall, W.cam.frame_ms);
    }
    /* over terrain */
    UT_ASSERT(sim_command(&W, "obs clear"));
    for (j = 0; j < N; j++) {
        for (i = 0; i < N; i++) h[j * N + i] = (float)(60.0 * sin(0.37 * i) * cos(0.23 * j) + 3.0 * i);
    }
    UT_ASSERT(terrain_set(&W.terrain, N, N, 500.0, -10000.0, -10000.0, h));
    for (k = 0; k < 15; k++) {
        pose(40.0 * k, 0.0, 400.0, 3.0, -4.0, 0.0);
        sim_camera_capture(&W, NULL, NULL);
        hills = fmin(hills, W.cam.frame_ms);
    }
    terrain_free(&W.terrain);
    printf("    processor time of one stereo frame: open flat ground %.1f ms (longest piece of work %.2f ms), in a roofed channel "
           "facing a wall %.1f ms, over terrain %.1f ms\n", open, piece, wall, hills);
    /* far above the measured times: this computer may be busy with other work */
    UT_ASSERT(open < 60.0);
    UT_ASSERT(wall < 120.0);
    UT_ASSERT(hills < 80.0);
}

/* ---- Hidden obstacles -------------------------------------------------------------------------- */

/* TE-OBS-016 TE-CAM-012 */
static void t_hidden_obstacles(void)
{
    static char js[OBS_JSON_MAX];
    static hal_obstacles_t up;
    const cam_frame_t *f;
    FILE *fp;
    char line[256];
    int hidden_lines = 0;
    world_init(&W, "");
    (void)remove(TMP_DIR "/hid.obs");
    (void)RMDIR(TMP_DIR);
    sim_obstacles_set_dir(&W.obs, TMP_DIR);
    UT_ASSERT(sim_command(&W, "obs add block n=500 e=0 len=40 wid=40 height=80"));
    UT_ASSERT(sim_command(&W, "obs add block n=300 e=10 len=30 wid=30 height=70 hidden=1"));
    UT_ASSERT(sim_command(&W, "obs add cyl n=700 e=-60 r=10 height=50 hidden=0"));
    UT_ASSERT(sim_command(&W, "obs add channel n1=900 e1=-100 n2=900 e2=100 gap=60 height=90 roof=1 hidden=1"));
    UT_ASSERT(!sim_command(&W, "obs add block n=100 e=0 len=10 wid=10 hidden=2"));
    UT_ASSERT(!sim_command(&W, "obs add block n=100 e=0 len=10 wid=10 hidden=yes"));
    UT_EQ(W.obs.n, 6);
    UT_ASSERT(!W.obs.o[0].hidden && W.obs.o[1].hidden && !W.obs.o[2].hidden);
    UT_ASSERT(W.obs.o[3].hidden && W.obs.o[4].hidden && W.obs.o[5].hidden); /* the channel's walls and roof */
    UT_ASSERT(W.obs.ch[0].hidden);
    UT_ASSERT(has_event("hidden"));
    /* the upload carries the two that are not hidden, in order */
    sim_obstacles_upload(&W, &up, 7u, W.geo_elev);
    UT_EQ(up.n, 2);
    UT_EQ(W.obs.n_up, 2);
    UT_EQ(W.obs.up_id[0], 1);
    UT_EQ(W.obs.up_id[1], 3);
    UT_NEAR(up.obst[0].n, 500.0, 0.01);
    UT_NEAR(up.obst[1].n, 700.0, 0.01);
    UT_EQ(up.crc, obst_icd_crc(&up));
    /* the status tells the editor which are hidden */
    UT_ASSERT(sim_obstacles_json(&W, js, sizeof(js)) > 0u);
    UT_ASSERT(strstr(js, "\"id\":1,\"shape\":\"block\"") != NULL);
    UT_ASSERT(strstr(js, "\"gnd\":0.00,\"hid\":false}") != NULL);
    UT_ASSERT(strstr(js, "\"gnd\":0.00,\"hid\":true}") != NULL);
    /* the cameras see them all the same: the hidden block is in the picture, in front of the other */
    UT_ASSERT(sim_command(&W, "env cloud 1500 0"));
    pose(0.0, 0.0, 40.0, 0.0, 0.0, 0.0);
    f = shoot();
    UT_ASSERT(f->valid[CAM_LEFT]);
    UT_ASSERT(count_id(CAM_LEFT, 1) > 500);
    UT_ASSERT(count_id(CAM_RIGHT, 1) > 500);
    UT_ASSERT(count_id(CAM_LEFT, 4) > 500); /* the channel's near wall, either side of the blocks */
    UT_EQ(count_id(CAM_LEFT, 3), 0);        /* its far wall is behind the near one */
    dump_pair("hidden_block", f);
    /* and the aircraft can hit them: the collision model does not ask */
    pose(300.0, 10.0, 30.0, 0.0, 0.0, 0.0);
    UT_ASSERT(sim_obstacles_clearance(&W, &W.obs.o[1], NULL) <= 0.0);
    /* a saved set keeps the flag */
    UT_ASSERT(sim_command(&W, "obs save hid"));
    fp = fopen(TMP_DIR "/hid.obs", "r");
    UT_ASSERT(fp != NULL);
    while (fp != NULL && fgets(line, sizeof(line), fp) != NULL) {
        if (line[0] == '#') continue;
        if (strstr(line, " hidden=1") != NULL) hidden_lines++;
        UT_ASSERT(strstr(line, "hidden=0") == NULL);
    }
    if (fp != NULL) fclose(fp);
    UT_EQ(hidden_lines, 2); /* the block and the channel */
    UT_ASSERT(sim_command(&W, "obs clear"));
    UT_ASSERT(sim_command(&W, "obs load hid"));
    UT_EQ(W.obs.n, 6);
    UT_ASSERT(!W.obs.o[0].hidden && W.obs.o[1].hidden && !W.obs.o[2].hidden && W.obs.o[3].hidden);
    /* shown and hidden again with obs move */
    UT_ASSERT(sim_command(&W, "obs move 2 hidden=0"));
    UT_ASSERT(!W.obs.o[1].hidden);
    UT_ASSERT(sim_command(&W, "obs move g1 hidden=0"));
    UT_ASSERT(!W.obs.ch[0].hidden);
    sim_obstacles_upload(&W, &up, 8u, W.geo_elev);
    UT_EQ(up.n, 6);
    UT_ASSERT(sim_command(&W, "obs move 1 hidden=1"));
    UT_ASSERT(!sim_command(&W, "obs move 1 hidden=3"));
    sim_obstacles_upload(&W, &up, 9u, W.geo_elev);
    UT_EQ(up.n, 5);
    UT_EQ(W.obs.up_id[0], 2);
    (void)remove(TMP_DIR "/hid.obs");
    (void)RMDIR(TMP_DIR);
}

void suite_camera(void)
{
    static const ut_case_t cases[] = {
        { "camera: lens model and flat ground", t_lens_and_ground },
        { "camera: an obstacle's outline to a tenth of a pixel", t_obstacle_outline },
        { "camera: the same point in both pictures", t_same_point_both_cameras },
        { "camera: terrain", t_terrain },
        { "camera: fog, rain and cloud", t_weather },
        { "camera: light from noon to night, exposure and noise", t_light_and_noise },
        { "camera: the same run gives the same pictures", t_same_run_same_pictures },
        { "camera: sun glare", t_sun_glare },
        { "camera: frame rate and latency", t_frame_timing },
        { "camera: failed, frozen, shifted and blinded", t_failures },
        { "camera: commands, status and picture message", t_commands_status_and_stream },
        { "camera: time of a frame", t_time_of_a_frame },
        { "obstacles: hidden from the flight computers, seen by the cameras", t_hidden_obstacles },
    };
    (void)ut_run("Forward cameras and hidden obstacles (simulator)", cases, UT_COUNT(cases));
}
