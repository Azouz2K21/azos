/**
 * @file cam_render.c
 * @brief Software renderer of the forward stereo cameras (camera.h): the terrain, the obstacles,
 *        the sky and the weather as the lens of each camera sees them. The method and its
 *        reasons are in docs/design/camera.md; the test-equipment requirements are TE-CAM-*.
 *
 * One ray per pixel, through the lens model (the ray table holds the undistorted direction of
 * every pixel, so distortion costs nothing per frame). The ground is a plane, or with a terrain
 * grid a map of the distance to the terrain drawn column by column on a level picture and read
 * back per pixel. Obstacles are met exactly (a box or a cylinder between two heights); on each
 * row an obstacle covers one stretch of pixels, whose two ends are found to 1/64 pixel, so that
 * its edges are in the same place for both cameras. Surfaces carry a fractal texture fixed to
 * the world and filtered to the size a pixel covers, the same for both cameras.
 */
#include "camera.h"

#include <math.h>
#include <string.h>

#include "noise.h"
#include "phys_params.h"
#include "world.h"

#define CAM_N_OF(a) (sizeof(a) / sizeof((a)[0]))

/** Faces of an obstacle. */
enum { FACE_TOP = 0, FACE_BOTTOM, FACE_END_FWD, FACE_END_AFT, FACE_SIDE_R, FACE_SIDE_L, FACE_ROUND };
/** The nearest and the next obstacle surface of a pixel. */
enum { LAY_FRONT = 0, LAY_BACK };
/** Sides of a rectangle of the picture: first and last column, first and last row. */
enum { CAM_BOX_X0 = 0, CAM_BOX_X1, CAM_BOX_Y0, CAM_BOX_Y1, CAM_BOX_SIDES };

/** Ray of one pixel through the lens, in camera axes (x right, y down, z forward = 1). */
typedef struct {
    float x, y;   /**< Tangents of the undistorted ray. */
    float len;    /**< Length of (x, y, 1). */
    float vig;    /**< Vignetting: share of the light that reaches the pixel. */
} cam_ray_t;

static cam_ray_t g_ray[CAM_EYES][CAM_W * CAM_H]; /**< Ray of every pixel of each camera. */
static cam_lens_t g_ray_lens[CAM_EYES];          /**< Lens each table was made for. */
static bool g_ray_ok[CAM_EYES];                  /**< The table is made. */
static float g_tex[CAM_TEX_TEXELS];              /**< Fractal texture and its coarser levels. */
static int g_tex_at[CAM_TEX_LEVELS];             /**< Where each level starts in g_tex. */
static float g_fog[CAM_FOG_LUT + CAM_LUT_GUARD]; /**< exp(-x) for x = 0 .. CAM_FOG_X_MAX. */
static float g_panel[CAM_PANEL_LUT];             /**< Brightness of the concrete panels, -1 .. 1. */
static bool g_tables;                            /**< The texture and the tables are made. */

/* ---- Tables ----------------------------------------------------------------------------------- */

/** TE-CAM-L01: uniform01 shall return a number in 0 .. 1 made from three integers, the same on
    every computer. */
static double uniform01(uint64_t a, uint64_t b, uint64_t c)
{
    return (double)(nz_mix(nz_mix(a, b), c) >> SIM_XS64_DROP) * (1.0 / SIM_XS64_SCALE);
}

/** TE-CAM-L02: lattice shall return the value in -1 .. 1 of a lattice point of a texture octave,
    the lattice wrapping after cells points. */
static double lattice(int ix, int iy, int cells, int octave)
{
    return SIM_U11_SPAN * uniform01((uint64_t)CAM_TEX_SEED + (uint64_t)octave, (uint64_t)(ix % cells), (uint64_t)(iy % cells)) - 1.0;
}

/** TE-CAM-L03: tables shall make, once, the fractal texture (CAM_TEX_OCTAVES octaves of value
    noise, zero mean, unit rms, wrapping) with its coarser levels (each the mean of 2 x 2 texels),
    the table of exp(-x) and the panel brightness table. */
static void tables(void)
{
    const int size = CAM_TEX_SIZE;
    double sum = 0.0, sq = 0.0, mean, rms;
    int x, y, k, lv;
    if (g_tables) return;
    for (y = 0; y < size; y++) {
        for (x = 0; x < size; x++) {
            double v = 0.0, amp = 1.0;
            int cells = CAM_TEX_CELLS0;
            for (k = 0; k < CAM_TEX_OCTAVES; k++) {
                double gx = (double)x * cells / size, gy = (double)y * cells / size;
                int ix = (int)gx, iy = (int)gy;
                double fx = gx - ix, fy = gy - iy, a, b;
                fx = fx * fx * (CAM_HERMITE_3 - CAM_TWO * fx); /* 3 t^2 - 2 t^3 */
                fy = fy * fy * (CAM_HERMITE_3 - CAM_TWO * fy);
                a = lattice(ix, iy, cells, k);
                a += (lattice(ix + 1, iy, cells, k) - a) * fx;
                b = lattice(ix, iy + 1, cells, k);
                b += (lattice(ix + 1, iy + 1, cells, k) - b) * fx;
                v += amp * (a + (b - a) * fy);
                amp *= CAM_TEX_PERSIST;
                cells *= CAM_TEX_LACUNARITY;
            }
            g_tex[y * size + x] = (float)v;
            sum += v;
            sq += v * v;
        }
    }
    mean = sum / (double)(size * size);
    rms = sqrt(sq / (double)(size * size) - mean * mean);
    for (k = 0; k < size * size; k++) g_tex[k] = (float)(((double)g_tex[k] - mean) / rms);
    g_tex_at[0] = 0;
    for (lv = 1; lv < CAM_TEX_LEVELS; lv++) {
        int ps = size >> (lv - 1), s = size >> lv;
        const float *src = g_tex + g_tex_at[lv - 1];
        float *dst;
        g_tex_at[lv] = g_tex_at[lv - 1] + ps * ps;
        dst = g_tex + g_tex_at[lv];
        for (y = 0; y < s; y++) {
            for (x = 0; x < s; x++) {
                const float *p = src + (y + y) * ps + (x + x);
                dst[y * s + x] = (float)CAM_QUARTER * (p[0] + p[1] + p[ps] + p[ps + 1]);
            }
        }
    }
    for (k = 0; k < (int)CAM_N_OF(g_fog); k++) g_fog[k] = (float)exp(-(double)k * CAM_FOG_X_MAX / CAM_FOG_LUT);
    for (k = 0; k < (int)CAM_PANEL_LUT; k++) g_panel[k] = (float)(SIM_U11_SPAN * uniform01(CAM_TEX_SEED, CAM_PANEL_LUT, (uint64_t)k) - 1.0);
    g_tables = true;
}

/** TE-CAM-L04: fog shall return the share of the light that crosses x extinction lengths,
    exp(-x), 0 beyond CAM_FOG_X_MAX (also for a length too large to count, such as a ray along
    the horizon under a cloud layer). */
static inline float fog(float x)
{
    float f = x * (float)(CAM_FOG_LUT / CAM_FOG_X_MAX);
    int i;
    if (!(f < (float)CAM_FOG_LUT)) return 0.0f;
    i = (int)f;
    return g_fog[i] + (g_fog[i + 1] - g_fog[i]) * (f - (float)i);
}

/** TE-CAM-L05: tex_level shall return one level of the texture at (u, v) texels of that level,
    bilinear between texel centres, wrapping. */
static inline float tex_level(int lv, float u, float v)
{
    const int size = CAM_TEX_SIZE >> lv, mask = size - 1;
    const float *t = g_tex + g_tex_at[lv];
    const float fu = u - (float)CAM_HALF, fv = v - (float)CAM_HALF;
    int iu = (int)fu, iv = (int)fv;
    float a, b, top, bot;
    const float *r0, *r1;
    int u0, u1;
    if (fu < (float)iu) iu--; /* floor */
    if (fv < (float)iv) iv--;
    a = fu - (float)iu;
    b = fv - (float)iv;
    r0 = t + (iv & mask) * size;
    r1 = t + ((iv + 1) & mask) * size;
    u0 = iu & mask;
    u1 = (iu + 1) & mask;
    top = r0[u0] + (r0[u1] - r0[u0]) * a;
    bot = r1[u0] + (r1[u1] - r1[u0]) * a;
    return top + (bot - top) * b;
}

/** TE-CAM-L06: tex shall return the fractal texture at (p, q) metres as a pixel that covers fp
    metres sees it: the two levels whose texels are nearest fp, blended in proportion; the finest
    level alone when fp is below a texel of 1 / inv_texel metres; fading to 0 (the mean) over one
    octave beyond the coarsest. */
static float tex(float p, float q, float fp, float inv_texel)
{
    float s = fp * inv_texel, sc = inv_texel, w;
    int lv = 0;
    if (s <= 1.0f) return tex_level(0, p * sc, q * sc);
    while (s >= (float)CAM_TWO && lv < CAM_TEX_LEVELS - 1) {
        s *= (float)CAM_HALF;
        sc *= (float)CAM_HALF;
        lv++;
    }
    if (lv == CAM_TEX_LEVELS - 1) {
        w = (float)CAM_TWO - s;
        return (w > 0.0f) ? w * tex_level(lv, p * sc, q * sc) : 0.0f;
    }
    w = s - 1.0f;
    return tex_level(lv, p * sc, q * sc) * (1.0f - w) + tex_level(lv + 1, p * sc * (float)CAM_HALF, q * sc * (float)CAM_HALF) * w;
}

/** TE-CAM-L07: ray_table shall hold for every pixel of a camera the undistorted ray through the
    lens (the Brown-Conrady model inverted by CAM_UNDIST_ITER fixed-point steps), its length and
    the vignetting 1 / (1 + CAM_VIGNETTE r^2)^2, and make the table again only for another lens. */
static void ray_table(int eye, const cam_lens_t *L)
{
    cam_ray_t *r = g_ray[eye];
    int x, y, k;
    if (g_ray_ok[eye] && memcmp(&g_ray_lens[eye], L, sizeof(*L)) == 0) return;
    for (y = 0; y < CAM_H; y++) {
        for (x = 0; x < CAM_W; x++, r++) {
            double xd = ((double)x - L->cx) / L->fx, yd = ((double)y - L->cy) / L->fy;
            double xu = xd, yu = yd, r2 = 0.0, v;
            for (k = 0; k < CAM_UNDIST_ITER; k++) {
                double rad, tx, ty;
                r2 = xu * xu + yu * yu;
                rad = 1.0 + L->k1 * r2 + L->k2 * r2 * r2;
                tx = CAM_TWO * L->p1 * xu * yu + L->p2 * (r2 + CAM_TWO * xu * xu);
                ty = L->p1 * (r2 + CAM_TWO * yu * yu) + CAM_TWO * L->p2 * xu * yu;
                xu = (xd - tx) / rad;
                yu = (yd - ty) / rad;
            }
            r2 = xu * xu + yu * yu;
            v = 1.0 / (1.0 + CAM_VIGNETTE * r2);
            r->x = (float)xu;
            r->y = (float)yu;
            r->len = (float)sqrt(r2 + 1.0);
            r->vig = (float)(v * v);
        }
    }
    g_ray_lens[eye] = *L;
    g_ray_ok[eye] = true;
}

/* ---- Lens and scene --------------------------------------------------------------------------- */

/** TE-CAM-L08: sim_camera_lens shall give the lens and mounting of a camera as built: the values
    of params/sim_camera.ini, the left camera CAM_BASELINE_M / 2 to the left of the centre line. */
void sim_camera_lens(int eye, cam_lens_t *L)
{
    static const double fx[CAM_EYES] = CAM_LENS_FX, fy[CAM_EYES] = CAM_LENS_FY, cx[CAM_EYES] = CAM_LENS_CX;
    static const double cy[CAM_EYES] = CAM_LENS_CY, k1[CAM_EYES] = CAM_LENS_K1, k2[CAM_EYES] = CAM_LENS_K2;
    static const double p1[CAM_EYES] = CAM_LENS_P1, p2[CAM_EYES] = CAM_LENS_P2, rx[CAM_EYES] = CAM_MOUNT_RX_DEG;
    static const double ry[CAM_EYES] = CAM_MOUNT_RY_DEG, rz[CAM_EYES] = CAM_MOUNT_RZ_DEG;
    const int e = (eye == CAM_RIGHT) ? CAM_RIGHT : CAM_LEFT;
    memset(L, 0, sizeof(*L));
    L->fx = fx[e];
    L->fy = fy[e];
    L->cx = cx[e];
    L->cy = cy[e];
    L->k1 = k1[e];
    L->k2 = k2[e];
    L->p1 = p1[e];
    L->p2 = p2[e];
    L->pos[AX_X] = CAM_POS_X_M;
    L->pos[AX_Y] = ((e == CAM_RIGHT) ? CAM_HALF : -CAM_HALF) * CAM_BASELINE_M;
    L->pos[AX_Z] = CAM_POS_Z_M;
    L->rot[AX_X] = rx[e] * PHYS_D2R;
    L->rot[AX_Y] = ry[e] * PHYS_D2R;
    L->rot[AX_Z] = rz[e] * PHYS_D2R;
}

/** TE-CAM-L09: cam_lens_project shall return the pixel where a lens shows a point given in camera
    axes (Brown-Conrady: radial k1, k2, tangential p1, p2), and false for a point nearer than
    CAM_NEAR_M in front of the lens or behind it. */
bool cam_lens_project(const cam_lens_t *L, const double pc[AX_N], double *px, double *py)
{
    double x, y, r2, rad;
    if (pc[AX_Z] < CAM_NEAR_M) return false;
    x = pc[AX_X] / pc[AX_Z];
    y = pc[AX_Y] / pc[AX_Z];
    r2 = x * x + y * y;
    rad = 1.0 + L->k1 * r2 + L->k2 * r2 * r2;
    *px = L->fx * (x * rad + CAM_TWO * L->p1 * x * y + L->p2 * (r2 + CAM_TWO * x * x)) + L->cx;
    *py = L->fy * (y * rad + L->p1 * (r2 + CAM_TWO * y * y) + CAM_TWO * L->p2 * x * y) + L->cy;
    return true;
}

/** TE-CAM-L10: cam_view_point shall turn a point of the world (north, east, down) into the axes
    of a camera (x right, y down, z forward). */
void cam_view_point(const cam_view_t *v, const double ned[AX_N], double pc[AX_N])
{
    double d[AX_N];
    int i, j;
    for (i = 0; i < AX_N; i++) d[i] = ned[i] - v->pos[i];
    for (j = 0; j < AX_N; j++) pc[j] = v->r[AX_X][j] * d[AX_X] + v->r[AX_Y][j] * d[AX_Y] + v->r[AX_Z][j] * d[AX_Z];
}

/** TE-CAM-L11: mat_mul shall return the product of two 3 x 3 matrices. */
static void mat_mul(const double a[AX_N][AX_N], const double b[AX_N][AX_N], double out[AX_N][AX_N])
{
    int i, j;
    for (i = 0; i < AX_N; i++) {
        for (j = 0; j < AX_N; j++) out[i][j] = a[i][AX_X] * b[AX_X][j] + a[i][AX_Y] * b[AX_Y][j] + a[i][AX_Z] * b[AX_Z][j];
    }
}

/** TE-CAM-L12: rot_vector shall return the rotation matrix of a rotation vector (Rodrigues), the
    unit matrix for a vector shorter than CAM_ROT_EPS. */
static void rot_vector(const double v[AX_N], double m[AX_N][AX_N])
{
    double th = sqrt(v[AX_X] * v[AX_X] + v[AX_Y] * v[AX_Y] + v[AX_Z] * v[AX_Z]);
    double k[AX_N], s, c;
    int i, j;
    for (i = 0; i < AX_N; i++) {
        for (j = 0; j < AX_N; j++) m[i][j] = (i == j) ? 1.0 : 0.0;
    }
    if (th < CAM_ROT_EPS) return;
    for (i = 0; i < AX_N; i++) k[i] = v[i] / th;
    s = sin(th);
    c = 1.0 - cos(th);
    for (i = 0; i < AX_N; i++) {
        for (j = 0; j < AX_N; j++) m[i][j] += c * k[i] * k[j] - ((i == j) ? c : 0.0);
    }
    m[AX_X][AX_Y] -= s * k[AX_Z];
    m[AX_X][AX_Z] += s * k[AX_Y];
    m[AX_Y][AX_X] += s * k[AX_Z];
    m[AX_Y][AX_Z] -= s * k[AX_X];
    m[AX_Z][AX_X] -= s * k[AX_Y];
    m[AX_Z][AX_Y] += s * k[AX_X];
}

/** TE-CAM-L13: body_to_ned shall return the rotation from body axes to north, east and down for
    the aircraft's roll, pitch and heading. */
static void body_to_ned(const heli_t *h, double m[AX_N][AX_N])
{
    double cf = cos(h->phi), sf = sin(h->phi), ct = cos(h->theta), st = sin(h->theta);
    double cp = cos(h->psi), sp = sin(h->psi);
    m[AX_X][AX_X] = ct * cp;
    m[AX_X][AX_Y] = sf * st * cp - cf * sp;
    m[AX_X][AX_Z] = cf * st * cp + sf * sp;
    m[AX_Y][AX_X] = ct * sp;
    m[AX_Y][AX_Y] = sf * st * sp + cf * cp;
    m[AX_Y][AX_Z] = cf * st * sp - sf * cp;
    m[AX_Z][AX_X] = -st;
    m[AX_Z][AX_Y] = sf * ct;
    m[AX_Z][AX_Z] = cf * ct;
}

/** TE-CAM-L14: clamp01 shall return a value limited to 0 .. 1. */
static double clamp01(double v)
{
    return (v < 0.0) ? 0.0 : ((v > 1.0) ? 1.0 : v);
}

/** TE-CAM-L15: table shall return the value of a table of n points (x rising) at v: linear
    between its points and held beyond its ends. */
static double table(const double *x, const double *y, size_t n, double v)
{
    size_t i;
    if (v <= x[0]) return y[0];
    for (i = 1u; i < n; i++) {
        if (v < x[i]) return y[i - 1u] + (y[i] - y[i - 1u]) * (v - x[i - 1u]) / (x[i] - x[i - 1u]);
    }
    return y[n - 1u];
}

/** TE-CAM-L16: daylight shall return the light on the ground relative to a clear noon for a sun
    elevation: the table CAM_LUX_EL_DEG, CAM_LUX_LOG10 (decimal logarithm of the lux). */
static double daylight(double el_deg)
{
    static const double el[] = CAM_LUX_EL_DEG, lg[] = CAM_LUX_LOG10;
    return pow(CAM_TEN, table(el, lg, CAM_N_OF(el), el_deg) - lg[CAM_N_OF(el) - 1u]);
}

/** TE-CAM-L69: cam_mount_view shall give where a sensor is and how it is turned now: mounted at
    pos (body axes from the reference point, m) with its nominal axes those of a camera of the
    given tilt below the body x axis (x right, y down, z forward) turned by the rotation vector
    rot (in those axes). The obstacle lidar (sim/lidar.c) is placed this way. */
void cam_mount_view(const world_t *w, const double pos[AX_N], const double rot[AX_N], double tilt, cam_view_t *out)
{
    const heli_t *h = &w->heli;
    double nb[AX_N][AX_N], nom[AX_N][AX_N], rm[AX_N][AX_N], cb[AX_N][AX_N];
    int i;
    body_to_ned(h, nb);
    memset(nom, 0, sizeof(nom));
    nom[AX_Y][AX_X] = 1.0;
    nom[AX_X][AX_Y] = -sin(tilt);
    nom[AX_Z][AX_Y] = cos(tilt);
    nom[AX_X][AX_Z] = cos(tilt);
    nom[AX_Z][AX_Z] = sin(tilt);
    for (i = 0; i < AX_N; i++) out->pos[i] = h->pos[i] + nb[i][AX_X] * pos[AX_X] + nb[i][AX_Y] * pos[AX_Y] + nb[i][AX_Z] * pos[AX_Z];
    rot_vector(rot, rm);
    mat_mul(nom, rm, cb);
    mat_mul(nb, cb, out->r);
}

/** TE-CAM-L70: cam_daylight shall return the light on the ground relative to a clear noon for a
    sun elevation in degrees (daylight), for the other sensors of the simulator. */
double cam_daylight(double el_deg)
{
    return daylight(el_deg);
}

/** TE-CAM-L17: cloud_threshold shall return the value of the cloud texture above which there is
    cloud for a cover: the table CAM_CLOUD_COVER, CAM_CLOUD_THR (the share of a normal
    distribution above the threshold is the cover). */
static double cloud_threshold(double cover)
{
    static const double cv[] = CAM_CLOUD_COVER, th[] = CAM_CLOUD_THR;
    return table(cv, th, CAM_N_OF(cv), cover);
}

/**
 * TE-CAM-L18: cam_scene_latch shall latch what the cameras see now: each camera's position and
 * axes from the aircraft's position and attitude and its mounting (turned by CAM_SHIFT_DEG about
 * its x and y axes with the failure CAM_FAULT_SHIFT), every obstacle of the world, the sun for the
 * time of day (the 3D view's sun: latitude CAM_SUN_LAT_DEG, declination CAM_SUN_DEC_DEG), the
 * light on the ground (daylight, dimmed by cloud and rain), the sun's share of it, the air's
 * extinction (Koschmieder 3.912 / visibility, plus rain, plus cloud when the aircraft is in a
 * layer of CAM_CLOUD_IN_COVER or more) and the sky and cloud radiances.
 */
void cam_scene_latch(const world_t *w, const uint8_t fault[CAM_EYES], cam_scene_t *sc)
{
    const heli_t *h = &w->heli;
    const world_env_t *env = &w->env;
    const double tilt = CAM_TILT_DEG * PHYS_D2R;
    double nb[AX_N][AX_N], nom[AX_N][AX_N], lat, dec, ha, el, az, alt, x;
    int e, i;
    memset(sc, 0, sizeof(*sc));
    body_to_ned(h, nb);
    /* nominal camera axes in body axes: x right, y down and a little back, z forward and tilt down */
    memset(nom, 0, sizeof(nom));
    nom[AX_Y][AX_X] = 1.0;
    nom[AX_X][AX_Y] = -sin(tilt);
    nom[AX_Z][AX_Y] = cos(tilt);
    nom[AX_X][AX_Z] = cos(tilt);
    nom[AX_Z][AX_Z] = sin(tilt);
    for (e = 0; e < CAM_EYES; e++) {
        cam_lens_t *L = &sc->lens[e];
        double rot[AX_N], rm[AX_N][AX_N], cb[AX_N][AX_N];
        sim_camera_lens(e, L);
        for (i = 0; i < AX_N; i++) {
            sc->view[e].pos[i] = h->pos[i] + nb[i][AX_X] * L->pos[AX_X] + nb[i][AX_Y] * L->pos[AX_Y] + nb[i][AX_Z] * L->pos[AX_Z];
            rot[i] = L->rot[i];
        }
        if (fault != NULL && fault[e] == (uint8_t)CAM_FAULT_SHIFT) {
            rot[AX_X] += CAM_SHIFT_DEG * PHYS_D2R;
            rot[AX_Y] += CAM_SHIFT_DEG * PHYS_D2R;
        }
        rot_vector(rot, rm);
        mat_mul(nom, rm, cb);
        mat_mul(nb, cb, sc->view[e].r);
    }
    sc->n_obst = (w->obs.n <= HAL_OBST_MAX) ? w->obs.n : (uint8_t)HAL_OBST_MAX;
    memcpy(sc->obst, w->obs.o, (size_t)sc->n_obst * sizeof(sc->obst[0]));
    /* the sun (groundstation/js/sky_weather.js sunDirection) */
    lat = CAM_SUN_LAT_DEG * PHYS_D2R;
    dec = CAM_SUN_DEC_DEG * PHYS_D2R;
    ha = (env->hour - CAM_NOON_H) * CAM_DEG_PER_H * PHYS_D2R;
    x = sin(lat) * sin(dec) + cos(lat) * cos(dec) * cos(ha);
    el = asin((x < -1.0) ? -1.0 : ((x > 1.0) ? 1.0 : x));
    az = atan2(-sin(ha), tan(dec) * cos(lat) - sin(lat) * cos(ha));
    sc->sun_el = el;
    sc->sun[AX_X] = cos(el) * cos(az);
    sc->sun[AX_Y] = cos(el) * sin(az);
    sc->sun[AX_Z] = -sin(el);
    sc->cover = clamp01(env->cloud_cover);
    sc->rain = clamp01(env->rain);
    sc->illum = daylight(el / PHYS_D2R) * (1.0 - CAM_CLOUD_DIM * sc->cover) * (1.0 - CAM_RAIN_DIM * sc->rain);
    x = clamp01(el / (CAM_DIRECT_EL_DEG * PHYS_D2R));
    sc->direct = CAM_DIRECT_MAX * x * x * (CAM_HERMITE_3 - CAM_TWO * x) * (1.0 - sc->cover) * (1.0 - sc->rain);
    alt = -h->pos[AX_Z];
    sc->cloud_h = env->cloud_base + env->elev - w->geo_elev;
    sc->deck = (sc->cover > CAM_CLOUD_MIN_COVER) && (alt < sc->cloud_h);
    sc->sigma = CAM_KOSCHMIEDER / ((env->vis > CAM_VIS_MIN_M) ? env->vis : CAM_VIS_MIN_M) + CAM_RAIN_EXT * sc->rain;
    if (sc->cover >= CAM_CLOUD_IN_COVER && alt >= sc->cloud_h) sc->sigma += CAM_KOSCHMIEDER / CAM_CLOUD_VIS_M;
    sc->sky_hor = CAM_SKY_HOR + (CAM_SKY_OVERCAST - CAM_SKY_HOR) * sc->cover;
    sc->sky_zen = CAM_SKY_ZEN + (CAM_SKY_OVERCAST - CAM_SKY_ZEN) * sc->cover;
    sc->cloud_l = CAM_CLOUD_L + (CAM_CLOUD_L_OVERCAST - CAM_CLOUD_L) * sc->cover;
}

/* ---- Obstacles -------------------------------------------------------------------------------- */

/** TE-CAM-L19: face_light shall return the light on a vertical face whose normal has the cosine
    cs to the sun's bearing, relative to the light on the ground: the sun's share scaled by the
    slope of its rays (at most CAM_FACE_DIRECT_MAX), the sky's share seen by a wall and the light
    the ground throws back. */
static float face_light(const cam_ctx_t *c, float cs)
{
    float d = (cs > 0.0f) ? cs / c->sun_sin : 0.0f;
    if (d > (float)CAM_FACE_DIRECT_MAX) d = (float)CAM_FACE_DIRECT_MAX;
    return c->direct * d + (1.0f - c->direct) * (float)CAM_FACE_SKY + (float)CAM_FACE_BOUNCE;
}

/**
 * TE-CAM-L20: obst_hit shall find where the ray of direction (dn, de, dd) from the camera meets an
 * obstacle (a box between its bottom and top, or a vertical cylinder), exactly: the distance along
 * the optical axis, the face, the place on it, the light on it and the cosine of incidence (left
 * out when h is NULL); false when the ray misses it or it is behind the camera.
 */
static bool obst_hit(const cam_ctx_t *c, const cam_scene_t *sc, int i, float dn, float de, float dd, cam_hit_t *h)
{
    const sim_obst_t *o = &sc->obst[i];
    const float *org = c->ob[i].o;
    const float cs = (float)o->c, sn = (float)o->s;
    const float du = dn * cs + de * sn, dv = de * cs - dn * sn, dz = -dd;
    const float bot = (float)o->bottom, top = (float)o->top;
    float t0 = 0.0f, t1 = (float)CAM_T_SKY, ta, tb, pu, pv, pz, len;
    int face = FACE_TOP;
    if (fabsf(dz) < (float)CAM_DIR_EPS) {
        if (org[AX_Z] < bot || org[AX_Z] > top) return false;
    } else {
        ta = (bot - org[AX_Z]) / dz;
        tb = (top - org[AX_Z]) / dz;
        if (ta > tb) {
            float s = ta;
            ta = tb;
            tb = s;
        }
        if (ta > t0) {
            t0 = ta;
            face = (dz < 0.0f) ? FACE_TOP : FACE_BOTTOM;
        }
        if (tb < t1) t1 = tb;
    }
    if (o->shape == (uint8_t)OBS_SHAPE_CYL) {
        const float r = (float)o->half_len;
        const float a = du * du + dv * dv, hb = org[AX_X] * du + org[AX_Y] * dv;
        const float cc = org[AX_X] * org[AX_X] + org[AX_Y] * org[AX_Y] - r * r;
        if (a < (float)CAM_DIR_EPS) {
            if (cc > 0.0f) return false;
        } else {
            float disc = hb * hb - a * cc;
            if (disc < 0.0f) return false;
            disc = sqrtf(disc);
            ta = (-hb - disc) / a;
            tb = (-hb + disc) / a;
            if (ta > t0) {
                t0 = ta;
                face = FACE_ROUND;
            }
            if (tb < t1) t1 = tb;
        }
    } else {
        const float hl = (float)o->half_len, hw = (float)o->half_wid;
        if (fabsf(du) < (float)CAM_DIR_EPS) {
            if (fabsf(org[AX_X]) > hl) return false;
        } else {
            ta = (-hl - org[AX_X]) / du;
            tb = (hl - org[AX_X]) / du;
            if (ta > tb) {
                float s = ta;
                ta = tb;
                tb = s;
            }
            if (ta > t0) {
                t0 = ta;
                face = (du < 0.0f) ? FACE_END_FWD : FACE_END_AFT;
            }
            if (tb < t1) t1 = tb;
        }
        if (fabsf(dv) < (float)CAM_DIR_EPS) {
            if (fabsf(org[AX_Y]) > hw) return false;
        } else {
            ta = (-hw - org[AX_Y]) / dv;
            tb = (hw - org[AX_Y]) / dv;
            if (ta > tb) {
                float s = ta;
                ta = tb;
                tb = s;
            }
            if (ta > t0) {
                t0 = ta;
                face = (dv < 0.0f) ? FACE_SIDE_R : FACE_SIDE_L;
            }
            if (tb < t1) t1 = tb;
        }
    }
    if (t1 < t0 || t1 <= 0.0f) return false;
    if (h == NULL) return true;
    if (t0 < (float)CAM_NEAR_M) t0 = (float)CAM_NEAR_M;
    pu = org[AX_X] + t0 * du;
    pv = org[AX_Y] + t0 * dv;
    pz = org[AX_Z] + t0 * dz;
    len = sqrtf(dn * dn + de * de + dd * dd);
    h->t = t0;
    h->cov = 1.0f;
    h->ob = (uint8_t)(i + 1);
    h->face = (uint8_t)face;
    if (face == FACE_TOP || face == FACE_BOTTOM) {
        h->a = pu;
        h->b = pv;
        h->lit = (face == FACE_TOP) ? 1.0f : (float)CAM_FACE_BOUNCE;
        h->inc = fabsf(dz) / len;
    } else if (face == FACE_ROUND) {
        const float r = (float)o->half_len;
        const float nn = (pu * cs - pv * sn) / r, ne = (pu * sn + pv * cs) / r;
        h->a = atan2f(pv, pu) * r;
        h->b = pz;
        h->lit = face_light(c, nn * c->sun[AX_X] + ne * c->sun[AX_Y]);
        h->inc = fabsf(nn * dn + ne * de) / len;
    } else if (face == FACE_END_FWD || face == FACE_END_AFT) {
        const float sg = (face == FACE_END_FWD) ? 1.0f : -1.0f;
        h->a = pv;
        h->b = pz;
        h->lit = face_light(c, sg * (cs * c->sun[AX_X] + sn * c->sun[AX_Y]));
        h->inc = fabsf(du) / len;
    } else {
        const float sg = (face == FACE_SIDE_R) ? 1.0f : -1.0f;
        h->a = pu;
        h->b = pz;
        h->lit = face_light(c, sg * (cs * c->sun[AX_Y] - sn * c->sun[AX_X]));
        h->inc = fabsf(dv) / len;
    }
    return true;
}

/** TE-CAM-L21: box_point shall widen a rectangle of the picture to hold the pixel where the lens
    shows a point given in camera axes. */
static void box_point(const cam_lens_t *L, const double pc[AX_N], double box[CAM_BOX_SIDES])
{
    double px, py;
    if (!cam_lens_project(L, pc, &px, &py)) return;
    box[CAM_BOX_X0] = fmin(box[CAM_BOX_X0], px);
    box[CAM_BOX_X1] = fmax(box[CAM_BOX_X1], px);
    box[CAM_BOX_Y0] = fmin(box[CAM_BOX_Y0], py);
    box[CAM_BOX_Y1] = fmax(box[CAM_BOX_Y1], py);
}

/** TE-CAM-L22: obst_views shall work out for each obstacle the camera's position in the
    obstacle's axes, the pixels that may show it (its eight corners through the lens and, for an
    obstacle that reaches beside or behind the lens, the points where its twelve edges cross the
    plane CAM_NEAR_M in front of it; widened by CAM_BBOX_PAD_PX; none when it is all behind) and
    whether it may be thinner than CAM_FINE_PX pixels. */
static void obst_views(cam_ctx_t *c, const cam_scene_t *sc)
{
    const cam_view_t *v = &sc->view[c->eye];
    const cam_lens_t *L = &sc->lens[c->eye];
    int i, k, j, m;
    for (i = 0; i < (int)sc->n_obst; i++) {
        const sim_obst_t *o = &sc->obst[i];
        cam_obst_view_t *ov = &c->ob[i];
        const double dn = v->pos[AX_X] - o->n, de = v->pos[AX_Y] - o->e;
        const double thin = fmin(fmin(o->half_len, o->half_wid) * CAM_TWO, o->top - o->bottom);
        double box[CAM_BOX_SIDES] = { CAM_W, -1.0, CAM_H, -1.0 };
        double pc[CAM_BOX_CORNERS][AX_N];
        ov->o[AX_X] = (float)(dn * o->c + de * o->s);
        ov->o[AX_Y] = (float)(de * o->c - dn * o->s);
        ov->o[AX_Z] = (float)(-v->pos[AX_Z]);
        for (k = 0; k < CAM_BOX_CORNERS; k++) {
            const double su = ((k & CAM_CORNER_U) != 0) ? o->half_len : -o->half_len;
            const double sv = ((k & CAM_CORNER_V) != 0) ? o->half_wid : -o->half_wid;
            double p[AX_N];
            p[AX_X] = o->n + su * o->c - sv * o->s;
            p[AX_Y] = o->e + su * o->s + sv * o->c;
            p[AX_Z] = -(((k & CAM_CORNER_Z) != 0) ? o->top : o->bottom);
            cam_view_point(v, p, pc[k]);
            box_point(L, pc[k], box);
        }
        /* an edge joins two corners whose numbers differ in one bit */
        for (k = 0; k < CAM_BOX_CORNERS; k++) {
            for (j = CAM_CORNER_U; j <= CAM_CORNER_Z; j += j) {
                const int k2 = k | j;
                if ((k & j) == 0 && (pc[k][AX_Z] < CAM_NEAR_M) != (pc[k2][AX_Z] < CAM_NEAR_M)) {
                    const double f = (CAM_NEAR_M - pc[k][AX_Z]) / (pc[k2][AX_Z] - pc[k][AX_Z]);
                    double q[AX_N];
                    for (m = 0; m < AX_N; m++) q[m] = pc[k][m] + f * (pc[k2][m] - pc[k][m]);
                    q[AX_Z] = CAM_NEAR_M;
                    box_point(L, q, box);
                }
            }
        }
        if (box[CAM_BOX_X1] < box[CAM_BOX_X0]) {
            ov->x0 = ov->y0 = 0;
            ov->x1 = ov->y1 = -1;
        } else {
            const double x0 = floor(box[CAM_BOX_X0]) - CAM_BBOX_PAD_PX, x1 = ceil(box[CAM_BOX_X1]) + CAM_BBOX_PAD_PX;
            const double y0 = floor(box[CAM_BOX_Y0]) - CAM_BBOX_PAD_PX, y1 = ceil(box[CAM_BOX_Y1]) + CAM_BBOX_PAD_PX;
            ov->x0 = (x0 < 0.0) ? 0 : (int)fmin(x0, CAM_W);
            ov->x1 = (x1 > CAM_W - 1.0) ? CAM_W - 1 : (int)fmax(x1, -1.0);
            ov->y0 = (y0 < 0.0) ? 0 : (int)fmin(y0, CAM_H);
            ov->y1 = (y1 > CAM_H - 1.0) ? CAM_H - 1 : (int)fmax(y1, -1.0);
        }
        ov->fine = thin * L->fx < CAM_FINE_PX * (hypot(dn, de) + o->half_len + o->half_wid);
        ov->p_row = -1;
        ov->p_on = false;
        ov->c_row = -1;
        ov->c_on = false;
    }
}

/* ---- Terrain ---------------------------------------------------------------------------------- */

/**
 * TE-CAM-L23: terrain_map shall draw, on a level picture turned to the camera's heading (columns
 * CAM_LVL_F_PX per unit tangent apart, as many as cover the camera's picture, at most CAM_LVL_NU by
 * CAM_LVL_NV), the distance to the terrain: each column is a vertical plane, marched away from the
 * camera in steps of CAM_LVL_STEP_REL of the distance (at least CAM_LVL_STEP_MIN_M) out to
 * CAM_FAR_VIS visibilities (at most CAM_FAR_M); each row's ray meets the straight line between two
 * samples exactly, nearest first; rows left over are sky. The march starts where the steepest
 * row's ray can first reach the ground under the camera. A row whose ray passes a nearer ridge and
 * meets ground behind it is marked (its distance is stored negative): the row below it shows
 * another surface. The skyline of each column is kept.
 */
static void terrain_map(cam_ctx_t *c, const world_t *w, const cam_scene_t *sc)
{
    const cam_view_t *v = &sc->view[c->eye];
    const cam_ray_t *ray = g_ray[c->eye];
    const double cn = v->pos[AX_X], ce = v->pos[AX_Y], alt = -v->pos[AX_Z];
    const double h0 = world_ground(w, cn, ce);
    double psi = atan2(v->r[AX_Y][AX_Z], v->r[AX_X][AX_Z]);
    double u0 = HUGE_VAL, u1 = -HUGE_VAL, v0 = HUGE_VAL, v1 = -HUGE_VAL, du, dv, far, s0;
    int x, y, i, j;
    c->fwd[AX_X] = (float)cos(psi);
    c->fwd[AX_Y] = (float)sin(psi);
    c->right[AX_X] = -c->fwd[AX_Y];
    c->right[AX_Y] = c->fwd[AX_X];
    /* the part of the level picture the camera's picture covers: its border rays */
    for (y = 0; y < CAM_H; y++) {
        const int step = (y == 0 || y == CAM_H - 1) ? CAM_LVL_BORDER_STEP : CAM_W - 1;
        for (x = 0; x < CAM_W; x = (x == CAM_W - 1 || x + step < CAM_W) ? x + step : CAM_W - 1) {
            const cam_ray_t *r = &ray[y * CAM_W + x];
            const double dn = c->x[AX_X] * r->x + c->y[AX_X] * r->y + c->z[AX_X];
            const double de = c->x[AX_Y] * r->x + c->y[AX_Y] * r->y + c->z[AX_Y];
            const double dd = c->x[AX_Z] * r->x + c->y[AX_Z] * r->y + c->z[AX_Z];
            double dx = dn * c->fwd[AX_X] + de * c->fwd[AX_Y];
            if (dx < CAM_LVL_DX_MIN) dx = CAM_LVL_DX_MIN;
            u0 = fmin(u0, (dn * c->right[AX_X] + de * c->right[AX_Y]) / dx);
            u1 = fmax(u1, (dn * c->right[AX_X] + de * c->right[AX_Y]) / dx);
            v0 = fmin(v0, dd / dx);
            v1 = fmax(v1, dd / dx);
        }
    }
    du = dv = 1.0 / CAM_LVL_F_PX;
    u0 -= du;
    u1 += du;
    v0 -= dv;
    v1 += dv;
    if ((u1 - u0) > du * (CAM_LVL_NU - 1)) du = (u1 - u0) / (CAM_LVL_NU - 1);
    if ((v1 - v0) > dv * (CAM_LVL_NV - 1)) dv = (v1 - v0) / (CAM_LVL_NV - 1);
    c->nu = (int)ceil((u1 - u0) / du) + 1;
    c->nv = (int)ceil((v1 - v0) / dv) + 1;
    if (c->nu > CAM_LVL_NU) c->nu = CAM_LVL_NU;
    if (c->nv > CAM_LVL_NV) c->nv = CAM_LVL_NV;
    c->u0 = (float)u0;
    c->v0 = (float)v0;
    c->inv_du = (float)(1.0 / du);
    c->inv_dv = (float)(1.0 / dv);
    far = fmin(CAM_FAR_M, CAM_FAR_VIS * CAM_KOSCHMIEDER / sc->sigma);
    /* the steepest row's ray cannot reach level ground under the camera before this distance */
    s0 = fmax(CAM_LVL_STEP_MIN_M, CAM_HALF * (alt - h0) / fmax(v0 + (c->nv - 1) * dv, CAM_LVL_DX_MIN));
    for (j = 0; j < c->nu; j++) {
        const double u = u0 + j * du;
        const double gn = c->fwd[AX_X] + u * c->right[AX_X], ge = c->fwd[AX_Y] + u * c->right[AX_Y];
        double s_prev = 0.0, h_prev = h0, front = HUGE_VAL, s_front = CAM_LVL_STEP_MIN_M, s = s0;
        bool seen = true; /* the sample before was in sight */
        i = c->nv - 1;
        while (s <= far && i >= 0) {
            const double hs = world_ground(w, cn + s * gn, ce + s * ge);
            const double vk = (alt - hs) / s;
            if (vk < front) {
                const double m = (hs - h_prev) / (s - s_prev);
                bool behind = !seen;
                while (i >= 0 && v0 + i * dv >= vk) {
                    const double den = v0 + i * dv + m;
                    double sh = (den > CAM_DIR_EPS) ? (alt - h_prev + m * s_prev) / den : s;
                    if (sh < s_prev) sh = s_prev;
                    if (sh > s) sh = s;
                    if (sh < CAM_NEAR_M) sh = CAM_NEAR_M;
                    c->q[i * CAM_LVL_NU + j] = (float)((behind ? -1.0 : 1.0) / sh);
                    behind = false;
                    i--;
                }
                front = vk;
                s_front = s;
                seen = true;
            } else {
                seen = false;
            }
            s_prev = s;
            h_prev = hs;
            s += fmax(CAM_LVL_STEP_MIN_M, s * CAM_LVL_STEP_REL);
        }
        for (; i >= 0; i--) c->q[i * CAM_LVL_NU + j] = 0.0f;
        c->vh[j] = (float)front;
        c->qh[j] = (float)(1.0 / s_front);
    }
}

/** TE-CAM-L24: row_ground shall give, for each pixel of the row in work, the distance to the
    ground along the optical axis and the share of the pixel below the skyline: on flat ground the
    plane's, with terrain the map's (1 / distance blended between its rows, unless the upper one is
    marked as ground behind a ridge, and between its columns, unless they differ by more than
    CAM_LVL_EDGE; the skyline blended between its columns). */
static void row_ground(cam_ctx_t *c)
{
    const float *dn = c->rn[CAM_RAY_MID], *de = c->re[CAM_RAY_MID], *dd = c->rd[CAM_RAY_MID];
    int x;
    if (!c->terrain) {
        float hgt = c->alt - c->ground;
        if (hgt < (float)CAM_NEAR_M) hgt = (float)CAM_NEAR_M;
        for (x = 0; x < CAM_W; x++) {
            if (dd[x] > (float)CAM_DIR_EPS) {
                c->tg[x] = hgt / dd[x];
                c->cg[x] = 1.0f;
            } else {
                c->tg[x] = (float)CAM_T_SKY;
                c->cg[x] = 0.0f;
            }
        }
        return;
    }
    for (x = 0; x < CAM_W; x++) {
        float dx = dn[x] * c->fwd[AX_X] + de[x] * c->fwd[AX_Y];
        float u, v, fu, fv, a, b, vh, cov, q00, q01, q10, q11, qa, qb, q;
        const float *q0, *q1;
        int i, j;
        if (dx < (float)CAM_LVL_DX_MIN) dx = (float)CAM_LVL_DX_MIN;
        u = (dn[x] * c->right[AX_X] + de[x] * c->right[AX_Y]) / dx;
        v = dd[x] / dx;
        fu = (u - c->u0) * c->inv_du;
        fv = (v - c->v0) * c->inv_dv;
        j = (int)fu;
        i = (int)fv;
        if (j < 0) j = 0;
        if (j > c->nu - CAM_LVL_CELL) j = c->nu - CAM_LVL_CELL;
        if (i < 0) i = 0;
        if (i > c->nv - CAM_LVL_CELL) i = c->nv - CAM_LVL_CELL;
        a = fu - (float)j;
        b = fv - (float)i;
        a = (a < 0.0f) ? 0.0f : ((a > 1.0f) ? 1.0f : a);
        b = (b < 0.0f) ? 0.0f : ((b > 1.0f) ? 1.0f : b);
        vh = c->vh[j] + (c->vh[j + 1] - c->vh[j]) * a;
        cov = (v - vh) * dx / c->inv_f + (float)CAM_HALF;
        if (cov <= 0.0f) {
            c->tg[x] = (float)CAM_T_SKY;
            c->cg[x] = 0.0f;
            continue;
        }
        q0 = &c->q[i * CAM_LVL_NU + j];
        q1 = q0 + CAM_LVL_NU;
        q00 = (q0[0] != 0.0f) ? fabsf(q0[0]) : c->qh[j];
        q01 = (q0[1] != 0.0f) ? fabsf(q0[1]) : c->qh[j + 1];
        q10 = (q1[0] != 0.0f) ? fabsf(q1[0]) : c->qh[j];
        q11 = (q1[1] != 0.0f) ? fabsf(q1[1]) : c->qh[j + 1];
        /* a marked row and the row below it are two surfaces: the nearer of the two rows, unblended */
        qa = (q0[0] < 0.0f) ? ((b < (float)CAM_HALF) ? q00 : q10) : q00 + (q10 - q00) * b;
        qb = (q0[1] < 0.0f) ? ((b < (float)CAM_HALF) ? q01 : q11) : q01 + (q11 - q01) * b;
        q = (fabsf(qa - qb) > (float)CAM_LVL_EDGE * fmaxf(qa, qb)) ? ((a < (float)CAM_HALF) ? qa : qb) : qa + (qb - qa) * a;
        c->tg[x] = 1.0f / (q * dx);
        c->cg[x] = (cov > 1.0f) ? 1.0f : cov;
    }
}

/* ---- One row ---------------------------------------------------------------------------------- */

/** TE-CAM-L25: ray_row shall give the direction (north, east, down; 1 along the optical axis) of
    the ray of each pixel of a row of the picture, and one more beyond the last by the last step. */
static void ray_row(cam_ctx_t *c, int k, int y)
{
    const cam_ray_t *r = g_ray[c->eye] + y * CAM_W;
    float *dn = c->rn[k], *de = c->re[k], *dd = c->rd[k];
    int x;
    for (x = 0; x < CAM_W; x++) {
        const float rx = r[x].x, ry = r[x].y;
        dn[x] = c->x[AX_X] * rx + c->y[AX_X] * ry + c->z[AX_X];
        de[x] = c->x[AX_Y] * rx + c->y[AX_Y] * ry + c->z[AX_Y];
        dd[x] = c->x[AX_Z] * rx + c->y[AX_Z] * ry + c->z[AX_Z];
    }
    dn[CAM_W] = dn[CAM_W - 1] + (dn[CAM_W - 1] - dn[CAM_W - CAM_LVL_CELL]);
    de[CAM_W] = de[CAM_W - 1] + (de[CAM_W - 1] - de[CAM_W - CAM_LVL_CELL]);
    dd[CAM_W] = dd[CAM_W - 1] + (dd[CAM_W - 1] - dd[CAM_W - CAM_LVL_CELL]);
}

/** TE-CAM-L26: row_rays shall give the rays of the row in work and of the rows above and below
    it; beyond the picture's first and last row, a row continued by the step from its neighbour. */
static void row_rays(cam_ctx_t *c, int y)
{
    int x, k;
    for (k = 0; k < CAM_RAY_ROWS; k++) {
        const int yy = y - 1 + k;
        if (yy >= 0 && yy < CAM_H) ray_row(c, k, yy);
    }
    if (y == 0 || y == CAM_H - 1) {
        const int out = (y == 0) ? CAM_RAY_UP : CAM_RAY_DOWN, in = (y == 0) ? CAM_RAY_DOWN : CAM_RAY_UP;
        for (x = 0; x <= CAM_W; x++) {
            c->rn[out][x] = c->rn[CAM_RAY_MID][x] + (c->rn[CAM_RAY_MID][x] - c->rn[in][x]);
            c->re[out][x] = c->re[CAM_RAY_MID][x] + (c->re[CAM_RAY_MID][x] - c->re[in][x]);
            c->rd[out][x] = c->rd[CAM_RAY_MID][x] + (c->rd[CAM_RAY_MID][x] - c->rd[in][x]);
        }
    }
}

/** TE-CAM-L27: concrete shall return the radiance of an obstacle's surface: concrete of albedo
    CAM_CONCRETE_ALBEDO with the fractal texture, panels CAM_PANEL_W_M by CAM_PANEL_H_M each a
    little lighter or darker (CAM_PANEL_VAR) with dark joints CAM_JOINT_W_M wide, all filtered to
    the size a pixel covers, in the light on the surface and seen through the air. */
static float concrete(const cam_ctx_t *c, const cam_hit_t *h, float len)
{
    const float dist = h->t * len;
    const float fp = dist * c->inv_f / ((h->inc > (float)CAM_INC_MIN) ? h->inc : (float)CAM_INC_MIN);
    const float a = h->a + (float)h->face * (float)CAM_FACE_SHIFT_M + (float)h->ob * (float)CAM_OBST_SHIFT_M, b = h->b;
    const float pa = a * (float)(1.0 / CAM_PANEL_W_M), pb = b * (float)(1.0 / CAM_PANEL_H_M);
    const float ia = floorf(pa), ib = floorf(pb);
    const float da = ((float)CAM_HALF - fabsf(pa - ia - (float)CAM_HALF)) * (float)CAM_PANEL_W_M;
    const float db = ((float)CAM_HALF - fabsf(pb - ib - (float)CAM_HALF)) * (float)CAM_PANEL_H_M;
    const float dj = (da < db) ? da : db;
    const unsigned k = ((unsigned)(int)ia * CAM_HASH_A + (unsigned)(int)ib * CAM_HASH_B + (unsigned)h->ob * CAM_HASH_C + h->face) % CAM_PANEL_LUT;
    float var = (float)CAM_PANEL_VAR * g_panel[k], joint = ((float)CAM_HALF * ((float)CAM_JOINT_W_M + fp) - dj) / fp, alb, tr;
    if (fp > (float)CAM_PANEL_H_M) var *= (float)CAM_PANEL_H_M / fp;
    joint = (joint < 0.0f) ? 0.0f : ((joint > 1.0f) ? 1.0f : joint);
    if (fp > (float)CAM_JOINT_W_M) joint *= (float)CAM_JOINT_W_M / fp;
    alb = (float)CAM_CONCRETE_ALBEDO * (1.0f + (float)CAM_CONCRETE_TEX * tex(a, b, fp, (float)(1.0 / CAM_TEX_TEXEL_M))) * (1.0f + var) *
          (1.0f - (float)CAM_JOINT_DARK * joint);
    if (alb < (float)CAM_ALBEDO_MIN) alb = (float)CAM_ALBEDO_MIN;
    tr = fog(c->sigma * dist);
    return alb * h->lit * tr + c->sky_hor * (1.0f - tr);
}

/** TE-CAM-L28: hit_at shall find where the ray at a place of the picture near the row in work
    (xs along the row, pixel centres at whole numbers; yo rows below the row's centre, -1 .. 1)
    meets an obstacle, as obst_hit. */
static bool hit_at(const cam_ctx_t *c, const cam_scene_t *sc, int i, float xs, float yo, cam_hit_t *h)
{
    const int k = (yo < 0.0f) ? CAM_RAY_UP : CAM_RAY_DOWN;
    const float g = fabsf(yo);
    const float *mn = c->rn[CAM_RAY_MID], *me = c->re[CAM_RAY_MID], *md = c->rd[CAM_RAY_MID];
    const float *kn = c->rn[k], *ke = c->re[k], *kd = c->rd[k];
    int xi = (int)floorf(xs);
    float f, an, ae, ad;
    if (xi < 0) xi = 0;
    if (xi > CAM_W - 1) xi = CAM_W - 1;
    f = xs - (float)xi;
    an = mn[xi] + (mn[xi + 1] - mn[xi]) * f;
    ae = me[xi] + (me[xi + 1] - me[xi]) * f;
    ad = md[xi] + (md[xi + 1] - md[xi]) * f;
    if (g > 0.0f) {
        an += (kn[xi] + (kn[xi + 1] - kn[xi]) * f - an) * g;
        ae += (ke[xi] + (ke[xi + 1] - ke[xi]) * f - ae) * g;
        ad += (kd[xi] + (kd[xi + 1] - kd[xi]) * f - ad) * g;
    }
    return obst_hit(c, sc, i, an, ae, ad, h);
}

/** TE-CAM-L29: is_at shall tell whether the ray at a place of the picture meets an obstacle
    (face < 0) or meets it on that face (face >= 0). */
static bool is_at(const cam_ctx_t *c, const cam_scene_t *sc, int i, float xs, float yo, int face)
{
    cam_hit_t h;
    if (face < 0) return hit_at(c, sc, i, xs, yo, NULL);
    return hit_at(c, sc, i, xs, yo, &h) && (int)h.face == face;
}

/** TE-CAM-L30: edge shall find, on a row (yo rows below the centre of the row in work), between a
    place where is_at is false and one where it is true, the place where it changes, by
    CAM_EDGE_ITER halvings: an obstacle's outline, or the line where two of its faces meet. */
static float edge(const cam_ctx_t *c, const cam_scene_t *sc, int i, float out, float in, float yo, int face)
{
    int k;
    for (k = 0; k < CAM_EDGE_ITER; k++) {
        const float m = (out + in) * (float)CAM_HALF;
        if (is_at(c, sc, i, m, yo, face)) in = m;
        else out = m;
    }
    return (out + in) * (float)CAM_HALF;
}

/** TE-CAM-L31: edge_up shall find the same in the column of pixel x, between two heights (rows
    below the centre of the row in work). */
static float edge_up(const cam_ctx_t *c, const cam_scene_t *sc, int i, int x, float out, float in, int face)
{
    int k;
    for (k = 0; k < CAM_EDGE_ITER; k++) {
        const float m = (out + in) * (float)CAM_HALF;
        if (is_at(c, sc, i, (float)x, m, face)) in = m;
        else out = m;
    }
    return (out + in) * (float)CAM_HALF;
}

/** TE-CAM-L32: row_scan shall find the first and last pixel centre of the row in work that
    meet an obstacle and keep the surface met at each centre between them in the row's span: from
    the middle of the stretch of the row before when the obstacle is met there (an obstacle covers
    one stretch of a row, close to the one above), else by trying every pixel that may show it;
    false when it is met at none. */
static bool row_scan(cam_ctx_t *c, const cam_scene_t *sc, int i, int y, int *first, int *last)
{
    const cam_obst_view_t *ov = &c->ob[i];
    const float *dn = c->rn[CAM_RAY_MID], *de = c->re[CAM_RAY_MID], *dd = c->rd[CAM_RAY_MID];
    int x, a = -1, b = -1;
    if (ov->c_row == y - 1 && ov->c_on) {
        const int seed = (ov->c_first + ov->c_last) / CAM_LVL_CELL;
        if (obst_hit(c, sc, i, dn[seed], de[seed], dd[seed], &c->span[seed])) {
            a = b = seed;
            while (a > ov->x0 && obst_hit(c, sc, i, dn[a - 1], de[a - 1], dd[a - 1], &c->span[a - 1])) a--;
            while (b < ov->x1 && obst_hit(c, sc, i, dn[b + 1], de[b + 1], dd[b + 1], &c->span[b + 1])) b++;
        }
    }
    if (a < 0) {
        for (x = ov->x0; x <= ov->x1; x++) {
            if (obst_hit(c, sc, i, dn[x], de[x], dd[x], &c->span[x])) {
                if (a < 0) a = x;
                b = x;
            } else {
                c->span[x].cov = 0.0f;
            }
        }
    }
    *first = a;
    *last = b;
    return a >= 0;
}

/** TE-CAM-L33: border_scan shall find the first and last pixel centre of the lower border of the
    row in work that meet an obstacle: near the ends first .. last of the row's own stretch when
    it has one (first >= 0), else by trying every pixel that may show it; false when none. */
static bool border_scan(const cam_ctx_t *c, const cam_scene_t *sc, int i, int *first, int *last)
{
    const cam_obst_view_t *ov = &c->ob[i];
    const float yo = (float)CAM_HALF;
    int a = *first, b = *last, x;
    if (a < 0) {
        for (x = ov->x0; x <= ov->x1; x++) {
            if (hit_at(c, sc, i, (float)x, yo, NULL)) {
                if (a < 0) a = x;
                b = x;
            }
        }
        *first = a;
        *last = b;
        return a >= 0;
    }
    if (hit_at(c, sc, i, (float)a, yo, NULL)) {
        while (a > ov->x0 && hit_at(c, sc, i, (float)(a - 1), yo, NULL)) a--;
    } else {
        do {
            a++;
        } while (a <= b && !hit_at(c, sc, i, (float)a, yo, NULL));
        if (a > b) return false;
    }
    if (hit_at(c, sc, i, (float)b, yo, NULL)) {
        while (b < ov->x1 && hit_at(c, sc, i, (float)(b + 1), yo, NULL)) b++;
    } else {
        do {
            b--;
        } while (b > a && !hit_at(c, sc, i, (float)b, yo, NULL));
    }
    *first = a;
    *last = b;
    return true;
}

/** TE-CAM-L34: ends shall find where an obstacle's outline crosses a row (yo rows below the centre
    of the row in work) beside the first and the last pixel centre that meet it, by edge; a
    stretch that reaches the picture's side ends half a pixel beyond it. */
static void ends(const cam_ctx_t *c, const cam_scene_t *sc, int i, float yo, int first, int last, float *xa, float *xb)
{
    *xa = (first > 0) ? edge(c, sc, i, (float)first - 1.0f, (float)first, yo, -1) : -(float)CAM_HALF;
    *xb = (last < CAM_W - 1) ? edge(c, sc, i, (float)last + 1.0f, (float)last, yo, -1) : (float)CAM_W - (float)CAM_HALF;
}

/** TE-CAM-L35: overlap shall return the length a stretch xa .. xb covers of pixel x (half a pixel
    either side of its centre), 0 when there is no stretch. */
static float overlap(bool on, float xa, float xb, int x)
{
    const float lo = fmaxf(xa, (float)x - (float)CAM_HALF), hi = fminf(xb, (float)x + (float)CAM_HALF);
    return (on && hi > lo) ? hi - lo : 0.0f;
}

/** TE-CAM-L36: near_rim shall tell whether a surface met is the top or the underside of an
    obstacle, or a wall within a pixel of the rim where the camera sees the top (or the underside)
    begin: there two faces may share the pixel one above the other. */
static bool near_rim(const cam_ctx_t *c, const cam_scene_t *sc, const cam_hit_t *h)
{
    const sim_obst_t *o = &sc->obst[h->ob - 1];
    const float px = h->t * c->inv_f; /* metres a pixel covers at the surface */
    if (h->face == (uint8_t)FACE_TOP || h->face == (uint8_t)FACE_BOTTOM) return true;
    return ((float)o->top - h->b < px && c->alt > (float)o->top) || (h->b - (float)o->bottom < px && c->alt < (float)o->bottom);
}

/**
 * TE-CAM-L37: surface shall return the radiance of the pixel x of the row in work where its
 * centre meets an obstacle: the concrete met there, blended with the obstacle's other faces by
 * the share of the pixel they take: beside the centre when the neighbouring pixel's centre meets
 * another face (the corner found by edge), above or below it near a rim (found by edge_up).
 */
static float surface(const cam_ctx_t *c, const cam_scene_t *sc, int i, int x, float len, bool top, bool bot)
{
    const float half = (float)CAM_HALF;
    const cam_obst_view_t *ov = &c->ob[i];
    const cam_hit_t *h = &c->span[x];
    float rad = concrete(c, h, len), w;
    cam_hit_t g;
    if (x > ov->c_first && c->span[x - 1].cov > 0.0f && c->span[x - 1].face != h->face) {
        w = edge(c, sc, i, (float)x - 1.0f, (float)x, 0.0f, h->face) - ((float)x - half);
        if (w > 0.0f) rad += (concrete(c, &c->span[x - 1], len) - rad) * w;
    }
    if (x < ov->c_last && c->span[x + 1].cov > 0.0f && c->span[x + 1].face != h->face) {
        w = ((float)x + half) - edge(c, sc, i, (float)x + 1.0f, (float)x, 0.0f, h->face);
        if (w > 0.0f) rad += (concrete(c, &c->span[x + 1], len) - rad) * w;
    }
    if (near_rim(c, sc, h)) {
        if (top && hit_at(c, sc, i, (float)x, -half, &g) && g.face != h->face) {
            w = edge_up(c, sc, i, x, -half, 0.0f, h->face) + half;
            if (w > 0.0f) rad += (concrete(c, &g, len) - rad) * w;
        }
        if (bot && hit_at(c, sc, i, (float)x, half, &g) && g.face != h->face) {
            w = half - edge_up(c, sc, i, x, half, 0.0f, h->face);
            if (w > 0.0f) rad += (concrete(c, &g, len) - rad) * w;
        }
    }
    return rad;
}

/**
 * TE-CAM-L38: row_obstacles shall find, for each obstacle that may show on the row, the share of
 * each pixel it covers and its radiance there, and keep for each pixel the two nearest surfaces
 * in front of the ground. Along the row: the stretch on which the obstacle is met at the pixel
 * centres (for an obstacle that may be thinner than a pixel and is met at none, at CAM_FINE_SUB
 * places per pixel), each end found by edge, covers of each pixel what it overlaps. Across the
 * rows: the same stretch on the row's upper and lower borders tells where the obstacle's outline
 * passes between a border and the centre; edge_up finds the place, and the pixel is covered down
 * to it or from it.
 */
static bool row_obstacles(cam_ctx_t *c, const cam_scene_t *sc, int y)
{
    const float half = (float)CAM_HALF;
    const cam_ray_t *r = g_ray[c->eye] + y * CAM_W;
    bool any = false;
    int i, x;
    for (i = 0; i < (int)sc->n_obst; i++) {
        cam_obst_view_t *ov = &c->ob[i];
        float xa = 0.0f, xb = 0.0f, ta = 0.0f, tb = 0.0f, ba = 0.0f, bb = 0.0f, lo, hi;
        bool has_c, has_t, has_b, thin = false;
        int xs, xe, first = -1, last = -1, bf, bl;
        if (y < ov->y0 || y > ov->y1 || ov->x1 < ov->x0) continue;
        has_c = row_scan(c, sc, i, y, &first, &last);
        if (has_c) ends(c, sc, i, 0.0f, first, last, &xa, &xb);
        ov->c_row = y;
        ov->c_on = has_c;
        ov->c_first = first;
        ov->c_last = last;
        if (!has_c && ov->fine) {
            const float step = 1.0f / (float)CAM_FINE_SUB;
            float fa = 0.0f, fb = 0.0f, p;
            for (p = (float)ov->x0 - half + step * half; p < (float)ov->x1 + half; p += step) {
                if (hit_at(c, sc, i, p, 0.0f, NULL)) {
                    if (!thin) fa = p;
                    fb = p;
                    thin = true;
                }
            }
            if (thin) {
                xa = edge(c, sc, i, fa - step, fa, 0.0f, -1);
                xb = edge(c, sc, i, fb + step, fb, 0.0f, -1);
                has_c = true;
            }
        }
        /* the row's lower border; its upper border is the lower border of the row before */
        if (y < CAM_H - 1) {
            bf = first;
            bl = last;
            has_b = border_scan(c, sc, i, &bf, &bl);
            if (has_b) ends(c, sc, i, half, bf, bl, &ba, &bb);
        } else {
            has_b = has_c;
            ba = xa;
            bb = xb;
        }
        if (y == 0) {
            has_t = has_c;
            ta = xa;
            tb = xb;
        } else {
            has_t = (ov->p_row == y - 1) && ov->p_on;
            ta = ov->pa;
            tb = ov->pb;
        }
        ov->p_row = y;
        ov->p_on = has_b;
        ov->pa = ba;
        ov->pb = bb;
        if (!has_c && !has_t && !has_b) continue;
        if (!any) {
            for (x = 0; x < CAM_W; x++) {
                c->lay[LAY_FRONT][x].cov = c->lay[LAY_BACK][x].cov = 0.0f;
                c->lay[LAY_FRONT][x].t = c->lay[LAY_BACK][x].t = (float)CAM_T_SKY;
            }
            any = true;
        }
        lo = (float)CAM_W;
        hi = -1.0f;
        if (has_c) {
            lo = fminf(lo, xa);
            hi = fmaxf(hi, xb);
        }
        if (has_t) {
            lo = fminf(lo, ta);
            hi = fmaxf(hi, tb);
        }
        if (has_b) {
            lo = fminf(lo, ba);
            hi = fmaxf(hi, bb);
        }
        xs = (int)floorf(lo + half);
        xe = (int)floorf(hi + half);
        if (xs < 0) xs = 0;
        if (xe > CAM_W - 1) xe = CAM_W - 1;
        for (x = xs; x <= xe; x++) {
            const float ch = overlap(has_c, xa, xb, x);
            const bool met = !thin && x >= first && x <= last && c->span[x].cov > 0.0f;
            const bool top = has_t && (float)x >= ta && (float)x <= tb, bot = has_b && (float)x >= ba && (float)x <= bb;
            cam_layer_t n;
            cam_layer_t *f = &c->lay[LAY_FRONT][x], *b = &c->lay[LAY_BACK][x];
            cam_hit_t h;
            if (met) {
                n.cov = 1.0f;
                if (!top) n.cov -= edge_up(c, sc, i, x, -half, 0.0f, -1) + half;
                if (!bot) n.cov -= half - edge_up(c, sc, i, x, half, 0.0f, -1);
                n.cov *= ch;
                n.t = c->span[x].t;
                if (n.cov <= 0.0f || n.t >= c->tg[x]) continue; /* nothing of it, or behind the ground */
                n.rad = surface(c, sc, i, x, r[x].len, top, bot);
            } else {
                if (ch > 0.0f) {
                    /* the stretch ends inside this pixel, beside its centre */
                    n.cov = ch;
                    if (!hit_at(c, sc, i, (fmaxf(xa, (float)x - half) + fminf(xb, (float)x + half)) * half, 0.0f, &h)) continue;
                } else if (top) {
                    const float ye = edge_up(c, sc, i, x, 0.0f, -half, -1);
                    n.cov = (ye + half) * overlap(true, ta, tb, x);
                    if (!hit_at(c, sc, i, (float)x, (ye - half) * half, &h)) continue;
                } else if (bot) {
                    const float ye = edge_up(c, sc, i, x, 0.0f, half, -1);
                    n.cov = (half - ye) * overlap(true, ba, bb, x);
                    if (!hit_at(c, sc, i, (float)x, (ye + half) * half, &h)) continue;
                } else {
                    continue;
                }
                n.t = h.t;
                if (n.cov <= 0.0f || n.t >= c->tg[x]) continue;
                n.rad = concrete(c, &h, r[x].len);
            }
            if (n.cov > 1.0f) n.cov = 1.0f;
            n.ob = (uint8_t)(i + 1);
            if (n.t < f->t) {
                *b = *f;
                *f = n;
            } else if (n.t < b->t) {
                *b = n;
            } else {
                /* a third surface behind two: not drawn */
            }
        }
    }
    return any;
}

/** TE-CAM-L39: sky shall return the radiance of the sky along a ray: from the horizon's to the
    zenith's with the sine of the elevation, se / (se + CAM_SKY_K), seen through a layer of the
    air CAM_HAZE_DEPTH_M deep (in fog the whole sky has the horizon's radiance); under a cloud
    layer, the cloud base where the cloud texture is above the cover's threshold (CAM_CLOUD_SOFT
    wide), seen through the air; the horizon's radiance below the horizon. */
static float sky(const cam_ctx_t *c, float dn, float de, float dd, float len)
{
    const float se = -dd / len;
    float l = c->sky_hor;
    if (se > 0.0f) {
        /* above the horizon the sky is seen through the hazy layer over the aircraft */
        const float tr = fog(c->sigma * (float)CAM_HAZE_DEPTH_M / se);
        l += (c->sky_zen - c->sky_hor) * se / (se + (float)CAM_SKY_K) * tr;
    }
    if (c->deck && dd < -(float)CAM_DIR_EPS) {
        const float t = c->cloud_up / -dd, dist = t * len;
        const float n = tex(c->cld_n + t * dn, c->cld_e + t * de, dist * c->inv_f / se, (float)(1.0 / CAM_CLOUD_TEXEL_M));
        float cc = (n - c->cloud_thr) * (float)(1.0 / CAM_CLOUD_SOFT) + (float)CAM_HALF, tr = fog(c->sigma * dist);
        cc = (cc < 0.0f) ? 0.0f : ((cc > 1.0f) ? 1.0f : cc);
        l += (c->cloud_l - l) * cc;
        l = l * tr + c->sky_hor * (1.0f - tr);
    }
    return l;
}

/**
 * TE-CAM-L40: row_shade shall give each pixel of the row its radiance: the ground (albedo
 * CAM_GROUND_ALBEDO with a fine and a coarse fractal texture, filtered to the longer side of the
 * patch the pixel covers) seen through the air, the sky where the pixel is above the skyline, the
 * obstacle surfaces over them by the share they cover (nothing is worked out behind a surface
 * that covers the whole pixel), the sun's glare CAM_GLARE_K / (1 + (1 - cos angle) / CAM_GLARE_A0)
 * when it shines into the lens, and the lens vignetting; and, when asked, the distance along the
 * optical axis and what the pixel shows.
 */
static void row_shade(cam_ctx_t *c, int y, bool obst, float *rad, float *depth, uint8_t *id)
{
    const cam_ray_t *r = g_ray[c->eye] + y * CAM_W;
    int x, k;
    for (x = 0; x < CAM_W; x++) {
        const float dn = c->rn[CAM_RAY_MID][x], de = c->re[CAM_RAY_MID][x], dd = c->rd[CAM_RAY_MID][x], len = r[x].len, cg = c->cg[x];
        const bool solid = obst && c->lay[LAY_FRONT][x].cov >= 1.0f;
        float l = 0.0f, t_show = (float)CAM_T_SKY;
        uint8_t show = (uint8_t)CAM_ID_SKY;
        if (cg < 1.0f && !solid) l = sky(c, dn, de, dd, len);
        if (cg > 0.0f && !solid) {
            const float t = c->tg[x], dist = t * len;
            const float graze = (dd > (float)CAM_DIR_EPS) ? dd / len : (float)CAM_DIR_EPS;
            const float fp = dist * c->inv_f / ((graze > (float)CAM_INC_MIN) ? graze : (float)CAM_INC_MIN);
            const float tr = fog(c->sigma * dist);
            float alb = (float)CAM_GROUND_ALBEDO;
            if (tr > (float)CAM_FOG_SKIP) {
                alb *= 1.0f + (float)CAM_GROUND_TEX * tex(c->tex_n + t * dn, c->tex_e + t * de, fp, (float)(1.0 / CAM_TEX_TEXEL_M)) +
                       (float)CAM_GROUND_MACRO * tex(c->mac_e + t * de, c->mac_n + t * dn, fp, (float)(1.0 / CAM_MACRO_TEXEL_M));
                if (alb < (float)CAM_ALBEDO_MIN) alb = (float)CAM_ALBEDO_MIN;
            }
            l = (alb * tr + c->sky_hor * (1.0f - tr)) * cg + l * (1.0f - cg);
            if (cg >= (float)CAM_HALF) {
                t_show = t;
                show = (uint8_t)CAM_ID_GROUND;
            }
        }
        if (obst) {
            for (k = LAY_BACK; k >= LAY_FRONT; k--) {
                const cam_layer_t *h = &c->lay[k][x];
                if (h->cov > 0.0f) {
                    l += (h->rad - l) * h->cov;
                    if (h->cov >= (float)CAM_HALF) {
                        t_show = h->t;
                        show = (uint8_t)(CAM_ID_OBST + h->ob - 1);
                    }
                }
            }
        }
        if (c->glare) {
            const float a = 1.0f - (dn * c->sun[AX_X] + de * c->sun[AX_Y] + dd * c->sun[AX_Z]) / len;
            l += c->direct * (float)CAM_GLARE_K / (1.0f + a * (float)(1.0 / CAM_GLARE_A0));
        }
        rad[x] = l * r[x].vig;
        if (depth != NULL) depth[x] = t_show;
        if (id != NULL) id[x] = show;
    }
}

/* ---- One camera ------------------------------------------------------------------------------- */

/** TE-CAM-L41: wrap shall return a coordinate inside a texture's period, 0 .. period. */
static float wrap(double v, double period)
{
    return (float)(v - floor(v / period) * period);
}

/**
 * TE-CAM-L42: cam_render_begin shall prepare one camera's picture of a latched scene: the tables,
 * the camera's axes and height, its place inside the textures' periods, the air and the light,
 * whether the sun shines into the lens (above the horizon, within CAM_GLARE_MAX_DEG of the optical
 * axis and not behind an obstacle), the ground (the terrain map when the simulator has terrain,
 * else the flat ground's height) and the obstacles' places.
 */
void cam_render_begin(cam_ctx_t *c, const world_t *w, const cam_scene_t *sc, int eye)
{
    const cam_view_t *v = &sc->view[eye];
    cam_hit_t h;
    int i;
    tables();
    ray_table(eye, &sc->lens[eye]);
    c->eye = eye;
    for (i = 0; i < AX_N; i++) {
        c->x[i] = (float)v->r[i][AX_X];
        c->y[i] = (float)v->r[i][AX_Y];
        c->z[i] = (float)v->r[i][AX_Z];
        c->sun[i] = (float)sc->sun[i];
    }
    c->alt = (float)(-v->pos[AX_Z]);
    c->tex_n = wrap(v->pos[AX_X], CAM_TEX_TEXEL_M * CAM_TEX_SIZE);
    c->tex_e = wrap(v->pos[AX_Y], CAM_TEX_TEXEL_M * CAM_TEX_SIZE);
    c->mac_n = wrap(v->pos[AX_X], CAM_MACRO_TEXEL_M * CAM_TEX_SIZE);
    c->mac_e = wrap(v->pos[AX_Y], CAM_MACRO_TEXEL_M * CAM_TEX_SIZE);
    c->cld_n = wrap(v->pos[AX_X], CAM_CLOUD_TEXEL_M * CAM_TEX_SIZE);
    c->cld_e = wrap(v->pos[AX_Y], CAM_CLOUD_TEXEL_M * CAM_TEX_SIZE);
    c->inv_f = (float)(1.0 / sc->lens[eye].fx);
    c->sigma = (float)sc->sigma;
    c->sky_hor = (float)sc->sky_hor;
    c->sky_zen = (float)sc->sky_zen;
    c->cloud_l = (float)sc->cloud_l;
    c->cloud_thr = (float)cloud_threshold(sc->cover);
    c->cloud_up = (float)(sc->cloud_h + v->pos[AX_Z]);
    c->deck = sc->deck && c->cloud_up > (float)CAM_NEAR_M;
    c->sun_sin = (float)fmax(sin(sc->sun_el), CAM_SUN_SIN_MIN);
    c->direct = (float)sc->direct;
    c->terrain = terrain_active(&w->terrain);
    c->ground = 0.0f;
    obst_views(c, sc);
    c->glare = sc->direct > 0.0 && sc->sun_el > 0.0 &&
               (c->z[AX_X] * c->sun[AX_X] + c->z[AX_Y] * c->sun[AX_Y] + c->z[AX_Z] * c->sun[AX_Z]) > (float)cos(CAM_GLARE_MAX_DEG * PHYS_D2R);
    for (i = 0; c->glare && i < (int)sc->n_obst; i++) {
        if (obst_hit(c, sc, i, c->sun[AX_X], c->sun[AX_Y], c->sun[AX_Z], &h)) c->glare = false;
    }
    if (c->terrain) terrain_map(c, w, sc);
}

/** TE-CAM-L43: cam_render_rows shall draw rows y0 to y1 - 1 of the prepared camera: rays, ground,
    obstacles, radiance; CAM_W values a row into rad and, when given, depth and id. */
void cam_render_rows(cam_ctx_t *c, const cam_scene_t *sc, int y0, int y1, float *rad, float *depth, uint8_t *id)
{
    int y;
    for (y = y0; y < y1; y++) {
        const int k = (y - y0) * CAM_W;
        bool obst;
        row_rays(c, y);
        row_ground(c);
        obst = (sc->n_obst > 0u) && row_obstacles(c, sc, y);
        row_shade(c, y, obst, rad + k, (depth != NULL) ? depth + k : NULL, (id != NULL) ? id + k : NULL);
    }
}
