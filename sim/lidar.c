/**
 * @file lidar.c
 * @brief The simulated obstacle lidar (lidar.h). Test equipment, host only. Test-equipment
 *        requirements TE-LID-*: docs/design/night-sensing.md section 5.
 */
#include "lidar.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "azos_port_host.h"
#include "noise.h"
#include "phys_params.h"
#include "world.h"

/* The vision computer reads the scan through its HAL as the lidar gives it. */
AZOS_STATIC_ASSERT(((LID_COLS) == (int)HAL_VIS_LID_COLS) && ((LID_ROWS) == (int)HAL_VIS_LID_ROWS), lid_scan_size);

/** Command words: `lidar <verb> <mode>`. */
enum { LW_VERB = 1, LW_MODE, LW_FAULT_WORDS };

/** What a beam's echo came from (counts of the status message). */
enum { LK_GROUND = 0, LK_OBST, LK_WIRE, LK_RAIN, LK_COUNT };

/** Surfaces a beam can meet: ground, LID_OBST_SURFS obstacle surfaces, a wire, a rain drop. */
enum { LID_SURF_MAX = LK_COUNT - 1 + LID_OBST_SURFS };

static const char *const k_fault[LID_FAULT_COUNT] = { "none", "fail", "freeze", "bloom", "blind", "bit" };

/** One surface in a beam. */
typedef struct {
    double r;      /**< Range, m. */
    double f;      /**< Share of the beam it covers, 0..1. */
    double cosi;   /**< Cosine of incidence. */
    double rho;    /**< Reflectance. */
    uint8_t kind;  /**< LK_*. */
} lid_surf_t;

/** TE-LID-L01: find shall return the index of a word in a table, -1 when it is not there. */
static int find(const char *const *table, int n, const char *word)
{
    int i;
    for (i = 0; i < n; i++) {
        if (strcmp(table[i], word) == 0) return i;
    }
    return -1;
}

/** TE-LID-L02: sim_lidar_calib shall give the calibration record of the lidar as built: its scan,
    beam step, place, mounting errors, tilt and link budget (LID_*). */
void sim_lidar_calib(hal_vis_lid_cal_t *out)
{
    memset(out, 0, sizeof(*out));
    out->cols = (azos_u16)LID_COLS;
    out->rows = (azos_u16)LID_ROWS;
    out->step = (azos_f32)(LID_STEP_DEG * PHYS_D2R);
    out->pos[AX_X] = (azos_f32)LID_POS_X_M;
    out->pos[AX_Z] = (azos_f32)LID_POS_Z_M;
    out->rot[AX_X] = (azos_f32)(LID_ROT_X_DEG * PHYS_D2R);
    out->rot[AX_Y] = (azos_f32)(LID_ROT_Y_DEG * PHYS_D2R);
    out->rot[AX_Z] = (azos_f32)(LID_ROT_Z_DEG * PHYS_D2R);
    out->tilt = (azos_f32)(LID_TILT_DEG * PHYS_D2R);
    out->r0 = (azos_f32)LID_R0_M;
    out->rho_ref = (azos_f32)LID_RHO_REF;
    out->bg_k = (azos_f32)LID_BG_K;
}

/**
 * TE-LID-L03: sim_lidar_sigma shall return the extinction of the air at 1.55 um: the haze of the
 * visibility (Koschmieder, not below CAM_VIS_MIN_M) scaled by the wavelength ratio to the power
 * -q of the Kim model (q = LID_KIM_Q_HI above LID_KIM_VIS_HI_M, LID_KIM_A V + LID_KIM_B from 1 km,
 * V - LID_KIM_C above LID_KIM_VIS_LO_M, 0 below; V in km), plus the rain's extinction (the same
 * at every wavelength: CAM_RAIN_EXT times the rain) and a cloud's when the lidar is in it.
 */
double sim_lidar_sigma(double vis_m, double rain, bool in_cloud)
{
    const double v = (vis_m > CAM_VIS_MIN_M) ? vis_m : CAM_VIS_MIN_M;
    const double vk = v / LID_M_PER_KM;
    double q = 0.0;
    if (v > LID_KIM_VIS_HI_M) {
        q = LID_KIM_Q_HI;
    } else if (v > LID_M_PER_KM) {
        q = LID_KIM_A * vk + LID_KIM_B;
    } else if (v > LID_KIM_VIS_LO_M) {
        q = vk - LID_KIM_C;
    }
    return CAM_KOSCHMIEDER / v * pow(LID_LAMBDA_RATIO, -q) + CAM_RAIN_EXT * ((rain > 0.0) ? rain : 0.0) +
           (in_cloud ? CAM_KOSCHMIEDER / CAM_CLOUD_VIS_M : 0.0);
}

/** TE-LID-L04: beam_dir shall give the direction, in the lidar's axes (x right, y down, z along
    the boresight), of the place (row, column) of the scan, whole numbers at the beams' centres
    (hal_vis_lid_cal_t). */
static void beam_dir(double row, double col, double d[AX_N])
{
    const double st = LID_STEP_DEG * PHYS_D2R;
    const double a = (col - (LID_COLS - 1) * LID_HALF) * st;
    const double e = ((LID_ROWS - 1) * LID_HALF - row) * st;
    d[AX_X] = sin(a) * cos(e);
    d[AX_Y] = -sin(e);
    d[AX_Z] = cos(a) * cos(e);
}

/** TE-LID-L05: to_ned shall turn a direction from the lidar's axes to north, east and down. */
static void to_ned(const cam_view_t *v, const double s[AX_N], double n[AX_N])
{
    int i;
    for (i = 0; i < AX_N; i++) n[i] = v->r[i][AX_X] * s[AX_X] + v->r[i][AX_Y] * s[AX_Y] + v->r[i][AX_Z] * s[AX_Z];
}

/** TE-LID-L06: ground_gap shall return how far a point (north, east, down) is above the ground. */
static double ground_gap(const world_t *w, const double p[AX_N])
{
    return -p[AX_Z] - world_ground(w, p[AX_X], p[AX_Y]);
}

/**
 * TE-LID-L07: ground_hit shall find where a ray from the lidar meets the ground, from range t0 to
 * r_max: exactly on flat ground (no terrain), else by steps no longer than the height above the
 * ground over (the ray's descent plus LID_SLOPE_MAX), from LID_MARCH_MIN_M to LID_MARCH_MAX_M,
 * and LID_BISECT halvings of the last step. It returns the range (0: none) and the cosine of
 * incidence on the ground there.
 */
static double ground_hit(const world_t *w, const double o[AX_N], const double d[AX_N], double t0, double r_max, double *cosi)
{
    double t = t0, prev = t0, p[AX_N], gap;
    const double down = (d[AX_Z] > 0.0) ? d[AX_Z] : 0.0;
    int i, k;
    *cosi = 0.0;
    if (!terrain_active(&w->terrain)) {
        if (d[AX_Z] <= LID_DIR_EPS) return 0.0;
        t = (-world_ground(w, o[AX_X], o[AX_Y]) - o[AX_Z]) / d[AX_Z];
        if (t < t0 || t > r_max) return 0.0;
        *cosi = d[AX_Z];
        return t;
    }
    for (;;) {
        for (i = 0; i < AX_N; i++) p[i] = o[i] + t * d[i];
        gap = ground_gap(w, p);
        if (gap <= 0.0) break;
        prev = t;
        if (t >= r_max) return 0.0;
        gap /= down + LID_SLOPE_MAX;
        t += (gap < LID_MARCH_MIN_M) ? LID_MARCH_MIN_M : ((gap > LID_MARCH_MAX_M) ? LID_MARCH_MAX_M : gap);
        if (t > r_max) t = r_max;
    }
    if (t > prev) {
        double lo = prev, hi = t;
        for (k = 0; k < LID_BISECT; k++) {
            const double mid = LID_HALF * (lo + hi);
            for (i = 0; i < AX_N; i++) p[i] = o[i] + mid * d[i];
            if (ground_gap(w, p) > 0.0) lo = mid;
            else hi = mid;
        }
        t = hi;
    }
    {
        double dn = 0.0, de = 0.0, nl;
        for (i = 0; i < AX_N; i++) p[i] = o[i] + t * d[i];
        (void)terrain_sample(&w->terrain, p[AX_X], p[AX_Y], &dn, &de);
        /* normal (up positive): (-dn, -de, 1) in north, east, up; the ray's up part is -d[AX_Z] */
        nl = sqrt(dn * dn + de * de + 1.0);
        *cosi = fabs(-d[AX_X] * dn - d[AX_Y] * de - d[AX_Z]) / nl;
    }
    return t;
}

/** TE-LID-L27: slab shall narrow the range [t0, t1] of a ray to where it is within half of a
    face pair along one axis (origin org, direction dir along that axis), keeping in c0 the cosine
    of incidence on the face it enters by when that raises t0; false when the ray is parallel to
    the faces and outside them. */
static bool slab(double org, double dir, double half, double *t0, double *t1, double *c0)
{
    double ta, tb;
    if (fabs(dir) < LID_DIR_EPS) return fabs(org) <= half;
    ta = (-half - org) / dir;
    tb = (half - org) / dir;
    if (ta > tb) {
        const double s = ta;
        ta = tb;
        tb = s;
    }
    if (ta > *t0) {
        *t0 = ta;
        *c0 = fabs(dir);
    }
    if (tb < *t1) *t1 = tb;
    return true;
}

/**
 * TE-LID-L08: obst_hit shall find where a ray (origin and direction in north, east, down) enters
 * an obstacle that is a box between its bottom and top or a vertical cylinder: the range (false
 * when it misses or the obstacle is behind) and the cosine of incidence on the face it enters by.
 */
static bool obst_hit(const sim_obst_t *o, const double p[AX_N], const double d[AX_N], double *range, double *cosi)
{
    const double rn = p[AX_X] - o->n, re = p[AX_Y] - o->e;
    const double ou = rn * o->c + re * o->s, ov = re * o->c - rn * o->s, oz = -p[AX_Z];
    const double du = d[AX_X] * o->c + d[AX_Y] * o->s, dv = d[AX_Y] * o->c - d[AX_X] * o->s, dz = -d[AX_Z];
    double t0 = 0.0, t1 = LID_RANGE_MAX_M, ta, tb, c0 = 0.0;
    if (!slab(oz - LID_HALF * (o->top + o->bottom), dz, LID_HALF * (o->top - o->bottom), &t0, &t1, &c0)) return false;
    if (o->shape == (uint8_t)OBS_SHAPE_CYL) {
        const double r = o->half_len, a = du * du + dv * dv, hb = ou * du + ov * dv, cc = ou * ou + ov * ov - r * r;
        if (a < LID_DIR_EPS) {
            if (cc > 0.0) return false;
        } else {
            double disc = hb * hb - a * cc;
            if (disc < 0.0) return false;
            disc = sqrt(disc);
            ta = (-hb - disc) / a;
            tb = (-hb + disc) / a;
            if (ta > t0) {
                const double hu = ou + ta * du, hv = ov + ta * dv;
                t0 = ta;
                c0 = fabs(hu * du + hv * dv) / (r > LID_DIR_EPS ? r : LID_DIR_EPS);
            }
            if (tb < t1) t1 = tb;
        }
    } else if (!slab(ou, du, o->half_len, &t0, &t1, &c0) || !slab(ov, dv, o->half_wid, &t0, &t1, &c0)) {
        return false;
    }
    if (t1 < t0 || t0 <= 0.0) return false;
    *range = t0;
    *cosi = c0;
    return true;
}

/**
 * TE-LID-L09: wire_hit shall find whether a wire (OBS_SHAPE_WIRE: a conductor of diameter twice
 * its half width along its length, its axis halfway between its bottom and top) is in a beam of
 * width beam (rad) along a ray: the closest approach of the ray to the wire's axis (the place on
 * the axis kept within its length) ahead of the lidar and nearer the ray than half the beam's
 * width there plus the wire's radius. It gives the range and the share of the beam the wire
 * covers (its diameter over the beam's width at that range, at most 1).
 */
static bool wire_hit(const sim_obst_t *o, const double p[AX_N], const double d[AX_N], double beam, double *range, double *f)
{
    /* north, east, up */
    const double r[AX_N] = { p[AX_X] - o->n, p[AX_Y] - o->e, -p[AX_Z] - LID_HALF * (o->top + o->bottom) };
    const double D[AX_N] = { d[AX_X], d[AX_Y], -d[AX_Z] };
    const double W[AX_N] = { o->c, o->s, 0.0 };
    const double b = D[AX_X] * W[AX_X] + D[AX_Y] * W[AX_Y];
    const double d1 = D[AX_X] * r[AX_X] + D[AX_Y] * r[AX_Y] + D[AX_Z] * r[AX_Z];
    const double e1 = W[AX_X] * r[AX_X] + W[AX_Y] * r[AX_Y];
    const double den = 1.0 - b * b;
    double t, u, x[AX_N], dist, width;
    int i;
    if (den < LID_DIR_EPS) return false;
    t = (b * e1 - d1) / den;
    u = e1 + t * b;
    if (u > o->half_len) u = o->half_len;
    if (u < -o->half_len) u = -o->half_len;
    t = u * b - d1;
    if (t <= 0.0) return false;
    for (i = 0; i < AX_N; i++) x[i] = r[i] + t * D[i] - u * W[i];
    dist = sqrt(x[AX_X] * x[AX_X] + x[AX_Y] * x[AX_Y] + x[AX_Z] * x[AX_Z]);
    width = beam * t;
    if (dist > LID_HALF * width + o->half_wid) return false;
    *range = t;
    *f = (o->half_wid + o->half_wid) / width;
    if (*f > 1.0) *f = 1.0;
    return true;
}

/** TE-LID-L10: echo_db shall return how far above the detection threshold a surface's return is,
    dB: reflectance times cover times the cosine of incidence over the range squared, through
    the air both ways, against a LID_RHO_REF surface at LID_R0_M with the threshold raised by
    LID_BG_K times the background. */
static double echo_db(const lid_scene_t *sc, const lid_surf_t *s, double f)
{
    const double p = s->rho * f * s->cosi / (s->r * s->r) * exp(-LID_TWO * sc->sigma * s->r);
    const double thr = LID_RHO_REF / (LID_R0_M * LID_R0_M) * (1.0 + LID_BG_K * sc->bg);
    return (p > 0.0) ? LID_TEN * log10(p / thr) : -LID_SAT_DB;
}

/** TE-LID-L11: encode shall write an echo: its range in HAL_VIS_LID_LSB_M with the range noise
    (LID_RANGE_NOISE_M), and its strength code (LID_INT_PER_DB a dB, at most one below
    HAL_VIS_LID_AMP_SAT; HAL_VIS_LID_AMP_SAT from LID_SAT_DB). */
static void encode(hal_vis_echo_t *e, double r, double db, nz_rng_t *rng)
{
    double code = (r + LID_RANGE_NOISE_M * nz_gauss(rng)) / (double)HAL_VIS_LID_LSB_M + LID_HALF;
    double amp = db * LID_INT_PER_DB + LID_HALF;
    if (code < 1.0) code = 1.0;
    if (code > (double)UINT16_MAX) code = (double)UINT16_MAX;
    e->range = (azos_u16)code;
    if (amp < 0.0) amp = 0.0;
    if (amp > (double)(HAL_VIS_LID_AMP_SAT - 1u)) amp = (double)(HAL_VIS_LID_AMP_SAT - 1u);
    e->amp = (db >= LID_SAT_DB) ? (azos_u8)HAL_VIS_LID_AMP_SAT : (azos_u8)amp;
    e->spare = 0u;
}

/**
 * TE-LID-L12: scene_latch shall latch the scene of a scan at its sync: the lidar's place and axes
 * (cam_mount_view with its mounting as built), the obstacles of the world, the sun, the
 * background (the light on the ground of the cameras' scene), the extinction at 1.55 um
 * (sim_lidar_sigma, cloud when the cameras are in a layer), the rain, the farthest range a
 * surface could give an echo from, and for each obstacle the columns and rows of the scan it may
 * be seen in (its corners' places, one beam more on each side; the whole scan when a corner is
 * within LID_NEAR_Z_M of the lidar's plane; none for a wire, which is worked out exactly).
 */
static void scene_latch(world_t *w, lid_scene_t *sc)
{
    static cam_scene_t cs;
    const double pos[AX_N] = { LID_POS_X_M, 0.0, LID_POS_Z_M };
    const double rot[AX_N] = { LID_ROT_X_DEG * PHYS_D2R, LID_ROT_Y_DEG * PHYS_D2R, LID_ROT_Z_DEG * PHYS_D2R };
    const double st = LID_STEP_DEG * PHYS_D2R;
    const double cmin = cos((LID_COLS - 1) * LID_HALF * st);
    const double rho = (LID_RHO_CONCRETE > LID_RHO_GROUND) ? LID_RHO_CONCRETE : LID_RHO_GROUND;
    double in_cloud;
    int i, k;
    cam_scene_latch(w, NULL, &cs);
    memset(sc, 0, sizeof(*sc));
    cam_mount_view(w, pos, rot, LID_TILT_DEG * PHYS_D2R, &sc->view);
    sc->n_obst = cs.n_obst;
    memcpy(sc->obst, cs.obst, (size_t)sc->n_obst * sizeof(sc->obst[0]));
    for (i = 0; i < AX_N; i++) sc->sun[i] = cs.sun[i];
    sc->sun_el = cs.sun_el;
    sc->bg = cs.illum;
    sc->rain = cs.rain;
    in_cloud = (cs.cover >= CAM_CLOUD_IN_COVER && -sc->view.pos[AX_Z] >= cs.cloud_h) ? 1.0 : 0.0;
    sc->sigma = sim_lidar_sigma(w->env.vis, cs.rain, in_cloud > 0.0);
    sc->r_max = LID_R0_M * sqrt(rho / LID_RHO_REF / (1.0 + LID_BG_K * sc->bg));
    if (sc->r_max > LID_RANGE_MAX_M) sc->r_max = LID_RANGE_MAX_M;
    for (k = 0; k < sc->n_obst; k++) {
        const sim_obst_t *o = &sc->obst[k];
        double amin = LID_BIG, amax = -LID_BIG, vmin = LID_BIG, vmax = -LID_BIG;
        bool near = false;
        int ci, cj, cz;
        sc->ob_c0[k] = 0;
        sc->ob_c1[k] = -1;
        sc->ob_r0[k] = 0;
        sc->ob_r1[k] = -1;
        if (o->shape == (uint8_t)OBS_SHAPE_WIRE) continue;
        for (ci = -1; ci <= 1; ci += LID_CORNER_STEP) {
            for (cj = -1; cj <= 1; cj += LID_CORNER_STEP) {
                for (cz = 0; cz <= 1; cz++) {
                    const double hl = o->half_len, hw = (o->shape == (uint8_t)OBS_SHAPE_CYL) ? o->half_len : o->half_wid;
                    double ned[AX_N], pc[AX_N];
                    ned[AX_X] = o->n + ci * hl * o->c - cj * hw * o->s;
                    ned[AX_Y] = o->e + ci * hl * o->s + cj * hw * o->c;
                    ned[AX_Z] = -(cz ? o->top : o->bottom);
                    cam_view_point(&sc->view, ned, pc);
                    if (pc[AX_Z] < LID_NEAR_Z_M) {
                        near = true;
                    } else {
                        const double a = atan2(pc[AX_X], pc[AX_Z]), v = -pc[AX_Y] / pc[AX_Z];
                        if (a < amin) amin = a;
                        if (a > amax) amax = a;
                        if (v < vmin) vmin = v;
                        if (v > vmax) vmax = v;
                    }
                }
            }
        }
        if (near) {
            sc->ob_c1[k] = LID_COLS - 1;
            sc->ob_r1[k] = LID_ROWS - 1;
        } else {
            /* tan(elevation) = (-y / z) cos(azimuth): the cosine is between cmin and 1 */
            const double tlo = (vmin < vmin * cmin) ? vmin : vmin * cmin, thi = (vmax > vmax * cmin) ? vmax : vmax * cmin;
            const double c0 = amin / st + (LID_COLS - 1) * LID_HALF, c1 = amax / st + (LID_COLS - 1) * LID_HALF;
            const double r0 = (LID_ROWS - 1) * LID_HALF - atan(thi) / st, r1 = (LID_ROWS - 1) * LID_HALF - atan(tlo) / st;
            sc->ob_c0[k] = (int)floor(c0) - 1;
            sc->ob_c1[k] = (int)ceil(c1) + 1;
            sc->ob_r0[k] = (int)floor(r0) - 1;
            sc->ob_r1[k] = (int)ceil(r1) + 1;
        }
    }
}

/** TE-LID-L13: sun_in shall tell whether a beam looks within LID_SUN_DEG of the sun above the
    horizon (the sun fills the receiver: no echo). */
static bool sun_in(const lid_scene_t *sc, const double d[AX_N])
{
    return sc->sun_el > 0.0 &&
           d[AX_X] * sc->sun[AX_X] + d[AX_Y] * sc->sun[AX_Y] + d[AX_Z] * sc->sun[AX_Z] > cos(LID_SUN_DEG * PHYS_D2R);
}

/**
 * TE-LID-L14: beam_draw shall work out one beam: the ground on its central ray (from start), the
 * obstacles whose columns and rows hold it with LID_SUB x LID_SUB sub-rays (the nearest surface
 * and the sub-rays within LID_RES_M of it, then the nearest of the others with the rest), every
 * wire in it, and with a chance of LID_RAIN_P times the rain a rain drop between LID_RAIN_NEAR_M
 * and LID_RAIN_FAR_M. From the nearest surface on, each covers what it covers of what the nearer
 * ones leave (the ground all that is left; a drop hides nothing, and a drop behind surfaces that
 * leave nothing of the beam gives no echo); a surface nearer than
 * LID_RANGE_MIN_M or whose return is below the threshold (echo_db) gives no echo. In a beam that
 * looks at the sun (sun_in) only a surface that fills the beam in front of it gives an echo. The
 * first echo is the nearest given, the last the farthest. It returns the ground's range for the
 * next row up (0: none), and counts what the first echo came from.
 */
static double beam_draw(sim_lidar_t *l, const world_t *w, int row, int col, double start, nz_rng_t *rng)
{
    const lid_scene_t *sc = &l->scene;
    const double beam = LID_STEP_DEG * PHYS_D2R;
    hal_vis_beam_t *b = &l->beam[l->cur ^ 1u][row * LID_COLS + col];
    lid_surf_t s[LID_SURF_MAX];
    double ds[AX_N], d[AX_N], rg = 0.0, cg = 0.0, left = 1.0;
    int n = 0, k, i, j, first = -1, last = -1;
    double db[LID_SURF_MAX];
    bool glare;
    memset(b, 0, sizeof(*b));
    beam_dir(row, col, ds);
    to_ned(&sc->view, ds, d);
    glare = sun_in(sc, d);
    rg = ground_hit(w, sc->view.pos, d, start, sc->r_max, &cg);
    if (rg > 0.0) {
        s[n].r = rg;
        s[n].f = 1.0;
        s[n].cosi = cg;
        s[n].rho = LID_RHO_GROUND;
        s[n].kind = LK_GROUND;
        n++;
    }
    {
        double hr[LID_SUB * LID_SUB], hc[LID_SUB * LID_SUB];
        int nh = 0;
        for (i = 0; i < LID_SUB; i++) {
            for (j = 0; j < LID_SUB; j++) {
                double sub[AX_N], sd[AX_N], best = LID_BIG, bc = 0.0;
                bool any = false;
                for (k = 0; k < sc->n_obst; k++) {
                    double r, c;
                    if (col < sc->ob_c0[k] || col > sc->ob_c1[k] || row < sc->ob_r0[k] || row > sc->ob_r1[k]) continue;
                    if (!any) {
                        beam_dir(row + (j + LID_HALF) / LID_SUB - LID_HALF, col + (i + LID_HALF) / LID_SUB - LID_HALF, sub);
                        to_ned(&sc->view, sub, sd);
                        any = true;
                    }
                    if (obst_hit(&sc->obst[k], sc->view.pos, sd, &r, &c) && r < best) {
                        best = r;
                        bc = c;
                    }
                }
                if (!any) break;
                if (best < LID_BIG && (rg <= 0.0 || best < rg)) {
                    hr[nh] = best;
                    hc[nh] = bc;
                    nh++;
                }
            }
        }
        /* LID_OBST_SURFS obstacle surfaces: the nearest with the sub-rays near it, ..., the last with the rest */
        for (k = 0; k < LID_OBST_SURFS && nh > 0; k++) {
            double rmin = LID_BIG, csum = 0.0;
            int m = 0, q = 0;
            for (i = 0; i < nh; i++) {
                if (hr[i] < rmin) rmin = hr[i];
            }
            for (i = 0; i < nh; i++) {
                if (k == LID_OBST_SURFS - 1 || hr[i] <= rmin + LID_RES_M) {
                    csum += hc[i];
                    m++;
                } else {
                    hr[q] = hr[i];
                    hc[q] = hc[i];
                    q++;
                }
            }
            s[n].r = rmin;
            s[n].f = (double)m / (double)(LID_SUB * LID_SUB);
            s[n].cosi = csum / (double)m;
            s[n].rho = LID_RHO_CONCRETE;
            s[n].kind = LK_OBST;
            n++;
            nh = q;
        }
    }
    for (k = 0; k < sc->n_obst && n < LID_SURF_MAX - 1; k++) {
        double r, f;
        if (sc->obst[k].shape != (uint8_t)OBS_SHAPE_WIRE) continue;
        if (wire_hit(&sc->obst[k], sc->view.pos, d, beam, &r, &f) && r <= sc->r_max && (rg <= 0.0 || r < rg)) {
            s[n].r = r;
            s[n].f = f;
            s[n].cosi = 1.0;
            s[n].rho = LID_RHO_WIRE;
            s[n].kind = LK_WIRE;
            n++;
        }
    }
    if (sc->rain > 0.0 && nz_chance(rng, LID_RAIN_P * sc->rain)) {
        s[n].r = LID_RAIN_NEAR_M + (LID_RAIN_FAR_M - LID_RAIN_NEAR_M) * nz_uniform(rng);
        s[n].f = 1.0;
        s[n].cosi = 1.0;
        s[n].rho = LID_RAIN_RHO;
        s[n].kind = LK_RAIN;
        n++;
    }
    /* nearest first */
    for (i = 1; i < n; i++) {
        for (j = i; j > 0 && s[j].r < s[j - 1].r; j--) {
            const lid_surf_t t = s[j];
            s[j] = s[j - 1];
            s[j - 1] = t;
        }
    }
    for (i = 0; i < n; i++) {
        const double f = (s[i].kind == LK_RAIN) ? ((left > 0.0) ? s[i].f : 0.0) : ((s[i].f < left) ? s[i].f : left);
        const bool fills = (s[i].kind != LK_RAIN) && (f >= 1.0);
        db[i] = (f > 0.0 && s[i].r >= LID_RANGE_MIN_M && (fills || !glare)) ? echo_db(sc, &s[i], f) : -LID_SAT_DB;
        if (s[i].kind != LK_RAIN) left -= f;
        if (db[i] >= 0.0) {
            if (first < 0) first = i;
            last = i;
        }
    }
    if (first >= 0) {
        encode(&b->first, s[first].r, db[first], rng);
        if (last != first) encode(&b->last, s[last].r, db[last], rng);
        else b->last = b->first;
        l->n_echoes++;
        if (s[first].kind == LK_OBST) l->n_obst++;
        if (s[first].kind == LK_WIRE) l->n_wire++;
        if (s[first].kind == LK_RAIN) l->n_rain++;
    }
    return rg;
}

/** TE-LID-L15: draw_cols shall draw n columns of the scan in work from the next one, each from
    its bottom row up; over a terrain grid every row's ground search starts at LID_MARCH_REUSE
    times the ground range of the row below, and none is made above a row that met no ground. */
static void draw_cols(world_t *w, int n)
{
    sim_lidar_t *l = &w->lid;
    nz_rng_t rng;
    int c, r;
    for (c = l->col; c < l->col + n && c < LID_COLS; c++) {
        double prev = LID_RANGE_MIN_M;
        bool sky = false;
        nz_seed(&rng, nz_mix(nz_mix(LID_SEED, l->seq), (uint64_t)c));
        for (r = LID_ROWS - 1; r >= 0; r--) {
            const double g = beam_draw(l, w, r, c, sky ? l->scene.r_max : prev, &rng);
            if (!terrain_active(&w->terrain)) {
                /* flat ground: found exactly from any start */
            } else if (g > 0.0) {
                prev = LID_MARCH_REUSE * g;
                if (prev < LID_RANGE_MIN_M) prev = LID_RANGE_MIN_M;
            } else if (g == 0.0) {
                sky = true;
            }
        }
    }
    l->col = c;
}

/** TE-LID-L16: sync shall start a scan at a frame sync: count it, latch its scene and time, clear
    its counts and, for a frozen lidar, take the last scan's echoes instead of drawing. */
static void sync(world_t *w)
{
    sim_lidar_t *l = &w->lid;
    l->seq++;
    l->t_us = w->us;
    scene_latch(w, &l->scene);
    l->busy = true;
    l->phase = 0u;
    l->col = 0;
    l->n_echoes = 0u;
    l->n_obst = 0u;
    l->n_wire = 0u;
    l->n_rain = 0u;
    l->work_ms = 0.0;
    if (l->fault == (uint8_t)LID_FAULT_FREEZE && l->d_seq > 0u) {
        memcpy(l->beam[l->cur ^ 1u], l->beam[l->cur], sizeof(l->beam[0]));
        l->n_echoes = l->d_echoes;
        l->n_obst = l->d_obst;
        l->n_wire = l->d_wire;
        l->n_rain = l->d_rain;
        l->col = LID_COLS;
    }
}

/** TE-LID-L17: spoil shall apply a failure to the finished scan: bloom saturates every echo and
    copies it to the empty beams up to LID_BLOOM_SPREAD columns either side; blind puts the
    window's echo (LID_WINDOW_M, saturated) first in every beam, the beam's own first echo last in
    a share LID_BLIND_LEAK of them and the window's alone in the others. */
static void spoil(sim_lidar_t *l, nz_rng_t *rng)
{
    hal_vis_beam_t *s = l->beam[l->cur ^ 1u];
    int r, c, k;
    if (l->fault == (uint8_t)LID_FAULT_BLOOM) {
        static hal_vis_beam_t src[LID_ROWS * LID_COLS];
        memcpy(src, s, sizeof(src));
        for (r = 0; r < LID_ROWS; r++) {
            for (c = 0; c < LID_COLS; c++) {
                const hal_vis_beam_t *b = &src[r * LID_COLS + c];
                if (b->first.range == 0u) continue;
                for (k = -LID_BLOOM_SPREAD; k <= LID_BLOOM_SPREAD; k++) {
                    hal_vis_beam_t *t = &s[r * LID_COLS + c + k];
                    if (c + k < 0 || c + k >= LID_COLS) continue;
                    if (k == 0 || t->first.range == 0u) {
                        *t = *b;
                        t->first.amp = (azos_u8)HAL_VIS_LID_AMP_SAT;
                        t->last.amp = (azos_u8)HAL_VIS_LID_AMP_SAT;
                    }
                }
            }
        }
    } else if (l->fault == (uint8_t)LID_FAULT_BLIND) {
        hal_vis_echo_t win;
        win.range = (azos_u16)(LID_WINDOW_M / (double)HAL_VIS_LID_LSB_M + LID_HALF);
        win.amp = (azos_u8)HAL_VIS_LID_AMP_SAT;
        win.spare = 0u;
        for (k = 0; k < LID_ROWS * LID_COLS; k++) {
            const hal_vis_echo_t own = s[k].first;
            s[k].first = win;
            s[k].last = (own.range > 0u && nz_chance(rng, LID_BLIND_LEAK)) ? own : win;
        }
    }
}

/** TE-LID-L18: deliver shall end the scan in work: apply the failure (spoil), make it the
    delivered one with its counter, sync time, measured extinction (with an error of LID_EXT_ERR,
    one sigma), background, test result (a failure with `bit`), whether it came (not with `fail`)
    and its counts. */
static void deliver(world_t *w)
{
    sim_lidar_t *l = &w->lid;
    nz_rng_t rng;
    nz_seed(&rng, nz_mix(LID_SEED, ~(uint64_t)l->seq));
    spoil(l, &rng);
    l->cur ^= 1u;
    l->busy = false;
    l->d_seq = l->seq;
    l->d_t_us = l->t_us;
    l->d_sigma = l->scene.sigma * (1.0 + LID_EXT_ERR * nz_gauss(&rng));
    if (l->d_sigma < 0.0) l->d_sigma = 0.0;
    l->d_bg = l->scene.bg;
    l->d_bit = (l->fault == (uint8_t)LID_FAULT_BIT) ? 1u : 0u;
    l->d_valid = l->fault != (uint8_t)LID_FAULT_FAIL;
    l->d_echoes = l->n_echoes;
    l->d_obst = l->n_obst;
    l->d_wire = l->n_wire;
    l->d_rain = l->n_rain;
    l->scan_ms = l->work_ms;
}

/** TE-LID-L19: sim_lidar_init shall leave the lidar switched on, unpowered, without a failure. */
void sim_lidar_init(sim_lidar_t *l)
{
    memset(l, 0, sizeof(*l));
    l->enabled = true;
}

/** TE-LID-L20: sim_lidar_restart shall end any scan in work and forget the delivered one. */
void sim_lidar_restart(world_t *w)
{
    sim_lidar_t *l = &w->lid;
    l->busy = false;
    l->phase = 0u;
    l->col = 0;
    l->seq = 0u;
    l->d_seq = 0u;
    l->d_valid = false;
}

/**
 * TE-LID-L21: sim_lidar_step shall power the lidar while it is switched on and the vision
 * computer is (restarting it at each power-on); for a powered lidar start a scan every
 * LID_PERIOD_STEPS steps, on the cameras' frame syncs, draw LID_COLS_PER_STEP columns of the scan
 * in work a step and deliver it LID_LATENCY_STEPS after its sync.
 */
void sim_lidar_step(world_t *w)
{
    sim_lidar_t *l = &w->lid;
    const bool on = l->enabled && w->vis.on;
    if (on != l->on) {
        l->on = on;
        sim_lidar_restart(w);
    }
    if (!l->on) return;
    if (l->busy) {
        const uint32_t t0 = azos_port_host_cpu_us();
        if (l->col < LID_COLS) draw_cols(w, LID_COLS_PER_STEP);
        l->phase++;
        l->work_ms += (double)(uint32_t)(azos_port_host_cpu_us() - t0) / (double)PHYS_US_PER_MS;
        if (l->phase >= (uint32_t)LID_LATENCY_STEPS) {
            if (l->col < LID_COLS) draw_cols(w, LID_COLS - l->col);
            deliver(w);
        }
    }
    if (!l->busy && (w->steps % (uint64_t)LID_PERIOD_STEPS) == 0u) sync(w);
}

/** TE-LID-L22: sim_lidar_capture shall take a whole scan now and deliver it, whatever the power. */
void sim_lidar_capture(world_t *w)
{
    sync(w);
    draw_cols(w, LID_COLS);
    deliver(w);
}

/** TE-LID-L23: sim_lidar_command shall run `lidar on|off` and `lidar fault
    none|fail|freeze|bloom|blind|bit`, report each in an event and refuse anything else, changing
    nothing. */
bool sim_lidar_command(world_t *w, char **tok, int n)
{
    sim_lidar_t *l = &w->lid;
    if (n == LW_MODE && (strcmp(tok[LW_VERB], "on") == 0 || strcmp(tok[LW_VERB], "off") == 0)) {
        const bool en = strcmp(tok[LW_VERB], "on") == 0;
        if (en != l->enabled) {
            l->enabled = en;
            world_event(w, en ? "INFO" : "WARN", "Obstacle lidar switched %s", en ? "on" : "off");
        }
        return true;
    }
    if (n == LW_FAULT_WORDS && strcmp(tok[LW_VERB], "fault") == 0) {
        const int m = find(k_fault, LID_FAULT_COUNT, tok[LW_MODE]);
        if (m < 0) return false;
        l->fault = (uint8_t)m;
        world_event(w, (m == LID_FAULT_NONE) ? "INFO" : "WARN", "Obstacle lidar: %s", (m == LID_FAULT_NONE) ? "failure removed" : k_fault[m]);
        return true;
    }
    return false;
}

/** TE-LID-L24: sim_lidar_fault_clear shall remove the injected failure and switch the lidar on. */
void sim_lidar_fault_clear(world_t *w)
{
    w->lid.fault = (uint8_t)LID_FAULT_NONE;
    w->lid.enabled = true;
}

/** TE-LID-L25: sim_lidar_fault_text shall write the command of the injected failure, or `lidar
    off` for a lidar switched off; false when it has neither. */
bool sim_lidar_fault_text(const world_t *w, char *out, size_t size)
{
    const sim_lidar_t *l = &w->lid;
    if (!l->enabled) {
        snprintf(out, size, "lidar off");
        return true;
    }
    if (l->fault == (uint8_t)LID_FAULT_NONE || l->fault >= (uint8_t)LID_FAULT_COUNT) return false;
    snprintf(out, size, "lidar fault %s", k_fault[l->fault]);
    return true;
}

/** TE-LID-L26: sim_lidar_json shall write the lidar object of the status message
    (docs/icd/ground-station-protocol.md), an empty object when it does not fit. */
size_t sim_lidar_json(const world_t *w, char *out, size_t size)
{
    const sim_lidar_t *l = &w->lid;
    int k = snprintf(out, size,
                     "{\"enabled\":%s,\"on\":%s,\"cols\":%d,\"rows\":%d,\"step_deg\":%.3f,\"hz\":%.2f,\"seq\":%u,\"t\":%.3f,"
                     "\"valid\":%s,\"fault\":\"%s\",\"bit\":%u,\"sigma\":%.6f,\"bg\":%.3f,\"echoes\":%u,\"obst\":%u,"
                     "\"wire\":%u,\"rain\":%u,\"scan_ms\":%.2f}",
                     l->enabled ? "true" : "false", l->on ? "true" : "false", LID_COLS, LID_ROWS, LID_STEP_DEG,
                     (double)WORLD_STEPS_PER_S / LID_PERIOD_STEPS, (unsigned)l->d_seq,
                     ((double)l->d_t_us / (double)PHYS_US_PER_MS - (double)w->epoch_ms) / PHYS_MS_PER_S,
                     (l->d_seq > 0u && l->d_valid) ? "true" : "false", k_fault[(l->fault < LID_FAULT_COUNT) ? l->fault : LID_FAULT_NONE],
                     (unsigned)l->d_bit, l->d_sigma, l->d_bg, (unsigned)l->d_echoes, (unsigned)l->d_obst, (unsigned)l->d_wire,
                     (unsigned)l->d_rain, l->scan_ms);
    if (k < 0 || (size_t)k >= size) {
        k = snprintf(out, size, "{}");
        if (k < 0 || (size_t)k >= size) return 0u;
    }
    return (size_t)k;
}
