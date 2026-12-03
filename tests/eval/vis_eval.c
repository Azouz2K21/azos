/**
 * @file vis_eval.c
 * @brief Evaluation of the vision computer's obstacle detection on rendered pictures with known
 *        truth (`make vision-eval`). The pipeline (apps/vision) runs on the simulator's camera
 *        pictures (sim/camera.c) with the navigation of source 1 as the simulated unit gives it
 *        (its attitude, heading and position errors); every picture is worked whole, so the
 *        figures are those of the picture's exposure (the reports reach the lanes about
 *        VIS_EVAL_DELAY_S later). It prints, as Markdown (docs/design/vision.md section 9):
 *
 *        1. detection range against obstacle size, speed, weather and light: approaches along
 *           the obstacle's line from 450 m, 30 m above flat ground;
 *        2. position and size errors of the reported box against the truth, by range;
 *        3. false detections per flight hour: flights without obstacles over flat ground and over
 *           hills, in several lights and weathers, turning and climbing;
 *        4. processing time: per picture and per release of the step processes, against the
 *           schedule's budget;
 *        5. what the lanes believe: the lanes' own code (apps/fcs/src/fcs_vis.c) run on the
 *           reports of the runs above as one lane alone would, four FMS steps a picture, against
 *           the rule before HLR-FCS-310 (3 pictures over 300 ms) counted alongside; and obstacles
 *           appearing close ahead (docs/design/sensed-obstacles.md section 9).
 *
 * Test equipment, host only. `vis_eval --quick` runs a shorter set (a smoke run); `--verbose`
 * also prints every false detection and the time of each stage.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "camera.h"
#include "commands.h"
#include "fcs_types.h"
#include "fcs_vis.h"
#include "terrain.h"
#include "vis_app.h"
#include "vis_icd.h"
#include "vis_pipe.h"
#include "world.h"

/* Two clocks: the wall clock, and this thread's own processor time, which leaves out the time
 * the operating system gave to other programs (the computer is shared). On Windows the thread's
 * time is its cycle count, turned into seconds with the cycle rate measured at the start. */
#ifdef _WIN32
#include <windows.h>
static double now_s(void)
{
    LARGE_INTEGER f, c;
    QueryPerformanceFrequency(&f);
    QueryPerformanceCounter(&c);
    return (double)c.QuadPart / (double)f.QuadPart;
}
static double g_cyc_per_s;
static double cycles(void)
{
    ULONG64 c = 0u;
    (void)QueryThreadCycleTime(GetCurrentThread(), &c);
    return (double)c;
}
static double cpu_s(void)
{
    return cycles() / g_cyc_per_s;
}
/** The cycle rate: the largest ratio of thread cycles to wall time over a few short busy loops
 *  (a loop the thread was taken off the processor during gives a smaller one). */
static void cpu_clock_init(void)
{
    int k;
    volatile double x = 0.0;
    g_cyc_per_s = 0.0;
    for (k = 0; k < 10; k++) {
        double t0 = now_s(), c0 = cycles(), r;
        while (now_s() - t0 < 0.02) x += 1.0;
        r = (cycles() - c0) / (now_s() - t0);
        if (r > g_cyc_per_s) g_cyc_per_s = r;
    }
}
#else
#include <time.h>
static double now_s(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec + 1e-9 * (double)t.tv_nsec;
}
static double cpu_s(void)
{
    struct timespec t;
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
    return (double)t.tv_sec + 1e-9 * (double)t.tv_nsec;
}
static void cpu_clock_init(void)
{
}
#endif

#define PI 3.14159265358979323846
#define D2R (PI / 180.0)
/** Exposure to report at the lanes: camera latency, one picture's work, the report period. */
#define VIS_EVAL_DELAY_S 0.19
#define PICTURE_S 0.1
#define START_RANGE_M 700.0
#define HEIGHT_M 30.0
#define RANGE_BINS 4
#define BIN_M 100.0
#define MAX_SAMPLES 200000

static world_t W;
static vis_pipe_t P;
static int g_quick;
static int g_verbose;
static int g_fa_only;
static int g_fa_pick = -1; /* --flight k: only that flight of section 3 */

/* ---- Timing ----------------------------------------------------------------------------------- */

static double g_pic_s[MAX_SAMPLES];
static int g_pic_n;
static double g_step_max_s, g_step_sum_s;
static long g_steps;
static azos_u32 g_units_max;
static double g_step_hist[8]; /* releases above 100, 200, 300, 400, 500 us ... (thread time) */
static double g_wall_max_s, g_wall_over;
static double g_pic_cpu_s[MAX_SAMPLES];
static long g_outcomes[VIS_OUT_PLACE + 1]; /* pictures by outcome, counted since the last reset */
static double g_stage_max[VIS_ST_COUNT], g_stage_sum[VIS_ST_COUNT];
static long g_stage_n[VIS_ST_COUNT], g_stage_over[VIS_ST_COUNT];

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

static void cmd(const char *c)
{
    if (!sim_command(&W, c)) fprintf(stderr, "vis_eval: command refused: %s\n", c);
}

/** A new world in a condition (clear, rain, dusk, haze, night-ish overcast) and the pipeline ready. */
static void scene(const char *cond)
{
    hal_vis_calib_t c[HAL_VIS_EYES];
    world_init(&W, "");
    cmd("cam on");
    cmd("env cloud 1500 0");
    if (strcmp(cond, "rain") == 0) {
        cmd("env cloud 600 0.9");
        cmd("env rain 1");
        cmd("env vis 4000");
    } else if (strcmp(cond, "sunset") == 0) {
        cmd("env time 19.0");
    } else if (strcmp(cond, "dusk") == 0) {
        cmd("env time 19.6");
    } else if (strcmp(cond, "haze") == 0) {
        cmd("env vis 1500");
    } else if (strcmp(cond, "overcast") == 0) {
        cmd("env cloud 300 1");
    }
    calib_of(CAM_LEFT, &c[HAL_VIS_LEFT]);
    calib_of(CAM_RIGHT, &c[HAL_VIS_RIGHT]);
    if (!vis_pipe_init(&P, c)) {
        fprintf(stderr, "vis_eval: the calibration was refused\n");
        exit(2);
    }
}

/** The 60 m hills of the camera tests (tests/unit/test_camera.c), 500 m grid over 40 km. */
static void hills(void)
{
    enum { N = 81 };
    static float h[N * N];
    int i, j;
    for (j = 0; j < N; j++) {
        for (i = 0; i < N; i++) h[j * N + i] = (float)(60.0 * sin(0.37 * i) * cos(0.23 * j) + 3.0 * i);
    }
    (void)terrain_set(&W.terrain, N, N, 500.0, -20000.0, -20000.0, h);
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

/** The fix as navigation source 1 of the simulated unit gives it (sim/vision_unit.c). */
static void fix_of(vis_fix_t *f)
{
    static const double roll[HAL_VIS_NAV_SOURCES] = SVU_ROLL_BIAS_DEG;
    static const double pitch[HAL_VIS_NAV_SOURCES] = SVU_PITCH_BIAS_DEG;
    static const double hdg[HAL_VIS_NAV_SOURCES] = SVU_HDG_BIAS_DEG;
    static const double en[HAL_VIS_NAV_SOURCES] = SVU_GNSS_ERR_N_M;
    static const double ee[HAL_VIS_NAV_SOURCES] = SVU_GNSS_ERR_E_M;
    double psi = fmod(W.heli.psi + W.geo_conv + hdg[0] * D2R + 4.0 * PI, 2.0 * PI);
    memset(f, 0, sizeof(*f));
    f->phi = (float)(W.heli.phi + roll[0] * D2R);
    f->theta = (float)(W.heli.theta + pitch[0] * D2R);
    f->psi = (float)psi;
    f->pos = world_geo(&W, W.heli.pos[AX_X] + en[0], W.heli.pos[AX_Y] + ee[0]);
    f->alt = (float)(W.geo_elev - W.heli.pos[AX_Z]);
    f->height = (float)(-W.heli.pos[AX_Z] - world_ground(&W, W.heli.pos[AX_X], W.heli.pos[AX_Y]));
    f->valid = AZOS_TRUE;
}

/** Render a pair and work it whole, timing the picture and every release (the thread's own
 *  processor time; the wall clock for the largest release only). */
static uint8_t picture(void)
{
    const cam_frame_t *f;
    vis_fix_t fix;
    double t0, t1, c0;
    sim_camera_capture(&W, NULL, NULL);
    f = sim_camera_frame(&W);
    fix_of(&fix);
    vis_pipe_start(&P, f->px[CAM_LEFT], f->px[CAM_RIGHT], &fix);
    t0 = now_s();
    c0 = cpu_s();
    while (P.stage != (azos_u8)VIS_ST_IDLE) {
        double a = now_s(), ac = cpu_s(), d, dw;
        int k;
        azos_u8 st = P.stage;
        if (P.units > 4u * VIS_STEPS * 16u) {
            fprintf(stderr, "vis_eval: a picture did not end after %u releases (stage %u)\n", (unsigned)P.units, (unsigned)st);
            exit(3);
        }
        (void)vis_pipe_step(&P);
        d = cpu_s() - ac;
        dw = now_s() - a;
        if (dw > g_wall_max_s) g_wall_max_s = dw;
        if (dw > (double)VIS_BUDGET_STEP_US * 1e-6) g_wall_over += 1.0;
        if (st < (azos_u8)VIS_ST_COUNT) {
            g_stage_n[st]++;
            g_stage_sum[st] += d;
            if (d > g_stage_max[st]) g_stage_max[st] = d;
            if (d > (double)VIS_BUDGET_STEP_US * 1e-6) g_stage_over[st]++;
        }
        g_step_sum_s += d;
        g_steps++;
        if (d > g_step_max_s) g_step_max_s = d;
        for (k = 0; k < 8; k++) {
            if (d > (k + 1) * 100e-6) g_step_hist[k] += 1.0;
        }
    }
    t1 = now_s();
    if (g_pic_n < MAX_SAMPLES) {
        g_pic_cpu_s[g_pic_n] = cpu_s() - c0;
        g_pic_s[g_pic_n++] = t1 - t0;
    }
    if (P.units_last > g_units_max) g_units_max = P.units_last;
    if (P.outcome <= (azos_u8)VIS_OUT_PLACE) g_outcomes[P.outcome]++;
    return P.outcome;
}

static void warm(void)
{
    int k = 0;
    while (k++ < 40 && picture() == (azos_u8)VIS_OUT_PLACE) {
    }
}

static int cmp_d(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return (x < y) ? -1 : (x > y);
}

/** The q-quantile of n values (sorted in place). */
static double quant(double *v, int n, double q)
{
    int i;
    if (n <= 0) return NAN;
    qsort(v, (size_t)n, sizeof(double), cmp_d);
    i = (int)floor(q * (n - 1) + 0.5);
    return v[i];
}

/* ---- Reported boxes against the truth ----------------------------------------------------------- */

/** Extents of a reported box in the simulator's frame: north and east, smallest and largest. */
static void box_extent(const hal_vis_obst_t *o, double *n0, double *n1, double *e0, double *e1)
{
    double n, e, a = (double)o->hdg_deg * D2R - W.geo_conv;
    double ca = cos(a), sa = sin(a);
    double hn = fabs(o->half_len * ca) + fabs(o->half_wid * sa);
    double he = fabs(o->half_len * sa) + fabs(o->half_wid * ca);
    world_geo_local(&W, (double)o->pos.lat * SVU_DEG_PER_CODE, (double)o->pos.lon * SVU_DEG_PER_CODE, &n, &e);
    *n0 = n - hn;
    *n1 = n + hn;
    *e0 = e - he;
    *e1 = e + he;
}

/* ---- The lanes ---------------------------------------------------------------------------------- */

typedef struct {
    const char *name;
    const char *add; /* `obs add` arguments, the obstacle centred at north 0 */
    double half_e;   /* its half extent east (along the approach), m */
    double half_n;   /* its half extent north (across), m */
    double height;   /* above the ground, m */
} target_t;

/* One lane's vision use (fcs_vis.c) fed with the reports, and the rule before HLR-FCS-310 counted
 * per identity alongside: an identity believed once in 3 pictures over 300 ms, forgotten after
 * 1 s unseen (FVS_CONFIRM_N, FVS_CONFIRM_MS, FVS_DROP_MS). */
static fcs_vis_t g_ln;
static azos_u32 g_ln_count, g_ln_frames, g_ln_pic;
static int g_old_first[256], g_old_last[256], g_old_n[256];
static uint8_t g_old_yes[256]; /* believed by the rule before */
static uint8_t g_new_yes[256]; /* believed by the lanes' code */
static uint8_t g_close[256];   /* the lanes found it much nearer than expected */
static uint8_t g_conf_seq[256][12]; /* --verbose: the confidence of a close one, picture by picture */
static int g_conf_n[256];

static void lanes_reset(void)
{
    int i;
    fcs_vis_init(&g_ln);
    g_ln_count = 0u;
    g_ln_frames = 0u;
    g_ln_pic = 0u;
    for (i = 0; i < 256; i++) {
        g_old_first[i] = -1;
        g_old_last[i] = -1;
        g_old_n[i] = 0;
    }
    memset(g_old_yes, 0, sizeof(g_old_yes));
    memset(g_new_yes, 0, sizeof(g_new_yes));
    memset(g_close, 0, sizeof(g_close));
    memset(g_conf_n, 0, sizeof(g_conf_n));
}

/** One picture's obstacles through the lane (a valid report, 50 ms old), the navigation the true
 *  pose at a ground speed along the heading; then the rule before for the identities the lane
 *  follows (an implausible one it refuses is not followed). */
static void lanes_feed(const hal_vis_obst_t *out, azos_u8 n, double speed)
{
    hal_vis_report_t r;
    azos_u8 buf[HAL_VIS_RPT_MAX_BYTES];
    fcs_vis_nav_t nav;
    fcs_vis_msg_t m;
    azos_u16 len;
    double hdg = W.heli.psi + W.geo_conv;
    int k = (int)++g_ln_pic, st;
    azos_u8 i;
    azos_u32 t;
    memset(&r, 0, sizeof(r));
    r.version = (azos_u8)HAL_VIS_RPT_VERSION;
    r.status = (azos_u8)(HAL_VIS_ST_CAM_L | HAL_VIS_ST_CAM_R | HAL_VIS_ST_ALIGN | HAL_VIS_ST_NAV | HAL_VIS_ST_PACE |
                         HAL_VIS_ST_VALID);
    r.n = n;
    r.count = ++g_ln_count;
    r.seq = g_ln_pic;
    r.t_ms = g_ln_pic * 100u;
    r.age_ms = 50u;
    for (i = 0u; i < n; i++) r.obst[i] = out[i];
    r.crc = vis_icd_crc(&r);
    len = vis_icd_encode(&r, buf, (azos_u16)sizeof(buf));
    memset(&nav, 0, sizeof(nav));
    nav.pos_ok = AZOS_TRUE;
    nav.pos = world_geo(&W, W.heli.pos[AX_X], W.heli.pos[AX_Y]);
    nav.vn = (float)(speed * cos(hdg));
    nav.ve = (float)(speed * sin(hdg));
    nav.alt_ok = AZOS_TRUE;
    nav.alt = (float)(W.geo_elev - W.heli.pos[AX_Z]);
    nav.gnd_ok = AZOS_TRUE;
    nav.gnd = (float)(W.geo_elev + world_ground(&W, W.heli.pos[AX_X], W.heli.pos[AX_Y]));
    nav.hdg_ok = AZOS_TRUE;
    nav.hdg = (float)hdg;
    for (st = 0; st < 4; st++) {
        if (st == 0) g_ln_frames++;
        fcs_vis_link(&g_ln, st == 0, buf, len, g_ln_frames, 0u);
        fcs_vis_step(&g_ln, 0u, &nav);
        fcs_vis_offer(&g_ln, 0u, (azos_u8)LS_OPERATE, &m);
    }
    for (t = 0u; t < FVS_TRK_MAX; t++) {
        const fcs_vis_trk_t *tk = &g_ln.trk[t];
        if (tk->id == 0u) continue;
        if (tk->box != 0u) g_new_yes[tk->id] = 1u;
        if (tk->close != 0u) g_close[tk->id] = 1u;
    }
    for (i = 0u; i < n; i++) {
        int id = out[i].id, followed = 0;
        for (t = 0u; t < FVS_TRK_MAX; t++) {
            if (g_ln.trk[t].id == (azos_u8)id) followed = 1;
        }
        if (!followed) continue;
        if (g_old_first[id] < 0 || (k - g_old_last[id]) * 100 >= (int)FVS_DROP_MS) {
            g_old_first[id] = k;
            g_old_n[id] = 0;
        }
        g_old_n[id]++;
        g_old_last[id] = k;
        if (g_old_n[id] >= (int)FVS_CONFIRM_N && (k - g_old_first[id]) * 100 >= (int)FVS_CONFIRM_MS) g_old_yes[id] = 1u;
        if (g_close[id] && g_conf_n[id] < 12) g_conf_seq[id][g_conf_n[id]++] = out[i].conf;
    }
}

/** Whether a kept box of the lane is the target of an approach (is_target, below). */
static int is_target(const target_t *t, const hal_vis_obst_t *o, double range);
static int lane_on_target(const target_t *t, double range)
{
    azos_u8 i;
    for (i = 0u; i < g_ln.set.n; i++) {
        const fcs_vis_box_t *b = &g_ln.set.box[i];
        hal_vis_obst_t o;
        memset(&o, 0, sizeof(o));
        o.pos = b->pos;
        o.half_len = b->half_len;
        o.half_wid = b->half_wid;
        o.hdg_deg = b->hdg_deg;
        o.top = b->top;
        if (is_target(t, &o, range)) return 1;
    }
    return 0;
}

/** Whether the rule before believes an identity on the target of this picture. */
static int old_on_target(const target_t *t, const hal_vis_obst_t *out, azos_u8 n, double range)
{
    azos_u8 i;
    for (i = 0u; i < n; i++) {
        if (g_old_yes[out[i].id] && is_target(t, &out[i], range)) return 1;
    }
    return 0;
}

/* ---- 1 and 2: approaches ---------------------------------------------------------------------- */

static const target_t k_targets[] = {
    { "mast 1 m, 40 m high", "cyl n=0 e=%.1f r=0.5 height=40", 0.5, 0.5, 40.0 },
    { "tower 6 m, 50 m high", "cyl n=0 e=%.1f r=3 height=50", 3.0, 3.0, 50.0 },
    { "building 20 m, 30 m high", "block n=0 e=%.1f len=20 wid=20 height=30", 10.0, 10.0, 30.0 },
    { "wall 100 m, 40 m high", "block n=0 e=%.1f len=100 wid=4 height=40", 2.0, 50.0, 40.0 },
};
static const double k_speeds[] = { 10.0, 30.0, 50.0 };
static const char *const k_conds[] = { "clear", "rain", "haze", "sunset", "dusk" };
#define N_TARGETS ((int)(sizeof(k_targets) / sizeof(k_targets[0])))
#define N_SPEEDS ((int)(sizeof(k_speeds) / sizeof(k_speeds[0])))
#define N_CONDS ((int)(sizeof(k_conds) / sizeof(k_conds[0])))

static double g_det[N_TARGETS][N_SPEEDS][N_CONDS], g_det_map[N_TARGETS][N_SPEEDS][N_CONDS];
/* the range at which the lanes believe the target: their code, the rule before (0: never) */
static double g_ln_new[N_TARGETS][N_SPEEDS][N_CONDS], g_ln_old[N_TARGETS][N_SPEEDS][N_CONDS];
static double g_ln_r_new, g_ln_r_old;
/* errors by target and range bin: near face (signed, + = beyond the truth), centre across, width,
 * top */
#define ERR_MAX 6000
static double g_face[N_TARGETS][RANGE_BINS][ERR_MAX], g_side[N_TARGETS][RANGE_BINS][ERR_MAX],
    g_wid[N_TARGETS][RANGE_BINS][ERR_MAX], g_top[N_TARGETS][RANGE_BINS][ERR_MAX];
static int g_err_n[N_TARGETS][RANGE_BINS];
static int g_contain[N_TARGETS][RANGE_BINS];
static int g_lost, g_idchanges, g_tracks, g_split;

/** The map's obstacles held long enough to be reported, at any range (the report's own limit
 *  left out): as vis_obst_take gives them. */
static azos_u8 map_take(hal_vis_obst_t out[VIS_OBJ_MAX])
{
    azos_u8 n = 0u, i;
    for (i = 0u; i < P.map.n_obj && i < (azos_u8)VIS_OBJ_MAX; i++) {
        const vis_obj_t *o = &P.map.obj[i];
        if (o->age >= (azos_u8)VIS_RPT_AGE_MIN) {
            memset(&out[n], 0, sizeof(out[n]));
            out[n].id = o->id;
            out[n].pos = o->pos;
            out[n].half_len = o->half_len;
            out[n].half_wid = o->half_wid;
            out[n].hdg_deg = (float)(o->hdg / D2R);
            out[n].top = o->top;
            n++;
        }
    }
    return n;
}

/** Whether a reported box is the target of an approach: it reaches within 20 m and 10 % of the
 *  range of the target's footprint. */
static int is_target(const target_t *t, const hal_vis_obst_t *o, double range)
{
    double n0, n1, e0, e1;
    box_extent(o, &n0, &n1, &e0, &e1);
    return n1 > -t->half_n - 20.0 && n0 < t->half_n + 20.0 && e1 > START_RANGE_M - 20.0 - 0.1 * range &&
           e0 < START_RANGE_M + 2.0 * t->half_e + 20.0;
}

/** One approach: the range at the first report of the target (0: none before 30 m), and in
 *  *in_map the range at which the map first held it long enough, at any range. */
static double approach(int ti, double speed, const char *cond, double *in_map)
{
    const target_t *t = &k_targets[ti];
    char c[160];
    double e_ac = 0.0, first = 0.0, top_true;
    azos_u8 ids_prev[256];
    int k, seen_since = 0;
    memset(ids_prev, 0, sizeof(ids_prev));
    *in_map = 0.0;
    g_ln_r_new = 0.0;
    g_ln_r_old = 0.0;
    scene(cond);
    snprintf(c, sizeof(c), "obs add ");
    snprintf(c + 8, sizeof(c) - 8, t->add, START_RANGE_M + t->half_e);
    cmd(c);
    top_true = W.obs.o[0].top_msl;
    pose(0.0, 0.0, HEIGHT_M, 0.0, 2.0, 270.0); /* the map emptied looking away */
    warm();
    lanes_reset();
    memset(g_outcomes, 0, sizeof(g_outcomes));
    for (k = 0; START_RANGE_M - e_ac > 30.0; k++) {
        hal_vis_obst_t out[HAL_VIS_OBST_MAX];
        azos_bool more;
        azos_u8 n, i;
        double range = START_RANGE_M - e_ac;
        int hit = -1, on = 0, kept = 0;
        azos_u8 ids_now[256];
        double un0 = 0.0, un1 = 0.0, ue0 = 0.0, ue1 = 0.0, utop = 0.0;
        memset(ids_now, 0, sizeof(ids_now));
        pose(0.0, e_ac, HEIGHT_M, 0.0, 2.0 + 0.5 * sin(0.7 * k), 90.0 + 0.4 * sin(0.3 * k));
        (void)picture();
        if (*in_map == 0.0) {
            hal_vis_obst_t all[VIS_OBJ_MAX];
            azos_u8 m = map_take(all);
            for (i = 0u; i < m; i++) {
                if (is_target(t, &all[i], range)) {
                    *in_map = range;
                    break;
                }
            }
        }
        n = vis_obst_take(&P.map, out, &more);
        lanes_feed(out, n, speed);
        if (g_ln_r_new == 0.0 && lane_on_target(t, range)) g_ln_r_new = range;
        if (g_ln_r_old == 0.0 && old_on_target(t, out, n, range)) g_ln_r_old = range;
        /* The boxes on the target (an obstacle may be seen as two, by its edges, or a fragment may
         * split off it): their union is what the lanes are told. */
        for (i = 0u; i < n; i++) {
            if (is_target(t, &out[i], range)) {
                double n0, n1, e0, e1;
                box_extent(&out[i], &n0, &n1, &e0, &e1);
                if (on == 0 || n0 < un0) un0 = n0;
                if (on == 0 || n1 > un1) un1 = n1;
                if (on == 0 || e0 < ue0) ue0 = e0;
                if (on == 0 || e1 > ue1) ue1 = e1;
                if (on == 0 || (double)out[i].top > utop) utop = (double)out[i].top;
                ids_now[out[i].id] = 1u;
                if (ids_prev[out[i].id]) kept = 1;
                if (hit < 0) hit = (int)i;
                on++;
            }
        }
        if (g_verbose && n > 0u) {
            for (i = 0u; i < n; i++) {
                double n0, n1, e0, e1;
                box_extent(&out[i], &n0, &n1, &e0, &e1);
                printf("    %.0f m: id %u%s age %u conf %u, near side %.0f, far %.0f, across %.0f..%.0f, top %.0f (truth %.0f)\n", range,
                       (unsigned)out[i].id, (int)i == hit ? "*" : "", (unsigned)out[i].age, (unsigned)out[i].conf, e0 - e_ac,
                       e1 - e_ac, n0, n1, (double)out[i].top, top_true);
            }
        }
        if (hit >= 0) {
            int b = (int)(range / BIN_M);
            if (first == 0.0) {
                first = range;
                g_tracks++;
            } else if (seen_since && !kept) {
                g_idchanges++; /* none of the identities on the target goes on */
            }
            if (on > 1) g_split++;
            seen_since = 1;
            if (b >= 0 && b < RANGE_BINS && g_err_n[ti][b] < ERR_MAX) {
                int m = g_err_n[ti][b]++;
                g_face[ti][b][m] = (ue0 - e_ac) - range;
                g_side[ti][b][m] = 0.5 * (un0 + un1);
                g_wid[ti][b][m] = (un1 - un0) - 2.0 * t->half_n;
                g_top[ti][b][m] = utop - top_true;
                if (un0 <= -t->half_n + 0.5 && un1 >= t->half_n - 0.5 && ue0 - e_ac <= range + 0.5) g_contain[ti][b]++;
            }
        } else if (seen_since) {
            g_lost++;
            seen_since = 0;
        }
        memcpy(ids_prev, ids_now, sizeof(ids_prev));
        e_ac += speed * PICTURE_S;
    }
    return first;
}

static void detection_and_errors(void)
{
    int ti, si, ci, b;
    printf("## 1. Detection range\n\n");
    printf("Range (m, to the obstacle's true near side) at the exposure of the first picture whose report holds the "
           "obstacle, and in brackets at which the map first held it for %u pictures (what the report would give without "
           "its range limit): approaches from %.0f m, %.0f m above flat ground, heading wandering by 0.4 deg and pitch by "
           "0.5 deg. Reports are limited to obstacles whose reported near side is within %.0f m (VIS_RPT_RANGE_MAX_M); the "
           "reported near side is nearer than the true one (section 2), so the first report comes beyond %.0f m. At the "
           "lanes the report arrives about %.2f s after the exposure: subtract the speed times that. \"-\": not reported "
           "before 30 m; \"not valid\": most pictures failed the picture check (no contrast), so the reports said the vision "
           "computer could not see (VISION FAIL at the lanes). Values near %.0f m mean found from the start.\n\n",
           (unsigned)VIS_RPT_AGE_MIN, START_RANGE_M, HEIGHT_M, (double)VIS_RPT_RANGE_MAX_M, (double)VIS_RPT_RANGE_MAX_M,
           VIS_EVAL_DELAY_S, START_RANGE_M);
    printf("| Obstacle | Speed | ");
    for (ci = 0; ci < N_CONDS; ci++) printf("%s | ", k_conds[ci]);
    printf("\n|---|---|");
    for (ci = 0; ci < N_CONDS; ci++) printf("---|");
    printf("\n");
    for (ti = 0; ti < N_TARGETS; ti++) {
        for (si = 0; si < N_SPEEDS; si++) {
            if (g_quick && (si != 1 || ti == 0)) continue;
            printf("| %s | %.0f m/s | ", k_targets[ti].name, k_speeds[si]);
            for (ci = 0; ci < N_CONDS; ci++) {
                double r, rm;
                if (g_quick && ci > 1) {
                    printf("| ");
                    continue;
                }
                r = approach(ti, k_speeds[si], k_conds[ci], &rm);
                g_det[ti][si][ci] = r;
                g_det_map[ti][si][ci] = rm;
                g_ln_new[ti][si][ci] = g_ln_r_new;
                g_ln_old[ti][si][ci] = g_ln_r_old;
                if (r == 0.0 && 2 * g_outcomes[VIS_OUT_CAMERA] > g_outcomes[VIS_OUT_MAPPED] + g_outcomes[VIS_OUT_CAMERA]) {
                    printf("not valid | "); /* the pictures had no contrast: the vision computer said it could not see */
                    fflush(stdout);
                    continue;
                }
                if (r > 0.0) printf("%.0f", r);
                else printf("-");
                if (rm > 0.0) printf(" (%.0f) | ", rm);
                else printf(" (-) | ");
                fflush(stdout);
            }
            printf("\n");
        }
    }
    printf("\nApproaches with a report: %d; pictures in which none of the identities on the target went on from the picture "
           "before: %d; pictures in which the target, once reported, was not: %d; pictures in which it was reported as more than "
           "one box: %d.\n\n",
           g_tracks, g_idchanges, g_lost, g_split);
    printf("## 2. Position and size errors\n\n");
    printf("Every picture of the approaches above whose report holds the target, by obstacle and range, all speeds and "
           "conditions together. The target's boxes (it may be reported as more than one) are taken together. Near side: "
           "reported minus true (negative: reported nearer, the safe side). Centre across: of the boxes' extent across the "
           "line of sight. Width: reported minus true across the line of sight. Top: reported minus true. \"Contained\": "
           "the boxes cover the obstacle's width and do not start beyond its near side.\n\n");
    printf("| Obstacle | Range | Pictures | Near side median / 5 %% / 95 %% | Centre across median / 95 %% abs | Width median / 95 %% | "
           "Top median / 95 %% abs | Contained |\n");
    printf("|---|---|---|---|---|---|---|---|\n");
    for (ti = 0; ti < N_TARGETS; ti++) {
        for (b = 0; b < RANGE_BINS; b++) {
            int n = g_err_n[ti][b], i;
            static double tmp[ERR_MAX];
            double f50, f05, f95, s50, s95, w50, w95, t50, t95;
            size_t bytes;
            if (n <= 0) continue;
            if (n > ERR_MAX) n = ERR_MAX;
            bytes = (size_t)n * sizeof(double);
            memcpy(tmp, g_face[ti][b], bytes);
            f50 = quant(tmp, n, 0.5);
            f05 = quant(tmp, n, 0.05);
            f95 = quant(tmp, n, 0.95);
            memcpy(tmp, g_side[ti][b], bytes);
            s50 = quant(tmp, n, 0.5);
            for (i = 0; i < n; i++) tmp[i] = fabs(g_side[ti][b][i]);
            s95 = quant(tmp, n, 0.95);
            memcpy(tmp, g_wid[ti][b], bytes);
            w50 = quant(tmp, n, 0.5);
            w95 = quant(tmp, n, 0.95);
            memcpy(tmp, g_top[ti][b], bytes);
            t50 = quant(tmp, n, 0.5);
            for (i = 0; i < n; i++) tmp[i] = fabs(g_top[ti][b][i]);
            t95 = quant(tmp, n, 0.95);
            printf("| %s | %.0f-%.0f m | %d | %+.0f / %+.0f / %+.0f m | %+.1f / %.1f m | %+.0f / %+.0f m | %+.1f / %.1f m | %.0f %% |\n",
                   k_targets[ti].name, b * BIN_M, (b + 1) * BIN_M, n, f50, f05, f95, s50, s95, w50, w95, t50, t95,
                   100.0 * g_contain[ti][b] / n);
        }
    }
    printf("\n");
}

/* ---- 3: false detections ---------------------------------------------------------------------- */

typedef struct {
    const char *name;
    int hills;
    const char *cond;
    double minutes;
} fa_run_t;

static const fa_run_t k_fa[] = {
    { "flat ground, clear noon", 0, "clear", 12.0 },
    { "hills, clear noon", 1, "clear", 12.0 },
    { "hills, sunset", 1, "sunset", 8.0 },
    { "hills, dusk", 1, "dusk", 4.0 },
    { "hills, rain", 1, "rain", 8.0 },
    { "hills, haze", 1, "haze", 8.0 },
};

/* section 5: per false-detection flight, identities believed by the rule before, by the lanes'
 * code, and found much nearer than expected */
#define N_FA ((int)(sizeof(k_fa) / sizeof(k_fa[0])))
static int g_fa_old[N_FA], g_fa_new[N_FA], g_fa_close[N_FA], g_fa_ids[N_FA], g_fa_ran[N_FA];
static double g_fa_min[N_FA];

/** Count the identities of a flight: those seen, believed before and now, and close. */
static void fa_count(int r, const uint8_t *seen)
{
    int id;
    for (id = 1; id < 256; id++) {
        if (!seen[id]) continue;
        g_fa_ids[r]++;
        if (g_old_yes[id]) g_fa_old[r]++;
        if (g_new_yes[id]) g_fa_new[r]++;
        if (g_close[id]) g_fa_close[r]++;
        if (g_verbose && g_close[id]) {
            int j;
            printf("    close: id %d, believed before %d, now %d; confidence", id, g_old_yes[id], g_new_yes[id]);
            for (j = 0; j < g_conf_n[id]; j++) printf(" %u", (unsigned)g_conf_seq[id][j]);
            printf("\n");
        }
    }
    memset(g_conf_n, 0, sizeof(g_conf_n));
    memset(g_old_yes, 0, sizeof(g_old_yes));
    memset(g_new_yes, 0, sizeof(g_new_yes));
    memset(g_close, 0, sizeof(g_close));
}

static void false_detections(void)
{
    int r;
    double total_h = 0.0;
    int total_ids = 0;
    printf("## 3. False detections\n\n");
    printf("Flights without obstacles, 25 m/s, 30 to 90 m above the ground (following it), turning at up to 3 deg/s, "
           "climbing and descending, rolling up to 12 deg. A false detection is an obstacle reported (any identity, counted "
           "once); its time is the pictures in which one was reported. Pictures worked: those that passed the picture "
           "checks and went into the map (the others make the reports not valid).\n\n");
    printf("| Ground and light | Flight time | Pictures worked | False obstacles | Per flight hour | Pictures with one |\n"
           "|---|---|---|---|---|---|\n");
    for (r = 0; r < (int)(sizeof(k_fa) / sizeof(k_fa[0])); r++) {
        const fa_run_t *f = &k_fa[r];
        double minutes = g_quick ? 1.0 : f->minutes;
        int pics = (int)(minutes * 60.0 / PICTURE_S), k, with = 0, ids = 0;
        static uint8_t seen[256];
        double n = -8000.0, e = -6000.0, psi = 40.0, hgt = 50.0;
        if ((g_quick && r > 1) || (g_fa_pick >= 0 && r != g_fa_pick)) continue;
        scene(f->cond);
        if (f->hills) hills();
        memset(seen, 0, sizeof(seen));
        pose(n, e, hgt, 0.0, 0.0, psi);
        warm();
        lanes_reset();
        g_fa_ran[r] = 1;
        g_fa_min[r] = minutes;
        memset(g_outcomes, 0, sizeof(g_outcomes));
        for (k = 0; k < pics; k++) {
            hal_vis_obst_t out[HAL_VIS_OBST_MAX];
            azos_bool more;
            azos_u8 c, i;
            double turn = 3.0 * sin(k * 0.004) * sin(k * 0.0013);
            psi += turn * PICTURE_S;
            hgt = 60.0 + 30.0 * sin(k * 0.002);
            n += 25.0 * PICTURE_S * cos(psi * D2R);
            e += 25.0 * PICTURE_S * sin(psi * D2R);
            if (fabs(n) > 15000.0 || fabs(e) > 15000.0) { /* turn back inside the hills */
                psi += 180.0;
                n = fmax(fmin(n, 15000.0), -15000.0);
                e = fmax(fmin(e, 15000.0), -15000.0);
            }
            pose(n, e, hgt, turn * 4.0, 2.0 + 1.5 * sin(k * 0.01), psi);
            (void)picture();
            c = vis_obst_take(&P.map, out, &more);
            lanes_feed(out, c, 25.0);
            if (c > 0u) with++;
            for (i = 0u; i < c; i++) {
                if (!seen[out[i].id]) {
                    seen[out[i].id] = 1u;
                    ids++;
                    if (g_verbose) {
                        double n0, n1, e0, e1;
                        box_extent(&out[i], &n0, &n1, &e0, &e1);
                        printf("    false: picture %d, id %u, %.0f m away at %.0f deg (heading %.0f), %.0f x %.0f m, top %.0f m above "
                               "the ground there, conf %u, age %u; aircraft %.0f m up, roll %.1f, pitch %.1f; cells %u above %u ground %u\n",
                               k, (unsigned)out[i].id, hypot(0.5 * (n0 + n1) - n, 0.5 * (e0 + e1) - e),
                               fmod(atan2(0.5 * (e0 + e1) - e, 0.5 * (n0 + n1) - n) / D2R + 360.0, 360.0), fmod(psi, 360.0),
                               2.0 * out[i].half_len, 2.0 * out[i].half_wid,
                               (double)out[i].top - W.geo_elev - world_ground(&W, 0.5 * (n0 + n1), 0.5 * (e0 + e1)), (unsigned)out[i].conf,
                               (unsigned)out[i].age, hgt, turn * 4.0, 2.0 + 1.5 * sin(k * 0.01), (unsigned)P.cells.above,
                               (unsigned)P.cells.valid, (unsigned)P.cells.ground);
                    }
                }
            }
            if (P.map.next_id > 200u) { /* identities come round again */
                fa_count(r, seen);
                memset(seen, 0, sizeof(seen));
            }
        }
        fa_count(r, seen);
        printf("| %s | %.0f min | %.0f %% | %d | %.1f | %.2f %% |\n", f->name, minutes, 100.0 * g_outcomes[VIS_OUT_MAPPED] / pics, ids,
               ids / (minutes / 60.0), 100.0 * with / pics);
        fflush(stdout);
        total_h += minutes / 60.0;
        total_ids += ids;
    }
    printf("| all | %.0f min | | %d | %.1f | |\n\n", total_h * 60.0, total_ids, total_ids / total_h);
}

/* ---- 4: time ---------------------------------------------------------------------------------- */

static void timing(void)
{
    static double tmp[MAX_SAMPLES];
    int n = g_pic_n;
    double w50, w95, w100;
    memcpy(tmp, g_pic_s, (size_t)n * sizeof(double));
    w50 = quant(tmp, n, 0.5);
    w95 = quant(tmp, n, 0.95);
    w100 = quant(tmp, n, 1.0);
    memcpy(tmp, g_pic_cpu_s, (size_t)n * sizeof(double));
    printf("## 4. Processing time\n\n");
    printf("This computer's processor time (the thread's own, without the time the operating system gave to other "
           "programs) for the whole work on one picture pair (%d pairs): median %.1f ms, 95 %% %.1f ms, largest %.1f ms "
           "(wall clock: median %.1f ms, 95 %% %.1f ms, largest %.1f ms); pictures come every 100 ms. Releases of the step "
           "processes per pair: at most %u of the %u the schedule has in 100 ms (8 a minor frame). One release: mean %.0f us, "
           "largest %.0f us against the %u us budget of a step process (VIS_BUDGET_STEP_US); releases over 300 us: %.0f, "
           "over 400 us: %.0f, over 500 us: %.0f of %ld (by the wall clock: largest %.0f us, %.0f over 500 us).\n\n",
           n, 1e3 * quant(tmp, n, 0.5), 1e3 * quant(tmp, n, 0.95), 1e3 * quant(tmp, n, 1.0), 1e3 * w50, 1e3 * w95, 1e3 * w100,
           (unsigned)g_units_max, (unsigned)(VIS_STEPS * 16u), 1e6 * g_step_sum_s / (double)g_steps, 1e6 * g_step_max_s,
           (unsigned)VIS_BUDGET_STEP_US, g_step_hist[2], g_step_hist[3], g_step_hist[4], g_steps, 1e6 * g_wall_max_s, g_wall_over);
    if (g_verbose) {
        static const char *const names[VIS_ST_COUNT] = { "idle", "rect", "pre", "align", "pyr", "match", "cells", "place", "sight", "fade", "label", "group" };
        int st;
        printf("Processor time of one release, by stage:\n\n| Stage | Releases | Mean | Largest | Over budget |\n|---|---|---|---|---|\n");
        for (st = 0; st < (int)VIS_ST_COUNT; st++) {
            if (g_stage_n[st] == 0) continue;
            printf("| %s | %ld | %.0f us | %.0f us | %ld |\n", names[st], g_stage_n[st], 1e6 * g_stage_sum[st] / (double)g_stage_n[st],
                   1e6 * g_stage_max[st], g_stage_over[st]);
        }
        printf("\n");
    }
}

/* ---- 5: what the lanes believe ---------------------------------------------------------------- */

/** An obstacle appearing ahead (as from behind another): the approach of section 1 with the target
 *  added when its true near side is pop_m ahead. Gives the range at the first report and at which
 *  the lanes believe it, by their code and by the rule before (0: never, before 30 m). */
static void appear(int ti, const char *cond, double speed, double pop_m, double *first, double *r_new, double *r_old)
{
    const target_t *t = &k_targets[ti];
    char c[160];
    double e_ac = START_RANGE_M - pop_m - 150.0;
    int k, added = 0, shown = 0;
    *first = 0.0;
    *r_new = 0.0;
    *r_old = 0.0;
    scene(cond);
    pose(0.0, e_ac, HEIGHT_M, 0.0, 2.0, 270.0);
    warm();
    lanes_reset();
    for (k = 0; START_RANGE_M - e_ac > 30.0; k++) {
        hal_vis_obst_t out[HAL_VIS_OBST_MAX];
        azos_bool more;
        azos_u8 n, i;
        double range = START_RANGE_M - e_ac;
        if (!added && range <= pop_m) {
            snprintf(c, sizeof(c), "obs add ");
            snprintf(c + 8, sizeof(c) - 8, t->add, START_RANGE_M + t->half_e);
            cmd(c);
            added = 1;
        }
        pose(0.0, e_ac, HEIGHT_M, 0.0, 2.0 + 0.5 * sin(0.7 * k), 90.0 + 0.4 * sin(0.3 * k));
        (void)picture();
        n = vis_obst_take(&P.map, out, &more);
        lanes_feed(out, n, speed);
        if (added) {
            for (i = 0u; i < n && *first == 0.0; i++) {
                if (is_target(t, &out[i], range)) *first = range;
            }
            for (i = 0u; i < n && g_verbose && shown < 8; i++) {
                if (!is_target(t, &out[i], range)) continue;
                printf("    %.0f m: id %u conf %u; the lanes believe it: %s\n", range, (unsigned)out[i].id,
                       (unsigned)out[i].conf, lane_on_target(t, range) ? "yes" : "no");
                shown++;
            }
            if (*r_new == 0.0 && lane_on_target(t, range)) *r_new = range;
            if (*r_old == 0.0 && old_on_target(t, out, n, range)) *r_old = range;
        }
        e_ac += speed * PICTURE_S;
    }
}

static void lanes_section(void)
{
    static const double pops[] = { 150.0, 100.0 };
    static const double spds[] = { 20.0, 30.0 };
    int ti, si, ci, r, same = 0, runs = 0, pi, vi;
    double worst = 0.0;
    printf("## 5. What the lanes believe\n\n");
    printf("The lanes' own code (fcs_vis.c) run on the reports above as one lane alone would, four FMS steps a "
           "picture, with the true pose as its navigation; \"before\": the rule before a first sighting much nearer than "
           "expected asked for more evidence (%u pictures over %u ms, HLR-FCS-302 alone), counted alongside.\n\n",
           (unsigned)FVS_CONFIRM_N, (unsigned)FVS_CONFIRM_MS);
    if (!g_fa_only) {
        for (ti = 0; ti < N_TARGETS; ti++) {
            for (si = 0; si < N_SPEEDS; si++) {
                for (ci = 0; ci < N_CONDS; ci++) {
                    double a = g_ln_new[ti][si][ci], b = g_ln_old[ti][si][ci];
                    if (g_det[ti][si][ci] <= 0.0 && a <= 0.0 && b <= 0.0) continue;
                    runs++;
                    if (fabs(a - b) < 0.5) same++;
                    else if (b - a > worst) worst = b - a;
                }
            }
        }
        printf("Approaches of section 1 with a report: %d; the target believed at the same range as before in %d; the "
               "largest loss of range %.0f m.\n\n", runs, same, worst);
    }
    printf("False detections of section 3: identities reported, believed before, believed now, and of them found much "
           "nearer than expected.\n\n| Ground and light | Flight time | Reported | Believed before | Believed now | Much "
           "nearer than expected |\n|---|---|---|---|---|---|\n");
    for (r = 0; r < N_FA; r++) {
        if (!g_fa_ran[r]) continue;
        printf("| %s | %.0f min | %d | %d | %d | %d |\n", k_fa[r].name, g_fa_min[r], g_fa_ids[r], g_fa_old[r], g_fa_new[r],
               g_fa_close[r]);
    }
    if (g_fa_only) return;
    printf("\nObstacles appearing ahead (added to the world when their near side is that far), %.0f m above flat "
           "ground: range (m) at the first report, then at which the lanes believe it now, and before (\"-\": not before "
           "30 m).\n\n| Obstacle | Speed | Appears at | clear | rain |\n|---|---|---|---|---|\n", HEIGHT_M);
    for (ti = 0; ti < N_TARGETS; ti++) {
        for (vi = 0; vi < (int)(sizeof(spds) / sizeof(spds[0])); vi++) {
            for (pi = 0; pi < (int)(sizeof(pops) / sizeof(pops[0])); pi++) {
                if (g_quick && (ti != 2 || vi != 0)) continue;
                printf("| %s | %.0f m/s | %.0f m | ", k_targets[ti].name, spds[vi], pops[pi]);
                for (ci = 0; ci < 2; ci++) {
                    double f, a, b;
                    appear(ti, k_conds[ci], spds[vi], pops[pi], &f, &a, &b);
                    if (f > 0.0) printf("%.0f; ", f);
                    else printf("-; ");
                    if (a > 0.0) printf("%.0f", a);
                    else printf("-");
                    if (b > 0.0) printf(" (%.0f) | ", b);
                    else printf(" (-) | ");
                    fflush(stdout);
                }
                printf("\n");
            }
        }
    }
    printf("\n");
}

int main(int argc, char **argv)
{
    int i;
    for (i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--quick") == 0) g_quick = 1;
        if (strcmp(argv[i], "--verbose") == 0) g_verbose = 1;
        if (strcmp(argv[i], "--fa") == 0) g_fa_only = 1;
        if (strcmp(argv[i], "--flight") == 0 && i + 1 < argc) {
            g_fa_only = 1;
            g_fa_pick = atoi(argv[i + 1]);
        }
        if (strcmp(argv[i], "--appear") == 0 && i + 4 < argc) {
            /* --appear <target> <speed m/s> <near side m> <condition>: one appearance, verbose */
            double f, a, b;
            int ti = atoi(argv[i + 1]), ci = atoi(argv[i + 4]);
            if (ti < 0 || ti >= N_TARGETS || ci < 0 || ci >= N_CONDS) return 2;
            g_verbose = 1;
            appear(ti, k_conds[ci], atof(argv[i + 2]), atof(argv[i + 3]), &f, &a, &b);
            printf("%s, %s m/s, appearing at %s m, %s: first report %.0f m; believed %.0f m (before %.0f m)\n",
                   k_targets[ti].name, argv[i + 2], argv[i + 3], k_conds[ci], f, a, b);
            return 0;
        }
        if (strcmp(argv[i], "--one") == 0 && i + 3 < argc) {
            double rm, r;
            int ti = atoi(argv[i + 1]), si = atoi(argv[i + 2]), ci = atoi(argv[i + 3]);
            if (ti < 0 || ti >= N_TARGETS || si < 0 || si >= N_SPEEDS || ci < 0 || ci >= N_CONDS) return 2;
            g_verbose = 1;
            r = approach(ti, k_speeds[si], k_conds[ci], &rm);
            printf("%s, %.0f m/s, %s: first report %.0f m, in the map %.0f m; identity changes %d\n", k_targets[ti].name, k_speeds[si],
                   k_conds[ci], r, rm, g_idchanges);
            return 0;
        }
    }
    cpu_clock_init();
    printf("# Vision computer evaluation%s\n\n", g_quick ? " (quick)" : "");
    printf("Rendered pictures (sim/camera.c: 480 x 270, 2 m baseline, 10 frames/s, sensor noise as built); "
           "navigation of source 1 with its errors (roll 0.1, pitch 0.06, heading 0.25 deg, position 1.8 m).\n\n");
    if (!g_fa_only) detection_and_errors();
    false_detections();
    timing();
    lanes_section();
    return 0;
}
