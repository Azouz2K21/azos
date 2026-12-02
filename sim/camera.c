/**
 * @file camera.c
 * @brief The forward stereo camera pair as a unit (camera.h): frame timing, exposure, sensor
 *        noise, injected failures, commands and status. The picture itself is drawn by
 *        sim/cam_render.c. Design and test-equipment requirements TE-CAM-*: docs/design/camera.md.
 */
#include "camera.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "azos_port_host.h"
#include "noise.h"
#include "phys_params.h"
#include "world.h"

#define CAM_N_OF(a) (sizeof(a) / sizeof((a)[0]))

/** Names of the cameras and of their failures in commands and in the status. */
static const char *const k_eye[CAM_EYES] = { "left", "right" };
static const char *const k_fault[CAM_FAULT_COUNT] = { "none", "fail", "freeze", "blind", "shift" };
/** Both cameras, in `cam fault`. */
static const char k_both[] = "both";

/** Words of a cam command. */
enum { CW_VERB = 1, CW_ARG, CW_MODE, CW_FAULT_WORDS };

/** Pieces of work of one frame: for each camera its preparation and its rows, then the finish. */
#define CAM_ROW_UNITS ((CAM_H + CAM_ROWS_PER_STEP - 1) / CAM_ROWS_PER_STEP)
#define CAM_EYE_UNITS (1 + CAM_ROW_UNITS)
#define CAM_UNITS (CAM_EYES * CAM_EYE_UNITS + 1)

static float g_gauss[CAM_GAUSS_LUT]; /**< Standard normal numbers for the pixel noise. */
static bool g_gauss_ok;              /**< The table is made. */

/** TE-CAM-L44: gauss_table shall make, once, the table of CAM_GAUSS_LUT standard normal numbers
    of the pixel noise, the same on every computer. */
static void gauss_table(void)
{
    nz_rng_t r;
    int i;
    if (g_gauss_ok) return;
    nz_seed(&r, CAM_NOISE_SEED);
    for (i = 0; i < CAM_GAUSS_LUT; i++) g_gauss[i] = (float)nz_gauss(&r);
    g_gauss_ok = true;
}

/** TE-CAM-L45: spent_ms shall return the processor time the simulator's thread has used since
    t0_us (a reading of the host port's processor clock), in milliseconds: other programs on the
    computer do not count. For the status only: the model never reads it. */
static double spent_ms(uint32_t t0_us)
{
    return (double)(uint32_t)(azos_port_host_cpu_us() - t0_us) / (double)PHYS_US_PER_MS;
}

/** TE-CAM-L46: sim_camera_init shall start with the cameras off, without failures, with nominal
    noise and no frame. */
void sim_camera_init(sim_camera_t *c)
{
    memset(c, 0, sizeof(*c));
    c->noise = 1.0;
}

/** TE-CAM-L47: sim_camera_restart shall drop the frame in work and the delivered frame and start
    the frame counter and the exposure again; power, failures and the noise scale stay. */
void sim_camera_restart(world_t *w)
{
    sim_camera_t *c = &w->cam;
    c->busy = false;
    c->phase = 0u;
    c->unit = 0u;
    c->seq = 0u;
    c->ev_set = false;
    c->cur = 0u;
    c->frame[0].seq = 0u;
    c->frame[1].seq = 0u;
}

/** TE-CAM-L48: sim_camera_frame shall return the latest delivered frame. */
const cam_frame_t *sim_camera_frame(const world_t *w)
{
    return &w->cam.frame[w->cam.cur];
}

/** TE-CAM-L49: sim_camera_fault_clear shall remove the injected failures of both cameras. */
void sim_camera_fault_clear(world_t *w)
{
    memset(w->cam.fault, 0, sizeof(w->cam.fault));
}

/* ---- Exposure and sensor ---------------------------------------------------------------------- */

/**
 * TE-CAM-L50: exposure_set shall turn the exposure setting into an exposure time (up to
 * CAM_EXP_MAX_MS) and, beyond it, an analogue gain (up to CAM_GAIN_MAX), and work out for the
 * scene's light the grey levels per unit radiance and the noise of every grey level: shot noise of
 * the electrons behind it plus CAM_READ_NOISE_E of read noise, times the gain and the noise scale.
 */
static void exposure_set(sim_camera_t *c, const cam_scene_t *sc, cam_frame_t *f)
{
    const double ev_max = log2(CAM_EXP_MAX_MS / CAM_EXP_MIN_MS * CAM_GAIN_MAX);
    double total, exp_ms, gain, per_e;
    int i;
    if (!c->ev_set) {
        /* first frame: the setting a scene of mean radiance CAM_AE_START_RAD needs */
        c->ev = log2(CAM_AE_TARGET_DN / (CAM_AE_START_RAD * CAM_DN_PER_MS * CAM_EXP_MIN_MS * fmax(sc->illum, CAM_ILLUM_MIN)));
        c->ev_set = true;
    }
    c->ev = (c->ev < 0.0) ? 0.0 : ((c->ev > ev_max) ? ev_max : c->ev);
    total = CAM_EXP_MIN_MS * pow(CAM_TWO, c->ev);
    exp_ms = fmin(total, CAM_EXP_MAX_MS);
    gain = fmin(fmax(total / exp_ms, 1.0), CAM_GAIN_MAX);
    f->exp_ms = (float)exp_ms;
    f->gain = (float)gain;
    c->dn_gain = (float)(sc->illum * CAM_DN_PER_MS * exp_ms * gain);
    per_e = CAM_DN_PER_E * gain;
    for (i = 0; i < CAM_DN_LEVELS; i++) {
        c->sig[i] = (float)(c->noise * per_e * sqrt((double)i / per_e + CAM_READ_NOISE_E * CAM_READ_NOISE_E));
    }
}

/**
 * TE-CAM-L51: expose_rows shall turn rows of radiance into grey levels: radiance times the
 * exposure's grey levels per unit radiance, limited to full scale, plus the black level
 * CAM_BLACK_DN and the noise of that level, rounded to 0 .. 255; a camera with the failure
 * CAM_FAULT_BLIND sees CAM_BLIND_T of the scene under a veil of CAM_BLIND_L. The noise numbers
 * follow one after the other from the frame's seed, row by row.
 */
static void expose_rows(sim_camera_t *c, cam_frame_t *f, int eye, int y0, int y1, const float *rad)
{
    const bool blind = c->fault[eye] == (uint8_t)CAM_FAULT_BLIND;
    const float k = c->dn_gain;
    uint8_t *px = f->px[eye] + y0 * CAM_W;
    const int n = (y1 - y0) * CAM_W;
    uint32_t s = c->rng;
    uint32_t sum = 0u;
    int i;
    for (i = 0; i < n; i++) {
        float v = (blind ? rad[i] * (float)CAM_BLIND_T + (float)CAM_BLIND_L : rad[i]) * k;
        int lvl;
        if (v > (float)(CAM_DN_LEVELS - 1)) v = (float)(CAM_DN_LEVELS - 1);
        lvl = (int)v;
        s ^= s << SIM_XS32_A;
        s ^= s >> SIM_XS32_B;
        s ^= s << SIM_XS32_C;
        v += (float)CAM_BLACK_DN + c->sig[lvl] * g_gauss[s >> CAM_GAUSS_DROP] + (float)CAM_HALF;
        lvl = (v < 0.0f) ? 0 : ((v > (float)(CAM_DN_LEVELS - 1)) ? CAM_DN_LEVELS - 1 : (int)v);
        px[i] = (uint8_t)lvl;
        sum += (uint32_t)lvl;
    }
    c->rng = s;
    c->sum_dn += (double)sum;
}

/** TE-CAM-L52: rain_streaks shall draw CAM_RAIN_STREAKS times the rain short bright vertical
    streaks (drops crossing the exposure) at random places of a picture, CAM_RAIN_STREAK_DN times
    the rain brighter than the picture there, different in the two cameras. */
static void rain_streaks(cam_frame_t *f, int eye, double rain)
{
    const int n = (int)(rain * CAM_RAIN_STREAKS);
    nz_rng_t r;
    int k, j;
    nz_seed(&r, nz_mix(nz_mix(CAM_NOISE_SEED, f->seq), (uint64_t)eye + CAM_EYES));
    for (k = 0; k < n; k++) {
        const int x = (int)(nz_uniform(&r) * CAM_W), y = (int)(nz_uniform(&r) * CAM_H);
        const int len = CAM_RAIN_LEN_MIN + (int)(nz_uniform(&r) * CAM_RAIN_LEN_RANGE);
        for (j = 0; j < len && y + j < CAM_H; j++) {
            uint8_t *p = &f->px[eye][(y + j) * CAM_W + x];
            const int v = (int)*p + (int)(rain * CAM_RAIN_STREAK_DN);
            *p = (uint8_t)((v > CAM_DN_LEVELS - 1) ? CAM_DN_LEVELS - 1 : v);
        }
    }
}

/* ---- One frame -------------------------------------------------------------------------------- */

/**
 * TE-CAM-L53: frame_begin shall expose a frame: latch the scene, number the frame, stamp it with
 * the simulation time, note the cameras' true positions, set the exposure, and give a failed
 * camera no picture and a frozen one its last picture again.
 */
static void frame_begin(world_t *w)
{
    sim_camera_t *c = &w->cam;
    cam_frame_t *f = &c->frame[c->cur ^ 1u];
    const cam_frame_t *last = &c->frame[c->cur];
    int e;
    gauss_table();
    cam_scene_latch(w, c->fault, &c->scene);
    c->seq++;
    f->seq = c->seq;
    f->t_us = w->us;
    exposure_set(c, &c->scene, f);
    for (e = 0; e < CAM_EYES; e++) {
        f->view[e] = c->scene.view[e];
        f->valid[e] = c->fault[e] != (uint8_t)CAM_FAULT_FAIL;
        f->mean[e] = 0.0f;
        if (!f->valid[e]) {
            memset(f->px[e], 0, sizeof(f->px[e]));
        } else if (c->fault[e] == (uint8_t)CAM_FAULT_FREEZE) {
            memcpy(f->px[e], last->px[e], sizeof(f->px[e]));
            f->mean[e] = last->mean[e];
        } else {
            /* drawn by frame_unit */
        }
    }
    c->busy = true;
    c->phase = 0u;
    c->unit = 0u;
    c->work_ms = 0.0;
    c->slice_max = 0.0;
}

/** TE-CAM-L54: eye_drawn shall tell whether a camera's picture is drawn for this frame: not when
    it has failed or is frozen. */
static bool eye_drawn(const sim_camera_t *c, int eye)
{
    return c->fault[eye] != (uint8_t)CAM_FAULT_FAIL && c->fault[eye] != (uint8_t)CAM_FAULT_FREEZE;
}

/**
 * TE-CAM-L55: frame_finish shall end a frame: the rain streaks, and the automatic exposure for the
 * next frame: the setting moves by CAM_AE_RATE of the base-2 logarithm of CAM_AE_TARGET_DN over
 * the mean grey level above black of the left camera's picture (the right one's when the left
 * draws none).
 */
static void frame_finish(sim_camera_t *c, cam_frame_t *f)
{
    int e, meter = -1;
    for (e = 0; e < CAM_EYES; e++) {
        if (!eye_drawn(c, e)) continue;
        if (c->scene.rain > 0.0) rain_streaks(f, e, c->scene.rain);
        if (meter < 0) meter = e;
    }
    if (meter >= 0) {
        const double m = fmax((double)f->mean[meter] - CAM_BLACK_DN, CAM_AE_MEAN_MIN);
        c->ev += CAM_AE_RATE * log2(CAM_AE_TARGET_DN / m);
    }
}

/**
 * TE-CAM-L56: frame_unit shall do one piece of work of the frame in work and time it: prepare a
 * camera (the noise generator seeded from the frame number and the camera), draw and expose
 * CAM_ROWS_PER_STEP of its rows, or finish the frame; false when no work is left.
 */
static bool frame_unit(world_t *w, float *depth[CAM_EYES], uint8_t *id[CAM_EYES])
{
    static float rad[CAM_ROWS_PER_STEP * CAM_W];
    sim_camera_t *c = &w->cam;
    cam_frame_t *f = &c->frame[c->cur ^ 1u];
    const uint32_t u = c->unit;
    const uint32_t t0 = azos_port_host_cpu_us();
    double dt;
    if (u >= (uint32_t)CAM_UNITS) return false;
    if (u == (uint32_t)(CAM_UNITS - 1)) {
        frame_finish(c, f);
    } else {
        const int eye = (int)(u / (uint32_t)CAM_EYE_UNITS), k = (int)(u % (uint32_t)CAM_EYE_UNITS);
        if (!eye_drawn(c, eye)) {
            /* no picture to draw */
        } else if (k == 0) {
            cam_render_begin(&c->ctx, w, &c->scene, eye);
            c->rng = (uint32_t)nz_mix(nz_mix(CAM_NOISE_SEED, f->seq), (uint64_t)eye) | 1u;
            c->sum_dn = 0.0;
        } else {
            const int y0 = (k - 1) * CAM_ROWS_PER_STEP;
            const int y1 = (y0 + CAM_ROWS_PER_STEP < CAM_H) ? y0 + CAM_ROWS_PER_STEP : CAM_H;
            cam_render_rows(&c->ctx, &c->scene, y0, y1, rad, (depth != NULL && depth[eye] != NULL) ? depth[eye] + y0 * CAM_W : NULL,
                            (id != NULL && id[eye] != NULL) ? id[eye] + y0 * CAM_W : NULL);
            expose_rows(c, f, eye, y0, y1, rad);
            if (y1 == CAM_H) f->mean[eye] = (float)(c->sum_dn / (double)(CAM_W * CAM_H));
        }
    }
    c->unit++;
    dt = spent_ms(t0);
    c->work_ms += dt;
    if (dt > c->slice_max) c->slice_max = dt;
    return true;
}

/** TE-CAM-L57: frame_deliver shall do the work left of the frame in work, make it the delivered
    frame and keep the processor time it took for the status. */
static void frame_deliver(world_t *w, float *depth[CAM_EYES], uint8_t *id[CAM_EYES])
{
    sim_camera_t *c = &w->cam;
    while (frame_unit(w, depth, id)) {
        /* all of it */
    }
    c->cur ^= 1u;
    c->busy = false;
    c->frame_ms = c->work_ms;
    c->slice_ms = c->slice_max;
}

/**
 * TE-CAM-L58: sim_camera_step shall, with the cameras on, expose a frame every CAM_PERIOD_STEPS
 * simulation steps, do one piece of its work at each following step and deliver it
 * CAM_LATENCY_STEPS after the exposure; with the cameras off it shall do nothing.
 */
void sim_camera_step(world_t *w)
{
    sim_camera_t *c = &w->cam;
    if (!c->on) return;
    if (c->busy) {
        c->phase++;
        if (c->phase >= (uint32_t)CAM_LATENCY_STEPS) frame_deliver(w, NULL, NULL);
        else (void)frame_unit(w, NULL, NULL);
    }
    if (!c->busy && (w->steps % (uint64_t)CAM_PERIOD_STEPS) == 0u) frame_begin(w);
}

/** TE-CAM-L59: sim_camera_capture shall expose a frame now, draw all of it and deliver it, with
    the truth maps when asked, whatever the cameras' power. */
void sim_camera_capture(world_t *w, float *depth[CAM_EYES], uint8_t *id[CAM_EYES])
{
    frame_begin(w);
    frame_deliver(w, depth, id);
}

/* ---- Commands and status ---------------------------------------------------------------------- */

/** TE-CAM-L60: find shall return the index of a word in a table of names, or -1. */
static int find(const char *const *t, int n, const char *s)
{
    int i;
    for (i = 0; i < n; i++) {
        if (strcmp(t[i], s) == 0) return i;
    }
    return -1;
}

/**
 * TE-CAM-L61: sim_camera_command shall run the cam commands on, off, fault
 * left|right|both none|fail|freeze|blind|shift and noise <0 .. CAM_NOISE_SCALE_MAX>, report each
 * in an event, and return false for any other, changing nothing.
 */
bool sim_camera_command(world_t *w, char **tok, int n)
{
    sim_camera_t *c = &w->cam;
    if (n == CW_ARG && (strcmp(tok[CW_VERB], "on") == 0 || strcmp(tok[CW_VERB], "off") == 0)) {
        const bool on = strcmp(tok[CW_VERB], "on") == 0;
        if (on != c->on) {
            c->on = on;
            sim_camera_restart(w);
            world_event(w, "INFO", "Cameras %s", on ? "on" : "off");
        }
        return true;
    }
    if (n == CW_FAULT_WORDS && strcmp(tok[CW_VERB], "fault") == 0) {
        const int m = find(k_fault, CAM_FAULT_COUNT, tok[CW_MODE]);
        const int e = find(k_eye, CAM_EYES, tok[CW_ARG]);
        const bool both = strcmp(tok[CW_ARG], k_both) == 0;
        int i;
        if (m < 0 || (e < 0 && !both)) return false;
        for (i = 0; i < CAM_EYES; i++) {
            if (both || i == e) c->fault[i] = (uint8_t)m;
        }
        world_event(w, (m == CAM_FAULT_NONE) ? "INFO" : "WARN", "Camera %s: %s", tok[CW_ARG],
                    (m == CAM_FAULT_NONE) ? "failure removed" : k_fault[m]);
        return true;
    }
    if (n == CW_MODE && strcmp(tok[CW_VERB], "noise") == 0) {
        char *end = NULL;
        const double v = strtod(tok[CW_ARG], &end);
        if (end == tok[CW_ARG] || *end != '\0' || !(v >= 0.0) || v > CAM_NOISE_SCALE_MAX) return false;
        c->noise = v;
        world_event(w, "INFO", "Camera noise x%g", v);
        return true;
    }
    return false;
}

/** TE-CAM-L62: sim_camera_fault_text shall write the command words of a camera's injected failure
    for the status message, and return false when it has none. */
bool sim_camera_fault_text(const world_t *w, int eye, char *out, size_t size)
{
    const sim_camera_t *c = &w->cam;
    if (eye < 0 || eye >= CAM_EYES || c->fault[eye] == (uint8_t)CAM_FAULT_NONE || c->fault[eye] >= (uint8_t)CAM_FAULT_COUNT) return false;
    snprintf(out, size, "cam %s %s", k_eye[eye], k_fault[c->fault[eye]]);
    return true;
}

/** TE-CAM-L63: sim_camera_json shall write the camera object of the status message
    (docs/icd/ground-station-protocol.md), and an empty object when it does not fit. */
size_t sim_camera_json(const world_t *w, char *out, size_t size)
{
    const sim_camera_t *c = &w->cam;
    const cam_frame_t *f = sim_camera_frame(w);
    int k = snprintf(out, size,
                     "{\"on\":%s,\"w\":%d,\"h\":%d,\"hz\":%.2f,\"latency_ms\":%.1f,\"baseline_m\":%.2f,\"f_px\":%.1f,"
                     "\"seq\":%u,\"t\":%.3f,\"exp_ms\":%.3f,\"gain\":%.2f,\"mean\":[%.1f,%.1f],\"valid\":[%s,%s],"
                     "\"fault\":[\"%s\",\"%s\"],\"noise\":%.2f,\"frame_ms\":%.2f,\"slice_ms\":%.3f}",
                     c->on ? "true" : "false", CAM_W, CAM_H, (double)WORLD_STEPS_PER_S / CAM_PERIOD_STEPS,
                     CAM_LATENCY_STEPS * PHYS_MS_PER_S / (double)WORLD_STEPS_PER_S, CAM_BASELINE_M, CAM_F_PX, (unsigned)f->seq,
                     ((double)f->t_us / (double)PHYS_US_PER_MS - (double)w->epoch_ms) / PHYS_MS_PER_S, (double)f->exp_ms, (double)f->gain, (double)f->mean[CAM_LEFT],
                     (double)f->mean[CAM_RIGHT], (f->seq > 0u && f->valid[CAM_LEFT]) ? "true" : "false",
                     (f->seq > 0u && f->valid[CAM_RIGHT]) ? "true" : "false",
                     k_fault[(c->fault[CAM_LEFT] < CAM_FAULT_COUNT) ? c->fault[CAM_LEFT] : CAM_FAULT_NONE],
                     k_fault[(c->fault[CAM_RIGHT] < CAM_FAULT_COUNT) ? c->fault[CAM_RIGHT] : CAM_FAULT_NONE], c->noise, c->frame_ms,
                     c->slice_ms);
    if (k < 0 || (size_t)k >= size) {
        k = snprintf(out, size, "{}");
        if (k < 0 || (size_t)k >= size) return 0u;
    }
    return (size_t)k;
}
