/**
 * @file sitl_main.c
 * @brief azos_sitl: software-in-the-loop simulator. Runs the three AZOS flight-control lanes
 *        against the helicopter model in real time and serves the ground station
 *        (docs/icd/ground-station-protocol.md).
 *
 * Test equipment: not airborne software.
 */
#include <math.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fcs_internal.h"
#include "server.h"
#include "world.h"

#ifdef _WIN32
#include <windows.h>
#include <shellapi.h>
#else
#include <errno.h>
#include <sys/stat.h>
#include <time.h>
#endif

#define FRAME_HZ 30.0
#define STATUS_HZ 4.0
#define MAX_STEPS_PER_LOOP 400u /* 250 ms of simulated time */
#define R2D (180.0 / 3.14159265358979323846)
#define WF_TO_KGH 220.0

static world_t W;
static volatile sig_atomic_t g_quit = 0;
static bool g_paused = false;
static double g_speed = 1.0;
static uint32_t g_ev_read = 0, g_rep_read = 0;
static uint32_t g_miscompares[HAL_LANES];
static bool g_mis_prev[HAL_LANES];

static const char *const k_phase[] = { "POWER_UP", "PBIT", "GROUND_OFF", "MAINTENANCE", "ENGINE_START",
                                       "GROUND_IDLE", "GROUND_RUN", "TAKEOFF", "HOVER", "FORWARD_FLIGHT",
                                       "LANDING", "AUTOROTATION", "SHUTDOWN", "PBIT_FAIL" };
static const char *const k_law[] = { "NORMAL", "DEGRADED", "DIRECT" };
static const char *const k_eng[] = { "OFF", "CRANK", "LIGHTOFF", "ACCEL", "IDLE", "FLY", "OEI",
                                     "RELIGHT", "SHUTDOWN", "MOTOR", "ABORT", "FAILED" };
static const char *const k_abort[] = { "NONE", "SWITCH", "CRANK", "NO LIGHT", "HOT", "HUNG", "TIMEOUT" };
static const char *const k_health[] = { "OK", "DEGRADED", "FAILED" };
static const char *const k_lane_state[] = { "OFF", "BOOT", "PBIT", "OPERATE", "FAILED", "HALTED" };
static const char *const k_bit[] = { "IDLE", "RUNNING", "PASS", "FAIL" };
static const char *const k_axis[] = { "GROUND", "TRC", "ACAH", "SPEED", "ATTITUDE", "RATE", "DIRECT", "MAINT", "FLARE" };
static const char *const k_yaw[] = { "GROUND", "HDG HOLD", "RATE", "COORD", "DIRECT" };
static const char *const k_heave[] = { "GROUND", "ALT HOLD", "VSPEED", "NR GOV", "DIRECT" };
static const char *const k_ap[] = { "ALT", "HDG", "SPD", "NAV", "HOVER", "AUTO T/O", "AUTO LAND" };
static const char *const k_hover[] = { "NONE", "DECEL", "HOLD" };
static const char *const k_cas_level[] = { "NONE", "ADVISORY", "CAUTION", "WARNING" };
static const char *const k_sw[] = { "OFF", "IDLE", "FLY" };
static const char *const k_act[] = { "fwd", "left", "right", "tail" };
static const char *const k_lane_fault[] = { "none", "halt", "hardover", "babble" };

#define N_OF(a) ((int)(sizeof(a) / sizeof((a)[0])))

static const char *name_of(const char *const *t, int n, int i)
{
    return (i >= 0 && i < n) ? t[i] : "?";
}

/* ---- Clock ---------------------------------------------------------------------------------- */

static double now_s(void)
{
#ifdef _WIN32
    static LARGE_INTEGER f;
    LARGE_INTEGER c;
    if (f.QuadPart == 0) QueryPerformanceFrequency(&f);
    QueryPerformanceCounter(&c);
    return (double)c.QuadPart / (double)f.QuadPart;
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
#endif
}

/* ---- JSON buffer ------------------------------------------------------------------------------ */

typedef struct {
    char *p;
    size_t n, cap;
} jbuf_t;

static void jb_reset(jbuf_t *b)
{
    if (b->p == NULL) {
        b->cap = 1u << 17;
        b->p = (char *)malloc(b->cap);
    }
    b->n = 0;
    if (b->p != NULL) b->p[0] = '\0';
}

static void jb_add(jbuf_t *b, const char *fmt, ...)
{
    va_list ap;
    int k;
    if (b->p == NULL) return;
    for (;;) {
        va_start(ap, fmt);
        k = vsnprintf(b->p + b->n, b->cap - b->n, fmt, ap);
        va_end(ap);
        if (k < 0) return;
        if (b->n + (size_t)k < b->cap) {
            b->n += (size_t)k;
            return;
        }
        {
            char *q = (char *)realloc(b->p, b->cap * 2u);
            if (q == NULL) return;
            b->p = q;
            b->cap *= 2u;
        }
    }
}

static void jb_str(jbuf_t *b, const char *s)
{
    jb_add(b, "\"");
    for (; *s != '\0'; s++) {
        unsigned char c = (unsigned char)*s;
        if (c == '"' || c == '\\') jb_add(b, "\\%c", c);
        else if (c == '\n') jb_add(b, "\\n");
        else if (c < 0x20u) jb_add(b, "\\u%04x", c);
        else jb_add(b, "%c", c);
    }
    jb_add(b, "\"");
}

static void jb_num(jbuf_t *b, double v)
{
    if (isfinite(v)) jb_add(b, "%.6g", v);
    else jb_add(b, "null");
}

static void send_buf(int client, const jbuf_t *b)
{
    server_send(client, b->p, b->n);
}

/* ---- Signals (one function builds both the schema and the frame values) --------------------- */

typedef struct {
    jbuf_t *b;
    bool schema;
    int n;
} sigctx_t;

static void sig(sigctx_t *s, const char *name, const char *unit, const char *group, const char *const *en, int en_n, double v)
{
    if (s->n > 0) jb_add(s->b, ",");
    if (s->schema) {
        int i;
        jb_add(s->b, "{\"name\":\"%s\",\"unit\":\"%s\",\"group\":\"%s\"", name, unit, group);
        if (en != NULL) {
            jb_add(s->b, ",\"enum\":[");
            for (i = 0; i < en_n; i++) jb_add(s->b, "%s\"%s\"", i ? "," : "", en[i]);
            jb_add(s->b, "]");
        }
        jb_add(s->b, "}");
    } else {
        jb_num(s->b, v);
    }
    s->n++;
}

#define S(name, unit, v) sig(s, name, unit, grp, NULL, 0, (v))
#define SE(name, tab, v) sig(s, name, "", grp, tab, N_OF(tab), (v))

static void signals(sigctx_t *s)
{
    const heli_t *h = &W.heli;
    uint8_t src = world_fcs_lane(&W);
    const sim_lane_t *SL = &W.lane[src];
    bool ok = SL->tlm_ok && SL->run == LP_RUNNING;
    const msg_tlm_fcs_t *f = &SL->tlm.fcs;
    const msg_tlm_eng_t *e = &SL->tlm.eng;
    const msg_tlm_health_t *hl = &SL->tlm.health;
    const double X = NAN;
    const char *grp;
    char nm[48];
    int i, k;
    double wn = h->wind[0], we = h->wind[1];
    int cw = 0, cc = 0, ca = 0;

    grp = "Aircraft (truth)";
    S("sim.pos_n", "m", h->pos[0]);
    S("sim.pos_e", "m", h->pos[1]);
    S("sim.alt", "m", heli_height(h));
    S("sim.vn", "m/s", h->vel_ned[0]);
    S("sim.ve", "m/s", h->vel_ned[1]);
    S("sim.vd", "m/s", h->vel_ned[2]);
    S("sim.u", "m/s", h->vel[0]);
    S("sim.v", "m/s", h->vel[1]);
    S("sim.w", "m/s", h->vel[2]);
    S("sim.tas", "m/s", h->tas);
    S("sim.gs", "m/s", sqrt(h->vel_ned[0] * h->vel_ned[0] + h->vel_ned[1] * h->vel_ned[1]));
    S("sim.phi", "deg", h->phi * R2D);
    S("sim.theta", "deg", h->theta * R2D);
    S("sim.psi", "deg", fmod(h->psi * R2D + 720.0, 360.0));
    S("sim.p", "deg/s", h->p * R2D);
    S("sim.q", "deg/s", h->q * R2D);
    S("sim.r", "deg/s", h->r * R2D);
    S("sim.nz", "g", -h->acc[2] / 9.80665);
    S("sim.wow", "", h->wow ? 1.0 : 0.0);
    S("sim.wind_n", "m/s", wn);
    S("sim.wind_e", "m/s", we);

    grp = "Rotor and engines (truth)";
    S("sim.nr", "%", heli_nr(h));
    S("sim.thrust_kn", "kN", h->thrust / 1000.0);
    S("sim.power_kw", "kW", h->power_req / 1000.0);
    S("sim.tr_thrust_kn", "kN", h->tr_thrust / 1000.0);
    for (k = 0; k < 2; k++) {
        snprintf(nm, sizeof(nm), "sim.eng%d_n1", k + 1);
        S(nm, "%", h->eng[k].n1);
        snprintf(nm, sizeof(nm), "sim.eng%d_tot", k + 1);
        S(nm, "degC", h->eng[k].tot);
        snprintf(nm, sizeof(nm), "sim.eng%d_tq", k + 1);
        S(nm, "%", h->eng[k].torque);
        snprintf(nm, sizeof(nm), "sim.eng%d_running", k + 1);
        S(nm, "", h->eng[k].lit ? 1.0 : 0.0);
    }

    grp = "Actuators (truth)";
    S("sim.act_fwd", "", h->act[0]);
    S("sim.act_left", "", h->act[1]);
    S("sim.act_right", "", h->act[2]);
    S("sim.act_tail", "", h->act[3]);
    S("sim.coll_deg", "deg", h->coll_deg);
    S("sim.lon_deg", "deg", h->lon_deg);
    S("sim.lat_deg", "deg", h->lat_deg);
    S("sim.tr_deg", "deg", h->tr_deg);
    S("sim.hyd1", "bar", h->hyd[0]);
    S("sim.hyd2", "bar", h->hyd[1]);

    grp = "FCS";
    if (ok) {
        for (i = 0; i < hl->n_cas && i < (int)FCS_CAS_MAX; i++) {
            fcs_cas_level_t lv = fcs_cas_table()[hl->cas[i]].level;
            cw += (lv == CAS_WARNING);
            cc += (lv == CAS_CAUTION);
            ca += (lv == CAS_ADVISORY);
        }
    }
    SE("fcs.phase", k_phase, ok ? f->phase : X);
    SE("fcs.law", k_law, ok ? f->law : X);
    SE("fcs.hover", k_hover, ok ? f->hover_phase : X);
    S("fcs.phi", "deg", ok ? f->nav.phi * R2D : X);
    S("fcs.theta", "deg", ok ? f->nav.theta * R2D : X);
    S("fcs.psi", "deg", ok ? fmod(f->nav.psi * R2D + 720.0, 360.0) : X);
    S("fcs.p", "deg/s", ok ? f->nav.p * R2D : X);
    S("fcs.q", "deg/s", ok ? f->nav.q * R2D : X);
    S("fcs.r", "deg/s", ok ? f->nav.r * R2D : X);
    S("fcs.ias", "m/s", ok ? f->nav.ias : X);
    S("fcs.gs", "m/s", ok ? f->nav.gs : X);
    S("fcs.alt", "m", ok ? f->nav.alt : X);
    S("fcs.agl", "m", ok ? f->nav.agl : X);
    S("fcs.hdot", "m/s", ok ? f->nav.hdot : X);
    S("fcs.vx", "m/s", ok ? f->nav.vx : X);
    S("fcs.vy", "m/s", ok ? f->nav.vy : X);
    S("fcs.nr", "%", ok ? e->nr : X);
    S("fcs.pilot_lon", "", ok ? f->pilot.lon : X);
    S("fcs.pilot_lat", "", ok ? f->pilot.lat : X);
    S("fcs.pilot_coll", "", ok ? f->pilot.coll : X);
    S("fcs.pilot_ped", "", ok ? f->pilot.ped : X);
    S("fcs.cmd_theta", "deg", ok ? f->theta_cmd * R2D : X);
    S("fcs.cmd_phi", "deg", ok ? f->phi_cmd * R2D : X);
    S("fcs.cmd_psi", "deg", ok ? fmod(f->psi_ref * R2D + 720.0, 360.0) : X);
    S("fcs.cmd_hdot", "m/s", ok ? f->hdot_cmd : X);
    S("fcs.cmd_vx", "m/s", ok ? f->vx_cmd : X);
    S("fcs.cmd_vy", "m/s", ok ? f->vy_cmd : X);
    S("fcs.cmd_alt", "m", ok ? f->alt_ref : X);
    S("fcs.out_coll", "", ok ? f->axis[0] : X);
    S("fcs.out_lon", "", ok ? f->axis[1] : X);
    S("fcs.out_lat", "", ok ? f->axis[2] : X);
    S("fcs.out_ped", "", ok ? f->axis[3] : X);
    S("fcs.servo_fwd", "", ok ? f->servo_voted[0] : X);
    S("fcs.servo_left", "", ok ? f->servo_voted[1] : X);
    S("fcs.servo_right", "", ok ? f->servo_voted[2] : X);
    S("fcs.servo_tail", "", ok ? f->servo_voted[3] : X);
    SE("fcs.eng1_state", k_eng, ok ? e->state[0] : X);
    S("fcs.eng1_wf", "kg/h", ok ? e->wf[0] * WF_TO_KGH : X);
    SE("fcs.eng1_abort", k_abort, ok ? e->abort_reason[0] : X);
    S("fcs.eng1_relights", "", ok ? e->relights[0] : X);
    SE("fcs.eng2_state", k_eng, ok ? e->state[1] : X);
    S("fcs.eng2_wf", "kg/h", ok ? e->wf[1] * WF_TO_KGH : X);
    SE("fcs.eng2_abort", k_abort, ok ? e->abort_reason[1] : X);
    S("fcs.eng2_relights", "", ok ? e->relights[1] : X);
    S("fcs.cas_warn", "", ok ? cw : X);
    S("fcs.cas_caut", "", ok ? cc : X);
    S("sim.master_warning", "", W.annunc.master_warning ? 1.0 : 0.0);
    S("sim.master_caution", "", W.annunc.master_caution ? 1.0 : 0.0);
    S("fcs.cas_adv", "", ok ? ca : X);

    for (i = 0; i < (int)HAL_LANES; i++) {
        const sim_lane_t *L = &W.lane[i];
        bool lok = L->tlm_ok && L->run == LP_RUNNING;
        char g[8];
        snprintf(g, sizeof(g), "Lane %c", 'A' + i);
        grp = g;
#define LN(suffix) (snprintf(nm, sizeof(nm), "lane%c." suffix, 'A' + i), nm)
        S(LN("engaged"), "", L->relay ? 1.0 : 0.0);
        SE(LN("health"), k_health, lok ? L->tlm.health.health : (double)HEALTH_FAILED);
        S(LN("servo_fwd"), "", lok ? L->tlm.fcs.servo_lane[i][0] : X);
        S(LN("servo_left"), "", lok ? L->tlm.fcs.servo_lane[i][1] : X);
        S(LN("servo_right"), "", lok ? L->tlm.fcs.servo_lane[i][2] : X);
        S(LN("servo_tail"), "", lok ? L->tlm.fcs.servo_lane[i][3] : X);
        S(LN("miscompare"), "", ok ? f->miscompare[i] : X);
        S(LN("cpu"), "%", lok ? L->tlm.cpu_pct10 / 10.0 : X);
        S(LN("claw_us"), "us", lok ? L->tlm.claw_us : X);
        S(LN("overruns"), "", lok ? L->tlm.overruns : X);
#undef LN
    }
}

static jbuf_t g_jb;

static void send_schema(int client)
{
    sigctx_t s;
    jb_reset(&g_jb);
    jb_add(&g_jb, "{\"type\":\"schema\",\"rate_hz\":%g,\"signals\":[", FRAME_HZ);
    s.b = &g_jb;
    s.schema = true;
    s.n = 0;
    signals(&s);
    jb_add(&g_jb, "]}");
    send_buf(client, &g_jb);
}

static double sim_t(void)
{
    return (double)(W.ms - W.epoch_ms) / 1000.0;
}

static void send_frame(void)
{
    sigctx_t s;
    jb_reset(&g_jb);
    jb_add(&g_jb, "{\"type\":\"frame\",\"t\":%.3f,\"v\":[", sim_t());
    s.b = &g_jb;
    s.schema = false;
    s.n = 0;
    signals(&s);
    jb_add(&g_jb, "]}");
    send_buf(-1, &g_jb);
}

/* ---- Status ----------------------------------------------------------------------------------- */

static const char *lane_state_name(const sim_lane_t *L)
{
    if (!L->powered) return "OFF";
    if (L->run == LP_HALTED) return "HALTED";
    if (L->run != LP_RUNNING || !L->tlm_ok) return "BOOT";
    return name_of(k_lane_state, N_OF(k_lane_state), L->tlm.fcs.lane_state);
}

static void injected(jbuf_t *b)
{
    int i, g, n = 0;
    char t[96];
#define ADD() do { jb_add(b, n++ ? "," : ""); jb_str(b, t); } while (0)
    for (i = 0; i < (int)HAL_LANES; i++) {
        const sim_lane_t *L = &W.lane[i];
        for (g = 0; g < SF_COUNT; g++) {
            const sensor_fault_t *f = &L->sf[g];
            if (f->mode == FM_NONE) continue;
            if (f->value != 0.0) snprintf(t, sizeof(t), "%s %c %s %g", world_sensor_name((uint8_t)g), 'A' + i, world_mode_name(f->mode), f->value);
            else snprintf(t, sizeof(t), "%s %c %s", world_sensor_name((uint8_t)g), 'A' + i, world_mode_name(f->mode));
            ADD();
        }
        if (L->lane_fault != LF_NONE) {
            snprintf(t, sizeof(t), "lane %c %s", 'A' + i, k_lane_fault[L->lane_fault]);
            ADD();
        }
    }
    for (i = 0; i < 2; i++) {
        if (W.eng_flameout[i]) { snprintf(t, sizeof(t), "eng %d flameout", i + 1); ADD(); }
        if (W.eng_hotstart[i]) { snprintf(t, sizeof(t), "eng %d hotstart", i + 1); ADD(); }
        if (W.eng_hungstart[i]) { snprintf(t, sizeof(t), "eng %d hungstart", i + 1); ADD(); }
        if (W.hyd_fail[i]) { snprintf(t, sizeof(t), "hyd %d fail", i + 1); ADD(); }
    }
    for (i = 0; i < HELI_ACTS; i++) {
        if (W.act_fault[i] != 0u) {
            snprintf(t, sizeof(t), "act %s %s", k_act[i], W.act_fault[i] == 1u ? "jam" : "slow");
            ADD();
        }
    }
#undef ADD
}

static void send_status(void)
{
    uint8_t src = world_fcs_lane(&W);
    const sim_lane_t *SL = &W.lane[src];
    bool ok = SL->tlm_ok && SL->run == LP_RUNNING;
    const msg_tlm_fcs_t *f = &SL->tlm.fcs;
    const msg_tlm_health_t *hl = &SL->tlm.health;
    jbuf_t *b = &g_jb;
    int i, n;

    jb_reset(b);
    jb_add(b, "{\"type\":\"status\",\"t\":%.2f,\"paused\":%s,\"speed\":%g,\"crashed\":%s,\"crash_reason\":",
           sim_t(), g_paused ? "true" : "false", g_speed, W.heli.crashed ? "true" : "false");
    jb_str(b, W.heli.crashed ? W.heli.crash_reason : "");
    jb_add(b, ",\"phase\":\"%s\",\"law\":\"%s\"", ok ? name_of(k_phase, N_OF(k_phase), f->phase) : "---",
           ok ? name_of(k_law, N_OF(k_law), f->law) : "---");
    jb_add(b, ",\"modes\":{\"pitch\":\"%s\",\"roll\":\"%s\",\"yaw\":\"%s\",\"heave\":\"%s\",\"ap\":[",
           ok ? name_of(k_axis, N_OF(k_axis), f->pitch_mode) : "---", ok ? name_of(k_axis, N_OF(k_axis), f->roll_mode) : "---",
           ok ? name_of(k_yaw, N_OF(k_yaw), f->yaw_mode) : "---", ok ? name_of(k_heave, N_OF(k_heave), f->heave_mode) : "---");
    for (i = 0, n = 0; ok && i < N_OF(k_ap); i++) {
        if ((f->ap & (1u << i)) != 0u) jb_add(b, "%s\"%s\"", n++ ? "," : "", k_ap[i]);
    }
    jb_add(b, "],\"armed\":[],\"hover\":");
    if (ok && f->hover_phase != (uint8_t)HOVER_NONE) {
        jb_str(b, name_of(k_hover, N_OF(k_hover), f->hover_phase));
    } else {
        jb_add(b, "null");
    }
    jb_add(b, "}");
    jb_add(b, ",\"sel\":{\"hdg\":%.1f,\"alt\":%.1f,\"spd\":%.1f,\"wp_n\":%.1f,\"wp_e\":%.1f}", W.ck.sel_hdg_deg,
           W.ck.sel_alt, W.ck.sel_spd, W.ck.wp_n, W.ck.wp_e);

    jb_add(b, ",\"lanes\":[");
    for (i = 0; i < (int)HAL_LANES; i++) {
        const sim_lane_t *L = &W.lane[i];
        bool lok = L->tlm_ok && L->run == LP_RUNNING;
        const char *impl = (L->fcs.p0.claw != NULL) ? L->fcs.p0.claw->name : "";
        if (strlen(impl) > 3u && impl[1] == ':') impl += 3;
        jb_add(b, "%s{\"id\":\"%c\",\"engaged\":%s,\"state\":\"%s\",\"health\":\"%s\",\"pbit\":\"%s\",\"impl\":", i ? "," : "",
               'A' + i, L->relay ? "true" : "false", lane_state_name(L),
               lok ? name_of(k_health, N_OF(k_health), L->tlm.health.health) : "FAILED",
               lok ? name_of(k_bit, N_OF(k_bit), L->tlm.health.pbit) : "---");
        jb_str(b, impl);
        jb_add(b, ",\"cpu_pct\":%.1f,\"max_exec_us\":%u,\"overruns\":%u,\"miscompares\":%u,\"faults\":%u,\"boots\":%u}",
               lok ? L->tlm.cpu_pct10 / 10.0 : 0.0, lok ? (unsigned)L->tlm.claw_max_us : 0u,
               lok ? (unsigned)L->tlm.overruns : 0u, (unsigned)g_miscompares[i],
               lok ? (unsigned)L->tlm.health.faults_active : 0u, (unsigned)L->boots);
    }
    jb_add(b, "]");

    jb_add(b, ",\"engines\":[");
    for (i = 0; i < 2; i++) {
        jb_add(b, "%s{\"id\":%d,\"switch\":\"%s\",\"state\":\"%s\",\"abort\":\"%s\",\"relights\":%d}",
               i ? "," : "", i + 1, name_of(k_sw, N_OF(k_sw), W.ck.eng_sw[i]),
               ok ? name_of(k_eng, N_OF(k_eng), SL->tlm.eng.state[i]) : "---",
               ok ? name_of(k_abort, N_OF(k_abort), SL->tlm.eng.abort_reason[i]) : "---",
               ok ? (int)SL->tlm.eng.relights[i] : 0);
    }
    jb_add(b, "]");

    jb_add(b, ",\"cas\":[");
    for (i = 0, n = 0; ok && i < hl->n_cas && i < (int)FCS_CAS_MAX; i++) {
        const fcs_cas_def_t *d = &fcs_cas_table()[hl->cas[i]];
        jb_add(b, "%s{\"level\":\"%s\",\"text\":", n++ ? "," : "", name_of(k_cas_level, N_OF(k_cas_level), d->level));
        jb_str(b, d->text);
        jb_add(b, ",\"new\":%s}", (hl->cas_unack & (1u << i)) ? "true" : "false");
    }
    jb_add(b, "]");
    /* cockpit annunciators as driven through the HAL (hardware truth, not the P3 display path) */
    jb_add(b, ",\"annunc\":{\"master_warning\":%s,\"master_caution\":%s,\"aural\":",
           W.annunc.master_warning ? "true" : "false", W.annunc.master_caution ? "true" : "false");
    if (W.annunc.aural > 0u && W.annunc.aural <= (uint8_t)CAS_COUNT) {
        jb_str(b, fcs_cas_table()[W.annunc.aural - 1u].text);
    } else {
        jb_add(b, "null");
    }
    jb_add(b, "}");

    {
        char rig[32] = "";
        if (ok && hl->rig_act < HAL_ACTS) snprintf(rig, sizeof(rig), "%s %+.2f", k_act[hl->rig_act], hl->rig_pos);
        jb_add(b, ",\"maint\":{\"active\":%s,\"ibit\":\"%s\",\"ibit_progress\":%u,\"rig\":\"%s\"}",
               (ok && hl->maint_active) ? "true" : "false", ok ? name_of(k_bit, N_OF(k_bit), hl->ibit) : "IDLE",
               ok ? (unsigned)hl->ibit_progress : 0u, rig);
    }
    jb_add(b, ",\"injected\":[");
    injected(b);
    jb_add(b, "]}");
    send_buf(-1, b);
}

static void drain_events(void)
{
    if (W.ev_count - g_ev_read > WORLD_EVENTS) g_ev_read = W.ev_count - WORLD_EVENTS;
    while (g_ev_read != W.ev_count) {
        const world_event_t *e = &W.ev[g_ev_read % WORLD_EVENTS];
        jb_reset(&g_jb);
        jb_add(&g_jb, "{\"type\":\"event\",\"t\":%.2f,\"level\":\"%s\",\"text\":", e->t, e->level);
        jb_str(&g_jb, e->text);
        jb_add(&g_jb, "}");
        send_buf(-1, &g_jb);
        printf("[%8.2f] %-5s %s\n", e->t, e->level, e->text);
        g_ev_read++;
    }
    if (W.rep_count - g_rep_read > WORLD_REPLIES) g_rep_read = W.rep_count - WORLD_REPLIES;
    while (g_rep_read != W.rep_count) {
        uint8_t lane = W.rep[g_rep_read % WORLD_REPLIES].lane;
        int n = 0;
        jb_reset(&g_jb);
        jb_add(&g_jb, "{\"type\":\"maint_reply\",\"lane\":\"%c\",\"lines\":[", 'A' + lane);
        while (g_rep_read != W.rep_count && W.rep[g_rep_read % WORLD_REPLIES].lane == lane) {
            jb_add(&g_jb, n++ ? "," : "");
            jb_str(&g_jb, W.rep[g_rep_read % WORLD_REPLIES].text);
            g_rep_read++;
        }
        jb_add(&g_jb, "]}");
        send_buf(-1, &g_jb);
    }
}

static void update_counters(void)
{
    uint8_t src = world_fcs_lane(&W);
    const sim_lane_t *SL = &W.lane[src];
    int i;
    if (!SL->tlm_ok) return;
    for (i = 0; i < (int)HAL_LANES; i++) {
        bool m = SL->tlm.fcs.miscompare[i] > 0.06f;
        if (m && !g_mis_prev[i]) g_miscompares[i]++;
        g_mis_prev[i] = m;
    }
}

/* ---- Commands --------------------------------------------------------------------------------- */

static int lane_of(const char *s)
{
    if (s == NULL || s[1] != '\0') return -1;
    if (s[0] >= 'A' && s[0] <= 'C') return s[0] - 'A';
    if (s[0] >= 'a' && s[0] <= 'c') return s[0] - 'a';
    return -1;
}

static int find(const char *const *t, int n, const char *s)
{
    int i;
    for (i = 0; s != NULL && i < n; i++) {
        if (strcmp(t[i], s) == 0) return i;
    }
    return -1;
}

static bool num(const char *s, double *v)
{
    char *end;
    if (s == NULL) return false;
    *v = strtod(s, &end);
    return end != s && *end == '\0' && isfinite(*v);
}

static double clampd(double v, double lo, double hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static bool cmd_fault(char **tok, int n)
{
    double v = 0.0;
    int i, k;
    if (n == 2 && strcmp(tok[1], "clear") == 0) {
        for (i = 0; i < (int)HAL_LANES; i++) {
            memset(W.lane[i].sf, 0, sizeof(W.lane[i].sf));
            W.lane[i].lane_fault = LF_NONE;
        }
        memset(W.eng_flameout, 0, sizeof(W.eng_flameout));
        memset(W.eng_hotstart, 0, sizeof(W.eng_hotstart));
        memset(W.eng_hungstart, 0, sizeof(W.eng_hungstart));
        memset(W.hyd_fail, 0, sizeof(W.hyd_fail));
        memset(W.act_fault, 0, sizeof(W.act_fault));
        world_event(&W, "INFO", "All injected faults removed");
        return true;
    }
    if (n < 4) return false;
    if (strcmp(tok[1], "lane") == 0) {
        int l = lane_of(tok[2]);
        int m = find(k_lane_fault, N_OF(k_lane_fault), tok[3]);
        if (l < 0 || m < 0 || n != 4) return false;
        W.lane[l].lane_fault = (uint8_t)m;
        world_event(&W, m ? "WARN" : "INFO", "Injected: lane %c processor %s", 'A' + l, tok[3]);
        return true;
    }
    if (strcmp(tok[1], "eng") == 0 || strcmp(tok[1], "hyd") == 0) {
        int e = atoi(tok[2]) - 1;
        if (e < 0 || e > 1 || n != 4) return false;
        if (strcmp(tok[1], "eng") == 0) {
            if (strcmp(tok[3], "none") == 0) {
                W.eng_flameout[e] = false; W.eng_hotstart[e] = false; W.eng_hungstart[e] = false;
            }
            else if (strcmp(tok[3], "flameout") == 0) W.eng_flameout[e] = true;
            else if (strcmp(tok[3], "blowout") == 0) W.eng_blowout[e] = (int)(WORLD_STEPS_PER_S / 5u);
            else if (strcmp(tok[3], "hotstart") == 0) W.eng_hotstart[e] = true;
            else if (strcmp(tok[3], "hungstart") == 0) W.eng_hungstart[e] = true;
            else return false;
        } else {
            if (strcmp(tok[3], "none") == 0) W.hyd_fail[e] = false;
            else if (strcmp(tok[3], "fail") == 0) W.hyd_fail[e] = true;
            else return false;
        }
        world_event(&W, strcmp(tok[3], "none") ? "WARN" : "INFO", "Injected: %s %d %s", tok[1], e + 1, tok[3]);
        return true;
    }
    if (strcmp(tok[1], "act") == 0) {
        int a = find(k_act, N_OF(k_act), tok[2]);
        if (a < 0 || n != 4) return false;
        if (strcmp(tok[3], "none") == 0) W.act_fault[a] = 0;
        else if (strcmp(tok[3], "jam") == 0) W.act_fault[a] = 1;
        else if (strcmp(tok[3], "slow") == 0) W.act_fault[a] = 2;
        else return false;
        world_event(&W, strcmp(tok[3], "none") ? "WARN" : "INFO", "Injected: actuator %s %s", tok[2], tok[3]);
        return true;
    }
    for (k = 0; k < SF_COUNT; k++) {
        if (strcmp(tok[1], world_sensor_name((uint8_t)k)) == 0) break;
    }
    {
        int l = lane_of(tok[2]);
        int m;
        sensor_fault_t *f;
        for (m = 0; m < FM_COUNT; m++) {
            if (strcmp(tok[3], world_mode_name((uint8_t)m)) == 0) break;
        }
        if (k == SF_COUNT || l < 0 || m == FM_COUNT || n > 5) return false;
        if (n == 5 && !num(tok[4], &v)) return false;
        f = &W.lane[l].sf[k];
        f->mode = (uint8_t)m;
        f->value = v;
        f->t0 = sim_t();
        f->frozen = false;
        world_event(&W, m ? "WARN" : "INFO", "Injected: %s lane %c %s%s%s", tok[1], 'A' + l, tok[3], n == 5 ? " " : "", n == 5 ? tok[4] : "");
    }
    return true;
}

static bool cmd_maint(char *line)
{
    /* "maint <lane> <command ...>" */
    char *p = line + 6;
    int l;
    char lane[4] = { 0 };
    if (strlen(p) < 3u || p[1] != ' ') return false;
    lane[0] = p[0];
    l = lane_of(lane);
    if (l < 0) return false;
    p += 2;
    if (strncmp(p, "rig", 3) == 0 || strcmp(p, "ibit") == 0) {
        int i;
        for (i = 0; i < (int)HAL_LANES; i++) world_maint(&W, (uint8_t)i, p); /* the lanes rig together */
    } else {
        world_maint(&W, (uint8_t)l, p);
    }
    return true;
}

static void command(int client, const char *text)
{
    char line[512];
    char *tok[12];
    int n = 0;
    bool ok = false;
    double a, b, c, d;
    char *q;
    snprintf(line, sizeof(line), "%s", text);
    {
        size_t L = strlen(line);
        while (L > 0u && (line[L - 1u] == '\r' || line[L - 1u] == '\n' || line[L - 1u] == ' ')) line[--L] = '\0';
    }
    if (strncmp(line, "maint ", 6) == 0) {
        if (!cmd_maint(line)) world_event(&W, "WARN", "Rejected command: %s", line);
        return;
    }
    {
        char tmp[512];
        snprintf(tmp, sizeof(tmp), "%s", line);
        for (q = strtok(tmp, " "); q != NULL && n < 12; q = strtok(NULL, " ")) tok[n++] = q;
        if (n == 0) return;

        if (strcmp(tok[0], "in") == 0 && n == 5 && num(tok[1], &a) && num(tok[2], &b) && num(tok[3], &c) && num(tok[4], &d)) {
            W.ck.lon = clampd(a, -1, 1);
            W.ck.lat = clampd(b, -1, 1);
            W.ck.coll = clampd(c, 0, 1);
            W.ck.ped = clampd(d, -1, 1);
            ok = true;
        } else if (strcmp(tok[0], "btn") == 0 && n == 2) {
            static const char *const names[] = { "ap_alt", "ap_hdg", "ap_spd", "ap_nav", "hover", "auto_to",
                                                 "auto_land", "ap_off", "fcc_reset", "ibit", "mw_ack",
                                                 "mc_ack" };
            int i = find(names, N_OF(names), tok[1]);
            if (i >= 0) {
                world_button(&W, 1u << i);
                ok = true;
            }
        } else if (strcmp(tok[0], "sw") == 0 && n >= 3) {
            if ((strcmp(tok[1], "eng1") == 0 || strcmp(tok[1], "eng2") == 0) && n == 3) {
                int v = find(k_sw, N_OF(k_sw), tok[2]);
                if (v >= 0) {
                    W.ck.eng_sw[tok[1][3] - '1'] = (uint8_t)v;
                    world_event(&W, "INFO", "Engine %c switch %s", tok[1][3], tok[2]);
                    ok = true;
                }
            } else if (strcmp(tok[1], "maint") == 0 && n == 3) {
                ok = (strcmp(tok[2], "ON") == 0 || strcmp(tok[2], "OFF") == 0);
                if (ok) {
                    W.ck.maint_sw = strcmp(tok[2], "ON") == 0;
                    world_event(&W, "INFO", "Maintenance switch %s", tok[2]);
                }
            } else if (strcmp(tok[1], "law") == 0 && n == 3) {
                ok = (strcmp(tok[2], "AUTO") == 0 || strcmp(tok[2], "DIRECT") == 0);
                if (ok) {
                    W.ck.direct_sw = strcmp(tok[2], "DIRECT") == 0;
                    world_event(&W, W.ck.direct_sw ? "WARN" : "INFO", "Pilot law selection %s", tok[2]);
                }
            } else if (strcmp(tok[1], "lane") == 0 && n == 4 && lane_of(tok[2]) >= 0) {
                ok = (strcmp(tok[3], "ON") == 0 || strcmp(tok[3], "OFF") == 0);
                if (ok) world_lane_power(&W, (uint8_t)lane_of(tok[2]), strcmp(tok[3], "ON") == 0);
            }
        } else if (strcmp(tok[0], "sel") == 0 && n >= 3) {
            if (strcmp(tok[1], "hdg") == 0 && n == 3 && num(tok[2], &a)) {
                W.ck.sel_hdg_deg = fmod(fmod(a, 360.0) + 360.0, 360.0);
                ok = true;
            } else if (strcmp(tok[1], "alt") == 0 && n == 3 && num(tok[2], &a)) {
                W.ck.sel_alt = clampd(a, 0.0, 3000.0);
                ok = true;
            } else if (strcmp(tok[1], "spd") == 0 && n == 3 && num(tok[2], &a)) {
                W.ck.sel_spd = clampd(a, 0.0, 75.0);
                ok = true;
            } else if (strcmp(tok[1], "wp") == 0 && n == 4 && num(tok[2], &a) && num(tok[3], &b)) {
                W.ck.wp_n = a;
                W.ck.wp_e = b;
                ok = true;
            }
        } else if (strcmp(tok[0], "fault") == 0) {
            ok = cmd_fault(tok, n);
        } else if (strcmp(tok[0], "env") == 0 && n == 5 && strcmp(tok[1], "wind") == 0 && num(tok[2], &a) &&
                   num(tok[3], &b) && num(tok[4], &c)) {
            W.wind_from = fmod(fmod(a, 360.0) + 360.0, 360.0);
            W.wind_speed = clampd(b, 0.0, 40.0);
            W.turb = clampd(c, 0.0, 1.0);
            world_event(&W, "INFO", "Wind from %.0f deg at %.1f m/s, turbulence %.2f", W.wind_from, W.wind_speed, W.turb);
            ok = true;
        } else if (strcmp(tok[0], "sim") == 0 && n >= 2) {
            if (strcmp(tok[1], "reset") == 0 && n == 3) {
                heli_reset_t m = HELI_RESET_GROUND;
                ok = true;
                if (strcmp(tok[2], "hover") == 0) m = HELI_RESET_HOVER;
                else if (strcmp(tok[2], "cruise") == 0) m = HELI_RESET_CRUISE;
                else if (strcmp(tok[2], "ground") != 0) ok = false;
                if (ok) {
                    world_reset(&W, m);
                    memset(g_miscompares, 0, sizeof(g_miscompares));
                    send_schema(-1);
                }
            } else if (strcmp(tok[1], "pause") == 0 && n == 2) {
                g_paused = true;
                ok = true;
            } else if (strcmp(tok[1], "resume") == 0 && n == 2) {
                g_paused = false;
                ok = true;
            } else if (strcmp(tok[1], "speed") == 0 && n == 3 && num(tok[2], &a)) {
                g_speed = clampd(a, 0.25, 4.0);
                ok = true;
            }
        }
    }
    if (!ok) {
        world_event(&W, "WARN", "Rejected command: %s", line);
    }
    (void)client;
}

/* ---- Main ------------------------------------------------------------------------------------- */

static void on_open(void *ctx, int client)
{
    (void)ctx;
    send_schema(client);
    printf("Ground station connected (client %d)\n", client);
}

static void on_text(void *ctx, int client, const char *text)
{
    (void)ctx;
    command(client, text);
}

static void on_sigint(int s)
{
    (void)s;
    g_quit = 1;
}

static void usage(void)
{
    printf("usage: azos_sitl [--port N] [--root DIR] [--nvm DIR] [--reset ground|hover|cruise] [--open]\n"
           "  --open  open the ground station in the default browser once the server is listening\n");
}

/** Create a directory and its parents; false when it cannot be created. */
static bool make_dirs(const char *path)
{
    char p[260];
    size_t i;
    size_t n = strlen(path);
    if ((n == 0u) || (n >= sizeof(p))) {
        return false;
    }
    memcpy(p, path, n + 1u);
    for (i = 1u; i <= n; i++) {
        if ((p[i] == '/') || (p[i] == '\\') || (p[i] == '\0')) {
            char c = p[i];
            p[i] = '\0';
#ifdef _WIN32
            if (!CreateDirectoryA(p, NULL) && (GetLastError() != ERROR_ALREADY_EXISTS)) {
                return false;
            }
#else
            if ((mkdir(p, 0777) != 0) && (errno != EEXIST)) {
                return false;
            }
#endif
            p[i] = c;
        }
    }
    return true;
}

/** Open the page in the default browser (the URL holds only the port number). */
static void open_browser(int port)
{
    char url[64];
    snprintf(url, sizeof(url), "http://localhost:%d/", port);
#ifdef _WIN32
    ShellExecuteA(NULL, "open", url, NULL, NULL, SW_SHOWNORMAL);
#else
    {
        char cmd[128];
#ifdef __APPLE__
        snprintf(cmd, sizeof(cmd), "open %s", url);
#else
        snprintf(cmd, sizeof(cmd), "xdg-open %s >/dev/null 2>&1 &", url);
#endif
        if (system(cmd) != 0) {
            printf("Could not open a browser; open %s yourself.\n", url);
        }
    }
#endif
}

int main(int argc, char **argv)
{
    int port = 8080, i;
    const char *root = "groundstation";
    const char *nvm = "build/nvm";
    heli_reset_t start = HELI_RESET_GROUND;
    bool open = false;
    server_cb_t cb = { on_open, on_text, NULL };
    double last, next_frame, next_status, budget = 0.0;

    for (i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) port = atoi(argv[++i]);
        else if (strcmp(argv[i], "--root") == 0 && i + 1 < argc) root = argv[++i];
        else if (strcmp(argv[i], "--nvm") == 0 && i + 1 < argc) nvm = argv[++i];
        else if (strcmp(argv[i], "--reset") == 0 && i + 1 < argc) {
            ++i;
            start = strcmp(argv[i], "hover") == 0 ? HELI_RESET_HOVER
                  : (strcmp(argv[i], "cruise") == 0 ? HELI_RESET_CRUISE : HELI_RESET_GROUND);
        } else if (strcmp(argv[i], "--open") == 0) {
            open = true;
        } else {
            usage();
            return 2;
        }
    }
#ifdef _WIN32
    timeBeginPeriod(1);
#endif
    if (!make_dirs(nvm)) {
        fprintf(stderr, "azos_sitl: cannot create %s; NVM will not be saved\n", nvm);
        nvm = "";
    }
    signal(SIGINT, on_sigint);
    world_init(&W, nvm);
    if (start != HELI_RESET_GROUND) world_reset(&W, start);
    if (server_open((uint16_t)port, root) != 0) {
        fprintf(stderr, "azos_sitl: cannot listen on port %d (already in use?)\n", port);
        return 1;
    }
    printf("AZOS SITL running. Open http://localhost:%d/ in a browser. Ctrl+C to stop.\n", port);
    printf("  lanes: A = %s\n         B = %s\n         C = %s\n", fcs_claw_a.name, fcs_claw_b.name, fcs_claw_c.name);
    fflush(stdout);
    if (open) {
        open_browser(port);
    }

    last = now_s();
    next_frame = last;
    next_status = last;
    while (!g_quit) {
        double t = now_s();
        double dt = t - last;
        uint32_t steps = 0;
        last = t;
        if (dt > 0.1) dt = 0.1;
        if (!g_paused) budget += dt * g_speed * (double)WORLD_STEPS_PER_S;
        while (budget >= 1.0 && steps < MAX_STEPS_PER_LOOP) {
            world_step(&W);
            budget -= 1.0;
            steps++;
        }
        /* cannot keep up: slow down instead of spiralling */
        if (budget > 0.05 * WORLD_STEPS_PER_S) budget = 0.05 * WORLD_STEPS_PER_S;
        update_counters();
        drain_events();
        if (t >= next_frame) {
            if (server_clients() > 0) send_frame();
            next_frame += 1.0 / FRAME_HZ;
            if (next_frame < t) next_frame = t + 1.0 / FRAME_HZ;
        }
        if (t >= next_status) {
            if (server_clients() > 0) send_status();
            next_status += 1.0 / STATUS_HZ;
            if (next_status < t) next_status = t + 1.0 / STATUS_HZ;
        }
        fflush(stdout);
        server_poll(1, &cb);
    }
    printf("\nStopping: saving lane NVM.\n");
    for (i = 0; i < (int)HAL_LANES; i++) W.lane[i].io.nvm_dirty = true;
    world_save_nvm(&W);
    server_close();
#ifdef _WIN32
    timeEndPeriod(1);
#endif
    return 0;
}
