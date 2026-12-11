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

#include "actuator_params.h"
#include "advice.h"
#include "app_host.h"
#include "aural.h"
#include "azos_port_host_params.h"
#include "bit_json.h"
#include "buses.h"
#include "busmon.h"
#include "cam_stream.h"
#include "commands.h"
#include "commands_params.h"
#include "fcs_internal.h"
#include "geo_start.h"
#include "fcs_vote_params.h"
#include "gtiles.h"
#include "ig_host.h"
#include "mission.h"
#include "os_json.h"
#include "pad_sim.h"
#include "scenario.h"
#include "server.h"
#include "status_params.h"
#include "world.h"

#ifdef _WIN32
#include <windows.h>
#include <shellapi.h>
#else
#include <errno.h>
#include <sys/stat.h>
#include <time.h>
#endif

static world_t W;
static ig_host_t g_ig; /* image generator link (docs/icd/cigi-ig.md) */
static aural_t g_aural; /* aural alerts: what to sound, played by the IG or the ground station (sim/aural.h) */
static advice_t g_advice; /* pilot guidance: advice of the alerts, state notes (sim/advice.h) */
static advice_in_t g_adv_in; /* what the guidance last looked at; the status takes the advice from it */
static advice_cas_t g_adv_cas[FCS_CAS_MAX];
static advice_fault_t g_adv_faults[FCS_FAULTS_MAX];
static char g_adv_inj[ADVICE_INJ_MAX][ST_INJECTED_TEXT];
static const char *g_adv_inj_p[ADVICE_INJ_MAX];
static app_host_t g_app; /* the AZOS desktop app: app windows, the IG it starts, settings (sim/app_host.h) */
static bit_track_t g_bit; /* BIT view of the lanes (sim/bit_json.c) */
static volatile sig_atomic_t g_quit = 0;
static bool g_paused = false;
static const char *g_pause_by = ""; /* who paused: ground_station, controller or command */
static double g_speed = 1.0;
static uint32_t g_ev_read = 0, g_rep_read = 0;
static uint32_t g_miscompares[HAL_LANES];
static bool g_mis_prev[HAL_LANES];
static uint32_t g_resets_seen;
static char g_geo_file[CMD_LINE_MAX]; /* the start location kept for the next start (sim/geo_start.h) */
static char g_spot_file[CMD_LINE_MAX]; /* the table of airport start spots (sim/geo_start.h) */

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
static const char *const k_axis[] = { "GROUND", "TRC", "ACAH", "SPEED", "ATTITUDE", "RATE", "DIRECT", "MAINT" };
static const char *const k_yaw[] = { "GROUND", "HDG HOLD", "RATE", "COORD", "DIRECT" };
static const char *const k_heave[] = { "GROUND", "ALT HOLD", "VSPEED", "NR GOV", "DIRECT" };
static const char *const k_ap[] = { "ALT", "HDG", "SPD", "NAV", "HOVER", "AUTO T/O", "AUTO LAND", "FMS" };
static const char *const k_hover[] = { "NONE", "DECEL", "HOLD" };
static const char *const k_arl[] = { "OFF", "GLIDE", "FLARE", "LEVEL" };
static const char *const k_agl_src[] = { "NONE", "RADAR", "PLAN", "HELD", "INVALID" };
static const char *const k_cas_level[] = { "NONE", "ADVISORY", "CAUTION", "WARNING" };
#define k_sw sim_sw_names
#define k_act sim_act_names
#define k_lane_fault sim_lane_fault_names

#define N_OF(a) ((int)(sizeof(a) / sizeof((a)[0])))

/* one status name for every value of the flight software's enumerations */
AZOS_STATIC_ASSERT(N_OF(k_phase) == (int)PH_COUNT, phase_names);
AZOS_STATIC_ASSERT(N_OF(k_law) == (int)LAW_COUNT, law_names);
AZOS_STATIC_ASSERT(N_OF(k_eng) == (int)ENG_STATE_COUNT, engine_state_names);
AZOS_STATIC_ASSERT(N_OF(k_abort) == (int)ABORT_COUNT, abort_names);
AZOS_STATIC_ASSERT(N_OF(k_lane_state) == (int)LS_COUNT, lane_state_names);
AZOS_STATIC_ASSERT(N_OF(k_axis) == (int)AX_COUNT, axis_mode_names);
AZOS_STATIC_ASSERT(N_OF(k_yaw) == (int)YAW_COUNT, yaw_mode_names);
AZOS_STATIC_ASSERT(N_OF(k_heave) == (int)HV_COUNT, heave_mode_names);

/** Components of the aircraft's vectors (north, east, down or body x, y, z). */
enum { VEC_X = 0, VEC_Y, VEC_Z };
/** Vibration channels of the FCS drive-train telemetry (fcs_dt_tlm_t vib). */
enum { VIB_1R = 0, VIB_NR, VIB_TR };
/* injected() lists the engines and the hydraulic systems in pairs */
AZOS_STATIC_ASSERT(HAL_HYD == HAL_ENGINES, hyd_systems_pair_with_engines);

/** Lane tag in front of a control-law name ("A: float, ..."), left out of the status. */
static const char k_claw_tag[] = "A: ";
/** Prefix of a maintenance command, sent to the lane as it is. */
static const char k_maint[] = "maint ";
/** Lane letter and space after "maint". */
static const char k_lane_arg[] = "A ";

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
    return (double)ts.tv_sec + (double)ts.tv_nsec * ST_S_PER_NS;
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
        b->cap = ST_JSON_INITIAL;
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
            char *q = (char *)realloc(b->p, b->cap * ST_JSON_GROWTH);
            if (q == NULL) return;
            b->p = q;
            b->cap *= ST_JSON_GROWTH;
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
        else if (c < ST_JSON_CTRL_END) jb_add(b, "\\u%04x", c);
        else jb_add(b, "%c", c);
    }
    jb_add(b, "\"");
}

static void jb_num(jbuf_t *b, double v)
{
    if (!isfinite(v)) jb_add(b, "null");
    else if (fabs(v) >= ST_NUM_FIXED_ABOVE) jb_add(b, "%.2f", v); /* positions far from the origin, to the cm */
    else jb_add(b, "%.6g", v);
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

/** Angle in degrees, 0 .. 360, of an angle in radians (headings). */
static double deg360(double rad)
{
    return fmod(rad * ST_DEG_PER_RAD + ST_WRAP_OFFSET_DEG, ST_TURN_DEG);
}

/* MCE channel state as simulated (HAL_MCE_ST_* then OFF, HALTED) and as the FCS sees it (FCS_CH_*). */
static const char *const k_mce_state[] = { "TEST", "STANDBY", "ENGAGED", "FAILED", "OFF", "HALTED" };
static const char *const k_mce_view[] = { "NO DATA", "TEST", "STANDBY", "ENGAGED", "FAILED", "LOST" };
/** States of k_mce_state after the HAL_MCE_ST_* ones. */
enum { MCE_VIEW_OFF = HAL_MCE_ST_FAILED + 1, MCE_VIEW_HALTED };

/* Backup control unit as simulated, and the common fault of the lanes ("fault common ..."). */
static const char *const k_bcu_state[] = { "OFF", "STANDBY", "ARMED", "ENGAGED", "HALTED" };
enum { BCU_VIEW_OFF = 0, BCU_VIEW_STANDBY, BCU_VIEW_ARMED, BCU_VIEW_ENGAGED, BCU_VIEW_HALTED };
#define k_common_fault sim_common_fault_names

/** Backup control unit signals (ground station FCS tab): the unit's own data, not a lane's. */
static void bcu_signals(sigctx_t *s, bool ok, const msg_tlm_fcs_t *f)
{
    static const char *const k_axis_key[BCU_AXES] = { "coll", "lon", "lat", "ped" };
    static const char *const k_gyro_key[BCU_GYROS] = { "p", "q", "r" };
    const bcu_host_t *h = &W.bcu;
    const bcu_t *b = &h->bcu;
    const char *grp = "Backup control unit";
    const double X = NAN;
    bool on = h->powered && h->fault != BCUF_HALT;
    char nm[ST_SIGNAL_NAME_TEXT];
    int view = !h->powered ? BCU_VIEW_OFF
                           : (h->fault == BCUF_HALT ? BCU_VIEW_HALTED
                                                    : (b->state == (uint8_t)BCU_ST_ENGAGED ? BCU_VIEW_ENGAGED
                                                                                           : (b->armed ? BCU_VIEW_ARMED : BCU_VIEW_STANDBY)));
    int i, a, k, n_bk = 0, n_heard = 0;
    for (a = 0; a < HELI_ACTS; a++) {
        for (k = 0; k < ACT_CH; k++) {
            const mce_chan_t *c = &W.acts.u[a].ch[k];
            n_bk += (c->powered && c->bk_mode) ? 1 : 0;
            n_heard += (on && b->ch[a][k].age < BCU_LINK_TIMEOUT_FRAMES) ? 1 : 0;
        }
    }
    SE("bcu.state", k_bcu_state, view);
    S("bcu.powered", "", h->powered ? 1.0 : 0.0);
    S("bcu.armed", "", on ? (b->armed ? 1.0 : 0.0) : X);
    S("bcu.engaged", "", bcu_host_engaged(&W) ? 1.0 : 0.0);
    S("bcu.by_pilot", "", on ? (b->by_pilot ? 1.0 : 0.0) : X);
    S("bcu.sw", "", h->sw ? 1.0 : 0.0);
    S("bcu.wow", "", on ? (((h->io.din & BCU_DIN_WOW) != 0u) ? 1.0 : 0.0) : X);
    S("bcu.fault_out", "", on ? (((h->io.dout & BCU_DOUT_FAULT) != 0u) ? 1.0 : 0.0) : X);
    S("bcu.faults", "", on ? (double)b->active : X);
    S("bcu.records", "", on ? (double)b->log_count : X);
    S("bcu.gyro_ok", "", on ? (b->gyro_ok ? 1.0 : 0.0) : X);
    S("bcu.heard", "", (double)n_heard);
    S("bcu.channels", "", (double)n_bk);
    S("bcu.lane_driven", "", on ? (double)b->n_lane : X);
    for (i = 0; i < BCU_GYROS; i++) {
        snprintf(nm, sizeof(nm), "bcu.gyro_%s", k_gyro_key[i]);
        S(nm, "deg/s", on ? (double)b->rate[i] / (double)BCU_GYRO_LSB_PER_DPS : X);
    }
    for (i = 0; i < BCU_AXES; i++) {
        snprintf(nm, sizeof(nm), "bcu.stick_%s", k_axis_key[i]);
        S(nm, "", on ? (double)b->stick[i] / (double)BCU_INCEPT_FS : X);
        snprintf(nm, sizeof(nm), "bcu.trim_%s", k_axis_key[i]);
        S(nm, "", on ? (double)b->trim[i] / ((double)BCU_TRIM_ONE * (double)BCU_Q15_ONE) : X);
    }
    for (i = 0; i < BCU_ACTS; i++) {
        snprintf(nm, sizeof(nm), "bcu.cmd_%s", k_act[i]);
        S(nm, "", on ? (double)b->servo[i] / (double)BCU_Q15_ONE : X);
    }
    SE("sim.common_fault", k_common_fault, W.common_fault);
    S("fcs.backup_active", "", ok ? (double)(f->backup & 1u) : X);
    S("fcs.backup_link", "", ok ? (((f->backup & FCS_TLM_BACKUP_LINK) != 0u) ? 1.0 : 0.0) : X);
}

/* Lane monitors as simulated (sim/mon_host.c): states in the order of mon_host_state's texts. */
static const char *const k_mon_state[] = { "OFF", "PBIT", "OK", "NO CHECK", "TRIPPED", "FAILED", "HALTED" };

/** Lane monitor signals (ground station FCS tab): each monitor's own data, not the lane's. */
static void mon_signals(sigctx_t *s, bool ok, const msg_tlm_fcs_t *f)
{
    static const char *const k_axis_key[MON_AXES] = { "coll", "lon", "lat", "ped" };
    const char *grp = "Lane monitors";
    const double X = NAN;
    char nm[ST_SIGNAL_NAME_TEXT];
    uint8_t l;
    int i, x;
    for (l = 0; l < HAL_LANES; l++) {
        /* the monitor bits as the lane sending this telemetry sees them (HLR-FCS-332) */
        int seen = 0, mok = 0, mtrip = 0;
        uint8_t a;
        for (a = 0; ok && a < HAL_ACTS; a++) {
            fcs_act_chan_t c;
            fcs_act_view_chan(f->act, a, l, &c);
            if (c.state >= FCS_CH_TEST && c.state <= FCS_CH_FAILED) {
                seen++;
                mok += ((c.disc & HAL_MCE_DISC_MON_OK) != 0u) ? 1 : 0;
                mtrip += ((c.disc & HAL_MCE_DISC_MON_TRIP) != 0u) ? 1 : 0;
            }
        }
        snprintf(nm, sizeof(nm), "fcs.mon_%c_ok", 'A' + l);
        S(nm, "", seen > 0 ? (double)mok / (double)seen : X);
        snprintf(nm, sizeof(nm), "fcs.mon_%c_trip", 'A' + l);
        S(nm, "", seen > 0 ? (mtrip > 0 ? 1.0 : 0.0) : X);
    }
    for (l = 0; l < HAL_LANES; l++) {
        const mon_unit_t *u = &W.mon[l];
        const mon_t *m = &u->mon;
        const char *st = mon_host_state(&W, l);
        bool on = u->powered && u->fault != MONF_HALT;
        int view = 0;
        double worst = 0.0;
        for (i = 0; i < (int)N_OF(k_mon_state); i++) {
            if (strcmp(st, k_mon_state[i]) == 0) view = i;
        }
#define MN(field) snprintf(nm, sizeof(nm), "mon.%c.%s", 'A' + l, field)
        MN("state"); SE(nm, k_mon_state, view);
        MN("relay"); S(nm, "", u->closed ? 1.0 : 0.0);
        MN("tripped"); S(nm, "", on ? (m->tripped ? 1.0 : 0.0) : X);
        MN("trip_axis"); S(nm, "", (on && m->tripped) ? (double)m->trip_axis : X);
        MN("faults"); S(nm, "", on ? (double)m->active : X);
        MN("records"); S(nm, "", on ? (double)m->log_count : X);
        for (x = 0; x < MON_AXES; x++) {
            double edge = (m->dev[x] >= 0) ? (double)m->lim_hi[x] : -(double)m->lim_lo[x];
            double r = (on && m->watched[x] && edge > 0.0) ? fabs((double)m->dev[x]) / edge : X;
            snprintf(nm, sizeof(nm), "mon.%c.band_%s", 'A' + l, k_axis_key[x]);
            S(nm, "", r);
            if (isfinite(r) && r > worst) worst = r;
        }
        MN("band_used"); S(nm, "", on ? worst : X);
#undef MN
    }
}

/** Actuator and MCE channel signals (ground station ACTUATORS view, animation). */
static void act_signals(sigctx_t *s, bool ok, const msg_tlm_fcs_t *f)
{
    const char *grp = "Actuators (MCE)";
    const double X = NAN;
    char nm[ST_SIGNAL_NAME_TEXT];
    int a, k;
    for (a = 0; a < HELI_ACTS; a++) {
        const act_unit_t *u = &W.acts.u[a];
        bool ema = (u->kind == ACT_KIND_EMA);
        fcs_act_unit_t fu;
        fcs_act_view_unit(f->act, (uint8_t)a, &fu);
#define AN(field) snprintf(nm, sizeof(nm), "act.%s.%s", k_act[a], field)
        AN("cmd"); S(nm, "", ok ? f->servo_voted[a] : X);
        AN("pos"); S(nm, "", u->x);
        AN("rate"); S(nm, "1/s", u->xdot);
        AN("load_kn"); S(nm, "kN", u->load / ST_KILO);
        AN("ff"); S(nm, "%", act_force_fight_pct(u));
        AN("inner"); S(nm, ema ? "rad/s" : "", ema ? u->w : u->xs / DDV_STROKE_M);
        AN("dp1"); S(nm, "bar", ema ? X : u->dp[0]);
        AN("dp2"); S(nm, "bar", ema ? X : u->dp[1]);
        AN("bypass"); S(nm, "", ema ? X : (double)((u->bypass[0] ? ST_BYPASS1_BIT : 0) | (u->bypass[1] ? ST_BYPASS2_BIT : 0)));
        AN("eq"); S(nm, "", ok ? fu.eq : X);
        AN("fcs_ff"); S(nm, "%", ok ? fu.ff_pct : X);
        AN("flags"); S(nm, "", ok ? fu.flags : X);
#undef AN
        for (k = 0; k < ACT_CH; k++) {
            const mce_chan_t *c = &u->ch[k];
            int st = !c->powered ? MCE_VIEW_OFF : (u->cf[k].on[MCE_F_HALT] ? MCE_VIEW_HALTED : c->state);
            fcs_act_chan_t fc;
            fcs_act_view_chan(f->act, (uint8_t)a, (uint8_t)k, &fc);
#define CN(field) snprintf(nm, sizeof(nm), "act.%s.%c.%s", k_act[a], 'A' + k, field)
            CN("state"); SE(nm, k_mce_state, st);
            CN("cmd"); S(nm, "", c->pos_cmd);
            /* the MCE's filtered reading while it drives; the true coil current once isolated */
            CN("cur"); S(nm, "A", (c->isolated || !c->powered) ? c->i : c->cur_f);
            CN("tcoil"); S(nm, "degC", c->t_coil);
            CN("telec"); S(nm, "degC", c->t_elec);
            CN("bits"); S(nm, "", (double)c->bit);
            CN("fcs"); SE(nm, k_mce_view, ok ? fc.state : X);
            CN("fflags"); S(nm, "", ok ? fc.flags : X);
#undef CN
        }
    }
}

static const char *const k_el_contactor[] = { "OPEN", "CLOSED", "TRIPPED" };
static const char *const k_el_gen[] = { "OFF", "ON LINE", "FAILED", "TRIPPED" };
static const char *const k_el_fault[] = { "NONE", "SHORT", "INTERRUPT" };
static const char *const k_pwr_state[] = { "OK", "INTERRUPT", "DOWN" };
/** States of k_el_contactor, k_el_gen and k_el_fault. */
enum { EL_VIEW_OPEN = 0, EL_VIEW_CLOSED, EL_VIEW_TRIPPED };
enum { EL_VIEW_GEN_OFF = 0, EL_VIEW_GEN_ON, EL_VIEW_GEN_FAILED, EL_VIEW_GEN_TRIPPED };
enum { EL_VIEW_FAULT_NONE = 0, EL_VIEW_FAULT_SHORT, EL_VIEW_FAULT_INTERRUPT };

/** Electrical power system: the simulator's truth (elec.*) and what the flight computers read from
    the electrical power monitor (fcs.elec_*), for the ELEC page. */
static void elec_signals(sigctx_t *s, bool ok, const msg_tlm_health_t *hl)
{
    const elec_t *e = &W.elec;
    const fcs_elec_tlm_t *fe = &hl->elec;
    const char *grp = "Electrical power";
    const double X = NAN;
    char nm[ST_SIGNAL_NAME_TEXT];
    double end = elec_endurance_min(e);
    bool fok = ok && fe->ok != 0u;
    int i;
    for (i = 0; i < EL_BUS_COUNT; i++) {
        snprintf(nm, sizeof(nm), "elec.%s_v", elec_bus_keys[i]);
        S(nm, "V", e->v[i]);
        snprintf(nm, sizeof(nm), "elec.%s_load", elec_bus_keys[i]);
        S(nm, "A", e->load_a[i]);
        snprintf(nm, sizeof(nm), "elec.%s_fault", elec_bus_keys[i]);
        SE(nm, k_el_fault, e->f_short[i] ? EL_VIEW_FAULT_SHORT : (e->intr_s[i] > 0.0 ? EL_VIEW_FAULT_INTERRUPT : EL_VIEW_FAULT_NONE));
    }
    for (i = 0; i < EL_GENS; i++) {
        snprintf(nm, sizeof(nm), "elec.gen%d", i + 1);
        SE(nm, k_el_gen, e->f_gen[i] ? EL_VIEW_GEN_FAILED
                             : (e->k_trip[EL_K_GC1 + i] ? EL_VIEW_GEN_TRIPPED
                                                        : (elec_gen_online(e, (uint8_t)i) ? EL_VIEW_GEN_ON : EL_VIEW_GEN_OFF)));
        snprintf(nm, sizeof(nm), "elec.gen%d_a", i + 1);
        S(nm, "A", e->gen_a[i]);
        snprintf(nm, sizeof(nm), "elec.tie%d_a", i + 1);
        S(nm, "A", e->tie_a[i]);
        snprintf(nm, sizeof(nm), "elec.sw_gen%d", i + 1);
        S(nm, "", e->sw_gen[i] ? 1.0 : 0.0);
        snprintf(nm, sizeof(nm), "elec.sw_tie%d", i + 1);
        S(nm, "", e->sw_tie[i] ? 1.0 : 0.0);
    }
    for (i = 0; i < EL_FEEDS; i++) {
        snprintf(nm, sizeof(nm), "elec.feed%d_a", i + 1);
        S(nm, "A", e->feed_a[i]);
    }
    S("elec.batt_a", "A", e->bat_a);
    S("elec.batt_soc", "%", e->soc * ELEC_PCT);
    S("elec.batt_fail", "", e->f_bat ? 1.0 : 0.0);
    S("elec.epu_a", "A", e->epu_a);
    S("elec.endurance", "min", end >= 0.0 ? end : X);
    S("elec.sw_bat", "", e->sw_bat ? 1.0 : 0.0);
    S("elec.sw_shed", "", e->sw_shed_emer ? 1.0 : 0.0);
    S("elec.sw_epu", "", e->sw_epu ? 1.0 : 0.0);
    for (i = 0; i < EL_K_COUNT; i++) {
        snprintf(nm, sizeof(nm), "elec.k_%s", elec_contactor_names[i]);
        SE(nm, k_el_contactor, e->k_trip[i] ? EL_VIEW_TRIPPED : (e->k_on[i] ? EL_VIEW_CLOSED : EL_VIEW_OPEN));
    }
    for (i = 0; i < EL_C_COUNT; i++) {
        snprintf(nm, sizeof(nm), "elec.c_%s", elec_consumers[i].key);
        S(nm, "", elec_powered(e, (uint8_t)i) ? 1.0 : 0.0);
    }
    S("fcs.elec_ok", "", ok ? (double)fe->ok : X);
    S("fcs.elec_bus1_v", "V", fok ? fe->d.bus_volts[HAL_ELEC_BUS1] : X);
    S("fcs.elec_bus2_v", "V", fok ? fe->d.bus_volts[HAL_ELEC_BUS2] : X);
    S("fcs.elec_ess_v", "V", fok ? fe->d.bus_volts[HAL_ELEC_ESS] : X);
    S("fcs.elec_gen1_a", "A", fok ? fe->d.gen_amps[0] : X);
    S("fcs.elec_gen2_a", "A", fok ? fe->d.gen_amps[1] : X);
    S("fcs.elec_batt_a", "A", fok ? fe->d.bat_amps : X);
    S("fcs.elec_batt_v", "V", fok ? fe->d.bat_volts : X);
    S("fcs.elec_batt_soc", "%", fok ? fe->d.bat_soc : X);
    S("fcs.elec_status", "", fok ? (double)fe->d.status : X);
    S("fcs.elec_det", "", ok ? (double)fe->det : X);
    S("fcs.elec_endurance", "min", (fok && fe->endurance_min >= 0.0f) ? fe->endurance_min : X);
}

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
    char nm[ST_SIGNAL_NAME_TEXT];
    int i, k;
    double wn = h->wind[VEC_X], we = h->wind[VEC_Y];
    int cw = 0, cc = 0, ca = 0;

    grp = "Aircraft (truth)";
    S("sim.pos_n", "m", h->pos[VEC_X]);
    S("sim.pos_e", "m", h->pos[VEC_Y]);
    S("sim.alt", "m", heli_height(h));
    S("sim.agl", "m", world_agl(&W));
    S("sim.ground", "m", world_ground(&W, h->pos[VEC_X], h->pos[VEC_Y]));
    S("sim.vn", "m/s", h->vel_ned[VEC_X]);
    S("sim.ve", "m/s", h->vel_ned[VEC_Y]);
    S("sim.vd", "m/s", h->vel_ned[VEC_Z]);
    S("sim.u", "m/s", h->vel[VEC_X]);
    S("sim.v", "m/s", h->vel[VEC_Y]);
    S("sim.w", "m/s", h->vel[VEC_Z]);
    S("sim.tas", "m/s", h->tas);
    S("sim.gs", "m/s", sqrt(h->vel_ned[VEC_X] * h->vel_ned[VEC_X] + h->vel_ned[VEC_Y] * h->vel_ned[VEC_Y]));
    S("sim.phi", "deg", h->phi * ST_DEG_PER_RAD);
    S("sim.theta", "deg", h->theta * ST_DEG_PER_RAD);
    S("sim.psi", "deg", deg360(h->psi));
    S("sim.p", "deg/s", h->p * ST_DEG_PER_RAD);
    S("sim.q", "deg/s", h->q * ST_DEG_PER_RAD);
    S("sim.r", "deg/s", h->r * ST_DEG_PER_RAD);
    S("sim.nz", "g", -h->acc[VEC_Z] / ST_G0);
    S("sim.wow", "", h->wow ? 1.0 : 0.0);
    S("sim.wind_n", "m/s", wn);
    S("sim.wind_e", "m/s", we);
    S("sim.wind_d", "m/s", h->wind[VEC_Z]);
    S("sim.oat", "degC", W.env.oat - ST_ISA_LAPSE_K_PER_M * heli_height(h));
    S("sim.dens_alt", "m", sim_density_altitude(W.env.sigma));

    grp = "Obstacles (truth)";
    S("obs.closest", "m", W.obs.closest);
    S("obs.closest_id", "", (double)W.obs.closest_id);
    S("obs.collision", "", W.obs.collided ? 1.0 : 0.0);

    grp = "Rotor and engines (truth)";
    S("sim.nr", "%", heli_nr(h));
    S("sim.thrust_kn", "kN", h->thrust / ST_KILO);
    S("sim.power_kw", "kW", h->power_req / ST_KILO);
    S("sim.tr_thrust_kn", "kN", h->tr_thrust / ST_KILO);
    S("sim.tr_speed", "%", heli_nr(h) * h->tr_spd);
    S("sim.flap_fwd_deg", "deg", h->beta_f * ST_DEG_PER_RAD);
    S("sim.flap_right_deg", "deg", h->beta_r * ST_DEG_PER_RAD);
    S("sim.coning_deg", "deg", h->coning * ST_DEG_PER_RAD);
    S("sim.inflow", "m/s", h->vi);
    for (k = 0; k < HELI_ENGINES; k++) {
        snprintf(nm, sizeof(nm), "sim.eng%d_n1", k + 1);
        S(nm, "%", h->eng[k].n1);
        snprintf(nm, sizeof(nm), "sim.eng%d_tot", k + 1);
        S(nm, "degC", h->eng[k].tot);
        snprintf(nm, sizeof(nm), "sim.eng%d_tq", k + 1);
        S(nm, "%", h->eng[k].torque);
        snprintf(nm, sizeof(nm), "sim.eng%d_running", k + 1);
        S(nm, "", h->eng[k].lit ? 1.0 : 0.0);
        snprintf(nm, sizeof(nm), "sim.eng%d_starter", k + 1);
        S(nm, "", W.hin.starter[k] ? 1.0 : 0.0);
    }

    grp = "Drive train and fuel (truth)";
    {
        const drivetrain_t *d = &W.dt;
        for (k = 0; k < HELI_ENGINES; k++) {
            snprintf(nm, sizeof(nm), "sim.eng%d_n2", k + 1);
            S(nm, "%", d->n2[k]);
            snprintf(nm, sizeof(nm), "sim.eng%d_ff", k + 1);
            S(nm, "kg/h", d->ff_kgh[k]);
            snprintf(nm, sizeof(nm), "sim.eng%d_fuel_press", k + 1);
            S(nm, "bar", d->fuel_press[k]);
            snprintf(nm, sizeof(nm), "sim.eng%d_oil_press", k + 1);
            S(nm, "bar", d->oil_press[k]);
            snprintf(nm, sizeof(nm), "sim.eng%d_oil_temp", k + 1);
            S(nm, "degC", d->oil_temp[k]);
            snprintf(nm, sizeof(nm), "sim.eng%d_oil_qty", k + 1);
            S(nm, "l", d->oil_qty[k]);
        }
        S("sim.fuel_main", "kg", d->tank[HAL_TANK_MAIN]);
        S("sim.fuel_supply1", "kg", d->tank[HAL_TANK_SUPPLY1]);
        S("sim.fuel_supply2", "kg", d->tank[HAL_TANK_SUPPLY2]);
        S("sim.fuel_total", "kg", drivetrain_fuel(d));
        S("sim.fuel_used", "kg", d->used_kg);
        S("sim.mass", "kg", drivetrain_mass(d));
        S("sim.mgb_oil_press", "bar", d->mgb_press);
        S("sim.mgb_oil_temp", "degC", d->mgb_temp);
        S("sim.tgb_oil_temp", "degC", d->tgb_temp);
        S("sim.mgb_tq", "%", d->mgb_tq);
        S("sim.vib_1r", "in/s", d->vib_1r);
        S("sim.vib_nr", "in/s", d->vib_nr);
        S("sim.vib_tr", "in/s", d->vib_tr);
        S("sim.rbrk_lever", "", W.ck.rbrk ? 1.0 : 0.0);
        S("sim.rbrk_apply", "", d->rbrk_apply);
        S("sim.rbrk_torque", "N m", d->rbrk_nm);
        S("sim.rbrk_disc_temp", "degC", d->rbrk_temp);
        S("sim.rbrk_energy", "J", d->rbrk_energy_j);
        S("sim.rbrk_damaged", "", d->rbrk_damaged ? 1.0 : 0.0);
        S("sim.rbrk_failed", "", d->rbrk_failed ? 1.0 : 0.0);
    }

    grp = "Actuators (truth)";
    S("sim.act_fwd", "", h->act[HAL_ACT_FWD]);
    S("sim.act_left", "", h->act[HAL_ACT_LEFT]);
    S("sim.act_right", "", h->act[HAL_ACT_RIGHT]);
    S("sim.act_tail", "", h->act[HAL_ACT_TAIL]);
    S("sim.coll_deg", "deg", h->coll_deg);
    S("sim.lon_deg", "deg", h->lon_deg);
    S("sim.lat_deg", "deg", h->lat_deg);
    S("sim.tr_deg", "deg", h->tr_deg);
    S("sim.hyd1", "bar", h->hyd[0]);
    S("sim.hyd2", "bar", h->hyd[1]);
    act_signals(s, ok, f);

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
    SE("fcs.autorot_landing", k_arl, ok ? f->arl_stage : X);
    S("fcs.tr_fail", "", ok ? (((f->tail & (unsigned)TLB_FAIL) != 0u) ? 1.0 : 0.0) : X);
    S("fcs.tr_speed_low", "", ok ? (((f->tail & (unsigned)TLB_EV_SPD) != 0u) ? 1.0 : 0.0) : X);
    S("fcs.tr_yaw_evidence", "", ok ? (((f->tail & (unsigned)TLB_EV_YAW) != 0u) ? 1.0 : 0.0) : X);
    S("fcs.tr_idle", "", ok ? (((f->tail & (unsigned)TLB_IDLE) != 0u) ? 1.0 : 0.0) : X);
    S("fcs.phi", "deg", ok ? f->nav.phi * ST_DEG_PER_RAD : X);
    S("fcs.theta", "deg", ok ? f->nav.theta * ST_DEG_PER_RAD : X);
    S("fcs.psi", "deg", ok ? deg360(f->nav.psi) : X);
    S("fcs.p", "deg/s", ok ? f->nav.p * ST_DEG_PER_RAD : X);
    S("fcs.q", "deg/s", ok ? f->nav.q * ST_DEG_PER_RAD : X);
    S("fcs.r", "deg/s", ok ? f->nav.r * ST_DEG_PER_RAD : X);
    S("fcs.ias", "m/s", ok ? f->nav.ias : X);
    S("fcs.gs", "m/s", ok ? f->nav.gs : X);
    S("fcs.alt", "m", ok ? f->nav.alt : X);
    S("fcs.agl", "m", (ok && f->nav.agl_ok) ? f->nav.agl : X);
    S("fcs.ra", "m", (ok && f->nav.ra_ok) ? f->nav.ra : X);
    SE("fcs.agl_src", k_agl_src, ok ? f->nav.agl_src : X);
    S("fcs.gnd_elev", "m", (ok && f->nav.gnd_ok) ? f->nav.gnd_elev : X);
    S("fcs.hdot", "m/s", ok ? f->nav.hdot : X);
    S("fcs.vx", "m/s", ok ? f->nav.vx : X);
    S("fcs.vy", "m/s", ok ? f->nav.vy : X);
    S("fcs.nr", "%", ok ? e->nr : X);
    S("fcs.pilot_lon", "", ok ? f->pilot.lon : X);
    S("fcs.pilot_lat", "", ok ? f->pilot.lat : X);
    S("fcs.pilot_coll", "", ok ? f->pilot.coll : X);
    S("fcs.pilot_ped", "", ok ? f->pilot.ped : X);
    S("fcs.cmd_theta", "deg", ok ? f->theta_cmd * ST_DEG_PER_RAD : X);
    S("fcs.cmd_phi", "deg", ok ? f->phi_cmd * ST_DEG_PER_RAD : X);
    S("fcs.cmd_psi", "deg", ok ? deg360(f->psi_ref) : X);
    S("fcs.cmd_hdot", "m/s", ok ? f->hdot_cmd : X);
    S("fcs.cmd_vx", "m/s", ok ? f->vx_cmd : X);
    S("fcs.cmd_vy", "m/s", ok ? f->vy_cmd : X);
    S("fcs.cmd_alt", "m", ok ? f->alt_ref : X);
    S("fcs.out_coll", "", ok ? f->axis[AXIS_COLL] : X);
    S("fcs.out_lon", "", ok ? f->axis[AXIS_LON] : X);
    S("fcs.out_lat", "", ok ? f->axis[AXIS_LAT] : X);
    S("fcs.out_ped", "", ok ? f->axis[AXIS_PED] : X);
    S("fcs.servo_fwd", "", ok ? f->servo_voted[HAL_ACT_FWD] : X);
    S("fcs.servo_left", "", ok ? f->servo_voted[HAL_ACT_LEFT] : X);
    S("fcs.servo_right", "", ok ? f->servo_voted[HAL_ACT_RIGHT] : X);
    S("fcs.servo_tail", "", ok ? f->servo_voted[HAL_ACT_TAIL] : X);
    SE("fcs.eng1_state", k_eng, ok ? e->state[0] : X);
    S("fcs.eng1_wf", "kg/h", ok ? e->wf[0] * ST_WF_TO_KGH : X);
    SE("fcs.eng1_abort", k_abort, ok ? e->abort_reason[0] : X);
    S("fcs.eng1_relights", "", ok ? e->relights[0] : X);
    SE("fcs.eng2_state", k_eng, ok ? e->state[1] : X);
    S("fcs.eng2_wf", "kg/h", ok ? e->wf[1] * ST_WF_TO_KGH : X);
    SE("fcs.eng2_abort", k_abort, ok ? e->abort_reason[1] : X);
    S("fcs.eng2_relights", "", ok ? e->relights[1] : X);
    S("fcs.cas_warn", "", ok ? cw : X);
    S("fcs.cas_caut", "", ok ? cc : X);
    S("sim.master_warning", "", W.annunc.master_warning ? 1.0 : 0.0);
    S("sim.master_caution", "", W.annunc.master_caution ? 1.0 : 0.0);
    S("fcs.cas_adv", "", ok ? ca : X);

    grp = "FCS air data and heading";
    S("fcs.tas", "m/s", ok && f->nav.tas_ok ? f->nav.tas : X);
    S("fcs.oat", "degC", ok && f->nav.tas_ok ? f->nav.oat : X);
    S("fcs.dens_alt", "m", ok && f->nav.tas_ok ? f->nav.dens_alt : X);
    S("fcs.wind_n", "m/s", ok ? f->nav.wind_n : X);
    S("fcs.wind_e", "m/s", ok ? f->nav.wind_e : X);
    S("fcs.ay", "m/s2", ok ? f->nav.ay : X);
    S("fcs.beta", "deg", ok && f->nav.beta_ok ? f->nav.beta * ST_DEG_PER_RAD : X);
    S("fcs.beta_ay", "deg", ok && f->nav.beta_ok ? f->nav.beta_ay * ST_DEG_PER_RAD : X);
    S("fcs.mag_hdg", "deg", ok && f->nav.mag_ok ? deg360(f->nav.mag_hdg) : X);
    S("fcs.ias_unreliable", "", ok ? (f->nav.ias_unrel ? 1.0 : 0.0) : X);
    S("fcs.baro_unreliable", "", ok ? (f->nav.baro_unrel ? 1.0 : 0.0) : X);

    for (i = 0; i < (int)HAL_LANES; i++) {
        const sens_lane_t *R = &W.sens.lane[i];
        char g[ST_GROUP_TEXT];
        snprintf(g, sizeof(g), "Raw sensors %c", 'A' + i);
        grp = g;
#define RN(suffix) (snprintf(nm, sizeof(nm), "raw%c." suffix, 'A' + i), nm)
        S(RN("p_static"), "Pa", R->air_out.p_static);
        S(RN("p_total"), "Pa", R->air_out.p_total);
        S(RN("tat"), "degC", R->air_out.tat);
        S(RN("pitot_heat"), "A", R->air_out.pitot_heat_a);
        S(RN("tat_heat"), "A", R->air_out.tat_heat_a);
        S(RN("mag_bx"), "nT", R->mag_out.bx);
        S(RN("mag_by"), "nT", R->mag_out.by);
        S(RN("mag_bz"), "nT", R->mag_out.bz);
        S(RN("imu_temp"), "degC", W.lane[i].io.imu.temp);
        S(RN("imu_status"), "", W.lane[i].io.imu.status);
        S(RN("bay_temp"), "degC", R->t_bay);
#undef RN
    }

    grp = "Drive train and fuel (FCS)";
    {
        const fcs_dt_tlm_t *d = &e->dt;
        static const uint16_t k_disc[] = { DTD_CHIP_ENG1, DTD_CHIP_ENG2, DTD_CHIP_MGB, DTD_CHIP_TGB, DTD_BYPASS1,
                                           DTD_BYPASS2, DTD_BOOST1, DTD_BOOST2, DTD_XFER1, DTD_XFER2, DTD_LOW1,
                                           DTD_LOW2 };
        static const char *const k_disc_name[] = { "fcs.chip_eng1", "fcs.chip_eng2", "fcs.chip_mgb", "fcs.chip_tgb",
                                                   "fcs.fuel1_bypass", "fcs.fuel2_bypass", "fcs.fuel1_boost",
                                                   "fcs.fuel2_boost", "fcs.fuel1_xfer", "fcs.fuel2_xfer",
                                                   "fcs.fuel1_low", "fcs.fuel2_low" };
        for (k = 0; k < (int)HAL_ENGINES; k++) {
            snprintf(nm, sizeof(nm), "fcs.eng%d_n2", k + 1);
            S(nm, "%", ok ? d->n2[k] : X);
            snprintf(nm, sizeof(nm), "fcs.eng%d_ff", k + 1);
            S(nm, "kg/h", ok ? d->fuel_flow[k] : X);
            snprintf(nm, sizeof(nm), "fcs.eng%d_fuel_press", k + 1);
            S(nm, "bar", ok ? d->fuel_press[k] : X);
            snprintf(nm, sizeof(nm), "fcs.eng%d_oil_press", k + 1);
            S(nm, "bar", ok ? d->oil_press[k] : X);
            snprintf(nm, sizeof(nm), "fcs.eng%d_oil_temp", k + 1);
            S(nm, "degC", ok ? d->oil_temp[k] : X);
        }
        S("fcs.mgb_oil_press", "bar", ok ? d->mgb_press : X);
        S("fcs.mgb_oil_temp", "degC", ok ? d->mgb_temp : X);
        S("fcs.tgb_oil_temp", "degC", ok ? d->tgb_temp : X);
        S("fcs.mgb_tq", "%", ok ? d->mgb_tq : X);
        S("fcs.rotor_brake", "", ok ? (double)hl->rbrk : X);
        S("fcs.vib_1r", "in/s", ok ? d->vib[VIB_1R] : X);
        S("fcs.vib_nr", "in/s", ok ? d->vib[VIB_NR] : X);
        S("fcs.vib_tr", "in/s", ok ? d->vib[VIB_TR] : X);
        S("fcs.fuel_main", "kg", ok ? d->qty[HAL_TANK_MAIN] : X);
        S("fcs.fuel_supply1", "kg", ok ? d->qty[HAL_TANK_SUPPLY1] : X);
        S("fcs.fuel_supply2", "kg", ok ? d->qty[HAL_TANK_SUPPLY2] : X);
        S("fcs.fuel_qty", "kg", (ok && d->st.fuel.valid) ? d->st.fuel.qty_kg : X);
        S("fcs.fuel_burn", "kg/h", ok ? d->st.fuel.burn_kgh : X);
        S("fcs.fuel_endurance", "min", (ok && d->st.fuel.endurance_ok) ? d->st.fuel.endurance_min : X);
        S("fcs.fuel_low", "", ok ? (d->st.fuel.low ? 1.0 : 0.0) : X);
        for (k = 0; k < (int)N_OF(k_disc); k++) {
            S(k_disc_name[k], "", ok ? (((d->discretes & k_disc[k]) != 0u) ? 1.0 : 0.0) : X);
        }
    }

    elec_signals(s, ok, hl);
    bcu_signals(s, ok, f);
    mon_signals(s, ok, f);

    grp = "FMS";
    SE("fms.phase", sim_fms_phase_names, ok ? f->fms.phase : X);
    S("fms.leg", "", ok ? f->fms.leg : X);
    S("fms.engaged", "", ok ? ((f->fms.flags & FMS_F_ENGAGED) ? 1.0 : 0.0) : X);
    S("fms.dtg", "m", ok ? f->fms.dtg : X);
    S("fms.eta", "s", ok ? f->fms.eta : X);
    S("fms.xte", "m", ok ? f->fms.xte : X);
    S("fms.alt_tgt", "m", ok ? f->fms.alt_tgt : X);
    S("fms.alt_dev", "m", ok ? f->fms.path_dev : X);
    S("fms.spd_tgt", "m/s", ok ? f->fms.spd_tgt : X);
    S("fms.wpt_dist", "m", ok ? f->fms.wpt_dist : X);
    S("fms.go_arounds", "", ok ? f->fms.go_arounds : X);

    for (i = 0; i < (int)HAL_LANES; i++) {
        const sim_lane_t *L = &W.lane[i];
        bool lok = L->tlm_ok && L->run == LP_RUNNING;
        char g[ST_LANE_GROUP_TEXT];
        snprintf(g, sizeof(g), "Lane %c", 'A' + i);
        grp = g;
#define LN(suffix) (snprintf(nm, sizeof(nm), "lane%c." suffix, 'A' + i), nm)
        S(LN("engaged"), "", L->relay ? 1.0 : 0.0);
        SE(LN("health"), k_health, lok ? L->tlm.health.health : (double)HEALTH_FAILED);
        S(LN("servo_fwd"), "", lok ? L->tlm.fcs.servo_lane[i][HAL_ACT_FWD] : X);
        S(LN("servo_left"), "", lok ? L->tlm.fcs.servo_lane[i][HAL_ACT_LEFT] : X);
        S(LN("servo_right"), "", lok ? L->tlm.fcs.servo_lane[i][HAL_ACT_RIGHT] : X);
        S(LN("servo_tail"), "", lok ? L->tlm.fcs.servo_lane[i][HAL_ACT_TAIL] : X);
        S(LN("miscompare"), "", ok ? f->miscompare[i] : X);
        S(LN("cpu"), "%", lok ? L->tlm.cpu_pct10 / ST_PCT10_PER_PCT : X);
        S(LN("claw_us"), "us", lok ? L->tlm.claw_us : X);
        S(LN("overruns"), "", lok ? L->tlm.overruns : X);
        S(LN("powered"), "", L->powered ? 1.0 : 0.0);
        S(LN("supply_v"), "V", lok ? L->tlm.fcs.bus_lane[i] : X);
        SE(LN("pwr"), k_pwr_state, lok ? L->tlm.fcs.pwr_state : X);
        S(LN("pwr_interrupts"), "", lok ? L->tlm.fcs.pwr_interrupts : X);
        S(LN("away"), "", ok ? (((f->pwr_away >> i) & 1u) ? 1.0 : 0.0) : X);
#undef LN
    }
}

static jbuf_t g_jb;

static void send_schema(int client)
{
    sigctx_t s;
    jb_reset(&g_jb);
    jb_add(&g_jb, "{\"type\":\"schema\",\"rate_hz\":%g,\"signals\":[", ST_FRAME_HZ);
    s.b = &g_jb;
    s.schema = true;
    s.n = 0;
    signals(&s);
    jb_add(&g_jb, "]}");
    send_buf(client, &g_jb);
}

static double sim_t(void)
{
    return (double)(W.ms - W.epoch_ms) / ST_MS_PER_S;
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

/** Lane state as an observer sees it: the processor's own state (OFF, BOOT, HALTED; the flight
 *  software never reports these for itself) or, while it runs, the state its software reports. */
static const char *lane_state_name(const sim_lane_t *L)
{
    if (!L->powered) return k_lane_state[LS_OFF];
    if (L->run == LP_HALTED) return k_lane_state[LS_HALTED];
    if (L->run != LP_RUNNING || !L->tlm_ok) return k_lane_state[LS_BOOT];
    return name_of(k_lane_state, N_OF(k_lane_state), L->tlm.fcs.lane_state);
}

/** The injected failures in words, one per entry of out (at most max); returns how many. */
static int injected_list(char out[][ST_INJECTED_TEXT], int max)
{
    int i, g, n = 0;
    char t[ST_INJECTED_TEXT];
#define ADD() do { if (n < max) snprintf(out[n++], ST_INJECTED_TEXT, "%s", t); } while (0)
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
        for (g = 0; g < SENS_FAULT_KINDS; g++) {
            if (sensors_fault_text(&W, (uint8_t)i, g, t, sizeof(t))) ADD();
        }
    }
    for (i = 0; i < CAM_EYES; i++) {
        if (sim_camera_fault_text(&W, i, t, sizeof(t))) ADD();
    }
    for (i = 0; i < (int)SVU_FAULT_ITEMS; i++) {
        if (sim_vision_fault_text(&W, i, t, sizeof(t))) ADD();
    }
    if (sim_lidar_fault_text(&W, t, sizeof(t))) ADD();
    for (i = 0; i < (int)HAL_ENGINES; i++) { /* engine i + 1 and hydraulic system i + 1 */
        if (W.eng_flameout[i]) { snprintf(t, sizeof(t), "eng %d flameout", i + 1); ADD(); }
        if (W.eng_hotstart[i]) { snprintf(t, sizeof(t), "eng %d hotstart", i + 1); ADD(); }
        if (W.eng_hungstart[i]) { snprintf(t, sizeof(t), "eng %d hungstart", i + 1); ADD(); }
        if (W.hyd_fail[i]) { snprintf(t, sizeof(t), "hyd %d fail", i + 1); ADD(); }
    }
    for (i = 0; i < HELI_ACTS; i++) {
        const act_unit_t *u = &W.acts.u[i];
        if (W.act_fault[i] != HELI_ACTF_NONE) {
            snprintf(t, sizeof(t), "act %s %s", k_act[i], W.act_fault[i] == HELI_ACTF_JAM ? "jam" : "slow");
            ADD();
        }
        if (u->f_spool_jam) { snprintf(t, sizeof(t), "act %s spool", k_act[i]); ADD(); }
        if (u->f_bypass[0]) { snprintf(t, sizeof(t), "act %s bypass1", k_act[i]); ADD(); }
        if (u->f_bypass[1]) { snprintf(t, sizeof(t), "act %s bypass2", k_act[i]); ADD(); }
        for (g = 0; g < ACT_CH; g++) {
            int m;
            for (m = 0; m < MCE_F_COUNT; m++) {
                if (!u->cf[g].on[m]) continue;
                if (m == MCE_F_ISENSE) snprintf(t, sizeof(t), "mce %s %c %s %g", k_act[i], 'A' + g, act_mce_fault_names[m], u->cf[g].isense_bias);
                else if (m == MCE_F_OVERTEMP) snprintf(t, sizeof(t), "mce %s %c %s %g", k_act[i], 'A' + g, act_mce_fault_names[m], u->cf[g].overtemp_rate);
                else snprintf(t, sizeof(t), "mce %s %c %s", k_act[i], 'A' + g, act_mce_fault_names[m]);
                ADD();
            }
        }
    }
    if (W.tr_drive_fail) {
        snprintf(t, sizeof(t), "tr drive");
        ADD();
    }
    for (i = 0; buses_fault_text(&W.bus, (uint32_t)i, t, sizeof(t)); i++) {
        ADD();
    }
    for (i = 0; i < elec_injected(&W.elec, -1, NULL, 0u); i++) {
        (void)elec_injected(&W.elec, i, t, sizeof(t));
        ADD();
    }
    if (W.common_fault != CF_NONE) {
        snprintf(t, sizeof(t), "common %s", sim_common_fault_names[W.common_fault]);
        ADD();
    }
    if (bcu_host_fault_text(&W) != NULL) {
        snprintf(t, sizeof(t), "bcu %s", bcu_host_fault_text(&W));
        ADD();
    }
    for (i = 0; i < (int)HAL_LANES; i++) {
        if (mon_host_fault_text(&W, (uint8_t)i) != NULL) {
            snprintf(t, sizeof(t), "mon %c %s", 'A' + i, mon_host_fault_text(&W, (uint8_t)i));
            ADD();
        }
    }
    {
        char dt[DT_INJ_MAX][DT_INJ_TEXT];
        int nd = drivetrain_injected(&W.dt, dt, DT_INJ_MAX);
        for (i = 0; i < nd; i++) {
            snprintf(t, sizeof(t), "%.*s", (int)(sizeof(t) - 1u), dt[i]); /* bounded for gcc 13 */
            ADD();
        }
    }
#undef ADD
    return n;
}

static void injected(jbuf_t *b)
{
    static char list[ADVICE_INJ_MAX][ST_INJECTED_TEXT];
    int i, n = injected_list(list, (int)ADVICE_INJ_MAX);
    for (i = 0; i < n; i++) {
        jb_add(b, i ? "," : "");
        jb_str(b, list[i]);
    }
}

/** Pilot guidance: the alerts, the injected failures, the fault records and the aircraft state as
 *  the guidance takes them; its state notes go out as events of level NOTE or REFUSED. */
static void advice_tick(void)
{
    const sim_lane_t *SL = &W.lane[world_fcs_lane(&W)];
    bool ok = SL->tlm_ok && SL->run == LP_RUNNING;
    const msg_tlm_fcs_t *f = &SL->tlm.fcs;
    const msg_tlm_health_t *hl = &SL->tlm.health;
    const fcs_p2_t *p2 = &SL->fcs.p2;
    advice_in_t *in = &g_adv_in;
    advice_out_t out;
    uint8_t why = ok ? f->fms.why : (uint8_t)FMS_WHY_NONE;
    int i, n = 0;
    memset(in, 0, sizeof(*in));
    in->ok = ok;
    for (i = 0; ok && i < (int)hl->n_cas && i < (int)FCS_CAS_MAX; i++) {
        if (hl->cas[i] < (uint8_t)CAS_COUNT) {
            g_adv_cas[n].msg = hl->cas[i];
            g_adv_cas[n].level = (uint8_t)fcs_cas_table()[hl->cas[i]].level;
            g_adv_cas[n].unack = (hl->cas_unack & (1u << i)) != 0u;
            n++;
        }
    }
    in->cas = g_adv_cas;
    in->n_cas = n;
    n = injected_list(g_adv_inj, (int)ADVICE_INJ_MAX);
    for (i = 0; i < n; i++) g_adv_inj_p[i] = g_adv_inj[i];
    in->injected = g_adv_inj_p;
    in->n_injected = n;
    n = 0;
    for (i = 0; ok && i < (int)p2->n_faults && n < (int)FCS_FAULTS_MAX; i++) {
        if (p2->faults[i].active) {
            g_adv_faults[n].code = p2->faults[i].code;
            g_adv_faults[n].detail = p2->faults[i].detail;
            n++;
        }
    }
    in->faults = g_adv_faults;
    in->n_faults = n;
    for (i = 0; i < (int)HAL_ENGINES; i++) {
        in->eng_sw[i] = W.ck.eng_sw[i];
        in->eng_state[i] = ok ? SL->tlm.eng.state[i] : (uint8_t)ENG_OFF;
    }
    in->maint = ok && hl->maint_active;
    in->ap = ok ? f->ap : 0u;
    in->law = ok ? f->law : (uint8_t)LAW_NORMAL;
    in->phase = ok ? f->phase : (uint8_t)PH_POWER_UP;
    in->wow = W.heli.wow;
    in->vel_ok = ok && f->nav.vel_ok;
    in->att_ok = ok && f->nav.att_ok;
    in->alt_ok = ok && f->nav.alt_ok;
    in->gs = ok ? (double)f->nav.gs : 0.0;
    in->fms_why = (why == (uint8_t)FMS_WHY_ROUTE && !W.mis.uploaded) ? "no route uploaded (MISSION tab)" : sim_fms_why_text(why);
    in->buttons = W.btn_seen;
    W.btn_seen = 0u;
    advice_step(&g_advice, in, sim_t(), &out);
    for (i = 0; i < out.n; i++) {
        world_event(&W, out.note[i].level, "%s", out.note[i].text);
    }
}

/** True when the backup control unit is engaged and the source lane does not list BACKUP FCS
    (no lane alive, or not yet): the unit's own annunciator then shows it. */
static bool bcu_warning_alone(bool ok, const msg_tlm_health_t *hl)
{
    int i;
    if (!bcu_host_engaged(&W)) {
        return false;
    }
    for (i = 0; ok && i < (int)hl->n_cas && i < (int)FCS_CAS_MAX; i++) {
        if (hl->cas[i] == (uint8_t)CAS_BACKUP_FCS) {
            return false;
        }
    }
    return true;
}

/** What a crash screen needs (status "crash"). */
static void crash_json(jbuf_t *b)
{
    static char cj[ADVICE_CRASH_JSON];
    advice_crash_t c;
    memset(&c, 0, sizeof(c));
    c.crashed = W.heli.crashed;
    c.reason = W.heli.crash_reason;
    c.collided = W.obs.collided;
    c.obstacle = (unsigned)W.obs.hit_id;
    c.hit_text = W.obs.hit;
    c.agl = world_agl(&W);
    c.n = W.heli.pos[VEC_X];
    c.e = W.heli.pos[VEC_Y];
    c.hdg_deg = deg360(W.heli.psi);
    c.pos_max = SCN_POS_MAX_M;
    c.ig_ground = W.ground_ig && g_ig.connected;
    c.terrain = W.terrain.loaded;
    jb_add(b, ",\"crash\":%s", (advice_crash_json(&c, cj, sizeof(cj)) > 0u) ? cj : "{\"crashed\":false}");
}


/** Aural alerts from the source lane's crew alerts and the annunciator; the IG gets the latest. */
static void aural_tick(double now)
{
    const sim_lane_t *SL = &W.lane[world_fcs_lane(&W)];
    const msg_tlm_health_t *hl = &SL->tlm.health;
    bool ok = SL->tlm_ok && SL->run == LP_RUNNING;
    aural_cas_t cas[FCS_CAS_MAX];
    int i, n = 0;
    for (i = 0; ok && i < (int)hl->n_cas && i < (int)FCS_CAS_MAX; i++) {
        if (hl->cas[i] < (uint8_t)CAS_COUNT) {
            cas[n].msg = hl->cas[i];
            cas[n].level = (uint8_t)fcs_cas_table()[hl->cas[i]].level;
            cas[n].unack = (hl->cas_unack & (1u << i)) != 0u;
            n++;
        }
    }
    if (bcu_warning_alone(ok, hl) && n < (int)FCS_CAS_MAX) {
        cas[n].msg = (uint8_t)CAS_BACKUP_FCS;
        cas[n].level = (uint8_t)CAS_WARNING;
        cas[n].unack = !W.bcu.acked;
        n++;
    }
    if (aural_step(&g_aural, now, g_paused, (W.annunc.aural <= (uint8_t)CAS_COUNT) ? W.annunc.aural : 0u, cas, n)) {
        g_ig.aural.seq = g_aural.seq;
        g_ig.aural.kind = (uint8_t)g_aural.kind;
        g_ig.aural.msg = g_aural.msg;
        snprintf(g_ig.aural.text, sizeof(g_ig.aural.text), "%s", fcs_cas_table()[g_aural.msg].text);
    }
    g_ig.aural.warning_on = W.annunc.aural != 0u;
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
    {
        const char *by = ig_host_pause_by(&g_ig);
        jb_add(b, ",\"pause\":{\"by\":\"%s\"}", g_paused ? ((by != NULL) ? by : g_pause_by) : "");
    }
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
        if (strlen(impl) > strlen(k_claw_tag) && impl[1] == ':') impl += strlen(k_claw_tag);
        jb_add(b, "%s{\"id\":\"%c\",\"engaged\":%s,\"state\":\"%s\",\"health\":\"%s\",\"pbit\":\"%s\",\"impl\":", i ? "," : "",
               'A' + i, L->relay ? "true" : "false", lane_state_name(L),
               lok ? name_of(k_health, N_OF(k_health), L->tlm.health.health) : "FAILED",
               lok ? name_of(k_bit, N_OF(k_bit), L->tlm.health.pbit) : "---");
        jb_str(b, impl);
        jb_add(b, ",\"cpu_pct\":%.1f,\"max_exec_us\":%u,\"overruns\":%u,\"miscompares\":%u,\"faults\":%u,\"boots\":%u}",
               lok ? L->tlm.cpu_pct10 / ST_PCT10_PER_PCT : 0.0, lok ? (unsigned)L->tlm.claw_max_us : 0u,
               lok ? (unsigned)L->tlm.overruns : 0u, (unsigned)g_miscompares[i],
               lok ? (unsigned)L->tlm.health.faults_active : 0u, (unsigned)L->boots);
    }
    jb_add(b, "]");

    jb_add(b, ",\"engines\":[");
    for (i = 0; i < (int)HAL_ENGINES; i++) {
        jb_add(b, "%s{\"id\":%d,\"switch\":\"%s\",\"state\":\"%s\",\"abort\":\"%s\",\"relights\":%d}",
               i ? "," : "", i + 1, name_of(k_sw, N_OF(k_sw), W.ck.eng_sw[i]),
               ok ? name_of(k_eng, N_OF(k_eng), SL->tlm.eng.state[i]) : "---",
               ok ? name_of(k_abort, N_OF(k_abort), SL->tlm.eng.abort_reason[i]) : "---",
               ok ? (int)SL->tlm.eng.relights[i] : 0);
    }
    jb_add(b, "]");
    {
        const fcs_fuel_state_t *fu = &SL->tlm.eng.dt.st.fuel;
        jb_add(b, ",\"fuel\":{\"valid\":%s,\"qty_kg\":%.1f,\"burn_kgh\":%.1f,\"endurance_min\":",
               (ok && fu->valid) ? "true" : "false", ok ? (double)fu->qty_kg : 0.0, ok ? (double)fu->burn_kgh : 0.0);
        if (ok && fu->endurance_ok) {
            jb_add(b, "%.1f", (double)fu->endurance_min);
        } else {
            jb_add(b, "null");
        }
        jb_add(b, ",\"low\":%s}", (ok && fu->low) ? "true" : "false");
    }

    jb_add(b, ",\"cas\":[");
    for (i = 0, n = 0; ok && i < hl->n_cas && i < (int)FCS_CAS_MAX; i++) {
        const fcs_cas_def_t *d = &fcs_cas_table()[hl->cas[i]];
        jb_add(b, "%s{\"level\":\"%s\",\"text\":", n++ ? "," : "", name_of(k_cas_level, N_OF(k_cas_level), d->level));
        jb_str(b, d->text);
        jb_add(b, ",\"new\":%s", (hl->cas_unack & (1u << i)) ? "true" : "false");
        {
            /* why the alert is on and what to do (sim/advice.h) */
            static char item[ADVICE_ITEM_JSON];
            if (advice_item_json(&g_adv_in, hl->cas[i], item, sizeof(item)) > 0u) jb_add(b, ",%s", item);
        }
        jb_add(b, "}");
    }
    if (bcu_warning_alone(ok, hl)) {
        /* the unit's own BACKUP FCS annunciator: no lane is there to list the warning */
        jb_add(b, "%s{\"level\":\"%s\",\"text\":", n++ ? "," : "", name_of(k_cas_level, N_OF(k_cas_level), CAS_WARNING));
        jb_str(b, fcs_cas_table()[CAS_BACKUP_FCS].text);
        jb_add(b, ",\"new\":%s}", W.bcu.acked ? "false" : "true");
    }
    jb_add(b, "]");
    {
        /* the alert to read now: the newest unacknowledged warning, else caution */
        static char adv[ADVICE_STATUS_JSON];
        jb_add(b, ",\"advice\":%s",
               (advice_status_json(&g_advice, &g_adv_in, adv, sizeof(adv)) > 0u) ? adv : "{\"current\":null,\"unack\":0}");
    }
    crash_json(b);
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
        char clip[IG_AURAL_TEXT_MAX];
        aural_clip_name(g_ig.aural.text, clip, sizeof(clip));
        jb_add(b, ",\"aural\":{\"seq\":%u,\"kind\":\"%s\",\"text\":", (unsigned)g_ig.aural.seq,
               aural_kind_name((aural_kind_t)g_ig.aural.kind));
        jb_str(b, g_ig.aural.text);
        jb_add(b, ",\"clip\":\"%s\",\"warning\":%s,\"player\":\"%s\"}", clip, g_ig.aural.warning_on ? "true" : "false",
               ig_host_plays_aural(&g_ig) ? "ig" : "gs");
    }

    {
        char rig[ST_RIG_TEXT] = "";
        if (ok && hl->rig_act < HAL_ACTS) snprintf(rig, sizeof(rig), "%s %+.2f", k_act[hl->rig_act], hl->rig_pos);
        jb_add(b, ",\"maint\":{\"active\":%s,\"ibit\":\"%s\",\"ibit_progress\":%u,\"rig\":\"%s\"}",
               (ok && hl->maint_active) ? "true" : "false", ok ? name_of(k_bit, N_OF(k_bit), hl->ibit) : "IDLE",
               ok ? (unsigned)hl->ibit_progress : 0u, rig);
    }
    {
        const world_env_t *e = &W.env;
        double next = world_schedule_next(&W);
        jb_add(b, ",\"scenario\":{\"active\":%s,\"id\":", W.scn_active ? "true" : "false");
        jb_str(b, W.scn_active ? W.scn_id : "");
        jb_add(b, ",\"name\":");
        jb_str(b, W.scn_active ? W.scn_name : "");
        jb_add(b, ",\"t\":");
        if (W.scn_active && W.scn_t0 >= 0.0) jb_num(b, world_time(&W) - W.scn_t0);
        else jb_add(b, "null");
        jb_add(b, ",\"pending\":%u,\"next\":", (unsigned)W.n_sched);
        if (next >= 0.0) jb_num(b, next);
        else jb_add(b, "null");
        jb_add(b, "}");
        jb_add(b, ",\"env\":{\"wind_from\":%.0f,\"wind_speed\":%.1f,\"turb\":%.2f,\"shear\":%.2f,"
                  "\"gust_amp\":%.1f,\"gust_period\":%.1f,\"oat\":%.1f,\"elev\":%.0f,\"vis\":%.0f,"
                  "\"cloud_base\":%.0f,\"cloud_cover\":%.2f,\"rain\":%.2f,\"hour\":%.2f,"
                  "\"dens_alt\":%.0f,\"sigma\":%.4f,\"microburst\":",
               W.wind_from, W.wind_speed, W.turb, e->shear, e->gust_amp, e->gust_period, e->oat, e->elev, e->vis,
               e->cloud_base, e->cloud_cover, e->rain, e->hour, sim_density_altitude(e->sigma), e->sigma);
        if (e->mb_on) {
            jb_add(b, "{\"n\":%.0f,\"e\":%.0f,\"radius\":%.0f,\"speed\":%.1f}", e->mb_n, e->mb_e, e->mb_radius,
                   e->mb_speed);
        } else {
            jb_add(b, "null");
        }
        jb_add(b, "}");
        /* geo-reference: the ground station puts its world (imagery, terrain, airports) here */
        jb_add(b, ",\"geo\":{\"lat\":%.7f,\"lon\":%.7f,\"elev\":%.2f,\"name\":", W.geo_lat, W.geo_lon, W.geo_elev);
        jb_str(b, W.geo_name);
        jb_add(b, ",\"terrain\":%s}", W.terrain.loaded ? "true" : "false");
    }
    {
        static char cbit[ST_CBIT_JSON];
        size_t n = busmon_cbit_json(&W, cbit, sizeof(cbit));
        jb_add(b, ",\"bus_cbit\":%s", (n > 0u) ? cbit : "[]");
    }
    {
        static char pj[PAD_MSG_LEN];
        (void)pad_sim_status_json(pj, sizeof(pj));
        jb_add(b, ",\"pad\":%s", pj);
    }
    {
        static char nz[ST_NOISE_JSON];
        (void)sensors_json(&W, nz, sizeof(nz));
        jb_add(b, ",\"noise\":%s", nz);
    }
    {
        static char mis[SIM_MISSION_JSON_MAX];
        (void)sim_mission_json(&W, mis, sizeof(mis));
        jb_add(b, ",\"mission\":%s", mis);
    }
    {
        static char obs[OBS_JSON_MAX];
        (void)sim_obstacles_json(&W, obs, sizeof(obs));
        jb_add(b, ",\"obstacles\":%s", obs);
    }
    {
        char cam[CAM_JSON_MAX];
        (void)sim_camera_json(&W, cam, sizeof(cam));
        jb_add(b, ",\"camera\":%s", cam);
    }
    {
        static char vis[SVU_JSON_MAX];
        (void)sim_vision_json(&W, vis, sizeof(vis));
        jb_add(b, ",\"vision\":%s", vis);
    }
    {
        char lid[LID_JSON_MAX];
        (void)sim_lidar_json(&W, lid, sizeof(lid));
        jb_add(b, ",\"lidar\":%s", lid);
    }
    {
        char igj[IG_STATUS_JSON_MAX];
        ig_host_status_json(&g_ig, &W, now_s(), igj, sizeof(igj));
        jb_add(b, ",\"ig\":%s", igj);
    }
    {
        static char appj[APP_JSON_MAX];
        size_t n = app_host_status_json(&g_app, appj, sizeof(appj));
        jb_add(b, ",\"app\":%s", (n > 0u) ? appj : "{}");
    }
    {
        static char bit[BIT_STATUS_MAX];
        (void)bit_json_status(&g_bit, &W, bit, sizeof(bit));
        jb_add(b, ",\"bit\":%s", bit);
    }
    jb_add(b, ",\"injected\":[");
    injected(b);
    jb_add(b, "],\"os\":%s}", os_json_status(&W));
    send_buf(-1, b);
}

/* AZOS tables of every lane for the OS tab (sent on connect and when a lane boots or stops). */
static void send_os_config(int client)
{
    const char *t = os_json_config(&W);
    server_send(client, t, strlen(t));
}

/* Names for the BIT view (FCS fault codes, BIT steps, bus CBIT tests), sent on connect. */
static void send_bit_config(int client)
{
    static char t[BIT_CONFIG_MAX];
    size_t n = bit_json_config(t, sizeof(t));
    if (n > 0u) server_send(client, t, n);
}

static void send_scenarios(int client)
{
    int i;
    jb_reset(&g_jb);
    jb_add(&g_jb, "{\"type\":\"scenarios\",\"list\":[");
    for (i = 0; i < scn_count(); i++) {
        const scenario_t *sc = scn_get(i);
        jb_add(&g_jb, "%s{\"id\":", i ? "," : "");
        jb_str(&g_jb, sc->id);
        jb_add(&g_jb, ",\"name\":");
        jb_str(&g_jb, sc->name);
        jb_add(&g_jb, ",\"category\":");
        jb_str(&g_jb, sc->category);
        jb_add(&g_jb, ",\"desc\":");
        jb_str(&g_jb, sc->desc);
        jb_add(&g_jb, ",\"start\":\"%s\"}",
               sc->start.height > 0.0 ? "air" : (sc->start.rotor ? "ground_run" : "ground"));
    }
    jb_add(&g_jb, "],\"presets\":[");
    for (i = 0; sim_env_presets[i] != NULL; i++) {
        jb_add(&g_jb, "%s", i ? "," : "");
        jb_str(&g_jb, sim_env_presets[i]);
    }
    jb_add(&g_jb, "]}");
    send_buf(client, &g_jb);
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
        bool m = SL->tlm.fcs.miscompare[i] > VOT_OUTPUT_THRESHOLD;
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

static bool cmd_maint(char *line)
{
    /* "maint <lane> <command ...>" */
    char *p = line + strlen(k_maint);
    int l;
    char lane[] = { '\0', '\0' }; /* the lane letter as a string */
    if (strlen(p) <= strlen(k_lane_arg) || p[1] != ' ') return false;
    lane[0] = p[0];
    l = lane_of(lane);
    if (l < 0) return false;
    p += strlen(k_lane_arg);
    if (strncmp(p, "rig", strlen("rig")) == 0 || strcmp(p, "ibit") == 0) {
        int i;
        for (i = 0; i < (int)HAL_LANES; i++) world_maint(&W, (uint8_t)i, p); /* the lanes rig together */
    } else {
        world_maint(&W, (uint8_t)l, p);
    }
    return true;
}

static void command(int client, const char *text)
{
    char line[CMD_LINE_MAX];
    char tmp[CMD_LINE_MAX];
    char *tok[ST_CMD_TOKENS];
    int n;
    bool ok = false;
    double a;
    snprintf(line, sizeof(line), "%s", text);
    {
        size_t L = strlen(line);
        while (L > 0u && (line[L - 1u] == '\r' || line[L - 1u] == '\n' || line[L - 1u] == ' ')) line[--L] = '\0';
    }
    if (strncmp(line, k_maint, strlen(k_maint)) == 0) {
        if (!cmd_maint(line)) world_event(&W, "WARN", "Rejected command: %s", line);
        return;
    }
    snprintf(tmp, sizeof(tmp), "%s", line);
    n = scn_split(tmp, tok, ST_CMD_TOKENS);
    if (n == 0) return;
    if (strcmp(tok[0], "sim") == 0 && n >= CMD_WORDS_NOARG) {
        if (strcmp(tok[1], "reset") == 0 && n == CMD_WORDS_1ARG) {
            heli_reset_t m = HELI_RESET_GROUND;
            ok = true;
            if (strcmp(tok[CMD_ARG1], "hover") == 0) m = HELI_RESET_HOVER;
            else if (strcmp(tok[CMD_ARG1], "cruise") == 0) m = HELI_RESET_CRUISE;
            else if (strcmp(tok[CMD_ARG1], "ground") != 0) ok = false;
            if (ok) {
                sim_scenario_clear(&W);
                geo_start_reset(&W, g_spot_file, m); /* on the airport's start spot, when the origin has one */
            }
        } else if (strcmp(tok[1], "pause") == 0 && n == CMD_WORDS_NOARG) {
            if (!g_paused) g_pause_by = (client >= 0) ? "ground_station" : "command";
            g_paused = true;
            ok = true;
        } else if (strcmp(tok[1], "resume") == 0 && n == CMD_WORDS_NOARG) {
            g_paused = false;
            ok = true;
        } else if (strcmp(tok[1], "speed") == 0 && n == CMD_WORDS_1ARG && num(tok[CMD_ARG1], &a)) {
            g_speed = clampd(a, CMD_SIM_SPEED_MIN, CMD_SIM_SPEED_MAX);
            ok = true;
        }
    } else if (strcmp(tok[0], "scn") == 0 && n == CMD_WORDS_NOARG && strcmp(tok[1], "list") == 0) {
        send_scenarios(client);
        ok = true;
    } else if (strcmp(tok[0], "pad") == 0) {
        ok = pad_sim_command(&W, line);
    } else if (strcmp(tok[0], "cam") == 0 && n == CMD_WORDS_1ARG && strcmp(tok[1], "watch") == 0) {
        ok = cam_stream_watch(client, tok[CMD_ARG1]); /* the live picture, for this client only */
    } else if (app_host_is_command(line)) {
        ok = app_host_command(&g_app, &W, &g_ig, line, now_s());
    } else if (ig_host_is_command(line)) {
        ok = ig_host_command(&g_ig, &W, line);
    } else {
        char placed[CMD_LINE_MAX];
        if (strcmp(tok[0], "in") == 0) pad_sim_browser_input(); /* the ground station takes control */
        /* a start that names no place is on the airport's start spot, not on its reference point */
        (void)geo_start_rewrite(&W, g_spot_file, line, placed, sizeof(placed));
        ok = sim_command(&W, placed);
    }
    if (!ok) {
        world_event(&W, "WARN", "Rejected command: %s", line);
    } else if (geo_start_is_origin(line)) {
        if (geo_start_spot(&W, g_spot_file)->found) {
            geo_start_say(&W, g_spot_file);
            geo_start_reset(&W, g_spot_file, HELI_RESET_GROUND); /* the origin's reset was on the reference point */
        }
        if (g_geo_file[0] != '\0' && !geo_start_save(&W, g_geo_file)) {
            world_event(&W, "WARN", "Cannot write %s: the origin is not kept for the next start", g_geo_file);
        }
    }
}

/* ---- Main ------------------------------------------------------------------------------------- */

static void on_open(void *ctx, int client)
{
    (void)ctx;
    send_schema(client);
    send_scenarios(client);
    send_os_config(client);
    send_bit_config(client);
    printf("Ground station connected (client %d)\n", client);
}

static void on_text(void *ctx, int client, const char *text)
{
    (void)ctx;
    command(client, text);
}

/* The app endpoint (SRV_APP_URL): the Start-menu starter finds this simulator and opens pages. */
static int on_app(void *ctx, const char *method, const char *body, char *out, size_t out_size)
{
    (void)ctx;
    return app_host_http(&g_app, &W, method, body, out, out_size, now_s());
}

/* app quit: tell the app windows to close (they show why and close themselves). */
static void app_close_pages(void)
{
    static const char msg[] = "{\"type\":\"app\",\"event\":\"quit\"}";
    if (!g_app.close_pages) return;
    g_app.close_pages = false;
    server_send(-1, msg, strlen(msg));
}

static void on_sigint(int s)
{
    (void)s;
    g_quit = 1;
}

static void usage(void)
{
    printf("usage: azos_sitl [--port N] [--root DIR] [--nvm DIR] [--reset ground|hover|cruise]\n"
           "                 [--scenarios DIR] [--scenario ID] [--terrain DIR] [--obstacles DIR]\n"
           "                 [--ig HOST:PORT] [--open] [--no-pad] [--app] [--ui PAGE]\n"
           "                 [--pad-list] [--pad-probe] [--tile-usage FILE] [--no-camera] [--no-vision]\n"
           "  --nvm        folder of the lanes' NVM images (default build/nvm); the last geo origin set\n"
           "               from the ground station is kept next to it in geo_origin.cfg and is the\n"
           "               start location (KSEA when none is kept)\n"
           "  --scenarios  folder of scenario files (default scenarios)\n"
           "  --scenario   start in that scenario\n"
           "  --terrain    folder of terrain grids for geo origin (default terrain_cache)\n"
           "  --obstacles  folder of the saved obstacle sets (default obstacles)\n"
           "  --ig         send the aircraft to an image generator over CIGI 3.3 / UDP (docs/icd/cigi-ig.md)\n"
           "  --port       HTTP port (an error when it is in use); without it, the first free port from\n"
           "               8080 (SRV_PORT_SEARCH ports are tried); with --app, from 8090 (APP_PORT_FIRST,\n"
           "               APP_PORT_COUNT ports)\n"
           "  --open       open the ground station in the default browser once the server is listening\n"
           "  --ui         open a page in an app window once listening: launcher, telemetry,\n"
           "               groundstation, mission or scenarios (docs/icd/ground-station-protocol.md)\n"
           "  --app        started by the AZOS app (tools/app): app quit stops the simulator; refuses to\n"
           "               start when another simulator runs with the same NVM folder\n"
           "  --no-pad     do not use the game controller natively (the ground station reads it)\n"
           "  --no-camera  start with the forward cameras off (cam on switches them on; sim/camera.h);\n"
           "               the vision computer then stays off too\n"
           "  --no-vision  start with the vision computer off (vision on switches it on). Without it the\n"
           "               vision computer, the cameras and the obstacle lidar run from the start and\n"
           "               whenever no scenario runs; a scenario switches them itself\n"
           "  --pad-list   list the game controllers and exit\n"
           "  --pad-probe  list them, send one mild test pulse to the preferred one, and exit\n"
           "  --tile-usage Google 3D Tiles usage file to use instead of the one shared with the Unreal IG\n"
           "               (docs/design/google-tiles-budget.md); for tests\n");
}

/** Create a directory and its parents; false when it cannot be created. */
static bool make_dirs(const char *path)
{
    char p[ST_PATH_TEXT];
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
            if ((mkdir(p, S_IRWXU | S_IRWXG | S_IRWXO) != 0) && (errno != EEXIST)) {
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
    char url[ST_URL_TEXT];
    snprintf(url, sizeof(url), "http://localhost:%d/", port);
#ifdef _WIN32
    ShellExecuteA(NULL, "open", url, NULL, NULL, SW_SHOWNORMAL);
#else
    {
        char cmd[ST_SHELL_TEXT];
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
    int port = SRV_DEFAULT_PORT, i;
    bool port_given = false;
    bool by_app = false;
    int ui_page = -1;
    uint16_t chosen = 0;
    double quit_t = 0.0;
    const char *root = "groundstation";
    const char *nvm = "build/nvm";
    const char *scn_dir = "scenarios";
    const char *scn_first = NULL;
    const char *terrain_dir = NULL;
    const char *obs_dir = NULL;
    const char *ig_addr = NULL;
    heli_reset_t start = HELI_RESET_GROUND;
    bool open = false;
    bool pad = true;
    bool camera = true;
    bool vision = true;
    int pad_probe = -1; /* -1 none, 0 list, 1 list and pulse */
    server_cb_t cb = { on_open, on_text, NULL, on_app };
    double last, next_frame, next_status, next_bus, next_advice, budget = 0.0;

    for (i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            port = atoi(argv[++i]);
            port_given = true;
        } else if (strcmp(argv[i], "--app") == 0) {
            by_app = true;
        } else if (strcmp(argv[i], "--ui") == 0 && i + 1 < argc) {
            ui_page = app_page_find(argv[++i]);
            if (ui_page < 0) {
                usage();
                return ST_EXIT_USAGE;
            }
        } else if (strcmp(argv[i], "--root") == 0 && i + 1 < argc) root = argv[++i];
        else if (strcmp(argv[i], "--nvm") == 0 && i + 1 < argc) nvm = argv[++i];
        else if (strcmp(argv[i], "--reset") == 0 && i + 1 < argc) {
            ++i;
            start = strcmp(argv[i], "hover") == 0 ? HELI_RESET_HOVER
                  : (strcmp(argv[i], "cruise") == 0 ? HELI_RESET_CRUISE : HELI_RESET_GROUND);
        } else if (strcmp(argv[i], "--scenarios") == 0 && i + 1 < argc) {
            scn_dir = argv[++i];
        } else if (strcmp(argv[i], "--scenario") == 0 && i + 1 < argc) {
            scn_first = argv[++i];
        } else if (strcmp(argv[i], "--terrain") == 0 && i + 1 < argc) {
            terrain_dir = argv[++i];
        } else if (strcmp(argv[i], "--obstacles") == 0 && i + 1 < argc) {
            obs_dir = argv[++i];
        } else if (strcmp(argv[i], "--open") == 0) {
            open = true;
        } else if (strcmp(argv[i], "--no-pad") == 0) {
            pad = false;
        } else if (strcmp(argv[i], "--no-camera") == 0) {
            camera = false;
        } else if (strcmp(argv[i], "--no-vision") == 0) {
            vision = false;
        } else if (strcmp(argv[i], "--pad-list") == 0) {
            pad_probe = 0;
        } else if (strcmp(argv[i], "--pad-probe") == 0) {
            pad_probe = 1;
        } else if (strcmp(argv[i], "--ig") == 0 && i + 1 < argc) {
            ig_addr = argv[++i];
        } else if (strcmp(argv[i], "--tile-usage") == 0 && i + 1 < argc) {
            gtiles_set_path(argv[++i]);
        } else {
            usage();
            return ST_EXIT_USAGE;
        }
    }
    if (pad_probe >= 0) {
        return pad_sim_probe(nvm, pad_probe > 0);
    }
#ifdef _WIN32
    timeBeginPeriod(1);
#endif
    if (!make_dirs(nvm)) {
        fprintf(stderr, "azos_sitl: cannot create %s; NVM will not be saved\n", nvm);
        nvm = "";
    }
    app_host_init(&g_app, root, nvm, by_app);
    if (by_app) {
        /* the AZOS app runs one simulator: never a second one on the same NVM folder */
        unsigned long other_pid = 0u;
        unsigned other_port = 0u;
        if (app_host_other_instance(&g_app, &other_pid, &other_port)) {
            fprintf(stderr,
                    "azos_sitl: another AZOS simulator runs with this NVM folder (PID %lu, http://localhost:%u/, "
                    "instance file %s): not starting a second one\n",
                    other_pid, other_port, g_app.instance_path);
            return 1;
        }
    }
    signal(SIGINT, on_sigint);
    world_init(&W, nvm);
    W.realtime = true; /* the lanes' frame deadline is watched (AZOS_PORT_HOST_DEADLINE_US) */
    W.cam.on = camera; /* the forward cameras are on unless --no-camera (sim/camera.h) */
    /* the vision computer, and the obstacle lidar with it, are fitted: on from the start and
       whenever no scenario runs, unless --no-vision or --no-camera (docs/design/night-sensing.md) */
    W.vis_auto = vision && camera;
    if (W.vis_auto) (void)sim_command(&W, "vision on");
    bit_track_init(&g_bit);
    if (terrain_dir != NULL) snprintf(W.terrain_dir, sizeof(W.terrain_dir), "%s", terrain_dir);
    snprintf(W.www_root, sizeof(W.www_root), "%s", root); /* the terrain tool is next to this folder */
    if (obs_dir != NULL) sim_obstacles_set_dir(&W.obs, obs_dir);
    (void)geo_start_path(nvm, g_geo_file, sizeof(g_geo_file));
    (void)geo_start_spot_path(root, g_spot_file, sizeof(g_spot_file));
    if (geo_start_apply(&W, g_geo_file)) {
        printf("Start location: %s (kept in %s)\n", W.geo_name, g_geo_file);
    } else {
        printf("Start location: %s (no origin kept%s%s)\n", W.geo_name, g_geo_file[0] ? " in " : "", g_geo_file);
    }
    if (geo_start_spot(&W, g_spot_file)->found) {
        const geo_spot_t *sp = geo_start_spot(&W, g_spot_file);
        geo_start_say(&W, g_spot_file);
        geo_start_reset(&W, g_spot_file, HELI_RESET_GROUND);
        printf("Start spot: %s, %.0f m from the reference point (%s)\n", sp->name, hypot(sp->n, sp->e), g_spot_file);
    }
    ig_host_init(&g_ig);
    g_ig.pid = (uint32_t)g_app.pid; /* told to the IG: which simulator it shows */
    aural_init(&g_aural);
    advice_init(&g_advice);
    if (ig_addr != NULL) {
        (void)ig_host_connect(&g_ig, &W, ig_addr, 0u);
    }
    if (start != HELI_RESET_GROUND) geo_start_reset(&W, g_spot_file, start);
    pad_sim_init(&W, nvm, pad);
    printf("Scenarios: %d loaded from %s\n", scn_load_dir(scn_dir), scn_dir);
    if (scn_first != NULL) {
        const scenario_t *sc = scn_find(scn_first);
        if (sc == NULL) {
            fprintf(stderr, "azos_sitl: no scenario %s in %s\n", scn_first, scn_dir);
            return ST_EXIT_USAGE;
        }
        (void)sim_scenario_run(&W, sc);
    }
    g_resets_seen = W.resets;
    if (port_given) {
        if (port < 1 || port > APP_PORT_MAX || server_open((uint16_t)port, root) != 0) {
            fprintf(stderr, "azos_sitl: cannot listen on port %d (already in use?)\n", port);
            return 1;
        }
    } else {
        /* the default port may be taken (another web application): the next free one. The AZOS
           app keeps off 8080, which other programs (a WSL relay) come back to. */
        int first = by_app ? APP_PORT_FIRST : SRV_DEFAULT_PORT;
        int count = by_app ? APP_PORT_COUNT : SRV_PORT_SEARCH;
        if (server_open_search((uint16_t)first, count, root, &chosen) != 0) {
            fprintf(stderr, "azos_sitl: cannot listen on any port from %d to %d (all in use?); give one with --port\n",
                    first, first + count - 1);
            return 1;
        }
        if ((int)chosen != first) printf("Port %d is in use: using port %u.\n", first, (unsigned)chosen);
        port = (int)chosen;
    }
    g_ig.http_port = (uint16_t)port; /* told to the IG: its cockpit displays load the pages from here */
    app_host_listening(&g_app, (uint16_t)port);
    printf("AZOS SITL running. Open http://localhost:%d/ in a browser. Ctrl+C to stop.\n", port);
    printf("  lanes: A = %s\n         B = %s\n         C = %s\n", fcs_claw_a.name, fcs_claw_b.name, fcs_claw_c.name);
    printf("  Google 3D Tiles usage file: %s\n", (gtiles_path()[0] != '\0') ? gtiles_path() : "none (no folder known)");
    fflush(stdout);
    if (open) {
        open_browser(port);
    }
    if (ui_page >= 0) {
        (void)app_host_open(&g_app, &W, (app_page_t)ui_page, now_s());
    }

    last = now_s();
    next_frame = last;
    next_status = last;
    next_bus = last;
    next_advice = last;
    while (!g_quit) {
        double t = now_s();
        double dt = t - last;
        uint32_t steps = 0;
        last = t;
        if (dt > ST_DT_MAX_S) dt = ST_DT_MAX_S;
        if (!g_paused) budget += dt * g_speed * (double)WORLD_STEPS_PER_S;
        while (budget >= 1.0 && steps < ST_MAX_STEPS) {
            world_step(&W);
            sim_tick(&W);
            bit_track_step(&g_bit, &W);
            budget -= 1.0;
            steps++;
        }
        if (W.resets != g_resets_seen) {
            /* restarted (reset, start or scenario): new signal set, counters from zero */
            g_resets_seen = W.resets;
            memset(g_miscompares, 0, sizeof(g_miscompares));
            advice_reset(&g_advice); /* a new start: the state found is not the pilot's doing */
            send_schema(-1);
        }
        /* cannot keep up: slow down instead of spiralling. The window is the lanes' frame
           deadline on the host (azos_port_host_params.h): a tick whose work takes longer in
           real time makes the lanes lose real time and is reported as a missed deadline. */
        if (budget > (double)AZOS_PORT_HOST_DEADLINE_US / (double)WORLD_STEP_US) {
            budget = (double)AZOS_PORT_HOST_DEADLINE_US / (double)WORLD_STEP_US;
        }
        update_counters();
        {
            static char pm[PAD_MSG_LEN];
            pad_req_t req = { false };
            int pn;
            pad_sim_poll(&W, t, g_paused, &req);
            if (req.pause_toggle) {
                if (ig_host_menu_available(&g_ig)) {
                    ig_host_menu_toggle(&g_ig); /* OPTIONS opens the IG's menu, which pauses */
                } else {
                    g_paused = !g_paused;
                    g_pause_by = "controller";
                }
            }
            pn = pad_sim_message(pm, sizeof(pm), t);
            if (pn > 0 && server_clients() > 0) server_send(-1, pm, (size_t)pn);
        }
        if (t >= next_advice) {
            advice_tick(); /* before the events go out: its notes are events */
            next_advice += 1.0 / ADVICE_STEP_HZ;
            if (next_advice < t) next_advice = t + 1.0 / ADVICE_STEP_HZ;
        }
        drain_events();
        cam_stream_poll(&W); /* the camera picture, to the clients that watch it */
        if (t >= next_frame) {
            if (server_clients() > 0) send_frame();
            next_frame += 1.0 / ST_FRAME_HZ;
            if (next_frame < t) next_frame = t + 1.0 / ST_FRAME_HZ;
        }
        if (t >= next_bus) {
            static char mon[DP_JSON_CAP];
            size_t n = (server_clients() > 0) ? busmon_json(&W, mon, sizeof(mon)) : 0u;
            if (n > 0u) server_send(-1, mon, n);
            next_bus += 1.0 / ST_BUS_HZ;
            if (next_bus < t) next_bus = t + 1.0 / ST_BUS_HZ;
        }
        if (t >= next_status) {
            if (os_json_changed(&W) && server_clients() > 0) send_os_config(-1);
            if (server_clients() > 0) send_status();
            next_status += 1.0 / ST_STATUS_HZ;
            if (next_status < t) next_status = t + 1.0 / ST_STATUS_HZ;
        }
        g_ig.glance_pad = pad_sim_glance_count(); /* D-pad left: the IG's cockpit view glances too */
        g_ig.view_pad = pad_sim_camera_count();   /* R1 tapped: the IG's next view too */
        g_ig.viscam_pad = pad_sim_viscam_count(); /* R3: the IG's vision camera inset */
        pad_sim_look(&g_ig.look_x, &g_ig.look_y); /* R1 held + right stick: the IG's camera turns */
        pad_sim_menu_counts(g_ig.menu_count);
        g_ig.guide = true; /* the overlay page, ui help and ui advice: the IG's menu offers them */
        g_ig.advice_on = g_app.set.advice;
        g_ig.help_on = g_app.help;
        aural_tick(t);
        ig_host_poll(&g_ig, &W, t, g_paused, g_speed);
        pad_sim_set_menu(g_ig.connected && g_ig.ig_menu_open);
        {
            char ic[IG_CMD_MAX];
            while (ig_host_pop_command(&g_ig, ic, sizeof(ic))) {
                command(-1, ic); /* the IG's requests: pause, resume, ui open, btn ... */
            }
        }
        g_app.clients = (unsigned)server_clients();
        app_host_poll(&g_app, &W, &g_ig, t);
        sim_terrain_poll(&W, t); /* grids being built for the MISSION tab (terrain build) */
        app_close_pages();
        if (g_app.quit && quit_t <= 0.0) quit_t = t + APP_QUIT_LINGER_S; /* the pages get the quit message */
        if (quit_t > 0.0 && t >= quit_t) g_quit = 1;
        fflush(stdout);
        server_poll(1, &cb);
    }
    app_host_shutdown(&g_app, &W, &g_ig); /* the IG the app started, the instance file */
    ig_host_disconnect(&g_ig, &W);
    pad_sim_shutdown(&W); /* rumble off, trigger effects off, lights reset */
    printf("\nStopping: saving lane NVM.\n");
    for (i = 0; i < (int)HAL_LANES; i++) W.lane[i].io.nvm_dirty = true;
    world_save_nvm(&W);
    server_close();
#ifdef _WIN32
    timeEndPeriod(1);
#endif
    return 0;
}
