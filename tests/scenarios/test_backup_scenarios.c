/**
 * @file test_backup_scenarios.c
 * @brief Closed-loop scenario tests of the backup control unit (apps/backup): a software error
 *        common to the three primary lanes in hover, in cruise and on the approach, the
 *        engagement of the backup with its transient, and a landing flown on the backup by a
 *        scripted pilot who moves only the inceptors. Also: the guarded switch, the backup that
 *        cannot take the actuators from healthy lanes, the loss of the backup, and the reset on
 *        the ground. Failures are injected with the ground-station commands ("fault common ...",
 *        "fault bcu ...", "bcu ...", docs/icd/ground-station-protocol.md). Design and the measured
 *        numbers: docs/design/backup-fcs.md.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "bcu.h"
#include "ecu.h"
#include "commands.h"
#include "fcs_internal.h"
#include "mon_watch.h"
#include "ut.h"
#include "world.h"

#define PI 3.14159265358979323846
#define R2D (180.0 / PI)
#define D2R (PI / 180.0)
#define DT (1.0 / (double)WORLD_STEPS_PER_S)

static world_t W;

/* ---- The scripted pilot ----------------------------------------------------------------------- */

/**
 * A pilot who flies on what a pilot has when the primary system is gone: the attitude, the
 * heading and the rates of turn he sees (outside and on the standby instrument), his speed over
 * the ground and his height and rate of descent by eye. He moves only the four inceptors. He
 * looks every PILOT_PERIOD_S, acts on what he saw PILOT_DELAY_S ago, and does not move an
 * inceptor faster than PILOT_STICK_RATE. He holds an attitude with the stick, a speed with the
 * attitude, a rate of descent with the lever and a heading with the pedals, and keeps the
 * inceptor where the aircraft needs it (the "trim" he feels).
 */
#define PILOT_PERIOD_S 0.05
#define PILOT_DELAY_S 0.25
#define PILOT_STICK_RATE 1.5 /* of full travel per second */
#define PILOT_HIST 24
/* lead: inceptor travel against the rate he sees, per rad/s (he stops a motion before it has
   become an attitude error) */
#define PILOT_LEAD_PITCH 0.35
#define PILOT_LEAD_ROLL 0.20
#define PILOT_LEAD_YAW 0.30

/** His delay; PILOT_DELAY_S unless a case studies a slower pilot. */
static double g_pilot_delay = PILOT_DELAY_S;

typedef struct {
    double phi, theta, psi, vx, vy, vs, agl;
    double p, q, r; /**< Rates of roll, pitch and yaw as he sees the attitude move, rad/s. */
} seen_t;

typedef struct {
    /* what he wants */
    double vx_cmd;   /**< Speed over the ground along the nose, m/s. */
    double vy_cmd;   /**< Speed over the ground to the right, m/s. */
    double vs_cmd;   /**< Vertical speed, m/s, up positive. */
    double psi_cmd;  /**< Heading, rad. */
    double att_max;  /**< Largest attitude he uses, rad. */
    /* what he holds */
    double lon, lat, coll, ped;    /**< Where he holds the inceptors. */
    double theta_ref, phi_ref;     /**< Attitudes that hold the speed (he finds them). */
    seen_t hist[PILOT_HIST];
    int n_hist;
    double t_next;
    bool on;
    /* workload */
    double travel;   /**< Inceptor travel since the start, full travels (all four). */
    double max_dev;  /**< Largest cyclic displacement from where it was at the start. */
    double lon0, lat0;
} pilot_t;

static pilot_t P;

static double clampd(double x, double lo, double hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

static double wrap(double a)
{
    while (a > PI) a -= 2.0 * PI;
    while (a < -PI) a += 2.0 * PI;
    return a;
}

static seen_t look(void)
{
    seen_t s;
    double c = cos(W.heli.psi), sn = sin(W.heli.psi);
    s.phi = W.heli.phi;
    s.theta = W.heli.theta;
    s.psi = W.heli.psi;
    s.vx = c * W.heli.vel_ned[0] + sn * W.heli.vel_ned[1];
    s.vy = -sn * W.heli.vel_ned[0] + c * W.heli.vel_ned[1];
    s.vs = -W.heli.vel_ned[2];
    s.agl = world_agl(&W);
    s.p = W.heli.p;
    s.q = W.heli.q;
    s.r = W.heli.r;
    return s;
}

/** The pilot takes the inceptors where they are and holds the present flight condition. */
static void pilot_take(void)
{
    seen_t s = look();
    int i;
    memset(&P, 0, sizeof(P));
    P.lon = P.lon0 = W.ck.lon;
    P.lat = P.lat0 = W.ck.lat;
    P.coll = W.ck.coll;
    P.ped = W.ck.ped;
    P.vx_cmd = s.vx;
    P.vy_cmd = 0.0;
    P.vs_cmd = 0.0;
    P.psi_cmd = s.psi;
    P.theta_ref = s.theta;
    P.phi_ref = s.phi;
    P.att_max = 12.0 * D2R;
    for (i = 0; i < PILOT_HIST; i++) P.hist[i] = s;
    P.t_next = world_time(&W);
    P.on = true;
}

static double slew(double from, double to, double lo, double hi)
{
    double d = clampd(to - from, -PILOT_STICK_RATE * PILOT_PERIOD_S, PILOT_STICK_RATE * PILOT_PERIOD_S);
    return clampd(from + d, lo, hi);
}

static void pilot_step(void)
{
    seen_t s;
    double th_cmd, ph_cmd, lon, lat, coll, ped, e;
    int i, back = (int)(g_pilot_delay / PILOT_PERIOD_S + 0.5);
    if (!P.on || world_time(&W) < P.t_next) {
        return;
    }
    P.t_next += PILOT_PERIOD_S;
    for (i = PILOT_HIST - 1; i > 0; i--) P.hist[i] = P.hist[i - 1];
    P.hist[0] = look();
    s = P.hist[(back < PILOT_HIST) ? back : PILOT_HIST - 1];

    /* speed with attitude: nose down to go faster, right wing down to go right */
    e = P.vx_cmd - s.vx;
    P.theta_ref += -0.002 * clampd(e, -5.0, 5.0) * PILOT_PERIOD_S;
    P.theta_ref = clampd(P.theta_ref, -P.att_max, P.att_max);
    th_cmd = clampd(P.theta_ref - 0.03 * clampd(e, -8.0, 8.0), -P.att_max, P.att_max);
    e = P.vy_cmd - s.vy;
    P.phi_ref += 0.002 * clampd(e, -5.0, 5.0) * PILOT_PERIOD_S;
    P.phi_ref = clampd(P.phi_ref, -P.att_max, P.att_max);
    ph_cmd = clampd(P.phi_ref + 0.03 * clampd(e, -8.0, 8.0), -P.att_max, P.att_max);

    /* attitude with the stick: forward stick lowers the nose, right stick rolls right */
    e = th_cmd - s.theta;
    P.lon += -0.6 * e * PILOT_PERIOD_S;
    lon = P.lon - 1.6 * e + PILOT_LEAD_PITCH * s.q;
    e = ph_cmd - s.phi;
    P.lat += 0.6 * e * PILOT_PERIOD_S;
    lat = P.lat + 1.6 * e - PILOT_LEAD_ROLL * s.p;
    /* rate of descent with the lever */
    e = P.vs_cmd - s.vs;
    P.coll += 0.02 * e * PILOT_PERIOD_S;
    coll = P.coll + 0.04 * e;
    /* heading with the pedals */
    e = wrap(P.psi_cmd - s.psi);
    P.ped += 0.3 * e * PILOT_PERIOD_S;
    ped = P.ped + 1.0 * e - PILOT_LEAD_YAW * s.r;

    lon = slew(W.ck.lon, lon, -1.0, 1.0);
    lat = slew(W.ck.lat, lat, -1.0, 1.0);
    coll = slew(W.ck.coll, coll, 0.0, 1.0);
    ped = slew(W.ck.ped, ped, -1.0, 1.0);
    P.travel += fabs(lon - W.ck.lon) + fabs(lat - W.ck.lat) + fabs(coll - W.ck.coll) + fabs(ped - W.ck.ped);
    P.max_dev = fmax(P.max_dev, fmax(fabs(lon - P.lon0), fabs(lat - P.lat0)));
    W.ck.lon = lon;
    W.ck.lat = lat;
    W.ck.coll = coll;
    W.ck.ped = ped;
}

/* ---- Helpers ---------------------------------------------------------------------------------- */

/** What a flight segment showed. */
typedef struct {
    double att0[2], alt0, psi0;
    double max_att;      /**< Largest change of roll or pitch, deg. */
    double max_alt;      /**< Largest change of height, m. */
    double max_psi;      /**< Largest change of heading, deg. */
    double max_rate;     /**< Largest roll, pitch or yaw rate, deg/s. */
    double max_act;      /**< Largest movement of a ram from where it was at the start, half strokes. */
    double act0[HELI_ACTS];
    double undriven_s;   /**< Time with no MCE channel of an actuator engaged, s. */
    bool crashed;
} watch_t;

static void watch_reset(watch_t *wt)
{
    int a;
    memset(wt, 0, sizeof(*wt));
    wt->att0[0] = W.heli.phi * R2D;
    wt->att0[1] = W.heli.theta * R2D;
    wt->psi0 = W.heli.psi;
    wt->alt0 = heli_height(&W.heli);
    for (a = 0; a < HELI_ACTS; a++) wt->act0[a] = W.heli.act[a];
}

static bool act_driven(int a)
{
    int k;
    for (k = 0; k < ACT_CH; k++) {
        if (W.acts.u[a].ch[k].powered && W.acts.u[a].ch[k].state == HAL_MCE_ST_ENGAGED) return true;
    }
    return false;
}

/** True when every actuator has a channel that follows the backup and no channel follows a lane. */
static bool backup_has_actuators(void)
{
    int a, k;
    for (a = 0; a < HELI_ACTS; a++) {
        int bk = 0;
        for (k = 0; k < ACT_CH; k++) {
            const mce_chan_t *c = &W.acts.u[a].ch[k];
            if (c->powered && c->state == HAL_MCE_ST_ENGAGED) {
                if (!c->bk_mode) return false;
                bk++;
            }
        }
        if (bk == 0) return false;
    }
    return true;
}

static int backup_channels(void)
{
    int a, k, n = 0;
    for (a = 0; a < HELI_ACTS; a++) {
        for (k = 0; k < ACT_CH; k++) {
            n += (W.acts.u[a].ch[k].bk_mode && W.acts.u[a].ch[k].state == HAL_MCE_ST_ENGAGED) ? 1 : 0;
        }
    }
    return n;
}

/** Steps flown in this case: a clock that does not stop when a crash freezes the model. */
static long g_steps;

static double now(void)
{
    return (double)g_steps * DT;
}

static void step(watch_t *wt)
{
    g_steps++;
    pilot_step();
    world_step(&W);
    sim_tick(&W);
    if (wt != NULL) {
        double a = fmax(fabs(W.heli.phi * R2D - wt->att0[0]), fabs(W.heli.theta * R2D - wt->att0[1]));
        double r = fmax(fabs(W.heli.p), fmax(fabs(W.heli.q), fabs(W.heli.r))) * R2D;
        bool all = true;
        int i;
        wt->max_att = fmax(wt->max_att, a);
        wt->max_alt = fmax(wt->max_alt, fabs(heli_height(&W.heli) - wt->alt0));
        wt->max_psi = fmax(wt->max_psi, fabs(wrap(W.heli.psi - wt->psi0)) * R2D);
        wt->max_rate = fmax(wt->max_rate, r);
        for (i = 0; i < HELI_ACTS; i++) {
            wt->max_act = fmax(wt->max_act, fabs(W.heli.act[i] - wt->act0[i]));
            all = all && act_driven(i);
        }
        if (!all) wt->undriven_s += DT;
        wt->crashed = wt->crashed || W.heli.crashed;
    }
}

static void fly(double s, watch_t *wt)
{
    long n = (long)(s * WORLD_STEPS_PER_S + 0.5);
    while (n-- > 0) step(wt);
}

/** Flight phases in which the failures are injected. */
typedef enum { FP_HOVER = 0, FP_CRUISE, FP_APPROACH, FP_N } phase_t;

static const char *const k_phase[FP_N] = { "hover", "cruise", "approach" };

/**
 * Bring the aircraft to a flight phase on the primary system: the hover at 30 m, the cruise at
 * 40 m/s and 300 m, or an approach (25 m/s at 150 m, then 8 s into a descent with the lever
 * lowered). The lanes are engaged, the backup armed and its trim settled.
 */
static void boot(phase_t ph)
{
    world_init(&W, "");
    memset(&P, 0, sizeof(P));
    g_pilot_delay = PILOT_DELAY_S;
    if (ph == FP_HOVER) {
        world_reset(&W, HELI_RESET_HOVER);
    } else if (ph == FP_CRUISE) {
        world_reset(&W, HELI_RESET_CRUISE);
    } else {
        heli_start_t st;
        memset(&st, 0, sizeof(st));
        st.height = 150.0;
        st.speed = 25.0;
        UT_ASSERT(world_start(&W, &st));
    }
    fly(15.0, NULL);
    if (ph == FP_APPROACH) {
        W.ck.coll = 0.30;
        fly(8.0, NULL);
    }
}

static void cmd(const char *c)
{
    UT_ASSERT(sim_command(&W, c));
}

static const fcs_bus_msg_t *tlm(int lane)
{
    return &W.lane[lane].tlm;
}

static bool has_cas(int lane, int c)
{
    const msg_tlm_health_t *h = &tlm(lane)->health;
    int i;
    for (i = 0; i < h->n_cas && i < (int)FCS_CAS_MAX; i++) {
        if (h->cas[i] == (uint8_t)c) return true;
    }
    return false;
}

static bool fault_on(int lane, fcs_fault_t code)
{
    const fcs_p2_t *p2 = &W.lane[lane].fcs.p2;
    int i;
    for (i = 0; i < p2->n_faults; i++) {
        if (p2->faults[i].code == (fcs_fault_code_t)code && p2->faults[i].active) return true;
    }
    return false;
}

static int engaged_lanes(void)
{
    int i, n = 0;
    for (i = 0; i < (int)HAL_LANES; i++) n += W.lane[i].relay ? 1 : 0;
    return n;
}

/** What an engagement of the backup showed. */
typedef struct {
    double t_engage;  /**< From the start of the watch to the unit engaged and every channel following it, s (< 0: never). */
    double step;      /**< Largest |command of the unit - ram position| in the frame it engaged, half strokes. */
    watch_t w;        /**< The aircraft over the watch, the inceptors not moved. */
} engage_t;

/** Watch the aircraft for s seconds and note when the backup has the actuators. */
static void engage_watch(engage_t *e, double s)
{
    double t0 = now();
    bool unit = false;
    int a;
    memset(e, 0, sizeof(*e));
    e->t_engage = -1.0;
    watch_reset(&e->w);
    while (now() - t0 < s) {
        step(&e->w);
        if (!unit && W.bcu.bcu.state == (uint8_t)BCU_ST_ENGAGED) {
            unit = true;
            for (a = 0; a < HELI_ACTS; a++) {
                e->step = fmax(e->step, fabs((double)W.bcu.bcu.servo[a] / (double)BCU_Q15_ONE - W.heli.act[a]));
            }
        }
        if (e->t_engage < 0.0 && bcu_host_engaged(&W) && backup_has_actuators()) {
            e->t_engage = now() - t0;
        }
    }
}

static void say_engage(const char *what, const engage_t *e)
{
    if (!ut_listing()) {
        printf("    %s: backup has the actuators after %.0f ms, actuators not driven for %.0f ms, command step %.4f; "
               "then %.2f deg attitude, %.2f deg heading, %.2f m height, %.1f deg/s, ram %.4f\n",
               what, e->t_engage * 1000.0, e->w.undriven_s * 1000.0, e->step, e->w.max_att, e->w.max_psi, e->w.max_alt,
               e->w.max_rate, e->w.max_act);
    }
}

/** What a landing showed. */
typedef struct {
    bool down;            /**< Skids on the ground. */
    double t;             /**< From the start of the descent to the touchdown, s. */
    double sink, gs;      /**< Rate of descent and speed over the ground at the touchdown, m/s. */
    double roll, pitch;   /**< Attitude at the touchdown, deg. */
    double max_att;       /**< Largest roll or pitch angle on the way, deg. */
    double max_sink;      /**< Largest rate of descent on the way, m/s. */
    double travel;        /**< Inceptor travel of the pilot, full travels. */
    double max_dev;       /**< Largest cyclic displacement from where the pilot took it, of full travel. */
    double nr_min, nr_max; /**< Rotor speed on the way and for 4 s on the ground with the lever coming down, %. */
    double nr_end;         /**< Rotor speed 4 s after the engine switches were put to OFF, %. */
    bool crashed;
} landing_t;

static double toward(double from, double to, double rate)
{
    double d = clampd(to - from, -rate * DT, rate * DT);
    return from + d;
}

/**
 * The pilot lands from where he is: he slows down and descends by height bands (30 m/s and
 * 4 m/s down above 120 m, 18 and 3 above 60 m, 8 and 2 above 30 m, 3 and 1.0 above 15 m, then
 * vertically at 0.6 m/s and 0.4 m/s below 2.5 m; from a hover never faster than 1.2 m/s down),
 * touches down, lowers the lever and switches the engines off.
 */
static void land(landing_t *l, double timeout_s)
{
    double t0 = now();
    double vx0 = fmax(P.vx_cmd, 0.0);
    double sink_prev = 0.0, gs_prev = 0.0;
    memset(l, 0, sizeof(*l));
    l->nr_min = l->nr_max = heli_nr(&W.heli);
    while (!W.heli.wow && !W.heli.crashed && now() - t0 < timeout_s) {
        double agl = world_agl(&W);
        double vx, vs;
        if (agl > 120.0) { vx = 30.0; vs = -4.0; }
        else if (agl > 60.0) { vx = 18.0; vs = -3.0; }
        else if (agl > 30.0) { vx = 8.0; vs = -2.0; }
        else if (agl > 15.0) { vx = 3.0; vs = -1.0; }
        else if (agl > 2.5) { vx = 0.0; vs = -0.6; }
        else { vx = 0.0; vs = -0.4; }
        if (vx0 < 2.0) {
            vx = 0.0; /* from the hover: straight down, slowly (no forward speed to keep the rotor out of its own wake) */
            vs = fmax(vs, -1.2);
        }
        P.vx_cmd = toward(P.vx_cmd, fmin(vx, fmax(vx0, P.vx_cmd)), 0.8);
        P.vs_cmd = toward(P.vs_cmd, vs, 1.0);
        sink_prev = W.heli.vel_ned[2];
        gs_prev = hypot(W.heli.vel_ned[0], W.heli.vel_ned[1]);
        step(NULL);
        l->max_att = fmax(l->max_att, fmax(fabs(W.heli.phi), fabs(W.heli.theta)) * R2D);
        l->max_sink = fmax(l->max_sink, W.heli.vel_ned[2]);
        l->nr_min = fmin(l->nr_min, heli_nr(&W.heli));
        l->nr_max = fmax(l->nr_max, heli_nr(&W.heli));
    }
    l->down = W.heli.wow;
    l->t = now() - t0;
    l->sink = sink_prev;
    l->gs = gs_prev;
    l->roll = W.heli.phi * R2D;
    l->pitch = W.heli.theta * R2D;
    l->travel = P.travel;
    l->max_dev = P.max_dev;
    /* on the ground: the lever down, the other inceptors where they are, then the engines off */
    P.on = false;
    t0 = now();
    while (now() - t0 < 8.0) {
        W.ck.coll = fmax(W.ck.coll - 0.3 * DT, 0.0);
        if (now() - t0 > 4.0) W.ck.eng_sw[0] = W.ck.eng_sw[1] = HAL_ENG_SW_OFF;
        step(NULL);
        if (now() - t0 <= 4.0) {
            l->nr_min = fmin(l->nr_min, heli_nr(&W.heli));
            l->nr_max = fmax(l->nr_max, heli_nr(&W.heli));
        }
    }
    l->nr_end = heli_nr(&W.heli);
    l->crashed = W.heli.crashed;
}

static void say_landing(const char *what, const landing_t *l)
{
    if (!ut_listing()) {
        if (l->crashed) printf("    crash: %s\n", W.heli.crash_reason);
        printf("    %s: touchdown after %.0f s at %.2f m/s down and %.2f m/s over the ground, roll %.1f pitch %.1f deg; "
               "on the way up to %.1f deg and %.1f m/s down; inceptor travel %.1f, cyclic up to %.2f from where it was; "
               "rotor %.1f to %.1f %%, %.0f %% 4 s after the engines were switched off%s\n",
               what, l->t, l->sink, l->gs, l->roll, l->pitch, l->max_att, l->max_sink, l->travel, l->max_dev, l->nr_min, l->nr_max, l->nr_end,
               l->crashed ? "; CRASHED" : "");
    }
}

/** Touchdown limits of every landing on the backup. */
static void check_landing(const landing_t *l)
{
    UT_ASSERT(l->down && !l->crashed);
    UT_ASSERT(l->sink < 1.5);           /* m/s; the model breaks the skids at 3.5 */
    UT_ASSERT(l->gs < 1.5);             /* m/s over the ground */
    UT_ASSERT(fabs(l->roll) < 6.0 && fabs(l->pitch) < 6.0);
    UT_ASSERT(l->max_att < 20.0);
    /* rotor speed: governed by the lanes, or by the fuel metering units' own governors without them */
    UT_ASSERT(l->nr_min > 94.0 && l->nr_max < 110.0);
    UT_ASSERT(l->nr_end < 95.0); /* the engine switches shut the fuel off, with or without the lanes */
}

/* ---- Cases ------------------------------------------------------------------------------------ */

/* @verifies HLR-BCU-002 HLR-BCU-003 HLR-BCU-004 HLR-BCU-005 HLR-BCU-006 HLR-BCU-007 HLR-BCU-009 HLR-BCU-010 HLR-BCU-012 */
static void s_halt_hover(void)
{
    engage_t e;
    landing_t l;
    boot(FP_HOVER);
    UT_ASSERT(W.bcu.bcu.armed && !bcu_host_engaged(&W) && engaged_lanes() == 3);
    UT_ASSERT(!W.annunc.master_warning);
    cmd("fault common halt");
    engage_watch(&e, 2.0);
    say_engage("all three lanes halt in the hover", &e);
    /* the unit engages by itself and every channel of every actuator follows it */
    UT_ASSERT(e.t_engage > 0.0 && e.t_engage < 0.100);
    UT_ASSERT(e.w.undriven_s < 0.060);
    UT_ASSERT(!W.bcu.bcu.by_pilot && bcu_fault_active(&W.bcu.bcu, BCU_FLT_ENGAGE_AUTO));
    UT_ASSERT(engaged_lanes() == 0);
    /* no step, and two seconds with the inceptors untouched */
    UT_ASSERT(e.step < 0.02);
    UT_ASSERT(e.w.max_att < 1.0 && e.w.max_alt < 0.3 && e.w.max_psi < 2.0 && e.w.max_rate < 3.0);
    /* no lane is alive: the unit itself lights MASTER WARNING and calls BACKUP FCS */
    UT_ASSERT(W.annunc.master_warning && W.annunc.aural == (uint8_t)(CAS_BACKUP_FCS + 1u));
    world_button(&W, HAL_BTN_MW_ACK);
    fly(0.2, NULL);
    UT_ASSERT(!W.annunc.master_warning && W.annunc.aural == 0u);
    /* the pilot lands */
    pilot_take();
    fly(5.0, NULL);
    land(&l, 120.0);
    say_landing("landing from the hover", &l);
    check_landing(&l);
    UT_ASSERT(!W.fmu_reversion); /* no lane: each engine control unit governed the rotor alone */
    /* latched: still engaged on the ground, no fault of the unit */
    UT_ASSERT(bcu_host_engaged(&W) && (W.bcu.io.dout & BCU_DOUT_FAULT) == 0u);
}

/* @verifies HLR-BCU-008 HLR-BCU-009 HLR-BCU-010 HLR-FCS-279 HLR-HAL-082 LLR-FCS-ACT-811 LLR-FCS-ENG-811
   LLR-FCS-HLT-811 LLR-FCS-CAS-811 LLR-FCS-CAS-812 LLR-FCS-OUT-811 */
static void s_freeze_cruise(void)
{
    engage_t e;
    landing_t l;
    watch_t wt;
    seen_t ref;
    int i;
    boot(FP_CRUISE);
    ref = look();
    watch_reset(&wt);
    cmd("fault common freeze");
    /* the three lanes agree on the frozen command: none is voted out, the unit does not engage */
    fly(3.0, &wt);
    UT_ASSERT(engaged_lanes() == 3 && !bcu_host_engaged(&W) && backup_channels() == 0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT(!has_cas(i, CAS_BACKUP_FCS) && !has_cas(i, CAS_BACKUP_FAIL));
    }
    if (!ut_listing()) {
        printf("    frozen command in the cruise, 3 s without control: %.2f deg attitude, %.2f deg heading, %.2f m height\n",
               wt.max_att, wt.max_psi, wt.max_alt);
    }
    /* the pilot lifts the guard and selects the backup */
    cmd("bcu sw on");
    engage_watch(&e, 2.0);
    say_engage("guarded switch in the cruise", &e);
    UT_ASSERT(e.t_engage > 0.0 && e.t_engage < 0.050);
    UT_ASSERT(e.w.undriven_s < 0.010);
    UT_ASSERT(W.bcu.bcu.by_pilot && bcu_fault_active(&W.bcu.bcu, BCU_FLT_ENGAGE_PILOT));
    UT_ASSERT(e.step < 0.02);
    UT_ASSERT(e.w.max_att < 2.0 && e.w.max_alt < 1.0 && e.w.max_rate < 5.0);
    /* the lanes are alive: they stand down and tell the crew, with nothing else */
    UT_ASSERT(engaged_lanes() == 0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT(fault_on(i, FLT_BACKUP_ACTIVE) && has_cas(i, CAS_BACKUP_FCS));
        UT_ASSERT(!fault_on(i, FLT_BACKUP_UNAVAIL) && !has_cas(i, CAS_BACKUP_FAIL));
        UT_ASSERT(tlm(i)->fcs.backup != 0u && !tlm(i)->fcs.engaged);
    }
    UT_ASSERT(W.annunc.master_warning);
    /* the pilot takes the aircraft back to where it was, then lands */
    pilot_take();
    P.vx_cmd = ref.vx;
    P.psi_cmd = ref.psi;
    fly(10.0, NULL);
    land(&l, 400.0);
    say_landing("landing from the cruise", &l);
    check_landing(&l);
    UT_ASSERT(bcu_host_engaged(&W));
}

/* @verifies HLR-BCU-007 HLR-BCU-010 HLR-BCU-004 */
static void s_halt_approach(void)
{
    engage_t e;
    landing_t l;
    boot(FP_APPROACH);
    if (!ut_listing()) {
        printf("    approach: %.1f m/s over the ground, %.1f m/s down at %.0f m\n", look().vx, -look().vs, world_agl(&W));
    }
    cmd("fault common halt");
    engage_watch(&e, 2.0);
    say_engage("all three lanes halt on the approach", &e);
    UT_ASSERT(e.t_engage > 0.0 && e.t_engage < 0.100);
    UT_ASSERT(e.w.undriven_s < 0.060);
    UT_ASSERT(e.step < 0.03); /* in a descent begun 8 s before, the trim is still following */
    UT_ASSERT(e.w.max_att < 2.0 && e.w.max_rate < 5.0);
    pilot_take();
    P.vs_cmd = look().vs;
    land(&l, 300.0);
    say_landing("landing from the approach", &l);
    check_landing(&l);
}

/* @verifies HLR-BCU-008 HLR-BCU-010 */
static void s_runaway_cruise(void)
{
    static const double react[] = { 1.0, 1.5, 2.0, 2.5, 3.0 };
    unsigned k;
    for (k = 0; k < sizeof(react) / sizeof(react[0]); k++) {
        engage_t e;
        watch_t wt;
        seen_t ref;
        double h0;
        boot(FP_CRUISE);
        /* the aircraft without lane monitors: the reference of the options note; what the monitors
           make of this runaway is in "monitors: common runaway ..." */
        cmd("fault mon all halt");
        ref = look();
        h0 = heli_height(&W.heli);
        watch_reset(&wt);
        cmd("fault common ramp");
        fly(react[k], &wt);
        UT_ASSERT(engaged_lanes() == 3 && !bcu_host_engaged(&W));
        cmd("bcu sw on");
        pilot_take();
        P.vx_cmd = ref.vx;
        P.psi_cmd = ref.psi;
        P.theta_ref = ref.theta;
        P.phi_ref = ref.phi;
        engage_watch(&e, 15.0);
        e.w.max_att = fmax(e.w.max_att, 0.0);
        if (!ut_listing()) {
            printf("    runaway of the forward servo command at 0.05/s in the cruise, backup selected after %.1f s: pitch %.1f deg and "
                   "%.1f deg/s at the switch; then up to %.1f deg from the attitude at the switch, height within %.0f m; after 15 s pitch %.1f "
                   "roll %.1f deg, %.1f m/s%s\n",
                   react[k], wt.max_att, wt.max_rate, e.w.max_att, fmax(e.w.max_alt, fabs(heli_height(&W.heli) - h0)), W.heli.theta * R2D, W.heli.phi * R2D,
                   look().vx, e.w.crashed ? "; CRASHED" : "");
        }
        UT_ASSERT(e.t_engage > 0.0 && e.t_engage < 0.050);
        if (react[k] <= 2.0) {
            UT_ASSERT(!e.w.crashed);
            /* recovered: back within 3 deg of the cruise attitude and 3 m/s of the speed */
            UT_ASSERT(fabs(W.heli.theta - ref.theta) * R2D < 3.0 && fabs(W.heli.phi - ref.phi) * R2D < 3.0);
            UT_ASSERT(fabs(look().vx - ref.vx) < 3.0);
        }
    }
}

/* @verifies HLR-BCU-007 HLR-BCU-008 HLR-BCU-010 */
static void s_transients(void)
{
    int ph;
    for (ph = 0; ph < (int)FP_N; ph++) {
        engage_t e;
        char what[96];
        boot((phase_t)ph);
        cmd("fault common halt");
        engage_watch(&e, 2.0);
        snprintf(what, sizeof(what), "%s, lanes halt", k_phase[ph]);
        say_engage(what, &e);
        UT_ASSERT(e.t_engage > 0.0 && e.t_engage < 0.100 && e.w.undriven_s < 0.060);
        UT_ASSERT(e.step < ((ph == (int)FP_APPROACH) ? 0.03 : 0.02) && e.w.max_att < 2.0 && e.w.max_rate < 5.0 && !e.w.crashed);

        boot((phase_t)ph);
        cmd("fault common freeze");
        fly(1.0, NULL);
        cmd("bcu sw on");
        engage_watch(&e, 2.0);
        snprintf(what, sizeof(what), "%s, frozen command, switch after 1 s", k_phase[ph]);
        say_engage(what, &e);
        UT_ASSERT(e.t_engage > 0.0 && e.t_engage < 0.050 && e.w.undriven_s < 0.010);
        UT_ASSERT(e.step < ((ph == (int)FP_APPROACH) ? 0.03 : 0.02) && e.w.max_att < 2.0 && e.w.max_rate < 5.0 && !e.w.crashed);
    }
}

/* @verifies HLR-BCU-007 HLR-FCS-279 LLR-FCS-ENG-811 */
static void s_no_lane(void)
{
    engage_t e;
    int i;
    boot(FP_HOVER);
    cmd("fault lane A halt");
    fly(2.0, NULL);
    UT_ASSERT(engaged_lanes() == 2 && !bcu_host_engaged(&W));
    /* the two lanes left send different wrong commands: each finds itself wrong and lets go */
    cmd("fault lane B hardover");
    cmd("fault lane C hardover");
    engage_watch(&e, 3.0);
    say_engage("one lane halted, the other two disconnect", &e);
    UT_ASSERT(e.t_engage > 0.0 && engaged_lanes() == 0 && !e.w.crashed);
    UT_ASSERT(!W.bcu.bcu.by_pilot);
    /* the lanes that are alive tell the crew */
    for (i = 1; i < (int)HAL_LANES; i++) {
        UT_ASSERT(fault_on(i, FLT_BACKUP_ACTIVE) && has_cas(i, CAS_BACKUP_FCS));
    }
    pilot_take();
    fly(20.0, &e.w);
    UT_ASSERT(!e.w.crashed && bcu_host_engaged(&W));
    if (!ut_listing()) {
        printf("    then 20 s of hover on the backup: height %.1f m, attitude %.1f %.1f deg\n", heli_height(&W.heli),
               W.heli.phi * R2D, W.heli.theta * R2D);
    }
}

/* @verifies HLR-FCS-280 HLR-BCU-003 HLR-BCU-012 LLR-FCS-HLT-811 LLR-FCS-CAS-812 */
static void s_unit_failures(void)
{
    watch_t wt;
    landing_t l;
    int i;
    boot(FP_HOVER);
    watch_reset(&wt);
    /* a unit that claims the actuators with every servo hard over: no channel follows it */
    cmd("fault bcu erroneous");
    fly(3.0, &wt);
    UT_ASSERT(backup_channels() == 0 && engaged_lanes() == 3);
    UT_ASSERT(wt.max_att < 1.0 && wt.max_alt < 0.2 && wt.max_act < 0.01);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT(fault_on(i, FLT_BACKUP_UNAVAIL) && has_cas(i, CAS_BACKUP_FAIL) && !has_cas(i, CAS_BACKUP_FCS));
    }
    if (!ut_listing()) {
        printf("    unit sends engaged hard-over frames for 3 s: %d channels follow it, attitude %.2f deg, height %.2f m, ram %.4f\n",
               backup_channels(), wt.max_att, wt.max_alt, wt.max_act);
    }
    cmd("fault bcu none");
    fly(2.0, NULL);
    for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT(!has_cas(i, CAS_BACKUP_FAIL));
    /* the unit halted: BACKUP FCS FAIL after 1 s */
    cmd("fault bcu halt");
    fly(0.9, NULL);
    UT_ASSERT(!has_cas(0, CAS_BACKUP_FAIL));
    fly(0.6, NULL);
    for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT(has_cas(i, CAS_BACKUP_FAIL));
    cmd("fault bcu none");
    fly(2.5, NULL);
    for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT(!has_cas(i, CAS_BACKUP_FAIL));
    UT_ASSERT(W.bcu.bcu.armed); /* restarted by its watchdog and armed again */
    /* its inceptor converter stops: it reports itself degraded */
    cmd("fault bcu incept");
    fly(1.5, NULL);
    UT_ASSERT(bcu_fault_active(&W.bcu.bcu, BCU_FLT_INCEPT_STALE) && has_cas(1, CAS_BACKUP_FAIL));
    cmd("fault bcu none");
    fly(2.0, NULL);
    /* its gyros fail: degraded, and still the only way to fly when the lanes halt */
    cmd("fault bcu gyro");
    fly(1.5, NULL);
    UT_ASSERT(bcu_fault_active(&W.bcu.bcu, BCU_FLT_GYRO_STATUS) && has_cas(2, CAS_BACKUP_FAIL));
    cmd("fault common halt");
    fly(0.5, NULL);
    UT_ASSERT(bcu_host_engaged(&W) && backup_channels() == HELI_ACTS * ACT_CH);
    pilot_take();
    fly(5.0, NULL);
    land(&l, 120.0);
    say_landing("landing from the hover without rate damping (backup gyros failed)", &l);
    UT_ASSERT(l.down && !l.crashed);
}

/* @verifies HLR-BCU-008 HLR-BCU-009 HLR-FCS-279 LLR-FCS-ENG-811 */
static void s_switch_and_reset(void)
{
    engage_t e;
    landing_t l;
    double t;
    int i;
    boot(FP_HOVER);
    /* healthy lanes, the pilot selects the backup */
    cmd("bcu sw on");
    engage_watch(&e, 2.0);
    say_engage("guarded switch in the hover, lanes healthy", &e);
    UT_ASSERT(e.t_engage > 0.0 && e.t_engage < 0.050 && e.step < 0.02);
    UT_ASSERT(e.w.max_att < 1.0 && e.w.max_alt < 0.3);
    UT_ASSERT(engaged_lanes() == 0 && has_cas(0, CAS_BACKUP_FCS));
    /* in the air nothing gives the aircraft back to the lanes */
    cmd("bcu sw off");
    cmd("bcu reset");
    fly(2.0, NULL);
    UT_ASSERT(bcu_host_engaged(&W) && backup_channels() == HELI_ACTS * ACT_CH && engaged_lanes() == 0);
    pilot_take();
    land(&l, 120.0);
    say_landing("landing from the hover, lanes alive", &l);
    check_landing(&l);
    /* on the ground: not with the switch closed */
    cmd("bcu sw on");
    cmd("bcu reset");
    fly(2.0, NULL);
    UT_ASSERT(bcu_host_engaged(&W));
    /* switch open and reset held: the unit stands by, the channels go back to their lanes */
    cmd("bcu sw off");
    cmd("bcu reset");
    t = now();
    while (now() - t < 10.0 && (bcu_host_engaged(&W) || engaged_lanes() < 3)) step(NULL);
    if (!ut_listing()) {
        printf("    reset on the ground: unit in standby and three lanes engaged again after %.2f s\n", now() - t);
    }
    UT_ASSERT(!bcu_host_engaged(&W) && backup_channels() == 0 && engaged_lanes() == 3);
    fly(3.0, NULL);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT(!fault_on(i, FLT_BACKUP_ACTIVE) && !has_cas(i, CAS_BACKUP_FCS) && !has_cas(i, CAS_BACKUP_FAIL));
    }
    UT_ASSERT(!W.heli.crashed && W.heli.wow);
}

/* @verifies HLR-FCS-280 HLR-BCU-001 */
static void s_power(void)
{
    watch_t wt;
    engage_t e;
    /* an interrupt of the essential bus shorter than the hold-up: the unit does not notice */
    boot(FP_HOVER);
    cmd("fault elec interrupt ess 100");
    fly(1.0, NULL);
    UT_ASSERT(W.bcu.powered && W.bcu.bcu.armed && W.bcu.bcu.frame > 3000u);
    /* a longer one: it restarts, and is armed again after 1 s */
    cmd("fault elec interrupt ess 1000");
    fly(0.5, NULL);
    UT_ASSERT(!W.bcu.powered);
    fly(1.0, NULL);
    UT_ASSERT(W.bcu.powered && !W.bcu.bcu.armed);
    fly(1.5, NULL);
    UT_ASSERT(W.bcu.bcu.armed && !bcu_host_engaged(&W));
    /* the battery bus shorted: every bus dips for 59 ms and no power stage drives its coil
       meanwhile. That is not the loss of the lanes: the unit does not engage */
    boot(FP_HOVER);
    watch_reset(&wt);
    cmd("fault elec bus batt short");
    fly(3.0, &wt);
    UT_ASSERT(wt.undriven_s > 0.040 && wt.undriven_s < 0.080);
    UT_ASSERT(!bcu_host_engaged(&W) && W.bcu.bcu.armed && backup_channels() == 0 && engaged_lanes() == 3);
    if (!ut_listing()) {
        printf("    battery bus short: no power stage engaged for %.0f ms, the backup does not engage\n", wt.undriven_s * 1000.0);
    }
    /* the essential bus shorted: lane C and the unit are lost together, lanes A and B say so */
    boot(FP_HOVER);
    watch_reset(&wt);
    cmd("fault elec bus ess short");
    fly(3.0, &wt);
    UT_ASSERT(!W.bcu.powered && engaged_lanes() == 2 && !wt.crashed);
    UT_ASSERT(has_cas(0, CAS_BACKUP_FAIL) && has_cas(1, CAS_BACKUP_FAIL) && !has_cas(0, CAS_BACKUP_FCS));
    /* both main buses lost: lane C and the unit stay on the battery; then lane C halts too */
    boot(FP_HOVER);
    cmd("fault elec bus 1 short");
    cmd("fault elec bus 2 short");
    fly(3.0, NULL);
    UT_ASSERT(W.bcu.powered && W.bcu.bcu.armed && engaged_lanes() == 1 && !bcu_host_engaged(&W));
    cmd("fault lane C halt");
    engage_watch(&e, 2.0);
    say_engage("both main buses lost, then lane C halts", &e);
    UT_ASSERT(e.t_engage > 0.0 && e.t_engage < 0.100 && !e.w.crashed);
    UT_ASSERT(backup_channels() == HELI_ACTS); /* the channels of lanes A and B have no power */
    UT_ASSERT(e.w.max_att < 2.0);
}

/** Seconds until roll or pitch has moved by lim degrees with the inceptors untouched (limit s). */
static double hands_off(double lim, double limit_s)
{
    double r0 = W.heli.phi * R2D, p0 = W.heli.theta * R2D, t0 = now();
    while (now() - t0 < limit_s && !W.heli.crashed) {
        step(NULL);
        if (fabs(W.heli.phi * R2D - r0) > lim || fabs(W.heli.theta * R2D - p0) > lim) break;
    }
    return now() - t0;
}

/* @verifies HLR-BCU-004 */
static void s_how_it_flies(void)
{
    landing_t l;
    double t_h, t_c, t_p;
    /* inceptors untouched after the engagement: how long before the attitude has gone 10 deg */
    boot(FP_HOVER);
    cmd("fault common halt");
    fly(1.0, NULL);
    t_h = hands_off(10.0, 60.0);
    boot(FP_CRUISE);
    cmd("fault common halt");
    fly(1.0, NULL);
    t_c = hands_off(10.0, 60.0);
    /* the same on the primary system, for comparison: it holds */
    boot(FP_HOVER);
    t_p = hands_off(10.0, 20.0);
    if (!ut_listing()) {
        printf("    inceptors untouched: 10 deg of attitude after %.0f s in the hover and %.0f s in the cruise on the backup "
               "(60: not reached in 60 s; primary system: %s)\n", t_h, t_c, (t_p >= 20.0) ? "holds" : "moved");
    }
    UT_ASSERT(t_p >= 20.0);
    UT_ASSERT(t_h > 10.0 && t_c > 10.0); /* time to take the inceptors after the warning */
    /* rough air: 8 m/s of wind with turbulence 0.5, the pilot of the other cases */
    boot(FP_HOVER);
    cmd("env wind 250 8 0.5");
    fly(10.0, NULL);
    cmd("fault common halt");
    fly(2.0, NULL);
    pilot_take();
    fly(5.0, NULL);
    land(&l, 150.0);
    say_landing("landing from the hover in 8 m/s of wind with turbulence 0.5", &l);
    UT_ASSERT(l.down && !l.crashed && l.sink < 2.0 && l.gs < 2.0);
}

/* @verifies HLR-BCU-004 */
static void s_slower_pilot(void)
{
    static const double delays[] = { 0.40, 0.60, 0.80 };
    landing_t l;
    unsigned k;
    /* a slower pilot: the landing from the hover with his delay raised from 0.25 s */
    for (k = 0; k < sizeof(delays) / sizeof(delays[0]); k++) {
        boot(FP_HOVER);
        g_pilot_delay = delays[k];
        cmd("fault common halt");
        fly(2.0, NULL);
        pilot_take();
        fly(5.0, NULL);
        land(&l, 120.0);
        if (!ut_listing()) {
            printf("    pilot delay %.2f s: ", delays[k]);
        }
        say_landing("landing from the hover", &l);
        if (delays[k] <= 0.60) check_landing(&l);
    }
}

/* ---- Review R1: the unit restarts, its self-test, its link, the hand-back ------------------- */

/** What a restart of the unit by its watchdog showed. */
typedef struct {
    double t_back;  /**< From the failure to the unit engaged again and every actuator following it, s (< 0: never). */
    double step;    /**< Largest |command of the unit - ram position| in the frame it engaged again, half strokes. */
    double drift;   /**< Largest movement of a ram from the failure to that frame, half strokes. */
    watch_t w;      /**< The aircraft over the watch. */
} restart_t;

/**
 * Inject a failure of the unit and watch for s seconds. With rate (lever, stick forward, stick
 * right, pedal: travel per second) the inceptors are moving all the while: a manoeuvre in progress.
 */
static void restart_watch(restart_t *r, const char *fault, double s, const double rate[4])
{
    double act0[HELI_ACTS], t0;
    uint32_t n0 = W.bcu.n_restarts;
    bool back = false;
    int a;
    memset(r, 0, sizeof(*r));
    r->t_back = -1.0;
    if (rate != NULL) {
        double t = now();
        while (now() - t < 0.3) { /* the rams are already moving when the unit stops */
            W.ck.coll += rate[0] * DT;
            W.ck.lon += rate[1] * DT;
            W.ck.lat += rate[2] * DT;
            W.ck.ped += rate[3] * DT;
            step(NULL);
        }
    }
    for (a = 0; a < HELI_ACTS; a++) act0[a] = W.heli.act[a];
    watch_reset(&r->w);
    cmd(fault);
    t0 = now();
    while (now() - t0 < s) {
        if (rate != NULL && now() - t0 < 0.4) {
            W.ck.coll += rate[0] * DT;
            W.ck.lon += rate[1] * DT;
            W.ck.lat += rate[2] * DT;
            W.ck.ped += rate[3] * DT;
        }
        step(&r->w);
        if (!back) {
            for (a = 0; a < HELI_ACTS; a++) r->drift = fmax(r->drift, fabs(W.heli.act[a] - act0[a]));
            if (W.bcu.n_restarts > n0 && W.bcu.restart_left == 0u && W.bcu.bcu.state == (uint8_t)BCU_ST_ENGAGED) {
                back = true;
                for (a = 0; a < HELI_ACTS; a++) {
                    r->step = fmax(r->step, fabs((double)W.bcu.bcu.servo[a] / (double)BCU_Q15_ONE - W.heli.act[a]));
                }
            }
        }
        if (r->t_back < 0.0 && back && bcu_host_engaged(&W) && backup_has_actuators()) r->t_back = now() - t0;
    }
}

static void say_restart(const char *what, const restart_t *r)
{
    if (!ut_listing()) {
        printf("    %s: backup has the actuators again after %.0f ms, actuators not driven for %.0f ms, rams drifted %.4f, "
               "command step %.4f; then %.2f deg attitude, %.2f deg heading, %.2f m height, %.1f deg/s\n",
               what, r->t_back * 1000.0, r->w.undriven_s * 1000.0, r->drift, r->step, r->w.max_att, r->w.max_psi, r->w.max_alt,
               r->w.max_rate);
    }
}

/* Review findings R1-001 and R1-002 with the lanes, the unit, the MCE and the helicopter together. */
/* @verifies HLR-BCU-016 HLR-BCU-010 HLR-BCU-018 LLR-BCU-ENG-007 LLR-BCU-ENG-011 LLR-BCU-LAW-005 LLR-BCU-LNK-012 */
static void s_restart_engaged(void)
{
    static const phase_t phases[2] = { FP_HOVER, FP_CRUISE };
    landing_t l;
    restart_t r;
    char what[96];
    int p, by_switch;
    for (p = 0; p < 2; p++) {
        for (by_switch = 0; by_switch < 2; by_switch++) {
            boot(phases[p]);
            cmd(by_switch ? "bcu sw on" : "fault common halt");
            fly(3.0, NULL);
            UT_ASSERT(bcu_host_engaged(&W) && backup_channels() == HELI_ACTS * ACT_CH);
            UT_ASSERT((W.bcu.bcu.by_pilot ? 1 : 0) == by_switch);
            /* its processor stops once: its watchdog restarts it. Every channel waits, latched */
            restart_watch(&r, "fault bcu upset", 3.0, NULL);
            snprintf(what, sizeof(what), "unit restarts in the %s, engaged %s", k_phase[phases[p]],
                     by_switch ? "by the switch (still closed)" : "by itself");
            say_restart(what, &r);
            UT_EQ(W.bcu.n_restarts, 1u);
            /* taken back: 15 ms for the watchdog, 100 ms of reset, then 20 ms either way */
            UT_ASSERT(r.t_back > 0.0 && r.t_back < 0.160);
            UT_ASSERT(r.w.undriven_s < 0.130);
            UT_ASSERT(W.bcu.bcu.resumed && bcu_fault_active(&W.bcu.bcu, BCU_FLT_ENGAGE_RESUME));
            UT_ASSERT((W.bcu.bcu.by_pilot ? 1 : 0) == by_switch);
            UT_ASSERT(bcu_fault_active(&W.bcu.bcu, BCU_FLT_RESTART) && (W.bcu.io.dout & BCU_DOUT_FAULT) == 0u);
            UT_EQ(backup_channels(), HELI_ACTS * ACT_CH);
            /* its first commands are the rams where they are: no step (HLR-BCU-010) */
            UT_ASSERT(r.step < 0.02);
            UT_ASSERT(!r.w.crashed && r.w.max_att < 5.0 && r.w.max_rate < 15.0);
            UT_ASSERT(W.annunc.master_warning); /* the warning is given again after the restart */
        }
    }
    /* and the aircraft is landed afterwards (the cruise, by the switch) */
    pilot_take();
    fly(5.0, NULL);
    land(&l, 150.0);
    say_landing("landing from the cruise after a restart of the engaged unit", &l);
    check_landing(&l);
}

/* The same with the rams moving, and a unit that restarts while it stands by. */
/* @verifies HLR-BCU-016 HLR-BCU-010 LLR-BCU-ENG-011 LLR-BCU-LAW-005 LLR-BCU-INI-001 */
static void s_restart_moving(void)
{
    static const double pull[4] = { 0.15, -0.20, 0.25, 0.20 }; /* lever up, stick aft and right, right pedal */
    static const phase_t phases[2] = { FP_HOVER, FP_CRUISE };
    restart_t r, base;
    engage_t e;
    char what[96];
    int p;
    for (p = 0; p < 2; p++) {
        /* the manoeuvre without a restart first: what the inceptors alone do in the 3 s */
        boot(phases[p]);
        cmd("bcu sw on");
        fly(3.0, NULL);
        UT_ASSERT(bcu_host_engaged(&W));
        restart_watch(&base, "bcu sw on", 3.0, pull);
        boot(phases[p]);
        cmd("bcu sw on");
        fly(3.0, NULL);
        restart_watch(&r, "fault bcu upset", 3.0, pull);
        snprintf(what, sizeof(what), "unit restarts in the %s in a manoeuvre (inceptors moving)", k_phase[phases[p]]);
        say_restart(what, &r);
        if (!ut_listing()) {
            printf("    the same manoeuvre without a restart: %.2f deg attitude, %.2f deg heading, %.2f m height, %.1f deg/s\n",
                   base.w.max_att, base.w.max_psi, base.w.max_alt, base.w.max_rate);
        }
        UT_ASSERT(r.t_back > 0.0 && r.t_back < 0.160 && r.step < 0.02 && !r.w.crashed);
        UT_EQ(backup_channels(), HELI_ACTS * ACT_CH);
        /* what the pilot moved the inceptors while the unit was away (135 ms of the 700 ms) is not
           flown: the unit takes the rams where they are. The manoeuvre comes out smaller, not larger */
        UT_ASSERT(r.w.max_att < base.w.max_att + 1.0 && r.w.max_att > base.w.max_att - 10.0);
    }
    /* a unit that restarts while it stands by, the lanes flying; 1.5 s later the lanes halt. Its
       trims were set in its first frame, so it engages without a step (before: they had followed
       for 1.4 s of their 2.56 s, and the controls stepped by the rest) */
    for (p = 0; p < 2; p++) {
        boot(phases[p]);
        cmd("fault bcu upset");
        fly(1.5, NULL);
        UT_ASSERT(W.bcu.n_restarts == 1u && W.bcu.bcu.armed && !bcu_host_engaged(&W) && engaged_lanes() == 3);
        UT_ASSERT(!has_cas(0, CAS_BACKUP_FAIL)); /* back within the second: the crew is not told */
        cmd("fault common halt");
        engage_watch(&e, 2.0);
        snprintf(what, sizeof(what), "lanes halt in the %s 1.5 s after the unit restarted in standby", k_phase[phases[p]]);
        say_engage(what, &e);
        UT_ASSERT(e.t_engage > 0.0 && e.t_engage < 0.100 && e.step < 0.02 && !e.w.crashed);
        UT_ASSERT(e.w.max_att < 2.0);
    }
}

/* Review finding R1-012: the self-test, and the restarts it may cause, bounded. */
/* @verifies HLR-BCU-018 LLR-BCU-BIT-001 LLR-BCU-BIT-002 LLR-BCU-BIT-003 LLR-BCU-OUT-003 HLR-FCS-280 */
static void s_selftest_restarts(void)
{
    restart_t r;
    double t;
    uint8_t tx;
    int i;
    /* standing by, one wrong answer: the unit stops itself, is restarted once, passes, stands by */
    boot(FP_HOVER);
    cmd("fault bcu arith1");
    fly(1.5, NULL);
    UT_ASSERT(W.bcu.n_restarts == 1u && !W.bcu.locked && W.bcu.bcu.armed && !W.bcu.bcu.halted);
    UT_ASSERT(bcu_fault_active(&W.bcu.bcu, BCU_FLT_RESTART) && (W.bcu.io.dout & BCU_DOUT_FAULT) == 0u);
    fly(1.0, NULL);
    for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT(!has_cas(i, CAS_BACKUP_FAIL) && !has_cas(i, CAS_BACKUP_DEGR));
    /* a second one, any time later: no second restart. It stays stopped with its fault output
       set, and the crew is told */
    cmd("fault bcu arith1");
    fly(3.0, NULL);
    UT_ASSERT(W.bcu.n_restarts == 1u && W.bcu.locked && (W.bcu.io.dout & BCU_DOUT_FAULT) != 0u);
    UT_ASSERT(strcmp(bcu_host_state(&W), "HALTED") == 0 && engaged_lanes() == 3 && !bcu_host_engaged(&W));
    for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT(has_cas(i, CAS_BACKUP_FAIL));
    /* standing by, a hard fault: one restart, the test fails again before a frame is sent, stopped.
       No loop: one restart however long */
    boot(FP_HOVER);
    cmd("fault bcu arith");
    t = now();
    while (now() - t < 2.0 && !W.bcu.locked) step(NULL);
    if (!ut_listing()) printf("    hard arithmetic fault in standby: stopped for good after %.0f ms and %u restart\n", (now() - t) * 1000.0, (unsigned)W.bcu.n_restarts);
    UT_ASSERT(W.bcu.locked && W.bcu.n_restarts == 1u && now() - t < 0.200);
    fly(10.0, NULL);
    UT_ASSERT(W.bcu.n_restarts == 1u && W.bcu.io.tx_count == W.bcu.tx_seen && engaged_lanes() == 3 && backup_channels() == 0);
    for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT(has_cas(i, CAS_BACKUP_FAIL));
    /* the frame clock 25 % slow: reported, the crew is told, the unit keeps running */
    boot(FP_HOVER);
    cmd("fault bcu clock");
    fly(1.5, NULL);
    UT_ASSERT(bcu_fault_active(&W.bcu.bcu, BCU_FLT_CLOCK) && !W.bcu.bcu.halted && W.bcu.n_restarts == 0u);
    for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT(has_cas(i, CAS_BACKUP_FAIL));
    cmd("fault bcu none");
    fly(2.0, NULL);
    UT_ASSERT(!bcu_fault_active(&W.bcu.bcu, BCU_FLT_CLOCK) && !has_cas(0, CAS_BACKUP_FAIL));
    /* engaged (three lanes halted), one wrong answer: stopped, restarted, the test passes, and the
       actuators are taken back as after any restart */
    boot(FP_HOVER);
    cmd("fault common halt");
    fly(3.0, NULL);
    UT_ASSERT(bcu_host_engaged(&W));
    restart_watch(&r, "fault bcu arith1", 3.0, NULL);
    say_restart("wrong answer of the self-test in the hover, engaged", &r);
    UT_ASSERT(W.bcu.n_restarts == 1u && r.t_back > 0.0 && r.t_back < 0.160 && r.step < 0.02 && !r.w.crashed);
    UT_EQ(W.bcu.io.wdg_budget, BCU_RESTARTS_ENGAGED);
    /* engaged, a hard fault: three restarts, each fails its test before a frame is sent; then
       stopped. Every channel stays latched in backup mode and stands by: nothing drives the
       actuators. This is the end of the redundancy, and it ends */
    boot(FP_HOVER);
    cmd("fault common halt");
    fly(3.0, NULL);
    UT_ASSERT(bcu_host_engaged(&W));
    tx = W.bcu.io.tx_count;
    cmd("fault bcu arith");
    t = now();
    while (now() - t < 2.0 && !W.bcu.locked) step(NULL);
    if (!ut_listing()) printf("    hard arithmetic fault, engaged: stopped for good after %.0f ms and %u restarts\n", (now() - t) * 1000.0, (unsigned)W.bcu.n_restarts);
    UT_ASSERT(W.bcu.locked && now() - t < 0.450);
    UT_EQ(W.bcu.n_restarts, BCU_RESTARTS_ENGAGED);
    UT_ASSERT((uint8_t)(W.bcu.io.tx_count - tx) <= 1u); /* no frame from a unit that failed its test */
    fly(1.0, NULL);
    UT_ASSERT(!bcu_host_engaged(&W) && backup_channels() == 0 && (W.bcu.io.dout & BCU_DOUT_FAULT) != 0u);
    for (i = 0; i < HELI_ACTS; i++) UT_ASSERT(W.acts.u[i].ch[0].bk_mode && !act_driven(i));
    UT_EQ(W.bcu.io.restarts, BCU_RESTARTS_ENGAGED);
}

/** True when the lane lists the message, for the three lanes or those of the mask. */
static bool all_cas(unsigned lanes, int c)
{
    int i;
    for (i = 0; i < (int)HAL_LANES; i++) {
        if ((lanes & (1u << i)) != 0u && !has_cas(i, c)) return false;
    }
    return true;
}

static bool any_cas(int c)
{
    return has_cas(0, c) || has_cas(1, c) || has_cas(2, c);
}

/* Review finding R1-008: the backup link open towards one channel, and towards an actuator. */
/* @verifies HLR-BCU-017 HLR-FCS-280 HLR-FCS-450 LLR-BCU-LNK-014 LLR-FCS-ACT-812 LLR-FCS-HLT-811 LLR-FCS-HLT-812
   LLR-FCS-CAS-812 LLR-FCS-CAS-813 LLR-FCS-CAS-814 LLR-FCS-CAS-010 */
static void s_link_open(void)
{
    engage_t e;
    double t, t_degr = -1.0, t_fail = -1.0;
    bool both = false, gap = false;
    int i;
    /* one channel: an advisory in every lane after 1 s (each lane knows the other lanes' channels
       from their records), no master caution, and not BACKUP FCS FAIL: the backup is still able.
       The unit records which channel and stays available */
    boot(FP_HOVER);
    cmd("fault bcu link_tail_a");
    fly(0.9, NULL);
    UT_ASSERT(!any_cas(CAS_BACKUP_DEGR) && !any_cas(CAS_BACKUP_FAIL));
    fly(0.6, NULL);
    UT_ASSERT(all_cas(7u, CAS_BACKUP_DEGR) && !any_cas(CAS_BACKUP_FAIL));
    UT_ASSERT(!W.annunc.master_caution && !W.annunc.master_warning);
    for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT(fault_on(i, FLT_BACKUP_DEGRADED) && !fault_on(i, FLT_BACKUP_UNAVAIL));
    UT_ASSERT(bcu_fault_active(&W.bcu.bcu, BCU_FLT_LINK_CHAN) && !bcu_fault_active(&W.bcu.bcu, BCU_FLT_LINK_ACT));
    UT_ASSERT((W.bcu.io.dout & BCU_DOUT_FAULT) == 0u && W.bcu.bcu.armed);
    /* and it is: the lanes halt, the unit engages, the tail follows through its two other channels */
    cmd("fault common halt");
    engage_watch(&e, 2.0);
    say_engage("three lanes halt with one tail channel deaf to the backup", &e);
    UT_ASSERT(e.t_engage > 0.0 && e.t_engage < 0.100 && e.step < 0.02 && e.w.max_att < 1.0 && !e.w.crashed);
    UT_EQ(backup_channels(), HELI_ACTS * ACT_CH - 1);
    UT_ASSERT(!bcu_fault_active(&W.bcu.bcu, BCU_FLT_NO_CHANNEL));
    /* it grows: one channel, then the whole branch to the tail. One message at a time: the
       advisory until the caution, never both, never neither */
    boot(FP_HOVER);
    cmd("fault bcu link_tail_a");
    t = now();
    while (now() - t < 3.0) {
        step(NULL);
        if (t_degr < 0.0 && all_cas(7u, CAS_BACKUP_DEGR)) t_degr = now() - t;
    }
    cmd("fault bcu link_tail");
    t = now();
    while (now() - t < 3.0) {
        step(NULL);
        if (t_fail < 0.0 && all_cas(7u, CAS_BACKUP_FAIL)) t_fail = now() - t;
        for (i = 0; i < (int)HAL_LANES; i++) {
            both = both || (has_cas(i, CAS_BACKUP_DEGR) && has_cas(i, CAS_BACKUP_FAIL));
            gap = gap || (!has_cas(i, CAS_BACKUP_DEGR) && !has_cas(i, CAS_BACKUP_FAIL));
        }
    }
    if (!ut_listing()) {
        printf("    backup link open to one tail channel: BACKUP FCS DEGR after %.2f s; to the whole tail: BACKUP FCS FAIL after %.2f s\n",
               t_degr, t_fail);
    }
    UT_ASSERT(t_degr > 0.9 && t_degr < 1.5 && t_fail > 0.9 && t_fail < 1.5);
    UT_ASSERT(!both && !gap);
    UT_ASSERT(all_cas(7u, CAS_BACKUP_FAIL) && !any_cas(CAS_BACKUP_DEGR) && W.annunc.master_caution);
    for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT(fault_on(i, FLT_BACKUP_UNAVAIL) && !fault_on(i, FLT_BACKUP_DEGRADED));
    UT_ASSERT(bcu_fault_active(&W.bcu.bcu, BCU_FLT_LINK_ACT) && (W.bcu.io.dout & BCU_DOUT_FAULT) != 0u);
    UT_EQ(W.bcu.bcu.n_heard, HELI_ACTS * ACT_CH); /* every channel still answers: only the echo shows it */
    /* mended: both messages go out */
    cmd("fault bcu none");
    fly(3.0, NULL);
    UT_ASSERT(!any_cas(CAS_BACKUP_FAIL) && !any_cas(CAS_BACKUP_DEGR) && W.bcu.bcu.active == 0u);
    /* one lane lost (halted: its MCE channels stay powered, but nobody knows what they hear).
       No link failure: no message about the backup */
    boot(FP_HOVER);
    cmd("fault lane C halt");
    fly(3.0, NULL);
    UT_ASSERT(engaged_lanes() == 2 && !has_cas(0, CAS_BACKUP_FAIL) && !has_cas(0, CAS_BACKUP_DEGR) && !has_cas(1, CAS_BACKUP_DEGR));
    /* lane A's tail channel deaf: lane B's still hears, the advisory */
    cmd("fault bcu link_tail_a");
    fly(1.5, NULL);
    UT_ASSERT(all_cas(3u, CAS_BACKUP_DEGR) && !has_cas(0, CAS_BACKUP_FAIL) && !has_cas(1, CAS_BACKUP_FAIL));
    /* lane B's too: no tail channel that a lane knows of hears the unit. Lane C's does, but not
       knowing is not hearing: the caution (the unit itself, which hears lane C's channel follow,
       still records two channels and stays available) */
    W.acts.bk_open[HELI_ACTS - 1][1] = true;
    fly(1.5, NULL);
    UT_ASSERT(all_cas(3u, CAS_BACKUP_FAIL) && !has_cas(0, CAS_BACKUP_DEGR) && !has_cas(1, CAS_BACKUP_DEGR));
    UT_ASSERT(bcu_fault_active(&W.bcu.bcu, BCU_FLT_LINK_CHAN) && (W.bcu.io.dout & BCU_DOUT_FAULT) == 0u);
}

/* Review finding R1-006: one channel misses the reset frames. */
/* @verifies HLR-BCU-015 HLR-BCU-009 LLR-BCU-ENG-009 LLR-BCU-ENG-010 HLR-FCS-279 */
static void s_reset_missed(void)
{
    double t;
    world_init(&W, "");
    memset(&P, 0, sizeof(P));
    world_reset(&W, HELI_RESET_GROUND);
    fly(15.0, NULL);
    UT_ASSERT(W.heli.wow && engaged_lanes() == 3);
    cmd("bcu sw on");
    fly(1.0, NULL);
    UT_ASSERT(bcu_host_engaged(&W) && backup_channels() == HELI_ACTS * ACT_CH && engaged_lanes() == 0);
    cmd("bcu sw off");
    /* BACKUP RESET; lane A's channel of the forward actuator hears nothing while the flag is sent */
    cmd("bcu reset");
    W.acts.bk_open[0][0] = true;
    fly(0.7, NULL);
    W.acts.bk_open[0][0] = false;
    fly(1.5, NULL);
    /* that channel is left latched and stands by; its lane sees it and stays out. The read-back
       reports it, and the crew sees BACKUP FCS stay on (lane A) and BACKUP FCS FAIL come on */
    UT_ASSERT(!bcu_host_engaged(&W) && W.acts.u[0].ch[0].bk_mode && backup_channels() == 0);
    UT_ASSERT(bcu_fault_active(&W.bcu.bcu, BCU_FLT_HANDBACK) && (W.bcu.io.dout & BCU_DOUT_FAULT) != 0u);
    UT_ASSERT(engaged_lanes() == 2 && !W.lane[0].relay && has_cas(0, CAS_BACKUP_FCS) && has_cas(1, CAS_BACKUP_FAIL));
    /* BACKUP RESET again: the flag is sent again, the channel is freed, lane A engages, all clear */
    cmd("bcu reset");
    t = now();
    while (now() - t < 10.0 && (W.acts.u[0].ch[0].bk_mode || engaged_lanes() < 3)) step(NULL);
    if (!ut_listing()) printf("    second BACKUP RESET: the channel is free and three lanes are engaged after %.2f s\n", now() - t);
    UT_ASSERT(!W.acts.u[0].ch[0].bk_mode && engaged_lanes() == 3 && !bcu_host_engaged(&W));
    fly(3.0, NULL);
    UT_ASSERT(!bcu_fault_active(&W.bcu.bcu, BCU_FLT_HANDBACK) && (W.bcu.io.dout & BCU_DOUT_FAULT) == 0u);
    UT_ASSERT(!any_cas(CAS_BACKUP_FCS) && !any_cas(CAS_BACKUP_FAIL) && !any_cas(CAS_BACKUP_DEGR));
}

/* ---- Lane monitors (docs/design/lane-monitor.md) ---------------------------------------------- */

/** Time the pilot needs to see a common wrong command and act: close the BACKUP FCS switch if
    nothing has cut the lanes off yet, and fly (the reaction time of the options note), s. */
#define PILOT_SWITCH_S 1.5

static bool mon_tripped(int l)
{
    return W.mon[l].mon.tripped;
}

static int mon_trips(void)
{
    int l, n = 0;
    for (l = 0; l < (int)HAL_LANES; l++) n += mon_tripped(l) ? 1 : 0;
    return n;
}

/** What a common runaway showed. */
typedef struct {
    double t_first;  /**< To the first monitor's trip, s (< 0: none). */
    double t_all;    /**< To the third, s (< 0: not all). */
    double t_backup; /**< To the backup with every actuator, s (< 0: never). */
    double att_cut;  /**< Attitude change when the backup had the actuators, deg. */
    double att_max;  /**< Largest attitude change, deg. */
    double alt_max;  /**< Largest height change, m. */
    bool recovered;  /**< Back within 3 deg and 3 m/s of the trim after the watch. */
    bool crashed;
} runaway_t;

/**
 * Inject "fault common ramp rate" and watch for s seconds. With the monitors, the backup takes the
 * actuators by itself when they have cut the three lanes off. The pilot sees the upset and acts
 * after t_switch (PILOT_SWITCH_S) in either case: he closes the BACKUP FCS switch if nothing has
 * cut the lanes off (today's aircraft: the monitors halted), and flies back to the attitudes,
 * heading and speed of before.
 */
static void runaway(phase_t ph, double rate, bool monitors, double s, double t_switch, runaway_t *r)
{
    watch_t wt;
    seen_t ref;
    char c[48];
    double t0;
    boot(ph);
    ref = look();
    memset(r, 0, sizeof(*r));
    r->t_first = r->t_all = r->t_backup = -1.0;
    if (!monitors) cmd("fault mon all halt");
    watch_reset(&wt);
    snprintf(c, sizeof(c), "fault common ramp %.3f", rate);
    cmd(c);
    t0 = now();
    while (now() - t0 < s) {
        double t;
        step(&wt);
        t = now() - t0;
        if (r->t_first < 0.0 && mon_trips() > 0) r->t_first = t;
        if (r->t_all < 0.0 && mon_trips() == (int)HAL_LANES) r->t_all = t;
        if (r->t_backup < 0.0 && bcu_host_engaged(&W) && backup_has_actuators()) {
            r->t_backup = t;
            r->att_cut = wt.max_att;
        }
        if (t >= t_switch && !P.on) {
            if (!bcu_host_engaged(&W)) cmd("bcu sw on"); /* nothing cut the lanes off: the pilot does, as today */
            pilot_take();
            P.vx_cmd = ref.vx;
            P.vs_cmd = ref.vs;
            P.psi_cmd = ref.psi;
            P.theta_ref = ref.theta;
            P.phi_ref = ref.phi;
        }
    }
    if (r->t_backup < 0.0) r->att_cut = wt.max_att; /* lost before anything took over */
    r->att_max = wt.max_att;
    r->alt_max = wt.max_alt;
    r->crashed = wt.crashed;
    r->recovered = !wt.crashed && fabs(W.heli.theta - ref.theta) * R2D < 3.0 && fabs(W.heli.phi - ref.phi) * R2D < 3.0 &&
                   fabs(look().vx - ref.vx) < 3.0;
}

static void say_runaway(phase_t ph, double rate, bool monitors, const runaway_t *r)
{
    if (!ut_listing()) {
        printf("    %-8s ramp %+6.3f/s %s: ", k_phase[ph], rate, monitors ? "monitors" : "today   ");
        if (r->t_all > 0.0) {
            printf("monitors trip %.2f to %.2f s, backup has the actuators at %.2f s; ", r->t_first, r->t_all, r->t_backup);
        } else if (r->t_first > 0.0) {
            printf("first monitor trips at %.2f s, not all three; ", r->t_first);
        } else if (r->t_backup > 0.0) {
            printf("switch at %.1f s; ", r->t_backup);
        } else {
            printf("no trip, no switch; ");
        }
        printf("attitude change %.1f deg then, %.1f deg largest, height %.0f m; %s\n", r->att_cut, r->att_max, r->alt_max,
               r->crashed ? "CRASHED" : (r->recovered ? "recovered" : "not recovered"));
    }
}

/* @verifies HLR-MON-005 HLR-MON-008 HLR-MON-009 HLR-FCS-330 LLR-FCS-HLT-841 LLR-FCS-CAS-840 HLR-BCU-007 */
static void s_mon_runaway(void)
{
    static const double cruise[] = { 2.0, -2.0, 0.5, -0.5, 0.3, 0.2, 0.05 };
    static const double low[] = { 2.0, -2.0, 0.5, 0.05 };
    unsigned i;
    int ph, l;
    mon_watch_expect();
    /* a runaway of the three lanes' commands drives the collective itself: the engine control
       cannot hold the torque through it. With the engine control units: +20.6 % over the limit,
       0.53 s above the limit + 2 %, and the lanes log their overtorque fault; with the lanes' own
       engine control (develop): +23.5 %, 0.58 s, the same fault. Bounded a little above today's
       figures so that a regression still fails (HLR-ECU-022; FHA SFC-04: an overtorque inspection
       after such an event) */
    ecu_watch_expect(22.0, 0.6);
    for (i = 0; i < sizeof(cruise) / sizeof(cruise[0]); i++) {
        runaway_t m, t;
        runaway(FP_CRUISE, cruise[i], false, 15.0, PILOT_SWITCH_S, &t);
        say_runaway(FP_CRUISE, cruise[i], false, &t);
        runaway(FP_CRUISE, cruise[i], true, 15.0, PILOT_SWITCH_S, &m);
        say_runaway(FP_CRUISE, cruise[i], true, &m);
        /* every monitor cuts its lane off and the backup takes over by itself, before the pilot's
           switch and with less upset; the reference runaway (0.05/s) too, since the law has an
           envelope the band can follow (control-law-design.md 3.10) */
        UT_ASSERT(m.t_all > 0.0 && m.t_all < ((fabs(cruise[i]) >= 0.2) ? 0.6 : PILOT_SWITCH_S - 0.05));
        UT_ASSERT(m.t_backup > 0.0 && m.t_backup < m.t_all + 0.1);
        UT_ASSERT(m.att_cut < t.att_cut && m.att_max <= t.att_max && !m.crashed);
        for (l = 0; l < (int)HAL_LANES; l++) {
            UT_ASSERT(fault_on(l, FLT_MON_TRIP) && has_cas(l, CAS_MON_TRIP) && has_cas(l, CAS_BACKUP_FCS));
        }
    }
    for (ph = (int)FP_HOVER; ph < (int)FP_N; ph++) {
        if (ph == (int)FP_CRUISE) continue;
        for (i = 0; i < sizeof(low) / sizeof(low[0]); i++) {
            runaway_t m;
            runaway((phase_t)ph, low[i], true, 15.0, PILOT_SWITCH_S, &m);
            say_runaway((phase_t)ph, low[i], true, &m);
            UT_ASSERT(m.t_all > 0.0 && m.t_all < ((fabs(low[i]) >= 0.2) ? 0.6 : PILOT_SWITCH_S - 0.05) && !m.crashed);
        }
    }
}

/* @verifies HLR-MON-008 */
static void s_mon_slow(void)
{
    runaway_t r;
    watch_t wt;
    double t0;
    mon_watch_expect(); /* a measurement: what the monitors make of errors inside the band */
    /* a drift inside the band: the trim follows it */
    runaway(FP_CRUISE, 0.005, true, 8.0, 1e9, &r);
    say_runaway(FP_CRUISE, 0.005, true, &r);
    UT_ASSERT(r.t_first < 0.0);
    /* a frozen command common to the three lanes */
    boot(FP_CRUISE);
    watch_reset(&wt);
    cmd("fault common freeze");
    t0 = now();
    while (now() - t0 < 4.0) step(&wt);
    if (!ut_listing()) {
        printf("    cruise, frozen command of the three lanes: %d monitor(s) tripped in 4 s, attitude change %.1f deg\n", mon_trips(),
               wt.max_att);
    }
}

/* @verifies HLR-MON-010 HLR-MON-009 HLR-FCS-330 LLR-FCS-CAS-840 */
static void s_mon_reset(void)
{
    landing_t l;
    runaway_t r;
    double t;
    int i;
    mon_watch_expect();
    runaway(FP_CRUISE, 0.3, true, 15.0, PILOT_SWITCH_S, &r);
    say_runaway(FP_CRUISE, 0.3, true, &r);
    UT_ASSERT(mon_trips() == 3 && engaged_lanes() == 0 && bcu_host_engaged(&W) && !r.crashed);
    cmd("fault common none");
    /* in the air: MON RESET does nothing, the trips are latched */
    cmd("mon reset");
    fly(2.0, NULL);
    UT_ASSERT(mon_trips() == 3 && engaged_lanes() == 0);
    for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT(has_cas(i, CAS_MON_TRIP));
    land(&l, 400.0);
    say_landing("landing on the backup after the monitors cut the lanes off", &l);
    check_landing(&l);
    UT_ASSERT(mon_trips() == 3);
    /* on the ground: the backup back to standby, then MON RESET: the relays close, the lanes engage */
    cmd("bcu sw off");
    cmd("bcu reset");
    t = now();
    while (now() - t < 10.0 && bcu_host_engaged(&W)) step(NULL);
    UT_ASSERT(!bcu_host_engaged(&W) && engaged_lanes() == 0);
    cmd("mon reset");
    t = now();
    while (now() - t < 10.0 && engaged_lanes() < 3) step(NULL);
    if (!ut_listing()) {
        printf("    MON RESET on the ground: three lanes engaged again after %.2f s\n", now() - t);
    }
    UT_ASSERT(mon_trips() == 0 && engaged_lanes() == 3);
    fly(3.0, NULL);
    for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT(!fault_on(i, FLT_MON_TRIP) && !has_cas(i, CAS_MON_TRIP) && !has_cas(i, CAS_MON_FAIL));
}

/* @verifies HLR-MON-011 HLR-MON-012 HLR-MON-014 HLR-FCS-331 LLR-FCS-HLT-841 LLR-FCS-CAS-840 */
static void s_mon_failures(void)
{
    static const char *const faults[] = { "halt", "frozen", "gyro", "clock" };
    unsigned f;
    int i;
    for (f = 0; f < sizeof(faults) / sizeof(faults[0]); f++) {
        char c[48];
        double t, t_fail = -1.0;
        boot(FP_CRUISE);
        snprintf(c, sizeof(c), "fault mon B %s", faults[f]);
        cmd(c);
        t = now();
        while (now() - t < 3.0) {
            step(NULL);
            if (t_fail < 0.0 && fault_on(0, FLT_MON_FAIL)) t_fail = now() - t;
        }
        if (!ut_listing()) {
            printf("    monitor B %s: MON FAIL after %.2f s; lanes engaged %d\n", faults[f], t_fail, engaged_lanes());
        }
        /* fail passive: the lane flies on, the crew is told */
        UT_ASSERT(engaged_lanes() == 3 && !mon_tripped(1));
        UT_ASSERT(t_fail > 0.9 && t_fail < 1.5);
        for (i = 0; i < (int)HAL_LANES; i++) {
            UT_ASSERT(fault_on(i, FLT_MON_FAIL) && has_cas(i, CAS_MON_FAIL) && !has_cas(i, CAS_MON_TRIP));
        }
        /* the fault gone: MON FAIL goes, except after a failed self-test (the clock), which the
           monitor keeps until it is restarted */
        cmd("fault mon B none");
        fly(2.0, NULL);
        for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT(has_cas(i, CAS_MON_FAIL) == (strcmp(faults[f], "clock") == 0));
    }
    /* a welded relay is latent in flight; the monitor that trips finds it does not open and says so */
    boot(FP_CRUISE);
    mon_watch_expect();
    cmd("fault mon A relay");
    fly(1.0, NULL);
    UT_ASSERT(!fault_on(0, FLT_MON_FAIL) && engaged_lanes() == 3);
    cmd("fault common ramp 2");
    fly(2.5, NULL);
    if (!ut_listing()) {
        printf("    monitor A relay welded, then a hard-over: monitors tripped %d, lanes engaged %d, MON FAIL %d, backup %d\n", mon_trips(),
               engaged_lanes(), fault_on(1, FLT_MON_FAIL) ? 1 : 0, bcu_host_engaged(&W) ? 1 : 0);
    }
    UT_ASSERT(mon_tripped(0) && W.mon[0].mon.relay_fail && W.lane[0].relay && !bcu_host_engaged(&W));
    UT_ASSERT(fault_on(1, FLT_MON_FAIL) && fault_on(2, FLT_MON_FAIL));
}

/* @verifies HLR-MON-001 HLR-MON-005 HLR-MON-008 */
static void s_mon_single_lane(void)
{
    double t;
    int i;
    boot(FP_HOVER);
    mon_watch_expect(); /* lane B's own monitor may cut it off as well: either is right */
    cmd("fault lane B hardover");
    t = now();
    while (now() - t < 5.0) step(NULL);
    if (!ut_listing()) {
        printf("    lane B hard-over in the hover: lanes engaged %d, monitors tripped A %d B %d C %d\n", engaged_lanes(), mon_tripped(0),
               mon_tripped(1), mon_tripped(2));
    }
    UT_ASSERT(engaged_lanes() == 2 && W.lane[0].relay && W.lane[2].relay && !bcu_host_engaged(&W));
    UT_ASSERT(!mon_tripped(0) && !mon_tripped(2));
    for (i = 0; i < (int)HAL_LANES; i += 2) UT_ASSERT(!fault_on(i, FLT_MON_FAIL));
}

/* The three landings on the backup. With the engine control units governing: with the lanes
   silent each unit governs alone on its own lever. With both units lost as well (rev): each fuel
   metering unit on its hydromechanical reversion governor, both FUEL REV lamps and MASTER CAUTION
   lit without a lane (docs/design/engine-control-units.md sections 8 and 10). */
static void ecu_landings(bool rev)
{
    static const phase_t ph[FP_N] = { FP_HOVER, FP_CRUISE, FP_APPROACH };
    static const char *const what[2][FP_N] = {
        { "units governing: landing from the hover", "units governing: landing from the cruise",
          "units governing: landing from the approach" },
        { "reversion governors: landing from the hover", "reversion governors: landing from the cruise",
          "reversion governors: landing from the approach" } };
    int i, e;
    for (i = 0; i < FP_N; i++) {
        landing_t l;
        ecu_host_stats_t s;
        seen_t ref;
        boot(ph[i]);
        UT_ASSERT(W.ecu.authority);
        fly(2.0, NULL);
        ref = look();
        (void)ecu_host_stats_take();
        cmd("fault common halt");
        if (rev) cmd("fault ecu all both halt");
        fly(2.0, NULL);
        UT_ASSERT(bcu_host_engaged(&W));
        for (e = 0; e < (int)HAL_ENGINES; e++) {
            if (rev) {
                UT_ASSERT(W.ecu.rev[e] && W.ecu.lamp[e].fuel_rev && !W.ecu.lamp[e].hold);
            } else {
                UT_EQ(W.ecu.ch[e][0].ecu.mode, ECU_MODE_AUTONOMOUS);
                UT_ASSERT(!W.ecu.lamp[e].fuel_rev && !W.ecu.lamp[e].ecu);
            }
        }
        UT_EQ(W.annunc.master_caution, rev);
        pilot_take();
        if (ph[i] == FP_CRUISE) {
            P.vx_cmd = ref.vx;
            P.psi_cmd = ref.psi;
            fly(10.0, NULL);
        } else if (ph[i] == FP_APPROACH) {
            P.vs_cmd = look().vs;
        } else {
            fly(5.0, NULL);
        }
        land(&l, (ph[i] == FP_CRUISE) ? 400.0 : 300.0);
        say_landing(what[rev ? 1 : 0][i], &l);
        check_landing(&l);
        s = ecu_host_stats_take();
        if (rev) {
            UT_ASSERT(s.autonomous == 0u && s.reversion > 0u);
        } else {
            UT_ASSERT(s.autonomous > 0u && s.reversion == 0u && s.changeovers == 0u);
            UT_ASSERT(!W.fmu_reversion); /* the units governed the rotor, not the metering units' own governors */
        }
    }
}

/* @verifies HLR-ECU-006 */
static void s_ecu_landings(void)
{
    ecu_landings(false);
}

/* @verifies HLR-ECU-016 HLR-ECU-020 */
static void s_rev_landings(void)
{
    ecu_landings(true);
}

/* ENG n ECU while the backup control unit flies: "no lane heard" is folded into BACKUP FCS (its
   cause is already announced); a lost channel still shows.
   * @verifies HLR-FCS-404 */
static void s_ecu_backup_alerts(void)
{
    boot(FP_HOVER);
    fly(3.0, NULL);
    /* the lanes alive, the unit of engine 1 hears none of them: the caution */
    cmd("fault ecu 1 both rx");
    fly(1.6, NULL);
    UT_ASSERT(fault_on(0, FLT_ECU_NO_LANE) && has_cas(0, CAS_ENG1_ECU) && !has_cas(0, CAS_ENG2_ECU));
    /* the pilot selects the backup: BACKUP FCS is on, and this caution goes */
    cmd("bcu sw on");
    fly(4.0, NULL);
    UT_ASSERT(bcu_host_engaged(&W) && has_cas(0, CAS_BACKUP_FCS));
    UT_ASSERT(fault_on(0, FLT_ECU_NO_LANE) && !has_cas(0, CAS_ENG1_ECU));
    cmd("fault ecu 2 both rx");
    fly(3.0, NULL);
    UT_ASSERT(fault_on(0, FLT_ECU_NO_LANE) && !has_cas(0, CAS_ENG1_ECU) && !has_cas(0, CAS_ENG2_ECU));
    /* a channel lost still shows, and lights its lamp */
    cmd("fault ecu 2 A halt");
    fly(1.6, NULL);
    UT_ASSERT(fault_on(0, FLT_ECU_CHANNEL) && has_cas(0, CAS_ENG2_ECU) && !has_cas(0, CAS_ENG1_ECU));
    UT_ASSERT(W.ecu.lamp[1].ecu && !W.ecu.lamp[0].ecu);
}

void suite_backup_scenarios(void);

void suite_backup_scenarios(void)
{
    static const ut_case_t cases[] = {
        { "backup: three lanes halt in the hover, automatic engagement, landing", s_halt_hover },
        { "backup: frozen command of three lanes in the cruise, guarded switch, landing", s_freeze_cruise },
        { "backup: three lanes halt on the approach, automatic engagement, landing", s_halt_approach },
        { "backup: runaway command of three lanes in the cruise, recovery by reaction time", s_runaway_cruise },
        { "backup: engagement transients in hover, cruise and approach", s_transients },
        { "backup: no lane engaged with two lanes alive", s_no_lane },
        { "backup: failures of the unit, no take-over from healthy lanes, BACKUP FCS FAIL", s_unit_failures },
        { "backup: guarded switch with healthy lanes, landing, reset on the ground only", s_switch_and_reset },
        { "backup: power interrupts, essential bus lost, battery only", s_power },
        { "backup: how it flies: inceptors untouched, rough air", s_how_it_flies },
        { "backup: how it flies: a slower pilot", s_slower_pilot },
        { "backup: the unit restarts while engaged, by itself and by the switch, hover and cruise", s_restart_engaged },
        { "backup: the unit restarts in a manoeuvre, and in standby before the lanes halt", s_restart_moving },
        { "backup: self-test, one restart in standby and three engaged, then stopped", s_selftest_restarts },
        { "backup: link open to one channel (BACKUP FCS DEGR) and to an actuator (BACKUP FCS FAIL)", s_link_open },
        { "backup: a channel misses the reset on the ground, read-back, BACKUP RESET again", s_reset_missed },
        { "backup: landings from the hover, the cruise and the approach with the engine control units governing",
          s_ecu_landings },
        { "backup: landings with both engine control units lost, the metering units on reversion", s_rev_landings },
        { "backup: ENG n ECU folded into BACKUP FCS for no lane heard, shown for a lost channel", s_ecu_backup_alerts },
    };
    (void)ut_run("Backup control unit scenarios", cases, UT_COUNT(cases));
}

void suite_monitor_scenarios(void);

void suite_monitor_scenarios(void)
{
    static const ut_case_t cases[] = {
        { "monitors: common runaway from 0.05 to 2 per second in cruise, hover and approach", s_mon_runaway },
        { "monitors: a drift inside the band and a frozen common command", s_mon_slow },
        { "monitors: trip latched in the air, landing on the backup, MON RESET on the ground", s_mon_reset },
        { "monitors: their own failures, MON FAIL, the lane flies on; a welded relay", s_mon_failures },
        { "monitors: one lane hard over, the vote takes it out", s_mon_single_lane },
    };
    (void)ut_run("Lane monitor scenarios", cases, UT_COUNT(cases));
}
