/**
 * @file test_handling_scn.c
 * @brief Closed-loop handling measurements of the NORMAL law: the responses to steps of the
 *        pilot's inceptors in the hover and the cruise (rise time, overshoot, settling time), as
 *        the three lanes fly the helicopter model (sim/world.c). The numbers are printed for
 *        docs/design/control-law-design.md section 3.10 and checked against loose bounds, so that
 *        a change of the law that spoils the handling fails here. Run from
 *        tests/scenarios/test_scenarios.c.
 *
 * The cases verify HLR-FCS-041 and HLR-FCS-334 (the rate of the attitude references) in closed
 * loop; the numbers before and after the envelope of HLR-FCS-333 are in section 3.11.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "commands.h"
#include "fcs_claw_params.h"
#include "fcs_internal.h"
#include "ut.h"
#include "world.h"

static world_t W;

#define HS_DT (1.0 / (double)WORLD_STEPS_PER_S) /* one world step, s */
#define HS_R2D (180.0 / 3.14159265358979323846)

/** A response sampled every world step: its value, against time from the step. */
typedef struct {
    double target;   /**< Final value the response settles on (mean of the last second). */
    double start;    /**< Value at the step. */
    double t90;      /**< Time to 90 % of the change, s (-1: never). */
    double peak;     /**< Largest value in the direction of the change. */
    double over;     /**< Overshoot beyond the target, in the unit of the value. */
    double t_settle; /**< Time after which the value stays within the band of the target, s. */
} resp_t;

#define HS_MAX 8000 /* samples kept: 20 ms apart, 160 s */
static double g_v[HS_MAX];
static int g_n;

static void run(double s)
{
    long n = (long)(s * WORLD_STEPS_PER_S + 0.5);
    while (n-- > 0) world_step(&W);
}

/** Fly for s seconds and sample value() every 20 ms into g_v. */
static void sample(double s, double (*value)(void))
{
    long k, n = (long)(s * WORLD_STEPS_PER_S + 0.5);
    long every = (long)(0.02 * WORLD_STEPS_PER_S + 0.5);
    g_n = 0;
    for (k = 0; k < n; k++) {
        world_step(&W);
        if ((k % every) == 0 && g_n < HS_MAX) g_v[g_n++] = value();
    }
}

/** Measure the response in g_v (20 ms apart) from start; settled within band of the target. */
static resp_t measure(double start, double band)
{
    resp_t r;
    int i, last = (int)(1.0 / 0.02);
    double sum = 0.0, dir;
    memset(&r, 0, sizeof(r));
    r.start = start;
    for (i = g_n - last; i < g_n; i++) sum += g_v[i];
    r.target = sum / (double)last;
    dir = (r.target >= start) ? 1.0 : -1.0;
    r.t90 = -1.0;
    r.peak = start;
    for (i = 0; i < g_n; i++) {
        double v = g_v[i];
        if (r.t90 < 0.0 && dir * (v - start) >= 0.9 * dir * (r.target - start)) r.t90 = i * 0.02;
        if (dir * (v - r.peak) > 0.0) r.peak = v;
    }
    r.over = dir * (r.peak - r.target);
    if (r.over < 0.0) r.over = 0.0;
    r.t_settle = 0.0;
    for (i = g_n - 1; i >= 0; i--) {
        if (fabs(g_v[i] - r.target) > band) {
            r.t_settle = (i + 1) * 0.02;
            break;
        }
    }
    return r;
}

static double v_pitch(void) { return W.heli.theta * HS_R2D; }
static double v_bank(void) { return W.heli.phi * HS_R2D; }
static double v_hdg(void)
{
    static double prev = 0.0, unwrap = 0.0;
    static bool have = false;
    double h = W.heli.psi * HS_R2D;
    if (have) {
        double d = h - prev;
        while (d > 180.0) d -= 360.0;
        while (d < -180.0) d += 360.0;
        unwrap += d;
    } else {
        unwrap = h;
        have = true;
    }
    prev = h;
    return unwrap;
}
static double v_speed_fwd(void)
{
    return W.heli.vel_ned[0] * cos(W.heli.psi) + W.heli.vel_ned[1] * sin(W.heli.psi);
}
static double v_vs(void) { return -W.heli.vel_ned[2]; }
static double v_tas(void) { return W.heli.tas; }

static void say(const char *what, const resp_t *r, const char *unit)
{
    if (!ut_listing()) {
        printf("    %-44s from %7.2f to %7.2f %-5s 90 %% in %5.2f s, peak %7.2f, overshoot %5.2f, settled in %5.2f s\n", what,
               r->start, r->target, unit, r->t90, r->peak, r->over, r->t_settle);
    }
}

static void boot_hover(void)
{
    world_init(&W, "");
    world_reset(&W, HELI_RESET_HOVER);
    run(15.0);
}

static void boot_cruise(void)
{
    world_init(&W, "");
    world_reset(&W, HELI_RESET_CRUISE);
    run(20.0);
}

/* Hover: half forward stick (translational rate), then centred: the pitch and the speed.
   @verifies LLR-FCS-CTL-334 HLR-FCS-334 HLR-FCS-041 */
static void s_hover_trc(void)
{
    resp_t r;
    double p0, pk = 0.0, t, dmax = 0.0, lag = 0.0;
    float prev;
    boot_hover();
    p0 = v_pitch();
    W.ck.lon = 0.5;
    sample(15.0, v_speed_fwd);
    r = measure(0.0, 0.5);
    say("hover, stick 0.5 forward: ground speed", &r, "m/s");
    UT_ASSERT(r.target > 7.0 && r.target < 10.0 && r.t90 > 0.0 && r.t90 < 8.0 && r.over < 1.5);
    /* the pitch on the way: the first 3 s */
    W.ck.lon = 0.0;
    sample(20.0, v_speed_fwd);
    r = measure(g_v[0], 0.5);
    say("hover, stick centred: ground speed", &r, "m/s");
    UT_ASSERT(fabs(r.target) < 0.5 && r.t_settle < 15.0);
    /* pitch attitude during a new start; the reference the law gets moves at its limited rate */
    W.ck.lon = 0.5;
    prev = W.lane[0].fcs.p0.claw_in.theta_cmd;
    for (t = 0.0; t < 3.0; t += HS_DT) {
        const fcs_p0_t *f = &W.lane[0].fcs.p0;
        run(HS_DT);
        if (p0 - v_pitch() > pk) pk = p0 - v_pitch();
        if (fabs((double)(f->claw_in.theta_cmd - prev)) > dmax) dmax = fabs((double)(f->claw_in.theta_cmd - prev));
        if (fabs((double)(f->guid.theta_cmd - f->claw_in.theta_cmd)) > lag) lag = fabs((double)(f->guid.theta_cmd - f->claw_in.theta_cmd));
        prev = f->claw_in.theta_cmd;
    }
    if (!ut_listing()) {
        printf("    pitch reference: largest step %.4f rad per frame (limit %.4f), largest lag behind the guidance %.1f deg\n",
               dmax, CLAW_THETA_REF_RATE * FCS_DT, lag * HS_R2D);
    }
    UT_ASSERT(dmax <= CLAW_THETA_REF_RATE * FCS_DT * 1.001 + 1e-6 && lag > 0.5 / HS_R2D);
    W.ck.lon = 0.0;
    if (!ut_listing()) printf("    hover, stick 0.5 forward: nose down by %.1f deg in the first 3 s\n", pk);
    UT_ASSERT(pk > 2.0 && pk < 20.0);
}

/* Cruise: half right stick (bank command), held, then centred. */
static void s_cruise_bank(void)
{
    resp_t r;
    double b0;
    boot_cruise();
    b0 = v_bank();
    W.ck.lat = 0.5;
    sample(8.0, v_bank);
    r = measure(b0, 1.0);
    say("cruise, stick 0.5 right: bank", &r, "deg");
    UT_ASSERT(r.target > 12.0 && r.t90 > 0.0 && r.t90 < 3.0 && r.over < 5.0 && r.t_settle < 6.0);
    W.ck.lat = 0.0;
    sample(10.0, v_bank);
    r = measure(g_v[0], 1.0);
    say("cruise, stick centred: bank", &r, "deg");
    UT_ASSERT(fabs(r.target) < 2.0 && r.t_settle < 6.0);
}

/* Cruise: stick 0.3 aft for 5 s (the speed reference runs down), then centred: the new speed is
   captured. */
static void s_cruise_speed(void)
{
    resp_t r;
    double v0, p0, pk = 0.0;
    int i;
    boot_cruise();
    v0 = v_tas();
    p0 = v_pitch();
    W.ck.lon = -0.3;
    sample(5.0, v_pitch);
    for (i = 0; i < g_n; i++) {
        if (g_v[i] - p0 > pk) pk = g_v[i] - p0;
    }
    W.ck.lon = 0.0;
    sample(30.0, v_tas);
    r = measure(v0, 0.5);
    if (!ut_listing()) printf("    cruise, stick 0.3 aft for 5 s: nose up by %.1f deg\n", pk);
    say("cruise, stick centred: airspeed", &r, "m/s");
    UT_ASSERT(r.target < v0 - 3.0 && r.t_settle < 25.0 && pk < 20.0);
}

/* Hover: pedal half right for 2 s, then centred (heading hold captures). */
static void s_hover_heading(void)
{
    resp_t r;
    double h0, rk = 0.0, t;
    boot_hover();
    h0 = v_hdg();
    W.ck.ped = 0.5;
    for (t = 0.0; t < 2.0; t += HS_DT) {
        run(HS_DT);
        if (fabs(W.heli.r) * HS_R2D > rk) rk = fabs(W.heli.r) * HS_R2D;
        (void)v_hdg();
    }
    W.ck.ped = 0.0;
    sample(10.0, v_hdg);
    r = measure(g_v[0], 1.0);
    if (!ut_listing()) printf("    hover, pedal 0.5 for 2 s: yaw rate up to %.1f deg/s, turned %.1f deg\n", rk, r.target - h0);
    say("hover, pedal centred: heading", &r, "deg");
    UT_ASSERT(rk > 5.0 && r.over < 10.0 && r.t_settle < 6.0);
}

/* Hover: lever up for a climb, held, then back to the detent. */
static void s_hover_climb(void)
{
    resp_t r;
    double c0;
    boot_hover();
    c0 = W.ck.coll;
    W.ck.coll = c0 + 0.15;
    sample(10.0, v_vs);
    r = measure(0.0, 0.3);
    say("hover, lever up 0.15: vertical speed", &r, "m/s");
    UT_ASSERT(r.target > 0.5 && r.t90 > 0.0 && r.t90 < 6.0);
    W.ck.coll = c0;
    sample(10.0, v_vs);
    r = measure(g_v[0], 0.3);
    say("hover, lever back: vertical speed", &r, "m/s");
    UT_ASSERT(fabs(r.target) < 0.5 && r.t_settle < 8.0);
}

/** What an upset did: the largest changes from the moment it started. */
typedef struct {
    double th0, ph0, h0; /**< Pitch, bank (deg) and height (m) at the start. */
    double d_pitch;      /**< Largest pitch change, deg. */
    double d_bank;       /**< Largest bank change, deg. */
    double rate;         /**< Largest body rate, deg/s. */
    double r_yaw;        /**< Largest yaw rate, deg/s. */
    double h_lost;       /**< Largest height loss, m. */
    double nr_min;       /**< Lowest rotor speed, %. */
} upset_t;

static void upset_start(upset_t *u)
{
    memset(u, 0, sizeof(*u));
    u->th0 = v_pitch();
    u->ph0 = v_bank();
    u->h0 = heli_height(&W.heli);
    u->nr_min = 200.0;
}

static void upset_fly(upset_t *u, double s)
{
    long n = (long)(s * WORLD_STEPS_PER_S + 0.5);
    while (n-- > 0) {
        double pq;
        world_step(&W);
        if (fabs(v_pitch() - u->th0) > u->d_pitch) u->d_pitch = fabs(v_pitch() - u->th0);
        if (fabs(v_bank() - u->ph0) > u->d_bank) u->d_bank = fabs(v_bank() - u->ph0);
        pq = hypot(W.heli.p, W.heli.q) * HS_R2D;
        if (pq > u->rate) u->rate = pq;
        if (fabs(W.heli.r) * HS_R2D > u->r_yaw) u->r_yaw = fabs(W.heli.r) * HS_R2D;
        if (u->h0 - heli_height(&W.heli) > u->h_lost) u->h_lost = u->h0 - heli_height(&W.heli);
        if (heli_nr(&W.heli) < u->nr_min) u->nr_min = heli_nr(&W.heli);
    }
}

static void say_upset(const char *what, const upset_t *u)
{
    if (!ut_listing()) {
        printf("    %-44s pitch %5.1f deg, bank %5.1f deg, pitch/roll rate %5.1f deg/s, yaw rate %5.1f deg/s, height lost %5.1f m, NR %5.1f %%\n",
               what, u->d_pitch, u->d_bank, u->rate, u->r_yaw, u->h_lost, u->nr_min);
    }
}

static void cmd(const char *c)
{
    UT_ASSERT(sim_command(&W, c));
}

/* Engine 1 flames out in the hover and in the cruise: the transient of the first 20 s. */
static void s_engine_failure(void)
{
    upset_t u;
    boot_hover();
    upset_start(&u);
    W.eng_flameout[0] = true;
    upset_fly(&u, 20.0);
    say_upset("hover, engine 1 flames out (20 s):", &u);
    UT_ASSERT(!W.heli.crashed && u.d_pitch < 20.0 && u.d_bank < 20.0);
    boot_cruise();
    upset_start(&u);
    W.eng_flameout[0] = true;
    upset_fly(&u, 20.0);
    say_upset("cruise, engine 1 flames out (20 s):", &u);
    UT_ASSERT(!W.heli.crashed && u.d_pitch < 20.0 && u.d_bank < 20.0 && u.h_lost < 30.0);
}

/* Tail rotor drive failure at 50 m/s, collective lowered after 2 s (as the crew would). */
static void s_tail_rotor(void)
{
    upset_t u;
    world_init(&W, "");
    cmd("start air height=300 speed=50 hdg=90");
    run(15.0);
    upset_start(&u);
    cmd("fault tr drive");
    upset_fly(&u, 2.0);
    cmd("in 0 0 0.25 0");
    upset_fly(&u, 18.0);
    say_upset("cruise 50 m/s, tail rotor drive fails (20 s):", &u);
    UT_ASSERT(!W.heli.crashed && u.d_bank < 30.0);
}

/* The go-around of the mission "unstable approach": the first 15 s of the climb-out. */
static void s_go_around(void)
{
    upset_t u;
    const fcs_fms_t *f = &W.lane[0].fcs.p0.fms;
    double t = 0.0;
    bool biased = false;
    world_init(&W, "");
    cmd("start air n=0 e=1500 height=250 hdg=90 speed=40");
    cmd("route load 0,2500,250,40,flyby 0,7000,0,30,land");
    run(2.0);
    cmd("in 0 0 0.5 0");
    run(1.0);
    cmd("route engage");
    while (t < 400.0 && f->phase != (azos_u8)FMS_GO_AROUND) {
        run(0.1);
        t += 0.1;
        if (f->gates && !biased) {
            cmd("fault gnss A bias 60");
            cmd("fault gnss B bias 60");
            cmd("fault gnss C bias 60");
            biased = true;
        }
    }
    UT_ASSERT(f->phase == (azos_u8)FMS_GO_AROUND);
    upset_start(&u);
    upset_fly(&u, 15.0);
    cmd("fault clear");
    say_upset("go-around of an unstable approach (15 s):", &u);
    UT_ASSERT(!W.heli.crashed && u.d_pitch < 30.0);
}

void suite_handling_scenarios(void);

void suite_handling_scenarios(void)
{
    static const ut_case_t cases[] = {
        { "handling: hover, translational rate step and stop", s_hover_trc },
        { "handling: cruise, bank step and wings level", s_cruise_bank },
        { "handling: cruise, speed step", s_cruise_speed },
        { "handling: hover, pedal step and heading capture", s_hover_heading },
        { "handling: hover, lever step and vertical speed", s_hover_climb },
        { "handling: engine failure in the hover and the cruise", s_engine_failure },
        { "handling: tail rotor drive failure in the cruise", s_tail_rotor },
        { "handling: go-around of an unstable approach", s_go_around },
    };
    ut_run("Handling of the NORMAL law", cases, sizeof(cases) / sizeof(cases[0]));
}
