/** @file test_departure_scn.c @brief Closed-loop departures and their limits (TE-FDM-003, -005, -008, -009). */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "commands.h"
#include "fcs_internal.h"
#include "mon_watch.h"
#include "ut.h"
#include "world.h"

#define DS_PI 3.14159265358979323846
#define DS_R2D (180.0 / DS_PI)

static world_t W;

/** A pilot in DIRECT law: holds attitude and heading with the sticks and pedals, the lever set. */
typedef struct {
    bool on;          /**< The pilot flies the sticks and pedals. */
    double theta0;    /**< Pitch held, rad. */
    double phi0;      /**< Bank held, rad. */
    double psi0;      /**< Heading held, rad. */
    bool hdg;         /**< Heading held (else the pedals stay at ped). */
    double ped;       /**< Pedal when the heading is not held. */
    bool hold_gs;     /**< Hover: attitude from the ground velocity (hold the spot). */
} pilot_t;

/** What a run saw. */
typedef struct {
    double nr_lo, nr_hi;   /**< Rotor speed band, %. */
    double r_max;          /**< Largest yaw rate, deg/s (signed: the one of largest size). */
    double att_max;        /**< Largest bank or pitch, deg. */
    double turn;           /**< Heading turned, deg (unwrapped). */
    double vz_lo;          /**< Fastest descent, m/s (negative). */
    double h_lo;           /**< Lowest height, m. */
    bool crashed;          /**< The model reported a crash. */
} seen_t;

static pilot_t P;
static double g_psi_prev;

static double wrap(double a)
{
    while (a > DS_PI) a -= 2.0 * DS_PI;
    while (a < -DS_PI) a += 2.0 * DS_PI;
    return a;
}

static double clamp1(double x)
{
    return (x > 1.0) ? 1.0 : ((x < -1.0) ? -1.0 : x);
}

static void seen_reset(seen_t *s)
{
    memset(s, 0, sizeof(*s));
    s->nr_lo = 1e9;
    s->h_lo = 1e9;
    g_psi_prev = W.heli.psi;
}

/** The pilot's sticks: attitude and heading error and rate, gains per rad and rad/s. */
static void pilot_step(void)
{
    const heli_t *h = &W.heli;
    double th = P.theta0, ph = P.phi0;
    if (!P.on) return;
    if (P.hold_gs) { /* nose up to stop going forward, wing down to stop drifting */
        double c = cos(h->psi), sn = sin(h->psi);
        double vx = c * h->vel_ned[0] + sn * h->vel_ned[1], vy = -sn * h->vel_ned[0] + c * h->vel_ned[1];
        th += fmax(-0.15, fmin(0.15, 0.03 * vx));
        ph -= fmax(-0.15, fmin(0.15, 0.03 * vy));
    }
    W.ck.lon = clamp1(1.5 * (h->theta - th) + 0.4 * h->q);
    W.ck.lat = clamp1(-1.5 * (h->phi - ph) - 0.4 * h->p);
    W.ck.ped = P.hdg ? clamp1(-1.5 * wrap(h->psi - P.psi0) - 0.6 * h->r) : P.ped;
}

static void fly(double t, seen_t *s)
{
    uint64_t n = (uint64_t)(t * WORLD_STEPS_PER_S + 0.5);
    while (n-- > 0u) {
        const heli_t *h = &W.heli;
        double nr, r, a;
        pilot_step();
        world_step(&W);
        sim_tick(&W);
        if (s == NULL) continue;
        nr = heli_nr(h);
        r = h->r * DS_R2D;
        a = fmax(fabs(h->phi), fabs(h->theta)) * DS_R2D;
        s->nr_lo = fmin(s->nr_lo, nr);
        s->nr_hi = fmax(s->nr_hi, nr);
        if (fabs(r) > fabs(s->r_max)) s->r_max = r;
        s->att_max = fmax(s->att_max, a);
        s->turn += wrap(h->psi - g_psi_prev) * DS_R2D;
        g_psi_prev = h->psi;
        s->vz_lo = fmin(s->vz_lo, -h->vel_ned[2]);
        s->h_lo = fmin(s->h_lo, heli_height(h));
        if (h->crashed) {
            s->crashed = true;
            break;
        }
    }
}

static void cmd(const char *c)
{
    UT_ASSERT(sim_command(&W, c));
}

/** Start in the air, wait for the lanes to engage, settle. */
static void start(const char *how, double fuel_kg)
{
    char c[64];
    int k;
    world_init(&W, "");
    snprintf(c, sizeof(c), "env fuel %.0f", fuel_kg);
    cmd(c);
    cmd(how);
    memset(&P, 0, sizeof(P));
    for (k = 0; k < 100 && W.hold; k++) fly(0.1, NULL);
    UT_ASSERT(!W.hold);
    fly(4.0, NULL);
}

/** The collective (0..1) the servos hold now: the lever position that keeps it in DIRECT law. */
static double coll_now(void)
{
    double c, lo, la;
    heli_decode_swash(W.heli.act, &c, &lo, &la);
    return c;
}

/** DIRECT law, the pilot holding the present attitude and heading and the present collective. */
static void take_direct(void)
{
    W.ck.coll = coll_now();
    P.on = true;
    P.theta0 = W.heli.theta;
    P.phi0 = W.heli.phi;
    P.psi0 = W.heli.psi;
    P.hdg = true;
    cmd("sw law DIRECT");
    fly(4.0, NULL);
}

static void say(const char *what, const seen_t *s)
{
    if (ut_listing()) return;
    printf("    %s: NR %.1f to %.1f %%, yaw rate %+.0f deg/s, turned %+.0f deg, attitude %.0f deg, "
           "descent %.1f m/s, lowest %.0f m, now %.1f m/s down at %.1f m/s%s\n", what, s->nr_lo, s->nr_hi, s->r_max,
           s->turn, s->att_max, -s->vz_lo, s->h_lo, W.heli.vel_ned[2], W.heli.tas, s->crashed ? ", crashed" : "");
}

/* Tail rotor thrust lost in a DIRECT-law hover: the rotor torque spins the aircraft; idle stops it. */
/* @verifies HLR-FCS-040 LLR-FCS-GUI-041 */
static void s_tail_rotor_direct(void)
{
    seen_t s;
    mon_watch_expect(); /* the lanes see the pedal at its stop */
    start("start air height=300", 560.0);
    take_direct();
    seen_reset(&s);
    fly(3.0, &s);
    say("DIRECT law, hover held by the pilot", &s);
    UT_ASSERT(s.att_max < 12.0 && fabs(s.r_max) < 15.0 && !s.crashed);
    cmd("fault tr drive");
    P.hdg = false;
    P.ped = -1.0; /* full left pedal: no fan thrust to give */
    seen_reset(&s);
    fly(3.0, &s);
    say("tail rotor drive failed, 3 s", &s);
    UT_ASSERT(s.r_max > 60.0); /* nose right: the main rotor turns anticlockwise */
    UT_EQ(W.lane[0].tlm.eng.state[0], ENG_FLY); /* DIRECT law: the engines are the pilot's */
    UT_EQ(W.lane[0].tlm.eng.state[1], ENG_FLY);
    fly(3.0, &s);
    say("6 s", &s);
    UT_ASSERT(s.turn > 360.0);
    /* the published procedure: engines to idle, the torque goes and the spin slows */
    W.ck.eng_sw[0] = W.ck.eng_sw[1] = HAL_ENG_SW_IDLE;
    W.ck.coll = 0.25;
    seen_reset(&s);
    fly(6.0, &s);
    say("engines to idle, 6 s", &s);
    UT_ASSERT(fabs(W.heli.r) * DS_R2D < 0.5 * fabs(s.r_max));
}

/* Both engines lost in DIRECT law: lever held, NR below 75 % and loss of control; lever down, autorotation. */
/* @verifies HLR-FCS-040 LLR-FCS-GUI-041 */
static void s_dual_engine_direct(void)
{
    seen_t s;
    int pass;
    for (pass = 0; pass < 2; pass++) {
        double c0;
        start("start air height=900 speed=40", 560.0);
        take_direct();
        c0 = W.ck.coll;
        cmd("fault eng 1 flameout");
        cmd("fault eng 2 flameout");
        seen_reset(&s);
        if (pass == 0) {
            P.on = false; /* no reaction: sticks, pedals and lever stay where they were */
            fly(8.0, &s);
            say("DIRECT law, both engines lost at 40 m/s, no reaction, 8 s", &s);
            UT_ASSERT(s.nr_lo < 75.0);
            UT_ASSERT(s.att_max > 45.0 || s.crashed);
        } else {
            int k;
            fly(1.0, &s);
            for (k = 0; k < 10; k++) { /* the lever down to the autorotation collective in 0.5 s */
                W.ck.coll = c0 + (0.15 - c0) * (double)(k + 1) / 10.0;
                fly(0.05, &s);
            }
            fly(10.0, &s);
            say("lever down after 1 s, 11.5 s", &s);
            UT_ASSERT(s.nr_lo > 75.0 && s.nr_hi < 112.0 && s.att_max < 35.0 && !s.crashed);
            UT_ASSERT(heli_nr(&W.heli) > 90.0);
        }
    }
}

/* Vortex ring state: more collective deepens a vertical descent; the nose down out of it, the same collective climbs. */
/* @verifies HLR-FCS-040 LLR-FCS-GUI-041 */
static void s_vortex_ring(void)
{
    seen_t s;
    int pass;
    double vz_end[2];
    ecu_watch_expect(12.0, 0.45); /* DIRECT law: the lever steps with no torque protection */
    for (pass = 0; pass < 2; pass++) {
        double c_hover;
        start("start air height=1500", 560.0);
        take_direct();
        c_hover = W.ck.coll;
        P.hold_gs = true;
        W.ck.coll = c_hover - 0.15;
        seen_reset(&s);
        fly(6.0, &s);
        say("DIRECT law, lever down in the hover, the spot held, 6 s", &s);
        W.ck.coll = c_hover + 0.05;
        if (pass == 1) { /* recovery: the nose 15 deg down to fly out of the ring */
            P.hold_gs = false;
            P.theta0 -= 15.0 / DS_R2D;
        }
        seen_reset(&s);
        fly(10.0, &s);
        vz_end[pass] = -W.heli.vel_ned[2];
        say(pass == 0 ? "lever above the hover collective, 10 s" : "the same with the nose down, 10 s", &s);
        UT_ASSERT(!s.crashed);
    }
    if (!ut_listing()) printf("    vertical speed 10 s after the lever came up: %.1f m/s held over the spot, %.1f m/s nose down\n",
                              vz_end[0], vz_end[1]);
    UT_ASSERT(vz_end[0] < -10.0); /* still in the ring */
    UT_ASSERT(vz_end[1] > -5.0);  /* out of it, the descent going on with the speed gained */
}

/* OEI in an OGE hover in NORMAL law: 2700 kg (above the 2665 kg OEI weight) sinks, 2400 kg holds. */
/* @verifies HLR-FCS-056 HLR-FCS-040 */
static void s_oei_heavy_hover(void)
{
    seen_t s;
    int pass;
    for (pass = 0; pass < 2; pass++) {
        double h0;
        start("start air height=200", pass == 0 ? 560.0 : 260.0);
        h0 = heli_height(&W.heli);
        cmd("fault eng 1 flameout");
        seen_reset(&s);
        fly(20.0, &s);
        if (!ut_listing()) {
            printf("    %s kg, engine 1 out in the hover, 20 s: height lost %.1f m, NR %.1f to %.1f %%, engine 2 torque %.0f %%\n",
                   pass == 0 ? "2700" : "2400", h0 - s.h_lo, s.nr_lo, s.nr_hi, W.heli.eng[1].torque);
        }
        UT_ASSERT(!s.crashed && s.nr_lo > 93.0);
        if (pass == 0) {
            UT_ASSERT(h0 - s.h_lo > 15.0);
            UT_ASSERT(W.heli.eng[1].torque > 120.0);
        } else {
            UT_ASSERT(h0 - s.h_lo < 8.0);
        }
    }
}

/* Both engines lost in NORMAL law: yaw kick nose left, NR droop, then the automatic entry governs NR. */
/* @verifies HLR-FCS-039 HLR-FCS-040 HLR-FCS-249 */
static void s_autorotation_entry_normal(void)
{
    seen_t s;
    start("start air height=900 speed=40", 560.0);
    cmd("fault eng 1 flameout");
    cmd("fault eng 2 flameout");
    seen_reset(&s);
    fly(1.0, &s);
    say("NORMAL law, both engines lost at 40 m/s, 1 s", &s);
    UT_ASSERT(s.r_max < -3.0); /* the torque goes: nose left */
    fly(14.0, &s);
    say("15 s", &s);
    UT_ASSERT(s.nr_lo > 85.0 && s.nr_lo < 95.0); /* a real droop, within the power-off minimum (TCDS) */
    UT_ASSERT(s.nr_hi < 106.0 && !s.crashed); /* the power-off maximum (TCDS); 110 % before the entry law */
    UT_ASSERT(heli_nr(&W.heli) > 95.0 && heli_nr(&W.heli) < 106.0);
}

void suite_departure_scenarios(void);

void suite_departure_scenarios(void)
{
    static const ut_case_t cases[] = {
        { "departure: tail rotor drive failure in the hover in DIRECT law, a spin; engines to idle", s_tail_rotor_direct },
        { "departure: both engines lost in DIRECT law, lever held, rotor stall; lever down, autorotation", s_dual_engine_direct },
        { "departure: vortex ring state in a vertical descent, not with forward speed", s_vortex_ring },
        { "departure: one engine inoperative in the hover, heavy sinks, light holds", s_oei_heavy_hover },
        { "departure: both engines lost in NORMAL law, yaw kick, rotor droop, automatic entry", s_autorotation_entry_normal },
    };
    (void)ut_run("Departures and limits", cases, UT_COUNT(cases));
}
