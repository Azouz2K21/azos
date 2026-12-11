/**
 * @file test_safety_scn.c
 * @brief Closed-loop scenarios of the flight-safety functions: the three lanes fly the helicopter
 *        model (sim/world.c) in strong head and tail winds (forward-flight law on airspeed) and
 *        in cross winds (sideslip estimate, coordinated flight with a crab angle), and hot and
 *        high with the lever pulled through the soft stop and back; a tail rotor drive failure
 *        in cruise, in the hover, in the climb-out and during a mission, and the automatic
 *        autorotative landing; the automatic autorotation entry after a failure of both engines.
 *        Run from tests/scenarios/test_scenarios.c.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "commands.h"
#include "fcs_guid_params.h"
#include "fcs_internal.h"
#include "fcs_modes_params.h"
#include "scenario.h"
#include "ut.h"
#include "world.h"

#define R2D (180.0 / 3.14159265358979323846)

static world_t W;

/** Extremes recorded by fly(). */
typedef struct {
    double max_att_deg; /**< Largest bank or pitch, deg. */
    double min_alt, max_alt; /**< Height band, m. */
    double max_drift;   /**< Largest distance from the reference point, m. */
    bool crashed;       /**< The model reported a crash. */
} watch_t;

static double ref_n, ref_e; /**< Reference point of the drift, m. */

static void init_world(void)
{
    const char *lvl = getenv("AZOS_NOISE");
    world_init(&W, "");
    if ((lvl != NULL) && (lvl[0] != '\0')) {
        (void)sensors_set_level(&W, lvl);
    }
}

static void watch_reset(watch_t *wt)
{
    wt->max_att_deg = 0.0;
    wt->min_alt = 1e9;
    wt->max_alt = -1e9;
    wt->max_drift = 0.0;
    wt->crashed = false;
    ref_n = W.heli.pos[0];
    ref_e = W.heli.pos[1];
}

static void fly(double s, watch_t *wt)
{
    uint64_t n = (uint64_t)(s * WORLD_STEPS_PER_S + 0.5);
    while (n-- > 0u) {
        double a, h, d;
        world_step(&W);
        sim_tick(&W);
        a = fmax(fabs(W.heli.phi), fabs(W.heli.theta)) * R2D;
        h = heli_height(&W.heli);
        d = hypot(W.heli.pos[0] - ref_n, W.heli.pos[1] - ref_e);
        if (a > wt->max_att_deg) wt->max_att_deg = a;
        if (h < wt->min_alt) wt->min_alt = h;
        if (h > wt->max_alt) wt->max_alt = h;
        if (d > wt->max_drift) wt->max_drift = d;
        if (W.heli.crashed) wt->crashed = true;
    }
}

static bool released(void)
{
    watch_t wt;
    int k;
    watch_reset(&wt);
    for (k = 0; k < 100 && W.hold; k++) fly(0.1, &wt);
    return !W.hold;
}

static const fcs_p0_t *p0(int lane)
{
    return &W.lane[lane].fcs.p0;
}

/** Forward-flight mode of the three lanes: 1 all in it, 0 none, -1 they differ. */
static int fwd(void)
{
    int n = (p0(0)->fwd_mode ? 1 : 0) + (p0(1)->fwd_mode ? 1 : 0) + (p0(2)->fwd_mode ? 1 : 0);
    return (n == (int)HAL_LANES) ? 1 : ((n == 0) ? 0 : -1);
}

static bool has_cas(int lane, fcs_cas_t c)
{
    const msg_tlm_health_t *h = &W.lane[lane].tlm.health;
    int i;
    for (i = 0; i < h->n_cas && i < (int)FCS_CAS_MAX; i++) {
        if (h->cas[i] == (uint8_t)c) return true;
    }
    return false;
}

static double gs(void)
{
    return hypot(W.heli.vel_ned[0], W.heli.vel_ned[1]);
}

/** Engine state as lane A's telemetry reports it. */
static int tlm0_engine_state(int e)
{
    return (int)W.lane[0].tlm.eng.state[e];
}

/** A lane holds the fault code in its fault table. */
static bool fault_logged(fcs_fault_t code)
{
    int i;
    unsigned k;
    for (i = 0; i < (int)HAL_LANES; i++) {
        const fcs_p2_t *p2 = &W.lane[i].fcs.p2;
        for (k = 0; k < p2->n_faults; k++) {
            if (p2->faults[k].code == (fcs_fault_code_t)code) return true;
        }
    }
    return false;
}

/** Fly until the lanes' forward-flight mode is as wanted (at most max_s); the time taken, s, or
    -1 when it did not happen. */
static double until_fwd(int want, double max_s, watch_t *wt)
{
    double t0 = W.heli.t;
    while ((fwd() != want) && (W.heli.t - t0 < max_s)) fly(0.05, wt);
    return (fwd() == want) ? (W.heli.t - t0) : -1.0;
}

/* ---- Forward-flight law on airspeed (HLR-FCS-240 to 242) -------------------------------------- */

/* @verifies HLR-FCS-240 HLR-FCS-242 HLR-FCS-034 HLR-FCS-048 */
static void s_law_head_wind(void)
{
    watch_t wt;
    double t, tas_in, gs_in, hdg0;
    init_world();
    /* 20 m/s from the north, nose into it: 20 m/s of airspeed over a fixed spot */
    UT_ASSERT(sim_command(&W, "env wind 0 20 0"));
    UT_ASSERT(sim_command(&W, "start air height=40 hdg=0"));
    UT_ASSERT(released());
    watch_reset(&wt);
    fly(20.0, &wt);
    printf("    hover in a 20 m/s head wind: airspeed %.1f m/s, drift %.1f m, height %.1f..%.1f m, "
           "law %s\n", W.heli.tas, wt.max_drift, wt.min_alt, wt.max_alt, fwd() == 0 ? "low speed" : "FORWARD");
    UT_EQ(fwd(), 0); /* above 15 m/s of airspeed, yet a hover: the low-speed law holds the spot */
    UT_ASSERT(p0(0)->pos_hold);
    UT_ASSERT(wt.max_drift < 3.0);
    UT_ASSERT(fabs(wt.max_alt - 40.0) < 2.0 && fabs(wt.min_alt - 40.0) < 2.0);

    /* forward cyclic: forward flight as soon as the aircraft moves over the ground */
    UT_ASSERT(sim_command(&W, "in 0.6 0 0.5 0"));
    t = until_fwd(1, 15.0, &wt);
    tas_in = W.heli.tas;
    gs_in = gs();
    UT_ASSERT(t > 0.0);
    UT_ASSERT(gs_in > MOD_FWD_GS_ENTER - 0.5 && gs_in < MOD_FWD_GS_ENTER + 2.0);
    UT_ASSERT(tas_in > 24.0);
    fly(8.0, &wt);
    UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
    fly(10.0, &wt);
    printf("    forward flight entered at %.1f m/s of ground speed (airspeed %.1f); holding %.1f m/s "
           "over the ground at %.1f m/s of airspeed\n", gs_in, tas_in, gs(), W.heli.tas);
    /* the finding: a slow ground speed into the wind keeps the forward-flight law */
    UT_EQ(fwd(), 1);
    UT_ASSERT(gs() > 8.0 && gs() < MOD_FWD_ENTER + 6.0);
    UT_ASSERT(W.heli.tas > 28.0);
    UT_EQ(p0(0)->guid.yaw_mode, YAW_COORD);

    /* a turn by bank alone stays coordinated (turn rate of the air mass, HLR-FCS-242) */
    hdg0 = W.heli.psi * R2D;
    UT_ASSERT(sim_command(&W, "in 0 0.4 0.5 0"));
    fly(6.0, &wt);
    {
        double c = cos(W.heli.psi), s = sin(W.heli.psi);
        double an = W.heli.vel_ned[0] - W.heli.wind[0], ae = W.heli.vel_ned[1] - W.heli.wind[1];
        double beta = atan2(-an * s + ae * c, an * c + ae * s) * R2D;
        printf("    turn at %.0f deg of bank: heading %.0f -> %.0f deg, sideslip %.1f deg\n", W.heli.phi * R2D,
               hdg0, W.heli.psi * R2D, beta);
        UT_ASSERT(W.heli.phi * R2D > 8.0);
        UT_ASSERT(W.heli.psi * R2D - hdg0 > 10.0);
        /* turning out of the wind brings a cross wind: the nose stays in the relative wind
           (it followed the ground track, 6.5 deg of sideslip, before HLR-FCS-244) */
        UT_ASSERT(fabs(beta) < 3.0);
    }
    UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
    fly(6.0, &wt);

    /* HOVER: the deceleration ends in the low-speed law, which holds the spot in the wind */
    UT_ASSERT(sim_command(&W, "btn hover"));
    t = until_fwd(0, 40.0, &wt);
    UT_ASSERT(t > 0.0);
    UT_ASSERT(p0(0)->nav.vx < MOD_FWD_GS_EXIT + 0.5); /* ground speed along the heading */
    UT_ASSERT(W.heli.tas > 15.0); /* left on ground speed: the airspeed is still above 15 m/s */
    fly(15.0, &wt);
    watch_reset(&wt);
    fly(10.0, &wt);
    printf("    HOVER: low-speed law %.1f s after the button at %.1f m/s of airspeed; hover phase %d, "
           "drift %.1f m\n", t, W.heli.tas, (int)p0(0)->hover_phase, wt.max_drift);
    UT_EQ(p0(0)->hover_phase, HOVER_HOLD);
    UT_ASSERT(gs() < 1.0);
    UT_ASSERT(wt.max_drift < 3.0);
    UT_ASSERT(!wt.crashed);
    UT_ASSERT(!has_cas(0, CAS_FCS_GND_SPEED));
}

/* @verifies HLR-FCS-240 HLR-FCS-242 HLR-FCS-033 HLR-FCS-048 */
static void s_law_tail_wind(void)
{
    watch_t wt;
    double t, gs_in, tas_in, gs_out, tas_out;
    init_world();
    /* 20 m/s from the north, nose to the south: a 20 m/s tail wind */
    UT_ASSERT(sim_command(&W, "env wind 0 20 0"));
    UT_ASSERT(sim_command(&W, "start air height=60 hdg=180"));
    UT_ASSERT(released());
    watch_reset(&wt);
    fly(10.0, &wt);
    UT_EQ(fwd(), 0);
    UT_ASSERT(wt.max_drift < 3.0);

    /* full forward cyclic: at 18 m/s over the ground the aircraft still flies backwards through
       the air; the speed range grows by the tail wind until the airspeed reaches forward flight */
    UT_ASSERT(sim_command(&W, "in 1 0 0.5 0"));
    watch_reset(&wt);
    t = until_fwd(1, 40.0, &wt);
    gs_in = gs();
    tas_in = W.heli.tas;
    printf("    20 m/s tail wind, full forward cyclic: forward flight after %.1f s at %.1f m/s of "
           "ground speed, %.1f m/s of airspeed\n", t, gs_in, tas_in);
    UT_ASSERT(t > 0.0);
    UT_ASSERT(gs_in > 33.0); /* not at 15 m/s of ground speed, where the airspeed is negative */
    UT_ASSERT(tas_in > MOD_FWD_ENTER - 2.0 && tas_in < MOD_FWD_ENTER + 3.0);
    fly(10.0, &wt);
    UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
    fly(10.0, &wt);
    UT_EQ(fwd(), 1);
    UT_ASSERT(W.heli.tas > MOD_FWD_ENTER);

    /* HOVER: the low-speed law takes over on airspeed, far above 10 m/s of ground speed, and
       brings the aircraft to the spot */
    UT_ASSERT(sim_command(&W, "btn hover"));
    t = until_fwd(0, 40.0, &wt);
    gs_out = gs();
    tas_out = W.heli.tas;
    UT_ASSERT(t > 0.0);
    UT_ASSERT(gs_out > 25.0);
    UT_ASSERT(tas_out < MOD_FWD_EXIT + 1.5);
    fly(40.0, &wt);
    watch_reset(&wt);
    fly(10.0, &wt);
    printf("    HOVER: low-speed law at %.1f m/s of ground speed (airspeed %.1f); then hover phase %d, "
           "drift %.1f m, largest attitude of the flight %.0f deg\n", gs_out, tas_out,
           (int)p0(0)->hover_phase, wt.max_drift, wt.max_att_deg);
    UT_EQ(p0(0)->hover_phase, HOVER_HOLD);
    UT_ASSERT(gs() < 1.0);
    UT_ASSERT(wt.max_drift < 3.0);
    UT_ASSERT(!wt.crashed);
    UT_ASSERT(fabs(heli_height(&W.heli) - 60.0) < 5.0);
}

/* @verifies HLR-FCS-241 LLR-FCS-CAS-241 LLR-FCS-MOD-241 */
static void s_law_air_data_lost(void)
{
    watch_t wt;
    init_world();
    /* 30 m/s of airspeed into a 20 m/s wind: 10 m/s over the ground */
    UT_ASSERT(sim_command(&W, "env wind 0 20 0"));
    UT_ASSERT(sim_command(&W, "start air height=150 speed=30 hdg=0"));
    UT_ASSERT(released());
    watch_reset(&wt);
    fly(15.0, &wt);
    UT_EQ(fwd(), 1);
    UT_ASSERT(!has_cas(0, CAS_FCS_GND_SPEED));
    UT_ASSERT(p0(0)->navf.wind_init);
    /* every lane loses its air data: the wind is remembered, the law stays, the crew is told */
    UT_ASSERT(sim_command(&W, "fault air A invalid"));
    UT_ASSERT(sim_command(&W, "fault air B invalid"));
    UT_ASSERT(sim_command(&W, "fault air C invalid"));
    fly(10.0, &wt);
    printf("    air data lost at %.1f m/s of ground speed, %.1f m/s of airspeed: law %s, synthetic "
           "airspeed %.1f m/s, FCS GND SPEED %d\n", gs(), W.heli.tas, fwd() == 1 ? "forward" : "LOW SPEED",
           (double)p0(0)->nav.ias, (int)has_cas(0, CAS_FCS_GND_SPEED));
    UT_EQ(fwd(), 1);
    UT_ASSERT(has_cas(0, CAS_FCS_GND_SPEED) && has_cas(1, CAS_FCS_GND_SPEED) && has_cas(2, CAS_FCS_GND_SPEED));
    UT_ASSERT(has_cas(0, CAS_AIR_FAIL));
    UT_NEAR(p0(0)->nav.ias, W.heli.tas, 3.0);
    UT_ASSERT((p0(0)->navf.faults & NF_LAW_GS) != 0u);
    /* air data back: the alert goes */
    UT_ASSERT(sim_command(&W, "fault clear"));
    fly(5.0, &wt);
    UT_ASSERT(!has_cas(0, CAS_FCS_GND_SPEED));
    UT_EQ(fwd(), 1);
    UT_ASSERT(!wt.crashed);
    UT_ASSERT(wt.max_att_deg < 15.0);
}

/* ---- Coordinated flight in wind (HLR-FCS-243 to 245) ------------------------------------------ */

/** True sideslip, deg: angle of the velocity through the air from the nose, positive with the
    relative wind from the right. */
static double sideslip_deg(void)
{
    double c = cos(W.heli.psi), s = sin(W.heli.psi);
    double an = W.heli.vel_ned[0] - W.heli.wind[0], ae = W.heli.vel_ned[1] - W.heli.wind[1];
    return atan2(-an * s + ae * c, an * c + ae * s) * R2D;
}

/** Ground track minus heading, deg (-180..180): the crab angle with the sign of the drift. */
static double drift_deg(void)
{
    double d = atan2(W.heli.vel_ned[1], W.heli.vel_ned[0]) - W.heli.psi;
    return atan2(sin(d), cos(d)) * R2D;
}

/** Sideslip statistics of a stretch of flight. */
typedef struct {
    double max_beta;     /**< Largest true sideslip, deg. */
    double max_est_err;  /**< Largest estimate minus truth while the estimate is valid, deg. */
    double max_xte;      /**< Largest distance north or south of the line n = 0, m. */
    double sum_sq;       /**< Sum of squared sideslip samples. */
    unsigned n;          /**< Samples. */
    bool est_ok;         /**< The estimate was valid in every sample. */
} slip_t;

static void fly_slip(double s, slip_t *st, watch_t *wt)
{
    double t0 = W.heli.t;
    st->max_beta = st->max_est_err = st->max_xte = st->sum_sq = 0.0;
    st->n = 0u;
    st->est_ok = true;
    while (W.heli.t - t0 < s) {
        double b, e;
        fly(0.1, wt);
        b = sideslip_deg();
        e = (double)p0(0)->nav.beta * R2D - b;
        if (fabs(b) > st->max_beta) st->max_beta = fabs(b);
        if (!p0(0)->nav.beta_ok) st->est_ok = false;
        if (fabs(e) > st->max_est_err) st->max_est_err = fabs(e);
        if (fabs(W.heli.pos[0]) > st->max_xte) st->max_xte = fabs(W.heli.pos[0]);
        st->sum_sq += b * b;
        st->n++;
    }
}

/* @verifies HLR-FCS-243 HLR-FCS-244 HLR-FCS-245 HLR-FCS-135 LLR-FCS-OUT-240 */
static void s_coord_cross_wind_cruise(void)
{
    watch_t wt;
    slip_t st;
    const fcs_bus_msg_t *t;
    double drift, hdg;
    init_world();
    /* heading east at 50 m/s with 10 m/s from the north: 11.3 deg of drift */
    UT_ASSERT(sim_command(&W, "env wind 0 10 0"));
    UT_ASSERT(sim_command(&W, "start air height=300 hdg=90 speed=50"));
    UT_ASSERT(sim_command(&W, "sel hdg 90"));
    UT_ASSERT(sim_command(&W, "sel spd 50"));
    UT_ASSERT(sim_command(&W, "sel alt 300"));
    UT_ASSERT(released());
    UT_ASSERT(sim_command(&W, "btn ap_alt"));
    UT_ASSERT(sim_command(&W, "btn ap_hdg"));
    UT_ASSERT(sim_command(&W, "btn ap_spd"));
    watch_reset(&wt);
    fly(40.0, &wt);
    fly_slip(200.0, &st, &wt);
    drift = drift_deg();
    hdg = W.heli.psi * R2D;
    printf("    10 m/s cross wind at 50 m/s, ALT/HDG/SPD, 200 s: sideslip at most %.2f deg (it was 11.6 "
           "with the nose on the track), estimate within %.2f deg; heading %.1f deg, track %.1f deg right "
           "of it; wind estimate %.1f / %.1f m/s\n", st.max_beta, st.max_est_err, hdg, drift,
           (double)p0(0)->nav.wind_n, (double)p0(0)->nav.wind_e);
    UT_ASSERT(st.max_beta < 3.0);
    UT_ASSERT(st.est_ok);
    UT_ASSERT(st.max_est_err < 1.5);
    UT_NEAR(hdg, 90.0, 1.0);             /* HDG holds the heading ... */
    UT_NEAR(drift, 11.3, 1.5);           /* ... and the aircraft drifts with the air */
    UT_NEAR(p0(0)->nav.wind_n, -10.0, 1.0); /* the cross wind is known: air moving south */
    UT_NEAR(p0(0)->nav.wind_e, 0.0, 1.0);
    /* slip indication in the telemetry of every lane (HLR-FCS-245): the ball of the small left
       bank, and the sideslip estimate */
    t = &W.lane[1].tlm;
    UT_ASSERT(t->fcs.nav.beta_ok);
    UT_NEAR((double)t->fcs.nav.beta * R2D, sideslip_deg(), 1.5);
    UT_ASSERT(t->fcs.nav.ay > 0.1f && t->fcs.nav.ay < 0.8f);

    /* the wind backs and freshens in one step, 16 m/s from 340 deg: 5 m/s more cross wind and,
       at once, 5.5 m/s less airspeed (the along-heading wind estimate freezes on that
       disagreement; the cross-heading one must still follow) */
    UT_ASSERT(sim_command(&W, "env wind 340 16 0"));
    fly_slip(10.0, &st, &wt);
    printf("    wind step to 340/16: sideslip up to %.1f deg in the first 10 s", st.max_beta);
    UT_ASSERT(st.max_beta > 3.0); /* the step is felt */
    fly(20.0, &wt);
    fly_slip(60.0, &st, &wt);
    printf(", at most %.2f deg from 30 s on (cross-heading wind estimate %.1f m/s)\n", st.max_beta,
           (double)p0(0)->nav.wind_n);
    UT_ASSERT(st.max_beta < 3.0);
    UT_NEAR(p0(0)->nav.wind_n, -15.0, 1.5);

    /* turbulence and gusts: the side-force balance is noisy; the nose stays in the mean wind */
    UT_ASSERT(sim_command(&W, "env wind 0 10 0.4"));
    UT_ASSERT(sim_command(&W, "env gust 6 8"));
    fly(30.0, &wt);
    fly_slip(180.0, &st, &wt);
    printf("    turbulence 0.4 and 6 m/s gusts, 180 s: sideslip rms %.1f deg, at most %.1f deg; estimate "
           "within %.1f deg\n", sqrt(st.sum_sq / (double)st.n), st.max_beta, st.max_est_err);
    UT_ASSERT(sqrt(st.sum_sq / (double)st.n) < 4.0);
    UT_ASSERT(st.max_beta < 15.0);
    UT_ASSERT(!wt.crashed);
    UT_ASSERT(wt.max_att_deg < 25.0);
}

/* @verifies HLR-FCS-244 HLR-FCS-243 HLR-FCS-125 */
static void s_coord_mission_cross_wind(void)
{
    watch_t wt;
    slip_t st;
    double drift;
    init_world();
    /* a mission leg due east at 50 m/s with 10 m/s from the north */
    UT_ASSERT(sim_command(&W, "env wind 0 10 0"));
    UT_ASSERT(sim_command(&W, "start air n=0 e=0 height=300 hdg=90 speed=50"));
    UT_ASSERT(sim_command(&W, "route load 0,4000,300,50,flyby 0,16000,300,50,flyby 0,20000,0,30,land"));
    UT_ASSERT(released());
    watch_reset(&wt);
    fly(2.0, &wt);
    UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
    fly(1.0, &wt);
    UT_ASSERT(sim_command(&W, "route engage"));
    fly(2.0, &wt);
    UT_ASSERT((p0(0)->ap & AP_FMS) != 0u);
    fly(40.0, &wt);
    fly_slip(180.0, &st, &wt);
    drift = drift_deg();
    printf("    mission leg east, 10 m/s cross wind, 180 s: cross-track at most %.1f m, sideslip at most "
           "%.2f deg, nose %.1f deg into the wind (track %.1f deg)\n", st.max_xte, st.max_beta, drift,
           atan2(W.heli.vel_ned[1], W.heli.vel_ned[0]) * R2D);
    UT_ASSERT((p0(0)->ap & AP_FMS) != 0u);
    UT_ASSERT(st.max_xte < 30.0);
    UT_ASSERT(st.max_beta < 3.0);
    UT_NEAR(drift, 11.5, 2.0);            /* crab angle: asin(10 / 50) */
    UT_NEAR(atan2(W.heli.vel_ned[1], W.heli.vel_ned[0]) * R2D, 90.0, 1.0); /* the track is the leg */
    UT_ASSERT(!wt.crashed);
}

/* ---- Hot and high: the lever through the soft stop and back (HLR-FCS-246) ---------------------- */

/** Result of one pull of the lever to the top and back to the detent. */
typedef struct {
    double h_detent;    /**< Height when the lever is back in the detent, m. */
    double dip;         /**< Height lost after that, m (0 or less: none). */
    double coll_min;    /**< Lowest collective in the 3 s after the detent. */
    double coll_hover;  /**< Collective of the hover before the pull. */
    double tq_min;      /**< Lowest engine torque in the 3 s after the detent, %. */
    double nr_lo, nr_hi; /**< Rotor speed band from 5 s to 30 s after the detent, %. */
    double nr_lo2;      /**< Lowest rotor speed from 30 s to 60 s after the detent, %. */
    double nr_before;   /**< Rotor speed of the hover before the pull, %. */
} pull_t;

/** Hover at 60 m at a temperature and field elevation, lever to the top for a time, back to
    the detent, 60 s more. */
static void pull_through(const char *temp, const char *elev, double pull_s, pull_t *r, watch_t *wt)
{
    char cmd[64];
    int k;
    init_world();
    (void)snprintf(cmd, sizeof(cmd), "env temp %s", temp);
    UT_ASSERT(sim_command(&W, cmd));
    (void)snprintf(cmd, sizeof(cmd), "env elev %s", elev);
    UT_ASSERT(sim_command(&W, cmd));
    UT_ASSERT(sim_command(&W, "start air height=60"));
    UT_ASSERT(released());
    watch_reset(wt);
    fly(10.0, wt);
    r->coll_hover = (double)p0(0)->claw_out.axis[AXIS_COLL];
    r->nr_before = heli_nr(&W.heli);
    UT_ASSERT(sim_command(&W, "in 0 0 1 0"));
    fly(pull_s, wt);
    UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
    r->h_detent = heli_height(&W.heli);
    r->dip = 0.0;
    r->coll_min = 1.0;
    r->tq_min = 1e9;
    r->nr_lo = r->nr_lo2 = 1e9;
    r->nr_hi = 0.0;
    for (k = 1; k <= 600; k++) {
        double nr;
        fly(0.1, wt);
        nr = heli_nr(&W.heli);
        r->dip = fmax(r->dip, r->h_detent - heli_height(&W.heli));
        if (k <= 30) {
            r->coll_min = fmin(r->coll_min, (double)p0(0)->claw_out.axis[AXIS_COLL]);
            r->tq_min = fmin(r->tq_min, fmin(W.heli.eng[0].torque, W.heli.eng[1].torque));
        }
        if ((k > 50) && (k <= 300)) {
            r->nr_lo = fmin(r->nr_lo, nr);
            r->nr_hi = fmax(r->nr_hi, nr);
        }
        if (k > 300) {
            r->nr_lo2 = fmin(r->nr_lo2, nr);
        }
    }
}

/* @verifies HLR-FCS-246 HLR-FCS-200 HLR-FCS-201 */
static void s_hot_high_pull_and_back(void)
{
    watch_t wt;
    pull_t r;
    /* 30 deg C at 2000 m (the hot_high preset's air): power in hand for the hover. The lever
       back in the detent used to drop the collective to 0.30 (hover 0.655): the engines ran
       down to 35 % torque and the aircraft sank 3.1 m before they were back. */
    pull_through("30", "2000", 8.0, &r, &wt);
    printf("    30 deg C, 2000 m, lever at the top 8 s: back in the detent at %.1f m, %.1f m lost; "
           "collective not below %.2f (hover %.2f), torque not below %.0f %%; NR %.1f..%.1f %% from 5 s on\n",
           r.h_detent, r.dip, r.coll_min, r.coll_hover, r.tq_min, r.nr_lo, r.nr_hi);
    UT_ASSERT(r.h_detent > 65.0);                 /* the pull climbed: 6 % of power in hand (2 x 78 % of 410.7 kW) */
    UT_ASSERT(r.dip < 1.0);
    UT_ASSERT(r.coll_min > r.coll_hover - 0.20);  /* no slam toward flat pitch */
    UT_ASSERT(r.tq_min > 45.0);                   /* the engines stay loaded */
    UT_ASSERT(r.nr_lo > 99.0 && r.nr_hi < 101.0);
    UT_ASSERT(!wt.crashed);

    /* 30 deg C at 2500 m: hover ceiling at this weight (TOT limit of the Arrius 2B2 ratings), no power to stop a sink */
    pull_through("30", "2500", 8.0, &r, &wt);
    printf("    30 deg C, 2500 m (hover ceiling, NR %.1f %% before): back in the detent at %.1f m, %.1f m "
           "lost; collective not below %.2f (hover %.2f); NR %.1f..%.1f %% from 5 s on, at least %.1f %% "
           "from 30 s on\n", r.nr_before, r.h_detent, r.dip, r.coll_min, r.coll_hover, r.nr_lo, r.nr_hi,
           r.nr_lo2);
    UT_ASSERT(r.dip < 3.0);
    UT_ASSERT(r.coll_min > r.coll_hover - 0.20);
    UT_ASSERT(r.nr_lo > 97.0);                    /* above the ROTOR LOW warning */
    UT_ASSERT(r.nr_lo2 > r.nr_before - 0.5);      /* back at the rotor speed of the hover */
    UT_ASSERT(!has_cas(0, CAS_ROTOR_LOW));
    UT_ASSERT(!wt.crashed);
}

/* ---- Tail rotor drive failure (HLR-FCS-230 to 239) ---------------------------------------------- */

/** What a flight after a tail rotor drive failure showed. */
typedef struct {
    double t_latch;      /**< Time from the failure to the latch in all three lanes, s (-1: never). */
    double max_r;        /**< Largest yaw rate, deg/s. */
    double max_att;      /**< Largest bank or pitch, deg. */
    double max_beta;     /**< Largest sideslip above 15 m/s of airspeed, deg. */
    bool touched;        /**< The skids touched the ground. */
    double td_sink;      /**< Rate of descent at touchdown, m/s. */
    double td_gs;        /**< Ground speed at touchdown, m/s. */
    double td_r;         /**< Yaw rate at touchdown, deg/s. */
    double td_att;       /**< Bank or pitch at touchdown, deg. */
    double td_n, td_e;   /**< Where, m. */
    double td_nr;        /**< Rotor speed at touchdown, %. */
    bool slid;           /**< The attitude loops stayed closed on the ground (slide state seen). */
    double gnd_att;      /**< Largest bank or pitch on the ground after the touchdown, deg. */
} trf_t;

static void trf_reset(trf_t *r)
{
    memset(r, 0, sizeof(*r));
    r->t_latch = -1.0;
}

/** All three lanes have latched the failure. */
static bool tail_latched(void)
{
    return p0(0)->tail.fail && p0(1)->tail.fail && p0(2)->tail.fail;
}

/** A lane detects or has latched a tail rotor drive failure. */
static bool tail_any(void)
{
    int i;
    for (i = 0; i < (int)HAL_LANES; i++) {
        if (p0(i)->tail.fail || ((p0(i)->tail.flags & TLB_DET) != 0u)) return true;
    }
    return false;
}

/** Fly for a time (or to 3 s after the touchdown when to_ground), recording the response. */
static void fly_trf(double s, bool to_ground, double t_fail, trf_t *r)
{
    double t0 = W.heli.t, t_td = -1.0;
    while ((W.heli.t - t0 < s) && !(to_ground && (t_td >= 0.0) && (W.heli.t - t_td > 3.0))) {
        bool wow0 = W.heli.wow;
        double sink = W.heli.vel_ned[2], g = gs(), yaw = W.heli.r * R2D;
        double att = fmax(fabs(W.heli.phi), fabs(W.heli.theta)) * R2D;
        world_step(&W);
        sim_tick(&W);
        if ((r->t_latch < 0.0) && (t_fail >= 0.0) && tail_latched()) r->t_latch = W.heli.t - t_fail;
        if (!r->touched) {
            if (fabs(W.heli.r) * R2D > r->max_r) r->max_r = fabs(W.heli.r) * R2D;
            if (att > r->max_att) r->max_att = att;
            if ((W.heli.tas > 15.0) && (fabs(sideslip_deg()) > r->max_beta)) r->max_beta = fabs(sideslip_deg());
        }
        if (r->touched) {
            r->slid = r->slid || p0(0)->arl.slide;
            if (att > r->gnd_att) r->gnd_att = att;
        }
        if (!wow0 && W.heli.wow && !r->touched) {
            r->touched = true;
            r->td_sink = sink;
            r->td_gs = g;
            r->td_r = fabs(yaw);
            r->td_att = att;
            r->td_n = W.heli.pos[0];
            r->td_e = W.heli.pos[1];
            r->td_nr = heli_nr(&W.heli);
            t_td = W.heli.t;
        }
        if (W.heli.crashed) break;
    }
}

static void print_td(const char *what, const trf_t *r)
{
    printf("    %s: latched %.2f s after the failure; yaw rate at most %.0f deg/s, attitude %.0f deg, "
           "sideslip %.0f deg; touchdown %.2f m/s down, %.1f m/s over the ground, yaw rate %.0f deg/s, "
           "attitude %.1f deg (%.1f on the ground), NR %.0f %%%s%s\n", what, r->t_latch, r->max_r, r->max_att, r->max_beta,
           r->td_sink, r->td_gs, r->td_r, r->td_att, r->gnd_att, r->td_nr, W.heli.crashed ? " -- " : "",
           W.heli.crashed ? W.heli.crash_reason : "");
}

/* @verifies HLR-FCS-230 HLR-FCS-231 HLR-FCS-232 HLR-FCS-233 HLR-FCS-234 HLR-FCS-235 HLR-FCS-237
 *           HLR-FCS-238 HLR-FCS-239 LLR-FCS-TRF-005 LLR-FCS-TRF-006 LLR-FCS-TRF-007 LLR-FCS-TRF-008
 *           LLR-FCS-TRF-009 LLR-FCS-TRF-010 LLR-FCS-CAS-242 LLR-FCS-MOD-242 LLR-FCS-MOD-243
 *           LLR-FCS-GUI-234 LLR-FCS-GUI-236 LLR-FCS-CTL-240 LLR-FCS-OUT-241 LLR-FCS-ENG-240
 *           LLR-FCS-ENG-241 LLR-FCS-ENG-242 LLR-FCS-GUI-230 LLR-FCS-GUI-231 LLR-FCS-GUI-232
 *           LLR-FCS-GUI-233 LLR-FCS-TRF-011 */
static void s_tr_cruise(void)
{
    trf_t r;
    watch_t wt;
    double t_fail, trk0, h0;
    int i;
    init_world();
    UT_ASSERT(sim_command(&W, "start air height=300 hdg=90 speed=50"));
    UT_ASSERT(sim_command(&W, "sel hdg 90"));
    UT_ASSERT(sim_command(&W, "sel spd 50"));
    UT_ASSERT(sim_command(&W, "sel alt 300"));
    UT_ASSERT(released());
    UT_ASSERT(sim_command(&W, "btn ap_alt"));
    UT_ASSERT(sim_command(&W, "btn ap_hdg"));
    UT_ASSERT(sim_command(&W, "btn ap_spd"));
    watch_reset(&wt);
    fly(20.0, &wt);
    UT_ASSERT(!tail_any());
    trk0 = atan2(W.heli.vel_ned[1], W.heli.vel_ned[0]) * R2D;
    h0 = heli_height(&W.heli);
    trf_reset(&r);
    UT_ASSERT(sim_command(&W, "fault tr drive"));
    t_fail = W.heli.t;
    fly_trf(3.0, false, t_fail, &r);
    /* both kinds of evidence, voted, within a second: the fin offloads the fan, so the yaw builds slowly */
    UT_ASSERT(r.t_latch > 0.0 && r.t_latch < 1.0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT((p0(i)->tail.flags & (TLB_EV_SPD | TLB_FAIL)) == (TLB_EV_SPD | TLB_FAIL));
        UT_ASSERT(has_cas(i, CAS_TAIL_ROTOR));
        UT_ASSERT(has_cas(i, CAS_HOVER_UNAVAIL));
        UT_ASSERT(!has_cas(i, CAS_AUTOROT_LAND)); /* in the band: under power */
        UT_EQ(W.lane[i].tlm.health.master_warning, 1);
        UT_EQ(W.lane[i].tlm.health.aural, (unsigned)CAS_TAIL_ROTOR + 1u);
        /* yaw channel: no integrator, the tail servo command at mid-travel after the fade */
        UT_NEAR(p0(i)->claw_out.integ[INT_YAW], 0.0, 1e-6);
        UT_ASSERT(fabs((double)p0(i)->claw_out.axis[AXIS_PED]) < 0.1);
    }
    fly_trf(17.0, false, t_fail, &r);
    /* HOVER is refused */
    UT_ASSERT(sim_command(&W, "btn hover"));
    fly_trf(1.0, false, t_fail, &r);
    UT_EQ(p0(0)->ap & AP_HOVER, 0);
    UT_ASSERT((p0(0)->ap & (AP_ALT | AP_HDG | AP_SPD)) == (AP_ALT | AP_HDG | AP_SPD));
    r.max_beta = 0.0; /* from 20 s on */
    fly_trf(40.0, false, t_fail, &r);
    printf("    cruise 50 m/s: latched %.2f s after the failure; yaw rate at most %.0f deg/s, attitude %.0f deg; "
           "from 20 s on sideslip at most %.1f deg at %.1f m/s of airspeed, track %.1f deg from before, "
           "height %.0f m (%.0f before)\n", r.t_latch, r.max_r, r.max_att, r.max_beta, W.heli.tas,
           atan2(W.heli.vel_ned[1], W.heli.vel_ned[0]) * R2D - trk0, heli_height(&W.heli), h0);
    UT_ASSERT(r.max_r < 25.0);
    UT_ASSERT(r.max_att < 20.0);
    UT_ASSERT(r.max_beta < 16.0);
    UT_ASSERT(W.heli.tas > 50.0 && W.heli.tas < 67.0); /* inside the band */
    UT_NEAR(atan2(W.heli.vel_ned[1], W.heli.vel_ned[0]) * R2D, trk0, 5.0); /* the track is held */
    UT_ASSERT(heli_height(&W.heli) > h0 - 60.0);
    UT_ASSERT(!W.heli.crashed);
    UT_EQ(tlm0_engine_state(0), ENG_FLY);
    /* the selected heading is flown as a track: the nose stays to the right of it */
    UT_ASSERT(sim_command(&W, "sel hdg 120"));
    fly_trf(40.0, false, t_fail, &r);
    printf("    HDG 120 selected: track %.1f deg, heading %.1f deg\n",
           atan2(W.heli.vel_ned[1], W.heli.vel_ned[0]) * R2D, W.heli.psi * R2D);
    UT_NEAR(atan2(W.heli.vel_ned[1], W.heli.vel_ned[0]) * R2D, 120.0, 3.0);
    UT_ASSERT(W.heli.psi * R2D > 126.0 && W.heli.psi * R2D < 140.0);
    UT_ASSERT(heli_height(&W.heli) > h0 - 60.0);
    /* AUTO LAND: engines to idle, autorotative landing straight ahead */
    UT_ASSERT(sim_command(&W, "btn auto_land"));
    fly_trf(2.0, false, t_fail, &r);
    UT_ASSERT(has_cas(0, CAS_AUTOROT_LAND));
    UT_ASSERT(!has_cas(0, CAS_DUAL_ENG_OUT));
    UT_EQ(tlm0_engine_state(0), ENG_IDLE);
    UT_EQ(tlm0_engine_state(1), ENG_IDLE);
    UT_EQ(W.ck.eng_sw[0], HAL_ENG_SW_FLY); /* the crew's switches are where they were */
    UT_EQ(p0(0)->phase, PH_AUTOROTATION);
    fly_trf(120.0, true, t_fail, &r);
    print_td("then AUTO LAND", &r);
    UT_ASSERT(r.touched && !W.heli.crashed);
    UT_ASSERT(r.td_sink < 2.8); /* rotor of the AAIB data: 2.5 m/s, the skids bottom near 2.9 */
    UT_ASSERT(r.td_gs < 14.0); /* the bound of every autorotative landing (autorotation-envelope.md) */
    UT_ASSERT(r.td_r < 30.0);
    UT_ASSERT(r.td_att < 8.0);
    UT_ASSERT(r.max_r < 45.0 && r.max_att < 30.0);
    /* on the ground with the latch: no automatic take-off; the engines stay at idle */
    fly_trf(8.0, false, t_fail, &r);
    UT_ASSERT(W.heli.wow && p0(0)->tail.fail);
    UT_ASSERT(sim_command(&W, "btn auto_to"));
    fly_trf(1.0, false, t_fail, &r);
    UT_EQ(p0(0)->ap & (AP_AUTO_TO | AP_HOVER), 0);
    UT_EQ(tlm0_engine_state(0), ENG_IDLE);
    /* the faults of the detection and of the response are in the log */
    UT_ASSERT(fault_logged(FLT_TR_DRIVE_FAIL) && fault_logged(FLT_TR_SPEED_LOW));
    UT_ASSERT(fault_logged(FLT_TR_NO_HOVER) && fault_logged(FLT_TR_AUTOROT));
    UT_ASSERT(!fault_logged(FLT_TR_SPD_UNCONFIRMED));
}

/* @verifies HLR-FCS-230 HLR-FCS-231 HLR-FCS-236 HLR-FCS-238 HLR-FCS-239 LLR-FCS-GUI-235 */
static void s_tr_hover(void)
{
    trf_t r;
    double t_fail;
    /* 3 m: land at once */
    init_world();
    UT_ASSERT(sim_command(&W, "start air height=3"));
    UT_ASSERT(released());
    {
        watch_t wt;
        watch_reset(&wt);
        fly(5.0, &wt);
    }
    trf_reset(&r);
    UT_ASSERT(sim_command(&W, "fault tr drive"));
    t_fail = W.heli.t;
    fly_trf(30.0, true, t_fail, &r);
    print_td("3 m hover", &r);
    UT_ASSERT(r.t_latch > 0.0 && r.t_latch < 0.6);
    UT_ASSERT(has_cas(0, CAS_TAIL_ROTOR) && has_cas(0, CAS_AUTOROT_LAND));
    UT_ASSERT(r.touched && !W.heli.crashed);
    UT_ASSERT(r.td_sink < 2.5);
    UT_ASSERT(r.td_gs < 2.0);
    UT_ASSERT(r.max_r < 120.0);
    UT_ASSERT(r.max_att < 10.0);
    UT_EQ(tlm0_engine_state(0), ENG_IDLE);

    /* 30 m at no speed: avoid area of the H-V diagram; the rotor of the AAIB data stops too little of the drop (tail-rotor-failure.md 9) */
    init_world();
    UT_ASSERT(sim_command(&W, "start air height=30"));
    UT_ASSERT(released());
    {
        watch_t wt;
        watch_reset(&wt);
        fly(5.0, &wt);
    }
    trf_reset(&r);
    UT_ASSERT(sim_command(&W, "fault tr drive"));
    t_fail = W.heli.t;
    fly_trf(30.0, true, t_fail, &r);
    print_td("30 m hover", &r);
    UT_ASSERT(r.t_latch > 0.0 && r.t_latch < 0.6);
    UT_ASSERT(r.touched);
    UT_ASSERT(r.td_sink < 18.0); /* about 16 m/s: past the 9.1 m/s of CS 27.562, a crash in the real aircraft */
    UT_ASSERT(r.td_gs < 4.0);
    UT_ASSERT(r.max_r < 120.0);
    UT_ASSERT(r.td_att < 12.0);
    UT_ASSERT(strstr(W.heli.crash_reason, "Hard landing") != NULL); /* and nothing worse */
}

/* @verifies HLR-FCS-236 HLR-FCS-238 */
static void s_tr_climb_out(void)
{
    trf_t r;
    double t_fail;
    init_world();
    UT_ASSERT(sim_command(&W, "start air height=80 speed=25 vs=4 hdg=90"));
    UT_ASSERT(released());
    {
        watch_t wt;
        watch_reset(&wt);
        fly(3.0, &wt);
    }
    trf_reset(&r);
    UT_ASSERT(sim_command(&W, "fault tr drive"));
    t_fail = W.heli.t;
    fly_trf(60.0, true, t_fail, &r);
    print_td("climb-out, 25 m/s at 90 m", &r);
    UT_ASSERT(r.t_latch > 0.0 && r.t_latch < 0.6);
    UT_ASSERT(has_cas(0, CAS_AUTOROT_LAND)); /* below the speed of the fin: engines to idle at once */
    /* rotor of the AAIB data: arrives at about 3 m/s, the skids bottom and the tail touches (2.5 m/s and no damage on 2000 kg m2) */
    UT_ASSERT(r.touched);
    UT_ASSERT(!W.heli.crashed || strcmp(W.heli.crash_reason, "Fuselage or tail strike") == 0);
    UT_ASSERT(r.td_sink < 3.5);
    UT_ASSERT(r.td_gs < 14.0); /* the bound of every autorotative landing (autorotation-envelope.md) */
    UT_ASSERT(r.td_att < 8.0);
    UT_ASSERT(r.td_r < 30.0);
    UT_ASSERT(r.max_r < 40.0);
    UT_ASSERT(r.max_att < 30.0);
}

/* @verifies HLR-FCS-237 HLR-FCS-234 HLR-FCS-238 LLR-FCS-GUI-237 */
static void s_tr_mission(void)
{
    trf_t r;
    watch_t wt;
    double t_fail, d;
    init_world();
    UT_ASSERT(sim_command(&W, "start air n=0 e=0 height=300 hdg=90 speed=50"));
    UT_ASSERT(sim_command(&W, "route load 0,4000,300,50,flyby 0,10000,300,50,flyby 0,14000,0,30,land"));
    UT_ASSERT(released());
    watch_reset(&wt);
    fly(2.0, &wt);
    UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
    fly(1.0, &wt);
    UT_ASSERT(sim_command(&W, "route engage"));
    fly(15.0, &wt);
    UT_ASSERT((p0(0)->ap & AP_FMS) != 0u);
    trf_reset(&r);
    UT_ASSERT(sim_command(&W, "fault tr drive"));
    t_fail = W.heli.t;
    fly_trf(60.0, false, t_fail, &r);
    /* the mission goes on under power, inside the speed band */
    UT_ASSERT((p0(0)->ap & AP_FMS) != 0u);
    UT_ASSERT(!p0(0)->tail.idle);
    UT_ASSERT(W.heli.tas > 50.0 && W.heli.tas < 67.0);
    UT_ASSERT(fabs(W.heli.pos[0]) < 60.0); /* on the leg */
    fly_trf(500.0, true, t_fail, &r);
    d = hypot(r.td_n - 0.0, r.td_e - 14000.0);
    print_td("mission", &r);
    printf("    touchdown %.0f m from the landing point (%.0f m along, %.0f m across)\n", d, r.td_e - 14000.0, r.td_n);
    UT_ASSERT(r.touched && !W.heli.crashed);
    UT_ASSERT(r.td_sink < 2.8); /* rotor of the AAIB data: 2.5 m/s, the skids bottom near 2.9 */
    UT_ASSERT(r.td_gs < 14.0); /* the bound of every autorotative landing (autorotation-envelope.md) */
    UT_ASSERT(r.td_r < 30.0);
    UT_ASSERT(d < 250.0);
    UT_ASSERT(fabs(r.td_n) < 40.0); /* on the centre line of the final leg */
    UT_ASSERT(r.max_r < 45.0 && r.max_att < 30.0);
    UT_ASSERT(!fault_logged(FLT_FMS_UNSTABLE)); /* no go-around was tried */
}

/* @verifies HLR-FCS-231 HLR-FCS-230 LLR-FCS-TRF-002 LLR-FCS-TRF-003 LLR-FCS-TRF-004 */
static void s_tr_no_nuisance(void)
{
    watch_t wt;
    int k;
    /* gusts and turbulence in the hover, with pedal steps */
    init_world();
    UT_ASSERT(sim_command(&W, "env preset storm"));
    UT_ASSERT(sim_command(&W, "start air height=40 hdg=230"));
    UT_ASSERT(released());
    watch_reset(&wt);
    for (k = 0; k < 6; k++) {
        UT_ASSERT(sim_command(&W, (k % 2 == 0) ? "in 0 0 0.5 1" : "in 0 0 0.5 -1"));
        fly(2.5, &wt);
        UT_ASSERT(!tail_any());
        UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
        fly(5.0, &wt);
        UT_ASSERT(!tail_any());
    }
    UT_ASSERT(!has_cas(0, CAS_TAIL_ROTOR));
    /* cruise in the storm, pedal steps, then an engine failure and a blow-out of the other */
    init_world();
    UT_ASSERT(sim_command(&W, "env preset storm"));
    UT_ASSERT(sim_command(&W, "start air height=400 speed=50 hdg=230"));
    UT_ASSERT(released());
    watch_reset(&wt);
    for (k = 0; k < 4; k++) {
        UT_ASSERT(sim_command(&W, (k % 2 == 0) ? "in 0 0 0.5 1" : "in 0 0 0.5 -1"));
        fly(3.0, &wt);
        UT_ASSERT(!tail_any());
        UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
        fly(6.0, &wt);
        UT_ASSERT(!tail_any());
    }
    UT_ASSERT(sim_command(&W, "fault eng 1 flameout"));
    fly(20.0, &wt);
    UT_ASSERT(!tail_any());
    UT_ASSERT(sim_command(&W, "fault eng 2 blowout"));
    fly(20.0, &wt);
    UT_ASSERT(!tail_any());
    UT_ASSERT(!has_cas(0, CAS_TAIL_ROTOR) && !has_cas(0, CAS_AUTOROT_LAND));
    UT_ASSERT(!wt.crashed);
    /* a slow tail servo in the hover: the yaw lags the pedal, the tail rotor still answers */
    init_world();
    UT_ASSERT(sim_command(&W, "start air height=30"));
    UT_ASSERT(released());
    watch_reset(&wt);
    UT_ASSERT(sim_command(&W, "fault act tail slow"));
    for (k = 0; k < 4; k++) {
        UT_ASSERT(sim_command(&W, (k % 2 == 0) ? "in 0 0 0.5 1" : "in 0 0 0.5 -1"));
        fly(2.0, &wt);
        UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
        fly(4.0, &wt);
        UT_ASSERT(!tail_any());
    }
}

/* @verifies HLR-FCS-238 HLR-FCS-039 LLR-FCS-GUI-019 LLR-FCS-GUI-238 LLR-FCS-GUI-239 LLR-FCS-CTL-241
 *           LLR-FCS-CLA-242 */
static void s_autorotative_landing(void)
{
    static const char *const k_start[] = {
        "start air height=200 speed=30 hdg=90", "start air height=150 speed=45 hdg=90",
    };
    trf_t r;
    unsigned c;
    for (c = 0; c < UT_COUNT(k_start); c++) {
        watch_t wt;
        init_world();
        UT_ASSERT(sim_command(&W, k_start[c]));
        UT_ASSERT(released());
        watch_reset(&wt);
        fly(3.0, &wt);
        /* both engines fail: the same landing law, the tail rotor working */
        UT_ASSERT(sim_command(&W, "fault eng 1 flameout"));
        UT_ASSERT(sim_command(&W, "fault eng 2 flameout"));
        trf_reset(&r);
        fly_trf(120.0, true, -1.0, &r);
        print_td(k_start[c], &r);
        UT_ASSERT(r.touched && !W.heli.crashed);
        /* rotor of the AAIB data (1150 kg m2): the same law on the 2000 of before lands at 2.2 m/s and 12 m/s */
        UT_ASSERT(r.td_sink < 2.8); /* the skids bottom near 2.9 m/s */
        UT_ASSERT(r.td_gs < 14.0);  /* the run-on limit is 15 m/s */
        UT_ASSERT(r.td_att < 8.0);
        UT_ASSERT(r.td_nr > 55.0);
        UT_ASSERT(r.slid);            /* the attitude loops stay closed while the aircraft slides */
        UT_ASSERT(r.gnd_att < 13.0);  /* the nose dips in the run-on at 13 m/s */
        UT_ASSERT(!p0(0)->arl.slide); /* and are released when it has stopped */
        UT_ASSERT(gs() < 2.0);
        UT_ASSERT(!tail_any());
    }
}

/** What an automatic autorotation entry showed. */
typedef struct {
    double t_pl;              /**< Time from the failure to the power loss in lane A, s (-1: never). */
    double t_ar;              /**< Time from the failure to AUTOROTATION in all three lanes, s (-1: never). */
    double nr_min, nr_max;    /**< Rotor speed from 0.5 s after the failure to the cushion, %. */
    bool cushion;             /**< The cushion began. */
} are_t;

/** Fly after a failure of both engines until the cushion begins or the time runs out. */
static void fly_entry(double s, are_t *a)
{
    double t0 = W.heli.t;
    a->t_pl = -1.0;
    a->t_ar = -1.0;
    a->nr_min = 999.0;
    a->nr_max = 0.0;
    a->cushion = false;
    while ((W.heli.t - t0 < s) && !W.heli.crashed && !a->cushion) {
        double nr;
        world_step(&W);
        sim_tick(&W);
        nr = heli_nr(&W.heli);
        if ((a->t_pl < 0.0) && p0(0)->pl.lost) a->t_pl = W.heli.t - t0;
        if ((a->t_ar < 0.0) && (p0(0)->phase == PH_AUTOROTATION) && (p0(1)->phase == PH_AUTOROTATION) &&
            (p0(2)->phase == PH_AUTOROTATION)) {
            a->t_ar = W.heli.t - t0;
        }
        a->cushion = p0(0)->arl.cushion;
        if ((W.heli.t - t0 > 0.5) && !a->cushion) {
            if (nr < a->nr_min) a->nr_min = nr;
            if (nr > a->nr_max) a->nr_max = nr;
        }
    }
}

/* Failure of both engines at the heaviest mass from 20 to 65 m/s at 400 m and from the hover at
 * 150 to 500 m: the automatic entry within 0.15 s, the rotor speed within the power-off limits of
 * the type certificate (85 to 106 %) to the cushion, the landing from the entries outside the
 * height-velocity avoid area (autorotation-envelope.md).
 * @verifies HLR-FCS-247 HLR-FCS-248 HLR-FCS-249 HLR-FCS-238 LLR-FCS-MOD-250 LLR-FCS-MOD-005
 *           LLR-FCS-GUI-260 LLR-FCS-GUI-261 LLR-FCS-GUI-262 LLR-FCS-GUI-230 LLR-FCS-GUI-238 */
static void s_autorotation_entry(void)
{
    static const struct {
        const char *start;
        bool lands; /**< Outside the avoid area: flown to the ground. */
    } k[] = {
        { "start air height=400 speed=20 hdg=90", true }, { "start air height=400 speed=40 hdg=90", true },
        { "start air height=400 speed=55 hdg=90", true }, { "start air height=400 speed=65 hdg=90", true },
        { "start air height=150 hdg=90", false },          { "start air height=300 hdg=90", false },
        { "start air height=500 hdg=90", true },
    };
    unsigned c;
    for (c = 0; c < UT_COUNT(k); c++) {
        watch_t wt;
        are_t a;
        init_world();
        drivetrain_set_load(&W.dt, 560.0, true); /* 2700 kg */
        UT_ASSERT(sim_command(&W, k[c].start));
        UT_ASSERT(released());
        watch_reset(&wt);
        fly(3.0, &wt);
        UT_ASSERT(sim_command(&W, "fault eng 1 flameout"));
        UT_ASSERT(sim_command(&W, "fault eng 2 flameout"));
        fly_entry(90.0, &a);
        printf("    %s: power loss %.2f s, AUTOROTATION %.2f s after the failure; NR %.1f to %.1f %% to the cushion\n",
               k[c].start, a.t_pl, a.t_ar, a.nr_min, a.nr_max);
        UT_ASSERT((a.t_pl >= 0.0) && (a.t_pl < 0.15));
        UT_ASSERT((a.t_ar >= 0.0) && (a.t_ar < 0.2));
        UT_ASSERT(a.nr_min > 85.0);
        UT_ASSERT(a.nr_max < 106.0);
        UT_ASSERT(a.cushion && !W.heli.crashed);
        if (k[c].lands) {
            trf_t r;
            trf_reset(&r);
            fly_trf(60.0, true, -1.0, &r);
            print_td(k[c].start, &r);
            UT_ASSERT(r.touched && !W.heli.crashed);
            UT_ASSERT(r.td_sink < 2.8);
            UT_ASSERT(r.td_gs < 14.0);
            UT_ASSERT(r.td_att < 8.0);
            UT_ASSERT(r.gnd_att < 13.0);
        }
    }
}

/* No power loss is declared and the phase stays out of AUTOROTATION when one engine fails at
 * 65 m/s and in the hover, and when the lever is put fully down for 4 s at 40 m/s.
 * @verifies HLR-FCS-247 LLR-FCS-MOD-250 */
static void s_power_loss_no_nuisance(void)
{
    static const char *const k_start[] = { "start air height=400 speed=65 hdg=90", "start air height=150 hdg=90",
                                           "start air height=400 speed=40 hdg=90" };
    unsigned c;
    for (c = 0; c < 3u; c++) {
        watch_t wt;
        unsigned n;
        bool seen = false;
        init_world();
        drivetrain_set_load(&W.dt, 560.0, true);
        UT_ASSERT(sim_command(&W, k_start[c]));
        UT_ASSERT(released());
        watch_reset(&wt);
        fly(3.0, &wt);
        if (c < 2u) {
            UT_ASSERT(sim_command(&W, "fault eng 1 flameout"));
        } else {
            UT_ASSERT(sim_command(&W, "in 0 0 0 0"));
        }
        for (n = 0; n < 160u; n++) {
            if ((c == 2u) && (n == 40u)) UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
            fly(0.1, &wt);
            seen = seen || p0(0)->pl.lost || p0(1)->pl.lost || p0(2)->pl.lost || (p0(0)->phase == PH_AUTOROTATION);
        }
        UT_ASSERT(!seen);
        UT_ASSERT(!wt.crashed);
    }
}

void suite_safety_scenarios(void);
void suite_safety_scenarios(void)
{
    static const ut_case_t cases[] = {
        { "law on airspeed: 20 m/s head wind, hover, slow forward flight, turn, HOVER", s_law_head_wind },
        { "law on airspeed: 20 m/s tail wind, acceleration down wind, HOVER", s_law_tail_wind },
        { "law on airspeed: air data lost in a head wind, FCS GND SPEED", s_law_air_data_lost },
        { "coordinated flight: 10 m/s cross wind in autopilot cruise, wind step, gusts", s_coord_cross_wind_cruise },
        { "coordinated flight: mission leg in a 10 m/s cross wind, crab angle", s_coord_mission_cross_wind },
        { "hot and high: lever through the soft stop and back, no sink, at the hover ceiling too",
          s_hot_high_pull_and_back },
        { "tail rotor drive failure in cruise: detection, flight on the fin, AUTO LAND in autorotation", s_tr_cruise },
        { "tail rotor drive failure in a 3 m and a 30 m hover: engines to idle, landing", s_tr_hover },
        { "tail rotor drive failure in the climb-out: autorotative landing", s_tr_climb_out },
        { "tail rotor drive failure during a mission: on to the destination, autorotative landing", s_tr_mission },
        { "tail rotor drive monitor: no trip in gusts, pedal steps, engine failures, slow tail servo", s_tr_no_nuisance },
        { "automatic autorotative landing after a failure of both engines", s_autorotative_landing },
        { "automatic autorotation entry from 20 to 65 m/s and the hover: rotor speed within limits", s_autorotation_entry },
        { "power loss of both engines: not on one engine or the lever down", s_power_loss_no_nuisance },
    };
    (void)ut_run("Flight-safety scenarios", cases, UT_COUNT(cases));
}
