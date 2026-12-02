/**
 * @file test_safety_scn.c
 * @brief Closed-loop scenarios of the flight-safety functions: the three lanes fly the helicopter
 *        model (sim/world.c) in strong head and tail winds (forward-flight law on airspeed) and
 *        in cross winds (sideslip estimate, coordinated flight with a crab angle), and hot and
 *        high with the lever pulled through the soft stop and back.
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
    UT_ASSERT(r.h_detent > 70.0);                 /* the pull climbed */
    UT_ASSERT(r.dip < 1.0);
    UT_ASSERT(r.coll_min > r.coll_hover - 0.20);  /* no slam toward flat pitch */
    UT_ASSERT(r.tq_min > 45.0);                   /* the engines stay loaded */
    UT_ASSERT(r.nr_lo > 99.0 && r.nr_hi < 101.0);
    UT_ASSERT(!wt.crashed);

    /* 35 deg C at 2500 m: the hover ceiling of the aircraft at this weight (N1 at its limit,
       rotor at 98.5 %). There is no power to stop a sink, so the lost collective cost 19.8 m
       and left the rotor at 97.9 % for more than 30 s. */
    pull_through("35", "2500", 8.0, &r, &wt);
    printf("    35 deg C, 2500 m (hover ceiling, NR %.1f %% before): back in the detent at %.1f m, %.1f m "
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
    };
    (void)ut_run("Flight-safety scenarios", cases, UT_COUNT(cases));
}
