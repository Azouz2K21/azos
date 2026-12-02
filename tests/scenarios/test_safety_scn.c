/**
 * @file test_safety_scn.c
 * @brief Closed-loop scenarios of the flight-safety functions: the three lanes fly the helicopter
 *        model (sim/world.c) in strong head and tail winds (forward-flight law on airspeed).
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
        /* turning out of the wind brings a cross wind, and the yaw law still turns the nose
           toward the ground track (HLR-FCS-135): the drift, not the turn, makes this sideslip */
        UT_ASSERT(fabs(beta) < 10.0);
    }
    UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
    fly(6.0, &wt);

    /* HOVER: the deceleration ends in the low-speed law, which holds the spot in the wind */
    UT_ASSERT(sim_command(&W, "btn hover"));
    t = until_fwd(0, 40.0, &wt);
    UT_ASSERT(t > 0.0);
    UT_ASSERT(gs() < MOD_FWD_GS_EXIT + 0.5);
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

void suite_safety_scenarios(void);
void suite_safety_scenarios(void)
{
    static const ut_case_t cases[] = {
        { "law on airspeed: 20 m/s head wind, hover, slow forward flight, turn, HOVER", s_law_head_wind },
        { "law on airspeed: 20 m/s tail wind, acceleration down wind, HOVER", s_law_tail_wind },
        { "law on airspeed: air data lost in a head wind, FCS GND SPEED", s_law_air_data_lost },
    };
    (void)ut_run("Flight-safety scenarios", cases, UT_COUNT(cases));
}
