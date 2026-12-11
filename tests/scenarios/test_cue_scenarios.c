/**
 * @file test_cue_scenarios.c
 * @brief Closed-loop scenarios of the tactile cues of the active inceptors: the three lanes fly
 *        the helicopter model (sim/world.c) and drive the inceptor-cue output of their HAL; the
 *        simulator's controller feedback (sim/pad_*.c) turns the voted cue into rumble and
 *        trigger effects. Run from tests/scenarios/test_scenarios.c.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "commands.h"
#include "fcs_cue_params.h"
#include "fcs_engine_params.h"
#include "fcs_envelope_params.h"
#include "fcs_health_params.h"
#include "fcs_internal.h"
#include "pad.h"
#include "pad_sim.h"
#include "ut.h"
#include "world.h"

#define R2D (180.0 / 3.14159265358979323846)

static world_t W;

static void run(double s)
{
    uint64_t n = (uint64_t)(s * WORLD_STEPS_PER_S + 0.5);
    while (n-- > 0u) {
        world_step(&W);
        sim_tick(&W);
    }
}

static bool released(void)
{
    int k;
    for (k = 0; k < 100 && W.hold; k++) run(0.1);
    return !W.hold;
}

/** The cue lane A writes to its inceptor-feel hardware (the vote of the lanes). */
static const hal_inceptor_cue_t *cue(void)
{
    return &W.lane[0].io.cue;
}

/** Vertical speed the lever commands above the hold detent, m/s (lever schedule). */
static double lever_climb(double lever)
{
    double top = FCS_LEVER_DETENT_POS + FCS_LEVER_DETENT;
    return (lever - top) / (1.0 - top) * FCS_LEVER_CLIMB_MAX;
}

/** Lever position for a climb rate (inverse of lever_climb), limited to 0..1. */
static double lever_of_climb(double vc)
{
    double top = FCS_LEVER_DETENT_POS + FCS_LEVER_DETENT;
    double v = top + vc / FCS_LEVER_CLIMB_MAX * (1.0 - top);
    return (v < 0.0) ? 0.0 : ((v > 1.0) ? 1.0 : v);
}

/** One-engine-inoperative torque limit of the engine control (P1), %. */
#define OEI_TQ_LIMIT ((double)FCS_ENG_OEI_TQ_MAX)

static double nr(void)
{
    return heli_nr(&W.heli);
}

/** Rotor speed of the ROTOR LOW warning in flight with power on, % (fcs_health.c, the power-on
    minimum of the type certificate). */
#define NR_ROTOR_LOW ((double)HLT_NR_LOW)
/** Normal rotor-speed band, %: from the low-rotor shaker onset (CUE_NR_ONSET, 97 %) to as far
    above 100 % (HLR-FCS-201). Inside it no rotor-speed cue or alert is given. */
#define NR_BAND_LO ((double)CUE_NR_ONSET)
#define NR_BAND_HI (200.0 - (double)CUE_NR_ONSET)
/** Time from the lever reaching the detent to rotor speed back in the normal band, s
    (HLR-FCS-201; see the rationale there). */
#define NR_SETTLE_S 5.0
/** Height the aircraft may lose after the lever is back in the detent, m (HLR-FCS-200). */
#define DETENT_SINK_MAX 5.0

/** Put the lever in the hold detent. */
static bool lever_detent(void)
{
    char cmd[48];
    (void)snprintf(cmd, sizeof(cmd), "in 0 0 %.3f 0", (double)FCS_LEVER_DETENT_POS);
    return sim_command(&W, cmd);
}

/** Lever beyond the soft stop on a hot and high day: the climb stops at the engines' first limit,
    the rotor droops and the shaker warns; back in the detent the aircraft holds its height and the
    rotor recovers; at sea level the stop is near the top of the lever travel in the hover and
    the lever climbs as asked.
    With the Arrius 2B2 limits of the type certificate (take-off N1 100 %, TOT 897 deg C) the
    engine fitted to the rating data reaches TOT first on a hot day (N1 99.6 % at TOT 897 deg C
    at ISA + 31), as turboshafts do, so the hot and high stop is at the TOT limit; the N1 source
    is checked in tests/unit/test_cue.c. 30 deg C at 2500 m (ISA + 31) is at the hover ceiling at
    2700 kg (the type's data give 4750 ft at 2910 kg and ISA + 20), so the case runs with 150 kg
    less fuel (2550 kg), where the hover keeps about 8 % of power. */
/* @verifies HLR-FCS-190 HLR-FCS-191 HLR-FCS-193 HLR-FCS-194 HLR-FCS-195 HLR-HAL-050 HLR-FCS-200 */
static void s_cue_power_limit_climb(void)
{
    double stop0, climb_max = -1e9, tot_max = 0.0, n1_max = 0.0, stop_max = 0.0;
    bool nr_low_cue = false;
    double h_ret, h_min = 1e9, low_last = 0.0, nr_lo = 1e9, nr_hi = 0.0;
    int k;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "env temp 30"));
    UT_ASSERT(sim_command(&W, "env elev 2500"));
    UT_ASSERT(sim_command(&W, "env fuel 410"));
    UT_ASSERT(sim_command(&W, "start air height=60"));
    UT_ASSERT(released());
    run(6.0);
    stop0 = cue()->coll_stop;
    UT_EQ(cue()->valid, true);
    UT_EQ(cue()->stop_src, HAL_CUE_STOP_TOT);
    UT_NEAR(cue()->coll_detent, FCS_LEVER_DETENT_POS, 1e-6);
    UT_ASSERT(stop0 > FCS_LEVER_DETENT_POS + FCS_LEVER_DETENT && stop0 < 0.85);
    UT_ASSERT(W.lane[0].io.cue_rejects == 0u);
    /* the pilot pulls through the soft stop */
    UT_ASSERT(sim_command(&W, "in 0 0 0.9 0"));
    for (k = 0; k < 80; k++) {
        run(0.1);
        if (k >= 30) {
            climb_max = fmax(climb_max, -W.heli.vel_ned[2]);
            stop_max = fmax(stop_max, cue()->coll_stop);
        }
        tot_max = fmax(tot_max, fmax(W.heli.eng[0].tot, W.heli.eng[1].tot));
        n1_max = fmax(n1_max, fmax(W.heli.eng[0].n1, W.heli.eng[1].n1));
        nr_low_cue = nr_low_cue || ((cue()->shaker_src & HAL_CUE_SRC_NR_LOW) != 0u);
    }
    printf("    30 deg C at 2500 m, 2550 kg: soft stop %.2f in the hover (TOT); lever 0.90 asks %.1f m/s, "
           "gets %.1f m/s, N1 %.1f %%, TOT %.0f deg C, NR %.1f %%\n", stop0, lever_climb(0.9),
           climb_max, n1_max, tot_max, nr());
    UT_ASSERT(stop_max < 0.9);                         /* the lever stays beyond the stop */
    UT_ASSERT(climb_max < lever_climb(0.9) - 2.0);     /* the power is not there */
    UT_ASSERT(tot_max > FCS_ENG_AEO_TOT_MAX - 5.0);    /* at the TOT limit ... */
    UT_ASSERT(tot_max < FCS_ENG_AEO_TOT_MAX + 2.0);    /* ... held there by the engine control */
    UT_ASSERT(n1_max < FCS_ENG_AEO_N1_MAX + 0.5);      /* N1 at its limit too, 0.4 % after the TOT */
    UT_ASSERT(nr_low_cue); /* rotor droop warned (the droop protection then holds the rotor) */
    UT_ASSERT(!W.heli.crashed);

    /* Back to the detent: the aircraft holds its height and the rotor comes back above ROTOR LOW
       (the bottom of the normal band) in time and stays. Before HLR-FCS-200 the heave integrator
       ran down to flat pitch: at 35 deg C and 2500 m the aircraft sank 74 m and the rotor stayed
       at 90..95 % for 35 s (earlier model). */
    h_ret = heli_height(&W.heli);
    UT_ASSERT(lever_detent());
    for (k = 1; k <= 300; k++) {
        run(0.1);
        h_min = fmin(h_min, heli_height(&W.heli));
        if (nr() < NR_ROTOR_LOW) {
            low_last = 0.1 * k;
        }
        if (k > 150) {
            nr_lo = fmin(nr_lo, nr());
            nr_hi = fmax(nr_hi, nr());
        }
    }
    printf("    back in the detent at %.0f m: lowest %.1f m, NR below %.0f %% until %.1f s, "
           "then %.1f..%.1f %%\n", h_ret, h_min, NR_ROTOR_LOW, low_last, nr_lo, nr_hi);
    UT_ASSERT(h_min > h_ret - DETENT_SINK_MAX);   /* no sink back toward the ground */
    UT_ASSERT(low_last <= NR_SETTLE_S);           /* the rotor recovers ... */
    UT_ASSERT(nr_lo >= NR_ROTOR_LOW);             /* ... and stays above ROTOR LOW */
    UT_ASSERT(nr_hi - nr_lo < 1.5);               /* no rotor-speed limit cycle */
    UT_ASSERT(!W.heli.crashed);

    /* sea level, ISA: the stop near the top of the travel in the hover, and a lever that asks a
       climb within the all-engines torque limit climbs as asked. The hover takes 66 % torque and a
       5.5 m/s vertical climb at 2700 kg the whole limit (2 x 78 % of 410.7 kW, type certificate),
       less than the 7.5 m/s of the lever's top, so the lever asks 2.5 m/s; in the steady climb the
       stop is back near the top of the travel. */
    UT_ASSERT(sim_command(&W, "env reset"));
    UT_ASSERT(sim_command(&W, "start air height=60"));
    UT_ASSERT(released());
    run(4.0);
    UT_ASSERT(cue()->coll_stop > 0.9);
    UT_EQ(cue()->stop_src, HAL_CUE_STOP_TORQUE);
    UT_ASSERT(sim_command(&W, "in 0 0 0.7 0"));
    run(8.0);
    printf("    sea level: lever 0.70 asks %.1f m/s, gets %.1f m/s; soft stop %.2f, torque %.1f %%\n",
           lever_climb(0.7), -W.heli.vel_ned[2], (double)cue()->coll_stop, W.heli.eng[0].torque);
    UT_ASSERT(-W.heli.vel_ned[2] > lever_climb(0.7) - 0.5);
    UT_ASSERT(cue()->coll_stop > 0.9);
}

/** "env preset hot_high" (30 deg C, 2000 m, 3 m/s wind): from a 60 m hover the pilot pulls the
    lever to the top, through the soft stop, and back to the detent, once briefly and once for
    longer. Rotor speed is back in the normal band within NR_SETTLE_S and stays in it, the
    low-rotor shaker stops and the aircraft does not sink. Before HLR-FCS-200 the brief pull cost
    46 m of height and left the rotor below 97 % for 9.5 s. */
/* @verifies HLR-FCS-200 HLR-FCS-201 HLR-FCS-191 HLR-FCS-194 */
static void s_cue_pull_through_stop_nr_settles(void)
{
    static const double pulls[] = { 0.5, 3.5 }; /* s at the top of the lever */
    unsigned p;
    int k;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "env preset hot_high"));
    UT_ASSERT(sim_command(&W, "start air height=60"));
    UT_ASSERT(released());
    run(10.0);
    for (p = 0; p < 2u; p++) {
        double stop = 1.0, h_ret, h_min = 1e9, nr_min = 1e9, out_last = 0.0, tq_max = 0.0;
        double lo = 1e9, hi = 0.0;
        UT_ASSERT(nr() > NR_BAND_LO && nr() < NR_BAND_HI); /* governed before the pull */
        UT_ASSERT(sim_command(&W, "in 0 0 1 0"));
        for (k = 0; k < (int)(pulls[p] * 10.0 + 0.5); k++) {
            run(0.1);
            nr_min = fmin(nr_min, nr());
            stop = fmin(stop, cue()->coll_stop);
            tq_max = fmax(tq_max, fmax(W.heli.eng[0].torque, W.heli.eng[1].torque));
        }
        h_ret = heli_height(&W.heli);
        UT_ASSERT(lever_detent());
        for (k = 1; k <= 300; k++) {
            run(0.1);
            nr_min = fmin(nr_min, nr());
            h_min = fmin(h_min, heli_height(&W.heli));
            if ((nr() < NR_BAND_LO) || (nr() > NR_BAND_HI)) {
                out_last = 0.1 * k;
            }
            if (k > 200) {
                lo = fmin(lo, nr());
                hi = fmax(hi, nr());
            }
        }
        printf("    pull %.1f s through the stop at %.2f: NR down to %.1f %%, back in %.0f..%.0f %% "
               "%.1f s after the detent, last 10 s %.1f..%.1f %%; height %.1f m at the detent, "
               "lowest %.1f m\n", pulls[p], stop, nr_min, NR_BAND_LO, NR_BAND_HI, out_last, lo, hi,
               h_ret, h_min);
        UT_ASSERT(stop < 0.95);                         /* the lever went through the stop */
        UT_ASSERT(tq_max > FCS_ENG_AEO_TQ_MAX - 1.0);   /* the pull reached the torque limit */
        UT_ASSERT(out_last <= NR_SETTLE_S);             /* settled in the band in time ... */
        UT_ASSERT(lo > 99.0 && hi < 101.0);             /* ... and governed at the end */
        UT_ASSERT(h_min > h_ret - DETENT_SINK_MAX);     /* the detent holds the height */
        UT_ASSERT((cue()->shaker_src & HAL_CUE_SRC_NR_LOW) == 0u);
        UT_ASSERT(!W.heli.crashed);
    }
}

/** Full cyclic in a cruise turn: the shaker runs at the NORMAL-law bank limit, on the controller
    as a rattle of the light motor and vibrating triggers, and stops when the bank comes off. */
/* @verifies HLR-FCS-190 HLR-FCS-194 HLR-FCS-195 HLR-HAL-050 */
static void s_cue_bank_shaker(void)
{
    pad_haptics_t h;
    pad_settings_t s;
    pad_hin_t in;
    pad_hout_t o;
    double bank = 0.0, shake = 0.0, hi = 0.0;
    bool vibrate = false;
    int k;
    pad_settings_default(&s);
    pad_haptics_reset(&h);
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start air height=300 speed=50 hdg=90"));
    UT_ASSERT(released());
    run(3.0);
    UT_NEAR(cue()->shaker, 0.0, 1e-6);
    UT_ASSERT(sim_command(&W, "in 0 1 0.5 0"));
    for (k = 0; k < 400; k++) {
        run(0.01);
        bank = fmax(bank, fabs(W.heli.phi) * R2D);
        if ((cue()->shaker_src & HAL_CUE_SRC_BANK) != 0u) {
            shake = fmax(shake, cue()->shaker);
        }
        pad_sim_inputs(&W, &in);
        pad_sim_cue(&W, &in.cue);
        pad_haptics_step(&h, &s, &in, 0.01, &o);
        hi = fmax(hi, o.hi);
        vibrate = vibrate || (o.trig[0].data[0] == PAD_TRIG_MODE_VIBRATION);
    }
    printf("    full cyclic at 50 m/s: bank %.1f deg (NORMAL law limit %.0f), shaker %.2f, light motor %.2f\n",
           bank, (double)(FCS_ENV_PHI_LIM_FWD * R2D), shake, hi);
    UT_ASSERT(bank > CUE_ENV_ONSET * FCS_ENV_PHI_LIM_FWD * R2D);
    UT_ASSERT(shake > 0.5);
    UT_ASSERT(hi >= PAD_SHAKER_HI * s.intensity);
    UT_ASSERT(vibrate);
    UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
    run(6.0);
    UT_ASSERT(fabs(W.heli.phi) * R2D < 10.0);
    UT_NEAR(cue()->shaker, 0.0, 1e-6);
    UT_ASSERT(!W.heli.crashed);
}

/** An engine fails in the hover: the soft stop comes down from beyond the lever travel to the
    one-engine-inoperative torque limit, below which the remaining engine flies. At 2700 kg the
    hover out of ground effect on one engine takes 127.5 % torque, the 30-second OEI limit itself
    (128 %, type certificate), with the rotor drooping to 97 %: no margin is left for the stop to
    be placed in. The case flies with 300 kg of fuel (2440 kg), where the OEI hover takes 116 %. */
/* @verifies HLR-FCS-190 HLR-FCS-191 HLR-FCS-192 HLR-FCS-195 HLR-HAL-050 */
static void s_cue_oei_soft_stop(void)
{
    double stop_aeo, tq;
    bool oei_seen = false;
    int k;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "env fuel 300"));
    UT_ASSERT(sim_command(&W, "start air height=60"));
    UT_ASSERT(released());
    run(4.0);
    stop_aeo = cue()->coll_stop;
    UT_NEAR(stop_aeo, 1.0, 1e-6);
    UT_EQ(cue()->oei, false);
    UT_ASSERT(sim_command(&W, "fault eng 2 flameout"));
    for (k = 0; k < 100; k++) {
        run(0.1);
        oei_seen = oei_seen || cue()->oei;
    }
    tq = W.heli.eng[0].torque;
    printf("    engine 2 out in the hover: soft stop %.2f -> %.2f (%s), engine 1 torque %.1f %%\n", stop_aeo,
           (double)cue()->coll_stop, cue()->stop_src == HAL_CUE_STOP_TORQUE ? "torque" : "other", tq);
    UT_ASSERT(oei_seen);
    UT_EQ(cue()->oei, true);
    UT_EQ(cue()->stop_src, HAL_CUE_STOP_TORQUE);
    /* the remaining engine is above its all-engines limit: a stop against that limit would be
     * far below the detent; against the OEI limit it is where the climb uses the torque left
     * to that limit */
    UT_ASSERT(tq > FCS_ENG_AEO_TQ_MAX);
    UT_ASSERT(tq < OEI_TQ_LIMIT);
    UT_ASSERT(cue()->coll_stop < stop_aeo - 0.1);
    UT_ASSERT(cue()->coll_stop > FCS_LEVER_DETENT_POS - FCS_LEVER_DETENT);
    {
        double excess = (OEI_TQ_LIMIT - tq) * CUE_W_PER_TQ * nr() / CUE_NR_REF;
        double expect = lever_of_climb(-W.heli.vel_ned[2] + CUE_K_CLIMB_HOVER * excess / CUE_WEIGHT_N);
        printf("    expected from the torque left to the OEI limit: %.2f\n", expect);
        UT_NEAR(cue()->coll_stop, expect, 0.05);
    }
    UT_ASSERT(!W.heli.crashed);
    UT_ASSERT(sim_command(&W, "fault clear"));
}

void suite_cue_scenarios(void);
void suite_cue_scenarios(void)
{
    static const ut_case_t cases[] = {
        { "tactile cue: soft stop at the TOT limit in a hot and high climb", s_cue_power_limit_climb },
        { "hot and high: pull through the soft stop and back, rotor speed settles",
          s_cue_pull_through_stop_nr_settles },
        { "tactile cue: shaker at the bank limit, on the controller", s_cue_bank_shaker },
        { "tactile cue: soft stop moves to the OEI limit", s_cue_oei_soft_stop },
    };
    (void)ut_run("Tactile cue scenarios", cases, UT_COUNT(cases));
}
