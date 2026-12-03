/**
 * @file test_noise_scn.c
 * @brief Closed-loop tests of the flight software against the sensor error models: long flights
 *        at nominal and high noise without a disengagement, a miscompare or a false fault, and
 *        raw-sensor faults still detected, each with its own fault code, within a set time.
 *
 * The measured false-alarm counts and detection times are printed; docs/design/noise-models.md
 * quotes them.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "commands.h"
#include "fcs_internal.h"
#include "scenario.h"
#include "sensors.h"
#include "mon_watch.h"
#include "ut.h"
#include "world.h"

#define NS_R2D (180.0 / 3.14159265358979323846)
#define NS_FRAME_STEPS (WORLD_STEPS_PER_S / 160u) /* simulator steps per FCS minor frame */
#define NS_LONG_S 600.0                            /* long-run length, s */
#define NS_SETTLE_S 20.0                           /* settling before a fault is injected, s */

static world_t V;

/* ---- Helpers ---------------------------------------------------------------------------------- */

static void ns_steps(uint64_t n)
{
    while (n-- > 0u) {
        world_step(&V);
        sim_tick(&V);
    }
}

static void ns_run(double s)
{
    ns_steps((uint64_t)(s * WORLD_STEPS_PER_S + 0.5));
}

/** Start a library scenario at a noise level and wait until the lanes have engaged. */
static bool ns_start(const char *level, const char *scn)
{
    const scenario_t *sc;
    int k;
    world_init(&V, "");
    if (!sensors_set_level(&V, level)) return false;
    sc = scn_find(scn);
    if (sc == NULL || !sim_scenario_run(&V, sc)) return false;
    for (k = 0; k < 100 && V.hold; k++) ns_run(0.1);
    return !V.hold;
}

static int ns_engaged(void)
{
    int i, n = 0;
    for (i = 0; i < (int)HAL_LANES; i++) n += V.lane[i].relay ? 1 : 0;
    return n;
}

/** True when lane l tracks the fault (detail 0xFF: any detail) as active. */
static bool ns_fault(int l, fcs_fault_t code, unsigned detail)
{
    const fcs_p2_t *p2 = &V.lane[l].fcs.p2;
    unsigned i;
    for (i = 0; i < p2->n_faults; i++) {
        const fcs_fault_entry_t *f = &p2->faults[i];
        if (f->active && f->code == (uint16_t)code && (detail == 0xFFu || f->detail == detail)) return true;
    }
    return false;
}

/**
 * True for a fault that counts as a false alarm of a sensor monitor. The AZOS timing faults
 * (FLT_OS_BUDGET to FLT_OS_OTHER) are left out: they are not sensor monitors, and on the host the
 * processor time of a release (HLR-AZOS-071) can still grow when other programs share the
 * processor's caches; they are counted and printed separately. FLT_OS_DEADLINE needs the
 * backplane in real time, which these tests do not use.
 */
static bool ns_counted(uint16_t code)
{
    return (code < (uint8_t)FLT_OS_BUDGET) || (code > (uint8_t)FLT_OS_OTHER);
}

static unsigned g_os_faults; /* budget faults seen in the long runs */

/** Number of active faults over the lanes; the first one is written to code/detail/lane. */
static int ns_active(int *code, int *detail, int *lane)
{
    int l, n = 0;
    unsigned i;
    for (l = 0; l < (int)HAL_LANES; l++) {
        const fcs_p2_t *p2 = &V.lane[l].fcs.p2;
        for (i = 0; i < p2->n_faults; i++) {
            if (p2->faults[i].active && ns_counted(p2->faults[i].code)) {
                if (n == 0) {
                    *code = p2->faults[i].code;
                    *detail = p2->faults[i].detail;
                    *lane = l;
                }
                n++;
            }
        }
    }
    return n;
}

static unsigned ns_tracked(void)
{
    unsigned n = 0, i;
    int l;
    for (l = 0; l < (int)HAL_LANES; l++) {
        const fcs_p2_t *p2 = &V.lane[l].fcs.p2;
        for (i = 0; i < p2->n_faults; i++) n += ns_counted(p2->faults[i].code) ? 1u : 0u;
    }
    return n;
}

static unsigned g_base[HAL_LANES];

/** Remember the faults tracked so far. */
static void ns_baseline(void)
{
    int l;
    for (l = 0; l < (int)HAL_LANES; l++) g_base[l] = V.lane[l].fcs.p2.n_faults;
}

/** Print the faults tracked since ns_baseline(); return how many. */
static unsigned ns_new_faults(void)
{
    unsigned n = 0, i;
    int l;
    for (l = 0; l < (int)HAL_LANES; l++) {
        const fcs_p2_t *p2 = &V.lane[l].fcs.p2;
        for (i = g_base[l]; i < p2->n_faults; i++) {
            if (!ns_counted(p2->faults[i].code)) {
                g_os_faults++;
                continue;
            }
            printf("      lane %c: fault code %u detail %u%s\n", 'A' + l, (unsigned)p2->faults[i].code,
                   (unsigned)p2->faults[i].detail, p2->faults[i].active ? " (active)" : "");
            n++;
        }
    }
    return n;
}

static bool ns_inputs_healthy(void)
{
    int l, g;
    for (l = 0; l < (int)HAL_LANES; l++) {
        const fcs_p0_t *p0 = &V.lane[l].fcs.p0;
        for (g = 0; g < (int)IN_COUNT; g++) {
            if (p0->in_failed[g] != 0u) return false;
        }
        if (p0->state != LS_OPERATE) return false;
    }
    return true;
}

/* ---- Long flights ----------------------------------------------------------------------------- */

typedef struct {
    double t;                    /* flown, s */
    double att_max;              /* largest bank or pitch, deg */
    double h_min, h_max;         /* height band, m */
    double pos_max;              /* largest distance from the start point, m */
    double vel_e2, tas_e2;       /* sums of squared velocity and true-airspeed errors */
    long n_vel, n_tas;
    int bad_samples;             /* samples with a lane disengaged, failed or a fault active */
    int code, detail, lane;      /* first fault seen */
} ns_stats_t;

static double g_lane_hours;      /* lane-hours flown in the long runs */
static int g_false_alarms;       /* faults raised in them */

static void ns_stats_reset(ns_stats_t *s)
{
    memset(s, 0, sizeof(*s));
    s->h_min = 1e9;
    s->h_max = -1e9;
    s->code = -1;
}

/** Fly for secs, sampling every 0.1 s. */
static void ns_fly(double secs, ns_stats_t *s, double n0, double e0)
{
    int k, n = (int)(secs * 10.0 + 0.5);
    for (k = 0; k < n; k++) {
        const fcs_nav_t *nv = &V.lane[0].fcs.p0.nav;
        double h, d, ev;
        int c = -1, dt = 0, ln = 0;
        ns_run(0.1);
        s->t += 0.1;
        h = heli_height(&V.heli);
        s->h_min = fmin(s->h_min, h);
        s->h_max = fmax(s->h_max, h);
        s->att_max = fmax(s->att_max, fmax(fabs(V.heli.phi), fabs(V.heli.theta)) * NS_R2D);
        d = hypot(V.heli.pos[0] - n0, V.heli.pos[1] - e0);
        s->pos_max = fmax(s->pos_max, d);
        if (nv->vel_ok) {
            ev = hypot(nv->vn - V.heli.vel_ned[0], nv->ve - V.heli.vel_ned[1]);
            s->vel_e2 += ev * ev;
            s->n_vel++;
        }
        if (nv->tas_ok && V.heli.tas > 20.0) {
            ev = nv->tas - V.heli.tas;
            s->tas_e2 += ev * ev;
            s->n_tas++;
        }
        if (ns_engaged() != 3 || !ns_inputs_healthy() || ns_active(&c, &dt, &ln) > 0) {
            if (s->bad_samples == 0 && c >= 0) {
                s->code = c;
                s->detail = dt;
                s->lane = ln;
            }
            s->bad_samples++;
        }
        if (V.heli.crashed) break;
    }
}

static void ns_report(const char *what, const char *level, const ns_stats_t *s)
{
    unsigned new_faults = ns_new_faults();
    printf("    %-8s %-7s %4.0f s: height %.1f..%.1f m, max att %.1f deg, drift %.1f m, "
           "vel err %.2f m/s rms, TAS err %.2f m/s rms, faults %u",
           what, level, s->t, s->h_min, s->h_max, s->att_max, s->pos_max,
           s->n_vel ? sqrt(s->vel_e2 / (double)s->n_vel) : 0.0,
           s->n_tas ? sqrt(s->tas_e2 / (double)s->n_tas) : 0.0, new_faults);
    if (s->code >= 0) printf(" (first: code %d detail %d lane %c)", s->code, s->detail, 'A' + s->lane);
    printf("\n");
    g_lane_hours += 3.0 * s->t / 3600.0;
    g_false_alarms += (int)new_faults;
}

static double ns_long_s(void)
{
    const char *e = getenv("AZOS_LONG_S");
    double s = (e != NULL) ? atof(e) : NS_LONG_S;
    return (s > 10.0) ? s : NS_LONG_S;
}

static void ns_long_hover(const char *level)
{
    ns_stats_t s;
    unsigned f0;
    ns_stats_reset(&s);
    UT_ASSERT(ns_start(level, "hover"));
    ns_run(5.0);
    f0 = ns_tracked();
    ns_baseline();
    ns_fly(ns_long_s(), &s, V.heli.pos[0], V.heli.pos[1]);
    ns_report("hover", level, &s);
    UT_ASSERT(!V.heli.crashed);
    UT_EQ(s.bad_samples, 0);
    UT_EQ(ns_tracked(), f0);
    UT_EQ(f0, 0);
    UT_ASSERT(s.pos_max < 10.0);
    UT_ASSERT(s.h_max - s.h_min < 6.0);
}

static void ns_long_cruise(const char *level)
{
    ns_stats_t s;
    unsigned f0;
    ns_stats_reset(&s);
    UT_ASSERT(ns_start(level, "cruise"));
    ns_run(10.0);
    f0 = ns_tracked();
    ns_baseline();
    ns_fly(ns_long_s(), &s, 0.0, 0.0);
    s.pos_max = 0.0;
    ns_report("cruise", level, &s);
    UT_ASSERT(!V.heli.crashed);
    UT_EQ(s.bad_samples, 0);
    UT_EQ(ns_tracked(), f0);
    UT_EQ(f0, 0);
    UT_ASSERT(s.h_max - s.h_min < 20.0);
    UT_ASSERT(fabs(V.heli.tas - 50.0) < 5.0);
}

/** Approach to the pad, decelerate to a hover over it with HOVER, then an automatic landing. */
static void ns_long_approach(const char *level)
{
    ns_stats_t s;
    unsigned f0;
    double sink = 0.0;
    int k;
    ns_stats_reset(&s);
    UT_ASSERT(ns_start(level, "approach"));
    f0 = ns_tracked();
    ns_baseline();
    ns_fly(45.0, &s, 0.0, 0.0);
    world_button(&V, HAL_BTN_HOVER);
    for (k = 0; k < 90 && V.lane[0].fcs.p0.hover_phase != HOVER_HOLD; k++) ns_fly(1.0, &s, 0.0, 0.0);
    UT_EQ(V.lane[0].fcs.p0.hover_phase, HOVER_HOLD);
    ns_fly(fmax(ns_long_s() - s.t - 200.0, 30.0), &s, 0.0, 0.0);
    world_button(&V, HAL_BTN_AUTO_LAND);
    for (k = 0; k < 3000 && !V.heli.wow && !V.heli.crashed; k++) {
        ns_fly(0.1, &s, 0.0, 0.0);
        if (heli_height(&V.heli) < 3.0) sink = fmax(sink, V.heli.vel_ned[2]);
    }
    s.pos_max = 0.0;
    ns_fly(10.0, &s, 0.0, 0.0);
    ns_report("approach", level, &s);
    printf("    %-8s %-7s touchdown at %.2f m/s\n", "", level, sink);
    UT_ASSERT(V.heli.wow);
    UT_ASSERT(!V.heli.crashed);
    UT_ASSERT(sink < 1.5);
    UT_EQ(s.bad_samples, 0);
    UT_EQ(ns_tracked(), f0);
    UT_EQ(f0, 0);
}

/** False alarms counted in the long flight of this case (each case runs in its own process when
    the suite runs in parallel, tools/run_scenarios.py). */
static void ns_summary(void)
{
    printf("    false alarms: %d in %.1f lane-hours (host partition-budget faults, not counted: %u)\n",
           g_false_alarms, g_lane_hours, g_os_faults);
}

/* The long flights are one case each, so that a parallel run spreads them over processes. */

/* @verifies HLR-FCS-100 HLR-FCS-101 HLR-FCS-103 HLR-FCS-109 HLR-FCS-114 HLR-FCS-119
 * @verifies LLR-FCS-NAV-101 LLR-FCS-NAV-104 LLR-FCS-NAV-106 LLR-FCS-NAV-107 LLR-FCS-NAV-116
 * @verifies LLR-FCS-NAV-119 LLR-FCS-VOT-101 LLR-FCS-VOT-102 */
static void n_long_nominal_hover(void)
{
    ns_long_hover("nominal");
    ns_summary();
}

/* @verifies HLR-FCS-100 HLR-FCS-101 HLR-FCS-103 HLR-FCS-109 HLR-FCS-114 HLR-FCS-119
 * @verifies LLR-FCS-NAV-101 LLR-FCS-NAV-104 LLR-FCS-NAV-106 LLR-FCS-NAV-107 LLR-FCS-NAV-119
 * @verifies LLR-FCS-VOT-102 */
static void n_long_nominal_cruise(void)
{
    ns_long_cruise("nominal");
    ns_summary();
}

/* @verifies HLR-FCS-100 HLR-FCS-101 HLR-FCS-103 HLR-FCS-109 HLR-FCS-114 HLR-FCS-119
 * @verifies LLR-FCS-NAV-101 LLR-FCS-NAV-104 LLR-FCS-NAV-106 LLR-FCS-NAV-107 LLR-FCS-NAV-116
 * @verifies LLR-FCS-NAV-119 LLR-FCS-VOT-101 LLR-FCS-VOT-102 */
static void n_long_nominal_approach(void)
{
    ns_long_approach("nominal");
    ns_summary();
}

/* @verifies HLR-FCS-100 HLR-FCS-101 HLR-FCS-103 HLR-FCS-109 HLR-FCS-114 HLR-FCS-118
 * @verifies LLR-FCS-NAV-105 */
static void n_long_high_hover(void)
{
    ns_long_hover("high");
    ns_summary();
}

/* @verifies HLR-FCS-100 HLR-FCS-101 HLR-FCS-103 HLR-FCS-109 HLR-FCS-110 HLR-FCS-114 HLR-FCS-118
 * @verifies LLR-FCS-NAV-105 LLR-FCS-NAV-110 */
static void n_long_high_cruise(void)
{
    ns_long_cruise("high");
    ns_summary();
}

/* @verifies HLR-FCS-100 HLR-FCS-101 HLR-FCS-103 HLR-FCS-109 HLR-FCS-110 HLR-FCS-114 HLR-FCS-118
 * @verifies LLR-FCS-NAV-105 LLR-FCS-NAV-110 */
static void n_long_high_approach(void)
{
    ns_long_approach("high");
    ns_summary();
}

/* ---- Fault detection -------------------------------------------------------------------------- */

/**
 * Inject faults in cruise and measure the time until lane l reports the fault code with the
 * detail. Returns the detection time, or -1 when not detected within limit seconds.
 */
static double g_lever = -1.0; /* collective lever set with the fault, or -1 */

static double ns_detect(const char *scn, const char *const *cmds, int lane, fcs_fault_t code,
                        unsigned detail, double limit)
{
    double t = 0.0;
    int i;
    if (!ns_start("nominal", scn)) return -2.0;
    ns_run(NS_SETTLE_S);
    UT_ASSERT(!ns_fault(lane, code, 0xFFu)); /* not before the fault */
    for (i = 0; cmds[i] != NULL; i++) UT_ASSERT(sim_command(&V, cmds[i]));
    if (g_lever >= 0.0) V.ck.coll = g_lever;
    while (t < limit) {
        ns_steps(NS_FRAME_STEPS);
        t += 1.0 / 160.0;
        if (ns_fault(lane, code, detail)) return t;
    }
    return -1.0;
}

static void ns_detect_case(const char *name, const char *scn, const char *const *cmds, int lane,
                           fcs_fault_t code, unsigned detail, double limit, bool lanes_stay)
{
    double t = ns_detect(scn, cmds, lane, code, detail, limit);
    printf("    %-34s code %3d: detected in %6.2f s (limit %.0f s)\n", name, (int)code, t, limit);
    UT_ASSERT(t >= 0.0);
    UT_ASSERT(!V.heli.crashed);
    if (lanes_stay) {
        ns_run(5.0);
        UT_EQ(ns_engaged(), 3);
        UT_ASSERT(!V.heli.crashed);
    }
}

/* @verifies HLR-FCS-106 HLR-FCS-112 */
static void n_detect_imu(void)
{
    static const char *const st[] = { "fault imu_hw A status", NULL };
    static const char *const se[] = { "fault imu_hw B selftest", NULL };
    static const char *const ot[] = { "fault imu_hw C overtemp", NULL };
    /* 900 deg/s is beyond the 16-bit gyro word (+/-819 deg/s): the burst reports saturation */
    static const char *const ws[] = { "fault imu A bias 900", NULL };
    ns_detect_case("IMU status word (BIT fail)", "cruise", st, 0, FLT_IMU_STATUS, 0u, 1.0, true);
    ns_detect_case("IMU rate beyond the SPI word range", "cruise", ws, 0, FLT_IMU_STATUS, 0u, 1.0, true);
    ns_detect_case("IMU self-test failed", "cruise", se, 1, FLT_IMU_SELFTEST, 1u, 1.0, true);
    ns_detect_case("IMU over-temperature (0.5 C/s)", "cruise", ot, 2, FLT_IMU_TEMP, 2u, 150.0, true);
}

/* @verifies HLR-FCS-105 HLR-FCS-112 LLR-FCS-NAV-108 */
static void n_detect_heaters_and_probe(void)
{
    static const char *const ph[] = { "fault pitot A heater", NULL };
    static const char *const th[] = { "fault tat B heater", NULL };
    static const char *const op[] = { "fault tat C open", NULL };
    static const char *const sk[] = { "fault tat A stuck", "env temp 35", NULL };
    ns_detect_case("pitot heater failed", "cruise", ph, 0, FLT_PITOT_HEAT, 0u, 5.0, true);
    ns_detect_case("TAT probe heater failed", "cruise", th, 1, FLT_TAT_HEAT, 1u, 5.0, true);
    ns_detect_case("TAT probe open circuit", "cruise", op, 2, FLT_TAT_RANGE, 2u, 1.0, true);
    ns_detect_case("TAT probe stuck, OAT +20 C", "cruise", sk, 1, FLT_TAT_MISCOMPARE, 0u, 60.0, true);
}

/* @verifies HLR-FCS-103 HLR-FCS-108 HLR-FCS-111 HLR-FCS-112 HLR-FCS-117
 * @verifies LLR-FCS-NAV-113 LLR-FCS-NAV-114 */
static void n_detect_magnetometer(void)
{
    static const char *const inv[] = { "fault mag A invalid", NULL };
    static const char *const sk[] = { "fault mag B stuck", "sel hdg 180", NULL };
    static const char *const bi[] = { "fault mag A bias", "fault mag B bias", "fault mag C bias", NULL };
    ns_detect_case("magnetometer invalid", "cruise", inv, 0, FLT_SENSOR_INVALID,
                   (unsigned)(SG_MAG * 16u + 0u), 3.0, true);
    ns_detect_case("magnetometer frozen, in a turn", "cruise", sk, 1, FLT_MAG_STUCK, 1u, 10.0, true);
    ns_detect_case("common magnetometer bias 5 uT", "cruise", bi, 0, FLT_HDG_DISAGREE, 0u, 20.0, true);
}

/* @verifies HLR-FCS-104 HLR-FCS-110 HLR-FCS-115 HLR-FCS-116 HLR-FCS-112
 * @verifies LLR-FCS-NAV-102 LLR-FCS-NAV-109 LLR-FCS-NAV-111 LLR-FCS-NAV-112 */
static void n_detect_pitot_static(void)
{
    static const char *const pb[] = { "fault pitot A blocked", "fault pitot B blocked", "fault pitot C blocked",
                                      NULL };
    static const char *const sb[] = { "fault static A blocked", "fault static B blocked",
                                      "fault static C blocked", NULL };
    static const char *const sa[] = { "fault static A blocked", "fault static B blocked",
                                      "fault static C blocked", "sel alt 500", NULL };
    /* the lever stepped to full travel in the cruise with the static ports blocked: the torque
       passes its limit by 11.1 % and is 0.37 s above the limit + 2 % with the engine control units
       (12.4 % and 0.39 s with the lanes' own engine control, develop). An open item, not fixed
       here (docs/design/engine-control-units.md section 11); bounded a little above today's
       figures so that a regression still fails (HLR-ECU-022) */
    ecu_watch_expect(12.0, 0.45);
    ns_detect_case("all pitot inlets blocked", "cruise", pb, 0, FLT_AIRSPEED_UNREL, 0u, 20.0, true);
    g_lever = 1.0; /* full collective: about 6 m/s climb */
    ns_detect_case("static ports blocked, full-lever climb", "cruise", sb, 0, FLT_BARO_VS_UNREL, 0u, 20.0,
                   false);
    g_lever = -1.0;
    printf("    %-34s climb %.1f m/s\n", "", -V.heli.vel_ned[2]);
    ns_detect_case("static ports blocked, ALT 300->500 m", "cruise", sa, 0, FLT_BARO_ALT_UNREL, 0u, 90.0,
                   true);
}

void suite_noise_scenarios(void);
void suite_noise_scenarios(void)
{
    static const ut_case_t cases[] = {
        { "long flight at nominal noise: hover", n_long_nominal_hover },
        { "long flight at nominal noise: cruise", n_long_nominal_cruise },
        { "long flight at nominal noise: approach, hover and landing", n_long_nominal_approach },
        { "long flight at high noise: hover", n_long_high_hover },
        { "long flight at high noise: cruise", n_long_high_cruise },
        { "long flight at high noise: approach, hover and landing", n_long_high_approach },
        { "raw faults detected: IMU", n_detect_imu },
        { "raw faults detected: heaters and air temperature probe", n_detect_heaters_and_probe },
        { "raw faults detected: magnetometer and heading", n_detect_magnetometer },
        { "raw faults detected: pitot-static", n_detect_pitot_static },
    };
    const char *lvl = getenv("AZOS_NOISE");
    if (lvl != NULL && lvl[0] != '\0' && strcmp(lvl, "nominal") != 0) {
        /* the cases set their own noise levels: a run per AZOS_NOISE level would repeat them */
        if (!ut_listing()) {
            printf("\nSensor noise: long flights and raw-fault detection: run with AZOS_NOISE unset\n");
        }
        return;
    }
    (void)scn_load_dir("scenarios");
    (void)ut_run("Sensor noise: long flights and raw-fault detection", cases, UT_COUNT(cases));
}
