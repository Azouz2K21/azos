/**
 * @file test_radalt_scn.c
 * @brief Closed-loop scenarios of the radar altimeter's range (HLR-FCS-136): the three lanes fly
 *        the helicopter model (sim/world.c) through the top of the radar's range (2500 ft, 762 m)
 *        and back. Above it the radars send no computed data, which is not a failure; a radar
 *        that fails up there, or that has no data low down, is still reported, and so is one
 *        that reads high while low. Run from tests/scenarios/test_scenarios.c.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "commands.h"
#include "fcs_ccdl_params.h"
#include "fcs_health_params.h"
#include "fcs_internal.h"
#include "fcs_nav_params.h"
#include "ut.h"
#include "world.h"

static world_t W;

static void run(double s)
{
    uint64_t n = (uint64_t)(s * WORLD_STEPS_PER_S + 0.5);
    while (n-- > 0u) {
        world_step(&W);
        sim_tick(&W);
    }
}

static bool has_cas(int lane, int c)
{
    const msg_tlm_health_t *h = &W.lane[lane].tlm.health;
    int i;
    for (i = 0; i < h->n_cas && i < (int)FCS_CAS_MAX; i++) {
        if (h->cas[i] == (uint8_t)c) return true;
    }
    return false;
}

/** True when lane l has the fault active (detail 0xFF: any detail). */
static bool fault_on(int l, fcs_fault_t code, unsigned detail)
{
    const fcs_p2_t *p2 = &W.lane[l].fcs.p2;
    unsigned i;
    for (i = 0; i < p2->n_faults; i++) {
        const fcs_fault_entry_t *f = &p2->faults[i];
        if (f->active && f->code == (uint16_t)code && (detail == 0xFFu || f->detail == detail)) return true;
    }
    return false;
}

/** True when lane l has logged the fault at any time (active or not). */
static bool fault_logged(int l, fcs_fault_t code, unsigned detail)
{
    const fcs_p2_t *p2 = &W.lane[l].fcs.p2;
    unsigned i;
    for (i = 0; i < p2->n_faults; i++) {
        const fcs_fault_entry_t *f = &p2->faults[i];
        if (f->code == (uint16_t)code && (detail == 0xFFu || f->detail == detail)) return true;
    }
    return false;
}

/** Detail of the radar altimeter of a lane in a sensor fault. */
static unsigned ra_detail(int lane)
{
    return (unsigned)SG_RADALT * HLT_GROUP_DETAIL + (unsigned)lane;
}

/** Nothing about the radar in any lane: no RADALT FAIL, no SENSOR DEGRADED, no radar sensor fault. */
static bool radar_quiet(void)
{
    int i, j;
    for (i = 0; i < (int)HAL_LANES; i++) {
        if (has_cas(i, CAS_RADALT_FAIL) || has_cas(i, CAS_SENSOR_DEGRADED)) return false;
        for (j = 0; j < (int)HAL_LANES; j++) {
            if (fault_logged(i, FLT_SENSOR_INVALID, ra_detail(j)) || fault_logged(i, FLT_SENSOR, ra_detail(j))) {
                return false;
            }
        }
    }
    return true;
}

/** Every lane's radar altimeter sends no computed data (FCS_CCDL_RA_NCD in its sensor message). */
static bool all_ncd(void)
{
    int i;
    for (i = 0; i < (int)HAL_LANES; i++) {
        if ((W.lane[i].fcs.p0.own_sens.valid & (uint16_t)FCS_CCDL_RA_NCD) == 0u) return false;
    }
    return true;
}

/** Start in the air at 300 m over flat ground (the radar tracks and the ground is learned). */
static void start_low(void)
{
    int k;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start air height=300 speed=40 hdg=90"));
    for (k = 0; k < 100 && W.hold; k++) run(0.1);
    UT_ASSERT(!W.hold);
    run(3.0);
    UT_EQ(W.lane[0].fcs.p0.nav.agl_src, (uint8_t)AGL_RADAR);
    UT_ASSERT(W.lane[0].fcs.p0.nav.gnd_ok);
}

/** Hold an altitude above the start's ground with ALT, until within 20 m of it or tmax s. */
static void go_to(double agl, double tmax)
{
    char cmd[64];
    double t = 0.0;
    (void)snprintf(cmd, sizeof(cmd), "sel alt %.0f", W.env.elev + agl);
    UT_ASSERT(sim_command(&W, cmd));
    UT_ASSERT(sim_command(&W, "btn ap_alt"));
    while (t < tmax && fabs(world_agl(&W) - agl) > 20.0) {
        run(0.5);
        t += 0.5;
    }
}

/**
 * Climb from 300 m to 1000 m above the ground, cruise there for a minute, descend to 100 m. Above
 * the radar's range every lane's radar sends no computed data and nothing is raised; on the way
 * down the radars come back and the height above ground goes back to the radar below 400 m,
 * without a jump.
 * @verifies HLR-FCS-136 HLR-FCS-023 HLR-FCS-134 HLR-HAL-021 LLR-FCS-NAV-136 LLR-FCS-INP-136
 *           LLR-FCS-OUT-136 LLR-FCS-OUT-137 LLR-HAL-BUS-146
 */
static void s_ra_high_cruise(void)
{
    double t, worst = 0.0, top = 0.0;
    bool quiet = true, back = false;
    int i;
    start_low();
    UT_ASSERT(sim_command(&W, "btn ap_spd"));
    UT_ASSERT(sim_command(&W, "btn ap_hdg"));
    go_to(1000.0, 400.0);
    UT_ASSERT(world_agl(&W) > 950.0);
    quiet = quiet && radar_quiet();
    for (t = 0.0; t < 60.0; t += 0.5) {
        run(0.5);
        quiet = quiet && radar_quiet();
    }
    printf("    at %.0f m above the ground: radars %s, height above ground %.0f m (source %u), %s\n",
           world_agl(&W), all_ncd() ? "no computed data" : "tracking", (double)W.lane[0].fcs.p0.nav.agl,
           (unsigned)W.lane[0].fcs.p0.nav.agl_src, quiet ? "nothing raised" : "RAISED");
    UT_ASSERT(all_ncd());
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT(W.lane[i].fcs.p0.nav.ra_oor);
        UT_ASSERT(!W.lane[i].fcs.p0.nav.ra_ok);
        UT_EQ(W.lane[i].fcs.p0.nav.agl_src, (uint8_t)AGL_HELD);
    }
    UT_ASSERT(quiet);

    /* down to 100 m: the radar again below 400 m, no jump of the height above ground */
    {
        char cmd[64];
        (void)snprintf(cmd, sizeof(cmd), "sel alt %.0f", W.env.elev + 100.0);
        UT_ASSERT(sim_command(&W, cmd));
    }
    for (t = 0.0; t < 400.0 && world_agl(&W) > 120.0; t += 0.1) {
        const fcs_nav_t *n = &W.lane[0].fcs.p0.nav;
        double e = fabs((double)n->agl - world_agl(&W));
        run(0.1);
        quiet = quiet && radar_quiet();
        if (n->agl_src == (uint8_t)AGL_RADAR) {
            if (!back) top = world_agl(&W);
            back = true;
        }
        if (e > worst) worst = e;
    }
    printf("    descent: radar height used again from %.0f m; height above ground within %.1f m of the "
           "truth all the way down; %s\n", top, worst, quiet ? "nothing raised" : "RAISED");
    UT_ASSERT(back);
    UT_ASSERT(top <= (double)FNP_RADALT_MAX + 5.0 && top > (double)FNP_RADALT_MAX - 30.0);
    UT_ASSERT(worst < 15.0);
    UT_ASSERT(quiet);
    UT_ASSERT(!all_ncd());
    UT_ASSERT(!W.heli.crashed);
}

/**
 * At 1000 m above the ground a radar that reports a failure is still found: lane B's radar
 * failure is SENSOR DEGRADED (the other two are out of range, the group is usable), the three
 * failed are RADALT FAIL.
 * @verifies HLR-FCS-136 HLR-FCS-103 LLR-FCS-OUT-136 LLR-FCS-OUT-137 LLR-HAL-BUS-146
 */
static void s_ra_fail_high(void)
{
    double t;
    int i;
    start_low();
    go_to(1000.0, 400.0);
    run(5.0);
    UT_ASSERT(all_ncd() && radar_quiet());
    UT_ASSERT(sim_command(&W, "fault radalt B invalid"));
    for (t = 0.0; t < 5.0 && !fault_on(0, FLT_SENSOR_INVALID, ra_detail(1)); t += 0.1) run(0.1);
    run(0.5);
    printf("    lane B's radar failed at %.0f m: found in %.1f s\n", world_agl(&W), t);
    UT_ASSERT(t <= 3.0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT(fault_on(i, FLT_SENSOR_INVALID, ra_detail(1)));
        UT_ASSERT(!fault_on(i, FLT_SENSOR_INVALID, ra_detail(0)) && !fault_on(i, FLT_SENSOR_INVALID, ra_detail(2)));
        UT_ASSERT(has_cas(i, CAS_SENSOR_DEGRADED));
        UT_ASSERT(!has_cas(i, CAS_RADALT_FAIL));
    }
    UT_ASSERT(sim_command(&W, "fault radalt A invalid"));
    UT_ASSERT(sim_command(&W, "fault radalt C invalid"));
    run(3.0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT(has_cas(i, CAS_RADALT_FAIL));
    }
    UT_ASSERT(!W.heli.crashed);
}

/**
 * Low down, a radar without data is failed: at 300 m lane B's radar sends no computed data
 * (bus fault) and is reported in 2 s (the radar's invalid persistence) as SENSOR DEGRADED, the
 * height above ground staying on the other two radars; all three without data is RADALT FAIL.
 * A radar that reads high (+800 m: above the range) with a normal SSM while low is voted out by
 * the other two.
 * @verifies HLR-FCS-136 HLR-FCS-103 HLR-FCS-012 LLR-FCS-NAV-136 LLR-FCS-OUT-136
 */
static void s_ra_no_data_low(void)
{
    double t;
    int i;
    start_low();
    UT_ASSERT(sim_command(&W, "bus ra B ncd"));
    run(0.5);
    UT_ASSERT((W.lane[1].fcs.p0.own_sens.valid & (uint16_t)FCS_CCDL_RA_NCD) != 0u);
    UT_ASSERT(!W.lane[0].fcs.p0.nav.ra_oor);
    for (t = 0.5; t < 6.0 && !fault_on(0, FLT_SENSOR_INVALID, ra_detail(1)); t += 0.1) run(0.1);
    run(0.5);
    printf("    lane B's radar without data at %.0f m: found in %.1f s\n", world_agl(&W), t);
    UT_ASSERT(t <= 3.0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT(fault_on(i, FLT_SENSOR_INVALID, ra_detail(1)));
        UT_ASSERT(has_cas(i, CAS_SENSOR_DEGRADED) && !has_cas(i, CAS_RADALT_FAIL));
        UT_EQ(W.lane[i].fcs.p0.nav.agl_src, (uint8_t)AGL_RADAR);
    }
    UT_ASSERT(sim_command(&W, "bus ra A ncd"));
    UT_ASSERT(sim_command(&W, "bus ra C ncd"));
    run(3.0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT(has_cas(i, CAS_RADALT_FAIL));
        UT_ASSERT(fault_on(i, FLT_SENSOR_INVALID, ra_detail(0)) && fault_on(i, FLT_SENSOR_INVALID, ra_detail(2)));
    }

    /* reads high with a normal SSM: voted out */
    start_low();
    UT_ASSERT(sim_command(&W, "fault radalt B bias 800"));
    for (t = 0.0; t < 3.0 && (W.lane[0].fcs.p0.sens_failed[SG_RADALT] & 2u) == 0u; t += 0.1) run(0.1);
    run(1.0);
    printf("    lane B's radar reading %.0f m too high at %.0f m: voted out in %.1f s\n", 800.0, world_agl(&W), t);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_EQ(W.lane[i].fcs.p0.sens_failed[SG_RADALT], 2u);
        UT_ASSERT(has_cas(i, CAS_SENSOR_DEGRADED) && !has_cas(i, CAS_RADALT_FAIL));
        UT_EQ(W.lane[i].fcs.p0.nav.agl_src, (uint8_t)AGL_RADAR);
        UT_NEAR((double)W.lane[i].fcs.p0.nav.agl, world_agl(&W), 10.0);
    }
    UT_ASSERT(!W.heli.crashed);
}

void suite_radalt_scenarios(void);
void suite_radalt_scenarios(void)
{
    static const ut_case_t cases[] = {
        { "radar altimeter: cruise above its range raises nothing, the descent hands back", s_ra_high_cruise },
        { "radar altimeter: a failure above the range is still found", s_ra_fail_high },
        { "radar altimeter: no data low down is a failure, a high reading is voted out", s_ra_no_data_low },
    };
    (void)ut_run("Radar altimeter range", cases, UT_COUNT(cases));
}
