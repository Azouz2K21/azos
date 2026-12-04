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
#include <stdlib.h>
#include <string.h>

#include "commands.h"
#include "fcs_ccdl_params.h"
#include "fcs_health_params.h"
#include "fcs_internal.h"
#include "fcs_nav_params.h"
#include "terrain.h"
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
 * height above ground staying on the other two radars; all three without data is no track, not a
 * failure, but the ground learned 300 m below says they should track: HEIGHT INVALID, each radar
 * logged for maintenance (FLT_RA_NO_TRACK).
 * A radar that reads high (+800 m: above the range) with a normal SSM while low is voted out by
 * the other two.
 * @verifies HLR-FCS-136 HLR-FCS-103 HLR-FCS-012 HLR-FCS-350 HLR-FCS-352 LLR-FCS-NAV-136
 *           LLR-FCS-OUT-136 LLR-FCS-NAV-352 LLR-FCS-OUT-352 LLR-FCS-CND-352 LLR-FCS-CAS-352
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
    /* all three without data at 300 m: no radar tracks, so none is failed, but the ground learned
       says they should: the height above ground is declared invalid (HEIGHT INVALID), and every
       radar is logged for maintenance without a crew alert of its own */
    UT_ASSERT(sim_command(&W, "bus ra A ncd"));
    UT_ASSERT(sim_command(&W, "bus ra C ncd"));
    for (t = 0.0; t < 6.0 && !W.lane[0].fcs.p0.nav.hgt_inv; t += 0.1) run(0.1);
    run(1.0);
    printf("    all three radars without data at %.0f m: height declared invalid in %.1f s\n", world_agl(&W), t);
    UT_ASSERT(t >= 1.9 && t <= 2.5);
    for (i = 0; i < (int)HAL_LANES; i++) {
        int j;
        UT_ASSERT(W.lane[i].fcs.p0.nav.hgt_inv && !W.lane[i].fcs.p0.nav.agl_ok);
        UT_EQ(W.lane[i].fcs.p0.nav.agl_src, (uint8_t)AGL_INVALID);
        UT_ASSERT(has_cas(i, CAS_HGT_INVALID) && !has_cas(i, CAS_RADALT_FAIL));
        UT_ASSERT(fault_on(i, FLT_HGT_INVALID, HGT_WHY_LOW) && !fault_on(i, FLT_HGT_INVALID, HGT_WHY_NOREF));
        for (j = 0; j < (int)HAL_LANES; j++) {
            UT_ASSERT(fault_on(i, FLT_RA_NO_TRACK, (unsigned)j));
            UT_ASSERT(!fault_on(i, FLT_SENSOR_INVALID, ra_detail(j)));
        }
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

/** True when no lane has HEIGHT INVALID or FLT_HGT_INVALID logged. */
static bool height_quiet(void)
{
    int i;
    for (i = 0; i < (int)HAL_LANES; i++) {
        if (has_cas(i, CAS_HGT_INVALID) || fault_logged(i, FLT_HGT_INVALID, 0xFFu) ||
            fault_logged(i, FLT_RA_NO_TRACK, 0xFFu)) {
            return false;
        }
    }
    return true;
}

/** Every lane has declared the height invalid with that reason, shows HEIGHT INVALID and no RADALT
 *  FAIL, and logs the radars without a track (FLT_RA_NO_TRACK) only for reason HGT_WHY_LOW. */
static void check_declared(unsigned why)
{
    int i, j;
    for (i = 0; i < (int)HAL_LANES; i++) {
        const fcs_nav_t *n = &W.lane[i].fcs.p0.nav;
        UT_ASSERT(n->hgt_inv && !n->agl_ok);
        UT_EQ(n->agl_src, (uint8_t)AGL_INVALID);
        UT_ASSERT(has_cas(i, CAS_HGT_INVALID) && !has_cas(i, CAS_RADALT_FAIL));
        UT_ASSERT(fault_on(i, FLT_HGT_INVALID, why));
        for (j = 0; j < (int)HAL_LANES; j++) {
            UT_EQ(fault_on(i, FLT_RA_NO_TRACK, (unsigned)j), why == (unsigned)HGT_WHY_LOW);
        }
    }
}

/* A plateau 500 m high for 6 km north of the start, a valley at the origin's elevation from 6.5 to
   9.5 km, the plateau again from 10 km (250 m lattice). */
#define VAL_NX 41
#define VAL_NY 89
#define VAL_SP 250.0
#define VAL_N0 (-2000.0)
#define VAL_E0 (-5000.0)
static float g_val[VAL_NX * VAL_NY];

static double valley_ground(double n)
{
    const double top = 500.0;
    if (n <= 6000.0 || n >= 10000.0) return top;
    if (n >= 6500.0 && n <= 9500.0) return 0.0;
    return (n < 8000.0) ? top * (6500.0 - n) / 500.0 : top * (n - 9500.0) / 500.0;
}

/**
 * The two cases the radar's range left open (HLR-FCS-350, 351, 352). 1: started in the air at
 * 1500 m with no flight plan and no ground learned: no height above ground at all, declared
 * invalid in 2 s (reason 1), nothing about the radars; it ends at once when the descent brings the
 * radars back. 2: the ground learned on a plateau, then a valley 500 m deeper, flown 1000 m above
 * it: the radars have no track while the height above the plateau (500 m) says they should;
 * declared invalid (reason 2) and the radars logged for maintenance, no RADALT FAIL and no sensor
 * fault (before: RADALT FAIL and three sensor faults); back over the plateau the radar ends it at
 * once.
 * @verifies HLR-FCS-350 HLR-FCS-351 HLR-FCS-352 LLR-FCS-NAV-351 LLR-FCS-NAV-352 LLR-FCS-OUT-352
 *           LLR-FCS-CND-352 LLR-FCS-CAS-352 LLR-FCS-CAS-353
 */
static void s_ra_height_invalid(void)
{
    double t, t_dec, agl_end;
    int k, r, c;
    bool quiet = true;
    /* 1. no plan, no ground learned */
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start air height=1500 speed=40 hdg=90"));
    for (k = 0; k < 100 && W.hold; k++) run(0.1);
    UT_ASSERT(!W.hold);
    UT_ASSERT(sim_command(&W, "btn ap_spd"));
    UT_ASSERT(sim_command(&W, "btn ap_hdg"));
    for (t = 0.0; t < 10.0 && !W.lane[0].fcs.p0.nav.hgt_inv; t += 0.1) run(0.1);
    t_dec = t;
    run(1.0);
    printf("    started at %.0f m without a plan or a ground learned: height declared invalid in %.1f s\n",
           world_agl(&W), t_dec);
    UT_ASSERT(t_dec <= 3.5);
    check_declared(HGT_WHY_NOREF);
    UT_ASSERT(radar_quiet());
    /* down: the radars track below 762 m and end it at once */
    {
        char cmd[64];
        (void)snprintf(cmd, sizeof(cmd), "sel alt %.0f", W.env.elev + 300.0);
        UT_ASSERT(sim_command(&W, cmd));
        UT_ASSERT(sim_command(&W, "btn ap_alt"));
    }
    for (t = 0.0; t < 300.0 && W.lane[0].fcs.p0.nav.hgt_inv; t += 0.1) run(0.1);
    agl_end = world_agl(&W);
    UT_ASSERT(!W.lane[0].fcs.p0.nav.hgt_inv && agl_end < 770.0 && agl_end > 700.0);
    run(1.0);
    for (k = 0; k < (int)HAL_LANES; k++) {
        UT_ASSERT(!W.lane[k].fcs.p0.nav.hgt_inv);
        UT_ASSERT(!fault_on(k, FLT_HGT_INVALID, 0xFFu));
        UT_ASSERT(!fault_logged(k, FLT_RA_NO_TRACK, 0xFFu));
    }
    /* the radars track but above the 400 m the FCS uses: no height yet, nothing raised */
    UT_EQ(W.lane[0].fcs.p0.nav.agl_src, (uint8_t)AGL_NONE);
    for (t = 0.0; t < 300.0 && W.lane[0].fcs.p0.nav.agl_src != (uint8_t)AGL_RADAR; t += 0.1) run(0.1);
    printf("    descent: ended at %.0f m above the ground (radars tracking), radar height used from %.0f m\n",
           agl_end, world_agl(&W));
    for (k = 0; k < (int)HAL_LANES; k++) {
        UT_ASSERT(W.lane[k].fcs.p0.nav.agl_ok && !has_cas(k, CAS_HGT_INVALID));
    }
    UT_ASSERT(radar_quiet());
    UT_ASSERT(!W.heli.crashed);

    /* 2. ground learned on the plateau, then the valley 500 m deeper */
    for (r = 0; r < VAL_NY; r++) {
        for (c = 0; c < VAL_NX; c++) {
            g_val[r * VAL_NX + c] = (float)valley_ground(VAL_N0 + r * VAL_SP);
        }
    }
    world_init(&W, "");
    UT_ASSERT(terrain_set(&W.terrain, VAL_NX, VAL_NY, VAL_SP, VAL_N0, VAL_E0, g_val));
    UT_ASSERT(sim_command(&W, "start air height=300 speed=40 hdg=0"));
    for (k = 0; k < 100 && W.hold; k++) run(0.1);
    UT_ASSERT(!W.hold);
    run(3.0);
    UT_ASSERT(W.lane[0].fcs.p0.nav.gnd_ok);
    UT_ASSERT(sim_command(&W, "btn ap_spd"));
    UT_ASSERT(sim_command(&W, "btn ap_hdg"));
    {
        char cmd[64];
        (void)snprintf(cmd, sizeof(cmd), "sel alt %.0f", W.env.elev + 1000.0);
        UT_ASSERT(sim_command(&W, cmd));
        UT_ASSERT(sim_command(&W, "btn ap_alt"));
    }
    while (W.heli.pos[AX_X] < 6000.0 && !W.heli.crashed) {
        run(0.5);
        quiet = quiet && height_quiet() && radar_quiet();
    }
    printf("    over the plateau at %.0f m above it: %s\n", world_agl(&W), quiet ? "nothing raised" : "RAISED");
    UT_ASSERT(quiet);
    for (t = 0.0; t < 120.0 && !W.lane[0].fcs.p0.nav.hgt_inv; t += 0.1) run(0.1);
    run(1.0);
    printf("    over the valley at %.0f m above it (%.0f m above the plateau learned): height declared invalid\n",
           world_agl(&W), (double)(W.lane[0].fcs.p0.nav.alt - W.lane[0].fcs.p0.nav.gnd_elev));
    UT_ASSERT(all_ncd());
    check_declared(HGT_WHY_LOW);
    UT_ASSERT(radar_quiet());
    /* back over the plateau: the radar tracks again */
    while (W.heli.pos[AX_X] < 9500.0 && !W.heli.crashed) run(0.5);
    for (t = 0.0; t < 60.0 && W.lane[0].fcs.p0.nav.hgt_inv; t += 0.1) run(0.1);
    printf("    back over the plateau: ended at %.0f m above the ground\n", world_agl(&W));
    UT_ASSERT(!W.lane[0].fcs.p0.nav.hgt_inv && world_agl(&W) < 770.0);
    run(2.0); /* past the off-delay (CAS_OFF_DELAY, 1 s) */
    for (k = 0; k < (int)HAL_LANES; k++) {
        UT_ASSERT(!has_cas(k, CAS_HGT_INVALID));
        UT_ASSERT(!fault_on(k, FLT_HGT_INVALID, 0xFFu) && fault_logged(k, FLT_HGT_INVALID, HGT_WHY_LOW));
        UT_ASSERT(W.lane[k].fcs.p0.nav.agl_ok);
    }
    UT_ASSERT(radar_quiet());
    UT_ASSERT(!W.heli.crashed);
    terrain_free(&W.terrain);
}

/**
 * A sustained 30 deg orbit at 300 m (beyond the radar's beam, FNP_HGT_ATT 25 deg) when every radar
 * stops tracking: the height learned is kept for FNP_HGT_BEAM_HOLD (10 s, the time a recovery
 * takes), then HEIGHT INVALID after its 2 s; levelled, it stays until a radar tracks again.
 * @verifies HLR-FCS-351 LLR-FCS-NAV-351
 */
static void s_ra_orbit_no_track(void)
{
    double t, t_dec = -1.0, min_bank = 90.0, max_agl = 0.0;
    int k;
    start_low();
    UT_ASSERT(sim_command(&W, "btn ap_spd"));
    W.ck.lat = 30.0 / 35.0; /* 30 deg of the 35 deg forward-flight bank limit */
    run(10.0);
    UT_ASSERT(fabs(W.heli.phi) * 57.29578 > 27.0);
    UT_ASSERT(sim_command(&W, "bus ra A ncd"));
    UT_ASSERT(sim_command(&W, "bus ra B ncd"));
    UT_ASSERT(sim_command(&W, "bus ra C ncd"));
    for (t = 0.0; t < 20.0 && t_dec < 0.0; t += 0.05) {
        double b = fabs(W.heli.phi) * 57.29578;
        run(0.05);
        if (b < min_bank) min_bank = b;
        if (world_agl(&W) > max_agl) max_agl = world_agl(&W);
        if (W.lane[0].fcs.p0.nav.hgt_inv) t_dec = t;
    }
    run(0.5);
    printf("    orbit at %.0f deg of bank (at least), %.0f m above the ground at most: radars without a track, "
           "HEIGHT INVALID after %.1f s\n", min_bank, max_agl, t_dec);
    UT_ASSERT(min_bank > 25.0 && max_agl < 600.0);
    UT_ASSERT(t_dec >= 11.5 && t_dec <= 12.6);
    check_declared(HGT_WHY_LOW);
    /* levelled: still invalid while no radar tracks; a radar back ends it */
    W.ck.lat = 0.0;
    run(10.0);
    UT_ASSERT(W.lane[0].fcs.p0.nav.hgt_inv);
    UT_ASSERT(sim_command(&W, "bus clear"));
    run(1.0);
    for (k = 0; k < (int)HAL_LANES; k++) {
        UT_ASSERT(!W.lane[k].fcs.p0.nav.hgt_inv && W.lane[k].fcs.p0.nav.agl_src == (uint8_t)AGL_RADAR);
    }
    UT_ASSERT(!W.heli.crashed);
}

/** Range of the true height and largest vertical speed over s seconds. */
static void hover_band(double s, double *lo, double *hi, double *vz)
{
    double t;
    *lo = 1e9;
    *hi = -1e9;
    *vz = 0.0;
    for (t = 0.0; t < s; t += 0.05) {
        double h, v;
        run(0.05);
        h = world_agl(&W);
        v = fabs(W.heli.vel_ned[AX_Z]);
        if (h < *lo) *lo = h;
        if (h > *hi) *hi = h;
        if (v > *vz) *vz = v;
        UT_ASSERT(!W.heli.wow);
    }
}

/**
 * Late in the flare of AUTO LAND (8 m above the ground) every radar stops tracking: after 2 s the
 * height is declared invalid, AUTO LAND is dropped (AP DISCONNECT) and HOVER arrests the descent
 * and holds the altitude without a step: the same band as a hover at that height with the radars
 * working. The AUTO LAND button is refused until a radar tracks again.
 * @verifies HLR-FCS-353 LLR-FCS-MOD-353 HLR-FCS-351
 */
static void s_ra_autoland_no_height(void)
{
    double t, t_drop = -1.0, h_drop = 0.0, h_min = 1e9, lo, hi, vz, lo_b, hi_b, vz_b, lo_f, hi_f, vz_f, h0;
    bool disc = false;
    int k;
    const fcs_p0_t *p = &W.lane[0].fcs.p0;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "start air height=30 speed=0 hdg=90"));
    for (k = 0; k < 100 && W.hold; k++) run(0.1);
    UT_ASSERT(!W.hold);
    UT_ASSERT(sim_command(&W, "btn hover"));
    run(5.0);
    UT_ASSERT(sim_command(&W, "btn auto_land"));
    run(0.5);
    UT_ASSERT((p->ap & AP_AUTO_LAND) != 0u);
    for (t = 0.0; t < 60.0 && world_agl(&W) > 8.0; t += 0.05) run(0.05);
    h0 = world_agl(&W);
    UT_ASSERT(sim_command(&W, "bus ra A ncd"));
    UT_ASSERT(sim_command(&W, "bus ra B ncd"));
    UT_ASSERT(sim_command(&W, "bus ra C ncd"));
    for (t = 0.0; t < 10.0 && (t_drop < 0.0 || t < t_drop + 5.0); t += 0.05) {
        run(0.05);
        if (t_drop < 0.0 && (p->ap & AP_AUTO_LAND) == 0u) {
            t_drop = t;
            h_drop = world_agl(&W);
        }
        if (t_drop >= 0.0 && world_agl(&W) < h_min) h_min = world_agl(&W);
        if (t_drop >= 0.0 && has_cas(0, CAS_AP_DISC)) disc = true;
        UT_ASSERT(!W.heli.wow);
    }
    hover_band(30.0, &lo, &hi, &vz);
    printf("    radars lost at %.1f m in AUTO LAND: dropped after %.1f s at %.1f m, descent arrested %.1f m lower; "
           "then HOVER %.1f to %.1f m, vertical speed at most %.2f m/s (30 s)\n",
           h0, t_drop, h_drop, h_drop - h_min, lo, hi, vz);
    UT_ASSERT(t_drop >= 1.9 && t_drop <= 2.6);
    UT_ASSERT(disc);                          /* AP DISCONNECT */
    UT_ASSERT(h_drop > 4.0 && h_drop - h_min < 0.8);
    UT_ASSERT((p->ap & (AP_HOVER | AP_AUTO_LAND)) == AP_HOVER);
    for (k = 0; k < (int)HAL_LANES; k++) {
        UT_ASSERT(has_cas(k, CAS_HGT_INVALID));
        UT_ASSERT(fault_on(k, FLT_HGT_INVALID, HGT_WHY_LOW));
    }
    /* the button is refused */
    UT_ASSERT(sim_command(&W, "btn auto_land"));
    run(1.0);
    UT_EQ(p->ap & AP_AUTO_LAND, 0u);
    UT_ASSERT((p->ap & AP_HOVER) != 0u);
    /* for comparison, the same hover with the radars failed instead (RADALT FAIL: GNSS height, as
       before this change), then with them working (radar-aided height, HLR-FCS-118) */
    UT_ASSERT(sim_command(&W, "bus clear"));
    UT_ASSERT(sim_command(&W, "fault radalt A invalid"));
    UT_ASSERT(sim_command(&W, "fault radalt B invalid"));
    UT_ASSERT(sim_command(&W, "fault radalt C invalid"));
    run(5.0);
    UT_ASSERT(has_cas(0, CAS_RADALT_FAIL) && !p->nav.hgt_inv);
    hover_band(30.0, &lo_f, &hi_f, &vz_f);
    UT_ASSERT(sim_command(&W, "fault clear"));
    run(3.0);
    UT_ASSERT(!p->nav.hgt_inv && p->nav.agl_src == (uint8_t)AGL_RADAR);
    hover_band(30.0, &lo_b, &hi_b, &vz_b);
    printf("    same HOVER, radars failed: %.1f to %.1f m, at most %.2f m/s; radars working: %.1f to %.1f m, "
           "at most %.2f m/s\n", lo_f, hi_f, vz_f, lo_b, hi_b, vz_b);
    UT_ASSERT(hi - lo < (hi_f - lo_f) + 1.0 && lo > 2.5);
    UT_ASSERT(vz < vz_f + 0.3);
    UT_ASSERT(sim_command(&W, "btn auto_land"));
    for (t = 0.0; t < 60.0 && !W.heli.wow; t += 0.1) run(0.1);
    printf("    then AUTO LAND to the ground in %.0f s\n", t);
    UT_ASSERT(W.heli.wow && !W.heli.crashed);
}

/**
 * A short mission whose radars all stop tracking as it reaches the landing hover: the FMS does not
 * engage AUTO LAND but holds the hover over the point (HEIGHT INVALID); with the radars back it
 * lands.
 * @verifies HLR-FCS-353 LLR-FCS-FMS-353 HLR-FCS-128
 */
static void s_ra_mission_landing_no_height(void)
{
    const fcs_p0_t *p = &W.lane[0].fcs.p0;
    double t, lo = 1e9, hi = -1e9, d_max = 0.0;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "env elev 9"));
    UT_ASSERT(sim_command(&W, "start ground_run hdg=90"));
    UT_ASSERT(sim_command(&W, "route clear"));
    UT_ASSERT(sim_command(&W, "route add 0 3000 200 40 flyby"));
    UT_ASSERT(sim_command(&W, "route add 0 6000 3 30 land"));
    UT_ASSERT(sim_command(&W, "route activate"));
    run(2.0);
    UT_ASSERT(p->fms.avail);
    UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
    run(1.0);
    UT_ASSERT(sim_command(&W, "route engage"));
    for (t = 0.0; t < 900.0 && p->fms.phase != (uint8_t)FMS_LANDING && !W.heli.crashed; t += 0.1) run(0.1);
    UT_EQ(p->fms.phase, (uint8_t)FMS_LANDING);
    UT_ASSERT(sim_command(&W, "bus ra A ncd"));
    UT_ASSERT(sim_command(&W, "bus ra B ncd"));
    UT_ASSERT(sim_command(&W, "bus ra C ncd"));
    for (t = 0.0; t < 60.0; t += 0.1) {
        double dn = W.heli.pos[AX_X] - 0.0, de = W.heli.pos[AX_Y] - 6000.0, d = sqrt(dn * dn + de * de);
        run(0.1);
        UT_EQ(p->ap & AP_AUTO_LAND, 0u);
        UT_ASSERT(!W.heli.wow);
        if (t > 10.0) {
            if (world_agl(&W) < lo) lo = world_agl(&W);
            if (world_agl(&W) > hi) hi = world_agl(&W);
            if (d > d_max) d_max = d;
        }
    }
    printf("    radars lost at the landing hover: no AUTO LAND for 60 s, HOVER %.1f to %.1f m within %.1f m of "
           "the point\n", lo, hi, d_max);
    UT_ASSERT(p->nav.hgt_inv && has_cas(0, CAS_HGT_INVALID));
    UT_EQ(p->fms.phase, (uint8_t)FMS_LANDING);
    UT_ASSERT((p->ap & (AP_FMS | AP_HOVER)) == (AP_FMS | AP_HOVER));
    UT_ASSERT(d_max < 10.0 && lo > 3.0);
    UT_ASSERT(sim_command(&W, "bus clear"));
    for (t = 0.0; t < 120.0 && !W.heli.wow; t += 0.1) run(0.1);
    printf("    radars back: landed %.0f s later\n", t);
    UT_ASSERT(W.heli.wow && !W.heli.crashed);
}

void suite_radalt_scenarios(void);
void suite_radalt_scenarios(void)
{
    static const ut_case_t cases[] = {
        { "radar altimeter: cruise above its range raises nothing, the descent hands back", s_ra_high_cruise },
        { "radar altimeter: a failure above the range is still found", s_ra_fail_high },
        { "radar altimeter: no data low down is a failure, a high reading is voted out", s_ra_no_data_low },
        { "radar altimeter: no track without a height that confirms it: HEIGHT INVALID", s_ra_height_invalid },
        { "radar altimeter: no track in the flare of AUTO LAND: dropped, the hover held", s_ra_autoland_no_height },
        { "radar altimeter: no track at a mission's landing hover: the hover held", s_ra_mission_landing_no_height },
        { "radar altimeter: no track in a 30 deg orbit: HEIGHT INVALID after the 10 s bound", s_ra_orbit_no_track },
    };
    (void)ut_run("Radar altimeter range", cases, UT_COUNT(cases));
}
