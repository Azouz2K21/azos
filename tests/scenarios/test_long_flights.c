/**
 * @file test_long_flights.c
 * @brief Whole flights over long routes, from the automatic take-off to the landing, with the
 *        route made safe against the terrain by the simulator's plan and checked for performance
 *        and fuel (docs/design/mission-planning.md section 11).
 *
 * - 250 km over ground made in memory (a mountain in the way, a step climb over it): in the
 *   default suite. No elevation data, no network.
 * - Los Angeles International to San Francisco International (542 km) over the real terrain:
 *   2 h 22 min of flight, 15 to 30 minutes of test time, so it is in the "long"
 *   group, run on demand:
 *
 *       make scenarios-long AZOS_TERRAIN=<terrain folder>
 *       AZOS_LONG=1 AZOS_TERRAIN=<terrain folder> python tools/run_scenarios.py --timeout 7200 long:
 *
 *   It needs the terrain grids of the route in the terrain folder (default terrain_cache), made
 *   once by the MISSION tab's BUILD TERRAIN or by
 *   `python tools/build_terrain.py --route=KLAX/KSFO --out <terrain folder>`.
 *
 * Each flight records its time, the fuel used, the track error, the least terrain clearance en
 * route, the landing accuracy and the position error of every lane.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "commands.h"
#include "drivetrain.h"
#include "fcs_geo.h"
#include "fcs_health_params.h"
#include "fcs_internal.h"
#include "mission.h"
#include "route_plan.h"
#include "terrain.h"
#include "ut.h"
#include "world.h"

void suite_long_flights(void);

static world_t W;

/** What a flight measured. */
typedef struct {
    double t;            /**< From the engagement to the end of the mission, s. */
    double fuel0, fuel1; /**< Fuel on board at the engagement and at the end, kg. */
    double max_xte;      /**< Largest cross-track error in CRUISE outside the turns, m. */
    double min_clr;      /**< Least height above the ground in CRUISE, m. */
    double min_margin;   /**< Least altitude above the minimum safe altitude that applies, m. */
    double td;           /**< Touchdown distance from the landing point, m. */
    double td_vs;        /**< Sink rate at the touchdown, m/s. */
    double pos_err[HAL_LANES]; /**< Largest error of each lane's navigation position, m. */
    double lane_diff;    /**< Largest difference between the lanes' positions, m. */
    double max_alt;      /**< Highest altitude, m above mean sea level. */
    double pred, pred_t; /**< Fuel at the destination predicted after 5 minutes of cruise, kg, and when. */
    double max_gs;       /**< Highest ground speed, m/s. */
    bool landed, crashed, air;
    bool mismatch;       /**< Phase or active leg differed between the lanes. */
    bool radalt_fail;    /**< RADALT FAIL shown by any lane during the flight (HLR-FCS-136). */
    uint32_t faults;     /**< FMS fault bits seen in lane 0 during the flight. */
    uint8_t order[24];   /**< Phases in the order they were entered. */
    int n_order;
} lf_t;

static void run(double s)
{
    uint64_t n = (uint64_t)(s * WORLD_STEPS_PER_S + 0.5);
    while (n-- > 0u) {
        world_step(&W);
        sim_tick(&W);
    }
}

static const fcs_fms_t *fms(int lane)
{
    return &W.lane[lane].fcs.p0.fms;
}

static bool fault_seen(int lane, fcs_fault_t code)
{
    const fcs_p2_t *p2 = &W.lane[lane].fcs.p2;
    uint8_t i;
    for (i = 0u; i < p2->n_faults; i++) {
        if (p2->faults[i].code == (uint16_t)code) return true;
    }
    return false;
}

/** A radar altimeter sensor fault logged by the lane at any time (HLR-FCS-136). */
static bool radar_fault_seen(int lane)
{
    const fcs_p2_t *p2 = &W.lane[lane].fcs.p2;
    uint8_t i;
    for (i = 0u; i < p2->n_faults; i++) {
        const fcs_fault_entry_t *f = &p2->faults[i];
        if ((f->code == (uint16_t)FLT_SENSOR_INVALID || f->code == (uint16_t)FLT_SENSOR) &&
            (f->detail / HLT_GROUP_DETAIL) == (unsigned)SG_RADALT) {
            return true;
        }
    }
    return false;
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

/** Error of a lane's navigation position against the aircraft's, m. */
static double pos_error(int lane)
{
    double lat, lon;
    hal_geo_t truth;
    float n, e;
    world_geo_deg(&W, W.heli.pos[0], W.heli.pos[1], &lat, &lon);
    truth.lat = world_geo_code(lat);
    truth.lon = world_geo_code(lon);
    fcs_geo_delta(truth, W.lane[lane].fcs.p0.nav.pos, &n, &e);
    return hypot((double)n, (double)e);
}

/**
 * Fly the uploaded route from the ground to the landing: collective in the detent, ENGAGE, then
 * nothing but watching, until the mission is LANDED (or tmax of flight, or a crash).
 */
static void fly(lf_t *m, double tmax)
{
    const sim_wpt_t *lp = &W.mis.loc.wpt[W.mis.loc.n - 1u];
    double t_crz = 0.0;
    int i;
    memset(m, 0, sizeof(*m));
    m->min_clr = 1e9;
    m->min_margin = 1e9;
    m->td = -1.0;
    m->pred = -1.0;
    UT_ASSERT(sim_command(&W, "in 0 0 0.5 0"));
    run(1.0);
    UT_ASSERT(sim_command(&W, "route engage"));
    run(0.1);
    UT_ASSERT((W.lane[0].fcs.p0.ap & AP_FMS) != 0u);
    m->fuel0 = drivetrain_fuel(&W.dt);
    while (m->t < tmax) {
        const fcs_fms_t *f = fms(0);
        double alt, gs;
        bool was_wow = W.heli.wow;
        run(0.1);
        m->t += 0.1;
        if (W.heli.crashed) {
            m->crashed = true;
            break;
        }
        f = fms(0);
        m->faults |= f->flt.active;
        if (m->n_order == 0 || m->order[m->n_order - 1] != f->phase) {
            if (m->n_order < (int)sizeof(m->order)) m->order[m->n_order++] = f->phase;
        }
        alt = W.env.elev - W.heli.pos[2];
        gs = hypot(W.heli.vel_ned[0], W.heli.vel_ned[1]);
        if (alt > m->max_alt) m->max_alt = alt;
        if (gs > m->max_gs) m->max_gs = gs;
        if (!W.heli.wow) m->air = true;
        for (i = 0; i < (int)HAL_LANES; i++) {
            double e = pos_error(i);
            float dn, de;
            if (m->air && e > m->pos_err[i]) m->pos_err[i] = e;
            fcs_geo_delta(W.lane[0].fcs.p0.nav.pos, W.lane[i].fcs.p0.nav.pos, &dn, &de);
            if (hypot((double)dn, (double)de) > m->lane_diff) m->lane_diff = hypot((double)dn, (double)de);
            if (fms(i)->phase != f->phase || fms(i)->to != f->to) m->mismatch = true;
            if (has_cas(i, CAS_RADALT_FAIL)) m->radalt_fail = true;
        }
        if (m->air && f->min_alt > 0.0f && alt - (double)f->min_alt < m->min_margin) m->min_margin = alt - (double)f->min_alt;
        t_crz = (f->phase == (uint8_t)FMS_CRUISE) ? t_crz + 0.1 : 0.0;
        if (f->phase == (uint8_t)FMS_CRUISE) {
            double clr = -W.heli.pos[2] - terrain_height(&W.terrain, W.heli.pos[0], W.heli.pos[1]);
            if (clr < m->min_clr) m->min_clr = clr;
            if (t_crz > 10.0 && !f->turn && fabs((double)f->tlm.xte) > m->max_xte) m->max_xte = fabs((double)f->tlm.xte);
            if (m->pred < 0.0 && t_crz > 300.0 && (f->tlm.flags2 & FMS_F2_FUEL) != 0u) {
                m->pred = (double)f->tlm.fuel_dest;
                m->pred_t = m->t;
            }
        }
        if (m->air && W.heli.wow && !was_wow && m->td < 0.0) {
            m->td = hypot(W.heli.pos[0] - lp->n, W.heli.pos[1] - lp->e);
            m->td_vs = W.heli.vel_ned[2];
        }
        if (m->td >= 0.0 && f->phase == (uint8_t)FMS_LANDED) {
            m->landed = true;
            run(1.0);
            break;
        }
    }
    m->fuel1 = drivetrain_fuel(&W.dt);
}

/** The record of a flight, and what every long flight must show. */
static void report(const char *name, const lf_t *m, double km)
{
    static const uint8_t k_seq[] = { FMS_TAKEOFF, FMS_CLIMB, FMS_CRUISE, FMS_DESCENT, FMS_APPROACH, FMS_LANDING, FMS_LANDED };
    int i, k = 0;
    printf("    %s (%.0f km): %.0f s (%d min %02d s), fuel used %.0f kg (%.0f on board at the landing), "
           "highest %.0f m, fastest %.1f m/s\n", name, km, m->t, (int)(m->t / 60.0), (int)fmod(m->t, 60.0),
           m->fuel0 - m->fuel1, m->fuel1, m->max_alt, m->max_gs);
    printf("    track error %.1f m, least terrain clearance en route %.0f m, least margin to the minimum that "
           "applies %.0f m, touchdown %.2f m from the point at %.2f m/s\n", m->max_xte, m->min_clr, m->min_margin, m->td,
           m->td_vs);
    printf("    position error lane A %.2f m, B %.2f m, C %.2f m; lanes within %.3f m of each other; "
           "fuel at the destination predicted %.0f kg at %.0f s, %.0f kg usable at the landing\n", m->pos_err[0],
           m->pos_err[1], m->pos_err[2], m->lane_diff, m->pred, m->pred_t, m->fuel1 - 3.0);
    for (i = 0; i < m->n_order && k < (int)UT_COUNT(k_seq); i++) {
        if (m->order[i] == k_seq[k]) k++;
    }
    UT_ASSERT(!m->crashed);
    UT_ASSERT(m->landed);
    UT_EQ(k, (int)UT_COUNT(k_seq)); /* every phase, in order */
    UT_ASSERT(m->td >= 0.0 && m->td < 3.0);
    UT_ASSERT(m->td_vs < 1.0);
    UT_ASSERT(m->max_xte < 15.0);
    UT_ASSERT(m->min_margin > -(double)FMS_MSA_TOL);
    UT_ASSERT(!m->mismatch);
    /* every lane knows where it is to the receivers' error, the same at any distance */
    for (i = 0; i < (int)HAL_LANES; i++) UT_ASSERT(m->pos_err[i] < 10.0);
    UT_ASSERT(m->lane_diff < 0.5);
    /* nothing was raised: no route, terrain or fuel alert, the lanes agree; the radar altimeters
       out of range in the cruise are not failed */
    UT_EQ(m->faults, 0);
    UT_ASSERT(!m->radalt_fail);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_ASSERT(!fault_seen(i, FLT_FMS_BELOW_MSA) && !fault_seen(i, FLT_FMS_FUEL_DEST));
        UT_ASSERT(!has_cas(i, CAS_BELOW_MSA) && !has_cas(i, CAS_DEST_FUEL) && !has_cas(i, CAS_FMS_DISAGREE));
        UT_ASSERT(!radar_fault_seen(i));
        UT_ASSERT(W.lane[i].relay);
    }
    /* the fuel predicted at the destination early in the cruise is what was there at the landing,
       to the 25 kg of a descent and a landing that take longer than the legs at their speeds */
    UT_ASSERT(m->pred > 0.0);
    UT_NEAR(m->pred, m->fuel1 - 3.0, 25.0);
}

/* ---- 250 km over a mountain (default suite) ---------------------------------------------------- */

/* Ground made in memory: 400 m spacing, 12 km south to 190 km north and 190 km west to 12 km east
   of the origin, flat at the origin's elevation but for one mountain. */
#define LG_SP 400.0
#define LG_N0 (-12000.0)
#define LG_E0 (-190000.0)
#define LG_NX 506
#define LG_NY 506
static float g_lg[LG_NX * LG_NY];

/**
 * 250 km to the north-west from a field at 38 m (Los Angeles' latitude), over a mountain of
 * 1800 m that stands 4 km beside the track half way: a flight of an hour, in which the meridians
 * converge by 1 deg. The route is planned by the simulator as the MISSION tab does it: three
 * en-route legs, the middle one over the mountain with a minimum safe altitude of 2440 m (1838 m
 * of terrain, mountainous: + 600 m); the waypoint before it and the one after are at that
 * altitude (STEP CLIMBS), the last en-route leg at its own minimum. The plan is safe, the power
 * and the fuel are enough, every lane accepts the route, and the flight is flown from the
 * automatic take-off to the landing with nothing raised.
 * @verifies HLR-FCS-250 HLR-FCS-251 HLR-FCS-252 HLR-FCS-255 HLR-FCS-256 HLR-FCS-257 HLR-FCS-258
 *           HLR-FCS-259 HLR-FCS-120 HLR-FCS-131 HLR-FCS-136
 */
static void s_flight_250(void)
{
    const double k = 0.70710678; /* north-west */
    const double mid = 125000.0, peak = 1800.0, rad = 12000.0;
    const route_plan_t *p = &W.mis.plan;
    char cmd[200];
    lf_t m;
    int r, c, i;
    double pn = mid * k + 4000.0 * k, pe = -mid * k + 4000.0 * k; /* 4 km right of the track */
    for (r = 0; r < LG_NY; r++) {
        for (c = 0; c < LG_NX; c++) {
            double d = hypot(LG_N0 + r * LG_SP - pn, LG_E0 + c * LG_SP - pe);
            g_lg[r * LG_NX + c] = (float)(peak * exp(-d * d / (rad * rad)));
        }
    }
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "geo origin 33.9425 -118.4080 38 LONG"));
    UT_ASSERT(terrain_set(&W.terrain, LG_NX, LG_NY, LG_SP, LG_N0, LG_E0, g_lg));
    UT_ASSERT(sim_command(&W, "start ground_run hdg=315"));
    UT_ASSERT(sim_command(&W, "route terrain on"));
    /* as entered first: three en-route legs at 600 m above the field and the landing */
    UT_ASSERT(sim_command(&W, "route clear"));
    for (i = 0; i < 3; i++) {
        static const double at[3] = { 80000.0, 170000.0, 247000.0 };
        (void)snprintf(cmd, sizeof(cmd), "route add %.0f %.0f 600 65 flyby", at[i] * k, -at[i] * k);
        UT_ASSERT(sim_command(&W, cmd));
    }
    (void)snprintf(cmd, sizeof(cmd), "route add %.0f %.0f 0 30 land", 250000.0 * k, -250000.0 * k);
    UT_ASSERT(sim_command(&W, cmd));
    UT_ASSERT(sim_command(&W, "route plan 1"));
    UT_ASSERT(p->valid && p->covered && !p->safe);
    UT_EQ(p->worst, 1);
    UT_ASSERT(p->leg[1].mountainous);
    UT_NEAR(p->leg[1].msa, 2440.0, 20.0); /* 38 m + 1800 m (the lattice within 10 m of the top) + 600 m */
    UT_NEAR(p->leg[0].msa, 340.0, 0.5);
    printf("    as entered: leg 2 at %.0f m is %.0f m below its minimum safe altitude %.0f m (terrain %.0f m + %.0f m)\n",
           p->leg[1].level, p->short_m, p->leg[1].msa, p->leg[1].terrain, p->leg[1].clearance);
    /* made safe as STEP CLIMBS does: a waypoint at the higher of its leg's minimum and the next's */
    {
        double lvl[3];
        lvl[0] = fmax(p->leg[0].msa, p->leg[1].msa) - 38.0;
        lvl[1] = fmax(p->leg[1].msa, p->leg[2].msa) - 38.0;
        lvl[2] = fmax(p->leg[2].msa - 38.0, 600.0);
        UT_ASSERT(sim_command(&W, "route clear"));
        for (i = 0; i < 3; i++) {
            static const double at[3] = { 80000.0, 170000.0, 247000.0 };
            (void)snprintf(cmd, sizeof(cmd), "route add %.0f %.0f %.0f 65 flyby", at[i] * k, -at[i] * k, ceil(lvl[i]));
            UT_ASSERT(sim_command(&W, cmd));
        }
        (void)snprintf(cmd, sizeof(cmd), "route add %.0f %.0f 0 30 land", 250000.0 * k, -250000.0 * k);
        UT_ASSERT(sim_command(&W, cmd));
    }
    UT_ASSERT(sim_command(&W, "route activate"));
    UT_ASSERT(p->safe && p->perf_ok && p->fuel.ok);
    UT_ASSERT(p->climb.margin > 0.0 && p->descent.margin > 0.0);
    printf("    planned: %.0f km, %.0f min, fuel %.0f kg needed with %.0f kg of reserve, %.0f kg on board; "
           "cruise margin %.0f %% at %.0f m\n", p->dist_m / 1000.0, p->fuel.time_s / 60.0, p->fuel.required_kg,
           p->fuel.reserve_kg, p->fuel.onboard_kg, p->leg[1].cruise.margin, p->leg[1].level);
    run(3.0);
    for (i = 0; i < (int)HAL_LANES; i++) {
        UT_EQ(fms(i)->stat, ROUTE_OK);
        UT_NEAR(fms(i)->msa[1], p->leg[1].msa, 1e-3);
    }
    fly(&m, 6000.0);
    report("250 km over the mountain", &m, p->dist_m / 1000.0);
    /* over the mountain at the leg's minimum: 600 m above its top and more */
    UT_ASSERT(m.min_clr > 580.0);
    UT_NEAR(m.max_alt, p->leg[1].msa, 15.0);
    /* the fuel used is the plan's without its reserve, within a tenth */
    UT_NEAR(m.fuel0 - m.fuel1, p->fuel.required_kg - p->fuel.reserve_kg, 0.1 * (p->fuel.required_kg - p->fuel.reserve_kg));
    UT_NEAR(m.t, p->fuel.time_s, 0.1 * p->fuel.time_s);
    /* the meridians converged on the way: the frame of the destination is turned against the origin's */
    printf("    grid convergence at the destination %.2f deg\n", W.geo_conv * 57.29577951);
    UT_ASSERT(fabs(W.geo_conv * 57.29577951) > 0.7);
}

/* ---- Los Angeles to San Francisco (long group) ------------------------------------------------- */

/**
 * KLAX to KSFO runway 28L, 542 km over the real terrain (the grids of the route in the terrain
 * folder), as the MISSION tab makes it: direct to the final approach fix, raised above the
 * minimum safe altitude of 3210 m (2608 m near Mount Pinos + 600 m) to 4000 m, where the fuel
 * is enough with the 30 minute reserve, at 70 m/s. Two and a quarter hours of flight.
 * @verifies HLR-FCS-250 HLR-FCS-251 HLR-FCS-252 HLR-FCS-253 HLR-FCS-255 HLR-FCS-256 HLR-FCS-257
 *           HLR-FCS-258
 */
static void s_flight_klax_ksfo(void)
{
    const char *dir = getenv("AZOS_TERRAIN");
    const route_plan_t *p = &W.mis.plan;
    lf_t m;
    int i;
    world_init(&W, "");
    (void)snprintf(W.terrain_dir, sizeof(W.terrain_dir), "%s", (dir != NULL && dir[0] != '\0') ? dir : "terrain_cache");
    UT_ASSERT(sim_command(&W, "geo origin 33.942500 -118.408000 38.1 KLAX"));
    if (!W.terrain.loaded || W.terrain.n_patch < 40) {
        printf("    no terrain grids of KLAX to KSFO in %s: make them once with the MISSION tab's BUILD TERRAIN, or\n"
               "    python tools/build_terrain.py --route=KLAX/KSFO --out %s   (then AZOS_TERRAIN=%s)\n", W.terrain_dir,
               W.terrain_dir, W.terrain_dir);
        UT_ASSERT(W.terrain.loaded && W.terrain.n_patch >= 40);
        return;
    }
    UT_ASSERT(sim_command(&W, "start ground_run hdg=320"));
    UT_ASSERT(sim_command(&W, "route terrain on"));
    /* as first entered: 300 m above the field at 75 m/s */
    UT_ASSERT(sim_command(&W, "route clear"));
    UT_ASSERT(sim_command(&W, "route addgeo 37.5997178 -122.3297808 338.1 75 flyby"));
    UT_ASSERT(sim_command(&W, "route addgeo 37.6123515 -122.3598718 4.0 30 land"));
    UT_ASSERT(sim_command(&W, "route plan 1"));
    UT_ASSERT(p->covered && !p->safe && !p->perf_ok && !p->fuel.ok);
    printf("    as entered (338 m, 75 m/s): leg 1 is %.0f m below its minimum safe altitude %.0f m (terrain %.0f m at "
           "%.3f %.3f + %.0f m); fuel %.0f kg short\n", p->short_m, p->leg[0].msa, p->leg[0].terrain, p->leg[0].t_lat,
           p->leg[0].t_lon, p->leg[0].clearance, -p->fuel.margin_kg);
    UT_NEAR(p->leg[0].msa, 3210.0, 15.0);
    UT_ASSERT(p->leg[0].mountainous);
    /* the lanes refuse it */
    UT_ASSERT(sim_command(&W, "route activate"));
    run(3.0);
    for (i = 0; i < (int)HAL_LANES; i++) UT_EQ(fms(i)->stat, ROUTE_E_TERRAIN);
    /* made safe: 4000 m, 70 m/s */
    UT_ASSERT(sim_command(&W, "route clear"));
    UT_ASSERT(sim_command(&W, "route addgeo 37.5997178 -122.3297808 3998.1 70 flyby"));
    UT_ASSERT(sim_command(&W, "route addgeo 37.6123515 -122.3598718 4.0 30 land"));
    UT_ASSERT(sim_command(&W, "route activate"));
    UT_ASSERT(p->safe && p->perf_ok && p->fuel.ok);
    printf("    planned: %.1f km, %.0f min, fuel %.0f kg needed with %.0f kg of reserve, %.0f kg on board (%.0f kg spare); "
           "cruise margin %.0f %%, climb margin %.0f %%\n", p->dist_m / 1000.0, p->fuel.time_s / 60.0, p->fuel.required_kg,
           p->fuel.reserve_kg, p->fuel.onboard_kg, p->fuel.margin_kg, p->leg[0].cruise.margin, p->climb_top.margin);
    run(3.0);
    for (i = 0; i < (int)HAL_LANES; i++) UT_EQ(fms(i)->stat, ROUTE_OK);
    fly(&m, 11000.0);
    report("KLAX to KSFO", &m, p->dist_m / 1000.0);
    UT_ASSERT(m.min_clr > 600.0);
    UT_NEAR(m.fuel0 - m.fuel1, p->fuel.required_kg - p->fuel.reserve_kg, 0.1 * (p->fuel.required_kg - p->fuel.reserve_kg));
    UT_ASSERT(m.fuel1 - 3.0 > p->fuel.reserve_kg); /* landed with more than the final reserve */
    printf("    grid convergence at the destination %.2f deg, magnetic variation %.2f deg\n", W.geo_conv * 57.29577951,
           W.mag_var * 57.29577951);
}

void suite_long_flights(void)
{
    static const ut_case_t cases[] = {
        { "long flight: 250 km over a mountain, planned safe, take-off to landing", s_flight_250 },
    };
    static const ut_case_t on_demand[] = {
        { "long: KLAX to KSFO over the real terrain, take-off to landing", s_flight_klax_ksfo },
    };
    const char *e = getenv("AZOS_LONG");
    (void)ut_run("Long flights", cases, UT_COUNT(cases));
    if (e != NULL && e[0] != '\0' && e[0] != '0') {
        (void)ut_run("Long flights (on demand: AZOS_LONG=1)", on_demand, UT_COUNT(on_demand));
    }
}
