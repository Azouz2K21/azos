/* GENERATED from params/sim_route_plan.ini by tools/gen_params.py - do not edit. */
/**
 * @file route_plan_params.h
 * @brief Constants of the simulator's flight planning (sim/route_plan.c): minimum safe altitudes
 *        from the terrain grids, the climb-out and descent checks, performance and fuel.
 *
 * The rules are public ones, cited at each value: ICAO Annex 2 (Rules of the Air)
 * 5.1.2 for the en-route minimum, ICAO Doc 8168 (PANS-OPS) for the mountainous area, the
 * departure surface and the approach clearances. Design: docs/design/mission-planning.md.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_route_plan.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_ROUTE_PLAN_PARAMS_H
#define SIM_ROUTE_PLAN_PARAMS_H

/* ---- Minimum safe altitude of a leg ---------------------------------------------------------- */

/**
 * Distance either side of a leg (and round the waypoints between legs) in which the highest terrain
 * sets the leg's minimum safe altitude, m.
 *
 * "above the highest obstacle located within 8 km of the estimated position of the aircraft" (14
 * CFR 91.177 has 4 NM, 7.4 km). Valid range 500.0 .. 20000.0 m. Source: standard: ICAO Annex 2,
 * Rules of the Air, 5.1.2 (IFR minimum levels).
 */
#define RPL_CORRIDOR_M 8000.0

/**
 * Clearance above the highest terrain of the corridor, outside mountainous areas, m.
 *
 * "at least 300 m (1 000 ft)" (14 CFR 91.177: 1000 ft). Valid range 50.0 .. 1000.0 m. Source:
 * standard: ICAO Annex 2, Rules of the Air, 5.1.2 b).
 */
#define RPL_CLR_M 300.0

/**
 * Clearance above the highest terrain of the corridor over high terrain and in mountainous areas,
 * m.
 *
 * "at least 600 m (2 000 ft)" (14 CFR 91.177: 2000 ft in designated mountainous areas). Valid range
 * 50.0 .. 1500.0 m. Source: standard: ICAO Annex 2, Rules of the Air, 5.1.2 a).
 */
#define RPL_CLR_MTN_M 600.0

/**
 * Change of terrain elevation that makes an area mountainous, m.
 *
 * "an area of changing terrain profile where the changes of terrain elevation exceed 900 m (3 000
 * ft) within a distance of 18.5 km (10.0 NM)". Valid range 100.0 .. 3000.0 m. Source: standard:
 * ICAO Doc 8168 (PANS-OPS) Volume II, definitions, mountainous area.
 */
#define RPL_RELIEF_M 900.0

/**
 * Length of the pieces of a leg whose corridor is searched for the highest and lowest terrain, m.
 *
 * Half the 18.5 km of the mountainous-area definition: the relief of a piece is taken over it and
 * its two neighbours (27.75 km), which holds every 18.5 km stretch through the piece, so no
 * mountainous stretch is missed. Valid range 1000.0 .. 20000.0 m. Source: design:
 * mission-planning.md section 2.
 */
#define RPL_CHUNK_M 9250.0

/**
 * Spacing of the points of the corridor looked at, along and across the leg, m.
 *
 * The spacing of the terrain patches along a route (tools/build_terrain.py --route-spacing): every
 * grid cell of the corridor is met. Valid range 10.0 .. 500.0 m. Source: design:
 * mission-planning.md section 2.
 */
#define RPL_STEP_M 60.0

/**
 * Part of a leg's corridor the terrain grids must hold for the leg to be given a minimum safe
 * altitude.
 *
 * A minimum from a corridor with holes would not be a minimum; 0.5 % allows the lattice points on
 * the outer edge of the outermost grid cells. Valid range 0.5 .. 1.0. Source: design:
 * mission-planning.md section 2.
 */
#define RPL_COVER_MIN 0.995

/**
 * A minimum safe altitude is rounded up to a multiple of this, m.
 *
 * Valid range 1.0 .. 100.0 m. Source: design: mission-planning.md section 2.
 */
#define RPL_MSA_ROUND_M 10.0

/* ---- Climb-out and descent ------------------------------------------------------------------- */

/**
 * Distance either side of the climb-out and of the approach path in which the terrain is checked
 * against them, m.
 *
 * The ground station's own check before this one (1 km either side); wider than the cross-track
 * error of the FMS on a leg (15 m) and its turn anticipation, narrower than the en-route corridor
 * because the aircraft is on a flown path there, not an estimated position. Valid range 100.0 ..
 * 8000.0 m. Source: assumed. Status: assumed.
 */
#define RPL_TERM_CORRIDOR_M 1000.0

/**
 * Clearance of the climb-out above the terrain, per metre flown from the departure, m/m.
 *
 * The minimum obstacle clearance of an instrument departure: 0.8 % of the distance flown (the 3.3 %
 * procedure design gradient over a 2.5 % obstacle identification surface). Valid range 0.0 .. 0.05
 * m/m. Source: standard: ICAO Doc 8168 (PANS-OPS) Volume II, departure procedures.
 */
#define RPL_DEP_MOC 0.008

/**
 * Largest clearance asked under the climb-out and the approach path, m.
 *
 * The minimum obstacle clearance of the intermediate approach segment, 150 m (the initial segment
 * has 300 m, the final 75 m). Valid range 30.0 .. 600.0 m. Source: standard: ICAO Doc 8168
 * (PANS-OPS) Volume II, approach segments.
 */
#define RPL_TERM_CLR_M 150.0

/**
 * Clearance asked under the approach path, as a part of its height above the landing point.
 *
 * The terrain must stay under a surface at half the height of the path: 3.5 deg under the 7 deg
 * final, flatter than the 8 % (4.6 deg) first section of a heliport approach surface (ICAO Annex 14
 * Volume II), so more demanding. Valid range 0.1 .. 0.9. Source: assumed. Status: assumed.
 */
#define RPL_APP_CLR_FRAC 0.5

/**
 * Distance from the departure at which the check of the climb-out begins, m.
 *
 * The automatic take-off climbs over the departure point before the FMS flies the leg; the
 * aerodrome itself is not an obstacle to its own departure (the ground station's former check began
 * there too). Valid range 0.0 .. 5000.0 m. Source: assumed. Status: assumed.
 */
#define RPL_DEP_SKIP_M 1000.0

/**
 * Distance from the landing point at which the check of the approach path begins, m.
 *
 * Inside it the path is within 50 m of the landing surface, which is the ground the grids hold.
 * Valid range 0.0 .. 2000.0 m. Source: assumed. Status: assumed.
 */
#define RPL_APP_SKIP_M 300.0

/**
 * Length of the pieces of the climb-out and of the approach checked against the terrain, m.
 *
 * Valid range 50.0 .. 2000.0 m. Source: design: mission-planning.md section 3.
 */
#define RPL_PROFILE_STEP_M 250.0

/**
 * Clearance over the highest terrain under the go-around racetracks, for the go-around terrain
 * minimum, m.
 *
 * The obstacle clearance of the final phase of a missed approach (ICAO PANS-OPS Doc 8168, 50 m),
 * more than the 15 m the flight computers keep over an obstacle (PLN_V_CLR) because the terrain
 * grids are coarser; with level ground it leaves the racetrack, 130 m above the landing point at
 * its turns, 80 m of terrain rising under it. Valid range 15.0 .. 300.0 m. Source: assumed. Status:
 * assumed.
 */
#define RPL_GA_CLR_M 50.0

/**
 * Wind assumed for the size of the go-around racetracks whose terrain is checked, m/s.
 *
 * The racetrack's radius grows with the wind at the go-around (fcs_fms_ga_radius), unknown when the
 * route is planned; 20 m/s (534 m) is the strongest of the crosswinds flown in the go-around
 * scenarios: a racetrack flown in less wind lies inside the area checked. Valid range 0.0 .. 40.0
 * m/s. Source: assumed. Status: assumed.
 */
#define RPL_GA_WIND_MS 20.0

/* ---- Performance ----------------------------------------------------------------------------- */

/**
 * Height above the model's ground at which the cruise and the climb are trimmed, m.
 *
 * Out of ground effect; the atmosphere of the trim is that of the altitude planned, given to the
 * model as density, pressure and temperature ratios. Valid range 50.0 .. 1000.0 m. Source: design:
 * mission-planning.md section 4.
 */
#define RPL_PERF_HEIGHT_M 300.0

/**
 * Height above the ground of the hover trimmed at the departure and at the destination, m.
 *
 * Three rotor diameters: out of ground effect, as the FMS's landing hover (15 m) nearly is and its
 * missed approach is. Valid range 5.0 .. 200.0 m. Source: design: mission-planning.md section 4.
 */
#define RPL_HOVER_HEIGHT_M 30.0

/**
 * Smallest power margin (power available less power required, % of the available) for a flight
 * condition to count as flyable, %.
 *
 * Room for the gusts and the manoeuvres the trim does not have; the FADEC tops the engines at the
 * limits the margin is taken from. Valid range 0.0 .. 50.0 %. Source: assumed. Status: assumed.
 */
#define RPL_MARGIN_MIN 5.0

/* ---- Report ---------------------------------------------------------------------------------- */

/**
 * Metres per kilometre, m/km.
 *
 * Valid range 1000 .. 1000 m/km. Source: definition.
 */
#define RPL_M_PER_KM 1000.0

/**
 * Watts per kilowatt, W/kW.
 *
 * Valid range 1000 .. 1000 W/kW. Source: definition.
 */
#define RPL_W_PER_KW 1000.0

/**
 * Step in which a slower cruise speed is tried when the power does not allow the planned one, m/s.
 *
 * Valid range 1.0 .. 20.0 m/s. Source: design: mission-planning.md section 4.
 */
#define RPL_SPD_STEP 5.0

/**
 * Lowest cruise speed tried when the power does not allow the planned one, m/s.
 *
 * Near the speed of least power of the helicopter model: slower does not need less. Valid range
 * 10.0 .. 75.0 m/s. Source: design: mission-planning.md section 4.
 */
#define RPL_SPD_MIN 30.0

/* ---- Fuel planning --------------------------------------------------------------------------- */

/**
 * Start, taxi and take-off allowance: this time at the fuel flow of the hover at the departure, s.
 *
 * The rotor is turning when the mission is engaged: the checks before it, the lift into the hover
 * and the acceleration, at the hover's fuel flow (more than the ground run's). Valid range 0.0 ..
 * 1800.0 s. Source: assumed. Status: assumed.
 */
#define RPL_FUEL_TO_S 180.0

/**
 * Landing allowance: this time at the fuel flow of the hover at the destination, s.
 *
 * The FMS's deceleration to the hover 15 m above the landing point and its descent to touchdown
 * take about a minute; as much again for a go-around's hover. Valid range 0.0 .. 1800.0 s. Source:
 * assumed. Status: assumed.
 */
#define RPL_FUEL_LAND_S 120.0

/**
 * Seconds in an hour, s/h.
 *
 * Valid range 3600.0 .. 3600.0 s/h. Source: definition.
 */
#define RPL_S_PER_H 3600.0

/**
 * Seconds in a minute, s/min.
 *
 * Valid range 60.0 .. 60.0 s/min. Source: definition.
 */
#define RPL_S_PER_MIN 60.0

/**
 * Divisor of a mean of two values.
 *
 * Valid range 2.0 .. 2.0. Source: definition.
 */
#define RPL_HALF_DIV 2.0

#endif /* SIM_ROUTE_PLAN_PARAMS_H */
