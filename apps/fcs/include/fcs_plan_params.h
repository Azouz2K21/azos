/* GENERATED from params/fcs_plan.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_plan_params.h
 * @brief Obstacle map and path planner of the flight management (fcs_obst.c, fcs_plan.c).
 *
 * Distances in m, altitudes in m above the route origin elevation, speeds in m/s. The
 * planner work is counted in operations: one bounding-circle test, one polygon edge of a
 * segment or point test, one node of the open-set scan or one candidate of an expansion
 * (docs/design/obstacle-avoidance.md).
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/fcs_plan.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-PLN-001 fcs_plan_params.h shall define each parameter of params/fcs_plan.ini
 *      with the value and type written there, and the compilation shall stop when an integer
 *      parameter is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_PLAN_PARAMS_H
#define FCS_PLAN_PARAMS_H

#include "fcs_core_params.h"
#include "azos/azos_types.h"

/* ---- Sizes ----------------------------------------------------------------------------------- */

/**
 * Largest number of obstacles in the obstacle map, count.
 *
 * The obstacle list of the mission data loader holds up to HAL_OBST_MAX (32) obstacles; the planner
 * keeps sets of obstacles as bits of a 32-bit word, hence at most 32. Valid range 1 .. 32 count.
 * Source: icd: HAL_OBST_MAX of the obstacle list (hal.h).
 */
#define PLN_OBST_MAX 32u

/**
 * Vertices of the polygon that stands for one inflated obstacle, count.
 *
 * An octagon: a box inflated by the margin has rounded corners, cut by one 45 deg side each; a
 * cylinder is the circumscribed octagon of its inflated circle. Turns round a corner are then 45
 * deg, which the guidance flies with little overshoot, and the area added is at most 8 % (1 / cos
 * 22.5 deg). Valid range 8 .. 8 count. Source: design: obstacle-avoidance.md section 2.
 */
#define PLN_POLY_MAX 8u

/**
 * Nodes of one search: every polygon vertex, the start and the goal, count.
 *
 * Node indices are 16-bit. Valid range 3 .. 65535 count. Source: design: obstacle-avoidance.md
 * section 3.
 */
#define PLN_NODES ((PLN_OBST_MAX * PLN_POLY_MAX) + 2u)

/**
 * Points of the planned path (route waypoints and avoidance points), count.
 *
 * The 16 route waypoints plus 32 avoidance points; point indices are 8-bit. Valid range 16 .. 255
 * count. Source: design: obstacle-avoidance.md section 4.
 */
#define PLN_PATH_MAX 48u

/* ---- Inflation ------------------------------------------------------------------------------- */

/**
 * Lateral safety margin added round every obstacle, m.
 *
 * Main rotor radius 5.1 m (10.2 m rotor of the H135 class) plus a 20 m clearance: GNSS horizontal
 * error up to 5 m (95 %, NEO-M8), lateral path-tracking error up to 10 m in turbulence and wind (L1
 * guidance, scenario tests), 5 m kept free. A channel is flown through when its gap is at least
 * twice the margin. Valid range 5.1 .. 200.0 m. Source: analysis: obstacle-avoidance.md section 2.
 */
#define PLN_MARGIN 25.0f

/**
 * Vertical clearance added above every obstacle top, m.
 *
 * The FMS altitude floor above the ground (FMS_FLOOR_HGT, 15 m): altitude-hold error of a few
 * metres, skids about 2 m below the reference point, the rest kept free. Valid range 0.0 .. 200.0
 * m. Source: design: FMS_FLOOR_HGT, obstacle-avoidance.md section 2.
 */
#define PLN_V_CLR 15.0f

/**
 * Highest altitude, above the route origin elevation, to which the planner climbs over obstacles,
 * m.
 *
 * About 1000 ft above the ground: helicopter routes stay below; a taller obstacle is flown round.
 * Valid range 0.0 .. 6000.0 m. Source: design: obstacle-avoidance.md section 3.
 */
#define PLN_ALT_MAX 300.0f

/**
 * Distance by which a search node is placed outside its polygon vertex, m.
 *
 * Keeps the legs that meet at a vertex outside the polygon in single precision; small, so that a
 * channel just wider than twice the margin keeps its nodes. Valid range 0.1 .. 20.0 m. Source:
 * design: obstacle-avoidance.md section 3.
 */
#define PLN_NODE_OFS 2.0f

/**
 * Length of a segment inside a polygon below which the segment only touches it, m.
 *
 * Single-precision rounding of a few centimetres at 10 km from the origin. Valid range 0.0 .. 1.0
 * m. Source: analysis: 24-bit mantissa at 20 km gives 2 mm; 25 times that.
 */
#define PLN_TOUCH 0.05f

/**
 * Projection of a segment on an edge normal below which the segment is parallel to the edge, m.
 *
 * Valid range 0.0 .. 1.0 m. Source: analysis: rounding of the dot product.
 */
#define PLN_EPS_DEN 1.0e-6f

/**
 * Ratio of the vertex radius to the inscribed radius of a regular octagon, 1 / cos 22.5 deg.
 *
 * Valid range 1.0823 .. 1.0824. Source: definition.
 */
#define PLN_OCT_SEC 1.0823922f

/**
 * Corner cut of the octagon round an inflated box, tan 22.5 deg (sqrt 2 - 1) of the margin.
 *
 * The 45 deg side is then tangent to the margin circle of the box corner. Valid range 0.4142 ..
 * 0.4143. Source: definition.
 */
#define PLN_OCT_CHAMFER 0.41421356f

/**
 * Angle between two vertices of the octagon, rad.
 *
 * Valid range 0.785 .. 0.786 rad. Source: definition.
 */
#define PLN_OCT_STEP (FCS_PI / 4.0f)

/* ---- Path ------------------------------------------------------------------------------------ */

/**
 * Largest ground speed on a leg to an avoidance point, m/s.
 *
 * Above the 15 m/s change to forward flight, so that L1 guidance flies the legs; at 20 m/s a
 * fly-over turn of 45 deg overshoots by about 20 m to the outside, away from the obstacle. Valid
 * range 5.0 .. 75.0 m/s. Source: analysis: obstacle-avoidance.md section 4.
 */
#define PLN_AVOID_SPD 20.0f

/**
 * Distance before the first avoidance point of a leg where the speed is reduced, m.
 *
 * From 40 m/s to 20 m/s at the autopilot's 1.5 m/s^2 (GUI_SPD_ACC_AP) takes 400 m, 600 m with the
 * speed loop's lag; a slow-down point is put there when the leg is longer. Valid range 0.0 ..
 * 5000.0 m. Source: analysis: (40^2 - 20^2) / (2 x 1.5) = 400 m, plus 50 %.
 */
#define PLN_SLOW_D 600.0f

/**
 * Fraction of the FMS climb rate counted on when a climb over an obstacle is planned.
 *
 * Leaves a quarter for a slower climb (heavy aircraft, hot day, speed above the target). Valid
 * range 0.1 .. 1.0. Source: design: obstacle-avoidance.md section 3.
 */
#define PLN_CLIMB_K 0.75f

/**
 * Cost, in metres of path, of each metre climbed above the leg level (and descended again), m/m.
 *
 * One metre for the climb and one for the descent: a climb over is chosen when the detour round is
 * longer than the extra height flown twice. Valid range 0.0 .. 100.0 m/m. Source: design:
 * obstacle-avoidance.md section 3.
 */
#define PLN_CLIMB_W 2.0f

/**
 * Distance below which two consecutive path points are merged, m.
 *
 * Valid range 0.5 .. 50.0 m. Source: design: obstacle-avoidance.md section 4.
 */
#define PLN_PT_MIN 5.0f

/* ---- Landing --------------------------------------------------------------------------------- */

/**
 * Length of the straight final approach kept clear before the landing point, m.
 *
 * The shortest final leg of a route (FMS_FINAL_MIN): the 7 deg glide path from 76 m. Valid range
 * 100.0 .. 5000.0 m. Source: design: FMS_FINAL_MIN.
 */
#define PLN_FINAL_LEN 500.0f

/**
 * Final approach directions tried: along the last leg, into the wind, then every PLN_FINAL_STEP,
 * count.
 *
 * Valid range 1 .. 36 count. Source: design: obstacle-avoidance.md section 5.
 */
#define PLN_FINAL_DIRS 12u

/**
 * Angle between two final approach directions tried, rad.
 *
 * 30 deg: twelve directions round the landing point. Valid range 0.1 .. 3.15 rad. Source: design:
 * obstacle-avoidance.md section 5.
 */
#define PLN_FINAL_STEP (FCS_PI / 6.0f)

/**
 * Wind speed above which the into-wind final is tried second, m/s.
 *
 * Valid range 0.0 .. 30.0 m/s. Source: design: obstacle-avoidance.md section 5.
 */
#define PLN_WIND_MIN 3.0f

/**
 * Distance round the landing point whose obstacles set the height of a steep approach, m.
 *
 * A steep approach arrives above the landing point higher than every obstacle this close, then
 * descends vertically in the column of radius PLN_MARGIN. Valid range 0.0 .. 1000.0 m. Source:
 * design: obstacle-avoidance.md section 5.
 */
#define PLN_LAND_RING 100.0f

/**
 * Lowest height above the landing point of the point where a steep approach starts its vertical
 * descent, m.
 *
 * Twice the FMS hover height (FMS_HOVER_HGT). Valid range 15.0 .. 300.0 m. Source: design:
 * obstacle-avoidance.md section 5.
 */
#define PLN_STEEP_HGT 30.0f

/* ---- Work ------------------------------------------------------------------------------------ */

/**
 * Planner operations per FMS step, count.
 *
 * Measured on the host at about 10 ns per operation (unit test "planner: bounded work per step"):
 * about 30 us of the 300 us FMS budget (FMS_BUDGET_US). Valid range 100 .. 1000000 count. Source:
 * analysis: obstacle-avoidance.md section 6.
 */
#define PLN_OPS_STEP 3000u

/**
 * Planner operations after which a plan is abandoned, count.
 *
 * 2000 FMS steps (50 s): far above the planning of 32 obstacles measured in the unit tests. Valid
 * range 1000 .. 4294967295 count. Source: analysis: obstacle-avoidance.md section 6.
 */
#define PLN_OPS_MAX 6000000u

/**
 * Most operations one unit of planner work does, count.
 *
 * The largest units are a node scan of a search, a candidate test against every obstacle
 * (PLN_OBST_MAX x (PLN_POLY_MAX + 1)) and the walk back of a path: all below twice the node count.
 * Valid range 1 .. 1000000 count. Source: analysis: obstacle-avoidance.md section 6.
 */
#define PLN_UNIT_OPS (PLN_NODES * 2u)

/**
 * Path cost of a node not reached, m.
 *
 * Valid range 1.0e20 .. 3.0e38 m. Source: definition.
 */
#define PLN_INF 1.0e30f

/* ---- Flight management ----------------------------------------------------------------------- */

/**
 * Step to which the start position and altitude of a plan are rounded, m.
 *
 * Every lane plans with the same start, wind and route, and must find the same path (the lanes
 * compare the path CRC): rounding takes away the last-bit differences of the navigation solutions;
 * 1 m is small against the 25 m margin. Valid range 0.01 .. 10.0 m. Source: design:
 * obstacle-avoidance.md section 8.
 */
#define PLN_START_Q 1.0f

/**
 * Time ahead, at the present ground velocity, of the lead-in point a plan in forward flight starts
 * from, s.
 *
 * The aircraft cannot leave its present track at once: the FMS rolls to its planning bank
 * FMS_PHI_TURN at FMS_PHI_RATE (2 s) and the attitude loop follows that ramp about 0.35 s behind.
 * Planned from where it is, a first leg at an angle to the track was flown up to 20 m off on the
 * side the aircraft turns from, beyond the 10 m tracking allowance of PLN_MARGIN (13-20 m inside
 * the path in the shifted-obstacle sweep); planned from the point it reaches straight ahead in 2.5
 * s, the turn onto the first leg is a planned fly-by turn. Valid range 0.0 .. 10.0 s. Source:
 * analysis: obstacle-avoidance.md section 8, tools/obstacle_sweep.py.
 */
#define PLN_LEAD_S 2.5f

/**
 * Step to which the ground velocity giving the lead-in point is rounded, m/s.
 *
 * Every lane must start the plan from the same lead-in point (the lanes compare the path CRC):
 * rounding takes away the last-bit differences of the navigation solutions; 1 m/s moves the point
 * by at most 1.25 m along each axis at PLN_LEAD_S, small against the 25 m margin. Valid range 0.1
 * .. 5.0 m/s. Source: design: obstacle-avoidance.md section 8.
 */
#define PLN_VEL_Q 1.0f

/**
 * Step to which the wind components given to the planner are rounded, m/s.
 *
 * As PLN_START_Q: the into-wind final must be the same in every lane. Valid range 0.1 .. 5.0 m/s.
 * Source: design: obstacle-avoidance.md section 8.
 */
#define PLN_WIND_Q 1.0f

/**
 * Longest wait, after a route is loaded, for the obstacle list of that route, ms.
 *
 * The mission data loader sends the list after the route under the same upload number: up to 1.94 s
 * for 32 obstacles on CAN-B (avionics-buses.md section 3), then FMS_AGREE_MS for the lanes to
 * agree; 3 s covers both. Then the plan fails (FMS NO PATH). Valid range 100 .. 60000 ms. Source:
 * icd: avionics-buses.md section 3, obstacle segments.
 */
#define PLN_OBST_WAIT_MS 3000u

/**
 * Largest distance between the present position and the start of the path when the mission starts,
 * m.
 *
 * The first leg is flown from the present position: farther than this from the start the plan made
 * for, the first leg could cut a margin, and the FMS plans again from where the aircraft is
 * (hovering while it plans). 10 m is the 25 m margin less the 15 m kept for GNSS and tracking.
 * Valid range 1.0 .. 100.0 m. Source: design: obstacle-avoidance.md section 8.
 */
#define PLN_JOIN_D 10.0f

/**
 * Horizontal distance from an obstacle below which the OBSTACLE caution comes on, m.
 *
 * The margin PLN_MARGIN less its 10 m path-tracking allowance: closer than this the tracking error
 * has used up its share; still 5.1 m rotor radius + 5 m GNSS error + 5 m free. Valid range 5.1 ..
 * 25.0 m. Source: design: obstacle-avoidance.md section 8.
 */
#define PLN_PROX_D 15.0f

/**
 * Height above an obstacle's top below which it counts for the OBSTACLE caution, m.
 *
 * The vertical clearance PLN_V_CLR less 5 m of altitude-hold error over the obstacle. Valid range
 * 0.0 .. 15.0 m. Source: design: obstacle-avoidance.md section 8.
 */
#define PLN_PROX_V 10.0f

/**
 * Shaker level at the proximity distance PLN_PROX_D, rising to 1 at the obstacle.
 *
 * Clearly felt from the first moment, like the other shaker cues at their onset. Valid range 0.1 ..
 * 1.0. Source: design: obstacle-avoidance.md section 8. Status: assumed.
 */
#define PLN_PROX_CUE 0.5f

/**
 * Largest descent rate of the vertical descent of a steep approach, m/s.
 *
 * Vertical descent at no airspeed: vortex-ring risk grows from about a third of the hover induced
 * velocity (about 11 m/s for 2.9 t on a 10.2 m rotor); 1.5 m/s (300 ft/min) stays well below that
 * and below the VRS cue onset CUE_VRS_SINK_ONSET (4 m/s). Valid range 0.5 .. 4.0 m/s. Source:
 * analysis: obstacle-avoidance.md section 8. Status: assumed.
 */
#define PLN_STEEP_VS 1.5f

/**
 * Longest climb-out of a go-around before its first turn, m.
 *
 * The climb of FMS_MA_HGT (150 m) at the planner's climb, PLN_CLIMB_K (75 %) of the FMS climb rate
 * (4 m/s), at FMS_MA_SPD (30 m/s) takes 1500 m along the final track; a slower climb (one engine
 * out) goes on in the turns, whose obstacles are counted from the altitude reached. Valid range
 * 100.0 .. 5000.0 m. Source: analysis: FMS_MA_HGT, FMS_CLIMB_MAX, PLN_CLIMB_K, FMS_MA_SPD,
 * docs/design/obstacle-avoidance.md section 9.
 */
#define PLN_GA_LEN 1500.0f

/**
 * Distance before the landing point of the nearer re-entry fix of a go-around, m.
 *
 * Tried when no racetrack to the fix FMS_FIX_DIST (3 km) out is clear: the second half circle 1 km
 * nearer. Re-entered at the missed-approach level 150 m above the landing point, the approach path
 * there is 260 m above it, so the final starts level and joins the path from below. Valid range
 * 1000.0 .. 3000.0 m. Source: analysis: fcs_fms_app_height, FMS_MA_HGT,
 * docs/design/obstacle-avoidance.md section 9.
 */
#define PLN_GA_FIX_NEAR 2000.0f

/**
 * Pieces of a go-around half circle checked against the obstacles, count.
 *
 * Each piece is checked as the triangle of its chord and the tangents at its ends, which holds the
 * arc: 15 deg pieces stand out of the arc by at most 0.9 % of the radius (3 m at 343 m), inside the
 * 5 m the margin keeps free. Valid range 4 .. 64 count. Source: analysis:
 * docs/design/obstacle-avoidance.md section 9.
 */
#define PLN_GA_ARC_N 12u

/**
 * Path points in one telemetry frame, count.
 *
 * 8 points of 20 bytes: 160 of the 332 bytes left in the telemetry frame (HAL_BUS_MAX). Valid range
 * 1 .. 48 count. Source: icd: fcs_fms_tlm_t (fcs_fms.h).
 */
#define PLN_TLM_PAGE 8u

/**
 * Time each page of the path stays in the telemetry, ms.
 *
 * Twice the period of the slowest reader, the simulator's 4 Hz status (ST_STATUS_HZ), so that every
 * page is read whatever the phase; 6 pages of 48 points take 3 s. Valid range 25 .. 5000 ms.
 * Source: icd: ground-station-protocol.md, mission status.
 */
#define PLN_TLM_HOLD_MS 500u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((PLN_OBST_MAX) >= 1u) && ((PLN_OBST_MAX) <= 32u), prm_PLN_OBST_MAX);
AZOS_STATIC_ASSERT(((PLN_POLY_MAX) >= 8u) && ((PLN_POLY_MAX) <= 8u), prm_PLN_POLY_MAX);
AZOS_STATIC_ASSERT(((PLN_NODES) >= 3u) && ((PLN_NODES) <= 65535u), prm_PLN_NODES);
AZOS_STATIC_ASSERT(((PLN_PATH_MAX) >= 16u) && ((PLN_PATH_MAX) <= 255u), prm_PLN_PATH_MAX);
AZOS_STATIC_ASSERT(((PLN_FINAL_DIRS) >= 1u) && ((PLN_FINAL_DIRS) <= 36u), prm_PLN_FINAL_DIRS);
AZOS_STATIC_ASSERT(((PLN_OPS_STEP) >= 100u) && ((PLN_OPS_STEP) <= 1000000u), prm_PLN_OPS_STEP);
AZOS_STATIC_ASSERT((PLN_OPS_MAX) >= 1000u, prm_PLN_OPS_MAX);
AZOS_STATIC_ASSERT(((PLN_UNIT_OPS) >= 1u) && ((PLN_UNIT_OPS) <= 1000000u), prm_PLN_UNIT_OPS);
AZOS_STATIC_ASSERT(((PLN_OBST_WAIT_MS) >= 100u) && ((PLN_OBST_WAIT_MS) <= 60000u), prm_PLN_OBST_WAIT_MS);
AZOS_STATIC_ASSERT(((PLN_GA_ARC_N) >= 4u) && ((PLN_GA_ARC_N) <= 64u), prm_PLN_GA_ARC_N);
AZOS_STATIC_ASSERT(((PLN_TLM_PAGE) >= 1u) && ((PLN_TLM_PAGE) <= 48u), prm_PLN_TLM_PAGE);
AZOS_STATIC_ASSERT(((PLN_TLM_HOLD_MS) >= 25u) && ((PLN_TLM_HOLD_MS) <= 5000u), prm_PLN_TLM_HOLD_MS);

/* ---- Consistency checks ---------------------------------------------------------------------- */

#if PLN_NODES > 65535u
#error "planner node indices are 16-bit"
#endif
#if PLN_TLM_PAGE > PLN_PATH_MAX
#error "a telemetry page holds at most the whole path"
#endif
#if PLN_OBST_MAX > 32u
#error "obstacle sets are 32-bit words"
#endif

#endif /* FCS_PLAN_PARAMS_H */
