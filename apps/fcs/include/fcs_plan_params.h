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

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((PLN_OBST_MAX) >= 1u) && ((PLN_OBST_MAX) <= 32u), prm_PLN_OBST_MAX);
AZOS_STATIC_ASSERT(((PLN_POLY_MAX) >= 8u) && ((PLN_POLY_MAX) <= 8u), prm_PLN_POLY_MAX);
AZOS_STATIC_ASSERT(((PLN_NODES) >= 3u) && ((PLN_NODES) <= 65535u), prm_PLN_NODES);
AZOS_STATIC_ASSERT(((PLN_PATH_MAX) >= 16u) && ((PLN_PATH_MAX) <= 255u), prm_PLN_PATH_MAX);
AZOS_STATIC_ASSERT(((PLN_FINAL_DIRS) >= 1u) && ((PLN_FINAL_DIRS) <= 36u), prm_PLN_FINAL_DIRS);
AZOS_STATIC_ASSERT(((PLN_OPS_STEP) >= 100u) && ((PLN_OPS_STEP) <= 1000000u), prm_PLN_OPS_STEP);
AZOS_STATIC_ASSERT((PLN_OPS_MAX) >= 1000u, prm_PLN_OPS_MAX);
AZOS_STATIC_ASSERT(((PLN_UNIT_OPS) >= 1u) && ((PLN_UNIT_OPS) <= 1000000u), prm_PLN_UNIT_OPS);

/* ---- Consistency checks ---------------------------------------------------------------------- */

#if PLN_NODES > 65535u
#error "planner node indices are 16-bit"
#endif
#if PLN_OBST_MAX > 32u
#error "obstacle sets are 32-bit words"
#endif

#endif /* FCS_PLAN_PARAMS_H */
