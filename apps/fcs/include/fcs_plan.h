/**
 * @file fcs_plan.h
 * @brief Path planner of the flight management: a path from the present position (or the
 *        departure) through the route's waypoints to the last one that keeps every leg outside
 *        the inflated obstacles of the obstacle map, going round them, over them, or through a
 *        gap between them.
 *
 * The planner is a job: fcs_plan_start sets it up, each call of fcs_plan_step does at most a
 * given number of operations (plus one unit of work) and keeps its state for the next call, so
 * a plan is spread over several FMS steps. All memory is in fcs_plan_t; nothing is allocated.
 *
 * Per route leg it searches a visibility graph of the octagons' vertices with A* (Euclidean
 * heuristic), taking obstacles into the search only when the path found crosses them (the
 * shortest path round a subset that crosses no other obstacle is the shortest round all of
 * them). Two altitudes are tried for each leg: the leg's own (every obstacle whose raised top is
 * above the lowest altitude the aircraft can have on the leg is flown round) and a climb over
 * the obstacles in the way (up to PLN_ALT_MAX, only if the climb gradient allows); the shorter
 * path wins, each metre climbed counting PLN_CLIMB_W metres. A landing point gets a straight
 * final approach clear of obstacles along the last leg, into the wind or from another direction,
 * or else a steep approach: a hover above the landing point higher than every obstacle round it
 * and a vertical descent. See docs/design/obstacle-avoidance.md.
 *
 * Requirements: HLR-FCS-142 to HLR-FCS-145 in docs/do178c/SRS-HLR.md.
 */
#ifndef FCS_PLAN_H
#define FCS_PLAN_H

#include "azos/azos_types.h"
#include "hal.h"
#include "fcs_obst.h"
#include "fcs_plan_params.h"

/** Flags of a path point. */
enum {
    PLN_F_START = 1u << 0,           /**< The start of the path: the present position or the departure. */
    PLN_F_AVOID = PLN_F_START << 1u, /**< Point added by the planner round an obstacle. */
    PLN_F_CLIMB = PLN_F_AVOID << 1u, /**< Point at the raised altitude of a climb over obstacles. */
    PLN_F_HOLD = PLN_F_CLIMB << 1u,  /**< Last point of a climb: no descent toward later points before it. */
    PLN_F_FINAL = PLN_F_HOLD << 1u,  /**< Start of the straight final approach chosen by the planner. */
    PLN_F_STEEP = PLN_F_FINAL << 1u, /**< Hover above the landing point, then a vertical descent to it. */
    PLN_F_SLOW = PLN_F_STEEP << 1u   /**< Where the speed falls to PLN_AVOID_SPD before an avoidance point. */
};

/** Planner state. */
typedef enum {
    PLN_IDLE = 0, /**< No plan. */
    PLN_BUSY,     /**< Planning. */
    PLN_DONE,     /**< Path ready. */
    PLN_FAILED,   /**< No path: see fcs_plan_err_t. */
    PLN_STATE_COUNT
} fcs_plan_state_t;

/** Why a plan failed. */
typedef enum {
    PLN_E_NONE = 0, /**< No failure. */
    PLN_E_GOAL,     /**< A waypoint (or the landing point's descent column) is inside an obstacle's margin. */
    PLN_E_NO_PATH,  /**< No path round or over the obstacles to a waypoint. */
    PLN_E_FULL,     /**< The path needs more than PLN_PATH_MAX points. */
    PLN_E_WORK,     /**< More than PLN_OPS_MAX operations. */
    PLN_E_COUNT
} fcs_plan_err_t;

/** One point of the planned path. */
typedef struct {
    azos_f32 n;     /**< North of the route reference point, m. */
    azos_f32 e;     /**< East of the route reference point, m. */
    azos_f32 alt;   /**< Altitude, m above the route reference elevation. */
    azos_f32 spd;   /**< Ground speed on the leg to this point, m/s. */
    azos_u8 type;   /**< HAL_WPT_*. */
    azos_u8 flags;  /**< PLN_F_*. */
    azos_u8 wpt;    /**< Route waypoint this point is, or leads to. */
    azos_u8 pad;    /**< Always 0. */
} fcs_plan_pt_t;

/** One waypoint of a route in the frame of the route's reference point. */
typedef struct {
    azos_f32 n, e;    /**< North and east of the reference point, m. */
    azos_f32 alt;     /**< Altitude above the reference elevation, m. */
    azos_f32 spd;     /**< Ground speed on the leg to this waypoint, m/s. */
    azos_u8 type;     /**< HAL_WPT_*. */
    azos_u8 pad[HAL_WORD_PAD_BYTES]; /**< Alignment (zero). */
} fcs_wpt_t;

/**
 * A route in metres: the uploaded route (hal_route_t, WGS-84) in the frame of its reference
 * point (north and east of it, the azimuthal-equidistant projection about it: the frame of the
 * route's obstacle list), altitudes above the reference elevation (fcs_fms_route_local).
 */
typedef struct {
    azos_u32 id;                    /**< Upload number, 0 = none. */
    azos_u8 n;                      /**< Waypoints used. */
    azos_u8 pad[HAL_WORD_PAD_BYTES]; /**< Alignment (zero). */
    azos_f32 elev;                  /**< Reference elevation above mean sea level, m. */
    fcs_wpt_t wpt[HAL_ROUTE_MAX];   /**< Waypoints in flying order. */
    azos_u32 crc;                   /**< CRC-32 of the uploaded route. */
} fcs_route_t;

/** What to plan. */
typedef struct {
    fcs_route_t route;  /**< The loaded route; altitudes above its reference elevation. */
    fcs_pt_t start;     /**< Present position or departure, m. */
    azos_f32 start_alt; /**< Altitude there, m above the route origin elevation. */
    azos_u8 first;      /**< First route waypoint to fly to. */
    fcs_pt_t wind;      /**< Wind velocity (toward), m/s. */
    azos_f32 climb;     /**< FMS climb rate, m/s (FMS_CLIMB_MAX, FMS_CLIMB_OEI with one engine out). */
} fcs_plan_req_t;

/** Path search over one leg (internal). */
typedef struct {
    azos_u32 rel;               /**< Obstacles flown round. */
    azos_u32 band;              /**< Obstacles flown over: their entry is checked against the climb. */
    azos_u32 set;               /**< Obstacles whose vertices are search nodes. */
    azos_u32 add;               /**< Obstacles whose vertices are still to be added. */
    azos_f32 h;                 /**< Altitude of the search, m. */
    azos_f32 cum;               /**< Path length before segment s, m. */
    azos_f32 len;               /**< Path length, m. */
    azos_f32 c2t;               /**< Where on segment c2s the last obstacle flown over is left (0 .. 1). */
    azos_u16 nn;                /**< Nodes: 0 the leg start, 1 its end, then obstacle vertices. */
    azos_u16 u;                 /**< Node being expanded. */
    azos_u16 cand;              /**< Next candidate of the expansion. */
    azos_u16 m;                 /**< Nodes on the path found. */
    azos_u16 s;                 /**< Segment being checked. */
    azos_u16 c2s;               /**< Segment where the last obstacle flown over is left. */
    azos_u8 bo;                 /**< Obstacle whose vertices are being added. */
    azos_u8 bv;                 /**< Its vertex. */
    azos_u8 j;                  /**< Obstacle being checked. */
    azos_u8 ret;                /**< Stage to return to. */
    azos_bool ok;               /**< Path found. */
    azos_bool crossed;          /**< The path flies over an obstacle. */
    fcs_pt_t np[PLN_NODES];     /**< Node positions, m. */
    azos_f32 ng[PLN_NODES];     /**< Path length from the start, m. */
    azos_u16 npar[PLN_NODES];   /**< Previous node on the best path. */
    azos_u8 nst[PLN_NODES];     /**< New, open or closed. */
    azos_u16 seq[PLN_NODES];    /**< Nodes of the path found, start to end. */
} fcs_plan_sv_t;

/** One leg: a path from the tail of the path to a target point (internal). */
typedef struct {
    fcs_pt_t a;                 /**< Leg start (the path's tail). */
    fcs_pt_t t;                 /**< Leg end. */
    azos_f32 z_a;               /**< Lowest altitude at the leg start, m. */
    azos_f32 level;             /**< Level of the leg, m. */
    azos_f32 z_lo;              /**< Lowest altitude on the leg, m. */
    azos_f32 spd;               /**< Route speed of the leg, m/s. */
    azos_f32 grad;              /**< Climb gradient counted on, m/m. */
    azos_f32 hb;                /**< Climb altitude, m. */
    azos_f32 cost;              /**< Cost of the best path, m. */
    azos_f32 best_len;          /**< Length of the best path, m. */
    azos_f32 best_h;            /**< Altitude flown up to the climb's end, m. */
    azos_f32 c2t;               /**< Climb end on segment c2s (0 .. 1). */
    azos_u32 rel_lo;            /**< Obstacles above the lowest altitude on the leg. */
    azos_u32 esc;               /**< Obstacles whose margin holds the leg start. */
    azos_u32 hit;               /**< Obstacles the straight leg crosses. */
    azos_u16 c2s;               /**< Segment of the climb end. */
    azos_u8 nb;                 /**< Points of the best path, start and end included. */
    azos_u8 ret;                /**< Stage to return to. */
    azos_u8 wpt;                /**< Route waypoint the leg leads to. */
    azos_bool allow_b;          /**< A climb may be tried. */
    azos_bool climb;            /**< The best path climbs over obstacles. */
    azos_bool ok;               /**< A path was found. */
    azos_bool full;             /**< A path was found but had too many points. */
    fcs_pt_t q[PLN_PATH_MAX];   /**< Best path, start to end. */
} fcs_plan_leg_t;

/** The planner job. */
typedef struct {
    azos_u8 state;                       /**< fcs_plan_state_t. */
    azos_u8 err;                         /**< fcs_plan_err_t. */
    azos_u8 bad;                         /**< Route waypoint at fault. */
    azos_u8 n;                           /**< Points of the path. */
    fcs_plan_pt_t path[PLN_PATH_MAX];    /**< The path; point 0 is the start. */
    azos_u32 crc;                        /**< CRC-32 of the path (changes with every new path). */
    azos_u32 ops;                        /**< Operations of this plan. */
    azos_u32 ops_step;                   /**< Operations of the last step. */
    azos_u32 steps;                      /**< Steps of this plan. */

    fcs_plan_req_t req;                  /**< What is planned. */
    const fcs_obst_map_t *map;           /**< The obstacle map (unchanged while planning). */
    azos_u8 st;                          /**< Stage. */
    azos_u8 k;                           /**< Route leg. */
    azos_u8 i;                           /**< Waypoint or path point being checked. */
    azos_u8 j;                           /**< Obstacle being checked. */
    azos_u8 c;                           /**< Final approach direction tried. */
    azos_bool flag;                      /**< Stage flag: blocked, or candidate refused. */
    fcs_pt_t tail;                       /**< Last point of the path. */
    azos_f32 z_tail;                     /**< Lowest altitude there, m. */
    fcs_pt_t f;                          /**< Final approach point or steep approach point. */
    azos_f32 hs;                         /**< Steep approach height, m. */
    azos_u32 fin_rel;                    /**< Obstacles above the final approach path. */
    fcs_pt_t tri_a;                      /**< Fly-by turn area of the point being checked: on the leg in, */
    fcs_pt_t tri_b;                      /**< the point, */
    fcs_pt_t tri_c;                      /**< and on the leg out. */
    azos_u32 rel_pt[PLN_PATH_MAX];       /**< Obstacles relevant to the leg to each point. */
    fcs_plan_leg_t lj;                   /**< Leg being planned. */
    fcs_plan_sv_t sv;                    /**< Search being run. */
} fcs_plan_t;

void fcs_plan_reset(fcs_plan_t *p);
void fcs_plan_start(fcs_plan_t *p, const fcs_plan_req_t *req, const fcs_obst_map_t *map);
void fcs_plan_step(fcs_plan_t *p, azos_u32 budget);

#endif /* FCS_PLAN_H */
