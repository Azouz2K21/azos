/**
 * @file fcs_fms.h
 * @brief Flight management (FMS): automatic missions along an uploaded route.
 *
 * The FMS runs in partition P0 of every lane, once per major frame (40 Hz). It flies a route
 * of up to HAL_ROUTE_MAX waypoints uploaded through the HAL mission data loader: automatic
 * take-off, climb, en-route navigation with fly-by turns, top of descent, a steep helicopter
 * approach to a hover above the landing point and the automatic landing, with go-around and
 * one-engine-inoperative handling. It computes references for the existing guidance (bank,
 * speed, velocity, heading and vertical speed), above the dissimilar control laws, from the
 * voted navigation solution, so that every lane computes the same commands.
 *
 * With the obstacle list uploaded with the route (fcs_fms_path.c), the FMS flies a path planned
 * round, over or through the obstacles (fcs_plan.c) instead of the route itself, watches the
 * distance to the obstacles and stops in a hover when there is no path or an obstacle is too
 * close (docs/design/obstacle-avoidance.md).
 *
 * The route is uploaded as WGS-84 positions (hal_route_t). Each leg is flown in the frame of its
 * end point (fcs_geo.h), written in the coordinates of the route: metres north and east of the
 * route's reference point. A leg of any length is then the great circle to its end and the
 * distance to go is true; the obstacle list and the path planner stay in the frame of the
 * reference point (docs/design/long-range-navigation.md).
 *
 * Requirements: HLR-FCS-120 to HLR-FCS-134, HLR-FCS-140 to HLR-FCS-149 and HLR-FCS-250 to
 * HLR-FCS-253 in docs/do178c/SRS-HLR.md.
 */
#ifndef FCS_FMS_H
#define FCS_FMS_H

#include "azos/azos_types.h"
#include "fcs_fms_params.h"
#include "fcs_geo.h"
#include "fcs_obst.h"
#include "fcs_plan.h"
#include "fcs_vis.h"
#include "hal.h"

/** Detection points of the FMS. Each is reported as its own fault (FLT_FMS_* in fcs_types.h)
 *  through the FCS status message to the fault management of P2. */
typedef enum {
    FMS_FLT_ROUTE_CRC = 0,  /**< Upload rejected: CRC mismatch. */
    FMS_FLT_ROUTE_COUNT,    /**< Upload rejected: waypoint count. detail: count. */
    FMS_FLT_ROUTE_VALUE,    /**< Upload rejected: value not finite or out of range. detail: waypoint. */
    FMS_FLT_ROUTE_TYPE,     /**< Upload rejected: unknown waypoint type. detail: waypoint. */
    FMS_FLT_ROUTE_LAND,     /**< Upload rejected: landing point missing or not last. detail: waypoint. */
    FMS_FLT_ROUTE_LEG,      /**< Upload rejected: leg too short. detail: waypoint. */
    FMS_FLT_ROUTE_FINAL,    /**< Upload rejected: final leg too short. detail: waypoint. */
    FMS_FLT_ROUTE_MISMATCH, /**< Lanes disagree on the route. detail: disagreeing lane bits. */
    FMS_FLT_SEQUENCE,       /**< Leg sequencing error. detail: active waypoint. */
    FMS_FLT_UNSTABLE,       /**< Unstable approach: go-around. detail: gate bits (FMS_GATE_*). */
    FMS_FLT_GA_LIMIT,       /**< Go-around limit reached: hover hold. detail: go-arounds. */
    FMS_FLT_BANK_LIMIT,     /**< Guidance limit: bank command saturated. detail: active waypoint. */
    FMS_FLT_PATH_LIMIT,     /**< Guidance limit: vertical path not held. detail: active waypoint. */
    FMS_FLT_NAV_LOST,       /**< Navigation data invalid with FMS engaged: FMS dropped. */
    FMS_FLT_NAV_RANGE,      /**< Navigation data not finite: FMS step skipped. */
    FMS_FLT_ELEV,           /**< Ground elevation from the radar altimeter differs from the
                                 flight-plan aerodrome elevation. detail: 1 departure, 2 destination. */
    FMS_FLT_DISAGREE,       /**< Lanes disagree on the active route, leg or phase. detail: lane bits. */
    FMS_FLT_OBST_CRC,       /**< Obstacle list refused: CRC mismatch. */
    FMS_FLT_OBST_VALUE,     /**< Obstacle list refused: count, shape, position, size, heading or
                                 height. detail: obstacle. */
    FMS_FLT_OBST_MISMATCH,  /**< Lanes disagree on the obstacle list. detail: disagreeing lane bits. */
    FMS_FLT_OBST_MISSING,   /**< No agreed obstacle list for the loaded route in PLN_OBST_WAIT_MS. */
    FMS_FLT_PLAN_GOAL,      /**< No path: a waypoint or the landing column is inside an obstacle's
                                 margin. detail: waypoint. */
    FMS_FLT_NO_PATH,        /**< No path round or over the obstacles (or path too long, or the work
                                 limit). detail: waypoint. */
    FMS_FLT_PROXIMITY,      /**< Closer to an obstacle than PLN_PROX_D. detail: obstacle. */
    FMS_FLT_GA_BLOCKED,     /**< Go-around climb-out blocked by an obstacle (or the rest of the go-around
                                 by a sensed one found during it): hover. detail: obstacle. */
    FMS_FLT_ROUTE_TERRAIN,  /**< Upload rejected: a leg below its minimum safe altitude. detail: waypoint. */
    FMS_FLT_BELOW_MSA,      /**< In a mission, below the minimum safe altitude of the active leg. detail: waypoint. */
    FMS_FLT_FUEL_DEST,      /**< Fuel predicted at the destination below the final reserve. */
    FMS_FLT_GA_STRAIGHT,    /**< No go-around racetrack clear: climb straight ahead to a safe altitude
                                 and hover there. detail: obstacle, FMS_GA_TERRAIN for the terrain. */
    FMS_FLT_GA_OTHER,       /**< The first go-around racetrack tried was not clear: another is flown.
                                 detail: the way flown (FMS_GA_*). */
    FMS_FLT_GA_NO_TERRAIN,  /**< Go-around flown without a terrain check: the route declares no
                                 go-around terrain minimum. */
    FMS_FLT_COUNT
} fcs_fms_flt_t;

/** Ways of a go-around (fcs_fms_t::ga_way), in the order they are tried (fcs_fms_ga_plan). */
enum {
    FMS_GA_NONE = 0,     /**< No go-around planned. */
    FMS_GA_RIGHT,        /**< Racetrack to the right, the re-entry fix FMS_FIX_DIST out. */
    FMS_GA_LEFT,         /**< Racetrack to the left, the same fix. */
    FMS_GA_RIGHT_NEAR,   /**< Racetrack to the right, the re-entry fix PLN_GA_FIX_NEAR out. */
    FMS_GA_LEFT_NEAR,    /**< Racetrack to the left, that fix. */
    FMS_GA_STRAIGHT,     /**< No racetrack clear: straight ahead to a safe altitude, then hover. */
    FMS_GA_BLOCKED       /**< The climb-out blocked: hover where the go-around began, climbing. */
};

/** Detail of FMS_FLT_GA_STRAIGHT and FMS_FLT_GA_BLOCKED when the terrain is in the way. */
#define FMS_GA_TERRAIN AZOS_U8_MAX

/** Segments of a go-around flown (fcs_fms_t::ga_seg). */
enum {
    FMS_GA_SEG_NONE = 0, /**< Not flying a go-around's segments (hover, or no go-around). */
    FMS_GA_SEG_CLIMB,    /**< Climb-out straight ahead along the final track. */
    FMS_GA_SEG_TURN1,    /**< First half circle, onto the outbound leg. */
    FMS_GA_SEG_OUT,      /**< Outbound leg, parallel to the final track. */
    FMS_GA_SEG_TURN2     /**< Second half circle, onto the final track at the re-entry fix. */
};

/** Gate bits of the unstable-approach fault detail. */
enum {
    FMS_GATE_PATH = 1u << 0, /**< Off the glide path. */
    FMS_GATE_FAST = 1u << 1, /**< Too fast. */
    FMS_GATE_SLOW = FMS_GATE_FAST << 1u, /**< Too slow. */
    FMS_GATE_TRACK = FMS_GATE_SLOW << 1u /**< Off the final track. */
};

/** FMS faults reported to P2 (bit f of active: fault f active, with detail[f]). */
typedef struct {
    azos_u32 active;                 /**< Active faults, bit per fcs_fms_flt_t. */
    azos_u8 detail[FMS_FLT_COUNT];   /**< Detail of each fault. */
} fcs_fms_faults_t;

/** Aerodrome of an elevation-monitor trip (detail of FMS_FLT_ELEV). */
enum {
    FMS_ELEV_AT_DEP = 1, /**< The departure (route origin). */
    FMS_ELEV_AT_DEST     /**< The destination (landing point). */
};

/** Mission phases. */
typedef enum {
    FMS_PREFLIGHT = 0, /**< Route loaded or not; mission not started. */
    FMS_TAKEOFF,       /**< Automatic vertical take-off (AUTO T/O). */
    FMS_CLIMB,         /**< Climbing to the altitude of the active leg. */
    FMS_CRUISE,        /**< Level en route. */
    FMS_DESCENT,       /**< Past the top of descent, on the descent path. */
    FMS_APPROACH,      /**< On the final approach to the landing point. */
    FMS_LANDING,       /**< Hover above the landing point, then AUTO LAND. */
    FMS_LANDED,        /**< On the ground at the end of the mission. */
    FMS_GO_AROUND,     /**< Missed approach: climb out and come back to the approach. */
    FMS_PHASE_COUNT
} fcs_fms_phase_t;

/** Status of the latest route upload: validation, then cross-lane agreement. */
typedef enum {
    ROUTE_NONE = 0,    /**< No route uploaded. */
    ROUTE_OK,          /**< Valid and the same in every healthy lane: loaded. */
    ROUTE_PENDING,     /**< Valid here; waiting for the other lanes to agree. */
    ROUTE_E_CRC,       /**< The CRC does not match the contents. */
    ROUTE_E_COUNT,     /**< No waypoint, or more than HAL_ROUTE_MAX. */
    ROUTE_E_VALUE,     /**< A value is not finite or is out of range. */
    ROUTE_E_TYPE,      /**< Unknown waypoint type. */
    ROUTE_E_LAND,      /**< The landing point is not the last waypoint, or there is none. */
    ROUTE_E_LEG,       /**< Two consecutive waypoints closer than FMS_LEG_MIN. */
    ROUTE_E_FINAL,     /**< The final approach leg is shorter than FMS_FINAL_MIN. */
    ROUTE_E_MISMATCH,  /**< The healthy lanes hold different routes. */
    ROUTE_E_TERRAIN,   /**< A leg is flown, or entered, below its minimum safe altitude. */
    ROUTE_STAT_COUNT
} fcs_route_stat_t;

/** Why the FMS mode is not engaged after the crew tried (fcs_fms_tlm_t::why). */
typedef enum {
    FMS_WHY_NONE = 0,  /**< Engaged, disengaged by the crew, or never tried. */
    FMS_WHY_ROUTE,     /**< The FMS button was refused: no route available (route_stat says why). */
    FMS_WHY_LAW,       /**< Refused or dropped: the control law is not NORMAL. */
    FMS_WHY_NAV,       /**< Refused: no valid velocity or attitude. */
    FMS_WHY_COLL,      /**< Dropped: the collective lever is out of its detent. */
    FMS_WHY_CYCLIC,    /**< Dropped: the cyclic is out of its dead band. */
    FMS_WHY_PEDALS,    /**< Dropped: the pedals are out of their dead band. */
    FMS_WHY_COUNT
} fcs_fms_why_t;

/** State of the path flown (fcs_fms_tlm_t::path_state). */
typedef enum {
    PATH_OFF = 0,  /**< No route loaded. */
    PATH_PLANNING, /**< Waiting for the obstacle list of the loaded route, or planning. */
    PATH_READY,    /**< Path ready (the route itself when there is no obstacle). */
    PATH_FAILED,   /**< No path: obstacle list missing or refused, or no way round or over. */
    PATH_HOLD,     /**< Hovering with the FMS engaged: no path, or stopped close to an obstacle. */
    PATH_STATE_COUNT
} fcs_path_state_t;

/** Why the FMS holds a hover on its own (fcs_fms_t::ph_hold). */
enum {
    FMS_PH_NONE = 0, /**< No hold. */
    FMS_PH_PLAN,     /**< Planning from the present position at the start of the mission. */
    FMS_PH_NOPATH,   /**< No path for the loaded route. */
    FMS_PH_PROX      /**< Closer to an obstacle than PLN_PROX_D. */
};

/** Flag bits of fcs_fms_tlm_t::flags. */
enum {
    FMS_F_ENGAGED = 1u << 0,  /**< FMS mode engaged. */
    FMS_F_AVAIL = 1u << 1,    /**< FMS mode can be engaged now. */
    FMS_F_OEI = FMS_F_AVAIL << 1u,         /**< One engine inoperative: OEI speed and climb limits. */
    FMS_F_TURN = FMS_F_OEI << 1u,          /**< Flying a fly-by turn. */
    FMS_F_GATES = FMS_F_TURN << 1u,        /**< Stabilised-approach gates monitored. */
    FMS_F_UNSTABLE = FMS_F_GATES << 1u,    /**< Approach outside a gate now. */
    FMS_F_HOLD = FMS_F_UNSTABLE << 1u,     /**< Hovering over a hover point, or after the last go-around. */
    FMS_F_FIX = FMS_F_HOLD << 1u           /**< Flying to the go-around re-entry fix. */
};

/** Flag bits of fcs_fms_tlm_t::flags2. */
enum {
    FMS_F2_MSA = 1u << 0,                /**< The active leg has a minimum safe altitude (msa). */
    FMS_F2_BELOW_MSA = FMS_F2_MSA << 1u, /**< Below the minimum that applies now (min_alt), tolerance and time passed. */
    FMS_F2_FUEL = FMS_F2_BELOW_MSA << 1u, /**< fuel_dest and fuel_res are a prediction. */
    FMS_F2_FUEL_LOW = FMS_F2_FUEL << 1u, /**< The prediction is below the final reserve, time passed. */
    FMS_F2_GA_LEFT = FMS_F2_FUEL_LOW << 1u, /**< The go-around racetrack is to the left. */
    FMS_F2_GA_NEAR = FMS_F2_GA_LEFT << 1u,  /**< Its re-entry fix is PLN_GA_FIX_NEAR out. */
    FMS_F2_GA_STRAIGHT = FMS_F2_GA_NEAR << 1u, /**< Go-around straight ahead to a safe altitude (no racetrack clear). */
    FMS_F2_GA_NO_TERR = FMS_F2_GA_STRAIGHT << 1u /**< The go-around's terrain was not checked (no minimum declared). */
};

/** Flight-management telemetry (part of the P0 telemetry). */
typedef struct {
    azos_u8 phase;       /**< fcs_fms_phase_t. */
    azos_u8 route_stat;  /**< fcs_route_stat_t of the latest upload. */
    azos_u8 leg;         /**< Active waypoint (the leg flown leads to it). */
    azos_u8 n_wpt;       /**< Waypoints of the loaded route. */
    azos_u8 flags;       /**< FMS_F_* bits. */
    azos_u8 go_arounds;  /**< Go-arounds flown in this mission. */
    azos_u8 bad;         /**< Failing waypoint (or count) of a rejected upload. */
    azos_u8 why;         /**< fcs_fms_why_t: why the last FMS engagement was refused or dropped. */
    azos_u32 route_id;   /**< Upload number of the loaded route, 0 for none. */
    azos_f32 dtg;        /**< Distance to go along the route, m. */
    azos_f32 eta;        /**< Estimated time to touchdown, s. */
    azos_f32 xte;        /**< Cross-track error, m, right of the path positive. */
    azos_f32 alt_tgt;    /**< Altitude target on the vertical path, m. */
    azos_f32 spd_tgt;    /**< Ground-speed target, m/s. */
    azos_f32 wpt_dist;   /**< Distance to the active waypoint, m. */
    azos_f32 crs;        /**< Desired track, rad. */
    azos_f32 path_dev;   /**< Altitude minus the altitude target, m. */
    azos_f32 tod;        /**< Distance to the top of descent, m (0: none ahead). */
    azos_u8 path_state;  /**< fcs_path_state_t. */
    azos_u8 path_n;      /**< Points of the path flown. */
    azos_u8 path_leg;    /**< Active point of the path (leg is the route waypoint it leads to). */
    azos_u8 page;        /**< Page of the path in pg: points from page x PLN_TLM_PAGE on. */
    azos_u32 path_crc;   /**< CRC of the path flown (the route CRC when it is the route itself). */
    azos_u8 plan_err;    /**< fcs_plan_err_t of the last plan. */
    azos_u8 obst_n;      /**< Obstacles in the map. */
    azos_u8 prox;        /**< Obstacle closer than PLN_PROX_D, plus 1 (0: none). */
    azos_u8 flags2;      /**< FMS_F2_* bits. */
    azos_f32 msa;        /**< Minimum safe altitude of the active leg, m above mean sea level (0: none). */
    azos_f32 min_alt;    /**< The minimum that applies now: the lowest of msa, the climb-out line
                              and the approach path, m above mean sea level (0: none). */
    azos_f32 fuel_dest;  /**< Usable fuel predicted at the destination, kg (FMS_F2_FUEL). */
    azos_f32 fuel_res;   /**< Final reserve at the cruise's burn, kg (FMS_F2_FUEL). */
    fcs_plan_pt_t pg[PLN_TLM_PAGE]; /**< Points of the page (beyond path_n: zero). */
} fcs_fms_tlm_t;

/** Flight-management commands to the guidance. */
typedef struct {
    azos_bool lat;       /**< Lateral and speed commands valid. */
    azos_bool vert;      /**< Vertical-speed command valid. */
    azos_f32 phi_cmd;    /**< Bank command in forward flight, rad. */
    azos_f32 spd_cmd;    /**< Forward ground-speed target in forward flight, m/s. */
    azos_f32 vn_cmd;     /**< North ground-velocity command at low speed, m/s. */
    azos_f32 ve_cmd;     /**< East ground-velocity command at low speed, m/s. */
    azos_f32 psi_cmd;    /**< Heading command at low speed, rad. */
    azos_f32 hdot_cmd;   /**< Vertical-speed command, m/s up. */
    azos_f32 alt_tgt;    /**< Altitude target, m (shown as the altitude reference). */
} fcs_fms_cmd_t;

/** Inputs of one flight-management step. */
typedef struct {
    const hal_route_t *route;      /**< Route read through the HAL (NULL or route_rd false: none). */
    azos_bool route_rd;            /**< The route read succeeded. */
    azos_u8 n_peer;                /**< Other lanes fresh and operating. */
    azos_u32 peer_id[FMS_PEERS];   /**< Their upload numbers. */
    azos_u32 peer_crc[FMS_PEERS];  /**< Their route CRCs. */
    azos_u8 peer_stat[FMS_PEERS];  /**< Their validation results (fcs_route_stat_t). */
    azos_u8 peer_lane[FMS_PEERS];  /**< Their lane numbers. */
    azos_u8 n_eq;                  /**< Other lanes with a fresh command message, operating. */
    azos_u32 eq_id[FMS_PEERS];     /**< Their active (loaded) route upload numbers, 0 for none. */
    azos_u32 eq_crc[FMS_PEERS];    /**< Their active route CRCs. */
    azos_u8 eq_leg[FMS_PEERS];     /**< Their active waypoints. */
    azos_u8 eq_phase[FMS_PEERS];   /**< Their mission phases (fcs_fms_phase_t). */
    azos_u8 eq_lane[FMS_PEERS];    /**< Their lane numbers. */
    azos_u32 eq_ob_id[FMS_PEERS];  /**< Their latest obstacle list upload numbers (0: none). */
    azos_u32 eq_ob_crc[FMS_PEERS]; /**< Their CRCs. */
    azos_u8 eq_ob_stat[FMS_PEERS]; /**< Their checks (obst_icd_result_t, 0: valid). */
    azos_u32 eq_path_crc[FMS_PEERS]; /**< Their path CRCs (0: no path). */
    const hal_obstacles_t *obst;   /**< Obstacle list read through the HAL. */
    azos_bool obst_rd;   /**< The obstacle list read succeeded. */
    azos_bool obst_sup;  /**< The HAL reads obstacle lists (else the route is flown as uploaded). */
    const fcs_vis_set_t *sensed; /**< Sensed obstacles kept by the lanes (fcs_vis.c; NULL: none). */
    azos_f32 wind_n, wind_e; /**< Estimated wind (toward), m/s. */
    azos_bool engaged;   /**< FMS mode engaged. */
    azos_bool on_ground; /**< Weight on wheels. */
    azos_bool gnd_run;   /**< Flight phase GROUND_RUN (rotor at flight speed on the ground). */
    azos_bool nav_ok;    /**< NORMAL law with valid attitude, velocity, position and altitude. */
    azos_bool auto_to;   /**< AUTO T/O engaged. */
    azos_bool auto_land; /**< AUTO LAND engaged. */
    azos_bool fwd;       /**< Guidance in forward-flight mode. */
    azos_bool oei;       /**< One engine inoperative. */
    azos_bool no_ga;     /**< No go-around: the tail rotor drive has failed (the approach ends in an autorotative landing). */
    azos_bool agl_ok;    /**< Height above ground valid. */
    azos_bool hgt_inv;   /**< Height above ground declared invalid (no radar track, HLR-FCS-351): no AUTO LAND. */
    azos_bool ra_ok;     /**< Radar height valid and within the radar's range. */
    azos_bool gnd_ok;    /**< Ground elevation learned from the radar altimeter. */
    azos_f32 gnd_elev;   /**< That ground elevation (filtered), m above mean sea level. */
    hal_geo_t pos;       /**< Position, WGS-84. */
    azos_bool pos_ok;    /**< The position is valid (the horizontal navigation filter runs). */
    azos_bool fuel_ok;   /**< fuel_kg and burn_kgh are valid (quantity and both fuel flows). */
    azos_f32 fuel_kg;    /**< Usable fuel on board, kg. */
    azos_f32 burn_kgh;   /**< Fuel flow of both engines, kg/h (filtered). */
    azos_f32 alt;        /**< Altitude above mean sea level, m. */
    azos_f32 agl;        /**< Height above ground, m. */
    azos_f32 vn, ve;     /**< Ground velocity, m/s: given along true north and east; inside the
                              step, in the axes of the flight frame at the aircraft. */
    /* Working values, set by the step from the position and the velocity. */
    azos_f32 tvn, tve;   /**< Ground velocity along true north and east, m/s. */
    azos_f32 pos_n, pos_e; /**< Position in the flight frame (route coordinates), m. */
    azos_f32 upos_n, upos_e; /**< Position in the frame of the route's reference point (the
                              frame of the obstacle map), m. */
    azos_f32 uwind_n, uwind_e; /**< The wind in the axes of that frame at the aircraft, m/s. */
    azos_f32 uvel_n, uvel_e; /**< The ground velocity in the axes of that frame, m/s. */
} fcs_fms_in_t;

/** Outputs of one flight-management step besides the guidance commands. */
typedef struct {
    azos_u16 ap_set;     /**< Autopilot modes to engage (AP_* bits). */
    azos_u16 ap_clr;     /**< Autopilot modes to drop (AP_* bits). */
    azos_bool disc;      /**< Annunciate an autopilot disconnect (FMS dropped by a lost condition). */
    azos_bool hold;      /**< Engage position hold at hold_g. */
    hal_geo_t hold_g;    /**< Position hold point, WGS-84. */
} fcs_fms_out_t;

/** Flight-management state of one lane. */
typedef struct {
    /* Upload and cross-check */
    hal_route_t cand;            /**< This lane's latest valid upload (WGS-84, as uploaded). */
    azos_u32 own_id;             /**< Upload number read through the HAL (0: none). */
    azos_u32 own_crc;            /**< Its CRC. */
    azos_u8 own_stat;            /**< Its validation result (fcs_route_stat_t). */
    azos_u8 bad;                 /**< Waypoint (or count) that failed the validation. */
    azos_u8 stat;                /**< Status reported: validation and agreement. */
    azos_u16 pend;               /**< FMS steps spent waiting for agreement. */
    /* Loaded route */
    azos_bool loaded;            /**< A route is loaded. */
    hal_route_t up;              /**< The loaded route as uploaded (WGS-84). */
    fcs_route_t route;           /**< The loaded route in the frame of its reference point, m. */
    fcs_frame_t uf;              /**< The frame of the route's reference point: obstacle map,
                                      path planning and the path in the telemetry. */
    fcs_frame_t lf;              /**< The flight frame: centred on the active path point, in the
                                      coordinates of uf there (fcs_frame_align). */
    azos_bool lf_ok;             /**< lf, pt[] and the leg start are those of the active point. */
    fcs_fix_t fx;                /**< The aircraft in the flight frame in this step. */
    hal_geo_t gpt[PLN_PATH_MAX]; /**< Path points, WGS-84. */
    azos_f32 msa[HAL_ROUTE_MAX]; /**< Minimum safe altitude of the leg to each route waypoint, m
                                      above mean sea level. */
    azos_bool msa_ok[HAL_ROUTE_MAX]; /**< The leg declares one (and is not the landing leg). */
    azos_bool dep_ok;            /**< dep_g and dep_alt are those of this mission's start. */
    hal_geo_t dep_g;             /**< Where the mission started (the first engagement), WGS-84. */
    azos_f32 dep_alt;            /**< Altitude there then, m above mean sea level. */
    azos_u16 msa_timer;          /**< Consecutive steps below the minimum that applies. */
    azos_f32 min_alt;            /**< The minimum that applies now, m (0: none). */
    azos_bool fuel_pred;         /**< fuel_dest and fuel_res are a prediction of this mission. */
    azos_bool fuel_low;          /**< The prediction is below the final reserve, time passed. */
    azos_u16 fuel_timer;         /**< Consecutive steps with the prediction below the reserve. */
    azos_f32 fuel_dest;          /**< Usable fuel predicted at the destination, kg. */
    azos_f32 fuel_res;           /**< Final reserve at the cruise's burn, kg. */
    azos_f32 burn_crz;           /**< Fuel flow of the cruise: the present one in CRUISE, kept after, kg/h. */
    hal_geo_t from_g;            /**< Start of the active leg, WGS-84. */
    azos_f32 alt_msl[PLN_PATH_MAX];/**< Path point altitudes above mean sea level, m. */
    azos_f32 len[PLN_PATH_MAX];  /**< Length of the leg from path point k - 1 to k (k >= 1), m. */
    azos_f32 rem[PLN_PATH_MAX];  /**< Path distance from point k to the last one, m. */
    /* Mission */
    azos_u8 phase;               /**< fcs_fms_phase_t. */
    azos_u8 to;                  /**< Active point of the path flown. */
    azos_u8 ga;                  /**< Go-arounds flown. */
    azos_bool started;           /**< Mission under way. */
    azos_bool was_engaged;       /**< FMS mode engaged in the last step. */
    azos_bool avail;             /**< FMS mode can be engaged (set by the process). */
    azos_bool oei;               /**< OEI limits applied. */
    azos_f32 from_n, from_e;     /**< Start of the active leg in the flight frame, m. */
    azos_bool fix;               /**< Flying to the go-around re-entry fix. */
    azos_f32 fix_n, fix_e;       /**< Re-entry fix, m. */
    azos_bool reentry;           /**< Final approach after a go-around (missed-approach level). */
    azos_f32 fin_un, fin_ue;     /**< Final approach track when the go-around began. */
    azos_bool ga_hold;           /**< Hover in the go-around: after the last one, at the end of a
                                      straight climb-out, or the climb-out blocked. */
    azos_u8 ga_way;              /**< The go-around planned (FMS_GA_*). */
    azos_u8 ga_seg;              /**< Its segment flown (FMS_GA_SEG_*). */
    azos_f32 ga_len;             /**< Length of its climb-out, m. */
    azos_f32 ga_r;               /**< Radius of its half circles, m. */
    azos_f32 ga_dir;             /**< Side of its racetrack: 1 right, -1 left. */
    azos_f32 ga_fix;             /**< Distance of its re-entry fix before the landing point, m. */
    azos_f32 ga_alt;             /**< Its altitude target, m above mean sea level. */
    azos_f32 ga_zb;              /**< Lowest altitude assumed after the climb-out, m above the map's
                                      origin elevation (obstacles below it do not count there). */
    azos_f32 ga_an, ga_ae;       /**< Start of its climb-out in the flight frame, m. */
    hal_geo_t ga_ag;             /**< The same, WGS-84. */
    fcs_pt_t ga_ua;              /**< The same in the frame of the route's reference point, m. */
    azos_bool ga_tmin_ok;        /**< The route declares a go-around terrain minimum (the landing
                                      point's msa_cm). */
    azos_f32 ga_tmin;            /**< That minimum, m above mean sea level. */
    azos_f32 ga_pref;            /**< Side of the first racetrack tried: 1 right. Hook for a side
                                      the route would name; no route gives one yet. */
    azos_u32 ga_ops;             /**< Operations of the last go-around check. */
    azos_bool oei_land;          /**< Landing hover stable with one engine out: FMS descent. */
    azos_bool elev_ok;           /**< elev valid (route loaded, elevation monitor not tripped). */
    azos_bool elev_bad;          /**< Elevation monitor tripped for the loaded route. */
    azos_u16 elev_timer;         /**< Consecutive steps with the elevations disagreeing. */
    azos_f32 elev;               /**< Aerodrome elevation for the height estimate, m MSL. */
    azos_bool turn;              /**< Flying a fly-by turn. */
    azos_f32 tc_n, tc_e;         /**< Turn centre, m. */
    azos_f32 t_r;                /**< Turn radius, m. */
    azos_f32 t_exit;             /**< Along-track distance on the new leg where the turn ends, m. */
    azos_f32 t_dir;              /**< Turn direction: 1 right, -1 left. */
    azos_bool pl_ok;             /**< A fly-by turn is planned at the end of the active leg. */
    azos_f32 pl_cn, pl_ce;       /**< Its centre, m. */
    azos_f32 pl_r;               /**< Its radius, m. */
    azos_f32 pl_dir;             /**< Its direction: 1 right, -1 left. */
    azos_f32 pl_s1;              /**< Along-track distance on the active leg where it starts, m. */
    azos_bool dwell;             /**< Hovering over a hover point. */
    azos_bool gates;             /**< Stabilised-approach gates armed. */
    azos_bool ramp_on;           /**< Descending from the altitude target the active leg began at (ramp_alt). */
    azos_f32 ramp_alt;           /**< Altitude target when the active leg began, m above mean sea level. */
    azos_bool climb_spd;         /**< Climbing to the altitude target: the speed target is limited to FMS_V_CLIMB. */
    azos_f32 spd_grant;          /**< Speed target granted above FMS_V_CLIMB, m/s. */
    azos_bool spd_rising;        /**< The grant is rising toward the leg's speed: the aircraft accelerates. */
    azos_bool unstable;          /**< Outside a gate in this step. */
    azos_u16 timer;              /**< Steps in the dwell or in the landing hover. */
    azos_u16 stable;             /**< Consecutive steps stable in the landing hover. */
    azos_u16 gate_timer;         /**< Consecutive steps outside a stabilised-approach gate. */
    azos_u16 lim_timer;          /**< Steps with the bank command at its limit. */
    azos_u8 gate_bits;           /**< Gates exceeded in this step (FMS_GATE_*). */
    azos_f32 ma_alt;             /**< Missed-approach altitude, m. */
    azos_f32 phi_prev;           /**< Bank command of the last step, rad. */
    fcs_fms_cmd_t cmd;           /**< Commands to the guidance. */
    fcs_fms_tlm_t tlm;           /**< Telemetry. */
    fcs_fms_faults_t flt;        /**< Faults reported to P2. */
    /* Cross-lane state equalisation */
    azos_u16 eq_timer;           /**< Consecutive steps this lane alone differs from agreeing lanes. */
    azos_u16 dis_timer;          /**< Consecutive steps with another lane disagreeing. */
    azos_u16 eq_count;           /**< Equalisations made (state taken from the other lanes). */
    azos_u8 dis_lanes;           /**< Lanes disagreeing in the last step, bit per lane. */
    /* Obstacle list (fcs_fms_path.c) */
    hal_obstacles_t ob_cand;     /**< This lane's latest valid obstacle list. */
    azos_u32 ob_id;              /**< Upload number of the latest list read (0: none). */
    azos_u32 ob_crc;             /**< Its CRC. */
    azos_u8 ob_stat;             /**< Its check (obst_icd_result_t, 0: valid). */
    azos_u8 ob_bad;              /**< Obstacle at fault in it. */
    azos_u16 ob_wait;            /**< Steps since the route was loaded without its agreed obstacle list. */
    azos_u16 ob_pend;            /**< Steps waiting for the other lanes to agree on the list. */
    azos_bool map_ok;            /**< The map holds the agreed list of the loaded route. */
    azos_u32 map_id;             /**< Upload number of the list in the map. */
    azos_u32 map_crc;            /**< Its CRC. */
    azos_f32 map_elev;           /**< Origin elevation of the route of the map, m MSL. */
    fcs_obst_map_t map;          /**< Obstacles inflated by the margin. */
    /* Path */
    fcs_plan_t plan;             /**< Planner job. */
    azos_u8 pstate;              /**< fcs_path_state_t. */
    azos_u8 np;                  /**< Points of the path flown (0: none). */
    azos_u8 ph_hold;             /**< FMS_PH_*: hover held by the FMS. */
    azos_bool replan;            /**< Plan again from the present position at the next engagement. */
    azos_bool plan_oei;          /**< One engine out when the running or last plan started. */
    azos_bool plan_lead;         /**< The running or last plan started from a lead-in point
                                      (fcs_fms_path.c), which the path flown may go to first. */
    fcs_pt_t path_start;         /**< Where the plan of the path started, m. */
    azos_bool steep;             /**< The active leg is the vertical descent of a steep approach. */
    fcs_plan_pt_t pt[PLN_PATH_MAX]; /**< Path flown: route waypoints and avoidance points, in
                                      the flight frame (the frame of the reference point until
                                      the first step after a load). */
    azos_u32 path_crc;           /**< Its CRC (the route CRC when it is the route itself). */
    azos_f32 hold_n, hold_e;     /**< Where the FMS's own hold started, m. */
    azos_f32 hold_alt;           /**< Altitude then, held, m MSL. */
    azos_u8 prox;                /**< Obstacle closer than PLN_PROX_D, plus 1 (0: none). */
    azos_f32 prox_lvl;           /**< Proximity shaker level (0 to 1). */
    /* Sensed obstacles (fcs_fms_path.c) */
    azos_u8 map_up;              /**< Obstacles of the uploaded list in the map (the sensed ones follow). */
    azos_u32 sen_ver;            /**< Version of the sensed set in the map (fcs_vis_set_t::ver). */
    azos_u8 sen_out;             /**< Sensed obstacles left out of the map (no room). */
    azos_bool sen_avoid;         /**< Avoiding a sensed obstacle: a plan started because the path
                                      flown crossed one and not yet done, or the hold it caused. */
    azos_f32 sen_d;              /**< Distance along the path flown to the first sensed obstacle it crosses, m (-1: none). */
    azos_u8 sen_box;             /**< The kept sensed obstacle avoided (its index in the kept set;
                                      AZOS_U8_MAX: none known). */
    azos_u16 page_timer;         /**< Steps the telemetry page has been shown. */
    azos_u8 page;                /**< Telemetry page shown. */
} fcs_fms_t;

/** The places of a go-around racetrack (fcs_fms_ga_geo), in one frame. The climb-out runs from a
 *  to b along the final track u; the first half circle (centre c1) ends at b2, the outbound leg
 *  runs from b2 to f2 parallel to the final track, and the second half circle (centre c2) ends at
 *  the re-entry fix fx on the final track, the landing point l ahead. */
typedef struct {
    fcs_pt_t a, b, c1, b2, f2, c2, fx, l;
    fcs_pt_t u;        /**< Final track, unit vector. */
    fcs_pt_t s;        /**< Unit vector across it toward the racetrack's side. */
    azos_f32 r;        /**< Radius of the half circles, m. */
    azos_f32 dir;      /**< 1 right, -1 left. */
    azos_f32 len;      /**< Climb-out length, m. */
    azos_f32 out_len;  /**< Outbound leg length, m (negative: the fix is beyond the climb-out). */
} fcs_ga_geo_t;

/** Turn plan of a fly-by waypoint (fcs_fms_turn_plan). */
typedef struct {
    azos_f32 lead; /**< Distance before the waypoint where the turn starts, m. */
    azos_f32 radius; /**< Turn radius, m. */
    azos_f32 dir;  /**< 1 for a right turn, -1 for a left turn. */
} fcs_fms_turn_t;

/* Pure functions, used by the FMS step and verified by unit tests. */
azos_u32 fcs_fms_route_crc(const hal_route_t *r);
fcs_route_stat_t fcs_fms_route_check(const hal_route_t *r, azos_u8 *bad);
void fcs_fms_route_local(const hal_route_t *g, fcs_route_t *r, fcs_frame_t *uf);
void fcs_fms_route_msa(fcs_fms_t *f);
void fcs_fms_load(fcs_fms_t *f, const hal_route_t *r);
void fcs_fms_from_here(fcs_fms_t *f, const fcs_fms_in_t *in);
void fcs_fms_path_geometry(fcs_fms_t *f);
void fcs_fms_leg_pos(azos_f32 an, azos_f32 ae, azos_f32 un, azos_f32 ue, azos_f32 pn, azos_f32 pe, azos_f32 *along,
                     azos_f32 *cross);
void fcs_fms_ref_line(azos_f32 an, azos_f32 ae, azos_f32 un, azos_f32 ue, azos_f32 pn, azos_f32 pe, azos_f32 l1,
                      azos_f32 *rn, azos_f32 *re);
void fcs_fms_ref_arc(azos_f32 cn, azos_f32 ce, azos_f32 r, azos_f32 dir, azos_f32 pn, azos_f32 pe, azos_f32 l1,
                     azos_f32 *rn, azos_f32 *re);
azos_f32 fcs_fms_l1_accel(azos_f32 vn, azos_f32 ve, azos_f32 los_n, azos_f32 los_e);
azos_bool fcs_fms_turn_plan(azos_f32 u1n, azos_f32 u1e, azos_f32 u2n, azos_f32 u2e, azos_f32 v, azos_f32 len1, azos_f32 len2,
                            fcs_fms_turn_t *t);
azos_f32 fcs_fms_app_height(azos_f32 d);
azos_f32 fcs_fms_app_speed(azos_f32 d);
azos_f32 fcs_fms_stop_speed(azos_f32 d);
azos_bool fcs_fms_field_elev(const fcs_fms_t *f, azos_f32 *elev);
void fcs_fms_step(fcs_fms_t *f, const fcs_fms_in_t *in, fcs_fms_out_t *out);

/* Path over the obstacles (fcs_fms_path.c), called by the FMS step. */
void fcs_fms_path_route(fcs_fms_t *f);
void fcs_fms_path_step(fcs_fms_t *f, const fcs_fms_in_t *in);
void fcs_fms_path_engage(fcs_fms_t *f, const fcs_fms_in_t *in, azos_bool first);
azos_bool fcs_fms_path_hold(fcs_fms_t *f, const fcs_fms_in_t *in, fcs_fms_out_t *out);
void fcs_fms_prox(fcs_fms_t *f, const fcs_fms_in_t *in, azos_bool engaged);
azos_f32 fcs_fms_ga_radius(azos_f32 wind);
azos_f32 fcs_fms_ga_grad(azos_bool oei);
void fcs_fms_ga_geo(fcs_pt_t a, fcs_pt_t l, fcs_pt_t u, azos_f32 len, azos_f32 dir, azos_f32 fix, azos_f32 r,
                    fcs_ga_geo_t *g);
azos_f32 fcs_fms_ga_covered(fcs_pt_t c, fcs_pt_t start, azos_f32 dir, fcs_pt_t p);
void fcs_fms_ga_plan(fcs_fms_t *f, const fcs_fms_in_t *in);
azos_bool fcs_fms_ga_rest_clear(fcs_fms_t *f, const fcs_fms_in_t *in);
void fcs_fms_path_tlm(fcs_fms_t *f);

#endif /* FCS_FMS_H */
