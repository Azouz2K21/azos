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
 * Requirements: HLR-FCS-120 to HLR-FCS-134 in docs/do178c/SRS-HLR.md.
 */
#ifndef FCS_FMS_H
#define FCS_FMS_H

#include <stdbool.h>
#include <stdint.h>

#include "fcs_fms_params.h"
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
    FMS_FLT_COUNT
} fcs_fms_flt_t;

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
    uint8_t detail[FMS_FLT_COUNT];   /**< Detail of each fault. */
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
    ROUTE_STAT_COUNT
} fcs_route_stat_t;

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

/** Flight-management telemetry (part of the P0 telemetry). */
typedef struct {
    uint8_t phase;       /**< fcs_fms_phase_t. */
    uint8_t route_stat;  /**< fcs_route_stat_t of the latest upload. */
    uint8_t leg;         /**< Active waypoint (the leg flown leads to it). */
    uint8_t n_wpt;       /**< Waypoints of the loaded route. */
    uint8_t flags;       /**< FMS_F_* bits. */
    uint8_t go_arounds;  /**< Go-arounds flown in this mission. */
    uint8_t bad;         /**< Failing waypoint (or count) of a rejected upload. */
    uint8_t pad;         /**< Alignment. */
    uint32_t route_id;   /**< Upload number of the loaded route, 0 for none. */
    float dtg;           /**< Distance to go along the route, m. */
    float eta;           /**< Estimated time to touchdown, s. */
    float xte;           /**< Cross-track error, m, right of the path positive. */
    float alt_tgt;       /**< Altitude target on the vertical path, m. */
    float spd_tgt;       /**< Ground-speed target, m/s. */
    float wpt_dist;      /**< Distance to the active waypoint, m. */
    float crs;           /**< Desired track, rad. */
    float path_dev;      /**< Altitude minus the altitude target, m. */
    float tod;           /**< Distance to the top of descent, m (0: none ahead). */
} fcs_fms_tlm_t;

/** Flight-management commands to the guidance. */
typedef struct {
    bool lat;            /**< Lateral and speed commands valid. */
    bool vert;           /**< Vertical-speed command valid. */
    float phi_cmd;       /**< Bank command in forward flight, rad. */
    float spd_cmd;       /**< Forward ground-speed target in forward flight, m/s. */
    float vn_cmd;        /**< North ground-velocity command at low speed, m/s. */
    float ve_cmd;        /**< East ground-velocity command at low speed, m/s. */
    float psi_cmd;       /**< Heading command at low speed, rad. */
    float hdot_cmd;      /**< Vertical-speed command, m/s up. */
    float alt_tgt;       /**< Altitude target, m (shown as the altitude reference). */
} fcs_fms_cmd_t;

/** Inputs of one flight-management step. */
typedef struct {
    const hal_route_t *route;      /**< Route read through the HAL (NULL or route_rd false: none). */
    bool route_rd;                 /**< The route read succeeded. */
    uint8_t n_peer;                /**< Other lanes fresh and operating. */
    uint32_t peer_id[FMS_PEERS];   /**< Their upload numbers. */
    uint32_t peer_crc[FMS_PEERS];  /**< Their route CRCs. */
    uint8_t peer_stat[FMS_PEERS];  /**< Their validation results (fcs_route_stat_t). */
    uint8_t peer_lane[FMS_PEERS];  /**< Their lane numbers. */
    azos_u8 n_eq;                  /**< Other lanes with a fresh command message, operating. */
    azos_u32 eq_id[FMS_PEERS];     /**< Their active (loaded) route upload numbers, 0 for none. */
    azos_u32 eq_crc[FMS_PEERS];    /**< Their active route CRCs. */
    azos_u8 eq_leg[FMS_PEERS];     /**< Their active waypoints. */
    azos_u8 eq_phase[FMS_PEERS];   /**< Their mission phases (fcs_fms_phase_t). */
    azos_u8 eq_lane[FMS_PEERS];    /**< Their lane numbers. */
    bool engaged;        /**< FMS mode engaged. */
    bool on_ground;      /**< Weight on wheels. */
    bool gnd_run;        /**< Flight phase GROUND_RUN (rotor at flight speed on the ground). */
    bool nav_ok;         /**< NORMAL law with valid attitude, velocity, position and altitude. */
    bool auto_to;        /**< AUTO T/O engaged. */
    bool auto_land;      /**< AUTO LAND engaged. */
    bool fwd;            /**< Guidance in forward-flight mode. */
    bool oei;            /**< One engine inoperative. */
    bool agl_ok;         /**< Height above ground valid. */
    bool ra_ok;          /**< Radar height valid and within the radar's range. */
    bool gnd_ok;         /**< Ground elevation learned from the radar altimeter. */
    float gnd_elev;      /**< That ground elevation (filtered), m above mean sea level. */
    float pos_n, pos_e;  /**< Position, m. */
    float alt;           /**< Altitude above mean sea level, m. */
    float agl;           /**< Height above ground, m. */
    float vn, ve;        /**< Ground velocity, m/s. */
} fcs_fms_in_t;

/** Outputs of one flight-management step besides the guidance commands. */
typedef struct {
    uint16_t ap_set;     /**< Autopilot modes to engage (AP_* bits). */
    uint16_t ap_clr;     /**< Autopilot modes to drop (AP_* bits). */
    bool disc;           /**< Annunciate an autopilot disconnect (FMS dropped by a lost condition). */
    bool hold;           /**< Engage position hold at hold_n, hold_e. */
    float hold_n, hold_e;/**< Position hold point, m. */
} fcs_fms_out_t;

/** Flight-management state of one lane. */
typedef struct {
    /* Upload and cross-check */
    hal_route_t cand;            /**< This lane's latest valid upload. */
    uint32_t own_id;             /**< Upload number read through the HAL (0: none). */
    uint32_t own_crc;            /**< Its CRC. */
    uint8_t own_stat;            /**< Its validation result (fcs_route_stat_t). */
    uint8_t bad;                 /**< Waypoint (or count) that failed the validation. */
    uint8_t stat;                /**< Status reported: validation and agreement. */
    uint16_t pend;               /**< FMS steps spent waiting for agreement. */
    /* Loaded route */
    bool loaded;                 /**< A route is loaded. */
    hal_route_t route;           /**< The loaded route. */
    float alt_msl[HAL_ROUTE_MAX];/**< Waypoint altitudes above mean sea level, m. */
    float len[HAL_ROUTE_MAX];    /**< Length of the leg from waypoint k - 1 to k (k >= 1), m. */
    float rem[HAL_ROUTE_MAX];    /**< Route distance from waypoint k to the last one, m. */
    /* Mission */
    uint8_t phase;               /**< fcs_fms_phase_t. */
    uint8_t to;                  /**< Active waypoint. */
    uint8_t ga;                  /**< Go-arounds flown. */
    bool started;                /**< Mission under way. */
    bool was_engaged;            /**< FMS mode engaged in the last step. */
    bool avail;                  /**< FMS mode can be engaged (set by the process). */
    bool oei;                    /**< OEI limits applied. */
    float from_n, from_e;        /**< Start of the active leg, m. */
    bool fix;                    /**< Flying to the go-around re-entry fix. */
    float fix_n, fix_e;          /**< Re-entry fix, m. */
    bool reentry;                /**< Final approach after a go-around (missed-approach level). */
    float fin_un, fin_ue;        /**< Final approach track when the go-around began. */
    bool ga_hold;                /**< Last go-around flown: hover at the missed-approach level. */
    bool oei_land;               /**< Landing hover stable with one engine out: FMS descent. */
    bool elev_ok;                /**< elev valid (route loaded, elevation monitor not tripped). */
    bool elev_bad;               /**< Elevation monitor tripped for the loaded route. */
    uint16_t elev_timer;         /**< Consecutive steps with the elevations disagreeing. */
    float elev;                  /**< Aerodrome elevation for the height estimate, m MSL. */
    bool turn;                   /**< Flying a fly-by turn. */
    float tc_n, tc_e;            /**< Turn centre, m. */
    float t_r;                   /**< Turn radius, m. */
    float t_exit;                /**< Along-track distance on the new leg where the turn ends, m. */
    float t_dir;                 /**< Turn direction: 1 right, -1 left. */
    bool pl_ok;                  /**< A fly-by turn is planned at the end of the active leg. */
    float pl_cn, pl_ce;          /**< Its centre, m. */
    float pl_r;                  /**< Its radius, m. */
    float pl_dir;                /**< Its direction: 1 right, -1 left. */
    float pl_s1;                 /**< Along-track distance on the active leg where it starts, m. */
    bool dwell;                  /**< Hovering over a hover point. */
    bool gates;                  /**< Stabilised-approach gates armed. */
    bool unstable;               /**< Outside a gate in this step. */
    uint16_t timer;              /**< Steps in the dwell or in the landing hover. */
    uint16_t stable;             /**< Consecutive steps stable in the landing hover. */
    uint16_t gate_timer;         /**< Consecutive steps outside a stabilised-approach gate. */
    uint16_t lim_timer;          /**< Steps with the bank command at its limit. */
    uint8_t gate_bits;           /**< Gates exceeded in this step (FMS_GATE_*). */
    float ma_alt;                /**< Missed-approach altitude, m. */
    float phi_prev;              /**< Bank command of the last step, rad. */
    fcs_fms_cmd_t cmd;           /**< Commands to the guidance. */
    fcs_fms_tlm_t tlm;           /**< Telemetry. */
    fcs_fms_faults_t flt;        /**< Faults reported to P2. */
    /* Cross-lane state equalisation */
    azos_u16 eq_timer;           /**< Consecutive steps this lane alone differs from agreeing lanes. */
    azos_u16 dis_timer;          /**< Consecutive steps with another lane disagreeing. */
    azos_u16 eq_count;           /**< Equalisations made (state taken from the other lanes). */
    azos_u8 dis_lanes;           /**< Lanes disagreeing in the last step, bit per lane. */
} fcs_fms_t;

/** Turn plan of a fly-by waypoint (fcs_fms_turn_plan). */
typedef struct {
    float lead;    /**< Distance before the waypoint where the turn starts, m. */
    float radius;  /**< Turn radius, m. */
    float dir;     /**< 1 for a right turn, -1 for a left turn. */
} fcs_fms_turn_t;

/* Pure functions, used by the FMS step and verified by unit tests. */
uint32_t fcs_fms_route_crc(const hal_route_t *r);
fcs_route_stat_t fcs_fms_route_check(const hal_route_t *r, uint8_t *bad);
void fcs_fms_load(fcs_fms_t *f, const hal_route_t *r);
void fcs_fms_leg_pos(float an, float ae, float un, float ue, float pn, float pe, float *along,
                     float *cross);
void fcs_fms_ref_line(float an, float ae, float un, float ue, float pn, float pe, float l1,
                      float *rn, float *re);
void fcs_fms_ref_arc(float cn, float ce, float r, float dir, float pn, float pe, float l1,
                     float *rn, float *re);
float fcs_fms_l1_accel(float vn, float ve, float los_n, float los_e);
bool fcs_fms_turn_plan(float u1n, float u1e, float u2n, float u2e, float v, float len1, float len2,
                       fcs_fms_turn_t *t);
float fcs_fms_app_height(float d);
float fcs_fms_app_speed(float d);
float fcs_fms_stop_speed(float d);
bool fcs_fms_field_elev(const fcs_fms_t *f, float *elev);
void fcs_fms_step(fcs_fms_t *f, const fcs_fms_in_t *in, fcs_fms_out_t *out);

#endif /* FCS_FMS_H */
