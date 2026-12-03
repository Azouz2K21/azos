/**
 * @file fcs_vis.h
 * @brief Sensed obstacles in the lanes: the vision computer's reports received on each lane's own
 *        link, checked, exchanged on CCDL channel 2 and voted, and the sensed obstacles the lanes
 *        keep once a report has shown them long enough (fcs_vis.c).
 *
 * The flight management puts the kept obstacles in its obstacle map after the uploaded ones
 * (fcs_fms_path.c). Kept obstacles only grow and stay when the vision computer fails: a failure
 * of the vision never removes an obstacle and never makes the aircraft less careful.
 *
 * Requirements: HLR-FCS-300 to HLR-FCS-311 in docs/do178c/SRS-HLR.md; design and safety
 * argument: docs/design/sensed-obstacles.md.
 */
#ifndef FCS_VIS_H
#define FCS_VIS_H

#include "azos/azos_types.h"
#include "fcs_vis_params.h"
#include "hal.h"
#include "hal_vis_report.h"
#include "vis_icd.h"

/** Faults of the vision use (bit f of fcs_vis_faults_t::active). */
typedef enum {
    FVS_FLT_FAIL = 0,     /**< VISION FAIL (latched): no valid voted report of a new picture for FVS_FAIL_MS once one was seen or the unit has talked (a frame on the link, accepted or refused, or a voted report) for FVS_START_MS. detail: status bits of the last voted report. */
    FVS_FLT_LINK,         /**< This lane's link silent for FVS_LINK_MS once heard (ends FVS_HOLD_MS after it is not). */
    FVS_FLT_REPORT,       /**< A report on this lane's link refused. detail: fcs_vis_refuse_t. */
    FVS_FLT_VOTE,         /**< The lanes disagree on the report or on the kept obstacles for FVS_VOTE_MS (ends FVS_HOLD_MS after they agree). detail: lane bits. */
    FVS_FLT_IMPLAUSIBLE,  /**< A sensed obstacle refused as implausible. detail: its identity. */
    FVS_FLT_AHEAD,        /**< OBSTACLE AHEAD (latched): a kept obstacle ahead, the flight management avoiding one, or one left out of the map. detail: kept obstacle. */
    FVS_FLT_FULL,         /**< A kept obstacle did not fit in the obstacle map: the flight management holds. detail: obstacles left out. */
    FVS_FLT_LIDAR,        /**< LIDAR FAIL (latched): no valid voted report of a new picture with the lidar bit for FVS_FAIL_MS once one was seen or the unit has talked for FVS_START_MS. detail: status bits of the last voted report. */
    FVS_FLT_NOREP,        /**< No report voted for FVS_FAIL_MS once the unit has talked (latched as VISION FAIL is): it is silent or every report is refused. LIDAR FAIL is not shown with it. detail: reason of the refusal held on this lane's link (fcs_vis_refuse_t), 0 when silent. */
    FVS_FLT_RESTART,      /**< The unit started again: this lane's link took up a new sequence of message counters (held FVS_HOLD_MS). detail: how many since the lane started (saturates). */
    FVS_FLT_COUNT
} fcs_vis_flt_t;

/** Why a report was refused (detail of FVS_FLT_REPORT): the vis_icd_result_t codes 1 to 10, then these. */
typedef enum {
    FVS_REF_COUNTER = VIS_ICD_E_CONF + 1, /**< The message counter did not advance. */
    FVS_REF_AGE,          /**< Its pictures were older than FVS_AGE_MAX_MS. */
    FVS_REF_BIG,          /**< Longer than a report. */
    FVS_REF_FRAME         /**< Refused by the HAL before the lane saw it (the link's frame check, address, length): only as the detail of FVS_FLT_NOREP. */
} fcs_vis_refuse_t;

/** Faults reported to P2 (bit f of active: fault f active, with detail[f]). */
typedef struct {
    azos_u32 active;               /**< Active faults, bit per fcs_vis_flt_t. */
    azos_u8 detail[FVS_FLT_COUNT]; /**< Detail of each fault. */
} fcs_vis_faults_t;

/** One sensed obstacle kept by the lanes: a box standing on the ground. */
typedef struct {
    hal_geo_t pos;      /**< Centre of the footprint, WGS-84. */
    azos_f32 half_len;  /**< Half length along hdg_deg, m. */
    azos_f32 half_wid;  /**< Half width, m. */
    azos_f32 hdg_deg;   /**< Direction of the length axis from true north, deg. */
    azos_f32 top;       /**< Top above mean sea level, m (raised by FVS_OPEN_TOP_M when it was not seen). */
    azos_u8 id;         /**< Vision identity that made or last grew it. */
    azos_u8 open;       /**< 1: its top was never seen. */
} fcs_vis_box_t;

/** The kept sensed obstacles: what the flight management puts in its map. */
typedef struct {
    azos_u8 n;                          /**< Obstacles kept. */
    azos_u32 ver;                       /**< One more at every change of the set. */
    azos_u32 crc;                       /**< CRC-32 of the set, compared across the lanes. */
    fcs_vis_box_t box[FVS_BOX_MAX];     /**< The obstacles. */
} fcs_vis_set_t;

/** An identity of the vision computer followed by the lanes. */
typedef struct {
    azos_u8 id;         /**< Identity, 0: free slot. */
    azos_u8 hits;       /**< Pictures counted toward belief since its count started (saturates). */
    azos_u8 box;        /**< Kept obstacle it made or grew, plus 1 (0: not yet confirmed). */
    azos_u32 first_ms;  /**< Exposure of the picture its count started at (vision computer clock), ms. */
    azos_u32 last_ms;   /**< Exposure of its last picture, ms. */
    azos_u32 last_pic;  /**< Frame counter of its last picture. */
    azos_u8 close;      /**< 1: first sighted much nearer than the unit should have seen it: more evidence asked. */
    azos_u8 need;       /**< Pictures it must be counted in to be believed (0: none of its pictures used yet). */
    azos_u32 wait_ms;   /**< and the time they must span, ms. */
    fcs_vis_box_t foot; /**< Footprint of its first sighting (of the latest, for a close one that moved off it). */
} fcs_vis_trk_t;

/** A crew or maintenance alert with debounce: set and release conditions, a release delay, a
    minimum on-time and a minimum off-time (latch_step in fcs_vis.c). */
typedef struct {
    azos_u8 on;         /**< 1: the alert is on. */
    azos_u16 t_state;   /**< Steps since it last changed (saturates; AZOS_U16_MAX at start). */
    azos_u16 t_clear;   /**< Steps its release condition has held without a break. */
} fcs_vis_latch_t;

/** The vision message of CCDL channel 2: the sender's latest accepted report and its kept set. */
typedef struct {
    azos_u8 lane;       /**< Sending lane. */
    azos_u8 state;      /**< Sender's lane state. */
    azos_u32 seq;       /**< Sender's message sequence number. */
    azos_u8 offered;    /**< 1: a report follows (accepted within FVS_FRESH_MS), 0: none. */
    azos_u32 count;     /**< The report's message counter. */
    azos_u32 pic;       /**< Its frame counter. */
    azos_u32 t_ms;      /**< Exposure of its pictures, ms. */
    azos_u8 status;     /**< Its status bits (HAL_VIS_ST_*). */
    azos_u8 n;          /**< Its obstacles. */
    hal_vis_obst_t obst[HAL_VIS_OBST_MAX]; /**< The obstacles (zero beyond n). */
    azos_u32 set_crc;   /**< CRC of the sender's kept set (fcs_vis_set_t::crc). */
} fcs_vis_msg_t;

/** Navigation for one step. */
typedef struct {
    azos_bool pos_ok;   /**< Position and velocity valid. */
    hal_geo_t pos;      /**< Position, WGS-84. */
    azos_f32 vn, ve;    /**< Ground velocity along true north and east, m/s. */
    azos_bool alt_ok;   /**< Altitude valid. */
    azos_f32 alt;       /**< Altitude above mean sea level, m. */
    azos_bool gnd_ok;   /**< Ground elevation under the aircraft known. */
    azos_f32 gnd;       /**< That elevation, m above mean sea level. */
    azos_bool hdg_ok;   /**< Heading valid. */
    azos_f32 hdg;       /**< True heading, rad: where the cameras look. */
} fcs_vis_nav_t;

/** A record of the aircraft's way: where it was and where the cameras looked. */
typedef struct {
    azos_bool ok;       /**< Position and heading valid. */
    hal_geo_t pos;      /**< Position, WGS-84. */
    azos_f32 hdg;       /**< True heading, rad. */
} fcs_vis_way_t;

/** Telemetry: the summary and one kept obstacle per frame, in turn. */
enum {
    FVS_TLM_SEEN = 1u,                    /**< A valid voted report has been seen (the unit is fitted). */
    FVS_TLM_FAIL = FVS_TLM_SEEN << 1u,    /**< VISION FAIL. */
    FVS_TLM_AHEAD = FVS_TLM_FAIL << 1u,   /**< OBSTACLE AHEAD. */
    FVS_TLM_VALID = FVS_TLM_AHEAD << 1u,  /**< The last voted report was valid. */
    FVS_TLM_CAMS = FVS_TLM_VALID << 1u,   /**< The last voted report had both camera bits and the alignment bit: the cameras are available. */
    FVS_TLM_LIDAR = FVS_TLM_CAMS << 1u,   /**< It had the lidar bit: the lidar is available. */
    FVS_TLM_LFAIL = FVS_TLM_LIDAR << 1u   /**< LIDAR FAIL as the crew is told: not while no report is voted (FVS_FLT_NOREP). */
};

/** Vision part of the lane telemetry. */
typedef struct {
    azos_u8 n;          /**< Obstacles kept. */
    azos_u8 flags;      /**< FVS_TLM_* bits. */
    azos_u8 idx;        /**< Index of the obstacle given in box (meaningful below n). */
    azos_u8 tracks;     /**< Identities followed. */
    fcs_vis_box_t box;  /**< Kept obstacle idx. */
} fcs_vis_tlm_t;

/** State of the vision use in one lane. */
typedef struct {
    /* This lane's link */
    azos_bool heard;            /**< A report has been accepted on the link since start. */
    azos_u32 rx_frames;         /**< Frames the HAL had received at the last read. */
    azos_u32 rx_refused;        /**< Frame ends the HAL had refused at the last read. */
    azos_u16 bad_hold;          /**< Steps since the HAL last refused one are fewer than FVS_HOLD_MS: this many left. */
    azos_u32 last_count;        /**< Message counter of the last accepted report. */
    hal_vis_report_t own;       /**< The last accepted report. */
    azos_u16 own_age;           /**< Steps since it was accepted (saturates). */
    azos_u16 ref_hold;          /**< Steps the report-refused fault stays (FVS_HOLD_MS after the last refusal). */
    azos_u8 ref;                /**< Why the last report was refused (fcs_vis_refuse_t or vis_icd_result_t). */
    azos_u8 rs_n;               /**< Good reports in a row, behind the last accepted counter, each counter 1 above the one before (saturates): a new sequence taking shape. */
    azos_u32 rs_last;           /**< Message counter of the last of them. */
    azos_u8 rs_seen;            /**< New sequences taken up since start (saturates). */
    azos_u16 rs_hold;           /**< Steps the restart fault stays. */
    /* Exchange */
    fcs_vis_msg_t sent;         /**< This lane's message of the last step, as sent. */
    azos_u32 tx_seq;            /**< Its sequence number. */
    fcs_vis_msg_t rx[HAL_LANES];  /**< The other lanes' latest messages. */
    azos_bool fresh[HAL_LANES];   /**< Lane j's message was received in this step. */
    azos_u32 rx_seq[HAL_LANES];   /**< Sequence number of lane j's latest accepted message. */
    /* Vote */
    azos_bool voted;            /**< A report has been voted since start. */
    azos_u32 v_count;           /**< Message counter of the last voted report. */
    azos_u32 v_pic;             /**< Frame counter of the last picture whose obstacles were used. */
    azos_u8 v_status;           /**< Status bits of the last voted report. */
    azos_u16 vote_bad;          /**< Consecutive steps with lanes in disagreement. */
    azos_u8 vote_lanes;         /**< Lanes disagreeing, bit per lane. */
    /* Validity */
    azos_bool seen;             /**< A valid voted report has been seen: the unit is fitted. */
    azos_bool talked;           /**< A frame has come on this lane's link (accepted or refused) or a report has been voted: the unit is fitted. */
    azos_u16 talk;              /**< Steps since it first did (saturates; counted by fcs_vis_link). */
    azos_u16 quiet;             /**< Steps since the last new voted report, or since the unit first talked (saturates; counted by fcs_vis_link). */
    fcs_vis_latch_t rep_l;      /**< No report voted (FVS_FLT_NOREP). */
    azos_u16 invalid;           /**< Steps since the last valid voted report of a new picture (saturates). */
    fcs_vis_latch_t fail_l;     /**< VISION FAIL. */
    azos_bool lid_seen;         /**< A valid voted report with the lidar bit has been seen. */
    azos_u16 lid_invalid;       /**< Steps since the last valid voted report of a new picture with the lidar bit (saturates). */
    fcs_vis_latch_t lid_l;      /**< LIDAR FAIL. */
    fcs_vis_latch_t link_l;     /**< VIS LINK. */
    fcs_vis_latch_t vote_l;     /**< VIS VOTE. */
    azos_u16 impl_hold;         /**< Steps the implausible fault stays. */
    azos_u8 impl_id;            /**< Identity refused last. */
    /* Identities and kept obstacles */
    fcs_vis_trk_t trk[FVS_TRK_MAX]; /**< Identities followed. */
    fcs_vis_set_t set;          /**< Kept obstacles. */
    fcs_vis_way_t way[FVS_WAY_N]; /**< The aircraft's way: the present record and those of the last FVS_SEE_LATE_MS. */
    azos_u8 way_i;              /**< Next record written. */
    azos_u8 way_n;              /**< Records held. */
    azos_u16 way_timer;         /**< Steps since the last record. */
    azos_bool ahead;            /**< A kept obstacle is ahead (velocity check, with hysteresis). */
    azos_u8 ahead_box;          /**< Which. */
    fcs_vis_latch_t ahead_l;    /**< OBSTACLE AHEAD. */
    azos_u8 told[FVS_BOX_MAX];  /**< 1: kept obstacle i has had its OBSTACLE AHEAD (it stays with the
                                     obstacle as it grows; a new one starts at 0). */
    azos_u8 out_told;           /**< Obstacles left out of the map when OBSTACLE AHEAD last told it. */
    azos_u8 tlm_idx;            /**< Kept obstacle shown in the telemetry. */
    azos_u16 tlm_timer;         /**< Steps it has been shown. */
    fcs_vis_faults_t flt;       /**< Faults reported to P2. */
} fcs_vis_t;

/* Pure functions, used by the lane and verified by unit tests. */
void fcs_vis_init(fcs_vis_t *v);
void fcs_vis_link(fcs_vis_t *v, azos_bool got, const azos_u8 *buf, azos_u16 len, azos_u32 frames, azos_u32 refused);
azos_u16 fcs_vis_msg_encode(const fcs_vis_msg_t *m, azos_u8 out[FVS_MSG_BYTES]);
azos_u8 fcs_vis_msg_decode(const azos_u8 *b, azos_u16 len, azos_u8 from, fcs_vis_msg_t *m);
azos_bool fcs_vis_peer(fcs_vis_t *v, azos_u8 from, const fcs_vis_msg_t *m);
void fcs_vis_offer(fcs_vis_t *v, azos_u8 lane, azos_u8 state, fcs_vis_msg_t *m);
void fcs_vis_step(fcs_vis_t *v, azos_u8 lane, const fcs_vis_nav_t *nav);
void fcs_vis_alert(fcs_vis_t *v, azos_bool fms_avoiding, azos_u8 avoid_box, azos_u8 left_out);
void fcs_vis_tlm(const fcs_vis_t *v, fcs_vis_tlm_t *t);

#endif /* FCS_VIS_H */
