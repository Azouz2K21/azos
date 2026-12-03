/**
 * @file vis_app.h
 * @brief The vision computer's application: its AZOS configuration, its processes and the data
 *        of its two partitions.
 *
 * The vision computer is a processor module of its own, outside the three lanes of the flight
 * control computer, running AZOS with this configuration (docs/design/vision.md section 1):
 *
 * | Partition | DAL | Ticks | Processes |
 * |---|---|---|---|
 * | P0 SENSE  | C | 0-8 | input (tick 0, every minor frame); step 1 to 8 (ticks 1-8, every minor frame) |
 * | P1 REPORT | C | 9   | report (tick 9, first minor frame of every major frame: 40 Hz) |
 *
 * The input process reads both navigation sources into a short history, takes the newest picture
 * pair and the obstacle lidar's scan of the same frame sync when the pipeline is idle (or either
 * alone: HLR-VIS-051), finds where the aircraft was at their exposure and starts the pipeline
 * (vis_pipe.h) on them, the cameras matched unless their picture check is bad and the lidar
 * usable (HLR-VIS-057); when a picture is finished it updates the camera, alignment, lidar and
 * navigation checks and the obstacles, and publishes them on the sampling port "sense". Each step
 * process does one release of the pipeline's work, so a picture takes at most VIS_STEPS releases
 * a minor frame. The report process reads the port, adds the check of its own (the obstacles are
 * recent: the sensing partition keeps pace), builds the sensed-obstacle report (hal_vis_report.h)
 * and sends it to every lane. The report partition runs whatever the sensing partition does: when
 * that one stops or falls behind, the lanes are told so within a report or two.
 *
 * Requirements: HLR-VIS-001 to HLR-VIS-005, HLR-VIS-011 to HLR-VIS-013, HLR-VIS-032,
 * HLR-VIS-040 to HLR-VIS-043, HLR-VIS-050 to HLR-VIS-058.
 */
#ifndef VIS_APP_H
#define VIS_APP_H

#include "azos/azos.h"
#include "hal_params.h"
#include "hal_vis_report.h"
#include "hal_vision.h"
#include "vis_faults.h"
#include "vis_params.h"
#include "vis_pipe.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Code of a vision catalogue entry in the AZOS fault log (application range of azos_faults.h). */
#define VIS_FAULT_KCODE(code) ((azos_u16)(AZOS_FAULT_APP_FIRST + (azos_u16)(code)))

/** Partitions. */
enum {
    VIS_PART_SENSE = 0, /**< P0: pictures to obstacles. */
    VIS_PART_REPORT,    /**< P1: the report to the lanes. */
    VIS_PART_COUNT
};

/** Schedule-table entries, in release order. */
enum {
    VIS_PROC_INPUT = 0,                                    /**< Navigation history, pictures, checks, port. */
    VIS_PROC_STEP_FIRST,                                   /**< First of the VIS_STEPS step processes. */
    VIS_PROC_REPORT = VIS_PROC_STEP_FIRST + VIS_STEPS,     /**< The report to the lanes. */
    VIS_PROC_COUNT
};

/** Ports. */
enum {
    VIS_PORT_SENSE = 0, /**< Sampling, SENSE to REPORT: vis_msg_sense_t. */
    VIS_PORT_COUNT
};

/** The navigation sources as the input process read them at one time. */
typedef struct {
    azos_u64 t_us;                           /**< AZOS time of the reading, us. */
    hal_vis_nav_t nav[HAL_VIS_NAV_SOURCES];  /**< Each source, its position carried forward (vis_app.c nav_carry). */
} vis_nav_sample_t;

/** Message of the port "sense": the state of the sensing partition. */
typedef struct {
    azos_u32 beat;                          /**< One more in every message. */
    azos_u32 seq;                           /**< Frame counter of the last picture whose obstacles were taken out (0: none yet). */
    azos_u64 t_us;                          /**< Its exposure, AZOS time, us. */
    azos_u32 pictures;                      /**< Pictures whose obstacles were taken out since the partition started. */
    azos_u32 dropped;                       /**< Picture pairs not worked on since then (the pipeline was busy, or the pair incomplete). */
    azos_u16 units;                         /**< Releases the last finished picture used. */
    azos_u8 status;                         /**< HAL_VIS_ST_CAM_L, _CAM_R, _ALIGN, _NAV and _LIDAR as they are now. */
    azos_u8 outcome;                        /**< vis_outcome_t of the last finished picture. */
    azos_u8 more;                           /**< More obstacles than the report holds. */
    azos_u8 n;                              /**< Obstacles used. */
    azos_u8 used;                           /**< VIS_USED_* bits: the sensors whose sightings went into the map with the last finished picture. */
    azos_u8 pad;                            /**< Alignment (zero). */
    hal_vis_obst_t obst[HAL_VIS_OBST_MAX];  /**< Obstacles of that picture seen in at least VIS_RPT_AGE_MIN pictures, nearest first. */
} vis_msg_sense_t;

/** Bits of vis_msg_sense_t::used. */
enum {
    VIS_USED_CAMS = 1u,                  /**< The cameras' sightings. */
    VIS_USED_LIDAR = VIS_USED_CAMS << 1u /**< The lidar's. */
};

/** A state with hysteresis: it changes once the condition to change it has held for a time. */
typedef struct {
    azos_bool on;      /**< State. */
    azos_bool holding; /**< The condition to change it holds. */
    azos_u64 t0;       /**< Since when, AZOS time, us. */
} vis_hyst_t;

/** A check with persistence: bad after VIS_CHK_BAD_N bad results in a row, good again after VIS_CHK_GOOD_N good ones. */
typedef struct {
    azos_u8 bad;   /**< Bad results in a row. */
    azos_u8 good;  /**< Good results in a row. */
    azos_bool ok;  /**< State. */
} vis_check_t;

/** Data of partition SENSE (its memory region). */
typedef struct {
    vis_pipe_t pipe;                          /**< The pipeline. */
    azos_bool ready;                          /**< The calibrations were read and accepted. */
    azos_bool in_work;                        /**< A picture pair is in the pipeline. */
    azos_u32 work_seq;                        /**< Its frame counter. */
    azos_u64 work_t;                          /**< Its exposure, AZOS time, us. */
    azos_u8 fix_why;                          /**< vis_nav_why_t of its fix. */
    vis_nav_sample_t ring[VIS_NAV_RING];      /**< Navigation history, oldest overwritten. */
    azos_u8 ring_at;                          /**< Next entry to write. */
    azos_u8 ring_n;                           /**< Entries written (up to VIS_NAV_RING). */
    hal_geo_t raw_pos[HAL_VIS_NAV_SOURCES];   /**< Per source: the position as the source last gave it. */
    azos_u64 raw_t[HAL_VIS_NAV_SOURCES];      /**< Per source: when that position first came, us (0: never). */
    azos_u32 last_seq;                        /**< Frame counter of the last pair taken or passed over. */
    azos_u32 cam_seq[HAL_VIS_EYES];           /**< Per camera: frame counter of its newest picture. */
    azos_u64 cam_t[HAL_VIS_EYES];             /**< Per camera: AZOS time its newest picture came (0: none yet). */
    vis_check_t cam[HAL_VIS_EYES];            /**< Per camera: the picture checks (frozen, flat). */
    vis_check_t align;                        /**< The alignment check. */
    azos_u8 nav_ok;                           /**< Navigation usable now (vis_nav_choose on the newest reading). */
    azos_u8 nav_why;                          /**< vis_nav_why_t of the last choice. */
    azos_u32 flt[HAL_VIS_EYES];               /**< Bit c of entry k: fault code c with detail k (or of a fault without a camera detail, entry 0) detected and not yet gone. */
    azos_bool lid_ready;                      /**< The lidar's calibration was read and accepted. */
    azos_u32 lid_seq;                         /**< Scan counter of its newest scan (0: none yet). */
    azos_u64 lid_t;                           /**< AZOS time its newest scan came (the start of the partition before one). */
    azos_u64 lid_exp;                         /**< Frame sync of its newest scan, AZOS time, us. */
    azos_u32 lid_taken;                       /**< Scan counter of the last scan taken or passed over. */
    azos_u8 lid_bit;                          /**< Built-in test result of its newest scan. */
    azos_u8 work_bit;                         /**< Built-in test result of the scan in work. */
    vis_check_t lid;                          /**< The lidar check (frozen, bloomed, blind, BIT) of the scans worked on. */
    azos_f32 reach;                           /**< Reach of the reference wire at the newest scan, m. */
    vis_hyst_t shrt;                          /**< The reach is short (HLR-VIS-055). */
    azos_f32 eg;                              /**< Exposure time times gain of the newest pictures, ms. */
    vis_hyst_t low;                           /**< The light is low for the cameras (HLR-VIS-056). */
    vis_msg_sense_t msg;                      /**< The message of the port. */
} vis_sense_t;

/** Data of partition REPORT (its memory region). */
typedef struct {
    azos_u32 count;                           /**< Message counter of the last report. */
    hal_vis_report_t rpt;                     /**< The last report. */
    azos_u8 wire[HAL_VIS_RPT_MAX_BYTES];      /**< It serialised. */
    azos_u16 len;                             /**< Its length. */
    azos_u32 sent[HAL_LANES];                 /**< Per lane: reports the link took. */
    azos_u32 flt[HAL_LANES];                  /**< Bit c of entry k: fault code c for lane k (or of a fault without a lane detail, entry 0) detected and not yet gone. */
} vis_out_t;

/** The application. */
typedef struct {
    const hal_vis_t *hal;                          /**< The vision computer's hardware. */
    azos_t *os;                                    /**< Its AZOS instance. */
    vis_sense_t sense;                             /**< P0 data. */
    vis_out_t out;                                 /**< P1 data. */
    azos_partition_cfg_t parts[VIS_PART_COUNT];    /**< Partition table. */
    azos_process_cfg_t procs[VIS_PROC_COUNT];      /**< Schedule table. */
    azos_port_cfg_t ports[VIS_PORT_COUNT];         /**< Port table. */
    azos_region_cfg_t regions[VIS_PART_COUNT];     /**< Memory regions: each partition's data. */
    azos_config_t cfg;                             /**< The configuration. */
} vis_app_t;

/** Why the navigation could not be used (vis_sense_t::nav_why, the detail of VIS_FLT_NAV_DISAGREE). */
typedef enum {
    VIS_NAV_GOOD = 0,   /**< Usable. */
    VIS_NAV_NONE,       /**< No source has attitude, position and height. */
    VIS_NAV_ATT,        /**< The two sources' roll or pitch differ by more than VIS_NAV_ATT_TOL_RAD. */
    VIS_NAV_HDG,        /**< Their headings differ by more than VIS_NAV_HDG_TOL_RAD. */
    VIS_NAV_POS,        /**< Their positions are more than VIS_NAV_POS_TOL_M apart. */
    VIS_NAV_HGT,        /**< Their heights differ by more than the tolerance (VIS_NAV_HGT_TOL_M, VIS_NAV_HGT_TOL_REL). */
    VIS_NAV_OLD         /**< No reading brackets the exposure (it is older than the history or after the newest reading). */
} vis_nav_why_t;

azos_status_t vis_app_init(vis_app_t *a, azos_t *os, const azos_port_t *port, const hal_vis_t *hal);
const azos_fault_def_t *vis_fault_catalogue(azos_u16 *count);
vis_nav_why_t vis_nav_choose(const hal_vis_nav_t nav[HAL_VIS_NAV_SOURCES], vis_fix_t *fix);
azos_bool vis_nav_at(const vis_nav_sample_t *ring, azos_u8 at, azos_u8 n, azos_u64 t_us, vis_nav_sample_t *out);
void vis_check_update(vis_check_t *c, azos_bool good);
void vis_hyst_step(vis_hyst_t *h, azos_bool set, azos_bool clear, azos_u64 now, azos_u32 set_us, azos_u32 clear_us);
azos_u8 vis_obst_take(const vis_map_t *m, hal_vis_obst_t out[HAL_VIS_OBST_MAX], azos_bool *more);
void vis_report_build(const vis_msg_sense_t *s, azos_bool fresh, azos_u64 now_us, azos_u32 count, hal_vis_report_t *r);

#ifdef __cplusplus
}
#endif

#endif /* VIS_APP_H */
