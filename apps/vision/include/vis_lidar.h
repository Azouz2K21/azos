/**
 * @file vis_lidar.h
 * @brief The obstacle lidar's scans, from echoes to sightings: every echo is placed in level axes
 *        with the attitude, the ground is followed up each column of the scan and taken away, an
 *        echo standing above it is kept when its neighbours agree, and each kept echo is added to
 *        the obstacle map as the cameras' sightings are.
 *
 * Level axes: forward (along the heading), right and down, from the aircraft reference point (as
 * vis_ground.h). A column of the scan looks along one direction; going up it from the lowest beam,
 * the ground goes away and rises or falls gently, so an echo is ground when it is farther than the
 * ground found below it and not steeper above it than VIS_LID_SLOPE (the first ground of a column
 * within VIS_LID_GND_FIRST of the ground under the aircraft). An echo that is not ground and stands
 * more than VIS_LID_OBST_BASE_M plus VIS_LID_OBST_REL times its range above the column's ground is
 * an obstacle echo; it is kept when enough of its eight neighbours have an obstacle echo at about
 * the same range (rain drops and single noise echoes do not). Design and reasons:
 * docs/design/night-sensing.md section 6.
 */
#ifndef VIS_LIDAR_H
#define VIS_LIDAR_H

#include "hal_vision.h"
#include "vis_map.h"
#include "vis_params.h"
#include "vis_rect.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Bits of a beam's class (vis_lidar_t::cls). */
enum {
    VIS_LC_ECHO = 1u,                 /**< The beam has an echo. */
    VIS_LC_GROUND = VIS_LC_ECHO << 1u, /**< Its last echo is ground. */
    VIS_LC_LAST = VIS_LC_GROUND << 1u, /**< Its last echo is an obstacle echo. */
    VIS_LC_FIRST = VIS_LC_LAST << 1u,  /**< Its first echo, nearer than the last, is an obstacle echo. */
    VIS_LC_KEPT = VIS_LC_FIRST << 1u   /**< One of its obstacle echoes was kept (its neighbours agree). */
};

/** Bits of a scan's own check (vis_lid_check). */
enum {
    VIS_LCHK_FROZEN = 1u,                  /**< The same echoes as the scan before. */
    VIS_LCHK_BLOOM = VIS_LCHK_FROZEN << 1u, /**< Most echoes saturated: the receiver is dazzled. */
    VIS_LCHK_BLIND = VIS_LCHK_BLOOM << 1u   /**< Most beams see the window: it is obscured. */
};

/** Counts of the scan in work. */
typedef struct {
    azos_u32 echoes;    /**< Beams with an echo. */
    azos_u32 ground;    /**< Beams whose last echo is ground. */
    azos_u32 obst;      /**< Obstacle echoes. */
    azos_u32 kept;      /**< Of them kept and added to the map. */
    azos_u32 isolated;  /**< Obstacle echoes nearer than VIS_LID_RAIN_M not kept (rain, noise). */
    azos_u32 sat;       /**< Beams with an echo saturated. */
    azos_u32 window;    /**< Beams whose first echo is nearer than VIS_LID_WINDOW_M (the window). */
    azos_u32 sig;       /**< Signature of the echoes (frozen-scan check). */
} vis_lid_stats_t;

/** Where the aircraft was and what the map's fade needs, for the sightings of a scan. */
typedef struct {
    azos_f32 cpsi, spsi;   /**< Cosine and sine of the true heading. */
    azos_f32 alt;          /**< Altitude above mean sea level of the aircraft reference point, m. */
    azos_u8 *seen;         /**< Per level column: an echo fell in it (VIS_UW entries, set here). */
    azos_f32 *nearest;     /**< Per level column: forward distance of the nearest sighting, m (0: none; lowered here). */
    azos_f32 *sigma;       /**< Per level column: sigma of that sighting's distance, m. */
} vis_lid_out_t;

/** The lidar's data in the pipeline. */
typedef struct {
    hal_vis_lid_cal_t cal;                       /**< Its calibration. */
    vis_mat_t axes;                              /**< Its as-built axes in body axes (from lidar to body). */
    azos_f32 sa[HAL_VIS_LID_COLS];               /**< Per column: sine of its azimuth. */
    azos_f32 ca[HAL_VIS_LID_COLS];               /**< Per column: cosine of it. */
    azos_f32 se[HAL_VIS_LID_ROWS];               /**< Per row: sine of its elevation. */
    azos_f32 ce[HAL_VIS_LID_ROWS];               /**< Per row: cosine of it. */
    azos_bool ok;                                /**< The calibration was accepted. */
    hal_vis_beam_t beam[HAL_VIS_LID_BEAMS];      /**< The scan in work, as it came. */
    azos_u8 cls[HAL_VIS_LID_BEAMS];              /**< Per beam: VIS_LC_* bits. */
    vis_mat_t lv;                                /**< From lidar axes to level axes at the scan. */
    azos_f32 org[VIS_AXES];                      /**< The lidar's optical centre in level axes, m. */
    azos_f32 height;                             /**< Aircraft reference point above the ground under it, m. */
    vis_lid_stats_t st;                          /**< Counts of the scan in work. */
} vis_lidar_t;

azos_bool vis_lid_init(vis_lidar_t *l, const hal_vis_lid_cal_t *cal);
void vis_lid_begin(vis_lidar_t *l, const hal_vis_beam_t *beam, azos_f32 phi, azos_f32 theta, azos_f32 height);
void vis_lid_ground_cols(vis_lidar_t *l, azos_u16 c0, azos_u16 n);
void vis_lid_sight_cols(vis_lidar_t *l, azos_u16 c0, azos_u16 n, vis_map_t *map, const vis_lid_out_t *out);
azos_u8 vis_lid_check(const vis_lid_stats_t *st, azos_bool have_prev, azos_u32 prev_sig);
azos_f32 vis_lid_reach(const hal_vis_lid_cal_t *cal, azos_f32 sigma, azos_f32 bg);

#ifdef __cplusplus
}
#endif

#endif /* VIS_LIDAR_H */
