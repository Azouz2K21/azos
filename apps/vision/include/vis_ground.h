/**
 * @file vis_ground.h
 * @brief From disparities to what stands on the ground: every matched pixel is placed in level
 *        axes with the attitude, the ground is taken away with the height above it, and what is
 *        left is counted in a table of level columns and distances whose full cells are the
 *        sightings of obstacles.
 *
 * Level axes: forward (along the heading), right and down, from the left optical centre. A level
 * column is the column of an upright pinhole camera with the focal length VIS_F_PX that looks
 * along the heading: every point of a vertical line has the same level column and the same level
 * disparity (VIS_F_PX times the baseline over its forward distance), whatever the roll and pitch.
 * The slope of a pixel is its ray's down part over its forward part: a point at the forward
 * distance z is z times the slope below the camera. Design and reasons: docs/design/vision.md
 * section 5.
 */
#ifndef VIS_GROUND_H
#define VIS_GROUND_H

#include "vis_params.h"
#include "vis_rect.h"

#ifdef __cplusplus
extern "C" {
#endif

/** How the rectified camera sees the level world at one exposure. */
typedef struct {
    azos_f32 fwd[VIS_AXES];   /**< Level forward in rectified camera axes. */
    azos_f32 right[VIS_AXES]; /**< Level right in rectified camera axes. */
    azos_f32 down[VIS_AXES];  /**< Down in rectified camera axes. */
    azos_f32 cam_h;           /**< Left optical centre above the ground under the aircraft, m. */
    azos_f32 cam_fwd;         /**< Left optical centre ahead of the aircraft reference point, level axes, m. */
    azos_f32 cam_right;       /**< Left optical centre right of the aircraft reference point, level axes, m. */
    azos_f32 fb;              /**< Disparity times distance: VIS_F_PX times the baseline, px m. */
    azos_f32 ax[VIS_W];       /**< Per picture column: (x - VIS_CX) / VIS_F_PX. */
} vis_view_t;

/** Counts of one picture's matched pixels and the table of level columns and disparities. */
typedef struct {
    azos_u16 n[VIS_BINS][VIS_UW];    /**< Pixels above the ground per disparity bin and level column. */
    azos_u16 frac[VIS_BINS][VIS_UW]; /**< Sum of their level disparities above the start of the bin, 1/VIS_SUB px. */
    azos_s16 top[VIS_BINS][VIS_UW];  /**< Smallest slope of them (the highest pixel), 1/VIS_SLOPE_ONE. */
    azos_s16 bot[VIS_BINS][VIS_UW];  /**< Largest slope of them (the lowest pixel), 1/VIS_SLOPE_ONE. */
    azos_u16 row[VIS_BINS][VIS_UW];  /**< First picture row of them. */
    azos_u8 seen[VIS_UW];            /**< A matched pixel fell in this level column. */
    azos_u8 high[VIS_UW];            /**< A pixel of this level column is higher above the camera than is counted. */
    azos_f32 edge[VIS_UW];           /**< Largest slope (down over forward) of a pixel on the picture's border in this level column (-VIS_BIG: none). */
    azos_u32 valid;                  /**< Matched pixels placed. */
    azos_u32 ground;                 /**< Of them on the ground (inside the tolerance). */
    azos_u32 above;                  /**< Above the ground and counted in the table. */
    azos_u32 below;                  /**< Below the ground by more than the tolerance. */
    azos_u32 out;                    /**< Above the ground but not counted: too high, too near or too far. */
    azos_u32 resid[VIS_RES_BINS];    /**< Histogram of disparity minus the disparity of the ground at that pixel. */
} vis_cells_t;

/** One sighting: a full run of cells of a level column. */
typedef struct {
    azos_f32 fwd;   /**< Ahead of the aircraft reference point, level axes, m. */
    azos_f32 right; /**< Right of it, m. */
    azos_f32 sigma; /**< Standard deviation of fwd from the disparity error, m. */
    azos_f32 top;   /**< Highest pixel above the ground, at the sighting's distance, m. */
    azos_f32 bot;   /**< Lowest pixel above the ground, at the sighting's distance, m. */
    azos_u16 n;     /**< Pixels. */
    azos_bool open; /**< The top is not known: it is in the first rows of the picture or higher than is counted. */
} vis_hit_t;

void vis_view_set(vis_view_t *v, const vis_rect_t *r, azos_f32 phi, azos_f32 theta, azos_f32 ref_height);
void vis_cells_clear(vis_cells_t *c);
void vis_cells_row(vis_cells_t *c, const vis_view_t *v, const azos_s16 *disp, azos_u16 y);
azos_u8 vis_cells_hits(const vis_cells_t *c, const vis_view_t *v, azos_u16 u, vis_hit_t *hits, azos_u8 max);

#ifdef __cplusplus
}
#endif

#endif /* VIS_GROUND_H */
