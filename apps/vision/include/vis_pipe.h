/**
 * @file vis_pipe.h
 * @brief The work on one exposure, from the two pictures and the lidar's scan to the obstacles,
 *        cut into releases of bounded work: rectify and check the pictures, prefilter, check the
 *        alignment, the smaller pictures, match from the coarsest to the finest size, take the
 *        ground away, find the lidar's ground and obstacle echoes, add the sightings of both to
 *        the map, let the map fade, and take the obstacles out.
 *
 * An exposure has a camera pair, a lidar scan or both. The pictures of a pair are always
 * rectified and checked; they are matched only when the cameras are used (the light is good, or
 * there is no usable scan). A scan is always checked (vis_lid_check); its echoes go to the map
 * only when the lidar is trusted and the scan's own check is clean. When the cameras' part stops
 * (a picture or the alignment check fails, or they are not used), the scan's part goes on alone
 * (docs/design/night-sensing.md section 7).
 *
 * A release does a fixed number of rows or columns of the present stage (VIS_Q_*), whatever the
 * pictures show, so that the time of a release and the number of releases a picture needs are
 * known beforehand (docs/design/vision.md section 7). The caller starts a picture with
 * vis_pipe_start and calls vis_pipe_step until it returns true.
 */
#ifndef VIS_PIPE_H
#define VIS_PIPE_H

#include "hal_vision.h"
#include "vis_ground.h"
#include "vis_lidar.h"
#include "vis_map.h"
#include "vis_mon.h"
#include "vis_params.h"
#include "vis_rect.h"
#include "vis_stereo.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Stages of the work on a pair of pictures, in order. */
typedef enum {
    VIS_ST_IDLE = 0, /**< No picture in work. */
    VIS_ST_RECT,     /**< Rectify both pictures. */
    VIS_ST_PRE,      /**< Prefilter the full-size pictures. */
    VIS_ST_ALIGN,    /**< Check that the rows of the two pictures agree. */
    VIS_ST_PYR,      /**< Half-size and quarter-size pictures and their prefilter. */
    VIS_ST_MATCH,    /**< Match, the coarsest size first. */
    VIS_ST_CELLS,    /**< Place the matched pixels and take the ground away. */
    VIS_ST_LGND,     /**< The lidar's ground and obstacle echoes, and the scan's own check. */
    VIS_ST_PLACE,    /**< Move the map's window to the aircraft. */
    VIS_ST_SIGHT,    /**< Add the cameras' sightings to the map. */
    VIS_ST_LSIGHT,   /**< Add the lidar's kept echoes to the map. */
    VIS_ST_FADE,     /**< Let unseen cells fade. */
    VIS_ST_LABEL,    /**< Join the confirmed cells. */
    VIS_ST_GROUP,    /**< Sum and measure the groups and take the obstacles out. */
    VIS_ST_COUNT     /**< Number of stages. */
} vis_stage_t;

/** Picture sizes the matcher works on: each half the one before. */
enum {
    VIS_LV_FULL = 0, /**< VIS_W x VIS_H: the far distances. */
    VIS_LV_HALF,     /**< VIS_HW x VIS_HH: the middle distances. */
    VIS_LV_QUARTER   /**< VIS_QW x VIS_QH: the near distances. */
};

/** Steps of the stage that makes the smaller pictures. */
enum {
    VIS_PYR_CLEAR = 0, /**< Clear the disparity picture. */
    VIS_PYR_HALF,      /**< Half-size pictures. */
    VIS_PYR_HPRE,      /**< Their prefilter. */
    VIS_PYR_QUARTER,   /**< Quarter-size pictures. */
    VIS_PYR_QPRE       /**< Their prefilter. */
};

/** Where the aircraft was when the pictures were taken. */
typedef struct {
    azos_f32 phi, theta, psi; /**< Roll, pitch and true heading, rad. */
    hal_geo_t pos;            /**< Position, WGS-84. */
    azos_f32 alt;             /**< Altitude above mean sea level, m. */
    azos_f32 height;          /**< Aircraft reference point above the ground under it, m. */
    azos_bool valid;          /**< All of them are known. */
} vis_fix_t;

/** How the work on the last picture ended. */
typedef enum {
    VIS_OUT_NONE = 0, /**< No picture finished yet. */
    VIS_OUT_MAPPED,   /**< Its sightings went into the map and the obstacles were taken out. */
    VIS_OUT_CAMERA,   /**< Stopped after the picture check: a picture frozen or without contrast. */
    VIS_OUT_ALIGN,    /**< Stopped after the alignment check: the pair does not fit its calibration. */
    VIS_OUT_NOFIX,    /**< Stopped after matching: where the aircraft was is not known. */
    VIS_OUT_PLACE,    /**< Stopped: the map's window could not be placed (being emptied, or a jump). */
    VIS_OUT_LIDAR     /**< Stopped: no camera pair was used and the scan's echoes could not be. */
} vis_outcome_t;

/** State and working memory of the pipeline. */
typedef struct {
    vis_rect_t rect;                       /**< Rectification data. */
    vis_match_t match;                     /**< Matcher. */
    vis_view_t view;                       /**< View of the present picture. */
    vis_cells_t cells;                     /**< Table of level columns and disparities. */
    vis_map_t map;                         /**< Obstacle map. */
    azos_u8 img[HAL_VIS_EYES][VIS_PIX];    /**< Rectified pictures. */
    azos_u8 pre[HAL_VIS_EYES][VIS_PIX];    /**< Prefiltered, full size. */
    azos_u8 hz[VIS_PIX];                   /**< Edge-direction picture of the left camera, full size. */
    azos_u8 hhz[VIS_HPIX];                 /**< The same, half size. */
    azos_u8 qhz[VIS_QPIX];                 /**< The same, quarter size. */
    azos_u8 half[HAL_VIS_EYES][VIS_HPIX];  /**< Half size. */
    azos_u8 hpre[HAL_VIS_EYES][VIS_HPIX];  /**< Prefiltered, half size. */
    azos_u8 quar[HAL_VIS_EYES][VIS_QPIX];  /**< Quarter size. */
    azos_u8 qpre[HAL_VIS_EYES][VIS_QPIX];  /**< Prefiltered, quarter size. */
    azos_s16 disp[VIS_PIX];                /**< Disparity of the left picture, 1/VIS_SUB px of the full size (VIS_DISP_NONE: none). */
    azos_s16 row[VIS_W];                   /**< One matched row. */
    azos_f32 nearest[VIS_UW];              /**< Per level column: forward distance of the nearest sighting, m (0: none). */
    azos_f32 nsig[VIS_UW];                 /**< Per level column: sigma of that sighting's distance, m. */
    const azos_u8 *src[HAL_VIS_EYES];      /**< The pictures in work, as the cameras gave them. */
    vis_fix_t fix;                         /**< Where the aircraft was at the exposure. */
    azos_u8 stage;                         /**< vis_stage_t. */
    azos_u8 level;                         /**< Size being matched (0: full). */
    azos_u16 at;                           /**< Next row, column or step of the stage. */
    azos_u32 units;                        /**< Releases used by the picture in work. */
    azos_u32 units_last;                   /**< Releases the last finished picture used. */
    vis_pic_t pic[HAL_VIS_EYES];           /**< Measures of the pictures as they came. */
    azos_u32 prev_sig[HAL_VIS_EYES];       /**< Signature of each camera's last picture. */
    azos_bool have_prev;                   /**< A picture pair was measured before. */
    azos_u8 cam[HAL_VIS_EYES];             /**< VIS_CAM_* bits of each camera's present picture. */
    vis_align_t align;                     /**< Alignment check of the present pair. */
    azos_u8 outcome;                       /**< vis_outcome_t of the last finished picture. */
    vis_match_stats_t mstats[VIS_LEVELS];  /**< Matcher counts per size of the present picture. */
    azos_u16 sightings;                    /**< Sightings of the present picture. */
    azos_u16 floating;                     /**< Sightings of the present picture refused as floating. */
    azos_bool mapped;                      /**< The present picture's sightings went into the map. */
    vis_lidar_t lid;                       /**< The lidar's data and its scan in work. */
    azos_u8 seen[VIS_UW];                  /**< Per level column: a matched pixel or a lidar echo fell in it. */
    azos_bool pair;                        /**< The exposure in work has a camera pair. */
    azos_bool cams;                        /**< Its pictures are matched (the cameras are used). */
    azos_bool cams_done;                   /**< Their sightings go to the map (the cameras' part reached its table). */
    azos_bool aligned;                     /**< The alignment of its pair was checked. */
    azos_bool scan;                        /**< It has a lidar scan. */
    azos_bool lid_trust;                   /**< The scan's echoes may go to the map (the lidar's check is good). */
    azos_bool lid_use;                     /**< They do: trusted, and the scan's own check is clean. */
    azos_bool lchk_done;                   /**< The scan was checked. */
    azos_u8 lchk;                          /**< VIS_LCHK_* bits of that check. */
    azos_u8 cam_out;                       /**< VIS_OUT_CAMERA or VIS_OUT_ALIGN when the cameras' part failed so (else VIS_OUT_NONE). */
    azos_u32 lid_prev_sig;                 /**< Signature of the last scan checked. */
    azos_bool lid_have_prev;               /**< A scan was checked before. */
} vis_pipe_t;

azos_bool vis_pipe_init(vis_pipe_t *p, const hal_vis_calib_t calib[HAL_VIS_EYES]);
azos_bool vis_pipe_lidar(vis_pipe_t *p, const hal_vis_lid_cal_t *cal);
void vis_pipe_start(vis_pipe_t *p, const azos_u8 *left, const azos_u8 *right, const vis_fix_t *fix);
void vis_pipe_start_with(vis_pipe_t *p, const azos_u8 *left, const azos_u8 *right, const hal_vis_beam_t *scan,
                         azos_bool use_cams, azos_bool lid_trust, const vis_fix_t *fix);
azos_bool vis_pipe_step(vis_pipe_t *p);

#ifdef __cplusplus
}
#endif

#endif /* VIS_PIPE_H */
