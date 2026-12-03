/**
 * @file hal_vis_report.h
 * @brief The sensed-obstacle report of the vision computer: what it sends to every lane of the
 *        flight control computer on its RS-422 link (docs/icd/avionics-buses.md section 12).
 *
 * The vision computer (apps/vision) finds obstacles in the pictures of the forward stereo camera
 * pair and tells the lanes where they are: a box on the ground, with an identity it keeps from
 * picture to picture, a confidence and the number of pictures it has been reported for. The
 * report is serialised byte by byte by vis_icd_encode (hal/drivers/vis_icd.h), the one codec of
 * the sender and the receivers. Requirements: HLR-VIS-040, HLR-VIS-041, HLR-HAL-100.
 */
#ifndef HAL_VIS_REPORT_H
#define HAL_VIS_REPORT_H

#include "azos/azos_types.h"
#include "hal.h"
#include "hal_vision_params.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Status bits of hal_vis_report_t::status: each the next bit up from the one before. */
enum {
    HAL_VIS_ST_CAM_L = 1u,                       /**< Left camera healthy: pictures coming, not frozen, with contrast. */
    HAL_VIS_ST_CAM_R = HAL_VIS_ST_CAM_L << 1u,   /**< Right camera healthy. */
    HAL_VIS_ST_ALIGN = HAL_VIS_ST_CAM_R << 1u,   /**< The pictures fit the calibration (rows of the two pictures agree). */
    HAL_VIS_ST_NAV = HAL_VIS_ST_ALIGN << 1u,     /**< Attitude, position and height known and the two sources agree. */
    HAL_VIS_ST_PACE = HAL_VIS_ST_NAV << 1u,      /**< Pictures processed at the camera rate: the list is recent. */
    HAL_VIS_ST_VALID = HAL_VIS_ST_PACE << 1u,    /**< NAV and PACE, and either both cameras and ALIGN or LIDAR: the obstacle list may be used. */
    HAL_VIS_ST_MORE = HAL_VIS_ST_VALID << 1u,    /**< More obstacles were found than the report holds (the nearest are sent). */
    HAL_VIS_ST_LIDAR = HAL_VIS_ST_MORE << 1u     /**< Obstacle lidar healthy, its scans used, and it sees far enough (version 2). */
};

/** Flag bits of hal_vis_obst_t::flags: each the next bit up from the one before. */
enum {
    HAL_VIS_OF_OPEN = 1u,                   /**< The top was not seen (above the picture): it is at least the value given. */
    HAL_VIS_OF_NEW = HAL_VIS_OF_OPEN << 1u  /**< First reported with this picture. */
};

/**
 * One sensed obstacle: a box standing on the ground, as the vision computer measured it in the
 * pictures given by hal_vis_report_t::seq.
 */
typedef struct {
    azos_u8 id;           /**< Identity kept from picture to picture, 1 to 255. */
    azos_u8 conf;         /**< Confidence: mean evidence of its map cells, percent. */
    azos_u8 flags;        /**< HAL_VIS_OF_* bits. */
    azos_u8 age;          /**< Pictures it has been reported in, this one included (saturates at 255). */
    hal_geo_t pos;        /**< Centre of its footprint, WGS-84. */
    azos_f32 half_len;    /**< Half length along hdg_deg, m. */
    azos_f32 half_wid;    /**< Half width across hdg_deg, m. */
    azos_f32 hdg_deg;     /**< Direction of the length axis from true north, deg, 0 to below 180. */
    azos_f32 top;         /**< Top above mean sea level, m. */
} hal_vis_obst_t;

/** The sensed-obstacle report. */
typedef struct {
    azos_u8 version;                        /**< Layout version, HAL_VIS_RPT_VERSION. */
    azos_u8 status;                         /**< HAL_VIS_ST_* bits. */
    azos_u8 n;                              /**< Obstacles used, 0 to HAL_VIS_OBST_MAX. */
    azos_u8 pad;                            /**< Alignment (zero, not sent). */
    azos_u32 count;                         /**< Message counter: one more in every message (wraps). */
    azos_u32 seq;                           /**< Frame counter of the camera pair of the pictures the obstacles come from (0: none yet). */
    azos_u32 t_ms;                          /**< Exposure of those pictures on the vision computer's clock, ms (wraps). */
    azos_u16 age_ms;                        /**< From that exposure to the sending of this message, ms (saturates). */
    azos_u16 pad2;                          /**< Alignment (zero, not sent). */
    hal_vis_obst_t obst[HAL_VIS_OBST_MAX];  /**< Obstacles, nearest first; unused entries zero. */
    azos_u32 crc;                           /**< CRC-32 of the serialised fields (vis_icd_crc). */
} hal_vis_report_t;

#ifdef __cplusplus
}
#endif

#endif /* HAL_VIS_REPORT_H */
