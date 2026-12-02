/**
 * @file hal_vision.h
 * @brief Hardware abstraction layer of the vision computer.
 *
 * The vision computer is a unit of its own (docs/design/vision.md): its hardware is two camera
 * inputs with a frame grabber, the calibration memory of the camera pair, receivers on the
 * ARINC 429 lines of two attitude, satellite navigation and radar altimeter installations, and
 * one RS-422 transmitter to each lane of the flight control computer. The vision application
 * reaches all of it through one table of operations (::hal_vis_ops_t) and a context pointer,
 * bundled in ::hal_vis_t, as the flight software reaches its own hardware through hal.h.
 *
 * Units: SI, angles in radians, picture coordinates in pixels (x right, y down, the centre of the
 * top left pixel at 0, 0). Camera axes: x right, y down, z along the optical axis. Body axes:
 * x forward, y right, z down. Requirements: HLR-VIS-* in docs/do178c/SRS-HLR.md.
 */
#ifndef HAL_VISION_H
#define HAL_VISION_H

#include "azos/azos_types.h"
#include "hal.h"
#include "hal_vision_params.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Cameras of the pair (index of the frame and calibration services). */
enum {
    HAL_VIS_LEFT = 0, /**< Left camera: the reference picture. */
    HAL_VIS_RIGHT     /**< Right camera. */
};

/** Navigation sources (index of the navigation service): sensor installations 1 and 2. */
enum {
    HAL_VIS_NAV_1 = 0, /**< AHRS 1, GNSS 1 and radar altimeter 1. */
    HAL_VIS_NAV_2      /**< AHRS 2, GNSS 2 and radar altimeter 2. */
};

/** Validity bits of hal_vis_nav_t::valid: each the next bit up from the one before. */
enum {
    HAL_VIS_NAV_ATT = 1u,                   /**< Attitude and heading valid. */
    HAL_VIS_NAV_POS = HAL_VIS_NAV_ATT << 1u, /**< Position, altitude and velocity valid. */
    HAL_VIS_NAV_HGT = HAL_VIS_NAV_POS << 1u  /**< Radio height valid. */
};

/**
 * Calibration of one camera, from the calibration memory of the camera pair: the pinhole model
 * with Brown-Conrady distortion and the place of the camera on the aircraft.
 *
 * A point (x, y, z) in camera axes is seen at fx xd + cx, fy yd + cy with a = x / z, b = y / z,
 * r2 = a a + b b, xd = a (1 + k1 r2 + k2 r2 r2) + 2 p1 a b + p2 (r2 + 2 a a) and
 * yd = b (1 + k1 r2 + k2 r2 r2) + p1 (r2 + 2 b b) + 2 p2 a b. The nominal camera axes are the
 * body axes y, z and x turned nose down by tilt about the body y axis; the camera as built is the
 * nominal one turned by the rotation vector rot (in nominal camera axes).
 */
typedef struct {
    azos_u16 width, height; /**< Picture size, px. */
    azos_f32 fx, fy;        /**< Focal lengths, px. */
    azos_f32 cx, cy;        /**< Principal point, px. */
    azos_f32 k1, k2;        /**< Radial distortion. */
    azos_f32 p1, p2;        /**< Tangential distortion. */
    azos_f32 pos[HAL_VIS_AXES]; /**< Optical centre in body axes from the aircraft reference point, m. */
    azos_f32 rot[HAL_VIS_AXES]; /**< Rotation vector from the nominal to the as-built camera axes, rad. */
    azos_f32 tilt;          /**< Nominal optical axis below the body x axis, rad. */
} hal_vis_calib_t;

/** One picture of a camera, as the frame grabber holds it. */
typedef struct {
    const azos_u8 *px; /**< width x height pixels, row by row from the top; valid until the next
                            frame_read of this camera. NULL when there is no picture. */
    azos_u32 seq;      /**< Frame counter of the camera pair; the two pictures of one exposure
                            carry the same number. */
    azos_u64 t_us;     /**< Time of the exposure on the vision computer's own clock (the frame
                            grabber latches it at the exposure strobe), us. */
    azos_f32 exp_ms;   /**< Exposure time, ms. */
    azos_f32 gain;     /**< Sensor gain. */
} hal_vis_frame_t;

/** Navigation data of one source, each value as its ARINC 429 word last carried it. */
typedef struct {
    azos_f32 phi, theta, psi;      /**< Roll, pitch and true heading (0..2 pi), rad. */
    hal_geo_t pos;                 /**< Position, WGS-84. */
    azos_f32 alt;                  /**< Altitude above mean sea level, m. */
    azos_f32 vel_n, vel_e, vel_d;  /**< Velocity north, east and down, m/s. */
    azos_f32 height;               /**< Radio height above the ground, m. */
    azos_u8 valid;                 /**< HAL_VIS_NAV_* bits. */
} hal_vis_nav_t;

/** HAL operations of the vision computer. Every operation takes the platform context. */
typedef struct {
    /** Read the calibration of a camera. HAL_E_INVALID when the memory's check fails. */
    hal_status_t (*calib_read)(void *ctx, azos_u8 eye, hal_vis_calib_t *out);
    /** Give the newest complete picture of a camera. HAL_E_INVALID when the camera sends none. */
    hal_status_t (*frame_read)(void *ctx, azos_u8 eye, hal_vis_frame_t *out);
    /** Read the navigation data of a source; valid tells which parts are fresh. */
    hal_status_t (*nav_read)(void *ctx, azos_u8 src, hal_vis_nav_t *out);
    /** Send one report to a lane: the driver frames the bytes (HDLC, address HAL_VIS_LINK_ADDR,
        channel HAL_VIS_LINK_CH, CRC-32 FCS: avionics-buses.md section 12) and queues the frame for
        the RS-422 transmitter. HAL_E_HW when the transmitter cannot take it. */
    hal_status_t (*link_send)(void *ctx, azos_u8 lane, const azos_u8 *bytes, azos_u16 len);
} hal_vis_ops_t;

/** A vision HAL instance: operations and their context. */
typedef struct {
    const hal_vis_ops_t *ops; /**< Operations. */
    void *ctx;                /**< Platform context. */
} hal_vis_t;

#ifdef __cplusplus
}
#endif

#endif /* HAL_VISION_H */
