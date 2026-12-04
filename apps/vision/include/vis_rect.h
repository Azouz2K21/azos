/**
 * @file vis_rect.h
 * @brief Rectification of the camera pair: from the two calibrations to a table that turns each
 *        picture into the picture of an ideal camera (no distortion, focal length VIS_F_PX,
 *        principal point VIS_CX, VIS_CY) whose rows are parallel to the line between the two
 *        cameras, so that a point of the world is in the same row of both pictures; then the
 *        prefilter and the half-size pictures the matcher works on.
 *
 * Rectified camera axes: x from the left to the right optical centre, z the nominal optical axis
 * made square to x, y = z cross x (down). Design: docs/design/vision.md section 3.
 */
#ifndef VIS_RECT_H
#define VIS_RECT_H

#include "hal_vision.h"
#include "vis_params.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Axis indices of a vector and of a matrix. */
enum {
    VIS_AX_X = 0, /**< x. */
    VIS_AX_Y,     /**< y. */
    VIS_AX_Z      /**< z. */
};

/** A 3 x 3 matrix: m[i][j] is row i, column j. */
typedef struct {
    azos_f32 m[VIS_AXES][VIS_AXES]; /**< Elements. */
} vis_mat_t;

/** Rectification data of the camera pair, built once from the calibrations. */
typedef struct {
    /** Per rectified pixel and camera: the place in the camera's picture that it is taken from:
        index of the top left of the four pixels, then the weights of the right column and of the
        lower row in 1/VIS_LUT_ONE; VIS_LUT_NONE when the place is outside the picture. */
    azos_u32 lut[HAL_VIS_EYES][VIS_PIX];
    vis_mat_t axes;                    /**< Rectified camera axes in body axes: column j is axis j (from rectified to body axes). */
    vis_mat_t eye[HAL_VIS_EYES];       /**< From rectified to each camera's as-built axes. */
    azos_f32 pos[VIS_AXES];            /**< Left optical centre in body axes, m. */
    azos_f32 base;                     /**< Distance between the optical centres, m. */
    azos_u16 x0, x1, y0, y1;           /**< Rectangle (inclusive) inside which both rectified pictures are complete. */
    azos_bool ok;                      /**< The table was built from two acceptable calibrations. */
} vis_rect_t;

void vis_sensor_axes(azos_f32 tilt, const azos_f32 rot[VIS_AXES], vis_mat_t *out);
azos_bool vis_lens_project(const hal_vis_calib_t *c, const azos_f32 p[VIS_AXES], azos_f32 *x, azos_f32 *y);
azos_bool vis_rect_build(vis_rect_t *r, const hal_vis_calib_t calib[HAL_VIS_EYES]);
void vis_rect_rows(const vis_rect_t *r, azos_u8 eye, const azos_u8 *src, azos_u16 y, azos_u16 n, azos_u8 *dst);
void vis_hz_rows(const azos_u8 *src, azos_u16 w, azos_u16 h, azos_u16 y, azos_u16 n, azos_u8 *dst);
void vis_pre_rows(const azos_u8 *src, azos_u16 w, azos_u16 h, azos_u16 y, azos_u16 n, azos_u8 *dst);
void vis_half_rows(const azos_u8 *src, azos_u16 w, azos_u16 h, azos_u16 y, azos_u16 n, azos_u8 *dst);

#ifdef __cplusplus
}
#endif

#endif /* VIS_RECT_H */
