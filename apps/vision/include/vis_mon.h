/**
 * @file vis_mon.h
 * @brief Checks of the pictures themselves: a camera that sends the same picture again (frozen),
 *        a picture without contrast (a blinded or fouled lens, or too little light), and a camera
 *        pair that no longer fits its calibration (the rows of the two rectified pictures do not
 *        show the same things: a camera knocked out of alignment).
 *
 * The first two use the measures of the pictures as they came (vis_pic_t: every
 * VIS_SAMPLE_STEP-th pixel). The alignment check searches, for a few textured patches of the
 * left rectified picture, the place in the right one that matches best, up and down as well as
 * sideways: in a pair that fits its calibration the best place is in the same row. Design:
 * docs/design/vision.md section 8.
 */
#ifndef VIS_MON_H
#define VIS_MON_H

#include "azos/azos_types.h"
#include "vis_params.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Bits of a camera's picture check (vis_pipe_t::cam). */
enum {
    VIS_CAM_FROZEN = 1u,                /**< Same signature as the camera's last picture. */
    VIS_CAM_FLAT = VIS_CAM_FROZEN << 1u /**< Spread of the grey levels below VIS_FLAT_DN. */
};

/** What was measured on one camera's picture as it came. */
typedef struct {
    azos_u32 sum;   /**< Sum of the sampled pixels. */
    azos_u32 sq;    /**< Sum of their squares. */
    azos_u32 n;     /**< Sampled pixels. */
    azos_u32 sig;   /**< Signature of the sampled pixels: two pictures with the same signature are taken as the same picture. */
} vis_pic_t;

/** Result of the alignment check of one picture pair. */
typedef struct {
    azos_u8 tested; /**< Patches with enough texture across and along the rows. */
    azos_u8 off;    /**< Of them, those that match clearly better in another row. */
    azos_s8 dy[VIS_AL_PATCHES]; /**< Per patch: row offset of the best match (0 when not tested). */
} vis_align_t;

void vis_pic_clear(vis_pic_t *s);
void vis_pic_rows(vis_pic_t *s, const azos_u8 *src, azos_u32 y, azos_u32 n);
azos_u8 vis_pic_check(const vis_pic_t *s, azos_bool have_prev, azos_u32 prev_sig);
void vis_align_clear(vis_align_t *a);
void vis_align_patch(vis_align_t *a, const azos_u8 *left, const azos_u8 *right, azos_u32 k);
azos_bool vis_align_bad(const vis_align_t *a);

#ifdef __cplusplus
}
#endif

#endif /* VIS_MON_H */
