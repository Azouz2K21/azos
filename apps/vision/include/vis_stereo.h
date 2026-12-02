/**
 * @file vis_stereo.h
 * @brief Stereo matcher: for each pixel of the left prefiltered picture, the shift (disparity)
 *        at which a window round it best matches the right picture of the same row, and the
 *        tests that say whether that match can be believed.
 *
 * Block matching on the sum of absolute differences, one row at a time with running sums, so
 * that the work of a row is fixed: (window + 1) x width x disparities additions, whatever the
 * pictures show. The same matcher runs on the full-size pictures (far objects) and on the
 * half-size ones (near objects). Design and reasons: docs/design/vision.md section 4.
 */
#ifndef VIS_STEREO_H
#define VIS_STEREO_H

#include "azos/azos_types.h"
#include "vis_params.h"

#ifdef __cplusplus
extern "C" {
#endif

/** What became of the pixels of the rows matched since vis_match_begin. */
typedef struct {
    azos_u32 tried;    /**< Pixels inside the matching rectangle. */
    azos_u32 valid;    /**< Pixels given a disparity. */
    azos_u32 flat;     /**< Refused: not enough texture in the window. */
    azos_u32 edge;     /**< Refused: near-horizontal edges outweigh the rest of the window. */
    azos_u32 noisy;    /**< Refused: the best match is not good enough for its texture. */
    azos_u32 twofold;  /**< Refused: another disparity matches nearly as well. */
    azos_u32 onesided; /**< Refused: the right picture's own best match is elsewhere. */
    azos_u32 limit;    /**< Refused: the best match is at the end of the search range. */
} vis_match_stats_t;

/** State of the matcher for one pair of pictures. */
typedef struct {
    azos_u16 w, h;                     /**< Picture size, px. */
    azos_u16 x0, x1, y0, y1;           /**< Rectangle (inclusive) inside which both pictures are complete. */
    azos_u16 nd;                       /**< Disparities searched: 0 to nd - 1. */
    azos_u16 y;                        /**< Next row to match. */
    azos_s16 col[VIS_ND_MAX][VIS_W];   /**< Per disparity and column: |left - right| summed over the window's rows. */
    azos_s16 cost[VIS_ND_MAX][VIS_W];  /**< Per disparity and column: the same summed over the window. */
    azos_s16 tcol[VIS_W];              /**< Per column: texture of the left picture summed over the window's rows. */
    azos_s16 tex[VIS_W];               /**< Per column: the same summed over the window. */
    azos_s16 zcol[VIS_W];              /**< Per column: edge-direction picture less VIS_PRE_CAP summed over the window's rows. */
    azos_s16 zs[VIS_W];                /**< Per column: the same summed over the window. */
    azos_s16 best[VIS_W];              /**< Smallest cost of the left pixel. */
    azos_s16 bd[VIS_W];                /**< Disparity of best. */
    vis_match_stats_t stats;           /**< Counts since vis_match_begin. */
} vis_match_t;

void vis_match_begin(vis_match_t *m, azos_u16 w, azos_u16 h, azos_u16 x0, azos_u16 x1, azos_u16 y0, azos_u16 y1, azos_u16 nd);
azos_bool vis_match_row(vis_match_t *m, const azos_u8 *l, const azos_u8 *r, const azos_u8 *z, azos_s16 *out);

#ifdef __cplusplus
}
#endif

#endif /* VIS_STEREO_H */
