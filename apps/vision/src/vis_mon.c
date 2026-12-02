/**
 * @file vis_mon.c
 * @brief Checks of the pictures themselves: frozen, flat and out of alignment (see vis_mon.h).
 *        Every constant is in vis_params.h.
 */
#include "vis_mon.h"

/**
 * @brief Forget the measures of a picture.
 *
 * @llr LLR-VIS-MON-001 vis_pic_clear shall set the sum, the sum of squares, the count and the
 *      signature to 0.
 * @trace HLR-VIS-011
 */
void vis_pic_clear(vis_pic_t *s)
{
    s->sum = 0u;
    s->sq = 0u;
    s->n = 0u;
    s->sig = 0u;
}

/**
 * @brief Measure rows of a picture as it came.
 *
 * @llr LLR-VIS-MON-002 vis_pic_rows shall, for every VIS_SAMPLE_STEP-th pixel of the rows y to
 *      y + n - 1 of a camera's picture (those inside it), counted from the first pixel of row y,
 *      add the pixel to the sum and its square to the sum of squares, count it, and set the
 *      signature to the signature times VIS_SIG_MUL plus the pixel, modulo 2^32.
 * @trace HLR-VIS-011
 */
void vis_pic_rows(vis_pic_t *s, const azos_u8 *src, azos_u32 y, azos_u32 n)
{
    azos_u32 i = y * VIS_W;
    azos_u32 end = (y + n) * VIS_W;
    end = (end > VIS_PIX) ? VIS_PIX : end;
    for (; i < end; i += VIS_SAMPLE_STEP) {
        azos_u32 v = src[i];
        s->sum += v;
        s->sq += v * v;
        s->n++;
        s->sig = (s->sig * VIS_SIG_MUL) + v;
    }
}

/**
 * @brief Check one camera's picture.
 *
 * @llr LLR-VIS-MON-003 vis_pic_check shall return VIS_CAM_FROZEN when there is a previous
 *      picture of the camera and its signature equals that one's, and VIS_CAM_FLAT when no pixel
 *      was sampled or the spread of the sampled grey levels (the square root of the mean square
 *      less the square of the mean) is below VIS_FLAT_DN; both bits when both apply, 0 when
 *      neither does.
 * @trace HLR-VIS-011
 */
azos_u8 vis_pic_check(const vis_pic_t *s, azos_bool have_prev, azos_u32 prev_sig)
{
    azos_u8 flags = 0u;
    if (have_prev && (s->sig == prev_sig)) {
        flags = (azos_u8)VIS_CAM_FROZEN;
    }
    if (s->n == 0u) {
        flags = (azos_u8)(flags | (azos_u8)VIS_CAM_FLAT);
    } else {
        azos_f32 mean = (azos_f32)s->sum / (azos_f32)s->n;
        azos_f32 var = ((azos_f32)s->sq / (azos_f32)s->n) - (mean * mean);
        if (var < (VIS_FLAT_DN * VIS_FLAT_DN)) {
            flags = (azos_u8)(flags | (azos_u8)VIS_CAM_FLAT);
        }
    }
    return flags;
}

/**
 * @brief Start the alignment check of a picture pair.
 *
 * @llr LLR-VIS-MON-004 vis_align_clear shall set the counts of tested and offset patches and
 *      the row offset of every patch to 0.
 * @trace HLR-VIS-012
 */
void vis_align_clear(vis_align_t *a)
{
    azos_u32 k;
    a->tested = 0u;
    a->off = 0u;
    for (k = 0; k < VIS_AL_PATCHES; k++) {
        a->dy[k] = 0;
    }
}

/**
 * @brief Sum of absolute differences of two square patches.
 *
 * @llr LLR-VIS-MON-005 patch_sad shall return the sum over the (2 VIS_AL_R + 1)^2 pixels of the
 *      left picture round (xl, yl) of the absolute difference to the pixel of the right picture
 *      at the same offset round (xr, yr).
 * @trace HLR-VIS-012
 */
static azos_u32 patch_sad(const azos_u8 *left, const azos_u8 *right, azos_u32 xl, azos_u32 yl, azos_u32 xr, azos_u32 yr)
{
    azos_u32 s = 0u;
    azos_u32 a, b;
    for (a = 0u; a <= (VIS_AL_R + VIS_AL_R); a++) {
        const azos_u8 *pl = &left[((yl + a - VIS_AL_R) * VIS_W) + xl - VIS_AL_R];
        const azos_u8 *pr = &right[((yr + a - VIS_AL_R) * VIS_W) + xr - VIS_AL_R];
        for (b = 0u; b <= (VIS_AL_R + VIS_AL_R); b++) {
            azos_s32 d = (azos_s32)pl[b] - (azos_s32)pr[b];
            s += (azos_u32)((d < 0) ? -d : d);
        }
    }
    return s;
}

/**
 * @brief Check one patch of a rectified picture pair.
 *
 * @llr LLR-VIS-MON-006 vis_align_patch shall, for the patch k (below VIS_AL_PATCHES) centred at
 *      column VIS_AL_X0 + (k modulo VIS_AL_NX) VIS_AL_XSTEP and row VIS_AL_Y0 + (k / VIS_AL_NX)
 *      VIS_AL_YSTEP of the left picture, sum the absolute differences of the pixels next to each
 *      other along the rows and down the columns inside the patch. When both sums are at least
 *      VIS_AL_TEX_MIN it shall count the patch tested, find the smallest patch_sad over the right
 *      picture's patches shifted left by 0 to VIS_AL_DX columns and up or down by up to VIS_AL_DY
 *      rows (the first found on a tie, rows from the top) and the smallest at the same row, keep
 *      the row offset of the best, and count the patch offset when that offset is more than
 *      VIS_AL_TOL rows and VIS_AL_GAIN_DEN times the best is below VIS_AL_GAIN_NUM times the
 *      smallest at the same row.
 * @trace HLR-VIS-012
 */
void vis_align_patch(vis_align_t *a, const azos_u8 *left, const azos_u8 *right, azos_u32 k)
{
    if (k < VIS_AL_PATCHES) {
        azos_u32 cx = VIS_AL_X0 + ((k % VIS_AL_NX) * VIS_AL_XSTEP);
        azos_u32 cy = VIS_AL_Y0 + ((k / VIS_AL_NX) * VIS_AL_YSTEP);
        azos_u32 th = 0u;
        azos_u32 tv = 0u;
        azos_u32 r, c;
        for (r = cy - VIS_AL_R; r <= (cy + VIS_AL_R); r++) {
            for (c = cx - VIS_AL_R; c <= (cx + VIS_AL_R); c++) {
                azos_s32 dh = (azos_s32)left[(r * VIS_W) + c + 1u] - (azos_s32)left[(r * VIS_W) + c];
                azos_s32 dv = (azos_s32)left[((r + 1u) * VIS_W) + c] - (azos_s32)left[(r * VIS_W) + c];
                th += (azos_u32)((dh < 0) ? -dh : dh);
                tv += (azos_u32)((dv < 0) ? -dv : dv);
            }
        }
        if ((th >= VIS_AL_TEX_MIN) && (tv >= VIS_AL_TEX_MIN)) {
            azos_u32 best = AZOS_U32_MAX;
            azos_u32 same = AZOS_U32_MAX;
            azos_s32 bdy = 0;
            azos_s32 dy;
            azos_u32 dx;
            for (dy = -(azos_s32)VIS_AL_DY; dy <= (azos_s32)VIS_AL_DY; dy++) {
                for (dx = 0u; dx <= VIS_AL_DX; dx++) {
                    azos_u32 s = patch_sad(left, right, cx, cy, cx - dx, (azos_u32)((azos_s32)cy + dy));
                    if (s < best) {
                        best = s;
                        bdy = dy;
                    }
                    if ((dy == 0) && (s < same)) {
                        same = s;
                    }
                }
            }
            a->tested++;
            a->dy[k] = (azos_s8)bdy;
            if (((bdy > (azos_s32)VIS_AL_TOL) || (bdy < -(azos_s32)VIS_AL_TOL)) && ((best * VIS_AL_GAIN_DEN) < (same * VIS_AL_GAIN_NUM))) {
                a->off++;
            }
        }
    }
}

/**
 * @brief Whether a picture pair is out of alignment.
 *
 * @llr LLR-VIS-MON-007 vis_align_bad shall return true when at least VIS_AL_MIN_TESTED patches
 *      were tested and more than half of them are offset.
 * @trace HLR-VIS-012
 */
azos_bool vis_align_bad(const vis_align_t *a)
{
    return (a->tested >= VIS_AL_MIN_TESTED) && (((azos_u32)a->off + (azos_u32)a->off) > (azos_u32)a->tested);
}
