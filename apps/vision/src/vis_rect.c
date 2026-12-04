/**
 * @file vis_rect.c
 * @brief Rectification of the camera pair, prefilter and half-size pictures (see vis_rect.h).
 *
 * The table is built once at start from the two calibrations; after that a rectified pixel costs
 * one table entry and the weighted mean of four pixels. Every constant is in vis_params.h.
 */
#include <math.h>

#include "vis_rect.h"

/**
 * @brief Product of two matrices.
 *
 * @llr LLR-VIS-RCT-001 mat_mul shall set out to a b, or to the transpose of a times b when asked.
 * @trace HLR-VIS-010
 */
static void mat_mul(const vis_mat_t *a, const vis_mat_t *b, azos_bool transpose, vis_mat_t *out)
{
    azos_u8 i, j, k;
    for (i = 0; i < VIS_AXES; i++) {
        for (j = 0; j < VIS_AXES; j++) {
            azos_f32 s = 0.0f;
            for (k = 0; k < VIS_AXES; k++) {
                s += (transpose ? a->m[k][i] : a->m[i][k]) * b->m[k][j];
            }
            out->m[i][j] = s;
        }
    }
}

/**
 * @brief Rotation matrix of a rotation vector (Rodrigues).
 *
 * @llr LLR-VIS-RCT-002 rot_vector shall set out to the rotation by the angle |v| about v:
 *      cos I + (1 - cos) k k^T + sin [k]x with k = v / |v|, and to the identity when |v| is not
 *      above VIS_ROT_EPS.
 * @trace HLR-VIS-010
 */
static void rot_vector(const azos_f32 v[VIS_AXES], vis_mat_t *out)
{
    azos_f32 th = sqrtf((v[VIS_AX_X] * v[VIS_AX_X]) + (v[VIS_AX_Y] * v[VIS_AX_Y]) + (v[VIS_AX_Z] * v[VIS_AX_Z]));
    azos_u8 i, j;
    for (i = 0; i < VIS_AXES; i++) {
        for (j = 0; j < VIS_AXES; j++) {
            out->m[i][j] = (i == j) ? 1.0f : 0.0f;
        }
    }
    if (th > VIS_ROT_EPS) {
        azos_f32 s = sinf(th);
        azos_f32 c = cosf(th);
        azos_f32 k[VIS_AXES];
        for (i = 0; i < VIS_AXES; i++) {
            k[i] = v[i] / th;
        }
        for (i = 0; i < VIS_AXES; i++) {
            for (j = 0; j < VIS_AXES; j++) {
                out->m[i][j] = (c * out->m[i][j]) + ((1.0f - c) * k[i] * k[j]);
            }
        }
        out->m[VIS_AX_X][VIS_AX_Y] -= s * k[VIS_AX_Z];
        out->m[VIS_AX_X][VIS_AX_Z] += s * k[VIS_AX_Y];
        out->m[VIS_AX_Y][VIS_AX_X] += s * k[VIS_AX_Z];
        out->m[VIS_AX_Y][VIS_AX_Z] -= s * k[VIS_AX_X];
        out->m[VIS_AX_Z][VIS_AX_X] -= s * k[VIS_AX_Y];
        out->m[VIS_AX_Z][VIS_AX_Y] += s * k[VIS_AX_X];
    }
}

/**
 * @brief Nominal camera axes in body axes.
 *
 * @llr LLR-VIS-RCT-003 nominal shall set the columns of out to the nominal camera axes in body
 *      axes for an optical axis tilt below the body x axis: x = (0, 1, 0), y = (-sin tilt, 0,
 *      cos tilt), z = (cos tilt, 0, sin tilt).
 * @trace HLR-VIS-010
 */
static void nominal(azos_f32 tilt, vis_mat_t *out)
{
    azos_f32 s = sinf(tilt);
    azos_f32 c = cosf(tilt);
    out->m[VIS_AX_X][VIS_AX_X] = 0.0f;
    out->m[VIS_AX_Y][VIS_AX_X] = 1.0f;
    out->m[VIS_AX_Z][VIS_AX_X] = 0.0f;
    out->m[VIS_AX_X][VIS_AX_Y] = -s;
    out->m[VIS_AX_Y][VIS_AX_Y] = 0.0f;
    out->m[VIS_AX_Z][VIS_AX_Y] = c;
    out->m[VIS_AX_X][VIS_AX_Z] = c;
    out->m[VIS_AX_Y][VIS_AX_Z] = 0.0f;
    out->m[VIS_AX_Z][VIS_AX_Z] = s;
}

/**
 * @brief As-built axes of a sensor mounted as the cameras are (a camera or the obstacle lidar).
 *
 * @llr LLR-VIS-RCT-015 vis_sensor_axes shall set the columns of out to the as-built sensor axes in
 *      body axes: the nominal axes for the tilt (nominal) turned by the rotation vector rot
 *      (rot_vector), nominal times rotation.
 * @trace HLR-VIS-010, HLR-VIS-052
 */
void vis_sensor_axes(azos_f32 tilt, const azos_f32 rot[VIS_AXES], vis_mat_t *out)
{
    vis_mat_t nom, rv;
    nominal(tilt, &nom);
    rot_vector(rot, &rv);
    mat_mul(&nom, &rv, false, out);
}

/**
 * @brief Where a camera sees a point.
 *
 * @llr LLR-VIS-RCT-004 vis_lens_project shall give the picture place of the point p in the
 *      camera's as-built axes by the model of hal_vis_calib_t (pinhole with two radial and two
 *      tangential distortion terms), and shall return false, leaving the place alone, when the
 *      point is not in front of the camera.
 * @trace HLR-VIS-010
 */
azos_bool vis_lens_project(const hal_vis_calib_t *c, const azos_f32 p[VIS_AXES], azos_f32 *x, azos_f32 *y)
{
    azos_bool ok = p[VIS_AX_Z] > 0.0f;
    if (ok) {
        azos_f32 a = p[VIS_AX_X] / p[VIS_AX_Z];
        azos_f32 b = p[VIS_AX_Y] / p[VIS_AX_Z];
        azos_f32 r2 = (a * a) + (b * b);
        azos_f32 rad = 1.0f + (c->k1 * r2) + (c->k2 * r2 * r2);
        azos_f32 xd = (a * rad) + (VIS_TWO * c->p1 * a * b) + (c->p2 * (r2 + (VIS_TWO * a * a)));
        azos_f32 yd = (b * rad) + (c->p1 * (r2 + (VIS_TWO * b * b))) + (VIS_TWO * c->p2 * a * b);
        *x = (c->fx * xd) + c->cx;
        *y = (c->fy * yd) + c->cy;
    }
    return ok;
}

/**
 * @brief Table of one camera.
 *
 * @llr LLR-VIS-RCT-005 lut_build shall, for every rectified pixel (x, y), turn the ray
 *      ((x - VIS_CX) / VIS_F_PX, (y - VIS_CY) / VIS_F_PX, 1) into the camera's axes, project it
 *      (vis_lens_project) and store the index of the pixel at the whole part of that place with
 *      the two fractions in 1/VIS_LUT_ONE, or VIS_LUT_NONE when the place has no four pixels
 *      round it in the picture.
 * @trace HLR-VIS-010
 */
static void lut_build(vis_rect_t *r, azos_u8 e, const hal_vis_calib_t *c)
{
    const vis_mat_t *m = &r->eye[e];
    azos_u32 x, y;
    for (y = 0; y < VIS_H; y++) {
        for (x = 0; x < VIS_W; x++) {
            azos_f32 a = ((azos_f32)x - VIS_CX) / VIS_F_PX;
            azos_f32 b = ((azos_f32)y - VIS_CY) / VIS_F_PX;
            azos_f32 p[VIS_AXES];
            azos_f32 sx = 0.0f;
            azos_f32 sy = 0.0f;
            azos_u32 entry = VIS_LUT_NONE;
            azos_u8 i;
            for (i = 0; i < VIS_AXES; i++) {
                p[i] = (m->m[i][VIS_AX_X] * a) + (m->m[i][VIS_AX_Y] * b) + m->m[i][VIS_AX_Z];
            }
            if (vis_lens_project(c, p, &sx, &sy) && (sx >= 0.0f) && (sy >= 0.0f) && (sx < (azos_f32)(VIS_W - 1u)) &&
                (sy < (azos_f32)(VIS_H - 1u))) {
                azos_u32 px = (azos_u32)sx;
                azos_u32 py = (azos_u32)sy;
                azos_u32 wx = (azos_u32)((sx - (azos_f32)px) * (azos_f32)VIS_LUT_ONE);
                azos_u32 wy = (azos_u32)((sy - (azos_f32)py) * (azos_f32)VIS_LUT_ONE);
                entry = (((py * VIS_W) + px) << VIS_LUT_POS_SHIFT) | (wx << VIS_LUT_FRAC_BITS) | wy;
            }
            r->lut[e][(y * VIS_W) + x] = entry;
        }
    }
}

/**
 * @brief Whether a row or a column of the rectified pictures is complete.
 *
 * @llr LLR-VIS-RCT-006 line_ok shall return true when no pixel of the row y from xa to xb
 *      (vertical false) or of the column xa from y to xb (vertical true) is VIS_LUT_NONE in
 *      either camera's table.
 * @trace HLR-VIS-010
 */
static azos_bool line_ok(const vis_rect_t *r, azos_bool vertical, azos_u32 xa, azos_u32 xb, azos_u32 y)
{
    azos_bool ok = true;
    azos_u32 k;
    for (k = vertical ? y : xa; k <= xb; k++) {
        azos_u32 i = vertical ? ((k * VIS_W) + xa) : ((y * VIS_W) + k);
        if ((r->lut[HAL_VIS_LEFT][i] == VIS_LUT_NONE) || (r->lut[HAL_VIS_RIGHT][i] == VIS_LUT_NONE)) {
            ok = false;
        }
    }
    return ok;
}

/**
 * @brief Rectangle inside which both rectified pictures are complete.
 *
 * @llr LLR-VIS-RCT-007 valid_rect shall start from the whole picture and move each side inward
 *      by one pixel while that side holds a pixel without a source in either camera, until no
 *      side moves or VIS_W + VIS_H rounds are done.
 * @trace HLR-VIS-010
 */
static void valid_rect(vis_rect_t *r)
{
    azos_u32 x0 = 0u;
    azos_u32 x1 = VIS_W - 1u;
    azos_u32 y0 = 0u;
    azos_u32 y1 = VIS_H - 1u;
    azos_u32 n;
    azos_bool moved = true;
    for (n = 0; moved && (n < (VIS_W + VIS_H)); n++) {
        moved = false;
        if ((x0 < x1) && !line_ok(r, true, x0, y1, y0)) {
            x0++;
            moved = true;
        }
        if ((x0 < x1) && !line_ok(r, true, x1, y1, y0)) {
            x1--;
            moved = true;
        }
        if ((y0 < y1) && !line_ok(r, false, x0, x1, y0)) {
            y0++;
            moved = true;
        }
        if ((y0 < y1) && !line_ok(r, false, x0, x1, y1)) {
            y1--;
            moved = true;
        }
    }
    r->x0 = (azos_u16)x0;
    r->x1 = (azos_u16)x1;
    r->y0 = (azos_u16)y0;
    r->y1 = (azos_u16)y1;
}

/**
 * @brief Build the rectification data from the two calibrations.
 *
 * @llr LLR-VIS-RCT-008 vis_rect_build shall refuse (return false, ok false) calibrations whose
 *      picture size is not VIS_W x VIS_H, whose focal lengths are not above 0 or whose optical
 *      centres are closer than VIS_BASE_MIN. Otherwise it shall take the rectified x axis from
 *      the left to the right optical centre, the z axis as the left camera's nominal optical axis
 *      made square to x, y = z cross x; set eye[] to the rotation from these axes to each
 *      camera's as-built axes (nominal axes turned by its rotation vector); build both tables
 *      and the complete rectangle; and accept when that rectangle is at least VIS_RECT_MIN wide
 *      and high.
 * @trace HLR-VIS-010
 */
azos_bool vis_rect_build(vis_rect_t *r, const hal_vis_calib_t calib[HAL_VIS_EYES])
{
    vis_mat_t nom, rv, cam[HAL_VIS_EYES];
    azos_f32 b[VIS_AXES];
    azos_f32 zr[VIS_AXES];
    azos_f32 base = 0.0f;
    azos_f32 dotp = 0.0f;
    azos_f32 len = 0.0f;
    azos_bool ok = true;
    azos_u8 e, i;
    r->ok = false;
    for (e = 0; e < HAL_VIS_EYES; e++) {
        if (((azos_u32)calib[e].width != VIS_W) || ((azos_u32)calib[e].height != VIS_H) || !(calib[e].fx > 0.0f) ||
            !(calib[e].fy > 0.0f)) {
            ok = false;
        }
    }
    nominal(calib[HAL_VIS_LEFT].tilt, &nom);
    for (i = 0; i < VIS_AXES; i++) {
        b[i] = calib[HAL_VIS_RIGHT].pos[i] - calib[HAL_VIS_LEFT].pos[i];
        base += b[i] * b[i];
        r->pos[i] = calib[HAL_VIS_LEFT].pos[i];
    }
    base = sqrtf(base);
    ok = ok && (base >= VIS_BASE_MIN);
    if (ok) {
        for (i = 0; i < VIS_AXES; i++) {
            b[i] /= base;
            dotp += nom.m[i][VIS_AX_Z] * b[i];
        }
        for (i = 0; i < VIS_AXES; i++) {
            zr[i] = nom.m[i][VIS_AX_Z] - (dotp * b[i]);
            len += zr[i] * zr[i];
        }
        len = sqrtf(len);
        ok = len > VIS_ROT_EPS;
    }
    if (ok) {
        for (i = 0; i < VIS_AXES; i++) {
            r->axes.m[i][VIS_AX_X] = b[i];
            r->axes.m[i][VIS_AX_Z] = zr[i] / len;
        }
        r->axes.m[VIS_AX_X][VIS_AX_Y] = (r->axes.m[VIS_AX_Y][VIS_AX_Z] * b[VIS_AX_Z]) - (r->axes.m[VIS_AX_Z][VIS_AX_Z] * b[VIS_AX_Y]);
        r->axes.m[VIS_AX_Y][VIS_AX_Y] = (r->axes.m[VIS_AX_Z][VIS_AX_Z] * b[VIS_AX_X]) - (r->axes.m[VIS_AX_X][VIS_AX_Z] * b[VIS_AX_Z]);
        r->axes.m[VIS_AX_Z][VIS_AX_Y] = (r->axes.m[VIS_AX_X][VIS_AX_Z] * b[VIS_AX_Y]) - (r->axes.m[VIS_AX_Y][VIS_AX_Z] * b[VIS_AX_X]);
        r->base = base;
        for (e = 0; e < HAL_VIS_EYES; e++) {
            rot_vector(calib[e].rot, &rv);
            mat_mul(&nom, &rv, false, &cam[e]);
            mat_mul(&cam[e], &r->axes, true, &r->eye[e]);
            lut_build(r, e, &calib[e]);
        }
        valid_rect(r);
        ok = (((azos_u32)r->x1 - (azos_u32)r->x0) >= VIS_RECT_MIN) && (((azos_u32)r->y1 - (azos_u32)r->y0) >= VIS_RECT_MIN);
    }
    r->ok = ok;
    return ok;
}

/**
 * @brief Rectify rows of one camera's picture.
 *
 * @llr LLR-VIS-RCT-009 vis_rect_rows shall write the rows y to y + n - 1 (those inside the
 *      picture) of the rectified picture of camera eye: each pixel the mean of the four source
 *      pixels of its table entry weighted by the two fractions, rounded to the nearest, or
 *      VIS_GREY when the entry is VIS_LUT_NONE.
 * @trace HLR-VIS-010
 */
void vis_rect_rows(const vis_rect_t *r, azos_u8 eye, const azos_u8 *src, azos_u16 y, azos_u16 n, azos_u8 *dst)
{
    azos_u32 i = (azos_u32)y * VIS_W;
    azos_u32 end = i + ((azos_u32)n * VIS_W);
    const azos_u32 *lut = r->lut[eye];
    if (end > VIS_PIX) {
        end = VIS_PIX;
    }
    for (; i < end; i++) {
        azos_u32 e = lut[i];
        azos_u32 v = VIS_GREY;
        if (e != VIS_LUT_NONE) {
            const azos_u8 *p = &src[e >> VIS_LUT_POS_SHIFT];
            azos_u32 wx = (e >> VIS_LUT_FRAC_BITS) & VIS_LUT_MASK;
            azos_u32 wy = e & VIS_LUT_MASK;
            azos_u32 top = ((azos_u32)p[0] * (VIS_LUT_ONE - wx)) + ((azos_u32)p[1] * wx);
            azos_u32 bot = ((azos_u32)p[VIS_W] * (VIS_LUT_ONE - wx)) + ((azos_u32)p[VIS_W + 1u] * wx);
            v = ((top * (VIS_LUT_ONE - wy)) + (bot * wy) + VIS_LUT_ROUND) >> VIS_LUT_POS_SHIFT;
        }
        dst[i] = (azos_u8)v;
    }
}

/**
 * @brief Prefilter rows of a picture: the horizontal gradient, limited.
 *
 * @llr LLR-VIS-RCT-010 vis_pre_rows shall write the rows y to y + n - 1 (those inside the
 *      picture of w x h pixels) of the prefiltered picture: for each pixel not in the first or
 *      last column the horizontal Sobel gradient (the column to the right minus the column to the
 *      left, each summed over the row above, twice the row and the row below; the first and last
 *      rows repeat themselves) limited to +-VIS_PRE_CAP, plus VIS_PRE_CAP; the first and last
 *      columns VIS_PRE_CAP.
 * @trace HLR-VIS-020
 */
void vis_pre_rows(const azos_u8 *src, azos_u16 w, azos_u16 h, azos_u16 y, azos_u16 n, azos_u8 *dst)
{
    azos_u32 yy;
    azos_u32 end = (azos_u32)y + (azos_u32)n;
    if (end > (azos_u32)h) {
        end = h;
    }
    for (yy = y; yy < end; yy++) {
        const azos_u8 *m = &src[yy * (azos_u32)w];
        const azos_u8 *a = (yy > 0u) ? (m - w) : m;
        const azos_u8 *b = ((yy + 1u) < (azos_u32)h) ? (m + w) : m;
        azos_u8 *o = &dst[yy * (azos_u32)w];
        azos_u32 x;
        o[0] = (azos_u8)VIS_PRE_CAP;
        o[w - 1u] = (azos_u8)VIS_PRE_CAP;
        for (x = 1u; (x + 1u) < (azos_u32)w; x++) {
            azos_s32 g = ((azos_s32)a[x + 1u] + (VIS_SOBEL_MID * (azos_s32)m[x + 1u]) + (azos_s32)b[x + 1u]) -
                         ((azos_s32)a[x - 1u] + (VIS_SOBEL_MID * (azos_s32)m[x - 1u]) + (azos_s32)b[x - 1u]);
            g = (g > VIS_PRE_CAP) ? VIS_PRE_CAP : g;
            g = (g < -VIS_PRE_CAP) ? -VIS_PRE_CAP : g;
            o[x] = (azos_u8)(g + VIS_PRE_CAP);
        }
    }
}

/**
 * @brief Rows of the edge-direction picture: where the vertical gradient outweighs the horizontal.
 *
 * @llr LLR-VIS-RCT-014 vis_hz_rows shall write the rows y to y + n - 1 (those inside the picture
 *      of w x h pixels) of the edge-direction picture: for each pixel not on the picture's border
 *      the absolute vertical Sobel gradient (the row below minus the row above, each summed over
 *      the column to the left, twice the column and the column to the right) less VIS_HZ_K times
 *      the absolute horizontal Sobel gradient, limited to +-VIS_PRE_CAP, plus VIS_PRE_CAP; the
 *      border pixels VIS_PRE_CAP.
 * @trace HLR-VIS-020
 */
void vis_hz_rows(const azos_u8 *src, azos_u16 w, azos_u16 h, azos_u16 y, azos_u16 n, azos_u8 *dst)
{
    azos_u32 yy;
    azos_u32 end = (azos_u32)y + (azos_u32)n;
    if (end > (azos_u32)h) {
        end = h;
    }
    for (yy = y; yy < end; yy++) {
        azos_u8 *o = &dst[yy * (azos_u32)w];
        azos_u32 x;
        if ((yy == 0u) || ((yy + 1u) >= (azos_u32)h)) {
            for (x = 0u; x < (azos_u32)w; x++) {
                o[x] = (azos_u8)VIS_PRE_CAP;
            }
        } else {
            const azos_u8 *m = &src[yy * (azos_u32)w];
            const azos_u8 *a = m - w;
            const azos_u8 *b = m + w;
            o[0] = (azos_u8)VIS_PRE_CAP;
            o[w - 1u] = (azos_u8)VIS_PRE_CAP;
            for (x = 1u; (x + 1u) < (azos_u32)w; x++) {
                azos_s32 gx = ((azos_s32)a[x + 1u] + (VIS_SOBEL_MID * (azos_s32)m[x + 1u]) + (azos_s32)b[x + 1u]) -
                              ((azos_s32)a[x - 1u] + (VIS_SOBEL_MID * (azos_s32)m[x - 1u]) + (azos_s32)b[x - 1u]);
                azos_s32 gy = ((azos_s32)b[x - 1u] + (VIS_SOBEL_MID * (azos_s32)b[x]) + (azos_s32)b[x + 1u]) -
                              ((azos_s32)a[x - 1u] + (VIS_SOBEL_MID * (azos_s32)a[x]) + (azos_s32)a[x + 1u]);
                azos_s32 v;
                gx = (gx < 0) ? -gx : gx;
                gy = (gy < 0) ? -gy : gy;
                v = gy - (VIS_HZ_K * gx);
                v = (v > VIS_PRE_CAP) ? VIS_PRE_CAP : v;
                v = (v < -VIS_PRE_CAP) ? -VIS_PRE_CAP : v;
                o[x] = (azos_u8)(v + VIS_PRE_CAP);
            }
        }
    }
}

/**
 * @brief Rows of a picture of half the size.
 *
 * @llr LLR-VIS-RCT-011 vis_half_rows shall write the rows y to y + n - 1 (those inside it) of
 *      the picture of w / 2 x h / 2 pixels made from a picture of w x h pixels: each pixel the
 *      mean, rounded to the nearest, of the four pixels that it covers.
 * @trace HLR-VIS-020
 */
void vis_half_rows(const azos_u8 *src, azos_u16 w, azos_u16 h, azos_u16 y, azos_u16 n, azos_u8 *dst)
{
    azos_u32 hw = (azos_u32)w / VIS_HALF_STEP;
    azos_u32 yy;
    azos_u32 end = (azos_u32)y + (azos_u32)n;
    if (end > ((azos_u32)h / VIS_HALF_STEP)) {
        end = (azos_u32)h / VIS_HALF_STEP;
    }
    for (yy = y; yy < end; yy++) {
        const azos_u8 *a = &src[yy * VIS_HALF_STEP * (azos_u32)w];
        const azos_u8 *b = a + w;
        azos_u8 *o = &dst[yy * hw];
        azos_u32 x;
        for (x = 0u; x < hw; x++) {
            azos_u32 k = x * VIS_HALF_STEP;
            o[x] = (azos_u8)(((azos_u32)a[k] + (azos_u32)a[k + 1u] + (azos_u32)b[k] + (azos_u32)b[k + 1u] + VIS_HALF_TAPS_ROUND) >>
                             VIS_HALF_SHIFT);
        }
    }
}
