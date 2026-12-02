/**
 * @file vis_ground.c
 * @brief Level placement of the matched pixels, ground removal and the table of level columns
 *        and disparities (see vis_ground.h). Every constant is in vis_params.h.
 */
#include <math.h>

#include "vis_ground.h"

/** Disparity bins: three stretches, each with its own bin width (a power of two of 1/VIS_SUB px). */
static const azos_s32 seg_start[VIS_BIN_SEGS] = VIS_BIN_START;
static const azos_u32 seg_shift[VIS_BIN_SEGS] = VIS_BIN_SHIFT;
static const azos_s32 seg_first[VIS_BIN_SEGS] = VIS_BIN_FIRST;
static const azos_f32 seg_sigma[VIS_BIN_SEGS] = VIS_BIN_SIGMA;

/**
 * @brief Set the view of one exposure.
 *
 * @llr LLR-VIS-GND-001 vis_view_set shall, from the roll phi, the pitch theta and the height of
 *      the aircraft reference point above the ground: set fwd, right and down to the rows of
 *      (level from body) times (body from rectified camera), the level from body rotation being
 *      that of roll and pitch only; set cam_fwd and cam_right to the left optical centre in
 *      level axes and cam_h to the height less its level down component; set fb to VIS_F_PX
 *      times the baseline and ax[x] to (x - VIS_CX) / VIS_F_PX.
 * @trace HLR-VIS-021
 */
void vis_view_set(vis_view_t *v, const vis_rect_t *r, azos_f32 phi, azos_f32 theta, azos_f32 ref_height)
{
    azos_f32 sf = sinf(phi);
    azos_f32 cf = cosf(phi);
    azos_f32 st = sinf(theta);
    azos_f32 ct = cosf(theta);
    azos_f32 lf[VIS_AXES];
    azos_f32 lr[VIS_AXES];
    azos_f32 ld[VIS_AXES];
    azos_f32 cam_down = 0.0f;
    azos_u32 i, j;
    lf[VIS_AX_X] = ct;
    lf[VIS_AX_Y] = sf * st;
    lf[VIS_AX_Z] = cf * st;
    lr[VIS_AX_X] = 0.0f;
    lr[VIS_AX_Y] = cf;
    lr[VIS_AX_Z] = -sf;
    ld[VIS_AX_X] = -st;
    ld[VIS_AX_Y] = sf * ct;
    ld[VIS_AX_Z] = cf * ct;
    v->cam_fwd = 0.0f;
    v->cam_right = 0.0f;
    for (j = 0; j < VIS_AXES; j++) {
        v->fwd[j] = 0.0f;
        v->right[j] = 0.0f;
        v->down[j] = 0.0f;
        for (i = 0; i < VIS_AXES; i++) {
            v->fwd[j] += lf[i] * r->axes.m[i][j];
            v->right[j] += lr[i] * r->axes.m[i][j];
            v->down[j] += ld[i] * r->axes.m[i][j];
        }
        v->cam_fwd += lf[j] * r->pos[j];
        v->cam_right += lr[j] * r->pos[j];
        cam_down += ld[j] * r->pos[j];
    }
    v->cam_h = ref_height - cam_down;
    v->fb = VIS_F_PX * r->base;
    for (i = 0; i < VIS_W; i++) {
        v->ax[i] = ((azos_f32)i - VIS_CX) / VIS_F_PX;
    }
}

/**
 * @brief Empty the table and the counts.
 *
 * @llr LLR-VIS-GND-002 vis_cells_clear shall set every count, sum and histogram bin to 0, every
 *      seen and high mark to false, every border slope to -VIS_BIG, every top slope to the
 *      largest and every bottom slope to the smallest slope code, and every first row to
 *      VIS_ROW_NONE.
 * @trace HLR-VIS-022
 */
void vis_cells_clear(vis_cells_t *c)
{
    azos_u32 b, u;
    for (b = 0; b < VIS_BINS; b++) {
        for (u = 0; u < VIS_UW; u++) {
            c->n[b][u] = 0u;
            c->frac[b][u] = 0u;
            c->top[b][u] = (azos_s16)AZOS_S16_MAX;
            c->bot[b][u] = (azos_s16)AZOS_S16_MIN;
            c->row[b][u] = (azos_u16)VIS_ROW_NONE;
        }
    }
    for (u = 0; u < VIS_UW; u++) {
        c->seen[u] = 0u;
        c->high[u] = 0u;
        c->edge[u] = -VIS_BIG;
    }
    for (b = 0; b < VIS_RES_BINS; b++) {
        c->resid[b] = 0u;
    }
    c->valid = 0u;
    c->ground = 0u;
    c->above = 0u;
    c->below = 0u;
    c->out = 0u;
}

/**
 * @brief Bin of a level disparity.
 *
 * @llr LLR-VIS-GND-003 bin_of shall return the bin of the level disparity d16 (1/VIS_SUB px): in
 *      the last stretch whose start is not above it, the stretch's first bin plus the disparity
 *      above the start shifted right by the stretch's shift, limited to the last bin; and shall
 *      give that stretch and the disparity at which the bin starts.
 * @trace HLR-VIS-022
 */
static azos_u32 bin_of(azos_s32 d16, azos_u32 *seg, azos_s32 *start)
{
    azos_u32 s = VIS_BIN_SEGS - 1u;
    azos_s32 b;
    while ((s > 0u) && (d16 < seg_start[s])) {
        s--;
    }
    b = seg_first[s] + ((d16 - seg_start[s]) >> seg_shift[s]);
    b = (b < 0) ? 0 : b;
    b = (b >= (azos_s32)VIS_BINS) ? ((azos_s32)VIS_BINS - 1) : b;
    *seg = s;
    *start = seg_start[s] + (azos_s32)((azos_u32)(b - seg_first[s]) << seg_shift[s]);
    return (azos_u32)b;
}

/**
 * @brief Level disparity at which a bin starts.
 *
 * @llr LLR-VIS-GND-007 bin_start shall return the smallest level disparity (1/VIS_SUB px) of the
 *      bin b: the start of the last stretch whose first bin is not above b, plus the bins above
 *      that first bin shifted left by the stretch's shift.
 * @trace HLR-VIS-022
 */
static azos_s32 bin_start(azos_u32 b)
{
    azos_u32 s = VIS_BIN_SEGS - 1u;
    while ((s > 0u) && ((azos_s32)b < seg_first[s])) {
        s--;
    }
    return seg_start[s] + (azos_s32)((b - (azos_u32)seg_first[s]) << seg_shift[s]);
}

/**
 * @brief Count one pixel above the ground in the table.
 *
 * @llr LLR-VIS-GND-004 cell_add shall add the pixel to the cell of its level column and of the
 *      bin of its level disparity: the count (not above VIS_CELL_COUNT_MAX), the disparity above
 *      the start of the bin, the top and bottom slopes with its slope in 1/VIS_SLOPE_ONE limited
 *      to the range of the code, and the first row with its picture row.
 * @trace HLR-VIS-022
 */
static void cell_add(vis_cells_t *c, azos_u32 u, azos_s32 d16, azos_f32 slope, azos_u16 y)
{
    azos_u32 seg = 0u;
    azos_s32 start = 0;
    azos_u32 b = bin_of(d16, &seg, &start);
    azos_f32 sc = slope * VIS_SLOPE_ONE;
    azos_s16 code;
    sc = (sc > (azos_f32)AZOS_S16_MAX) ? (azos_f32)AZOS_S16_MAX : sc;
    sc = (sc < (azos_f32)AZOS_S16_MIN) ? (azos_f32)AZOS_S16_MIN : sc;
    code = (azos_s16)sc;
    if (c->n[b][u] < (azos_u16)VIS_CELL_COUNT_MAX) {
        c->n[b][u]++;
        c->frac[b][u] = (azos_u16)(c->frac[b][u] + (azos_u16)(d16 - start));
    }
    c->top[b][u] = (code < c->top[b][u]) ? code : c->top[b][u];
    c->bot[b][u] = (code > c->bot[b][u]) ? code : c->bot[b][u];
    c->row[b][u] = (y < c->row[b][u]) ? y : c->row[b][u];
}

/**
 * @brief Place the matched pixels of one row.
 *
 * @llr LLR-VIS-GND-005 vis_cells_row shall, for every pixel of the row y with a disparity d
 *      above 0 whose ray has a level forward part above VIS_CF_MIN: count it valid; mark its
 *      level column (VIS_UC + VIS_F_PX right / forward of the ray, rounded, limited to the table)
 *      seen; when the ground under the ray has a disparity dg = fb down / cam_h of at least
 *      VIS_RES_DG_MIN, count d - dg in the histogram (bins of VIS_RES_LSB_PX from -VIS_RES_SPAN_PX);
 *      work out its height above the ground h = cam_h (1 - dg / d) and the tolerance
 *      VIS_GND_BASE_M + VIS_GND_SLOPE times its forward distance + cam_h VIS_GND_DERR_PX / d;
 *      count it ground when |h| is within the tolerance and below when h is under it; and above
 *      the tolerance, mark its level column high when the pixel is more than VIS_UP_MAX_M
 *      above the camera, and add it to the table (cell_add, with the level disparity
 *      d / forward part and the slope down part / forward part)
 *      when it is not more than VIS_UP_MAX_M above the camera, at least VIS_Z_MIN_M ahead and its
 *      level disparity is at least VIS_D_MIN16, else count it out. Before that, for every pixel
 *      of the row on the picture's border (all of the last row, the first and last pixel of the
 *      others) whose ray has a level forward part above VIS_CF_MIN, matched or not, it shall
 *      keep the slope down part / forward part as its level column's border slope when larger.
 * @trace HLR-VIS-021, HLR-VIS-022
 */
void vis_cells_row(vis_cells_t *c, const vis_view_t *v, const azos_s16 *disp, azos_u16 y)
{
    azos_f32 by = ((azos_f32)y - VIS_CY) / VIS_F_PX;
    azos_f32 rf = (v->fwd[VIS_AX_Y] * by) + v->fwd[VIS_AX_Z];
    azos_f32 rr = (v->right[VIS_AX_Y] * by) + v->right[VIS_AX_Z];
    azos_f32 rd = (v->down[VIS_AX_Y] * by) + v->down[VIS_AX_Z];
    azos_u32 x;
    azos_u32 step = (y == (azos_u16)(VIS_H - 1u)) ? 1u : (VIS_W - 1u);
    for (x = 0; x < VIS_W; x += step) { /* the picture's border: how low each level column reaches */
        azos_f32 cf = (v->fwd[VIS_AX_X] * v->ax[x]) + rf;
        if (cf > VIS_CF_MIN) {
            azos_f32 cr = (v->right[VIS_AX_X] * v->ax[x]) + rr;
            azos_f32 cd = (v->down[VIS_AX_X] * v->ax[x]) + rd;
            azos_f32 uf = VIS_UC + ((VIS_F_PX * cr) / cf) + VIS_HALF;
            azos_u32 u;
            uf = (uf < 0.0f) ? 0.0f : uf;
            u = (azos_u32)uf;
            u = (u >= VIS_UW) ? (VIS_UW - 1u) : u;
            c->edge[u] = ((cd / cf) > c->edge[u]) ? (cd / cf) : c->edge[u];
        }
    }
    for (x = 0; x < VIS_W; x++) {
        azos_s32 d16 = disp[x];
        azos_f32 cf = (v->fwd[VIS_AX_X] * v->ax[x]) + rf;
        if ((d16 > 0) && (cf > VIS_CF_MIN)) {
            azos_f32 cr = (v->right[VIS_AX_X] * v->ax[x]) + rr;
            azos_f32 cd = (v->down[VIS_AX_X] * v->ax[x]) + rd;
            azos_f32 inv_cf = 1.0f / cf;
            azos_f32 inv_d = (azos_f32)VIS_SUB / (azos_f32)d16;
            azos_f32 z = v->fb * inv_d;
            azos_f32 dg = (v->fb * cd) / v->cam_h;
            azos_f32 hgt = v->cam_h - (z * cd);
            azos_f32 fwd = z * cf;
            azos_f32 band = VIS_GND_BASE_M + (VIS_GND_SLOPE * fwd) + (v->cam_h * VIS_GND_DERR_PX * inv_d);
            azos_f32 uf = VIS_UC + (VIS_F_PX * cr * inv_cf) + VIS_HALF;
            azos_u32 u;
            uf = (uf < 0.0f) ? 0.0f : uf;
            u = (azos_u32)uf;
            u = (u >= VIS_UW) ? (VIS_UW - 1u) : u;
            c->valid++;
            c->seen[u] = 1u;
            if (dg >= VIS_RES_DG_MIN) {
                azos_f32 rb = ((((azos_f32)d16 / (azos_f32)VIS_SUB) - dg) + VIS_RES_SPAN_PX) / VIS_RES_LSB_PX;
                if ((rb >= 0.0f) && (rb < (azos_f32)VIS_RES_BINS)) {
                    c->resid[(azos_u32)rb]++;
                }
            }
            if (hgt > band) {
                azos_s32 dl16 = (azos_s32)((azos_f32)d16 * inv_cf);
                if ((z * cd) < -VIS_UP_MAX_M) {
                    c->high[u] = 1u;
                }
                if (((z * cd) >= -VIS_UP_MAX_M) && (fwd >= VIS_Z_MIN_M) && (dl16 >= VIS_D_MIN16)) {
                    cell_add(c, u, dl16, cd * inv_cf, y);
                    c->above++;
                } else {
                    c->out++;
                }
            } else if (hgt >= -band) {
                c->ground++;
            } else {
                c->below++;
            }
        }
    }
}

/**
 * @brief Sightings of one level column.
 *
 * @llr LLR-VIS-GND-006 vis_cells_hits shall go through the bins of the level column u from the
 *      nearest to the bin of VIS_D_MIN16 and give one sighting for each run of bins whose count
 *      together with the bins next to them is at least VIS_CELL_MIN, up to max of them (nearest
 *      first), and return their number. A sighting's forward distance shall be fb over the mean
 *      level disparity of the run's pixels, its place to the right (u - VIS_UC) forward /
 *      VIS_F_PX, both moved by the left optical centre's place to the aircraft reference point;
 *      its sigma forward^2 / fb times the disparity error of the stretch of that disparity; its
 *      top and bottom the camera's height less that forward distance times the smallest and the
 *      largest slope of the run; its count the run's pixels; and open when the run's first row
 *      is one of the first VIS_OPEN_ROWS of the picture or the level column is marked high.
 * @trace HLR-VIS-022
 */
azos_u8 vis_cells_hits(const vis_cells_t *c, const vis_view_t *v, azos_u16 u, vis_hit_t *hits, azos_u8 max)
{
    azos_u32 seg = 0u;
    azos_s32 start = 0;
    azos_u32 b_min = bin_of(VIS_D_MIN16, &seg, &start);
    azos_u32 b = VIS_BINS;
    azos_u32 n = 0u;
    azos_u32 sum = 0u;
    azos_s32 top = AZOS_S16_MAX;
    azos_s32 bot = AZOS_S16_MIN;
    azos_u32 row = VIS_ROW_NONE;
    azos_u8 count = 0u;
    while ((b > b_min) && (count < max) && ((azos_u32)u < VIS_UW)) {
        azos_u32 n3;
        b--;
        n3 = c->n[b][u];
        n3 += (b > 0u) ? c->n[b - 1u][u] : 0u;
        n3 += ((b + 1u) < VIS_BINS) ? c->n[b + 1u][u] : 0u;
        if ((n3 >= VIS_CELL_MIN) && (c->n[b][u] > 0u)) {
            n += c->n[b][u];
            sum += ((azos_u32)bin_start(b) * c->n[b][u]) + c->frac[b][u];
            top = ((azos_s32)c->top[b][u] < top) ? (azos_s32)c->top[b][u] : top;
            bot = ((azos_s32)c->bot[b][u] > bot) ? (azos_s32)c->bot[b][u] : bot;
            row = ((azos_u32)c->row[b][u] < row) ? (azos_u32)c->row[b][u] : row;
        }
        if (((n3 < VIS_CELL_MIN) || (b == b_min)) && (n > 0u)) {
            azos_f32 d16 = (azos_f32)sum / (azos_f32)n;
            azos_f32 fwd = (v->fb * (azos_f32)VIS_SUB) / d16;
            vis_hit_t *h = &hits[count];
            (void)bin_of((azos_s32)d16, &seg, &start);
            h->sigma = ((fwd * fwd) / v->fb) * seg_sigma[seg];
            h->right = ((((azos_f32)u - VIS_UC) * fwd) / VIS_F_PX) + v->cam_right;
            h->fwd = fwd + v->cam_fwd;
            h->top = v->cam_h - ((fwd * (azos_f32)top) / VIS_SLOPE_ONE);
            h->bot = v->cam_h - ((fwd * (azos_f32)bot) / VIS_SLOPE_ONE);
            h->n = (n > (azos_u32)VIS_CELL_COUNT_MAX) ? (azos_u16)VIS_CELL_COUNT_MAX : (azos_u16)n;
            h->open = (row < VIS_OPEN_ROWS) || (c->high[u] != 0u);
            count++;
            n = 0u;
            sum = 0u;
            top = AZOS_S16_MAX;
            bot = AZOS_S16_MIN;
            row = VIS_ROW_NONE;
        }
    }
    return count;
}
