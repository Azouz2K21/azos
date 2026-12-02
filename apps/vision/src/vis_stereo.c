/**
 * @file vis_stereo.c
 * @brief Stereo matcher (see vis_stereo.h).
 *
 * The cost of a pixel at a disparity is the sum of |left - right| over a window of
 * (2 VIS_WIN_R + 1)^2 pixels of the prefiltered pictures. It is kept as running sums: per column
 * over the window's rows (a row enters, a row leaves), then along the row. Every constant is in
 * vis_params.h.
 */
#include "vis_stereo.h"

/**
 * @brief Start matching a pair of pictures.
 *
 * @llr LLR-VIS-STM-001 vis_match_begin shall take the picture size, the rectangle inside which
 *      both pictures are complete and the number of disparities (limited to VIS_ND_MAX, the
 *      width to VIS_W), clear the running sums and the counts and set the next row to the first
 *      whose window is inside the rectangle.
 * @trace HLR-VIS-020
 */
void vis_match_begin(vis_match_t *m, azos_u16 w, azos_u16 h, azos_u16 x0, azos_u16 x1, azos_u16 y0, azos_u16 y1, azos_u16 nd)
{
    azos_u32 d, x;
    m->w = (w > (azos_u16)VIS_W) ? (azos_u16)VIS_W : w;
    m->h = h;
    m->x0 = x0;
    m->x1 = (x1 < m->w) ? x1 : (azos_u16)(m->w - 1u);
    m->y0 = y0;
    m->y1 = (y1 < h) ? y1 : (azos_u16)(h - 1u);
    m->nd = (nd > (azos_u16)VIS_ND_MAX) ? (azos_u16)VIS_ND_MAX : nd;
    m->y = (azos_u16)(y0 + VIS_WIN_R);
    for (d = 0; d < VIS_ND_MAX; d++) {
        for (x = 0; x < VIS_W; x++) {
            m->col[d][x] = 0;
            m->cost[d][x] = (azos_s16)VIS_COST_INF;
        }
    }
    for (x = 0; x < VIS_W; x++) {
        m->tcol[x] = 0;
        m->tex[x] = 0;
        m->zcol[x] = 0;
        m->zs[x] = 0;
    }
    m->stats.tried = 0u;
    m->stats.valid = 0u;
    m->stats.flat = 0u;
    m->stats.edge = 0u;
    m->stats.noisy = 0u;
    m->stats.twofold = 0u;
    m->stats.onesided = 0u;
    m->stats.limit = 0u;
}

/**
 * @brief Add a picture row to the column sums.
 *
 * @llr LLR-VIS-STM-002 col_row shall, for every disparity d searched and every column x from
 *      x0 + d to x1, add to the column sum the absolute difference of the left pixel (x, y) and
 *      the right pixel (x - d, y); to the texture sum of every column x0 to x1 the absolute
 *      difference of the left pixel and VIS_PRE_CAP; and to its edge-direction sum the pixel
 *      (x, y) of the edge-direction picture less VIS_PRE_CAP.
 * @trace HLR-VIS-020
 */
static void col_row(vis_match_t *m, const azos_u8 *l, const azos_u8 *r, const azos_u8 *z, azos_u32 y)
{
    const azos_u8 *restrict pl = &l[y * (azos_u32)m->w];
    const azos_u8 *restrict pr = &r[y * (azos_u32)m->w];
    const azos_u8 *restrict pz = &z[y * (azos_u32)m->w];
    azos_u32 d, x;
    for (d = 0; d < (azos_u32)m->nd; d++) {
        azos_s16 *restrict c = m->col[d];
        for (x = (azos_u32)m->x0 + d; x <= (azos_u32)m->x1; x++) {
            azos_s32 a = (azos_s32)pl[x] - (azos_s32)pr[x - d];
            a = (a < 0) ? -a : a;
            c[x] = (azos_s16)((azos_s32)c[x] + a);
        }
    }
    for (x = m->x0; x <= (azos_u32)m->x1; x++) {
        azos_s32 a = (azos_s32)pl[x] - VIS_PRE_CAP;
        a = (a < 0) ? -a : a;
        m->tcol[x] = (azos_s16)((azos_s32)m->tcol[x] + a);
        m->zcol[x] = (azos_s16)((azos_s32)m->zcol[x] + ((azos_s32)pz[x] - VIS_PRE_CAP));
    }
}

/**
 * @brief Move the column sums down by one row.
 *
 * @llr LLR-VIS-STM-007 col_step shall, for every disparity d searched and every column x from
 *      x0 + d to x1, add to the column sum the absolute difference of the left pixel (x, y_in)
 *      and the right pixel (x - d, y_in) and take from it that of the row y_out; and likewise
 *      for the texture sum of every column x0 to x1 with the absolute difference of the left
 *      pixel and VIS_PRE_CAP, and for its edge-direction sum with the edge-direction pixel less
 *      VIS_PRE_CAP.
 * @trace HLR-VIS-020
 */
static void col_step(vis_match_t *m, const azos_u8 *l, const azos_u8 *r, const azos_u8 *z, azos_u32 y_in,
                     azos_u32 y_out)
{
    const azos_u8 *restrict zi = &z[y_in * (azos_u32)m->w];
    const azos_u8 *restrict zo = &z[y_out * (azos_u32)m->w];
    const azos_u8 *restrict li = &l[y_in * (azos_u32)m->w];
    const azos_u8 *restrict ri = &r[y_in * (azos_u32)m->w];
    const azos_u8 *restrict lo = &l[y_out * (azos_u32)m->w];
    const azos_u8 *restrict ro = &r[y_out * (azos_u32)m->w];
    azos_u32 d, x;
    for (d = 0; d < (azos_u32)m->nd; d++) {
        azos_s16 *restrict c = m->col[d];
        for (x = (azos_u32)m->x0 + d; x <= (azos_u32)m->x1; x++) {
            azos_s32 a = (azos_s32)li[x] - (azos_s32)ri[x - d];
            azos_s32 b = (azos_s32)lo[x] - (azos_s32)ro[x - d];
            a = (a < 0) ? -a : a;
            b = (b < 0) ? -b : b;
            c[x] = (azos_s16)((azos_s32)c[x] + (a - b));
        }
    }
    for (x = m->x0; x <= (azos_u32)m->x1; x++) {
        azos_s32 a = (azos_s32)li[x] - VIS_PRE_CAP;
        azos_s32 b = (azos_s32)lo[x] - VIS_PRE_CAP;
        a = (a < 0) ? -a : a;
        b = (b < 0) ? -b : b;
        m->tcol[x] = (azos_s16)((azos_s32)m->tcol[x] + (a - b));
        m->zcol[x] = (azos_s16)((azos_s32)m->zcol[x] + ((azos_s32)zi[x] - (azos_s32)zo[x]));
    }
}

/**
 * @brief Running sum along a row.
 *
 * @llr LLR-VIS-STM-003 slide shall write to out[x], for every x from first to last, the sum of
 *      in[x - VIS_WIN_R] to in[x + VIS_WIN_R], and nothing when first is above last.
 * @trace HLR-VIS-020
 */
static void slide(const azos_s16 *in, azos_s16 *out, azos_u32 first, azos_u32 last)
{
    if (first <= last) {
        azos_s32 s = 0;
        azos_u32 x;
        for (x = first - VIS_WIN_R; x <= (first + VIS_WIN_R); x++) {
            s += (azos_s32)in[x];
        }
        out[first] = (azos_s16)s;
        for (x = first + 1u; x <= last; x++) {
            s += (azos_s32)in[x + VIS_WIN_R] - (azos_s32)in[x - VIS_WIN_R - 1u];
            out[x] = (azos_s16)s;
        }
    }
}

/**
 * @brief Best disparity of every left pixel of the row.
 *
 * @llr LLR-VIS-STM-004 winners shall find, for every left pixel x of the row, the disparity of
 *      the smallest window cost (the smallest disparity on a tie) and that cost. A pixel with no
 *      cost keeps VIS_COST_INF.
 * @trace HLR-VIS-020
 */
static void winners(vis_match_t *m)
{
    azos_u32 last = (azos_u32)m->x1 - VIS_WIN_R;
    azos_s16 *restrict best = m->best;
    azos_s16 *restrict bd = m->bd;
    azos_u32 d, x;
    for (x = m->x0; x <= (azos_u32)m->x1; x++) {
        best[x] = (azos_s16)VIS_COST_INF;
        bd[x] = 0;
    }
    for (d = 0; d < (azos_u32)m->nd; d++) {
        const azos_s16 *restrict k = m->cost[d];
        for (x = (azos_u32)m->x0 + d + VIS_WIN_R; x <= last; x++) {
            azos_bool less = k[x] < best[x];
            best[x] = less ? k[x] : best[x];
            bd[x] = less ? (azos_s16)d : bd[x];
        }
    }
}

/**
 * @brief Smallest cost of a left pixel away from its best disparity.
 *
 * @llr LLR-VIS-STM-008 second_cost shall return the smallest window cost of the left pixel x
 *      over the disparities more than one away from d that the pixel has a cost for, or
 *      VIS_COST_INF when there is none.
 * @trace HLR-VIS-020
 */
static azos_s32 second_cost(const vis_match_t *m, azos_u32 x, azos_u32 d)
{
    azos_s32 c2 = VIS_COST_INF;
    azos_u32 k;
    for (k = 0; (k < (azos_u32)m->nd) && (x >= ((azos_u32)m->x0 + k + VIS_WIN_R)); k++) {
        if (((k + 1u) < d) || (k > (d + 1u))) {
            azos_s32 c = (azos_s32)m->cost[k][x];
            c2 = (c < c2) ? c : c2;
        }
    }
    return c2;
}

/**
 * @brief Best disparity of a right pixel.
 *
 * @llr LLR-VIS-STM-009 right_best shall return the disparity of the smallest window cost of the
 *      right pixel xr over the left pixels xr + k (k from 0, the smallest k on a tie) that have
 *      a cost at the disparity k.
 * @trace HLR-VIS-020
 */
static azos_u32 right_best(const vis_match_t *m, azos_u32 xr)
{
    azos_u32 last = (azos_u32)m->x1 - VIS_WIN_R;
    azos_s32 cb = VIS_COST_INF;
    azos_u32 kb = 0u;
    azos_u32 k;
    for (k = 0; (k < (azos_u32)m->nd) && ((xr + k) <= last); k++) {
        azos_s32 c = (azos_s32)m->cost[k][xr + k];
        if (c < cb) {
            cb = c;
            kb = k;
        }
    }
    return kb;
}

/**
 * @brief Disparity of one pixel, or the reason for none.
 *
 * @llr LLR-VIS-STM-005 decide shall return VIS_DISP_NONE and count the first reason that
 *      applies: the texture sum of the window below VIS_TEX_MIN (flat); the edge-direction sum
 *      of the window above VIS_HZ_MAX (edge); VIS_SNR_DEN times the
 *      texture sum below VIS_SNR_NUM times the best cost (noisy); the search range cut by the
 *      left side of the rectangle (fewer than nd disparities have a window inside it), or the
 *      best disparity the last of the range (limit); VIS_UNIQ_DEN times the second cost
 *      (second_cost) not above VIS_UNIQ_NUM
 *      times the best cost (twofold); the right pixel's own best disparity (right_best) more
 *      than VIS_LR_MAX from it (onesided). Otherwise it shall count the pixel valid and return
 *      the disparity in 1/VIS_SUB px: the best disparity, moved, when the costs c0 and c2 at the
 *      disparities one below and one above it both exist and the larger of them is above the
 *      best cost c1, to where two lines of equal and opposite slope through the three costs
 *      meet: by (c0 - c2) / (2 (max(c0, c2) - c1)) px, at most half a pixel.
 * @trace HLR-VIS-020
 */
static azos_s16 decide(vis_match_t *m, azos_u32 x)
{
    azos_u32 d = (azos_u32)m->bd[x];
    azos_s32 c1 = (azos_s32)m->best[x];
    azos_s32 t = (azos_s32)m->tex[x];
    azos_s32 out = VIS_DISP_NONE;
    azos_u32 avail = (x - (azos_u32)m->x0 - VIS_WIN_R) + 1u;
    if ((c1 >= VIS_COST_INF) || (t < VIS_TEX_MIN)) {
        m->stats.flat++;
    } else if ((azos_s32)m->zs[x] > VIS_HZ_MAX) {
        m->stats.edge++;
    } else if ((t * VIS_SNR_DEN) < (c1 * VIS_SNR_NUM)) {
        m->stats.noisy++;
    } else if ((avail < (azos_u32)m->nd) || ((d + 1u) >= (azos_u32)m->nd)) {
        m->stats.limit++;
    } else if ((second_cost(m, x, d) * VIS_UNIQ_DEN) <= (c1 * VIS_UNIQ_NUM)) {
        m->stats.twofold++;
    } else {
        azos_s32 lr = (azos_s32)right_best(m, x - d) - (azos_s32)d;
        if ((lr > VIS_LR_MAX) || (lr < -VIS_LR_MAX)) {
            m->stats.onesided++;
        } else {
            out = (azos_s32)d * VIS_SUB;
            if ((d > 0u) && (x >= ((azos_u32)m->x0 + d + 1u + VIS_WIN_R))) {
                azos_s32 c0 = (azos_s32)m->cost[d - 1u][x];
                azos_s32 c2 = (azos_s32)m->cost[d + 1u][x];
                azos_s32 den = ((c0 > c2) ? c0 : c2) - c1;
                if (den > 0) {
                    azos_s32 off = (VIS_SUB_HALF * (c0 - c2)) / den;
                    off = (off > VIS_SUB_HALF) ? VIS_SUB_HALF : off;
                    off = (off < -VIS_SUB_HALF) ? -VIS_SUB_HALF : off;
                    out += off;
                }
            }
            m->stats.valid++;
        }
    }
    return (azos_s16)out;
}

/**
 * @brief Match the next row.
 *
 * @llr LLR-VIS-STM-006 vis_match_row shall return false when the window of the next row is not
 *      inside the rectangle. Otherwise it shall bring the column sums to the rows of that
 *      window (all of them for the first row; after that the row entering and the row leaving),
 *      sum them along the row for the texture, the edge direction (z: the left camera's
 *      edge-direction picture) and for every disparity, find the winners, write
 *      the disparity of every pixel of the row to out (VIS_DISP_NONE outside the columns whose
 *      window is inside the rectangle), count the pixels tried, step to the next row and return
 *      true.
 * @trace HLR-VIS-020
 */
azos_bool vis_match_row(vis_match_t *m, const azos_u8 *l, const azos_u8 *r, const azos_u8 *z, azos_s16 *out)
{
    azos_u32 y = m->y;
    azos_u32 first = (azos_u32)m->x0 + VIS_WIN_R;
    azos_u32 last = (azos_u32)m->x1 - VIS_WIN_R;
    azos_bool ok = ((y + VIS_WIN_R) <= (azos_u32)m->y1) && (first <= last) && ((azos_u32)m->x1 >= VIS_WIN_R);
    if (ok) {
        azos_u32 d, x;
        if (y == ((azos_u32)m->y0 + VIS_WIN_R)) {
            for (x = m->y0; x <= (y + VIS_WIN_R); x++) {
                col_row(m, l, r, z, x);
            }
        } else {
            col_step(m, l, r, z, y + VIS_WIN_R, y - VIS_WIN_R - 1u);
        }
        slide(m->tcol, m->tex, first, last);
        slide(m->zcol, m->zs, first, last);
        for (d = 0; d < (azos_u32)m->nd; d++) {
            slide(m->col[d], m->cost[d], first + d, last);
        }
        winners(m);
        for (x = 0; x < (azos_u32)m->w; x++) {
            out[x] = (azos_s16)VIS_DISP_NONE;
        }
        for (x = first; x <= last; x++) {
            out[x] = decide(m, x);
        }
        m->stats.tried += (last - first) + 1u;
        m->y = (azos_u16)(y + 1u);
    }
    return ok;
}
