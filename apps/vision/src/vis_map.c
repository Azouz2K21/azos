/**
 * @file vis_map.c
 * @brief Obstacle map (see vis_map.h): placing the window, adding sightings, fading what is in
 *        view and not seen, and taking the obstacles out as groups of joined cells.
 *
 * Every step works on a stated number of rows, so that its time is bounded and the caller can
 * spread a picture's work over its releases. Every constant is in vis_params.h.
 */
#include <math.h>

#include "vis_geo.h"
#include "vis_map.h"

/**
 * @brief Index of the cell at a row and column of the window.
 *
 * @llr LLR-VIS-MAP-001 cell_at shall return the index of the cell whose cell numbers are the
 *      window's first row plus r and first column plus c, each taken modulo VIS_MAP_N.
 * @trace HLR-VIS-030
 */
static azos_u32 cell_at(const vis_map_t *m, azos_u32 r, azos_u32 c)
{
    azos_u32 i = ((azos_u32)m->gi + r) & VIS_MAP_MASK;
    azos_u32 j = ((azos_u32)m->gj + c) & VIS_MAP_MASK;
    return (i << VIS_MAP_SHIFT) | j;
}

/**
 * @brief Empty one row or one column of the ring.
 *
 * @llr LLR-VIS-MAP-002 line_empty shall set the evidence, flags, top and label of every cell of
 *      the ring's row k (column false) or column k (column true), k taken modulo VIS_MAP_N, to 0,
 *      and keep the count of cells with evidence of every row it touches.
 * @trace HLR-VIS-030
 */
static void line_empty(vis_map_t *m, azos_u32 k, azos_bool column)
{
    azos_u32 a = k & VIS_MAP_MASK;
    azos_u32 b;
    for (b = 0; b < VIS_MAP_N; b++) {
        azos_u32 idx = column ? ((b << VIS_MAP_SHIFT) | a) : ((a << VIS_MAP_SHIFT) | b);
        if (column && (m->ev[idx] != 0u) && (m->rows[b] > 0u)) {
            m->rows[b]--;
        }
        m->ev[idx] = 0u;
        m->flag[idx] = 0u;
        m->top[idx] = 0;
        m->label[idx] = 0u;
    }
    if (!column) {
        m->rows[a] = 0u;
    }
}

/**
 * @brief Forget everything.
 *
 * @llr LLR-VIS-MAP-003 vis_map_reset shall mark the map not placed, ask for all its rows to be
 *      emptied (by the next calls of vis_map_place), forget the obstacles and identities, and
 *      set the VIS_BOX_ANGLES box directions: unit vectors every pi / VIS_BOX_ANGLES from north.
 * @trace HLR-VIS-030
 */
void vis_map_reset(vis_map_t *m)
{
    azos_u32 k;
    m->placed = false;
    m->clear_row = (azos_u16)VIS_MAP_N;
    m->n_obj = 0u;
    m->n_prev = 0u;
    m->n_labels = 0u;
    m->next_id = 0u;
    m->more = false;
    for (k = 0; k < VIS_BOX_ANGLES; k++) {
        azos_f32 th = ((azos_f32)k * VIS_PI) / (azos_f32)VIS_BOX_ANGLES;
        m->dir_n[k] = cosf(th);
        m->dir_e[k] = sinf(th);
    }
}

/**
 * @brief Move the window to the aircraft.
 *
 * @llr LLR-VIS-MAP-004 vis_map_place shall, while rows are still to be emptied, empty the next
 *      VIS_MAP_CLEAR_ROWS of them and return false until none is left. It shall then, when the
 *      map is not placed, set the anchor to the position and centre the window on it. It shall
 *      work out the aircraft's metres from the anchor (position codes times vis_geo_scale at the
 *      anchor); when they exceed the map's length north or east, move the anchor by that length
 *      and the cell numbers by VIS_MAP_N so that every cell keeps its place; set the window's
 *      first row and column to the aircraft's cell less half the map; when the window moved by
 *      more than VIS_MAP_JUMP cells, reset the map and return false; otherwise empty the rows
 *      and columns that entered the window and return true.
 * @trace HLR-VIS-030
 */
azos_bool vis_map_place(vis_map_t *m, hal_geo_t pos)
{
    azos_bool ok = false;
    if (m->clear_row > 0u) {
        azos_u32 k;
        for (k = 0; (k < VIS_MAP_CLEAR_ROWS) && (m->clear_row > 0u); k++) {
            m->clear_row--;
            line_empty(m, m->clear_row, false);
        }
    } else {
        azos_f32 len = (azos_f32)VIS_MAP_N * VIS_MAP_CELL_M;
        azos_f32 dn, de;
        azos_s32 ni, nj, di, dj, k;
        if (!m->placed) {
            m->anchor = pos;
            m->gi = -(azos_s32)VIS_MAP_HALF;
            m->gj = -(azos_s32)VIS_MAP_HALF;
            m->placed = true;
        }
        vis_geo_scale(m->anchor.lat, &m->kn, &m->ke);
        dn = (azos_f32)vis_geo_diff(pos.lat, m->anchor.lat) * m->kn;
        de = (azos_f32)vis_geo_diff(pos.lon, m->anchor.lon) * m->ke;
        if ((dn > len) || (dn < -len)) {
            azos_f32 step = (dn > 0.0f) ? len : -len;
            m->anchor.lat = vis_geo_code(m->anchor.lat, step / m->kn);
            m->gi += (dn > 0.0f) ? -(azos_s32)VIS_MAP_N : (azos_s32)VIS_MAP_N;
            vis_geo_scale(m->anchor.lat, &m->kn, &m->ke);
            dn = (azos_f32)vis_geo_diff(pos.lat, m->anchor.lat) * m->kn;
            de = (azos_f32)vis_geo_diff(pos.lon, m->anchor.lon) * m->ke;
        }
        if ((de > len) || (de < -len)) {
            azos_f32 step = (de > 0.0f) ? len : -len;
            m->anchor.lon = vis_geo_code(m->anchor.lon, step / m->ke);
            m->gj += (de > 0.0f) ? -(azos_s32)VIS_MAP_N : (azos_s32)VIS_MAP_N;
            de = (azos_f32)vis_geo_diff(pos.lon, m->anchor.lon) * m->ke;
        }
        ni = (azos_s32)floorf(dn / VIS_MAP_CELL_M) - (azos_s32)VIS_MAP_HALF;
        nj = (azos_s32)floorf(de / VIS_MAP_CELL_M) - (azos_s32)VIS_MAP_HALF;
        di = ni - m->gi;
        dj = nj - m->gj;
        if ((di > VIS_MAP_JUMP) || (di < -VIS_MAP_JUMP) || (dj > VIS_MAP_JUMP) || (dj < -VIS_MAP_JUMP)) {
            vis_map_reset(m);
        } else {
            for (k = 0; k < di; k++) {
                line_empty(m, (azos_u32)(m->gi + (azos_s32)VIS_MAP_N + k), false);
            }
            for (k = di; k < 0; k++) {
                line_empty(m, (azos_u32)(m->gi + k), false);
            }
            for (k = 0; k < dj; k++) {
                line_empty(m, (azos_u32)(m->gj + (azos_s32)VIS_MAP_N + k), true);
            }
            for (k = dj; k < 0; k++) {
                line_empty(m, (azos_u32)(m->gj + k), true);
            }
            m->gi = ni;
            m->gj = nj;
            m->ac_n = dn;
            m->ac_e = de;
            ok = true;
        }
    }
    return ok;
}

/**
 * @brief Add one sighting.
 *
 * @llr LLR-VIS-MAP-005 vis_map_sight shall mark the cells of the window on the line through the
 *      place (n, e) along the unit vector (un, ue), from sigma before to sigma after it (sigma
 *      not above VIS_BAND_MAX_M) in steps of VIS_BAND_STEP_M. A cell not yet seen in this
 *      picture shall be flagged seen, gain VIS_EV_HIT of evidence (not above VIS_EV_MAX) and
 *      join the count of its row when it had none. Its top (in VIS_ALT_LSB_M, limited to the
 *      code) shall become the sighting's top when the cell had no evidence, or when the
 *      sighting's top is not known (open) and is higher; with a known top it shall move a
 *      VIS_TOP_PULL-th of the way to it; and the cell's open flag shall be that of the
 *      sighting.
 * @trace HLR-VIS-030
 */
void vis_map_sight(vis_map_t *m, azos_f32 n, azos_f32 e, azos_f32 un, azos_f32 ue, azos_f32 sigma, azos_f32 top, azos_bool open)
{
    azos_f32 half = (sigma > VIS_BAND_MAX_M) ? VIS_BAND_MAX_M : sigma;
    azos_s32 steps = (azos_s32)(half / VIS_BAND_STEP_M);
    azos_f32 tf = top / VIS_ALT_LSB_M;
    azos_s32 tc;
    azos_s32 k;
    tf = (tf > (azos_f32)AZOS_S16_MAX) ? (azos_f32)AZOS_S16_MAX : tf;
    tf = (tf < (azos_f32)AZOS_S16_MIN) ? (azos_f32)AZOS_S16_MIN : tf;
    tc = (azos_s32)tf;
    for (k = -steps; k <= steps; k++) {
        azos_f32 s = (azos_f32)k * VIS_BAND_STEP_M;
        azos_s32 ci = (azos_s32)floorf((n + (un * s)) / VIS_MAP_CELL_M);
        azos_s32 cj = (azos_s32)floorf((e + (ue * s)) / VIS_MAP_CELL_M);
        azos_s32 r = ci - m->gi;
        azos_s32 c = cj - m->gj;
        if ((r >= 0) && (r < (azos_s32)VIS_MAP_N) && (c >= 0) && (c < (azos_s32)VIS_MAP_N)) {
            azos_u32 idx = cell_at(m, (azos_u32)r, (azos_u32)c);
            if ((m->flag[idx] & (azos_u8)VIS_F_HIT) == 0u) {
                azos_u32 ev = (azos_u32)m->ev[idx] + VIS_EV_HIT;
                azos_s32 old = (azos_s32)m->top[idx];
                if (m->ev[idx] == 0u) {
                    m->rows[idx >> VIS_MAP_SHIFT]++;
                    m->top[idx] = (azos_s16)tc;
                } else if (open) {
                    m->top[idx] = (azos_s16)((tc > old) ? tc : old);
                } else {
                    m->top[idx] = (azos_s16)(old + ((tc - old) / VIS_TOP_PULL));
                }
                m->ev[idx] = (azos_u8)((ev > VIS_EV_MAX) ? VIS_EV_MAX : ev);
                m->flag[idx] = (azos_u8)(open ? ((azos_u32)VIS_F_HIT | (azos_u32)VIS_F_OPEN) : (azos_u32)VIS_F_HIT);
            }
        }
    }
}

/**
 * @brief Evidence a cell loses for not being seen in the present picture.
 *
 * @llr LLR-VIS-MAP-015 fade_of shall return 0 for a cell whose centre is not at least
 *      VIS_Z_MIN_M ahead of the aircraft along the heading, or whose level column (VIS_UC +
 *      VIS_F_PX right / ahead, rounded) is outside the table or had no matched pixel. Otherwise,
 *      with d = VIS_FADE_K times the sigma of that column's nearest sighting plus
 *      VIS_FADE_MARGIN_M: VIS_EV_CLEAR when the cell is more than d nearer than that sighting
 *      (the camera saw through it); VIS_EV_SLOW when it is more than d farther (it is hidden); 0
 *      in between; and when the column has no sighting, VIS_EV_FADE up to VIS_FREE_RANGE_M
 *      ahead and VIS_EV_SLOW beyond.
 * @trace HLR-VIS-030
 */
static azos_u32 fade_of(const vis_look_t *look, azos_f32 fwd, azos_f32 right)
{
    azos_u32 fade = 0u;
    if (fwd > VIS_Z_MIN_M) {
        azos_f32 uf = VIS_UC + ((VIS_F_PX * right) / fwd) + VIS_HALF;
        if ((uf >= 0.0f) && (uf < (azos_f32)VIS_UW)) {
            azos_u32 u = (azos_u32)uf;
            if (look->seen[u] != 0u) {
                if (look->nearest[u] > 0.0f) {
                    azos_f32 d = (VIS_FADE_K * look->sigma[u]) + VIS_FADE_MARGIN_M;
                    if (fwd < (look->nearest[u] - d)) {
                        fade = VIS_EV_CLEAR;
                    } else if (fwd > (look->nearest[u] + d)) {
                        fade = VIS_EV_SLOW;
                    } else {
                        /* at the sighting's own distance: no change */
                    }
                } else {
                    fade = (fwd < VIS_FREE_RANGE_M) ? VIS_EV_FADE : VIS_EV_SLOW;
                }
            }
        }
    }
    return fade;
}

/**
 * @brief Let the cells of some rows fade.
 *
 * @llr LLR-VIS-MAP-006 vis_map_fade_rows shall, for every cell with evidence in the window rows
 *      r0 to r0 + n - 1: clear its seen flag when it was seen in this picture; otherwise take
 *      from its evidence what fade_of gives for the cell centre's place ahead and right of the
 *      aircraft along the heading (not below 0, an emptied cell losing its flags, top and label
 *      and leaving its row's count).
 * @trace HLR-VIS-030
 */
void vis_map_fade_rows(vis_map_t *m, azos_u16 r0, azos_u16 n, const vis_look_t *look)
{
    azos_u32 r, c;
    azos_u32 end = (azos_u32)r0 + (azos_u32)n;
    end = (end > VIS_MAP_N) ? VIS_MAP_N : end;
    for (r = r0; r < end; r++) {
        azos_f32 dn = ((((azos_f32)m->gi + (azos_f32)r) + VIS_HALF) * VIS_MAP_CELL_M) - m->ac_n;
        azos_u32 row = ((azos_u32)m->gi + r) & VIS_MAP_MASK;
        for (c = 0; (c < VIS_MAP_N) && (m->rows[row] > 0u); c++) {
            azos_u32 idx = cell_at(m, r, c);
            if (m->ev[idx] != 0u) {
                if ((m->flag[idx] & (azos_u8)VIS_F_HIT) != 0u) {
                    m->flag[idx] = (azos_u8)(m->flag[idx] & (azos_u8)VIS_F_OPEN);
                } else {
                    azos_f32 de = ((((azos_f32)m->gj + (azos_f32)c) + VIS_HALF) * VIS_MAP_CELL_M) - m->ac_e;
                    azos_u32 fade = fade_of(look, (dn * look->cpsi) + (de * look->spsi), (de * look->cpsi) - (dn * look->spsi));
                    if ((azos_u32)m->ev[idx] > fade) {
                        m->ev[idx] = (azos_u8)((azos_u32)m->ev[idx] - fade);
                    } else {
                        m->ev[idx] = 0u;
                        m->flag[idx] = 0u;
                        m->top[idx] = 0;
                        m->label[idx] = 0u;
                        m->rows[row]--;
                    }
                }
            }
        }
    }
}

/**
 * @brief Group of a label.
 *
 * @llr LLR-VIS-MAP-007 root shall follow the joins from the label l to the label that is joined
 *      to itself and return it.
 * @trace HLR-VIS-031
 */
static azos_u16 root(const vis_map_t *m, azos_u16 l)
{
    azos_u16 k = l;
    azos_u32 guard;
    for (guard = 0; (guard < VIS_LABELS_MAX) && (m->parent[k] != k); guard++) {
        k = m->parent[k];
    }
    return k;
}

/**
 * @brief Label the confirmed cells of some rows.
 *
 * @llr LLR-VIS-MAP-008 vis_map_label_rows shall, starting a new extraction at row 0 (no labels,
 *      more false), go through the cells of the window rows r0 to r0 + n - 1 that hold a cell
 *      with evidence, in order. A cell is
 *      confirmed when its evidence is at least VIS_EV_CONF, or at least VIS_EV_KEEP when it had
 *      a label at the last extraction. A cell not confirmed shall get the label 0. A confirmed
 *      cell shall get the group of the labelled cells within two cells of it in the rows and
 *      columns already gone through, joining those groups under the smallest label when they
 *      differ, or a new label when there is none; when no label is left it shall get 0 and more
 *      shall be set.
 * @trace HLR-VIS-031
 */
void vis_map_label_rows(vis_map_t *m, azos_u16 r0, azos_u16 n)
{
    azos_u32 r, c;
    azos_u32 end = (azos_u32)r0 + (azos_u32)n;
    end = (end > VIS_MAP_N) ? VIS_MAP_N : end;
    if (r0 == 0u) {
        m->n_labels = 0u;
        m->more = false;
    }
    for (r = r0; r < end; r++) {
        azos_u32 row = ((azos_u32)m->gi + r) & VIS_MAP_MASK;
        for (c = 0; (c < VIS_MAP_N) && (m->rows[row] > 0u); c++) {
            azos_u32 idx = cell_at(m, r, c);
            azos_u32 ev = m->ev[idx];
            azos_u16 best = 0u;
            if ((ev >= VIS_EV_CONF) || ((ev >= VIS_EV_KEEP) && (m->label[idx] != 0u))) {
                azos_u32 dr;
                for (dr = 0; (dr <= VIS_MAP_JOIN) && (dr <= r); dr++) {
                    azos_u32 c0 = (c >= VIS_MAP_JOIN) ? (c - VIS_MAP_JOIN) : 0u;
                    azos_u32 c1 = (dr == 0u) ? c : (c + VIS_MAP_JOIN + 1u);
                    azos_u32 cc;
                    c1 = (c1 > VIS_MAP_N) ? VIS_MAP_N : c1;
                    for (cc = c0; cc < c1; cc++) {
                        azos_u16 l = m->label[cell_at(m, r - dr, cc)];
                        if (l != 0u) {
                            azos_u16 g = root(m, l);
                            if (best == 0u) {
                                best = g;
                            } else if (g < best) {
                                m->parent[best] = g;
                                best = g;
                            } else if (g > best) {
                                m->parent[g] = best;
                            } else {
                                /* the same group already */
                            }
                        }
                    }
                }
                if (best == 0u) {
                    if (((azos_u32)m->n_labels + 1u) < VIS_LABELS_MAX) {
                        m->n_labels++;
                        m->parent[m->n_labels] = m->n_labels;
                        best = m->n_labels;
                    } else {
                        m->more = true;
                    }
                }
            }
            m->label[idx] = best;
        }
    }
}

/**
 * @brief Sum the cells of some rows into their groups.
 *
 * @llr LLR-VIS-MAP-009 vis_map_group_rows shall, at row 0, replace every label's join by its
 *      group and clear the sums and extents of every label; then, for every labelled cell of
 *      the window rows r0 to r0 + n - 1, replace its label by its group and add to the group:
 *      one cell, its evidence, its top when higher, its open flag, and for each box direction
 *      the cell's place (row + 1/2, column + 1/2) along and across that direction when it
 *      widens the group's extent.
 * @trace HLR-VIS-031
 */
void vis_map_group_rows(vis_map_t *m, azos_u16 r0, azos_u16 n)
{
    azos_u32 r, c, l, k;
    azos_u32 end = (azos_u32)r0 + (azos_u32)n;
    end = (end > VIS_MAP_N) ? VIS_MAP_N : end;
    if (r0 == 0u) {
        for (l = 1u; l <= (azos_u32)m->n_labels; l++) {
            vis_group_t *g = &m->group[l];
            m->parent[l] = m->parent[m->parent[l]];
            g->cells = 0u;
            g->ev = 0u;
            g->top = (azos_s16)AZOS_S16_MIN;
            g->flags = 0u;
            for (k = 0; k < VIS_BOX_ANGLES; k++) {
                g->a0[k] = VIS_BIG;
                g->a1[k] = -VIS_BIG;
                g->b0[k] = VIS_BIG;
                g->b1[k] = -VIS_BIG;
            }
        }
    }
    for (r = r0; r < end; r++) {
        azos_u32 row = ((azos_u32)m->gi + r) & VIS_MAP_MASK;
        for (c = 0; (c < VIS_MAP_N) && (m->rows[row] > 0u); c++) {
            azos_u32 idx = cell_at(m, r, c);
            if (m->label[idx] != 0u) {
                azos_u16 root_label = m->parent[m->label[idx]];
                vis_group_t *g = &m->group[root_label];
                azos_f32 x = (azos_f32)r + VIS_HALF;
                azos_f32 y = (azos_f32)c + VIS_HALF;
                m->label[idx] = root_label;
                g->cells++;
                g->ev += m->ev[idx];
                g->top = (m->top[idx] > g->top) ? m->top[idx] : g->top;
                g->flags = (azos_u8)(g->flags | (m->flag[idx] & (azos_u8)VIS_F_OPEN));
                for (k = 0; k < VIS_BOX_ANGLES; k++) {
                    azos_f32 a = (x * m->dir_n[k]) + (y * m->dir_e[k]);
                    azos_f32 b = (y * m->dir_n[k]) - (x * m->dir_e[k]);
                    g->a0[k] = (a < g->a0[k]) ? a : g->a0[k];
                    g->a1[k] = (a > g->a1[k]) ? a : g->a1[k];
                    g->b0[k] = (b < g->b0[k]) ? b : g->b0[k];
                    g->b1[k] = (b > g->b1[k]) ? b : g->b1[k];
                }
            }
        }
    }
}

/**
 * @brief Box of one group.
 *
 * @llr LLR-VIS-MAP-012 box shall give the obstacle of a group. Among the box directions it
 *      shall take the one whose extents, each widened by a cell's reach (|cos| + |sin| of the
 *      direction), have the smallest area, the longer side being the length. The obstacle
 *      shall have: the centre of those extents turned back to north and east and to metres
 *      from the anchor, and as a WGS-84 position; half the widened extents in metres; the
 *      direction of the length axis as an angle from north in 0 to below pi; the top in metres;
 *      the mean evidence as a percentage of VIS_EV_MAX; the open flag; the number of cells (not
 *      above VIS_CELLS_MAX); and the range: the distance from the aircraft to the centre less
 *      the half length, not below 0.
 * @trace HLR-VIS-031
 */
static void box(const vis_map_t *m, const vis_group_t *g, vis_obj_t *o)
{
    azos_f32 best = VIS_BIG;
    azos_u32 pick = 0u;
    azos_f32 la = 0.0f;
    azos_f32 lb = 0.0f;
    azos_f32 am, bm, x, y, dn, de, dist, hdg;
    azos_u32 k;
    for (k = 0; k < VIS_BOX_ANGLES; k++) {
        azos_f32 cn = (m->dir_n[k] < 0.0f) ? -m->dir_n[k] : m->dir_n[k];
        azos_f32 ce = (m->dir_e[k] < 0.0f) ? -m->dir_e[k] : m->dir_e[k];
        azos_f32 ka = (g->a1[k] - g->a0[k]) + cn + ce;
        azos_f32 kb = (g->b1[k] - g->b0[k]) + cn + ce;
        if ((ka * kb) < best) {
            best = ka * kb;
            pick = k;
            la = ka;
            lb = kb;
        }
    }
    am = VIS_HALF * (g->a0[pick] + g->a1[pick]);
    bm = VIS_HALF * (g->b0[pick] + g->b1[pick]);
    x = (am * m->dir_n[pick]) - (bm * m->dir_e[pick]);
    y = (am * m->dir_e[pick]) + (bm * m->dir_n[pick]);
    hdg = ((azos_f32)pick * VIS_PI) / (azos_f32)VIS_BOX_ANGLES;
    if (lb > la) {
        azos_f32 t = la;
        la = lb;
        lb = t;
        hdg = (hdg >= (VIS_HALF * VIS_PI)) ? (hdg - (VIS_HALF * VIS_PI)) : (hdg + (VIS_HALF * VIS_PI));
    }
    o->n = ((azos_f32)m->gi + x) * VIS_MAP_CELL_M;
    o->e = ((azos_f32)m->gj + y) * VIS_MAP_CELL_M;
    o->half_len = VIS_HALF * la * VIS_MAP_CELL_M;
    o->half_wid = VIS_HALF * lb * VIS_MAP_CELL_M;
    o->hdg = hdg;
    o->top = (azos_f32)g->top * VIS_ALT_LSB_M;
    o->conf = (azos_u8)((g->ev * VIS_PERCENT) / (g->cells * VIS_EV_MAX));
    o->flags = g->flags;
    o->cells = (g->cells > VIS_CELLS_MAX) ? (azos_u16)VIS_CELLS_MAX : (azos_u16)g->cells;
    o->id = 0u;
    o->age = 0u;
    dn = o->n - m->ac_n;
    de = o->e - m->ac_e;
    dist = sqrtf((dn * dn) + (de * de)) - o->half_len;
    o->range = (dist > 0.0f) ? dist : 0.0f;
    o->pos.lat = vis_geo_code(m->anchor.lat, o->n / m->kn);
    o->pos.lon = vis_geo_code(m->anchor.lon, o->e / m->ke);
}

/**
 * @brief Give the obstacles their identities.
 *
 * @llr LLR-VIS-MAP-013 identify shall give every obstacle, those of the most cells first (the
 *      nearer first among equals), the identity of the
 *      nearest obstacle of the picture before that no other obstacle has taken and whose centre
 *      is within the larger of the two half lengths plus VIS_ID_GATE_M of its own, with that
 *      obstacle's age plus 1 (not above VIS_AGE_MAX); and otherwise the next identity after the
 *      one given last (1 to VIS_ID_MAX, then 1 again) that no obstacle of this or of the last
 *      picture has, with the new flag and the age 1.
 * @trace HLR-VIS-031, HLR-VIS-032
 */
static void identify(vis_map_t *m)
{
    azos_bool used[VIS_OBJ_MAX];
    azos_bool done[VIS_OBJ_MAX];
    azos_u32 i, j, k, r;
    for (j = 0; j < VIS_OBJ_MAX; j++) {
        used[j] = false;
        done[j] = false;
    }
    /* The largest first: a fragment that splits off an obstacle does not take its identity. */
    for (r = 0; r < (azos_u32)m->n_obj; r++) {
        vis_obj_t *o;
        azos_f32 best = VIS_BIG;
        azos_u32 pick = VIS_OBJ_MAX;
        i = VIS_OBJ_MAX;
        for (j = 0; j < (azos_u32)m->n_obj; j++) {
            if (!done[j] && ((i >= VIS_OBJ_MAX) || (m->obj[j].cells > m->obj[i].cells))) {
                i = j;
            }
        }
        done[i] = true;
        o = &m->obj[i];
        for (j = 0; j < (azos_u32)m->n_prev; j++) {
            const vis_obj_t *p = &m->prev[j];
            azos_f32 dn = o->n - p->n;
            azos_f32 de = o->e - p->e;
            azos_f32 d = sqrtf((dn * dn) + (de * de));
            azos_f32 gate = ((o->half_len > p->half_len) ? o->half_len : p->half_len) + VIS_ID_GATE_M;
            if (!used[j] && (d <= gate) && (d < best)) {
                best = d;
                pick = j;
            }
        }
        if (pick < VIS_OBJ_MAX) {
            used[pick] = true;
            o->id = m->prev[pick].id;
            o->age = (m->prev[pick].age < (azos_u8)VIS_AGE_MAX) ? (azos_u8)(m->prev[pick].age + 1u) : (azos_u8)VIS_AGE_MAX;
        }
    }
    for (i = 0; i < (azos_u32)m->n_obj; i++) {
        vis_obj_t *o = &m->obj[i];
        for (k = 0; (o->id == 0u) && (k < ((VIS_OBJ_MAX + VIS_OBJ_MAX) + 1u)); k++) {
            azos_bool taken = false;
            m->next_id = (azos_u8)(((azos_u32)m->next_id % VIS_ID_MAX) + 1u);
            for (j = 0; j < (azos_u32)m->n_obj; j++) {
                taken = taken || (m->obj[j].id == m->next_id);
            }
            for (j = 0; j < (azos_u32)m->n_prev; j++) {
                taken = taken || (m->prev[j].id == m->next_id);
            }
            if (!taken) {
                o->id = m->next_id;
                o->age = 1u;
                o->flags = (azos_u8)(o->flags | (azos_u8)VIS_F_NEW);
            }
        }
    }
}

/**
 * @brief Take the obstacles out of the groups.
 *
 * @llr LLR-VIS-MAP-014 vis_map_objects shall keep the obstacles of the picture before, then make
 *      the box of every group with cells and keep the VIS_OBJ_MAX nearest (smallest range), in
 *      order of range, setting more when a group is left out, and give them their identities.
 * @trace HLR-VIS-031
 */
void vis_map_objects(vis_map_t *m)
{
    azos_u32 l, i;
    m->n_prev = m->n_obj;
    for (i = 0; i < (azos_u32)m->n_obj; i++) {
        m->prev[i] = m->obj[i];
    }
    m->n_obj = 0u;
    for (l = 1u; l <= (azos_u32)m->n_labels; l++) {
        if (m->group[l].cells > 0u) {
            vis_obj_t o;
            azos_u32 at = m->n_obj;
            box(m, &m->group[l], &o);
            while ((at > 0u) && (o.range < m->obj[at - 1u].range)) {
                at--;
            }
            if (at >= VIS_OBJ_MAX) {
                m->more = true;
            } else {
                azos_u32 last = (azos_u32)m->n_obj;
                if (last >= VIS_OBJ_MAX) {
                    last = VIS_OBJ_MAX - 1u;
                    m->more = true;
                } else {
                    m->n_obj++;
                }
                for (i = last; i > at; i--) {
                    m->obj[i] = m->obj[i - 1u];
                }
                m->obj[at] = o;
            }
        }
    }
    identify(m);
}
