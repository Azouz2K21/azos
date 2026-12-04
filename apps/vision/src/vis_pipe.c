/**
 * @file vis_pipe.c
 * @brief The work on one pair of pictures, in releases of bounded work (see vis_pipe.h).
 *        Every constant is in vis_params.h.
 */
#include <math.h>

#include "vis_pipe.h"

/** Disparities searched and smallest disparity taken (px of the full size), per picture size. */
static const azos_u16 lv_nd[VIS_LEVELS] = VIS_LV_ND;
static const azos_s32 lv_dmin[VIS_LEVELS] = VIS_LV_DMIN;
/** Rows matched in one release, per picture size. */
static const azos_u16 lv_rows[VIS_LEVELS] = VIS_Q_MATCH;

/**
 * @brief Set the pipeline up.
 *
 * @llr LLR-VIS-PIP-001 vis_pipe_init shall build the rectification data from the two
 *      calibrations, reset the map, leave no picture in work, forget the previous pictures and
 *      scans and the checks and outcome of the last one, take the lidar as not fitted (until
 *      vis_pipe_lidar), and return whether the calibrations were accepted.
 * @trace HLR-VIS-010
 */
azos_bool vis_pipe_init(vis_pipe_t *p, const hal_vis_calib_t calib[HAL_VIS_EYES])
{
    azos_bool ok = vis_rect_build(&p->rect, calib);
    vis_map_reset(&p->map);
    p->stage = (azos_u8)VIS_ST_IDLE;
    p->level = 0u;
    p->at = 0u;
    p->units = 0u;
    p->units_last = 0u;
    p->sightings = 0u;
    p->floating = 0u;
    p->mapped = false;
    p->fix.valid = false;
    p->have_prev = false;
    p->cam[HAL_VIS_LEFT] = 0u;
    p->cam[HAL_VIS_RIGHT] = 0u;
    p->outcome = (azos_u8)VIS_OUT_NONE;
    vis_align_clear(&p->align);
    p->lid.ok = false;
    p->pair = false;
    p->cams = false;
    p->cams_done = false;
    p->aligned = false;
    p->scan = false;
    p->lid_trust = false;
    p->lid_use = false;
    p->lchk_done = false;
    p->lchk = 0u;
    p->cam_out = (azos_u8)VIS_OUT_NONE;
    p->lid_have_prev = false;
    p->lid_prev_sig = 0u;
    return ok;
}

/**
 * @brief Fit the obstacle lidar.
 *
 * @llr LLR-VIS-PIP-013 vis_pipe_lidar shall take the lidar's calibration (vis_lid_init), forget
 *      the previous scans, and return whether it was accepted.
 * @trace HLR-VIS-050
 */
azos_bool vis_pipe_lidar(vis_pipe_t *p, const hal_vis_lid_cal_t *cal)
{
    p->lid_have_prev = false;
    return vis_lid_init(&p->lid, cal);
}

/**
 * @brief Start the work on a pair of pictures (the cameras alone).
 *
 * @llr LLR-VIS-PIP-002 vis_pipe_start shall start the work on the two pictures, without a scan,
 *      the cameras used (vis_pipe_start_with).
 * @trace HLR-VIS-002
 */
void vis_pipe_start(vis_pipe_t *p, const azos_u8 *left, const azos_u8 *right, const vis_fix_t *fix)
{
    vis_pipe_start_with(p, left, right, NULL, true, false, fix);
}

/**
 * @brief Start the work on an exposure: a camera pair, a lidar scan or both.
 *
 * @llr LLR-VIS-PIP-014 vis_pipe_start_with shall take the exposure as having a pair when both
 *      pictures are given and the rectification data is valid, and a scan when it is given and
 *      the lidar's calibration was accepted; with neither it shall do nothing. Otherwise it shall
 *      keep the aircraft's fix at the exposure; match the pair when it has one and the cameras
 *      are to be used or it has no scan; take the scan's echoes to the map only when the lidar
 *      is trusted; clear the measures, checks, counts and the level columns' seen marks and
 *      nearest sightings of the exposure; start the scan's work (vis_lid_begin with the fix's
 *      roll, pitch and height) when it has one; and set the stage to the first at row 0:
 *      rectify when it has a pair, else the lidar's ground.
 * @trace HLR-VIS-002, HLR-VIS-051, HLR-VIS-057
 */
void vis_pipe_start_with(vis_pipe_t *p, const azos_u8 *left, const azos_u8 *right, const hal_vis_beam_t *scan,
                         azos_bool use_cams, azos_bool lid_trust, const vis_fix_t *fix)
{
    azos_bool pair = p->rect.ok && (left != NULL) && (right != NULL);
    azos_bool has_scan = p->lid.ok && (scan != NULL);
    if (pair || has_scan) {
        azos_u32 e;
        p->src[HAL_VIS_LEFT] = left;
        p->src[HAL_VIS_RIGHT] = right;
        p->fix = *fix;
        for (e = 0; e < HAL_VIS_EYES; e++) {
            vis_pic_clear(&p->pic[e]);
            p->cam[e] = 0u;
        }
        for (e = 0; e < VIS_UW; e++) {
            p->seen[e] = 0u;
            p->nearest[e] = 0.0f;
            p->nsig[e] = 0.0f;
        }
        vis_align_clear(&p->align);
        p->pair = pair;
        p->cams = pair && (use_cams || !has_scan);
        p->cams_done = false;
        p->aligned = false;
        p->scan = has_scan;
        p->lid_trust = has_scan && lid_trust;
        p->lid_use = false;
        p->lchk_done = false;
        p->lchk = 0u;
        p->cam_out = (azos_u8)VIS_OUT_NONE;
        if (has_scan) {
            vis_lid_begin(&p->lid, scan, fix->phi, fix->theta, fix->height);
        }
        p->stage = pair ? (azos_u8)VIS_ST_RECT : (azos_u8)VIS_ST_LGND;
        p->level = 0u;
        p->at = 0u;
        p->units = 0u;
        p->sightings = 0u;
        p->floating = 0u;
        p->mapped = false;
    }
}

/**
 * @brief Where the work goes when the cameras' part stops or is not used.
 *
 * @llr LLR-VIS-PIP-015 cams_stop shall keep why the cameras' part stopped (VIS_OUT_NONE: they were
 *      not used) and return the lidar's ground stage when the exposure has a scan; otherwise end
 *      the picture with that outcome (VIS_OUT_CAMERA when none) and return the idle stage.
 * @trace HLR-VIS-051, HLR-VIS-057
 */
static azos_u8 cams_stop(vis_pipe_t *p, azos_u8 why)
{
    azos_u8 next = (azos_u8)VIS_ST_LGND;
    p->cam_out = why;
    if (!p->scan) {
        next = (azos_u8)VIS_ST_IDLE;
        p->outcome = (why == (azos_u8)VIS_OUT_NONE) ? (azos_u8)VIS_OUT_CAMERA : why;
    }
    return next;
}

/**
 * @brief Where the work goes after the lidar's ground stage.
 *
 * @llr LLR-VIS-PIP-016 lid_next shall check the scan (vis_lid_check against the last scan checked),
 *      keep its signature as the last, take its echoes to the map when the lidar is trusted and
 *      the check is clean, and return: the idle stage with the outcome VIS_OUT_NOFIX when the fix
 *      is not valid; the map's placing stage when the cameras' sightings or the scan's go to the
 *      map; else the idle stage with the outcome of the cameras' part (VIS_OUT_LIDAR when they
 *      did not fail).
 * @trace HLR-VIS-051, HLR-VIS-054
 */
static azos_u8 lid_next(vis_pipe_t *p)
{
    azos_u8 next = (azos_u8)VIS_ST_PLACE;
    p->lchk = vis_lid_check(&p->lid.st, p->lid_have_prev, p->lid_prev_sig);
    p->lchk_done = true;
    p->lid_prev_sig = p->lid.st.sig;
    p->lid_have_prev = true;
    p->lid_use = p->lid_trust && (p->lchk == 0u);
    if (!p->fix.valid) {
        next = (azos_u8)VIS_ST_IDLE;
        p->outcome = (azos_u8)VIS_OUT_NOFIX;
    } else if (!p->cams_done && !p->lid_use) {
        next = (azos_u8)VIS_ST_IDLE;
        p->outcome = (p->cam_out == (azos_u8)VIS_OUT_NONE) ? (azos_u8)VIS_OUT_LIDAR : p->cam_out;
    } else {
        /* place the map's window */
    }
    return next;
}

/**
 * @brief Add the lidar's kept echoes of some columns to the map.
 *
 * @llr LLR-VIS-PIP-017 lid_sight shall add the kept echoes of the scan's columns c0 to c0 + n - 1
 *      to the map (vis_lid_sight_cols) with the fix's heading and altitude and the exposure's
 *      seen marks and nearest sightings per level column.
 * @trace HLR-VIS-053
 */
static void lid_sight(vis_pipe_t *p, azos_u16 c0, azos_u16 n)
{
    vis_lid_out_t out;
    out.cpsi = cosf(p->fix.psi);
    out.spsi = sinf(p->fix.psi);
    out.alt = p->fix.alt;
    out.seen = p->seen;
    out.nearest = p->nearest;
    out.sigma = p->nsig;
    vis_lid_sight_cols(&p->lid, c0, n, &p->map, &out);
}

/**
 * @brief Prefiltered picture of a size and camera.
 *
 * @llr LLR-VIS-PIP-004 level_pic shall return the prefiltered picture of the camera at the size
 *      lv: full, half or quarter; for the camera number HAL_VIS_EYES, the left camera's
 *      edge-direction picture at that size.
 * @trace HLR-VIS-020
 */
static const azos_u8 *level_pic(const vis_pipe_t *p, azos_u32 lv, azos_u32 eye)
{
    azos_bool z = eye >= HAL_VIS_EYES;
    const azos_u8 *pic = z ? p->hz : p->pre[eye];
    if (lv == (azos_u32)VIS_LV_HALF) {
        pic = z ? p->hhz : p->hpre[eye];
    } else if (lv == (azos_u32)VIS_LV_QUARTER) {
        pic = z ? p->qhz : p->qpre[eye];
    } else {
        /* full size */
    }
    return pic;
}

/**
 * @brief Start matching at a picture size.
 *
 * @llr LLR-VIS-PIP-005 level_begin shall start the matcher on the pictures of the size lv
 *      (VIS_W and VIS_H shifted right by lv) with the complete rectangle of the rectification
 *      brought to that size (its first column and row rounded up, its last ones down) and the
 *      number of disparities of that size.
 * @trace HLR-VIS-020
 */
static void level_begin(vis_pipe_t *p, azos_u32 lv)
{
    azos_u32 add = ((azos_u32)1u << lv) - 1u;
    p->level = (azos_u8)lv;
    vis_match_begin(&p->match, (azos_u16)(VIS_W >> lv), (azos_u16)(VIS_H >> lv), (azos_u16)(((azos_u32)p->rect.x0 + add) >> lv),
                    (azos_u16)((((azos_u32)p->rect.x1 + 1u) >> lv) - 1u), (azos_u16)(((azos_u32)p->rect.y0 + add) >> lv),
                    (azos_u16)((((azos_u32)p->rect.y1 + 1u) >> lv) - 1u), lv_nd[lv]);
}

/**
 * @brief Put a matched row of a picture size into the disparity picture.
 *
 * @llr LLR-VIS-PIP-006 merge_row shall, for every pixel of the matched row y of the size lv with
 *      a disparity that, brought to the full size (times 2^lv), is at least the smallest taken
 *      at that size, write that full-size disparity to the 2^lv x 2^lv pixels of the disparity
 *      picture it covers that have none yet (a coarser size is matched first and is kept).
 * @trace HLR-VIS-020
 */
static void merge_row(vis_pipe_t *p, azos_u32 lv, azos_u32 y)
{
    azos_u32 sc = (azos_u32)1u << lv;
    azos_u32 w = VIS_W >> lv;
    azos_s32 dmin = lv_dmin[lv] * VIS_SUB;
    azos_u32 x, a, b;
    for (x = 0; x < w; x++) {
        azos_s32 v = (azos_s32)p->row[x] * (azos_s32)sc;
        if ((p->row[x] != (azos_s16)VIS_DISP_NONE) && (v >= dmin)) {
            for (a = 0; a < sc; a++) {
                azos_s16 *o = &p->disp[(((y * sc) + a) * VIS_W) + (x * sc)];
                for (b = 0; b < sc; b++) {
                    if (o[b] == (azos_s16)VIS_DISP_NONE) {
                        o[b] = (azos_s16)v;
                    }
                }
            }
        }
    }
}

/**
 * @brief The smaller pictures, one step at a time.
 *
 * @llr LLR-VIS-PIP-007 pyramid shall do the step at of: clear the disparity picture; make both
 *      half-size pictures; prefilter them (and make the left one's edge-direction picture); make
 *      both quarter-size pictures; prefilter them (likewise); and return true when that was the
 *      last step.
 * @trace HLR-VIS-020
 */
static azos_bool pyramid(vis_pipe_t *p, azos_u32 at)
{
    azos_u32 e, i;
    if (at == (azos_u32)VIS_PYR_CLEAR) {
        for (i = 0; i < VIS_PIX; i++) {
            p->disp[i] = (azos_s16)VIS_DISP_NONE;
        }
    }
    for (e = 0; e < HAL_VIS_EYES; e++) {
        if (at == (azos_u32)VIS_PYR_HALF) {
            vis_half_rows(p->img[e], (azos_u16)VIS_W, (azos_u16)VIS_H, 0u, (azos_u16)VIS_HH, p->half[e]);
        } else if (at == (azos_u32)VIS_PYR_HPRE) {
            vis_pre_rows(p->half[e], (azos_u16)VIS_HW, (azos_u16)VIS_HH, 0u, (azos_u16)VIS_HH, p->hpre[e]);
            if (e == (azos_u32)HAL_VIS_LEFT) {
                vis_hz_rows(p->half[e], (azos_u16)VIS_HW, (azos_u16)VIS_HH, 0u, (azos_u16)VIS_HH, p->hhz);
            }
        } else if (at == (azos_u32)VIS_PYR_QUARTER) {
            vis_half_rows(p->half[e], (azos_u16)VIS_HW, (azos_u16)VIS_HH, 0u, (azos_u16)VIS_QH, p->quar[e]);
        } else if (at == (azos_u32)VIS_PYR_QPRE) {
            vis_pre_rows(p->quar[e], (azos_u16)VIS_QW, (azos_u16)VIS_QH, 0u, (azos_u16)VIS_QH, p->qpre[e]);
            if (e == (azos_u32)HAL_VIS_LEFT) {
                vis_hz_rows(p->quar[e], (azos_u16)VIS_QW, (azos_u16)VIS_QH, 0u, (azos_u16)VIS_QH, p->qhz);
            }
        } else {
            /* the clearing step has no picture work */
        }
    }
    return at >= (azos_u32)VIS_PYR_QPRE;
}

/**
 * @brief Match the rows of one release.
 *
 * @llr LLR-VIS-PIP-008 match_rows shall match the next rows of the present size, as many as one
 *      release does at that size, and merge each into the disparity picture. When the size has
 *      no row left it shall keep the matcher's counts of that size and start the next finer
 *      size, or return true after the full size.
 * @trace HLR-VIS-020
 */
static azos_bool match_rows(vis_pipe_t *p)
{
    azos_u32 lv = p->level;
    azos_bool done = false;
    azos_bool more = true;
    azos_u32 k;
    for (k = 0; (k < (azos_u32)lv_rows[lv]) && more; k++) {
        azos_u32 y = p->match.y;
        more = vis_match_row(&p->match, level_pic(p, lv, HAL_VIS_LEFT), level_pic(p, lv, HAL_VIS_RIGHT),
                             level_pic(p, lv, HAL_VIS_EYES), p->row);
        if (more) {
            merge_row(p, lv, y);
        }
    }
    if (!more) {
        p->mstats[lv] = p->match.stats;
        if (lv == 0u) {
            done = true;
        } else {
            level_begin(p, lv - 1u);
        }
    }
    return done;
}

/**
 * @brief Add the sightings of some level columns to the map.
 *
 * @llr LLR-VIS-PIP-009 sight_cols shall, for the level columns u0 to u0 + n - 1 of the table,
 *      take the sightings of the column, nearest first. It shall refuse (and count) a sighting
 *      with no nearer sighting kept in the column as floating when its bottom is more than
 *      VIS_FLOAT_BASE_M plus VIS_FLOAT_REL times its forward distance above the higher of the
 *      ground and the height at its forward distance of the picture's lower border in that
 *      direction (cam_h less the forward distance times the largest border slope of the column
 *      and of the columns next to it; not refused when none has one): an obstacle reaches down
 *      to the ground or out of the picture. It shall note the forward
 *      distance and the sigma of the nearest kept one (0 when there is none) and the column's
 *      seen mark of the table, and add each
 *      kept one to the map at the aircraft's place plus the sighting's place
 *      turned from level axes to north and east by the heading, along the line from the
 *      aircraft to it, with its sigma, its top above mean sea level (the aircraft's altitude
 *      less its height plus the sighting's top above the ground) and its open mark; and count
 *      them.
 * @trace HLR-VIS-030
 */
static void sight_cols(vis_pipe_t *p, azos_u32 u0, azos_u32 n)
{
    azos_f32 cpsi = cosf(p->fix.psi);
    azos_f32 spsi = sinf(p->fix.psi);
    azos_f32 ground = p->fix.alt - p->fix.height;
    azos_u32 end = u0 + n;
    azos_u32 u;
    end = (end > VIS_UW) ? VIS_UW : end;
    for (u = u0; u < end; u++) {
        vis_hit_t hits[VIS_HITS_MAX];
        azos_u8 k = vis_cells_hits(&p->cells, &p->view, (azos_u16)u, hits, (azos_u8)VIS_HITS_MAX);
        azos_u8 i;
        azos_bool first = AZOS_TRUE;
        azos_f32 edge = p->cells.edge[u];
        edge = ((u > 0u) && (p->cells.edge[u - 1u] > edge)) ? p->cells.edge[u - 1u] : edge;
        edge = (((u + 1u) < VIS_UW) && (p->cells.edge[u + 1u] > edge)) ? p->cells.edge[u + 1u] : edge;
        p->nearest[u] = 0.0f;
        p->nsig[u] = 0.0f;
        p->seen[u] = p->cells.seen[u];
        for (i = 0; i < k; i++) {
            azos_f32 dn = (hits[i].fwd * cpsi) - (hits[i].right * spsi);
            azos_f32 de = (hits[i].fwd * spsi) + (hits[i].right * cpsi);
            azos_f32 len = sqrtf((dn * dn) + (de * de));
            azos_f32 h_edge = p->view.cam_h - (hits[i].fwd * edge);
            azos_f32 h_ref = (h_edge > 0.0f) ? h_edge : 0.0f;
            azos_bool floating = first && (edge > -VIS_BIG) &&
                                 (hits[i].bot > (h_ref + VIS_FLOAT_BASE_M + (VIS_FLOAT_REL * hits[i].fwd)));
            if (floating) {
                p->floating++;
            } else if (first) {
                p->nearest[u] = hits[i].fwd;
                p->nsig[u] = hits[i].sigma;
                first = AZOS_FALSE;
            } else {
                /* a farther sighting behind a kept one */
            }
            if ((len > 0.0f) && !floating) {
                vis_map_sight(&p->map, p->map.ac_n + dn, p->map.ac_e + de, dn / len, de / len, hits[i].sigma, ground + hits[i].top,
                              hits[i].open);
                p->sightings++;
            }
        }
    }
}

/**
 * @brief One release of the map stages.
 *
 * @llr LLR-VIS-PIP-010 map_rows shall do VIS_Q_MAP window rows of the present map stage from
 *      the row at: fade (with the heading, the seen marks and the nearest sightings of the
 *      exposure, both sensors', with their sigmas), label, group or extent; after the last rows of the group stage it shall work
 *      out the axes, and after the last rows of the extent stage take the obstacles out; and
 *      return true when the stage's last rows were done.
 * @trace HLR-VIS-030, HLR-VIS-031
 */
static azos_bool map_rows(vis_pipe_t *p)
{
    azos_u16 r0 = p->at;
    azos_bool last = ((azos_u32)r0 + VIS_Q_MAP) >= VIS_MAP_N;
    if (p->stage == (azos_u8)VIS_ST_FADE) {
        vis_look_t look;
        look.cpsi = cosf(p->fix.psi);
        look.spsi = sinf(p->fix.psi);
        look.seen = p->seen;
        look.nearest = p->nearest;
        look.sigma = p->nsig;
        vis_map_fade_rows(&p->map, r0, (azos_u16)VIS_Q_MAP, &look);
    } else if (p->stage == (azos_u8)VIS_ST_LABEL) {
        vis_map_label_rows(&p->map, r0, (azos_u16)VIS_Q_MAP);
    } else {
        vis_map_group_rows(&p->map, r0, (azos_u16)VIS_Q_MAP);
        if (last) {
            vis_map_objects(&p->map);
        }
    }
    return last;
}

/**
 * @brief Check the pictures once they are measured.
 *
 * @llr LLR-VIS-PIP-012 pics_ok shall set each camera's check bits (vis_pic_check against that
 *      camera's previous signature, when a pair was measured before), keep the signatures as
 *      the previous ones, and return true when neither picture has a bit set.
 * @trace HLR-VIS-011
 */
static azos_bool pics_ok(vis_pipe_t *p)
{
    azos_u32 e;
    azos_bool ok = true;
    for (e = 0; e < HAL_VIS_EYES; e++) {
        p->cam[e] = vis_pic_check(&p->pic[e], p->have_prev, p->prev_sig[e]);
        p->prev_sig[e] = p->pic[e].sig;
        ok = ok && (p->cam[e] == 0u);
    }
    p->have_prev = true;
    return ok;
}

/**
 * @brief One release of work.
 *
 * @llr LLR-VIS-PIP-011 vis_pipe_step shall return true when no picture is in work. Otherwise it
 *      shall count the release and do the work of the present stage: rectify VIS_Q_RECT rows of
 *      both pictures and measure the same rows of the pictures as they came; prefilter VIS_Q_PRE
 *      rows of both and make the same rows of the left one's edge-direction picture; check VIS_Q_ALIGN patches of the alignment; one step of the smaller
 *      pictures; the rows of one release of matching; set the view from the fix and empty the
 *      table at row 0, then place VIS_Q_PRE rows of the disparity picture; VIS_Q_LGND columns
 *      of the lidar's ground (vis_lid_ground_cols); move the map's window; VIS_Q_SIGHT level
 *      columns of the cameras' sightings; VIS_Q_LSIGHT columns of the lidar's (lid_sight); or
 *      the rows of one release of a map stage. It shall go to the next stage when the present
 *      one is finished: after the last rectified rows, prefilter when both pictures pass their
 *      check (pics_ok) and the cameras are used, else cams_stop (VIS_OUT_CAMERA when a picture
 *      failed, VIS_OUT_NONE when not used); after the last patch, cams_stop (VIS_OUT_ALIGN) when
 *      the pair is out of alignment (vis_align_bad, the alignment marked as checked), else the
 *      smaller pictures; after matching with a valid fix, the table; without one, the lidar's
 *      ground when there is a scan, else end with VIS_OUT_NOFIX; after the table (the cameras'
 *      part done), the lidar's ground when there is a scan, else the map's window; after the
 *      lidar's ground, lid_next; after the map's window, the cameras' sightings when their part
 *      is done, else the lidar's, or end with VIS_OUT_PLACE when it could not be placed; after
 *      the cameras' sightings, the lidar's when its echoes go to the map, else the fade; after
 *      the lidar's, the fade; and end with VIS_OUT_MAPPED when the last map stage is finished.
 *      A picture that ends leaves the map as it was unless it ended mapped. When the picture
 *      ends it shall keep the number of releases used, leave no picture in work and return true.
 * @trace HLR-VIS-002, HLR-VIS-011, HLR-VIS-012, HLR-VIS-051, HLR-VIS-057, HLR-VIS-059
 */
azos_bool vis_pipe_step(vis_pipe_t *p)
{
    azos_u8 next = p->stage;
    azos_u32 e;
    if (p->stage != (azos_u8)VIS_ST_IDLE) {
        p->units++;
    }
    switch (p->stage) {
    case VIS_ST_RECT:
        for (e = 0; e < HAL_VIS_EYES; e++) {
            vis_rect_rows(&p->rect, (azos_u8)e, p->src[e], p->at, (azos_u16)VIS_Q_RECT, p->img[e]);
            vis_pic_rows(&p->pic[e], p->src[e], p->at, VIS_Q_RECT);
        }
        p->at = (azos_u16)(p->at + VIS_Q_RECT);
        if ((azos_u32)p->at >= VIS_H) {
            azos_bool ok = pics_ok(p);
            next = (ok && p->cams) ? (azos_u8)VIS_ST_PRE : cams_stop(p, ok ? (azos_u8)VIS_OUT_NONE : (azos_u8)VIS_OUT_CAMERA);
        }
        break;
    case VIS_ST_PRE:
        for (e = 0; e < HAL_VIS_EYES; e++) {
            vis_pre_rows(p->img[e], (azos_u16)VIS_W, (azos_u16)VIS_H, p->at, (azos_u16)VIS_Q_PRE, p->pre[e]);
            if (e == (azos_u32)HAL_VIS_LEFT) {
                vis_hz_rows(p->img[e], (azos_u16)VIS_W, (azos_u16)VIS_H, p->at, (azos_u16)VIS_Q_PRE, p->hz);
            }
        }
        p->at = (azos_u16)(p->at + VIS_Q_PRE);
        next = ((azos_u32)p->at >= VIS_H) ? (azos_u8)VIS_ST_ALIGN : next;
        break;
    case VIS_ST_ALIGN:
        for (e = 0; (e < VIS_Q_ALIGN) && (((azos_u32)p->at + e) < VIS_AL_PATCHES); e++) {
            vis_align_patch(&p->align, p->img[HAL_VIS_LEFT], p->img[HAL_VIS_RIGHT], (azos_u32)p->at + e);
        }
        p->at = (azos_u16)(p->at + VIS_Q_ALIGN);
        if ((azos_u32)p->at >= VIS_AL_PATCHES) {
            p->aligned = true;
            next = vis_align_bad(&p->align) ? cams_stop(p, (azos_u8)VIS_OUT_ALIGN) : (azos_u8)VIS_ST_PYR;
        }
        break;
    case VIS_ST_PYR:
        if (pyramid(p, p->at)) {
            level_begin(p, VIS_LEVELS - 1u);
            next = (azos_u8)VIS_ST_MATCH;
        }
        p->at++;
        break;
    case VIS_ST_MATCH:
        if (match_rows(p)) {
            if (p->fix.valid) {
                next = (azos_u8)VIS_ST_CELLS;
            } else if (p->scan) {
                next = (azos_u8)VIS_ST_LGND;
            } else {
                next = (azos_u8)VIS_ST_IDLE;
                p->outcome = (azos_u8)VIS_OUT_NOFIX;
            }
        }
        break;
    case VIS_ST_CELLS:
        if (p->at == 0u) {
            vis_view_set(&p->view, &p->rect, p->fix.phi, p->fix.theta, p->fix.height);
            vis_cells_clear(&p->cells);
        }
        for (e = 0; (e < VIS_Q_PRE) && (((azos_u32)p->at + e) < VIS_H); e++) {
            vis_cells_row(&p->cells, &p->view, &p->disp[((azos_u32)p->at + e) * VIS_W], (azos_u16)((azos_u32)p->at + e));
        }
        p->at = (azos_u16)(p->at + VIS_Q_PRE);
        if ((azos_u32)p->at >= VIS_H) {
            p->cams_done = true;
            next = p->scan ? (azos_u8)VIS_ST_LGND : (azos_u8)VIS_ST_PLACE;
        }
        break;
    case VIS_ST_LGND:
        vis_lid_ground_cols(&p->lid, p->at, (azos_u16)VIS_Q_LGND);
        p->at = (azos_u16)(p->at + VIS_Q_LGND);
        next = ((azos_u32)p->at >= HAL_VIS_LID_COLS) ? lid_next(p) : next;
        break;
    case VIS_ST_PLACE:
        p->mapped = vis_map_place(&p->map, p->fix.pos);
        next = p->cams_done ? (azos_u8)VIS_ST_SIGHT : (azos_u8)VIS_ST_LSIGHT;
        next = p->mapped ? next : (azos_u8)VIS_ST_IDLE;
        p->outcome = p->mapped ? p->outcome : (azos_u8)VIS_OUT_PLACE;
        break;
    case VIS_ST_SIGHT:
        sight_cols(p, p->at, VIS_Q_SIGHT);
        p->at = (azos_u16)(p->at + VIS_Q_SIGHT);
        if ((azos_u32)p->at >= VIS_UW) {
            next = p->lid_use ? (azos_u8)VIS_ST_LSIGHT : (azos_u8)VIS_ST_FADE;
        }
        break;
    case VIS_ST_LSIGHT:
        lid_sight(p, p->at, (azos_u16)VIS_Q_LSIGHT);
        p->at = (azos_u16)(p->at + VIS_Q_LSIGHT);
        next = ((azos_u32)p->at >= HAL_VIS_LID_COLS) ? (azos_u8)VIS_ST_FADE : next;
        break;
    case VIS_ST_FADE:
    case VIS_ST_LABEL:
    case VIS_ST_GROUP:
        if (map_rows(p)) {
            next = (p->stage == (azos_u8)VIS_ST_GROUP) ? (azos_u8)VIS_ST_IDLE : (azos_u8)(p->stage + 1u);
            p->outcome = (next == (azos_u8)VIS_ST_IDLE) ? (azos_u8)VIS_OUT_MAPPED : p->outcome;
        } else {
            p->at = (azos_u16)(p->at + VIS_Q_MAP);
        }
        break;
    default:
        next = (azos_u8)VIS_ST_IDLE;
        break;
    }
    if (next != p->stage) {
        if (next == (azos_u8)VIS_ST_IDLE) {
            p->units_last = p->units;
        }
        p->stage = next;
        p->at = 0u;
    }
    return p->stage == (azos_u8)VIS_ST_IDLE;
}
