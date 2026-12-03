/**
 * @file vis_lidar.c
 * @brief The obstacle lidar's scans, from echoes to sightings (see vis_lidar.h). Every constant is
 *        in vis_params.h.
 */
#include <math.h>
#include <string.h>

#include "vis_lidar.h"

/**
 * @brief Take a calibration record of the lidar.
 *
 * @llr LLR-VIS-LID-001 vis_lid_init shall accept the calibration (ok true, returned) only when its
 *      columns and rows are HAL_VIS_LID_COLS and HAL_VIS_LID_ROWS, its step and VIS_LID_STEP_MIN
 *      are not more than the step and it is not more than VIS_LID_STEP_MAX, its reference range
 *      and reflectance are above 0 and its background rise is not below 0; then keep it, set the
 *      axes to the as-built lidar axes in body axes (vis_sensor_axes with its tilt and rotation)
 *      and, per column c and row r, the sine and cosine of the azimuth (c - (cols - 1) / 2) step
 *      and of the elevation ((rows - 1) / 2 - r) step. Otherwise ok shall be false.
 * @trace HLR-VIS-050
 */
azos_bool vis_lid_init(vis_lidar_t *l, const hal_vis_lid_cal_t *cal)
{
    azos_bool ok = ((azos_u32)cal->cols == HAL_VIS_LID_COLS) && ((azos_u32)cal->rows == HAL_VIS_LID_ROWS) &&
                   (cal->step >= VIS_LID_STEP_MIN) && (cal->step <= VIS_LID_STEP_MAX) && (cal->r0 > 0.0f) &&
                   (cal->rho_ref > 0.0f) && (cal->bg_k >= 0.0f);
    azos_u32 i;
    l->ok = AZOS_FALSE;
    if (ok) {
        l->cal = *cal;
        vis_sensor_axes(cal->tilt, cal->rot, &l->axes);
        for (i = 0u; i < HAL_VIS_LID_COLS; i++) {
            azos_f32 a = ((azos_f32)i - (((azos_f32)HAL_VIS_LID_COLS - 1.0f) * VIS_HALF)) * cal->step;
            l->sa[i] = sinf(a);
            l->ca[i] = cosf(a);
        }
        for (i = 0u; i < HAL_VIS_LID_ROWS; i++) {
            azos_f32 e = ((((azos_f32)HAL_VIS_LID_ROWS - 1.0f) * VIS_HALF) - (azos_f32)i) * cal->step;
            l->se[i] = sinf(e);
            l->ce[i] = cosf(e);
        }
        l->ok = AZOS_TRUE;
    }
    return l->ok;
}

/**
 * @brief Start the work on a scan.
 *
 * @llr LLR-VIS-LID-002 vis_lid_begin shall copy the scan's beams, clear the classes and the
 *      counts, keep the height, and set the turn from lidar axes to level axes to (level from
 *      body) times the lidar axes, the level from body rotation being that of the roll phi and
 *      the pitch theta only (as vis_view_set), and the lidar's optical centre in level axes to
 *      that rotation of its place in body axes.
 * @trace HLR-VIS-051, HLR-VIS-052
 */
void vis_lid_begin(vis_lidar_t *l, const hal_vis_beam_t *beam, azos_f32 phi, azos_f32 theta, azos_f32 height)
{
    azos_f32 sf = sinf(phi);
    azos_f32 cf = cosf(phi);
    azos_f32 st = sinf(theta);
    azos_f32 ct = cosf(theta);
    vis_mat_t lb;
    azos_u32 i, j, k;
    (void)memcpy(l->beam, beam, sizeof(l->beam));
    (void)memset(l->cls, 0, sizeof(l->cls));
    (void)memset(&l->st, 0, sizeof(l->st));
    l->height = height;
    lb.m[VIS_AX_X][VIS_AX_X] = ct;
    lb.m[VIS_AX_X][VIS_AX_Y] = sf * st;
    lb.m[VIS_AX_X][VIS_AX_Z] = cf * st;
    lb.m[VIS_AX_Y][VIS_AX_X] = 0.0f;
    lb.m[VIS_AX_Y][VIS_AX_Y] = cf;
    lb.m[VIS_AX_Y][VIS_AX_Z] = -sf;
    lb.m[VIS_AX_Z][VIS_AX_X] = -st;
    lb.m[VIS_AX_Z][VIS_AX_Y] = sf * ct;
    lb.m[VIS_AX_Z][VIS_AX_Z] = cf * ct;
    for (i = 0u; i < VIS_AXES; i++) {
        l->org[i] = 0.0f;
        for (j = 0u; j < VIS_AXES; j++) {
            azos_f32 s = 0.0f;
            for (k = 0u; k < VIS_AXES; k++) {
                s += lb.m[i][k] * l->axes.m[k][j];
            }
            l->lv.m[i][j] = s;
            l->org[i] += lb.m[i][j] * l->cal.pos[j];
        }
    }
}

/**
 * @brief Where an echo is.
 *
 * @llr LLR-VIS-LID-003 echo_place shall set p to the lidar's optical centre in level axes plus the
 *      range (the code times HAL_VIS_LID_LSB_M) along the beam of row r and column c turned to
 *      level axes, the beam being (sin a cos e, -sin e, cos a cos e) in lidar axes, and return
 *      the range.
 * @trace HLR-VIS-052
 */
static azos_f32 echo_place(const vis_lidar_t *l, azos_u32 r, azos_u32 c, azos_u16 code, azos_f32 p[VIS_AXES])
{
    azos_f32 rng = (azos_f32)code * HAL_VIS_LID_LSB_M;
    azos_f32 d[VIS_AXES];
    azos_u32 i;
    d[VIS_AX_X] = l->sa[c] * l->ce[r];
    d[VIS_AX_Y] = -l->se[r];
    d[VIS_AX_Z] = l->ca[c] * l->ce[r];
    for (i = 0u; i < VIS_AXES; i++) {
        p[i] = l->org[i] + (rng * ((l->lv.m[i][VIS_AX_X] * d[VIS_AX_X]) + (l->lv.m[i][VIS_AX_Y] * d[VIS_AX_Y]) +
                                   (l->lv.m[i][VIS_AX_Z] * d[VIS_AX_Z])));
    }
    return rng;
}

/**
 * @brief Height above which an echo is an obstacle echo.
 *
 * @llr LLR-VIS-LID-004 obst_above shall return VIS_LID_OBST_BASE_M plus VIS_LID_OBST_REL times
 *      the range.
 * @trace HLR-VIS-052
 */
static azos_f32 obst_above(azos_f32 rng)
{
    return VIS_LID_OBST_BASE_M + (VIS_LID_OBST_REL * rng);
}

/**
 * @brief Count one beam's echoes in the scan's counts.
 *
 * @llr LLR-VIS-LID-005 count_beam shall count the beam as having an echo, as saturated when an
 *      echo is coded HAL_VIS_LID_AMP_SAT, as seeing the window when its first echo is
 *      nearer than VIS_LID_WINDOW_M, and fold the codes of both echoes into the signature
 *      (signature times VIS_LID_SIG_MUL plus the code, each, modulo 2^32).
 * @trace HLR-VIS-054
 */
static void count_beam(vis_lid_stats_t *st, const hal_vis_beam_t *b)
{
    st->echoes++;
    st->sat += ((b->first.amp == (azos_u8)HAL_VIS_LID_AMP_SAT) || (b->last.amp == (azos_u8)HAL_VIS_LID_AMP_SAT)) ? 1u : 0u;
    st->window += (((azos_f32)b->first.range * HAL_VIS_LID_LSB_M) < VIS_LID_WINDOW_M) ? 1u : 0u;
    st->sig = (st->sig * VIS_LID_SIG_MUL) + (azos_u32)b->first.range;
    st->sig = (st->sig * VIS_LID_SIG_MUL) + (azos_u32)b->last.range;
}

/**
 * @brief Distance and height of a beam's last echo.
 *
 * @llr LLR-VIS-LID-016 last_place shall, for a beam whose last echo is at least VIS_LID_WINDOW_M
 *      away, place it (echo_place), set its distance to the length of its forward and right parts,
 *      its height to the aircraft's height less its down part and its range, and return true;
 *      otherwise return false.
 * @trace HLR-VIS-052
 */
static azos_bool last_place(const vis_lidar_t *l, azos_u32 r, azos_u32 c, azos_f32 *d, azos_f32 *h, azos_f32 *rng)
{
    const hal_vis_beam_t *b = &l->beam[(r * HAL_VIS_LID_COLS) + c];
    azos_bool ok = ((azos_f32)b->last.range * HAL_VIS_LID_LSB_M) >= VIS_LID_WINDOW_M;
    if (ok) {
        azos_f32 p[VIS_AXES];
        *rng = echo_place(l, r, c, b->last.range, p);
        *d = sqrtf((p[VIS_AX_X] * p[VIS_AX_X]) + (p[VIS_AX_Y] * p[VIS_AX_Y]));
        *h = l->height - p[VIS_AX_Z];
    }
    return ok;
}

/**
 * @brief The next placed last echo up a column, past beams without one.
 *
 * @llr LLR-VIS-LID-017 next_up shall return the first of the rows r - 1 to r - 1 -
 *      VIS_LID_RUN_GAP (those in the scan) whose beam in column c has a placed last echo
 *      (last_place), giving its distance and height, and false when none has.
 * @trace HLR-VIS-052
 */
static azos_bool next_up(const vis_lidar_t *l, azos_u32 r, azos_u32 c, azos_f32 *d, azos_f32 *h)
{
    azos_bool ok = AZOS_FALSE;
    azos_u32 k;
    azos_f32 rng = 0.0f;
    for (k = 1u; (k <= (1u + (azos_u32)VIS_LID_RUN_GAP)) && (k <= r) && !ok; k++) {
        ok = last_place(l, r - k, c, d, h, &rng);
    }
    return ok;
}

/**
 * @brief The ground and the obstacle echoes of some columns.
 *
 * @llr LLR-VIS-LID-006 vis_lid_ground_cols shall, for the columns c0 to c0 + n - 1 (those inside
 *      the scan), go up each column from its lowest beam, the column's ground starting at the
 *      aircraft (distance 0, height 0) with none found. A beam whose last echo is placed
 *      (last_place) shall be counted (count_beam). That echo shall be ground when: with ground
 *      found, it is farther than the column's ground and above it by not more than VIS_LID_SLOPE
 *      times the distance between them plus VIS_LID_GND_TOL_M; with none found, it is above the
 *      ground under the aircraft by not more than VIS_LID_GND_FIRST times its distance plus
 *      VIS_LID_GND_TOL_M; or, either way, the next beam up the column with a placed last echo
 *      (looking past up to VIS_LID_RUN_GAP beams without one, next_up, when this echo is at least
 *      VIS_LID_RAIN_M away: nearer, where rain's drops give echoes, only the beam next above is
 *      taken) has it at least VIS_LID_GND_RUN_M farther and above this one by not more than
 *      VIS_LID_SLOPE times the distance between them (the surface goes away from the lidar). A
 *      ground echo becomes the column's ground. An echo not ground and more than obst_above its
 *      range above the column's ground shall be an obstacle echo (VIS_LC_LAST). A first echo at
 *      least VIS_LID_WINDOW_M away and more than VIS_LID_DUAL_M nearer than the last shall be
 *      placed and be an obstacle echo (VIS_LC_FIRST) on the same rule. Beams with a first echo
 *      only nearer than VIS_LID_WINDOW_M shall still be counted. Every obstacle echo and every
 *      ground echo shall be counted.
 * @trace HLR-VIS-052
 */
void vis_lid_ground_cols(vis_lidar_t *l, azos_u16 c0, azos_u16 n)
{
    azos_u32 end = (azos_u32)c0 + (azos_u32)n;
    azos_u16 win = (azos_u16)(VIS_LID_WINDOW_M / HAL_VIS_LID_LSB_M);
    azos_u16 dual = (azos_u16)(VIS_LID_DUAL_M / HAL_VIS_LID_LSB_M);
    azos_u32 c, k;
    end = (end > HAL_VIS_LID_COLS) ? HAL_VIS_LID_COLS : end;
    for (c = c0; c < end; c++) {
        azos_f32 g_d = 0.0f;
        azos_f32 g_h = 0.0f;
        azos_bool have = AZOS_FALSE;
        azos_f32 d = 0.0f;
        azos_f32 h = 0.0f;
        azos_f32 rng = 0.0f;
        azos_bool ok = last_place(l, HAL_VIS_LID_ROWS - 1u, c, &d, &h, &rng);
        for (k = 0u; k < HAL_VIS_LID_ROWS; k++) {
            azos_u32 r = HAL_VIS_LID_ROWS - 1u - k;
            azos_u32 idx = (r * HAL_VIS_LID_COLS) + c;
            const hal_vis_beam_t *b = &l->beam[idx];
            azos_f32 nd = 0.0f;
            azos_f32 nh = 0.0f;
            azos_f32 nr = 0.0f;
            azos_bool nok = (r > 0u) && last_place(l, r - 1u, c, &nd, &nh, &nr);
            azos_u8 cls = 0u;
            if (ok) {
                azos_f32 ud = nd;
                azos_f32 uh = nh;
                azos_bool uok = nok || ((rng >= VIS_LID_RAIN_M) && next_up(l, r, c, &ud, &uh));
                azos_bool run = uok && ((ud - d) >= VIS_LID_GND_RUN_M) && ((uh - h) <= (VIS_LID_SLOPE * (ud - d)));
                azos_bool ground = have ? ((d > g_d) && ((h - g_h) <= ((VIS_LID_SLOPE * (d - g_d)) + VIS_LID_GND_TOL_M)))
                                        : (h <= ((VIS_LID_GND_FIRST * d) + VIS_LID_GND_TOL_M));
                count_beam(&l->st, b);
                cls = (azos_u8)VIS_LC_ECHO;
                if (ground || run) {
                    g_d = d;
                    g_h = h;
                    have = AZOS_TRUE;
                    cls = (azos_u8)(cls | (azos_u8)VIS_LC_GROUND);
                    l->st.ground++;
                } else if ((h - g_h) > obst_above(rng)) {
                    cls = (azos_u8)(cls | (azos_u8)VIS_LC_LAST);
                    l->st.obst++;
                } else {
                    /* rough ground or clutter: too low to be an obstacle */
                }
                if ((b->first.range >= win) && (((azos_u32)b->first.range + (azos_u32)dual) < (azos_u32)b->last.range)) {
                    azos_f32 p[VIS_AXES];
                    azos_f32 fr = echo_place(l, r, c, b->first.range, p);
                    if (((l->height - p[VIS_AX_Z]) - g_h) > obst_above(fr)) {
                        cls = (azos_u8)(cls | (azos_u8)VIS_LC_FIRST);
                        l->st.obst++;
                    }
                }
            } else if (b->first.range != 0u) {
                count_beam(&l->st, b);
            } else {
                /* no echo */
            }
            l->cls[idx] = cls;
            ok = nok;
            d = nd;
            h = nh;
            rng = nr;
        }
    }
}

/**
 * @brief Does a beam have an obstacle echo at about a range?
 *
 * @llr LLR-VIS-LID-007 near_obst shall return true when the beam at row r and column c is inside
 *      the scan and has an obstacle echo (VIS_LC_FIRST: its first, VIS_LC_LAST: its last) whose
 *      code differs from the given one by not more than tol.
 * @trace HLR-VIS-053
 */
static azos_bool near_obst(const vis_lidar_t *l, azos_s32 r, azos_s32 c, azos_u16 code, azos_u16 tol)
{
    azos_bool hit = AZOS_FALSE;
    if ((r >= 0) && (r < (azos_s32)HAL_VIS_LID_ROWS) && (c >= 0) && (c < (azos_s32)HAL_VIS_LID_COLS)) {
        azos_u32 idx = ((azos_u32)r * HAL_VIS_LID_COLS) + (azos_u32)c;
        azos_u8 cls = l->cls[idx];
        azos_s32 df = (azos_s32)l->beam[idx].first.range - (azos_s32)code;
        azos_s32 dl = (azos_s32)l->beam[idx].last.range - (azos_s32)code;
        hit = (((cls & (azos_u8)VIS_LC_FIRST) != 0u) && (df <= (azos_s32)tol) && (-df <= (azos_s32)tol)) ||
              (((cls & (azos_u8)VIS_LC_LAST) != 0u) && (dl <= (azos_s32)tol) && (-dl <= (azos_s32)tol));
    }
    return hit;
}

/**
 * @brief Do the neighbours of an obstacle echo agree?
 *
 * @llr LLR-VIS-LID-008 agreed shall count the eight beams round the beam at row r and column c
 *      that have an obstacle echo within VIS_LID_NB_BASE_M plus VIS_LID_NB_REL times the range of
 *      the code (near_obst) and return true when they are at least VIS_LID_NB_NEAR_N for a range
 *      below VIS_LID_NB_NEAR_M, VIS_LID_NB_FAR_N otherwise.
 * @trace HLR-VIS-053
 */
static azos_bool agreed(const vis_lidar_t *l, azos_u32 r, azos_u32 c, azos_u16 code)
{
    azos_f32 rng = (azos_f32)code * HAL_VIS_LID_LSB_M;
    azos_u16 tol = (azos_u16)((VIS_LID_NB_BASE_M + (VIS_LID_NB_REL * rng)) / HAL_VIS_LID_LSB_M);
    azos_u32 need = (rng < VIS_LID_NB_NEAR_M) ? VIS_LID_NB_NEAR_N : VIS_LID_NB_FAR_N;
    azos_u32 got = 0u;
    azos_s32 dr, dc;
    for (dr = -1; dr <= 1; dr++) {
        for (dc = -1; dc <= 1; dc++) {
            if (((dr != 0) || (dc != 0)) && near_obst(l, (azos_s32)r + dr, (azos_s32)c + dc, code, tol)) {
                got++;
            }
        }
    }
    return got >= need;
}

/**
 * @brief Level column of a place ahead.
 *
 * @llr LLR-VIS-LID-009 level_col shall return the level column of the place (VIS_UC + VIS_F_PX
 *      right / forward, rounded) when it is at least VIS_Z_MIN_M ahead and that column is in the
 *      table, VIS_UW otherwise.
 * @trace HLR-VIS-053
 */
static azos_u32 level_col(const azos_f32 p[VIS_AXES])
{
    azos_u32 u = VIS_UW;
    if (p[VIS_AX_X] > VIS_Z_MIN_M) {
        azos_f32 uf = VIS_UC + ((VIS_F_PX * p[VIS_AX_Y]) / p[VIS_AX_X]) + VIS_HALF;
        u = ((uf >= 0.0f) && (uf < (azos_f32)VIS_UW)) ? (azos_u32)uf : VIS_UW;
    }
    return u;
}

/**
 * @brief Add one kept obstacle echo to the map.
 *
 * @llr LLR-VIS-LID-010 sight_echo shall add the echo to the map at the aircraft's place plus the
 *      echo's place turned from level axes to north and east by the heading, VIS_LID_SHADOW_HALF_M
 *      farther along the line from the aircraft to it, with the sigma VIS_LID_SHADOW_HALF_M plus
 *      VIS_LID_SIGMA_M (the echo and the space hidden behind it), its top above mean sea level (the
 *      aircraft's altitude less its down part) and open when it is in the top row (vis_map_sight);
 *      and, when its level column is in the table, lower that column's nearest sighting to its
 *      forward distance (taking it when the column had none) with the sigma VIS_LID_SIGMA_M.
 * @trace HLR-VIS-053
 */
static void sight_echo(vis_map_t *map, const vis_lid_out_t *out, const azos_f32 p[VIS_AXES], azos_u32 r)
{
    azos_f32 dn = (p[VIS_AX_X] * out->cpsi) - (p[VIS_AX_Y] * out->spsi);
    azos_f32 de = (p[VIS_AX_X] * out->spsi) + (p[VIS_AX_Y] * out->cpsi);
    azos_f32 len = sqrtf((dn * dn) + (de * de));
    azos_u32 u = level_col(p);
    if (len > 0.0f) {
        azos_f32 un = dn / len;
        azos_f32 ue = de / len;
        vis_map_sight(map, map->ac_n + dn + (un * VIS_LID_SHADOW_HALF_M), map->ac_e + de + (ue * VIS_LID_SHADOW_HALF_M), un, ue,
                      VIS_LID_SHADOW_HALF_M + VIS_LID_SIGMA_M, out->alt - p[VIS_AX_Z], r == 0u);
    }
    if ((u < VIS_UW) && ((out->nearest[u] <= 0.0f) || (p[VIS_AX_X] < out->nearest[u]))) {
        out->nearest[u] = p[VIS_AX_X];
        out->sigma[u] = VIS_LID_SIGMA_M;
    }
}

/**
 * @brief Keep or leave out one obstacle echo.
 *
 * @llr LLR-VIS-LID-014 sight_one shall place the echo of the code (echo_place) and, when its
 *      neighbours agree (agreed), mark the beam VIS_LC_KEPT, count it and add it to the map
 *      (sight_echo); otherwise count it as isolated when it is nearer than VIS_LID_RAIN_M.
 * @trace HLR-VIS-053
 */
static void sight_one(vis_lidar_t *l, azos_u32 r, azos_u32 c, azos_u16 code, vis_map_t *map, const vis_lid_out_t *out)
{
    azos_u32 idx = (r * HAL_VIS_LID_COLS) + c;
    azos_f32 p[VIS_AXES];
    azos_f32 rng = echo_place(l, r, c, code, p);
    if (agreed(l, r, c, code)) {
        l->cls[idx] = (azos_u8)(l->cls[idx] | (azos_u8)VIS_LC_KEPT);
        l->st.kept++;
        sight_echo(map, out, p, r);
    } else if (rng < VIS_LID_RAIN_M) {
        l->st.isolated++;
    } else {
        /* a single far echo: left out */
    }
}

/**
 * @brief The sightings of some columns.
 *
 * @llr LLR-VIS-LID-011 vis_lid_sight_cols shall, for the columns c0 to c0 + n - 1 (those inside
 *      the scan), from the top row down: mark as seen the level column (level_col) of the last
 *      echo of every beam with an echo (VIS_LC_ECHO); and take each obstacle echo of the beam,
 *      the first (VIS_LC_FIRST) then the last (VIS_LC_LAST), to the map or leave it out
 *      (sight_one).
 * @trace HLR-VIS-053
 */
void vis_lid_sight_cols(vis_lidar_t *l, azos_u16 c0, azos_u16 n, vis_map_t *map, const vis_lid_out_t *out)
{
    azos_u32 end = (azos_u32)c0 + (azos_u32)n;
    azos_u32 c, r;
    end = (end > HAL_VIS_LID_COLS) ? HAL_VIS_LID_COLS : end;
    for (c = c0; c < end; c++) {
        for (r = 0u; r < HAL_VIS_LID_ROWS; r++) {
            azos_u32 idx = (r * HAL_VIS_LID_COLS) + c;
            const hal_vis_beam_t *b = &l->beam[idx];
            azos_u8 cls = l->cls[idx];
            if ((cls & (azos_u8)VIS_LC_ECHO) != 0u) {
                azos_f32 p[VIS_AXES];
                azos_u32 u;
                (void)echo_place(l, r, c, b->last.range, p);
                u = level_col(p);
                if (u < VIS_UW) {
                    out->seen[u] = 1u;
                }
            }
            if ((cls & (azos_u8)VIS_LC_FIRST) != 0u) {
                sight_one(l, r, c, b->first.range, map, out);
            }
            if ((cls & (azos_u8)VIS_LC_LAST) != 0u) {
                sight_one(l, r, c, b->last.range, map, out);
            }
        }
    }
}

/**
 * @brief The scan's own check, from its counts.
 *
 * @llr LLR-VIS-LID-015 vis_lid_check shall return VIS_LCHK_FROZEN when the scan has at least
 *      VIS_LID_ECHO_MIN beams with an echo, a scan was checked before and the signatures are the
 *      same; VIS_LCHK_BLOOM when the beams with a saturated echo are more than VIS_LID_SAT_SHARE
 *      of the beams with an echo (and there is one); and VIS_LCHK_BLIND when the beams seeing the
 *      window are more than VIS_LID_BLIND_SHARE of the beams of the scan.
 * @trace HLR-VIS-054
 */
azos_u8 vis_lid_check(const vis_lid_stats_t *st, azos_bool have_prev, azos_u32 prev_sig)
{
    azos_u8 bits = 0u;
    if ((st->echoes >= VIS_LID_ECHO_MIN) && have_prev && (st->sig == prev_sig)) {
        bits = (azos_u8)(bits | (azos_u8)VIS_LCHK_FROZEN);
    }
    if ((st->echoes > 0u) && ((azos_f32)st->sat > (VIS_LID_SAT_SHARE * (azos_f32)st->echoes))) {
        bits = (azos_u8)(bits | (azos_u8)VIS_LCHK_BLOOM);
    }
    if ((azos_f32)st->window > (VIS_LID_BLIND_SHARE * (azos_f32)HAL_VIS_LID_BEAMS)) {
        bits = (azos_u8)(bits | (azos_u8)VIS_LCHK_BLIND);
    }
    return bits;
}

/**
 * @brief Echo of the reference wire against the detection threshold.
 *
 * @llr LLR-VIS-LID-012 wire_margin shall return the power of the reference wire's echo at the
 *      range rng (its reflectance VIS_REACH_WIRE_RHO times the share of the beam it covers, its
 *      diameter VIS_REACH_WIRE_DIA_M over the step times the range, not above 1, over the range
 *      squared, times exp(-2 sigma rng)) less the threshold (the calibration's reference
 *      reflectance over its reference range squared, times 1 plus its background rise times bg).
 * @trace HLR-VIS-055
 */
static azos_f32 wire_margin(const hal_vis_lid_cal_t *cal, azos_f32 sigma, azos_f32 bg, azos_f32 rng)
{
    azos_f32 f = VIS_REACH_WIRE_DIA_M / (cal->step * rng);
    azos_f32 p = (VIS_REACH_WIRE_RHO * ((f > 1.0f) ? 1.0f : f) / (rng * rng)) * expf(-(sigma + sigma) * rng);
    azos_f32 thr = (cal->rho_ref / (cal->r0 * cal->r0)) * (1.0f + (cal->bg_k * bg));
    return p - thr;
}

/**
 * @brief How far the lidar sees the reference wire.
 *
 * @llr LLR-VIS-LID-013 vis_lid_reach shall return the range at which the reference wire's echo
 *      falls to the detection threshold (wire_margin 0), found by VIS_REACH_ITER halvings of the
 *      interval from VIS_LID_WINDOW_M to the calibration's reference range, the sigma and the
 *      background taken as not below 0: the lower end of the last interval; the reference range
 *      when the margin there is not below 0; and 0 when the margin at VIS_LID_WINDOW_M is below 0.
 * @trace HLR-VIS-055
 */
azos_f32 vis_lid_reach(const hal_vis_lid_cal_t *cal, azos_f32 sigma, azos_f32 bg)
{
    azos_f32 s = (sigma > 0.0f) ? sigma : 0.0f;
    azos_f32 b = (bg > 0.0f) ? bg : 0.0f;
    azos_f32 lo = VIS_LID_WINDOW_M;
    azos_f32 hi = cal->r0;
    azos_f32 reach = lo;
    azos_u32 i;
    if (wire_margin(cal, s, b, lo) < 0.0f) {
        reach = 0.0f;
    } else if (wire_margin(cal, s, b, hi) >= 0.0f) {
        reach = hi;
    } else {
        for (i = 0u; i < VIS_REACH_ITER; i++) {
            azos_f32 mid = (lo + hi) * VIS_HALF;
            if (wire_margin(cal, s, b, mid) >= 0.0f) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        reach = lo;
    }
    return reach;
}
