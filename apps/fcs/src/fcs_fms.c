/**
 * @file fcs_fms.c
 * @brief Flight management: route upload and cross-lane agreement, leg sequencing with turn
 *        anticipation, L1 lateral guidance, vertical path, speed schedule, helicopter approach to
 *        a hover, automatic landing, stabilised-approach gates, go-around and OEI.
 *
 * The lateral law is the nonlinear guidance logic of S. Park, J. Deyst and J. P. How, "A New
 * Nonlinear Guidance Logic for Trajectory Tracking", AIAA GNC Conference 2004, written from the
 * paper: lateral acceleration 2 V^2 sin(eta) / L1 toward a reference point L1 ahead on the path.
 *
 * Every constant is in fcs_fms_params.h. Every failure detected here is reported as its own
 * fault (fcs_fms_flt_t), sent to the fault management of P2 in the FCS status message.
 *
 * The legs flown are those of the path (fcs_fms_t::pt): the route itself, or the route with the
 * avoidance points of the path planner when obstacles were uploaded with it (fcs_fms_path.c).
 *
 * Positions are WGS-84 (hal_geo_t): the uploaded waypoints, the path points (fcs_fms_t::gpt), the
 * aircraft. The geometry below is plane geometry in metres in the flight frame, the frame of the
 * active path point written in the coordinates of the route (flight_frame); each step maps the
 * aircraft's position and velocity into it and the direction commands back to true north and
 * east. Leg lengths and distances to go are distances on the Earth (fcs_geo.c).
 */
#include <math.h>
#include <stddef.h>
#include <string.h>

#include "fcs_drivetrain_params.h"
#include "fcs_fms.h"
#include "fcs_internal.h"
#include "fcs_util.h"
#include "fcs_util_params.h"

/** Leg geometry of one step. */
typedef struct {
    azos_f32 bn, be;   /**< End of the leg (active waypoint or re-entry fix), m. */
    azos_f32 un, ue;   /**< Unit vector along the leg. */
    azos_f32 len;      /**< Leg length, m. */
    azos_f32 along;    /**< Along-track distance from the leg start, m. */
    azos_f32 cross;    /**< Cross-track distance, m, right of the leg positive. */
    azos_f32 togo;     /**< Along-track distance left on the leg (negative past its end), m. */
    azos_f32 d_wpt;    /**< Straight distance to the leg end, m. */
    azos_f32 d_land;   /**< Distance along the route to the landing point, m. */
    azos_f32 gs;       /**< Ground speed, m/s. */
    azos_f32 gs_along; /**< Ground speed along the leg, m/s. */
} fms_geo_t;

/**
 * @brief Report or clear one FMS fault.
 *
 * @llr LLR-FCS-FMS-001 fms_fault shall set the bit of the given fault in the FMS fault word with
 *      its detail when the fault is active, and clear the bit when it is not.
 * @trace HLR-FCS-132
 */
static void fms_fault(fcs_fms_t *f, fcs_fms_flt_t code, azos_u8 detail, azos_bool active)
{
    azos_u32 bit = (azos_u32)1u << (azos_u32)code;
    if (active) {
        f->flt.active = f->flt.active | bit;
        f->flt.detail[code] = detail;
    } else {
        f->flt.active = f->flt.active & ~bit;
    }
}

/**
 * @brief Length of a north-east vector.
 *
 * @llr LLR-FCS-FMS-002 hyp shall return sqrt(n^2 + e^2).
 * @trace HLR-FCS-125
 */
static azos_f32 hyp(azos_f32 n, azos_f32 e)
{
    return sqrtf((n * n) + (e * e));
}

/**
 * @brief Add one byte to a CRC-32.
 *
 * @llr LLR-FCS-FMS-055 crc_byte shall update a reflected CRC-32 register with one byte using the
 *      polynomial FMS_CRC_POLY, one bit at a time.
 * @trace HLR-FCS-121
 */
static azos_u32 crc_byte(azos_u32 crc, azos_u8 b)
{
    azos_u8 i;
    azos_u32 c = crc ^ (azos_u32)b;
    for (i = 0u; i < FMS_CRC_BITS; i++) {
        c = ((c & 1u) != 0u) ? ((c >> 1u) ^ FMS_CRC_POLY) : (c >> 1u);
    }
    return c;
}

/**
 * @brief Add a 32-bit word to a CRC-32, least significant byte first.
 *
 * @llr LLR-FCS-FMS-056 crc_u32 shall add the four bytes of a 32-bit word to the CRC, least
 *      significant byte first.
 * @trace HLR-FCS-121
 */
static azos_u32 crc_u32(azos_u32 crc, azos_u32 w)
{
    azos_u32 c = crc;
    azos_u32 x = w;
    azos_u8 i;
    for (i = 0u; i < FMS_U32_BYTES; i++) {
        c = crc_byte(c, (azos_u8)(x & FMS_BYTE_MASK));
        x >>= FMS_CRC_BITS;
    }
    return c;
}

/**
 * @brief Add a 16-bit word to a CRC-32, least significant byte first.
 *
 * @llr LLR-FCS-FMS-057 crc_u16 shall add the two bytes of a 16-bit word to the CRC, least
 *      significant byte first.
 * @trace HLR-FCS-121
 */
static azos_u32 crc_u16(azos_u32 crc, azos_u16 w)
{
    azos_u32 c = crc_byte(crc, (azos_u8)((azos_u32)w & FMS_BYTE_MASK));
    return crc_byte(c, (azos_u8)(((azos_u32)w >> FMS_CRC_BITS) & FMS_BYTE_MASK));
}

/**
 * @brief CRC of a route, over its serialised fields.
 *
 * @llr LLR-FCS-FMS-003 fcs_fms_route_crc shall return the CRC-32 (initial value and final
 *      exclusive-or FMS_CRC_INIT) of the serialised route: the upload number, the waypoint count
 *      (one byte), the reference point's latitude and longitude codes and its elevation, then
 *      for each used waypoint (at most HAL_ROUTE_MAX) its latitude and longitude codes, altitude,
 *      minimum safe altitude (32 bits each), speed (16 bits) and type (one byte); words least
 *      significant byte first, signed values as their two's-complement patterns. Padding and
 *      unused waypoints shall not count.
 * @trace HLR-FCS-121, HLR-FCS-252
 */
azos_u32 fcs_fms_route_crc(const hal_route_t *r)
{
    azos_u8 k;
    azos_u8 n = (r->n > HAL_ROUTE_MAX) ? (azos_u8)HAL_ROUTE_MAX : r->n;
    azos_u32 c = FMS_CRC_INIT;
    c = crc_u32(c, r->id);
    c = crc_byte(c, r->n);
    c = crc_u32(c, (azos_u32)r->ref.lat);
    c = crc_u32(c, (azos_u32)r->ref.lon);
    c = crc_u32(c, (azos_u32)r->ref_elev_cm);
    for (k = 0u; k < n; k++) {
        const hal_wpt_t *w = &r->wpt[k];
        c = crc_u32(c, (azos_u32)w->pos.lat);
        c = crc_u32(c, (azos_u32)w->pos.lon);
        c = crc_u32(c, (azos_u32)w->alt_cm);
        c = crc_u32(c, (azos_u32)w->msa_cm);
        c = crc_u16(c, w->spd_cms);
        c = crc_byte(c, w->type);
    }
    return c ^ FMS_CRC_INIT;
}

/**
 * @brief Distance between two positions.
 *
 * @llr LLR-FCS-FMS-250 geo_dist shall return the length of the great circle from the first
 *      position to the second (fcs_geo_delta).
 * @trace HLR-FCS-251
 */
static azos_f32 geo_dist(hal_geo_t a, hal_geo_t b)
{
    azos_f32 dn;
    azos_f32 de;
    fcs_geo_delta(a, b, &dn, &de);
    return hyp(dn, de);
}

/**
 * @brief Whether a waypoint's values can be flown.
 *
 * @llr LLR-FCS-FMS-251 wpt_values shall return true when the waypoint's position is usable
 *      (fcs_geo_valid) and within FMS_POS_MAX of the reference point, the leg to it (after the
 *      first waypoint) is not longer than FMS_POS_MAX, its altitude and, when declared, its
 *      minimum safe altitude are within FMS_ALT_MIN to FMS_ALT_MAX, and its speed is within
 *      FMS_SPD_MIN to FMS_SPD_MAX.
 * @trace HLR-FCS-121, HLR-FCS-252
 */
static azos_bool wpt_values(const hal_route_t *r, azos_u8 k, azos_f32 leg)
{
    const hal_wpt_t *w = &r->wpt[k];
    azos_f32 a = (azos_f32)w->alt_cm * FMS_CM;
    azos_f32 m = (azos_f32)w->msa_cm * FMS_CM;
    azos_f32 spd = (azos_f32)w->spd_cms * FMS_CM;
    azos_bool ok = fcs_geo_valid(w->pos) && (a >= FMS_ALT_MIN) && (a <= FMS_ALT_MAX) && (spd >= FMS_SPD_MIN) &&
                   (spd <= FMS_SPD_MAX) && (leg <= FMS_POS_MAX);
    if (ok) {
        ok = geo_dist(r->ref, w->pos) <= FMS_POS_MAX;
    }
    if (ok && (w->msa_cm != HAL_ROUTE_MSA_NONE)) {
        ok = (m >= FMS_ALT_MIN) && (m <= FMS_ALT_MAX);
    }
    return ok;
}

/**
 * @brief Whether the leg to a waypoint is below its minimum safe altitude.
 *
 * @llr LLR-FCS-FMS-252 A leg whose waypoint declares a minimum safe altitude and is not the
 *      landing point shall be too low when the waypoint's altitude (the level of the leg) is
 *      below the minimum, or when the altitude of the waypoint before it (the level at which
 *      the leg is entered) is below the minimum; the leg to the landing point is the approach
 *      and shall not be checked.
 * @trace HLR-FCS-255
 */
static azos_bool leg_low(const hal_route_t *r, azos_u8 k)
{
    const hal_wpt_t *w = &r->wpt[k];
    azos_bool low = false;
    if ((w->msa_cm != HAL_ROUTE_MSA_NONE) && (w->type != (azos_u8)HAL_WPT_LAND)) {
        low = w->alt_cm < w->msa_cm;
        if (k > 0u) {
            low = low || (r->wpt[k - 1u].alt_cm < w->msa_cm);
        }
    }
    return low;
}

/**
 * @brief Validate an uploaded route.
 *
 * @llr LLR-FCS-FMS-004 fcs_fms_route_check shall return, checking in this order: ROUTE_E_CRC when
 *      the CRC does not match; ROUTE_E_COUNT for 0 or more than HAL_ROUTE_MAX waypoints;
 *      ROUTE_E_VALUE for a reference point that is not usable (fcs_geo_valid) or whose elevation
 *      is outside FMS_ALT_MIN to FMS_ALT_MAX; then for each waypoint in order ROUTE_E_VALUE for
 *      values that cannot be flown (wpt_values); ROUTE_E_TYPE for an unknown
 *      type; ROUTE_E_LAND unless the last waypoint, and only the last, is a landing point;
 *      ROUTE_E_LEG for a leg shorter than FMS_LEG_MIN; ROUTE_E_FINAL for a final leg shorter than
 *      FMS_FINAL_MIN; ROUTE_E_TERRAIN for a leg below its minimum safe altitude (leg_low); and
 *      ROUTE_OK otherwise. Leg lengths are distances on the Earth (geo_dist). bad shall receive
 *      the count for ROUTE_E_COUNT, the waypoint for the per-waypoint results and 0 otherwise.
 * @trace HLR-FCS-121, HLR-FCS-252, HLR-FCS-255
 */
fcs_route_stat_t fcs_fms_route_check(const hal_route_t *r, azos_u8 *bad)
{
    fcs_route_stat_t st = ROUTE_OK;
    azos_f32 elev = (azos_f32)r->ref_elev_cm * FMS_CM;
    azos_u8 k;
    *bad = 0u;
    if (fcs_fms_route_crc(r) != r->crc) {
        st = ROUTE_E_CRC;
    } else if ((r->n == 0u) || (r->n > HAL_ROUTE_MAX)) {
        st = ROUTE_E_COUNT;
        *bad = r->n;
    } else if (!fcs_geo_valid(r->ref) || (elev < FMS_ALT_MIN) || (elev > FMS_ALT_MAX)) {
        st = ROUTE_E_VALUE;
    } else {
        for (k = 0u; (k < r->n) && (st == ROUTE_OK); k++) {
            const hal_wpt_t *w = &r->wpt[k];
            azos_bool last = ((azos_u32)k + 1u) == (azos_u32)r->n;
            azos_f32 leg = 0.0f;
            if ((k > 0u) && fcs_geo_valid(w->pos) && fcs_geo_valid(r->wpt[k - 1u].pos)) {
                leg = geo_dist(r->wpt[k - 1u].pos, w->pos);
            }
            if (!wpt_values(r, k, leg)) {
                st = ROUTE_E_VALUE;
            } else if (w->type > (azos_u8)HAL_WPT_LAND) {
                st = ROUTE_E_TYPE;
            } else if ((w->type == (azos_u8)HAL_WPT_LAND) != last) {
                st = ROUTE_E_LAND;
            } else if ((k > 0u) && (leg < FMS_LEG_MIN)) {
                st = ROUTE_E_LEG;
            } else if ((k > 0u) && last && (leg < FMS_FINAL_MIN)) {
                st = ROUTE_E_FINAL;
            } else if (leg_low(r, k)) {
                st = ROUTE_E_TERRAIN;
            } else {
                /* waypoint valid */
            }
            if (st != ROUTE_OK) {
                *bad = k;
            }
        }
    }
    return st;
}

/**
 * @brief An uploaded route in metres, in the frame of its reference point.
 *
 * @llr LLR-FCS-FMS-253 fcs_fms_route_local shall centre the frame on the route's reference point
 *      (fcs_frame_set) and give the route in it: the upload number, count and CRC, the reference
 *      elevation in m, and for each used waypoint (at most HAL_ROUTE_MAX) its north and east
 *      coordinates in the frame (fcs_frame_point), its altitude above the reference elevation in
 *      m, its speed in m/s and its type; unused waypoints and padding zero.
 * @trace HLR-FCS-121, HLR-FCS-251, HLR-FCS-252
 */
void fcs_fms_route_local(const hal_route_t *g, fcs_route_t *r, fcs_frame_t *uf)
{
    azos_u8 n = (g->n > HAL_ROUTE_MAX) ? (azos_u8)HAL_ROUTE_MAX : g->n;
    azos_u8 k;
    (void)memset(r, 0, sizeof(*r));
    fcs_frame_set(uf, g->ref);
    r->id = g->id;
    r->n = n;
    r->elev = (azos_f32)g->ref_elev_cm * FMS_CM;
    r->crc = g->crc;
    for (k = 0u; k < n; k++) {
        const hal_wpt_t *w = &g->wpt[k];
        fcs_frame_point(uf, w->pos, &r->wpt[k].n, &r->wpt[k].e);
        r->wpt[k].alt = ((azos_f32)w->alt_cm * FMS_CM) - r->elev;
        r->wpt[k].spd = (azos_f32)w->spd_cms * FMS_CM;
        r->wpt[k].type = w->type;
    }
}

/**
 * @brief Minimum safe altitudes of a loaded route.
 *
 * @llr LLR-FCS-FMS-260 fcs_fms_route_msa shall keep, for each waypoint of the route as uploaded,
 *      the minimum safe altitude its leg declares in m above mean sea level, marked present when
 *      one is declared and the waypoint is not the landing point; no leg beyond the route shall
 *      have one.
 * @llr LLR-FCS-FMS-286 fcs_fms_route_msa shall keep the minimum safe altitude the landing point
 *      declares, in m above mean sea level, as the go-around terrain minimum, marked present when
 *      declared; and make the right the preferred side of a go-around (no route names one).
 * @trace HLR-FCS-256, HLR-FCS-257, HLR-FCS-343
 */
void fcs_fms_route_msa(fcs_fms_t *f)
{
    azos_u8 n = (f->up.n > HAL_ROUTE_MAX) ? (azos_u8)HAL_ROUTE_MAX : f->up.n;
    azos_u8 k;
    for (k = 0u; k < HAL_ROUTE_MAX; k++) {
        const hal_wpt_t *w = &f->up.wpt[k];
        f->msa_ok[k] = (k < n) && (w->msa_cm != HAL_ROUTE_MSA_NONE) && (w->type != (azos_u8)HAL_WPT_LAND);
        f->msa[k] = f->msa_ok[k] ? ((azos_f32)w->msa_cm * FMS_CM) : 0.0f;
    }
    f->ga_tmin_ok = false;
    f->ga_tmin = 0.0f;
    if (n > 0u) {
        const hal_wpt_t *l = &f->up.wpt[n - 1u];
        f->ga_tmin_ok = (l->msa_cm != HAL_ROUTE_MSA_NONE) && (l->type == (azos_u8)HAL_WPT_LAND);
        f->ga_tmin = f->ga_tmin_ok ? ((azos_f32)l->msa_cm * FMS_CM) : 0.0f;
    }
    f->ga_pref = 1.0f; /* the hook for a side the route would name */
    f->msa_timer = 0u;
}

/**
 * @brief Compute the geometry of the path flown and restart its legs.
 *
 * @llr LLR-FCS-FMS-072 fcs_fms_path_geometry shall compute each path point's altitude above mean
 *      sea level (altitude plus the route's reference elevation), the leg lengths (the distance
 *      on the Earth between the WGS-84 positions of the points, geo_dist), the path distance
 *      from each point to the last and the missed-approach altitude (last point plus FMS_MA_HGT),
 *      make point 0 active, mark the flight frame to be set again and clear the turn, hover,
 *      re-entry fix, re-entry, go-around hover, go-around segment and gate states.
 * @trace HLR-FCS-121, HLR-FCS-124, HLR-FCS-146, HLR-FCS-251
 */
void fcs_fms_path_geometry(fcs_fms_t *f)
{
    azos_u8 k;
    azos_u8 n = (f->np > PLN_PATH_MAX) ? (azos_u8)PLN_PATH_MAX : f->np;
    for (k = 0u; k < PLN_PATH_MAX; k++) {
        f->alt_msl[k] = f->pt[k].alt + f->route.elev;
        f->len[k] = 0.0f;
        f->rem[k] = 0.0f;
    }
    for (k = 1u; k < n; k++) {
        f->len[k] = geo_dist(f->gpt[k - 1u], f->gpt[k]);
    }
    for (k = (n > 0u) ? (azos_u8)(n - 1u) : 0u; k > 0u; k--) {
        f->rem[k - 1u] = f->rem[k] + f->len[k];
    }
    f->ma_alt = (n > 0u) ? (f->alt_msl[n - 1u] + FMS_MA_HGT) : 0.0f;
    f->to = 0u;
    f->lf_ok = false;
    f->turn = false;
    f->dwell = false;
    f->fix = false;
    f->reentry = false;
    f->ga_hold = false;
    f->ga_seg = (azos_u8)FMS_GA_SEG_NONE;
    f->gates = false;
    f->steep = false;
    f->timer = 0u;
    f->stable = 0u;
    f->gate_timer = 0u;
}

/**
 * @brief Load a validated route, flown as uploaded, and restart the mission geometry.
 *
 * @llr LLR-FCS-FMS-005 fcs_fms_load shall copy the route as uploaded, put it in the frame of its
 *      reference point (fcs_fms_route_local), make it the path flown (each waypoint a
 *      path point leading to itself, at its WGS-84 position, without flags; path CRC the route
 *      CRC; path ready), mark the
 *      route loaded, compute the path geometry (fcs_fms_path_geometry), clear the go-around count
 *      and the elevation monitor; the phase shall become PREFLIGHT unless a mission is under way.
 *      It shall keep the minimum safe altitudes of the legs (fcs_fms_route_msa).
 * @trace HLR-FCS-121, HLR-FCS-124, HLR-FCS-134, HLR-FCS-252
 */
void fcs_fms_load(fcs_fms_t *f, const hal_route_t *r)
{
    azos_u8 k;
    azos_u8 n = (r->n > HAL_ROUTE_MAX) ? (azos_u8)HAL_ROUTE_MAX : r->n;
    f->up = *r;
    f->up.n = n;
    fcs_fms_route_local(&f->up, &f->route, &f->uf);
    fcs_fms_route_msa(f);
    (void)memset(f->pt, 0, sizeof(f->pt));
    for (k = 0u; k < n; k++) {
        f->pt[k].n = f->route.wpt[k].n;
        f->pt[k].e = f->route.wpt[k].e;
        f->pt[k].alt = f->route.wpt[k].alt;
        f->pt[k].spd = f->route.wpt[k].spd;
        f->pt[k].type = f->route.wpt[k].type;
        f->pt[k].wpt = k;
        f->gpt[k] = f->up.wpt[k].pos;
    }
    f->np = n;
    f->path_crc = f->up.crc;
    f->pstate = (azos_u8)((n > 0u) ? PATH_READY : PATH_OFF);
    f->loaded = (n > 0u);
    fcs_fms_path_geometry(f);
    f->ga = 0u;
    f->elev_bad = false;
    f->elev_timer = 0u;
    fms_fault(f, FMS_FLT_ELEV, 0u, false);
    if (!f->started) {
        f->phase = (azos_u8)FMS_PREFLIGHT;
    }
}

/**
 * @brief Aerodrome elevation of the flight plan for the height above ground.
 *
 * @llr LLR-FCS-FMS-061 fcs_fms_field_elev shall return false without a loaded route; otherwise
 *      it shall give the origin elevation (the departure) before the DESCENT phase and the
 *      landing point's altitude above mean sea level (the destination) from DESCENT on, and
 *      return true unless the elevation monitor has tripped for the loaded route.
 * @trace HLR-FCS-134
 */
azos_bool fcs_fms_field_elev(const fcs_fms_t *f, azos_f32 *elev)
{
    azos_bool ok = f->loaded && (f->route.n > 0u);
    *elev = 0.0f;
    if (ok) {
        azos_u8 last = (azos_u8)(f->route.n - 1u);
        *elev = (f->phase >= (azos_u8)FMS_DESCENT) ? (f->route.wpt[last].alt + f->route.elev) : f->route.elev;
    }
    return ok && !f->elev_bad;
}

/**
 * @brief Compare the ground elevation learned from the radar with the flight plan's.
 *
 * @llr LLR-FCS-FMS-062 With a route loaded and the radar height valid, within FMS_ELEV_NEAR of
 *      the departure (the route's reference point) or else of the landing point (both in the
 *      frame of the reference point), a ground elevation learned
 *      from the radar differing from that aerodrome's elevation by more than FMS_ELEV_TOL for
 *      FMS_ELEV_MS shall trip the monitor for the loaded route and report FMS_FLT_ELEV with
 *      detail 1 (departure) or 2 (destination); otherwise the persistence count shall restart.
 * @trace HLR-FCS-134
 */
static void elev_monitor(fcs_fms_t *f, const fcs_fms_in_t *in)
{
    azos_u8 which = 0u;
    azos_f32 ref = 0.0f;
    if (f->loaded && (f->route.n > 0u) && in->ra_ok && in->gnd_ok) {
        azos_u8 last = (azos_u8)(f->route.n - 1u);
        if (hyp(in->upos_n, in->upos_e) < FMS_ELEV_NEAR) {
            which = (azos_u8)FMS_ELEV_AT_DEP;
            ref = f->route.elev;
        } else if (hyp(in->upos_n - f->route.wpt[last].n, in->upos_e - f->route.wpt[last].e) < FMS_ELEV_NEAR) {
            which = (azos_u8)FMS_ELEV_AT_DEST;
            ref = f->route.wpt[last].alt + f->route.elev;
        } else {
            /* away from both aerodromes */
        }
    }
    if ((which != 0u) && (fcs_absf(in->gnd_elev - ref) > FMS_ELEV_TOL)) {
        if (f->elev_timer < FMS_STEPS(FMS_ELEV_MS)) {
            f->elev_timer++;
        } else if (!f->elev_bad) {
            f->elev_bad = true;
            fms_fault(f, FMS_FLT_ELEV, which, true);
        } else {
            /* already tripped */
        }
    } else {
        f->elev_timer = 0u;
    }
}

/**
 * @brief Position relative to a leg.
 *
 * @llr LLR-FCS-FMS-006 fcs_fms_leg_pos shall return the along-track distance (P - A) . u and the
 *      cross-track distance (P - A) . (-u_e, u_n), positive right of the leg.
 * @trace HLR-FCS-125
 */
void fcs_fms_leg_pos(azos_f32 an, azos_f32 ae, azos_f32 un, azos_f32 ue, azos_f32 pn, azos_f32 pe, azos_f32 *along,
                     azos_f32 *cross)
{
    azos_f32 dn = pn - an;
    azos_f32 de = pe - ae;
    *along = (dn * un) + (de * ue);
    *cross = (-dn * ue) + (de * un);
}

/**
 * @brief L1 reference point on a straight leg.
 *
 * @llr LLR-FCS-FMS-007 fcs_fms_ref_line shall place the reference point on the leg line, ahead of
 *      the aircraft's projection by sqrt(L1^2 - x^2) for a cross-track distance |x| below
 *      FMS_ICPT_FRAC x L1 and by |x| beyond (a 45-deg intercept).
 * @trace HLR-FCS-125
 */
void fcs_fms_ref_line(azos_f32 an, azos_f32 ae, azos_f32 un, azos_f32 ue, azos_f32 pn, azos_f32 pe, azos_f32 l1,
                      azos_f32 *rn, azos_f32 *re)
{
    azos_f32 along;
    azos_f32 cross;
    azos_f32 ahead;
    azos_f32 ax;
    fcs_fms_leg_pos(an, ae, un, ue, pn, pe, &along, &cross);
    ax = fcs_absf(cross);
    ahead = (ax < (FMS_ICPT_FRAC * l1)) ? sqrtf((l1 * l1) - (cross * cross)) : ax;
    *rn = an + (un * (along + ahead));
    *re = ae + (ue * (along + ahead));
}

/**
 * @brief L1 reference point on a turn arc.
 *
 * @llr LLR-FCS-FMS-008 fcs_fms_ref_arc shall place the reference point on the circle of the turn,
 *      L1 / r (at most FMS_ARC_AHEAD_MAX) further round in the turn direction than the aircraft's
 *      bearing from the centre.
 * @trace HLR-FCS-124, HLR-FCS-125
 */
void fcs_fms_ref_arc(azos_f32 cn, azos_f32 ce, azos_f32 r, azos_f32 dir, azos_f32 pn, azos_f32 pe, azos_f32 l1,
                     azos_f32 *rn, azos_f32 *re)
{
    azos_f32 th = atan2f(pe - ce, pn - cn);
    azos_f32 dth = (r > FMS_EPS_D) ? fcs_clamp(l1 / r, 0.0f, FMS_ARC_AHEAD_MAX) : FMS_ARC_AHEAD_MAX;
    th += dir * dth;
    *rn = cn + (r * cosf(th));
    *re = ce + (r * sinf(th));
}

/**
 * @brief L1 lateral acceleration command.
 *
 * @llr LLR-FCS-FMS-009 fcs_fms_l1_accel shall return FMS_L1_GAIN V^2 sin(eta) / |los|, with V the
 *      ground speed and eta the angle from the velocity to the line of sight (positive to the
 *      right); with the line of sight behind (cos eta < 0) sin(eta) shall be taken as +-1 with the
 *      sign of the turn (right when exactly behind); with a speed or line of sight shorter than
 *      FMS_EPS_D the command shall be 0.
 * @trace HLR-FCS-125
 */
azos_f32 fcs_fms_l1_accel(azos_f32 vn, azos_f32 ve, azos_f32 los_n, azos_f32 los_e)
{
    azos_f32 v = hyp(vn, ve);
    azos_f32 d = hyp(los_n, los_e);
    azos_f32 a = 0.0f;
    if ((v > FMS_EPS_D) && (d > FMS_EPS_D)) {
        azos_f32 cr = (vn * los_e) - (ve * los_n);
        azos_f32 dot = (vn * los_n) + (ve * los_e);
        azos_f32 s = cr / (v * d);
        if (dot < 0.0f) {
            s = (cr < 0.0f) ? -1.0f : 1.0f;
        }
        a = (FMS_L1_GAIN * v * v * s) / d;
    }
    return a;
}

/**
 * @brief Plan a fly-by turn between two legs.
 *
 * @llr LLR-FCS-FMS-010 fcs_fms_turn_plan shall return false (no fly-by turn) for a track change
 *      below FMS_TURN_MIN or above FMS_TURN_MAX; otherwise it shall give the radius
 *      max(V, FMS_TURN_V_MIN)^2 / (g tan FMS_PHI_TURN), the lead distance r tan(change / 2) and
 *      the direction (1 right, -1 left), and when the lead exceeds FMS_TURN_LEAD_FRAC of either
 *      leg it shall shorten the lead to that and the radius with it, and return true.
 * @trace HLR-FCS-124
 */
azos_bool fcs_fms_turn_plan(azos_f32 u1n, azos_f32 u1e, azos_f32 u2n, azos_f32 u2e, azos_f32 v, azos_f32 len1, azos_f32 len2,
                            fcs_fms_turn_t *t)
{
    azos_f32 dchi = atan2f((u1n * u2e) - (u1e * u2n), (u1n * u2n) + (u1e * u2e));
    azos_f32 ac = fcs_absf(dchi);
    azos_bool ok = (ac >= FMS_TURN_MIN) && (ac <= FMS_TURN_MAX);
    t->lead = 0.0f;
    t->radius = 0.0f;
    t->dir = (dchi < 0.0f) ? -1.0f : 1.0f;
    if (ok) {
        azos_f32 vv = (v > FMS_TURN_V_MIN) ? v : FMS_TURN_V_MIN;
        azos_f32 tn = tanf(0.5f * ac); /* rules: allow MAGIC -- tangent of the half turn angle */
        azos_f32 lim = FMS_TURN_LEAD_FRAC * ((len1 < len2) ? len1 : len2);
        t->radius = (vv * vv) / (FCS_G * tanf(FMS_PHI_TURN));
        t->lead = t->radius * tn;
        if (t->lead > lim) {
            t->lead = lim;
            t->radius = lim / tn;
        }
    }
    return ok;
}

/**
 * @brief Approach height profile.
 *
 * @llr LLR-FCS-FMS-011 fcs_fms_app_height shall return, for a distance d (0 when negative) to the
 *      landing point, FMS_HOVER_HGT + min(d, FMS_D_FAF) FMS_TAN_APP +
 *      max(d - FMS_D_FAF, 0) FMS_TAN_DESC.
 * @trace HLR-FCS-128
 */
azos_f32 fcs_fms_app_height(azos_f32 d)
{
    azos_f32 dd = (d > 0.0f) ? d : 0.0f;
    azos_f32 fin = (dd < FMS_D_FAF) ? dd : FMS_D_FAF;
    azos_f32 out = (dd > FMS_D_FAF) ? (dd - FMS_D_FAF) : 0.0f;
    return FMS_HOVER_HGT + (fin * FMS_TAN_APP) + (out * FMS_TAN_DESC);
}

/**
 * @brief Speed for a stop at a distance.
 *
 * @llr LLR-FCS-FMS-012 fcs_fms_stop_speed shall return min(sqrt(2 FMS_A_FIN d), FMS_K_STOP d) for
 *      a distance d (0 when negative).
 * @trace HLR-FCS-127, HLR-FCS-128
 */
azos_f32 fcs_fms_stop_speed(azos_f32 d)
{
    azos_f32 dd = (d > 0.0f) ? d : 0.0f;
    azos_f32 v1 = sqrtf(2.0f * FMS_A_FIN * dd); /* rules: allow MAGIC -- v^2 = 2 a d */
    azos_f32 v2 = FMS_K_STOP * dd;
    return (v1 < v2) ? v1 : v2;
}

/**
 * @brief Approach speed profile.
 *
 * @llr LLR-FCS-FMS-013 fcs_fms_app_speed shall return, for a distance d to the landing point,
 *      min(FMS_V_APP, fcs_fms_stop_speed(d)) inside FMS_D_FAF and
 *      sqrt(FMS_V_APP^2 + 2 FMS_A_SLOW (d - FMS_D_FAF)) beyond.
 * @trace HLR-FCS-127, HLR-FCS-128
 */
azos_f32 fcs_fms_app_speed(azos_f32 d)
{
    azos_f32 v;
    if (d < FMS_D_FAF) {
        v = fcs_fms_stop_speed(d);
        v = (v < FMS_V_APP) ? v : FMS_V_APP;
    } else {
        v = sqrtf((FMS_V_APP * FMS_V_APP) + (2.0f * FMS_A_SLOW * (d - FMS_D_FAF))); /* rules: allow MAGIC -- 2 a d */
    }
    return v;
}

/**
 * @brief Distance to the landing point at which a height on the approach profile is reached.
 *
 * @llr LLR-FCS-FMS-014 app_dist shall return the distance at which fcs_fms_app_height equals the
 *      given height (0 at or below FMS_HOVER_HGT).
 * @trace HLR-FCS-126, HLR-FCS-131
 */
static azos_f32 app_dist(azos_f32 h)
{
    azos_f32 hh = h - FMS_HOVER_HGT;
    azos_f32 d = 0.0f;
    if (hh > (FMS_D_FAF * FMS_TAN_APP)) {
        d = FMS_D_FAF + ((hh - (FMS_D_FAF * FMS_TAN_APP)) / FMS_TAN_DESC);
    } else if (hh > 0.0f) {
        d = hh / FMS_TAN_APP;
    } else {
        /* at or below the hover height */
    }
    return d;
}

/**
 * @brief Whether a waypoint is a stop (hover point or landing point).
 *
 * @llr LLR-FCS-FMS-015 is_stop shall return true for hover points and landing points of the path.
 * @trace HLR-FCS-124
 */
static azos_bool is_stop(const fcs_fms_t *f, azos_u8 k)
{
    azos_u8 t = f->pt[k].type;
    return (t == (azos_u8)HAL_WPT_HOVER) || (t == (azos_u8)HAL_WPT_LAND);
}

/**
 * @brief Level altitude of the leg to a path point.
 *
 * @llr LLR-FCS-FMS-016 leg_level shall return the missed-approach altitude on the final leg after
 *      a go-around, the previous waypoint's altitude on the leg to the landing point (the
 *      missed-approach altitude when the landing point is the only waypoint) and the waypoint's
 *      own altitude otherwise.
 * @trace HLR-FCS-126, HLR-FCS-129
 */
static azos_f32 leg_level(const fcs_fms_t *f, azos_u8 k)
{
    azos_f32 l = f->alt_msl[k];
    if (f->pt[k].type == (azos_u8)HAL_WPT_LAND) {
        if (f->reentry || (k == 0u)) {
            l = f->ma_alt;
        } else {
            l = f->alt_msl[k - 1u];
        }
    }
    return l;
}

/**
 * @brief Altitude target on the vertical path.
 *
 * @llr LLR-FCS-FMS-017 path_alt shall return the lowest of the leg level and, for every later
 *      path point (and the active one when it is the landing point), its descent ceiling: the
 *      point's altitude plus FMS_TAN_DESC times the path distance to it, or for the landing
 *      point its altitude plus fcs_fms_app_height of the distance, the distances being taken
 *      ahead by the given look-ahead (not below 0); the points after the first one, from the
 *      active one on, with the hold flag (PLN_F_HOLD, the end of a climb over obstacles) shall
 *      not count.
 * @trace HLR-FCS-126, HLR-FCS-128, HLR-FCS-146
 */
static azos_f32 path_alt(const fcs_fms_t *f, const fms_geo_t *g, azos_f32 level, azos_f32 ahead)
{
    azos_f32 h = level;
    azos_u8 j;
    azos_bool stop = false;
    azos_f32 togo = (g->togo > 0.0f) ? g->togo : 0.0f;
    for (j = f->to; (j < f->np) && !stop; j++) {
        azos_bool land = f->pt[j].type == (azos_u8)HAL_WPT_LAND;
        if ((j != f->to) || land) {
            azos_f32 d = (togo + (f->rem[f->to] - f->rem[j])) - ahead;
            azos_f32 c;
            d = (d > 0.0f) ? d : 0.0f;
            c = land ? (f->alt_msl[j] + fcs_fms_app_height(d)) : (f->alt_msl[j] + (d * FMS_TAN_DESC));
            h = (c < h) ? c : h;
        }
        stop = (f->pt[j].flags & (azos_u8)PLN_F_HOLD) != 0u;
    }
    return h;
}

/**
 * @brief Distance to the top of descent.
 *
 * @llr LLR-FCS-FMS-018 tod_dist shall return the shortest distance ahead at which a descent
 *      ceiling of path_alt falls below the leg level (0 when the altitude target is already
 *      below the level or there is none), the points after a hold point not counting.
 * @trace HLR-FCS-126, HLR-FCS-131, HLR-FCS-146
 */
static azos_f32 tod_dist(const fcs_fms_t *f, const fms_geo_t *g, azos_f32 level)
{
    azos_f32 best = 0.0f;
    azos_bool any = false;
    azos_bool stop = false;
    azos_u8 j;
    azos_f32 togo = (g->togo > 0.0f) ? g->togo : 0.0f;
    for (j = f->to; (j < f->np) && !stop; j++) {
        azos_bool land = f->pt[j].type == (azos_u8)HAL_WPT_LAND;
        if (((j != f->to) || land) && (f->alt_msl[j] < level)) {
            azos_f32 d = togo + (f->rem[f->to] - f->rem[j]);
            azos_f32 back = land ? app_dist(level - f->alt_msl[j]) : ((level - f->alt_msl[j]) / FMS_TAN_DESC);
            azos_f32 t = d - back;
            if (!any || (t < best)) {
                best = t;
                any = true;
            }
        }
        stop = (f->pt[j].flags & (azos_u8)PLN_F_HOLD) != 0u;
    }
    return (best > 0.0f) ? best : 0.0f;
}

/**
 * @brief Whether the go-around ends in a hover at the climb-out's end.
 *
 * @llr LLR-FCS-FMS-292 ga_stops shall return true after more than FMS_GA_MAX go-arounds and when
 *      the go-around planned is straight ahead (FMS_GA_STRAIGHT).
 * @trace HLR-FCS-129, HLR-FCS-342
 */
static azos_bool ga_stops(const fcs_fms_t *f)
{
    return (f->ga > FMS_GA_MAX) || (f->ga_way == (azos_u8)FMS_GA_STRAIGHT);
}

/**
 * @brief The racetrack of the go-around in the flight frame.
 *
 * @llr LLR-FCS-FMS-287 ga_lf shall give the planned go-around racetrack (fcs_fms_ga_geo) in the
 *      flight frame: from the climb-out start there, the last path point, the final track of the
 *      go-around, and the planned climb-out length, side, fix and radius.
 * @trace HLR-FCS-340
 */
static void ga_lf(const fcs_fms_t *f, fcs_ga_geo_t *r)
{
    fcs_pt_t a;
    fcs_pt_t l;
    fcs_pt_t u;
    a.n = f->ga_an;
    a.e = f->ga_ae;
    l.n = f->pt[f->np - 1u].n;
    l.e = f->pt[f->np - 1u].e;
    u.n = f->fin_un;
    u.e = f->fin_ue;
    fcs_fms_ga_geo(a, l, u, f->ga_len, f->ga_dir, f->ga_fix, f->ga_r, r);
}

/**
 * @brief Where a half circle of the go-around starts and its centre.
 *
 * @llr LLR-FCS-FMS-288 ga_arc shall give, for the segment flown, the centre and the start of its
 *      half circle: c1 and b for the first, c2 and the start of the second otherwise.
 * @trace HLR-FCS-340
 */
static void ga_arc(const fcs_fms_t *f, const fcs_ga_geo_t *r, fcs_pt_t *c, fcs_pt_t *s0)
{
    azos_bool first = f->ga_seg == (azos_u8)FMS_GA_SEG_TURN1;
    *c = first ? r->c1 : r->c2;
    *s0 = first ? r->b : r->f2;
}

/**
 * @brief Distance left on the go-around's way to the re-entry fix.
 *
 * @llr LLR-FCS-FMS-289 ga_rest shall return, while flying a go-around's segments, the distance
 *      left on the segment flown (the distance to go on a straight one, the angle left of a half
 *      circle times its radius) plus the later segments' lengths up to the re-entry fix (half
 *      circles pi r, the outbound leg its length); 0 otherwise.
 * @trace HLR-FCS-131, HLR-FCS-340
 */
static azos_f32 ga_rest(const fcs_fms_t *f, const fcs_fms_in_t *in, azos_f32 togo)
{
    azos_f32 d = 0.0f;
    if ((f->ga_seg != (azos_u8)FMS_GA_SEG_NONE) && (f->np > 0u)) {
        fcs_ga_geo_t r;
        azos_f32 half;
        azos_f32 out;
        azos_f32 left = (togo > 0.0f) ? togo : 0.0f;
        ga_lf(f, &r);
        half = FCS_PI * r.r;
        out = (r.out_len > 0.0f) ? r.out_len : 0.0f;
        if ((f->ga_seg == (azos_u8)FMS_GA_SEG_TURN1) || (f->ga_seg == (azos_u8)FMS_GA_SEG_TURN2)) {
            fcs_pt_t c;
            fcs_pt_t s0;
            fcs_pt_t p;
            p.n = in->pos_n;
            p.e = in->pos_e;
            ga_arc(f, &r, &c, &s0);
            left = fcs_clamp(FCS_PI - fcs_fms_ga_covered(c, s0, r.dir, p), 0.0f, FCS_PI) * r.r;
        }
        if (f->ga_seg == (azos_u8)FMS_GA_SEG_CLIMB) {
            d = left + half + out + half;
        } else if (f->ga_seg == (azos_u8)FMS_GA_SEG_TURN1) {
            d = left + out + half;
        } else if (f->ga_seg == (azos_u8)FMS_GA_SEG_OUT) {
            d = left + half;
        } else {
            d = left;
        }
    }
    return d;
}

/**
 * @brief Geometry of the active leg.
 *
 * @llr LLR-FCS-FMS-019 geometry shall take the leg from the leg start to the end of the go-around
 *      segment flown (fcs_fms_t::fix) while flying one and to the active waypoint otherwise, and
 *      compute its unit vector (toward the
 *      leg end from the aircraft when shorter than FMS_EPS_D), length, the aircraft's along- and
 *      cross-track distances, the distance left along the leg, the straight distance to its end,
 *      the route distance to the landing point (the go-around's way left, ga_rest, plus the
 *      distance of its re-entry fix while flying it) and the ground speed, total and along the leg.
 * @trace HLR-FCS-124, HLR-FCS-125
 */
static void geometry(const fcs_fms_t *f, const fcs_fms_in_t *in, fms_geo_t *g)
{
    const fcs_plan_pt_t *w = &f->pt[f->to];
    azos_f32 dn;
    azos_f32 de;
    g->bn = f->fix ? f->fix_n : w->n;
    g->be = f->fix ? f->fix_e : w->e;
    dn = g->bn - f->from_n;
    de = g->be - f->from_e;
    g->len = hyp(dn, de);
    if (g->len < FMS_EPS_D) {
        dn = g->bn - in->pos_n;
        de = g->be - in->pos_e;
    }
    {
        azos_f32 l = hyp(dn, de);
        g->un = (l > FMS_EPS_D) ? (dn / l) : 1.0f;
        g->ue = (l > FMS_EPS_D) ? (de / l) : 0.0f;
    }
    fcs_fms_leg_pos(f->from_n, f->from_e, g->un, g->ue, in->pos_n, in->pos_e, &g->along, &g->cross);
    g->togo = g->len - g->along;
    g->d_wpt = hyp(g->bn - in->pos_n, g->be - in->pos_e);
    if (f->fix) {
        g->d_land = ga_rest(f, in, g->togo) + f->ga_fix;
    } else {
        g->d_land = ((g->togo > 0.0f) ? g->togo : 0.0f) + f->rem[f->to];
    }
    g->gs = hyp(in->vn, in->ve);
    g->gs_along = (in->vn * g->un) + (in->ve * g->ue);
}

/**
 * @brief Make the next waypoint active.
 *
 * @llr LLR-FCS-FMS-020 sequence shall start the next leg at the waypoint just reached (its
 *      coordinates and its WGS-84 position) and make the next waypoint active.
 * @trace HLR-FCS-124
 */
static void sequence(fcs_fms_t *f)
{
    f->from_n = f->pt[f->to].n;
    f->from_e = f->pt[f->to].e;
    f->from_g = f->gpt[f->to];
    f->to = (azos_u8)(f->to + 1u);
}

/**
 * @brief Leg sequencing.
 *
 * @llr LLR-FCS-FMS-021 On a leg to a hover point, the FMS shall capture the hover within
 *      FMS_CAPTURE_D below FMS_CAPTURE_GS ground speed, hover for FMS_DWELL_MS and then
 *      sequence.
 * @llr LLR-FCS-FMS-022 On a leg to a fly-by waypoint with a turn plan, the FMS shall sequence and
 *      start a turn on the circle tangent to both legs when the distance left on the leg falls
 *      to the lead distance; the turn shall end when the along-track distance on the new leg
 *      reaches the lead distance.
 * @llr LLR-FCS-FMS-023 On a leg to a fly-over waypoint, or a fly-by waypoint without a turn plan,
 *      the FMS shall sequence when the along-track distance reaches the leg length.
 * @llr LLR-FCS-FMS-059 The turn plan of a fly-by waypoint at the end of the active leg (centre,
 *      radius, direction and start) shall be kept for the lateral guidance until the turn starts.
 * @trace HLR-FCS-124
 */
static void sequencing(fcs_fms_t *f, const fms_geo_t *g)
{
    const fcs_plan_pt_t *w = &f->pt[f->to];
    if (f->turn && (g->along >= f->t_exit)) {
        f->turn = false;
    }
    if (((azos_u32)f->to + 1u) < (azos_u32)f->np) {
        if (w->type == (azos_u8)HAL_WPT_HOVER) {
            if (!f->dwell && (g->d_wpt < FMS_CAPTURE_D) && (g->gs < FMS_CAPTURE_GS)) {
                f->dwell = true;
                f->timer = 0u;
            }
            if (f->dwell) {
                f->timer++;
                if (f->timer >= FMS_STEPS(FMS_DWELL_MS)) {
                    f->dwell = false;
                    f->turn = false;
                    sequence(f);
                }
            }
        } else {
            const fcs_plan_pt_t *nx = &f->pt[f->to + 1u];
            azos_f32 n2 = nx->n - w->n;
            azos_f32 e2 = nx->e - w->e;
            azos_f32 l2 = hyp(n2, e2);
            fcs_fms_turn_t t = { 0.0f, 0.0f, 0.0f };
            azos_bool plan = (w->type == (azos_u8)HAL_WPT_FLYBY) && (l2 > FMS_EPS_D) &&
                        fcs_fms_turn_plan(g->un, g->ue, n2 / l2, e2 / l2, g->gs, g->len, l2, &t);
            if (plan) {
                azos_f32 t1n = w->n - (g->un * t.lead);
                azos_f32 t1e = w->e - (g->ue * t.lead);
                f->pl_ok = true;
                f->pl_cn = t1n + (t.dir * t.radius * -g->ue);
                f->pl_ce = t1e + (t.dir * t.radius * g->un);
                f->pl_r = t.radius;
                f->pl_dir = t.dir;
                f->pl_s1 = g->len - t.lead;
            }
            if (plan && (g->togo <= t.lead)) {
                f->tc_n = f->pl_cn;
                f->tc_e = f->pl_ce;
                f->t_r = t.radius;
                f->t_dir = t.dir;
                f->t_exit = t.lead;
                f->turn = true;
                f->pl_ok = false;
                sequence(f);
            } else if (g->togo <= 0.0f) {
                f->turn = false;
                sequence(f);
            } else {
                /* on the leg */
            }
        }
    }
}

/**
 * @brief Fly a segment of the go-around.
 *
 * @llr LLR-FCS-FMS-290 ga_seg_start shall make the given segment the one flown, its start (in the
 *      flight frame and WGS-84) the start of the active leg and its end the end of the leg
 *      (fcs_fms_t::fix).
 * @trace HLR-FCS-340
 */
static void ga_seg_start(fcs_fms_t *f, azos_u8 seg, fcs_pt_t from, fcs_pt_t to)
{
    f->ga_seg = seg;
    f->from_n = from.n;
    f->from_e = from.e;
    f->from_g = fcs_frame_geo(&f->lf, from.n, from.e);
    f->fix = true;
    f->fix_n = to.n;
    f->fix_e = to.e;
}

/**
 * @brief Plan the go-around and start flying it.
 *
 * @llr LLR-FCS-FMS-291 ga_begin shall make the landing point the active path point, plan the
 *      go-around (fcs_fms_ga_plan), keep its climb-out start as a WGS-84 position and in the flight
 *      frame and, when the climb-out is blocked, hover (ga_hold); otherwise fly the climb-out
 *      (ga_seg_start) from its start to its end.
 * @trace HLR-FCS-129, HLR-FCS-340, HLR-FCS-341, HLR-FCS-342
 */
static void ga_begin(fcs_fms_t *f, const fcs_fms_in_t *in)
{
    f->to = (azos_u8)(f->np - 1u);
    f->turn = false;
    f->fix = false;
    f->ga_seg = (azos_u8)FMS_GA_SEG_NONE;
    fcs_fms_ga_plan(f, in);
    f->ga_ag = fcs_frame_geo(&f->uf, f->ga_ua.n, f->ga_ua.e);
    fcs_frame_point(&f->lf, f->ga_ag, &f->ga_an, &f->ga_ae);
    if (f->ga_way == (azos_u8)FMS_GA_BLOCKED) {
        f->ga_hold = true;
    } else {
        fcs_ga_geo_t r;
        ga_lf(f, &r);
        ga_seg_start(f, (azos_u8)FMS_GA_SEG_CLIMB, r.a, r.b);
    }
}

/**
 * @brief Start a go-around.
 *
 * @llr LLR-FCS-FMS-024 A go-around shall count itself, enter GO_AROUND, keep the final track for
 *      the climb-out, clear the turn, re-entry and gate states, and plan and start the go-around
 *      (ga_begin).
 * @trace HLR-FCS-129, HLR-FCS-149, HLR-FCS-340
 */
static void go_around(fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *g)
{
    f->ga = (azos_u8)(f->ga + 1u);
    f->phase = (azos_u8)FMS_GO_AROUND;
    f->fin_un = g->un;
    f->fin_ue = g->ue;
    f->fix = false;
    f->turn = false;
    f->reentry = false;
    f->gates = false;
    f->gate_timer = 0u;
    ga_begin(f, in);
}

/**
 * @brief Stabilised-approach gates.
 *
 * @llr LLR-FCS-FMS-025 In APPROACH, with the altitude target less than FMS_GATE_HGT above the
 *      landing point and more than FMS_GATE_D_MIN to go, the FMS shall monitor the gates: altitude
 *      off the target by more than max(FMS_GATE_H_MIN, FMS_GATE_H_K x height above the landing
 *      point), ground speed along the track above the target by more than FMS_GATE_V_FAST or below
 *      it by more than FMS_GATE_V_SLOW, and cross-track error above FMS_GATE_XT.
 * @llr LLR-FCS-FMS-026 Outside a gate for FMS_GATE_MS the FMS shall report the unstable approach
 *      with the gates exceeded and start a go-around.
 * @trace HLR-FCS-129
 */
static void gates(fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *g, azos_f32 h_ref, azos_f32 spd)
{
    azos_f32 a_land = f->alt_msl[f->np - 1u];
    f->gates = (f->phase == (azos_u8)FMS_APPROACH) && ((h_ref - a_land) < FMS_GATE_HGT) &&
               (g->d_land > FMS_GATE_D_MIN) && !in->no_ga;
    f->gate_bits = 0u;
    if (f->gates) {
        azos_f32 band = FMS_GATE_H_K * (in->alt - a_land);
        azos_u8 b = 0u;
        band = (band > FMS_GATE_H_MIN) ? band : FMS_GATE_H_MIN;
        if (fcs_absf(in->alt - h_ref) > band) {
            b = (azos_u8)(b | FMS_GATE_PATH);
        }
        if ((g->gs_along - spd) > FMS_GATE_V_FAST) {
            b = (azos_u8)(b | FMS_GATE_FAST);
        }
        if ((spd - g->gs_along) > FMS_GATE_V_SLOW) {
            b = (azos_u8)(b | FMS_GATE_SLOW);
        }
        if (fcs_absf(g->cross) > FMS_GATE_XT) {
            b = (azos_u8)(b | FMS_GATE_TRACK);
        }
        f->gate_bits = b;
        f->gate_timer = (azos_u16)((b != 0u) ? ((azos_u32)f->gate_timer + 1u) : 0u);
        if (f->gate_timer >= FMS_STEPS(FMS_GATE_MS)) {
            fms_fault(f, FMS_FLT_UNSTABLE, b, true);
            go_around(f, in, g);
        }
    } else {
        f->gate_timer = 0u;
    }
}

/**
 * @brief Whether the mission is climbing to its altitude target.
 *
 * @llr LLR-FCS-FMS-280 The climb state shall be set when the altitude target of the step before
 *      is more than FMS_CLIMB_BAND above the altitude, and cleared when it is less than
 *      FMS_CLIMB_BAND_OFF above it; between the two it shall keep its value.
 * @trace HLR-FCS-259
 */
static void climb_state(fcs_fms_t *f, const fcs_fms_in_t *in)
{
    azos_f32 up = f->cmd.alt_tgt - in->alt;
    if (up > FMS_CLIMB_BAND) {
        f->climb_spd = true;
    } else if (up < FMS_CLIMB_BAND_OFF) {
        f->climb_spd = false;
    } else {
        /* between the two: kept */
    }
}

/**
 * @brief The speed target above the climb speed, granted as the altitude is held.
 *
 * @llr LLR-FCS-FMS-282 The speed target of a leg above FMS_V_CLIMB shall be granted by a value
 *      that is 0 while the mission climbs (LLR-FCS-FMS-280), rises at FMS_ACCEL_CRZ while the
 *      altitude target of the step before is less than FMS_ACCEL_UP_LO above the altitude, falls
 *      at the same rate while it is more than FMS_ACCEL_UP_HI above it, and stays between the
 *      two; it shall not be below 0 nor above the leg's speed target less FMS_V_CLIMB. The speed
 *      target returned shall be the lower of the one given and FMS_V_CLIMB plus the grant. While
 *      the grant rises and has not reached the leg's speed target the mission is accelerating
 *      (spd_rising).
 * @trace HLR-FCS-259
 */
static azos_f32 speed_grant(fcs_fms_t *f, const fcs_fms_in_t *in, azos_f32 spd)
{
    azos_f32 up = f->cmd.alt_tgt - in->alt;
    azos_f32 want = (spd > FMS_V_CLIMB) ? (spd - FMS_V_CLIMB) : 0.0f;
    if (f->climb_spd) {
        f->spd_grant = 0.0f;
    } else if (up < FMS_ACCEL_UP_LO) {
        f->spd_grant += FMS_ACCEL_CRZ * FMS_DT;
    } else if (up > FMS_ACCEL_UP_HI) {
        f->spd_grant -= FMS_ACCEL_CRZ * FMS_DT;
    } else {
        /* between the two: kept */
    }
    f->spd_rising = (!f->climb_spd) && (up < FMS_ACCEL_UP_LO) && (f->spd_grant < want);
    f->spd_grant = fcs_clamp(f->spd_grant, 0.0f, want);
    return (spd < (FMS_V_CLIMB + f->spd_grant)) ? spd : (FMS_V_CLIMB + f->spd_grant);
}

/**
 * @brief Speed target.
 *
 * @llr LLR-FCS-FMS-027 The speed target shall be, in GO_AROUND, FMS_MA_SPD on the climb-out
 *      (limited by fcs_fms_stop_speed of the distance left when the go-around stops at its end,
 *      ga_stops) and FMS_FIX_SPD on the rest of the way to the re-entry fix; 0 at a hover point;
 *      otherwise the active leg's speed limited by
 *      fcs_fms_app_speed of the distance to the landing point and, on the leg to a hover point,
 *      by fcs_fms_stop_speed of the distance left. With one engine inoperative it shall not
 *      exceed FMS_V_OEI.
 * @llr LLR-FCS-FMS-281 While the mission climbs to its altitude target (LLR-FCS-FMS-280) the
 *      speed target of a leg shall not exceed FMS_V_CLIMB; the re-entry fix, the climb-out of a
 *      go-around and a hover point keep their own speeds.
 * @llr LLR-FCS-FMS-284 In DESCENT and APPROACH the speed target of a leg shall not exceed
 *      FMS_V_DESC.
 * @trace HLR-FCS-127, HLR-FCS-128, HLR-FCS-130, HLR-FCS-259
 */
static azos_f32 speed_target(const fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *g)
{
    azos_f32 spd;
    if (f->phase == (azos_u8)FMS_GO_AROUND) {
        azos_bool climb = f->ga_seg == (azos_u8)FMS_GA_SEG_CLIMB;
        spd = (climb || (f->ga_seg == (azos_u8)FMS_GA_SEG_NONE)) ? FMS_MA_SPD : FMS_FIX_SPD;
        if (climb && ga_stops(f)) {
            azos_f32 st = fcs_fms_stop_speed((g->togo > 0.0f) ? g->togo : 0.0f);
            spd = (st < spd) ? st : spd;
        }
    } else if (f->dwell) {
        spd = 0.0f;
    } else {
        azos_f32 app = fcs_fms_app_speed(g->d_land);
        spd = f->pt[f->to].spd;
        spd = (app < spd) ? app : spd;
        if (f->pt[f->to].type == (azos_u8)HAL_WPT_HOVER) {
            azos_f32 st = fcs_fms_stop_speed(g->togo);
            spd = (st < spd) ? st : spd;
        }
        if (f->climb_spd && (spd > FMS_V_CLIMB)) {
            spd = FMS_V_CLIMB;
        }
        if (((f->phase == (azos_u8)FMS_DESCENT) || (f->phase == (azos_u8)FMS_APPROACH)) && (spd > FMS_V_DESC)) {
            spd = FMS_V_DESC;
        }
    }
    if (in->oei && (spd > FMS_V_OEI)) {
        spd = FMS_V_OEI;
    }
    return spd;
}

/**
 * @brief L1 reference point on the path made of the leg, the fly-by turn and the next leg.
 *
 * @llr LLR-FCS-FMS-058 Before a planned fly-by turn, a reference point on the leg line beyond
 *      the turn's start shall be moved onto the turn circle, the same arc length round from the
 *      start, or, when that length is beyond the turn's end (and the turn at most
 *      FMS_ARC_AHEAD_MAX), onto the new leg, the rest of the length along it from the turn's end.
 *      While turning, a reference point beyond the turn's end shall be moved onto the new leg,
 *      the same length along it from the end; past the turn's end the leg line shall be used.
 * @trace HLR-FCS-124, HLR-FCS-125
 */
static void path_ref(const fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *g, azos_f32 l1, azos_f32 *rn,
                     azos_f32 *re)
{
    if (f->turn) {
        azos_f32 th = atan2f(in->pos_e - f->tc_e, in->pos_n - f->tc_n);
        azos_f32 t2n = f->from_n + (g->un * f->t_exit);
        azos_f32 t2e = f->from_e + (g->ue * f->t_exit);
        azos_f32 left = f->t_dir * fcs_wrap_pi(atan2f(t2e - f->tc_e, t2n - f->tc_n) - th);
        azos_f32 ahead = (f->t_r > FMS_EPS_D) ? fcs_clamp(l1 / f->t_r, 0.0f, FMS_ARC_AHEAD_MAX) : FMS_ARC_AHEAD_MAX;
        if (left < 0.0f) {
            fcs_fms_ref_line(f->from_n, f->from_e, g->un, g->ue, in->pos_n, in->pos_e, l1, rn, re);
        } else if (ahead > left) {
            azos_f32 ex = (ahead - left) * f->t_r;
            *rn = t2n + (g->un * ex);
            *re = t2e + (g->ue * ex);
        } else {
            fcs_fms_ref_arc(f->tc_n, f->tc_e, f->t_r, f->t_dir, in->pos_n, in->pos_e, l1, rn, re);
        }
    } else {
        fcs_fms_ref_line(f->from_n, f->from_e, g->un, g->ue, in->pos_n, in->pos_e, l1, rn, re);
        if (f->pl_ok && (f->pl_r > FMS_EPS_D)) {
            azos_f32 s = ((*rn - f->from_n) * g->un) + ((*re - f->from_e) * g->ue);
            if (s > f->pl_s1) {
                azos_f32 lead = g->len - f->pl_s1;
                azos_f32 turn = 2.0f * atan2f(lead, f->pl_r); /* rules: allow MAGIC -- lead = r tan(change / 2) */
                azos_f32 round = (s - f->pl_s1) / f->pl_r;
                if ((round > turn) && (turn <= FMS_ARC_AHEAD_MAX)) {
                    /* beyond the turn's end: on the next leg, as while turning */
                    azos_f32 c = cosf(turn);
                    azos_f32 sn = f->pl_dir * sinf(turn);
                    azos_f32 u2n = (g->un * c) - (g->ue * sn);
                    azos_f32 u2e = (g->ue * c) + (g->un * sn);
                    azos_f32 ex = lead + ((round - turn) * f->pl_r);
                    *rn = f->from_n + (g->un * g->len) + (u2n * ex);
                    *re = f->from_e + (g->ue * g->len) + (u2e * ex);
                } else {
                    azos_f32 t1n = f->from_n + (g->un * f->pl_s1);
                    azos_f32 t1e = f->from_e + (g->ue * f->pl_s1);
                    azos_f32 th = atan2f(t1e - f->pl_ce, t1n - f->pl_cn) +
                               (f->pl_dir * fcs_clamp(round, 0.0f, FMS_ARC_AHEAD_MAX));
                    *rn = f->pl_cn + (f->pl_r * cosf(th));
                    *re = f->pl_ce + (f->pl_r * sinf(th));
                }
            }
        }
    }
}

/**
 * @brief L1 reference point on the go-around's segments.
 *
 * @llr LLR-FCS-FMS-295 On a straight segment of a go-around the reference point shall be on its
 *      line (fcs_fms_ref_line); when that point is beyond the segment's end and a half circle
 *      follows it, it shall be moved onto the half circle, the same length round from its start
 *      (at most FMS_ARC_AHEAD_MAX). On a half circle the reference point shall be on its circle
 *      (fcs_fms_ref_arc); when that point is beyond the end (pi round), it shall be moved onto the
 *      line that follows (the outbound leg, or the final track from the re-entry fix), the same
 *      length along it from the end. It shall also give the distance of the aircraft from the
 *      segment flown (from the line, or from the circle).
 * @trace HLR-FCS-125, HLR-FCS-340
 */
static azos_f32 ga_ref(const fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *g, azos_f32 l1, azos_f32 *rn,
                       azos_f32 *re)
{
    fcs_ga_geo_t r;
    azos_f32 dev;
    ga_lf(f, &r);
    if ((f->ga_seg == (azos_u8)FMS_GA_SEG_CLIMB) || (f->ga_seg == (azos_u8)FMS_GA_SEG_OUT)) {
        azos_f32 s;
        fcs_fms_ref_line(f->from_n, f->from_e, g->un, g->ue, in->pos_n, in->pos_e, l1, rn, re);
        s = ((*rn - f->from_n) * g->un) + ((*re - f->from_e) * g->ue);
        dev = fcs_absf(g->cross);
        if ((s > g->len) && !((f->ga_seg == (azos_u8)FMS_GA_SEG_CLIMB) && ga_stops(f))) {
            azos_bool first = f->ga_seg == (azos_u8)FMS_GA_SEG_CLIMB;
            fcs_pt_t c = first ? r.c1 : r.c2;
            fcs_pt_t s0 = first ? r.b : r.f2;
            azos_f32 th = atan2f(s0.e - c.e, s0.n - c.n) + (r.dir * fcs_clamp((s - g->len) / r.r, 0.0f, FMS_ARC_AHEAD_MAX));
            *rn = c.n + (r.r * cosf(th));
            *re = c.e + (r.r * sinf(th));
        }
    } else {
        fcs_pt_t c;
        fcs_pt_t s0;
        fcs_pt_t p;
        azos_f32 cov;
        azos_f32 ahead = fcs_clamp(l1 / r.r, 0.0f, FMS_ARC_AHEAD_MAX);
        p.n = in->pos_n;
        p.e = in->pos_e;
        ga_arc(f, &r, &c, &s0);
        cov = fcs_fms_ga_covered(c, s0, r.dir, p);
        dev = fcs_absf(fcs_pt_dist(p, c) - r.r);
        if ((cov + ahead) > FCS_PI) {
            /* beyond the half circle: on the line after it */
            azos_bool first = f->ga_seg == (azos_u8)FMS_GA_SEG_TURN1;
            fcs_pt_t e = first ? r.b2 : r.fx;
            azos_f32 k = first ? -1.0f : 1.0f;
            azos_f32 ex = ((cov + ahead) - FCS_PI) * r.r;
            *rn = e.n + (k * r.u.n * ex);
            *re = e.e + (k * r.u.e * ex);
        } else {
            fcs_fms_ref_arc(c.n, c.e, r.r, r.dir, in->pos_n, in->pos_e, l1, rn, re);
        }
    }
    return dev;
}

/**
 * @brief Lateral commands.
 *
 * @llr LLR-FCS-FMS-028 In forward flight the FMS shall command the bank atan(a / g) of the L1
 *      acceleration toward the reference point of path_ref, or of ga_ref while flying a
 *      go-around's segments (+-FMS_PHI_TURN, a reversal turn at the
 *      planning bank, when the point is behind), with L1 = max(FMS_L1_MIN, FMS_L1_PER_V x ground speed), limited to
 *      +-FMS_PHI_MAX and to FMS_PHI_RATE, and the speed target as forward speed.
 * @llr LLR-FCS-FMS-029 At low speed the FMS shall command the ground velocity along the leg at
 *      the speed target (toward the leg end, back when past it, at fcs_fms_stop_speed of the
 *      distance left on a leg to a stop) plus -FMS_K_XT x cross-track error across it (limited
 *      to FMS_VXT_MAX), with the heading along the leg; the velocity and the heading shall be
 *      given along true north and east at the aircraft (fcs_fix_true of the flight frame).
 * @llr LLR-FCS-FMS-030 A bank command at its limit for FMS_LIM_MS within FMS_LIM_XT of the path
 *      (the leg line, the turn arc while turning, or the go-around segment flown, ga_ref) shall
 *      report the bank guidance limit.
 * @trace HLR-FCS-125, HLR-FCS-132
 */
static void lateral(fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *g, azos_f32 spd)
{
    fcs_fms_cmd_t *c = &f->cmd;
    azos_f32 l1 = FMS_L1_PER_V * g->gs;
    l1 = (l1 > FMS_L1_MIN) ? l1 : FMS_L1_MIN;
    if (in->fwd) {
        azos_f32 rn;
        azos_f32 re;
        azos_f32 phi;
        azos_f32 dev;
        if ((f->phase == (azos_u8)FMS_GO_AROUND) && (f->ga_seg != (azos_u8)FMS_GA_SEG_NONE)) {
            dev = ga_ref(f, in, g, l1, &rn, &re);
        } else {
            path_ref(f, in, g, l1, &rn, &re);
            dev = f->turn ? fcs_absf(hyp(in->pos_n - f->tc_n, in->pos_e - f->tc_e) - f->t_r) : fcs_absf(g->cross);
        }
        phi = atanf(fcs_fms_l1_accel(in->vn, in->ve, rn - in->pos_n, re - in->pos_e) / FCS_G);
        if ((((rn - in->pos_n) * in->vn) + ((re - in->pos_e) * in->ve)) < 0.0f) {
            phi = (phi < 0.0f) ? -FMS_PHI_TURN : FMS_PHI_TURN;
        }
        f->lim_timer = (azos_u16)(((fcs_absf(phi) >= FMS_PHI_MAX) && (dev < FMS_LIM_XT)) ? ((azos_u32)f->lim_timer + 1u)
                                                                                       : 0u);
        phi = fcs_clamp(phi, -FMS_PHI_MAX, FMS_PHI_MAX);
        phi = fcs_rate_limit(phi, f->phi_prev, FMS_PHI_RATE * FMS_DT);
        f->phi_prev = phi;
        c->phi_cmd = phi;
        c->spd_cmd = spd;
    } else {
        azos_f32 s = spd;
        azos_f32 vxt = fcs_clamp(-FMS_K_XT * g->cross, -FMS_VXT_MAX, FMS_VXT_MAX);
        azos_bool stop = !f->fix && (f->phase != (azos_u8)FMS_GO_AROUND) && is_stop(f, f->to);
        azos_f32 tn;
        azos_f32 te;
        if (stop) {
            azos_f32 st = fcs_fms_stop_speed(fcs_absf(g->togo));
            s = (g->togo >= 0.0f) ? ((st < spd) ? st : spd) : -st;
        }
        f->phi_prev = 0.0f;
        f->lim_timer = 0u;
        fcs_fix_true(&f->fx, (g->un * s) - (g->ue * vxt), (g->ue * s) + (g->un * vxt), &c->vn_cmd, &c->ve_cmd);
        fcs_fix_true(&f->fx, g->un, g->ue, &tn, &te);
        c->psi_cmd = fcs_wrap_2pi(atan2f(te, tn));
        c->spd_cmd = spd;
    }
    fms_fault(f, FMS_FLT_BANK_LIMIT, f->to, f->lim_timer >= FMS_STEPS(FMS_LIM_MS));
    c->lat = true;
}

/**
 * @brief The minimum safe altitude of the active leg.
 *
 * @llr LLR-FCS-FMS-261 leg_msa shall give the minimum safe altitude of the route leg the active
 *      path point belongs to (the leg to the route waypoint it is or leads to) and return true
 *      when that leg declares one; the leg to the landing point never does.
 * @trace HLR-FCS-256, HLR-FCS-257
 */
static azos_bool leg_msa(const fcs_fms_t *f, azos_f32 *msa)
{
    azos_bool has = false;
    *msa = 0.0f;
    if (f->loaded && (f->np > 0u) && (f->to < f->np)) {
        azos_u8 w = f->pt[f->to].wpt;
        if ((w < HAL_ROUTE_MAX) && f->msa_ok[w]) {
            has = true;
            *msa = f->msa[w];
        }
    }
    return has;
}

/**
 * @brief The lowest altitude the vertical path may have on the active leg.
 *
 * @llr LLR-FCS-FMS-262 On a leg that declares a minimum safe altitude, msa_floor shall return the
 *      lower of that minimum and the approach path to the landing point (the landing point's
 *      altitude plus fcs_fms_app_height of the route distance to it, taken ahead by the given
 *      look-ahead): the descent necessary for the landing is the one way below the minimum. It
 *      shall return FMS_ALT_MIN on a leg without one.
 * @trace HLR-FCS-256
 */
static azos_f32 msa_floor(const fcs_fms_t *f, const fms_geo_t *g, azos_f32 ahead)
{
    azos_f32 m;
    azos_f32 fl = FMS_ALT_MIN;
    if (leg_msa(f, &m)) {
        azos_f32 d = g->d_land - ahead;
        azos_f32 app = f->alt_msl[f->np - 1u] + fcs_fms_app_height(d);
        fl = (app < m) ? app : m;
    }
    return fl;
}

/**
 * @brief Vertical commands.
 *
 * @llr LLR-FCS-FMS-285 When the active leg changes, the altitude target of the step before
 *      shall be kept as the top of a descent ramp; on the new leg the altitude target shall not
 *      be below that altitude less FMS_TAN_DESC times the distance flown on the leg, until the
 *      leg's own vertical path (with its minimum safe altitude) is at or above the ramp.
 * @llr LLR-FCS-FMS-031 The altitude target shall be the go-around's altitude (fcs_fms_t::ga_alt) in GO_AROUND,
 *      the hover height above the landing point in LANDING and path_alt otherwise, and never
 *      below FMS_FLOOR_HGT above the ground under the aircraft (when the height is valid).
 * @llr LLR-FCS-FMS-032 The vertical-speed command shall be the rate of change of the altitude
 *      target over FMS_T_LOOK of flight along the leg plus FMS_K_H times the altitude error,
 *      limited to -FMS_DESC_MAX and a climb rate of FMS_CLIMB_OEI with one engine inoperative,
 *      else rising from FMS_CLIMB_HOVER in the hover to FMS_CLIMB_MAX at FMS_CLIMB_V.
 * @llr LLR-FCS-FMS-060 In the FMS descent to touchdown with one engine inoperative the altitude
 *      target shall be the landing point and the vertical-speed command shall move toward
 *      -FMS_LAND_VS_OEI at FMS_LAND_VS_RAMP.
 * @llr LLR-FCS-FMS-073 On the vertical descent of a steep approach (fcs_fms_t::steep) the descent
 *      rate shall be limited to PLN_STEEP_VS instead of FMS_DESC_MAX.
 * @llr LLR-FCS-FMS-263 En route (outside GO_AROUND and LANDING) the altitude target shall not be
 *      below msa_floor: a descent toward a lower waypoint ahead waits for the leg that allows it.
 * @trace HLR-FCS-126, HLR-FCS-128, HLR-FCS-129, HLR-FCS-130, HLR-FCS-146, HLR-FCS-256
 */
static azos_f32 vertical(fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *g, azos_f32 level)
{
    fcs_fms_cmd_t *c = &f->cmd;
    azos_f32 floor_alt = in->agl_ok ? ((in->alt - in->agl) + FMS_FLOOR_HGT) : FMS_ALT_MIN;
    azos_f32 h;
    azos_f32 h2;
    azos_f32 climb;
    azos_f32 desc = f->steep ? PLN_STEEP_VS : FMS_DESC_MAX;
    if (f->phase == (azos_u8)FMS_GO_AROUND) {
        h = (f->ga_alt > f->ma_alt) ? f->ga_alt : f->ma_alt;
        h2 = h;
    } else if (f->phase == (azos_u8)FMS_LANDING) {
        h = f->alt_msl[f->np - 1u] + FMS_HOVER_HGT;
        h2 = h;
        if (f->oei_land) {
            h = f->alt_msl[f->np - 1u];
            c->hdot_cmd = fcs_rate_limit(-FMS_LAND_VS_OEI, c->hdot_cmd, FMS_LAND_VS_RAMP * FMS_DT);
            c->alt_tgt = h;
            c->vert = true;
            return h;
        }
    } else {
        azos_f32 ahead = ((g->gs_along > 0.0f) ? g->gs_along : 0.0f) * FMS_T_LOOK;
        azos_f32 m = msa_floor(f, g, 0.0f);
        azos_f32 m2 = msa_floor(f, g, ahead);
        h = path_alt(f, g, level, 0.0f);
        h2 = path_alt(f, g, level, ahead);
        h = (h > m) ? h : m;
        h2 = (h2 > m2) ? h2 : m2;
        if (f->ramp_on && (f->to > 0u)) {
            /* the leg began above its own path: down the descent gradient from there */
            azos_f32 s = f->len[f->to] - g->togo;
            azos_f32 r = f->ramp_alt - (FMS_TAN_DESC * ((s > 0.0f) ? s : 0.0f));
            if (r > h) {
                azos_f32 r2 = r - (FMS_TAN_DESC * ahead);
                h = r;
                h2 = (r2 > h2) ? r2 : h2;
            } else {
                f->ramp_on = false;
            }
        }
    }
    h = (h > floor_alt) ? h : floor_alt;
    h2 = (h2 > floor_alt) ? h2 : floor_alt;
    if (in->oei) {
        climb = FMS_CLIMB_OEI;
    } else if (g->gs < FMS_CLIMB_V) {
        climb = FMS_CLIMB_HOVER + (((FMS_CLIMB_MAX - FMS_CLIMB_HOVER) * g->gs) / FMS_CLIMB_V);
    } else {
        climb = FMS_CLIMB_MAX;
    }
    c->hdot_cmd = fcs_clamp(((h2 - h) / FMS_T_LOOK) + (FMS_K_H * (h - in->alt)), -desc, climb);
    c->alt_tgt = h;
    c->vert = !in->auto_land;
    return h;
}

/**
 * @brief En-route and approach phase.
 *
 * @llr LLR-FCS-FMS-033 On the leg to the landing point within FMS_D_FAF the phase shall be
 *      APPROACH; otherwise DESCENT while the altitude target is more than FMS_DESC_MARGIN below
 *      the leg level, on the descent ramp of LLR-FCS-FMS-285, or the aircraft more than
 *      FMS_CRZ_LEAVE above the target; CLIMB while more
 *      than FMS_CRZ_LEAVE below it (or, already climbing, more than FMS_CRZ_CAPTURE below it); and
 *      CRUISE otherwise.
 * @trace HLR-FCS-120, HLR-FCS-126
 */
static void en_route_phase(fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *g, azos_f32 h_ref,
                           azos_f32 level)
{
    azos_bool last = ((azos_u32)f->to + 1u) == (azos_u32)f->np;
    if (last && (g->d_land <= FMS_D_FAF)) {
        f->phase = (azos_u8)FMS_APPROACH;
    } else if (f->ramp_on || (h_ref < (level - FMS_DESC_MARGIN)) || (in->alt > (h_ref + FMS_CRZ_LEAVE))) {
        f->phase = (azos_u8)FMS_DESCENT;
    } else if ((in->alt < (h_ref - FMS_CRZ_LEAVE)) ||
               ((f->phase == (azos_u8)FMS_CLIMB) && (in->alt < (h_ref - FMS_CRZ_CAPTURE)))) {
        f->phase = (azos_u8)FMS_CLIMB;
    } else {
        f->phase = (azos_u8)FMS_CRUISE;
    }
}

/**
 * @brief Go-around climb-out and return to the approach.
 *
 * @llr LLR-FCS-FMS-296 In GO_AROUND, while a segment is flown, its start and end shall be taken
 *      each step from the racetrack in the flight frame (ga_lf, ga_seg_start) and the leg's
 *      geometry computed again.
 * @llr LLR-FCS-FMS-034 In GO_AROUND, without a segment flown and not hovering (after an
 *      equalisation or a new path), the FMS shall plan and start the go-around again from the
 *      present position (ga_begin), without counting it; the final track shall be that of the
 *      last go-around, or the last path leg's when none was kept.
 * @llr LLR-FCS-FMS-035 At the climb-out's end (no distance to go) the FMS shall fly the first half
 *      circle (from its start b to its end); when the go-around stops there (ga_stops) it shall
 *      instead hover (ga_hold), as it shall at the missed-approach altitude less FMS_MA_CAPTURE
 *      after more than FMS_GA_MAX go-arounds (go-around limit reported).
 * @llr LLR-FCS-FMS-293 Round a half circle by pi (fcs_fms_ga_covered of the present position) the
 *      FMS shall fly the next segment: the outbound leg after the first, from its start to the
 *      start of the second half circle; the second half circle at the outbound leg's end (no
 *      distance to go).
 * @llr LLR-FCS-FMS-294 Round the second half circle by pi, the FMS shall start the final leg at
 *      the re-entry fix, at the missed-approach level (CRUISE, re-entry), end the go-around's
 *      segments and clear the unstable-approach fault and the reports of the go-around flown
 *      (FMS_FLT_GA_OTHER, FMS_FLT_GA_NO_TERRAIN).
 * @trace HLR-FCS-129, HLR-FCS-132, HLR-FCS-340, HLR-FCS-342
 */
static void missed_approach(fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *given)
{
    fcs_ga_geo_t r;
    fcs_pt_t p;
    fms_geo_t lg = *given;
    const fms_geo_t *g = &lg;
    p.n = in->pos_n;
    p.e = in->pos_e;
    if (f->ga_seg != (azos_u8)FMS_GA_SEG_NONE) {
        /* the segment's ends from the racetrack, in the flight frame of this step */
        ga_lf(f, &r);
        if (f->ga_seg == (azos_u8)FMS_GA_SEG_CLIMB) {
            ga_seg_start(f, f->ga_seg, r.a, r.b);
        } else if (f->ga_seg == (azos_u8)FMS_GA_SEG_TURN1) {
            ga_seg_start(f, f->ga_seg, r.b, r.b2);
        } else if (f->ga_seg == (azos_u8)FMS_GA_SEG_OUT) {
            ga_seg_start(f, f->ga_seg, r.b2, r.f2);
        } else {
            ga_seg_start(f, f->ga_seg, r.f2, r.fx);
        }
        geometry(f, in, &lg);
    }
    if ((f->ga_seg == (azos_u8)FMS_GA_SEG_NONE) && !f->ga_hold) {
        if (hyp(f->fin_un, f->fin_ue) < UTL_HALF) {
            /* no go-around kept here: the final track of the path */
            azos_u8 lst = (azos_u8)(f->np - 1u);
            azos_f32 dn = f->pt[lst].n - ((lst > 0u) ? f->pt[lst - 1u].n : in->pos_n);
            azos_f32 de = f->pt[lst].e - ((lst > 0u) ? f->pt[lst - 1u].e : in->pos_e);
            azos_f32 l = hyp(dn, de);
            f->fin_un = (l > FMS_EPS_D) ? (dn / l) : 1.0f;
            f->fin_ue = (l > FMS_EPS_D) ? (de / l) : 0.0f;
        }
        ga_begin(f, in);
    } else if (f->ga_seg == (azos_u8)FMS_GA_SEG_CLIMB) {
        azos_bool cap = (f->ga > FMS_GA_MAX) && (in->alt >= (f->ma_alt - FMS_MA_CAPTURE));
        if ((g->togo <= 0.0f) || cap) {
            if (ga_stops(f)) {
                f->ga_hold = true;
                f->ga_seg = (azos_u8)FMS_GA_SEG_NONE;
                f->fix = false;
            } else {
                ga_lf(f, &r);
                ga_seg_start(f, (azos_u8)FMS_GA_SEG_TURN1, r.b, r.b2);
            }
        }
    } else if (f->ga_seg == (azos_u8)FMS_GA_SEG_OUT) {
        if (g->togo <= 0.0f) {
            ga_lf(f, &r);
            ga_seg_start(f, (azos_u8)FMS_GA_SEG_TURN2, r.f2, r.fx);
        }
    } else if (f->ga_seg != (azos_u8)FMS_GA_SEG_NONE) {
        fcs_pt_t c;
        fcs_pt_t s0;
        ga_lf(f, &r);
        ga_arc(f, &r, &c, &s0);
        if (fcs_fms_ga_covered(c, s0, r.dir, p) >= FCS_PI) {
            if (f->ga_seg == (azos_u8)FMS_GA_SEG_TURN1) {
                ga_seg_start(f, (azos_u8)FMS_GA_SEG_OUT, r.b2, r.f2);
            } else {
                f->from_n = r.fx.n;
                f->from_e = r.fx.e;
                f->from_g = fcs_frame_geo(&f->lf, r.fx.n, r.fx.e);
                f->fix = false;
                f->ga_seg = (azos_u8)FMS_GA_SEG_NONE;
                f->reentry = true;
                f->phase = (azos_u8)FMS_CRUISE;
                fms_fault(f, FMS_FLT_UNSTABLE, 0u, false);
                fms_fault(f, FMS_FLT_GA_OTHER, 0u, false);
                fms_fault(f, FMS_FLT_GA_NO_TERRAIN, 0u, false);
            }
        }
    } else {
        /* hovering in the go-around */
    }
    fms_fault(f, FMS_FLT_GA_LIMIT, f->ga, f->ga > FMS_GA_MAX);
}

/**
 * @brief Landing hover and automatic landing.
 *
 * @llr LLR-FCS-FMS-036 In LANDING the FMS shall hold the position of the landing point (its
 *      WGS-84 position) with HOVER
 *      and engage AUTO LAND once within FMS_LAND_DH of the hover height, FMS_CAPTURE_D of the point
 *      and below FMS_LAND_GS for FMS_LAND_STABLE_MS, or after FMS_LAND_WAIT_MS within
 *      FMS_LAND_WAIT_D of the point; with one engine inoperative it shall start its own descent
 *      to touchdown (LLR-FCS-FMS-060) instead of AUTO LAND.
 * @llr LLR-FCS-FMS-353 While the height above ground is declared invalid (hgt_inv) the FMS shall
 *      not engage AUTO LAND: it holds the hover over the landing point.
 * @trace HLR-FCS-128, HLR-FCS-353
 */
static void landing(fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *g, fcs_fms_out_t *out)
{
    azos_f32 h_hover = f->cmd.alt_tgt;
    azos_bool stable = (fcs_absf(in->alt - h_hover) < FMS_LAND_DH) && (g->d_wpt < FMS_CAPTURE_D) &&
                  (g->gs < FMS_LAND_GS);
    f->stable = (azos_u16)(stable ? ((azos_u32)f->stable + 1u) : 0u);
    if (f->timer < AZOS_U16_MAX) {
        f->timer++;
    }
    out->hold = true;
    out->hold_g = f->gpt[f->to];
    out->ap_set = (azos_u16)(out->ap_set | AP_HOVER);
    if ((f->stable >= FMS_STEPS(FMS_LAND_STABLE_MS)) ||
        ((f->timer >= FMS_STEPS(FMS_LAND_WAIT_MS)) && (g->d_wpt < FMS_LAND_WAIT_D))) {
        if (in->oei || f->oei_land) {
            f->oei_land = true;
        } else if (!in->hgt_inv) {
            out->ap_set = (azos_u16)(out->ap_set | AP_AUTO_LAND);
        } else {
            /* no height above ground: the hover is held (HLR-FCS-353) */
        }
    }
}

/**
 * @brief One airborne mission step with the FMS engaged.
 *
 * @llr LLR-FCS-FMS-037 After AUTO T/O ends the phase shall change from TAKEOFF to CLIMB; while
 *      AUTO T/O is engaged the FMS shall command nothing.
 * @llr LLR-FCS-FMS-038 En route the FMS shall sequence the legs, set the phase, monitor the gates
 *      and, on the final leg in APPROACH, change to LANDING within FMS_CAPTURE_D of the landing
 *      point below FMS_CAPTURE_GS ground speed.
 * @llr LLR-FCS-FMS-039 While hovering at a hover point, in the landing hover or in the hover after
 *      the go-around limit, the FMS shall hold the position (HOVER) and give no lateral command;
 *      otherwise it shall give lateral commands and drop HOVER.
 * @llr LLR-FCS-FMS-040 Past a hover or landing point by more than FMS_SEQ_OVERSHOOT along the
 *      track (outside a go-around) the FMS shall report a sequencing error; with the active
 *      waypoint outside the route it shall report it and make the landing point active.
 * @llr LLR-FCS-FMS-041 In DESCENT and APPROACH an altitude more than FMS_PATH_DEV_MAX off the
 *      target shall report the vertical guidance limit.
 * @llr LLR-FCS-FMS-074 The active leg shall be the vertical descent of a steep approach when it
 *      leads to the last point of the path and the point before it has the steep flag
 *      (PLN_F_STEEP).
 * @trace HLR-FCS-120, HLR-FCS-124, HLR-FCS-128, HLR-FCS-129, HLR-FCS-132, HLR-FCS-146
 */
static void mission(fcs_fms_t *f, const fcs_fms_in_t *in, fcs_fms_out_t *out, fms_geo_t *g)
{
    azos_f32 level;
    azos_f32 spd;
    azos_f32 h_ref;
    azos_bool hold;
    azos_bool overshoot;

    if (f->to >= f->np) {
        fms_fault(f, FMS_FLT_SEQUENCE, f->to, true);
        f->to = (azos_u8)(f->np - 1u);
        geometry(f, in, g);
    }
    if (f->phase == (azos_u8)FMS_TAKEOFF) {
        if (!in->auto_to) {
            f->phase = (azos_u8)FMS_CLIMB;
        }
    }
    f->pl_ok = false;
    if (f->phase != (azos_u8)FMS_TAKEOFF) {
        if (f->phase == (azos_u8)FMS_GO_AROUND) {
            missed_approach(f, in, g);
        } else if (f->phase != (azos_u8)FMS_LANDING) {
            azos_u8 was = f->to;
            sequencing(f, g);
            if (f->to != was) {
                f->ramp_on = true;
                f->ramp_alt = f->cmd.alt_tgt;
            }
        } else {
            /* landing hover */
        }
        geometry(f, in, g);
        f->steep = (f->to > 0u) && (((azos_u32)f->to + 1u) == (azos_u32)f->np) &&
                   ((f->pt[f->to - 1u].flags & (azos_u8)PLN_F_STEEP) != 0u);
        level = (f->reentry && (((azos_u32)f->to + 1u) == (azos_u32)f->np)) ? f->ma_alt
                                                                          : leg_level(f, f->to);
        climb_state(f, in);
        spd = speed_grant(f, in, speed_target(f, in, g));
        h_ref = vertical(f, in, g, level);
        if ((f->phase != (azos_u8)FMS_GO_AROUND) && (f->phase != (azos_u8)FMS_LANDING)) {
            en_route_phase(f, in, g, h_ref, level);
            gates(f, in, g, h_ref, spd);
            if ((f->phase == (azos_u8)FMS_APPROACH) && (g->d_wpt < FMS_CAPTURE_D) &&
                (g->gs < FMS_CAPTURE_GS)) {
                f->phase = (azos_u8)FMS_LANDING;
                f->timer = 0u;
                f->stable = 0u;
                f->oei_land = false;
                h_ref = vertical(f, in, g, level);
            }
        }
        if (f->phase == (azos_u8)FMS_GO_AROUND) {
            geometry(f, in, g); /* a go-around begun this step flies its climb-out */
            spd = speed_grant(f, in, speed_target(f, in, g));
            h_ref = vertical(f, in, g, level);
        }
        hold = f->dwell || f->ga_hold || (f->phase == (azos_u8)FMS_LANDING);
        if (f->phase == (azos_u8)FMS_LANDING) {
            landing(f, in, g, out);
        } else if (f->dwell) {
            out->hold = true;
            out->hold_g = f->gpt[f->to];
            out->ap_set = (azos_u16)(out->ap_set | AP_HOVER);
        } else if (f->ga_hold) {
            out->ap_set = (azos_u16)(out->ap_set | AP_HOVER);
        } else {
            out->ap_clr = (azos_u16)(out->ap_clr | AP_HOVER);
        }
        if (!hold) {
            lateral(f, in, g, spd);
        }
        f->tlm.spd_tgt = spd;
        overshoot = (f->phase != (azos_u8)FMS_GO_AROUND) && is_stop(f, f->to) &&
                    (g->togo < -FMS_SEQ_OVERSHOOT);
        fms_fault(f, FMS_FLT_SEQUENCE, f->to, overshoot);
        fms_fault(f, FMS_FLT_PATH_LIMIT, f->to,
                  ((f->phase == (azos_u8)FMS_DESCENT) || (f->phase == (azos_u8)FMS_APPROACH)) &&
                      (fcs_absf(in->alt - h_ref) > FMS_PATH_DEV_MAX));
    }
}

/**
 * @brief Route upload: validation, cross-lane agreement and loading.
 *
 * @llr LLR-FCS-FMS-042 A route read through the HAL with a non-zero upload number and a number or
 *      CRC different from the last upload seen shall be validated with fcs_fms_route_check and,
 *      when valid, kept as the candidate; the wait for agreement shall restart.
 * @llr LLR-FCS-FMS-043 Each validation failure shall be reported as its own fault (CRC, count,
 *      value, type, landing point, leg, final leg, minimum safe altitude) with the failing
 *      waypoint, while that upload is the latest.
 * @llr LLR-FCS-FMS-044 A valid candidate shall be loaded when every other fresh, operating lane
 *      reports the same upload number and CRC with a valid result; until then the status shall
 *      be PENDING and, after FMS_AGREE_MS, MISMATCH with the lane-mismatch fault reporting the
 *      disagreeing lanes. Loading shall restart the mission legs from the present position;
 *      when the HAL reads obstacle lists, the route shall be handed to the path planning
 *      (fcs_fms_path_route) instead.
 * @trace HLR-FCS-121, HLR-FCS-122, HLR-FCS-132, HLR-FCS-140
 */
static void upload(fcs_fms_t *f, const fcs_fms_in_t *in)
{
    azos_u8 mism = 0u;
    azos_u8 j;
    const hal_route_t *r = in->route;
    fcs_route_stat_t own;

    if (in->route_rd && (r != NULL) && (r->id != 0u) && ((r->id != f->own_id) || (r->crc != f->own_crc))) {
        azos_u8 bad = 0u;
        f->own_id = r->id;
        f->own_crc = r->crc;
        f->own_stat = (azos_u8)fcs_fms_route_check(r, &bad);
        f->bad = bad;
        f->pend = 0u;
        if (f->own_stat == (azos_u8)ROUTE_OK) {
            f->cand = *r;
        }
    }
    own = (fcs_route_stat_t)f->own_stat;
    fms_fault(f, FMS_FLT_ROUTE_CRC, f->bad, own == ROUTE_E_CRC);
    fms_fault(f, FMS_FLT_ROUTE_COUNT, f->bad, own == ROUTE_E_COUNT);
    fms_fault(f, FMS_FLT_ROUTE_VALUE, f->bad, own == ROUTE_E_VALUE);
    fms_fault(f, FMS_FLT_ROUTE_TYPE, f->bad, own == ROUTE_E_TYPE);
    fms_fault(f, FMS_FLT_ROUTE_LAND, f->bad, own == ROUTE_E_LAND);
    fms_fault(f, FMS_FLT_ROUTE_LEG, f->bad, own == ROUTE_E_LEG);
    fms_fault(f, FMS_FLT_ROUTE_FINAL, f->bad, own == ROUTE_E_FINAL);
    fms_fault(f, FMS_FLT_ROUTE_TERRAIN, f->bad, own == ROUTE_E_TERRAIN);

    if (f->own_id == 0u) {
        f->stat = (azos_u8)ROUTE_NONE;
    } else if (own != ROUTE_OK) {
        f->stat = (azos_u8)own;
    } else if (f->loaded && (f->route.id == f->own_id) && (f->route.crc == f->own_crc)) {
        f->stat = (azos_u8)ROUTE_OK;
    } else {
        for (j = 0u; (j < in->n_peer) && (j < FMS_PEERS); j++) {
            if ((in->peer_id[j] != f->own_id) || (in->peer_crc[j] != f->own_crc) ||
                (in->peer_stat[j] != (azos_u8)ROUTE_OK)) {
                mism = (azos_u8)(mism | (1u << ((in->peer_lane[j] < HAL_LANES) ? in->peer_lane[j] : 0u)));
            }
        }
        if (mism == 0u) {
            if (in->obst_sup) {
                fcs_fms_path_route(f);
            } else {
                fcs_fms_load(f, &f->cand);
                fcs_fms_from_here(f, in);
            }
            f->stat = (azos_u8)ROUTE_OK;
        } else {
            if (f->pend < AZOS_U16_MAX) {
                f->pend++;
            }
            f->stat = (azos_u8)((f->pend >= FMS_STEPS(FMS_AGREE_MS)) ? ROUTE_E_MISMATCH : ROUTE_PENDING);
        }
    }
    fms_fault(f, FMS_FLT_ROUTE_MISMATCH, mism, f->stat == (azos_u8)ROUTE_E_MISMATCH);
}

/**
 * @brief Time estimate to touchdown.
 *
 * @llr LLR-FCS-FMS-045 The time estimate shall be the distance left on the active leg (on a
 *      go-around's way, the way left to the re-entry fix, ga_rest, and then the fix's distance over
 *      FMS_V_APP) over the
 *      ground speed when above FMS_ETA_FRAC of the leg speed and the leg speed otherwise (at
 *      least FMS_ETA_V_MIN) plus each later
 *      leg's length over its speed (limited to FMS_V_OEI with one engine inoperative) plus
 *      FMS_ETA_LAND.
 * @trace HLR-FCS-131
 */
static azos_f32 eta(const fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *g)
{
    azos_f32 v = f->pt[f->to].spd;
    azos_f32 t;
    azos_u8 k;
    azos_f32 togo = f->fix ? (g->d_land - f->ga_fix) : ((g->togo > 0.0f) ? g->togo : 0.0f);
    if (f->started && (g->gs > (FMS_ETA_FRAC * v))) {
        v = g->gs;
    }
    v = (v > FMS_ETA_V_MIN) ? v : FMS_ETA_V_MIN;
    t = togo / v;
    if (f->fix) {
        t += f->ga_fix / FMS_V_APP;
    }
    for (k = (azos_u8)(f->to + 1u); k < f->np; k++) {
        azos_f32 s = f->pt[k].spd;
        if (in->oei && (s > FMS_V_OEI)) {
            s = FMS_V_OEI;
        }
        t += f->len[k] / s;
    }
    return t + FMS_ETA_LAND;
}

/**
 * @brief Telemetry.
 *
 * @llr LLR-FCS-FMS-046 The FMS telemetry shall give the phase, the route status, the route
 *      waypoint the active path point leads to, the waypoint count, the flags, the go-arounds,
 *      the failing waypoint of a rejected upload, the loaded upload number, the
 *      distance to go, the time estimate, the cross-track error (from the turn circle while
 *      turning), the altitude target and its deviation, the speed target, the distance to the
 *      active waypoint, the desired track (a true bearing at the aircraft) and the distance to
 *      the top of descent, the minimum safe altitude of the active leg, the minimum that applies
 *      now and whether the aircraft is reported below it, in GO_AROUND the go-around's side, its
 *      nearer fix, its straight climb and its terrain not checked (FMS_F2_GA_*), then the path
 *      (fcs_fms_path_tlm). On a half circle of a go-around the cross-track error and the desired
 *      track shall be those of its circle.
 * @trace HLR-FCS-131, HLR-FCS-146, HLR-FCS-257, HLR-FCS-342, HLR-FCS-343
 */
static void telemetry(fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *g, azos_bool engaged)
{
    fcs_fms_tlm_t *t = &f->tlm;
    azos_u8 fl = 0u;
    t->phase = f->phase;
    t->route_stat = f->stat;
    t->leg = (f->np > 0u) ? f->pt[f->to].wpt : 0u;
    t->n_wpt = (azos_u8)(f->loaded ? f->route.n : 0u);
    t->go_arounds = f->ga;
    t->bad = f->bad;
    t->route_id = f->loaded ? f->route.id : 0u;
    if (engaged) {
        fl = (azos_u8)(fl | FMS_F_ENGAGED);
    }
    if (f->avail) {
        fl = (azos_u8)(fl | FMS_F_AVAIL);
    }
    if (in->oei) {
        fl = (azos_u8)(fl | FMS_F_OEI);
    }
    if (f->turn) {
        fl = (azos_u8)(fl | FMS_F_TURN);
    }
    if (f->gates) {
        fl = (azos_u8)(fl | FMS_F_GATES);
    }
    if (f->gate_bits != 0u) {
        fl = (azos_u8)(fl | FMS_F_UNSTABLE);
    }
    if (f->dwell || f->ga_hold) {
        fl = (azos_u8)(fl | FMS_F_HOLD);
    }
    if (f->fix) {
        fl = (azos_u8)(fl | FMS_F_FIX);
    }
    t->flags = fl;
    {
        azos_f32 m;
        azos_u8 f2 = 0u;
        if (leg_msa(f, &m)) {
            f2 = (azos_u8)(f2 | FMS_F2_MSA);
        }
        if ((f->flt.active & ((azos_u32)1u << (azos_u32)FMS_FLT_BELOW_MSA)) != 0u) {
            f2 = (azos_u8)(f2 | FMS_F2_BELOW_MSA);
        }
        if (f->fuel_pred) {
            f2 = (azos_u8)(f2 | FMS_F2_FUEL);
        }
        if (f->fuel_low) {
            f2 = (azos_u8)(f2 | FMS_F2_FUEL_LOW);
        }
        if (f->phase == (azos_u8)FMS_GO_AROUND) {
            if (f->ga_dir < 0.0f) {
                f2 = (azos_u8)(f2 | FMS_F2_GA_LEFT);
            }
            if ((f->ga_way == (azos_u8)FMS_GA_RIGHT_NEAR) || (f->ga_way == (azos_u8)FMS_GA_LEFT_NEAR)) {
                f2 = (azos_u8)(f2 | FMS_F2_GA_NEAR);
            }
            if (f->ga_way == (azos_u8)FMS_GA_STRAIGHT) {
                f2 = (azos_u8)(f2 | FMS_F2_GA_STRAIGHT);
            }
            if (!f->ga_tmin_ok) {
                f2 = (azos_u8)(f2 | FMS_F2_GA_NO_TERR);
            }
        }
        t->flags2 = f2;
        t->msa = m;
        t->min_alt = f->min_alt;
        t->fuel_dest = f->fuel_pred ? f->fuel_dest : 0.0f;
        t->fuel_res = f->fuel_pred ? f->fuel_res : 0.0f;
    }
    if (f->loaded && (f->np > 0u)) {
        azos_f32 level = leg_level(f, f->to);
        azos_f32 h = path_alt(f, g, level, 0.0f);
        azos_f32 cn = g->un;
        azos_f32 ce = g->ue;
        azos_f32 tn;
        azos_f32 te;
        t->dtg = g->d_land;
        t->eta = eta(f, in, g);
        if ((f->ga_seg == (azos_u8)FMS_GA_SEG_TURN1) || (f->ga_seg == (azos_u8)FMS_GA_SEG_TURN2)) {
            fcs_ga_geo_t r;
            fcs_pt_t c;
            fcs_pt_t s0;
            ga_lf(f, &r);
            ga_arc(f, &r, &c, &s0);
            t->xte = r.dir * (r.r - hyp(in->pos_n - c.n, in->pos_e - c.e));
            cn = r.dir * (c.e - in->pos_e);
            ce = r.dir * (in->pos_n - c.n);
        } else if (f->turn) {
            t->xte = f->t_dir * (f->t_r - hyp(in->pos_n - f->tc_n, in->pos_e - f->tc_e));
            cn = f->t_dir * (f->tc_e - in->pos_e);
            ce = f->t_dir * (in->pos_n - f->tc_n);
        } else {
            t->xte = g->cross;
        }
        fcs_fix_true(&f->fx, cn, ce, &tn, &te);
        t->crs = fcs_wrap_2pi(atan2f(te, tn));
        t->wpt_dist = g->d_wpt;
        if (f->started && f->cmd.vert) {
            t->alt_tgt = f->cmd.alt_tgt;
        } else if (!f->started) {
            t->alt_tgt = h;
            t->spd_tgt = f->pt[f->to].spd;
        } else {
            /* keep the last target */
        }
        t->path_dev = in->alt - t->alt_tgt;
        t->tod = (h < (level - FMS_DESC_MARGIN)) ? 0.0f : tod_dist(f, g, level);
    } else {
        t->dtg = 0.0f;
        t->eta = 0.0f;
        t->xte = 0.0f;
        t->wpt_dist = 0.0f;
        t->path_dev = 0.0f;
        t->tod = 0.0f;
    }
    fcs_fms_path_tlm(f);
}

/**
 * @brief Whether another lane's flight-management state is this lane's.
 *
 * @llr LLR-FCS-FMS-064 same_state shall return true when the other lane's active route upload
 *      number and CRC equal this lane's (0 without a loaded route), its path CRC this lane's (0
 *      without a path) and, with a route loaded, its active path point and mission phase equal
 *      this lane's.
 * @trace HLR-FCS-212, HLR-FCS-213, HLR-FCS-140
 */
static azos_bool same_state(const fcs_fms_t *f, const fcs_fms_in_t *in, azos_u8 j)
{
    azos_u32 id = f->loaded ? f->route.id : 0u;
    azos_u32 crc = f->loaded ? f->route.crc : 0u;
    azos_u32 pc = (f->np > 0u) ? f->path_crc : 0u;
    azos_bool same = (in->eq_id[j] == id) && (in->eq_crc[j] == crc) && (in->eq_path_crc[j] == pc);
    if (same && f->loaded) {
        same = (in->eq_leg[j] == f->to) && (in->eq_phase[j] == f->phase);
    }
    return same;
}

/**
 * @brief Whether the other lanes all report the state of the first one.
 *
 * @llr LLR-FCS-FMS-065 peers_agree shall return true when at least FMS_EQ_MIN_PEERS other lanes
 *      are compared and each reports the active route, path, path point and phase of the first
 *      one.
 * @trace HLR-FCS-212
 */
static azos_bool peers_agree(const fcs_fms_in_t *in, azos_u8 n)
{
    azos_bool agree = n >= FMS_EQ_MIN_PEERS;
    azos_u8 j;
    for (j = 1u; (j < n) && agree; j++) {
        agree = (in->eq_id[j] == in->eq_id[0]) && (in->eq_crc[j] == in->eq_crc[0]) &&
                (in->eq_path_crc[j] == in->eq_path_crc[0]) && (in->eq_leg[j] == in->eq_leg[0]) &&
                (in->eq_phase[j] == in->eq_phase[0]);
    }
    return agree;
}

/**
 * @brief Take the active leg and mission phase of the other lanes.
 *
 * @llr LLR-FCS-FMS-066 adopt shall make the other lanes' active path point (limited to the last
 *      point of the path) and mission phase this lane's, start the leg at the point before it
 *      (keeping the start of a leg to point 0), end any turn, dwell, go-around segment or
 *      re-entry fix in progress, mark the mission started unless the phase is PREFLIGHT or
 *      LANDED, and count one equalisation.
 * @trace HLR-FCS-212
 */
static void adopt(fcs_fms_t *f, azos_u8 leg, azos_u8 phase)
{
    azos_u8 to = (leg < f->np) ? leg : (azos_u8)(f->np - 1u);
    if (to > 0u) {
        f->from_n = f->pt[to - 1u].n;
        f->from_e = f->pt[to - 1u].e;
        f->from_g = f->gpt[to - 1u];
    }
    f->to = to;
    if (phase < (azos_u8)FMS_PHASE_COUNT) {
        f->phase = phase;
    }
    f->started = (f->phase != (azos_u8)FMS_PREFLIGHT) && (f->phase != (azos_u8)FMS_LANDED);
    f->ramp_on = false;
    if (!f->started) {
        f->dep_ok = false;
    }
    f->turn = false;
    f->dwell = false;
    f->fix = false;
    f->ga_seg = (azos_u8)FMS_GA_SEG_NONE;
    f->timer = 0u;
    if (f->eq_count < AZOS_U16_MAX) {
        f->eq_count++;
    }
}

/**
 * @brief Cross-lane equalisation and monitoring of the flight-management state.
 *
 * @llr LLR-FCS-FMS-067 equalise shall compare this lane's state, before the step, with that of
 *      every other operating lane whose command message is fresh (same_state); the disagreeing
 *      lanes shall be recorded, bit per lane.
 * @llr LLR-FCS-FMS-068 When this lane has a route and a path loaded, disagrees with every
 *      compared lane, and those lanes agree among themselves (peers_agree) on this lane's route
 *      and path, for FMS_EQ_MS, this lane shall take their active path point and phase (adopt)
 *      and then agree.
 * @llr LLR-FCS-FMS-069 A disagreement left for FMS_DISAGREE_MS shall report FMS_FLT_DISAGREE
 *      with the disagreeing lanes; the fault shall clear in the first step without disagreement.
 * @trace HLR-FCS-212, HLR-FCS-213
 */
static void equalise(fcs_fms_t *f, const fcs_fms_in_t *in)
{
    azos_u8 n = (in->n_eq < FMS_PEERS) ? in->n_eq : (azos_u8)FMS_PEERS;
    azos_u8 dis = 0u;
    azos_u8 n_dis = 0u;
    azos_u8 j;
    for (j = 0u; j < n; j++) {
        if (!same_state(f, in, j)) {
            dis = (azos_u8)(dis | (azos_u8)(1u << ((in->eq_lane[j] < HAL_LANES) ? in->eq_lane[j] : 0u)));
            n_dis++;
        }
    }
    if (f->loaded && (f->np > 0u) && (n_dis == n) && peers_agree(in, n) && (in->eq_id[0] == f->route.id) &&
        (in->eq_crc[0] == f->route.crc) && (in->eq_path_crc[0] == f->path_crc)) {
        if (f->eq_timer < AZOS_U16_MAX) {
            f->eq_timer++;
        }
        if (f->eq_timer >= FMS_STEPS(FMS_EQ_MS)) {
            adopt(f, in->eq_leg[0], in->eq_phase[0]);
            f->eq_timer = 0u;
            dis = 0u;
        }
    } else {
        f->eq_timer = 0u;
    }
    if (dis == 0u) {
        f->dis_timer = 0u;
    } else if (f->dis_timer < AZOS_U16_MAX) {
        f->dis_timer++;
    } else {
        /* saturated */
    }
    f->dis_lanes = dis;
    fms_fault(f, FMS_FLT_DISAGREE, dis, f->dis_timer >= FMS_STEPS(FMS_DISAGREE_MS));
}

/**
 * @brief Minimum safe altitude monitor.
 *
 * @llr LLR-FCS-FMS-264 In a mission (started, whoever is flying), airborne, with finite
 *      navigation and on a leg that declares a minimum safe altitude, the minimum that applies
 *      shall be the lowest of that minimum, the climb-out line (the altitude at which the mission
 *      started plus FMS_MSA_CLIMB_GRAD times the distance from where it started: the place and
 *      altitude of its first engagement, wherever the aircraft stood, or the route's reference
 *      point and elevation in a lane that took the mission from the other lanes) and the approach
 *      path (the landing point's altitude plus fcs_fms_app_height of the route distance to it);
 *      it shall be 0 (none) otherwise.
 * @llr LLR-FCS-FMS-265 An altitude more than FMS_MSA_TOL below the minimum that applies for
 *      FMS_MSA_MS shall report FMS_FLT_BELOW_MSA with the route waypoint of the leg; the fault
 *      shall clear, and the time restart, in the first step that is not below.
 * @trace HLR-FCS-257
 */
static void msa_monitor(fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *g, azos_bool finite)
{
    azos_f32 m;
    azos_bool on = finite && f->started && !in->on_ground && leg_msa(f, &m);
    azos_bool below = false;
    f->min_alt = 0.0f;
    if (on) {
        azos_f32 line = f->route.elev + (FMS_MSA_CLIMB_GRAD * hyp(in->upos_n, in->upos_e));
        azos_f32 app = f->alt_msl[f->np - 1u] + fcs_fms_app_height(g->d_land);
        azos_f32 lo;
        if (f->dep_ok) {
            line = f->dep_alt + (FMS_MSA_CLIMB_GRAD * geo_dist(f->dep_g, in->pos));
        }
        lo = (line < app) ? line : app;
        f->min_alt = (lo < m) ? lo : m;
        below = in->alt < (f->min_alt - FMS_MSA_TOL);
    }
    if (!below) {
        f->msa_timer = 0u;
    } else if (f->msa_timer < AZOS_U16_MAX) {
        f->msa_timer++;
    } else {
        /* saturated */
    }
    fms_fault(f, FMS_FLT_BELOW_MSA, (f->np > 0u) ? f->pt[(f->to < f->np) ? f->to : 0u].wpt : 0u,
              below && (f->msa_timer >= FMS_STEPS(FMS_MSA_MS)));
}

/**
 * @brief Fuel at the destination.
 *
 * @llr LLR-FCS-FMS-270 In a mission (started), airborne, with finite navigation data, in CRUISE,
 *      DESCENT or APPROACH, neither climbing (LLR-FCS-FMS-280) nor accelerating to the leg's
 *      speed (LLR-FCS-FMS-282), and with valid fuel data, the fuel predicted at the destination
 *      shall be the usable fuel on board less the present burn over the time estimate to
 *      touchdown (LLR-FCS-FMS-045), and the final reserve the cruise's burn over
 *      FMS_FUEL_RESERVE_S: the present burn in CRUISE, kept in DESCENT and APPROACH (the present
 *      one when the mission has no prediction yet). In the other phases of a mission in flight, in a climb or an
 *      acceleration, or without valid fuel data, the last prediction shall stand (the burn of a
 *      climb is not the cruise's, and the time to go at a speed still rising is too long). On the ground, before the mission
 *      starts and after it ends there shall be no prediction and no fault.
 * @llr LLR-FCS-FMS-271 A prediction below the final reserve for FMS_FUEL_MS shall report
 *      FMS_FLT_FUEL_DEST; the fault shall clear when a prediction is at or above the reserve
 *      plus FMS_FUEL_HYST.
 * @trace HLR-FCS-258
 */
static void fuel_monitor(fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *g, azos_bool finite)
{
    azos_bool flying = finite && f->started && !in->on_ground && (f->np > 0u);
    azos_bool steady = ((f->phase == (azos_u8)FMS_CRUISE) || (f->phase == (azos_u8)FMS_DESCENT) ||
                        (f->phase == (azos_u8)FMS_APPROACH)) &&
                       !f->climb_spd && !f->spd_rising;
    if (!flying) {
        f->fuel_pred = false;
        f->fuel_low = false;
        f->fuel_timer = 0u;
    } else if (steady && in->fuel_ok) {
        if ((f->phase == (azos_u8)FMS_CRUISE) || !f->fuel_pred) {
            f->burn_crz = in->burn_kgh; /* the reserve is flown at cruising speed, not in the hover */
        }
        f->fuel_dest = in->fuel_kg - (in->burn_kgh * (eta(f, in, g) / FMS_S_PER_H));
        f->fuel_res = f->burn_crz * (FMS_FUEL_RESERVE_S / FMS_S_PER_H);
        f->fuel_pred = true;
        if (f->fuel_dest < f->fuel_res) {
            if (f->fuel_timer < FMS_STEPS(FMS_FUEL_MS)) {
                f->fuel_timer++;
            } else {
                f->fuel_low = true;
            }
        } else {
            f->fuel_timer = 0u;
            if (f->fuel_dest >= (f->fuel_res + FMS_FUEL_HYST)) {
                f->fuel_low = false;
            }
        }
    } else {
        /* climbing, landing, going around, or no fuel data: the last prediction stands */
    }
    fms_fault(f, FMS_FLT_FUEL_DEST, 0u, f->fuel_low);
}

/**
 * @brief Start the active leg at the present position.
 *
 * @llr LLR-FCS-FMS-254 fcs_fms_from_here shall make the present position, as a WGS-84 position
 *      and in the flight frame, the start of the active leg.
 * @trace HLR-FCS-124, HLR-FCS-251
 */
void fcs_fms_from_here(fcs_fms_t *f, const fcs_fms_in_t *in)
{
    f->from_g = in->pos;
    f->from_n = in->pos_n;
    f->from_e = in->pos_e;
}

/**
 * @brief Centre the flight frame on a path point.
 *
 * @llr LLR-FCS-FMS-255 reframe shall centre the flight frame on the given position, written in
 *      the coordinates of the frame of the route's reference point there (fcs_frame_align), and
 *      give in it every path point and the start of the active leg from their WGS-84 positions;
 *      the centre of a turn being flown and a re-entry fix being flown to shall be kept in place
 *      (their positions taken in the frame before, given in the frame after), and the start of a
 *      go-around's climb-out being flown given from its WGS-84 position.
 * @trace HLR-FCS-251
 */
static void reframe(fcs_fms_t *f, hal_geo_t ref)
{
    azos_bool had = f->lf_ok;
    hal_geo_t tc = ref;
    hal_geo_t fx = ref;
    azos_u8 n = (f->np > PLN_PATH_MAX) ? (azos_u8)PLN_PATH_MAX : f->np;
    azos_u8 k;
    if (had && f->turn) {
        tc = fcs_frame_geo(&f->lf, f->tc_n, f->tc_e);
    }
    if (had && f->fix) {
        fx = fcs_frame_geo(&f->lf, f->fix_n, f->fix_e);
    }
    fcs_frame_align(&f->lf, ref, &f->uf);
    f->lf_ok = true;
    for (k = 0u; k < n; k++) {
        fcs_frame_point(&f->lf, f->gpt[k], &f->pt[k].n, &f->pt[k].e);
    }
    fcs_frame_point(&f->lf, f->from_g, &f->from_n, &f->from_e);
    if (had && f->turn) {
        fcs_frame_point(&f->lf, tc, &f->tc_n, &f->tc_e);
    }
    if (had && f->fix) {
        fcs_frame_point(&f->lf, fx, &f->fix_n, &f->fix_e);
    }
    if (f->ga_seg != (azos_u8)FMS_GA_SEG_NONE) {
        fcs_frame_point(&f->lf, f->ga_ag, &f->ga_an, &f->ga_ae);
    }
}

/**
 * @brief The aircraft in the frames of the route.
 *
 * @llr LLR-FCS-FMS-256 With a route loaded, flight_frame shall give the aircraft's position in
 *      the frame of the route's reference point and the wind and the ground velocity in the axes
 *      of that frame at the aircraft (fcs_frame_fix, fcs_fix_vel); without one the position shall
 *      be 0 and the wind and the ground velocity as given.
 * @llr LLR-FCS-FMS-257 With a path, the flight frame shall be centred on the active path point
 *      (the last one when the active point is beyond the path) whenever it is not (reframe);
 *      without a path it shall be the frame of the route's reference point, or without a route
 *      a frame centred on the aircraft. The aircraft's position and its velocity (given along
 *      true north and east) shall be given in the flight frame, and its fix kept for the
 *      commands of the step.
 * @trace HLR-FCS-251, HLR-FCS-133
 */
static void flight_frame(fcs_fms_t *f, fcs_fms_in_t *w)
{
    if (f->loaded) {
        fcs_fix_t u;
        fcs_frame_fix(&f->uf, w->pos, &u);
        w->upos_n = u.n;
        w->upos_e = u.e;
        fcs_fix_vel(&u, w->wind_n, w->wind_e, &w->uwind_n, &w->uwind_e);
        fcs_fix_vel(&u, w->tvn, w->tve, &w->uvel_n, &w->uvel_e);
    } else {
        w->upos_n = 0.0f;
        w->upos_e = 0.0f;
        w->uwind_n = w->wind_n;
        w->uwind_e = w->wind_e;
        w->uvel_n = w->tvn;
        w->uvel_e = w->tve;
    }
    if (f->loaded && (f->np > 0u)) {
        azos_u8 k = (f->to < f->np) ? f->to : (azos_u8)(f->np - 1u);
        if (!f->lf_ok || !fcs_geo_same(f->lf.ref, f->gpt[k])) {
            reframe(f, f->gpt[k]);
        }
    } else if (f->loaded) {
        f->lf = f->uf;
        f->lf_ok = false;
    } else {
        fcs_frame_set(&f->lf, w->pos);
        f->lf_ok = false;
    }
    fcs_frame_fix(&f->lf, w->pos, &f->fx);
    w->pos_n = f->fx.n;
    w->pos_e = f->fx.e;
    fcs_fix_vel(&f->fx, w->tvn, w->tve, &w->vn, &w->ve);
}

/**
 * @brief One flight-management step (40 Hz).
 *
 * @llr LLR-FCS-FMS-047 Each step shall process the route upload; with a navigation input that is
 *      not finite, or a position that is not usable (fcs_geo_valid), it shall report it, drop the
 *      FMS mode with a disconnect annunciation and give no command.
 * @llr LLR-FCS-FMS-258 Each step shall work on a copy of its inputs in which the position and
 *      the velocity are those of the flight frame (flight_frame), set again after the upload
 *      and after the path planning when they changed the path. Without a valid position the
 *      route's reference point shall stand for it (the frame centre without a route).
 * @llr LLR-FCS-FMS-048 The FMS mode shall be available with a route loaded, its path ready and
 *      valid navigation: in flight, or on the ground in GROUND_RUN before the mission (phase
 *      PREFLIGHT).
 * @llr LLR-FCS-FMS-049 With the FMS engaged and navigation invalid the FMS shall report it and
 *      drop the FMS mode with a disconnect annunciation.
 * @llr LLR-FCS-FMS-283 At every engagement the speed granted above FMS_V_CLIMB
 *      (LLR-FCS-FMS-282) shall start at the ground speed's excess over FMS_V_CLIMB (0 when
 *      slower), so that a mission joined at speed keeps it.
 * @llr LLR-FCS-FMS-050 The first engagement of a mission shall start it from waypoint 0 at the
 *      present position, in TAKEOFF on the ground and CLIMB in flight, and keep that position and
 *      the altitude there as the start of the mission (the foot of the climb-out line of
 *      LLR-FCS-FMS-264); a later engagement shall resume the active leg.
 * @llr LLR-FCS-FMS-051 On the ground a mission in TAKEOFF without the FMS engaged shall return to
 *      PREFLIGHT, and a mission in any other phase shall end in LANDED, dropping FMS and HOVER.
 * @llr LLR-FCS-FMS-052 Before the mission the leg to waypoint 0 shall start at the present
 *      position. The commands shall be valid only from an airborne mission step with the FMS
 *      engaged.
 * @llr LLR-FCS-FMS-063 Each step shall run the elevation monitor with finite navigation data
 *      and end by giving the navigation the flight-plan aerodrome elevation and its validity.
 * @llr LLR-FCS-FMS-272 Each step shall run the fuel monitor (fuel_monitor) after the mission
 *      logic, with finite navigation data or without, and the telemetry shall carry the
 *      prediction, the reserve and their flags (FMS_F2_FUEL, FMS_F2_FUEL_LOW).
 * @llr LLR-FCS-FMS-266 Each step shall run the minimum safe altitude monitor (msa_monitor),
 *      with navigation data that is not finite as not below.
 * @llr LLR-FCS-FMS-070 Each step shall begin with the cross-lane equalisation (equalise).
 * @llr LLR-FCS-FMS-075 After the route upload each step shall run the path planning
 *      (fcs_fms_path_step); every engagement shall be given to it (fcs_fms_path_engage, the first
 *      of a mission marked), the obstacle proximity monitor shall run before the mission step
 *      (fcs_fms_prox), and an airborne mission step with the FMS engaged shall fly the FMS's own
 *      hover hold (fcs_fms_path_hold) instead of the path while there is one.
 * @trace HLR-FCS-120, HLR-FCS-123, HLR-FCS-131, HLR-FCS-132, HLR-FCS-134, HLR-FCS-212,
 *        HLR-FCS-140, HLR-FCS-147, HLR-FCS-148, HLR-FCS-251, HLR-FCS-257
 */
void fcs_fms_step(fcs_fms_t *f, const fcs_fms_in_t *given, fcs_fms_out_t *out)
{
    fms_geo_t g;
    fcs_fms_in_t w = *given;
    const fcs_fms_in_t *in = &w;
    azos_bool finite = fcs_geo_valid(given->pos) && fcs_finite(given->alt) && fcs_finite(given->agl) &&
                       fcs_finite(given->vn) && fcs_finite(given->ve);
    azos_bool engaged;

    (void)memset(out, 0, sizeof(*out));
    (void)memset(&g, 0, sizeof(g));
    f->cmd.lat = false;
    f->cmd.vert = false;
    w.tvn = finite ? given->vn : 0.0f;
    w.tve = finite ? given->ve : 0.0f;
    if (!finite || !given->pos_ok) {
        /* a usable position for the frames: nothing is planned or flown with it */
        w.pos = f->loaded ? f->up.ref : f->lf.ref;
    }
    equalise(f, in);
    upload(f, in);
    flight_frame(f, &w);
    fcs_fms_path_step(f, in);
    if (!f->lf_ok) {
        flight_frame(f, &w);
    }
    fms_fault(f, FMS_FLT_NAV_RANGE, 0u, !finite);
    if (!finite) {
        if (in->engaged) {
            out->ap_clr = (azos_u16)AP_FMS;
            out->disc = true;
        }
        f->avail = false;
        f->was_engaged = false;
    } else {
        f->avail = f->loaded && (f->np > 0u) && (f->pstate == (azos_u8)PATH_READY) && in->nav_ok &&
                   (!in->on_ground || (in->gnd_run && !f->started && (f->phase == (azos_u8)FMS_PREFLIGHT)));
        fms_fault(f, FMS_FLT_NAV_LOST, 0u, (in->engaged || f->started) && !in->nav_ok);
        engaged = in->engaged && in->nav_ok && f->loaded && (f->np > 0u);
        if (in->engaged && !engaged) {
            out->ap_clr = (azos_u16)AP_FMS;
            out->disc = true;
        }
        if (!f->started && (f->np > 0u) && (f->phase == (azos_u8)FMS_PREFLIGHT)) {
            if (f->to != 0u) {
                f->to = 0u;
                flight_frame(f, &w);
            }
            fcs_fms_from_here(f, in);
        }
        if (engaged && !f->was_engaged && !f->started) {
            f->started = true;
            f->to = 0u;
            fcs_fms_from_here(f, in);
            f->climb_spd = false;
            f->ramp_on = false;
            f->dep_ok = true;
            f->dep_g = in->pos;
            f->dep_alt = in->alt;
            f->ga = 0u;
            f->turn = false;
            f->dwell = false;
            f->fix = false;
            f->reentry = false;
            f->ga_hold = false;
            f->ga_seg = (azos_u8)FMS_GA_SEG_NONE;
            f->ga_way = (azos_u8)FMS_GA_NONE;
            f->gates = false;
            f->gate_timer = 0u;
            f->lim_timer = 0u;
            f->phi_prev = 0.0f;
            f->flt.active = f->flt.active & ~(((azos_u32)1u << FMS_FLT_UNSTABLE) |
                                              ((azos_u32)1u << FMS_FLT_GA_LIMIT) |
                                              ((azos_u32)1u << FMS_FLT_GA_STRAIGHT) |
                                              ((azos_u32)1u << FMS_FLT_GA_OTHER) |
                                              ((azos_u32)1u << FMS_FLT_GA_NO_TERRAIN));
            f->phase = (azos_u8)(in->on_ground ? FMS_TAKEOFF : FMS_CLIMB);
            fcs_fms_path_engage(f, in, true);
        } else if (engaged && !f->was_engaged) {
            fcs_fms_path_engage(f, in, false);
        } else {
            /* no new engagement */
        }
        if (engaged && !f->was_engaged) {
            azos_f32 v = hyp(in->vn, in->ve);
            f->spd_grant = (v > FMS_V_CLIMB) ? (v - FMS_V_CLIMB) : 0.0f;
        }
        if (f->np > 0u) {
            geometry(f, in, &g);
        }
        fcs_fms_prox(f, in, engaged);
        if (f->started && in->on_ground) {
            if (f->phase == (azos_u8)FMS_TAKEOFF) {
                if (!engaged) {
                    f->started = false;
                    f->dep_ok = false;
                    f->phase = (azos_u8)FMS_PREFLIGHT;
                }
            } else {
                f->started = false;
                f->dep_ok = false;
                f->phase = (azos_u8)FMS_LANDED;
                f->oei_land = false;
                out->ap_clr = (azos_u16)(AP_FMS | AP_HOVER);
            }
        } else if (f->started && engaged) {
            if (!fcs_fms_path_hold(f, in, out)) {
                mission(f, in, out, &g);
            }
        } else {
            /* not engaged: state kept */
        }
        f->was_engaged = engaged;
        elev_monitor(f, in);
        msa_monitor(f, in, &g, true);
        fuel_monitor(f, in, &g, true);
        telemetry(f, in, &g, engaged);
    }
    if (!finite) {
        msa_monitor(f, in, &g, false);
        fuel_monitor(f, in, &g, false);
    }
    f->elev_ok = fcs_fms_field_elev(f, &f->elev);
}

/**
 * @brief Flight-management process (P0, 40 Hz, first minor frame of each major frame).
 *
 * @llr LLR-FCS-FMS-053 The FMS process shall read the route through the HAL, take the route
 *      status of every other lane whose sensor message is fresh and which is operating, and run
 *      the FMS step on the voted navigation solution, the autopilot modes, the flight phase, the
 *      law and the engine state.
 * @llr LLR-FCS-FMS-054 It shall then apply the step's outputs: engage and drop the autopilot
 *      modes it gives, start the AP DISCONNECT annunciation when asked, and engage position hold
 *      at the point it gives.
 * @llr LLR-FCS-FMS-071 The FMS process shall take, for equalisation, the active route upload
 *      number and CRC, active path point, mission phase, latest obstacle list (upload number,
 *      CRC and check) and path CRC of every other operating lane whose command message is fresh.
 * @llr LLR-FCS-FMS-076 The FMS process shall read the obstacle list through the HAL when the HAL
 *      has the service (marking it supported) and give the step the estimated wind.
 * @llr LLR-FCS-FMS-077 Before the step the FMS process shall run the vision use (fcs_vis_lane_in)
 *      and give the step the sensed obstacles kept; after it, send this lane's vision message
 *      (fcs_vis_lane_out).
 * @trace HLR-FCS-120, HLR-FCS-121, HLR-FCS-122, HLR-FCS-123, HLR-FCS-133, HLR-FCS-212,
 *        HLR-FCS-140, HLR-FCS-141, HLR-FCS-300, HLR-FCS-304
 */
void fcs_proc_fms(void *arg)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_p0_t *p0 = &l->p0;
    const fcs_nav_t *n = &p0->nav;
    hal_route_t r;
    hal_obstacles_t ob;
    fcs_fms_in_t in;
    fcs_fms_out_t out;
    azos_u8 j;

    (void)memset(&in, 0, sizeof(in));
    (void)memset(&r, 0, sizeof(r));
    (void)memset(&ob, 0, sizeof(ob));
    in.route_rd = (l->hal->ops->route_read != NULL) && (l->hal->ops->route_read(l->hal->ctx, &r) == HAL_OK);
    in.route = &r;
    in.obst_sup = l->hal->ops->obstacles_read != NULL;
    in.obst_rd = in.obst_sup && (l->hal->ops->obstacles_read(l->hal->ctx, &ob) == HAL_OK);
    in.obst = &ob;
    fcs_vis_lane_in(l);
    in.sensed = &p0->vis.set;
    for (j = 0u; j < HAL_LANES; j++) {
        if (!l->simplex && (j != l->lane) && p0->sens_fresh[j] &&
            (p0->rx_sens[j].state == (azos_u8)LS_OPERATE) && (in.n_peer < FMS_PEERS)) {
            in.peer_id[in.n_peer] = p0->rx_sens[j].route_id;
            in.peer_crc[in.n_peer] = p0->rx_sens[j].route_crc;
            in.peer_stat[in.n_peer] = p0->rx_sens[j].route_stat;
            in.peer_lane[in.n_peer] = j;
            in.n_peer++;
        }
        if (!l->simplex && (j != l->lane) && p0->cmd_fresh[j] &&
            (p0->rx_cmd[j].state == (azos_u8)LS_OPERATE) && (in.n_eq < FMS_PEERS)) {
            in.eq_id[in.n_eq] = p0->rx_cmd[j].fms_route_id;
            in.eq_crc[in.n_eq] = p0->rx_cmd[j].fms_route_crc;
            in.eq_leg[in.n_eq] = p0->rx_cmd[j].fms_leg;
            in.eq_phase[in.n_eq] = p0->rx_cmd[j].fms_phase;
            in.eq_ob_id[in.n_eq] = p0->rx_cmd[j].fms_obst_id;
            in.eq_ob_crc[in.n_eq] = p0->rx_cmd[j].fms_obst_crc;
            in.eq_ob_stat[in.n_eq] = p0->rx_cmd[j].fms_obst_stat;
            in.eq_path_crc[in.n_eq] = p0->rx_cmd[j].fms_path_crc;
            in.eq_lane[in.n_eq] = j;
            in.n_eq++;
        }
    }
    in.engaged = (p0->ap & AP_FMS) != 0u;
    in.on_ground = p0->v.wow;
    in.gnd_run = p0->phase == PH_GROUND_RUN;
    in.nav_ok = (p0->guid.law == LAW_NORMAL) && n->att_ok && n->vel_ok && n->alt_ok;
    in.auto_to = (p0->ap & AP_AUTO_TO) != 0u;
    in.auto_land = (p0->ap & AP_AUTO_LAND) != 0u;
    in.fwd = p0->fwd_mode;
    in.oei = p0->eng.oei;
    in.no_ga = p0->tail.fail;
    in.agl_ok = n->agl_ok;
    in.hgt_inv = n->hgt_inv;
    in.ra_ok = n->ra_ok;
    in.gnd_ok = n->gnd_ok;
    in.gnd_elev = n->gnd_elev;
    in.pos = n->pos;
    in.pos_ok = n->vel_ok;
    in.fuel_ok = p0->eng.fuel.valid && p0->eng.fuel.endurance_ok;
    in.fuel_kg = (p0->eng.fuel.qty_kg > FCS_DRV_UNUSABLE_KG) ? (p0->eng.fuel.qty_kg - FCS_DRV_UNUSABLE_KG) : 0.0f;
    in.burn_kgh = p0->eng.fuel.burn_kgh;
    in.alt = n->alt;
    in.agl = n->agl;
    in.vn = n->vn;
    in.ve = n->ve;
    in.wind_n = n->wind_n;
    in.wind_e = n->wind_e;

    fcs_fms_step(&p0->fms, &in, &out);
    fcs_vis_lane_out(l);

    p0->ap = (azos_u16)((p0->ap | out.ap_set) & (azos_u16)~out.ap_clr);
    if (out.disc) {
        p0->ap_disc_timer = FCS_FRAMES(FMS_DISC_MS);
    }
    if (out.hold) {
        p0->pos_hold = true;
        p0->pos_ref = out.hold_g;
    }
}
