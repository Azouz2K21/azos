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
 */
#include <math.h>
#include <stddef.h>
#include <string.h>

#include "fcs_fms.h"
#include "fcs_internal.h"
#include "fcs_util.h"

/** Leg geometry of one step. */
typedef struct {
    float bn, be;      /**< End of the leg (active waypoint or re-entry fix), m. */
    float un, ue;      /**< Unit vector along the leg. */
    float len;         /**< Leg length, m. */
    float along;       /**< Along-track distance from the leg start, m. */
    float cross;       /**< Cross-track distance, m, right of the leg positive. */
    float togo;        /**< Along-track distance left on the leg (negative past its end), m. */
    float d_wpt;       /**< Straight distance to the leg end, m. */
    float d_land;      /**< Distance along the route to the landing point, m. */
    float gs;          /**< Ground speed, m/s. */
    float gs_along;    /**< Ground speed along the leg, m/s. */
} fms_geo_t;

/**
 * @brief Report or clear one FMS fault.
 *
 * @llr LLR-FCS-FMS-001 fms_fault shall set the bit of the given fault in the FMS fault word with
 *      its detail when the fault is active, and clear the bit when it is not.
 * @trace HLR-FCS-132
 */
static void fms_fault(fcs_fms_t *f, fcs_fms_flt_t code, uint8_t detail, bool active)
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
static float hyp(float n, float e)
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
static uint32_t crc_byte(uint32_t crc, uint8_t b)
{
    uint8_t i;
    uint32_t c = crc ^ (uint32_t)b;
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
static uint32_t crc_u32(uint32_t crc, uint32_t w)
{
    uint32_t c = crc;
    uint32_t x = w;
    uint8_t i;
    for (i = 0u; i < FMS_U32_BYTES; i++) {
        c = crc_byte(c, (uint8_t)(x & FMS_BYTE_MASK));
        x >>= FMS_CRC_BITS;
    }
    return c;
}

/**
 * @brief Add a float to a CRC-32 as its IEEE-754 bit pattern.
 *
 * @llr LLR-FCS-FMS-057 crc_f32 shall add the IEEE-754 single-precision bit pattern of a float to
 *      the CRC as a 32-bit word.
 * @trace HLR-FCS-121
 */
static uint32_t crc_f32(uint32_t crc, float x)
{
    union {
        float f;
        uint32_t u;
    } v;
    v.f = x;
    return crc_u32(crc, v.u);
}

/**
 * @brief CRC of a route, over its serialised fields.
 *
 * @llr LLR-FCS-FMS-003 fcs_fms_route_crc shall return the CRC-32 (initial value and final
 *      exclusive-or FMS_CRC_INIT) of the serialised route: the upload number, the waypoint count
 *      (one byte), the origin elevation, then for each used waypoint (at most HAL_ROUTE_MAX) its
 *      north, east, altitude, speed and type (one byte); words least significant byte first and
 *      floats as their IEEE-754 bit patterns. Padding and unused waypoints shall not count.
 * @trace HLR-FCS-121
 */
uint32_t fcs_fms_route_crc(const hal_route_t *r)
{
    uint8_t k;
    uint8_t n = (r->n > HAL_ROUTE_MAX) ? (uint8_t)HAL_ROUTE_MAX : r->n;
    uint32_t c = FMS_CRC_INIT;
    c = crc_u32(c, r->id);
    c = crc_byte(c, r->n);
    c = crc_f32(c, r->elev);
    for (k = 0u; k < n; k++) {
        const hal_wpt_t *w = &r->wpt[k];
        c = crc_f32(c, w->n);
        c = crc_f32(c, w->e);
        c = crc_f32(c, w->alt);
        c = crc_f32(c, w->spd);
        c = crc_byte(c, w->type);
    }
    return c ^ FMS_CRC_INIT;
}

/**
 * @brief Validate an uploaded route.
 *
 * @llr LLR-FCS-FMS-004 fcs_fms_route_check shall return, checking in this order: ROUTE_E_CRC when
 *      the CRC does not match; ROUTE_E_COUNT for 0 or more than HAL_ROUTE_MAX waypoints;
 *      ROUTE_E_VALUE for an origin elevation that is not finite or outside FMS_ALT_MIN to
 *      FMS_ALT_MAX; then for each waypoint in order ROUTE_E_VALUE for a value that is not finite,
 *      a position beyond FMS_POS_MAX, an altitude (with the elevation) outside FMS_ALT_MIN to
 *      FMS_ALT_MAX or a speed outside FMS_SPD_MIN to FMS_SPD_MAX; ROUTE_E_TYPE for an unknown
 *      type; ROUTE_E_LAND unless the last waypoint, and only the last, is a landing point;
 *      ROUTE_E_LEG for a leg shorter than FMS_LEG_MIN; ROUTE_E_FINAL for a final leg shorter than
 *      FMS_FINAL_MIN; and ROUTE_OK otherwise. bad shall receive the count for ROUTE_E_COUNT, the
 *      waypoint for the per-waypoint results and 0 otherwise.
 * @trace HLR-FCS-121
 */
fcs_route_stat_t fcs_fms_route_check(const hal_route_t *r, uint8_t *bad)
{
    fcs_route_stat_t st = ROUTE_OK;
    uint8_t k;
    *bad = 0u;
    if (fcs_fms_route_crc(r) != r->crc) {
        st = ROUTE_E_CRC;
    } else if ((r->n == 0u) || (r->n > HAL_ROUTE_MAX)) {
        st = ROUTE_E_COUNT;
        *bad = r->n;
    } else if (!fcs_finite(r->elev) || (r->elev < FMS_ALT_MIN) || (r->elev > FMS_ALT_MAX)) {
        st = ROUTE_E_VALUE;
    } else {
        for (k = 0u; (k < r->n) && (st == ROUTE_OK); k++) {
            const hal_wpt_t *w = &r->wpt[k];
            bool last = ((uint32_t)k + 1u) == (uint32_t)r->n;
            float a = w->alt + r->elev;
            float leg = 0.0f;
            if (k > 0u) {
                leg = hyp(w->n - r->wpt[k - 1u].n, w->e - r->wpt[k - 1u].e);
            }
            if (!fcs_finite(w->n) || !fcs_finite(w->e) || !fcs_finite(w->alt) || !fcs_finite(w->spd) ||
                (fcs_absf(w->n) > FMS_POS_MAX) || (fcs_absf(w->e) > FMS_POS_MAX) || (a < FMS_ALT_MIN) ||
                (a > FMS_ALT_MAX) || (w->spd < FMS_SPD_MIN) || (w->spd > FMS_SPD_MAX)) {
                st = ROUTE_E_VALUE;
            } else if (w->type > (uint8_t)HAL_WPT_LAND) {
                st = ROUTE_E_TYPE;
            } else if ((w->type == (uint8_t)HAL_WPT_LAND) != last) {
                st = ROUTE_E_LAND;
            } else if ((k > 0u) && (leg < FMS_LEG_MIN)) {
                st = ROUTE_E_LEG;
            } else if ((k > 0u) && last && (leg < FMS_FINAL_MIN)) {
                st = ROUTE_E_FINAL;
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
 * @brief Load a validated route and restart the mission geometry.
 *
 * @llr LLR-FCS-FMS-005 fcs_fms_load shall copy the route, compute each waypoint's altitude above
 *      mean sea level (altitude plus origin elevation), the leg lengths, the route distance from
 *      each waypoint to the last and the missed-approach altitude (landing point plus FMS_MA_HGT),
 *      mark the route loaded, make waypoint 0 active and clear the turn, hover, go-around and gate
 *      states and the elevation monitor; the phase shall become PREFLIGHT unless a mission is
 *      under way.
 * @trace HLR-FCS-121, HLR-FCS-124, HLR-FCS-134
 */
void fcs_fms_load(fcs_fms_t *f, const hal_route_t *r)
{
    uint8_t k;
    uint8_t n = (r->n > HAL_ROUTE_MAX) ? (uint8_t)HAL_ROUTE_MAX : r->n;
    f->route = *r;
    f->route.n = n;
    for (k = 0u; k < HAL_ROUTE_MAX; k++) {
        f->alt_msl[k] = r->wpt[k].alt + r->elev;
        f->len[k] = 0.0f;
        f->rem[k] = 0.0f;
    }
    for (k = 1u; k < n; k++) {
        f->len[k] = hyp(r->wpt[k].n - r->wpt[k - 1u].n, r->wpt[k].e - r->wpt[k - 1u].e);
    }
    for (k = (n > 0u) ? (uint8_t)(n - 1u) : 0u; k > 0u; k--) {
        f->rem[k - 1u] = f->rem[k] + f->len[k];
    }
    f->ma_alt = (n > 0u) ? (f->alt_msl[n - 1u] + FMS_MA_HGT) : 0.0f;
    f->loaded = (n > 0u);
    f->to = 0u;
    f->turn = false;
    f->dwell = false;
    f->fix = false;
    f->reentry = false;
    f->ga_hold = false;
    f->ga = 0u;
    f->gates = false;
    f->timer = 0u;
    f->stable = 0u;
    f->gate_timer = 0u;
    f->elev_bad = false;
    f->elev_timer = 0u;
    fms_fault(f, FMS_FLT_ELEV, 0u, false);
    if (!f->started) {
        f->phase = (uint8_t)FMS_PREFLIGHT;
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
bool fcs_fms_field_elev(const fcs_fms_t *f, float *elev)
{
    bool ok = f->loaded && (f->route.n > 0u);
    *elev = 0.0f;
    if (ok) {
        uint8_t last = (uint8_t)(f->route.n - 1u);
        *elev = (f->phase >= (uint8_t)FMS_DESCENT) ? f->alt_msl[last] : f->route.elev;
    }
    return ok && !f->elev_bad;
}

/**
 * @brief Compare the ground elevation learned from the radar with the flight plan's.
 *
 * @llr LLR-FCS-FMS-062 With a route loaded and the radar height valid, within FMS_ELEV_NEAR of
 *      the departure (the route origin) or else of the landing point, a ground elevation learned
 *      from the radar differing from that aerodrome's elevation by more than FMS_ELEV_TOL for
 *      FMS_ELEV_MS shall trip the monitor for the loaded route and report FMS_FLT_ELEV with
 *      detail 1 (departure) or 2 (destination); otherwise the persistence count shall restart.
 * @trace HLR-FCS-134
 */
static void elev_monitor(fcs_fms_t *f, const fcs_fms_in_t *in)
{
    uint8_t which = 0u;
    float ref = 0.0f;
    if (f->loaded && (f->route.n > 0u) && in->ra_ok && in->gnd_ok) {
        uint8_t last = (uint8_t)(f->route.n - 1u);
        if (hyp(in->pos_n, in->pos_e) < FMS_ELEV_NEAR) {
            which = (uint8_t)FMS_ELEV_AT_DEP;
            ref = f->route.elev;
        } else if (hyp(in->pos_n - f->route.wpt[last].n, in->pos_e - f->route.wpt[last].e) < FMS_ELEV_NEAR) {
            which = (uint8_t)FMS_ELEV_AT_DEST;
            ref = f->alt_msl[last];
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
void fcs_fms_leg_pos(float an, float ae, float un, float ue, float pn, float pe, float *along,
                     float *cross)
{
    float dn = pn - an;
    float de = pe - ae;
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
void fcs_fms_ref_line(float an, float ae, float un, float ue, float pn, float pe, float l1,
                      float *rn, float *re)
{
    float along;
    float cross;
    float ahead;
    float ax;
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
void fcs_fms_ref_arc(float cn, float ce, float r, float dir, float pn, float pe, float l1,
                     float *rn, float *re)
{
    float th = atan2f(pe - ce, pn - cn);
    float dth = (r > FMS_EPS_D) ? fcs_clamp(l1 / r, 0.0f, FMS_ARC_AHEAD_MAX) : FMS_ARC_AHEAD_MAX;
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
float fcs_fms_l1_accel(float vn, float ve, float los_n, float los_e)
{
    float v = hyp(vn, ve);
    float d = hyp(los_n, los_e);
    float a = 0.0f;
    if ((v > FMS_EPS_D) && (d > FMS_EPS_D)) {
        float cr = (vn * los_e) - (ve * los_n);
        float dot = (vn * los_n) + (ve * los_e);
        float s = cr / (v * d);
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
bool fcs_fms_turn_plan(float u1n, float u1e, float u2n, float u2e, float v, float len1, float len2,
                       fcs_fms_turn_t *t)
{
    float dchi = atan2f((u1n * u2e) - (u1e * u2n), (u1n * u2n) + (u1e * u2e));
    float ac = fcs_absf(dchi);
    bool ok = (ac >= FMS_TURN_MIN) && (ac <= FMS_TURN_MAX);
    t->lead = 0.0f;
    t->radius = 0.0f;
    t->dir = (dchi < 0.0f) ? -1.0f : 1.0f;
    if (ok) {
        float vv = (v > FMS_TURN_V_MIN) ? v : FMS_TURN_V_MIN;
        float tn = tanf(0.5f * ac); /* rules: allow MAGIC -- tangent of the half turn angle */
        float lim = FMS_TURN_LEAD_FRAC * ((len1 < len2) ? len1 : len2);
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
float fcs_fms_app_height(float d)
{
    float dd = (d > 0.0f) ? d : 0.0f;
    float fin = (dd < FMS_D_FAF) ? dd : FMS_D_FAF;
    float out = (dd > FMS_D_FAF) ? (dd - FMS_D_FAF) : 0.0f;
    return FMS_HOVER_HGT + (fin * FMS_TAN_APP) + (out * FMS_TAN_DESC);
}

/**
 * @brief Speed for a stop at a distance.
 *
 * @llr LLR-FCS-FMS-012 fcs_fms_stop_speed shall return min(sqrt(2 FMS_A_FIN d), FMS_K_STOP d) for
 *      a distance d (0 when negative).
 * @trace HLR-FCS-127, HLR-FCS-128
 */
float fcs_fms_stop_speed(float d)
{
    float dd = (d > 0.0f) ? d : 0.0f;
    float v1 = sqrtf(2.0f * FMS_A_FIN * dd); /* rules: allow MAGIC -- v^2 = 2 a d */
    float v2 = FMS_K_STOP * dd;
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
float fcs_fms_app_speed(float d)
{
    float v;
    if (d < FMS_D_FAF) {
        v = fcs_fms_stop_speed(d);
        v = (v < FMS_V_APP) ? v : FMS_V_APP;
    } else {
        v = sqrtf((FMS_V_APP * FMS_V_APP) + (2.0f * FMS_A_SLOW * (d - FMS_D_FAF))); /* rules: allow MAGIC -- v^2 = v0^2 + 2 a d */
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
static float app_dist(float h)
{
    float hh = h - FMS_HOVER_HGT;
    float d = 0.0f;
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
 * @llr LLR-FCS-FMS-015 is_stop shall return true for hover points and landing points.
 * @trace HLR-FCS-124
 */
static bool is_stop(const fcs_fms_t *f, uint8_t k)
{
    uint8_t t = f->route.wpt[k].type;
    return (t == (uint8_t)HAL_WPT_HOVER) || (t == (uint8_t)HAL_WPT_LAND);
}

/**
 * @brief Level altitude of the leg to a waypoint.
 *
 * @llr LLR-FCS-FMS-016 leg_level shall return the missed-approach altitude on the final leg after
 *      a go-around, the previous waypoint's altitude on the leg to the landing point (the
 *      missed-approach altitude when the landing point is the only waypoint) and the waypoint's
 *      own altitude otherwise.
 * @trace HLR-FCS-126, HLR-FCS-129
 */
static float leg_level(const fcs_fms_t *f, uint8_t k)
{
    float l = f->alt_msl[k];
    if (f->route.wpt[k].type == (uint8_t)HAL_WPT_LAND) {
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
 *      waypoint (and the active one when it is the landing point), its descent ceiling: the
 *      waypoint altitude plus FMS_TAN_DESC times the route distance to it, or for the landing
 *      point its altitude plus fcs_fms_app_height of the distance, the distances being taken
 *      ahead by the given look-ahead (not below 0).
 * @trace HLR-FCS-126, HLR-FCS-128
 */
static float path_alt(const fcs_fms_t *f, const fms_geo_t *g, float level, float ahead)
{
    float h = level;
    uint8_t j;
    float togo = (g->togo > 0.0f) ? g->togo : 0.0f;
    for (j = f->to; j < f->route.n; j++) {
        bool land = f->route.wpt[j].type == (uint8_t)HAL_WPT_LAND;
        if ((j != f->to) || land) {
            float d = (togo + (f->rem[f->to] - f->rem[j])) - ahead;
            float c;
            d = (d > 0.0f) ? d : 0.0f;
            c = land ? (f->alt_msl[j] + fcs_fms_app_height(d)) : (f->alt_msl[j] + (d * FMS_TAN_DESC));
            h = (c < h) ? c : h;
        }
    }
    return h;
}

/**
 * @brief Distance to the top of descent.
 *
 * @llr LLR-FCS-FMS-018 tod_dist shall return the shortest distance ahead at which a descent
 *      ceiling of path_alt falls below the leg level (0 when the altitude target is already
 *      below the level or there is none).
 * @trace HLR-FCS-126, HLR-FCS-131
 */
static float tod_dist(const fcs_fms_t *f, const fms_geo_t *g, float level)
{
    float best = 0.0f;
    bool any = false;
    uint8_t j;
    float togo = (g->togo > 0.0f) ? g->togo : 0.0f;
    for (j = f->to; j < f->route.n; j++) {
        bool land = f->route.wpt[j].type == (uint8_t)HAL_WPT_LAND;
        if (((j != f->to) || land) && (f->alt_msl[j] < level)) {
            float d = togo + (f->rem[f->to] - f->rem[j]);
            float back = land ? app_dist(level - f->alt_msl[j]) : ((level - f->alt_msl[j]) / FMS_TAN_DESC);
            float t = d - back;
            if (!any || (t < best)) {
                best = t;
                any = true;
            }
        }
    }
    return (best > 0.0f) ? best : 0.0f;
}

/**
 * @brief Geometry of the active leg.
 *
 * @llr LLR-FCS-FMS-019 geometry shall take the leg from the leg start to the re-entry fix while
 *      flying to it and to the active waypoint otherwise, and compute its unit vector (toward the
 *      leg end from the aircraft when shorter than FMS_EPS_D), length, the aircraft's along- and
 *      cross-track distances, the distance left along the leg, the straight distance to its end,
 *      the route distance to the landing point (FMS_FIX_DIST beyond the fix while flying to it)
 *      and the ground speed, total and along the leg.
 * @trace HLR-FCS-124, HLR-FCS-125
 */
static void geometry(const fcs_fms_t *f, const fcs_fms_in_t *in, fms_geo_t *g)
{
    const hal_wpt_t *w = &f->route.wpt[f->to];
    float dn;
    float de;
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
        float l = hyp(dn, de);
        g->un = (l > FMS_EPS_D) ? (dn / l) : 1.0f;
        g->ue = (l > FMS_EPS_D) ? (de / l) : 0.0f;
    }
    fcs_fms_leg_pos(f->from_n, f->from_e, g->un, g->ue, in->pos_n, in->pos_e, &g->along, &g->cross);
    g->togo = g->len - g->along;
    g->d_wpt = hyp(g->bn - in->pos_n, g->be - in->pos_e);
    if (f->fix) {
        g->d_land = ((g->togo > 0.0f) ? g->togo : 0.0f) + FMS_FIX_DIST;
    } else {
        g->d_land = ((g->togo > 0.0f) ? g->togo : 0.0f) + f->rem[f->to];
    }
    g->gs = hyp(in->vn, in->ve);
    g->gs_along = (in->vn * g->un) + (in->ve * g->ue);
}

/**
 * @brief Make the next waypoint active.
 *
 * @llr LLR-FCS-FMS-020 sequence shall start the next leg at the waypoint just reached and make
 *      the next waypoint active.
 * @trace HLR-FCS-124
 */
static void sequence(fcs_fms_t *f)
{
    f->from_n = f->route.wpt[f->to].n;
    f->from_e = f->route.wpt[f->to].e;
    f->to = (uint8_t)(f->to + 1u);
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
    const hal_wpt_t *w = &f->route.wpt[f->to];
    if (f->turn && (g->along >= f->t_exit)) {
        f->turn = false;
    }
    if (((uint32_t)f->to + 1u) < (uint32_t)f->route.n) {
        if (w->type == (uint8_t)HAL_WPT_HOVER) {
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
            const hal_wpt_t *nx = &f->route.wpt[f->to + 1u];
            float n2 = nx->n - w->n;
            float e2 = nx->e - w->e;
            float l2 = hyp(n2, e2);
            fcs_fms_turn_t t = { 0.0f, 0.0f, 0.0f };
            bool plan = (w->type == (uint8_t)HAL_WPT_FLYBY) && (l2 > FMS_EPS_D) &&
                        fcs_fms_turn_plan(g->un, g->ue, n2 / l2, e2 / l2, g->gs, g->len, l2, &t);
            if (plan) {
                float t1n = w->n - (g->un * t.lead);
                float t1e = w->e - (g->ue * t.lead);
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
 * @brief Start a go-around.
 *
 * @llr LLR-FCS-FMS-024 A go-around shall count itself, enter GO_AROUND, keep the final track for
 *      the climb-out, and clear the turn, re-entry and gate states.
 * @trace HLR-FCS-129
 */
static void go_around(fcs_fms_t *f, const fms_geo_t *g)
{
    f->ga = (uint8_t)(f->ga + 1u);
    f->phase = (uint8_t)FMS_GO_AROUND;
    f->fin_un = g->un;
    f->fin_ue = g->ue;
    f->fix = false;
    f->turn = false;
    f->reentry = false;
    f->gates = false;
    f->gate_timer = 0u;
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
static void gates(fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *g, float h_ref, float spd)
{
    float a_land = f->alt_msl[f->route.n - 1u];
    f->gates = (f->phase == (uint8_t)FMS_APPROACH) && ((h_ref - a_land) < FMS_GATE_HGT) &&
               (g->d_land > FMS_GATE_D_MIN);
    f->gate_bits = 0u;
    if (f->gates) {
        float band = FMS_GATE_H_K * (in->alt - a_land);
        uint8_t b = 0u;
        band = (band > FMS_GATE_H_MIN) ? band : FMS_GATE_H_MIN;
        if (fcs_absf(in->alt - h_ref) > band) {
            b = (uint8_t)(b | FMS_GATE_PATH);
        }
        if ((g->gs_along - spd) > FMS_GATE_V_FAST) {
            b = (uint8_t)(b | FMS_GATE_FAST);
        }
        if ((spd - g->gs_along) > FMS_GATE_V_SLOW) {
            b = (uint8_t)(b | FMS_GATE_SLOW);
        }
        if (fcs_absf(g->cross) > FMS_GATE_XT) {
            b = (uint8_t)(b | FMS_GATE_TRACK);
        }
        f->gate_bits = b;
        f->gate_timer = (uint16_t)((b != 0u) ? ((uint32_t)f->gate_timer + 1u) : 0u);
        if (f->gate_timer >= FMS_STEPS(FMS_GATE_MS)) {
            fms_fault(f, FMS_FLT_UNSTABLE, b, true);
            go_around(f, g);
        }
    } else {
        f->gate_timer = 0u;
    }
}

/**
 * @brief Speed target.
 *
 * @llr LLR-FCS-FMS-027 The speed target shall be FMS_FIX_SPD to the re-entry fix, FMS_MA_SPD on
 *      the climb-out and 0 at a hover point; otherwise the active leg's speed limited by
 *      fcs_fms_app_speed of the distance to the landing point and, on the leg to a hover point,
 *      by fcs_fms_stop_speed of the distance left. With one engine inoperative it shall not
 *      exceed FMS_V_OEI.
 * @trace HLR-FCS-127, HLR-FCS-128, HLR-FCS-130
 */
static float speed_target(const fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *g)
{
    float spd;
    if (f->phase == (uint8_t)FMS_GO_AROUND) {
        spd = f->fix ? FMS_FIX_SPD : FMS_MA_SPD;
    } else if (f->dwell) {
        spd = 0.0f;
    } else {
        float app = fcs_fms_app_speed(g->d_land);
        spd = f->route.wpt[f->to].spd;
        spd = (app < spd) ? app : spd;
        if (f->route.wpt[f->to].type == (uint8_t)HAL_WPT_HOVER) {
            float st = fcs_fms_stop_speed(g->togo);
            spd = (st < spd) ? st : spd;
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
 *      start. While turning, a reference point beyond the turn's end shall be moved onto the new
 *      leg, the same length along it from the end; past the turn's end the leg line shall be
 *      used.
 * @trace HLR-FCS-124, HLR-FCS-125
 */
static void path_ref(const fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *g, float l1, float *rn,
                     float *re)
{
    if (f->turn) {
        float th = atan2f(in->pos_e - f->tc_e, in->pos_n - f->tc_n);
        float t2n = f->from_n + (g->un * f->t_exit);
        float t2e = f->from_e + (g->ue * f->t_exit);
        float left = f->t_dir * fcs_wrap_pi(atan2f(t2e - f->tc_e, t2n - f->tc_n) - th);
        float ahead = (f->t_r > FMS_EPS_D) ? fcs_clamp(l1 / f->t_r, 0.0f, FMS_ARC_AHEAD_MAX) : FMS_ARC_AHEAD_MAX;
        if (left < 0.0f) {
            fcs_fms_ref_line(f->from_n, f->from_e, g->un, g->ue, in->pos_n, in->pos_e, l1, rn, re);
        } else if (ahead > left) {
            float ex = (ahead - left) * f->t_r;
            *rn = t2n + (g->un * ex);
            *re = t2e + (g->ue * ex);
        } else {
            fcs_fms_ref_arc(f->tc_n, f->tc_e, f->t_r, f->t_dir, in->pos_n, in->pos_e, l1, rn, re);
        }
    } else {
        fcs_fms_ref_line(f->from_n, f->from_e, g->un, g->ue, in->pos_n, in->pos_e, l1, rn, re);
        if (f->pl_ok && (f->pl_r > FMS_EPS_D)) {
            float s = ((*rn - f->from_n) * g->un) + ((*re - f->from_e) * g->ue);
            if (s > f->pl_s1) {
                float t1n = f->from_n + (g->un * f->pl_s1);
                float t1e = f->from_e + (g->ue * f->pl_s1);
                float th = atan2f(t1e - f->pl_ce, t1n - f->pl_cn) +
                           (f->pl_dir * fcs_clamp((s - f->pl_s1) / f->pl_r, 0.0f, FMS_ARC_AHEAD_MAX));
                *rn = f->pl_cn + (f->pl_r * cosf(th));
                *re = f->pl_ce + (f->pl_r * sinf(th));
            }
        }
    }
}

/**
 * @brief Lateral commands.
 *
 * @llr LLR-FCS-FMS-028 In forward flight the FMS shall command the bank atan(a / g) of the L1
 *      acceleration toward the reference point of path_ref (+-FMS_PHI_TURN, a reversal turn at the
 *      planning bank, when the point is behind), with L1 = max(FMS_L1_MIN, FMS_L1_PER_V x ground speed), limited to
 *      +-FMS_PHI_MAX and to FMS_PHI_RATE, and the speed target as forward speed.
 * @llr LLR-FCS-FMS-029 At low speed the FMS shall command the ground velocity along the leg at
 *      the speed target (toward the leg end, back when past it, at fcs_fms_stop_speed of the
 *      distance left on a leg to a stop) plus -FMS_K_XT x cross-track error across it (limited
 *      to FMS_VXT_MAX), with the heading along the leg.
 * @llr LLR-FCS-FMS-030 A bank command at its limit for FMS_LIM_MS within FMS_LIM_XT of the path
 *      (the leg line, or the turn arc while turning) shall report the bank guidance limit.
 * @trace HLR-FCS-125, HLR-FCS-132
 */
static void lateral(fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *g, float spd)
{
    fcs_fms_cmd_t *c = &f->cmd;
    float l1 = FMS_L1_PER_V * g->gs;
    l1 = (l1 > FMS_L1_MIN) ? l1 : FMS_L1_MIN;
    if (in->fwd) {
        float rn;
        float re;
        float phi;
        float dev;
        path_ref(f, in, g, l1, &rn, &re);
        phi = atanf(fcs_fms_l1_accel(in->vn, in->ve, rn - in->pos_n, re - in->pos_e) / FCS_G);
        if ((((rn - in->pos_n) * in->vn) + ((re - in->pos_e) * in->ve)) < 0.0f) {
            phi = (phi < 0.0f) ? -FMS_PHI_TURN : FMS_PHI_TURN;
        }
        dev = f->turn ? fcs_absf(hyp(in->pos_n - f->tc_n, in->pos_e - f->tc_e) - f->t_r) : fcs_absf(g->cross);
        f->lim_timer = (uint16_t)(((fcs_absf(phi) >= FMS_PHI_MAX) && (dev < FMS_LIM_XT)) ? ((uint32_t)f->lim_timer + 1u)
                                                                                       : 0u);
        phi = fcs_clamp(phi, -FMS_PHI_MAX, FMS_PHI_MAX);
        phi = fcs_rate_limit(phi, f->phi_prev, FMS_PHI_RATE * FMS_DT);
        f->phi_prev = phi;
        c->phi_cmd = phi;
        c->spd_cmd = spd;
    } else {
        float s = spd;
        float vxt = fcs_clamp(-FMS_K_XT * g->cross, -FMS_VXT_MAX, FMS_VXT_MAX);
        bool stop = !f->fix && (f->phase != (uint8_t)FMS_GO_AROUND) && is_stop(f, f->to);
        if (stop) {
            float st = fcs_fms_stop_speed(fcs_absf(g->togo));
            s = (g->togo >= 0.0f) ? ((st < spd) ? st : spd) : -st;
        }
        f->phi_prev = 0.0f;
        f->lim_timer = 0u;
        c->vn_cmd = (g->un * s) - (g->ue * vxt);
        c->ve_cmd = (g->ue * s) + (g->un * vxt);
        c->psi_cmd = fcs_wrap_2pi(atan2f(g->ue, g->un));
        c->spd_cmd = spd;
    }
    fms_fault(f, FMS_FLT_BANK_LIMIT, f->to, f->lim_timer >= FMS_STEPS(FMS_LIM_MS));
    c->lat = true;
}

/**
 * @brief Vertical commands.
 *
 * @llr LLR-FCS-FMS-031 The altitude target shall be the missed-approach altitude in GO_AROUND,
 *      the hover height above the landing point in LANDING and path_alt otherwise, and never
 *      below FMS_FLOOR_HGT above the ground under the aircraft (when the height is valid).
 * @llr LLR-FCS-FMS-032 The vertical-speed command shall be the rate of change of the altitude
 *      target over FMS_T_LOOK of flight along the leg plus FMS_K_H times the altitude error,
 *      limited to -FMS_DESC_MAX and a climb rate of FMS_CLIMB_OEI with one engine inoperative,
 *      else rising from FMS_CLIMB_HOVER in the hover to FMS_CLIMB_MAX at FMS_CLIMB_V.
 * @llr LLR-FCS-FMS-060 In the FMS descent to touchdown with one engine inoperative the altitude
 *      target shall be the landing point and the vertical-speed command shall move toward
 *      -FMS_LAND_VS_OEI at FMS_LAND_VS_RAMP.
 * @trace HLR-FCS-126, HLR-FCS-128, HLR-FCS-129, HLR-FCS-130
 */
static float vertical(fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *g, float level)
{
    fcs_fms_cmd_t *c = &f->cmd;
    float floor_alt = in->agl_ok ? ((in->alt - in->agl) + FMS_FLOOR_HGT) : FMS_ALT_MIN;
    float h;
    float h2;
    float climb;
    if (f->phase == (uint8_t)FMS_GO_AROUND) {
        h = f->ma_alt;
        h2 = h;
    } else if (f->phase == (uint8_t)FMS_LANDING) {
        h = f->alt_msl[f->route.n - 1u] + FMS_HOVER_HGT;
        h2 = h;
        if (f->oei_land) {
            h = f->alt_msl[f->route.n - 1u];
            c->hdot_cmd = fcs_rate_limit(-FMS_LAND_VS_OEI, c->hdot_cmd, FMS_LAND_VS_RAMP * FMS_DT);
            c->alt_tgt = h;
            c->vert = true;
            return h;
        }
    } else {
        float ahead = ((g->gs_along > 0.0f) ? g->gs_along : 0.0f) * FMS_T_LOOK;
        h = path_alt(f, g, level, 0.0f);
        h2 = path_alt(f, g, level, ahead);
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
    c->hdot_cmd = fcs_clamp(((h2 - h) / FMS_T_LOOK) + (FMS_K_H * (h - in->alt)), -FMS_DESC_MAX, climb);
    c->alt_tgt = h;
    c->vert = !in->auto_land;
    return h;
}

/**
 * @brief En-route and approach phase.
 *
 * @llr LLR-FCS-FMS-033 On the leg to the landing point within FMS_D_FAF the phase shall be
 *      APPROACH; otherwise DESCENT while the altitude target is more than FMS_DESC_MARGIN below
 *      the leg level or the aircraft more than FMS_CRZ_LEAVE above the target; CLIMB while more
 *      than FMS_CRZ_LEAVE below it (or, already climbing, more than FMS_CRZ_CAPTURE below it); and
 *      CRUISE otherwise.
 * @trace HLR-FCS-120, HLR-FCS-126
 */
static void en_route_phase(fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *g, float h_ref,
                           float level)
{
    bool last = ((uint32_t)f->to + 1u) == (uint32_t)f->route.n;
    if (last && (g->d_land <= FMS_D_FAF)) {
        f->phase = (uint8_t)FMS_APPROACH;
    } else if ((h_ref < (level - FMS_DESC_MARGIN)) || (in->alt > (h_ref + FMS_CRZ_LEAVE))) {
        f->phase = (uint8_t)FMS_DESCENT;
    } else if ((in->alt < (h_ref - FMS_CRZ_LEAVE)) ||
               ((f->phase == (uint8_t)FMS_CLIMB) && (in->alt < (h_ref - FMS_CRZ_CAPTURE)))) {
        f->phase = (uint8_t)FMS_CLIMB;
    } else {
        f->phase = (uint8_t)FMS_CRUISE;
    }
}

/**
 * @brief Go-around climb-out and return to the approach.
 *
 * @llr LLR-FCS-FMS-034 In GO_AROUND, within FMS_MA_CAPTURE of the missed-approach altitude, the
 *      FMS shall fly direct from the present position to the re-entry fix FMS_FIX_DIST before the
 *      landing point on the final track; after more than FMS_GA_MAX go-arounds it shall instead
 *      hover there (go-around limit reported).
 * @llr LLR-FCS-FMS-035 Passing the re-entry fix, the FMS shall start the final leg at the fix,
 *      at the missed-approach level, and clear the unstable-approach fault.
 * @trace HLR-FCS-129, HLR-FCS-132
 */
static void missed_approach(fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *g)
{
    const hal_wpt_t *land = &f->route.wpt[f->route.n - 1u];
    if (!f->fix && !f->ga_hold && (in->alt >= (f->ma_alt - FMS_MA_CAPTURE))) {
        if (f->ga > FMS_GA_MAX) {
            f->ga_hold = true;
        } else {
            f->fix = true;
            f->fix_n = land->n - (f->fin_un * FMS_FIX_DIST);
            f->fix_e = land->e - (f->fin_ue * FMS_FIX_DIST);
            f->from_n = in->pos_n;
            f->from_e = in->pos_e;
        }
    } else if (f->fix && (g->togo <= 0.0f)) {
        f->from_n = f->fix_n;
        f->from_e = f->fix_e;
        f->fix = false;
        f->reentry = true;
        f->phase = (uint8_t)FMS_CRUISE;
        fms_fault(f, FMS_FLT_UNSTABLE, 0u, false);
    } else {
        /* climbing out or flying to the fix */
    }
    fms_fault(f, FMS_FLT_GA_LIMIT, f->ga, f->ga > FMS_GA_MAX);
}

/**
 * @brief Landing hover and automatic landing.
 *
 * @llr LLR-FCS-FMS-036 In LANDING the FMS shall hold the position of the landing point with HOVER
 *      and engage AUTO LAND once within FMS_LAND_DH of the hover height, FMS_CAPTURE_D of the point
 *      and below FMS_LAND_GS for FMS_LAND_STABLE_MS, or after FMS_LAND_WAIT_MS within
 *      FMS_LAND_WAIT_D of the point; with one engine inoperative it shall start its own descent
 *      to touchdown (LLR-FCS-FMS-060) instead of AUTO LAND.
 * @trace HLR-FCS-128
 */
static void landing(fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *g, fcs_fms_out_t *out)
{
    float h_hover = f->cmd.alt_tgt;
    bool stable = (fcs_absf(in->alt - h_hover) < FMS_LAND_DH) && (g->d_wpt < FMS_CAPTURE_D) &&
                  (g->gs < FMS_LAND_GS);
    f->stable = (uint16_t)(stable ? ((uint32_t)f->stable + 1u) : 0u);
    if (f->timer < UINT16_MAX) {
        f->timer++;
    }
    out->hold = true;
    out->hold_n = g->bn;
    out->hold_e = g->be;
    out->ap_set = (uint16_t)(out->ap_set | AP_HOVER);
    if ((f->stable >= FMS_STEPS(FMS_LAND_STABLE_MS)) ||
        ((f->timer >= FMS_STEPS(FMS_LAND_WAIT_MS)) && (g->d_wpt < FMS_LAND_WAIT_D))) {
        if (in->oei || f->oei_land) {
            f->oei_land = true;
        } else {
            out->ap_set = (uint16_t)(out->ap_set | AP_AUTO_LAND);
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
 * @trace HLR-FCS-120, HLR-FCS-124, HLR-FCS-128, HLR-FCS-129, HLR-FCS-132
 */
static void mission(fcs_fms_t *f, const fcs_fms_in_t *in, fcs_fms_out_t *out, fms_geo_t *g)
{
    float level;
    float spd;
    float h_ref;
    bool hold;
    bool overshoot;

    if (f->to >= f->route.n) {
        fms_fault(f, FMS_FLT_SEQUENCE, f->to, true);
        f->to = (uint8_t)(f->route.n - 1u);
        geometry(f, in, g);
    }
    if (f->phase == (uint8_t)FMS_TAKEOFF) {
        if (!in->auto_to) {
            f->phase = (uint8_t)FMS_CLIMB;
        }
    }
    f->pl_ok = false;
    if (f->phase != (uint8_t)FMS_TAKEOFF) {
        if (f->phase == (uint8_t)FMS_GO_AROUND) {
            missed_approach(f, in, g);
        } else if (f->phase != (uint8_t)FMS_LANDING) {
            sequencing(f, g);
        } else {
            /* landing hover */
        }
        geometry(f, in, g);
        level = (f->reentry && (((uint32_t)f->to + 1u) == (uint32_t)f->route.n)) ? f->ma_alt
                                                                                : leg_level(f, f->to);
        spd = speed_target(f, in, g);
        h_ref = vertical(f, in, g, level);
        if ((f->phase != (uint8_t)FMS_GO_AROUND) && (f->phase != (uint8_t)FMS_LANDING)) {
            en_route_phase(f, in, g, h_ref, level);
            gates(f, in, g, h_ref, spd);
            if ((f->phase == (uint8_t)FMS_APPROACH) && (g->d_wpt < FMS_CAPTURE_D) &&
                (g->gs < FMS_CAPTURE_GS)) {
                f->phase = (uint8_t)FMS_LANDING;
                f->timer = 0u;
                f->stable = 0u;
                f->oei_land = false;
                h_ref = vertical(f, in, g, level);
            }
        }
        if (f->phase == (uint8_t)FMS_GO_AROUND) {
            spd = speed_target(f, in, g);
            h_ref = vertical(f, in, g, level);
        }
        hold = f->dwell || f->ga_hold || (f->phase == (uint8_t)FMS_LANDING);
        if (f->phase == (uint8_t)FMS_LANDING) {
            landing(f, in, g, out);
        } else if (f->dwell) {
            out->hold = true;
            out->hold_n = g->bn;
            out->hold_e = g->be;
            out->ap_set = (uint16_t)(out->ap_set | AP_HOVER);
        } else if (f->ga_hold) {
            out->ap_set = (uint16_t)(out->ap_set | AP_HOVER);
        } else {
            out->ap_clr = (uint16_t)(out->ap_clr | AP_HOVER);
        }
        if (!hold) {
            lateral(f, in, g, spd);
        }
        f->tlm.spd_tgt = spd;
        overshoot = (f->phase != (uint8_t)FMS_GO_AROUND) && is_stop(f, f->to) &&
                    (g->togo < -FMS_SEQ_OVERSHOOT);
        fms_fault(f, FMS_FLT_SEQUENCE, f->to, overshoot);
        fms_fault(f, FMS_FLT_PATH_LIMIT, f->to,
                  ((f->phase == (uint8_t)FMS_DESCENT) || (f->phase == (uint8_t)FMS_APPROACH)) &&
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
 *      value, type, landing point, leg, final leg) with the failing waypoint, while that upload
 *      is the latest.
 * @llr LLR-FCS-FMS-044 A valid candidate shall be loaded when every other fresh, operating lane
 *      reports the same upload number and CRC with a valid result; until then the status shall
 *      be PENDING and, after FMS_AGREE_MS, MISMATCH with the lane-mismatch fault reporting the
 *      disagreeing lanes. Loading shall restart the mission legs from the present position.
 * @trace HLR-FCS-121, HLR-FCS-122, HLR-FCS-132
 */
static void upload(fcs_fms_t *f, const fcs_fms_in_t *in)
{
    uint8_t mism = 0u;
    uint8_t j;
    const hal_route_t *r = in->route;
    fcs_route_stat_t own;

    if (in->route_rd && (r != NULL) && (r->id != 0u) && ((r->id != f->own_id) || (r->crc != f->own_crc))) {
        uint8_t bad = 0u;
        f->own_id = r->id;
        f->own_crc = r->crc;
        f->own_stat = (uint8_t)fcs_fms_route_check(r, &bad);
        f->bad = bad;
        f->pend = 0u;
        if (f->own_stat == (uint8_t)ROUTE_OK) {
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

    if (f->own_id == 0u) {
        f->stat = (uint8_t)ROUTE_NONE;
    } else if (own != ROUTE_OK) {
        f->stat = (uint8_t)own;
    } else if (f->loaded && (f->route.id == f->own_id) && (f->route.crc == f->own_crc)) {
        f->stat = (uint8_t)ROUTE_OK;
    } else {
        for (j = 0u; (j < in->n_peer) && (j < FMS_PEERS); j++) {
            if ((in->peer_id[j] != f->own_id) || (in->peer_crc[j] != f->own_crc) ||
                (in->peer_stat[j] != (uint8_t)ROUTE_OK)) {
                mism = (uint8_t)(mism | (1u << ((in->peer_lane[j] < HAL_LANES) ? in->peer_lane[j] : 0u)));
            }
        }
        if (mism == 0u) {
            fcs_fms_load(f, &f->cand);
            f->from_n = in->pos_n;
            f->from_e = in->pos_e;
            f->stat = (uint8_t)ROUTE_OK;
        } else {
            if (f->pend < UINT16_MAX) {
                f->pend++;
            }
            f->stat = (uint8_t)((f->pend >= FMS_STEPS(FMS_AGREE_MS)) ? ROUTE_E_MISMATCH : ROUTE_PENDING);
        }
    }
    fms_fault(f, FMS_FLT_ROUTE_MISMATCH, mism, f->stat == (uint8_t)ROUTE_E_MISMATCH);
}

/**
 * @brief Time estimate to touchdown.
 *
 * @llr LLR-FCS-FMS-045 The time estimate shall be the distance left on the active leg over the
 *      ground speed when above FMS_ETA_FRAC of the leg speed and the leg speed otherwise (at
 *      least FMS_ETA_V_MIN) plus each later
 *      leg's length over its speed (limited to FMS_V_OEI with one engine inoperative) plus
 *      FMS_ETA_LAND.
 * @trace HLR-FCS-131
 */
static float eta(const fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *g)
{
    float v = f->route.wpt[f->to].spd;
    float t;
    uint8_t k;
    float togo = f->fix ? g->d_wpt : ((g->togo > 0.0f) ? g->togo : 0.0f);
    if (f->started && (g->gs > (FMS_ETA_FRAC * v))) {
        v = g->gs;
    }
    v = (v > FMS_ETA_V_MIN) ? v : FMS_ETA_V_MIN;
    t = togo / v;
    if (f->fix) {
        t += FMS_FIX_DIST / FMS_V_APP;
    }
    for (k = (uint8_t)(f->to + 1u); k < f->route.n; k++) {
        float s = f->route.wpt[k].spd;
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
 * @llr LLR-FCS-FMS-046 The FMS telemetry shall give the phase, the route status, the active
 *      waypoint, the waypoint count, the flags, the go-arounds, the failing waypoint of a
 *      rejected upload, the loaded upload number, the
 *      distance to go, the time estimate, the cross-track error (from the turn circle while
 *      turning), the altitude target and its deviation, the speed target, the distance to the
 *      active waypoint, the desired track and the distance to the top of descent.
 * @trace HLR-FCS-131
 */
static void telemetry(fcs_fms_t *f, const fcs_fms_in_t *in, const fms_geo_t *g, bool engaged)
{
    fcs_fms_tlm_t *t = &f->tlm;
    uint8_t fl = 0u;
    t->phase = f->phase;
    t->route_stat = f->stat;
    t->leg = f->to;
    t->n_wpt = (uint8_t)(f->loaded ? f->route.n : 0u);
    t->go_arounds = f->ga;
    t->bad = f->bad;
    t->route_id = f->loaded ? f->route.id : 0u;
    if (engaged) {
        fl = (uint8_t)(fl | FMS_F_ENGAGED);
    }
    if (f->avail) {
        fl = (uint8_t)(fl | FMS_F_AVAIL);
    }
    if (in->oei) {
        fl = (uint8_t)(fl | FMS_F_OEI);
    }
    if (f->turn) {
        fl = (uint8_t)(fl | FMS_F_TURN);
    }
    if (f->gates) {
        fl = (uint8_t)(fl | FMS_F_GATES);
    }
    if (f->gate_bits != 0u) {
        fl = (uint8_t)(fl | FMS_F_UNSTABLE);
    }
    if (f->dwell || f->ga_hold) {
        fl = (uint8_t)(fl | FMS_F_HOLD);
    }
    if (f->fix) {
        fl = (uint8_t)(fl | FMS_F_FIX);
    }
    t->flags = fl;
    if (f->loaded) {
        float level = leg_level(f, f->to);
        float h = path_alt(f, g, level, 0.0f);
        t->dtg = f->fix ? (g->d_wpt + FMS_FIX_DIST) : g->d_land;
        t->eta = eta(f, in, g);
        if (f->turn) {
            t->xte = f->t_dir * (f->t_r - hyp(in->pos_n - f->tc_n, in->pos_e - f->tc_e));
            t->crs = fcs_wrap_2pi(atan2f(f->t_dir * (in->pos_n - f->tc_n), f->t_dir * (f->tc_e - in->pos_e)));
        } else {
            t->xte = g->cross;
            t->crs = fcs_wrap_2pi(atan2f(g->ue, g->un));
        }
        t->wpt_dist = g->d_wpt;
        if (f->started && f->cmd.vert) {
            t->alt_tgt = f->cmd.alt_tgt;
        } else if (!f->started) {
            t->alt_tgt = h;
            t->spd_tgt = f->route.wpt[f->to].spd;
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
}

/**
 * @brief Whether another lane's flight-management state is this lane's.
 *
 * @llr LLR-FCS-FMS-064 same_state shall return true when the other lane's active route upload
 *      number and CRC equal this lane's (0 without a loaded route) and, with a route loaded, its
 *      active waypoint and mission phase equal this lane's.
 * @trace HLR-FCS-212, HLR-FCS-213
 */
static azos_bool same_state(const fcs_fms_t *f, const fcs_fms_in_t *in, azos_u8 j)
{
    azos_u32 id = f->loaded ? f->route.id : 0u;
    azos_u32 crc = f->loaded ? f->route.crc : 0u;
    azos_bool same = (in->eq_id[j] == id) && (in->eq_crc[j] == crc);
    if (same && f->loaded) {
        same = (in->eq_leg[j] == f->to) && (in->eq_phase[j] == f->phase);
    }
    return same;
}

/**
 * @brief Whether the other lanes all report the state of the first one.
 *
 * @llr LLR-FCS-FMS-065 peers_agree shall return true when at least FMS_EQ_MIN_PEERS other lanes
 *      are compared and each reports the active route, waypoint and phase of the first one.
 * @trace HLR-FCS-212
 */
static azos_bool peers_agree(const fcs_fms_in_t *in, azos_u8 n)
{
    azos_bool agree = n >= FMS_EQ_MIN_PEERS;
    azos_u8 j;
    for (j = 1u; (j < n) && agree; j++) {
        agree = (in->eq_id[j] == in->eq_id[0]) && (in->eq_crc[j] == in->eq_crc[0]) &&
                (in->eq_leg[j] == in->eq_leg[0]) && (in->eq_phase[j] == in->eq_phase[0]);
    }
    return agree;
}

/**
 * @brief Take the active leg and mission phase of the other lanes.
 *
 * @llr LLR-FCS-FMS-066 adopt shall make the other lanes' active waypoint (limited to the last
 *      waypoint of the loaded route) and mission phase this lane's, start the leg at the
 *      waypoint before it (keeping the start of a leg to waypoint 0), end any turn, dwell or
 *      re-entry fix in progress, mark the mission started unless the phase is PREFLIGHT or
 *      LANDED, and count one equalisation.
 * @trace HLR-FCS-212
 */
static void adopt(fcs_fms_t *f, azos_u8 leg, azos_u8 phase)
{
    azos_u8 to = (leg < f->route.n) ? leg : (azos_u8)(f->route.n - 1u);
    if (to > 0u) {
        f->from_n = f->route.wpt[to - 1u].n;
        f->from_e = f->route.wpt[to - 1u].e;
    }
    f->to = to;
    if (phase < (azos_u8)FMS_PHASE_COUNT) {
        f->phase = phase;
    }
    f->started = (f->phase != (uint8_t)FMS_PREFLIGHT) && (f->phase != (uint8_t)FMS_LANDED);
    f->turn = false;
    f->dwell = false;
    f->fix = false;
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
 * @llr LLR-FCS-FMS-068 When this lane has a route loaded, disagrees with every compared lane,
 *      and those lanes agree among themselves (peers_agree) on this lane's route, for
 *      FMS_EQ_MS, this lane shall take their active waypoint and phase (adopt) and then agree.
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
    if (f->loaded && (n_dis == n) && peers_agree(in, n) && (in->eq_id[0] == f->route.id) &&
        (in->eq_crc[0] == f->route.crc)) {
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
 * @brief One flight-management step (40 Hz).
 *
 * @llr LLR-FCS-FMS-047 Each step shall process the route upload; with a navigation input that is
 *      not finite it shall report it, drop the FMS mode with a disconnect annunciation and give no
 *      command.
 * @llr LLR-FCS-FMS-048 The FMS mode shall be available with a route loaded and valid navigation:
 *      in flight, or on the ground in GROUND_RUN before the mission (phase PREFLIGHT).
 * @llr LLR-FCS-FMS-049 With the FMS engaged and navigation invalid the FMS shall report it and
 *      drop the FMS mode with a disconnect annunciation.
 * @llr LLR-FCS-FMS-050 The first engagement of a mission shall start it from waypoint 0 at the
 *      present position, in TAKEOFF on the ground and CLIMB in flight; a later engagement shall
 *      resume the active leg.
 * @llr LLR-FCS-FMS-051 On the ground a mission in TAKEOFF without the FMS engaged shall return to
 *      PREFLIGHT, and a mission in any other phase shall end in LANDED, dropping FMS and HOVER.
 * @llr LLR-FCS-FMS-052 Before the mission the leg to waypoint 0 shall start at the present
 *      position. The commands shall be valid only from an airborne mission step with the FMS
 *      engaged.
 * @llr LLR-FCS-FMS-063 Each step shall run the elevation monitor with finite navigation data
 *      and end by giving the navigation the flight-plan aerodrome elevation and its validity.
 * @llr LLR-FCS-FMS-070 Each step shall begin with the cross-lane equalisation (equalise).
 * @trace HLR-FCS-120, HLR-FCS-123, HLR-FCS-131, HLR-FCS-132, HLR-FCS-134, HLR-FCS-212
 */
void fcs_fms_step(fcs_fms_t *f, const fcs_fms_in_t *in, fcs_fms_out_t *out)
{
    fms_geo_t g;
    bool finite = fcs_finite(in->pos_n) && fcs_finite(in->pos_e) && fcs_finite(in->alt) &&
                  fcs_finite(in->agl) && fcs_finite(in->vn) && fcs_finite(in->ve);
    bool engaged;

    (void)memset(out, 0, sizeof(*out));
    (void)memset(&g, 0, sizeof(g));
    f->cmd.lat = false;
    f->cmd.vert = false;
    equalise(f, in);
    upload(f, in);
    fms_fault(f, FMS_FLT_NAV_RANGE, 0u, !finite);
    if (!finite) {
        if (in->engaged) {
            out->ap_clr = (uint16_t)AP_FMS;
            out->disc = true;
        }
        f->avail = false;
        f->was_engaged = false;
    } else {
        f->avail = f->loaded && in->nav_ok &&
                   (!in->on_ground || (in->gnd_run && !f->started && (f->phase == (uint8_t)FMS_PREFLIGHT)));
        fms_fault(f, FMS_FLT_NAV_LOST, 0u, (in->engaged || f->started) && !in->nav_ok);
        engaged = in->engaged && in->nav_ok && f->loaded;
        if (in->engaged && !engaged) {
            out->ap_clr = (uint16_t)AP_FMS;
            out->disc = true;
        }
        if (!f->started && f->loaded && (f->phase == (uint8_t)FMS_PREFLIGHT)) {
            f->to = 0u;
            f->from_n = in->pos_n;
            f->from_e = in->pos_e;
        }
        if (engaged && !f->was_engaged && !f->started) {
            f->started = true;
            f->to = 0u;
            f->from_n = in->pos_n;
            f->from_e = in->pos_e;
            f->ga = 0u;
            f->turn = false;
            f->dwell = false;
            f->fix = false;
            f->reentry = false;
            f->ga_hold = false;
            f->gates = false;
            f->gate_timer = 0u;
            f->lim_timer = 0u;
            f->phi_prev = 0.0f;
            f->flt.active = f->flt.active & ~(((azos_u32)1u << FMS_FLT_UNSTABLE) |
                                              ((azos_u32)1u << FMS_FLT_GA_LIMIT));
            f->phase = (uint8_t)(in->on_ground ? FMS_TAKEOFF : FMS_CLIMB);
        }
        if (f->loaded) {
            geometry(f, in, &g);
        }
        if (f->started && in->on_ground) {
            if (f->phase == (uint8_t)FMS_TAKEOFF) {
                if (!engaged) {
                    f->started = false;
                    f->phase = (uint8_t)FMS_PREFLIGHT;
                }
            } else {
                f->started = false;
                f->phase = (uint8_t)FMS_LANDED;
                f->oei_land = false;
                out->ap_clr = (uint16_t)(AP_FMS | AP_HOVER);
            }
        } else if (f->started && engaged) {
            mission(f, in, out, &g);
        } else {
            /* not engaged: state kept */
        }
        f->was_engaged = engaged;
        elev_monitor(f, in);
        telemetry(f, in, &g, engaged);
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
 *      number and CRC, active waypoint and mission phase of every other operating lane whose
 *      command message is fresh.
 * @trace HLR-FCS-120, HLR-FCS-121, HLR-FCS-122, HLR-FCS-123, HLR-FCS-133, HLR-FCS-212
 */
void fcs_proc_fms(void *arg)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_p0_t *p0 = &l->p0;
    const fcs_nav_t *n = &p0->nav;
    hal_route_t r;
    fcs_fms_in_t in;
    fcs_fms_out_t out;
    uint8_t j;

    (void)memset(&in, 0, sizeof(in));
    (void)memset(&r, 0, sizeof(r));
    in.route_rd = (l->hal->ops->route_read != NULL) && (l->hal->ops->route_read(l->hal->ctx, &r) == HAL_OK);
    in.route = &r;
    for (j = 0u; j < HAL_LANES; j++) {
        if (!l->simplex && (j != l->lane) && p0->sens_fresh[j] &&
            (p0->rx_sens[j].state == (uint8_t)LS_OPERATE) && (in.n_peer < FMS_PEERS)) {
            in.peer_id[in.n_peer] = p0->rx_sens[j].route_id;
            in.peer_crc[in.n_peer] = p0->rx_sens[j].route_crc;
            in.peer_stat[in.n_peer] = p0->rx_sens[j].route_stat;
            in.peer_lane[in.n_peer] = j;
            in.n_peer++;
        }
        if (!l->simplex && (j != l->lane) && p0->cmd_fresh[j] &&
            (p0->rx_cmd[j].state == (uint8_t)LS_OPERATE) && (in.n_eq < FMS_PEERS)) {
            in.eq_id[in.n_eq] = p0->rx_cmd[j].fms_route_id;
            in.eq_crc[in.n_eq] = p0->rx_cmd[j].fms_route_crc;
            in.eq_leg[in.n_eq] = p0->rx_cmd[j].fms_leg;
            in.eq_phase[in.n_eq] = p0->rx_cmd[j].fms_phase;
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
    in.agl_ok = n->agl_ok;
    in.ra_ok = n->ra_ok;
    in.gnd_ok = n->gnd_ok;
    in.gnd_elev = n->gnd_elev;
    in.pos_n = n->pos_n;
    in.pos_e = n->pos_e;
    in.alt = n->alt;
    in.agl = n->agl;
    in.vn = n->vn;
    in.ve = n->ve;

    fcs_fms_step(&p0->fms, &in, &out);

    p0->ap = (uint16_t)((p0->ap | out.ap_set) & (uint16_t)~out.ap_clr);
    if (out.disc) {
        p0->ap_disc_timer = FCS_FRAMES(FMS_DISC_MS);
    }
    if (out.hold) {
        p0->pos_hold = true;
        p0->pos_ref_n = out.hold_n;
        p0->pos_ref_e = out.hold_e;
    }
}
