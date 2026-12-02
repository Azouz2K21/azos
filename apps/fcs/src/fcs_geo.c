/**
 * @file fcs_geo.c
 * @brief Geodesy of the flight software: position codes, local frames (azimuthal equidistant
 *        about a centre, on the sphere of the Gaussian radius there), velocities in a frame and
 *        the vote of a position. See fcs_geo.h and docs/design/long-range-navigation.md.
 *
 * The formulas are written with the differences of latitude and longitude (exact integers
 * before they become radians), never with differences of trigonometric functions of whole
 * angles, so that single precision keeps about seven digits of the distance from the centre
 * whatever the centre's latitude and longitude.
 */
#include <math.h>
#include <stddef.h>

#include "fcs_geo.h"
#include "fcs_internal.h"
#include "fcs_util.h"
#include "fcs_util_params.h"

/** A direction pair of the projection: the same great circle seen at the centre and at the point. */
typedef struct {
    azos_f32 un, ue; /**< Unit vector from the centre toward the point, true north and east at the centre. */
    azos_f32 pn, pe; /**< Unit vector away from the centre, true north and east at the point. */
    azos_f32 c;      /**< Angular distance, rad. */
    azos_f32 k;      /**< Scale across the radial direction (c / sin c). */
} geo_arc_t;

/**
 * @brief A 32-bit pattern as a two's-complement code.
 *
 * @llr LLR-FCS-GEO-001 geo_wrap shall return the signed 32-bit value whose two's-complement
 *      pattern is the given unsigned value.
 * @trace HLR-FCS-250
 */
static azos_s32 geo_wrap(azos_u32 u)
{
    azos_s32 s;
    if (u <= (azos_u32)AZOS_S32_MAX) {
        s = (azos_s32)u;
    } else {
        s = -(azos_s32)(~u) - 1;
    }
    return s;
}

/**
 * @brief Difference of two position codes.
 *
 * @llr LLR-FCS-GEO-002 fcs_geo_diff shall return a - b modulo 2^32 as a signed value, so that
 *      the difference of two longitudes is the shorter way round.
 * @trace HLR-FCS-250
 */
azos_s32 fcs_geo_diff(azos_s32 a, azos_s32 b)
{
    return geo_wrap((azos_u32)a - (azos_u32)b);
}

/**
 * @brief Gaussian radius of curvature of the WGS-84 ellipsoid.
 *
 * @llr LLR-FCS-GEO-003 fcs_geo_radius shall return GEO_WGS84_B / (1 - GEO_WGS84_E2 sin^2(lat))
 *      for a latitude code.
 * @trace HLR-FCS-250
 */
azos_f32 fcs_geo_radius(azos_s32 lat)
{
    azos_f32 s = sinf((azos_f32)lat * GEO_CODE_RAD);
    return GEO_WGS84_B / (1.0f - (GEO_WGS84_E2 * s * s));
}

/**
 * @brief Whether a position can be used.
 *
 * @llr LLR-FCS-GEO-004 fcs_geo_valid shall return true for a latitude within GEO_LAT_MAX of the
 *      equator.
 * @trace HLR-FCS-250
 */
azos_bool fcs_geo_valid(hal_geo_t p)
{
    return (p.lat <= GEO_LAT_MAX) && (p.lat >= -GEO_LAT_MAX);
}

/**
 * @brief Whether two positions are the same codes.
 *
 * @llr LLR-FCS-GEO-005 fcs_geo_same shall return true when both codes are equal.
 * @trace HLR-FCS-250
 */
azos_bool fcs_geo_same(hal_geo_t a, hal_geo_t b)
{
    return (a.lat == b.lat) && (a.lon == b.lon);
}

/**
 * @brief Metres of one position code at a latitude.
 *
 * @llr LLR-FCS-GEO-006 fcs_geo_scale shall give the metres of one latitude code, GEO_CODE_RAD
 *      times the Gaussian radius at the latitude, and of one longitude code, that times the
 *      cosine of the latitude, the cosine not below GEO_COS_MIN (so that neither is 0).
 * @trace HLR-FCS-250
 */
void fcs_geo_scale(azos_s32 lat, azos_f32 *kn, azos_f32 *ke)
{
    azos_f32 k = GEO_CODE_RAD * fcs_geo_radius(lat);
    azos_f32 c = cosf((azos_f32)lat * GEO_CODE_RAD);
    *kn = k;
    *ke = k * ((c > GEO_COS_MIN) ? c : GEO_COS_MIN);
}

/**
 * @brief Add a number of codes to a position code.
 *
 * @llr LLR-FCS-GEO-007 fcs_geo_code shall return the base code plus the number of codes rounded
 *      to the nearest integer (limited to +-GEO_CODE_LIMIT), modulo 2^32.
 * @trace HLR-FCS-250
 */
azos_s32 fcs_geo_code(azos_s32 base, azos_f32 codes)
{
    azos_f32 c = floorf(fcs_clamp(codes, -GEO_CODE_LIMIT, GEO_CODE_LIMIT) + UTL_HALF);
    azos_s32 d = (azos_s32)fcs_clamp(c, -GEO_CODE_LIMIT, GEO_CODE_LIMIT);
    return geo_wrap((azos_u32)base + (azos_u32)d);
}

/**
 * @brief Centre a frame on a position, with true north and east at the centre as its axes.
 *
 * @llr LLR-FCS-GEO-008 fcs_frame_set shall set the frame's centre, the Gaussian radius, sine and
 *      cosine of its latitude, the centre's coordinates (0, 0) and no rotation.
 * @trace HLR-FCS-250
 */
void fcs_frame_set(fcs_frame_t *f, hal_geo_t ref)
{
    azos_f32 phi = (azos_f32)ref.lat * GEO_CODE_RAD;
    f->ref = ref;
    f->radius = fcs_geo_radius(ref.lat);
    f->sin0 = sinf(phi);
    f->cos0 = cosf(phi);
    f->on = 0.0f;
    f->oe = 0.0f;
    f->rc = 1.0f;
    f->rs = 0.0f;
}

/**
 * @brief The great circle from a frame's centre to a position.
 *
 * @llr LLR-FCS-GEO-009 geo_arc shall compute, from the differences dphi and dlam of the latitude
 *      and longitude codes: the vector (sin dphi + 2 sin phi0 cos phi sin^2(dlam / 2),
 *      sin dlam cos phi), whose direction is the true bearing from the centre and whose length
 *      is the sine of the angular distance c; the vector (sin dphi - 2 sin phi cos phi0
 *      sin^2(dlam / 2), sin dlam cos phi0), the same direction of travel in true north and east
 *      at the position; c = 2 atan2(sqrt a, sqrt(1 - a)) with a = sin^2(dphi / 2) + cos phi0
 *      cos phi sin^2(dlam / 2); and the cross scale c / sin c. For a sine below GEO_TINY the
 *      distance shall be 0, the directions north and the scale 1.
 * @trace HLR-FCS-250
 */
static void geo_arc(const fcs_frame_t *f, hal_geo_t p, geo_arc_t *g)
{
    azos_f32 dphi = (azos_f32)fcs_geo_diff(p.lat, f->ref.lat) * GEO_CODE_RAD;
    azos_f32 dlam = (azos_f32)fcs_geo_diff(p.lon, f->ref.lon) * GEO_CODE_RAD;
    azos_f32 sd = sinf(dphi);
    azos_f32 cd = cosf(dphi);
    azos_f32 sinp = (f->sin0 * cd) + (f->cos0 * sd);
    azos_f32 cosp = (f->cos0 * cd) - (f->sin0 * sd);
    azos_f32 h = sinf(UTL_HALF * dphi);
    azos_f32 s = sinf(UTL_HALF * dlam);
    azos_f32 s2 = s * s;
    azos_f32 sl = sinf(dlam);
    azos_f32 t0 = f->sin0 * cosp * s2;
    azos_f32 t1 = sinp * f->cos0 * s2;
    azos_f32 xn = sd + (t0 + t0);
    azos_f32 xe = sl * cosp;
    azos_f32 yn = sd - (t1 + t1);
    azos_f32 ye = sl * f->cos0;
    azos_f32 sx = sqrtf((xn * xn) + (xe * xe));
    azos_f32 sy = sqrtf((yn * yn) + (ye * ye));
    azos_f32 a = fcs_clamp((h * h) + (f->cos0 * cosp * s2), 0.0f, 1.0f);
    azos_f32 half = atan2f(sqrtf(a), sqrtf(1.0f - a));
    if ((sx > GEO_TINY) && (sy > GEO_TINY)) {
        g->un = xn / sx;
        g->ue = xe / sx;
        g->pn = yn / sy;
        g->pe = ye / sy;
        g->c = half + half;
        g->k = g->c / sx;
    } else {
        g->un = 1.0f;
        g->ue = 0.0f;
        g->pn = 1.0f;
        g->pe = 0.0f;
        g->c = 0.0f;
        g->k = 1.0f;
    }
}

/**
 * @brief A position in a frame, with the map of a velocity there.
 *
 * @llr LLR-FCS-GEO-010 fcs_frame_fix shall give the distance from the centre (the radius times
 *      the angular distance of geo_arc), the coordinates (the distance along the bearing, turned
 *      by the frame's rotation and moved by the centre's coordinates) and the matrix that maps a
 *      velocity in true north and east at the position to the rate of the coordinates: along
 *      the great circle unchanged, across it times c / sin c, turned by the frame's rotation.
 * @trace HLR-FCS-250
 */
void fcs_frame_fix(const fcs_frame_t *f, hal_geo_t p, fcs_fix_t *x)
{
    geo_arc_t g;
    azos_f32 an;
    azos_f32 ae;
    azos_f32 jnn;
    azos_f32 jne;
    azos_f32 jen;
    azos_f32 jee;
    geo_arc(f, p, &g);
    x->dist = f->radius * g.c;
    an = x->dist * g.un;
    ae = x->dist * g.ue;
    x->n = f->on + ((f->rc * an) - (f->rs * ae));
    x->e = f->oe + ((f->rs * an) + (f->rc * ae));
    jnn = (g.un * g.pn) + (g.k * g.ue * g.pe);
    jne = (g.un * g.pe) - (g.k * g.ue * g.pn);
    jen = (g.ue * g.pn) - (g.k * g.un * g.pe);
    jee = (g.ue * g.pe) + (g.k * g.un * g.pn);
    x->jnn = (f->rc * jnn) - (f->rs * jen);
    x->jne = (f->rc * jne) - (f->rs * jee);
    x->jen = (f->rs * jnn) + (f->rc * jen);
    x->jee = (f->rs * jne) + (f->rc * jee);
}

/**
 * @brief Coordinates of a position in a frame.
 *
 * @llr LLR-FCS-GEO-011 fcs_frame_point shall give the coordinates of fcs_frame_fix.
 * @trace HLR-FCS-250
 */
void fcs_frame_point(const fcs_frame_t *f, hal_geo_t p, azos_f32 *n, azos_f32 *e)
{
    fcs_fix_t x;
    fcs_frame_fix(f, p, &x);
    *n = x.n;
    *e = x.e;
}

/**
 * @brief Centre a frame on a position and write it in the coordinates of another frame.
 *
 * @llr LLR-FCS-GEO-012 fcs_frame_align shall centre the frame on the position (fcs_frame_set),
 *      give its centre the coordinates the position has in the other frame, and turn it so that
 *      true north at its centre has the direction it has in the other frame there (the unit
 *      vector of the image of a north velocity).
 * @trace HLR-FCS-251
 */
void fcs_frame_align(fcs_frame_t *f, hal_geo_t ref, const fcs_frame_t *to)
{
    fcs_fix_t x;
    azos_f32 l;
    fcs_frame_fix(to, ref, &x);
    fcs_frame_set(f, ref);
    f->on = x.n;
    f->oe = x.e;
    l = sqrtf((x.jnn * x.jnn) + (x.jen * x.jen));
    if (l > GEO_TINY) {
        f->rc = x.jnn / l;
        f->rs = x.jen / l;
    }
}

/**
 * @brief Position of a point of a frame.
 *
 * @llr LLR-FCS-GEO-013 fcs_frame_geo shall undo the frame's move and rotation, take the distance
 *      d and the bearing theta of the point from the centre, c = d / radius, and return the
 *      position whose latitude differs from the centre's by the root x of
 *      2 cos(phi0 + x / 2) sin(x / 2) = cos phi0 sin c cos theta - 2 sin phi0 sin^2(c / 2), found
 *      by GEO_INV_ITER Newton steps from c cos theta, and whose longitude differs by
 *      atan2(sin theta sin c, cos phi0 cos c - sin phi0 sin c cos theta); the centre itself for
 *      a distance of 0. A latitude found beyond a pole shall be given as the latitude the same
 *      angle short of it.
 * @trace HLR-FCS-250
 */
hal_geo_t fcs_frame_geo(const fcs_frame_t *f, azos_f32 n, azos_f32 e)
{
    azos_f32 a = n - f->on;
    azos_f32 b = e - f->oe;
    azos_f32 an = (f->rc * a) + (f->rs * b);
    azos_f32 ae = (f->rc * b) - (f->rs * a);
    azos_f32 d = sqrtf((an * an) + (ae * ae));
    hal_geo_t out = f->ref;
    if (d > GEO_TINY) {
        azos_f32 phi0 = (azos_f32)f->ref.lat * GEO_CODE_RAD;
        azos_f32 c = d / f->radius;
        azos_f32 ct = an / d;
        azos_f32 st = ae / d;
        azos_f32 sc = sinf(c);
        azos_f32 hc = sinf(UTL_HALF * c);
        azos_f32 hh = hc * hc;
        azos_f32 dd = (f->cos0 * sc * ct) - (f->sin0 * (hh + hh));
        azos_f32 x = c * ct;
        azos_f32 dlam;
        azos_u32 i;
        for (i = 0u; i < GEO_INV_ITER; i++) {
            azos_f32 hx = UTL_HALF * x;
            azos_f32 g = cosf(phi0 + hx) * sinf(hx);
            azos_f32 slope = cosf(phi0 + x);
            if (fcs_absf(slope) > GEO_TINY) {
                x -= ((g + g) - dd) / slope;
            }
        }
        dlam = atan2f(st * sc, (f->cos0 * cosf(c)) - (f->sin0 * sc * ct));
        out.lat = fcs_geo_code(f->ref.lat, x / GEO_CODE_RAD);
        out.lon = fcs_geo_code(f->ref.lon, dlam / GEO_CODE_RAD);
        if (out.lat > GEO_LAT_POLE) {
            out.lat = (GEO_LAT_POLE - out.lat) + GEO_LAT_POLE; /* over the north pole */
        } else if (out.lat < -GEO_LAT_POLE) {
            out.lat = (-GEO_LAT_POLE - out.lat) - GEO_LAT_POLE; /* over the south pole */
        } else {
            /* a latitude */
        }
    }
    return out;
}

/**
 * @brief A true velocity as the rate of a frame's coordinates.
 *
 * @llr LLR-FCS-GEO-014 fcs_fix_vel shall return the matrix of the fix times the velocity in true
 *      north and east.
 * @trace HLR-FCS-250
 */
void fcs_fix_vel(const fcs_fix_t *x, azos_f32 vn, azos_f32 ve, azos_f32 *fn, azos_f32 *fe)
{
    *fn = (x->jnn * vn) + (x->jne * ve);
    *fe = (x->jen * vn) + (x->jee * ve);
}

/**
 * @brief A vector of a frame as a velocity in true north and east at the fix.
 *
 * @llr LLR-FCS-GEO-015 fcs_fix_true shall return the inverse of the matrix of the fix times the
 *      frame vector, and the vector unchanged when the matrix has no inverse (determinant
 *      within GEO_TINY of 0).
 * @trace HLR-FCS-250
 */
void fcs_fix_true(const fcs_fix_t *x, azos_f32 fn, azos_f32 fe, azos_f32 *vn, azos_f32 *ve)
{
    azos_f32 det = (x->jnn * x->jee) - (x->jne * x->jen);
    if (fcs_absf(det) > GEO_TINY) {
        *vn = ((x->jee * fn) - (x->jne * fe)) / det;
        *ve = ((x->jnn * fe) - (x->jen * fn)) / det;
    } else {
        *vn = fn;
        *ve = fe;
    }
}

/**
 * @brief North and east distance from one position to another.
 *
 * @llr LLR-FCS-GEO-016 fcs_geo_delta shall give the coordinates of the second position in the
 *      frame centred on the first: its distance along its true bearing there.
 * @trace HLR-FCS-250
 */
void fcs_geo_delta(hal_geo_t from, hal_geo_t to, azos_f32 *dn, azos_f32 *de)
{
    fcs_frame_t f;
    fcs_frame_set(&f, from);
    fcs_frame_point(&f, to, dn, de);
}

/**
 * @brief The position a north and east distance from another.
 *
 * @llr LLR-FCS-GEO-017 fcs_geo_offset shall return the position that has the given coordinates
 *      in the frame centred on the given position (the inverse of fcs_geo_delta).
 * @trace HLR-FCS-250
 */
hal_geo_t fcs_geo_offset(hal_geo_t from, azos_f32 dn, azos_f32 de)
{
    fcs_frame_t f;
    fcs_frame_set(&f, from);
    return fcs_frame_geo(&f, dn, de);
}

/**
 * @brief Vote a position from up to three lanes.
 *
 * @llr LLR-FCS-GEO-018 fcs_geo_vote shall vote the latitude and the longitude codes separately
 *      as values (LLR-FCS-VOT-001), each as its difference modulo 2^32 from the first value
 *      used, and return that value plus the voted differences; it shall return the zero position
 *      when no value is used, and give the number of values used.
 * @trace HLR-FCS-250, HLR-FCS-011
 */
hal_geo_t fcs_geo_vote(const hal_geo_t v[HAL_LANES], const azos_bool use[HAL_LANES], azos_u8 *n_used)
{
    hal_geo_t out = { 0, 0 };
    azos_f32 la[HAL_LANES] = { 0.0f, 0.0f, 0.0f };
    azos_f32 lo[HAL_LANES] = { 0.0f, 0.0f, 0.0f };
    azos_bool have = false;
    hal_geo_t ref = { 0, 0 };
    azos_u8 n = 0u;
    azos_u8 i;
    for (i = 0u; i < HAL_LANES; i++) {
        if (use[i]) {
            if (!have) {
                ref = v[i];
                have = true;
            }
            la[i] = (azos_f32)fcs_geo_diff(v[i].lat, ref.lat);
            lo[i] = (azos_f32)fcs_geo_diff(v[i].lon, ref.lon);
        }
    }
    if (have) {
        out.lat = fcs_geo_code(ref.lat, fcs_vote_value(la, use, false, &n));
        out.lon = fcs_geo_code(ref.lon, fcs_vote_value(lo, use, false, &n));
    }
    if (n_used != NULL) {
        *n_used = n;
    }
    return out;
}
