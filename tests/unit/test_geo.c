/**
 * @file test_geo.c
 * @brief Unit tests of the flight software's geodesy (apps/fcs/src/fcs_geo.c) and of the
 *        navigation built on it: position codes, local frames against a double-precision
 *        reference, the map of velocities, frames aligned with the route's frame, the vote of
 *        positions and the navigation anchor that follows the aircraft.
 *
 * The reference is written here in double precision from the textbook formulas (haversine,
 * forward azimuth, direct problem on the sphere of the Gaussian radius), independent of
 * fcs_geo.c. The worst errors found are printed: they are the numbers of the error budget in
 * docs/design/long-range-navigation.md.
 */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "commands.h"
#include "fcs_geo.h"
#include "fcs_internal.h"
#include "geo_ut.h"
#include "ut.h"
#include "wmm.h"
#include "world.h"

void suite_geo(void);

#define PI_D 3.14159265358979323846
#define D2R_D (PI_D / 180.0)
#define WGS84_A 6378137.0
#define WGS84_F (1.0 / 298.257223563)

/* Airports of the long flight (OurAirports reference points). */
#define KLAX_LAT 33.942501
#define KLAX_LON (-118.407997)
#define KSFO_LAT 37.618999
#define KSFO_LON (-122.375)

/* ---- Double-precision reference ---------------------------------------------------------------- */

static double ref_radius(double lat_deg)
{
    double e2 = WGS84_F * (2.0 - WGS84_F);
    double s = sin(lat_deg * D2R_D);
    return WGS84_A * sqrt(1.0 - e2) / (1.0 - e2 * s * s);
}

/** Azimuthal-equidistant coordinates of (lat, lon) about (lat0, lon0), deg in, m out. */
static void ref_project(double lat0, double lon0, double lat, double lon, double *n, double *e)
{
    double p1 = lat0 * D2R_D, p2 = lat * D2R_D;
    double dl = remainder(lon - lon0, 360.0) * D2R_D;
    double sp = sin((p2 - p1) / 2.0), sl = sin(dl / 2.0);
    double a = sp * sp + cos(p1) * cos(p2) * sl * sl;
    double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));
    double brg = atan2(sin(dl) * cos(p2), cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl));
    double d = c * ref_radius(lat0);
    *n = d * cos(brg);
    *e = d * sin(brg);
}

/** The point a distance (m) along a bearing (rad) from (lat0, lon0), deg. */
static void ref_direct(double lat0, double lon0, double brg, double d, double *lat, double *lon)
{
    double p1 = lat0 * D2R_D;
    double c = d / ref_radius(lat0);
    double p2 = asin(sin(p1) * cos(c) + cos(p1) * sin(c) * cos(brg));
    double l2 = lon0 * D2R_D + atan2(sin(brg) * sin(c) * cos(p1), cos(c) - sin(p1) * sin(p2));
    *lat = p2 / D2R_D;
    *lon = remainder(l2 / D2R_D, 360.0);
}

/** Error (m) of fcs_frame_point against the reference for one point. */
static double point_error(double lat0, double lon0, double brg, double d)
{
    fcs_frame_t f;
    hal_geo_t ref = ut_geo_deg(lat0, lon0);
    hal_geo_t p;
    double lat, lon, rn, re;
    float n, e;
    ref_direct(ut_deg(ref.lat), ut_deg(ref.lon), brg, d, &lat, &lon);
    p = ut_geo_deg(lat, lon);
    /* the reference from the codes themselves, so that their rounding is not counted */
    ref_project(ut_deg(ref.lat), ut_deg(ref.lon), ut_deg(p.lat), ut_deg(p.lon), &rn, &re);
    fcs_frame_set(&f, ref);
    fcs_frame_point(&f, p, &n, &e);
    return hypot((double)n - rn, (double)e - re);
}

/** Centres the frames are tried at: the long flight's airports, the equator at Greenwich, the
    date line, the far south and a high latitude. */
static const double k_centres[][2] = {
    { KLAX_LAT, KLAX_LON }, { KSFO_LAT, KSFO_LON }, { 0.0003, -0.0002 }, { 12.5, 179.9995 },
    { -54.84, -68.3 }, { 78.25, 15.47 }, { 45.5887, -122.5975 }, { -33.95, 151.18 },
};

static double worst_at(double d)
{
    double worst = 0.0;
    unsigned c;
    int b;
    for (c = 0; c < UT_COUNT(k_centres); c++) {
        for (b = 0; b < 72; b++) {
            double err = point_error(k_centres[c][0], k_centres[c][1], (double)b * 5.0 * D2R_D + 0.013, d);
            if (err > worst) worst = err;
        }
    }
    return worst;
}

/* ---- Position codes ---------------------------------------------------------------------------- */

/* @verifies LLR-FCS-GEO-001 LLR-FCS-GEO-002 LLR-FCS-GEO-003 LLR-FCS-GEO-004 LLR-FCS-GEO-005
 *           LLR-FCS-GEO-006 LLR-FCS-GEO-007 LLR-PRM-FCS-GEO-001 HLR-FCS-250 */
static void t_geo_codes(void)
{
    hal_geo_t a = ut_geo_deg(KLAX_LAT, KLAX_LON);
    hal_geo_t b = a;
    float kn, ke;
    /* one code is pi / 2^31 rad: 9.3 mm of latitude */
    UT_NEAR((double)GEO_CODE_RAD, PI_D / 2147483648.0, 1e-16);
    UT_EQ(ut_code(90.0), 1073741824);
    UT_EQ(ut_code(-180.0), INT32_MIN);
    UT_EQ(ut_code(180.0), INT32_MIN); /* 180 E is 180 W */
    /* differences wrap: 0.001 deg across the date line is 11930 codes, not 359.999 deg */
    UT_EQ(fcs_geo_diff(ut_code(-179.9995), ut_code(179.9995)), 11930);
    UT_EQ(fcs_geo_diff(ut_code(179.9995), ut_code(-179.9995)), -11930);
    UT_EQ(fcs_geo_diff(5, -7), 12);
    UT_EQ(fcs_geo_diff(INT32_MIN, INT32_MAX), 1);
    /* adding codes: rounded to the nearest, wrapping, limited to what a float can hold */
    UT_EQ(fcs_geo_code(100, 2.4f), 102);
    UT_EQ(fcs_geo_code(100, 2.6f), 103);
    UT_EQ(fcs_geo_code(100, -2.6f), 97);
    UT_EQ(fcs_geo_code(INT32_MAX, 2.0f), INT32_MIN + 1);
    UT_EQ(fcs_geo_code(0, 1.0e12f), 2147483520);
    UT_EQ(fcs_geo_code(0, -1.0e12f), -2147483520);
    UT_EQ(fcs_geo_code(0, NAN), -2147483520); /* never undefined */
    /* validity: within 89 deg of the equator */
    UT_ASSERT(fcs_geo_valid(a));
    UT_ASSERT(fcs_geo_valid(ut_geo_deg(-88.9, 10.0)));
    UT_ASSERT(!fcs_geo_valid(ut_geo_deg(89.1, 10.0)));
    UT_ASSERT(!fcs_geo_valid(ut_geo_deg(-89.1, 10.0)));
    UT_ASSERT(fcs_geo_same(a, b));
    b.lon++;
    UT_ASSERT(!fcs_geo_same(a, b));
    /* Gaussian radius of curvature: 6 370.2 km at KLAX, to the single-precision resolution */
    UT_NEAR(fcs_geo_radius(a.lat), ref_radius(KLAX_LAT), 1.0);
    UT_NEAR(fcs_geo_radius(ut_code(0.0)), 6356752.3, 1.0);          /* b at the equator */
    UT_NEAR(fcs_geo_radius(ut_code(78.25)), ref_radius(78.25), 1.0);
    /* metres of a code: north 9.3 mm, east shorter by the cosine of the latitude */
    fcs_geo_scale(a.lat, &kn, &ke);
    UT_NEAR(kn, ref_radius(KLAX_LAT) * PI_D / 2147483648.0, 1e-9);
    UT_NEAR(ke, kn * cos(KLAX_LAT * D2R_D), 1e-9);
    fcs_geo_scale(ut_code(89.9), &kn, &ke);
    UT_ASSERT(ke > 0.017f * kn); /* never 0 */
}

/* ---- Frames ------------------------------------------------------------------------------------ */

/* @verifies LLR-FCS-GEO-008 LLR-FCS-GEO-009 LLR-FCS-GEO-010 LLR-FCS-GEO-011 LLR-FCS-GEO-016
 *           HLR-FCS-250 HLR-FCS-251 */
static void t_geo_frame_accuracy(void)
{
    static const double dist[] = { 1.0, 30.0, 500.0, 3000.0, 50000.0, 250000.0, 541900.0, 1.0e6, 2.0e6, 4.0e6 };
    static const double limit[] = { 1e-4, 1e-4, 1e-3, 0.01, 0.05, 0.2, 0.4, 0.6, 1.0, 1.5 };
    unsigned i;
    float dn, de;
    double rn, re;
    hal_geo_t klax = ut_geo_deg(KLAX_LAT, KLAX_LON), ksfo = ut_geo_deg(KSFO_LAT, KSFO_LON);
    printf("    frame point, worst error over 8 centres and 72 bearings (single precision):\n");
    for (i = 0; i < UT_COUNT(dist); i++) {
        double w = worst_at(dist[i]);
        printf("      %9.1f km from the centre: %.4f m (limit %.4f m)\n", dist[i] / 1000.0, w, limit[i]);
        UT_ASSERT(w <= limit[i]);
    }
    /* the same position: no distance, and one code apart is 9 mm north */
    fcs_geo_delta(klax, klax, &dn, &de);
    UT_NEAR(dn, 0.0, 0.0);
    UT_NEAR(de, 0.0, 0.0);
    {
        hal_geo_t q = klax;
        q.lat++;
        fcs_geo_delta(klax, q, &dn, &de);
        UT_NEAR(dn, 0.009319, 1e-5);
        UT_NEAR(de, 0.0, 1e-7);
    }
    /* KLAX to KSFO: the great-circle distance and initial bearing of the reference */
    ref_project(ut_deg(klax.lat), ut_deg(klax.lon), ut_deg(ksfo.lat), ut_deg(ksfo.lon), &rn, &re);
    fcs_geo_delta(klax, ksfo, &dn, &de);
    printf("    KLAX to KSFO: %.3f km, initial true bearing %.3f deg (reference %.3f km, %.3f deg)\n",
           hypot(dn, de) / 1000.0, fmod(atan2(de, dn) / D2R_D + 360.0, 360.0), hypot(rn, re) / 1000.0,
           fmod(atan2(re, rn) / D2R_D + 360.0, 360.0));
    UT_NEAR(hypot(dn, de), hypot(rn, re), 0.3);
    UT_NEAR(atan2(de, dn), atan2(re, rn), 1e-6);
    UT_NEAR(hypot(dn, de), 543.1e3, 100.0); /* between the airports' reference points */
    /* across the date line: 20 km east of 179.9 E */
    {
        hal_geo_t w = ut_geo_deg(12.5, 179.9);
        double lat, lon;
        ref_direct(12.5, 179.9, PI_D / 2.0, 20000.0, &lat, &lon);
        UT_ASSERT(lon < -179.0);
        fcs_geo_delta(w, ut_geo_deg(lat, lon), &dn, &de);
        UT_NEAR(de, 20000.0, 0.02);
        UT_NEAR(dn, 0.0, 0.02);
    }
}

/* @verifies LLR-FCS-GEO-013 LLR-FCS-GEO-017 HLR-FCS-250 */
static void t_geo_frame_inverse(void)
{
    static const double dist[] = { 0.02, 30.0, 3000.0, 50000.0, 541900.0, 2.0e6, 4.0e6 };
    static const double limit[] = { 0.012, 0.012, 0.015, 0.05, 0.4, 1.2, 3.5 }; /* the C library's sinf and cosf differ between hosts */
    unsigned c, i;
    int b;
    printf("    position of a frame point and back, worst error (a code is 9 mm):\n");
    for (i = 0; i < UT_COUNT(dist); i++) {
        double worst = 0.0;
        for (c = 0; c < UT_COUNT(k_centres); c++) {
            fcs_frame_t f;
            hal_geo_t ref = ut_geo_deg(k_centres[c][0], k_centres[c][1]);
            fcs_frame_set(&f, ref);
            for (b = 0; b < 36; b++) {
                double brg = (double)b * 10.0 * D2R_D + 0.02;
                float n = (float)(dist[i] * cos(brg)), e = (float)(dist[i] * sin(brg));
                hal_geo_t p;
                double rn, re, err, lat, lon;
                ref_direct(ut_deg(ref.lat), ut_deg(ref.lon), brg, dist[i], &lat, &lon);
                /* positions are used within 89 deg of latitude: not round or over a pole */
                if (fabs(k_centres[c][0]) + dist[i] / 111000.0 > 85.0) continue;
                p = fcs_frame_geo(&f, n, e);
                /* where the position found really is, by the reference */
                ref_project(ut_deg(ref.lat), ut_deg(ref.lon), ut_deg(p.lat), ut_deg(p.lon), &rn, &re);
                err = hypot(rn - (double)n, re - (double)e);
                if (err > worst) worst = err;
                UT_ASSERT(fcs_geo_valid(p));
            }
        }
        printf("      %9.3f km from the centre: %.4f m (limit %.4f m)\n", dist[i] / 1000.0, worst, limit[i]);
        UT_ASSERT(worst <= limit[i]);
    }
    /* the centre itself, and the inverse of fcs_geo_delta */
    {
        hal_geo_t klax = ut_geo_deg(KLAX_LAT, KLAX_LON);
        hal_geo_t q = fcs_geo_offset(klax, 0.0f, 0.0f);
        float dn, de;
        UT_ASSERT(fcs_geo_same(q, klax));
        q = fcs_geo_offset(klax, 1234.5f, -876.25f);
        fcs_geo_delta(klax, q, &dn, &de);
        UT_NEAR(dn, 1234.5, 0.01);
        UT_NEAR(de, -876.25, 0.01);
    }
}

/* @verifies LLR-FCS-GEO-010 LLR-FCS-GEO-014 LLR-FCS-GEO-015 HLR-FCS-251 */
static void t_geo_velocity(void)
{
    /* the aircraft at KLAX in the frame of KSFO (the frame of the leg's end, 543 km away) */
    hal_geo_t ksfo = ut_geo_deg(KSFO_LAT, KSFO_LON);
    double plat = KLAX_LAT, plon = KLAX_LON;
    fcs_frame_t f;
    fcs_fix_t x;
    double n0, e0, n1, e1, n2, e2;
    double step = 1.0e-4; /* deg, about 11 m */
    float fn, fe, vn, ve;
    double jnn, jne, jen, jee;
    fcs_frame_set(&f, ksfo);
    fcs_frame_fix(&f, ut_geo_deg(plat, plon), &x);
    /* the reference: how the coordinates move for a metre north and a metre east at the aircraft */
    ref_project(KSFO_LAT, KSFO_LON, plat, plon, &n0, &e0);
    ref_project(KSFO_LAT, KSFO_LON, plat + step, plon, &n1, &e1);
    ref_project(KSFO_LAT, KSFO_LON, plat, plon + step, &n2, &e2);
    {
        double mn = step * D2R_D * ref_radius(KSFO_LAT);         /* the frame's sphere */
        double me = mn * cos(plat * D2R_D);
        jnn = (n1 - n0) / mn;
        jen = (e1 - e0) / mn;
        jne = (n2 - n0) / me;
        jee = (e2 - e0) / me;
    }
    printf("    velocity map at KLAX in the frame of KSFO: north -> (%.5f, %.5f), east -> (%.5f, %.5f): "
           "true north is %.3f deg from the frame's north\n",
           x.jnn, x.jen, x.jne, x.jee, atan2(x.jen, x.jnn) / D2R_D);
    UT_NEAR(x.jnn, jnn, 2e-5);
    UT_NEAR(x.jen, jen, 2e-5);
    UT_NEAR(x.jne, jne, 2e-5);
    UT_NEAR(x.jee, jee, 2e-5);
    UT_NEAR(x.dist, hypot(n0, e0), 0.3);
    /* the meridians converge by about 2.3 deg between the two airports */
    UT_NEAR(fabs(atan2(x.jen, x.jnn)) / D2R_D, 2.33, 0.1);
    /* 75 m/s toward KSFO at KLAX is 75 m/s along the line to the centre in the frame */
    {
        double brg = atan2(-e0, -n0); /* frame bearing from the aircraft to the centre */
        float tn = (float)(75.0 * (cos(brg) * x.jee - sin(brg) * x.jne) / (x.jnn * x.jee - x.jne * x.jen));
        float te = (float)(75.0 * (sin(brg) * x.jnn - cos(brg) * x.jen) / (x.jnn * x.jee - x.jne * x.jen));
        fcs_fix_vel(&x, tn, te, &fn, &fe);
        UT_NEAR(hypot(fn, fe), 75.0, 1e-3);
        UT_NEAR(hypotf(tn, te), 75.0, 1e-3); /* along the great circle the speed is the true speed */
        fcs_fix_true(&x, fn, fe, &vn, &ve);
        UT_NEAR(vn, tn, 1e-4);
        UT_NEAR(ve, te, 1e-4);
    }
    /* at the centre: the identity */
    fcs_frame_fix(&f, ksfo, &x);
    UT_NEAR(x.jnn, 1.0, 0.0);
    UT_NEAR(x.jee, 1.0, 0.0);
    UT_NEAR(x.jne, 0.0, 0.0);
    UT_NEAR(x.jen, 0.0, 0.0);
    fcs_fix_true(&x, 3.0f, -4.0f, &vn, &ve);
    UT_NEAR(vn, 3.0, 0.0);
    UT_NEAR(ve, -4.0, 0.0);
    /* a matrix without an inverse: the vector unchanged */
    memset(&x, 0, sizeof(x));
    fcs_fix_true(&x, 3.0f, -4.0f, &vn, &ve);
    UT_NEAR(vn, 3.0, 0.0);
    UT_NEAR(ve, -4.0, 0.0);
}

/* @verifies LLR-FCS-GEO-012 HLR-FCS-251 */
static void t_geo_align(void)
{
    /* the route's frame at KLAX; the flight frame at KSFO written in its coordinates */
    hal_geo_t klax = ut_geo_deg(KLAX_LAT, KLAX_LON), ksfo = ut_geo_deg(KSFO_LAT, KSFO_LON);
    fcs_frame_t u, l;
    float un, ue, ln, le;
    int k;
    double worst = 0.0, worst_line = 0.0;
    fcs_frame_set(&u, klax);
    fcs_frame_align(&l, ksfo, &u);
    /* the centre has the coordinates of the route */
    fcs_frame_point(&u, ksfo, &un, &ue);
    fcs_frame_point(&l, ksfo, &ln, &le);
    UT_NEAR(ln, un, 0.0);
    UT_NEAR(le, ue, 0.0);
    UT_NEAR(hypot(un, ue), 543.1e3, 100.0);
    /* near the centre both frames give the same coordinates: within 4 m at 3 km (the route's
       frame is stretched by 0.12 % across the line from KLAX there, the flight frame is not) */
    for (k = 0; k < 36; k++) {
        double brg = (double)k * 10.0 * D2R_D, lat, lon;
        hal_geo_t p;
        ref_direct(KSFO_LAT, KSFO_LON, brg, 3000.0, &lat, &lon);
        p = ut_geo_deg(lat, lon);
        fcs_frame_point(&u, p, &un, &ue);
        fcs_frame_point(&l, p, &ln, &le);
        if (hypot(ln - un, le - ue) > worst) worst = hypot(ln - un, le - ue);
        /* and in the flight frame the 3 km are 3 km */
        fcs_frame_point(&l, ksfo, &un, &ue);
        UT_NEAR(hypot(ln - un, le - ue), 3000.0, 0.1);
    }
    printf("    flight frame at KSFO against the route's frame at KLAX, 3 km round KSFO: %.2f m apart at most\n", worst);
    UT_ASSERT(worst < 4.0);
    UT_ASSERT(worst > 0.5); /* the distortion the flight frame removes is really there */
    /* the great circle from KLAX is a straight line through the centre of the flight frame */
    fcs_frame_point(&l, klax, &un, &ue);
    fcs_frame_point(&l, ksfo, &ln, &le);
    for (k = 1; k < 20; k++) {
        double n, e, lat, lon, rn, re, cross;
        float pn, pe;
        ref_project(KLAX_LAT, KLAX_LON, KSFO_LAT, KSFO_LON, &rn, &re);
        ref_direct(KLAX_LAT, KLAX_LON, atan2(re, rn), hypot(rn, re) * (double)k / 20.0, &lat, &lon);
        fcs_frame_point(&l, ut_geo_deg(lat, lon), &pn, &pe);
        n = (double)pn - (double)un;
        e = (double)pe - (double)ue;
        cross = fabs(n * ((double)le - (double)ue) - e * ((double)ln - (double)un)) /
                hypot((double)ln - (double)un, (double)le - (double)ue);
        if (cross > worst_line) worst_line = cross;
    }
    printf("    points of the great circle KLAX to KSFO off the straight leg in the flight frame: %.2f m at most\n",
           worst_line);
    UT_ASSERT(worst_line < 1.0);
    /* a frame aligned with itself is the frame */
    fcs_frame_align(&l, klax, &u);
    UT_NEAR(l.rc, 1.0, 0.0);
    UT_NEAR(l.rs, 0.0, 0.0);
    UT_NEAR(l.on, 0.0, 0.0);
    UT_NEAR(l.oe, 0.0, 0.0);
}

/* ---- Votes ------------------------------------------------------------------------------------- */

/* @verifies LLR-FCS-GEO-018 HLR-FCS-250 HLR-FCS-253 */
static void t_geo_vote(void)
{
    hal_geo_t v[HAL_LANES];
    bool use[HAL_LANES] = { true, true, true };
    hal_geo_t out;
    uint8_t n = 9u;
    /* the middle latitude and the middle longitude, each on its own, across the date line */
    v[0] = ut_geo_deg(12.5, 179.99999);
    v[1] = ut_geo_deg(12.50002, -179.99999);
    v[2] = ut_geo_deg(12.50001, 179.999995);
    out = fcs_geo_vote(v, use, &n);
    UT_EQ(n, 3);
    UT_EQ(out.lat, v[2].lat);
    UT_EQ(out.lon, v[2].lon);
    /* two: the mean; one: itself; none: the zero position */
    use[2] = false;
    out = fcs_geo_vote(v, use, &n);
    UT_EQ(n, 2);
    UT_NEAR(fcs_geo_diff(out.lat, v[0].lat), fcs_geo_diff(v[1].lat, v[0].lat) / 2, 1);
    UT_NEAR(fcs_geo_diff(out.lon, v[0].lon), fcs_geo_diff(v[1].lon, v[0].lon) / 2, 1);
    use[0] = false;
    out = fcs_geo_vote(v, use, &n);
    UT_EQ(n, 1);
    UT_ASSERT(fcs_geo_same(out, v[1]));
    use[1] = false;
    out = fcs_geo_vote(v, use, NULL);
    UT_EQ(out.lat, 0);
    UT_EQ(out.lon, 0);
}

/* ---- Navigation at any distance ---------------------------------------------------------------- */

static fcs_lane_t g_lane;

/** Give the three lanes' messages a GNSS fix: positions (deg) and a true velocity. */
static void gnss_all(double lat, double lon, float vn, float ve, double off_m[HAL_LANES])
{
    uint8_t l;
    fcs_p0_t *p0 = &g_lane.p0;
    for (l = 0u; l < HAL_LANES; l++) {
        ccdl_sensor_msg_t *m = &p0->rx_sens[l];
        p0->sens_fresh[l] = true;
        m->valid = (uint16_t)(m->valid | (1u << SG_GNSS));
        m->gnss.pos = ut_geo_deg(lat + off_m[l] / 111132.0, lon);
        m->gnss.alt = 500.0f;
        m->gnss.vel_n = vn;
        m->gnss.vel_e = ve;
        m->gnss.vel_d = 0.0f;
    }
}

/* @verifies LLR-FCS-NAV-250 LLR-FCS-NAV-251 LLR-FCS-NAV-252 LLR-FCS-NAV-253 LLR-FCS-VOT-005
 *           LLR-FCS-VOT-006 LLR-FCS-VOT-250 LLR-FCS-NAV-103 LLR-FCS-NAV-104 HLR-FCS-250 HLR-FCS-253 */
static void t_geo_nav_anchor(void)
{
    fcs_p0_t *p0 = &g_lane.p0;
    fcs_navf_t *f = &p0->navf;
    double lat = KSFO_LAT - 2.0, lon = KSFO_LON + 1.5; /* somewhere along the route, 300 km from anywhere */
    double off[HAL_LANES] = { -1.5, 0.4, 2.0 };       /* the receivers differ by a few metres north */
    const double dt = (double)FCS_DT;
    const float vn = 60.0f, ve = -45.0f;              /* 75 m/s north-west */
    double worst = 0.0, worst_step = 0.0, max_off = 0.0;
    hal_geo_t first, prev;
    uint32_t moves = 0u;
    int k;
    memset(&g_lane, 0, sizeof(g_lane));
    gnss_all(lat, lon, vn, ve, off);
    fcs_vote_sensors(p0);
    /* the anchor takes the first valid receiver's position; the vote is in metres from it */
    UT_ASSERT(f->anchor_ok);
    UT_ASSERT(fcs_geo_same(f->anchor, p0->rx_sens[0].gnss.pos));
    UT_ASSERT(p0->v.ok[SG_GNSS]);
    UT_NEAR(p0->v.gnss_n, 1.9, 0.02); /* the middle receiver, 1.9 m north of the first */
    UT_NEAR(p0->v.gnss_e, 0.0, 0.01);
    UT_ASSERT(fcs_geo_same(p0->v.gnss.pos, p0->rx_sens[1].gnss.pos) ||
              abs(fcs_geo_diff(p0->v.gnss.pos.lat, p0->rx_sens[1].gnss.pos.lat)) <= 1);
    first = f->anchor;
    prev = first;
    /* 200 s at 75 m/s: 15 km, thirty anchor moves */
    for (k = 0; k < 32000; k++) {
        /* the receiver's fix is FNP_DELAY frames old, as the filter assumes */
        double t = (double)k * dt;
        double tg = t - (double)FNP_DELAY * dt;
        double la = lat + (double)vn * t / (ref_radius(lat) * D2R_D);
        double lo = lon + (double)ve * t / (ref_radius(lat) * D2R_D * cos(lat * D2R_D));
        double lag = lat + (double)vn * tg / (ref_radius(lat) * D2R_D);
        double log_ = lon + (double)ve * tg / (ref_radius(lat) * D2R_D * cos(lat * D2R_D));
        hal_geo_t before = f->anchor;
        gnss_all(lag, log_, vn, ve, off);
        fcs_vote_sensors(p0);
        fcs_proc_nav(&g_lane);
        if (!fcs_geo_same(before, f->anchor)) moves++;
        if (fabs(f->pn) > max_off) max_off = fabs(f->pn);
        if (fabs(f->pe) > max_off) max_off = fabs(f->pe);
        if (k > 2000) {
            /* the position against the middle receiver's truth, and its step from frame to frame */
            double rn, re, sn, se;
            float dn, de;
            ref_project(la + off[1] / 111132.0, lo, ut_deg(p0->nav.pos.lat), ut_deg(p0->nav.pos.lon), &rn, &re);
            if (hypot(rn, re) > worst) worst = hypot(rn, re);
            ref_project(ut_deg(prev.lat), ut_deg(prev.lon), ut_deg(p0->nav.pos.lat), ut_deg(p0->nav.pos.lon), &sn, &se);
            if (fabs(hypot(sn, se) - 75.0 * dt) > worst_step) worst_step = fabs(hypot(sn, se) - 75.0 * dt);
            /* the distance to a position 30 m ahead, with the part finer than a code */
            fcs_nav_delta(p0, fcs_geo_offset(p0->nav.pos, 30.0f, 0.0f), &dn, &de);
            UT_NEAR(dn, 30.0, 0.02);
            UT_NEAR(de, 0.0, 0.02);
        }
        prev = p0->nav.pos;
    }
    printf("    navigation 300 km out at 75 m/s over 15 km: anchor moved %u times, estimate at most %.0f m from it, "
           "position error %.3f m, step error %.4f m\n", (unsigned)moves, max_off, worst, worst_step);
    UT_ASSERT(p0->nav.vel_ok);
    UT_ASSERT(moves >= 20u);
    UT_ASSERT(max_off <= (double)FNP_ANCHOR_D + 1.0);
    UT_ASSERT(worst < 0.20);       /* the filter's own steady error: nothing from the anchor */
    UT_ASSERT(worst_step < 0.02);  /* no jump when the anchor moves: steps of 0.47 m to a code */
    UT_ASSERT(!fcs_geo_same(first, f->anchor));
    UT_NEAR(p0->nav.vn, vn, 0.05);
    UT_NEAR(p0->nav.ve, ve, 0.05);
}

/* @verifies LLR-FCS-VOT-251 LLR-FCS-VOT-011 HLR-FCS-253 */
static void t_geo_vote_waypoint(void)
{
    fcs_p0_t *p0 = &g_lane.p0;
    hal_geo_t wp = ut_geo_deg(KSFO_LAT, KSFO_LON);
    uint8_t l;
    int k;
    memset(&g_lane, 0, sizeof(g_lane));
    for (l = 0u; l < HAL_LANES; l++) {
        p0->sens_fresh[l] = true;
        p0->rx_sens[l].wp = wp;
    }
    p0->rx_sens[0].wp.lat += 3; /* a few codes apart: the middle one */
    p0->rx_sens[2].wp.lat -= 2;
    fcs_vote_sensors(p0);
    UT_ASSERT(fcs_geo_same(p0->v.wp, wp));
    UT_EQ(p0->in_failed[IN_SEL_WPN], 0);
    /* lane C's selection 20 m north of the others: voted out after the persistence, by its input */
    p0->rx_sens[2].wp = fcs_geo_offset(wp, 20.0f, 0.0f);
    for (k = 0; k < 40; k++) fcs_vote_sensors(p0);
    UT_EQ(p0->in_failed[IN_SEL_WPN], 1u << 2);
    UT_EQ(p0->in_failed[IN_SEL_WPE], 0);
    UT_ASSERT(abs(fcs_geo_diff(p0->v.wp.lat, wp.lat)) <= 2);
    /* a waypoint the other side of the date line from lane A's */
    memset(&g_lane, 0, sizeof(g_lane));
    for (l = 0u; l < HAL_LANES; l++) {
        p0->sens_fresh[l] = true;
        p0->rx_sens[l].wp = ut_geo_deg(-17.5, -179.99999);
    }
    p0->rx_sens[0].wp = ut_geo_deg(-17.5, 179.99999);
    fcs_vote_sensors(p0);
    UT_ASSERT(fcs_geo_same(p0->v.wp, ut_geo_deg(-17.5, -179.99999)));
}

/* ---- The simulator far from its origin --------------------------------------------------------- */

static world_t W;

/* The simulator's flat world is the azimuthal-equidistant plane about its origin. 543 km out
   (KSFO from an origin at KLAX) its north axis is 2.3 deg from true north: the receivers must
   give WGS-84 positions and true velocities, the AHRS and the magnetometers a true heading, and
   the image generator the geodetic position.
 * @verifies HLR-FCS-250 LLR-HAL-BUS-147 LLR-FCS-NAV-113 */
static void t_geo_simulator_far(void)
{
    const fcs_p0_t *p0 = &W.lane[0].fcs.p0;
    fcs_frame_t u;
    fcs_fix_t x;
    wmm_field_t fa, fb;
    char cmd[160];
    double n, e, lat, lon, conv, year, tn, te;
    hal_geo_t truth;
    int k;
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "geo origin 33.942501 -118.407997 38 KLAX"));
    UT_ASSERT(sim_command(&W, "noise off"));
    world_geo_local(&W, KSFO_LAT, KSFO_LON, &n, &e);
    UT_NEAR(hypot(n, e), 543108.0, 50.0);
    (void)snprintf(cmd, sizeof(cmd), "start air n=%.3f e=%.3f height=300 speed=50 hdg=320", n, e);
    UT_ASSERT(sim_command(&W, cmd));
    for (k = 0; k < 2 * 1600; k++) world_step(&W);
    /* the grid convergence at the aircraft against the flight software's own geodesy: true north
       at KSFO in the frame of KLAX */
    fcs_frame_set(&u, ut_geo_deg(33.942501, -118.407997));
    fcs_frame_fix(&u, ut_geo_deg(KSFO_LAT, KSFO_LON), &x);
    conv = -atan2((double)x.jen, (double)x.jnn);
    printf("    simulator at KSFO from an origin at KLAX: north axis %.3f deg from true north (flight software: %.3f)\n",
           W.geo_conv / D2R_D, conv / D2R_D);
    UT_NEAR(W.geo_conv, conv, 2e-4);
    UT_NEAR(fabs(W.geo_conv) / D2R_D, 2.3, 0.1);
    /* the receiver: the aircraft's WGS-84 position to a code, its velocity along true north and east */
    world_geo_deg(&W, W.heli.pos[0], W.heli.pos[1], &lat, &lon);
    truth = ut_geo_deg(lat, lon);
    UT_ASSERT(W.lane[0].io.gnss_ok);
    /* a fix is up to 0.1 s old: 5 m at 50 m/s */
    {
        float dn, de;
        fcs_geo_delta(W.lane[0].io.gnss.pos, truth, &dn, &de);
        UT_ASSERT(hypotf(dn, de) < 12.0f);
    }
    tn = W.heli.vel_ned[0] * cos(W.geo_conv) - W.heli.vel_ned[1] * sin(W.geo_conv);
    te = W.heli.vel_ned[0] * sin(W.geo_conv) + W.heli.vel_ned[1] * cos(W.geo_conv);
    UT_NEAR(W.lane[0].io.gnss.vel_n, tn, 0.5);
    UT_NEAR(W.lane[0].io.gnss.vel_e, te, 0.5);
    UT_ASSERT(fabs(tn - W.heli.vel_ned[0]) > 1.0); /* 2.3 deg of 50 m/s is 2 m/s: not the simulator's axes */
    /* the AHRS heading is true: the simulator's heading plus the convergence */
    UT_NEAR(remainder((double)W.lane[0].io.ahrs.psi - (W.heli.psi + W.geo_conv), 2.0 * PI_D), 0.0, 1e-3);
    /* the navigation solution of the lane: at the aircraft, true velocity, true heading from the
       AHRS and from the magnetometers with the magnetic variation of the place */
    UT_ASSERT(p0->nav.vel_ok && p0->nav.mag_ok);
    {
        float dn, de;
        fcs_geo_delta(p0->nav.pos, truth, &dn, &de);
        UT_ASSERT(hypotf(dn, de) < 3.0f);
    }
    UT_NEAR(p0->nav.vn, tn, 0.5);
    UT_NEAR(p0->nav.ve, te, 0.5);
    UT_NEAR(remainder((double)p0->nav.mag_hdg - (double)p0->nav.psi, 2.0 * PI_D), 0.0, 0.02);
    /* the variation is that of where the aircraft is, not of the origin */
    year = wmm_year_of(time(NULL));
    wmm_field(33.942501, -118.407997, 38.0, year, &fa);
    wmm_field(lat, lon, 38.0, year, &fb);
    printf("    magnetic variation: %.2f deg E at KLAX, %.2f deg E at KSFO; the receiver gives %.2f\n",
           fa.decl / D2R_D, fb.decl / D2R_D, (double)W.lane[0].io.gnss.mag_var / D2R_D);
    UT_ASSERT(fabs(fb.decl - fa.decl) > 0.5 * D2R_D);
    UT_NEAR(W.lane[0].io.gnss.mag_var, fb.decl, 1e-3);
    /* the image generator is sent this latitude and longitude (sim/ig_geo.c): KSFO to a millimetre */
    {
        ig_geo_origin_t o = ut_origin_at(33.942501, -118.407997);
        double la, lo, bn, be;
        ig_geo_to_geo(&o, n, e, &la, &lo);
        UT_NEAR(la, KSFO_LAT, 2e-8);
        UT_NEAR(lo, KSFO_LON, 2e-8);
        ig_geo_to_local(&o, la, lo, &bn, &be);
        UT_NEAR(bn, n, 1e-3);
        UT_NEAR(be, e, 1e-3);
        /* and the same plane as the reference of these tests */
        ref_project(33.942501, -118.407997, KSFO_LAT, KSFO_LON, &bn, &be);
        UT_NEAR(bn, n, 1e-3);
        UT_NEAR(be, e, 1e-3);
    }
}

void suite_geo(void)
{
    static const ut_case_t cases[] = {
        { "position codes: differences, rounding, validity, radius", t_geo_codes },
        { "frame points against the double-precision reference", t_geo_frame_accuracy },
        { "positions of frame points and back", t_geo_frame_inverse },
        { "velocity in a frame 543 km from its centre", t_geo_velocity },
        { "flight frame in the coordinates of the route; great circle a straight leg", t_geo_align },
        { "vote of a position", t_geo_vote },
        { "navigation far from the start: anchor follows, no jumps", t_geo_nav_anchor },
        { "vote of the selected waypoint", t_geo_vote_waypoint },
        { "simulator 543 km from its origin: receivers, headings, variation, image generator", t_geo_simulator_far },
    };
    (void)ut_run("Geodesy and long-range navigation", cases, UT_COUNT(cases));
}
