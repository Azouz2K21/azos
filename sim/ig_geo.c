/**
 * @file ig_geo.c
 * @brief Flat-world to geodetic conversion, a port of groundstation/js/geo.js (toGeo, toLocal,
 *        gaussianRadius) for the image generator link. See ig_geo.h.
 *
 * Test equipment: not airborne software.
 */
#include "ig_geo.h"

#include <math.h>

#include "ig_params.h"

static double clamp_unit(double v)
{
    return (v < -1.0) ? -1.0 : ((v > 1.0) ? 1.0 : v);
}

double ig_geo_gaussian_radius(double lat_deg)
{
    double e2 = IG_WGS84_E2;
    double s = sin(lat_deg * IG_RAD_PER_DEG);
    double w = 1.0 - e2 * s * s;
    double m = (IG_WGS84_A_M * (1.0 - e2)) / (w * sqrt(w)); /* meridian */
    double n = IG_WGS84_A_M / sqrt(w);                      /* prime vertical */
    return sqrt(m * n);
}

void ig_geo_set_origin(ig_geo_origin_t *o, double lat_deg, double lon_deg, double elev_m)
{
    o->lat = lat_deg;
    o->lon = lon_deg;
    o->elev = elev_m;
    o->radius = ig_geo_gaussian_radius(lat_deg);
}

void ig_geo_to_geo(const ig_geo_origin_t *o, double n, double e, double *lat_deg, double *lon_deg)
{
    double d = hypot(n, e);
    double brg, ang, p1, p2, l2;
    if (d < IG_GEO_TINY_DIST_M) {
        *lat_deg = o->lat;
        *lon_deg = o->lon;
        return;
    }
    brg = atan2(e, n);
    ang = d / o->radius;
    p1 = o->lat * IG_RAD_PER_DEG;
    p2 = asin(sin(p1) * cos(ang) + cos(p1) * sin(ang) * cos(brg));
    l2 = o->lon * IG_RAD_PER_DEG + atan2(sin(brg) * sin(ang) * cos(p1), cos(ang) - sin(p1) * sin(p2));
    *lat_deg = p2 * IG_DEG_PER_RAD;
    *lon_deg = fmod(l2 * IG_DEG_PER_RAD + IG_LON_WRAP_OFFSET_DEG, IG_FULL_CIRCLE_DEG) - IG_HALF_CIRCLE_DEG;
}

void ig_geo_to_local(const ig_geo_origin_t *o, double lat_deg, double lon_deg, double *n, double *e)
{
    double p1 = o->lat * IG_RAD_PER_DEG;
    double p2 = lat_deg * IG_RAD_PER_DEG;
    double dl = (lon_deg - o->lon) * IG_RAD_PER_DEG;
    double c = sin(p1) * sin(p2) + cos(p1) * cos(p2) * cos(dl);
    double ang = acos(clamp_unit(c));
    double brg, d;
    if (ang < IG_GEO_TINY_ANGLE_RAD) {
        *n = 0.0;
        *e = 0.0;
        return;
    }
    brg = atan2(sin(dl) * cos(p2), cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl));
    d = ang * o->radius;
    *n = d * cos(brg);
    *e = d * sin(brg);
}

double ig_geo_grid_convergence(const ig_geo_origin_t *o, double n, double e)
{
    double lat1, lon1, lat2, lon2, p1, p2, dl, brg;
    ig_geo_to_geo(o, n, e, &lat1, &lon1);
    ig_geo_to_geo(o, n + IG_GEO_CONVERGENCE_STEP_M, e, &lat2, &lon2);
    p1 = lat1 * IG_RAD_PER_DEG;
    p2 = lat2 * IG_RAD_PER_DEG;
    dl = remainder(lon2 - lon1, IG_FULL_CIRCLE_DEG) * IG_RAD_PER_DEG;
    brg = atan2(sin(dl) * cos(p2), cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl)) * IG_DEG_PER_RAD;
    return brg;
}
