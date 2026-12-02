/**
 * @file geo_ut.h
 * @brief Test helpers: WGS-84 positions for unit tests that think in metres north and east of a
 *        reference point. The conversions are those of the simulator (sim/ig_geo.c, double
 *        precision), independent of the flight software's single-precision geodesy (fcs_geo.c).
 */
#ifndef GEO_UT_H
#define GEO_UT_H

#include <math.h>
#include <stdint.h>

#include "hal.h"
#include "ig_geo.h"

/** Reference point of the unit tests' routes: Portland International (KPDX), 45.59 N. */
#define UT_REF_LAT 45.5887
#define UT_REF_LON (-122.5975)

/** Position code of an angle in degrees. */
static inline int32_t ut_code(double deg)
{
    return (int32_t)(uint32_t)(int64_t)llround(deg / 180.0 * 2147483648.0);
}

/** Degrees of a position code. */
static inline double ut_deg(int32_t code)
{
    return (double)code / 2147483648.0 * 180.0;
}

/** A position from latitude and longitude in degrees. */
static inline hal_geo_t ut_geo_deg(double lat, double lon)
{
    hal_geo_t p;
    p.lat = ut_code(lat);
    p.lon = ut_code(lon);
    return p;
}

/** The frame of a reference point (the simulator's azimuthal-equidistant frame). */
static inline ig_geo_origin_t ut_origin_at(double lat, double lon)
{
    ig_geo_origin_t o;
    ig_geo_set_origin(&o, lat, lon, 0.0);
    return o;
}

/** The position north and east (m) of a reference point. */
static inline hal_geo_t ut_geo_at(double lat0, double lon0, double n, double e)
{
    ig_geo_origin_t o = ut_origin_at(lat0, lon0);
    double lat, lon;
    ig_geo_to_geo(&o, n, e, &lat, &lon);
    return ut_geo_deg(lat, lon);
}

/** The position north and east (m) of the unit tests' reference point. */
static inline hal_geo_t ut_geo(double n, double e)
{
    return ut_geo_at(UT_REF_LAT, UT_REF_LON, n, e);
}

/** The unit tests' reference point. */
static inline hal_geo_t ut_ref(void)
{
    return ut_geo_deg(UT_REF_LAT, UT_REF_LON);
}

/** North and east (m) of the unit tests' reference point of a position. */
static inline void ut_local(hal_geo_t p, double *n, double *e)
{
    ig_geo_origin_t o = ut_origin_at(UT_REF_LAT, UT_REF_LON);
    ig_geo_to_local(&o, ut_deg(p.lat), ut_deg(p.lon), n, e);
}

/** A velocity given in the axes of the reference frame at (n, e), along true north and east. */
static inline void ut_true_vel(double n, double e, double vn, double ve, float *tn, float *te)
{
    ig_geo_origin_t o = ut_origin_at(UT_REF_LAT, UT_REF_LON);
    double g = ig_geo_grid_convergence(&o, n, e) * 3.14159265358979323846 / 180.0;
    *tn = (float)(vn * cos(g) - ve * sin(g));
    *te = (float)(vn * sin(g) + ve * cos(g));
}

/** A waypoint of an uploaded route: north and east of the reference point (m), altitude above
    mean sea level (m), leg speed (m/s), type; no minimum safe altitude declared. */
static inline void ut_wpt(hal_wpt_t *w, double n, double e, double alt_msl, double spd, uint8_t type)
{
    w->pos = ut_geo(n, e);
    w->alt_cm = (int32_t)lround(alt_msl * 100.0);
    w->msa_cm = HAL_ROUTE_MSA_NONE;
    w->spd_cms = (uint16_t)lround(spd * 100.0);
    w->type = type;
    w->pad = 0u;
}

#endif /* GEO_UT_H */
