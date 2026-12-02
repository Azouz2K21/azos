/* GENERATED from params/fcs_geo.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_geo_params.h
 * @brief Constants of the geodesy of the flight software (fcs_geo.c): WGS-84 positions as position
 *        codes, local frames and their limits.
 *
 * A position is a pair of 32-bit position codes, latitude and longitude, of pi / 2^31 rad
 * each (the code of the GNSS labels 110/120 and 111/121, docs/icd/avionics-buses.md section 2):
 * 9.3 mm of latitude a code, and of longitude at the equator. Differences of codes are exact
 * integers; metres are computed from differences only, in single precision. The Earth model
 * is the sphere of the WGS-84 Gaussian radius of curvature at the centre of each frame, as in
 * the simulator and the ground station (sim/ig_geo.c, groundstation/js/geo.js). Error budget:
 * docs/design/long-range-navigation.md.
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/fcs_geo.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-GEO-001 fcs_geo_params.h shall define each parameter of params/fcs_geo.ini with
 *      the value and type written there, and the compilation shall stop when an integer parameter
 *      is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_GEO_PARAMS_H
#define FCS_GEO_PARAMS_H

#include "azos/azos_types.h"

/* ---- WGS-84 and position codes --------------------------------------------------------------- */

/**
 * Angle of one position code (pi / 2^31), rad.
 *
 * The code of the GNSS position labels (BP_POS_LSB_RAD): a 32-bit two's-complement code covers
 * +-180 deg, so longitude differences wrap by themselves. Valid range 1.4629e-9 .. 1.4630e-9 rad.
 * Source: icd: docs/icd/avionics-buses.md section 2 (GNSS position code).
 */
#define GEO_CODE_RAD 1.46291808e-9f

/**
 * WGS-84 semi-minor axis b = a sqrt(1 - e^2), m.
 *
 * The Gaussian radius of curvature sqrt(M N) at latitude phi is b / (1 - e^2 sin^2 phi). Valid
 * range 6356752.0 .. 6356753.0 m. Source: standard: NIMA TR8350.2 (WGS 84), a = 6378137 m, 1/f =
 * 298.257223563.
 */
#define GEO_WGS84_B 6356752.3f

/**
 * WGS-84 first eccentricity squared.
 *
 * Valid range 0.00669 .. 0.0067. Source: standard: NIMA TR8350.2 (WGS 84), e^2 = f (2 - f).
 */
#define GEO_WGS84_E2 0.00669437999f

/**
 * Largest latitude of a position used, north or south (89 deg), codes.
 *
 * Nearer the poles the east scale 1 / cos(latitude) of a longitude code grows without bound; the
 * simulator's origins stop at 89 deg too (GEO_MAX_LAT_DEG). Valid range 0 .. 1073741824 codes.
 * Source: design: long-range-navigation.md section 2.
 */
#define GEO_LAT_MAX 1061826702

/**
 * Smallest cosine of the latitude in the metres of a longitude code (fcs_geo_scale).
 *
 * cos(89 deg), the cosine at GEO_LAT_MAX: the scale is never 0, so a division by it is always
 * defined. Valid range 0.017 .. 0.018. Source: definition: cos(89 deg).
 */
#define GEO_COS_MIN 0.0174524f

/**
 * Latitude code of the north pole (90 deg, 2^30 codes), codes.
 *
 * Valid range 1073741824 .. 1073741824 codes. Source: definition: a quarter turn of position codes.
 */
#define GEO_LAT_POLE 1073741824

/**
 * Largest code difference converted from single precision to a 32-bit integer, codes.
 *
 * The largest single-precision value below 2^31: the conversion of a larger value is undefined.
 * Valid range 2147483000.0 .. 2147483647.0 codes. Source: definition: IEEE 754 binary32, 2^31 -
 * 128.
 */
#define GEO_CODE_LIMIT 2147483520.0f

/* ---- Local frames ---------------------------------------------------------------------------- */

/**
 * Newton steps of the latitude of a frame point (fcs_frame_geo), count.
 *
 * Quadratic convergence from the first-order start: below one code in 3 steps for points up to 5000
 * km from the centre (test geo: inverse); one more for margin. Valid range 1 .. 16 count. Source:
 * analysis: tests/unit/test_geo.c (round trip to 5000 km).
 */
#define GEO_INV_ITER 4u

/**
 * Sine of an angular distance below which two positions are taken as the same point.
 *
 * One code apart gives 1.5e-9; only a zero difference (and an underflow) is below. Valid range
 * 1.0e-36 .. 1.0e-20. Source: definition.
 */
#define GEO_TINY 1.0e-30f

/**
 * Largest distance of a point from the centre of a frame, m.
 *
 * Single-precision metres resolve 0.25 m up to 4194 km (2^22 m) and the arithmetic of a frame point
 * is good to 3e-7 of the distance (1.2 m there); beyond, the data types set the accuracy. The route
 * check refuses waypoints farther from the route reference point and legs longer than this. Valid
 * range 1.0e3 .. 8.0e6 m. Source: analysis: long-range-navigation.md section 4 (error budget).
 */
#define GEO_FRAME_MAX 4.0e6f

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((GEO_LAT_MAX) >= 0) && ((GEO_LAT_MAX) <= 1073741824), prm_GEO_LAT_MAX);
AZOS_STATIC_ASSERT(((GEO_LAT_POLE) >= 1073741824) && ((GEO_LAT_POLE) <= 1073741824), prm_GEO_LAT_POLE);
AZOS_STATIC_ASSERT(((GEO_INV_ITER) >= 1u) && ((GEO_INV_ITER) <= 16u), prm_GEO_INV_ITER);

#endif /* FCS_GEO_PARAMS_H */
