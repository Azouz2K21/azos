/**
 * @file wmm.h
 * @brief World Magnetic Model WMM2025: the Earth's main field at a place and date, for the
 *        simulated magnetometer and the GNSS receiver's magnetic variation. Test equipment, not
 *        airborne software.
 *
 * The model and its coefficients are those of NOAA NCEI and the British Geological Survey
 * (WMM2025, public domain), in params/sim_wmm.ini. The synthesis follows the WMM2025 technical
 * report: geodetic to geocentric coordinates, Schmidt semi-normalised associated Legendre
 * functions to degree 12, the field in geocentric spherical components rotated back to the
 * geodetic north, east and down. tests/unit/test_wmm.c checks it against NOAA's test values.
 */
#ifndef SIM_WMM_H
#define SIM_WMM_H

#include <time.h>

/** The field at one place and date. */
typedef struct {
    double x, y, z; /**< North, east and down components, nT. */
    double h, f;    /**< Horizontal intensity and total intensity, nT. */
    double decl;    /**< Declination (magnetic variation), rad, east positive. */
    double incl;    /**< Inclination, rad, down positive. */
} wmm_field_t;

/** Field at geodetic latitude and longitude (deg, WGS 84), height above the ellipsoid (m) and
    decimal year. The year is used as given; wmm_year_of clamps a date to the model's validity. */
void wmm_field(double lat_deg, double lon_deg, double height_m, double year, wmm_field_t *out);

/** Decimal year of a host time (seconds since 1 January 1970 UTC), within the model's validity
    WMM_EPOCH .. WMM_EPOCH + WMM_VALID_YEARS. */
double wmm_year_of(time_t t);

#endif /* SIM_WMM_H */
