/* GENERATED from params/sim_wmm.ini by tools/gen_params.py - do not edit. */
/**
 * @file wmm_params.h
 * @brief The World Magnetic Model WMM2025 (sim/wmm.c): the Earth's main field for the simulated
 *        magnetometer and the GNSS receiver's magnetic variation.
 *
 * Gauss coefficients of WMM2025 (NOAA NCEI and the British Geological Survey, December
 * 2024, valid 2025.0 to 2030.0, public domain), and the constants of the model's reference
 * sphere and of the WGS 84 ellipsoid it uses (NOAA technical report "The US/UK World Magnetic
 * Model for 2025-2030", section 1.2). The coefficients are in nT and nT per year, in the order
 * of WMM.COF: degree n = 1..12 and, for each n, order m = 0..n.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_wmm.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_WMM_PARAMS_H
#define SIM_WMM_PARAMS_H

#include "phys_params.h"
#include "azos/azos_types.h"

/* ---- Model ----------------------------------------------------------------------------------- */

/**
 * Epoch of the coefficients (decimal year), year.
 *
 * Valid range 2025.0 .. 2025.0 year. Source: standard: World Magnetic Model WMM2025, NOAA NCEI and
 * BGS, coefficient file WMM.COF (WMM-2025, 11/13/2024, released December 2024), public domain.
 */
#define WMM_EPOCH 2025.0

/**
 * Years after the epoch for which the model is valid (2025.0 to 2030.0), year.
 *
 * Valid range 5.0 .. 5.0 year. Source: standard: World Magnetic Model WMM2025, NOAA NCEI and BGS,
 * coefficient file WMM.COF (WMM-2025, 11/13/2024, released December 2024), public domain.
 */
#define WMM_VALID_YEARS 5.0

/**
 * Highest degree of the expansion, count.
 *
 * Valid range 12 .. 12 count. Source: standard: World Magnetic Model WMM2025, NOAA NCEI and BGS,
 * coefficient file WMM.COF (WMM-2025, 11/13/2024, released December 2024), public domain.
 */
#define WMM_N_MAX 12

/**
 * Number of (n, m) terms, n = 1..WMM_N_MAX, m = 0..n, count.
 *
 * Valid range 90 .. 90 count. Source: definition.
 */
#define WMM_N_TERMS (WMM_N_MAX * (WMM_N_MAX + 3) / 2)

/**
 * Geomagnetic reference radius, m.
 *
 * Valid range 6371200.0 .. 6371200.0 m. Source: standard: WMM2025 technical report, section 1.2 (a
 * = 6371.2 km).
 */
#define WMM_RE_M 6371200.0

/**
 * WGS 84 semi-major axis, m.
 *
 * Valid range 6378137.0 .. 6378137.0 m. Source: standard: NIMA TR8350.2, WGS 84 semi-major axis
 * 6378137 m.
 */
#define WMM_WGS84_A_M 6378137.0

/**
 * WGS 84 inverse flattening.
 *
 * Valid range 298.257223563 .. 298.257223563. Source: standard: NIMA TR8350.2, WGS 84 flattening 1
 * / 298.257223563.
 */
#define WMM_WGS84_INV_F 298.257223563

/**
 * The 2 of the Legendre recursions (2n - 1) and of the Schmidt normalisation sqrt(2 (n - m)! / (n +
 * m)!).
 *
 * Valid range 2.0 .. 2.0. Source: definition.
 */
#define WMM_LEGENDRE_K 2.0

/**
 * Seconds of a decimal year (Julian year of 365.25 days), to turn a date into a decimal year, s.
 *
 * Valid range 31557600.0 .. 31557600.0 s. Source: definition: Julian year, 365.25 d of 86 400 s.
 */
#define WMM_S_PER_YEAR 31557600.0

/**
 * Smallest cosine of the geocentric latitude the east component is divided by.
 *
 * Keeps the synthesis finite exactly at a pole, where the east component is undefined (the NOAA
 * reference code switches to a special summation there); the simulator never flies within metres of
 * a pole. Valid range 0 .. 1.0e-3. Source: design: sim/wmm.c.
 */
#define WMM_COS_LAT_MIN 1.0e-10

/**
 * Decimal year of the host clock's zero (1 January 1970 UTC), year.
 *
 * Valid range 1970.0 .. 1970.0 year. Source: definition: POSIX time.
 */
#define WMM_UNIX_EPOCH_YEAR 1970.0

/* ---- Gauss coefficients ---------------------------------------------------------------------- */

/**
 * Main-field coefficient g(n, m) at the epoch, nT.
 *
 * Source: standard: World Magnetic Model WMM2025, NOAA NCEI and BGS, coefficient file WMM.COF
 * (WMM-2025, 11/13/2024, released December 2024), public domain.
 */
#define WMM_G { -29351.8, -1410.8, -2556.6, 2951.1, 1649.3, 1361.0, -2404.1, 1243.8, 453.6, \
                895.0, 799.5, 55.7, -281.1, 12.1, -233.2, 368.9, 187.2, -138.7, -142.0, 20.9, \
                64.4, 63.8, 76.9, -115.7, -40.9, 14.9, -60.7, 79.5, -77.0, -8.8, 59.3, 15.8, 2.5, \
                -11.1, 14.2, 23.2, 10.8, -17.5, 2.0, -21.7, 16.9, 15.0, -16.8, 0.9, 4.6, 7.8, \
                3.0, -0.2, -2.5, -13.1, 2.4, 8.6, -8.7, -12.9, -1.3, -6.4, 0.2, 2.0, -1.0, -0.6, \
                -0.9, 1.5, 0.9, -2.7, -3.9, 2.9, -1.5, -2.5, 2.4, -0.6, -0.1, -0.6, -0.1, 1.1, \
                -1.0, -0.2, 2.6, -2.0, -0.2, 0.3, 1.2, -1.3, 0.6, 0.6, 0.5, -0.1, -0.4, -0.2, \
                -1.3, -0.7 }

/**
 * Main-field coefficient h(n, m) at the epoch (0 for m = 0), nT.
 *
 * Source: standard: World Magnetic Model WMM2025, NOAA NCEI and BGS, coefficient file WMM.COF
 * (WMM-2025, 11/13/2024, released December 2024), public domain.
 */
#define WMM_H { 0.0, 4545.4, 0.0, -3133.6, -815.1, 0.0, -56.6, 237.5, -549.5, 0.0, 278.6, -133.9, \
                212.0, -375.6, 0.0, 45.4, 220.2, -122.9, 43.0, 106.1, 0.0, -18.4, 16.8, 48.8, \
                -59.8, 10.9, 72.7, 0.0, -48.9, -14.4, -1.0, 23.4, -7.4, -25.1, -2.3, 0.0, 7.1, \
                -12.6, 11.4, -9.7, 12.7, 0.7, -5.2, 3.9, 0.0, -24.8, 12.2, 8.3, -3.3, -5.2, 7.2, \
                -0.6, 0.8, 10.0, 0.0, 3.3, 0.0, 2.4, 5.3, -9.1, 0.4, -4.2, -3.8, 0.9, -9.1, 0.0, \
                0.0, 2.9, -0.6, 0.2, 0.5, -0.3, -1.2, -1.7, -2.9, -1.8, -2.3, 0.0, -1.3, 0.7, \
                1.0, -1.4, -0.0, 0.6, -0.1, 0.8, 0.1, -1.0, 0.1, 0.2 }

/**
 * Secular variation of g(n, m), nT/year.
 *
 * Source: standard: World Magnetic Model WMM2025, NOAA NCEI and BGS, coefficient file WMM.COF
 * (WMM-2025, 11/13/2024, released December 2024), public domain.
 */
#define WMM_GDOT { 12.0, 9.7, -11.6, -5.2, -8.0, -1.3, -4.2, 0.4, -15.6, -1.6, -2.4, -6.0, 5.6, \
                   -7.0, 0.6, 1.4, 0.0, 0.6, 2.2, 0.9, -0.2, -0.4, 0.9, 1.2, -0.9, 0.3, 0.9, \
                   -0.0, -0.1, -0.1, 0.5, -0.1, -0.8, -0.8, 0.8, -0.1, 0.2, 0.0, 0.5, -0.1, 0.3, \
                   0.2, -0.0, 0.2, -0.0, -0.1, 0.1, 0.3, -0.3, 0.0, 0.3, -0.1, 0.1, -0.1, 0.1, \
                   0.0, 0.1, 0.1, -0.0, -0.3, 0.0, -0.1, -0.1, -0.0, -0.0, 0.0, -0.0, 0.0, 0.0, \
                   0.0, -0.1, 0.0, -0.0, -0.1, -0.1, -0.1, -0.1, 0.0, 0.0, -0.0, -0.0, -0.0, \
                   -0.0, 0.1, -0.0, 0.0, 0.0, -0.1, -0.0, -0.1 }

/**
 * Secular variation of h(n, m) (0 for m = 0), nT/year.
 *
 * Source: standard: World Magnetic Model WMM2025, NOAA NCEI and BGS, coefficient file WMM.COF
 * (WMM-2025, 11/13/2024, released December 2024), public domain.
 */
#define WMM_HDOT { 0.0, -21.5, 0.0, -27.7, -12.1, 0.0, 4.0, -0.3, -4.1, 0.0, -1.1, 4.1, 1.6, \
                   -4.4, 0.0, -0.5, 2.2, 0.4, 1.7, 1.9, 0.0, 0.3, -1.6, -0.4, 0.9, 0.7, 0.9, 0.0, \
                   0.6, 0.5, -0.8, 0.0, -1.0, 0.6, -0.2, 0.0, -0.2, 0.5, -0.4, 0.4, -0.5, -0.6, \
                   0.3, 0.2, 0.0, -0.3, 0.3, -0.3, 0.3, 0.2, -0.1, -0.2, 0.4, 0.1, 0.0, 0.0, \
                   -0.0, -0.2, 0.1, -0.1, 0.1, 0.0, -0.1, 0.2, -0.0, 0.0, -0.0, 0.1, -0.0, 0.1, \
                   -0.0, -0.0, 0.1, -0.0, 0.0, 0.0, 0.0, 0.0, -0.0, 0.0, -0.1, 0.1, -0.0, -0.0, \
                   -0.0, 0.0, -0.0, -0.0, 0.0, -0.1 }

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((WMM_N_MAX) >= 12) && ((WMM_N_MAX) <= 12), prm_WMM_N_MAX);
AZOS_STATIC_ASSERT(((WMM_N_TERMS) >= 90) && ((WMM_N_TERMS) <= 90), prm_WMM_N_TERMS);

#endif /* SIM_WMM_PARAMS_H */
