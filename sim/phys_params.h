/* GENERATED from params/sim_phys.ini by tools/gen_params.py - do not edit. */
/**
 * @file phys_params.h
 * @brief Mathematical and physical constants, unit conversions and random-number generator
 *        constants shared by the simulator models (sim/heli.c, sim/world.c, sim/sensors.c,
 *        sim/drivetrain.c, sim/noise.c).
 *
 * Physical constants quote their standard: the International Standard Atmosphere (ISA) of
 * ICAO Doc 7488/3 (Manual of the ICAO Standard Atmosphere), the SI Brochure (BIPM, 9th edition,
 * 2019) and ISO 80000-3. The model data of each module stay in its own file (sim_heli.ini,
 * sim_world.ini, ...).
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_phys.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_PHYS_PARAMS_H
#define SIM_PHYS_PARAMS_H

#include "azos/azos_types.h"

/* ---- Mathematical constants ------------------------------------------------------------------ */

/**
 * pi.
 *
 * 21 significant digits, more than a double holds, so the literal rounds to the nearest double.
 * Valid range 3.14159 .. 3.1416. Source: definition. Status: imported.
 */
#define PHYS_PI 3.14159265358979323846

/**
 * One revolution, rad.
 *
 * Valid range 6.2831 .. 6.2832 rad. Source: definition. Status: imported.
 */
#define PHYS_TWO_PI (2.0 * PHYS_PI)

/**
 * Degrees to radians, rad/deg.
 *
 * Valid range 0.0174 .. 0.0175 rad/deg. Source: definition. Status: imported.
 */
#define PHYS_D2R (PHYS_PI / 180.0)

/**
 * Radians to degrees, deg/rad.
 *
 * Valid range 57.29 .. 57.30 deg/rad. Source: definition. Status: imported.
 */
#define PHYS_R2D (180.0 / PHYS_PI)

/**
 * Degrees in one revolution (headings are wrapped to 0 .. 360), deg.
 *
 * Valid range 360.0 .. 360.0 deg. Source: definition. Status: imported.
 */
#define PHYS_DEG_REV 360.0

/**
 * Degrees in half a revolution (the wind blows towards its direction "from" + 180 deg), deg.
 *
 * Valid range 180.0 .. 180.0 deg. Source: definition. Status: imported.
 */
#define PHYS_DEG_HALF_REV 180.0

/* ---- Unit conversions ------------------------------------------------------------------------ */

/**
 * Per cent of a ratio of 1 (rotor speed, gas generator speed, torque), %.
 *
 * Valid range 100.0 .. 100.0 %. Source: definition. Status: imported.
 */
#define PHYS_PERCENT 100.0

/**
 * Microseconds to seconds, s/us.
 *
 * Valid range 1.0e-6 .. 1.0e-6 s/us. Source: definition: SI prefix micro. Status: imported.
 */
#define PHYS_S_PER_US 1.0e-6

/**
 * Milliseconds in one second, ms/s.
 *
 * Valid range 1000.0 .. 1000.0 ms/s. Source: definition: SI prefix milli. Status: imported.
 */
#define PHYS_MS_PER_S 1000.0

/**
 * Microseconds in one millisecond (integer times of the backplane), us/ms.
 *
 * Valid range 1000 .. 1000 us/ms. Source: definition: SI prefixes. Status: imported.
 */
#define PHYS_US_PER_MS 1000u

/**
 * Microseconds in one second (integer times of the backplane), us/s.
 *
 * Valid range 1000000 .. 1000000 us/s. Source: definition: SI prefix micro. Status: imported.
 */
#define PHYS_US_PER_S 1000000u

/**
 * Seconds in one minute, s/min.
 *
 * Valid range 60.0 .. 60.0 s/min. Source: definition: SI Brochure table 8 (non-SI units accepted
 * for use with the SI). Status: imported.
 */
#define PHYS_S_PER_MIN 60.0

/**
 * Seconds in one hour, s/h.
 *
 * Valid range 3600.0 .. 3600.0 s/h. Source: definition: SI Brochure table 8 (non-SI units accepted
 * for use with the SI). Status: imported.
 */
#define PHYS_S_PER_H 3600.0

/* ---- Physical constants and the standard atmosphere ------------------------------------------ */

/**
 * Standard acceleration of gravity, m/s^2.
 *
 * Valid range 9.80665 .. 9.80665 m/s^2. Source: standard: ISO 80000-3 (3rd CGPM, 1901); ICAO Doc
 * 7488/3. Status: imported.
 */
#define PHYS_G0 9.80665

/**
 * ISA air density at mean sea level, kg/m^3.
 *
 * Valid range 1.225 .. 1.225 kg/m^3. Source: standard: ICAO Doc 7488/3, table of sea-level values.
 * Status: imported.
 */
#define PHYS_RHO0 1.225

/**
 * ISA temperature at mean sea level, K.
 *
 * Valid range 288.15 .. 288.15 K. Source: standard: ICAO Doc 7488/3. Status: imported.
 */
#define PHYS_T0_K 288.15

/**
 * Kelvin temperature of 0 deg C, K.
 *
 * Valid range 273.15 .. 273.15 K. Source: definition: SI Brochure 2.3.1, t/deg C = T/K - 273.15.
 * Status: imported.
 */
#define PHYS_C_TO_K 273.15

/**
 * ISA temperature at mean sea level in degrees Celsius, deg C.
 *
 * 288.15 - 273.15 is exactly 15.0 in binary64 (both have the same exponent). Valid range 15.0 ..
 * 15.0 deg C. Source: standard: ICAO Doc 7488/3. Status: imported.
 */
#define PHYS_T0_C (PHYS_T0_K - PHYS_C_TO_K)

/**
 * ISA temperature gradient of the troposphere (temperature falls 6.5 K per km), K/m.
 *
 * Valid range 0.0065 .. 0.0065 K/m. Source: standard: ICAO Doc 7488/3. Status: imported.
 */
#define PHYS_LAPSE 0.0065

/**
 * Boltzmann constant (exact since the 2019 redefinition of the SI units), J/K.
 *
 * Valid range 1.380649e-23 .. 1.380649e-23 J/K. Source: standard: CODATA 2018 recommended values
 * (BIPM SI Brochure, 9th edition, 2019). Status: imported.
 */
#define PHYS_K_BOLTZMANN 1.380649e-23

/**
 * Coefficient of the troposphere pressure ratio delta = (1 - k h)^n, 1/m.
 *
 * k = L / T0 = 0.0065 / 288.15 = 2.255770e-5 1/m, rounded to 6 digits as usually printed. Valid
 * range 2.2557e-5 .. 2.2558e-5 1/m. Source: standard: ICAO Doc 7488/3 (derived from the gradient
 * and sea-level temperature). Status: imported.
 */
#define PHYS_ISA_DELTA_K 2.25577e-5

/**
 * Exponent of the troposphere pressure ratio delta = (1 - k h)^n.
 *
 * n = g0 / (R L) = 9.80665 / (287.05287 x 0.0065) = 5.255880, with the ISA gas constant of dry air
 * R = 287.05287 J/(kg K). Valid range 5.2558 .. 5.2559. Source: standard: ICAO Doc 7488/3 (derived
 * from g0, R and the gradient). Status: imported.
 */
#define PHYS_ISA_DELTA_EXP 5.25588

/* ---- Random numbers -------------------------------------------------------------------------- */

/**
 * First left shift of the 32-bit xorshift generator (x ^= x << a), bits.
 *
 * the triple (13, 17, 5) gives the full period 2^32 - 1. Valid range 13 .. 13 bits. Source:
 * definition: G. Marsaglia, Xorshift RNGs, Journal of Statistical Software 8(14), 2003. Status:
 * imported.
 */
#define SIM_XS32_A 13

/**
 * Right shift of the 32-bit xorshift generator (x ^= x >> b), bits.
 *
 * Valid range 17 .. 17 bits. Source: definition: G. Marsaglia, Xorshift RNGs, Journal of
 * Statistical Software 8(14), 2003. Status: imported.
 */
#define SIM_XS32_B 17

/**
 * Second left shift of the 32-bit xorshift generator (x ^= x << c), bits.
 *
 * Valid range 5 .. 5 bits. Source: definition: G. Marsaglia, Xorshift RNGs, Journal of Statistical
 * Software 8(14), 2003. Status: imported.
 */
#define SIM_XS32_C 5

/**
 * Low bits of the 32-bit state dropped to make a uniform number: the top 24 bits are kept, bits.
 *
 * 24 bits fit a double exactly; the low bits of xorshift are the weakest. Valid range 8 .. 8 bits.
 * Source: design. Status: imported.
 */
#define SIM_XS32_DROP 8

/**
 * 2^24: the kept 24 bits divided by it give a uniform number in [0, 1).
 *
 * Valid range 16777216.0 .. 16777216.0. Source: definition. Status: imported.
 */
#define SIM_XS32_SCALE 16777216.0

/**
 * Offset of the kept 24 bits to the middle of their interval, so that the uniform number is in (0,
 * 1) and never 0 (drivetrain.c).
 *
 * Valid range 0.5 .. 0.5. Source: design. Status: imported.
 */
#define SIM_XS32_MID 0.5

/**
 * Middle of the unit interval: u - SIM_UNIFORM_MID is uniform in -0.5 .. 0.5 for u uniform in 0 ..
 * 1.
 *
 * Valid range 0.5 .. 0.5. Source: design. Status: imported.
 */
#define SIM_UNIFORM_MID 0.5

/**
 * Width of the interval -1 .. 1: SIM_U11_SPAN u - 1 is uniform in -1 .. 1 for u uniform in 0 .. 1.
 *
 * Valid range 2.0 .. 2.0. Source: definition. Status: imported.
 */
#define SIM_U11_SPAN 2.0

/**
 * Added to the uniform number before its logarithm in the Box-Muller transform (no log(0)).
 *
 * caps the normal number at about 7.4 sigma. Valid range 1e-15 .. 1e-9. Source: design. Status:
 * imported.
 */
#define SIM_GAUSS_U_MIN 1e-12

/**
 * Factor of the Box-Muller transform z = sqrt(-K ln u1) cos(2 pi u2), and of its polar form z = u
 * sqrt(-K ln s / s).
 *
 * Valid range 2.0 .. 2.0. Source: definition: G. E. P. Box and M. E. Muller, Annals of Mathematical
 * Statistics 29(2), 1958; polar form G. Marsaglia and T. A. Bray, SIAM Review 6(3), 1964. Status:
 * imported.
 */
#define SIM_BOX_MULLER_K 2.0

/**
 * Increment of the splitmix64 generator (2^64 divided by the golden ratio, odd).
 *
 * Source: definition: G. L. Steele, D. Lea and C. H. Flood, Fast splittable pseudorandom number
 * generators, OOPSLA 2014. Status: imported.
 */
#define SIM_SM64_GAMMA 0x9E3779B97F4A7C15uLL

/**
 * First right shift of the splitmix64 finaliser, bits.
 *
 * Valid range 30 .. 30 bits. Source: definition: S. Vigna, splitmix64.c (public domain reference
 * code, prng.di.unimi.it). Status: imported.
 */
#define SIM_SM64_SHIFT1 30

/**
 * First multiplier of the splitmix64 finaliser.
 *
 * Source: definition: S. Vigna, splitmix64.c (public domain reference code, prng.di.unimi.it).
 * Status: imported.
 */
#define SIM_SM64_MUL1 0xBF58476D1CE4E5B9uLL

/**
 * Second right shift of the splitmix64 finaliser, bits.
 *
 * Valid range 27 .. 27 bits. Source: definition: S. Vigna, splitmix64.c (public domain reference
 * code, prng.di.unimi.it). Status: imported.
 */
#define SIM_SM64_SHIFT2 27

/**
 * Second multiplier of the splitmix64 finaliser.
 *
 * Source: definition: S. Vigna, splitmix64.c (public domain reference code, prng.di.unimi.it).
 * Status: imported.
 */
#define SIM_SM64_MUL2 0x94D049BB133111EBuLL

/**
 * Last right shift of the splitmix64 finaliser, bits.
 *
 * Valid range 31 .. 31 bits. Source: definition: S. Vigna, splitmix64.c (public domain reference
 * code, prng.di.unimi.it). Status: imported.
 */
#define SIM_SM64_SHIFT3 31

/**
 * Second word mixed with the seed of a stream (nz_seed).
 *
 * any fixed value; changing it changes every random stream of the sensor models. Source: design.
 * Status: imported.
 */
#define SIM_STREAM_TAG 0x5EED5EEDu

/**
 * First right shift of the xorshift64* generator (x ^= x >> a), bits.
 *
 * Valid range 12 .. 12 bits. Source: definition: S. Vigna, An experimental exploration of
 * Marsaglia's xorshift generators, scrambled, ACM Transactions on Mathematical Software 42(4),
 * 2016. Status: imported.
 */
#define SIM_XS64_A 12

/**
 * Left shift of the xorshift64* generator (x ^= x << b), bits.
 *
 * Valid range 25 .. 25 bits. Source: definition: S. Vigna, ACM Transactions on Mathematical
 * Software 42(4), 2016. Status: imported.
 */
#define SIM_XS64_B 25

/**
 * Second right shift of the xorshift64* generator (x ^= x >> c), bits.
 *
 * Valid range 27 .. 27 bits. Source: definition: S. Vigna, ACM Transactions on Mathematical
 * Software 42(4), 2016. Status: imported.
 */
#define SIM_XS64_C 27

/**
 * Output multiplier of the xorshift64* generator.
 *
 * Source: definition: S. Vigna, ACM Transactions on Mathematical Software 42(4), 2016. Status:
 * imported.
 */
#define SIM_XS64_MUL 0x2545F4914F6CDD1DuLL

/**
 * State used when a seed mixes to 0 (the generator state must never be 0).
 *
 * any value other than 0; the output multiplier is used. Valid range 1 .. 18446744073709551615.
 * Source: design. Status: imported.
 */
#define SIM_XS64_STATE0 SIM_XS64_MUL

/**
 * Low bits dropped from the 64-bit output, keeping the 53 bits of a binary64 mantissa, bits.
 *
 * Valid range 11 .. 11 bits. Source: definition: IEEE 754 binary64 has a 53-bit significand.
 * Status: imported.
 */
#define SIM_XS64_DROP 11

/**
 * 2^53: the kept 53 bits divided by it give a uniform number in [0, 1).
 *
 * Valid range 9007199254740992.0 .. 9007199254740992.0. Source: definition. Status: imported.
 */
#define SIM_XS64_SCALE 9007199254740992.0

/* ---- Numerical methods ----------------------------------------------------------------------- */

/**
 * Half a step: floor(x / lsb + SIM_ROUND_HALF) rounds x to the nearest step (quantisation).
 *
 * Valid range 0.5 .. 0.5. Source: definition. Status: imported.
 */
#define SIM_ROUND_HALF 0.5

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((PHYS_US_PER_MS) >= 1000u) && ((PHYS_US_PER_MS) <= 1000u), prm_PHYS_US_PER_MS);
AZOS_STATIC_ASSERT(((PHYS_US_PER_S) >= 1000000u) && ((PHYS_US_PER_S) <= 1000000u), prm_PHYS_US_PER_S);
AZOS_STATIC_ASSERT(((SIM_XS32_A) >= 13) && ((SIM_XS32_A) <= 13), prm_SIM_XS32_A);
AZOS_STATIC_ASSERT(((SIM_XS32_B) >= 17) && ((SIM_XS32_B) <= 17), prm_SIM_XS32_B);
AZOS_STATIC_ASSERT(((SIM_XS32_C) >= 5) && ((SIM_XS32_C) <= 5), prm_SIM_XS32_C);
AZOS_STATIC_ASSERT(((SIM_XS32_DROP) >= 8) && ((SIM_XS32_DROP) <= 8), prm_SIM_XS32_DROP);
AZOS_STATIC_ASSERT(((SIM_SM64_SHIFT1) >= 30) && ((SIM_SM64_SHIFT1) <= 30), prm_SIM_SM64_SHIFT1);
AZOS_STATIC_ASSERT(((SIM_SM64_SHIFT2) >= 27) && ((SIM_SM64_SHIFT2) <= 27), prm_SIM_SM64_SHIFT2);
AZOS_STATIC_ASSERT(((SIM_SM64_SHIFT3) >= 31) && ((SIM_SM64_SHIFT3) <= 31), prm_SIM_SM64_SHIFT3);
AZOS_STATIC_ASSERT(((SIM_XS64_A) >= 12) && ((SIM_XS64_A) <= 12), prm_SIM_XS64_A);
AZOS_STATIC_ASSERT(((SIM_XS64_B) >= 25) && ((SIM_XS64_B) <= 25), prm_SIM_XS64_B);
AZOS_STATIC_ASSERT(((SIM_XS64_C) >= 27) && ((SIM_XS64_C) <= 27), prm_SIM_XS64_C);
AZOS_STATIC_ASSERT((SIM_XS64_STATE0) >= 1uLL, prm_SIM_XS64_STATE0);
AZOS_STATIC_ASSERT(((SIM_XS64_DROP) >= 11) && ((SIM_XS64_DROP) <= 11), prm_SIM_XS64_DROP);

#endif /* SIM_PHYS_PARAMS_H */
