/* GENERATED from params/sim_noise.ini by tools/gen_params.py - do not edit. */
/**
 * @file noise_params.h
 * @brief Every constant of the simulator sensor error models (sim/sensors.c, sim/noise.c).
 *
 * Each value gives its unit and its source. "Datasheet" values are quoted from the named
 * public datasheet or standard; "assumed" values are engineering estimates for the class of
 * equipment, chosen to be representative and documented in docs/design/noise-models.md.
 *
 * Unit conventions: angles in the source unit are converted with NZP_D2R; a random-walk
 * coefficient N (angle or velocity random walk) is the two-sided value for which the Allan
 * deviation of the rate is N / sqrt(tau) (IEEE Std 952-1997 convention).
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_noise.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_NOISE_PARAMS_H
#define SIM_NOISE_PARAMS_H

#include "phys_params.h"
#include "heli_params.h"
#include "azos/azos_types.h"

/* ---- Mathematical and physical constants ----------------------------------------------------- */

/**
 * pi (the simulator value, PHYS_PI).
 *
 * Valid range PHYS_PI .. PHYS_PI. Source: definition. Status: imported.
 */
#define NZP_PI PHYS_PI

/**
 * Degrees to radians, rad/deg.
 *
 * Source: definition. Status: imported.
 */
#define NZP_D2R (NZP_PI / 180.0)

/**
 * Standard gravity (PHYS_G0), m/s^2.
 *
 * ISO 80000-3. Valid range PHYS_G0 .. PHYS_G0 m/s^2. Source: standard: ISO 80000-3. Status:
 * imported.
 */
#define NZP_G PHYS_G0

/**
 * ISA sea-level density (PHYS_RHO0), kg/m^3.
 *
 * ICAO Doc 7488. Valid range PHYS_RHO0 .. PHYS_RHO0 kg/m^3. Source: standard: ICAO Doc 7488.
 * Status: imported.
 */
#define NZP_RHO0 PHYS_RHO0

/**
 * ISA sea-level temperature (PHYS_T0_K), K.
 *
 * ICAO Doc 7488. Valid range PHYS_T0_K .. PHYS_T0_K K. Source: standard: ICAO Doc 7488. Status:
 * imported.
 */
#define NZP_ISA_T0_K PHYS_T0_K

/**
 * Celsius to kelvin offset (PHYS_C_TO_K), K.
 *
 * Valid range PHYS_C_TO_K .. PHYS_C_TO_K K. Source: standard: BIPM SI Brochure, 9th edition, 2019.
 * Status: imported.
 */
#define NZP_C_TO_K PHYS_C_TO_K

/**
 * Foot, m.
 *
 * Valid range 0.3048 .. 0.3048 m. Source: definition: international foot, exactly 0.3048 m (1959
 * agreement). Status: imported.
 */
#define NZP_FT 0.3048

/**
 * Knot (1852 m per hour, rounded to the micrometre per second), m/s.
 *
 * Source: definition: 1 kt = 1852 m/h (BIPM SI Brochure, 9th edition, table 8). Status: imported.
 */
#define NZP_KT 0.514444

/**
 * Milli-g (1e-3 NZP_G), m/s^2.
 *
 * Source: definition. Status: imported.
 */
#define NZP_MG (1.0e-3 * NZP_G)

/**
 * Per hour to per second, h/s.
 *
 * Source: definition. Status: imported.
 */
#define NZP_PER_HOUR (1.0 / 3600.0)

/**
 * sqrt(3600 s): unit/sqrt(h) to unit/sqrt(s), sqrt(s/h).
 *
 * Source: definition. Status: imported.
 */
#define NZP_SQRT_HOUR 60.0

/**
 * U(0,1) to U(-1,1): 2u - 1.
 *
 * Source: definition. Status: imported.
 */
#define NZP_UNIFORM_SPAN SIM_U11_SPAN

/**
 * U(0,1) to U(-1,1): 2u - 1.
 *
 * Source: definition. Status: imported.
 */
#define NZP_UNIFORM_SHIFT 1.0

/* ---- Simulation rates and settings ----------------------------------------------------------- */

/**
 * Simulator step (AZOS tick), Hz.
 *
 * sim/world.h. Source: assumed. Status: assumed.
 */
#define NZP_STEP_HZ 1600.0

/**
 * Default noise seed.
 *
 * any value is allowed. Source: analysis: Default noise seed. Status: assumed.
 */
#define NZP_SEED_DEFAULT 1u

/**
 * Seed stream tag: unit constants.
 *
 * "UNIT". Source: assumed. Status: assumed.
 */
#define NZP_SEED_TAG_UNIT 0x554E4954u

/**
 * Seed stream tag: run-time noise.
 *
 * "RUN0". Source: analysis: Seed stream tag: run-time noise. Status: assumed.
 */
#define NZP_SEED_TAG_RUN 0x52554E30u

/**
 * Seed stream tag: shared environment.
 *
 * "COMM". Source: assumed. Status: assumed.
 */
#define NZP_SEED_TAG_COMMON 0x434F4D4Du

/**
 * Update period of the IMU bias processes, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_IMU_SLOW_DT 0.01

/**
 * Largest per-sensor scale accepted by "noise".
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * analysis: Largest per-sensor scale accepted by "noise". Status: assumed.
 */
#define NZP_SCALE_MAX 10.0

/**
 * Level "high": multiplier on white noise and random processes.
 *
 * Assumed harsh environment. Source: assumed: Assumed harsh environment. Status: assumed.
 */
#define NZP_HIGH_RANDOM 2.5

/**
 * Level "high": multiplier on environmental disturbances.
 *
 * vibration, downwash, multipath, EMI, tremor, dropout and outage rates. Assumed. Source: assumed.
 * Status: assumed.
 */
#define NZP_HIGH_ENV 2.0

/**
 * Level "high": multiplier on calibration constants (biases, scale factors, misalignment, offsets):
 * units at the edge of their specification.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_HIGH_CAL 1.5

/* ---- Avionics bay thermal model (assumed) ---------------------------------------------------- */

/**
 * Thermal model update period, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Avionics bay thermal model (assumed). Status: assumed.
 */
#define NZP_THERMAL_DT 1.0

/**
 * Powered bay temperature above OAT, deg C.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_BAY_RISE_C 22.0

/**
 * Lane-to-lane spread of the rise (uniform +/-), deg C.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Avionics bay thermal model (assumed). Status: assumed.
 */
#define NZP_BAY_RISE_SPREAD_C 4.0

/**
 * Bay thermal time constant, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_BAY_TAU 900.0

/**
 * IMU internal rise above the bay, deg C.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_IMU_SELF_HEAT_C 8.0

/**
 * IMU thermal time constant, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_IMU_TAU 300.0

/**
 * Calibration reference temperature, deg C.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Avionics bay thermal model (assumed). Status: assumed.
 */
#define NZP_T_CAL_C 25.0

/* ---- IMU: Safran Sensonor STIM300 (datasheet TS1524) ----------------------------------------- */

/**
 * Internal -3 dB filter, Hz.
 *
 * STIM300 option 16..262 Hz. Source: datasheet: STIM300 option 16..262 Hz. Status: imported.
 */
#define NZP_IMU_FILTER_HZ 66.0

/**
 * ARW 0.15 deg/sqrt(h) (datasheet), rad/sqrt(s).
 *
 * Source: datasheet. Status: imported.
 */
#define NZP_GYRO_ARW (0.15 * NZP_D2R / NZP_SQRT_HOUR)

/**
 * Bias instability 0.3 deg/h (datasheet), rad/s.
 *
 * Source: datasheet. Status: imported.
 */
#define NZP_GYRO_BI (0.3 * NZP_D2R * NZP_PER_HOUR)

/**
 * Correlation time of the bias-instability process, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_GYRO_BI_TAU 300.0

/**
 * Rate random walk 0.02 deg/h/sqrt(h) (assumed), rad/s/sqrt(s).
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_GYRO_RRW (0.02 * NZP_D2R * NZP_PER_HOUR / NZP_SQRT_HOUR)

/**
 * Turn-on bias 1 sigma 5 deg/h (assumed), rad/s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_GYRO_TURNON (5.0 * NZP_D2R * NZP_PER_HOUR)

/**
 * Residual bias tempco 1 sigma 0.1 deg/h/K (assumed, within the +/-10 deg/h rms gradient spec),
 * rad/s/K.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: assumed, within the +/-10 deg/h rms gradient spec. Status: assumed.
 */
#define NZP_GYRO_TC (0.1 * NZP_D2R * NZP_PER_HOUR)

/**
 * Scale-factor accuracy +/-500 ppm (datasheet), bound.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_GYRO_SF 500.0e-6

/**
 * Misalignment +/-1 mrad (datasheet), bound, rad.
 *
 * Source: datasheet. Status: imported.
 */
#define NZP_GYRO_MIS 1.0e-3

/**
 * Input range +/-400 deg/s (datasheet), rad/s.
 *
 * Source: datasheet. Status: imported.
 */
#define NZP_GYRO_RANGE (400.0 * NZP_D2R)

/**
 * Output resolution 0.22 deg/h (datasheet), rad/s.
 *
 * Source: datasheet. Status: imported.
 */
#define NZP_GYRO_LSB (0.22 * NZP_D2R * NZP_PER_HOUR)

/**
 * VRW 0.07 m/s/sqrt(h) (datasheet), m/s/sqrt(s).
 *
 * Source: datasheet. Status: imported.
 */
#define NZP_ACC_VRW (0.07 / NZP_SQRT_HOUR)

/**
 * Bias instability 0.05 mg (datasheet), m/s^2.
 *
 * Source: datasheet. Status: imported.
 */
#define NZP_ACC_BI (0.05 * NZP_MG)

/**
 * Correlation time of the accelerometer bias process, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_ACC_BI_TAU 300.0

/**
 * Turn-on bias 1 sigma 0.75 mg (assumed, within the +/-2 mg rms gradient spec), m/s^2.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: assumed, within the +/-2 mg rms gradient spec. Status: assumed.
 */
#define NZP_ACC_TURNON (0.75 * NZP_MG)

/**
 * Residual bias tempco 1 sigma 0.02 mg/K (assumed), m/s^2/K.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_ACC_TC (0.02 * NZP_MG)

/**
 * Scale-factor error bound 300 ppm (assumed), fraction.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_ACC_SF 300.0e-6

/**
 * Misalignment +/-1 mrad (datasheet), bound, rad.
 *
 * Source: datasheet. Status: imported.
 */
#define NZP_ACC_MIS 1.0e-3

/**
 * Input range +/-10 g (STIM300 10 g variant), m/s^2.
 *
 * Source: datasheet: STIM300 10 g variant. Status: imported.
 */
#define NZP_ACC_RANGE (10.0 * NZP_G)

/**
 * Output resolution about 2 micro-g (assumed from 24-bit output), m/s^2.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: assumed from 24-bit output. Status: assumed.
 */
#define NZP_ACC_LSB (2.0e-6 * NZP_G)

/**
 * Peak Allan deviation of a Gauss-Markov process / its sigma.
 *
 * IEEE Std 952 Annex C. Source: standard: IEEE Std 952-1997 Annex C: Allan deviation of a
 * first-order Gauss-Markov process peaks at 0.62 of its sigma.
 */
#define NZP_ALLAN_GM_PEAK 0.62

/* ---- Rotor vibration environment (assumed light-twin levels, see docs) ----------------------- */

/**
 * Main-rotor blades: dominant vibration at 4/rev.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Rotor vibration environment (assumed light-twin levels, see docs). Status: assumed.
 */
#define NZP_BLADES 4.0

/**
 * Second blade-passage harmonic (8/rev) multiple of N/rev.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Rotor vibration environment (assumed light-twin levels, see docs). Status: assumed.
 */
#define NZP_HARM2 2.0

/**
 * Points of the 4/rev level table.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Rotor vibration environment (assumed light-twin levels, see docs). Status: assumed.
 */
#define NZP_VIB_POINTS 10

/**
 * True airspeed of the 4/rev level table, m/s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Rotor vibration environment (assumed light-twin levels, see docs). Status: assumed.
 */
#define NZP_VIB_SPEEDS { 0.0, 5.0, 10.0, 15.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0 }

/**
 * 4/rev vertical acceleration amplitude at the IMU, g: hover, transition peak near 15 m/s, minimum
 * in cruise, rising at high speed.
 *
 * shape typical of helicopter vibration surveys; levels assumed, of the order of the 0.1 g
 * crew-station criteria of ADS-27A-SP. Source: assumed: levels assumed, of the order of the 0.1 g
 * crew-station criteria of. Status: assumed.
 */
#define NZP_VIB_LEVELS { 0.05, 0.07, 0.10, 0.12, 0.10, 0.05, 0.04, 0.05, 0.07, 0.10 }

/**
 * 4/rev level on the skids at 100 % NR, g.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_VIB_GROUND_G 0.03

/**
 * No rotor vibration below this NR, %.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_VIB_NR_MIN 20.0

/**
 * Reference NR of the table, %.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Rotor vibration environment (assumed light-twin levels, see docs). Status: assumed.
 */
#define NZP_VIB_NR_REF 100.0

/**
 * Longitudinal / vertical 4/rev amplitude.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_VIB_X_RATIO 0.35

/**
 * Lateral / vertical 4/rev amplitude.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_VIB_Y_RATIO 0.45

/**
 * Longitudinal phase relative to vertical, rad.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_VIB_X_PHASE (40.0 * NZP_D2R)

/**
 * Lateral phase relative to vertical, rad.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_VIB_Y_PHASE (-70.0 * NZP_D2R)

/**
 * 8/rev / 4/rev amplitude.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_VIB_8REV_RATIO 0.3

/**
 * 1/rev lateral (rotor imbalance after track and balance, ~0.2 in/s), g.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_VIB_1REV_Y_G 0.015

/**
 * 1/rev vertical, g.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_VIB_1REV_Z_G 0.007

/**
 * 4/rev level at which the angular amplitudes below apply, g.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Rotor vibration environment (assumed light-twin levels, see docs). Status: assumed.
 */
#define NZP_VIB_ANG_REF_G 0.08

/**
 * 4/rev roll and pitch rate amplitude, rad/s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_VIB_ANG_PQ (0.25 * NZP_D2R)

/**
 * 4/rev yaw rate amplitude, rad/s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_VIB_ANG_R (0.08 * NZP_D2R)

/**
 * Relative amplitude modulation (beating), 1 sigma.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_VIB_MOD_SIGMA 0.15

/**
 * Modulation correlation time, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_VIB_MOD_TAU 2.0

/**
 * Lane IMU mount transmissibility spread (uniform +/-), fraction.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_MOUNT_GAIN_SPREAD 0.15

/**
 * Lane IMU mount phase spread at 4/rev (uniform +/-), rad.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_MOUNT_PHASE_SPREAD (15.0 * NZP_D2R)

/* ---- AHRS (assumed certified-AHRS class) ----------------------------------------------------- */

/**
 * Output rate, Hz.
 *
 * ARINC 429 attitude, assumed. Source: standard: ARINC 429 attitude, assumed. Status: imported.
 */
#define NZP_AHRS_HZ 100.0

/**
 * Levelling error per power-on, 1 sigma, rad.
 *
 * accel bias / g + mounting. Source: analysis: Levelling error per power-on, 1 sigma, rad. Status:
 * imported.
 */
#define NZP_AHRS_LEVEL (0.15 * NZP_D2R)

/**
 * Slow attitude wander, 1 sigma, rad.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_AHRS_GM (0.05 * NZP_D2R)

/**
 * Wander correlation time, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_AHRS_GM_TAU 60.0

/**
 * Erection error per unit horizontal accel/g, rad/rad.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_AHRS_DYN_K 0.05

/**
 * Lane spread of the erection gain (uniform +/-), fraction.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: AHRS (assumed certified-AHRS class). Status: assumed.
 */
#define NZP_AHRS_DYN_SPREAD 0.3

/**
 * Erection time constant, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_AHRS_DYN_TAU 30.0

/**
 * Smoothing of the horizontal acceleration, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_AHRS_ACC_TAU 1.0

/**
 * Attitude output noise, 1 sigma, rad.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_AHRS_WHITE (0.01 * NZP_D2R)

/**
 * Residual compass deviation, constant term, 1 sigma, rad.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_AHRS_DEV_A (0.3 * NZP_D2R)

/**
 * Residual compass deviation, one-cycle terms, 1 sigma, rad.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_AHRS_DEV_BC (0.4 * NZP_D2R)

/**
 * Magnetic disturbance, 1 sigma, rad.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_AHRS_MAG_GM (0.3 * NZP_D2R)

/**
 * Magnetic disturbance correlation time, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_AHRS_MAG_TAU 20.0

/**
 * Heading output noise, 1 sigma, rad.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_AHRS_HDG_WHITE (0.02 * NZP_D2R)

/**
 * ARINC 429 BNR attitude resolution (15 bits for 180 deg), rad.
 *
 * Source: standard: ARINC 429 BNR attitude resolution. Status: imported.
 */
#define NZP_AHRS_LSB (180.0 / 32768.0 * NZP_D2R)

/* ---- Air data computer outputs (lane rate of the raw pitot-static data) ---------------------- */

/**
 * Output rate of the pressure and temperature words, Hz.
 *
 * ARINC 429 class, assumed. Source: standard: ARINC 429 class, assumed. Status: imported.
 */
#define NZP_AIR_HZ 32.0

/**
 * Dynamic pressure q = 1/2 rho V^2.
 *
 * Source: definition: q = rho V^2 / 2.
 */
#define NZP_HALF 0.5

/**
 * "fault air hardover": airspeed read, m/s.
 *
 * as the original model. Source: assumed. Status: assumed.
 */
#define NZP_AIR_HO_V 120.0

/**
 * "fault air hardover": altitude error, m.
 *
 * as the original model. Source: assumed. Status: assumed.
 */
#define NZP_AIR_HO_DH 2000.0

/* ---- Radar altimeter (assumed low-range radio altimeter, ED-30 / DO-155 class) --------------- */

/**
 * Output rate, Hz.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_RA_HZ 50.0

/**
 * Radar altimeter antenna height above the ground with the aircraft on its skids
 * (HELI_REST_HEIGHT), m.
 *
 * Source: standard: Radar altimeter (assumed low-range radio altimeter, ED-30 / DO-155. Status:
 * imported.
 */
#define NZP_RA_SKID HELI_REST_HEIGHT

/**
 * Smallest cos(phi) cos(theta) of the slant-range model.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_RA_COS_MIN 0.3

/**
 * Scale error per unit, 1 sigma, fraction.
 *
 * assumed: 2 % at 3 sigma class. Source: assumed: assumed: 2 % at 3 sigma class. Status: assumed.
 */
#define NZP_RA_SF 0.005

/**
 * Zero offset per unit, 1 sigma, m.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_RA_OFFSET 0.1

/**
 * Noise at zero height, 1 sigma, m.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_RA_WHITE0 0.05

/**
 * Noise growth with height, 1 sigma, fraction of height.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_RA_WHITE_K 0.004

/**
 * Radio-height resolution 0.125 ft (ARINC 429 label 164), m.
 *
 * Source: standard: ARINC 429 label 164. Status: imported.
 */
#define NZP_RA_LSB (0.125 * NZP_FT)

/**
 * Maximum range 2500 ft, m.
 *
 * Source: standard: Radar altimeter (assumed low-range radio altimeter, ED-30 / DO-155. Status:
 * imported.
 */
#define NZP_RA_MAX 762.0

/**
 * Dropouts start this far up the range, m.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_RA_DROP_H 600.0

/**
 * No track beyond this bank or pitch, rad.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_RA_ATT_MAX (40.0 * NZP_D2R)

/**
 * Dropouts start at this bank or pitch, rad.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_RA_DROP_ATT (25.0 * NZP_D2R)

/**
 * Dropout rate at the edge of the envelope, 1/s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_RA_DROP_RATE 2.0

/**
 * Shortest dropout, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_RA_DROP_MIN 0.1

/**
 * Longest dropout, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_RA_DROP_MAX 0.6

/* ---- GNSS (u-blox NEO-M8 class receiver; velocity accuracy 0.05 m/s per datasheet) ----------- */

/**
 * Navigation epoch 10 Hz, s.
 *
 * datasheet maximum update rate. Source: datasheet: datasheet maximum update rate. Status:
 * imported.
 */
#define NZP_GNSS_EPOCH 0.1

/**
 * Common-mode horizontal error (atmosphere, ephemeris), 1 sigma per axis, m.
 *
 * assumed; 2.5 m CEP class. Source: assumed. Status: assumed.
 */
#define NZP_GNSS_COMMON_H 1.0

/**
 * Common-mode vertical error, 1 sigma, m.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_GNSS_COMMON_V 2.0

/**
 * Common-mode correlation time, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_GNSS_COMMON_TAU 300.0

/**
 * Receiver horizontal error, 1 sigma per axis, m.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_GNSS_RX_H 0.4

/**
 * Receiver vertical error, 1 sigma, m.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_GNSS_RX_V 0.8

/**
 * Receiver error correlation time, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_GNSS_RX_TAU 30.0

/**
 * Epoch-to-epoch horizontal noise, 1 sigma, m.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_GNSS_WHITE_H 0.1

/**
 * Epoch-to-epoch vertical noise, 1 sigma, m.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_GNSS_WHITE_V 0.2

/**
 * Horizontal velocity noise, 1 sigma, m/s.
 *
 * datasheet 0.05 m/s. Source: datasheet: datasheet 0.05 m/s. Status: imported.
 */
#define NZP_GNSS_VEL_H 0.05

/**
 * Vertical velocity noise, 1 sigma, m/s.
 *
 * assumed 2 x horizontal. Source: assumed: assumed 2 x horizontal. Status: assumed.
 */
#define NZP_GNSS_VEL_V 0.1

/**
 * Ground multipath below this height, m.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_GNSS_MP_HEIGHT 20.0

/**
 * Multipath horizontal error at the ground, 1 sigma, m.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_GNSS_MP_H 1.0

/**
 * Multipath vertical error at the ground, 1 sigma, m.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_GNSS_MP_V 1.5

/**
 * Multipath correlation time, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_GNSS_MP_TAU 5.0

/**
 * Multipath velocity noise at the ground, 1 sigma, m/s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_GNSS_MP_VEL 0.1

/**
 * Shortest output latency after the epoch, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_GNSS_LAT_MIN 0.030

/**
 * Longest output latency after the epoch, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_GNSS_LAT_MAX 0.080

/**
 * Mean time between outages per receiver, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_GNSS_OUTAGE_MEAN 900.0

/**
 * Shortest outage, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_GNSS_OUTAGE_MIN 0.5

/**
 * Longest outage, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_GNSS_OUTAGE_MAX 3.0

/**
 * Position resolution, m.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_GNSS_POS_LSB 0.01

/* ---- Engine and rotor sensors (assumed FADEC-class channels) --------------------------------- */

/**
 * Engine data rate, Hz.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_ENG_HZ 50.0

/**
 * N1 pickup jitter, 1 sigma, %.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_N1_WHITE 0.03

/**
 * N1 resolution, %.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Engine and rotor sensors (assumed FADEC-class channels). Status: assumed.
 */
#define NZP_N1_LSB 0.01

/**
 * TOT thermocouple time constant, s.
 *
 * assumed, exposed junction in hot gas. Source: assumed: assumed, exposed junction in hot gas.
 * Status: assumed.
 */
#define NZP_TOT_TAU 0.6

/**
 * Lane spread of the time constant (uniform +/-), fraction.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Engine and rotor sensors (assumed FADEC-class channels). Status: assumed.
 */
#define NZP_TOT_TAU_SPREAD 0.03

/**
 * Thermocouple calibration error, 1 sigma, fraction of reading.
 *
 * ASTM E230 type K standard limits 0.75 % at 3 sigma. Source: standard: ASTM E230 type K standard
 * limits 0.75 % at 3 sigma. Status: imported.
 */
#define NZP_TOT_CAL 0.0025

/**
 * Cold-junction compensation error, 1 sigma, deg C.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_TOT_CJC 0.5

/**
 * Cold-junction error per kelvin of bay temperature from calibration, deg C/K.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_TOT_CJC_TC 0.02

/**
 * TOT noise, 1 sigma, deg C.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_TOT_WHITE 0.5

/**
 * TOT resolution, deg C.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Engine and rotor sensors (assumed FADEC-class channels). Status: assumed.
 */
#define NZP_TOT_LSB 0.25

/**
 * Torque noise, 1 sigma, %.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_TQ_WHITE 0.3

/**
 * Torque offset per channel, 1 sigma, %.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_TQ_OFFSET 0.3

/**
 * Torque resolution, %.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Engine and rotor sensors (assumed FADEC-class channels). Status: assumed.
 */
#define NZP_TQ_LSB 0.1

/**
 * Oil pressure noise, 1 sigma, bar.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_OIL_WHITE 0.02

/**
 * Oil pressure resolution, bar.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Engine and rotor sensors (assumed FADEC-class channels). Status: assumed.
 */
#define NZP_OIL_LSB 0.01

/**
 * Rotor speed pickup jitter, 1 sigma, %.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_NR_WHITE 0.015

/**
 * Rotor speed resolution, %.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Engine and rotor sensors (assumed FADEC-class channels). Status: assumed.
 */
#define NZP_NR_LSB 0.01

/* ---- Servo LVDTs (owned by the actuator/MCE package: simple model kept, as before) ----------- */

/**
 * Position noise, 1 sigma, position units.
 *
 * unchanged from the original model. Source: analysis: Position noise, 1 sigma, position units.
 * Status: assumed.
 */
#define NZP_LVDT_WHITE 0.001

/* ---- Pitot-static system (raw pressures; assumed resonant-silicon transducers) --------------- */

/**
 * ISA sea-level pressure, Pa.
 *
 * ICAO Doc 7488. Source: standard: ICAO Doc 7488. Status: imported.
 */
#define NZP_P0 101325.0

/**
 * Ratio of specific heats of air.
 *
 * Source: standard: ratio of specific heats of air, 1.4, as in the ISA (ICAO Doc 7488).
 */
#define NZP_GAMMA 1.4

/**
 * Specific gas constant of dry air, J/(kg K).
 *
 * ICAO Doc 7488. Source: standard: ICAO Doc 7488. Status: imported.
 */
#define NZP_R_AIR 287.05287

/**
 * Saint-Venant: (gamma - 1) / 2.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Pitot-static system (raw pressures; assumed resonant-silicon. Status: assumed.
 */
#define NZP_ST_A 0.2

/**
 * Saint-Venant: gamma /.
 *
 * gamma - 1. Source: assumed: Pitot-static system (raw pressures; assumed resonant-silicon. Status:
 * assumed.
 */
#define NZP_ST_E 3.5

/**
 * Static transducer bias, 1 sigma, Pa.
 *
 * about 0.5 m; TERPS class 0.01 % FS of 1.3 bar = 13 Pa. Source: analysis: Static transducer bias,
 * 1 sigma, Pa. Status: imported.
 */
#define NZP_PS_BIAS 6.0

/**
 * Static transducer bias tempco, 1 sigma, Pa/K.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_PS_TC 0.25

/**
 * Static pressure noise, 1 sigma, Pa.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_PS_WHITE 0.25

/**
 * Pressure resolution, Pa.
 *
 * assumed 24-bit digital transducer. Source: assumed: assumed 24-bit digital transducer. Status:
 * assumed.
 */
#define NZP_P_LSB 0.1

/**
 * Static line pneumatic lag, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_PS_LAG 0.25

/**
 * Lane spread of the static lag (uniform +/-), s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Pitot-static system (raw pressures; assumed resonant-silicon. Status: assumed.
 */
#define NZP_PS_LAG_SPREAD 0.05

/**
 * Pitot line pneumatic lag, s.
 *
 * assumed. Source: definition. Status: imported.
 */
#define NZP_PT_LAG 0.1

/**
 * Static-source position error, 1 sigma, fraction of impact pressure.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_PS_PE 0.01

/**
 * Residual static error per radian of sideslip of a cross-plumbed left/right port pair (port
 * asymmetry), 1 sigma, fraction of impact pressure.
 *
 * assumed; a single side port is about 0.3. Source: assumed. Status: assumed.
 */
#define NZP_PS_BETA 0.05

/**
 * Impact-pressure noise, 1 sigma, Pa.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_DP_WHITE 1.5

/**
 * Impact-pressure zero offset, 1 sigma, Pa.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_DP_OFFSET 2.0

/**
 * Pitot airspeed position error, 1 sigma, fraction.
 *
 * assumed. Source: definition. Status: imported.
 */
#define NZP_PITOT_PE 0.01

/**
 * Rotor downwash affects the pitot-static system below this airspeed, m/s.
 *
 * about 30 kt, assumed. Source: assumed: about 30 kt, assumed. Status: assumed.
 */
#define NZP_DW_SPEED 15.0

/**
 * Downwash present above this NR, %.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_DW_NR 50.0

/**
 * Hover static error per port, 1 sigma, Pa.
 *
 * about 1.5 m, assumed. Source: assumed: about 1.5 m, assumed. Status: assumed.
 */
#define NZP_DW_PS_BIAS 18.0

/**
 * Hover static fluctuation, 1 sigma, Pa.
 *
 * about 0.6 m, assumed. Source: assumed: about 0.6 m, assumed. Status: assumed.
 */
#define NZP_DW_PS_GM 7.0

/**
 * Hover static fluctuation correlation time, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_DW_PS_TAU 1.5

/**
 * Hover pitot error per probe, 1 sigma, m/s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_DW_V_BIAS 2.0

/**
 * Hover pitot fluctuation, 1 sigma, m/s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_DW_V_GM 3.0

/**
 * Hover pitot fluctuation correlation time, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_DW_V_TAU 0.5

/**
 * Pitot heater current, A.
 *
 * assumed 28 V, about 110 W. Source: definition. Status: imported.
 */
#define NZP_PITOT_HEAT_A 4.0

/**
 * Heater current measurement noise, 1 sigma, A.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_HEAT_WHITE_A 0.05

/**
 * Icing possible below this static air temperature, deg C.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Pitot-static system (raw pressures; assumed resonant-silicon. Status: assumed.
 */
#define NZP_ICE_SAT_C 5.0

/**
 * Rain intensity (0..1) counted as visible moisture.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Valid
 * range 0 .. 1. Source: assumed: Pitot-static system (raw pressures; assumed resonant-silicon.
 * Status: assumed.
 */
#define NZP_ICE_RAIN 0.05

/**
 * Cloud cover (0..1) counted as visible moisture inside the cloud.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Valid
 * range 0 .. 1. Source: assumed: Pitot-static system (raw pressures; assumed resonant-silicon.
 * Status: assumed.
 */
#define NZP_ICE_CLOUD 0.5

/**
 * Ice growth on an unheated probe, fraction of full blockage per s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_ICE_RATE (1.0 / 60.0)

/**
 * Ice loss when heated or out of icing, fraction per s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_ICE_MELT (1.0 / 20.0)

/**
 * Leak time constant of a blocked line with the drain open, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_BLOCK_TAU 2.0

/**
 * Pitot line lag with water in the line, s.
 *
 * assumed. Source: definition. Status: imported.
 */
#define NZP_WATER_LAG 2.0

/**
 * Water-in-line pressure disturbance, 1 sigma, Pa.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_WATER_GM 50.0

/**
 * Water-in-line disturbance correlation time, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_WATER_TAU 5.0

/* ---- Air temperature probe (assumed heated platinum-RTD total air temperature probe) --------- */

/**
 * Recovery factor.
 *
 * assumed; heated TAT probes about 0.97-1.0. Source: assumed. Status: assumed.
 */
#define NZP_TAT_RECOVERY 0.98

/**
 * De-icing heater error at zero speed, deg C.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_TAT_DHE_C 1.0

/**
 * Mach number at which the heater error has vanished.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_TAT_DHE_MACH 0.3

/**
 * RTD calibration error, 1 sigma, deg C.
 *
 * IEC 60751 class A: 0.15 + 0.002 |T| at 3 sigma. Source: standard: IEC 60751 class A: 0.15 + 0.002
 * |T| at 3 sigma. Status: imported.
 */
#define NZP_TAT_CAL 0.1

/**
 * TAT noise, 1 sigma, deg C.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_TAT_WHITE 0.05

/**
 * Probe time constant, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_TAT_LAG 2.0

/**
 * TAT resolution 0.25 deg C, deg C.
 *
 * ARINC 429 label 211. Source: icd: avionics-buses.md section 2, label catalogue (label 211, BNR,
 * 0.25 deg C).
 */
#define NZP_TAT_LSB 0.25

/**
 * TAT probe heater current, A.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_TAT_HEAT_A 2.0

/**
 * Reading of an open-circuit RTD (input clamps high), deg C.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_TAT_OPEN_C 500.0

/**
 * An iced probe reads the ice temperature, deg C.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Air temperature probe (assumed heated platinum-RTD total air. Status: assumed.
 */
#define NZP_TAT_ICE_C 0.0

/* ---- Magnetometer and Earth field ------------------------------------------------------------ */

/**
 * Declination, rad (east positive), WMM2025 at the origin.
 *
 * WMM2025 near 52 N 5 E, the start location before pull request #55; the default origin is now KSEA
 * (see assumed-data.md). Source: assumed. Status: assumed.
 */
#define NZP_MAG_DECL (2.6 * NZP_D2R)

/**
 * Inclination, rad (down positive), WMM2025 at the origin.
 *
 * WMM2025 near 52 N 5 E, the start location before pull request #55; the default origin is now KSEA
 * (see assumed-data.md). Source: assumed. Status: assumed.
 */
#define NZP_MAG_INCL (67.6 * NZP_D2R)

/**
 * Total intensity, nT, WMM2025 at the origin.
 *
 * WMM2025 near 52 N 5 E, the start location before pull request #55; the default origin is now KSEA
 * (see assumed-data.md). Source: assumed. Status: assumed.
 */
#define NZP_MAG_F 49500.0

/**
 * Residual hard iron after compensation, 1 sigma per axis, nT.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_MAG_HARD 100.0

/**
 * Residual soft iron after compensation, 1 sigma per term, fraction.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_MAG_SOFT 0.01

/**
 * Disturbance from electrical loads, 1 sigma per axis, nT.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_MAG_ELEC 50.0

/**
 * Electrical disturbance correlation time, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_MAG_ELEC_TAU 10.0

/**
 * Field of the pitot heater current at the sensor, nT per A along z.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_MAG_HEATER_NT 30.0

/**
 * 1/rev rotor disturbance, amplitude, nT.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_MAG_ROTOR 30.0

/**
 * Sensor noise, 1 sigma, nT.
 *
 * Honeywell HMR2300 class. Source: datasheet: Honeywell HMR2300 class. Status: imported.
 */
#define NZP_MAG_WHITE 5.0

/**
 * Resolution 67 micro-gauss, nT.
 *
 * HMR2300 datasheet. Source: datasheet: HMR2300 datasheet. Status: imported.
 */
#define NZP_MAG_LSB 6.7

/**
 * Output rate, Hz.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_MAG_HZ 50.0

/**
 * "fault mag bias": a magnetised part near the sensor, nT.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_MAG_BIAS_FAULT 5000.0

/* ---- IMU temperature, status and self-test --------------------------------------------------- */

/**
 * Upper operating temperature, deg C.
 *
 * STIM300 datasheet. Source: datasheet: STIM300 datasheet. Status: imported.
 */
#define NZP_IMU_TEMP_MAX 85.0

/**
 * Lower operating temperature, deg C.
 *
 * STIM300 datasheet. Source: datasheet: STIM300 datasheet. Status: imported.
 */
#define NZP_IMU_TEMP_MIN (-40.0)

/**
 * Temperature ramp of the over-temperature fault, deg C/s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_IMU_OVERTEMP_RATE 0.5

/**
 * Temperature resolution, deg C.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_IMU_TEMP_LSB 0.01

/* ---- Pilot inceptors (assumed 5 kOhm potentiometers, 12-bit ADC) ----------------------------- */

/**
 * Potentiometer resistance, ohm.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_INC_R 5000.0

/**
 * Noise bandwidth of the 100 Hz RC input filter (pi/2 x 100 Hz), Hz.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Pilot inceptors (assumed 5 kOhm potentiometers, 12-bit ADC). Status: assumed.
 */
#define NZP_INC_BW 157.0

/**
 * Potentiometer excitation, V.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_INC_VEXC 10.0

/**
 * ADC resolution, bits.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Pilot inceptors (assumed 5 kOhm potentiometers, 12-bit ADC). Status: assumed.
 */
#define NZP_INC_BITS 12.0

/**
 * ADC input noise, 1 sigma, LSB.
 *
 * typical 12-bit SAR. Source: assumed. Status: assumed.
 */
#define NZP_INC_ADC_NOISE 0.5

/**
 * ADC reference noise, 1 sigma, fraction of reading.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_INC_REF_NOISE 10.0e-6

/**
 * Rigging offset per lane, 1 sigma, fraction of span.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_INC_OFFSET 0.003

/**
 * EMI spike rate per channel, 1/s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_INC_EMI_RATE 0.02

/**
 * Smallest spike, fraction of span.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_INC_EMI_MIN 0.01

/**
 * Largest spike, fraction of span.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_INC_EMI_MAX 0.05

/**
 * Spike duration: one FCS sample (6.25 ms), s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Pilot inceptors (assumed 5 kOhm potentiometers, 12-bit ADC). Status: assumed.
 */
#define NZP_INC_EMI_LEN (1.0 / 160.0)

/**
 * Physiological tremor centre frequency, Hz.
 *
 * 8-12 Hz band, Elble and Koller 1990. Source: assumed: Pilot inceptors (assumed 5 kOhm
 * potentiometers, 12-bit ADC). Status: assumed.
 */
#define NZP_TREMOR_HZ 10.0

/**
 * Tremor frequency wander, 1 sigma, Hz.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_TREMOR_HZ_SIGMA 0.7

/**
 * Tremor frequency correlation time, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_TREMOR_HZ_TAU 3.0

/**
 * Tremor band lower edge, Hz.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Pilot inceptors (assumed 5 kOhm potentiometers, 12-bit ADC). Status: assumed.
 */
#define NZP_TREMOR_HZ_MIN 8.0

/**
 * Tremor band upper edge, Hz.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed: Pilot inceptors (assumed 5 kOhm potentiometers, 12-bit ADC). Status: assumed.
 */
#define NZP_TREMOR_HZ_MAX 12.0

/**
 * Tremor at the cyclic, amplitude, fraction of half-span.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_TREMOR_CYCLIC 0.002

/**
 * Tremor at the pedals, amplitude.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_TREMOR_PEDAL 0.001

/**
 * Tremor at the collective, amplitude.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_TREMOR_COLL 0.0005

/**
 * Tremor amplitude modulation, 1 sigma, fraction.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_TREMOR_MOD_SIGMA 0.5

/**
 * Tremor amplitude modulation correlation time, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_TREMOR_MOD_TAU 1.0

/**
 * Phase of the lateral tremor relative to longitudinal, rad.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_TREMOR_LAT_PHASE (NZP_PI / 3.0)

/**
 * 4/rev biodynamic feedthrough at the cyclic at NZP_VIB_ANG_REF_G, amplitude.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_BIODYN 0.0015

/* ---- Cockpit push buttons (switch bounce: J. Ganssle, "A Guide to Debouncing", 2008) --------- */

/**
 * Largest make-time skew between the poles of one button, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_BTN_SKEW 0.001

/**
 * Fewest extra make edges on press, count.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_BTN_BOUNCE_MIN_N 1

/**
 * Most extra make edges on press, count.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_BTN_BOUNCE_MAX_N 4

/**
 * Earliest bounce edge after the make, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_BTN_BOUNCE_T0 0.0003

/**
 * Latest bounce edge after the make, s.
 *
 * Ganssle: bounce mostly < 10 ms. Source: assumed. Status: assumed.
 */
#define NZP_BTN_BOUNCE_T1 0.008

/**
 * Shortest press, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_BTN_HOLD_MIN 0.08

/**
 * Longest press, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_BTN_HOLD_MAX 0.25

/**
 * Probability of re-make edges on release.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_BTN_RELEASE_P 0.5

/**
 * Most re-make edges on release, count.
 *
 * Source: design: Most re-make edges on release. Status: imported.
 */
#define NZP_BTN_RELEASE_MAX_N 2

/**
 * Latest re-make edge after the release, s.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_BTN_RELEASE_T1 0.003

/**
 * Pending button edges kept per lane (the make, bounce and release edges of presses not yet
 * latched), count.
 *
 * room for four presses, each with at most 1 + NZP_BTN_BOUNCE_MAX_N + NZP_BTN_RELEASE_MAX_N = 7
 * edges; when full, a press is latched at once. Valid range 8 .. 256 count. Source: design. Status:
 * imported.
 */
#define SENS_BTN_EDGES 32

/* ---- Hydraulic pressure and bus voltage ------------------------------------------------------ */

/**
 * Pressure transducer noise, 1 sigma, bar.
 *
 * assumed 0.2 % of 250 bar FS. Source: assumed: assumed 0.2 % of 250 bar FS. Status: assumed.
 */
#define NZP_HYD_WHITE 0.5

/**
 * Pressure transducer offset, 1 sigma, bar.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_HYD_OFFSET 1.0

/**
 * Nominal DC bus voltage, V.
 *
 * MIL-STD-704. Source: standard: MIL-STD-704. Status: imported.
 */
#define NZP_BUS_V 28.0

/**
 * Bus voltage measurement noise, 1 sigma, V.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_BUS_WHITE 0.05

/**
 * Bus voltage measurement offset, 1 sigma, V.
 *
 * Sensor error model setting of an assumed sensor class (noise-models.md); no unit data. Source:
 * assumed. Status: assumed.
 */
#define NZP_BUS_OFFSET 0.1

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((SENS_BTN_EDGES) >= 8) && ((SENS_BTN_EDGES) <= 256), prm_SENS_BTN_EDGES);

#endif /* SIM_NOISE_PARAMS_H */
