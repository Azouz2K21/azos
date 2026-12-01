/**
 * @file fcs_filter_params.h
 * @brief Constants of the input conditioning (fcs_cond.c): filters, pilot-input shaping, button
 *        debounce, raw air-data computation and the sensor monitors added for noise tolerance.
 *
 * Each value gives its unit and its source or design reason (docs/design/noise-models.md).
 * FCS frame rate 160 Hz (FCS_DT).
 */
#ifndef FCS_FILTER_PARAMS_H
#define FCS_FILTER_PARAMS_H

#include "fcs_types.h"

/* ---- Physical constants ------------------------------------------------------------------- */

#define FCP_PI 3.14159265f              /**< pi. */
#define FCP_P0 101325.0f                /**< ISA sea-level pressure, Pa (ICAO Doc 7488). */
#define FCP_A0 340.294f                 /**< ISA sea-level speed of sound, m/s (ICAO Doc 7488). */
#define FCP_T0_K 288.15f                /**< ISA sea-level temperature, K. */
#define FCP_C_TO_K 273.15f              /**< Celsius to kelvin, K. */
#define FCP_R_AIR 287.05287f            /**< Specific gas constant of dry air, J/(kg K). */
#define FCP_GAMMA 1.4f                  /**< Ratio of specific heats. */
#define FCP_RHO0 1.225f                 /**< ISA sea-level density, kg/m^3. */
#define FCP_ST_A 0.2f                   /**< Saint-Venant: (gamma - 1) / 2. */
#define FCP_ST_E 3.5f                   /**< Saint-Venant: gamma / (gamma - 1). */
#define FCP_ST_INV_E 0.2857143f         /**< 1 / FCP_ST_E = 2/7. */
#define FCP_ST_K 5.0f                   /**< 2 / (gamma - 1). */
#define FCP_ISA_H_K 44330.77f           /**< ISA troposphere: h = K (1 - (p/p0)^N), m. */
#define FCP_ISA_H_N 0.1902632f          /**< ISA troposphere exponent R L / g. */
#define FCP_ISA_RHO_N 0.2349690f        /**< ISA troposphere density exponent 1 / (g / (L R) - 1). */
#define FCP_ISA_H_INV_N 5.255876f       /**< 1 / FCP_ISA_H_N: p / p0 = (1 - h / K)^5.255876. */
#define FCP_ISA_LAPSE 0.0065f           /**< ISA troposphere temperature lapse rate, K/m. */
#define FCP_ISA_RATIO_MIN 0.5f          /**< Lowest 1 - h / K used (h about 22 km), keeps powf in range. */
#define FCP_ISA_RATIO_MAX 1.2f          /**< Highest 1 - h / K used (h about -8.9 km). */
#define FCP_TS_MIN_K 180.0f             /**< Lowest static temperature used, K (-93 deg C). */
#define FCP_TS_MAX_K 350.0f             /**< Highest static temperature used, K (77 deg C). */
#define FCP_TAT_RECOVERY 0.98f          /**< Air temperature probe recovery factor (probe data, assumed 0.98). */

/* ---- Rotor notch and low-pass filters (IMU, before the cross-lane exchange) ---------------- */

#define FCP_BLADES 4.0f                 /**< Main-rotor blades: notch at the 4/rev blade-passage frequency. */
#define FCP_ROTOR_HZ_100 6.605f         /**< Rotor frequency at 100 % NR (41.5 rad/s), Hz. */
#define FCP_NR_FULL 100.0f              /**< NR of FCP_ROTOR_HZ_100, %. */
#define FCP_NOTCH_NR_MIN 50.0f          /**< Below this NR the notch is bypassed (no rotor vibration to remove), %. */
#define FCP_NOTCH_Q 3.0f                /**< Notch quality factor: -3 dB width f0/3 (8.8 Hz at 26.4 Hz), 2.2 deg lag at 3 Hz. */
#define FCP_ACC_LP_HZ 10.0f             /**< Accelerometer 2nd-order Butterworth low-pass, Hz (navigation only). */
#define FCP_FS_HZ 160.0f                /**< Filter sample rate (FCS frame), Hz. */
#define FCP_NYQ_MARGIN 0.45f            /**< Highest notch frequency as a fraction of the sample rate. */
#define FCP_BW_Q 0.70710678f            /**< Butterworth quality factor 1/sqrt(2). */
#define FCP_EVENT_HOLD FCS_FRAMES(1000u) /**< Frames a one-frame event (filter reset) stays reported, so the 40 Hz fault process sees it (1 s). */
#define FCP_NR_STARTUP FCS_FRAMES(1000u) /**< Frames after start before an invalid rotor speed is reported (1 s). */

/* ---- Engine sensors ------------------------------------------------------------------------- */

#define FCP_TOT_TAU 0.6f                /**< TOT thermocouple time constant cancelled by the lead compensation, s (probe data; the sim assumes 0.6 s +/-3 %). */
#define FCP_TOT_LEAD_F 0.05f            /**< Lead-compensation filter time constant, s (high-frequency gain 12; 0.1 s left the TOT topping loop oscillating +/-15 deg C at hot and high, 0.05 s keeps it within +/-5 deg C). */

/* ---- Pilot inceptors ------------------------------------------------------------------------ */

#define FCP_STICK_LP_HZ 8.0f            /**< Inceptor 2nd-order low-pass, Hz (removes tremor and 4/rev feedthrough above it). */
#define FCP_SPIKE_THR 0.02f             /**< A sample this far from both neighbours, in the same direction, is a spike (10x tremor, 1 % of span), fraction of half-span. */
#define FCP_SPIKE_WINDOW FCS_FRAMES(1000u) /**< Spike-rate window, frames (1 s). */
#define FCP_SPIKE_MAX 8u                /**< More spikes than this in a window: intermittent inceptor sensor. */
#define FCP_STICK_DB 0.05f              /**< Cyclic and pedal dead band, fraction (as guidance STICK_DB). */
#define FCP_STICK_HYST 0.01f            /**< Hysteresis above the dead band to leave the centre (5x tremor). */
#define FCP_DETENT 0.05f                /**< Collective detent half-width around mid lever (as guidance DETENT). */
#define FCP_DETENT_HYST 0.01f           /**< Hysteresis to leave the detent. */
#define FCP_LEVER_MID 0.5f              /**< Collective detent centre. */

/* ---- Push buttons ---------------------------------------------------------------------------- */

#define FCP_BTNS 16u                    /**< Buttons in the button word. */
#define FCP_BTN_LOCKOUT FCS_FRAMES(350u) /**< Frames a button is ignored after an accepted press (covers press and release bounce of a press up to 0.35 s). */
#define FCP_BTN_STUCK FCS_FRAMES(5000u) /**< Frames pressed without a break before the button counts as stuck (5 s). */

/* ---- IMU monitors ---------------------------------------------------------------------------- */

#define FCP_IMU_TEMP_MIN (-40.0f)       /**< Lowest operating IMU temperature, deg C (STIM300 datasheet). */
#define FCP_IMU_TEMP_MAX 85.0f          /**< Highest operating IMU temperature, deg C (STIM300 datasheet). */
#define FCP_IMU_TEMP_PERSIST FCS_FRAMES(1000u) /**< Over-temperature persistence (1 s). */
#define FCP_IMU_STATUS_BAD (HAL_IMU_ST_GYRO_SAT | HAL_IMU_ST_ACC_SAT | HAL_IMU_ST_BIT_FAIL) /**< Status bits that invalidate the IMU data. */
#define FCP_IMU_N 6u                    /**< IMU values: p, q, r, ax, ay, az. */
#define FCP_IMU_ACC0 3u                 /**< Index of the first acceleration. */
#define FCP_MAG_N 3u                    /**< Magnetometer values: bx, by, bz. */
#define FCP_INC_N 4u                    /**< Inceptors: lon, lat, coll, ped. */
#define FCP_IMU_STUCK FCS_FRAMES(100u)  /**< Identical raw IMU frames, while the vote changes, that mean a frozen IMU (100 ms). */
#define FCP_MAG_STUCK FCS_FRAMES(1000u) /**< Identical raw magnetometer frames, while the vote changes, that mean a frozen sensor (1 s, 50 samples). */
#define FCP_MOVE_RATE 1.0e-4f           /**< Voted rate change per frame that counts as motion, rad/s (above filter rounding, below sensor noise). */
#define FCP_MOVE_ACC 1.0e-3f            /**< Voted acceleration change per frame that counts as motion, m/s^2. */
#define FCP_MOVE_MAG 1.0f               /**< Voted field change per frame that counts as motion, nT (below the 6.7 nT resolution). */

/* ---- Raw air data ---------------------------------------------------------------------------- */

#define FCP_PS_MIN 10000.0f             /**< Lowest plausible static pressure, Pa (above 16 km). */
#define FCP_PS_MAX 110000.0f            /**< Highest plausible static pressure, Pa. */
#define FCP_QC_MIN (-500.0f)            /**< Lowest plausible impact pressure, Pa (negative: noise and gusts at rest). */
#define FCP_QC_MAX 20000.0f             /**< Highest plausible impact pressure, Pa (about 175 m/s). */
#define FCP_PRESS_PERSIST FCS_FRAMES(100u) /**< Pressure out-of-range persistence (100 ms). */
#define FCP_RATE_TAU 0.5f               /**< Pressure vertical-speed filter time constant, s. */
#define FCP_TAT_MIN (-70.0f)            /**< Lowest plausible air temperature probe reading, deg C. */
#define FCP_TAT_MAX 100.0f              /**< Highest plausible air temperature probe reading, deg C. */
#define FCP_HEAT_MIN_A 1.0f             /**< Probe heater current below which the heater has failed, A (nominal 4 A pitot, 2 A TAT). */
#define FCP_HEAT_PERSIST FCS_FRAMES(2000u) /**< Heater-current persistence (2 s). */

/* ---- Magnetometer ---------------------------------------------------------------------------- */

#define FCP_MAG_F_NOM 49500.0f          /**< Expected field strength at the operating area, nT (WMM2025 at 52 N 5 E). */
#define FCP_MAG_F_TOL 0.3f              /**< Allowed field-strength deviation, fraction. */
#define FCP_MAG_RANGE_PERSIST FCS_FRAMES(1000u) /**< Field-strength persistence (1 s). */

/* ---- Cross-lane monitor tuning for noise tolerance (fcs_vote.c) ------------------------------ */

#define FCP_RADALT_THR_K 0.06f          /**< Radar-altimeter miscompare threshold growth with height (2 x 3 sigma of 0.5 % scale error, high level), fraction. */
#define FCP_AIR_LOWSPEED 15.0f          /**< Below this voted airspeed the airspeed and pressure vertical-speed miscompares are not counted (rotor downwash), m/s. */
#define FCP_MAG_THR 4000.0f             /**< Magnetometer miscompare threshold per axis, nT (above 3.5 sigma of the lane-to-lane difference at level high: residual soft iron 1.5 % of 49.5 uT and hard iron 150 nT per lane and axis give 1.1 uT; 1.5 uT failed healthy sensors at level high). */
#define FCP_TAT_THR 5.0f                /**< Air temperature probe miscompare threshold, deg C. */
#define FCP_TAT_PERSIST FCS_FRAMES(10000u) /**< Air temperature probe miscompare persistence (10 s). */

/** Persistence of a sensor's invalid indication before it is reported, frames, by sensor group:
 *  IMU, AHRS 100 ms; air data 0.5 s; radar altimeter 2 s (dropouts at the range limit and in
 *  steep bank); GNSS 5 s (short outages); inceptors, rotor speed, LVDTs 100 ms; engines 0.5 s;
 *  magnetometer 1 s. The data are excluded from the vote at once. */
#define FCP_INVALID_PERSIST { FCS_FRAMES(100u), FCS_FRAMES(100u), FCS_FRAMES(500u), FCS_FRAMES(2000u), \
                              FCS_FRAMES(5000u), FCS_FRAMES(100u), FCS_FRAMES(100u), FCS_FRAMES(500u), \
                              FCS_FRAMES(500u), FCS_FRAMES(100u), FCS_FRAMES(1000u) }

/* ---- Engine exceedance persistence (P1, fcs_engine.c) ---------------------------------------- */

#define FCP_ENG_TOT_PERSIST FCS_HALF_FRAMES(1000u) /**< TOT above the limit for 1 s (thermocouple noise and lag), monitor frames. */
#define FCP_ENG_TQ_PERSIST FCS_HALF_FRAMES(500u)   /**< Torque above the limit for 0.5 s, monitor frames. */
#define FCP_ENG_N1_PERSIST FCS_HALF_FRAMES(500u)   /**< N1 above the limit for 0.5 s, monitor frames. */

#endif /* FCS_FILTER_PARAMS_H */
