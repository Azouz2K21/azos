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
 */
#ifndef SIM_NOISE_PARAMS_H
#define SIM_NOISE_PARAMS_H

/* ---- Mathematical and physical constants ---------------------------------------------------- */

#define NZP_PI 3.14159265358979323846          /**< pi. */
#define NZP_D2R (NZP_PI / 180.0)               /**< Degrees to radians. */
#define NZP_G 9.80665                          /**< Standard gravity, m/s^2 (ISO 80000-3). */
#define NZP_RHO0 1.225                         /**< ISA sea-level density, kg/m^3 (ICAO Doc 7488). */
#define NZP_ISA_T0_K 288.15                    /**< ISA sea-level temperature, K (ICAO Doc 7488). */
#define NZP_C_TO_K 273.15                      /**< Celsius to kelvin offset, K. */
#define NZP_FT 0.3048                          /**< Foot, m. */
#define NZP_KT 0.514444                        /**< Knot, m/s. */
#define NZP_MG (1.0e-3 * NZP_G)                /**< Milli-g, m/s^2. */
#define NZP_PER_HOUR (1.0 / 3600.0)            /**< Per hour to per second. */
#define NZP_SQRT_HOUR 60.0                     /**< sqrt(3600 s): unit/sqrt(h) to unit/sqrt(s). */
#define NZP_UNIFORM_SPAN 2.0                   /**< U(0,1) to U(-1,1): 2u - 1. */
#define NZP_UNIFORM_SHIFT 1.0                  /**< U(0,1) to U(-1,1): 2u - 1. */

/* ---- Simulation rates and settings ---------------------------------------------------------- */

#define NZP_STEP_HZ 1600.0                     /**< Simulator step (AZOS tick), Hz (sim/world.h). */
#define NZP_SEED_DEFAULT 1u                    /**< Default noise seed (any value is allowed). */
#define NZP_SEED_TAG_UNIT 0x554E4954u          /**< Seed stream tag: unit constants ("UNIT"). */
#define NZP_SEED_TAG_RUN 0x52554E30u           /**< Seed stream tag: run-time noise ("RUN0"). */
#define NZP_SEED_TAG_COMMON 0x434F4D4Du        /**< Seed stream tag: shared environment ("COMM"). */
#define NZP_IMU_SLOW_DT 0.01                   /**< Update period of the IMU bias processes, s. */
#define NZP_SCALE_MAX 10.0                     /**< Largest per-sensor scale accepted by "noise". */
/** Level "high": multiplier on white noise and random processes. Assumed harsh environment. */
#define NZP_HIGH_RANDOM 2.5
/** Level "high": multiplier on environmental disturbances (vibration, downwash, multipath,
 *  EMI, tremor, dropout and outage rates). Assumed. */
#define NZP_HIGH_ENV 2.0
/** Level "high": multiplier on calibration constants (biases, scale factors, misalignment,
 *  offsets): units at the edge of their specification. Assumed. */
#define NZP_HIGH_CAL 1.5

/* ---- Avionics bay thermal model (assumed) --------------------------------------------------- */

#define NZP_THERMAL_DT 1.0                     /**< Thermal model update period, s. */
#define NZP_BAY_RISE_C 22.0                    /**< Powered bay temperature above OAT, deg C (assumed). */
#define NZP_BAY_RISE_SPREAD_C 4.0              /**< Lane-to-lane spread of the rise (uniform +/-), deg C. */
#define NZP_BAY_TAU 900.0                      /**< Bay thermal time constant, s (assumed). */
#define NZP_IMU_SELF_HEAT_C 8.0                /**< IMU internal rise above the bay, deg C (assumed). */
#define NZP_IMU_TAU 300.0                      /**< IMU thermal time constant, s (assumed). */
#define NZP_T_CAL_C 25.0                       /**< Calibration reference temperature, deg C. */

/* ---- IMU: Safran Sensonor STIM300 (datasheet TS1524) ---------------------------------------- */

#define NZP_IMU_FILTER_HZ 66.0                 /**< Internal -3 dB filter, Hz (STIM300 option 16..262 Hz). */
#define NZP_GYRO_ARW (0.15 * NZP_D2R / NZP_SQRT_HOUR)        /**< ARW 0.15 deg/sqrt(h) (datasheet), rad/sqrt(s). */
#define NZP_GYRO_BI (0.3 * NZP_D2R * NZP_PER_HOUR)           /**< Bias instability 0.3 deg/h (datasheet), rad/s. */
#define NZP_GYRO_BI_TAU 300.0                  /**< Correlation time of the bias-instability process, s (assumed). */
#define NZP_GYRO_RRW (0.02 * NZP_D2R * NZP_PER_HOUR / NZP_SQRT_HOUR) /**< Rate random walk 0.02 deg/h/sqrt(h) (assumed), rad/s/sqrt(s). */
#define NZP_GYRO_TURNON (5.0 * NZP_D2R * NZP_PER_HOUR)       /**< Turn-on bias 1 sigma 5 deg/h (assumed), rad/s. */
#define NZP_GYRO_TC (0.1 * NZP_D2R * NZP_PER_HOUR)           /**< Residual bias tempco 1 sigma 0.1 deg/h/K (assumed, within the +/-10 deg/h rms gradient spec), rad/s/K. */
#define NZP_GYRO_SF 500.0e-6                   /**< Scale-factor accuracy +/-500 ppm (datasheet), bound. */
#define NZP_GYRO_MIS 1.0e-3                    /**< Misalignment +/-1 mrad (datasheet), bound, rad. */
#define NZP_GYRO_RANGE (400.0 * NZP_D2R)       /**< Input range +/-400 deg/s (datasheet), rad/s. */
#define NZP_GYRO_LSB (0.22 * NZP_D2R * NZP_PER_HOUR)         /**< Output resolution 0.22 deg/h (datasheet), rad/s. */
#define NZP_ACC_VRW (0.07 / NZP_SQRT_HOUR)     /**< VRW 0.07 m/s/sqrt(h) (datasheet), m/s/sqrt(s). */
#define NZP_ACC_BI (0.05 * NZP_MG)             /**< Bias instability 0.05 mg (datasheet), m/s^2. */
#define NZP_ACC_BI_TAU 300.0                   /**< Correlation time of the accelerometer bias process, s (assumed). */
#define NZP_ACC_TURNON (0.75 * NZP_MG)         /**< Turn-on bias 1 sigma 0.75 mg (assumed, within the +/-2 mg rms gradient spec), m/s^2. */
#define NZP_ACC_TC (0.02 * NZP_MG)             /**< Residual bias tempco 1 sigma 0.02 mg/K (assumed), m/s^2/K. */
#define NZP_ACC_SF 300.0e-6                    /**< Scale-factor error bound 300 ppm (assumed), fraction. */
#define NZP_ACC_MIS 1.0e-3                     /**< Misalignment +/-1 mrad (datasheet), bound, rad. */
#define NZP_ACC_RANGE (10.0 * NZP_G)           /**< Input range +/-10 g (STIM300 10 g variant), m/s^2. */
#define NZP_ACC_LSB (2.0e-6 * NZP_G)           /**< Output resolution about 2 micro-g (assumed from 24-bit output), m/s^2. */
#define NZP_ALLAN_GM_PEAK 0.62                 /**< Peak Allan deviation of a Gauss-Markov process / its sigma (IEEE Std 952 Annex C). */

/* ---- Rotor vibration environment (assumed light-twin levels, see docs) ---------------------- */

#define NZP_BLADES 4.0                         /**< Main-rotor blades: dominant vibration at 4/rev. */
#define NZP_HARM2 2.0                          /**< Second blade-passage harmonic (8/rev) multiple of N/rev. */
#define NZP_VIB_POINTS 10                      /**< Points of the 4/rev level table. */
/** True airspeed of the 4/rev level table, m/s. */
#define NZP_VIB_SPEEDS { 0.0, 5.0, 10.0, 15.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0 }
/** 4/rev vertical acceleration amplitude at the IMU, g: hover, transition peak near 15 m/s,
 *  minimum in cruise, rising at high speed (shape typical of helicopter vibration surveys;
 *  levels assumed, of the order of the 0.1 g crew-station criteria of ADS-27A-SP). */
#define NZP_VIB_LEVELS { 0.05, 0.07, 0.10, 0.12, 0.10, 0.05, 0.04, 0.05, 0.07, 0.10 }
#define NZP_VIB_GROUND_G 0.03                  /**< 4/rev level on the skids at 100 % NR, g (assumed). */
#define NZP_VIB_NR_MIN 20.0                    /**< No rotor vibration below this NR, % (assumed). */
#define NZP_VIB_NR_REF 100.0                   /**< Reference NR of the table, %. */
#define NZP_VIB_X_RATIO 0.35                   /**< Longitudinal / vertical 4/rev amplitude (assumed). */
#define NZP_VIB_Y_RATIO 0.45                   /**< Lateral / vertical 4/rev amplitude (assumed). */
#define NZP_VIB_X_PHASE (40.0 * NZP_D2R)       /**< Longitudinal phase relative to vertical, rad (assumed). */
#define NZP_VIB_Y_PHASE (-70.0 * NZP_D2R)      /**< Lateral phase relative to vertical, rad (assumed). */
#define NZP_VIB_8REV_RATIO 0.3                 /**< 8/rev / 4/rev amplitude (assumed). */
#define NZP_VIB_1REV_Y_G 0.015                 /**< 1/rev lateral (rotor imbalance after track and balance, ~0.2 in/s), g (assumed). */
#define NZP_VIB_1REV_Z_G 0.007                 /**< 1/rev vertical, g (assumed). */
#define NZP_VIB_ANG_REF_G 0.08                 /**< 4/rev level at which the angular amplitudes below apply, g. */
#define NZP_VIB_ANG_PQ (0.25 * NZP_D2R)        /**< 4/rev roll and pitch rate amplitude, rad/s (assumed). */
#define NZP_VIB_ANG_R (0.08 * NZP_D2R)         /**< 4/rev yaw rate amplitude, rad/s (assumed). */
#define NZP_VIB_MOD_SIGMA 0.15                 /**< Relative amplitude modulation (beating), 1 sigma (assumed). */
#define NZP_VIB_MOD_TAU 2.0                    /**< Modulation correlation time, s (assumed). */
#define NZP_MOUNT_GAIN_SPREAD 0.15             /**< Lane IMU mount transmissibility spread (uniform +/-), fraction (assumed). */
#define NZP_MOUNT_PHASE_SPREAD (15.0 * NZP_D2R) /**< Lane IMU mount phase spread at 4/rev (uniform +/-), rad (assumed). */

/* ---- AHRS (assumed certified-AHRS class) ----------------------------------------------------- */

#define NZP_AHRS_HZ 100.0                      /**< Output rate, Hz (ARINC 429 attitude, assumed). */
#define NZP_AHRS_LEVEL (0.15 * NZP_D2R)        /**< Levelling error per power-on, 1 sigma, rad (accel bias / g + mounting). */
#define NZP_AHRS_GM (0.05 * NZP_D2R)           /**< Slow attitude wander, 1 sigma, rad (assumed). */
#define NZP_AHRS_GM_TAU 60.0                   /**< Wander correlation time, s (assumed). */
#define NZP_AHRS_DYN_K 0.05                    /**< Erection error per unit horizontal accel/g, rad/rad (assumed). */
#define NZP_AHRS_DYN_SPREAD 0.3                /**< Lane spread of the erection gain (uniform +/-), fraction. */
#define NZP_AHRS_DYN_TAU 30.0                  /**< Erection time constant, s (assumed). */
#define NZP_AHRS_ACC_TAU 1.0                   /**< Smoothing of the horizontal acceleration, s (assumed). */
#define NZP_AHRS_WHITE (0.01 * NZP_D2R)        /**< Attitude output noise, 1 sigma, rad (assumed). */
#define NZP_AHRS_DEV_A (0.3 * NZP_D2R)         /**< Residual compass deviation, constant term, 1 sigma, rad (assumed). */
#define NZP_AHRS_DEV_BC (0.4 * NZP_D2R)        /**< Residual compass deviation, one-cycle terms, 1 sigma, rad (assumed). */
#define NZP_AHRS_MAG_GM (0.3 * NZP_D2R)        /**< Magnetic disturbance, 1 sigma, rad (assumed). */
#define NZP_AHRS_MAG_TAU 20.0                  /**< Magnetic disturbance correlation time, s (assumed). */
#define NZP_AHRS_HDG_WHITE (0.02 * NZP_D2R)    /**< Heading output noise, 1 sigma, rad (assumed). */
#define NZP_AHRS_LSB (180.0 / 32768.0 * NZP_D2R) /**< ARINC 429 BNR attitude resolution (15 bits for 180 deg), rad. */

/* ---- Air data computer outputs (lane rate of the raw pitot-static data) -------------------- */

#define NZP_AIR_HZ 32.0                        /**< Output rate of the pressure and temperature words, Hz (ARINC 429 class, assumed). */
#define NZP_HALF 0.5                           /**< Dynamic pressure q = 1/2 rho V^2. */
#define NZP_AIR_HO_V 120.0                     /**< "fault air hardover": airspeed read, m/s (as the original model). */
#define NZP_AIR_HO_DH 2000.0                   /**< "fault air hardover": altitude error, m (as the original model). */

/* ---- Radar altimeter (assumed low-range radio altimeter, ED-30 / DO-155 class) -------------- */

#define NZP_RA_HZ 50.0                         /**< Output rate, Hz (assumed). */
#define NZP_RA_SKID 1.534                      /**< Antenna height above the skids (same as sim/world.c SKID_HEIGHT), m. */
#define NZP_RA_COS_MIN 0.3                     /**< Smallest cos(phi) cos(theta) of the slant-range model. */
#define NZP_RA_SF 0.005                        /**< Scale error per unit, 1 sigma, fraction (assumed: 2 % at 3 sigma class). */
#define NZP_RA_OFFSET 0.1                      /**< Zero offset per unit, 1 sigma, m (assumed). */
#define NZP_RA_WHITE0 0.05                     /**< Noise at zero height, 1 sigma, m (assumed). */
#define NZP_RA_WHITE_K 0.004                   /**< Noise growth with height, 1 sigma, fraction of height (assumed). */
#define NZP_RA_LSB (0.125 * NZP_FT)            /**< Radio-height resolution 0.125 ft (ARINC 429 label 164), m. */
#define NZP_RA_MAX 762.0                       /**< Maximum range 2500 ft, m. */
#define NZP_RA_DROP_H 600.0                    /**< Dropouts start this far up the range, m (assumed). */
#define NZP_RA_ATT_MAX (40.0 * NZP_D2R)        /**< No track beyond this bank or pitch, rad (assumed). */
#define NZP_RA_DROP_ATT (25.0 * NZP_D2R)       /**< Dropouts start at this bank or pitch, rad (assumed). */
#define NZP_RA_DROP_RATE 2.0                   /**< Dropout rate at the edge of the envelope, 1/s (assumed). */
#define NZP_RA_DROP_MIN 0.1                    /**< Shortest dropout, s (assumed). */
#define NZP_RA_DROP_MAX 0.6                    /**< Longest dropout, s (assumed). */

/* ---- GNSS (u-blox NEO-M8 class receiver; velocity accuracy 0.05 m/s per datasheet) ---------- */

#define NZP_GNSS_EPOCH 0.1                     /**< Navigation epoch 10 Hz, s (datasheet maximum update rate). */
#define NZP_GNSS_COMMON_H 1.0                  /**< Common-mode horizontal error (atmosphere, ephemeris), 1 sigma per axis, m (assumed; 2.5 m CEP class). */
#define NZP_GNSS_COMMON_V 2.0                  /**< Common-mode vertical error, 1 sigma, m (assumed). */
#define NZP_GNSS_COMMON_TAU 300.0              /**< Common-mode correlation time, s (assumed). */
#define NZP_GNSS_RX_H 0.4                      /**< Receiver horizontal error, 1 sigma per axis, m (assumed). */
#define NZP_GNSS_RX_V 0.8                      /**< Receiver vertical error, 1 sigma, m (assumed). */
#define NZP_GNSS_RX_TAU 30.0                   /**< Receiver error correlation time, s (assumed). */
#define NZP_GNSS_WHITE_H 0.1                   /**< Epoch-to-epoch horizontal noise, 1 sigma, m (assumed). */
#define NZP_GNSS_WHITE_V 0.2                   /**< Epoch-to-epoch vertical noise, 1 sigma, m (assumed). */
#define NZP_GNSS_VEL_H 0.05                    /**< Horizontal velocity noise, 1 sigma, m/s (datasheet 0.05 m/s). */
#define NZP_GNSS_VEL_V 0.1                     /**< Vertical velocity noise, 1 sigma, m/s (assumed 2 x horizontal). */
#define NZP_GNSS_MP_HEIGHT 20.0                /**< Ground multipath below this height, m (assumed). */
#define NZP_GNSS_MP_H 1.0                      /**< Multipath horizontal error at the ground, 1 sigma, m (assumed). */
#define NZP_GNSS_MP_V 1.5                      /**< Multipath vertical error at the ground, 1 sigma, m (assumed). */
#define NZP_GNSS_MP_TAU 5.0                    /**< Multipath correlation time, s (assumed). */
#define NZP_GNSS_MP_VEL 0.1                    /**< Multipath velocity noise at the ground, 1 sigma, m/s (assumed). */
#define NZP_GNSS_LAT_MIN 0.030                 /**< Shortest output latency after the epoch, s (assumed). */
#define NZP_GNSS_LAT_MAX 0.080                 /**< Longest output latency after the epoch, s (assumed). */
#define NZP_GNSS_OUTAGE_MEAN 900.0             /**< Mean time between outages per receiver, s (assumed). */
#define NZP_GNSS_OUTAGE_MIN 0.5                /**< Shortest outage, s (assumed). */
#define NZP_GNSS_OUTAGE_MAX 3.0                /**< Longest outage, s (assumed). */
#define NZP_GNSS_POS_LSB 0.01                  /**< Position resolution, m (assumed). */

/* ---- Engine and rotor sensors (assumed FADEC-class channels) -------------------------------- */

#define NZP_ENG_HZ 50.0                        /**< Engine data rate, Hz (assumed). */
#define NZP_N1_WHITE 0.03                      /**< N1 pickup jitter, 1 sigma, % (assumed). */
#define NZP_N1_LSB 0.01                        /**< N1 resolution, %. */
#define NZP_TOT_TAU 0.6                        /**< TOT thermocouple time constant, s (assumed, exposed junction in hot gas). */
#define NZP_TOT_TAU_SPREAD 0.03                /**< Lane spread of the time constant (uniform +/-), fraction. */
#define NZP_TOT_CAL 0.0025                     /**< Thermocouple calibration error, 1 sigma, fraction of reading (ASTM E230 type K standard limits 0.75 % at 3 sigma). */
#define NZP_TOT_CJC 0.5                        /**< Cold-junction compensation error, 1 sigma, deg C (assumed). */
#define NZP_TOT_CJC_TC 0.02                    /**< Cold-junction error per kelvin of bay temperature from calibration, deg C/K (assumed). */
#define NZP_TOT_WHITE 0.5                      /**< TOT noise, 1 sigma, deg C (assumed). */
#define NZP_TOT_LSB 0.25                       /**< TOT resolution, deg C. */
#define NZP_TQ_WHITE 0.3                       /**< Torque noise, 1 sigma, % (assumed). */
#define NZP_TQ_OFFSET 0.3                      /**< Torque offset per channel, 1 sigma, % (assumed). */
#define NZP_TQ_LSB 0.1                         /**< Torque resolution, %. */
#define NZP_OIL_WHITE 0.02                     /**< Oil pressure noise, 1 sigma, bar (assumed). */
#define NZP_OIL_LSB 0.01                       /**< Oil pressure resolution, bar. */
#define NZP_NR_WHITE 0.015                     /**< Rotor speed pickup jitter, 1 sigma, % (assumed). */
#define NZP_NR_LSB 0.01                        /**< Rotor speed resolution, %. */

/* ---- Servo LVDTs (owned by the actuator/MCE package: simple model kept, as before) ----------- */

#define NZP_LVDT_WHITE 0.001                   /**< Position noise, 1 sigma, position units (unchanged from the original model). */

/* ---- Pitot-static system (raw pressures; assumed resonant-silicon transducers) -------------- */

#define NZP_P0 101325.0                        /**< ISA sea-level pressure, Pa (ICAO Doc 7488). */
#define NZP_GAMMA 1.4                          /**< Ratio of specific heats of air. */
#define NZP_R_AIR 287.05287                    /**< Specific gas constant of dry air, J/(kg K) (ICAO Doc 7488). */
#define NZP_ST_A 0.2                           /**< Saint-Venant: (gamma - 1) / 2. */
#define NZP_ST_E 3.5                           /**< Saint-Venant: gamma / (gamma - 1). */
#define NZP_PS_BIAS 6.0                        /**< Static transducer bias, 1 sigma, Pa (about 0.5 m; TERPS class 0.01 % FS of 1.3 bar = 13 Pa). */
#define NZP_PS_TC 0.25                         /**< Static transducer bias tempco, 1 sigma, Pa/K (assumed). */
#define NZP_PS_WHITE 0.25                      /**< Static pressure noise, 1 sigma, Pa (assumed). */
#define NZP_P_LSB 0.1                          /**< Pressure resolution, Pa (assumed 24-bit digital transducer). */
#define NZP_PS_LAG 0.25                        /**< Static line pneumatic lag, s (assumed). */
#define NZP_PS_LAG_SPREAD 0.05                 /**< Lane spread of the static lag (uniform +/-), s. */
#define NZP_PT_LAG 0.1                         /**< Pitot line pneumatic lag, s (assumed). */
#define NZP_PS_PE 0.01                         /**< Static-source position error, 1 sigma, fraction of impact pressure (assumed). */
#define NZP_PS_BETA 0.05                       /**< Residual static error per radian of sideslip of a cross-plumbed left/right port pair (port asymmetry), 1 sigma, fraction of impact pressure (assumed; a single side port is about 0.3). */
#define NZP_DP_WHITE 1.5                       /**< Impact-pressure noise, 1 sigma, Pa (assumed). */
#define NZP_DP_OFFSET 2.0                      /**< Impact-pressure zero offset, 1 sigma, Pa (assumed). */
#define NZP_PITOT_PE 0.01                      /**< Pitot airspeed position error, 1 sigma, fraction (assumed). */
#define NZP_DW_SPEED 15.0                      /**< Rotor downwash affects the pitot-static system below this airspeed, m/s (about 30 kt, assumed). */
#define NZP_DW_NR 50.0                         /**< Downwash present above this NR, % (assumed). */
#define NZP_DW_PS_BIAS 18.0                    /**< Hover static error per port, 1 sigma, Pa (about 1.5 m, assumed). */
#define NZP_DW_PS_GM 7.0                       /**< Hover static fluctuation, 1 sigma, Pa (about 0.6 m, assumed). */
#define NZP_DW_PS_TAU 1.5                      /**< Hover static fluctuation correlation time, s (assumed). */
#define NZP_DW_V_BIAS 2.0                      /**< Hover pitot error per probe, 1 sigma, m/s (assumed). */
#define NZP_DW_V_GM 3.0                        /**< Hover pitot fluctuation, 1 sigma, m/s (assumed). */
#define NZP_DW_V_TAU 0.5                       /**< Hover pitot fluctuation correlation time, s (assumed). */
#define NZP_PITOT_HEAT_A 4.0                   /**< Pitot heater current, A (assumed 28 V, about 110 W). */
#define NZP_HEAT_WHITE_A 0.05                  /**< Heater current measurement noise, 1 sigma, A (assumed). */
#define NZP_ICE_SAT_C 5.0                      /**< Icing possible below this static air temperature, deg C. */
#define NZP_ICE_RAIN 0.05                      /**< Rain intensity (0..1) counted as visible moisture. */
#define NZP_ICE_CLOUD 0.5                      /**< Cloud cover (0..1) counted as visible moisture inside the cloud. */
#define NZP_ICE_RATE (1.0 / 60.0)              /**< Ice growth on an unheated probe, fraction of full blockage per s (assumed). */
#define NZP_ICE_MELT (1.0 / 20.0)              /**< Ice loss when heated or out of icing, fraction per s (assumed). */
#define NZP_BLOCK_TAU 2.0                      /**< Leak time constant of a blocked line with the drain open, s (assumed). */
#define NZP_WATER_LAG 2.0                      /**< Pitot line lag with water in the line, s (assumed). */
#define NZP_WATER_GM 50.0                      /**< Water-in-line pressure disturbance, 1 sigma, Pa (assumed). */
#define NZP_WATER_TAU 5.0                      /**< Water-in-line disturbance correlation time, s (assumed). */

/* ---- Air temperature probe (assumed heated platinum-RTD total air temperature probe) -------- */

#define NZP_TAT_RECOVERY 0.98                  /**< Recovery factor (assumed; heated TAT probes about 0.97-1.0). */
#define NZP_TAT_DHE_C 1.0                      /**< De-icing heater error at zero speed, deg C (assumed). */
#define NZP_TAT_DHE_MACH 0.3                   /**< Mach number at which the heater error has vanished (assumed). */
#define NZP_TAT_CAL 0.1                        /**< RTD calibration error, 1 sigma, deg C (IEC 60751 class A: 0.15 + 0.002 |T| at 3 sigma). */
#define NZP_TAT_WHITE 0.05                     /**< TAT noise, 1 sigma, deg C (assumed). */
#define NZP_TAT_LAG 2.0                        /**< Probe time constant, s (assumed). */
#define NZP_TAT_LSB 0.25                       /**< TAT resolution 0.25 deg C (ARINC 429 label 211). */
#define NZP_TAT_HEAT_A 2.0                     /**< TAT probe heater current, A (assumed). */
#define NZP_TAT_OPEN_C 500.0                   /**< Reading of an open-circuit RTD (input clamps high), deg C (assumed). */
#define NZP_TAT_ICE_C 0.0                      /**< An iced probe reads the ice temperature, deg C. */

/* ---- Magnetometer and Earth field ------------------------------------------------------------ */

/* Earth field at the default simulator origin (52.0 N, 5.0 E, groundstation/js/geo.js), from the
 * World Magnetic Model WMM2025 (NOAA/NCEI and BGS, public domain), epoch 2026.9, sea level.
 * Reduced-order model: the field is taken as constant over the few-km flying area. */
#define NZP_MAG_DECL (2.6 * NZP_D2R)           /**< Declination, rad (east positive), WMM2025 at the origin. */
#define NZP_MAG_INCL (67.6 * NZP_D2R)          /**< Inclination, rad (down positive), WMM2025 at the origin. */
#define NZP_MAG_F 49500.0                      /**< Total intensity, nT, WMM2025 at the origin. */
#define NZP_MAG_HARD 100.0                     /**< Residual hard iron after compensation, 1 sigma per axis, nT (assumed). */
#define NZP_MAG_SOFT 0.01                      /**< Residual soft iron after compensation, 1 sigma per term, fraction (assumed). */
#define NZP_MAG_ELEC 50.0                      /**< Disturbance from electrical loads, 1 sigma per axis, nT (assumed). */
#define NZP_MAG_ELEC_TAU 10.0                  /**< Electrical disturbance correlation time, s (assumed). */
#define NZP_MAG_HEATER_NT 30.0                 /**< Field of the pitot heater current at the sensor, nT per A along z (assumed). */
#define NZP_MAG_ROTOR 30.0                     /**< 1/rev rotor disturbance, amplitude, nT (assumed). */
#define NZP_MAG_WHITE 5.0                      /**< Sensor noise, 1 sigma, nT (Honeywell HMR2300 class). */
#define NZP_MAG_LSB 6.7                        /**< Resolution 67 micro-gauss, nT (HMR2300 datasheet). */
#define NZP_MAG_HZ 50.0                        /**< Output rate, Hz (assumed). */
#define NZP_MAG_BIAS_FAULT 5000.0              /**< "fault mag bias": a magnetised part near the sensor, nT (assumed). */

/* ---- IMU temperature, status and self-test --------------------------------------------------- */

#define NZP_IMU_TEMP_MAX 85.0                  /**< Upper operating temperature, deg C (STIM300 datasheet). */
#define NZP_IMU_TEMP_MIN -40.0                 /**< Lower operating temperature, deg C (STIM300 datasheet). */
#define NZP_IMU_OVERTEMP_RATE 0.5              /**< Temperature ramp of the over-temperature fault, deg C/s (assumed). */
#define NZP_IMU_TEMP_LSB 0.01                  /**< Temperature resolution, deg C. */

/* ---- Pilot inceptors (assumed 5 kOhm potentiometers, 12-bit ADC) ---------------------------- */

#define NZP_INC_R 5000.0                       /**< Potentiometer resistance, ohm (assumed). */
#define NZP_INC_BW 157.0                       /**< Noise bandwidth of the 100 Hz RC input filter (pi/2 x 100 Hz), Hz. */
#define NZP_INC_VEXC 10.0                      /**< Potentiometer excitation, V (assumed). */
#define NZP_INC_BITS 12.0                      /**< ADC resolution, bits. */
#define NZP_INC_ADC_NOISE 0.5                  /**< ADC input noise, 1 sigma, LSB (typical 12-bit SAR). */
#define NZP_INC_REF_NOISE 10.0e-6              /**< ADC reference noise, 1 sigma, fraction of reading (assumed). */
#define NZP_INC_OFFSET 0.003                   /**< Rigging offset per lane, 1 sigma, fraction of span (assumed). */
#define NZP_INC_EMI_RATE 0.02                  /**< EMI spike rate per channel, 1/s (assumed). */
#define NZP_INC_EMI_MIN 0.01                   /**< Smallest spike, fraction of span (assumed). */
#define NZP_INC_EMI_MAX 0.05                   /**< Largest spike, fraction of span (assumed). */
#define NZP_INC_EMI_LEN (1.0 / 160.0)          /**< Spike duration: one FCS sample (6.25 ms), s. */
#define NZP_TREMOR_HZ 10.0                     /**< Physiological tremor centre frequency, Hz (8-12 Hz band, Elble and Koller 1990). */
#define NZP_TREMOR_HZ_SIGMA 0.7                /**< Tremor frequency wander, 1 sigma, Hz (assumed). */
#define NZP_TREMOR_HZ_TAU 3.0                  /**< Tremor frequency correlation time, s (assumed). */
#define NZP_TREMOR_HZ_MIN 8.0                  /**< Tremor band lower edge, Hz. */
#define NZP_TREMOR_HZ_MAX 12.0                 /**< Tremor band upper edge, Hz. */
#define NZP_TREMOR_CYCLIC 0.002                /**< Tremor at the cyclic, amplitude, fraction of half-span (assumed). */
#define NZP_TREMOR_PEDAL 0.001                 /**< Tremor at the pedals, amplitude (assumed). */
#define NZP_TREMOR_COLL 0.0005                 /**< Tremor at the collective, amplitude (assumed). */
#define NZP_TREMOR_MOD_SIGMA 0.5               /**< Tremor amplitude modulation, 1 sigma, fraction (assumed). */
#define NZP_TREMOR_MOD_TAU 1.0                 /**< Tremor amplitude modulation correlation time, s (assumed). */
#define NZP_TREMOR_LAT_PHASE (NZP_PI / 3.0)    /**< Phase of the lateral tremor relative to longitudinal, rad (assumed). */
#define NZP_BIODYN 0.0015                      /**< 4/rev biodynamic feedthrough at the cyclic at NZP_VIB_ANG_REF_G, amplitude (assumed). */

/* ---- Cockpit push buttons (switch bounce: J. Ganssle, "A Guide to Debouncing", 2008) -------- */

#define NZP_BTN_SKEW 0.001                     /**< Largest make-time skew between the poles of one button, s (assumed). */
#define NZP_BTN_BOUNCE_MIN_N 1                 /**< Fewest extra make edges on press. */
#define NZP_BTN_BOUNCE_MAX_N 4                 /**< Most extra make edges on press. */
#define NZP_BTN_BOUNCE_T0 0.0003               /**< Earliest bounce edge after the make, s. */
#define NZP_BTN_BOUNCE_T1 0.008                /**< Latest bounce edge after the make, s (Ganssle: bounce mostly < 10 ms). */
#define NZP_BTN_HOLD_MIN 0.08                  /**< Shortest press, s (assumed). */
#define NZP_BTN_HOLD_MAX 0.25                  /**< Longest press, s (assumed). */
#define NZP_BTN_RELEASE_P 0.5                  /**< Probability of re-make edges on release (assumed). */
#define NZP_BTN_RELEASE_MAX_N 2                /**< Most re-make edges on release. */
#define NZP_BTN_RELEASE_T1 0.003               /**< Latest re-make edge after the release, s (assumed). */

/* ---- Hydraulic pressure and bus voltage ------------------------------------------------------ */

#define NZP_HYD_WHITE 0.5                      /**< Pressure transducer noise, 1 sigma, bar (assumed 0.2 % of 250 bar FS). */
#define NZP_HYD_OFFSET 1.0                     /**< Pressure transducer offset, 1 sigma, bar (assumed). */
#define NZP_BUS_V 28.0                         /**< Nominal DC bus voltage, V (MIL-STD-704). */
#define NZP_BUS_WHITE 0.05                     /**< Bus voltage measurement noise, 1 sigma, V (assumed). */
#define NZP_BUS_OFFSET 0.1                     /**< Bus voltage measurement offset, 1 sigma, V (assumed). */

#endif /* SIM_NOISE_PARAMS_H */
