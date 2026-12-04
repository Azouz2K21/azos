/**
 * @file sensors.h
 * @brief Sensor error models: what each lane's sensors read, given the aircraft truth.
 *
 * Models (parameters and sources in sim/noise_params.h, description in
 * docs/design/noise-models.md): IMU (white noise, bias instability, rate random walk, turn-on
 * bias, temperature, scale factor, misalignment, saturation, quantisation, internal
 * anti-aliasing filter, rotor vibration, temperature, status word and self-test), AHRS, raw
 * pitot-static pressures, total air temperature probe, probe heaters and icing, three-axis
 * magnetometer, radar altimeter, GNSS, engine and rotor pickups, pilot inceptors, push-button
 * bounce, hydraulic pressure and bus voltage. Servo LVDTs keep their simple model
 * (sensors_lvdt; the actuator package owns them).
 *
 * Each lane has its own sensors: independent random streams and its own unit constants, so the
 * lanes differ as real hardware does. Everything is deterministic for a given seed.
 * The setting is "off" (ideal sensors), "nominal" (default) or "high" (harsh environment, units
 * at the edge of their specification), with a scale per sensor group on top.
 */
#ifndef SIM_SENSORS_H
#define SIM_SENSORS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hal.h"
#include "heli.h"
#include "noise.h"
#include "noise_params.h"

/** Sensor groups of the noise settings. */
typedef enum {
    NZ_IMU = 0, NZ_AHRS, NZ_AIR, NZ_RADALT, NZ_GNSS, NZ_INCEPT, NZ_LVDT, NZ_NR, NZ_ENG, NZ_HYD,
    NZ_BTN, NZ_VIB, NZ_MAG, NZ_TAT, NZ_COUNT
} nz_group_t;

/** Noise levels. */
typedef enum { NZ_OFF = 0, NZ_NOMINAL, NZ_HIGH, NZ_LEVELS } nz_level_t;

/** Error-term categories: each has its own multiplier at level "high". */
typedef enum { NZC_RANDOM = 0, NZC_ENV, NZC_CAL, NZC_COUNT } nz_cat_t;

/** Raw-sensor failure modes injected with "fault pitot|static|tat|mag|imu_hw". */
typedef enum {
    PF_NONE = 0, PF_BLOCKED, PF_BLOCKED_SEALED, PF_HEATER, PF_WATER, PF_COUNT
} pitot_fault_t;
typedef enum { STF_NONE = 0, STF_BLOCKED, STF_COUNT } static_fault_t;
typedef enum { TF_NONE = 0, TF_HEATER, TF_OPEN, TF_STUCK, TF_COUNT } tat_fault_t;
typedef enum { MF_NONE = 0, MF_STUCK, MF_BIAS, MF_INVALID, MF_COUNT } mag_fault_t;
typedef enum { IF_NONE = 0, IF_STATUS, IF_OVERTEMP, IF_SELFTEST, IF_COUNT } imu_hw_fault_t;
/** Raw-sensor fault kinds (the sensor word of the fault command; sensors_fault_text). */
typedef enum { SFK_PITOT = 0, SFK_STATIC, SFK_TAT, SFK_MAG, SFK_IMU_HW, SENS_FAULT_KINDS } sens_fault_kind_t;

/** IMU channels: body rates p, q, r, then specific forces ax, ay, az (the accelerometer triad
 *  starts at IMU_AX). */
enum { IMU_P = 0, IMU_Q, IMU_R, IMU_AX, IMU_AY, IMU_AZ, IMU_CH_N };
/** IMU misalignment unit constants: the two cross-axis terms of each axis of a triad. */
enum { IMU_MIS_PER_AXIS = AX_N - 1, IMU_MIS_N = AX_N * IMU_MIS_PER_AXIS };
/** AHRS heading deviation unit constants: error A + B sin(psi) + C cos(psi). */
enum { HDG_DEV_A = 0, HDG_DEV_B, HDG_DEV_C, HDG_DEV_N };
/** Magnetometer soft-iron unit constants (symmetric matrix): the diagonal, then the
 *  off-diagonal terms. */
enum { SOFT_XX = 0, SOFT_YY, SOFT_ZZ, SOFT_XY, SOFT_XZ, SOFT_YZ, SOFT_N };
/** GNSS truth at an epoch: position north, east, altitude, then velocity north, east, down
 *  (each part indexed with AX_X..AX_Z). */
enum { GN_TRUTH_POS = 0, GN_TRUTH_VEL = AX_N, GN_TRUTH_N = GN_TRUTH_VEL + AX_N };
/** Pilot inceptor channels. */
enum { INC_LON = 0, INC_LAT, INC_COLL, INC_PED, INC_N };

/** Settings. */
typedef struct {
    uint8_t level;               /**< nz_level_t. */
    double scale[NZ_COUNT];      /**< Per-group multiplier (1 = as the level says). */
    uint32_t seed;               /**< Base seed. */
} noise_cfg_t;

/** One lane's sensors. Values named u_* are unit constants drawn once per seed (N(0,1) or
 *  U(-1,1)); random processes are kept normalised (unit sigma) and scaled at the output, so a
 *  change of level takes effect at once. */
typedef struct {
    nz_rng_t rng[NZ_COUNT];      /**< Run-time random streams. */
    double next[NZ_COUNT];       /**< Next output sample of the held sensors, s. */
    /* unit constants */
    double u_imu_sf[IMU_CH_N], u_imu_mis[IMU_MIS_N], u_imu_tc[IMU_CH_N];
    double u_mount_gain, u_mount_phase;
    double u_ahrs_dev[HDG_DEV_N], u_ahrs_k;
    double u_ps_lag, u_ps_pe, u_ps_side, u_ps_bias, u_ps_tc, u_dw_ps, u_dp0, u_pt_pe, u_dw_v;
    double u_tat_cal;
    double u_mag_hard[AX_N], u_mag_soft[SOFT_N];
    double u_ra_sf, u_ra_off;
    double u_gn_lat;
    double u_tot_tau[HAL_ENGINES], u_tot_cal[HAL_ENGINES], u_tot_cjc[HAL_ENGINES];
    double u_tq_off[HAL_ENGINES];
    double u_inc_off[INC_N];
    double u_hyd_off[HAL_HYD], u_bus_off;
    double u_bay_rise;
    /* power-on state */
    double imu_to[IMU_CH_N];     /**< Turn-on biases (normalised). */
    double ahrs_lvl[AX_H];       /**< Levelling errors, roll and pitch (normalised). */
    /* processes */
    double imu_bi[IMU_CH_N], imu_rrw[IMU_CH_N];
    nz_biquad_t imu_lp[IMU_CH_N];
    double imu_slow_next;
    double ahrs_gm[AX_N], ahrs_dyn[AX_H];
    hal_ahrs_t ahrs_out;
    double ps_line, pt_line;     /**< Pressures at the transducers (after the line lags), Pa. */
    double dw_ps, dw_v, water;   /**< Downwash and water-in-line processes (normalised). */
    double ice;                  /**< Pitot ice blockage 0..1. */
    double tat_f;                /**< TAT probe sensing element temperature, deg C. */
    bool air_primed;
    double ps_frozen, pt_frozen; /**< Pressures trapped by a blockage, Pa. */
    hal_air_t air_out;
    double mag_elec[AX_N];
    hal_mag_t mag_out;
    hal_radalt_t ra_out;
    bool ra_ok;
    double ra_drop_until;
    double gn_rx[AX_N], gn_mp[AX_N];
    hal_gnss_t gn_out, gn_pend;
    double gn_release;
    bool gn_pending, gn_ok;
    bool gn_fix;                 /**< A fix has been output since power-on (no fix: invalid). */
    uint32_t gn_epoch_seen;
    double gn_outage_until, gn_next_outage;
    double tot_f[HAL_ENGINES];
    bool tot_primed;
    hal_engine_sens_t eng_out[HAL_ENGINES];
    double hyd_out[HAL_HYD];
    double bus_out;              /**< Error of the supply voltage measurement, V. */
    double emi_until[INC_N], emi_val[INC_N];
    double t_bay, t_imu, next_thermal;
    double overtemp;             /**< Extra IMU temperature of the over-temperature fault, deg C. */
    bool powered;                /**< Sensor power (follows the lane power switch). */
    /* injected raw-sensor faults */
    uint8_t f_pitot, f_static, f_tat, f_mag, f_imu;
    bool f_pitot_new, f_static_new, f_tat_new, f_mag_new;
    double tat_frozen;
    hal_mag_t mag_frozen;
    /* buttons */
    double btn_t[SENS_BTN_EDGES];
    uint32_t btn_b[SENS_BTN_EDGES];
    uint8_t n_btn;
} sens_lane_t;

/** Sensor environment shared by the lanes, and the settings. */
typedef struct {
    noise_cfg_t cfg;
    nz_rng_t rng;                /**< Common stream (environment). */
    double t;                    /**< Time of the last common update, s. */
    double rotor_az;             /**< Main-rotor azimuth, rad. */
    double s1, c1, s4, c4, s8, c8; /**< sin and cos of 1, 4 and 8 times the azimuth. */
    double a4;                   /**< 4/rev vertical vibration amplitude, g (environment gain applied). */
    double a1;                   /**< 1/rev imbalance factor (environment gain and NR applied). */
    double vib_mod;              /**< Amplitude modulation (normalised). */
    double trem_ph, trem_f, trem_mod; /**< Tremor phase (rad), frequency wander and modulation (normalised). */
    double gn_common[AX_N];      /**< GNSS common-mode error (normalised). */
    double gn_next_epoch;        /**< Next GNSS epoch, s. */
    double gn_epoch_t;           /**< Time of the last epoch, s. */
    uint32_t gn_epoch;           /**< Epoch counter. */
    double gn_truth[GN_TRUTH_N]; /**< Truth at the last epoch: N, E, alt, vN, vE, vD. */
    double gn_agl;               /**< Height above ground at the last epoch, m. */
    double ah[AX_H];             /**< Smoothed horizontal acceleration, heading frame (fwd, right), m/s^2. */
    double vel_prev[AX_H];       /**< NED horizontal velocity at the last step, m/s. */
    double uair;                 /**< Airspeed along the body x axis, m/s (this step). */
    double beta;                 /**< Sideslip, rad (this step). */
    bool moisture;               /**< Visible moisture at the aircraft (cloud or rain). */
    bool primed;                 /**< Common state initialised. */
    sens_lane_t lane[HAL_LANES]; /**< Per-lane sensors. */
} sens_world_t;

struct world_s;

/** Default settings, unit constants from the seed, power-on states (world_init). */
void sensors_init(struct world_s *w);
/** New flight (world_start): new run-time streams, turn-on biases, thermal state (warm in the
 *  air or with the rotor turning, at OAT for a cold ground start); raw-sensor faults cleared. */
void sensors_flight(struct world_s *w, bool warm);
/** Sensor power follows the lane power switch; power-on redraws the turn-on biases. */
void sensors_power(struct world_s *w, uint8_t lane, bool on);
/** Shared environment, once per simulator step before the lanes. */
void sensors_common(struct world_s *w);
/** Write one lane's sensor registers (values and valid flags) from the truth. */
void sensors_lane(struct world_s *w, uint8_t lane);
/** Servo LVDT positions of one lane (simple model, owned by the actuator package). */
void sensors_lvdt(struct world_s *w, uint8_t lane);
/** Apply the button edges that are due to one lane's latch register. */
void sensors_cockpit(struct world_s *w, uint8_t lane);
/** A button press: schedule each lane's make and bounce edges. False when bounce is off
 *  (the caller then latches the button at once). */
bool sensors_button(struct world_s *w, uint32_t bits);
/** Shift a lane's raw pitot-static pressures so that the computed altitude rises by d m and the
 *  airspeed by d m/s (the "air" bias, noise and drift faults). */
void sensors_air_offset(hal_air_t *air, double d);
/** Raw pitot-static hard-over (the "air" hardover fault). */
void sensors_air_hardover(hal_air_t *air);

/** "fault pitot|static|tat|mag|imu_hw <lane> <mode>": true when handled (ok tells whether the
 *  command was valid); false when tok[1] is not one of these sensors. */
bool sensors_fault(struct world_s *w, char **tok, int n, bool *ok);
/** Remove every raw-sensor fault ("fault clear"). */
void sensors_fault_clear(struct world_s *w);
/** Set the level; false for an unknown name. */
bool sensors_set_level(struct world_s *w, const char *name);
/** Set one group's scale ("all" for every group); false for an unknown name or a bad value. */
bool sensors_set_scale(struct world_s *w, const char *group, double scale);
/** Set the base seed (unit constants are redrawn). */
void sensors_set_seed(struct world_s *w, uint32_t seed);
/** Effective gain of a group and category (0 when off). */
double sensors_gain(const struct world_s *w, nz_group_t g, nz_cat_t c);
/** Names. */
const char *sensors_level_name(uint8_t level);
const char *sensors_group_name(uint8_t g);
/** Settings and sensor temperatures as a JSON object; returns the length written. */
size_t sensors_json(const struct world_s *w, char *buf, size_t size);

/** Text of an injected raw-sensor fault (kind: sens_fault_kind_t, pitot, static, tat, mag,
 *  imu_hw) of a lane, e.g. "pitot A blocked"; false when that kind is not injected. */
bool sensors_fault_text(const struct world_s *w, uint8_t lane, int kind, char *t, size_t size);

#endif /* SIM_SENSORS_H */
