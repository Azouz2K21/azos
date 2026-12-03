/**
 * @file fcs_cond.h
 * @brief Input conditioning and noise tolerance: digital filters, raw air-data computation,
 *        raw-sensor monitors, pilot-input shaping, button debounce, and the navigation-filter
 *        state (fcs_cond.c, fcs_filter.c, fcs_nav.c).
 */
#ifndef FCS_COND_H
#define FCS_COND_H

#include "azos/azos_types.h"
#include "fcs_filter_params.h"
#include "fcs_nav_params.h"
#include "fcs_types.h"

/** Second-order IIR section coefficients (a0 = 1). */
typedef struct {
    azos_f32 b0, b1, b2, a1, a2;
} fcs_bq_coef_t;

/** Second-order IIR section state (direct form I). */
typedef struct {
    azos_f32 x1, x2, y1, y2;
    azos_bool primed;        /**< Initialised to steady state on the first sample. */
} fcs_bq_state_t;

/** Indices of the IMU values in the conditioning arrays (FCP_IMU_N, accelerations from
    FCP_IMU_ACC0). */
enum { CND_IMU_P = 0, CND_IMU_Q, CND_IMU_R, CND_IMU_AX, CND_IMU_AY, CND_IMU_AZ };
/** Indices of the inceptors in the conditioning arrays (FCP_INC_N). */
enum { CND_INC_LON = 0, CND_INC_LAT, CND_INC_COLL, CND_INC_PED };
/** Indices of the magnetometer axes in the conditioning arrays (FCP_MAG_N). */
enum { CND_MAG_X = 0, CND_MAG_Y, CND_MAG_Z };

/** Input-conditioning state of one lane (partition P0). */
typedef struct {
    /* own sensors, before the cross-lane exchange */
    fcs_bq_state_t notch[FCP_IMU_N]; /**< Rotor notch on p, q, r, ax, ay, az. */
    fcs_bq_state_t acc_lp[FCP_IMU_N - FCP_IMU_ACC0]; /**< Accelerometer low-pass. */
    fcs_bq_state_t stick_lp[FCP_INC_N]; /**< Inceptor low-pass. */
    azos_f32 stick_hist[FCP_INC_N][FCP_MEDIAN_HIST]; /**< Last raw inceptor samples, newest first. */
    azos_bool stick_init;           /**< Inceptor history initialised. */
    azos_u16 spike_n;               /**< Spikes in the current window. */
    azos_u16 spike_win;             /**< Frames into the window. */
    azos_bool spike_hold;           /**< The last window had too many spikes. */
    azos_u16 filter_hold;           /**< Frames left to report a non-finite filter output. */
    azos_f32 imu_prev[FCP_IMU_N];   /**< Raw IMU of the last frame. */
    azos_u16 imu_same;              /**< Identical raw IMU frames while the vote changed. */
    azos_f32 mag_prev[FCP_MAG_N];   /**< Raw magnetometer of the last frame. */
    azos_u16 mag_same;              /**< Identical raw magnetometer frames while the vote changed. */
    azos_f32 vimu_prev[FCP_IMU_N];  /**< Voted IMU of the last frame. */
    azos_f32 vmag_prev[FCP_MAG_N];  /**< Voted magnetometer of the last frame. */
    azos_bool imu_stuck, mag_stuck; /**< Latched frozen-sensor detections. */
    azos_u16 imu_temp_n;            /**< IMU over-temperature persistence. */
    azos_u16 press_n;               /**< Pressure out-of-range persistence. */
    azos_u16 pitot_heat_n, tat_heat_n; /**< Heater-current persistence. */
    azos_u16 mag_range_n;           /**< Field-strength persistence. */
    azos_f32 tot_x[HAL_ENGINES];    /**< TOT lead compensation: last input, deg C. */
    azos_f32 tot_y[HAL_ENGINES];    /**< TOT lead compensation: last output, deg C. */
    azos_bool tot_init[HAL_ENGINES]; /**< TOT lead compensation initialised. */
    azos_f32 alt_prev;              /**< Pressure altitude of the last frame, m. */
    azos_f32 rate_f;                /**< Filtered pressure vertical speed, m/s. */
    azos_bool air_init;             /**< Air-data rate filter initialised. */
    azos_u32 faults;                /**< CF_* detections this frame. */
    /* pilot inputs, after the vote */
    azos_bool lon_out, lat_out, ped_out; /**< Stick outside the dead band (with hysteresis). */
    azos_bool coll_out;             /**< Collective outside the detent (with hysteresis). */
    azos_f32 lon, lat, ped;         /**< Shaped stick: 0 in the dead band, rescaled outside. */
    /* buttons, after the vote */
    azos_u16 btn_lock[FCP_BTNS];    /**< Lockout frames left per button. */
    azos_u16 btn_held[FCP_BTNS];    /**< Consecutive frames reported per button. */
    azos_bool btn_stuck;            /**< A button is stuck. */
    azos_u16 invalid_n[SG_COUNT][HAL_LANES]; /**< Invalid-indication persistence counters. */
} fcs_cond_t;

/** Navigation-filter state (partition P0). */
typedef struct {
    azos_f32 vn, ve, pn, pe;        /**< Horizontal velocity (true north and east, m/s) and
                                         position (north and east of the anchor, m) estimates. */
    hal_geo_t anchor;               /**< Navigation anchor: the WGS-84 position the horizontal
                                         position estimates and the voted GNSS position are
                                         measured from; it follows the aircraft. */
    azos_bool anchor_ok;            /**< The anchor has been given a position. */
    azos_f32 kn, ke;                /**< Metres of a latitude and of a longitude code at the anchor. */
    azos_f32 h_vn[FNP_DELAY], h_ve[FNP_DELAY], h_pn[FNP_DELAY], h_pe[FNP_DELAY]; /**< Past estimates. */
    azos_f32 alt, hdot;             /**< Vertical estimates. */
    azos_f32 h_alt[FNP_DELAY], h_hdot[FNP_DELAY];
    azos_u8 head;                   /**< Ring position of the oldest estimate. */
    azos_bool h_init, v_init;       /**< Horizontal and vertical filters initialised. */
    azos_u16 reject_n;              /**< Frames of continuous GNSS rejection. */
    azos_u16 coast_n;               /**< Frames without GNSS. */
    azos_u16 reset_hold;            /**< Frames left to report a filter reset. */
    azos_u16 settle_n;              /**< Consecutive frames using the GNSS since the last reset. */
    azos_bool v_gnss;               /**< Vertical filter aligned to the GNSS (or a biased pressure altitude). */
    azos_u16 v_align_n;             /**< Frames since the vertical filter started on an unbiased pressure altitude. */
    azos_f32 ra_ground;             /**< Ground elevation under the aircraft (GNSS minus radar height), m. */
    azos_bool ra_init;              /**< Ground elevation estimate valid. */
    azos_u16 ra_gap_n;              /**< Frames without a radar-aided altitude reference. */
    azos_f32 baro_bias;             /**< Pressure altitude minus GNSS altitude, m. */
    azos_bool baro_init;
    azos_u16 baro_init_n;           /**< Frames with GNSS and air data valid before initialisation. */
    azos_f32 wind_n, wind_e;        /**< Wind estimate, m/s. */
    azos_bool wind_init;
    azos_f32 slip_f;                /**< Filtered side-force balance of the sideslip measurement, N. */
    azos_bool slip_init;            /**< slip_f holds a sample. */
    azos_u16 ias_n, alt_n, vs_n, hdg_n;    /**< Disagreement persistence counters. */
    azos_u16 ias_ok_n, alt_ok_n, vs_ok_n, hdg_ok_n; /**< Agreement persistence counters. */
    azos_bool ias_unrel, alt_unrel, vs_unrel, hdg_dis; /**< Declarations. */
    azos_f32 mag_var;               /**< Magnetic variation of the last valid GNSS fix, rad east. */
    azos_bool mag_var_ok;           /**< A magnetic variation has been received. */
    azos_u16 tat_n[HAL_LANES];      /**< Air temperature probe miscompare persistence. */
    azos_u8 tat_bad;                /**< Lanes whose air temperature probe is excluded. */
    azos_f32 tat;                   /**< Voted air temperature probe reading, deg C. */
    azos_bool tat_ok;
    azos_u32 hgt_n;                 /**< Frames without a radar track and without a height that
                                         confirms the radars out of range (LLR-FCS-NAV-351). */
    azos_u32 beam_n;                /**< Frames of those beyond the radar's beam, since a radar last
                                         tracked (bounded by FNP_HGT_BEAM_HOLD). */
    azos_bool hgt_inv;              /**< Height above ground declared invalid. */
    azos_u16 faults;                /**< NF_* detections this frame. */
} fcs_navf_t;

#endif /* FCS_COND_H */
