/**
 * @file fcs_cond.h
 * @brief Input conditioning and noise tolerance: digital filters, raw air-data computation,
 *        raw-sensor monitors, pilot-input shaping, button debounce, and the navigation-filter
 *        state (fcs_cond.c, fcs_filter.c, fcs_nav.c).
 */
#ifndef FCS_COND_H
#define FCS_COND_H

#include <stdbool.h>
#include <stdint.h>

#include "fcs_filter_params.h"
#include "fcs_nav_params.h"
#include "fcs_types.h"

/** Second-order IIR section coefficients (a0 = 1). */
typedef struct {
    float b0, b1, b2, a1, a2;
} fcs_bq_coef_t;

/** Second-order IIR section state (direct form I). */
typedef struct {
    float x1, x2, y1, y2;
    bool primed;             /**< Initialised to steady state on the first sample. */
} fcs_bq_state_t;

/** Input-conditioning state of one lane (partition P0). */
typedef struct {
    /* own sensors, before the cross-lane exchange */
    fcs_bq_state_t notch[6];        /**< Rotor notch on p, q, r, ax, ay, az. */
    fcs_bq_state_t acc_lp[3];       /**< Accelerometer low-pass. */
    fcs_bq_state_t stick_lp[4];     /**< Inceptor low-pass. */
    float stick_hist[4][2];         /**< Last two raw inceptor samples (median of three). */
    bool stick_init;                /**< Inceptor history initialised. */
    uint16_t spike_n;               /**< Spikes in the current window. */
    uint16_t spike_win;             /**< Frames into the window. */
    bool spike_hold;                /**< The last window had too many spikes. */
    uint16_t filter_hold;           /**< Frames left to report a non-finite filter output. */
    float imu_prev[6];              /**< Raw IMU of the last frame. */
    uint16_t imu_same;              /**< Identical raw IMU frames while the vote changed. */
    float mag_prev[3];              /**< Raw magnetometer of the last frame. */
    uint16_t mag_same;              /**< Identical raw magnetometer frames while the vote changed. */
    float vimu_prev[6];             /**< Voted IMU of the last frame. */
    float vmag_prev[3];             /**< Voted magnetometer of the last frame. */
    bool imu_stuck, mag_stuck;      /**< Latched frozen-sensor detections. */
    uint16_t imu_temp_n;            /**< IMU over-temperature persistence. */
    uint16_t press_n;               /**< Pressure out-of-range persistence. */
    uint16_t pitot_heat_n, tat_heat_n; /**< Heater-current persistence. */
    uint16_t mag_range_n;           /**< Field-strength persistence. */
    float tot_x[HAL_ENGINES];       /**< TOT lead compensation: last input, deg C. */
    float tot_y[HAL_ENGINES];       /**< TOT lead compensation: last output, deg C. */
    bool tot_init[HAL_ENGINES];     /**< TOT lead compensation initialised. */
    float alt_prev;                 /**< Pressure altitude of the last frame, m. */
    float rate_f;                   /**< Filtered pressure vertical speed, m/s. */
    bool air_init;                  /**< Air-data rate filter initialised. */
    uint32_t faults;                /**< CF_* detections this frame. */
    /* pilot inputs, after the vote */
    bool lon_out, lat_out, ped_out; /**< Stick outside the dead band (with hysteresis). */
    bool coll_out;                  /**< Collective outside the detent (with hysteresis). */
    float lon, lat, ped;            /**< Shaped stick: 0 in the dead band, rescaled outside. */
    /* buttons, after the vote */
    uint16_t btn_lock[FCP_BTNS];    /**< Lockout frames left per button. */
    uint16_t btn_held[FCP_BTNS];    /**< Consecutive frames reported per button. */
    bool btn_stuck;                 /**< A button is stuck. */
    uint16_t invalid_n[SG_COUNT][HAL_LANES]; /**< Invalid-indication persistence counters. */
} fcs_cond_t;

/** Navigation-filter state (partition P0). */
typedef struct {
    float vn, ve, pn, pe;           /**< Horizontal velocity and position estimates. */
    float h_vn[FNP_DELAY], h_ve[FNP_DELAY], h_pn[FNP_DELAY], h_pe[FNP_DELAY]; /**< Past estimates. */
    float alt, hdot;                /**< Vertical estimates. */
    float h_alt[FNP_DELAY], h_hdot[FNP_DELAY];
    uint8_t head;                   /**< Ring position of the oldest estimate. */
    bool h_init, v_init;            /**< Horizontal and vertical filters initialised. */
    uint16_t reject_n;              /**< Frames of continuous GNSS rejection. */
    uint16_t coast_n;               /**< Frames without GNSS. */
    uint16_t reset_hold;            /**< Frames left to report a filter reset. */
    uint16_t settle_n;              /**< Consecutive frames using the GNSS since the last reset. */
    bool v_gnss;                    /**< Vertical filter aligned to the GNSS (or a biased pressure altitude). */
    uint16_t v_align_n;             /**< Frames since the vertical filter started on an unbiased pressure altitude. */
    float ra_ground;                /**< Ground elevation under the aircraft (GNSS minus radar height), m. */
    bool ra_init;                   /**< Ground elevation estimate valid. */
    uint16_t ra_gap_n;              /**< Frames without a radar-aided altitude reference. */
    float baro_bias;                /**< Pressure altitude minus GNSS altitude, m. */
    bool baro_init;
    uint16_t baro_init_n;           /**< Frames with GNSS and air data valid before initialisation. */
    float wind_n, wind_e;           /**< Wind estimate, m/s. */
    bool wind_init;
    uint16_t ias_n, alt_n, vs_n, hdg_n;    /**< Disagreement persistence counters. */
    uint16_t ias_ok_n, alt_ok_n, vs_ok_n, hdg_ok_n; /**< Agreement persistence counters. */
    bool ias_unrel, alt_unrel, vs_unrel, hdg_dis; /**< Declarations. */
    uint16_t tat_n[HAL_LANES];      /**< Air temperature probe miscompare persistence. */
    uint8_t tat_bad;                /**< Lanes whose air temperature probe is excluded. */
    float tat;                      /**< Voted air temperature probe reading, deg C. */
    bool tat_ok;
    uint16_t faults;                /**< NF_* detections this frame. */
} fcs_navf_t;

#endif /* FCS_COND_H */
