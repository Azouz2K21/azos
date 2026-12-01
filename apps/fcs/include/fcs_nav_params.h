/**
 * @file fcs_nav_params.h
 * @brief Constants of the navigation filters and air-data reliability monitors (fcs_nav.c).
 *
 * Each value gives its unit and its design reason (docs/design/noise-models.md).
 */
#ifndef FCS_NAV_PARAMS_H
#define FCS_NAV_PARAMS_H

#include "fcs_types.h"

/* ---- Horizontal complementary filter (inertial + GNSS) -------------------------------------- */

#define FNP_DELAY 16u                   /**< GNSS delay compensation, frames (100 ms: receiver latency 30-80 ms + half of the 10 Hz update). */
#define FNP_KV 0.8f                     /**< Velocity correction from the velocity innovation, 1/s. */
#define FNP_KPV 0.1f                    /**< Velocity correction from the position innovation, 1/s^2. */
#define FNP_KP 0.5f                     /**< Position correction from the position innovation, 1/s. */
#define FNP_GATE_POS 30.0f              /**< GNSS position innovation gate, m (above 3 x the common-mode error at level high). */
#define FNP_GATE_VEL 5.0f               /**< GNSS velocity innovation gate, m/s. */
#define FNP_REJECT_RESET FCS_FRAMES(2000u) /**< Frames of continuous rejection before the filter is reset to the GNSS (2 s: a consistent GNSS outweighs the inertial estimate, whose drift after a 5 s coast stays inside the gates). */
#define FNP_REJECT_REPORT FCS_FRAMES(1000u) /**< Frames of continuous rejection before it is reported (1 s: a single bad epoch is not reported). */
#define FNP_COAST FCS_FRAMES(5000u)     /**< Inertial coasting allowed without GNSS (5 s). */
#define FNP_SETTLE FCS_FRAMES(5000u)    /**< Consecutive frames using the GNSS before the filter counts as settled (5 s, about 3.5 time constants). */
#define FNP_FINITE_MAX 1.0e6f           /**< Filter states beyond this magnitude count as diverged. */

/* ---- Vertical complementary filter (inertial + GNSS, barometric back-up) -------------------- */

#define FNP_K_HDOT 1.2f                 /**< Vertical-speed correction from the vertical-speed innovation, 1/s (as before). */
#define FNP_K_ALT 0.8f                  /**< Altitude correction from the altitude innovation, 1/s (as before). */
#define FNP_BARO_TAU 60.0f              /**< Barometric-minus-GNSS altitude bias estimator time constant, s. */
#define FNP_BARO_INIT FCS_FRAMES(1000u) /**< Frames with GNSS and air data valid before the barometric bias is initialised (1 s). */
#define FNP_RADALT_MAX 400.0f           /**< Largest radar-altimeter height used, m (as before). */
#define FNP_V_ALIGN FCS_FRAMES(1000u)   /**< Frames before a vertical filter started on an unbiased pressure altitude is valid (1 s: two FCP_RATE_TAU). */
#define FNP_RA_AID_MAX 50.0f            /**< Radar-aided altitude below this radar height, m (low hover and landing: GNSS height noise of 1-2 m with multipath near the ground is too large). */
#define FNP_GROUND_TAU 30.0f            /**< Ground elevation estimator time constant at and above FNP_GROUND_SPEED, s (averages GNSS height noise). */
#define FNP_GROUND_SPEED 10.0f          /**< Ground speed below which the ground elevation time constant grows as 1 / speed, m/s (averaging over 300 m of track; with the 30 s time constant in a hover the height followed the GNSS height error, 27-40 m in a 30 m hover at level high). */
#define FNP_RA_STALE FCS_FRAMES(2000u)  /**< Frames without radar aiding after which the ground elevation estimate restarts (2 s). */

/* ---- Air data, wind and reliability monitors ------------------------------------------------- */

#define FNP_WIND_TAU 60.0f              /**< Wind estimator time constant, s. */
#define FNP_WIND_TAS_MIN 15.0f          /**< Wind estimated only above this true airspeed, m/s. */
#define FNP_WIND_FREEZE 5.0f            /**< Wind estimate frozen while airspeed and predicted airspeed differ by more than this, m/s (half the disagreement threshold, so a failing pitot does not drag the wind along). */
#define FNP_IAS_CHECK_MIN 20.0f         /**< Airspeed checked when the measured or predicted airspeed exceeds this, m/s. */
#define FNP_IAS_DIFF 10.0f              /**< Airspeed minus (GNSS velocity - wind) beyond this is a disagreement, m/s. */
#define FNP_IAS_PERSIST FCS_FRAMES(3000u) /**< Disagreement persistence before airspeed is unreliable (3 s). */
#define FNP_CLEAR_PERSIST FCS_FRAMES(10000u) /**< Agreement persistence before an unreliable declaration clears (10 s). */
#define FNP_BARO_ALT_DIFF 60.0f         /**< Pressure altitude minus bias minus GNSS altitude beyond this is a disagreement, m. */
#define FNP_BARO_VS_DIFF 3.0f           /**< Pressure vertical speed minus GNSS vertical speed: fixed part, m/s. */
#define FNP_BARO_VS_REL 0.2f            /**< ... plus this fraction of the GNSS vertical speed (temperature deviation from ISA). */
#define FNP_BARO_PERSIST FCS_FRAMES(5000u) /**< Barometric disagreement persistence (5 s). */
#define FNP_MAG_DECL 0.0453786f         /**< Magnetic declination at the operating area, rad (2.6 deg E, WMM2025 at 52 N 5 E, 2026.9). */
#define FNP_HDG_DIFF 0.1745329f         /**< Magnetic minus AHRS heading beyond this is a disagreement, rad (10 deg). */
#define FNP_HDG_PERSIST FCS_FRAMES(5000u) /**< Heading disagreement persistence (5 s). */
#define FNP_MAG_ATT_MAX 0.7f            /**< Magnetic heading computed only below this bank and pitch, rad (40 deg). */

#endif /* FCS_NAV_PARAMS_H */
