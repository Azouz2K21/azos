/* GENERATED from params/fcs_nav.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_nav_params.h
 * @brief Constants of the navigation filters and air-data reliability monitors (fcs_nav.c).
 *
 * Each value gives its unit and its design reason (docs/design/noise-models.md).
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/fcs_nav.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-NAV-001 fcs_nav_params.h shall define each parameter of params/fcs_nav.ini with
 *      the value and type written there, and the compilation shall stop when an integer parameter
 *      is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_NAV_PARAMS_H
#define FCS_NAV_PARAMS_H

#include "fcs_types.h"

/* ---- Horizontal complementary filter (inertial + GNSS) --------------------------------------- */

/**
 * GNSS delay compensation, frames.
 *
 * 100 ms: receiver latency 30-80 ms + half of the 10 Hz update. Source: design: noise-models.md
 * section 4 (16-frame, 100 ms buffer).
 */
#define FNP_DELAY 16u

/**
 * Velocity correction from the velocity innovation, 1/s.
 *
 * Source: design: noise-models.md section 4 (Kv 0.8/s).
 */
#define FNP_KV 0.8f

/**
 * Velocity correction from the position innovation, 1/s^2.
 *
 * Source: design: noise-models.md section 4 (Kpv 0.1/s^2).
 */
#define FNP_KPV 0.1f

/**
 * Position correction from the position innovation, 1/s.
 *
 * Source: design: noise-models.md section 4 (Kp 0.5/s).
 */
#define FNP_KP 0.5f

/**
 * GNSS position innovation gate, m.
 *
 * above 3 x the common-mode error at level high. Source: design: noise-models.md section 4 (gates
 * 30 m and 5 m/s).
 */
#define FNP_GATE_POS 30.0f

/**
 * GNSS velocity innovation gate, m/s.
 *
 * Source: design: noise-models.md section 4 (gates 30 m and 5 m/s).
 */
#define FNP_GATE_VEL 5.0f

/**
 * Frames of continuous rejection before the filter is reset to the GNSS, frames.
 *
 * 2 s: a consistent GNSS outweighs the inertial estimate, whose drift after a 5 s coast stays
 * inside the gates. Source: design: SRS-HLR.md HLR-FCS-118.
 */
#define FNP_REJECT_RESET FCS_FRAMES(2000u)

/**
 * Frames of continuous rejection before it is reported, frames.
 *
 * 1 s: a single bad epoch is not reported. Source: design: SRS-HLR.md HLR-FCS-118.
 */
#define FNP_REJECT_REPORT FCS_FRAMES(1000u)

/**
 * Inertial coasting allowed without GNSS (5 s), frames.
 *
 * Short GNSS outages must not drop the hold modes. Source: design: SRS-HLR.md HLR-FCS-114.
 */
#define FNP_COAST FCS_FRAMES(5000u)

/**
 * Consecutive frames using the GNSS before the filter counts as settled, frames.
 *
 * 5 s, about 3.5 time constants. Source: analysis: 5 s, about 3.5 time constants. Status: imported.
 */
#define FNP_SETTLE FCS_FRAMES(5000u)

/**
 * Filter states beyond this magnitude count as diverged.
 *
 * Far beyond any real state (1000 km, 1000 km/s), so divergence is found long before an overflow.
 * Source: assumed. Status: assumed.
 */
#define FNP_FINITE_MAX 1.0e6f

/**
 * Distance north, south, east or west of the navigation anchor at which the anchor is moved to the
 * aircraft, m.
 *
 * The position estimates are metres from the anchor on a plane (north = radius x latitude
 * difference, east = that x cos(anchor latitude) x longitude difference). Within 500 m the plane
 * differs from the sphere by 500 x 500 x tan(latitude) / radius: 3 cm at 35 deg, 11 cm at 70 deg,
 * and single precision resolves 0.03 mm, at any distance from the start of the flight. Valid range
 * 50.0 .. 5000.0 m. Source: analysis: long-range-navigation.md section 3.
 */
#define FNP_ANCHOR_D 500.0f

/* ---- Vertical complementary filter (inertial + GNSS, barometric back-up) --------------------- */

/**
 * Vertical-speed correction from the vertical-speed innovation, 1/s.
 *
 * as before. Source: design. Status: imported.
 */
#define FNP_K_HDOT 1.2f

/**
 * Altitude correction from the altitude innovation, 1/s.
 *
 * as before. Source: design. Status: imported.
 */
#define FNP_K_ALT 0.8f

/**
 * Barometric-minus-GNSS altitude bias estimator time constant, s.
 *
 * Source: design: noise-models.md section 4 (barometric bias with tau 60 s).
 */
#define FNP_BARO_TAU 60.0f

/**
 * Frames with GNSS and air data valid before the barometric bias is initialised (1 s), frames.
 *
 * Lets the air data and GNSS settle after power-up before the bias is taken. Source: assumed.
 * Status: assumed.
 */
#define FNP_BARO_INIT FCS_FRAMES(1000u)

/**
 * Largest radar-altimeter height used, m.
 *
 * as before. Source: design. Status: imported.
 */
#define FNP_RADALT_MAX 400.0f

/**
 * Frames before a vertical filter started on an unbiased pressure altitude is valid, frames.
 *
 * 1 s: two FCP_RATE_TAU. Source: design: noise-models.md section 4 (valid only after 1 s).
 */
#define FNP_V_ALIGN FCS_FRAMES(1000u)

/**
 * Radar-aided altitude below this radar height, m.
 *
 * low hover and landing: GNSS height noise of 1-2 m with multipath near the ground is too large.
 * Source: analysis: low hover and landing: GNSS height noise of 1-2 m with multipath. Status:
 * imported.
 */
#define FNP_RA_AID_MAX 50.0f

/**
 * Ground elevation estimator time constant at and above FNP_GROUND_SPEED, s.
 *
 * averages GNSS height noise. Source: analysis: averages GNSS height noise. Status: imported.
 */
#define FNP_GROUND_TAU 30.0f

/**
 * Ground speed below which the ground elevation time constant grows as 1 / speed, m/s.
 *
 * averaging over 300 m of track; with the 30 s time constant in a hover the height followed the
 * GNSS height error, 27-40 m in a 30 m hover at level high. Source: design: noise-models.md section
 * 4 (tau 30 s at and above 10 m/s).
 */
#define FNP_GROUND_SPEED 10.0f

/**
 * Frames without radar aiding after which the ground elevation estimate restarts (2 s), frames.
 *
 * Same time as the radar altimeter invalid persistence (2 s, noise-models.md section 3). Source:
 * assumed. Status: assumed.
 */
#define FNP_RA_STALE FCS_FRAMES(2000u)

/* ---- Air data, wind and reliability monitors ------------------------------------------------- */

/**
 * Wind estimator time constant, s.
 *
 * Source: design: SRS-HLR.md HLR-FCS-110.
 */
#define FNP_WIND_TAU 60.0f

/**
 * Wind estimated only above this true airspeed, m/s.
 *
 * Source: design: SRS-HLR.md HLR-FCS-110.
 */
#define FNP_WIND_TAS_MIN 15.0f

/**
 * Wind estimate frozen while airspeed and predicted airspeed differ by more than this, m/s.
 *
 * half the disagreement threshold, so a failing pitot does not drag the wind along. Source: design:
 * noise-models.md section 4 (wind frozen while the difference exceeds 5 m/s).
 */
#define FNP_WIND_FREEZE 5.0f

/**
 * Airspeed checked when the measured or predicted airspeed exceeds this, m/s.
 *
 * Source: analysis: Airspeed checked when the measured or predicted airspeed exceeds. Status:
 * imported.
 */
#define FNP_IAS_CHECK_MIN 20.0f

/**
 * Airspeed minus (GNSS velocity - wind) beyond this is a disagreement, m/s.
 *
 * A blocked pitot or static port gives a plausible but wrong airspeed in all lanes at once, which
 * the vote cannot find. Source: design: SRS-HLR.md HLR-FCS-115.
 */
#define FNP_IAS_DIFF 10.0f

/**
 * Disagreement persistence before airspeed is unreliable (3 s), frames.
 *
 * Source: design: SRS-HLR.md HLR-FCS-115.
 */
#define FNP_IAS_PERSIST FCS_FRAMES(3000u)

/**
 * Agreement persistence before an unreliable declaration clears (10 s), frames.
 *
 * Source: design: SRS-HLR.md HLR-FCS-115, HLR-FCS-116, HLR-FCS-117.
 */
#define FNP_CLEAR_PERSIST FCS_FRAMES(10000u)

/**
 * Pressure altitude minus bias minus GNSS altitude beyond this is a disagreement, m.
 *
 * A blocked static port freezes the pressure altitude and vertical speed in all lanes at once.
 * Source: design: SRS-HLR.md HLR-FCS-116.
 */
#define FNP_BARO_ALT_DIFF 60.0f

/**
 * Pressure vertical speed minus GNSS vertical speed: fixed part, m/s.
 *
 * Source: design: SRS-HLR.md HLR-FCS-116.
 */
#define FNP_BARO_VS_DIFF 3.0f

/**
 * ... plus this fraction of the GNSS vertical speed.
 *
 * The pressure vertical speed error grows with the temperature deviation from ISA. Source: design:
 * HLR-FCS-116 (3 m/s plus 20 %).
 */
#define FNP_BARO_VS_REL 0.2f

/**
 * Barometric disagreement persistence (5 s), frames.
 *
 * Source: design: SRS-HLR.md HLR-FCS-116.
 */
#define FNP_BARO_PERSIST FCS_FRAMES(5000u)

/**
 * Magnetic minus AHRS heading beyond this is a disagreement, rad.
 *
 * 10 deg. Source: design: SRS-HLR.md HLR-FCS-117.
 */
#define FNP_HDG_DIFF 0.1745329f

/**
 * Heading disagreement persistence (5 s), frames.
 *
 * Source: design: SRS-HLR.md HLR-FCS-117.
 */
#define FNP_HDG_PERSIST FCS_FRAMES(5000u)

/**
 * Magnetic heading computed only below this bank and pitch, rad.
 *
 * 40 deg. Source: analysis: Magnetic heading computed only below this bank and pitch, rad. Status:
 * imported.
 */
#define FNP_MAG_ATT_MAX 0.7f

#endif /* FCS_NAV_PARAMS_H */
