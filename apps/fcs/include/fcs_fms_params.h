/* GENERATED from params/fcs_fms.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_fms_params.h
 * @brief Flight-management parameters: every constant of the FMS in one place.
 *
 * Units are SI unless stated: m, s, m/s, m/s^2, rad. Counts in FMS steps are derived from
 * times through FMS_STEPS() (one step per major frame, 40 Hz). The route size is the HAL
 * interface constant HAL_ROUTE_MAX (hal.h, 16 waypoints).
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/fcs_fms.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-FMS-001 fcs_fms_params.h shall define each parameter of params/fcs_fms.ini with
 *      the value and type written there, and the compilation shall stop when an integer parameter
 *      is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_FMS_PARAMS_H
#define FCS_FMS_PARAMS_H

#include "azos/azos_limits.h"

/* ---- Timing ---------------------------------------------------------------------------------- */

/**
 * FMS period, s.
 *
 * once per major frame, 40 Hz. Source: assumed. Status: assumed.
 */
#define FMS_DT ((azos_f32)AZOS_MAJOR_US * 1.0e-6f)

/**
 * Number of FMS steps in ms milliseconds.
 *
 * rounded. Source: assumed. Status: assumed.
 */
#define FMS_STEPS(ms) ((((azos_u32)(ms) * 1000u) + (AZOS_MAJOR_US / 2u)) / AZOS_MAJOR_US)

/* ---- Route validation ------------------------------------------------------------------------ */

/**
 * Largest north or east distance of a waypoint from the origin, m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_POS_MAX 200000.0f

/**
 * Lowest waypoint or origin altitude above mean sea level, m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_ALT_MIN (-500.0f)

/**
 * Highest waypoint or origin altitude above mean sea level, m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_ALT_MAX 6000.0f

/**
 * Lowest leg speed, m/s.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_SPD_MIN 5.0f

/**
 * Highest leg speed, m/s.
 *
 * the guidance speed-reference limit. Source: assumed. Status: assumed.
 */
#define FMS_SPD_MAX 75.0f

/**
 * Shortest leg between two consecutive waypoints, m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_LEG_MIN 50.0f

/**
 * Shortest final leg (to the landing point), m: room to settle on the approach.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_FINAL_MIN 500.0f

/**
 * Time a valid upload may wait for the other lanes to agree before it is rejected, ms.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_AGREE_MS 1000u

/**
 * Route CRC-32: reflected polynomial.
 *
 * IEEE 802.3. Source: standard: IEEE 802.3. Status: assumed.
 */
#define FMS_CRC_POLY 0xEDB88320u

/**
 * Route CRC-32: initial register value and final exclusive-or.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_CRC_INIT 0xFFFFFFFFu

/**
 * Route CRC-32: bits per byte processed, bits.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_CRC_BITS 8u

/**
 * Mask of the least significant byte of a word, mask.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_BYTE_MASK 0xFFu

/* ---- Mode logic ------------------------------------------------------------------------------ */

/**
 * AP DISCONNECT annunciation after the FMS drops itself, ms.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_DISC_MS 2000u

/* ---- Lateral guidance (L1, Park, Deyst and How 2004) ----------------------------------------- */

/**
 * L1 distance per m/s of ground speed, s: zeta T / pi with damping 0.707 and period 20 s.
 *
 * Source: definition. Status: assumed.
 */
#define FMS_L1_PER_V 4.5f

/**
 * Shortest L1 distance, m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_L1_MIN 60.0f

/**
 * Lateral acceleration gain of the L1 law (a = K V^2 sin(eta) / L1), dimensionless.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_L1_GAIN 2.0f

/**
 * Largest bank command of the FMS, rad.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_PHI_MAX (30.0f * 0.0174532925f)

/**
 * Bank used to plan fly-by turns, rad.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_PHI_TURN (20.0f * 0.0174532925f)

/**
 * Bank-command rate limit, rad/s.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_PHI_RATE (10.0f * 0.0174532925f)

/**
 * Largest track change flown as a fly-by turn; larger changes are flown over, rad.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_TURN_MAX (120.0f * 0.0174532925f)

/**
 * Smallest track change flown as a turn; smaller changes are sequenced at the waypoint, rad.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_TURN_MIN (1.0f * 0.0174532925f)

/**
 * Cross-track error, as a fraction of L1, beyond which the path is intercepted at 45 deg.
 *
 * 1 / sqrt(2): the L1 reference point and the 45-deg intercept point coincide there. Source:
 * assumed. Status: assumed.
 */
#define FMS_ICPT_FRAC 0.70710678f

/**
 * Largest angle around a turn's centre between the aircraft and its reference point, rad.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_ARC_AHEAD_MAX 1.5707963f

/**
 * Lowest speed used to plan a turn, m/s.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_TURN_V_MIN 10.0f

/**
 * Largest fraction of either adjacent leg taken by a fly-by turn's lead distance.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_TURN_LEAD_FRAC 0.5f

/**
 * Low-speed cross-track gain: lateral speed per m of cross-track error, 1/s.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_K_XT 0.2f

/**
 * Low-speed cross-track speed limit, m/s.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_VXT_MAX 3.0f

/* ---- Vertical guidance ----------------------------------------------------------------------- */

/**
 * Altitude-error gain of the vertical path, 1/s.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_K_H 0.25f

/**
 * Look-ahead used for the vertical feed-forward, s.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_T_LOOK 2.0f

/**
 * Largest climb rate in forward flight, m/s.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_CLIMB_MAX 4.0f

/**
 * Climb rate allowed in the hover (rising linearly to FMS_CLIMB_MAX at FMS_CLIMB_V), m/s.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_CLIMB_HOVER 1.5f

/**
 * Ground speed from which the full climb rate is allowed, m/s.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_CLIMB_V 15.0f

/**
 * Largest climb rate with one engine inoperative, m/s.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_CLIMB_OEI 1.0f

/**
 * Largest descent rate, m/s.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_DESC_MAX 4.0f

/**
 * Gradient of en-route descents (4 deg), m/m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_TAN_DESC 0.0699268f

/**
 * Gradient of the final approach glide path (7 deg), m/m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_TAN_APP 0.1227846f

/**
 * Hover height above the landing point at the end of the approach, m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_HOVER_HGT 15.0f

/**
 * Lowest height above the ground of the vertical path (radar height floor), m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_FLOOR_HGT 15.0f

/**
 * Distance of the final approach fix from the landing point, m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_D_FAF 2000.0f

/**
 * CLIMB becomes CRUISE within this distance below the altitude target, m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_CRZ_CAPTURE 5.0f

/**
 * CRUISE becomes CLIMB more than this distance below the altitude target, m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_CRZ_LEAVE 30.0f

/**
 * The altitude target counts as a descent this far below the leg level, m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_DESC_MARGIN 1.0f

/* ---- Speed schedule -------------------------------------------------------------------------- */

/**
 * Approach ground speed at the final approach fix, m/s.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_V_APP 25.0f

/**
 * Deceleration before the final approach fix, m/s^2.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_A_SLOW 0.3f

/**
 * Deceleration to the hover on the final approach and at hover points, m/s^2.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_A_FIN 0.4f

/**
 * Speed per m of distance close to a stop (position-capture gain), 1/s.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_K_STOP 0.35f

/**
 * Safe single-engine speed (close to the minimum-power speed), m/s.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_V_OEI 35.0f

/* ---- Hover points and landing ---------------------------------------------------------------- */

/**
 * Distance from a hover or landing point that counts as over it, m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_CAPTURE_D 3.0f

/**
 * Ground speed below which a hover or landing point can be captured, m/s.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_CAPTURE_GS 1.5f

/**
 * Hover time at a hover point, ms.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_DWELL_MS 10000u

/**
 * Landing hover: largest height error before AUTO LAND, m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_LAND_DH 3.0f

/**
 * Landing hover: largest ground speed before AUTO LAND, m/s.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_LAND_GS 0.7f

/**
 * Landing hover: time stable before AUTO LAND, ms.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_LAND_STABLE_MS 3000u

/**
 * Landing hover: AUTO LAND after this time even if not yet stable, ms.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_LAND_WAIT_MS 20000u

/**
 * Landing hover: largest distance from the landing point for the late AUTO LAND, m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_LAND_WAIT_D 5.0f

/**
 * Descent rate to touchdown with one engine inoperative (FMS descent instead of AUTO LAND, whose
 * step to its descent rate would leave no torque margin), m/s.
 *
 * Source: analysis: FMS descent instead of AUTO LAND, whose step to its descent rate. Status:
 * imported.
 */
#define FMS_LAND_VS_OEI 0.4f

/**
 * Rate of change of the vertical-speed command of that descent, m/s^2.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_LAND_VS_RAMP 0.05f

/**
 * Time allowed for touchdown and landing hover in the time estimate, s.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_ETA_LAND 25.0f

/**
 * Fraction of the leg speed below which the ground speed is not used for the time estimate.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_ETA_FRAC 0.5f

/**
 * Lowest speed used for the time estimate, m/s.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_ETA_V_MIN 5.0f

/* ---- Stabilised approach and go-around ------------------------------------------------------- */

/**
 * Gates are monitored below this height above the landing point (decision height), m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_GATE_HGT 150.0f

/**
 * Gates are no longer monitored this close to the landing point (final deceleration), m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_GATE_D_MIN 60.0f

/**
 * Smallest glide-path gate (altitude off the path), m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_GATE_H_MIN 10.0f

/**
 * Glide-path gate per m of height above the landing point.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_GATE_H_K 0.15f

/**
 * Gate on ground speed above the target, m/s.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_GATE_V_FAST 8.0f

/**
 * Gate on ground speed below the target, m/s.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_GATE_V_SLOW 10.0f

/**
 * Gate on cross-track error, m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_GATE_XT 40.0f

/**
 * Time outside a gate before a go-around, ms.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_GATE_MS 2000u

/**
 * Missed-approach height above the landing point, m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_MA_HGT 150.0f

/**
 * Missed-approach ground speed, m/s.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_MA_SPD 30.0f

/**
 * The climb-out ends this close below the missed-approach altitude, m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_MA_CAPTURE 20.0f

/**
 * Distance of the re-entry fix before the landing point on the final track, m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_FIX_DIST 3000.0f

/**
 * Ground speed to the re-entry fix, m/s.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_FIX_SPD 35.0f

/**
 * Go-arounds flown with a new approach; after more, the FMS hovers at the missed-approach altitude
 * and leaves the landing to the pilot.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_GA_MAX 2u

/* ---- Monitors -------------------------------------------------------------------------------- */

/**
 * Bank command at its limit for this long reports a guidance limit, ms.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_LIM_MS 3000u

/**
 * The bank limit is monitored only this close to the path (leg line or turn arc), m: an intercept
 * from far off saturates the bank by design.
 *
 * Source: design: m: an intercept from far off saturates the bank by design. Status: assumed.
 */
#define FMS_LIM_XT 50.0f

/* ---- Process --------------------------------------------------------------------------------- */

/**
 * Largest number of other lanes whose route status is compared, count.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_PEERS 2u

/**
 * Other lanes that must agree among themselves before a lane takes their mission state.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_EQ_MIN_PEERS 2u

/**
 * Time a lane alone may differ from the agreeing other lanes before it takes their active leg and
 * phase, ms.
 *
 * longer than a sequencing step lag between lanes, 25 ms. Sized. Source: analysis. Status:
 * imported.
 */
#define FMS_EQ_MS 250u

/**
 * Time another lane may disagree on the active route, leg or phase (after equalisation) before the
 * disagreement is reported, ms.
 *
 * Sized. Source: analysis. Status: imported.
 */
#define FMS_DISAGREE_MS 1000u

/**
 * Execution budget of the FMS process, us.
 *
 * Source: analysis: Execution budget of the FMS process, us. Status: imported.
 */
#define FMS_BUDGET_US 300u

/**
 * Bytes in a serialised 32-bit field of the route CRC, bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_U32_BYTES 4u

/* ---- Navigation: ground elevation learned from the radar altimeter --------------------------- */

/**
 * Gain of the filter on the ground elevation learned from the radar altimeter, 1/s.
 *
 * Source: assumed. Status: assumed.
 */
#define NAV_K_GND 0.5f

/* ---- Height above ground: aerodrome elevation monitor ---------------------------------------- */

/**
 * Distance from the departure (route origin) or the landing point within which the ground under the
 * aircraft is taken to be that aerodrome, m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_ELEV_NEAR 500.0f

/**
 * Largest difference between the radar-learned ground elevation and the aerodrome elevation, m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_ELEV_TOL 30.0f

/**
 * Time the difference must persist to trip the monitor, ms.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_ELEV_MS 2000u

/**
 * Altitude off the vertical path in descent or approach that reports a guidance limit, m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_PATH_DEV_MAX 60.0f

/**
 * Overshoot past a hover or landing point that reports a sequencing error, m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_SEQ_OVERSHOOT 200.0f

/* ---- Telemetry ------------------------------------------------------------------------------- */

/**
 * Smallest distance used for a unit vector, m.
 *
 * Source: assumed. Status: assumed.
 */
#define FMS_EPS_D 0.1f

#endif /* FCS_FMS_PARAMS_H */
