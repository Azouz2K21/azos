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
#include "fcs_geo_params.h"

/* ---- Timing ---------------------------------------------------------------------------------- */

/**
 * FMS period, s.
 *
 * once per major frame, 40 Hz. Source: definition: AZOS_MAJOR_US, the FMS step runs once per major
 * frame (HLR-FCS-120).
 */
#define FMS_DT ((azos_f32)AZOS_MAJOR_US * 1.0e-6f)

/**
 * Number of FMS steps in ms milliseconds.
 *
 * rounded. Source: definition: milliseconds to FMS steps of AZOS_MAJOR_US, rounded to the nearest.
 */
#define FMS_STEPS(ms) ((((azos_u32)(ms) * 1000u) + (AZOS_MAJOR_US / 2u)) / AZOS_MAJOR_US)

/* ---- Route validation ------------------------------------------------------------------------ */

/**
 * Largest distance of a waypoint from the route's reference point, and longest leg, m.
 *
 * What single-precision metres hold (GEO_FRAME_MAX, 4000 km: 0.25 m resolution, frame arithmetic
 * good to 1.2 m). Not a limit of the navigation: positions are WGS-84 codes and every leg is flown
 * in the frame of its own end. A helicopter's fuel ends a flight long before. Valid range 1000.0 ..
 * 8.0e6 m. Source: analysis: long-range-navigation.md section 4 (error budget and limits).
 */
#define FMS_POS_MAX GEO_FRAME_MAX

/**
 * Metres of one unit of the uploaded altitudes (cm) and metres per second of one unit of the
 * uploaded speeds (cm/s), m.
 *
 * Valid range 0.0099 .. 0.0101 m. Source: icd: docs/icd/avionics-buses.md section 3, route
 * segments.
 */
#define FMS_CM 0.01f

/**
 * Lowest waypoint or origin altitude above mean sea level, m.
 *
 * Source: design: control-law-design.md 5.9 (altitudes with the origin elevation -500 to 6000 m).
 */
#define FMS_ALT_MIN (-500.0f)

/**
 * Highest waypoint or origin altitude above mean sea level, m.
 *
 * Source: design: control-law-design.md 5.9 (altitudes with the origin elevation -500 to 6000 m).
 */
#define FMS_ALT_MAX 6000.0f

/**
 * Lowest leg speed, m/s.
 *
 * Source: design: control-law-design.md 5.9 (speeds 5 to 75 m/s).
 */
#define FMS_SPD_MIN 5.0f

/**
 * Highest leg speed, m/s.
 *
 * the guidance speed-reference limit. Source: design: control-law-design.md 5.4, equal to
 * GUI_SPD_MAX, the guidance speed-reference limit.
 */
#define FMS_SPD_MAX 75.0f

/**
 * Shortest leg between two consecutive waypoints, m.
 *
 * Source: design: HLR-FCS-121.
 */
#define FMS_LEG_MIN 50.0f

/**
 * Shortest final leg (to the landing point), m: room to settle on the approach, m.
 *
 * Source: design: HLR-FCS-121.
 */
#define FMS_FINAL_MIN 500.0f

/**
 * Time a valid upload may wait for the other lanes to agree before it is rejected, ms.
 *
 * Source: design: HLR-FCS-122.
 */
#define FMS_AGREE_MS 1000u

/**
 * Route CRC-32: reflected polynomial.
 *
 * IEEE 802.3. Source: standard: IEEE 802.3 CRC-32, polynomial 0x04C11DB7 bit-reversed.
 */
#define FMS_CRC_POLY 0xEDB88320u

/**
 * Route CRC-32: initial register value and final exclusive-or.
 *
 * Source: standard: IEEE 802.3 CRC-32, initial value and final exclusive-or 0xFFFFFFFF.
 */
#define FMS_CRC_INIT 0xFFFFFFFFu

/**
 * Route CRC-32: bits per byte processed, bits.
 *
 * Source: definition: bits of a byte.
 */
#define FMS_CRC_BITS 8u

/**
 * Mask of the least significant byte of a word, mask.
 *
 * Source: definition: the 8 bits of a byte.
 */
#define FMS_BYTE_MASK 0xFFu

/* ---- Mode logic ------------------------------------------------------------------------------ */

/**
 * AP DISCONNECT annunciation after the FMS drops itself, ms.
 *
 * Long enough for the crew to see AP DISCONNECT. Source: assumed. Status: assumed.
 */
#define FMS_DISC_MS 2000u

/* ---- Lateral guidance (L1, Park, Deyst and How 2004) ----------------------------------------- */

/**
 * L1 distance per m/s of ground speed, s: zeta T / pi with damping 0.707 and period 20 s, s.
 *
 * Source: analysis: Park, Deyst and How, AIAA 2004-4900, L1 = zeta T V / pi with zeta 0.707 and T
 * 20 s.
 */
#define FMS_L1_PER_V 4.5f

/**
 * Shortest L1 distance, m.
 *
 * Source: design: control-law-design.md 5.9 (L1 = max(60 m, 4.5 s x V)).
 */
#define FMS_L1_MIN 60.0f

/**
 * Lateral acceleration gain of the L1 law (a = K V^2 sin(eta) / L1), dimensionless.
 *
 * Source: analysis: Park, Deyst and How, AIAA 2004-4900, a = 2 V^2 sin(eta) / L1.
 */
#define FMS_L1_GAIN 2.0f

/**
 * Largest bank command of the FMS, rad.
 *
 * Source: design: HLR-FCS-125.
 */
#define FMS_PHI_MAX (30.0f * 0.0174532925f)

/**
 * Bank used to plan fly-by turns, rad.
 *
 * Source: design: HLR-FCS-124.
 */
#define FMS_PHI_TURN (20.0f * 0.0174532925f)

/**
 * Bank-command rate limit, rad/s.
 *
 * Source: design: HLR-FCS-125.
 */
#define FMS_PHI_RATE (10.0f * 0.0174532925f)

/**
 * Largest track change flown as a fly-by turn; larger changes are flown over, rad.
 *
 * Source: design: HLR-FCS-124.
 */
#define FMS_TURN_MAX (120.0f * 0.0174532925f)

/**
 * Smallest track change flown as a turn; smaller changes are sequenced at the waypoint, rad.
 *
 * Source: design: HLR-FCS-124.
 */
#define FMS_TURN_MIN (1.0f * 0.0174532925f)

/**
 * Cross-track error, as a fraction of L1, beyond which the path is intercepted at 45 deg.
 *
 * 1 / sqrt(2): the L1 reference point and the 45-deg intercept point coincide there. Source:
 * analysis: with the reference point L1 ahead, a cross-track error of L1 / sqrt(2) gives the 45 deg
 * intercept of HLR-FCS-125.
 */
#define FMS_ICPT_FRAC 0.70710678f

/**
 * Largest angle around a turn's centre between the aircraft and its reference point, rad.
 *
 * A quarter turn: the reference point stays on the near half of the turn circle. Source: assumed.
 * Status: assumed.
 */
#define FMS_ARC_AHEAD_MAX 1.5707963f

/**
 * Lowest speed used to plan a turn, m/s.
 *
 * Source: design: control-law-design.md 5.9 (turns planned at the present ground speed, at least 10
 * m/s).
 */
#define FMS_TURN_V_MIN 10.0f

/**
 * Largest fraction of either adjacent leg taken by a fly-by turn's lead distance.
 *
 * Source: design: HLR-FCS-124 (lead at most half of either leg).
 */
#define FMS_TURN_LEAD_FRAC 0.5f

/**
 * Low-speed cross-track gain: lateral speed per m of cross-track error, 1/s.
 *
 * Source: design: control-law-design.md 5.9 (0.2 /s times the cross-track error at low speed).
 */
#define FMS_K_XT 0.2f

/**
 * Low-speed cross-track speed limit, m/s.
 *
 * Source: design: control-law-design.md 5.9 (at most 3 m/s across).
 */
#define FMS_VXT_MAX 3.0f

/* ---- Vertical guidance ----------------------------------------------------------------------- */

/**
 * Altitude-error gain of the vertical path, 1/s.
 *
 * Source: design: control-law-design.md 5.9 (0.25 /s times the altitude error).
 */
#define FMS_K_H 0.25f

/**
 * Look-ahead used for the vertical feed-forward, s.
 *
 * Source: design: control-law-design.md 5.9 (rate of change of the target over 2 s of flight).
 */
#define FMS_T_LOOK 2.0f

/**
 * Largest climb rate in forward flight, m/s.
 *
 * Source: design: HLR-FCS-126.
 */
#define FMS_CLIMB_MAX 4.0f

/**
 * Climb rate allowed in the hover (rising linearly to FMS_CLIMB_MAX at FMS_CLIMB_V), m/s.
 *
 * Source: design: HLR-FCS-126.
 */
#define FMS_CLIMB_HOVER 1.5f

/**
 * Ground speed from which the full climb rate is allowed, m/s.
 *
 * Source: design: control-law-design.md 5.9 (1.5 m/s in the hover rising to 4 m/s at 15 m/s).
 */
#define FMS_CLIMB_V 15.0f

/**
 * Largest climb rate with one engine inoperative, m/s.
 *
 * Source: design: HLR-FCS-130.
 */
#define FMS_CLIMB_OEI 1.0f

/**
 * Largest descent rate, m/s.
 *
 * Source: design: HLR-FCS-126.
 */
#define FMS_DESC_MAX 4.0f

/**
 * Gradient of en-route descents (4 deg), m/m.
 *
 * Source: design: HLR-FCS-126 (tan 4 deg).
 */
#define FMS_TAN_DESC 0.0699268f

/**
 * Gradient of the final approach glide path (7 deg), m/m.
 *
 * Source: design: HLR-FCS-128 (tan 7 deg).
 */
#define FMS_TAN_APP 0.1227846f

/**
 * Hover height above the landing point at the end of the approach, m.
 *
 * Source: design: HLR-FCS-128.
 */
#define FMS_HOVER_HGT 15.0f

/**
 * Lowest height above the ground of the vertical path (radar height floor), m.
 *
 * Source: design: HLR-FCS-126.
 */
#define FMS_FLOOR_HGT 15.0f

/**
 * Distance of the final approach fix from the landing point, m.
 *
 * Source: design: HLR-FCS-127.
 */
#define FMS_D_FAF 2000.0f

/**
 * CLIMB becomes CRUISE within this distance below the altitude target, m.
 *
 * Hysteresis between CLIMB and CRUISE, larger than the altitude hold error. Source: assumed.
 * Status: assumed.
 */
#define FMS_CRZ_CAPTURE 5.0f

/**
 * CRUISE becomes CLIMB more than this distance below the altitude target, m.
 *
 * Hysteresis between CLIMB and CRUISE, larger than the altitude hold error. Source: assumed.
 * Status: assumed.
 */
#define FMS_CRZ_LEAVE 30.0f

/**
 * The altitude target counts as a descent this far below the leg level, m.
 *
 * Altitude noise must not turn a level leg into a descent. Source: assumed. Status: assumed.
 */
#define FMS_DESC_MARGIN 1.0f

/* ---- Speed schedule -------------------------------------------------------------------------- */

/**
 * Approach ground speed at the final approach fix, m/s.
 *
 * Source: design: HLR-FCS-127.
 */
#define FMS_V_APP 25.0f

/**
 * Deceleration before the final approach fix, m/s^2.
 *
 * Source: design: HLR-FCS-127.
 */
#define FMS_A_SLOW 0.3f

/**
 * Deceleration to the hover on the final approach and at hover points, m/s^2.
 *
 * Source: design: HLR-FCS-127.
 */
#define FMS_A_FIN 0.4f

/**
 * Speed per m of distance close to a stop (position-capture gain), 1/s.
 *
 * Position-capture gain; set in the mission scenarios. Source: assumed. Status: assumed.
 */
#define FMS_K_STOP 0.35f

/**
 * Safe single-engine speed (close to the minimum-power speed), m/s.
 *
 * Source: design: HLR-FCS-130.
 */
#define FMS_V_OEI 35.0f

/* ---- Hover points and landing ---------------------------------------------------------------- */

/**
 * Distance from a hover or landing point that counts as over it, m.
 *
 * Source: design: HLR-FCS-128 (within 3 m of the point).
 */
#define FMS_CAPTURE_D 3.0f

/**
 * Ground speed below which a hover or landing point can be captured, m/s.
 *
 * Source: design: control-law-design.md 5.9 (within 3 m of the landing point and below 1.5 m/s).
 */
#define FMS_CAPTURE_GS 1.5f

/**
 * Hover time at a hover point, ms.
 *
 * Source: design: HLR-FCS-124.
 */
#define FMS_DWELL_MS 10000u

/**
 * Landing hover: largest height error before AUTO LAND, m.
 *
 * Source: design: HLR-FCS-128.
 */
#define FMS_LAND_DH 3.0f

/**
 * Landing hover: largest ground speed before AUTO LAND, m/s.
 *
 * Source: design: HLR-FCS-128.
 */
#define FMS_LAND_GS 0.7f

/**
 * Landing hover: time stable before AUTO LAND, ms.
 *
 * Source: design: HLR-FCS-128.
 */
#define FMS_LAND_STABLE_MS 3000u

/**
 * Landing hover: AUTO LAND after this time even if not yet stable, ms.
 *
 * Source: design: control-law-design.md 5.9 (or after 20 s within 5 m of the point).
 */
#define FMS_LAND_WAIT_MS 20000u

/**
 * Landing hover: largest distance from the landing point for the late AUTO LAND, m.
 *
 * Source: design: control-law-design.md 5.9 (or after 20 s within 5 m of the point).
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
 * Smooth start of the one-engine-inoperative descent; set in the mission scenarios. Source:
 * assumed. Status: assumed.
 */
#define FMS_LAND_VS_RAMP 0.05f

/**
 * Time allowed for touchdown and landing hover in the time estimate, s.
 *
 * Time estimate only (display); measured roughly in the mission scenarios. Source: assumed. Status:
 * assumed.
 */
#define FMS_ETA_LAND 25.0f

/**
 * Fraction of the leg speed below which the ground speed is not used for the time estimate.
 *
 * Time estimate only (display). Source: assumed. Status: assumed.
 */
#define FMS_ETA_FRAC 0.5f

/**
 * Lowest speed used for the time estimate, m/s.
 *
 * Time estimate only (display): no division by a small speed. Source: assumed. Status: assumed.
 */
#define FMS_ETA_V_MIN 5.0f

/* ---- Stabilised approach and go-around ------------------------------------------------------- */

/**
 * Gates are monitored below this height above the landing point (decision height), m.
 *
 * Source: design: HLR-FCS-129.
 */
#define FMS_GATE_HGT 150.0f

/**
 * Gates are no longer monitored this close to the landing point (final deceleration), m.
 *
 * Source: design: control-law-design.md 5.9 (more than 60 m to go).
 */
#define FMS_GATE_D_MIN 60.0f

/**
 * Smallest glide-path gate (altitude off the path), m.
 *
 * Source: design: HLR-FCS-129.
 */
#define FMS_GATE_H_MIN 10.0f

/**
 * Glide-path gate per m of height above the landing point.
 *
 * Source: design: HLR-FCS-129 (15 % of the height).
 */
#define FMS_GATE_H_K 0.15f

/**
 * Gate on ground speed above the target, m/s.
 *
 * Source: design: HLR-FCS-129.
 */
#define FMS_GATE_V_FAST 8.0f

/**
 * Gate on ground speed below the target, m/s.
 *
 * Source: design: HLR-FCS-129.
 */
#define FMS_GATE_V_SLOW 10.0f

/**
 * Gate on cross-track error, m.
 *
 * Source: design: HLR-FCS-129.
 */
#define FMS_GATE_XT 40.0f

/**
 * Time outside a gate before a go-around, ms.
 *
 * Source: design: HLR-FCS-129.
 */
#define FMS_GATE_MS 2000u

/**
 * Missed-approach height above the landing point, m.
 *
 * Source: design: HLR-FCS-129.
 */
#define FMS_MA_HGT 150.0f

/**
 * Missed-approach ground speed, m/s.
 *
 * Source: design: HLR-FCS-129.
 */
#define FMS_MA_SPD 30.0f

/**
 * The climb-out ends this close below the missed-approach altitude, m.
 *
 * The climb-out ends close to the missed-approach altitude; set in the mission scenarios. Source:
 * assumed. Status: assumed.
 */
#define FMS_MA_CAPTURE 20.0f

/**
 * Distance of the re-entry fix before the landing point on the final track, m.
 *
 * Source: design: HLR-FCS-129.
 */
#define FMS_FIX_DIST 3000.0f

/**
 * Ground speed to the re-entry fix, m/s.
 *
 * Speed of the repositioning to the re-entry fix, the safe single-engine speed of HLR-FCS-130.
 * Source: assumed. Status: assumed.
 */
#define FMS_FIX_SPD 35.0f

/**
 * Go-arounds flown with a new approach; after more, the FMS hovers at the missed-approach altitude
 * and leaves the landing to the pilot, count.
 *
 * Source: design: HLR-FCS-129 (after two go-arounds).
 */
#define FMS_GA_MAX 2u

/* ---- Monitors -------------------------------------------------------------------------------- */

/**
 * Bank command at its limit for this long reports a guidance limit, ms.
 *
 * Source: design: HLR-FCS-132.
 */
#define FMS_LIM_MS 3000u

/**
 * The bank limit is monitored only this close to the path (leg line or turn arc), m.
 *
 * An intercept from far off saturates the bank by design. Source: design: control-law-design.md 5.9
 * (bank at its limit for 3 s within 50 m of the path).
 */
#define FMS_LIM_XT 50.0f

/* ---- Process --------------------------------------------------------------------------------- */

/**
 * Largest number of other lanes whose route status is compared, count.
 *
 * Source: definition: HAL_LANES - 1, the other lanes of a triplex.
 */
#define FMS_PEERS 2u

/**
 * Other lanes that must agree among themselves before a lane takes their mission state, count.
 *
 * Source: design: HLR-FCS-212 (two other operating lanes).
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
 * Source: definition: bytes of a 32-bit field.
 */
#define FMS_U32_BYTES 4u

/* ---- Navigation: ground elevation learned from the radar altimeter --------------------------- */

/**
 * Gain of the filter on the ground elevation learned from the radar altimeter, 1/s.
 *
 * Filter of the ground elevation learned from the radar altimeter; set in the mission scenarios.
 * Source: assumed. Status: assumed.
 */
#define NAV_K_GND 0.5f

/* ---- Height above ground: aerodrome elevation monitor ---------------------------------------- */

/**
 * Distance from the departure (route origin) or the landing point within which the ground under the
 * aircraft is taken to be that aerodrome, m.
 *
 * Source: design: control-law-design.md 5.9 (within 500 m of the aerodrome).
 */
#define FMS_ELEV_NEAR 500.0f

/**
 * Largest difference between the radar-learned ground elevation and the aerodrome elevation, m.
 *
 * Source: design: HLR-FCS-134.
 */
#define FMS_ELEV_TOL 30.0f

/**
 * Time the difference must persist to trip the monitor, ms.
 *
 * Source: design: HLR-FCS-134.
 */
#define FMS_ELEV_MS 2000u

/**
 * Altitude off the vertical path in descent or approach that reports a guidance limit, m.
 *
 * Source: design: HLR-FCS-132.
 */
#define FMS_PATH_DEV_MAX 60.0f

/**
 * Overshoot past a hover or landing point that reports a sequencing error, m.
 *
 * Source: design: control-law-design.md 5.9 (a stop point overflown by more than 200 m).
 */
#define FMS_SEQ_OVERSHOOT 200.0f

/* ---- Climb speed ----------------------------------------------------------------------------- */

/**
 * Climb speed: the speed target is not above it while the mission climbs to its altitude target,
 * m/s.
 *
 * At 50 m/s the helicopter model has the power for the largest climb rate (4 m/s, a gradient of 8
 * %) within the engine limits from sea level to 4000 m at 2700 kg; at 70 m/s near sea level the
 * cruise takes nearly all of it and the climb is 1 m/s (1.5 %), under the 3.3 % the climb-out is
 * planned and monitored with. Valid range 20.0 .. 75.0 m/s. Source: analysis: mission-planning.md
 * section 4.
 */
#define FMS_V_CLIMB 50.0f

/**
 * Descent speed: the speed target is not above it in DESCENT and APPROACH, m/s.
 *
 * The descent path is 4 deg: at 50 m/s it takes 3.5 m/s of the 4 m/s descent rate limit
 * (FMS_DESC_MAX), with 0.5 m/s in hand to come back onto it; at 65 m/s it takes 4.5 m/s, and the
 * aircraft falls behind the path (60 m and the path-limit fault after 2 minutes). Above 57 m/s the
 * path cannot be held at all. Valid range 20.0 .. 57.0 m/s. Source: analysis: mission-planning.md
 * section 6.
 */
#define FMS_V_DESC 50.0f

/**
 * The mission is climbing when its altitude target is more than this above the aircraft, m.
 *
 * Above the altitude error of the cruise (a few metres) and of a turn; a step of the altitude
 * target of less is flown at the cruise speed with what power is in hand. Valid range 5.0 .. 500.0
 * m. Source: design: mission-planning.md section 6.
 */
#define FMS_CLIMB_BAND 50.0f

/**
 * The climb has ended when the altitude target is less than this above the aircraft, m.
 *
 * Hysteresis against FMS_CLIMB_BAND: the acceleration to the cruise speed starts when the level is
 * nearly reached and does not stop for the height it costs. Valid range 1.0 .. 100.0 m. Source:
 * design: mission-planning.md section 6.
 */
#define FMS_CLIMB_BAND_OFF 15.0f

/**
 * Rate at which the speed target above the climb speed is granted, and taken back, m/s2.
 *
 * 0.25 m/s2 at 60 m/s and 2700 kg takes 40 kW, within the power a fast cruise leaves (11 % of 674
 * kW at 70 m/s and 1000 m); at the guidance's own acceleration the same aircraft lost 60 m in the
 * level-off and cycled between the climb and the acceleration. Valid range 0.02 .. 2.0 m/s2.
 * Source: analysis: mission-planning.md section 4.
 */
#define FMS_ACCEL_CRZ 0.25f

/**
 * The speed target above the climb speed rises while the altitude target is less than this above
 * the aircraft, m.
 *
 * The altitude error of a cruise with power in hand is under 3 m. Valid range 0.5 .. 50.0 m.
 * Source: design: mission-planning.md section 6.
 */
#define FMS_ACCEL_UP_LO 5.0f

/**
 * The speed target above the climb speed falls while the altitude target is more than this above
 * the aircraft, m.
 *
 * Altitude before speed: an aircraft that cannot hold its level at the speed asked for is slowed
 * until it can, well before the 30 m of the minimum safe altitude monitor and the 50 m of the climb
 * state. Valid range 1.0 .. 100.0 m. Source: design: mission-planning.md section 6.
 */
#define FMS_ACCEL_UP_HI 15.0f

/* ---- Minimum safe altitude ------------------------------------------------------------------- */

/**
 * Height below the minimum safe altitude at which the aircraft is reported below it, m.
 *
 * 100 ft: the altitude-keeping tolerance of instrument flight, three times the largest altitude
 * error of the FMS in cruise and on its descent path in the mission tests (10 m), so the monitor is
 * silent on a mission flown as planned. Valid range 5.0 .. 150.0 m. Source: design:
 * mission-planning.md section 6.
 */
#define FMS_MSA_TOL 30.0f

/**
 * Time below the minimum safe altitude before it is reported, ms.
 *
 * Longer than a gust or a transient of the altitude estimate, short against the 30 m of margin at
 * the largest descent rate (4 m/s). Valid range 500 .. 20000 ms. Source: design:
 * mission-planning.md section 6.
 */
#define FMS_MSA_MS 3000u

/**
 * Gradient of the climb-out line, from the place and altitude at which the mission started, below
 * which the en-route minimum does not apply yet, m/m.
 *
 * The procedure design gradient of an instrument departure, 3.3 %: an aircraft above that line is
 * climbing out as a departure is designed to be flown. The FMS climbs at 4 m/s, 4.4 % at 90 m/s of
 * ground speed and more when slower, so it stays above the line; with one engine out (1 m/s) it
 * does not, and the caution is due. Valid range 0.01 .. 0.1 m/m. Source: standard: ICAO Doc 8168
 * (PANS-OPS) Volume II, departure procedures, procedure design gradient 3.3 %.
 */
#define FMS_MSA_CLIMB_GRAD 0.033f

/* ---- Telemetry ------------------------------------------------------------------------------- */

/**
 * Smallest distance used for a unit vector, m.
 *
 * Smallest distance for a unit vector, far below the position noise. Source: assumed. Status:
 * assumed.
 */
#define FMS_EPS_D 0.1f

/* ---- Fuel at the destination ----------------------------------------------------------------- */

/**
 * Final reserve: the fuel for this time at the present burn must be on board at the destination, s.
 *
 * An IFR flight in a helicopter carries the fuel to fly to the first point of intended landing and
 * after that for 30 minutes at normal cruising speed; the routes of the flight management are flown
 * at IFR minimum levels (HLR-FCS-255), so the IFR reserve applies. (VFR rotorcraft: 20 minutes, 14
 * CFR 91.151(b).). Valid range 600.0 .. 3600.0 s. Source: standard: 14 CFR 91.167(a)(3) (IFR fuel
 * requirements, helicopters: 30 minutes); ICAO Annex 6 Part III, Section II, 2.3.6.3.
 */
#define FMS_FUEL_RESERVE_S 1800.0f

/**
 * Time the predicted fuel at the destination is below the final reserve before it is reported, ms.
 *
 * Longer than the fuel-flow filter (10 s) and a speed change at a waypoint: the prediction moves
 * with the burn and the ground speed. Valid range 1000 .. 300000 ms. Source: design:
 * mission-planning.md section 8.
 */
#define FMS_FUEL_MS 30000u

/**
 * The fuel caution clears when the prediction is this much above the final reserve, kg.
 *
 * About 1.5 minutes of cruise burn: above the ripple of the filtered quantity and burn. Valid range
 * 0.0 .. 50.0 kg. Source: design: mission-planning.md section 8.
 */
#define FMS_FUEL_HYST 5.0f

/**
 * Seconds in an hour (fuel burn is in kg/h), s/h.
 *
 * Valid range 3600.0 .. 3600.0 s/h. Source: definition.
 */
#define FMS_S_PER_H 3600.0f

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((FMS_MSA_MS) >= 500u) && ((FMS_MSA_MS) <= 20000u), prm_FMS_MSA_MS);
AZOS_STATIC_ASSERT(((FMS_FUEL_MS) >= 1000u) && ((FMS_FUEL_MS) <= 300000u), prm_FMS_FUEL_MS);

#endif /* FCS_FMS_PARAMS_H */
