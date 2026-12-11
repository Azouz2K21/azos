/* GENERATED from params/fcs_guid.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_guid_params.h
 * @brief Guidance parameters (fcs_guidance.c): command models, outer-loop gains, mode thresholds
 *        and the collective protections.
 *
 * Units are SI: m, m/s, m/s^2, rad, rad/s, 1/s; collective is a fraction of its 0 .. 1 travel.
 * Values given in degrees (unit deg or deg/s) are multiplied by FCS_D2R where they are used, so
 * that the product keeps the order of evaluation of the code. docs/design/control-law-design.md
 * section 5 describes the guidance and analyses the loops.
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/fcs_guid.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-GUID-001 fcs_guid_params.h shall define each parameter of params/fcs_guid.ini
 *      with the value and type written there, and the compilation shall stop when an integer
 *      parameter is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_GUID_PARAMS_H
#define FCS_GUID_PARAMS_H

#include "fcs_types.h"

/* ---- Velocity loop (control-law-design.md 5.2) ----------------------------------------------- */

/**
 * Time constant of the velocity command model, s.
 *
 * A step of the stick gives a smooth, predictable acceleration. Valid range 0.1 .. 10 s. Source:
 * design: control-law-design.md 5.2.
 */
#define GUI_VEL_TAU 1.0f

/**
 * Largest acceleration of the velocity command model, m/s^2.
 *
 * Valid range 0 .. 10 m/s^2. Source: design: control-law-design.md 5.2.
 */
#define GUI_VEL_ACC_LIM 2.0f

/**
 * Velocity loop gain, 1/s.
 *
 * With GUI_KIV the loop is s^2 + 0.5 s + 0.08: omega_n 0.28 rad/s, zeta 0.88, about seven times
 * slower than the pitch attitude loop, so the two loops can be designed separately. Valid range 0
 * .. 10 1/s. Source: design: control-law-design.md 5.2.
 */
#define GUI_KV 0.5f

/**
 * Velocity loop integral gain, 1/s^2.
 *
 * See GUI_KV. Valid range 0 .. 10 1/s^2. Source: design: control-law-design.md 5.2.
 */
#define GUI_KIV 0.08f

/**
 * Velocity integrator limit (anti-windup), m/s^2.
 *
 * Valid range 0 .. 10 m/s^2. Source: design: control-law-design.md 3.7.
 */
#define GUI_VINT_MAX 2.5f

/* ---- Low speed: TRC, position hold and waypoints (control-law-design.md 5.3) ----------------- */

/**
 * Pitch command at full aft cyclic without valid velocity (attitude command, attitude hold), deg.
 *
 * Valid range 0 .. 45 deg. Source: design: control-law-design.md 5.3.
 */
#define GUI_ACAH_PITCH_DEG 15.0f

/**
 * Bank command at full lateral cyclic without valid velocity, deg.
 *
 * Valid range 0 .. 45 deg. Source: design: control-law-design.md 5.3.
 */
#define GUI_ACAH_BANK_DEG 20.0f

/**
 * Forward speed target at full longitudinal cyclic (translational-rate command), m/s.
 *
 * Valid range 0 .. 50 m/s. Source: design: control-law-design.md 5.3.
 */
#define GUI_TRC_VX_MAX 18.0f

/**
 * Sideways speed target at full lateral cyclic, m/s.
 *
 * Valid range 0 .. 50 m/s. Source: design: control-law-design.md 5.3.
 */
#define GUI_TRC_VY_MAX 8.0f

/**
 * Tail-wind component (ground speed along the heading less the voted airspeed) below which the
 * translational-rate speed range is not extended, m/s.
 *
 * Above the pitot-static error at low speed (rotor downwash, about 2 m/s), so that calm air leaves
 * the range at GUI_TRC_VX_MAX. Valid range 0 .. 20 m/s. Source: design: control-law-design.md 5.3.
 * Status: assumed.
 */
#define GUI_TRC_TAIL_DEAD 3.0f

/**
 * Extension of the forward speed range per m/s of tail-wind component above GUI_TRC_TAIL_DEAD, up
 * to the whole component.
 *
 * The whole tail wind is added from twice the dead band (6 m/s) up, so full forward cyclic always
 * reaches GUI_TRC_VX_MAX of airspeed, above the forward-flight entry speed MOD_FWD_ENTER. Valid
 * range 1 .. 10. Source: design: control-law-design.md 5.3. Status: assumed.
 */
#define GUI_TRC_TAIL_GAIN 2.0f

/**
 * Largest extension of the forward speed range, m/s.
 *
 * Valid range 0 .. 60 m/s. Source: design: control-law-design.md 5.3. Status: assumed.
 */
#define GUI_TRC_TAIL_MAX 30.0f

/**
 * Time constant of the filter of the tail-wind component, s.
 *
 * Slower than the pitot-static noise at low speed, faster than the acceleration to forward flight.
 * Valid range 0.1 .. 30 s. Source: design: control-law-design.md 5.3. Status: assumed.
 */
#define GUI_TRC_TAIL_TAU 2.0f

/**
 * Low-speed NAV: speed toward the waypoint per metre of distance (at most the selected speed), 1/s.
 *
 * Valid range 0 .. 10 1/s. Source: design: control-law-design.md 5.3.
 */
#define GUI_K_NAV 0.3f

/**
 * Distance to the waypoint below which no direction toward it is computed, m.
 *
 * The direction divides by the distance; the waypoint is captured at GUI_WP_CAPTURE anyway. Valid
 * range 0 .. 3 m. Source: definition.
 */
#define GUI_NAV_DIST_MIN 0.1f

/**
 * Distance at which low-speed NAV changes to HOVER with the position held at the waypoint, m.
 *
 * Valid range 0 .. 100 m. Source: design: control-law-design.md 5.3.
 */
#define GUI_WP_CAPTURE 3.0f

/**
 * Position hold gain (velocity target per metre of position error), 1/s.
 *
 * Valid range 0 .. 10 1/s. Source: design: control-law-design.md 5.3.
 */
#define GUI_KPOS 0.35f

/**
 * Largest velocity target of position hold, m/s.
 *
 * Valid range 0 .. 20 m/s. Source: design: control-law-design.md 5.3.
 */
#define GUI_POS_VMAX 5.0f

/**
 * Ground speed below which position hold engages at the present position, m/s.
 *
 * Valid range 0 .. 5 m/s. Source: design: control-law-design.md 5.3.
 */
#define GUI_PHOLD_GS 0.5f

/**
 * Ground speed below which position hold engages with HOVER, m/s.
 *
 * Valid range 0 .. 5 m/s. Source: design: control-law-design.md 5.3.
 */
#define GUI_PHOLD_GS_HOVER 1.0f

/**
 * Deceleration of HOVER (automatic hover), and the rate at which it winds the speed reference down
 * in forward flight, m/s^2.
 *
 * Valid range 0 .. 5 m/s^2. Source: design: control-law-design.md 5.3.
 */
#define GUI_AH_DECEL 1.5f

/* ---- Forward flight: speed and bank (control-law-design.md 5.4) ------------------------------ */

/**
 * Largest speed reference, m/s.
 *
 * Valid range 0 .. 100 m/s. Source: design: control-law-design.md 5.4.
 */
#define GUI_SPD_MAX 75.0f

/**
 * Speed reference change per unit longitudinal stick (speed beep), m/s^2.
 *
 * Valid range 0 .. 10 m/s^2. Source: design: control-law-design.md 5.4.
 */
#define GUI_SPD_ACC_STICK 2.5f

/**
 * Speed reference change rate of SPD, NAV and the FMS, m/s^2.
 *
 * Valid range 0 .. 10 m/s^2. Source: design: control-law-design.md 5.4.
 */
#define GUI_SPD_ACC_AP 1.5f

/**
 * Forward-flight NAV: deceleration that brings the speed down to stop at GUI_NAV_STOP_DIST before
 * the waypoint, m/s^2.
 *
 * Valid range 0.1 .. 5 m/s^2. Source: design: control-law-design.md 5.4.
 */
#define GUI_NAV_DECEL 0.8f

/**
 * Twice GUI_NAV_DECEL: the NAV speed target is sqrt(GUI_NAV_2DECEL x (distance -
 * GUI_NAV_STOP_DIST)), m/s^2.
 *
 * v^2 = 2 a d for a constant deceleration a over the distance d. Valid range 0.2 .. 10 m/s^2.
 * Source: definition.
 */
#define GUI_NAV_2DECEL (2.0f * GUI_NAV_DECEL)

/**
 * Distance before the waypoint at which the forward-flight NAV speed target reaches zero, m.
 *
 * Valid range 0 .. 1000 m. Source: design: control-law-design.md 5.4.
 */
#define GUI_NAV_STOP_DIST 40.0f

/**
 * Largest distance used for the forward-flight NAV speed target, m.
 *
 * Only bounds the argument of the square root: farther than any route, and the speed target is
 * limited to the selected speed. Valid range 1000 .. 1.0e7 m. Source: definition.
 */
#define GUI_NAV_DIST_MAX 1.0e6f

/**
 * Decay per frame of the lateral velocity integrator in forward flight (1 % per frame).
 *
 * In forward flight the velocity loop runs on the forward axis only and its bank output is
 * discarded. Valid range 0 .. 1. Source: design: control-law-design.md 5.4.
 */
#define GUI_VY_INT_DECAY 0.99f

/**
 * Bank below which forward-flight heading hold engages at the present heading, rad.
 *
 * Valid range 0 .. 0.5 rad. Source: design: control-law-design.md 5.4.
 */
#define GUI_HDG_CAPTURE_BANK (5.0f * FCS_D2R)

/**
 * Forward-flight heading hold: bank command per radian of heading error, rad/rad.
 *
 * First-order heading loop with its pole at 2 g / V, 0.49 rad/s at 40 m/s. Valid range 0 .. 10
 * rad/rad. Source: design: control-law-design.md 5.5.
 */
#define GUI_K_PSI_PHI 2.0f

/**
 * Largest bank command of heading hold, rad.
 *
 * Valid range 0 .. 1 rad. Source: design: control-law-design.md 5.8.
 */
#define GUI_PHI_HDG_LIM (20.0f * FCS_D2R)

/**
 * Integral gain of forward-flight heading hold (heading error to bank trim), 1/s.
 *
 * Straight flight without sideslip needs a small bank against the tail rotor side force (about 2.3
 * deg left at 50 m/s), which a proportional loop could only hold with a steady heading error. Valid
 * range 0 .. 1 1/s. Source: design: control-law-design.md 5.4.
 */
#define GUI_K_PSI_I 0.08f

/**
 * Heading error within which the bank trim integrates, rad.
 *
 * Valid range 0 .. 0.5 rad. Source: design: control-law-design.md 5.4.
 */
#define GUI_PSI_I_BAND (5.0f * 0.0174532925f)

/**
 * Largest bank trim of forward-flight heading hold, rad.
 *
 * Valid range 0 .. 0.5 rad. Source: design: control-law-design.md 5.4.
 */
#define GUI_PHI_TRIM_MAX (5.0f * 0.0174532925f)

/* ---- Yaw: heading hold and turn coordination (control-law-design.md 5.5) --------------------- */

/**
 * Smallest speed used to turn a lateral acceleration into a turn rate, m/s.
 *
 * Keeps the turn rate finite; below the forward-flight exit speed (MOD_FWD_EXIT, 10 m/s) the
 * low-speed yaw law runs. The speed is the true airspeed when it is valid, else the ground speed
 * along the heading. Valid range 1 .. 50 m/s. Source: design: control-law-design.md 5.5.
 */
#define GUI_V_COORD_MIN 10.0f

/**
 * Bandwidth of the filter on the lateral specific force used for turn coordination, 1/s.
 *
 * Valid range 0 .. 100 1/s. Source: design: control-law-design.md 5.5.
 */
#define GUI_K_AY 1.0f

/**
 * Ground speed above which the nose is turned toward the ground track, m/s.
 *
 * Valid range 0 .. 50 m/s. Source: design: control-law-design.md 5.5.
 */
#define GUI_BETA_V_MIN 10.0f

/**
 * Track-minus-heading (sideslip over the ground) to yaw rate, 1/s.
 *
 * There is no sideslip sensor: in a crosswind the nose follows the track and the sideslip equals
 * the drift angle. Valid range 0 .. 10 1/s. Source: design: control-law-design.md 5.5.
 */
#define GUI_K_BETA 0.2f

/**
 * Largest yaw rate added to turn the nose toward the ground track, rad/s.
 *
 * Valid range 0 .. 1 rad/s. Source: design: control-law-design.md 5.5.
 */
#define GUI_R_BETA (3.0f * 0.0174532925f)

/**
 * Yaw rate added at full pedal in forward flight, rad/s.
 *
 * Valid range 0 .. 2 rad/s. Source: design: control-law-design.md 5.5.
 */
#define GUI_R_PEDAL_FWD (10.0f * FCS_D2R)

/**
 * Yaw rate at full pedal at low speed and in DEGRADED law, rad/s.
 *
 * Valid range 0 .. 2 rad/s. Source: design: control-law-design.md 5.5.
 */
#define GUI_R_PEDAL (30.0f * FCS_D2R)

/**
 * Yaw rate below which low-speed heading hold engages at the present heading, rad/s.
 *
 * Valid range 0 .. 1 rad/s. Source: design: control-law-design.md 5.5.
 */
#define GUI_HDG_CAPTURE_RATE (3.0f * FCS_D2R)

/**
 * Low-speed heading hold: yaw rate per radian of heading error, 1/s.
 *
 * Heading loop pole at 1.5 rad/s. Valid range 0 .. 10 1/s. Source: design: control-law-design.md
 * 5.5.
 */
#define GUI_K_PSI_R 1.5f

/**
 * Largest yaw-rate command of low-speed heading hold, rad/s.
 *
 * Valid range 0 .. 2 rad/s. Source: design: control-law-design.md 5.8.
 */
#define GUI_R_HDG_LIM (20.0f * FCS_D2R)

/**
 * Distance to the waypoint beyond which low-speed NAV sets the held heading to the bearing, m.
 *
 * Valid range 0 .. 1000 m. Source: design: control-law-design.md 5.5.
 */
#define GUI_NAV_HDG_DIST 10.0f

/* ---- Heave: vertical speed and height (control-law-design.md 5.6) ---------------------------- */

/**
 * Climb rate of AUTO T/O, m/s.
 *
 * Valid range 0 .. 7.5 m/s. Source: design: control-law-design.md 5.6.
 */
#define GUI_AUTO_TO_RATE 1.5f

/**
 * Height above ground at which AUTO T/O changes to altitude hold, m.
 *
 * Valid range 0 .. 100 m. Source: design: control-law-design.md 5.6.
 */
#define GUI_AUTO_TO_HEIGHT 10.0f

/**
 * Height above ground below which AUTO LAND descends at GUI_AUTOLAND_SINK_LOW, m.
 *
 * Valid range 0 .. 100 m. Source: design: control-law-design.md 5.6.
 */
#define GUI_AUTOLAND_HEIGHT 5.0f

/**
 * Descent rate of AUTO LAND above GUI_AUTOLAND_HEIGHT, m/s.
 *
 * Valid range 0 .. 5 m/s. Source: design: control-law-design.md 5.6.
 */
#define GUI_AUTOLAND_SINK 1.0f

/**
 * Descent rate of AUTO LAND below GUI_AUTOLAND_HEIGHT or without a valid height above ground, m/s.
 *
 * Valid range 0 .. 5 m/s. Source: design: control-law-design.md 5.6.
 */
#define GUI_AUTOLAND_SINK_LOW 0.5f

/**
 * Altitude hold gain (vertical-speed command per metre of altitude error), 1/s.
 *
 * With the heave PI: s^3 + 1.72 s^2 + 1.67 s + 0.53, a pair at omega_n 1.03 rad/s, zeta 0.59, and a
 * real pole at -0.5 rad/s. Valid range 0 .. 10 1/s. Source: design: control-law-design.md 5.6.
 */
#define GUI_K_ALT 0.6f

/**
 * Largest vertical-speed command of ALT (capture of the selected altitude), m/s.
 *
 * Valid range 0 .. 7.5 m/s. Source: design: control-law-design.md 5.6.
 */
#define GUI_ALT_RATE_LIM 3.0f

/**
 * Largest vertical-speed command of altitude hold with the lever in the detent, m/s.
 *
 * Valid range 0 .. 7.5 m/s. Source: design: control-law-design.md 5.6.
 */
#define GUI_ALT_HOLD_RATE_LIM 2.0f

/**
 * Vertical speed below which altitude hold engages with the lever in the detent, m/s.
 *
 * Valid range 0 .. 5 m/s. Source: design: control-law-design.md 5.6.
 */
#define GUI_ALT_CAPTURE_HDOT 0.5f

/**
 * Descent-rate limit at the ground, m/s.
 *
 * Near the ground the FCS will not descend fast. Valid range 0 .. 5 m/s. Source: design:
 * control-law-design.md 5.6.
 */
#define GUI_DESC_MIN 0.5f

/**
 * Increase of the descent-rate limit per metre of height above ground (up to the lever full-down
 * rate), 1/s.
 *
 * Valid range 0 .. 1 1/s. Source: design: control-law-design.md 5.6.
 */
#define GUI_DESC_PER_AGL 0.2f

/* ---- Autorotation (control-law-design.md 5.7) ------------------------------------------------ */

/**
 * Collective bias per unit lever above the detent in autorotation.
 *
 * The pilot can still pull collective while the collective governs rotor speed. Valid range 0 .. 5.
 * Source: design: control-law-design.md 5.7.
 */
#define GUI_AR_LEVER_GAIN 1.2f

/**
 * Height above ground below which the cushion is added outside NORMAL law, m.
 *
 * Valid range 0 .. 50 m. Source: design: control-law-design.md 5.7.
 */
#define GUI_AR_CUSHION_AGL 5.0f

/**
 * Collective bias of the cushion outside NORMAL law.
 *
 * Spends rotor energy to stop the descent just before touchdown; in NORMAL law the cushion follows
 * a sink-rate profile (GUI_AR_DECEL). Valid range 0 .. 1. Source: design: control-law-design.md
 * 5.7.
 */
#define GUI_AR_CUSHION 0.35f

/**
 * Airspeed of the automatic autorotative glide, m/s.
 *
 * Lowest rate of descent of the model in autorotation at 100 % rotor speed (10.4 to 11 m/s at 30
 * m/s; 12.4 m/s at 20 m/s; above 40 m/s rotor speed and airspeed no longer hold together). Valid
 * range 15 .. 60 m/s. Source: analysis: control-law-design.md 5.7 (steady autorotation of the
 * model). Status: assumed.
 */
#define GUI_AR_V_GLIDE 30.0f

/**
 * Height above ground above which an aircraft slower than the glide speed accelerates to it, m.
 *
 * Below, the height is kept for the landing: the glide continues at the present speed. Valid range
 * 0 .. 1000 m. Source: design: control-law-design.md 5.7. Status: assumed.
 */
#define GUI_AR_ACCEL_AGL 120.0f

/**
 * Time to the ground at the present rate of descent at which the flare begins, s.
 *
 * Set with the closed-loop landings of the scenario cases and the rotor of the AAIB data
 * (control-law-design.md 5.7). Valid range 0.5 .. 10 s. Source: design: control-law-design.md 5.7.
 * Status: assumed.
 */
#define GUI_AR_FLARE_T 3.74f

/**
 * Greatest height above ground at which the flare begins, m.
 *
 * Set with the closed-loop landings of the scenario cases and the rotor of the AAIB data
 * (control-law-design.md 5.7). Valid range 0 .. 200 m. Source: design: control-law-design.md 5.7.
 * Status: assumed.
 */
#define GUI_AR_FLARE_AGL 32.4f

/**
 * Ground speed along the heading above which the flare is flown, and below which it ends, m/s.
 *
 * Set with the closed-loop landings of the scenario cases and the rotor of the AAIB data
 * (control-law-design.md 5.7). Valid range 0 .. 50 m/s. Source: design: control-law-design.md 5.7.
 */
#define GUI_AR_FLARE_VX 8.5f

/**
 * Nose-up pitch command of the flare, rad.
 *
 * Set with the closed-loop landings of the scenario cases and the rotor of the AAIB data
 * (control-law-design.md 5.7). Valid range 0 .. 0.5 rad. Source: design: control-law-design.md 5.7.
 * Status: assumed.
 */
#define GUI_AR_FLARE_THETA (23.0f * FCS_D2R)

/**
 * Height above ground below which the cushion of the automatic autorotative landing may begin, m.
 *
 * Set with the closed-loop landings of the scenario cases and the rotor of the AAIB data
 * (control-law-design.md 5.7). Valid range 1 .. 100 m. Source: design: control-law-design.md
 * (automatic autorotative landing). Status: assumed.
 */
#define GUI_AR_CUSH_AGL 36.4f

/**
 * Fastest rise of the collective in the automatic autorotative landing, 1/s.
 *
 * Set with the closed-loop landings; the lane monitors' trim (MON_TRIM_DIV, 2 s) follows it in
 * those cases without a trip. Valid range 0.01 .. 5 1/s. Source: design: control-law-design.md
 * (automatic autorotative landing). Status: assumed.
 */
#define GUI_AR_COLL_RATE 0.55f

/**
 * Least rate of descent used for the time left to the level-off height in the flare, m/s.
 *
 * Keeps the time left finite when the flare has stopped the descent for a moment. Valid range 0.1
 * .. 5 m/s. Source: design: control-law-design.md (automatic autorotative landing). Status:
 * assumed.
 */
#define GUI_AR_SINK_MIN 1.0f

/**
 * Least time left to the level-off height used for the deceleration of the flare, s.
 *
 * Below it the flare asks the full tilt: the level-off follows within half a second. Valid range
 * 0.1 .. 5 s. Source: design: control-law-design.md (automatic autorotative landing). Status:
 * assumed.
 */
#define GUI_AR_TGO_MIN 0.5f

/**
 * Rate at which the pitch command of the flare and of the landing attitude is reached, rad/s.
 *
 * Set with the closed-loop landings of the scenario cases and the rotor of the AAIB data
 * (control-law-design.md 5.7). Valid range 0.01 .. 2 rad/s. Source: design: control-law-design.md
 * 5.7. Status: assumed.
 */
#define GUI_AR_THETA_RATE (9.4f * FCS_D2R)

/**
 * Height above ground below which the flare ends and the landing attitude is held, m.
 *
 * Set with the closed-loop landings of the scenario cases and the rotor of the AAIB data
 * (control-law-design.md 5.7). Valid range 0 .. 50 m. Source: design: control-law-design.md 5.7.
 * Status: assumed.
 */
#define GUI_AR_LEVEL_AGL 5.74f

/**
 * Nose-up pitch held for the touchdown, and the largest pitch command below GUI_AR_LEVEL_AGL, rad.
 *
 * Set with the closed-loop landings of the scenario cases and the rotor of the AAIB data
 * (control-law-design.md 5.7). Valid range 0 .. 0.3 rad. Source: design: control-law-design.md 5.7.
 * Status: assumed.
 */
#define GUI_AR_LAND_THETA (5.0f * FCS_D2R)

/**
 * Rate of descent of the cushion profile at the ground, m/s.
 *
 * Set with the closed-loop landings of the scenario cases and the rotor of the AAIB data
 * (control-law-design.md 5.7). Valid range 0 .. 5 m/s. Source: design: control-law-design.md 5.7.
 * Status: assumed.
 */
#define GUI_AR_TD_SINK 0.85f

/**
 * Deceleration of the cushion profile: rate of descent allowed at a height h is
 * sqrt(GUI_AR_TD_SINK^2 + 2 GUI_AR_DECEL h), m/s^2.
 *
 * Set with the closed-loop landings of the scenario cases and the rotor of the AAIB data
 * (control-law-design.md 5.7). Valid range 0.1 .. 20 m/s^2. Source: design: control-law-design.md
 * 5.7. Status: assumed.
 */
#define GUI_AR_DECEL 3.46f

/**
 * The cushion begins when the rate of descent is within this of the cushion profile, m/s.
 *
 * Set with the closed-loop landings of the scenario cases and the rotor of the AAIB data
 * (control-law-design.md 5.7). Valid range 0 .. 10 m/s. Source: design: control-law-design.md 5.7.
 * Status: assumed.
 */
#define GUI_AR_CUSH_MARGIN 0.0f

/**
 * Cushion: collective per m/s of rate of descent above the profile, s/m.
 *
 * Set with the closed-loop landings of the scenario cases and the rotor of the AAIB data
 * (control-law-design.md 5.7). Valid range 0 .. 1 s/m. Source: design: control-law-design.md 5.7.
 * Status: assumed.
 */
#define GUI_AR_KP 0.211f

/**
 * Cushion: collective per second per m/s of rate of descent above the profile, 1/m.
 *
 * Set with the closed-loop landings of the scenario cases and the rotor of the AAIB data
 * (control-law-design.md 5.7). Valid range 0 .. 5 1/m. Source: design: control-law-design.md 5.7.
 * Status: assumed.
 */
#define GUI_AR_KI 0.0525f

/**
 * Limit of the cushion integral.
 *
 * Valid range 0 .. 1. Source: design: control-law-design.md 5.7. Status: assumed.
 */
#define GUI_AR_INT_MAX 0.6f

/**
 * Deceleration of the cushion profile of a landing without a flare (entered in the low-speed law),
 * m/s^2.
 *
 * Set with the closed-loop landings of the scenario cases and the rotor of the AAIB data
 * (control-law-design.md 5.7). Valid range 0.1 .. 20 m/s^2. Source: analysis: control-law-design.md
 * 5.7 (scan with the simulator). Status: assumed.
 */
#define GUI_AR_DECEL_HOV 1.5f

/**
 * Rate at which the collective comes down in the entry to autorotation, 1/s.
 *
 * The collective down at once (FAA-H-8083-21B chapter 11, autorotation: the collective is lowered
 * immediately to keep the rotor speed): cruise collective to flat pitch in about 0.25 s. Valid
 * range 0.1 .. 20 1/s. Source: design: control-law-design.md 5.7.
 */
#define GUI_AR_ENTRY_RATE 3.0f

/**
 * Predicted rotor speed above the reference that ends the entry before the rotor has drooped, %.
 *
 * When the flight computers idle the engines (tail rotor drive failure) the rotor speed is still at
 * the reference when AUTOROTATION begins: ending the entry there left the cruise collective in the
 * integral part and the glide 4 % slow, with 0.5 to 0.8 m/s more ground speed at the touchdown. The
 * entry now waits for the droop and its recovery; if the rotor speed rises instead (power still
 * coming), 2 % above the reference hands over to the rotor speed law, well inside the 106 %
 * power-off maximum (UK CAA TCDS UK.TC.R.00064 III.9). Valid range 0.5 .. 6 %. Source: analysis:
 * tests/scenarios/test_safety_scn.c s_tr_climb_out, s_tr_cruise, s_tr_mission.
 */
#define GUI_AR_ENTRY_NR_OVER 2.0f

/**
 * Time ahead at the present rotor speed rate for the rotor speed the autorotation collective
 * governs (the predicted rotor speed), s.
 *
 * The collective comes up as the rotor speed rises toward the limit, before it is there, as a pilot
 * raises the lever on the needle's movement (FAA-H-8083-21B chapter 11). Valid range 0 .. 3 s.
 * Source: design: control-law-design.md 5.7.
 */
#define GUI_AR_NR_LEAD 0.8f

/**
 * Collective per percent of predicted rotor speed error in autorotation, 1/%.
 *
 * Above the gain of the governor it replaces (0.027 of collective per percent): with the predicted
 * rotor speed the loop stays damped, and the closed-loop entry sweep kept the rotor speed within
 * the power-off limits from 20 to 65 m/s (tools/autorot_sweep.py). Valid range 0 .. 1 1/%. Source:
 * design: control-law-design.md 5.7.
 */
#define GUI_AR_KP_NR 0.035f

/**
 * Collective per second per percent of predicted rotor speed error in autorotation, 1/(% s).
 *
 * The integral gain of the governor before (CLAW_KINR). Valid range 0 .. 1 1/(% s). Source: design:
 * control-law-design.md 5.7.
 */
#define GUI_AR_KI_NR 0.00539f

/**
 * Rate at which the speed reference comes down to the glide speed after the entry (it goes up at
 * GUI_SPD_ACC_AP), m/s^2.
 *
 * From 65 m/s the glide speed must be reached before the flare: at 1.5 m/s2 (the autopilot's rate
 * before) entries below 200 m reached the flare above 45 m/s and the rotor speed overshot to 107 %;
 * 2.5 m/s2 is a pitch about 14 deg above the trim and loads the rotor. Speeding up at that rate
 * from 15 m/s at 150 m dived the aircraft 22 deg nose down into the ground: up, the autopilot's
 * rate is kept. Valid range 0.1 .. 5 m/s^2. Source: design: control-law-design.md 5.7.
 */
#define GUI_AR_SPD_RATE 2.5f

/**
 * Estimated wind above which the autorotative glide turns into the wind, m/s.
 *
 * A tail wind adds to the touchdown ground speed (14 m/s at most in the scenario bounds; 12 to 13
 * m/s in calm air) and a cross wind drifts the aircraft at the touchdown: the landing is made into
 * the wind (FAA-H-8083-21B chapter 11); below 3 m/s the wind estimate is too uncertain to pick a
 * direction. Valid range 0 .. 20 m/s. Source: design: control-law-design.md 5.7.
 */
#define GUI_AR_WIND_MIN 3.0f

/**
 * Rate of the heading reference in the turn into the wind of the autorotative glide, rad/s.
 *
 * Twice the standard rate: about 18 deg of bank at the glide speed, 1.05 g; a 180 deg turn takes 30
 * s, about 360 m of height at the rate of descent of the glide. Valid range 0 .. 0.5 rad/s. Source:
 * design: control-law-design.md 5.7.
 */
#define GUI_AR_TURN_RATE (6.0f * FCS_D2R)

/**
 * Height above ground below which the autorotative glide turns no further, m.
 *
 * FAA-H-8083-21B chapter 11: the turn completed before passing 200 ft above the ground. Valid range
 * 0 .. 500 m. Source: standard: FAA-H-8083-21B chapter 11 (autorotation with turns).
 */
#define GUI_AR_TURN_AGL 60.0f

/**
 * Load factor held in the entry to autorotation at 100 % rotor speed, scaled with the square of the
 * rotor speed, g.
 *
 * Aft cyclic as the collective comes down keeps the disc loaded so that the air drives the rotor
 * back up (FAA-H-8083-21B chapter 11); scaled with the rotor speed squared it keeps the blade
 * loading C_T/sigma of the trim, under McHugh's stall boundary at the high advance ratio of a fast
 * entry (flight-model-validation.md, H15). Valid range 0.3 .. 2 g. Source: design:
 * control-law-design.md 5.7.
 */
#define GUI_AR_ENTRY_NZ 1.0f

/**
 * Pitch command rate per g of load factor below GUI_AR_ENTRY_NZ in the entry, rad/(s g).
 *
 * Set with the entries flown from 20 to 65 m/s (control-law-design.md 5.7). Valid range 0 .. 5
 * rad/(s g). Source: design: control-law-design.md 5.7.
 */
#define GUI_AR_ENTRY_KNZ (20.0f * FCS_D2R)

/**
 * Largest pitch command, nose up or down, of the entry to autorotation, rad.
 *
 * Inside the 25 deg pitch limit of forward flight (FCS_ENV_THETA_LIM_FWD). Valid range 0 .. 0.5
 * rad. Source: design: control-law-design.md 5.7.
 */
#define GUI_AR_ENTRY_THETA (20.0f * FCS_D2R)

/**
 * Largest difference between the pitch command of the entry and the pitch attitude, rad.
 *
 * The command leads the attitude by no more than the attitude loop follows: it does not run ahead
 * while the nose comes up and overshoot the load factor. Valid range 0 .. 0.5 rad. Source: design:
 * control-law-design.md 5.7.
 */
#define GUI_AR_ENTRY_LEAD (4.0f * FCS_D2R)

/**
 * Nose-up step of the pitch command at the start of the entry per m/s of airspeed above the glide
 * speed, rad/(m/s).
 *
 * Aft cyclic with the collective: the nose does not tuck as the thrust goes, and the disc is loaded
 * by the airspeed to spare (FAA-H-8083-21B chapter 11). Valid range 0 .. 0.1 rad/(m/s). Source:
 * design: control-law-design.md 5.7.
 */
#define GUI_AR_ENTRY_KV (1.0f * FCS_D2R)

/**
 * Largest nose-up step of the pitch command at the start of the entry, rad.
 *
 * Valid range 0 .. 0.4 rad. Source: design: control-law-design.md 5.7.
 */
#define GUI_AR_ENTRY_FLARE (15.0f * FCS_D2R)

/**
 * Rotor speed the autorotation collective holds after the flare begins, at the glide speed, %.
 *
 * The flare loads the disc and the rotor speed rises: it is let rise to store energy for the
 * cushion (FAA-H-8083-21B chapter 11, the flare), within the power-off maximum of the type
 * certificate (UK CAA TCDS UK.TC.R.00064 III.9: 106 %). Less collective in the flare is also less
 * deceleration: with 104 % the touchdowns were softer (2.2 to 2.4 m/s) but faster (13.5 to 14.7
 * m/s), with 100 % slower (12.3 to 13.1 m/s) but harder (2.4 to 3.0 m/s); 102 % keeps both about
 * 0.5 m/s inside the bounds of the scenario suite (2.8 and 14 m/s). Valid range 100 .. 106 %.
 * Source: datasheet: UK CAA TCDS UK.TC.R.00064 III.9; analysis: tools/autorot_sweep.py.
 */
#define GUI_AR_NR_FLARE 102.0f

/**
 * Ground speed above the glide speed over which the flare rotor speed falls back to CLAW_NR_REF,
 * m/s.
 *
 * A flare from above the glide speed loads the rotor hard and its rotor speed overshoots: from 45
 * m/s at 80 to 150 m it reached 107 to 108.5 % with a flare rotor speed of 104 % at every speed,
 * 104.5 to 105.8 % with 100 %. Valid range 1 .. 50 m/s. Source: analysis: closed-loop entry sweep
 * (tools/autorot_sweep.py).
 */
#define GUI_AR_NR_FLARE_DV 15.0f

/**
 * Rate of change of the rotor speed the autorotation collective holds, %/s.
 *
 * No collective step at the flare and at the cushion: 4 %/s moves the collective at most
 * GUI_AR_KP_NR x 4 = 0.14 per second. Valid range 0.1 .. 100 %/s. Source: design:
 * control-law-design.md 5.7.
 */
#define GUI_AR_NR_REF_RATE 4.0f

/**
 * Height above ground below which, in the low-speed law, the cushion begins at once (the collective
 * is held, not lowered for rotor speed), m.
 *
 * Set with the closed-loop landings of the scenario cases and the rotor of the AAIB data
 * (control-law-design.md 5.7). Valid range 0 .. 50 m. Source: analysis: control-law-design.md 5.7
 * (scan with the simulator). Status: assumed.
 */
#define GUI_AR_HOLD_AGL 11.8f

/**
 * Largest rate of descent below the cushion profile that lowers the cushion collective, m/s.
 *
 * The cushion follows the profile from both sides, but a slow descent takes at most GUI_AR_KP x
 * this off the collective. Valid range 0 .. 20 m/s. Source: design: control-law-design.md 5.7.
 * Status: assumed.
 */
#define GUI_AR_E_NEG 1.5f

/**
 * Height above ground at which the cushion profile ends during the flare, m.
 *
 * Set with the closed-loop landings of the scenario cases and the rotor of the AAIB data
 * (control-law-design.md 5.7). Valid range 0 .. 50 m. Source: analysis: control-law-design.md 5.7
 * (scan with the simulator). Status: assumed.
 */
#define GUI_AR_FLOOR 4.96f

/**
 * Rate at which the end of the cushion profile comes down to the ground after the flare, m/s.
 *
 * Valid range 0.1 .. 20 m/s. Source: design: control-law-design.md 5.7. Status: assumed.
 */
#define GUI_AR_FLOOR_RATE 2.0f

/**
 * Rate of descent of the cushion profile at GUI_AR_FLOOR during the flare, m/s.
 *
 * Set with the closed-loop landings of the scenario cases and the rotor of the AAIB data
 * (control-law-design.md 5.7). Valid range 0 .. 5 m/s. Source: design: control-law-design.md 5.7.
 * Status: assumed.
 */
#define GUI_AR_V_FLOOR 1.78f

/**
 * Largest rate of descent of the cushion profile after a flare, m/s.
 *
 * Set with the closed-loop landings of the scenario cases and the rotor of the AAIB data
 * (control-law-design.md 5.7). Valid range 0.1 .. 5 m/s. Source: design: control-law-design.md 5.7.
 * Status: assumed.
 */
#define GUI_AR_V_FINAL 1.92f

/**
 * Rate at which the tilt of the autorotative landing comes back down toward level, rad/s.
 *
 * Set with the closed-loop landings of the scenario cases (control-law-design.md 5.7). Valid range
 * 0.01 .. 2 rad/s. Source: design: control-law-design.md 5.7. Status: assumed.
 */
#define GUI_AR_THETA_RATE_DN (10.8f * FCS_D2R)

/**
 * Pitch rate down the tail clearance counts on to bring the attitude back before the ground, rad/s.
 *
 * Set with the closed-loop landings: with 25 deg/s the flare could not slow the aircraft below 15
 * m/s before the ground. Valid range 0.01 .. 5 rad/s. Source: design: control-law-design.md 5.7.
 * Status: assumed.
 */
#define GUI_AR_TAIL_RATE (109.8f * FCS_D2R)

/**
 * Distance of the tail stinger behind the reference point (tail clearance of the pitch command), m.
 *
 * Valid range 1 .. 20 m. Source: assumed: data of the aircraft model, params/sim_heli.ini
 * HELI_STINGER_X. Status: assumed.
 */
#define GUI_AR_TAIL_ARM 7.0f

/**
 * Height above ground kept under the tail stinger by the pitch limit, m.
 *
 * Valid range 0 .. 5 m. Source: design: control-law-design.md 5.7. Status: assumed.
 */
#define GUI_AR_TAIL_MARGIN 0.6f

/**
 * Time ahead at the present rate of descent for which the tail clearance is computed, s.
 *
 * Set with the closed-loop landings of the scenario cases and the rotor of the AAIB data
 * (control-law-design.md 5.7). Valid range 0 .. 5 s. Source: design: control-law-design.md 5.7.
 * Status: assumed.
 */
#define GUI_AR_TAIL_LEAD 0.386f

/**
 * Largest pitch command the tail clearance allows (no limit above it), rad.
 *
 * Valid range 0 .. 1 rad. Source: design: control-law-design.md 5.7. Status: assumed.
 */
#define GUI_AR_TAIL_SIN_MAX 0.4f

/* ---- DEGRADED law rate commands (control-law-design.md 3.3) ---------------------------------- */

/**
 * Pitch rate command at full aft cyclic in DEGRADED law (nose up), deg/s.
 *
 * Valid range 0 .. 100 deg/s. Source: design: control-law-design.md 3.3.
 */
#define GUI_RATE_PITCH_DEG 20.0f

/**
 * Roll rate command at full lateral cyclic in DEGRADED law, deg/s.
 *
 * Valid range 0 .. 100 deg/s. Source: design: control-law-design.md 3.3.
 */
#define GUI_RATE_ROLL_DEG 40.0f

/* ---- Collective protections (control-law-design.md 5.8) -------------------------------------- */

/**
 * Engine torque margin below which the collective limit follows the present collective, %.
 *
 * Valid range 0 .. 100 %. Source: design: control-law-design.md 5.8.
 */
#define GUI_TQ_MARGIN_LIM 15.0f

/**
 * Collective the limit allows above the present collective per % of torque margin, per frame, 1/%.
 *
 * 0.08 per second per % of margin; with a negative margin (overtorque) the collective must come
 * down. Valid range 0 .. 0.01 1/%. Source: design: control-law-design.md 5.8.
 */
#define GUI_K_TQ_COLL 0.0005f

/**
 * Torque margin the lanes' own engine control left at the torque limit: the working point the
 * collective limit (GUI_K_TQ_COLL, GUI_TQ_MARGIN_LIM) was tuned at, %.
 *
 * measured with the lanes governing in a pull through the soft stop at 30 deg C and 2000 m (2.9 %;
 * about 2 % with one engine inoperative). Kept as a number of its own so that the calibration of
 * the collective limit follows if the limit is retuned. Valid range 0 .. 10 %. Source: design:
 * docs/design/engine-control-units.md section 10.4 (measured).
 */
#define GUI_TQ_LANE_TOP_MARGIN 2.9f

/**
 * Torque margin the engine control units leave at the torque limit, %.
 *
 * measured with the units governing in the same pull (0.5 %; 0.2 % with one engine inoperative).
 * With the units in control the collective limit adds GUI_TQ_LANE_TOP_MARGIN less this value (2.4
 * %) to the torque margin it uses, so that it works at the point it was tuned for. To be measured
 * again if the units' topping loop (ECU_K_LIM, ECU_LIM_TQ_SCALE) is retuned. Valid range 0 .. 10 %.
 * Source: design: docs/design/engine-control-units.md section 10.4 (measured).
 */
#define GUI_TQ_UNIT_TOP_MARGIN 0.5f

/**
 * Rotor speed below which, airborne and outside autorotation, the collective limit lowers, %.
 *
 * 1 % above the power-on minimum rotor speed of the type certificate (97 %, HLT_NR_LOW), so that
 * the protection acts before the rotor reaches it. Raised from 95 % with the type-certificate
 * limits (assumed-data.md): with the engines torque-limited at 2 x 78 %, at 95 % the rotor took 5.9
 * s to come back into the normal band after a pull through the soft stop at 30 deg C and 2000 m
 * (HLR-FCS-201 asks 5 s), at 98 % none. Valid range 80 .. 100 %. Source: design:
 * control-law-design.md 5.8.
 */
#define GUI_NR_DROOP 98.0f

/**
 * Collective the limit takes off per % of rotor speed below GUI_NR_DROOP, per frame, 1/%.
 *
 * Reduced to 0.0002 after closed-loop testing showed the earlier, harder limit overstressed the
 * aircraft after an engine failure (commit 2df2e4d). Valid range 0 .. 0.01 1/%. Source: design:
 * control-law-design.md 5.8.
 */
#define GUI_K_NR_COLL 0.0002f

/**
 * Lowest collective limit.
 *
 * Equal to the flat-pitch collective CLAW_FLAT_PITCH. Valid range 0 .. 1. Source: design:
 * control-law-design.md 5.8.
 */
#define GUI_COLL_MAX_MIN 0.05f

/**
 * Ground speed above which the flare tilts the rotor against the ground velocity instead of along
 * the heading, m/s.
 *
 * Valid range 0 .. 30 m/s. Source: design: control-law-design.md 5.7. Status: assumed.
 */
#define GUI_AR_TRK_GS_MIN 3.0f

/**
 * Ground speed above which, on the skids after an automatic autorotative landing, the attitude
 * loops stay closed, m/s.
 *
 * The aircraft touches down at about 10 m/s; the skid friction pitches it nose down and the ground
 * law has no attitude hold. Valid range 0 .. 20 m/s. Source: design: control-law-design.md 5.7.
 * Status: assumed.
 */
#define GUI_AR_SLIDE_GS 2.0f

/**
 * Rate at which the collective comes down in the slide after an autorotative landing, 1/s.
 *
 * The rotor still carries part of the weight while the ground speed decays: less skid friction, so
 * less nose-down moment at the touchdown (FAA-H-8083-21B chapter 11: touch down level, then lower
 * the collective smoothly); about 2 s from the cushion collective to flat pitch. Valid range 0.01
 * .. 10 1/s. Source: design: control-law-design.md 5.7.
 */
#define GUI_AR_SLIDE_COLL_RATE 0.25f

/**
 * Longest time the attitude loops stay closed on the ground after the landing (8 s), frames.
 *
 * Twice the slide from 10 m/s at 0.6 g. Source: design: control-law-design.md 5.7. Status: assumed.
 */
#define GUI_AR_SLIDE_FRAMES FCS_FRAMES(8000u)

#endif /* FCS_GUID_PARAMS_H */
