/* GENERATED from params/fcs_tail.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_tail_params.h
 * @brief Tail rotor drive failure: thresholds of the monitor and the vote, and the numbers of the
 *        automatic response (fcs_tail.c).
 *
 * Speeds in m/s, angles in rad, rates in rad/s, tail servo positions as a fraction of the
 * travel (-1 .. 1). docs/design/tail-rotor-failure.md gives the reasons and the measurements.
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/fcs_tail.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-TRF-001 fcs_tail_params.h shall define each parameter of params/fcs_tail.ini
 *      with the value and type written there, and the compilation shall stop when an integer
 *      parameter is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_TAIL_PARAMS_H
#define FCS_TAIL_PARAMS_H

#include "fcs_types.h"
#include "azos/azos_types.h"

/* ---- Detection ------------------------------------------------------------------------------- */

/**
 * Yaw rate above its command beyond which the yaw counts as disturbed, rad/s.
 *
 * After the failure the yaw rate passes 4 deg/s within 0.3 s in cruise, where the cambered fin
 * carries most of the anti-torque and the yaw peaks at 6 to 7 deg/s, and within 0.05 s in the
 * hover; pedal steps and turns stay below it once the tail rotor answers. Valid range 0 .. 2 rad/s.
 * Source: design: tail-rotor-failure.md. Status: assumed.
 */
#define TRF_YAW_ERR (4.0f * FCS_D2R)

/**
 * The same for the detection without the tail gearbox speed, rad/s.
 *
 * Twice the error: a gust alone must not trip it. Valid range 0 .. 3 rad/s. Source: design:
 * tail-rotor-failure.md. Status: assumed.
 */
#define TRF_YAW_ERR_STRONG (15.0f * FCS_D2R)

/**
 * Tail servo travel to the nose-left side of its reference with which the yaw counts as commanded
 * against.
 *
 * A working tail rotor turns 0.12 of travel into 0.6 rad/s^2 of yaw acceleration (5 rad/s^2 per
 * unit): 3.4 deg/s in 100 ms. Valid range 0 .. 2. Source: design: tail-rotor-failure.md. Status:
 * assumed.
 */
#define TRF_PED_DELTA 0.12f

/**
 * The same for the detection without the tail gearbox speed.
 *
 * 2 rad/s^2 of commanded yaw acceleration that does not arrive. Valid range 0 .. 2. Source: design:
 * tail-rotor-failure.md. Status: assumed.
 */
#define TRF_PED_DELTA_STRONG 0.4f

/**
 * Tail servo position beyond which it counts as at the nose-left stop.
 *
 * Valid range 0 .. 1. Source: design: tail-rotor-failure.md. Status: assumed.
 */
#define TRF_PED_STOP 0.9f

/**
 * Time constant of the tail servo reference (its trim position), s.
 *
 * Follows trim changes with speed and power; held while the yaw rate is off its command. Valid
 * range 0.1 .. 60 s. Source: design: tail-rotor-failure.md. Status: assumed.
 */
#define TRF_PED_TAU 2.0f

/**
 * Persistence of the yaw evidence (100 ms), frames.
 *
 * Source: design: tail-rotor-failure.md. Status: assumed.
 */
#define TRF_YAW_FRAMES FCS_FRAMES(100u)

/**
 * Persistence of the strong yaw evidence (400 ms), frames.
 *
 * Source: design: tail-rotor-failure.md. Status: assumed.
 */
#define TRF_STRONG_FRAMES FCS_FRAMES(400u)

/**
 * Time of speed evidence without yaw evidence after which the speed sensing is suspected (3 s),
 * frames.
 *
 * Source: design: tail-rotor-failure.md. Status: assumed.
 */
#define TRF_ONLY_FRAMES FCS_FRAMES(3000u)

/**
 * Lanes that must detect the failure for the latch, lanes.
 *
 * Two out of three: no single lane starts the response. Valid range 1 .. 3 lanes. Source: design:
 * tail-rotor-failure.md. Status: assumed.
 */
#define TRF_VOTE_MIN 2u

/* ---- Flight under power ---------------------------------------------------------------------- */

/**
 * Lowest airspeed of the speed reference after the failure, m/s.
 *
 * From 52 m/s the fin holds the torque of level flight with less than 13 deg of sideslip, inside
 * TRF_BETA_LIM; at 45 m/s it needs 15.5 deg and the collective limit gave the height away; below 38
 * m/s it cannot hold level flight at all (tail-rotor-failure.md, table of the fin). Valid range 20
 * .. 80 m/s. Source: design: tail-rotor-failure.md. Status: assumed.
 */
#define TRF_V_LO 52.0f

/**
 * Highest airspeed of the speed reference after the failure, m/s.
 *
 * The sideslip of level flight is lowest between 55 and 70 m/s (11 to 12 deg); above, the power
 * rises quickly. Valid range TRF_V_LO .. 90 m/s. Source: design: tail-rotor-failure.md. Status:
 * assumed.
 */
#define TRF_V_HI 65.0f

/**
 * Airspeed below which the engines are commanded to idle at once, m/s.
 *
 * Below 38 m/s the fin cannot hold the torque of level flight: the published procedure is the
 * autorotation. Valid range 10 .. TRF_V_LO m/s. Source: design: tail-rotor-failure.md. Status:
 * assumed.
 */
#define TRF_V_IDLE 36.0f

/**
 * Sideslip beyond which the collective is lowered, rad.
 *
 * Above the 11 to 13 deg of level flight in the band, 9 deg below the stall of the fin (23 deg).
 * Valid range 0 .. 0.6 rad. Source: design: tail-rotor-failure.md. Status: assumed.
 */
#define TRF_BETA_LIM (14.0f * FCS_D2R)

/**
 * Collective taken off per frame and radian of sideslip beyond TRF_BETA_LIM, 1/rad.
 *
 * 1 per second and radian: 5 deg too many take the collective down by 0.08 per second, as fast as
 * TRF_COLL_UP lets it come back (0.02 per frame cycled between 0 and 23 deg of sideslip with the
 * height hold). Valid range 0 .. 1 1/rad. Source: design: tail-rotor-failure.md. Status: assumed.
 */
#define TRF_K_BETA_COLL 0.006f

/**
 * Collective the limit lets through per frame after the failure.
 *
 * 0.08 per second: the torque comes back slower than the nose settles on the fin (the yaw on the
 * fin alone is a 3 s oscillation with a damping ratio of 0.15). Valid range 0 .. 1. Source: design:
 * tail-rotor-failure.md. Status: assumed.
 */
#define TRF_COLL_UP 0.0005f

/**
 * Ground speed above which the ground track is held after the failure, m/s.
 *
 * Valid range 0 .. 50 m/s. Source: design: tail-rotor-failure.md. Status: assumed.
 */
#define TRF_TRK_GS_MIN 10.0f

/**
 * Time AP DISCONNECT is shown when the failure drops autopilot modes (2 s), frames.
 *
 * Source: design: tail-rotor-failure.md. Status: assumed.
 */
#define TRF_AP_DISC_FRAMES FCS_FRAMES(2000u)

/* ---- Autorotative landing at the end of a mission -------------------------------------------- */

/**
 * Rate of descent of the autorotative glide used to place its start, m/s.
 *
 * Measured in the model with the engines at idle: 8.9 m/s at 29 m/s. Valid range 1 .. 30 m/s.
 * Source: design: tail-rotor-failure.md. Status: assumed.
 */
#define TRF_GATE_SINK 9.0f

/**
 * Share of the present ground speed that the glide keeps on average.
 *
 * From the 52 m/s of the speed band at the gate to the 30 m/s of the glide. Valid range 0.1 .. 2.
 * Source: design: tail-rotor-failure.md. Status: assumed.
 */
#define TRF_GATE_K 0.75f

/**
 * Distance added for the flare and the last metres, m.
 *
 * Measured: tail-rotor-failure.md, mission scenario. Valid range -1000 .. 2000 m. Source: design:
 * tail-rotor-failure.md. Status: assumed.
 */
#define TRF_GATE_D0 100.0f

/**
 * Height above ground below which a mission does not descend under power after the failure, m.
 *
 * The autorotative landing is started from here: enough height for the glide to settle (the flare
 * starts near 20 m), low enough to place the touchdown. Valid range 20 .. 1000 m. Source: design:
 * tail-rotor-failure.md. Status: assumed.
 */
#define TRF_GATE_AGL 100.0f

/**
 * Height above ground below which, with the failure latched under power, the autorotative landing
 * is started whatever the mode, m.
 *
 * Under power the collective limit of the sideslip can give height away; the aircraft must not
 * reach the ground under power at the speed of the band. Valid range 5 .. 500 m. Source: design:
 * tail-rotor-failure.md. Status: assumed.
 */
#define TRF_AGL_FLOOR 40.0f

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((TRF_VOTE_MIN) >= 1u) && ((TRF_VOTE_MIN) <= 3u), prm_TRF_VOTE_MIN);

#endif /* FCS_TAIL_PARAMS_H */
