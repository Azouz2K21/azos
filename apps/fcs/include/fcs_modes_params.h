/* GENERATED from params/fcs_modes.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_modes_params.h
 * @brief Thresholds of the flight-phase and autopilot mode logic (fcs_modes.c).
 *
 * Speeds in m/s, heights in m, rotor speed in % of nominal (docs/design/control-law-design.md
 * sections 4.3 to 4.5).
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/fcs_modes.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-MOD-001 fcs_modes_params.h shall define each parameter of params/fcs_modes.ini
 *      with the value and type written there, and the compilation shall stop when an integer
 *      parameter is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_MODES_PARAMS_H
#define FCS_MODES_PARAMS_H

#include "fcs_types.h"
#include "azos/azos_types.h"

/* ---- Flight phase ---------------------------------------------------------------------------- */

/**
 * Voted calibrated airspeed above which the forward-flight mode is entered (ground speed along the
 * heading when air data are not usable), m/s.
 *
 * With MOD_FWD_EXIT, a 5 m/s hysteresis that stops the mode from toggling near one speed; 15 m/s is
 * also the lowest airspeed the software uses (rotor downwash below, HLR-FCS-109). Valid range
 * MOD_FWD_EXIT .. inf m/s. Source: design: control-law-design.md 4.3.
 */
#define MOD_FWD_ENTER 15.0f

/**
 * Voted calibrated airspeed below which the forward-flight mode is left (ground speed along the
 * heading when air data are not usable), m/s.
 *
 * Hysteresis below MOD_FWD_ENTER. Valid range 0 .. inf m/s. Source: design: control-law-design.md
 * 4.3.
 */
#define MOD_FWD_EXIT 10.0f

/**
 * Ground speed along the heading that the forward-flight mode also needs to be entered on airspeed,
 * m/s.
 *
 * Hovering over a spot in a 15 to 20 m/s head wind is a ground-referenced task: position hold and
 * the translational-rate command stay; the forward-flight law has no lateral ground-speed loop.
 * Valid range MOD_FWD_GS_EXIT .. inf m/s. Source: design: control-law-design.md 4.3. Status:
 * assumed.
 */
#define MOD_FWD_GS_ENTER 5.0f

/**
 * Ground speed along the heading below which the forward-flight mode is left whatever the airspeed,
 * m/s.
 *
 * A deceleration to the hover into a strong head wind must reach the low-speed law, which holds the
 * position; 3 m/s of hysteresis below MOD_FWD_GS_ENTER. Valid range 0 .. inf m/s. Source: design:
 * control-law-design.md 4.3. Status: assumed.
 */
#define MOD_FWD_GS_EXIT 2.0f

/**
 * Height above ground that ends take-off and below which a descent is a landing, m.
 *
 * Above skid height in ground effect: take-off is complete, below it a descent ends on the ground.
 * Valid range 0 .. inf m. Source: design: control-law-design.md 4.4.
 */
#define MOD_LOW_HEIGHT 3.0f

/**
 * Vertical speed (up positive) below which the aircraft counts as descending for the landing phase,
 * m/s.
 *
 * Descending faster than 0.2 m/s: a hover below MOD_LOW_HEIGHT with height noise stays HOVER. Valid
 * range -inf .. 0 m/s. Source: design: control-law-design.md 4.4.
 */
#define MOD_LAND_SINK (-0.2f)

/**
 * Rotor speed at which the ground idle phase becomes ground run, %.
 *
 * Governed rotor speed reached (NR within 5 % of nominal), ready for take-off. Valid range 0 .. 120
 * %. Source: design: control-law-design.md 4.4.
 */
#define MOD_NR_RUN 95.0f

/**
 * Rotor speed below which the rotor counts as stopped (shutdown ends), %.
 *
 * Valid range 0 .. 120 %. Source: design: control-law-design.md 4.4.
 */
#define MOD_NR_STOPPED 10.0f

/* ---- Autopilot ------------------------------------------------------------------------------- */

/**
 * Torque below which an engine counts as giving no power for the power loss detection, %.
 *
 * After a flame-out the freewheel unloads the engine within one frame (0 % at once). In the
 * transients flown without a failure (lever steps from full down to full up in the hover and at 40
 * and 65 m/s, full aft cyclic at 40 and 65 m/s, one engine out at 2700 kg) the larger engine torque
 * never fell below 24.6 % while the rotor speed was under 98 %; in the torque and rotor speed
 * oscillation that follows the lever put fully down at 65 m/s and back to the detent
 * (control-law-design.md 5.7) it fell to 9.7 % with the rotor speed falling 20 %/s. Half of that.
 * Valid range 0 .. 50 %. Source: analysis: control-law-design.md 5.7 (transients flown with the
 * simulator).
 */
#define MOD_PL_TQ 5.0f

/**
 * Torque of an engine above which a power loss not confirmed by the engine states is cleared, %.
 *
 * An engine that gives this much is driving the rotor; twice MOD_PL_TQ, so that the detection does
 * not toggle. Valid range MOD_PL_TQ .. 100 %. Source: design: control-law-design.md 5.7.
 */
#define MOD_PL_TQ_CLEAR 20.0f

/**
 * Rotor speed below which a rotor speed decay (MOD_PL_NRDOT) with no engine torque is a power loss,
 * %.
 *
 * The rotor-droop protection threshold (GUI_NR_DROOP), 1 % above the power-on minimum of the type
 * certificate (UK CAA TCDS UK.TC.R.00064 III.9): governed by the engines the rotor speed stays
 * within 99.9 to 100.3 %. In the transients flown without a failure the larger engine torque was at
 * least 24.6 % whenever the rotor speed was below 98 %. Valid range 80 .. 100 %. Source: analysis:
 * control-law-design.md 5.7 (transients flown with the simulator).
 */
#define MOD_PL_NR 98.0f

/**
 * Rotor speed decay (filtered rate, negative) needed below MOD_PL_NR, %/s.
 *
 * A rotor without power decays at 10 to 23 %/s (cruise at 20 to 65 m/s; AAIB 3/2015: 60 to 70 % in
 * 2.5 s); a slow run-down (fuel starvation) is caught here, a rotor speed that only sits low
 * without falling is left to the engine states. Valid range 0 .. 50 %/s. Source: analysis:
 * flight-model-validation.md (NR-1 to NR-3).
 */
#define MOD_PL_NRDOT 2.0f

/**
 * Rotor speed below which a fast rotor speed decay (MOD_PL_NRDOT_FAST) with no engine torque is a
 * power loss, %.
 *
 * Every frame counts at cruise power (23 %/s): the fast decay is seen 0.07 s after a flame-out
 * instead of 0.14 s. Just below the governed band (99.9 to 100.3 %). Valid range MOD_PL_NR .. 100
 * %. Source: design: control-law-design.md 5.7.
 */
#define MOD_PL_NR_FAST 99.5f

/**
 * Rotor speed decay (filtered rate, negative) needed below MOD_PL_NR_FAST, %/s.
 *
 * In the transients flown without a failure the rotor speed never fell faster than 1.45 %/s while
 * both engine torques were below 15 % and the rotor speed below 100 % (after a flare, the engines
 * spooling up); a flame-out gives 10 to 23 %/s. Valid range MOD_PL_NRDOT .. 50 %/s. Source:
 * analysis: control-law-design.md 5.7 (transients flown with the simulator).
 */
#define MOD_PL_NRDOT_FAST 6.0f

/**
 * Time constant of the rotor speed rate filter of the power loss detection, s.
 *
 * The engine control's own rotor speed rate filter (control-law-design.md 6, step 2). Valid range
 * 0.00625 .. 1 s. Source: design: control-law-design.md 6.
 */
#define MOD_PL_TAU 0.05f

/**
 * Frames the power loss condition must hold before the power loss is declared, 0.1 s, frames.
 *
 * Long against a single bad sample (the torque and rotor speed are voted); short against the rotor
 * speed decay at cruise power (23 %/s: 2.3 % in 0.1 s). Valid range 1 .. 160 frames. Source:
 * design: control-law-design.md 5.7.
 */
#define MOD_PL_FRAMES FCS_FRAMES(50u)

/**
 * Time within which the engine states must confirm a power loss, 3 s, frames.
 *
 * An engine without power is declared failed after its N1 has been below 55 % for 0.3 s: 0.8 to 1.6
 * s after the flame-out in the cases flown; twice that and a margin. Valid range 1 .. 16000 frames.
 * Source: design: control-law-design.md 5.7.
 */
#define MOD_PL_CONFIRM_FRAMES FCS_FRAMES(3000u)

/**
 * Time the AP DISCONNECT advisory is shown after a reversion, 2 s, frames.
 *
 * Valid range 1 .. 65535 frames. Source: design: control-law-design.md 4.5.
 */
#define MOD_AP_DISC_FRAMES FCS_FRAMES(2000u)

/**
 * Largest ground speed at which AUTO LAND is accepted, m/s.
 *
 * The automatic landing starts from a hover: it descends vertically and holds position. Valid range
 * 0 .. inf m/s. Source: design: control-law-design.md 4.5.
 */
#define MOD_AUTOLAND_GS_MAX 5.0f

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((MOD_PL_FRAMES) >= 1u) && ((MOD_PL_FRAMES) <= 160u), prm_MOD_PL_FRAMES);
AZOS_STATIC_ASSERT(((MOD_PL_CONFIRM_FRAMES) >= 1u) && ((MOD_PL_CONFIRM_FRAMES) <= 16000u), prm_MOD_PL_CONFIRM_FRAMES);
AZOS_STATIC_ASSERT(((MOD_AP_DISC_FRAMES) >= 1u) && ((MOD_AP_DISC_FRAMES) <= 65535u), prm_MOD_AP_DISC_FRAMES);

#endif /* FCS_MODES_PARAMS_H */
