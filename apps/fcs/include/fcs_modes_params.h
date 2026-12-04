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

AZOS_STATIC_ASSERT(((MOD_AP_DISC_FRAMES) >= 1u) && ((MOD_AP_DISC_FRAMES) <= 65535u), prm_MOD_AP_DISC_FRAMES);

#endif /* FCS_MODES_PARAMS_H */
