/* GENERATED from params/fcs_envelope.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_envelope_params.h
 * @brief Collective lever schedule and attitude limits of the NORMAL law, shared by the guidance
 *        (fcs_guidance.c) and the tactile cues (fcs_cue.c) so that the cues sit exactly where the
 *        protections act.
 *
 * Source: AZOS FCS design (SRS-HLR HLR-FCS-033, HLR-FCS-034, HLR-FCS-036); the values were the
 * guidance constants of release 1.1.0.
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/fcs_envelope.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-ENVELOPE-001 fcs_envelope_params.h shall define each parameter of
 *      params/fcs_envelope.ini with the value and type written there, and the compilation shall
 *      stop when an integer parameter is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_ENVELOPE_PARAMS_H
#define FCS_ENVELOPE_PARAMS_H

#include "fcs_types.h"

/**
 * Lever position of the centre of the hold detent (zero vertical-speed command), 0..1.
 *
 * Valid range 0.3 .. 0.7. Source: design: control-law-design.md 5.1 (detent 0.45..0.55,
 * HLR-FCS-030).
 */
#define FCS_LEVER_DETENT_POS 0.5f

/**
 * Half-width of the hold detent, lever 0..1.
 *
 * Valid range 0.01 .. 0.2 lever 0..1. Source: design: control-law-design.md 5.1 (detent 0.45..0.55,
 * HLR-FCS-030).
 */
#define FCS_LEVER_DETENT 0.05f

/**
 * Climb rate commanded with the lever fully up, m/s.
 *
 * Source: design: control-law-design.md 5.1 and 5.8 (+7.5 m/s at full up).
 */
#define FCS_LEVER_CLIMB_MAX 7.5f

/**
 * Descent rate commanded with the lever fully down, m/s.
 *
 * Source: design: control-law-design.md 5.1 and 5.8 (-5 m/s at full down).
 */
#define FCS_LEVER_DESC_MAX 5.0f

/**
 * Pitch attitude limit at low speed (translational-rate command), rad.
 *
 * 20 deg. Source: definition. Status: imported.
 */
#define FCS_ENV_THETA_LIM_TRC (20.0f * FCS_D2R)

/**
 * Pitch attitude limit in forward flight, rad.
 *
 * 25 deg. Source: definition. Status: imported.
 */
#define FCS_ENV_THETA_LIM_FWD (25.0f * FCS_D2R)

/**
 * Bank limit at low speed, rad.
 *
 * 20 deg. Source: design: control-law-design.md 5.8 (bank command 20 deg at low speed).
 */
#define FCS_ENV_PHI_LIM_TRC (20.0f * FCS_D2R)

/**
 * Bank limit in forward flight, rad.
 *
 * 35 deg. Source: design: control-law-design.md 5.8 (bank command 35 deg in forward flight).
 */
#define FCS_ENV_PHI_LIM_FWD (35.0f * FCS_D2R)

#endif /* FCS_ENVELOPE_PARAMS_H */
