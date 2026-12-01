/**
 * @file fcs_envelope_params.h
 * @brief Collective lever schedule and attitude limits of the NORMAL law, shared by the
 *        guidance (fcs_guidance.c) and the tactile cues (fcs_cue.c) so that the cues sit
 *        exactly where the protections act.
 *
 * Source: AZOS FCS design (SRS-HLR HLR-FCS-033, HLR-FCS-034, HLR-FCS-036); the values were the
 * guidance constants of release 1.1.0.
 */
#ifndef FCS_ENVELOPE_PARAMS_H
#define FCS_ENVELOPE_PARAMS_H

#include "fcs_types.h"

/** Lever position of the centre of the hold detent (zero vertical-speed command), 0..1. */
#define FCS_LEVER_DETENT_POS 0.5f
/** Half-width of the hold detent, lever 0..1. */
#define FCS_LEVER_DETENT 0.05f
/** Climb rate commanded with the lever fully up, m/s. */
#define FCS_LEVER_CLIMB_MAX 7.5f
/** Descent rate commanded with the lever fully down, m/s. */
#define FCS_LEVER_DESC_MAX 5.0f

/** Pitch attitude limit at low speed (translational-rate command), rad (20 deg). */
#define FCS_ENV_THETA_LIM_TRC (20.0f * FCS_D2R)
/** Pitch attitude limit in forward flight, rad (25 deg). */
#define FCS_ENV_THETA_LIM_FWD (25.0f * FCS_D2R)
/** Bank limit at low speed, rad (20 deg). */
#define FCS_ENV_PHI_LIM_TRC (20.0f * FCS_D2R)
/** Bank limit in forward flight, rad (35 deg). */
#define FCS_ENV_PHI_LIM_FWD (35.0f * FCS_D2R)

#endif /* FCS_ENVELOPE_PARAMS_H */
