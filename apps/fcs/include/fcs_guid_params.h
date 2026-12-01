/**
 * @file fcs_guid_params.h
 * @brief Guidance parameters of forward-flight turn coordination (fcs_guidance.c), in one place.
 *
 * Units are SI: m/s, rad, rad/s, 1/s.
 */
#ifndef FCS_GUID_PARAMS_H
#define FCS_GUID_PARAMS_H

/** Smallest forward speed used to turn a lateral acceleration into a turn rate, m/s. */
#define GUI_V_COORD_MIN 10.0f
/** Bandwidth of the filter on the lateral specific force used for turn coordination, 1/s. */
#define GUI_K_AY 1.0f
/** Ground speed above which the nose is turned toward the ground track, m/s. */
#define GUI_BETA_V_MIN 10.0f
/** Track-minus-heading (sideslip over the ground) to yaw rate, 1/s. */
#define GUI_K_BETA 0.2f
/** Largest yaw rate added to turn the nose toward the ground track, rad/s. */
#define GUI_R_BETA (3.0f * 0.0174532925f)
/** Integral gain of forward-flight heading hold (heading error to bank trim), 1/s. */
#define GUI_K_PSI_I 0.08f
/** Heading error within which the bank trim integrates, rad. */
#define GUI_PSI_I_BAND (5.0f * 0.0174532925f)
/** Largest bank trim of forward-flight heading hold, rad. */
#define GUI_PHI_TRIM_MAX (5.0f * 0.0174532925f)

#endif /* FCS_GUID_PARAMS_H */
