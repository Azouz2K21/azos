/* GENERATED from params/fcs_cue.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_cue_params.h
 * @brief Parameters of the tactile cues of the active inceptors (fcs_cue.c), with units and
 *        sources. Requirements HLR-FCS-190 to HLR-FCS-197.
 *
 * Aircraft data are those of the AZOS helicopter model (sim/heli.c): gross weight 2700 kg,
 * main rotor radius 5.1 m, rotor speed 41.5 rad/s, engine maximum continuous power 410.7 kW
 * at 100 % torque (Arrius 2B2, EASA TCDS E.029). Engine sensitivities are the slopes of the model's engine maps near
 * maximum continuous power at ISA sea level.
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/fcs_cue.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-CUE-001 fcs_cue_params.h shall define each parameter of params/fcs_cue.ini with
 *      the value and type written there, and the compilation shall stop when an integer parameter
 *      is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_CUE_PARAMS_H
#define FCS_CUE_PARAMS_H

#include "fcs_types.h"
#include "azos/azos_types.h"

/* ---- Collective soft stop at the power limit (HLR-FCS-191, HLR-FCS-192) ---------------------- */

/**
 * Torque equivalent of 1 deg C of TOT margin, fraction of the present torque per deg C, 1/deg C.
 *
 * Where the TOT limits (hot day, N1 99 %, corrected N1 96 %) the model engine gives 17 deg C of TOT
 * per % N1 (11 to 22 deg C per % from 95 to 100 % N1, the steep rise of the rating data), and the
 * torque slope below makes this 0.05 / 17 = 0.003 of the present torque per deg C. Source:
 * analysis: engine model TOT map fitted to the Arrius 2B2 ratings (sim_heli.ini HELI_TOT_HI_N1).
 * Status: imported.
 */
#define CUE_TQF_PER_TOT 0.003f

/**
 * Torque equivalent of 1 % of N1 margin, fraction of the present torque per %: engine power goes as
 * ((N1c - 62) / 38)^1.8 in the model, so dP / P = 1.8 / (N1c - 62) = 0.047 to 0.054 per % from 100
 * to 95 % corrected N1, 1/%.
 *
 * checked in the simulator at 30 deg C and 2500 m: hover torque 72 %, N1 2.7 % below its limit, 80
 * % power available at the limit. Source: analysis: engine model power law, checked in the
 * simulator. Status: imported.
 */
#define CUE_TQF_PER_N1 0.05f

/**
 * Shaft power of one engine per % torque at 100 % rotor speed (HELI_P_TQ100 / 100), W (410.7 kW /
 * 100 %).
 *
 * Source: definition. Status: imported.
 */
#define CUE_W_PER_TQ 4107.0f

/**
 * Nominal gross weight, N (2700 kg x 9.80665 m/s^2), N.
 *
 * Source: definition: gross mass 2700 kg (control-law-design.md 8.1, the simulated aircraft) x
 * standard gravity 9.80665 m/s^2 (CGPM 1901).
 */
#define CUE_WEIGHT_N 26478.0f

/**
 * Climb rate per unit of excess power over weight in a hover, (m/s)/(W/N): momentum theory, dP/dVc
 * = W/2, (m/s)/(W/N).
 *
 * Momentum theory: in a hover dP/dVc = W/2. Source: analysis: momentum theory. Status: imported.
 */
#define CUE_K_CLIMB_HOVER 2.0f

/**
 * Climb rate per unit of excess power over weight in forward flight, (m/s)/(W/N): dP/dVc = W,
 * (m/s)/(W/N).
 *
 * Momentum theory: in forward flight dP/dVc = W. Source: analysis: momentum theory. Status:
 * imported.
 */
#define CUE_K_CLIMB_FWD 1.0f

/**
 * Airspeed from which the forward-flight climb sensitivity applies, m/s.
 *
 * about 2 x hover induced velocity 11.5 m/s. Source: analysis: about 2 x hover induced velocity
 * 11.5 m/s. Status: imported.
 */
#define CUE_V_CLIMB_FWD 23.0f

/**
 * Collective lever travel per W of rotor power in a hover, 1/W.
 *
 * blade element: 88.7 m/s climb per unit collective; dP = W dVc / 2. Source: definition. Status:
 * imported.
 */
#define CUE_COLL_PER_W 8.5e-7f

/**
 * Time constant of the soft-stop position filter, s.
 *
 * Smooths the stop position computed from noisy engine margins; set in the cue scenarios, no
 * handling-qualities data. Source: assumed. Status: assumed.
 */
#define CUE_STOP_TAU 0.5f

/**
 * Rotor speed for full shaft power per % torque, %.
 *
 * torque is referred to 100 % rotor speed. Source: definition. Status: imported.
 */
#define CUE_NR_REF 100.0f

/* ---- Collective detent (HLR-FCS-193) --------------------------------------------------------- */

/**
 * Largest vertical speed at which the trim collective is learned, m/s.
 *
 * Steady level flight for learning the trim collective (HLR-FCS-193); set in the cue scenarios.
 * Source: assumed. Status: assumed.
 */
#define CUE_TRIM_HDOT 0.5f

/**
 * Largest bank at which the trim collective is learned, rad.
 *
 * 10 deg. Steady level flight for learning the trim collective (HLR-FCS-193); set in the cue
 * scenarios. Source: assumed. Status: assumed.
 */
#define CUE_TRIM_PHI (10.0f * FCS_D2R)

/**
 * Time constant of the trim collective filter, s.
 *
 * Averages the collective over a few seconds of steady flight; set in the cue scenarios. Source:
 * assumed. Status: assumed.
 */
#define CUE_TRIM_TAU 2.0f

/* ---- Envelope shaker (HLR-FCS-194) ----------------------------------------------------------- */

/**
 * Fraction of an attitude limit at which the shaker starts.
 *
 * The shaker warns before the limit; no handling-qualities data. Source: assumed. Status: assumed.
 */
#define CUE_ENV_ONSET 0.9f

/**
 * Attitude beyond the limit at which the shaker is at full level, rad.
 *
 * 3 deg. Full shaker just beyond the limit; no handling-qualities data. Source: assumed. Status:
 * assumed.
 */
#define CUE_ENV_OVER (3.0f * FCS_D2R)

/**
 * Bank envelope without protection (DEGRADED and DIRECT laws), rad.
 *
 * 45 deg. Bank of unprotected flight; no flight manual for the simulated aircraft. Source: assumed.
 * Status: assumed.
 */
#define CUE_PHI_LIM_DIRECT (45.0f * FCS_D2R)

/**
 * Pitch envelope without protection (DEGRADED and DIRECT laws), rad.
 *
 * 30 deg. Source: definition. Status: imported.
 */
#define CUE_THETA_LIM_DIRECT (30.0f * FCS_D2R)

/**
 * Airspeed at which the speed shaker starts, m/s.
 *
 * 148 kt, 7 kt below the 155 KIAS VNE at MSL of UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January
 * 2026, validation of EASA.R.009), section 15 EC135 T2+, III.8. Source: assumed. Status: assumed.
 */
#define CUE_VNE_ONSET 76.0f

/**
 * Never-exceed speed (indicated airspeed at mean sea level): full speed shaker, m/s.
 *
 * 155 KIAS = 79.7 m/s. The cue compares it with the FCS airspeed, the calibrated airspeed from the
 * raw pressures (HLR-FCS-023). The VNE reduction with altitude is in the flight manual, which is
 * not public, so the sea-level value is used at every altitude. Source: datasheet: UK CAA TCDS
 * UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009), section 15 EC135 T2+, page
 * 119, III.8.
 */
#define CUE_VNE 79.7f

/**
 * Lowest airspeed at which the airspeed is used, m/s.
 *
 * air data unreliable below, hal_air_t. Source: design: HLR-FCS-109 and HLR-FCS-110 (airspeed not
 * used below 15 m/s, rotor downwash).
 */
#define CUE_IAS_VALID 15.0f

/**
 * Rotor speed at which the low-rotor shaker starts, %.
 *
 * The shaker starts at the power-on minimum rotor speed; ROTOR LOW alert at 95 %. Source:
 * datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009),
 * section 15 EC135 T2+, III.9 (power-on minimum rotor speed 97 %).
 */
#define CUE_NR_ONSET 97.0f

/**
 * Rotor speed at which the low-rotor shaker is at full level, %.
 *
 * Full shaker well below the ROTOR LOW alert at 95 %; no flight manual. Source: assumed. Status:
 * assumed.
 */
#define CUE_NR_FULL 90.0f

/**
 * Descent rate at which the vortex-ring shaker starts, m/s.
 *
 * 0.35 x the hover induced velocity sqrt(W / (2 rho A)) = 11.5 m/s (2700 kg, R 5.1 m, ISA sea
 * level); the fraction is not taken from vortex-ring data. Source: assumed. Status: assumed.
 */
#define CUE_VRS_SINK_ONSET 4.0f

/**
 * Descent rate of full vortex-ring shaker, m/s.
 *
 * 0.6 x the hover induced velocity (11.5 m/s); the fraction is not taken from vortex-ring data.
 * Source: assumed. Status: assumed.
 */
#define CUE_VRS_SINK_FULL 7.0f

/**
 * Speed (airspeed when usable, else ground speed) below which the vortex-ring risk is full, m/s.
 *
 * 0.5 x the hover induced velocity (11.5 m/s); the fraction is not taken from vortex-ring data.
 * Source: assumed. Status: assumed.
 */
#define CUE_VRS_SPD_FULL 6.0f

/**
 * Speed (airspeed when usable, else ground speed) above which the wake is swept clear: no
 * vortex-ring risk, m/s.
 *
 * about the hover induced velocity. Source: analysis: about the hover induced velocity. Status:
 * imported.
 */
#define CUE_VRS_SPD_CLEAR 12.0f

/**
 * Height above ground below which the vortex-ring shaker is inhibited (landing), m.
 *
 * No vortex-ring cue in the landing flare; set in the cue scenarios. Source: assumed. Status:
 * assumed.
 */
#define CUE_VRS_MIN_AGL 10.0f

/* ---- Vote ------------------------------------------------------------------------------------ */

/**
 * Bits of a cue flag byte voted bit by bit, bits.
 *
 * Bits of a byte. Valid range 8 .. 8 bits. Source: definition. Status: imported.
 */
#define CUE_BYTE_BITS 8u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((CUE_BYTE_BITS) >= 8u) && ((CUE_BYTE_BITS) <= 8u), prm_CUE_BYTE_BITS);

#endif /* FCS_CUE_PARAMS_H */
