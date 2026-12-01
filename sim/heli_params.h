/**
 * @file heli_params.h
 * @brief Parameters of the helicopter model's outputs for the ground station's 3D view.
 *
 * Used by heli.c, evaluate(), for the rotor coning output (signal sim.coning_deg). The model's
 * own flight-dynamics constants are still in heli.c.
 */
#ifndef HELI_PARAMS_H
#define HELI_PARAMS_H

#define HELI_N_BLADES 4             /**< Main rotor blades (with solidity 0.075 and radius 5.1 m: chord 0.30 m). */
#define HELI_CONING_MIN_RAD (-0.05) /**< Lower limit of the coning output, rad. */
#define HELI_CONING_MAX_RAD 0.15    /**< Upper limit of the coning output, rad. */
#define HELI_CONING_NR_FADE 0.3     /**< Rotor speed / 100 % below which the coning output fades to zero (quadratically). */

#endif /* HELI_PARAMS_H */
