/* GENERATED from params/sim_heli.ini by tools/gen_params.py - do not edit. */
/**
 * @file heli_params.h
 * @brief Parameters of the helicopter model's outputs for the ground station's 3D view.
 *
 * Used by heli.c, evaluate(), for the rotor coning output (signal sim.coning_deg). The model's
 * own flight-dynamics constants are still in heli.c.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_heli.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef HELI_PARAMS_H
#define HELI_PARAMS_H

/**
 * Main rotor blades.
 *
 * with solidity 0.075 and radius 5.1 m: chord 0.30 m. Source: assumed. Status: assumed.
 */
#define HELI_N_BLADES 4

/**
 * Lower limit of the coning output, rad.
 *
 * Source: assumed. Status: assumed.
 */
#define HELI_CONING_MIN_RAD (-0.05)

/**
 * Upper limit of the coning output, rad.
 *
 * Source: assumed. Status: assumed.
 */
#define HELI_CONING_MAX_RAD 0.15

/**
 * Rotor speed / 100 % below which the coning output fades to zero.
 *
 * quadratically. Source: assumed. Status: assumed.
 */
#define HELI_CONING_NR_FADE 0.3

#endif /* HELI_PARAMS_H */
