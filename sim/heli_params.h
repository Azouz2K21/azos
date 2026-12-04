/* GENERATED from params/sim_heli.ini by tools/gen_params.py - do not edit. */
/**
 * @file heli_params.h
 * @brief Constants of the helicopter flight dynamics model (sim/heli.c, sim/heli.h): airframe, main
 *        and tail rotor, fuselage, engines, hydraulics, skids, trim and crash limits.
 *
 * The model is a light twin of the H135 (EC135) class: 2.7 t, four-blade bearingless main
 * rotor of 10.2 m diameter, ducted tail rotor, two Arrius 2B2 turboshafts of 480 kW take-off power. Figures that
 * match published data of that class say so; the others are model choices ("assumed") that
 * give the handling and trim described in docs/design/control-law-design.md section 8 (trim
 * table of 8.11). Equations: blade-element and momentum theory as in W. Johnson, Helicopter
 * Theory (1980) and G. D. Padfield, Helicopter Flight Dynamics (2nd edition, 2007).
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_heli.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef HELI_PARAMS_H
#define HELI_PARAMS_H

#include "phys_params.h"
#include "azos/azos_types.h"

/* ---- Configuration --------------------------------------------------------------------------- */

/**
 * Servo actuators in the model: swashplate forward, left, right, and tail rotor, count.
 *
 * three-servo swashplate and one tail-rotor servo, the order of the HAL (HAL_ACT_*). Valid range 4
 * .. 4 count. Source: definition. Status: imported.
 */
#define HELI_ACTS 4

/**
 * Engines in the model, count.
 *
 * Valid range 1 .. 2 count. Source: datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026,
 * validation of EASA.R.009), section 15 EC135 T2+, III.2 and III.5.1 (two independent free
 * turbines, 2 x Arrius 2B2).
 */
#define HELI_ENGINES 2

/**
 * Hydraulic systems (each servo is a tandem ram, one half on each system), count.
 *
 * Valid range 1 .. 2 count. Source: definition: docs/design/actuators-mce.md. Status: imported.
 */
#define HELI_HYD_SYSTEMS 2

/**
 * Size of the crash reason text, with its terminating zero, bytes.
 *
 * Valid range 16 .. 256 bytes. Source: design. Status: imported.
 */
#define HELI_CRASH_TEXT 64

/* ---- Airframe -------------------------------------------------------------------------------- */

/**
 * Reference aircraft mass (when the inputs give none), kg.
 *
 * An operating mass between the empty mass of the class (about 1500 kg) and the 2910 kg maximum
 * mass of UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009), section
 * 15 EC135 T2+, III.12. Valid range 1500.0 .. 3500.0 kg. Source: assumed. Status: assumed.
 */
#define HELI_MASS 2700.0

/**
 * Roll moment of inertia, kg m^2.
 *
 * of the order of the published Bo 105 values (Padfield, Helicopter Flight Dynamics: about 1400,
 * 5000 and 4100 kg m^2 in roll, pitch and yaw at 2200 kg), scaled to the heavier and longer
 * aircraft. Valid range 500.0 .. 5000.0 kg m^2. Source: assumed. Status: assumed.
 */
#define HELI_IXX 1800.0

/**
 * Pitch moment of inertia, kg m^2.
 *
 * see HELI_IXX. Valid range 1000.0 .. 20000.0 kg m^2. Source: assumed. Status: assumed.
 */
#define HELI_IYY 7000.0

/**
 * Yaw moment of inertia, kg m^2.
 *
 * see HELI_IXX. Valid range 1000.0 .. 20000.0 kg m^2. Source: assumed. Status: assumed.
 */
#define HELI_IZZ 6000.0

/* ---- Skids and hard points (body axes from the reference point, x forward, y right, z down) ---- */

/**
 * Skid contact points: front and rear cross tube on each skid, count.
 *
 * Valid range 4 .. 4 count. Source: definition. Status: imported.
 */
#define HELI_SKID_POINTS 4

/**
 * Front skid contact points ahead of the reference point, m.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.0 .. 3.0 m. Source: assumed: skid gear of a
 * light twin, about 3 m between the cross tubes. Status: assumed.
 */
#define HELI_SKID_X_FWD 1.4

/**
 * Rear skid contact points (behind the reference point, so negative), m.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range -3.0 .. 0.0 m. Source: assumed: skid gear of a
 * light twin, about 3 m between the cross tubes. Status: assumed.
 */
#define HELI_SKID_X_AFT (-1.6)

/**
 * Skids left and right of the centre line (half the skid track), m.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.5 .. 2.0 m. Source: assumed: skid track of about
 * 2.2 m. Status: assumed.
 */
#define HELI_SKID_Y 1.1

/**
 * Skid contact points below the reference point, m.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.5 .. 3.0 m. Source: assumed. Status: assumed.
 */
#define HELI_SKID_Z 1.6

/**
 * Height of the reference point above flat ground with the aircraft resting on its skids (the zero
 * of the height above ground and of the radar altimeter), m.
 *
 * HELI_SKID_Z less the static skid compression at the reference mass, HELI_MASS PHYS_G0 /
 * (HELI_SKID_POINTS HELI_SKID_K) = 0.066 m, rounded to the millimetre. Valid range 0.5 .. 3.0 m.
 * Source: analysis: static equilibrium on the skid springs. Status: imported.
 */
#define HELI_REST_HEIGHT 1.534

/**
 * Tail stinger (lowest point of the tail) behind the reference point, m.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range -12.0 .. -3.0 m. Source: assumed: ducted tail
 * rotor about 6 m behind the reference point (HELI_L_TR). Status: assumed.
 */
#define HELI_STINGER_X (-7.0)

/**
 * Tail stinger below the reference point: touches the ground at about 10 deg nose up, m.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.0 .. 2.0 m. Source: assumed. Status: assumed.
 */
#define HELI_STINGER_Z 0.7

/**
 * Nose (lowest point of the cabin front) ahead of the reference point, m.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 1.0 .. 5.0 m. Source: assumed. Status: assumed.
 */
#define HELI_NOSE_X 2.4

/**
 * Nose below the reference point, m.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.0 .. 2.0 m. Source: assumed. Status: assumed.
 */
#define HELI_NOSE_Z 1.2

/* ---- Main rotor ------------------------------------------------------------------------------ */

/**
 * Main rotor blades, count.
 *
 * with solidity 0.075 and radius 5.1 m: chord 0.30 m. Valid range 2 .. 7 count. Source: datasheet:
 * UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009), section 15 EC135
 * T2+, III.2 (bearingless main rotor, 4 blades).
 */
#define HELI_N_BLADES 4

/**
 * Main rotor radius, m.
 *
 * Valid range 3.0 .. 8.0 m. Source: datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026,
 * validation of EASA.R.009), section 15 EC135 T2+, III.4.2 (main rotor diameter 10.20 m).
 */
#define HELI_R_MR 5.1

/**
 * Main rotor disc area pi R^2, m^2.
 *
 * Valid range 28.0 .. 202.0 m^2. Source: definition. Status: imported.
 */
#define HELI_A_MR (PHYS_PI * HELI_R_MR * HELI_R_MR)

/**
 * Main rotor solidity N c / (pi R).
 *
 * four blades of 0.30 m chord on a 5.1 m radius. Valid range 0.03 .. 0.15. Source: assumed: H135
 * class. Status: assumed.
 */
#define HELI_SIGMA 0.075

/**
 * Blade lift-curve slope, 1/rad.
 *
 * usual value for a rotor blade section with compressibility and tip losses (2 pi reduced by about
 * 10 %). Valid range 4.0 .. 6.5 1/rad. Source: assumed: textbook value (Johnson, Helicopter
 * Theory). Status: assumed.
 */
#define HELI_A_LIFT 5.7

/**
 * Blade profile drag coefficient.
 *
 * usual range 0.008 to 0.012 for a helicopter blade. Valid range 0.006 .. 0.02. Source: assumed:
 * textbook value (Johnson, Helicopter Theory). Status: assumed.
 */
#define HELI_CD0 0.011

/**
 * Main rotor speed at 100 % NR, rad/s.
 *
 * 396 rpm, tip speed 212 m/s, the usual 200 to 220 m/s of a light helicopter; the TCDS gives rotor
 * speed limits in % only, and no public figure in rpm was found. Valid range 25.0 .. 60.0 rad/s.
 * Source: assumed. Status: assumed.
 */
#define HELI_OMEGA0 41.5

/**
 * Blade Lock number gamma = rho a c R^4 / I_b.
 *
 * usual range 5 to 10 for light-helicopter blades. Valid range 4.0 .. 12.0. Source: assumed.
 * Status: assumed.
 */
#define HELI_LOCK 8.0

/**
 * Hub moment stiffness per radian of disc tilt at 100 % NR (scaled with NR^2), N m/rad.
 *
 * bearingless rotor: with the thrust offset gives about 180 000 N m/rad in pitch and roll
 * (docs/design/control-law-design.md, rotor moment derivative). Valid range 0.0 .. 500000.0 N
 * m/rad. Source: assumed. Status: assumed.
 */
#define HELI_K_HUB 140000.0

/**
 * Hub position on the body z axis: 1.5 m above the reference point (z down, so negative), m.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range -3.0 .. 0.0 m. Source: assumed. Status: assumed.
 */
#define HELI_HUB_Z (-1.5)

/**
 * Induced power factor of momentum theory; also the hover value of Johnson's vortex-ring fit.
 *
 * Valid range 1.0 .. 1.3. Source: analysis: textbook value kappa = 1.15 (W. Johnson, Helicopter
 * Theory, 1980). Status: imported.
 */
#define HELI_KAPPA 1.15

/**
 * Collective pitch at full collective (0 at minimum), deg.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 10.0 .. 25.0 deg. Source: assumed. Status:
 * assumed.
 */
#define HELI_COLL_MAX_DEG 18.0

/**
 * Longitudinal cyclic at full stick, deg.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 5.0 .. 20.0 deg. Source: assumed. Status: assumed.
 */
#define HELI_LON_MAX_DEG 10.0

/**
 * Lateral cyclic at full stick, deg.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 3.0 .. 15.0 deg. Source: assumed. Status: assumed.
 */
#define HELI_LAT_MAX_DEG 7.0

/**
 * Polar moment of inertia of the rotor and drive train about the shaft, kg m^2.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 500.0 .. 5000.0 kg m^2. Source: assumed. Status:
 * assumed.
 */
#define HELI_I_ROTOR 2000.0

/**
 * Dynamic-inflow time constant, s.
 *
 * of the order of the Pitt-Peters time constant of a light rotor in the hover. Valid range 0.01 ..
 * 1.0 s. Source: assumed. Status: assumed.
 */
#define HELI_TAU_INFLOW 0.1

/**
 * Lowest thrust coefficient (blade stall is not modelled).
 *
 * Valid range -0.01 .. 0.0. Source: design: numerical guard. Status: imported.
 */
#define HELI_CT_MIN (-0.004)

/**
 * Highest thrust coefficient: about three times the hover value (blade stall is not modelled).
 *
 * Valid range 0.01 .. 0.05. Source: design: numerical guard. Status: imported.
 */
#define HELI_CT_MAX 0.02

/**
 * Factor of the advance ratio in the profile power, P0 = sigma Cd0 / 8 rho A (Omega R)^3 (1 + K
 * mu^2).
 *
 * Valid range 3.0 .. 5.0. Source: analysis: K = 4.65 (R. W. Prouty, Helicopter Performance,
 * Stability, and Control; W. Z. Stepniewski and C. N. Keys, Rotary-Wing Aerodynamics). Status:
 * imported.
 */
#define HELI_PROFILE_K 4.65

/**
 * Numerator of the first-order flapping terms: disc time constant 16 / (gamma Omega) and lag of the
 * disc behind a pitching or rolling shaft (16 / gamma) q / Omega.
 *
 * Valid range 16.0 .. 16.0. Source: definition: first-order tip-path-plane dynamics (Padfield,
 * Helicopter Flight Dynamics, chapter 3). Status: imported.
 */
#define HELI_FLAP_K 16.0

/**
 * Largest steady disc tilt relative to the shaft, rad.
 *
 * Valid range 0.1 .. 0.5 rad. Source: design: flapping stop of the model. Status: imported.
 */
#define HELI_BETA_MAX 0.25

/**
 * Shortest flapping time constant (the integration step is 625 us), s.
 *
 * Valid range 0.005 .. 0.05 s. Source: design: numerical guard. Status: imported.
 */
#define HELI_TAU_FLAP_MIN 0.02

/**
 * Longest flapping time constant (rotor slowing down), s.
 *
 * Valid range 0.1 .. 1.0 s. Source: design: numerical guard. Status: imported.
 */
#define HELI_TAU_FLAP_MAX 0.2

/**
 * Smallest rotor speed used in the flapping and torque terms (no division by a stopped rotor),
 * rad/s.
 *
 * Valid range 1.0 .. 10.0 rad/s. Source: design: numerical guard. Status: imported.
 */
#define HELI_OMEGA_MIN_AERO 5.0

/* ---- Coning output (ground station 3D view, signal sim.coning_deg) --------------------------- */

/**
 * Lower limit of the coning output, rad.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Source: assumed. Status: assumed.
 */
#define HELI_CONING_MIN_RAD (-0.05)

/**
 * Upper limit of the coning output, rad.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Source: assumed. Status: assumed.
 */
#define HELI_CONING_MAX_RAD 0.15

/**
 * Rotor speed / 100 % below which the coning output fades to zero.
 *
 * quadratically. Source: assumed. Status: assumed.
 */
#define HELI_CONING_NR_FADE 0.3

/* ---- Swashplate (servo positions -1 .. 1) ---------------------------------------------------- */

/**
 * Servo travel from mid to full or minimum collective.
 *
 * with HELI_SWASH_CYC keeps full collective plus full cyclic within the servo travel. Valid range
 * 0.1 .. 1.0. Source: design: rigging of the model. Status: imported.
 */
#define HELI_SWASH_COLL 0.6

/**
 * Servo travel for full cyclic (forward servo for longitudinal, left and right servos in opposition
 * for lateral).
 *
 * Valid range 0.1 .. 1.0. Source: design: rigging of the model. Status: imported.
 */
#define HELI_SWASH_CYC 0.4

/**
 * Difference between the left and right servos at full lateral cyclic.
 *
 * Valid range 0.2 .. 2.0. Source: definition. Status: imported.
 */
#define HELI_SWASH_DIFF (2.0 * HELI_SWASH_CYC)

/* ---- Main rotor inflow ----------------------------------------------------------------------- */

/**
 * First guess of the induced velocity for an air start (about the hover value sqrt(T / (2 rho A)) =
 * 11.5 m/s at 2700 kg), m/s.
 *
 * Valid range 5.0 .. 20.0 m/s. Source: analysis: momentum theory at the reference mass. Status:
 * imported.
 */
#define HELI_VI_START 11.0

/**
 * Smallest start value of the inflow iteration, m/s.
 *
 * Valid range 0.01 .. 1.0 m/s. Source: design: numerical guard. Status: imported.
 */
#define HELI_VI_MIN 0.1

/**
 * Hover induced velocity below which the rotor is taken as unloaded (no inflow), m/s.
 *
 * Valid range 0.0 .. 1.0 m/s. Source: design: numerical guard. Status: imported.
 */
#define HELI_VH0_MIN 0.05

/**
 * Newton iterations of the momentum-theory inflow per evaluation, count.
 *
 * Valid range 1 .. 100 count. Source: design: numerical method (started from the present induced
 * velocity). Status: imported.
 */
#define HELI_INFLOW_ITER 10

/**
 * Smallest resultant velocity at the disc in the inflow iteration (no division by zero), m/s.
 *
 * Valid range 0.001 .. 1.0 m/s. Source: design: numerical guard. Status: imported.
 */
#define HELI_INFLOW_D_MIN 0.05

/**
 * Smallest derivative of the inflow residual (keeps the Newton step bounded).
 *
 * Valid range 0.01 .. 1.0. Source: design: numerical guard. Status: imported.
 */
#define HELI_INFLOW_DF_MIN 0.2

/**
 * Relaxation of the Newton step of the inflow iteration.
 *
 * Valid range 0.1 .. 1.0. Source: design: numerical method. Status: imported.
 */
#define HELI_INFLOW_RELAX 0.7

/**
 * Largest inflow in units of the hover induced velocity (plus 1 m/s).
 *
 * Valid range 1.0 .. 10.0. Source: design: numerical guard. Status: imported.
 */
#define HELI_INFLOW_MAX_K 4.0

/**
 * Lowest climb ratio Vc / vh of Johnson's vortex-ring fit; below it the windmill branch of momentum
 * theory applies.
 *
 * Valid range -2.0 .. -2.0. Source: analysis: range of the empirical fit (W. Johnson, Helicopter
 * Theory, 1980). Status: imported.
 */
#define HELI_VR_X_MIN (-2.0)

/**
 * Johnson's vortex-ring fit vi / vh = kappa - k1 x - k2 x^2 - k3 x^3 - k4 x^4, x = Vc / vh:
 * coefficient k1.
 *
 * Valid range 1.125 .. 1.125. Source: analysis: empirical fit to flight and wind-tunnel data (W.
 * Johnson, Helicopter Theory, 1980). Status: imported.
 */
#define HELI_VR_K1 1.125

/**
 * Johnson's vortex-ring fit: coefficient k2 (see HELI_VR_K1).
 *
 * Valid range 1.372 .. 1.372. Source: analysis: empirical fit to flight and wind-tunnel data (W.
 * Johnson, Helicopter Theory, 1980). Status: imported.
 */
#define HELI_VR_K2 1.372

/**
 * Johnson's vortex-ring fit: coefficient k3 (see HELI_VR_K1).
 *
 * Valid range 1.718 .. 1.718. Source: analysis: empirical fit to flight and wind-tunnel data (W.
 * Johnson, Helicopter Theory, 1980). Status: imported.
 */
#define HELI_VR_K3 1.718

/**
 * Johnson's vortex-ring fit: coefficient k4 (see HELI_VR_K1).
 *
 * Valid range 0.655 .. 0.655. Source: analysis: empirical fit to flight and wind-tunnel data (W.
 * Johnson, Helicopter Theory, 1980). Status: imported.
 */
#define HELI_VR_K4 0.655

/**
 * Hub height, in rotor radii, above which there is no ground effect, R.
 *
 * (R / 4z)^2 is below 1/256 there. Valid range 2.0 .. 6.0 R. Source: design: model choice. Status:
 * imported.
 */
#define HELI_IGE_H_MAX_R 4.0

/**
 * Factor of the hub height in the ground-effect term (R / (4 z))^2.
 *
 * Valid range 4.0 .. 4.0. Source: analysis: I. C. Cheeseman and W. E. Bennett, The Effect of the
 * Ground on a Helicopter Rotor in Forward Flight, ARC R&M 3021, 1955 (method of images). Status:
 * imported.
 */
#define HELI_IGE_CB_K 4.0

/**
 * Smallest hub height used in the ground-effect term (no division by zero below the ground), m.
 *
 * Valid range 0.1 .. 2.0 m. Source: design: numerical guard. Status: imported.
 */
#define HELI_IGE_H_MIN 0.6

/**
 * Largest reduction of the inflow in ground effect.
 *
 * Valid range 0.1 .. 0.9. Source: design: model choice. Status: imported.
 */
#define HELI_IGE_K_MAX 0.5

/* ---- Tail rotor (ducted fan) ----------------------------------------------------------------- */

/**
 * Tail rotor arm behind the reference point, m.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 3.0 .. 10.0 m. Source: assumed: H135 class, ducted
 * tail rotor. Status: assumed.
 */
#define HELI_L_TR 6.0

/**
 * Tail rotor position on the body z axis: 1 m above the reference point (z down, so negative), m.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range -3.0 .. 1.0 m. Source: assumed. Status: assumed.
 */
#define HELI_Z_TR (-1.0)

/**
 * Tail rotor thrust per degree of blade pitch at 100 % NR, N/deg.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 50.0 .. 1000.0 N/deg. Source: assumed: sized for
 * the hover anti-torque within the pedal range. Status: assumed.
 */
#define HELI_K_TR 250.0

/**
 * Tail rotor thrust lost per m/s of sideways air through the duct, at 100 % NR, N s/m.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.0 .. 500.0 N s/m. Source: assumed. Status:
 * assumed.
 */
#define HELI_KV_TR 120.0

/**
 * Tail rotor (duct) disc area, m^2.
 *
 * pi D^2 / 4 of the 1.00 m Fenestron (0.8 before the check). Valid range 0.3 .. 2.0 m^2. Source:
 * datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009),
 * section 15 EC135 T2+, III.4.3 (tail rotor diameter 1.00 m).
 */
#define HELI_A_TR 0.785

/**
 * Tail rotor pitch with the tail servo centred, deg.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.0 .. 15.0 deg. Source: assumed. Status: assumed.
 */
#define HELI_TR_PITCH0 7.0

/**
 * Tail rotor pitch change from centre to full tail servo, deg.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 5.0 .. 40.0 deg. Source: assumed. Status: assumed.
 */
#define HELI_TR_PITCH_RANGE 18.0

/**
 * Induced power factor of the tail rotor.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 1.0 .. 1.5. Source: assumed: a little above the
 * main rotor's (small fan, duct losses). Status: assumed.
 */
#define HELI_TR_KAPPA 1.2

/**
 * Tail rotor profile power at 100 % NR (scaled with NR^3), W.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.0 .. 50000.0 W. Source: assumed. Status:
 * assumed.
 */
#define HELI_TR_P0 8000.0

/**
 * Time constant with which the tail rotor runs down behind a failed drive shaft, s.
 *
 * A shrouded fan of small inertia under its blade drag: 15 % of speed and 28 % of thrust are lost
 * in 65 ms, 92 % of the thrust in 0.5 s. Not from data of the type. Valid range 0.01 .. 60 s.
 * Source: assumed. Status: assumed.
 */
#define HELI_TR_RUNDOWN_S 0.4

/* ---- Fuselage and tail surfaces -------------------------------------------------------------- */

/**
 * Fuselage drag area, forward, m^2.
 *
 * equivalent flat-plate area of a light twin with skids. Valid range 0.5 .. 5.0 m^2. Source:
 * assumed. Status: assumed.
 */
#define HELI_FX_AREA 1.4

/**
 * Fuselage drag area, sideways, m^2.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 2.0 .. 20.0 m^2. Source: assumed. Status: assumed.
 */
#define HELI_FY_AREA 8.0

/**
 * Fuselage drag area, vertical, m^2.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 2.0 .. 30.0 m^2. Source: assumed. Status: assumed.
 */
#define HELI_FZ_AREA 10.0

/**
 * Horizontal stabiliser area, m^2.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.5 .. 4.0 m^2. Source: assumed. Status: assumed.
 */
#define HELI_S_HS 1.5

/**
 * Horizontal stabiliser arm behind the reference point, m.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 2.0 .. 10.0 m. Source: assumed. Status: assumed.
 */
#define HELI_L_HS 5.5

/**
 * Vertical fin area, m^2.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.3 .. 4.0 m^2. Source: assumed. Status: assumed.
 */
#define HELI_S_VF 1.2

/**
 * Vertical fin arm behind the reference point, m.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 2.0 .. 10.0 m. Source: assumed. Status: assumed.
 */
#define HELI_L_VF 6.0

/**
 * Lift-curve slope of the stabiliser and fin, 1/rad.
 *
 * low-aspect-ratio surfaces in the rotor wake. Valid range 2.0 .. 6.3 1/rad. Source: assumed.
 * Status: assumed.
 */
#define HELI_A_SURF 3.5

/**
 * Airspeed above which the stabiliser and fin start to act (below it they sit in the downwash),
 * m/s.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.0 .. 20.0 m/s. Source: assumed. Status: assumed.
 */
#define HELI_SURF_V0 5.0

/**
 * Airspeed band over which the stabiliser and fin fade in (full effect from 15 m/s), m/s.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 1.0 .. 30.0 m/s. Source: assumed. Status: assumed.
 */
#define HELI_SURF_FADE_V 10.0

/**
 * Largest angle of attack or sideslip of the stabiliser and fin (stall), rad.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.1 .. 0.6 rad. Source: assumed: about 23 deg, the
 * stall of a low-aspect-ratio surface. Status: assumed.
 */
#define HELI_SURF_ALPHA_MAX 0.4

/* ---- Rotor speed and drive ------------------------------------------------------------------- */

/**
 * Accessory power (gearbox, pumps, generators) at 100 % NR, W.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.0 .. 50000.0 W. Source: assumed. Status:
 * assumed.
 */
#define HELI_P_ACC 15000.0

/**
 * Rotor speed / 100 % above which the accessory power stops growing.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 1.0 .. 1.5. Source: assumed. Status: assumed.
 */
#define HELI_NR_ACC_MAX 1.2

/**
 * Smallest rotor speed, as a fraction of 100 % NR, used to turn engine power into shaft torque (an
 * engine starting against a stopped rotor).
 *
 * Valid range 0.1 .. 1.0. Source: design: numerical guard. Status: imported.
 */
#define HELI_OMEGA_ENG_MIN_FRAC 0.35

/**
 * Drive-train friction torque at rest, N m.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.0 .. 200.0 N m. Source: assumed. Status:
 * assumed.
 */
#define HELI_Q_FRIC0 20.0

/**
 * Drive-train friction torque per rad/s of rotor speed, N m s/rad.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.0 .. 20.0 N m s/rad. Source: assumed. Status:
 * assumed.
 */
#define HELI_Q_FRIC_K 2.0

/**
 * Rotor speed below which friction holds a rotor that the engines do not drive, rad/s.
 *
 * Valid range 0.0 .. 2.0 rad/s. Source: design: numerical guard. Status: imported.
 */
#define HELI_OMEGA_STOP 0.5

/* ---- Engines --------------------------------------------------------------------------------- */

/**
 * Engine power at N1 100 % (sea level, ISA), W.
 *
 * Arrius 2B2 take-off rating 480 kW at N1 99.9 % (54 105 rpm), taken at N1 100 %: the model engine
 * is the data sheet's minimum engine in power. Valid range 200000.0 .. 1000000.0 W. Source:
 * datasheet: EASA TCDS E.029 Arrius 2 series, Issue 09 (15 March 2019), page 7, III.6 (ratings) and
 * page 10, IV.4.1 (N1).
 */
#define HELI_P_ENG_REF 480000.0

/**
 * Maximum continuous power of one engine: 100 % torque at 100 % NR, W.
 *
 * Arrius 2B2 maximum continuous rating 432 kW. It is also the torque scale of the EC135 data sheet
 * within 1 % (UK.TC.R.00064 III.5.3.1: 557 kW at 128 %, 544 kW at 125 %). Valid range 200000.0 ..
 * 1000000.0 W. Source: datasheet: EASA TCDS E.029 Arrius 2 series, Issue 09 (15 March 2019), page
 * 7, III.6 (ratings).
 */
#define HELI_P_MCP 432000.0

/**
 * Gas generator speed of ground idle: the power map gives zero power there, and hot and hung starts
 * act below it, %.
 *
 * Zero-power point of the model's power map, above the 60 % minimum stabilised N1 of the Arrius 2B2
 * (EASA TCDS E.029 Arrius 2 series, Issue 09 (15 March 2019), IV.4.1). Valid range 40.0 .. 80.0 %.
 * Source: assumed. Status: assumed.
 */
#define HELI_N1_IDLE 62.0

/**
 * Gas generator speed span from ground idle to 100 %, over which the power map rises to
 * HELI_P_ENG_REF, %.
 *
 * Valid range 20.0 .. 60.0 %. Source: definition. Status: imported.
 */
#define HELI_N1_P_SPAN (PHYS_PERCENT - HELI_N1_IDLE)

/**
 * Largest normalised gas generator speed of the power map (N1 about 115 %).
 *
 * Valid range 1.0 .. 2.0. Source: design: model choice. Status: imported.
 */
#define HELI_ENG_X_MAX 1.4

/**
 * Exponent of the power map P = P_ref x^n, x = (N1 - idle) / (100 - idle).
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 1.0 .. 3.0. Source: assumed: shape of a turboshaft
 * power-speed characteristic. Status: assumed.
 */
#define HELI_ENG_P_EXP 1.8

/**
 * Largest power ratio P / P_ref given to the inverse power map (about HELI_ENG_X_MAX^n).
 *
 * Valid range 1.0 .. 3.0. Source: design: model choice. Status: imported.
 */
#define HELI_ENG_P_RATIO_MAX 1.8

/**
 * Steady corrected N1 at zero fuel demand of the fuel map N1 = a + b wf, %.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.0 .. 60.0 %. Source: assumed: gives ground idle
 * near wf 0.36 and 100 % near wf 0.83. Status: assumed.
 */
#define HELI_N1_WF0 33.0

/**
 * Steady corrected N1 per unit of fuel demand (slope of the fuel map), %.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 40.0 .. 120.0 %. Source: assumed. Status: assumed.
 */
#define HELI_N1_PER_WF 81.0

/**
 * Largest steady gas generator speed (overspeed protection of the engine control), %.
 *
 * Overspeed protection of the model, above the 105.5 % N1 of the Arrius 2B2 30-second OEI rating
 * (EASA TCDS E.029 Arrius 2 series, Issue 09 (15 March 2019), IV.4.1). Valid range 100.0 .. 130.0
 * %. Source: assumed. Status: assumed.
 */
#define HELI_N1_MAX 112.0

/**
 * Smallest fuel demand for light-off.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.0 .. 0.2. Source: assumed. Status: assumed.
 */
#define HELI_ENG_LIGHT_WF 0.02

/**
 * Smallest gas generator speed for light-off, %.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 5.0 .. 30.0 %. Source: assumed: usual light-off
 * window of a turboshaft start (above about 10 % N1). Status: assumed.
 */
#define HELI_ENG_LIGHT_N1 10.0

/**
 * Fuel demand below which a lit engine flames out (above the light-off value: hysteresis).
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.0 .. 0.2. Source: assumed. Status: assumed.
 */
#define HELI_ENG_FLAMEOUT_WF 0.03

/**
 * Gas generator speed the starter adds to a lit engine (assisted acceleration), %.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.0 .. 40.0 %. Source: assumed. Status: assumed.
 */
#define HELI_STARTER_N1_ADD 15.0

/**
 * Gas generator speed the starter holds an unlit engine at (dry motoring), %.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 10.0 .. 40.0 %. Source: assumed: usual starter
 * motoring speed of 20 to 25 % N1. Status: assumed.
 */
#define HELI_STARTER_N1 25.0

/**
 * Gas generator speed a hung start stagnates at (below ground idle), %.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 20.0 .. 60.0 %. Source: assumed. Status: assumed.
 */
#define HELI_HUNG_N1 45.0

/**
 * Gas generator acceleration time constant, lit, s.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.1 .. 5.0 s. Source: assumed. Status: assumed.
 */
#define HELI_N1_TAU_UP_LIT 0.5

/**
 * Gas generator acceleration time constant on the starter, unlit, s.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.1 .. 10.0 s. Source: assumed. Status: assumed.
 */
#define HELI_N1_TAU_UP_UNLIT 2.0

/**
 * Gas generator deceleration time constant, lit, s.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.1 .. 5.0 s. Source: assumed. Status: assumed.
 */
#define HELI_N1_TAU_DN_LIT 0.7

/**
 * Gas generator run-down time constant, unlit, s.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.1 .. 20.0 s. Source: assumed. Status: assumed.
 */
#define HELI_N1_TAU_DN_UNLIT 3.0

/**
 * Corrected turbine outlet temperature at zero fuel demand of the map TOT = a + b wc sqrt(100 /
 * N1c), deg C.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 100.0 .. 600.0 deg C. Source: assumed. Status:
 * assumed.
 */
#define HELI_TOT_BASE 300.0

/**
 * Corrected turbine outlet temperature per unit of corrected fuel flow at 100 % N1, deg C.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 100.0 .. 1200.0 deg C. Source: assumed. Status:
 * assumed.
 */
#define HELI_TOT_GAIN 600.0

/**
 * Smallest corrected N1 in the temperature map (no division by a stopped gas generator), %.
 *
 * Valid range 1.0 .. 30.0 %. Source: design: numerical guard. Status: imported.
 */
#define HELI_TOT_N1C_MIN 15.0

/**
 * Extra turbine outlet temperature of an injected hot start below ground idle, deg C.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 100.0 .. 1000.0 deg C. Source: assumed: enough to
 * pass the start limit of the flight software. Status: assumed.
 */
#define HELI_TOT_HOTSTART 600.0

/**
 * Turbine outlet temperature lag, lit, s.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.1 .. 10.0 s. Source: assumed. Status: assumed.
 */
#define HELI_TOT_TAU_LIT 1.2

/**
 * Turbine outlet temperature cooling time constant, unlit, s.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 1.0 .. 60.0 s. Source: assumed. Status: assumed.
 */
#define HELI_TOT_TAU_COOL 6.0

/**
 * Engine oil pressure at 100 % N1 (proportional to N1), bar.
 *
 * Within the Arrius 2B2 limits of 130 kPa minimum in flight and 1000 kPa maximum when starting
 * (EASA TCDS E.029 Arrius 2 series, Issue 09 (15 March 2019), IV.3.2); the normal pressure is not
 * published. Valid range 1.0 .. 10.0 bar. Source: assumed. Status: assumed.
 */
#define HELI_OIL_P100 4.5

/* ---- Hydraulics and servo actuators (simple model, without sim/actuator.c) ------------------- */

/**
 * Servo rate limit with both hydraulic systems (full travel is 2), 1/s.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.5 .. 10.0 1/s. Source: assumed: full travel in 1
 * s. Status: assumed.
 */
#define HELI_ACT_RATE 2.0

/**
 * Servo time constant, s.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.005 .. 0.2 s. Source: assumed: servo bandwidth
 * of about 6 Hz. Status: assumed.
 */
#define HELI_ACT_TAU 0.025

/**
 * Hydraulic pressure delivered by the gearbox pumps at speed, bar.
 *
 * 3000 psi = 206.8 bar, the usual system pressure of aircraft hydraulics. Valid range 100.0 ..
 * 350.0 bar. Source: assumed: 3000 psi class system. Status: assumed.
 */
#define HELI_HYD_NOMINAL 207.0

/**
 * Rotor speed at which the gearbox pumps start to build pressure, %.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.0 .. 60.0 %. Source: assumed. Status: assumed.
 */
#define HELI_PUMP_NR0 30.0

/**
 * Rotor speed band over which the pump pressure rises to nominal (nominal from 60 % NR), %.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 5.0 .. 60.0 %. Source: assumed. Status: assumed.
 */
#define HELI_PUMP_NR_SPAN 30.0

/**
 * Pressure the electric auxiliary pump holds system 1 at (IBIT, rigging), bar.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 100.0 .. 250.0 bar. Source: assumed. Status:
 * assumed.
 */
#define HELI_AUX_PUMP_BAR 180.0

/**
 * Hydraulic pressure time constant, s.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.05 .. 2.0 s. Source: assumed. Status: assumed.
 */
#define HELI_HYD_TAU 0.3

/**
 * Pressure above which a hydraulic system powers its half of the servos, bar.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 20.0 .. 200.0 bar. Source: assumed. Status:
 * assumed.
 */
#define HELI_HYD_MIN_BAR 100.0

/**
 * Share of the servo rate of one hydraulic system (two systems give the full rate).
 *
 * Valid range 0.5 .. 0.5. Source: definition: tandem ram, one half on each system. Status:
 * imported.
 */
#define HELI_HYD_SHARE 0.5

/**
 * Servo rate factor with one hydraulic system (a tandem ram moves faster than half rate on one
 * system: the other half bypasses).
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.5 .. 1.0. Source: assumed. Status: assumed.
 */
#define HELI_ACT_RATE_ONE_SYS 0.6

/**
 * Rate limit of a servo with the injected "slow" fault, 1/s.
 *
 * Valid range 0.01 .. 1.0 1/s. Source: design: fault injection. Status: imported.
 */
#define HELI_ACT_SLOW_RATE 0.15

/* ---- Skid contact ---------------------------------------------------------------------------- */

/**
 * Skid contact stiffness per contact point, N/m.
 *
 * static sink of about 7 cm at the reference mass. Valid range 10000.0 .. 1000000.0 N/m. Source:
 * assumed. Status: assumed.
 */
#define HELI_SKID_K 100000.0

/**
 * Skid contact damping per contact point, N s/m.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.0 .. 50000.0 N s/m. Source: assumed. Status:
 * assumed.
 */
#define HELI_SKID_C 8000.0

/**
 * Skid friction coefficient (sliding).
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 0.1 .. 1.0. Source: assumed: steel skid shoe on
 * concrete or grass. Status: assumed.
 */
#define HELI_SKID_MU 0.6

/**
 * Skid friction slope at low sliding speed, N s/m.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 1000.0 .. 100000.0 N s/m. Source: assumed. Status:
 * assumed.
 */
#define HELI_SKID_CT 20000.0

/**
 * Sliding speed below which a skid on flat ground has no friction direction, m/s.
 *
 * Valid range 1e-9 .. 1e-3 m/s. Source: design: numerical guard. Status: imported.
 */
#define HELI_SKID_VT_MIN 1e-6

/**
 * Friction force below which a skid on terrain is not scaled to the friction limit, N.
 *
 * Valid range 1e-12 .. 1e-6 N. Source: design: numerical guard. Status: imported.
 */
#define HELI_FRICTION_EPS 1e-9

/**
 * Skid normal force above which the skids are loaded (weight on wheels), N.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 100.0 .. 10000.0 N. Source: assumed: a few per
 * cent of the weight. Status: assumed.
 */
#define HELI_WOW_N 1000.0

/* ---- Turbulence (first-order Gauss-Markov per axis) ------------------------------------------ */

/**
 * Horizontal turbulence standard deviation at intensity 1, m/s.
 *
 * of the order of moderate turbulence near the ground in the Dryden model of MIL-HDBK-1797 (about 3
 * m/s horizontal at 10 m). Valid range 0.0 .. 10.0 m/s. Source: assumed. Status: assumed.
 */
#define HELI_TURB_SIGMA 2.5

/**
 * Correlation time of the horizontal turbulence, s.
 *
 * Turbulence model setting; not fitted to a standard spectrum. Valid range 0.1 .. 20.0 s. Source:
 * assumed. Status: assumed.
 */
#define HELI_TURB_TAU_H 3.0

/**
 * Correlation time of the vertical turbulence, s.
 *
 * Turbulence model setting; not fitted to a standard spectrum. Valid range 0.1 .. 20.0 s. Source:
 * assumed. Status: assumed.
 */
#define HELI_TURB_TAU_V 1.5

/**
 * Vertical turbulence standard deviation as a fraction of the horizontal one.
 *
 * Turbulence model setting; not fitted to a standard spectrum. Valid range 0.1 .. 1.0. Source:
 * assumed: vertical turbulence is weaker near the ground. Status: assumed.
 */
#define HELI_TURB_V_RATIO 0.5

/* ---- Trim and numerical methods -------------------------------------------------------------- */

/**
 * Iterations of inflow and flapping towards their steady values in each trim evaluation, count.
 *
 * Valid range 10 .. 1000 count. Source: design: numerical method. Status: imported.
 */
#define HELI_QS_ITER 60

/**
 * Relaxation of the inflow towards its target in each of those iterations.
 *
 * Valid range 0.1 .. 1.0. Source: design: numerical method. Status: imported.
 */
#define HELI_QS_RELAX 0.5

/**
 * Newton iterations of the trim, count.
 *
 * Valid range 5 .. 200 count. Source: design: numerical method. Status: imported.
 */
#define HELI_TRIM_ITER 40

/**
 * Perturbation of each trim variable for the numerical Jacobian.
 *
 * Valid range 1e-7 .. 1e-2. Source: design: numerical method. Status: imported.
 */
#define HELI_TRIM_DX 1e-4

/**
 * Largest change of a trim variable in one Newton iteration.
 *
 * Valid range 0.01 .. 1.0. Source: design: numerical method. Status: imported.
 */
#define HELI_TRIM_STEP_MAX 0.1

/**
 * Largest residual (acceleration, or scaled angular acceleration) of a successful trim, m/s^2.
 *
 * Valid range 0.001 .. 1.0 m/s^2. Source: design: numerical method. Status: imported.
 */
#define HELI_TRIM_TOL 0.05

/**
 * Weight of the angular-acceleration residuals against the linear ones in the trim, m.
 *
 * Valid range 1.0 .. 100.0 m. Source: design: numerical method. Status: imported.
 */
#define HELI_TRIM_M_SCALE 10.0

/**
 * Smallest pivot of the trim Jacobian (singular below).
 *
 * Valid range 1e-15 .. 1e-6. Source: design: numerical method. Status: imported.
 */
#define HELI_TRIM_PIVOT_MIN 1e-12

/**
 * First guess of the collective (hover trim, control-law-design.md 8.11).
 *
 * Valid range 0.0 .. 1.0. Source: analysis: trim table. Status: imported.
 */
#define HELI_TRIM_COLL0 0.52

/**
 * Ground speed above which the trim starts from the forward-flight guess, m/s.
 *
 * Valid range 1.0 .. 30.0 m/s. Source: design: numerical method. Status: imported.
 */
#define HELI_TRIM_FWD_V 10.0

/**
 * First guess of the collective in forward flight.
 *
 * Valid range 0.0 .. 1.0. Source: analysis: trim table. Status: imported.
 */
#define HELI_TRIM_COLL0_FWD 0.45

/**
 * First guess of the longitudinal cyclic in forward flight.
 *
 * Valid range -1.0 .. 1.0. Source: analysis: trim table. Status: imported.
 */
#define HELI_TRIM_LON0_FWD 0.2

/**
 * First guess of the pitch attitude in forward flight, rad.
 *
 * Valid range -0.5 .. 0.5 rad. Source: analysis: trim table. Status: imported.
 */
#define HELI_TRIM_THETA0_FWD (-0.05)

/**
 * Smallest |cos theta| in the Euler-angle kinematics (no division by zero at 90 deg pitch).
 *
 * Valid range 0.001 .. 0.2. Source: design: numerical guard. Status: imported.
 */
#define HELI_COS_THETA_MIN 0.05

/* ---- Start conditions ------------------------------------------------------------------------ */

/**
 * Height of the hover reset, m.
 *
 * Valid range 5.0 .. 300.0 m. Source: design. Status: imported.
 */
#define HELI_HOVER_HEIGHT 30.0

/**
 * Height of the cruise reset, m.
 *
 * Valid range 50.0 .. 3000.0 m. Source: design. Status: imported.
 */
#define HELI_CRUISE_HEIGHT 300.0

/**
 * Speed of the cruise reset (about the speed of least power, trim table), m/s.
 *
 * Valid range 10.0 .. 80.0 m/s. Source: design. Status: imported.
 */
#define HELI_CRUISE_SPEED 40.0

/**
 * Start speeds up to this are ground speeds (the flight control system holds ground speed there);
 * above it they are airspeeds along the heading, m/s.
 *
 * Valid range 0.0 .. 30.0 m/s. Source: design. Status: imported.
 */
#define HELI_START_GS_MAX 10.0

/**
 * Collective servo setting on the ground (flat pitch).
 *
 * Valid range 0.0 .. 0.3. Source: design. Status: imported.
 */
#define HELI_GROUND_COLL 0.05

/**
 * Pedal servo setting on the ground (about the anti-torque of flat pitch).
 *
 * Valid range -1.0 .. 1.0. Source: design. Status: imported.
 */
#define HELI_GROUND_PED 0.3

/**
 * Seed of the turbulence generator (any value except 0).
 *
 * Valid range 1 .. 4294967295. Source: design. Status: imported.
 */
#define HELI_RNG_SEED 0x2545F491u

/* ---- Crash detection ------------------------------------------------------------------------- */

/**
 * Touchdown sink rate above which the landing is a crash, m/s.
 *
 * Crash detector of the test equipment; no structural data. Valid range 1.0 .. 10.0 m/s. Source:
 * assumed: of the order of the limit drop of CS 27.725 (skid gear energy absorption). Status:
 * assumed.
 */
#define HELI_CRASH_VZ 3.5

/**
 * Touchdown ground speed above which the landing is a crash, m/s.
 *
 * Crash detector of the test equipment; no structural data. Valid range 5.0 .. 30.0 m/s. Source:
 * assumed. Status: assumed.
 */
#define HELI_CRASH_GS 15.0

/**
 * Bank or pitch at touchdown above which the landing is a crash, deg.
 *
 * Crash detector of the test equipment; no structural data. Valid range 5.0 .. 45.0 deg. Source:
 * assumed. Status: assumed.
 */
#define HELI_CRASH_ATT_DEG 20.0

/**
 * Bank on the ground above which the aircraft rolls over (dynamic rollover), deg.
 *
 * Crash detector of the test equipment; no structural data. Valid range 5.0 .. 45.0 deg. Source:
 * assumed: static rollover angle of a skid helicopter is about 30 deg; dynamic rollover happens
 * earlier. Status: assumed.
 */
#define HELI_ROLLOVER_DEG 18.0

/**
 * Rotor tip clearance above the ground below which the main rotor strikes, m.
 *
 * Valid range 0.0 .. 2.0 m. Source: design. Status: imported.
 */
#define HELI_ROTOR_CLEAR 0.3

/**
 * Rotor speed above which a tip touching the ground is a rotor strike, %.
 *
 * Valid range 0.0 .. 50.0 %. Source: design. Status: imported.
 */
#define HELI_CRASH_NR_MIN 10.0

/**
 * Depth of the reference point below the ground that is a ground impact, m.
 *
 * Valid range 0.1 .. 2.0 m. Source: design. Status: imported.
 */
#define HELI_CRASH_SINK 0.5

/**
 * True airspeed above which the structure fails (well above the VNE of the class, about 80 m/s),
 * m/s.
 *
 * About 1.2 times the 155 KIAS (79.7 m/s) VNE at MSL of UK CAA TCDS UK.TC.R.00064 Issue 03 (29
 * January 2026, validation of EASA.R.009), section 15 EC135 T2+, III.8: a structural failure for
 * the crash detector. Valid range 60.0 .. 150.0 m/s. Source: assumed. Status: assumed.
 */
#define HELI_VMAX_STRUCT 95.0

/**
 * Airborne load factor above which the aircraft is overstressed, g.
 *
 * the limit manoeuvring load factor of CS 27.337 (3.5). Valid range 2.0 .. 6.0 g. Source: standard:
 * CS 27.337. Status: imported.
 */
#define HELI_NZ_MAX 3.5

/**
 * Airborne load factor below which the aircraft is overstressed, g.
 *
 * the negative limit manoeuvring load factor of CS 27.337 (-1.0). Valid range -3.0 .. 0.0 g.
 * Source: standard: CS 27.337. Status: imported.
 */
#define HELI_NZ_MIN (-1.0)

/**
 * Rotor speed above which the rotor fails (overspeed), %.
 *
 * Well above the 106 % power-off maximum rotor speed of UK CAA TCDS UK.TC.R.00064 Issue 03 (29
 * January 2026, validation of EASA.R.009), section 15 EC135 T2+, III.9: a rotor failure for the
 * crash detector. Valid range 105.0 .. 150.0 %. Source: assumed. Status: assumed.
 */
#define HELI_NR_OVERSPEED 125.0

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((HELI_ACTS) >= 4) && ((HELI_ACTS) <= 4), prm_HELI_ACTS);
AZOS_STATIC_ASSERT(((HELI_ENGINES) >= 1) && ((HELI_ENGINES) <= 2), prm_HELI_ENGINES);
AZOS_STATIC_ASSERT(((HELI_HYD_SYSTEMS) >= 1) && ((HELI_HYD_SYSTEMS) <= 2), prm_HELI_HYD_SYSTEMS);
AZOS_STATIC_ASSERT(((HELI_CRASH_TEXT) >= 16) && ((HELI_CRASH_TEXT) <= 256), prm_HELI_CRASH_TEXT);
AZOS_STATIC_ASSERT(((HELI_SKID_POINTS) >= 4) && ((HELI_SKID_POINTS) <= 4), prm_HELI_SKID_POINTS);
AZOS_STATIC_ASSERT(((HELI_N_BLADES) >= 2) && ((HELI_N_BLADES) <= 7), prm_HELI_N_BLADES);
AZOS_STATIC_ASSERT(((HELI_INFLOW_ITER) >= 1) && ((HELI_INFLOW_ITER) <= 100), prm_HELI_INFLOW_ITER);
AZOS_STATIC_ASSERT(((HELI_QS_ITER) >= 10) && ((HELI_QS_ITER) <= 1000), prm_HELI_QS_ITER);
AZOS_STATIC_ASSERT(((HELI_TRIM_ITER) >= 5) && ((HELI_TRIM_ITER) <= 200), prm_HELI_TRIM_ITER);
AZOS_STATIC_ASSERT((HELI_RNG_SEED) >= 1u, prm_HELI_RNG_SEED);

#endif /* HELI_PARAMS_H */
