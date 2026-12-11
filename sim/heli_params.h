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
 * EC135 rotor solidity (4 blades, chord 0.29 m, R = 5.1 m). Valid range 0.03 .. 0.15. Source:
 * datasheet: S. Seher-Weiss, Comparing Different Approaches for Modeling the Vertical Motion of the
 * EC 135, 40th European Rotorcraft Forum (2014), table 1.
 */
#define HELI_SIGMA 0.0724

/**
 * Blade lift-curve slope, 1/rad.
 *
 * EC135 blade lift-curve slope used by DLR in its EC135 models. Valid range 4.0 .. 6.5 1/rad.
 * Source: datasheet: S. Seher-Weiss, Comparing Different Approaches for Modeling the Vertical
 * Motion of the EC 135, 40th European Rotorcraft Forum (2014), table 1.
 */
#define HELI_A_LIFT 5.6

/**
 * Blade profile drag coefficient.
 *
 * usual range 0.008 to 0.012 for a helicopter blade. Valid range 0.006 .. 0.02. Source: assumed:
 * textbook value (Johnson, Helicopter Theory). Status: assumed.
 */
#define HELI_CD0 0.011

/**
 * Rise of the mean blade profile drag with the thrust coefficient: delta = HELI_CD0 + HELI_CD2
 * C_T^2.
 *
 * Profile drag rises with blade loading. With the mean blade angle of attack 6 C_T / (sigma a),
 * 38.66 C_T^2 is 0.18 alpha^2, below the 0.4 alpha^2 of a typical aerofoil polar because the
 * induced factor HELI_KAPPA already holds part of the rise. With HELI_CD0 it gives the hover power
 * of the EC135 technical data (hover ceiling OGE at 2910 kg within 50 ft, OEI hover mass within 45
 * kg) and the power at VH within 1 %. Valid range 0.0 .. 100.0. Source: analysis: fit to the EC135
 * Technical Data hover and VH power (flight-model-validation.md, HOGE-1, OEI-1, LVL-1).
 */
#define HELI_CD2 38.66

/**
 * Main rotor speed at 100 % NR, rad/s.
 *
 * EC135 main rotor speed at 100 % NR: 395 rpm, a tip speed of 211 m/s at R = 5.1 m. Valid range
 * 25.0 .. 60.0 rad/s. Source: datasheet: S. Seher-Weiss, Comparing Different Approaches for
 * Modeling the Vertical Motion of the EC 135, 40th European Rotorcraft Forum (2014), table 1; 395
 * rpm in Doleschel and Emmerling, The EC135 Drive Train, ERF 2007, figure 2.
 */
#define HELI_OMEGA0 41.36

/**
 * Blade Lock number gamma = rho a c R^4 / I_b.
 *
 * EC135 Lock number; it sets the flap damping and the rate feedback of the flapping. Valid range
 * 4.0 .. 12.0. Source: datasheet: S. Seher-Weiss, Comparing Different Approaches for Modeling the
 * Vertical Motion of the EC 135, 40th European Rotorcraft Forum (2014), table 1.
 */
#define HELI_LOCK 7.35

/**
 * Hub moment stiffness per radian of disc tilt at 100 % NR (scaled with NR^2), N m/rad.
 *
 * Hub moment capacity of the bearingless EC135 rotor, about 2000 N m per degree of cyclic flapping
 * (equivalent hinge offset 8.7 % R). Valid range 0.0 .. 500000.0 N m/rad. Source: datasheet: K.
 * Kampa, B. Enenkl, G. Polz, G. Roth, Aeromechanic Aspects in the Design of the EC135, 23rd
 * European Rotorcraft Forum (1997), page 38.2.
 */
#define HELI_K_HUB 114600.0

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
 * Longitudinal cyclic range 21.8 deg over the full stick travel of 215 mm, so +-10.9 deg. Valid
 * range 5.0 .. 20.0 deg. Source: datasheet: K. Kampa, B. Enenkl, G. Polz, G. Roth, Aeromechanic
 * Aspects in the Design of the EC135, 23rd European Rotorcraft Forum (1997), table 3 page 38.11.
 */
#define HELI_LON_MAX_DEG 10.9

/**
 * Lateral cyclic at full stick, deg.
 *
 * Lateral cyclic range 15 deg over the full stick travel of 160 mm, so +-7.5 deg. Valid range 3.0
 * .. 15.0 deg. Source: datasheet: K. Kampa, B. Enenkl, G. Polz, G. Roth, Aeromechanic Aspects in
 * the Design of the EC135, 23rd European Rotorcraft Forum (1997), table 3 page 38.11.
 */
#define HELI_LAT_MAX_DEG 7.5

/**
 * Polar moment of inertia of the rotor and drive train about the shaft, kg m^2.
 *
 * Fitted to the manufacturer simulation of a double engine failure at 40 kt with the collective
 * held (AAIB report 3/2015, G-SPAO, 1.16.4): NR 60 to 70 % within 2 to 3 s, 50 % after about 4.5 s.
 * Consistent with four blades of flap inertia 204 kg m^2 (Seher-Weiss, ERF 2014, table 1) plus the
 * hinge-offset, hub and drive terms. Valid range 500.0 .. 5000.0 kg m^2. Source: analysis: fit to
 * AAIB report 3/2015 (G-SPAO), section 1.16.4.
 */
#define HELI_I_ROTOR 1150.0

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
 * Highest thrust coefficient: a numerical guard above the stall boundary (blade stall:
 * HELI_CTS_MAX0).
 *
 * Valid range 0.01 .. 0.05. Source: design: numerical guard. Status: imported.
 */
#define HELI_CT_MAX 0.02

/**
 * Stall boundary of the main rotor in the hover: the largest mean blade loading C_T / sigma.
 *
 * Rotor lift limit C_L / sigma of the McHugh wind-tunnel boundary, line fitted over the advance
 * ratios flown, 0.1 to 0.4 (VNE is mu 0.38): 0.153 at mu = 0 against 0.156 measured. Valid range
 * 0.08 .. 0.25. Source: datasheet: F. H. Harris, NASA/SP-2015-215959 vol. III (2015), figure 2-23
 * (McHugh, Clark and Soloman, NASA CR-145217, 1977).
 */
#define HELI_CTS_MAX0 0.153

/**
 * Fall of the stall boundary C_T / sigma per unit of advance ratio (retreating-blade stall).
 *
 * Line fit of the McHugh boundary over the advance ratios flown: 0.141 at mu 0.1, 0.135 at 0.2,
 * 0.12 at 0.3, 0.109 at 0.4 (fit 0.142, 0.131, 0.120, 0.109, within 0.004); beyond VNE, 0.07 at 0.6
 * (fit 0.087). Valid range 0.0 .. 0.5. Source: datasheet: F. H. Harris, NASA/SP-2015-215959 vol.
 * III (2015), figure 2-23 (McHugh, Clark and Soloman, NASA CR-145217, 1977).
 */
#define HELI_CTS_MAX_MU 0.11

/**
 * Lowest stall boundary C_T / sigma at any advance ratio.
 *
 * keeps the boundary positive beyond the speeds the model is flown at. Valid range 0.02 .. 0.2.
 * Source: design: numerical guard.
 */
#define HELI_CTS_MAX_MIN 0.08

/**
 * Stall onset as a share of the stall boundary: below it the blade-element thrust is used
 * unchanged.
 *
 * A rotor's thrust against collective rounds off before McHugh's maximum rather than at it; the
 * last 15 % below the boundary is rounded so that the thrust and its slope stay continuous. A level
 * 35 deg turn at 97 kt and 2700 kg (C_T / sigma 0.105) stays at the onset. Valid range 0.5 .. 1.0.
 * Source: assumed. Status: assumed.
 */
#define HELI_CTS_ONSET 0.85

/**
 * Thrust lost in deep stall: share of the stall-limited thrust lost when the loading asked is twice
 * the boundary.
 *
 * Past the stall an aerofoil's lift falls by about a quarter of its maximum (a NACA 0012 section
 * from 1.4 to about 1.0 a few degrees past the stall); the drop is reached when the blade-element
 * loading is twice the boundary. Valid range 0.0 .. 0.6. Source: assumed. Status: assumed.
 */
#define HELI_STALL_DROP 0.25

/**
 * Rise of the mean profile drag coefficient with the square of the blade loading asked beyond the
 * stall onset.
 *
 * The stalled part of the disc adds profile drag: up to 0.05 at the cap HELI_STALL_OVER_MAX, about
 * five times HELI_CD0, as a section's drag coefficient rises from 0.01 to 0.1 and more past the
 * stall. Valid range 0.0 .. 50.0. Source: assumed. Status: assumed.
 */
#define HELI_CD_STALL_K 5.0

/**
 * Retreating-blade stall moment per unit stall depth past the boundary, times T R (pitch up and
 * roll left).
 *
 * The moment starts at the boundary, where the lift of the retreating blades stops growing: below
 * it a 35 deg banked turn at 97 kt (1.22 g) has no stall moment, as on the EC135. At depth 0.1 past
 * the boundary it is 1.5 % of T R, about 1 deg of disc tilt with the EC135 hub moment; at the cap
 * 7.5 %, about 4.5 deg. Valid range 0.0 .. 1.0. Source: assumed. Status: assumed.
 */
#define HELI_STALL_M_K 0.15

/**
 * Stall depth past the boundary beyond which the retreating-blade stall moment grows no more.
 *
 * The moment tilts the disc, which unloads the stalled blades: at this depth it is 7.5 % of T R,
 * about 4.5 deg of disc tilt with the EC135 hub moment, less than the cyclic left in a 35 deg turn
 * at 97 kt. Uncapped, a deep stall rolled the aircraft past 140 deg within 2 s. Valid range 0.0 ..
 * 1.0. Source: assumed. Status: assumed.
 */
#define HELI_STALL_M_DEPTH_MAX 0.5

/**
 * Advance ratio at which the stall moment reaches its full value (none in the hover).
 *
 * Retreating-blade stall is a forward-flight effect: the moment grows with the advance ratio up to
 * 0.2 (about 80 kt) and is zero in the hover, where the stall is the same all round the disc. Valid
 * range 0.01 .. 0.5. Source: assumed. Status: assumed.
 */
#define HELI_STALL_MU_REF 0.2

/**
 * Largest stall depth of the model output and the stall moment.
 *
 * Past this depth the whole disc is stalled; the blade-element loading asked at low rotor speed in
 * a fast descent has no physical meaning. Valid range 1.0 .. 10.0. Source: design: numerical guard.
 */
#define HELI_STALL_DEPTH_MAX 2.0

/**
 * Largest blade loading C_T / sigma beyond the stall onset counted in the stall profile drag.
 *
 * Caps the mean profile drag of a fully stalled disc at about six times its unstalled value
 * (HELI_CD_STALL_K x 0.1^2 = 0.05), the order of the drag of a stalled section; beyond it the
 * windmill drive of the upflow takes over. Valid range 0.01 .. 0.5. Source: assumed. Status:
 * assumed.
 */
#define HELI_STALL_OVER_MAX 0.1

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
 * Gyroscopic cross-coupling of the tip-path plane: off-axis tilt per body rate over rotor speed.
 *
 * Hover flapping of a rotor with flap frequency near 1/rev: the disc lags a body rate by 16 / Lock
 * times rate / Omega on axis and tilts off axis by rate / Omega (gyroscopic). For the anticlockwise
 * rotor a pitch-up rate rolls the aircraft right (L_q > 0) and a roll-right rate pitches it down
 * (M_p < 0), as identified on the Bo 105 (Kaletka and Gimonet, ERF 1995: L_q 2.4, M_p -1.1 to
 * -1.9). Valid range 0.0 .. 2.0. Source: analysis: G. D. Padfield, Helicopter Flight Dynamics, 2nd
 * ed. (2007), section 3.2.1 (hover flapping response to body rates).
 */
#define HELI_FLAP_CROSS 1.0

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
 * Edgewise ratio Vx / vh above which the baseline inflow is momentum theory (point C).
 *
 * Johnson's baseline model bridges the vertical-descent gap of momentum theory below this speed.
 * Valid range 0.5 .. 1.0. Source: analysis: W. Johnson, Model for Vortex Ring State Influence on
 * Rotorcraft Flight Dynamics, NASA/TP-2005-213477 (2005), table 4.
 */
#define HELI_VRS_XC 0.75

/**
 * Climb ratio Vz / vh where the baseline cubic leaves the helicopter branch (point A).
 *
 * Measured inflow follows momentum theory down to Vz = -1.5 vh. Valid range -2.0 .. -1.0. Source:
 * analysis: W. Johnson, Model for Vortex Ring State Influence on Rotorcraft Flight Dynamics,
 * NASA/TP-2005-213477 (2005), table 4.
 */
#define HELI_VRS_ZA (-1.5)

/**
 * Climb ratio Vz / vh where the baseline cubic joins the windmill branch (point B).
 *
 * Just past ideal autorotation, Vz = -2 vh. Valid range -3.0 .. -2.0. Source: analysis: W. Johnson,
 * Model for Vortex Ring State Influence on Rotorcraft Flight Dynamics, NASA/TP-2005-213477 (2005),
 * table 4.
 */
#define HELI_VRS_ZB (-2.1)

/**
 * Shift of points A and B with (Vx / VxC)^2.
 *
 * Shape of the baseline model. Valid range 0.2 .. 0.2. Source: analysis: W. Johnson,
 * NASA/TP-2005-213477 (2005), table 3 (algorithm).
 */
#define HELI_VRS_Z_SHIFT 0.2

/**
 * Blend of point B toward A above Vx = VxC / 2.
 *
 * Shape of the baseline model. Valid range 0.7 .. 0.7. Source: analysis: W. Johnson,
 * NASA/TP-2005-213477 (2005), table 3 (algorithm).
 */
#define HELI_VRS_ZB_BLEND 0.7

/**
 * Edgewise ratio Vx / vh at which the vortex ring state ends (point M).
 *
 * Flight data: the effects vanish near Vx = vh (Drees, Taghizad). Valid range 0.5 .. 1.2. Source:
 * analysis: W. Johnson, Model for Vortex Ring State Influence on Rotorcraft Flight Dynamics,
 * NASA/TP-2005-213477 (2005), table 4.
 */
#define HELI_VRS_XM 0.95

/**
 * Climb ratio where the vortex-ring increment starts (point D).
 *
 * The increment joins the baseline with zero value and slope. Valid range -0.5 .. 0.0. Source:
 * analysis: W. Johnson, Model for Vortex Ring State Influence on Rotorcraft Flight Dynamics,
 * NASA/TP-2005-213477 (2005), table 4.
 */
#define HELI_VRS_ZD (-0.2)

/**
 * Climb ratio of the inflow minimum, upper edge of the unstable region (point N).
 *
 * Zero-slope (stability) boundary in vertical descent from helicopter and tiltrotor flight tests;
 * Drees roughness starts at -0.62, H-34 flight at -0.23. Valid range -1.0 .. -0.2. Source:
 * analysis: W. Johnson, Model for Vortex Ring State Influence on Rotorcraft Flight Dynamics,
 * NASA/TP-2005-213477 (2005), table 4.
 */
#define HELI_VRS_ZN (-0.45)

/**
 * Net inflow (Vz + v) / vh at point N.
 *
 * Local minimum of the mean inflow in vertical descent from the test data (Johnson figure 36).
 * Valid range 0.5 .. 1.2. Source: analysis: W. Johnson, Model for Vortex Ring State Influence on
 * Rotorcraft Flight Dynamics, NASA/TP-2005-213477 (2005), table 4.
 */
#define HELI_VRS_NN 0.85

/**
 * Climb ratio of the inflow maximum, lower edge of the unstable region (point X).
 *
 * Drees roughness ends at -1.53, H-34 flight at -1.25. Valid range -2.0 .. -1.0. Source: analysis:
 * W. Johnson, Model for Vortex Ring State Influence on Rotorcraft Flight Dynamics,
 * NASA/TP-2005-213477 (2005), table 4.
 */
#define HELI_VRS_ZX (-1.5)

/**
 * Net inflow (Vz + v) / vh at point X.
 *
 * Local maximum of the mean inflow (Johnson figure 36; 1.10 to 1.40 studied). Valid range 0.8 ..
 * 1.6. Source: analysis: W. Johnson, Model for Vortex Ring State Influence on Rotorcraft Flight
 * Dynamics, NASA/TP-2005-213477 (2005), table 4.
 */
#define HELI_VRS_NX 1.25

/**
 * Climb ratio where the increment returns to zero (point E).
 *
 * Ideal autorotation in vertical descent. Valid range -2.5 .. -1.5. Source: analysis: W. Johnson,
 * Model for Vortex Ring State Influence on Rotorcraft Flight Dynamics, NASA/TP-2005-213477 (2005),
 * table 4.
 */
#define HELI_VRS_ZE (-2.0)

/**
 * Exponent of the shape of the boundary at N with Vx.
 *
 * Shape of the stability boundary. Valid range 0.2 .. 0.2. Source: analysis: W. Johnson,
 * NASA/TP-2005-213477 (2005), table 3 (algorithm).
 */
#define HELI_VRS_EXP_N 0.2

/**
 * Exponent of the shape of the boundary at X with Vx.
 *
 * Shape of the stability boundary. Valid range 1.5 .. 1.5. Source: analysis: W. Johnson,
 * NASA/TP-2005-213477 (2005), table 3 (algorithm).
 */
#define HELI_VRS_EXP_X 1.5

/**
 * Exponent of the fade of the increment with Vx / VxM.
 *
 * The increment fades as (1 - (Vx / VxM)^6)^0.5. Valid range 6.0 .. 6.0. Source: analysis: W.
 * Johnson, NASA/TP-2005-213477 (2005), table 3 (algorithm).
 */
#define HELI_VRS_EXP_M 6.0

/**
 * Factor on the vortex-ring increment (f of Johnson's model).
 *
 * Full increment, as fitted to the flight data; 0 removes the instability. Valid range 0.0 .. 1.5.
 * Source: analysis: W. Johnson, Model for Vortex Ring State Influence on Rotorcraft Flight
 * Dynamics, NASA/TP-2005-213477 (2005), table 4.
 */
#define HELI_VRS_F 1.0

/**
 * Start of the Newton iteration above the helicopter-branch root, scaled with vh.
 *
 * Newton from above converges to the largest root, the helicopter branch. Valid range 1.0 .. 3.0.
 * Source: design: numerical method.
 */
#define HELI_VRS_V0_HELI 1.5

/**
 * Newton iterations of the momentum equation of the vortex-ring model, count.
 *
 * Quadratic convergence from the start used. Valid range 5 .. 100 count. Source: design: numerical
 * method.
 */
#define HELI_VRS_ITER 20

/**
 * Smallest divisor of the vortex-ring model.
 *
 * Keeps the Newton step finite. Valid range 1e-9 .. 1e-3. Source: design: numerical guard.
 */
#define HELI_VRS_EPS 1e-6

/**
 * Hub height, in rotor radii, above which there is no ground effect, R.
 *
 * (R / 4z)^2 is below 1/256 there. Valid range 2.0 .. 6.0 R. Source: design: model choice. Status:
 * imported.
 */
#define HELI_IGE_H_MAX_R 4.0

/**
 * Hayden's ground effect: induced power IGE / OGE = 1 / (A + B (2R / z)^2), constant A.
 *
 * Fit to helicopter flight-test data; at the EC135 hub height with the skids 1 m up (z = 0.8 R) it
 * cuts the induced power by 19 %, which gives the IGE OEI hover mass of the data within 1 %. The
 * Cheeseman-Bennett image model (9 %) gave 4 % too little. Valid range 0.9926 .. 0.9926. Source:
 * datasheet: J. S. Hayden, The Effect of the Ground on Helicopter Hovering Power Required, 32nd
 * Annual Forum of the American Helicopter Society (1976), fit to flight-test data.
 */
#define HELI_IGE_HAYDEN_A 0.9926

/**
 * Hayden's ground effect: constant B.
 *
 * See HELI_IGE_HAYDEN_A. Valid range 0.0379 .. 0.0379. Source: datasheet: J. S. Hayden, The Effect
 * of the Ground on Helicopter Hovering Power Required, 32nd Annual Forum of the American Helicopter
 * Society (1976), fit to flight-test data.
 */
#define HELI_IGE_HAYDEN_B 0.0379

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

/**
 * Stall limit of the Fenestron thrust at 100 % rotor speed in ISA sea-level air (either direction),
 * N.
 *
 * Fan blade stall at a C_T / sigma of about 0.18 for the EC135 fan (1.0 m, 10 blades of 0.05 m
 * chord, sigma 0.32, 187 m/s tip speed: about 1900 N), with the duct carrying as much again, gives
 * about 3800 N: twice the 1830 N the hover at 2700 kg needs. Valid range 1000.0 .. 10000.0 N.
 * Source: analysis: from the Fenestron geometry of Vialle and Arnaud, A New Generation of Fenestron
 * on EC135, 19th ERF (1993); C_T / sigma assumed. Status: assumed.
 */
#define HELI_TR_T_MAX 3800.0

/**
 * Fenestron stall onset as a share of its thrust limit.
 *
 * As HELI_CTS_ONSET: the fan thrust rounds off over the last 15 % below its limit. Valid range 0.5
 * .. 1.0. Source: assumed. Status: assumed.
 */
#define HELI_TR_T_ONSET 0.85

/**
 * Rise of the Fenestron profile power with the square of the thrust asked beyond the stall onset
 * (share of the limit).
 *
 * The stalled fan's profile power: 45 % more at the thrust limit, and rising as the demand goes
 * past it, as a stalled blade's drag does. Valid range 0.0 .. 200.0. Source: assumed. Status:
 * assumed.
 */
#define HELI_TR_P_STALL_K 20.0

/**
 * Thrust limit below which the Fenestron stall is not applied (fan stopped), N.
 *
 * Valid range 0.0 .. 100.0 N. Source: design: numerical guard.
 */
#define HELI_TR_T_EPS 1.0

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
 * Yaw damping of the fuselage, tail boom and fin turning in still air: yaw moment -K r |r| at ISA
 * sea-level density, N m s^2/rad^2.
 *
 * Cross-flow drag of the parts away from the centre of gravity turning in yaw, rho / 2 C_D S x^3
 * r|r|: the fin (1.26 m^2 at 6 m) about 200, the Fenestron shroud (about 1.5 m^2 at 6 m) about 240,
 * the boom (0.5 m deep from 1.5 to 6 m) about 100 and the cabin about 10, with C_D 1.0 to 1.2:
 * about 550; rounded up for the skids and the stabiliser end plates. The fuselage side drag
 * HELI_FY_AREA acts at the centre and gives no yaw moment. Valid range 0.0 .. 5000.0 N m s^2/rad^2.
 * Source: analysis: strip estimate from the EC135 general arrangement (Kampa et al., ERF 1997);
 * drag coefficients assumed. Status: assumed.
 */
#define HELI_YAW_DRAG_K 630.0

/**
 * Horizontal stabiliser area, m^2.
 *
 * Horizontal stabiliser of span 2.60 m and chord 0.52 m. Valid range 0.5 .. 4.0 m^2. Source:
 * datasheet: K. Kampa, B. Enenkl, G. Polz, G. Roth, Aeromechanic Aspects in the Design of the
 * EC135, 23rd European Rotorcraft Forum (1997), pages 38.9 and 38.10.
 */
#define HELI_S_HS 1.35

/**
 * Horizontal stabiliser arm behind the reference point, m.
 *
 * H135-class model value; not in the public type-certificate or engine data sheets (needs
 * manufacturer or flight-test data). Valid range 2.0 .. 10.0 m. Source: assumed. Status: assumed.
 */
#define HELI_L_HS 5.5

/**
 * Downwash gradient at the horizontal stabiliser in forward flight (d epsilon / d alpha).
 *
 * The main rotor wake and the fuselage reduce the angle of attack change seen by the stabiliser;
 * 0.3 to 0.6 is usual in forward flight. Valid range 0.0 .. 0.8. Source: assumed: usual range for a
 * stabiliser behind a main rotor (Padfield 2007, section 4.2.4). Status: assumed.
 */
#define HELI_HS_DOWNWASH 0.4

/**
 * Fuselage pitching moment per dynamic pressure, M = K q sin(2 alpha) / 2 (Munk moment, unstable),
 * m^3.
 *
 * Munk moment of a body is 2 (k2 - k1) times its volume, about 13 m^3 for the EC135 fuselage; half
 * of it is used, as the cabin and boom are not a slender body. With the full value the
 * bare-airframe pitch bandwidth at 75 kt falls to 0.9 rad/s against 1.84 measured on the EC135
 * (Kampa et al., table 4); with half it is 1.6 rad/s. Valid range 0.0 .. 40.0 m^3. Source: assumed:
 * Munk slender-body moment applied to an EC135-sized fuselage. Status: assumed.
 */
#define HELI_FUS_K_M 6.0

/**
 * Fuselage yawing moment per dynamic pressure, N = -K q sin(2 beta) / 2 (Munk moment, unstable),
 * m^3.
 *
 * The fuselage is the large destabilising part of the directional stability, which the fin and
 * Fenestron must counter (Kampa et al., ERF 1997, figure 18). Same Munk estimate as in pitch. Valid
 * range 0.0 .. 40.0 m^3. Source: assumed: Munk slender-body moment applied to an EC135-sized
 * fuselage. Status: assumed.
 */
#define HELI_FUS_K_N 12.0

/**
 * Vertical fin area, m^2.
 *
 * Fin of about 0.9 m^2 plus the two stabiliser endplates of 0.18 m^2 each. Valid range 0.3 .. 4.0
 * m^2. Source: datasheet: K. Kampa, B. Enenkl, G. Polz, G. Roth, Aeromechanic Aspects in the Design
 * of the EC135, 23rd European Rotorcraft Forum (1997), pages 38.9 and 38.10.
 */
#define HELI_S_VF 1.26

/**
 * Sideslip of zero side force of the fin (camber and incidence): it carries anti-torque in forward
 * flight, deg.
 *
 * The EC135 fin is optimised for yaw stability and for safe flight without tail thrust (Zwicker,
 * ERF 1993, figure 13). 8 deg lets the fin carry the torque of cruise with a few degrees of
 * sideslip, so the Fenestron is offloaded at speed and a tail rotor failure in cruise can be flown
 * to a run-on landing. Valid range 0.0 .. 15.0 deg. Source: assumed: design aim of Zwicker,
 * Configuration and Program Status of the EC135, 19th European Rotorcraft Forum (1993), paper D1,
 * figure 13. Status: assumed.
 */
#define HELI_VF_CAMBER_DEG 8.0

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
 * Maximum continuous power rating of one engine, W.
 *
 * Arrius 2B2 maximum continuous rating 432 kW. The torque scale is HELI_P_TQ100; this rating scales
 * the blade lead-lag animation of the image generator. Valid range 200000.0 .. 1000000.0 W. Source:
 * datasheet: EASA TCDS E.029 Arrius 2 series, Issue 09 (15 March 2019), page 7, III.6 (ratings).
 */
#define HELI_P_MCP 432000.0

/**
 * Shaft power of one engine at 100 % torque and 100 % NR (the torque scale), W.
 *
 * 665 N m at the engine output shaft at 100 % N2 (5898 rpm) is 410.7 kW. It reproduces the
 * transmission limits of the EC135 technical data: AEO take-off 2 x 320 kW = 2 x 78 %, AEO maximum
 * continuous 2 x 283 kW = 2 x 69 %, OEI 526 kW (30 s) = 128 %, 513 kW (2 min) = 125 %, 368 kW
 * (continuous) = 89.5 %. Valid range 200000.0 .. 1000000.0 W. Source: datasheet: Doleschel and
 * Emmerling, The EC135 Drive Train, ERF 2007 (ECD-0159-07-PUB), table 1 page 2 (100 % torque 665 N
 * m) and figure 2 page 3 (5898 rpm); Eurocopter EC135 Technical Data 135.08.101.01 E (2006) page 9
 * (transmission limits).
 */
#define HELI_P_TQ100 410700.0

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
 * Slope of the power over (N1 - idle) / span above the take-off point, in units of the take-off
 * power.
 *
 * Arrius 2B2: take-off 480 kW at 100 % N1, OEI 30 s 557 kW at 105 % N1, so 15.4 kW per % of N1
 * (1.22 x 480 kW over the 38 % span); OEI 2 min 544 kW at 103.5 % follows within 2 %. The power law
 * below would give 600 kW at 105 %. Valid range 0.5 .. 2.0. Source: datasheet: EASA TCDS E.029
 * Arrius 2 series, Issue 09, page 7 III.6 (ratings), and UK.TC.R.00064 III.5.3.1 (N1 limits of the
 * ratings).
 */
#define HELI_ENG_P_HI_SLOPE 1.22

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
 * Corrected N1 above which the TOT rises steeply toward the rating limits, %.
 *
 * Fitted with HELI_TOT_HI_K so that the steady TOT is 897 deg C at 100 % N1 (take-off) and 1024 deg
 * C at 105 % N1 (OEI 30 s); it then gives 876 at 99 % (data 879), 927 at 101.3 % (942) and 982 at
 * 103.5 % (994). Below this N1 (starts, idle, cruise) the TOT is unchanged. Valid range 70.0 ..
 * 100.0 %. Source: analysis: fit to UK.TC.R.00064 III.5.3.1 (N1 and TOT limits of each rating) and
 * EASA E.029 IV.2.1.
 */
#define HELI_TOT_HI_N1 88.1

/**
 * Quadratic TOT rise above HELI_TOT_HI_N1, deg C/%^2.
 *
 * See HELI_TOT_HI_N1. Valid range 0.0 .. 5.0 deg C/%^2. Source: analysis: fit to UK.TC.R.00064
 * III.5.3.1.
 */
#define HELI_TOT_HI_K 0.713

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
AZOS_STATIC_ASSERT(((HELI_VRS_ITER) >= 5) && ((HELI_VRS_ITER) <= 100), prm_HELI_VRS_ITER);
AZOS_STATIC_ASSERT(((HELI_QS_ITER) >= 10) && ((HELI_QS_ITER) <= 1000), prm_HELI_QS_ITER);
AZOS_STATIC_ASSERT(((HELI_TRIM_ITER) >= 5) && ((HELI_TRIM_ITER) <= 200), prm_HELI_TRIM_ITER);
AZOS_STATIC_ASSERT((HELI_RNG_SEED) >= 1u, prm_HELI_RNG_SEED);

#endif /* HELI_PARAMS_H */
