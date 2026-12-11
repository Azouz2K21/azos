/* GENERATED from params/sim_drivetrain.ini by tools/gen_params.py - do not edit. */
/**
 * @file drivetrain_params.h
 * @brief Constants of the simulator's drive-train, engine-oil and fuel-system model
 *        (sim/drivetrain.c). Not airborne software.
 *
 * Every number of the model is here, with its unit and where it comes from. The aircraft is a
 * light twin of the H135 / EC135 class (2.7 t, two turboshafts of about 500 kW). Figures marked
 * "class figure" are of the order published for aircraft and engines of that class (flight
 * manuals, engine data sheets, maintenance literature), rounded; figures marked "model choice"
 * are picked to make the model behave credibly with the flight model in sim/heli.c, and the
 * calibration they give is stated.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_drivetrain.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_DRIVETRAIN_PARAMS_H
#define SIM_DRIVETRAIN_PARAMS_H

#include "phys_params.h"
#include "heli_params.h"
#include "azos/azos_types.h"

/* ---- Physical constants ---------------------------------------------------------------------- */

/**
 * ISA sea-level temperature (PHYS_T0_K), K.
 *
 * ISO 2533 (ICAO standard atmosphere). Valid range PHYS_T0_K .. PHYS_T0_K K. Source: standard: ICAO
 * standard atmosphere. Status: imported.
 */
#define DT_ISA_T0_K PHYS_T0_K

/**
 * Celsius to kelvin offset (PHYS_C_TO_K), K.
 *
 * SI definition. Valid range PHYS_C_TO_K .. PHYS_C_TO_K K. Source: definition. Status: imported.
 */
#define DT_C_TO_K PHYS_C_TO_K

/* ---- Aircraft mass --------------------------------------------------------------------------- */

/**
 * Mass with the default fuel load, kg.
 *
 * the reference mass of the flight model (HELI_MASS), at which it is trimmed. Valid range HELI_MASS
 * .. HELI_MASS kg. Source: analysis: equal to HELI_MASS by construction. Status: imported.
 */
#define DT_MASS_REF_KG HELI_MASS

/**
 * Default fuel load (full tanks), kg.
 *
 * Full tanks: 560 kg, the usable fuel of the TCDS (DT_MAIN_CAP_KG). Source: definition: sum of the
 * tank capacities.
 */
#define DT_FUEL_DEFAULT_KG (DT_MAIN_CAP_KG + 2.0 * DT_SUPPLY_CAP_KG)

/**
 * Zero-fuel mass (crew, payload and empty aircraft), kg.
 *
 * A start with full tanks keeps the reference mass of the flight model (HELI_MASS, assumed).
 * Source: analysis: DT_MASS_REF_KG less DT_FUEL_DEFAULT_KG, by construction.
 */
#define DT_ZFM_KG (DT_MASS_REF_KG - DT_FUEL_DEFAULT_KG)

/* ---- Fuel tanks and pumps -------------------------------------------------------------------- */

/**
 * Main tank capacity, kg.
 *
 * The usable fuel less the two supply tanks (2 x DT_SUPPLY_CAP_KG). Source: analysis: 700.5 l
 * usable fuel (UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009),
 * section 15 EC135 T2+, III.7.1, tank from s/n 0250) at 0.80 kg/l (Jet A-1, ASTM D1655: 0.775 to
 * 0.840 kg/l at 15 deg C) is 560 kg.
 */
#define DT_MAIN_CAP_KG 500.0

/**
 * Capacity of each supply tank (one per engine), kg.
 *
 * Class figure. Source: design. Status: imported.
 */
#define DT_SUPPLY_CAP_KG 30.0

/**
 * Fuel in a supply tank below which its low-level switch closes, kg.
 *
 * Model choice: with the main tank empty, both switches close with about 40 kg left, 10 min at
 * cruise burn. Source: design: Model choice: with the main tank empty, both switches close with.
 * Status: imported.
 */
#define DT_LOW_LEVEL_KG 20.0

/**
 * Fuel in the main tank below which the transfer pumps are uncovered (no delivery), kg.
 *
 * Model choice (sump volume). Source: design. Status: imported.
 */
#define DT_MAIN_UNUSABLE_KG 1.0

/**
 * Delivery of one transfer pump (main tank to its supply tank), kg/h.
 *
 * Class figure: well above the largest engine demand, so that the supply tanks stay full while main
 * has fuel. Source: design: Class figure: well above the largest engine demand, so that the.
 * Status: imported.
 */
#define DT_XFER_CAP_KGH 300.0

/**
 * Default leak rate of the main tank for "fault fuel main leak", kg/h.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_LEAK_DEFAULT_KGH 150.0

/**
 * Largest leak rate accepted by the command, kg/h.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_LEAK_MAX_KGH 2000.0

/* ---- Fuel feed to the engines ---------------------------------------------------------------- */

/**
 * Fuel mass flow at full fuel demand (wf = 1), kg/h.
 *
 * Model choice: wf is the metering-valve flow as a fraction of maximum; 200 kg/h gives 244 kg/h in
 * total at the 40 m/s trimmed cruise of sim/heli.c (wf 0.61 per engine), 276 kg/h in the hover and
 * about 90 kg/h per engine at ground idle, the order of a 500 kW class turboshaft (SFC about 0.35
 * kg/kWh at high power). Source: design: Model choice: wf is the metering-valve flow as a fraction
 * of maximum. Status: imported.
 */
#define DT_FF_MAX_KGH 200.0

/**
 * Engine-inlet fuel pressure with the boost pump running and a clean filter, bar gauge.
 *
 * Class figure (about 1.2 bar, 17 psi). Source: design. Status: imported.
 */
#define DT_BOOST_PRESS_BAR 1.2

/**
 * Engine-inlet fuel pressure with the boost pump failed (engine-driven pump suction feed), bar
 * gauge.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_SUCTION_PRESS_BAR 0.25

/**
 * Static pressure ratio below which suction feed cannot keep the engine fed (vapour).
 *
 * Source: ISA pressure ratio at 3000 m (0.692); class figure for the suction-feed ceiling. Source:
 * standard: Source: ISA pressure ratio at 3000 m. Status: imported.
 */
#define DT_SUCTION_DELTA_MIN 0.692

/**
 * Pressure drop across a clean fuel filter, bar.
 *
 * Class figure. Source: design. Status: imported.
 */
#define DT_FILTER_DP_CLEAN 0.05

/**
 * Filter differential pressure at which the bypass valve opens, bar.
 *
 * Class figure. Source: design. Status: imported.
 */
#define DT_FILTER_DP_BYPASS 0.45

/**
 * Filter differential pressure that closes the impending-bypass switch, bar.
 *
 * Class figure (switch set below the bypass valve, about 80 % of it). Source: design. Status:
 * imported.
 */
#define DT_FILTER_DP_IMPENDING 0.35

/**
 * Time for a clogging filter to go from clean to bypass, s.
 *
 * Model choice (grossly contaminated fuel): the impending-bypass switch closes after 30 s, the
 * bypass opens after 40 s. Source: design. Status: imported.
 */
#define DT_FILTER_CLOG_S 40.0

/**
 * Engine-inlet fuel pressure time constant, s.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_FUEL_PRESS_TAU_S 0.3

/**
 * Time an engine keeps running on the fuel left in its feed line after the feed stops, s.
 *
 * Model choice (a few seconds of line volume at cruise flow). Source: design. Status: imported.
 */
#define DT_STARVE_DELAY_S 3.0

/* ---- Power turbine (N2) and freewheel -------------------------------------------------------- */

/**
 * Largest rotor (or N1) speed ratio used in the pump-pressure and temperature laws.
 *
 * Model choice (the flight model crashes above 125 %). Source: design. Status: imported.
 */
#define DT_NR_MAX_FRAC 1.2

/**
 * Rotor speed at 100 %, rad/s.
 *
 * the nominal rotor speed of the flight model (HELI_OMEGA0); N2 is referred to the rotor. Valid
 * range HELI_OMEGA0 .. HELI_OMEGA0 rad/s. Source: analysis: equal to HELI_OMEGA0 by construction.
 * Status: imported.
 */
#define DT_OMEGA0 HELI_OMEGA0

/**
 * Power-turbine inertia referred to rotor speed, kg m^2.
 *
 * Model choice: about 0.1 kg m^2 at 6000 rpm output, referred through the reduction ratio; gives a
 * free-turbine run-down from 100 % to 50 % in about 7 s and an unloaded runaway of several hundred
 * %/s. Source: design: Model choice: about 0.1 kg m^2 at 6000 rpm output, referred. Status:
 * imported.
 */
#define DT_PT_INERTIA 25.0

/**
 * Power absorbed by an unloaded power turbine at 100 % (windage and bearings), W.
 *
 * Model choice: slightly above flight-idle power (5 kW at N1 65 %), so that the freewheel overruns
 * and the needles split when the rotor is driven by the air with the engines at flight idle.
 * Source: design: Model choice: slightly above flight-idle power. Status: imported.
 */
#define DT_PT_DRAG_W 6000.0

/**
 * Highest power-turbine speed the model reaches, %.
 *
 * Model choice (no burst modelled). Source: design. Status: imported.
 */
#define DT_N2_MAX 160.0

/* ---- Engine oil system ----------------------------------------------------------------------- */

/**
 * Engine oil pressure per unit N1 (pressure at N1 100 %), bar.
 *
 * Source: the original engine model in sim/heli.c (4.5 bar x N1 / 100). Source: definition. Status:
 * imported.
 */
#define DT_OIL_PRESS_PER_N1 4.5

/**
 * Oil tank contents when full, l.
 *
 * Class figure (about 6 to 7 l). Source: design. Status: imported.
 */
#define DT_OIL_QTY_FULL_L 6.0

/**
 * Oil contents below which the pump starts to draw air and pressure falls, l.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_OIL_QTY_LOW_L 3.0

/**
 * Oil contents at which the pump delivers no pressure, l.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_OIL_QTY_EMPTY_L 1.5

/**
 * Default oil leak rate for "fault oil 1|2 leak", l/min.
 *
 * Model choice: pressure starts to fall about 1.5 min after the leak starts, and is lost after
 * about 2.3 min. Source: design: Model choice: pressure starts to fall about 1.5 min after the
 * leak. Status: imported.
 */
#define DT_OIL_LEAK_LPM 2.0

/**
 * N1 above which the engine is turning fast enough for the leak to be pressure driven, %.
 *
 * H135-class drive train and fuel system value; not in the public data sheets. Source: assumed.
 * Status: assumed.
 */
#define DT_OIL_LEAK_N1 10.0

/**
 * Oil temperature above which the pressure falls (viscosity), deg C.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_OIL_T_VISC 100.0

/**
 * Fall of oil pressure per deg C above DT_OIL_T_VISC, fraction per deg C.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_OIL_P_TEMP_COEF 0.01

/**
 * Lowest pressure fraction from the viscosity effect.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_OIL_P_TEMP_MIN 0.5

/**
 * Oil pressure time constant, s.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_OIL_PRESS_TAU_S 0.5

/**
 * Oil temperature rise above outside air at idle, deg C.
 *
 * Class figure (about 50 deg C at idle on a standard day). Source: standard: about 50 deg C at idle
 * on a standard day. Status: imported.
 */
#define DT_OIL_T_RISE_IDLE 35.0

/**
 * Further oil temperature rise at DT_OIL_P_REF_W of engine power, deg C.
 *
 * Model choice: about 60 deg C in cruise and 66 deg C in the hover on a standard day; at 50 deg C
 * outside and maximum continuous power (450 kW) 112 deg C, still below the 115 deg C limit of the
 * flight software, as the oil cooler is sized for the hottest day. Source: standard: Model choice:
 * about 60 deg C in cruise and 66 deg C in the hover. Status: imported.
 */
#define DT_OIL_T_RISE_POWER 15.0

/**
 * Engine power for DT_OIL_T_RISE_POWER, W.
 *
 * Model choice (half the take-off power). Source: design. Status: imported.
 */
#define DT_OIL_P_REF_W 250000.0

/**
 * N1 at which the idle temperature rise is fully reached, %.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_OIL_T_IDLE_N1 60.0

/**
 * Extra oil temperature rise with the oil cooler failed ("fault oil 1|2 hot"), deg C.
 *
 * Model choice: crosses 115 deg C about 3 min after the failure in cruise. Source: design: Model
 * choice: crosses 115 deg C about 3 min after the failure in. Status: imported.
 */
#define DT_OIL_T_COOLER_FAIL 70.0

/**
 * Extra oil temperature rise from a distressed bearing at full distress, deg C.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_OIL_T_DISTRESS 25.0

/**
 * Extra oil temperature rise when the oil has run out (no flow, friction heat), deg C.
 *
 * H135-class drive train and fuel system value; not in the public data sheets. Source: assumed.
 * Status: assumed.
 */
#define DT_OIL_T_DRY 60.0

/**
 * Oil temperature time constant with the engine running, s.
 *
 * Model choice (warm-up of a few minutes). Source: design. Status: imported.
 */
#define DT_OIL_T_TAU_S 120.0

/**
 * Oil temperature time constant with the engine stopped (cooling), s.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_OIL_T_TAU_COOL_S 900.0

/**
 * Oil pressure below which the bearings run dry, bar.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_OIL_P_DRY_BAR 0.3

/**
 * Time a running engine survives without oil pressure before its bearings seize, s.
 *
 * Class figure: engines are typically shown to run 30 s or more after loss of oil; 60 s used.
 * Source: design: Class figure: engines are typically shown to run 30 s or more. Status: imported.
 */
#define DT_OIL_DRY_RUN_S 60.0

/**
 * N1 above which a dry engine is loaded enough to wear its bearings, %.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_OIL_DRY_N1 50.0

/**
 * Time from a bridged engine chip detector to bearing failure if the engine is kept running, s.
 *
 * Model choice (15 min). Source: design. Status: imported.
 */
#define DT_ENG_CHIP_FAIL_S 900.0

/* ---- Transmission ---------------------------------------------------------------------------- */

/**
 * Main gearbox oil pressure at 100 % rotor speed, bar gauge.
 *
 * Class figure (about 4 bar). Source: design. Status: imported.
 */
#define DT_MGB_PRESS_BAR 4.0

/**
 * Pressure fraction left after "fault oil mgb loss" (pump or leak).
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_MGB_PRESS_LOSS 0.05

/**
 * Main gearbox oil pressure time constant, s.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_MGB_PRESS_TAU_S 1.0

/**
 * Main gearbox oil temperature rise above outside air at 100 % rotor speed, no load, deg C.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_MGB_T_RISE_IDLE 38.0

/**
 * Further rise at DT_MGB_P_REF_W of transmitted power, deg C.
 *
 * Model choice: about 60 deg C in cruise and 64 deg C in the hover on a standard day; 106 deg C at
 * 50 deg C outside and the twin-engine maximum continuous power (900 kW), below the 110 deg C
 * limit. Source: standard: Model choice: about 60 deg C in cruise and 64 deg C in the hover.
 * Status: imported.
 */
#define DT_MGB_T_RISE_POWER 10.0

/**
 * Transmitted power for the temperature rises, W.
 *
 * twin-engine take-off power class. Source: assumed. Status: assumed.
 */
#define DT_MGB_P_REF_W 500000.0

/**
 * Main gearbox oil temperature time constant with oil pressure, s.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_MGB_T_TAU_S 600.0

/**
 * Equilibrium temperature rise without oil pressure at DT_MGB_P_REF_W, added to the no-load rise,
 * deg C.
 *
 * Model choice: in cruise (about 340 kW) the oil passes 110 deg C about 6 min after the loss of
 * pressure and DT_MGB_T_SEIZE about 14 min after it; in the hover (535 kW) after about 3 min and 7
 * min. Lowering the power (descent, landing) slows the rise. Source: design: Model choice: in
 * cruise. Status: imported.
 */
#define DT_MGB_T_DRY_RISE 300.0

/**
 * Main gearbox temperature time constant without oil pressure, s.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_MGB_T_DRY_TAU_S 1200.0

/**
 * Main gearbox oil temperature at which the gearbox fails and the drive is lost, deg C.
 *
 * Model choice. CS 29.927(c) asks for 30 min of run-dry capability on large rotorcraft; a CS-27
 * light twin is not required to show one. Source: standard: CS 29.927. Status: imported.
 */
#define DT_MGB_T_SEIZE 160.0

/**
 * Extra main gearbox temperature rise at full bearing distress, deg C.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_MGB_T_DISTRESS 20.0

/**
 * Time from a bridged main gearbox chip detector to the loss of its oil pump, s.
 *
 * Model choice (30 min). Source: design. Status: imported.
 */
#define DT_MGB_CHIP_FAIL_S 1800.0

/**
 * Tail gearbox oil temperature rise above outside air at 100 % rotor speed, deg C.
 *
 * H135-class drive train and fuel system value; not in the public data sheets. Source: assumed.
 * Status: assumed.
 */
#define DT_TGB_T_RISE_IDLE 20.0

/**
 * Further rise at DT_MGB_P_REF_W of main rotor power, deg C.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_TGB_T_RISE_POWER 15.0

/**
 * Tail gearbox temperature time constant, s.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_TGB_T_TAU_S 300.0

/**
 * Extra tail gearbox temperature rise at full bearing distress, deg C.
 *
 * Model choice: passes the 110 deg C limit of the flight software about 15 to 18 min after the chip
 * detector closes in cruise. Source: design: Model choice: passes the 110 deg C limit of the flight
 * software. Status: imported.
 */
#define DT_TGB_T_DISTRESS 90.0

/**
 * Time from a bridged tail gearbox chip detector to the loss of the tail rotor drive, s.
 *
 * Model choice (20 min). Source: design. Status: imported.
 */
#define DT_TGB_CHIP_FAIL_S 1200.0

/**
 * Shaft power of one engine at 100 % torque, the torque scale (HELI_P_TQ100), W.
 *
 * the engine model of sim/heli.c scales its torque with the same power. Valid range HELI_P_TQ100 ..
 * HELI_P_TQ100 W. Source: analysis: equal to HELI_P_TQ100 by construction. Status: imported.
 */
#define DT_P_MCP_W HELI_P_TQ100

/* ---- Vibration (HUMS-style, cabin vertical and tail shaft, in/s) ----------------------------- */

/**
 * Main rotor 1/rev vibration of a well-tracked rotor, in/s.
 *
 * Class figure (rotor track and balance target below about 0.2 in/s). Source: design. Status:
 * imported.
 */
#define DT_VIB_1R_BASE 0.08

/**
 * 1/rev growth at DT_VIB_V_REF of airspeed, in/s.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_VIB_1R_SPEED 0.05

/**
 * 1/rev added by a damaged or out-of-track blade ("fault vib mr on"), in/s.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_VIB_1R_FAULT 0.6

/**
 * Blade-passage (4/rev) vibration in the hover, in/s.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_VIB_NR_BASE 0.15

/**
 * 4/rev peak added in transition (blade-vortex interaction), in/s.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_VIB_NR_TRANS 0.2

/**
 * Airspeed of the transition peak, m/s.
 *
 * Class figure (15 to 25 kt). Source: design. Status: imported.
 */
#define DT_VIB_V_TRANS 10.0

/**
 * Width of the transition peak, m/s.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_VIB_TRANS_WIDTH 5.0

/**
 * 4/rev growth at DT_VIB_V_REF of airspeed, in/s.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_VIB_NR_SPEED 0.35

/**
 * Reference airspeed of the vibration growth, m/s.
 *
 * about VNE of the class. Source: analysis: about VNE of the class. Status: imported.
 */
#define DT_VIB_V_REF 70.0

/**
 * Tail drive shaft vibration with healthy hanger bearings, in/s.
 *
 * Class figure. Source: design. Status: imported.
 */
#define DT_VIB_TR_BASE 0.1

/**
 * Growth of tail shaft vibration with a failing hanger bearing ("fault vib tr on"), in/s per s.
 *
 * Model choice: passes 0.75 in/s after about 110 s. Source: design: Model choice: passes 0.75 in/s
 * after about 110 s. Status: imported.
 */
#define DT_VIB_TR_GROWTH 0.006

/**
 * Tail shaft vibration at which the shaft fails and the tail rotor drive is lost, in/s.
 *
 * Model choice: about 6.7 min after the bearing starts to fail. Source: design: Model choice: about
 * 6.7 min after the bearing starts to fail. Status: imported.
 */
#define DT_VIB_TR_FAIL 2.5

/**
 * Tail shaft vibration added at full tail gearbox distress, in/s.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_VIB_TR_DISTRESS 0.5

/* ---- Sensors --------------------------------------------------------------------------------- */

/**
 * N2 sensor noise (1 sigma), %.
 *
 * Model choice (magnetic pick-up, frequency counted). Source: design. Status: imported.
 */
#define DT_SN_N2 0.05

/**
 * Fuel flowmeter noise (1 sigma), kg/h.
 *
 * Class figure. Source: design. Status: imported.
 */
#define DT_SN_FF 0.5

/**
 * Fuel flowmeter calibration error per lane (1 sigma), fraction of reading.
 *
 * Class figure (1 %). Source: design. Status: imported.
 */
#define DT_SB_FF 0.01

/**
 * Fuel pressure transducer noise (1 sigma), bar.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_SN_PRESS 0.01

/**
 * Temperature probe noise (1 sigma), deg C.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_SN_TEMP 0.3

/**
 * Gearbox oil pressure transducer noise (1 sigma), bar.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_SN_MGB_PRESS 0.02

/**
 * Torque noise (1 sigma), %.
 *
 * Source: engine torque noise in sim/world.c (0.2 %). Source: analysis: 1 sigma. Status: imported.
 */
#define DT_SN_TQ 0.2

/**
 * Vibration amplitude noise (1 sigma), in/s.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_SN_VIB 0.01

/**
 * Fuel quantity probe noise (1 sigma), kg.
 *
 * Model choice. Source: design. Status: imported.
 */
#define DT_SN_QTY 0.3

/**
 * Fuel quantity probe calibration error per lane (1 sigma), fraction of reading.
 *
 * Class figure (about 1 % of reading). Source: design. Status: imported.
 */
#define DT_SB_QTY 0.01

/**
 * Random-number seed of the model's own sensor noise.
 *
 * Any non-zero value. Source: analysis: Random-number seed of the model's own sensor noise, -.
 * Status: imported.
 */
#define DT_RNG_SEED 0x5EED1234u

/* ---- Rotor brake ----------------------------------------------------------------------------- */

/**
 * Rotor brake torque on the main rotor shaft, lever fully applied, cold disc, N m.
 *
 * Sized with HELI_I_ROTOR so that the rotor stops in 20 to 40 s once the brake is applied at 50 %
 * NR, the run-down the maintenance manual of an Airbus rotor brake gives (AAIB bulletin AAIB-28975,
 * EC175 B G-MCSH, 2025); the H135 brake torque itself is not published. 900 N m with the assumed
 * 2000 kg m^2; 350 N m (23 s from 45 % NR) with the 1150 kg m^2 of the AAIB data. Valid range 0.0
 * .. 20000.0 N m. Source: assumed: AAIB-28975 run-down time, torque from analysis. Status: assumed.
 */
#define DT_RBRK_Q_MAX_NM 350.0

/**
 * Time constant of the brake pads following the lever (cable and spring box), s.
 *
 * The lever on the cabin roof works a caliper at the main gearbox through a flexible cable and a
 * spring box (AAIB-28975); the time is not published. Valid range 0.05 .. 5.0 s. Source: assumed.
 * Status: assumed.
 */
#define DT_RBRK_APPLY_TAU_S 0.5

/**
 * Heat capacity of the brake disc and pads, J/K.
 *
 * A steel disc of about 1.2 kg (assumed) times 460 J/(kg K), the specific heat of steel; scaled
 * with DT_RBRK_Q_MAX_NM (3 kg for 900 N m) so that a disc held at 100 % NR overheats as fast. Valid
 * range 100.0 .. 100000.0 J/K. Source: assumed. Status: assumed.
 */
#define DT_RBRK_DISC_J_PER_K 540.0

/**
 * Time constant of the brake disc cooling to the outside air, s.
 *
 * Valid range 10.0 .. 10000.0 s. Source: assumed. Status: assumed.
 */
#define DT_RBRK_COOL_TAU_S 600.0

/**
 * Disc temperature above which the brake starts to fade, deg C.
 *
 * Order of the fade onset of organic and sintered pads; not published for this brake. Valid range
 * 0.0 .. 2000.0 deg C. Source: assumed. Status: assumed.
 */
#define DT_RBRK_T_FADE 400.0

/**
 * Disc temperature at which the fade reaches DT_RBRK_FADE_MIN, deg C.
 *
 * Valid range 0.0 .. 2000.0 deg C. Source: assumed. Status: assumed.
 */
#define DT_RBRK_T_FADE_END 700.0

/**
 * Fraction of the brake torque left when fully faded.
 *
 * Valid range 0.0 .. 1.0. Source: assumed. Status: assumed.
 */
#define DT_RBRK_FADE_MIN 0.3

/**
 * Disc temperature at which the disc and pads are damaged (latched until repaired), deg C.
 *
 * Model choice: braking from 50 % NR stays well below it, braking from 100 % NR or against the
 * engines reaches it, as maintenance must assess a brake applied above 50 % NR (AAIB-28975) and a
 * start with the brake on damaged a brake (AAIB bulletin 3/2019, AW109SP G-FRRN). Valid range 0.0
 * .. 2000.0 deg C. Source: assumed: AAIB-28975, AAIB 3/2019. Status: assumed.
 */
#define DT_RBRK_T_DAMAGE 350.0

/**
 * Fraction of the brake torque left once the disc and pads are damaged (glazed).
 *
 * The worn brake of G-MCSH slowed the rotor at 0.6 to 1.4 %/s against 1.25 %/s for a sound one
 * (AAIB-28975). Valid range 0.0 .. 1.0. Source: assumed: AAIB-28975. Status: assumed.
 */
#define DT_RBRK_DAMAGED_FRAC 0.6

/**
 * Disc temperature at which the pads are destroyed: the brake gives no torque, deg C.
 *
 * Valid range 0.0 .. 2000.0 deg C. Source: assumed. Status: assumed.
 */
#define DT_RBRK_T_FAIL 650.0

/**
 * Highest rotor speed at which the brake may be applied in normal use (event when above), %.
 *
 * Airbus rotor brake: apply only with the engines shut down and the rotor below 50 % NR
 * (AAIB-28975, EC175 flight manual); EC135: apply only with both engines shut down (Airbus
 * Helicopters SIN 2868-S-00, EC135/635 ground rescue booklet). Valid range 0.0 .. 100.0 %. Source:
 * datasheet: AAIB-28975 (EC175 flight manual); Airbus Helicopters SIN 2868-S-00 (EC135). Status:
 * imported.
 */
#define DT_RBRK_NR_LIMIT 50.0

/**
 * Pad application above which the brake counts as applied (events, signals).
 *
 * Valid range 0.0 .. 1.0. Source: design: model choice. Status: imported.
 */
#define DT_RBRK_APPLIED 0.05

/* ---- Model thresholds, sizes and sensor calibration ------------------------------------------ */

/**
 * Rotor speed above which the gearboxes turn under load (chip distress grows), %.
 *
 * Valid range 10.0 .. 100.0 %. Source: design: model choice. Status: imported.
 */
#define DT_NR_TURNING 50.0

/**
 * Rotor speed below which the gearboxes are stopped (they cool to the outside air; an engine that
 * is not lit counts as engaged), %.
 *
 * Valid range 0.0 .. 50.0 %. Source: design: model choice. Status: imported.
 */
#define DT_NR_STOPPED 10.0

/**
 * Lowest power-turbine speed used in its acceleration, fraction of DT_OMEGA0 (no division by a
 * stopped turbine).
 *
 * Valid range 0.01 .. 0.5. Source: design: numerical guard. Status: imported.
 */
#define DT_PT_OMEGA_MIN_FRAC 0.05

/**
 * Supply tanks, one per engine (HAL_TANK_SUPPLY1, HAL_TANK_SUPPLY2); fuel loaded goes to them first
 * in equal shares, count.
 *
 * Valid range 2 .. 2 count. Source: icd: fuel system of hal.h (HAL_TANK_*). Status: imported.
 */
#define DT_SUPPLY_TANKS 2

/**
 * Longest text of an injected failure (drivetrain_injected), with its terminating zero, bytes.
 *
 * Valid range 16 .. 256 bytes. Source: design. Status: imported.
 */
#define DT_INJ_TEXT 40

/**
 * Most injected failures listed at once, count.
 *
 * Valid range 8 .. 256 count. Source: design. Status: imported.
 */
#define DT_INJ_MAX 32

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((DT_SUPPLY_TANKS) >= 2) && ((DT_SUPPLY_TANKS) <= 2), prm_DT_SUPPLY_TANKS);
AZOS_STATIC_ASSERT(((DT_INJ_TEXT) >= 16) && ((DT_INJ_TEXT) <= 256), prm_DT_INJ_TEXT);
AZOS_STATIC_ASSERT(((DT_INJ_MAX) >= 8) && ((DT_INJ_MAX) <= 256), prm_DT_INJ_MAX);

#endif /* SIM_DRIVETRAIN_PARAMS_H */
