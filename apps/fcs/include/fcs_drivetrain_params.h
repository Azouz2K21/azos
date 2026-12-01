/**
 * @file fcs_drivetrain_params.h
 * @brief Limits, persistence times and constants of the drive-train, engine-oil and fuel
 *        monitoring (fcs_drivetrain.c) and of the N2 overspeed protection (fcs_engine.c).
 *
 * Every number used by that code is here, with its unit and where it comes from. "Class
 * figure": of the order published for a 2.7 t light twin with two 500 kW turboshafts (H135 /
 * EC135 class flight manuals and engine data, rounded). "Design choice": chosen for this flight
 * software, with the reason given. Persistence times are in milliseconds and are converted to
 * frames of the process that applies them.
 */
#ifndef FCS_DRIVETRAIN_PARAMS_H
#define FCS_DRIVETRAIN_PARAMS_H

/* ---- Engine ---------------------------------------------------------------------------- */

/** N1 at or above which a running engine's oil pressure is monitored, %. Design choice: just
    below flight idle (65 %), so that start and run-down do not alert. */
#define FCS_DRV_N1_MON 60.0f
/** Lowest engine oil pressure while running, bar. Class figure (minimum oil pressure of the
    order of 1 to 1.5 bar; the engine gives 2.9 bar at flight idle). */
#define FCS_DRV_ENG_OIL_P_MIN 1.2f
/** Persistence of the engine oil pressure monitor, ms. Class figure (a few seconds, so that a
    pressure dip in manoeuvres does not alert). */
#define FCS_DRV_ENG_OIL_P_MS 2000u
/** Highest engine oil temperature, deg C. Class figure (oil temperature limit 115 deg C). */
#define FCS_DRV_ENG_OIL_T_MAX 115.0f
/** Persistence of the oil, gearbox and fuel pressure and temperature monitors, ms. Design
    choice. */
#define FCS_DRV_TEMP_MS 2000u
/** Persistence of the chip detector monitors, ms. Design choice: filters a momentary contact
    of fine particles (fuzz). */
#define FCS_DRV_CHIP_MS 1000u
/** N2 above which the overspeed alert is given, %. Class figure (transient N2 limit of the
    order of 110 %). */
#define FCS_DRV_N2_HIGH 110.0f
/** Persistence of the N2 alert, ms. Design choice. */
#define FCS_DRV_N2_HIGH_MS 200u
/** N2 at which the overspeed protection shuts the engine down, %. Class figure (overspeed
    protection of free-turbine engines set near 120 %). */
#define FCS_DRV_N2_TRIP 118.0f
/** Persistence of the overspeed trip, ms (two 160 Hz frames). Design choice: an unloaded power
    turbine accelerates by several hundred percent per second. */
#define FCS_DRV_N2_TRIP_MS 10u
/** N2 above which the N2 topping loop reduces the fuel, %. Design choice: above the 104 %
    rotor speed reached in normal governing, below the trip. */
#define FCS_DRV_N2_TOP 108.0f
/** Gain of the N2 topping loop, fuel demand per % of N2 above FCS_DRV_N2_TOP. Design choice
    (twice the 0.004 per % gain of the N1 topping loop of fcs_engine.c). */
#define FCS_DRV_K_N2_TOP 0.008f
/** N2 above the rotor speed that shows a slipping freewheel while running, %. Design choice:
    well above the sensor tolerances (0.1 %). */
#define FCS_DRV_FREEWHEEL_SPLIT 5.0f
/** Persistence of the freewheel monitor, ms. Design choice. */
#define FCS_DRV_FREEWHEEL_MS 500u
/** Lowest engine-inlet fuel pressure while running, bar. Class figure (boost pumps give about
    1.2 bar; suction feed by the engine pump alone gives a few tenths). */
#define FCS_DRV_FUEL_P_MIN 0.5f
/** Persistence of the fuel pressure monitor, ms. Design choice. */
#define FCS_DRV_FUEL_P_MS 1000u
/** Persistence of the filter, pump and transfer pump discretes, ms. Design choice. */
#define FCS_DRV_DISCRETE_MS 2000u
/** Main-tank fuel above which a transfer pump must deliver, kg. Design choice: the pumps are
    uncovered, and their pressure switches open, when the main tank is nearly empty. */
#define FCS_DRV_XFER_MAIN_MIN 15.0f
/** Persistence of the supply-tank low-level switches, ms. Class figure: about 10 s, so that
    slosh in manoeuvres does not alert. */
#define FCS_DRV_LOW_LEVEL_MS 10000u

/* ---- Transmission ---------------------------------------------------------------------- */

/** Rotor speed above which the gearbox oil pump is driven and its pressure monitored, %.
    Design choice. */
#define FCS_DRV_NR_DRIVEN 70.0f
/** Lowest main gearbox oil pressure, bar. Class figure (about 1.5 bar; 4 bar normal). */
#define FCS_DRV_MGB_OIL_P_MIN 1.5f
/** Highest main gearbox oil temperature, deg C. Class figure (about 110 deg C). */
#define FCS_DRV_MGB_OIL_T_MAX 110.0f
/** Highest tail gearbox oil temperature, deg C. Class figure. */
#define FCS_DRV_TGB_OIL_T_MAX 110.0f
/** Highest main rotor 1/rev vibration, in/s. Class figure (HUMS rotor track and balance
    exceedance of the order of 0.5 in/s). */
#define FCS_DRV_VIB_1R_MAX 0.5f
/** Highest main rotor blade-passage vibration, in/s. Class figure. */
#define FCS_DRV_VIB_NR_MAX 1.0f
/** Highest tail drive shaft vibration, in/s. Class figure (hanger bearing alert levels of
    the order of 0.75 in/s). */
#define FCS_DRV_VIB_TR_MAX 0.75f
/** Persistence of the vibration monitors, ms. Design choice: HUMS levels are averaged over
    several seconds. */
#define FCS_DRV_VIB_MS 5000u

/* ---- Fuel ------------------------------------------------------------------------------ */

/** Fuel on board below which FUEL LOW is given, kg. Class figure: about 10 min at a cruise burn
    of 240 kg/h, close to where the supply-tank low-level switches close. */
#define FCS_DRV_FUEL_LOW_KG 50.0f
/** Persistence of the low-fuel quantity monitor, ms. Design choice (slosh). */
#define FCS_DRV_FUEL_LOW_MS 10000u
/** Fuel that cannot be used (left in the tanks and lines), kg. Class figure. */
#define FCS_DRV_UNUSABLE_KG 3.0f
/** Time constant of the fuel quantity filter, s. Design choice: removes probe noise and slosh. */
#define FCS_DRV_QTY_TAU_S 5.0f
/** Time constant of the fuel flow (burn) filter, s. Design choice: steadies the endurance. */
#define FCS_DRV_BURN_TAU_S 10.0f
/** Burn below which no endurance is computed, kg/h. Design choice (engines stopped). */
#define FCS_DRV_BURN_MIN_KGH 20.0f
/** Largest endurance reported, min. Design choice (display field). */
#define FCS_DRV_ENDURANCE_MAX_MIN 999.0f
/** Fuel per tank above which a quantity reading is out of range, kg. Design choice: above the
    largest tank (main tank 500 kg) with margin. */
#define FCS_DRV_QTY_MAX_KG 600.0f
/** Fuel per tank below which a quantity reading is out of range, kg. Design choice: probe
    tolerance below empty. */
#define FCS_DRV_QTY_MIN_KG (-5.0f)
/** Length of one window of the leak monitor, s. Design choice. */
#define FCS_DRV_LEAK_WINDOW_S 15.0f
/** Windows in a row with an excess loss that confirm a leak, -. Design choice (45 s). */
#define FCS_DRV_LEAK_WINDOWS 3u
/** Loss in excess of the measured burn that counts as a leak, kg/h. Design choice: well above
    the flowmeter and probe tolerances (1 % of reading, about 3 kg/h). */
#define FCS_DRV_LEAK_KGH 60.0f
/** Seconds per hour (unit conversion). */
#define FCS_DRV_S_PER_H 3600.0f
/** Seconds per minute (unit conversion). */
#define FCS_DRV_S_PER_MIN 60.0f
/** Largest fuel demand: the N2 topping loop gives this when it does not limit, 0..1. Source:
    the fuel demand range of hal_engine_cmd_t. */
#define FCS_DRV_WF_MAX 1.0f
/** Persistence of a detection already confirmed elsewhere (the overspeed trip, latched at full
    rate; the leak, confirmed over several windows), ms. */
#define FCS_DRV_LATCHED_MS 0u

/* ---- Sensor ranges ---------------------------------------------------------------------- */

/** N2 reading range, %. Design choice: wider than any physical speed. */
#define FCS_DRV_N2_MIN (-5.0f)
#define FCS_DRV_N2_MAX 160.0f
/** Fuel flow reading range, kg/h. Design choice (twice the largest engine flow). */
#define FCS_DRV_FF_MIN (-5.0f)
#define FCS_DRV_FF_MAX 400.0f
/** Pressure reading range, bar. Design choice (transducers 0 to 10 bar). */
#define FCS_DRV_PRESS_MIN (-0.5f)
#define FCS_DRV_PRESS_MAX 10.0f
/** Temperature reading range, deg C. Design choice (probes -60 to 200 deg C). */
#define FCS_DRV_TEMP_MIN (-60.0f)
#define FCS_DRV_TEMP_MAX 200.0f
/** Torque reading range, %. Design choice. */
#define FCS_DRV_TQ_MIN (-10.0f)
#define FCS_DRV_TQ_MAX 200.0f
/** Vibration reading range, in/s. Design choice (accelerometer chain 0 to 10 in/s). */
#define FCS_DRV_VIB_MIN (-0.1f)
#define FCS_DRV_VIB_MAX 10.0f

#endif /* FCS_DRIVETRAIN_PARAMS_H */
