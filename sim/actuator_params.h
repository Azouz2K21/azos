/**
 * @file actuator_params.h
 * @brief Parameters of the actuator and Motor Control Electronics (MCE) models (verification
 *        environment, sim/actuator.c and sim/mce.c).
 *
 * Every constant of the actuator models is here, with its unit and where the value comes from.
 * "Sized" means chosen in this model to meet the stated performance; "typical" means a
 * representative value for the class of equipment (light-helicopter fly-by-wire actuators, direct
 * drive valves, 28 V brushless EMAs), not data of a specific product. Architecture and the
 * reasoning behind the numbers: docs/design/actuators-mce.md.
 */
#ifndef ACTUATOR_PARAMS_H
#define ACTUATOR_PARAMS_H

/* ---- Integration and constants -------------------------------------------------------------- */

/** Substeps of the electrical, spool and motor dynamics per 625 us world step (12.8 kHz, so the
    800 Hz current loop has 16 samples per period). Sized; cost measured in the design note. */
#define ACT_SUBSTEPS 8
/** pi. */
#define ACT_PI 3.14159265358979323846
/** Smallest divisor used to avoid a division by zero. Numerical. */
#define ACT_EPS 1.0e-9
/** Uniform samples summed for a fast approximately normal random number. Numerical. */
#define ACT_GAUSS_N 4
/** Scale of that sum (sqrt(12 / ACT_GAUSS_N)) for unit variance. Numerical. */
#define ACT_GAUSS_SCALE 1.7320508075688772
/** Mean of that sum (ACT_GAUSS_N / 2). Numerical. */
#define ACT_GAUSS_MEAN 2.0
/** Fraction to percent. Definition. */
#define ACT_PERCENT 100.0
/** Scale of a uniform random number on [-1, 1) to unit variance (sqrt(3)). Numerical. */
#define ACT_UNI_SCALE 1.7320508075688772
/** Scale of a 32-bit random integer to [0, 1). Numerical. */
#define ACT_U32_SCALE 2.3283064365386963e-10
/** Shifts of the xorshift32 generator (Marsaglia 2003). */
#define ACT_XS_A 13
#define ACT_XS_B 17
#define ACT_XS_C 5

/* ---- Actuator bus ------------------------------------------------------------------------------ */

/** CRC-32 polynomial of the check words (IEEE 802.3, reflected), as azos_crc32 and hal.h. */
#define MCE_CRC32_POLY 0xEDB88320u
/** CRC-32 initial value and final XOR. */
#define MCE_CRC32_INIT 0xFFFFFFFFu
/** Entries of the byte-wise CRC table, one per byte value. Definition. */
#define MCE_CRC32_TABLE 256u
/** Command flag bits (hal.h): engage, reset. */
#define MCE_CMD_FLAG_ENGAGE 0x01u
#define MCE_CMD_FLAG_RESET 0x02u

/* ---- Main-rotor servo actuators: dual tandem ram with a direct-drive valve ------------------ */

/** Half stroke, m: normalised position 1 = 45 mm from mid stroke. Typical swashplate servo. */
#define EHSA_STROKE_M 0.045
/** Piston area of each tandem half, m^2 (12.4 kN per half at 207 bar). Sized: one half alone
    carries about 3x the hover servo load. */
#define EHSA_AREA_M2 6.0e-4
/** No-load rate at rated spool opening and nominal pressure, normalised 1/s (90 mm/s). Same as
    the rate limit of the original lag model (heli.c ACT_RATE). */
#define EHSA_VMAX 2.0
/** Nominal supply pressure, bar (3000 psi). Same as heli.c HYD_NOMINAL. */
#define EHSA_P_NOM_BAR 207.0
/** Supply pressure below which the spring-loaded bypass valve of a half opens, bar. Typical. */
#define EHSA_BYPASS_OPEN_BAR 60.0
/** Damping of a ram with both halves bypassed (back-driven through the bypass orifices), N s/m.
    Typical. */
#define EHSA_BYPASS_DAMP 4.0e5
/** Rate of the "slow" fault (filter clogged, binding), normalised 1/s. Same as the original model. */
#define EHSA_SLOW_RATE 0.15
/** Pascals per bar. */
#define ACT_PA_PER_BAR 1.0e5

/* ---- Direct-drive valve (DDV): linear force motor with three coils ------------------------- */

/** Rated spool opening, m. Typical DDV. */
#define DDV_STROKE_M 0.5e-3
/** Spool mechanical stop, multiple of the rated opening. Typical. */
#define DDV_STOP 1.15
/** Moving mass (spool and armature), kg. Typical. */
#define DDV_MASS 0.06
/** Centring spring rate, N/m (spring returns the spool to null with no current: fail-safe). */
#define DDV_SPRING 4.0e4
/** Steady flow-force gradient at nominal pressure, N/m. Typical (Bernoulli force). */
#define DDV_FLOWFORCE 6.0e3
/** Viscous damping of the spool, N s/m. Typical. */
#define DDV_DAMP 30.0
/** Force constant of one coil, N/A (equal to the back-EMF constant, V s/m). Sized: two coils at
    the current limit overpower one coil driven at full supply voltage (power stage stuck on). */
#define DDV_KF 12.0
/** Coil resistance at 20 deg C, ohm. Typical. */
#define DDV_R20 8.0
/** Coil inductance, H (time constant 0.75 ms). Typical. */
#define DDV_L 6.0e-3
/** MCE current limit per coil, A. Sized: three coils give 3.1 x the force of rated opening. */
#define DDV_IMAX 2.0
/** Breakout preload of the jam-tolerant secondary slide, N. Typical (B777-type dual-slide MCV). */
#define DDV_SEC_PRELOAD 15.0
/** Spring rate of the secondary slide cartridge, N/m. Typical. */
#define DDV_SEC_SPRING 4.0e4
/** Secondary-slide displacement switch threshold, m (10 % of rated opening). Typical. */
#define DDV_SEC_SWITCH_M 0.05e-3

/* ---- Tail-rotor EMA: three-winding brushless motor, gearbox and ball screw ------------------ */

/** Half stroke, m: normalised position 1 = 30 mm. Typical tail-rotor pitch actuator. */
#define EMA_STROKE_M 0.030
/** Ball-screw lead, m per revolution. Typical. */
#define EMA_LEAD_M 0.005
/** Gearbox reduction, motor turns per screw turn. Sized for 60 mm/s at 300 rad/s. */
#define EMA_GEAR 4.0
/** Mechanical efficiency of gearbox and screw. Typical. */
#define EMA_EFF 0.85
/** Torque constant of one winding set, N m/A (equal to the back-EMF constant, V s/rad). Typical
    for a 28 V servo motor (15 V back-EMF at 300 rad/s). */
#define EMA_KT 0.05
/** Winding-set resistance at 20 deg C (q-axis equivalent), ohm. Typical. */
#define EMA_R20 0.6
/** Winding-set inductance (q-axis), H (time constant 2 ms). Typical. */
#define EMA_L 1.2e-3
/** Rotor and reflected load inertia, kg m^2. Typical. */
#define EMA_J 3.0e-5
/** Coulomb friction at the motor, N m. Typical. */
#define EMA_COULOMB 0.01
/** Viscous friction at the motor, N m s/rad. Typical. */
#define EMA_VISC 2.0e-5
/** Speed below which Coulomb friction is ramped (numerical), rad/s. */
#define EMA_FRIC_V 2.0
/** MCE current limit per winding set, A. Sized: one set alone carries twice the largest tail load. */
#define EMA_IMAX 12.0
/** Rate of the "slow" fault (binding screw), normalised 1/s. Same as the original model. */
#define EMA_SLOW_RATE 0.15
/** Largest speed demand of the EMA position loop, normalised 1/s (60 mm/s, 300 rad/s at the motor).
    Same as the rate limit of the original lag model. */
#define EMA_VMAX 2.0

/* ---- Rotor loads on the actuators ----------------------------------------------------------- */

/** Main-rotor servo load at 100 % rotor speed with no thrust, N (compression). Typical. */
#define LOAD_MR_BASE_N 600.0
/** Main-rotor servo load per kN of rotor thrust, N (hover 26.5 kN: 3.8 kN per servo). Typical. */
#define LOAD_MR_PER_KN 120.0
/** Main-rotor servo load gradient with servo position (propeller moment), N per normalised unit. */
#define LOAD_MR_STIFF_N 1500.0
/** 4/rev vibratory servo load, fraction of the steady load. Typical four-blade rotor. */
#define LOAD_MR_VIB_FRAC 0.10
/** Blades of the main rotor (vibratory harmonic in the fixed frame). */
#define LOAD_MR_BLADES 4.0
/** Newtons per kN. */
#define ACT_N_PER_KN 1000.0
/** Tail-rotor actuator load gradient (propeller moment towards flat pitch), N per normalised unit. */
#define LOAD_TR_STIFF_N 800.0
/** Tail-rotor actuator position of flat pitch (heli.c: pitch 7 - 18 x deg = 0). */
#define LOAD_TR_FLAT_POS 0.389
/** Position of the LEFT and RIGHT servos round the swashplate from FWD, rad. */
#define LOAD_AZ_LEFT_RAD 1.5707963267948966
#define LOAD_AZ_RIGHT_RAD (-1.5707963267948966)
/** Nominal rotor speed, rad/s (heli.c OMEGA0), for the speed-squared scaling of rotor loads. */
#define LOAD_OMEGA0 41.5

/* ---- MCE electronics ----------------------------------------------------------------------- */

/** Nominal channel supply, V (lane power bus). */
#define MCE_VBUS 28.0
/** Resistance of the freewheel clamp seen by a coil when its power stage is isolated, ohm.
    Typical (the coil current decays in about 0.2 ms). */
#define MCE_CLAMP_OHM 30.0
/** On-resistance of the power stage (two switches in series), ohm. Typical MOSFET bridge. */
#define MCE_RDS_OHM 0.05
/** Fixed losses of the channel electronics, W. Typical. */
#define MCE_IDLE_W 1.5
/** Ambient temperature in the actuator bay, deg C. Typical. */
#define MCE_T_AMB 40.0
/** Coil thermal capacity, J/K (DDV coil). Typical. */
#define DDV_COIL_CTH 25.0
/** Coil thermal resistance to ambient, K/W (DDV coil). Typical. */
#define DDV_COIL_RTH 3.0
/** Winding-set thermal capacity, J/K (EMA). Typical. */
#define EMA_COIL_CTH 150.0
/** Winding-set thermal resistance to ambient, K/W (EMA). Typical. */
#define EMA_COIL_RTH 0.8
/** Electronics (power stage) thermal capacity, J/K. Typical. */
#define MCE_ELEC_CTH 60.0
/** Electronics thermal resistance to ambient, K/W. Typical. */
#define MCE_ELEC_RTH 1.2
/** Temperature coefficient of copper resistance, 1/K. Physics. */
#define ACT_ALPHA_CU 0.00393
/** Reference temperature of the coil resistances, deg C. */
#define ACT_T_REF 20.0

/* ---- MCE control loops --------------------------------------------------------------------- */

/** Current-loop crossover, rad/s (800 Hz): the PI zero cancels the coil pole. Sized. */
#define MCE_CUR_WC 5027.0
/** DDV ram loop: spool demand (rated openings) per unit position error. Sized: with three coils
    the spool settles at 61 % of its demand (spring), which gives the 40 rad/s actuator bandwidth
    of the original lag model (heli.c ACT_TAU 25 ms); 34 rad/s with two coils, 22 with one. */
#define MCE_DDV_POS_KP 33.0
/** Largest spool demand, rated openings (the spool reaches about its rated opening). Sized. */
#define MCE_DDV_SPOOL_DEM_MAX 1.6
/** DDV spool loop proportional gain, A per rated opening of spool error. Sized: with three coils
    the loop stiffness is 1.6 x the centring and flow-force springs (223 Hz), and two coils at the
    current limit still overpower a coil stuck at full supply voltage. */
#define MCE_DDV_SPOOL_KP 1.0
/** DDV spool loop velocity gain, A per rated opening per s (damping ratio 0.6 with three coils). */
#define MCE_DDV_SPOOL_KD 1.0e-3
/** DDV spool velocity filter time constant, s. Sized. */
#define MCE_DDV_SPOOL_VTAU 2.0e-4
/** EMA position loop: speed demand per unit position error, 1/s (40 rad/s bandwidth). Sized. */
#define MCE_EMA_POS_KP 40.0
/** EMA speed loop proportional gain, A per rad/s (300 rad/s crossover with three sets). Sized. */
#define MCE_EMA_SPEED_KP 0.06
/** Dither current added to the demand (coil continuity and resistance monitors), A, DDV. Typical. */
#define MCE_DDV_DITHER_A 0.05
/** Dither current, A, EMA. Typical. */
#define MCE_EMA_DITHER_A 0.3
/** Dither period, s (200 Hz square wave). Typical. */
#define MCE_DITHER_PERIOD 0.005
/** Self-test current, fraction of the current limit (bipolar pulse). Typical. */
#define MCE_TEST_I_FRAC 0.1
/** Filter of the reported current (removes the dither), s (one dither period). Sized. */
#define MCE_CUR_REPORT_TAU 0.005

/* ---- MCE monitors ---------------------------------------------------------------------------- */

/** Command timeout: an engaged channel with no fresh, intact command for this long latches
    CMD_TIMEOUT, s (4 FCC frames). It holds its last command meanwhile. Sized. */
#define MCE_CMD_TIMEOUT 0.025
/** Consecutive invalid commands (check word or range) that latch CMD_INVALID. Sized. */
#define MCE_CMD_BAD_LIMIT 4u
/** Largest accepted position command, normalised. */
#define MCE_CMD_RANGE 1.05
/** LVDT secondary-sum tolerance, fraction of nominal. Typical. */
#define MCE_LVDT_SUM_TOL 0.15
/** Smallest LVDT secondary sum used to compute a position (open-winding guard), fraction. */
#define MCE_LVDT_SUM_MIN 0.01
/** LVDT demodulator filter time constant, s. Typical (5 kHz excitation). */
#define MCE_LVDT_TAU 5.0e-4
/** LVDT sum monitor persistence, s. Sized. */
#define MCE_LVDT_PERSIST 0.002
/** Open coil: smallest filtered |current demand| for the test, A (DDV). Sized (the dither keeps
    the demand near 0.025 A in a steady hover; sensor noise gives a filtered |current| of 0.002 A). */
#define MCE_DDV_OPEN_IMIN 0.012
/** Same, A (EMA). Sized (dither 0.3 A; noise gives 0.017 A). */
#define MCE_EMA_OPEN_IMIN 0.1
/** Open coil: filtered |current| below this fraction of the filtered |demand| (a healthy coil
    follows its demand, ratio near 1). Sized. */
#define MCE_OPEN_IFRAC 0.3
/** Current monitor filter time constant, s. Sized. */
#define MCE_ITRACK_TAU 0.002
/** Open-coil and short-coil monitor persistence, s. Sized. */
#define MCE_COIL_PERSIST 0.010
/** Resistance estimate below this fraction of the expected resistance means a short. Typical. */
#define MCE_RSHORT_FRAC 0.4
/** Resistance estimator filter time constant, s (two dither periods). Sized. */
#define MCE_REST_TAU 0.01
/** Time after the power stage is enabled before the short monitor is armed, s (estimator settled). */
#define MCE_REST_SETTLE 0.03
/** Smallest filtered current squared for a resistance estimate, A^2 (DDV). */
#define MCE_DDV_REST_I2 4.0e-4
/** Smallest filtered current squared for a resistance estimate, A^2 (EMA). */
#define MCE_EMA_REST_I2 1.0e-2
/** Control/monitor current sensor disagreement, A (DDV). Typical (2 % of 2 A plus margin). */
#define MCE_DDV_ISENSE_TOL 0.15
/** Control/monitor current sensor disagreement, A (EMA). */
#define MCE_EMA_ISENSE_TOL 1.5
/** Current sensor monitor persistence, s. Sized. */
#define MCE_ISENSE_PERSIST 0.010
/** Current sensor noise, A rms (DDV): 0.1 % of the 2 A range. Typical. */
#define MCE_DDV_INOISE 0.002
/** Current sensor noise, A rms (EMA): 0.17 % of the 12 A range. Typical. */
#define MCE_EMA_INOISE 0.02
/** Over-current trip, multiple of the current limit (peak in a cycle). Typical. */
#define MCE_OVERCURRENT 1.25
/** Over-current persistence, s. Typical (desaturation protection). */
#define MCE_OVERCURRENT_PERSIST 0.0005
/** Power-stage output monitor: measured minus demanded voltage, fraction of the supply. */
#define MCE_VOUT_TOL 0.3
/** Power-stage output monitor persistence, s. Sized. */
#define MCE_VOUT_PERSIST 0.002
/** Coil temperature warning, deg C (class H insulation 180 deg C). Typical. */
#define MCE_TCOIL_WARN 160.0
/** Coil temperature limit, deg C. Typical. */
#define MCE_TCOIL_LIMIT 180.0
/** Electronics temperature warning, deg C. Typical. */
#define MCE_TELEC_WARN 110.0
/** Electronics temperature limit, deg C. Typical. */
#define MCE_TELEC_LIMIT 125.0
/** Over-temperature persistence, s. Sized. */
#define MCE_TEMP_PERSIST 0.05
/** Supply under-voltage limit, V. Typical (MIL-STD-704 abnormal). */
#define MCE_UNDERVOLT 18.0
/** MCE hardware watchdog: a halted processor has its power stage isolated after this, s. Typical. */
#define MCE_WDG_TIMEOUT 0.010
/** Intra-actuator cross-channel link heartbeat timeout, s. Sized. */
#define MCE_ICCL_TIMEOUT 0.005
/** Jam monitor: position error, normalised. Sized (three times the largest steady error from
    LVDT calibration and equalisation; a moving ram resets the monitor). */
#define MCE_JAM_ERR 0.02
/** Jam monitor: largest ram movement over the persistence time for a jam, normalised. Sized
    (an open spool moves a free ram 0.2 in that time; LVDT noise is 3e-4). */
#define MCE_JAM_MOVE 0.005
/** Jam monitor: largest difference between the commands of the engaged channels, normalised
    (a channel overpowered by the others is not jammed). Sized. */
#define MCE_JAM_CMD_AGREE 0.02
/** Jam monitor persistence, s. Sized. */
#define MCE_JAM_PERSIST 0.10
/** Duration of the power-up and reset self-test, s. Typical. */
#define MCE_SELFTEST_TIME 0.10
/** Self-test coil pulse: the measured current must reach this fraction of the test current. */
#define MCE_TEST_I_MIN 0.5

/* ---- Sensors ------------------------------------------------------------------------------- */

/** LVDT noise, normalised rms. Typical (0.015 mm on 45 mm). */
#define MCE_LVDT_NOISE 3.0e-4
/** Standard deviation of each channel's LVDT calibration offset, normalised. Typical (0.07 mm). */
#define MCE_LVDT_CAL_SD 1.5e-3
/** Standard deviation of each channel's spool LVDT calibration offset, rated openings. Typical. */
#define MCE_SPOOL_CAL_SD 0.01
/** Spool LVDT noise, rated openings rms (0.25 um). Typical. */
#define MCE_SPOOL_NOISE 5.0e-4
/** Resolver speed noise, rad/s rms (EMA). Typical. */
#define MCE_SPEED_NOISE 0.5
/** Supply voltage noise, V rms. Typical. */
#define MCE_VBUS_NOISE 0.05

/* ---- Injected failures --------------------------------------------------------------------- */

/** Coil short: resistance of the short across the coil terminals, ohm (DDV coil 8 ohm). */
#define ACT_FLT_DDV_SHORT_OHM 0.5
/** Winding short: resistance of the short across the winding-set terminals, ohm (EMA 0.6 ohm). */
#define ACT_FLT_EMA_SHORT_OHM 0.05
/** Current sensor bias injected by default, A (DDV). */
#define ACT_FLT_DDV_ISENSE_BIAS 0.5
/** Current sensor bias injected by default, A (EMA). */
#define ACT_FLT_EMA_ISENSE_BIAS 5.0
/** Over-temperature failure: heating rate of the power stage injected by default, K/s. */
#define ACT_FLT_OVERTEMP_RATE 20.0

#endif /* ACTUATOR_PARAMS_H */
