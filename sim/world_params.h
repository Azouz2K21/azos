/* GENERATED from params/sim_world.ini by tools/gen_params.py - do not edit. */
/**
 * @file world_params.h
 * @brief Constants of the simulation backplane (sim/world.c, sim/world.h): lane watchdog and
 *        reboot, ring and text sizes, default weather, atmosphere, wind profile, gusts, microburst
 *        and the magnitudes of the injected sensor faults.
 *
 * The atmosphere follows the ISA of ICAO Doc 7488/3 with a field temperature and elevation
 * (constants in sim_phys.ini). The weather models (wind profile, 1-cosine gusts, microburst) are
 * described in docs/design/control-law-design.md section 8.3. Test equipment, not airborne
 * software.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_world.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_WORLD_PARAMS_H
#define SIM_WORLD_PARAMS_H

#include "phys_params.h"
#include "azos/azos_types.h"

/* ---- Engines without the flight computers ---------------------------------------------------- */

/**
 * Reversion governor of a fuel metering unit: fuel demand added per unit of power turbine
 * underspeed (0.03 of the fuel demand range per 1 % of speed) while no lane commands the engine,
 * 1/1.
 *
 * a proportional (flyweight) governor with droop: a 30 % change of power moves the rotor speed by
 * about 5 %; with the gas generator lag and the rotor inertia of the model the loop crosses over
 * near 1.3 rad/s with about 50 deg of phase margin. No such unit is defined for the aircraft. Valid
 * range 0.0 .. 20.0 1/1. Source: assumed. Status: assumed.
 */
#define WORLD_FMU_REV_GAIN 3.0

/**
 * Reversion governor: lowest fuel demand (the engine is not put out by an overspeed).
 *
 * below the ground idle of the gas generator (53 % N1), above flame-out. Valid range 0.0 .. 1.0.
 * Source: assumed. Status: assumed.
 */
#define WORLD_FMU_REV_WF_MIN 0.25

/**
 * Fuel metered when no coil is energised and the transfer valve is stuck in the normal position
 * (injected failure): the metering valve at the null of its torque motor.
 *
 * a torque motor without current is biased to its minimum-flow stop; the value only has to be well
 * below the idle flow so that the pre-flight test sees N1 fall. Valid range 0.0 .. 0.2. Source:
 * assumed: docs/design/assumed-data.md (engine control units). Status: assumed.
 */
#define WORLD_FMU_NULL_WF 0.05

/**
 * Time the engine switch must stay out of IDLE and FLY before its own contact closes the fuel
 * shut-off valve, whatever the engine control unit commands (the hold time of the valve's
 * solenoid), ms.
 *
 * a break-before-make switch opens both contacts for a few milliseconds between FLY and IDLE and
 * may bounce; the hard-wired path must not shut the engine down faster than the units' own debounce
 * of the switch (100 ms, HLR-ECU-004). Valid range 30 .. 300 ms. Source: assumed:
 * docs/design/assumed-data.md (engine control units). Status: assumed.
 */
#define WORLD_SOV_HOLD_MS 100u

/* ---- Lanes and backplane --------------------------------------------------------------------- */

/**
 * Lane watchdog: time without a service before the lane is reset, ms.
 *
 * ten major frames of 25 ms (AZOS_MAJOR_US), so that one late frame does not bite. Valid range 50
 * .. 2000 ms. Source: design: lane hardware watchdog of the simulated computer. Status: imported.
 */
#define WORLD_WDG_TIMEOUT_MS 250u

/**
 * Delay from a lane reset to its reboot (then aligned to a major frame), ms.
 *
 * Valid range 1 .. 5000 ms. Source: design. Status: imported.
 */
#define WORLD_REBOOT_DELAY_MS 200u

/**
 * Program CRC the simulated lanes report to the PBIT program-memory test.
 *
 * Source: design: any fixed value; the lanes learn it. Status: imported.
 */
#define WORLD_ROM_CRC 0x5EEDC0DEu

/**
 * Seed of the backplane random generator (sensor calibration offsets, fault noise, gusts).
 *
 * Valid range 1 .. 4294967295. Source: design: any value except 0. Status: imported.
 */
#define WORLD_RNG_SEED 0x1234567u

/**
 * Per-lane sensor calibration offsets drawn at start (one per sensor group), count.
 *
 * Valid range 1 .. 64 count. Source: design. Status: imported.
 */
#define WORLD_BIAS_SEEDS 8

/**
 * Time after a start during which servo engage and disengage events are not reported, ms.
 *
 * Valid range 0 .. 1000 ms. Source: design. Status: imported.
 */
#define WORLD_ENGAGE_EVENT_MS 50u

/**
 * Longest hold of the aircraft after an air or rotor-running start while the lanes engage, ms.
 *
 * long enough for the lanes to boot, run PBIT and engage; the hold ends as soon as every powered
 * lane has engaged. Valid range 1000 .. 60000 ms. Source: design. Status: imported.
 */
#define WORLD_HOLD_MAX_MS 8000u

/**
 * Period of the lane NVM saves to files, ms.
 *
 * Valid range 100 .. 60000 ms. Source: design. Status: imported.
 */
#define WORLD_NVM_SAVE_MS 2000u

/* ---- Sizes ----------------------------------------------------------------------------------- */

/**
 * Events kept in the ring for the ground station, count.
 *
 * Valid range 8 .. 1024 count. Source: design. Status: imported.
 */
#define WORLD_EVENTS 32

/**
 * Size of an event level text ("INFO", "WARN", "ALERT"), with its terminating zero, bytes.
 *
 * Valid range 6 .. 32 bytes. Source: design. Status: imported.
 */
#define WORLD_EVENT_LEVEL_LEN 8

/**
 * Size of an event text, with its terminating zero, bytes.
 *
 * Valid range 32 .. 1024 bytes. Source: design. Status: imported.
 */
#define WORLD_EVENT_TEXT_LEN 120

/**
 * Maintenance reply lines kept in the ring for the ground station, count.
 *
 * Valid range 8 .. 1024 count. Source: design. Status: imported.
 */
#define WORLD_REPLIES 128

/**
 * Timed commands waiting at most (scenario events and the "at" command), count.
 *
 * Valid range 8 .. 1024 count. Source: design. Status: imported.
 */
#define WORLD_SCHED 64

/**
 * Size of a timed command, with its terminating zero, bytes.
 *
 * Valid range 32 .. 1024 bytes. Source: design. Status: imported.
 */
#define WORLD_CMD_LEN 128

/**
 * Size of a scenario identifier, with its terminating zero, bytes.
 *
 * Valid range 8 .. 256 bytes. Source: design. Status: imported.
 */
#define WORLD_SCN_ID_LEN 40

/**
 * Size of a scenario name, with its terminating zero, bytes.
 *
 * Valid range 16 .. 256 bytes. Source: design. Status: imported.
 */
#define WORLD_SCN_NAME_LEN 96

/**
 * Size of a folder name (lane NVM files, terrain grids), with its terminating zero, bytes.
 *
 * Valid range 64 .. 1024 bytes. Source: design. Status: imported.
 */
#define WORLD_DIR_LEN 200

/**
 * Size of a file path (folder, file name and terminating zero), bytes.
 *
 * the classic Windows path limit MAX_PATH. Valid range 260 .. 4096 bytes. Source: icd: Windows API,
 * MAX_PATH = 260. Status: imported.
 */
#define WORLD_PATH_LEN 260

/**
 * Size of the geo origin name, with its terminating zero, bytes.
 *
 * Valid range 16 .. 256 bytes. Source: design. Status: imported.
 */
#define WORLD_GEO_NAME_LEN 64

/* ---- Default weather ("env reset": ISA, calm, clear, noon) ----------------------------------- */

/**
 * Mean time between discrete gusts (when gusts are switched on), s.
 *
 * Valid range 0.5 .. 120.0 s. Source: design. Status: imported.
 */
#define WORLD_GUST_PERIOD_DEF 8.0

/**
 * Visibility (display and camera), m.
 *
 * Valid range 100.0 .. 100000.0 m. Source: design: clear day. Status: imported.
 */
#define WORLD_VIS_DEF 20000.0

/**
 * Cloud base above the field (display and camera), m.
 *
 * Valid range 30.0 .. 10000.0 m. Source: design. Status: imported.
 */
#define WORLD_CLOUD_BASE_DEF 1500.0

/**
 * Cloud cover (display and camera).
 *
 * Valid range 0.0 .. 1.0. Source: design: few clouds. Status: imported.
 */
#define WORLD_CLOUD_COVER_DEF 0.25

/**
 * Local time of day (display and camera), h.
 *
 * Valid range 0.0 .. 24.0 h. Source: design: noon. Status: imported.
 */
#define WORLD_HOUR_DEF 12.0

/**
 * Microburst downdraft core radius, m.
 *
 * microbursts are less than 4 km across (Fujita). Valid range 50.0 .. 3000.0 m. Source: design.
 * Status: imported.
 */
#define WORLD_MB_RADIUS_DEF 400.0

/**
 * Microburst peak downdraft, m/s.
 *
 * Valid range 0.0 .. 30.0 m/s. Source: design. Status: imported.
 */
#define WORLD_MB_SPEED_DEF 6.0

/* ---- Atmosphere ------------------------------------------------------------------------------ */

/**
 * Lowest base 1 - k h of the pressure-ratio power (about 13 km pressure altitude).
 *
 * Valid range 0.0 .. 0.5. Source: design: numerical guard, beyond the troposphere formula. Status:
 * imported.
 */
#define WORLD_ATM_BASE_MIN 0.2

/**
 * Highest base 1 - k h of the pressure-ratio power (far below sea level).
 *
 * Valid range 1.0 .. 2.0. Source: design: numerical guard. Status: imported.
 */
#define WORLD_ATM_BASE_MAX 1.2

/* ---- Wind profile (power law near the ground) ------------------------------------------------ */

/**
 * Height of the reported mean wind, m.
 *
 * Valid range 10.0 .. 10.0 m. Source: standard: WMO Guide to Instruments and Methods of Observation
 * (WMO-No. 8), surface wind measured 10 m above the ground. Status: imported.
 */
#define WORLD_WIND_REF_H 10.0

/**
 * Top of the surface layer: above it the wind no longer grows with height, m.
 *
 * Wind, gust and microburst model shape; not fitted to measured data. Valid range 50.0 .. 1000.0 m.
 * Source: assumed: depth of the surface layer of the atmospheric boundary layer. Status: assumed.
 */
#define WORLD_SHEAR_H_MAX 300.0

/**
 * Largest exponent of the wind profile (h / 10 m)^n.
 *
 * 0.1 to 0.15 over open ground, about 0.4 in a strongly stable night layer. Valid range 0.1 .. 1.0.
 * Source: assumed. Status: assumed.
 */
#define WORLD_SHEAR_EXP_MAX 0.5

/**
 * Largest factor of the 10 m wind given by the profile.
 *
 * Valid range 1.0 .. 5.0. Source: design: numerical guard. Status: imported.
 */
#define WORLD_SHEAR_FACTOR_MAX 2.5

/* ---- Discrete gusts (1-cosine) --------------------------------------------------------------- */

/**
 * Shortest gust, s.
 *
 * Wind, gust and microburst model shape; not fitted to measured data. Valid range 0.1 .. 10.0 s.
 * Source: assumed. Status: assumed.
 */
#define WORLD_GUST_LEN_MIN 1.5

/**
 * Spread of the gust length (uniform, from the shortest), s.
 *
 * Wind, gust and microburst model shape; not fitted to measured data. Valid range 0.0 .. 20.0 s.
 * Source: assumed. Status: assumed.
 */
#define WORLD_GUST_LEN_RANGE 2.5

/**
 * Smallest gust peak as a fraction of the set amplitude.
 *
 * Wind, gust and microburst model shape; not fitted to measured data. Valid range 0.0 .. 1.0.
 * Source: assumed. Status: assumed.
 */
#define WORLD_GUST_PEAK_MIN 0.5

/**
 * Spread of the gust peak as a fraction of the set amplitude (uniform, from the smallest).
 *
 * Wind, gust and microburst model shape; not fitted to measured data. Valid range 0.0 .. 1.0.
 * Source: assumed. Status: assumed.
 */
#define WORLD_GUST_PEAK_RANGE 0.5

/**
 * Spread of the gust direction about downwind (uniform, plus or minus half of it), deg.
 *
 * Wind, gust and microburst model shape; not fitted to measured data. Valid range 0.0 .. 180.0 deg.
 * Source: assumed. Status: assumed.
 */
#define WORLD_GUST_DIR_RANGE 60.0

/**
 * Spread of the vertical gust as a fraction of the peak (uniform, plus or minus half of it).
 *
 * Wind, gust and microburst model shape; not fitted to measured data. Valid range 0.0 .. 1.0.
 * Source: assumed. Status: assumed.
 */
#define WORLD_GUST_VERT_RANGE 0.4

/**
 * Shortest gap between gusts, and shortest mean period, s.
 *
 * Valid range 0.0 .. 10.0 s. Source: design. Status: imported.
 */
#define WORLD_GUST_GAP_MIN 0.5

/* ---- Microburst ------------------------------------------------------------------------------ */

/**
 * Smallest core radius used (no division by zero), m.
 *
 * Valid range 1.0 .. 500.0 m. Source: design: numerical guard. Status: imported.
 */
#define WORLD_MB_RADIUS_MIN 50.0

/**
 * Height above the ground over which the downdraft grows from zero to its peak, m.
 *
 * Wind, gust and microburst model shape; not fitted to measured data. Valid range 10.0 .. 1000.0 m.
 * Source: assumed: shape after the analytic downburst of R. M. Oseguera and R. L. Bowles, NASA
 * TM-100632, 1988. Status: assumed.
 */
#define WORLD_MB_DOWN_H 150.0

/**
 * Peak radial outflow as a multiple of the peak downdraft.
 *
 * Wind, gust and microburst model shape; not fitted to measured data. Valid range 0.5 .. 3.0.
 * Source: assumed: outflows of observed microbursts are stronger than their downdrafts near the
 * ground. Status: assumed.
 */
#define WORLD_MB_OUT_K 1.5

/**
 * Height scale of the exponential decay of the outflow, m.
 *
 * Wind, gust and microburst model shape; not fitted to measured data. Valid range 50.0 .. 2000.0 m.
 * Source: assumed: shape after the analytic downburst of R. M. Oseguera and R. L. Bowles, NASA
 * TM-100632, 1988. Status: assumed.
 */
#define WORLD_MB_OUT_H 400.0

/**
 * Outflow factor at the ground (the wall jet is slowed by friction).
 *
 * Wind, gust and microburst model shape; not fitted to measured data. Valid range 0.0 .. 1.0.
 * Source: assumed. Status: assumed.
 */
#define WORLD_MB_OUT_MIN 0.4

/**
 * Height scale of the outflow factor near the ground, WORLD_MB_OUT_MIN + h / WORLD_MB_OUT_RISE_H,
 * at most 1 (reached 30 m above the ground), m.
 *
 * Wind, gust and microburst model shape; not fitted to measured data. Valid range 1.0 .. 500.0 m.
 * Source: assumed. Status: assumed.
 */
#define WORLD_MB_OUT_RISE_H 50.0

/* ---- Cockpit defaults and start -------------------------------------------------------------- */

/**
 * Selected altitude at simulator start, m.
 *
 * Valid range 0.0 .. 3000.0 m. Source: design. Status: imported.
 */
#define WORLD_SEL_ALT_DEF 30.0

/**
 * Selected speed at simulator start, and after a start at a speed up to WORLD_SEL_SPD_MIN, m/s.
 *
 * Valid range 0.0 .. 80.0 m/s. Source: design. Status: imported.
 */
#define WORLD_SEL_SPD_DEF 20.0

/**
 * Start speed above which it becomes the selected speed (a slower start is a hover start and
 * selects WORLD_SEL_SPD_DEF), m/s.
 *
 * Valid range 0.0 .. 80.0 m/s. Source: design. Status: imported.
 */
#define WORLD_SEL_SPD_MIN 10.0

/**
 * Selected waypoint north of the origin at simulator start, m.
 *
 * Valid range -10000.0 .. 10000.0 m. Source: design. Status: imported.
 */
#define WORLD_WP_N_DEF 500.0

/**
 * Cockpit collective after an air start (mid; the flight control system holds the aircraft).
 *
 * Valid range 0.0 .. 1.0. Source: design. Status: imported.
 */
#define WORLD_COLL_AIR 0.5

/**
 * Vertical speed below which a start is reported as a plain hover, m/s.
 *
 * Valid range 0.0 .. 1.0 m/s. Source: design. Status: imported.
 */
#define WORLD_MSG_TOL_VS 0.1

/**
 * Heading below which a start is reported as a plain hover, deg.
 *
 * Valid range 0.0 .. 10.0 deg. Source: design. Status: imported.
 */
#define WORLD_MSG_TOL_HDG 0.5

/**
 * Distance from the origin (north and east) below which a start is reported as a plain hover, m.
 *
 * Valid range 0.0 .. 10.0 m. Source: design. Status: imported.
 */
#define WORLD_MSG_TOL_POS 0.5

/* ---- Injected sensor faults ------------------------------------------------------------------ */

/**
 * Default fault magnitude of each sensor group (SF_*), in ground-station units: IMU deg/s, AHRS
 * deg, air data m and m/s, radar altimeter m, GNSS m, inceptors and LVDTs in their -1 .. 1 range,
 * NR %.
 *
 * large enough to be detected by the monitors of the flight software, small enough not to be a
 * hard-over. Valid range 0.0 .. 100.0. Source: design: fault injection. Status: imported.
 */
#define WORLD_FAULT_DEFAULTS { 20.0, 10.0, 20.0, 20.0, 50.0, 0.3, 0.3, 10.0 }

/**
 * Horizontal GNSS velocity offset per metre of a position fault (bias, noise and drift), (m/s)/m.
 *
 * Valid range 0.0 .. 1.0 (m/s)/m. Source: design: fault injection. Status: imported.
 */
#define WORLD_GNSS_VEL_FAULT_H 0.1f

/**
 * Vertical GNSS velocity offset per metre of a position fault (bias, noise and drift), (m/s)/m.
 *
 * Valid range 0.0 .. 1.0 (m/s)/m. Source: design: fault injection. Status: imported.
 */
#define WORLD_GNSS_VEL_FAULT_V 0.05f

/**
 * Body rates of the IMU hard-over fault (all three axes), rad/s.
 *
 * Valid range 0.5 .. 10.0 rad/s. Source: design: fault injection, well beyond any manoeuvre.
 * Status: imported.
 */
#define WORLD_HO_IMU_RATE 2.0f

/**
 * Half a turn: the angle of 2^31 position codes, deg.
 *
 * Valid range 180.0 .. 180.0 deg. Source: definition.
 */
#define WORLD_GEO_HALF_TURN_DEG 180.0

/**
 * Position codes in half a turn (2^31): the GNSS position code of the buses, pi / 2^31 rad a code,
 * codes.
 *
 * Valid range 2147483648.0 .. 2147483648.0 codes. Source: icd: docs/icd/avionics-buses.md section 2
 * (GNSS position code).
 */
#define WORLD_GEO_CODES_HALF_TURN 2147483648.0

/**
 * Smallest cosine of the latitude in the metres of a longitude code (cos 89 deg, the origins stop
 * there).
 *
 * Valid range 0.017 .. 0.018. Source: definition: cos(GEO_MAX_LAT_DEG).
 */
#define WORLD_GEO_COS_MIN 0.0174524

/**
 * North position jump of the GNSS hard-over fault, m.
 *
 * Valid range 100.0 .. 100000.0 m. Source: design: fault injection. Status: imported.
 */
#define WORLD_HO_GNSS_N 5000.0f

/**
 * Altitude jump of the GNSS hard-over fault, m.
 *
 * Valid range 100.0 .. 100000.0 m. Source: design: fault injection. Status: imported.
 */
#define WORLD_HO_GNSS_ALT 3000.0f

/**
 * North velocity of the GNSS hard-over fault, m/s.
 *
 * Valid range 10.0 .. 1000.0 m/s. Source: design: fault injection. Status: imported.
 */
#define WORLD_HO_GNSS_VN 90.0f

/**
 * Rotor speed of the NR sensor hard-over fault, %.
 *
 * Valid range 105.0 .. 200.0 %. Source: design: fault injection, above the rotor overspeed. Status:
 * imported.
 */
#define WORLD_HO_NR 130.0f

/* ---- Ground from the image generator (sim/ig_host.c, docs/icd/cigi-ig.md "Ground contact") ---- */

/**
 * Slew of the image generator's ground correction with weight on the skids, m/s.
 *
 * A new answer (an origin change, a tile that loads) lifts or lowers a landed aircraft gently
 * instead of throwing it off the ground. Valid range 0.05 .. 5.0 m/s. Source: design. Status:
 * assumed.
 */
#define WORLD_GROUND_CORR_RATE_WOW_MPS 0.5

/**
 * After a start, the image generator's first ground answer within this time is taken at once, the
 * aircraft moving with the ground, s.
 *
 * A start (a reset, START AT, start air) places the aircraft on the simulator's own terrain; the
 * drawn ground there can be hundreds of metres away, which the slow slew on the skids would take
 * minutes to follow. The Unreal IG holds its answers after a jump until the detailed tiles there
 * are loaded (up to 25 s). Later answers are slewed: a jump in flight would upset the altitude
 * sensors. Valid range 1.0 .. 120.0 s. Source: design. Status: assumed.
 */
#define WORLD_GROUND_SNAP_S 30.0

/**
 * Slew of the image generator's ground correction in the air, m/s.
 *
 * A ridge under the aircraft is there within one HOT period (0.1 s): 6 m per answer at the fastest;
 * the step only smooths a change of the answer. Valid range 1.0 .. 1000.0 m/s. Source: design.
 * Status: assumed.
 */
#define WORLD_GROUND_CORR_RATE_AIR_MPS 60.0

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((WORLD_SOV_HOLD_MS) >= 30u) && ((WORLD_SOV_HOLD_MS) <= 300u), prm_WORLD_SOV_HOLD_MS);
AZOS_STATIC_ASSERT(((WORLD_WDG_TIMEOUT_MS) >= 50u) && ((WORLD_WDG_TIMEOUT_MS) <= 2000u), prm_WORLD_WDG_TIMEOUT_MS);
AZOS_STATIC_ASSERT(((WORLD_REBOOT_DELAY_MS) >= 1u) && ((WORLD_REBOOT_DELAY_MS) <= 5000u), prm_WORLD_REBOOT_DELAY_MS);
AZOS_STATIC_ASSERT((WORLD_RNG_SEED) >= 1u, prm_WORLD_RNG_SEED);
AZOS_STATIC_ASSERT(((WORLD_BIAS_SEEDS) >= 1) && ((WORLD_BIAS_SEEDS) <= 64), prm_WORLD_BIAS_SEEDS);
AZOS_STATIC_ASSERT((WORLD_ENGAGE_EVENT_MS) <= 1000u, prm_WORLD_ENGAGE_EVENT_MS);
AZOS_STATIC_ASSERT(((WORLD_HOLD_MAX_MS) >= 1000u) && ((WORLD_HOLD_MAX_MS) <= 60000u), prm_WORLD_HOLD_MAX_MS);
AZOS_STATIC_ASSERT(((WORLD_NVM_SAVE_MS) >= 100u) && ((WORLD_NVM_SAVE_MS) <= 60000u), prm_WORLD_NVM_SAVE_MS);
AZOS_STATIC_ASSERT(((WORLD_EVENTS) >= 8) && ((WORLD_EVENTS) <= 1024), prm_WORLD_EVENTS);
AZOS_STATIC_ASSERT(((WORLD_EVENT_LEVEL_LEN) >= 6) && ((WORLD_EVENT_LEVEL_LEN) <= 32), prm_WORLD_EVENT_LEVEL_LEN);
AZOS_STATIC_ASSERT(((WORLD_EVENT_TEXT_LEN) >= 32) && ((WORLD_EVENT_TEXT_LEN) <= 1024), prm_WORLD_EVENT_TEXT_LEN);
AZOS_STATIC_ASSERT(((WORLD_REPLIES) >= 8) && ((WORLD_REPLIES) <= 1024), prm_WORLD_REPLIES);
AZOS_STATIC_ASSERT(((WORLD_SCHED) >= 8) && ((WORLD_SCHED) <= 1024), prm_WORLD_SCHED);
AZOS_STATIC_ASSERT(((WORLD_CMD_LEN) >= 32) && ((WORLD_CMD_LEN) <= 1024), prm_WORLD_CMD_LEN);
AZOS_STATIC_ASSERT(((WORLD_SCN_ID_LEN) >= 8) && ((WORLD_SCN_ID_LEN) <= 256), prm_WORLD_SCN_ID_LEN);
AZOS_STATIC_ASSERT(((WORLD_SCN_NAME_LEN) >= 16) && ((WORLD_SCN_NAME_LEN) <= 256), prm_WORLD_SCN_NAME_LEN);
AZOS_STATIC_ASSERT(((WORLD_DIR_LEN) >= 64) && ((WORLD_DIR_LEN) <= 1024), prm_WORLD_DIR_LEN);
AZOS_STATIC_ASSERT(((WORLD_PATH_LEN) >= 260) && ((WORLD_PATH_LEN) <= 4096), prm_WORLD_PATH_LEN);
AZOS_STATIC_ASSERT(((WORLD_GEO_NAME_LEN) >= 16) && ((WORLD_GEO_NAME_LEN) <= 256), prm_WORLD_GEO_NAME_LEN);

#endif /* SIM_WORLD_PARAMS_H */
