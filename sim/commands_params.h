/* GENERATED from params/sim_commands.ini by tools/gen_params.py - do not edit. */
/**
 * @file commands_params.h
 * @brief Parameters of the simulator's text commands (commands.c, and the commands the main loop
 *        and the bus models handle): word positions of the command syntax, limits and defaults of
 *        the arguments, and the weather presets. Test equipment, host only.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_commands.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef COMMANDS_PARAMS_H
#define COMMANDS_PARAMS_H

#include "azos/azos_types.h"

/* ---- Command line and words ------------------------------------------------------------------ */

/*
 * A command is one line of words separated by spaces: a verb, usually an object, then the arguments
 * (`env wind 270 8 0.2`, `sel hdg 90`). The positions below count words from 0, the counts include
 * the verb.
 */

/**
 * Longest command line the interpreter takes, with its terminating NUL (longer text is cut), bytes.
 *
 * room for `route load` with a dozen waypoints and for a geo origin with a long name. Valid range
 * 64 .. 65536 bytes. Source: design. Status: imported.
 */
#define CMD_LINE_MAX 512

/**
 * Most words of a command (more are ignored), count.
 *
 * the longest fixed form has 6 words (`fault mce <act> <lane> <failure> <value>`); the rest is for
 * `route load` waypoints and geo origin names. Valid range 8 .. 256 count. Source: design. Status:
 * imported.
 */
#define CMD_TOKENS_MAX 16

/**
 * Position of the first argument, after the verb and its object (`sel hdg <deg>`, `env wind <from>
 * ...`).
 *
 * Valid range 2 .. 2. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_ARG1 2

/**
 * Position of the second argument.
 *
 * Valid range 3 .. 3. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_ARG2 (CMD_ARG1 + 1)

/**
 * Position of the third argument.
 *
 * Valid range 4 .. 4. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_ARG3 (CMD_ARG2 + 1)

/**
 * Words of a command with a verb and an object only (`fault clear`, `sim pause`), count.
 *
 * Valid range 2 .. 2 count. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_WORDS_NOARG (CMD_ARG1)

/**
 * Words of a command with one argument after its object, count.
 *
 * Valid range 3 .. 3 count. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_WORDS_1ARG (CMD_ARG2)

/**
 * Words of a command with two arguments after its object, count.
 *
 * Valid range 4 .. 4 count. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_WORDS_2ARG (CMD_ARG3)

/**
 * Words of a command with three arguments after its object, count.
 *
 * Valid range 5 .. 5 count. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_WORDS_3ARG (CMD_ARG3 + 1)

/**
 * Longest first time of a time window (`at T1..T2`), with its terminating NUL, bytes.
 *
 * Valid range 8 .. 64 bytes. Source: design. Status: imported.
 */
#define CMD_TIME_TEXT 32

/**
 * Position of the first word of the timed command in `at <s> <command>`.
 *
 * Valid range 2 .. 2. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_AT_COMMAND (CMD_ARG1)

/**
 * Fewest words of an at command: at, the time and a one-word command, count.
 *
 * Valid range 3 .. 3 count. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_AT_WORDS_MIN (CMD_AT_COMMAND + 1)

/**
 * Position of the engine number in the words eng1 and eng2 (`sw eng1 FLY`, `fault chip eng2 on`).
 *
 * Valid range 3 .. 3. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_ENG_NAME_DIGIT 3

/* ---- Pilot inputs (in, sel, sw) -------------------------------------------------------------- */

/**
 * Position of the longitudinal stick in `in <lon> <lat> <coll> <ped>`.
 *
 * Valid range 1 .. 1. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_IN_LON 1

/**
 * Position of the lateral stick in `in`.
 *
 * Valid range 2 .. 2. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_IN_LAT (CMD_IN_LON + 1)

/**
 * Position of the collective in `in`.
 *
 * Valid range 3 .. 3. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_IN_COLL (CMD_IN_LAT + 1)

/**
 * Position of the pedals in `in`.
 *
 * Valid range 4 .. 4. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_IN_PED (CMD_IN_COLL + 1)

/**
 * Words of an `in` command, count.
 *
 * Valid range 5 .. 5 count. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_IN_WORDS (CMD_IN_PED + 1)

/**
 * Lowest selected altitude (`sel alt`), m.
 *
 * the lowest field elevation of `env elev` (GEO_ENV_ELEV_MIN_M). Valid range -inf .. 0 m. Source:
 * design. Status: imported.
 */
#define CMD_SEL_ALT_MIN_M (-400.0)

/**
 * Highest selected altitude (`sel alt`), m.
 *
 * above the field elevation range of `env elev` (up to 5000 m) with margin. Valid range 0 .. inf m.
 * Source: design. Status: imported.
 */
#define CMD_SEL_ALT_MAX_M 6000.0

/**
 * Highest selected speed (`sel spd`), m/s.
 *
 * the highest leg speed of the FMS (FMS_SPD_MAX). Valid range 0 .. inf m/s. Source: design. Status:
 * imported.
 */
#define CMD_SEL_SPD_MAX_MPS 75.0

/**
 * Slowest simulation speed of `sim speed` (times real time).
 *
 * quarter speed for close study. Valid range 0.01 .. 1. Source: design. Status: imported.
 */
#define CMD_SIM_SPEED_MIN 0.25

/**
 * Fastest simulation speed of `sim speed` (times real time).
 *
 * the main loop runs at most ST_MAX_STEPS steps per pass, which bounds how fast the simulation can
 * really run. Valid range 1 .. 16. Source: design. Status: imported.
 */
#define CMD_SIM_SPEED_MAX 4.0

/* ---- Failures (fault ...) -------------------------------------------------------------------- */

/*
 * Most failures have the form `fault <system> <unit> <mode> [value]`; MCE channel failures `fault
 * mce <act> <lane> <failure> [value]` and processor failures `fault os <lane> <what> [value]`.
 */

/**
 * Position of the unit, lane or engine number in `fault <system> <unit> <mode> [value]`.
 *
 * Valid range 2 .. 2. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_FAULT_UNIT (CMD_ARG1)

/**
 * Position of the failure mode in `fault <system> <unit> <mode> [value]`.
 *
 * Valid range 3 .. 3. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_FAULT_MODE (CMD_FAULT_UNIT + 1)

/**
 * Position of the optional value in `fault <system> <unit> <mode> [value]`.
 *
 * Valid range 4 .. 4. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_FAULT_VALUE (CMD_FAULT_MODE + 1)

/**
 * Words of a failure command without its value, count.
 *
 * Valid range 4 .. 4 count. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_FAULT_WORDS (CMD_FAULT_VALUE)

/**
 * Words of a failure command with its value, count.
 *
 * Valid range 5 .. 5 count. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_FAULT_WORDS_VALUE (CMD_FAULT_VALUE + 1)

/**
 * Position of the lane in `fault mce <act> <lane> <failure> [value]`.
 *
 * Valid range 3 .. 3. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_MCE_LANE (CMD_FAULT_UNIT + 1)

/**
 * Position of the failure in `fault mce <act> <lane> <failure> [value]`.
 *
 * Valid range 4 .. 4. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_MCE_FAILURE (CMD_MCE_LANE + 1)

/**
 * Position of the optional value in `fault mce <act> <lane> <failure> [value]`.
 *
 * Valid range 5 .. 5. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_MCE_VALUE (CMD_MCE_FAILURE + 1)

/**
 * Words of an MCE failure command without its value, count.
 *
 * Valid range 5 .. 5 count. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_MCE_WORDS (CMD_MCE_VALUE)

/**
 * Words of an MCE failure command with its value, count.
 *
 * Valid range 6 .. 6 count. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_MCE_WORDS_VALUE (CMD_MCE_VALUE + 1)

/**
 * Words of "fault os <lane> overrun <us>" and "fault os <lane> stall <us>", count.
 *
 * Valid range 5 .. 5 count. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_FAULT_OS_TOKENS (CMD_FAULT_WORDS_VALUE)

/**
 * Position of the injection's name (trap, cpu, overrun, stall) in "fault os <lane> ...".
 *
 * Valid range 3 .. 3. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_FAULT_OS_WHAT (CMD_FAULT_MODE)

/**
 * Position of the value in "fault os <lane> <what> <value>".
 *
 * Valid range 4 .. 4. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_FAULT_OS_VALUE (CMD_FAULT_VALUE)

/**
 * Runaway of the forward servo command of "fault common ramp" when no rate is given, half strokes
 * per second, 1/s.
 *
 * slow enough for a crew to recognise it and select the backup (10 % of travel in 2 s). Valid range
 * -1.0 .. 1.0 1/s. Source: design: docs/design/backup-fcs.md section 7.
 */
#define CMD_COMMON_RAMP_DEF 0.05

/**
 * Largest runaway rate "fault common ramp" takes, 1/s.
 *
 * the rate limit of the actuators (2 strokes per second). Valid range 0.0 .. 10.0 1/s. Source:
 * design: docs/design/backup-fcs.md section 7.
 */
#define CMD_COMMON_RAMP_MAX 2.0

/**
 * Largest processor time (overrun) or real time (stall) injected, us.
 *
 * 1 s: twenty times the host frame deadline (AZOS_PORT_HOST_DEADLINE_US) and over a thousand times
 * the largest process budget (fcs_lane.c), short enough that the simulator stays responsive. Valid
 * range 1 .. 10000000 us. Source: analysis: 20 x AZOS_PORT_HOST_DEADLINE_US (50 ms); budgets of
 * fcs_lane.c. Status: imported.
 */
#define CMD_FAULT_OS_MAX_US 1000000

/**
 * Divisor of one second giving the length of an injected engine blow-out (1/5 s = 0.2 s of
 * simulation steps), 1/s.
 *
 * Size of an injected failure: a test setting. Valid range 1 .. 1000 1/s. Source: assumed. Status:
 * assumed.
 */
#define CMD_ENG_BLOWOUT_DIV 5u

/* ---- Weather (env ...) ----------------------------------------------------------------------- */

/**
 * Strongest mean wind (`env wind`), m/s.
 *
 * about 78 kt, above any wind a helicopter operates in. Valid range 0 .. inf m/s. Source: design.
 * Status: imported.
 */
#define CMD_WIND_MAX_MPS 40.0

/**
 * Largest wind shear exponent (`env shear`, power law from 10 m).
 *
 * 0.1 over water to 0.4 over cities; 0.5 for a strongly stable night layer. Valid range 0 .. 1.
 * Source: design. Status: imported.
 */
#define CMD_SHEAR_MAX 0.5

/**
 * Ratio of the heights compared in the shear message: wind at 100 m over the wind at the 10 m
 * reference height.
 *
 * Valid range 10 .. 10. Source: definition. Status: imported.
 */
#define CMD_SHEAR_RATIO 10.0

/**
 * Strongest gust peak (`env gust`), m/s.
 *
 * Valid range 0 .. inf m/s. Source: design. Status: imported.
 */
#define CMD_GUST_MAX_MPS 25.0

/**
 * Longest mean interval between gusts (`env gust`), s.
 *
 * Valid range 1 .. inf s. Source: design. Status: imported.
 */
#define CMD_GUST_PERIOD_MAX_S 120.0

/**
 * Lowest visibility (`env vis`), m.
 *
 * Valid range 1 .. inf m. Source: design. Status: imported.
 */
#define CMD_VIS_MIN_M 50.0

/**
 * Highest visibility (`env vis`), m.
 *
 * Valid range 1000 .. inf m. Source: design. Status: imported.
 */
#define CMD_VIS_MAX_M 50000.0

/**
 * Lowest cloud base above the field (`env cloud`), m.
 *
 * Valid range 0 .. inf m. Source: design. Status: imported.
 */
#define CMD_CLOUD_BASE_MIN_M 30.0

/**
 * Highest cloud base above the field (`env cloud`), m.
 *
 * Valid range 0 .. inf m. Source: design. Status: imported.
 */
#define CMD_CLOUD_BASE_MAX_M 6000.0

/**
 * Lowest outside air temperature at the field (`env temp`), degC.
 *
 * Valid range -inf .. 0 degC. Source: design. Status: imported.
 */
#define CMD_OAT_MIN_C (-50.0)

/**
 * Highest outside air temperature at the field (`env temp`), degC.
 *
 * Valid range 0 .. inf degC. Source: design. Status: imported.
 */
#define CMD_OAT_MAX_C 55.0

/**
 * Position of the distance in `env microburst ahead <distance m> [radius] [downdraft]`.
 *
 * Valid range 3 .. 3. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_MB_ARG_DIST (CMD_ARG2)

/**
 * Position of the first optional argument (the core radius) of `env microburst`.
 *
 * Valid range 4 .. 4. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_MB_OPTIONS (CMD_ARG3)

/**
 * Optional arguments of `env microburst`: core radius and peak downdraft, count.
 *
 * Valid range 2 .. 2 count. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_MB_OPTIONS_MAX 2

/**
 * Farthest microburst placed ahead (`env microburst ahead`), m.
 *
 * Valid range 0 .. inf m. Source: design. Status: imported.
 */
#define CMD_MB_DIST_MAX_M 20000.0

/**
 * Core radius of a microburst when none is given, m.
 *
 * typical microburst core: outflow under 4 km across. Valid range 100 .. 2000 m. Source: design.
 * Status: imported.
 */
#define CMD_MB_RADIUS_M 400.0

/**
 * Smallest microburst core radius, m.
 *
 * Valid range 1 .. inf m. Source: design. Status: imported.
 */
#define CMD_MB_RADIUS_MIN_M 100.0

/**
 * Largest microburst core radius, m.
 *
 * an outflow 4 km across, the size limit of a microburst. Valid range 1 .. inf m. Source: analysis:
 * Fujita (1985), a microburst is an outflow under 4 km across. Status: imported.
 */
#define CMD_MB_RADIUS_MAX_M 2000.0

/**
 * Peak downdraft of a microburst when none is given, m/s.
 *
 * Valid range 1 .. 25 m/s. Source: design. Status: imported.
 */
#define CMD_MB_SPEED_MPS 6.0

/**
 * Strongest microburst downdraft, m/s.
 *
 * Valid range 1 .. inf m/s. Source: design. Status: imported.
 */
#define CMD_MB_SPEED_MAX_MPS 25.0

/**
 * Degrees in a full turn, deg.
 *
 * Valid range 360 .. 360 deg. Source: definition. Status: imported.
 */
#define CMD_TURN_DEG 360.0

/**
 * Hours in a day, h.
 *
 * Valid range 24 .. 24 h. Source: definition. Status: imported.
 */
#define CMD_H_PER_DAY 24.0

/**
 * Minutes per hour, min/h.
 *
 * Valid range 60 .. 60 min/h. Source: definition. Status: imported.
 */
#define CMD_MIN_PER_H 60.0

/**
 * Percent in one, %.
 *
 * Valid range 100 .. 100 %. Source: definition. Status: imported.
 */
#define CMD_PCT 100.0

/**
 * Milliseconds per second, ms/s.
 *
 * Valid range 1000 .. 1000 ms/s. Source: definition. Status: imported.
 */
#define CMD_MS_PER_S 1000.0

/**
 * Metres per kilometre, m/km.
 *
 * Valid range 1000 .. 1000 m/km. Source: definition. Status: imported.
 */
#define CMD_M_PER_KM 1000.0

/**
 * Heights per million, for the terrain event, points/M.
 *
 * Valid range 1000000 .. 1000000 points/M. Source: definition. Status: assumed.
 */
#define CMD_POINTS_PER_M 1000000.0

/**
 * Height scale of the density altitude: sea-level temperature over the lapse rate, T0 / L = 288.15
 * K / 0.0065 K/m, m.
 *
 * Valid range 44330 .. 44331 m. Source: standard: ICAO Doc 7488/3, Manual of the ICAO Standard
 * Atmosphere (troposphere). Status: imported.
 */
#define CMD_DA_SCALE_M 44330.8

/**
 * Exponent of the density ratio in the density altitude: 1 / (g / (R L) - 1) = 1 / 4.25588.
 *
 * Valid range 0.2349 .. 0.235. Source: standard: ICAO Doc 7488/3, Manual of the ICAO Standard
 * Atmosphere (troposphere). Status: imported.
 */
#define CMD_DA_EXPONENT 0.234969

/**
 * Smallest density ratio used for the density altitude.
 *
 * a density ratio of 0.05 gives about 22 km by this formula, far above the aircraft. Valid range
 * 0.001 .. 1. Source: design. Status: imported.
 */
#define CMD_DA_SIGMA_MIN 0.05

/**
 * Size of the error text of a terrain grid that does not load, bytes.
 *
 * Valid range 64 .. 4096 bytes. Source: design. Status: imported.
 */
#define CMD_TERRAIN_ERR_TEXT 256

/**
 * Longest path of a terrain grid file, with its terminating NUL, bytes.
 *
 * Valid range 64 .. 4096 bytes. Source: design. Status: imported.
 */
#define CMD_TERRAIN_PATH 400

/**
 * Position of the first word of the name in `geo origin <lat> <lon> <elev m> [name]`.
 *
 * Valid range 5 .. 5. Source: definition: command syntax (sim/commands.h). Status: imported.
 */
#define CMD_GEO_NAME (CMD_ARG3 + 1)

/* ---- Weather presets (env preset <name>) ----------------------------------------------------- */

/*
 * Values a preset sets on top of the ISA, calm and clear weather of `env reset`; what a preset does
 * not name keeps its reset value. Wind from the given direction at 10 m, turbulence and cloud cover
 * 0 .. 1, shear the power-law exponent.
 */

/**
 * Preset breezy: wind direction (from), deg.
 *
 * Valid range 0 .. 360 deg. Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_BREEZY_WIND_FROM_DEG 270.0

/**
 * Preset breezy: mean wind speed, m/s.
 *
 * Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_BREEZY_WIND_MPS 8.0

/**
 * Preset breezy: turbulence.
 *
 * Valid range 0 .. 1. Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_BREEZY_TURB 0.15

/**
 * Preset breezy: shear exponent.
 *
 * the 1/7 power law of a neutral surface layer over open ground. Valid range 0 .. 1. Source:
 * design: a recognisable training condition. Status: imported.
 */
#define CMD_BREEZY_SHEAR 0.14

/**
 * Preset gusty: wind direction (from), deg.
 *
 * Valid range 0 .. 360 deg. Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_GUSTY_WIND_FROM_DEG 250.0

/**
 * Preset gusty: mean wind speed, m/s.
 *
 * Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_GUSTY_WIND_MPS 12.0

/**
 * Preset gusty: turbulence.
 *
 * Valid range 0 .. 1. Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_GUSTY_TURB 0.35

/**
 * Preset gusty: shear exponent.
 *
 * the 1/7 power law of a neutral surface layer over open ground. Valid range 0 .. 1. Source:
 * design: a recognisable training condition. Status: imported.
 */
#define CMD_GUSTY_SHEAR 0.14

/**
 * Preset gusty: gust peak, m/s.
 *
 * Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_GUSTY_GUST_MPS 8.0

/**
 * Preset gusty: mean interval between gusts, s.
 *
 * Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_GUSTY_GUST_PERIOD_S 6.0

/**
 * Preset gusty: cloud cover.
 *
 * Valid range 0 .. 1. Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_GUSTY_CLOUD_COVER 0.6

/**
 * Preset gusty: cloud base above the field, m.
 *
 * Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_GUSTY_CLOUD_BASE_M 900.0

/**
 * Preset storm: wind direction (from), deg.
 *
 * Valid range 0 .. 360 deg. Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_STORM_WIND_FROM_DEG 230.0

/**
 * Preset storm: mean wind speed, m/s.
 *
 * Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_STORM_WIND_MPS 16.0

/**
 * Preset storm: turbulence.
 *
 * Valid range 0 .. 1. Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_STORM_TURB 0.6

/**
 * Preset storm: shear exponent.
 *
 * Valid range 0 .. 1. Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_STORM_SHEAR 0.16

/**
 * Preset storm: gust peak, m/s.
 *
 * Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_STORM_GUST_MPS 10.0

/**
 * Preset storm: mean interval between gusts, s.
 *
 * Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_STORM_GUST_PERIOD_S 5.0

/**
 * Preset storm: visibility, m.
 *
 * Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_STORM_VIS_M 3000.0

/**
 * Preset storm: cloud base above the field, m.
 *
 * Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_STORM_CLOUD_BASE_M 400.0

/**
 * Preset storm: cloud cover.
 *
 * Valid range 0 .. 1. Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_STORM_CLOUD_COVER 0.95

/**
 * Preset storm: rain (0 .. 1).
 *
 * Valid range 0 .. 1. Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_STORM_RAIN 0.8

/**
 * Preset storm: local time, h.
 *
 * Valid range 0 .. 24 h. Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_STORM_HOUR 17.0

/**
 * Preset hot_high: outside air temperature at the field, degC.
 *
 * Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_HOT_HIGH_OAT_C 30.0

/**
 * Preset hot_high: field elevation, m.
 *
 * Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_HOT_HIGH_ELEV_M 2000.0

/**
 * Preset hot_high: wind direction (from), deg.
 *
 * Valid range 0 .. 360 deg. Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_HOT_HIGH_WIND_FROM_DEG 200.0

/**
 * Preset hot_high: mean wind speed, m/s.
 *
 * Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_HOT_HIGH_WIND_MPS 3.0

/**
 * Preset fog: visibility, m.
 *
 * Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_FOG_VIS_M 400.0

/**
 * Preset fog: cloud base above the field, m.
 *
 * Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_FOG_CLOUD_BASE_M 120.0

/**
 * Preset fog: outside air temperature at the field, degC.
 *
 * Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_FOG_OAT_C 8.0

/**
 * Preset fog: wind direction (from), deg.
 *
 * Valid range 0 .. 360 deg. Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_FOG_WIND_FROM_DEG 90.0

/**
 * Preset fog: mean wind speed, m/s.
 *
 * Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_FOG_WIND_MPS 2.0

/**
 * Preset fog: local time, h.
 *
 * Valid range 0 .. 24 h. Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_FOG_HOUR 8.0

/**
 * Preset night: local time, h.
 *
 * Valid range 0 .. 24 h. Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_NIGHT_HOUR 22.5

/**
 * Preset night: outside air temperature at the field, degC.
 *
 * Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_NIGHT_OAT_C 10.0

/**
 * Preset night: cloud cover.
 *
 * Valid range 0 .. 1. Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_NIGHT_CLOUD_COVER 0.1

/**
 * Preset cold: outside air temperature at the field, degC.
 *
 * Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_COLD_OAT_C (-25.0)

/**
 * Preset cold: wind direction (from), deg.
 *
 * Valid range 0 .. 360 deg. Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_COLD_WIND_FROM_DEG 340.0

/**
 * Preset cold: mean wind speed, m/s.
 *
 * Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_COLD_WIND_MPS 6.0

/**
 * Preset cold: cloud cover.
 *
 * Valid range 0 .. 1. Source: design: a recognisable training condition. Status: imported.
 */
#define CMD_COLD_CLOUD_COVER 0.3

/**
 * Rotor speed above which the aircraft on the ground is put back with its rotor turning after new
 * terrain is loaded, %.
 *
 * Valid range 1.0 .. 99.0 %. Source: design: mission-planning.md section 5.
 */
#define CMD_ROTOR_RUN_NR 50.0

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((CMD_LINE_MAX) >= 64) && ((CMD_LINE_MAX) <= 65536), prm_CMD_LINE_MAX);
AZOS_STATIC_ASSERT(((CMD_TOKENS_MAX) >= 8) && ((CMD_TOKENS_MAX) <= 256), prm_CMD_TOKENS_MAX);
AZOS_STATIC_ASSERT(((CMD_ARG1) >= 2) && ((CMD_ARG1) <= 2), prm_CMD_ARG1);
AZOS_STATIC_ASSERT(((CMD_ARG2) >= 3) && ((CMD_ARG2) <= 3), prm_CMD_ARG2);
AZOS_STATIC_ASSERT(((CMD_ARG3) >= 4) && ((CMD_ARG3) <= 4), prm_CMD_ARG3);
AZOS_STATIC_ASSERT(((CMD_WORDS_NOARG) >= 2) && ((CMD_WORDS_NOARG) <= 2), prm_CMD_WORDS_NOARG);
AZOS_STATIC_ASSERT(((CMD_WORDS_1ARG) >= 3) && ((CMD_WORDS_1ARG) <= 3), prm_CMD_WORDS_1ARG);
AZOS_STATIC_ASSERT(((CMD_WORDS_2ARG) >= 4) && ((CMD_WORDS_2ARG) <= 4), prm_CMD_WORDS_2ARG);
AZOS_STATIC_ASSERT(((CMD_WORDS_3ARG) >= 5) && ((CMD_WORDS_3ARG) <= 5), prm_CMD_WORDS_3ARG);
AZOS_STATIC_ASSERT(((CMD_TIME_TEXT) >= 8) && ((CMD_TIME_TEXT) <= 64), prm_CMD_TIME_TEXT);
AZOS_STATIC_ASSERT(((CMD_AT_COMMAND) >= 2) && ((CMD_AT_COMMAND) <= 2), prm_CMD_AT_COMMAND);
AZOS_STATIC_ASSERT(((CMD_AT_WORDS_MIN) >= 3) && ((CMD_AT_WORDS_MIN) <= 3), prm_CMD_AT_WORDS_MIN);
AZOS_STATIC_ASSERT(((CMD_ENG_NAME_DIGIT) >= 3) && ((CMD_ENG_NAME_DIGIT) <= 3), prm_CMD_ENG_NAME_DIGIT);
AZOS_STATIC_ASSERT(((CMD_IN_LON) >= 1) && ((CMD_IN_LON) <= 1), prm_CMD_IN_LON);
AZOS_STATIC_ASSERT(((CMD_IN_LAT) >= 2) && ((CMD_IN_LAT) <= 2), prm_CMD_IN_LAT);
AZOS_STATIC_ASSERT(((CMD_IN_COLL) >= 3) && ((CMD_IN_COLL) <= 3), prm_CMD_IN_COLL);
AZOS_STATIC_ASSERT(((CMD_IN_PED) >= 4) && ((CMD_IN_PED) <= 4), prm_CMD_IN_PED);
AZOS_STATIC_ASSERT(((CMD_IN_WORDS) >= 5) && ((CMD_IN_WORDS) <= 5), prm_CMD_IN_WORDS);
AZOS_STATIC_ASSERT(((CMD_FAULT_UNIT) >= 2) && ((CMD_FAULT_UNIT) <= 2), prm_CMD_FAULT_UNIT);
AZOS_STATIC_ASSERT(((CMD_FAULT_MODE) >= 3) && ((CMD_FAULT_MODE) <= 3), prm_CMD_FAULT_MODE);
AZOS_STATIC_ASSERT(((CMD_FAULT_VALUE) >= 4) && ((CMD_FAULT_VALUE) <= 4), prm_CMD_FAULT_VALUE);
AZOS_STATIC_ASSERT(((CMD_FAULT_WORDS) >= 4) && ((CMD_FAULT_WORDS) <= 4), prm_CMD_FAULT_WORDS);
AZOS_STATIC_ASSERT(((CMD_FAULT_WORDS_VALUE) >= 5) && ((CMD_FAULT_WORDS_VALUE) <= 5), prm_CMD_FAULT_WORDS_VALUE);
AZOS_STATIC_ASSERT(((CMD_MCE_LANE) >= 3) && ((CMD_MCE_LANE) <= 3), prm_CMD_MCE_LANE);
AZOS_STATIC_ASSERT(((CMD_MCE_FAILURE) >= 4) && ((CMD_MCE_FAILURE) <= 4), prm_CMD_MCE_FAILURE);
AZOS_STATIC_ASSERT(((CMD_MCE_VALUE) >= 5) && ((CMD_MCE_VALUE) <= 5), prm_CMD_MCE_VALUE);
AZOS_STATIC_ASSERT(((CMD_MCE_WORDS) >= 5) && ((CMD_MCE_WORDS) <= 5), prm_CMD_MCE_WORDS);
AZOS_STATIC_ASSERT(((CMD_MCE_WORDS_VALUE) >= 6) && ((CMD_MCE_WORDS_VALUE) <= 6), prm_CMD_MCE_WORDS_VALUE);
AZOS_STATIC_ASSERT(((CMD_FAULT_OS_TOKENS) >= 5) && ((CMD_FAULT_OS_TOKENS) <= 5), prm_CMD_FAULT_OS_TOKENS);
AZOS_STATIC_ASSERT(((CMD_FAULT_OS_WHAT) >= 3) && ((CMD_FAULT_OS_WHAT) <= 3), prm_CMD_FAULT_OS_WHAT);
AZOS_STATIC_ASSERT(((CMD_FAULT_OS_VALUE) >= 4) && ((CMD_FAULT_OS_VALUE) <= 4), prm_CMD_FAULT_OS_VALUE);
AZOS_STATIC_ASSERT(((CMD_FAULT_OS_MAX_US) >= 1) && ((CMD_FAULT_OS_MAX_US) <= 10000000), prm_CMD_FAULT_OS_MAX_US);
AZOS_STATIC_ASSERT(((CMD_ENG_BLOWOUT_DIV) >= 1u) && ((CMD_ENG_BLOWOUT_DIV) <= 1000u), prm_CMD_ENG_BLOWOUT_DIV);
AZOS_STATIC_ASSERT(((CMD_MB_ARG_DIST) >= 3) && ((CMD_MB_ARG_DIST) <= 3), prm_CMD_MB_ARG_DIST);
AZOS_STATIC_ASSERT(((CMD_MB_OPTIONS) >= 4) && ((CMD_MB_OPTIONS) <= 4), prm_CMD_MB_OPTIONS);
AZOS_STATIC_ASSERT(((CMD_MB_OPTIONS_MAX) >= 2) && ((CMD_MB_OPTIONS_MAX) <= 2), prm_CMD_MB_OPTIONS_MAX);
AZOS_STATIC_ASSERT(((CMD_TERRAIN_ERR_TEXT) >= 64) && ((CMD_TERRAIN_ERR_TEXT) <= 4096), prm_CMD_TERRAIN_ERR_TEXT);
AZOS_STATIC_ASSERT(((CMD_TERRAIN_PATH) >= 64) && ((CMD_TERRAIN_PATH) <= 4096), prm_CMD_TERRAIN_PATH);
AZOS_STATIC_ASSERT(((CMD_GEO_NAME) >= 5) && ((CMD_GEO_NAME) <= 5), prm_CMD_GEO_NAME);

#endif /* COMMANDS_PARAMS_H */
