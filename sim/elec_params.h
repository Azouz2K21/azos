/* GENERATED from params/sim_elec.ini by tools/gen_params.py - do not edit. */
/**
 * @file elec_params.h
 * @brief Constants of the simulator's electrical power system model (sim/elec.c). Not airborne
 *        software.
 *
 * The model is a 28 V DC system of the H135 / EC135 class: two engine-driven starter-generators,
 * one battery, DC BUS 1 and DC BUS 2 tied through the battery bus by two bus tie contactors, an
 * essential bus fed through diodes, and two shed buses. The architecture follows the public
 * description of the EC135 T2+ in AAIB Aircraft Accident Report 3/2015 (G-SPAO), sections
 * 1.11.4.2, 1.11.4.3 and 2.1.6: two engine-driven generators, a battery that supplies the aircraft when
 * both generators are off line (BAT DISCH), shed buses that are disconnected automatically when
 * both generators are lost and restored by the guarded SHED BUS switch (NORM / EMERG). No public
 * document gives the ratings, resistances, protection settings or loads: every such value is
 * assumed, of the order of the class of equipment, and marked so. Design note:
 * docs/design/electrical-power.md.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_elec.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_ELEC_PARAMS_H
#define SIM_ELEC_PARAMS_H

#include "phys_params.h"
#include "azos/azos_types.h"

/* ---- Units and solver ------------------------------------------------------------------------ */

/**
 * Seconds per hour, s/h.
 *
 * SI definition. Valid range 3600.0 .. 3600.0 s/h. Source: definition.
 */
#define ELEC_S_PER_H 3600.0

/**
 * Percent of a ratio of 1, %.
 *
 * definition of percent. Valid range 100.0 .. 100.0 %. Source: definition.
 */
#define ELEC_PCT 100.0

/**
 * Milliseconds per second, ms/s.
 *
 * SI definition. Valid range 1000.0 .. 1000.0 ms/s. Source: definition.
 */
#define ELEC_MS_PER_S 1000.0

/**
 * Minutes per hour, min/h.
 *
 * SI definition. Valid range 60.0 .. 60.0 min/h. Source: definition.
 */
#define ELEC_MIN_PER_H 60.0

/**
 * Most solutions of the network per step while the diodes and the source limits settle, count.
 *
 * four diode and five source states can change; they settle in two or three solutions in every unit
 * test case. Valid range 1 .. 64 count. Source: design: docs/design/electrical-power.md section 3.
 */
#define ELEC_SOLVE_ITERS 8

/**
 * Leak conductance of every bus to ground, S.
 *
 * keeps the conductance matrix regular for a bus with nothing connected; 1 megohm draws 28 uA.
 * Valid range 0.0 .. 1.0 S. Source: design: docs/design/electrical-power.md section 3.
 */
#define ELEC_G_LEAK 1.0e-6

/**
 * Nominal system voltage, V.
 *
 * 28 V DC system; the load currents below are at this voltage. Valid range 0.0 .. 40.0 V. Source:
 * standard: MIL-STD-704F 28 V DC system.
 */
#define ELEC_V_NOM 28.0

/* ---- Generators ------------------------------------------------------------------------------ */

/**
 * Regulated generator voltage, V.
 *
 * the regulation point of a 28 V DC generator control unit. Valid range 22.0 .. 29.0 V. Source:
 * standard: MIL-STD-704F 28 V DC normal steady state 22 to 29 V.
 */
#define ELEC_GEN_V 28.0

/**
 * Generator and feeder resistance, ohm.
 *
 * 0.64 V of droop at the rated current; no generator data. Valid range 0.0 .. 1.0 ohm. Source:
 * assumed. Status: assumed.
 */
#define ELEC_GEN_R 0.004

/**
 * Rated generator current, A.
 *
 * class figure for the starter-generator of a light twin; not in a public data sheet. Valid range
 * 0.0 .. 1000.0 A. Source: assumed. Status: assumed.
 */
#define ELEC_GEN_I_RATED 160.0

/**
 * Generator current limit, A.
 *
 * 1.5 times the rated current: the generator control unit limits the field into a fault. Valid
 * range 0.0 .. 2000.0 A. Source: assumed. Status: assumed.
 */
#define ELEC_GEN_I_LIMIT 240.0

/**
 * Gas-generator speed above which a generator can come on line, %.
 *
 * below ground idle (about 70 %), above the end of the starter phase; no engine installation data.
 * Valid range 0.0 .. 110.0 %. Source: assumed. Status: assumed.
 */
#define ELEC_GEN_CUTIN_N1 50.0

/**
 * Gas-generator speed below which a generator drops off line, %.
 *
 * 5 % of hysteresis below the cut-in speed. Valid range 0.0 .. 110.0 %. Source: assumed. Status:
 * assumed.
 */
#define ELEC_GEN_CUTOUT_N1 45.0

/**
 * Time in current limit with its bus below ELEC_UV_V after which a generator contactor trips, s.
 *
 * longer than the bus tie stages (0.02 and 0.05 s) so that a fault on another bus is isolated
 * first. Valid range 0.0 .. 10.0 s. Source: assumed. Status: assumed.
 */
#define ELEC_GEN_TRIP_S 0.1

/* ---- Battery and external power -------------------------------------------------------------- */

/**
 * Battery capacity, Ah.
 *
 * class figure of a 24 V nickel-cadmium aircraft battery; not in a public data sheet. Valid range
 * 1.0 .. 200.0 Ah. Source: assumed. Status: assumed.
 */
#define ELEC_BAT_CAP_AH 40.0

/**
 * Open-circuit voltage at full charge, V.
 *
 * 20 nickel-cadmium cells at 1.28 V. Valid range 0.0 .. 40.0 V. Source: assumed. Status: assumed.
 */
#define ELEC_BAT_V_FULL 25.6

/**
 * Open-circuit voltage at the knee of the discharge curve, V.
 *
 * 1.18 V per cell: the flat part of a nickel-cadmium discharge ends there. Valid range 0.0 .. 40.0
 * V. Source: assumed. Status: assumed.
 */
#define ELEC_BAT_V_KNEE 23.6

/**
 * State of charge at the knee.
 *
 * the last 10 % of the charge is taken as not usable. Valid range 0.01 .. 0.99. Source: assumed.
 * Status: assumed.
 */
#define ELEC_BAT_SOC_KNEE 0.1

/**
 * Open-circuit voltage when empty, V.
 *
 * 0.9 V per cell; below the knee the voltage falls linearly to it. Valid range 0.0 .. 40.0 V.
 * Source: assumed. Status: assumed.
 */
#define ELEC_BAT_V_EMPTY 18.0

/**
 * Battery internal resistance, ohm.
 *
 * 1.6 V of drop at 80 A; no battery data. Valid range 0.0 .. 1.0 ohm. Source: assumed. Status:
 * assumed.
 */
#define ELEC_BAT_R 0.02

/**
 * Largest charging current, A.
 *
 * one hour rate; the charge current is limited so that a flat battery does not overload a
 * generator. Valid range 0.0 .. 1000.0 A. Source: assumed. Status: assumed.
 */
#define ELEC_BAT_CHARGE_MAX_A 40.0

/**
 * Charge missing below which the charging current tapers: the limit is ELEC_BAT_CHARGE_MAX_A times
 * (1 - state of charge) / ELEC_BAT_TAPER, at most ELEC_BAT_CHARGE_MAX_A.
 *
 * a battery charged at constant voltage takes less and less current over its last 20 %; no battery
 * data. Valid range 0.01 .. 1.0. Source: assumed. Status: assumed.
 */
#define ELEC_BAT_TAPER 0.2

/**
 * Charge efficiency.
 *
 * ampere-hour efficiency of a nickel-cadmium battery, typical. Valid range 0.1 .. 1.0. Source:
 * assumed. Status: assumed.
 */
#define ELEC_BAT_CHARGE_EFF 0.9

/**
 * State of charge at a simulator start.
 *
 * a battery kept charged, after an engine start. Valid range 0.0 .. 1.0. Source: assumed. Status:
 * assumed.
 */
#define ELEC_BAT_SOC_START 0.95

/**
 * Battery discharge current that trips the battery contactor, A.
 *
 * above any load or engine start, below the current into a bus fault (about 900 A). Valid range 0.0
 * .. 5000.0 A. Source: assumed. Status: assumed.
 */
#define ELEC_BAT_TRIP_A 500.0

/**
 * Time above ELEC_BAT_TRIP_A before the battery contactor trips, s.
 *
 * longer than the first bus tie stage (0.02 s plus the contactor) so that a fault on DC BUS 1 or 2
 * is isolated with the battery kept. Valid range 0.0 .. 10.0 s. Source: assumed. Status: assumed.
 */
#define ELEC_BAT_TRIP_S 0.06

/**
 * External power unit voltage, V.
 *
 * a 28 V DC ground power unit. Valid range 0.0 .. 40.0 V. Source: standard: MIL-STD-704F 28 V DC
 * system.
 */
#define ELEC_EPU_V 28.0

/**
 * External power unit and cable resistance, ohm.
 *
 * no data; a stiff source. Valid range 0.0 .. 1.0 ohm. Source: assumed. Status: assumed.
 */
#define ELEC_EPU_R 0.005

/* ---- Network --------------------------------------------------------------------------------- */

/**
 * Resistance of a bus tie contactor and its cables, ohm.
 *
 * no data; 0.2 V at 100 A. Valid range 0.0 .. 1.0 ohm. Source: assumed. Status: assumed.
 */
#define ELEC_R_TIE 0.002

/**
 * Resistance of an essential bus feeder (diode slope and cable), ohm.
 *
 * no data; 0.3 V at 30 A. Valid range 0.0 .. 1.0 ohm. Source: assumed. Status: assumed.
 */
#define ELEC_R_FEED 0.01

/**
 * Forward drop of a feeder diode, V.
 *
 * Schottky power diode, typical. Valid range 0.0 .. 2.0 V. Source: assumed. Status: assumed.
 */
#define ELEC_V_DIODE 0.4

/**
 * Resistance of an injected bus short to ground, ohm.
 *
 * a hard fault: every source connected goes into its limit. Valid range 0.0001 .. 10.0 ohm. Source:
 * design: fault injection, docs/design/electrical-power.md section 6.
 */
#define ELEC_R_SHORT 0.005

/* ---- Protection ------------------------------------------------------------------------------ */

/**
 * Bus voltage below which a bus is taken as collapsed, V.
 *
 * the abnormal steady-state lower limit of a 28 V DC system is 20 V; 16 V is well below any normal
 * or abnormal operation. Valid range 0.0 .. 28.0 V. Source: standard: MIL-STD-704F 28 V DC abnormal
 * limits, with margin.
 */
#define ELEC_UV_V 16.0

/**
 * Bus tie current that trips the tie (first stage), A.
 *
 * above the current limit of one generator (240 A), so that only the tie next to a fault on DC BUS
 * 1 or 2 carries more (generator plus battery, about 1000 A). Valid range 0.0 .. 5000.0 A. Source:
 * assumed. Status: assumed.
 */
#define ELEC_TIE_TRIP_A 400.0

/**
 * Time above ELEC_TIE_TRIP_A before a bus tie trips, s.
 *
 * fast enough for the other buses to recover well inside the hold-up time of the computers. Valid
 * range 0.0 .. 10.0 s. Source: assumed. Status: assumed.
 */
#define ELEC_TIE_TRIP_S 0.02

/**
 * Time with a tied bus below ELEC_UV_V and a source in its limit before the bus ties open (second
 * stage), s.
 *
 * separates the system when the first stage has not found the fault (a fault on the battery bus).
 * Valid range 0.0 .. 10.0 s. Source: assumed. Status: assumed.
 */
#define ELEC_TIE_UV_TRIP_S 0.05

/**
 * Essential bus feeder current that trips the feeder, A.
 *
 * three times the essential bus load. Valid range 0.0 .. 5000.0 A. Source: assumed. Status:
 * assumed.
 */
#define ELEC_FEED_TRIP_A 100.0

/**
 * Time above ELEC_FEED_TRIP_A before a feeder trips, s.
 *
 * as the first bus tie stage. Valid range 0.0 .. 10.0 s. Source: assumed. Status: assumed.
 */
#define ELEC_FEED_TRIP_S 0.02

/**
 * Time a contactor takes to open or close, s.
 *
 * typical of a 28 V power contactor. Valid range 0.0 .. 1.0 s. Source: assumed. Status: assumed.
 */
#define ELEC_CONTACTOR_S 0.01

/* ---- Power supplies of the consumers --------------------------------------------------------- */

/**
 * Input voltage below which a power supply runs on its hold-up energy, V.
 *
 * equal to ELEC_UV_V; the flight computers use the same value (PWR_INT_V). Valid range 0.0 .. 28.0
 * V. Source: assumed. Status: assumed.
 */
#define ELEC_PSU_MIN_V 16.0

/**
 * Input voltage needed to start a power supply, V.
 *
 * the emergency steady-state lower limit of a 28 V DC system. Valid range 0.0 .. 28.0 V. Source:
 * standard: MIL-STD-704F 28 V DC emergency steady state 18 to 29 V.
 */
#define ELEC_PSU_START_V 18.0

/**
 * Time the input must stay above ELEC_PSU_START_V before a power supply starts, s.
 *
 * soft start; no data. Valid range 0.0 .. 10.0 s. Source: assumed. Status: assumed.
 */
#define ELEC_PSU_START_S 0.02

/**
 * Hold-up time of a flight computer lane (computer, its sensor set and the logic of its MCE
 * channels), s.
 *
 * of the order of the 200 ms power interruption of RTCA DO-160G section 16 (category A equipment);
 * the flight software parameter PWR_HOLDUP_MS is this value. Valid range 0.0 .. 10.0 s. Source:
 * assumed. Status: assumed.
 */
#define ELEC_FCC_HOLDUP_S 0.2

/**
 * Hold-up time of a display, s.
 *
 * of the order of the 50 ms power interruption of RTCA DO-160G section 16 (category B equipment).
 * Valid range 0.0 .. 10.0 s. Source: assumed. Status: assumed.
 */
#define ELEC_DISP_HOLDUP_S 0.05

/**
 * Time to recharge an empty hold-up reservoir, s.
 *
 * no data. Valid range 0.01 .. 60.0 s. Source: assumed. Status: assumed.
 */
#define ELEC_PSU_RECHARGE_S 1.0

/* ---- Loads at 28 V --------------------------------------------------------------------------- */

/**
 * One flight computer lane with its sensor set and its four MCE channels, A.
 *
 * computer 70 W, sensors 60 W, MCE channels 95 W on average; no equipment data. Valid range 0.0 ..
 * 100.0 A. Source: assumed. Status: assumed.
 */
#define ELEC_LOAD_LANE_A 8.0

/**
 * Backup control unit with its rate gyros and inceptor sensors, A.
 *
 * a small computer and two sensor sets; no equipment data. Valid range 0.0 .. 100.0 A. Source:
 * assumed. Status: assumed.
 */
#define ELEC_LOAD_BCU_A 4.0

/**
 * Primary flight display, A.
 *
 * class figure of a 6 by 8 inch display. Valid range 0.0 .. 100.0 A. Source: assumed. Status:
 * assumed.
 */
#define ELEC_LOAD_PFD_A 3.0

/**
 * Navigation display, A.
 *
 * as the primary flight display. Valid range 0.0 .. 100.0 A. Source: assumed. Status: assumed.
 */
#define ELEC_LOAD_ND_A 3.0

/**
 * Engine and vehicle display, A.
 *
 * as the primary flight display. Valid range 0.0 .. 100.0 A. Source: assumed. Status: assumed.
 */
#define ELEC_LOAD_ENG_A 3.0

/**
 * Caution and advisory display, A.
 *
 * a smaller display. Valid range 0.0 .. 100.0 A. Source: assumed. Status: assumed.
 */
#define ELEC_LOAD_CAS_A 2.0

/**
 * Standby instrument, A.
 *
 * class figure. Valid range 0.0 .. 100.0 A. Source: assumed. Status: assumed.
 */
#define ELEC_LOAD_STBY_A 1.0

/**
 * Other essential loads: radios, audio, engine control units, warning unit, A.
 *
 * no load analysis; a round figure. Valid range 0.0 .. 200.0 A. Source: assumed. Status: assumed.
 */
#define ELEC_LOAD_ESS_A 12.0

/**
 * Other loads of DC BUS 1 or of DC BUS 2: fuel pumps, probe heating, lights, A.
 *
 * no load analysis; a round figure. Valid range 0.0 .. 200.0 A. Source: assumed. Status: assumed.
 */
#define ELEC_LOAD_MAIN_A 16.0

/**
 * Loads of one shed bus: cabin, mission equipment, landing light, A.
 *
 * no load analysis; a round figure. Valid range 0.0 .. 200.0 A. Source: assumed. Status: assumed.
 */
#define ELEC_LOAD_SHED_A 25.0

/* ---- Fault injection and commands ------------------------------------------------------------ */

/**
 * Longest injected power interrupt, ms.
 *
 * one minute: a longer loss is a bus failure. Valid range 1.0 .. 600000.0 ms. Source: design: fault
 * injection.
 */
#define ELEC_INTR_MAX_MS 60000.0

/**
 * Largest state of charge the "elec soc" command takes, %.
 *
 * a full battery. Valid range 0.0 .. 100.0 %. Source: definition.
 */
#define ELEC_SOC_CMD_MAX 100.0

/**
 * Words of "elec sw <switch> <position>", count.
 *
 * command syntax, docs/icd/ground-station-protocol.md. Valid range 4 .. 4 count. Source: icd:
 * docs/icd/ground-station-protocol.md.
 */
#define ELEC_CMD_WORDS_SW 4

/**
 * Words of "fault elec <unit> <n> <mode>", count.
 *
 * command syntax, docs/icd/ground-station-protocol.md. Valid range 5 .. 5 count. Source: icd:
 * docs/icd/ground-station-protocol.md.
 */
#define ELEC_CMD_WORDS_FAULT 5

/**
 * Word of the unit in "fault elec <unit> <n> <mode>" and of the sub-command in "elec <sub> ...".
 *
 * command syntax. Valid range 2 .. 2. Source: icd: docs/icd/ground-station-protocol.md.
 */
#define ELEC_CMD_UNIT 2

/**
 * Word of the unit number or name.
 *
 * command syntax. Valid range 3 .. 3. Source: icd: docs/icd/ground-station-protocol.md.
 */
#define ELEC_CMD_WHICH 3

/**
 * Word of the failure mode or value.
 *
 * command syntax. Valid range 4 .. 4. Source: icd: docs/icd/ground-station-protocol.md.
 */
#define ELEC_CMD_MODE 4

/**
 * Words of "elec soc <percent>" and "elec reset" plus one, count.
 *
 * command syntax. Valid range 3 .. 3 count. Source: icd: docs/icd/ground-station-protocol.md.
 */
#define ELEC_CMD_WORDS_SOC 3

/**
 * Longest name of a bus, contactor or consumer with its terminator, bytes.
 *
 * the names of sim/elec.c. Valid range 8 .. 64 bytes. Source: design.
 */
#define ELEC_NAME_LEN 16

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((ELEC_SOLVE_ITERS) >= 1) && ((ELEC_SOLVE_ITERS) <= 64), prm_ELEC_SOLVE_ITERS);
AZOS_STATIC_ASSERT(((ELEC_CMD_WORDS_SW) >= 4) && ((ELEC_CMD_WORDS_SW) <= 4), prm_ELEC_CMD_WORDS_SW);
AZOS_STATIC_ASSERT(((ELEC_CMD_WORDS_FAULT) >= 5) && ((ELEC_CMD_WORDS_FAULT) <= 5), prm_ELEC_CMD_WORDS_FAULT);
AZOS_STATIC_ASSERT(((ELEC_CMD_UNIT) >= 2) && ((ELEC_CMD_UNIT) <= 2), prm_ELEC_CMD_UNIT);
AZOS_STATIC_ASSERT(((ELEC_CMD_WHICH) >= 3) && ((ELEC_CMD_WHICH) <= 3), prm_ELEC_CMD_WHICH);
AZOS_STATIC_ASSERT(((ELEC_CMD_MODE) >= 4) && ((ELEC_CMD_MODE) <= 4), prm_ELEC_CMD_MODE);
AZOS_STATIC_ASSERT(((ELEC_CMD_WORDS_SOC) >= 3) && ((ELEC_CMD_WORDS_SOC) <= 3), prm_ELEC_CMD_WORDS_SOC);
AZOS_STATIC_ASSERT(((ELEC_NAME_LEN) >= 8) && ((ELEC_NAME_LEN) <= 64), prm_ELEC_NAME_LEN);

#endif /* SIM_ELEC_PARAMS_H */
