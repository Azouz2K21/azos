/* GENERATED from params/sim_commands.ini by tools/gen_params.py - do not edit. */
/**
 * @file commands_params.h
 * @brief Parameters of the simulator's text commands (commands.c), with units.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_commands.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef COMMANDS_PARAMS_H
#define COMMANDS_PARAMS_H

/**
 * Tokens of "fault os <lane> overrun <us>" and "fault os <lane> stall <us>".
 *
 * Source: assumed. Status: assumed.
 */
#define CMD_FAULT_OS_TOKENS 5

/**
 * Index of the injection's name (trap, cpu, overrun, stall) in "fault os <lane> ...".
 *
 * Source: assumed. Status: assumed.
 */
#define CMD_FAULT_OS_WHAT 3

/**
 * Index of the value token in "fault os <lane> <what> <value>".
 *
 * Source: assumed. Status: assumed.
 */
#define CMD_FAULT_OS_VALUE 4

/**
 * Largest processor time (overrun) or real time (stall) injected, us: 1 s, twenty times the host
 * frame deadline (AZOS_PORT_HOST_DEADLINE_US) and over a thousand times the largest process budget
 * (fcs_lane.c), short enough that the simulator stays responsive, us.
 *
 * Source: analysis: and over a thousand times the largest process budget. Status: imported.
 */
#define CMD_FAULT_OS_MAX_US 1000000

#endif /* COMMANDS_PARAMS_H */
