/**
 * @file commands_params.h
 * @brief Parameters of the simulator's text commands (commands.c), with units.
 */
#ifndef COMMANDS_PARAMS_H
#define COMMANDS_PARAMS_H

/** Tokens of "fault os <lane> overrun <us>" and "fault os <lane> stall <us>". */
#define CMD_FAULT_OS_TOKENS 5
/** Index of the injection's name (trap, cpu, overrun, stall) in "fault os <lane> ...". */
#define CMD_FAULT_OS_WHAT 3
/** Index of the value token in "fault os <lane> <what> <value>". */
#define CMD_FAULT_OS_VALUE 4
/**
 * Largest processor time (overrun) or real time (stall) injected, us: 1 s, twenty times the host
 * frame deadline (AZOS_PORT_HOST_DEADLINE_US) and over a thousand times the largest process
 * budget (fcs_lane.c), short enough that the simulator stays responsive.
 */
#define CMD_FAULT_OS_MAX_US 1000000

#endif /* COMMANDS_PARAMS_H */
