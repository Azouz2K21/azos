/* GENERATED from params/port_host.ini by tools/gen_params.py - do not edit. */
/**
 * @file azos_port_host_params.h
 * @brief Parameters of the host processor port (azos_port_host.c), with units and sources.
 *        Requirements HLR-AZOS-071 to HLR-AZOS-073.
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/port_host.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-PORT-HOST-001 azos_port_host_params.h shall define each parameter of
 *      params/port_host.ini with the value and type written there, and the compilation shall stop
 *      when an integer parameter is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef AZOS_PORT_HOST_PARAMS_H
#define AZOS_PORT_HOST_PARAMS_H

#include "azos/azos_limits.h"

/**
 * Microseconds per second.
 *
 * Source: definition: SI prefix micro. Status: imported.
 */
#define AZOS_PORT_HOST_US_PER_S 1000000u

/**
 * Microseconds per millisecond.
 *
 * Source: definition: SI prefixes micro and milli. Status: imported.
 */
#define AZOS_PORT_HOST_US_PER_MS 1000u

/**
 * Nanoseconds per microsecond.
 *
 * Source: definition: SI prefixes nano and micro. Status: imported.
 */
#define AZOS_PORT_HOST_NS_PER_US 1000u

/**
 * Frame deadline of the host port, us: two major frames (50 ms), us.
 *
 * The simulator's backplane runs the lanes in real time by catching up in bursts, and drops
 * simulated time when it falls further behind than this (sim/sitl_main.c), so a tick whose work
 * takes longer in real time than this deadline makes the lanes miss real time. Shorter delays, such
 * as the host giving the processor to another program for a scheduling quantum (15.6 ms on
 * Windows), are caught up without loss. Source: assumed. Status: assumed.
 */
#define AZOS_PORT_HOST_DEADLINE_US (2u * AZOS_MAJOR_US)

/**
 * Windows execution clock: number of calibration runs of the thread cycle counter against the
 * performance counter.
 *
 * The largest rate seen is kept, because a run in which the host takes the processor away counts
 * fewer cycles, never more. Source: assumed. Status: assumed.
 */
#define AZOS_PORT_HOST_CAL_RUNS 5u

/**
 * Real time of one calibration run, us.
 *
 * 2 ms: 0.05 % resolution at a 10 MHz performance counter. Source: assumed. Status: assumed.
 */
#define AZOS_PORT_HOST_CAL_RUN_US 2000u

/**
 * Execution clock: real time after which the processor time is read again, us.
 *
 * A shorter stretch is counted in real time: it cannot hide a preemption that makes a release
 * exceed a budget, as it is below the smallest process budget (250 us, fcs_lane.c) and a preemption
 * by the host's scheduler lasts a quantum (milliseconds). The kernel reads the execution clock
 * about nine times per tick; reading the processor time each time (a system call, 0.3 us on
 * Windows) made the scenario suite take 146 s instead of 107 s. Once per 100 us is about once per
 * lane and tick in the tests. Source: design: A shorter stretch is counted in real time: it cannot
 * hide a. Status: imported.
 */
#define AZOS_PORT_HOST_CPU_READ_US 100u

/* ---- Stack measurement ----------------------------------------------------------------------- */

/**
 * Bytes of host stack painted below the release point for the stack measurement, bytes.
 *
 * 16 KiB: an overrun of the budget is measured rather than cut off at the edge of the painted area.
 * Valid range 256 .. 1048576 bytes. Source: design: twice the process stack budget of the flight
 * software (PROC_STACK_BYTES, 8 KiB, fcs_lane.c). Status: imported.
 */
#define AZOS_PORT_HOST_STACK_WINDOW 16384u

/**
 * Bytes left unpainted directly below the painting function's frame, bytes.
 *
 * Keeps the painter from overwriting its own frame and return address. Valid range 0 .. 4096 bytes.
 * Source: design: frame of the painting and scanning functions themselves. Status: imported.
 */
#define AZOS_PORT_HOST_STACK_MARGIN 256u

/**
 * Pattern written to unused stack.
 *
 * Mixed bytes, each with both nibbles non-zero. Source: design: a word unlikely as data (neither a
 * small integer, a pointer, nor a float near 0 or 1). Status: imported.
 */
#define AZOS_PORT_HOST_STACK_PATTERN 0xA5C35A3Cu

/**
 * Bytes of one stack word painted and scanned, bytes.
 *
 * Valid range 4 .. 4 bytes. Source: definition: size of the pattern word (azos_u32). Status:
 * imported.
 */
#define AZOS_PORT_HOST_STACK_WORD 4u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((AZOS_PORT_HOST_STACK_WINDOW) >= 256u) && ((AZOS_PORT_HOST_STACK_WINDOW) <= 1048576u), prm_AZOS_PORT_HOST_STACK_WINDOW);
AZOS_STATIC_ASSERT((AZOS_PORT_HOST_STACK_MARGIN) <= 4096u, prm_AZOS_PORT_HOST_STACK_MARGIN);
AZOS_STATIC_ASSERT(((AZOS_PORT_HOST_STACK_WORD) >= 4u) && ((AZOS_PORT_HOST_STACK_WORD) <= 4u), prm_AZOS_PORT_HOST_STACK_WORD);

#endif /* AZOS_PORT_HOST_PARAMS_H */
