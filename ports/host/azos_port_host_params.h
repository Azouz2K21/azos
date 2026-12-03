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
 * Windows), are caught up without loss. Source: design: HLR-AZOS-072 (two major frames (50 ms)).
 */
#define AZOS_PORT_HOST_DEADLINE_US (2u * AZOS_MAJOR_US)

/**
 * Windows execution clock: real time over which the rate of the time-stamp counter is measured
 * against the performance counter, us.
 *
 * Each of the two readings of the counter is placed in time to within 2 us (it is read between two
 * readings of the performance counter at most 1 us apart), so over 10 ms the rate is known to
 * within 0.02 %: 0.6 us on a 3 ms release. The time-stamp counter runs in real time, so a
 * preemption of the thread during the measurement does not bias it. 10 ms is what the five 2 ms
 * spins of the earlier measurement took at start-up. Valid range 1000 .. 1000000 us. Source:
 * analysis: docs/design/os-timing.md section 3. Status: imported.
 */
#define AZOS_PORT_HOST_CAL_US 10000u

/**
 * Execution clock: real time after which the processor time is read again, us.
 *
 * A shorter stretch is counted in real time: it cannot hide a preemption that makes a release
 * exceed a budget, as it is below the smallest process budget (250 us, fcs_lane.c) and a preemption
 * by the host's scheduler lasts a quantum (milliseconds). The kernel reads the execution clock
 * about nine times per tick; reading the processor time each time (a system call, 0.3 us on
 * Windows) made the scenario suite take 146 s instead of 107 s. Once per 100 us and at every
 * release start is about 1.25 times per lane and tick in the tests. Source: design: A shorter
 * stretch is counted in real time: it cannot hide a. Status: imported.
 */
#define AZOS_PORT_HOST_CPU_READ_US 100u

/**
 * Execution clock: largest amount by which a release of up to 10 ms of processor time is measured
 * short of its processor time, us.
 *
 * The start of every release reads the processor time (LLR-PORT-HOST-708, -710). A release that
 * lasts AZOS_PORT_HOST_CPU_READ_US of real time or more is measured as the processor time from its
 * start to its end, limited to the real time between them; a shorter one as its real time, which is
 * never less than its processor time. The measurement is short by at most 1 us (the readings are
 * whole microseconds) plus the error of the processor-time clock's rate against real time over the
 * release: Windows 0.02 % (AZOS_PORT_HOST_CAL_US); POSIX none beyond the conversions, since real
 * time is CLOCK_MONOTONIC_RAW (LLR-PORT-HOST-701, not slewed by the time synchronisation) and the
 * processor time counts the same time-stamp counter; 0.05 % is allowed for both: 5 us over 10 ms. 6
 * us, rounded up. The unit and scenario tests check an injected 3 ms burn against it. The other
 * way, a release is measured long by at most the same, or by the preemptions in a release shorter
 * than AZOS_PORT_HOST_CPU_READ_US (it then measures less than that). Valid range 0 .. 250 us.
 * Source: analysis: docs/design/os-timing.md section 3. Status: imported.
 */
#define AZOS_PORT_HOST_EXEC_ERR_US 10u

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

/**
 * Bytes of a double word: two stack words painted or compared in one access, bytes.
 *
 * Every release paints and scans its whole stack budget (2064 words in the flight software); two
 * words per access halve the accesses with the same area painted and the same result. Valid range 8
 * .. 8 bytes. Source: definition: size of azos_u64.
 */
#define AZOS_PORT_HOST_STACK_PAIR_BYTES (2u * AZOS_PORT_HOST_STACK_WORD)

/**
 * The stack pattern in both words of a double word.
 *
 * A double word equals it exactly when both of its words hold AZOS_PORT_HOST_STACK_PATTERN, in
 * either byte order. Source: definition: AZOS_PORT_HOST_STACK_PATTERN twice (checked at compile
 * time in azos_port_host.c).
 */
#define AZOS_PORT_HOST_STACK_PAIR 0xA5C35A3CA5C35A3CuLL

/**
 * Bytes of the four double words painted or compared in one step of the loop, bytes.
 *
 * Four accesses for one loop branch: a host processor does two or three memory accesses in a cycle
 * but one taken branch. Valid range 32 .. 32 bytes. Source: design: see
 * AZOS_PORT_HOST_STACK_PAIR_BYTES.
 */
#define AZOS_PORT_HOST_STACK_GROUP_BYTES (4u * AZOS_PORT_HOST_STACK_PAIR_BYTES)

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((AZOS_PORT_HOST_CAL_US) >= 1000u) && ((AZOS_PORT_HOST_CAL_US) <= 1000000u), prm_AZOS_PORT_HOST_CAL_US);
AZOS_STATIC_ASSERT((AZOS_PORT_HOST_EXEC_ERR_US) <= 250u, prm_AZOS_PORT_HOST_EXEC_ERR_US);
AZOS_STATIC_ASSERT(((AZOS_PORT_HOST_STACK_WINDOW) >= 256u) && ((AZOS_PORT_HOST_STACK_WINDOW) <= 1048576u), prm_AZOS_PORT_HOST_STACK_WINDOW);
AZOS_STATIC_ASSERT((AZOS_PORT_HOST_STACK_MARGIN) <= 4096u, prm_AZOS_PORT_HOST_STACK_MARGIN);
AZOS_STATIC_ASSERT(((AZOS_PORT_HOST_STACK_WORD) >= 4u) && ((AZOS_PORT_HOST_STACK_WORD) <= 4u), prm_AZOS_PORT_HOST_STACK_WORD);
AZOS_STATIC_ASSERT(((AZOS_PORT_HOST_STACK_PAIR_BYTES) >= 8u) && ((AZOS_PORT_HOST_STACK_PAIR_BYTES) <= 8u), prm_AZOS_PORT_HOST_STACK_PAIR_BYTES);
AZOS_STATIC_ASSERT(((AZOS_PORT_HOST_STACK_GROUP_BYTES) >= 32u) && ((AZOS_PORT_HOST_STACK_GROUP_BYTES) <= 32u), prm_AZOS_PORT_HOST_STACK_GROUP_BYTES);

#endif /* AZOS_PORT_HOST_PARAMS_H */
