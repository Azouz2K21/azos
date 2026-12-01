/**
 * @file azos_port_host_params.h
 * @brief Parameters of the host processor port (azos_port_host.c), with units and sources.
 *        Requirements HLR-AZOS-071 to HLR-AZOS-073.
 */
#ifndef AZOS_PORT_HOST_PARAMS_H
#define AZOS_PORT_HOST_PARAMS_H

#include "azos/azos_limits.h"

/** Microseconds per second. */
#define AZOS_PORT_HOST_US_PER_S 1000000u
/** Microseconds per millisecond. */
#define AZOS_PORT_HOST_US_PER_MS 1000u
/** Nanoseconds per microsecond. */
#define AZOS_PORT_HOST_NS_PER_US 1000u

/**
 * Frame deadline of the host port, us: two major frames (50 ms). The simulator's backplane
 * runs the lanes in real time by catching up in bursts, and drops simulated time when it falls
 * further behind than this (sim/sitl_main.c), so a tick whose work takes longer in real time
 * than this deadline makes the lanes miss real time. Shorter delays, such as the host giving
 * the processor to another program for a scheduling quantum (15.6 ms on Windows), are caught
 * up without loss.
 */
#define AZOS_PORT_HOST_DEADLINE_US (2u * AZOS_MAJOR_US)

/**
 * Windows execution clock: number of calibration runs of the thread cycle counter against the
 * performance counter. The largest rate seen is kept, because a run in which the host takes the
 * processor away counts fewer cycles, never more.
 */
#define AZOS_PORT_HOST_CAL_RUNS 5u
/** Real time of one calibration run, us (2 ms: 0.05 % resolution at a 10 MHz performance counter). */
#define AZOS_PORT_HOST_CAL_RUN_US 2000u

/**
 * Execution clock: real time after which the processor time is read again, us. A shorter stretch
 * is counted in real time: it cannot hide a preemption that makes a release exceed a budget, as
 * it is below the smallest process budget (250 us, fcs_lane.c) and a preemption by the host's
 * scheduler lasts a quantum (milliseconds). The kernel reads the execution clock about nine
 * times per tick; reading the processor time each time (a system call, 0.3 us on Windows) made
 * the scenario suite take 146 s instead of 107 s. Once per 100 us is about once per lane and
 * tick in the tests.
 */
#define AZOS_PORT_HOST_CPU_READ_US 100u

#endif /* AZOS_PORT_HOST_PARAMS_H */
