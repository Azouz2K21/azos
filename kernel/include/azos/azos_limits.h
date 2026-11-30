/**
 * @file azos_limits.h
 * @brief AZOS build-time limits and time base.
 *
 * All AZOS storage is sized from these constants at build time. Each may be overridden
 * with a compiler definition (for example -DAZOS_MAX_PROCESSES=48).
 */
#ifndef AZOS_LIMITS_H
#define AZOS_LIMITS_H

/** Length of one tick in microseconds. */
#ifndef AZOS_TICK_US
#define AZOS_TICK_US 1000u
#endif

/** Ticks in one minor frame (10 ms at the default tick). */
#ifndef AZOS_TICKS_PER_MINOR
#define AZOS_TICKS_PER_MINOR 10u
#endif

/** Minor frames in one major frame (100 ms at the defaults). */
#ifndef AZOS_MINORS_PER_MAJOR
#define AZOS_MINORS_PER_MAJOR 10u
#endif

/** Largest number of partitions in a configuration. */
#ifndef AZOS_MAX_PARTITIONS
#define AZOS_MAX_PARTITIONS 8u
#endif

/** Largest number of time-triggered processes in a configuration. */
#ifndef AZOS_MAX_PROCESSES
#define AZOS_MAX_PROCESSES 32u
#endif

/** Largest number of slack (background) processes in a configuration. */
#ifndef AZOS_MAX_SLACK
#define AZOS_MAX_SLACK 8u
#endif

/** Largest number of communication ports in a configuration. */
#ifndef AZOS_MAX_PORTS
#define AZOS_MAX_PORTS 32u
#endif

/** Bytes of static storage shared by all port buffers. */
#ifndef AZOS_PORT_POOL_BYTES
#define AZOS_PORT_POOL_BYTES 16384u
#endif

/** Entries in the health-monitor event log (circular). */
#ifndef AZOS_LOG_DEPTH
#define AZOS_LOG_DEPTH 64u
#endif

/** Part of each tick, in microseconds, that slack processes may use. */
#ifndef AZOS_SLACK_LIMIT_US
#define AZOS_SLACK_LIMIT_US 700u
#endif

/** Microseconds in one minor frame. */
#define AZOS_MINOR_US (AZOS_TICK_US * AZOS_TICKS_PER_MINOR)

/** Microseconds in one major frame. */
#define AZOS_MAJOR_US (AZOS_MINOR_US * AZOS_MINORS_PER_MAJOR)

#endif /* AZOS_LIMITS_H */
