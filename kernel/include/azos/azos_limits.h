/**
 * @file azos_limits.h
 * @brief AZOS build-time limits and time base.
 *
 * All AZOS storage is sized from these constants at build time. Each may be overridden
 * with a compiler definition (for example -DAZOS_MAX_PROCESSES=48).
 */
#ifndef AZOS_LIMITS_H
#define AZOS_LIMITS_H

/*
 * Time base: a 40 Hz major frame (25 ms) of four 160 Hz minor frames (6.25 ms), each of ten
 * 625 us ticks. Partition windows are given in ticks of the minor frame, so a minor frame of
 * ten ticks keeps a tenth of the frame per tick whatever the frame rate.
 */

/** Length of one tick in microseconds (625 us, 1.6 kHz). */
#ifndef AZOS_TICK_US
#define AZOS_TICK_US 625u
#endif

/** Ticks in one minor frame (6.25 ms, 160 Hz, at the default tick). At most 16. */
#ifndef AZOS_TICKS_PER_MINOR
#define AZOS_TICKS_PER_MINOR 10u
#endif

/** Minor frames in one major frame (25 ms, 40 Hz, at the defaults). At most 16. */
#ifndef AZOS_MINORS_PER_MAJOR
#define AZOS_MINORS_PER_MAJOR 4u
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

/** Part of each tick, in microseconds, after which no slack process is started (70 %). */
#ifndef AZOS_SLACK_LIMIT_US
#define AZOS_SLACK_LIMIT_US 440u
#endif

/** Largest number of module schedules in a configuration (ARINC 653 Part 2). */
#ifndef AZOS_MAX_SCHEDULES
#define AZOS_MAX_SCHEDULES 4u
#endif

/** Largest number of memory regions in a configuration. */
#ifndef AZOS_MAX_REGIONS
#define AZOS_MAX_REGIONS 16u
#endif

/** Bytes covered by one step of a background CRC check (configuration or code image). */
#ifndef AZOS_BG_CRC_BYTES
#define AZOS_BG_CRC_BYTES 128u
#endif

/** 32-bit words covered by one step of the background RAM test. */
#ifndef AZOS_BG_RAM_WORDS
#define AZOS_BG_RAM_WORDS 16u
#endif

/** Microseconds in one minor frame. */
#define AZOS_MINOR_US (AZOS_TICK_US * AZOS_TICKS_PER_MINOR)

/** Microseconds in one major frame. */
#define AZOS_MAJOR_US (AZOS_MINOR_US * AZOS_MINORS_PER_MAJOR)

#if (AZOS_TICKS_PER_MINOR > 16u) || (AZOS_MINORS_PER_MAJOR > 16u)
#error "tick and minor-frame masks are 16 bits wide"
#endif
#if AZOS_SLACK_LIMIT_US >= AZOS_TICK_US
#error "AZOS_SLACK_LIMIT_US must leave part of the tick to the time-triggered processes"
#endif
#if (AZOS_MAX_PROCESSES > 64u) || (AZOS_MAX_SLACK > 16u) || (AZOS_MAX_PARTITIONS > 16u)
#error "schedule process masks are 64 bits wide, slack and partition masks 16 bits"
#endif
#if (AZOS_MAX_SCHEDULES == 0u) || (AZOS_MAX_SCHEDULES > 255u) || (AZOS_MAX_REGIONS > 255u)
#error "schedule and region indices are 8 bits wide"
#endif
#if (AZOS_BG_CRC_BYTES == 0u) || (AZOS_BG_RAM_WORDS == 0u) || (AZOS_BG_RAM_WORDS > 64u)
#error "background check steps must cover 1 to 64 RAM words and at least one CRC byte"
#endif

#endif /* AZOS_LIMITS_H */
