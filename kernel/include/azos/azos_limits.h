/**
 * @file azos_limits.h
 * @brief AZOS build-time limits, time base and kernel constants.
 *
 * All AZOS storage is sized from these constants at build time. Each may be overridden
 * with a compiler definition (for example -DAZOS_MAX_PROCESSES=48).
 */
#ifndef AZOS_LIMITS_H
#define AZOS_LIMITS_H

#include "azos/azos_types.h"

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

/** Bytes covered by one step of a CBIT CRC check (configuration or code image). */
#ifndef AZOS_CBIT_CRC_BYTES
#define AZOS_CBIT_CRC_BYTES 128u
#endif

/** 32-bit words covered by one step of the CBIT RAM test. At most 64. */
#ifndef AZOS_CBIT_RAM_WORDS
#define AZOS_CBIT_RAM_WORDS 16u
#endif

/** Shortest interval between two steps of each CBIT test, in ticks. */
#ifndef AZOS_CBIT_PERIOD_RAM
#define AZOS_CBIT_PERIOD_RAM 1u
#endif
#ifndef AZOS_CBIT_PERIOD_CODE
#define AZOS_CBIT_PERIOD_CODE 1u
#endif
#ifndef AZOS_CBIT_PERIOD_CONFIG
#define AZOS_CBIT_PERIOD_CONFIG 2u
#endif
#ifndef AZOS_CBIT_PERIOD_CPU
#define AZOS_CBIT_PERIOD_CPU 40u
#endif
#ifndef AZOS_CBIT_PERIOD_TIMER
#define AZOS_CBIT_PERIOD_TIMER 40u
#endif
#ifndef AZOS_CBIT_PERIOD_WDG
#define AZOS_CBIT_PERIOD_WDG 40u
#endif
#ifndef AZOS_CBIT_PERIOD_STACK
#define AZOS_CBIT_PERIOD_STACK 160u
#endif
#ifndef AZOS_CBIT_PERIOD_TRAP
#define AZOS_CBIT_PERIOD_TRAP 160u
#endif

/** Largest difference between tick time and the port's reference clock over one check, us. */
#ifndef AZOS_CBIT_TIMER_TOL_US
#define AZOS_CBIT_TIMER_TOL_US 625u
#endif

/** Records held by the fault log in RAM (circular). */
#ifndef AZOS_FAULT_LOG_DEPTH
#define AZOS_FAULT_LOG_DEPTH 64u
#endif

/** Entries of the active-fault table. */
#ifndef AZOS_FAULT_ACTIVE_MAX
#define AZOS_FAULT_ACTIVE_MAX 32u
#endif

/** Largest number of entries of an application fault catalogue. */
#ifndef AZOS_MAX_APP_FAULTS
#define AZOS_MAX_APP_FAULTS 512u
#endif

/** Largest number of records of the fault log in non-volatile memory. */
#ifndef AZOS_FAULT_NVM_DEPTH_MAX
#define AZOS_FAULT_NVM_DEPTH_MAX 64u
#endif

/** Bytes of stack painted beyond a process's stack budget, so that an overrun is seen. */
#ifndef AZOS_STACK_GUARD_BYTES
#define AZOS_STACK_GUARD_BYTES 64u
#endif

/* ---- Fixed constants (not build options) ---------------------------------------------------- */

/** Pattern of the guard words at both ends of the AZOS instance. */
#define AZOS_GUARD_PATTERN 0x5AFEC0DEu

/** Watchdog service window: shortest and longest interval between two services, us. */
#define AZOS_CBIT_WDG_MIN_US (AZOS_MAJOR_US / 2u)
#define AZOS_CBIT_WDG_MAX_US (AZOS_MAJOR_US * 2u)

/** Bytes of one RAM test word. */
#define AZOS_CBIT_WORD_BYTES 4u

/** Number of known-answer checks of the CBIT processor test. */
#define AZOS_CBIT_CPU_CHECKS 16u

/** Reflected CRC-32 polynomial (IEEE 802.3). */
#define AZOS_CRC32_POLY 0xEDB88320u

/** Word patterns of the March C- test. */
#define AZOS_MARCH_ZERO 0x00000000u
#define AZOS_MARCH_ONE 0xFFFFFFFFu

/** Bytes of the length field that precedes each queuing-port message slot. */
#define AZOS_PORT_SLOT_HEADER 2u

/** Configuration tables covered by the configuration CRC before the per-partition ones. */
#define AZOS_CFG_FIXED_TABLES 8u

/** Microseconds in one minor frame. */
#define AZOS_MINOR_US (AZOS_TICK_US * AZOS_TICKS_PER_MINOR)

/** Microseconds in one major frame. */
#define AZOS_MAJOR_US (AZOS_MINOR_US * AZOS_MINORS_PER_MAJOR)

/** Bits of a minor-frame mask that name existing minor frames. */
#define AZOS_MINOR_MASK_ALL ((azos_u16)((1u << AZOS_MINORS_PER_MAJOR) - 1u))

/** Bits of a window mask that name existing ticks. */
#define AZOS_TICK_MASK_ALL ((azos_u16)((1u << AZOS_TICKS_PER_MINOR) - 1u))

#if (AZOS_TICKS_PER_MINOR > 16u) || (AZOS_MINORS_PER_MAJOR > 16u)
#error "tick and minor-frame masks are 16 bits wide"
#endif
#if AZOS_SLACK_LIMIT_US >= AZOS_TICK_US
#error "AZOS_SLACK_LIMIT_US must leave part of the tick to the time-triggered processes"
#endif
#if (AZOS_MAX_PROCESSES > 64u) || (AZOS_MAX_SLACK > 16u) || (AZOS_MAX_PARTITIONS > 15u)
#error "process masks are 64 bits wide, slack masks 16 bits; fault sources hold 15 partitions"
#endif
#if (AZOS_MAX_SCHEDULES == 0u) || (AZOS_MAX_SCHEDULES > 255u) || (AZOS_MAX_REGIONS > 255u)
#error "schedule and region indices are 8 bits wide"
#endif
#if (AZOS_CBIT_CRC_BYTES == 0u) || (AZOS_CBIT_RAM_WORDS == 0u) || (AZOS_CBIT_RAM_WORDS > 64u)
#error "CBIT steps must cover 1 to 64 RAM words and at least one CRC byte"
#endif
#if (AZOS_FAULT_LOG_DEPTH < 2u) || (AZOS_FAULT_ACTIVE_MAX == 0u) || (AZOS_FAULT_ACTIVE_MAX > 255u)
#error "the fault log needs at least 2 records and 1 to 255 active-fault entries"
#endif
#if (AZOS_FAULT_NVM_DEPTH_MAX == 0u) || (AZOS_FAULT_NVM_DEPTH_MAX > 65535u)
#error "the non-volatile fault log holds 1 to 65535 records"
#endif

#endif /* AZOS_LIMITS_H */
