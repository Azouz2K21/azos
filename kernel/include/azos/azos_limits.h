/* GENERATED from params/kernel.ini by tools/gen_params.py - do not edit. */
/**
 * @file azos_limits.h
 * @brief AZOS build-time limits, time base and kernel constants.
 *
 * All AZOS storage is sized from these constants at build time. Each may be overridden
 * with a compiler definition (for example -DAZOS_MAX_PROCESSES=48).
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/kernel.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-KERNEL-001 azos_limits.h shall define each parameter of params/kernel.ini with the
 *      value and type written there, and the compilation shall stop when an integer parameter is
 *      outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef AZOS_LIMITS_H
#define AZOS_LIMITS_H

#include "azos/azos_types.h"

/**
 * Length of one tick in microseconds, us.
 *
 * 625 us, 1.6 kHz. Source: design: build option. Status: imported. Build option: may be set with
 * -DAZOS_TICK_US=<value>.
 */
#ifndef AZOS_TICK_US
#define AZOS_TICK_US 625u
#endif

/**
 * Ticks in one minor frame.
 *
 * 6.25 ms, 160 Hz, at the default tick. At most 16. Valid range 0 .. 16. Source: design:
 * docs/design/control-law-design.md section 2.2 (time base), 10 ticks per minor frame. Status:
 * imported. Build option: may be set with -DAZOS_TICKS_PER_MINOR=<value>.
 */
#ifndef AZOS_TICKS_PER_MINOR
#define AZOS_TICKS_PER_MINOR 10u
#endif

/**
 * Minor frames in one major frame.
 *
 * 25 ms, 40 Hz, at the defaults. At most 16. Valid range 0 .. 16. Source: design:
 * docs/design/control-law-design.md section 2.2 (time base), 4 minor frames per major frame.
 * Status: imported. Build option: may be set with -DAZOS_MINORS_PER_MAJOR=<value>.
 */
#ifndef AZOS_MINORS_PER_MAJOR
#define AZOS_MINORS_PER_MAJOR 4u
#endif

/**
 * Largest number of partitions in a configuration, count.
 *
 * Source: design: build option. Status: imported. Build option: may be set with
 * -DAZOS_MAX_PARTITIONS=<value>.
 */
#ifndef AZOS_MAX_PARTITIONS
#define AZOS_MAX_PARTITIONS 8u
#endif

/**
 * Largest number of time-triggered processes in a configuration, count.
 *
 * Source: design: build option. Status: imported. Build option: may be set with
 * -DAZOS_MAX_PROCESSES=<value>.
 */
#ifndef AZOS_MAX_PROCESSES
#define AZOS_MAX_PROCESSES 32u
#endif

/**
 * Largest number of slack (background) processes in a configuration, count.
 *
 * Source: design: build option. Status: imported. Build option: may be set with
 * -DAZOS_MAX_SLACK=<value>.
 */
#ifndef AZOS_MAX_SLACK
#define AZOS_MAX_SLACK 8u
#endif

/**
 * Largest number of communication ports in a configuration, count.
 *
 * Source: design: build option. Status: imported. Build option: may be set with
 * -DAZOS_MAX_PORTS=<value>.
 */
#ifndef AZOS_MAX_PORTS
#define AZOS_MAX_PORTS 32u
#endif

/**
 * Bytes of static storage shared by all port buffers, bytes.
 *
 * Source: design: build option. Status: imported. Build option: may be set with
 * -DAZOS_PORT_POOL_BYTES=<value>.
 */
#ifndef AZOS_PORT_POOL_BYTES
#define AZOS_PORT_POOL_BYTES 16384u
#endif

/**
 * Entries in the health-monitor event log, count.
 *
 * Circular; build option sized for the memory budget, not from an analysis of error rates. Source:
 * assumed. Status: assumed. Build option: may be set with -DAZOS_LOG_DEPTH=<value>.
 */
#ifndef AZOS_LOG_DEPTH
#define AZOS_LOG_DEPTH 64u
#endif

/**
 * Part of each tick, in microseconds, after which no slack process is started (70 %), us.
 *
 * Source: design: build option. Status: imported. Build option: may be set with
 * -DAZOS_SLACK_LIMIT_US=<value>.
 */
#ifndef AZOS_SLACK_LIMIT_US
#define AZOS_SLACK_LIMIT_US 440u
#endif

/**
 * Largest number of module schedules in a configuration, count.
 *
 * ARINC 653 Part 2. Source: standard: ARINC 653 Part 2. Status: imported. Build option: may be set
 * with -DAZOS_MAX_SCHEDULES=<value>.
 */
#ifndef AZOS_MAX_SCHEDULES
#define AZOS_MAX_SCHEDULES 4u
#endif

/**
 * Largest number of memory regions in a configuration, count.
 *
 * Source: design: build option. Status: imported. Build option: may be set with
 * -DAZOS_MAX_REGIONS=<value>.
 */
#ifndef AZOS_MAX_REGIONS
#define AZOS_MAX_REGIONS 16u
#endif

/**
 * Bytes covered by one step of a CBIT CRC check, bytes.
 *
 * configuration or code image. Source: design: build option. Status: imported. Build option: may be
 * set with -DAZOS_CBIT_CRC_BYTES=<value>.
 */
#ifndef AZOS_CBIT_CRC_BYTES
#define AZOS_CBIT_CRC_BYTES 128u
#endif

/**
 * 32-bit words covered by one step of the CBIT RAM test.
 *
 * At most 64. Valid range 0 .. 64. Source: design: build option. Status: imported. Build option:
 * may be set with -DAZOS_CBIT_RAM_WORDS=<value>.
 */
#ifndef AZOS_CBIT_RAM_WORDS
#define AZOS_CBIT_RAM_WORDS 16u
#endif

/**
 * Shortest interval between two steps of each CBIT test, in ticks.
 *
 * Source: design: build option. Status: imported. Build option: may be set with
 * -DAZOS_CBIT_PERIOD_RAM=<value>.
 */
#ifndef AZOS_CBIT_PERIOD_RAM
#define AZOS_CBIT_PERIOD_RAM 1u
#endif

/**
 * Shortest interval between two steps of each CBIT test, in ticks.
 *
 * Source: design: build option. Status: imported. Build option: may be set with
 * -DAZOS_CBIT_PERIOD_CODE=<value>.
 */
#ifndef AZOS_CBIT_PERIOD_CODE
#define AZOS_CBIT_PERIOD_CODE 1u
#endif

/**
 * Shortest interval between two steps of each CBIT test, in ticks.
 *
 * Source: design: build option. Status: imported. Build option: may be set with
 * -DAZOS_CBIT_PERIOD_CONFIG=<value>.
 */
#ifndef AZOS_CBIT_PERIOD_CONFIG
#define AZOS_CBIT_PERIOD_CONFIG 2u
#endif

/**
 * Shortest interval between two steps of each CBIT test, in ticks.
 *
 * Source: design: build option. Status: imported. Build option: may be set with
 * -DAZOS_CBIT_PERIOD_CPU=<value>.
 */
#ifndef AZOS_CBIT_PERIOD_CPU
#define AZOS_CBIT_PERIOD_CPU 40u
#endif

/**
 * Shortest interval between two steps of each CBIT test, in ticks.
 *
 * Source: design: build option. Status: imported. Build option: may be set with
 * -DAZOS_CBIT_PERIOD_TIMER=<value>.
 */
#ifndef AZOS_CBIT_PERIOD_TIMER
#define AZOS_CBIT_PERIOD_TIMER 40u
#endif

/**
 * Shortest interval between two steps of each CBIT test, in ticks.
 *
 * Source: design: build option. Status: imported. Build option: may be set with
 * -DAZOS_CBIT_PERIOD_WDG=<value>.
 */
#ifndef AZOS_CBIT_PERIOD_WDG
#define AZOS_CBIT_PERIOD_WDG 40u
#endif

/**
 * Shortest interval between two steps of each CBIT test, in ticks.
 *
 * Source: design: build option. Status: imported. Build option: may be set with
 * -DAZOS_CBIT_PERIOD_STACK=<value>.
 */
#ifndef AZOS_CBIT_PERIOD_STACK
#define AZOS_CBIT_PERIOD_STACK 160u
#endif

/**
 * Shortest interval between two steps of each CBIT test, in ticks.
 *
 * Source: design: build option. Status: imported. Build option: may be set with
 * -DAZOS_CBIT_PERIOD_TRAP=<value>.
 */
#ifndef AZOS_CBIT_PERIOD_TRAP
#define AZOS_CBIT_PERIOD_TRAP 160u
#endif

/**
 * Largest difference between tick time and the port's reference clock over one check, us.
 *
 * Source: design: build option. Status: imported. Build option: may be set with
 * -DAZOS_CBIT_TIMER_TOL_US=<value>.
 */
#ifndef AZOS_CBIT_TIMER_TOL_US
#define AZOS_CBIT_TIMER_TOL_US 625u
#endif

/**
 * Records held by the fault log in RAM, count.
 *
 * Circular; build option sized for the memory budget, not from an analysis of fault rates. Source:
 * assumed. Status: assumed. Build option: may be set with -DAZOS_FAULT_LOG_DEPTH=<value>.
 */
#ifndef AZOS_FAULT_LOG_DEPTH
#define AZOS_FAULT_LOG_DEPTH 64u
#endif

/**
 * Entries of the active-fault table, count.
 *
 * Build option sized for the memory budget; a full table is itself logged (HLR-AZOS-057). Source:
 * assumed. Status: assumed. Build option: may be set with -DAZOS_FAULT_ACTIVE_MAX=<value>.
 */
#ifndef AZOS_FAULT_ACTIVE_MAX
#define AZOS_FAULT_ACTIVE_MAX 32u
#endif

/**
 * Largest number of entries of an application fault catalogue, count.
 *
 * Source: design: build option. Status: imported. Build option: may be set with
 * -DAZOS_MAX_APP_FAULTS=<value>.
 */
#ifndef AZOS_MAX_APP_FAULTS
#define AZOS_MAX_APP_FAULTS 512u
#endif

/**
 * Largest number of records of the fault log in non-volatile memory, count.
 *
 * Source: design: build option. Status: imported. Build option: may be set with
 * -DAZOS_FAULT_NVM_DEPTH_MAX=<value>.
 */
#ifndef AZOS_FAULT_NVM_DEPTH_MAX
#define AZOS_FAULT_NVM_DEPTH_MAX 64u
#endif

/**
 * Bytes of stack painted beyond a process's stack budget, so that an overrun is seen, bytes.
 *
 * Source: analysis: Bytes of stack painted beyond a process's stack budget, so that an. Status:
 * imported. Build option: may be set with -DAZOS_STACK_GUARD_BYTES=<value>.
 */
#ifndef AZOS_STACK_GUARD_BYTES
#define AZOS_STACK_GUARD_BYTES 64u
#endif

/* ---- Fixed constants (not build options) ----------------------------------------------------- */

/**
 * Pattern of the guard words at both ends of the AZOS instance.
 *
 * Source: definition: any pattern unlikely to be written by accident (HLR-AZOS-047).
 */
#define AZOS_GUARD_PATTERN 0x5AFEC0DEu

/**
 * Watchdog service window: shortest and longest interval between two services, us.
 *
 * Source: design: HLR-AZOS-045 (half to twice the major frame).
 */
#define AZOS_CBIT_WDG_MIN_US (AZOS_MAJOR_US / 2u)

/**
 * Watchdog service window: shortest and longest interval between two services, us.
 *
 * Source: design: HLR-AZOS-045 (half to twice the major frame).
 */
#define AZOS_CBIT_WDG_MAX_US (AZOS_MAJOR_US * 2u)

/**
 * Bytes of one RAM test word, bytes.
 *
 * Source: definition: bytes of a 32-bit word. Status: imported.
 */
#define AZOS_CBIT_WORD_BYTES 4u

/**
 * Number of known-answer checks of the CBIT processor test, count.
 *
 * Source: design: the known-answer checks of azos_cbit.c (KAT_* enumeration, checked by a static
 * assertion). Status: imported.
 */
#define AZOS_CBIT_CPU_CHECKS 16u

/**
 * Reflected CRC-32 polynomial.
 *
 * IEEE 802.3. Source: standard: IEEE 802.3 CRC-32, reflected polynomial (CRC catalogue
 * CRC-32/ISO-HDLC). Status: imported.
 */
#define AZOS_CRC32_POLY 0xEDB88320u

/**
 * Word patterns of the March C- test.
 *
 * Source: standard: March C- memory test (A. J. van de Goor), all-zero data background. Status:
 * imported.
 */
#define AZOS_MARCH_ZERO 0x00000000u

/**
 * Word patterns of the March C- test.
 *
 * Source: standard: March C- memory test (A. J. van de Goor), all-one data background. Status:
 * imported.
 */
#define AZOS_MARCH_ONE 0xFFFFFFFFu

/**
 * Bytes of the length field that precedes each queuing-port message slot, bytes.
 *
 * Source: definition: the azos_u16 length stored before each queuing-port message.
 */
#define AZOS_PORT_SLOT_HEADER 2u

/**
 * Configuration tables covered by the configuration CRC before the per-partition ones.
 *
 * Source: design: the fixed configuration tables of azos_integrity.c (CFG_TABLE_* enumeration,
 * checked by a static assertion). Status: imported.
 */
#define AZOS_CFG_FIXED_TABLES 8u

/**
 * Microseconds in one minor frame, us.
 *
 * Source: design: docs/design/control-law-design.md section 2.2 (time base), minor frame 6.25 ms.
 * Status: imported.
 */
#define AZOS_MINOR_US (AZOS_TICK_US * AZOS_TICKS_PER_MINOR)

/**
 * Microseconds in one major frame, us.
 *
 * Source: design: docs/design/control-law-design.md section 2.2 (time base), major frame 25 ms.
 * Status: imported.
 */
#define AZOS_MAJOR_US (AZOS_MINOR_US * AZOS_MINORS_PER_MAJOR)

/**
 * Bits of a minor-frame mask that name existing minor frames.
 *
 * Source: definition: one bit per minor frame of the major frame. Status: imported.
 */
#define AZOS_MINOR_MASK_ALL ((azos_u16)((1u << AZOS_MINORS_PER_MAJOR) - 1u))

/**
 * Bits of a window mask that name existing ticks.
 *
 * Source: definition: one bit per tick of the minor frame. Status: imported.
 */
#define AZOS_TICK_MASK_ALL ((azos_u16)((1u << AZOS_TICKS_PER_MINOR) - 1u))

/**
 * Configuration format accepted by this kernel (azos_config_t.format).
 *
 * azos_init refuses a configuration written for another layout (LLR-AZOS-CFG-002). Valid range 1 ..
 * 65535. Source: definition: layout version of azos_config_t (azos.h), checked by azos_init
 * (LLR-AZOS-CFG-413); version 2 is the layout with module schedules and memory regions. Status:
 * imported.
 */
#define AZOS_CONFIG_FORMAT 2u

/**
 * A whole processor in tenths of a percent: the scale of the loads and partition shares, 0.1 %.
 *
 * Valid range 1000 .. 1000 0.1 %. Source: definition: 100 % = 1000 tenths of a percent. Status:
 * imported.
 */
#define AZOS_PCT10_FULL 1000u

/**
 * azos_ram_test result for a NULL accessor, a missing read or write function or zero words.
 *
 * Valid range -2 .. -2. Source: definition: LLR-AZOS-INT-004; word indices are 0 or more and -1
 * means every word passed. Status: imported.
 */
#define AZOS_RAM_TEST_INVALID (-2)

/**
 * Most NVM record writes one azos_fault_flush tries, count.
 *
 * Bounds the flush loop: every record the RAM log holds, plus the AZOS_FLT_NVM_LOST and
 * AZOS_FLT_LOG_OVERFLOW records the flush itself can add while it runs. Source: design:
 * LLR-AZOS-FLT-036. Status: imported.
 */
#define AZOS_FAULT_FLUSH_MAX (AZOS_FAULT_LOG_DEPTH + 2u)

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT((AZOS_TICKS_PER_MINOR) <= 16u, prm_AZOS_TICKS_PER_MINOR);
AZOS_STATIC_ASSERT((AZOS_MINORS_PER_MAJOR) <= 16u, prm_AZOS_MINORS_PER_MAJOR);
AZOS_STATIC_ASSERT((AZOS_CBIT_RAM_WORDS) <= 64u, prm_AZOS_CBIT_RAM_WORDS);
AZOS_STATIC_ASSERT(((AZOS_CONFIG_FORMAT) >= 1u) && ((AZOS_CONFIG_FORMAT) <= 65535u), prm_AZOS_CONFIG_FORMAT);
AZOS_STATIC_ASSERT(((AZOS_PCT10_FULL) >= 1000u) && ((AZOS_PCT10_FULL) <= 1000u), prm_AZOS_PCT10_FULL);
AZOS_STATIC_ASSERT(((AZOS_RAM_TEST_INVALID) >= (-2)) && ((AZOS_RAM_TEST_INVALID) <= (-2)), prm_AZOS_RAM_TEST_INVALID);

/* ---- Consistency checks ---------------------------------------------------------------------- */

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
