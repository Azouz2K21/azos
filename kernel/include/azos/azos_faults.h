/**
 * @file azos_faults.h
 * @brief Central fault catalogue of the AZOS kernel, fault record and continuous BIT constants.
 *
 * Every point that detects a fault has its own code. A catalogue entry gives the code, its
 * severity, its name and its meaning, including what the record's detail field holds.
 *
 * Code ranges:
 *
 * | Range         | Catalogue                                         |
 * |---------------|---------------------------------------------------|
 * | 0x0001-0x0FFF | kernel and processor port (this file)             |
 * | 0x1000-0x1FFF | HAL                                               |
 * | 0x2000-0x7FFF | flight software                                   |
 *
 * Pattern for another component (the flight software follows it for its own catalogue):
 *
 * @code
 * // fcs_faults.h
 * #define FCS_FAULTS(X) \
 *     X(FCS_FLT_IMU_MISCOMPARE, 0x2001u, AZOS_SEV_CAUTION, "IMU miscompare. Detail: lane.")
 * enum { FCS_FAULTS(AZOS_FAULT_ENUM) FCS_FLT_END_ };
 *
 * // one .c file
 * const azos_fault_def_t fcs_fault_table[] = { FCS_FAULTS(AZOS_FAULT_DEF) };
 *
 * // configuration: cfg.faults = fcs_fault_table; cfg.n_faults = number of entries;
 * // detection:     AZOS_FAULT(os, FCS_FLT_IMU_MISCOMPARE, lane);
 * @endcode
 */
#ifndef AZOS_FAULTS_H
#define AZOS_FAULTS_H

#include "azos/azos_types.h"

/** Fault severity. */
typedef enum {
    AZOS_SEV_INFO = 0,  /**< Information only. */
    AZOS_SEV_ADVISORY,  /**< Degradation without immediate effect. */
    AZOS_SEV_CAUTION,   /**< Degradation that needs attention. */
    AZOS_SEV_WARNING,   /**< Loss of a function or of protection. */
    AZOS_SEV_FATAL,     /**< Loss of the module. */
    AZOS_SEV_COUNT      /**< Number of severities. */
} azos_severity_t;

/** One catalogue entry. */
typedef struct {
    azos_u16 code;         /**< Fault code. */
    azos_u8 severity;      /**< azos_severity_t. */
    const azos_char *name;      /**< Symbolic name. */
    const azos_char *meaning;   /**< Meaning and content of the detail field. */
} azos_fault_def_t;

/** First code of the HAL catalogue; codes below belong to the kernel. */
#define AZOS_FAULT_HAL_FIRST 0x1000u
/** First code of the flight software catalogue. */
#define AZOS_FAULT_APP_FIRST 0x2000u

/** Expand a catalogue entry into an enumeration constant. */
#define AZOS_FAULT_ENUM(name, code, sev, text) name = (code),
/** Expand a catalogue entry into an azos_fault_def_t initialiser. */
#define AZOS_FAULT_DEF(name, code, sev, text) { (code), (azos_u8)(sev), #name, (text) },

/** Kernel catalogue: X(name, code, severity, meaning). */
#define AZOS_KERNEL_FAULTS(X)                                                                   \
    X(AZOS_FLT_FRAME_OVERRUN, 0x0001u, AZOS_SEV_CAUTION,                                        \
      "Tick arrived before the previous tick's work finished. Detail: ticks pending.")          \
    X(AZOS_FLT_BUDGET, 0x0002u, AZOS_SEV_CAUTION,                                               \
      "Process exceeded its execution budget. Detail: execution time, us.")                     \
    X(AZOS_FLT_SEQUENCE, 0x0003u, AZOS_SEV_WARNING,                                             \
      "Critical process missed releases in a major frame. Detail: releases missed.")            \
    X(AZOS_FLT_STACK, 0x0004u, AZOS_SEV_WARNING,                                                \
      "Process used more stack than its budget. Detail: bytes used.")                           \
    X(AZOS_FLT_PORT_ACCESS, 0x0010u, AZOS_SEV_WARNING,                                          \
      "Partition used a port it does not own. Detail: port index.")                             \
    X(AZOS_FLT_PORT_OVERFLOW, 0x0011u, AZOS_SEV_ADVISORY,                                       \
      "Queuing port full; message discarded. Detail: port index.")                              \
    X(AZOS_FLT_MEM_BUFFER, 0x0020u, AZOS_SEV_WARNING,                                           \
      "Service buffer outside the caller's memory rights. Detail: region, +0x100 for a write.") \
    X(AZOS_FLT_MEM_FAULT, 0x0021u, AZOS_SEV_WARNING,                                            \
      "Memory protection fault signalled by the port. Detail: region, +0x100 for a write.")     \
    X(AZOS_FLT_CONFIG_CHECK, 0x0030u, AZOS_SEV_FATAL,                                           \
      "Configuration tables changed (on-demand check). Detail: CRC found.")                     \
    X(AZOS_FLT_CBIT_RAM, 0x0040u, AZOS_SEV_FATAL,                                               \
      "CBIT RAM March test failed. Detail: area index x 2^24 + byte offset of the word.")       \
    X(AZOS_FLT_CBIT_CODE, 0x0041u, AZOS_SEV_FATAL,                                              \
      "CBIT code image CRC differs from the reference. Detail: CRC found.")                     \
    X(AZOS_FLT_CBIT_CONFIG, 0x0042u, AZOS_SEV_FATAL,                                            \
      "CBIT configuration CRC differs from the one at initialisation. Detail: CRC found.")      \
    X(AZOS_FLT_CBIT_CPU, 0x0043u, AZOS_SEV_FATAL,                                               \
      "CBIT processor known-answer test failed. Detail: number of the failing check.")          \
    X(AZOS_FLT_CBIT_TIMER, 0x0044u, AZOS_SEV_WARNING,                                           \
      "CBIT tick count drifted from the reference clock. Detail: drift, us.")                   \
    X(AZOS_FLT_CBIT_WDG, 0x0045u, AZOS_SEV_WARNING,                                             \
      "CBIT watchdog serviced outside its window. Detail: interval or age, us.")                \
    X(AZOS_FLT_CBIT_STACK, 0x0046u, AZOS_SEV_WARNING,                                           \
      "CBIT stack high-water mark above budget or guard overwritten. Detail: process index.")   \
    X(AZOS_FLT_CBIT_TRAP, 0x0047u, AZOS_SEV_WARNING,                                            \
      "CBIT unexpected processor traps counted by the port. Detail: new traps.")                \
    X(AZOS_FLT_LOG_OVERFLOW, 0x0060u, AZOS_SEV_ADVISORY,                                        \
      "Fault log full; oldest record overwritten. Detail: records overwritten so far.")         \
    X(AZOS_FLT_ACTIVE_FULL, 0x0061u, AZOS_SEV_ADVISORY,                                         \
      "Active-fault table full; fault logged without de-duplication. Detail: its code.")        \
    X(AZOS_FLT_CODE_UNKNOWN, 0x0062u, AZOS_SEV_CAUTION,                                         \
      "Fault code in no catalogue. Detail: the code.")                                          \
    X(AZOS_FLT_NVM_WRITE, 0x0063u, AZOS_SEV_CAUTION,                                            \
      "Fault record could not be written to non-volatile memory. Detail: NVM offset.")          \
    X(AZOS_FLT_NVM_LOST, 0x0064u, AZOS_SEV_ADVISORY,                                            \
      "Fault records overwritten before reaching non-volatile memory. Detail: records lost.")   \
    X(AZOS_FLT_REPORTED_BUDGET, 0x0080u, AZOS_SEV_CAUTION,                                      \
      "Budget error reported through azos_hm_report. Detail: as reported.")                     \
    X(AZOS_FLT_REPORTED_FRAME, 0x0081u, AZOS_SEV_CAUTION,                                       \
      "Frame overrun reported through azos_hm_report. Detail: as reported.")                    \
    X(AZOS_FLT_REPORTED_ACCESS, 0x0082u, AZOS_SEV_WARNING,                                      \
      "Access error reported through azos_hm_report. Detail: as reported.")                     \
    X(AZOS_FLT_REPORTED_OVERFLOW, 0x0083u, AZOS_SEV_ADVISORY,                                   \
      "Port overflow reported through azos_hm_report. Detail: as reported.")                    \
    X(AZOS_FLT_REPORTED_SEQUENCE, 0x0084u, AZOS_SEV_WARNING,                                    \
      "Sequence error reported through azos_hm_report. Detail: as reported.")                   \
    X(AZOS_FLT_REPORTED_APPLICATION, 0x0085u, AZOS_SEV_CAUTION,                                 \
      "Application error reported through azos_hm_report. Detail: as reported.")                \
    X(AZOS_FLT_REPORTED_NUMERIC, 0x0086u, AZOS_SEV_CAUTION,                                     \
      "Numeric error reported through azos_hm_report. Detail: as reported.")                    \
    X(AZOS_FLT_REPORTED_HARDWARE, 0x0087u, AZOS_SEV_FATAL,                                      \
      "Hardware error reported through azos_hm_report. Detail: as reported.")                   \
    X(AZOS_FLT_REPORTED_CONFIG, 0x0088u, AZOS_SEV_FATAL,                                        \
      "Configuration error reported through azos_hm_report. Detail: as reported.")              \
    X(AZOS_FLT_REPORTED_MEMORY, 0x0089u, AZOS_SEV_WARNING,                                      \
      "Memory error reported through azos_hm_report. Detail: as reported.")                     \
    X(AZOS_FLT_REPORTED_STACK, 0x008Au, AZOS_SEV_WARNING,                                       \
      "Stack error reported through azos_hm_report. Detail: as reported.")                      \
    X(AZOS_FLT_REPORTED_IMAGE, 0x008Bu, AZOS_SEV_FATAL,                                         \
      "Code image error reported through azos_hm_report. Detail: as reported.")

/** Kernel fault codes. */
enum { AZOS_KERNEL_FAULTS(AZOS_FAULT_ENUM) AZOS_FLT_END_ };

/** First code of the codes for errors reported through azos_hm_report (plus the error class). */
#define AZOS_FLT_REPORTED_FIRST 0x0080u

/* ---- Fault record source field ----------------------------------------------------------- */

/** Bit position of the lane (module) number in a fault source. */
#define AZOS_SRC_LANE_SHIFT 12u
/** Bit position of the partition in a fault source. */
#define AZOS_SRC_PART_SHIFT 8u
/** Mask of the lane and partition parts of a fault source (after the shift). */
#define AZOS_SRC_NIBBLE 0x0Fu
/** Mask of the process part of a fault source. */
#define AZOS_SRC_PROC_MASK 0xFFu
/** Partition part of a fault source when no partition was running. */
#define AZOS_SRC_NO_PART 0x0Fu
/** Largest lane (module) number. */
#define AZOS_MAX_MODULE_ID 15u

/* ---- Fault log in non-volatile memory -------------------------------------------------------- */

/** Bytes of the NVM log header: magic, format, depth, records written, reserved, CRC-16. */
#define AZOS_FAULT_NVM_HEADER_BYTES 16u
/** Bytes of one record in NVM: the 8 fields with the function name's CRC-16, then a CRC-16. */
#define AZOS_FAULT_NVM_RECORD_BYTES 26u
/** Bytes of a record covered by its CRC-16. */
#define AZOS_FAULT_RECORD_CRC_BYTES 24u
/** Magic number of the NVM log header ("AZFL"). */
#define AZOS_FAULT_NVM_MAGIC 0x4C465A41u
/** Format of the NVM log. */
#define AZOS_FAULT_NVM_FORMAT 1u
/** Initial value of the CRC-16 (CCITT, polynomial 0x1021). */
#define AZOS_CRC16_INIT 0xFFFFu
/** Polynomial of the CRC-16 (CCITT). */
#define AZOS_CRC16_POLY 0x1021u
/** Longest function name covered by the name CRC. */
#define AZOS_FAULT_NAME_MAX 64u

/* ---- Continuous built-in test (CBIT) -------------------------------------------------------- */

/** CBIT tests. */
typedef enum {
    AZOS_CBIT_RAM = 0, /**< Transparent March C- test of the AZOS instance and memory regions. */
    AZOS_CBIT_CODE,    /**< CRC-32 of the code image against the reference. */
    AZOS_CBIT_CONFIG,  /**< CRC-32 of the configuration tables against initialisation. */
    AZOS_CBIT_CPU,     /**< Known-answer tests of the integer unit and the FPU. */
    AZOS_CBIT_TIMER,   /**< Tick count against the port's reference clock. */
    AZOS_CBIT_WDG,     /**< Watchdog service interval inside its window. */
    AZOS_CBIT_STACK,   /**< Stack high-water marks against budgets; stack guard intact. */
    AZOS_CBIT_TRAP,    /**< Unexpected traps counted by the port. */
    AZOS_CBIT_COUNT    /**< Number of CBIT tests. */
} azos_cbit_id_t;

/** CBIT selection bits (azos_config_t.cbit). */
#define AZOS_CBIT_MASK_RAM 0x01u
#define AZOS_CBIT_MASK_CODE 0x02u
#define AZOS_CBIT_MASK_CONFIG 0x04u
#define AZOS_CBIT_MASK_CPU 0x08u
#define AZOS_CBIT_MASK_TIMER 0x10u
#define AZOS_CBIT_MASK_WDG 0x20u
#define AZOS_CBIT_MASK_STACK 0x40u
#define AZOS_CBIT_MASK_TRAP 0x80u
#define AZOS_CBIT_MASK_ALL 0xFFu

/** Shortest interval between two steps of each CBIT test, in ticks. */
#define AZOS_CBIT_PERIOD_RAM 1u
#define AZOS_CBIT_PERIOD_CODE 1u
#define AZOS_CBIT_PERIOD_CONFIG 2u
#define AZOS_CBIT_PERIOD_CPU 40u
#define AZOS_CBIT_PERIOD_TIMER 40u
#define AZOS_CBIT_PERIOD_WDG 40u
#define AZOS_CBIT_PERIOD_STACK 160u
#define AZOS_CBIT_PERIOD_TRAP 160u

/** Largest difference between the tick time and the reference clock over one timer check. */
#define AZOS_CBIT_TIMER_TOL_US 625u
/** Watchdog service window: shortest and longest interval between two services, us. */
#define AZOS_CBIT_WDG_MIN_US (AZOS_MAJOR_US / 2u)
#define AZOS_CBIT_WDG_MAX_US (AZOS_MAJOR_US * 2u)
/** Bytes of one RAM test word. */
#define AZOS_CBIT_WORD_BYTES 4u
/** Number of known-answer checks of the processor test. */
#define AZOS_CBIT_CPU_CHECKS 16u
/** Detail of a CBIT result that has no reference to check against. */
#define AZOS_CBIT_NO_REFERENCE (-1)

#endif /* AZOS_FAULTS_H */
