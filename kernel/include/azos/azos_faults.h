/**
 * @file azos_faults.h
 * @brief Central fault catalogue of the AZOS kernel and the fault record layout.
 *
 * Every point that detects a fault has its own code. A catalogue entry gives the code, its
 * severity, its name and its meaning, including what the record's detail field holds. The fault
 * log (azos_fault_raise, AZOS_FAULT) looks the severity up in the catalogue.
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
 * // fcs_faults.h: the catalogue, one X() entry per detection point
 * #define FCS_FAULTS(X) \
 *     X(FCS_FLT_IMU_MISCOMPARE, 0x2001u, AZOS_SEV_CAUTION, "IMU miscompare. Detail: lane.")
 * enum { FCS_FAULTS(AZOS_FAULT_ENUM) FCS_FLT_END_ };
 *
 * // fcs_faults.c: the table given to AZOS
 * const azos_fault_def_t fcs_fault_table[] = { FCS_FAULTS(AZOS_FAULT_DEF) };
 *
 * // configuration: cfg.faults = fcs_fault_table; cfg.n_faults = number of entries;
 * // each .c file:  #define AZOS_FILE_ID AZOS_FILE_FCS_NAV   (azos_files.h)
 * // detection:     (void)AZOS_FAULT(os, FCS_FLT_IMU_MISCOMPARE, lane);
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
    azos_u16 code;            /**< Fault code. */
    azos_u8 severity;         /**< azos_severity_t. */
    const azos_char *name;    /**< Symbolic name. */
    const azos_char *meaning; /**< Meaning and content of the detail field. */
} azos_fault_def_t;

/** First code of the HAL catalogue; codes below belong to the kernel. */
#define AZOS_FAULT_HAL_FIRST 0x1000u
/** First code of the flight software catalogue. */
#define AZOS_FAULT_APP_FIRST 0x2000u
/** Last code of the flight software catalogue. */
#define AZOS_FAULT_APP_LAST 0x7FFFu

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
    X(AZOS_FLT_DEADLINE, 0x0005u, AZOS_SEV_CAUTION,                                             \
      "Tick's work ended after the frame deadline, real time. Detail: tick age at the end, us.") \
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
      "CBIT code image CRC differs from the boot reference. Detail: CRC found.")                \
    X(AZOS_FLT_CBIT_CONFIG, 0x0042u, AZOS_SEV_FATAL,                                            \
      "CBIT configuration CRC differs from the one at initialisation. Detail: CRC found.")      \
    X(AZOS_FLT_CBIT_CPU, 0x0043u, AZOS_SEV_FATAL,                                               \
      "CBIT processor known-answer test failed. Detail: number of the first failing check.")    \
    X(AZOS_FLT_CBIT_TIMER, 0x0044u, AZOS_SEV_WARNING,                                           \
      "CBIT tick time drifted from the port's reference clock. Detail: drift, us.")             \
    X(AZOS_FLT_CBIT_WDG, 0x0045u, AZOS_SEV_WARNING,                                             \
      "CBIT watchdog serviced outside its window, or not seen by the watchdog. Detail: us.")    \
    X(AZOS_FLT_CBIT_STACK, 0x0046u, AZOS_SEV_WARNING,                                           \
      "CBIT stack high-water mark above budget (detail: process) or guard word lost (0x100+).") \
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

/** Severity given to a fault whose code is in no catalogue. */
#define AZOS_FAULT_UNKNOWN_SEV AZOS_SEV_WARNING

/** Code of an error reported through azos_hm_report: this plus the error class. */
#define AZOS_FLT_REPORTED_FIRST 0x0080u

/** Detail flag of a memory fault: the refused access was a write. */
#define AZOS_FLT_DETAIL_WRITE 0x100u
/** Detail flag of a CBIT stack fault: a guard word, not a process, failed. */
#define AZOS_FLT_DETAIL_GUARD 0x100u
/** Region detail of a memory fault when no region is involved. */
#define AZOS_FLT_NO_REGION 0xFFu

/* ---- Fault source field: lane (4 bits), partition (4 bits), process (8 bits) ------------- */

/** Bit position of the lane (module) number in a fault source. */
#define AZOS_SRC_LANE_SHIFT 12u
/** Bit position of the partition in a fault source. */
#define AZOS_SRC_PART_SHIFT 8u
/** Mask of the lane and partition parts of a fault source, after the shift. */
#define AZOS_SRC_NIBBLE 0x0Fu
/** Mask of the process part of a fault source. */
#define AZOS_SRC_PROC_MASK 0xFFu
/** Partition part of a fault source when no partition was running. */
#define AZOS_SRC_NO_PART 0x0Fu
/** Largest lane (module) number. */
#define AZOS_MAX_MODULE_ID 15u

/* ---- Fault record encoding (non-volatile memory and record CRC) --------------------------- */

/**
 * Encoded record, little-endian, 26 bytes:
 *
 * | Bytes | Field                                  |
 * |-------|----------------------------------------|
 * | 0-7   | time, us since power-up                |
 * | 8-9   | code                                   |
 * | 10    | severity                               |
 * | 11    | 0 (reserved)                           |
 * | 12-13 | source                                 |
 * | 14-15 | file ID                                |
 * | 16-17 | CRC-16 of the function name            |
 * | 18-19 | line                                   |
 * | 20-23 | detail                                 |
 * | 24-25 | CRC-16 of bytes 0-23 (the record CRC)  |
 */
#define AZOS_FAULT_REC_BYTES 26u
/** Bytes of an encoded record covered by its CRC. */
#define AZOS_FAULT_REC_CRC_BYTES 24u
/** Byte offsets of the encoded record fields. */
#define AZOS_FAULT_REC_TIME 0u
#define AZOS_FAULT_REC_CODE 8u
#define AZOS_FAULT_REC_SEV 10u
#define AZOS_FAULT_REC_RESERVED 11u
#define AZOS_FAULT_REC_SOURCE 12u
#define AZOS_FAULT_REC_FILE 14u
#define AZOS_FAULT_REC_FUNC 16u
#define AZOS_FAULT_REC_LINE 18u
#define AZOS_FAULT_REC_DETAIL 20u
#define AZOS_FAULT_REC_CRC 24u

/**
 * Header of the fault log in non-volatile memory, little-endian, 16 bytes: magic (0-3),
 * format (4-5), depth in records (6-7), records ever written (8-11), 0 (12-13), CRC-16 of
 * bytes 0-13 (14-15). The records follow it as a ring of `depth` slots.
 */
#define AZOS_FAULT_NVM_HDR_BYTES 16u
#define AZOS_FAULT_NVM_HDR_MAGIC 0u
#define AZOS_FAULT_NVM_HDR_FORMAT 4u
#define AZOS_FAULT_NVM_HDR_DEPTH 6u
#define AZOS_FAULT_NVM_HDR_WRITTEN 8u
#define AZOS_FAULT_NVM_HDR_RESERVED 12u
#define AZOS_FAULT_NVM_HDR_CRC 14u
/** Magic number of the header ("AZFK": AZOS fault log, kernel). */
#define AZOS_FAULT_NVM_MAGIC 0x4B465A41u
/** Format of the non-volatile fault log. */
#define AZOS_FAULT_NVM_FORMAT 1u

/** CRC-16/CCITT-FALSE: polynomial 0x1021, initial value 0xFFFF, no reflection, no final XOR. */
#define AZOS_CRC16_INIT 0xFFFFu
#define AZOS_CRC16_POLY 0x1021u
/** Longest function name covered by the name CRC, characters. */
#define AZOS_FAULT_NAME_MAX 64u

#endif /* AZOS_FAULTS_H */
