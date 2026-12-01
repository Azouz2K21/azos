/* GENERATED from faults/kernel.ini by tools/gen_faults.py - do not edit. */
/**
 * @file azos_faults.h
 * @brief Central fault catalogue of the AZOS kernel.
 *
 * Every point that detects a fault has its own code. A catalogue entry gives the code, its
 * severity, its name and its meaning, including what the record's detail field holds. The fault
 * log (azos_fault_raise, AZOS_FAULT) looks the severity up in the catalogue. The constants of the
 * fault log (code ranges, source field, record layout) are in azos_fault_params.h.
 *
 * Code ranges:
 *
 * | Range         | Catalogue                                         |
 * |---------------|---------------------------------------------------|
 * | 0x0001-0x0FFF | kernel and processor port (this file)             |
 * | 0x1000-0x1FFF | HAL                                               |
 * | 0x2000-0x7FFF | flight software                                   |
 *
 * Pattern for another component (its catalogue is a file faults/<name>.ini of the fault
 * catalogue database, which generates the X() list):
 *
 * @code
 * // app_faults.h: the catalogue, one X() entry per detection point
 * #define APP_FAULTS(X) \
 *     X(APP_FLT_IMU_MISCOMPARE, 0x2001u, AZOS_SEV_CAUTION, "IMU miscompare. Detail: lane.")
 * enum { APP_FAULTS(AZOS_FAULT_ENUM) APP_FLT_END_ };
 *
 * // app_faults.c: the table given to AZOS
 * const azos_fault_def_t app_fault_table[] = { APP_FAULTS(AZOS_FAULT_DEF) };
 *
 * // configuration: cfg.faults = app_fault_table; cfg.n_faults = number of entries;
 * // each .c file:  #define AZOS_FILE_ID AZOS_FILE_FCS_NAV   (azos_files.h)
 * // detection:     (void)AZOS_FAULT(os, APP_FLT_IMU_MISCOMPARE, lane);
 * @endcode
 *
 * Code space: AZOS fault log (azos_fault_raise, AZOS_FAULT): kernel range 0x0001-0x0FFF. Every
 * code, its severity, text, detection, crew alert and maintenance message is defined in
 * faults/kernel.ini; change it there and run python tools/gen_faults.py
 * (docs/design/fault-catalogue.md).
 */
#ifndef AZOS_FAULTS_H
#define AZOS_FAULTS_H

#include "azos/azos_types.h"
#include "azos/azos_fault_params.h"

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

/** Expand a catalogue entry into an enumeration constant. */
#define AZOS_FAULT_ENUM(name, code, sev, text) name = (code),
/** Expand a catalogue entry into an azos_fault_def_t initialiser. */
#define AZOS_FAULT_DEF(name, code, sev, text) { (code), (azos_u8)(sev), #name, (text) },

/**
 * Kernel catalogue: X(name, code, severity, meaning).
 *
 * @llr LLR-AZOS-CAT-001 AZOS_KERNEL_FAULTS shall list every fault of the kernel catalogue
 *      faults/kernel.ini, in its order, with the code, severity and meaning written there.
 * @trace HLR-AZOS-061
 */
#define AZOS_KERNEL_FAULTS(X)                                                                      \
    X(AZOS_FLT_FRAME_OVERRUN, 0x0001u, AZOS_SEV_CAUTION,                                           \
      "Tick arrived before the previous tick's work finished. Detail: ticks pending.")             \
    X(AZOS_FLT_BUDGET, 0x0002u, AZOS_SEV_CAUTION,                                                  \
      "Process exceeded its execution budget. Detail: execution time, us.")                        \
    X(AZOS_FLT_SEQUENCE, 0x0003u, AZOS_SEV_WARNING,                                                \
      "Critical process missed releases in a major frame. Detail: releases missed.")               \
    X(AZOS_FLT_STACK, 0x0004u, AZOS_SEV_WARNING,                                                   \
      "Process used more stack than its budget. Detail: bytes used.")                              \
    X(AZOS_FLT_DEADLINE, 0x0005u, AZOS_SEV_CAUTION,                                                \
      "Tick's work ended after the frame deadline, real time. Detail: tick age at the end, us.")   \
    X(AZOS_FLT_PORT_ACCESS, 0x0010u, AZOS_SEV_WARNING,                                             \
      "Partition used a port it does not own. Detail: port index.")                                \
    X(AZOS_FLT_PORT_OVERFLOW, 0x0011u, AZOS_SEV_ADVISORY,                                          \
      "Queuing port full; message discarded. Detail: port index.")                                 \
    X(AZOS_FLT_MEM_BUFFER, 0x0020u, AZOS_SEV_WARNING,                                              \
      "Service buffer outside the caller's memory rights. Detail: region, +0x100 for a write.")    \
    X(AZOS_FLT_MEM_FAULT, 0x0021u, AZOS_SEV_WARNING,                                               \
      "Memory protection fault signalled by the port. Detail: region, +0x100 for a write.")        \
    X(AZOS_FLT_CONFIG_CHECK, 0x0030u, AZOS_SEV_FATAL,                                              \
      "Configuration tables changed (on-demand check). Detail: CRC found.")                        \
    X(AZOS_FLT_CBIT_RAM, 0x0040u, AZOS_SEV_FATAL,                                                  \
      "CBIT RAM March test failed. Detail: area index x 2^24 + byte offset of the word.")          \
    X(AZOS_FLT_CBIT_CODE, 0x0041u, AZOS_SEV_FATAL,                                                 \
      "CBIT code image CRC differs from the boot reference. Detail: CRC found.")                   \
    X(AZOS_FLT_CBIT_CONFIG, 0x0042u, AZOS_SEV_FATAL,                                               \
      "CBIT configuration CRC differs from the one at initialisation. Detail: CRC found.")         \
    X(AZOS_FLT_CBIT_CPU, 0x0043u, AZOS_SEV_FATAL,                                                  \
      "CBIT processor known-answer test failed. Detail: number of the first failing check.")       \
    X(AZOS_FLT_CBIT_TIMER, 0x0044u, AZOS_SEV_WARNING,                                              \
      "CBIT tick time drifted from the port's reference clock. Detail: drift, us.")                \
    X(AZOS_FLT_CBIT_WDG, 0x0045u, AZOS_SEV_WARNING,                                                \
      "CBIT watchdog serviced outside its window, or not seen by the watchdog. Detail: us.")       \
    X(AZOS_FLT_CBIT_STACK, 0x0046u, AZOS_SEV_WARNING,                                              \
      "CBIT stack high-water mark above budget (detail: process) or guard word lost (0x100+).")    \
    X(AZOS_FLT_CBIT_TRAP, 0x0047u, AZOS_SEV_WARNING,                                               \
      "CBIT unexpected processor traps counted by the port. Detail: new traps.")                   \
    X(AZOS_FLT_LOG_OVERFLOW, 0x0060u, AZOS_SEV_ADVISORY,                                           \
      "Fault log full; oldest record overwritten. Detail: records overwritten so far.")            \
    X(AZOS_FLT_ACTIVE_FULL, 0x0061u, AZOS_SEV_ADVISORY,                                            \
      "Active-fault table full; fault logged without de-duplication. Detail: its code.")           \
    X(AZOS_FLT_CODE_UNKNOWN, 0x0062u, AZOS_SEV_CAUTION,                                            \
      "Fault code in no catalogue. Detail: the code.")                                             \
    X(AZOS_FLT_NVM_WRITE, 0x0063u, AZOS_SEV_CAUTION,                                               \
      "Fault record could not be written to non-volatile memory. Detail: NVM offset.")             \
    X(AZOS_FLT_NVM_LOST, 0x0064u, AZOS_SEV_ADVISORY,                                               \
      "Fault records overwritten before reaching non-volatile memory. Detail: records lost.")      \
    X(AZOS_FLT_REPORTED_BUDGET, 0x0080u, AZOS_SEV_CAUTION,                                         \
      "Budget error reported through azos_hm_report. Detail: as reported.")                        \
    X(AZOS_FLT_REPORTED_FRAME, 0x0081u, AZOS_SEV_CAUTION,                                          \
      "Frame overrun reported through azos_hm_report. Detail: as reported.")                       \
    X(AZOS_FLT_REPORTED_ACCESS, 0x0082u, AZOS_SEV_WARNING,                                         \
      "Access error reported through azos_hm_report. Detail: as reported.")                        \
    X(AZOS_FLT_REPORTED_OVERFLOW, 0x0083u, AZOS_SEV_ADVISORY,                                      \
      "Port overflow reported through azos_hm_report. Detail: as reported.")                       \
    X(AZOS_FLT_REPORTED_SEQUENCE, 0x0084u, AZOS_SEV_WARNING,                                       \
      "Sequence error reported through azos_hm_report. Detail: as reported.")                      \
    X(AZOS_FLT_REPORTED_APPLICATION, 0x0085u, AZOS_SEV_CAUTION,                                    \
      "Application error reported through azos_hm_report. Detail: as reported.")                   \
    X(AZOS_FLT_REPORTED_NUMERIC, 0x0086u, AZOS_SEV_CAUTION,                                        \
      "Numeric error reported through azos_hm_report. Detail: as reported.")                       \
    X(AZOS_FLT_REPORTED_HARDWARE, 0x0087u, AZOS_SEV_FATAL,                                         \
      "Hardware error reported through azos_hm_report. Detail: as reported.")                      \
    X(AZOS_FLT_REPORTED_CONFIG, 0x0088u, AZOS_SEV_FATAL,                                           \
      "Configuration error reported through azos_hm_report. Detail: as reported.")                 \
    X(AZOS_FLT_REPORTED_MEMORY, 0x0089u, AZOS_SEV_WARNING,                                         \
      "Memory error reported through azos_hm_report. Detail: as reported.")                        \
    X(AZOS_FLT_REPORTED_STACK, 0x008Au, AZOS_SEV_WARNING,                                          \
      "Stack error reported through azos_hm_report. Detail: as reported.")                         \
    X(AZOS_FLT_REPORTED_IMAGE, 0x008Bu, AZOS_SEV_FATAL,                                            \
      "Code image error reported through azos_hm_report. Detail: as reported.")                    \
    X(AZOS_FLT_INIT_PORT, 0x0100u, AZOS_SEV_WARNING,                                               \
      "azos_init refused a missing port or one without an execution clock, watchdog or module "    \
      "reset service; the instance stays uninitialised. Detail: 0.")                               \
    X(AZOS_FLT_INIT_CONFIG, 0x0101u, AZOS_SEV_WARNING,                                             \
      "azos_init refused the configuration; the instance stays uninitialised. Detail: first "      \
      "check that failed (1 identification, 2 partitions, 3 processes, 4 tables, 5 schedules, "    \
      "6 regions, 7 fault catalogue).")                                                            \
    X(AZOS_FLT_START_STATE, 0x0102u, AZOS_SEV_ADVISORY,                                            \
      "azos_start called when the instance is not READY. Detail: kernel state.")                   \
    X(AZOS_FLT_PROCESS_STATS, 0x0103u, AZOS_SEV_ADVISORY,                                          \
      "azos_process_stats called without an output or for a process not configured. Detail: "      \
      "process index.")                                                                            \
    X(AZOS_FLT_PROCESS_ENABLE, 0x0104u, AZOS_SEV_ADVISORY,                                         \
      "azos_process_enable called for a process not configured. Detail: process index.")           \
    X(AZOS_FLT_PROCESS_CRITICAL, 0x0105u, AZOS_SEV_WARNING,                                        \
      "Request to disable a critical process refused. Detail: process index.")                     \
    X(AZOS_FLT_PART_RESTART_PARAM, 0x0110u, AZOS_SEV_ADVISORY,                                     \
      "azos_partition_restart called for a partition not configured. Detail: partition index.")    \
    X(AZOS_FLT_PART_RESTART_ACCESS, 0x0111u, AZOS_SEV_WARNING,                                     \
      "Partition asked to restart another partition. Detail: partition index.")                    \
    X(AZOS_FLT_PART_STOP_PARAM, 0x0112u, AZOS_SEV_ADVISORY,                                        \
      "azos_partition_stop called for a partition not configured. Detail: partition index.")       \
    X(AZOS_FLT_PART_STOP_ACCESS, 0x0113u, AZOS_SEV_WARNING,                                        \
      "Partition asked to stop another partition. Detail: partition index.")                       \
    X(AZOS_FLT_SCHED_SET_PARAM, 0x0118u, AZOS_SEV_ADVISORY,                                        \
      "azos_schedule_set called for a schedule not configured. Detail: schedule index.")           \
    X(AZOS_FLT_SCHED_SET_ACCESS, 0x0119u, AZOS_SEV_WARNING,                                        \
      "Partition without schedule-change authority asked for a module schedule. Detail: "          \
      "schedule index.")                                                                           \
    X(AZOS_FLT_SCHED_SET_STATE, 0x011Au, AZOS_SEV_ADVISORY,                                        \
      "azos_schedule_set called while the instance is HALTED. Detail: schedule index.")            \
    X(AZOS_FLT_SCHED_STATUS, 0x011Bu, AZOS_SEV_ADVISORY,                                           \
      "azos_schedule_status called without an output. Detail: 0.")                                 \
    X(AZOS_FLT_PORT_PARAM, 0x0120u, AZOS_SEV_ADVISORY,                                             \
      "Port service called for a port not configured or without a buffer. Detail: port index.")    \
    X(AZOS_FLT_PORT_KIND, 0x0121u, AZOS_SEV_ADVISORY,                                              \
      "Sampling service called for a queuing port, or a queuing service for a sampling port. "     \
      "Detail: port index.")                                                                       \
    X(AZOS_FLT_PORT_WRITE_SIZE, 0x0122u, AZOS_SEV_ADVISORY,                                        \
      "Sampling message empty or longer than the port's message size. Detail: length, bytes.")     \
    X(AZOS_FLT_PORT_READ_SIZE, 0x0123u, AZOS_SEV_ADVISORY,                                         \
      "Sampling read buffer smaller than the message held. Detail: message length, bytes.")        \
    X(AZOS_FLT_PORT_STALE, 0x0124u, AZOS_SEV_ADVISORY,                                             \
      "Sampling message older than the port's refresh period. Detail: port index.")                \
    X(AZOS_FLT_PORT_SEND_SIZE, 0x0125u, AZOS_SEV_ADVISORY,                                         \
      "Queuing message empty or longer than the port's message size. Detail: length, bytes.")      \
    X(AZOS_FLT_PORT_RECEIVE_SIZE, 0x0126u, AZOS_SEV_ADVISORY,                                      \
      "Queuing receive buffer smaller than the oldest message; the message stays queued. "         \
      "Detail: message length, bytes.")                                                            \
    X(AZOS_FLT_MEM_CHECK_PARAM, 0x0130u, AZOS_SEV_ADVISORY,                                        \
      "azos_mem_check called with a NULL address or a zero length. Detail: length, bytes.")        \
    X(AZOS_FLT_LOG_READ_PARAM, 0x0140u, AZOS_SEV_ADVISORY,                                         \
      "azos_fault_read called without an output. Detail: age asked for.")                          \
    X(AZOS_FLT_LOG_READ_AGE, 0x0141u, AZOS_SEV_ADVISORY,                                           \
      "azos_fault_read asked for a record older than the records held. Detail: age asked for.")    \
    X(AZOS_FLT_LOG_RECORD_CRC, 0x0142u, AZOS_SEV_CAUTION,                                          \
      "Fault record in RAM does not match its CRC. Detail: age of the record.")                    \
    X(AZOS_FLT_LOG_STATUS_PARAM, 0x0143u, AZOS_SEV_ADVISORY,                                       \
      "azos_fault_status called without an output. Detail: 0.")                                    \
    X(AZOS_FLT_LOG_ACTIVE_PARAM, 0x0144u, AZOS_SEV_ADVISORY,                                       \
      "azos_fault_active_read called without an output or for an index past the active-fault "     \
      "table. Detail: index.")                                                                     \
    X(AZOS_FLT_LOG_CLEAR_ACCESS, 0x0145u, AZOS_SEV_WARNING,                                        \
      "Caller without fault authority asked to clear a fault. Detail: its code.")                  \
    X(AZOS_FLT_LOG_CLEAR_UNKNOWN, 0x0146u, AZOS_SEV_ADVISORY,                                      \
      "Request to clear a fault that has no entry in the active-fault table. Detail: its code.")   \
    X(AZOS_FLT_LOG_CLEAR_ALL_ACCESS, 0x0147u, AZOS_SEV_WARNING,                                    \
      "Caller without fault authority asked to clear every fault. Detail: 0.")                     \
    X(AZOS_FLT_LOG_FLUSH_NO_NVM, 0x0148u, AZOS_SEV_ADVISORY,                                       \
      "azos_fault_flush called without non-volatile memory for the log. Detail: 0.")               \
    X(AZOS_FLT_LOG_FLUSH_INCOMPLETE, 0x0149u, AZOS_SEV_CAUTION,                                    \
      "Fault records still pending after a flush. Detail: records pending.")                       \
    X(AZOS_FLT_LOG_ERASE_ACCESS, 0x014Au, AZOS_SEV_WARNING,                                        \
      "Caller without fault authority asked to erase the fault log. Detail: 0.")                   \
    X(AZOS_FLT_LOG_NVM_READ_PARAM, 0x014Bu, AZOS_SEV_ADVISORY,                                     \
      "azos_fault_nvm_read called without an output. Detail: age asked for.")                      \
    X(AZOS_FLT_LOG_NVM_READ_NO_NVM, 0x014Cu, AZOS_SEV_ADVISORY,                                    \
      "azos_fault_nvm_read called without non-volatile memory for the log. Detail: age asked "     \
      "for.")                                                                                      \
    X(AZOS_FLT_LOG_NVM_READ_AGE, 0x014Du, AZOS_SEV_ADVISORY,                                       \
      "azos_fault_nvm_read asked for a record older than the records held. Detail: age asked "     \
      "for.")                                                                                      \
    X(AZOS_FLT_LOG_NVM_READ_FAIL, 0x014Eu, AZOS_SEV_CAUTION,                                       \
      "Non-volatile memory read of a fault record failed. Detail: NVM offset, bytes.")             \
    X(AZOS_FLT_LOG_NVM_RECORD_CRC, 0x014Fu, AZOS_SEV_CAUTION,                                      \
      "Fault record in non-volatile memory does not match its CRC. Detail: age of the record.")    \
    X(AZOS_FLT_HM_LOG_READ_PARAM, 0x0150u, AZOS_SEV_ADVISORY,                                      \
      "azos_log_read called without an output. Detail: age asked for.")                            \
    X(AZOS_FLT_HM_LOG_READ_AGE, 0x0151u, AZOS_SEV_ADVISORY,                                        \
      "azos_log_read asked for an event older than the events held. Detail: age asked for.")       \
    X(AZOS_FLT_IDENT_PARAM, 0x0158u, AZOS_SEV_ADVISORY,                                            \
      "azos_ident called without an output. Detail: 0.")                                           \
    X(AZOS_FLT_CBIT_RESULT_PARAM, 0x0159u, AZOS_SEV_ADVISORY,                                      \
      "azos_cbit_result called without an output or for a test that does not exist. Detail: "      \
      "test number.")                                                                              \
    X(AZOS_FLT_CBIT_INJECT_PARAM, 0x015Au, AZOS_SEV_ADVISORY,                                      \
      "azos_cbit_cpu_inject called for a processor check that does not exist. Detail: check "      \
      "number.")

/** Kernel fault codes. */
enum { AZOS_KERNEL_FAULTS(AZOS_FAULT_ENUM) AZOS_FLT_END_ };

#endif /* AZOS_FAULTS_H */
