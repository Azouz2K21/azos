/**
 * @file azos.h
 * @brief AZOS public interface.
 *
 * AZOS is a time-triggered, partitioned real-time operating system for flight-critical
 * software. Its model follows ARINC 653:
 *
 * - Time is counted in ticks, minor frames and major frames.
 * - Processes are released by a static schedule table at a fixed tick of chosen minor frames
 *   and run to completion.
 * - Processes belong to partitions. Each partition owns fixed tick windows (time
 *   partitioning) and may use only the ports configured for it (space partitioning at the
 *   interface).
 * - Partitions exchange data through sampling and queuing ports.
 * - A health monitor applies a configured recovery action to every detected error.
 * - The hardware watchdog is serviced only when every critical process ran as scheduled.
 * - Several module schedules may be configured; the active one is changed at a major-frame
 *   boundary (ARINC 653 Part 2).
 * - Memory regions are owned by partitions. The port's memory protection unit is programmed
 *   at every partition switch, and buffers passed to AZOS services are checked against the
 *   caller's rights (space partitioning in memory).
 * - Stack use and processor time per partition are monitored, and continuous built-in tests
 *   (CBIT) of RAM, code, configuration, processor, timer, watchdog, stacks and traps run in
 *   slack time.
 * - Every detected fault is recorded once, where it was detected (file, function, line), in a
 *   fault log with an active-fault table, kept in non-volatile memory when the port has some.
 * - Every type is a project type of azos_types.h, mapped by the processor port.
 *
 * All state is held in a caller-provided ::azos_t instance; there is no dynamic memory.
 * Requirements: docs/do178c/SRS-HLR.md (HLR-AZOS-*) and the low-level requirements in the
 * Doxygen block of each function (LLR-AZOS-*).
 */
#ifndef AZOS_H
#define AZOS_H

#include "azos/azos_types.h"

#include "azos/azos_faults.h"
#include "azos/azos_files.h"
#include "azos/azos_limits.h"

#ifdef __cplusplus
extern "C" {
#endif

/** AZOS version string. */
#define AZOS_VERSION "1.1.0"

/* The configuration format accepted by this kernel (azos_config_t.format), AZOS_CONFIG_FORMAT,
   is a parameter of azos_limits.h. */

/** Partition identifier used when no partition is running. */
#define AZOS_NO_PARTITION AZOS_U8_MAX

/** Bit of schedule-table entry i in a schedule's process set. */
#define AZOS_PROC_BIT(i) ((azos_u64)1u << (i))

/** Continuous built-in tests (CBIT), run by AZOS in slack time. */
typedef enum {
    AZOS_CBIT_RAM = 0, /**< Transparent March C- test of the AZOS instance and the regions. */
    AZOS_CBIT_CODE,    /**< CRC-32 of the code image against the reference taken at boot. */
    AZOS_CBIT_CONFIG,  /**< CRC-32 of the configuration tables against initialisation. */
    AZOS_CBIT_CPU,     /**< Known-answer tests of the integer unit, FPU and registers. */
    AZOS_CBIT_TIMER,   /**< Tick time against the port's reference clock. */
    AZOS_CBIT_WDG,     /**< Watchdog service interval and the watchdog's own view. */
    AZOS_CBIT_STACK,   /**< Stack high-water marks against budgets; instance guard words. */
    AZOS_CBIT_TRAP,    /**< Unexpected processor traps counted by the port. */
    AZOS_CBIT_COUNT    /**< Number of CBIT tests. */
} azos_cbit_id_t;

/** CBIT selection bits (azos_config_t.cbit): bit n selects test n. */
#define AZOS_CBIT_MASK_RAM (1u << AZOS_CBIT_RAM)
#define AZOS_CBIT_MASK_CODE (1u << AZOS_CBIT_CODE)
#define AZOS_CBIT_MASK_CONFIG (1u << AZOS_CBIT_CONFIG)
#define AZOS_CBIT_MASK_CPU (1u << AZOS_CBIT_CPU)
#define AZOS_CBIT_MASK_TIMER (1u << AZOS_CBIT_TIMER)
#define AZOS_CBIT_MASK_WDG (1u << AZOS_CBIT_WDG)
#define AZOS_CBIT_MASK_STACK (1u << AZOS_CBIT_STACK)
#define AZOS_CBIT_MASK_TRAP (1u << AZOS_CBIT_TRAP)
#define AZOS_CBIT_MASK_ALL ((1u << AZOS_CBIT_COUNT) - 1u)

/** Verdict of a CBIT test. */
typedef enum {
    AZOS_CBIT_NOT_RUN = 0,  /**< No complete check yet. */
    AZOS_CBIT_PASS,         /**< Last complete check passed. */
    AZOS_CBIT_FAIL,         /**< Last complete check failed. */
    AZOS_CBIT_UNAVAILABLE   /**< Not selected, or the port lacks what the test needs. */
} azos_cbit_verdict_t;

/** Return status of AZOS services. */
typedef enum {
    AZOS_OK = 0,      /**< Success. */
    AZOS_E_PARAM,     /**< Invalid argument. */
    AZOS_E_CONFIG,    /**< Invalid configuration. */
    AZOS_E_STATE,     /**< Service not allowed in the current state. */
    AZOS_E_ACCESS,    /**< Caller's partition may not use this object. */
    AZOS_E_FULL,      /**< Queue full; message discarded. */
    AZOS_E_EMPTY,     /**< No message available. */
    AZOS_E_SIZE,      /**< Message larger than the port allows. */
    AZOS_E_STALE,     /**< Sampling message older than its refresh period. */
    AZOS_E_CRC        /**< Stored data failed its CRC check. */
} azos_status_t;

/** Kernel state. */
typedef enum {
    AZOS_STATE_UNINIT = 0, /**< Not initialised. */
    AZOS_STATE_READY,      /**< Configuration validated, not started. */
    AZOS_STATE_RUNNING,    /**< Dispatching. */
    AZOS_STATE_HALTED      /**< Stopped after a module-level reset request. */
} azos_state_t;

/** Partition operating mode. */
typedef enum {
    AZOS_PART_IDLE = 0,    /**< Stopped; processes are not released. */
    AZOS_PART_COLD_START,  /**< Initialising after power-up. */
    AZOS_PART_WARM_START,  /**< Initialising after a restart. */
    AZOS_PART_NORMAL       /**< Processes released by the schedule. */
} azos_part_mode_t;

/** Kind of partition start passed to the partition initialisation hook. */
typedef enum {
    AZOS_START_COLD = 0, /**< First start after power-up. */
    AZOS_START_WARM      /**< Restart by the health monitor or the application. */
} azos_start_t;

/** Error classes handled by the health monitor. */
typedef enum {
    AZOS_ERR_BUDGET = 0,     /**< Process exceeded its execution budget. */
    AZOS_ERR_FRAME_OVERRUN,  /**< Tick arrived before the previous tick's work finished. */
    AZOS_ERR_ACCESS,         /**< Partition used a port it does not own. */
    AZOS_ERR_PORT_OVERFLOW,  /**< Queuing port full. */
    AZOS_ERR_SEQUENCE,       /**< Critical process missed a scheduled release. */
    AZOS_ERR_APPLICATION,    /**< Error reported by the application. */
    AZOS_ERR_NUMERIC,        /**< Numeric error reported by the application. */
    AZOS_ERR_HARDWARE,       /**< Hardware error reported by the port or HAL. */
    AZOS_ERR_CONFIG_CRC,     /**< Configuration tables changed after start. */
    AZOS_ERR_MEMORY,         /**< Partition accessed memory outside its rights. */
    AZOS_ERR_STACK,          /**< Process used more stack than its budget. */
    AZOS_ERR_IMAGE,          /**< Code image changed after its first background check. */
    AZOS_ERR_COUNT           /**< Number of error classes. */
} azos_error_t;

/** Recovery actions of the health monitor. */
typedef enum {
    AZOS_ACT_IGNORE = 0,          /**< Count only. */
    AZOS_ACT_LOG,                 /**< Count and record in the event log. */
    AZOS_ACT_RESTART_PARTITION,   /**< Log, then warm-start the partition. */
    AZOS_ACT_STOP_PARTITION,      /**< Log, then set the partition to IDLE. */
    AZOS_ACT_RESET_MODULE         /**< Log, then request a module reset and halt. */
} azos_action_t;

/** Kind of communication port. */
typedef enum {
    AZOS_PORT_SAMPLING = 0, /**< Holds the latest message. */
    AZOS_PORT_QUEUING       /**< First-in first-out queue of messages. */
} azos_port_kind_t;

struct azos;
/** AZOS instance. */
typedef struct azos azos_t;

/** Entry point of a time-triggered process. Runs to completion. */
typedef void (*azos_process_fn)(void *arg);

/** Partition initialisation hook, called on cold and warm start. */
typedef void (*azos_partition_init_fn)(void *arg, azos_start_t start);

/** One bounded step of a slack process. Returns true while it has more work. */
typedef azos_bool (*azos_slack_fn)(void *arg);

/** Application notification of health-monitor events. */
typedef void (*azos_hm_callback_fn)(void *arg, azos_error_t error, azos_u8 partition,
                                    azos_u8 process, azos_action_t action, azos_u32 detail);

/** Health-monitor policy for one error class. */
typedef struct {
    azos_action_t action; /**< Action once the threshold is reached. */
    azos_u8 threshold;    /**< Occurrences before the action applies; earlier ones are logged. */
} azos_hm_rule_t;

/** Static configuration of a partition. */
typedef struct {
    const azos_char *name;               /**< Name for logs and telemetry. */
    azos_char dal;                       /**< Design assurance level, 'A' to 'E'. */
    azos_u16 window_mask;           /**< Bit t: tick t of every minor frame is this partition's. */
    azos_partition_init_fn init;    /**< Initialisation hook, may be NULL. */
    void *arg;                      /**< Argument of the hook. */
    const azos_hm_rule_t *hm;       /**< AZOS_ERR_COUNT rules, or NULL for the module rules. */
} azos_partition_cfg_t;

/** Static configuration of a time-triggered process (one schedule-table entry). */
typedef struct {
    const azos_char *name;        /**< Name for logs and telemetry. */
    azos_u8 partition;       /**< Owning partition index. */
    azos_process_fn entry;   /**< Entry point. */
    void *arg;               /**< Argument of the entry point. */
    azos_u16 minor_mask;     /**< Bit m set: released in minor frame m. */
    azos_u8 tick;            /**< Tick of the minor frame at which it is released. */
    azos_u8 major_period;    /**< Released every major_period major frames (1 = every one). */
    azos_u8 major_phase;     /**< Major frame, modulo the period, in which it is released. */
    azos_u32 budget_us;      /**< Execution-time budget per release. */
    azos_bool critical;      /**< Must complete every release for the watchdog to be serviced. */
    azos_u32 stack_bytes;    /**< Stack budget per release in bytes; 0: measured, not checked. */
} azos_process_cfg_t;

/** Static configuration of a slack (background) process. */
typedef struct {
    const azos_char *name;   /**< Name for logs and telemetry. */
    azos_u8 partition;  /**< Owning partition index. */
    azos_slack_fn step; /**< One bounded step of work. */
    void *arg;          /**< Argument of the step function. */
} azos_slack_cfg_t;

/** Static configuration of a communication port. */
typedef struct {
    const azos_char *name;        /**< Name for logs. */
    azos_port_kind_t kind;   /**< Sampling or queuing. */
    azos_u8 src_partition;   /**< Only partition allowed to write. */
    azos_u8 dst_partition;   /**< Only partition allowed to read. */
    azos_u16 msg_size;       /**< Largest message in bytes. */
    azos_u16 depth;          /**< Queuing: messages held. Sampling: ignored. */
    azos_u32 refresh_us;     /**< Sampling: age after which a message is stale. */
} azos_port_cfg_t;

/**
 * Static configuration of a module schedule (ARINC 653 Part 2). A schedule selects the
 * schedule-table entries and slack processes that run and the tick windows of the partitions.
 */
typedef struct {
    const azos_char *name;          /**< Name for logs and telemetry. */
    azos_u64 processes;        /**< Bit i (AZOS_PROC_BIT): schedule-table entry i is released. */
    azos_u16 slack;            /**< Bit s: slack process s runs. */
    const azos_u16 *windows;   /**< n_partitions window masks, or NULL for the partition table's. */
    azos_u16 warm_start;       /**< Bit p: partition p is warm-started when this schedule starts. */
} azos_schedule_cfg_t;

/** Static configuration of a memory region owned by a partition. */
typedef struct {
    const azos_char *name;   /**< Name for logs. */
    void *base;         /**< First byte. */
    azos_u32 size;      /**< Length in bytes. */
    azos_u8 owner;      /**< Partition with read and write access. */
    azos_u16 readers;   /**< Bit p: partition p may also read the region. */
} azos_region_cfg_t;

/** Complete static configuration of an AZOS instance. */
typedef struct {
    const azos_partition_cfg_t *partitions; /**< Partition table. */
    azos_u8 n_partitions;                   /**< Entries in the partition table. */
    const azos_process_cfg_t *processes;    /**< Schedule table, in release order. */
    azos_u8 n_processes;                    /**< Entries in the schedule table. */
    const azos_slack_cfg_t *slack;          /**< Slack process table, may be NULL. */
    azos_u8 n_slack;                        /**< Entries in the slack table. */
    const azos_port_cfg_t *ports;           /**< Port table, may be NULL. */
    azos_u8 n_ports;                        /**< Entries in the port table. */
    const azos_hm_rule_t *module_hm;        /**< AZOS_ERR_COUNT rules for the module. */
    azos_hm_callback_fn hm_callback;        /**< Application notification, may be NULL. */
    void *hm_arg;                           /**< Argument of the notification. */
    azos_u16 format;                        /**< Must equal AZOS_CONFIG_FORMAT. */
    const azos_char *ident;                      /**< Configuration part number, may be NULL. */
    const azos_schedule_cfg_t *schedules;   /**< Schedules, NULL: one implicit. */
    azos_u8 n_schedules;                    /**< Entries in the schedule list. */
    azos_u8 initial_schedule;               /**< Schedule active at start. */
    azos_u16 schedule_authority;            /**< Bit p: p may change schedule. */
    const azos_region_cfg_t *regions;       /**< Memory region table, may be NULL. */
    azos_u8 n_regions;                      /**< Entries in the region table. */
    azos_u8 cbit;                           /**< AZOS_CBIT_MASK_* tests run in slack time. */
    azos_u8 module_id;                      /**< Lane (module) number, 0 to AZOS_MAX_MODULE_ID. */
    const azos_fault_def_t *faults;         /**< Application fault catalogue, may be NULL. */
    azos_u16 n_faults;                      /**< Entries in the application catalogue. */
    azos_u16 fault_authority;               /**< Bit p: partition p may clear or erase faults. */
} azos_config_t;

/**
 * Processor port: the only hardware AZOS uses. The services after ctx are optional (NULL when
 * the processor has no such hardware or the port does not model it).
 *
 * Two clocks: exec_clock_us measures execution time (budgets, statistics, slack, loads); on a
 * processor that runs only AZOS any free-running microsecond clock is that, but on a time-shared
 * host it must be the processor time of the running thread. tick_age_us measures real time for
 * the frame deadline.
 */
typedef struct {
    azos_u32 (*exec_clock_us)(void *ctx);                   /**< Execution-time clock, us (wraps). */
    void (*wdg_kick)(void *ctx);                            /**< Service the hardware watchdog. */
    void (*module_reset)(void *ctx, azos_error_t cause);    /**< Request a module reset. */
    azos_u32 (*crit_enter)(void *ctx);                      /**< Disable interrupts, return key. */
    void (*crit_exit)(void *ctx, azos_u32 key);             /**< Restore interrupts. */
    void *ctx;                                              /**< Port context. */
    /** Program the memory protection unit for a partition (AZOS_NO_PARTITION: supervisor). */
    void (*mpu_switch)(void *ctx, azos_u8 partition, const azos_region_cfg_t *regions,
                       azos_u8 n_regions);
    /** Prepare a stack measurement of up to bytes bytes (0: the port's default window). */
    void (*stack_paint)(void *ctx, azos_u32 bytes);
    azos_u32 (*stack_used)(void *ctx);                      /**< Stack bytes used since paint. */
    /** Give the code image to check: first byte and length. False when unknown. */
    azos_bool (*image)(void *ctx, const void **base, azos_u32 *len);
    azos_u32 (*ram_read)(void *ctx, const void *addr);          /**< RAM test read of one word. */
    void (*ram_write)(void *ctx, void *addr, azos_u32 value);   /**< RAM test write of one word. */
    /** Read bytes of the non-volatile memory given to the fault log. False on failure. */
    azos_bool (*nvm_read)(void *ctx, azos_u32 offset, void *data, azos_u32 len);
    /** Write bytes of the non-volatile memory given to the fault log. False on failure. */
    azos_bool (*nvm_write)(void *ctx, azos_u32 offset, const void *data, azos_u32 len);
    azos_u32 nvm_bytes;                                     /**< Bytes of that memory (0: none). */
    azos_u64 (*ref_clock_us)(void *ctx);    /**< Reference clock independent of the tick, us. */
    azos_u32 (*wdg_age_us)(void *ctx);      /**< Time since the last service. */
    azos_u32 (*trap_count)(void *ctx);      /**< Unexpected traps taken since power-up. */
    /** Real time since the present tick was released (the tick timer's count), us; NULL: the
        frame deadline is not monitored. */
    azos_u32 (*tick_age_us)(void *ctx);
    /** Frame deadline: largest tick age at the end of a tick's work, us (0: AZOS_TICK_US). */
    azos_u32 deadline_us;
} azos_port_t;

/** Run-time statistics of a process. */
typedef struct {
    azos_u32 releases;       /**< Completed releases. */
    azos_u32 overruns;       /**< Releases that exceeded the budget. */
    azos_u32 last_us;        /**< Execution time of the last release. */
    azos_u32 max_us;         /**< Largest execution time. */
    azos_u16 done_in_major;  /**< Releases completed in the current major frame. */
    azos_u16 expected;       /**< Releases due in the current major frame. */
    azos_u32 missed;         /**< Major frames in which a release was missed. */
    azos_bool enabled;            /**< Released by the schedule. */
    azos_u32 min_us;         /**< Smallest execution time (0 before the first release). */
    azos_u64 total_us;       /**< Sum of execution times; average = total_us / releases. */
    azos_u32 stack_last;     /**< Stack bytes used by the last release (0: not measured). */
    azos_u32 stack_max;      /**< Largest stack use of a release (high-water mark). */
} azos_process_stats_t;

/** Run-time state of a partition. */
typedef struct {
    azos_part_mode_t mode;                 /**< Operating mode. */
    azos_u8 err_count[AZOS_ERR_COUNT];     /**< Errors since the last start, saturating. */
    azos_u32 restarts;                     /**< Warm starts. */
    azos_bool restart_pending;                  /**< Warm start at the end of the tick. */
    azos_u32 busy_us;                      /**< Processor time used in this major frame. */
    azos_u32 cpu_pct10;                    /**< Share of the last major frame, 0.1 %. */
    azos_u32 cpu_max_pct10;                /**< Largest share of a major frame, 0.1 %. */
} azos_partition_state_t;

/** Module schedule status (ARINC 653 GET_MODULE_SCHEDULE_STATUS). */
typedef struct {
    azos_u8 current;            /**< Active schedule. */
    azos_u8 next;               /**< Schedule from the next major frame on (current if none). */
    azos_u8 count;              /**< Schedules configured (an implicit schedule counts as one). */
    azos_u32 switches;          /**< Schedule changes since start. */
    azos_u32 last_switch_major; /**< Major frame in which the last change took effect. */
} azos_schedule_status_t;

/** Result of one CBIT test (one row of the CBIT results table). */
typedef struct {
    azos_u16 period_ticks;   /**< Shortest interval between two steps, ticks. */
    azos_u8 verdict;         /**< azos_cbit_verdict_t. */
    azos_u64 last_run_us;    /**< AZOS time of the last step. */
    azos_u32 runs;           /**< Steps run. */
    azos_u32 fails;          /**< Failures detected. */
    azos_u32 cycles;         /**< Full-coverage cycles completed. */
    azos_u32 cycle_us;       /**< AZOS time taken by the last full-coverage cycle, us. */
    azos_u32 coverage;       /**< Bytes (RAM, code, configuration) or checks of one cycle. */
    azos_s32 last_detail;    /**< Detail of the last failure (0 before any). */
} azos_cbit_result_t;

/** Identification of the running software and configuration. */
typedef struct {
    const azos_char *kernel_version;  /**< AZOS_VERSION. */
    const azos_char *config_ident;    /**< Configuration part number, or "" when none is given. */
    azos_u32 config_crc;         /**< CRC-32 of the configuration tables at initialisation. */
    azos_u32 image_crc;          /**< CRC-32 of the code image at boot (0: no image). */
} azos_ident_t;

/** Run-time state of a port. */
typedef struct {
    azos_u16 offset;     /**< Start of the buffer in the pool. */
    azos_u16 len;        /**< Sampling: length of the current message. */
    azos_u32 stamp_us;   /**< Sampling: time of the last write. */
    azos_bool written;        /**< Sampling: a message has been written. */
    azos_u16 head;       /**< Queuing: index of the oldest message. */
    azos_u16 count;      /**< Queuing: messages held. */
    azos_u32 overflows;  /**< Queuing: messages discarded. */
    azos_u32 writes;     /**< Messages written. */
} azos_port_state_t;

/** Health-monitor event log entry. */
typedef struct {
    azos_u32 major;         /**< Major frame count. */
    azos_u8 minor;          /**< Minor frame. */
    azos_u8 tick;           /**< Tick. */
    azos_u8 partition;      /**< Partition, or AZOS_NO_PARTITION. */
    azos_u8 process;        /**< Process index, or 0xFF. */
    azos_error_t error;     /**< Error class. */
    azos_action_t action;   /**< Action applied. */
    azos_u32 detail;        /**< Error-specific detail. */
    azos_u16 code;          /**< Fault code of the detection point (azos_faults.h). */
} azos_log_entry_t;

/** Progress of the CBIT tests. Private to AZOS. */
typedef struct {
    azos_u8 next;                               /**< Test considered first at the next step. */
    azos_u64 cycle_start_us[AZOS_CBIT_COUNT];   /**< Start of each test's current cycle. */
    azos_u8 ram_area;                           /**< RAM area under test (0: the instance). */
    azos_u32 ram_offset;                        /**< Word offset in that area. */
    azos_u32 code_offset;                       /**< Byte offset in the code image. */
    azos_u32 code_crc;                          /**< Running CRC of the code cycle. */
    azos_u32 code_ref;                          /**< CRC of the code image at initialisation. */
    azos_u32 code_bytes;                        /**< Length of the code image (0: none). */
    azos_u32 cfg_table;                         /**< Configuration table being checked. */
    azos_u32 cfg_offset;                        /**< Byte offset in that table. */
    azos_u32 cfg_crc;                           /**< Running CRC of the configuration cycle. */
    azos_bool tmr_valid;                        /**< A timer reference point is held. */
    azos_u64 tmr_ref_us;                        /**< Reference clock at that point. */
    azos_u64 tmr_tick_us;                       /**< AZOS time at that point. */
    azos_u32 wdg_services;                      /**< Watchdog services seen. */
    azos_u64 wdg_last_us;                       /**< AZOS time of the last service. */
    azos_u32 wdg_interval_us;                   /**< Interval between the last two services. */
    azos_bool trap_valid;                       /**< A trap count is held. */
    azos_u32 trap_seen;                         /**< Trap count at the last check. */
    azos_u8 cpu_inject;                         /**< Check forced to fail at the next CPU test. */
    azos_u8 cycle_failed;                       /**< Bit n: test n failed in its current cycle. */
    azos_cbit_result_t res[AZOS_CBIT_COUNT];    /**< Results table. */
} azos_cbit_state_t;

/** Where a fault was detected: file, line and function. Filled by AZOS_SITE. */
typedef struct {
    azos_u16 file;               /**< File ID (azos_files.h). */
    azos_u16 line;               /**< Line. */
    const azos_char *function;   /**< Function name (__func__). */
} azos_site_t;

/** Fault record: where and when a fault was detected. */
typedef struct {
    azos_u64 time_us;            /**< AZOS time since power-up, us. */
    azos_u16 code;               /**< Fault code (catalogue). */
    azos_u8 severity;            /**< azos_severity_t, from the catalogue. */
    azos_u16 source;             /**< Lane (4 bits), partition (4 bits), process (8 bits). */
    azos_u16 file;               /**< File ID. */
    const azos_char *function;   /**< Function name in RAM records; NULL in records from NVM. */
    azos_u16 function_crc;       /**< CRC-16 of the function name. */
    azos_u16 line;               /**< Line. */
    azos_s32 detail;             /**< Fault-specific value (catalogue). */
    azos_u16 crc;                /**< CRC-16 of the encoded record. */
} azos_fault_record_t;

/** Entry of the active-fault table: one fault code at one source. */
typedef struct {
    azos_u16 code;               /**< Fault code (0: free entry). */
    azos_u16 source;             /**< Fault source. */
    azos_bool active;            /**< Detected and not cleared since. */
    azos_u8 severity;            /**< Severity of the fault. */
    azos_u32 occurrences;        /**< Detections, including those while active. */
    azos_u64 first_us;           /**< AZOS time of the first detection. */
    azos_u64 last_us;            /**< AZOS time of the last detection. */
} azos_fault_active_t;

/** Fault log status. */
typedef struct {
    azos_u32 records;            /**< Records ever written to the RAM log. */
    azos_u32 held;               /**< Records held in the RAM log. */
    azos_u32 overflows;          /**< Records overwritten before being read out. */
    azos_u32 repeats;            /**< Detections not logged because the fault was active. */
    azos_u32 active;             /**< Active faults. */
    azos_u8 worst_active;        /**< Highest severity of the active faults (INFO if none). */
    azos_u32 nvm_depth;          /**< Records the NVM log holds (0: no NVM). */
    azos_u32 nvm_records;        /**< Records ever written to the NVM log. */
    azos_u32 nvm_pending;        /**< RAM records not yet written to NVM. */
    azos_u32 nvm_errors;         /**< Failed NVM writes. */
    azos_u32 nvm_lost;           /**< Records overwritten in RAM before reaching NVM. */
} azos_fault_status_t;

/** Fault log state. Private to AZOS. */
typedef struct {
    azos_fault_record_t log[AZOS_FAULT_LOG_DEPTH];       /**< RAM log (circular). */
    azos_u32 total;                                      /**< Records ever written. */
    azos_u32 overflows;                                  /**< Records overwritten. */
    azos_u32 repeats;                                    /**< Detections while active. */
    azos_fault_active_t active[AZOS_FAULT_ACTIVE_MAX];   /**< Active-fault table. */
    azos_u32 n_active;                                   /**< Active entries. */
    azos_bool overflow_active;                           /**< Log overflow fault active. */
    azos_bool full_active;                               /**< Active-table full fault active. */
    azos_u32 nvm_depth;                                  /**< Slots of the NVM log (0: none). */
    azos_u32 nvm_written;                                /**< Records ever written to NVM. */
    azos_u32 nvm_next;                                   /**< RAM record to write next. */
    azos_u32 nvm_errors;                                 /**< Failed NVM writes. */
    azos_u32 nvm_lost;                                   /**< Records lost before NVM. */
} azos_fault_log_t;

/** AZOS instance. Allocate statically; contents are private to AZOS. */
struct azos {
    azos_u32 guard_head;                                    /**< AZOS_GUARD_PATTERN. */
    const azos_config_t *cfg;                               /**< Configuration. */
    const azos_port_t *port;                                /**< Processor port. */
    azos_state_t state;                                     /**< Kernel state. */
    azos_u32 config_crc;                                    /**< CRC of the tables at init. */
    azos_u64 ticks;                                         /**< Ticks since start. */
    azos_u32 major;                                         /**< Major frames since start. */
    azos_u8 minor;                                          /**< Current minor frame. */
    azos_u8 tick;                                           /**< Current tick. */
    volatile azos_u32 pending;                              /**< Ticks signalled, not run. */
    volatile azos_bool busy;                                     /**< Tick work in progress. */
    azos_u8 current_partition;                              /**< Running partition. */
    azos_u8 current_process;                                /**< Running process. */
    azos_u8 slack_next;                                     /**< Next slack process. */
    azos_u32 minor_busy_us;                                 /**< Busy time in this minor frame. */
    azos_u32 util_last_pct10;                               /**< Last minor frame load, 0.1 %. */
    azos_u32 util_max_pct10;                                /**< Largest minor frame load. */
    azos_u32 frame_overruns;                                /**< Frame overruns detected. */
    azos_u32 deadline_misses;                               /**< Frame deadlines missed. */
    azos_u32 wdg_kicks;                                     /**< Watchdog services. */
    azos_process_stats_t proc[AZOS_MAX_PROCESSES];          /**< Process statistics. */
    azos_partition_state_t part[AZOS_MAX_PARTITIONS];       /**< Partition states. */
    azos_port_state_t ports[AZOS_MAX_PORTS];                /**< Port states. */
    azos_u8 pool[AZOS_PORT_POOL_BYTES];                     /**< Port buffers. */
    azos_u8 module_err_count[AZOS_ERR_COUNT];               /**< Module-level error counts. */
    azos_log_entry_t log[AZOS_LOG_DEPTH];                   /**< Event log. */
    azos_u32 log_total;                                     /**< Entries ever written. */
    azos_u8 sched;                                          /**< Active module schedule. */
    azos_u8 sched_next;                                     /**< Schedule from next major frame. */
    azos_u32 sched_switches;                                /**< Schedule changes since start. */
    azos_u32 sched_switch_major;                            /**< Major frame of the last change. */
    azos_u8 mpu_partition;                                  /**< Partition the MPU is set for. */
    azos_u32 mpu_switches;                                  /**< MPU reprogrammings. */
    azos_cbit_state_t cbit;                                 /**< Continuous built-in tests. */
    azos_fault_log_t flog;                                  /**< Fault log. */
    azos_t *self;                                           /**< This instance, set by azos_init. */
    azos_u32 guard_tail;                                    /**< AZOS_GUARD_PATTERN. */
};

/** Memory accessor used by the RAM test, so tests can model faulty memory. */
typedef struct {
    azos_u32 (*read)(void *ctx, azos_u32 index);              /**< Read one word. */
    void (*write)(void *ctx, azos_u32 index, azos_u32 value); /**< Write one word. */
    void *ctx;                                                /**< Accessor context. */
} azos_mem_access_t;

/* ---- Kernel ---------------------------------------------------------------------------- */

azos_status_t azos_init(azos_t *os, const azos_config_t *cfg, const azos_port_t *port);
azos_status_t azos_start(azos_t *os);
void azos_tick_isr(azos_t *os);
void azos_dispatch(azos_t *os);
void azos_tick(azos_t *os);
azos_state_t azos_state(const azos_t *os);

/* ---- Time ------------------------------------------------------------------------------ */

azos_u64 azos_time_us(const azos_t *os);
azos_u32 azos_major_count(const azos_t *os);
azos_u8 azos_minor_index(const azos_t *os);
azos_u8 azos_tick_index(const azos_t *os);

/* ---- Processes and partitions ------------------------------------------------------------ */

azos_status_t azos_process_stats(const azos_t *os, azos_u8 process, azos_process_stats_t *out);
azos_status_t azos_process_enable(azos_t *os, azos_u8 process, azos_bool enabled);
azos_u8 azos_current_partition(const azos_t *os);
azos_part_mode_t azos_partition_mode(const azos_t *os, azos_u8 partition);
azos_status_t azos_partition_restart(azos_t *os, azos_u8 partition);
azos_status_t azos_partition_stop(azos_t *os, azos_u8 partition);
azos_u32 azos_utilisation_pct10(const azos_t *os, azos_bool maximum);
azos_u32 azos_partition_cpu_pct10(const azos_t *os, azos_u8 partition, azos_bool maximum);

/* ---- Module schedules -------------------------------------------------------------------- */

azos_status_t azos_schedule_set(azos_t *os, azos_u8 schedule);
azos_status_t azos_schedule_status(const azos_t *os, azos_schedule_status_t *out);
const azos_char *azos_schedule_name(const azos_t *os, azos_u8 schedule);

/* ---- Memory regions ---------------------------------------------------------------------- */

azos_bool azos_mem_allowed(const azos_region_cfg_t *regions, azos_u8 n_regions, azos_u8 partition,
                      const void *addr, azos_u32 len, azos_bool write, azos_u8 *region);
azos_status_t azos_mem_check(azos_t *os, const void *addr, azos_u32 len, azos_bool write);
void azos_mem_fault(azos_t *os, const void *addr, azos_bool write);

/* ---- Ports ----------------------------------------------------------------------------- */

azos_status_t azos_sampling_write(azos_t *os, azos_u8 port, const void *msg, azos_u16 len);
azos_status_t azos_sampling_read(azos_t *os, azos_u8 port, void *buf, azos_u16 size,
                                 azos_u16 *len, azos_u32 *age_us);
azos_status_t azos_queuing_send(azos_t *os, azos_u8 port, const void *msg, azos_u16 len);
azos_status_t azos_queuing_receive(azos_t *os, azos_u8 port, void *buf, azos_u16 size,
                                   azos_u16 *len);
azos_u16 azos_queuing_count(const azos_t *os, azos_u8 port);

/* ---- Health monitor and event log --------------------------------------------------------- */

void azos_hm_report(azos_t *os, azos_error_t error, azos_u32 detail);
void azos_hm_report_at(azos_t *os, azos_error_t error, azos_u32 detail, const azos_site_t *site);
azos_u32 azos_log_count(const azos_t *os);
azos_status_t azos_log_read(const azos_t *os, azos_u32 age, azos_log_entry_t *out);

/* ---- Integrity services ----------------------------------------------------------------- */

azos_u32 azos_crc32(azos_u32 crc, const void *data, azos_size len);
azos_s32 azos_ram_test(const azos_mem_access_t *mem, azos_u32 words);
azos_bool azos_config_check(azos_t *os);
azos_u16 azos_crc16(azos_u16 crc, const void *data, azos_size len);
azos_status_t azos_ident(const azos_t *os, azos_ident_t *out);

/* ---- Continuous built-in tests ------------------------------------------------------------ */

azos_status_t azos_cbit_result(const azos_t *os, azos_u8 test, azos_cbit_result_t *out);
const azos_char *azos_cbit_name(azos_u8 test);
azos_status_t azos_cbit_cpu_inject(azos_t *os, azos_u8 check);

/* ---- Fault log ------------------------------------------------------------------------------ */

/**
 * Site of the call, for the fault log: this file's ID (each file defines AZOS_FILE_ID once,
 * see azos_files.h), the line and the function name. Deviation D7 of the coding standard.
 */
#define AZOS_SITE (&(const azos_site_t){ (azos_u16)AZOS_FILE_ID, (azos_u16)__LINE__, __func__ })

/** Record a fault detected here, attributed to the running partition and process. */
#define AZOS_FAULT(os, code, detail) azos_fault_raise((os), (code), (detail), AZOS_SITE)

/** Report an error to the health monitor from here (azos_hm_report with the call site). */
#define AZOS_HM_REPORT(os, error, detail) azos_hm_report_at((os), (error), (detail), AZOS_SITE)

azos_bool azos_fault_raise(azos_t *os, azos_u16 code, azos_s32 detail, const azos_site_t *site);
azos_u16 azos_fault_source(const azos_t *os, azos_u8 partition, azos_u8 process);
azos_u16 azos_fault_name_crc(const azos_char *name);
azos_u32 azos_fault_count(const azos_t *os);
azos_status_t azos_fault_read(const azos_t *os, azos_u32 age, azos_fault_record_t *out);
azos_status_t azos_fault_status(const azos_t *os, azos_fault_status_t *out);
azos_status_t azos_fault_active_read(const azos_t *os, azos_u8 index, azos_fault_active_t *out);
azos_status_t azos_fault_clear(azos_t *os, azos_u16 code, azos_u16 source);
azos_status_t azos_fault_clear_all(azos_t *os);
azos_status_t azos_fault_erase(azos_t *os);
azos_status_t azos_fault_flush(azos_t *os);
azos_u32 azos_fault_nvm_count(const azos_t *os);
azos_status_t azos_fault_nvm_read(const azos_t *os, azos_u32 age, azos_fault_record_t *out);
const azos_fault_def_t *azos_fault_def(const azos_t *os, azos_u16 code);
const azos_char *azos_file_name(azos_u16 file);
void azos_fault_encode(const azos_fault_record_t *rec, azos_u8 *buf);

#ifdef __cplusplus
}
#endif

#endif /* AZOS_H */
