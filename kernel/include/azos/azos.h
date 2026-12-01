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
 * - Stack use, processor time per partition and background integrity checks (configuration
 *   tables, code image, RAM) are monitored.
 *
 * All state is held in a caller-provided ::azos_t instance; there is no dynamic memory.
 * Requirements: docs/do178c/SRS-HLR.md (HLR-AZOS-*) and the low-level requirements in the
 * Doxygen block of each function (LLR-AZOS-*).
 */
#ifndef AZOS_H
#define AZOS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "azos/azos_limits.h"

#ifdef __cplusplus
extern "C" {
#endif

/** AZOS version string. */
#define AZOS_VERSION "1.1.0"

/** Configuration format accepted by this kernel (azos_config_t.format). */
#define AZOS_CONFIG_FORMAT 2u

/** Partition identifier used when no partition is running. */
#define AZOS_NO_PARTITION 0xFFu

/** Bit of schedule-table entry i in a schedule's process set. */
#define AZOS_PROC_BIT(i) ((uint64_t)1u << (i))

/** Background integrity checks (azos_config_t.bg_checks). */
#define AZOS_BG_CONFIG 0x01u /**< CRC-32 of the configuration tables. */
#define AZOS_BG_IMAGE 0x02u  /**< CRC-32 of the code image given by the port. */
#define AZOS_BG_RAM 0x04u    /**< Transparent March C- test of the memory regions. */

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
    AZOS_E_STALE      /**< Sampling message older than its refresh period. */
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
typedef bool (*azos_slack_fn)(void *arg);

/** Application notification of health-monitor events. */
typedef void (*azos_hm_callback_fn)(void *arg, azos_error_t error, uint8_t partition,
                                    uint8_t process, azos_action_t action, uint32_t detail);

/** Health-monitor policy for one error class. */
typedef struct {
    azos_action_t action; /**< Action once the threshold is reached. */
    uint8_t threshold;    /**< Occurrences before the action applies; earlier ones are logged. */
} azos_hm_rule_t;

/** Static configuration of a partition. */
typedef struct {
    const char *name;               /**< Name for logs and telemetry. */
    char dal;                       /**< Design assurance level, 'A' to 'E'. */
    uint16_t window_mask;           /**< Bit t set: tick t of every minor frame is this partition's. */
    azos_partition_init_fn init;    /**< Initialisation hook, may be NULL. */
    void *arg;                      /**< Argument of the hook. */
    const azos_hm_rule_t *hm;       /**< AZOS_ERR_COUNT rules, or NULL for the module rules. */
} azos_partition_cfg_t;

/** Static configuration of a time-triggered process (one schedule-table entry). */
typedef struct {
    const char *name;        /**< Name for logs and telemetry. */
    uint8_t partition;       /**< Owning partition index. */
    azos_process_fn entry;   /**< Entry point. */
    void *arg;               /**< Argument of the entry point. */
    uint16_t minor_mask;     /**< Bit m set: released in minor frame m. */
    uint8_t tick;            /**< Tick of the minor frame at which it is released. */
    uint8_t major_period;    /**< Released every major_period major frames (1 = every one). */
    uint8_t major_phase;     /**< Major frame, modulo the period, in which it is released. */
    uint32_t budget_us;      /**< Execution-time budget per release. */
    bool critical;           /**< Must complete every release for the watchdog to be serviced. */
    uint32_t stack_bytes;    /**< Stack budget per release in bytes; 0: measured, not checked. */
} azos_process_cfg_t;

/** Static configuration of a slack (background) process. */
typedef struct {
    const char *name;   /**< Name for logs and telemetry. */
    uint8_t partition;  /**< Owning partition index. */
    azos_slack_fn step; /**< One bounded step of work. */
    void *arg;          /**< Argument of the step function. */
} azos_slack_cfg_t;

/** Static configuration of a communication port. */
typedef struct {
    const char *name;        /**< Name for logs. */
    azos_port_kind_t kind;   /**< Sampling or queuing. */
    uint8_t src_partition;   /**< Only partition allowed to write. */
    uint8_t dst_partition;   /**< Only partition allowed to read. */
    uint16_t msg_size;       /**< Largest message in bytes. */
    uint16_t depth;          /**< Queuing: messages held. Sampling: ignored. */
    uint32_t refresh_us;     /**< Sampling: age after which a message is stale. */
} azos_port_cfg_t;

/**
 * Static configuration of a module schedule (ARINC 653 Part 2). A schedule selects the
 * schedule-table entries and slack processes that run and the tick windows of the partitions.
 */
typedef struct {
    const char *name;          /**< Name for logs and telemetry. */
    uint64_t processes;        /**< Bit i (AZOS_PROC_BIT): schedule-table entry i is released. */
    uint16_t slack;            /**< Bit s: slack process s runs. */
    const uint16_t *windows;   /**< n_partitions window masks, or NULL for the partition table's. */
    uint16_t warm_start;       /**< Bit p: partition p is warm-started when this schedule starts. */
} azos_schedule_cfg_t;

/** Static configuration of a memory region owned by a partition. */
typedef struct {
    const char *name;   /**< Name for logs. */
    void *base;         /**< First byte. */
    uint32_t size;      /**< Length in bytes. */
    uint8_t owner;      /**< Partition with read and write access. */
    uint16_t readers;   /**< Bit p: partition p may also read the region. */
} azos_region_cfg_t;

/** Complete static configuration of an AZOS instance. */
typedef struct {
    const azos_partition_cfg_t *partitions; /**< Partition table. */
    uint8_t n_partitions;                   /**< Entries in the partition table. */
    const azos_process_cfg_t *processes;    /**< Schedule table, in release order. */
    uint8_t n_processes;                    /**< Entries in the schedule table. */
    const azos_slack_cfg_t *slack;          /**< Slack process table, may be NULL. */
    uint8_t n_slack;                        /**< Entries in the slack table. */
    const azos_port_cfg_t *ports;           /**< Port table, may be NULL. */
    uint8_t n_ports;                        /**< Entries in the port table. */
    const azos_hm_rule_t *module_hm;        /**< AZOS_ERR_COUNT rules for the module. */
    azos_hm_callback_fn hm_callback;        /**< Application notification, may be NULL. */
    void *hm_arg;                           /**< Argument of the notification. */
    uint16_t format;                        /**< Must equal AZOS_CONFIG_FORMAT. */
    const char *ident;                      /**< Configuration part number, may be NULL. */
    const azos_schedule_cfg_t *schedules;   /**< Module schedules, or NULL for one implicit schedule. */
    uint8_t n_schedules;                    /**< Entries in the schedule list. */
    uint8_t initial_schedule;               /**< Schedule active at start. */
    uint16_t schedule_authority;            /**< Bit p: partition p may change the module schedule. */
    const azos_region_cfg_t *regions;       /**< Memory region table, may be NULL. */
    uint8_t n_regions;                      /**< Entries in the region table. */
    uint8_t bg_checks;                      /**< AZOS_BG_* checks run in slack time. */
} azos_config_t;

/**
 * Processor port: the only hardware AZOS uses. The services after ctx are optional (NULL when
 * the processor has no such hardware or the port does not model it).
 */
typedef struct {
    uint32_t (*exec_clock_us)(void *ctx);                   /**< Free-running microsecond clock. */
    void (*wdg_kick)(void *ctx);                            /**< Service the hardware watchdog. */
    void (*module_reset)(void *ctx, azos_error_t cause);    /**< Request a module reset. */
    uint32_t (*crit_enter)(void *ctx);                      /**< Disable interrupts, return key. */
    void (*crit_exit)(void *ctx, uint32_t key);             /**< Restore interrupts. */
    void *ctx;                                              /**< Port context. */
    /** Program the memory protection unit for a partition (AZOS_NO_PARTITION: supervisor). */
    void (*mpu_switch)(void *ctx, uint8_t partition, const azos_region_cfg_t *regions,
                       uint8_t n_regions);
    void (*stack_paint)(void *ctx);                         /**< Prepare a stack measurement. */
    uint32_t (*stack_used)(void *ctx);                      /**< Stack bytes used since the paint. */
    /** Give the code image to check: first byte and length. False when unknown. */
    bool (*image)(void *ctx, const void **base, uint32_t *len);
    uint32_t (*ram_read)(void *ctx, const void *addr);          /**< RAM test read of one word. */
    void (*ram_write)(void *ctx, void *addr, uint32_t value);   /**< RAM test write of one word. */
} azos_port_t;

/** Run-time statistics of a process. */
typedef struct {
    uint32_t releases;       /**< Completed releases. */
    uint32_t overruns;       /**< Releases that exceeded the budget. */
    uint32_t last_us;        /**< Execution time of the last release. */
    uint32_t max_us;         /**< Largest execution time. */
    uint16_t done_in_major;  /**< Releases completed in the current major frame. */
    uint16_t expected;       /**< Releases due in the current major frame. */
    uint32_t missed;         /**< Major frames in which a release was missed. */
    bool enabled;            /**< Released by the schedule. */
    uint32_t min_us;         /**< Smallest execution time (0 before the first release). */
    uint64_t total_us;       /**< Sum of execution times; average = total_us / releases. */
    uint32_t stack_last;     /**< Stack bytes used by the last release (0: not measured). */
    uint32_t stack_max;      /**< Largest stack use of a release (high-water mark). */
} azos_process_stats_t;

/** Run-time state of a partition. */
typedef struct {
    azos_part_mode_t mode;                 /**< Operating mode. */
    uint8_t err_count[AZOS_ERR_COUNT];     /**< Errors since the last start, saturating. */
    uint32_t restarts;                     /**< Warm starts. */
    bool restart_pending;                  /**< Warm start at the end of the tick. */
    uint32_t busy_us;                      /**< Processor time used in this major frame. */
    uint32_t cpu_pct10;                    /**< Share of the last major frame, 0.1 %. */
    uint32_t cpu_max_pct10;                /**< Largest share of a major frame, 0.1 %. */
} azos_partition_state_t;

/** Module schedule status (ARINC 653 GET_MODULE_SCHEDULE_STATUS). */
typedef struct {
    uint8_t current;            /**< Active schedule. */
    uint8_t next;               /**< Schedule from the next major frame on (current if none). */
    uint8_t count;              /**< Schedules configured (an implicit schedule counts as one). */
    uint32_t switches;          /**< Schedule changes since start. */
    uint32_t last_switch_major; /**< Major frame in which the last change took effect. */
} azos_schedule_status_t;

/** Background integrity check results. */
typedef struct {
    uint32_t config_passes;  /**< Completed passes over the configuration tables. */
    bool config_ok;          /**< No pass found a CRC different from the one at initialisation. */
    uint32_t image_passes;   /**< Completed passes over the code image. */
    uint32_t image_crc;      /**< CRC-32 of the code image found by the first pass. */
    uint32_t image_bytes;    /**< Length of the code image. */
    bool image_ok;           /**< No pass found a CRC different from the first pass. */
    uint32_t ram_passes;     /**< Completed passes over the memory regions. */
    uint32_t ram_errors;     /**< RAM test blocks that failed. */
    uint32_t ram_bytes;      /**< Bytes covered by one RAM pass. */
    bool ram_ok;             /**< No RAM test block failed. */
} azos_integrity_status_t;

/** Identification of the running software and configuration. */
typedef struct {
    const char *kernel_version;  /**< AZOS_VERSION. */
    const char *config_ident;    /**< Configuration part number, or "" when none is given. */
    uint32_t config_crc;         /**< CRC-32 of the configuration tables at initialisation. */
    uint32_t image_crc;          /**< CRC-32 of the code image (0 until the first pass ends). */
} azos_ident_t;

/** Run-time state of a port. */
typedef struct {
    uint16_t offset;     /**< Start of the buffer in the pool. */
    uint16_t len;        /**< Sampling: length of the current message. */
    uint32_t stamp_us;   /**< Sampling: time of the last write. */
    bool written;        /**< Sampling: a message has been written. */
    uint16_t head;       /**< Queuing: index of the oldest message. */
    uint16_t count;      /**< Queuing: messages held. */
    uint32_t overflows;  /**< Queuing: messages discarded. */
    uint32_t writes;     /**< Messages written. */
} azos_port_state_t;

/** Health-monitor event log entry. */
typedef struct {
    uint32_t major;         /**< Major frame count. */
    uint8_t minor;          /**< Minor frame. */
    uint8_t tick;           /**< Tick. */
    uint8_t partition;      /**< Partition, or AZOS_NO_PARTITION. */
    uint8_t process;        /**< Process index, or 0xFF. */
    azos_error_t error;     /**< Error class. */
    azos_action_t action;   /**< Action applied. */
    uint32_t detail;        /**< Error-specific detail. */
} azos_log_entry_t;

/** Progress of the background integrity checks. Private to AZOS. */
typedef struct {
    uint8_t phase;               /**< Check to step next. */
    uint32_t cfg_table;          /**< Configuration table being checked. */
    uint32_t cfg_offset;         /**< Byte offset in that table. */
    uint32_t cfg_crc;            /**< Running CRC of the configuration pass. */
    uint32_t img_offset;         /**< Byte offset in the code image. */
    uint32_t img_crc;            /**< Running CRC of the image pass. */
    uint8_t ram_region;          /**< Region being tested. */
    uint32_t ram_offset;         /**< Byte offset in that region. */
    azos_integrity_status_t st;  /**< Results. */
} azos_integrity_state_t;

/** AZOS instance. Allocate statically; contents are private to AZOS. */
struct azos {
    const azos_config_t *cfg;                               /**< Configuration. */
    const azos_port_t *port;                                /**< Processor port. */
    azos_state_t state;                                     /**< Kernel state. */
    uint32_t config_crc;                                    /**< CRC of the tables at init. */
    uint64_t ticks;                                         /**< Ticks since start. */
    uint32_t major;                                         /**< Major frames since start. */
    uint8_t minor;                                          /**< Current minor frame. */
    uint8_t tick;                                           /**< Current tick. */
    volatile uint32_t pending;                              /**< Ticks signalled, not run. */
    volatile bool busy;                                     /**< Tick work in progress. */
    uint8_t current_partition;                              /**< Running partition. */
    uint8_t current_process;                                /**< Running process. */
    uint8_t slack_next;                                     /**< Next slack process. */
    uint32_t minor_busy_us;                                 /**< Busy time in this minor frame. */
    uint32_t util_last_pct10;                               /**< Last minor frame load, 0.1 %. */
    uint32_t util_max_pct10;                                /**< Largest minor frame load. */
    uint32_t frame_overruns;                                /**< Frame overruns detected. */
    uint32_t wdg_kicks;                                     /**< Watchdog services. */
    azos_process_stats_t proc[AZOS_MAX_PROCESSES];          /**< Process statistics. */
    azos_partition_state_t part[AZOS_MAX_PARTITIONS];       /**< Partition states. */
    azos_port_state_t ports[AZOS_MAX_PORTS];                /**< Port states. */
    uint8_t pool[AZOS_PORT_POOL_BYTES];                     /**< Port buffers. */
    uint8_t module_err_count[AZOS_ERR_COUNT];               /**< Module-level error counts. */
    azos_log_entry_t log[AZOS_LOG_DEPTH];                   /**< Event log. */
    uint32_t log_total;                                     /**< Entries ever written. */
    uint8_t sched;                                          /**< Active module schedule. */
    uint8_t sched_next;                                     /**< Schedule from the next major frame. */
    uint32_t sched_switches;                                /**< Schedule changes since start. */
    uint32_t sched_switch_major;                            /**< Major frame of the last change. */
    uint8_t mpu_partition;                                  /**< Partition the MPU is set for. */
    uint32_t mpu_switches;                                  /**< MPU reprogrammings. */
    azos_integrity_state_t integ;                           /**< Background integrity checks. */
};

/** Memory accessor used by the RAM test, so tests can model faulty memory. */
typedef struct {
    uint32_t (*read)(void *ctx, uint32_t index);              /**< Read one word. */
    void (*write)(void *ctx, uint32_t index, uint32_t value); /**< Write one word. */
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

uint64_t azos_time_us(const azos_t *os);
uint32_t azos_major_count(const azos_t *os);
uint8_t azos_minor_index(const azos_t *os);
uint8_t azos_tick_index(const azos_t *os);

/* ---- Processes and partitions ------------------------------------------------------------ */

azos_status_t azos_process_stats(const azos_t *os, uint8_t process, azos_process_stats_t *out);
azos_status_t azos_process_enable(azos_t *os, uint8_t process, bool enabled);
uint8_t azos_current_partition(const azos_t *os);
azos_part_mode_t azos_partition_mode(const azos_t *os, uint8_t partition);
azos_status_t azos_partition_restart(azos_t *os, uint8_t partition);
azos_status_t azos_partition_stop(azos_t *os, uint8_t partition);
uint32_t azos_utilisation_pct10(const azos_t *os, bool maximum);
uint32_t azos_partition_cpu_pct10(const azos_t *os, uint8_t partition, bool maximum);

/* ---- Module schedules -------------------------------------------------------------------- */

azos_status_t azos_schedule_set(azos_t *os, uint8_t schedule);
azos_status_t azos_schedule_status(const azos_t *os, azos_schedule_status_t *out);
const char *azos_schedule_name(const azos_t *os, uint8_t schedule);

/* ---- Memory regions ---------------------------------------------------------------------- */

bool azos_mem_allowed(const azos_region_cfg_t *regions, uint8_t n_regions, uint8_t partition,
                      const void *addr, uint32_t len, bool write, uint8_t *region);
azos_status_t azos_mem_check(azos_t *os, const void *addr, uint32_t len, bool write);
void azos_mem_fault(azos_t *os, const void *addr, bool write);

/* ---- Ports ----------------------------------------------------------------------------- */

azos_status_t azos_sampling_write(azos_t *os, uint8_t port, const void *msg, uint16_t len);
azos_status_t azos_sampling_read(azos_t *os, uint8_t port, void *buf, uint16_t size,
                                 uint16_t *len, uint32_t *age_us);
azos_status_t azos_queuing_send(azos_t *os, uint8_t port, const void *msg, uint16_t len);
azos_status_t azos_queuing_receive(azos_t *os, uint8_t port, void *buf, uint16_t size,
                                   uint16_t *len);
uint16_t azos_queuing_count(const azos_t *os, uint8_t port);

/* ---- Health monitor and event log --------------------------------------------------------- */

void azos_hm_report(azos_t *os, azos_error_t error, uint32_t detail);
uint32_t azos_log_count(const azos_t *os);
azos_status_t azos_log_read(const azos_t *os, uint32_t age, azos_log_entry_t *out);

/* ---- Integrity services ----------------------------------------------------------------- */

uint32_t azos_crc32(uint32_t crc, const void *data, size_t len);
int32_t azos_ram_test(const azos_mem_access_t *mem, uint32_t words);
bool azos_config_check(azos_t *os);
azos_status_t azos_integrity_status(const azos_t *os, azos_integrity_status_t *out);
azos_status_t azos_ident(const azos_t *os, azos_ident_t *out);

#ifdef __cplusplus
}
#endif

#endif /* AZOS_H */
