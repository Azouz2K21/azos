/**
 * @file azos_port_host.h
 * @brief AZOS processor port for a desktop host (Windows or POSIX), used by the simulator.
 *
 * The tick is driven by the caller (the simulator's backplane), so no timer interrupt is
 * involved. The execution clock is the host's monotonic high-resolution clock. The watchdog
 * and module reset are recorded so the backplane can model the lane's hardware.
 *
 * The port also models the optional hardware of a flight processor:
 * - a memory protection unit (MPU): the region rights loaded at each partition switch are
 *   kept, and azos_port_host_mpu_allows answers whether the MPU would allow an access;
 * - stack measurement: the host stack below the release point is painted with a pattern
 *   before each process release and scanned after it (high-water mark);
 * - the code image: the executable's code section, for the background image check.
 */
#ifndef AZOS_PORT_HOST_H
#define AZOS_PORT_HOST_H


#include "azos/azos.h"

/** Bytes of host stack painted below the release point for the stack measurement. */
#define AZOS_PORT_HOST_STACK_WINDOW 16384u

/** Bytes left unpainted directly below the painting function's frame. */
#define AZOS_PORT_HOST_STACK_MARGIN 256u

/** Pattern written to unused stack. */
#define AZOS_PORT_HOST_STACK_PATTERN 0xA5C35A3Cu

/** State of one host port instance (one lane). */
typedef struct {
    azos_u32 wdg_kicks;          /**< Watchdog services. */
    azos_u64 last_kick_tick;     /**< Backplane tick of the last service. */
    azos_u64 now_tick;           /**< Backplane tick, set by the backplane. */
    azos_bool reset_requested;        /**< Module reset requested by AZOS. */
    azos_error_t reset_cause;    /**< Error that caused the reset. */
    azos_u32 (*clock_override)(void *ctx); /**< Test clock, or NULL for the host clock. */
    void *clock_ctx;             /**< Argument of the test clock. */
    azos_u8 mpu_partition;       /**< Partition whose regions the MPU holds (AZOS_NO_PARTITION: none). */
    const azos_region_cfg_t *mpu_regions; /**< Region table loaded at the last switch. */
    azos_u8 mpu_n_regions;       /**< Entries in that table. */
    azos_u32 mpu_loads;          /**< MPU programmings. */
    azos_uptr stack_top;         /**< Highest painted address (exclusive). */
    azos_u32 stack_window;       /**< Bytes painted. */
    const void *image_base;      /**< First byte of the code section, or NULL. */
    azos_u32 image_len;          /**< Length of the code section. */
} azos_port_host_t;

void azos_port_host_init(azos_port_host_t *h, azos_port_t *port);
azos_u32 azos_port_host_clock_us(void);
azos_bool azos_port_host_mpu_allows(const azos_port_host_t *h, const void *addr, azos_u32 len,
                               azos_bool write);

#endif /* AZOS_PORT_HOST_H */
