/**
 * @file azos_port_host.h
 * @brief AZOS processor port for a desktop host (Windows or POSIX), used by the simulator.
 *
 * The tick is driven by the caller (the simulator's backplane), so no timer interrupt is
 * involved. The execution clock is the host's monotonic high-resolution clock. The watchdog
 * and module reset are recorded so the backplane can model the lane's hardware.
 */
#ifndef AZOS_PORT_HOST_H
#define AZOS_PORT_HOST_H

#include <stdbool.h>
#include <stdint.h>

#include "azos/azos.h"

/** State of one host port instance (one lane). */
typedef struct {
    uint32_t wdg_kicks;          /**< Watchdog services. */
    uint64_t last_kick_tick;     /**< Backplane tick of the last service. */
    uint64_t now_tick;           /**< Backplane tick, set by the backplane. */
    bool reset_requested;        /**< Module reset requested by AZOS. */
    azos_error_t reset_cause;    /**< Error that caused the reset. */
    uint32_t (*clock_override)(void *ctx); /**< Test clock, or NULL for the host clock. */
    void *clock_ctx;             /**< Argument of the test clock. */
} azos_port_host_t;

void azos_port_host_init(azos_port_host_t *h, azos_port_t *port);
uint32_t azos_port_host_clock_us(void);

#endif /* AZOS_PORT_HOST_H */
