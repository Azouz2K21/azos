/**
 * @file azos_port_host.c
 * @brief AZOS processor port for a desktop host.
 */
#include <string.h>

#include "azos_port_host.h"

#if defined(_WIN32)
#include <windows.h>
#else
#include <time.h>
#endif

/**
 * @brief Host monotonic clock in microseconds (wraps every 71 minutes).
 *
 * @llr LLR-PORT-HOST-001 The host clock shall return the host's monotonic high-resolution
 *      time in microseconds, truncated to 32 bits.
 * @trace HLR-AZOS-020
 */
uint32_t azos_port_host_clock_us(void)
{
#if defined(_WIN32)
    static LARGE_INTEGER freq;
    LARGE_INTEGER now;
    if (freq.QuadPart == 0) {
        (void)QueryPerformanceFrequency(&freq);
    }
    (void)QueryPerformanceCounter(&now);
    return (uint32_t)((uint64_t)((now.QuadPart / freq.QuadPart) * 1000000LL +
                                 ((now.QuadPart % freq.QuadPart) * 1000000LL) / freq.QuadPart));
#else
    struct timespec ts;
    (void)clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u);
#endif
}

/**
 * @brief Execution clock service of the port.
 *
 * @llr LLR-PORT-HOST-002 The execution clock shall use the test clock when one is installed
 *      and the host clock otherwise.
 * @trace HLR-AZOS-020
 */
static uint32_t host_exec_clock(void *ctx)
{
    azos_port_host_t *h = (azos_port_host_t *)ctx;
    return (h->clock_override != NULL) ? h->clock_override(h->clock_ctx) : azos_port_host_clock_us();
}

/**
 * @brief Watchdog service of the port.
 *
 * @llr LLR-PORT-HOST-003 The watchdog service shall count the service and record the
 *      backplane tick at which it happened.
 * @trace HLR-AZOS-020
 */
static void host_wdg_kick(void *ctx)
{
    azos_port_host_t *h = (azos_port_host_t *)ctx;
    h->wdg_kicks++;
    h->last_kick_tick = h->now_tick;
}

/**
 * @brief Module reset service of the port.
 *
 * @llr LLR-PORT-HOST-004 The module reset service shall record the request and its cause for
 *      the backplane.
 * @trace HLR-AZOS-020
 */
static void host_module_reset(void *ctx, azos_error_t cause)
{
    azos_port_host_t *h = (azos_port_host_t *)ctx;
    h->reset_requested = true;
    h->reset_cause = cause;
}

/**
 * @brief Initialise a host port and fill in the AZOS port table.
 *
 * @llr LLR-PORT-HOST-005 azos_port_host_init shall clear the port state and fill the AZOS
 *      port table with the host execution clock, watchdog and reset services and no critical
 *      section services (the host port is single-threaded).
 * @trace HLR-AZOS-020
 */
void azos_port_host_init(azos_port_host_t *h, azos_port_t *port)
{
    (void)memset(h, 0, sizeof(*h));
    port->exec_clock_us = host_exec_clock;
    port->wdg_kick = host_wdg_kick;
    port->module_reset = host_module_reset;
    port->crit_enter = NULL;
    port->crit_exit = NULL;
    port->ctx = h;
}
