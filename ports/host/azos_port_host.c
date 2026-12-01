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

#if defined(__linux__)
/* Start of the executable and end of its code, defined by the GNU and LLVM linkers. */
extern const char __executable_start[];
extern const char etext[];
#endif

/** Bytes of one stack word. */
#define STACK_WORD 4u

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
 * @brief MPU service of the port: load the region rights of a partition.
 *
 * @llr LLR-PORT-HOST-406 The MPU service shall record the partition and the region table it is
 *      given, as an MPU loaded with that partition's rights, and count the programming.
 * @trace HLR-AZOS-052
 */
static void host_mpu_switch(void *ctx, uint8_t partition, const azos_region_cfg_t *regions,
                            uint8_t n_regions)
{
    azos_port_host_t *h = (azos_port_host_t *)ctx;
    h->mpu_partition = partition;
    h->mpu_regions = regions;
    h->mpu_n_regions = n_regions;
    h->mpu_loads++;
}

/**
 * @brief Whether the modelled MPU allows an access by the partition it is loaded for.
 *
 * @llr LLR-PORT-HOST-407 azos_port_host_mpu_allows shall return false for a NULL port and
 *      otherwise the decision of azos_mem_allowed for the partition and region table last
 *      loaded into the MPU.
 * @trace HLR-AZOS-052
 */
bool azos_port_host_mpu_allows(const azos_port_host_t *h, const void *addr, uint32_t len,
                               bool write)
{
    return (h != NULL) && azos_mem_allowed(h->mpu_regions, h->mpu_n_regions, h->mpu_partition,
                                           addr, len, write, NULL);
}

/**
 * @brief Stack service of the port: paint the host stack below the caller.
 *
 * The host runs every process on the simulator's own stack, which grows downwards. The words
 * from AZOS_PORT_HOST_STACK_MARGIN bytes below this function's frame down to
 * AZOS_PORT_HOST_STACK_WINDOW bytes further are filled with a pattern, from the top down so
 * that the host extends its stack page by page.
 *
 * @llr LLR-PORT-HOST-408 The stack paint service shall fill AZOS_PORT_HOST_STACK_WINDOW bytes of
 *      the host stack, ending AZOS_PORT_HOST_STACK_MARGIN bytes below its own frame, with
 *      AZOS_PORT_HOST_STACK_PATTERN, writing from the highest word down, and record the top
 *      and size of the painted area.
 * @trace HLR-AZOS-052
 */
static void host_stack_paint(void *ctx)
{
    azos_port_host_t *h = (azos_port_host_t *)ctx;
    volatile uint32_t marker = 0u;
    uintptr_t top = ((uintptr_t)&marker - AZOS_PORT_HOST_STACK_MARGIN) &
                    ~(uintptr_t)(STACK_WORD - 1u);
    uintptr_t a = top;
    uint32_t n = AZOS_PORT_HOST_STACK_WINDOW / STACK_WORD;
    while (n > 0u) {
        a -= STACK_WORD;
        *(volatile uint32_t *)a = AZOS_PORT_HOST_STACK_PATTERN;
        n--;
    }
    h->stack_top = top;
    h->stack_window = AZOS_PORT_HOST_STACK_WINDOW;
    marker = 1u;
}

/**
 * @brief Stack service of the port: bytes of stack used since the paint.
 *
 * @llr LLR-PORT-HOST-409 The stack use service shall return 0 when no area is painted, and
 *      otherwise the distance from the top of the painted area to the lowest word that no
 *      longer holds the pattern, plus AZOS_PORT_HOST_STACK_MARGIN (the result is at least the
 *      margin and at most the window plus the margin).
 * @trace HLR-AZOS-052
 */
static uint32_t host_stack_used(void *ctx)
{
    const azos_port_host_t *h = (const azos_port_host_t *)ctx;
    uint32_t used = 0u;
    if (h->stack_window > 0u) {
        uintptr_t a = h->stack_top - h->stack_window;
        while ((a < h->stack_top) && (*(const volatile uint32_t *)a == AZOS_PORT_HOST_STACK_PATTERN)) {
            a += STACK_WORD;
        }
        used = (uint32_t)(h->stack_top - a) + AZOS_PORT_HOST_STACK_MARGIN;
    }
    return used;
}

/**
 * @brief Find the code section of the running executable.
 *
 * @llr LLR-PORT-HOST-410 On Windows the code image shall be the ".text" section of the running
 *      executable found from its PE headers; on Linux the bytes from the start of the
 *      executable to the end of its code; on other hosts none.
 * @trace HLR-AZOS-052
 */
static void host_find_image(azos_port_host_t *h)
{
#if defined(_WIN32)
    static const char k_text[8] = { '.', 't', 'e', 'x', 't', '\0', '\0', '\0' };
    const uint8_t *mod = (const uint8_t *)(const void *)GetModuleHandleA(NULL);
    h->image_base = NULL;
    h->image_len = 0u;
    if (mod != NULL) {
        const IMAGE_DOS_HEADER *dos = (const IMAGE_DOS_HEADER *)(const void *)mod;
        const IMAGE_NT_HEADERS *nt = (const IMAGE_NT_HEADERS *)(const void *)(mod + dos->e_lfanew);
        const IMAGE_SECTION_HEADER *sec = (const IMAGE_SECTION_HEADER *)(const void *)(
            (const uint8_t *)&nt->OptionalHeader + nt->FileHeader.SizeOfOptionalHeader);
        WORD i;
        for (i = 0u; (i < nt->FileHeader.NumberOfSections) && (h->image_base == NULL); i++) {
            uint8_t k;
            bool same = true;
            for (k = 0u; k < 8u; k++) {
                if (sec[i].Name[k] != (BYTE)k_text[k]) {
                    same = false;
                }
            }
            if (same) {
                h->image_base = mod + sec[i].VirtualAddress;
                h->image_len = (uint32_t)sec[i].Misc.VirtualSize;
            }
        }
    }
#elif defined(__linux__)
    h->image_base = __executable_start;
    h->image_len = (uint32_t)((uintptr_t)etext - (uintptr_t)__executable_start);
#else
    h->image_base = NULL;
    h->image_len = 0u;
#endif
}

/**
 * @brief Code image service of the port.
 *
 * @llr LLR-PORT-HOST-411 The code image service shall give the code section found at
 *      initialisation and return false when none was found.
 * @trace HLR-AZOS-052
 */
static bool host_image(void *ctx, const void **base, uint32_t *len)
{
    const azos_port_host_t *h = (const azos_port_host_t *)ctx;
    *base = h->image_base;
    *len = h->image_len;
    return (h->image_base != NULL) && (h->image_len > 0u);
}

/**
 * @brief Initialise a host port and fill in the AZOS port table.
 *
 * @llr LLR-PORT-HOST-005 azos_port_host_init shall clear the port state and fill the AZOS
 *      port table with the host execution clock, watchdog and reset services and no critical
 *      section services (the host port is single-threaded).
 * @llr LLR-PORT-HOST-412 azos_port_host_init shall also fill in the MPU, stack paint, stack use
 *      and code image services, leave the RAM access services empty (direct access), mark the
 *      MPU as loaded for no partition and find the code image.
 * @trace HLR-AZOS-020, HLR-AZOS-052
 */
void azos_port_host_init(azos_port_host_t *h, azos_port_t *port)
{
    (void)memset(h, 0, sizeof(*h));
    h->mpu_partition = AZOS_NO_PARTITION;
    host_find_image(h);
    port->exec_clock_us = host_exec_clock;
    port->wdg_kick = host_wdg_kick;
    port->module_reset = host_module_reset;
    port->crit_enter = NULL;
    port->crit_exit = NULL;
    port->ctx = h;
    port->mpu_switch = host_mpu_switch;
    port->stack_paint = host_stack_paint;
    port->stack_used = host_stack_used;
    port->image = host_image;
    port->ram_read = NULL;
    port->ram_write = NULL;
}
