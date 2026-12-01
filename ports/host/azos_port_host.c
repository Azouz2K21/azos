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
extern const azos_char __executable_start[];
extern const azos_char etext[];
#endif

/**
 * @brief Host monotonic clock in microseconds (wraps every 71 minutes).
 *
 * @llr LLR-PORT-HOST-001 The host clock shall return the host's monotonic high-resolution
 *      time in microseconds, truncated to 32 bits.
 * @trace HLR-AZOS-020
 */
azos_u32 azos_port_host_clock_us(void)
{
#if defined(_WIN32)
    static LARGE_INTEGER freq;
    LARGE_INTEGER now;
    if (freq.QuadPart == 0) {
        (void)QueryPerformanceFrequency(&freq);
    }
    (void)QueryPerformanceCounter(&now);
    return (azos_u32)((azos_u64)((now.QuadPart / freq.QuadPart) * 1000000LL +
                                 ((now.QuadPart % freq.QuadPart) * 1000000LL) / freq.QuadPart));
#else
    struct timespec ts;
    (void)clock_gettime(CLOCK_MONOTONIC, &ts);
    return (azos_u32)((azos_u64)ts.tv_sec * 1000000u + (azos_u64)ts.tv_nsec / 1000u);
#endif
}

/**
 * @brief Execution clock service of the port.
 *
 * @llr LLR-PORT-HOST-002 The execution clock shall use the test clock when one is installed
 *      and the host clock otherwise.
 * @trace HLR-AZOS-020
 */
static azos_u32 host_exec_clock(void *ctx)
{
    azos_port_host_t *h = (azos_port_host_t *)ctx;
    return (h->clock_override != NULL) ? h->clock_override(h->clock_ctx)
                                       : azos_port_host_clock_us();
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
    h->reset_requested = AZOS_TRUE;
    h->reset_cause = cause;
}

/**
 * @brief MPU service of the port: load the region rights of a partition.
 *
 * @llr LLR-PORT-HOST-406 The MPU service shall record the partition and the region table it is
 *      given, as an MPU loaded with that partition's rights, and count the programming.
 * @trace HLR-AZOS-052
 */
static void host_mpu_switch(void *ctx, azos_u8 partition, const azos_region_cfg_t *regions,
                            azos_u8 n_regions)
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
azos_bool azos_port_host_mpu_allows(const azos_port_host_t *h, const void *addr, azos_u32 len,
                               azos_bool write)
{
    return (h != NULL) && azos_mem_allowed(h->mpu_regions, h->mpu_n_regions, h->mpu_partition,
                                           addr, len, write, NULL);
}

/**
 * @brief Stack service of the port: paint the host stack below the caller.
 *
 * The host runs every process on the simulator's own stack, which grows downwards. The words
 * from AZOS_PORT_HOST_STACK_MARGIN bytes below this function's frame down to the requested
 * size further are filled with a pattern, from the top down so that the host extends its stack
 * page by page.
 *
 * @llr LLR-PORT-HOST-408 The stack paint service shall fill the requested number of bytes
 *      (AZOS_PORT_HOST_STACK_WINDOW when 0 or more is requested), rounded down to whole words,
 *      of the host stack ending AZOS_PORT_HOST_STACK_MARGIN bytes below its own frame with
 *      AZOS_PORT_HOST_STACK_PATTERN, writing from the highest word down, and record the top and
 *      size of the painted area.
 * @trace HLR-AZOS-052
 */
static void host_stack_paint(void *ctx, azos_u32 bytes)
{
    azos_port_host_t *h = (azos_port_host_t *)ctx;
    volatile azos_u32 marker = 0u;
    azos_u32 window = ((bytes == 0u) || (bytes > AZOS_PORT_HOST_STACK_WINDOW))
                          ? AZOS_PORT_HOST_STACK_WINDOW
                          : (bytes & ~(AZOS_PORT_HOST_STACK_WORD - 1u));
    azos_uptr top = ((azos_uptr)&marker - AZOS_PORT_HOST_STACK_MARGIN) &
                    ~(azos_uptr)(AZOS_PORT_HOST_STACK_WORD - 1u);
    azos_uptr a = top;
    azos_u32 n = window / AZOS_PORT_HOST_STACK_WORD;
    while (n > 0u) {
        a -= AZOS_PORT_HOST_STACK_WORD;
        *(volatile azos_u32 *)a = AZOS_PORT_HOST_STACK_PATTERN;
        n--;
    }
    h->stack_top = top;
    h->stack_window = window;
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
static azos_u32 host_stack_used(void *ctx)
{
    const azos_port_host_t *h = (const azos_port_host_t *)ctx;
    azos_u32 used = 0u;
    if (h->stack_window > 0u) {
        azos_uptr a = h->stack_top - h->stack_window;
        while ((a < h->stack_top) &&
               (*(const volatile azos_u32 *)a == AZOS_PORT_HOST_STACK_PATTERN)) {
            a += AZOS_PORT_HOST_STACK_WORD;
        }
        used = (azos_u32)(h->stack_top - a) + AZOS_PORT_HOST_STACK_MARGIN;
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
    static const azos_char k_text[8] = { '.', 't', 'e', 'x', 't', '\0', '\0', '\0' };
    const azos_u8 *mod = (const azos_u8 *)(const void *)GetModuleHandleA(NULL);
    h->image_base = NULL;
    h->image_len = 0u;
    if (mod != NULL) {
        const IMAGE_DOS_HEADER *dos = (const IMAGE_DOS_HEADER *)(const void *)mod;
        const IMAGE_NT_HEADERS *nt = (const IMAGE_NT_HEADERS *)(const void *)(mod + dos->e_lfanew);
        const IMAGE_SECTION_HEADER *sec = (const IMAGE_SECTION_HEADER *)(const void *)(
            (const azos_u8 *)&nt->OptionalHeader + nt->FileHeader.SizeOfOptionalHeader);
        WORD i;
        for (i = 0u; (i < nt->FileHeader.NumberOfSections) && (h->image_base == NULL); i++) {
            azos_u8 k;
            azos_bool same = AZOS_TRUE;
            for (k = 0u; k < 8u; k++) {
                if (sec[i].Name[k] != (BYTE)k_text[k]) {
                    same = AZOS_FALSE;
                }
            }
            if (same) {
                h->image_base = mod + sec[i].VirtualAddress;
                h->image_len = (azos_u32)sec[i].Misc.VirtualSize;
            }
        }
    }
#elif defined(__linux__)
    h->image_base = __executable_start;
    h->image_len = (azos_u32)((azos_uptr)etext - (azos_uptr)__executable_start);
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
static azos_bool host_image(void *ctx, const void **base, azos_u32 *len)
{
    const azos_port_host_t *h = (const azos_port_host_t *)ctx;
    *base = h->image_base;
    *len = h->image_len;
    return (h->image_base != NULL) && (h->image_len > 0u);
}

/**
 * @brief NVM read service of the port.
 *
 * @llr LLR-PORT-HOST-413 The NVM read service shall copy the bytes from the attached NVM window
 *      and return false when no window is attached, the buffer is NULL or the bytes are not all
 *      inside the window.
 * @trace HLR-AZOS-052
 */
static azos_bool host_nvm_read(void *ctx, azos_u32 offset, void *data, azos_u32 len)
{
    const azos_port_host_t *h = (const azos_port_host_t *)ctx;
    azos_bool ok = (h->nvm != NULL) && (data != NULL) && (offset <= h->nvm_bytes) &&
                   (len <= (h->nvm_bytes - offset));
    if (ok) {
        (void)memcpy(data, &h->nvm[offset], len);
    }
    return ok;
}

/**
 * @brief NVM write service of the port.
 *
 * @llr LLR-PORT-HOST-414 The NVM write service shall check its arguments as the read service
 *      does, copy the bytes into the window, count the write and mark the NVM as written.
 * @trace HLR-AZOS-052
 */
static azos_bool host_nvm_write(void *ctx, azos_u32 offset, const void *data, azos_u32 len)
{
    azos_port_host_t *h = (azos_port_host_t *)ctx;
    azos_bool ok = (h->nvm != NULL) && (data != NULL) && (offset <= h->nvm_bytes) &&
                   (len <= (h->nvm_bytes - offset));
    if (ok) {
        (void)memcpy(&h->nvm[offset], data, len);
        h->nvm_writes++;
        if (h->nvm_dirty != NULL) {
            *h->nvm_dirty = AZOS_TRUE;
        }
    }
    return ok;
}

/**
 * @brief Give the fault log a window of the caller's NVM model.
 *
 * @llr LLR-PORT-HOST-415 azos_port_host_attach_nvm shall do nothing for a NULL port, and otherwise
 *      record the window and the written flag and fill in the port table's NVM services and
 *      size (no services and size 0 for a NULL window).
 * @trace HLR-AZOS-052
 */
void azos_port_host_attach_nvm(azos_port_host_t *h, azos_port_t *port, azos_u8 *mem,
                               azos_u32 bytes, azos_bool *dirty)
{
    if ((h != NULL) && (port != NULL)) {
        h->nvm = mem;
        h->nvm_bytes = (mem != NULL) ? bytes : 0u;
        h->nvm_dirty = dirty;
        port->nvm_read = (mem != NULL) ? host_nvm_read : NULL;
        port->nvm_write = (mem != NULL) ? host_nvm_write : NULL;
        port->nvm_bytes = h->nvm_bytes;
    }
}

/**
 * @brief Reference clock service of the port.
 *
 * @llr LLR-PORT-HOST-416 The reference clock shall be the backplane tick times
 *      AZOS_PORT_HOST_TICK_US.
 * @trace HLR-AZOS-052
 */
static azos_u64 host_ref_clock(void *ctx)
{
    const azos_port_host_t *h = (const azos_port_host_t *)ctx;
    return h->now_tick * (azos_u64)AZOS_PORT_HOST_TICK_US;
}

/**
 * @brief Watchdog view service of the port.
 *
 * @llr LLR-PORT-HOST-417 The watchdog view shall be 0 before the first service and otherwise the
 *      backplane ticks since the last service times AZOS_PORT_HOST_TICK_US, saturated to 32 bits.
 * @trace HLR-AZOS-052
 */
static azos_u32 host_wdg_age(void *ctx)
{
    const azos_port_host_t *h = (const azos_port_host_t *)ctx;
    azos_u64 age = 0u;
    if ((h->wdg_kicks > 0u) && (h->now_tick >= h->last_kick_tick)) {
        age = (h->now_tick - h->last_kick_tick) * (azos_u64)AZOS_PORT_HOST_TICK_US;
    }
    return (age > AZOS_U32_MAX) ? AZOS_U32_MAX : (azos_u32)age;
}

/**
 * @brief Trap count service of the port.
 *
 * @llr LLR-PORT-HOST-418 The trap count service shall return the traps counted by
 *      azos_port_host_trap.
 * @trace HLR-AZOS-052
 */
static azos_u32 host_trap_count(void *ctx)
{
    const azos_port_host_t *h = (const azos_port_host_t *)ctx;
    return h->traps;
}

/**
 * @brief Count an unexpected trap (fault injection: the host takes no real traps).
 *
 * @llr LLR-PORT-HOST-419 azos_port_host_trap shall add one to the trap count of a non-NULL port.
 * @trace HLR-AZOS-052
 */
void azos_port_host_trap(azos_port_host_t *h)
{
    if (h != NULL) {
        h->traps++;
    }
}

/**
 * @brief Initialise a host port and fill in the AZOS port table.
 *
 * @llr LLR-PORT-HOST-005 azos_port_host_init shall clear the port state and fill the AZOS
 *      port table with the host execution clock, watchdog and reset services and no critical
 *      section services (the host port is single-threaded).
 * @llr LLR-PORT-HOST-412 azos_port_host_init shall also fill in the MPU, stack paint, stack use,
 *      code image, reference clock, watchdog view and trap count services, leave the RAM access
 *      and NVM services empty (direct RAM access; no NVM until azos_port_host_attach_nvm), mark
 *      the MPU as loaded for no partition and find the code image.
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
    port->nvm_read = NULL;
    port->nvm_write = NULL;
    port->nvm_bytes = 0u;
    port->ref_clock_us = host_ref_clock;
    port->wdg_age_us = host_wdg_age;
    port->trap_count = host_trap_count;
}
