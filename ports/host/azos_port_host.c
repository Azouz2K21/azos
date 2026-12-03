/**
 * @file azos_port_host.c
 * @brief AZOS processor port for a desktop host.
 */
#include <string.h>

#include "azos_port_host.h"
#include "azos_port_host_params.h"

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
 * @brief Host monotonic clock in microseconds: real time.
 *
 * The port measures durations with it (execution-time stretches, tick ages, waits) against the
 * processor time, which the host counts in the raw time-stamp counter. On Linux it is therefore
 * CLOCK_MONOTONIC_RAW: CLOCK_MONOTONIC is slewed by the time synchronisation, by up to 10 %
 * through the kernel's tick adjustment (WSL 2 under load: 1.5 % slow, so that processor time ran
 * faster than it; docs/design/os-timing.md section 6). The performance counter of Windows is not
 * slewed.
 *
 * @llr LLR-PORT-HOST-701 azos_port_host_wall_us shall return the host's monotonic
 *      high-resolution time in microseconds, not slewed by time synchronisation (Windows: the
 *      performance counter; POSIX: CLOCK_MONOTONIC_RAW where the host defines it, else
 *      CLOCK_MONOTONIC).
 * @trace HLR-AZOS-072
 */
azos_u64 azos_port_host_wall_us(void)
{
    azos_u64 us;
#if defined(_WIN32)
    static LARGE_INTEGER freq;
    LARGE_INTEGER now;
    LONGLONG per_s = (LONGLONG)AZOS_PORT_HOST_US_PER_S;
    if (freq.QuadPart == 0) {
        (void)QueryPerformanceFrequency(&freq);
    }
    (void)QueryPerformanceCounter(&now);
    us = (azos_u64)(((now.QuadPart / freq.QuadPart) * per_s) +
                    (((now.QuadPart % freq.QuadPart) * per_s) / freq.QuadPart));
#else
    struct timespec ts;
#if defined(CLOCK_MONOTONIC_RAW)
    (void)clock_gettime(CLOCK_MONOTONIC_RAW, &ts);
#else
    (void)clock_gettime(CLOCK_MONOTONIC, &ts);
#endif
    us = ((azos_u64)ts.tv_sec * AZOS_PORT_HOST_US_PER_S) +
         ((azos_u64)ts.tv_nsec / AZOS_PORT_HOST_NS_PER_US);
#endif
    return us;
}

/**
 * @brief Host monotonic clock in microseconds (wraps every 71 minutes).
 *
 * @llr LLR-PORT-HOST-001 The host clock shall return the host's monotonic high-resolution
 *      time in microseconds, truncated to 32 bits.
 * @trace HLR-AZOS-020
 */
azos_u32 azos_port_host_clock_us(void)
{
    return (azos_u32)azos_port_host_wall_us();
}

#if defined(_WIN32)
#if !(defined(__x86_64__) || defined(_M_X64) || defined(__i386__) || defined(_M_IX86))
#error "The Windows execution clock converts time-stamp counter cycles: x86 and x86-64 hosts only"
#endif
/**
 * @brief Read the time-stamp counter together with the host monotonic time.
 *
 * The counter is read between two readings of the monotonic time, again until they are at most
 * 1 us apart; the first of them is then less than 2 us before the moment of the reading,
 * whatever the scheduler did (a preemption between the readings makes them further apart).
 *
 * @llr LLR-PORT-HOST-709 On Windows, host_tsc_reading shall read the time-stamp counter between
 *      two readings of the host monotonic time, repeat until those are at most 1 us apart, and
 *      give the counter and the first of the two times.
 * @trace HLR-AZOS-071
 */
static void host_tsc_reading(azos_u64 *tsc, azos_u64 *wall_us)
{
    azos_u64 w0;
    azos_u64 w1;
    azos_u64 c;
    do {
        w0 = azos_port_host_wall_us();
        c = (azos_u64)ReadTimeStampCounter();
        w1 = azos_port_host_wall_us();
    } while ((w1 - w0) > 1u);
    *tsc = c;
    *wall_us = w0;
}

/**
 * @brief Rate of the time-stamp counter, cycles per millisecond, measured once.
 *
 * QueryThreadCycleTime counts cycles of the time-stamp counter (TSC) while the thread runs, so
 * its cycles divided by the TSC's rate are the thread's processor time. The TSC counts at a
 * constant rate in real time, whether this thread runs or not (an invariant TSC), so its rate is
 * measured between two readings of the TSC and the performance counter AZOS_PORT_HOST_CAL_US
 * apart: a preemption of this thread changes neither count. (The thread's own cycles while it
 * spins are not a measure of that rate: on a loaded host the scheduler takes part of every spin,
 * and rates 1 to 23 % low were measured, which made the processor time run faster than real
 * time.) GetThreadTimes is not used because it advances only at the scheduler's clock tick.
 *
 * @llr LLR-PORT-HOST-702 On Windows, at its first use, the rate of the time-stamp counter shall
 *      be measured as the cycles counted between two readings of LLR-PORT-HOST-709 at least
 *      AZOS_PORT_HOST_CAL_US of host monotonic time apart, divided by that time (at least one
 *      cycle per millisecond).
 * @trace HLR-AZOS-071
 */
static azos_u64 host_cycles_per_ms(void)
{
    static azos_u64 rate = 0u;
    if (rate == 0u) {
        azos_u64 c0;
        azos_u64 w0;
        azos_u64 c1;
        azos_u64 w1;
        host_tsc_reading(&c0, &w0);
        do {
            host_tsc_reading(&c1, &w1);
        } while ((w1 - w0) < AZOS_PORT_HOST_CAL_US);
        rate = ((c1 - c0) * AZOS_PORT_HOST_US_PER_MS) / (w1 - w0);
        if (rate == 0u) {
            rate = 1u;
        }
    }
    return rate;
}
#endif

/**
 * @brief Processor time of the calling thread in microseconds (wraps every 71 minutes).
 *
 * @llr LLR-PORT-HOST-703 azos_port_host_cpu_us shall return the processor time used by the
 *      calling thread in microseconds, truncated to 32 bits: on Windows the thread cycle count
 *      (QueryThreadCycleTime) divided by the rate of LLR-PORT-HOST-702, on POSIX hosts
 *      CLOCK_THREAD_CPUTIME_ID.
 * @trace HLR-AZOS-071
 */
azos_u32 azos_port_host_cpu_us(void)
{
    azos_u64 us;
#if defined(_WIN32)
    ULONG64 cycles = 0u;
    azos_u64 rate = host_cycles_per_ms();
    (void)QueryThreadCycleTime(GetCurrentThread(), &cycles);
    us = (((azos_u64)cycles / rate) * AZOS_PORT_HOST_US_PER_MS) +
         ((((azos_u64)cycles % rate) * AZOS_PORT_HOST_US_PER_MS) / rate);
#else
    struct timespec ts;
    (void)clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
    us = ((azos_u64)ts.tv_sec * AZOS_PORT_HOST_US_PER_S) +
         ((azos_u64)ts.tv_nsec / AZOS_PORT_HOST_NS_PER_US);
#endif
    return (azos_u32)us;
}

/**
 * @brief Execution time of a lane: the thread's processor time, read at the start of every
 *        release and otherwise at most once per AZOS_PORT_HOST_CPU_READ_US of real time.
 *
 * Reading the processor time is a system call (about 0.3 us on Windows, against 0.02 us for the
 * performance counter) and the kernel reads the execution clock about nine times per tick. A
 * stretch of real time shorter than AZOS_PORT_HOST_CPU_READ_US cannot hide a preemption long
 * enough to overrun a budget, so it is counted as it is; any longer stretch is counted in
 * processor time, as the processor time used since the last reading less the real time already
 * counted since then. Whatever the thread did not run in those earlier stretches is taken off
 * the stretch that reads the processor time. So that it is never taken off a release, the start
 * of every release reads the processor time: the stack paint marks it (the kernel paints just
 * before it reads a release's start time, LLR-AZOS-STK-001). A release is then counted in
 * processor time when it lasts AZOS_PORT_HOST_CPU_READ_US of real time or more, and in real
 * time (less than that) otherwise, and never more than AZOS_PORT_HOST_EXEC_ERR_US short of its
 * processor time (docs/design/os-timing.md section 3).
 *
 * @llr LLR-PORT-HOST-708 host_exec_time shall keep the execution time of the port in
 *      microseconds. At its first use it shall read the thread's processor time and add nothing.
 *      Afterwards, while no release start is marked (LLR-PORT-HOST-710) and less than
 *      AZOS_PORT_HOST_CPU_READ_US of host monotonic time has passed since the last
 *      processor-time reading, it shall add the monotonic time since its previous use;
 *      otherwise it shall read the processor time again and add the processor time used since
 *      the last reading less the monotonic time already added since then, limited to 0 and to
 *      the monotonic time since its previous use. Every use shall clear the mark.
 * @trace HLR-AZOS-071
 */
static azos_u32 host_exec_time(azos_port_host_t *h)
{
    azos_u64 now = azos_port_host_wall_us();
    azos_u64 gap = now - h->exec_wall_us;
    if (h->exec_cpu_wall_us == 0u) {
        h->exec_cpu_us = azos_port_host_cpu_us();
        h->exec_cpu_wall_us = now;
    } else if (!h->exec_start && ((now - h->exec_cpu_wall_us) < AZOS_PORT_HOST_CPU_READ_US)) {
        h->exec_us += gap;
    } else {
        azos_u32 cpu = azos_port_host_cpu_us();
        azos_u64 used = (azos_u64)(azos_u32)(cpu - h->exec_cpu_us);
        azos_u64 added = h->exec_wall_us - h->exec_cpu_wall_us;
        azos_u64 more = (used > added) ? (used - added) : 0u;
        h->exec_us += (more < gap) ? more : gap;
        h->exec_cpu_us = cpu;
        h->exec_cpu_wall_us = now;
    }
    h->exec_wall_us = now;
    h->exec_start = AZOS_FALSE;
    return (azos_u32)h->exec_us;
}

/**
 * @brief Execution clock service of the port.
 *
 * On a desktop host the simulator shares the processor with other programs; the time they take
 * while a process runs is not the process's execution time, so the clock is the processor time
 * of the simulator's thread. Real time is watched separately, by the frame deadline.
 *
 * @llr LLR-PORT-HOST-002 The execution clock shall use the test clock when one is installed
 *      and the execution time of LLR-PORT-HOST-708 otherwise.
 * @trace HLR-AZOS-020, HLR-AZOS-071
 */
static azos_u32 host_exec_clock(void *ctx)
{
    azos_port_host_t *h = (azos_port_host_t *)ctx;
    return (h->clock_override != NULL) ? h->clock_override(h->clock_ctx) : host_exec_time(h);
}

/**
 * @brief Tick age service of the port: real time since the backplane released the tick.
 *
 * @llr LLR-PORT-HOST-704 The tick age service shall return 0 while no release time is set (the
 *      backplane does not run in real time), and otherwise the host monotonic time elapsed
 *      since the release time (0 when that is in the future), limited to AZOS_U32_MAX.
 * @trace HLR-AZOS-072
 */
static azos_u32 host_tick_age(void *ctx)
{
    const azos_port_host_t *h = (const azos_port_host_t *)ctx;
    azos_u64 age = 0u;
    if (h->release_us != 0u) {
        azos_u64 now = azos_port_host_wall_us();
        if (now > h->release_us) {
            age = now - h->release_us;
        }
    }
    return (age > AZOS_U32_MAX) ? AZOS_U32_MAX : (azos_u32)age;
}

/**
 * @brief Keep the processor busy for a given processor time (fault injection).
 *
 * @llr LLR-PORT-HOST-705 azos_port_host_burn shall return once the processor time of the
 *      calling thread has advanced by at least the given number of microseconds.
 * @trace HLR-AZOS-073
 */
void azos_port_host_burn(azos_u32 cpu_us)
{
    azos_u32 t0 = azos_port_host_cpu_us();
    while ((azos_port_host_cpu_us() - t0) < cpu_us) {
        /* busy */
    }
}

/**
 * @brief Wait for a given real time without using the processor (fault injection).
 *
 * Each wake-up costs processor time (about 10 us in WSL 2), so the thread sleeps the whole
 * remaining time at once instead of in short steps: a wait must not become a budget overrun.
 *
 * @llr LLR-PORT-HOST-706 azos_port_host_wait shall sleep for the remaining time (on Windows
 *      rounded up to whole milliseconds), again until the host monotonic time has advanced by
 *      at least the given number of microseconds.
 * @trace HLR-AZOS-073
 */
void azos_port_host_wait(azos_u32 wall_us)
{
    azos_u64 t0 = azos_port_host_wall_us();
    azos_u64 spent = 0u;
    while (spent < wall_us) {
        azos_u64 rest = (azos_u64)wall_us - spent;
#if defined(_WIN32)
        Sleep((DWORD)((rest + AZOS_PORT_HOST_US_PER_MS - 1u) / AZOS_PORT_HOST_US_PER_MS));
#else
        struct timespec ts;
        ts.tv_sec = (time_t)(rest / AZOS_PORT_HOST_US_PER_S);
        ts.tv_nsec = (azos_s64)((rest % AZOS_PORT_HOST_US_PER_S) * AZOS_PORT_HOST_NS_PER_US);
        (void)nanosleep(&ts, NULL);
#endif
        spent = azos_port_host_wall_us() - t0;
    }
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

/* A double word of the painted area is the pattern twice, and is what azos_u64 holds. */
AZOS_STATIC_ASSERT(((azos_u32)(AZOS_PORT_HOST_STACK_PAIR & AZOS_U32_MAX) == AZOS_PORT_HOST_STACK_PATTERN) &&
                   ((azos_u32)(AZOS_PORT_HOST_STACK_PAIR >> AZOS_U32_BITS) == AZOS_PORT_HOST_STACK_PATTERN),
                   host_stack_pair_is_the_pattern_twice);
AZOS_STATIC_ASSERT(sizeof(azos_u64) == AZOS_PORT_HOST_STACK_PAIR_BYTES, host_stack_pair_is_a_u64);
/* The paint and the scan access four double words in each step of their loops. */
AZOS_STATIC_ASSERT(AZOS_PORT_HOST_STACK_GROUP_BYTES ==
                       (AZOS_PORT_HOST_STACK_PAIR_BYTES + AZOS_PORT_HOST_STACK_PAIR_BYTES +
                        AZOS_PORT_HOST_STACK_PAIR_BYTES + AZOS_PORT_HOST_STACK_PAIR_BYTES),
                   host_stack_group_is_four_pairs);

/**
 * @brief Stack service of the port: paint the host stack below the caller.
 *
 * The host runs every process on the simulator's own stack, which grows downwards. The words
 * from AZOS_PORT_HOST_STACK_MARGIN bytes below this function's frame down to the requested
 * size further are filled with a pattern, from the top down so that the host extends its stack
 * page by page.
 *
 * The kernel paints and scans the whole stack budget at every release (2064 words for a process
 * of the flight software), so the area ends on a double-word boundary and is written two words
 * at a time, four double words in each step of the loop; a lowest word that has no partner is
 * written by itself. Every word of the area holds the pattern afterwards, as after a
 * word-by-word fill.
 *
 * @llr LLR-PORT-HOST-408 The stack paint service shall fill the requested number of bytes
 *      (AZOS_PORT_HOST_STACK_WINDOW when 0 or more is requested), rounded down to whole words,
 *      of the host stack ending at the double-word boundary at or next below
 *      AZOS_PORT_HOST_STACK_MARGIN bytes below its own frame with AZOS_PORT_HOST_STACK_PATTERN
 *      in every word, writing from the highest address down (double words holding
 *      AZOS_PORT_HOST_STACK_PAIR, then the single word left when the number of words is odd),
 *      and record the top and size of the painted area.
 * @llr LLR-PORT-HOST-710 The stack paint service shall also mark a release start for the
 *      execution clock (LLR-PORT-HOST-708): the kernel paints the stack just before it reads the
 *      start time of a release (LLR-AZOS-STK-001).
 * @trace HLR-AZOS-052, HLR-AZOS-071
 */
static void host_stack_paint(void *ctx, azos_u32 bytes)
{
    azos_port_host_t *h = (azos_port_host_t *)ctx;
    volatile azos_u32 marker = 0u;
    azos_u32 window = ((bytes == 0u) || (bytes > AZOS_PORT_HOST_STACK_WINDOW))
                          ? AZOS_PORT_HOST_STACK_WINDOW
                          : (bytes & ~(AZOS_PORT_HOST_STACK_WORD - 1u));
    azos_uptr top = ((azos_uptr)&marker - AZOS_PORT_HOST_STACK_MARGIN) &
                    ~(azos_uptr)(AZOS_PORT_HOST_STACK_PAIR_BYTES - 1u);
    azos_uptr low = top - window;
    azos_uptr a = top;
    while ((a - low) >= AZOS_PORT_HOST_STACK_GROUP_BYTES) {
        volatile azos_u64 *p = (volatile azos_u64 *)a; /* the four double words below a, highest first */
        p--;
        *p = AZOS_PORT_HOST_STACK_PAIR;
        p--;
        *p = AZOS_PORT_HOST_STACK_PAIR;
        p--;
        *p = AZOS_PORT_HOST_STACK_PAIR;
        p--;
        *p = AZOS_PORT_HOST_STACK_PAIR;
        a -= AZOS_PORT_HOST_STACK_GROUP_BYTES;
    }
    while ((a - low) >= AZOS_PORT_HOST_STACK_PAIR_BYTES) {
        a -= AZOS_PORT_HOST_STACK_PAIR_BYTES;
        *(volatile azos_u64 *)a = AZOS_PORT_HOST_STACK_PAIR;
    }
    if (a > low) { /* an odd number of words: the lowest one */
        a -= AZOS_PORT_HOST_STACK_WORD;
        *(volatile azos_u32 *)a = AZOS_PORT_HOST_STACK_PATTERN;
    }
    h->stack_top = top;
    h->stack_window = window;
    h->exec_start = AZOS_TRUE;
    marker = 1u;
}

/**
 * @brief Stack service of the port: bytes of stack used since the paint.
 *
 * The scan goes up from the bottom of the painted area, as a word-by-word scan would, but over
 * the double words the paint wrote: a lowest word without a partner first, then the double words
 * that still hold the pattern in both words (four of them in each step while four are left),
 * then, in the first double word that does not, the low word. It stops at the word a
 * word-by-word scan stops at.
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
        const azos_uptr top = h->stack_top; /* on a double-word boundary */
        azos_uptr a = top - h->stack_window;
        azos_bool same = AZOS_TRUE;
        if ((a % AZOS_PORT_HOST_STACK_PAIR_BYTES) != 0u) { /* an odd number of words: the lowest one */
            same = (*(const volatile azos_u32 *)a == AZOS_PORT_HOST_STACK_PATTERN);
            a += same ? AZOS_PORT_HOST_STACK_WORD : 0u;
        }
        if (same) {
            while (same && ((top - a) >= AZOS_PORT_HOST_STACK_GROUP_BYTES)) {
                const volatile azos_u64 *p = (const volatile azos_u64 *)a; /* the four double words from a */
                azos_u64 diff = *p ^ AZOS_PORT_HOST_STACK_PAIR;
                p++;
                diff |= *p ^ AZOS_PORT_HOST_STACK_PAIR;
                p++;
                diff |= *p ^ AZOS_PORT_HOST_STACK_PAIR;
                p++;
                diff |= *p ^ AZOS_PORT_HOST_STACK_PAIR;
                same = (diff == 0u);
                a += same ? AZOS_PORT_HOST_STACK_GROUP_BYTES : 0u;
            }
            same = AZOS_TRUE;
            while (same && ((top - a) >= AZOS_PORT_HOST_STACK_PAIR_BYTES)) {
                same = (*(const volatile azos_u64 *)a == AZOS_PORT_HOST_STACK_PAIR);
                a += same ? AZOS_PORT_HOST_STACK_PAIR_BYTES : 0u;
            }
            /* below the top, a is the lowest double word that changed: its word at a or the one above */
            if ((a < top) && (*(const volatile azos_u32 *)a == AZOS_PORT_HOST_STACK_PATTERN)) {
                a += AZOS_PORT_HOST_STACK_WORD;
            }
        }
        used = (azos_u32)(top - a) + AZOS_PORT_HOST_STACK_MARGIN;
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
    /* A section name is IMAGE_SIZEOF_SHORT_NAME bytes, padded with zeros (PE/COFF format). */
    static const azos_char k_text[IMAGE_SIZEOF_SHORT_NAME] = { '.', 't', 'e', 'x',
                                                               't', '\0', '\0', '\0' };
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
            for (k = 0u; k < IMAGE_SIZEOF_SHORT_NAME; k++) {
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
 * @llr LLR-PORT-HOST-707 azos_port_host_init shall also fill in the tick age service of
 *      LLR-PORT-HOST-704 with a frame deadline of AZOS_PORT_HOST_DEADLINE_US and, on Windows,
 *      measure the rate of the time-stamp counter (LLR-PORT-HOST-702) so that the first
 *      release is not charged for it.
 * @trace HLR-AZOS-020, HLR-AZOS-052, HLR-AZOS-071, HLR-AZOS-072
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
    port->tick_age_us = host_tick_age;
    port->deadline_us = AZOS_PORT_HOST_DEADLINE_US;
#if defined(_WIN32)
    (void)host_cycles_per_ms();
#endif
}
