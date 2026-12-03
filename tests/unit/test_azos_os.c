/**
 * @file test_azos_os.c
 * @brief Requirements-based tests of the AZOS operating-system services of kernel 1.1: project
 *        types, module schedules, memory regions, stacks, partition time, identification, the
 *        fault log, the continuous built-in tests (CBIT) and the host port services.
 *
 * Every CBIT test is shown to detect an injected fault: a stuck RAM bit, a changed code byte, a
 * changed configuration table, a forced processor check failure, a stalled reference clock, a
 * late watchdog, a stack over budget or a damaged guard word, and a trap.
 */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "azos/azos.h"
#include "azos_port_host.h"
#include "azos_port_host_params.h"
#include "ut.h"

#define AZOS_FILE_ID AZOS_FILE_TEST_AZOS_OS

/** Every minor frame of the major frame. */
#define O_ALL ((azos_u16)((1u << AZOS_MINORS_PER_MAJOR) - 1u))
/** Module identity used by the fixture. */
#define O_MODULE 5u
/** Stack budget of process a. */
#define O_STACK_A 1000u
/** Bytes of the test code image. */
#define O_IMAGE_BYTES 300u
/** NVM bytes for a fault log of eight records. */
#define O_NVM8 (AZOS_FAULT_NVM_HDR_BYTES + (8u * AZOS_FAULT_REC_BYTES))

/* ---- Test port: every optional service, with fault injection ------------------------------ */

static azos_u32 o_now;
static azos_u32 o_kicks;
static int o_resets;
static azos_error_t o_cause;
static azos_u64 o_ref;
static azos_bool o_ref_run;
static azos_u32 o_wdg_age;
static azos_u32 o_traps;
static azos_u8 o_image[O_IMAGE_BYTES];
static azos_bool o_image_ok;
static azos_u32 o_stack_used;
static azos_u32 o_painted;
static azos_uptr o_stuck_addr;
static azos_u32 o_stuck_bit;
static azos_u8 o_nvm[2048];
static azos_bool o_nvm_wfail;
static azos_bool o_nvm_rfail;
static int o_mpu_calls;
static azos_u8 o_mpu_part;
static azos_u8 o_mpu_first;
static int o_crit;

static azos_u32 o_clock(void *ctx) { return o_now; }
static void o_kick(void *ctx) { o_kicks++; }
static void o_reset(void *ctx, azos_error_t c) { o_resets++; o_cause = c; }
static azos_u32 o_crit_enter(void *ctx) { o_crit++; return 0x55u; }
static void o_crit_exit(void *ctx, azos_u32 key) { o_crit--; UT_EQ(key, 0x55u); }
static void o_mpu(void *ctx, azos_u8 p, const azos_region_cfg_t *r, azos_u8 n)
{
    if (o_mpu_calls == 0) {
        o_mpu_first = p;
    }
    o_mpu_calls++;
    o_mpu_part = p;
}
static void o_paint(void *ctx, azos_u32 bytes) { o_painted = bytes; }
static azos_u32 o_used(void *ctx) { return o_stack_used; }
static azos_bool o_img(void *ctx, const void **base, azos_u32 *len)
{
    *base = o_image_ok ? o_image : NULL;
    *len = o_image_ok ? O_IMAGE_BYTES : 0u;
    return o_image_ok;
}
static azos_u32 o_ram_read(void *ctx, const void *addr)
{
    azos_u32 v;
    memcpy(&v, addr, sizeof(v));
    if ((azos_uptr)addr == o_stuck_addr) {
        v |= o_stuck_bit;
    }
    return v;
}
static void o_ram_write(void *ctx, void *addr, azos_u32 value)
{
    if ((azos_uptr)addr == o_stuck_addr) {
        value |= o_stuck_bit;
    }
    memcpy(addr, &value, sizeof(value));
}
static azos_u32 o_nvm_size(void);
static azos_bool o_nvm_read(void *ctx, azos_u32 off, void *data, azos_u32 len)
{
    azos_bool ok = !o_nvm_rfail && (off + len <= o_nvm_size());
    if (ok) {
        memcpy(data, &o_nvm[off], len);
    }
    return ok;
}
static azos_bool o_nvm_write(void *ctx, azos_u32 off, const void *data, azos_u32 len)
{
    azos_bool ok = !o_nvm_wfail && (off + len <= o_nvm_size());
    if (ok) {
        memcpy(&o_nvm[off], data, len);
    }
    return ok;
}
static azos_u64 o_refclk(void *ctx) { return o_ref; }
static azos_u32 o_wdg(void *ctx) { return o_wdg_age; }
static azos_u32 o_trapc(void *ctx) { return o_traps; }

static azos_port_t o_port;
static azos_u32 o_nvm_size(void) { return o_port.nvm_bytes; }

/* ---- Test application -------------------------------------------------------------------- */

static azos_t o_os;
static azos_u32 o_cost[4];
static void (*o_hook[4])(void);
static int o_cold[2];
static int o_warm[2];
static int o_slack_calls;
static azos_u32 o_slack_cost;
static azos_u32 o_ram0[16];
static azos_u32 o_ram1[16];
static azos_u32 o_ram2[16];

static void o_proc(azos_u8 i)
{
    if (o_hook[i] != NULL) {
        o_hook[i]();
    }
    o_now += o_cost[i];
}
static void proc_a(void *arg) { o_proc(0); }
static void proc_b(void *arg) { o_proc(1); }
static void proc_c(void *arg) { o_proc(2); }
static void proc_d(void *arg) { o_proc(3); }
static void o_init(void *arg, azos_start_t s)
{
    int idx = (int)(intptr_t)arg;
    if (s == AZOS_START_COLD) { o_cold[idx]++; } else { o_warm[idx]++; }
}
static azos_bool o_slack(void *arg)
{
    o_slack_calls++;
    o_now += o_slack_cost;
    return AZOS_FALSE;
}

static const azos_hm_rule_t o_module_hm[AZOS_ERR_COUNT] = {
    { AZOS_ACT_LOG, 0 }, { AZOS_ACT_LOG, 0 }, { AZOS_ACT_LOG, 0 }, { AZOS_ACT_LOG, 0 },
    { AZOS_ACT_LOG, 0 }, { AZOS_ACT_LOG, 0 }, { AZOS_ACT_LOG, 0 }, { AZOS_ACT_RESET_MODULE, 0 },
    { AZOS_ACT_RESET_MODULE, 0 }, { AZOS_ACT_LOG, 0 }, { AZOS_ACT_LOG, 0 },
    { AZOS_ACT_RESET_MODULE, 0 },
};

static const azos_fault_def_t o_app_faults[] = {
    { 0x2001u, AZOS_SEV_CAUTION, "APP_ONE", "Test fault. Detail: any." },
    { 0x1001u, AZOS_SEV_INFO, "HAL_ONE", "Test HAL fault. Detail: any." },
};

static azos_partition_cfg_t o_parts[2];
static azos_process_cfg_t o_procs[4];
static azos_port_cfg_t o_ports[2];
static azos_slack_cfg_t o_slacks[1];
static azos_region_cfg_t o_regions[3];
static azos_schedule_cfg_t o_scheds[2];
static azos_u16 o_gnd_windows[2];
static azos_config_t o_cfg;

/* Reset the fixture: P0 owns ticks 0-4 and region r0; P1 owns ticks 5-9 and regions r1 (which
   P0 may read) and r2. a: P0, every minor frame, tick 0, critical, stack budget. b: P0, minor 0,
   tick 1. c: P1, every minor frame, tick 5. d: P1, minor 2, tick 6. One slack process in P1. */
static void fixture(void)
{
    unsigned i;
    o_now = 0; o_kicks = 0; o_resets = 0; o_cause = AZOS_ERR_COUNT;
    o_ref = 0; o_ref_run = AZOS_TRUE; o_wdg_age = 0; o_traps = 0;
    for (i = 0; i < O_IMAGE_BYTES; i++) {
        o_image[i] = (azos_u8)(i * 7u + 3u);
    }
    o_image_ok = AZOS_TRUE;
    o_stack_used = 0; o_painted = 0xFFFFFFFFu; o_stuck_addr = 0; o_stuck_bit = 0;
    memset(o_nvm, 0, sizeof(o_nvm));
    o_nvm_wfail = AZOS_FALSE; o_nvm_rfail = AZOS_FALSE;
    o_mpu_calls = 0; o_mpu_part = 0x77u; o_mpu_first = 0x77u; o_crit = 0;
    memset(o_cost, 0, sizeof(o_cost));
    memset(o_hook, 0, sizeof(o_hook));
    memset(o_cold, 0, sizeof(o_cold));
    memset(o_warm, 0, sizeof(o_warm));
    o_slack_calls = 0; o_slack_cost = 0;
    for (i = 0; i < 16u; i++) {
        o_ram0[i] = 0x1000u + i; o_ram1[i] = 0x2000u + i; o_ram2[i] = 0x3000u + i;
    }

    memset(&o_port, 0, sizeof(o_port));
    o_port.exec_clock_us = o_clock;
    o_port.wdg_kick = o_kick;
    o_port.module_reset = o_reset;
    o_port.crit_enter = o_crit_enter;
    o_port.crit_exit = o_crit_exit;
    o_port.mpu_switch = o_mpu;
    o_port.stack_paint = o_paint;
    o_port.stack_used = o_used;
    o_port.image = o_img;
    o_port.ref_clock_us = o_refclk;
    o_port.wdg_age_us = o_wdg;
    o_port.trap_count = o_trapc;
    o_port.nvm_read = o_nvm_read;
    o_port.nvm_write = o_nvm_write;
    o_port.nvm_bytes = 0u;

    o_parts[0] = (azos_partition_cfg_t){ "P0", 'A', 0x001Fu, o_init, (void *)(intptr_t)0, NULL };
    o_parts[1] = (azos_partition_cfg_t){ "P1", 'B', 0x03E0u, o_init, (void *)(intptr_t)1, NULL };
    o_procs[0] = (azos_process_cfg_t){ "a", 0, proc_a, NULL, O_ALL, 0, 1, 0, 300, true, O_STACK_A };
    o_procs[1] = (azos_process_cfg_t){ "b", 0, proc_b, NULL, 0x0001u, 1, 1, 0, 300, false, 0 };
    o_procs[2] = (azos_process_cfg_t){ "c", 1, proc_c, NULL, O_ALL, 5, 1, 0, 300, false, 0 };
    o_procs[3] = (azos_process_cfg_t){ "d", 1, proc_d, NULL, 0x0004u, 6, 1, 0, 300, false, 0 };
    o_ports[0] = (azos_port_cfg_t){ "s01", AZOS_PORT_SAMPLING, 0, 1, 8, 0, 5000 };
    o_ports[1] = (azos_port_cfg_t){ "q10", AZOS_PORT_QUEUING, 1, 0, 4, 2, 0 };
    o_slacks[0] = (azos_slack_cfg_t){ "s", 1, o_slack, NULL };
    o_regions[0] = (azos_region_cfg_t){ "r0", o_ram0, (azos_u32)sizeof(o_ram0), 0, 0x0000u };
    o_regions[1] = (azos_region_cfg_t){ "r1", o_ram1, (azos_u32)sizeof(o_ram1), 1, 0x0001u };
    o_regions[2] = (azos_region_cfg_t){ "r2", o_ram2, (azos_u32)sizeof(o_ram2), 1, 0x0000u };
    o_gnd_windows[0] = 0x000Fu;
    o_gnd_windows[1] = 0x03F0u;
    o_scheds[0] = (azos_schedule_cfg_t){ "FLY", 0x000Fu, 0x0001u, NULL, 0x0000u };
    o_scheds[1] = (azos_schedule_cfg_t){ "GND", AZOS_PROC_BIT(0) | AZOS_PROC_BIT(2), 0x0000u,
                                         o_gnd_windows, 0x0002u };

    memset(&o_cfg, 0, sizeof(o_cfg));
    o_cfg.partitions = o_parts; o_cfg.n_partitions = 2;
    o_cfg.processes = o_procs; o_cfg.n_processes = 4;
    o_cfg.ports = o_ports; o_cfg.n_ports = 2;
    o_cfg.slack = o_slacks; o_cfg.n_slack = 1;
    o_cfg.module_hm = o_module_hm;
    o_cfg.format = AZOS_CONFIG_FORMAT;
    o_cfg.ident = "TEST-CFG 1";
    o_cfg.regions = o_regions; o_cfg.n_regions = 3;
    o_cfg.cbit = 0u;
    o_cfg.module_id = O_MODULE;
    o_cfg.faults = o_app_faults; o_cfg.n_faults = 2;
    o_cfg.fault_authority = 0x0001u;
}

static void start(void)
{
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_OK);
    UT_EQ(azos_start(&o_os), AZOS_OK);
}

static void run(unsigned n)
{
    unsigned i;
    for (i = 0; i < n; i++) {
        if (o_ref_run) {
            o_ref += AZOS_TICK_US;
        }
        azos_tick(&o_os);
    }
}

/* Age of the newest RAM record with the code, or -1. */
static int find(azos_u16 code, azos_fault_record_t *out)
{
    int age = -1;
    azos_u32 n = azos_fault_count(&o_os);
    azos_u32 k;
    if (n > AZOS_FAULT_LOG_DEPTH) {
        n = AZOS_FAULT_LOG_DEPTH;
    }
    for (k = 0; (k < n) && (age < 0); k++) {
        azos_fault_record_t r;
        (void)azos_fault_read(&o_os, k, &r);
        if (r.code == code) {
            age = (int)k;
            if (out != NULL) {
                *out = r;
            }
        }
    }
    return age;
}

/* Source of a fault raised outside any partition. */
#define O_SRC_MODULE ((azos_u16)((O_MODULE << 12) | 0x0FFFu))

/* ---- Project types ---------------------------------------------------------------------- */

/* @verifies LLR-AZOS-TYP-013 HLR-AZOS-054 */
static void types_have_their_sizes(void)
{
    UT_EQ(sizeof(azos_u8), 1); UT_EQ(sizeof(azos_s8), 1);
    UT_EQ(sizeof(azos_u16), 2); UT_EQ(sizeof(azos_s16), 2);
    UT_EQ(sizeof(azos_u32), 4); UT_EQ(sizeof(azos_s32), 4);
    UT_EQ(sizeof(azos_u64), 8); UT_EQ(sizeof(azos_s64), 8);
    UT_EQ(sizeof(azos_f32), 4); UT_EQ(sizeof(azos_f64), 8);
    UT_EQ(sizeof(void *), AZOS_PTR_BYTES); UT_EQ(sizeof(azos_uptr), AZOS_PTR_BYTES);
    UT_ASSERT((azos_s8)-1 < 0); UT_ASSERT((azos_s32)-1 < 0); UT_ASSERT((azos_s64)-1 < 0);
    UT_ASSERT((azos_u8)-1 > 0); UT_ASSERT((azos_u32)-1 > 0); UT_ASSERT((azos_u64)-1 > 0);
    UT_EQ(AZOS_U8_MAX, 255); UT_EQ(AZOS_U16_MAX, 65535); UT_EQ(AZOS_U32_MAX, 4294967295LL);
    UT_EQ(AZOS_S8_MIN, -128); UT_EQ(AZOS_S16_MAX, 32767); UT_EQ(AZOS_S32_MIN, -2147483647LL - 1);
    UT_ASSERT(AZOS_U64_MAX == 0xFFFFFFFFFFFFFFFFu);
    UT_EQ(AZOS_TRUE, 1); UT_EQ(AZOS_FALSE, 0);
    UT_ASSERT((AZOS_ENDIAN == AZOS_LITTLE_ENDIAN) || (AZOS_ENDIAN == AZOS_BIG_ENDIAN));
    UT_EQ(azos_u32_to_s32(0u), 0);
    UT_EQ(azos_u32_to_s32(0x7FFFFFFFu), 2147483647LL);
    UT_EQ(azos_u32_to_s32(0x80000000u), -2147483647LL - 1);
    UT_EQ(azos_u32_to_s32(0xFFFFFFFEu), -2);
}

/* @verifies LLR-AZOS-TYP-001 LLR-AZOS-TYP-002 LLR-AZOS-TYP-003 LLR-AZOS-TYP-004 LLR-AZOS-TYP-005 LLR-AZOS-TYP-006 LLR-AZOS-TYP-007 LLR-AZOS-TYP-008 LLR-AZOS-TYP-009 LLR-AZOS-TYP-010 LLR-AZOS-TYP-011 LLR-AZOS-TYP-012 HLR-AZOS-053 */
static void byte_order_helpers(void)
{
    static const azos_u8 seq[9] = { 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08 };
    azos_u8 b[9];
    /* Loads at an odd address. */
    UT_EQ(azos_load_le16(&seq[1]), 0x0201);
    UT_EQ(azos_load_be16(&seq[1]), 0x0102);
    UT_EQ(azos_load_le32(&seq[1]), 0x04030201);
    UT_EQ(azos_load_be32(&seq[1]), 0x01020304);
    UT_ASSERT(azos_load_le64(&seq[1]) == 0x0807060504030201u);
    UT_ASSERT(azos_load_be64(&seq[1]) == 0x0102030405060708u);
    /* Stores at an odd address, then read back. */
    memset(b, 0xEE, sizeof(b));
    azos_store_le16(&b[1], 0xA1B2u);
    UT_EQ(b[1], 0xB2); UT_EQ(b[2], 0xA1); UT_EQ(b[3], 0xEE);
    azos_store_be16(&b[1], 0xA1B2u);
    UT_EQ(b[1], 0xA1); UT_EQ(b[2], 0xB2);
    azos_store_le32(&b[1], 0x01020304u);
    UT_EQ(b[1], 0x04); UT_EQ(b[4], 0x01); UT_EQ(b[5], 0xEE);
    azos_store_be32(&b[1], 0x01020304u);
    UT_EQ(b[1], 0x01); UT_EQ(b[4], 0x04);
    UT_EQ(azos_load_be32(&b[1]), 0x01020304);
    azos_store_le64(&b[1], 0x1122334455667788u);
    UT_EQ(b[1], 0x88); UT_EQ(b[8], 0x11); UT_EQ(b[0], 0xEE);
    UT_ASSERT(azos_load_le64(&b[1]) == 0x1122334455667788u);
    azos_store_be64(&b[1], 0x1122334455667788u);
    UT_EQ(b[1], 0x11); UT_EQ(b[8], 0x88);
    UT_ASSERT(azos_load_be64(&b[1]) == 0x1122334455667788u);
}

/* ---- Module schedules ------------------------------------------------------------------- */

/* @verifies LLR-AZOS-MSC-001 LLR-AZOS-MSC-002 LLR-AZOS-MSC-003 LLR-AZOS-MSC-004 LLR-AZOS-MSC-005 LLR-AZOS-MSC-006 LLR-AZOS-MSC-014 LLR-AZOS-CFG-412 LLR-AZOS-CFG-414 HLR-AZOS-030 */
static void schedule_config_checked(void)
{
    static azos_schedule_cfg_t many[AZOS_MAX_SCHEDULES + 1u];
    fixture();
    o_cfg.schedules = o_scheds; o_cfg.n_schedules = 2; o_cfg.schedule_authority = 0x0001u;
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_OK);
    UT_EQ(o_os.sched, 0); UT_EQ(o_os.sched_next, 0); UT_EQ(o_os.mpu_partition, AZOS_NO_PARTITION);
    o_scheds[1].processes |= AZOS_PROC_BIT(10);                 /* no process 10 */
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    fixture(); o_cfg.schedules = o_scheds; o_cfg.n_schedules = 2;
    o_gnd_windows[1] = 0x0018u;                                  /* overlaps P0's window */
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    o_gnd_windows[1] = 0x07E0u;                                  /* tick 10 does not exist */
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    o_gnd_windows[1] = 0x03C0u;                                  /* c (tick 5) outside P1 */
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    fixture(); o_cfg.schedules = o_scheds; o_cfg.n_schedules = 2;
    o_scheds[0].slack = 0x0002u;                                 /* no slack process 1 */
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    fixture(); o_cfg.schedules = o_scheds; o_cfg.n_schedules = 2;
    o_scheds[1].warm_start = 0x0004u;                            /* no partition 2 */
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    fixture(); o_cfg.schedules = o_scheds; o_cfg.n_schedules = 2;
    o_cfg.initial_schedule = 2;
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    o_cfg.initial_schedule = 0; o_cfg.schedule_authority = 0x0020u;
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    o_cfg.schedule_authority = 0; o_cfg.schedules = NULL;
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    o_cfg.schedules = many; o_cfg.n_schedules = (azos_u8)(AZOS_MAX_SCHEDULES + 1u);
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    /* No schedule: one implicit schedule, initial schedule 0 only, partition windows apply. */
    fixture(); o_cfg.initial_schedule = 1;
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    fixture(); o_procs[3].tick = 3;                              /* d in P0's window */
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
}

static azos_status_t o_sched_st;
static void hook_sched_p1(void) { o_sched_st = azos_schedule_set(&o_os, 0); }

/* @verifies LLR-AZOS-MSC-007 LLR-AZOS-MSC-008 LLR-AZOS-MSC-009 LLR-AZOS-MSC-010 LLR-AZOS-MSC-011 LLR-AZOS-MSC-012 LLR-AZOS-MSC-013 HLR-AZOS-031 HLR-AZOS-032 */
static void schedule_change_at_major_frame(void)
{
    azos_schedule_status_t ss;
    azos_process_stats_t sb;
    azos_t blank;
    fixture();
    o_cfg.schedules = o_scheds; o_cfg.n_schedules = 2; o_cfg.schedule_authority = 0x0001u;
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_OK);
    UT_EQ(azos_schedule_set(&o_os, 1), AZOS_OK);                 /* before start: at once */
    UT_EQ(azos_schedule_status(&o_os, &ss), AZOS_OK);
    UT_EQ(ss.current, 1); UT_EQ(ss.next, 1); UT_EQ(ss.count, 2); UT_EQ(ss.switches, 0);
    UT_EQ(azos_schedule_set(&o_os, 0), AZOS_OK);
    UT_EQ(azos_start(&o_os), AZOS_OK);
    UT_EQ(azos_schedule_set(&o_os, 2), AZOS_E_PARAM);
    UT_EQ(azos_schedule_set(NULL, 0), AZOS_E_PARAM);
    o_hook[2] = hook_sched_p1;                                   /* P1 has no authority */
    run(1u + AZOS_TICKS_PER_MINOR);
    UT_EQ(o_sched_st, AZOS_E_ACCESS);
    o_hook[2] = NULL;
    UT_EQ(azos_schedule_set(&o_os, 1), AZOS_OK);
    UT_EQ(azos_schedule_set(&o_os, 0), AZOS_OK);                 /* cancels */
    UT_EQ(azos_schedule_status(&o_os, &ss), AZOS_OK);
    UT_EQ(ss.next, 0);
    UT_EQ(azos_schedule_set(&o_os, 1), AZOS_OK);
    UT_EQ(azos_schedule_status(&o_os, &ss), AZOS_OK);
    UT_EQ(ss.current, 0); UT_EQ(ss.next, 1);
    run(AZOS_TICKS_PER_MINOR * AZOS_MINORS_PER_MAJOR - 1u - AZOS_TICKS_PER_MINOR);
    UT_EQ(azos_major_count(&o_os), 1);                           /* boundary reached */
    UT_EQ(azos_schedule_status(&o_os, &ss), AZOS_OK);
    UT_EQ(ss.current, 1); UT_EQ(ss.next, 1); UT_EQ(ss.switches, 1); UT_EQ(ss.last_switch_major, 1);
    UT_EQ(o_warm[1], 1); UT_EQ(o_warm[0], 0);                    /* GND warm-starts P1 */
    UT_EQ(azos_process_stats(&o_os, 1, &sb), AZOS_OK);
    {
        azos_u32 before = sb.releases;
        int slack_before = o_slack_calls;
        run(2u * AZOS_TICKS_PER_MINOR * AZOS_MINORS_PER_MAJOR);
        UT_EQ(azos_process_stats(&o_os, 1, &sb), AZOS_OK);
        UT_EQ(sb.releases, before);                              /* b is not in GND */
        UT_EQ(o_slack_calls, slack_before);                      /* nor the slack process */
    }
    UT_EQ(azos_log_count(&o_os), 0);                             /* no sequence error */
    UT_EQ(azos_schedule_name(&o_os, 0)[0], 'F');
    UT_EQ(strcmp(azos_schedule_name(&o_os, 1), "GND"), 0);
    UT_EQ(azos_schedule_name(&o_os, 2)[0], '\0');
    UT_EQ(azos_schedule_name(NULL, 0)[0], '\0');
    UT_EQ(azos_schedule_status(NULL, &ss), AZOS_E_PARAM);
    UT_EQ(azos_schedule_status(&o_os, NULL), AZOS_E_PARAM);
    memset(&blank, 0, sizeof(blank));
    UT_EQ(azos_schedule_status(&blank, &ss), AZOS_E_PARAM);
    UT_EQ(azos_schedule_set(&blank, 0), AZOS_E_PARAM);
    /* Halted: no change accepted. */
    o_os.state = AZOS_STATE_HALTED;
    UT_EQ(azos_schedule_set(&o_os, 0), AZOS_E_STATE);
    /* No schedule configured: one implicit schedule named "default". */
    fixture();
    start();
    UT_EQ(azos_schedule_status(&o_os, &ss), AZOS_OK);
    UT_EQ(ss.count, 1); UT_EQ(ss.current, 0);
    UT_EQ(strcmp(azos_schedule_name(&o_os, 0), "default"), 0);
    UT_EQ(azos_schedule_set(&o_os, 1), AZOS_E_PARAM);
}

/* ---- Memory regions and MPU ----------------------------------------------------------------- */

/* @verifies LLR-AZOS-MEM-002 LLR-AZOS-MEM-003 HLR-AZOS-035 */
static void region_config_checked(void)
{
    static azos_region_cfg_t big[AZOS_MAX_REGIONS + 1u];
    fixture(); UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_OK);
    fixture(); o_regions[1].base = NULL; UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    fixture(); o_regions[1].size = 0; UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    fixture(); o_regions[1].base = (void *)(UINTPTR_MAX - 3u);
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    fixture(); o_regions[1].owner = 2; UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    fixture(); o_regions[1].readers = 0x0004u;
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    fixture(); o_regions[1].base = &o_ram0[8];
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    fixture(); o_regions[2].base = &o_os; UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    fixture(); o_regions[2].base = &o_port; o_regions[2].size = 4;
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    fixture(); o_cfg.regions = NULL; UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    fixture(); o_cfg.regions = big; o_cfg.n_regions = (azos_u8)(AZOS_MAX_REGIONS + 1u);
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
}

/* @verifies LLR-AZOS-MEM-001 LLR-AZOS-MEM-004 LLR-AZOS-MEM-005 LLR-AZOS-MEM-006 HLR-AZOS-035 HLR-AZOS-037 */
static void region_access_rules(void)
{
    azos_u32 local = 0;
    azos_u8 r = 0x55u;
    fixture();
    UT_EQ(azos_mem_allowed(o_regions, 3, 0, NULL, 4, false, &r), false); UT_EQ(r, 0xFF);
    UT_EQ(azos_mem_allowed(o_regions, 3, 0, &local, 0, false, NULL), false);
    UT_EQ(azos_mem_allowed(o_regions, 3, 0, (void *)(UINTPTR_MAX - 1u), 4, false, NULL), false);
    UT_EQ(azos_mem_allowed(o_regions, 3, AZOS_NO_PARTITION, o_ram2, 4, true, NULL), true);
    UT_EQ(azos_mem_allowed(o_regions, 3, 1, &local, 4, true, NULL), true);  /* not covered */
    UT_EQ(azos_mem_allowed(o_regions, 3, 0, o_ram0, 64, true, NULL), true);  /* owner */
    UT_EQ(azos_mem_allowed(o_regions, 3, 1, &o_ram0[15], 4, false, &r), false); UT_EQ(r, 0);
    UT_EQ(azos_mem_allowed(o_regions, 3, 0, &o_ram1[3], 8, false, NULL), true);  /* reader */
    UT_EQ(azos_mem_allowed(o_regions, 3, 0, &o_ram1[3], 8, true, &r), false); UT_EQ(r, 1);
    UT_EQ(azos_mem_allowed(o_regions, 3, 0, o_ram2, 1, false, &r), false); UT_EQ(r, 2);
    UT_EQ(azos_mem_allowed(o_regions, 3, 1, o_ram2, 64, true, NULL), true);
    UT_EQ(azos_mem_allowed(NULL, 0, 1, o_ram0, 4, true, NULL), true);
}

static azos_u8 o_mpu_in_a;
static azos_u8 o_mpu_in_c;
static azos_status_t o_mem_st[4];
static void hook_mpu_a(void) { o_mpu_in_a = o_mpu_part; }
static void hook_mpu_c(void)
{
    o_mpu_in_c = o_mpu_part;
    o_mem_st[0] = azos_mem_check(&o_os, o_ram0, 4, true);
    o_mem_st[1] = azos_mem_check(&o_os, &o_ram2[2], 8, true);
    o_mem_st[2] = azos_mem_check(&o_os, NULL, 4, false);
    azos_mem_fault(&o_os, &o_ram0[2], false);
}

/* @verifies LLR-AZOS-MEM-007 LLR-AZOS-MEM-008 LLR-AZOS-MEM-009 LLR-AZOS-MEM-010 LLR-AZOS-MEM-011 HLR-AZOS-036 HLR-AZOS-038 */
static void mpu_follows_partition_and_faults_are_reported(void)
{
    azos_fault_record_t r;
    azos_log_entry_t e;
    fixture();
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_OK);
    UT_EQ(o_mpu_calls, 0);
    UT_EQ(azos_start(&o_os), AZOS_OK);
    UT_EQ(o_mpu_first, AZOS_NO_PARTITION);                       /* before the partitions */
    UT_EQ(o_cold[0], 1); UT_EQ(o_cold[1], 1);
    UT_EQ(o_mpu_calls, 3);                                       /* then each init hook */
    o_hook[0] = hook_mpu_a;
    o_hook[2] = hook_mpu_c;
    run(AZOS_TICKS_PER_MINOR);
    UT_EQ(o_mpu_in_a, 0); UT_EQ(o_mpu_in_c, 1);
    UT_EQ((azos_u32)o_mpu_calls, o_os.mpu_switches + 1u);
    UT_ASSERT(o_os.mpu_switches >= 3u);
    UT_EQ(o_mem_st[0], AZOS_E_ACCESS);
    UT_EQ(o_mem_st[1], AZOS_OK);
    UT_EQ(o_mem_st[2], AZOS_E_PARAM);
    UT_ASSERT(find(AZOS_FLT_MEM_BUFFER, &r) >= 0);
    UT_EQ(r.source, (O_MODULE << 12) | (1u << 8) | 2u);
    UT_EQ(r.detail, 0x100);                                      /* region 0, write */
    UT_EQ(r.file, AZOS_FILE_KERNEL_MEMORY);
    UT_ASSERT(find(AZOS_FLT_MEM_FAULT, &r) >= 0);
    UT_EQ(r.detail, 0);                                          /* region 0, read */
    UT_EQ(azos_log_read(&o_os, 0, &e), AZOS_OK);
    UT_EQ(e.error, AZOS_ERR_MEMORY);
    /* Supervisor checks pass; a halted or uninitialised instance reports nothing. */
    UT_EQ(azos_mem_check(&o_os, o_ram0, 4, true), AZOS_OK);
    UT_EQ(azos_mem_check(NULL, o_ram0, 4, true), AZOS_E_PARAM);
    UT_EQ(azos_mem_check(&o_os, o_ram0, 0, true), AZOS_E_PARAM);
    azos_mem_fault(NULL, o_ram0, true);
}

static azos_status_t o_prt_st[6];
static void hook_ports_a(void)
{
    azos_u16 len = 0;
    o_prt_st[0] = azos_sampling_write(&o_os, 0, o_ram2, 4);            /* P0 may not read r2 */
    o_prt_st[1] = azos_sampling_write(&o_os, 0, o_ram1, 4);            /* P0 reads r1 */
    o_prt_st[2] = azos_queuing_receive(&o_os, 1, o_ram1, 4, &len);     /* P0 may not write r1 */
}
static void hook_ports_c(void)
{
    azos_u16 len = 0;
    azos_u32 age = 0;
    o_prt_st[3] = azos_sampling_read(&o_os, 0, o_ram0, 8, &len, &age); /* P1 may not write r0 */
    o_prt_st[4] = azos_queuing_send(&o_os, 1, o_ram0, 4);              /* P1 may not read r0 */
    o_prt_st[5] = azos_sampling_read(&o_os, 0, o_ram2, 8, (azos_u16 *)&o_ram0[0], &age);
}

/* @verifies LLR-AZOS-PRT-419 LLR-AZOS-PRT-420 LLR-AZOS-PRT-421 LLR-AZOS-PRT-422 LLR-AZOS-PRT-423 HLR-AZOS-037 */
static void port_services_check_buffers(void)
{
    fixture();
    start();
    o_hook[0] = hook_ports_a;
    o_hook[2] = hook_ports_c;
    run(AZOS_TICKS_PER_MINOR);
    UT_EQ(o_prt_st[0], AZOS_E_ACCESS);
    UT_EQ(o_prt_st[1], AZOS_OK);
    UT_EQ(o_prt_st[2], AZOS_E_ACCESS);
    UT_EQ(o_prt_st[3], AZOS_E_ACCESS);
    UT_EQ(o_prt_st[4], AZOS_E_ACCESS);
    UT_EQ(o_prt_st[5], AZOS_E_ACCESS);                           /* length output in r0 */
    UT_EQ(o_ram0[0], 0x1000u);                                   /* nothing written */
}

/* ---- Stacks, processor time, identification --------------------------------------------- */

static azos_u32 o_painted_in_a;
static void hook_stack_a(void) { o_painted_in_a = o_painted; }

/* @verifies LLR-AZOS-STK-001 LLR-AZOS-STK-002 LLR-AZOS-STK-003 LLR-AZOS-STA-004 HLR-AZOS-040 */
static void stack_use_measured_and_checked(void)
{
    azos_process_stats_t s;
    azos_fault_record_t r;
    fixture();
    start();
    o_hook[0] = hook_stack_a;
    o_stack_used = 600;
    run(1);
    UT_EQ(o_painted_in_a, O_STACK_A + AZOS_STACK_GUARD_BYTES);
    run(1);
    UT_EQ(o_painted, 0);                                         /* b has no budget */
    UT_EQ(azos_process_stats(&o_os, 0, &s), AZOS_OK);
    UT_EQ(s.stack_last, 600); UT_EQ(s.stack_max, 600);
    UT_EQ(azos_fault_count(&o_os), 0);
    o_stack_used = 2000;
    run(AZOS_TICKS_PER_MINOR);
    UT_ASSERT(find(AZOS_FLT_STACK, &r) >= 0);
    UT_EQ(r.detail, 2000); UT_EQ(r.source, (O_MODULE << 12) | 0u);
    UT_EQ(azos_log_count(&o_os), 1);                             /* module rule: log */
    o_stack_used = 100;
    run(AZOS_TICKS_PER_MINOR);
    UT_EQ(azos_process_stats(&o_os, 0, &s), AZOS_OK);
    UT_EQ(s.stack_last, 100); UT_EQ(s.stack_max, 2000);
    UT_EQ(azos_process_stats(&o_os, 4, &s), AZOS_E_PARAM);
    UT_EQ(azos_process_stats(NULL, 0, &s), AZOS_E_PARAM);
    UT_EQ(azos_process_stats(&o_os, 0, NULL), AZOS_E_PARAM);
}

/* @verifies LLR-AZOS-STA-406 LLR-AZOS-STA-407 LLR-AZOS-STA-001 HLR-AZOS-046 */
static void partition_time_measured(void)
{
    azos_process_stats_t s;
    fixture();
    start();
    o_cost[0] = 100; o_cost[2] = 50; o_slack_cost = 10;
    run(AZOS_TICKS_PER_MINOR * AZOS_MINORS_PER_MAJOR);
    /* P0: 4 x 100 us; P1: 4 x 50 us plus 40 slack steps of 10 us, of 25 ms. */
    UT_EQ(azos_partition_cpu_pct10(&o_os, 0, false), 16);
    UT_EQ(azos_partition_cpu_pct10(&o_os, 1, false), 24);
    o_cost[0] = 200;
    run(AZOS_TICKS_PER_MINOR * AZOS_MINORS_PER_MAJOR);
    UT_EQ(azos_partition_cpu_pct10(&o_os, 0, false), 32);
    o_cost[0] = 0;
    run(AZOS_TICKS_PER_MINOR * AZOS_MINORS_PER_MAJOR);
    UT_EQ(azos_partition_cpu_pct10(&o_os, 0, false), 0);
    UT_EQ(azos_partition_cpu_pct10(&o_os, 0, true), 32);
    UT_EQ(azos_partition_cpu_pct10(&o_os, 2, false), 0);
    UT_EQ(azos_partition_cpu_pct10(NULL, 0, true), 0);
    UT_EQ(azos_process_stats(&o_os, 0, &s), AZOS_OK);
    UT_EQ(s.releases, 12); UT_EQ(s.min_us, 0); UT_EQ(s.max_us, 200);
    UT_ASSERT(s.total_us == 1200u);
}

/* @verifies LLR-AZOS-INT-423 LLR-AZOS-CFG-413 LLR-AZOS-INT-415 HLR-AZOS-050 */
static void identification(void)
{
    azos_ident_t id;
    azos_t blank;
    fixture();
    start();
    UT_EQ(azos_ident(&o_os, &id), AZOS_OK);
    UT_EQ(strcmp(id.kernel_version, AZOS_VERSION), 0);
    UT_EQ(strcmp(id.config_ident, "TEST-CFG 1"), 0);
    UT_EQ(id.config_crc, o_os.config_crc);
    UT_ASSERT(id.config_crc != 0u);
    UT_EQ(id.image_crc, azos_crc32(0u, o_image, O_IMAGE_BYTES));
    UT_EQ(azos_ident(NULL, &id), AZOS_E_PARAM);
    UT_EQ(azos_ident(&o_os, NULL), AZOS_E_PARAM);
    memset(&blank, 0, sizeof(blank));
    UT_EQ(azos_ident(&blank, &id), AZOS_E_PARAM);
    fixture(); o_cfg.ident = NULL; o_image_ok = AZOS_FALSE;
    start();
    UT_EQ(azos_ident(&o_os, &id), AZOS_OK);
    UT_EQ(id.config_ident[0], '\0'); UT_EQ(id.image_crc, 0);
    fixture(); o_cfg.format = (azos_u16)(AZOS_CONFIG_FORMAT - 1u);
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
}

/* ---- Fault log --------------------------------------------------------------------------- */

static azos_u16 o_line;
static azos_u64 o_t;
static azos_bool o_logged;
static void hook_fault(void)
{
    o_t = azos_time_us(&o_os);
    o_line = (azos_u16)__LINE__; o_logged = AZOS_FAULT(&o_os, 0x2001u, -5);
}

/* @verifies LLR-AZOS-FLT-001 LLR-AZOS-FLT-004 LLR-AZOS-FLT-007 LLR-AZOS-FLT-008 LLR-AZOS-FLT-009 LLR-AZOS-FLT-010 LLR-AZOS-FLT-018 LLR-AZOS-FLT-019 LLR-AZOS-FLT-021 LLR-AZOS-FLT-022 LLR-AZOS-FLT-023 LLR-AZOS-FLT-040 LLR-AZOS-INT-424 HLR-AZOS-055 */
static void fault_record_says_where(void)
{
    azos_fault_record_t r;
    azos_site_t site = { AZOS_FILE_KERNEL_CORE, 12, NULL };
    azos_t blank;
    fixture();
    start();
    run(5);
    o_hook[2] = hook_fault;
    run(1);                                                      /* tick 5: c in P1 */
    o_hook[2] = NULL;
    UT_EQ(o_logged, true);
    UT_EQ(azos_fault_count(&o_os), 1);
    UT_EQ(azos_fault_read(&o_os, 0, &r), AZOS_OK);
    UT_ASSERT(r.time_us == o_t); UT_ASSERT(o_t == 5u * AZOS_TICK_US);
    UT_EQ(r.code, 0x2001); UT_EQ(r.severity, AZOS_SEV_CAUTION);
    UT_EQ(r.source, (O_MODULE << 12) | (1u << 8) | 2u);
    UT_EQ(r.file, AZOS_FILE_TEST_AZOS_OS);
    UT_EQ(strcmp(azos_file_name(r.file), "tests/unit/test_azos_os.c"), 0);
    UT_EQ(r.line, o_line);
    UT_EQ(strcmp(r.function, "hook_fault"), 0);
    UT_EQ(r.function_crc, azos_crc16(AZOS_CRC16_INIT, "hook_fault", 10));
    UT_EQ(r.detail, -5);
    /* CRC-16/CCITT-FALSE check value; the stored CRC detects a changed record. */
    UT_EQ(azos_crc16(AZOS_CRC16_INIT, "123456789", 9), 0x29B1);
    UT_EQ(azos_crc16(0x1234u, NULL, 4), 0x1234);
    o_os.flog.log[0].line++;
    UT_EQ(azos_fault_read(&o_os, 0, &r), AZOS_E_CRC);
    o_os.flog.log[0].line--;
    /* Each refused read is a fault of its own, recorded through the instance's own pointer. */
    UT_EQ(azos_fault_count(&o_os), 2);
    UT_EQ(azos_fault_read(&o_os, 0, &r), AZOS_OK);
    UT_EQ(r.code, AZOS_FLT_LOG_RECORD_CRC); UT_EQ(r.detail, 0); UT_EQ(r.source, O_SRC_MODULE);
    UT_EQ(strcmp(r.function, "azos_fault_read"), 0);
    UT_EQ(azos_fault_read(&o_os, 2, &r), AZOS_E_PARAM);
    UT_EQ(azos_fault_read(&o_os, 0, NULL), AZOS_E_PARAM);
    UT_EQ(azos_fault_read(&o_os, 1, &r), AZOS_OK);
    UT_EQ(r.code, AZOS_FLT_LOG_READ_AGE); UT_EQ(r.detail, 2);
    UT_EQ(azos_fault_read(&o_os, 0, &r), AZOS_OK);
    UT_EQ(r.code, AZOS_FLT_LOG_READ_PARAM);
    UT_EQ(azos_fault_read(NULL, 0, &r), AZOS_E_PARAM);
    /* A copy of the instance is not written through: its own pointer designates the original. */
    blank = o_os;
    UT_EQ(azos_fault_read(&blank, 99, &r), AZOS_E_PARAM);
    UT_EQ(azos_fault_count(&blank), 4); UT_EQ(azos_fault_count(&o_os), 4);
    /* A site without a function name; a supervisor fault; kernel catalogue severity. */
    UT_EQ(azos_fault_raise(&o_os, AZOS_FLT_BUDGET, 3, &site), true);
    UT_EQ(azos_fault_read(&o_os, 0, &r), AZOS_OK);
    UT_EQ(r.function_crc, AZOS_CRC16_INIT); UT_ASSERT(r.function == NULL);
    UT_EQ(r.source, O_SRC_MODULE); UT_EQ(r.severity, AZOS_SEV_CAUTION); UT_EQ(r.line, 12);
    UT_EQ(azos_fault_source(NULL, 1, 2), 0x0102);
    UT_EQ(azos_fault_source(&o_os, 20, 3), (O_MODULE << 12) | 0x0F03u);
    UT_EQ(azos_fault_raise(NULL, AZOS_FLT_BUDGET, 0, &site), false);
    UT_EQ(azos_fault_raise(&o_os, AZOS_FLT_BUDGET, 0, NULL), false);
    memset(&blank, 0, sizeof(blank));
    UT_EQ(azos_fault_raise(&blank, AZOS_FLT_BUDGET, 0, &site), false);
    UT_EQ(azos_fault_count(NULL), 0);
    UT_EQ(azos_file_name(0x7777u)[0], '?');
    UT_EQ(strcmp(azos_file_name(AZOS_FILE_KERNEL_CBIT), "kernel/src/azos_cbit.c"), 0);
}

/* @verifies LLR-AZOS-FLT-005 LLR-AZOS-FLT-006 HLR-AZOS-055 HLR-AZOS-058 */
static void fault_record_encoding(void)
{
    azos_fault_record_t r = { 0x0102030405060708u, 0x2001u, 2u, 0x5102u, 0x0080u, "x",
                              0xABCDu, 0x1234u, -2, 0x5566u };
    static const azos_u8 want[AZOS_FAULT_REC_BYTES] = {
        0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x01, 0x20, 0x02, 0x00, 0x02,
        0x51, 0x80, 0x00, 0xCD, 0xAB, 0x34, 0x12, 0xFE, 0xFF, 0xFF, 0xFF, 0x66, 0x55
    };
    azos_u8 buf[AZOS_FAULT_REC_BYTES];
    azos_fault_record_t back;
    fixture();
    azos_fault_encode(&r, buf);
    UT_EQ(memcmp(buf, want, sizeof(want)), 0);
    /* Decoding is checked through the NVM read-back. */
    o_port.nvm_bytes = O_NVM8;
    start();
    UT_EQ(azos_fault_raise(&o_os, 0x2001u, -2, AZOS_SITE), true);
    UT_EQ(azos_fault_flush(&o_os), AZOS_OK);
    UT_EQ(azos_fault_nvm_read(&o_os, 0, &back), AZOS_OK);
    UT_EQ(azos_fault_read(&o_os, 0, &r), AZOS_OK);
    UT_ASSERT(back.time_us == r.time_us);
    UT_EQ(back.code, r.code); UT_EQ(back.severity, r.severity); UT_EQ(back.source, r.source);
    UT_EQ(back.file, r.file); UT_EQ(back.function_crc, r.function_crc);
    UT_ASSERT(back.function == NULL);
    UT_EQ(back.line, r.line); UT_EQ(back.detail, -2); UT_EQ(back.crc, r.crc);
}

static azos_status_t o_clear_st;
static void hook_clear_p1(void) { o_clear_st = azos_fault_clear(&o_os, 0x2001u, O_SRC_MODULE); }

/* @verifies LLR-AZOS-FLT-013 LLR-AZOS-FLT-015 LLR-AZOS-FLT-016 LLR-AZOS-FLT-024 LLR-AZOS-FLT-025 LLR-AZOS-FLT-026 LLR-AZOS-FLT-027 LLR-AZOS-FLT-028 LLR-AZOS-FLT-029 HLR-AZOS-056 */
static void fault_logged_once_while_active(void)
{
    azos_fault_record_t r;
    azos_fault_status_t fs;
    azos_fault_active_t a;
    fixture();
    start();
    UT_EQ(AZOS_FAULT(&o_os, 0x2001u, 1), true);
    UT_EQ(AZOS_FAULT(&o_os, 0x2001u, 2), false);                 /* still active: counted */
    UT_EQ(AZOS_FAULT(&o_os, 0x1001u, 3), true);
    UT_EQ(azos_fault_count(&o_os), 2);
    UT_EQ(azos_fault_status(&o_os, &fs), AZOS_OK);
    UT_EQ(fs.records, 2); UT_EQ(fs.held, 2); UT_EQ(fs.repeats, 1); UT_EQ(fs.active, 2);
    UT_EQ(fs.worst_active, AZOS_SEV_CAUTION); UT_EQ(fs.nvm_depth, 0);
    UT_EQ(azos_fault_active_read(&o_os, 0, &a), AZOS_OK);
    UT_EQ(a.code, 0x2001); UT_EQ(a.source, O_SRC_MODULE); UT_EQ(a.active, true);
    UT_EQ(a.occurrences, 2); UT_EQ(a.severity, AZOS_SEV_CAUTION);
    UT_EQ(azos_fault_active_read(&o_os, 2, &a), AZOS_E_EMPTY);
    UT_EQ(azos_fault_active_read(&o_os, AZOS_FAULT_ACTIVE_MAX, &a), AZOS_E_PARAM);
    UT_EQ(find(AZOS_FLT_LOG_ACTIVE_PARAM, &r), 0); UT_EQ(r.detail, AZOS_FAULT_ACTIVE_MAX);
    UT_EQ(azos_fault_active_read(NULL, 0, &a), AZOS_E_PARAM);
    /* P1 has no fault authority. */
    o_hook[2] = hook_clear_p1;
    run(AZOS_TICKS_PER_MINOR);
    o_hook[2] = NULL;
    UT_EQ(o_clear_st, AZOS_E_ACCESS);
    UT_EQ(find(AZOS_FLT_LOG_CLEAR_ACCESS, &r), 0); UT_EQ(r.detail, 0x2001);
    UT_EQ(r.source, (O_MODULE << 12) | (1u << 8) | 2u); UT_EQ(r.severity, AZOS_SEV_WARNING);
    UT_EQ(azos_fault_clear(&o_os, 0x2001u, 0x1234u), AZOS_E_PARAM);   /* no such entry */
    UT_EQ(find(AZOS_FLT_LOG_CLEAR_UNKNOWN, &r), 0); UT_EQ(r.detail, 0x2001);
    UT_EQ(azos_fault_clear(NULL, 0x2001u, 0), AZOS_E_PARAM);
    UT_EQ(azos_fault_count(&o_os), 5);
    /* The refusals are faults of their own: clear them too. */
    UT_EQ(azos_fault_clear(&o_os, AZOS_FLT_LOG_ACTIVE_PARAM, O_SRC_MODULE), AZOS_OK);
    UT_EQ(azos_fault_clear(&o_os, AZOS_FLT_LOG_CLEAR_ACCESS,
                           (azos_u16)((O_MODULE << 12) | (1u << 8) | 2u)), AZOS_OK);
    UT_EQ(azos_fault_clear(&o_os, AZOS_FLT_LOG_CLEAR_UNKNOWN, O_SRC_MODULE), AZOS_OK);
    UT_EQ(azos_fault_clear(&o_os, 0x2001u, O_SRC_MODULE), AZOS_OK);
    UT_EQ(azos_fault_status(&o_os, &fs), AZOS_OK);
    UT_EQ(fs.active, 1); UT_EQ(fs.worst_active, AZOS_SEV_INFO);
    UT_EQ(AZOS_FAULT(&o_os, 0x2001u, 4), true);                  /* logged again */
    UT_EQ(azos_fault_count(&o_os), 6);
    UT_EQ(azos_fault_active_read(&o_os, 0, &a), AZOS_OK);
    UT_EQ(a.occurrences, 3); UT_EQ(a.active, true);
    UT_EQ(azos_fault_clear_all(&o_os), AZOS_OK);
    UT_EQ(azos_fault_status(&o_os, &fs), AZOS_OK);
    UT_EQ(fs.active, 0);
    UT_EQ(azos_fault_active_read(&o_os, 0, &a), AZOS_OK);
    UT_EQ(a.active, false); UT_EQ(a.occurrences, 3);
    UT_EQ(azos_fault_clear_all(NULL), AZOS_E_PARAM);
    UT_EQ(azos_fault_status(NULL, &fs), AZOS_E_PARAM);
    UT_EQ(azos_fault_status(&o_os, NULL), AZOS_E_PARAM);
    UT_EQ(find(AZOS_FLT_LOG_STATUS_PARAM, &r), 0);
}

/* @verifies LLR-AZOS-FLT-011 LLR-AZOS-FLT-012 HLR-AZOS-057 */
static void full_log_overwrites_oldest_and_reports_it(void)
{
    azos_fault_status_t fs;
    azos_fault_record_t r;
    unsigned i;
    fixture();
    start();
    for (i = 0; i < 70u; i++) {
        UT_EQ(AZOS_FAULT(&o_os, 0x2001u, (azos_s32)i), true);
        UT_EQ(azos_fault_clear(&o_os, 0x2001u, O_SRC_MODULE), AZOS_OK);
    }
    UT_EQ(azos_fault_status(&o_os, &fs), AZOS_OK);
    UT_EQ(fs.records, 71); UT_EQ(fs.held, AZOS_FAULT_LOG_DEPTH); UT_EQ(fs.overflows, 7);
    UT_EQ(fs.active, 1); UT_EQ(fs.worst_active, AZOS_SEV_ADVISORY);
    UT_EQ(find(AZOS_FLT_LOG_OVERFLOW, &r), 5);
    UT_EQ(r.detail, 1); UT_EQ(r.source, O_SRC_MODULE); UT_EQ(r.file, AZOS_FILE_KERNEL_FAULTS);
    UT_EQ(azos_fault_read(&o_os, 0, &r), AZOS_OK); UT_EQ(r.detail, 69);  /* newest kept */
    UT_EQ(azos_fault_read(&o_os, AZOS_FAULT_LOG_DEPTH - 1u, &r), AZOS_OK);
    UT_EQ(r.detail, 7);                                          /* records 0-6 overwritten */
    /* Reported once until cleared. */
    UT_EQ(AZOS_FAULT(&o_os, 0x2001u, 99), true);
    UT_EQ(find(AZOS_FLT_LOG_OVERFLOW, NULL), 6);
    UT_EQ(azos_fault_clear(&o_os, AZOS_FLT_LOG_OVERFLOW, 0), AZOS_OK);
    UT_EQ(azos_fault_clear(&o_os, 0x2001u, O_SRC_MODULE), AZOS_OK);
    UT_EQ(AZOS_FAULT(&o_os, 0x2001u, 100), true);
    UT_EQ(find(AZOS_FLT_LOG_OVERFLOW, &r), 0);
    UT_EQ(r.detail, 9);
}

/* @verifies LLR-AZOS-FLT-014 LLR-AZOS-FLT-017 HLR-AZOS-056 HLR-AZOS-057 */
static void full_active_table_is_a_fault(void)
{
    static azos_fault_def_t many[40];
    azos_fault_status_t fs;
    azos_fault_record_t r;
    azos_fault_active_t a;
    unsigned i;
    fixture();
    for (i = 0; i < 40u; i++) {
        many[i] = (azos_fault_def_t){ (azos_u16)(0x3000u + i), AZOS_SEV_ADVISORY, "T", "Test." };
    }
    o_cfg.faults = many; o_cfg.n_faults = 40;
    start();
    for (i = 0; i < AZOS_FAULT_ACTIVE_MAX; i++) {
        UT_EQ(AZOS_FAULT(&o_os, (azos_u16)(0x3000u + i), 0), true);
    }
    UT_EQ(find(AZOS_FLT_ACTIVE_FULL, NULL), -1);
    UT_EQ(AZOS_FAULT(&o_os, 0x3020u, 0), true);                  /* no entry left */
    UT_EQ(find(AZOS_FLT_ACTIVE_FULL, &r), 0);
    UT_EQ(r.detail, 0x3020);
    UT_EQ(find(0x3020u, NULL), 1);
    UT_EQ(azos_fault_status(&o_os, &fs), AZOS_OK);
    UT_EQ(fs.active, AZOS_FAULT_ACTIVE_MAX + 1u);
    UT_EQ(AZOS_FAULT(&o_os, 0x3021u, 0), true);
    UT_EQ(find(AZOS_FLT_ACTIVE_FULL, NULL), 1);                  /* reported once */
    /* A cleared entry is reused: the oldest cleared one. */
    UT_EQ(azos_fault_clear(&o_os, 0x3005u, O_SRC_MODULE), AZOS_OK);
    UT_EQ(AZOS_FAULT(&o_os, 0x3020u, 0), true);
    UT_EQ(azos_fault_active_read(&o_os, 5, &a), AZOS_OK);
    UT_EQ(a.code, 0x3020); UT_EQ(a.occurrences, 1); UT_EQ(a.active, true);
    UT_EQ(azos_fault_status(&o_os, &fs), AZOS_OK);
    UT_EQ(fs.active, AZOS_FAULT_ACTIVE_MAX);                     /* table-full cleared */
}

/* @verifies LLR-AZOS-FLT-002 LLR-AZOS-FLT-003 LLR-AZOS-FLT-020 HLR-AZOS-059 */
static void catalogue_and_unknown_codes(void)
{
    static azos_fault_def_t bad[2];
    const azos_fault_def_t *d;
    azos_fault_record_t r;
    fixture();
    start();
    d = azos_fault_def(NULL, AZOS_FLT_CBIT_RAM);
    UT_ASSERT(d != NULL);
    UT_EQ(strcmp(d->name, "AZOS_FLT_CBIT_RAM"), 0); UT_EQ(d->severity, AZOS_SEV_FATAL);
    UT_ASSERT(d->meaning != NULL);
    UT_ASSERT(azos_fault_def(NULL, 0x2001u) == NULL);
    d = azos_fault_def(&o_os, 0x2001u);
    UT_ASSERT(d != NULL); UT_EQ(strcmp(d->name, "APP_ONE"), 0);
    UT_ASSERT(azos_fault_def(&o_os, 0x2FFFu) == NULL);
    UT_EQ(AZOS_FAULT(&o_os, 0x2FFFu, 7), true);
    UT_EQ(azos_fault_read(&o_os, 0, &r), AZOS_OK);
    UT_EQ(r.code, AZOS_FLT_CODE_UNKNOWN); UT_EQ(r.detail, 0x2FFF);
    UT_EQ(azos_fault_read(&o_os, 1, &r), AZOS_OK);
    UT_EQ(r.code, 0x2FFF); UT_EQ(r.severity, AZOS_FAULT_UNKNOWN_SEV); UT_EQ(r.detail, 7);
    UT_EQ(AZOS_FAULT(&o_os, 0u, 0), true);                       /* no entry; logged each time */
    UT_EQ(azos_fault_read(&o_os, 0, &r), AZOS_OK);
    UT_EQ(r.code, 0);
    UT_EQ(AZOS_FAULT(&o_os, 0u, 0), true);
    /* Catalogue and module identity checks. */
    fixture(); o_cfg.module_id = (azos_u8)(AZOS_MAX_MODULE_ID + 1u);
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    fixture(); bad[0] = o_app_faults[0]; bad[1] = o_app_faults[0];
    o_cfg.faults = bad;                                          /* duplicate code */
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    bad[1].code = 0x0FFFu;                                       /* kernel range */
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    bad[1].code = 0x8000u;
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    bad[1].code = 0x7FFFu; bad[1].severity = AZOS_SEV_COUNT;
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    bad[1].severity = AZOS_SEV_FATAL; bad[1].name = NULL;
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    bad[1].name = "OK";
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_OK);
    o_cfg.faults = NULL;
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
    o_cfg.n_faults = (azos_u16)(AZOS_MAX_APP_FAULTS + 1u);
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_E_CONFIG);
}

static void hook_report(void)
{
    azos_hm_report(&o_os, AZOS_ERR_APPLICATION, 11u);
    o_line = (azos_u16)__LINE__; AZOS_HM_REPORT(&o_os, AZOS_ERR_NUMERIC, 12u);
}

/* @verifies LLR-AZOS-HM-008 LLR-AZOS-HM-009 LLR-AZOS-HM-410 LLR-AZOS-HM-411 HLR-AZOS-059 */
static void health_monitor_errors_reach_the_fault_log(void)
{
    azos_fault_record_t r;
    azos_site_t site = { 1, 2, "x" };
    fixture();
    start();
    o_cost[0] = 400;                                             /* over the 300 us budget */
    run(1);
    o_cost[0] = 0;
    UT_ASSERT(find(AZOS_FLT_BUDGET, &r) >= 0);
    UT_EQ(r.file, AZOS_FILE_KERNEL_CORE);
    UT_EQ(strcmp(r.function, "release_processes"), 0);
    UT_EQ(r.source, (O_MODULE << 12) | 0u); UT_EQ(r.detail, 400);
    o_hook[2] = hook_report;
    run(AZOS_TICKS_PER_MINOR);
    o_hook[2] = NULL;
    UT_ASSERT(find(AZOS_FLT_REPORTED_FIRST + AZOS_ERR_APPLICATION, &r) >= 0);
    UT_EQ(r.file, AZOS_FILE_KERNEL_HM); UT_EQ(r.detail, 11);
    UT_EQ(r.source, (O_MODULE << 12) | (1u << 8) | 2u);
    UT_ASSERT(find(AZOS_FLT_REPORTED_NUMERIC, &r) >= 0);
    UT_EQ(r.file, AZOS_FILE_TEST_AZOS_OS); UT_EQ(r.line, o_line);
    UT_EQ(strcmp(r.function, "hook_report"), 0);
    /* Ignored: no instance, no site, bad class, not running. */
    {
        azos_u32 n = azos_fault_count(&o_os);
        azos_hm_report_at(NULL, AZOS_ERR_APPLICATION, 0, &site);
        azos_hm_report_at(&o_os, AZOS_ERR_APPLICATION, 0, NULL);
        azos_hm_report_at(&o_os, AZOS_ERR_COUNT, 0, &site);
        o_os.state = AZOS_STATE_READY;
        azos_hm_report_at(&o_os, AZOS_ERR_APPLICATION, 0, &site);
        o_os.state = AZOS_STATE_RUNNING;
        UT_EQ(azos_fault_count(&o_os), n);
    }
}

/* @verifies LLR-AZOS-FLT-030 LLR-AZOS-FLT-031 LLR-AZOS-FLT-032 LLR-AZOS-FLT-035 LLR-AZOS-FLT-038 LLR-AZOS-FLT-039 LLR-AZOS-SLK-404 HLR-AZOS-058 */
static void fault_log_kept_in_nvm(void)
{
    azos_fault_status_t fs;
    azos_fault_record_t r;
    azos_fault_record_t n;
    fixture();
    o_port.nvm_bytes = O_NVM8;
    start();
    UT_EQ(azos_load_le32(&o_nvm[AZOS_FAULT_NVM_HDR_MAGIC]), AZOS_FAULT_NVM_MAGIC);
    UT_EQ(azos_load_le16(&o_nvm[AZOS_FAULT_NVM_HDR_FORMAT]), AZOS_FAULT_NVM_FORMAT);
    UT_EQ(azos_load_le16(&o_nvm[AZOS_FAULT_NVM_HDR_DEPTH]), 8);
    UT_EQ(azos_load_le32(&o_nvm[AZOS_FAULT_NVM_HDR_WRITTEN]), 0);
    UT_EQ(azos_load_le16(&o_nvm[AZOS_FAULT_NVM_HDR_CRC]),
          azos_crc16(AZOS_CRC16_INIT, o_nvm, AZOS_FAULT_NVM_HDR_CRC));
    UT_EQ(AZOS_FAULT(&o_os, 0x2001u, 1), true);
    UT_EQ(AZOS_FAULT(&o_os, 0x1001u, 2), true);
    UT_EQ(AZOS_FAULT(&o_os, AZOS_FLT_BUDGET, 3), true);
    UT_EQ(azos_fault_status(&o_os, &fs), AZOS_OK);
    UT_EQ(fs.nvm_depth, 8); UT_EQ(fs.nvm_pending, 3); UT_EQ(fs.nvm_records, 0);
    run(1);                                                      /* one record per tick */
    UT_EQ(azos_fault_status(&o_os, &fs), AZOS_OK);
    UT_EQ(fs.nvm_pending, 2); UT_EQ(fs.nvm_records, 1);
    run(2);
    UT_EQ(azos_fault_status(&o_os, &fs), AZOS_OK);
    UT_EQ(fs.nvm_pending, 0); UT_EQ(fs.nvm_records, 3);
    UT_EQ(azos_fault_nvm_count(&o_os), 3);
    UT_EQ(azos_fault_read(&o_os, 0, &r), AZOS_OK);
    UT_EQ(azos_fault_nvm_read(&o_os, 0, &n), AZOS_OK);
    UT_EQ(n.code, AZOS_FLT_BUDGET); UT_EQ(n.line, r.line); UT_EQ(n.detail, 3);
    UT_EQ(azos_fault_nvm_read(&o_os, 2, &n), AZOS_OK);
    UT_EQ(n.code, 0x2001);
    /* Restart: the NVM log continues; the RAM log starts empty. */
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_OK);
    UT_EQ(azos_fault_count(&o_os), 0);
    UT_EQ(azos_fault_nvm_count(&o_os), 3);
    UT_EQ(azos_fault_nvm_read(&o_os, 0, &n), AZOS_OK);
    UT_EQ(n.code, AZOS_FLT_BUDGET);
    UT_EQ(azos_start(&o_os), AZOS_OK);
    {
        unsigned i;
        for (i = 0; i < 10u; i++) {
            UT_EQ(AZOS_FAULT(&o_os, 0x2001u, (azos_s32)(10 + i)), true);
            UT_EQ(azos_fault_clear(&o_os, 0x2001u, O_SRC_MODULE), AZOS_OK);
        }
    }
    run(10);
    UT_EQ(azos_fault_status(&o_os, &fs), AZOS_OK);
    UT_EQ(fs.nvm_records, 13); UT_EQ(fs.nvm_pending, 0);
    UT_EQ(azos_fault_nvm_count(&o_os), 8);                       /* ring of 8 */
    UT_EQ(azos_fault_nvm_read(&o_os, 0, &n), AZOS_OK); UT_EQ(n.detail, 19);
    UT_EQ(azos_fault_nvm_read(&o_os, 7, &n), AZOS_OK); UT_EQ(n.detail, 12);
    UT_EQ(azos_fault_nvm_read(&o_os, 8, &n), AZOS_E_PARAM);
    UT_EQ(azos_fault_nvm_read(NULL, 0, &n), AZOS_E_PARAM);
    UT_EQ(azos_fault_nvm_read(&o_os, 0, NULL), AZOS_E_PARAM);
    /* A changed NVM record fails its CRC; a failed read is reported. */
    o_nvm[AZOS_FAULT_NVM_HDR_BYTES + (4u * AZOS_FAULT_REC_BYTES) + AZOS_FAULT_REC_LINE] ^= 0x01u;
    UT_EQ(azos_fault_nvm_read(&o_os, 0, &n), AZOS_E_CRC);
    o_nvm_rfail = AZOS_TRUE;
    UT_EQ(azos_fault_nvm_read(&o_os, 1, &n), AZOS_E_STATE);
    o_nvm_rfail = AZOS_FALSE;
    /* A damaged header starts a new log. */
    o_nvm[AZOS_FAULT_NVM_HDR_WRITTEN] ^= 0x01u;
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_OK);
    UT_EQ(azos_fault_nvm_count(&o_os), 0);
    UT_EQ(azos_load_le32(&o_nvm[AZOS_FAULT_NVM_HDR_WRITTEN]), 0);
    /* Depth: none without services or room for one record; at most AZOS_FAULT_NVM_DEPTH_MAX. */
    o_port.nvm_bytes = AZOS_FAULT_NVM_HDR_BYTES + AZOS_FAULT_REC_BYTES - 1u;
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_OK);
    UT_EQ(azos_fault_status(&o_os, &fs), AZOS_OK); UT_EQ(fs.nvm_depth, 0);
    UT_EQ(azos_fault_nvm_read(&o_os, 0, &n), AZOS_E_STATE);
    UT_EQ(azos_fault_nvm_count(NULL), 0);
    o_port.nvm_bytes = sizeof(o_nvm);
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_OK);
    UT_EQ(azos_fault_status(&o_os, &fs), AZOS_OK); UT_EQ(fs.nvm_depth, AZOS_FAULT_NVM_DEPTH_MAX);
    o_port.nvm_write = NULL;
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_OK);
    UT_EQ(azos_fault_status(&o_os, &fs), AZOS_OK); UT_EQ(fs.nvm_depth, 0);
    /* A header that cannot be written is counted. */
    o_port.nvm_write = o_nvm_write; o_port.nvm_bytes = O_NVM8;
    memset(o_nvm, 0, sizeof(o_nvm)); o_nvm_wfail = AZOS_TRUE;
    UT_EQ(azos_init(&o_os, &o_cfg, &o_port), AZOS_OK);
    UT_EQ(azos_fault_status(&o_os, &fs), AZOS_OK); UT_EQ(fs.nvm_errors, 1);
}

/* @verifies LLR-AZOS-FLT-033 LLR-AZOS-FLT-034 LLR-AZOS-FLT-036 LLR-AZOS-FLT-037 HLR-AZOS-058 */
static void nvm_errors_flush_and_erase(void)
{
    azos_fault_status_t fs;
    azos_fault_record_t r;
    unsigned i;
    fixture();
    o_port.nvm_bytes = O_NVM8;
    start();
    o_nvm_wfail = AZOS_TRUE;
    UT_EQ(AZOS_FAULT(&o_os, 0x2001u, 1), true);
    run(1);
    UT_EQ(azos_fault_status(&o_os, &fs), AZOS_OK);
    UT_EQ(fs.nvm_errors, 1); UT_EQ(fs.nvm_records, 0); UT_EQ(fs.nvm_pending, 2);
    UT_EQ(find(AZOS_FLT_NVM_WRITE, &r), 0);
    UT_EQ(r.detail, AZOS_FAULT_NVM_HDR_BYTES); UT_EQ(r.source, O_SRC_MODULE);
    UT_EQ(azos_fault_flush(&o_os), AZOS_E_STATE);
    UT_EQ(find(AZOS_FLT_LOG_FLUSH_INCOMPLETE, &r), 0); UT_EQ(r.detail, 2);   /* records pending */
    o_nvm_wfail = AZOS_FALSE;
    UT_EQ(azos_fault_flush(&o_os), AZOS_OK);
    UT_EQ(azos_fault_status(&o_os, &fs), AZOS_OK);
    UT_EQ(fs.nvm_pending, 0); UT_EQ(fs.nvm_records, 3);
    UT_EQ(azos_fault_flush(NULL), AZOS_E_PARAM);
    /* More records pending than the RAM log holds: the overwritten ones are lost. */
    UT_EQ(azos_fault_clear(&o_os, 0x2001u, O_SRC_MODULE), AZOS_OK);
    for (i = 0; i < 70u; i++) {
        UT_EQ(AZOS_FAULT(&o_os, 0x2001u, (azos_s32)i), true);
        UT_EQ(azos_fault_clear(&o_os, 0x2001u, O_SRC_MODULE), AZOS_OK);
    }
    run(1);
    UT_EQ(azos_fault_status(&o_os, &fs), AZOS_OK);
    UT_ASSERT(fs.nvm_lost > 0u);
    UT_ASSERT(find(AZOS_FLT_NVM_LOST, &r) >= 0);
    UT_EQ(r.detail, (azos_s32)fs.nvm_lost);
    UT_EQ(azos_fault_flush(&o_os), AZOS_OK);
    /* Erase: maintenance only. */
    o_hook[2] = NULL;
    UT_EQ(azos_fault_erase(NULL), AZOS_E_PARAM);
    o_os.current_partition = 1;
    UT_EQ(azos_fault_erase(&o_os), AZOS_E_ACCESS);
    o_os.current_partition = 0;                                  /* P0 has authority */
    UT_EQ(azos_fault_erase(&o_os), AZOS_OK);
    o_os.current_partition = AZOS_NO_PARTITION;
    UT_EQ(azos_fault_status(&o_os, &fs), AZOS_OK);
    UT_EQ(fs.records, 0); UT_EQ(fs.active, 0); UT_EQ(fs.overflows, 0); UT_EQ(fs.nvm_records, 0);
    UT_EQ(fs.nvm_lost, 0);
    UT_EQ(azos_fault_nvm_count(&o_os), 0);
    UT_EQ(azos_load_le32(&o_nvm[AZOS_FAULT_NVM_HDR_WRITTEN]), 0);
    UT_EQ(azos_fault_active_read(&o_os, 0, &(azos_fault_active_t){ 0 }), AZOS_E_EMPTY);
    /* No NVM: flush has nothing to write to. */
    fixture();
    start();
    UT_EQ(azos_fault_flush(&o_os), AZOS_E_STATE);
    UT_EQ(find(AZOS_FLT_LOG_FLUSH_NO_NVM, &r), 0);
    UT_EQ(azos_fault_erase(&o_os), AZOS_OK);
}

/* ---- Continuous built-in tests ------------------------------------------------------------- */

/* @verifies LLR-AZOS-CBT-021 LLR-AZOS-CBT-022 LLR-AZOS-CBT-023 LLR-AZOS-CBT-024 LLR-AZOS-CBT-025 LLR-AZOS-CBT-026 LLR-AZOS-SLK-403 HLR-AZOS-044 */
static void cbit_table_and_rotation(void)
{
    azos_cbit_result_t r;
    azos_u8 i;
    fixture();
    o_cfg.cbit = AZOS_CBIT_MASK_ALL;
    start();
    UT_EQ(o_os.guard_head, AZOS_GUARD_PATTERN); UT_EQ(o_os.guard_tail, AZOS_GUARD_PATTERN);
    UT_EQ(o_os.cbit.code_ref, azos_crc32(0u, o_image, O_IMAGE_BYTES));
    for (i = 0; i < AZOS_CBIT_COUNT; i++) {
        UT_EQ(azos_cbit_result(&o_os, i, &r), AZOS_OK);
        UT_EQ(r.verdict, AZOS_CBIT_NOT_RUN); UT_EQ(r.runs, 0);
    }
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_RAM, &r), AZOS_OK);
    UT_EQ(r.period_ticks, AZOS_CBIT_PERIOD_RAM);
    UT_EQ(r.coverage, (sizeof(azos_t) / 4u) * 4u + 3u * sizeof(o_ram0));
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_CODE, &r), AZOS_OK); UT_EQ(r.coverage, O_IMAGE_BYTES);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_CONFIG, &r), AZOS_OK);
    UT_ASSERT(r.coverage > sizeof(azos_config_t));
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_CPU, &r), AZOS_OK);
    UT_EQ(r.coverage, AZOS_CBIT_CPU_CHECKS); UT_EQ(r.period_ticks, AZOS_CBIT_PERIOD_CPU);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_STACK, &r), AZOS_OK); UT_EQ(r.coverage, 6);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_TRAP, &r), AZOS_OK); UT_EQ(r.coverage, 1);
    /* One step per tick, each test in turn. */
    run(AZOS_CBIT_COUNT);
    for (i = 0; i < AZOS_CBIT_COUNT; i++) {
        UT_EQ(azos_cbit_result(&o_os, i, &r), AZOS_OK);
        UT_EQ(r.runs, 1); UT_ASSERT(r.last_run_us == (azos_u64)i * AZOS_TICK_US);
    }
    run(AZOS_CBIT_PERIOD_STACK);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_CPU, &r), AZOS_OK);
    UT_EQ(r.verdict, AZOS_CBIT_PASS); UT_ASSERT(r.runs >= 4u && r.runs <= 5u);
    UT_EQ(r.cycles, r.runs); UT_EQ(r.fails, 0);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_CODE, &r), AZOS_OK);
    UT_EQ(r.verdict, AZOS_CBIT_PASS); UT_ASSERT(r.cycles > 0u);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_STACK, &r), AZOS_OK); UT_EQ(r.verdict, AZOS_CBIT_PASS);
    UT_EQ(azos_fault_count(&o_os), 0);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_COUNT, &r), AZOS_E_PARAM);
    UT_EQ(azos_cbit_result(NULL, 0, &r), AZOS_E_PARAM);
    UT_EQ(azos_cbit_result(&o_os, 0, NULL), AZOS_E_PARAM);
    UT_EQ(strcmp(azos_cbit_name(AZOS_CBIT_TIMER), "TIMER"), 0);
    UT_EQ(strcmp(azos_cbit_name(AZOS_CBIT_COUNT), "?"), 0);
    /* Tests the port cannot support are UNAVAILABLE and never run; unselected ones never run. */
    fixture();
    o_cfg.cbit = AZOS_CBIT_MASK_ALL & (azos_u8)~AZOS_CBIT_MASK_CPU;
    o_port.ref_clock_us = NULL; o_port.trap_count = NULL; o_image_ok = AZOS_FALSE;
    start();
    run(100);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_TIMER, &r), AZOS_OK);
    UT_EQ(r.verdict, AZOS_CBIT_UNAVAILABLE); UT_EQ(r.runs, 0);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_TRAP, &r), AZOS_OK);
    UT_EQ(r.verdict, AZOS_CBIT_UNAVAILABLE); UT_EQ(r.runs, 0);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_CODE, &r), AZOS_OK);
    UT_EQ(r.verdict, AZOS_CBIT_UNAVAILABLE); UT_EQ(r.coverage, 0);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_CPU, &r), AZOS_OK);
    UT_EQ(r.verdict, AZOS_CBIT_UNAVAILABLE); UT_EQ(r.runs, 0);
    /* No step when the slack processes used the time of the tick. */
    fixture();
    o_cfg.cbit = AZOS_CBIT_MASK_CPU;
    o_slack_cost = AZOS_SLACK_LIMIT_US;
    start();
    run(100);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_CPU, &r), AZOS_OK); UT_EQ(r.runs, 0);
    o_slack_cost = 0;
    run(1);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_CPU, &r), AZOS_OK); UT_EQ(r.runs, 1);
}

/* @verifies LLR-AZOS-CBT-001 LLR-AZOS-CBT-002 LLR-AZOS-CBT-003 LLR-AZOS-CBT-004 LLR-AZOS-CBT-005 LLR-AZOS-CBT-006 LLR-AZOS-CBT-007 LLR-AZOS-CBT-008 HLR-AZOS-043 */
static void cbit_ram_finds_a_stuck_bit(void)
{
    azos_cbit_result_t r;
    azos_fault_record_t f;
    azos_u32 ticks;
    /* Clean cycle with direct access: every word restored. */
    fixture();
    o_cfg.cbit = AZOS_CBIT_MASK_RAM;
    start();
    UT_EQ(AZOS_FAULT(&o_os, 0x2001u, 1), true);
    ticks = 0;
    do {
        run(1);
        ticks++;
        UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_RAM, &r), AZOS_OK);
    } while ((r.cycles == 0u) && (ticks < 2000u));
    UT_EQ(r.cycles, 1); UT_EQ(r.verdict, AZOS_CBIT_PASS); UT_EQ(r.fails, 0);
    UT_EQ(r.cycle_us, (ticks - 1u) * AZOS_TICK_US);
    UT_EQ(r.runs, ticks);
    UT_EQ(ticks, (sizeof(azos_t) / 4u + AZOS_CBIT_RAM_WORDS - 1u) / AZOS_CBIT_RAM_WORDS + 3u);
    UT_EQ(o_ram1[7], 0x2007u); UT_EQ(o_ram2[15], 0x300Fu);
    UT_EQ(azos_fault_read(&o_os, 0, &f), AZOS_OK);           /* instance intact */
    UT_EQ(azos_state(&o_os), AZOS_STATE_RUNNING);
    UT_EQ(o_crit, 0);
    /* Stuck-at-one bit in word 5 of region r2 (RAM area 3), seen through the port. */
    fixture();
    o_cfg.cbit = AZOS_CBIT_MASK_RAM;
    o_port.ram_read = o_ram_read; o_port.ram_write = o_ram_write;
    o_stuck_addr = (azos_uptr)&o_ram2[5]; o_stuck_bit = 0x00010000u;
    start();
    run(2000);
    UT_EQ(azos_state(&o_os), AZOS_STATE_HALTED);
    UT_EQ(o_resets, 1); UT_EQ(o_cause, AZOS_ERR_HARDWARE);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_RAM, &r), AZOS_OK);
    UT_EQ(r.verdict, AZOS_CBIT_FAIL); UT_EQ(r.fails, 1);
    UT_EQ(r.last_detail, (3 << 24) | (5 * 4));
    UT_EQ(find(AZOS_FLT_CBIT_RAM, &f), 0);
    UT_EQ(f.detail, (3 << 24) | (5 * 4)); UT_EQ(f.file, AZOS_FILE_KERNEL_CBIT);
    UT_EQ(strcmp(f.function, "ram_step"), 0); UT_EQ(f.source, O_SRC_MODULE);
    UT_EQ(f.severity, AZOS_SEV_FATAL);
}

/* @verifies LLR-AZOS-CBT-009 LLR-AZOS-CBT-010 LLR-AZOS-CBT-011 LLR-AZOS-INT-007 HLR-AZOS-043 */
static void cbit_code_and_config_find_changes(void)
{
    azos_cbit_result_t r;
    azos_fault_record_t f;
    /* Code: three steps per cycle; a changed byte is found at the end of the cycle. */
    fixture();
    o_cfg.cbit = AZOS_CBIT_MASK_CODE;
    start();
    run(3);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_CODE, &r), AZOS_OK);
    UT_EQ(r.cycles, 1); UT_EQ(r.verdict, AZOS_CBIT_PASS); UT_EQ(r.cycle_us, 2u * AZOS_TICK_US);
    run(1);
    o_image[200] ^= 0x10u;
    run(2);
    UT_EQ(azos_state(&o_os), AZOS_STATE_HALTED); UT_EQ(o_cause, AZOS_ERR_IMAGE);
    UT_EQ(find(AZOS_FLT_CBIT_CODE, &f), 0);
    UT_EQ((azos_u32)f.detail, azos_crc32(0u, o_image, O_IMAGE_BYTES));
    UT_ASSERT((azos_u32)f.detail != o_os.cbit.code_ref);
    /* Code image no longer given by the port. */
    fixture();
    o_cfg.cbit = AZOS_CBIT_MASK_CODE;
    start();
    o_image_ok = AZOS_FALSE;
    run(1);
    UT_EQ(o_cause, AZOS_ERR_IMAGE);
    UT_EQ(find(AZOS_FLT_CBIT_CODE, &f), 0); UT_EQ(f.detail, 0);
    /* Configuration: a table changed after start. */
    fixture();
    o_cfg.cbit = AZOS_CBIT_MASK_CONFIG;
    start();
    run(40);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_CONFIG, &r), AZOS_OK);
    UT_EQ(r.verdict, AZOS_CBIT_PASS); UT_ASSERT(r.cycles > 0u);
    o_regions[2].readers = 0x0001u;
    run(200);
    UT_EQ(azos_state(&o_os), AZOS_STATE_HALTED); UT_EQ(o_cause, AZOS_ERR_CONFIG_CRC);
    UT_EQ(find(AZOS_FLT_CBIT_CONFIG, &f), 0);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_CONFIG, &r), AZOS_OK);
    UT_EQ(r.verdict, AZOS_CBIT_FAIL); UT_EQ(r.last_detail, f.detail);
}

/* @verifies LLR-AZOS-CBT-012 LLR-AZOS-CBT-013 LLR-AZOS-CBT-014 LLR-AZOS-CBT-027 LLR-AZOS-HM-410 HLR-AZOS-041 */
static void cbit_cpu_known_answers_and_injection(void)
{
    azos_cbit_result_t r;
    azos_fault_record_t f;
    azos_fault_status_t fs;
    fixture();
    o_cfg.cbit = AZOS_CBIT_MASK_CPU;
    o_port.nvm_bytes = O_NVM8;
    start();
    run(1);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_CPU, &r), AZOS_OK);
    UT_EQ(r.verdict, AZOS_CBIT_PASS); UT_EQ(r.fails, 0); UT_EQ(r.cycles, 1);
    UT_EQ(azos_cbit_cpu_inject(&o_os, 0), AZOS_E_PARAM);
    UT_EQ(azos_cbit_cpu_inject(&o_os, AZOS_CBIT_CPU_CHECKS + 1u), AZOS_E_PARAM);
    UT_EQ(azos_cbit_cpu_inject(NULL, 1), AZOS_E_PARAM);
    UT_EQ(azos_cbit_cpu_inject(&o_os, 7), AZOS_OK);
    run(AZOS_CBIT_PERIOD_CPU);
    UT_EQ(azos_state(&o_os), AZOS_STATE_HALTED);
    UT_EQ(o_cause, AZOS_ERR_HARDWARE);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_CPU, &r), AZOS_OK);
    UT_EQ(r.verdict, AZOS_CBIT_FAIL); UT_EQ(r.last_detail, 7); UT_EQ(r.runs, 2);
    UT_EQ(find(AZOS_FLT_CBIT_CPU, &f), 0); UT_EQ(f.detail, 7);
    /* The record reached NVM before the module reset. */
    UT_EQ(azos_fault_status(&o_os, &fs), AZOS_OK);
    UT_EQ(fs.nvm_pending, 0);
    UT_EQ(azos_fault_nvm_read(&o_os, 0, &f), AZOS_OK); UT_EQ(f.code, AZOS_FLT_CBIT_CPU);
    /* The injection is used once. */
    UT_EQ(o_os.cbit.cpu_inject, 0);
}

/* @verifies LLR-AZOS-CBT-015 HLR-AZOS-042 */
static void cbit_timer_finds_a_stalled_clock(void)
{
    azos_cbit_result_t r;
    azos_fault_record_t f;
    fixture();
    o_cfg.cbit = AZOS_CBIT_MASK_TIMER;
    start();
    run(1 + 2u * AZOS_CBIT_PERIOD_TIMER);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_TIMER, &r), AZOS_OK);
    UT_EQ(r.verdict, AZOS_CBIT_PASS); UT_EQ(r.cycles, 2); UT_EQ(r.runs, 3);
    o_ref_run = AZOS_FALSE;                                      /* reference clock stops */
    run(AZOS_CBIT_PERIOD_TIMER);
    UT_EQ(azos_state(&o_os), AZOS_STATE_HALTED); UT_EQ(o_cause, AZOS_ERR_HARDWARE);
    UT_EQ(find(AZOS_FLT_CBIT_TIMER, &f), 0);
    UT_EQ(f.detail, (azos_s32)(AZOS_CBIT_PERIOD_TIMER * AZOS_TICK_US));
    /* A reference clock running fast gives a negative detail. */
    fixture();
    o_cfg.cbit = AZOS_CBIT_MASK_TIMER;
    start();
    run(1);
    o_ref += 10000u;
    run(AZOS_CBIT_PERIOD_TIMER);
    UT_EQ(find(AZOS_FLT_CBIT_TIMER, &f), 0); UT_EQ(f.detail, -10000);
}

/* @verifies LLR-AZOS-CBT-016 LLR-AZOS-CBT-017 LLR-AZOS-WDG-003 HLR-AZOS-045 */
static void cbit_watchdog_window(void)
{
    azos_cbit_result_t r;
    azos_fault_record_t f;
    fixture();
    o_cfg.cbit = AZOS_CBIT_MASK_WDG;
    start();
    run(3u * AZOS_TICKS_PER_MINOR * AZOS_MINORS_PER_MAJOR + 1u);
    UT_EQ(o_os.cbit.wdg_services, 3); UT_EQ(o_os.cbit.wdg_interval_us, AZOS_MAJOR_US);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_WDG, &r), AZOS_OK);
    UT_EQ(r.verdict, AZOS_CBIT_PASS); UT_ASSERT(r.cycles >= 3u);
    /* The port's watchdog has not seen a service for too long. */
    o_wdg_age = AZOS_CBIT_WDG_MAX_US + 1u;
    run(AZOS_CBIT_PERIOD_WDG);
    UT_EQ(find(AZOS_FLT_CBIT_WDG, &f), 0);
    UT_EQ(f.detail, (azos_s32)(AZOS_CBIT_WDG_MAX_US + 1u));
    UT_EQ(azos_state(&o_os), AZOS_STATE_RUNNING);                /* no HM action */
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_WDG, &r), AZOS_OK); UT_EQ(r.verdict, AZOS_CBIT_FAIL);
    o_wdg_age = 0;
    /* Services stop (P0 stopped: its critical process misses its releases): the time since the
       last service seen by AZOS grows too long. */
    UT_EQ(azos_fault_clear_all(&o_os), AZOS_OK);
    UT_EQ(azos_partition_stop(&o_os, 0), AZOS_OK);
    run(3u * AZOS_TICKS_PER_MINOR * AZOS_MINORS_PER_MAJOR);
    UT_ASSERT(find(AZOS_FLT_SEQUENCE, NULL) >= 0);
    UT_ASSERT(find(AZOS_FLT_CBIT_WDG, &f) >= 0);
    UT_ASSERT(f.detail > (azos_s32)AZOS_CBIT_WDG_MAX_US);
    /* Services resume: the first interval is outside the window. */
    UT_EQ(azos_partition_restart(&o_os, 0), AZOS_OK);
    UT_EQ(azos_fault_clear_all(&o_os), AZOS_OK);
    {
        azos_u32 kicks = o_kicks;
        run(3u * AZOS_TICKS_PER_MINOR * AZOS_MINORS_PER_MAJOR);
        UT_ASSERT(o_kicks > kicks);
    }
    UT_ASSERT(find(AZOS_FLT_CBIT_WDG, &f) >= 0);
    UT_ASSERT(f.detail > (azos_s32)AZOS_CBIT_WDG_MAX_US);
}

/* @verifies LLR-AZOS-CBT-018 LLR-AZOS-CBT-019 HLR-AZOS-047 */
static void cbit_stack_budget_and_guards(void)
{
    azos_cbit_result_t r;
    azos_fault_record_t f;
    fixture();
    o_cfg.cbit = AZOS_CBIT_MASK_STACK;
    start();
    o_stack_used = O_STACK_A + 1u;
    run(1);                                                      /* a released, then CBIT */
    UT_EQ(find(AZOS_FLT_CBIT_STACK, &f), 0);
    UT_EQ(f.source, (O_MODULE << 12) | 0u); UT_EQ(f.detail, 0);
    UT_EQ(find(AZOS_FLT_STACK, NULL), 1);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_STACK, &r), AZOS_OK);
    UT_EQ(r.verdict, AZOS_CBIT_FAIL); UT_EQ(r.fails, 1);
    UT_EQ(azos_log_count(&o_os), 1);                             /* only the release check */
    o_stack_used = 0;
    o_os.proc[0].stack_max = 0;
    o_os.guard_tail = 0u;                                        /* damaged guard word */
    run(AZOS_CBIT_PERIOD_STACK);
    UT_EQ(find(AZOS_FLT_CBIT_STACK, &f), 0);
    UT_EQ(f.source, O_SRC_MODULE); UT_EQ(f.detail, AZOS_FLT_DETAIL_GUARD + 1);
    UT_EQ(azos_log_count(&o_os), 2);                             /* HM: stack error, logged */
    o_os.guard_tail = AZOS_GUARD_PATTERN;
    o_os.guard_head = 0u;
    UT_EQ(azos_fault_clear_all(&o_os), AZOS_OK);
    run(AZOS_CBIT_PERIOD_STACK);
    UT_EQ(find(AZOS_FLT_CBIT_STACK, &f), 0); UT_EQ(f.detail, AZOS_FLT_DETAIL_GUARD);
    o_os.guard_head = AZOS_GUARD_PATTERN;
    run(AZOS_CBIT_PERIOD_STACK);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_STACK, &r), AZOS_OK); UT_EQ(r.verdict, AZOS_CBIT_PASS);
}

/* @verifies LLR-AZOS-CBT-020 HLR-AZOS-048 */
static void cbit_trap_counter(void)
{
    azos_cbit_result_t r;
    azos_fault_record_t f;
    fixture();
    o_cfg.cbit = AZOS_CBIT_MASK_TRAP;
    o_traps = 4;                                                 /* before start: kept */
    start();
    run(1 + AZOS_CBIT_PERIOD_TRAP);
    UT_EQ(azos_cbit_result(&o_os, AZOS_CBIT_TRAP, &r), AZOS_OK);
    UT_EQ(r.verdict, AZOS_CBIT_PASS); UT_EQ(r.runs, 2);
    o_traps += 2;
    run(AZOS_CBIT_PERIOD_TRAP);
    UT_EQ(azos_state(&o_os), AZOS_STATE_HALTED); UT_EQ(o_cause, AZOS_ERR_HARDWARE);
    UT_EQ(find(AZOS_FLT_CBIT_TRAP, &f), 0); UT_EQ(f.detail, 2);
}

/* ---- Host port ------------------------------------------------------------------------------ */

static azos_u32 h_clock(void *ctx) { return 4242u; }

/* @verifies LLR-PORT-HOST-001 LLR-PORT-HOST-002 LLR-PORT-HOST-003 LLR-PORT-HOST-004 LLR-PORT-HOST-005 LLR-PORT-HOST-406 LLR-PORT-HOST-407 LLR-PORT-HOST-410 LLR-PORT-HOST-411 LLR-PORT-HOST-412 LLR-PORT-HOST-701 LLR-PORT-HOST-704 LLR-PORT-HOST-707 HLR-AZOS-020 HLR-AZOS-052 HLR-AZOS-072 */
static void host_port_services(void)
{
    azos_port_host_t h;
    azos_port_t p;
    const void *base = NULL;
    azos_u32 len = 0;
    azos_u32 t0;
    azos_u32 age;
    memset(&h, 0x5A, sizeof(h));
    azos_port_host_init(&h, &p);
    UT_ASSERT(p.ctx == &h);
    UT_ASSERT(p.crit_enter == NULL && p.crit_exit == NULL);
    UT_ASSERT(p.ram_read == NULL && p.ram_write == NULL);
    UT_ASSERT(p.nvm_read == NULL && p.nvm_write == NULL); UT_EQ(p.nvm_bytes, 0);
    UT_ASSERT(p.mpu_switch != NULL && p.stack_paint != NULL && p.stack_used != NULL);
    UT_ASSERT(p.image != NULL && p.ref_clock_us != NULL && p.wdg_age_us != NULL);
    UT_ASSERT(p.trap_count != NULL);
    UT_EQ(h.mpu_partition, AZOS_NO_PARTITION); UT_EQ(h.wdg_kicks, 0); UT_EQ(h.traps, 0);
    /* Clocks: execution time is the thread's processor time; the host clock is real time. */
    t0 = p.exec_clock_us(p.ctx);
    UT_EQ(t0, 0);                                         /* counts from its first use */
    t0 = azos_port_host_clock_us();
    UT_ASSERT((azos_u32)((azos_u32)azos_port_host_wall_us() - t0) < 1000000u);
    h.clock_override = h_clock;
    UT_EQ(p.exec_clock_us(p.ctx), 4242);
    /* Frame deadline: tick age from the backplane's release, in real time only. */
    UT_ASSERT(p.tick_age_us != NULL);
    UT_EQ(p.deadline_us, AZOS_PORT_HOST_DEADLINE_US);
    UT_EQ(p.deadline_us, 2u * AZOS_MAJOR_US);
    UT_ASSERT(h.release_us == 0u);
    UT_EQ(p.tick_age_us(p.ctx), 0);                       /* not in real time */
    h.release_us = azos_port_host_wall_us() - 60000u;     /* released 60 ms ago */
    age = p.tick_age_us(p.ctx);
    UT_ASSERT(age >= 60000u && age < 60000u + 1000000u);
    h.release_us = azos_port_host_wall_us() + 1000000u;   /* not yet released */
    UT_EQ(p.tick_age_us(p.ctx), 0);
    h.release_us = 0u;
    /* Watchdog and reset. */
    h.now_tick = 10;
    p.wdg_kick(p.ctx);
    UT_EQ(h.wdg_kicks, 1); UT_ASSERT(h.last_kick_tick == 10u);
    p.module_reset(p.ctx, AZOS_ERR_IMAGE);
    UT_EQ(h.reset_requested, true); UT_EQ(h.reset_cause, AZOS_ERR_IMAGE);
    /* MPU. */
    fixture();
    p.mpu_switch(p.ctx, 1, o_regions, 3);
    UT_EQ(h.mpu_partition, 1); UT_EQ(h.mpu_loads, 1);
    UT_EQ(azos_port_host_mpu_allows(&h, o_ram0, 4, false), false);
    UT_EQ(azos_port_host_mpu_allows(&h, o_ram1, 4, true), true);
    UT_EQ(azos_port_host_mpu_allows(NULL, o_ram1, 4, true), false);
    /* Code image of the test executable. */
    UT_EQ(p.image(p.ctx, &base, &len), true);
    UT_ASSERT(base != NULL); UT_ASSERT(len > 1000u);
    h.image_base = NULL;
    UT_EQ(p.image(p.ctx, &base, &len), false);
}

/** Processor time against real time: waiting uses next to none, busy work counts in full and
    never faster than real time (real time not slewed by the time synchronisation), and the
    Windows rate (of the time-stamp counter) is neither more than 0.1 % too low (processor time
    faster than real time) nor 10 % too high. */
/* @verifies LLR-PORT-HOST-701 LLR-PORT-HOST-702 LLR-PORT-HOST-703 LLR-PORT-HOST-705 LLR-PORT-HOST-706 LLR-PORT-HOST-709 HLR-AZOS-071 HLR-AZOS-073 */
static void host_port_cpu_clock(void)
{
    azos_u64 w0;
    azos_u64 w1;
    azos_u32 c0;
    azos_u32 c1;
    unsigned k;
    azos_bool rate_ok = AZOS_FALSE;
    azos_bool idle_ok = AZOS_FALSE;
    /* a 30 ms wait uses next to no processor time: below 5 ms in the best of up to 5 waits (a
       loaded virtual machine charges a wake-up with the time the host took the processor away,
       os-timing.md section 7; a processor-time clock that counted real time would show 30 ms
       every time) */
    for (k = 0; (k < 5u) && !idle_ok; k++) {
        w0 = azos_port_host_wall_us();
        c0 = azos_port_host_cpu_us();
        azos_port_host_wait(30000u);
        c1 = azos_port_host_cpu_us();
        w1 = azos_port_host_wall_us();
        UT_ASSERT(w1 - w0 >= 30000u);
        idle_ok = (azos_u32)(c1 - c0) < 5000u;
    }
    printf("    wait 30 ms: %u us real time, %u us processor time after %u tries\n",
           (unsigned)(w1 - w0), (unsigned)(c1 - c0), k);
    UT_ASSERT(idle_ok);
#if defined(__linux__) && defined(CLOCK_MONOTONIC_RAW)
    {
        /* real time is CLOCK_MONOTONIC_RAW, which the time synchronisation does not slew */
        struct timespec r0;
        struct timespec r1;
        azos_u64 w;
        (void)clock_gettime(CLOCK_MONOTONIC_RAW, &r0);
        w = azos_port_host_wall_us();
        (void)clock_gettime(CLOCK_MONOTONIC_RAW, &r1);
        UT_ASSERT(w >= ((azos_u64)r0.tv_sec * AZOS_PORT_HOST_US_PER_S) +
                           ((azos_u64)r0.tv_nsec / AZOS_PORT_HOST_NS_PER_US));
        UT_ASSERT(w <= ((azos_u64)r1.tv_sec * AZOS_PORT_HOST_US_PER_S) +
                           ((azos_u64)r1.tv_nsec / AZOS_PORT_HOST_NS_PER_US));
    }
#endif
    /* the processor-time readings are taken inside the real-time readings, so whatever the
       host does between them counts in both */
    w0 = azos_port_host_wall_us();
    c0 = azos_port_host_cpu_us();
    azos_port_host_burn(20000u);
    c1 = azos_port_host_cpu_us();
    w1 = azos_port_host_wall_us();
    printf("    burn 20 ms: %u us real time, %u us processor time\n", (unsigned)(w1 - w0),
           (unsigned)(c1 - c0));
    UT_ASSERT((azos_u32)(c1 - c0) >= 20000u);
    /* never faster than real time, beyond the rate's precision (0.02 % on Windows; on POSIX
       both count the time-stamp counter, real time unslewed, LLR-PORT-HOST-701) and the
       readings' truncation */
    UT_ASSERT((azos_u64)(c1 - c0) <= (w1 - w0) + (w1 - w0) / 1000u + 2u);
    /* spinning on the real-time clock is all processor time when the host lets the thread run:
       2 ms spins, the best of up to 50 (a loaded host takes the processor away from some) */
    for (k = 0; (k < 50u) && !rate_ok; k++) {
        w0 = azos_port_host_wall_us();
        c0 = azos_port_host_cpu_us();
        do {
            w1 = azos_port_host_wall_us();
        } while (w1 - w0 < 2000u);
        c1 = azos_port_host_cpu_us();
        rate_ok = (azos_u64)(c1 - c0) * 10u >= (w1 - w0) * 9u;
    }
    printf("    spin on real time: %u us processor time in %u us after %u tries\n",
           (unsigned)(c1 - c0), (unsigned)(w1 - w0), k);
    UT_ASSERT(rate_ok);
}

/** The execution clock reads the processor time at a release start (marked by the stack paint)
    and otherwise only once per 100 us of real time: shorter stretches count in real time, longer
    ones in processor time, so a wait is not execution time and busy work is, to within
    AZOS_PORT_HOST_EXEC_ERR_US. */
/* @verifies LLR-PORT-HOST-002 LLR-PORT-HOST-708 LLR-PORT-HOST-710 HLR-AZOS-071 */
static void host_port_exec_clock(void)
{
    azos_port_host_t h;
    azos_port_t p;
    azos_u32 a;
    azos_u32 b;
    azos_u32 c0;
    azos_u32 c1;
    azos_u64 w0;
    azos_u64 cpu_at;
    azos_port_host_init(&h, &p);
    UT_ASSERT(h.exec_cpu_wall_us == 0u);
    a = p.exec_clock_us(p.ctx);                       /* first use: processor time read */
    UT_ASSERT(h.exec_cpu_wall_us != 0u);
    UT_EQ(a, 0);
    /* back-to-back readings within 100 us: real time, no processor-time reading */
    cpu_at = h.exec_cpu_wall_us;
    w0 = azos_port_host_wall_us();
    b = p.exec_clock_us(p.ctx);
    if (azos_port_host_wall_us() - cpu_at < AZOS_PORT_HOST_CPU_READ_US) {
        UT_EQ(h.exec_cpu_wall_us, cpu_at);
        UT_EQ(b - a, h.exec_wall_us - cpu_at);
    }
    UT_ASSERT((azos_u64)(b - a) <= azos_port_host_wall_us() - cpu_at);
    /* a 20 ms wait: processor time read, next to nothing added: no more than the processor time
       the thread used meanwhile (on a loaded virtual machine that can be a millisecond) */
    c0 = azos_port_host_cpu_us();
    a = p.exec_clock_us(p.ctx);
    azos_port_host_wait(20000u);
    b = p.exec_clock_us(p.ctx);
    c1 = azos_port_host_cpu_us();
    UT_ASSERT(h.exec_cpu_wall_us > w0);
    printf("    20 ms wait: %u us of execution time, %u us of processor time\n", (unsigned)(b - a),
           (unsigned)(c1 - c0));
    UT_ASSERT(b - a <= (c1 - c0) + AZOS_PORT_HOST_EXEC_ERR_US);
    /* a release start, marked by the stack paint as the kernel does before reading the start
       time, reads the processor time at once, without waiting for 100 us to pass */
    p.stack_paint(p.ctx, 0u);
    UT_EQ(h.exec_start, AZOS_TRUE);
    (void)p.exec_clock_us(p.ctx);
    UT_EQ(h.exec_start, AZOS_FALSE);
    cpu_at = h.exec_cpu_wall_us;
    while (azos_port_host_wall_us() == cpu_at) {
        /* the next microsecond */
    }
    p.stack_paint(p.ctx, 0u);
    w0 = azos_port_host_wall_us();
    a = p.exec_clock_us(p.ctx);
    UT_ASSERT(h.exec_cpu_wall_us > cpu_at);
    /* 3 ms of busy work from there: counted in full to within the clock's error bound, never
       more than the real time */
    azos_port_host_burn(3000u);
    b = p.exec_clock_us(p.ctx);
    printf("    3 ms busy: %u us of execution time in %u us\n", (unsigned)(b - a),
           (unsigned)(azos_port_host_wall_us() - w0));
    UT_ASSERT(b - a >= 3000u - AZOS_PORT_HOST_EXEC_ERR_US);
    UT_ASSERT((azos_u64)(b - a) <= h.exec_wall_us - w0);
}

static azos_port_host_t h_rt;
static azos_u32 h_wait_us;
static azos_u32 h_burn_us;
static void h_hog(void)
{
    if (h_burn_us != 0u) {
        azos_port_host_burn(h_burn_us);
    }
    if (h_wait_us != 0u) {
        azos_port_host_wait(h_wait_us);
    }
}

/* The most processor time the test's thread used in one tick of the last h_minor, measured by
   the test around each tick: a release is part of a tick, so its execution time cannot be more.
   On a virtual machine (WSL 2) that processor time includes the time the host took the virtual
   processor away; under load it charged a release that slept 20 or 60 ms with 400 to 1000 us
   (os-timing.md sections 6 and 7). */
static azos_u32 h_tick_cpu_us;

/* Run one minor frame on the host port; in real time each tick is released just before it.
   Returns the ticks that ended, in real time, later than the frame deadline after their release
   (a loaded host can hold the thread that long): only those can have missed the deadline. */
static unsigned h_minor(azos_bool realtime)
{
    unsigned i;
    unsigned late = 0;
    h_tick_cpu_us = 0u;
    for (i = 0; i < AZOS_TICKS_PER_MINOR; i++) {
        azos_u32 c0;
        azos_u32 used;
        h_rt.now_tick++;
        h_rt.release_us = realtime ? azos_port_host_wall_us() : 0u;
        c0 = azos_port_host_cpu_us();
        azos_tick(&o_os);
        used = azos_port_host_cpu_us() - c0;
        if (used > h_tick_cpu_us) {
            h_tick_cpu_us = used;
        }
        if (realtime && (azos_port_host_wall_us() - h_rt.release_us > AZOS_PORT_HOST_DEADLINE_US)) {
            late++;
        }
    }
    return late;
}

/* Process a's release in the last h_minor (one per minor frame): its execution time is
   processor time, never more than the tick's (to within the clock's error bound), so a wait in
   real time is not counted; and it is a budget overrun exactly when it is above the budget. On a
   quiet host a wait is charged some 10 to 100 us, far below the 300 us budget, so no overrun
   follows; when the host took the processor for longer inside the tick, the overrun is correct
   and the test says so instead of failing. Returns the overruns the release added. */
static azos_u32 h_release_checked(const char *what, azos_u32 overruns_before)
{
    azos_u32 last = o_os.proc[0].last_us;
    azos_u32 budget = o_procs[0].budget_us;
    azos_u32 added = o_os.proc[0].overruns - overruns_before;
    printf("    process a %s: execution time %u us (budget %u us), %u us of processor time in the tick\n",
           what, (unsigned)last, (unsigned)budget, (unsigned)h_tick_cpu_us);
    UT_ASSERT(last <= h_tick_cpu_us + AZOS_PORT_HOST_EXEC_ERR_US);
    UT_EQ(added, (last > budget) ? 1u : 0u);
    if ((last > budget) && (h_burn_us == 0u)) {
        printf("    (the host held the thread inside the tick: a correct budget overrun)\n");
    }
    return added;
}

/* Whether the event log holds a missed deadline with at least this tick age. */
static azos_bool h_deadline_logged(azos_u32 age_us)
{
    azos_log_entry_t e;
    azos_u32 k;
    azos_bool found = AZOS_FALSE;
    for (k = 0; !found && (azos_log_read(&o_os, k, &e) == AZOS_OK); k++) {
        found = (e.code == AZOS_FLT_DEADLINE) && (e.error == AZOS_ERR_FRAME_OVERRUN) &&
                (e.detail >= age_us);
    }
    return found;
}

/** The kernel on the host port: a process that waits for real time is charged its processor
    time, not the wait, and so stays within its budget (unless the host holds the thread inside
    the tick, which the test measures); the frame deadline catches a wait longer than 50 ms, but
    only when the backplane runs in real time; a process that keeps the processor busy beyond its
    budget is still an overrun, measured to within the clock's error bound. The port's stack services are used too: the stack paint
    marks each release start for the execution clock. */
/* @verifies LLR-PORT-HOST-002 LLR-PORT-HOST-704 LLR-PORT-HOST-705 LLR-PORT-HOST-706 LLR-PORT-HOST-707 LLR-PORT-HOST-710 LLR-AZOS-SCH-006 LLR-AZOS-TIM-701 HLR-AZOS-070 HLR-AZOS-071 HLR-AZOS-072 HLR-AZOS-073 */
static void host_port_budget_and_deadline(void)
{
    azos_log_entry_t e;
    azos_port_t hp;
    unsigned late;
    azos_u32 misses;
    azos_u32 ov;
    fixture();
    /* the host port's clocks and stack services in the test port (the test services ignore the
       context) */
    azos_port_host_init(&h_rt, &hp);
    o_port.ctx = hp.ctx;
    o_port.exec_clock_us = hp.exec_clock_us;
    o_port.stack_paint = hp.stack_paint;
    o_port.stack_used = hp.stack_used;
    o_port.tick_age_us = hp.tick_age_us;
    o_port.deadline_us = hp.deadline_us;
    start();
    o_hook[0] = h_hog;
    /* 20 ms of real time in process a, not in real time: not execution time, no deadline */
    h_burn_us = 0u;
    h_wait_us = 20000u;
    (void)h_minor(AZOS_FALSE);
    ov = h_release_checked("waited 20 ms", 0u);
    UT_EQ(o_os.deadline_misses, 0);
    /* the same in real time: within the 50 ms frame deadline (unless the host held the thread
       past it: a tick that ended within the deadline cannot have missed it) */
    late = h_minor(AZOS_TRUE);
    printf("    process a waited 20 ms in real time: %u missed deadline(s), %u tick(s) late\n",
           (unsigned)o_os.deadline_misses, late);
    ov += h_release_checked("waited 20 ms in real time", ov);
    UT_ASSERT(o_os.deadline_misses <= late);
    misses = o_os.deadline_misses;
    /* 60 ms in real time: deadline missed, still not execution time */
    h_wait_us = 60000u;
    late = h_minor(AZOS_TRUE);
    printf("    process a waited 60 ms in real time: %u missed deadline(s), %u tick(s) late\n",
           (unsigned)(o_os.deadline_misses - misses), late);
    ov += h_release_checked("waited 60 ms in real time", ov);
    UT_ASSERT(o_os.deadline_misses >= misses + 1u);
    UT_ASSERT(o_os.deadline_misses <= misses + late);
    UT_ASSERT(h_deadline_logged(60000u));
    misses = o_os.deadline_misses;
    /* 3 ms of processor time against a 300 us budget: an overrun, real time or not, measured to
       within the clock's error bound */
    h_wait_us = 0u;
    h_burn_us = 3000u;
    (void)h_minor(AZOS_FALSE);
    UT_EQ(h_release_checked("burned 3 ms", ov), 1);
    UT_EQ(azos_log_read(&o_os, 0, &e), AZOS_OK);
    UT_EQ(e.code, AZOS_FLT_BUDGET);
    UT_EQ(e.error, AZOS_ERR_BUDGET);
    UT_EQ(e.process, 0);
    UT_EQ(e.detail, o_os.proc[0].last_us);
    UT_ASSERT(e.detail >= 3000u - AZOS_PORT_HOST_EXEC_ERR_US);  /* less the clock's error bound */
    UT_EQ(o_os.deadline_misses, misses);
    o_hook[0] = NULL;
}

static azos_u32 h_deep(azos_port_t *p)
{
    volatile azos_u8 buf[600];
    unsigned i;
    for (i = 0; i < sizeof(buf); i++) {
        buf[i] = (azos_u8)i;
    }
    return p->stack_used(p->ctx) + buf[5];
}

/* @verifies LLR-PORT-HOST-408 LLR-PORT-HOST-409 LLR-PORT-HOST-413 LLR-PORT-HOST-414 LLR-PORT-HOST-415 LLR-PORT-HOST-416 LLR-PORT-HOST-417 LLR-PORT-HOST-418 LLR-PORT-HOST-419 HLR-AZOS-052 */
static void host_port_stack_nvm_clocks_traps(void)
{
    azos_port_host_t h;
    azos_port_t p;
    azos_u8 mem[64];
    azos_u8 out[4] = { 0 };
    azos_bool dirty = false;
    azos_u32 used;
    azos_port_host_init(&h, &p);
    /* Stack: painted window, use measured from the top. */
    UT_EQ(p.stack_used(p.ctx), 0);
    p.stack_paint(p.ctx, 4096u + 3u);
    UT_EQ(h.stack_window, 4096); UT_ASSERT(h.stack_top != 0u);
    used = h_deep(&p) - 5u;
    UT_ASSERT(used >= AZOS_PORT_HOST_STACK_MARGIN);
    UT_ASSERT(used <= 4096u + AZOS_PORT_HOST_STACK_MARGIN);
    p.stack_paint(p.ctx, 0u);
    UT_EQ(h.stack_window, AZOS_PORT_HOST_STACK_WINDOW);
    p.stack_paint(p.ctx, AZOS_PORT_HOST_STACK_WINDOW + 4u);
    UT_EQ(h.stack_window, AZOS_PORT_HOST_STACK_WINDOW);
    /* The area is painted and scanned two words at a time, four double words in each step: every
       word of it holds the pattern, for an even and an odd number of words, more and fewer than
       a step; and a word changed anywhere in it (alone at the bottom, the lower or the upper word
       of a double word, in any double word of a step, in those left above the steps) is found:
       the use is the distance from the top to it, plus the margin, also with a second changed
       word above it. Untouched, the use is the margin. */
    {
        static const azos_u32 sizes[] = { 4096u, 4092u, 72u, 68u, 44u, 32u, 12u, 8u, 4u };
        unsigned si;
        for (si = 0; si < UT_COUNT(sizes); si++) {
            const azos_u32 size = sizes[si];
            azos_u32 off, wrong = 0u, unpainted = 0u;
            azos_uptr a;
            p.stack_paint(p.ctx, size);
            UT_EQ(h.stack_window, size);
            UT_EQ(h.stack_top % AZOS_PORT_HOST_STACK_PAIR_BYTES, 0);
            for (a = h.stack_top - size; a < h.stack_top; a += AZOS_PORT_HOST_STACK_WORD) {
                unpainted += (*(const volatile azos_u32 *)a != AZOS_PORT_HOST_STACK_PATTERN) ? 1u : 0u;
            }
            UT_EQ(unpainted, 0);
            UT_EQ(p.stack_used(p.ctx), AZOS_PORT_HOST_STACK_MARGIN);
            for (off = AZOS_PORT_HOST_STACK_WORD; off <= size; off += AZOS_PORT_HOST_STACK_WORD) {
                p.stack_paint(p.ctx, size);
                *(volatile azos_u32 *)(h.stack_top - off) = 0u;
                wrong += (p.stack_used(p.ctx) != off + AZOS_PORT_HOST_STACK_MARGIN) ? 1u : 0u;
                *(volatile azos_u32 *)(h.stack_top - AZOS_PORT_HOST_STACK_WORD) = ~AZOS_PORT_HOST_STACK_PATTERN;
                wrong += (p.stack_used(p.ctx) != off + AZOS_PORT_HOST_STACK_MARGIN) ? 1u : 0u;
            }
            UT_EQ(wrong, 0);
        }
    }
    /* NVM window. */
    memset(mem, 0, sizeof(mem));
    azos_port_host_attach_nvm(&h, NULL, mem, sizeof(mem), &dirty);
    UT_ASSERT(p.nvm_read == NULL);
    azos_port_host_attach_nvm(&h, &p, mem, sizeof(mem), &dirty);
    UT_ASSERT(p.nvm_read != NULL && p.nvm_write != NULL); UT_EQ(p.nvm_bytes, 64);
    UT_EQ(p.nvm_write(p.ctx, 60, "WXYZ", 4), true);
    UT_EQ(dirty, true); UT_EQ(h.nvm_writes, 1); UT_EQ(mem[63], 'Z');
    UT_EQ(p.nvm_write(p.ctx, 61, "WXYZ", 4), false);
    UT_EQ(p.nvm_write(p.ctx, 0, NULL, 4), false);
    UT_EQ(p.nvm_read(p.ctx, 60, out, 4), true); UT_EQ(out[0], 'W');
    UT_EQ(p.nvm_read(p.ctx, 65, out, 0), false);
    UT_EQ(p.nvm_read(p.ctx, 0, NULL, 1), false);
    UT_EQ(h.nvm_writes, 1);
    azos_port_host_attach_nvm(&h, &p, NULL, 64, NULL);
    UT_ASSERT(p.nvm_read == NULL && p.nvm_write == NULL); UT_EQ(p.nvm_bytes, 0);
    /* Reference clock and watchdog view from the backplane tick. */
    h.now_tick = 8;
    UT_ASSERT(p.ref_clock_us(p.ctx) == 8u * AZOS_PORT_HOST_TICK_US);
    UT_EQ(p.wdg_age_us(p.ctx), 0);                               /* never serviced */
    p.wdg_kick(p.ctx);
    h.now_tick = 12;
    UT_EQ(p.wdg_age_us(p.ctx), 4u * AZOS_PORT_HOST_TICK_US);
    h.now_tick = 0xFFFFFFFFFFu;
    UT_EQ(p.wdg_age_us(p.ctx), AZOS_U32_MAX);
    /* Traps. */
    azos_port_host_trap(&h);
    azos_port_host_trap(&h);
    azos_port_host_trap(NULL);
    UT_EQ(p.trap_count(p.ctx), 2);
}

void suite_azos_os(void);
void suite_azos_os(void)
{
    static const ut_case_t cases[] = {
        { "types have their sizes", types_have_their_sizes },
        { "byte-order helpers", byte_order_helpers },
        { "schedule configuration checked", schedule_config_checked },
        { "schedule changes at a major frame", schedule_change_at_major_frame },
        { "region configuration checked", region_config_checked },
        { "region access rules", region_access_rules },
        { "MPU follows the partition; memory faults reported",
          mpu_follows_partition_and_faults_are_reported },
        { "port services check buffers", port_services_check_buffers },
        { "stack use measured and checked", stack_use_measured_and_checked },
        { "partition time measured", partition_time_measured },
        { "identification", identification },
        { "fault record says where", fault_record_says_where },
        { "fault record encoding", fault_record_encoding },
        { "fault logged once while active", fault_logged_once_while_active },
        { "full log overwrites the oldest and reports it",
          full_log_overwrites_oldest_and_reports_it },
        { "full active table is a fault", full_active_table_is_a_fault },
        { "catalogue and unknown codes", catalogue_and_unknown_codes },
        { "health-monitor errors reach the fault log", health_monitor_errors_reach_the_fault_log },
        { "fault log kept in NVM", fault_log_kept_in_nvm },
        { "NVM errors, flush and erase", nvm_errors_flush_and_erase },
        { "CBIT table and rotation", cbit_table_and_rotation },
        { "CBIT RAM finds a stuck bit", cbit_ram_finds_a_stuck_bit },
        { "CBIT code and configuration find changes", cbit_code_and_config_find_changes },
        { "CBIT CPU known answers and injection", cbit_cpu_known_answers_and_injection },
        { "CBIT timer finds a stalled clock", cbit_timer_finds_a_stalled_clock },
        { "CBIT watchdog window", cbit_watchdog_window },
        { "CBIT stack budget and guards", cbit_stack_budget_and_guards },
        { "CBIT trap counter", cbit_trap_counter },
        { "host port services", host_port_services },
        { "host port: processor time and real time", host_port_cpu_clock },
        { "host port: execution clock", host_port_exec_clock },
        { "host port: budget on processor time, deadline in real time", host_port_budget_and_deadline },
        { "host port stack, NVM, clocks and traps", host_port_stack_nvm_clocks_traps },
    };
    (void)ut_run("AZOS OS services", cases, UT_COUNT(cases));
}
