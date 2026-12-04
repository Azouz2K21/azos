/**
 * @file test_azos.c
 * @brief Requirements-based tests of the AZOS kernel.
 */
#include <string.h>

#include "azos/azos.h"
#include "ut.h"

/* ---- Time base of the build (azos_limits.h) --------------------------------------------- */

/** Every minor frame of the major frame. */
#define ALL_MINORS ((uint16_t)((1u << AZOS_MINORS_PER_MAJOR) - 1u))
/** Even minor frames. */
#define EVEN_MINORS ((uint16_t)(0x5555u & ALL_MINORS))
/** Even minor frames in one major frame. */
#define EVEN_PER_MAJOR ((AZOS_MINORS_PER_MAJOR + 1u) / 2u)

/* ---- Test port ------------------------------------------------------------------------- */

static uint32_t g_now;
static uint32_t g_kicks;
static int g_resets;
static azos_error_t g_reset_cause;

static uint32_t t_clock(void *ctx) { (void)ctx; return g_now; }
static void t_kick(void *ctx) { (void)ctx; g_kicks++; }
static void t_reset(void *ctx, azos_error_t c) { (void)ctx; g_resets++; g_reset_cause = c; }

static const azos_port_t g_port = { .exec_clock_us = t_clock, .wdg_kick = t_kick,
                                    .module_reset = t_reset };

/* ---- Test application ------------------------------------------------------------------- */

#define TRACE_LEN 256
static char g_trace[TRACE_LEN];
static unsigned g_trace_n;
static uint32_t g_cost[8];
static int g_init_cold[4];
static int g_init_warm[4];
static azos_t g_os;

static void trace_add(char c)
{
    if (g_trace_n < (TRACE_LEN - 1u)) {
        g_trace[g_trace_n++] = c;
        g_trace[g_trace_n] = '\0';
    }
}

static void proc_a(void *arg) { (void)arg; trace_add('a'); g_now += g_cost[0]; }
static void proc_b(void *arg) { (void)arg; trace_add('b'); g_now += g_cost[1]; }
static void proc_c(void *arg) { (void)arg; trace_add('c'); g_now += g_cost[2]; }
static void proc_d(void *arg) { (void)arg; trace_add('d'); g_now += g_cost[3]; }

static void part_init(void *arg, azos_start_t s)
{
    int idx = (int)(intptr_t)arg;
    if (s == AZOS_START_COLD) { g_init_cold[idx]++; } else { g_init_warm[idx]++; }
}

static const azos_hm_rule_t g_module_hm[AZOS_ERR_COUNT] = {
    { AZOS_ACT_LOG, 0 }, { AZOS_ACT_LOG, 0 }, { AZOS_ACT_LOG, 0 }, { AZOS_ACT_LOG, 0 },
    { AZOS_ACT_LOG, 0 }, { AZOS_ACT_LOG, 0 }, { AZOS_ACT_LOG, 0 }, { AZOS_ACT_RESET_MODULE, 0 },
    { AZOS_ACT_RESET_MODULE, 0 }, { AZOS_ACT_LOG, 0 }, { AZOS_ACT_LOG, 0 }, { AZOS_ACT_RESET_MODULE, 0 },
};

static const azos_hm_rule_t g_p1_hm[AZOS_ERR_COUNT] = {
    { AZOS_ACT_RESTART_PARTITION, 3 }, { AZOS_ACT_LOG, 0 }, { AZOS_ACT_STOP_PARTITION, 0 },
    { AZOS_ACT_LOG, 0 }, { AZOS_ACT_LOG, 0 }, { AZOS_ACT_RESTART_PARTITION, 0 },
    { AZOS_ACT_IGNORE, 0 }, { AZOS_ACT_RESET_MODULE, 0 }, { AZOS_ACT_LOG, 0 },
    { AZOS_ACT_STOP_PARTITION, 0 }, { AZOS_ACT_RESTART_PARTITION, 0 }, { AZOS_ACT_LOG, 0 },
};

static azos_partition_cfg_t g_parts[2];
static azos_process_cfg_t g_procs[4];
static azos_port_cfg_t g_ports[3];
static azos_slack_cfg_t g_slack[2];
static azos_config_t g_cfg;

static int g_slack_calls[2];
static bool slack0(void *arg) { (void)arg; g_slack_calls[0]++; trace_add('x'); return true; }
static bool slack1(void *arg) { (void)arg; g_slack_calls[1]++; trace_add('y'); g_now += 400u; return true; }

static int g_cb_calls;
static azos_action_t g_cb_action;
static void hm_cb(void *arg, azos_error_t e, uint8_t p, uint8_t pr, azos_action_t a, uint32_t d)
{
    (void)arg; (void)e; (void)p; (void)pr; (void)d;
    g_cb_calls++;
    g_cb_action = a;
}

/* Reset the fixture: partition 0 owns ticks 0-4, partition 1 owns ticks 5-9. */
static void fixture(void)
{
    memset(g_trace, 0, sizeof(g_trace));
    g_trace_n = 0;
    memset(g_cost, 0, sizeof(g_cost));
    memset(g_init_cold, 0, sizeof(g_init_cold));
    memset(g_init_warm, 0, sizeof(g_init_warm));
    memset(g_slack_calls, 0, sizeof(g_slack_calls));
    g_now = 0; g_kicks = 0; g_resets = 0; g_cb_calls = 0;

    g_parts[0] = (azos_partition_cfg_t){ "P0", 'A', 0x001Fu, part_init, (void *)(intptr_t)0, NULL };
    g_parts[1] = (azos_partition_cfg_t){ "P1", 'C', 0x03E0u, part_init, (void *)(intptr_t)1, g_p1_hm };

    /* a: every minor frame, tick 0. b: even minor frames, tick 1. c: minor 3, every 2nd
       major frame with phase 1, tick 5. d: every minor frame, tick 6, partition 1. */
    g_procs[0] = (azos_process_cfg_t){ "a", 0, proc_a, NULL, ALL_MINORS, 0, 1, 0, 300, true, 0 };
    g_procs[1] = (azos_process_cfg_t){ "b", 0, proc_b, NULL, EVEN_MINORS, 1, 1, 0, 300, false, 0 };
    g_procs[2] = (azos_process_cfg_t){ "c", 1, proc_c, NULL, 0x0008u, 5, 2, 1, 300, false, 0 };
    g_procs[3] = (azos_process_cfg_t){ "d", 1, proc_d, NULL, ALL_MINORS, 6, 1, 0, 300, false, 0 };

    g_ports[0] = (azos_port_cfg_t){ "s01", AZOS_PORT_SAMPLING, 0, 1, 8, 0, 5000 };
    g_ports[1] = (azos_port_cfg_t){ "q10", AZOS_PORT_QUEUING, 1, 0, 4, 3, 0 };
    g_ports[2] = (azos_port_cfg_t){ "s10", AZOS_PORT_SAMPLING, 1, 0, 4, 0, 1000 };

    g_slack[0] = (azos_slack_cfg_t){ "x", 0, slack0, NULL };
    g_slack[1] = (azos_slack_cfg_t){ "y", 1, slack1, NULL };

    memset(&g_cfg, 0, sizeof(g_cfg));
    g_cfg.partitions = g_parts; g_cfg.n_partitions = 2;
    g_cfg.processes = g_procs; g_cfg.n_processes = 4;
    g_cfg.ports = g_ports; g_cfg.n_ports = 3;
    g_cfg.module_hm = g_module_hm;
    g_cfg.hm_callback = hm_cb;
    g_cfg.format = AZOS_CONFIG_FORMAT;
}

static void start(void)
{
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_OK);
    UT_EQ(azos_start(&g_os), AZOS_OK);
}

static void run_ticks(unsigned n)
{
    unsigned i;
    for (i = 0; i < n; i++) {
        azos_tick(&g_os);
    }
}

/* Processes that run as a given partition, to call port services from inside it. */
static uint8_t g_io_port;
static azos_status_t g_io_status;
static uint8_t g_io_buf[16];
static uint16_t g_io_len;
static uint32_t g_io_age;
static void io_write(void *arg) { (void)arg; g_io_status = azos_sampling_write(&g_os, g_io_port, "ABCDEFGH", g_io_len); }
static void io_read(void *arg) { (void)arg; g_io_status = azos_sampling_read(&g_os, g_io_port, g_io_buf, sizeof(g_io_buf), &g_io_len, &g_io_age); }

/* ---- Cases ----------------------------------------------------------------------------- */

/* @verifies LLR-AZOS-CFG-001 LLR-AZOS-CFG-002 LLR-AZOS-CFG-011 LLR-AZOS-STA-003 HLR-AZOS-001 */
static void init_checks_arguments(void)
{
    azos_port_t bad = g_port;
    fixture();
    UT_EQ(azos_init(NULL, &g_cfg, &g_port), AZOS_E_PARAM);
    UT_EQ(azos_init(&g_os, NULL, &g_port), AZOS_E_PARAM);
    UT_EQ(azos_init(&g_os, &g_cfg, NULL), AZOS_E_PARAM);
    bad.wdg_kick = NULL;
    UT_EQ(azos_init(&g_os, &g_cfg, &bad), AZOS_E_PARAM);
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_OK);
    UT_EQ(azos_state(&g_os), AZOS_STATE_READY);
    UT_EQ(azos_partition_mode(&g_os, 0), AZOS_PART_IDLE);
    UT_EQ(azos_state(NULL), AZOS_STATE_UNINIT);
}

/* @verifies LLR-AZOS-CFG-003 LLR-AZOS-CFG-004 LLR-AZOS-CFG-005 LLR-AZOS-CFG-006 LLR-AZOS-CFG-007 HLR-AZOS-001 HLR-AZOS-005 */
static void config_rejects_bad_schedule(void)
{
    fixture(); g_parts[1].window_mask = 0x0030u;                 /* overlaps P0 at tick 4 */
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    UT_EQ(azos_state(&g_os), AZOS_STATE_UNINIT);
    fixture(); g_parts[0].dal = 'F';
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    fixture(); g_parts[0].window_mask = 0x0400u;                 /* tick 10 does not exist */
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    fixture(); g_cfg.n_partitions = 0;
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    fixture(); g_procs[1].tick = 5;                              /* P1's window */
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    fixture(); g_procs[1].tick = 0; g_procs[1].budget_us = AZOS_TICK_US - 299u; /* sum > tick */
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    fixture(); g_procs[2].major_phase = 2;
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    fixture(); g_procs[2].major_period = 0;
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    fixture(); g_procs[0].minor_mask = 0;
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    fixture(); g_procs[0].minor_mask = (uint16_t)(1u << AZOS_MINORS_PER_MAJOR);
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    fixture(); g_procs[0].entry = NULL;
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    fixture(); g_procs[0].budget_us = 0;
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    fixture(); g_procs[0].partition = 2;
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    fixture(); g_procs[0].tick = 10;
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
}

/* @verifies LLR-AZOS-CFG-008 LLR-AZOS-CFG-009 LLR-AZOS-CFG-010 LLR-AZOS-HM-001 HLR-AZOS-001 */
static void config_rejects_bad_tables(void)
{
    static const azos_hm_rule_t bad_module[AZOS_ERR_COUNT] = { { AZOS_ACT_STOP_PARTITION, 0 } };
    static azos_hm_rule_t bad_action[AZOS_ERR_COUNT];
    fixture(); g_ports[0].msg_size = 0;
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    fixture(); g_ports[1].depth = 0;
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    fixture(); g_ports[0].refresh_us = 0;
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    fixture(); g_ports[0].dst_partition = 5;
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    fixture(); g_ports[0].kind = (azos_port_kind_t)7;
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    fixture(); g_ports[1].depth = 5000;                           /* larger than the pool */
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    fixture(); g_cfg.module_hm = NULL;
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    fixture(); g_cfg.module_hm = bad_module;
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    fixture(); bad_action[0].action = (azos_action_t)9; g_parts[0].hm = bad_action;
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    fixture(); g_cfg.slack = g_slack; g_cfg.n_slack = 2; g_slack[1].step = NULL;
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    fixture(); g_cfg.slack = g_slack; g_cfg.n_slack = 2; g_slack[0].partition = 9;
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
    fixture(); g_cfg.slack = NULL; g_cfg.n_slack = 1;
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_E_CONFIG);
}

/* @verifies LLR-AZOS-SCH-001 LLR-AZOS-SCH-002 LLR-AZOS-PAR-001 HLR-AZOS-008 */
static void start_cold_starts_partitions(void)
{
    fixture();
    UT_EQ(azos_start(NULL), AZOS_E_PARAM);
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_OK);
    UT_EQ(azos_start(&g_os), AZOS_OK);
    UT_EQ(azos_start(&g_os), AZOS_E_STATE);
    UT_EQ(g_init_cold[0], 1);
    UT_EQ(g_init_cold[1], 1);
    UT_EQ(g_init_warm[0], 0);
    UT_EQ(azos_partition_mode(&g_os, 0), AZOS_PART_NORMAL);
    UT_EQ(azos_partition_mode(&g_os, 1), AZOS_PART_NORMAL);
    UT_EQ(azos_state(&g_os), AZOS_STATE_RUNNING);
    UT_EQ(azos_minor_index(&g_os), 0);
    UT_EQ(azos_tick_index(&g_os), 0);
}

/* @verifies LLR-AZOS-SCH-003 LLR-AZOS-SCH-007 LLR-AZOS-SCH-008 LLR-AZOS-SCH-009 LLR-AZOS-TIM-001 LLR-AZOS-TIM-003 LLR-AZOS-TIM-004 HLR-AZOS-003 HLR-AZOS-005 */
static void releases_follow_schedule_table(void)
{
    fixture();
    start();
    run_ticks(AZOS_TICKS_PER_MINOR * 2u);
    /* Minor 0: a (t0), b (t1), d (t6). Minor 1: a, d. */
    UT_ASSERT(strcmp(g_trace, "abdad") == 0);
    UT_EQ(azos_minor_index(&g_os), 2);
    UT_EQ(azos_tick_index(&g_os), 0);
    /* No dispatch before start or after halt. */
    fixture();
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_OK);
    azos_tick(&g_os);
    UT_EQ(g_trace_n, 0);
    UT_EQ(g_os.pending, 0);
}

/* @verifies LLR-AZOS-SCH-004 LLR-AZOS-TIM-005 LLR-AZOS-TIM-007 HLR-AZOS-004 */
static void multirate_major_period(void)
{
    unsigned m;
    azos_process_stats_t s;
    fixture();
    start();
    for (m = 0; m < 4u; m++) {
        run_ticks(AZOS_TICKS_PER_MINOR * AZOS_MINORS_PER_MAJOR);
    }
    UT_EQ(azos_major_count(&g_os), 4);
    UT_EQ(azos_process_stats(&g_os, 2, &s), AZOS_OK);
    UT_EQ(s.releases, 2);                 /* majors 1 and 3 */
    UT_EQ(azos_process_stats(&g_os, 1, &s), AZOS_OK);
    UT_EQ(s.releases, 4 * EVEN_PER_MAJOR); /* even minor frames of 4 major frames */
    UT_EQ(azos_process_stats(&g_os, 9, &s), AZOS_E_PARAM);
}

/* @verifies LLR-AZOS-SCH-006 LLR-AZOS-STA-001 LLR-AZOS-HM-002 LLR-AZOS-HM-003 LLR-AZOS-HM-004 LLR-AZOS-HM-006 LLR-AZOS-PAR-002 LLR-AZOS-PAR-003 HLR-AZOS-006 HLR-AZOS-012 */
static void budget_overrun_escalates_to_restart(void)
{
    azos_process_stats_t s;
    fixture();
    start();
    g_cost[3] = 450;                      /* d: budget 300 */
    run_ticks(AZOS_TICKS_PER_MINOR * 2u); /* two overruns: logged only (threshold 3) */
    UT_EQ(g_init_warm[1], 0);
    UT_EQ(azos_process_stats(&g_os, 3, &s), AZOS_OK);
    UT_EQ(s.overruns, 2);
    UT_EQ(s.last_us, 450);
    UT_EQ(s.max_us, 450);
    UT_EQ(g_cb_action, AZOS_ACT_LOG);
    run_ticks(AZOS_TICKS_PER_MINOR);      /* third: restart */
    UT_EQ(g_init_warm[1], 1);
    UT_EQ(g_cb_action, AZOS_ACT_RESTART_PARTITION);
    UT_EQ(g_os.part[1].restarts, 1);
    UT_EQ(g_os.part[1].err_count[AZOS_ERR_BUDGET], 0);
    UT_EQ(azos_partition_mode(&g_os, 1), AZOS_PART_NORMAL);
}

static void overrun_proc(void *arg) { (void)arg; azos_tick_isr(&g_os); }

/* @verifies LLR-AZOS-TIM-002 HLR-AZOS-007 */
static void frame_overrun_detected(void)
{
    fixture();
    g_procs[0].entry = overrun_proc;      /* the next tick "interrupts" process a */
    start();
    azos_tick(&g_os);
    UT_EQ(g_os.frame_overruns, 1);
    UT_EQ(azos_log_count(&g_os), 1);
    UT_EQ(azos_tick_index(&g_os), 2);     /* the late tick was still processed */
}

static uint32_t g_age;
static uint32_t t_age(void *ctx) { (void)ctx; return g_age; }
static azos_port_t g_port_rt;

/** The frame deadline is checked on the tick age (real time), not on the execution clock: a
    tick whose processes use no execution time at all still misses its deadline when it ends
    late, and the event log names the detection point. */
/* @verifies LLR-AZOS-TIM-701 LLR-AZOS-SCH-008 LLR-AZOS-LOG-001 HLR-AZOS-070 HLR-AZOS-013 */
static void frame_deadline_missed(void)
{
    azos_log_entry_t e;
    fixture();
    g_port_rt = g_port;
    g_port_rt.tick_age_us = t_age;
    g_port_rt.deadline_us = 0u;                /* the tick period */
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port_rt), AZOS_OK);
    UT_EQ(azos_start(&g_os), AZOS_OK);
    g_age = AZOS_TICK_US;                      /* on the deadline: in time */
    run_ticks(AZOS_TICKS_PER_MINOR);
    UT_EQ(g_os.deadline_misses, 0);
    UT_EQ(azos_log_count(&g_os), 0);
    g_age = AZOS_TICK_US + 1u;                 /* one microsecond late */
    azos_tick(&g_os);
    UT_EQ(g_os.deadline_misses, 1);
    UT_EQ(g_os.frame_overruns, 0);
    UT_EQ(azos_log_read(&g_os, 0, &e), AZOS_OK);
    UT_EQ(e.error, AZOS_ERR_FRAME_OVERRUN);
    UT_EQ(e.code, AZOS_FLT_DEADLINE);
    UT_EQ(e.detail, AZOS_TICK_US + 1u);
    UT_EQ(e.partition, AZOS_NO_PARTITION);
    UT_EQ(e.process, 0xFF);                    /* no process (AZOS_NO_PROCESS) */
    UT_EQ(azos_tick_index(&g_os), 1);          /* the late tick still advanced the time base */
    /* a port deadline replaces the tick period */
    g_port_rt.deadline_us = 50000u;
    g_age = 40000u;
    azos_tick(&g_os);
    UT_EQ(g_os.deadline_misses, 1);
    g_age = 50001u;
    azos_tick(&g_os);
    UT_EQ(g_os.deadline_misses, 2);
    UT_EQ(azos_log_count(&g_os), 2);
    /* the tick-interrupt overrun keeps its own code */
    fixture();
    g_procs[0].entry = overrun_proc;
    start();
    azos_tick(&g_os);
    UT_EQ(azos_log_read(&g_os, 0, &e), AZOS_OK);
    UT_EQ(e.code, AZOS_FLT_FRAME_OVERRUN);
    UT_EQ(g_os.deadline_misses, 0);            /* no tick age: not monitored */
}

/* @verifies LLR-AZOS-PAR-004 LLR-AZOS-PAR-005 LLR-AZOS-PAR-006 LLR-AZOS-PAR-007 LLR-AZOS-PAR-008 HLR-AZOS-008 */
static void partition_stop_and_restart(void)
{
    fixture();
    start();
    UT_EQ(azos_partition_stop(&g_os, 1), AZOS_OK);
    UT_EQ(azos_partition_mode(&g_os, 1), AZOS_PART_IDLE);
    run_ticks(AZOS_TICKS_PER_MINOR);
    UT_ASSERT(strcmp(g_trace, "ab") == 0);
    UT_EQ(azos_partition_restart(&g_os, 1), AZOS_OK);
    UT_EQ(g_init_warm[1], 1);
    UT_EQ(azos_partition_mode(&g_os, 1), AZOS_PART_NORMAL);
    UT_EQ(azos_partition_restart(&g_os, 7), AZOS_E_PARAM);
    UT_EQ(azos_partition_stop(NULL, 0), AZOS_E_PARAM);
    UT_EQ(azos_partition_mode(&g_os, 7), AZOS_PART_IDLE);
    g_os.current_partition = 0;           /* as if called from partition 0 */
    UT_EQ(azos_partition_stop(&g_os, 1), AZOS_E_ACCESS);
    UT_EQ(azos_partition_restart(&g_os, 1), AZOS_E_ACCESS);
    g_os.current_partition = AZOS_NO_PARTITION;
}

static void restart_self(void *arg) { (void)arg; trace_add('r'); (void)azos_partition_restart(&g_os, 1); }

/* @verifies LLR-AZOS-PAR-007 LLR-AZOS-PAR-003 HLR-AZOS-008 */
static void restart_requested_inside_tick_is_deferred(void)
{
    fixture();
    g_procs[3].entry = restart_self;
    start();
    run_ticks(7);                         /* through tick 6 of minor 0 */
    UT_EQ(g_init_warm[1], 1);
    UT_EQ(azos_partition_mode(&g_os, 1), AZOS_PART_NORMAL);
}

/* @verifies LLR-AZOS-PRT-001 LLR-AZOS-PRT-002 LLR-AZOS-PRT-003 LLR-AZOS-PRT-004 LLR-AZOS-PRT-005 LLR-AZOS-PRT-009 LLR-AZOS-PRT-010 LLR-AZOS-PRT-011 LLR-AZOS-PRT-012 LLR-AZOS-TIM-006 HLR-AZOS-009 */
static void sampling_port_freshness(void)
{
    fixture();
    g_procs[0].entry = io_write;          /* partition 0 writes port 0 at tick 0 */
    g_procs[3].entry = io_read;           /* partition 1 reads port 0 at tick 6 */
    g_procs[0].minor_mask = 0x0001u;      /* write only in minor 0 */
    g_procs[0].critical = false;
    g_ports[0].refresh_us = AZOS_MINOR_US;
    g_io_port = 0;
    g_io_len = 8;
    start();
    run_ticks(7);
    UT_EQ(g_io_status, AZOS_OK);
    UT_EQ(g_io_len, 8);
    UT_EQ(g_io_age, 6u * AZOS_TICK_US);
    UT_ASSERT(memcmp(g_io_buf, "ABCDEFGH", 8) == 0);
    run_ticks(AZOS_TICKS_PER_MINOR);      /* age 16 ticks > refresh of one minor frame */
    UT_EQ(g_io_status, AZOS_E_STALE);
    UT_EQ(azos_time_us(&g_os), 17u * AZOS_TICK_US);
    UT_EQ(azos_time_us(NULL), 0);
}

/* @verifies LLR-AZOS-PRT-007 LLR-AZOS-PRT-008 LLR-AZOS-PRT-011 HLR-AZOS-011 */
static void port_access_is_partitioned(void)
{
    uint8_t buf[8];
    fixture();
    g_procs[3].entry = io_write;          /* partition 1 tries to write port 0 (owned by 0) */
    g_io_port = 0;
    g_io_len = 8;
    start();
    run_ticks(7);
    UT_EQ(g_io_status, AZOS_E_ACCESS);
    UT_EQ(g_os.part[1].err_count[AZOS_ERR_ACCESS], 1);
    UT_EQ(azos_partition_mode(&g_os, 1), AZOS_PART_IDLE); /* P1 rule: STOP_PARTITION */
    UT_EQ(azos_sampling_write(NULL, 0, "x", 1), AZOS_E_PARAM);
    UT_EQ(azos_sampling_write(&g_os, 9, "x", 1), AZOS_E_PARAM);
    UT_EQ(azos_sampling_write(&g_os, 1, "x", 1), AZOS_E_PARAM);  /* queuing port */
    UT_EQ(azos_sampling_read(&g_os, 0, NULL, 8, NULL, NULL), AZOS_E_PARAM);
    g_os.current_partition = 1;
    UT_EQ(azos_sampling_read(&g_os, 2, buf, sizeof(buf), NULL, NULL), AZOS_E_ACCESS);
    g_os.current_partition = 0;
    UT_EQ(azos_sampling_read(&g_os, 2, buf, sizeof(buf), NULL, NULL), AZOS_E_EMPTY);
    g_os.current_partition = AZOS_NO_PARTITION;
}

/* @verifies LLR-AZOS-PRT-006 LLR-AZOS-PRT-013 LLR-AZOS-PRT-014 LLR-AZOS-PRT-015 LLR-AZOS-PRT-016 LLR-AZOS-PRT-017 LLR-AZOS-PRT-018 HLR-AZOS-010 */
static void queuing_port_fifo(void)
{
    uint8_t buf[8];
    uint16_t len = 0;
    fixture();
    start();
    g_os.current_partition = 1;
    UT_EQ(azos_queuing_send(&g_os, 1, "1", 1), AZOS_OK);
    UT_EQ(azos_queuing_send(&g_os, 1, "22", 2), AZOS_OK);
    UT_EQ(azos_queuing_send(&g_os, 1, "333", 3), AZOS_OK);
    UT_EQ(azos_queuing_send(&g_os, 1, "4444", 4), AZOS_E_FULL);
    UT_EQ(azos_queuing_send(&g_os, 1, "55555", 5), AZOS_E_SIZE);
    UT_EQ(azos_queuing_send(&g_os, 1, "", 0), AZOS_E_SIZE);
    UT_EQ(g_os.ports[1].overflows, 1);
    UT_EQ(azos_queuing_count(&g_os, 1), 3);
    UT_EQ(azos_queuing_count(&g_os, 0), 0);
    g_os.current_partition = 0;
    UT_EQ(azos_queuing_receive(&g_os, 1, buf, 1, &len), AZOS_OK);
    UT_EQ(len, 1); UT_EQ(buf[0], '1');
    UT_EQ(azos_queuing_receive(&g_os, 1, buf, 1, &len), AZOS_E_SIZE);   /* "22" needs 2 */
    UT_EQ(azos_queuing_receive(&g_os, 1, buf, sizeof(buf), &len), AZOS_OK);
    UT_EQ(len, 2);
    g_os.current_partition = 1;
    UT_EQ(azos_queuing_send(&g_os, 1, "6", 1), AZOS_OK);                /* wraps around */
    g_os.current_partition = 0;
    UT_EQ(azos_queuing_receive(&g_os, 1, buf, sizeof(buf), &len), AZOS_OK);
    UT_EQ(len, 3);
    UT_EQ(azos_queuing_receive(&g_os, 1, buf, sizeof(buf), &len), AZOS_OK);
    UT_EQ(buf[0], '6');
    UT_EQ(azos_queuing_receive(&g_os, 1, buf, sizeof(buf), &len), AZOS_E_EMPTY);
    g_os.current_partition = AZOS_NO_PARTITION;
}

/* @verifies LLR-AZOS-WDG-001 LLR-AZOS-WDG-002 LLR-AZOS-WDG-003 LLR-AZOS-SCH-010 HLR-AZOS-014 */
static void watchdog_needs_complete_sequence(void)
{
    azos_process_stats_t s;
    fixture();
    start();
    run_ticks(AZOS_TICKS_PER_MINOR * AZOS_MINORS_PER_MAJOR * 2u);
    UT_EQ(g_kicks, 2);
    /* Stop partition 0 in the middle of a major frame: critical process a misses releases. */
    run_ticks(AZOS_TICKS_PER_MINOR * (AZOS_MINORS_PER_MAJOR / 2u));
    UT_EQ(azos_partition_stop(&g_os, 0), AZOS_OK);
    run_ticks(AZOS_TICKS_PER_MINOR * (AZOS_MINORS_PER_MAJOR - (AZOS_MINORS_PER_MAJOR / 2u)));
    UT_EQ(g_kicks, 2);
    UT_EQ(azos_process_stats(&g_os, 0, &s), AZOS_OK);
    UT_EQ(s.missed, 1);
    UT_EQ(s.expected, AZOS_MINORS_PER_MAJOR);
}

/* @verifies LLR-AZOS-SCH-011 LLR-AZOS-SCH-012 HLR-AZOS-003 */
static void process_enable_rules(void)
{
    fixture();
    start();
    UT_EQ(azos_process_enable(&g_os, 0, false), AZOS_E_STATE);  /* critical */
    UT_EQ(azos_process_enable(&g_os, 9, false), AZOS_E_PARAM);
    UT_EQ(azos_process_enable(&g_os, 1, false), AZOS_OK);
    run_ticks(AZOS_TICKS_PER_MINOR);
    UT_ASSERT(strcmp(g_trace, "ad") == 0);
    UT_EQ(azos_process_enable(&g_os, 1, true), AZOS_OK);
}

/* @verifies LLR-AZOS-SLK-001 LLR-AZOS-SLK-002 HLR-AZOS-015 */
static void slack_runs_in_spare_time(void)
{
    fixture();
    g_cfg.slack = g_slack;
    g_cfg.n_slack = 2;
    start();
    run_ticks(1);  /* tick 0: a, then slack x and y (y costs 400 us) */
    UT_ASSERT(strcmp(g_trace, "axy") == 0);
    g_cost[0] = AZOS_SLACK_LIMIT_US + 100u; /* a now uses more than the slack limit */
    run_ticks(AZOS_TICKS_PER_MINOR);
    UT_EQ(g_slack_calls[0] + g_slack_calls[1] < 2 + 2 * (int)AZOS_TICKS_PER_MINOR, 1);
    (void)azos_partition_stop(&g_os, 1);  /* y belongs to P1 */
    g_cost[0] = 0;
    g_slack_calls[1] = 0;
    run_ticks(AZOS_TICKS_PER_MINOR);
    UT_EQ(g_slack_calls[1], 0);
}

/* @verifies LLR-AZOS-STA-002 LLR-AZOS-STA-005 HLR-AZOS-017 */
static void utilisation_is_measured(void)
{
    fixture();
    g_cost[0] = 250;                      /* a: 250 us per minor frame */
    g_cost[3] = 250;                      /* d: 250 us per minor frame */
    start();
    run_ticks(AZOS_TICKS_PER_MINOR);
    UT_EQ(azos_utilisation_pct10(&g_os, false), (500u * 1000u) / AZOS_MINOR_US); /* 500 us */
    UT_EQ(azos_utilisation_pct10(&g_os, true), (500u * 1000u) / AZOS_MINOR_US);
    UT_EQ(azos_utilisation_pct10(NULL, true), 0);
}

/* @verifies LLR-AZOS-LOG-001 LLR-AZOS-LOG-002 LLR-AZOS-LOG-003 LLR-AZOS-HM-005 LLR-AZOS-HM-007 LLR-AZOS-HM-008 LLR-AZOS-HM-009 HLR-AZOS-013 */
static void event_log_wraps(void)
{
    azos_log_entry_t e;
    unsigned i;
    fixture();
    UT_EQ(azos_init(&g_os, &g_cfg, &g_port), AZOS_OK);
    azos_hm_report(&g_os, AZOS_ERR_APPLICATION, 1);    /* not running: ignored */
    UT_EQ(azos_start(&g_os), AZOS_OK);
    for (i = 0; i < AZOS_LOG_DEPTH + 5u; i++) {
        azos_hm_report(&g_os, AZOS_ERR_APPLICATION, i);
    }
    azos_hm_report(&g_os, AZOS_ERR_COUNT, 0);          /* invalid class: ignored */
    UT_EQ(azos_log_count(&g_os), AZOS_LOG_DEPTH + 5u);
    UT_EQ(azos_log_read(&g_os, 0, &e), AZOS_OK);
    UT_EQ(e.detail, AZOS_LOG_DEPTH + 4u);
    UT_EQ(e.partition, AZOS_NO_PARTITION);
    UT_EQ(e.error, AZOS_ERR_APPLICATION);
    UT_EQ(azos_log_read(&g_os, AZOS_LOG_DEPTH - 1u, &e), AZOS_OK);
    UT_EQ(e.detail, 5);
    UT_EQ(azos_log_read(&g_os, AZOS_LOG_DEPTH, &e), AZOS_E_PARAM);
    UT_EQ(azos_log_read(NULL, 0, &e), AZOS_E_PARAM);
    UT_EQ(g_cb_calls, (int)(AZOS_LOG_DEPTH + 5u));
    UT_EQ(azos_log_count(NULL), 0);
}

/* @verifies LLR-AZOS-HM-006 HLR-AZOS-012 */
static void hardware_error_resets_module(void)
{
    fixture();
    start();
    azos_hm_report(&g_os, AZOS_ERR_HARDWARE, 42);
    UT_EQ(azos_state(&g_os), AZOS_STATE_HALTED);
    UT_EQ(g_resets, 1);
    UT_EQ(g_reset_cause, AZOS_ERR_HARDWARE);
    run_ticks(5);
    UT_EQ(g_trace_n, 0);
}

/* @verifies LLR-AZOS-INT-001 LLR-AZOS-INT-002 HLR-AZOS-016 */
static void crc32_known_answer(void)
{
    uint32_t c;
    UT_EQ(azos_crc32(0u, "123456789", 9), 0xCBF43926u);
    c = azos_crc32(0u, "1234", 4);
    UT_EQ(azos_crc32(c, "56789", 5), 0xCBF43926u);
    UT_EQ(azos_crc32(7u, NULL, 4), 7u);
    UT_EQ(azos_crc32(7u, "x", 0), 7u);
}

typedef struct { uint32_t mem[64]; uint32_t stuck_index; uint32_t stuck_mask; bool stuck_one; } fake_ram_t;
static uint32_t ram_read(void *ctx, uint32_t i)
{
    fake_ram_t *r = (fake_ram_t *)ctx;
    uint32_t v = r->mem[i];
    if (i == r->stuck_index) { v = r->stuck_one ? (v | r->stuck_mask) : (v & ~r->stuck_mask); }
    return v;
}
static void ram_write(void *ctx, uint32_t i, uint32_t v) { ((fake_ram_t *)ctx)->mem[i] = v; }

/* @verifies LLR-AZOS-INT-003 LLR-AZOS-INT-004 LLR-AZOS-INT-005 LLR-AZOS-INT-006 HLR-AZOS-016 */
static void ram_test_finds_stuck_bits(void)
{
    static fake_ram_t r;
    azos_mem_access_t m = { ram_read, ram_write, &r };
    memset(&r, 0, sizeof(r));
    r.stuck_index = 999u;
    UT_EQ(azos_ram_test(&m, 64), -1);
    r.stuck_index = 17u; r.stuck_mask = 0x00010000u; r.stuck_one = true;
    UT_EQ(azos_ram_test(&m, 64), 17);
    r.stuck_index = 40u; r.stuck_mask = 0x80000000u; r.stuck_one = false;
    UT_EQ(azos_ram_test(&m, 64), 40);
    UT_EQ(azos_ram_test(NULL, 64), -2);
    UT_EQ(azos_ram_test(&m, 0), -2);
}

/* @verifies LLR-AZOS-INT-007 LLR-AZOS-INT-008 LLR-AZOS-INT-009 HLR-AZOS-016 */
static void config_corruption_detected(void)
{
    fixture();
    start();
    UT_EQ(azos_config_check(&g_os), true);
    g_procs[1].budget_us = 299;           /* table altered after start */
    UT_EQ(azos_config_check(&g_os), false);
    UT_EQ(azos_state(&g_os), AZOS_STATE_HALTED);  /* module rule: RESET_MODULE */
    UT_EQ(g_reset_cause, AZOS_ERR_CONFIG_CRC);
    UT_EQ(azos_config_check(NULL), false);
}

/* @verifies LLR-AZOS-TIM-008 LLR-AZOS-TIM-009 LLR-AZOS-SCH-005 LLR-AZOS-SCH-013 HLR-AZOS-002 */
static void time_queries_and_current_partition(void)
{
    fixture();
    start();
    UT_EQ(azos_current_partition(&g_os), AZOS_NO_PARTITION);
    UT_EQ(azos_current_partition(NULL), AZOS_NO_PARTITION);
    run_ticks(23);
    UT_EQ(azos_minor_index(&g_os), 2u % AZOS_MINORS_PER_MAJOR);
    UT_EQ(azos_tick_index(&g_os), 3);
    UT_EQ(azos_minor_index(NULL), 0);
    UT_EQ(azos_tick_index(NULL), 0);
    UT_EQ(azos_major_count(NULL), 0);
}

void suite_azos(void);
void suite_azos(void)
{
    static const ut_case_t cases[] = {
        { "init checks arguments", init_checks_arguments },
        { "configuration rejects a bad schedule", config_rejects_bad_schedule },
        { "configuration rejects bad tables", config_rejects_bad_tables },
        { "start cold-starts partitions", start_cold_starts_partitions },
        { "releases follow the schedule table", releases_follow_schedule_table },
        { "multi-rate major period", multirate_major_period },
        { "budget overrun escalates to restart", budget_overrun_escalates_to_restart },
        { "frame overrun detected", frame_overrun_detected },
        { "frame deadline missed in real time", frame_deadline_missed },
        { "partition stop and restart", partition_stop_and_restart },
        { "restart inside a tick is deferred", restart_requested_inside_tick_is_deferred },
        { "sampling port freshness", sampling_port_freshness },
        { "port access is partitioned", port_access_is_partitioned },
        { "queuing port FIFO", queuing_port_fifo },
        { "watchdog needs complete sequence", watchdog_needs_complete_sequence },
        { "process enable rules", process_enable_rules },
        { "slack runs in spare time", slack_runs_in_spare_time },
        { "utilisation is measured", utilisation_is_measured },
        { "event log wraps", event_log_wraps },
        { "hardware error resets module", hardware_error_resets_module },
        { "CRC-32 known answer", crc32_known_answer },
        { "RAM test finds stuck bits", ram_test_finds_stuck_bits },
        { "configuration corruption detected", config_corruption_detected },
        { "time queries and current partition", time_queries_and_current_partition },
    };
    (void)ut_run("AZOS kernel", cases, UT_COUNT(cases));
}
