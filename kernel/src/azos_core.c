/**
 * @file azos_core.c
 * @brief AZOS configuration check, time base and time-triggered dispatcher.
 */
#include <string.h>

#include "azos/azos.h"
#include "azos_internal.h"

#define AZOS_FILE_ID AZOS_FILE_KERNEL_CORE


/**
 * @brief Check the partition table.
 *
 * @llr LLR-AZOS-CFG-003 The configuration check shall reject a partition count of zero or
 *      above AZOS_MAX_PARTITIONS, a missing partition table, a DAL outside 'A' to 'E', an
 *      empty window mask or one naming ticks beyond the minor frame.
 * @llr LLR-AZOS-CFG-004 The configuration check shall reject partitions whose tick windows
 *      overlap.
 * @trace HLR-AZOS-001, HLR-AZOS-005
 */
static azos_bool partitions_valid(const azos_config_t *cfg)
{
    azos_bool ok = (cfg->partitions != NULL) && (cfg->n_partitions > 0u) &&
              (cfg->n_partitions <= AZOS_MAX_PARTITIONS);
    azos_u16 used = 0u;
    azos_u8 i;

    for (i = 0u; ok && (i < cfg->n_partitions); i++) {
        const azos_partition_cfg_t *p = &cfg->partitions[i];
        if ((p->dal < 'A') || (p->dal > 'E')) {
            ok = AZOS_FALSE;
        } else if ((p->window_mask == 0u) ||
                   ((p->window_mask & (azos_u16)~AZOS_TICK_MASK_ALL) != 0u)) {
            ok = AZOS_FALSE;
        } else if ((used & p->window_mask) != 0u) {
            ok = AZOS_FALSE;
        } else if ((p->hm != NULL) && !azos_hm_rules_valid(p->hm, AZOS_FALSE)) {
            ok = AZOS_FALSE;
        } else {
            used = (azos_u16)(used | p->window_mask);
        }
    }
    return ok;
}

/**
 * @brief Check the schedule table.
 *
 * @llr LLR-AZOS-CFG-005 The configuration check shall reject a process count above
 *      AZOS_MAX_PROCESSES, and any process with an invalid partition, no entry point, an
 *      empty or out-of-range minor mask, a tick outside the minor frame, a major period of
 *      zero, a phase not below the period, or a budget of zero or above one tick.
 * @llr LLR-AZOS-CFG-412 When no module schedule is configured, the configuration check shall
 *      apply LLR-AZOS-CFG-006 and LLR-AZOS-CFG-007 to the implicit schedule of every process
 *      with the partition table's windows.
 * @trace HLR-AZOS-001, HLR-AZOS-003, HLR-AZOS-005
 */
static azos_bool processes_valid(const azos_config_t *cfg)
{
    azos_bool ok = (cfg->n_processes <= AZOS_MAX_PROCESSES) &&
              ((cfg->n_processes == 0u) || (cfg->processes != NULL));
    azos_u8 i;

    for (i = 0u; ok && (i < cfg->n_processes); i++) {
        const azos_process_cfg_t *p = &cfg->processes[i];
        if ((p->partition >= cfg->n_partitions) || (p->entry == NULL)) {
            ok = AZOS_FALSE;
        } else if ((p->minor_mask == 0u) ||
                   ((p->minor_mask & (azos_u16)~AZOS_MINOR_MASK_ALL) != 0u)) {
            ok = AZOS_FALSE;
        } else if ((p->tick >= AZOS_TICKS_PER_MINOR) || (p->major_period == 0u) ||
                   (p->major_phase >= p->major_period)) {
            ok = AZOS_FALSE;
        } else if ((p->budget_us == 0u) || (p->budget_us > AZOS_TICK_US)) {
            ok = AZOS_FALSE;
        } else {
            /* valid entry */
        }
    }
    if (ok && (cfg->n_schedules == 0u)) {
        ok = azos_schedule_fits(cfg, ~(azos_u64)0u, NULL);
    }
    return ok;
}

/**
 * @brief Check the slack, port and health-monitor tables.
 *
 * @llr LLR-AZOS-CFG-008 The configuration check shall reject more than AZOS_MAX_SLACK slack
 *      processes, a missing slack table when the count is not zero, and a slack process with
 *      no step function or an invalid partition.
 * @llr LLR-AZOS-CFG-009 The configuration check shall reject more than AZOS_MAX_PORTS ports,
 *      a port with an invalid kind or partition, a message size of zero, a queuing depth of
 *      zero, a sampling refresh period of zero, or buffers larger than AZOS_PORT_POOL_BYTES.
 * @llr LLR-AZOS-CFG-010 The configuration check shall reject a missing module health-monitor
 *      table and module rules that stop or restart a partition.
 * @trace HLR-AZOS-001, HLR-AZOS-009, HLR-AZOS-010, HLR-AZOS-012, HLR-AZOS-015
 */
static azos_bool tables_valid(const azos_config_t *cfg)
{
    azos_bool ok = (cfg->n_slack <= AZOS_MAX_SLACK) &&
                   ((cfg->n_slack == 0u) || (cfg->slack != NULL)) &&
              (cfg->n_ports <= AZOS_MAX_PORTS) && ((cfg->n_ports == 0u) || (cfg->ports != NULL));
    azos_u8 i;

    for (i = 0u; ok && (i < cfg->n_slack); i++) {
        if ((cfg->slack[i].step == NULL) || (cfg->slack[i].partition >= cfg->n_partitions)) {
            ok = AZOS_FALSE;
        }
    }
    for (i = 0u; ok && (i < cfg->n_ports); i++) {
        const azos_port_cfg_t *p = &cfg->ports[i];
        if ((p->kind != AZOS_PORT_SAMPLING) && (p->kind != AZOS_PORT_QUEUING)) {
            ok = AZOS_FALSE;
        } else if ((p->src_partition >= cfg->n_partitions) ||
                   (p->dst_partition >= cfg->n_partitions)) {
            ok = AZOS_FALSE;
        } else if (p->msg_size == 0u) {
            ok = AZOS_FALSE;
        } else if ((p->kind == AZOS_PORT_QUEUING) && (p->depth == 0u)) {
            ok = AZOS_FALSE;
        } else if ((p->kind == AZOS_PORT_SAMPLING) && (p->refresh_us == 0u)) {
            ok = AZOS_FALSE;
        } else {
            /* valid entry */
        }
    }
    if (ok && (azos_ports_pool_size(cfg) > AZOS_PORT_POOL_BYTES)) {
        ok = AZOS_FALSE;
    }
    if (ok && ((cfg->module_hm == NULL) || !azos_hm_rules_valid(cfg->module_hm, AZOS_TRUE))) {
        ok = AZOS_FALSE;
    }
    return ok;
}

/**
 * @brief Check the identification of the configuration.
 *
 * @llr LLR-AZOS-CFG-413 The configuration check shall reject a configuration whose format is
 *      not AZOS_CONFIG_FORMAT.
 * @trace HLR-AZOS-001, HLR-AZOS-050
 */
static azos_bool ident_valid(const azos_config_t *cfg)
{
    return cfg->format == AZOS_CONFIG_FORMAT;
}

/** Configuration checks of azos_init in the order they run (detail of AZOS_FLT_INIT_CONFIG). */
enum {
    CFG_CHECKS_PASS = 0,  /**< Every check passed. */
    CFG_CHECK_IDENT,      /**< Configuration format. */
    CFG_CHECK_PARTITIONS, /**< Partition table. */
    CFG_CHECK_PROCESSES,  /**< Schedule table. */
    CFG_CHECK_TABLES,     /**< Slack, port and health-monitor tables. */
    CFG_CHECK_SCHEDULES,  /**< Module schedules. */
    CFG_CHECK_REGIONS,    /**< Memory regions. */
    CFG_CHECK_FAULTS      /**< Application fault catalogue and module identity. */
};

/**
 * @brief First configuration check that fails.
 *
 * @llr LLR-AZOS-CFG-415 The configuration check shall run the format, partition, process, table,
 *      schedule, region and fault catalogue checks in this order, stop at the first that fails
 *      and give its number (1 to 7), or 0 when every check passes.
 * @trace HLR-AZOS-001
 */
static azos_s32 config_check(const azos_config_t *cfg, const azos_t *os, const azos_port_t *port)
{
    azos_s32 failed = CFG_CHECKS_PASS;
    if (!ident_valid(cfg)) {
        failed = CFG_CHECK_IDENT;
    } else if (!partitions_valid(cfg)) {
        failed = CFG_CHECK_PARTITIONS;
    } else if (!processes_valid(cfg)) {
        failed = CFG_CHECK_PROCESSES;
    } else if (!tables_valid(cfg)) {
        failed = CFG_CHECK_TABLES;
    } else if (!azos_schedules_valid(cfg)) {
        failed = CFG_CHECK_SCHEDULES;
    } else if (!azos_regions_valid(cfg, os, port)) {
        failed = CFG_CHECK_REGIONS;
    } else if (!azos_faults_valid(cfg)) {
        failed = CFG_CHECK_FAULTS;
    } else {
        /* every check passed */
    }
    return failed;
}

/**
 * @brief Validate a configuration and initialise an AZOS instance.
 *
 * @llr LLR-AZOS-CFG-001 azos_init shall return AZOS_E_PARAM when the instance, configuration
 *      or port is NULL, or when the port lacks an execution clock, watchdog or reset service.
 *      With an instance and a configuration given, it shall first clear the instance, set it to
 *      UNINIT with no partition and no process running, and record fault AZOS_FLT_INIT_PORT for
 *      a refused port (LLR-AZOS-CFG-416).
 * @llr LLR-AZOS-CFG-002 azos_init shall return AZOS_E_CONFIG, record fault AZOS_FLT_INIT_CONFIG
 *      (detail: number of the failed check, LLR-AZOS-CFG-415; LLR-AZOS-CFG-416) and leave the
 *      instance in state UNINIT when any configuration check fails.
 * @llr LLR-AZOS-CFG-416 A refusal of azos_init shall be recorded in the cleared instance with the
 *      configuration given, for the catalogue and module identity only, and the instance left
 *      without a configuration, so that azos_fault_read gives the record.
 * @llr LLR-AZOS-CFG-011 On success azos_init shall clear the instance, lay out the port
 *      buffers, enable every process, set every partition to IDLE, record the CRC-32 of the
 *      configuration tables and set the state to READY.
 * @llr LLR-AZOS-CFG-414 On success azos_init shall make the initial schedule active with no
 *      change pending, mark the MPU as set for no partition, prepare the CBIT tests
 *      (LLR-AZOS-CBT-021, LLR-AZOS-CBT-022) and open the fault log (LLR-AZOS-FLT-031,
 *      LLR-AZOS-FLT-032).
 * @trace HLR-AZOS-001, HLR-AZOS-016, HLR-AZOS-018, HLR-AZOS-030, HLR-AZOS-043, HLR-AZOS-058
 *
 * @param[out] os   Instance to initialise.
 * @param[in]  cfg  Static configuration; must stay valid while the instance is used.
 * @param[in]  port Processor port.
 * @return AZOS_OK, AZOS_E_PARAM or AZOS_E_CONFIG.
 */
azos_status_t azos_init(azos_t *os, const azos_config_t *cfg, const azos_port_t *port)
{
    azos_status_t st = AZOS_OK;
    azos_u8 i;

    if ((os == NULL) || (cfg == NULL)) {
        st = AZOS_E_PARAM; /* rules: allow FAULT -- no initialised instance, no fault log */
    } else {
        azos_bool port_ok = (port != NULL) && (port->exec_clock_us != NULL) &&
                            (port->wdg_kick != NULL) && (port->module_reset != NULL);
        azos_s32 failed = CFG_CHECKS_PASS;
        (void)memset(os, 0, sizeof(*os));
        os->state = AZOS_STATE_UNINIT;
        os->self = os;
        os->current_partition = AZOS_NO_PARTITION;
        os->current_process = AZOS_NO_PROCESS;
        if (port_ok) {
            failed = config_check(cfg, os, port);
        }
        if (!port_ok) {
            os->cfg = cfg;
            (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_INIT_PORT, 0);
            os->cfg = NULL;
            st = AZOS_E_PARAM;
        } else if (failed != CFG_CHECKS_PASS) {
            os->cfg = cfg;
            (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_INIT_CONFIG, failed);
            os->cfg = NULL;
            st = AZOS_E_CONFIG;
        } else {
            os->cfg = cfg;
            os->port = port;
            os->sched = cfg->initial_schedule;
            os->sched_next = cfg->initial_schedule;
            os->mpu_partition = AZOS_NO_PARTITION;
            for (i = 0u; i < cfg->n_processes; i++) {
                os->proc[i].enabled = AZOS_TRUE;
            }
            for (i = 0u; i < cfg->n_partitions; i++) {
                os->part[i].mode = AZOS_PART_IDLE;
            }
            azos_ports_layout(os);
            os->config_crc = azos_config_crc(cfg);
            azos_cbit_init(os);
            azos_fault_init(os);
            os->state = AZOS_STATE_READY;
        }
    }
    return st;
}

/**
 * @brief Number of set bits in a minor-frame mask.
 *
 * @llr LLR-AZOS-SCH-010 bit_count shall return the number of set bits of its argument.
 * @trace HLR-AZOS-014
 */
static azos_u16 bit_count(azos_u16 mask)
{
    azos_u16 n = 0u;
    azos_u16 v = mask;
    while (v != 0u) {
        n = (azos_u16)(n + (v & 1u));
        v = (azos_u16)(v >> 1u);
    }
    return n;
}

/**
 * @brief Whether a process is released in a given major frame.
 *
 * @llr LLR-AZOS-SCH-004 A process shall be due in major frame k only when k modulo its major
 *      period equals its major phase.
 * @trace HLR-AZOS-004
 */
static azos_bool major_due(const azos_process_cfg_t *p, azos_u32 major)
{
    return (major % (azos_u32)p->major_period) == (azos_u32)p->major_phase;
}

/**
 * @brief Prepare the release accounting of a new major frame.
 *
 * @llr LLR-AZOS-WDG-001 At the start of each major frame AZOS shall set, for every process,
 *      the number of releases expected in that major frame (the number of minor frames in
 *      its mask when the process is due and in the active schedule, else zero) and clear its
 *      completed count.
 * @trace HLR-AZOS-014, HLR-AZOS-031
 */
static void begin_major(azos_t *os)
{
    azos_u8 i;
    for (i = 0u; i < os->cfg->n_processes; i++) {
        const azos_process_cfg_t *p = &os->cfg->processes[i];
        os->proc[i].done_in_major = 0u;
        os->proc[i].expected = (major_due(p, os->major) && azos_schedule_has_process(os, i))
                                   ? bit_count(p->minor_mask)
                                   : 0u;
    }
}

/**
 * @brief Start every partition and begin dispatching.
 *
 * @llr LLR-AZOS-SCH-001 azos_start shall return AZOS_E_PARAM for a NULL instance and
 *      AZOS_E_STATE, recording fault AZOS_FLT_START_STATE (detail: the state), unless the
 *      instance is READY.
 * @llr LLR-AZOS-SCH-002 azos_start shall cold-start every partition in table order, then
 *      prepare major frame 0 and set the state to RUNNING at tick 0 of minor frame 0.
 * @llr LLR-AZOS-MEM-011 Before the partitions are started, azos_start shall call the port's
 *      MPU service (when present) for AZOS_NO_PARTITION, so that no partition's regions are
 *      enabled until a partition is entered.
 * @trace HLR-AZOS-002, HLR-AZOS-008, HLR-AZOS-036
 */
azos_status_t azos_start(azos_t *os)
{
    azos_status_t st = AZOS_OK;
    azos_u8 i;

    if (os == NULL) {
        st = AZOS_E_PARAM; /* rules: allow FAULT -- no initialised instance, no fault log */
    } else if (os->state != AZOS_STATE_READY) {
        (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_START_STATE, (azos_s32)os->state);
        st = AZOS_E_STATE;
    } else {
        if (os->port->mpu_switch != NULL) {
            os->port->mpu_switch(os->port->ctx, AZOS_NO_PARTITION, os->cfg->regions,
                                 os->cfg->n_regions);
        }
        os->mpu_partition = AZOS_NO_PARTITION;
        for (i = 0u; i < os->cfg->n_partitions; i++) {
            azos_partition_start(os, i, AZOS_START_COLD);
        }
        os->ticks = 0u;
        os->major = 0u;
        os->minor = 0u;
        os->tick = 0u;
        begin_major(os);
        os->state = AZOS_STATE_RUNNING;
    }
    return st;
}

/**
 * @brief Signal one timer tick. Call from the periodic timer interrupt.
 *
 * @llr LLR-AZOS-TIM-001 azos_tick_isr shall do nothing unless the instance is RUNNING.
 * @llr LLR-AZOS-TIM-002 azos_tick_isr shall report AZOS_ERR_FRAME_OVERRUN (fault
 *      AZOS_FLT_FRAME_OVERRUN) to the health monitor when the previous tick's work is still
 *      running or not yet started.
 * @llr LLR-AZOS-TIM-003 azos_tick_isr shall add one to the count of pending ticks.
 * @trace HLR-AZOS-002, HLR-AZOS-007
 */
void azos_tick_isr(azos_t *os)
{
    if ((os != NULL) && (os->state == AZOS_STATE_RUNNING)) {
        if (os->busy || (os->pending > 0u)) {
            os->frame_overruns++;
            AZOS_HM_RAISE(os, (azos_u16)AZOS_FLT_FRAME_OVERRUN, AZOS_ERR_FRAME_OVERRUN,
                          AZOS_NO_PARTITION, AZOS_NO_PROCESS, os->pending);
        }
        os->pending = os->pending + 1u;
    }
}

/**
 * @brief Record the stack use of a release and check it against the process's budget.
 *
 * @llr LLR-AZOS-STK-002 The stack check shall record the bytes used as the process's last stack
 *      use and keep the largest value as its stack high-water mark.
 * @llr LLR-AZOS-STK-003 When the process has a stack budget and the release used more bytes
 *      than the budget, the stack check shall report AZOS_ERR_STACK (fault AZOS_FLT_STACK)
 *      attributed to the process and its partition, with the bytes used as detail.
 * @trace HLR-AZOS-040
 */
static void check_stack(azos_t *os, azos_u8 process, azos_u32 used)
{
    const azos_process_cfg_t *p = &os->cfg->processes[process];
    azos_process_stats_t *s = &os->proc[process];
    s->stack_last = used;
    if (used > s->stack_max) {
        s->stack_max = used;
    }
    if ((p->stack_bytes != 0u) && (used > p->stack_bytes)) {
        AZOS_HM_RAISE(os, (azos_u16)AZOS_FLT_STACK, AZOS_ERR_STACK, p->partition, process, used);
    }
}

/**
 * @brief Release the time-triggered processes due at the current tick.
 *
 * @llr LLR-AZOS-SCH-003 For the current tick AZOS shall release, in schedule-table order,
 *      every enabled process of the active schedule whose tick equals the current tick, whose
 *      minor mask includes the current minor frame, which is due in the current major frame,
 *      and whose partition is NORMAL.
 * @llr LLR-AZOS-SCH-005 While a process runs, AZOS shall set its partition and index as the
 *      partition context (LLR-AZOS-MEM-007), and clear the context when it returns.
 * @llr LLR-AZOS-STA-001 After each release AZOS shall add one to the release and
 *      completed-in-major counts, record the last, largest and smallest execution time, add
 *      the execution time to the process's total and to its partition's busy time.
 * @llr LLR-AZOS-SCH-006 When a release takes longer than its budget AZOS shall count an
 *      overrun and report AZOS_ERR_BUDGET (fault AZOS_FLT_BUDGET) with the execution time as
 *      detail. Execution times shall be read from the port's execution clock.
 * @llr LLR-AZOS-STK-001 When the port provides both stack services, AZOS shall have the port
 *      paint the process's stack budget plus AZOS_STACK_GUARD_BYTES (or its default window for
 *      a process without a budget) after entering the process's partition context and before
 *      reading the start time, read the stack bytes used after reading the end time, and pass
 *      them to the stack check of LLR-AZOS-STK-002.
 * @trace HLR-AZOS-003, HLR-AZOS-004, HLR-AZOS-005, HLR-AZOS-006, HLR-AZOS-017, HLR-AZOS-030,
 *        HLR-AZOS-040, HLR-AZOS-046, HLR-AZOS-070
 */
static void release_processes(azos_t *os)
{
    const azos_config_t *cfg = os->cfg;
    azos_u8 i;

    for (i = 0u; (i < cfg->n_processes) && (os->state == AZOS_STATE_RUNNING); i++) {
        const azos_process_cfg_t *p = &cfg->processes[i];
        if ((p->tick == os->tick) && ((p->minor_mask & (azos_u16)(1u << os->minor)) != 0u) &&
            major_due(p, os->major) && os->proc[i].enabled && azos_schedule_has_process(os, i) &&
            (os->part[p->partition].mode == AZOS_PART_NORMAL)) {
            azos_process_stats_t *s = &os->proc[i];
            azos_bool measure = (os->port->stack_paint != NULL) && (os->port->stack_used != NULL);
            azos_u32 stack = 0u;
            azos_u32 t0;
            azos_u32 dt;
            azos_context_set(os, p->partition, i);
            if (measure) {
                azos_u32 window = (p->stack_bytes == 0u) ? 0u : p->stack_bytes;
                window += (window == 0u) ? 0u : AZOS_STACK_GUARD_BYTES;
                os->port->stack_paint(os->port->ctx, window);
            }
            t0 = os->port->exec_clock_us(os->port->ctx);
            p->entry(p->arg);
            dt = os->port->exec_clock_us(os->port->ctx) - t0;
            if (measure) {
                stack = os->port->stack_used(os->port->ctx);
            }
            azos_context_set(os, AZOS_NO_PARTITION, AZOS_NO_PROCESS);
            s->releases++;
            s->done_in_major++;
            s->last_us = dt;
            if (dt > s->max_us) {
                s->max_us = dt;
            }
            if ((s->releases == 1u) || (dt < s->min_us)) {
                s->min_us = dt;
            }
            s->total_us += dt;
            os->part[p->partition].busy_us += dt;
            if (measure) {
                check_stack(os, i, stack);
            }
            if (dt > p->budget_us) {
                s->overruns++;
                AZOS_HM_RAISE(os, (azos_u16)AZOS_FLT_BUDGET, AZOS_ERR_BUDGET, p->partition, i, dt);
            }
        }
    }
}

/**
 * @brief Run slack processes in the remaining time of the tick.
 *
 * @llr LLR-AZOS-SLK-001 After the time-triggered releases of a tick, AZOS shall call, in the
 *      partition context of their partition, the step function of the slack processes of the
 *      active schedule whose partition is NORMAL, round robin starting after the last one
 *      called, each at most once per tick, and add each step's execution time to its
 *      partition's busy time.
 * @llr LLR-AZOS-SLK-002 AZOS shall call no further slack step in a tick once the time since
 *      the start of the tick's work reaches AZOS_SLACK_LIMIT_US.
 * @llr LLR-AZOS-SLK-403 After the slack processes, when the configuration selects CBIT tests
 *      and the time since the start of the tick's work is below AZOS_SLACK_LIMIT_US, AZOS shall
 *      run one CBIT step (LLR-AZOS-CBT-024).
 * @llr LLR-AZOS-SLK-404 Then, when the time since the start of the tick's work is still below
 *      AZOS_SLACK_LIMIT_US, AZOS shall run one NVM step of the fault log (LLR-AZOS-FLT-035).
 * @trace HLR-AZOS-015, HLR-AZOS-030, HLR-AZOS-044, HLR-AZOS-046, HLR-AZOS-058
 */
static void run_slack(azos_t *os, azos_u32 tick_start)
{
    const azos_config_t *cfg = os->cfg;
    azos_bool time_left = AZOS_TRUE;
    azos_u8 n;

    for (n = 0u; (n < cfg->n_slack) && time_left && (os->state == AZOS_STATE_RUNNING); n++) {
        azos_u8 idx = (azos_u8)((os->slack_next + n) % cfg->n_slack);
        const azos_slack_cfg_t *s = &cfg->slack[idx];
        azos_u32 t0 = os->port->exec_clock_us(os->port->ctx);
        if ((t0 - tick_start) >= AZOS_SLACK_LIMIT_US) {
            time_left = AZOS_FALSE;
        } else if ((os->part[s->partition].mode == AZOS_PART_NORMAL) &&
                   azos_schedule_has_slack(os, idx)) {
            azos_context_set(os, s->partition, AZOS_NO_PROCESS);
            (void)s->step(s->arg);
            azos_context_set(os, AZOS_NO_PARTITION, AZOS_NO_PROCESS);
            os->part[s->partition].busy_us += os->port->exec_clock_us(os->port->ctx) - t0;
        } else {
            /* partition not running or slack process not in this schedule */
        }
    }
    if (cfg->n_slack > 0u) {
        os->slack_next = (azos_u8)((os->slack_next + 1u) % cfg->n_slack);
    }
    if ((cfg->cbit != 0u) && (os->state == AZOS_STATE_RUNNING) &&
        ((os->port->exec_clock_us(os->port->ctx) - tick_start) < AZOS_SLACK_LIMIT_US)) {
        azos_cbit_step(os);
    }
    if ((os->state == AZOS_STATE_RUNNING) &&
        ((os->port->exec_clock_us(os->port->ctx) - tick_start) < AZOS_SLACK_LIMIT_US)) {
        azos_fault_nvm_step(os);
    }
}

/**
 * @brief Close a major frame: check the release sequence and service the watchdog.
 *
 * @llr LLR-AZOS-WDG-002 At the end of each major frame AZOS shall compare, for every critical
 *      process, the releases completed with the releases expected; for each shortfall it
 *      shall count a missed frame and report AZOS_ERR_SEQUENCE (fault AZOS_FLT_SEQUENCE).
 * @llr LLR-AZOS-WDG-003 AZOS shall service the watchdog through the port at the end of a
 *      major frame only when no critical process had a shortfall in that frame, and record the
 *      service for the CBIT watchdog test (LLR-AZOS-CBT-016).
 * @trace HLR-AZOS-014, HLR-AZOS-045
 */
static void end_major(azos_t *os)
{
    azos_bool sequence_ok = AZOS_TRUE;
    azos_u8 i;

    for (i = 0u; i < os->cfg->n_processes; i++) {
        const azos_process_cfg_t *p = &os->cfg->processes[i];
        if (p->critical && (os->proc[i].done_in_major < os->proc[i].expected)) {
            sequence_ok = AZOS_FALSE;
            os->proc[i].missed++;
            AZOS_HM_RAISE(os, (azos_u16)AZOS_FLT_SEQUENCE, AZOS_ERR_SEQUENCE, p->partition, i,
                          (azos_u32)os->proc[i].expected -
                              (azos_u32)os->proc[i].done_in_major);
        }
    }
    if (sequence_ok && (os->state == AZOS_STATE_RUNNING)) {
        os->port->wdg_kick(os->port->ctx);
        os->wdg_kicks++;
        azos_cbit_wdg_serviced(os);
    }
}

/**
 * @brief Account the processor time of each partition over the major frame that ends.
 *
 * @llr LLR-AZOS-STA-406 At the end of each major frame AZOS shall record, for every partition,
 *      its busy time in that frame as a share of the major frame in tenths of a percent, keep
 *      the largest such share, and clear the busy time.
 * @trace HLR-AZOS-046
 */
static void account_major(azos_t *os)
{
    azos_u8 p;
    for (p = 0u; p < os->cfg->n_partitions; p++) {
        azos_partition_state_t *ps = &os->part[p];
        azos_u32 share = (azos_u32)(((azos_u64)ps->busy_us * AZOS_PCT10_FULL) / AZOS_MAJOR_US);
        ps->cpu_pct10 = share;
        if (share > ps->cpu_max_pct10) {
            ps->cpu_max_pct10 = share;
        }
        ps->busy_us = 0u;
    }
}

/**
 * @brief Advance the time base by one tick.
 *
 * @llr LLR-AZOS-TIM-004 AZOS shall advance the tick index after each tick's work, wrap it to
 *      zero after AZOS_TICKS_PER_MINOR ticks and then advance the minor frame index.
 * @llr LLR-AZOS-TIM-005 AZOS shall wrap the minor frame index to zero after
 *      AZOS_MINORS_PER_MAJOR minor frames, close the major frame, account the partitions'
 *      processor time, add one to the major frame count, apply a pending schedule change and
 *      prepare the next major frame.
 * @llr LLR-AZOS-STA-002 At the end of each minor frame AZOS shall record that frame's busy
 *      time as a load in tenths of a percent and keep the largest such load.
 * @trace HLR-AZOS-002, HLR-AZOS-017, HLR-AZOS-031, HLR-AZOS-046
 */
static void advance_time(azos_t *os)
{
    os->ticks++;
    os->tick = (azos_u8)(os->tick + 1u);
    if (os->tick >= AZOS_TICKS_PER_MINOR) {
        azos_u32 load = (azos_u32)(((azos_u64)os->minor_busy_us * AZOS_PCT10_FULL) / AZOS_MINOR_US);
        os->util_last_pct10 = load;
        if (load > os->util_max_pct10) {
            os->util_max_pct10 = load;
        }
        os->minor_busy_us = 0u;
        os->tick = 0u;
        os->minor = (azos_u8)(os->minor + 1u);
        if (os->minor >= AZOS_MINORS_PER_MAJOR) {
            os->minor = 0u;
            end_major(os);
            account_major(os);
            os->major++;
            azos_schedule_apply(os);
            begin_major(os);
        }
    }
}

/**
 * @brief Check the end of a tick's work against the frame deadline, in real time.
 *
 * The execution clock measures processor time; on a time-shared host that is not the time the
 * frame took. The tick age is the real time since the tick was released, so a frame that ends
 * too late is found even when its processes stayed within their budgets.
 *
 * @llr LLR-AZOS-TIM-701 When the port gives the tick age, at the end of each tick's work AZOS
 *      shall read it and, when it is above the port's frame deadline (AZOS_TICK_US when the
 *      port gives 0), count a missed deadline and report AZOS_ERR_FRAME_OVERRUN (fault
 *      AZOS_FLT_DEADLINE) with the tick age as detail.
 * @trace HLR-AZOS-070
 */
static void check_deadline(azos_t *os)
{
    if (os->port->tick_age_us != NULL) {
        azos_u32 age = os->port->tick_age_us(os->port->ctx);
        azos_u32 limit = (os->port->deadline_us == 0u) ? AZOS_TICK_US : os->port->deadline_us;
        if (age > limit) {
            os->deadline_misses++;
            AZOS_HM_RAISE(os, (azos_u16)AZOS_FLT_DEADLINE, AZOS_ERR_FRAME_OVERRUN,
                          AZOS_NO_PARTITION, AZOS_NO_PROCESS, age);
        }
    }
}

/**
 * @brief Run the work of all pending ticks. Call from the main loop or after azos_tick_isr.
 *
 * @llr LLR-AZOS-SCH-007 azos_dispatch shall do nothing unless the instance is RUNNING.
 * @llr LLR-AZOS-SCH-008 For each pending tick, azos_dispatch shall take one pending tick inside
 *      a critical section, mark the instance busy, release the due processes, run slack
 *      processes, apply pending partition restarts, add the elapsed time to the minor frame's
 *      busy time, check the frame deadline (LLR-AZOS-TIM-701), advance the time base and clear
 *      the busy mark.
 * @trace HLR-AZOS-003, HLR-AZOS-007, HLR-AZOS-008, HLR-AZOS-015, HLR-AZOS-070
 */
void azos_dispatch(azos_t *os)
{
    if ((os != NULL) && (os->state == AZOS_STATE_RUNNING)) {
        while ((os->pending > 0u) && (os->state == AZOS_STATE_RUNNING)) {
            azos_u32 key = 0u;
            azos_u32 t0;
            if (os->port->crit_enter != NULL) {
                key = os->port->crit_enter(os->port->ctx);
            }
            os->pending = os->pending - 1u;
            os->busy = AZOS_TRUE;
            if (os->port->crit_exit != NULL) {
                os->port->crit_exit(os->port->ctx, key);
            }
            t0 = os->port->exec_clock_us(os->port->ctx);
            release_processes(os);
            run_slack(os, t0);
            azos_partition_apply_restarts(os);
            os->minor_busy_us += os->port->exec_clock_us(os->port->ctx) - t0;
            if (os->state == AZOS_STATE_RUNNING) {
                check_deadline(os);
            }
            if (os->state == AZOS_STATE_RUNNING) {
                advance_time(os);
            }
            os->busy = AZOS_FALSE;
        }
    }
}

/**
 * @brief Signal one tick and run its work (simulation and test use).
 *
 * @llr LLR-AZOS-SCH-009 azos_tick shall have the effect of azos_tick_isr followed by
 *      azos_dispatch.
 * @trace HLR-AZOS-002, HLR-AZOS-003
 */
void azos_tick(azos_t *os)
{
    azos_tick_isr(os);
    azos_dispatch(os);
}

/**
 * @brief Kernel state.
 *
 * @llr LLR-AZOS-STA-003 azos_state shall return the instance state, or UNINIT for NULL.
 * @trace HLR-AZOS-017
 */
azos_state_t azos_state(const azos_t *os)
{
    return (os == NULL) ? AZOS_STATE_UNINIT : os->state;
}

/**
 * @brief Time since start in microseconds.
 *
 * @llr LLR-AZOS-TIM-006 azos_time_us shall return the number of completed ticks times
 *      AZOS_TICK_US, or zero for NULL.
 * @trace HLR-AZOS-002
 */
azos_u64 azos_time_us(const azos_t *os)
{
    return (os == NULL) ? 0u : (os->ticks * (azos_u64)AZOS_TICK_US);
}

/**
 * @brief Major frames completed since start.
 *
 * @llr LLR-AZOS-TIM-007 azos_major_count shall return the major frame count, or zero for NULL.
 * @trace HLR-AZOS-002
 */
azos_u32 azos_major_count(const azos_t *os)
{
    return (os == NULL) ? 0u : os->major;
}

/**
 * @brief Index of the current minor frame.
 *
 * @llr LLR-AZOS-TIM-008 azos_minor_index shall return the current minor frame index, or zero
 *      for NULL.
 * @trace HLR-AZOS-002
 */
azos_u8 azos_minor_index(const azos_t *os)
{
    return (os == NULL) ? 0u : os->minor;
}

/**
 * @brief Index of the current tick within the minor frame.
 *
 * @llr LLR-AZOS-TIM-009 azos_tick_index shall return the current tick index, or zero for NULL.
 * @trace HLR-AZOS-002
 */
azos_u8 azos_tick_index(const azos_t *os)
{
    return (os == NULL) ? 0u : os->tick;
}

/**
 * @brief Copy the statistics of a process.
 *
 * @llr LLR-AZOS-STA-004 azos_process_stats shall return AZOS_E_PARAM for a NULL argument or
 *      an index not below the process count, recording fault AZOS_FLT_PROCESS_STATS (detail: the
 *      index), and otherwise copy the process statistics.
 * @trace HLR-AZOS-017
 */
azos_status_t azos_process_stats(const azos_t *os, azos_u8 process, azos_process_stats_t *out)
{
    azos_status_t st = AZOS_OK;
    if ((os == NULL) || (out == NULL) || (os->cfg == NULL) || (process >= os->cfg->n_processes)) {
        (void)AZOS_FAULT_RO(os, (azos_u16)AZOS_FLT_PROCESS_STATS, (azos_s32)process);
        st = AZOS_E_PARAM;
    } else {
        *out = os->proc[process];
    }
    return st;
}

/**
 * @brief Enable or disable the release of a non-critical process.
 *
 * @llr LLR-AZOS-SCH-011 azos_process_enable shall return AZOS_E_PARAM for a NULL instance or
 *      an invalid index, recording fault AZOS_FLT_PROCESS_ENABLE, and AZOS_E_STATE when asked to
 *      disable a critical process, recording fault AZOS_FLT_PROCESS_CRITICAL (detail of both: the
 *      index).
 * @llr LLR-AZOS-SCH-012 Otherwise azos_process_enable shall set whether the process is
 *      released.
 * @trace HLR-AZOS-003, HLR-AZOS-014
 */
azos_status_t azos_process_enable(azos_t *os, azos_u8 process, azos_bool enabled)
{
    azos_status_t st = AZOS_OK;
    if ((os == NULL) || (os->cfg == NULL) || (process >= os->cfg->n_processes)) {
        (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_PROCESS_ENABLE, (azos_s32)process);
        st = AZOS_E_PARAM;
    } else if (!enabled && os->cfg->processes[process].critical) {
        (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_PROCESS_CRITICAL, (azos_s32)process);
        st = AZOS_E_STATE;
    } else {
        os->proc[process].enabled = enabled;
    }
    return st;
}

/**
 * @brief Partition of the running process.
 *
 * @llr LLR-AZOS-SCH-013 azos_current_partition shall return the running partition, or
 *      AZOS_NO_PARTITION when none runs or the instance is NULL.
 * @trace HLR-AZOS-005, HLR-AZOS-011
 */
azos_u8 azos_current_partition(const azos_t *os)
{
    return (os == NULL) ? AZOS_NO_PARTITION : os->current_partition;
}

/**
 * @brief Minor-frame processor load.
 *
 * @llr LLR-AZOS-STA-005 azos_utilisation_pct10 shall return the largest or the last minor
 *      frame load in tenths of a percent, or zero for NULL.
 * @trace HLR-AZOS-017
 */
azos_u32 azos_utilisation_pct10(const azos_t *os, azos_bool maximum)
{
    azos_u32 v = 0u;
    if (os != NULL) {
        v = maximum ? os->util_max_pct10 : os->util_last_pct10;
    }
    return v;
}

/**
 * @brief Processor share of a partition.
 *
 * @llr LLR-AZOS-STA-407 azos_partition_cpu_pct10 shall return the partition's largest or last
 *      major-frame share in tenths of a percent, or zero for a NULL or uninitialised instance
 *      or an invalid index.
 * @trace HLR-AZOS-046
 */
azos_u32 azos_partition_cpu_pct10(const azos_t *os, azos_u8 partition, azos_bool maximum)
{
    azos_u32 v = 0u;
    if ((os != NULL) && (os->cfg != NULL) && (partition < os->cfg->n_partitions)) {
        v = maximum ? os->part[partition].cpu_max_pct10 : os->part[partition].cpu_pct10;
    }
    return v;
}
