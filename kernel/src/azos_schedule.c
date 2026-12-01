/**
 * @file azos_schedule.c
 * @brief AZOS module schedules (ARINC 653 Part 2 multiple module schedules).
 *
 * A configuration may hold several module schedules. Each selects the schedule-table entries
 * and slack processes that run and the tick windows of the partitions. One schedule is active
 * at a time; a change requested during operation takes effect at the next major-frame
 * boundary, so a major frame is always run under one schedule. Without configured schedules
 * there is one implicit schedule: every process and slack process, with the partition table's
 * windows.
 */
#include "azos/azos.h"
#include "azos_internal.h"

#define AZOS_FILE_ID AZOS_FILE_KERNEL_SCHEDULE


/**
 * @brief Bit of a schedule-table entry in a process set (i below 64).
 *
 * @llr LLR-AZOS-MSC-014 proc_bit shall return a 64-bit mask with only bit i set.
 * @trace HLR-AZOS-030
 */
static azos_u64 proc_bit(azos_u8 i)
{
    return (azos_u64)1u << i;
}

/**
 * @brief Mask with the low n bits set (n at most 16).
 *
 * @llr LLR-AZOS-MSC-001 low_bits16 shall return a 16-bit mask with the n lowest bits set.
 * @trace HLR-AZOS-030
 */
static azos_u16 low_bits16(azos_u8 n)
{
    return (azos_u16)((1uL << n) - 1uL);
}

/**
 * @brief Mask with the low n bits set (n at most 64).
 *
 * @llr LLR-AZOS-MSC-002 low_bits64 shall return a 64-bit mask with the n lowest bits set, all
 *      bits for n of 64.
 * @trace HLR-AZOS-030
 */
static azos_u64 low_bits64(azos_u8 n)
{
    return (n >= AZOS_U64_BITS) ? ~(azos_u64)0u : (proc_bit(n) - 1u);
}

/**
 * @brief Tick window of a partition under a schedule's window table.
 *
 * @llr LLR-AZOS-MSC-003 The window of a partition shall be the entry of the schedule's window
 *      table when the schedule has one, and the partition table's window otherwise.
 * @trace HLR-AZOS-005, HLR-AZOS-030
 */
static azos_u16 window_of(const azos_config_t *cfg, const azos_u16 *windows, azos_u8 partition)
{
    return (windows != NULL) ? windows[partition] : cfg->partitions[partition].window_mask;
}

/**
 * @brief Check that a set of processes fits a set of partition windows.
 *
 * @llr LLR-AZOS-CFG-006 The configuration check shall reject a schedule in which a process it
 *      releases has a release tick outside its partition's tick window.
 * @llr LLR-AZOS-CFG-007 The configuration check shall reject a schedule in which the budgets
 *      of the processes it releases at the same tick of the same minor frame add up to more
 *      than one tick.
 * @trace HLR-AZOS-001, HLR-AZOS-003, HLR-AZOS-005, HLR-AZOS-030
 */
azos_bool azos_schedule_fits(const azos_config_t *cfg, azos_u64 processes, const azos_u16 *windows)
{
    azos_bool ok = AZOS_TRUE;
    azos_u8 i;
    azos_u8 m;
    azos_u8 t;

    for (i = 0u; ok && (i < cfg->n_processes); i++) {
        const azos_process_cfg_t *p = &cfg->processes[i];
        if (((processes & proc_bit(i)) != 0u) &&
            ((window_of(cfg, windows, p->partition) & (azos_u16)(1u << p->tick)) == 0u)) {
            ok = AZOS_FALSE;
        }
    }
    for (m = 0u; ok && (m < AZOS_MINORS_PER_MAJOR); m++) {
        for (t = 0u; ok && (t < AZOS_TICKS_PER_MINOR); t++) {
            azos_u32 sum = 0u;
            for (i = 0u; i < cfg->n_processes; i++) {
                const azos_process_cfg_t *p = &cfg->processes[i];
                if (((processes & proc_bit(i)) != 0u) && (p->tick == t) &&
                    ((p->minor_mask & (azos_u16)(1u << m)) != 0u)) {
                    sum += p->budget_us;
                }
            }
            if (sum > AZOS_TICK_US) {
                ok = AZOS_FALSE;
            }
        }
    }
    return ok;
}

/**
 * @brief Check the window table of one schedule.
 *
 * @llr LLR-AZOS-MSC-004 The configuration check shall reject a schedule window table with a
 *      window naming ticks beyond the minor frame or overlapping another partition's window
 *      in the same table; a partition may have no window in a schedule.
 * @trace HLR-AZOS-001, HLR-AZOS-005, HLR-AZOS-030
 */
static azos_bool windows_valid(const azos_config_t *cfg, const azos_u16 *windows)
{
    azos_bool ok = AZOS_TRUE;
    azos_u16 used = 0u;
    azos_u8 p;
    if (windows != NULL) {
        for (p = 0u; ok && (p < cfg->n_partitions); p++) {
            if (((windows[p] & (azos_u16)~AZOS_TICK_MASK_ALL) != 0u) ||
                ((used & windows[p]) != 0u)) {
                ok = AZOS_FALSE;
            } else {
                used = (azos_u16)(used | windows[p]);
            }
        }
    }
    return ok;
}

/**
 * @brief Check the module schedule list.
 *
 * @llr LLR-AZOS-MSC-005 The configuration check shall reject more than AZOS_MAX_SCHEDULES
 *      schedules, a missing schedule list when the count is not zero, an initial schedule not
 *      below the count (not zero when no schedule is configured), and a schedule-change
 *      authority naming a partition that does not exist.
 * @llr LLR-AZOS-MSC-006 The configuration check shall reject a schedule that names a process,
 *      slack process or warm-start partition that does not exist, has an invalid window table,
 *      or does not satisfy LLR-AZOS-CFG-006 and LLR-AZOS-CFG-007 with its own process set and
 *      windows.
 * @trace HLR-AZOS-001, HLR-AZOS-030
 */
azos_bool azos_schedules_valid(const azos_config_t *cfg)
{
    azos_bool ok = (cfg->n_schedules <= AZOS_MAX_SCHEDULES) &&
              ((cfg->n_schedules == 0u) || (cfg->schedules != NULL)) &&
              ((cfg->schedule_authority & (azos_u16)~low_bits16(cfg->n_partitions)) == 0u);
    azos_u8 s;

    if (ok && (cfg->n_schedules == 0u)) {
        ok = (cfg->initial_schedule == 0u);
    } else if (ok) {
        ok = (cfg->initial_schedule < cfg->n_schedules);
    } else {
        /* already invalid */
    }
    for (s = 0u; ok && (s < cfg->n_schedules); s++) {
        const azos_schedule_cfg_t *sc = &cfg->schedules[s];
        if (((sc->processes & ~low_bits64(cfg->n_processes)) != 0u) ||
            ((sc->slack & (azos_u16)~low_bits16(cfg->n_slack)) != 0u) ||
            ((sc->warm_start & (azos_u16)~low_bits16(cfg->n_partitions)) != 0u)) {
            ok = AZOS_FALSE;
        } else if (!windows_valid(cfg, sc->windows)) {
            ok = AZOS_FALSE;
        } else if (!azos_schedule_fits(cfg, sc->processes, sc->windows)) {
            ok = AZOS_FALSE;
        } else {
            /* valid schedule */
        }
    }
    return ok;
}

/**
 * @brief Whether the active schedule releases a process.
 *
 * @llr LLR-AZOS-MSC-007 A process shall be in the active schedule when no schedule is
 *      configured, or when the active schedule's process set includes it.
 * @trace HLR-AZOS-003, HLR-AZOS-030
 */
azos_bool azos_schedule_has_process(const azos_t *os, azos_u8 process)
{
    return (os->cfg->n_schedules == 0u) ||
           ((os->cfg->schedules[os->sched].processes & proc_bit(process)) != 0u);
}

/**
 * @brief Whether the active schedule runs a slack process.
 *
 * @llr LLR-AZOS-MSC-008 A slack process shall be in the active schedule when no schedule is
 *      configured, or when the active schedule's slack set includes it.
 * @trace HLR-AZOS-015, HLR-AZOS-030
 */
azos_bool azos_schedule_has_slack(const azos_t *os, azos_u8 slack)
{
    return (os->cfg->n_schedules == 0u) ||
           ((os->cfg->schedules[os->sched].slack & (azos_u16)(1u << slack)) != 0u);
}

/**
 * @brief Apply a pending schedule change at a major-frame boundary.
 *
 * @llr LLR-AZOS-MSC-009 At each major-frame boundary with a schedule change pending, AZOS shall
 *      make the requested schedule active, count the change, record the number of the major
 *      frame that starts, and warm-start, in partition order, every partition in the new
 *      schedule's warm-start set; this shall happen before the release accounting of the new
 *      major frame is prepared.
 * @trace HLR-AZOS-031
 */
void azos_schedule_apply(azos_t *os)
{
    azos_u8 p;
    if (os->sched_next != os->sched) {
        const azos_schedule_cfg_t *sc = &os->cfg->schedules[os->sched_next];
        os->sched = os->sched_next;
        os->sched_switches++;
        os->sched_switch_major = os->major;
        for (p = 0u; (p < os->cfg->n_partitions) && (os->state == AZOS_STATE_RUNNING); p++) {
            if ((sc->warm_start & (azos_u16)(1u << p)) != 0u) {
                azos_partition_start(os, p, AZOS_START_WARM);
            }
        }
    }
}

/**
 * @brief Request a module schedule (ARINC 653 SET_MODULE_SCHEDULE).
 *
 * @llr LLR-AZOS-MSC-010 azos_schedule_set shall return AZOS_E_PARAM for a NULL or uninitialised
 *      instance or a schedule not below the number of schedules (one when none is configured),
 *      recording fault AZOS_FLT_SCHED_SET_PARAM, AZOS_E_ACCESS when called from a partition
 *      without schedule-change authority, recording fault AZOS_FLT_SCHED_SET_ACCESS, and
 *      AZOS_E_STATE when the instance is HALTED, recording fault AZOS_FLT_SCHED_SET_STATE
 *      (detail of each: the schedule).
 * @llr LLR-AZOS-MSC-011 Before azos_start, azos_schedule_set shall make the schedule active at
 *      once. While running it shall record the schedule to become active at the next
 *      major-frame boundary; a later request shall replace an earlier one, and a request for
 *      the active schedule shall cancel a pending change.
 * @trace HLR-AZOS-031
 *
 * @param[in,out] os       Instance.
 * @param[in]     schedule Index in the schedule list.
 * @return AZOS_OK, AZOS_E_PARAM, AZOS_E_ACCESS or AZOS_E_STATE.
 */
azos_status_t azos_schedule_set(azos_t *os, azos_u8 schedule)
{
    azos_status_t st = AZOS_OK;
    if ((os == NULL) || (os->cfg == NULL) ||
        (schedule >= ((os->cfg->n_schedules == 0u) ? 1u : os->cfg->n_schedules))) {
        (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_SCHED_SET_PARAM, (azos_s32)schedule);
        st = AZOS_E_PARAM;
    } else if ((os->current_partition != AZOS_NO_PARTITION) &&
               ((os->cfg->schedule_authority & (azos_u16)(1u << os->current_partition)) == 0u)) {
        (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_SCHED_SET_ACCESS, (azos_s32)schedule);
        st = AZOS_E_ACCESS;
    } else if (os->state == AZOS_STATE_HALTED) {
        (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_SCHED_SET_STATE, (azos_s32)schedule);
        st = AZOS_E_STATE;
    } else if (os->state == AZOS_STATE_READY) {
        os->sched = schedule;
        os->sched_next = schedule;
    } else {
        os->sched_next = schedule;
    }
    return st;
}

/**
 * @brief Module schedule status (ARINC 653 GET_MODULE_SCHEDULE_STATUS).
 *
 * @llr LLR-AZOS-MSC-012 azos_schedule_status shall return AZOS_E_PARAM for a NULL argument or
 *      an uninitialised instance, recording fault AZOS_FLT_SCHED_STATUS (LLR-AZOS-FLT-040), and
 *      otherwise give the active and next schedule, the number
 *      of schedules (one when none is configured), the number of changes and the major frame
 *      of the last change.
 * @trace HLR-AZOS-032
 */
azos_status_t azos_schedule_status(const azos_t *os, azos_schedule_status_t *out)
{
    azos_status_t st = AZOS_OK;
    if ((os == NULL) || (out == NULL) || (os->cfg == NULL)) {
        (void)AZOS_FAULT_RO(os, (azos_u16)AZOS_FLT_SCHED_STATUS, 0);
        st = AZOS_E_PARAM;
    } else {
        out->current = os->sched;
        out->next = os->sched_next;
        out->count = (os->cfg->n_schedules == 0u) ? 1u : os->cfg->n_schedules;
        out->switches = os->sched_switches;
        out->last_switch_major = os->sched_switch_major;
    }
    return st;
}

/**
 * @brief Name of a module schedule.
 *
 * @llr LLR-AZOS-MSC-013 azos_schedule_name shall return the configured name of the schedule,
 *      "default" for the implicit schedule, and "" for a NULL or uninitialised instance, an
 *      invalid index or a schedule without a name.
 * @trace HLR-AZOS-032
 */
const azos_char *azos_schedule_name(const azos_t *os, azos_u8 schedule)
{
    const azos_char *name = "";
    if ((os != NULL) && (os->cfg != NULL)) {
        if ((os->cfg->n_schedules == 0u) && (schedule == 0u)) {
            name = "default";
        } else if ((schedule < os->cfg->n_schedules) &&
                   (os->cfg->schedules[schedule].name != NULL)) {
            name = os->cfg->schedules[schedule].name;
        } else {
            /* no name */
        }
    }
    return name;
}
