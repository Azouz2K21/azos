/**
 * @file azos_hm.c
 * @brief AZOS health monitor and event log.
 */
#include "azos/azos.h"
#include "azos_internal.h"

#define AZOS_FILE_ID AZOS_FILE_KERNEL_HM

/**
 * @brief Check a health-monitor rule table.
 *
 * @llr LLR-AZOS-HM-001 A rule table shall be valid only when every action is a defined
 *      action and, for the module table, no action restarts or stops a partition.
 * @trace HLR-AZOS-001, HLR-AZOS-012
 */
azos_bool azos_hm_rules_valid(const azos_hm_rule_t *rules, azos_bool module_level)
{
    azos_bool ok = AZOS_TRUE;
    azos_u8 e;
    for (e = 0u; e < (azos_u8)AZOS_ERR_COUNT; e++) {
        azos_action_t a = rules[e].action;
        if ((a != AZOS_ACT_IGNORE) && (a != AZOS_ACT_LOG) && (a != AZOS_ACT_RESTART_PARTITION) &&
            (a != AZOS_ACT_STOP_PARTITION) && (a != AZOS_ACT_RESET_MODULE)) {
            ok = AZOS_FALSE;
        } else if (module_level &&
                   ((a == AZOS_ACT_RESTART_PARTITION) || (a == AZOS_ACT_STOP_PARTITION))) {
            ok = AZOS_FALSE;
        } else {
            /* valid rule */
        }
    }
    return ok;
}

/**
 * @brief Write one entry to the circular event log.
 *
 * @llr LLR-AZOS-LOG-001 Each log entry shall hold the major frame count, minor frame, tick,
 *      partition, process, error, action, detail and the fault code of the detection point,
 *      and shall overwrite the oldest entry once AZOS_LOG_DEPTH entries are held.
 * @trace HLR-AZOS-013, HLR-AZOS-070
 */
static void log_write(azos_t *os, azos_u16 code, azos_error_t error, azos_u8 partition,
                      azos_u8 process, azos_action_t action, azos_u32 detail)
{
    azos_log_entry_t *e = &os->log[os->log_total % AZOS_LOG_DEPTH];
    e->major = os->major;
    e->minor = os->minor;
    e->tick = os->tick;
    e->partition = partition;
    e->process = process;
    e->error = error;
    e->action = action;
    e->detail = detail;
    e->code = code;
    os->log_total++;
}

/**
 * @brief Classify an error and apply the configured recovery action.
 *
 * @llr LLR-AZOS-HM-002 The health monitor shall use the partition's rule table for an error
 *      attributed to a partition that has one, and the module table otherwise.
 * @llr LLR-AZOS-HM-003 The health monitor shall count each error per partition (or per module
 *      when no partition is attributed), saturating at 255.
 * @llr LLR-AZOS-HM-004 While the count is below the rule's threshold the health monitor shall
 *      apply LOG (or IGNORE when the rule is IGNORE); from the threshold on it shall apply the
 *      rule's action.
 * @llr LLR-AZOS-HM-005 Every action other than IGNORE shall write an event-log entry.
 * @llr LLR-AZOS-HM-006 RESTART_PARTITION shall request a warm start of the partition at the
 *      end of the tick; STOP_PARTITION shall set the partition to IDLE; RESET_MODULE shall set
 *      the instance to HALTED and call the port's module reset with the error.
 * @llr LLR-AZOS-HM-007 After applying the action the health monitor shall call the
 *      application callback, when configured, with the error, partition, process, action and
 *      detail.
 * @llr LLR-AZOS-HM-410 Before applying the action the health monitor shall record the fault in
 *      the fault log (azos_fault_at) with the fault code of the detection point, the partition,
 *      process, detail (as a signed bit pattern) and site; before a module reset it shall write
 *      the pending fault records to NVM (azos_fault_flush) when the log has NVM.
 * @trace HLR-AZOS-012, HLR-AZOS-013, HLR-AZOS-059
 */
void azos_hm_raise(azos_t *os, azos_u16 code, azos_error_t error, azos_u8 partition,
                   azos_u8 process, azos_u32 detail, const azos_site_t *site)
{
    const azos_config_t *cfg = os->cfg;
    const azos_hm_rule_t *rules = cfg->module_hm;
    azos_u8 *count = &os->module_err_count[error];
    azos_bool in_partition = (partition != AZOS_NO_PARTITION) && (partition < cfg->n_partitions);
    azos_action_t action;

    if (in_partition) {
        count = &os->part[partition].err_count[error];
        if (cfg->partitions[partition].hm != NULL) {
            rules = cfg->partitions[partition].hm;
        }
    }
    if (*count < AZOS_U8_MAX) {
        *count = (azos_u8)(*count + 1u);
    }

    action = rules[error].action;
    if ((*count < rules[error].threshold) && (action != AZOS_ACT_IGNORE)) {
        action = AZOS_ACT_LOG;
    }
    if (!in_partition &&
        ((action == AZOS_ACT_RESTART_PARTITION) || (action == AZOS_ACT_STOP_PARTITION))) {
        action = AZOS_ACT_LOG;
    }

    (void)azos_fault_at(os, code, partition, process, azos_u32_to_s32(detail), site);
    if (action != AZOS_ACT_IGNORE) {
        log_write(os, code, error, partition, process, action, detail);
    }

    switch (action) {
    case AZOS_ACT_RESTART_PARTITION:
        os->part[partition].restart_pending = AZOS_TRUE;
        break;
    case AZOS_ACT_STOP_PARTITION:
        os->part[partition].mode = AZOS_PART_IDLE;
        os->part[partition].restart_pending = AZOS_FALSE;
        break;
    case AZOS_ACT_RESET_MODULE:
        os->state = AZOS_STATE_HALTED;
        if (os->flog.nvm_depth > 0u) {
            (void)azos_fault_flush(os);
        }
        os->port->module_reset(os->port->ctx, error);
        break;
    case AZOS_ACT_IGNORE:
    case AZOS_ACT_LOG:
    default:
        break;
    }

    if (cfg->hm_callback != NULL) {
        cfg->hm_callback(cfg->hm_arg, error, partition, process, action, detail);
    }
}

/**
 * @brief Report an error detected by the application or a HAL at a site (AZOS_HM_REPORT).
 *
 * @llr LLR-AZOS-HM-008 azos_hm_report_at shall ignore a NULL instance or site, an instance that
 *      is not RUNNING and an error class not below AZOS_ERR_COUNT.
 * @llr LLR-AZOS-HM-009 Otherwise azos_hm_report_at shall raise the error attributed to the
 *      current partition and process, with the fault code AZOS_FLT_REPORTED_FIRST plus the
 *      error class and the given site.
 * @trace HLR-AZOS-012, HLR-AZOS-059
 */
void azos_hm_report_at(azos_t *os, azos_error_t error, azos_u32 detail, const azos_site_t *site)
{
    if ((os != NULL) && (site != NULL) && (os->state == AZOS_STATE_RUNNING) &&
        (error < AZOS_ERR_COUNT)) {
        azos_hm_raise(os, (azos_u16)(AZOS_FLT_REPORTED_FIRST + (azos_u32)error), error,
                      os->current_partition, os->current_process, detail, site);
    }
}

/**
 * @brief Report an error detected by the application or a HAL.
 *
 * @llr LLR-AZOS-HM-411 azos_hm_report shall apply azos_hm_report_at with the site of its own
 *      call; callers that want their own site in the fault log use AZOS_HM_REPORT.
 * @trace HLR-AZOS-012, HLR-AZOS-059
 */
void azos_hm_report(azos_t *os, azos_error_t error, azos_u32 detail)
{
    azos_hm_report_at(os, error, detail, AZOS_SITE);
}

/**
 * @brief Number of entries ever written to the event log.
 *
 * @llr LLR-AZOS-LOG-002 azos_log_count shall return the number of entries ever written, or
 *      zero for NULL.
 * @trace HLR-AZOS-013
 */
azos_u32 azos_log_count(const azos_t *os)
{
    return (os == NULL) ? 0u : os->log_total;
}

/**
 * @brief Read an event-log entry by age (0 = newest).
 *
 * @llr LLR-AZOS-LOG-003 azos_log_read shall return AZOS_E_PARAM for a NULL argument, recording
 *      fault AZOS_FLT_HM_LOG_READ_PARAM, or an age not below the number of entries held,
 *      recording fault AZOS_FLT_HM_LOG_READ_AGE (detail of both: the age; LLR-AZOS-FLT-040),
 *      and otherwise copy the entry written age entries before the newest.
 * @trace HLR-AZOS-013
 */
azos_status_t azos_log_read(const azos_t *os, azos_u32 age, azos_log_entry_t *out)
{
    azos_status_t st = AZOS_OK;
    azos_u32 held;
    if ((os == NULL) || (out == NULL)) {
        (void)AZOS_FAULT_RO(os, (azos_u16)AZOS_FLT_HM_LOG_READ_PARAM, azos_u32_to_s32(age));
        st = AZOS_E_PARAM;
    } else {
        held = (os->log_total < AZOS_LOG_DEPTH) ? os->log_total : AZOS_LOG_DEPTH;
        if (age >= held) {
            (void)AZOS_FAULT_RO(os, (azos_u16)AZOS_FLT_HM_LOG_READ_AGE, azos_u32_to_s32(age));
            st = AZOS_E_PARAM;
        } else {
            *out = os->log[(os->log_total - 1u - age) % AZOS_LOG_DEPTH];
        }
    }
    return st;
}
