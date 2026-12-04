/**
 * @file azos_partition.c
 * @brief AZOS partition modes, start and restart.
 */
#include <string.h>

#include "azos/azos.h"
#include "azos_internal.h"

#define AZOS_FILE_ID AZOS_FILE_KERNEL_PARTITION

/**
 * @brief Start one partition.
 *
 * @llr LLR-AZOS-PAR-001 Starting a partition shall set its mode to COLD_START or WARM_START
 *      according to the start kind, call its initialisation hook (when present) in the
 *      partition's context (LLR-AZOS-MEM-007) and then restore the previous context, clear its
 *      error counts and its restart request, and then set its mode to NORMAL.
 * @llr LLR-AZOS-PAR-002 A warm start shall add one to the partition's restart count.
 * @trace HLR-AZOS-008, HLR-AZOS-036
 */
void azos_partition_start(azos_t *os, azos_u8 partition, azos_start_t start)
{
    const azos_partition_cfg_t *p = &os->cfg->partitions[partition];
    azos_partition_state_t *ps = &os->part[partition];
    azos_u8 saved = os->current_partition;
    azos_u8 saved_process = os->current_process;

    ps->mode = (start == AZOS_START_COLD) ? AZOS_PART_COLD_START : AZOS_PART_WARM_START;
    if (p->init != NULL) {
        azos_context_set(os, partition, AZOS_NO_PROCESS);
        p->init(p->arg, start);
        azos_context_set(os, saved, saved_process);
    }
    (void)memset(ps->err_count, 0, sizeof(ps->err_count));
    ps->restart_pending = AZOS_FALSE;
    if (start == AZOS_START_WARM) {
        ps->restarts++;
    }
    ps->mode = AZOS_PART_NORMAL;
}

/**
 * @brief Carry out requested partition restarts.
 *
 * @llr LLR-AZOS-PAR-003 AZOS shall warm-start every partition with a pending restart request
 *      that is not IDLE, after the tick's process releases.
 * @trace HLR-AZOS-008, HLR-AZOS-012
 */
void azos_partition_apply_restarts(azos_t *os)
{
    azos_u8 i;
    for (i = 0u; i < os->cfg->n_partitions; i++) {
        if (os->part[i].restart_pending) {
            if (os->part[i].mode != AZOS_PART_IDLE) {
                azos_partition_start(os, i, AZOS_START_WARM);
            } else {
                os->part[i].restart_pending = AZOS_FALSE;
            }
        }
    }
}

/**
 * @brief Check that the caller may change a partition's mode.
 *
 * @llr LLR-AZOS-PAR-004 A partition mode change shall be allowed only when called from outside
 *      any partition or from the same partition.
 * @trace HLR-AZOS-011
 */
static azos_bool mode_change_allowed(const azos_t *os, azos_u8 partition)
{
    return (os->current_partition == AZOS_NO_PARTITION) || (os->current_partition == partition);
}

/**
 * @brief Partition operating mode.
 *
 * @llr LLR-AZOS-PAR-005 azos_partition_mode shall return the mode of the partition, or IDLE for
 *      a NULL instance or an invalid index.
 * @trace HLR-AZOS-008
 */
azos_part_mode_t azos_partition_mode(const azos_t *os, azos_u8 partition)
{
    azos_part_mode_t m = AZOS_PART_IDLE;
    if ((os != NULL) && (os->cfg != NULL) && (partition < os->cfg->n_partitions)) {
        m = os->part[partition].mode;
    }
    return m;
}

/**
 * @brief Request a warm start of a partition.
 *
 * @llr LLR-AZOS-PAR-006 azos_partition_restart shall return AZOS_E_PARAM for a NULL or
 *      uninitialised instance or an invalid index, recording fault AZOS_FLT_PART_RESTART_PARAM,
 *      and AZOS_E_ACCESS when called from another partition, recording fault
 *      AZOS_FLT_PART_RESTART_ACCESS (detail of both: the index).
 * @llr LLR-AZOS-PAR-007 Otherwise it shall set the partition's mode to WARM_START-pending:
 *      the restart is applied at the end of the current tick when called during a tick,
 *      immediately otherwise. An IDLE partition is restarted as well.
 * @trace HLR-AZOS-008
 */
azos_status_t azos_partition_restart(azos_t *os, azos_u8 partition)
{
    azos_status_t st = AZOS_OK;
    if ((os == NULL) || (os->cfg == NULL) || (partition >= os->cfg->n_partitions)) {
        (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_PART_RESTART_PARAM, (azos_s32)partition);
        st = AZOS_E_PARAM;
    } else if (!mode_change_allowed(os, partition)) {
        (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_PART_RESTART_ACCESS, (azos_s32)partition);
        st = AZOS_E_ACCESS;
    } else if (os->busy) {
        if (os->part[partition].mode == AZOS_PART_IDLE) {
            os->part[partition].mode = AZOS_PART_WARM_START;
        }
        os->part[partition].restart_pending = AZOS_TRUE;
    } else {
        azos_partition_start(os, partition, AZOS_START_WARM);
    }
    return st;
}

/**
 * @brief Stop a partition.
 *
 * @llr LLR-AZOS-PAR-008 azos_partition_stop shall return AZOS_E_PARAM for a NULL or
 *      uninitialised instance or an invalid index, recording fault AZOS_FLT_PART_STOP_PARAM,
 *      AZOS_E_ACCESS when called from another partition, recording fault
 *      AZOS_FLT_PART_STOP_ACCESS (detail of both: the index), and otherwise set the partition's
 *      mode to IDLE and cancel any restart.
 * @trace HLR-AZOS-008
 */
azos_status_t azos_partition_stop(azos_t *os, azos_u8 partition)
{
    azos_status_t st = AZOS_OK;
    if ((os == NULL) || (os->cfg == NULL) || (partition >= os->cfg->n_partitions)) {
        (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_PART_STOP_PARAM, (azos_s32)partition);
        st = AZOS_E_PARAM;
    } else if (!mode_change_allowed(os, partition)) {
        (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_PART_STOP_ACCESS, (azos_s32)partition);
        st = AZOS_E_ACCESS;
    } else {
        os->part[partition].mode = AZOS_PART_IDLE;
        os->part[partition].restart_pending = AZOS_FALSE;
    }
    return st;
}
