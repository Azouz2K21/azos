/**
 * @file azos_memory.c
 * @brief AZOS memory regions: configuration check, memory protection unit (MPU) programming
 *        at partition switches, and access checks of buffers passed to AZOS services.
 *
 * Each region belongs to one partition, which may read and write it; other partitions may be
 * given read access. Memory that no region covers (stacks, constants, device buffers on the
 * host) is shared. AZOS runs in supervisor mode with access to all memory, so the MPU is
 * reprogrammed only when a different partition is entered.
 */
#include "azos/azos.h"
#include "azos_internal.h"

#define AZOS_FILE_ID AZOS_FILE_KERNEL_MEMORY

/**
 * @brief Whether two address ranges [a, a + an) and [b, b + bn) overlap.
 *
 * @llr LLR-AZOS-MEM-001 Two address ranges shall overlap when each starts before the other
 *      ends.
 * @trace HLR-AZOS-035
 */
static azos_bool ranges_overlap(azos_uptr a, azos_uptr an, azos_uptr b, azos_uptr bn)
{
    return (a < (b + bn)) && (b < (a + an));
}

/**
 * @brief Check the memory region table.
 *
 * @llr LLR-AZOS-MEM-002 The configuration check shall reject more than AZOS_MAX_REGIONS
 *      regions, a missing region table when the count is not zero, and a region with no base,
 *      a size of zero, an end beyond the address space, an owner that is not a partition or a
 *      reader set naming a partition that does not exist.
 * @llr LLR-AZOS-MEM-003 The configuration check shall reject regions that overlap each other,
 *      the AZOS instance or the processor port table.
 * @trace HLR-AZOS-001, HLR-AZOS-035
 */
azos_bool azos_regions_valid(const azos_config_t *cfg, const azos_t *os, const azos_port_t *port)
{
    azos_bool ok = (cfg->n_regions <= AZOS_MAX_REGIONS) &&
              ((cfg->n_regions == 0u) || (cfg->regions != NULL));
    azos_u16 parts = (azos_u16)((1uL << cfg->n_partitions) - 1uL);
    azos_u8 i;
    azos_u8 j;

    for (i = 0u; ok && (i < cfg->n_regions); i++) {
        const azos_region_cfg_t *r = &cfg->regions[i];
        azos_uptr base = (azos_uptr)r->base;
        if ((r->base == NULL) || (r->size == 0u) || (base > (UINTPTR_MAX - (azos_uptr)r->size))) {
            ok = AZOS_FALSE;
        } else if ((r->owner >= cfg->n_partitions) || ((r->readers & (azos_u16)~parts) != 0u)) {
            ok = AZOS_FALSE;
        } else if (ranges_overlap(base, r->size, (azos_uptr)os, sizeof(*os)) ||
                   ranges_overlap(base, r->size, (azos_uptr)port, sizeof(*port))) {
            ok = AZOS_FALSE;
        } else {
            for (j = 0u; ok && (j < i); j++) {
                if (ranges_overlap(base, r->size, (azos_uptr)cfg->regions[j].base,
                                   cfg->regions[j].size)) {
                    ok = AZOS_FALSE;
                }
            }
        }
    }
    return ok;
}

/**
 * @brief Whether a partition may access a block of memory.
 *
 * @llr LLR-AZOS-MEM-004 azos_mem_allowed shall refuse a NULL address, a zero length and a block
 *      that wraps around the end of the address space.
 * @llr LLR-AZOS-MEM-005 Otherwise azos_mem_allowed shall allow every access by
 *      AZOS_NO_PARTITION (supervisor) and every access to memory that no region covers; an
 *      access overlapping a region shall be allowed only when the partition owns the region,
 *      or when it is a read and the partition is one of the region's readers.
 * @llr LLR-AZOS-MEM-006 When it refuses an access azos_mem_allowed shall give, when asked, the
 *      index of the first region refusing it, or 0xFF when the refusal concerns no region.
 * @trace HLR-AZOS-035, HLR-AZOS-037
 *
 * @param[in]  regions   Region table, may be NULL.
 * @param[in]  n_regions Entries in the table.
 * @param[in]  partition Partition making the access, or AZOS_NO_PARTITION.
 * @param[in]  addr      First byte of the block.
 * @param[in]  len       Length of the block in bytes.
 * @param[in]  write     True for a write access.
 * @param[out] region    Refusing region, may be NULL.
 * @return True when the access is allowed.
 */
azos_bool azos_mem_allowed(const azos_region_cfg_t *regions, azos_u8 n_regions, azos_u8 partition,
                      const void *addr, azos_u32 len, azos_bool write, azos_u8 *region)
{
    azos_uptr a = (azos_uptr)addr;
    azos_bool ok = (addr != NULL) && (len > 0u) && (a <= (UINTPTR_MAX - (azos_uptr)len));
    azos_u8 denied = AZOS_FLT_NO_REGION;
    azos_u8 i;

    if (ok && (partition != AZOS_NO_PARTITION) && (regions != NULL)) {
        for (i = 0u; ok && (i < n_regions); i++) {
            const azos_region_cfg_t *r = &regions[i];
            if (ranges_overlap(a, len, (azos_uptr)r->base, r->size) && (r->owner != partition)) {
                azos_bool reader = (partition < AZOS_U16_BITS) &&
                                   ((r->readers & (azos_u16)(1u << partition)) != 0u);
                if (write || !reader) {
                    ok = AZOS_FALSE;
                    denied = i;
                }
            }
        }
    }
    if (!ok && (region != NULL)) {
        *region = denied;
    }
    return ok;
}

/**
 * @brief Set the running partition and process; program the MPU on a partition change.
 *
 * @llr LLR-AZOS-MEM-007 Setting the partition context shall record the running partition and
 *      process. When a partition other than the one the MPU is set for is entered, it shall
 *      call the port's MPU service (when present) with that partition and the region table,
 *      record the partition and count the reprogramming. Returning to AZOS (no partition)
 *      shall not reprogram the MPU.
 * @trace HLR-AZOS-036
 */
void azos_context_set(azos_t *os, azos_u8 partition, azos_u8 process)
{
    os->current_partition = partition;
    os->current_process = process;
    if ((partition != AZOS_NO_PARTITION) && (partition != os->mpu_partition)) {
        if (os->port->mpu_switch != NULL) {
            os->port->mpu_switch(os->port->ctx, partition, os->cfg->regions, os->cfg->n_regions);
        }
        os->mpu_partition = partition;
        os->mpu_switches++;
    }
}

/**
 * @brief Check a buffer passed to an AZOS service by the running partition.
 *
 * @llr LLR-AZOS-MEM-008 A service buffer check shall return AZOS_OK when azos_mem_allowed allows
 *      the running partition the access. Otherwise, while the instance is RUNNING, it shall
 *      report AZOS_ERR_MEMORY (fault AZOS_FLT_MEM_BUFFER) attributed to the running partition and
 *      process, and in any other state record fault AZOS_FLT_MEM_BUFFER, with the refusing region
 *      index (plus 0x100 for a write) as detail, and it shall return AZOS_E_ACCESS.
 * @trace HLR-AZOS-037, HLR-AZOS-038, HLR-AZOS-055
 */
azos_status_t azos_mem_buffer_check(azos_t *os, const void *addr, azos_u32 len, azos_bool write)
{
    azos_status_t st = AZOS_OK;
    azos_u8 region = AZOS_FLT_NO_REGION;
    if (!azos_mem_allowed(os->cfg->regions, os->cfg->n_regions, os->current_partition, addr, len,
                          write, &region)) {
        azos_u32 detail = (azos_u32)region | (write ? AZOS_FLT_DETAIL_WRITE : 0u);
        if (os->state == AZOS_STATE_RUNNING) {
            AZOS_HM_RAISE(os, (azos_u16)AZOS_FLT_MEM_BUFFER, AZOS_ERR_MEMORY,
                          os->current_partition, os->current_process, detail);
        } else {
            (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_MEM_BUFFER, azos_u32_to_s32(detail));
        }
        st = AZOS_E_ACCESS;
    }
    return st;
}

/**
 * @brief Check that the running partition may access a block of memory.
 *
 * For drivers and partitions that pass memory to a device or check a pointer they were given.
 *
 * @llr LLR-AZOS-MEM-009 azos_mem_check shall return AZOS_E_PARAM for a NULL or uninitialised
 *      instance, a NULL address or a zero length, recording fault AZOS_FLT_MEM_CHECK_PARAM
 *      (detail: the length), and otherwise the result of the service buffer check.
 * @trace HLR-AZOS-038
 */
azos_status_t azos_mem_check(azos_t *os, const void *addr, azos_u32 len, azos_bool write)
{
    azos_status_t st = AZOS_OK;
    if ((os == NULL) || (os->cfg == NULL) || (addr == NULL) || (len == 0u)) {
        (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_MEM_CHECK_PARAM, azos_u32_to_s32(len));
        st = AZOS_E_PARAM;
    } else {
        st = azos_mem_buffer_check(os, addr, len, write);
    }
    return st;
}

/**
 * @brief Memory protection fault signalled by the port's MPU fault handler.
 *
 * @llr LLR-AZOS-MEM-010 azos_mem_fault shall ignore a NULL instance or one that is not RUNNING;
 *      otherwise it shall report AZOS_ERR_MEMORY (fault AZOS_FLT_MEM_FAULT) attributed to the
 *      running partition and process, with the index of the first region containing the
 *      address (0xFF when none does) plus 0x100 for a write as detail.
 * @trace HLR-AZOS-038
 */
void azos_mem_fault(azos_t *os, const void *addr, azos_bool write)
{
    azos_u8 i;
    azos_u32 region = AZOS_FLT_NO_REGION;
    if ((os != NULL) && (os->state == AZOS_STATE_RUNNING)) {
        for (i = 0u; (i < os->cfg->n_regions) && (region == AZOS_FLT_NO_REGION); i++) {
            const azos_region_cfg_t *r = &os->cfg->regions[i];
            if (ranges_overlap((azos_uptr)addr, 1u, (azos_uptr)r->base, r->size)) {
                region = i;
            }
        }
        AZOS_HM_RAISE(os, (azos_u16)AZOS_FLT_MEM_FAULT, AZOS_ERR_MEMORY, os->current_partition,
                      os->current_process,
                      region | (write ? AZOS_FLT_DETAIL_WRITE : 0u));
    }
}
