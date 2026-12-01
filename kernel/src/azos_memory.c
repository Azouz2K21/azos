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

/** Region index reported when a refusal does not concern a region. */
#define NO_REGION 0xFFu

/** Detail flag of a memory error caused by a write. */
#define DETAIL_WRITE 0x100u

/**
 * @brief Whether two address ranges [a, a + an) and [b, b + bn) overlap.
 *
 * @llr LLR-AZOS-MEM-001 Two address ranges shall overlap when each starts before the other
 *      ends.
 * @trace HLR-AZOS-035
 */
static bool ranges_overlap(uintptr_t a, uintptr_t an, uintptr_t b, uintptr_t bn)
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
bool azos_regions_valid(const azos_config_t *cfg, const azos_t *os, const azos_port_t *port)
{
    bool ok = (cfg->n_regions <= AZOS_MAX_REGIONS) &&
              ((cfg->n_regions == 0u) || (cfg->regions != NULL));
    uint16_t parts = (uint16_t)((1uL << cfg->n_partitions) - 1uL);
    uint8_t i;
    uint8_t j;

    for (i = 0u; ok && (i < cfg->n_regions); i++) {
        const azos_region_cfg_t *r = &cfg->regions[i];
        uintptr_t base = (uintptr_t)r->base;
        if ((r->base == NULL) || (r->size == 0u) || (base > (UINTPTR_MAX - (uintptr_t)r->size))) {
            ok = false;
        } else if ((r->owner >= cfg->n_partitions) || ((r->readers & (uint16_t)~parts) != 0u)) {
            ok = false;
        } else if (ranges_overlap(base, r->size, (uintptr_t)os, sizeof(*os)) ||
                   ranges_overlap(base, r->size, (uintptr_t)port, sizeof(*port))) {
            ok = false;
        } else {
            for (j = 0u; ok && (j < i); j++) {
                if (ranges_overlap(base, r->size, (uintptr_t)cfg->regions[j].base,
                                   cfg->regions[j].size)) {
                    ok = false;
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
bool azos_mem_allowed(const azos_region_cfg_t *regions, uint8_t n_regions, uint8_t partition,
                      const void *addr, uint32_t len, bool write, uint8_t *region)
{
    uintptr_t a = (uintptr_t)addr;
    bool ok = (addr != NULL) && (len > 0u) && (a <= (UINTPTR_MAX - (uintptr_t)len));
    uint8_t denied = NO_REGION;
    uint8_t i;

    if (ok && (partition != AZOS_NO_PARTITION) && (regions != NULL)) {
        for (i = 0u; ok && (i < n_regions); i++) {
            const azos_region_cfg_t *r = &regions[i];
            if (ranges_overlap(a, len, (uintptr_t)r->base, r->size) && (r->owner != partition)) {
                bool reader = (partition < 16u) && ((r->readers & (uint16_t)(1u << partition)) != 0u);
                if (write || !reader) {
                    ok = false;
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
void azos_context_set(azos_t *os, uint8_t partition, uint8_t process)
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
 * @llr LLR-AZOS-MEM-008 A service buffer check shall pass when azos_mem_allowed allows the
 *      running partition the access. Otherwise, while the instance is RUNNING, it shall report
 *      AZOS_ERR_MEMORY attributed to the running partition and process, with the refusing
 *      region index (plus 0x100 for a write) as detail, and it shall fail.
 * @trace HLR-AZOS-037, HLR-AZOS-038
 */
bool azos_mem_buffer_ok(azos_t *os, const void *addr, uint32_t len, bool write)
{
    uint8_t region = NO_REGION;
    bool ok = azos_mem_allowed(os->cfg->regions, os->cfg->n_regions, os->current_partition, addr,
                               len, write, &region);
    if (!ok && (os->state == AZOS_STATE_RUNNING)) {
        azos_hm_raise(os, AZOS_ERR_MEMORY, os->current_partition, os->current_process,
                      (uint32_t)region | (write ? DETAIL_WRITE : 0u));
    }
    return ok;
}

/**
 * @brief Check that the running partition may access a block of memory.
 *
 * For drivers and partitions that pass memory to a device or check a pointer they were given.
 *
 * @llr LLR-AZOS-MEM-009 azos_mem_check shall return AZOS_E_PARAM for a NULL or uninitialised
 *      instance, a NULL address or a zero length, AZOS_E_ACCESS when the service buffer check
 *      fails, and AZOS_OK otherwise.
 * @trace HLR-AZOS-038
 */
azos_status_t azos_mem_check(azos_t *os, const void *addr, uint32_t len, bool write)
{
    azos_status_t st = AZOS_OK;
    if ((os == NULL) || (os->cfg == NULL) || (addr == NULL) || (len == 0u)) {
        st = AZOS_E_PARAM;
    } else if (!azos_mem_buffer_ok(os, addr, len, write)) {
        st = AZOS_E_ACCESS;
    } else {
        /* allowed */
    }
    return st;
}

/**
 * @brief Memory protection fault signalled by the port's MPU fault handler.
 *
 * @llr LLR-AZOS-MEM-010 azos_mem_fault shall ignore a NULL instance or one that is not RUNNING;
 *      otherwise it shall report AZOS_ERR_MEMORY attributed to the running partition and
 *      process, with the index of the first region containing the address (0xFF when none
 *      does) plus 0x100 for a write as detail.
 * @trace HLR-AZOS-038
 */
void azos_mem_fault(azos_t *os, const void *addr, bool write)
{
    uint8_t i;
    uint32_t region = NO_REGION;
    if ((os != NULL) && (os->state == AZOS_STATE_RUNNING)) {
        for (i = 0u; (i < os->cfg->n_regions) && (region == NO_REGION); i++) {
            const azos_region_cfg_t *r = &os->cfg->regions[i];
            if (ranges_overlap((uintptr_t)addr, 1u, (uintptr_t)r->base, r->size)) {
                region = i;
            }
        }
        azos_hm_raise(os, AZOS_ERR_MEMORY, os->current_partition, os->current_process,
                      region | (write ? DETAIL_WRITE : 0u));
    }
}
