/**
 * @file azos_internal.h
 * @brief Services shared between AZOS modules. Not part of the public interface.
 */
#ifndef AZOS_INTERNAL_H
#define AZOS_INTERNAL_H

#include "azos/azos.h"

/** Process index used when no process is running. */
#define AZOS_NO_PROCESS AZOS_U8_MAX

void azos_hm_raise(azos_t *os, azos_u16 code, azos_error_t error, azos_u8 partition,
                   azos_u8 process, azos_u32 detail, const azos_site_t *site);

/** Raise an error detected here: fault code, error class, partition, process and detail. */
#define AZOS_HM_RAISE(os, code, error, partition, process, detail) \
    azos_hm_raise((os), (code), (error), (partition), (process), (detail), AZOS_SITE)

azos_bool azos_hm_rules_valid(const azos_hm_rule_t *rules, azos_bool module_level);
void azos_partition_apply_restarts(azos_t *os);
void azos_partition_start(azos_t *os, azos_u8 partition, azos_start_t start);
azos_u32 azos_ports_pool_size(const azos_config_t *cfg);
void azos_ports_layout(azos_t *os);
azos_u32 azos_config_crc(const azos_config_t *cfg);

/* Module schedules (azos_schedule.c). */
azos_bool azos_schedule_fits(const azos_config_t *cfg, azos_u64 processes, const azos_u16 *windows);
azos_bool azos_schedules_valid(const azos_config_t *cfg);
azos_bool azos_schedule_has_process(const azos_t *os, azos_u8 process);
azos_bool azos_schedule_has_slack(const azos_t *os, azos_u8 slack);
void azos_schedule_apply(azos_t *os);

/* Memory regions and partition context (azos_memory.c). */
azos_bool azos_regions_valid(const azos_config_t *cfg, const azos_t *os, const azos_port_t *port);
void azos_context_set(azos_t *os, azos_u8 partition, azos_u8 process);
azos_status_t azos_mem_buffer_check(azos_t *os, const void *addr, azos_u32 len, azos_bool write);

/* Continuous built-in tests (azos_cbit.c). */
void azos_cbit_init(azos_t *os);
void azos_cbit_step(azos_t *os);
void azos_cbit_wdg_serviced(azos_t *os);
azos_bool azos_config_table(const azos_config_t *cfg, azos_u32 k, const void **data,
                            azos_size *len);
azos_u32 azos_ram_area(azos_t *os, azos_u8 area, azos_u8 **base);

/* Fault log (azos_faults.c). */
azos_bool azos_fault_at(azos_t *os, azos_u16 code, azos_u8 partition, azos_u8 process,
                        azos_s32 detail, const azos_site_t *site);
azos_bool azos_fault_raise_ro(const azos_t *os, azos_u16 code, azos_s32 detail,
                              const azos_site_t *site);

/** Record a fault detected here by a service that only reads the instance (azos_fault_raise_ro). */
#define AZOS_FAULT_RO(os, code, detail) azos_fault_raise_ro((os), (code), (detail), AZOS_SITE)
azos_bool azos_faults_valid(const azos_config_t *cfg);
void azos_fault_init(azos_t *os);
void azos_fault_nvm_step(azos_t *os);

/** Number of entries of the CRC-32 byte table: one per byte value. */
#define AZOS_CRC32_TABLE_SIZE (AZOS_U8_MAX + 1u)

/** CRC-32 of each byte value (IEEE 802.3, reflected polynomial 0xEDB88320); in azos_tables.c. */
extern const azos_u32 azos_crc32_table[AZOS_CRC32_TABLE_SIZE];

#endif /* AZOS_INTERNAL_H */
