/**
 * @file azos_internal.h
 * @brief Services shared between AZOS modules. Not part of the public interface.
 */
#ifndef AZOS_INTERNAL_H
#define AZOS_INTERNAL_H

#include "azos/azos.h"

/** Process index used when no process is running. */
#define AZOS_NO_PROCESS 0xFFu

void azos_hm_raise(azos_t *os, azos_error_t error, azos_u8 partition, azos_u8 process,
                   azos_u32 detail);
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
azos_bool azos_mem_buffer_ok(azos_t *os, const void *addr, azos_u32 len, azos_bool write);

/* Background integrity checks (azos_integrity.c). */
void azos_integrity_step(azos_t *os);

#endif /* AZOS_INTERNAL_H */
