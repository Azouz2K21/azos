/**
 * @file azos_internal.h
 * @brief Services shared between AZOS modules. Not part of the public interface.
 */
#ifndef AZOS_INTERNAL_H
#define AZOS_INTERNAL_H

#include "azos/azos.h"

/** Process index used when no process is running. */
#define AZOS_NO_PROCESS 0xFFu

void azos_hm_raise(azos_t *os, azos_error_t error, uint8_t partition, uint8_t process,
                   uint32_t detail);
bool azos_hm_rules_valid(const azos_hm_rule_t *rules, bool module_level);
void azos_partition_apply_restarts(azos_t *os);
void azos_partition_start(azos_t *os, uint8_t partition, azos_start_t start);
uint32_t azos_ports_pool_size(const azos_config_t *cfg);
void azos_ports_layout(azos_t *os);
uint32_t azos_config_crc(const azos_config_t *cfg);

/* Module schedules (azos_schedule.c). */
bool azos_schedule_fits(const azos_config_t *cfg, uint64_t processes, const uint16_t *windows);
bool azos_schedules_valid(const azos_config_t *cfg);
bool azos_schedule_has_process(const azos_t *os, uint8_t process);
bool azos_schedule_has_slack(const azos_t *os, uint8_t slack);
void azos_schedule_apply(azos_t *os);

/* Memory regions and partition context (azos_memory.c). */
bool azos_regions_valid(const azos_config_t *cfg, const azos_t *os, const azos_port_t *port);
void azos_context_set(azos_t *os, uint8_t partition, uint8_t process);
bool azos_mem_buffer_ok(azos_t *os, const void *addr, uint32_t len, bool write);

/* Background integrity checks (azos_integrity.c). */
void azos_integrity_step(azos_t *os);

#endif /* AZOS_INTERNAL_H */
