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

#endif /* AZOS_INTERNAL_H */
