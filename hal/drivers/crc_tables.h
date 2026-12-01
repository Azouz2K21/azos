/**
 * @file crc_tables.h
 * @brief Constant lookup tables of the bus check sequences (crc.c). Data only.
 */
#ifndef HAL_CRC_TABLES_H
#define HAL_CRC_TABLES_H

#include "azos/azos_types.h"
#include "bus_params.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Entries of the CRC-32 nibble table: one per value of a 4-bit nibble. */
#define HAL_CRC32_NIBBLE_ENTRIES (BP_NIBBLE_MASK + 1u)

/** CRC-32 (ISO-HDLC, reflected) of each value of a 4-bit nibble, used by hal_crc32_update. */
extern const azos_u32 hal_crc32_nibble[HAL_CRC32_NIBBLE_ENTRIES];

#ifdef __cplusplus
}
#endif

#endif /* HAL_CRC_TABLES_H */
