/**
 * @file crc_tables.c
 * @brief Constant lookup tables of the bus check sequences (crc.c). Data only: no functions.
 *
 * Kept apart from the code so that every value in the code is named, and the tables can be
 * checked against their generator (tools/check_rules.py treats *_tables.c as a data file).
 */
#include "crc_tables.h"

/** CRC-32 (reflected polynomial 0xEDB88320) of each value of a 4-bit nibble. */
const azos_u32 hal_crc32_nibble[HAL_CRC32_NIBBLE_ENTRIES] = {
    0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu, 0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
    0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu, 0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu
};
