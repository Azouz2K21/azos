/**
 * @file crc.h
 * @brief Cyclic redundancy checks used by the avionics data buses.
 *
 * | Function            | Catalogue name     | Poly       | Init   | Refl. | XorOut | Check ("123456789") | Used by |
 * |---------------------|--------------------|------------|--------|-------|--------|---------------------|---------|
 * | hal_crc8_j1850      | CRC-8/SAE-J1850    | 0x1D       | 0xFF   | no    | 0xFF   | 0x4B                | CAN end-to-end protection |
 * | hal_crc15_can       | CRC-15/CAN         | 0x4599     | 0      | no    | 0      | 0x059E              | CAN frame check sequence |
 * | hal_crc16_ccitt     | CRC-16/CCITT-FALSE | 0x1021     | 0xFFFF | no    | 0      | 0x29B1              | SPI analogue-input and magnetometer frames |
 * | hal_crc32           | CRC-32 (ISO-HDLC)  | 0x04C11DB7 | ~0     | yes   | ~0     | 0xCBF43926          | CCDL HDLC frame check sequence, NVM pages |
 *
 * Parameters follow the Rocksoft model (width, poly, init, refin, refout, xorout). Constants:
 * bus_params.h (BP_CRC*). Requirements: HLR-HAL-034.
 */
#ifndef HAL_CRC_H
#define HAL_CRC_H

#include "azos/azos_types.h"

#ifdef __cplusplus
extern "C" {
#endif

azos_u8 hal_crc8_j1850_update(azos_u8 reg, const azos_u8 *data, azos_u32 len);
azos_u8 hal_crc8_j1850(const azos_u8 *data, azos_u32 len);
azos_u16 hal_crc15_can_bits(const azos_u8 *bits, azos_u32 nbits);
azos_u16 hal_crc15_can(const azos_u8 *data, azos_u32 len);
azos_u16 hal_crc16_ccitt(const azos_u8 *data, azos_u32 len);
azos_u32 hal_crc32_update(azos_u32 crc, const azos_u8 *data, azos_u32 len);
azos_u32 hal_crc32(const azos_u8 *data, azos_u32 len);

#ifdef __cplusplus
}
#endif

#endif /* HAL_CRC_H */
