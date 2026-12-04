/**
 * @file i2c.h
 * @brief I2C transactions and register conversions of the lane board devices: power monitor
 *        (INA226-like, 0x40), temperature sensor (TMP117-like, 0x48) and FRAM (FM24CL64-like,
 *        0x50, 8 KiB, two address bytes). Registers are 16 bits, big-endian.
 *
 * A register read is two messages: a write of the register pointer and a read of two bytes
 * (repeated START). A FRAM read is a write of the two address bytes then a read; a FRAM write is
 * one write of the address bytes followed by the data. Constants: bus_params.h.
 * Requirements: HLR-HAL-028.
 */
#ifndef HAL_I2C_H
#define HAL_I2C_H

#include "azos/azos_types.h"

#include "bus_params.h"

#ifdef __cplusplus
extern "C" {
#endif

/** One message of an I2C transaction. */
typedef struct {
    azos_u8 addr;   /**< 7-bit device address. */
    azos_u8 flags;  /**< BP_I2C_RD for a read. */
    azos_u16 len;   /**< Bytes. */
    azos_u8 *buf;   /**< Data written or read. */
} hal_i2c_msg_t;

void i2c_reg_read_msgs(hal_i2c_msg_t *m, azos_u8 addr, azos_u8 *ptr, azos_u8 *data);
void i2c_fram_msgs(hal_i2c_msg_t *m, azos_u8 *hdr, azos_u16 mem, azos_u8 *data, azos_u16 len, azos_bool rd);
azos_f32 ina226_volts(azos_u16 raw);
azos_f32 ina226_amps(azos_u16 raw);
azos_u16 ina226_raw_volts(azos_f32 v);
azos_u16 ina226_raw_amps(azos_f32 a);
azos_f32 tmp117_celsius(azos_u16 raw);
azos_u16 tmp117_raw(azos_f32 c);

#ifdef __cplusplus
}
#endif

#endif /* HAL_I2C_H */
