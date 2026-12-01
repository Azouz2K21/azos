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

#include <stdbool.h>
#include <stdint.h>

#include "bus_params.h"

#ifdef __cplusplus
extern "C" {
#endif

/** One message of an I2C transaction. */
typedef struct {
    uint8_t addr;   /**< 7-bit device address. */
    uint8_t flags;  /**< BP_I2C_RD for a read. */
    uint16_t len;   /**< Bytes. */
    uint8_t *buf;   /**< Data written or read. */
} hal_i2c_msg_t;

void i2c_reg_read_msgs(hal_i2c_msg_t *m, uint8_t addr, uint8_t *ptr, uint8_t *data);
void i2c_fram_msgs(hal_i2c_msg_t *m, uint8_t *hdr, uint16_t mem, uint8_t *data, uint16_t len, bool rd);
float ina226_volts(uint16_t raw);
float ina226_amps(uint16_t raw);
uint16_t ina226_raw_volts(float v);
uint16_t ina226_raw_amps(float a);
float tmp117_celsius(uint16_t raw);
uint16_t tmp117_raw(float c);

#ifdef __cplusplus
}
#endif

#endif /* HAL_I2C_H */
