/**
 * @file i2c.c
 * @brief I2C transactions and register conversions of the lane board devices. See i2c.h.
 */
#include <math.h>
#include <stddef.h>

#include "i2c.h"

/**
 * @brief Messages of a register read.
 *
 * @llr LLR-HAL-I2C-001 i2c_reg_read_msgs shall set message 0 to a one-byte write of the register
 *      pointer (stored in ptr[0]) and message 1 to a two-byte read into data, both to the address.
 * @trace HLR-HAL-028
 */
void i2c_reg_read_msgs(hal_i2c_msg_t *m, azos_u8 addr, azos_u8 *ptr, azos_u8 *data)
{
    m[0].addr = addr;
    m[0].flags = 0u;
    m[0].len = 1u;
    m[0].buf = ptr;
    m[1].addr = addr;
    m[1].flags = BP_I2C_RD;
    m[1].len = BP_REG_BYTES;
    m[1].buf = data;
}

/**
 * @brief Messages of a FRAM access.
 *
 * @llr LLR-HAL-I2C-002 i2c_fram_msgs shall store the memory address big-endian in hdr and set
 *      message 0 to a write of the two address bytes and message 1 to a read (rd) or write of the
 *      len data bytes, both to the FRAM address.
 * @trace HLR-HAL-028
 */
void i2c_fram_msgs(hal_i2c_msg_t *m, azos_u8 *hdr, azos_u16 mem, azos_u8 *data, azos_u16 len, azos_bool rd)
{
    hdr[0] = (azos_u8)(mem >> BP_BITS_PER_BYTE);
    hdr[BP_BYTE1] = (azos_u8)(mem & BP_BYTE_MASK);
    m[0].addr = BP_I2C_ADDR_FRAM;
    m[0].flags = 0u;
    m[0].len = BP_FRAM_ADDR_BYTES;
    m[0].buf = hdr;
    m[1].addr = BP_I2C_ADDR_FRAM;
    m[1].flags = rd ? BP_I2C_RD : 0u;
    m[1].len = len;
    m[1].buf = data;
}

/**
 * @brief Power monitor bus voltage.
 *
 * @llr LLR-HAL-I2C-003 ina226_volts shall return the raw bus voltage register times 1.25 mV.
 * @trace HLR-HAL-028
 */
azos_f32 ina226_volts(azos_u16 raw)
{
    return (azos_f32)raw * BP_INA226_VBUS_LSB;
}

/**
 * @brief Power monitor current.
 *
 * @llr LLR-HAL-I2C-004 ina226_amps shall return the current register as a 16-bit two's-complement
 *      value times 0.1 mA.
 * @trace HLR-HAL-028
 */
azos_f32 ina226_amps(azos_u16 raw)
{
    return (azos_f32)(azos_s16)raw * BP_INA226_CUR_LSB;
}

/**
 * @brief Bus voltage register for a voltage (device side).
 *
 * @llr LLR-HAL-I2C-005 ina226_raw_volts shall return the voltage / 1.25 mV rounded and limited
 *      to 0..32767.
 * @trace HLR-HAL-028
 */
azos_u16 ina226_raw_volts(azos_f32 v)
{
    azos_f32 c = floorf((v / BP_INA226_VBUS_LSB) + BP_HALF);
    if (c < 0.0f) {
        c = 0.0f;
    }
    if (c > BP_I16_MAX) {
        c = BP_I16_MAX;
    }
    return (azos_u16)c;
}

/**
 * @brief Current register for a current (device side).
 *
 * @llr LLR-HAL-I2C-006 ina226_raw_amps shall return the current / 0.1 mA rounded and limited to
 *      the 16-bit two's-complement range.
 * @trace HLR-HAL-028
 */
azos_u16 ina226_raw_amps(azos_f32 a)
{
    azos_f32 c = floorf((a / BP_INA226_CUR_LSB) + BP_HALF);
    if (c < BP_I16_MIN) {
        c = BP_I16_MIN;
    }
    if (c > BP_I16_MAX) {
        c = BP_I16_MAX;
    }
    return (azos_u16)(azos_s16)c;
}

/**
 * @brief Temperature sensor reading.
 *
 * @llr LLR-HAL-I2C-007 tmp117_celsius shall return the register as a 16-bit two's-complement value
 *      times 7.8125 m deg C.
 * @trace HLR-HAL-028
 */
azos_f32 tmp117_celsius(azos_u16 raw)
{
    return (azos_f32)(azos_s16)raw * BP_TMP117_LSB_C;
}

/**
 * @brief Temperature register for a temperature (device side).
 *
 * @llr LLR-HAL-I2C-008 tmp117_raw shall return the temperature / 7.8125 m deg C rounded and
 *      limited to the 16-bit two's-complement range.
 * @trace HLR-HAL-028
 */
azos_u16 tmp117_raw(azos_f32 c)
{
    azos_f32 r = floorf((c / BP_TMP117_LSB_C) + BP_HALF);
    if (r < BP_I16_MIN) {
        r = BP_I16_MIN;
    }
    if (r > BP_I16_MAX) {
        r = BP_I16_MAX;
    }
    return (azos_u16)(azos_s16)r;
}
