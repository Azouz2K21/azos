/**
 * @file spi.c
 * @brief SPI device frames. See spi.h.
 */
#include <math.h>
#include <stddef.h>

#include "crc.h"
#include "spi.h"

/**
 * @brief Big-endian 16-bit value.
 *
 * @llr LLR-HAL-SPI-001 spi_get_u16 shall return byte 0 times 256 plus byte 1.
 * @trace HLR-HAL-026
 */
uint16_t spi_get_u16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << BP_BITS_PER_BYTE) | (uint16_t)p[BP_BYTE1]);
}

/**
 * @brief Store a big-endian 16-bit value.
 *
 * @llr LLR-HAL-SPI-002 spi_put_u16 shall store the high byte in byte 0 and the low byte in byte 1.
 * @trace HLR-HAL-026
 */
void spi_put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> BP_BITS_PER_BYTE);
    p[BP_BYTE1] = (uint8_t)(v & BP_BYTE_MASK);
}

/**
 * @brief Big-endian 24-bit two's-complement value.
 *
 * @llr LLR-HAL-SPI-003 spi_get_i24 shall return the three bytes, most significant first, as a
 *      24-bit two's-complement integer.
 * @trace HLR-HAL-027
 */
int32_t spi_get_i24(const uint8_t *p)
{
    uint32_t u = ((uint32_t)p[0] << BP_WORD16_BITS) | ((uint32_t)p[BP_BYTE1] << BP_BITS_PER_BYTE) | (uint32_t)p[BP_BYTE2];
    int32_t v = (int32_t)u;
    if ((u & BP_ADS_SIGN) != 0u) {
        v = (int32_t)u - BP_ADS_RANGE;
    }
    return v;
}

/**
 * @brief Store a big-endian 24-bit two's-complement value.
 *
 * @llr LLR-HAL-SPI-004 spi_put_i24 shall store the low 24 bits of the value, most significant
 *      byte first.
 * @trace HLR-HAL-027
 */
void spi_put_i24(uint8_t *p, int32_t v)
{
    uint32_t u = (uint32_t)v;
    p[0] = (uint8_t)((u >> BP_WORD16_BITS) & BP_BYTE_MASK);
    p[BP_BYTE1] = (uint8_t)((u >> BP_BITS_PER_BYTE) & BP_BYTE_MASK);
    p[BP_BYTE2] = (uint8_t)(u & BP_BYTE_MASK);
}

/**
 * @brief IMU burst checksum.
 *
 * @llr LLR-HAL-SPI-005 adis_checksum shall return the 16-bit sum of the 18 bytes given.
 * @trace HLR-HAL-026
 */
uint16_t adis_checksum(const uint8_t *p)
{
    uint16_t s = 0u;
    uint8_t i;
    for (i = 0u; i < BP_ADIS_SUM_BYTES; i++) {
        s = (uint16_t)(s + p[i]);
    }
    return s;
}

/**
 * @brief Bytes the host sends for an IMU burst read.
 *
 * @llr LLR-HAL-SPI-006 adis_burst_request shall fill 22 bytes with the burst command 0x68 0x00
 *      followed by zeros.
 * @trace HLR-HAL-026
 */
void adis_burst_request(uint8_t *tx)
{
    uint8_t i;
    for (i = 0u; i < BP_ADIS_LEN; i++) {
        tx[i] = 0u;
    }
    spi_put_u16(tx, BP_ADIS_CMD_BURST);
}

/**
 * @brief Bytes the IMU returns for a burst read (device side, used by the simulator).
 *
 * @llr LLR-HAL-SPI-007 adis_burst_encode shall fill 22 bytes: two zero bytes, the nine data words
 *      big-endian in the order of spi.h and their checksum.
 * @trace HLR-HAL-026
 */
void adis_burst_encode(const adis_burst_t *b, uint8_t *rx)
{
    uint16_t w[BP_ADIS_WORDS];
    uint8_t i;
    w[BP_ADIS_W_DIAG] = b->diag;
    for (i = 0u; i < BP_ADIS_AXES; i++) {
        w[BP_ADIS_W_GYRO + i] = (uint16_t)b->gyro[i];
        w[BP_ADIS_W_ACCL + i] = (uint16_t)b->accl[i];
    }
    w[BP_ADIS_W_TEMP] = (uint16_t)b->temp;
    w[BP_ADIS_W_CNTR] = b->cntr;
    rx[0] = 0u;
    rx[BP_BYTE1] = 0u;
    for (i = 0u; i < BP_ADIS_W_SUM; i++) {
        spi_put_u16(&rx[BP_ADIS_DATA + (BP_REG_BYTES * i)], w[i]);
    }
    spi_put_u16(&rx[BP_ADIS_DATA + (BP_REG_BYTES * BP_ADIS_W_SUM)], adis_checksum(&rx[BP_ADIS_DATA]));
}

/**
 * @brief Decode an IMU burst.
 *
 * @llr LLR-HAL-SPI-008 adis_burst_decode shall read the words of spi.h from the 22 bytes
 *      received and return true when the checksum word equals the sum of the 18 data bytes.
 * @trace HLR-HAL-026
 */
bool adis_burst_decode(const uint8_t *rx, adis_burst_t *b)
{
    const uint8_t *d = &rx[BP_ADIS_DATA];
    uint8_t i;
    b->diag = spi_get_u16(&d[BP_REG_BYTES * BP_ADIS_W_DIAG]);
    for (i = 0u; i < BP_ADIS_AXES; i++) {
        b->gyro[i] = (int16_t)spi_get_u16(&d[BP_REG_BYTES * (BP_ADIS_W_GYRO + i)]);
        b->accl[i] = (int16_t)spi_get_u16(&d[BP_REG_BYTES * (BP_ADIS_W_ACCL + i)]);
    }
    b->temp = (int16_t)spi_get_u16(&d[BP_REG_BYTES * BP_ADIS_W_TEMP]);
    b->cntr = spi_get_u16(&d[BP_REG_BYTES * BP_ADIS_W_CNTR]);
    return spi_get_u16(&d[BP_REG_BYTES * BP_ADIS_W_SUM]) == adis_checksum(d);
}

/**
 * @brief Bytes the ADC returns (device side, used by the simulator).
 *
 * @llr LLR-HAL-SPI-009 ads_frame_encode shall fill 30 bytes: STATUS in the top 16 bits of word 0,
 *      the eight channel codes as 24-bit words and the CRC-16/CCITT-FALSE of bytes 0-26 in the
 *      top 16 bits of word 9.
 * @trace HLR-HAL-027
 */
void ads_frame_encode(const ads_frame_t *f, uint8_t *rx)
{
    uint8_t i;
    spi_put_u16(rx, f->status);
    rx[BP_BYTE2] = 0u;
    for (i = 0u; i < BP_ADS_CH; i++) {
        spi_put_i24(&rx[BP_ADS_WORD * (i + 1u)], f->ch[i]);
    }
    spi_put_u16(&rx[BP_ADS_CRC_AT], hal_crc16_ccitt(rx, BP_ADS_CRC_BYTES));
    rx[BP_ADS_CRC_AT + BP_BYTE2] = 0u;
}

/**
 * @brief Decode an ADC frame.
 *
 * @llr LLR-HAL-SPI-010 ads_frame_decode shall read STATUS and the eight channel codes and return
 *      true when the CRC word equals the CRC-16/CCITT-FALSE of bytes 0-26.
 * @trace HLR-HAL-027
 */
bool ads_frame_decode(const uint8_t *rx, ads_frame_t *f)
{
    uint8_t i;
    f->status = spi_get_u16(rx);
    for (i = 0u; i < BP_ADS_CH; i++) {
        f->ch[i] = spi_get_i24(&rx[BP_ADS_WORD * (i + 1u)]);
    }
    return spi_get_u16(&rx[BP_ADS_CRC_AT]) == hal_crc16_ccitt(rx, BP_ADS_CRC_BYTES);
}

/**
 * @brief ADC code to volts.
 *
 * @llr LLR-HAL-SPI-011 ads_volts shall return code x 1.2 V / 2^23.
 * @trace HLR-HAL-027
 */
float ads_volts(int32_t code)
{
    return ((float)code * BP_ADS_FS_V) / BP_ADS_FS_CODE;
}

/**
 * @brief Volts to ADC code (device side).
 *
 * @llr LLR-HAL-SPI-012 ads_code shall return volts x 2^23 / 1.2 V rounded to the nearest integer
 *      and limited to the 24-bit range.
 * @trace HLR-HAL-027
 */
int32_t ads_code(float volts)
{
    float c = floorf(((volts * BP_ADS_FS_CODE) / BP_ADS_FS_V) + BP_HALF);
    if (c > BP_ADS_CODE_MAX) {
        c = BP_ADS_CODE_MAX;
    }
    if (c < BP_ADS_CODE_MIN) {
        c = BP_ADS_CODE_MIN;
    }
    return (int32_t)c;
}

/**
 * @brief Bytes the magnetometer returns (device side, used by the simulator).
 *
 * @llr LLR-HAL-SPI-013 mag_frame_encode shall fill 15 bytes: a zero byte, STATUS, X, Y, Z as
 *      24-bit words, TEMP as a 16-bit word and the CRC-16/CCITT-FALSE of STATUS .. TEMP.
 * @trace HLR-HAL-026
 */
void mag_frame_encode(const mag_frame_t *m, uint8_t *rx)
{
    uint8_t i;
    rx[0] = 0u;
    rx[BP_MAG_STATUS] = m->status;
    for (i = 0u; i < BP_ADIS_AXES; i++) {
        spi_put_i24(&rx[BP_MAG_X + (BP_ADS_WORD * i)], m->xyz[i]);
    }
    spi_put_u16(&rx[BP_MAG_TEMP], (uint16_t)m->temp);
    spi_put_u16(&rx[BP_MAG_CRC], hal_crc16_ccitt(&rx[BP_MAG_STATUS], BP_MAG_CRC_BYTES));
}

/**
 * @brief Decode a magnetometer frame.
 *
 * @llr LLR-HAL-SPI-014 mag_frame_decode shall read STATUS, X, Y, Z and TEMP and return true when
 *      the CRC equals the CRC-16/CCITT-FALSE of STATUS .. TEMP.
 * @trace HLR-HAL-026
 */
bool mag_frame_decode(const uint8_t *rx, mag_frame_t *m)
{
    uint8_t i;
    m->status = rx[BP_MAG_STATUS];
    for (i = 0u; i < BP_ADIS_AXES; i++) {
        m->xyz[i] = spi_get_i24(&rx[BP_MAG_X + (BP_ADS_WORD * i)]);
    }
    m->temp = (int16_t)spi_get_u16(&rx[BP_MAG_TEMP]);
    return spi_get_u16(&rx[BP_MAG_CRC]) == hal_crc16_ccitt(&rx[BP_MAG_STATUS], BP_MAG_CRC_BYTES);
}
