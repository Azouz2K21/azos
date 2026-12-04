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
azos_u16 spi_get_u16(const azos_u8 *p)
{
    return (azos_u16)(((azos_u16)p[0] << BP_BITS_PER_BYTE) | (azos_u16)p[BP_BYTE1]);
}

/**
 * @brief Store a big-endian 16-bit value.
 *
 * @llr LLR-HAL-SPI-002 spi_put_u16 shall store the high byte in byte 0 and the low byte in byte 1.
 * @trace HLR-HAL-026
 */
void spi_put_u16(azos_u8 *p, azos_u16 v)
{
    p[0] = (azos_u8)(v >> BP_BITS_PER_BYTE);
    p[BP_BYTE1] = (azos_u8)(v & BP_BYTE_MASK);
}

/**
 * @brief Big-endian 24-bit two's-complement value.
 *
 * @llr LLR-HAL-SPI-003 spi_get_i24 shall return the three bytes, most significant first, as a
 *      24-bit two's-complement integer.
 * @trace HLR-HAL-027
 */
azos_s32 spi_get_i24(const azos_u8 *p)
{
    azos_u32 u = ((azos_u32)p[0] << BP_WORD16_BITS) | ((azos_u32)p[BP_BYTE1] << BP_BITS_PER_BYTE) | (azos_u32)p[BP_BYTE2];
    azos_s32 v = (azos_s32)u;
    if ((u & BP_ADS_SIGN) != 0u) {
        v = (azos_s32)u - BP_ADS_RANGE;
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
void spi_put_i24(azos_u8 *p, azos_s32 v)
{
    azos_u32 u = (azos_u32)v;
    p[0] = (azos_u8)((u >> BP_WORD16_BITS) & BP_BYTE_MASK);
    p[BP_BYTE1] = (azos_u8)((u >> BP_BITS_PER_BYTE) & BP_BYTE_MASK);
    p[BP_BYTE2] = (azos_u8)(u & BP_BYTE_MASK);
}

/**
 * @brief IMU burst checksum.
 *
 * @llr LLR-HAL-SPI-005 adis_checksum shall return the 16-bit sum of the 18 bytes given.
 * @trace HLR-HAL-026
 */
azos_u16 adis_checksum(const azos_u8 *p)
{
    azos_u16 s = 0u;
    azos_u8 i;
    for (i = 0u; i < BP_ADIS_SUM_BYTES; i++) {
        s = (azos_u16)(s + p[i]);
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
void adis_burst_request(azos_u8 *tx)
{
    azos_u8 i;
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
void adis_burst_encode(const adis_burst_t *b, azos_u8 *rx)
{
    azos_u16 w[BP_ADIS_WORDS];
    azos_u8 i;
    w[BP_ADIS_W_DIAG] = b->diag;
    for (i = 0u; i < BP_ADIS_AXES; i++) {
        w[BP_ADIS_W_GYRO + i] = (azos_u16)b->gyro[i];
        w[BP_ADIS_W_ACCL + i] = (azos_u16)b->accl[i];
    }
    w[BP_ADIS_W_TEMP] = (azos_u16)b->temp;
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
azos_bool adis_burst_decode(const azos_u8 *rx, adis_burst_t *b)
{
    const azos_u8 *d = &rx[BP_ADIS_DATA];
    azos_u8 i;
    b->diag = spi_get_u16(&d[BP_REG_BYTES * BP_ADIS_W_DIAG]);
    for (i = 0u; i < BP_ADIS_AXES; i++) {
        b->gyro[i] = (azos_s16)spi_get_u16(&d[BP_REG_BYTES * (BP_ADIS_W_GYRO + i)]);
        b->accl[i] = (azos_s16)spi_get_u16(&d[BP_REG_BYTES * (BP_ADIS_W_ACCL + i)]);
    }
    b->temp = (azos_s16)spi_get_u16(&d[BP_REG_BYTES * BP_ADIS_W_TEMP]);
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
void ads_frame_encode(const ads_frame_t *f, azos_u8 *rx)
{
    azos_u8 i;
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
azos_bool ads_frame_decode(const azos_u8 *rx, ads_frame_t *f)
{
    azos_u8 i;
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
azos_f32 ads_volts(azos_s32 code)
{
    return ((azos_f32)code * BP_ADS_FS_V) / BP_ADS_FS_CODE;
}

/**
 * @brief Volts to ADC code (device side).
 *
 * @llr LLR-HAL-SPI-012 ads_code shall return volts x 2^23 / 1.2 V rounded to the nearest integer
 *      and limited to the 24-bit range.
 * @trace HLR-HAL-027
 */
azos_s32 ads_code(azos_f32 volts)
{
    azos_f32 c = floorf(((volts * BP_ADS_FS_CODE) / BP_ADS_FS_V) + BP_HALF);
    if (c > BP_ADS_CODE_MAX) {
        c = BP_ADS_CODE_MAX;
    }
    if (c < BP_ADS_CODE_MIN) {
        c = BP_ADS_CODE_MIN;
    }
    return (azos_s32)c;
}

/**
 * @brief Bytes the magnetometer returns (device side, used by the simulator).
 *
 * @llr LLR-HAL-SPI-013 mag_frame_encode shall fill 15 bytes: a zero byte, STATUS, X, Y, Z as
 *      24-bit words, TEMP as a 16-bit word and the CRC-16/CCITT-FALSE of STATUS .. TEMP.
 * @trace HLR-HAL-026
 */
void mag_frame_encode(const mag_frame_t *m, azos_u8 *rx)
{
    azos_u8 i;
    rx[0] = 0u;
    rx[BP_MAG_STATUS] = m->status;
    for (i = 0u; i < BP_ADIS_AXES; i++) {
        spi_put_i24(&rx[BP_MAG_X + (BP_ADS_WORD * i)], m->xyz[i]);
    }
    spi_put_u16(&rx[BP_MAG_TEMP], (azos_u16)m->temp);
    spi_put_u16(&rx[BP_MAG_CRC], hal_crc16_ccitt(&rx[BP_MAG_STATUS], BP_MAG_CRC_BYTES));
}

/**
 * @brief Decode a magnetometer frame.
 *
 * @llr LLR-HAL-SPI-014 mag_frame_decode shall read STATUS, X, Y, Z and TEMP and return true when
 *      the CRC equals the CRC-16/CCITT-FALSE of STATUS .. TEMP.
 * @trace HLR-HAL-026
 */
azos_bool mag_frame_decode(const azos_u8 *rx, mag_frame_t *m)
{
    azos_u8 i;
    m->status = rx[BP_MAG_STATUS];
    for (i = 0u; i < BP_ADIS_AXES; i++) {
        m->xyz[i] = spi_get_i24(&rx[BP_MAG_X + (BP_ADS_WORD * i)]);
    }
    m->temp = (azos_s16)spi_get_u16(&rx[BP_MAG_TEMP]);
    return spi_get_u16(&rx[BP_MAG_CRC]) == hal_crc16_ccitt(&rx[BP_MAG_STATUS], BP_MAG_CRC_BYTES);
}
