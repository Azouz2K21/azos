/**
 * @file spi.h
 * @brief SPI device frames: IMU burst read (ADIS1647x-like), analogue-input ADC frame
 *        (ADS131M08-like) and magnetometer burst read. Each frame is encoded and decoded byte by
 *        byte, big-endian, independent of the processor's byte order.
 *
 * IMU burst: the host clocks 22 bytes, sending 0x68 0x00 then zeros; the device returns two
 * don't-care bytes then ten 16-bit words: DIAG_STAT, X/Y/Z_GYRO, X/Y/Z_ACCL, TEMP_OUT, DATA_CNTR
 * and CHECKSUM (16-bit sum of the 18 bytes DIAG_STAT .. DATA_CNTR).
 *
 * ADC frame: ten 24-bit words: STATUS (16 bits, low byte 0), CH0..CH7 (24-bit two's complement,
 * 1.2 V full scale) and the CRC-16/CCITT-FALSE of the first 27 bytes (low byte 0).
 *
 * Magnetometer: the host sends 0xA4 then zeros; the device returns a don't-care byte, STATUS,
 * X/Y/Z (24-bit two's complement, 1 nT), TEMP (16-bit, 0.01 deg C) and the CRC-16/CCITT-FALSE
 * of STATUS .. TEMP. Constants: bus_params.h. Requirements: HLR-HAL-026, HLR-HAL-027.
 */
#ifndef HAL_SPI_H
#define HAL_SPI_H

#include <stdbool.h>
#include <stdint.h>

#include "bus_params.h"

#ifdef __cplusplus
extern "C" {
#endif

/** IMU burst data. */
typedef struct {
    uint16_t diag;                  /**< DIAG_STAT. */
    int16_t gyro[BP_ADIS_AXES];     /**< X, Y, Z gyro, LSB 0.025 deg/s. */
    int16_t accl[BP_ADIS_AXES];     /**< X, Y, Z accelerometer, LSB 0.25 mg. */
    int16_t temp;                   /**< Temperature, LSB 0.1 deg C. */
    uint16_t cntr;                  /**< Sample counter. */
} adis_burst_t;

/** Analogue-input ADC frame. */
typedef struct {
    uint16_t status;                /**< STATUS. */
    int32_t ch[BP_ADS_CH];          /**< Channel codes. */
} ads_frame_t;

/** Magnetometer frame. */
typedef struct {
    uint8_t status;                 /**< STATUS. */
    int32_t xyz[BP_ADIS_AXES];      /**< Field, nT. */
    int16_t temp;                   /**< Temperature, LSB 0.01 deg C. */
} mag_frame_t;

uint16_t spi_get_u16(const uint8_t *p);
void spi_put_u16(uint8_t *p, uint16_t v);
int32_t spi_get_i24(const uint8_t *p);
void spi_put_i24(uint8_t *p, int32_t v);
uint16_t adis_checksum(const uint8_t *p);
void adis_burst_request(uint8_t *tx);
void adis_burst_encode(const adis_burst_t *b, uint8_t *rx);
bool adis_burst_decode(const uint8_t *rx, adis_burst_t *b);
void ads_frame_encode(const ads_frame_t *f, uint8_t *rx);
bool ads_frame_decode(const uint8_t *rx, ads_frame_t *f);
float ads_volts(int32_t code);
int32_t ads_code(float volts);
void mag_frame_encode(const mag_frame_t *m, uint8_t *rx);
bool mag_frame_decode(const uint8_t *rx, mag_frame_t *m);

#ifdef __cplusplus
}
#endif

#endif /* HAL_SPI_H */
