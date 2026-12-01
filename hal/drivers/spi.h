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

#include "azos/azos_types.h"

#include "bus_params.h"

#ifdef __cplusplus
extern "C" {
#endif

/** IMU burst data. */
typedef struct {
    azos_u16 diag;                  /**< DIAG_STAT. */
    azos_s16 gyro[BP_ADIS_AXES];    /**< X, Y, Z gyro, LSB 0.025 deg/s. */
    azos_s16 accl[BP_ADIS_AXES];    /**< X, Y, Z accelerometer, LSB 0.25 mg. */
    azos_s16 temp;                  /**< Temperature, LSB 0.1 deg C. */
    azos_u16 cntr;                  /**< Sample counter. */
} adis_burst_t;

/** Analogue-input ADC frame. */
typedef struct {
    azos_u16 status;                /**< STATUS. */
    azos_s32 ch[BP_ADS_CH];         /**< Channel codes. */
} ads_frame_t;

/** Magnetometer frame. */
typedef struct {
    azos_u8 status;                 /**< STATUS. */
    azos_s32 xyz[BP_ADIS_AXES];     /**< Field, nT. */
    azos_s16 temp;                  /**< Temperature, LSB 0.01 deg C. */
} mag_frame_t;

azos_u16 spi_get_u16(const azos_u8 *p);
void spi_put_u16(azos_u8 *p, azos_u16 v);
azos_s32 spi_get_i24(const azos_u8 *p);
void spi_put_i24(azos_u8 *p, azos_s32 v);
azos_u16 adis_checksum(const azos_u8 *p);
void adis_burst_request(azos_u8 *tx);
void adis_burst_encode(const adis_burst_t *b, azos_u8 *rx);
azos_bool adis_burst_decode(const azos_u8 *rx, adis_burst_t *b);
void ads_frame_encode(const ads_frame_t *f, azos_u8 *rx);
azos_bool ads_frame_decode(const azos_u8 *rx, ads_frame_t *f);
azos_f32 ads_volts(azos_s32 code);
azos_s32 ads_code(azos_f32 volts);
void mag_frame_encode(const mag_frame_t *m, azos_u8 *rx);
azos_bool mag_frame_decode(const azos_u8 *rx, mag_frame_t *m);

#ifdef __cplusplus
}
#endif

#endif /* HAL_SPI_H */
