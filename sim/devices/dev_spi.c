/**
 * @file dev_spi.c
 * @brief SPI devices of a lane board: the IMU (ADIS1647x-like 16-bit burst with checksum), the
 *        analogue-input ADC (ADS131M08-like frame with CRC-16) and the magnetometer (burst with
 *        CRC-16). They answer synchronously from the lane's device values. See buses.h.
 */
#include <math.h>
#include <string.h>

#include "buses.h"
#include "spi.h"
#include "world.h"

/** Value / lsb rounded and limited to the 16-bit two's-complement range. */
static int16_t q16(double v, double lsb)
{
    double c = floor(v / lsb + DP_HALF);
    if (c > (double)BP_I16_MAX) {
        c = (double)BP_I16_MAX;
    }
    if (c < (double)BP_I16_MIN) {
        c = (double)BP_I16_MIN;
    }
    return (int16_t)c;
}

/** IMU burst from the lane's IMU values. */
static void imu_burst(world_t *w, dev_lane_t *d, uint8_t *rx)
{
    const hal_sitl_io_t *io = &w->lane[d->lane].io;
    adis_burst_t b;
    double g = (double)BP_ADIS_GYRO_LSB_DPS / DP_R2D;
    double a = (double)BP_ADIS_ACCL_LSB_G * DP_G;
    b.diag = io->imu_ok ? 0u : BP_ADIS_DIAG_SENSOR;
    b.gyro[0] = q16((double)io->imu.p, g);
    b.gyro[1] = q16((double)io->imu.q, g);
    b.gyro[2] = q16((double)io->imu.r, g);
    b.accl[0] = q16((double)io->imu.ax, a);
    b.accl[1] = q16((double)io->imu.ay, a);
    b.accl[2] = q16((double)io->imu.az, a);
    b.temp = q16(d->raw.imu_temp_c, (double)BP_ADIS_TEMP_LSB_C);
    b.cntr = (uint16_t)(w->us / BP_ADIS_SAMPLE_US);
    adis_burst_encode(&b, rx);
}

/** Analogue-input frame: inceptor demodulators, hydraulic transducers, excitation monitor. */
static void ain_frame(world_t *w, dev_lane_t *d, uint8_t *rx)
{
    const hal_sitl_io_t *io = &w->lane[d->lane].io;
    ads_frame_t f;
    memset(&f, 0, sizeof(f));
    f.status = BP_ADS_DRDY;
    f.ch[BP_AIN_LON] = ads_code(io->inc.lon * BP_AIN_VOLT_PER_UNIT);
    f.ch[BP_AIN_LAT] = ads_code(io->inc.lat * BP_AIN_VOLT_PER_UNIT);
    f.ch[BP_AIN_COLL] = ads_code(io->inc.coll * BP_AIN_VOLT_PER_UNIT);
    f.ch[BP_AIN_PED] = ads_code(io->inc.ped * BP_AIN_VOLT_PER_UNIT);
    f.ch[BP_AIN_HYD1] = ads_code(io->act_fb.hyd[0] / BP_AIN_BAR_PER_V);
    f.ch[BP_AIN_HYD2] = ads_code(io->act_fb.hyd[1] / BP_AIN_BAR_PER_V);
    f.ch[BP_AIN_EXC] = ads_code(io->inc_ok ? (float)DP_EXC_V : 0.0f);
    ads_frame_encode(&f, rx);
}

/** Magnetometer frame. */
static void mag_frame(dev_lane_t *d, uint8_t *rx)
{
    mag_frame_t m;
    uint8_t k;
    m.status = BP_MAG_ST_DRDY;
    for (k = 0; k < BP_ADIS_AXES; k++) {
        m.xyz[k] = (int32_t)floor(d->raw.mag_nt[k] / (double)BP_MAG_LSB_NT + DP_HALF);
    }
    m.temp = q16(d->raw.mag_temp_c, (double)BP_MAG_TEMP_LSB_C);
    mag_frame_encode(&m, rx);
}

bool dev_spi_xfer(void *dev, uint8_t cs, const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    dev_lane_t *d = (dev_lane_t *)dev;
    world_t *w = (world_t *)d->world;
    uint8_t bus = (cs == BP_SPI_CS_IMU) ? BUS_IMU : ((cs == BP_SPI_CS_AIN) ? BUS_AIN : BUS_MAG);
    const bus_fault_t *f = &d->f[bus];
    bool err = false;
    if (cs > BP_SPI_CS_MAG || rx == NULL || tx == NULL || f->kind == BF_OFF) {
        return false;
    }
    memset(rx, 0, len);
    if (cs == BP_SPI_CS_IMU) {
        if (len != BP_ADIS_LEN || spi_get_u16(tx) != BP_ADIS_CMD_BURST) {
            return false;
        }
        if (f->kind == BF_STUCK && d->imu_have) {
            memcpy(rx, d->imu_last, BP_ADIS_LEN);
        } else {
            imu_burst(w, d, rx);
            memcpy(d->imu_last, rx, BP_ADIS_LEN);
            d->imu_have = true;
        }
    } else if (cs == BP_SPI_CS_AIN) {
        if (len != BP_ADS_LEN) {
            return false;
        }
        ain_frame(w, d, rx);
    } else {
        if (len != BP_MAG_LEN || tx[0] != BP_MAG_CMD_READ) {
            return false;
        }
        mag_frame(d, rx);
    }
    if (f->kind == BF_BER) {
        err = dev_flip_bits(&w->bus, f->value, rx, (uint32_t)len * DP_BYTE_BITS) > 0u;
    }
    dev_stat(d, bus, (uint32_t)len * DP_BYTE_BITS, err);
    busmon_add(&w->bus, w->us, d->lane, bus, cs, (cs == BP_SPI_CS_IMU) ? &rx[BP_ADIS_DATA] : rx,
               (uint8_t)len, err);
    return true;
}
