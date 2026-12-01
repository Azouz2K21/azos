/**
 * @file dev_i2c.c
 * @brief I2C devices of a lane board: INA226 power monitor, TMP117 temperature sensor and the
 *        8 KiB FRAM holding the lane's NVM. Transactions are answered synchronously; injected
 *        faults withhold the acknowledge or corrupt read data. See buses.h.
 */
#include <string.h>

#include "buses.h"
#include "world.h"

/** Value of a 16-bit device register. */
static uint16_t reg_value(world_t *w, dev_lane_t *d, uint8_t addr, uint8_t reg)
{
    const hal_sitl_io_t *io = &w->lane[d->lane].io;
    const bus_fault_t *fb = &d->f[BUS_BOARD];
    uint16_t v = 0u;
    if (addr == BP_I2C_ADDR_INA226) {
        if (reg == BP_INA226_VBUS) {
            v = ina226_raw_volts((fb->kind == BF_VOLT) ? (float)fb->value : io->power.bus_volts);
        } else if (reg == BP_INA226_CURRENT) {
            v = ina226_raw_amps((float)d->raw.lane_current_a);
        } else if (reg == BP_INA226_MFG) {
            v = BP_INA226_MFG_ID;
        } else if (reg == DP_INA226_DIE) {
            v = DP_INA226_DIE_ID;
        }
    } else if (addr == BP_I2C_ADDR_TMP117) {
        if (reg == BP_TMP117_TEMP) {
            v = tmp117_raw((float)d->raw.board_temp_c);
        } else if (reg == BP_TMP117_ID) {
            v = BP_TMP117_DEV_ID;
        }
    }
    return v;
}

bool dev_i2c_xfer(void *dev, hal_i2c_msg_t *msgs, uint8_t n)
{
    dev_lane_t *d = (dev_lane_t *)dev;
    world_t *w = (world_t *)d->world;
    hal_sitl_io_t *io = &w->lane[d->lane].io;
    const bus_fault_t *f = &d->f[BUS_I2C];
    uint8_t addr;
    uint32_t bits = 0u;
    uint32_t id;
    bool err = false;
    uint8_t k;
    if (msgs == NULL || n != BP_I2C_MSG_MAX || msgs[0].buf == NULL || msgs[1].buf == NULL) {
        return false;
    }
    addr = msgs[0].addr;
    for (k = 0; k < n; k++) {
        bits += (uint32_t)(msgs[k].len + 1u) * BP_I2C_BITS_PER_BYTE + BP_I2C_FRAME_BITS;
    }
    if (f->kind == BF_NACK && dev_hit(&w->bus, f->value)) {
        dev_stat(d, BUS_I2C, bits, true);
        busmon_add(&w->bus, w->us, d->lane, BUS_I2C, (uint32_t)addr << BP_BITS_PER_BYTE, msgs[0].buf,
                   (uint8_t)msgs[0].len, true);
        return false;
    }
    if (addr == BP_I2C_ADDR_INA226 || addr == BP_I2C_ADDR_TMP117) {
        uint16_t v;
        if (msgs[0].len != 1u || (msgs[1].flags & BP_I2C_RD) == 0u || msgs[1].len != BP_REG_BYTES) {
            return false;
        }
        v = reg_value(w, d, addr, msgs[0].buf[0]);
        msgs[1].buf[0] = (uint8_t)(v >> BP_BITS_PER_BYTE);
        msgs[1].buf[1] = (uint8_t)(v & BP_BYTE_MASK);
        id = ((uint32_t)addr << BP_BITS_PER_BYTE) | msgs[0].buf[0];
    } else if (addr == BP_I2C_ADDR_FRAM) {
        uint32_t mem;
        uint16_t i;
        if (msgs[0].len != BP_FRAM_ADDR_BYTES) {
            return false;
        }
        mem = ((uint32_t)msgs[0].buf[0] << BP_BITS_PER_BYTE) | msgs[0].buf[1];
        for (i = 0; i < msgs[1].len; i++) {
            uint32_t at = (mem + i) % BP_FRAM_SIZE;
            if ((msgs[1].flags & BP_I2C_RD) != 0u) {
                msgs[1].buf[i] = io->nvm[at];
            } else {
                io->nvm[at] = msgs[1].buf[i];
            }
        }
        if ((msgs[1].flags & BP_I2C_RD) == 0u) {
            io->nvm_dirty = true;
        }
        id = ((uint32_t)addr << BP_BITS_PER_BYTE) | (mem / BP_FRAM_PAGE);
    } else {
        return false; /* no device at this address: not acknowledged */
    }
    if (f->kind == BF_BER && (msgs[1].flags & BP_I2C_RD) != 0u) {
        err = dev_flip_bits(&w->bus, f->value, msgs[1].buf, (uint32_t)msgs[1].len * DP_BYTE_BITS) > 0u;
    }
    dev_stat(d, BUS_I2C, bits, err);
    busmon_add(&w->bus, w->us, d->lane, BUS_I2C, id, msgs[1].buf, (uint8_t)msgs[1].len, err);
    return true;
}
