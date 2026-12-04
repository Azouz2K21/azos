/**
 * @file hal_sitl.c
 * @brief Software-in-the-loop implementation of the HAL operations. The sensor, actuator, engine,
 *        CCDL, NVM and I/O operations are the bus drivers of hal_sitl_bus.c; this file keeps the
 *        lane identity, telemetry, maintenance port, processor BIT and the engine monitoring,
 *        transmission and fuel sensors, which are still read directly from their registers.
 */
#include <string.h>

#include "hal_sitl.h"

/**
 * @brief Register block of a HAL context.
 *
 * @llr LLR-HAL-SITL-001 io shall convert the HAL context to the lane's register block.
 * @trace HLR-HAL-001
 */
static hal_sitl_io_t *io(void *ctx)
{
    return (hal_sitl_io_t *)ctx;
}

/** @llr LLR-HAL-SITL-003 lane_id shall return the strapped lane identity. @trace HLR-HAL-001 */
static azos_u8 s_lane_id(void *ctx) { return io(ctx)->lane_id; }

/**
 * @llr LLR-HAL-SITL-019 bus_send shall report BP_FLT_BUS_SEND_PARAM and return HAL_E_PARAM for a
 *      NULL message or a length above HAL_BUS_MAX, and otherwise copy it to the bus register and
 *      count it.
 * @trace HLR-HAL-007
 */
static hal_status_t s_bus_send(void *ctx, const void *msg, azos_u16 len)
{
    hal_sitl_io_t *r = io(ctx);
    hal_status_t st;
    if ((msg == NULL) || (len > HAL_BUS_MAX)) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_BUS_SEND_PARAM, BP_SEV_WARNING, BP_SRC_HAL, len);
        st = HAL_E_PARAM;
    } else {
        (void)memcpy(r->bus, msg, len);
        r->bus_len = len;
        r->bus_count++;
        st = HAL_OK;
    }
    return st;
}

/**
 * @llr LLR-HAL-SITL-020 maint_recv shall copy the waiting maintenance line (at most size bytes),
 *      mark it taken and return its length, or return 0 when none waits.
 * @trace HLR-HAL-007
 */
static azos_u16 s_maint_recv(void *ctx, void *buf, azos_u16 size)
{
    hal_sitl_io_t *r = io(ctx);
    azos_u16 n = 0u;
    if ((buf != NULL) && (r->maint_in_len > 0u)) {
        n = (r->maint_in_len < size) ? r->maint_in_len : size;
        (void)memcpy(buf, r->maint_in, n);
        r->maint_in_len = 0u;
    }
    return n;
}

/**
 * @llr LLR-HAL-SITL-021 maint_send shall report BP_FLT_MAINT_SEND_PARAM and return HAL_E_PARAM
 *      for a NULL message, report BP_FLT_MAINT_FULL and return HAL_E_HW when the reply lines are
 *      full, and otherwise append the message (truncated to HAL_MAINT_MAX - 1 characters,
 *      terminated) to the reply lines.
 * @trace HLR-HAL-007
 */
static hal_status_t s_maint_send(void *ctx, const void *msg, azos_u16 len)
{
    hal_sitl_io_t *r = io(ctx);
    hal_status_t st;
    if (msg == NULL) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_MAINT_SEND_PARAM, BP_SEV_WARNING, BP_SRC_HAL, 0u);
        st = HAL_E_PARAM;
    } else if (r->maint_out_n >= HAL_SITL_MAINT_LINES) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_MAINT_FULL, BP_SEV_WARNING, BP_SRC_HAL, len);
        st = HAL_E_HW;
    } else {
        azos_u16 n = (len < (HAL_MAINT_MAX - 1u)) ? len : (azos_u16)(HAL_MAINT_MAX - 1u);
        (void)memcpy(r->maint_out[r->maint_out_n], msg, n);
        r->maint_out[r->maint_out_n][n] = '\0';
        r->maint_out_n++;
        st = HAL_OK;
    }
    return st;
}

/**
 * @llr LLR-HAL-SITL-024 bit_ram shall report BP_FLT_BIT_RAM and return HAL_E_HW when RAM failure
 *      is injected, and return HAL_OK otherwise.
 * @trace HLR-HAL-003
 */
static hal_status_t s_bit_ram(void *ctx)
{
    hal_sitl_io_t *r = io(ctx);
    hal_status_t st = HAL_OK;
    if (r->fail_ram) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_BIT_RAM, BP_SEV_FAULT, BP_SRC_HAL, 0u);
        st = HAL_E_HW;
    }
    return st;
}

/**
 * @llr LLR-HAL-SITL-025 bit_rom shall report BP_FLT_BIT_ROM_PARAM and return HAL_E_PARAM for a
 *      NULL pointer, and otherwise give the stored program CRC as expected value and, as computed
 *      value, the same CRC (or its complement when ROM failure is injected).
 * @trace HLR-HAL-003
 */
static hal_status_t s_bit_rom(void *ctx, azos_u32 *computed, azos_u32 *expected)
{
    hal_sitl_io_t *r = io(ctx);
    hal_status_t st;
    if ((computed == NULL) || (expected == NULL)) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_BIT_ROM_PARAM, BP_SEV_WARNING, BP_SRC_HAL, 0u);
        st = HAL_E_PARAM;
    } else {
        *expected = r->rom_crc;
        *computed = r->fail_rom ? ~r->rom_crc : r->rom_crc;
        st = HAL_OK;
    }
    return st;
}

/**
 * @llr LLR-HAL-SITL-026 bit_wdg shall report BP_FLT_BIT_WDG and return HAL_E_HW when watchdog
 *      failure is injected, and return HAL_OK otherwise.
 * @trace HLR-HAL-003
 */
static hal_status_t s_bit_wdg(void *ctx)
{
    hal_sitl_io_t *r = io(ctx);
    hal_status_t st = HAL_OK;
    if (r->fail_wdg) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_BIT_WDG, BP_SEV_FAULT, BP_SRC_HAL, 0u);
        st = HAL_E_HW;
    }
    return st;
}

/**
 * @brief Record a rejected cue write in the device's error counter.
 *
 * @llr LLR-HAL-SITL-034 hal_fault_cue_reject shall add one to the cue-reject counter of the
 *      register block, which the inceptor-feel hardware reports to its maintenance log.
 * @trace HLR-HAL-051
 */
static void hal_fault_cue_reject(hal_sitl_io_t *r)
{
    r->cue_rejects++;
}

/**
 * @brief Whether a lever position or level lies within 0..1.
 *
 * @llr LLR-HAL-SITL-035 in_unit shall return true when the value is a number within 0 to 1
 *      inclusive (a NaN is outside).
 * @trace HLR-HAL-051
 */
static azos_bool in_unit(azos_f32 v)
{
    return (v >= 0.0f) && (v <= 1.0f);
}

/**
 * @llr LLR-HAL-SITL-033 inceptor_cue_write shall copy the cue to its register and count the
 *      write when the cue is not NULL, the soft-stop position and the shaker level are within
 *      0..1 and the detent position is within 0..1 or negative (no detent); otherwise it shall
 *      count the rejection (LLR-HAL-SITL-034), report BP_FLT_CUE_REJECT, leave the register
 *      unchanged and return HAL_E_PARAM.
 * @trace HLR-HAL-050, HLR-HAL-051
 */
static hal_status_t s_inceptor_cue_write(void *ctx, const hal_inceptor_cue_t *cue)
{
    hal_sitl_io_t *r = io(ctx);
    hal_status_t st = HAL_OK;
    if ((cue != NULL) && in_unit(cue->coll_stop) && in_unit(cue->shaker) &&
        (in_unit(cue->coll_detent) || (cue->coll_detent < 0.0f))) {
        r->cue = *cue;
        r->cue_writes++;
    } else {
        hal_fault_cue_reject(r);
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_CUE_REJECT, BP_SEV_WARNING, BP_SRC_HAL, 0u);
        st = HAL_E_PARAM;
    }
    return st;
}

/** Operations of the SITL HAL, in the order of hal_ops_t. */
static const hal_ops_t k_ops = {
    s_lane_id, hal_sitl_imu_read, hal_sitl_ahrs_read, hal_sitl_air_read, hal_sitl_radalt_read,
    hal_sitl_gnss_read, hal_sitl_inceptors_read, hal_sitl_rotor_read, hal_sitl_engine_read,
    hal_sitl_act_fb_read, hal_sitl_power_read, hal_sitl_cockpit_read, hal_sitl_act_write,
    hal_sitl_engine_write, hal_sitl_ccdl_send, hal_sitl_ccdl_recv, s_bus_send, s_maint_recv,
    s_maint_send, hal_sitl_nvm_read, hal_sitl_nvm_write, s_bit_ram, s_bit_rom, s_bit_wdg,
    hal_sitl_bit_io, hal_sitl_annunc_write, hal_sitl_engine_mon_read, hal_sitl_drivetrain_read,
    hal_sitl_fuel_read, s_inceptor_cue_write, hal_sitl_mag_read, hal_sitl_route_read,
    hal_sitl_obstacles_read, hal_sitl_elec_read, hal_sitl_vis_recv, hal_sitl_ecu_write, hal_sitl_ecu_read
};

/**
 * @brief Bind a HAL instance to a lane's register block.
 *
 * @llr LLR-HAL-SITL-028 hal_sitl_bind shall set the HAL operations to the SITL operations and
 *      the context to the register block.
 * @trace HLR-HAL-001
 */
void hal_sitl_bind(hal_t *hal, hal_sitl_io_t *regs)
{
    hal->ops = &k_ops;
    hal->ctx = regs;
}
