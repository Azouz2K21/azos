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
static uint8_t s_lane_id(void *ctx) { return io(ctx)->lane_id; }

/**
 * @llr LLR-HAL-SITL-019 bus_send shall return HAL_E_PARAM for a NULL message or a length above
 *      HAL_BUS_MAX, and otherwise copy it to the bus register and count it.
 * @trace HLR-HAL-007
 */
static hal_status_t s_bus_send(void *ctx, const void *msg, uint16_t len)
{
    hal_status_t st = HAL_E_PARAM;
    if ((msg != NULL) && (len <= HAL_BUS_MAX)) {
        (void)memcpy(io(ctx)->bus, msg, len);
        io(ctx)->bus_len = len;
        io(ctx)->bus_count++;
        st = HAL_OK;
    }
    return st;
}

/**
 * @llr LLR-HAL-SITL-020 maint_recv shall copy the waiting maintenance line (at most size bytes),
 *      mark it taken and return its length, or return 0 when none waits.
 * @trace HLR-HAL-007
 */
static uint16_t s_maint_recv(void *ctx, void *buf, uint16_t size)
{
    hal_sitl_io_t *r = io(ctx);
    uint16_t n = 0u;
    if ((buf != NULL) && (r->maint_in_len > 0u)) {
        n = (r->maint_in_len < size) ? r->maint_in_len : size;
        (void)memcpy(buf, r->maint_in, n);
        r->maint_in_len = 0u;
    }
    return n;
}

/**
 * @llr LLR-HAL-SITL-021 maint_send shall append the message (truncated to HAL_MAINT_MAX - 1
 *      characters, terminated) to the reply lines, or return HAL_E_HW when they are full.
 * @trace HLR-HAL-007
 */
static hal_status_t s_maint_send(void *ctx, const void *msg, uint16_t len)
{
    hal_sitl_io_t *r = io(ctx);
    hal_status_t st = HAL_E_PARAM;
    if (msg != NULL) {
        st = HAL_E_HW;
        if (r->maint_out_n < HAL_SITL_MAINT_LINES) {
            uint16_t n = (len < (HAL_MAINT_MAX - 1u)) ? len : (uint16_t)(HAL_MAINT_MAX - 1u);
            (void)memcpy(r->maint_out[r->maint_out_n], msg, n);
            r->maint_out[r->maint_out_n][n] = '\0';
            r->maint_out_n++;
            st = HAL_OK;
        }
    }
    return st;
}

/** @llr LLR-HAL-SITL-024 bit_ram shall fail when RAM failure is injected. @trace HLR-HAL-003 */
static hal_status_t s_bit_ram(void *ctx) { return io(ctx)->fail_ram ? HAL_E_HW : HAL_OK; }

/**
 * @llr LLR-HAL-SITL-025 bit_rom shall give the stored program CRC as expected value and, as
 *      computed value, the same CRC (or its complement when ROM failure is injected).
 * @trace HLR-HAL-003
 */
static hal_status_t s_bit_rom(void *ctx, uint32_t *computed, uint32_t *expected)
{
    hal_status_t st = HAL_E_PARAM;
    if ((computed != NULL) && (expected != NULL)) {
        *expected = io(ctx)->rom_crc;
        *computed = io(ctx)->fail_rom ? ~io(ctx)->rom_crc : io(ctx)->rom_crc;
        st = HAL_OK;
    }
    return st;
}

/** @llr LLR-HAL-SITL-026 bit_wdg shall fail when watchdog failure is injected. @trace HLR-HAL-003 */
static hal_status_t s_bit_wdg(void *ctx) { return io(ctx)->fail_wdg ? HAL_E_HW : HAL_OK; }

/**
 * @brief Status of a direct register read (devices not yet reached through a bus driver).
 *
 * @llr LLR-HAL-SITL-002 A direct device read shall return HAL_E_PARAM for a NULL output, and
 *      otherwise copy the register and return HAL_OK when the device is valid and HAL_E_INVALID
 *      otherwise.
 * @trace HLR-HAL-002, HLR-HAL-003
 */
static hal_status_t copy_in(void *out, const void *reg, uint32_t size, bool ok)
{
    hal_status_t st = HAL_E_PARAM;
    if (out != NULL) {
        (void)memcpy(out, reg, size);
        st = ok ? HAL_OK : HAL_E_INVALID;
    }
    return st;
}

/**
 * @llr LLR-HAL-SITL-030 engine_mon_read shall return HAL_E_PARAM for an engine index not below
 *      HAL_ENGINES and otherwise follow LLR-HAL-SITL-002 for that engine's monitoring sensors.
 * @trace HLR-HAL-002
 */
static hal_status_t s_engine_mon(void *ctx, uint8_t eng, hal_engine_mon_t *out)
{
    hal_status_t st = HAL_E_PARAM;
    if (eng < HAL_ENGINES) {
        st = copy_in(out, &io(ctx)->eng_mon[eng], (uint32_t)sizeof(*out), io(ctx)->eng_mon_ok[eng]);
    }
    return st;
}

/** @llr LLR-HAL-SITL-031 drivetrain_read shall follow LLR-HAL-SITL-002 for the transmission sensors. @trace HLR-HAL-002 */
static hal_status_t s_drivetrain(void *ctx, hal_drivetrain_t *out)
{
    return copy_in(out, &io(ctx)->drivetrain, (uint32_t)sizeof(*out), io(ctx)->drivetrain_ok);
}

/** @llr LLR-HAL-SITL-032 fuel_read shall follow LLR-HAL-SITL-002 for the fuel system sensors. @trace HLR-HAL-002 */
static hal_status_t s_fuel(void *ctx, hal_fuel_t *out)
{
    return copy_in(out, &io(ctx)->fuel, (uint32_t)sizeof(*out), io(ctx)->fuel_ok);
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
static bool in_unit(float v) /* rules: allow TYPES -- until azos_types.h */
{
    return (v >= 0.0f) && (v <= 1.0f);
}

/**
 * @llr LLR-HAL-SITL-033 inceptor_cue_write shall copy the cue to its register and count the
 *      write when the cue is not NULL, the soft-stop position and the shaker level are within
 *      0..1 and the detent position is within 0..1 or negative (no detent); otherwise it shall
 *      record the rejection (LLR-HAL-SITL-034), leave the register unchanged and return
 *      HAL_E_PARAM.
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
        st = HAL_E_PARAM;
    }
    return st;
}

/** @llr LLR-HAL-SITL-101 mag_read shall follow LLR-HAL-SITL-002 for the magnetometer. @trace HLR-HAL-002 */
static hal_status_t s_mag(void *ctx, hal_mag_t *out)
{
    return copy_in(out, &io(ctx)->mag, (uint32_t)sizeof(*out), io(ctx)->mag_ok);
}

/**
 * @llr LLR-HAL-SITL-104 route_read shall follow LLR-HAL-SITL-002 for the mission data loader's
 *      route register, valid once a route has been uploaded.
 * @trace HLR-HAL-002, HLR-FCS-121
 */
static hal_status_t s_route(void *ctx, hal_route_t *out)
{
    return copy_in(out, &io(ctx)->route, (uint32_t)sizeof(*out), io(ctx)->route_ok);
}

/** Operations of the SITL HAL, in the order of hal_ops_t. */
static const hal_ops_t k_ops = {
    s_lane_id, hal_sitl_imu_read, hal_sitl_ahrs_read, hal_sitl_air_read, hal_sitl_radalt_read,
    hal_sitl_gnss_read, hal_sitl_inceptors_read, hal_sitl_rotor_read, hal_sitl_engine_read,
    hal_sitl_act_fb_read, hal_sitl_power_read, hal_sitl_cockpit_read, hal_sitl_act_write,
    hal_sitl_engine_write, hal_sitl_ccdl_send, hal_sitl_ccdl_recv, s_bus_send, s_maint_recv,
    s_maint_send, hal_sitl_nvm_read, hal_sitl_nvm_write, s_bit_ram, s_bit_rom, s_bit_wdg,
    hal_sitl_bit_io, hal_sitl_annunc_write, s_engine_mon, s_drivetrain, s_fuel,
    s_inceptor_cue_write, s_mag, s_route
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
