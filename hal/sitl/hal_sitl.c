/**
 * @file hal_sitl.c
 * @brief Software-in-the-loop implementation of the HAL operations.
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

/**
 * @brief Status of a device read.
 *
 * @llr LLR-HAL-SITL-002 A device read shall return HAL_E_PARAM for a NULL output, and otherwise
 *      copy the register and return HAL_OK when the device is valid and HAL_E_INVALID otherwise.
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

/** @llr LLR-HAL-SITL-003 lane_id shall return the strapped lane identity. @trace HLR-HAL-001 */
static uint8_t s_lane_id(void *ctx) { return io(ctx)->lane_id; }

/** @llr LLR-HAL-SITL-004 imu_read shall follow LLR-HAL-SITL-002 for the IMU. @trace HLR-HAL-002 */
static hal_status_t s_imu(void *ctx, hal_imu_t *out)
{
    return copy_in(out, &io(ctx)->imu, (uint32_t)sizeof(*out), io(ctx)->imu_ok);
}

/** @llr LLR-HAL-SITL-005 ahrs_read shall follow LLR-HAL-SITL-002 for the AHRS. @trace HLR-HAL-002 */
static hal_status_t s_ahrs(void *ctx, hal_ahrs_t *out)
{
    return copy_in(out, &io(ctx)->ahrs, (uint32_t)sizeof(*out), io(ctx)->ahrs_ok);
}

/** @llr LLR-HAL-SITL-006 air_read shall follow LLR-HAL-SITL-002 for air data. @trace HLR-HAL-002 */
static hal_status_t s_air(void *ctx, hal_air_t *out)
{
    return copy_in(out, &io(ctx)->air, (uint32_t)sizeof(*out), io(ctx)->air_ok);
}

/** @llr LLR-HAL-SITL-007 radalt_read shall follow LLR-HAL-SITL-002 for the radar altimeter. @trace HLR-HAL-002 */
static hal_status_t s_radalt(void *ctx, hal_radalt_t *out)
{
    return copy_in(out, &io(ctx)->radalt, (uint32_t)sizeof(*out), io(ctx)->radalt_ok);
}

/** @llr LLR-HAL-SITL-008 gnss_read shall follow LLR-HAL-SITL-002 for the GNSS. @trace HLR-HAL-002 */
static hal_status_t s_gnss(void *ctx, hal_gnss_t *out)
{
    return copy_in(out, &io(ctx)->gnss, (uint32_t)sizeof(*out), io(ctx)->gnss_ok);
}

/** @llr LLR-HAL-SITL-009 inceptors_read shall follow LLR-HAL-SITL-002 for the inceptors. @trace HLR-HAL-002 */
static hal_status_t s_inc(void *ctx, hal_inceptors_t *out)
{
    return copy_in(out, &io(ctx)->inc, (uint32_t)sizeof(*out), io(ctx)->inc_ok);
}

/** @llr LLR-HAL-SITL-010 rotor_read shall follow LLR-HAL-SITL-002 for rotor speed. @trace HLR-HAL-002 */
static hal_status_t s_rotor(void *ctx, hal_rotor_t *out)
{
    return copy_in(out, &io(ctx)->rotor, (uint32_t)sizeof(*out), io(ctx)->rotor_ok);
}

/**
 * @llr LLR-HAL-SITL-011 engine_read shall return HAL_E_PARAM for an engine index not below
 *      HAL_ENGINES and otherwise follow LLR-HAL-SITL-002 for that engine.
 * @trace HLR-HAL-002
 */
static hal_status_t s_engine(void *ctx, uint8_t eng, hal_engine_sens_t *out)
{
    hal_status_t st = HAL_E_PARAM;
    if (eng < HAL_ENGINES) {
        st = copy_in(out, &io(ctx)->eng[eng], (uint32_t)sizeof(*out), io(ctx)->eng_ok[eng]);
    }
    return st;
}

/** @llr LLR-HAL-SITL-012 act_fb_read shall follow LLR-HAL-SITL-002 for actuator feedback. @trace HLR-HAL-002 */
static hal_status_t s_act_fb(void *ctx, hal_act_fb_t *out)
{
    return copy_in(out, &io(ctx)->act_fb, (uint32_t)sizeof(*out), io(ctx)->act_fb_ok);
}

/** @llr LLR-HAL-SITL-013 power_read shall copy the power register and return HAL_OK. @trace HLR-HAL-002 */
static hal_status_t s_power(void *ctx, hal_power_t *out)
{
    return copy_in(out, &io(ctx)->power, (uint32_t)sizeof(*out), true);
}

/**
 * @llr LLR-HAL-SITL-014 cockpit_read shall copy the cockpit register, clear the latched buttons
 *      and return HAL_OK.
 * @trace HLR-HAL-002, HLR-HAL-004
 */
static hal_status_t s_cockpit(void *ctx, hal_cockpit_t *out)
{
    hal_status_t st = copy_in(out, &io(ctx)->cockpit, (uint32_t)sizeof(*out), true);
    io(ctx)->cockpit.buttons = 0u;
    return st;
}

/** @llr LLR-HAL-SITL-015 act_write shall copy the servo command to its register. @trace HLR-HAL-005 */
static hal_status_t s_act_write(void *ctx, const hal_act_cmd_t *cmd)
{
    hal_status_t st = HAL_E_PARAM;
    if (cmd != NULL) {
        io(ctx)->act_cmd = *cmd;
        st = HAL_OK;
    }
    return st;
}

/** @llr LLR-HAL-SITL-016 engine_write shall copy the engine command to its register. @trace HLR-HAL-005 */
static hal_status_t s_engine_write(void *ctx, const hal_engine_cmd_t *cmd)
{
    hal_status_t st = HAL_E_PARAM;
    if (cmd != NULL) {
        io(ctx)->eng_cmd = *cmd;
        st = HAL_OK;
    }
    return st;
}

/**
 * @llr LLR-HAL-SITL-017 ccdl_send shall return HAL_E_PARAM for a NULL message, a channel not
 *      below HAL_CCDL_CHANNELS or a length above HAL_CCDL_MAX, and otherwise copy the message
 *      to the channel's transmit mailbox and count it.
 * @trace HLR-HAL-006
 */
static hal_status_t s_ccdl_send(void *ctx, uint8_t ch, const void *msg, uint16_t len)
{
    hal_status_t st = HAL_E_PARAM;
    if ((msg != NULL) && (ch < HAL_CCDL_CHANNELS) && (len <= HAL_CCDL_MAX)) {
        hal_sitl_mailbox_t *m = &io(ctx)->ccdl_tx[ch];
        (void)memcpy(m->data, msg, len);
        m->len = len;
        m->count++;
        st = HAL_OK;
    }
    return st;
}

/**
 * @llr LLR-HAL-SITL-018 ccdl_recv shall return HAL_E_PARAM for NULL pointers or a lane or
 *      channel out of range, HAL_E_INVALID when the mailbox is empty or larger than the buffer,
 *      and otherwise copy the latest message, give its length and return HAL_OK.
 * @trace HLR-HAL-006
 */
static hal_status_t s_ccdl_recv(void *ctx, uint8_t from, uint8_t ch, void *buf, uint16_t size,
                                uint16_t *len)
{
    hal_status_t st = HAL_E_PARAM;
    if ((buf != NULL) && (len != NULL) && (from < HAL_LANES) && (ch < HAL_CCDL_CHANNELS)) {
        const hal_sitl_mailbox_t *m = &io(ctx)->ccdl_rx[from][ch];
        *len = 0u;
        st = HAL_E_INVALID;
        if ((m->len > 0u) && (m->len <= size)) {
            (void)memcpy(buf, m->data, m->len);
            *len = m->len;
            st = HAL_OK;
        }
    }
    return st;
}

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

/**
 * @llr LLR-HAL-SITL-022 nvm_read and nvm_write shall return HAL_E_PARAM for a NULL buffer or a
 *      range outside HAL_NVM_SIZE, and otherwise copy the bytes (a write marks the NVM changed).
 * @trace HLR-HAL-007
 */
static hal_status_t s_nvm_read(void *ctx, uint32_t addr, void *buf, uint32_t len)
{
    hal_status_t st = HAL_E_PARAM;
    if ((buf != NULL) && (addr <= HAL_NVM_SIZE) && (len <= (HAL_NVM_SIZE - addr))) {
        (void)memcpy(buf, &io(ctx)->nvm[addr], len);
        st = HAL_OK;
    }
    return st;
}

/**
 * @brief Write NVM.
 *
 * @llr LLR-HAL-SITL-023 nvm_write shall behave as specified in LLR-HAL-SITL-022.
 * @trace HLR-HAL-007
 */
static hal_status_t s_nvm_write(void *ctx, uint32_t addr, const void *buf, uint32_t len)
{
    hal_status_t st = HAL_E_PARAM;
    if ((buf != NULL) && (addr <= HAL_NVM_SIZE) && (len <= (HAL_NVM_SIZE - addr))) {
        (void)memcpy(&io(ctx)->nvm[addr], buf, len);
        io(ctx)->nvm_dirty = true;
        st = HAL_OK;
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

/** @llr LLR-HAL-SITL-027 bit_io shall fail when I/O failure is injected. @trace HLR-HAL-003 */
static hal_status_t s_bit_io(void *ctx) { return io(ctx)->fail_io ? HAL_E_HW : HAL_OK; }

/**
 * @llr LLR-HAL-SITL-029 annunc_write shall copy the annunciator outputs to their register.
 * @trace HLR-HAL-008
 */
static hal_status_t s_annunc_write(void *ctx, const hal_annunc_t *a)
{
    io(ctx)->annunc = *a;
    return HAL_OK;
}

/**
 * @brief Record a rejected cue write in the device's error counter.
 *
 * @llr LLR-HAL-SITL-031 hal_fault_cue_reject shall add one to the cue-reject counter of the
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
 * @llr LLR-HAL-SITL-032 in_unit shall return true when the value is a number within 0 to 1
 *      inclusive (a NaN is outside).
 * @trace HLR-HAL-051
 */
static bool in_unit(float v) /* rules: allow TYPES -- until azos_types.h */
{
    return (v >= 0.0f) && (v <= 1.0f);
}

/**
 * @llr LLR-HAL-SITL-030 inceptor_cue_write shall copy the cue to its register and count the
 *      write when the cue is not NULL, the soft-stop position and the shaker level are within
 *      0..1 and the detent position is within 0..1 or negative (no detent); otherwise it shall
 *      record the rejection (LLR-HAL-SITL-031), leave the register unchanged and return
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

/** Operations of the SITL HAL. */
static const hal_ops_t k_ops = {
    s_lane_id, s_imu, s_ahrs, s_air, s_radalt, s_gnss, s_inc, s_rotor, s_engine, s_act_fb,
    s_power, s_cockpit, s_act_write, s_engine_write, s_ccdl_send, s_ccdl_recv, s_bus_send,
    s_maint_recv, s_maint_send, s_nvm_read, s_nvm_write, s_bit_ram, s_bit_rom, s_bit_wdg, s_bit_io,
    s_annunc_write, s_inceptor_cue_write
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
