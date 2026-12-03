/**
 * @file lane_bench.c
 * @brief One flight-control lane on a bench (lane_bench.h): the stub HAL and the helpers.
 */
#include <string.h>

#include "fcs_ccdl.h"
#include "lane_bench.h"

AZOS_STATIC_ASSERT(LB_NVM_BYTES == HAL_NVM_SIZE, lane_bench_nvm_size);

lane_bench_t LB;

/* ---- AZOS port: a clock that stands still, a watchdog and a reset nobody uses ------------------ */

static azos_u32 port_clock(void *ctx) { (void)ctx; return 0u; }
static void port_kick(void *ctx) { (void)ctx; }
static void port_reset(void *ctx, azos_error_t cause) { (void)ctx; (void)cause; }

static const azos_port_t k_port = { .exec_clock_us = port_clock, .wdg_kick = port_kick,
                                    .module_reset = port_reset };

/* ---- Stub HAL ---------------------------------------------------------------------------------- */

static azos_u8 s_lane_id(void *ctx) { (void)ctx; return LB.id; }

#define LB_READ(name, type, field)                               \
    static hal_status_t s_##name(void *ctx, type *out)           \
    {                                                            \
        (void)ctx;                                               \
        *out = LB.field;                                         \
        return LB.field##_st;                                    \
    }

LB_READ(imu_read, hal_imu_t, imu)
LB_READ(ahrs_read, hal_ahrs_t, ahrs)
LB_READ(air_read, hal_air_t, air)
LB_READ(radalt_read, hal_radalt_t, radalt)
LB_READ(gnss_read, hal_gnss_t, gnss)
LB_READ(inceptors_read, hal_inceptors_t, inc)
LB_READ(rotor_read, hal_rotor_t, rotor)
LB_READ(mag_read, hal_mag_t, mag)
LB_READ(power_read, hal_power_t, power)
LB_READ(cockpit_read, hal_cockpit_t, cockpit)

/* The servo drive read back is the command last written (a sound output stage) plus the error a
   test asks for; with wrap_open the test gives the values itself in fb.wrap. */
static hal_status_t s_act_fb_read(void *ctx, hal_act_fb_t *out)
{
    azos_u8 a;
    (void)ctx;
    *out = LB.fb;
    for (a = 0u; (a < HAL_ACTS) && !LB.wrap_open; a++) {
        out->wrap[a] = LB.act.mce[a].pos + LB.wrap_err[a];
    }
    return LB.fb_st;
}

static hal_status_t s_engine_read(void *ctx, azos_u8 eng, hal_engine_sens_t *out)
{
    (void)ctx;
    if (eng >= HAL_ENGINES) {
        return HAL_E_PARAM;
    }
    *out = LB.eng[eng];
    return LB.eng_st[eng];
}

static hal_status_t s_act_write(void *ctx, const hal_act_cmd_t *cmd)
{
    (void)ctx;
    LB.act = *cmd;
    LB.act_writes++;
    return HAL_OK;
}

static hal_status_t s_engine_write(void *ctx, const hal_engine_cmd_t *cmd)
{
    (void)ctx;
    LB.engcmd = *cmd;
    LB.eng_writes++;
    return HAL_OK;
}

static hal_status_t s_ecu_write(void *ctx, const hal_ecu_sup_t *sup)
{
    (void)ctx;
    LB.sup = *sup;
    LB.sup_writes++;
    return HAL_OK;
}

static hal_status_t s_ccdl_send(void *ctx, azos_u8 ch, const void *msg, azos_u16 len)
{
    (void)ctx;
    if ((ch >= HAL_CCDL_CHANNELS) || (len > HAL_CCDL_MAX)) {
        return HAL_E_PARAM;
    }
    memcpy(LB.tx[ch], msg, len);
    LB.tx_len[ch] = len;
    LB.tx_count[ch]++;
    return HAL_OK;
}

static hal_status_t s_ccdl_recv(void *ctx, azos_u8 from, azos_u8 ch, void *buf, azos_u16 size,
                                azos_u16 *len)
{
    (void)ctx;
    *len = 0u;
    if ((from >= HAL_LANES) || (ch >= HAL_CCDL_CHANNELS)) {
        return HAL_E_PARAM;
    }
    LB.rx_calls[from][ch]++;
    if ((LB.rx_len[from][ch] == 0u) || (LB.rx_len[from][ch] > size)) {
        return HAL_E_INVALID;
    }
    memcpy(buf, LB.rx[from][ch], LB.rx_len[from][ch]);
    *len = LB.rx_len[from][ch];
    return HAL_OK;
}

static hal_status_t s_bus_send(void *ctx, const void *msg, azos_u16 len)
{
    (void)ctx; (void)msg; (void)len;
    return HAL_OK;
}

static azos_u16 s_maint_recv(void *ctx, void *buf, azos_u16 size)
{
    (void)ctx; (void)buf; (void)size;
    return 0u;
}

static hal_status_t s_nvm_read(void *ctx, azos_u32 addr, void *buf, azos_u32 len)
{
    (void)ctx;
    if ((addr > LB_NVM_BYTES) || (len > (LB_NVM_BYTES - addr))) {
        return HAL_E_PARAM;
    }
    memcpy(buf, &LB.nvm[addr], len);
    return HAL_OK;
}

static hal_status_t s_nvm_write(void *ctx, azos_u32 addr, const void *buf, azos_u32 len)
{
    (void)ctx;
    if ((addr > LB_NVM_BYTES) || (len > (LB_NVM_BYTES - addr))) {
        return HAL_E_PARAM;
    }
    memcpy(&LB.nvm[addr], buf, len);
    return HAL_OK;
}

static hal_status_t s_bit_ok(void *ctx) { (void)ctx; return HAL_OK; }

static hal_status_t s_bit_rom(void *ctx, azos_u32 *computed, azos_u32 *expected)
{
    (void)ctx;
    *computed = 0u;
    *expected = 0u;
    return HAL_OK;
}

static hal_status_t s_annunc_write(void *ctx, const hal_annunc_t *a)
{
    (void)ctx;
    LB.annunc = *a;
    LB.annunc_writes++;
    return HAL_OK;
}

static hal_status_t s_engine_mon_read(void *ctx, azos_u8 eng, hal_engine_mon_t *out)
{
    (void)ctx; (void)eng;
    memset(out, 0, sizeof(*out));
    return LB.eng_mon_st;
}

static hal_status_t s_drivetrain_read(void *ctx, hal_drivetrain_t *out)
{
    (void)ctx;
    memset(out, 0, sizeof(*out));
    return HAL_E_INVALID;
}

static hal_status_t s_fuel_read(void *ctx, hal_fuel_t *out)
{
    (void)ctx;
    memset(out, 0, sizeof(*out));
    return HAL_E_INVALID;
}

static hal_status_t s_cue_write(void *ctx, const hal_inceptor_cue_t *cue)
{
    (void)ctx;
    LB.cue = *cue;
    LB.cue_writes++;
    return LB.cue_st;
}

static hal_status_t s_route_read(void *ctx, hal_route_t *out)
{
    (void)ctx; (void)out;
    return HAL_E_INVALID;
}

static hal_status_t s_obstacles_read(void *ctx, hal_obstacles_t *out)
{
    (void)ctx; (void)out;
    return HAL_E_INVALID;
}

static hal_status_t s_elec_read(void *ctx, hal_elec_t *out)
{
    (void)ctx;
    memset(out, 0, sizeof(*out));
    return HAL_E_INVALID;
}

/* ---- Helpers ----------------------------------------------------------------------------------- */

azos_status_t lb_init(uint8_t lane, bool simplex)
{
    azos_status_t st;
    hal_ops_t *o = &LB.ops;
    uint8_t e;

    memset(&LB, 0, sizeof(LB));
    memset(LB.nvm, 0xFF, sizeof(LB.nvm)); /* blank */
    LB.id = lane;
    LB.eng_mon_st = HAL_E_INVALID;        /* no N2 topping or overspeed trip unless a test asks */
    LB.inc.coll = 0.5f;
    LB.power.bus_volts = 28.0f;
    LB.cockpit.wow = true;
    for (e = 0u; e < HAL_ENGINES; e++) {
        LB.cockpit.eng_switch[e] = HAL_ENG_SW_OFF;
    }

    o->lane_id = s_lane_id;
    o->imu_read = s_imu_read;
    o->ahrs_read = s_ahrs_read;
    o->air_read = s_air_read;
    o->radalt_read = s_radalt_read;
    o->gnss_read = s_gnss_read;
    o->inceptors_read = s_inceptors_read;
    o->rotor_read = s_rotor_read;
    o->engine_read = s_engine_read;
    o->act_fb_read = s_act_fb_read;
    o->power_read = s_power_read;
    o->cockpit_read = s_cockpit_read;
    o->act_write = s_act_write;
    o->engine_write = s_engine_write;
    o->ccdl_send = s_ccdl_send;
    o->ccdl_recv = s_ccdl_recv;
    o->bus_send = s_bus_send;
    o->maint_recv = s_maint_recv;
    o->maint_send = s_bus_send;
    o->nvm_read = s_nvm_read;
    o->nvm_write = s_nvm_write;
    o->bit_ram = s_bit_ok;
    o->bit_rom = s_bit_rom;
    o->bit_wdg = s_bit_ok;
    o->bit_io = s_bit_ok;
    o->annunc_write = s_annunc_write;
    o->engine_mon_read = s_engine_mon_read;
    o->drivetrain_read = s_drivetrain_read;
    o->fuel_read = s_fuel_read;
    o->inceptor_cue_write = s_cue_write;
    o->mag_read = s_mag_read;
    o->route_read = s_route_read;
    o->obstacles_read = s_obstacles_read;
    o->elec_read = s_elec_read;
    o->ecu_write = s_ecu_write;
    LB.hal.ops = o;
    LB.hal.ctx = NULL;

    st = fcs_lane_init(&LB.lane, &LB.os, &k_port, &LB.hal, simplex);
    if (st == AZOS_OK) {
        uint8_t p;
        for (p = 0u; p < (uint8_t)PART_COUNT; p++) {
            lb_as(p);
            LB.lane.parts[p].init(LB.lane.parts[p].arg, AZOS_START_COLD);
        }
        lb_as(PART_FCS);
    }
    return st;
}

void lb_as(uint8_t part)
{
    LB.os.current_partition = part;
}

azos_status_t lb_write(uint8_t port, const void *msg, uint16_t size)
{
    azos_u8 me = LB.os.current_partition;
    azos_status_t st;
    LB.os.current_partition = LB.lane.ports[port].src_partition;
    st = azos_sampling_write(&LB.os, port, msg, size);
    LB.os.current_partition = me;
    return st;
}

azos_status_t lb_read(uint8_t port, void *msg, uint16_t size)
{
    azos_u8 me = LB.os.current_partition;
    azos_status_t st;
    LB.os.current_partition = LB.lane.ports[port].dst_partition;
    st = azos_sampling_read(&LB.os, port, msg, size, NULL, NULL);
    LB.os.current_partition = me;
    return st;
}

void lb_advance_us(uint32_t us)
{
    LB.os.ticks += ((azos_u64)us + AZOS_TICK_US - 1u) / AZOS_TICK_US;
}

void lb_rx_cmd(uint8_t from, const ccdl_cmd_msg_t *m)
{
    LB.rx_len[from][CCDL_CH_COMMANDS] = fcs_ccdl_cmd_encode(m, LB.rx[from][CCDL_CH_COMMANDS]);
}

void lb_rx_sens(uint8_t from, const ccdl_sensor_msg_t *m)
{
    LB.rx_len[from][CCDL_CH_SENSORS] = fcs_ccdl_sens_encode(m, LB.rx[from][CCDL_CH_SENSORS]);
}
