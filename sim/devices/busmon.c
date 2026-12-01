/**
 * @file busmon.c
 * @brief Bus monitor: frame log, latest frame per identifier, decoding for display and the JSON
 *        messages for the ground station. See busmon.h.
 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "a429.h"
#include "buses.h"
#include "busmon.h"
#include "spi.h"
#include "world.h"

/** Short names of the HAL bus fault codes. */
static const struct {
    uint16_t code;
    const char *name;
} k_fault_names[] = {
    { BP_FLT_A429_PARITY, "A429 parity" }, { BP_FLT_A429_SDI, "A429 SDI" }, { BP_FLT_A429_SSM, "A429 SSM fail" },
    { BP_FLT_A429_TIMEOUT, "A429 timeout" }, { BP_FLT_A429_BCD, "A429 BCD digit" },
    { BP_FLT_A429_LABEL, "A429 unknown label" }, { BP_FLT_A429_OVERRUN, "A429 FIFO overrun" },
    { BP_FLT_A429_TXFULL, "A429 TX full" }, { BP_FLT_GNSS_TEAR, "GNSS torn fix" },
    { BP_FLT_CAN_E2E_CRC, "CAN E2E CRC" }, { BP_FLT_CAN_E2E_REP, "CAN E2E repeated" },
    { BP_FLT_CAN_E2E_SEQ, "CAN E2E sequence" }, { BP_FLT_CAN_ID, "CAN unknown ID" },
    { BP_FLT_CAN_RCI, "CAN wrong RCI" }, { BP_FLT_CAN_DLC, "CAN wrong DLC" }, { BP_FLT_CAN_TIMEOUT, "CAN timeout" },
    { BP_FLT_CAN_BUSOFF, "CAN bus-off" }, { BP_FLT_CAN_OVERRUN, "CAN FIFO overrun" },
    { BP_FLT_CAN_TXFULL, "CAN TX full" }, { BP_FLT_CAN_STATUS, "CAN node invalid" },
    { BP_FLT_CAN_PASSIVE, "CAN error passive" }, { BP_FLT_CAN_E2E_LOST, "CAN E2E lost" }, { BP_FLT_CAN_BUSERR, "CAN bus error" },
    { BP_FLT_CAN_ROUTE, "route segment" }, { BP_FLT_CAN_ROUTE_LEN, "route length" },
    { BP_FLT_NULL_ENG_MON, "engine mon NULL" }, { BP_FLT_NULL_DRIVETRAIN, "drive train NULL" },
    { BP_FLT_NULL_FUEL, "fuel NULL" }, { BP_FLT_NULL_MAG, "mag NULL" }, { BP_FLT_NULL_ROUTE, "route NULL" },
    { BP_FLT_CCDL_FCS, "CCDL FCS" }, { BP_FLT_CCDL_ABORT, "CCDL abort" }, { BP_FLT_CCDL_ADDR, "CCDL address" },
    { BP_FLT_CCDL_FORMAT, "CCDL format" }, { BP_FLT_CCDL_RXOVR, "CCDL RX overrun" },
    { BP_FLT_CCDL_TXFULL, "CCDL TX full" }, { BP_FLT_CCDL_SHORT, "CCDL short frame" },
    { BP_FLT_IMU_XFER, "IMU transfer" }, { BP_FLT_IMU_SUM, "IMU checksum" }, { BP_FLT_IMU_DIAG, "IMU diagnostic" },
    { BP_FLT_IMU_STALE, "IMU stale" }, { BP_FLT_AIN_XFER, "ADC transfer" }, { BP_FLT_AIN_CRC, "ADC CRC" },
    { BP_FLT_AIN_STATUS, "ADC status" }, { BP_FLT_AIN_EXC, "RVDT excitation" },
    { BP_FLT_MAG_XFER, "MAG transfer" }, { BP_FLT_MAG_CRC, "MAG CRC" }, { BP_FLT_MAG_STATUS, "MAG status" },
    { BP_FLT_I2C_NACK, "I2C NACK" }, { BP_FLT_I2C_RETRY, "I2C retry" }, { BP_FLT_I2C_RANGE, "VBUS range" },
    { BP_FLT_I2C_AGREE, "VBUS disagree" }, { BP_FLT_I2C_ID, "I2C device ID" }, { BP_FLT_I2C_TEMP, "temp implausible" },
    { BP_FLT_NVM_RANGE, "NVM range" }, { BP_FLT_DIN_SWITCH, "engine switch" }, { BP_FLT_NR_SIGNAL, "NR no signal" },
    { BP_FLT_CB_A429_PARITY, "CBIT A429 parity" }, { BP_FLT_CB_A429_SSM, "CBIT A429 SSM" },
    { BP_FLT_CB_A429_REFRESH, "CBIT A429 refresh" }, { BP_FLT_CB_A429_WRAP, "CBIT A429 wrap" },
    { BP_FLT_CB_CAN_PASSIVE, "CBIT CAN passive" }, { BP_FLT_CB_CAN_BUSOFF, "CBIT CAN bus-off" },
    { BP_FLT_CB_CAN_E2E, "CBIT CAN E2E" }, { BP_FLT_CB_CAN_REFRESH, "CBIT CAN refresh" },
    { BP_FLT_CB_CAN_LOAD, "CBIT CAN load" }, { BP_FLT_CB_CAN_WRAP, "CBIT CAN wrap" },
    { BP_FLT_CB_CCDL, "CBIT CCDL" }, { BP_FLT_CB_IMU, "CBIT IMU" }, { BP_FLT_CB_AIN, "CBIT ADC" },
    { BP_FLT_CB_MAG, "CBIT MAG" }, { BP_FLT_CB_I2C, "CBIT I2C" }, { BP_FLT_CB_TEMP_WARN, "CBIT temp warn" },
    { BP_FLT_CB_TEMP_FAIL, "CBIT temp fail" }, { BP_FLT_CB_VOLT_WARN, "CBIT volt warn" },
    { BP_FLT_CB_VOLT_FAIL, "CBIT volt fail" }, { BP_FLT_CB_CUR_WARN, "CBIT current warn" },
    { BP_FLT_CB_CUR_FAIL, "CBIT current fail" }, { BP_FLT_CB_NVM, "CBIT NVM CRC" },
};

#define N_FAULT_NAMES (sizeof(k_fault_names) / sizeof(k_fault_names[0]))

const char *busmon_fault_name(uint16_t code)
{
    size_t i;
    for (i = 0; i < N_FAULT_NAMES; i++) {
        if (k_fault_names[i].code == code) {
            return k_fault_names[i].name;
        }
    }
    return "?";
}

/** ARINC 429 word from the monitor's bytes (least significant byte first). */
static uint32_t word_le(const uint8_t *d)
{
    uint32_t w = 0u;
    uint8_t k;
    for (k = 0; k < sizeof(uint32_t); k++) {
        w |= (uint32_t)d[k] << (DP_BYTE_BITS * k);
    }
    return w;
}

/* ---- Recording ------------------------------------------------------------------------------ */

void busmon_add(sim_buses_t *b, uint64_t t_us, uint8_t lane, uint8_t bus, uint32_t id, const uint8_t *data,
                uint8_t len, bool err)
{
    busmon_t *m = &b->mon;
    busmon_rec_t *r = &m->log[m->head];
    uint32_t h, k;
    r->t_us = t_us;
    r->id = id;
    r->lane = lane;
    r->bus = bus;
    r->len = len;
    r->err = err ? 1u : 0u;
    memset(r->data, 0, sizeof(r->data));
    if (data != NULL) {
        memcpy(r->data, data, (len < DP_MON_DATA) ? len : DP_MON_DATA);
    }
    m->head = (m->head + 1u) % DP_MON_LOG;
    m->count++;
    if (err) {
        return; /* error frames are logged; the latest-frame table and rates hold good frames only */
    }
    h = ((id * DP_HASH_MUL) ^ ((uint32_t)lane * BUS_N + bus)) % DP_MON_IDS;
    for (k = 0; k < DP_MON_IDS; k++) {
        busmon_id_t *e = &m->ids[(h + k) % DP_MON_IDS];
        if (!e->used) {
            e->used = true;
            e->count = 0u;
            e->win_count = 0u;
            e->rate = 0.0;
        } else if (e->r.lane != lane || e->r.bus != bus || e->r.id != id) {
            continue;
        }
        e->r = *r;
        e->count++;
        e->win_count++;
        break;
    }
}

/* ---- JSON ----------------------------------------------------------------------------------- */

typedef struct {
    char *p;
    size_t n, cap;
    bool full;
} jw_t;

static void jw(jw_t *j, const char *fmt, ...)
{
    va_list ap;
    int k;
    if (j->full) {
        return;
    }
    va_start(ap, fmt);
    k = vsnprintf(j->p + j->n, j->cap - j->n, fmt, ap);
    va_end(ap);
    if (k < 0 || (size_t)k >= j->cap - j->n) {
        j->full = true;
        return;
    }
    j->n += (size_t)k;
}

static const char *const k_bus_kind[BUS_N] = { "ARINC 429 HS", "ARINC 429 HS", "ARINC 429 LS", "ARINC 429 HS",
                                               "ARINC 429 HS", "CAN-A 1 Mbit/s", "CAN-B 500 kbit/s",
                                               "RS-422 HDLC 10 Mbit/s",
                                               "SPI 2 MHz", "SPI 8 MHz", "SPI 1 MHz", "I2C 400 kHz", "I2C board",
                                               "discretes" };

static const char *ssm_text(uint8_t fmt, uint8_t ssm)
{
    static const char *const bnr[BP_A429_SSM_MASK + 1u] = { "FW", "NCD", "FT", "NO" };
    static const char *const dis[BP_A429_SSM_MASK + 1u] = { "NO", "NCD", "FT", "FW" };
    static const char *const bcd[BP_A429_SSM_MASK + 1u] = { "+", "NCD", "FT", "-" };
    if (fmt == BP_A429_FMT_DIS) return dis[ssm & BP_A429_SSM_MASK];
    if (fmt == BP_A429_FMT_BCD) return bcd[ssm & BP_A429_SSM_MASK];
    return bnr[ssm & BP_A429_SSM_MASK];
}

/** Identifier column text. */
static void id_text(const busmon_rec_t *r, char *s, size_t n)
{
    if (r->bus <= BUS_WRAP) {
        snprintf(s, n, "%03o", (unsigned)r->id);
    } else if (r->bus == BUS_CAN || r->bus == BUS_CANB) {
        snprintf(s, n, "%08X", (unsigned)r->id);
    } else if (r->bus == BUS_CCDL) {
        snprintf(s, n, "%c ch%u", 'A' + (int)((r->id >> BP_BITS_PER_BYTE) & BP_NIBBLE_MASK),
                 (unsigned)(r->id & BP_BYTE_MASK));
    } else if (r->bus == BUS_I2C) {
        snprintf(s, n, "%02X:%02X", (unsigned)(r->id >> BP_BITS_PER_BYTE), (unsigned)(r->id & BP_BYTE_MASK));
    } else {
        snprintf(s, n, "CS%u", (unsigned)r->id);
    }
}

/** Decoded column text. */
static void decode(const busmon_rec_t *r, char *s, size_t n)
{
    const uint8_t *d = r->data;
    s[0] = '\0';
    if (r->bus <= BUS_WRAP) {
        uint32_t w = word_le(d);
        uint8_t idx = bus_a429_find(r->bus, a429_label(w));
        const char *par = a429_parity_ok(w) ? "" : "PARITY ";
        if (idx >= (uint8_t)BA_N) {
            snprintf(s, n, "%sunknown label", par);
        } else {
            const bus_a429_def_t *def = &bus_a429_defs[idx];
            const char *ssm = ssm_text(def->fmt, a429_ssm(w));
            if (idx == (uint8_t)BA_MAINT) {
                uint32_t v = a429_field(w, def->lsb, def->sig);
                uint32_t page = (v >> BP_MAINT_PAGE_SHIFT) & BP_MAINT_PAGE_MASK;
                snprintf(s, n, "%s%s seq %u page %u (CBIT %u-%u) failed 0x%04X SDI%u %s", par, def->name,
                         (unsigned)(v & BP_MAINT_SEQ_MASK), (unsigned)page, (unsigned)(page * BP_MAINT_PAGE_TESTS),
                         (unsigned)(page * BP_MAINT_PAGE_TESTS + BP_MAINT_PAGE_TESTS - 1u),
                         (unsigned)((v >> BP_MAINT_FAIL_SHIFT) & BP_MAINT_FAIL_MASK), (unsigned)a429_sdi(w), ssm);
            } else if (def->fmt == BP_A429_FMT_BNR) {
                snprintf(s, n, "%s%s %.6g %s SDI%u %s", par, def->name, (double)bus_a429_bnr(idx, w), def->unit,
                         (unsigned)a429_sdi(w), ssm);
            } else if (def->fmt == BP_A429_FMT_FINE) {
                snprintf(s, n, "%s%s %u SDI%u %s", par, def->name,
                         (unsigned)a429_field(w, def->lsb, def->sig), (unsigned)a429_sdi(w), ssm);
            } else if (def->fmt == BP_A429_FMT_BCD) {
                uint8_t g[BP_A429_BCD_DIGITS] = { 0, 0, 0, 0, 0 };
                bool ok = a429_bcd_digits(w, def->sig, g);
                snprintf(s, n, "%s%s %u%u:%u%u.%u%s %s", par, def->name, g[DP_UTC_H10], g[DP_UTC_H1], g[DP_UTC_M10],
                         g[DP_UTC_M1], g[DP_UTC_TENTHS], ok ? "" : " BAD DIGIT", ssm);
            } else {
                snprintf(s, n, "%s%s 0x%X SDI%u %s", par, def->name, (unsigned)a429_field(w, def->lsb, def->sig),
                         (unsigned)a429_sdi(w), ssm);
            }
        }
    } else if (r->bus == BUS_CAN || r->bus == BUS_CANB) {
        uint8_t def = 0u, inst = 0u;
        if (r->err) {
            snprintf(s, n, "error frame");
        } else if (!bus_can_lookup(r->id, &def, &inst)) {
            snprintf(s, n, "unknown identifier");
        } else {
            const bus_can_def_t *c = &bus_can_defs[def];
            float v[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
            int k = snprintf(s, n, "%s %u:", c->name, (unsigned)inst);
            uint8_t f;
            bus_can_unpack(def, r->data, v);
            for (f = 0; f < c->nf && k > 0 && (size_t)k < n; f++) {
                k += snprintf(s + k, n - (size_t)k, " %s %.4g%s", c->f[f].name, (double)v[f], c->f[f].unit);
            }
            if (def == (uint8_t)BC_ROUTE && k > 0 && (size_t)k < n) {
                k += snprintf(s + k, n - (size_t)k, " segment %u", (unsigned)d[BP_ROUTE_SEG_BYTE]);
            }
            if (k > 0 && (size_t)k < n) {
                snprintf(s + k, n - (size_t)k, " ctr %u flags %X rci %u", (unsigned)(d[1] & BP_NIBBLE_MASK),
                         (unsigned)(d[1] >> BP_NIBBLE_BITS), (unsigned)(r->id & BP_A825_RCI_MASK));
            }
        }
    } else if (r->bus == BUS_CCDL) {
        if (r->err) {
            snprintf(s, n, "bad frame (FCS, abort or short)");
        } else {
            snprintf(s, n, "lane %c %s, %u bytes", 'A' + (int)((r->id >> BP_BITS_PER_BYTE) & BP_NIBBLE_MASK),
                     (r->id & BP_BYTE_MASK) == 0u ? "sensors" : "commands", (unsigned)r->len);
        }
    } else if (r->bus == BUS_IMU) {
        snprintf(s, n, "diag %04X gyro %.2f %.2f %.2f deg/s", (unsigned)spi_get_u16(&d[0]),
                 (double)(int16_t)spi_get_u16(&d[BP_REG_BYTES * (BP_ADIS_W_GYRO + DP_ADIS_X)]) * (double)BP_ADIS_GYRO_LSB_DPS,
                 (double)(int16_t)spi_get_u16(&d[BP_REG_BYTES * (BP_ADIS_W_GYRO + DP_ADIS_Y)]) * (double)BP_ADIS_GYRO_LSB_DPS,
                 (double)(int16_t)spi_get_u16(&d[BP_REG_BYTES * (BP_ADIS_W_GYRO + DP_ADIS_Z)]) * (double)BP_ADIS_GYRO_LSB_DPS);
    } else if (r->bus == BUS_AIN) {
        snprintf(s, n, "status %04X lon %.3f V", (unsigned)spi_get_u16(&d[0]),
                 (double)ads_volts(spi_get_i24(&d[BP_ADS_WORD])));
    } else if (r->bus == BUS_MAG) {
        snprintf(s, n, "status %02X X %ld nT", (unsigned)d[BP_MAG_STATUS], (long)spi_get_i24(&d[BP_MAG_X]));
    } else if (r->bus == BUS_I2C) {
        uint8_t addr = (uint8_t)(r->id >> BP_BITS_PER_BYTE);
        uint8_t reg = (uint8_t)(r->id & BP_BYTE_MASK);
        uint16_t v = spi_get_u16(d);
        if (r->err) {
            snprintf(s, n, "not acknowledged");
        } else if (addr == BP_I2C_ADDR_INA226 && reg == BP_INA226_VBUS) {
            snprintf(s, n, "INA226 bus %.3f V", (double)ina226_volts(v));
        } else if (addr == BP_I2C_ADDR_INA226 && reg == BP_INA226_CURRENT) {
            snprintf(s, n, "INA226 current %.3f A", (double)ina226_amps(v));
        } else if (addr == BP_I2C_ADDR_TMP117 && reg == BP_TMP117_TEMP) {
            snprintf(s, n, "TMP117 %.2f C", (double)tmp117_celsius(v));
        } else if (addr == BP_I2C_ADDR_FRAM) {
            snprintf(s, n, "FRAM page %u, %u bytes", (unsigned)reg, (unsigned)r->len);
        } else {
            snprintf(s, n, "reg %02X = %04X", (unsigned)reg, (unsigned)v);
        }
    }
}

static void hex(const busmon_rec_t *r, char *s, size_t n)
{
    size_t k = 0;
    uint8_t i, m = (r->len < DP_MON_DATA) ? r->len : (uint8_t)DP_MON_DATA;
    s[0] = '\0';
    if (r->bus <= BUS_WRAP) {
        uint32_t w = word_le(r->data);
        snprintf(s, n, "%08X", (unsigned)w);
        return;
    }
    for (i = 0; i < m && k + DP_MON_HEX_CHARS < n; i++) {
        k += (size_t)snprintf(s + k, n - k, i ? " %02X" : "%02X", r->data[i]);
    }
}

static void rec_json(jw_t *j, const busmon_rec_t *r)
{
    char id[DP_MON_ID_TEXT], hx[DP_MON_HEX_TEXT], dec[DP_MON_DEC_TEXT];
    id_text(r, id, sizeof(id));
    hex(r, hx, sizeof(hx));
    decode(r, dec, sizeof(dec));
    jw(j, "[%.4f,\"%s\",\"%s\",\"%s\",%u,\"%s\",%u]", (double)r->t_us / DP_US_PER_S, buses_bus_names[r->bus], id, hx,
       (unsigned)r->len, dec, (unsigned)r->err);
}

/** Whether the SSM of a word of this catalogue format marks valid data (as the HAL decides). */
static bool ssm_good(uint8_t fmt, uint8_t ssm)
{
    if (fmt == BP_A429_FMT_DIS) {
        return ssm == BP_A429_DIS_NO;
    }
    if (fmt == BP_A429_FMT_BCD) {
        return (ssm == BP_A429_BCD_PLUS) || (ssm == BP_A429_BCD_MINUS);
    }
    return ssm == BP_A429_SSM_NO;
}

/** Name of instance k of a CAN catalogue entry. */
static void can_inst_name(const bus_can_def_t *e, uint8_t k, char *s, size_t n)
{
    static const char *const k_act[HAL_ACTS] = { "FWD", "LEFT", "RIGHT", "TAIL" };
    if (e->count == HAL_ACTS) {
        snprintf(s, n, "%s %s", e->name, k_act[k]);
    } else if (e->count > 1u) {
        snprintf(s, n, "%s, ENG %u", e->name, (unsigned)(k + 1u));
    } else {
        snprintf(s, n, "%s", e->name);
    }
}

/**
 * Status of every catalogue label and CAN message of the lane as its HAL sees them, without
 * side effects: [bus, id, name, direction, age ms (-1: none), accepted count (-1: not counted),
 * status, information]. Status: OK, NONE (never received), STALE (older than its timeout), SSM
 * (failure warning or test), NCD, INVALID (node flag clear), REJECT (frames rejected in a row),
 * TX (sent by the lane).
 */
static void msgs_json(jw_t *j, const world_t *w, uint8_t lane)
{
    const hal_sitl_io_t *io = &w->lane[lane].io;
    const hal_sitl_drv_t *drv = &io->drv;
    uint32_t now = io->hw.time_us;
    uint8_t i, def, k;
    bool any = false;
    for (i = 0; i < (uint8_t)BA_N; i++) {
        const bus_a429_def_t *e = &bus_a429_defs[i];
        const hal_sitl_label_t *s = &drv->a429[i];
        const char *st = "NONE";
        char info[DP_MON_TEXT] = "";
        long age = -1;
        if (s->seen) {
            uint8_t ssm = a429_ssm(s->word);
            age = (long)((now - s->t_us) / DP_US_PER_MS);
            if ((now - s->t_us) > bus_a429_timeout_us(i)) {
                st = "STALE";
            } else if (ssm_good(e->fmt, ssm)) {
                st = "OK";
            } else if ((e->fmt != BP_A429_FMT_DIS) && (e->fmt != BP_A429_FMT_BCD) && (ssm == BP_A429_SSM_NCD)) {
                st = "NCD";
            } else {
                st = "SSM";
            }
            if (i == (uint8_t)BA_MAINT) {
                uint32_t v = a429_field(s->word, BP_A429_DIS_LSB, BP_MAINT_DATA_BITS);
                snprintf(info, sizeof(info), "page %u fails 0x%04X", (unsigned)((v >> BP_MAINT_PAGE_SHIFT) & BP_MAINT_PAGE_MASK),
                         (unsigned)((v >> BP_MAINT_FAIL_SHIFT) & BP_MAINT_FAIL_MASK));
            }
        }
        jw(j, "%s[\"%s\",\"%03o\",\"%s\",\"%s\",%ld,-1,\"%s\",\"%s\"]", any ? "," : "", buses_bus_names[e->ch],
           (unsigned)e->label, e->name, (i == (uint8_t)BA_MAINT) ? "tx" : "rx", age, st, info);
        any = true;
    }
    for (def = 0; def < (uint8_t)BC_N; def++) {
        const bus_can_def_t *e = &bus_can_defs[def];
        const char *bus = buses_bus_names[(e->bus == BP_CAN_A) ? BUS_CAN : BUS_CANB];
        for (k = 0; k < e->count; k++) {
            char name[DP_MON_TEXT];
            char info[DP_MON_TEXT] = "";
            const char *st = "TX";
            long age = -1;
            long count = -1;
            can_inst_name(e, k, name, sizeof(name));
            if (e->rx != 0u) {
                const hal_sitl_canmsg_t *m = &drv->can[e->first + k];
                st = "NONE";
                count = (long)m->count;
                if (m->seen) {
                    age = (long)((now - m->t_us) / DP_US_PER_MS);
                    if ((now - m->t_us) > bus_can_timeout_us(def)) {
                        st = "STALE";
                    } else if (m->rejects > 0u) {
                        st = "REJECT";
                    } else if ((def != (uint8_t)BC_ACT_STS2) && (def != (uint8_t)BC_ROUTE) &&
                               ((m->data[BP_E2E_CTR_BYTE] & BP_F_VALID) == 0u)) {
                        st = "INVALID";
                    } else {
                        st = "OK";
                    }
                }
                if (m->rejects > 0u) {
                    snprintf(info, sizeof(info), "%u rejected in a row", (unsigned)m->rejects);
                } else if ((def == (uint8_t)BC_ROUTE) && drv->route.have) {
                    snprintf(info, sizeof(info), "route %u: %u waypoints", (unsigned)drv->route.route.id,
                             (unsigned)drv->route.route.n);
                } else if ((def == (uint8_t)BC_ROUTE) && m->seen) {
                    snprintf(info, sizeof(info), "no route loaded");
                }
            }
            jw(j, ",[\"%s\",\"%08X\",\"%s\",\"%s\",%ld,%ld,\"%s\",\"%s\"]", bus,
               (unsigned)bus_can_id(def, k, lane), name, (e->rx != 0u) ? "rx" : "tx", age, count, st, info);
        }
    }
}

static void cbit_lane(jw_t *j, const world_t *w, uint8_t lane)
{
    const hal_sitl_drv_t *d = &w->lane[lane].io.drv;
    uint8_t i;
    jw(j, "{\"lane\":\"%c\",\"tests\":[", 'A' + lane);
    for (i = 0; i < BP_CB_N; i++) {
        const hal_sitl_cbit_t *c = &d->cbit[i];
        jw(j, "%s{\"id\":%u,\"name\":\"%s\",\"period_ms\":%u,\"last_s\":%.3f,\"runs\":%u,\"fails\":%u,"
              "\"level\":%u,\"detail\":%u}",
           i ? "," : "", (unsigned)i, hal_sitl_cbit_name(i), (unsigned)(hal_sitl_cbit_period(i) / DP_US_PER_MS),
           (double)c->last_us / DP_US_PER_S, (unsigned)c->runs, (unsigned)c->fails, (unsigned)c->level,
           (unsigned)c->detail);
    }
    jw(j, "]}");
}

size_t busmon_cbit_json(const void *world, char *buf, size_t cap)
{
    const world_t *w = (const world_t *)world;
    jw_t j = { buf, 0, cap, false };
    uint8_t i;
    jw(&j, "[");
    for (i = 0; i < HAL_LANES; i++) {
        if (i) jw(&j, ",");
        cbit_lane(&j, w, i);
    }
    jw(&j, "]");
    return j.full ? 0u : j.n;
}

size_t busmon_json(void *world, char *buf, size_t cap)
{
    world_t *w = (world_t *)world;
    busmon_t *m = &w->bus.mon;
    jw_t j = { buf, 0, cap, false };
    uint8_t lane, b;
    uint32_t k, first, n_sel = 0u;
    static uint32_t sel[DP_MON_SEND];
    const dev_lane_t *d;
    const hal_sitl_drv_t *drv;
    bool any = false;
    if (w->bus.watch < 0 || w->bus.watch >= (int8_t)HAL_LANES) {
        return 0u;
    }
    lane = (uint8_t)w->bus.watch;
    d = &w->bus.lane[lane];
    drv = &w->lane[lane].io.drv;
    if (w->us - m->win_us >= DP_MON_WINDOW_US) {
        double secs = (double)(w->us - m->win_us) / DP_US_PER_S;
        for (k = 0; k < DP_MON_IDS; k++) {
            m->ids[k].rate = (double)m->ids[k].win_count / secs;
            m->ids[k].win_count = 0u;
        }
        m->win_us = w->us;
    }
    jw(&j, "{\"type\":\"bus\",\"t\":%.3f,\"lane\":\"%c\",\"buses\":[", (double)w->us / DP_US_PER_S, 'A' + lane);
    for (b = 0; b < BUS_N; b++) {
        const dev_stat_t *s = &d->st[b];
        const bus_fault_t *f = &d->f[b];
        char ft[DP_MON_FAULT_TEXT] = "";
        if (f->kind != BF_NONE) {
            snprintf(ft, sizeof(ft), "%s %g", buses_fault_names[f->kind], f->value);
        }
        jw(&j, "%s{\"name\":\"%s\",\"kind\":\"%s\",\"load\":%.4f,\"fps\":%.1f,\"frames\":%u,\"errors\":%u,\"fault\":\"%s\"}",
           b ? "," : "", buses_bus_names[b], k_bus_kind[b], s->load, s->fps, (unsigned)s->frames, (unsigned)s->errors, ft);
    }
    jw(&j, "],\"can\":[");
    for (b = 0; b < BP_CAN_BUSES; b++) {
        const hal_sitl_can_hw_t *c = &w->lane[lane].io.hw.can[b];
        jw(&j, "%s{\"name\":\"%s\",\"kbps\":%u,\"tec\":%u,\"rec\":%u,\"bus_off\":%s,\"tx_queue\":%u,"
               "\"load_design\":%.1f}",
           b ? "," : "", (b == BP_CAN_A) ? "CAN-A" : "CAN-B", (unsigned)(bus_can_bps(b) / DP_BPS_PER_KBPS),
           (unsigned)c->tec, (unsigned)c->rec, c->bus_off ? "true" : "false", (unsigned)c->tx_n,
           (double)bus_can_load_pct(b));
    }
    jw(&j, "],\"msgs\":[");
    msgs_json(&j, w, lane);
    jw(&j, "],\"ids\":[");
    for (k = 0; k < DP_MON_IDS; k++) {
        const busmon_id_t *e = &m->ids[k];
        if (!e->used || e->r.lane != lane) {
            continue;
        }
        jw(&j, any ? ",{" : "{");
        any = true;
        jw(&j, "\"count\":%u,\"rate\":%.1f,\"f\":", (unsigned)e->count, e->rate);
        rec_json(&j, &e->r);
        jw(&j, "}");
    }
    jw(&j, "],\"log\":[");
    /* the newest log frames of this lane since the last message, at most DP_MON_SEND */
    first = (m->count - m->sent > DP_MON_LOG) ? m->count - DP_MON_LOG : m->sent;
    for (k = m->count; k != first && n_sel < DP_MON_SEND; k--) {
        const busmon_rec_t *r = &m->log[(k - 1u) % DP_MON_LOG];
        if (r->lane == lane) {
            sel[n_sel++] = (k - 1u) % DP_MON_LOG;
        }
    }
    for (k = 0; k < n_sel; k++) {
        if (k) jw(&j, ",");
        rec_json(&j, &m->log[sel[n_sel - 1u - k]]);
    }
    m->sent = m->count;
    jw(&j, "],\"hal_faults\":[");
    any = false;
    for (k = 0; k < N_FAULT_NAMES; k++) {
        uint16_t c = hal_sitl_fault_count(drv, k_fault_names[k].code);
        if (c > 0u) {
            jw(&j, "%s{\"code\":\"0x%04X\",\"name\":\"%s\",\"count\":%u}", any ? "," : "",
               (unsigned)k_fault_names[k].code, k_fault_names[k].name, (unsigned)c);
            any = true;
        }
    }
    jw(&j, "],\"hal_log\":[");
    {
        uint32_t nrec = (drv->log_count < BP_FLT_LOG) ? drv->log_count : BP_FLT_LOG;
        uint32_t show = (nrec < DP_MON_FAULTS) ? nrec : DP_MON_FAULTS;
        for (k = 0; k < show; k++) {
            const hal_sitl_fault_t *f = &drv->log[(drv->log_head + BP_FLT_LOG - 1u - k) % BP_FLT_LOG];
            const char *file = (f->file != NULL) ? f->file : "";
            const char *slash = strrchr(file, '/');
            jw(&j, "%s{\"t\":%.4f,\"code\":\"0x%04X\",\"name\":\"%s\",\"sev\":%u,\"src\":%u,\"file\":\"%s\","
                   "\"func\":\"%s\",\"line\":%u,\"detail\":%u}",
               k ? "," : "", (double)f->t_us / DP_US_PER_S, (unsigned)f->code, busmon_fault_name(f->code),
               (unsigned)f->sev, (unsigned)f->src, (slash != NULL) ? slash + 1 : file,
               (f->func != NULL) ? f->func : "", (unsigned)f->line, (unsigned)f->detail);
        }
    }
    jw(&j, "],\"cbit\":");
    cbit_lane(&j, w, lane);
    jw(&j, "}");
    return j.full ? 0u : j.n;
}
