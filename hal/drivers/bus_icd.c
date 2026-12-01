/**
 * @file bus_icd.c
 * @brief Message catalogue of the avionics buses. See bus_icd.h.
 */
#include <math.h>
#include <stddef.h>

#include "a429.h"
#include "bus_icd.h"
#include "can.h"
#include "hal.h"

/** ARINC 429 labels: receiver, label, format, bits, field start, SDI, resolution, interval. */
const bus_a429_def_t bus_a429_defs[BA_N] = {
    { BP_A429_CH_AHRS, BP_L_PITCH, BP_A429_FMT_BNR, BP_ATT_SIG, 0u, 1u, BP_ATT_RES, BP_ATT_PERIOD_US, "pitch", "deg" },
    { BP_A429_CH_AHRS, BP_L_ROLL, BP_A429_FMT_BNR, BP_ATT_SIG, 0u, 1u, BP_ATT_RES, BP_ATT_PERIOD_US, "roll", "deg" },
    { BP_A429_CH_AHRS, BP_L_THDG, BP_A429_FMT_BNR, BP_HDG_SIG, 0u, 1u, BP_HDG_RES, BP_HDG_PERIOD_US, "true heading", "deg" },
    { BP_A429_CH_ADC, BP_L_PALT, BP_A429_FMT_BNR, BP_PALT_SIG, 0u, 1u, BP_PALT_RES, BP_ADC_PERIOD_US, "pressure altitude", "ft" },
    { BP_A429_CH_ADC, BP_L_CAS, BP_A429_FMT_BNR, BP_CAS_SIG, 0u, 1u, BP_CAS_RES, BP_ADC_PERIOD_US, "computed airspeed", "kt" },
    { BP_A429_CH_ADC, BP_L_ALT_RATE, BP_A429_FMT_BNR, BP_ALTR_SIG, 0u, 1u, BP_ALTR_RES, BP_ADC_PERIOD_US, "altitude rate", "ft/min" },
    { BP_A429_CH_ADC, BP_L_PT, BP_A429_FMT_BNR, BP_PRESS_SIG, 0u, 1u, BP_PRESS_RES, BP_PRESS_PERIOD_US, "total pressure", "hPa" },
    { BP_A429_CH_ADC, BP_L_PS, BP_A429_FMT_BNR, BP_PRESS_SIG, 0u, 1u, BP_PRESS_RES, BP_PRESS_PERIOD_US, "static pressure", "hPa" },
    { BP_A429_CH_ADC, BP_L_TAT, BP_A429_FMT_BNR, BP_TEMP_SIG, 0u, 1u, BP_TEMP_RES, BP_TEMP_PERIOD_US, "total air temperature", "C" },
    { BP_A429_CH_ADC, BP_L_SAT, BP_A429_FMT_BNR, BP_TEMP_SIG, 0u, 1u, BP_TEMP_RES, BP_TEMP_PERIOD_US, "static air temperature", "C" },
    { BP_A429_CH_ADC, BP_L_ADC_DIS, BP_A429_FMT_DIS, BP_DIS_BITS, BP_A429_DIS_LSB, 1u, 1.0f, BP_TEMP_PERIOD_US, "probe heat discretes", "" },
    { BP_A429_CH_RA, BP_L_RALT, BP_A429_FMT_BNR, BP_RALT_SIG, 0u, 1u, BP_RALT_RES, BP_RALT_PERIOD_US, "radio height", "ft" },
    { BP_A429_CH_GNSS, BP_L_GLAT, BP_A429_FMT_BNR, BP_POS_SIG, 0u, 0u, 1.0f, BP_GNSS_PERIOD_US, "latitude", "code" },
    { BP_A429_CH_GNSS, BP_L_GLAT_F, BP_A429_FMT_FINE, BP_POS_FINE_BITS, BP_POS_FINE_LSB, 1u, 1.0f, BP_GNSS_PERIOD_US, "latitude fine", "code" },
    { BP_A429_CH_GNSS, BP_L_GLON, BP_A429_FMT_BNR, BP_POS_SIG, 0u, 0u, 1.0f, BP_GNSS_PERIOD_US, "longitude", "code" },
    { BP_A429_CH_GNSS, BP_L_GLON_F, BP_A429_FMT_FINE, BP_POS_FINE_BITS, BP_POS_FINE_LSB, 1u, 1.0f, BP_GNSS_PERIOD_US, "longitude fine", "code" },
    { BP_A429_CH_GNSS, BP_L_GALT, BP_A429_FMT_BNR, BP_GALT_SIG, 0u, 0u, BP_GALT_RES, BP_GNSS_PERIOD_US, "GNSS altitude", "ft" },
    { BP_A429_CH_GNSS, BP_L_GVNS, BP_A429_FMT_BNR, BP_GVH_SIG, 0u, 1u, BP_GVH_RES, BP_GNSS_PERIOD_US, "N-S velocity", "kt" },
    { BP_A429_CH_GNSS, BP_L_GVEW, BP_A429_FMT_BNR, BP_GVH_SIG, 0u, 1u, BP_GVH_RES, BP_GNSS_PERIOD_US, "E-W velocity", "kt" },
    { BP_A429_CH_GNSS, BP_L_GVZ, BP_A429_FMT_BNR, BP_GVZ_SIG, 0u, 1u, BP_GVZ_RES, BP_GNSS_PERIOD_US, "vertical velocity", "ft/min" },
    { BP_A429_CH_GNSS, BP_L_UTC, BP_A429_FMT_BCD, BP_UTC_DIGITS, 0u, 1u, 1.0f, BP_UTC_PERIOD_US, "UTC", "hhmm.m" },
    { BP_A429_CH_WRAP, BP_L_MAINT, BP_A429_FMT_DIS, BP_WORD16_BITS, BP_A429_DIS_LSB, 1u, 1.0f, BP_MAINT_PERIOD_US, "FCC maintenance word", "" }
};

/** CAN messages: DOC, instances, sender, length, direction, first index, interval, fields. */
const bus_can_def_t bus_can_defs[BC_N] = {
    { BP_DOC_ACT_CMD, HAL_ACTS, BP_FID_FCC, BP_DLC_CMD, 0u, BT_ACT_CMD, BP_CMD_PERIOD_US, 1u,
      { { 1u, BP_SCALE_POS, "position", "" }, { 0u, 0.0f, "", "" }, { 0u, 0.0f, "", "" } }, "servo command" },
    { BP_DOC_ACT_STS1, HAL_ACTS, BP_FID_MCE, BP_DLC_FULL, 1u, BR_ACT_STS1, BP_ACT_STS1_PERIOD_US, 3u,
      { { 1u, BP_SCALE_POS, "LVDT", "" }, { 1u, BP_SCALE_POS, "echo", "" }, { 1u, BP_SCALE_FORCE, "force fight", "%" } },
      "MCE fast status" },
    { BP_DOC_ACT_STS2, HAL_ACTS, BP_FID_MCE, BP_DLC_FULL, 1u, BR_ACT_STS2, BP_ACT_STS2_PERIOD_US, 3u,
      { { 1u, BP_SCALE_CUR, "current", "A" }, { 1u, BP_SCALE_TEMP, "temp", "C" }, { 0u, BP_SCALE_BITW, "BIT", "" } },
      "MCE slow status" },
    { BP_DOC_ENG_CMD, HAL_ENGINES, BP_FID_FCC, BP_DLC_CMD, 0u, BT_ENG_CMD, BP_CMD_PERIOD_US, 1u,
      { { 0u, BP_SCALE_WF, "fuel demand", "" }, { 0u, 0.0f, "", "" }, { 0u, 0.0f, "", "" } }, "engine command" },
    { BP_DOC_ENG_DAT1, HAL_ENGINES, BP_FID_EIU, BP_DLC_FULL, 1u, BR_ENG_DAT1, BP_ENG_DAT1_PERIOD_US, 3u,
      { { 0u, BP_SCALE_PCT, "N1", "%" }, { 1u, BP_SCALE_TEMP, "TOT", "C" }, { 1u, BP_SCALE_PCT, "torque", "%" } },
      "engine data 1" },
    { BP_DOC_ENG_DAT2, HAL_ENGINES, BP_FID_EIU, BP_DLC_FULL, 1u, BR_ENG_DAT2, BP_ENG_DAT2_PERIOD_US, 3u,
      { { 0u, BP_SCALE_PRESS, "oil press", "bar" }, { 1u, BP_SCALE_TEMP, "oil temp", "C" }, { 0u, BP_SCALE_VIB, "vibration", "ips" } },
      "engine data 2" },
    { BP_DOC_ENG_DAT3, HAL_ENGINES, BP_FID_EIU, BP_DLC_FULL, 1u, BR_ENG_DAT3, BP_ENG_DAT3_PERIOD_US, 3u,
      { { 0u, BP_SCALE_PCT, "N2", "%" }, { 0u, BP_SCALE_FF, "fuel flow", "kg/h" }, { 0u, BP_SCALE_PRESS, "fuel press", "bar" } },
      "engine data 3" },
    { BP_DOC_DRV1, 1u, BP_FID_DMU, BP_DLC_FULL, 1u, BR_DRV1, BP_DRV_PERIOD_US, 3u,
      { { 0u, BP_SCALE_PRESS, "MGB oil press", "bar" }, { 1u, BP_SCALE_TEMP, "MGB oil temp", "C" }, { 1u, BP_SCALE_TEMP, "TGB oil temp", "C" } },
      "drive train 1" },
    { BP_DOC_DRV2, 1u, BP_FID_DMU, BP_DLC_FULL, 1u, BR_DRV2, BP_DRV_PERIOD_US, 3u,
      { { 0u, BP_SCALE_VIB, "MGB vib", "ips" }, { 0u, BP_SCALE_VIB, "TGB vib", "ips" }, { 0u, BP_SCALE_PRESS, "TGB oil press", "bar" } },
      "drive train 2" },
    { BP_DOC_FUEL, 1u, BP_FID_FQU, BP_DLC_FULL, 1u, BR_FUEL, BP_FUEL_PERIOD_US, 3u,
      { { 0u, BP_SCALE_QTY, "tank 1", "kg" }, { 0u, BP_SCALE_QTY, "tank 2", "kg" }, { 1u, BP_SCALE_TEMP, "fuel temp", "C" } },
      "fuel quantity" }
};

/**
 * @brief Catalogue entry of a received label.
 *
 * @llr LLR-HAL-BUS-001 bus_a429_find shall return the index of the catalogue entry with the
 *      receiver and label given, or BA_N when there is none.
 * @trace HLR-HAL-020
 */
uint8_t bus_a429_find(uint8_t ch, uint8_t label)
{
    uint8_t i;
    uint8_t found = (uint8_t)BA_N;
    for (i = 0u; (i < (uint8_t)BA_N) && (found == (uint8_t)BA_N); i++) {
        if ((bus_a429_defs[i].ch == ch) && (bus_a429_defs[i].label == label)) {
            found = i;
        }
    }
    return found;
}

/**
 * @brief Refresh timeout of a label.
 *
 * @llr LLR-HAL-BUS-002 bus_a429_timeout_us shall return three transmit intervals of the label,
 *      or 0 for an index not below BA_N.
 * @trace HLR-HAL-021
 */
uint32_t bus_a429_timeout_us(uint8_t idx)
{
    return (idx < (uint8_t)BA_N) ? (BP_TMO_PERIODS * bus_a429_defs[idx].period_us) : 0u;
}

/**
 * @brief ARINC 429 word of a BNR value.
 *
 * @llr LLR-HAL-BUS-003 bus_a429_bnr_word shall return the word of LLR-HAL-A429-003 for the label
 *      of the entry, with the value quantized to the entry's resolution and significant bits
 *      (LLR-HAL-A429-008), the SDI given when the entry carries an SDI and the SSM given; 0 for an
 *      index not below BA_N.
 * @trace HLR-HAL-020
 */
uint32_t bus_a429_bnr_word(uint8_t idx, float value, uint8_t sdi, uint8_t ssm)
{
    uint32_t w = 0u;
    if (idx < (uint8_t)BA_N) {
        const bus_a429_def_t *d = &bus_a429_defs[idx];
        uint32_t data = a429_bnr_bits(a429_bnr_quantize(value, d->res, d->sig), d->sig);
        w = a429_word(d->label, (d->sdi != 0u) ? sdi : 0u, data, ssm);
    }
    return w;
}

/**
 * @brief BNR value of a word.
 *
 * @llr LLR-HAL-BUS-004 bus_a429_bnr shall return the BNR value of the word with the entry's
 *      significant bits and resolution, or 0 for an index not below BA_N.
 * @trace HLR-HAL-020
 */
float bus_a429_bnr(uint8_t idx, uint32_t w)
{
    float v = 0.0f;
    if (idx < (uint8_t)BA_N) {
        v = a429_bnr_value(w, bus_a429_defs[idx].sig, bus_a429_defs[idx].res);
    }
    return v;
}

/**
 * @brief ARINC 825 identifier of a message instance sent on a lane's bus.
 *
 * @llr LLR-HAL-BUS-005 bus_can_id shall return the identifier of LLR-HAL-CAN-001 with LCC normal
 *      operation, the sender's FID, LCL 1, PVT 0, DOC = the entry's DOC + instance and RCI = the
 *      lane; 0 for an entry not below BC_N.
 * @trace HLR-HAL-022
 */
uint32_t bus_can_id(uint8_t def, uint8_t inst, uint8_t lane)
{
    uint32_t id = 0u;
    if (def < (uint8_t)BC_N) {
        a825_id_t f;
        f.lcc = BP_A825_LCC_NOC;
        f.fid = bus_can_defs[def].fid;
        f.lcl = BP_CAN_LCL;
        f.pvt = 0u;
        f.doc = (uint16_t)(bus_can_defs[def].doc + inst);
        f.rci = lane;
        id = a825_id(&f);
    }
    return id;
}

/**
 * @brief End-to-end data ID of a message instance.
 *
 * @llr LLR-HAL-BUS-006 bus_can_data_id shall return (DOC + instance) | lane << 14; 0 for an entry
 *      not below BC_N.
 * @trace HLR-HAL-023
 */
uint16_t bus_can_data_id(uint8_t def, uint8_t inst, uint8_t lane)
{
    uint16_t id = 0u;
    if (def < (uint8_t)BC_N) {
        id = (uint16_t)((uint16_t)(bus_can_defs[def].doc + inst) |
                        (uint16_t)((uint16_t)(lane & BP_A825_RCI_MASK) << BP_E2E_ID_RCI_SHIFT));
    }
    return id;
}

/**
 * @brief Catalogue entry of an identifier.
 *
 * @llr LLR-HAL-BUS-007 bus_can_lookup shall find the entry whose sender FID equals the
 *      identifier's FID and whose DOC range (DOC .. DOC + instances - 1) holds the identifier's
 *      DOC, give the entry and instance and return true; it shall return false for an extended
 *      identifier with another LCC or none found.
 * @trace HLR-HAL-022, HLR-HAL-024
 */
bool bus_can_lookup(uint32_t id, uint8_t *def, uint8_t *inst)
{
    a825_id_t f;
    uint8_t i;
    bool found = false;
    a825_fields(id, &f);
    for (i = 0u; (i < (uint8_t)BC_N) && !found && (f.lcc == BP_A825_LCC_NOC); i++) {
        const bus_can_def_t *d = &bus_can_defs[i];
        if ((d->fid == f.fid) && (f.doc >= d->doc) && (f.doc < (uint16_t)(d->doc + d->count))) {
            *def = i;
            *inst = (uint8_t)(f.doc - d->doc);
            found = true;
        }
    }
    return found;
}

/**
 * @brief Refresh timeout of a message.
 *
 * @llr LLR-HAL-BUS-008 bus_can_timeout_us shall return three transmit intervals of the entry,
 *      or 0 for an entry not below BC_N.
 * @trace HLR-HAL-024
 */
uint32_t bus_can_timeout_us(uint8_t def)
{
    return (def < (uint8_t)BC_N) ? (BP_TMO_PERIODS * bus_can_defs[def].period_us) : 0u;
}

/**
 * @brief 16-bit code of a field value.
 *
 * @llr LLR-HAL-BUS-009 field_code shall return value / lsb rounded to the nearest integer and
 *      limited to -32768..32767 (signed) or 0..65535 (unsigned), as 16 bits.
 * @trace HLR-HAL-022
 */
static uint16_t field_code(const bus_can_field_t *f, float value)
{
    float lo = (f->sgn != 0u) ? BP_I16_MIN : 0.0f;
    float hi = (f->sgn != 0u) ? BP_I16_MAX : BP_U16_MAX;
    float c = (f->lsb > 0.0f) ? floorf((value / f->lsb) + BP_HALF) : 0.0f;
    uint16_t code;
    if (!(c >= lo)) {
        c = lo;
    }
    if (c > hi) {
        c = hi;
    }
    if (c < 0.0f) {
        code = (uint16_t)((int32_t)BP_U16_RANGE + (int32_t)c);
    } else {
        code = (uint16_t)c;
    }
    return code;
}

/**
 * @brief Fill the data bytes of a message.
 *
 * @llr LLR-HAL-BUS-010 bus_can_pack shall clear the data bytes of the entry's length, set the
 *      high nibble of byte 1 to the flags and store each field code (LLR-HAL-BUS-009) big-endian
 *      at bytes 2 + 2 k; the CRC and counter are left for e2e_protect.
 * @trace HLR-HAL-022
 */
void bus_can_pack(uint8_t def, const float *v, uint8_t flags, uint8_t *data)
{
    if ((def < (uint8_t)BC_N) && (v != NULL) && (data != NULL)) {
        const bus_can_def_t *d = &bus_can_defs[def];
        uint8_t k;
        for (k = 0u; k < BP_CAN_DATA_MAX; k++) {
            data[k] = 0u;
        }
        data[BP_E2E_CTR_BYTE] = (uint8_t)(flags & BP_E2E_FLAGS_MASK);
        for (k = 0u; k < d->nf; k++) {
            can_put_u16(&data[BP_E2E_DATA_BYTE + (BP_CAN_FIELD_BYTES * k)], field_code(&d->f[k], v[k]));
        }
    }
}

/**
 * @brief Field values of a message.
 *
 * @llr LLR-HAL-BUS-011 bus_can_unpack shall give each field of the entry as its big-endian code
 *      (two's complement when signed) times its lsb.
 * @trace HLR-HAL-022
 */
void bus_can_unpack(uint8_t def, const uint8_t *data, float *v)
{
    if ((def < (uint8_t)BC_N) && (v != NULL) && (data != NULL)) {
        const bus_can_def_t *d = &bus_can_defs[def];
        uint8_t k;
        for (k = 0u; k < d->nf; k++) {
            uint16_t raw = can_get_u16(&data[BP_E2E_DATA_BYTE + (BP_CAN_FIELD_BYTES * k)]);
            int32_t code = (int32_t)raw;
            if ((d->f[k].sgn != 0u) && ((raw & BP_I16_SIGN) != 0u)) {
                code = (int32_t)raw - BP_U16_RANGE;
            }
            v[k] = (float)code * d->f[k].lsb;
        }
    }
}
