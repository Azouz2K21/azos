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
#include "hdlc.h"

/** ARINC 429 labels: receiver, label, format, bits, field start, SDI, resolution, interval. */
const bus_a429_def_t bus_a429_defs[BA_N] = {
    { BP_A429_CH_AHRS, BP_L_PITCH, BP_A429_FMT_BNR, BP_ATT_SIG, 0u, 1u, BP_ATT_RES, BP_ATT_PERIOD_US, "pitch", "deg" },
    { BP_A429_CH_AHRS, BP_L_ROLL, BP_A429_FMT_BNR, BP_ATT_SIG, 0u, 1u, BP_ATT_RES, BP_ATT_PERIOD_US, "roll", "deg" },
    { BP_A429_CH_AHRS, BP_L_THDG, BP_A429_FMT_BNR, BP_HDG_SIG, 0u, 1u, BP_HDG_RES, BP_HDG_PERIOD_US, "true heading", "deg" },
    { BP_A429_CH_ADC, BP_L_PALT, BP_A429_FMT_BNR, BP_PALT_SIG, 0u, 1u, BP_PALT_RES, BP_ADC_PERIOD_US, "pressure altitude", "ft" },
    { BP_A429_CH_ADC, BP_L_CAS, BP_A429_FMT_BNR, BP_CAS_SIG, 0u, 1u, BP_CAS_RES, BP_ADC_PERIOD_US, "computed airspeed", "kt" },
    { BP_A429_CH_ADC, BP_L_ALT_RATE, BP_A429_FMT_BNR, BP_ALTR_SIG, 0u, 1u, BP_ALTR_RES, BP_ADC_PERIOD_US, "altitude rate", "ft/min" },
    { BP_A429_CH_ADC, BP_L_PT, BP_A429_FMT_BNR, BP_PRESS_SIG, 0u, 0u, BP_PRESS_RES, BP_PRESS_PERIOD_US, "total pressure", "hPa" },
    { BP_A429_CH_ADC, BP_L_PS, BP_A429_FMT_BNR, BP_PRESS_SIG, 0u, 0u, BP_PRESS_RES, BP_PRESS_PERIOD_US, "static pressure", "hPa" },
    { BP_A429_CH_ADC, BP_L_TAT, BP_A429_FMT_BNR, BP_TEMP_SIG, 0u, 1u, BP_TEMP_RES, BP_TEMP_PERIOD_US, "total air temperature", "C" },
    { BP_A429_CH_ADC, BP_L_PITOT_HEAT, BP_A429_FMT_BNR, BP_HEAT_SIG, 0u, 1u, BP_HEAT_RES, BP_HEAT_PERIOD_US, "pitot heater current", "A" },
    { BP_A429_CH_ADC, BP_L_TAT_HEAT, BP_A429_FMT_BNR, BP_HEAT_SIG, 0u, 1u, BP_HEAT_RES, BP_HEAT_PERIOD_US, "TAT heater current", "A" },
    { BP_A429_CH_RA, BP_L_RALT, BP_A429_FMT_BNR, BP_RALT_SIG, 0u, 1u, BP_RALT_RES, BP_RALT_PERIOD_US, "radio height", "ft" },
    { BP_A429_CH_GNSS, BP_L_GLAT, BP_A429_FMT_BNR, BP_POS_SIG, 0u, 0u, 1.0f, BP_GNSS_PERIOD_US, "latitude", "code" },
    { BP_A429_CH_GNSS, BP_L_GLAT_F, BP_A429_FMT_FINE, BP_POS_FINE_BITS, BP_POS_FINE_LSB, 1u, 1.0f, BP_GNSS_PERIOD_US, "latitude fine", "code" },
    { BP_A429_CH_GNSS, BP_L_GLON, BP_A429_FMT_BNR, BP_POS_SIG, 0u, 0u, 1.0f, BP_GNSS_PERIOD_US, "longitude", "code" },
    { BP_A429_CH_GNSS, BP_L_GLON_F, BP_A429_FMT_FINE, BP_POS_FINE_BITS, BP_POS_FINE_LSB, 1u, 1.0f, BP_GNSS_PERIOD_US, "longitude fine", "code" },
    { BP_A429_CH_GNSS, BP_L_GALT, BP_A429_FMT_BNR, BP_GALT_SIG, 0u, 0u, BP_GALT_RES, BP_GNSS_PERIOD_US, "GNSS altitude", "ft" },
    { BP_A429_CH_GNSS, BP_L_GVNS, BP_A429_FMT_BNR, BP_GVH_SIG, 0u, 1u, BP_GVH_RES, BP_GNSS_PERIOD_US, "N-S velocity", "kt" },
    { BP_A429_CH_GNSS, BP_L_GVEW, BP_A429_FMT_BNR, BP_GVH_SIG, 0u, 1u, BP_GVH_RES, BP_GNSS_PERIOD_US, "E-W velocity", "kt" },
    { BP_A429_CH_GNSS, BP_L_GVZ, BP_A429_FMT_BNR, BP_GVZ_SIG, 0u, 1u, BP_GVZ_RES, BP_GNSS_PERIOD_US, "vertical velocity", "ft/min" },
    { BP_A429_CH_GNSS, BP_L_MVAR, BP_A429_FMT_BNR, BP_HDG_SIG, 0u, 1u, BP_HDG_RES, BP_GNSS_PERIOD_US, "magnetic variation", "deg" },
    { BP_A429_CH_GNSS, BP_L_UTC, BP_A429_FMT_BCD, BP_UTC_DIGITS, 0u, 1u, 1.0f, BP_UTC_PERIOD_US, "UTC", "hhmm.m" },
    { BP_A429_CH_WRAP, BP_L_MAINT, BP_A429_FMT_DIS, BP_MAINT_DATA_BITS, BP_A429_DIS_LSB, 1u, 1.0f, BP_MAINT_PERIOD_US, "FCC maintenance word", "" }
};

/** CAN messages: DOC, instances, sender, length, direction, first index, interval, fields, name, bus. */
const bus_can_def_t bus_can_defs[BC_N] = {
    { BP_DOC_ACT_CMD, HAL_ACTS, BP_FID_FCC, BP_DLC_CMD, 0u, BT_ACT_CMD, BP_CMD_PERIOD_US, BP_NF_CMD,
      { { 1u, BP_SCALE_POS, "position", "" }, { 0u, 0.0f, "", "" }, { 0u, 0.0f, "", "" } }, "servo command", BP_CAN_A },
    { BP_DOC_ACT_STS1, HAL_ACTS, BP_FID_MCE, BP_DLC_SHORT, 1u, BR_ACT_STS1, BP_ACT_STS_PERIOD_US, BP_NF_SHORT,
      { { 1u, BP_SCALE_POS, "LVDT", "" }, { 1u, BP_SCALE_POS, "command echo", "" }, { 0u, 0.0f, "", "" } },
      "MCE status 1", BP_CAN_A },
    { BP_DOC_ACT_STS2, HAL_ACTS, BP_FID_MCE, BP_DLC_FULL, 1u, BR_ACT_STS2, BP_ACT_STS_PERIOD_US, BP_NF_FULL,
      { { 0u, BP_SCALE_BITW, "BIT", "" }, { 0u, BP_SCALE_BITW, "state, link", "" }, { 1u, BP_SCALE_CUR, "current", "A" } },
      "MCE status 2", BP_CAN_A },
    { BP_DOC_ENG_CMD, HAL_ENGINES, BP_FID_FCC, BP_DLC_CMD, 0u, BT_ENG_CMD, BP_CMD_PERIOD_US, BP_NF_CMD,
      { { 0u, BP_SCALE_WF, "fuel demand", "" }, { 0u, 0.0f, "", "" }, { 0u, 0.0f, "", "" } }, "engine command", BP_CAN_B },
    { BP_DOC_ENG_DAT1, HAL_ENGINES, BP_FID_EIU, BP_DLC_FULL, 1u, BR_ENG_DAT1, BP_ENG_DAT1_PERIOD_US, BP_NF_FULL,
      { { 0u, BP_SCALE_PCT, "N1", "%" }, { 1u, BP_SCALE_TEMP, "TOT", "C" }, { 1u, BP_SCALE_PCT, "torque", "%" } },
      "engine data 1", BP_CAN_B },
    { BP_DOC_ENG_DAT2, HAL_ENGINES, BP_FID_EIU, BP_DLC_SHORT, 1u, BR_ENG_DAT2, BP_ENG_DAT2_PERIOD_US, BP_NF_SHORT,
      { { 0u, BP_SCALE_PRESS, "oil press", "bar" }, { 1u, BP_SCALE_TEMP, "oil temp", "C" }, { 0u, 0.0f, "", "" } },
      "engine data 2", BP_CAN_B },
    { BP_DOC_ENG_DAT3, HAL_ENGINES, BP_FID_EIU, BP_DLC_FULL, 1u, BR_ENG_DAT3, BP_ENG_DAT3_PERIOD_US, BP_NF_FULL,
      { { 0u, BP_SCALE_PCT, "N2", "%" }, { 0u, BP_SCALE_FF, "fuel flow", "kg/h" }, { 0u, BP_SCALE_PRESS, "fuel press", "bar" } },
      "engine data 3", BP_CAN_B },
    { BP_DOC_DRV1, 1u, BP_FID_DMU, BP_DLC_FULL, 1u, BR_DRV1, BP_DRV_PERIOD_US, BP_NF_FULL,
      { { 0u, BP_SCALE_PRESS, "MGB oil press", "bar" }, { 1u, BP_SCALE_TEMP, "MGB oil temp", "C" }, { 1u, BP_SCALE_TEMP, "TGB oil temp", "C" } },
      "drive train 1", BP_CAN_B },
    { BP_DOC_DRV2, 1u, BP_FID_DMU, BP_DLC_FULL, 1u, BR_DRV2, BP_DRV_PERIOD_US, BP_NF_FULL,
      { { 0u, BP_SCALE_VIB, "MR 1/rev vib", "ips" }, { 0u, BP_SCALE_VIB, "MR n/rev vib", "ips" }, { 0u, BP_SCALE_VIB, "TR shaft vib", "ips" } },
      "drive train 2", BP_CAN_B },
    { BP_DOC_DRV3, 1u, BP_FID_DMU, BP_DLC_SHORT, 1u, BR_DRV3, BP_DRV_PERIOD_US, BP_NF_SHORT,
      { { 1u, BP_SCALE_PCT, "MGB torque", "%" }, { 0u, BP_SCALE_PCT, "TGB output speed", "%" }, { 0u, 0.0f, "", "" } },
      "drive train 3", BP_CAN_B },
    { BP_DOC_FUEL1, 1u, BP_FID_FQU, BP_DLC_FULL, 1u, BR_FUEL1, BP_FUEL_PERIOD_US, BP_NF_FULL,
      { { 0u, BP_SCALE_QTY, "main tank", "kg" }, { 0u, BP_SCALE_QTY, "supply tank 1", "kg" }, { 0u, BP_SCALE_QTY, "supply tank 2", "kg" } },
      "fuel quantity", BP_CAN_B },
    { BP_DOC_FUEL2, 1u, BP_FID_FQU, BP_DLC_CMD, 1u, BR_FUEL2, BP_FUEL_PERIOD_US, BP_NF_CMD,
      { { 0u, BP_SCALE_BITW, "switches", "" }, { 0u, 0.0f, "", "" }, { 0u, 0.0f, "", "" } },
      "fuel switches", BP_CAN_B },
    { BP_DOC_ELEC_V, BP_ELEC_V_COUNT, BP_FID_EPM, BP_DLC_CMD, 1u, BR_ELEC_V, BP_ELEC_PERIOD_US, BP_NF_CMD,
      { { 0u, BP_SCALE_VOLT, "voltage", "V" }, { 0u, 0.0f, "", "" }, { 0u, 0.0f, "", "" } },
      "electrical voltage", BP_CAN_B },
    { BP_DOC_ELEC_A, BP_ELEC_A_COUNT, BP_FID_EPM, BP_DLC_CMD, 1u, BR_ELEC_A, BP_ELEC_PERIOD_US, BP_NF_CMD,
      { { 1u, BP_SCALE_AMP, "current", "A" }, { 0u, 0.0f, "", "" }, { 0u, 0.0f, "", "" } },
      "electrical current", BP_CAN_B },
    { BP_DOC_ELEC_SOC, 1u, BP_FID_EPM, BP_DLC_CMD, 1u, BR_ELEC_SOC, BP_ELEC_PERIOD_US, BP_NF_CMD,
      { { 0u, BP_SCALE_PCT, "battery charge", "%" }, { 0u, 0.0f, "", "" }, { 0u, 0.0f, "", "" } },
      "battery charge", BP_CAN_B },
    { BP_DOC_ELEC_ST, 1u, BP_FID_EPM, BP_DLC_CMD, 1u, BR_ELEC_ST, BP_ELEC_PERIOD_US, BP_NF_CMD,
      { { 0u, BP_SCALE_BITW, "status", "" }, { 0u, 0.0f, "", "" }, { 0u, 0.0f, "", "" } },
      "electrical status", BP_CAN_B },
    { BP_DOC_ROUTE, 1u, BP_FID_MDL, BP_DLC_FULL, 1u, BR_ROUTE, BP_ROUTE_PERIOD_US, BP_NF_SEGMENT,
      { { 0u, 0.0f, "", "" }, { 0u, 0.0f, "", "" }, { 0u, 0.0f, "", "" } },
      "route segment", BP_CAN_B },
    { BP_DOC_OBST, 1u, BP_FID_MDL, BP_DLC_FULL, 1u, BR_OBST, BP_OBST_PERIOD_US, BP_NF_SEGMENT,
      { { 0u, 0.0f, "", "" }, { 0u, 0.0f, "", "" }, { 0u, 0.0f, "", "" } },
      "obstacle segment", BP_CAN_B },
    { BP_DOC_ECU_SUP, HAL_ENGINES, BP_FID_FCC, BP_DLC_FULL, 0u, BT_ECU_SUP, BP_CMD_PERIOD_US, BP_NF_FULL,
      { { 0u, BP_SCALE_WF, "collective", "" }, { 0u, BP_SCALE_PCT, "NR reference", "%" },
        { 0u, BP_SCALE_BITW, "selection", "" } },
      "ECU supervision", BP_CAN_E },
    { BP_DOC_ECU_STS1, BP_ECU_CHANNELS, BP_FID_ECU, BP_DLC_FULL, 1u, BR_ECU_STS1, BP_ECU_STS1_PERIOD_US, BP_NF_FULL,
      { { 0u, BP_SCALE_BITW, "state word", "" }, { 0u, BP_SCALE_WF, "fuel demand", "" },
        { 0u, BP_SCALE_PCT, "N2 reference", "%" } },
      "ECU status 1", BP_CAN_E },
    { BP_DOC_ECU_STS2, BP_ECU_CHANNELS, BP_FID_ECU, BP_DLC_FULL, 1u, BR_ECU_STS2, BP_ECU_STS2_PERIOD_US, BP_NF_FULL,
      { { 0u, BP_SCALE_BITW, "fault word", "" }, { 0u, BP_SCALE_BITW, "information word", "" },
        { 1u, BP_SCALE_PCT, "torque margin", "%" } },
      "ECU status 2", BP_CAN_E }
};

/**
 * @brief Catalogue entry of a received label.
 *
 * @llr LLR-HAL-BUS-001 bus_a429_find shall return the index of the catalogue entry with the
 *      receiver and label given, or BA_N when there is none.
 * @trace HLR-HAL-020
 */
azos_u8 bus_a429_find(azos_u8 ch, azos_u8 label)
{
    azos_u8 i;
    azos_u8 found = (azos_u8)BA_N;
    for (i = 0u; (i < (azos_u8)BA_N) && (found == (azos_u8)BA_N); i++) {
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
azos_u32 bus_a429_timeout_us(azos_u8 idx)
{
    return (idx < (azos_u8)BA_N) ? (BP_TMO_PERIODS * bus_a429_defs[idx].period_us) : 0u;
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
azos_u32 bus_a429_bnr_word(azos_u8 idx, azos_f32 value, azos_u8 sdi, azos_u8 ssm)
{
    azos_u32 w = 0u;
    if (idx < (azos_u8)BA_N) {
        const bus_a429_def_t *d = &bus_a429_defs[idx];
        azos_u32 data = a429_bnr_bits(a429_bnr_quantize(value, d->res, d->sig), d->sig);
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
azos_f32 bus_a429_bnr(azos_u8 idx, azos_u32 w)
{
    azos_f32 v = 0.0f;
    if (idx < (azos_u8)BA_N) {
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
azos_u32 bus_can_id(azos_u8 def, azos_u8 inst, azos_u8 lane)
{
    azos_u32 id = 0u;
    if (def < (azos_u8)BC_N) {
        a825_id_t f;
        f.lcc = BP_A825_LCC_NOC;
        f.fid = bus_can_defs[def].fid;
        f.lcl = BP_CAN_LCL;
        f.pvt = 0u;
        f.doc = (azos_u16)(bus_can_defs[def].doc + inst);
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
azos_u16 bus_can_data_id(azos_u8 def, azos_u8 inst, azos_u8 lane)
{
    azos_u16 id = 0u;
    if (def < (azos_u8)BC_N) {
        id = (azos_u16)((azos_u16)(bus_can_defs[def].doc + inst) |
                        (azos_u16)((azos_u16)(lane & BP_A825_RCI_MASK) << BP_E2E_ID_RCI_SHIFT));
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
azos_bool bus_can_lookup(azos_u32 id, azos_u8 *def, azos_u8 *inst)
{
    a825_id_t f;
    azos_u8 i;
    azos_bool found = AZOS_FALSE;
    a825_fields(id, &f);
    for (i = 0u; (i < (azos_u8)BC_N) && !found && (f.lcc == BP_A825_LCC_NOC); i++) {
        const bus_can_def_t *d = &bus_can_defs[i];
        if ((d->fid == f.fid) && (f.doc >= d->doc) && (f.doc < (azos_u16)(d->doc + d->count))) {
            *def = i;
            *inst = (azos_u8)(f.doc - d->doc);
            found = AZOS_TRUE;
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
azos_u32 bus_can_timeout_us(azos_u8 def)
{
    return (def < (azos_u8)BC_N) ? (BP_TMO_PERIODS * bus_can_defs[def].period_us) : 0u;
}

/**
 * @brief 16-bit code of a field value.
 *
 * @llr LLR-HAL-BUS-009 field_code shall return value / lsb rounded to the nearest integer and
 *      limited to -32768..32767 (signed) or 0..65535 (unsigned), as 16 bits.
 * @trace HLR-HAL-022
 */
static azos_u16 field_code(const bus_can_field_t *f, azos_f32 value)
{
    azos_f32 lo = (f->sgn != 0u) ? BP_I16_MIN : 0.0f;
    azos_f32 hi = (f->sgn != 0u) ? BP_I16_MAX : BP_U16_MAX;
    azos_f32 c = (f->lsb > 0.0f) ? floorf((value / f->lsb) + BP_HALF) : 0.0f;
    azos_u16 code;
    if (!(c >= lo)) {
        c = lo;
    }
    if (c > hi) {
        c = hi;
    }
    if (c < 0.0f) {
        code = (azos_u16)((azos_s32)BP_U16_RANGE + (azos_s32)c);
    } else {
        code = (azos_u16)c;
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
void bus_can_pack(azos_u8 def, const azos_f32 *v, azos_u8 flags, azos_u8 *data)
{
    if ((def < (azos_u8)BC_N) && (v != NULL) && (data != NULL)) {
        const bus_can_def_t *d = &bus_can_defs[def];
        azos_u8 k;
        for (k = 0u; k < BP_CAN_DATA_MAX; k++) {
            data[k] = 0u;
        }
        data[BP_E2E_CTR_BYTE] = (azos_u8)(flags & BP_E2E_FLAGS_MASK);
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
void bus_can_unpack(azos_u8 def, const azos_u8 *data, azos_f32 *v)
{
    if ((def < (azos_u8)BC_N) && (v != NULL) && (data != NULL)) {
        const bus_can_def_t *d = &bus_can_defs[def];
        azos_u8 k;
        for (k = 0u; k < d->nf; k++) {
            azos_u16 raw = can_get_u16(&data[BP_E2E_DATA_BYTE + (BP_CAN_FIELD_BYTES * k)]);
            azos_s32 code = (azos_s32)raw;
            if ((d->f[k].sgn != 0u) && ((raw & BP_I16_SIGN) != 0u)) {
                code = (azos_s32)raw - BP_U16_RANGE;
            }
            v[k] = (azos_f32)code * d->f[k].lsb;
        }
    }
}

/**
 * @brief Bit rate of a lane CAN bus.
 *
 * @llr LLR-HAL-BUS-012 bus_can_bps shall return BP_CAN_A_BPS for BP_CAN_A, BP_CAN_E_BPS for
 *      BP_CAN_E and BP_CAN_B_BPS for any other bus.
 * @trace HLR-HAL-066
 */
azos_u32 bus_can_bps(azos_u8 bus)
{
    azos_u32 bps = BP_CAN_B_BPS;
    if (bus == BP_CAN_A) {
        bps = BP_CAN_A_BPS;
    } else if (bus == BP_CAN_E) {
        bps = BP_CAN_E_BPS;
    } else {
        /* CAN-B */
    }
    return bps;
}

/**
 * @brief Worst-case load of a lane CAN bus from the catalogue.
 *
 * @llr LLR-HAL-BUS-013 bus_can_load_pct shall return, in percent of the bus bit rate, the sum over
 *      the catalogue entries of the bus of instances x (1 s / transmit interval) x the longest
 *      extended frame of the entry's length (can_frame_bits_max: every stuff bit, the tail and the
 *      intermission).
 * @trace HLR-HAL-066
 */
azos_f32 bus_can_load_pct(azos_u8 bus)
{
    azos_f32 bits = 0.0f;
    azos_u8 i;
    for (i = 0u; i < (azos_u8)BC_N; i++) {
        const bus_can_def_t *d = &bus_can_defs[i];
        if ((d->bus == bus) && (d->period_us > 0u)) {
            azos_f32 rate = (azos_f32)BP_US_PER_SEC / (azos_f32)d->period_us;
            bits += (azos_f32)d->count * rate * (azos_f32)can_frame_bits_max(1u, d->dlc);
        }
    }
    return (bits * (azos_f32)BP_PCT_U) / (azos_f32)bus_can_bps(bus);
}

/**
 * @brief Bit rate of an ARINC 429 receiver.
 *
 * @llr LLR-HAL-BUS-014 bus_a429_bps shall return BP_A429_LS_BPS for the radar altimeter receiver
 *      BP_A429_CH_RA and BP_A429_HS_BPS for any other receiver.
 * @trace HLR-HAL-066
 */
azos_u32 bus_a429_bps(azos_u8 ch)
{
    return (ch == BP_A429_CH_RA) ? BP_A429_LS_BPS : BP_A429_HS_BPS;
}

/**
 * @brief Worst-case load of an ARINC 429 receiver from the label catalogue.
 *
 * @llr LLR-HAL-BUS-015 bus_a429_load_pct shall return, in percent of the receiver's bit rate
 *      (bus_a429_bps), the sum over the catalogue labels of the receiver of (1 s / transmit
 *      interval) x BP_A429_WORD_BITS (32 bits and the 4-bit gap).
 * @trace HLR-HAL-066
 */
azos_f32 bus_a429_load_pct(azos_u8 ch)
{
    azos_f32 bits = 0.0f;
    azos_u8 i;
    for (i = 0u; i < (azos_u8)BA_N; i++) {
        const bus_a429_def_t *d = &bus_a429_defs[i];
        if ((d->ch == ch) && (d->period_us > 0u)) {
            bits += ((azos_f32)BP_US_PER_SEC / (azos_f32)d->period_us) * (azos_f32)BP_A429_WORD_BITS;
        }
    }
    return (bits * (azos_f32)BP_PCT_U) / (azos_f32)bus_a429_bps(ch);
}

/**
 * @brief Worst-case load of a lane's CCDL transmitter.
 *
 * @llr LLR-HAL-BUS-016 bus_ccdl_load_pct shall return, in percent of BP_CCDL_BPS, the load of a
 *      CCDL transmitter that sends the n messages of the lengths given once per period_us, each
 *      in a frame of its longest wire length (hdlc_wire_max) at BP_CCDL_BITS_PER_BYTE bits per
 *      byte; it shall return 0 for no message or a zero interval.
 * @trace HLR-HAL-066
 */
azos_f32 bus_ccdl_load_pct(const azos_u16 *len, azos_u8 n, azos_u32 period_us)
{
    azos_f32 bits = 0.0f;
    azos_u8 i;
    if ((len != NULL) && (period_us > 0u)) {
        for (i = 0u; i < n; i++) {
            bits += (azos_f32)hdlc_wire_max(len[i]) * (azos_f32)BP_CCDL_BITS_PER_BYTE;
        }
        bits *= (azos_f32)BP_US_PER_SEC / (azos_f32)period_us;
    }
    return (bits * (azos_f32)BP_PCT_U) / (azos_f32)BP_CCDL_BPS;
}
