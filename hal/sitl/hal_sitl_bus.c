/**
 * @file hal_sitl_bus.c
 * @brief HAL bus drivers of the SITL platform: decode and check the wire data of the ARINC 429,
 *        CAN, CCDL, SPI, I2C and discrete hardware into the hal.h structures, encode the
 *        commands, report every detected failure with its own fault code and run the
 *        continuous built-in test of the buses and the board. See hal_sitl_bus.h.
 */
#include <stddef.h>
#include <string.h>

#include "a429.h"
#include "azos_port_host.h"
#include "crc.h"
#include "hal_sitl.h"
#include "spi.h"

/** One CBIT test: name, period and persistence. */
typedef struct {
    const char *name;    /**< Name. */
    uint32_t period_us;  /**< Period, us. */
    uint8_t persist;     /**< Consecutive failing (and passing) runs to declare (and clear). */
} cb_def_t;

/** CBIT tests, indexed by BP_CB_*. */
static const cb_def_t k_cb[BP_CB_N] = {
    { "A429 parity rate", BP_CB_SLOW_US, BP_CB_PERSIST_1 },
    { "A429 SSM rate", BP_CB_SLOW_US, BP_CB_PERSIST_1 },
    { "A429 label refresh", BP_CB_MED_US, BP_CB_PERSIST_1 },
    { "A429 wrap-around", BP_CB_MED_US, BP_CB_PERSIST_2 },
    { "CAN error state", BP_CB_FAST_US, BP_CB_PERSIST_1 },
    { "CAN E2E rate", BP_CB_SLOW_US, BP_CB_PERSIST_1 },
    { "CAN refresh", BP_CB_MED_US, BP_CB_PERSIST_1 },
    { "CAN bus load", BP_CB_SLOW_US, BP_CB_PERSIST_2 },
    { "CAN self-reception", BP_CB_MED_US, BP_CB_PERSIST_2 },
    { "CCDL framing", BP_CB_SLOW_US, BP_CB_PERSIST_1 },
    { "IMU SPI", BP_CB_SLOW_US, BP_CB_PERSIST_1 },
    { "ADC SPI", BP_CB_SLOW_US, BP_CB_PERSIST_1 },
    { "MAG SPI", BP_CB_SLOW_US, BP_CB_PERSIST_1 },
    { "I2C", BP_CB_SLOW_US, BP_CB_PERSIST_1 },
    { "Board temperature", BP_CB_SLOW_US, BP_CB_PERSIST_1 },
    { "Power rail", BP_CB_MED_US, BP_CB_PERSIST_2 },
    { "NVM page CRC", BP_CB_SLOW_US, BP_CB_PERSIST_1 }
};

/* ---- Fault reporting ------------------------------------------------------------------------ */

/**
 * @brief Counter slot of a fault code.
 *
 * @llr LLR-HAL-BUS-100 flt_slot shall return group (bits 8-10) x 32 + index (bits 0-4) of the
 *      code.
 * @trace HLR-HAL-035
 */
static uint16_t flt_slot(uint16_t code)
{
    return (uint16_t)((((uint32_t)code >> BP_FLT_GROUP_SHIFT) & BP_FLT_GROUP_MASK) * BP_FLT_GROUP_SLOTS +
                      ((uint32_t)code & BP_FLT_INDEX_MASK));
}

/**
 * @brief Report a detected failure.
 *
 * @llr LLR-HAL-BUS-101 hal_sitl_bus_fault shall count the detection against its code
 *      (saturating) and, for the first detection of the code or when at least 100 ms have passed
 *      since the code was last recorded, write a record of time, code, severity, source, file,
 *      function, line and detail into the fault ring, overwriting the oldest record.
 * @trace HLR-HAL-035
 */
void hal_sitl_bus_fault(hal_sitl_drv_t *d, uint32_t t_us, uint16_t code, uint8_t sev, uint8_t src,
                        const char *file, const char *func, uint16_t line, uint32_t detail)
{
    uint16_t s = flt_slot(code);
    if (d->flt_count[s] < UINT16_MAX) {
        d->flt_count[s]++;
    }
    if ((d->flt_count[s] == 1u) || ((uint32_t)(t_us - d->flt_last_us[s]) >= BP_FLT_REPEAT_US)) {
        hal_sitl_fault_t *f = &d->log[d->log_head];
        f->t_us = t_us;
        f->code = code;
        f->sev = sev;
        f->src = src;
        f->file = file;
        f->func = func;
        f->line = line;
        f->detail = detail;
        d->log_head = (uint8_t)((d->log_head + 1u) % BP_FLT_LOG);
        d->log_count++;
        d->flt_last_us[s] = t_us;
    }
}

/**
 * @brief Detections of a fault code since start.
 *
 * @llr LLR-HAL-BUS-102 hal_sitl_fault_count shall return the detection count of the code.
 * @trace HLR-HAL-035
 */
uint16_t hal_sitl_fault_count(const hal_sitl_drv_t *d, uint16_t code)
{
    return d->flt_count[flt_slot(code)];
}

/**
 * @brief Name of a CBIT test.
 *
 * @llr LLR-HAL-BUS-103 hal_sitl_cbit_name shall return the name of the test, or "" for an
 *      identity not below BP_CB_N.
 * @trace HLR-HAL-036
 */
const char *hal_sitl_cbit_name(uint8_t id)
{
    return (id < BP_CB_N) ? k_cb[id].name : "";
}

/**
 * @brief Period of a CBIT test.
 *
 * @llr LLR-HAL-BUS-104 hal_sitl_cbit_period shall return the period of the test in us, or 0 for
 *      an identity not below BP_CB_N.
 * @trace HLR-HAL-036
 */
uint32_t hal_sitl_cbit_period(uint8_t id)
{
    return (id < BP_CB_N) ? k_cb[id].period_us : 0u;
}

/* ---- Hardware FIFOs ------------------------------------------------------------------------- */

/**
 * @brief Put a word into an ARINC 429 receive FIFO.
 *
 * @llr LLR-HAL-BUS-105 hal_sitl_a429_rx_push shall append the word and its time to the
 *      receiver's FIFO, or count an overrun and return false when the receiver does not exist or
 *      the FIFO holds 32 words.
 * @trace HLR-HAL-020
 */
bool hal_sitl_a429_rx_push(hal_sitl_hw_t *hw, uint8_t ch, uint32_t word, uint32_t t_us)
{
    bool ok = false;
    if (ch < BP_A429_RX_CH) {
        hal_sitl_a429_fifo_t *q = &hw->a429_rx[ch];
        if (q->n < BP_A429_FIFO) {
            uint8_t at = (uint8_t)((q->head + q->n) % BP_A429_FIFO);
            q->w[at].word = word;
            q->w[at].t_us = t_us;
            q->n++;
            ok = true;
        } else {
            q->overruns++;
        }
    }
    return ok;
}

/**
 * @brief Take a word from an ARINC 429 receive FIFO.
 *
 * @llr LLR-HAL-BUS-106 a429_rx_pop shall remove and give the oldest word of the receiver's FIFO,
 *      or return false when it is empty.
 * @trace HLR-HAL-020
 */
static bool a429_rx_pop(hal_sitl_hw_t *hw, uint8_t ch, hal_sitl_a429_word_t *out)
{
    hal_sitl_a429_fifo_t *q = &hw->a429_rx[ch];
    bool ok = q->n > 0u;
    if (ok) {
        *out = q->w[q->head];
        q->head = (uint8_t)((q->head + 1u) % BP_A429_FIFO);
        q->n--;
    }
    return ok;
}

/**
 * @brief Take a word from the ARINC 429 transmit FIFO (the transmitter).
 *
 * @llr LLR-HAL-BUS-107 hal_sitl_a429_tx_pop shall remove and give the oldest word of the transmit
 *      FIFO, or return false when it is empty.
 * @trace HLR-HAL-020
 */
bool hal_sitl_a429_tx_pop(hal_sitl_hw_t *hw, uint32_t *word)
{
    bool ok = hw->a429_tx_n > 0u;
    if (ok) {
        *word = hw->a429_tx[hw->a429_tx_head];
        hw->a429_tx_head = (uint8_t)((hw->a429_tx_head + 1u) % BP_A429_TX_FIFO);
        hw->a429_tx_n--;
    }
    return ok;
}

/**
 * @brief Put a frame into the CAN receive FIFO.
 *
 * @llr LLR-HAL-BUS-108 hal_sitl_can_rx_push shall append the frame and its time to the CAN receive
 *      FIFO, or count an overrun and return false when it holds 64 frames.
 * @trace HLR-HAL-022
 */
bool hal_sitl_can_rx_push(hal_sitl_hw_t *hw, const can_frame_t *f, uint32_t t_us)
{
    hal_sitl_can_hw_t *c = &hw->can;
    bool ok = c->rx_n < BP_CAN_RX_FIFO;
    if (ok) {
        uint8_t at = (uint8_t)((c->rx_head + c->rx_n) % BP_CAN_RX_FIFO);
        c->rx[at].f = *f;
        c->rx[at].t_us = t_us;
        c->rx_n++;
    } else {
        c->rx_overruns++;
    }
    return ok;
}

/**
 * @brief Put a byte into a UART FIFO.
 *
 * @llr LLR-HAL-BUS-109 hal_sitl_fifo_push shall append the byte, or count an overrun and return
 *      false when the FIFO holds 1024 bytes.
 * @trace HLR-HAL-025
 */
bool hal_sitl_fifo_push(hal_sitl_fifo_t *q, uint8_t b)
{
    bool ok = q->n < BP_CCDL_FIFO;
    if (ok) {
        q->b[(uint16_t)((q->head + q->n) % BP_CCDL_FIFO)] = b;
        q->n++;
    } else {
        q->overruns++;
    }
    return ok;
}

/**
 * @brief Take a byte from a UART FIFO.
 *
 * @llr LLR-HAL-BUS-110 hal_sitl_fifo_pop shall remove and give the oldest byte, or return false
 *      when the FIFO is empty.
 * @trace HLR-HAL-025
 */
bool hal_sitl_fifo_pop(hal_sitl_fifo_t *q, uint8_t *b)
{
    bool ok = q->n > 0u;
    if (ok) {
        *b = q->b[q->head];
        q->head = (uint16_t)((q->head + 1u) % BP_CCDL_FIFO);
        q->n--;
    }
    return ok;
}

/* ---- Helpers -------------------------------------------------------------------------------- */

/**
 * @brief Register block of a HAL context.
 *
 * @llr LLR-HAL-BUS-111 regs shall convert the HAL context to the lane's register block.
 * @trace HLR-HAL-001
 */
static hal_sitl_io_t *regs(void *ctx)
{
    return (hal_sitl_io_t *)ctx;
}

/**
 * @brief Time since a time stamp.
 *
 * @llr LLR-HAL-BUS-112 age shall return the timer register minus the time stamp, modulo 2^32.
 * @trace HLR-HAL-021, HLR-HAL-024
 */
static uint32_t age(const hal_sitl_io_t *r, uint32_t t_us)
{
    return (uint32_t)(r->hw.time_us - t_us);
}

/**
 * @brief Whether the start-up grace period of a timeout has passed.
 *
 * @llr LLR-HAL-BUS-113 started shall return true when more than the timeout has passed since
 *      the drivers were initialised.
 * @trace HLR-HAL-021, HLR-HAL-024
 */
static bool started(const hal_sitl_io_t *r, uint32_t tmo)
{
    return age(r, r->drv.init_us) > tmo;
}

/**
 * @brief I2C transaction with retries.
 *
 * @llr LLR-HAL-BUS-114 i2c_xfer shall perform the transaction up to 1 + BP_I2C_RETRIES times
 *      until it is acknowledged; each failed attempt shall count an I2C failure in the CBIT
 *      window and report BP_FLT_I2C_RETRY, and a transaction never acknowledged (or no I2C
 *      controller) shall report BP_FLT_I2C_NACK and return false.
 * @trace HLR-HAL-028, HLR-HAL-035
 */
static bool i2c_xfer(hal_sitl_io_t *r, hal_i2c_msg_t *m, uint8_t n)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    bool ok = false;
    uint8_t k;
    for (k = 0u; (k <= BP_I2C_RETRIES) && !ok && (hw->i2c != NULL); k++) {
        ok = hw->i2c(hw->dev, m, n);
        if (!ok) {
            d->win.i2c++;
            HAL_SITL_FAULT(d, hw, BP_FLT_I2C_RETRY, BP_SEV_WARNING, BP_SRC_I2C, m[0].addr);
        }
    }
    if (!ok) {
        HAL_SITL_FAULT(d, hw, BP_FLT_I2C_NACK, BP_SEV_FAULT, BP_SRC_I2C, m[0].addr);
    }
    return ok;
}

/**
 * @brief Read a 16-bit device register.
 *
 * @llr LLR-HAL-BUS-115 i2c_reg shall read the register of the device with the messages of
 *      LLR-HAL-I2C-001 through i2c_xfer and give its big-endian value.
 * @trace HLR-HAL-028
 */
static bool i2c_reg(hal_sitl_io_t *r, uint8_t addr, uint8_t reg, uint16_t *val)
{
    hal_i2c_msg_t m[BP_I2C_MSG_MAX];
    uint8_t ptr[1];
    uint8_t data[BP_REG_BYTES] = { 0u, 0u };
    bool ok;
    ptr[0] = reg;
    i2c_reg_read_msgs(m, addr, ptr, data);
    ok = i2c_xfer(r, m, BP_I2C_MSG_MAX);
    *val = (uint16_t)(((uint16_t)data[0] << BP_BITS_PER_BYTE) | (uint16_t)data[BP_BYTE1]);
    return ok;
}

/* ---- ARINC 429 ------------------------------------------------------------------------------ */

/**
 * @brief Whether the SSM of a word marks a failure or a test.
 *
 * @llr LLR-HAL-BUS-116 ssm_bad shall return true for SSM failure warning or functional test of
 *      BNR and fine words, failure warning or functional test of discrete words, and functional
 *      test of BCD words.
 * @trace HLR-HAL-021
 */
static bool ssm_bad(uint8_t fmt, uint8_t ssm)
{
    bool bad;
    if (fmt == BP_A429_FMT_DIS) {
        bad = (ssm == BP_A429_DIS_FW) || (ssm == BP_A429_DIS_FT);
    } else if (fmt == BP_A429_FMT_BCD) {
        bad = ssm == BP_A429_DIS_FT;
    } else {
        bad = (ssm == BP_A429_SSM_FW) || (ssm == BP_A429_SSM_FT);
    }
    return bad;
}

/**
 * @brief Whether the SSM of a word marks valid data.
 *
 * @llr LLR-HAL-BUS-117 ssm_ok shall return true for SSM normal operation of BNR and fine words,
 *      normal of discrete words, and plus or minus of BCD words.
 * @trace HLR-HAL-021
 */
static bool ssm_ok(uint8_t fmt, uint8_t ssm)
{
    bool ok;
    if (fmt == BP_A429_FMT_DIS) {
        ok = ssm == BP_A429_DIS_NO;
    } else if (fmt == BP_A429_FMT_BCD) {
        ok = (ssm == BP_A429_BCD_PLUS) || (ssm == BP_A429_BCD_MINUS);
    } else {
        ok = ssm == BP_A429_SSM_NO;
    }
    return ok;
}

/**
 * @brief Receive one ARINC 429 word.
 *
 * @llr LLR-HAL-BUS-118 a429_word_in shall count the word in the CBIT window and discard it,
 *      reporting its own fault code, when its parity is even (BP_FLT_A429_PARITY, also counted
 *      as a parity error), its label is not in the receiver's catalogue (BP_FLT_A429_LABEL), it
 *      carries an SDI other than this lane's installation (BP_FLT_A429_SDI) or a BCD digit above
 *      9 (BP_FLT_A429_BCD); a failure-warning or test SSM shall be counted and reported once
 *      (BP_FLT_A429_SSM) until a word with another SSM arrives; otherwise the word and its time
 *      shall become the label's latest word.
 * @trace HLR-HAL-020, HLR-HAL-021, HLR-HAL-035
 */
static void a429_word_in(hal_sitl_io_t *r, uint8_t ch, const hal_sitl_a429_word_t *in)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    uint8_t label = a429_label(in->word);
    uint32_t where = ((uint32_t)ch << BP_DETAIL_CH_SHIFT) | label;
    uint8_t idx = bus_a429_find(ch, label);
    d->win.a429_words[ch]++;
    if (!a429_parity_ok(in->word)) {
        d->win.a429_parity[ch]++;
        HAL_SITL_FAULT(d, hw, BP_FLT_A429_PARITY, BP_SEV_WARNING, BP_SRC_A429, where);
    } else if (idx >= (uint8_t)BA_N) {
        HAL_SITL_FAULT(d, hw, BP_FLT_A429_LABEL, BP_SEV_WARNING, BP_SRC_A429, where);
    } else if ((bus_a429_defs[idx].sdi != 0u) &&
               (a429_sdi(in->word) != (uint8_t)(r->lane_id + BP_A429_SDI_BASE))) {
        HAL_SITL_FAULT(d, hw, BP_FLT_A429_SDI, BP_SEV_WARNING, BP_SRC_A429, where);
    } else {
        const bus_a429_def_t *def = &bus_a429_defs[idx];
        hal_sitl_label_t *s = &d->a429[idx];
        uint8_t ssm = a429_ssm(in->word);
        uint8_t dig[BP_A429_BCD_DIGITS];
        bool keep = true;
        if (ssm_bad(def->fmt, ssm)) {
            d->win.a429_ssm[ch]++;
            if (!s->ssm_bad) {
                s->ssm_bad = true;
                HAL_SITL_FAULT(d, hw, BP_FLT_A429_SSM, BP_SEV_FAULT, BP_SRC_A429,
                               ((uint32_t)ssm << BP_DETAIL_SSM_SHIFT) | where);
            }
        } else {
            s->ssm_bad = false;
        }
        if ((def->fmt == BP_A429_FMT_BCD) && !a429_bcd_digits(in->word, def->sig, dig)) {
            keep = false;
            HAL_SITL_FAULT(d, hw, BP_FLT_A429_BCD, BP_SEV_WARNING, BP_SRC_A429, where);
        }
        if (keep) {
            s->word = in->word;
            s->t_us = in->t_us;
            s->seen = true;
            s->tmo = false;
            if (idx == (uint8_t)BA_MAINT) {
                d->wrap_word = in->word;
                d->wrap_us = in->t_us;
            }
        }
    }
}

/**
 * @brief Drain the ARINC 429 receivers.
 *
 * @llr LLR-HAL-BUS-119 a429_drain shall pass every word waiting in each receiver FIFO, oldest
 *      first, to a429_word_in, and report BP_FLT_A429_OVERRUN when the receiver's overrun count
 *      has grown.
 * @trace HLR-HAL-020, HLR-HAL-035
 */
static void a429_drain(hal_sitl_io_t *r)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    uint8_t ch;
    hal_sitl_a429_word_t in;
    for (ch = 0u; ch < BP_A429_RX_CH; ch++) {
        while (a429_rx_pop(hw, ch, &in)) {
            a429_word_in(r, ch, &in);
        }
        if (hw->a429_rx[ch].overruns != d->a429_ovr[ch]) {
            d->a429_ovr[ch] = hw->a429_rx[ch].overruns;
            HAL_SITL_FAULT(d, hw, BP_FLT_A429_OVERRUN, BP_SEV_WARNING, BP_SRC_A429, ch);
        }
    }
}

/**
 * @brief Whether a label's latest word is fresh.
 *
 * @llr LLR-HAL-BUS-120 label_fresh shall return true when a word of the label arrived within
 *      three transmit intervals; otherwise, after the start-up grace, it shall report
 *      BP_FLT_A429_TIMEOUT once until a new word arrives, and return false.
 * @trace HLR-HAL-021, HLR-HAL-035
 */
static bool label_fresh(hal_sitl_io_t *r, uint8_t idx)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_label_t *s = &d->a429[idx];
    uint32_t tmo = bus_a429_timeout_us(idx);
    bool fresh = s->seen && (age(r, s->t_us) <= tmo);
    if (!fresh && !s->tmo && started(r, tmo)) {
        s->tmo = true;
        HAL_SITL_FAULT(d, &r->hw, BP_FLT_A429_TIMEOUT, BP_SEV_FAULT, BP_SRC_A429,
                       ((uint32_t)bus_a429_defs[idx].ch << BP_DETAIL_CH_SHIFT) | bus_a429_defs[idx].label);
    }
    return fresh;
}

/**
 * @brief Whether a label's value can be used.
 *
 * @llr LLR-HAL-BUS-121 label_valid shall return true when the label is fresh (LLR-HAL-BUS-120)
 *      and the SSM of its latest word marks valid data (LLR-HAL-BUS-117).
 * @trace HLR-HAL-021
 */
static bool label_valid(hal_sitl_io_t *r, uint8_t idx)
{
    bool fresh = label_fresh(r, idx);
    return fresh && ssm_ok(bus_a429_defs[idx].fmt, a429_ssm(r->drv.a429[idx].word));
}

/**
 * @brief BNR value of a label's latest word.
 *
 * @llr LLR-HAL-BUS-122 label_value shall return the BNR value of the label's latest word.
 * @trace HLR-HAL-020
 */
static float label_value(const hal_sitl_io_t *r, uint8_t idx)
{
    return bus_a429_bnr(idx, r->drv.a429[idx].word);
}

/**
 * @brief 32-bit position code from a coarse and a fine word.
 *
 * @llr LLR-HAL-BUS-123 pos_code shall return the coarse word's 21-bit BNR code shifted left by 11
 *      with the fine word's 11-bit field (bits 18-28) in the low bits.
 * @trace HLR-HAL-033
 */
static int32_t pos_code(uint32_t coarse, uint32_t fine)
{
    uint32_t hi = (uint32_t)a429_bnr_code(coarse, BP_POS_SIG) << BP_POS_FINE_BITS;
    uint32_t lo = a429_field(fine, BP_POS_FINE_LSB, BP_POS_FINE_BITS);
    return (int32_t)(hi | lo);
}

/* ---- CAN ------------------------------------------------------------------------------------ */

/**
 * @brief Decode the signals of an accepted CAN message that are not yet in hal.h.
 *
 * @llr LLR-HAL-BUS-124 can_ext shall store the field values and flags of MCE status, engine data
 *      2 and 3, drive-train and fuel messages in the decoded-signal block.
 * @trace HLR-HAL-024, HLR-HAL-032, HLR-HAL-039
 */
static void can_ext(hal_sitl_drv_t *d, uint8_t def, uint8_t inst, const uint8_t *data)
{
    hal_sitl_ext_t *x = &d->ext;
    float v[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
    uint8_t flags = (uint8_t)(data[BP_E2E_CTR_BYTE] & BP_E2E_FLAGS_MASK);
    bus_can_unpack(def, data, v);
    switch (def) {
    case BC_ACT_STS1:
        x->act_force[inst] = v[2];
        break;
    case BC_ACT_STS2:
        x->act_current[inst] = v[0];
        x->act_temp[inst] = v[1];
        x->act_bit[inst] = (uint16_t)v[2];
        x->act_state[inst] = (uint8_t)(flags >> BP_MCE_STATE_SHIFT);
        break;
    case BC_ENG_DAT2:
        x->eng_oil_temp[inst] = v[1];
        x->eng_vib[inst] = v[2];
        x->eng_chip[inst] = (flags & BP_F_CHIP1) != 0u;
        break;
    case BC_ENG_DAT3:
        x->eng_n2[inst] = v[0];
        x->eng_ff[inst] = v[1];
        x->eng_fuel_p[inst] = v[2];
        break;
    case BC_DRV1:
        x->mgb_oil_p = v[0];
        x->mgb_oil_t = v[1];
        x->tgb_oil_t = v[2];
        x->chips = (uint8_t)(flags & (BP_F_CHIP1 | BP_F_CHIP2 | BP_F_CHIP3));
        break;
    case BC_DRV2:
        x->mgb_vib = v[0];
        x->tgb_vib = v[1];
        x->tgb_oil_p = v[2];
        break;
    case BC_FUEL:
        x->fuel_kg[0] = v[0];
        x->fuel_kg[1] = v[1];
        x->fuel_temp = v[2];
        x->fuel_low = (uint8_t)(flags & (BP_F_CHIP1 | BP_F_CHIP2));
        break;
    default:
        break;
    }
}

/**
 * @brief Receive one CAN frame.
 *
 * @llr LLR-HAL-BUS-125 can_frame_in shall add the frame's bit time to the CBIT window and
 *      discard the frame, reporting its own fault code, when it is not an extended frame of the
 *      receive catalogue (BP_FLT_CAN_ID), carries the RCI of another lane (BP_FLT_CAN_RCI) or the
 *      wrong length (BP_FLT_CAN_DLC); it shall check the payload with e2e_check (data ID of
 *      LLR-HAL-BUS-006, at most one message lost) and report BP_FLT_CAN_E2E_CRC, _REP or _SEQ
 *      (each also counted in the CBIT window) for a wrong CRC, a repeated counter or a counter
 *      jump, and BP_FLT_CAN_E2E_LOST when one message was lost; an accepted payload and its time
 *      shall become the message's latest payload.
 * @trace HLR-HAL-022, HLR-HAL-023, HLR-HAL-024, HLR-HAL-035
 */
static void can_frame_in(hal_sitl_io_t *r, const hal_sitl_can_rx_t *in)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    const can_frame_t *f = &in->f;
    uint8_t def = 0u;
    uint8_t inst = 0u;
    d->win.can_bits += can_frame_bits(f);
    if ((f->ext == 0u) || !bus_can_lookup(f->id, &def, &inst) || (bus_can_defs[def].rx == 0u)) {
        HAL_SITL_FAULT(d, hw, BP_FLT_CAN_ID, BP_SEV_WARNING, BP_SRC_CAN, (f->id >> BP_A825_DOC_SHIFT) & UINT16_MAX);
    } else {
        uint8_t idx = (uint8_t)(bus_can_defs[def].first + inst);
        hal_sitl_canmsg_t *m = &d->can[idx];
        if ((uint8_t)(f->id & BP_A825_RCI_MASK) != r->lane_id) {
            HAL_SITL_FAULT(d, hw, BP_FLT_CAN_RCI, BP_SEV_WARNING, BP_SRC_CAN, idx);
        } else if (f->dlc != bus_can_defs[def].dlc) {
            HAL_SITL_FAULT(d, hw, BP_FLT_CAN_DLC, BP_SEV_WARNING, BP_SRC_CAN,
                           ((uint32_t)idx << BP_DETAIL_CH_SHIFT) | f->dlc);
        } else {
            e2e_status_t st = e2e_check(&m->e2e, bus_can_data_id(def, inst, r->lane_id), f->data, f->dlc,
                                        BP_E2E_MAX_DELTA);
            if (st == E2E_WRONG_CRC) {
                d->win.can_e2e++;
                HAL_SITL_FAULT(d, hw, BP_FLT_CAN_E2E_CRC, BP_SEV_WARNING, BP_SRC_CAN, idx);
            } else if (st == E2E_REPEATED) {
                d->win.can_e2e++;
                HAL_SITL_FAULT(d, hw, BP_FLT_CAN_E2E_REP, BP_SEV_WARNING, BP_SRC_CAN, idx);
            } else if (st == E2E_WRONG_SEQ) {
                d->win.can_e2e++;
                HAL_SITL_FAULT(d, hw, BP_FLT_CAN_E2E_SEQ, BP_SEV_WARNING, BP_SRC_CAN, idx);
            } else if (st == E2E_OK_SOME_LOST) {
                HAL_SITL_FAULT(d, hw, BP_FLT_CAN_E2E_LOST, BP_SEV_INFO, BP_SRC_CAN, idx);
            } else {
                /* E2E_OK or E2E_INITIAL */
            }
            if (e2e_accept(st)) {
                (void)memcpy(m->data, f->data, BP_CAN_DATA_MAX);
                m->t_us = in->t_us;
                m->seen = true;
                m->tmo = false;
                can_ext(d, def, inst, f->data);
            }
        }
    }
}

/**
 * @brief Drain the CAN receive FIFO and watch the controller state.
 *
 * @llr LLR-HAL-BUS-126 can_drain shall pass every frame waiting in the CAN receive FIFO, oldest
 *      first, to can_frame_in; it shall report BP_FLT_CAN_OVERRUN when the overrun count has
 *      grown, BP_FLT_CAN_BUSERR when the bus error count has grown, BP_FLT_CAN_BUSOFF once when the controller enters bus-off and BP_FLT_CAN_PASSIVE
 *      once when an error counter reaches 128 without bus-off (each re-armed when the condition
 *      ends).
 * @trace HLR-HAL-022, HLR-HAL-035
 */
static void can_drain(hal_sitl_io_t *r)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    hal_sitl_can_hw_t *c = &hw->can;
    bool passive;
    while (c->rx_n > 0u) {
        hal_sitl_can_rx_t in = c->rx[c->rx_head];
        c->rx_head = (uint8_t)((c->rx_head + 1u) % BP_CAN_RX_FIFO);
        c->rx_n--;
        can_frame_in(r, &in);
    }
    if (c->rx_overruns != d->can_ovr) {
        HAL_SITL_FAULT(d, hw, BP_FLT_CAN_OVERRUN, BP_SEV_WARNING, BP_SRC_CAN, c->rx_overruns - d->can_ovr);
        d->can_ovr = c->rx_overruns;
    }
    if (c->bus_errors != d->can_berr) {
        HAL_SITL_FAULT(d, hw, BP_FLT_CAN_BUSERR, BP_SEV_WARNING, BP_SRC_CAN, c->bus_errors - d->can_berr);
        d->can_berr = c->bus_errors;
    }
    if (c->bus_off && !d->can_busoff) {
        HAL_SITL_FAULT(d, hw, BP_FLT_CAN_BUSOFF, BP_SEV_FAULT, BP_SRC_CAN, c->tec);
    }
    d->can_busoff = c->bus_off;
    passive = !c->bus_off && ((c->tec >= BP_CAN_ERR_PASSIVE) || (c->rec >= BP_CAN_ERR_PASSIVE));
    if (passive && !d->can_passive) {
        HAL_SITL_FAULT(d, hw, BP_FLT_CAN_PASSIVE, BP_SEV_WARNING, BP_SRC_CAN,
                       ((uint32_t)c->tec << BP_BITS_PER_BYTE) | c->rec);
    }
    d->can_passive = passive;
}

/**
 * @brief Whether a received CAN message is fresh.
 *
 * @llr LLR-HAL-BUS-127 can_fresh shall return true when a payload of the message was accepted
 *      within three transmit intervals; otherwise, after the start-up grace, it shall report
 *      BP_FLT_CAN_TIMEOUT once until a payload is accepted, and return false.
 * @trace HLR-HAL-024, HLR-HAL-035
 */
static bool can_fresh(hal_sitl_io_t *r, uint8_t def, uint8_t inst)
{
    hal_sitl_drv_t *d = &r->drv;
    uint8_t idx = (uint8_t)(bus_can_defs[def].first + inst);
    hal_sitl_canmsg_t *m = &d->can[idx];
    uint32_t tmo = bus_can_timeout_us(def);
    bool fresh = m->seen && (age(r, m->t_us) <= tmo);
    if (!fresh && !m->tmo && started(r, tmo)) {
        m->tmo = true;
        HAL_SITL_FAULT(d, &r->hw, BP_FLT_CAN_TIMEOUT, BP_SEV_FAULT, BP_SRC_CAN, idx);
    }
    return fresh;
}

/**
 * @brief Whether a fresh received CAN message reports valid data.
 *
 * @llr LLR-HAL-BUS-128 can_valid shall return true when the message is fresh (LLR-HAL-BUS-127)
 *      and its flags include the validity flag given; a fresh message without the flag shall
 *      report BP_FLT_CAN_STATUS once until the flag returns.
 * @trace HLR-HAL-024, HLR-HAL-035
 */
static bool can_valid(hal_sitl_io_t *r, uint8_t def, uint8_t inst, uint8_t flag)
{
    hal_sitl_drv_t *d = &r->drv;
    uint8_t idx = (uint8_t)(bus_can_defs[def].first + inst);
    hal_sitl_canmsg_t *m = &d->can[idx];
    bool ok = can_fresh(r, def, inst);
    if (ok) {
        if ((m->data[BP_E2E_CTR_BYTE] & flag) == 0u) {
            ok = false;
            if (!m->invalid) {
                m->invalid = true;
                HAL_SITL_FAULT(d, &r->hw, BP_FLT_CAN_STATUS, BP_SEV_FAULT, BP_SRC_CAN, idx);
            }
        } else {
            m->invalid = false;
        }
    }
    return ok;
}

/**
 * @brief Queue a command frame.
 *
 * @llr LLR-HAL-BUS-129 can_send shall build the payload of the message instance (LLR-HAL-BUS-010)
 *      with the values and flags given, protect it with e2e_protect and add the frame with the
 *      identifier of LLR-HAL-BUS-005 to the transmit queue; while the controller is bus-off the
 *      frame shall not be queued, and with a full queue it shall report BP_FLT_CAN_TXFULL.
 * @trace HLR-HAL-022, HLR-HAL-023, HLR-HAL-030, HLR-HAL-035
 */
static void can_send(hal_sitl_io_t *r, uint8_t def, uint8_t inst, const float *v, uint8_t flags)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    uint8_t idx = (uint8_t)(bus_can_defs[def].first + inst);
    can_frame_t f;
    f.id = bus_can_id(def, inst, r->lane_id);
    f.ext = 1u;
    f.dlc = bus_can_defs[def].dlc;
    bus_can_pack(def, v, flags, f.data);
    e2e_protect(&d->can_tx[idx], bus_can_data_id(def, inst, r->lane_id), f.data, f.dlc);
    if (!hw->can.bus_off) {
        if (hw->can.tx_n < BP_CAN_TX_QUEUE) {
            hw->can.tx[hw->can.tx_n] = f;
            hw->can.tx_n++;
            d->can_last = f;
            d->can_queued++;
        } else {
            HAL_SITL_FAULT(d, hw, BP_FLT_CAN_TXFULL, BP_SEV_WARNING, BP_SRC_CAN, idx);
        }
    }
}

/* ---- CCDL ----------------------------------------------------------------------------------- */

/**
 * @brief Handle the end of a CCDL frame from a lane.
 *
 * @llr LLR-HAL-BUS-130 ccdl_event shall, for a good frame, report BP_FLT_CCDL_ADDR when its
 *      address is not 0xA0 + the sending lane and BP_FLT_CCDL_FORMAT when its control byte is not
 *      0x03, its channel not below HAL_CCDL_CHANNELS or its message longer than HAL_CCDL_MAX, and
 *      otherwise copy the message into the mailbox of the lane and channel and count it; a wrong
 *      FCS, an abort or an over-long frame and a short frame shall each be counted in the CBIT
 *      window and report BP_FLT_CCDL_FCS, BP_FLT_CCDL_ABORT or BP_FLT_CCDL_SHORT.
 * @trace HLR-HAL-025, HLR-HAL-035
 */
static void ccdl_event(hal_sitl_io_t *r, uint8_t from, hdlc_event_t ev)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    const hdlc_rx_t *s = &d->ccdl[from];
    if (ev == HDLC_FRAME) {
        uint8_t addr = s->buf[BP_HDLC_IDX_ADDR];
        uint8_t ch = s->buf[BP_HDLC_IDX_CH];
        uint16_t n = (uint16_t)(s->len - BP_HDLC_HDR);
        if (addr != (uint8_t)(BP_HDLC_ADDR_BASE + from)) {
            HAL_SITL_FAULT(d, hw, BP_FLT_CCDL_ADDR, BP_SEV_WARNING, BP_SRC_CCDL,
                           ((uint32_t)from << BP_DETAIL_CH_SHIFT) | addr);
        } else if ((s->buf[BP_HDLC_IDX_CTRL] != BP_HDLC_CTRL_UI) || (ch >= HAL_CCDL_CHANNELS) || (n > HAL_CCDL_MAX)) {
            HAL_SITL_FAULT(d, hw, BP_FLT_CCDL_FORMAT, BP_SEV_WARNING, BP_SRC_CCDL, from);
        } else {
            hal_sitl_mailbox_t *m = &r->ccdl_rx[from][ch];
            (void)memcpy(m->data, &s->buf[BP_HDLC_HDR], n);
            m->len = n;
            m->count++;
        }
    } else if (ev == HDLC_FCS_ERR) {
        d->win.ccdl[from]++;
        HAL_SITL_FAULT(d, hw, BP_FLT_CCDL_FCS, BP_SEV_WARNING, BP_SRC_CCDL, from);
    } else if ((ev == HDLC_ABORT) || (ev == HDLC_TOO_LONG)) {
        d->win.ccdl[from]++;
        HAL_SITL_FAULT(d, hw, BP_FLT_CCDL_ABORT, BP_SEV_WARNING, BP_SRC_CCDL, from);
    } else if (ev == HDLC_SHORT) {
        d->win.ccdl[from]++;
        HAL_SITL_FAULT(d, hw, BP_FLT_CCDL_SHORT, BP_SEV_WARNING, BP_SRC_CCDL, from);
    } else {
        /* no frame ended */
    }
}

/**
 * @brief Drain the CCDL receive FIFOs.
 *
 * @llr LLR-HAL-BUS-131 ccdl_drain shall pass every byte waiting from each other lane through that
 *      lane's deframer (LLR-HAL-HDLC-005) and handle each frame end with ccdl_event, and report
 *      BP_FLT_CCDL_RXOVR when a FIFO's overrun count has grown.
 * @trace HLR-HAL-025, HLR-HAL-035
 */
static void ccdl_drain(hal_sitl_io_t *r)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    uint8_t j;
    uint8_t b = 0u;
    for (j = 0u; j < HAL_LANES; j++) {
        if (j != r->lane_id) {
            while (hal_sitl_fifo_pop(&hw->ccdl_rx[j], &b)) {
                ccdl_event(r, j, hdlc_rx_byte(&d->ccdl[j], b));
            }
            if (hw->ccdl_rx[j].overruns != d->ccdl_ovr[j]) {
                d->ccdl_ovr[j] = hw->ccdl_rx[j].overruns;
                HAL_SITL_FAULT(d, hw, BP_FLT_CCDL_RXOVR, BP_SEV_WARNING, BP_SRC_CCDL, j);
            }
        }
    }
}

/* ---- SPI ------------------------------------------------------------------------------------ */

/**
 * @brief One analogue-input frame per tick.
 *
 * @llr LLR-HAL-BUS-132 ain_sample shall, once per timer value, read a 30-byte frame from the ADC
 *      (chip select 1, NULL command) and, when the transfer succeeds, the CRC matches and STATUS
 *      shows all eight channels ready and no command error, store the channel voltages; a failed
 *      transfer, a wrong CRC and a bad STATUS shall each be counted in the CBIT window and report
 *      BP_FLT_AIN_XFER, BP_FLT_AIN_CRC or BP_FLT_AIN_STATUS. It shall return whether the frame of
 *      this timer value was good.
 * @trace HLR-HAL-027, HLR-HAL-035
 */
static bool ain_sample(hal_sitl_io_t *r)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    if (!d->ain_done || (d->ain_us != hw->time_us)) {
        uint8_t tx[BP_ADS_LEN];
        uint8_t rx[BP_ADS_LEN];
        ads_frame_t f;
        uint8_t i;
        d->ain_done = true;
        d->ain_us = hw->time_us;
        d->ain_ok = false;
        (void)memset(tx, 0, sizeof(tx));
        (void)memset(rx, 0, sizeof(rx));
        if ((hw->spi == NULL) || !hw->spi(hw->dev, BP_SPI_CS_AIN, tx, rx, BP_ADS_LEN)) {
            d->win.ain++;
            HAL_SITL_FAULT(d, hw, BP_FLT_AIN_XFER, BP_SEV_FAULT, BP_SRC_SPI, 0u);
        } else if (!ads_frame_decode(rx, &f)) {
            d->win.ain++;
            HAL_SITL_FAULT(d, hw, BP_FLT_AIN_CRC, BP_SEV_WARNING, BP_SRC_SPI, spi_get_u16(&rx[BP_ADS_CRC_AT]));
        } else if (((f.status & BP_ADS_DRDY) != BP_ADS_DRDY) || ((f.status & BP_ADS_CRC_ERR) != 0u)) {
            d->win.ain++;
            HAL_SITL_FAULT(d, hw, BP_FLT_AIN_STATUS, BP_SEV_WARNING, BP_SRC_SPI, f.status);
        } else {
            for (i = 0u; i < BP_ADS_CH; i++) {
                d->ain_v[i] = ads_volts(f.ch[i]);
            }
            d->ain_ok = true;
        }
    }
    return d->ain_ok;
}

/**
 * @brief Read the magnetometer.
 *
 * @llr LLR-HAL-BUS-133 mag_poll shall, every 10 ms, read a 15-byte frame from the magnetometer
 *      (chip select 2, command 0xA4) and store the field (nT) and temperature when the CRC matches
 *      and STATUS shows no overflow or self-test failure; a failed transfer or wrong CRC shall be
 *      counted in the CBIT window and report BP_FLT_MAG_XFER or BP_FLT_MAG_CRC, and a bad STATUS
 *      shall report BP_FLT_MAG_STATUS once until it clears.
 * @trace HLR-HAL-026, HLR-HAL-035, HLR-HAL-039
 */
static void mag_poll(hal_sitl_io_t *r)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    if (age(r, d->mag_us) >= BP_MAG_PERIOD_US) {
        uint8_t tx[BP_MAG_LEN];
        uint8_t rx[BP_MAG_LEN];
        mag_frame_t m;
        d->mag_us = hw->time_us;
        (void)memset(tx, 0, sizeof(tx));
        (void)memset(rx, 0, sizeof(rx));
        tx[0] = BP_MAG_CMD_READ;
        d->ext.mag_ok = false;
        if ((hw->spi == NULL) || !hw->spi(hw->dev, BP_SPI_CS_MAG, tx, rx, BP_MAG_LEN)) {
            d->win.mag++;
            HAL_SITL_FAULT(d, hw, BP_FLT_MAG_XFER, BP_SEV_FAULT, BP_SRC_SPI, 0u);
        } else if (!mag_frame_decode(rx, &m)) {
            d->win.mag++;
            HAL_SITL_FAULT(d, hw, BP_FLT_MAG_CRC, BP_SEV_WARNING, BP_SRC_SPI, spi_get_u16(&rx[BP_MAG_CRC]));
        } else if ((m.status & (BP_MAG_ST_OVF | BP_MAG_ST_FAIL)) != 0u) {
            if (!d->mag_bad) {
                d->mag_bad = true;
                HAL_SITL_FAULT(d, hw, BP_FLT_MAG_STATUS, BP_SEV_FAULT, BP_SRC_SPI, m.status);
            }
        } else {
            uint8_t i;
            d->mag_bad = false;
            for (i = 0u; i < BP_ADIS_AXES; i++) {
                d->ext.mag_nt[i] = (float)m.xyz[i] * BP_MAG_LSB_NT;
            }
            d->ext.mag_temp_c = (float)m.temp * BP_MAG_TEMP_LSB_C;
            d->ext.mag_ok = true;
        }
    }
}

/* ---- Continuous built-in test --------------------------------------------------------------- */

/**
 * @brief Record a CBIT run and decide whether to declare a failure.
 *
 * @llr LLR-HAL-BUS-134 cb_run shall count the run; a result above pass shall count a fail, keep
 *      the detail and count a consecutive failing run, and when the consecutive failing runs
 *      reach the test's persistence and the result is above the declared level, declare the
 *      result and return true (the caller then reports the test's fault); a pass shall count a
 *      consecutive passing run and clear the declared level when they reach the persistence.
 * @trace HLR-HAL-036, HLR-HAL-037
 */
static bool cb_run(hal_sitl_io_t *r, uint8_t id, uint8_t level, uint32_t detail)
{
    hal_sitl_cbit_t *c = &r->drv.cbit[id];
    bool declare = false;
    c->runs++;
    c->last_us = r->hw.time_us;
    if (level > BP_CB_LEVEL_PASS) {
        c->fails++;
        c->detail = detail;
        c->passes = 0u;
        if (c->persist < BP_COUNT_MAX) {
            c->persist++;
        }
        if ((c->persist >= k_cb[id].persist) && (level > c->level)) {
            c->level = level;
            declare = true;
        }
    } else {
        c->persist = 0u;
        if (c->passes < BP_COUNT_MAX) {
            c->passes++;
        }
        if (c->passes >= k_cb[id].persist) {
            c->level = BP_CB_LEVEL_PASS;
        }
    }
    return declare;
}

/**
 * @brief Whether a CBIT test is due.
 *
 * @llr LLR-HAL-BUS-135 cb_due shall return true when at least the test's period has passed since
 *      its last run.
 * @trace HLR-HAL-036
 */
static bool cb_due(const hal_sitl_io_t *r, uint8_t id)
{
    return age(r, r->drv.cbit[id].last_us) >= k_cb[id].period_us;
}

/**
 * @brief CBIT of the ARINC 429 receivers and transmitter.
 *
 * @llr LLR-HAL-BUS-136 cbit_a429 shall, when due: fail the parity test (BP_FLT_CB_A429_PARITY)
 *      when a receiver had at least 3 parity errors and more than 1 % of its words in the window;
 *      fail the SSM test (BP_FLT_CB_A429_SSM) when a receiver had more than 10 failure-warning or
 *      test words; fail the refresh test (BP_FLT_CB_A429_REFRESH) when a received catalogue label
 *      is not fresh after the start-up grace; fail the wrap-around test (BP_FLT_CB_A429_WRAP)
 *      when the last maintenance word sent has not been received back unchanged; window counts
 *      shall restart after each run.
 * @trace HLR-HAL-036, HLR-HAL-037
 */
static void cbit_a429(hal_sitl_io_t *r)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    uint8_t ch;
    uint8_t i;
    if (cb_due(r, BP_CB_A429_PARITY)) {
        uint32_t worst = 0u;
        uint8_t lvl = BP_CB_LEVEL_PASS;
        for (ch = 0u; ch < BP_A429_RX_CH; ch++) {
            uint32_t e = d->win.a429_parity[ch];
            if ((e >= BP_CB_PARITY_MIN) && (((uint64_t)e * BP_PPM) > ((uint64_t)d->win.a429_words[ch] * BP_CB_PARITY_PPM))) {
                lvl = BP_CB_LEVEL_FAIL;
                worst = ((uint32_t)ch << BP_CB_DETAIL_SHIFT) | e;
            }
            d->win.a429_parity[ch] = 0u;
            d->win.a429_words[ch] = 0u;
        }
        if (cb_run(r, BP_CB_A429_PARITY, lvl, worst)) {
            HAL_SITL_FAULT(d, hw, BP_FLT_CB_A429_PARITY, BP_SEV_FAULT, BP_SRC_CBIT, worst);
        }
    }
    if (cb_due(r, BP_CB_A429_SSM)) {
        uint32_t worst = 0u;
        uint8_t lvl = BP_CB_LEVEL_PASS;
        for (ch = 0u; ch < BP_A429_RX_CH; ch++) {
            if (d->win.a429_ssm[ch] > BP_CB_SSM_MAX) {
                lvl = BP_CB_LEVEL_FAIL;
                worst = ((uint32_t)ch << BP_CB_DETAIL_SHIFT) | d->win.a429_ssm[ch];
            }
            d->win.a429_ssm[ch] = 0u;
        }
        if (cb_run(r, BP_CB_A429_SSM, lvl, worst)) {
            HAL_SITL_FAULT(d, hw, BP_FLT_CB_A429_SSM, BP_SEV_FAULT, BP_SRC_CBIT, worst);
        }
    }
    if (cb_due(r, BP_CB_A429_REFRESH)) {
        uint32_t where = 0u;
        uint8_t lvl = BP_CB_LEVEL_PASS;
        for (i = 0u; i < (uint8_t)BA_MAINT; i++) {
            const hal_sitl_label_t *s = &d->a429[i];
            uint32_t tmo = bus_a429_timeout_us(i);
            if (started(r, tmo) && (!s->seen || (age(r, s->t_us) > tmo))) {
                lvl = BP_CB_LEVEL_FAIL;
                where = ((uint32_t)bus_a429_defs[i].ch << BP_DETAIL_CH_SHIFT) | bus_a429_defs[i].label;
            }
        }
        if (cb_run(r, BP_CB_A429_REFRESH, lvl, where)) {
            HAL_SITL_FAULT(d, hw, BP_FLT_CB_A429_REFRESH, BP_SEV_FAULT, BP_SRC_CBIT, where);
        }
    }
    if (cb_due(r, BP_CB_A429_WRAP)) {
        bool bad = (d->maint_word != 0u) && (d->wrap_word != d->maint_word);
        if (cb_run(r, BP_CB_A429_WRAP, bad ? BP_CB_LEVEL_FAIL : BP_CB_LEVEL_PASS, d->wrap_word)) {
            HAL_SITL_FAULT(d, hw, BP_FLT_CB_A429_WRAP, BP_SEV_FAULT, BP_SRC_CBIT, d->wrap_word);
        }
    }
}

/**
 * @brief CBIT of the CAN controller and bus.
 *
 * @llr LLR-HAL-BUS-137 cbit_can shall, when due: fail the error-state test with
 *      BP_FLT_CB_CAN_BUSOFF at bus-off and warn with BP_FLT_CB_CAN_PASSIVE when an error counter
 *      is at least 128; fail the E2E test (BP_FLT_CB_CAN_E2E) after more than 5 E2E errors in the
 *      window; fail the refresh test (BP_FLT_CB_CAN_REFRESH) when a received message is not fresh
 *      after the start-up grace; fail the load test (BP_FLT_CB_CAN_LOAD) when the bit times
 *      received and sent in the window exceed 70 % of the window; fail the self-reception test
 *      (BP_FLT_CB_CAN_WRAP) when frames were queued since the last run but none was sent, or the
 *      echo of the last frame sent is not a correctly protected command of this lane.
 * @trace HLR-HAL-036, HLR-HAL-037
 */
static void cbit_can(hal_sitl_io_t *r)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    const hal_sitl_can_hw_t *c = &hw->can;
    uint8_t i;
    if (cb_due(r, BP_CB_CAN_STATE)) {
        uint8_t lvl = BP_CB_LEVEL_PASS;
        uint32_t det = ((uint32_t)c->tec << BP_BITS_PER_BYTE) | c->rec;
        if (c->bus_off) {
            lvl = BP_CB_LEVEL_FAIL;
        } else if ((c->tec >= BP_CAN_ERR_PASSIVE) || (c->rec >= BP_CAN_ERR_PASSIVE)) {
            lvl = BP_CB_LEVEL_WARN;
        } else {
            /* error active */
        }
        if (cb_run(r, BP_CB_CAN_STATE, lvl, det)) {
            if (lvl == BP_CB_LEVEL_FAIL) {
                HAL_SITL_FAULT(d, hw, BP_FLT_CB_CAN_BUSOFF, BP_SEV_FAULT, BP_SRC_CBIT, c->tec);
            } else {
                HAL_SITL_FAULT(d, hw, BP_FLT_CB_CAN_PASSIVE, BP_SEV_WARNING, BP_SRC_CBIT, det);
            }
        }
    }
    if (cb_due(r, BP_CB_CAN_E2E)) {
        uint32_t e = d->win.can_e2e;
        d->win.can_e2e = 0u;
        if (cb_run(r, BP_CB_CAN_E2E, (e > BP_CB_E2E_MAX) ? BP_CB_LEVEL_FAIL : BP_CB_LEVEL_PASS, e)) {
            HAL_SITL_FAULT(d, hw, BP_FLT_CB_CAN_E2E, BP_SEV_FAULT, BP_SRC_CBIT, e);
        }
    }
    if (cb_due(r, BP_CB_CAN_REFRESH)) {
        uint8_t def;
        uint32_t where = 0u;
        uint8_t lvl = BP_CB_LEVEL_PASS;
        for (def = 0u; def < (uint8_t)BC_N; def++) {
            uint32_t tmo = bus_can_timeout_us(def);
            for (i = 0u; (bus_can_defs[def].rx != 0u) && (i < bus_can_defs[def].count); i++) {
                uint8_t idx = (uint8_t)(bus_can_defs[def].first + i);
                const hal_sitl_canmsg_t *m = &d->can[idx];
                if (started(r, tmo) && (!m->seen || (age(r, m->t_us) > tmo))) {
                    lvl = BP_CB_LEVEL_FAIL;
                    where = idx;
                }
            }
        }
        if (cb_run(r, BP_CB_CAN_REFRESH, lvl, where)) {
            HAL_SITL_FAULT(d, hw, BP_FLT_CB_CAN_REFRESH, BP_SEV_FAULT, BP_SRC_CBIT, where);
        }
    }
    if (cb_due(r, BP_CB_CAN_LOAD)) {
        uint32_t window = age(r, d->cbit[BP_CB_CAN_LOAD].last_us);
        uint64_t bits = (uint64_t)d->win.can_bits + (uint64_t)(uint32_t)(c->tx_bits - d->can_tx_bits_seen);
        uint32_t pct = (uint32_t)((bits * BP_PCT_U * BP_US_PER_SEC) / ((uint64_t)BP_CAN_BPS * (uint64_t)window));
        d->win.can_bits = 0u;
        d->can_tx_bits_seen = c->tx_bits;
        if (cb_run(r, BP_CB_CAN_LOAD, (pct > BP_CB_LOAD_PCT) ? BP_CB_LEVEL_FAIL : BP_CB_LEVEL_PASS, pct)) {
            HAL_SITL_FAULT(d, hw, BP_FLT_CB_CAN_LOAD, BP_SEV_WARNING, BP_SRC_CBIT, pct);
        }
    }
    if (cb_due(r, BP_CB_CAN_WRAP)) {
        bool bad = false;
        if (d->can_queued != d->can_queued_seen) {
            uint8_t def = 0u;
            uint8_t inst = 0u;
            const can_frame_t *e = &c->echo;
            if (c->echo_count == d->can_echo_seen) {
                bad = true;
            } else if (!bus_can_lookup(e->id, &def, &inst) || (bus_can_defs[def].rx != 0u) ||
                       ((uint8_t)(e->id & BP_A825_RCI_MASK) != r->lane_id) ||
                       (e->data[BP_E2E_CRC_BYTE] != e2e_crc(bus_can_data_id(def, inst, r->lane_id), e->data, e->dlc))) {
                bad = true;
            } else {
                /* the frame came back intact */
            }
        }
        d->can_queued_seen = d->can_queued;
        d->can_echo_seen = c->echo_count;
        if (cb_run(r, BP_CB_CAN_WRAP, bad ? BP_CB_LEVEL_FAIL : BP_CB_LEVEL_PASS, c->echo_count)) {
            HAL_SITL_FAULT(d, hw, BP_FLT_CB_CAN_WRAP, BP_SEV_FAULT, BP_SRC_CBIT, c->echo_count);
        }
    }
}

/**
 * @brief CBIT of the CCDL, SPI and I2C error rates.
 *
 * @llr LLR-HAL-BUS-138 cbit_links shall, when due, fail the CCDL test (BP_FLT_CB_CCDL) after more
 *      than 5 frame errors from one lane in the window, the IMU, ADC and magnetometer tests
 *      (BP_FLT_CB_IMU, BP_FLT_CB_AIN, BP_FLT_CB_MAG) after more than 3 failures each and the I2C
 *      test (BP_FLT_CB_I2C) after more than 3 failed attempts; window counts shall restart after
 *      each run.
 * @trace HLR-HAL-036, HLR-HAL-037
 */
static void cbit_links(hal_sitl_io_t *r)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    uint32_t n;
    uint8_t j;
    if (cb_due(r, BP_CB_CCDL)) {
        uint32_t worst = 0u;
        uint8_t lvl = BP_CB_LEVEL_PASS;
        for (j = 0u; j < HAL_LANES; j++) {
            if (d->win.ccdl[j] > BP_CB_CCDL_MAX) {
                lvl = BP_CB_LEVEL_FAIL;
                worst = ((uint32_t)j << BP_CB_DETAIL_SHIFT) | d->win.ccdl[j];
            }
            d->win.ccdl[j] = 0u;
        }
        if (cb_run(r, BP_CB_CCDL, lvl, worst)) {
            HAL_SITL_FAULT(d, hw, BP_FLT_CB_CCDL, BP_SEV_FAULT, BP_SRC_CBIT, worst);
        }
    }
    if (cb_due(r, BP_CB_SPI_IMU)) {
        n = d->win.imu;
        d->win.imu = 0u;
        if (cb_run(r, BP_CB_SPI_IMU, (n > BP_CB_SPI_MAX) ? BP_CB_LEVEL_FAIL : BP_CB_LEVEL_PASS, n)) {
            HAL_SITL_FAULT(d, hw, BP_FLT_CB_IMU, BP_SEV_FAULT, BP_SRC_CBIT, n);
        }
    }
    if (cb_due(r, BP_CB_SPI_AIN)) {
        n = d->win.ain;
        d->win.ain = 0u;
        if (cb_run(r, BP_CB_SPI_AIN, (n > BP_CB_SPI_MAX) ? BP_CB_LEVEL_FAIL : BP_CB_LEVEL_PASS, n)) {
            HAL_SITL_FAULT(d, hw, BP_FLT_CB_AIN, BP_SEV_FAULT, BP_SRC_CBIT, n);
        }
    }
    if (cb_due(r, BP_CB_SPI_MAG)) {
        n = d->win.mag;
        d->win.mag = 0u;
        if (cb_run(r, BP_CB_SPI_MAG, (n > BP_CB_SPI_MAX) ? BP_CB_LEVEL_FAIL : BP_CB_LEVEL_PASS, n)) {
            HAL_SITL_FAULT(d, hw, BP_FLT_CB_MAG, BP_SEV_FAULT, BP_SRC_CBIT, n);
        }
    }
    if (cb_due(r, BP_CB_I2C)) {
        n = d->win.i2c;
        d->win.i2c = 0u;
        if (cb_run(r, BP_CB_I2C, (n > BP_CB_I2C_MAX) ? BP_CB_LEVEL_FAIL : BP_CB_LEVEL_PASS, n)) {
            HAL_SITL_FAULT(d, hw, BP_FLT_CB_I2C, BP_SEV_FAULT, BP_SRC_CBIT, n);
        }
    }
}

/**
 * @brief Read and check one NVM page.
 *
 * @llr LLR-HAL-BUS-139 nvm_page_check shall read the page through the FRAM in 64-byte
 *      transactions and compute its CRC-32; it shall return false when a read fails or the page's
 *      CRC is known and differs, and otherwise learn the CRC and return true.
 * @trace HLR-HAL-029, HLR-HAL-038
 */
static bool nvm_page_check(hal_sitl_io_t *r, uint8_t page)
{
    hal_sitl_drv_t *d = &r->drv;
    uint8_t buf[BP_FRAM_CHUNK];
    uint8_t hdr[BP_FRAM_ADDR_BYTES];
    hal_i2c_msg_t m[BP_I2C_MSG_MAX];
    uint32_t crc = 0u;
    uint32_t off;
    uint8_t bit = (uint8_t)(1u << page);
    bool ok = true;
    for (off = 0u; ok && (off < BP_FRAM_PAGE); off += BP_FRAM_CHUNK) {
        i2c_fram_msgs(m, hdr, (uint16_t)(((uint32_t)page * BP_FRAM_PAGE) + off), buf, BP_FRAM_CHUNK, true);
        ok = i2c_xfer(r, m, BP_I2C_MSG_MAX);
        crc = hal_crc32_update(crc, buf, BP_FRAM_CHUNK);
    }
    if (ok) {
        if ((d->page_known & bit) != 0u) {
            ok = crc == d->page_crc[page];
        } else {
            d->page_crc[page] = crc;
            d->page_known = (uint8_t)(d->page_known | bit);
        }
    }
    return ok;
}

/**
 * @brief CBIT of the lane board.
 *
 * @llr LLR-HAL-BUS-140 cbit_board shall, when due: read the board temperature and fail the
 *      temperature test with BP_FLT_CB_TEMP_FAIL when it cannot be read, is implausible (also
 *      reporting BP_FLT_I2C_TEMP) or exceeds 105 deg C, and warn with BP_FLT_CB_TEMP_WARN above
 *      85 deg C; read the bus voltage and lane current and fail the power test with
 *      BP_FLT_CB_VOLT_FAIL when the voltage cannot be read or is outside 22-32 V, with
 *      BP_FLT_CB_CUR_FAIL above 3 A, and warn with BP_FLT_CB_VOLT_WARN outside 24-30.5 V or
 *      BP_FLT_CB_CUR_WARN above 2.5 A; check the next NVM page (LLR-HAL-BUS-139) and fail the NVM
 *      test with BP_FLT_CB_NVM when the check fails.
 * @trace HLR-HAL-036, HLR-HAL-038
 */
static void cbit_board(hal_sitl_io_t *r)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    uint16_t raw = 0u;
    if (cb_due(r, BP_CB_BRD_TEMP)) {
        bool rd = i2c_reg(r, BP_I2C_ADDR_TMP117, BP_TMP117_TEMP, &raw);
        float t = tmp117_celsius(raw);
        uint8_t lvl = BP_CB_LEVEL_PASS;
        uint32_t det = BP_CB_UNREADABLE;
        if (rd && ((t < BP_TEMP_MIN_C) || (t > BP_TEMP_MAX_C))) {
            HAL_SITL_FAULT(d, hw, BP_FLT_I2C_TEMP, BP_SEV_WARNING, BP_SRC_I2C, raw);
            rd = false;
        }
        if (rd) {
            d->ext.board_temp_c = t;
            det = (uint32_t)(int32_t)(t * BP_TENTHS);
            if (t > BP_CB_TEMP_FAIL_C) {
                lvl = BP_CB_LEVEL_FAIL;
            } else if (t > BP_CB_TEMP_WARN_C) {
                lvl = BP_CB_LEVEL_WARN;
            } else {
                /* within limits */
            }
        } else {
            lvl = BP_CB_LEVEL_FAIL;
        }
        if (cb_run(r, BP_CB_BRD_TEMP, lvl, det)) {
            if (lvl == BP_CB_LEVEL_FAIL) {
                HAL_SITL_FAULT(d, hw, BP_FLT_CB_TEMP_FAIL, BP_SEV_FAULT, BP_SRC_CBIT, det);
            } else {
                HAL_SITL_FAULT(d, hw, BP_FLT_CB_TEMP_WARN, BP_SEV_WARNING, BP_SRC_CBIT, det);
            }
        }
    }
    if (cb_due(r, BP_CB_BRD_POWER)) {
        uint16_t iraw = 0u;
        bool vok = i2c_reg(r, BP_I2C_ADDR_INA226, BP_INA226_VBUS, &raw);
        bool iok = i2c_reg(r, BP_I2C_ADDR_INA226, BP_INA226_CURRENT, &iraw);
        float v = ina226_volts(raw);
        float a = ina226_amps(iraw);
        uint8_t lvl = BP_CB_LEVEL_PASS;
        uint16_t code = 0u;
        uint32_t det = (uint32_t)(v * BP_MV_PER_V);
        d->ext.lane_current_a = a;
        if (!vok || (v < BP_CB_VOLT_FAIL_LO) || (v > BP_CB_VOLT_FAIL_HI)) {
            lvl = BP_CB_LEVEL_FAIL;
            code = BP_FLT_CB_VOLT_FAIL;
        } else if (iok && (a > BP_CB_CUR_FAIL_A)) {
            lvl = BP_CB_LEVEL_FAIL;
            code = BP_FLT_CB_CUR_FAIL;
            det = (uint32_t)(a * BP_MV_PER_V);
        } else if ((v < BP_CB_VOLT_WARN_LO) || (v > BP_CB_VOLT_WARN_HI)) {
            lvl = BP_CB_LEVEL_WARN;
            code = BP_FLT_CB_VOLT_WARN;
        } else if (iok && (a > BP_CB_CUR_WARN_A)) {
            lvl = BP_CB_LEVEL_WARN;
            code = BP_FLT_CB_CUR_WARN;
            det = (uint32_t)(a * BP_MV_PER_V);
        } else {
            /* within limits */
        }
        if (cb_run(r, BP_CB_BRD_POWER, lvl, det)) {
            HAL_SITL_FAULT(d, hw, code, (lvl == BP_CB_LEVEL_FAIL) ? BP_SEV_FAULT : BP_SEV_WARNING, BP_SRC_CBIT, det);
        }
    }
    if (cb_due(r, BP_CB_NVM_CRC)) {
        uint8_t p = d->page_next;
        bool ok = nvm_page_check(r, p);
        d->page_next = (uint8_t)((p + 1u) % BP_FRAM_PAGES);
        if (cb_run(r, BP_CB_NVM_CRC, ok ? BP_CB_LEVEL_PASS : BP_CB_LEVEL_FAIL, p)) {
            HAL_SITL_FAULT(d, hw, BP_FLT_CB_NVM, BP_SEV_FAULT, BP_SRC_CBIT, p);
        }
    }
}

/**
 * @brief Send the maintenance word on the FCC ARINC 429 output.
 *
 * @llr LLR-HAL-BUS-141 maint_send shall, every 100 ms, queue label 350 with this lane's SDI, SSM
 *      normal, a 3-bit sequence count in data bits 0-2 and the declared CBIT results (bit i for
 *      test i) in data bits 3-18, and keep it as the word expected back by the wrap-around test;
 *      a full transmit FIFO shall report BP_FLT_A429_TXFULL.
 * @trace HLR-HAL-020, HLR-HAL-037
 */
static void maint_send(hal_sitl_io_t *r)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    if ((d->maint_word == 0u) || (age(r, d->maint_us) >= BP_MAINT_PERIOD_US)) {
        uint32_t fails = 0u;
        uint32_t data;
        uint8_t i;
        for (i = 0u; i < BP_CB_N; i++) {
            if (d->cbit[i].level != BP_CB_LEVEL_PASS) {
                fails |= 1u << i;
            }
        }
        data = (((uint32_t)d->maint_seq & BP_MAINT_SEQ_MASK) |
                ((fails & BP_MAINT_FAIL_MASK) << BP_MAINT_FAIL_SHIFT)) << BP_A429_DIS_LSB;
        d->maint_seq = (uint8_t)((d->maint_seq + 1u) & BP_MAINT_SEQ_MASK);
        d->maint_us = hw->time_us;
        if (hw->a429_tx_n < BP_A429_TX_FIFO) {
            d->maint_word = a429_word(BP_L_MAINT, (uint8_t)(r->lane_id + BP_A429_SDI_BASE), data, BP_A429_DIS_NO);
            hw->a429_tx[(uint8_t)((hw->a429_tx_head + hw->a429_tx_n) % BP_A429_TX_FIFO)] = d->maint_word;
            hw->a429_tx_n++;
        } else {
            HAL_SITL_FAULT(d, hw, BP_FLT_A429_TXFULL, BP_SEV_WARNING, BP_SRC_A429, BP_L_MAINT);
        }
    }
}

/**
 * @brief Service the bus hardware once per timer value.
 *
 * @llr LLR-HAL-BUS-142 hal_sitl_bus_service shall, on its first call after a power-on reset,
 *      reset the CCDL deframers, start the CBIT periods and the start-up grace and learn the CRC
 *      of every NVM page (LLR-HAL-BUS-139); then, once per
 *      timer value, drain the ARINC 429, CAN and CCDL receivers, read the magnetometer when due,
 *      run the due CBIT tests and send the maintenance word when due.
 * @trace HLR-HAL-020, HLR-HAL-022, HLR-HAL-025, HLR-HAL-036
 */
void hal_sitl_bus_service(hal_sitl_io_t *r)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    bool run = true;
    uint8_t i;
    if (!d->init) {
        d->init = true;
        d->init_us = hw->time_us;
        d->imu_cntr_us = hw->time_us;
        d->mag_us = hw->time_us;
        for (i = 0u; i < HAL_LANES; i++) {
            hdlc_rx_reset(&d->ccdl[i]);
        }
        for (i = 0u; i < BP_CB_N; i++) {
            d->cbit[i].last_us = hw->time_us;
        }
        d->page_known = 0u;
        for (i = 0u; i < BP_FRAM_PAGES; i++) {
            (void)nvm_page_check(r, i);
        }
    } else if (d->svc_us == hw->time_us) {
        run = false;
    } else {
        /* a new tick */
    }
    if (run) {
        d->svc_us = hw->time_us;
        a429_drain(r);
        can_drain(r);
        ccdl_drain(r);
        mag_poll(r);
        cbit_a429(r);
        cbit_can(r);
        cbit_links(r);
        cbit_board(r);
        maint_send(r);
    }
}

/* ---- HAL operations ------------------------------------------------------------------------- */

/**
 * @brief Fault injection: spend processor time, or real time, inside the reading process.
 *
 * A driver that loops on a device keeps the processor busy (a budget overrun); one that blocks
 * stops the frame without using the processor (a missed deadline in real time).
 *
 * @llr LLR-HAL-SITL-701 An IMU read shall first keep the processor busy for the injected
 *      processor time (azos_port_host_burn) and then wait the injected real time
 *      (azos_port_host_wait), and clear both injections.
 * @trace HLR-AZOS-073
 */
static void inject_timing(hal_sitl_io_t *r)
{
    if (r->inject_cpu_us != 0u) {
        azos_port_host_burn(r->inject_cpu_us);
        r->inject_cpu_us = 0u;
    }
    if (r->inject_wait_us != 0u) {
        azos_port_host_wait(r->inject_wait_us);
        r->inject_wait_us = 0u;
    }
}

/**
 * @brief Read the IMU.
 *
 * @llr LLR-HAL-BUS-143 hal_sitl_imu_read shall return HAL_E_PARAM for a NULL output; otherwise
 *      read a 22-byte burst (chip select 0, LLR-HAL-SPI-006) and return HAL_E_HW after a failed
 *      transfer (BP_FLT_IMU_XFER) and HAL_E_INVALID for a wrong checksum (BP_FLT_IMU_SUM), each
 *      counted in the CBIT window; it shall give the rates (0.025 deg/s per count, in rad/s) and
 *      specific forces (0.25 mg per count, in m/s^2) and return HAL_E_INVALID when DIAG_STAT has
 *      a failure bit (BP_FLT_IMU_DIAG once) or the sample counter has not changed for 5 ms
 *      (BP_FLT_IMU_STALE once), and HAL_OK otherwise.
 * @llr LLR-HAL-SITL-102 With a burst decoded, the IMU reading shall also give, unchanged, the
 *      temperature, status word and self-test result of the lane's IMU register (written by the
 *      simulator's IMU model; not yet carried by the burst decoded here).
 * @trace HLR-HAL-002, HLR-HAL-026, HLR-HAL-035, HLR-AZOS-073
 */
hal_status_t hal_sitl_imu_read(void *ctx, hal_imu_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    hal_status_t st = HAL_E_PARAM;
    inject_timing(r);
    if (out != NULL) {
        uint8_t tx[BP_ADIS_LEN];
        uint8_t rx[BP_ADIS_LEN];
        adis_burst_t b;
        hal_sitl_bus_service(r);
        adis_burst_request(tx);
        (void)memset(rx, 0, sizeof(rx));
        if ((hw->spi == NULL) || !hw->spi(hw->dev, BP_SPI_CS_IMU, tx, rx, BP_ADIS_LEN)) {
            d->win.imu++;
            HAL_SITL_FAULT(d, hw, BP_FLT_IMU_XFER, BP_SEV_FAULT, BP_SRC_SPI, 0u);
            st = HAL_E_HW;
        } else if (!adis_burst_decode(rx, &b)) {
            d->win.imu++;
            HAL_SITL_FAULT(d, hw, BP_FLT_IMU_SUM, BP_SEV_WARNING, BP_SRC_SPI,
                           spi_get_u16(&rx[BP_ADIS_DATA + (BP_REG_BYTES * BP_ADIS_W_SUM)]));
            st = HAL_E_INVALID;
        } else {
            bool ok = true;
            float g = BP_ADIS_GYRO_LSB_DPS * BP_DEG_TO_RAD;
            float a = BP_ADIS_ACCL_LSB_G * BP_G_MPS2;
            d->ext.imu_temp_c = (float)b.temp * BP_ADIS_TEMP_LSB_C;
            d->ext.imu_diag = b.diag;
            out->p = (float)b.gyro[0] * g;
            out->q = (float)b.gyro[1] * g;
            out->r = (float)b.gyro[2] * g;
            out->ax = (float)b.accl[0] * a;
            out->ay = (float)b.accl[1] * a;
            out->az = (float)b.accl[2] * a;
            out->temp = r->imu.temp;
            out->status = r->imu.status;
            out->self_test = r->imu.self_test;
            if ((b.diag & BP_ADIS_DIAG_MASK) != 0u) {
                ok = false;
                if (!d->imu_diag) {
                    d->imu_diag = true;
                    HAL_SITL_FAULT(d, hw, BP_FLT_IMU_DIAG, BP_SEV_FAULT, BP_SRC_SPI, b.diag);
                }
            } else {
                d->imu_diag = false;
            }
            if (b.cntr != d->imu_cntr) {
                d->imu_cntr = b.cntr;
                d->imu_cntr_us = hw->time_us;
                d->imu_stale = false;
            } else if (age(r, d->imu_cntr_us) > BP_IMU_STALE_US) {
                ok = false;
                if (!d->imu_stale) {
                    d->imu_stale = true;
                    HAL_SITL_FAULT(d, hw, BP_FLT_IMU_STALE, BP_SEV_FAULT, BP_SRC_SPI, b.cntr);
                }
            } else {
                /* same sample, still within its interval */
            }
            st = ok ? HAL_OK : HAL_E_INVALID;
        }
    }
    return st;
}

/**
 * @brief Read the AHRS.
 *
 * @llr LLR-HAL-BUS-144 hal_sitl_ahrs_read shall return HAL_E_PARAM for a NULL output; otherwise
 *      give roll (label 325), pitch (324) and true heading (314, from -180..180 to 0..360 deg) in
 *      rad and return HAL_OK when all three labels are valid (LLR-HAL-BUS-121) and HAL_E_INVALID
 *      otherwise.
 * @trace HLR-HAL-002, HLR-HAL-020, HLR-HAL-021
 */
hal_status_t hal_sitl_ahrs_read(void *ctx, hal_ahrs_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st = HAL_E_PARAM;
    if (out != NULL) {
        bool v1;
        bool v2;
        bool v3;
        hal_sitl_bus_service(r);
        v1 = label_valid(r, (uint8_t)BA_ROLL);
        v2 = label_valid(r, (uint8_t)BA_PITCH);
        v3 = label_valid(r, (uint8_t)BA_THDG);
        out->phi = label_value(r, (uint8_t)BA_ROLL) * BP_DEG_TO_RAD;
        out->theta = label_value(r, (uint8_t)BA_PITCH) * BP_DEG_TO_RAD;
        out->psi = label_value(r, (uint8_t)BA_THDG) * BP_DEG_TO_RAD;
        if (out->psi < 0.0f) {
            out->psi += BP_TWO_PI_F;
        }
        st = (v1 && v2 && v3) ? HAL_OK : HAL_E_INVALID;
    }
    return st;
}

/**
 * @brief Read the air data.
 *
 * @llr LLR-HAL-BUS-145 hal_sitl_air_read shall return HAL_E_PARAM for a NULL output; otherwise
 *      give computed airspeed (206) in m/s, pressure altitude (203) in m and altitude rate (212)
 *      in m/s and return HAL_OK when the three labels are valid and HAL_E_INVALID otherwise; it
 *      shall also decode total and static pressure (242, 246) in Pa, total and static air
 *      temperature (211, 213) and the probe-heat discretes (270) into the decoded-signal block.
 * @llr LLR-HAL-SITL-103 The air data shall also give, unchanged, the raw total and static
 *      pressures, total air temperature and probe heater currents of the lane's air data register
 *      (written by the simulator's pitot-static and air temperature probe models; not yet carried
 *      by the labels decoded here).
 * @trace HLR-HAL-002, HLR-HAL-020, HLR-HAL-021, HLR-HAL-039
 */
hal_status_t hal_sitl_air_read(void *ctx, hal_air_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st = HAL_E_PARAM;
    if (out != NULL) {
        hal_sitl_ext_t *x = &r->drv.ext;
        bool v1;
        bool v2;
        bool v3;
        bool raw1;
        bool raw2;
        bool raw3;
        hal_sitl_bus_service(r);
        v1 = label_valid(r, (uint8_t)BA_CAS);
        v2 = label_valid(r, (uint8_t)BA_PALT);
        v3 = label_valid(r, (uint8_t)BA_ALTR);
        out->ias = label_value(r, (uint8_t)BA_CAS) * BP_KT_TO_MPS;
        out->baro_alt = label_value(r, (uint8_t)BA_PALT) * BP_FT_TO_M;
        out->baro_rate = label_value(r, (uint8_t)BA_ALTR) * BP_FPM_TO_MPS;
        out->p_total = r->air.p_total;
        out->p_static = r->air.p_static;
        out->tat = r->air.tat;
        out->pitot_heat_a = r->air.pitot_heat_a;
        out->tat_heat_a = r->air.tat_heat_a;
        raw1 = label_valid(r, (uint8_t)BA_PT);
        raw2 = label_valid(r, (uint8_t)BA_PS);
        raw3 = label_valid(r, (uint8_t)BA_TAT) && label_valid(r, (uint8_t)BA_SAT);
        x->p_total_pa = label_value(r, (uint8_t)BA_PT) * BP_HPA_TO_PA;
        x->p_static_pa = label_value(r, (uint8_t)BA_PS) * BP_HPA_TO_PA;
        x->tat_c = label_value(r, (uint8_t)BA_TAT);
        x->sat_c = label_value(r, (uint8_t)BA_SAT);
        x->probe_dis = (uint8_t)a429_field(r->drv.a429[BA_ADCDIS].word, BP_A429_DIS_LSB, BP_DIS_BITS);
        x->air_raw_ok = raw1 && raw2 && raw3 && label_valid(r, (uint8_t)BA_ADCDIS);
        st = (v1 && v2 && v3) ? HAL_OK : HAL_E_INVALID;
    }
    return st;
}

/**
 * @brief Read the radar altimeter.
 *
 * @llr LLR-HAL-BUS-146 hal_sitl_radalt_read shall return HAL_E_PARAM for a NULL output; otherwise
 *      give the radio height (164) in m and return HAL_OK when the label is valid (no computed
 *      data when out of track) and HAL_E_INVALID otherwise.
 * @trace HLR-HAL-002, HLR-HAL-020, HLR-HAL-021
 */
hal_status_t hal_sitl_radalt_read(void *ctx, hal_radalt_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st = HAL_E_PARAM;
    if (out != NULL) {
        bool v;
        hal_sitl_bus_service(r);
        v = label_valid(r, (uint8_t)BA_RALT);
        out->height = label_value(r, (uint8_t)BA_RALT) * BP_FT_TO_M;
        st = v ? HAL_OK : HAL_E_INVALID;
    }
    return st;
}

/**
 * @brief Read the GNSS receiver.
 *
 * @llr LLR-HAL-BUS-147 hal_sitl_gnss_read shall return HAL_E_PARAM for a NULL output; otherwise,
 *      when the eight position, altitude and velocity labels are valid and arrived within 5 ms of
 *      the latitude word (one fix), build a new fix from a latitude word not used before:
 *      north and east from the 32-bit position codes (LLR-HAL-BUS-123) by an equirectangular
 *      projection about the navigation origin (52 N, 5 E, Earth radius 6371008.8 m), altitude
 *      (076) in m and velocities (166, 174, 165 up) in m/s with down positive; labels that are
 *      valid but not from one fix more than 5 ms after the newest arrived shall report
 *      BP_FLT_GNSS_TEAR. It shall give the latest fix and return HAL_OK while it is newer than
 *      three fix intervals, and HAL_E_INVALID otherwise.
 * @trace HLR-HAL-002, HLR-HAL-020, HLR-HAL-021, HLR-HAL-033
 */
hal_status_t hal_sitl_gnss_read(void *ctx, hal_gnss_t *out)
{
    static const uint8_t k_fix[] = { BA_GLAT, BA_GLATF, BA_GLON, BA_GLONF, BA_GALT, BA_GVNS, BA_GVEW, BA_GVZ };
    hal_sitl_io_t *r = regs(ctx);
    hal_sitl_drv_t *d = &r->drv;
    hal_status_t st = HAL_E_PARAM;
    if (out != NULL) {
        bool valid = true;
        bool coherent = true;
        uint32_t t0;
        uint32_t newest = 0u;
        uint8_t i;
        hal_sitl_bus_service(r);
        t0 = d->a429[BA_GLAT].t_us;
        for (i = 0u; i < (uint8_t)sizeof(k_fix); i++) {
            const hal_sitl_label_t *s = &d->a429[k_fix[i]];
            uint32_t dt = (uint32_t)(s->t_us - t0);
            uint32_t a = age(r, s->t_us);
            valid = label_valid(r, k_fix[i]) && valid;
            if ((dt > BP_GNSS_BURST_US) && ((uint32_t)(t0 - s->t_us) > BP_GNSS_BURST_US)) {
                coherent = false;
            }
            if ((i == 0u) || (a < newest)) {
                newest = a;
            }
        }
        if (valid && coherent && (!d->gnss_have || (t0 != d->gnss_us))) {
            int32_t lat = pos_code(d->a429[BA_GLAT].word, d->a429[BA_GLATF].word);
            int32_t lon = pos_code(d->a429[BA_GLON].word, d->a429[BA_GLONF].word);
            float dn = (float)((int64_t)lat - (int64_t)BP_NAV_LAT0_CODE);
            float de = (float)((int64_t)lon - (int64_t)BP_NAV_LON0_CODE);
            d->gnss.pos_n = dn * BP_POS_LSB_RAD * BP_EARTH_R_M;
            d->gnss.pos_e = de * BP_POS_LSB_RAD * BP_EARTH_R_M * BP_COS_LAT0;
            d->gnss.alt = label_value(r, (uint8_t)BA_GALT) * BP_FT_TO_M;
            d->gnss.vel_n = label_value(r, (uint8_t)BA_GVNS) * BP_KT_TO_MPS;
            d->gnss.vel_e = label_value(r, (uint8_t)BA_GVEW) * BP_KT_TO_MPS;
            d->gnss.vel_d = -label_value(r, (uint8_t)BA_GVZ) * BP_FPM_TO_MPS;
            d->gnss_us = t0;
            d->gnss_have = true;
        } else if (valid && !coherent && (newest > BP_GNSS_BURST_US)) {
            HAL_SITL_FAULT(d, &r->hw, BP_FLT_GNSS_TEAR, BP_SEV_WARNING, BP_SRC_A429, BP_L_GLAT);
        } else {
            /* burst in progress, or labels invalid */
        }
        *out = d->gnss;
        st = (d->gnss_have && (age(r, d->gnss_us) <= bus_a429_timeout_us((uint8_t)BA_GLAT)) && valid)
                 ? HAL_OK : HAL_E_INVALID;
    }
    return st;
}

/**
 * @brief Read the inceptors.
 *
 * @llr LLR-HAL-BUS-148 hal_sitl_inceptors_read shall return HAL_E_PARAM for a NULL output;
 *      otherwise take the analogue-input frame of this tick (LLR-HAL-BUS-132) and give the cyclic,
 *      collective and pedal positions from channels 0-3 (1 V per unit) of the last good frame; it
 *      shall return HAL_OK when the frame is good and the RVDT excitation monitor (channel 6) is
 *      within 0.8-1.0 V, report BP_FLT_AIN_EXC once while the excitation is out of range, and
 *      return HAL_E_INVALID otherwise.
 * @trace HLR-HAL-002, HLR-HAL-027, HLR-HAL-035
 */
hal_status_t hal_sitl_inceptors_read(void *ctx, hal_inceptors_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_sitl_drv_t *d = &r->drv;
    hal_status_t st = HAL_E_PARAM;
    if (out != NULL) {
        bool ok;
        bool exc;
        hal_sitl_bus_service(r);
        ok = ain_sample(r);
        exc = (d->ain_v[BP_AIN_EXC] >= BP_AIN_EXC_MIN_V) && (d->ain_v[BP_AIN_EXC] <= BP_AIN_EXC_MAX_V);
        if (ok && !exc) {
            if (!d->exc_bad) {
                d->exc_bad = true;
                HAL_SITL_FAULT(d, &r->hw, BP_FLT_AIN_EXC, BP_SEV_FAULT, BP_SRC_SPI,
                               (uint32_t)(int32_t)(d->ain_v[BP_AIN_EXC] * BP_MV_PER_V));
            }
        } else if (ok) {
            d->exc_bad = false;
        } else {
            /* frame not good: excitation unknown */
        }
        out->lon = d->ain_v[BP_AIN_LON] / BP_AIN_VOLT_PER_UNIT;
        out->lat = d->ain_v[BP_AIN_LAT] / BP_AIN_VOLT_PER_UNIT;
        out->coll = d->ain_v[BP_AIN_COLL] / BP_AIN_VOLT_PER_UNIT;
        out->ped = d->ain_v[BP_AIN_PED] / BP_AIN_VOLT_PER_UNIT;
        st = (ok && exc) ? HAL_OK : HAL_E_INVALID;
    }
    return st;
}

/**
 * @brief Read the rotor speed.
 *
 * @llr LLR-HAL-BUS-149 hal_sitl_rotor_read shall return HAL_E_PARAM for a NULL output; otherwise
 *      give NR = 100 % x (10 MHz / 1 kHz) / capture, or 0 when the capture register shows the
 *      overflow value (rotor stopped), and return HAL_OK; a capture of 0 (no signal) shall report
 *      BP_FLT_NR_SIGNAL once until a signal returns and return HAL_E_INVALID.
 * @trace HLR-HAL-002, HLR-HAL-031, HLR-HAL-035
 */
hal_status_t hal_sitl_rotor_read(void *ctx, hal_rotor_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_sitl_drv_t *d = &r->drv;
    hal_status_t st = HAL_E_PARAM;
    if (out != NULL) {
        uint32_t cap = r->hw.nr_capture;
        hal_sitl_bus_service(r);
        st = HAL_OK;
        if (cap == BP_NR_NO_SIGNAL) {
            out->nr = 0.0f;
            st = HAL_E_INVALID;
            if (!d->nr_bad) {
                d->nr_bad = true;
                HAL_SITL_FAULT(d, &r->hw, BP_FLT_NR_SIGNAL, BP_SEV_FAULT, BP_SRC_DIO, 0u);
            }
        } else {
            d->nr_bad = false;
            out->nr = (cap >= BP_NR_OVERFLOW) ? 0.0f : ((BP_PCT * (BP_NR_TIMER_HZ / BP_NR_TOOTH_HZ)) / (float)cap);
        }
    }
    return st;
}

/**
 * @brief Read an engine.
 *
 * @llr LLR-HAL-BUS-150 hal_sitl_engine_read shall return HAL_E_PARAM for a NULL output or an
 *      engine not below HAL_ENGINES; otherwise give N1, TOT and torque from engine data 1 and oil
 *      pressure from engine data 2 of that engine, and return HAL_OK when both messages are valid
 *      (LLR-HAL-BUS-128 with the data-valid flag) and HAL_E_INVALID otherwise.
 * @trace HLR-HAL-002, HLR-HAL-024
 */
hal_status_t hal_sitl_engine_read(void *ctx, uint8_t eng, hal_engine_sens_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st = HAL_E_PARAM;
    if ((out != NULL) && (eng < HAL_ENGINES)) {
        float v1[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
        float v2[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
        bool ok1;
        bool ok2;
        hal_sitl_bus_service(r);
        ok1 = can_valid(r, (uint8_t)BC_ENG_DAT1, eng, BP_F_VALID);
        ok2 = can_valid(r, (uint8_t)BC_ENG_DAT2, eng, BP_F_VALID);
        bus_can_unpack((uint8_t)BC_ENG_DAT1, r->drv.can[BR_ENG_DAT1 + eng].data, v1);
        bus_can_unpack((uint8_t)BC_ENG_DAT2, r->drv.can[BR_ENG_DAT2 + eng].data, v2);
        out->n1 = v1[0];
        out->tot = v1[1];
        out->torque = v1[2];
        out->oil_press = v2[0];
        st = (ok1 && ok2) ? HAL_OK : HAL_E_INVALID;
    }
    return st;
}

/**
 * @brief Read the actuator feedback.
 *
 * @llr LLR-HAL-BUS-151 hal_sitl_act_fb_read shall return HAL_E_PARAM for a NULL output; otherwise
 *      give each servo's LVDT position and drive echo from its MCE fast status, the hydraulic
 *      pressures from analogue channels 4-5 (300 bar per V) of the last good frame and the engage
 *      relay read-back from the discrete inputs, and return HAL_OK when the fast status of all
 *      four servos is valid with the LVDT-valid flag and HAL_E_INVALID otherwise.
 * @llr LLR-HAL-SITL-601 The actuator feedback shall include, unchanged, the last status received
 *      from this lane's MCE channel of each actuator (its register; the MCE status protocol of
 *      HAL_MCE_STATUS_BYTES is not carried by the CAN fast and slow status frames).
 * @trace HLR-HAL-002, HLR-HAL-024, HLR-HAL-027, HLR-HAL-031, HLR-HAL-032, HLR-HAL-041
 */
hal_status_t hal_sitl_act_fb_read(void *ctx, hal_act_fb_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_sitl_drv_t *d = &r->drv;
    hal_status_t st = HAL_E_PARAM;
    if (out != NULL) {
        bool ok = true;
        uint8_t a;
        hal_sitl_bus_service(r);
        for (a = 0u; a < HAL_ACTS; a++) {
            float v[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
            ok = can_valid(r, (uint8_t)BC_ACT_STS1, a, BP_F_ACT_LVDT_OK) && ok;
            bus_can_unpack((uint8_t)BC_ACT_STS1, d->can[BR_ACT_STS1 + a].data, v);
            out->pos[a] = v[0];
            out->wrap[a] = v[1];
        }
        (void)ain_sample(r);
        out->hyd[0] = d->ain_v[BP_AIN_HYD1] * BP_AIN_BAR_PER_V;
        out->hyd[1] = d->ain_v[BP_AIN_HYD2] * BP_AIN_BAR_PER_V;
        out->engaged = (r->hw.din & BP_DIN_RELAY) != 0u;
        (void)memcpy(out->mce, r->act_fb.mce, sizeof(out->mce));
        st = ok ? HAL_OK : HAL_E_INVALID;
    }
    return st;
}

/**
 * @brief Read the power bus.
 *
 * @llr LLR-HAL-BUS-152 hal_sitl_power_read shall return HAL_E_PARAM for a NULL output; otherwise
 *      read the power monitor's bus voltage register twice; when a read fails it shall return
 *      HAL_E_HW, when a reading exceeds 36 V it shall report BP_FLT_I2C_RANGE and when the two
 *      readings differ by more than 0.25 V it shall report BP_FLT_I2C_AGREE and return
 *      HAL_E_INVALID, in each case giving the last good voltage; otherwise it shall give and keep
 *      the second reading and return HAL_OK.
 * @trace HLR-HAL-002, HLR-HAL-028, HLR-HAL-035
 */
hal_status_t hal_sitl_power_read(void *ctx, hal_power_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_sitl_drv_t *d = &r->drv;
    hal_status_t st = HAL_E_PARAM;
    if (out != NULL) {
        uint16_t a = 0u;
        uint16_t b = 0u;
        bool ok1;
        bool ok2;
        hal_sitl_bus_service(r);
        ok1 = i2c_reg(r, BP_I2C_ADDR_INA226, BP_INA226_VBUS, &a);
        ok2 = i2c_reg(r, BP_I2C_ADDR_INA226, BP_INA226_VBUS, &b);
        if (!ok1 || !ok2) {
            st = HAL_E_HW;
        } else if ((ina226_volts(a) > BP_VBUS_MAX_V) || (ina226_volts(b) > BP_VBUS_MAX_V)) {
            HAL_SITL_FAULT(d, &r->hw, BP_FLT_I2C_RANGE, BP_SEV_WARNING, BP_SRC_I2C, (ina226_volts(a) > BP_VBUS_MAX_V) ? a : b);
            st = HAL_E_INVALID;
        } else if ((ina226_volts(a) - ina226_volts(b) > BP_VBUS_AGREE_V) ||
                   (ina226_volts(b) - ina226_volts(a) > BP_VBUS_AGREE_V)) {
            HAL_SITL_FAULT(d, &r->hw, BP_FLT_I2C_AGREE, BP_SEV_WARNING, BP_SRC_I2C,
                           (a > b) ? (uint32_t)(a - b) : (uint32_t)(b - a));
            st = HAL_E_INVALID;
        } else {
            d->vbus = ina226_volts(b);
            st = HAL_OK;
        }
        out->bus_volts = d->vbus;
    }
    return st;
}

/**
 * @brief Read the cockpit discretes.
 *
 * @llr LLR-HAL-BUS-153 hal_sitl_cockpit_read shall return HAL_E_PARAM for a NULL output;
 *      otherwise give weight on wheels, maintenance and direct-law switches from the discrete
 *      inputs and each engine switch as FLY (FLY contact), IDLE (IDLE contact) or OFF (neither);
 *      both contacts closed shall keep the last valid position and report BP_FLT_DIN_SWITCH. The
 *      buttons and selections shall be copied from the control panel register and the latched
 *      buttons cleared; it shall return HAL_OK.
 * @trace HLR-HAL-002, HLR-HAL-004, HLR-HAL-031, HLR-HAL-035
 */
hal_status_t hal_sitl_cockpit_read(void *ctx, hal_cockpit_t *out)
{
    static const uint8_t k_idle[HAL_ENGINES] = { BP_DIN_ENG1_IDLE, BP_DIN_ENG2_IDLE };
    static const uint8_t k_fly[HAL_ENGINES] = { BP_DIN_ENG1_FLY, BP_DIN_ENG2_FLY };
    hal_sitl_io_t *r = regs(ctx);
    hal_sitl_drv_t *d = &r->drv;
    hal_status_t st = HAL_E_PARAM;
    if (out != NULL) {
        uint8_t din = r->hw.din;
        uint8_t e;
        hal_sitl_bus_service(r);
        *out = r->cockpit;
        r->cockpit.buttons = 0u;
        out->wow = (din & BP_DIN_WOW) != 0u;
        out->maint_switch = (din & BP_DIN_MAINT) != 0u;
        out->direct_law = (din & BP_DIN_DIRECT) != 0u;
        for (e = 0u; e < HAL_ENGINES; e++) {
            bool idle = (din & k_idle[e]) != 0u;
            bool fly = (din & k_fly[e]) != 0u;
            if (idle && fly) {
                HAL_SITL_FAULT(d, &r->hw, BP_FLT_DIN_SWITCH, BP_SEV_WARNING, BP_SRC_DIO, e);
            } else if (fly) {
                d->eng_sw[e] = (uint8_t)HAL_ENG_SW_FLY;
            } else if (idle) {
                d->eng_sw[e] = (uint8_t)HAL_ENG_SW_IDLE;
            } else {
                d->eng_sw[e] = (uint8_t)HAL_ENG_SW_OFF;
            }
            out->eng_switch[e] = d->eng_sw[e];
        }
        st = HAL_OK;
    }
    return st;
}

/**
 * @brief Drive the servos.
 *
 * @llr LLR-HAL-BUS-154 hal_sitl_act_write shall return HAL_E_PARAM for a NULL command; otherwise
 *      send one servo command per actuator (LLR-HAL-BUS-129) with its position and the engage flag,
 *      set the engage-relay and pump discrete outputs and return HAL_OK.
 * @llr LLR-HAL-SITL-602 The servo command register shall include, unchanged, the actuator-bus
 *      command to this lane's MCE channel of each actuator (the MCE command protocol of
 *      HAL_MCE_CMD_BYTES, not carried by the CAN servo command frame).
 * @trace HLR-HAL-005, HLR-HAL-030, HLR-HAL-032, HLR-HAL-040
 */
hal_status_t hal_sitl_act_write(void *ctx, const hal_act_cmd_t *cmd)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st = HAL_E_PARAM;
    if (cmd != NULL) {
        uint8_t a;
        uint8_t dout;
        hal_sitl_bus_service(r);
        for (a = 0u; a < HAL_ACTS; a++) {
            float v[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
            v[0] = cmd->pos[a];
            can_send(r, (uint8_t)BC_ACT_CMD, a, v, cmd->engage ? BP_F_ACT_ENGAGE : 0u);
        }
        dout = (uint8_t)(r->hw.dout & (uint8_t)~(BP_DOUT_ENGAGE | BP_DOUT_AUX_PUMP));
        if (cmd->engage) {
            dout = (uint8_t)(dout | BP_DOUT_ENGAGE);
        }
        if (cmd->aux_pump) {
            dout = (uint8_t)(dout | BP_DOUT_AUX_PUMP);
        }
        r->hw.dout = dout;
        (void)memcpy(r->act_cmd.mce, cmd->mce, sizeof(r->act_cmd.mce));
        st = HAL_OK;
    }
    return st;
}

/**
 * @brief Drive the engines.
 *
 * @llr LLR-HAL-BUS-155 hal_sitl_engine_write shall return HAL_E_PARAM for a NULL command;
 *      otherwise send one engine command per engine (LLR-HAL-BUS-129) with the fuel demand and
 *      the starter, igniter and fuel-valve flags, and return HAL_OK.
 * @trace HLR-HAL-005, HLR-HAL-030
 */
hal_status_t hal_sitl_engine_write(void *ctx, const hal_engine_cmd_t *cmd)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st = HAL_E_PARAM;
    if (cmd != NULL) {
        uint8_t e;
        hal_sitl_bus_service(r);
        for (e = 0u; e < HAL_ENGINES; e++) {
            float v[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
            uint8_t flags = 0u;
            v[0] = cmd->wf[e];
            flags = (uint8_t)(flags | (cmd->starter[e] ? BP_F_ENG_STARTER : 0u));
            flags = (uint8_t)(flags | (cmd->ignition[e] ? BP_F_ENG_IGN : 0u));
            flags = (uint8_t)(flags | (cmd->fuel_valve[e] ? BP_F_ENG_VALVE : 0u));
            can_send(r, (uint8_t)BC_ENG_CMD, e, v, flags);
        }
        st = HAL_OK;
    }
    return st;
}

/**
 * @brief Broadcast a CCDL message.
 *
 * @llr LLR-HAL-BUS-156 hal_sitl_ccdl_send shall return HAL_E_PARAM for a NULL message, a channel
 *      not below HAL_CCDL_CHANNELS or a length above HAL_CCDL_MAX; otherwise keep the message in
 *      the channel's transmit mailbox (read by the vote-out hardware), frame it (LLR-HAL-HDLC-002,
 *      address 0xA0 + lane) into the UART transmit FIFO and return HAL_OK, or report
 *      BP_FLT_CCDL_TXFULL and return HAL_E_HW when the FIFO has no room for the whole frame.
 * @trace HLR-HAL-006, HLR-HAL-025, HLR-HAL-035
 */
hal_status_t hal_sitl_ccdl_send(void *ctx, uint8_t ch, const void *msg, uint16_t len)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st = HAL_E_PARAM;
    if ((msg != NULL) && (ch < HAL_CCDL_CHANNELS) && (len <= HAL_CCDL_MAX)) {
        hal_sitl_mailbox_t *m = &r->ccdl_tx[ch];
        uint8_t wire[BP_HDLC_WIRE_MAX];
        uint16_t n;
        uint16_t i;
        hal_sitl_bus_service(r);
        (void)memcpy(m->data, msg, len);
        m->len = len;
        m->count++;
        n = hdlc_encode((uint8_t)(BP_HDLC_ADDR_BASE + r->lane_id), ch, m->data, len, wire, (uint16_t)BP_HDLC_WIRE_MAX);
        if ((n == 0u) || (((uint32_t)r->hw.ccdl_tx.n + n) > BP_CCDL_FIFO)) {
            HAL_SITL_FAULT(&r->drv, &r->hw, BP_FLT_CCDL_TXFULL, BP_SEV_WARNING, BP_SRC_CCDL, ch);
            st = HAL_E_HW;
        } else {
            for (i = 0u; i < n; i++) {
                (void)hal_sitl_fifo_push(&r->hw.ccdl_tx, wire[i]);
            }
            st = HAL_OK;
        }
    }
    return st;
}

/**
 * @brief Latest CCDL message from a lane.
 *
 * @llr LLR-HAL-BUS-157 hal_sitl_ccdl_recv shall return HAL_E_PARAM for NULL pointers or a lane or
 *      channel out of range; otherwise service the receivers and return HAL_E_INVALID when the
 *      lane's channel mailbox is empty or larger than the buffer, and otherwise copy the latest
 *      message, give its length and return HAL_OK.
 * @trace HLR-HAL-006, HLR-HAL-025
 */
hal_status_t hal_sitl_ccdl_recv(void *ctx, uint8_t from, uint8_t ch, void *buf, uint16_t size, uint16_t *len)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st = HAL_E_PARAM;
    if ((buf != NULL) && (len != NULL) && (from < HAL_LANES) && (ch < HAL_CCDL_CHANNELS)) {
        const hal_sitl_mailbox_t *m = &r->ccdl_rx[from][ch];
        hal_sitl_bus_service(r);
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
 * @brief Access the FRAM.
 *
 * @llr LLR-HAL-BUS-158 fram_access shall return HAL_E_PARAM for a NULL buffer or a range outside
 *      the 8 KiB FRAM (reporting BP_FLT_NVM_RANGE for the range); otherwise transfer the bytes in
 *      transactions of at most 64 bytes (LLR-HAL-I2C-002, writes copied through a local buffer)
 *      and return HAL_E_HW when a transaction fails and HAL_OK otherwise; after a write it shall
 *      read back every page it touched and learn its CRC (LLR-HAL-BUS-139).
 * @trace HLR-HAL-007, HLR-HAL-029, HLR-HAL-035
 */
static hal_status_t fram_access(hal_sitl_io_t *r, uint32_t addr, uint8_t *rd, const uint8_t *wr, uint32_t len)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_status_t st = HAL_E_PARAM;
    if ((rd == NULL) && (wr == NULL)) {
        /* no buffer */
    } else if ((addr > BP_FRAM_SIZE) || (len > (BP_FRAM_SIZE - addr))) {
        HAL_SITL_FAULT(d, &r->hw, BP_FLT_NVM_RANGE, BP_SEV_WARNING, BP_SRC_I2C, addr);
    } else {
        uint8_t hdr[BP_FRAM_ADDR_BYTES];
        uint8_t chunk[BP_FRAM_CHUNK];
        hal_i2c_msg_t m[BP_I2C_MSG_MAX];
        uint32_t off = 0u;
        bool ok = true;
        hal_sitl_bus_service(r);
        while (ok && (off < len)) {
            uint16_t n = (uint16_t)(((len - off) < BP_FRAM_CHUNK) ? (len - off) : BP_FRAM_CHUNK);
            uint16_t mem = (uint16_t)(addr + off);
            if (rd != NULL) {
                i2c_fram_msgs(m, hdr, mem, &rd[off], n, true);
            } else {
                (void)memcpy(chunk, &wr[off], n);
                i2c_fram_msgs(m, hdr, mem, chunk, n, false);
            }
            ok = i2c_xfer(r, m, BP_I2C_MSG_MAX);
            off += n;
        }
        if ((wr != NULL) && (len > 0u)) {
            uint32_t p;
            for (p = addr / BP_FRAM_PAGE; p <= ((addr + len - 1u) / BP_FRAM_PAGE); p++) {
                d->page_known = (uint8_t)(d->page_known & (uint8_t)~(1u << p));
                (void)nvm_page_check(r, (uint8_t)p);
            }
        }
        st = ok ? HAL_OK : HAL_E_HW;
    }
    return st;
}

/**
 * @brief Note a write to the FRAM that did not pass through this driver.
 *
 * @llr LLR-HAL-BUS-163 hal_sitl_nvm_written shall forget the learned CRC of every NVM page that
 *      the bytes addr to addr + len - 1 touch (none for len 0 or addr outside the FRAM; the
 *      range clipped to the FRAM), so that the next check of such a page learns its CRC again
 *      (LLR-HAL-BUS-139) instead of reporting it corrupted.
 * @trace HLR-HAL-029, HLR-HAL-038
 */
void hal_sitl_nvm_written(hal_sitl_io_t *r, uint32_t addr, uint32_t len)
{
    hal_sitl_drv_t *d = &r->drv;
    if ((len > 0u) && (addr < BP_FRAM_SIZE)) {
        uint32_t last = ((len - 1u) < (BP_FRAM_SIZE - 1u - addr)) ? (addr + len - 1u) : (BP_FRAM_SIZE - 1u);
        uint32_t p;
        for (p = addr / BP_FRAM_PAGE; p <= (last / BP_FRAM_PAGE); p++) {
            d->page_known = (uint8_t)(d->page_known & (uint8_t)~(1u << p));
        }
    }
}

/**
 * @brief Read NVM.
 *
 * @llr LLR-HAL-BUS-159 hal_sitl_nvm_read shall read the bytes from the FRAM (LLR-HAL-BUS-158).
 * @trace HLR-HAL-007, HLR-HAL-029
 */
hal_status_t hal_sitl_nvm_read(void *ctx, uint32_t addr, void *buf, uint32_t len)
{
    return fram_access(regs(ctx), addr, (uint8_t *)buf, NULL, len);
}

/**
 * @brief Write NVM.
 *
 * @llr LLR-HAL-BUS-160 hal_sitl_nvm_write shall write the bytes to the FRAM (LLR-HAL-BUS-158).
 * @trace HLR-HAL-007, HLR-HAL-029
 */
hal_status_t hal_sitl_nvm_write(void *ctx, uint32_t addr, const void *buf, uint32_t len)
{
    return fram_access(regs(ctx), addr, NULL, (const uint8_t *)buf, len);
}

/**
 * @brief Analog and discrete wrap-around test (power-up BIT).
 *
 * @llr LLR-HAL-BUS-161 hal_sitl_bit_io shall return HAL_E_HW when I/O failure is injected, the
 *      power monitor's manufacturer ID is not 0x5449 or the temperature sensor's device ID is
 *      not 0x117 (each wrong ID reporting BP_FLT_I2C_ID), or the analogue-input frame is not
 *      good, and HAL_OK otherwise.
 * @trace HLR-HAL-003, HLR-HAL-028, HLR-HAL-035
 */
hal_status_t hal_sitl_bit_io(void *ctx)
{
    hal_sitl_io_t *r = regs(ctx);
    uint16_t id = 0u;
    bool ok;
    hal_sitl_bus_service(r);
    ok = !r->fail_io;
    if (!i2c_reg(r, BP_I2C_ADDR_INA226, BP_INA226_MFG, &id) || (id != BP_INA226_MFG_ID)) {
        HAL_SITL_FAULT(&r->drv, &r->hw, BP_FLT_I2C_ID, BP_SEV_FAULT, BP_SRC_I2C, BP_I2C_ADDR_INA226);
        ok = false;
    }
    if (!i2c_reg(r, BP_I2C_ADDR_TMP117, BP_TMP117_ID, &id) || ((id & BP_TMP117_ID_MASK) != BP_TMP117_DEV_ID)) {
        HAL_SITL_FAULT(&r->drv, &r->hw, BP_FLT_I2C_ID, BP_SEV_FAULT, BP_SRC_I2C, BP_I2C_ADDR_TMP117);
        ok = false;
    }
    if (!ain_sample(r)) {
        ok = false;
    }
    return ok ? HAL_OK : HAL_E_HW;
}

/**
 * @brief Drive the crew annunciators.
 *
 * @llr LLR-HAL-BUS-162 hal_sitl_annunc_write shall return HAL_E_PARAM for a NULL argument;
 *      otherwise copy the annunciator outputs to their register, set the MASTER WARNING and
 *      MASTER CAUTION discrete outputs and return HAL_OK.
 * @trace HLR-HAL-008, HLR-HAL-031
 */
hal_status_t hal_sitl_annunc_write(void *ctx, const hal_annunc_t *a)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st = HAL_E_PARAM;
    if (a != NULL) {
        uint8_t dout = (uint8_t)(r->hw.dout & (uint8_t)~(BP_DOUT_MW | BP_DOUT_MC));
        r->annunc = *a;
        if (a->master_warning) {
            dout = (uint8_t)(dout | BP_DOUT_MW);
        }
        if (a->master_caution) {
            dout = (uint8_t)(dout | BP_DOUT_MC);
        }
        r->hw.dout = dout;
        st = HAL_OK;
    }
    return st;
}
