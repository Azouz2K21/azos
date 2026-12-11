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
#include "hal_vision_params.h"
#include "mce_icd.h"
#include "spi.h"

/** One CBIT test: name, period and persistence. */
typedef struct {
    const azos_char *name; /**< Name. */
    azos_u32 period_us;    /**< Period, us. */
    azos_u8 persist;       /**< Consecutive failing (and passing) runs to declare (and clear). */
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
static azos_u16 flt_slot(azos_u16 code)
{
    return (azos_u16)((((azos_u32)code >> BP_FLT_GROUP_SHIFT) & BP_FLT_GROUP_MASK) * BP_FLT_GROUP_SLOTS +
                      ((azos_u32)code & BP_FLT_INDEX_MASK));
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
void hal_sitl_bus_fault(hal_sitl_drv_t *d, azos_u32 t_us, azos_u16 code, azos_u8 sev, azos_u8 src,
                        const azos_char *file, const azos_char *func, azos_u16 line, azos_u32 detail)
{
    azos_u16 s = flt_slot(code);
    if (d->flt_count[s] < AZOS_U16_MAX) {
        d->flt_count[s]++;
    }
    if ((d->flt_count[s] == 1u) || ((azos_u32)(t_us - d->flt_last_us[s]) >= BP_FLT_REPEAT_US)) {
        hal_sitl_fault_t *f = &d->log[d->log_head];
        f->t_us = t_us;
        f->code = code;
        f->sev = sev;
        f->src = src;
        f->file = file;
        f->func = func;
        f->line = line;
        f->detail = detail;
        d->log_head = (azos_u8)((d->log_head + 1u) % BP_FLT_LOG);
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
azos_u16 hal_sitl_fault_count(const hal_sitl_drv_t *d, azos_u16 code)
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
const azos_char *hal_sitl_cbit_name(azos_u8 id)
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
azos_u32 hal_sitl_cbit_period(azos_u8 id)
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
azos_bool hal_sitl_a429_rx_push(hal_sitl_hw_t *hw, azos_u8 ch, azos_u32 word, azos_u32 t_us)
{
    azos_bool ok = AZOS_FALSE;
    if (ch < BP_A429_RX_CH) {
        hal_sitl_a429_fifo_t *q = &hw->a429_rx[ch];
        if (q->n < BP_A429_FIFO) {
            azos_u8 at = (azos_u8)((q->head + q->n) % BP_A429_FIFO);
            q->w[at].word = word;
            q->w[at].t_us = t_us;
            q->n++;
            ok = AZOS_TRUE;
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
static azos_bool a429_rx_pop(hal_sitl_hw_t *hw, azos_u8 ch, hal_sitl_a429_word_t *out)
{
    hal_sitl_a429_fifo_t *q = &hw->a429_rx[ch];
    azos_bool ok = q->n > 0u;
    if (ok) {
        *out = q->w[q->head];
        q->head = (azos_u8)((q->head + 1u) % BP_A429_FIFO);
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
azos_bool hal_sitl_a429_tx_pop(hal_sitl_hw_t *hw, azos_u32 *word)
{
    azos_bool ok = hw->a429_tx_n > 0u;
    if (ok) {
        *word = hw->a429_tx[hw->a429_tx_head];
        hw->a429_tx_head = (azos_u8)((hw->a429_tx_head + 1u) % BP_A429_TX_FIFO);
        hw->a429_tx_n--;
    }
    return ok;
}

/**
 * @brief Put a frame into a CAN receive FIFO.
 *
 * @llr LLR-HAL-BUS-108 hal_sitl_can_rx_push shall append the frame and its time to the receive
 *      FIFO of the CAN controller of the bus given, or count an overrun of that controller and
 *      return false when it holds 64 frames; it shall return false for a bus not below
 *      BP_CAN_BUSES.
 * @trace HLR-HAL-022, HLR-HAL-060
 */
azos_bool hal_sitl_can_rx_push(hal_sitl_hw_t *hw, azos_u8 bus, const can_frame_t *f, azos_u32 t_us)
{
    azos_bool ok = AZOS_FALSE;
    if (bus < BP_CAN_BUSES) {
        hal_sitl_can_hw_t *c = &hw->can[bus];
        ok = c->rx_n < BP_CAN_RX_FIFO;
        if (ok) {
            azos_u8 at = (azos_u8)((c->rx_head + c->rx_n) % BP_CAN_RX_FIFO);
            c->rx[at].f = *f;
            c->rx[at].t_us = t_us;
            c->rx_n++;
        } else {
            c->rx_overruns++;
        }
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
azos_bool hal_sitl_fifo_push(hal_sitl_fifo_t *q, azos_u8 b)
{
    azos_bool ok = q->n < BP_CCDL_FIFO;
    if (ok) {
        q->b[(azos_u16)((q->head + q->n) % BP_CCDL_FIFO)] = b;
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
azos_bool hal_sitl_fifo_pop(hal_sitl_fifo_t *q, azos_u8 *b)
{
    azos_bool ok = q->n > 0u;
    if (ok) {
        *b = q->b[q->head];
        q->head = (azos_u16)((q->head + 1u) % BP_CCDL_FIFO);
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
static azos_u32 age(const hal_sitl_io_t *r, azos_u32 t_us)
{
    return (azos_u32)(r->hw.time_us - t_us);
}

/**
 * @brief Whether the start-up grace period of a timeout has passed.
 *
 * @llr LLR-HAL-BUS-113 started shall return true when more than the timeout has passed since
 *      the drivers were initialised.
 * @trace HLR-HAL-021, HLR-HAL-024
 */
static azos_bool started(const hal_sitl_io_t *r, azos_u32 tmo)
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
static azos_bool i2c_xfer(hal_sitl_io_t *r, hal_i2c_msg_t *m, azos_u8 n)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    azos_bool ok = AZOS_FALSE;
    azos_u8 k;
    for (k = 0u; (k <= BP_I2C_RETRIES) && !ok && (hw->i2c != NULL); k++) {
        ok = hw->i2c(hw->dev, m, n);
        if (!ok) {
            d->win.i2c++;
            HAL_FAULT_SITL(d, hw, BP_FLT_I2C_RETRY, BP_SEV_WARNING, BP_SRC_I2C, m[0].addr);
        }
    }
    if (!ok) {
        HAL_FAULT_SITL(d, hw, BP_FLT_I2C_NACK, BP_SEV_FAULT, BP_SRC_I2C, m[0].addr);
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
static azos_bool i2c_reg(hal_sitl_io_t *r, azos_u8 addr, azos_u8 reg, azos_u16 *val)
{
    hal_i2c_msg_t m[BP_I2C_MSG_MAX];
    azos_u8 ptr[1];
    azos_u8 data[BP_REG_BYTES] = { 0u, 0u };
    azos_bool ok;
    ptr[0] = reg;
    i2c_reg_read_msgs(m, addr, ptr, data);
    ok = i2c_xfer(r, m, BP_I2C_MSG_MAX);
    *val = (azos_u16)(((azos_u16)data[0] << BP_BITS_PER_BYTE) | (azos_u16)data[BP_BYTE1]);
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
static azos_bool ssm_bad(azos_u8 fmt, azos_u8 ssm)
{
    azos_bool bad;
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
static azos_bool ssm_ok(azos_u8 fmt, azos_u8 ssm)
{
    azos_bool ok;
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
static void a429_word_in(hal_sitl_io_t *r, azos_u8 ch, const hal_sitl_a429_word_t *in)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    azos_u8 label = a429_label(in->word);
    azos_u32 where = ((azos_u32)ch << BP_DETAIL_CH_SHIFT) | label;
    azos_u8 idx = bus_a429_find(ch, label);
    d->win.a429_words[ch]++;
    if (!a429_parity_ok(in->word)) {
        d->win.a429_parity[ch]++;
        HAL_FAULT_SITL(d, hw, BP_FLT_A429_PARITY, BP_SEV_WARNING, BP_SRC_A429, where);
    } else if (idx >= (azos_u8)BA_N) {
        HAL_FAULT_SITL(d, hw, BP_FLT_A429_LABEL, BP_SEV_WARNING, BP_SRC_A429, where);
    } else if ((bus_a429_defs[idx].sdi != 0u) &&
               (a429_sdi(in->word) != (azos_u8)(r->lane_id + BP_A429_SDI_BASE))) {
        HAL_FAULT_SITL(d, hw, BP_FLT_A429_SDI, BP_SEV_WARNING, BP_SRC_A429, where);
    } else {
        const bus_a429_def_t *def = &bus_a429_defs[idx];
        hal_sitl_label_t *s = &d->a429[idx];
        azos_u8 ssm = a429_ssm(in->word);
        azos_u8 dig[BP_A429_BCD_DIGITS];
        azos_bool keep = AZOS_TRUE;
        if (ssm_bad(def->fmt, ssm)) {
            d->win.a429_ssm[ch]++;
            if (!s->ssm_bad) {
                s->ssm_bad = AZOS_TRUE;
                HAL_FAULT_SITL(d, hw, BP_FLT_A429_SSM, BP_SEV_FAULT, BP_SRC_A429,
                               ((azos_u32)ssm << BP_DETAIL_SSM_SHIFT) | where);
            }
        } else {
            s->ssm_bad = AZOS_FALSE;
        }
        if ((def->fmt == BP_A429_FMT_BCD) && !a429_bcd_digits(in->word, def->sig, dig)) {
            keep = AZOS_FALSE;
            HAL_FAULT_SITL(d, hw, BP_FLT_A429_BCD, BP_SEV_WARNING, BP_SRC_A429, where);
        }
        if (keep) {
            s->word = in->word;
            s->t_us = in->t_us;
            s->seen = AZOS_TRUE;
            s->tmo = AZOS_FALSE;
            if (idx == (azos_u8)BA_MAINT) {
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
    azos_u8 ch;
    hal_sitl_a429_word_t in;
    for (ch = 0u; ch < BP_A429_RX_CH; ch++) {
        while (a429_rx_pop(hw, ch, &in)) {
            a429_word_in(r, ch, &in);
        }
        if (hw->a429_rx[ch].overruns != d->a429_ovr[ch]) {
            d->a429_ovr[ch] = hw->a429_rx[ch].overruns;
            HAL_FAULT_SITL(d, hw, BP_FLT_A429_OVERRUN, BP_SEV_WARNING, BP_SRC_A429, ch);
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
static azos_bool label_fresh(hal_sitl_io_t *r, azos_u8 idx)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_label_t *s = &d->a429[idx];
    azos_u32 tmo = bus_a429_timeout_us(idx);
    azos_bool fresh = s->seen && (age(r, s->t_us) <= tmo);
    if (!fresh && !s->tmo && started(r, tmo)) {
        s->tmo = AZOS_TRUE;
        HAL_FAULT_SITL(d, &r->hw, BP_FLT_A429_TIMEOUT, BP_SEV_FAULT, BP_SRC_A429,
                       ((azos_u32)bus_a429_defs[idx].ch << BP_DETAIL_CH_SHIFT) | bus_a429_defs[idx].label);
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
static azos_bool label_valid(hal_sitl_io_t *r, azos_u8 idx)
{
    azos_bool fresh = label_fresh(r, idx);
    return fresh && ssm_ok(bus_a429_defs[idx].fmt, a429_ssm(r->drv.a429[idx].word));
}

/**
 * @brief BNR value of a label's latest word.
 *
 * @llr LLR-HAL-BUS-122 label_value shall return the BNR value of the label's latest word.
 * @trace HLR-HAL-020
 */
static azos_f32 label_value(const hal_sitl_io_t *r, azos_u8 idx)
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
static azos_s32 pos_code(azos_u32 coarse, azos_u32 fine)
{
    azos_u32 hi = (azos_u32)a429_bnr_code(coarse, BP_POS_SIG) << BP_POS_FINE_BITS;
    azos_u32 lo = a429_field(fine, BP_POS_FINE_LSB, BP_POS_FINE_BITS);
    return (azos_s32)(hi | lo);
}

/* ---- CAN ------------------------------------------------------------------------------------ */

/**
 * @brief Count a rejected frame of a received message.
 *
 * @llr LLR-HAL-BUS-170 reject shall add one to the message's count of frames rejected in a row,
 *      saturating at 255.
 * @trace HLR-HAL-062
 */
static void reject(hal_sitl_canmsg_t *m)
{
    if (m->rejects < BP_COUNT_MAX) {
        m->rejects++;
    }
}

/**
 * @brief 32-bit value of the serialised route.
 *
 * @llr LLR-HAL-BUS-171 route_u32 shall return the four bytes at the offset, least significant
 *      first.
 * @trace HLR-HAL-065
 */
static azos_u32 route_u32(const azos_u8 *b, azos_u16 at)
{
    azos_u32 v = 0u;
    azos_u8 k;
    for (k = 0u; k < BP_U32_BYTES; k++) {
        v |= (azos_u32)b[at + k] << (BP_BITS_PER_BYTE * k);
    }
    return v;
}

/**
 * @brief Signed 32-bit value of the serialised route.
 *
 * @llr LLR-HAL-BUS-172 route_s32 shall return the two's-complement value of route_u32 at the
 *      offset.
 * @trace HLR-HAL-065
 */
static azos_s32 route_s32(const azos_u8 *b, azos_u16 at)
{
    azos_u32 u = route_u32(b, at);
    azos_s32 s;
    if (u <= (azos_u32)AZOS_S32_MAX) {
        s = (azos_s32)u;
    } else {
        s = -(azos_s32)(~u) - 1;
    }
    return s;
}

/**
 * @brief 16-bit value of the serialised route.
 *
 * @llr LLR-HAL-BUS-250 route_u16 shall return the two bytes at the offset, least significant
 *      first.
 * @trace HLR-HAL-065
 */
static azos_u16 route_u16(const azos_u8 *b, azos_u16 at)
{
    return (azos_u16)((azos_u16)b[at] | (azos_u16)((azos_u16)b[at + 1u] << BP_BITS_PER_BYTE));
}

/**
 * @brief Route of a complete serialised route.
 *
 * @llr LLR-HAL-BUS-173 route_decode shall give the route identity, waypoint count, reference
 *      point (latitude, longitude, elevation), each waypoint (latitude, longitude, altitude,
 *      minimum safe altitude, speed, type) and the CRC in the order of the route serialisation
 *      (bus_params.h), with the pad bytes and unused waypoints zero.
 * @trace HLR-HAL-065
 */
static void route_decode(hal_sitl_route_rx_t *q)
{
    hal_route_t *rt = &q->route;
    azos_u16 at = BP_ROUTE_HDR_BYTES;
    azos_u8 i;
    (void)memset(rt, 0, sizeof(*rt));
    rt->id = route_u32(q->buf, 0u);
    rt->n = q->buf[BP_ROUTE_N_BYTE];
    rt->ref.lat = route_s32(q->buf, BP_ROUTE_REF_BYTE);
    rt->ref.lon = route_s32(q->buf, (azos_u16)(BP_ROUTE_REF_BYTE + BP_U32_BYTES));
    rt->ref_elev_cm = route_s32(q->buf, BP_ROUTE_ELEV_BYTE);
    for (i = 0u; (i < rt->n) && (i < HAL_ROUTE_MAX); i++) {
        hal_wpt_t *w = &rt->wpt[i];
        w->pos.lat = route_s32(q->buf, at);
        at = (azos_u16)(at + BP_U32_BYTES);
        w->pos.lon = route_s32(q->buf, at);
        at = (azos_u16)(at + BP_U32_BYTES);
        w->alt_cm = route_s32(q->buf, at);
        at = (azos_u16)(at + BP_U32_BYTES);
        w->msa_cm = route_s32(q->buf, at);
        at = (azos_u16)(at + BP_U32_BYTES);
        w->spd_cms = route_u16(q->buf, at);
        at = (azos_u16)(at + BP_U16_BYTES);
        w->type = q->buf[at];
        at++;
    }
    rt->crc = route_u32(q->buf, at);
}

/**
 * @brief Take one accepted route segment.
 *
 * @llr LLR-HAL-BUS-174 route_segment shall forget the route when the segment's valid flag is
 *      clear (the loader holds none); otherwise a segment other than the one expected shall
 *      restart the assembly, reporting BP_FLT_CAN_ROUTE when one was in progress; the expected
 *      segment (segment 0 after a restart) shall be stored at 5 x its index; segment 0 shall
 *      give the serialised length from its waypoint count, and a count above HAL_ROUTE_MAX shall
 *      report BP_FLT_CAN_ROUTE_LEN and restart the assembly; when the stored segments cover the
 *      length the route shall be decoded (LLR-HAL-BUS-173), kept as the latest route and the
 *      assembly restarted.
 * @trace HLR-HAL-065
 */
static void route_segment(hal_sitl_io_t *r, const azos_u8 *data)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_route_rx_t *q = &d->route;
    azos_u8 seg = data[BP_ROUTE_SEG_BYTE];
    if ((data[BP_E2E_CTR_BYTE] & BP_F_VALID) == 0u) {
        q->have = AZOS_FALSE;
        q->next = 0u;
        q->len = 0u;
    } else {
        if (seg != q->next) {
            if (q->next != 0u) {
                HAL_FAULT_SITL(d, &r->hw, BP_FLT_CAN_ROUTE, BP_SEV_WARNING, BP_SRC_CAN,
                               ((azos_u32)seg << BP_DETAIL_CH_SHIFT) | q->next);
            }
            q->next = 0u;
            q->len = 0u;
        }
        if (seg == q->next) {
            azos_u16 at = (azos_u16)((azos_u16)seg * BP_ROUTE_SEG_LEN);
            azos_u8 k;
            for (k = 0u; (k < BP_ROUTE_SEG_LEN) && ((at + k) < BP_ROUTE_BYTES_MAX); k++) {
                q->buf[at + k] = data[BP_ROUTE_DATA_BYTE + k];
            }
            q->next++;
            if (seg == 0u) {
                azos_u8 n = q->buf[BP_ROUTE_N_BYTE];
                if (n > HAL_ROUTE_MAX) {
                    HAL_FAULT_SITL(d, &r->hw, BP_FLT_CAN_ROUTE_LEN, BP_SEV_WARNING, BP_SRC_CAN, n);
                    q->next = 0u;
                } else {
                    q->len = (azos_u16)(BP_ROUTE_HDR_BYTES + ((azos_u16)n * BP_ROUTE_WPT_BYTES) + BP_ROUTE_CRC_BYTES);
                }
            }
            if ((q->len > 0u) && (((azos_u16)q->next * BP_ROUTE_SEG_LEN) >= q->len)) {
                route_decode(q);
                q->have = AZOS_TRUE;
                q->next = 0u;
                q->len = 0u;
            }
        }
    }
}

/**
 * @brief Report a refused obstacle list.
 *
 * @llr LLR-HAL-BUS-185 obst_refuse shall forget the obstacle list (the read returns HAL_E_INVALID
 *      until a list is accepted), keep the result, and report BP_FLT_CAN_OBST_LEN (detail the
 *      count) for OBST_ICD_E_COUNT, BP_FLT_CAN_OBST_CRC (detail the upload number) for
 *      OBST_ICD_E_CRC and BP_FLT_CAN_OBST_VALUE (detail obstacle index << 8 | result) for any
 *      other result.
 * @trace HLR-HAL-068, HLR-HAL-069, HLR-HAL-035
 */
static void obst_refuse(hal_sitl_io_t *r, obst_icd_result_t res, azos_u8 bad)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_obst_rx_t *q = &d->obst;
    q->have = AZOS_FALSE;
    q->refused = (azos_u8)res;
    if (res == OBST_ICD_E_COUNT) {
        HAL_FAULT_SITL(d, &r->hw, BP_FLT_CAN_OBST_LEN, BP_SEV_FAULT, BP_SRC_CAN, bad);
    } else if (res == OBST_ICD_E_CRC) {
        HAL_FAULT_SITL(d, &r->hw, BP_FLT_CAN_OBST_CRC, BP_SEV_FAULT, BP_SRC_CAN, q->cand.id);
    } else {
        HAL_FAULT_SITL(d, &r->hw, BP_FLT_CAN_OBST_VALUE, BP_SEV_FAULT, BP_SRC_CAN,
                       ((azos_u32)bad << BP_DETAIL_CH_SHIFT) | (azos_u32)res);
    }
}

/**
 * @brief Take one accepted obstacle segment.
 *
 * @llr LLR-HAL-BUS-186 obst_segment shall forget the obstacle list when the segment's valid flag
 *      is clear (the loader holds none); otherwise a segment other than the one expected shall
 *      restart the assembly, reporting BP_FLT_CAN_OBST when one was in progress; the expected
 *      segment (segment 0 after a restart) shall be stored at 5 x its index; segment 0 shall give
 *      the serialised length from its count (obst_icd_len), and a count above HAL_OBST_MAX shall
 *      refuse the list (obst_refuse, OBST_ICD_E_COUNT) and restart the assembly; when the stored
 *      segments cover the length the list shall be decoded and checked (obst_icd_decode) and
 *      either kept as the latest list (the refusal cleared) or refused (obst_refuse), and the
 *      assembly restarted.
 * @trace HLR-HAL-068, HLR-HAL-069
 */
static void obst_segment(hal_sitl_io_t *r, const azos_u8 *data)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_obst_rx_t *q = &d->obst;
    azos_u8 seg = data[BP_ROUTE_SEG_BYTE];
    if ((data[BP_E2E_CTR_BYTE] & BP_F_VALID) == 0u) {
        q->have = AZOS_FALSE;
        q->next = 0u;
        q->len = 0u;
    } else {
        if (seg != q->next) {
            if (q->next != 0u) {
                HAL_FAULT_SITL(d, &r->hw, BP_FLT_CAN_OBST, BP_SEV_WARNING, BP_SRC_CAN,
                               ((azos_u32)seg << BP_DETAIL_CH_SHIFT) | q->next);
            }
            q->next = 0u;
            q->len = 0u;
        }
        if (seg == q->next) {
            azos_u16 at = (azos_u16)((azos_u16)seg * BP_ROUTE_SEG_LEN);
            azos_u8 k;
            for (k = 0u; (k < BP_ROUTE_SEG_LEN) && ((at + k) < BP_OBST_BYTES_MAX); k++) {
                q->buf[at + k] = data[BP_ROUTE_DATA_BYTE + k];
            }
            q->next++;
            if (seg == 0u) {
                azos_u8 n = q->buf[BP_OBST_N_BYTE];
                if (n > HAL_OBST_MAX) {
                    obst_refuse(r, OBST_ICD_E_COUNT, n);
                    q->next = 0u;
                } else {
                    q->len = obst_icd_len(n);
                }
            }
            if ((q->len > 0u) && (((azos_u16)q->next * BP_ROUTE_SEG_LEN) >= q->len)) {
                azos_u8 bad = 0u;
                obst_icd_result_t res = obst_icd_decode(q->buf, q->len, &q->cand, &bad);
                if (res == OBST_ICD_OK) {
                    q->list = q->cand;
                    q->have = AZOS_TRUE;
                    q->refused = (azos_u8)OBST_ICD_OK;
                } else {
                    obst_refuse(r, res, bad);
                }
                q->next = 0u;
                q->len = 0u;
            }
        }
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
 *      shall become the message's latest payload, count one accepted payload and clear the
 *      rejected count, a route segment shall go to route_segment and an obstacle segment to
 *      obst_segment. A frame received on the other bus than its catalogue entry shall be reported
 *      as BP_FLT_CAN_ID, and a frame rejected for its RCI, length or end-to-end check shall count
 *      one rejected frame (reject).
 * @trace HLR-HAL-022, HLR-HAL-023, HLR-HAL-024, HLR-HAL-035
 */
static void can_frame_in(hal_sitl_io_t *r, azos_u8 bus, const hal_sitl_can_rx_t *in)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    const can_frame_t *f = &in->f;
    azos_u8 def = 0u;
    azos_u8 inst = 0u;
    d->win.can_bits[bus] += can_frame_bits(f);
    if ((f->ext == 0u) || !bus_can_lookup(f->id, &def, &inst) || (bus_can_defs[def].rx == 0u) ||
        (bus_can_defs[def].bus != bus)) {
        HAL_FAULT_SITL(d, hw, BP_FLT_CAN_ID, BP_SEV_WARNING, BP_SRC_CAN, (f->id >> BP_A825_DOC_SHIFT) & AZOS_U16_MAX);
    } else {
        azos_u8 idx = (azos_u8)(bus_can_defs[def].first + inst);
        hal_sitl_canmsg_t *m = &d->can[idx];
        if ((azos_u8)(f->id & BP_A825_RCI_MASK) != r->lane_id) {
            reject(m);
            HAL_FAULT_SITL(d, hw, BP_FLT_CAN_RCI, BP_SEV_WARNING, BP_SRC_CAN, idx);
        } else if (f->dlc != bus_can_defs[def].dlc) {
            reject(m);
            HAL_FAULT_SITL(d, hw, BP_FLT_CAN_DLC, BP_SEV_WARNING, BP_SRC_CAN,
                           ((azos_u32)idx << BP_DETAIL_CH_SHIFT) | f->dlc);
        } else {
            e2e_status_t st = e2e_check(&m->e2e, bus_can_data_id(def, inst, r->lane_id), f->data, f->dlc,
                                        BP_E2E_MAX_DELTA);
            if (st == E2E_WRONG_CRC) {
                d->win.can_e2e[bus]++;
                reject(m);
                HAL_FAULT_SITL(d, hw, BP_FLT_CAN_E2E_CRC, BP_SEV_WARNING, BP_SRC_CAN, idx);
            } else if (st == E2E_REPEATED) {
                d->win.can_e2e[bus]++;
                reject(m);
                HAL_FAULT_SITL(d, hw, BP_FLT_CAN_E2E_REP, BP_SEV_WARNING, BP_SRC_CAN, idx);
            } else if (st == E2E_WRONG_SEQ) {
                d->win.can_e2e[bus]++;
                reject(m);
                HAL_FAULT_SITL(d, hw, BP_FLT_CAN_E2E_SEQ, BP_SEV_WARNING, BP_SRC_CAN, idx);
            } else if (st == E2E_OK_SOME_LOST) {
                HAL_FAULT_SITL(d, hw, BP_FLT_CAN_E2E_LOST, BP_SEV_INFO, BP_SRC_CAN, idx);
            } else {
                /* E2E_OK or E2E_INITIAL */
            }
            if (e2e_accept(st)) {
                (void)memcpy(m->data, f->data, BP_CAN_DATA_MAX);
                m->t_us = in->t_us;
                m->seen = AZOS_TRUE;
                m->tmo = AZOS_FALSE;
                m->count++;
                m->rejects = 0u;
                if (def == (azos_u8)BC_ROUTE) {
                    route_segment(r, f->data);
                } else if (def == (azos_u8)BC_OBST) {
                    obst_segment(r, f->data);
                } else {
                    /* a data message: read by its HAL operation */
                }
            }
        }
    }
}

/**
 * @brief Drain the CAN receive FIFO and watch the controller state.
 *
 * @llr LLR-HAL-BUS-126 can_drain shall, for each of the CAN controllers (BP_CAN_BUSES), pass every frame
 *      waiting in its receive FIFO, oldest first, to can_frame_in with the bus index; it shall report BP_FLT_CAN_OVERRUN when the overrun count has
 *      grown, BP_FLT_CAN_BUSERR when the bus error count has grown, BP_FLT_CAN_BUSOFF once when the controller enters bus-off and BP_FLT_CAN_PASSIVE
 *      once when an error counter reaches 128 without bus-off (each re-armed when the condition
 *      ends), each detail carrying the bus index in bits 16-23.
 * @trace HLR-HAL-022, HLR-HAL-035, HLR-HAL-060
 */
static void can_drain(hal_sitl_io_t *r)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    azos_u8 b;
    for (b = 0u; b < BP_CAN_BUSES; b++) {
        hal_sitl_can_hw_t *c = &hw->can[b];
        hal_sitl_candrv_t *k = &d->cand[b];
        azos_u32 tag = (azos_u32)b << BP_DETAIL_BUS_SHIFT;
        azos_bool passive;
        while (c->rx_n > 0u) {
            hal_sitl_can_rx_t in = c->rx[c->rx_head];
            c->rx_head = (azos_u8)((c->rx_head + 1u) % BP_CAN_RX_FIFO);
            c->rx_n--;
            can_frame_in(r, b, &in);
        }
        if (c->rx_overruns != k->ovr) {
            HAL_FAULT_SITL(d, hw, BP_FLT_CAN_OVERRUN, BP_SEV_WARNING, BP_SRC_CAN, tag | (c->rx_overruns - k->ovr));
            k->ovr = c->rx_overruns;
        }
        if (c->bus_errors != k->berr) {
            HAL_FAULT_SITL(d, hw, BP_FLT_CAN_BUSERR, BP_SEV_WARNING, BP_SRC_CAN, tag | (c->bus_errors - k->berr));
            k->berr = c->bus_errors;
        }
        if (c->bus_off && !k->busoff) {
            HAL_FAULT_SITL(d, hw, BP_FLT_CAN_BUSOFF, BP_SEV_FAULT, BP_SRC_CAN, tag | c->tec);
        }
        k->busoff = c->bus_off;
        passive = !c->bus_off && ((c->tec >= BP_CAN_ERR_PASSIVE) || (c->rec >= BP_CAN_ERR_PASSIVE));
        if (passive && !k->passive) {
            HAL_FAULT_SITL(d, hw, BP_FLT_CAN_PASSIVE, BP_SEV_WARNING, BP_SRC_CAN,
                           tag | ((azos_u32)(c->tec & BP_BYTE_MASK) << BP_BITS_PER_BYTE) | (c->rec & BP_BYTE_MASK));
        }
        k->passive = passive;
    }
}

/**
 * @brief Whether a received CAN message is fresh.
 *
 * @llr LLR-HAL-BUS-127 can_fresh shall return true when a payload of the message was accepted
 *      within three transmit intervals; otherwise, after the start-up grace, it shall report
 *      BP_FLT_CAN_TIMEOUT once until a payload is accepted, and return false.
 * @trace HLR-HAL-024, HLR-HAL-035
 */
static azos_bool can_fresh(hal_sitl_io_t *r, azos_u8 def, azos_u8 inst)
{
    hal_sitl_drv_t *d = &r->drv;
    azos_u8 idx = (azos_u8)(bus_can_defs[def].first + inst);
    hal_sitl_canmsg_t *m = &d->can[idx];
    azos_u32 tmo = bus_can_timeout_us(def);
    azos_bool fresh = m->seen && (age(r, m->t_us) <= tmo);
    if (!fresh && !m->tmo && started(r, tmo)) {
        m->tmo = AZOS_TRUE;
        HAL_FAULT_SITL(d, &r->hw, BP_FLT_CAN_TIMEOUT, BP_SEV_FAULT, BP_SRC_CAN, idx);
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
static azos_bool can_valid(hal_sitl_io_t *r, azos_u8 def, azos_u8 inst, azos_u8 flag)
{
    hal_sitl_drv_t *d = &r->drv;
    azos_u8 idx = (azos_u8)(bus_can_defs[def].first + inst);
    hal_sitl_canmsg_t *m = &d->can[idx];
    azos_bool ok = can_fresh(r, def, inst);
    if (ok) {
        if ((m->data[BP_E2E_CTR_BYTE] & flag) == 0u) {
            ok = AZOS_FALSE;
            if (!m->invalid) {
                m->invalid = AZOS_TRUE;
                HAL_FAULT_SITL(d, &r->hw, BP_FLT_CAN_STATUS, BP_SEV_FAULT, BP_SRC_CAN, idx);
            }
        } else {
            m->invalid = AZOS_FALSE;
        }
    }
    return ok;
}

/**
 * @brief Queue a command payload.
 *
 * @llr LLR-HAL-BUS-129 can_queue shall protect the payload of the message instance with
 *      e2e_protect and add the frame with the identifier of LLR-HAL-BUS-005 to the transmit queue
 *      of the controller of the message's bus; while that controller is bus-off the frame shall
 *      not be queued, and with a full queue it shall report BP_FLT_CAN_TXFULL.
 * @trace HLR-HAL-022, HLR-HAL-023, HLR-HAL-030, HLR-HAL-035, HLR-HAL-060
 */
static void can_queue(hal_sitl_io_t *r, azos_u8 def, azos_u8 inst, const azos_u8 data[BP_CAN_DATA_MAX])
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    azos_u8 idx = (azos_u8)(bus_can_defs[def].first + inst);
    azos_u8 bus = bus_can_defs[def].bus;
    hal_sitl_can_hw_t *c = &hw->can[bus];
    can_frame_t f;
    f.id = bus_can_id(def, inst, r->lane_id);
    f.ext = 1u;
    f.dlc = bus_can_defs[def].dlc;
    (void)memcpy(f.data, data, BP_CAN_DATA_MAX);
    e2e_protect(&d->can_tx[idx], bus_can_data_id(def, inst, r->lane_id), f.data, f.dlc);
    if (!c->bus_off) {
        if (c->tx_n < BP_CAN_TX_QUEUE) {
            c->tx[c->tx_n] = f;
            c->tx_n++;
            d->cand[bus].last = f;
            d->cand[bus].queued++;
        } else {
            HAL_FAULT_SITL(d, hw, BP_FLT_CAN_TXFULL, BP_SEV_WARNING, BP_SRC_CAN, idx);
        }
    }
}

/**
 * @brief Queue a command frame from field values.
 *
 * @llr LLR-HAL-BUS-175 can_send shall build the payload of the message instance (LLR-HAL-BUS-010)
 *      with the values and flags given and queue it (LLR-HAL-BUS-129).
 * @trace HLR-HAL-022, HLR-HAL-030
 */
static void can_send(hal_sitl_io_t *r, azos_u8 def, azos_u8 inst, const azos_f32 *v, azos_u8 flags)
{
    azos_u8 data[BP_CAN_DATA_MAX];
    bus_can_pack(def, v, flags, data);
    can_queue(r, def, inst, data);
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
static void ccdl_event(hal_sitl_io_t *r, azos_u8 from, hdlc_event_t ev)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    const hdlc_rx_t *s = &d->ccdl[from];
    if (ev == HDLC_FRAME) {
        azos_u8 addr = s->buf[BP_HDLC_IDX_ADDR];
        azos_u8 ch = s->buf[BP_HDLC_IDX_CH];
        azos_u16 n = (azos_u16)(s->len - BP_HDLC_HDR);
        if (addr != (azos_u8)(BP_HDLC_ADDR_BASE + from)) {
            HAL_FAULT_SITL(d, hw, BP_FLT_CCDL_ADDR, BP_SEV_WARNING, BP_SRC_CCDL,
                           ((azos_u32)from << BP_DETAIL_CH_SHIFT) | addr);
        } else if ((s->buf[BP_HDLC_IDX_CTRL] != BP_HDLC_CTRL_UI) || (ch >= HAL_CCDL_CHANNELS) || (n > HAL_CCDL_MAX)) {
            HAL_FAULT_SITL(d, hw, BP_FLT_CCDL_FORMAT, BP_SEV_WARNING, BP_SRC_CCDL, from);
        } else {
            hal_sitl_mailbox_t *m = &r->ccdl_rx[from][ch];
            (void)memcpy(m->data, &s->buf[BP_HDLC_HDR], n);
            m->len = n;
            m->count++;
        }
    } else if (ev == HDLC_FCS_ERR) {
        d->win.ccdl[from]++;
        HAL_FAULT_SITL(d, hw, BP_FLT_CCDL_FCS, BP_SEV_WARNING, BP_SRC_CCDL, from);
    } else if ((ev == HDLC_ABORT) || (ev == HDLC_TOO_LONG)) {
        d->win.ccdl[from]++;
        HAL_FAULT_SITL(d, hw, BP_FLT_CCDL_ABORT, BP_SEV_WARNING, BP_SRC_CCDL, from);
    } else if (ev == HDLC_SHORT) {
        d->win.ccdl[from]++;
        HAL_FAULT_SITL(d, hw, BP_FLT_CCDL_SHORT, BP_SEV_WARNING, BP_SRC_CCDL, from);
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
    azos_u8 j;
    azos_u8 b = 0u;
    for (j = 0u; j < HAL_LANES; j++) {
        if (j != r->lane_id) {
            while (hal_sitl_fifo_pop(&hw->ccdl_rx[j], &b)) {
                ccdl_event(r, j, hdlc_rx_byte(&d->ccdl[j], b));
            }
            if (hw->ccdl_rx[j].overruns != d->ccdl_ovr[j]) {
                d->ccdl_ovr[j] = hw->ccdl_rx[j].overruns;
                HAL_FAULT_SITL(d, hw, BP_FLT_CCDL_RXOVR, BP_SEV_WARNING, BP_SRC_CCDL, j);
            }
        }
    }
}

/* ---- Vision computer link ------------------------------------------------------------------ */

/**
 * @brief Drain the receive FIFO of the vision computer's link.
 *
 * @llr LLR-HAL-BUS-300 vis_drain shall pass every byte waiting in the vision link's receive FIFO
 *      through its deframer (LLR-HAL-HDLC-005); a good frame of address HAL_VIS_LINK_ADDR, control
 *      0x03 and channel HAL_VIS_LINK_CH whose information field is at most HAL_CCDL_MAX bytes
 *      shall be copied into the vision mailbox and counted; any other frame end (another address,
 *      control or channel, too long, a wrong FCS, an abort, a short frame) shall be counted as
 *      refused. The lanes judge the link by the reports (HLR-FCS-301), so no bus fault is raised.
 * @trace HLR-HAL-102
 */
static void vis_drain(hal_sitl_io_t *r)
{
    hal_sitl_drv_t *d = &r->drv;
    azos_u8 b = 0u;
    while (hal_sitl_fifo_pop(&r->hw.vis_rx, &b)) {
        hdlc_event_t ev = hdlc_rx_byte(&d->vis, b);
        if (ev == HDLC_FRAME) {
            const hdlc_rx_t *s = &d->vis;
            azos_u16 n = (azos_u16)(s->len - BP_HDLC_HDR);
            if ((s->buf[BP_HDLC_IDX_ADDR] == (azos_u8)HAL_VIS_LINK_ADDR) && (s->buf[BP_HDLC_IDX_CTRL] == BP_HDLC_CTRL_UI) &&
                (s->buf[BP_HDLC_IDX_CH] == (azos_u8)HAL_VIS_LINK_CH) && (n <= HAL_CCDL_MAX)) {
                (void)memcpy(r->vis_rx.data, &s->buf[BP_HDLC_HDR], n);
                r->vis_rx.len = n;
                r->vis_rx.count++;
            } else {
                r->vis_bad++;
            }
        } else if (ev != HDLC_NONE) {
            r->vis_bad++;
        } else {
            /* frame in progress */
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
static azos_bool ain_sample(hal_sitl_io_t *r)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    if (!d->ain_done || (d->ain_us != hw->time_us)) {
        azos_u8 tx[BP_ADS_LEN];
        azos_u8 rx[BP_ADS_LEN];
        ads_frame_t f;
        azos_u8 i;
        d->ain_done = AZOS_TRUE;
        d->ain_us = hw->time_us;
        d->ain_ok = AZOS_FALSE;
        (void)memset(tx, 0, sizeof(tx));
        (void)memset(rx, 0, sizeof(rx));
        if ((hw->spi == NULL) || !hw->spi(hw->dev, BP_SPI_CS_AIN, tx, rx, BP_ADS_LEN)) {
            d->win.ain++;
            HAL_FAULT_SITL(d, hw, BP_FLT_AIN_XFER, BP_SEV_FAULT, BP_SRC_SPI, 0u);
        } else if (!ads_frame_decode(rx, &f)) {
            d->win.ain++;
            HAL_FAULT_SITL(d, hw, BP_FLT_AIN_CRC, BP_SEV_WARNING, BP_SRC_SPI, spi_get_u16(&rx[BP_ADS_CRC_AT]));
        } else if (((f.status & BP_ADS_DRDY) != BP_ADS_DRDY) || ((f.status & BP_ADS_CRC_ERR) != 0u)) {
            d->win.ain++;
            HAL_FAULT_SITL(d, hw, BP_FLT_AIN_STATUS, BP_SEV_WARNING, BP_SRC_SPI, f.status);
        } else {
            for (i = 0u; i < BP_ADS_CH; i++) {
                d->ain_v[i] = ads_volts(f.ch[i]);
            }
            d->ain_ok = AZOS_TRUE;
        }
    }
    return d->ain_ok;
}

/**
 * @brief Read the magnetometer.
 *
 * @llr LLR-HAL-BUS-133 mag_poll shall, every 10 ms, read a 15-byte frame from the magnetometer
 *      (chip select 2, command 0xA4) and store the field (nT), temperature and time of the frame
 *      when the CRC matches and STATUS shows no overflow or self-test failure; a failed transfer or wrong CRC shall be
 *      counted in the CBIT window and report BP_FLT_MAG_XFER or BP_FLT_MAG_CRC, and a bad STATUS
 *      shall report BP_FLT_MAG_STATUS once until it clears.
 * @trace HLR-HAL-026, HLR-HAL-035, HLR-HAL-039
 */
static void mag_poll(hal_sitl_io_t *r)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    if (age(r, d->mag_us) >= BP_MAG_PERIOD_US) {
        azos_u8 tx[BP_MAG_LEN];
        azos_u8 rx[BP_MAG_LEN];
        mag_frame_t m;
        d->mag_us = hw->time_us;
        (void)memset(tx, 0, sizeof(tx));
        (void)memset(rx, 0, sizeof(rx));
        tx[0] = BP_MAG_CMD_READ;
        if ((hw->spi == NULL) || !hw->spi(hw->dev, BP_SPI_CS_MAG, tx, rx, BP_MAG_LEN)) {
            d->win.mag++;
            HAL_FAULT_SITL(d, hw, BP_FLT_MAG_XFER, BP_SEV_FAULT, BP_SRC_SPI, 0u);
        } else if (!mag_frame_decode(rx, &m)) {
            d->win.mag++;
            HAL_FAULT_SITL(d, hw, BP_FLT_MAG_CRC, BP_SEV_WARNING, BP_SRC_SPI, spi_get_u16(&rx[BP_MAG_CRC]));
        } else if ((m.status & (BP_MAG_ST_OVF | BP_MAG_ST_FAIL)) != 0u) {
            if (!d->mag_bad) {
                d->mag_bad = AZOS_TRUE;
                HAL_FAULT_SITL(d, hw, BP_FLT_MAG_STATUS, BP_SEV_FAULT, BP_SRC_SPI, m.status);
            }
        } else {
            azos_u8 i;
            d->mag_bad = AZOS_FALSE;
            for (i = 0u; i < BP_ADIS_AXES; i++) {
                d->mag_nt[i] = (azos_f32)m.xyz[i] * BP_MAG_LSB_NT;
            }
            d->mag_temp_c = (azos_f32)m.temp * BP_MAG_TEMP_LSB_C;
            d->mag_ok_us = hw->time_us;
            d->mag_have = AZOS_TRUE;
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
static azos_bool cb_run(hal_sitl_io_t *r, azos_u8 id, azos_u8 level, azos_u32 detail)
{
    hal_sitl_cbit_t *c = &r->drv.cbit[id];
    azos_bool declare = AZOS_FALSE;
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
            declare = AZOS_TRUE;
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
static azos_bool cb_due(const hal_sitl_io_t *r, azos_u8 id)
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
 *      when the last maintenance word sent has not been received back unchanged, or, after the
 *      start-up grace, when no maintenance word has been received back within three transmit
 *      intervals; window counts shall restart after each run.
 * @trace HLR-HAL-036, HLR-HAL-037
 */
static void cbit_a429(hal_sitl_io_t *r)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    azos_u8 ch;
    azos_u8 i;
    if (cb_due(r, BP_CB_A429_PARITY)) {
        azos_u32 worst = 0u;
        azos_u8 lvl = BP_CB_LEVEL_PASS;
        for (ch = 0u; ch < BP_A429_RX_CH; ch++) {
            azos_u32 e = d->win.a429_parity[ch];
            if ((e >= BP_CB_PARITY_MIN) && (((azos_u64)e * BP_PPM) > ((azos_u64)d->win.a429_words[ch] * BP_CB_PARITY_PPM))) {
                lvl = BP_CB_LEVEL_FAIL;
                worst = ((azos_u32)ch << BP_CB_DETAIL_SHIFT) | e;
            }
            d->win.a429_parity[ch] = 0u;
            d->win.a429_words[ch] = 0u;
        }
        if (cb_run(r, BP_CB_A429_PARITY, lvl, worst)) {
            HAL_FAULT_SITL(d, hw, BP_FLT_CB_A429_PARITY, BP_SEV_FAULT, BP_SRC_CBIT, worst);
        }
    }
    if (cb_due(r, BP_CB_A429_SSM)) {
        azos_u32 worst = 0u;
        azos_u8 lvl = BP_CB_LEVEL_PASS;
        for (ch = 0u; ch < BP_A429_RX_CH; ch++) {
            if (d->win.a429_ssm[ch] > BP_CB_SSM_MAX) {
                lvl = BP_CB_LEVEL_FAIL;
                worst = ((azos_u32)ch << BP_CB_DETAIL_SHIFT) | d->win.a429_ssm[ch];
            }
            d->win.a429_ssm[ch] = 0u;
        }
        if (cb_run(r, BP_CB_A429_SSM, lvl, worst)) {
            HAL_FAULT_SITL(d, hw, BP_FLT_CB_A429_SSM, BP_SEV_FAULT, BP_SRC_CBIT, worst);
        }
    }
    if (cb_due(r, BP_CB_A429_REFRESH)) {
        azos_u32 where = 0u;
        azos_u8 lvl = BP_CB_LEVEL_PASS;
        for (i = 0u; i < (azos_u8)BA_MAINT; i++) {
            const hal_sitl_label_t *s = &d->a429[i];
            azos_u32 tmo = bus_a429_timeout_us(i);
            if (started(r, tmo) && (!s->seen || (age(r, s->t_us) > tmo))) {
                lvl = BP_CB_LEVEL_FAIL;
                where = ((azos_u32)bus_a429_defs[i].ch << BP_DETAIL_CH_SHIFT) | bus_a429_defs[i].label;
            }
        }
        if (cb_run(r, BP_CB_A429_REFRESH, lvl, where)) {
            HAL_FAULT_SITL(d, hw, BP_FLT_CB_A429_REFRESH, BP_SEV_FAULT, BP_SRC_CBIT, where);
        }
    }
    if (cb_due(r, BP_CB_A429_WRAP)) {
        azos_u32 tmo = bus_a429_timeout_us((azos_u8)BA_MAINT);
        azos_bool lost = (d->maint_word != 0u) && started(r, tmo) &&
                         ((d->wrap_word == 0u) || (age(r, d->wrap_us) > tmo));
        azos_bool bad = lost || ((d->maint_word != 0u) && (d->wrap_word != d->maint_word));
        if (cb_run(r, BP_CB_A429_WRAP, bad ? BP_CB_LEVEL_FAIL : BP_CB_LEVEL_PASS, d->wrap_word)) {
            HAL_FAULT_SITL(d, hw, BP_FLT_CB_A429_WRAP, BP_SEV_FAULT, BP_SRC_CBIT, d->wrap_word);
        }
    }
}

/**
 * @brief CBIT of the CAN controller and bus.
 *
 * @llr LLR-HAL-BUS-137 cbit_can shall, when due, test both CAN controllers: fail the error-state
 *      test with BP_FLT_CB_CAN_BUSOFF when a controller is bus-off and warn with
 *      BP_FLT_CB_CAN_PASSIVE when an error counter of one is at least 128; fail the E2E test
 *      (BP_FLT_CB_CAN_E2E) after more than 5 E2E errors on one bus in the window; fail the refresh
 *      test (BP_FLT_CB_CAN_REFRESH) when a received message is not fresh after the start-up
 *      grace; fail the load test (BP_FLT_CB_CAN_LOAD) when the bit times received and sent on one
 *      bus in the window exceed 70 % of the window at that bus's bit rate; fail the
 *      self-reception test (BP_FLT_CB_CAN_WRAP) when a controller had frames queued since the
 *      last run but none sent, or the echo of its last frame sent is not a correctly protected
 *      command of this lane; the detail of each carries the bus index in bits 16-23.
 * @trace HLR-HAL-036, HLR-HAL-037, HLR-HAL-060
 */
static void cbit_can(hal_sitl_io_t *r)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    azos_u8 b;
    azos_u8 i;
    if (cb_due(r, BP_CB_CAN_STATE)) {
        azos_u8 lvl = BP_CB_LEVEL_PASS;
        azos_u32 det = 0u;
        for (b = 0u; b < BP_CAN_BUSES; b++) {
            const hal_sitl_can_hw_t *c = &hw->can[b];
            azos_u32 tag = (azos_u32)b << BP_DETAIL_BUS_SHIFT;
            if (c->bus_off) {
                lvl = BP_CB_LEVEL_FAIL;
                det = tag | c->tec;
            } else if (((c->tec >= BP_CAN_ERR_PASSIVE) || (c->rec >= BP_CAN_ERR_PASSIVE)) && (lvl == BP_CB_LEVEL_PASS)) {
                lvl = BP_CB_LEVEL_WARN;
                det = tag | ((azos_u32)(c->tec & BP_BYTE_MASK) << BP_BITS_PER_BYTE) | (c->rec & BP_BYTE_MASK);
            } else {
                /* error active */
            }
        }
        if (cb_run(r, BP_CB_CAN_STATE, lvl, det)) {
            if (lvl == BP_CB_LEVEL_FAIL) {
                HAL_FAULT_SITL(d, hw, BP_FLT_CB_CAN_BUSOFF, BP_SEV_FAULT, BP_SRC_CBIT, det);
            } else {
                HAL_FAULT_SITL(d, hw, BP_FLT_CB_CAN_PASSIVE, BP_SEV_WARNING, BP_SRC_CBIT, det);
            }
        }
    }
    if (cb_due(r, BP_CB_CAN_E2E)) {
        azos_u8 lvl = BP_CB_LEVEL_PASS;
        azos_u32 det = 0u;
        for (b = 0u; b < BP_CAN_BUSES; b++) {
            azos_u32 e = d->win.can_e2e[b];
            d->win.can_e2e[b] = 0u;
            if (e > BP_CB_E2E_MAX) {
                lvl = BP_CB_LEVEL_FAIL;
                det = ((azos_u32)b << BP_DETAIL_BUS_SHIFT) | (e & BP_DETAIL_LOW_MASK);
            }
        }
        if (cb_run(r, BP_CB_CAN_E2E, lvl, det)) {
            HAL_FAULT_SITL(d, hw, BP_FLT_CB_CAN_E2E, BP_SEV_FAULT, BP_SRC_CBIT, det);
        }
    }
    if (cb_due(r, BP_CB_CAN_REFRESH)) {
        azos_u8 def;
        azos_u32 where = 0u;
        azos_u8 lvl = BP_CB_LEVEL_PASS;
        for (def = 0u; def < (azos_u8)BC_N; def++) {
            azos_u32 tmo = bus_can_timeout_us(def);
            for (i = 0u; (bus_can_defs[def].rx != 0u) && (i < bus_can_defs[def].count); i++) {
                azos_u8 idx = (azos_u8)(bus_can_defs[def].first + i);
                const hal_sitl_canmsg_t *m = &d->can[idx];
                if (started(r, tmo) && (!m->seen || (age(r, m->t_us) > tmo))) {
                    lvl = BP_CB_LEVEL_FAIL;
                    where = idx;
                }
            }
        }
        if (cb_run(r, BP_CB_CAN_REFRESH, lvl, where)) {
            HAL_FAULT_SITL(d, hw, BP_FLT_CB_CAN_REFRESH, BP_SEV_FAULT, BP_SRC_CBIT, where);
        }
    }
    if (cb_due(r, BP_CB_CAN_LOAD)) {
        azos_u32 window = age(r, d->cbit[BP_CB_CAN_LOAD].last_us);
        azos_u8 lvl = BP_CB_LEVEL_PASS;
        azos_u32 det = 0u;
        azos_u32 worst = 0u;
        for (b = 0u; b < BP_CAN_BUSES; b++) {
            const hal_sitl_can_hw_t *c = &hw->can[b];
            azos_u64 bits = (azos_u64)d->win.can_bits[b] + (azos_u64)(azos_u32)(c->tx_bits - d->cand[b].tx_bits_seen);
            azos_u32 pct = (azos_u32)((bits * BP_PCT_U * BP_US_PER_SEC) / ((azos_u64)bus_can_bps(b) * (azos_u64)window));
            d->win.can_bits[b] = 0u;
            d->cand[b].tx_bits_seen = c->tx_bits;
            if (pct >= worst) {
                worst = pct;
                det = ((azos_u32)b << BP_DETAIL_BUS_SHIFT) | (pct & BP_DETAIL_LOW_MASK);
            }
        }
        if (worst > BP_CB_LOAD_PCT) {
            lvl = BP_CB_LEVEL_FAIL;
        }
        if (cb_run(r, BP_CB_CAN_LOAD, lvl, det)) {
            HAL_FAULT_SITL(d, hw, BP_FLT_CB_CAN_LOAD, BP_SEV_WARNING, BP_SRC_CBIT, det);
        }
    }
    if (cb_due(r, BP_CB_CAN_WRAP)) {
        azos_bool bad = AZOS_FALSE;
        azos_u32 det = 0u;
        for (b = 0u; b < BP_CAN_BUSES; b++) {
            const hal_sitl_can_hw_t *c = &hw->can[b];
            hal_sitl_candrv_t *k = &d->cand[b];
            azos_bool fail = AZOS_FALSE;
            if (k->queued != k->queued_seen) {
                azos_u8 def = 0u;
                azos_u8 inst = 0u;
                const can_frame_t *e = &c->echo;
                if (c->echo_count == k->echo_seen) {
                    fail = AZOS_TRUE;
                } else if (!bus_can_lookup(e->id, &def, &inst) || (bus_can_defs[def].rx != 0u) ||
                           ((azos_u8)(e->id & BP_A825_RCI_MASK) != r->lane_id) ||
                           (e->data[BP_E2E_CRC_BYTE] != e2e_crc(bus_can_data_id(def, inst, r->lane_id), e->data, e->dlc))) {
                    fail = AZOS_TRUE;
                } else {
                    /* the frame came back intact */
                }
            }
            k->queued_seen = k->queued;
            k->echo_seen = c->echo_count;
            if (fail) {
                bad = AZOS_TRUE;
                det = ((azos_u32)b << BP_DETAIL_BUS_SHIFT) | (c->echo_count & BP_DETAIL_LOW_MASK);
            }
        }
        if (cb_run(r, BP_CB_CAN_WRAP, bad ? BP_CB_LEVEL_FAIL : BP_CB_LEVEL_PASS, det)) {
            HAL_FAULT_SITL(d, hw, BP_FLT_CB_CAN_WRAP, BP_SEV_FAULT, BP_SRC_CBIT, det);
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
    azos_u32 n;
    azos_u8 j;
    if (cb_due(r, BP_CB_CCDL)) {
        azos_u32 worst = 0u;
        azos_u8 lvl = BP_CB_LEVEL_PASS;
        for (j = 0u; j < HAL_LANES; j++) {
            if (d->win.ccdl[j] > BP_CB_CCDL_MAX) {
                lvl = BP_CB_LEVEL_FAIL;
                worst = ((azos_u32)j << BP_CB_DETAIL_SHIFT) | d->win.ccdl[j];
            }
            d->win.ccdl[j] = 0u;
        }
        if (cb_run(r, BP_CB_CCDL, lvl, worst)) {
            HAL_FAULT_SITL(d, hw, BP_FLT_CB_CCDL, BP_SEV_FAULT, BP_SRC_CBIT, worst);
        }
    }
    if (cb_due(r, BP_CB_SPI_IMU)) {
        n = d->win.imu;
        d->win.imu = 0u;
        if (cb_run(r, BP_CB_SPI_IMU, (n > BP_CB_SPI_MAX) ? BP_CB_LEVEL_FAIL : BP_CB_LEVEL_PASS, n)) {
            HAL_FAULT_SITL(d, hw, BP_FLT_CB_IMU, BP_SEV_FAULT, BP_SRC_CBIT, n);
        }
    }
    if (cb_due(r, BP_CB_SPI_AIN)) {
        n = d->win.ain;
        d->win.ain = 0u;
        if (cb_run(r, BP_CB_SPI_AIN, (n > BP_CB_SPI_MAX) ? BP_CB_LEVEL_FAIL : BP_CB_LEVEL_PASS, n)) {
            HAL_FAULT_SITL(d, hw, BP_FLT_CB_AIN, BP_SEV_FAULT, BP_SRC_CBIT, n);
        }
    }
    if (cb_due(r, BP_CB_SPI_MAG)) {
        n = d->win.mag;
        d->win.mag = 0u;
        if (cb_run(r, BP_CB_SPI_MAG, (n > BP_CB_SPI_MAX) ? BP_CB_LEVEL_FAIL : BP_CB_LEVEL_PASS, n)) {
            HAL_FAULT_SITL(d, hw, BP_FLT_CB_MAG, BP_SEV_FAULT, BP_SRC_CBIT, n);
        }
    }
    if (cb_due(r, BP_CB_I2C)) {
        n = d->win.i2c;
        d->win.i2c = 0u;
        if (cb_run(r, BP_CB_I2C, (n > BP_CB_I2C_MAX) ? BP_CB_LEVEL_FAIL : BP_CB_LEVEL_PASS, n)) {
            HAL_FAULT_SITL(d, hw, BP_FLT_CB_I2C, BP_SEV_FAULT, BP_SRC_CBIT, n);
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
static azos_bool nvm_page_check(hal_sitl_io_t *r, azos_u8 page)
{
    hal_sitl_drv_t *d = &r->drv;
    azos_u8 buf[BP_FRAM_CHUNK];
    azos_u8 hdr[BP_FRAM_ADDR_BYTES];
    hal_i2c_msg_t m[BP_I2C_MSG_MAX];
    azos_u32 crc = 0u;
    azos_u32 off;
    azos_u8 bit = (azos_u8)(1u << page);
    azos_bool ok = AZOS_TRUE;
    for (off = 0u; ok && (off < BP_FRAM_PAGE); off += BP_FRAM_CHUNK) {
        i2c_fram_msgs(m, hdr, (azos_u16)(((azos_u32)page * BP_FRAM_PAGE) + off), buf, BP_FRAM_CHUNK, AZOS_TRUE);
        ok = i2c_xfer(r, m, BP_I2C_MSG_MAX);
        crc = hal_crc32_update(crc, buf, BP_FRAM_CHUNK);
    }
    if (ok) {
        if ((d->page_known & bit) != 0u) {
            ok = crc == d->page_crc[page];
        } else {
            d->page_crc[page] = crc;
            d->page_known = (azos_u8)(d->page_known | bit);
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
    azos_u16 raw = 0u;
    if (cb_due(r, BP_CB_BRD_TEMP)) {
        azos_bool rd = i2c_reg(r, BP_I2C_ADDR_TMP117, BP_TMP117_TEMP, &raw);
        azos_f32 t = tmp117_celsius(raw);
        azos_u8 lvl = BP_CB_LEVEL_PASS;
        azos_u32 det = BP_CB_UNREADABLE;
        if (rd && ((t < BP_TEMP_MIN_C) || (t > BP_TEMP_MAX_C))) {
            HAL_FAULT_SITL(d, hw, BP_FLT_I2C_TEMP, BP_SEV_WARNING, BP_SRC_I2C, raw);
            rd = AZOS_FALSE;
        }
        if (rd) {
            det = (azos_u32)(azos_s32)(t * BP_TENTHS);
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
                HAL_FAULT_SITL(d, hw, BP_FLT_CB_TEMP_FAIL, BP_SEV_FAULT, BP_SRC_CBIT, det);
            } else {
                HAL_FAULT_SITL(d, hw, BP_FLT_CB_TEMP_WARN, BP_SEV_WARNING, BP_SRC_CBIT, det);
            }
        }
    }
    if (cb_due(r, BP_CB_BRD_POWER)) {
        azos_u16 iraw = 0u;
        azos_bool vok = i2c_reg(r, BP_I2C_ADDR_INA226, BP_INA226_VBUS, &raw);
        azos_bool iok = i2c_reg(r, BP_I2C_ADDR_INA226, BP_INA226_CURRENT, &iraw);
        azos_f32 v = ina226_volts(raw);
        azos_f32 a = ina226_amps(iraw);
        azos_u8 lvl = BP_CB_LEVEL_PASS;
        azos_u16 code = 0u;
        azos_u32 det = (azos_u32)(v * BP_MV_PER_V);
        if (!vok || (v < BP_CB_VOLT_FAIL_LO) || (v > BP_CB_VOLT_FAIL_HI)) {
            lvl = BP_CB_LEVEL_FAIL;
            code = BP_FLT_CB_VOLT_FAIL;
        } else if (iok && (a > BP_CB_CUR_FAIL_A)) {
            lvl = BP_CB_LEVEL_FAIL;
            code = BP_FLT_CB_CUR_FAIL;
            det = (azos_u32)(a * BP_MV_PER_V);
        } else if ((v < BP_CB_VOLT_WARN_LO) || (v > BP_CB_VOLT_WARN_HI)) {
            lvl = BP_CB_LEVEL_WARN;
            code = BP_FLT_CB_VOLT_WARN;
        } else if (iok && (a > BP_CB_CUR_WARN_A)) {
            lvl = BP_CB_LEVEL_WARN;
            code = BP_FLT_CB_CUR_WARN;
            det = (azos_u32)(a * BP_MV_PER_V);
        } else {
            /* within limits */
        }
        if (cb_run(r, BP_CB_BRD_POWER, lvl, det)) {
            HAL_FAULT_SITL(d, hw, code, (lvl == BP_CB_LEVEL_FAIL) ? BP_SEV_FAULT : BP_SEV_WARNING, BP_SRC_CBIT, det);
        }
    }
    if (cb_due(r, BP_CB_NVM_CRC)) {
        azos_u8 p = d->page_next;
        azos_bool ok = nvm_page_check(r, p);
        d->page_next = (azos_u8)((p + 1u) % BP_FRAM_PAGES);
        if (cb_run(r, BP_CB_NVM_CRC, ok ? BP_CB_LEVEL_PASS : BP_CB_LEVEL_FAIL, p)) {
            HAL_FAULT_SITL(d, hw, BP_FLT_CB_NVM, BP_SEV_FAULT, BP_SRC_CBIT, p);
        }
    }
}

/**
 * @brief Send the maintenance word on the FCC ARINC 429 output.
 *
 * @llr LLR-HAL-BUS-141 maint_send shall, every 50 ms, queue label 350 with this lane's SDI, SSM
 *      normal, a 2-bit sequence count in data bits 0-1, the page number in data bit 2 and the
 *      declared CBIT results of the page (bit i for test 16 x page + i) in data bits 3-18, pages
 *      0 and 1 in turn so that every CBIT test is reported at 10 Hz, and keep the word as the one
 *      expected back by the wrap-around test; a full transmit FIFO shall report
 *      BP_FLT_A429_TXFULL.
 * @trace HLR-HAL-020, HLR-HAL-037, HLR-HAL-067
 */
static void maint_send(hal_sitl_io_t *r)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    if ((d->maint_word == 0u) || (age(r, d->maint_us) >= BP_MAINT_PERIOD_US)) {
        azos_u32 fails = 0u;
        azos_u32 data;
        azos_u8 page = (azos_u8)(d->maint_page & BP_MAINT_PAGE_MASK);
        azos_u8 i;
        for (i = 0u; i < BP_MAINT_PAGE_TESTS; i++) {
            azos_u32 id = ((azos_u32)page * BP_MAINT_PAGE_TESTS) + i;
            if ((id < BP_CB_N) && (d->cbit[id].level != BP_CB_LEVEL_PASS)) {
                fails |= 1u << i;
            }
        }
        data = (((azos_u32)d->maint_seq & BP_MAINT_SEQ_MASK) | ((azos_u32)page << BP_MAINT_PAGE_SHIFT) |
                ((fails & BP_MAINT_FAIL_MASK) << BP_MAINT_FAIL_SHIFT)) << BP_A429_DIS_LSB;
        d->maint_seq = (azos_u8)((d->maint_seq + 1u) & BP_MAINT_SEQ_MASK);
        d->maint_page = (azos_u8)((page + 1u) % BP_MAINT_PAGES);
        d->maint_us = hw->time_us;
        if (hw->a429_tx_n < BP_A429_TX_FIFO) {
            d->maint_word = a429_word(BP_L_MAINT, (azos_u8)(r->lane_id + BP_A429_SDI_BASE), data, BP_A429_DIS_NO);
            hw->a429_tx[(azos_u8)((hw->a429_tx_head + hw->a429_tx_n) % BP_A429_TX_FIFO)] = d->maint_word;
            hw->a429_tx_n++;
        } else {
            HAL_FAULT_SITL(d, hw, BP_FLT_A429_TXFULL, BP_SEV_WARNING, BP_SRC_A429, BP_L_MAINT);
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
    azos_bool run = AZOS_TRUE;
    azos_u8 i;
    if (!d->init) {
        d->init = AZOS_TRUE;
        d->init_us = hw->time_us;
        d->imu_cntr_us = hw->time_us;
        d->mag_us = hw->time_us;
        for (i = 0u; i < HAL_LANES; i++) {
            hdlc_rx_reset(&d->ccdl[i]);
        }
        hdlc_rx_reset(&d->vis);
        for (i = 0u; i < BP_CB_N; i++) {
            d->cbit[i].last_us = hw->time_us;
        }
        d->page_known = 0u;
        for (i = 0u; i < BP_FRAM_PAGES; i++) {
            (void)nvm_page_check(r, i);
        }
    } else if (d->svc_us == hw->time_us) {
        run = AZOS_FALSE;
    } else {
        /* a new tick */
    }
    if (run) {
        d->svc_us = hw->time_us;
        a429_drain(r);
        can_drain(r);
        ccdl_drain(r);
        vis_drain(r);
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
 * @brief IMU status word of a DIAG_STAT value.
 *
 * @llr LLR-HAL-BUS-177 imu_status shall set HAL_IMU_ST_GYRO_SAT, _ACC_SAT, _TEMP and _BIT_FAIL for
 *      DIAG_STAT bits 8, 9, 10 and 11 respectively.
 * @trace HLR-HAL-064
 */
static azos_u16 imu_status(azos_u16 diag)
{
    azos_u16 st = 0u;
    if ((diag & BP_ADIS_DIAG_GYRO_SAT) != 0u) {
        st = (azos_u16)(st | HAL_IMU_ST_GYRO_SAT);
    }
    if ((diag & BP_ADIS_DIAG_ACCL_SAT) != 0u) {
        st = (azos_u16)(st | HAL_IMU_ST_ACC_SAT);
    }
    if ((diag & BP_ADIS_DIAG_TEMP) != 0u) {
        st = (azos_u16)(st | HAL_IMU_ST_TEMP);
    }
    if ((diag & BP_ADIS_DIAG_CBIT) != 0u) {
        st = (azos_u16)(st | HAL_IMU_ST_BIT_FAIL);
    }
    return st;
}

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
 * @llr LLR-HAL-BUS-143 hal_sitl_imu_read shall report BP_FLT_NULL_IMU and return HAL_E_PARAM for a
 *      NULL output; otherwise read a 22-byte burst (chip select 0, LLR-HAL-SPI-006) and return
 *      HAL_E_HW after a failed transfer (BP_FLT_IMU_XFER) and HAL_E_INVALID for a wrong checksum
 *      (BP_FLT_IMU_SUM), each counted in the CBIT window; it shall give the rates (0.025 deg/s per
 *      count, in rad/s) and specific forces (0.25 mg per count, in m/s^2) and return HAL_E_INVALID
 *      when DIAG_STAT has a failure bit (BP_FLT_IMU_DIAG once) or the sample counter has not
 *      changed for 5 ms (BP_FLT_IMU_STALE once), and HAL_OK otherwise.
 * @llr LLR-HAL-BUS-176 With a burst decoded, hal_sitl_imu_read shall give the temperature of
 *      TEMP_OUT (0.1 deg C per count), the status bits gyro saturation, accelerometer saturation,
 *      temperature and BIT failure from DIAG_STAT bits 8-11 and the self-test result from DIAG_STAT
 *      bits 12-13 (not run until the self-test-done bit is set, then failed or passed).
 * @trace HLR-HAL-002, HLR-HAL-026, HLR-HAL-035, HLR-HAL-064
 */
hal_status_t hal_sitl_imu_read(void *ctx, hal_imu_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_sitl_drv_t *d = &r->drv;
    hal_sitl_hw_t *hw = &r->hw;
    hal_status_t st;
    inject_timing(r);
    if (out == NULL) {
        HAL_FAULT_SITL(d, &r->hw, BP_FLT_NULL_IMU, BP_SEV_WARNING, BP_SRC_HAL, 0u);
        st = HAL_E_PARAM;
    } else {
        azos_u8 tx[BP_ADIS_LEN];
        azos_u8 rx[BP_ADIS_LEN];
        adis_burst_t b;
        hal_sitl_bus_service(r);
        adis_burst_request(tx);
        (void)memset(rx, 0, sizeof(rx));
        if ((hw->spi == NULL) || !hw->spi(hw->dev, BP_SPI_CS_IMU, tx, rx, BP_ADIS_LEN)) {
            d->win.imu++;
            HAL_FAULT_SITL(d, hw, BP_FLT_IMU_XFER, BP_SEV_FAULT, BP_SRC_SPI, 0u);
            st = HAL_E_HW;
        } else if (!adis_burst_decode(rx, &b)) {
            d->win.imu++;
            HAL_FAULT_SITL(d, hw, BP_FLT_IMU_SUM, BP_SEV_WARNING, BP_SRC_SPI,
                           spi_get_u16(&rx[BP_ADIS_DATA + (BP_REG_BYTES * BP_ADIS_W_SUM)]));
            st = HAL_E_INVALID;
        } else {
            azos_bool ok = AZOS_TRUE;
            azos_f32 g = BP_ADIS_GYRO_LSB_DPS * BP_DEG_TO_RAD;
            azos_f32 a = BP_ADIS_ACCL_LSB_G * BP_G_MPS2;
            out->p = (azos_f32)b.gyro[BP_ADIS_X] * g;
            out->q = (azos_f32)b.gyro[BP_ADIS_Y] * g;
            out->r = (azos_f32)b.gyro[BP_ADIS_Z] * g;
            out->ax = (azos_f32)b.accl[BP_ADIS_X] * a;
            out->ay = (azos_f32)b.accl[BP_ADIS_Y] * a;
            out->az = (azos_f32)b.accl[BP_ADIS_Z] * a;
            out->temp = (azos_f32)b.temp * BP_ADIS_TEMP_LSB_C;
            out->status = imu_status(b.diag);
            if ((b.diag & BP_ADIS_DIAG_ST_DONE) == 0u) {
                out->self_test = (azos_u8)HAL_IMU_ST_NOT_RUN;
            } else if ((b.diag & BP_ADIS_DIAG_ST_FAIL) != 0u) {
                out->self_test = (azos_u8)HAL_IMU_ST_FAIL;
            } else {
                out->self_test = (azos_u8)HAL_IMU_ST_PASS;
            }
            if ((b.diag & BP_ADIS_DIAG_MASK) != 0u) {
                ok = AZOS_FALSE;
                if (!d->imu_diag) {
                    d->imu_diag = AZOS_TRUE;
                    HAL_FAULT_SITL(d, hw, BP_FLT_IMU_DIAG, BP_SEV_FAULT, BP_SRC_SPI, b.diag);
                }
            } else {
                d->imu_diag = AZOS_FALSE;
            }
            if (b.cntr != d->imu_cntr) {
                d->imu_cntr = b.cntr;
                d->imu_cntr_us = hw->time_us;
                d->imu_stale = AZOS_FALSE;
            } else if (age(r, d->imu_cntr_us) > BP_IMU_STALE_US) {
                ok = AZOS_FALSE;
                if (!d->imu_stale) {
                    d->imu_stale = AZOS_TRUE;
                    HAL_FAULT_SITL(d, hw, BP_FLT_IMU_STALE, BP_SEV_FAULT, BP_SRC_SPI, b.cntr);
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
 * @llr LLR-HAL-BUS-144 hal_sitl_ahrs_read shall report BP_FLT_NULL_AHRS and return HAL_E_PARAM for
 *      a NULL output; otherwise give roll (label 325), pitch (324) and true heading (314, from
 *      -180..180 to 0..360 deg) in rad and return HAL_OK when all three labels are valid
 *      (LLR-HAL-BUS-121) and HAL_E_INVALID otherwise.
 * @trace HLR-HAL-002, HLR-HAL-020, HLR-HAL-021
 */
hal_status_t hal_sitl_ahrs_read(void *ctx, hal_ahrs_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st;
    if (out == NULL) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_NULL_AHRS, BP_SEV_WARNING, BP_SRC_HAL, 0u);
        st = HAL_E_PARAM;
    } else {
        azos_bool v1;
        azos_bool v2;
        azos_bool v3;
        hal_sitl_bus_service(r);
        v1 = label_valid(r, (azos_u8)BA_ROLL);
        v2 = label_valid(r, (azos_u8)BA_PITCH);
        v3 = label_valid(r, (azos_u8)BA_THDG);
        out->phi = label_value(r, (azos_u8)BA_ROLL) * BP_DEG_TO_RAD;
        out->theta = label_value(r, (azos_u8)BA_PITCH) * BP_DEG_TO_RAD;
        out->psi = label_value(r, (azos_u8)BA_THDG) * BP_DEG_TO_RAD;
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
 * @llr LLR-HAL-BUS-145 hal_sitl_air_read shall report BP_FLT_NULL_AIR and return HAL_E_PARAM for a
 *      NULL output; otherwise give computed airspeed (206) in m/s, pressure altitude (203) in m and
 *      altitude rate (212) in m/s, total and static pressure (242, 246) in Pa, total air
 *      temperature (211) in deg C and the pitot and air temperature probe heater currents (263,
 *      264) in A, and return HAL_OK when all eight labels are valid (LLR-HAL-BUS-121) and
 *      HAL_E_INVALID otherwise.
 * @trace HLR-HAL-002, HLR-HAL-020, HLR-HAL-021, HLR-HAL-063
 */
hal_status_t hal_sitl_air_read(void *ctx, hal_air_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st;
    if (out == NULL) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_NULL_AIR, BP_SEV_WARNING, BP_SRC_HAL, 0u);
        st = HAL_E_PARAM;
    } else {
        azos_bool ok = AZOS_TRUE;
        azos_u8 i;
        hal_sitl_bus_service(r);
        for (i = (azos_u8)BA_PALT; i <= (azos_u8)BA_THEAT; i++) {
            ok = label_valid(r, i) && ok;
        }
        out->ias = label_value(r, (azos_u8)BA_CAS) * BP_KT_TO_MPS;
        out->baro_alt = label_value(r, (azos_u8)BA_PALT) * BP_FT_TO_M;
        out->baro_rate = label_value(r, (azos_u8)BA_ALTR) * BP_FPM_TO_MPS;
        out->p_total = label_value(r, (azos_u8)BA_PT) * BP_HPA_TO_PA;
        out->p_static = label_value(r, (azos_u8)BA_PS) * BP_HPA_TO_PA;
        out->tat = label_value(r, (azos_u8)BA_TAT);
        out->pitot_heat_a = label_value(r, (azos_u8)BA_PHEAT);
        out->tat_heat_a = label_value(r, (azos_u8)BA_THEAT);
        st = ok ? HAL_OK : HAL_E_INVALID;
    }
    return st;
}

/**
 * @brief Read the radar altimeter.
 *
 * @llr LLR-HAL-BUS-146 hal_sitl_radalt_read shall report BP_FLT_NULL_RADALT and return HAL_E_PARAM
 *      for a NULL output; otherwise give the radio height (164) in m and return HAL_OK when the
 *      label is valid, HAL_E_NCD when it is fresh with SSM no computed data (the altimeter out of
 *      track: above its range), and HAL_E_INVALID otherwise (failure warning, test, stale).
 * @trace HLR-HAL-002, HLR-HAL-020, HLR-HAL-021
 */
hal_status_t hal_sitl_radalt_read(void *ctx, hal_radalt_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st;
    if (out == NULL) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_NULL_RADALT, BP_SEV_WARNING, BP_SRC_HAL, 0u);
        st = HAL_E_PARAM;
    } else {
        azos_bool fresh;
        azos_u8 ssm;
        hal_sitl_bus_service(r);
        fresh = label_fresh(r, (azos_u8)BA_RALT);
        ssm = a429_ssm(r->drv.a429[BA_RALT].word);
        out->height = label_value(r, (azos_u8)BA_RALT) * BP_FT_TO_M;
        if (fresh && ssm_ok(bus_a429_defs[BA_RALT].fmt, ssm)) {
            st = HAL_OK;
        } else if (fresh && (ssm == BP_A429_SSM_NCD)) {
            st = HAL_E_NCD; /* rules: allow FAULT -- out of track, not a failure (HLR-FCS-136) */
        } else {
            st = HAL_E_INVALID; /* rules: allow FAULT -- the receiver recorded BP_FLT_A429_TIMEOUT or _SSM */
        }
    }
    return st;
}

/**
 * @brief Read the GNSS receiver.
 *
 * @llr LLR-HAL-BUS-147 hal_sitl_gnss_read shall report BP_FLT_NULL_GNSS and return HAL_E_PARAM for
 *      a NULL output; otherwise, when the nine position, altitude, velocity and variation labels are valid
 *      and arrived within 5 ms of the latitude word (one fix), build a new fix from a latitude word
 *      not used before: the latitude and longitude as their 32-bit position codes
 *      (LLR-HAL-BUS-123, WGS-84, pi / 2^31 rad a code), altitude (076) in m, velocities (166, 174,
 *      165 up) in m/s along true north, east and down, and the
 *      magnetic variation (147) in rad, east positive; labels
 *      that are valid but not from one fix more than 5 ms after the newest arrived shall report
 *      BP_FLT_GNSS_TEAR. It shall give the latest fix and return HAL_OK while it is newer than
 *      three fix intervals, and HAL_E_INVALID otherwise.
 * @trace HLR-HAL-002, HLR-HAL-020, HLR-HAL-021, HLR-HAL-033
 */
hal_status_t hal_sitl_gnss_read(void *ctx, hal_gnss_t *out)
{
    static const azos_u8 k_fix[] = { BA_GLAT, BA_GLATF, BA_GLON, BA_GLONF, BA_GALT, BA_GVNS, BA_GVEW, BA_GVZ,
                                     BA_MVAR };
    hal_sitl_io_t *r = regs(ctx);
    hal_sitl_drv_t *d = &r->drv;
    hal_status_t st;
    if (out == NULL) {
        HAL_FAULT_SITL(d, &r->hw, BP_FLT_NULL_GNSS, BP_SEV_WARNING, BP_SRC_HAL, 0u);
        st = HAL_E_PARAM;
    } else {
        azos_bool valid = AZOS_TRUE;
        azos_bool coherent = AZOS_TRUE;
        azos_u32 t0;
        azos_u32 newest = 0u;
        azos_u8 i;
        hal_sitl_bus_service(r);
        t0 = d->a429[BA_GLAT].t_us;
        for (i = 0u; i < (azos_u8)sizeof(k_fix); i++) {
            const hal_sitl_label_t *s = &d->a429[k_fix[i]];
            azos_u32 dt = (azos_u32)(s->t_us - t0);
            azos_u32 a = age(r, s->t_us);
            valid = label_valid(r, k_fix[i]) && valid;
            if ((dt > BP_GNSS_BURST_US) && ((azos_u32)(t0 - s->t_us) > BP_GNSS_BURST_US)) {
                coherent = AZOS_FALSE;
            }
            if ((i == 0u) || (a < newest)) {
                newest = a;
            }
        }
        if (valid && coherent && (!d->gnss_have || (t0 != d->gnss_us))) {
            d->gnss.pos.lat = pos_code(d->a429[BA_GLAT].word, d->a429[BA_GLATF].word);
            d->gnss.pos.lon = pos_code(d->a429[BA_GLON].word, d->a429[BA_GLONF].word);
            d->gnss.alt = label_value(r, (azos_u8)BA_GALT) * BP_FT_TO_M;
            d->gnss.vel_n = label_value(r, (azos_u8)BA_GVNS) * BP_KT_TO_MPS;
            d->gnss.vel_e = label_value(r, (azos_u8)BA_GVEW) * BP_KT_TO_MPS;
            d->gnss.vel_d = -label_value(r, (azos_u8)BA_GVZ) * BP_FPM_TO_MPS;
            d->gnss.mag_var = label_value(r, (azos_u8)BA_MVAR) * BP_DEG_TO_RAD;
            d->gnss_us = t0;
            d->gnss_have = AZOS_TRUE;
        } else if (valid && !coherent && (newest > BP_GNSS_BURST_US)) {
            HAL_FAULT_SITL(d, &r->hw, BP_FLT_GNSS_TEAR, BP_SEV_WARNING, BP_SRC_A429, BP_L_GLAT);
        } else {
            /* burst in progress, or labels invalid */
        }
        *out = d->gnss;
        st = (d->gnss_have && (age(r, d->gnss_us) <= bus_a429_timeout_us((azos_u8)BA_GLAT)) && valid)
                 ? HAL_OK : HAL_E_INVALID;
    }
    return st;
}

/**
 * @brief Read the inceptors.
 *
 * @llr LLR-HAL-BUS-148 hal_sitl_inceptors_read shall report BP_FLT_NULL_INCEPTORS and return
 *      HAL_E_PARAM for a NULL output; otherwise take the analogue-input frame of this tick
 *      (LLR-HAL-BUS-132) and give the cyclic, collective and pedal positions from channels 0-3 (1 V
 *      per unit) of the last good frame; it shall return HAL_OK when the frame is good and the RVDT
 *      excitation monitor (channel 6) is within 0.8-1.0 V, report BP_FLT_AIN_EXC once while the
 *      excitation is out of range, and return HAL_E_INVALID otherwise.
 * @trace HLR-HAL-002, HLR-HAL-027, HLR-HAL-035
 */
hal_status_t hal_sitl_inceptors_read(void *ctx, hal_inceptors_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_sitl_drv_t *d = &r->drv;
    hal_status_t st;
    if (out == NULL) {
        HAL_FAULT_SITL(d, &r->hw, BP_FLT_NULL_INCEPTORS, BP_SEV_WARNING, BP_SRC_HAL, 0u);
        st = HAL_E_PARAM;
    } else {
        azos_bool ok;
        azos_bool exc;
        hal_sitl_bus_service(r);
        ok = ain_sample(r);
        exc = (d->ain_v[BP_AIN_EXC] >= BP_AIN_EXC_MIN_V) && (d->ain_v[BP_AIN_EXC] <= BP_AIN_EXC_MAX_V);
        if (ok && !exc) {
            if (!d->exc_bad) {
                d->exc_bad = AZOS_TRUE;
                HAL_FAULT_SITL(d, &r->hw, BP_FLT_AIN_EXC, BP_SEV_FAULT, BP_SRC_SPI,
                               (azos_u32)(azos_s32)(d->ain_v[BP_AIN_EXC] * BP_MV_PER_V));
            }
        } else if (ok) {
            d->exc_bad = AZOS_FALSE;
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
 * @llr LLR-HAL-BUS-149 hal_sitl_rotor_read shall report BP_FLT_NULL_ROTOR and return HAL_E_PARAM
 *      for a NULL output; otherwise give NR = 100 % x (10 MHz / 1 kHz) / capture, or 0 when the
 *      capture register shows the overflow value (rotor stopped), and return HAL_OK; a capture of 0
 *      (no signal) shall report BP_FLT_NR_SIGNAL once until a signal returns and return
 *      HAL_E_INVALID.
 * @trace HLR-HAL-002, HLR-HAL-031, HLR-HAL-035
 */
hal_status_t hal_sitl_rotor_read(void *ctx, hal_rotor_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_sitl_drv_t *d = &r->drv;
    hal_status_t st;
    if (out == NULL) {
        HAL_FAULT_SITL(d, &r->hw, BP_FLT_NULL_ROTOR, BP_SEV_WARNING, BP_SRC_HAL, 0u);
        st = HAL_E_PARAM;
    } else {
        azos_u32 cap = r->hw.nr_capture;
        hal_sitl_bus_service(r);
        st = HAL_OK;
        if (cap == BP_NR_NO_SIGNAL) {
            out->nr = 0.0f;
            if (!d->nr_bad) {
                d->nr_bad = AZOS_TRUE;
                HAL_FAULT_SITL(d, &r->hw, BP_FLT_NR_SIGNAL, BP_SEV_FAULT, BP_SRC_DIO, 0u);
            }
            st = HAL_E_INVALID;
        } else {
            d->nr_bad = AZOS_FALSE;
            out->nr = (cap >= BP_NR_OVERFLOW) ? 0.0f : ((BP_PCT * (BP_NR_TIMER_HZ / BP_NR_TOOTH_HZ)) / (azos_f32)cap);
        }
    }
    return st;
}

/**
 * @brief Read an engine.
 *
 * @llr LLR-HAL-BUS-150 hal_sitl_engine_read shall report BP_FLT_NULL_ENGINE and return HAL_E_PARAM
 *      for a NULL output or an engine not below HAL_ENGINES; otherwise give N1, TOT and torque from
 *      engine data 1 and oil pressure from engine data 2 of that engine, and return HAL_OK when
 *      both messages are valid (LLR-HAL-BUS-128 with the data-valid flag) and HAL_E_INVALID
 *      otherwise.
 * @trace HLR-HAL-002, HLR-HAL-024
 */
hal_status_t hal_sitl_engine_read(void *ctx, azos_u8 eng, hal_engine_sens_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st;
    if ((out == NULL) || (eng >= HAL_ENGINES)) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_NULL_ENGINE, BP_SEV_WARNING, BP_SRC_HAL, eng);
        st = HAL_E_PARAM;
    } else {
        azos_f32 v1[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
        azos_f32 v2[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
        azos_bool ok1;
        azos_bool ok2;
        hal_sitl_bus_service(r);
        ok1 = can_valid(r, (azos_u8)BC_ENG_DAT1, eng, BP_F_VALID);
        ok2 = can_valid(r, (azos_u8)BC_ENG_DAT2, eng, BP_F_VALID);
        bus_can_unpack((azos_u8)BC_ENG_DAT1, r->drv.can[BR_ENG_DAT1 + eng].data, v1);
        bus_can_unpack((azos_u8)BC_ENG_DAT2, r->drv.can[BR_ENG_DAT2 + eng].data, v2);
        out->n1 = v1[BP_ENG1_F_N1];
        out->tot = v1[BP_ENG1_F_TOT];
        out->torque = v1[BP_ENG1_F_TORQUE];
        out->oil_press = v2[BP_ENG2_F_OIL_PRESS];
        st = (ok1 && ok2) ? HAL_OK : HAL_E_INVALID;
    }
    return st;
}

/**
 * @brief Read the actuator feedback.
 *
 * @llr LLR-HAL-BUS-151 hal_sitl_act_fb_read shall report BP_FLT_NULL_ACT_FB and return HAL_E_PARAM
 *      for a NULL output; otherwise give each servo's LVDT position and command echo from its MCE
 *      status 1 (mce_icd_sts1_decode), the hydraulic pressures from analogue channels 4-5 (300 bar
 *      per V) of the last good frame and the engage relay read-back from the discrete inputs, and
 *      return HAL_OK when status 1 of all four servos is valid with the LVDT-valid flag and
 *      HAL_E_INVALID otherwise.
 * @llr LLR-HAL-BUS-178 hal_sitl_act_fb_read shall give for each actuator the MCE channel status:
 *      state, discretes, BIT word, link bits and current of the latest status 2 accepted
 *      (mce_icd_sts2_decode), position and command of the latest status 1 accepted, the
 *      number of status 2 payloads accepted as sequence count and the larger of the two messages'
 *      counts of frames rejected in a row.
 * @trace HLR-HAL-002, HLR-HAL-024, HLR-HAL-027, HLR-HAL-031, HLR-HAL-032, HLR-HAL-041, HLR-HAL-062
 */
hal_status_t hal_sitl_act_fb_read(void *ctx, hal_act_fb_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_sitl_drv_t *d = &r->drv;
    hal_status_t st;
    if (out == NULL) {
        HAL_FAULT_SITL(d, &r->hw, BP_FLT_NULL_ACT_FB, BP_SEV_WARNING, BP_SRC_HAL, 0u);
        st = HAL_E_PARAM;
    } else {
        azos_bool ok = AZOS_TRUE;
        azos_u8 a;
        hal_sitl_bus_service(r);
        for (a = 0u; a < HAL_ACTS; a++) {
            const hal_sitl_canmsg_t *m1 = &d->can[BR_ACT_STS1 + a];
            const hal_sitl_canmsg_t *m2 = &d->can[BR_ACT_STS2 + a];
            hal_mce_status_t *ms = &out->mce[a];
            (void)memset(ms, 0, sizeof(*ms));
            ok = can_valid(r, (azos_u8)BC_ACT_STS1, a, BP_F_ACT_LVDT_OK) && ok;
            (void)mce_icd_sts1_decode(m1->data, ms);
            mce_icd_sts2_decode(m2->data, ms);
            ms->seq = m2->count;
            ms->rejects = (m1->rejects > m2->rejects) ? m1->rejects : m2->rejects;
            out->pos[a] = ms->pos;
            out->wrap[a] = ms->cmd;
        }
        (void)ain_sample(r);
        out->hyd[0] = d->ain_v[BP_AIN_HYD1] * BP_AIN_BAR_PER_V;
        out->hyd[1] = d->ain_v[BP_AIN_HYD2] * BP_AIN_BAR_PER_V;
        out->engaged = (r->hw.din & BP_DIN_RELAY) != 0u;
        st = ok ? HAL_OK : HAL_E_INVALID;
    }
    return st;
}

/**
 * @brief Read the power bus.
 *
 * @llr LLR-HAL-BUS-152 hal_sitl_power_read shall report BP_FLT_NULL_POWER and return HAL_E_PARAM
 *      for a NULL output; otherwise read the power monitor's bus voltage register twice; when a
 *      read fails (i2c_xfer reporting BP_FLT_I2C_NACK) it shall return HAL_E_HW, when a reading
 *      exceeds 36 V it shall report BP_FLT_I2C_RANGE and when the two readings differ by more than
 *      0.25 V it shall report BP_FLT_I2C_AGREE and return HAL_E_INVALID, in each case giving the
 *      last good voltage; otherwise it shall give and keep the second reading and return HAL_OK.
 * @llr LLR-HAL-ELEC-002 The voltage hal_sitl_power_read gives shall be the one the power monitor
 *      measures at the input of the lane's power supply at the time of the call (no filter and no
 *      stored value while the read succeeds), so that a loss of the lane's supply is seen at the
 *      next call.
 * @trace HLR-HAL-002, HLR-HAL-028, HLR-HAL-035, HLR-HAL-081
 */
hal_status_t hal_sitl_power_read(void *ctx, hal_power_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_sitl_drv_t *d = &r->drv;
    hal_status_t st;
    if (out == NULL) {
        HAL_FAULT_SITL(d, &r->hw, BP_FLT_NULL_POWER, BP_SEV_WARNING, BP_SRC_HAL, 0u);
        st = HAL_E_PARAM;
    } else {
        azos_u16 a = 0u;
        azos_u16 b = 0u;
        azos_bool ok1;
        azos_bool ok2;
        hal_sitl_bus_service(r);
        ok1 = i2c_reg(r, BP_I2C_ADDR_INA226, BP_INA226_VBUS, &a);
        ok2 = i2c_reg(r, BP_I2C_ADDR_INA226, BP_INA226_VBUS, &b);
        if (!ok1 || !ok2) {
            st = HAL_E_HW; /* rules: allow FAULT -- i2c_xfer recorded BP_FLT_I2C_NACK */
        } else if ((ina226_volts(a) > BP_VBUS_MAX_V) || (ina226_volts(b) > BP_VBUS_MAX_V)) {
            HAL_FAULT_SITL(d, &r->hw, BP_FLT_I2C_RANGE, BP_SEV_WARNING, BP_SRC_I2C, (ina226_volts(a) > BP_VBUS_MAX_V) ? a : b);
            st = HAL_E_INVALID;
        } else if ((ina226_volts(a) - ina226_volts(b) > BP_VBUS_AGREE_V) ||
                   (ina226_volts(b) - ina226_volts(a) > BP_VBUS_AGREE_V)) {
            HAL_FAULT_SITL(d, &r->hw, BP_FLT_I2C_AGREE, BP_SEV_WARNING, BP_SRC_I2C,
                           (a > b) ? (azos_u32)(a - b) : (azos_u32)(b - a));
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
 * @llr LLR-HAL-BUS-153 hal_sitl_cockpit_read shall report BP_FLT_NULL_COCKPIT and return
 *      HAL_E_PARAM for a NULL output; otherwise give weight on wheels, maintenance and direct-law
 *      switches from the discrete inputs and each engine switch as FLY (FLY contact), IDLE (IDLE
 *      contact) or OFF (neither); both contacts closed shall keep the last valid position and,
 *      when they stay closed for BP_DIN_BOTH_READS reads in a row, report BP_FLT_DIN_SWITCH once
 *      (detail: the engine). The buttons and selections shall be copied from the control panel
 *      register and the latched buttons cleared; it shall return HAL_OK.
 * @llr LLR-HAL-BUS-164 hal_sitl_cockpit_read shall give the rotor brake lever as applied (applied contact only) or released (released contact only); another code shall keep the last valid position (released at start) and, after BP_DIN_RBRK_BAD_READS reads in a row, report BP_FLT_DIN_RBRK once with the contacts read.
 * @trace HLR-HAL-002, HLR-HAL-004, HLR-HAL-031, HLR-HAL-035, HLR-HAL-103
 */
hal_status_t hal_sitl_cockpit_read(void *ctx, hal_cockpit_t *out)
{
    static const azos_u8 k_idle[HAL_ENGINES] = { BP_DIN_ENG1_IDLE, BP_DIN_ENG2_IDLE };
    static const azos_u8 k_fly[HAL_ENGINES] = { BP_DIN_ENG1_FLY, BP_DIN_ENG2_FLY };
    hal_sitl_io_t *r = regs(ctx);
    hal_sitl_drv_t *d = &r->drv;
    hal_status_t st;
    if (out == NULL) {
        HAL_FAULT_SITL(d, &r->hw, BP_FLT_NULL_COCKPIT, BP_SEV_WARNING, BP_SRC_HAL, 0u);
        st = HAL_E_PARAM;
    } else {
        azos_u32 din = (azos_u32)r->hw.din;
        azos_bool rb_off = (din & BP_DIN_RBRK_OFF) != 0u;
        azos_bool rb_on = (din & BP_DIN_RBRK_ON) != 0u;
        azos_u8 e;
        hal_sitl_bus_service(r);
        *out = r->cockpit;
        r->cockpit.buttons = 0u;
        out->wow = (din & BP_DIN_WOW) != 0u;
        out->maint_switch = (din & BP_DIN_MAINT) != 0u;
        out->direct_law = (din & BP_DIN_DIRECT) != 0u;
        for (e = 0u; e < HAL_ENGINES; e++) {
            azos_bool idle = (din & k_idle[e]) != 0u;
            azos_bool fly = (din & k_fly[e]) != 0u;
            if (idle && fly) {
                if (d->sw_both[e] < AZOS_U8_MAX) {
                    d->sw_both[e]++;
                }
                if ((azos_u32)d->sw_both[e] == BP_DIN_BOTH_READS) {
                    HAL_FAULT_SITL(d, &r->hw, BP_FLT_DIN_SWITCH, BP_SEV_WARNING, BP_SRC_DIO, e);
                }
            } else {
                d->sw_both[e] = 0u;
                d->eng_sw[e] = fly ? (azos_u8)HAL_ENG_SW_FLY : (idle ? (azos_u8)HAL_ENG_SW_IDLE : (azos_u8)HAL_ENG_SW_OFF);
            }
            out->eng_switch[e] = d->eng_sw[e];
        }
        if (rb_on != rb_off) {
            d->rbrk_bad = 0u;
            d->rbrk = rb_on;
        } else {
            if (d->rbrk_bad < AZOS_U8_MAX) {
                d->rbrk_bad++;
            }
            if ((azos_u32)d->rbrk_bad == BP_DIN_RBRK_BAD_READS) {
                HAL_FAULT_SITL(d, &r->hw, BP_FLT_DIN_RBRK, BP_SEV_WARNING, BP_SRC_DIO,
                               din & (BP_DIN_RBRK_OFF | BP_DIN_RBRK_ON));
            }
        }
        out->rotor_brake = d->rbrk;
        st = HAL_OK;
    }
    return st;
}

/**
 * @brief Drive the servos.
 *
 * @llr LLR-HAL-BUS-154 hal_sitl_act_write shall report BP_FLT_NULL_ACT_CMD and return HAL_E_PARAM
 *      for a NULL command; otherwise queue one servo command per actuator (LLR-HAL-BUS-129) with
 *      the payload of mce_icd_cmd_encode for that actuator's MCE command (its position and the
 *      engage flag only while the command's engage is set too), set the engage-relay and pump
 *      discrete outputs and return HAL_OK.
 * @trace HLR-HAL-005, HLR-HAL-030, HLR-HAL-032, HLR-HAL-040, HLR-HAL-062
 */
hal_status_t hal_sitl_act_write(void *ctx, const hal_act_cmd_t *cmd)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st;
    if (cmd == NULL) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_NULL_ACT_CMD, BP_SEV_WARNING, BP_SRC_HAL, 0u);
        st = HAL_E_PARAM;
    } else {
        azos_u8 a;
        azos_u8 dout;
        hal_sitl_bus_service(r);
        for (a = 0u; a < HAL_ACTS; a++) {
            azos_u8 data[BP_CAN_DATA_MAX];
            hal_mce_cmd_t m = cmd->mce[a];
            if (!cmd->engage) {
                m.engage = 0u;
            }
            mce_icd_cmd_encode(&m, data);
            can_queue(r, (azos_u8)BC_ACT_CMD, a, data);
        }
        dout = (azos_u8)(r->hw.dout & (azos_u8)~(BP_DOUT_ENGAGE | BP_DOUT_AUX_PUMP));
        if (cmd->engage) {
            dout = (azos_u8)(dout | BP_DOUT_ENGAGE);
        }
        if (cmd->aux_pump) {
            dout = (azos_u8)(dout | BP_DOUT_AUX_PUMP);
        }
        r->hw.dout = dout;
        st = HAL_OK;
    }
    return st;
}

/**
 * @brief Drive the engines.
 *
 * @llr LLR-HAL-BUS-155 hal_sitl_engine_write shall report BP_FLT_NULL_ENGINE_CMD and return
 *      HAL_E_PARAM for a NULL command; otherwise send one engine command per engine
 *      (LLR-HAL-BUS-129) with the fuel demand and the starter, igniter and fuel-valve flags, and
 *      return HAL_OK.
 * @trace HLR-HAL-005, HLR-HAL-030
 */
hal_status_t hal_sitl_engine_write(void *ctx, const hal_engine_cmd_t *cmd)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st;
    if (cmd == NULL) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_NULL_ENGINE_CMD, BP_SEV_WARNING, BP_SRC_HAL, 0u);
        st = HAL_E_PARAM;
    } else {
        azos_u8 e;
        hal_sitl_bus_service(r);
        for (e = 0u; e < HAL_ENGINES; e++) {
            azos_f32 v[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
            azos_u8 flags = 0u;
            v[0] = cmd->wf[e];
            flags = (azos_u8)(flags | (cmd->starter[e] ? BP_F_ENG_STARTER : 0u));
            flags = (azos_u8)(flags | (cmd->ignition[e] ? BP_F_ENG_IGN : 0u));
            flags = (azos_u8)(flags | (cmd->fuel_valve[e] ? BP_F_ENG_VALVE : 0u));
            can_send(r, (azos_u8)BC_ENG_CMD, e, v, flags);
        }
        st = HAL_OK;
    }
    return st;
}

/**
 * @brief Read an engine's monitoring sensors.
 *
 * @llr LLR-HAL-BUS-180 hal_sitl_engine_mon_read shall report BP_FLT_NULL_ENG_MON and return
 *      HAL_E_PARAM for a NULL output or an engine not below HAL_ENGINES; otherwise give N2, fuel
 *      flow, fuel pressure and the fuel reversion flag from engine data 3 and oil temperature, chip
 *      and filter-bypass flags from engine data 2 of that engine, and return HAL_OK when engine data 3 is valid with the
 *      data-valid flag and engine data 2 with the monitoring-valid flag (LLR-HAL-BUS-128), and
 *      HAL_E_INVALID otherwise.
 * @trace HLR-HAL-002, HLR-HAL-024, HLR-HAL-060, HLR-HAL-061, HLR-ECU-016
 */
hal_status_t hal_sitl_engine_mon_read(void *ctx, azos_u8 eng, hal_engine_mon_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st;
    if ((out == NULL) || (eng >= HAL_ENGINES)) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_NULL_ENG_MON, BP_SEV_WARNING, BP_SRC_HAL, eng);
        st = HAL_E_PARAM;
    } else {
        azos_f32 v2[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
        azos_f32 v3[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
        const azos_u8 *f2 = r->drv.can[BR_ENG_DAT2 + eng].data;
        azos_bool ok2;
        azos_bool ok3;
        hal_sitl_bus_service(r);
        ok2 = can_valid(r, (azos_u8)BC_ENG_DAT2, eng, BP_F_ENG_MON_VALID);
        ok3 = can_valid(r, (azos_u8)BC_ENG_DAT3, eng, BP_F_VALID);
        bus_can_unpack((azos_u8)BC_ENG_DAT2, f2, v2);
        bus_can_unpack((azos_u8)BC_ENG_DAT3, r->drv.can[BR_ENG_DAT3 + eng].data, v3);
        out->n2 = v3[BP_ENG3_F_N2];
        out->fuel_flow = v3[BP_ENG3_F_FUEL_FLOW];
        out->fuel_press = v3[BP_ENG3_F_FUEL_PRESS];
        out->oil_temp = v2[BP_ENG2_F_OIL_TEMP];
        out->chip = (f2[BP_E2E_CTR_BYTE] & BP_F_ENG_CHIP) != 0u;
        out->filter_bypass = (f2[BP_E2E_CTR_BYTE] & BP_F_ENG_FILTER) != 0u;
        out->fuel_rev = (r->drv.can[BR_ENG_DAT3 + eng].data[BP_E2E_CTR_BYTE] & BP_F_ENG_REV) != 0u;
        st = (ok2 && ok3) ? HAL_OK : HAL_E_INVALID;
    }
    return st;
}

/**
 * @brief Send the supervision of the engine control units.
 *
 * @llr LLR-ECU-BUS-001 hal_sitl_ecu_write shall report BP_FLT_NULL_ENGINE_CMD with detail 1 and
 *      return HAL_E_PARAM for a NULL supervision; otherwise send, for each engine, the
 *      supervision message on the engine bus (LLR-HAL-BUS-129) with the collective, the NR
 *      reference and the OEI training selection as its fields, the valid, ground, idle request and
 *      start inhibit flags (docs/icd/engine-bus.md section 1.2), and return HAL_OK.
 * @trace HLR-FCS-400
 */
hal_status_t hal_sitl_ecu_write(void *ctx, const hal_ecu_sup_t *sup)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st;
    if (sup == NULL) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_NULL_ENGINE_CMD, BP_SEV_WARNING, BP_SRC_HAL, 1u);
        st = HAL_E_PARAM;
    } else {
        azos_u8 e;
        azos_u8 flags = 0u;
        azos_f32 v[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
        hal_sitl_bus_service(r);
        flags = (azos_u8)(flags | (sup->valid ? BP_F_VALID : 0u));
        flags = (azos_u8)(flags | (sup->on_ground ? BP_F_ECU_GROUND : 0u));
        flags = (azos_u8)(flags | (sup->idle_req ? BP_F_ECU_IDLE : 0u));
        flags = (azos_u8)(flags | (sup->inhibit_start ? BP_F_ECU_INHIBIT : 0u));
        v[0] = sup->coll;
        v[1] = sup->nr_ref;
        v[BP_ECU_SUP_F_SEL] = (azos_f32)sup->oei_train;
        for (e = 0u; e < HAL_ENGINES; e++) {
            can_send(r, (azos_u8)BC_ECU_SUP, e, v, flags);
        }
        st = HAL_OK;
    }
    return st;
}

/**
 * @brief Status of an engine control unit channel.
 *
 * @llr LLR-ECU-BUS-002 hal_sitl_ecu_read shall report BP_FLT_NULL_ENG_MON with detail 0x100 + 2 x
 *      engine + channel and return HAL_E_PARAM for a NULL output, an engine not below HAL_ENGINES or
 *      a channel not below BP_ECU_CH_PER_ENG; otherwise give, from status 1 and status 2 of
 *      instance 2 x engine + channel, the in control, healthy, AUTONOMOUS and topping flags, the
 *      reversion test passed and failed flags, the failure latch, the transfer valve and test
 *      running bits of the information word, the
 *      engine state, abort reason and relight count of the state word, the state, fault and
 *      information words, the fuel demand, the N2 reference and the torque margin, and return
 *      HAL_OK when both messages are fresh (LLR-HAL-BUS-127) and carry the valid flag (a channel
 *      that reports itself not valid is not a bus fault: none is reported for it), and
 *      HAL_E_INVALID otherwise.
 * @trace HLR-ECU-015, HLR-FCS-401
 */
hal_status_t hal_sitl_ecu_read(void *ctx, azos_u8 eng, azos_u8 ch, hal_ecu_status_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st;
    azos_u8 inst = (azos_u8)((eng * BP_ECU_CH_PER_ENG) + ch);
    if ((out == NULL) || (eng >= HAL_ENGINES) || (ch >= BP_ECU_CH_PER_ENG)) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_NULL_ENG_MON, BP_SEV_WARNING, BP_SRC_HAL,
                       BP_ECU_DETAIL_READ + (azos_u32)inst);
        st = HAL_E_PARAM;
    } else {
        azos_f32 v1[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
        azos_f32 v2[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
        const azos_u8 *f1 = r->drv.can[BR_ECU_STS1 + inst].data;
        const azos_u8 *f2 = r->drv.can[BR_ECU_STS2 + inst].data;
        azos_bool ok1;
        azos_bool ok2;
        azos_u16 word;
        hal_sitl_bus_service(r);
        /* fresh, and flagged valid by the channel: a channel that reports itself not valid (its
           power-up self-test, or a failed one) is a state of the unit, announced as ENG n ECU,
           not a fault of the bus */
        ok1 = can_fresh(r, (azos_u8)BC_ECU_STS1, inst) && ((f1[BP_E2E_CTR_BYTE] & BP_F_VALID) != 0u);
        ok2 = can_fresh(r, (azos_u8)BC_ECU_STS2, inst) && ((f2[BP_E2E_CTR_BYTE] & BP_F_VALID) != 0u);
        bus_can_unpack((azos_u8)BC_ECU_STS1, f1, v1);
        bus_can_unpack((azos_u8)BC_ECU_STS2, f2, v2);
        word = (azos_u16)v1[BP_ECU_STS_F_WORD];
        out->control = (f1[BP_E2E_CTR_BYTE] & BP_F_ECU_CONTROL) != 0u;
        out->healthy = (f1[BP_E2E_CTR_BYTE] & BP_F_ECU_HEALTHY) != 0u;
        out->autonomous = (f1[BP_E2E_CTR_BYTE] & BP_F_ECU_AUTO) != 0u;
        out->limiting = (f2[BP_E2E_CTR_BYTE] & BP_F_ECU_LIMIT) != 0u;
        out->rev_pass = (f2[BP_E2E_CTR_BYTE] & BP_F_ECU_REV_PASS) != 0u;
        out->rev_fail = (f2[BP_E2E_CTR_BYTE] & BP_F_ECU_REV_FAIL) != 0u;
        out->state_word = word;
        out->state = (azos_u8)(word & BP_ECU_STATE_MASK);
        out->abort_reason = (azos_u8)((word >> BP_ECU_ABORT_SHIFT) & BP_ECU_STATE_MASK);
        out->relights = (azos_u8)((word >> BP_ECU_RELIGHT_SHIFT) & BP_ECU_STATE_MASK);
        out->faults = (azos_u16)v2[BP_ECU_STS_F_WORD];
        out->info = (azos_u16)v2[BP_ECU_STS_F_WF];
        out->failed = ((azos_u32)word & BP_ECU_SW_FAILED) != 0u;
        out->rev = ((azos_u32)out->info & BP_ECU_INFO_REV) != 0u;
        out->rev_test = ((azos_u32)out->info & BP_ECU_INFO_TEST) != 0u;
        out->wf = v1[BP_ECU_STS_F_WF];
        out->nr_ref = v1[BP_ECU_STS_F_REF];
        out->tq_margin = v2[BP_ECU_STS_F_REF];
        st = (ok1 && ok2) ? HAL_OK : HAL_E_INVALID;
    }
    return st;
}

/**
 * @brief Read the transmission sensors.
 *
 * @llr LLR-HAL-BUS-181 hal_sitl_drivetrain_read shall report BP_FLT_NULL_DRIVETRAIN and return
 *      HAL_E_PARAM for a NULL output; otherwise give the main gearbox oil pressure and
 *      temperature, tail gearbox oil temperature and the two chip flags from drive train 1, the
 *      three vibration levels from drive train 2 and the main gearbox torque and the tail
 *      gearbox output speed from drive train 3,
 *      and return HAL_OK when the three messages are valid with the data-valid flag
 *      (LLR-HAL-BUS-128) and HAL_E_INVALID otherwise.
 * @trace HLR-HAL-002, HLR-HAL-024, HLR-HAL-060, HLR-HAL-061
 */
hal_status_t hal_sitl_drivetrain_read(void *ctx, hal_drivetrain_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st;
    if (out == NULL) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_NULL_DRIVETRAIN, BP_SEV_WARNING, BP_SRC_HAL, 0u);
        st = HAL_E_PARAM;
    } else {
        azos_f32 v1[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
        azos_f32 v2[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
        azos_f32 v3[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
        const azos_u8 *f1 = r->drv.can[BR_DRV1].data;
        azos_bool ok = AZOS_TRUE;
        hal_sitl_bus_service(r);
        ok = can_valid(r, (azos_u8)BC_DRV1, 0u, BP_F_VALID) && ok;
        ok = can_valid(r, (azos_u8)BC_DRV2, 0u, BP_F_VALID) && ok;
        ok = can_valid(r, (azos_u8)BC_DRV3, 0u, BP_F_VALID) && ok;
        bus_can_unpack((azos_u8)BC_DRV1, f1, v1);
        bus_can_unpack((azos_u8)BC_DRV2, r->drv.can[BR_DRV2].data, v2);
        bus_can_unpack((azos_u8)BC_DRV3, r->drv.can[BR_DRV3].data, v3);
        out->mgb_oil_press = v1[BP_DRV1_F_MGB_OIL_PRESS];
        out->mgb_oil_temp = v1[BP_DRV1_F_MGB_OIL_TEMP];
        out->tgb_oil_temp = v1[BP_DRV1_F_TGB_OIL_TEMP];
        out->vib_1r = v2[BP_DRV2_F_VIB_1R];
        out->vib_nr = v2[BP_DRV2_F_VIB_NR];
        out->vib_tr_shaft = v2[BP_DRV2_F_VIB_TR_SHAFT];
        out->mgb_torque = v3[BP_DRV3_F_MGB_TORQUE];
        out->tr_speed = v3[BP_DRV3_F_TR_SPEED];
        out->mgb_chip = (f1[BP_E2E_CTR_BYTE] & BP_F_MGB_CHIP) != 0u;
        out->tgb_chip = (f1[BP_E2E_CTR_BYTE] & BP_F_TGB_CHIP) != 0u;
        st = ok ? HAL_OK : HAL_E_INVALID;
    }
    return st;
}

/**
 * @brief Read the fuel system sensors.
 *
 * @llr LLR-HAL-BUS-182 hal_sitl_fuel_read shall report BP_FLT_NULL_FUEL and return HAL_E_PARAM
 *      for a NULL output; otherwise give the three tank quantities from fuel quantity and, for
 *      each engine e, the low-level, boost-pressure and transfer-pressure switches from bits
 *      0 + e, 2 + e and 4 + e of the fuel switch word, and return HAL_OK when both messages are
 *      valid with the data-valid flag (LLR-HAL-BUS-128) and HAL_E_INVALID otherwise.
 * @trace HLR-HAL-002, HLR-HAL-024, HLR-HAL-060, HLR-HAL-061
 */
hal_status_t hal_sitl_fuel_read(void *ctx, hal_fuel_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st;
    if (out == NULL) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_NULL_FUEL, BP_SEV_WARNING, BP_SRC_HAL, 0u);
        st = HAL_E_PARAM;
    } else {
        azos_f32 v1[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
        azos_f32 v2[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
        azos_bool ok = AZOS_TRUE;
        azos_u32 sw;
        azos_u8 i;
        hal_sitl_bus_service(r);
        ok = can_valid(r, (azos_u8)BC_FUEL1, 0u, BP_F_VALID) && ok;
        ok = can_valid(r, (azos_u8)BC_FUEL2, 0u, BP_F_VALID) && ok;
        bus_can_unpack((azos_u8)BC_FUEL1, r->drv.can[BR_FUEL1].data, v1);
        bus_can_unpack((azos_u8)BC_FUEL2, r->drv.can[BR_FUEL2].data, v2);
        for (i = 0u; i < HAL_FUEL_TANKS; i++) {
            out->qty[i] = v1[i];
        }
        sw = (azos_u32)v2[0];
        for (i = 0u; i < HAL_ENGINES; i++) {
            out->low_level[i] = (sw & ((azos_u32)BP_FUEL_LOW_BIT << i)) != 0u;
            out->boost_press[i] = (sw & ((azos_u32)BP_FUEL_BOOST_BIT << i)) != 0u;
            out->xfer_press[i] = (sw & ((azos_u32)BP_FUEL_XFER_BIT << i)) != 0u;
        }
        st = ok ? HAL_OK : HAL_E_INVALID;
    }
    return st;
}

/**
 * @brief Read the magnetometer.
 *
 * @llr LLR-HAL-BUS-183 hal_sitl_mag_read shall report BP_FLT_NULL_MAG and return HAL_E_PARAM for a
 *      NULL output; otherwise give the field of the last good magnetometer frame
 *      (LLR-HAL-BUS-133) and return HAL_OK when that frame is at most 30 ms old and the device
 *      status is not failed, and HAL_E_INVALID otherwise.
 * @trace HLR-HAL-002, HLR-HAL-026, HLR-HAL-064
 */
hal_status_t hal_sitl_mag_read(void *ctx, hal_mag_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_sitl_drv_t *d = &r->drv;
    hal_status_t st;
    if (out == NULL) {
        HAL_FAULT_SITL(d, &r->hw, BP_FLT_NULL_MAG, BP_SEV_WARNING, BP_SRC_HAL, 0u);
        st = HAL_E_PARAM;
    } else {
        azos_bool ok;
        hal_sitl_bus_service(r);
        out->bx = d->mag_nt[0];
        out->by = d->mag_nt[1];
        out->bz = d->mag_nt[BP_ADIS_AXES - 1u];
        ok = d->mag_have && !d->mag_bad && (age(r, d->mag_ok_us) <= BP_MAG_FRESH_US);
        st = ok ? HAL_OK : HAL_E_INVALID;
    }
    return st;
}

/**
 * @brief Read the flight-management route.
 *
 * @llr LLR-HAL-BUS-184 hal_sitl_route_read shall report BP_FLT_NULL_ROUTE and return HAL_E_PARAM
 *      for a NULL output; otherwise give the last route assembled from the mission data loader's
 *      segments (LLR-HAL-BUS-174) and return HAL_OK while the route message is fresh
 *      (LLR-HAL-BUS-127) and a route has been assembled, and HAL_E_INVALID otherwise.
 * @trace HLR-HAL-002, HLR-HAL-065, HLR-FCS-121
 */
hal_status_t hal_sitl_route_read(void *ctx, hal_route_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st;
    if (out == NULL) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_NULL_ROUTE, BP_SEV_WARNING, BP_SRC_HAL, 0u);
        st = HAL_E_PARAM;
    } else {
        azos_bool ok;
        hal_sitl_bus_service(r);
        ok = can_fresh(r, (azos_u8)BC_ROUTE, 0u) && r->drv.route.have;
        *out = r->drv.route.route;
        st = ok ? HAL_OK : HAL_E_INVALID;
    }
    return st;
}

/**
 * @brief Read the obstacle list.
 *
 * @llr LLR-HAL-BUS-187 hal_sitl_obstacles_read shall report BP_FLT_NULL_OBST and return
 *      HAL_E_PARAM for a NULL output; otherwise give the last obstacle list accepted from the
 *      mission data loader's segments (LLR-HAL-BUS-186) and return HAL_OK while the obstacle
 *      message is fresh (LLR-HAL-BUS-127), a list has been accepted and none refused since, and
 *      HAL_E_INVALID otherwise.
 * @trace HLR-HAL-002, HLR-HAL-068
 */
hal_status_t hal_sitl_obstacles_read(void *ctx, hal_obstacles_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st;
    if (out == NULL) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_NULL_OBST, BP_SEV_WARNING, BP_SRC_HAL, 0u);
        st = HAL_E_PARAM;
    } else {
        azos_bool ok;
        hal_sitl_bus_service(r);
        ok = can_fresh(r, (azos_u8)BC_OBST, 0u) && r->drv.obst.have;
        *out = r->drv.obst.list;
        st = ok ? HAL_OK : HAL_E_INVALID;
    }
    return st;
}

/**
 * @brief Value of one instance of a one-field CAN message, and whether it is valid.
 *
 * @llr LLR-HAL-ELEC-003 elec_value shall give the field of the message instance (0 until one is
 *      received) and return true when the message is valid with the data-valid flag
 *      (LLR-HAL-BUS-128).
 * @trace HLR-HAL-024, HLR-HAL-080
 */
static azos_bool elec_value(hal_sitl_io_t *r, azos_u8 def, azos_u8 inst, azos_f32 *out)
{
    azos_f32 v[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
    azos_bool ok = can_valid(r, def, inst, BP_F_VALID);
    bus_can_unpack(def, r->drv.can[bus_can_defs[def].first + inst].data, v);
    *out = v[0];
    return ok;
}

/**
 * @brief Read the aircraft's electrical power system.
 *
 * @llr LLR-HAL-ELEC-001 hal_sitl_elec_read shall report BP_FLT_NULL_ELEC and return HAL_E_PARAM
 *      for a NULL output; otherwise give the DC BUS 1, DC BUS 2, essential bus and battery bus
 *      voltages from the four electrical voltage messages, the generator 1, generator 2 and
 *      battery currents from the three electrical current messages, the battery state of charge
 *      and the status word from their messages, and return HAL_OK when the nine messages are
 *      valid (LLR-HAL-ELEC-003) and HAL_E_INVALID otherwise.
 * @trace HLR-HAL-002, HLR-HAL-024, HLR-HAL-060, HLR-HAL-080
 */
hal_status_t hal_sitl_elec_read(void *ctx, hal_elec_t *out)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st;
    if (out == NULL) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_NULL_ELEC, BP_SEV_WARNING, BP_SRC_HAL, 0u);
        st = HAL_E_PARAM;
    } else {
        azos_f32 word = 0.0f;
        azos_bool ok = AZOS_TRUE;
        hal_sitl_bus_service(r);
        ok = elec_value(r, (azos_u8)BC_ELEC_V, (azos_u8)BP_ELEC_V_BUS1, &out->bus_volts[HAL_ELEC_BUS1]) && ok;
        ok = elec_value(r, (azos_u8)BC_ELEC_V, (azos_u8)BP_ELEC_V_BUS2, &out->bus_volts[HAL_ELEC_BUS2]) && ok;
        ok = elec_value(r, (azos_u8)BC_ELEC_V, (azos_u8)BP_ELEC_V_ESS, &out->bus_volts[HAL_ELEC_ESS]) && ok;
        ok = elec_value(r, (azos_u8)BC_ELEC_V, (azos_u8)BP_ELEC_V_BATT, &out->bat_volts) && ok;
        ok = elec_value(r, (azos_u8)BC_ELEC_A, (azos_u8)BP_ELEC_A_GEN1, &out->gen_amps[0]) && ok;
        ok = elec_value(r, (azos_u8)BC_ELEC_A, (azos_u8)BP_ELEC_A_GEN2, &out->gen_amps[1]) && ok;
        ok = elec_value(r, (azos_u8)BC_ELEC_A, (azos_u8)BP_ELEC_A_BAT, &out->bat_amps) && ok;
        ok = elec_value(r, (azos_u8)BC_ELEC_SOC, 0u, &out->bat_soc) && ok;
        ok = elec_value(r, (azos_u8)BC_ELEC_ST, 0u, &word) && ok;
        out->status = (azos_u16)word;
        st = ok ? HAL_OK : HAL_E_INVALID;
    }
    return st;
}

/**
 * @brief Broadcast a CCDL message.
 *
 * @llr LLR-HAL-BUS-156 hal_sitl_ccdl_send shall report BP_FLT_CCDL_SEND_PARAM and return
 *      HAL_E_PARAM for a NULL message, a channel not below HAL_CCDL_CHANNELS or a length above
 *      HAL_CCDL_MAX; otherwise keep the message in the channel's transmit mailbox (read by the
 *      vote-out hardware), frame it (LLR-HAL-HDLC-002, address 0xA0 + lane) into the UART transmit
 *      FIFO and return HAL_OK, or report BP_FLT_CCDL_TXFULL and return HAL_E_HW when the FIFO has
 *      no room for the whole frame.
 * @trace HLR-HAL-006, HLR-HAL-025, HLR-HAL-035
 */
hal_status_t hal_sitl_ccdl_send(void *ctx, azos_u8 ch, const void *msg, azos_u16 len)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st;
    if ((msg == NULL) || (ch >= HAL_CCDL_CHANNELS) || (len > HAL_CCDL_MAX)) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_CCDL_SEND_PARAM, BP_SEV_WARNING, BP_SRC_HAL, len);
        st = HAL_E_PARAM;
    } else {
        hal_sitl_mailbox_t *m = &r->ccdl_tx[ch];
        azos_u8 wire[BP_HDLC_WIRE_MAX];
        azos_u16 n;
        azos_u16 i;
        hal_sitl_bus_service(r);
        (void)memcpy(m->data, msg, len);
        m->len = len;
        m->count++;
        n = hdlc_encode((azos_u8)(BP_HDLC_ADDR_BASE + r->lane_id), ch, m->data, len, wire, (azos_u16)BP_HDLC_WIRE_MAX);
        if ((n == 0u) || (((azos_u32)r->hw.ccdl_tx.n + n) > BP_CCDL_FIFO)) {
            HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_CCDL_TXFULL, BP_SEV_WARNING, BP_SRC_CCDL, ch);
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
 * @llr LLR-HAL-BUS-157 hal_sitl_ccdl_recv shall report BP_FLT_CCDL_RECV_PARAM and return
 *      HAL_E_PARAM for NULL pointers or a lane or channel out of range; otherwise service the
 *      receivers and return HAL_E_INVALID when the lane's channel mailbox is empty or (reporting
 *      BP_FLT_CCDL_RX_SIZE) larger than the buffer, and otherwise copy the latest message, give its
 *      length and return HAL_OK.
 * @trace HLR-HAL-006, HLR-HAL-025
 */
hal_status_t hal_sitl_ccdl_recv(void *ctx, azos_u8 from, azos_u8 ch, void *buf, azos_u16 size, azos_u16 *len)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st;
    if ((buf == NULL) || (len == NULL) || (from >= HAL_LANES) || (ch >= HAL_CCDL_CHANNELS)) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_CCDL_RECV_PARAM, BP_SEV_WARNING, BP_SRC_HAL, from);
        st = HAL_E_PARAM;
    } else {
        const hal_sitl_mailbox_t *m = &r->ccdl_rx[from][ch];
        hal_sitl_bus_service(r);
        *len = 0u;
        if (m->len == 0u) {
            st = HAL_E_INVALID; /* rules: allow FAULT -- no message yet, not a failure */
        } else if (m->len > size) {
            HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_CCDL_RX_SIZE, BP_SEV_WARNING, BP_SRC_CCDL, m->len);
            st = HAL_E_INVALID;
        } else {
            (void)memcpy(buf, m->data, m->len);
            *len = m->len;
            st = HAL_OK;
        }
    }
    return st;
}

/**
 * @brief Latest report of the vision computer.
 *
 * @llr LLR-HAL-BUS-301 hal_sitl_vis_recv shall report BP_FLT_NULL_VIS and return HAL_E_PARAM for
 *      NULL pointers; otherwise
 *      service the receivers and return HAL_E_INVALID when no report has been received or (with
 *      the count) when it is larger than the buffer, and otherwise copy the latest report, give
 *      its length and the number of reports received and return HAL_OK; either way it shall
 *      give the number of frame ends of the link refused since start.
 * @trace HLR-HAL-102
 */
hal_status_t hal_sitl_vis_recv(void *ctx, azos_u8 *buf, azos_u16 size, azos_u16 *len, azos_u32 *count, azos_u32 *refused)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st;
    if ((buf == NULL) || (len == NULL) || (count == NULL) || (refused == NULL)) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_NULL_VIS, BP_SEV_WARNING, BP_SRC_HAL, 0u);
        st = HAL_E_PARAM;
    } else {
        hal_sitl_bus_service(r);
        *len = 0u;
        *count = r->vis_rx.count;
        *refused = r->vis_bad;
        if ((r->vis_rx.len == 0u) || (r->vis_rx.len > size)) {
            st = HAL_E_INVALID; /* rules: allow FAULT -- no report yet, not a failure */
        } else {
            (void)memcpy(buf, r->vis_rx.data, r->vis_rx.len);
            *len = r->vis_rx.len;
            st = HAL_OK;
        }
    }
    return st;
}

/**
 * @brief Access the FRAM.
 *
 * @llr LLR-HAL-BUS-158 fram_access shall return HAL_E_PARAM for a NULL buffer or a range outside
 *      the 8 KiB FRAM (reporting BP_FLT_NULL_NVM for the buffer and BP_FLT_NVM_RANGE for the range); otherwise transfer the bytes in
 *      transactions of at most 64 bytes (LLR-HAL-I2C-002, writes copied through a local buffer)
 *      and return HAL_E_HW when a transaction fails and HAL_OK otherwise; after a write it shall
 *      read back every page it touched and learn its CRC (LLR-HAL-BUS-139).
 * @trace HLR-HAL-007, HLR-HAL-029, HLR-HAL-035
 */
static hal_status_t fram_access(hal_sitl_io_t *r, azos_u32 addr, azos_u8 *rd, const azos_u8 *wr, azos_u32 len)
{
    hal_sitl_drv_t *d = &r->drv;
    hal_status_t st;
    if ((rd == NULL) && (wr == NULL)) {
        HAL_FAULT_SITL(d, &r->hw, BP_FLT_NULL_NVM, BP_SEV_WARNING, BP_SRC_HAL, addr);
        st = HAL_E_PARAM;
    } else if ((addr > BP_FRAM_SIZE) || (len > (BP_FRAM_SIZE - addr))) {
        HAL_FAULT_SITL(d, &r->hw, BP_FLT_NVM_RANGE, BP_SEV_WARNING, BP_SRC_I2C, addr);
        st = HAL_E_PARAM;
    } else {
        azos_u8 hdr[BP_FRAM_ADDR_BYTES];
        azos_u8 chunk[BP_FRAM_CHUNK];
        hal_i2c_msg_t m[BP_I2C_MSG_MAX];
        azos_u32 off = 0u;
        azos_bool ok = AZOS_TRUE;
        hal_sitl_bus_service(r);
        while (ok && (off < len)) {
            azos_u16 n = (azos_u16)(((len - off) < BP_FRAM_CHUNK) ? (len - off) : BP_FRAM_CHUNK);
            azos_u16 mem = (azos_u16)(addr + off);
            if (rd != NULL) {
                i2c_fram_msgs(m, hdr, mem, &rd[off], n, AZOS_TRUE);
            } else {
                (void)memcpy(chunk, &wr[off], n);
                i2c_fram_msgs(m, hdr, mem, chunk, n, AZOS_FALSE);
            }
            ok = i2c_xfer(r, m, BP_I2C_MSG_MAX);
            off += n;
        }
        if ((wr != NULL) && (len > 0u)) {
            azos_u32 p;
            for (p = addr / BP_FRAM_PAGE; p <= ((addr + len - 1u) / BP_FRAM_PAGE); p++) {
                d->page_known = (azos_u8)(d->page_known & (azos_u8)~(1u << p));
                (void)nvm_page_check(r, (azos_u8)p);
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
void hal_sitl_nvm_written(hal_sitl_io_t *r, azos_u32 addr, azos_u32 len)
{
    hal_sitl_drv_t *d = &r->drv;
    if ((len > 0u) && (addr < BP_FRAM_SIZE)) {
        azos_u32 last = ((len - 1u) < (BP_FRAM_SIZE - 1u - addr)) ? (addr + len - 1u) : (BP_FRAM_SIZE - 1u);
        azos_u32 p;
        for (p = addr / BP_FRAM_PAGE; p <= (last / BP_FRAM_PAGE); p++) {
            d->page_known = (azos_u8)(d->page_known & (azos_u8)~(1u << p));
        }
    }
}

/**
 * @brief Read NVM.
 *
 * @llr LLR-HAL-BUS-159 hal_sitl_nvm_read shall read the bytes from the FRAM (LLR-HAL-BUS-158).
 * @trace HLR-HAL-007, HLR-HAL-029
 */
hal_status_t hal_sitl_nvm_read(void *ctx, azos_u32 addr, void *buf, azos_u32 len)
{
    return fram_access(regs(ctx), addr, (azos_u8 *)buf, NULL, len);
}

/**
 * @brief Write NVM.
 *
 * @llr LLR-HAL-BUS-160 hal_sitl_nvm_write shall write the bytes to the FRAM (LLR-HAL-BUS-158).
 * @trace HLR-HAL-007, HLR-HAL-029
 */
hal_status_t hal_sitl_nvm_write(void *ctx, azos_u32 addr, const void *buf, azos_u32 len)
{
    return fram_access(regs(ctx), addr, NULL, (const azos_u8 *)buf, len);
}

/**
 * @brief Analog and discrete wrap-around test (power-up BIT).
 *
 * @llr LLR-HAL-BUS-161 hal_sitl_bit_io shall return HAL_E_HW when I/O failure is injected
 *      (reporting BP_FLT_BIT_IO), the
 *      power monitor's manufacturer ID is not 0x5449 or the temperature sensor's device ID is
 *      not 0x117 (each wrong ID reporting BP_FLT_I2C_ID), or the analogue-input frame is not
 *      good (LLR-HAL-BUS-132), and HAL_OK otherwise.
 * @trace HLR-HAL-003, HLR-HAL-028, HLR-HAL-035
 */
hal_status_t hal_sitl_bit_io(void *ctx)
{
    hal_sitl_io_t *r = regs(ctx);
    azos_u16 id = 0u;
    hal_status_t st = HAL_OK;
    hal_sitl_bus_service(r);
    if (r->fail_io) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_BIT_IO, BP_SEV_FAULT, BP_SRC_HAL, 0u);
        st = HAL_E_HW;
    }
    if (!i2c_reg(r, BP_I2C_ADDR_INA226, BP_INA226_MFG, &id) || (id != BP_INA226_MFG_ID)) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_I2C_ID, BP_SEV_FAULT, BP_SRC_I2C, BP_I2C_ADDR_INA226);
        st = HAL_E_HW;
    }
    if (!i2c_reg(r, BP_I2C_ADDR_TMP117, BP_TMP117_ID, &id) || ((id & BP_TMP117_ID_MASK) != BP_TMP117_DEV_ID)) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_I2C_ID, BP_SEV_FAULT, BP_SRC_I2C, BP_I2C_ADDR_TMP117);
        st = HAL_E_HW;
    }
    if (!ain_sample(r)) {
        st = HAL_E_HW; /* rules: allow FAULT -- ain_sample recorded BP_FLT_AIN_XFER, _CRC or _STATUS */
    }
    return st;
}

/**
 * @brief Drive the crew annunciators.
 *
 * @llr LLR-HAL-BUS-162 hal_sitl_annunc_write shall report BP_FLT_NULL_ANNUNC and return HAL_E_PARAM
 *      for a NULL argument; otherwise copy the annunciator outputs to their register, set the
 *      MASTER WARNING and MASTER CAUTION discrete outputs and return HAL_OK.
 * @trace HLR-HAL-008, HLR-HAL-031
 */
hal_status_t hal_sitl_annunc_write(void *ctx, const hal_annunc_t *a)
{
    hal_sitl_io_t *r = regs(ctx);
    hal_status_t st;
    if (a == NULL) {
        HAL_FAULT_SITL(&r->drv, &r->hw, BP_FLT_NULL_ANNUNC, BP_SEV_WARNING, BP_SRC_HAL, 0u);
        st = HAL_E_PARAM;
    } else {
        azos_u8 dout = (azos_u8)(r->hw.dout & (azos_u8)~(BP_DOUT_MW | BP_DOUT_MC));
        r->annunc = *a;
        if (a->master_warning) {
            dout = (azos_u8)(dout | BP_DOUT_MW);
        }
        if (a->master_caution) {
            dout = (azos_u8)(dout | BP_DOUT_MC);
        }
        r->hw.dout = dout;
        st = HAL_OK;
    }
    return st;
}
