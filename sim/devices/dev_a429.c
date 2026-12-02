/**
 * @file dev_a429.c
 * @brief ARINC 429 transmitters of a lane's sensor LRUs (AHRS, air data computer with the raw
 *        probe pressures, temperature and heater currents of its air data module, radar
 *        altimeter, GNSS receiver) and the lane's own output looped back to its wrap-around
 *        receiver. Words are scheduled at the catalogue rates, serialised on the line (36 bit
 *        times each) and delivered to the receiver when their transmission has ended. See buses.h.
 */
#include <math.h>
#include <string.h>

#include "a429.h"
#include "buses.h"
#include "world.h"

/** Bit times of a word on a receiver's line, us. */
static uint64_t word_us(uint8_t ch)
{
    uint32_t bps = (ch == BP_A429_CH_RA) ? BP_A429_LS_BPS : BP_A429_HS_BPS;
    return (uint64_t)BP_A429_WORD_BITS * DP_US_PER_S_U / bps;
}

/** Failure-warning SSM of a catalogue format. */
static uint8_t ssm_fail(uint8_t fmt)
{
    if (fmt == BP_A429_FMT_DIS) {
        return BP_A429_DIS_FW;
    }
    return (fmt == BP_A429_FMT_BCD) ? BP_A429_DIS_FT : BP_A429_SSM_FW;
}

/** Put a word of catalogue entry idx (BA_N: none) on a line, applying the line's injected fault. */
static void line_put(world_t *w, uint8_t lane, uint8_t ch, uint32_t word, uint8_t idx, uint64_t now)
{
    uint8_t fmt = (idx < (uint8_t)BA_N) ? bus_a429_defs[idx].fmt : BP_A429_FMT_DIS;
    bool has_sdi = (idx < (uint8_t)BA_N) && (bus_a429_defs[idx].sdi != 0u);
    dev_lane_t *d = &w->bus.lane[lane];
    dev_a429_line_t *ln = &d->a429[ch];
    const bus_fault_t *f = &d->f[ch];
    uint64_t start = (ln->busy_us > now) ? ln->busy_us : now;
    uint64_t t_end = start + word_us(ch);
    uint8_t bytes[sizeof(uint32_t)];
    uint8_t k;
    bool err = false;
    if (f->kind == BF_OFF) {
        return;
    }
    ln->busy_us = t_end;
    if (f->kind == BF_LABEL) {
        word = a429_word((uint8_t)(a429_label(word) ^ BP_A429_LABEL_FAULT), a429_sdi(word), word, a429_ssm(word));
    } else if (f->kind == BF_SSM) {
        word = a429_word(a429_label(word), a429_sdi(word), word, ssm_fail(fmt));
    } else if ((f->kind == BF_NCD) && (fmt != BP_A429_FMT_DIS) && (fmt != BP_A429_FMT_BCD)) {
        /* a sensor without a measurement: BNR words with SSM no computed data */
        word = a429_word(a429_label(word), a429_sdi(word), word, BP_A429_SSM_NCD);
    } else if (f->kind == BF_SDI && has_sdi) {
        uint8_t sdi = (uint8_t)(((a429_sdi(word) % HAL_LANES) + 1u) & BP_A429_SDI_MASK);
        word = a429_word(a429_label(word), sdi, word & ~((uint32_t)BP_A429_SDI_MASK << BP_A429_SDI_SHIFT), a429_ssm(word));
    }
    for (k = 0; k < sizeof(uint32_t); k++) {
        bytes[k] = (uint8_t)(word >> (DP_BYTE_BITS * k));
    }
    if (f->kind == BF_BER && dev_flip_bits(&w->bus, f->value, bytes, DP_A429_BITS) > 0u) {
        err = true;
        word = 0u;
        for (k = 0; k < sizeof(uint32_t); k++) {
            word |= (uint32_t)bytes[k] << (DP_BYTE_BITS * k);
        }
    }
    dev_stat(d, ch, BP_A429_WORD_BITS, err);
    busmon_add(&w->bus, t_end, lane, ch, a429_label(word), bytes, (uint8_t)sizeof(uint32_t), !a429_parity_ok(word));
    if (f->kind == BF_DROP && dev_hit(&w->bus, f->value)) {
        return;
    }
    if (ln->n < DP_A429_QUEUE) {
        uint8_t at = (uint8_t)((ln->head + ln->n) % DP_A429_QUEUE);
        ln->q[at].word = word;
        ln->q[at].t_end = t_end;
        ln->n++;
    }
}

/** SSM of the GNSS labels: no computed data while the receiver has no fix (acquisition or an
 *  outage of the sensor model, sim/sensors.c), failure warning when the receiver is failed by an
 *  injected sensor fault. */
static uint8_t gnss_ssm(const world_t *w, uint8_t lane)
{
    const sim_lane_t *L = &w->lane[lane];
    uint8_t ssm = BP_A429_SSM_NO;
    if (!L->io.gnss_ok) {
        ssm = (L->sf[SF_GNSS].mode == FM_INVALID) ? BP_A429_SSM_FW : BP_A429_SSM_NCD;
    }
    return ssm;
}

/** SSM of the radio height: normal while tracking, failure warning while the injected fault makes
    it invalid, otherwise no computed data (out of track: above its range or at a steep attitude). */
static uint8_t ra_ssm(const world_t *w, uint8_t lane)
{
    const sim_lane_t *L = &w->lane[lane];
    uint8_t ssm = BP_A429_SSM_NO;
    if (!L->io.radalt_ok) {
        ssm = (L->sf[SF_RADALT].mode == FM_INVALID) ? BP_A429_SSM_FW : BP_A429_SSM_NCD;
    }
    return ssm;
}

/** Word of a catalogue label from the lane's device values. */
static uint32_t label_word(world_t *w, uint8_t lane, uint8_t idx)
{
    const hal_sitl_io_t *io = &w->lane[lane].io;
    const bus_a429_def_t *def = &bus_a429_defs[idx];
    uint8_t air = io->air_ok ? BP_A429_SSM_NO : BP_A429_SSM_FW;
    uint8_t sdi = (uint8_t)(lane + BP_A429_SDI_BASE);
    uint8_t ssm = BP_A429_SSM_NO;
    double v = 0.0;
    switch (idx) {
    case BA_PITCH: v = (double)io->ahrs.theta * DP_R2D; ssm = io->ahrs_ok ? BP_A429_SSM_NO : BP_A429_SSM_FW; break;
    case BA_ROLL: v = (double)io->ahrs.phi * DP_R2D; ssm = io->ahrs_ok ? BP_A429_SSM_NO : BP_A429_SSM_FW; break;
    case BA_THDG:
        v = (double)io->ahrs.psi * DP_R2D;
        v = (v > DP_HALF_TURN_DEG) ? v - DP_FULL_TURN_DEG : v;
        ssm = io->ahrs_ok ? BP_A429_SSM_NO : BP_A429_SSM_FW;
        break;
    case BA_PALT: v = (double)io->air.baro_alt * DP_M_TO_FT; ssm = io->air_ok ? BP_A429_SSM_NO : BP_A429_SSM_FW; break;
    case BA_CAS: v = (double)io->air.ias * DP_MPS_TO_KT; ssm = io->air_ok ? BP_A429_SSM_NO : BP_A429_SSM_FW; break;
    case BA_ALTR: v = (double)io->air.baro_rate * DP_MPS_TO_FPM; ssm = io->air_ok ? BP_A429_SSM_NO : BP_A429_SSM_FW; break;
    case BA_PT: v = (double)io->air.p_total * DP_PA_TO_HPA; ssm = air; break;
    case BA_PS: v = (double)io->air.p_static * DP_PA_TO_HPA; ssm = air; break;
    case BA_TAT: v = (double)io->air.tat; ssm = air; break;
    case BA_PHEAT: v = (double)io->air.pitot_heat_a; ssm = air; break;
    case BA_THEAT: v = (double)io->air.tat_heat_a; ssm = air; break;
    case BA_RALT: v = (double)io->radalt.height * DP_M_TO_FT; ssm = ra_ssm(w, lane); break;
    case BA_GALT: v = (double)io->gnss.alt * DP_M_TO_FT; ssm = gnss_ssm(w, lane); break;
    case BA_GVNS: v = (double)io->gnss.vel_n * DP_MPS_TO_KT; ssm = gnss_ssm(w, lane); break;
    case BA_GVEW: v = (double)io->gnss.vel_e * DP_MPS_TO_KT; ssm = gnss_ssm(w, lane); break;
    case BA_GVZ: v = -(double)io->gnss.vel_d * DP_MPS_TO_FPM; ssm = gnss_ssm(w, lane); break;
    case BA_MVAR: v = (double)io->gnss.mag_var * DP_R2D; ssm = gnss_ssm(w, lane); break;
    case BA_GLAT: case BA_GLATF: case BA_GLON: case BA_GLONF: {
        bool lat = (idx == BA_GLAT) || (idx == BA_GLATF);
        /* the receiver's position as its 32-bit position code (WGS-84, pi / 2^31 rad a code) */
        uint32_t c32 = (uint32_t)(lat ? io->gnss.pos.lat : io->gnss.pos.lon);
        ssm = gnss_ssm(w, lane);
        if (idx == BA_GLATF || idx == BA_GLONF) {
            return a429_word(def->label, sdi, (c32 & BP_POS_FINE_MASK) << BP_POS_FINE_LSB, ssm);
        }
        return a429_word(def->label, 0u, a429_bnr_bits((int32_t)c32 >> BP_POS_FINE_BITS, BP_POS_SIG), ssm);
    }
    case BA_UTC: {
        double hours = fmod(w->env.hour + (double)w->us / DP_US_PER_S / DP_S_PER_H, DP_HOURS_PER_DAY);
        uint32_t tenths = (uint32_t)(hours * DP_MIN_PER_H * DP_TENTHS);
        uint32_t hh = tenths / (uint32_t)(DP_MIN_PER_H * DP_TENTHS);
        uint32_t mm = (tenths / (uint32_t)DP_TENTHS) % (uint32_t)DP_MIN_PER_H;
        uint8_t dig[BP_UTC_DIGITS];
        dig[DP_UTC_H10] = (uint8_t)(hh / DP_DEC);
        dig[DP_UTC_H1] = (uint8_t)(hh % DP_DEC);
        dig[DP_UTC_M10] = (uint8_t)(mm / DP_DEC);
        dig[DP_UTC_M1] = (uint8_t)(mm % DP_DEC);
        dig[DP_UTC_TENTHS] = (uint8_t)(tenths % DP_DEC);
        return a429_word(def->label, sdi, a429_bcd_bits(dig, BP_UTC_DIGITS), BP_A429_BCD_PLUS);
    }
    default:
        break;
    }
    return bus_a429_bnr_word(idx, (float)v, sdi, ssm);
}

/** Garbage word of a babbling transmitter (good parity, label outside the catalogue). */
static uint32_t babble_word(world_t *w)
{
    uint32_t data = (uint32_t)(dev_rand(&w->bus) * DP_WORD_RANGE);
    return a429_word(DP_A429_BABBLE_LABEL, 0u, data, (uint8_t)(data >> BP_A429_SSM_SHIFT));
}

void dev_a429_pre(void *world, uint8_t lane)
{
    world_t *w = (world_t *)world;
    dev_lane_t *d = &w->bus.lane[lane];
    hal_sitl_hw_t *hw = &w->lane[lane].io.hw;
    uint64_t now = w->us;
    uint8_t i, ch;
    bool gnss_due;
    if (!d->a429_inited) {
        d->a429_inited = true;
        for (i = 0; i < (uint8_t)BA_MAINT; i++) {
            uint32_t p = bus_a429_defs[i].period_us;
            d->a429_next[i] = ((now / p) + 1u) * p;
        }
    }
    /* Periodic labels (GNSS fix words are sent as one burst per new fix). */
    for (i = 0; i < (uint8_t)BA_MAINT; i++) {
        const bus_a429_def_t *def = &bus_a429_defs[i];
        if (def->ch == BP_A429_CH_GNSS && i != BA_UTC) {
            continue;
        }
        if (now >= d->a429_next[i]) {
            line_put(w, lane, def->ch, label_word(w, lane, i), i, now);
            d->a429_next[i] += def->period_us;
            if (d->a429_next[i] <= now) {
                d->a429_next[i] = now + def->period_us;
            }
        }
    }
    {
        const hal_sitl_io_t *io = &w->lane[lane].io;
        uint64_t since = now - d->gnss_us;
        bool changed = memcmp(&io->gnss, &d->gnss_sent, sizeof(io->gnss)) != 0;
        gnss_due = (since >= BP_GNSS_PERIOD_US) || (changed && since >= DP_GNSS_MIN_US);
        if (gnss_due) {
            d->gnss_us = now;
            d->gnss_sent = io->gnss;
            for (i = 0; i < (uint8_t)BA_MAINT; i++) {
                if (bus_a429_defs[i].ch == BP_A429_CH_GNSS && i != BA_UTC) {
                    line_put(w, lane, BP_A429_CH_GNSS, label_word(w, lane, i), i, now);
                }
            }
        }
    }
    /* Babbling transmitters fill every idle bit time with garbage. */
    for (ch = 0; ch < BP_A429_CH_WRAP; ch++) {
        if (d->f[ch].kind == BF_BABBLE) {
            while (d->a429[ch].busy_us < now + WORLD_STEP_US && d->a429[ch].n < DP_A429_QUEUE) {
                line_put(w, lane, ch, babble_word(w), (uint8_t)BA_N, now);
            }
        }
    }
    /* Words whose transmission has ended reach the receivers. */
    for (ch = 0; ch < BP_A429_RX_CH; ch++) {
        dev_a429_line_t *ln = &d->a429[ch];
        while (ln->n > 0u && ln->q[ln->head].t_end <= now) {
            (void)hal_sitl_a429_rx_push(hw, ch, ln->q[ln->head].word, (uint32_t)ln->q[ln->head].t_end);
            ln->head = (uint8_t)((ln->head + 1u) % DP_A429_QUEUE);
            ln->n--;
        }
    }
}

void dev_a429_prime(void *world, uint8_t lane)
{
    world_t *w = (world_t *)world;
    dev_lane_t *d = &w->bus.lane[lane];
    hal_sitl_hw_t *hw = &w->lane[lane].io.hw;
    uint8_t i;
    /* The receivers were enabled by the boot ROM before the application started: each holds the
     * latest word of every label its LRU transmits. */
    for (i = 0; i < (uint8_t)BA_MAINT; i++) {
        const bus_a429_def_t *def = &bus_a429_defs[i];
        if (d->f[def->ch].kind != BF_OFF) {
            (void)hal_sitl_a429_rx_push(hw, def->ch, label_word(w, lane, i), (uint32_t)w->us);
        }
    }
    d->gnss_us = w->us;
    d->gnss_sent = w->lane[lane].io.gnss;
}

void dev_a429_out(void *world, uint8_t lane)
{
    world_t *w = (world_t *)world;
    hal_sitl_hw_t *hw = &w->lane[lane].io.hw;
    uint32_t word = 0u;
    while (hal_sitl_a429_tx_pop(hw, &word)) {
        line_put(w, lane, BP_A429_CH_WRAP, word, (uint8_t)BA_MAINT, w->us);
    }
}
