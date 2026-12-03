/**
 * @file fcs_cond.c
 * @brief Input conditioning for noise tolerance (partition P0, with the fault report in P2):
 *        rotor notch and low-pass filters, raw air-data computation, raw-sensor monitors,
 *        inceptor spike filter, pilot-input dead band with hysteresis, button debounce, and the
 *        persistence of invalid indications. Design: docs/design/noise-models.md.
 */
#include <math.h>
#include <string.h>

#include "fcs_fault_log.h"
#include "fcs_internal.h"
#include "fcs_util.h"

#define AZOS_FILE_ID AZOS_FILE_FCS_COND

/* The index enumerations of fcs_cond.h match the sizes of the parameter database. */
AZOS_STATIC_ASSERT(((azos_u32)CND_IMU_AZ + 1u) == FCP_IMU_N, cnd_imu_count);
AZOS_STATIC_ASSERT((azos_u32)CND_IMU_AX == FCP_IMU_ACC0, cnd_imu_acc0);
AZOS_STATIC_ASSERT(((azos_u32)CND_INC_PED + 1u) == FCP_INC_N, cnd_inc_count);
AZOS_STATIC_ASSERT(((azos_u32)CND_MAG_Z + 1u) == FCP_MAG_N, cnd_mag_count);

/* ---- Digital filters ------------------------------------------------------------------------ */

/**
 * @brief Second-order Butterworth low-pass coefficients.
 *
 * @llr LLR-FCS-FLT-001 fcs_bq_lowpass shall set the coefficients of a second-order Butterworth
 *      low-pass of cut-off fc at sample rate fs by the bilinear transform with frequency
 *      prewarping (unity gain at 0 Hz).
 * @trace HLR-FCS-100
 */
void fcs_bq_lowpass(fcs_bq_coef_t *c, azos_f32 fc, azos_f32 fs)
{
    azos_f32 k = tanf(FCP_PI * fc / fs);
    azos_f32 norm = 1.0f / (1.0f + (k / FCP_BW_Q) + (k * k));
    c->b0 = k * k * norm;
    c->b1 = 2.0f * c->b0; /* rules: allow MAGIC -- bilinear transform */
    c->b2 = c->b0;
    c->a1 = 2.0f * ((k * k) - 1.0f) * norm; /* rules: allow MAGIC -- bilinear transform */
    c->a2 = (1.0f - (k / FCP_BW_Q) + (k * k)) * norm;
}

/**
 * @brief Notch coefficients.
 *
 * @llr LLR-FCS-FLT-002 fcs_bq_notch shall set the coefficients of a second-order notch of centre
 *      f0 and quality factor q at sample rate fs by the bilinear transform with prewarping
 *      (zero gain at f0, unity gain at 0 Hz and at the Nyquist frequency).
 * @trace HLR-FCS-100
 */
void fcs_bq_notch(fcs_bq_coef_t *c, azos_f32 f0, azos_f32 q, azos_f32 fs)
{
    azos_f32 k = tanf(FCP_PI * f0 / fs);
    azos_f32 norm = 1.0f / (1.0f + (k / q) + (k * k));
    c->b0 = (1.0f + (k * k)) * norm;
    c->b1 = 2.0f * ((k * k) - 1.0f) * norm; /* rules: allow MAGIC -- bilinear transform */
    c->b2 = c->b0;
    c->a1 = c->b1;
    c->a2 = (1.0f - (k / q) + (k * k)) * norm;
}

/**
 * @brief Run one sample through a second-order section.
 *
 * @llr LLR-FCS-FLT-003 fcs_bq_run shall compute y = b0 x + b1 x1 + b2 x2 - a1 y1 - a2 y2 and
 *      shift the past values; on the first sample after a reset it shall first set the past
 *      inputs to x and the past outputs to the steady-state output for x.
 * @llr LLR-FCS-FLT-004 When the output is not finite, fcs_bq_run shall reset the section, return
 *      the input and report the failure through its return flag.
 * @trace HLR-FCS-100, HLR-FCS-113
 */
azos_f32 fcs_bq_run(fcs_bq_state_t *s, const fcs_bq_coef_t *c, azos_f32 x, azos_bool *diverged)
{
    azos_f32 y;
    if (!s->primed) {
        azos_f32 dc = (c->b0 + c->b1 + c->b2) / (1.0f + c->a1 + c->a2);
        s->x1 = x;
        s->x2 = x;
        s->y1 = dc * x;
        s->y2 = dc * x;
        s->primed = true;
    }
    y = (c->b0 * x) + (c->b1 * s->x1) + (c->b2 * s->x2) - (c->a1 * s->y1) - (c->a2 * s->y2);
    if (!fcs_finite(y)) {
        s->primed = false;
        *diverged = true;
        y = x;
    } else {
        s->x2 = s->x1;
        s->x1 = x;
        s->y2 = s->y1;
        s->y1 = y;
    }
    return y;
}

/* ---- Raw air data --------------------------------------------------------------------------- */

/**
 * @brief Calibrated airspeed from impact pressure.
 *
 * @llr LLR-FCS-CND-001 fcs_air_cas shall return a0 sqrt(5 ((qc / p0 + 1)^(2/7) - 1)) for a
 *      positive impact pressure qc (Saint-Venant, subsonic) and 0 otherwise.
 * @trace HLR-FCS-104
 */
azos_f32 fcs_air_cas(azos_f32 qc)
{
    azos_f32 v = 0.0f;
    if (qc > 0.0f) {
        v = FCP_A0 * sqrtf(FCP_ST_K * (powf((qc / FCP_P0) + 1.0f, FCP_ST_INV_E) - 1.0f));
    }
    return v;
}

/**
 * @brief Pressure altitude from static pressure.
 *
 * @llr LLR-FCS-CND-002 fcs_air_alt shall return the ISA troposphere pressure altitude
 *      44330.77 (1 - (ps / p0)^0.190263) m.
 * @trace HLR-FCS-104
 */
azos_f32 fcs_air_alt(azos_f32 ps)
{
    return FCP_ISA_H_K * (1.0f - powf(ps / FCP_P0, FCP_ISA_H_N));
}

/**
 * @brief Mach number from impact and static pressure.
 *
 * @llr LLR-FCS-CND-003 fcs_air_mach shall return sqrt(5 ((qc / ps + 1)^(2/7) - 1)) for positive
 *      qc and ps, and 0 otherwise.
 * @trace HLR-FCS-104
 */
azos_f32 fcs_air_mach(azos_f32 qc, azos_f32 ps)
{
    azos_f32 m = 0.0f;
    if ((qc > 0.0f) && (ps > 0.0f)) {
        m = sqrtf(FCP_ST_K * (powf((qc / ps) + 1.0f, FCP_ST_INV_E) - 1.0f));
    }
    return m;
}

/* ---- Own-sensor conditioning (input process, before the cross-lane exchange) --------------- */

/**
 * @brief Saturating increment of a persistence counter, or reset.
 *
 * @llr LLR-FCS-CND-004 persist_step shall add one to the counter (saturating at AZOS_U16_MAX) when the
 *      condition holds and set it to 0 otherwise, and return whether it has reached the limit.
 * @trace HLR-FCS-106
 */
static azos_bool persist_step(azos_u16 *n, azos_bool cond, azos_u32 limit)
{
    if (cond) {
        if (*n < AZOS_U16_MAX) {
            (*n)++;
        }
    } else {
        *n = 0u;
    }
    return (azos_u32)*n >= limit;
}

/**
 * @brief IMU monitors on this lane's raw IMU.
 *
 * @llr LLR-FCS-CND-005 With the IMU read valid, a status word with a saturation or BIT-failure bit
 *      shall report CF_IMU_STATUS, a failed self-test CF_IMU_SELFTEST, and a temperature outside
 *      FCP_IMU_TEMP_MIN..FCP_IMU_TEMP_MAX (or the status temperature bit) for
 *      FCP_IMU_TEMP_PERSIST frames CF_IMU_TEMP; each of these shall clear the IMU valid bit.
 * @llr LLR-FCS-CND-006 A raw IMU sample identical in all six values to the previous one while
 *      a voted rate changed by more than FCP_MOVE_RATE or a voted acceleration by more than
 *      FCP_MOVE_ACC shall count a frozen frame (any change resets the count); after
 *      FCP_IMU_STUCK frozen frames the IMU shall be latched frozen, report CF_IMU_STUCK and have
 *      its valid bit cleared.
 * @trace HLR-FCS-106, HLR-FCS-107
 */
static void imu_monitor(fcs_p0_t *p0, ccdl_sensor_msg_t *m)
{
    fcs_cond_t *c = &p0->cond;
    const hal_imu_t *v = &p0->v.imu;
    azos_f32 raw[FCP_IMU_N] = { m->imu.p, m->imu.q, m->imu.r, m->imu.ax, m->imu.ay, m->imu.az };
    azos_f32 vot[FCP_IMU_N] = { v->p, v->q, v->r, v->ax, v->ay, v->az };
    azos_bool same = true;
    azos_bool moving = false;
    azos_bool bad = false;
    azos_u8 k;

    if ((m->valid & (azos_u16)(1u << SG_IMU)) != 0u) {
        azos_bool hot;
        if ((m->imu.status & (azos_u16)FCP_IMU_STATUS_BAD) != 0u) {
            c->faults |= CF_IMU_STATUS;
            bad = true;
        }
        if (m->imu.self_test == (azos_u8)HAL_IMU_ST_FAIL) {
            c->faults |= CF_IMU_SELFTEST;
            bad = true;
        }
        hot = (m->imu.temp < FCP_IMU_TEMP_MIN) || (m->imu.temp > FCP_IMU_TEMP_MAX) ||
              ((m->imu.status & (azos_u16)HAL_IMU_ST_TEMP) != 0u);
        if (persist_step(&c->imu_temp_n, hot, FCP_IMU_TEMP_PERSIST)) {
            c->faults |= CF_IMU_TEMP;
            bad = true;
        }
        for (k = 0u; k < FCP_IMU_N; k++) {
            azos_f32 eps = (k < FCP_IMU_ACC0) ? FCP_MOVE_RATE : FCP_MOVE_ACC;
            same = same && (raw[k] == c->imu_prev[k]);
            moving = moving || (fcs_absf(vot[k] - c->vimu_prev[k]) > eps);
        }
        if (!same) {
            c->imu_same = 0u;
        } else if (moving && (c->imu_same < AZOS_U16_MAX)) {
            c->imu_same++;
        } else {
            /* no evidence either way */
        }
        if ((azos_u32)c->imu_same >= FCP_IMU_STUCK) {
            c->imu_stuck = true;
        }
        if (c->imu_stuck) {
            c->faults |= CF_IMU_STUCK;
            bad = true;
        }
        if (bad) {
            m->valid = (azos_u16)(m->valid & (azos_u16)~(azos_u16)(1u << SG_IMU));
        }
    }
    for (k = 0u; k < FCP_IMU_N; k++) {
        c->imu_prev[k] = raw[k];
        c->vimu_prev[k] = vot[k];
    }
}

/**
 * @brief Rotor notch and accelerometer low-pass on this lane's IMU.
 *
 * @llr LLR-FCS-CND-007 With the IMU valid and the voted rotor speed valid and at least
 *      FCP_NOTCH_NR_MIN, the six IMU values shall pass a notch (quality FCP_NOTCH_Q) at the
 *      blade-passage frequency FCP_BLADES x FCP_ROTOR_HZ_100 x NR / 100 (at most FCP_NYQ_MARGIN
 *      of the frame rate); below that rotor speed the notch shall be bypassed and reset.
 * @llr LLR-FCS-CND-008 After the notch the three accelerations shall pass a second-order
 *      Butterworth low-pass at FCP_ACC_LP_HZ.
 * @llr LLR-FCS-CND-009 With the voted rotor speed invalid after the first second of operation the
 *      notch shall be bypassed and CF_NOTCH_SCHED reported; a non-finite filter output shall
 *      report CF_FILTER.
 * @trace HLR-FCS-100, HLR-FCS-113
 */
static void imu_filter(fcs_p0_t *p0, ccdl_sensor_msg_t *m)
{
    fcs_cond_t *c = &p0->cond;
    azos_f32 x[FCP_IMU_N] = { m->imu.p, m->imu.q, m->imu.r, m->imu.ax, m->imu.ay, m->imu.az };
    azos_bool nr_ok = p0->v.ok[SG_NR];
    azos_bool notch_on = nr_ok && (p0->v.nr >= FCP_NOTCH_NR_MIN);
    azos_bool diverged = false;
    fcs_bq_coef_t nc;
    fcs_bq_coef_t lc;
    azos_u8 k;

    if (!nr_ok && (p0->seq > FCP_NR_STARTUP)) {
        c->faults |= CF_NOTCH_SCHED;
    }
    if ((m->valid & (azos_u16)(1u << SG_IMU)) == 0u) {
        for (k = 0u; k < FCP_IMU_N; k++) {
            c->notch[k].primed = false;
        }
        for (k = 0u; k < (FCP_IMU_N - FCP_IMU_ACC0); k++) {
            c->acc_lp[k].primed = false;
        }
        return;
    }
    if (notch_on) {
        azos_f32 f0 = FCP_BLADES * FCP_ROTOR_HZ_100 * p0->v.nr / FCP_NR_FULL;
        f0 = fcs_clamp(f0, 0.0f, FCP_NYQ_MARGIN * FCP_FS_HZ);
        fcs_bq_notch(&nc, f0, FCP_NOTCH_Q, FCP_FS_HZ);
        for (k = 0u; k < FCP_IMU_N; k++) {
            x[k] = fcs_bq_run(&c->notch[k], &nc, x[k], &diverged);
        }
    } else {
        for (k = 0u; k < FCP_IMU_N; k++) {
            c->notch[k].primed = false;
        }
    }
    fcs_bq_lowpass(&lc, FCP_ACC_LP_HZ, FCP_FS_HZ);
    for (k = FCP_IMU_ACC0; k < FCP_IMU_N; k++) {
        x[k] = fcs_bq_run(&c->acc_lp[k - FCP_IMU_ACC0], &lc, x[k], &diverged);
    }
    if (diverged) {
        c->filter_hold = (azos_u16)FCP_EVENT_HOLD;
    }
    m->imu.p = x[CND_IMU_P];
    m->imu.q = x[CND_IMU_Q];
    m->imu.r = x[CND_IMU_R];
    m->imu.ax = x[CND_IMU_AX];
    m->imu.ay = x[CND_IMU_AY];
    m->imu.az = x[CND_IMU_AZ];
}

/**
 * @brief Air data from this lane's raw pitot-static pressures and air temperature probe.
 *
 * @llr LLR-FCS-CND-010 With air data read valid, a non-finite static pressure, a static pressure
 *      outside FCP_PS_MIN..FCP_PS_MAX or an impact pressure (total minus static) outside
 *      FCP_QC_MIN..FCP_QC_MAX shall clear the air-data valid bit at once and, after
 *      FCP_PRESS_PERSIST frames, report CF_PRESS_RANGE.
 * @llr LLR-FCS-CND-011 Otherwise the message shall carry the calibrated airspeed (fcs_air_cas),
 *      the pressure altitude (fcs_air_alt) and the pressure vertical speed: the frame-to-frame
 *      altitude change over FCS_DT, filtered by a first-order lag of FCP_RATE_TAU (starting at 0).
 * @llr LLR-FCS-CND-012 A pitot or air temperature probe heater current below FCP_HEAT_MIN_A for
 *      FCP_HEAT_PERSIST frames shall report CF_PITOT_HEAT or CF_TAT_HEAT.
 * @llr LLR-FCS-CND-013 An air temperature probe reading that is finite and within
 *      FCP_TAT_MIN..FCP_TAT_MAX shall set RAW_TAT_OK; otherwise CF_TAT_RANGE shall be reported.
 * @trace HLR-FCS-104, HLR-FCS-105
 */
static void air_compute(fcs_p0_t *p0, ccdl_sensor_msg_t *m)
{
    fcs_cond_t *c = &p0->cond;
    hal_air_t *a = &m->air;
    azos_f32 ps = a->p_static;
    azos_f32 qc = a->p_total - a->p_static;
    azos_bool bad;

    m->raw_ok = 0u;
    if ((m->valid & (azos_u16)(1u << SG_AIR)) == 0u) {
        c->air_init = false;
        return;
    }
    bad = !fcs_finite(ps) || !fcs_finite(qc) || (ps < FCP_PS_MIN) || (ps > FCP_PS_MAX) ||
          (qc < FCP_QC_MIN) || (qc > FCP_QC_MAX);
    if (persist_step(&c->press_n, bad, FCP_PRESS_PERSIST)) {
        c->faults |= CF_PRESS_RANGE;
    }
    if (bad) {
        m->valid = (azos_u16)(m->valid & (azos_u16)~(azos_u16)(1u << SG_AIR));
        c->air_init = false;
    } else {
        azos_f32 alt = fcs_air_alt(ps);
        azos_f32 rate;
        if (!c->air_init) {
            c->alt_prev = alt;
            c->rate_f = 0.0f;
            c->air_init = true;
        }
        rate = (alt - c->alt_prev) / FCS_DT;
        c->alt_prev = alt;
        c->rate_f += (rate - c->rate_f) * (FCS_DT / FCP_RATE_TAU);
        a->ias = fcs_air_cas(qc);
        a->baro_alt = alt;
        a->baro_rate = c->rate_f;
    }
    if (persist_step(&c->pitot_heat_n, !(a->pitot_heat_a >= FCP_HEAT_MIN_A), FCP_HEAT_PERSIST)) {
        c->faults |= CF_PITOT_HEAT;
    }
    if (persist_step(&c->tat_heat_n, !(a->tat_heat_a >= FCP_HEAT_MIN_A), FCP_HEAT_PERSIST)) {
        c->faults |= CF_TAT_HEAT;
    }
    if (fcs_finite(a->tat) && (a->tat >= FCP_TAT_MIN) && (a->tat <= FCP_TAT_MAX)) {
        m->raw_ok = (azos_u8)(m->raw_ok | RAW_TAT_OK);
    } else {
        c->faults |= CF_TAT_RANGE;
    }
}

/**
 * @brief Magnetometer monitors on this lane's raw magnetometer.
 *
 * @llr LLR-FCS-CND-014 With the magnetometer read valid, a field strength that is not finite or
 *      differs from FCP_MAG_F_NOM by more than FCP_MAG_F_TOL of it for FCP_MAG_RANGE_PERSIST
 *      frames shall report CF_MAG_RANGE and clear the magnetometer valid bit.
 * @llr LLR-FCS-CND-015 A raw sample identical in all three values to the previous one while a
 *      voted field component changed by more than FCP_MOVE_MAG shall count a frozen frame (any change resets the count); after
 *      FCP_MAG_STUCK frozen frames the magnetometer shall be latched frozen, report CF_MAG_STUCK
 *      and have its valid bit cleared.
 * @trace HLR-FCS-108
 */
static void mag_monitor(fcs_p0_t *p0, ccdl_sensor_msg_t *m)
{
    fcs_cond_t *c = &p0->cond;
    azos_f32 raw[FCP_MAG_N] = { m->mag.bx, m->mag.by, m->mag.bz };
    azos_f32 vot[FCP_MAG_N] = { p0->v.mag.bx, p0->v.mag.by, p0->v.mag.bz };
    azos_bool same = true;
    azos_bool moving = false;
    azos_u8 k;

    if ((m->valid & (azos_u16)(1u << SG_MAG)) != 0u) {
        azos_f32 f = sqrtf((raw[CND_MAG_X] * raw[CND_MAG_X]) + (raw[CND_MAG_Y] * raw[CND_MAG_Y]) +
                           (raw[CND_MAG_Z] * raw[CND_MAG_Z]));
        azos_bool bad = false;
        azos_bool off = !fcs_finite(f) || (fcs_absf(f - FCP_MAG_F_NOM) > (FCP_MAG_F_TOL * FCP_MAG_F_NOM));
        if (persist_step(&c->mag_range_n, off, FCP_MAG_RANGE_PERSIST)) {
            c->faults |= CF_MAG_RANGE;
            bad = true;
        }
        for (k = 0u; k < FCP_MAG_N; k++) {
            same = same && (raw[k] == c->mag_prev[k]);
            moving = moving || (fcs_absf(vot[k] - c->vmag_prev[k]) > FCP_MOVE_MAG);
        }
        if (!same) {
            c->mag_same = 0u;
        } else if (moving && (c->mag_same < AZOS_U16_MAX)) {
            c->mag_same++;
        } else {
            /* no evidence either way */
        }
        if ((azos_u32)c->mag_same >= FCP_MAG_STUCK) {
            c->mag_stuck = true;
        }
        if (c->mag_stuck) {
            c->faults |= CF_MAG_STUCK;
            bad = true;
        }
        if (bad) {
            m->valid = (azos_u16)(m->valid & (azos_u16)~(azos_u16)(1u << SG_MAG));
        }
    }
    for (k = 0u; k < FCP_MAG_N; k++) {
        c->mag_prev[k] = raw[k];
        c->vmag_prev[k] = vot[k];
    }
}

/**
 * @brief Spike filter and low-pass on this lane's inceptors.
 *
 * @llr LLR-FCS-CND-016 With the inceptors read valid, each inceptor shall be replaced by the
 *      median of its last three raw samples and then pass a second-order Butterworth low-pass at
 *      FCP_STICK_LP_HZ; the filters shall start from the first sample.
 * @llr LLR-FCS-CND-017 A frame in which, for any inceptor, the previous raw sample differs from
 *      both the sample before it and the current sample by more than FCP_SPIKE_THR in the same
 *      direction (a one-sample spike) shall count a spike; more than FCP_SPIKE_MAX spikes in a
 *      window of FCP_SPIKE_WINDOW frames shall report CF_INCEPT_SPIKE until the end of the
 *      following window.
 * @llr LLR-FCS-CND-430 When an inceptor value is not finite after the filters (a raw sample that
 *      is not a number), the inceptor group of this lane's message shall be marked invalid and the
 *      filters started again; the value shall not be limited into the inceptor's range, where a
 *      NaN would become full deflection.
 * @trace HLR-FCS-101, HLR-FCS-113, HLR-FCS-432
 */
static void stick_filter(fcs_p0_t *p0, ccdl_sensor_msg_t *m)
{
    fcs_cond_t *c = &p0->cond;
    azos_f32 x[FCP_INC_N] = { m->inc.lon, m->inc.lat, m->inc.coll, m->inc.ped };
    azos_bool spike = false;
    azos_bool diverged = false;
    azos_bool nan = false;
    fcs_bq_coef_t lc;
    azos_u8 k;

    if (c->spike_hold || (c->spike_n > FCP_SPIKE_MAX)) {
        c->faults |= CF_INCEPT_SPIKE;
    }
    if ((m->valid & (azos_u16)(1u << SG_INCEPT)) == 0u) {
        c->stick_init = false;
        for (k = 0u; k < FCP_INC_N; k++) {
            c->stick_lp[k].primed = false;
        }
        return;
    }
    if (!c->stick_init) {
        for (k = 0u; k < FCP_INC_N; k++) {
            c->stick_hist[k][0] = x[k];
            c->stick_hist[k][1] = x[k];
        }
        c->stick_init = true;
    }
    fcs_bq_lowpass(&lc, FCP_STICK_LP_HZ, FCP_FS_HZ);
    for (k = 0u; k < FCP_INC_N; k++) {
        azos_f32 med = fcs_median3(x[k], c->stick_hist[k][0], c->stick_hist[k][1]);
        azos_f32 d_before = c->stick_hist[k][0] - c->stick_hist[k][1];
        azos_f32 d_after = c->stick_hist[k][0] - x[k];
        if ((fcs_absf(d_before) > FCP_SPIKE_THR) && (fcs_absf(d_after) > FCP_SPIKE_THR) &&
            ((d_before > 0.0f) == (d_after > 0.0f))) {
            spike = true;
        }
        c->stick_hist[k][1] = c->stick_hist[k][0];
        c->stick_hist[k][0] = x[k];
        x[k] = fcs_bq_run(&c->stick_lp[k], &lc, med, &diverged);
    }
    if (spike && (c->spike_n < AZOS_U16_MAX)) {
        c->spike_n++;
    }
    c->spike_win++;
    if ((azos_u32)c->spike_win >= FCP_SPIKE_WINDOW) {
        c->spike_win = 0u;
        c->spike_hold = (c->spike_n > FCP_SPIKE_MAX);
        c->spike_n = 0u;
    }
    if (diverged) {
        c->filter_hold = (azos_u16)FCP_EVENT_HOLD;
    }
    for (k = 0u; k < FCP_INC_N; k++) {
        if (!fcs_finite(x[k])) {
            nan = true;
        }
    }
    if (nan) {
        /* not a number: this lane's inceptors are invalid, not at the end of their travel */
        m->valid = (azos_u16)(m->valid & (azos_u16)~(azos_u16)(1u << SG_INCEPT));
        c->stick_init = false;
        for (k = 0u; k < FCP_INC_N; k++) {
            c->stick_lp[k].primed = false;
        }
        return;
    }
    m->inc.lon = fcs_clamp(x[CND_INC_LON], -1.0f, 1.0f);
    m->inc.lat = fcs_clamp(x[CND_INC_LAT], -1.0f, 1.0f);
    m->inc.coll = fcs_clamp(x[CND_INC_COLL], 0.0f, 1.0f);
    m->inc.ped = fcs_clamp(x[CND_INC_PED], -1.0f, 1.0f);
}

/**
 * @brief Thermocouple lag compensation of this lane's TOT readings.
 *
 * @llr LLR-FCS-CND-026 With an engine read valid, its TOT shall pass the lead-lag filter
 *      (1 + FCP_TOT_TAU s) / (1 + FCP_TOT_LEAD_F s), discretised by the bilinear transform at the
 *      frame rate and started at the first reading; a non-finite output shall reset the filter
 *      and report CF_FILTER (LLR-FCS-CND-025).
 * @trace HLR-FCS-100, HLR-FCS-119
 */
static void tot_lead(fcs_p0_t *p0, ccdl_sensor_msg_t *m)
{
    fcs_cond_t *c = &p0->cond;
    azos_f32 k = FCP_TUSTIN_K;
    azos_f32 den = 1.0f + (FCP_TOT_LEAD_F * k);
    azos_f32 b0 = (1.0f + (FCP_TOT_TAU * k)) / den;
    azos_f32 b1 = (1.0f - (FCP_TOT_TAU * k)) / den;
    azos_f32 a1 = (1.0f - (FCP_TOT_LEAD_F * k)) / den;
    azos_u8 e;
    for (e = 0u; e < HAL_ENGINES; e++) {
        azos_u16 bit = (azos_u16)(1u << (azos_u8)((e == 0u) ? SG_ENG1 : SG_ENG2));
        azos_f32 x = m->eng[e].tot;
        if (((m->valid & bit) == 0u) || !fcs_finite(x)) {
            c->tot_init[e] = false;
        } else {
            azos_f32 y;
            if (!c->tot_init[e]) {
                c->tot_x[e] = x;
                c->tot_y[e] = x;
                c->tot_init[e] = true;
            }
            y = (b0 * x) + (b1 * c->tot_x[e]) - (a1 * c->tot_y[e]);
            if (!fcs_finite(y)) {
                c->tot_init[e] = false;
                c->filter_hold = (azos_u16)FCP_EVENT_HOLD;
                y = x;
            }
            c->tot_x[e] = x;
            c->tot_y[e] = y;
            m->eng[e].tot = y;
        }
    }
}

/**
 * @brief Condition this lane's own sensor message before it is sent on the CCDL.
 *
 * @llr LLR-FCS-CND-018 fcs_cond_input shall clear the frame's conditioning detections and run,
 *      in order, the IMU monitors, the IMU filters, the air-data computation, the magnetometer
 *      monitors, the inceptor filters and the TOT lag compensation on the message.
 * @llr LLR-FCS-CND-025 A non-finite filter output shall report CF_FILTER for FCP_EVENT_HOLD
 *      frames from the frame it occurred in.
 * @trace HLR-FCS-100, HLR-FCS-104, HLR-FCS-113
 */
void fcs_cond_input(fcs_p0_t *p0, ccdl_sensor_msg_t *m)
{
    fcs_cond_t *c = &p0->cond;
    c->faults = 0u;
    imu_monitor(p0, m);
    imu_filter(p0, m);
    air_compute(p0, m);
    mag_monitor(p0, m);
    stick_filter(p0, m);
    tot_lead(p0, m);
    if (c->filter_hold > 0u) {
        c->faults |= CF_FILTER;
        c->filter_hold--;
    }
}

/* ---- Voted pilot inputs and buttons (vote process) -------------------------------------------- */

/**
 * @brief Dead band with hysteresis.
 *
 * @llr LLR-FCS-CND-019 hyst_deadband shall leave the centre when |x| exceeds band + hyst, return
 *      to it when |x| falls below band, and give 0 at the centre and fcs_deadband(x, band)
 *      outside it.
 * @trace HLR-FCS-101
 */
static azos_f32 hyst_deadband(azos_f32 x, azos_bool *out)
{
    azos_f32 ax = fcs_absf(x);
    if (*out) {
        if (ax < FCP_STICK_DB) {
            *out = false;
        }
    } else if (ax > (FCP_STICK_DB + FCP_STICK_HYST)) {
        *out = true;
    } else {
        /* stays centred */
    }
    return *out ? fcs_deadband(x, FCP_STICK_DB) : 0.0f;
}

/**
 * @brief Shape the voted pilot inputs and debounce the voted buttons.
 *
 * @llr LLR-FCS-CND-020 The cyclic and pedal inputs shall be shaped by hyst_deadband into
 *      cond.lon, cond.lat and cond.ped; the collective shall leave the detent when
 *      |lever - FCP_LEVER_MID| exceeds FCP_DETENT + FCP_DETENT_HYST and return when it falls below
 *      FCP_DETENT (cond.coll_out).
 * @llr LLR-FCS-CND-021 A voted button shall be passed on only when its lockout count is 0, which
 *      then becomes FCP_BTN_LOCKOUT; lockout counts shall decrease by one in every other frame.
 * @llr LLR-FCS-CND-022 A button reported in FCP_BTN_STUCK consecutive frames shall set the stuck
 *      detection until it is released.
 * @trace HLR-FCS-101, HLR-FCS-102
 */
void fcs_cond_pilot(fcs_p0_t *p0)
{
    fcs_cond_t *c = &p0->cond;
    azos_f32 d = fcs_absf(p0->v.inc.coll - FCP_LEVER_MID);
    azos_u32 in = p0->v.buttons;
    azos_u32 out = 0u;
    azos_bool stuck = false;
    azos_u8 b;

    c->lon = hyst_deadband(p0->v.inc.lon, &c->lon_out);
    c->lat = hyst_deadband(p0->v.inc.lat, &c->lat_out);
    c->ped = hyst_deadband(p0->v.inc.ped, &c->ped_out);
    if (c->coll_out) {
        if (d < FCP_DETENT) {
            c->coll_out = false;
        }
    } else if (d > (FCP_DETENT + FCP_DETENT_HYST)) {
        c->coll_out = true;
    } else {
        /* stays in the detent */
    }

    for (b = 0u; b < FCP_BTNS; b++) {
        azos_u32 bit = (azos_u32)1u << b;
        azos_bool pressed = (in & bit) != 0u;
        if (pressed && (c->btn_lock[b] == 0u)) {
            out |= bit;
            c->btn_lock[b] = (azos_u16)FCP_BTN_LOCKOUT;
        } else if (c->btn_lock[b] > 0u) {
            c->btn_lock[b]--;
        } else {
            /* idle */
        }
        if (persist_step(&c->btn_held[b], pressed, FCP_BTN_STUCK)) {
            stuck = true;
        }
    }
    c->btn_stuck = stuck;
    p0->v.buttons = out;
}

/**
 * @brief Persistence of a lane's invalid indication.
 *
 * @llr LLR-FCS-CND-023 fcs_cond_invalid shall count consecutive frames in which a lane reports a
 *      group invalid (reset when it does not) and return true once the count reaches the group's
 *      persistence in FCP_INVALID_PERSIST.
 * @trace HLR-FCS-103
 */
azos_bool fcs_cond_invalid(fcs_p0_t *p0, azos_u8 g, azos_u8 lane, azos_bool invalid)
{
    static const azos_u16 k_persist[SG_COUNT] = FCP_INVALID_PERSIST;
    azos_bool out = false;
    if ((g < (azos_u8)SG_COUNT) && (lane < HAL_LANES)) {
        out = persist_step(&p0->cond.invalid_n[g][lane], invalid, k_persist[g]);
    }
    return out;
}

/* ---- Fault report (partition P2) -------------------------------------------------------------- */

/**
 * @brief Report the conditioning and navigation detections as faults.
 *
 * @llr LLR-FCS-CND-024 CBIT shall set each conditioning detection of the status message
 *      (CF_IMU_STATUS, CF_IMU_TEMP, CF_IMU_STUCK, CF_IMU_SELFTEST, CF_PRESS_RANGE, CF_PITOT_HEAT,
 *      CF_TAT_HEAT, CF_TAT_RANGE, CF_MAG_RANGE, CF_MAG_STUCK, CF_FILTER, CF_NOTCH_SCHED,
 *      CF_INCEPT_SPIKE) as its own fault code with this lane as detail, each navigation detection
 *      (NF_AIRSPEED, NF_BARO_ALT, NF_BARO_VS, NF_HDG, NF_GNSS_REJECT, NF_RESET, NF_BTN_STUCK,
 *      NF_LAW_GS) as its own fault code with detail 0, and each lane's air temperature probe
 *      miscompare as FLT_TAT_MISCOMPARE with the lane as detail; a fault is active while its
 *      detection is.
 * @llr LLR-FCS-CND-352 CBIT shall report NF_HGT_NOREF as FLT_HGT_INVALID with detail
 *      HGT_WHY_NOREF and NF_HGT_LOW as FLT_HGT_INVALID with detail HGT_WHY_LOW, and each lane set
 *      in the status message's ra_notrack as FLT_RA_NO_TRACK with the lane as detail, each
 *      active while its detection is.
 * @trace HLR-FCS-112, HLR-FCS-241, HLR-FCS-352
 */
void fcs_cond_cbit(fcs_p2_t *p2, const msg_fcs_status_t *s, azos_u8 lane)
{
    azos_u32 cf = s->cond_faults;
    azos_u16 nf = s->nav_faults;
    azos_u8 j;
    FCS_FAULT_IF(p2, FLT_IMU_STATUS, lane, (cf & CF_IMU_STATUS) != 0u);
    FCS_FAULT_IF(p2, FLT_IMU_TEMP, lane, (cf & CF_IMU_TEMP) != 0u);
    FCS_FAULT_IF(p2, FLT_IMU_STUCK, lane, (cf & CF_IMU_STUCK) != 0u);
    FCS_FAULT_IF(p2, FLT_IMU_SELFTEST, lane, (cf & CF_IMU_SELFTEST) != 0u);
    FCS_FAULT_IF(p2, FLT_PRESS_RANGE, lane, (cf & CF_PRESS_RANGE) != 0u);
    FCS_FAULT_IF(p2, FLT_PITOT_HEAT, lane, (cf & CF_PITOT_HEAT) != 0u);
    FCS_FAULT_IF(p2, FLT_TAT_HEAT, lane, (cf & CF_TAT_HEAT) != 0u);
    FCS_FAULT_IF(p2, FLT_TAT_RANGE, lane, (cf & CF_TAT_RANGE) != 0u);
    FCS_FAULT_IF(p2, FLT_MAG_RANGE, lane, (cf & CF_MAG_RANGE) != 0u);
    FCS_FAULT_IF(p2, FLT_MAG_STUCK, lane, (cf & CF_MAG_STUCK) != 0u);
    FCS_FAULT_IF(p2, FLT_COND_FILTER, lane, (cf & CF_FILTER) != 0u);
    FCS_FAULT_IF(p2, FLT_NOTCH_SCHED, lane, (cf & CF_NOTCH_SCHED) != 0u);
    FCS_FAULT_IF(p2, FLT_INCEPT_SPIKE, lane, (cf & CF_INCEPT_SPIKE) != 0u);
    FCS_FAULT_IF(p2, FLT_AIRSPEED_UNREL, 0u, (nf & NF_AIRSPEED) != 0u);
    FCS_FAULT_IF(p2, FLT_BARO_ALT_UNREL, 0u, (nf & NF_BARO_ALT) != 0u);
    FCS_FAULT_IF(p2, FLT_BARO_VS_UNREL, 0u, (nf & NF_BARO_VS) != 0u);
    FCS_FAULT_IF(p2, FLT_HDG_DISAGREE, 0u, (nf & NF_HDG) != 0u);
    FCS_FAULT_IF(p2, FLT_NAV_GNSS_REJECT, 0u, (nf & NF_GNSS_REJECT) != 0u);
    FCS_FAULT_IF(p2, FLT_NAV_RESET, 0u, (nf & NF_RESET) != 0u);
    FCS_FAULT_IF(p2, FLT_BTN_STUCK, 0u, (nf & NF_BTN_STUCK) != 0u);
    FCS_FAULT_IF(p2, FLT_LAW_GND_SPEED, 0u, (nf & NF_LAW_GS) != 0u);
    FCS_FAULT_IF(p2, FLT_HGT_INVALID, HGT_WHY_NOREF, (nf & NF_HGT_NOREF) != 0u);
    FCS_FAULT_IF(p2, FLT_HGT_INVALID, HGT_WHY_LOW, (nf & NF_HGT_LOW) != 0u);
    for (j = 0u; j < HAL_LANES; j++) {
        FCS_FAULT_IF(p2, FLT_TAT_MISCOMPARE, j, (s->tat_miscompare & (azos_u8)(1u << j)) != 0u);
        FCS_FAULT_IF(p2, FLT_RA_NO_TRACK, j, (s->ra_notrack & (azos_u8)(1u << j)) != 0u);
    }
}
