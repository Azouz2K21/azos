/**
 * @file mon.c
 * @brief Lane monitor: one cyclic function of 5 ms. See mon.h.
 *
 * Each frame: check the clock and the arithmetic, read and check the lane's sensors and inceptors,
 * read the commands the lane's MCE channels took, check the relay, decide what may be checked,
 * compare the read-back with the band round the direct law and its trim, take the reset on the
 * ground, and drive the relay coils and the status frame.
 */
#include <stddef.h>

#include "mon.h"
#include "mon_link.h"

#define MON_FILE_ID MON_FILE_MON

/** Results of the checks of a group of inputs (input_group). */
enum { MON_IN_STALE = 1u, MON_IN_FROZEN = MON_IN_STALE << 1u, MON_IN_RANGE = MON_IN_FROZEN << 1u };

/** The catalogue of faults/mon.ini: code, severity and text of every fault of the monitor. */
typedef struct {
    azos_u16 code;
    azos_u8 severity;
    const azos_char *text;
} mon_fault_def_t;

#define MON_ROW(name, code, sev, text) { (azos_u16)(code), (azos_u8)MON_##sev, (text) },
static const mon_fault_def_t k_faults[] = { MON_FAULTS(MON_ROW) };

/** Half-widths of the band of each axis, Q15. */
static const azos_s32 k_band[MON_AXES] = { MON_BAND_COLL, MON_BAND_LON, MON_BAND_LAT, MON_BAND_PED };

/**
 * @brief Catalogue entry of a fault code.
 *
 * @llr LLR-MON-FLT-001 fault_def shall return the catalogue entry with the code, or NULL when the
 *      catalogue has none.
 * @trace HLR-MON-015
 */
static const mon_fault_def_t *fault_def(azos_u16 code)
{
    const mon_fault_def_t *d = NULL;
    azos_u32 i;
    for (i = 0u; (i < (azos_u32)(sizeof(k_faults) / sizeof(k_faults[0]))) && (d == NULL); i++) {
        if (k_faults[i].code == code) {
            d = &k_faults[i];
        }
    }
    return d;
}

/**
 * @brief Severity of a fault code.
 *
 * @llr LLR-MON-FLT-002 mon_fault_severity shall return the severity of the code in the catalogue,
 *      and FATAL for a code that is not in it.
 * @trace HLR-MON-015
 */
azos_u8 mon_fault_severity(azos_u16 code)
{
    const mon_fault_def_t *d = fault_def(code);
    return (d != NULL) ? d->severity : (azos_u8)MON_AZOS_SEV_FATAL;
}

/**
 * @brief Text of a fault code.
 *
 * @llr LLR-MON-FLT-003 mon_fault_text shall return the text of the code in the catalogue, and an
 *      empty string for a code that is not in it.
 * @trace HLR-MON-015
 */
const azos_char *mon_fault_text(azos_u16 code)
{
    const mon_fault_def_t *d = fault_def(code);
    return (d != NULL) ? d->text : "";
}

/**
 * @brief Report a fault as detected or not detected.
 *
 * @llr LLR-MON-FLT-004 For a code below MON_FAULT_CODES, mon_fault shall keep whether the fault is
 *      active. When it becomes active it shall write one record into the ring of MON_LOG_N
 *      records, over the oldest: the time (frames x MON_FRAME_MS), the code, the catalogue
 *      severity, the state as source, the file, function and line given, and the detail; and count
 *      the records written (saturating). A fault that stays active shall not be written again. A
 *      NULL monitor or a code not below MON_FAULT_CODES shall change nothing.
 * @trace HLR-MON-015
 */
void mon_fault(mon_t *m, azos_u16 code, azos_bool active, azos_u16 file, const azos_char *func,
               azos_u16 line, azos_u32 detail)
{
    if ((m != NULL) && ((azos_u32)code < MON_FAULT_CODES)) {
        azos_u32 bit = (azos_u32)1u << code;
        if (!active) {
            m->active &= ~bit;
        } else if ((m->active & bit) == 0u) {
            mon_fault_rec_t *r = &m->log[m->log_head];
            m->active |= bit;
            r->time_ms = m->frame * MON_FRAME_MS;
            r->code = code;
            r->severity = mon_fault_severity(code);
            r->source = m->state;
            r->file = file;
            r->line = line;
            r->func = func;
            r->detail = detail;
            m->log_head = (azos_u16)(((azos_u32)m->log_head + 1u) % MON_LOG_N);
            if (m->log_count < AZOS_U16_MAX) {
                m->log_count++;
            }
        } else {
            /* still active: one record per occurrence */
        }
    }
}

/**
 * @brief Whether a fault is active.
 *
 * @llr LLR-MON-FLT-005 mon_fault_active shall be true when the code is below MON_FAULT_CODES and
 *      its fault was reported detected in its last report.
 * @trace HLR-MON-015
 */
azos_bool mon_fault_active(const mon_t *m, azos_u16 code)
{
    return (m != NULL) && ((azos_u32)code < MON_FAULT_CODES) && ((m->active & ((azos_u32)1u << code)) != 0u);
}

/**
 * @brief Limit a value.
 *
 * @llr LLR-MON-LAW-001 limit shall return the value limited to lo .. hi.
 * @trace HLR-MON-006
 */
static azos_s32 limit(azos_s32 v, azos_s32 lo, azos_s32 hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

/**
 * @brief Absolute value.
 *
 * @llr LLR-MON-LAW-004 abs_s32 shall return -v for a negative v and v otherwise.
 * @trace HLR-MON-008
 */
static azos_s32 abs_s32(azos_s32 v)
{
    return (v < 0) ? -v : v;
}

/**
 * @brief Count the frames a condition has lasted.
 *
 * @llr LLR-MON-BND-001 count shall add one to the counter while the condition is true
 *      (saturating) and clear it when it is false.
 * @trace HLR-MON-008
 */
static void count(azos_u16 *n, azos_bool cond)
{
    *n = !cond ? (azos_u16)0u : ((*n < AZOS_U16_MAX) ? (azos_u16)(*n + 1u) : *n);
}

/**
 * @brief The middle of the last MON_MEDIAN_N samples.
 *
 * @llr LLR-MON-SEN-001 mon_median shall return the middle value of its three values.
 * @trace HLR-MON-003, HLR-MON-004
 */
azos_s32 mon_median(const azos_s32 v[MON_MEDIAN_N])
{
    azos_s32 lo = v[0];
    azos_s32 hi = v[0];
    azos_s32 sum = 0;
    azos_u32 k;
    for (k = 0u; k < MON_MEDIAN_N; k++) {
        lo = (v[k] < lo) ? v[k] : lo;
        hi = (v[k] > hi) ? v[k] : hi;
        sum += v[k];
    }
    return sum - lo - hi;
}

/**
 * @brief Push a sample into a median history.
 *
 * @llr LLR-MON-SEN-002 push shall move the samples one place towards the end and put the new one
 *      first.
 * @trace HLR-MON-003, HLR-MON-004
 */
static void push(azos_s32 h[MON_MEDIAN_N], azos_s32 v)
{
    azos_u32 k;
    for (k = MON_MEDIAN_N - 1u; k > 0u; k--) {
        h[k] = h[k - 1u];
    }
    h[0] = v;
}

/**
 * @brief The direct-law command: inceptors to axes with rate damping, without trim.
 *
 * @llr LLR-MON-LAW-002 mon_law shall compute, in integers: collective = lever x MON_Q15_ONE /
 *      MON_INCEPT_FS; longitudinal = (MON_KS x stick + MON_KQ x pitch rate) / MON_GAIN_ONE;
 *      lateral = (MON_KS x stick - MON_KP x roll rate) / MON_GAIN_ONE; pedal = (MON_KS x pedal -
 *      MON_KR x yaw rate - MON_KFF x (collective - MON_Q15_HALF)) / MON_GAIN_ONE; inceptors and
 *      rates in sensor counts, axes in Q15.
 * @trace HLR-MON-006
 */
void mon_law(const azos_s32 stick[MON_AXES], const azos_s32 rate[MON_GYROS], azos_s32 axis[MON_AXES])
{
    axis[MON_AX_COLL] = (stick[MON_AX_COLL] * MON_Q15_ONE) / MON_INCEPT_FS;
    axis[MON_AX_LON] = ((MON_KS * stick[MON_AX_LON]) + (MON_KQ * rate[MON_GYRO_Q])) / MON_GAIN_ONE;
    axis[MON_AX_LAT] = ((MON_KS * stick[MON_AX_LAT]) - (MON_KP * rate[MON_GYRO_P])) / MON_GAIN_ONE;
    axis[MON_AX_PED] = ((MON_KS * stick[MON_AX_PED]) - (MON_KR * rate[MON_GYRO_R]) -
                        (MON_KFF * (axis[MON_AX_COLL] - MON_Q15_HALF))) / MON_GAIN_ONE;
}

/**
 * @brief The axes that give four servo commands: the inverse of the swashplate mixing.
 *
 * @llr LLR-MON-LAW-003 mon_unmix shall give, in Q15 and limited (collective 0 .. MON_Q15_ONE, the
 *      others +-MON_Q15_ONE): z0 = (LEFT + RIGHT) / 2; collective = (z0 / MON_MIX_COLL + 1) / 2;
 *      longitudinal = (z0 - FWD) / MON_MIX_CYC; lateral = (LEFT - RIGHT) / (2 x MON_MIX_CYC);
 *      pedal = TAIL.
 * @trace HLR-MON-006
 */
void mon_unmix(const azos_s32 servo[MON_ACTS], azos_s32 axis[MON_AXES])
{
    azos_s32 z0 = (servo[MON_ACT_LEFT] + servo[MON_ACT_RIGHT]) / MON_PAIR;
    axis[MON_AX_COLL] = limit(((z0 * MON_Q15_HALF) / MON_MIX_COLL) + MON_Q15_HALF, 0, MON_Q15_ONE);
    axis[MON_AX_LON] = limit(((z0 - servo[MON_ACT_FWD]) * MON_Q15_HALF) / (MON_MIX_CYC / MON_PAIR),
                             -MON_Q15_ONE, MON_Q15_ONE);
    axis[MON_AX_LAT] = limit(((servo[MON_ACT_LEFT] - servo[MON_ACT_RIGHT]) * MON_Q15_HALF) / MON_MIX_CYC,
                             -MON_Q15_ONE, MON_Q15_ONE);
    axis[MON_AX_PED] = limit(servo[MON_ACT_TAIL], -MON_Q15_ONE, MON_Q15_ONE);
}

/**
 * @brief Known-answer test of the arithmetic the band is made of.
 *
 * @llr LLR-MON-BIT-001 kat shall compute mon_law of the inputs MON_KAT_STICK_* and MON_KAT_RATE_*,
 *      mon_unmix of the servo commands MON_KAT_SERVO_* and mon_median of MON_KAT_MED_*, and return
 *      true only when each result equals its MON_KAT_EXP_* constant.
 * @trace HLR-MON-011
 */
static azos_bool kat(void)
{
    static const azos_s32 k_stick[MON_AXES] = { MON_KAT_STICK_COLL, MON_KAT_STICK_LON, MON_KAT_STICK_LAT, MON_KAT_STICK_PED };
    static const azos_s32 k_rate[MON_GYROS] = { MON_KAT_RATE_P, MON_KAT_RATE_Q, MON_KAT_RATE_R };
    static const azos_s32 k_law[MON_AXES] = { MON_KAT_EXP_COLL, MON_KAT_EXP_LON, MON_KAT_EXP_LAT, MON_KAT_EXP_PED };
    static const azos_s32 k_servo[MON_ACTS] = { MON_KAT_SERVO_FWD, MON_KAT_SERVO_LEFT, MON_KAT_SERVO_RIGHT, MON_KAT_SERVO_TAIL };
    static const azos_s32 k_unmix[MON_AXES] = { MON_KAT_EXP_UCOLL, MON_KAT_EXP_ULON, MON_KAT_EXP_ULAT, MON_KAT_EXP_UPED };
    static const azos_s32 k_med[MON_MEDIAN_N] = { MON_KAT_MED_A, MON_KAT_MED_B, MON_KAT_MED_C };
    azos_s32 law[MON_AXES];
    azos_s32 ax[MON_AXES];
    azos_bool pass = (mon_median(k_med) == MON_KAT_EXP_MED);
    azos_u32 i;
    mon_law(k_stick, k_rate, law);
    mon_unmix(k_servo, ax);
    for (i = 0u; i < (azos_u32)MON_AXES; i++) {
        pass = pass && (law[i] == k_law[i]) && (ax[i] == k_unmix[i]);
    }
    return pass;
}

/**
 * @brief The monitor's own health: the known-answer test and the frame clock.
 *
 * @llr LLR-MON-BIT-002 Every frame the known-answer test (LLR-MON-BIT-001) shall run; a failure shall
 *      be latched (MON_FLT_KAT).
 * @llr LLR-MON-BIT-003 Every frame the count of the independent oscillator since the last frame shall
 *      be compared with MON_OSC_PER_FRAME: a difference beyond MON_OSC_TOL shall add one to the clock
 *      counter, a frame within it take one off (not below 0). At MON_CLOCK_FRAMES the clock shall be
 *      latched failed (MON_FLT_CLOCK, detail: the last count).
 * @llr LLR-MON-BIT-004 At the end of MON_PBIT_FRAMES frames the state shall become RUN when neither
 *      is failed, otherwise FAILED; in RUN a failure of either shall make it FAILED. FAILED shall
 *      last until the next start.
 * @trace HLR-MON-011, HLR-MON-012
 */
static void self_test(mon_t *m)
{
    azos_u32 d = (azos_u32)(azos_u16)(m->io->osc - m->osc_prev);
    azos_bool off = (d + MON_OSC_TOL < MON_OSC_PER_FRAME) || (d > MON_OSC_PER_FRAME + MON_OSC_TOL);
    m->osc_prev = m->io->osc;
    if (off) {
        m->clock_count = (m->clock_count < AZOS_U16_MAX) ? (azos_u16)(m->clock_count + 1u) : m->clock_count;
    } else if (m->clock_count > 0u) {
        m->clock_count--;
    } else {
        /* in step */
    }
    m->clock_fail = m->clock_fail || ((azos_u32)m->clock_count >= MON_CLOCK_FRAMES);
    m->kat_fail = m->kat_fail || !kat();
    MON_FAULT(m, MON_FLT_KAT, m->kat_fail, 0u);
    MON_FAULT(m, MON_FLT_CLOCK, m->clock_fail, d);
    if ((m->state == (azos_u8)MON_ST_PBIT) && (m->frame >= MON_PBIT_FRAMES)) {
        m->state = (azos_u8)MON_ST_RUN;
    }
    if ((m->state == (azos_u8)MON_ST_RUN) && (m->kat_fail || m->clock_fail)) {
        m->state = (azos_u8)MON_ST_FAILED;
    }
}

/**
 * @brief Read and check one group of inputs (the gyros or the inceptors).
 *
 * @llr LLR-MON-SEN-003 A group shall be stale (MON_IN_STALE in the result) when its receiver count
 *      has not changed for MON_STALE_FRAMES frames. Each new sample shall be pushed into the median
 *      history of each value; a new sample whose tag equals that of the sample before shall add one
 *      to the frozen count, any other clear it; at frozen_n the group is frozen (MON_IN_FROZEN). The
 *      frames in a row with a new sample shall be counted (saturating; 0 in a frame without). A
 *      value above hi or below lo (lo0 for the first value) is out of range (MON_IN_RANGE, the
 *      value's index in *axis). The values used shall be the medians of the histories, and those of
 *      the frame before kept.
 * @trace HLR-MON-003
 */
static azos_u32 input_group(mon_grp_t *g, const azos_s16 *raw, azos_u32 n, azos_u8 rx, azos_u8 tag,
                            azos_u32 frozen_n, azos_s32 lo0, azos_s32 lo, azos_s32 hi, azos_u32 *axis)
{
    azos_u32 r = 0u;
    azos_bool fresh = (rx != g->rx);
    azos_u32 i;
    g->rx = rx;
    g->stale = fresh ? (azos_u8)0u : ((g->stale < AZOS_U8_MAX) ? (azos_u8)(g->stale + 1u) : g->stale);
    g->run = !fresh ? (azos_u8)0u : ((g->run < AZOS_U8_MAX) ? (azos_u8)(g->run + 1u) : g->run);
    if (fresh) {
        count(&g->same, tag == g->tag);
        g->tag = tag;
    }
    for (i = 0u; i < n; i++) {
        azos_s32 v = (azos_s32)raw[i];
        if ((v > hi) || (v < ((i == 0u) ? lo0 : lo))) {
            r |= MON_IN_RANGE;
            *axis = i;
        }
        if (fresh) {
            push(g->hist[i], v);
        }
        g->prev[i] = g->used[i];
        g->used[i] = mon_median(g->hist[i]);
    }
    r |= ((azos_u32)g->stale >= MON_STALE_FRAMES) ? MON_IN_STALE : 0u;
    r |= ((azos_u32)g->same >= frozen_n) ? MON_IN_FROZEN : 0u;
    return r;
}

/**
 * @brief Read and check the lane's rate gyros and inceptor sensors.
 *
 * @llr LLR-MON-SEN-004 The gyros (input_group with the receiver count, the sequence number of the
 *      gyro unit as tag, MON_GYRO_FROZEN_FRAMES and the range +-(MON_GYRO_SAT - 1)) shall be usable
 *      when not stale, not frozen, in range, their status is 0 and no jump is latched. In RUN, after
 *      more than MON_MEDIAN_N frames in a row with a new sample, a change of a used rate by more
 *      than MON_GYRO_STEP_MAX from one frame to the next (faster than any rotation of the aircraft)
 *      shall latch a jump. MON_FLT_GYRO_STALE, MON_FLT_GYRO_FROZEN,
 *      MON_FLT_GYRO_RANGE (detail: the axis), MON_FLT_GYRO_STATUS (detail: the status) and
 *      MON_FLT_GYRO_JUMP (detail: the axis) shall each be set while their condition holds, in RUN.
 * @llr LLR-MON-SEN-005 The inceptors (input_group with the conversion count, the level of the
 *      reference channel as tag, MON_REF_FROZEN_FRAMES, and the range -MON_INCEPT_TOL for the
 *      collective, -(MON_INCEPT_FS + MON_INCEPT_TOL) for the others, up to MON_INCEPT_FS +
 *      MON_INCEPT_TOL) shall be usable when not stale, not frozen, in range and the reference channel
 *      reads within MON_INCEPT_REF_TOL of MON_INCEPT_REF_LO (level 0) or MON_INCEPT_REF_HI (level 1):
 *      a converter that repeats its last conversion shows the same level twice. MON_FLT_INCEPT_STALE,
 *      MON_FLT_INCEPT_FROZEN and MON_FLT_INCEPT_RANGE (detail: the axis, MON_DETAIL_REF for the
 *      reference channel) likewise.
 * @trace HLR-MON-003
 */
static void sensors(mon_t *m)
{
    const mon_io_t *io = m->io;
    azos_bool run = (m->state == (azos_u8)MON_ST_RUN);
    azos_s32 ref = (azos_s32)io->incept_ref;
    azos_bool lo = (ref >= (MON_INCEPT_REF_LO - MON_INCEPT_REF_TOL)) && (ref <= (MON_INCEPT_REF_LO + MON_INCEPT_REF_TOL));
    azos_bool hi = (ref >= (MON_INCEPT_REF_HI - MON_INCEPT_REF_TOL)) && (ref <= (MON_INCEPT_REF_HI + MON_INCEPT_REF_TOL));
    azos_u32 g_axis = 0u;
    azos_u32 c_axis = 0u;
    azos_u32 j_axis = 0u;
    azos_u32 g = input_group(&m->gyro, io->gyro, MON_GYROS, io->gyro_rx, io->gyro_seq, MON_GYRO_FROZEN_FRAMES,
                             -(MON_GYRO_SAT - 1), -(MON_GYRO_SAT - 1), MON_GYRO_SAT - 1, &g_axis);
    azos_u32 c = input_group(&m->incept, io->incept, MON_AXES, io->incept_rx, (azos_u8)(hi ? 1u : 0u),
                             MON_REF_FROZEN_FRAMES, -MON_INCEPT_TOL, -(MON_INCEPT_FS + MON_INCEPT_TOL),
                             MON_INCEPT_FS + MON_INCEPT_TOL, &c_axis);
    azos_bool jump = AZOS_FALSE;
    azos_u32 i;
    if (!lo && !hi) {
        c |= MON_IN_RANGE;
        c_axis = MON_DETAIL_REF;
    }
    for (i = 0u; i < (azos_u32)MON_GYROS; i++) {
        azos_s32 d = m->gyro.used[i] - m->gyro.prev[i];
        if (run && ((azos_u32)m->gyro.run > MON_MEDIAN_N) && ((d > MON_GYRO_STEP_MAX) || (d < -MON_GYRO_STEP_MAX))) {
            jump = AZOS_TRUE;
            j_axis = i;
        }
    }
    m->gyro_jump = m->gyro_jump || jump;
    m->gyro.ok = (g == 0u) && (io->gyro_status == 0u) && !m->gyro_jump;
    m->incept.ok = (c == 0u);
    MON_FAULT(m, MON_FLT_GYRO_STALE, run && ((g & MON_IN_STALE) != 0u), m->gyro.stale);
    MON_FAULT(m, MON_FLT_GYRO_FROZEN, run && ((g & MON_IN_FROZEN) != 0u), m->gyro.same);
    MON_FAULT(m, MON_FLT_GYRO_RANGE, run && ((g & MON_IN_RANGE) != 0u), g_axis);
    MON_FAULT(m, MON_FLT_GYRO_STATUS, run && (io->gyro_status != 0u), io->gyro_status);
    MON_FAULT(m, MON_FLT_GYRO_JUMP, m->gyro_jump, j_axis);
    MON_FAULT(m, MON_FLT_INCEPT_STALE, run && ((c & MON_IN_STALE) != 0u), m->incept.stale);
    MON_FAULT(m, MON_FLT_INCEPT_FROZEN, run && ((c & MON_IN_FROZEN) != 0u), m->incept.same);
    MON_FAULT(m, MON_FLT_INCEPT_RANGE, run && ((c & MON_IN_RANGE) != 0u), c_axis);
}

/**
 * @brief Read the commands the lane's MCE channels took (the read-back).
 *
 * @llr LLR-MON-RBK-001 For each actuator, a tap frame received since the last frame that passes
 *      mon_tap_decode and names that actuator shall be taken: its flags kept, its command pushed
 *      into the median history and its age cleared; a frame that does not pass shall be refused
 *      (MON_FLT_RB_CRC, detail: the actuator). Without a frame taken the age shall grow by one
 *      (saturating).
 * @llr LLR-MON-RBK-002 While a taken frame says the lane drives the channel (MON_TAP_F_DRIVEN
 *      without MON_TAP_F_BACKUP), a lane command counter equal to that of the frame before shall add
 *      one to the frozen count, a different one clear it; a frame without the lane driving shall
 *      clear it.
 * @llr LLR-MON-RBK-003 A read-back is valid while its age is below MON_RB_STALE_FRAMES and its
 *      frozen count below MON_RB_FROZEN_FRAMES; driven while valid and its flags say the lane drives
 *      the channel. The filtered command shall follow the median of the history by 1 / MON_FILT_DIV
 *      of its error per frame, and start at it when the read-back becomes valid. In RUN,
 *      MON_FLT_RB_STALE and MON_FLT_RB_FROZEN (detail: the actuator) shall be set while so.
 * @trace HLR-MON-004
 */
static void readback(mon_t *m)
{
    const mon_io_t *io = m->io;
    azos_bool run = (m->state == (azos_u8)MON_ST_RUN);
    azos_bool crc_bad = AZOS_FALSE;
    azos_bool stale = AZOS_FALSE;
    azos_bool frozen = AZOS_FALSE;
    azos_u32 bad_act = 0u;
    azos_u32 stale_act = 0u;
    azos_u32 frozen_act = 0u;
    azos_u32 a;
    m->heard = 0u;
    for (a = 0u; a < (azos_u32)MON_ACTS; a++) {
        mon_rb_t *r = &m->rb[a];
        azos_bool fresh = AZOS_FALSE;
        azos_bool was = r->valid;
        if (io->rx_count[a] != r->seen) {
            mon_tap_frame_t t;
            r->seen = io->rx_count[a];
            if (mon_tap_decode(io->rx[a], &t) && ((azos_u32)t.act == a)) {
                azos_bool drv = ((t.flags & MON_TAP_F_DRIVEN) != 0u) && ((t.flags & MON_TAP_F_BACKUP) == 0u);
                azos_u32 k;
                count(&r->same, drv && (t.ctr == r->ctr));
                r->ctr = t.ctr;
                r->flags = t.flags;
                for (k = 0u; k < (was ? 1u : MON_MEDIAN_N); k++) {
                    push(r->hist, (azos_s32)t.cmd);
                }
                fresh = AZOS_TRUE;
            } else {
                crc_bad = AZOS_TRUE;
                bad_act = a;
            }
        }
        r->age = fresh ? (azos_u8)0u : ((r->age < AZOS_U8_MAX) ? (azos_u8)(r->age + 1u) : r->age);
        r->valid = ((azos_u32)r->age < MON_RB_STALE_FRAMES) && ((azos_u32)r->same < MON_RB_FROZEN_FRAMES);
        r->driven = r->valid && ((r->flags & MON_TAP_F_DRIVEN) != 0u) && ((r->flags & MON_TAP_F_BACKUP) == 0u);
        if (r->valid) {
            azos_s32 med = mon_median(r->hist) * MON_FILT_ONE;
            r->filt = was ? (r->filt + ((med - r->filt) / MON_FILT_DIV)) : med;
            m->heard = (azos_u8)(m->heard | (1u << a));
        }
        if ((azos_u32)r->age >= MON_RB_STALE_FRAMES) {
            stale = AZOS_TRUE;
            stale_act = a;
        }
        if ((azos_u32)r->same >= MON_RB_FROZEN_FRAMES) {
            frozen = AZOS_TRUE;
            frozen_act = a;
        }
    }
    MON_FAULT(m, MON_FLT_RB_CRC, crc_bad, bad_act);
    MON_FAULT(m, MON_FLT_RB_STALE, run && stale, stale_act);
    MON_FAULT(m, MON_FLT_RB_FROZEN, run && frozen, frozen_act);
}

/**
 * @brief The relay: its test at start on the ground, and its contact against its coils.
 *
 * @llr LLR-MON-RLY-001 A monitor started on the ground with its relay closed shall test the relay:
 *      drive the trip coil until frame MON_RTEST_FRAMES, then the closing coil until frame
 *      MON_RTEST_FRAMES x 2. A contact not open at the end of the first, or not closed at the end of
 *      the second, shall be a relay failure (MON_FLT_RELAY, detail MON_DETAIL_TEST_OPEN or
 *      MON_DETAIL_TEST_CLOSE), latched until the reset on the ground.
 * @llr LLR-MON-RLY-002 Outside the test the relay disagrees with the coils while the monitor has
 *      tripped and its contact reads closed, or has not tripped, is not closing it, and the contact
 *      reads open. A disagreement for MON_RELAY_FRAMES frames shall be a relay failure (detail
 *      MON_DETAIL_NOT_OPEN or MON_DETAIL_OPEN), latched until the reset on the ground.
 * @trace HLR-MON-009, HLR-MON-012
 */
static void relay(mon_t *m)
{
    azos_bool open = (((azos_u32)m->io->din & MON_DIN_OPEN) != 0u);
    azos_u32 detail = 0u;
    if (m->rtest != (azos_u8)MON_RT_NONE) {
        if ((m->rtest == (azos_u8)MON_RT_OPENING) && (m->frame >= MON_RTEST_FRAMES)) {
            detail = open ? 0u : MON_DETAIL_TEST_OPEN;
            m->rtest = (azos_u8)MON_RT_CLOSING;
        } else if ((m->rtest == (azos_u8)MON_RT_CLOSING) && (m->frame >= (MON_RTEST_FRAMES * MON_PAIR))) {
            detail = open ? MON_DETAIL_TEST_CLOSE : 0u;
            m->rtest = (azos_u8)MON_RT_NONE;
        } else {
            /* a coil is being driven */
        }
        m->relay_count = 0u;
    } else {
        count(&m->relay_count, (m->tripped && !open) || (!m->tripped && (m->close_send == 0u) && open));
        if ((azos_u32)m->relay_count >= MON_RELAY_FRAMES) {
            detail = m->tripped ? MON_DETAIL_NOT_OPEN : MON_DETAIL_OPEN;
        }
    }
    if ((detail != 0u) && !m->relay_fail) {
        m->relay_fail = AZOS_TRUE;
        MON_FAULT(m, MON_FLT_RELAY, AZOS_TRUE, detail);
    }
}

/**
 * @brief Decide what may be checked: arming, masks and the latch reset on the ground.
 *
 * @llr LLR-MON-ARM-001 The monitor shall count the frames its weight-on-wheels discrete has said
 *      airborne (saturating; 0 on the ground). A change of the DIRECT LAW discrete shall start a
 *      mask of MON_MASK_LAW_FRAMES frames.
 * @llr LLR-MON-ARM-002 The monitor shall be able to check (ok) in RUN, with no known-answer, clock or relay
 *      failure and the gyros and inceptors usable.
 * @llr LLR-MON-ARM-003 An axis shall be watched when the monitor is ok, has not tripped, has been
 *      airborne for MON_AIR_FRAMES, no mask runs, and the read-backs it is made of are driven by the
 *      lane (the collective, longitudinal and lateral axes: FWD, LEFT and RIGHT; the pedal: TAIL).
 * @llr LLR-MON-ARM-004 The weight-on-wheels state shall be the discrete's state at the start, and
 *      afterwards take the discrete's state once it has read other than the state for
 *      MON_GROUND_FRAMES frames in a row; the airborne count and the reset use this state.
 * @llr LLR-MON-RST-001 With the weight-on-wheels state on the ground and the reset discrete closed
 *      for MON_RESET_FRAMES frames, after it was seen open (LLR-MON-RST-002), a tripped monitor or
 *      one with a relay failure shall clear the trip, pulse the closing coil for MON_CLOSE_FRAMES
 *      frames and report MON_FLT_RESET for one frame; in the air the reset discrete shall do
 *      nothing.
 * @llr LLR-MON-RST-002 The reset discrete shall count as seen open once it reads open while the
 *      monitor is tripped or has a relay failure, and as not seen while it has neither; a reset
 *      discrete closed for MON_RESET_STUCK_FRAMES frames in a row shall be reported as
 *      MON_FLT_RESET_STUCK while it stays closed.
 * @trace HLR-MON-007, HLR-MON-009, HLR-MON-010, HLR-MON-014, HLR-MON-016
 */
static void arm(mon_t *m, azos_bool watch[MON_AXES])
{
    azos_u32 din = (azos_u32)m->io->din;
    azos_bool rst = (din & MON_DIN_RESET) != 0u;
    azos_bool ground;
    azos_bool direct = (din & MON_DIN_DIRECT) != 0u;
    azos_bool did_reset = AZOS_FALSE;
    azos_bool swash = m->rb[MON_ACT_FWD].driven && m->rb[MON_ACT_LEFT].driven && m->rb[MON_ACT_RIGHT].driven;
    azos_bool can;
    count(&m->ground_count, ((din & MON_DIN_GROUND) != 0u) != m->ground);
    if ((azos_u32)m->ground_count >= MON_GROUND_FRAMES) {
        m->ground = !m->ground;
        m->ground_count = 0u;
    }
    ground = m->ground;
    count(&m->air_count, !ground);
    if (direct != m->direct) {
        m->mask_count = (azos_u16)MON_MASK_LAW_FRAMES;
    } else if (m->mask_count > 0u) {
        m->mask_count--;
    } else {
        /* no mask */
    }
    m->direct = direct;
    if (!m->tripped && !m->relay_fail) {
        m->reset_open = AZOS_FALSE;
    } else if (!rst) {
        m->reset_open = AZOS_TRUE;
    } else {
        /* held: as it was */
    }
    count(&m->reset_held, rst);
    MON_FAULT(m, MON_FLT_RESET_STUCK, (azos_u32)m->reset_held >= MON_RESET_STUCK_FRAMES, 0u);
    count(&m->reset_count, ground && rst && m->reset_open);
    if (((azos_u32)m->reset_count == MON_RESET_FRAMES) && (m->tripped || m->relay_fail)) {
        m->tripped = AZOS_FALSE;
        m->trip_why = (azos_u8)MON_WHY_NONE;
        m->close_send = (azos_u16)MON_CLOSE_FRAMES;
        m->relay_count = 0u;
        m->relay_fail = AZOS_FALSE;
        MON_FAULT(m, MON_FLT_RELAY, AZOS_FALSE, 0u);
        did_reset = AZOS_TRUE;
    } else if (m->close_send > 0u) {
        m->close_send--;
    } else {
        /* nothing to close */
    }
    MON_FAULT(m, MON_FLT_RESET, did_reset, 0u);
    m->ok = (m->state == (azos_u8)MON_ST_RUN) && !m->kat_fail && !m->clock_fail && !m->relay_fail &&
            m->gyro.ok && m->incept.ok;
    can = m->ok && !m->tripped && ((azos_u32)m->air_count >= MON_AIR_FRAMES) && (m->mask_count == 0u);
    watch[MON_AX_COLL] = can && swash;
    watch[MON_AX_LON] = can && swash;
    watch[MON_AX_LAT] = can && swash;
    watch[MON_AX_PED] = can && m->rb[MON_ACT_TAIL].driven;
}

/**
 * @brief Compare the read-back with the band, confirm, trip.
 *
 * @llr LLR-MON-BND-002 The centre of the band shall be mon_law of the rates and inceptors used, the
 *      cyclic and pedal inceptors taken as zero unless the DIRECT LAW switch is on, and the measured
 *      axes mon_unmix of the filtered read-backs.
 * @llr LLR-MON-BND-003 For an axis not watched, or in its first MON_SETTLE_FRAMES frames of being
 *      watched, the trim shall be set to the measured axis minus the centre, and the confirmation
 *      counter and the out-of-band flag cleared.
 * @llr LLR-MON-BND-004 For a watched axis the deviation shall be measured minus centre minus trim.
 *      The upper edge shall be the axis's MON_BAND_* plus the stabilising widening when it is
 *      positive plus the pilot's widening when it is positive, the lower edge minus MON_BAND_* plus
 *      each when it is negative. The stabilising widening is MON_WQ x pitch rate (longitudinal),
 *      -MON_WP x roll rate (lateral), -MON_WR x yaw rate (pedal); the pilot's widening is MON_WSTICK
 *      x the axis's inceptor (longitudinal, lateral, pedal); each / MON_GAIN_ONE, and none for the
 *      collective. While the axis is watched, the widening of each side (stabilising plus pilot's)
 *      shall fall by no more than MON_WIDEN_FALL per frame; while it is not, it shall be the
 *      widening of the frame. An axis inside the band shall go out above the upper or below the
 *      lower edge; an axis out shall come back only inside both edges narrowed by MON_HYST.
 * @llr LLR-MON-BND-008 While the collective is not watched the followed collective shall be set to the
 *      measured collective; while it is, it shall follow it by 1 / MON_COLL_DIV of the difference per
 *      frame. The edges of the longitudinal and lateral axes shall be widened either side by MON_KC x
 *      |measured - followed collective| / MON_GAIN_ONE, and their trim step limit raised by MON_KC x
 *      the change of the followed collective in the frame / MON_GAIN_ONE.
 * @llr LLR-MON-BND-005 A watched axis whose measured value minus centre moved by more than
 *      MON_RATE_MAX since the last frame shall be out on rate.
 * @llr LLR-MON-BND-006 The confirmation counter of an axis out (on size or rate) shall go up by one,
 *      of an axis in down by one (not below 0); only while in the band shall the trim follow the
 *      deviation from the centre: on the longitudinal and lateral axes by its error limited to
 *      +-MON_TRIM_STEP_CYC per frame, on the collective and pedal by 1 / MON_TRIM_DIV of its error
 *      per frame.
 * @llr LLR-MON-BND-007 At MON_TRIP_FRAMES the monitor shall trip: latch the trip with its axis and
 *      reason, and report MON_FLT_TRIP (detail: axis x MON_DETAIL_AXIS + reason). A counter of
 *      MON_EXCURSION_FRAMES or more on any axis shall be reported as MON_FLT_EXCURSION (detail: the
 *      axis) while it lasts.
 * @trace HLR-MON-005, HLR-MON-006, HLR-MON-007, HLR-MON-008
 */
static void band(mon_t *m, const azos_bool watch[MON_AXES])
{
    azos_s32 servo[MON_ACTS];
    azos_s32 widen[MON_AXES];
    azos_s32 pilot[MON_AXES];
    azos_s32 incept[MON_AXES];
    azos_s32 c_prev;
    azos_s32 c_wide;
    azos_s32 c_step;
    azos_bool excursion = AZOS_FALSE;
    azos_u32 exc_axis = 0u;
    azos_u32 x;
    for (x = 0u; x < (azos_u32)MON_ACTS; x++) {
        servo[x] = m->rb[x].filt / MON_FILT_ONE;
    }
    for (x = 0u; x < (azos_u32)MON_AXES; x++) {
        /* in NORMAL and DEGRADED laws the stick commands an attitude or a rate, not the swashplate:
           the centre is the direct law's damping, and the stick widens its side (HLR-MON-006) */
        incept[x] = (m->direct || (x == (azos_u32)MON_AX_COLL)) ? m->incept.used[x] : 0;
    }
    mon_law(incept, m->gyro.used, m->center);
    mon_unmix(servo, m->meas);
    c_prev = m->c_slow;
    if (!watch[MON_AX_COLL]) {
        m->c_slow = m->meas[MON_AX_COLL] * MON_TRIM_ONE;
    } else {
        m->c_slow += ((m->meas[MON_AX_COLL] * MON_TRIM_ONE) - m->c_slow) / MON_COLL_DIV;
    }
    c_wide = (MON_KC * abs_s32(m->meas[MON_AX_COLL] - (m->c_slow / MON_TRIM_ONE))) / MON_GAIN_ONE;
    c_step = (MON_KC * abs_s32(m->c_slow - c_prev)) / MON_GAIN_ONE;
    widen[MON_AX_COLL] = 0;
    widen[MON_AX_LON] = (MON_WQ * m->gyro.used[MON_GYRO_Q]) / MON_GAIN_ONE;
    widen[MON_AX_LAT] = -(MON_WP * m->gyro.used[MON_GYRO_P]) / MON_GAIN_ONE;
    widen[MON_AX_PED] = -(MON_WR * m->gyro.used[MON_GYRO_R]) / MON_GAIN_ONE;
    for (x = 0u; x < (azos_u32)MON_AXES; x++) {
        pilot[x] = (x == (azos_u32)MON_AX_COLL) ? 0 : ((MON_WSTICK * m->incept.used[x]) / MON_GAIN_ONE);
    }
    for (x = 0u; x < (azos_u32)MON_AXES; x++) {
        azos_s32 e = m->meas[x] - m->center[x];
        if (!watch[x] || !m->watched[x]) {
            m->settle[x] = (azos_u16)MON_SETTLE_FRAMES;
        }
        m->watched[x] = watch[x];
        {
            azos_s32 w_hi = ((widen[x] > 0) ? widen[x] : 0) + ((pilot[x] > 0) ? pilot[x] : 0);
            azos_s32 w_lo = ((widen[x] < 0) ? widen[x] : 0) + ((pilot[x] < 0) ? pilot[x] : 0);
            /* the read-back lags the command: a widening that falls at once would leave a
               correct command that followed it outside for a few frames */
            m->w_hi[x] = (!watch[x] || (w_hi > (m->w_hi[x] - MON_WIDEN_FALL))) ? w_hi : (m->w_hi[x] - MON_WIDEN_FALL);
            m->w_lo[x] = (!watch[x] || (w_lo < (m->w_lo[x] + MON_WIDEN_FALL))) ? w_lo : (m->w_lo[x] + MON_WIDEN_FALL);
        }
        m->lim_hi[x] = k_band[x] + m->w_hi[x];
        m->lim_lo[x] = -k_band[x] + m->w_lo[x];
        if ((x == (azos_u32)MON_AX_LON) || (x == (azos_u32)MON_AX_LAT)) {
            m->lim_hi[x] += c_wide;
            m->lim_lo[x] -= c_wide;
        }
        if (!watch[x] || (m->settle[x] > 0u)) {
            m->settle[x] = (m->settle[x] > 0u) ? (azos_u16)(m->settle[x] - 1u) : 0u;
            m->trim[x] = e * MON_TRIM_ONE;
            m->dev[x] = 0;
            m->count[x] = 0u;
            m->out[x] = AZOS_FALSE;
            m->rate_out[x] = AZOS_FALSE;
        } else {
            azos_s32 hyst = m->out[x] ? MON_HYST : 0;
            azos_s32 step = e - m->err_prev[x];
            m->dev[x] = e - (m->trim[x] / MON_TRIM_ONE);
            m->out[x] = (m->dev[x] > (m->lim_hi[x] - hyst)) || (m->dev[x] < (m->lim_lo[x] + hyst));
            m->rate_out[x] = (step > MON_RATE_MAX) || (step < -MON_RATE_MAX);
            if (m->out[x] || m->rate_out[x]) {
                m->count[x] = (m->count[x] < AZOS_U16_MAX) ? (azos_u16)(m->count[x] + 1u) : m->count[x];
            } else {
                m->count[x] = (m->count[x] > 0u) ? (azos_u16)(m->count[x] - 1u) : 0u;
                azos_s32 d = (e * MON_TRIM_ONE) - m->trim[x];
                if ((x == (azos_u32)MON_AX_LON) || (x == (azos_u32)MON_AX_LAT)) {
                    /* no faster than the trim of the law can move (CLAW_TRIM_RATE) */
                    azos_s32 st = MON_TRIM_STEP_CYC + c_step;
                    d = (d > st) ? st : ((d < -st) ? -st : d);
                } else {
                    d /= MON_TRIM_DIV;
                }
                m->trim[x] += d;
            }
            m->count_max[x] = (m->count[x] > m->count_max[x]) ? m->count[x] : m->count_max[x];
            if ((azos_u32)m->count[x] >= MON_EXCURSION_FRAMES) {
                excursion = AZOS_TRUE;
                exc_axis = x;
            }
            if (((azos_u32)m->count[x] >= MON_TRIP_FRAMES) && !m->tripped) {
                m->tripped = AZOS_TRUE;
                m->trip_axis = (azos_u8)x;
                m->trip_why = (azos_u8)(m->out[x] ? MON_WHY_SIZE : MON_WHY_RATE);
                MON_FAULT(m, MON_FLT_TRIP, AZOS_TRUE, (x * MON_DETAIL_AXIS) + (azos_u32)m->trip_why);
            }
        }
        m->err_prev[x] = e;
    }
    MON_FAULT(m, MON_FLT_EXCURSION, excursion, exc_axis);
    if (!m->tripped) {
        MON_FAULT(m, MON_FLT_TRIP, AZOS_FALSE, 0u);
    }
}

/**
 * @brief Drive the relay coils and send the status frame.
 *
 * @llr LLR-MON-OUT-001 The trip coil output MON_DOUT_TRIP shall be set while tripped or in the
 *      opening part of the relay test, and the closing coil output MON_DOUT_CLOSE while the reset
 *      pulse runs or in the closing part of the relay test.
 * @llr LLR-MON-OUT-002 Every frame the monitor shall write one status frame (LLR-MON-LNK-004) with
 *      the next sequence number and the flags: the heard bit of each actuator whose read-back is
 *      valid, MON_STS_F_OK while ok, MON_STS_F_TRIP while tripped; and count it.
 * @trace HLR-MON-009, HLR-MON-013
 */
static void outputs(mon_t *m)
{
    mon_io_t *io = m->io;
    mon_sts_frame_t s;
    azos_u32 flags = (azos_u32)m->heard & MON_STS_HEARD_MASK;
    azos_u32 dout = 0u;
    if (m->tripped) {
        dout |= MON_DOUT_TRIP;
        flags |= MON_STS_F_TRIP;
    }
    if (m->rtest == (azos_u8)MON_RT_OPENING) {
        dout |= MON_DOUT_TRIP;
    }
    if ((m->close_send > 0u) || (m->rtest == (azos_u8)MON_RT_CLOSING)) {
        dout |= MON_DOUT_CLOSE;
    }
    if (m->ok) {
        flags |= MON_STS_F_OK;
    }
    m->seq++;
    s.seq = m->seq;
    s.flags = (azos_u8)flags;
    mon_sts_encode(&s, io->tx);
    io->tx_count++;
    io->dout = (azos_u8)dout;
}

/**
 * @brief Start the monitor.
 *
 * @llr LLR-MON-INI-001 mon_init shall clear the monitor's data, keep the device registers, start in
 *      PBIT and take the present receiver counts, oscillator count, DIRECT LAW and weight-on-wheels
 *      discretes. With the relay contact reading open it shall start tripped (the relay latches
 *      without power) and report MON_FLT_TRIP with the detail MON_DETAIL_RESTORED; with it closed
 *      on the ground it shall start the relay test (LLR-MON-RLY-001). A NULL register argument
 *      shall leave the monitor without registers, so that mon_step reports it.
 * @trace HLR-MON-001, HLR-MON-009, HLR-MON-011, HLR-MON-016
 */
void mon_init(mon_t *m, mon_io_t *io)
{
    if (m != NULL) {
        azos_u32 i;
        azos_u8 *p = (azos_u8 *)m;
        for (i = 0u; i < (azos_u32)sizeof(*m); i++) {
            p[i] = 0u;
        }
        m->io = io;
        m->state = (azos_u8)MON_ST_PBIT;
        for (i = 0u; i < (azos_u32)MON_ACTS; i++) {
            m->rb[i].age = AZOS_U8_MAX;
        }
        if (io != NULL) {
            m->gyro.rx = io->gyro_rx;
            m->gyro.tag = (azos_u8)(io->gyro_seq - 1u);
            m->incept.rx = io->incept_rx;
            m->osc_prev = io->osc;
            m->direct = (((azos_u32)io->din & MON_DIN_DIRECT) != 0u);
            m->ground = (((azos_u32)io->din & MON_DIN_GROUND) != 0u);
            for (i = 0u; i < (azos_u32)MON_ACTS; i++) {
                m->rb[i].seen = io->rx_count[i];
            }
            if (((azos_u32)io->din & MON_DIN_OPEN) != 0u) {
                m->tripped = AZOS_TRUE;
                MON_FAULT(m, MON_FLT_TRIP, AZOS_TRUE, MON_DETAIL_RESTORED);
            } else if (((azos_u32)io->din & MON_DIN_GROUND) != 0u) {
                m->rtest = (azos_u8)MON_RT_OPENING;
            } else {
                /* started in the air: no relay test */
            }
        }
    }
}

/**
 * @brief One frame of the monitor.
 *
 * @llr LLR-MON-STP-001 mon_step shall count the frame, toggle the watchdog output, then run the
 *      self-test, read the sensors, read the read-back, check the relay, decide what may be checked,
 *      compare with the band and write the outputs, in this order. Without device registers it shall
 *      report MON_FLT_PARAM and do nothing else; a NULL monitor shall do nothing.
 * @trace HLR-MON-001, HLR-MON-002
 */
void mon_step(mon_t *m)
{
    if (m != NULL) {
        m->frame++;
        if (m->io == NULL) {
            MON_FAULT(m, MON_FLT_PARAM, AZOS_TRUE, 0u);
        } else {
            azos_bool watch[MON_AXES];
            m->io->wdg = (azos_u8)(m->io->wdg ^ 1u);
            self_test(m);
            sensors(m);
            readback(m);
            relay(m);
            arm(m, watch);
            band(m, watch);
            outputs(m);
        }
    }
}
