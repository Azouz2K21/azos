/**
 * @file bcu.c
 * @brief Backup control unit: one cyclic function of 5 ms. See bcu.h.
 *
 * Each frame: read and check the unit's own sensors, read the status frames of the motor control
 * electronics (MCE), decide the engagement, compute the direct law around the trim, mix it to
 * the four servos and send the command frame.
 */
#include <stddef.h>

#include "bcu.h"
#include "bcu_link.h"

#define BCU_FILE_ID BCU_FILE_BCU

/** The catalogue of faults/bcu.ini: code, severity and text of every fault of the unit. */
typedef struct {
    azos_u16 code;
    azos_u8 severity;
    const azos_char *text;
} bcu_fault_def_t;

#define BCU_ROW(name, code, sev, text) { (azos_u16)(code), (azos_u8)BCU_##sev, (text) },
static const bcu_fault_def_t k_faults[] = { BCU_FAULTS(BCU_ROW) };

/**
 * @brief Catalogue entry of a fault code.
 *
 * @llr LLR-BCU-FLT-001 fault_def shall return the catalogue entry with the code, or NULL when
 *      the catalogue has none.
 * @trace HLR-BCU-011
 */
static const bcu_fault_def_t *fault_def(azos_u16 code)
{
    const bcu_fault_def_t *d = NULL;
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
 * @llr LLR-BCU-FLT-002 bcu_fault_severity shall return the severity of the code in the
 *      catalogue, and FATAL for a code that is not in it.
 * @trace HLR-BCU-011
 */
azos_u8 bcu_fault_severity(azos_u16 code)
{
    const bcu_fault_def_t *d = fault_def(code);
    return (d != NULL) ? d->severity : (azos_u8)BCU_AZOS_SEV_FATAL;
}

/**
 * @brief Text of a fault code.
 *
 * @llr LLR-BCU-FLT-003 bcu_fault_text shall return the text of the code in the catalogue, and an
 *      empty string for a code that is not in it.
 * @trace HLR-BCU-011
 */
const azos_char *bcu_fault_text(azos_u16 code)
{
    const bcu_fault_def_t *d = fault_def(code);
    return (d != NULL) ? d->text : "";
}

/**
 * @brief Report a fault as detected or not detected.
 *
 * @llr LLR-BCU-FLT-004 For a code below BCU_FAULT_CODES, bcu_fault shall keep whether the fault
 *      is active. When it becomes active it shall write one record into the ring of BCU_LOG_N
 *      records, over the oldest: the time (frames x BCU_FRAME_MS), the code, the catalogue
 *      severity, the state of the unit as source, the file, function and line given, and the
 *      detail; it shall count the records written (saturating). A fault that stays active shall
 *      not be written again.
 * @llr LLR-BCU-FLT-005 A NULL unit or a code not below BCU_FAULT_CODES shall change nothing.
 * @trace HLR-BCU-011
 */
void bcu_fault(bcu_t *b, azos_u16 code, azos_bool active, azos_u16 file, const azos_char *func,
               azos_u16 line, azos_u32 detail)
{
    if ((b != NULL) && ((azos_u32)code < BCU_FAULT_CODES)) {
        azos_u32 bit = (azos_u32)1u << code;
        if (!active) {
            b->active &= ~bit;
        } else if ((b->active & bit) == 0u) {
            bcu_fault_rec_t *r = &b->log[b->log_head];
            b->active |= bit;
            r->time_ms = b->frame * BCU_FRAME_MS;
            r->code = code;
            r->severity = bcu_fault_severity(code);
            r->source = b->state;
            r->file = file;
            r->line = line;
            r->func = func;
            r->detail = detail;
            b->log_head = (azos_u16)(((azos_u32)b->log_head + 1u) % BCU_LOG_N);
            if (b->log_count < AZOS_U16_MAX) {
                b->log_count++;
            }
        } else {
            /* still active: one record per occurrence */
        }
    }
}

/**
 * @brief Whether a fault is active.
 *
 * @llr LLR-BCU-FLT-006 bcu_fault_active shall be true when the code is below BCU_FAULT_CODES and
 *      its fault was reported detected in its last report.
 * @trace HLR-BCU-011
 */
azos_bool bcu_fault_active(const bcu_t *b, azos_u16 code)
{
    return (b != NULL) && ((azos_u32)code < BCU_FAULT_CODES) && ((b->active & ((azos_u32)1u << code)) != 0u);
}

/**
 * @brief Limit a value.
 *
 * @llr LLR-BCU-LAW-001 limit shall return the value limited to lo .. hi.
 * @trace HLR-BCU-004
 */
static azos_s32 limit(azos_s32 v, azos_s32 lo, azos_s32 hi)
{
    azos_s32 r = v;
    if (r < lo) {
        r = lo;
    } else if (r > hi) {
        r = hi;
    } else {
        /* inside */
    }
    return r;
}

/**
 * @brief The direct law: stick to axis with rate damping, without trim.
 *
 * @llr LLR-BCU-LAW-002 bcu_law shall compute, in integers: collective = lever x BCU_Q15_ONE /
 *      BCU_INCEPT_FS; longitudinal = (BCU_KS x stick + BCU_KQ x pitch rate) / BCU_GAIN_ONE;
 *      lateral = (BCU_KS x stick - BCU_KP x roll rate) / BCU_GAIN_ONE; pedal = (BCU_KS x pedal -
 *      BCU_KR x yaw rate - BCU_KFF x (collective - BCU_Q15_HALF)) / BCU_GAIN_ONE; inceptors and
 *      rates in sensor counts, axes in Q15.
 * @trace HLR-BCU-004
 */
void bcu_law(const azos_s32 stick[BCU_AXES], const azos_s32 rate[BCU_GYROS], azos_s32 axis[BCU_AXES])
{
    axis[BCU_AX_COLL] = (stick[BCU_AX_COLL] * BCU_Q15_ONE) / BCU_INCEPT_FS;
    axis[BCU_AX_LON] = ((BCU_KS * stick[BCU_AX_LON]) + (BCU_KQ * rate[BCU_GYRO_Q])) / BCU_GAIN_ONE;
    axis[BCU_AX_LAT] = ((BCU_KS * stick[BCU_AX_LAT]) - (BCU_KP * rate[BCU_GYRO_P])) / BCU_GAIN_ONE;
    axis[BCU_AX_PED] = ((BCU_KS * stick[BCU_AX_PED]) - (BCU_KR * rate[BCU_GYRO_R]) -
                        (BCU_KFF * (axis[BCU_AX_COLL] - BCU_Q15_HALF))) / BCU_GAIN_ONE;
}

/**
 * @brief Mix the four axes to the four servos.
 *
 * @llr LLR-BCU-LAW-003 bcu_mix shall limit the collective to 0 .. BCU_Q15_ONE and the other axes
 *      to +-BCU_Q15_ONE and give, each limited to +-BCU_Q15_ONE: FWD = z0 - BCU_MIX_CYC x
 *      longitudinal, LEFT = z0 + BCU_MIX_CYC x lateral, RIGHT = z0 - BCU_MIX_CYC x lateral, TAIL =
 *      pedal, with z0 = BCU_MIX_COLL x (2 x collective - 1), all in Q15.
 * @trace HLR-BCU-005
 */
void bcu_mix(const azos_s32 axis[BCU_AXES], azos_s16 servo[BCU_ACTS])
{
    azos_s32 coll = limit(axis[BCU_AX_COLL], 0, BCU_Q15_ONE);
    azos_s32 lon = limit(axis[BCU_AX_LON], -BCU_Q15_ONE, BCU_Q15_ONE);
    azos_s32 lat = limit(axis[BCU_AX_LAT], -BCU_Q15_ONE, BCU_Q15_ONE);
    azos_s32 ped = limit(axis[BCU_AX_PED], -BCU_Q15_ONE, BCU_Q15_ONE);
    azos_s32 z0 = (BCU_MIX_COLL * ((coll + coll) - BCU_Q15_ONE)) / BCU_Q15_ONE;
    azos_s32 cl = (BCU_MIX_CYC * lon) / BCU_Q15_ONE;
    azos_s32 cy = (BCU_MIX_CYC * lat) / BCU_Q15_ONE;
    servo[BCU_ACT_FWD] = (azos_s16)limit(z0 - cl, -BCU_Q15_ONE, BCU_Q15_ONE);
    servo[BCU_ACT_LEFT] = (azos_s16)limit(z0 + cy, -BCU_Q15_ONE, BCU_Q15_ONE);
    servo[BCU_ACT_RIGHT] = (azos_s16)limit(z0 - cy, -BCU_Q15_ONE, BCU_Q15_ONE);
    servo[BCU_ACT_TAIL] = (azos_s16)ped;
}

/**
 * @brief The axes that give four servo positions: the inverse of bcu_mix.
 *
 * @llr LLR-BCU-LAW-004 bcu_unmix shall give, in Q15 and limited as the axes of bcu_mix: z0 =
 *      (LEFT + RIGHT) / 2; collective = (z0 / BCU_MIX_COLL + 1) / 2; longitudinal = (z0 - FWD) /
 *      BCU_MIX_CYC; lateral = (LEFT - RIGHT) / (2 x BCU_MIX_CYC); pedal = TAIL.
 * @trace HLR-BCU-005
 */
void bcu_unmix(const azos_s32 servo[BCU_ACTS], azos_s32 axis[BCU_AXES])
{
    azos_s32 z0 = (servo[BCU_ACT_LEFT] + servo[BCU_ACT_RIGHT]) / BCU_PAIR;
    axis[BCU_AX_COLL] = limit(((z0 * BCU_Q15_HALF) / BCU_MIX_COLL) + BCU_Q15_HALF, 0, BCU_Q15_ONE);
    axis[BCU_AX_LON] = limit(((z0 - servo[BCU_ACT_FWD]) * BCU_Q15_HALF) / (BCU_MIX_CYC / BCU_PAIR),
                             -BCU_Q15_ONE, BCU_Q15_ONE);
    axis[BCU_AX_LAT] = limit(((servo[BCU_ACT_LEFT] - servo[BCU_ACT_RIGHT]) * BCU_Q15_HALF) / BCU_MIX_CYC,
                             -BCU_Q15_ONE, BCU_Q15_ONE);
    axis[BCU_AX_PED] = limit(servo[BCU_ACT_TAIL], -BCU_Q15_ONE, BCU_Q15_ONE);
}

/**
 * @brief Set and clear confirmation of a condition.
 *
 * @llr LLR-BCU-ROB-001 bcu_confirm shall count the frames in a row with the condition and the
 *      frames in a row without it (each saturating, each cleared by the other), take the condition
 *      as present once the first count reaches set and as gone once the second reaches clear,
 *      keep its decision in between, and return it.
 * @trace HLR-BCU-014
 */
azos_bool bcu_confirm(bcu_confirm_t *c, azos_bool cond, azos_u32 set, azos_u32 clear)
{
    if (cond) {
        c->off_n = 0u;
        if (c->on_n < AZOS_U16_MAX) {
            c->on_n++;
        }
        if ((azos_u32)c->on_n >= set) {
            c->on = AZOS_TRUE;
        }
    } else {
        c->on_n = 0u;
        if (c->off_n < AZOS_U16_MAX) {
            c->off_n++;
        }
        if ((azos_u32)c->off_n >= clear) {
            c->on = AZOS_FALSE;
        }
    }
    return c->on;
}

/**
 * @brief Magnitude of a value.
 *
 * @llr LLR-BCU-ROB-002 mag shall return the value without its sign.
 * @trace HLR-BCU-014
 */
static azos_s32 mag(azos_s32 v)
{
    return (v < 0) ? -v : v;
}

/**
 * @brief Count a new sample, or a frame without one.
 *
 * @llr LLR-BCU-SEN-003 stale_count shall clear the count when the sample counter differs from the
 *      one of the last frame and add one to it otherwise (saturating), and keep the new counter.
 * @trace HLR-BCU-003
 */
static void stale_count(azos_u8 *last, azos_u8 *n, azos_u8 seq)
{
    if (seq != *last) {
        *n = 0u;
    } else if (*n < AZOS_U8_MAX) {
        (*n)++;
    } else {
        /* saturated */
    }
    *last = seq;
}

/**
 * @brief Read and check the unit's rate gyros.
 *
 * @llr LLR-BCU-SEN-001 The gyros are stale when their sample counter has not changed for
 *      BCU_STALE_FRAMES frames (BCU_FLT_GYRO_STALE), out of range when a count is at or beyond
 *      +-BCU_GYRO_SAT (BCU_FLT_GYRO_RANGE, detail: the axis) and failed when their status word is
 *      not 0 (BCU_FLT_GYRO_STATUS); out of range and status shall be reported after
 *      BCU_SEN_BAD_FRAMES frames in a row, and each of the three shall clear after
 *      BCU_SEN_OK_FRAMES frames without it (BCU_REPORT).
 * @llr LLR-BCU-SEN-004 The gyro set shall be failed while stale or after BCU_SEN_BAD_FRAMES frames
 *      in a row out of range or with a failure status, and usable again only after
 *      BCU_SEN_OK_FRAMES frames in a row without any of these; it shall start failed. Each time it
 *      becomes failed shall be counted; at BCU_GYRO_TRIPS it shall stay failed until bcu_init
 *      (BCU_FLT_GYRO_LATCH, detail: the count).
 * @llr LLR-BCU-SEN-005 The rates used shall be the gyro counts while the set is usable and the
 *      sample is in range with a good status, the rates of the last frame while it is usable and
 *      the sample is not, and 0 while it is failed.
 * @trace HLR-BCU-003, HLR-BCU-014
 */
static void gyros(bcu_t *b)
{
    const bcu_io_t *io = b->io;
    azos_bool range = AZOS_FALSE;
    azos_bool status = (io->gyro_status != 0u);
    azos_bool stale;
    azos_bool was = b->gyro_fail.on;
    azos_u32 bad_axis = 0u;
    azos_u32 i;

    stale_count(&b->gyro_seq, &b->gyro_stale, io->gyro_seq);
    for (i = 0u; i < (azos_u32)BCU_GYROS; i++) {
        if (((azos_s32)io->gyro[i] >= BCU_GYRO_SAT) || ((azos_s32)io->gyro[i] <= -BCU_GYRO_SAT)) {
            range = AZOS_TRUE;
            bad_axis = i;
        }
    }
    stale = ((azos_u32)b->gyro_stale >= BCU_STALE_FRAMES);
    BCU_REPORT(b, BCU_FLT_GYRO_STALE, stale, 1u, b->gyro_stale);
    BCU_REPORT(b, BCU_FLT_GYRO_RANGE, range, BCU_SEN_BAD_FRAMES, bad_axis);
    BCU_REPORT(b, BCU_FLT_GYRO_STATUS, status, BCU_SEN_BAD_FRAMES, io->gyro_status);
    (void)bcu_confirm(&b->gyro_fail,
                      stale || ((azos_u32)b->flt[BCU_FLT_GYRO_RANGE].on_n >= BCU_SEN_BAD_FRAMES) ||
                          ((azos_u32)b->flt[BCU_FLT_GYRO_STATUS].on_n >= BCU_SEN_BAD_FRAMES),
                      1u, BCU_SEN_OK_FRAMES);
    if (b->gyro_fail.on && !was) {
        if (b->gyro_trips < AZOS_U8_MAX) {
            b->gyro_trips++;
        }
        if ((azos_u32)b->gyro_trips >= BCU_GYRO_TRIPS) {
            b->gyro_latched = AZOS_TRUE;
        }
    }
    BCU_FAULT(b, BCU_FLT_GYRO_LATCH, b->gyro_latched, b->gyro_trips);
    b->gyro_ok = !b->gyro_fail.on && !b->gyro_latched;
    for (i = 0u; i < (azos_u32)BCU_GYROS; i++) {
        if (!b->gyro_ok) {
            b->rate[i] = 0;
        } else if (!range && !status) {
            b->rate[i] = (azos_s32)io->gyro[i];
        } else {
            /* one bad sample: the rate of the last frame stays */
        }
    }
}

/**
 * @brief Read and check the unit's inceptor position sensors.
 *
 * @llr LLR-BCU-SEN-002 The inceptor sensors are stale when their conversion counter has not
 *      changed for BCU_STALE_FRAMES frames (BCU_FLT_INCEPT_STALE). A position is out of range when
 *      beyond +-(BCU_INCEPT_FS + BCU_INCEPT_TOL), or for the collective below -BCU_INCEPT_TOL;
 *      BCU_FLT_INCEPT_RANGE (detail: the axis) shall be reported after BCU_SEN_BAD_FRAMES frames in
 *      a row with a position out of range. Both shall clear after BCU_SEN_OK_FRAMES frames without
 *      it. While not stale, each position in range shall be taken (LLR-BCU-SEN-006), limited to
 *      its travel (collective 0 .. BCU_INCEPT_FS, the others +-BCU_INCEPT_FS); a position out of
 *      range, and every position while stale, shall keep its last valid value.
 * @llr LLR-BCU-SEN-006 A position in range that differs from the position used by more than
 *      BCU_INCEPT_JUMP shall be taken only when the sample before it was also held and the two
 *      differ by BCU_INCEPT_JUMP or less; otherwise the position used shall stay for this frame and
 *      the sample be counted as held. More than BCU_SPIKE_MAX samples held in a window of
 *      BCU_SPIKE_WINDOW frames shall report BCU_FLT_INCEPT_SPIKE (detail: the count) until the end
 *      of the following window.
 * @trace HLR-BCU-003, HLR-BCU-014
 */
static void inceptors(bcu_t *b)
{
    const bcu_io_t *io = b->io;
    azos_bool range = AZOS_FALSE;
    azos_bool spike = AZOS_FALSE;
    azos_bool stale;
    azos_u32 bad_axis = 0u;
    azos_u32 i;

    stale_count(&b->incept_seq, &b->incept_stale, io->incept_seq);
    stale = ((azos_u32)b->incept_stale >= BCU_STALE_FRAMES);
    for (i = 0u; i < (azos_u32)BCU_AXES; i++) {
        azos_s32 v = (azos_s32)io->incept[i];
        azos_s32 lo = (i == (azos_u32)BCU_AX_COLL) ? 0 : -BCU_INCEPT_FS;
        if ((v > (BCU_INCEPT_FS + BCU_INCEPT_TOL)) || (v < (lo - BCU_INCEPT_TOL))) {
            range = AZOS_TRUE;
            bad_axis = i;
            b->pending[i] = AZOS_FALSE;
        } else if (stale) {
            /* stale: the last valid position stays */
        } else if ((mag(v - b->stick[i]) <= BCU_INCEPT_JUMP) ||
                   (b->pending[i] && (mag(v - b->pend[i]) <= BCU_INCEPT_JUMP))) {
            b->stick[i] = limit(v, lo, BCU_INCEPT_FS);
            b->pending[i] = AZOS_FALSE;
        } else {
            b->pend[i] = v;
            b->pending[i] = AZOS_TRUE;
            spike = AZOS_TRUE;
        }
    }
    if (spike && (b->spike_n < AZOS_U16_MAX)) {
        b->spike_n++;
    }
    b->spike_win++;
    if ((azos_u32)b->spike_win >= BCU_SPIKE_WINDOW) {
        b->spike_hold = ((azos_u32)b->spike_n > BCU_SPIKE_MAX);
        b->spike_last = b->spike_n;
        b->spike_win = 0u;
        b->spike_n = 0u;
    }
    BCU_REPORT(b, BCU_FLT_INCEPT_STALE, stale, 1u, b->incept_stale);
    BCU_REPORT(b, BCU_FLT_INCEPT_RANGE, range, BCU_SEN_BAD_FRAMES, bad_axis);
    BCU_FAULT(b, BCU_FLT_INCEPT_SPIKE, b->spike_hold || ((azos_u32)b->spike_n > BCU_SPIKE_MAX),
              (b->spike_n > b->spike_last) ? b->spike_n : b->spike_last);
}

/**
 * @brief Middle of the ram positions the heard channels of an actuator report.
 *
 * @llr LLR-BCU-LNK-010 mid_pos shall return the middle value of three positions, the mean of
 *      two, the position of one, and 0 for none.
 * @trace HLR-BCU-006
 */
static azos_s32 mid_pos(const azos_s32 v[BCU_MCE_CH], azos_u32 n)
{
    azos_s32 r = 0;
    if (n == BCU_MCE_CH) {
        azos_s32 lo = v[0];
        azos_s32 hi = v[0];
        azos_s32 sum = 0;
        azos_u32 k;
        for (k = 0u; k < BCU_MCE_CH; k++) {
            lo = (v[k] < lo) ? v[k] : lo;
            hi = (v[k] > hi) ? v[k] : hi;
            sum += v[k];
        }
        r = sum - lo - hi;
    } else if (n == BCU_PAIR) {
        r = (v[0] + v[1]) / BCU_PAIR;
    } else if (n == 1u) {
        r = v[0];
    } else {
        /* none heard */
    }
    return r;
}

/**
 * @brief Read the status frames of the MCE channels.
 *
 * @llr LLR-BCU-LNK-011 For each channel, a status frame received since the last frame shall be
 *      decoded (LLR-BCU-LNK-007) and, when it passes and names that actuator and channel, its
 *      flags and position kept and its age cleared; otherwise the age shall grow by one frame
 *      (saturating). A frame that does not pass shall not be used; frames refused in
 *      BCU_LINK_BAD_FRAMES frames in a row shall report BCU_FLT_LINK_CRC (detail: actuator x
 *      BCU_STS_ID_ACT + channel of the last), cleared after BCU_SEN_OK_FRAMES frames without one.
 * @llr LLR-BCU-LNK-012 A channel is heard while its age is below BCU_LINK_TIMEOUT_FRAMES. For
 *      each actuator: it is known when a channel is heard, driven by a lane when a heard channel
 *      has the flag BCU_STS_F_LANE, in backup when a heard channel has BCU_STS_F_BACKUP, and its
 *      position is mid_pos of the heard channels. The numbers of actuators known, driven by a
 *      lane and in backup, of channels heard and of channels heard with BCU_STS_F_SWITCH shall
 *      be counted, and the actuators in backup kept as a bit mask. BCU_FLT_LINK_NONE (detail: the
 *      actuator) shall be set while an actuator is not known and clear after BCU_SEN_OK_FRAMES
 *      frames with every actuator known.
 * @llr LLR-BCU-LNK-013 BCU_FLT_NO_CHANNEL (detail: the actuator) shall be reported when the
 *      unit has been engaged with an actuator not in backup for BCU_LINK_TIMEOUT_FRAMES frames in
 *      a row, and clear after BCU_SEN_OK_FRAMES frames without it.
 * @trace HLR-BCU-006, HLR-BCU-007, HLR-BCU-014
 */
static void link_in(bcu_t *b)
{
    const bcu_io_t *io = b->io;
    azos_bool crc_bad = AZOS_FALSE;
    azos_bool none = AZOS_FALSE;
    azos_bool no_chan = AZOS_FALSE;
    azos_u32 crc_id = 0u;
    azos_u32 none_act = 0u;
    azos_u32 no_chan_act = 0u;
    azos_u32 a;
    azos_u32 k;

    b->n_known = 0u;
    b->n_lane = 0u;
    b->n_backup = 0u;
    b->n_heard = 0u;
    b->n_switch = 0u;
    b->bk_mask = 0u;
    for (a = 0u; a < (azos_u32)BCU_ACTS; a++) {
        azos_s32 pos[BCU_MCE_CH];
        azos_u32 heard = 0u;
        azos_bool lane = AZOS_FALSE;
        azos_bool backup = AZOS_FALSE;
        for (k = 0u; k < BCU_MCE_CH; k++) {
            bcu_chan_t *c = &b->ch[a][k];
            azos_bool fresh = AZOS_FALSE;
            if (io->rx_count[a][k] != c->seen) {
                bcu_sts_frame_t s;
                c->seen = io->rx_count[a][k];
                if (bcu_link_sts_decode(io->rx[a][k], &s) && ((azos_u32)s.act == a) && ((azos_u32)s.ch == k)) {
                    c->flags = s.flags;
                    c->pos = s.pos;
                    fresh = AZOS_TRUE;
                } else {
                    crc_bad = AZOS_TRUE;
                    crc_id = (a * BCU_STS_ID_ACT) + k;
                }
            }
            if (fresh) {
                c->age = 0u;
            } else if (c->age < AZOS_U8_MAX) {
                c->age++;
            } else {
                /* saturated */
            }
            if ((azos_u32)c->age < BCU_LINK_TIMEOUT_FRAMES) {
                pos[heard] = (azos_s32)c->pos;
                heard++;
                lane = lane || (((azos_u32)c->flags & BCU_STS_F_LANE) != 0u);
                backup = backup || (((azos_u32)c->flags & BCU_STS_F_BACKUP) != 0u);
                b->n_heard++;
                if (((azos_u32)c->flags & BCU_STS_F_SWITCH) != 0u) {
                    b->n_switch++;
                }
            }
        }
        b->act_known[a] = (heard > 0u);
        b->act_pos[a] = mid_pos(pos, heard);
        if (heard > 0u) {
            b->n_known++;
        } else {
            none = AZOS_TRUE;
            none_act = a;
        }
        if (lane) {
            b->n_lane++;
        }
        if (backup) {
            b->n_backup++;
            b->bk_mask = (azos_u8)((azos_u32)b->bk_mask | ((azos_u32)1u << a));
        } else {
            no_chan = AZOS_TRUE;
            no_chan_act = a;
        }
    }
    BCU_REPORT(b, BCU_FLT_LINK_CRC, crc_bad, BCU_LINK_BAD_FRAMES, crc_id);
    BCU_REPORT(b, BCU_FLT_LINK_NONE, none, 1u, none_act);
    BCU_REPORT(b, BCU_FLT_NO_CHANNEL, (b->state == (azos_u8)BCU_ST_ENGAGED) && no_chan, BCU_LINK_TIMEOUT_FRAMES,
               no_chan_act);
}

/**
 * @brief Count the frames a condition has lasted.
 *
 * @llr LLR-BCU-ENG-001 count shall add one to the counter while the condition is true
 *      (saturating) and clear it when it is false.
 * @trace HLR-BCU-007
 */
static void count(azos_u16 *n, azos_bool cond)
{
    if (!cond) {
        *n = 0u;
    } else if (*n < AZOS_U16_MAX) {
        (*n)++;
    } else {
        /* saturated */
    }
}

/**
 * @brief The unit's weight-on-wheels discrete, debounced.
 *
 * @llr LLR-BCU-DIN-001 The weight on wheels used shall take the state of the discrete only after
 *      the discrete has read that state for BCU_WOW_FRAMES frames in a row; it shall start on the
 *      ground (bcu_init).
 * @trace HLR-BCU-013
 */
static azos_bool wow_debounce(bcu_t *b, azos_bool raw)
{
    if (raw == b->wow) {
        b->wow_count = 0u;
    } else {
        if (b->wow_count < AZOS_U16_MAX) {
            b->wow_count++;
        }
        if ((azos_u32)b->wow_count >= BCU_WOW_FRAMES) {
            b->wow = raw;
            b->wow_count = 0u;
        }
    }
    return b->wow;
}

/**
 * @brief Lowest actuator of a bit mask.
 *
 * @llr LLR-BCU-ENG-008 first_act shall return the lowest actuator whose bit is set, and 0 for none.
 * @trace HLR-BCU-015
 */
static azos_u32 first_act(azos_u32 mask)
{
    azos_u32 a;
    azos_u32 r = 0u;
    for (a = (azos_u32)BCU_ACTS; a > 0u; a--) {
        if ((mask & ((azos_u32)1u << (a - 1u))) != 0u) {
            r = a - 1u;
        }
    }
    return r;
}

/**
 * @brief Decide the engagement.
 *
 * @llr LLR-BCU-ENG-002 Automatic engagement shall be armed, and stay armed, once every actuator
 *      has been driven by a lane for BCU_ARM_FRAMES consecutive frames.
 * @llr LLR-BCU-ENG-003 In standby the unit shall engage when the guarded switch discrete has
 *      been closed for BCU_SWITCH_FRAMES frames (BCU_FLT_ENGAGE_PILOT); or when it is armed, its
 *      debounced weight on wheels (LLR-BCU-DIN-001) says airborne, every actuator is known and none
 *      has been driven by a lane for BCU_ENGAGE_FRAMES frames (BCU_FLT_ENGAGE_AUTO, detail: those
 *      frames).
 * @llr LLR-BCU-ENG-004 Engaged, the unit shall stay engaged whatever the lanes do. It shall go
 *      back to standby only when its debounced weight on wheels says on the ground, the guarded
 *      switch is open and the reset discrete has been closed for BCU_RESET_FRAMES frames after it
 *      was seen open while engaged; it shall then disarm, report BCU_FLT_RESET for one frame and
 *      send the reset flag in its command frames for BCU_RESET_SEND_FRAMES frames.
 * @llr LLR-BCU-ENG-005 BCU_FLT_SWITCH shall be reported when for BCU_SWITCH_DIS_FRAMES frames in a
 *      row the unit's switch discrete is closed and no heard MCE channel reports the switch closed
 *      (detail 1), or the discrete is open and a heard channel reports it closed (detail 2), with a
 *      channel heard; it shall clear after BCU_SEN_OK_FRAMES frames without it.
 * @llr LLR-BCU-ENG-006 BCU_FLT_RESET_STUCK shall be set while the reset discrete has been closed
 *      for BCU_RESET_STUCK_FRAMES frames without a break.
 * @llr LLR-BCU-ENG-007 In standby, while no engagement or reset has happened since bcu_init and
 *      for at most BCU_RESUME_FRAMES frames after it, the unit shall engage again when every
 *      actuator is known and in backup mode and none has been driven by a lane for
 *      BCU_ENGAGE_FRAMES frames (BCU_FLT_ENGAGE_RESUME, detail: the frame), and shall set its trims
 *      to the measured positions in that frame (LLR-BCU-LAW-005).
 * @llr LLR-BCU-ENG-009 In standby, once the reset flag is no longer sent, BCU_FLT_HANDBACK
 *      (detail: the lowest such actuator) shall be reported when a heard channel has reported
 *      backup mode for BCU_HANDBACK_FRAMES frames in a row, and clear after BCU_SEN_OK_FRAMES
 *      frames without it.
 * @trace HLR-BCU-007, HLR-BCU-008, HLR-BCU-009, HLR-BCU-013, HLR-BCU-015, HLR-BCU-016
 */
static void engage(bcu_t *b)
{
    azos_u32 din = (azos_u32)b->io->din;
    azos_bool sw = (din & BCU_DIN_SWITCH) != 0u;
    azos_bool wow = wow_debounce(b, (din & BCU_DIN_WOW) != 0u);
    azos_bool rst = (din & BCU_DIN_RESET) != 0u;
    azos_bool did_reset = AZOS_FALSE;
    azos_bool sw_mce = (b->n_switch > 0u);
    azos_bool none_driven = ((azos_u32)b->n_known == (azos_u32)BCU_ACTS) && (b->n_lane == 0u);

    BCU_REPORT(b, BCU_FLT_SWITCH, (b->n_heard > 0u) && (sw != sw_mce), BCU_SWITCH_DIS_FRAMES, sw ? 1u : BCU_PAIR);
    count(&b->arm_count, (azos_u32)b->n_lane == (azos_u32)BCU_ACTS);
    count(&b->lost_count, none_driven);
    count(&b->resume_count, none_driven && ((azos_u32)b->n_backup == (azos_u32)BCU_ACTS));
    count(&b->switch_count, sw);
    count(&b->reset_held, rst);
    BCU_FAULT(b, BCU_FLT_RESET_STUCK, (azos_u32)b->reset_held >= BCU_RESET_STUCK_FRAMES, 0u);
    if ((azos_u32)b->arm_count >= BCU_ARM_FRAMES) {
        b->armed = AZOS_TRUE;
    }
    if (b->frame > BCU_RESUME_FRAMES) {
        b->resume_ok = AZOS_FALSE;
    }
    if (b->reset_send > 0u) {
        b->reset_send--;
    }
    if (b->state == (azos_u8)BCU_ST_STANDBY) {
        b->engaged_frames = 0u;
        b->reset_open_seen = AZOS_FALSE;
        if ((azos_u32)b->switch_count >= BCU_SWITCH_FRAMES) {
            b->state = (azos_u8)BCU_ST_ENGAGED;
            b->by_pilot = AZOS_TRUE;
        } else if (b->armed && !wow && ((azos_u32)b->lost_count >= BCU_ENGAGE_FRAMES)) {
            b->state = (azos_u8)BCU_ST_ENGAGED;
            b->by_pilot = AZOS_FALSE;
        } else if (b->resume_ok && ((azos_u32)b->resume_count >= BCU_ENGAGE_FRAMES)) {
            b->state = (azos_u8)BCU_ST_ENGAGED;
            b->by_pilot = AZOS_FALSE;
            b->resumed = AZOS_TRUE;
            b->snap_trim = AZOS_TRUE;
        } else {
            /* standing by */
        }
        b->reset_count = 0u;
    } else {
        if (b->engaged_frames < AZOS_U16_MAX) {
            b->engaged_frames++;
        }
        if (!rst) {
            b->reset_open_seen = AZOS_TRUE;
        }
        count(&b->reset_count, wow && !sw && rst && b->reset_open_seen);
        if ((azos_u32)b->reset_count >= BCU_RESET_FRAMES) {
            b->state = (azos_u8)BCU_ST_STANDBY;
            b->armed = AZOS_FALSE;
            b->resumed = AZOS_FALSE;
            b->arm_count = 0u;
            b->lost_count = 0u;
            b->reset_count = 0u;
            b->reset_send = (azos_u16)BCU_RESET_SEND_FRAMES;
            did_reset = AZOS_TRUE;
        }
    }
    if ((b->state == (azos_u8)BCU_ST_ENGAGED) || did_reset) {
        b->resume_ok = AZOS_FALSE;
    }
    BCU_REPORT(b, BCU_FLT_HANDBACK,
               (b->state == (azos_u8)BCU_ST_STANDBY) && (b->reset_send == 0u) && (b->bk_mask != 0u),
               BCU_HANDBACK_FRAMES, first_act(b->bk_mask));
    BCU_FAULT(b, BCU_FLT_ENGAGE_PILOT, (b->state == (azos_u8)BCU_ST_ENGAGED) && b->by_pilot, 0u);
    BCU_FAULT(b, BCU_FLT_ENGAGE_AUTO, (b->state == (azos_u8)BCU_ST_ENGAGED) && !b->by_pilot && !b->resumed,
              b->lost_count);
    BCU_FAULT(b, BCU_FLT_ENGAGE_RESUME, (b->state == (azos_u8)BCU_ST_ENGAGED) && b->resumed, b->frame);
    BCU_FAULT(b, BCU_FLT_RESET, did_reset, 0u);
}

/**
 * @brief The law around its trim, and the trim itself.
 *
 * @llr LLR-BCU-LAW-005 In standby, with every actuator known, each trim shall follow the
 *      difference between the axis that gives the measured ram positions (bcu_unmix) and the
 *      axis of the law (bcu_law): it shall move by 1 / BCU_TRIM_DIV of its error per frame. In the
 *      frame of an engagement taken back after a restart (LLR-BCU-ENG-007) each trim shall be set
 *      to that whole difference. With an actuator not known, and otherwise while engaged, the
 *      trims shall stay as they are.
 * @llr LLR-BCU-LAW-006 The axis commands shall be the axes of the law plus their trims, and the
 *      servo commands their mix (bcu_mix).
 * @trace HLR-BCU-004, HLR-BCU-005, HLR-BCU-010
 */
static void law(bcu_t *b)
{
    azos_s32 ax[BCU_AXES];
    azos_u32 i;
    bcu_law(b->stick, b->rate, ax);
    if (((b->state == (azos_u8)BCU_ST_STANDBY) || b->snap_trim) && ((azos_u32)b->n_known == (azos_u32)BCU_ACTS)) {
        azos_s32 meas[BCU_AXES];
        bcu_unmix(b->act_pos, meas);
        for (i = 0u; i < (azos_u32)BCU_AXES; i++) {
            azos_s32 target = (meas[i] - ax[i]) * BCU_TRIM_ONE;
            if (b->snap_trim) {
                b->trim[i] = target;
            } else {
                b->trim[i] += (target - b->trim[i]) / BCU_TRIM_DIV;
            }
        }
    }
    b->snap_trim = AZOS_FALSE;
    for (i = 0u; i < (azos_u32)BCU_AXES; i++) {
        b->axis[i] = ax[i] + (b->trim[i] / BCU_TRIM_ONE);
    }
    bcu_mix(b->axis, b->servo);
}

/**
 * @brief Send the command frame and drive the discrete outputs.
 *
 * @llr LLR-BCU-OUT-001 Every frame the unit shall write one command frame (LLR-BCU-LNK-004) with
 *      the next sequence number, the four servo commands, the flag BCU_CMD_F_ENGAGE while
 *      engaged and the flag BCU_CMD_F_RESET while the reset is being sent, and count it.
 * @llr LLR-BCU-OUT-002 The discrete output BCU_DOUT_ENGAGED shall be set while engaged; the
 *      discrete output BCU_DOUT_FAULT and the flag BCU_CMD_F_FAULT of the command frame while any
 *      fault other than the engagement and reset records and BCU_FLT_RESET_STUCK is active.
 * @trace HLR-BCU-006, HLR-BCU-012
 */
static void outputs(bcu_t *b)
{
    bcu_io_t *io = b->io;
    bcu_cmd_frame_t c;
    azos_u32 flags = 0u;
    azos_u32 quiet = ((azos_u32)1u << BCU_FLT_ENGAGE_AUTO) | ((azos_u32)1u << BCU_FLT_ENGAGE_PILOT) |
                     ((azos_u32)1u << BCU_FLT_ENGAGE_RESUME) | ((azos_u32)1u << BCU_FLT_RESET) |
                     ((azos_u32)1u << BCU_FLT_RESET_STUCK);
    azos_u32 dout = 0u;
    azos_u32 a;
    if (b->state == (azos_u8)BCU_ST_ENGAGED) {
        flags |= BCU_CMD_F_ENGAGE;
        dout |= BCU_DOUT_ENGAGED;
    }
    if (b->reset_send > 0u) {
        flags |= BCU_CMD_F_RESET;
    }
    if ((b->active & ~quiet) != 0u) {
        dout |= BCU_DOUT_FAULT;
        flags |= BCU_CMD_F_FAULT;
    }
    b->seq++;
    c.seq = b->seq;
    c.flags = (azos_u8)flags;
    for (a = 0u; a < (azos_u32)BCU_ACTS; a++) {
        c.pos[a] = b->servo[a];
    }
    bcu_link_cmd_encode(&c, io->tx);
    io->tx_count++;
    io->dout = (azos_u8)dout;
}

/**
 * @brief Start the unit.
 *
 * @llr LLR-BCU-INI-001 bcu_init shall clear the unit's data, keep the device registers, start in
 *      standby, not armed, with trims of zero (the axes are those of the inceptors alone until
 *      the trims have followed), and take the present sample counters of the sensors. A NULL
 *      register argument shall leave the unit without registers, so that bcu_step reports it.
 * @llr LLR-BCU-INI-002 bcu_init shall start the unit on the ground (weight on wheels), with the
 *      gyro set failed until it is confirmed (LLR-BCU-SEN-004), every MCE channel not heard and its
 *      present frame counter taken as seen, each present inceptor position in range taken as the
 *      position used (the first samples are not held as jumps), and the engagement allowed to be
 *      taken back (LLR-BCU-ENG-007).
 * @trace HLR-BCU-001, HLR-BCU-010, HLR-BCU-013, HLR-BCU-014, HLR-BCU-016
 */
void bcu_init(bcu_t *b, bcu_io_t *io)
{
    if (b != NULL) {
        azos_u32 i;
        azos_u8 *p = (azos_u8 *)b;
        for (i = 0u; i < (azos_u32)sizeof(*b); i++) {
            p[i] = 0u;
        }
        b->io = io;
        b->state = (azos_u8)BCU_ST_STANDBY;
        b->wow = AZOS_TRUE;
        b->gyro_fail.on = AZOS_TRUE;
        b->resume_ok = AZOS_TRUE;
        for (i = 0u; i < ((azos_u32)BCU_ACTS * BCU_MCE_CH); i++) {
            b->ch[i / BCU_MCE_CH][i % BCU_MCE_CH].age = (azos_u8)BCU_LINK_TIMEOUT_FRAMES;
        }
        if (io != NULL) {
            b->gyro_seq = io->gyro_seq;
            b->incept_seq = io->incept_seq;
            for (i = 0u; i < ((azos_u32)BCU_ACTS * BCU_MCE_CH); i++) {
                b->ch[i / BCU_MCE_CH][i % BCU_MCE_CH].seen = io->rx_count[i / BCU_MCE_CH][i % BCU_MCE_CH];
            }
            for (i = 0u; i < (azos_u32)BCU_AXES; i++) {
                azos_s32 v = (azos_s32)io->incept[i];
                azos_s32 lo = (i == (azos_u32)BCU_AX_COLL) ? 0 : -BCU_INCEPT_FS;
                if ((v <= (BCU_INCEPT_FS + BCU_INCEPT_TOL)) && (v >= (lo - BCU_INCEPT_TOL))) {
                    b->stick[i] = limit(v, lo, BCU_INCEPT_FS);
                }
            }
        }
    }
}

/**
 * @brief One frame of the unit.
 *
 * @llr LLR-BCU-STP-001 bcu_step shall count the frame, toggle the watchdog output, then read the
 *      sensors, read the backup link, decide the engagement, compute the law and write the
 *      outputs, in this order. Without device registers it shall report BCU_FLT_PARAM and do
 *      nothing else; a NULL unit shall do nothing.
 * @trace HLR-BCU-001, HLR-BCU-002
 */
void bcu_step(bcu_t *b)
{
    if (b != NULL) {
        b->frame++;
        if (b->io == NULL) {
            BCU_FAULT(b, BCU_FLT_PARAM, AZOS_TRUE, 0u);
        } else {
            b->io->wdg = (azos_u8)(b->io->wdg ^ 1u);
            gyros(b);
            inceptors(b);
            link_in(b);
            engage(b);
            law(b);
            outputs(b);
        }
    }
}

/**
 * @brief Whether the unit is engaged.
 *
 * @llr LLR-BCU-STP-002 bcu_engaged shall be true while the state is ENGAGED.
 * @trace HLR-BCU-007
 */
azos_bool bcu_engaged(const bcu_t *b)
{
    return (b != NULL) && (b->state == (azos_u8)BCU_ST_ENGAGED);
}
