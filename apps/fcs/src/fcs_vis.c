/**
 * @file fcs_vis.c
 * @brief Sensed obstacles in the lanes: checks of the vision computer's reports on this lane's
 *        link, their exchange on CCDL channel 2 and the vote, the identities followed until they
 *        have been seen long enough, the kept obstacles, OBSTACLE AHEAD and VISION FAIL.
 *
 * Every lane votes on the same messages: its own message as it sent it in the last step and the
 * other lanes' messages of that step, received in this one. So every lane uses the same report
 * in the same step and keeps the same obstacles, and the flight management plans the same path
 * (the lanes compare its CRC). The vision computer is a single unit (DAL C): the lanes distrust
 * its reports by their checks, by persistence and plausibility, and by never letting a failure
 * of it remove an obstacle or make the aircraft less careful.
 *
 * Requirements: HLR-FCS-300 to HLR-FCS-311 in docs/do178c/SRS-HLR.md; design and safety
 * argument: docs/design/sensed-obstacles.md.
 */
#include <math.h>
#include <stddef.h>
#include <string.h>

#include "azos/azos.h"
#include "fcs_ccdl.h"
#include "fcs_fms_params.h"
#include "fcs_geo.h"
#include "fcs_ser.h"
#include "fcs_util_params.h"
#include "fcs_vis.h"

/** Status bits that together make the cameras available (the telemetry's FVS_TLM_CAMS). */
#define FVS_ST_CAMS ((azos_u8)((azos_u32)HAL_VIS_ST_CAM_L | (azos_u32)HAL_VIS_ST_CAM_R | (azos_u32)HAL_VIS_ST_ALIGN))
#include "vis_icd.h"

AZOS_STATIC_ASSERT(FVS_MSG_BYTES <= HAL_CCDL_MAX, vision_message_fits);
AZOS_STATIC_ASSERT(FVS_TRK_MAX < AZOS_U8_MAX, vision_tracks_fit);
AZOS_STATIC_ASSERT(FVS_BOX_MAX < AZOS_U8_MAX, vision_boxes_fit);
AZOS_STATIC_ASSERT(FVS_WAY_N < AZOS_U8_MAX, vision_way_fits);

/** Axes of a kept obstacle. */
enum { FVS_AX_ALONG = 0, FVS_AX_ACROSS = FVS_AX_ALONG + 1, FVS_AXES = FVS_AX_ACROSS + 1 };

/** Signs of the four corners of a box: along, across. */
static const azos_f32 k_corner[][FVS_AXES] = { { -1.0f, -1.0f }, { -1.0f, 1.0f }, { 1.0f, -1.0f }, { 1.0f, 1.0f } };

/**
 * @brief Set or clear one fault.
 *
 * @llr LLR-FCS-FVS-001 fault shall set the bit of the fault in the fault word with its detail when
 *      active, and clear the bit otherwise.
 * @trace HLR-FCS-300
 */
static void fault(fcs_vis_t *v, fcs_vis_flt_t f, azos_u8 detail, azos_bool active)
{
    azos_u32 bit = (azos_u32)1u << (azos_u32)f;
    if (active) {
        v->flt.active = v->flt.active | bit;
        v->flt.detail[f] = detail;
    } else {
        v->flt.active = v->flt.active & ~bit;
    }
}

/**
 * @brief Add one to a step counter, saturating.
 *
 * @llr LLR-FCS-FVS-002 inc shall add one to the counter below AZOS_U16_MAX and leave it there.
 * @trace HLR-FCS-300
 */
static void inc(azos_u16 *c)
{
    if (*c < AZOS_U16_MAX) {
        *c = (azos_u16)(*c + 1u);
    }
}

/**
 * @brief Count down a hold time.
 *
 * @llr LLR-FCS-FVS-003 dec shall take one from a counter above 0.
 * @trace HLR-FCS-300
 */
static void dec(azos_u16 *c)
{
    if (*c > 0u) {
        *c = (azos_u16)(*c - 1u);
    }
}

/**
 * @brief One step of an alert with debounce.
 *
 * @llr LLR-FCS-FVS-045 latch_step shall count the steps since the alert last changed. Off, it
 *      shall come on when its set condition holds and it has been off for at least min_off steps.
 *      On, it shall count the steps its release condition has held without a break (restarting
 *      at 0 at any step it does not) and go off when that count reaches rel steps and it has been
 *      on for at least min_on steps. Each change restarts both counts.
 * @trace HLR-FCS-311
 */
static void latch_step(fcs_vis_latch_t *l, azos_bool set, azos_bool clear, azos_u16 rel, azos_u16 min_on,
                       azos_u16 min_off)
{
    inc(&l->t_state);
    if (l->on == 0u) {
        if (set && (l->t_state >= min_off)) {
            l->on = 1u;
            l->t_state = 0u;
            l->t_clear = 0u;
        }
    } else {
        if (clear) {
            inc(&l->t_clear);
        } else {
            l->t_clear = 0u;
        }
        if ((l->t_clear >= rel) && (l->t_state >= min_on)) {
            l->on = 0u;
            l->t_state = 0u;
            l->t_clear = 0u;
        }
    }
}

/**
 * @brief Initial state.
 *
 * @llr LLR-FCS-FVS-004 fcs_vis_init shall clear the whole state: nothing heard, voted or kept,
 *      no fault; every alert off, as if off for ever (it may come on at once).
 * @trace HLR-FCS-300, HLR-FCS-311
 */
void fcs_vis_init(fcs_vis_t *v)
{
    (void)memset(v, 0, sizeof(*v));
    v->fail_l.t_state = AZOS_U16_MAX;
    v->lid_l.t_state = AZOS_U16_MAX;
    v->rep_l.t_state = AZOS_U16_MAX;
    v->link_l.t_state = AZOS_U16_MAX;
    v->vote_l.t_state = AZOS_U16_MAX;
    v->ahead_l.t_state = AZOS_U16_MAX;
}

/**
 * @brief Refuse a report of this lane's link.
 *
 * @llr LLR-FCS-FVS-005 refuse shall record why and hold the report-refused fault for FVS_HOLD_MS.
 * @trace HLR-FCS-300
 */
static void refuse(fcs_vis_t *v, azos_u8 why)
{
    v->ref = why;
    v->ref_hold = (azos_u16)FMS_STEPS(FVS_HOLD_MS);
}

/**
 * @brief Check the newest report of this lane's link.
 *
 * @llr LLR-FCS-FVS-006 fcs_vis_link shall add one step to the time since the unit first talked
 *      and to the time since the last new voted report, once it has talked. When the HAL has
 *      refused a frame end of the link since the last step (its count of refused frames
 *      changed), it shall mark the unit as talking and hold FVS_REF_FRAME for FVS_HOLD_MS (for
 *      the detail of FVS_FLT_NOREP; no refusal is recorded: single bad frames are the line's
 *      business). When the HAL has received a frame since the last step (its frame count
 *      changed), it shall mark the unit as talking (whatever the frame: a unit whose every report
 *      is refused is fitted too) and check the frame: a report the HAL did not give (longer than
 *      the buffer) is refused as FVS_REF_BIG; one failing vis_icd_decode (length, CRC, version, values) with
 *      the decoder's result; once a report has been accepted, one whose message counter is not
 *      ahead of the last accepted one (modulo 2^32) as FVS_REF_COUNTER; one with the VALID status
 *      bit whose age is above FVS_AGE_MAX_MS as FVS_REF_AGE (a report without it is never used
 *      for obstacles; it may have no picture at all). A report that passes shall become the
 *      lane's own report, its age 0 steps.
 * @llr LLR-FCS-FVS-049 A report that passes vis_icd_decode with a message counter not ahead of
 *      the last accepted one shall be counted in a run when its counter is 1 above that of the
 *      report counted before it, and start a run of 1 otherwise; a report refused by
 *      vis_icd_decode or not given by the HAL, and an accepted one, shall end the run. When the
 *      run has reached FVS_RESYNC_N and the lane's own report is at least FVS_LINK_MS old,
 *      fcs_vis_link shall take the report as the first of a new sequence: accept it (unless its
 *      age refuses it, LLR-FCS-FVS-006), make its counter the last accepted one, count the new
 *      sequence (saturating) and hold FVS_FLT_RESTART, with that count, for FVS_HOLD_MS. So a
 *      unit that started again is heard FVS_RESYNC_N reports after it talks (FVS_LINK_MS after
 *      the last accepted report at the earliest), while one old report played again, or one
 *      report repeated, is refused for ever.
 * @llr LLR-FCS-FVS-007 Without a new accepted report the own report's age shall grow by one step;
 *      FVS_FLT_LINK shall follow a latch (latch_step) set while a report has been accepted since
 *      start and the age is at least FVS_LINK_MS, released after FVS_HOLD_MS without it;
 *      FVS_FLT_REPORT, with the reason, while a refusal is held.
 * @trace HLR-FCS-300, HLR-FCS-311, HLR-FCS-364
 */
void fcs_vis_link(fcs_vis_t *v, azos_bool got, const azos_u8 *buf, azos_u16 len, azos_u32 frames, azos_u32 refused)
{
    azos_bool ok = AZOS_FALSE;
    if (v->talked) {
        inc(&v->talk);
        inc(&v->quiet);
    }
    dec(&v->bad_hold);
    dec(&v->rs_hold);
    if (refused != v->rx_refused) {
        v->rx_refused = refused;
        v->talked = AZOS_TRUE;
        v->bad_hold = (azos_u16)FMS_STEPS(FVS_HOLD_MS);
    }
    if (frames != v->rx_frames) {
        hal_vis_report_t r;
        azos_u8 bad = 0u;
        v->rx_frames = frames;
        v->talked = AZOS_TRUE;
        (void)memset(&r, 0, sizeof(r));
        if (!got || (buf == NULL)) {
            refuse(v, (azos_u8)FVS_REF_BIG);
            v->rs_n = 0u;
        } else {
            vis_icd_result_t res = vis_icd_decode(buf, len, &r, &bad);
            azos_bool behind = v->heard && ((azos_s32)(r.count - v->last_count) <= 0);
            azos_bool again = AZOS_FALSE;
            if (res != VIS_ICD_OK) {
                v->rs_n = 0u;
            } else if (behind) {
                /* a repeat, an old report, or a unit that started again and counts from 1 */
                azos_bool next = (v->rs_n > 0u) && (r.count == (v->rs_last + 1u));
                v->rs_n = next ? (azos_u8)((v->rs_n < AZOS_U8_MAX) ? (v->rs_n + 1u) : v->rs_n) : 1u;
                v->rs_last = r.count;
                again = ((azos_u32)v->rs_n >= FVS_RESYNC_N) && (v->own_age >= (azos_u16)FMS_STEPS(FVS_LINK_MS));
            } else {
                v->rs_n = 0u;
            }
            if (res != VIS_ICD_OK) {
                refuse(v, (azos_u8)res);
            } else if (behind && !again) {
                refuse(v, (azos_u8)FVS_REF_COUNTER);
            } else if (((r.status & (azos_u8)HAL_VIS_ST_VALID) != 0u) && ((azos_u32)r.age_ms > FVS_AGE_MAX_MS)) {
                refuse(v, (azos_u8)FVS_REF_AGE);
            } else {
                ok = AZOS_TRUE;
                v->own = r;
                v->last_count = r.count;
                v->heard = AZOS_TRUE;
                v->own_age = 0u;
                if (again) {
                    v->rs_n = 0u;
                    v->rs_seen = (azos_u8)((v->rs_seen < AZOS_U8_MAX) ? (v->rs_seen + 1u) : v->rs_seen);
                    v->rs_hold = (azos_u16)FMS_STEPS(FVS_HOLD_MS);
                }
            }
        }
    }
    if (!ok) {
        inc(&v->own_age);
    }
    dec(&v->ref_hold);
    {
        azos_bool silent = v->heard && (v->own_age >= (azos_u16)FMS_STEPS(FVS_LINK_MS));
        latch_step(&v->link_l, silent, !silent, (azos_u16)FMS_STEPS(FVS_HOLD_MS), 0u, 0u);
    }
    fault(v, FVS_FLT_LINK, 0u, v->link_l.on != 0u);
    fault(v, FVS_FLT_REPORT, v->ref, v->ref_hold > 0u);
    fault(v, FVS_FLT_RESTART, v->rs_seen, v->rs_hold > 0u);
}

/**
 * @brief Serialise one obstacle of the vision message.
 *
 * @llr LLR-FCS-FVS-008 obst_wr shall write identity, confidence, flags and age (one byte each),
 *      the latitude and longitude codes (signed 32-bit), half length, half width, heading and top
 *      (IEEE-754 single), little-endian: FVS_MSG_OBST_BYTES.
 * @trace HLR-FCS-301
 */
static void obst_wr(fcs_wr_t *w, const hal_vis_obst_t *o)
{
    fcs_wr_u8(w, o->id);
    fcs_wr_u8(w, o->conf);
    fcs_wr_u8(w, o->flags);
    fcs_wr_u8(w, o->age);
    fcs_wr_s32(w, o->pos.lat);
    fcs_wr_s32(w, o->pos.lon);
    fcs_wr_f32(w, o->half_len);
    fcs_wr_f32(w, o->half_wid);
    fcs_wr_f32(w, o->hdg_deg);
    fcs_wr_f32(w, o->top);
}

/**
 * @brief Deserialise one obstacle of the vision message.
 *
 * @llr LLR-FCS-FVS-009 obst_rd shall read the fields in the order of LLR-FCS-FVS-008.
 * @trace HLR-FCS-301
 */
static void obst_rd(fcs_rd_t *r, hal_vis_obst_t *o)
{
    o->id = fcs_rd_u8(r);
    o->conf = fcs_rd_u8(r);
    o->flags = fcs_rd_u8(r);
    o->age = fcs_rd_u8(r);
    o->pos.lat = fcs_rd_s32(r);
    o->pos.lon = fcs_rd_s32(r);
    o->half_len = fcs_rd_f32(r);
    o->half_wid = fcs_rd_f32(r);
    o->hdg_deg = fcs_rd_f32(r);
    o->top = fcs_rd_f32(r);
}

/**
 * @brief Serialise a lane vision message.
 *
 * @llr LLR-FCS-FVS-010 fcs_vis_msg_encode shall write the CCDL header (FCS_CCDL_VERSION, type
 *      FVS_MSG_TYPE, lane, lane state, sequence number), then offered (one byte), the report's
 *      message counter, frame counter and exposure (4 bytes each), status and obstacle count (one
 *      byte each), the HAL_VIS_OBST_MAX obstacles (obst_wr), the kept set CRC and the CRC-32 of
 *      all the bytes before it, and return the length, FVS_MSG_BYTES.
 * @trace HLR-FCS-301
 */
azos_u16 fcs_vis_msg_encode(const fcs_vis_msg_t *m, azos_u8 out[FVS_MSG_BYTES])
{
    fcs_wr_t w;
    azos_u32 i;
    fcs_wr_init(&w, out, (azos_u16)FVS_MSG_BYTES);
    fcs_wr_u8(&w, (azos_u8)FCS_CCDL_VERSION);
    fcs_wr_u8(&w, (azos_u8)FVS_MSG_TYPE);
    fcs_wr_u8(&w, m->lane);
    fcs_wr_u8(&w, m->state);
    fcs_wr_u32(&w, m->seq);
    fcs_wr_u8(&w, m->offered);
    fcs_wr_u32(&w, m->count);
    fcs_wr_u32(&w, m->pic);
    fcs_wr_u32(&w, m->t_ms);
    fcs_wr_u8(&w, m->status);
    fcs_wr_u8(&w, m->n);
    for (i = 0u; i < HAL_VIS_OBST_MAX; i++) {
        obst_wr(&w, &m->obst[i]);
    }
    fcs_wr_u32(&w, m->set_crc);
    fcs_wr_crc(&w);
    return w.n;
}

/**
 * @brief Check and deserialise a lane vision message.
 *
 * @llr LLR-FCS-FVS-011 fcs_vis_msg_decode shall return, in this order: FCS_CCDL_E_LENGTH when the
 *      length is not FVS_MSG_BYTES; FCS_CCDL_E_CRC when the CRC-32 trailer does not match;
 *      FCS_CCDL_E_VERSION when byte 0 is not FCS_CCDL_VERSION; FCS_CCDL_E_TYPE when byte 1 is not
 *      FVS_MSG_TYPE; FCS_CCDL_E_LANE when byte 2 is not the sending lane; otherwise it shall read
 *      every field in the order of LLR-FCS-FVS-010 and return FCS_CCDL_OK, a message whose
 *      obstacle count is above HAL_VIS_OBST_MAX counting as offering no report. The message is
 *      left unchanged when a check fails.
 * @trace HLR-FCS-301
 */
azos_u8 fcs_vis_msg_decode(const azos_u8 *b, azos_u16 len, azos_u8 from, fcs_vis_msg_t *m)
{
    fcs_ccdl_result_t res = FCS_CCDL_OK;
    if ((b == NULL) || (len != (azos_u16)FVS_MSG_BYTES)) {
        res = FCS_CCDL_E_LENGTH;
    } else if (!fcs_crc_ok(b, len)) {
        res = FCS_CCDL_E_CRC;
    } else if (b[FCS_CCDL_OFF_VERSION] != (azos_u8)FCS_CCDL_VERSION) {
        res = FCS_CCDL_E_VERSION;
    } else if (b[FCS_CCDL_OFF_TYPE] != (azos_u8)FVS_MSG_TYPE) {
        res = FCS_CCDL_E_TYPE;
    } else if (b[FCS_CCDL_OFF_LANE] != from) {
        res = FCS_CCDL_E_LANE;
    } else {
        fcs_rd_t r;
        azos_u32 i;
        fcs_rd_init(&r, b, len);
        (void)fcs_rd_u8(&r); /* version, checked */
        (void)fcs_rd_u8(&r); /* type, checked */
        m->lane = fcs_rd_u8(&r);
        m->state = fcs_rd_u8(&r);
        m->seq = fcs_rd_u32(&r);
        m->offered = fcs_rd_u8(&r);
        m->count = fcs_rd_u32(&r);
        m->pic = fcs_rd_u32(&r);
        m->t_ms = fcs_rd_u32(&r);
        m->status = fcs_rd_u8(&r);
        m->n = fcs_rd_u8(&r);
        for (i = 0u; i < HAL_VIS_OBST_MAX; i++) {
            obst_rd(&r, &m->obst[i]);
        }
        m->set_crc = fcs_rd_u32(&r);
        if (m->n > (azos_u8)HAL_VIS_OBST_MAX) {
            m->offered = 0u;
            m->n = 0u;
        }
    }
    return (azos_u8)res;
}

/**
 * @brief Take another lane's message received in this step.
 *
 * @llr LLR-FCS-FVS-012 fcs_vis_peer shall keep a decoded message of another lane as that lane's
 *      latest and mark it fresh for this step when its sequence number differs from the last one
 *      kept from that lane, and return whether it did.
 * @trace HLR-FCS-301
 */
azos_bool fcs_vis_peer(fcs_vis_t *v, azos_u8 from, const fcs_vis_msg_t *m)
{
    azos_bool fresh = AZOS_FALSE;
    if ((from < HAL_LANES) && (m != NULL) && (m->seq != v->rx_seq[from])) {
        v->rx[from] = *m;
        v->rx_seq[from] = m->seq;
        fresh = AZOS_TRUE;
    }
    if (from < HAL_LANES) {
        v->fresh[from] = fresh;
    }
    return fresh;
}

/**
 * @brief This lane's message of this step.
 *
 * @llr LLR-FCS-FVS-013 fcs_vis_offer shall fill the message with the lane, its state, the next
 *      sequence number and, when the own report was accepted less than FVS_FRESH_MS ago, offered 1
 *      and the report's message counter, frame counter, exposure, status, obstacle count and
 *      obstacles (zero beyond the count); otherwise offered 0 and no report; and the CRC of the
 *      kept set. It shall keep the message as sent for the vote of the next step.
 * @trace HLR-FCS-301
 */
void fcs_vis_offer(fcs_vis_t *v, azos_u8 lane, azos_u8 state, fcs_vis_msg_t *m)
{
    (void)memset(m, 0, sizeof(*m));
    v->tx_seq++;
    m->lane = lane;
    m->state = state;
    m->seq = v->tx_seq;
    if (v->heard && (v->own_age < (azos_u16)FMS_STEPS(FVS_FRESH_MS))) {
        azos_u8 n = (v->own.n > (azos_u8)HAL_VIS_OBST_MAX) ? (azos_u8)HAL_VIS_OBST_MAX : v->own.n;
        azos_u8 i;
        m->offered = 1u;
        m->count = v->own.count;
        m->pic = v->own.seq;
        m->t_ms = v->own.t_ms;
        m->status = v->own.status;
        m->n = n;
        for (i = 0u; i < n; i++) {
            m->obst[i] = v->own.obst[i];
        }
    }
    m->set_crc = v->set.crc;
    v->sent = *m;
}

/**
 * @brief Whether two offered reports are the same.
 *
 * @llr LLR-FCS-FVS-014 same_report shall return true when the two messages carry the same message
 *      counter, frame counter, exposure, status, obstacle count and obstacles.
 * @trace HLR-FCS-301
 */
static azos_bool same_report(const fcs_vis_msg_t *a, const fcs_vis_msg_t *b)
{
    azos_bool same = (a->count == b->count) && (a->pic == b->pic) && (a->t_ms == b->t_ms) &&
                     (a->status == b->status) && (a->n == b->n);
    azos_u8 i;
    for (i = 0u; same && (i < a->n) && (i < (azos_u8)HAL_VIS_OBST_MAX); i++) {
        same = memcmp(&a->obst[i], &b->obst[i], sizeof(a->obst[i])) == 0;
    }
    return same;
}

/**
 * @brief The offers of this step: this lane's message as sent and the fresh operating lanes'.
 *
 * @llr LLR-FCS-FVS-015 offers shall give, by lane, this lane's message of the last step and each
 *      other lane's message received fresh in this step from a lane in LS_OPERATE, each only when
 *      it offers a report.
 * @trace HLR-FCS-301
 */
static void offers(const fcs_vis_t *v, azos_u8 lane, const fcs_vis_msg_t *o[HAL_LANES])
{
    azos_u8 j;
    for (j = 0u; j < HAL_LANES; j++) {
        const fcs_vis_msg_t *m = NULL;
        if (j == lane) {
            m = &v->sent;
        } else if (v->fresh[j] && (v->rx[j].state == (azos_u8)LS_OPERATE)) {
            m = &v->rx[j];
        } else {
            /* no message from that lane in this step */
        }
        o[j] = ((m != NULL) && (m->offered != 0u)) ? m : NULL;
    }
}

/**
 * @brief Vote the report of this step.
 *
 * @llr LLR-FCS-FVS-016 vote shall choose, among the offers, the report offered by the most lanes;
 *      on a tie the one with the newest message counter (modulo 2^32), then the lowest lane; and
 *      return it (NULL without an offer). Lanes offering a different report with the chosen
 *      message counter, and lanes whose fresh message gives a kept set CRC other than this lane's,
 *      shall be recorded as disagreeing; FVS_FLT_VOTE, with those lanes, shall follow a latch
 *      (latch_step) set once lanes have disagreed in every step for FVS_VOTE_MS and released
 *      after FVS_HOLD_MS without disagreement.
 * @trace HLR-FCS-301, HLR-FCS-311
 */
static const fcs_vis_msg_t *vote(fcs_vis_t *v, azos_u8 lane)
{
    const fcs_vis_msg_t *o[HAL_LANES];
    const fcs_vis_msg_t *best = NULL;
    azos_u8 best_n = 0u;
    azos_u8 bad = 0u;
    azos_u8 i;
    azos_u8 j;
    offers(v, lane, o);
    for (i = 0u; i < HAL_LANES; i++) {
        if (o[i] != NULL) {
            azos_u8 n = 0u;
            for (j = 0u; j < HAL_LANES; j++) {
                if ((o[j] != NULL) && same_report(o[i], o[j])) {
                    n++;
                }
            }
            if ((best == NULL) || (n > best_n) ||
                ((n == best_n) && ((azos_s32)(o[i]->count - best->count) > 0))) {
                best = o[i];
                best_n = n;
            }
        }
    }
    for (j = 0u; j < HAL_LANES; j++) {
        azos_bool differs = (best != NULL) && (o[j] != NULL) && (o[j]->count == best->count) && !same_report(o[j], best);
        azos_bool set_differs = (j != lane) && v->fresh[j] && (v->rx[j].state == (azos_u8)LS_OPERATE) &&
                                (v->rx[j].set_crc != v->sent.set_crc);
        if (differs || set_differs) {
            bad = (azos_u8)(bad | (azos_u8)(1u << j));
        }
    }
    if (bad == 0u) {
        v->vote_bad = 0u;
    } else {
        inc(&v->vote_bad);
        v->vote_lanes = bad;
    }
    latch_step(&v->vote_l, v->vote_bad >= (azos_u16)FMS_STEPS(FVS_VOTE_MS), bad == 0u, (azos_u16)FMS_STEPS(FVS_HOLD_MS),
               0u, 0u);
    fault(v, FVS_FLT_VOTE, v->vote_lanes, v->vote_l.on != 0u);
    return best;
}

/**
 * @brief Whether a reported obstacle is plausible.
 *
 * @llr LLR-FCS-FVS-017 plausible shall return false for an obstacle whose centre is farther than
 *      FVS_PLACE_MAX_M from the aircraft (or when the position is not valid), whose half length or
 *      half width is below FVS_HALF_MIN_M or above FVS_HALF_MAX_M, or whose top is above the ground
 *      under the aircraft plus FVS_TOP_HIGH_M or below it less FVS_TOP_LOW_M (that ground: the
 *      ground elevation when known, else the altitude for the upper bound and no lower bound).
 * @trace HLR-FCS-302
 */
static azos_bool plausible(const hal_vis_obst_t *o, const fcs_vis_nav_t *nav)
{
    azos_bool ok = nav->pos_ok && nav->alt_ok;
    if (ok) {
        azos_f32 dn = 0.0f;
        azos_f32 de = 0.0f;
        azos_f32 gnd = nav->gnd_ok ? nav->gnd : nav->alt;
        fcs_geo_delta(nav->pos, o->pos, &dn, &de);
        ok = (sqrtf((dn * dn) + (de * de)) <= FVS_PLACE_MAX_M) && (o->half_len >= FVS_HALF_MIN_M) &&
             (o->half_len <= FVS_HALF_MAX_M) && (o->half_wid >= FVS_HALF_MIN_M) && (o->half_wid <= FVS_HALF_MAX_M) &&
             (o->top <= (gnd + FVS_TOP_HIGH_M)) && (!nav->gnd_ok || (o->top >= (nav->gnd - FVS_TOP_LOW_M)));
    }
    return ok;
}

/**
 * @brief Extent of a box in the axes of a kept obstacle.
 *
 * @llr LLR-FCS-FVS-018 extent shall give the smallest and largest along and across coordinates of
 *      the four corners of the box (centre, half length, half width, heading) in the axes of the
 *      kept obstacle (origin its centre, along its heading).
 * @trace HLR-FCS-303
 */
static void extent(const fcs_vis_box_t *k, hal_geo_t pos, azos_f32 hl, azos_f32 hw, azos_f32 hdg_deg, azos_f32 lo[FVS_AXES],
                   azos_f32 hi[FVS_AXES])
{
    azos_f32 dn = 0.0f;
    azos_f32 de = 0.0f;
    azos_f32 ka = k->hdg_deg * FCS_D2R;
    azos_f32 ba = hdg_deg * FCS_D2R;
    azos_f32 kc = cosf(ka);
    azos_f32 ks = sinf(ka);
    azos_f32 bc = cosf(ba);
    azos_f32 bs = sinf(ba);
    azos_u32 i;
    fcs_geo_delta(k->pos, pos, &dn, &de);
    for (i = 0u; i < (azos_u32)(sizeof(k_corner) / sizeof(k_corner[0])); i++) {
        azos_f32 pn = (dn + (k_corner[i][0] * hl * bc)) - (k_corner[i][1] * hw * bs);
        azos_f32 pe = de + (k_corner[i][0] * hl * bs) + (k_corner[i][1] * hw * bc);
        azos_f32 a = (pn * kc) + (pe * ks);
        azos_f32 c = (pe * kc) - (pn * ks);
        if ((i == 0u) || (a < lo[0])) {
            lo[0] = a;
        }
        if ((i == 0u) || (a > hi[0])) {
            hi[0] = a;
        }
        if ((i == 0u) || (c < lo[1])) {
            lo[1] = c;
        }
        if ((i == 0u) || (c > hi[1])) {
            hi[1] = c;
        }
    }
}

/**
 * @brief The CRC of the kept set and one more change.
 *
 * @llr LLR-FCS-FVS-019 set_changed shall add one to the set's version and compute its CRC:
 *      azos_crc32 over the obstacle count and, for each kept obstacle, its latitude and longitude
 *      codes, half length, half width, heading, top, identity and open flag serialised byte by
 *      byte (FVS_BOX_BYTES).
 * @trace HLR-FCS-301, HLR-FCS-303
 */
static void set_changed(fcs_vis_set_t *s)
{
    azos_u8 b[FVS_BOX_BYTES];
    azos_u32 crc = azos_crc32(0u, &s->n, (azos_size)sizeof(s->n));
    azos_u8 i;
    for (i = 0u; (i < s->n) && (i < (azos_u8)FVS_BOX_MAX); i++) {
        const fcs_vis_box_t *k = &s->box[i];
        fcs_wr_t w;
        fcs_wr_init(&w, b, (azos_u16)sizeof(b));
        fcs_wr_s32(&w, k->pos.lat);
        fcs_wr_s32(&w, k->pos.lon);
        fcs_wr_f32(&w, k->half_len);
        fcs_wr_f32(&w, k->half_wid);
        fcs_wr_f32(&w, k->hdg_deg);
        fcs_wr_f32(&w, k->top);
        fcs_wr_u8(&w, k->id);
        fcs_wr_u8(&w, k->open);
        crc = azos_crc32(crc, b, (azos_size)w.n);
    }
    s->ver++;
    s->crc = crc;
}

/**
 * @brief The top kept for a reported obstacle.
 *
 * @llr LLR-FCS-FVS-020 top_of shall give the reported top, raised by FVS_OPEN_TOP_M when the
 *      report says the top was not seen (HAL_VIS_OF_OPEN).
 * @trace HLR-FCS-303
 */
static azos_f32 top_of(const hal_vis_obst_t *o)
{
    return ((o->flags & (azos_u8)HAL_VIS_OF_OPEN) != 0u) ? (o->top + FVS_OPEN_TOP_M) : o->top;
}

/**
 * @brief Grow a kept obstacle to hold a reported one.
 *
 * @llr LLR-FCS-FVS-021 grow shall, when the reported box passes the kept one (in the kept one's
 *      axes, extent) by more than FVS_GROW_TOL_M along or across, or its top (top_of) is more than
 *      FVS_GROW_TOL_M higher, make the kept box the smallest box along the same axes holding both
 *      and its top the higher, mark it open when the report is, and return true; it shall leave
 *      the kept obstacle unchanged and return false when it already holds the report, or when the
 *      grown box would be larger than FVS_HALF_MAX_M (the report is then another obstacle).
 * @trace HLR-FCS-303
 */
static azos_bool grow(fcs_vis_box_t *k, const hal_vis_obst_t *o, azos_bool *fits)
{
    azos_f32 lo[FVS_AXES] = { 0.0f, 0.0f };
    azos_f32 hi[FVS_AXES] = { 0.0f, 0.0f };
    azos_f32 top = top_of(o);
    azos_bool changed = AZOS_FALSE;
    azos_f32 a0;
    azos_f32 a1;
    azos_f32 c0;
    azos_f32 c1;
    extent(k, o->pos, o->half_len, o->half_wid, o->hdg_deg, lo, hi);
    a0 = (lo[0] < -k->half_len) ? lo[0] : -k->half_len;
    a1 = (hi[0] > k->half_len) ? hi[0] : k->half_len;
    c0 = (lo[1] < -k->half_wid) ? lo[1] : -k->half_wid;
    c1 = (hi[1] > k->half_wid) ? hi[1] : k->half_wid;
    *fits = (((a1 - a0) * UTL_HALF) <= FVS_HALF_MAX_M) && (((c1 - c0) * UTL_HALF) <= FVS_HALF_MAX_M);
    if (*fits) {
        azos_bool out = (lo[0] < (-k->half_len - FVS_GROW_TOL_M)) || (hi[0] > (k->half_len + FVS_GROW_TOL_M)) ||
                        (lo[1] < (-k->half_wid - FVS_GROW_TOL_M)) || (hi[1] > (k->half_wid + FVS_GROW_TOL_M));
        azos_bool up = top > (k->top + FVS_GROW_TOL_M);
        azos_bool open = ((o->flags & (azos_u8)HAL_VIS_OF_OPEN) != 0u) && (k->open == 0u);
        if (out) {
            azos_f32 ma = (a0 + a1) * UTL_HALF;
            azos_f32 mc = (c0 + c1) * UTL_HALF;
            azos_f32 ka = k->hdg_deg * FCS_D2R;
            k->pos = fcs_geo_offset(k->pos, (ma * cosf(ka)) - (mc * sinf(ka)), (ma * sinf(ka)) + (mc * cosf(ka)));
            k->half_len = (a1 - a0) * UTL_HALF;
            k->half_wid = (c1 - c0) * UTL_HALF;
        }
        if (up || open) {
            k->top = (top > k->top) ? top : k->top;
        }
        if (open) {
            k->open = 1u;
        }
        changed = out || up || open;
        if (changed) {
            k->id = o->id;
        }
    }
    return changed;
}

/**
 * @brief Whether a reported obstacle meets a kept one.
 *
 * @llr LLR-FCS-FVS-022 meets shall return true when the reported box's extent in the kept
 *      obstacle's axes overlaps the kept box grown by FVS_GROW_TOL_M on every side.
 * @trace HLR-FCS-303
 */
static azos_bool meets(const fcs_vis_box_t *k, const hal_vis_obst_t *o)
{
    azos_f32 lo[FVS_AXES] = { 0.0f, 0.0f };
    azos_f32 hi[FVS_AXES] = { 0.0f, 0.0f };
    extent(k, o->pos, o->half_len, o->half_wid, o->hdg_deg, lo, hi);
    return (lo[0] <= (k->half_len + FVS_GROW_TOL_M)) && (hi[0] >= (-k->half_len - FVS_GROW_TOL_M)) &&
           (lo[1] <= (k->half_wid + FVS_GROW_TOL_M)) && (hi[1] >= (-k->half_wid - FVS_GROW_TOL_M));
}

/**
 * @brief Distance from the aircraft to a kept obstacle's centre.
 *
 * @llr LLR-FCS-FVS-023 box_dist shall return the horizontal distance from the aircraft to the
 *      kept obstacle's centre, m (0 when the position is not valid).
 * @trace HLR-FCS-303
 */
static azos_f32 box_dist(const fcs_vis_box_t *k, const fcs_vis_nav_t *nav)
{
    azos_f32 d = 0.0f;
    if (nav->pos_ok) {
        azos_f32 dn = 0.0f;
        azos_f32 de = 0.0f;
        fcs_geo_delta(nav->pos, k->pos, &dn, &de);
        d = sqrtf((dn * dn) + (de * de));
    }
    return d;
}

/**
 * @brief Forget a kept obstacle.
 *
 * @llr LLR-FCS-FVS-024 drop_box shall remove kept obstacle i, moving the last one into its place
 *      with its mark of OBSTACLE AHEAD told, and fix the identities that refer to them: those of i
 *      unconfirmed again, those of the last one to i.
 * @trace HLR-FCS-303, HLR-FCS-345
 */
static void drop_box(fcs_vis_t *v, azos_u8 i)
{
    fcs_vis_set_t *s = &v->set;
    azos_u8 last = (azos_u8)(s->n - 1u);
    azos_u32 t;
    s->box[i] = s->box[last];
    (void)memset(&s->box[last], 0, sizeof(s->box[last]));
    v->told[i] = v->told[last];
    v->told[last] = 0u;
    s->n = last;
    for (t = 0u; t < FVS_TRK_MAX; t++) {
        fcs_vis_trk_t *k = &v->trk[t];
        if (k->box == (azos_u8)(i + 1u)) {
            k->box = 0u;
        } else if (k->box == (azos_u8)(last + 1u)) {
            k->box = (azos_u8)(i + 1u);
        } else {
            /* another obstacle */
        }
    }
}

/**
 * @brief Keep a confirmed obstacle.
 *
 * @llr LLR-FCS-FVS-025 keep shall grow the first kept obstacle the report meets (meets, grow) and
 *      return it; otherwise add the report as a new kept obstacle (its top by top_of) and return
 *      it, not told by OBSTACLE AHEAD, after forgetting, when FVS_BOX_MAX are kept, the one
 *      farthest from the aircraft; a change of the set shall be recorded (set_changed).
 * @trace HLR-FCS-303, HLR-FCS-345
 */
static azos_u8 keep(fcs_vis_t *v, const hal_vis_obst_t *o, const fcs_vis_nav_t *nav)
{
    fcs_vis_set_t *s = &v->set;
    azos_u8 idx = AZOS_U8_MAX;
    azos_u8 i;
    for (i = 0u; (i < s->n) && (idx == AZOS_U8_MAX); i++) {
        azos_bool fits = AZOS_FALSE;
        if (meets(&s->box[i], o)) {
            if (grow(&s->box[i], o, &fits)) {
                set_changed(s);
            }
            if (fits) {
                idx = i;
            }
        }
    }
    if (idx == AZOS_U8_MAX) {
        fcs_vis_box_t *k;
        if (s->n >= (azos_u8)FVS_BOX_MAX) {
            azos_u8 far = 0u;
            for (i = 1u; i < s->n; i++) {
                if (box_dist(&s->box[i], nav) > box_dist(&s->box[far], nav)) {
                    far = i;
                }
            }
            drop_box(v, far);
        }
        k = &s->box[s->n];
        k->pos = o->pos;
        k->half_len = o->half_len;
        k->half_wid = o->half_wid;
        k->hdg_deg = o->hdg_deg;
        k->top = top_of(o);
        k->id = o->id;
        k->open = ((o->flags & (azos_u8)HAL_VIS_OF_OPEN) != 0u) ? 1u : 0u;
        idx = s->n;
        v->told[idx] = 0u;
        s->n++;
        set_changed(s);
    }
    return idx;
}

/**
 * @brief Record the aircraft's way.
 *
 * @llr LLR-FCS-FVS-036 way_step shall, every FVS_WAY_MS, write the position, the heading and
 *      whether both are valid into the next of the FVS_WAY_N records, over the oldest.
 * @trace HLR-FCS-310
 */
static void way_step(fcs_vis_t *v, const fcs_vis_nav_t *nav)
{
    inc(&v->way_timer);
    if (v->way_timer >= (azos_u16)FMS_STEPS(FVS_WAY_MS)) {
        fcs_vis_way_t *w = &v->way[v->way_i];
        v->way_timer = 0u;
        w->ok = nav->pos_ok && nav->hdg_ok;
        w->pos = nav->pos;
        w->hdg = nav->hdg;
        v->way_i = (azos_u8)(v->way_i + 1u);
        if (v->way_i >= (azos_u8)FVS_WAY_N) {
            v->way_i = 0u;
        }
        if (v->way_n < (azos_u8)FVS_WAY_N) {
            v->way_n++;
        }
    }
}

/**
 * @brief Whether a reported obstacle was in view, within the range the unit sees at, from a
 *        record of the way.
 *
 * @llr LLR-FCS-FVS-037 in_view shall return true when the record is valid, the obstacle's near
 *      side (the distance to its centre less its larger half size) is within FVS_SEE_M of the
 *      record's position and its centre within FVS_SEE_HALF_DEG of the record's heading.
 * @trace HLR-FCS-310
 */
static azos_bool in_view(const fcs_vis_way_t *w, const hal_vis_obst_t *o)
{
    azos_bool in = w->ok;
    if (in) {
        azos_f32 dn = 0.0f;
        azos_f32 de = 0.0f;
        azos_f32 d;
        azos_f32 half = (o->half_len > o->half_wid) ? o->half_len : o->half_wid;
        fcs_geo_delta(w->pos, o->pos, &dn, &de);
        d = sqrtf((dn * dn) + (de * de));
        in = ((d - half) <= FVS_SEE_M) &&
             (((dn * cosf(w->hdg)) + (de * sinf(w->hdg))) >= (d * cosf(FVS_SEE_HALF_DEG * FCS_D2R)));
    }
    return in;
}

/**
 * @brief Whether a first sighting comes much nearer than the unit should have seen it.
 *
 * @llr LLR-FCS-FVS-038 unexpected shall return true when the way holds its FVS_WAY_N records and
 *      the obstacle was in view, within FVS_SEE_M, from every one of them (in_view): for the
 *      FVS_SEE_LATE_MS before its first report the unit should already have seen it.
 * @trace HLR-FCS-310
 */
static azos_bool unexpected(const fcs_vis_t *v, const hal_vis_obst_t *o)
{
    azos_bool late = v->way_n >= (azos_u8)FVS_WAY_N;
    azos_u32 i;
    for (i = 0u; (i < FVS_WAY_N) && late; i++) {
        late = in_view(&v->way[i], o);
    }
    return late;
}

/**
 * @brief The confirmation asked of an identity at its first picture.
 *
 * @llr LLR-FCS-FVS-046 ask shall set the pictures and the time an identity must be counted in and
 *      span: FVS_CONFIRM_N and FVS_CONFIRM_MS, and for one first sighted much nearer than expected
 *      (close) E pictures and E times FVS_PIC_MS more, E being the whole number of FVS_CLOSE_STEP_M
 *      its centre (from the newest record of the way) is inside FVS_SEE_M, at most
 *      FVS_CLOSE_EXTRA_N.
 * @trace HLR-FCS-310
 */
static void ask(const fcs_vis_t *v, fcs_vis_trk_t *k, const hal_vis_obst_t *o)
{
    azos_u32 e = 0u;
    if (k->close != 0u) {
        azos_u8 newest = (v->way_i > 0u) ? (azos_u8)(v->way_i - 1u) : (azos_u8)(FVS_WAY_N - 1u);
        azos_f32 dn = 0.0f;
        azos_f32 de = 0.0f;
        azos_f32 inside;
        fcs_geo_delta(v->way[newest].pos, o->pos, &dn, &de);
        inside = FVS_SEE_M - sqrtf((dn * dn) + (de * de));
        if (inside >= (FVS_CLOSE_STEP_M * (azos_f32)FVS_CLOSE_EXTRA_N)) {
            e = FVS_CLOSE_EXTRA_N;
        } else if (inside > 0.0f) {
            e = (azos_u32)(inside / FVS_CLOSE_STEP_M);
        } else {
            e = 0u;
        }
    }
    k->need = (azos_u8)(FVS_CONFIRM_N + e);
    k->wait_ms = FVS_CONFIRM_MS + (e * FVS_PIC_MS);
}

/**
 * @brief The footprint of a reported obstacle.
 *
 * @llr LLR-FCS-FVS-039 foot_of shall give the reported obstacle's centre, half sizes, heading,
 *      top (top_of) and identity as a box.
 * @trace HLR-FCS-310
 */
static void foot_of(fcs_vis_box_t *b, const hal_vis_obst_t *o)
{
    (void)memset(b, 0, sizeof(*b));
    b->pos = o->pos;
    b->half_len = o->half_len;
    b->half_wid = o->half_wid;
    b->hdg_deg = o->hdg_deg;
    b->top = top_of(o);
    b->id = o->id;
}

/**
 * @brief Whether a reported obstacle meets one already kept.
 *
 * @llr LLR-FCS-FVS-042 on_kept shall return true when the reported obstacle meets a kept one
 *      (meets).
 * @trace HLR-FCS-310
 */
static azos_bool on_kept(const fcs_vis_t *v, const hal_vis_obst_t *o)
{
    azos_bool on = AZOS_FALSE;
    azos_u8 i;
    for (i = 0u; (i < v->set.n) && !on; i++) {
        on = meets(&v->set.box[i], o);
    }
    return on;
}

/**
 * @brief Whether an identity not yet kept has been seen enough to be believed.
 *
 * @llr LLR-FCS-FVS-043 believed shall return true when the identity has been counted in at least
 *      FVS_CONFIRM_N pictures spanning at least FVS_CONFIRM_MS (meet: its report meets a kept
 *      obstacle, on_kept, or it is not close); else when it has been counted in at least the
 *      pictures and the time asked of it (ask) and the report's confidence is at least
 *      FVS_CLOSE_CONF_ON.
 * @trace HLR-FCS-302, HLR-FCS-310
 */
static azos_bool believed(const fcs_vis_trk_t *k, const hal_vis_obst_t *o, azos_bool meet, azos_u32 t_ms)
{
    azos_u32 dt = t_ms - k->first_ms;
    azos_bool ok;
    if (meet) {
        ok = (k->hits >= (azos_u8)FVS_CONFIRM_N) && (dt >= FVS_CONFIRM_MS);
    } else {
        ok = (k->hits >= k->need) && (dt >= k->wait_ms) && (o->conf >= (azos_u8)FVS_CLOSE_CONF_ON);
    }
    return ok;
}

/**
 * @brief The identity slot of a reported obstacle.
 *
 * @llr LLR-FCS-FVS-026 track_of shall return the slot following the identity; otherwise a free
 *      slot, else the slot not seen for the longest time (preferring one not yet confirmed),
 *      started for the identity at the picture's exposure.
 * @trace HLR-FCS-302
 */
static fcs_vis_trk_t *track_of(fcs_vis_t *v, azos_u8 id, azos_u32 t_ms)
{
    fcs_vis_trk_t *found = NULL;
    fcs_vis_trk_t *spare = NULL;
    azos_u32 t;
    for (t = 0u; (t < FVS_TRK_MAX) && (found == NULL); t++) {
        if (v->trk[t].id == id) {
            found = &v->trk[t];
        }
    }
    for (t = 0u; (t < FVS_TRK_MAX) && (found == NULL); t++) {
        fcs_vis_trk_t *k = &v->trk[t];
        if (k->id == 0u) {
            found = k;
        } else if ((spare == NULL) || ((k->box == 0u) && (spare->box != 0u)) ||
                   (((k->box == 0u) == (spare->box == 0u)) && ((azos_s32)(k->last_ms - spare->last_ms) < 0))) {
            spare = k;
        } else {
            /* keep the spare found */
        }
    }
    if (found == NULL) {
        found = spare;
    }
    if ((found != NULL) && (found->id != id)) {
        (void)memset(found, 0, sizeof(*found));
        found->id = id;
        found->first_ms = t_ms;
        found->last_ms = t_ms;
    }
    return found;
}

/**
 * @brief Use the obstacles of a new picture of a valid voted report.
 *
 * @llr LLR-FCS-FVS-027 sense shall, for each obstacle of the report: refuse it when it is not
 *      plausible (holding FVS_FLT_IMPLAUSIBLE with its identity for FVS_HOLD_MS); otherwise count
 *      the picture in its identity's slot (track_of, LLR-FCS-FVS-044), grow its kept obstacle when
 *      the identity is confirmed (grow; a report that no longer fits is kept as another obstacle),
 *      and confirm it (keep) once it is believed (believed). A confirmed identity stays confirmed:
 *      no report takes back its kept obstacle.
 * @llr LLR-FCS-FVS-044 At an identity's first picture sense shall record whether it comes much
 *      nearer than expected (unexpected: close), the confirmation asked of it (ask) and its
 *      footprint (foot_of). A report of a close identity not yet confirmed that meets no kept
 *      obstacle (on_kept) shall start its count again from this picture, with this footprint,
 *      when it no longer meets that footprint (meets: it did not stay where it was while the
 *      aircraft moved), and shall not be counted when its confidence is below
 *      FVS_CLOSE_CONF_OFF (its count starting again). Any other report is counted.
 * @llr LLR-FCS-FVS-028 Identities not confirmed and not in a picture for FVS_DROP_MS shall be
 *      forgotten; confirmed ones too, their kept obstacle staying.
 * @trace HLR-FCS-302, HLR-FCS-303, HLR-FCS-310
 */
static void sense(fcs_vis_t *v, const fcs_vis_msg_t *m, const fcs_vis_nav_t *nav)
{
    azos_u8 i;
    azos_u32 t;
    for (i = 0u; (i < m->n) && (i < (azos_u8)HAL_VIS_OBST_MAX); i++) {
        const hal_vis_obst_t *o = &m->obst[i];
        if (!plausible(o, nav)) {
            v->impl_id = o->id;
            v->impl_hold = (azos_u16)FMS_STEPS(FVS_HOLD_MS);
        } else {
            fcs_vis_trk_t *k = track_of(v, o->id, m->t_ms);
            if (k != NULL) {
                azos_bool meet = (k->close == 0u) || on_kept(v, o);
                azos_bool count = AZOS_TRUE;
                if (k->need == 0u) {
                    k->close = unexpected(v, o) ? 1u : 0u;
                    ask(v, k, o);
                    foot_of(&k->foot, o);
                    meet = (k->close == 0u) || on_kept(v, o);
                } else if ((k->box == 0u) && !meet &&
                           (!meets(&k->foot, o) || (o->conf < (azos_u8)FVS_CLOSE_CONF_OFF))) {
                    k->hits = 0u;
                    k->first_ms = m->t_ms;
                    foot_of(&k->foot, o);
                } else {
                    /* the same footprint and confidence, or not held back */
                }
                if ((k->box == 0u) && !meet && (o->conf < (azos_u8)FVS_CLOSE_CONF_OFF)) {
                    count = AZOS_FALSE;
                }
                if (count && (k->hits < AZOS_U8_MAX)) {
                    k->hits++;
                }
                k->last_ms = m->t_ms;
                k->last_pic = m->pic;
                if ((k->box != 0u) && (k->box <= v->set.n)) {
                    azos_bool fits = AZOS_FALSE;
                    if (grow(&v->set.box[k->box - 1u], o, &fits)) {
                        set_changed(&v->set);
                    }
                    if (!fits) {
                        /* the same obstacle grown beyond its box: what the crew was told goes with it */
                        azos_u8 told = v->told[k->box - 1u];
                        k->box = (azos_u8)(keep(v, o, nav) + 1u);
                        v->told[k->box - 1u] = (azos_u8)(v->told[k->box - 1u] | told);
                    }
                } else if (believed(k, o, meet, m->t_ms)) {
                    k->box = (azos_u8)(keep(v, o, nav) + 1u);
                } else {
                    /* not yet seen long enough */
                }
            }
        }
    }
    for (t = 0u; t < FVS_TRK_MAX; t++) {
        fcs_vis_trk_t *k = &v->trk[t];
        if ((k->id != 0u) && ((azos_u32)(m->t_ms - k->last_ms) >= FVS_DROP_MS)) {
            (void)memset(k, 0, sizeof(*k));
        }
    }
}

/**
 * @brief Clip a segment to a slab.
 *
 * @llr LLR-FCS-FVS-029 slab shall narrow [t0, t1] to the parameters t of p + t d within -half to
 *      half, and return false when none is (for d = 0: when p is outside).
 * @trace HLR-FCS-307
 */
static azos_bool slab(azos_f32 p, azos_f32 d, azos_f32 half, azos_f32 *t0, azos_f32 *t1)
{
    azos_bool ok = AZOS_TRUE;
    if (d == 0.0f) {
        ok = (p >= -half) && (p <= half);
    } else {
        azos_f32 a = (-half - p) / d;
        azos_f32 b = (half - p) / d;
        azos_f32 lo = (a < b) ? a : b;
        azos_f32 hi = (a < b) ? b : a;
        *t0 = (lo > *t0) ? lo : *t0;
        *t1 = (hi < *t1) ? hi : *t1;
        ok = *t0 <= *t1;
    }
    return ok;
}

/**
 * @brief Whether a kept obstacle is ahead.
 *
 * @llr LLR-FCS-FVS-030 ahead_check shall set ahead, with the obstacle (the first not yet told by
 *      OBSTACLE AHEAD, else the first), when with a valid position
 *      and altitude and a ground speed above FVS_AHEAD_V the ground track over the next
 *      FVS_AHEAD_S passes within FVS_AHEAD_D_M of a kept obstacle's footprint while the aircraft
 *      is lower than its top plus FVS_AHEAD_H_M; and clear it otherwise. While ahead is set (from
 *      the last step) the test shall use FVS_AHEAD_D_M and FVS_AHEAD_H_M larger by
 *      FVS_AHEAD_HYST_M, FVS_AHEAD_S longer by FVS_AHEAD_HYST_S and FVS_AHEAD_V lower by
 *      FVS_AHEAD_V_HYST.
 * @trace HLR-FCS-307, HLR-FCS-311, HLR-FCS-345
 */
static void ahead_check(fcs_vis_t *v, const fcs_vis_nav_t *nav)
{
    azos_f32 gs = sqrtf((nav->vn * nav->vn) + (nav->ve * nav->ve));
    azos_f32 d_m = FVS_AHEAD_D_M;
    azos_f32 h_m = FVS_AHEAD_H_M;
    azos_f32 look = FVS_AHEAD_S;
    azos_f32 v_min = FVS_AHEAD_V;
    azos_u8 i;
    if (v->ahead) {
        d_m = d_m + FVS_AHEAD_HYST_M;
        h_m = h_m + FVS_AHEAD_HYST_M;
        look = look + FVS_AHEAD_HYST_S;
        v_min = v_min - FVS_AHEAD_V_HYST;
    }
    v->ahead = AZOS_FALSE;
    if (nav->pos_ok && nav->alt_ok && (gs > v_min)) {
        for (i = 0u; i < v->set.n; i++) {
            const fcs_vis_box_t *k = &v->set.box[i];
            if (nav->alt < (k->top + h_m)) {
                azos_f32 dn = 0.0f;
                azos_f32 de = 0.0f;
                azos_f32 h = k->hdg_deg * FCS_D2R;
                azos_f32 c = cosf(h);
                azos_f32 s = sinf(h);
                azos_f32 t0 = 0.0f;
                azos_f32 t1 = 1.0f;
                azos_f32 pa;
                azos_f32 pc;
                azos_f32 da;
                azos_f32 dc;
                fcs_geo_delta(k->pos, nav->pos, &dn, &de);
                pa = (dn * c) + (de * s);
                pc = (de * c) - (dn * s);
                da = ((nav->vn * c) + (nav->ve * s)) * look;
                dc = ((nav->ve * c) - (nav->vn * s)) * look;
                if (slab(pa, da, k->half_len + d_m, &t0, &t1) && slab(pc, dc, k->half_wid + d_m, &t0, &t1)) {
                    if (!v->ahead || ((v->told[v->ahead_box] != 0u) && (v->told[i] == 0u))) {
                        v->ahead_box = i;
                    }
                    v->ahead = AZOS_TRUE;
                }
            }
        }
    }
}

/**
 * @brief One step of the vision use (P0, 40 Hz, in the flight-management process).
 *
 * @llr LLR-FCS-FVS-031 fcs_vis_step shall vote the report of the step (vote); a voted report with
 *      a message counter other than the last voted one is new. A new report with the VALID status
 *      bit shall mark the unit seen; when its frame counter differs from the last picture used,
 *      its obstacles shall be used (sense) and the time since the last valid report of a new
 *      picture restarted. Any other step adds one to that time. Any voted report marks the unit
 *      as talking, as a frame on the lane's own link does (LLR-FCS-FVS-006, which counts the
 *      time since it first talked and since the last new voted report); a new voted report
 *      restarts the latter.
 * @llr LLR-FCS-FVS-050 A new voted report whose message counter is behind the last voted one
 *      (modulo 2^32), coming at least FVS_FRESH_MS after it, is the first of a unit that started
 *      again: before it is used fcs_vis_step shall forget every identity followed (their counts,
 *      their confirmations and their kept obstacle: the unit numbers its obstacles anew) and take
 *      its picture as a new one whatever its frame counter; and it shall take the lidar as not
 *      yet seen, start the time the unit has talked again and put LIDAR FAIL's latch off as at
 *      the lane's start: a unit that starts has FVS_START_MS to report its lidar, as at power-up,
 *      so its start shows VISION FAIL alone (when no valid report comes for FVS_FAIL_MS). The
 *      kept obstacles shall stay; the unit's obstacles are confirmed again from their first
 *      picture and then grow the kept obstacle they meet, by position (keep). (The lanes vote
 *      the same reports, so they do this at the same step.)
 * @llr LLR-FCS-FVS-032 FVS_FLT_FAIL, with the last voted status, shall follow a latch (latch_step)
 *      set while the time since the last valid report of a new picture is at least FVS_FAIL_MS
 *      and the unit has been seen, or has been talking for at least FVS_START_MS; released once
 *      that time has stayed below FVS_FAIL_OK_MS for FVS_FAIL_CLEAR_MS; on at least
 *      FVS_FAIL_MIN_ON_MS and off at least FVS_FAIL_MIN_OFF_MS. The kept obstacles are not
 *      changed by it.
 * @llr LLR-FCS-FVS-047 FVS_FLT_LIDAR, with the last voted status, shall follow a latch (latch_step)
 *      as FVS_FLT_FAIL's (the same times), counting the time since the last valid voted report of
 *      a new picture with the lidar bit (HAL_VIS_ST_LIDAR), the lidar taken as seen with the first
 *      such report.
 * @llr LLR-FCS-FVS-048 FVS_FLT_NOREP shall follow a latch (latch_step) as FVS_FLT_FAIL's (the
 *      same times), set while the unit has talked and the time since the last new voted report
 *      is at least FVS_FAIL_MS, released once that time has stayed below FVS_FAIL_OK_MS for
 *      FVS_FAIL_CLEAR_MS; its detail the reason of the refusal held on this lane's link, else
 *      FVS_REF_FRAME while the HAL's refusal of a frame end is held, else 0 (the link is silent).
 * @llr LLR-FCS-FVS-033 Kept obstacles whose centre is farther than FVS_KEEP_M from the aircraft
 *      (valid position) shall be forgotten (drop_box), and FVS_FLT_IMPLAUSIBLE held while its time
 *      runs; the way shall be recorded (way_step); the step shall end with the check of obstacles
 *      ahead (ahead_check), and the kept obstacle given in the telemetry shall move to the next
 *      one every FVS_TLM_HOLD_MS.
 * @trace HLR-FCS-301, HLR-FCS-302, HLR-FCS-303, HLR-FCS-308, HLR-FCS-310, HLR-FCS-311, HLR-FCS-361,
 *        HLR-FCS-363, HLR-FCS-364
 */
void fcs_vis_step(fcs_vis_t *v, azos_u8 lane, const fcs_vis_nav_t *nav)
{
    const fcs_vis_msg_t *m = vote(v, lane);
    azos_bool valid = AZOS_FALSE;
    azos_bool lid_valid = AZOS_FALSE;
    azos_bool fresh = AZOS_FALSE;
    azos_u8 i;
    if ((m != NULL) && (!v->voted || (m->count != v->v_count))) {
        azos_bool again = v->voted && ((azos_s32)(m->count - v->v_count) < 0) &&
                          (v->quiet >= (azos_u16)FMS_STEPS(FVS_FRESH_MS));
        if (again) {
            (void)memset(v->trk, 0, sizeof(v->trk));
            v->lid_seen = AZOS_FALSE;
            v->talk = 0u;
            (void)memset(&v->lid_l, 0, sizeof(v->lid_l));
            v->lid_l.t_state = AZOS_U16_MAX;
        }
        fresh = AZOS_TRUE;
        v->voted = AZOS_TRUE;
        v->talked = AZOS_TRUE;
        v->v_count = m->count;
        v->v_status = m->status;
        if ((m->status & (azos_u8)HAL_VIS_ST_VALID) != 0u) {
            v->seen = AZOS_TRUE;
            if (again || (m->pic != v->v_pic)) {
                valid = AZOS_TRUE;
                lid_valid = (m->status & (azos_u8)HAL_VIS_ST_LIDAR) != 0u;
                v->v_pic = m->pic;
                sense(v, m, nav);
            }
        }
    }
    if (valid) {
        v->invalid = 0u;
    } else {
        inc(&v->invalid);
    }
    latch_step(&v->fail_l,
               (v->seen || (v->talk >= (azos_u16)FMS_STEPS(FVS_START_MS))) && (v->invalid >= (azos_u16)FMS_STEPS(FVS_FAIL_MS)),
               v->invalid < (azos_u16)FMS_STEPS(FVS_FAIL_OK_MS), (azos_u16)FMS_STEPS(FVS_FAIL_CLEAR_MS),
               (azos_u16)FMS_STEPS(FVS_FAIL_MIN_ON_MS), (azos_u16)FMS_STEPS(FVS_FAIL_MIN_OFF_MS));
    fault(v, FVS_FLT_FAIL, v->v_status, v->fail_l.on != 0u);
    if (lid_valid) {
        v->lid_seen = AZOS_TRUE;
        v->lid_invalid = 0u;
    } else {
        inc(&v->lid_invalid);
    }
    latch_step(&v->lid_l,
               (v->lid_seen || (v->talk >= (azos_u16)FMS_STEPS(FVS_START_MS))) &&
                   (v->lid_invalid >= (azos_u16)FMS_STEPS(FVS_FAIL_MS)),
               v->lid_invalid < (azos_u16)FMS_STEPS(FVS_FAIL_OK_MS), (azos_u16)FMS_STEPS(FVS_FAIL_CLEAR_MS),
               (azos_u16)FMS_STEPS(FVS_FAIL_MIN_ON_MS), (azos_u16)FMS_STEPS(FVS_FAIL_MIN_OFF_MS));
    fault(v, FVS_FLT_LIDAR, v->v_status, v->lid_l.on != 0u);
    if (fresh) {
        v->quiet = 0u;
    }
    latch_step(&v->rep_l, v->talked && (v->quiet >= (azos_u16)FMS_STEPS(FVS_FAIL_MS)),
               v->quiet < (azos_u16)FMS_STEPS(FVS_FAIL_OK_MS), (azos_u16)FMS_STEPS(FVS_FAIL_CLEAR_MS),
               (azos_u16)FMS_STEPS(FVS_FAIL_MIN_ON_MS), (azos_u16)FMS_STEPS(FVS_FAIL_MIN_OFF_MS));
    fault(v, FVS_FLT_NOREP, (v->ref_hold > 0u) ? v->ref : ((v->bad_hold > 0u) ? (azos_u8)FVS_REF_FRAME : 0u),
          v->rep_l.on != 0u);
    i = 0u;
    while (nav->pos_ok && (i < v->set.n)) {
        if (box_dist(&v->set.box[i], nav) > FVS_KEEP_M) {
            drop_box(v, i);
            set_changed(&v->set);
        } else {
            i++;
        }
    }
    dec(&v->impl_hold);
    fault(v, FVS_FLT_IMPLAUSIBLE, v->impl_id, v->impl_hold > 0u);
    way_step(v, nav);
    ahead_check(v, nav);
    inc(&v->tlm_timer);
    if (v->tlm_timer >= (azos_u16)FMS_STEPS(FVS_TLM_HOLD_MS)) {
        v->tlm_timer = 0u;
        v->tlm_idx++;
    }
    if (v->tlm_idx >= v->set.n) {
        v->tlm_idx = 0u;
    }
}

/**
 * @brief OBSTACLE AHEAD and the obstacles left out of the map, after the flight-management step.
 *
 * @llr LLR-FCS-FVS-034 fcs_vis_alert shall set FVS_FLT_AHEAD, with the obstacle ahead, by a latch
 *      (latch_step) set while an obstacle not yet told is ahead (ahead_check), the flight
 *      management is avoiding a sensed obstacle not yet told (the kept obstacle it gives; one
 *      beyond the kept ones counts as not told) or more kept obstacles are left out of the map
 *      than when it was last told; released when no obstacle is ahead, avoided or left out for
 *      FVS_AHEAD_HOLD_MS, on at least FVS_AHEAD_MIN_ON_MS and off at least FVS_AHEAD_MIN_OFF_MS;
 *      and FVS_FLT_FULL, with the number left out, while any is.
 * @llr LLR-FCS-FVS-047 While FVS_FLT_AHEAD is on, the kept obstacle ahead and the one avoided shall
 *      be marked told, and the number left out recorded; with none left out that number shall
 *      be 0.
 * @trace HLR-FCS-304, HLR-FCS-307, HLR-FCS-311, HLR-FCS-345
 */
void fcs_vis_alert(fcs_vis_t *v, azos_bool fms_avoiding, azos_u8 avoid_box, azos_u8 left_out)
{
    azos_bool known = avoid_box < v->set.n;
    azos_bool any = v->ahead || fms_avoiding || (left_out > 0u);
    azos_bool fresh = (v->ahead && (v->told[v->ahead_box] == 0u)) ||
                      (fms_avoiding && (!known || (v->told[avoid_box] == 0u))) || (left_out > v->out_told);
    latch_step(&v->ahead_l, fresh, !any, (azos_u16)FMS_STEPS(FVS_AHEAD_HOLD_MS), (azos_u16)FMS_STEPS(FVS_AHEAD_MIN_ON_MS),
               (azos_u16)FMS_STEPS(FVS_AHEAD_MIN_OFF_MS));
    if (v->ahead_l.on != 0u) {
        if (v->ahead) {
            v->told[v->ahead_box] = 1u;
        }
        if (fms_avoiding && known) {
            v->told[avoid_box] = 1u;
        }
        v->out_told = (left_out > v->out_told) ? left_out : v->out_told;
    }
    if (left_out == 0u) {
        v->out_told = 0u;
    }
    fault(v, FVS_FLT_AHEAD, v->ahead_box, v->ahead_l.on != 0u);
    fault(v, FVS_FLT_FULL, left_out, left_out > 0u);
}

/**
 * @brief The vision part of the lane telemetry.
 *
 * @llr LLR-FCS-FVS-035 fcs_vis_tlm shall give the number of kept obstacles and of identities
 *      followed, the flags (seen, VISION FAIL, OBSTACLE AHEAD, the last new voted report had the
 *      VALID status bit; it had both camera bits and the alignment bit; it had the lidar bit;
 *      LIDAR FAIL as the crew is told: FVS_FLT_LIDAR without FVS_FLT_NOREP) and the kept obstacle
 *      of the telemetry index with that index (LLR-FCS-FVS-033).
 * @trace HLR-FCS-309, HLR-FCS-362, HLR-FCS-363
 */
void fcs_vis_tlm(const fcs_vis_t *v, fcs_vis_tlm_t *t)
{
    azos_u32 k;
    azos_u8 n = 0u;
    (void)memset(t, 0, sizeof(*t));
    for (k = 0u; k < FVS_TRK_MAX; k++) {
        if (v->trk[k].id != 0u) {
            n++;
        }
    }
    t->n = v->set.n;
    t->tracks = n;
    t->flags = (azos_u8)((v->seen ? FVS_TLM_SEEN : 0u) |
                         (((v->flt.active & ((azos_u32)1u << (azos_u32)FVS_FLT_FAIL)) != 0u) ? FVS_TLM_FAIL : 0u) |
                         (((v->flt.active & ((azos_u32)1u << (azos_u32)FVS_FLT_AHEAD)) != 0u) ? FVS_TLM_AHEAD : 0u) |
                         ((v->voted && ((v->v_status & (azos_u8)HAL_VIS_ST_VALID) != 0u)) ? FVS_TLM_VALID : 0u) |
                         ((v->voted && ((v->v_status & FVS_ST_CAMS) == FVS_ST_CAMS)) ? FVS_TLM_CAMS : 0u) |
                         ((v->voted && ((v->v_status & (azos_u8)HAL_VIS_ST_LIDAR) != 0u)) ? FVS_TLM_LIDAR : 0u) |
                         (((v->flt.active & (((azos_u32)1u << (azos_u32)FVS_FLT_LIDAR) | ((azos_u32)1u << (azos_u32)FVS_FLT_NOREP))) ==
                           ((azos_u32)1u << (azos_u32)FVS_FLT_LIDAR))
                              ? FVS_TLM_LFAIL
                              : 0u));
    t->idx = v->tlm_idx;
    if (v->tlm_idx < v->set.n) {
        t->box = v->set.box[v->tlm_idx];
    }
}
