/**
 * @file ecu.c
 * @brief Engine control unit channel: one cyclic function of ECU_FRAME_US. See ecu.h.
 *
 * Each frame: self-test, inputs (sensors, engine switch, weight on wheels, the partner channel,
 * the other engine's unit, the lanes' supervision), mode and references, values used, health,
 * engine control or tracking, coil monitoring, outputs and status, watchdog toggle.
 */
#include <stddef.h>

#include "ecu.h"
#include "ecu_link.h"

#define ECU_FILE_ID ECU_FILE_ECU

/** The catalogue of faults/ecu.ini: code, severity and text of every fault of the unit. */
typedef struct {
    azos_u16 code;
    azos_u8 severity;
    const azos_char *text;
} ecu_fault_def_t;

#define ECU_ROW(name, code, sev, text) { (azos_u16)(code), (azos_u8)ECU_##sev, (text) },
static const ecu_fault_def_t k_faults[] = { ECU_FAULTS(ECU_ROW) };

/** Ranges of the readings, in ECU_S_* order. */
static const azos_f32 k_min[ECU_SENS] = { ECU_N1_MIN, ECU_N2_MIN, ECU_TOT_MIN, ECU_TQ_MIN, ECU_LEVER_MIN };
static const azos_f32 k_max[ECU_SENS] = { ECU_N1_MAX, ECU_N2_MAX, ECU_TOT_MAX, ECU_TQ_MAX, ECU_LEVER_MAX };

/** Fault word bits of the sensors, in ECU_S_* order. */
static const azos_u16 k_fw_sens[ECU_SENS] = { ECU_FW_N1, ECU_FW_N2, ECU_FW_TOT, ECU_FW_TQ, ECU_FW_LEVER };

/** Causes of an unusable reading (detail of ECU_FLT_SENS). */
enum { ECU_WHY_RANGE = 1u, ECU_WHY_STALE = ECU_WHY_RANGE << 1u, ECU_WHY_WIRE = ECU_WHY_STALE << 1u };

/** Known-answer test vectors (params/ecu.ini). */
static const azos_u8 k_kat_payload[] = ECU_KAT_PAYLOAD;
static const azos_f32 k_kat_f[] = ECU_KAT_F;

/**
 * @brief Catalogue entry of a fault code.
 *
 * @llr LLR-ECU-FLT-001 fault_def shall return the catalogue entry with the code, or NULL when the
 *      catalogue has none.
 * @trace HLR-ECU-015
 */
static const ecu_fault_def_t *fault_def(azos_u16 code)
{
    const ecu_fault_def_t *d = NULL;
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
 * @llr LLR-ECU-FLT-002 ecu_fault_severity shall return the severity of the code in the catalogue,
 *      and FATAL for a code that is not in it.
 * @trace HLR-ECU-015
 */
azos_u8 ecu_fault_severity(azos_u16 code)
{
    const ecu_fault_def_t *d = fault_def(code);
    return (d != NULL) ? d->severity : (azos_u8)ECU_AZOS_SEV_FATAL;
}

/**
 * @brief Text of a fault code.
 *
 * @llr LLR-ECU-FLT-003 ecu_fault_text shall return the text of the code in the catalogue, and an
 *      empty string for a code that is not in it.
 * @trace HLR-ECU-015
 */
const azos_char *ecu_fault_text(azos_u16 code)
{
    const ecu_fault_def_t *d = fault_def(code);
    return (d != NULL) ? d->text : "";
}

/**
 * @brief Report a fault as detected or not detected.
 *
 * @llr LLR-ECU-FLT-004 For a code below ECU_FAULT_CODES, ecu_fault shall keep whether the fault is
 *      active. When it becomes active it shall write one record into the ring of ECU_LOG_N
 *      records, over the oldest: the time (frames x ECU_FRAME_MS), the code, the catalogue
 *      severity, the engine state as source, the file, function and line given, and the detail;
 *      and count the record (saturating). While it stays active no other record is written.
 * @trace HLR-ECU-015
 */
void ecu_fault(ecu_t *u, azos_u16 code, azos_bool active, azos_u16 file, const azos_char *func,
               azos_u16 line, azos_u32 detail)
{
    if ((u != NULL) && ((azos_u32)code < ECU_FAULT_CODES)) {
        azos_u32 bit = (azos_u32)1u << code;
        if (!active) {
            u->active &= ~bit;
        } else if ((u->active & bit) == 0u) {
            ecu_fault_rec_t *r = &u->log[u->log_head];
            u->active |= bit;
            r->time_ms = u->frame * ECU_FRAME_MS;
            r->code = code;
            r->severity = ecu_fault_severity(code);
            r->source = u->e.state;
            r->file = file;
            r->line = line;
            r->func = func;
            r->detail = detail;
            u->log_head = (azos_u16)(((azos_u32)u->log_head + 1u) % ECU_LOG_N);
            if (u->log_count < AZOS_U16_MAX) {
                u->log_count++;
            }
        } else {
            /* still active: one record per occurrence */
        }
    }
}

/**
 * @brief Whether a fault is active.
 *
 * @llr LLR-ECU-FLT-005 ecu_fault_active shall be true when the code is below ECU_FAULT_CODES and
 *      its fault was reported detected in its last report.
 * @trace HLR-ECU-015
 */
azos_bool ecu_fault_active(const ecu_t *u, azos_u16 code)
{
    return (u != NULL) && ((azos_u32)code < ECU_FAULT_CODES) && ((u->active & ((azos_u32)1u << code)) != 0u);
}

/**
 * @brief Limit a value.
 *
 * @llr LLR-ECU-UTL-001 ecu_clamp shall return lo for a value below lo, hi for a value above hi,
 *      and the value otherwise.
 * @trace HLR-ECU-008
 */
azos_f32 ecu_clamp(azos_f32 v, azos_f32 lo, azos_f32 hi)
{
    azos_f32 r = v;
    if (r < lo) {
        r = lo;
    }
    if (r > hi) {
        r = hi;
    }
    return r;
}

/**
 * @brief Median of three values.
 *
 * @llr LLR-ECU-UTL-002 ecu_median3 shall return the value that is neither the smallest nor the
 *      largest of the three (one of the equal ones when two are equal).
 * @trace HLR-ECU-005
 */
azos_f32 ecu_median3(azos_f32 a, azos_f32 b, azos_f32 c)
{
    azos_f32 lo = (a < b) ? a : b;
    azos_f32 hi = (a < b) ? b : a;
    azos_f32 m = c;
    if (c < lo) {
        m = lo;
    } else if (c > hi) {
        m = hi;
    } else {
        /* c is between */
    }
    return m;
}

/**
 * @brief Count frames, saturating.
 *
 * @llr LLR-ECU-UTL-003 count_up shall add one to the count unless it is at AZOS_U16_MAX.
 * @trace HLR-ECU-004, HLR-ECU-006, HLR-ECU-012
 */
static void count_up(azos_u16 *n)
{
    if (*n < AZOS_U16_MAX) {
        (*n)++;
    }
}

/**
 * @brief Power-up self-test.
 *
 * @llr LLR-ECU-BIT-001 In the first frame, selftest shall run the known-answer test: the
 *      end-to-end CRC (LLR-ECU-LNK-002) of ECU_KAT_PAYLOAD with the data ID ECU_KAT_DID must give
 *      ECU_KAT_CRC and the median of ECU_KAT_F must give ECU_KAT_F_MED; a failure shall be latched
 *      and recorded (ECU_FLT_KAT). After ECU_PBIT_FRAMES the channel shall change to RUN when the
 *      test passed and to FAILED otherwise.
 * @trace HLR-ECU-003
 */
static void selftest(ecu_t *u)
{
    if (u->frame == 1u) {
        azos_u8 crc = ecu_e2e_crc((azos_u16)ECU_KAT_DID, k_kat_payload, (azos_u8)sizeof(k_kat_payload));
        azos_f32 med = ecu_median3(k_kat_f[0], k_kat_f[1], k_kat_f[ECU_KAT_F_LAST]);
        u->kat_fail = ((azos_u32)crc != ECU_KAT_CRC) || (med != ECU_KAT_F_MED);
        ECU_FAULT(u, ECU_FLT_KAT, u->kat_fail, crc);
    }
    if ((u->state == (azos_u8)ECU_ST_PBIT) && (u->frame >= ECU_PBIT_FRAMES)) {
        u->state = u->kat_fail ? (azos_u8)ECU_ST_FAILED : (azos_u8)ECU_ST_RUN;
    }
}

/**
 * @brief Check the channel's own sensors.
 *
 * @llr LLR-ECU-SNS-001 For each sensor, sensors shall count the frames without a new conversion
 *      (the converter count unchanged); a reading is bad when it is outside its range
 *      (ECU_*_MIN..ECU_*_MAX), the converter reports a wire break, or ECU_SENS_STALE_FRAMES have
 *      passed without a new conversion. A bad reading shall make the sensor unusable at once and
 *      record ECU_FLT_SENS with the sensor x 16 + the causes (1 range, 2 stale, 4 wire break); a
 *      sensor shall become usable again, with its reading, after ECU_SENS_OK_FRAMES good readings
 *      in a row, and the record then cleared.
 * @trace HLR-ECU-012
 */
static void sensors(ecu_t *u)
{
    const ecu_io_t *io = u->io;
    azos_u32 s;
    for (s = 0u; s < (azos_u32)ECU_SENS; s++) {
        ecu_sens_t *n = &u->sens[s];
        azos_f32 v = io->sens[s];
        azos_u32 why = 0u;
        if (io->sens_rx[s] != n->rx) {
            n->rx = io->sens_rx[s];
            n->stale = 0u;
        } else {
            count_up(&n->stale);
        }
        if ((v < k_min[s]) || (v > k_max[s])) {
            why |= ECU_WHY_RANGE;
        }
        if ((azos_u32)n->stale >= ECU_SENS_STALE_FRAMES) {
            why |= ECU_WHY_STALE;
        }
        if ((((azos_u32)io->sens_wire >> s) & 1u) != 0u) {
            why |= ECU_WHY_WIRE;
        }
        if (why != 0u) {
            n->good = 0u;
            n->ok = false;
            ECU_FAULT(u, (azos_u16)(ECU_FLT_SENS_N1 + s), true, (s * ECU_DETAIL_SHIFT) + why);
        } else {
            count_up(&n->good);
            if ((azos_u32)n->good >= ECU_SENS_OK_FRAMES) {
                n->ok = true;
                ECU_FAULT(u, (azos_u16)(ECU_FLT_SENS_N1 + s), false, 0u);
            }
            if (n->ok) {
                n->v = v;
            }
        }
    }
}

/**
 * @brief Engine switch and weight on wheels.
 *
 * @llr LLR-ECU-INP-001 switches shall read the switch contacts as OFF (neither), IDLE or FLY; both
 *      contacts closed is an invalid code: the last valid code shall be used at once, and
 *      ECU_FLT_SW_BOTH recorded when it lasts ECU_SW_BOTH_FRAMES. A new position shall be taken
 *      after it has been read ECU_SW_FRAMES in a row; the first read after a start is taken as it
 *      is.
 * @llr LLR-ECU-INP-002 A new state of the weight-on-wheels contact shall be taken after
 *      ECU_WOW_FRAMES in a row, both ways; the first read after a start is taken as it is.
 * @trace HLR-ECU-004
 */
static void switches(ecu_t *u)
{
    azos_u32 din = (azos_u32)u->io->din;
    azos_bool idle = (din & ECU_DIN_SW_IDLE) != 0u;
    azos_bool fly = (din & ECU_DIN_SW_FLY) != 0u;
    azos_bool wow = (din & ECU_DIN_WOW) != 0u;
    azos_u8 raw;
    if (idle && fly) {
        raw = u->sw_valid;
        count_up(&u->sw_both);
    } else {
        raw = fly ? (azos_u8)ECU_SW_FLY : (idle ? (azos_u8)ECU_SW_IDLE : (azos_u8)ECU_SW_OFF);
        u->sw_valid = raw;
        u->sw_both = 0u;
    }
    ECU_FAULT(u, ECU_FLT_SW_BOTH, (azos_u32)u->sw_both >= ECU_SW_BOTH_FRAMES, u->sw_both);
    if (!u->in_started) {
        u->in_started = true;
        u->sw = raw;
        u->sw_cand = raw;
        u->sw_count = 0u;
        u->wow = wow;
        u->wow_count = 0u;
    } else {
        if (raw == u->sw) {
            u->sw_count = 0u;
        } else if ((raw != u->sw_cand) || (u->sw_count == 0u)) {
            u->sw_count = 1u;
        } else {
            count_up(&u->sw_count);
        }
        u->sw_cand = raw;
        if ((azos_u32)u->sw_count >= ECU_SW_FRAMES) {
            u->sw = raw;
            u->sw_count = 0u;
        }
        if (wow != u->wow) {
            count_up(&u->wow_count);
            if ((azos_u32)u->wow_count >= ECU_WOW_FRAMES) {
                u->wow = wow;
                u->wow_count = 0u;
            }
        } else {
            u->wow_count = 0u;
        }
    }
}

/**
 * @brief The partner channel's frame and the other unit's frame.
 *
 * @llr LLR-ECU-INP-003 links shall decode a new frame of the partner (ecu_xch_decode) and of the
 *      other engine's unit (ecu_xeng_decode, from the other engine only) and keep it when its
 *      sequence number differs from the last kept one; each link shall be fresh while its last kept
 *      frame is less than ECU_XCH_STALE_FRAMES (ECU_XENG_STALE_FRAMES) old. The loss of a link that
 *      was fresh shall be recorded (ECU_FLT_XCH, ECU_FLT_XENG) until it is fresh again.
 * @trace HLR-ECU-010, HLR-ECU-014
 */
static void links(ecu_t *u)
{
    const ecu_io_t *io = u->io;
    azos_bool was;
    count_up(&u->xch_age);
    if (io->xch_count != u->xch_seen) {
        ecu_xch_t x;
        u->xch_seen = io->xch_count;
        if (ecu_xch_decode(io->xch, &x) && ((x.seq != u->px.seq) || (u->xch_age >= ECU_XCH_STALE_FRAMES))) {
            u->px = x;
            u->xch_age = 0u;
        }
    }
    was = u->xch_ok;
    u->xch_ok = (u->frame > 1u) && ((azos_u32)u->xch_age < ECU_XCH_STALE_FRAMES) &&
                (u->xch_age != AZOS_U16_MAX);
    if (u->xch_ok || was) {
        ECU_FAULT(u, ECU_FLT_XCH, !u->xch_ok, u->xch_age);
    }
    count_up(&u->xeng_age);
    if (io->xeng_count != u->xeng_seen) {
        ecu_xeng_t x;
        u->xeng_seen = io->xeng_count;
        if (ecu_xeng_decode(io->xeng, &x) && ((azos_u32)x.eng == (1u - (azos_u32)u->eng)) &&
            ((x.seq != u->ox.seq) || (u->xeng_age >= ECU_XENG_STALE_FRAMES))) {
            u->ox = x;
            u->xeng_age = 0u;
        }
    }
    was = u->xeng_ok;
    u->xeng_ok = (u->frame > 1u) && ((azos_u32)u->xeng_age < ECU_XENG_STALE_FRAMES) &&
                 (u->xeng_age != AZOS_U16_MAX);
    if (u->xeng_ok || was) {
        ECU_FAULT(u, ECU_FLT_XENG, !u->xeng_ok, u->xeng_age);
    }
}

/**
 * @brief One lane's supervision frame.
 *
 * @llr LLR-ECU-SUP-001 For a new frame on lane l's bus whose identifier is the supervision of the
 *      channel's engine from lane l (ECU_FCC_BASE, ECU_DOC_SUP + engine), lane_frame shall check
 *      its end-to-end protection (LLR-ECU-LNK-005): a frame first seen or with the next counter
 *      shall be taken when its valid flag is set, its collective within
 *      ECU_SUP_COLL_MIN..ECU_SUP_COLL_MAX, its NR reference within ECU_NR_REF_MIN..ECU_NR_REF_MAX
 *      and its OEI training selection below ECU_TRAIN_BAD, and marked refused for its range
 *      otherwise; a repeated counter is not new data; a wrong CRC, length or counter jump shall mark
 *      it refused for its end-to-end check. A frame taken clears the mark and makes the lane's age
 *      0. Frames with another identifier are ignored.
 * @trace HLR-ECU-005
 */
static void lane_frame(ecu_t *u, azos_u8 l)
{
    const ecu_io_t *io = u->io;
    ecu_lane_t *ln = &u->lane[l];
    azos_u16 doc = (azos_u16)(ECU_DOC_SUP + (azos_u32)u->eng);
    count_up(&ln->age);
    if ((io->sup_count[l] != ln->seen) && (io->sup_id[l] == ecu_can_id(ECU_FCC_BASE, doc, l))) {
        ecu_e2e_t r = ecu_e2e_check(ecu_data_id(doc, l), io->sup[l], io->sup_dlc[l], ln->synced, ln->last_ctr);
        azos_u8 ctr = (azos_u8)((azos_u32)io->sup[l][ECU_E2E_CTR_BYTE] & ECU_NIBBLE_MASK);
        if ((r == ECU_E2E_OK) || (r == ECU_E2E_INITIAL)) {
            ecu_sup_frame_t f;
            azos_u8 train;
            ecu_sup_decode(io->sup[l], &f);
            train = (azos_u8)((azos_u32)f.sel & ECU_SEL_TRAIN_MASK);
            ln->synced = true;
            ln->last_ctr = ctr;
            if (((f.flags & (azos_u8)ECU_SUP_F_VALID) != 0u) && (f.coll >= ECU_SUP_COLL_MIN) &&
                (f.coll <= ECU_SUP_COLL_MAX) && (f.nr_ref >= ECU_NR_REF_MIN) && (f.nr_ref <= ECU_NR_REF_MAX) &&
                (train < (azos_u8)ECU_TRAIN_BAD)) {
                ln->age = 0u;
                ln->flags = f.flags;
                ln->coll = f.coll;
                ln->nr_ref = f.nr_ref;
                ln->train = train;
                ln->refused = (azos_u8)ECU_REFUSED_NONE;
            } else {
                ln->refused = (azos_u8)ECU_REFUSED_RANGE;
            }
        } else if (r == ECU_E2E_REPEATED) {
            /* not new data */
        } else {
            if (r == ECU_E2E_BAD_SEQ) {
                ln->last_ctr = ctr;
            }
            ln->refused = (azos_u8)ECU_REFUSED_E2E;
        }
    }
    ln->seen = io->sup_count[l];
}

/**
 * @brief The lanes' supervision: selection, mode and references.
 *
 * @llr LLR-ECU-SUP-002 A lane shall be fresh while a frame has been taken and its age is below
 *      ECU_SUP_STALE_FRAMES. From the fresh lanes, supervision shall take the median (three), the
 *      mean (two) or the one value of the collective and of the NR reference, each flag (ground,
 *      idle request, start inhibit) when at least half of them set it, and the OEI training
 *      selection when all of them send the same, ECU_TRAIN_NONE otherwise. ECU_FLT_SUP_E2E shall be
 *      reported while the last new frame of a lane was refused for its end-to-end check, and
 *      ECU_FLT_SUP_RANGE while one was refused for its range, each with the lanes concerned (bit l)
 *      as detail.
 * @llr LLR-ECU-SUP-003 The channel shall start AUTONOMOUS. SUPERVISED shall change to AUTONOMOUS
 *      when no lane has been fresh for ECU_LANES_LOST_FRAMES, recording ECU_FLT_LANES_LOST;
 *      AUTONOMOUS shall change to SUPERVISED when a lane has been fresh for ECU_LANES_BACK_FRAMES
 *      in a row, clearing that record.
 * @llr LLR-ECU-SUP-004 The references used shall be: SUPERVISED with a fresh lane, those of
 *      LLR-ECU-SUP-002; SUPERVISED without one, the last ones held; AUTONOMOUS, the collective from the own
 *      lever (the partner's when the own is not usable, held when neither is), the NR reference
 *      ECU_NR_REF_AUTO, ground from the own weight-on-wheels contact, no idle request, no start
 *      inhibit, no OEI training.
 * @trace HLR-ECU-005, HLR-ECU-006, HLR-ECU-019
 */
static void supervision(ecu_t *u)
{
    azos_f32 coll[ECU_LANES];
    azos_f32 ref[ECU_LANES];
    azos_u32 gnd = 0u;
    azos_u32 idle = 0u;
    azos_u32 inh = 0u;
    azos_u32 n = 0u;
    azos_u8 train = (azos_u8)ECU_TRAIN_NONE;
    azos_bool train_same = true;
    azos_u32 bad_e2e = 0u;
    azos_u32 bad_range = 0u;
    azos_u8 l;
    u->heard = 0u;
    for (l = 0u; l < (azos_u8)ECU_LANES; l++) {
        const ecu_lane_t *ln = &u->lane[l];
        lane_frame(u, l);
        bad_e2e |= (ln->refused == (azos_u8)ECU_REFUSED_E2E) ? (1u << l) : 0u;
        bad_range |= (ln->refused == (azos_u8)ECU_REFUSED_RANGE) ? (1u << l) : 0u;
        if (ln->synced && ((azos_u32)ln->age < ECU_SUP_STALE_FRAMES)) {
            u->heard = (azos_u8)((azos_u32)u->heard | (1u << l));
            coll[n] = ln->coll;
            ref[n] = ln->nr_ref;
            gnd += ((ln->flags & (azos_u8)ECU_SUP_F_GROUND) != 0u) ? 1u : 0u;
            idle += ((ln->flags & (azos_u8)ECU_SUP_F_IDLE) != 0u) ? 1u : 0u;
            inh += ((ln->flags & (azos_u8)ECU_SUP_F_INHIBIT) != 0u) ? 1u : 0u;
            if (n == 0u) {
                train = ln->train;
            } else if (ln->train != train) {
                train_same = false;
            } else {
                /* same selection */
            }
            n++;
        }
    }
    ECU_FAULT(u, ECU_FLT_SUP_E2E, bad_e2e != 0u, bad_e2e);
    ECU_FAULT(u, ECU_FLT_SUP_RANGE, bad_range != 0u, bad_range);
    if (n > 0u) {
        u->lost_count = 0u;
        count_up(&u->back_count);
    } else {
        u->back_count = 0u;
        count_up(&u->lost_count);
    }
    if ((u->mode == (azos_u8)ECU_MODE_SUPERVISED) && ((azos_u32)u->lost_count >= ECU_LANES_LOST_FRAMES)) {
        u->mode = (azos_u8)ECU_MODE_AUTONOMOUS;
        ECU_FAULT(u, ECU_FLT_LANES_LOST, true, u->lost_count);
    } else if ((u->mode == (azos_u8)ECU_MODE_AUTONOMOUS) && ((azos_u32)u->back_count >= ECU_LANES_BACK_FRAMES)) {
        u->mode = (azos_u8)ECU_MODE_SUPERVISED;
        ECU_FAULT(u, ECU_FLT_LANES_LOST, false, 0u);
    } else {
        /* mode kept */
    }
    if (u->mode == (azos_u8)ECU_MODE_AUTONOMOUS) {
        if (u->use[ECU_S_LEVER]) {
            u->coll = ecu_clamp(u->val[ECU_S_LEVER], 0.0f, 1.0f);
        }
        u->nr_ref = ECU_NR_REF_AUTO;
        u->ground = u->wow;
        u->idle_req = false;
        u->inhibit = false;
        u->train = (azos_u8)ECU_TRAIN_NONE;
    } else if (n > 0u) {
        if (n == ECU_LANES) {
            u->coll = ecu_median3(coll[0], coll[1], coll[ECU_LANES - 1u]);
            u->nr_ref = ecu_median3(ref[0], ref[1], ref[ECU_LANES - 1u]);
        } else if (n > 1u) {
            u->coll = (coll[0] + coll[1]) * ECU_HALF;
            u->nr_ref = (ref[0] + ref[1]) * ECU_HALF;
        } else {
            u->coll = coll[0];
            u->nr_ref = ref[0];
        }
        u->ground = (gnd * ECU_MAJORITY) >= n;
        u->idle_req = (idle * ECU_MAJORITY) >= n;
        u->inhibit = (inh * ECU_MAJORITY) >= n;
        u->train = train_same ? train : (azos_u8)ECU_TRAIN_NONE;
    } else {
        /* references held through the persistence */
    }
}

/**
 * @brief Values used this frame.
 *
 * @llr LLR-ECU-SNS-002 For each sensor, values shall use the own reading when it is usable, the
 *      partner's reading from a fresh cross-channel frame when that is usable, and otherwise keep
 *      the last value and mark it not usable.
 * @trace HLR-ECU-012
 */
static void values(ecu_t *u)
{
    azos_u32 s;
    for (s = 0u; s < (azos_u32)ECU_SENS; s++) {
        if (u->sens[s].ok) {
            u->val[s] = u->sens[s].v;
            u->use[s] = true;
        } else if (u->xch_ok && u->px.sens_ok[s]) {
            u->val[s] = u->px.sens[s];
            u->use[s] = true;
        } else {
            u->use[s] = false;
        }
    }
}

/**
 * @brief Health of the channel, and what it drives.
 *
 * @llr LLR-ECU-CHN-001 The channel shall be healthy when it is in RUN (self-test passed), has a
 *      usable N1 and N2 (LLR-ECU-SNS-002) and no coil drive fault; it shall drive the coil and the
 *      engine discretes only when healthy and the selection discrete has it in control. A channel
 *      that is in RUN and not healthy shall record ECU_FLT_UNHEALTHY with the causes (1 N1, 2 N2,
 *      4 drive), cleared when healthy again. A channel that comes into control after its first
 *      frame in RUN not in control shall record ECU_FLT_CHANGEOVER with the engine state.
 * @trace HLR-ECU-012, HLR-ECU-013
 */
static void health(ecu_t *u)
{
    azos_u32 din = (azos_u32)u->io->din;
    azos_bool run = (u->state == (azos_u8)ECU_ST_RUN);
    azos_u32 why = 0u;
    why |= u->use[ECU_S_N1] ? 0u : ECU_WHY_RANGE;
    why |= u->use[ECU_S_N2] ? 0u : ECU_WHY_STALE;
    why |= u->drive_fail ? ECU_WHY_WIRE : 0u;
    u->healthy = run && !u->kat_fail && (why == 0u);
    if (run) {
        ECU_FAULT(u, ECU_FLT_UNHEALTHY, !u->healthy, why);
    }
    u->selected_prev = u->selected;
    u->selected = (din & ECU_DIN_SELECTED) != 0u;
    u->partner_ok = (din & ECU_DIN_PARTNER_OK) != 0u;
    u->driving = u->healthy && u->selected;
    if (u->driving && !u->selected_prev && u->stby_seen) {
        ECU_FAULT(u, ECU_FLT_CHANGEOVER, true, u->e.state);
    }
    if (run && !u->selected) {
        u->stby_seen = true;
    }
}

/**
 * @brief Coil drive monitor.
 *
 * @llr LLR-ECU-CHN-002 While the channel drove its coil in the last frame, the current read back
 *      differing from the demand of that frame by more than ECU_DRIVE_TOL for ECU_DRIVE_FRAMES in a
 *      row shall latch the coil drive fault and record ECU_FLT_DRIVE.
 * @trace HLR-ECU-012
 */
static void drive_monitor(ecu_t *u)
{
    const ecu_io_t *io = u->io;
    azos_bool drove = ((azos_u32)io->dout & ECU_DOUT_DRIVE) != 0u;
    azos_f32 d = io->coil_fb - io->coil;
    if (drove && ((d > ECU_DRIVE_TOL) || (d < -ECU_DRIVE_TOL))) {
        count_up(&u->drive_count);
    } else {
        u->drive_count = 0u;
    }
    if ((azos_u32)u->drive_count >= ECU_DRIVE_FRAMES) {
        u->drive_fail = true;
        ECU_FAULT(u, ECU_FLT_DRIVE, true, u->drive_count);
    }
}

/**
 * @brief Fault word of status 2.
 *
 * @llr LLR-ECU-STS-001 fault_word shall set, per docs/icd/engine-bus.md section 1.4, the bit of
 *      each own sensor not usable, both switch contacts closed, the cross-channel and cross-engine
 *      links not fresh, AUTONOMOUS, the coil drive fault, the self-test failed and the partner not
 *      healthy.
 * @trace HLR-ECU-015
 */
static azos_u16 fault_word(const ecu_t *u)
{
    azos_u32 w = 0u;
    azos_u32 s;
    for (s = 0u; s < (azos_u32)ECU_SENS; s++) {
        w |= u->sens[s].ok ? 0u : (azos_u32)k_fw_sens[s];
    }
    w |= (u->sw_both != 0u) ? ECU_FW_SW : 0u;
    w |= u->xch_ok ? 0u : ECU_FW_XCH;
    w |= u->xeng_ok ? 0u : ECU_FW_XENG;
    w |= (u->mode == (azos_u8)ECU_MODE_AUTONOMOUS) ? ECU_FW_LANES : 0u;
    w |= u->drive_fail ? ECU_FW_DRIVE : 0u;
    w |= (u->kat_fail || (u->state == (azos_u8)ECU_ST_FAILED)) ? ECU_FW_BIT : 0u;
    w |= u->partner_ok ? 0u : ECU_FW_PARTNER;
    return (azos_u16)w;
}

/**
 * @brief Status messages to the lanes.
 *
 * @llr LLR-ECU-STS-002 Every ECU_STS1_FRAMES frames status shall write status 1 for each lane's bus
 *      and every ECU_STS2_FRAMES frames status 2, per docs/icd/engine-bus.md section 1.2, each
 *      protected (LLR-ECU-LNK-006) with the data ID of its DOC (ECU_DOC_STS1 or ECU_DOC_STS2 + 2 x
 *      engine + channel) and the lane, with its own alive counter per lane, and count the payloads
 *      written. Status 2 shall carry whether the reversion test has passed since power-up and
 *      whether it failed, and its information word whether the transfer valve reports the
 *      reversion and whether the test runs.
 * @trace HLR-ECU-015, HLR-ECU-016, HLR-ECU-017
 */
static void status(ecu_t *u)
{
    ecu_io_t *io = u->io;
    const ecu_eng_t *e = &u->e;
    azos_u32 inst = (ECU_CHANNELS * (azos_u32)u->eng) + (azos_u32)u->chan;
    azos_bool valid = (u->state == (azos_u8)ECU_ST_RUN);
    azos_u8 l;
    if ((u->frame % ECU_STS1_FRAMES) == 0u) {
        azos_u32 fl = valid ? ECU_STS_F_VALID : 0u;
        azos_u32 word = ((azos_u32)e->state & ECU_NIBBLE_MASK) |
                        (((azos_u32)e->abort_reason & ECU_NIBBLE_MASK) << ECU_SW_ABORT_SHIFT) |
                        ((((e->relights > (azos_u8)ECU_NIBBLE_MASK) ? ECU_NIBBLE_MASK : (azos_u32)e->relights))
                         << ECU_SW_RELIGHT_SHIFT);
        fl |= u->driving ? ECU_STS_F_CONTROL : 0u;
        fl |= u->healthy ? ECU_STS_F_HEALTHY : 0u;
        fl |= (u->mode == (azos_u8)ECU_MODE_AUTONOMOUS) ? ECU_STS_F_AUTO : 0u;
        word |= ((e->state == (azos_u8)ECU_ENG_OEI) && (u->train == (azos_u8)ECU_TRAIN_NONE)) ? ECU_SW_OEI : 0u;
        word |= e->failed_latched ? ECU_SW_FAILED : 0u;
        word |= e->osp_trip ? ECU_SW_OSP : 0u;
        word |= u->inhibit ? ECU_SW_INHIBIT : 0u;
        for (l = 0u; l < (azos_u8)ECU_LANES; l++) {
            azos_u8 *p = io->sts[ECU_STS1][l];
            ecu_wr_t w;
            w.b = p;
            w.n = ECU_E2E_DATA_BYTE;
            p[ECU_E2E_CRC_BYTE] = 0u;
            p[ECU_E2E_CTR_BYTE] = (azos_u8)fl;
            ecu_put_u16(&w, (azos_u16)word);
            ecu_put_u16(&w, ecu_code_u(e->wf, ECU_SCALE_FRAC));
            ecu_put_u16(&w, ecu_code_u(e->nr_ref, ECU_SCALE_PCT));
            ecu_e2e_protect(ecu_data_id((azos_u16)(ECU_DOC_STS1 + inst), l), &u->sts_ctr[ECU_STS1][l], p);
        }
        io->sts_count[ECU_STS1]++;
    }
    if ((u->frame % ECU_STS2_FRAMES) == 0u) {
        azos_u32 fl = valid ? ECU_STS_F_VALID : 0u;
        azos_u32 info = (azos_u32)u->heard | ((azos_u32)u->sw << ECU_INFO_SW_SHIFT);
        azos_f32 margin = ECU_TQ_MARGIN_NONE;
        if (ecu_delivering(e->state) && u->use[ECU_S_TQ]) {
            azos_bool oei = (e->state == (azos_u8)ECU_ENG_OEI) && (u->train == (azos_u8)ECU_TRAIN_NONE);
            margin = (oei ? ECU_OEI_TQ_MAX : ECU_AEO_TQ_MAX) - u->val[ECU_S_TQ];
        }
        fl |= e->limiting ? ECU_STS_F_LIMIT : 0u;
        fl |= u->rev.passed ? ECU_STS_F_REV_PASS : 0u;
        fl |= u->rev.failed ? ECU_STS_F_REV_FAIL : 0u;
        info |= u->ground ? ECU_INFO_GROUND : 0u;
        info |= (azos_u32)u->train << ECU_INFO_TRAIN_SHIFT;
        info |= u->xch_ok ? ECU_INFO_XCH : 0u;
        info |= u->xeng_ok ? ECU_INFO_XENG : 0u;
        info |= (((azos_u32)io->dout & ECU_DOUT_CAUTION) != 0u) ? ECU_INFO_CAUTION : 0u;
        info |= (((azos_u32)io->din & ECU_DIN_REV) != 0u) ? ECU_INFO_REV : 0u;
        info |= (u->rev.phase != (azos_u8)ECU_REV_WAIT) ? ECU_INFO_TEST : 0u;
        for (l = 0u; l < (azos_u8)ECU_LANES; l++) {
            azos_u8 *p = io->sts[ECU_STS2][l];
            ecu_wr_t w;
            w.b = p;
            w.n = ECU_E2E_DATA_BYTE;
            p[ECU_E2E_CRC_BYTE] = 0u;
            p[ECU_E2E_CTR_BYTE] = (azos_u8)fl;
            ecu_put_u16(&w, u->faults);
            ecu_put_u16(&w, (azos_u16)info);
            ecu_put_u16(&w, ecu_code_s(margin, ECU_SCALE_PCT));
            ecu_e2e_protect(ecu_data_id((azos_u16)(ECU_DOC_STS2 + inst), l), &u->sts_ctr[ECU_STS2][l], p);
        }
        io->sts_count[ECU_STS2]++;
    }
}

/**
 * @brief Link frames to the partner and the other unit.
 *
 * @llr LLR-ECU-OUT-001 link_out shall write, every frame, the cross-channel frame (in control,
 *      healthy, AUTONOMOUS, governor on, OEI, failure latched; the engine state, abort reason,
 *      relights, fuel demand, governor integrator, governor reference, the own readings and
 *      whether each is usable, the start timer in seconds, and the reversion byte: test passed,
 *      failed, running, due, and the skipped starts) and the cross-engine frame (in control,
 *      delivering power, N1 and torque usable; the engine state, N1, torque, N2 and the engine
 *      number), each with the next sequence number, and count them.
 * @trace HLR-ECU-010, HLR-ECU-014
 */
static void link_out(ecu_t *u)
{
    ecu_io_t *io = u->io;
    const ecu_eng_t *e = &u->e;
    ecu_xch_t x;
    ecu_xeng_t o;
    azos_u32 fl = 0u;
    azos_u32 s;
    azos_u32 st = (azos_u32)e->start_timer / ECU_FRAMES_PER_S;
    u->seq++;
    fl |= u->driving ? ECU_XCH_F_CONTROL : 0u;
    fl |= u->healthy ? ECU_XCH_F_HEALTHY : 0u;
    fl |= (u->mode == (azos_u8)ECU_MODE_AUTONOMOUS) ? ECU_XCH_F_AUTO : 0u;
    fl |= e->gov_on ? ECU_XCH_F_GOV : 0u;
    fl |= (e->state == (azos_u8)ECU_ENG_OEI) ? ECU_XCH_F_OEI : 0u;
    fl |= e->failed_latched ? ECU_XCH_F_FAILED : 0u;
    x.seq = u->seq;
    x.flags = (azos_u8)fl;
    x.state = e->state;
    x.abort_reason = e->abort_reason;
    x.relights = (e->relights > (azos_u8)ECU_NIBBLE_MASK) ? (azos_u8)ECU_NIBBLE_MASK : e->relights;
    x.wf = e->wf;
    x.gov_int = e->gov_int;
    x.nr_ref = e->nr_ref;
    for (s = 0u; s < (azos_u32)ECU_SENS; s++) {
        x.sens[s] = u->sens[s].v;
        x.sens_ok[s] = u->sens[s].ok;
    }
    x.start_s = (azos_u8)((st > AZOS_U8_MAX) ? AZOS_U8_MAX : st);
    x.rev = (azos_u8)((u->rev.passed ? ECU_XCH_REV_PASS : 0u) | (u->rev.failed ? ECU_XCH_REV_FAIL : 0u) |
                      ((u->rev.phase != (azos_u8)ECU_REV_WAIT) ? ECU_XCH_REV_RUN : 0u) |
                      (u->rev.due ? ECU_XCH_REV_DUE : 0u) | ((azos_u32)u->rev.skipped << ECU_XCH_REV_SKIP_SHIFT));
    ecu_xch_encode(&x, io->xch_tx);
    io->xch_tx_count++;
    fl = u->driving ? ECU_XENG_F_CONTROL : 0u;
    fl |= ecu_delivering(e->state) ? ECU_XENG_F_DELIVER : 0u;
    fl |= (u->use[ECU_S_N1] && u->use[ECU_S_TQ]) ? ECU_XENG_F_DATA : 0u;
    o.seq = u->seq;
    o.flags = (azos_u8)fl;
    o.state = e->state;
    o.n1 = u->val[ECU_S_N1];
    o.tq = u->val[ECU_S_TQ];
    o.n2 = u->val[ECU_S_N2];
    o.eng = u->eng;
    ecu_xeng_encode(&o, io->xeng_tx);
    io->xeng_tx_count++;
}

/**
 * @brief Outputs of the frame.
 *
 * @llr LLR-ECU-OUT-002 outputs shall set the coil demand to the fuel demand; the shut-off valve,
 *      starter and igniter outputs (as the engine control commands them) only while the channel is
 *      in control; the DRIVE output while it is in control, except while the reversion test has the
 *      coil current removed; the TEST output while it is in control and the reversion test runs;
 *      the HEALTHY output while healthy; the caution output while the channel is in RUN and its
 *      partner has not been healthy for ECU_CAUTION_FRAMES (recording ECU_FLT_PARTNER) or while
 *      the reversion test has failed; then the fault word, the status messages and the link frames.
 * @trace HLR-ECU-013, HLR-ECU-015, HLR-ECU-017, HLR-ECU-018, HLR-ECU-020
 */
static void outputs(ecu_t *u)
{
    ecu_io_t *io = u->io;
    const ecu_eng_t *e = &u->e;
    azos_u32 d = 0u;
    if (u->partner_ok || (u->state != (azos_u8)ECU_ST_RUN)) {
        u->partner_count = 0u;
    } else {
        count_up(&u->partner_count);
    }
    ECU_FAULT(u, ECU_FLT_PARTNER, (azos_u32)u->partner_count >= ECU_CAUTION_FRAMES, u->partner_count);
    io->coil = e->wf;
    if (u->driving) {
        d |= (u->rev.phase != (azos_u8)ECU_REV_OPEN) ? ECU_DOUT_DRIVE : 0u;
        d |= (u->rev.phase != (azos_u8)ECU_REV_WAIT) ? ECU_DOUT_TEST : 0u;
        d |= e->valve ? ECU_DOUT_VALVE : 0u;
        d |= e->starter ? ECU_DOUT_STARTER : 0u;
        d |= e->ign ? ECU_DOUT_IGN : 0u;
    }
    d |= u->healthy ? ECU_DOUT_HEALTHY : 0u;
    d |= (((azos_u32)u->partner_count >= ECU_CAUTION_FRAMES) || u->rev.failed) ? ECU_DOUT_CAUTION : 0u;
    io->dout = (azos_u8)d;
    u->faults = fault_word(u);
    status(u);
    link_out(u);
}

/**
 * @brief Reversion test state of the channel in standby.
 *
 * @llr LLR-ECU-REV-008 The channel in standby shall run no reversion test and take from its
 *      partner's frame whether the test has passed, has failed and is due, and the count of
 *      skipped starts; a start already taken to FLY on the ground with the test due is taken as
 *      counted.
 * @trace HLR-ECU-017, HLR-ECU-021
 */
static void rev_follow(ecu_t *u)
{
    ecu_rev_t *r = &u->rev;
    azos_u32 b = (azos_u32)u->px.rev;
    r->phase = (azos_u8)ECU_REV_WAIT;
    r->timer = 0u;
    r->passed = (b & ECU_XCH_REV_PASS) != 0u;
    r->failed = (b & ECU_XCH_REV_FAIL) != 0u;
    r->due = (b & ECU_XCH_REV_DUE) != 0u;
    r->skipped = (azos_u8)((b >> ECU_XCH_REV_SKIP_SHIFT) & ECU_NIBBLE_MASK);
    r->prev_state = u->e.state;
    r->noted = r->due && ecu_delivering(u->e.state) && u->ground;
}

/**
 * @brief Start the channel.
 *
 * @llr LLR-ECU-INI-001 ecu_init shall clear the channel's data, keep the device registers, start in
 *      PBIT and AUTONOMOUS with the engine OFF, the reversion test due, the NR reference ECU_NR_REF_AUTO, take the engine
 *      number and the channel letter from the pin-programming discretes, take the frame counts of
 *      the link and supervision registers as already seen, and drive no output.
 * @trace HLR-ECU-002, HLR-ECU-003, HLR-ECU-006
 */
void ecu_init(ecu_t *u, ecu_io_t *io)
{
    azos_u8 *p = (azos_u8 *)u;
    azos_u32 i;
    azos_u8 l;
    for (i = 0u; i < (azos_u32)sizeof(*u); i++) {
        p[i] = 0u;
    }
    u->io = io;
    u->state = (azos_u8)ECU_ST_PBIT;
    u->mode = (azos_u8)ECU_MODE_AUTONOMOUS;
    u->nr_ref = ECU_NR_REF_AUTO;
    u->e.state = (azos_u8)ECU_ENG_OFF;
    u->rev.due = true;
    u->eng = (((azos_u32)io->din & ECU_DIN_ENG2) != 0u) ? 1u : 0u;
    u->chan = (((azos_u32)io->din & ECU_DIN_CHB) != 0u) ? 1u : 0u;
    u->xch_seen = io->xch_count;
    u->xeng_seen = io->xeng_count;
    u->xch_age = AZOS_U16_MAX;
    u->xeng_age = AZOS_U16_MAX;
    for (l = 0u; l < (azos_u8)ECU_LANES; l++) {
        u->lane[l].seen = io->sup_count[l];
        u->lane[l].age = AZOS_U16_MAX;
    }
    for (i = 0u; i < (azos_u32)ECU_SENS; i++) {
        u->sens[i].rx = io->sens_rx[i];
    }
    io->dout = 0u;
    io->coil = 0.0f;
}

/**
 * @brief One frame of the channel.
 *
 * @llr LLR-ECU-STP-001 ecu_step shall count the frame and toggle the watchdog output, run the
 *      self-test, read the sensors, the switches, the links and the lanes' supervision, set the
 *      values used, monitor the coil drive, decide the health and what the channel drives, then,
 *      in RUN only: in control, run the engine control and the reversion test (LLR-ECU-REV-004);
 *      in standby with a fresh frame of the partner in control, track it (LLR-ECU-CTL-028) and
 *      take its reversion test state (LLR-ECU-REV-008); otherwise run the engine control on its
 *      own inputs with no reversion test running. Last it shall write the outputs.
 * @trace HLR-ECU-002, HLR-ECU-013, HLR-ECU-014, HLR-ECU-017
 */
void ecu_step(ecu_t *u)
{
    if ((u != NULL) && (u->io != NULL)) {
        azos_bool partner_ctl;
        u->frame++;
        u->io->wdg = (azos_u8)((azos_u32)u->io->wdg ^ 1u);
        selftest(u);
        sensors(u);
        switches(u);
        links(u);
        values(u);
        supervision(u);
        drive_monitor(u);
        health(u);
        partner_ctl = u->xch_ok && ((u->px.flags & (azos_u8)ECU_XCH_F_CONTROL) != 0u);
        if (u->state != (azos_u8)ECU_ST_RUN) {
            /* self-test or failed: no engine control */
        } else if (u->driving) {
            ecu_control(u);
            ecu_rev_test(u);
        } else if (partner_ctl) {
            ecu_track(u);
            rev_follow(u);
        } else {
            ecu_control(u);
            u->rev.phase = (azos_u8)ECU_REV_WAIT;
            u->rev.timer = 0u;
        }
        outputs(u);
    }
}
