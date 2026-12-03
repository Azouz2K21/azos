/**
 * @file fcs_act.c
 * @brief Actuator management in partition P0: commands to the lane's MCE channels, status
 *        acceptance, cross-lane channel data, force-fight equalisation and monitoring.
 *
 * Every actuator has one Motor Control Electronics (MCE) channel per lane; the channels of an
 * actuator drive one valve spool or motor shaft together, so they must agree. Each lane commands
 * only its own channel and sees the others through the CCDL. Serialised data are written and read
 * byte by byte, little-endian. Parameters: fcs_act_params.h; design: docs/design/actuators-mce.md.
 */
#include "azos/azos.h"
#include "fcs_act.h"
#include "fcs_act_params.h"
#include "fcs_util.h"

/**
 * @brief Write a 16-bit value, little-endian.
 *
 * @llr LLR-FCS-ACT-001 put_u16 shall write the low byte of the value, then the high byte.
 * @trace HLR-FCS-173, HLR-FCS-184
 */
static void put_u16(azos_u8 *b, azos_u16 v)
{
    azos_store_le16(b, v);
}

/**
 * @brief Read a 16-bit value, little-endian.
 *
 * @llr LLR-FCS-ACT-002 get_u16 shall return the first byte plus 256 times the second byte.
 * @trace HLR-FCS-173, HLR-FCS-184
 */
static azos_u16 get_u16(const azos_u8 *b)
{
    return azos_load_le16(b);
}

/**
 * @brief Write a value as a signed 16-bit integer of value times scale.
 *
 * @llr LLR-FCS-ACT-005 put_i16 shall write value times scale, limited to -32767..32767 and
 *      truncated toward zero, as a two's-complement 16-bit integer, little-endian.
 * @trace HLR-FCS-173, HLR-FCS-184
 */
static void put_i16(azos_u8 *b, azos_f32 v, azos_f32 scale)
{
    azos_f32 x = fcs_clamp(v * scale, FCS_ACT_I16_MIN, FCS_ACT_I16_MAX);
    azos_s16 q = fcs_finite(x) ? (azos_s16)x : (azos_s16)0;
    put_u16(b, (azos_u16)q);
}

/**
 * @brief Read a signed 16-bit integer divided by scale.
 *
 * @llr LLR-FCS-ACT-006 get_i16 shall return the two's-complement 16-bit integer divided by
 *      scale.
 * @trace HLR-FCS-173, HLR-FCS-184
 */
static azos_f32 get_i16(const azos_u8 *b, azos_f32 scale)
{
    azos_s16 q = (azos_s16)get_u16(b);
    return (azos_f32)q / scale;
}

/**
 * @brief Saturating increment of a frame counter.
 *
 * @llr LLR-FCS-ACT-009 inc_sat shall return the counter plus one, not above FCS_ACT_COUNT_MAX.
 * @trace HLR-FCS-171, HLR-FCS-175, HLR-FCS-178
 */
static azos_u8 inc_sat(azos_u8 n)
{
    return (n < FCS_ACT_COUNT_MAX) ? (azos_u8)(n + 1u) : n;
}

/**
 * @brief Write one channel record.
 *
 * @llr LLR-FCS-ACT-010 put_rec shall write state, flags, link bits, discretes (the monitor bits
 *      HAL_MCE_DISC_MON_OK and HAL_MCE_DISC_MON_TRIP among them), the BIT word (2 bytes) and the
 *      current in mA (signed, 2 bytes) in 8 bytes.
 * @trace HLR-FCS-173, HLR-FCS-184, HLR-FCS-332
 */
static void put_rec(azos_u8 *b, const fcs_act_chan_t *c)
{
    b[FCS_ACT_REC_STATE] = c->state;
    b[FCS_ACT_REC_FLAGS] = c->flags;
    b[FCS_ACT_REC_XALIVE] = c->xalive;
    b[FCS_ACT_REC_DISC] = c->disc;
    put_u16(&b[FCS_ACT_REC_BIT], c->bit);
    put_i16(&b[FCS_ACT_REC_CURRENT], c->current, FCS_ACT_MA_PER_A);
}

/**
 * @brief Read one channel record.
 *
 * @llr LLR-FCS-ACT-011 get_rec shall read the fields written by put_rec.
 * @trace HLR-FCS-173, HLR-FCS-184
 */
static void get_rec(const azos_u8 *b, fcs_act_chan_t *c)
{
    c->state = b[FCS_ACT_REC_STATE];
    c->flags = b[FCS_ACT_REC_FLAGS];
    c->xalive = b[FCS_ACT_REC_XALIVE];
    c->disc = b[FCS_ACT_REC_DISC];
    c->bit = get_u16(&b[FCS_ACT_REC_BIT]);
    c->current = get_i16(&b[FCS_ACT_REC_CURRENT], FCS_ACT_MA_PER_A);
}

/**
 * @brief Cause of a lost own channel from the other lanes' channels of the same actuator.
 *
 * @llr LLR-FCS-ACT-012 classify_lost shall return FCS_ACTF_BUS when a fresh record of another
 *      lane's channel of the actuator, in a valid MCE state, has the link bit of this lane set;
 *      otherwise FCS_ACTF_HALT when such a record has it clear; otherwise FCS_ACTF_LOST.
 * @trace HLR-FCS-172
 */
static azos_u8 classify_lost(azos_u8 lane, azos_u8 a, const ccdl_cmd_msg_t rx[HAL_LANES],
                             const azos_bool fresh[HAL_LANES])
{
    azos_bool alive = false;
    azos_bool dead = false;
    azos_u8 j;
    for (j = 0u; j < HAL_LANES; j++) {
        if ((j != lane) && fresh[j]) {
            const azos_u8 *r = &rx[j].act[(azos_u32)a * FCS_ACT_REC_BYTES];
            if ((r[FCS_ACT_REC_STATE] >= FCS_CH_TEST) && (r[FCS_ACT_REC_STATE] <= FCS_CH_FAILED)) {
                if ((r[FCS_ACT_REC_XALIVE] & (azos_u8)(1u << lane)) != 0u) {
                    alive = true;
                } else {
                    dead = true;
                }
            }
        }
    }
    return alive ? FCS_ACTF_BUS : (dead ? FCS_ACTF_HALT : FCS_ACTF_LOST);
}

/**
 * @brief Accept the own channels' statuses.
 *
 * @llr LLR-FCS-ACT-013 For each actuator, a status whose sequence number (status 2 frames the
 *      HAL accepted after their end-to-end check, hal/drivers/mce_icd.c) differs from the last
 *      one seen shall be accepted and clear the stale counter; no new status shall add one to the
 *      stale counter. The invalid counter shall be the HAL's count of status frames rejected in a
 *      row.
 * @llr LLR-FCS-ACT-014 The own channel shall be LOST with FCS_ACTF_INVALID after
 *      FCS_ACT_BAD_FRAMES consecutive rejected status frames; LOST with the cause from
 *      classify_lost when no status was accepted yet or none for FCS_ACT_STALE_FRAMES frames;
 *      otherwise in the MCE state of the last status (TEST, STANDBY, ENGAGED, FAILED) with its
 *      link bits, discretes, BIT word and current. The force-fight and disengage flags shall be
 *      kept.
 * @llr LLR-FCS-ACT-811 fcs_act_input shall also record, from the own channels whose status is
 *      fresh and intact: whether one is in backup mode (HAL_MCE_DISC_BACKUP), whether one hears
 *      the backup control unit (HAL_MCE_DISC_BK_LINK), and whether there is such a channel at all.
 * @llr LLR-FCS-ACT-812 A channel is known when its record is in an MCE state (TEST, STANDBY,
 *      ENGAGED or FAILED): the own channels from this frame's status, the other lanes' from their
 *      records of the frame before (NO_DATA without a fresh message, LLR-FCS-ACT-021). fcs_act_input
 *      shall record, as bit actuator x FCS_ACT_BK_ID + lane, every known channel that does not hear
 *      the backup control unit, and shall record that the backup is not heard (as when no own
 *      channel hears it) when an actuator has no known channel that hears it. A channel that is
 *      not known is neither recorded nor taken as hearing.
 * @trace HLR-FCS-171, HLR-FCS-172, HLR-HAL-062, HLR-FCS-279, HLR-FCS-280, HLR-FCS-450
 */
void fcs_act_input(fcs_act_p0_t *A, azos_u8 lane, const hal_act_fb_t *fb, const ccdl_cmd_msg_t rx[HAL_LANES],
                   const azos_bool fresh[HAL_LANES])
{
    azos_u8 a;
    if (lane >= HAL_LANES) {
        return;
    }
    A->backup = AZOS_FALSE;
    A->bk_link = AZOS_FALSE;
    A->bk_known = AZOS_FALSE;
    for (a = 0u; a < HAL_ACTS; a++) {
        const hal_mce_status_t *st = &fb->mce[a];
        fcs_act_chan_t *c = &A->ch[a][lane];
        azos_u8 keep = (azos_u8)(c->flags & (FCS_ACTF_FFIGHT | FCS_ACTF_DISENGAGE));
        if (st->seq != A->last_seq[a]) {
            A->last_seq[a] = st->seq;
            A->st[a] = *st;
            A->have[a] = true;
            A->stale[a] = 0u;
        } else {
            A->stale[a] = inc_sat(A->stale[a]);
        }
        A->bad[a] = st->rejects;
        if (A->bad[a] >= FCS_ACT_BAD_FRAMES) {
            c->state = FCS_CH_LOST;
            c->flags = (azos_u8)(keep | FCS_ACTF_INVALID);
        } else if (!A->have[a] || (A->stale[a] >= FCS_ACT_STALE_FRAMES)) {
            c->state = FCS_CH_LOST;
            c->flags = (azos_u8)(keep | classify_lost(lane, a, rx, fresh));
        } else {
            const hal_mce_status_t *s = &A->st[a];
            c->state = (s->state <= HAL_MCE_ST_FAILED) ? (azos_u8)(s->state + 1u) : FCS_CH_FAILED;
            c->flags = keep;
            c->xalive = s->xalive;
            c->disc = s->disc;
            c->bit = (azos_u16)(s->bit & AZOS_U16_MAX);
            c->current = fcs_finite(s->current) ? s->current : 0.0f;
            A->bk_known = AZOS_TRUE;
            A->backup = A->backup || ((s->disc & HAL_MCE_DISC_BACKUP) != 0u);
            A->bk_link = A->bk_link || ((s->disc & HAL_MCE_DISC_BK_LINK) != 0u);
        }
    }
    A->bk_deaf = 0u;
    for (a = 0u; a < HAL_ACTS; a++) {
        azos_bool hears = AZOS_FALSE;
        azos_u8 j;
        for (j = 0u; j < HAL_LANES; j++) {
            const fcs_act_chan_t *c = &A->ch[a][j];
            azos_bool known = (c->state >= FCS_CH_TEST) && (c->state <= FCS_CH_FAILED);
            if (known && ((c->disc & HAL_MCE_DISC_BK_LINK) != 0u)) {
                hears = AZOS_TRUE;
            } else if (known) {
                A->bk_deaf = (azos_u16)(A->bk_deaf | (azos_u16)(1u << ((a * FCS_ACT_BK_ID) + j)));
            } else {
                /* not known: neither deaf nor hearing */
            }
        }
        if (!hears) {
            A->bk_link = AZOS_FALSE; /* the backup cannot reach this actuator, as far as this lane knows */
        }
    }
}

/**
 * @brief Own channel records for the CCDL.
 *
 * @llr LLR-FCS-ACT-015 fcs_act_pack_ccdl shall write the record (put_rec) of the own channel of
 *      each actuator, in actuator order.
 * @trace HLR-FCS-173
 */
void fcs_act_pack_ccdl(const fcs_act_p0_t *A, azos_u8 lane, azos_u8 out[FCS_ACT_CCDL_BYTES])
{
    azos_u8 a;
    for (a = 0u; a < HAL_ACTS; a++) {
        if (lane < HAL_LANES) {
            put_rec(&out[(azos_u32)a * FCS_ACT_REC_BYTES], &A->ch[a][lane]);
        }
    }
}

/**
 * @brief Equalisation and force-fight monitor of the own channel of one actuator.
 *
 * @llr LLR-FCS-ACT-016 The force-fight level of an actuator shall be half the spread of the
 *      currents of its engaged channels in percent of the rated current (DDV 2 A, EMA 12 A),
 *      0 with fewer than two engaged, and at most 255.
 * @llr LLR-FCS-ACT-017 With the own channel and at least one other engaged and no rigging, the
 *      equalisation offset shall change each frame by minus the gain (FCS_ACT_EQ_GAIN_DDV or
 *      _EMA) times the own current minus the median (mean of two) of the engaged channels'
 *      currents times the frame time, limited to FCS_ACT_EQ_LIMIT; with the own channel not
 *      engaged it shall be 0.
 * @llr LLR-FCS-ACT-018 When the own current differs from that median by more than
 *      FCS_ACT_FF_LIMIT times the rated current for FCS_ACT_FF_FRAMES frames, the own channel
 *      shall be commanded off and flagged FCS_ACTF_FFIGHT and FCS_ACTF_DISENGAGE.
 * @trace HLR-FCS-174, HLR-FCS-175
 */
static void force_fight(fcs_act_p0_t *A, azos_u8 lane, azos_u8 a, azos_bool rig)
{
    fcs_act_chan_t *own = &A->ch[a][lane];
    fcs_act_unit_t *u = &A->unit[a];
    azos_bool ema = (a == (azos_u8)HAL_ACT_TAIL);
    azos_f32 rated = ema ? FCS_ACT_RATED_EMA_A : FCS_ACT_RATED_DDV_A;
    azos_f32 cur[HAL_LANES] = { 0.0f, 0.0f, 0.0f };
    azos_f32 lo = 0.0f;
    azos_f32 hi = 0.0f;
    azos_u8 n = 0u;
    azos_u8 k;
    for (k = 0u; k < HAL_LANES; k++) {
        if (A->ch[a][k].state == FCS_CH_ENGAGED) {
            azos_f32 i = A->ch[a][k].current;
            lo = (n == 0u) ? i : ((i < lo) ? i : lo);
            hi = (n == 0u) ? i : ((i > hi) ? i : hi);
            cur[n] = i;
            n++;
        }
    }
    u->ff_pct = (n >= FCS_ACT_FF_MIN_CH) ?
        fcs_clamp(FCS_ACT_PCT * FCS_ACT_FF_SPREAD * (hi - lo) / rated, 0.0f, FCS_ACT_PCT_MAX) : 0.0f;
    if (own->state != FCS_CH_ENGAGED) {
        u->eq = 0.0f;
        A->ff_count[a] = 0u;
    } else if ((n >= FCS_ACT_FF_MIN_CH) && !rig) {
        azos_f32 med = (n == HAL_LANES) ? fcs_median3(cur[0], cur[1], cur[HAL_LANES - 1u]) :
                       (0.5f * (cur[0] + cur[1])); /* rules: allow MAGIC -- mean of two */
        azos_f32 dev = own->current - med;
        azos_f32 gain = ema ? FCS_ACT_EQ_GAIN_EMA : FCS_ACT_EQ_GAIN_DDV;
        u->eq = fcs_clamp(u->eq - (gain * dev * FCS_DT), -FCS_ACT_EQ_LIMIT, FCS_ACT_EQ_LIMIT);
        A->ff_count[a] = (fcs_absf(dev) > (FCS_ACT_FF_LIMIT * rated)) ? inc_sat(A->ff_count[a]) : 0u;
        if (A->ff_count[a] >= FCS_ACT_FF_FRAMES) {
            A->disengage[a] = true;
            own->flags = (azos_u8)(own->flags | FCS_ACTF_FFIGHT | FCS_ACTF_DISENGAGE);
        }
    } else {
        A->ff_count[a] = 0u;
    }
}

/**
 * @brief Actuator findings from every channel of one actuator.
 *
 * @llr LLR-FCS-ACT-019 An actuator shall be flagged FCS_ACTU_JAM (FCS_ACTU_SPOOL) when any of
 *      its channels with data reports HAL_MCE_BIT_JAM (HAL_MCE_BIT_SEC_SLIDE), and
 *      FCS_ACTU_UNPOWERED when any reports both bypass valves open.
 * @llr LLR-FCS-ACT-020 An actuator shall be flagged FCS_ACTU_BYP1 (BYP2) when a channel reports
 *      the bypass valve of half 1 (2) open while hydraulic system 1 (2) is above
 *      FCS_ACT_BYPASS_BAR for FCS_ACT_UNIT_FRAMES frames, and FCS_ACTU_NOCHAN when this lane is
 *      engaged with no channel engaged for FCS_ACT_UNIT_FRAMES frames.
 * @trace HLR-FCS-178
 */
static void unit_monitor(fcs_act_p0_t *A, azos_u8 a, azos_bool engaged, const azos_f32 hyd[HAL_HYD])
{
    fcs_act_unit_t *u = &A->unit[a];
    azos_bool byp[HAL_HYD] = { false, false };
    azos_u8 flags = 0u;
    azos_u8 n_eng = 0u;
    azos_u8 k;
    azos_u8 h;
    for (k = 0u; k < HAL_LANES; k++) {
        const fcs_act_chan_t *c = &A->ch[a][k];
        if ((c->state >= FCS_CH_TEST) && (c->state <= FCS_CH_FAILED)) {
            if ((c->bit & HAL_MCE_BIT_JAM) != 0u) {
                flags = (azos_u8)(flags | FCS_ACTU_JAM);
            }
            if ((c->bit & HAL_MCE_BIT_SEC_SLIDE) != 0u) {
                flags = (azos_u8)(flags | FCS_ACTU_SPOOL);
            }
            byp[0] = byp[0] || ((c->disc & HAL_MCE_DISC_BYPASS1) != 0u);
            byp[1] = byp[1] || ((c->disc & HAL_MCE_DISC_BYPASS2) != 0u);
            if (((c->disc & HAL_MCE_DISC_BYPASS1) != 0u) && ((c->disc & HAL_MCE_DISC_BYPASS2) != 0u)) {
                flags = (azos_u8)(flags | FCS_ACTU_UNPOWERED);
            }
        }
        if (c->state == FCS_CH_ENGAGED) {
            n_eng++;
        }
    }
    for (h = 0u; h < HAL_HYD; h++) {
        A->byp_count[a][h] = (byp[h] && (hyd[h] > FCS_ACT_BYPASS_BAR)) ? inc_sat(A->byp_count[a][h]) : 0u;
    }
    if (A->byp_count[a][0] >= FCS_ACT_UNIT_FRAMES) {
        flags = (azos_u8)(flags | FCS_ACTU_BYP1);
    }
    if (A->byp_count[a][1] >= FCS_ACT_UNIT_FRAMES) {
        flags = (azos_u8)(flags | FCS_ACTU_BYP2);
    }
    A->nochan_count[a] = (engaged && (n_eng == 0u)) ? inc_sat(A->nochan_count[a]) : 0u;
    if (A->nochan_count[a] >= FCS_ACT_UNIT_FRAMES) {
        flags = (azos_u8)(flags | FCS_ACTU_NOCHAN);
    }
    u->flags = flags;
}

/**
 * @brief Equalise, monitor and command the own channels.
 *
 * @llr LLR-FCS-ACT-021 The records of the other lanes' channels shall be taken from their fresh
 *      CCDL command messages; without a fresh message a lane's channels shall be NO_DATA.
 * @llr LLR-FCS-ACT-022 A new FCC reset count shall start FCS_ACT_RESET_FRAMES frames of reset
 *      requests and clear the disengage commands and force-fight findings of the own channels.
 * @llr LLR-FCS-ACT-023 An own channel whose status is invalid shall be commanded off and flagged
 *      FCS_ACTF_DISENGAGE.
 * @llr LLR-FCS-ACT-024 Each own channel command shall carry the position command plus the
 *      equalisation offset (without it while rigging) limited to -1..1; engage when this lane is
 *      engaged, its channel is not commanded off and no IBIT channel test gives the actuators to
 *      another lane; and reset while reset requests run and the channel is FAILED (the HAL
 *      encodes it as the servo command frame and protects it end to end, mce_icd.c).
 * @trace HLR-FCS-170, HLR-FCS-173, HLR-FCS-176, HLR-FCS-177, HLR-FCS-183, HLR-HAL-062
 */
void fcs_act_output(fcs_act_p0_t *A, azos_u8 lane, azos_bool engaged, const msg_health_to_fcs_t *health,
                    const ccdl_cmd_msg_t rx[HAL_LANES], const azos_bool fresh[HAL_LANES], const azos_f32 hyd[HAL_HYD],
                    hal_act_cmd_t *cmd)
{
    azos_bool solo_off = (health->act_solo != FCS_ACT_SOLO_NONE) && (health->act_solo != lane);
    azos_u8 a;
    azos_u8 j;
    if (lane >= HAL_LANES) {
        return;
    }
    for (j = 0u; j < HAL_LANES; j++) {
        for (a = 0u; (a < HAL_ACTS) && (j != lane); a++) {
            if (fresh[j]) {
                get_rec(&rx[j].act[(azos_u32)a * FCS_ACT_REC_BYTES], &A->ch[a][j]);
            } else {
                A->ch[a][j].state = FCS_CH_NO_DATA;
                A->ch[a][j].flags = 0u;
                A->ch[a][j].current = 0.0f;
            }
        }
    }
    if (health->reset_count != A->reset_seen) {
        A->reset_seen = health->reset_count;
        A->reset_frames = FCS_ACT_RESET_FRAMES;
        for (a = 0u; a < HAL_ACTS; a++) {
            A->disengage[a] = false;
            A->ff_count[a] = 0u;
            A->ch[a][lane].flags = (azos_u8)(A->ch[a][lane].flags & (azos_u8)~(FCS_ACTF_FFIGHT | FCS_ACTF_DISENGAGE));
        }
    }
    for (a = 0u; a < HAL_ACTS; a++) {
        fcs_act_chan_t *own = &A->ch[a][lane];
        hal_mce_cmd_t *m = &cmd->mce[a];
        if ((own->flags & FCS_ACTF_INVALID) != 0u) {
            A->disengage[a] = true;
            own->flags = (azos_u8)(own->flags | FCS_ACTF_DISENGAGE);
        }
        force_fight(A, lane, a, health->rig_active);
        unit_monitor(A, a, engaged, hyd);
        m->pos = fcs_clamp(cmd->pos[a] + (health->rig_active ? 0.0f : A->unit[a].eq), -1.0f, 1.0f);
        m->engage = (engaged && !A->disengage[a] && !solo_off) ? 1u : 0u;
        m->reset = ((A->reset_frames > 0u) && (own->state == FCS_CH_FAILED)) ? 1u : 0u;
    }
    if (A->reset_frames > 0u) {
        A->reset_frames--;
    }
}

/**
 * @brief The view of every channel and actuator.
 *
 * @llr LLR-FCS-ACT-025 fcs_act_pack_view shall write, for each actuator in order, the records of
 *      its three channels in lane order (put_rec), then the equalisation offset (signed 16 bits,
 *      1e-4 units), the force-fight level (percent, one byte) and the actuator flags.
 * @trace HLR-FCS-184
 */
void fcs_act_pack_view(const fcs_act_p0_t *A, azos_u8 out[FCS_ACT_VIEW_BYTES])
{
    azos_u8 a;
    azos_u8 k;
    for (a = 0u; a < HAL_ACTS; a++) {
        azos_u8 *b = &out[(azos_u32)a * ((HAL_LANES * FCS_ACT_REC_BYTES) + FCS_ACT_UNIT_BYTES)];
        for (k = 0u; k < HAL_LANES; k++) {
            put_rec(&b[(azos_u32)k * FCS_ACT_REC_BYTES], &A->ch[a][k]);
        }
        b += HAL_LANES * FCS_ACT_REC_BYTES;
        put_i16(&b[FCS_ACT_UNIT_EQ], A->unit[a].eq, FCS_ACT_EQ_SCALE);
        b[FCS_ACT_UNIT_FF] = (azos_u8)fcs_clamp(A->unit[a].ff_pct, 0.0f, FCS_ACT_PCT_MAX);
        b[FCS_ACT_UNIT_FLAGS] = A->unit[a].flags;
    }
}

/**
 * @brief Read one channel from a view.
 *
 * @llr LLR-FCS-ACT-026 fcs_act_view_chan shall read the record written by fcs_act_pack_view for
 *      the actuator and lane, and give NO_DATA for an actuator or lane out of range.
 * @trace HLR-FCS-184
 */
void fcs_act_view_chan(const azos_u8 view[FCS_ACT_VIEW_BYTES], azos_u8 act, azos_u8 lane, fcs_act_chan_t *out)
{
    if ((act < HAL_ACTS) && (lane < HAL_LANES)) {
        get_rec(&view[((azos_u32)act * ((HAL_LANES * FCS_ACT_REC_BYTES) + FCS_ACT_UNIT_BYTES)) +
                      ((azos_u32)lane * FCS_ACT_REC_BYTES)], out);
    } else {
        out->state = FCS_CH_NO_DATA;
        out->flags = 0u;
        out->xalive = 0u;
        out->disc = 0u;
        out->bit = 0u;
        out->current = 0.0f;
    }
}

/**
 * @brief Read one actuator from a view.
 *
 * @llr LLR-FCS-ACT-027 fcs_act_view_unit shall read the equalisation offset, force-fight level
 *      and flags written by fcs_act_pack_view, and zeros for an actuator out of range.
 * @trace HLR-FCS-184
 */
void fcs_act_view_unit(const azos_u8 view[FCS_ACT_VIEW_BYTES], azos_u8 act, fcs_act_unit_t *out)
{
    if (act < HAL_ACTS) {
        const azos_u8 *b = &view[((azos_u32)act * ((HAL_LANES * FCS_ACT_REC_BYTES) + FCS_ACT_UNIT_BYTES)) +
                                 (HAL_LANES * FCS_ACT_REC_BYTES)];
        out->eq = get_i16(&b[FCS_ACT_UNIT_EQ], FCS_ACT_EQ_SCALE);
        out->ff_pct = (azos_f32)b[FCS_ACT_UNIT_FF];
        out->flags = b[FCS_ACT_UNIT_FLAGS];
    } else {
        out->eq = 0.0f;
        out->ff_pct = 0.0f;
        out->flags = 0u;
    }
}
