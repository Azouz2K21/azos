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

/** Bit-pattern view of a float for serialisation. */
typedef union {
    float f;
    uint32_t u;
} f32_bits_t;

/**
 * @brief Write a 16-bit value, little-endian.
 *
 * @llr LLR-FCS-ACT-001 put_u16 shall write the low byte of the value, then the high byte.
 * @trace HLR-FCS-170, HLR-FCS-173, HLR-FCS-184
 */
static void put_u16(uint8_t *b, uint16_t v)
{
    b[0] = (uint8_t)(v & 0xFFu);
    b[1] = (uint8_t)(v >> 8u);
}

/**
 * @brief Read a 16-bit value, little-endian.
 *
 * @llr LLR-FCS-ACT-002 get_u16 shall return the first byte plus 256 times the second byte.
 * @trace HLR-FCS-173, HLR-FCS-184
 */
static uint16_t get_u16(const uint8_t *b)
{
    return (uint16_t)((uint16_t)b[0] | (uint16_t)((uint16_t)b[1] << 8u));
}

/**
 * @brief Write a 32-bit value, little-endian.
 *
 * @llr LLR-FCS-ACT-003 put_u32 shall write the four bytes of the value from the least
 *      significant to the most significant.
 * @trace HLR-FCS-170, HLR-FCS-171
 */
static void put_u32(uint8_t *b, uint32_t v)
{
    b[0] = (uint8_t)(v & 0xFFu);
    b[1] = (uint8_t)((v >> 8u) & 0xFFu);
    b[2] = (uint8_t)((v >> 16u) & 0xFFu);
    b[3] = (uint8_t)(v >> 24u);
}

/**
 * @brief Write the IEEE-754 bits of a float, little-endian.
 *
 * @llr LLR-FCS-ACT-004 put_f32 shall write the 32 bits of the single-precision value as put_u32.
 * @trace HLR-FCS-170, HLR-FCS-171
 */
static void put_f32(uint8_t *b, float f)
{
    f32_bits_t x;
    x.f = f;
    put_u32(b, x.u);
}

/**
 * @brief Write a value as a signed 16-bit integer of value times scale.
 *
 * @llr LLR-FCS-ACT-005 put_i16 shall write value times scale, limited to -32767..32767 and
 *      truncated toward zero, as a two's-complement 16-bit integer, little-endian.
 * @trace HLR-FCS-173, HLR-FCS-184
 */
static void put_i16(uint8_t *b, float v, float scale)
{
    float x = fcs_clamp(v * scale, FCS_ACT_I16_MIN, FCS_ACT_I16_MAX);
    int16_t q = fcs_finite(x) ? (int16_t)x : (int16_t)0;
    put_u16(b, (uint16_t)q);
}

/**
 * @brief Read a signed 16-bit integer divided by scale.
 *
 * @llr LLR-FCS-ACT-006 get_i16 shall return the two's-complement 16-bit integer divided by
 *      scale.
 * @trace HLR-FCS-173, HLR-FCS-184
 */
static float get_i16(const uint8_t *b, float scale)
{
    int16_t q = (int16_t)get_u16(b);
    return (float)q / scale;
}

/**
 * @brief Check word of an MCE command.
 *
 * @llr LLR-FCS-ACT-007 fcs_act_cmd_check shall return azos_crc32 from 0 over the 10 bytes:
 *      actuator, lane, sequence number, flags (bit 0 engage, bit 1 reset), the IEEE-754 bits of
 *      the position little-endian, and two zero bytes.
 * @trace HLR-FCS-170
 */
uint32_t fcs_act_cmd_check(uint8_t act, uint8_t lane, const hal_mce_cmd_t *c)
{
    uint8_t b[HAL_MCE_CMD_BYTES];
    uint8_t flags = 0u;
    if (c->engage != 0u) {
        flags = (uint8_t)(flags | FCS_ACT_FLAG_ENGAGE);
    }
    if (c->reset != 0u) {
        flags = (uint8_t)(flags | FCS_ACT_FLAG_RESET);
    }
    b[0] = act;
    b[1] = lane;
    b[2] = c->seq;
    b[3] = flags;
    put_f32(&b[4], c->pos);
    b[8] = 0u;
    b[9] = 0u;
    return azos_crc32(0u, b, HAL_MCE_CMD_BYTES);
}

/**
 * @brief Check word of an MCE status.
 *
 * @llr LLR-FCS-ACT-008 fcs_act_status_check shall return azos_crc32 from 0 over the 48 bytes:
 *      actuator, lane, sequence number (2 bytes), state, discretes, link bits, spare, BIT word
 *      (4 bytes), then the IEEE-754 bits of position, inner loop, command, current, coil and
 *      electronics temperatures, supply and the two load pressures, all little-endian.
 * @trace HLR-FCS-171
 */
uint32_t fcs_act_status_check(uint8_t act, uint8_t lane, const hal_mce_status_t *st)
{
    uint8_t b[HAL_MCE_STATUS_BYTES];
    b[0] = act;
    b[1] = lane;
    put_u16(&b[2], st->seq);
    b[4] = st->state;
    b[5] = st->disc;
    b[6] = st->xalive;
    b[7] = st->spare;
    put_u32(&b[8], st->bit);
    put_f32(&b[12], st->pos);
    put_f32(&b[16], st->inner);
    put_f32(&b[20], st->cmd);
    put_f32(&b[24], st->current);
    put_f32(&b[28], st->temp_coil);
    put_f32(&b[32], st->temp_elec);
    put_f32(&b[36], st->supply);
    put_f32(&b[40], st->dp[0]);
    put_f32(&b[44], st->dp[1]);
    return azos_crc32(0u, b, HAL_MCE_STATUS_BYTES);
}

/**
 * @brief Saturating increment of a frame counter.
 *
 * @llr LLR-FCS-ACT-009 inc_sat shall return the counter plus one, not above FCS_ACT_COUNT_MAX.
 * @trace HLR-FCS-171, HLR-FCS-175, HLR-FCS-178
 */
static uint8_t inc_sat(uint8_t n)
{
    return (n < FCS_ACT_COUNT_MAX) ? (uint8_t)(n + 1u) : n;
}

/**
 * @brief Write one channel record.
 *
 * @llr LLR-FCS-ACT-010 put_rec shall write state, flags, link bits, discretes, the BIT word
 *      (2 bytes) and the current in mA (signed, 2 bytes) in 8 bytes.
 * @trace HLR-FCS-173, HLR-FCS-184
 */
static void put_rec(uint8_t *b, const fcs_act_chan_t *c)
{
    b[0] = c->state;
    b[1] = c->flags;
    b[2] = c->xalive;
    b[3] = c->disc;
    put_u16(&b[4], c->bit);
    put_i16(&b[6], c->current, FCS_ACT_MA_PER_A);
}

/**
 * @brief Read one channel record.
 *
 * @llr LLR-FCS-ACT-011 get_rec shall read the fields written by put_rec.
 * @trace HLR-FCS-173, HLR-FCS-184
 */
static void get_rec(const uint8_t *b, fcs_act_chan_t *c)
{
    c->state = b[0];
    c->flags = b[1];
    c->xalive = b[2];
    c->disc = b[3];
    c->bit = get_u16(&b[4]);
    c->current = get_i16(&b[6], FCS_ACT_MA_PER_A);
}

/**
 * @brief Cause of a lost own channel from the other lanes' channels of the same actuator.
 *
 * @llr LLR-FCS-ACT-012 classify_lost shall return FCS_ACTF_BUS when a fresh record of another
 *      lane's channel of the actuator, in a valid MCE state, has the link bit of this lane set;
 *      otherwise FCS_ACTF_HALT when such a record has it clear; otherwise FCS_ACTF_LOST.
 * @trace HLR-FCS-172
 */
static uint8_t classify_lost(uint8_t lane, uint8_t a, const ccdl_cmd_msg_t rx[HAL_LANES],
                             const bool fresh[HAL_LANES])
{
    bool alive = false;
    bool dead = false;
    uint8_t j;
    for (j = 0u; j < HAL_LANES; j++) {
        if ((j != lane) && fresh[j]) {
            const uint8_t *r = &rx[j].act[(uint32_t)a * FCS_ACT_REC_BYTES];
            if ((r[0] >= FCS_CH_TEST) && (r[0] <= FCS_CH_FAILED)) {
                if ((r[2] & (uint8_t)(1u << lane)) != 0u) {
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
 * @llr LLR-FCS-ACT-013 For each actuator, a status with a sequence number different from the
 *      last one seen and a matching check word (fcs_act_status_check) shall be accepted and
 *      clear the stale and invalid counters; a new status failing the check word shall add one
 *      to both counters; no new status shall add one to the stale counter.
 * @llr LLR-FCS-ACT-014 The own channel shall be LOST with FCS_ACTF_INVALID after
 *      FCS_ACT_BAD_FRAMES consecutive invalid statuses; LOST with the cause from classify_lost
 *      when no status was accepted yet or none for FCS_ACT_STALE_FRAMES frames; otherwise in the
 *      MCE state of the last status (TEST, STANDBY, ENGAGED, FAILED) with its link bits,
 *      discretes, BIT word and current. The force-fight and disengage flags shall be kept.
 * @trace HLR-FCS-171, HLR-FCS-172
 */
void fcs_act_input(fcs_act_p0_t *A, uint8_t lane, const hal_act_fb_t *fb, const ccdl_cmd_msg_t rx[HAL_LANES],
                   const bool fresh[HAL_LANES])
{
    uint8_t a;
    if (lane >= HAL_LANES) {
        return;
    }
    for (a = 0u; a < HAL_ACTS; a++) {
        const hal_mce_status_t *st = &fb->mce[a];
        fcs_act_chan_t *c = &A->ch[a][lane];
        uint8_t keep = (uint8_t)(c->flags & (FCS_ACTF_FFIGHT | FCS_ACTF_DISENGAGE));
        if (st->seq != A->last_seq[a]) {
            A->last_seq[a] = st->seq;
            if (st->check == fcs_act_status_check(a, lane, st)) {
                A->st[a] = *st;
                A->have[a] = true;
                A->stale[a] = 0u;
                A->bad[a] = 0u;
            } else {
                A->bad[a] = inc_sat(A->bad[a]);
                A->stale[a] = inc_sat(A->stale[a]);
            }
        } else {
            A->stale[a] = inc_sat(A->stale[a]);
        }
        if (A->bad[a] >= FCS_ACT_BAD_FRAMES) {
            c->state = FCS_CH_LOST;
            c->flags = (uint8_t)(keep | FCS_ACTF_INVALID);
        } else if (!A->have[a] || (A->stale[a] >= FCS_ACT_STALE_FRAMES)) {
            c->state = FCS_CH_LOST;
            c->flags = (uint8_t)(keep | classify_lost(lane, a, rx, fresh));
        } else {
            const hal_mce_status_t *s = &A->st[a];
            c->state = (s->state <= HAL_MCE_ST_FAILED) ? (uint8_t)(s->state + 1u) : FCS_CH_FAILED;
            c->flags = keep;
            c->xalive = s->xalive;
            c->disc = s->disc;
            c->bit = (uint16_t)(s->bit & 0xFFFFu);
            c->current = fcs_finite(s->current) ? s->current : 0.0f;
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
void fcs_act_pack_ccdl(const fcs_act_p0_t *A, uint8_t lane, uint8_t out[FCS_ACT_CCDL_BYTES])
{
    uint8_t a;
    for (a = 0u; a < HAL_ACTS; a++) {
        if (lane < HAL_LANES) {
            put_rec(&out[(uint32_t)a * FCS_ACT_REC_BYTES], &A->ch[a][lane]);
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
static void force_fight(fcs_act_p0_t *A, uint8_t lane, uint8_t a, bool rig)
{
    fcs_act_chan_t *own = &A->ch[a][lane];
    fcs_act_unit_t *u = &A->unit[a];
    bool ema = (a == (uint8_t)HAL_ACT_TAIL);
    float rated = ema ? FCS_ACT_RATED_EMA_A : FCS_ACT_RATED_DDV_A;
    float cur[HAL_LANES] = { 0.0f, 0.0f, 0.0f };
    float lo = 0.0f;
    float hi = 0.0f;
    uint8_t n = 0u;
    uint8_t k;
    for (k = 0u; k < HAL_LANES; k++) {
        if (A->ch[a][k].state == FCS_CH_ENGAGED) {
            float i = A->ch[a][k].current;
            lo = (n == 0u) ? i : ((i < lo) ? i : lo);
            hi = (n == 0u) ? i : ((i > hi) ? i : hi);
            cur[n] = i;
            n++;
        }
    }
    u->ff_pct = (n >= 2u) ? fcs_clamp(FCS_ACT_PCT * 0.5f * (hi - lo) / rated, 0.0f, FCS_ACT_PCT_MAX) : 0.0f;
    if (own->state != FCS_CH_ENGAGED) {
        u->eq = 0.0f;
        A->ff_count[a] = 0u;
    } else if ((n >= 2u) && !rig) {
        float med = (n == 3u) ? fcs_median3(cur[0], cur[1], cur[2]) : (0.5f * (cur[0] + cur[1]));
        float dev = own->current - med;
        float gain = ema ? FCS_ACT_EQ_GAIN_EMA : FCS_ACT_EQ_GAIN_DDV;
        u->eq = fcs_clamp(u->eq - (gain * dev * FCS_DT), -FCS_ACT_EQ_LIMIT, FCS_ACT_EQ_LIMIT);
        A->ff_count[a] = (fcs_absf(dev) > (FCS_ACT_FF_LIMIT * rated)) ? inc_sat(A->ff_count[a]) : 0u;
        if (A->ff_count[a] >= FCS_ACT_FF_FRAMES) {
            A->disengage[a] = true;
            own->flags = (uint8_t)(own->flags | FCS_ACTF_FFIGHT | FCS_ACTF_DISENGAGE);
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
static void unit_monitor(fcs_act_p0_t *A, uint8_t a, bool engaged, const float hyd[HAL_HYD])
{
    fcs_act_unit_t *u = &A->unit[a];
    bool byp[HAL_HYD] = { false, false };
    uint8_t flags = 0u;
    uint8_t n_eng = 0u;
    uint8_t k;
    uint8_t h;
    for (k = 0u; k < HAL_LANES; k++) {
        const fcs_act_chan_t *c = &A->ch[a][k];
        if ((c->state >= FCS_CH_TEST) && (c->state <= FCS_CH_FAILED)) {
            if ((c->bit & HAL_MCE_BIT_JAM) != 0u) {
                flags = (uint8_t)(flags | FCS_ACTU_JAM);
            }
            if ((c->bit & HAL_MCE_BIT_SEC_SLIDE) != 0u) {
                flags = (uint8_t)(flags | FCS_ACTU_SPOOL);
            }
            byp[0] = byp[0] || ((c->disc & HAL_MCE_DISC_BYPASS1) != 0u);
            byp[1] = byp[1] || ((c->disc & HAL_MCE_DISC_BYPASS2) != 0u);
            if (((c->disc & HAL_MCE_DISC_BYPASS1) != 0u) && ((c->disc & HAL_MCE_DISC_BYPASS2) != 0u)) {
                flags = (uint8_t)(flags | FCS_ACTU_UNPOWERED);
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
        flags = (uint8_t)(flags | FCS_ACTU_BYP1);
    }
    if (A->byp_count[a][1] >= FCS_ACT_UNIT_FRAMES) {
        flags = (uint8_t)(flags | FCS_ACTU_BYP2);
    }
    A->nochan_count[a] = (engaged && (n_eng == 0u)) ? inc_sat(A->nochan_count[a]) : 0u;
    if (A->nochan_count[a] >= FCS_ACT_UNIT_FRAMES) {
        flags = (uint8_t)(flags | FCS_ACTU_NOCHAN);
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
 *      another lane; reset while reset requests run and the channel is FAILED; the sequence
 *      number of this frame; and the check word of fcs_act_cmd_check. The sequence number shall
 *      then advance by one.
 * @trace HLR-FCS-170, HLR-FCS-173, HLR-FCS-176, HLR-FCS-177, HLR-FCS-183
 */
void fcs_act_output(fcs_act_p0_t *A, uint8_t lane, bool engaged, const msg_health_to_fcs_t *health,
                    const ccdl_cmd_msg_t rx[HAL_LANES], const bool fresh[HAL_LANES], const float hyd[HAL_HYD],
                    hal_act_cmd_t *cmd)
{
    bool solo_off = (health->act_solo != FCS_ACT_SOLO_NONE) && (health->act_solo != lane);
    uint8_t a;
    uint8_t j;
    if (lane >= HAL_LANES) {
        return;
    }
    for (j = 0u; j < HAL_LANES; j++) {
        for (a = 0u; (a < HAL_ACTS) && (j != lane); a++) {
            if (fresh[j]) {
                get_rec(&rx[j].act[(uint32_t)a * FCS_ACT_REC_BYTES], &A->ch[a][j]);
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
            A->ch[a][lane].flags = (uint8_t)(A->ch[a][lane].flags & (uint8_t)~(FCS_ACTF_FFIGHT | FCS_ACTF_DISENGAGE));
        }
    }
    for (a = 0u; a < HAL_ACTS; a++) {
        fcs_act_chan_t *own = &A->ch[a][lane];
        hal_mce_cmd_t *m = &cmd->mce[a];
        if ((own->flags & FCS_ACTF_INVALID) != 0u) {
            A->disengage[a] = true;
            own->flags = (uint8_t)(own->flags | FCS_ACTF_DISENGAGE);
        }
        force_fight(A, lane, a, health->rig_active);
        unit_monitor(A, a, engaged, hyd);
        m->pos = fcs_clamp(cmd->pos[a] + (health->rig_active ? 0.0f : A->unit[a].eq), -1.0f, 1.0f);
        m->engage = (engaged && !A->disengage[a] && !solo_off) ? 1u : 0u;
        m->reset = ((A->reset_frames > 0u) && (own->state == FCS_CH_FAILED)) ? 1u : 0u;
        m->seq = A->seq;
        m->spare = 0u;
        m->check = fcs_act_cmd_check(a, lane, m);
    }
    A->seq = (uint8_t)(A->seq + 1u);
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
void fcs_act_pack_view(const fcs_act_p0_t *A, uint8_t out[FCS_ACT_VIEW_BYTES])
{
    uint8_t a;
    uint8_t k;
    for (a = 0u; a < HAL_ACTS; a++) {
        uint8_t *b = &out[(uint32_t)a * ((HAL_LANES * FCS_ACT_REC_BYTES) + FCS_ACT_UNIT_BYTES)];
        for (k = 0u; k < HAL_LANES; k++) {
            put_rec(&b[(uint32_t)k * FCS_ACT_REC_BYTES], &A->ch[a][k]);
        }
        b += HAL_LANES * FCS_ACT_REC_BYTES;
        put_i16(b, A->unit[a].eq, FCS_ACT_EQ_SCALE);
        b[2] = (uint8_t)fcs_clamp(A->unit[a].ff_pct, 0.0f, FCS_ACT_PCT_MAX);
        b[3] = A->unit[a].flags;
    }
}

/**
 * @brief Read one channel from a view.
 *
 * @llr LLR-FCS-ACT-026 fcs_act_view_chan shall read the record written by fcs_act_pack_view for
 *      the actuator and lane, and give NO_DATA for an actuator or lane out of range.
 * @trace HLR-FCS-184
 */
void fcs_act_view_chan(const uint8_t view[FCS_ACT_VIEW_BYTES], uint8_t act, uint8_t lane, fcs_act_chan_t *out)
{
    if ((act < HAL_ACTS) && (lane < HAL_LANES)) {
        get_rec(&view[((uint32_t)act * ((HAL_LANES * FCS_ACT_REC_BYTES) + FCS_ACT_UNIT_BYTES)) +
                      ((uint32_t)lane * FCS_ACT_REC_BYTES)], out);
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
void fcs_act_view_unit(const uint8_t view[FCS_ACT_VIEW_BYTES], uint8_t act, fcs_act_unit_t *out)
{
    if (act < HAL_ACTS) {
        const uint8_t *b = &view[((uint32_t)act * ((HAL_LANES * FCS_ACT_REC_BYTES) + FCS_ACT_UNIT_BYTES)) +
                                 (HAL_LANES * FCS_ACT_REC_BYTES)];
        out->eq = get_i16(b, FCS_ACT_EQ_SCALE);
        out->ff_pct = (float)b[2];
        out->flags = b[3];
    } else {
        out->eq = 0.0f;
        out->ff_pct = 0.0f;
        out->flags = 0u;
    }
}
