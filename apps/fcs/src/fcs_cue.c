/**
 * @file fcs_cue.c
 * @brief Partition P0: tactile cues of the active inceptors.
 *
 * - Collective soft stop at the engine power limit: the smallest of the torque, TOT and N1
 *   margins of the engines delivering power (all-engines or one-engine-inoperative limits, as
 *   P1 applies them), turned into excess shaft power and from there into the lever position at
 *   which that power is used up (climb rate through momentum theory in the vertical-speed
 *   modes, collective in the direct heave mode).
 * - Collective detent at hover power (the zero vertical-speed detent of the lever schedule) or,
 *   in the direct heave mode, at the trim collective learned in steady flight.
 * - Cyclic and pedal shaker at the envelope limits: bank, pitch, never-exceed speed, low rotor
 *   speed and vortex-ring state risk.
 *
 * Each lane computes its cue in the guidance process, sends it in its command message, and the
 * output process drives the inceptor-feel hardware with the vote of the lanes taking part in the
 * servo vote. Requirements HLR-FCS-190 to HLR-FCS-197.
 */
#include <string.h>

#include "fcs_cue_params.h"
#include "fcs_envelope_params.h"
#include "fcs_internal.h"
#include "fcs_util.h"

/**
 * @brief Linear ramp of a cue level between an onset and a full value.
 *
 * @llr LLR-FCS-CUE-010 ramp shall return (x - onset) / (full - onset) limited to 0..1, so that
 *      the level is 0 at the onset, 1 at the full value and linear between, whichever of the
 *      two is the larger.
 * @trace HLR-FCS-194
 */
static float ramp(float x, float onset, float full) /* rules: allow TYPES -- until azos_types.h */
{
    return fcs_clamp((x - onset) / (full - onset), 0.0f, 1.0f);
}

/**
 * @brief Lever position that commands a vertical speed (inverse of the lever schedule).
 *
 * @llr LLR-FCS-CUE-011 lever_of_hdot shall return, for a vertical speed at or above 0, the top
 *      of the hold detent plus hdot / FCS_LEVER_CLIMB_MAX times the lever travel above the
 *      detent, and for a descent the bottom of the detent plus hdot / FCS_LEVER_DESC_MAX times
 *      the lever travel below it, limited to 0..1 (the inverse of LLR-FCS-GUI-001).
 * @trace HLR-FCS-191
 */
static float lever_of_hdot(float hdot) /* rules: allow TYPES -- until azos_types.h */
{
    float top = FCS_LEVER_DETENT_POS + FCS_LEVER_DETENT; /* rules: allow TYPES -- until azos_types.h */
    float bottom = FCS_LEVER_DETENT_POS - FCS_LEVER_DETENT; /* rules: allow TYPES -- until azos_types.h */
    float pos = top + ((hdot / FCS_LEVER_CLIMB_MAX) * (1.0f - top)); /* rules: allow TYPES -- until azos_types.h */
    if (hdot < 0.0f) {
        pos = bottom + ((hdot / FCS_LEVER_DESC_MAX) * bottom);
    }
    return fcs_clamp(pos, 0.0f, 1.0f);
}

/**
 * @brief Whether an engine state delivers flight power.
 *
 * @llr LLR-FCS-CUE-012 cue_delivering shall be true for the engine states FLY and OEI.
 * @trace HLR-FCS-191
 */
static bool cue_delivering(uint8_t state) /* rules: allow TYPES -- until azos_types.h */
{
    return (state == (uint8_t)ENG_FLY) || (state == (uint8_t)ENG_OEI); /* rules: allow TYPES -- until azos_types.h */
}

/**
 * @brief Whether the phase has the rotor stopped or the computer in a test (no cues).
 *
 * @llr LLR-FCS-CUE-013 cue_inactive_phase shall be true for the phases POWER_UP, PBIT,
 *      GROUND_OFF, MAINTENANCE and PBIT_FAIL.
 * @trace HLR-FCS-196
 */
static bool cue_inactive_phase(fcs_phase_t ph) /* rules: allow TYPES -- until azos_types.h */
{
    return (ph == PH_POWER_UP) || (ph == PH_PBIT) || (ph == PH_GROUND_OFF) ||
           (ph == PH_MAINTENANCE) || (ph == PH_PBIT_FAIL);
}

/**
 * @brief Speed for the climb sensitivity: airspeed when valid, else ground speed, else 0.
 *
 * @llr LLR-FCS-CUE-014 cue_speed shall return the voted airspeed when air data are valid and the
 *      airspeed is at least CUE_IAS_VALID, otherwise the ground speed when the velocity is
 *      valid, otherwise 0 (hover).
 * @trace HLR-FCS-191
 */
static float cue_speed(const fcs_p0_t *p0) /* rules: allow TYPES -- until azos_types.h */
{
    float v = 0.0f; /* rules: allow TYPES -- until azos_types.h */
    if (p0->v.ok[SG_AIR] && (p0->nav.ias >= CUE_IAS_VALID)) {
        v = p0->nav.ias;
    } else if (p0->nav.vel_ok) {
        v = p0->nav.gs;
    } else {
        /* no speed: hover sensitivity */
    }
    return v;
}

/**
 * @brief Collective soft stop at the engine power limit.
 *
 * @llr LLR-FCS-CUE-001 The soft stop shall be at 1 (none), with no limit source, on the ground,
 *      in AUTOROTATION or when no engine delivers power (FLY or OEI); its filter shall then be
 *      reset.
 * @llr LLR-FCS-CUE-002 Airborne with an engine delivering power whose voted sensor group is not
 *      valid, the soft stop shall be at 1 (none), its filter reset, and the engine-data cue
 *      fault (CUE_FLT_ENG) set.
 * @llr LLR-FCS-CUE-003 Otherwise the power margin shall be the smallest of the torque margin,
 *      the TOT margin times CUE_TQF_PER_TOT times the mean voted torque of the engines
 *      delivering power, and the N1 margin times CUE_TQF_PER_N1 times that torque (margins
 *      published by P1, in percent torque, to the limits P1 applies, all-engines or OEI), with
 *      the limit giving it as the source; the excess power shall be margin x CUE_W_PER_TQ x the
 *      number of engines delivering power x rotor speed / CUE_NR_REF.
 * @llr LLR-FCS-CUE-004 The climb sensitivity k shall go linearly from CUE_K_CLIMB_HOVER at 0 to
 *      CUE_K_CLIMB_FWD at CUE_V_CLIMB_FWD and above (speed of LLR-FCS-CUE-014). In the
 *      vertical-speed heave modes (VSPEED, ALT HOLD) the raw stop shall be the lever position
 *      (LLR-FCS-CUE-011) of the present vertical speed plus k x excess power / CUE_WEIGHT_N;
 *      in the other heave modes it shall be this lane's collective output plus excess power x
 *      CUE_COLL_PER_W x k / CUE_K_CLIMB_HOVER.
 * @llr LLR-FCS-CUE-005 The soft stop shall be the raw stop through a first-order filter of time
 *      constant CUE_STOP_TAU (initialised to the raw stop), limited to 0..1; the limit source
 *      shall be reported only when the stop is below 1, and the OEI flag shall be P1's
 *      one-engine-inoperative indication.
 * @trace HLR-FCS-191, HLR-FCS-192, HLR-FCS-196, HLR-FCS-197
 */
static void soft_stop(fcs_p0_t *p0, hal_inceptor_cue_t *c)
{
    fcs_cue_state_t *s = &p0->cue;
    const msg_eng_to_fcs_t *e = &p0->eng;
    float n_eng = 0.0f; /* rules: allow TYPES -- until azos_types.h */
    float tq_sum = 0.0f; /* rules: allow TYPES -- until azos_types.h */
    bool eng_ok = true; /* rules: allow TYPES -- until azos_types.h */
    uint8_t i; /* rules: allow TYPES -- until azos_types.h */

    for (i = 0u; i < HAL_ENGINES; i++) {
        if (cue_delivering(e->state[i])) {
            n_eng += 1.0f;
            tq_sum += p0->v.eng[i].torque;
            if (!p0->v.ok[(uint8_t)SG_ENG1 + i]) { /* rules: allow TYPES -- until azos_types.h */
                eng_ok = false;
            }
        }
    }
    c->coll_stop = 1.0f;
    c->stop_src = (uint8_t)HAL_CUE_STOP_NONE; /* rules: allow TYPES -- until azos_types.h */
    c->oei = e->oei;
    if (p0->v.wow || (n_eng <= 0.0f) || (p0->phase == PH_AUTOROTATION)) {
        s->stop_init = false;
    } else if (!eng_ok) {
        s->stop_init = false;
        s->fault = (uint8_t)(s->fault | CUE_FLT_ENG); /* rules: allow TYPES -- until azos_types.h */
    } else {
        float margin = e->tq_margin; /* rules: allow TYPES -- until azos_types.h */
        float tq = tq_sum / n_eng; /* rules: allow TYPES -- until azos_types.h */
        float m_tot = e->tot_margin * CUE_TQF_PER_TOT * tq; /* rules: allow TYPES -- until azos_types.h */
        float m_n1 = e->n1_margin * CUE_TQF_PER_N1 * tq; /* rules: allow TYPES -- until azos_types.h */
        uint8_t src = (uint8_t)HAL_CUE_STOP_TORQUE; /* rules: allow TYPES -- until azos_types.h */
        float power; /* rules: allow TYPES -- until azos_types.h */
        float k; /* rules: allow TYPES -- until azos_types.h */
        float raw; /* rules: allow TYPES -- until azos_types.h */
        if (m_tot < margin) {
            margin = m_tot;
            src = (uint8_t)HAL_CUE_STOP_TOT; /* rules: allow TYPES -- until azos_types.h */
        }
        if (m_n1 < margin) {
            margin = m_n1;
            src = (uint8_t)HAL_CUE_STOP_N1; /* rules: allow TYPES -- until azos_types.h */
        }
        power = margin * CUE_W_PER_TQ * n_eng * (p0->v.nr / CUE_NR_REF);
        k = CUE_K_CLIMB_HOVER + ((CUE_K_CLIMB_FWD - CUE_K_CLIMB_HOVER) *
                                 fcs_clamp(cue_speed(p0) / CUE_V_CLIMB_FWD, 0.0f, 1.0f));
        if ((p0->guid.heave_mode == HV_VSPEED) || (p0->guid.heave_mode == HV_ALT_HOLD)) {
            raw = lever_of_hdot(p0->nav.hdot + ((k * power) / CUE_WEIGHT_N));
        } else {
            raw = p0->claw_out.axis[AXIS_COLL] + (power * CUE_COLL_PER_W * (k / CUE_K_CLIMB_HOVER));
        }
        if (!s->stop_init) {
            s->stop_f = raw;
            s->stop_init = true;
        }
        s->stop_f += (raw - s->stop_f) * (FCS_DT / CUE_STOP_TAU);
        c->coll_stop = fcs_clamp(s->stop_f, 0.0f, 1.0f);
        if (c->coll_stop < 1.0f) {
            c->stop_src = src;
        }
    }
}

/**
 * @brief Collective detent at hover power or trim.
 *
 * @llr LLR-FCS-CUE-006 In NORMAL law with the heave mode GROUND, VSPEED or ALT HOLD (the
 *      vertical-speed lever schedule) the detent shall be at FCS_LEVER_DETENT_POS.
 * @llr LLR-FCS-CUE-007 With the heave mode DIRECT, airborne, a valid altitude, a vertical speed
 *      below CUE_TRIM_HDOT and a bank below CUE_TRIM_PHI, the trim collective shall follow this
 *      lane's collective output through a first-order filter of time constant CUE_TRIM_TAU
 *      (initialised to it); on the ground the trim shall be forgotten. The detent shall be at the
 *      trim collective once one is held.
 * @llr LLR-FCS-CUE-008 Otherwise (NR governing in autorotation, no trim held) the detent shall be
 *      negative (no detent).
 * @trace HLR-FCS-193
 */
static void detent(fcs_p0_t *p0, hal_inceptor_cue_t *c)
{
    fcs_cue_state_t *s = &p0->cue;
    const fcs_nav_t *n = &p0->nav;
    fcs_heave_mode_t hm = p0->guid.heave_mode;
    float coll = p0->claw_out.axis[AXIS_COLL]; /* rules: allow TYPES -- until azos_types.h */

    c->coll_detent = -1.0f;
    if (p0->v.wow) {
        s->trim_ok = false;
    } else if ((hm == HV_DIRECT) && n->alt_ok && (fcs_absf(n->hdot) < CUE_TRIM_HDOT) &&
               (fcs_absf(n->phi) < CUE_TRIM_PHI)) {
        if (!s->trim_ok) {
            s->trim_coll = coll;
            s->trim_ok = true;
        }
        s->trim_coll += (coll - s->trim_coll) * (FCS_DT / CUE_TRIM_TAU);
    } else {
        /* keep the trim learned so far */
    }
    if ((p0->guid.law == LAW_NORMAL) &&
        ((hm == HV_GROUND) || (hm == HV_VSPEED) || (hm == HV_ALT_HOLD))) {
        c->coll_detent = FCS_LEVER_DETENT_POS;
    } else if ((hm == HV_DIRECT) && s->trim_ok) {
        c->coll_detent = fcs_clamp(s->trim_coll, 0.0f, 1.0f);
    } else {
        /* no detent */
    }
}

/**
 * @brief Add one shaker condition.
 *
 * @llr LLR-FCS-CUE-015 shake_add shall raise the shaker level to the condition's level when that
 *      is larger and set the condition's source bit when its level is above 0.
 * @trace HLR-FCS-194
 */
static void shake_add(hal_inceptor_cue_t *c, float level, uint8_t bit) /* rules: allow TYPES -- until azos_types.h */
{
    if (level > c->shaker) {
        c->shaker = level;
    }
    if (level > 0.0f) {
        c->shaker_src = (uint8_t)(c->shaker_src | bit); /* rules: allow TYPES -- until azos_types.h */
    }
}

/**
 * @brief Cyclic and pedal shaker at the envelope limits.
 *
 * @llr LLR-FCS-CUE-009 On the ground the shaker level shall be 0 with no source.
 * @llr LLR-FCS-CUE-016 Airborne with valid attitude, the bank and pitch conditions shall ramp
 *      (LLR-FCS-CUE-010) from CUE_ENV_ONSET x the limit to the limit + CUE_ENV_OVER, the limits
 *      being those of the NORMAL law (FCS_ENV_PHI_LIM_FWD, FCS_ENV_THETA_LIM_FWD in forward
 *      flight, FCS_ENV_PHI_LIM_TRC, FCS_ENV_THETA_LIM_TRC at low speed) and CUE_PHI_LIM_DIRECT,
 *      CUE_THETA_LIM_DIRECT in the DEGRADED and DIRECT laws.
 * @llr LLR-FCS-CUE-017 With valid air data and an airspeed of at least CUE_IAS_VALID the speed
 *      condition shall ramp from CUE_VNE_ONSET to CUE_VNE; with a valid rotor speed the low-rotor
 *      condition shall ramp from CUE_NR_ONSET down to CUE_NR_FULL.
 * @llr LLR-FCS-CUE-018 With valid velocity and altitude, and the height above ground invalid or
 *      above CUE_VRS_MIN_AGL, the vortex-ring condition shall be the descent-rate ramp from
 *      CUE_VRS_SINK_ONSET to CUE_VRS_SINK_FULL times the ground-speed ramp from
 *      CUE_VRS_SPD_CLEAR down to CUE_VRS_SPD_FULL.
 * @llr LLR-FCS-CUE-019 Airborne without valid attitude or air data, the navigation-data cue fault
 *      (CUE_FLT_NAV) shall be set.
 * @trace HLR-FCS-194, HLR-FCS-196, HLR-FCS-197
 */
static void shaker(fcs_p0_t *p0, hal_inceptor_cue_t *c)
{
    const fcs_nav_t *n = &p0->nav;
    c->shaker = 0.0f;
    c->shaker_src = 0u;
    if (!p0->v.wow) {
        if (!n->att_ok || !p0->v.ok[SG_AIR]) {
            p0->cue.fault = (uint8_t)(p0->cue.fault | CUE_FLT_NAV); /* rules: allow TYPES -- until azos_types.h */
        }
        if (n->att_ok) {
            float phi_lim = CUE_PHI_LIM_DIRECT; /* rules: allow TYPES -- until azos_types.h */
            float theta_lim = CUE_THETA_LIM_DIRECT; /* rules: allow TYPES -- until azos_types.h */
            if (p0->guid.law == LAW_NORMAL) {
                phi_lim = p0->fwd_mode ? FCS_ENV_PHI_LIM_FWD : FCS_ENV_PHI_LIM_TRC;
                theta_lim = p0->fwd_mode ? FCS_ENV_THETA_LIM_FWD : FCS_ENV_THETA_LIM_TRC;
            }
            shake_add(c, ramp(fcs_absf(n->phi), CUE_ENV_ONSET * phi_lim, phi_lim + CUE_ENV_OVER),
                      (uint8_t)HAL_CUE_SRC_BANK); /* rules: allow TYPES -- until azos_types.h */
            shake_add(c, ramp(fcs_absf(n->theta), CUE_ENV_ONSET * theta_lim, theta_lim + CUE_ENV_OVER),
                      (uint8_t)HAL_CUE_SRC_PITCH); /* rules: allow TYPES -- until azos_types.h */
        }
        if (p0->v.ok[SG_AIR] && (n->ias >= CUE_IAS_VALID)) {
            shake_add(c, ramp(n->ias, CUE_VNE_ONSET, CUE_VNE), (uint8_t)HAL_CUE_SRC_SPEED); /* rules: allow TYPES -- until azos_types.h */
        }
        if (p0->v.ok[SG_NR]) {
            shake_add(c, ramp(p0->v.nr, CUE_NR_ONSET, CUE_NR_FULL), (uint8_t)HAL_CUE_SRC_NR_LOW); /* rules: allow TYPES -- until azos_types.h */
        }
        if (n->vel_ok && n->alt_ok && (!n->agl_ok || (n->agl > CUE_VRS_MIN_AGL))) {
            shake_add(c, ramp(-n->hdot, CUE_VRS_SINK_ONSET, CUE_VRS_SINK_FULL) *
                             ramp(n->gs, CUE_VRS_SPD_CLEAR, CUE_VRS_SPD_FULL),
                      (uint8_t)HAL_CUE_SRC_VRS); /* rules: allow TYPES -- until azos_types.h */
        }
    }
}

/**
 * @brief Compute this lane's tactile cues (guidance process, every minor frame).
 *
 * @llr LLR-FCS-CUE-020 fcs_cue_compute shall clear the engine-data and navigation-data cue
 *      faults and, in the phases of LLR-FCS-CUE-013, give an invalid cue at rest: soft stop 1,
 *      no detent, shaker 0, no sources, with the soft-stop filter and the trim reset.
 * @llr LLR-FCS-CUE-021 In the other phases it shall compute the soft stop, the detent and the
 *      shaker and mark the cue valid.
 * @trace HLR-FCS-190, HLR-FCS-196
 */
void fcs_cue_compute(fcs_p0_t *p0)
{
    fcs_cue_state_t *s = &p0->cue;
    hal_inceptor_cue_t *c = &s->own;
    s->fault = (uint8_t)(s->fault & CUE_FLT_WRITE); /* rules: allow TYPES -- until azos_types.h */
    (void)memset(c, 0, sizeof(*c));
    if (cue_inactive_phase(p0->phase)) {
        c->coll_stop = 1.0f;
        c->coll_detent = -1.0f;
        c->valid = false;
        s->stop_init = false;
        s->trim_ok = false;
    } else {
        soft_stop(p0, c);
        detent(p0, c);
        shaker(p0, c);
        c->valid = true;
    }
}

/**
 * @brief Put this lane's cue in its command message.
 *
 * @llr LLR-FCS-CUE-022 fcs_cue_pack shall copy the soft stop, detent and shaker level to the
 *      cue values of the command message, the shaker sources and the limit source to their
 *      fields, and set CUE_FLAG_VALID and CUE_FLAG_OEI from the cue.
 * @trace HLR-FCS-195
 */
void fcs_cue_pack(const fcs_p0_t *p0, ccdl_cmd_msg_t *m)
{
    const hal_inceptor_cue_t *c = &p0->cue.own;
    m->cue[CUE_V_STOP] = c->coll_stop;
    m->cue[CUE_V_DETENT] = c->coll_detent;
    m->cue[CUE_V_SHAKER] = c->shaker;
    m->cue_src = c->shaker_src;
    m->cue_stop = c->stop_src;
    m->cue_flags = (uint8_t)((c->valid ? CUE_FLAG_VALID : 0u) | (c->oei ? CUE_FLAG_OEI : 0u)); /* rules: allow TYPES -- until azos_types.h */
}

/**
 * @brief Bit-by-bit majority of a byte over the lanes taking part.
 *
 * @llr LLR-FCS-CUE-023 vote_bits shall set each bit of the result that is set in more than half
 *      of the lanes taking part (LLR-FCS-VOT-004).
 * @trace HLR-FCS-195
 */
static uint8_t vote_bits(const uint8_t v[HAL_LANES], const bool use[HAL_LANES]) /* rules: allow TYPES -- until azos_types.h */
{
    uint8_t out = 0u; /* rules: allow TYPES -- until azos_types.h */
    uint8_t b; /* rules: allow TYPES -- until azos_types.h */
    uint8_t j; /* rules: allow TYPES -- until azos_types.h */
    for (b = 0u; b < CUE_BYTE_BITS; b++) {
        uint8_t mask = (uint8_t)(1u << b); /* rules: allow TYPES -- until azos_types.h */
        bool bit[HAL_LANES]; /* rules: allow TYPES -- until azos_types.h */
        for (j = 0u; j < HAL_LANES; j++) {
            bit[j] = ((v[j] & mask) != 0u);
        }
        if (fcs_vote_majority(bit, use)) {
            out = (uint8_t)(out | mask); /* rules: allow TYPES -- until azos_types.h */
        }
    }
    return out;
}

/**
 * @brief Vote the cues of the lanes and drive the inceptor-feel hardware (output process).
 *
 * @llr LLR-FCS-CUE-024 fcs_cue_output shall vote each cue value (LLR-FCS-VOT-001) over the lanes
 *      taking part in the servo vote (LLR-FCS-OUT-003), the shaker sources and flags bit by bit
 *      (LLR-FCS-CUE-023), and take the limit source of the lane whose soft stop is closest to
 *      the voted one; with no lane taking part it shall use this lane's own cue.
 * @llr LLR-FCS-CUE-025 It shall write the voted cue through the HAL inceptor-cue output and set
 *      the output cue fault (CUE_FLT_WRITE) when the HAL does not return HAL_OK, clearing it
 *      otherwise.
 * @trace HLR-FCS-190, HLR-FCS-195, HLR-FCS-197, HLR-HAL-050
 */
void fcs_cue_output(fcs_lane_t *l, const bool use[HAL_LANES]) /* rules: allow TYPES -- until azos_types.h */
{
    fcs_p0_t *p0 = &l->p0;
    fcs_cue_state_t *s = &p0->cue;
    hal_inceptor_cue_t *v = &s->voted;
    float val[CUE_V_COUNT]; /* rules: allow TYPES -- until azos_types.h */
    uint8_t src[HAL_LANES]; /* rules: allow TYPES -- until azos_types.h */
    uint8_t flg[HAL_LANES]; /* rules: allow TYPES -- until azos_types.h */
    uint8_t fv; /* rules: allow TYPES -- until azos_types.h */
    uint8_t n = 0u; /* rules: allow TYPES -- until azos_types.h */
    uint8_t k; /* rules: allow TYPES -- until azos_types.h */
    uint8_t j; /* rules: allow TYPES -- until azos_types.h */

    for (k = 0u; k < (uint8_t)CUE_V_COUNT; k++) { /* rules: allow TYPES -- until azos_types.h */
        float col[HAL_LANES]; /* rules: allow TYPES -- until azos_types.h */
        for (j = 0u; j < HAL_LANES; j++) {
            col[j] = p0->rx_cmd[j].cue[k];
        }
        val[k] = fcs_vote_value(col, use, false, &n);
    }
    if (n == 0u) {
        *v = s->own;
    } else {
        float best = 0.0f; /* rules: allow TYPES -- until azos_types.h */
        bool have = false; /* rules: allow TYPES -- until azos_types.h */
        v->coll_stop = val[CUE_V_STOP];
        v->coll_detent = val[CUE_V_DETENT];
        v->shaker = val[CUE_V_SHAKER];
        for (j = 0u; j < HAL_LANES; j++) {
            src[j] = p0->rx_cmd[j].cue_src;
            flg[j] = p0->rx_cmd[j].cue_flags;
            if (use[j]) {
                float d = fcs_absf(p0->rx_cmd[j].cue[CUE_V_STOP] - v->coll_stop); /* rules: allow TYPES -- until azos_types.h */
                if (!have || (d < best)) {
                    best = d;
                    have = true;
                    v->stop_src = p0->rx_cmd[j].cue_stop;
                }
            }
        }
        v->shaker_src = vote_bits(src, use);
        fv = vote_bits(flg, use);
        v->valid = ((fv & CUE_FLAG_VALID) != 0u);
        v->oei = ((fv & CUE_FLAG_OEI) != 0u);
    }
    if ((l->hal->ops->inceptor_cue_write != NULL) &&
        (l->hal->ops->inceptor_cue_write(l->hal->ctx, v) != HAL_OK)) {
        s->fault = (uint8_t)(s->fault | CUE_FLT_WRITE); /* rules: allow TYPES -- until azos_types.h */
    } else {
        s->fault = (uint8_t)(s->fault & (uint8_t)~CUE_FLT_WRITE); /* rules: allow TYPES -- until azos_types.h */
    }
}
