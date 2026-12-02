/**
 * @file claw_a.c
 * @brief Lane A control law: single-precision floating point, parallel-form PI loops with
 *        forward-Euler integration.
 *
 * The three lanes implement the same control-law requirements (HLR-FCS-040 to HLR-FCS-047)
 * with dissimilar designs: lane A (this file), lane B (fixed point, claw_b.c) and lane C
 * (state space with trapezoidal integration, claw_c.c).
 */
#include <string.h>

#include "fcs_claw_params.h"
#include "fcs_internal.h"
#include "fcs_util.h"

/* Gains, limits and mixing of the common control-law specification: fcs_claw_params.h
 * (params/fcs_claw.ini, docs/design/control-law-design.md section 3.8). */
#define A_FADE (1.0f - FCS_DT) /**< Transition fader decay per frame (1 s time constant). */

/** Lane A state. */
typedef struct {
    azos_f32 ip, ir, iy, ih;        /**< Integrators: pitch, roll, yaw, heave. */
    azos_f32 fade[AXIS_COUNT];      /**< Transition offsets per axis. */
    azos_f32 prev_axis[AXIS_COUNT]; /**< Axis outputs of the last frame. */
    fcs_law_t prev_law;             /**< Law of the last frame. */
    azos_bool prev_ground;          /**< On the ground in the last frame. */
    azos_bool started;              /**< At least one step run. */
    azos_bool prev_yaw_off;         /**< Yaw loop off in the last frame. */
    azos_f32 hv_lent;               /**< Proportional term the collective limit has taken off the heave integrator. */
    azos_f32 hv_lim;                /**< Collective limit when it last took something off. */
} claw_a_t;

/**
 * @brief Reset lane A's control-law state.
 *
 * @llr LLR-FCS-CLA-001 claw_a_init shall clear every state and set the heave integrator to the
 *      ground collective.
 * @trace HLR-FCS-041
 */
static void claw_a_init(void *state)
{
    claw_a_t *s = (claw_a_t *)state;
    (void)memset(s, 0, sizeof(*s));
    s->ih = CLAW_FLAT_PITCH;
}

/**
 * @brief Set lane A's integrators to the cross-lane equalised values.
 *
 * @llr LLR-FCS-CLA-002 claw_a_equalize shall set the pitch, roll, yaw and heave integrators to
 *      the given values.
 * @trace HLR-FCS-017
 */
static void claw_a_equalize(void *state, const azos_f32 integ[INT_COUNT])
{
    claw_a_t *s = (claw_a_t *)state;
    s->ip = integ[INT_PITCH];
    s->ir = integ[INT_ROLL];
    s->iy = integ[INT_YAW];
    s->ih = integ[INT_HEAVE];
}

/**
 * @brief Heave axis of lane A.
 *
 * @llr LLR-FCS-CLA-003 Heave GROUND shall move the heave integrator toward the ground collective at
 *      CLAW_GROUND_SLEW per second and output it; DIRECT shall output the lever; NR_GOV shall
 *      integrate CLAW_KINR x (rotor speed - CLAW_NR_REF) and output the integrator plus CLAW_KNR
 *      x (rotor speed - CLAW_NR_REF) plus the collective bias; ALT_HOLD and VSPEED shall integrate
 *      CLAW_KIH x vertical-speed error limited to +-CLAW_HV_ERR_MAX (plus CLAW_GROUND_RAMP per
 *      second while on the ground and climbing) and output the integrator plus CLAW_KH x error.
 * @llr LLR-FCS-CLA-004 The collective shall be limited to 0..collective limit. The heave
 *      integrator shall be limited to 0..1 and, when the collective before this limit is above
 *      the collective limit, lowered by the excess (not below 0), so that the integrator plus
 *      the proportional term is at the limit; a collective at or below the limit shall leave
 *      the integrator unchanged.
 * @llr LLR-FCS-CLA-240 In ALT_HOLD and VSPEED the law shall keep the amount that the collective
 *      limit has taken off the heave integrator (the lent amount) and the limit at which it last
 *      did. Before the limit is applied, while an amount is lent and the collective is below
 *      that limit, the integrator shall be raised by the difference, at most by the lent
 *      amount, which is reduced by as much, and the collective recomputed; an excess over the
 *      present limit shall then be added to the lent amount as it comes off the integrator
 *      (LLR-FCS-CLA-004). The lent amount shall never exceed the positive part of the
 *      proportional term, and shall be 0 in the other heave modes.
 * @trace HLR-FCS-036, HLR-FCS-039, HLR-FCS-040, HLR-FCS-044, HLR-FCS-200, HLR-FCS-201, HLR-FCS-246
 */
static azos_f32 heave_a(claw_a_t *s, const fcs_claw_in_t *in)
{
    azos_f32 coll;
    azos_f32 e;
    azos_f32 pp = 0.0f; /* positive part of the proportional term (ALT_HOLD, VSPEED) */
    azos_bool vs_law = false;
    switch (in->heave_mode) {
    case HV_GROUND:
        s->ih = fcs_rate_limit(CLAW_FLAT_PITCH, s->ih, CLAW_GROUND_SLEW * FCS_DT);
        coll = s->ih;
        break;
    case HV_DIRECT:
        coll = in->lever;
        s->ih = in->lever;
        break;
    case HV_NR_GOV:
        e = in->nr - CLAW_NR_REF;
        s->ih += CLAW_KINR * e * FCS_DT;
        s->ih = fcs_clamp(s->ih, 0.0f, 1.0f);
        coll = s->ih + (CLAW_KNR * e) + in->coll_bias;
        break;
    case HV_ALT_HOLD:
    case HV_VSPEED:
    default:
        e = fcs_clamp(in->hdot_cmd - in->hdot, -CLAW_HV_ERR_MAX, CLAW_HV_ERR_MAX);
        s->ih += CLAW_KIH * e * FCS_DT;
        if (in->on_ground && (in->hdot_cmd > 0.0f)) {
            s->ih += CLAW_GROUND_RAMP * FCS_DT;
        }
        s->ih = fcs_clamp(s->ih, 0.0f, 1.0f);
        coll = s->ih + (CLAW_KH * e);
        vs_law = true;
        pp = (e > 0.0f) ? (CLAW_KH * e) : 0.0f;
        if ((s->hv_lent > 0.0f) && (coll < s->hv_lim)) {
            /* The demand comes off the limit. While limited, back-calculation kept the integrator
               below the limit by the proportional term; give that back as the term falls, or the
               collective would start again from the limit less twice that term (HLR-FCS-246). */
            azos_f32 give = s->hv_lim - coll;
            if (give > s->hv_lent) {
                give = s->hv_lent;
            }
            s->ih = fcs_clamp(s->ih + give, 0.0f, 1.0f);
            s->hv_lent -= give;
            coll = s->ih + (CLAW_KH * e);
        }
        break;
    }
    if (!vs_law) {
        s->hv_lent = 0.0f;
    } else if (coll > in->coll_max) {
        s->hv_lent += coll - in->coll_max;
        s->hv_lim = in->coll_max;
    } else {
        /* within the limit: nothing more is lent */
    }
    if (s->hv_lent > pp) {
        s->hv_lent = pp;
    }
    if (coll > in->coll_max) {
        /* Back-calculation: only the excess comes off the integrator. The collective limit
           follows the present collective, so clamping the integrator to it would also take the
           proportional term off every frame and run the collective down (HLR-FCS-200). */
        s->ih = fcs_clamp(s->ih - (coll - in->coll_max), 0.0f, 1.0f);
    }
    return fcs_clamp(coll, 0.0f, in->coll_max);
}

/**
 * @brief One step of lane A's control law.
 *
 * @llr LLR-FCS-CLA-005 In NORMAL law in flight, the pitch output shall be -(CLAW_KTH
 *      e_theta + I_p - CLAW_KQ q) and the roll output CLAW_KPH e_phi + I_r - CLAW_KP p, with I_p
 *      and I_r integrating CLAW_KITH e_theta and CLAW_KIPH e_phi, limited to +-CLAW_INT_ATT.
 * @llr LLR-FCS-CLA-006 In DEGRADED law the pitch output shall be -(CLAW_KQR (q_cmd - q) + I_p)
 *      and the roll output CLAW_KPR (p_cmd - p) + I_r, with I_p and I_r integrating CLAW_KIQR and
 *      CLAW_KIPR times the rate errors.
 * @llr LLR-FCS-CLA-007 Except in DIRECT law and on the ground, the pedal output shall be the
 *      feedforward -CLAW_KPED_FF (collective - CLAW_COLL_MID) plus CLAW_KR (r_cmd - r) plus I_y,
 *      with I_y integrating CLAW_KIR times the error, limited to +-CLAW_INT_YAW.
 * @llr LLR-FCS-CLA-008 On the ground in NORMAL law, the pitch, roll and yaw integrators shall be
 *      zero and the outputs CLAW_GROUND_STICK x stick (pitch, roll) and the pedal feedforward plus
 *      CLAW_KDIR x pedal (yaw).
 * @llr LLR-FCS-CLA-009 In DIRECT law the outputs shall be CLAW_KDIR x stick plus rate damping
 *      (CLAW_KQD q, -CLAW_KPD p, -CLAW_KRD r) when rates are valid, the pedal feedforward on yaw,
 *      and zero integrators.
 * @llr LLR-FCS-CLA-242 In the heave mode NR_GOV (autorotation) the pedal feedforward shall be zero.
 * @llr LLR-FCS-CLA-241 With the yaw loop off (tail rotor drive failed), in every law and on the
 *      ground, the yaw integrator shall be zero and the pedal output zero (tail servo at
 *      mid-travel); a change of that input shall start the transition offsets of
 *      LLR-FCS-CLA-010.
 * @llr LLR-FCS-CLA-010 On a change of law or of weight on wheels, the difference between the
 *      previous output and the new axis output shall be kept as an offset that decays by
 *      A_FADE per frame.
 * @llr LLR-FCS-CLA-011 Axis outputs shall be limited to -1..1 (collective 0..1) and mixed:
 *      fwd = z0 - CLAW_MIX_CYC lon, left = z0 + CLAW_MIX_CYC lat, right = z0 - CLAW_MIX_CYC lat,
 *      tail = pedal, with z0 = CLAW_MIX_COLL (CLAW_COLL_SCALE coll - 1), each limited to -1..1;
 *      while rigging, the servo outputs shall be the rigging commands.
 * @trace HLR-FCS-041, HLR-FCS-042, HLR-FCS-043, HLR-FCS-044, HLR-FCS-045, HLR-FCS-046, HLR-FCS-233
 */
static void claw_a_step(void *state, const fcs_claw_in_t *in, fcs_claw_out_t *out)
{
    claw_a_t *s = (claw_a_t *)state;
    azos_f32 ax[AXIS_COUNT];
    azos_f32 ped_ff;
    azos_f32 e;
    azos_u8 i;

    ax[AXIS_COLL] = heave_a(s, in);
    ped_ff = -CLAW_KPED_FF * (ax[AXIS_COLL] - CLAW_COLL_MID);
    if (in->heave_mode == HV_NR_GOV) {
        ped_ff = 0.0f; /* autorotation: the collective brings no engine torque to balance */
    }

    if (in->law == LAW_DIRECT) {
        s->ip = 0.0f;
        s->ir = 0.0f;
        s->iy = 0.0f;
        ax[AXIS_LON] = CLAW_KDIR * in->stick_lon;
        ax[AXIS_LAT] = CLAW_KDIR * in->stick_lat;
        ax[AXIS_PED] = (CLAW_KDIR * in->pedal) + ped_ff;
        if (in->rates_ok) {
            ax[AXIS_LON] += CLAW_KQD * in->q;
            ax[AXIS_LAT] -= CLAW_KPD * in->p;
            ax[AXIS_PED] -= CLAW_KRD * in->r;
        }
    } else if (in->on_ground && (in->law == LAW_NORMAL)) {
        s->ip = 0.0f;
        s->ir = 0.0f;
        s->iy = 0.0f;
        ax[AXIS_LON] = CLAW_GROUND_STICK * in->stick_lon;
        ax[AXIS_LAT] = CLAW_GROUND_STICK * in->stick_lat;
        ax[AXIS_PED] = ped_ff + (CLAW_KDIR * in->pedal);
    } else {
        if (in->law == LAW_DEGRADED) {
            e = in->q_cmd - in->q;
            s->ip = fcs_clamp(s->ip + (CLAW_KIQR * e * FCS_DT), -CLAW_INT_ATT, CLAW_INT_ATT);
            ax[AXIS_LON] = -((CLAW_KQR * e) + s->ip);
            e = in->p_cmd - in->p;
            s->ir = fcs_clamp(s->ir + (CLAW_KIPR * e * FCS_DT), -CLAW_INT_ATT, CLAW_INT_ATT);
            ax[AXIS_LAT] = (CLAW_KPR * e) + s->ir;
        } else {
            e = in->theta_cmd - in->theta;
            s->ip = fcs_clamp(s->ip + (CLAW_KITH * e * FCS_DT), -CLAW_INT_ATT, CLAW_INT_ATT);
            ax[AXIS_LON] = -((CLAW_KTH * e) + s->ip - (CLAW_KQ * in->q));
            e = in->phi_cmd - in->phi;
            s->ir = fcs_clamp(s->ir + (CLAW_KIPH * e * FCS_DT), -CLAW_INT_ATT, CLAW_INT_ATT);
            ax[AXIS_LAT] = (CLAW_KPH * e) + s->ir - (CLAW_KP * in->p);
        }
        e = in->r_cmd - in->r;
        s->iy = fcs_clamp(s->iy + (CLAW_KIR * e * FCS_DT), -CLAW_INT_YAW, CLAW_INT_YAW);
        ax[AXIS_PED] = ped_ff + (CLAW_KR * e) + s->iy;
    }

    if (in->yaw_off) {
        /* tail rotor drive failed: no yaw loop to wind up, the tail servo at mid-travel */
        s->iy = 0.0f;
        ax[AXIS_PED] = 0.0f;
    }
    if (s->started && ((in->law != s->prev_law) || (in->on_ground != s->prev_ground) ||
                       (in->yaw_off != s->prev_yaw_off))) {
        for (i = 0u; i < AXIS_COUNT; i++) {
            s->fade[i] = (s->prev_axis[i] + s->fade[i]) - ax[i];
        }
    }
    for (i = 0u; i < AXIS_COUNT; i++) {
        s->fade[i] *= A_FADE;
        s->prev_axis[i] = ax[i];
        ax[i] += s->fade[i];
    }
    s->prev_law = in->law;
    s->prev_ground = in->on_ground;
    s->prev_yaw_off = in->yaw_off;
    s->started = true;

    ax[AXIS_COLL] = fcs_clamp(ax[AXIS_COLL], 0.0f, 1.0f);
    ax[AXIS_LON] = fcs_clamp(ax[AXIS_LON], -1.0f, 1.0f);
    ax[AXIS_LAT] = fcs_clamp(ax[AXIS_LAT], -1.0f, 1.0f);
    ax[AXIS_PED] = fcs_clamp(ax[AXIS_PED], -1.0f, 1.0f);
    for (i = 0u; i < AXIS_COUNT; i++) {
        out->axis[i] = ax[i];
    }
    {
        azos_f32 z0 = CLAW_MIX_COLL * ((CLAW_COLL_SCALE * ax[AXIS_COLL]) - 1.0f);
        out->servo[HAL_ACT_FWD] = fcs_clamp(z0 - (CLAW_MIX_CYC * ax[AXIS_LON]), -1.0f, 1.0f);
        out->servo[HAL_ACT_LEFT] = fcs_clamp(z0 + (CLAW_MIX_CYC * ax[AXIS_LAT]), -1.0f, 1.0f);
        out->servo[HAL_ACT_RIGHT] = fcs_clamp(z0 - (CLAW_MIX_CYC * ax[AXIS_LAT]), -1.0f, 1.0f);
        out->servo[HAL_ACT_TAIL] = ax[AXIS_PED];
    }
    if (in->rig_active) {
        for (i = 0u; i < HAL_ACTS; i++) {
            out->servo[i] = fcs_clamp(in->rig[i], -1.0f, 1.0f);
        }
    }
    out->integ[INT_PITCH] = s->ip;
    out->integ[INT_ROLL] = s->ir;
    out->integ[INT_YAW] = s->iy;
    out->integ[INT_HEAVE] = s->ih;
}

/** Lane A implementation. */
const fcs_claw_ops_t fcs_claw_a = {
    "A: float, parallel PI, forward Euler", claw_a_init, claw_a_step, claw_a_equalize
};
