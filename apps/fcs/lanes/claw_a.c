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

#include "fcs_internal.h"
#include "fcs_util.h"

/* Gains (common control-law specification, see docs/do178c/SDD-LLR.md, section "Control law"). */
#define A_KTH 3.3f     /**< Pitch attitude gain. */
#define A_KITH 1.0f    /**< Pitch attitude integral gain. */
#define A_KQ 1.43f     /**< Pitch rate damping. */
#define A_KPH 2.41f    /**< Roll attitude gain. */
#define A_KIPH 0.7f    /**< Roll attitude integral gain. */
#define A_KP 0.535f    /**< Roll rate damping. */
#define A_KR 1.0f      /**< Yaw rate gain. */
#define A_KIR 1.5f     /**< Yaw rate integral gain. */
#define A_KPED_FF 0.6f /**< Collective-to-pedal feedforward. */
#define A_KH 0.06f     /**< Vertical-speed gain. */
#define A_KIH 0.04f    /**< Vertical-speed integral gain. */
#define A_GROUND_RAMP 0.25f /**< Take-off collective ramp, 1/s. */
#define A_FLAT_PITCH 0.05f  /**< Ground collective. */
#define A_KNR 0.02f    /**< Rotor-speed proportional gain, per %. */
#define A_KINR 0.01f   /**< Rotor-speed integral gain, per % s. */
#define A_KQR 0.8f     /**< Degraded pitch-rate gain. */
#define A_KIQR 1.0f    /**< Degraded pitch-rate integral gain. */
#define A_KPR 0.4f     /**< Degraded roll-rate gain. */
#define A_KIPR 0.8f    /**< Degraded roll-rate integral gain. */
#define A_KDIR 0.6f    /**< Direct-law stick gain. */
#define A_KQD 0.5f     /**< Direct-law pitch damping. */
#define A_KPD 0.3f     /**< Direct-law roll damping. */
#define A_KRD 0.5f     /**< Direct-law yaw damping. */
#define A_INT_ATT 0.5f /**< Pitch and roll integrator limit. */
#define A_INT_YAW 0.8f /**< Yaw integrator limit. */
#define A_FADE (1.0f - FCS_DT) /**< Transition fader decay per frame (1 s time constant). */
#define HV_ERR_MAX 4.0f /**< Largest vertical-speed error used by the heave loop, m/s. */

/** Lane A state. */
typedef struct {
    azos_f32 ip, ir, iy, ih;      /**< Integrators: pitch, roll, yaw, heave. */
    azos_f32 fade[4];             /**< Transition offsets per axis. */
    azos_f32 prev_axis[4];        /**< Axis outputs of the last frame. */
    fcs_law_t prev_law;        /**< Law of the last frame. */
    azos_bool prev_ground;          /**< On the ground in the last frame. */
    azos_bool started;              /**< At least one step run. */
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
    s->ih = A_FLAT_PITCH;
}

/**
 * @brief Set lane A's integrators to the cross-lane equalised values.
 *
 * @llr LLR-FCS-CLA-002 claw_a_equalize shall set the pitch, roll, yaw and heave integrators to
 *      the given values.
 * @trace HLR-FCS-017
 */
static void claw_a_equalize(void *state, const azos_f32 integ[4])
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
 * @llr LLR-FCS-CLA-003 Heave GROUND shall move the heave integrator toward the ground
 *      collective at 0.3 per second and output it; DIRECT shall output the lever; NR_GOV shall
 *      integrate A_KINR x (rotor speed - 100) and output the integrator plus A_KNR x (rotor
 *      speed - 100) plus the collective bias; ALT_HOLD and VSPEED shall integrate A_KIH x
 *      vertical-speed error limited to +-HV_ERR_MAX (plus A_GROUND_RAMP per second while on
 *      the ground and climbing) and output the integrator plus A_KH x error.
 * @llr LLR-FCS-CLA-004 The collective shall be limited to 0..collective limit. The heave
 *      integrator shall be limited to 0..1 and, when the collective before this limit is above
 *      the collective limit, lowered by the excess (not below 0), so that the integrator plus
 *      the proportional term is at the limit; a collective at or below the limit shall leave
 *      the integrator unchanged.
 * @trace HLR-FCS-036, HLR-FCS-039, HLR-FCS-040, HLR-FCS-044, HLR-FCS-200, HLR-FCS-201
 */
static azos_f32 heave_a(claw_a_t *s, const fcs_claw_in_t *in)
{
    azos_f32 coll;
    azos_f32 e;
    switch (in->heave_mode) {
    case HV_GROUND:
        s->ih = fcs_rate_limit(A_FLAT_PITCH, s->ih, 0.3f * FCS_DT);
        coll = s->ih;
        break;
    case HV_DIRECT:
        coll = in->lever;
        s->ih = in->lever;
        break;
    case HV_NR_GOV:
        e = in->nr - 100.0f;
        s->ih += A_KINR * e * FCS_DT;
        s->ih = fcs_clamp(s->ih, 0.0f, 1.0f);
        coll = s->ih + (A_KNR * e) + in->coll_bias;
        break;
    case HV_ALT_HOLD:
    case HV_VSPEED:
    default:
        e = fcs_clamp(in->hdot_cmd - in->hdot, -HV_ERR_MAX, HV_ERR_MAX);
        s->ih += A_KIH * e * FCS_DT;
        if (in->on_ground && (in->hdot_cmd > 0.0f)) {
            s->ih += A_GROUND_RAMP * FCS_DT;
        }
        s->ih = fcs_clamp(s->ih, 0.0f, 1.0f);
        coll = s->ih + (A_KH * e);
        break;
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
 * @llr LLR-FCS-CLA-005 In NORMAL law in flight, the pitch output shall be
 *      -(A_KTH e_theta + I_p - A_KQ q) and the roll output A_KPH e_phi + I_r - A_KP p, with
 *      I_p and I_r integrating A_KITH e_theta and A_KIPH e_phi, limited to +-A_INT_ATT.
 * @llr LLR-FCS-CLA-006 In DEGRADED law the pitch output shall be -(A_KQR (q_cmd - q) + I_p)
 *      and the roll output A_KPR (p_cmd - p) + I_r, with I_p and I_r integrating A_KIQR and
 *      A_KIPR times the rate errors.
 * @llr LLR-FCS-CLA-007 Except in DIRECT law and on the ground, the pedal output shall be the
 *      feedforward -A_KPED_FF (collective - 0.5) plus A_KR (r_cmd - r) plus I_y, with I_y
 *      integrating A_KIR times the error, limited to +-A_INT_YAW.
 * @llr LLR-FCS-CLA-008 On the ground in NORMAL law, the pitch, roll and yaw integrators shall
 *      be zero and the outputs 0.3 x stick (pitch, roll) and the pedal feedforward plus
 *      A_KDIR x pedal (yaw).
 * @llr LLR-FCS-CLA-009 In DIRECT law the outputs shall be A_KDIR x stick plus rate damping
 *      (A_KQD q, -A_KPD p, -A_KRD r) when rates are valid, the pedal feedforward on yaw, and
 *      zero integrators.
 * @llr LLR-FCS-CLA-010 On a change of law or of weight on wheels, the difference between the
 *      previous output and the new axis output shall be kept as an offset that decays by
 *      A_FADE per frame.
 * @llr LLR-FCS-CLA-011 Axis outputs shall be limited to -1..1 (collective 0..1) and mixed:
 *      fwd = z0 - 0.4 lon, left = z0 + 0.4 lat, right = z0 - 0.4 lat, tail = pedal, with
 *      z0 = 0.6 (2 coll - 1), each limited to -1..1; while rigging, the servo outputs shall be
 *      the rigging commands.
 * @trace HLR-FCS-041, HLR-FCS-042, HLR-FCS-043, HLR-FCS-044, HLR-FCS-045, HLR-FCS-046
 */
static void claw_a_step(void *state, const fcs_claw_in_t *in, fcs_claw_out_t *out)
{
    claw_a_t *s = (claw_a_t *)state;
    azos_f32 ax[4];
    azos_f32 ped_ff;
    azos_f32 e;
    azos_u8 i;

    ax[AXIS_COLL] = heave_a(s, in);
    ped_ff = -A_KPED_FF * (ax[AXIS_COLL] - 0.5f);

    if (in->law == LAW_DIRECT) {
        s->ip = 0.0f;
        s->ir = 0.0f;
        s->iy = 0.0f;
        ax[AXIS_LON] = A_KDIR * in->stick_lon;
        ax[AXIS_LAT] = A_KDIR * in->stick_lat;
        ax[AXIS_PED] = (A_KDIR * in->pedal) + ped_ff;
        if (in->rates_ok) {
            ax[AXIS_LON] += A_KQD * in->q;
            ax[AXIS_LAT] -= A_KPD * in->p;
            ax[AXIS_PED] -= A_KRD * in->r;
        }
    } else if (in->on_ground && (in->law == LAW_NORMAL)) {
        s->ip = 0.0f;
        s->ir = 0.0f;
        s->iy = 0.0f;
        ax[AXIS_LON] = 0.3f * in->stick_lon;
        ax[AXIS_LAT] = 0.3f * in->stick_lat;
        ax[AXIS_PED] = ped_ff + (A_KDIR * in->pedal);
    } else {
        if (in->law == LAW_DEGRADED) {
            e = in->q_cmd - in->q;
            s->ip = fcs_clamp(s->ip + (A_KIQR * e * FCS_DT), -A_INT_ATT, A_INT_ATT);
            ax[AXIS_LON] = -((A_KQR * e) + s->ip);
            e = in->p_cmd - in->p;
            s->ir = fcs_clamp(s->ir + (A_KIPR * e * FCS_DT), -A_INT_ATT, A_INT_ATT);
            ax[AXIS_LAT] = (A_KPR * e) + s->ir;
        } else {
            e = in->theta_cmd - in->theta;
            s->ip = fcs_clamp(s->ip + (A_KITH * e * FCS_DT), -A_INT_ATT, A_INT_ATT);
            ax[AXIS_LON] = -((A_KTH * e) + s->ip - (A_KQ * in->q));
            e = in->phi_cmd - in->phi;
            s->ir = fcs_clamp(s->ir + (A_KIPH * e * FCS_DT), -A_INT_ATT, A_INT_ATT);
            ax[AXIS_LAT] = (A_KPH * e) + s->ir - (A_KP * in->p);
        }
        e = in->r_cmd - in->r;
        s->iy = fcs_clamp(s->iy + (A_KIR * e * FCS_DT), -A_INT_YAW, A_INT_YAW);
        ax[AXIS_PED] = ped_ff + (A_KR * e) + s->iy;
    }

    if (s->started && ((in->law != s->prev_law) || (in->on_ground != s->prev_ground))) {
        for (i = 0u; i < 4u; i++) {
            s->fade[i] = (s->prev_axis[i] + s->fade[i]) - ax[i];
        }
    }
    for (i = 0u; i < 4u; i++) {
        s->fade[i] *= A_FADE;
        s->prev_axis[i] = ax[i];
        ax[i] += s->fade[i];
    }
    s->prev_law = in->law;
    s->prev_ground = in->on_ground;
    s->started = true;

    ax[AXIS_COLL] = fcs_clamp(ax[AXIS_COLL], 0.0f, 1.0f);
    ax[AXIS_LON] = fcs_clamp(ax[AXIS_LON], -1.0f, 1.0f);
    ax[AXIS_LAT] = fcs_clamp(ax[AXIS_LAT], -1.0f, 1.0f);
    ax[AXIS_PED] = fcs_clamp(ax[AXIS_PED], -1.0f, 1.0f);
    for (i = 0u; i < 4u; i++) {
        out->axis[i] = ax[i];
    }
    {
        azos_f32 z0 = 0.6f * ((2.0f * ax[AXIS_COLL]) - 1.0f);
        out->servo[HAL_ACT_FWD] = fcs_clamp(z0 - (0.4f * ax[AXIS_LON]), -1.0f, 1.0f);
        out->servo[HAL_ACT_LEFT] = fcs_clamp(z0 + (0.4f * ax[AXIS_LAT]), -1.0f, 1.0f);
        out->servo[HAL_ACT_RIGHT] = fcs_clamp(z0 - (0.4f * ax[AXIS_LAT]), -1.0f, 1.0f);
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
