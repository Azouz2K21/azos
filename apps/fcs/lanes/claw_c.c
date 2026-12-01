/**
 * @file claw_c.c
 * @brief Lane C control law: state-space form with trapezoidal (Tustin) integration.
 *
 * Dissimilar from lanes A and B in structure: the four loops are written as one state vector
 * x (the integrators), an error vector e and gain vectors, so that each frame computes
 * x+ = x + Ki dt (e + e_prev) / 2 and y = Kp e + x - Kd w for all axes in a loop, with the law
 * selecting the gain set.
 */
#include <string.h>

#include "fcs_internal.h"
#include "fcs_util.h"

#define HV_ERR_MAX 4.0f /**< Largest vertical-speed error used by the heave loop, m/s. */

/** Gain set of one law: proportional, integral and damping gains per axis (pitch, roll, yaw). */
typedef struct {
    azos_f32 kp[3]; /**< Proportional gains. */
    azos_f32 ki[3]; /**< Integral gains. */
    azos_f32 kd[3]; /**< Rate damping gains. */
    azos_f32 lim[3]; /**< Integrator limits. */
} gainset_t;

/** NORMAL law: attitude loops for pitch and roll, rate loop for yaw. */
static const gainset_t k_normal = {
    { 3.3f, 2.41f, 1.0f }, { 1.0f, 0.7f, 1.5f }, { 1.43f, 0.535f, 0.0f }, { 0.5f, 0.5f, 0.8f }
};
/** DEGRADED law: rate loops. */
static const gainset_t k_degraded = {
    { 0.8f, 0.4f, 1.0f }, { 1.0f, 0.8f, 1.5f }, { 0.0f, 0.0f, 0.0f }, { 0.5f, 0.5f, 0.8f }
};

/** Heave gains: proportional, integral, take-off ramp, ground collective, ground slew. */
static const azos_f32 k_heave[5] = { 0.06f, 0.04f, 0.25f, 0.05f, 0.3f };
/** Rotor-speed governing gains: proportional, integral. */
static const azos_f32 k_nr[2] = { 0.02f, 0.01f };
/** Direct law: stick gain, then damping per axis (pitch, roll, yaw). */
static const azos_f32 k_direct[4] = { 0.6f, 0.5f, 0.3f, 0.5f };
/** Pedal feedforward gain from collective. */
static const azos_f32 k_ped_ff = 0.6f;
/** Ground stick gain for pitch and roll. */
static const azos_f32 k_ground = 0.3f;
/** Transition offset decay per frame (1 s time constant). */
static const azos_f32 k_fade = 1.0f - FCS_DT;
/** Sign of each axis output relative to its loop (pitch output is nose-down positive). */
static const azos_f32 k_sign[3] = { -1.0f, 1.0f, 1.0f };

/** Lane C state. */
typedef struct {
    azos_f32 x[4];          /**< Integrators: pitch, roll, yaw, heave. */
    azos_f32 e_prev[4];     /**< Errors of the last frame. */
    azos_f32 off[4];        /**< Transition offsets (collective, lon, lat, pedal). */
    azos_f32 y_prev[4];     /**< Axis outputs of the last frame before offsets. */
    azos_s32 law_prev;        /**< Law of the last frame (-1 before the first). */
    azos_s32 ground_prev;     /**< Weight on wheels in the last frame. */
} claw_c_t;

/**
 * @brief Reset lane C's state.
 *
 * @llr LLR-FCS-CLC-001 claw_c_init shall clear every state, set the heave integrator to the
 *      ground collective and mark that no frame has run.
 * @trace HLR-FCS-041
 */
static void claw_c_init(void *state)
{
    claw_c_t *s = (claw_c_t *)state;
    (void)memset(s, 0, sizeof(*s));
    s->x[INT_HEAVE] = k_heave[3];
    s->law_prev = -1;
}

/**
 * @brief Set lane C's integrators to the cross-lane equalised values.
 *
 * @llr LLR-FCS-CLC-002 claw_c_equalize shall set the state vector to the given integrators.
 * @trace HLR-FCS-017
 */
static void claw_c_equalize(void *state, const azos_f32 integ[4])
{
    claw_c_t *s = (claw_c_t *)state;
    azos_u8 k;
    for (k = 0u; k < 4u; k++) {
        s->x[k] = integ[k];
    }
}

/**
 * @brief Trapezoidal integration of one state.
 *
 * @llr LLR-FCS-CLC-003 tustin shall return x + ki dt (e + e_prev) / 2 limited to +-lim and
 *      store e as the next e_prev.
 * @trace HLR-FCS-041, HLR-FCS-047
 */
static azos_f32 tustin(azos_f32 x, azos_f32 ki, azos_f32 e, azos_f32 *e_prev, azos_f32 lim)
{
    azos_f32 y = x + ((ki * FCS_DT) * 0.5f * (e + *e_prev));
    *e_prev = e;
    return fcs_clamp(y, -lim, lim);
}

/**
 * @brief Collective (heave) of lane C.
 *
 * @llr LLR-FCS-CLC-004 Lane C's heave axis shall implement the heave behaviour of
 *      LLR-FCS-CLA-003 and LLR-FCS-CLA-004, integrating with the trapezoidal rule.
 * @trace HLR-FCS-036, HLR-FCS-039, HLR-FCS-040, HLR-FCS-044, HLR-FCS-047, HLR-FCS-200, HLR-FCS-201
 */
static azos_f32 heave_c(claw_c_t *s, const fcs_claw_in_t *in)
{
    azos_f32 y;
    azos_f32 e;
    azos_f32 *x = &s->x[INT_HEAVE];
    if (in->heave_mode == HV_GROUND) {
        *x = fcs_rate_limit(k_heave[3], *x, k_heave[4] * FCS_DT);
        s->e_prev[INT_HEAVE] = 0.0f;
        y = *x;
    } else if (in->heave_mode == HV_DIRECT) {
        *x = in->lever;
        s->e_prev[INT_HEAVE] = 0.0f;
        y = in->lever;
    } else if (in->heave_mode == HV_NR_GOV) {
        e = in->nr - 100.0f;
        *x = fcs_clamp(tustin(*x, k_nr[1], e, &s->e_prev[INT_HEAVE], 1.0f), 0.0f, 1.0f);
        y = *x + (k_nr[0] * e) + in->coll_bias;
    } else {
        e = fcs_clamp(in->hdot_cmd - in->hdot, -HV_ERR_MAX, HV_ERR_MAX);
        *x = tustin(*x, k_heave[1], e, &s->e_prev[INT_HEAVE], 2.0f);
        if (in->on_ground && (in->hdot_cmd > 0.0f)) {
            *x += k_heave[2] * FCS_DT;
        }
        *x = fcs_clamp(*x, 0.0f, 1.0f);
        y = *x + (k_heave[0] * e);
    }
    if (y > in->coll_max) {
        /* back-calculation: only the excess over the limit comes off the integrator */
        *x = fcs_clamp(*x - (y - in->coll_max), 0.0f, 1.0f);
    }
    return fcs_clamp(y, 0.0f, in->coll_max);
}

/**
 * @brief One step of lane C's control law.
 *
 * @llr LLR-FCS-CLC-005 Lane C shall implement the pitch, roll and yaw behaviour of
 *      LLR-FCS-CLA-005 to LLR-FCS-CLA-009 as one loop over the three axes with the gain set
 *      of the law (NORMAL or DEGRADED), integrating with the trapezoidal rule.
 * @llr LLR-FCS-CLC-006 Lane C shall implement the transition offsets of LLR-FCS-CLA-010 and
 *      the limits and mixing of LLR-FCS-CLA-011.
 * @trace HLR-FCS-041, HLR-FCS-042, HLR-FCS-043, HLR-FCS-044, HLR-FCS-045, HLR-FCS-046, HLR-FCS-047
 */
static void claw_c_step(void *state, const fcs_claw_in_t *in, fcs_claw_out_t *out)
{
    claw_c_t *s = (claw_c_t *)state;
    azos_f32 y[4];
    azos_f32 e[3];
    azos_f32 w[3];
    azos_f32 stick[3];
    azos_f32 ff;
    azos_u8 k;
    azos_s32 ground = in->on_ground ? 1 : 0;

    y[AXIS_COLL] = heave_c(s, in);
    ff = -k_ped_ff * (y[AXIS_COLL] - 0.5f);
    w[0] = in->q;
    w[1] = in->p;
    w[2] = in->r;
    stick[0] = in->stick_lon;
    stick[1] = in->stick_lat;
    stick[2] = in->pedal;

    if ((in->law == LAW_DIRECT) || ((ground != 0) && (in->law == LAW_NORMAL))) {
        azos_bool direct = (in->law == LAW_DIRECT);
        for (k = 0u; k < 3u; k++) {
            azos_f32 gain = (direct || (k == 2u)) ? k_direct[0] : k_ground;
            s->x[k] = 0.0f;
            s->e_prev[k] = 0.0f;
            y[k + 1u] = gain * stick[k];
            if (direct && in->rates_ok) {
                /* Damping opposes the rate: pitch output is nose-down positive. */
                y[k + 1u] += (k == 0u) ? (k_direct[1] * w[0]) : (-k_direct[k + 1u] * w[k]);
            }
        }
        y[AXIS_PED] += ff;
    } else {
        const gainset_t *g = (in->law == LAW_DEGRADED) ? &k_degraded : &k_normal;
        if (in->law == LAW_DEGRADED) {
            e[0] = in->q_cmd - in->q;
            e[1] = in->p_cmd - in->p;
        } else {
            e[0] = in->theta_cmd - in->theta;
            e[1] = in->phi_cmd - in->phi;
        }
        e[2] = in->r_cmd - in->r;
        for (k = 0u; k < 3u; k++) {
            s->x[k] = tustin(s->x[k], g->ki[k], e[k], &s->e_prev[k], g->lim[k]);
            y[k + 1u] = k_sign[k] * ((g->kp[k] * e[k]) + s->x[k] - (g->kd[k] * w[k]));
        }
        y[AXIS_PED] += ff;
    }

    if ((s->law_prev >= 0) && (((azos_s32)in->law != s->law_prev) || (ground != s->ground_prev))) {
        for (k = 0u; k < 4u; k++) {
            s->off[k] = (s->y_prev[k] + s->off[k]) - y[k];
        }
    }
    for (k = 0u; k < 4u; k++) {
        s->off[k] = k_fade * s->off[k];
        s->y_prev[k] = y[k];
        y[k] = y[k] + s->off[k];
    }
    s->law_prev = (azos_s32)in->law;
    s->ground_prev = ground;

    out->axis[AXIS_COLL] = fcs_clamp(y[AXIS_COLL], 0.0f, 1.0f);
    out->axis[AXIS_LON] = fcs_clamp(y[AXIS_LON], -1.0f, 1.0f);
    out->axis[AXIS_LAT] = fcs_clamp(y[AXIS_LAT], -1.0f, 1.0f);
    out->axis[AXIS_PED] = fcs_clamp(y[AXIS_PED], -1.0f, 1.0f);
    {
        static const azos_f32 mix[HAL_ACTS][4] = {
            { 1.2f, -0.4f, 0.0f, 0.0f },  /* forward servo */
            { 1.2f, 0.0f, 0.4f, 0.0f },   /* left servo */
            { 1.2f, 0.0f, -0.4f, 0.0f },  /* right servo */
            { 0.0f, 0.0f, 0.0f, 1.0f }    /* tail servo */
        };
        static const azos_f32 bias[HAL_ACTS] = { -0.6f, -0.6f, -0.6f, 0.0f };
        azos_u8 a;
        for (a = 0u; a < HAL_ACTS; a++) {
            azos_f32 v = bias[a];
            for (k = 0u; k < 4u; k++) {
                v += mix[a][k] * out->axis[k];
            }
            out->servo[a] = in->rig_active ? fcs_clamp(in->rig[a], -1.0f, 1.0f) : fcs_clamp(v, -1.0f, 1.0f);
        }
    }
    for (k = 0u; k < 4u; k++) {
        out->integ[k] = s->x[k];
    }
}

/** Lane C implementation. */
const fcs_claw_ops_t fcs_claw_c = {
    "C: state space, trapezoidal integration", claw_c_init, claw_c_step, claw_c_equalize
};
