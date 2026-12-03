/**
 * @file claw_c.c
 * @brief Lane C control law: state-space form with trapezoidal (Tustin) integration.
 *
 * Dissimilar from lanes A and B in structure: the four loops are written as one state vector
 * x (the integrators), an error vector e and gain vectors, so that each frame computes
 * x+ = x + Ki dt (e + e_prev) / 2 and y = Kp e + x - Kd w for all axes in a loop, with the law
 * selecting the gain set.
 */
#include <math.h>
#include <string.h>

#include "fcs_claw_params.h"
#include "fcs_internal.h"
#include "fcs_util.h"

/* Gains, limits and mixing of the common control-law specification: fcs_claw_params.h
 * (params/fcs_claw.ini, docs/design/control-law-design.md section 3.8). */

/** Loop axes of the state vector, in the order of the integrators INT_PITCH .. INT_YAW. */
enum { LOOP_PITCH, LOOP_ROLL, LOOP_YAW, LOOP_AXES };
AZOS_STATIC_ASSERT(((azos_u32)LOOP_PITCH == (azos_u32)INT_PITCH) &&
                       ((azos_u32)LOOP_ROLL == (azos_u32)INT_ROLL) &&
                       ((azos_u32)LOOP_YAW == (azos_u32)INT_YAW) &&
                       ((azos_u32)LOOP_AXES == (azos_u32)INT_HEAVE),
                   clc_loops_are_the_integrators);
/** Entries of the heave gain vector. */
enum { HG_KH, HG_KIH, HG_RAMP, HG_FLAT, HG_SLEW, HG_COUNT };
/** Entries of the rotor-speed gain vector. */
enum { NG_KNR, NG_KINR, NG_COUNT };

/** Gain set of one law: proportional, integral and damping gains per axis (pitch, roll, yaw). */
typedef struct {
    azos_f32 kp[LOOP_AXES]; /**< Proportional gains. */
    azos_f32 ki[LOOP_AXES]; /**< Integral gains. */
    azos_f32 kd[LOOP_AXES]; /**< Rate damping gains. */
    azos_f32 lim[LOOP_AXES]; /**< Integrator limits. */
} gainset_t;

/** NORMAL law: attitude loops for pitch and roll, rate loop for yaw. */
static const gainset_t k_normal = {
    { CLAW_KTH, CLAW_KPH, CLAW_KR }, { CLAW_KITH, CLAW_KIPH, CLAW_KIR }, { CLAW_KQ, CLAW_KP, 0.0f },
    { CLAW_INT_ATT, CLAW_INT_ATT, CLAW_INT_YAW }
};
/** DEGRADED law: rate loops. */
static const gainset_t k_degraded = {
    { CLAW_KQR, CLAW_KPR, CLAW_KR }, { CLAW_KIQR, CLAW_KIPR, CLAW_KIR }, { 0.0f, 0.0f, 0.0f },
    { CLAW_INT_ATT, CLAW_INT_ATT, CLAW_INT_YAW }
};

/** Envelope of the augmentation (control-law-design.md 3.10): size per axis. */
static const azos_f32 k_aug[LOOP_AXES] = { CLAW_AUG_LON, CLAW_AUG_LAT, CLAW_AUG_PED };
/** Stabilising widening per axis, with the sign of the damping of each loop output. */
static const azos_f32 k_aug_w[LOOP_AXES] = { CLAW_AUG_WQ, -CLAW_AUG_WP, -CLAW_AUG_WR };
/** Largest change of each integrator (the trim) in one frame. */
static const azos_f32 k_trim_step[LOOP_AXES] = { CLAW_TRIM_RATE * FCS_DT, CLAW_TRIM_RATE * FCS_DT,
                                                 CLAW_TRIM_RATE_YAW * FCS_DT };

/** Heave gains: proportional, integral, take-off ramp, ground collective, ground slew. */
static const azos_f32 k_heave[HG_COUNT] = {
    CLAW_KH, CLAW_KIH, CLAW_GROUND_RAMP, CLAW_FLAT_PITCH, CLAW_GROUND_SLEW
};
/** Rotor-speed governing gains: proportional, integral. */
static const azos_f32 k_nr[NG_COUNT] = { CLAW_KNR, CLAW_KINR };
/** Direct law: stick gain, then damping per axis (pitch, roll, yaw). */
static const azos_f32 k_direct[1u + LOOP_AXES] = { CLAW_KDIR, CLAW_KQD, CLAW_KPD, CLAW_KRD };
/** Pedal feedforward gain from collective. */
static const azos_f32 k_ped_ff = CLAW_KPED_FF;
/** Ground stick gain for pitch and roll. */
static const azos_f32 k_ground = CLAW_GROUND_STICK;
/** Frames in NORMAL or DEGRADED law in flight before the outputs keep to the monitor's band. */
static const azos_s32 k_env_arm = (azos_s32)FCS_FRAMES(CLAW_ENV_ARM);
/** Transition offset decay per frame (1 s time constant). */
static const azos_f32 k_fade = 1.0f - FCS_DT;
/** Sign of each axis output relative to its loop (pitch output is nose-down positive). */
static const azos_f32 k_sign[LOOP_AXES] = { -1.0f, 1.0f, 1.0f };
/** Servo travel per unit collective axis: z0 = MIX_Z u_coll - CLAW_MIX_COLL. */
#define MIX_Z (CLAW_COLL_SCALE * CLAW_MIX_COLL)

/** Lane C state. */
typedef struct {
    azos_f32 x[INT_COUNT];       /**< Integrators: pitch, roll, yaw, heave. */
    azos_f32 e_prev[INT_COUNT];  /**< Errors of the last frame. */
    azos_f32 off[AXIS_COUNT];    /**< Transition offsets (collective, lon, lat, pedal). */
    azos_f32 y_prev[AXIS_COUNT]; /**< Axis outputs of the last frame before offsets. */
    azos_s32 law_prev;           /**< Law of the last frame (-1 before the first). */
    azos_s32 ground_prev;        /**< Weight on wheels in the last frame. */
    azos_s32 yaw_off_prev;       /**< Yaw loop off in the last frame. */
    azos_f32 lent;               /**< Proportional part the collective limit has taken off the heave state. */
    azos_f32 lent_at;            /**< Collective limit when it last took something off. */
    azos_f32 c_slow;             /**< Collective followed with CLAW_AUG_TC (envelope). */
    azos_f32 env_f[LOOP_AXES];   /**< Pitch and roll outputs less the rate damping, followed (monitor's band). */
    azos_s32 env_arm;            /**< Frames left before the outputs keep to the monitor's band. */
} claw_c_t;

/**
 * @brief Reset lane C's state.
 *
 * @llr LLR-FCS-CLC-001 claw_c_init shall clear every state, set the heave integrator to the
 *      ground collective, mark that no frame has run and start the wait of LLR-FCS-CLC-335.
 * @trace HLR-FCS-041
 */
static void claw_c_init(void *state)
{
    claw_c_t *s = (claw_c_t *)state;
    (void)memset(s, 0, sizeof(*s));
    s->x[INT_HEAVE] = k_heave[HG_FLAT];
    s->law_prev = -1;
    s->env_arm = k_env_arm;
}

/**
 * @brief Set lane C's integrators to the cross-lane equalised values.
 *
 * @llr LLR-FCS-CLC-002 claw_c_equalize shall set the state vector to the given integrators.
 * @llr LLR-FCS-CLC-430 claw_c_equalize shall leave the state vector as it is when one of the given
 *      integrators is not finite.
 * @trace HLR-FCS-017, HLR-FCS-432
 */
static void claw_c_equalize(void *state, const azos_f32 integ[INT_COUNT])
{
    claw_c_t *s = (claw_c_t *)state;
    azos_bool ok = true;
    azos_u8 k;
    for (k = 0u; k < INT_COUNT; k++) {
        ok = ok && fcs_finite(integ[k]);
    }
    for (k = 0u; ok && (k < INT_COUNT); k++) {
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
    azos_f32 y = x + ((ki * FCS_DT) * CLC_TUSTIN * (e + *e_prev));
    *e_prev = e;
    return fcs_clamp(y, -lim, lim);
}

/**
 * @brief Trapezoidal integration of a pitch, roll or yaw state with a limited step.
 *
 * @llr LLR-FCS-CLC-330 trim_c shall return x plus ki dt (e + e_prev) / 2 limited to +-step, then
 *      limited to +-lim, and store e as the next e_prev.
 * @trace HLR-FCS-333, HLR-FCS-047
 */
static azos_f32 trim_c(azos_f32 x, azos_f32 ki, azos_f32 e, azos_f32 *e_prev, azos_f32 lim, azos_f32 step)
{
    azos_f32 inc = (ki * FCS_DT) * CLC_TUSTIN * (e + *e_prev);
    *e_prev = e;
    return fcs_clamp(x + fcs_clamp(inc, -step, step), -lim, lim);
}

/**
 * @brief Augmentation of lane C limited to its envelope.
 *
 * @llr LLR-FCS-CLC-331 band_c shall return aug limited to lo..hi of LLR-FCS-CLA-331 for the given
 *      size, stick term and stabilising term.
 * @trace HLR-FCS-333, HLR-FCS-047
 */
static azos_f32 band_c(azos_f32 aug, azos_f32 size, azos_f32 stick_term, azos_f32 stab)
{
    azos_f32 lo = -size - ((stick_term > 0.0f) ? stick_term : 0.0f) + ((stab < 0.0f) ? stab : 0.0f);
    azos_f32 hi = size - ((stick_term < 0.0f) ? stick_term : 0.0f) + ((stab > 0.0f) ? stab : 0.0f);
    return fcs_clamp(aug, lo, hi);
}

/**
 * @brief Lane C's pitch or roll output kept inside the band of the lane monitor, and followed.
 *
 * @llr LLR-FCS-CLC-334 env_c shall limit the output y and follow it as LLR-FCS-CLA-334 does, the
 *      band about the followed value being band_c of LLR-FCS-CLC-331 with size CLAW_ENV_CYC plus
 *      the collective widening and the stick term taken with the opposite sign.
 * @trace HLR-FCS-333, HLR-FCS-047
 */
static azos_f32 env_c(azos_f32 *f, azos_f32 y, azos_f32 d0, azos_f32 stick_term, azos_f32 stab, azos_f32 wide,
                      azos_f32 step)
{
    azos_f32 v = fcs_clamp(d0 + *f + band_c((y - d0) - *f, CLAW_ENV_CYC + wide, -stick_term, stab), -1.0f, 1.0f);
    *f += fcs_clamp((v - d0) - *f, -step, step);
    return v;
}

/**
 * @brief Collective (heave) of lane C.
 *
 * @llr LLR-FCS-CLC-004 Lane C's heave axis shall implement the heave behaviour of
 *      LLR-FCS-CLA-003 and LLR-FCS-CLA-004, integrating with the trapezoidal rule.
 * @llr LLR-FCS-CLC-240 Lane C's heave axis shall implement the return of the proportional term
 *      to the integrator of LLR-FCS-CLA-240.
 * @trace HLR-FCS-036, HLR-FCS-039, HLR-FCS-040, HLR-FCS-044, HLR-FCS-047, HLR-FCS-200, HLR-FCS-201,
 *        HLR-FCS-246
 */
static azos_f32 heave_c(claw_c_t *s, const fcs_claw_in_t *in)
{
    azos_f32 y;
    azos_f32 e;
    azos_f32 *x = &s->x[INT_HEAVE];
    azos_f32 prop_pos = -1.0f; /* positive part of the proportional term; negative: another mode */
    if (in->heave_mode == HV_GROUND) {
        *x = fcs_rate_limit(k_heave[HG_FLAT], *x, k_heave[HG_SLEW] * FCS_DT);
        s->e_prev[INT_HEAVE] = 0.0f;
        y = *x;
    } else if (in->heave_mode == HV_DIRECT) {
        *x = in->lever;
        s->e_prev[INT_HEAVE] = 0.0f;
        y = in->lever;
    } else if (in->heave_mode == HV_NR_GOV) {
        e = in->nr - CLAW_NR_REF;
        *x = fcs_clamp(tustin(*x, k_nr[NG_KINR], e, &s->e_prev[INT_HEAVE], 1.0f), 0.0f, 1.0f);
        y = *x + (k_nr[NG_KNR] * e) + in->coll_bias;
    } else {
        e = fcs_clamp(in->hdot_cmd - in->hdot, -CLAW_HV_ERR_MAX, CLAW_HV_ERR_MAX);
        *x = tustin(*x, k_heave[HG_KIH], e, &s->e_prev[INT_HEAVE], CLC_HEAVE_STEP_LIM);
        if (in->on_ground && (in->hdot_cmd > 0.0f)) {
            *x += k_heave[HG_RAMP] * FCS_DT;
        }
        *x = fcs_clamp(*x, 0.0f, 1.0f);
        y = *x + (k_heave[HG_KH] * e);
        prop_pos = fmaxf(k_heave[HG_KH] * e, 0.0f);
        if ((s->lent > 0.0f) && (y < s->lent_at)) {
            /* off the limit: the state takes back the proportional part it lost to the limit */
            azos_f32 back = fminf(s->lent_at - y, s->lent);
            *x = fcs_clamp(*x + back, 0.0f, 1.0f);
            s->lent -= back;
            y = *x + (k_heave[HG_KH] * e);
        }
    }
    if (prop_pos < 0.0f) {
        s->lent = 0.0f;
    } else {
        if (y > in->coll_max) {
            s->lent += y - in->coll_max;
            s->lent_at = in->coll_max;
        }
        s->lent = fminf(s->lent, prop_pos);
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
 *      LLR-FCS-CLA-005 to LLR-FCS-CLA-009 and LLR-FCS-CLA-332 as one loop over the three axes with the gain set
 *      of the law (NORMAL or DEGRADED), integrating with the trapezoidal rule.
 * @llr LLR-FCS-CLC-006 Lane C shall implement the transition offsets of LLR-FCS-CLA-010 and
 *      the limits and mixing of LLR-FCS-CLA-011.
 * @llr LLR-FCS-CLC-241 Lane C shall implement the yaw loop off of LLR-FCS-CLA-241 and the zero
 *      pedal feedforward in autorotation of LLR-FCS-CLA-242.
 * @llr LLR-FCS-CLC-335 Lane C shall pass its pitch and roll outputs through env_c as
 *      LLR-FCS-CLA-335 does (k_env_arm frames); while not binding the followed value shall be the
 *      output limited to -1..1 less the rate damping.
 * @trace HLR-FCS-041, HLR-FCS-042, HLR-FCS-043, HLR-FCS-044, HLR-FCS-045, HLR-FCS-046, HLR-FCS-047, HLR-FCS-233,
 *        HLR-FCS-333
 */
static void claw_c_step(void *state, const fcs_claw_in_t *in, fcs_claw_out_t *out)
{
    claw_c_t *s = (claw_c_t *)state;
    azos_f32 y[AXIS_COUNT];
    azos_f32 e[LOOP_AXES];
    azos_f32 w[LOOP_AXES];
    azos_f32 stick[LOOP_AXES];
    azos_f32 ff;
    azos_f32 c_prev;
    azos_f32 c_wide;
    azos_f32 c_step;
    azos_u8 k;
    azos_s32 ground = in->on_ground ? 1 : 0;
    azos_s32 yaw_off = in->yaw_off ? 1 : 0;

    y[AXIS_COLL] = heave_c(s, in);
    if (s->law_prev < 0) {
        s->c_slow = y[AXIS_COLL];
    }
    c_prev = s->c_slow;
    s->c_slow += (FCS_DT / CLAW_AUG_TC) * (y[AXIS_COLL] - s->c_slow);
    c_wide = CLAW_AUG_KC * fabsf(y[AXIS_COLL] - s->c_slow);
    c_step = CLAW_AUG_KC * fabsf(s->c_slow - c_prev);
    ff = (in->heave_mode == HV_NR_GOV) ? 0.0f : (-k_ped_ff * (y[AXIS_COLL] - CLAW_COLL_MID));
    w[LOOP_PITCH] = in->q;
    w[LOOP_ROLL] = in->p;
    w[LOOP_YAW] = in->r;
    stick[LOOP_PITCH] = in->stick_lon;
    stick[LOOP_ROLL] = in->stick_lat;
    stick[LOOP_YAW] = in->pedal;

    if ((in->law == LAW_DIRECT) || ((ground != 0) && (in->law == LAW_NORMAL))) {
        azos_bool direct = (in->law == LAW_DIRECT);
        for (k = 0u; k < LOOP_AXES; k++) {
            azos_f32 gain = (direct || (k == LOOP_YAW)) ? k_direct[0] : k_ground;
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
            e[LOOP_PITCH] = in->q_cmd - in->q;
            e[LOOP_ROLL] = in->p_cmd - in->p;
        } else {
            e[LOOP_PITCH] = in->theta_cmd - in->theta;
            e[LOOP_ROLL] = in->phi_cmd - in->phi;
        }
        e[LOOP_YAW] = in->r_cmd - in->r;
        for (k = 0u; k < LOOP_AXES; k++) {
            /* direct law + trim + bounded augmentation (control-law-design.md 3.10) */
            azos_f32 st = k_direct[0] * stick[k];
            azos_f32 d = st + ((k == 0u) ? (k_direct[1] * w[0]) : (-k_direct[k + 1u] * w[k]));
            azos_f32 lp = k_sign[k] * ((g->kp[k] * e[k]) - (g->kd[k] * w[k]));
            if (k == (azos_u8)LOOP_YAW) {
                d += ff;
                lp += ff;
            }
            azos_f32 cyc = (k == (azos_u8)LOOP_YAW) ? 0.0f : 1.0f; /* the collective widens pitch and roll */
            s->x[k] = trim_c(s->x[k], g->ki[k], e[k], &s->e_prev[k], g->lim[k], k_trim_step[k] + (cyc * c_step));
            y[k + 1u] = (d + (k_sign[k] * s->x[k])) + band_c(lp - d, k_aug[k] + (cyc * c_wide), st, k_aug_w[k] * w[k]);
        }
    }

    if (yaw_off != 0) {
        /* tail rotor drive failed: the yaw state is cleared and the tail servo goes to mid-travel */
        s->x[LOOP_YAW] = 0.0f;
        s->e_prev[LOOP_YAW] = 0.0f;
        y[AXIS_PED] = 0.0f;
    }
    if ((s->law_prev >= 0) && (((azos_s32)in->law != s->law_prev) || (ground != s->ground_prev) ||
                               (yaw_off != s->yaw_off_prev))) {
        for (k = 0u; k < AXIS_COUNT; k++) {
            s->off[k] = (s->y_prev[k] + s->off[k]) - y[k];
        }
    }
    for (k = 0u; k < AXIS_COUNT; k++) {
        s->off[k] = k_fade * s->off[k];
        s->y_prev[k] = y[k];
        y[k] = y[k] + s->off[k];
    }
    /* the band of the lane monitor */
    s->env_arm = (((in->law == LAW_NORMAL) || (in->law == LAW_DEGRADED)) && (ground == 0))
                     ? ((s->env_arm > 0) ? (s->env_arm - 1) : 0)
                     : k_env_arm;
    for (k = 0u; k < (azos_u8)LOOP_YAW; k++) { /* pitch and roll */
        azos_f32 d0 = (k == 0u) ? (k_direct[1] * w[0]) : (-k_direct[k + 1u] * w[k]);
        if (s->env_arm == 0) {
            y[k + 1u] = env_c(&s->env_f[k], y[k + 1u], d0, k_direct[0] * stick[k], k_aug_w[k] * w[k], c_wide,
                              (CLAW_ENV_RATE * FCS_DT) + c_step);
        } else {
            y[k + 1u] = fcs_clamp(y[k + 1u], -1.0f, 1.0f);
            s->env_f[k] = y[k + 1u] - d0;
        }
        s->y_prev[k + 1u] = y[k + 1u] - s->off[k + 1u];
    }
    s->law_prev = (azos_s32)in->law;
    s->ground_prev = ground;
    s->yaw_off_prev = yaw_off;

    out->axis[AXIS_COLL] = fcs_clamp(y[AXIS_COLL], 0.0f, 1.0f);
    out->axis[AXIS_LON] = fcs_clamp(y[AXIS_LON], -1.0f, 1.0f);
    out->axis[AXIS_LAT] = fcs_clamp(y[AXIS_LAT], -1.0f, 1.0f);
    out->axis[AXIS_PED] = fcs_clamp(y[AXIS_PED], -1.0f, 1.0f);
    {
        static const azos_f32 mix[HAL_ACTS][AXIS_COUNT] = {
            { MIX_Z, -CLAW_MIX_CYC, 0.0f, 0.0f }, /* forward servo */
            { MIX_Z, 0.0f, CLAW_MIX_CYC, 0.0f },  /* left servo */
            { MIX_Z, 0.0f, -CLAW_MIX_CYC, 0.0f }, /* right servo */
            { 0.0f, 0.0f, 0.0f, 1.0f }            /* tail servo */
        };
        static const azos_f32 bias[HAL_ACTS] = {
            -CLAW_MIX_COLL, -CLAW_MIX_COLL, -CLAW_MIX_COLL, 0.0f
        };
        azos_u8 a;
        for (a = 0u; a < HAL_ACTS; a++) {
            azos_f32 v = bias[a];
            for (k = 0u; k < AXIS_COUNT; k++) {
                v += mix[a][k] * out->axis[k];
            }
            out->servo[a] = in->rig_active ? fcs_clamp(in->rig[a], -1.0f, 1.0f) : fcs_clamp(v, -1.0f, 1.0f);
        }
    }
    for (k = 0u; k < INT_COUNT; k++) {
        out->integ[k] = s->x[k];
    }
}

/** Lane C implementation. */
const fcs_claw_ops_t fcs_claw_c = {
    "C: state space, trapezoidal integration", claw_c_init, claw_c_step, claw_c_equalize
};
