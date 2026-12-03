/**
 * @file claw_b.c
 * @brief Lane B control law: Q16.16 fixed-point arithmetic.
 *
 * Dissimilar from lane A in number representation and code structure: every state and gain is
 * a signed 32-bit Q16.16 value, products use 64-bit intermediates with rounding, and sums
 * saturate. Floating point is used only to convert the inputs and outputs at the interface.
 */
#include <string.h>

#include "fcs_claw_params.h"
#include "fcs_internal.h"

/** Q16.16 fixed-point value. */
typedef azos_s32 q16_t;

#define Q_ONE CLB_ONE /**< 1.0 in Q16.16. */
/** Constant to Q16.16, rounded to nearest at compile time. */
#define Q(x) ((q16_t)(((x) * CLB_SCALE_D) + (((x) >= 0.0) ? CLB_ROUND_D : -CLB_ROUND_D)))
/** Q16.16 value of an azos_f32 parameter. */
#define QP(g) Q((azos_f64)(g))
/** Q16.16 value of an azos_f32 integral gain or rate times the frame period CLB_DT. */
#define QP_DT(g) Q((azos_f64)(g) * CLB_DT)

/* Gains of the common control-law specification (fcs_claw_params.h), in Q16.16. Products with
 * the frame period are folded into the constants named _DT. */
#define B_KTH QP(CLAW_KTH)
#define B_KITH_DT QP_DT(CLAW_KITH)
#define B_KQ QP(CLAW_KQ)
#define B_KPH QP(CLAW_KPH)
#define B_KIPH_DT QP_DT(CLAW_KIPH)
#define B_KP QP(CLAW_KP)
#define B_KR QP(CLAW_KR)
#define B_KIR_DT QP_DT(CLAW_KIR)
#define B_KPED_FF QP(CLAW_KPED_FF)
#define B_KH QP(CLAW_KH)
#define B_KIH_DT QP_DT(CLAW_KIH)
#define B_RAMP_DT QP_DT(CLAW_GROUND_RAMP)
#define B_FLAT QP(CLAW_FLAT_PITCH)
#define B_GROUND_STEP QP_DT(CLAW_GROUND_SLEW)
#define B_KNR QP(CLAW_KNR)
#define B_KINR_DT QP_DT(CLAW_KINR)
#define B_KQR QP(CLAW_KQR)
#define B_KIQR_DT QP_DT(CLAW_KIQR)
#define B_KPR QP(CLAW_KPR)
#define B_KIPR_DT QP_DT(CLAW_KIPR)
#define B_KDIR QP(CLAW_KDIR)
#define B_KQD QP(CLAW_KQD)
#define B_KPD QP(CLAW_KPD)
#define B_KRD QP(CLAW_KRD)
#define B_INT_ATT QP(CLAW_INT_ATT)
#define B_INT_YAW QP(CLAW_INT_YAW)
#define B_AUG_LON QP(CLAW_AUG_LON)
#define B_AUG_LAT QP(CLAW_AUG_LAT)
#define B_AUG_PED QP(CLAW_AUG_PED)
#define B_AUG_WQ QP(CLAW_AUG_WQ)
#define B_AUG_WP QP(CLAW_AUG_WP)
#define B_AUG_WR QP(CLAW_AUG_WR)
#define B_TRIM_STEP QP_DT(CLAW_TRIM_RATE)
#define B_TRIM_STEP_YAW QP_DT(CLAW_TRIM_RATE_YAW)
#define B_AUG_KC QP(CLAW_AUG_KC)
#define B_C_ALPHA Q((azos_f64)CLB_DT / (azos_f64)CLAW_AUG_TC)
#define B_ENV_CYC QP(CLAW_ENV_CYC)
#define B_ENV_STEP QP_DT(CLAW_ENV_RATE)
#define B_ENV_ARM FCS_FRAMES(CLAW_ENV_ARM)
#define B_FADE Q(1.0 - CLB_DT)
#define B_HV_ERR_MAX QP(CLAW_HV_ERR_MAX)
#define B_GROUND_STICK QP(CLAW_GROUND_STICK)
#define B_MIX_C QP(CLAW_MIX_COLL)
#define B_MIX_CYC QP(CLAW_MIX_CYC)
#define B_HALF QP(CLAW_COLL_MID)
#define B_HUNDRED QP(CLAW_NR_REF)

AZOS_STATIC_ASSERT((azos_u32)AXIS_COUNT == (azos_u32)INT_COUNT, clb_one_integrator_per_axis);

/** Lane B state. */
typedef struct {
    q16_t i[INT_COUNT];     /**< Integrators: pitch, roll, yaw, heave. */
    q16_t fade[AXIS_COUNT]; /**< Transition offsets. */
    q16_t prev[AXIS_COUNT]; /**< Axis outputs of the last frame (before offsets). */
    azos_u8 prev_law;       /**< Law of the last frame. */
    azos_u8 prev_ground;    /**< Weight on wheels in the last frame. */
    azos_u8 started;        /**< At least one step run. */
    azos_u8 prev_yaw_off;   /**< Yaw loop off in the last frame. */
    q16_t hv_lent;          /**< Proportional term the collective limit has taken off the heave integrator. */
    q16_t hv_lim;           /**< Collective limit when it last took something off. */
    q16_t c_slow;           /**< Collective followed with CLAW_AUG_TC (envelope). */
    q16_t env_f[AXIS_COUNT]; /**< Pitch and roll outputs less the rate damping, followed (monitor's band). */
    azos_u32 env_arm;       /**< Frames left before the outputs keep to the monitor's band. */
} claw_b_t;

/**
 * @brief Convert a real to Q16.16 with rounding and saturation.
 *
 * @llr LLR-FCS-CLB-001 q_from shall round x x 65536 to the nearest integer, saturating to the
 *      int32 range, and return 0 for NaN.
 * @trace HLR-FCS-047
 */
static q16_t q_from(azos_f32 x)
{
    q16_t r = 0;
    azos_f32 s = x * CLB_SCALE;
    if (s >= CLB_SAT) {
        r = INT32_MAX;
    } else if (s <= -CLB_SAT) {
        r = INT32_MIN;
    } else if (s == s) {
        r = (q16_t)((s >= 0.0f) ? (s + CLB_ROUND) : (s - CLB_ROUND));
    } else {
        r = 0;
    }
    return r;
}

/**
 * @brief Convert Q16.16 to a real.
 *
 * @llr LLR-FCS-CLB-002 q_to shall return q / 65536.
 * @trace HLR-FCS-047
 */
static azos_f32 q_to(q16_t q)
{
    return (azos_f32)q / CLB_SCALE;
}

/**
 * @brief Saturating sum.
 *
 * @llr LLR-FCS-CLB-003 q_add shall return a + b limited to the int32 range.
 * @trace HLR-FCS-047
 */
static q16_t q_add(q16_t a, q16_t b)
{
    azos_s64 s = (azos_s64)a + (azos_s64)b;
    if (s > INT32_MAX) {
        s = INT32_MAX;
    } else if (s < INT32_MIN) {
        s = INT32_MIN;
    } else {
        /* in range */
    }
    return (q16_t)s;
}

/**
 * @brief Rounded, saturating product.
 *
 * @llr LLR-FCS-CLB-004 q_mul shall return (a b + 2^15) / 2^16 using a 64-bit product and an
 *      arithmetic shift, limited to the int32 range.
 * @trace HLR-FCS-047
 */
static q16_t q_mul(q16_t a, q16_t b)
{
    azos_s64 p = ((azos_s64)a * (azos_s64)b) + CLB_HALF_LSB;
    p = (p / CLB_ONE) - (((p % CLB_ONE) < 0) ? 1 : 0);
    if (p > INT32_MAX) {
        p = INT32_MAX;
    } else if (p < INT32_MIN) {
        p = INT32_MIN;
    } else {
        /* in range */
    }
    return (q16_t)p;
}

/**
 * @brief Limit a value.
 *
 * @llr LLR-FCS-CLB-005 q_lim shall return lo below lo, hi above hi, and x otherwise.
 * @trace HLR-FCS-040
 */
static q16_t q_lim(q16_t x, q16_t lo, q16_t hi)
{
    q16_t r = x;
    if (x < lo) {
        r = lo;
    } else if (x > hi) {
        r = hi;
    } else {
        /* in range */
    }
    return r;
}

/**
 * @brief Reset lane B's state.
 *
 * @llr LLR-FCS-CLB-006 claw_b_init shall clear every state, set the heave integrator to the
 *      ground collective and start the wait of LLR-FCS-CLB-335.
 * @trace HLR-FCS-041
 */
static void claw_b_init(void *state)
{
    claw_b_t *s = (claw_b_t *)state;
    (void)memset(s, 0, sizeof(*s));
    s->i[INT_HEAVE] = B_FLAT;
    s->env_arm = B_ENV_ARM;
}

/**
 * @brief Set lane B's integrators to the cross-lane equalised values.
 *
 * @llr LLR-FCS-CLB-007 claw_b_equalize shall set the four integrators to the given values
 *      converted to Q16.16.
 * @llr LLR-FCS-CLB-430 claw_b_equalize shall leave the four integrators as they are when one of
 *      the given values is NaN or beyond the Q16.16 range (an infinity included).
 * @trace HLR-FCS-017, HLR-FCS-432
 */
static void claw_b_equalize(void *state, const azos_f32 integ[INT_COUNT])
{
    claw_b_t *s = (claw_b_t *)state;
    azos_bool ok = true;
    azos_u8 k;
    for (k = 0u; k < INT_COUNT; k++) {
        /* written without the float helpers of the other lanes: NaN fails both comparisons */
        ok = ok && ((integ[k] * CLB_SCALE) < CLB_SAT) && ((integ[k] * CLB_SCALE) > -CLB_SAT);
    }
    for (k = 0u; ok && (k < INT_COUNT); k++) {
        s->i[k] = q_from(integ[k]);
    }
}

/**
 * @brief Heave axis of lane B.
 *
 * @llr LLR-FCS-CLB-008 Lane B's heave axis shall implement the heave behaviour of
 *      LLR-FCS-CLA-003 and LLR-FCS-CLA-004 in Q16.16 arithmetic.
 * @llr LLR-FCS-CLB-240 Lane B's heave axis shall implement the return of the proportional term
 *      to the integrator of LLR-FCS-CLA-240 in Q16.16 arithmetic.
 * @trace HLR-FCS-036, HLR-FCS-039, HLR-FCS-040, HLR-FCS-044, HLR-FCS-047, HLR-FCS-200, HLR-FCS-201,
 *        HLR-FCS-246
 */
static q16_t heave_b(claw_b_t *s, const fcs_claw_in_t *in)
{
    q16_t coll;
    q16_t e;
    q16_t cmax = q_lim(q_from(in->coll_max), 0, Q_ONE);
    q16_t *ih = &s->i[INT_HEAVE];
    q16_t pp = 0; /* positive part of the proportional term (ALT_HOLD, VSPEED) */
    azos_u8 vs_law = 0u;

    if (in->heave_mode == HV_GROUND) {
        q16_t d = q_lim(B_FLAT - *ih, -B_GROUND_STEP, B_GROUND_STEP);
        *ih = q_add(*ih, d);
        coll = *ih;
    } else if (in->heave_mode == HV_DIRECT) {
        coll = q_from(in->lever);
        *ih = coll;
    } else if (in->heave_mode == HV_NR_GOV) {
        e = q_add(q_from(in->nr), -B_HUNDRED);
        *ih = q_lim(q_add(*ih, q_mul(B_KINR_DT, e)), 0, Q_ONE);
        coll = q_add(q_add(*ih, q_mul(B_KNR, e)), q_from(in->coll_bias));
    } else {
        e = q_lim(q_from(in->hdot_cmd - in->hdot), -B_HV_ERR_MAX, B_HV_ERR_MAX);
        *ih = q_add(*ih, q_mul(B_KIH_DT, e));
        if (in->on_ground && (in->hdot_cmd > 0.0f)) {
            *ih = q_add(*ih, B_RAMP_DT);
        }
        *ih = q_lim(*ih, 0, Q_ONE);
        coll = q_add(*ih, q_mul(B_KH, e));
        vs_law = 1u;
        pp = (e > 0) ? q_mul(B_KH, e) : 0;
        if ((s->hv_lent > 0) && (coll < s->hv_lim)) {
            /* the demand comes off the limit: the integrator takes the proportional term back */
            q16_t give = q_add(s->hv_lim, -coll);
            if (give > s->hv_lent) {
                give = s->hv_lent;
            }
            *ih = q_lim(q_add(*ih, give), 0, Q_ONE);
            s->hv_lent = q_add(s->hv_lent, -give);
            coll = q_add(*ih, q_mul(B_KH, e));
        }
    }
    if (vs_law == 0u) {
        s->hv_lent = 0;
    } else if (coll > cmax) {
        s->hv_lent = q_add(s->hv_lent, q_add(coll, -cmax));
        s->hv_lim = cmax;
    } else {
        /* within the limit: nothing more is lent */
    }
    if (s->hv_lent > pp) {
        s->hv_lent = pp;
    }
    if (coll > cmax) {
        /* back-calculation: only the excess over the limit comes off the integrator */
        *ih = q_lim(q_add(*ih, -q_add(coll, -cmax)), 0, Q_ONE);
    }
    return q_lim(coll, 0, cmax);
}

/**
 * @brief Integrator (trim) of lane B with the increment limited to +-step.
 *
 * @llr LLR-FCS-CLB-330 Lane B shall limit the increments of its pitch, roll and yaw integrators as
 *      LLR-FCS-CLA-330 does.
 * @trace HLR-FCS-333, HLR-FCS-047
 */
static q16_t trim_b(q16_t x, q16_t inc, q16_t step, q16_t lim)
{
    return q_lim(q_add(x, q_lim(inc, -step, step)), -lim, lim);
}

/**
 * @brief Augmentation of lane B limited to its envelope.
 *
 * @llr LLR-FCS-CLB-331 Lane B shall limit the augmentation of each axis as LLR-FCS-CLA-331 does.
 * @trace HLR-FCS-333, HLR-FCS-047
 */
static q16_t aug_b(q16_t aug, q16_t size, q16_t stick_term, q16_t stab)
{
    q16_t lo = -size;
    q16_t hi = size;
    if (stick_term > 0) {
        lo = q_add(lo, -stick_term);
    } else {
        hi = q_add(hi, -stick_term);
    }
    if (stab > 0) {
        hi = q_add(hi, stab);
    } else {
        lo = q_add(lo, stab);
    }
    return q_lim(aug, lo, hi);
}

/**
 * @brief Lane B's pitch or roll output kept inside the band of the lane monitor, and followed.
 *
 * @llr LLR-FCS-CLB-334 Lane B shall limit a pitch or roll output and follow it as
 *      LLR-FCS-CLA-334 does, in Q16.16 arithmetic.
 * @trace HLR-FCS-333, HLR-FCS-047
 */
static q16_t env_b(q16_t *f, q16_t u, q16_t d0, q16_t stick_term, q16_t stab, q16_t wide, q16_t step,
                   azos_bool bind)
{
    q16_t y = u;
    q16_t x;
    if (bind) {
        q16_t lo = q_add(q_add(*f, -B_ENV_CYC), -wide);
        q16_t hi = q_add(q_add(*f, B_ENV_CYC), wide);
        hi = q_add(hi, (stick_term > 0) ? stick_term : 0);
        lo = q_add(lo, (stick_term < 0) ? stick_term : 0);
        hi = q_add(hi, (stab > 0) ? stab : 0);
        lo = q_add(lo, (stab < 0) ? stab : 0);
        y = q_add(d0, q_lim(q_add(u, -d0), lo, hi));
    }
    y = q_lim(y, -Q_ONE, Q_ONE);
    x = q_add(y, -d0);
    *f = bind ? q_add(*f, q_lim(q_add(x, -*f), -step, step)) : x;
    return y;
}

/**
 * @brief One step of lane B's control law.
 *
 * @llr LLR-FCS-CLB-009 Lane B shall implement the pitch, roll and yaw behaviour of
 *      LLR-FCS-CLA-005 to LLR-FCS-CLA-009 in Q16.16 arithmetic with the same gains.
 * @llr LLR-FCS-CLB-010 Lane B shall implement the transition offsets of LLR-FCS-CLA-010 and
 *      the limits and mixing of LLR-FCS-CLA-011 in Q16.16 arithmetic, converting the axis and
 *      servo outputs and the integrators to real numbers at the interface.
 * @llr LLR-FCS-CLB-335 Lane B shall pass its pitch and roll outputs through LLR-FCS-CLB-334 as
 *      LLR-FCS-CLA-335 does, with B_ENV_ARM frames.
 * @llr LLR-FCS-CLB-241 Lane B shall implement the yaw loop off of LLR-FCS-CLA-241 and the zero
 *      pedal feedforward in autorotation of LLR-FCS-CLA-242 in Q16.16 arithmetic.
 * @trace HLR-FCS-041, HLR-FCS-042, HLR-FCS-043, HLR-FCS-044, HLR-FCS-045, HLR-FCS-046, HLR-FCS-047,
 *        HLR-FCS-233
 */
static void claw_b_step(void *state, const fcs_claw_in_t *in, fcs_claw_out_t *out)
{
    claw_b_t *s = (claw_b_t *)state;
    q16_t ax[AXIS_COUNT];
    q16_t ped_ff;
    q16_t e;
    q16_t c_prev;
    q16_t c_wide;
    q16_t c_step;
    q16_t z0;
    azos_bool env;
    azos_u8 k;
    q16_t q = q_from(in->q);
    q16_t p = q_from(in->p);
    q16_t r = q_from(in->r);
    azos_u8 ground = in->on_ground ? 1u : 0u;
    azos_u8 yaw_off = in->yaw_off ? 1u : 0u;

    ax[AXIS_COLL] = heave_b(s, in);
    if (s->started == 0u) {
        s->c_slow = ax[AXIS_COLL];
    }
    c_prev = s->c_slow;
    s->c_slow = q_add(s->c_slow, q_mul(B_C_ALPHA, q_add(ax[AXIS_COLL], -s->c_slow)));
    e = q_add(ax[AXIS_COLL], -s->c_slow);
    c_wide = q_mul(B_AUG_KC, (e < 0) ? -e : e);
    e = q_add(s->c_slow, -c_prev);
    c_step = q_mul(B_AUG_KC, (e < 0) ? -e : e);
    ped_ff = -q_mul(B_KPED_FF, q_add(ax[AXIS_COLL], -B_HALF));
    if (in->heave_mode == HV_NR_GOV) {
        ped_ff = 0; /* autorotation: no engine torque to balance */
    }

    if (in->law == LAW_DIRECT) {
        s->i[INT_PITCH] = 0;
        s->i[INT_ROLL] = 0;
        s->i[INT_YAW] = 0;
        ax[AXIS_LON] = q_mul(B_KDIR, q_from(in->stick_lon));
        ax[AXIS_LAT] = q_mul(B_KDIR, q_from(in->stick_lat));
        ax[AXIS_PED] = q_add(q_mul(B_KDIR, q_from(in->pedal)), ped_ff);
        if (in->rates_ok) {
            ax[AXIS_LON] = q_add(ax[AXIS_LON], q_mul(B_KQD, q));
            ax[AXIS_LAT] = q_add(ax[AXIS_LAT], -q_mul(B_KPD, p));
            ax[AXIS_PED] = q_add(ax[AXIS_PED], -q_mul(B_KRD, r));
        }
    } else if ((ground != 0u) && (in->law == LAW_NORMAL)) {
        s->i[INT_PITCH] = 0;
        s->i[INT_ROLL] = 0;
        s->i[INT_YAW] = 0;
        ax[AXIS_LON] = q_mul(B_GROUND_STICK, q_from(in->stick_lon));
        ax[AXIS_LAT] = q_mul(B_GROUND_STICK, q_from(in->stick_lat));
        ax[AXIS_PED] = q_add(ped_ff, q_mul(B_KDIR, q_from(in->pedal)));
    } else {
        /* direct law + trim + bounded augmentation */
        q16_t s_lon = q_mul(B_KDIR, q_from(in->stick_lon));
        q16_t s_lat = q_mul(B_KDIR, q_from(in->stick_lat));
        q16_t s_ped = q_mul(B_KDIR, q_from(in->pedal));
        q16_t d_lon = q_add(s_lon, q_mul(B_KQD, q));
        q16_t d_lat = q_add(s_lat, -q_mul(B_KPD, p));
        q16_t d_ped = q_add(q_add(s_ped, ped_ff), -q_mul(B_KRD, r));
        q16_t loop_lon;
        q16_t loop_lat;
        if (in->law == LAW_DEGRADED) {
            e = q_from(in->q_cmd - in->q);
            s->i[INT_PITCH] = trim_b(s->i[INT_PITCH], q_mul(B_KIQR_DT, e), q_add(B_TRIM_STEP, c_step), B_INT_ATT);
            loop_lon = -q_mul(B_KQR, e);
            e = q_from(in->p_cmd - in->p);
            s->i[INT_ROLL] = trim_b(s->i[INT_ROLL], q_mul(B_KIPR_DT, e), q_add(B_TRIM_STEP, c_step), B_INT_ATT);
            loop_lat = q_mul(B_KPR, e);
        } else {
            e = q_from(in->theta_cmd - in->theta);
            s->i[INT_PITCH] = trim_b(s->i[INT_PITCH], q_mul(B_KITH_DT, e), q_add(B_TRIM_STEP, c_step), B_INT_ATT);
            loop_lon = -q_add(q_mul(B_KTH, e), -q_mul(B_KQ, q));
            e = q_from(in->phi_cmd - in->phi);
            s->i[INT_ROLL] = trim_b(s->i[INT_ROLL], q_mul(B_KIPH_DT, e), q_add(B_TRIM_STEP, c_step), B_INT_ATT);
            loop_lat = q_add(q_mul(B_KPH, e), -q_mul(B_KP, p));
        }
        ax[AXIS_LON] = q_add(q_add(d_lon, -s->i[INT_PITCH]),
                             aug_b(q_add(loop_lon, -d_lon), q_add(B_AUG_LON, c_wide), s_lon, q_mul(B_AUG_WQ, q)));
        ax[AXIS_LAT] = q_add(q_add(d_lat, s->i[INT_ROLL]),
                             aug_b(q_add(loop_lat, -d_lat), q_add(B_AUG_LAT, c_wide), s_lat, -q_mul(B_AUG_WP, p)));
        e = q_from(in->r_cmd - in->r);
        s->i[INT_YAW] = trim_b(s->i[INT_YAW], q_mul(B_KIR_DT, e), B_TRIM_STEP_YAW, B_INT_YAW);
        ax[AXIS_PED] = q_add(q_add(d_ped, s->i[INT_YAW]),
                             aug_b(q_add(q_add(ped_ff, q_mul(B_KR, e)), -d_ped), B_AUG_PED, s_ped,
                                   -q_mul(B_AUG_WR, r)));
    }

    if (in->yaw_off) {
        /* tail rotor drive failed: no yaw loop, the tail servo at mid-travel */
        s->i[INT_YAW] = 0;
        ax[AXIS_PED] = 0;
    }
    if ((s->started != 0u) && (((azos_u8)in->law != s->prev_law) || (ground != s->prev_ground) ||
                               (yaw_off != s->prev_yaw_off))) {
        for (k = 0u; k < AXIS_COUNT; k++) {
            s->fade[k] = q_add(q_add(s->prev[k], s->fade[k]), -ax[k]);
        }
    }
    for (k = 0u; k < AXIS_COUNT; k++) {
        s->fade[k] = q_mul(s->fade[k], B_FADE);
        s->prev[k] = ax[k];
        ax[k] = q_add(ax[k], s->fade[k]);
    }
    /* the band of the lane monitor */
    env = ((in->law == LAW_NORMAL) || (in->law == LAW_DEGRADED)) && (ground == 0u);
    if (!env) {
        s->env_arm = B_ENV_ARM;
    } else if (s->env_arm > 0u) {
        s->env_arm--;
    } else {
        /* binding */
    }
    ax[AXIS_LON] = env_b(&s->env_f[AXIS_LON], ax[AXIS_LON], q_mul(B_KQD, q), q_mul(B_KDIR, q_from(in->stick_lon)),
                         q_mul(B_AUG_WQ, q), c_wide, q_add(B_ENV_STEP, c_step), env && (s->env_arm == 0u));
    ax[AXIS_LAT] = env_b(&s->env_f[AXIS_LAT], ax[AXIS_LAT], -q_mul(B_KPD, p), q_mul(B_KDIR, q_from(in->stick_lat)),
                         -q_mul(B_AUG_WP, p), c_wide, q_add(B_ENV_STEP, c_step), env && (s->env_arm == 0u));
    s->prev[AXIS_LON] = q_add(ax[AXIS_LON], -s->fade[AXIS_LON]);
    s->prev[AXIS_LAT] = q_add(ax[AXIS_LAT], -s->fade[AXIS_LAT]);
    s->prev_law = (azos_u8)in->law;
    s->prev_ground = ground;
    s->prev_yaw_off = yaw_off;
    s->started = 1u;

    ax[AXIS_COLL] = q_lim(ax[AXIS_COLL], 0, Q_ONE);
    ax[AXIS_LON] = q_lim(ax[AXIS_LON], -Q_ONE, Q_ONE);
    ax[AXIS_LAT] = q_lim(ax[AXIS_LAT], -Q_ONE, Q_ONE);
    ax[AXIS_PED] = q_lim(ax[AXIS_PED], -Q_ONE, Q_ONE);

    z0 = q_mul(B_MIX_C, q_add(q_add(ax[AXIS_COLL], ax[AXIS_COLL]), -Q_ONE));
    out->servo[HAL_ACT_FWD] = q_to(q_lim(q_add(z0, -q_mul(B_MIX_CYC, ax[AXIS_LON])), -Q_ONE, Q_ONE));
    out->servo[HAL_ACT_LEFT] = q_to(q_lim(q_add(z0, q_mul(B_MIX_CYC, ax[AXIS_LAT])), -Q_ONE, Q_ONE));
    out->servo[HAL_ACT_RIGHT] = q_to(q_lim(q_add(z0, -q_mul(B_MIX_CYC, ax[AXIS_LAT])), -Q_ONE, Q_ONE));
    out->servo[HAL_ACT_TAIL] = q_to(ax[AXIS_PED]);
    if (in->rig_active) {
        for (k = 0u; k < HAL_ACTS; k++) {
            out->servo[k] = q_to(q_lim(q_from(in->rig[k]), -Q_ONE, Q_ONE));
        }
    }
    for (k = 0u; k < AXIS_COUNT; k++) { /* as many integrators as axes (static assert above) */
        out->axis[k] = q_to(ax[k]);
        out->integ[k] = q_to(s->i[k]);
    }
}

/** Lane B implementation. */
const fcs_claw_ops_t fcs_claw_b = {
    "B: Q16.16 fixed point", claw_b_init, claw_b_step, claw_b_equalize
};
