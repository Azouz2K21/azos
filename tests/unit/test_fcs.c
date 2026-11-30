/**
 * @file test_fcs.c
 * @brief Unit tests of the flight-control software: utilities, voting and the three
 *        dissimilar control-law implementations (back-to-back).
 */
#include <math.h>
#include <string.h>

#include "fcs_internal.h"
#include "fcs_util.h"
#include "ut.h"

#define PI_F 3.14159265f

/* ---- Utilities ------------------------------------------------------------------------------- */

/* @verifies LLR-FCS-UTL-001 LLR-FCS-UTL-004 LLR-FCS-UTL-005 LLR-FCS-UTL-007 HLR-FCS-040 */
static void t_util_limits(void)
{
    UT_NEAR(fcs_clamp(2.0f, -1.0f, 1.0f), 1.0f, 0.0);
    UT_NEAR(fcs_clamp(-2.0f, -1.0f, 1.0f), -1.0f, 0.0);
    UT_NEAR(fcs_clamp(0.25f, -1.0f, 1.0f), 0.25f, 0.0);
    UT_NEAR(fcs_clamp(NAN, -1.0f, 1.0f), -1.0f, 0.0);
    UT_NEAR(fcs_deadband(0.04f, 0.05f), 0.0f, 0.0);
    UT_NEAR(fcs_deadband(-0.05f, 0.05f), 0.0f, 0.0);
    UT_NEAR(fcs_deadband(1.0f, 0.05f), 1.0f, 1e-6);
    UT_NEAR(fcs_deadband(-0.525f, 0.05f), -0.5f, 1e-6);
    UT_NEAR(fcs_rate_limit(1.0f, 0.0f, 0.1f), 0.1f, 1e-7);
    UT_NEAR(fcs_rate_limit(-1.0f, 0.0f, 0.1f), -0.1f, 1e-7);
    UT_NEAR(fcs_rate_limit(0.05f, 0.0f, 0.1f), 0.05f, 1e-7);
    UT_NEAR(fcs_absf(-2.5f), 2.5f, 0.0);
    UT_NEAR(fcs_absf(2.5f), 2.5f, 0.0);
}

/* @verifies LLR-FCS-UTL-002 LLR-FCS-UTL-003 HLR-FCS-020 */
static void t_util_wrap(void)
{
    UT_NEAR(fcs_wrap_pi(3.0f * PI_F / 2.0f), -PI_F / 2.0f, 1e-5);
    UT_NEAR(fcs_wrap_pi(-3.0f * PI_F / 2.0f), PI_F / 2.0f, 1e-5);
    UT_NEAR(fcs_wrap_pi(0.3f), 0.3f, 1e-6);
    UT_NEAR(fcs_wrap_2pi(-0.5f), 2.0f * PI_F - 0.5f, 1e-5);
    UT_NEAR(fcs_wrap_2pi(7.0f), 7.0f - 2.0f * PI_F, 1e-5);
    UT_ASSERT(fcs_wrap_2pi(2.0f * PI_F) < 2.0f * PI_F);
}

/* @verifies LLR-FCS-UTL-008 HLR-FCS-010 */
static void t_util_median(void)
{
    UT_NEAR(fcs_median3(1.0f, 2.0f, 3.0f), 2.0f, 0.0);
    UT_NEAR(fcs_median3(3.0f, 1.0f, 2.0f), 2.0f, 0.0);
    UT_NEAR(fcs_median3(2.0f, 3.0f, 1.0f), 2.0f, 0.0);
    UT_NEAR(fcs_median3(5.0f, 5.0f, 1.0f), 5.0f, 0.0);
    UT_NEAR(fcs_median3(-1.0f, 100.0f, 0.0f), 0.0f, 0.0);
}

/* ---- Voting ---------------------------------------------------------------------------------- */

/* @verifies LLR-FCS-VOT-001 LLR-FCS-VOT-003 HLR-FCS-010 HLR-FCS-011 */
static void t_vote_value(void)
{
    const float v[3] = { 1.0f, 10.0f, 2.0f };
    bool all[3] = { true, true, true };
    bool two[3] = { true, false, true };
    bool one[3] = { false, true, false };
    bool none[3] = { false, false, false };
    uint8_t n = 9u;
    UT_NEAR(fcs_vote_value(v, all, false, &n), 2.0f, 0.0);
    UT_EQ(n, 3);
    UT_NEAR(fcs_vote_value(v, two, false, &n), 1.5f, 0.0);
    UT_EQ(n, 2);
    UT_NEAR(fcs_vote_value(v, one, false, &n), 10.0f, 0.0);
    UT_EQ(n, 1);
    UT_NEAR(fcs_vote_value(v, none, false, &n), 0.0f, 0.0);
    UT_EQ(n, 0);
    UT_NEAR(fcs_vote_value(v, all, false, NULL), 2.0f, 0.0);
}

/* @verifies LLR-FCS-VOT-002 HLR-FCS-011 */
static void t_vote_angle(void)
{
    /* Headings either side of north: 359, 1 and 2 degrees vote to 1 degree, not 120. */
    const float d2r = PI_F / 180.0f;
    const float v[3] = { 359.0f * d2r, 1.0f * d2r, 2.0f * d2r };
    bool all[3] = { true, true, true };
    bool two[3] = { true, true, false };
    UT_NEAR(fcs_vote_value(v, all, true, NULL), 1.0f * d2r, 1e-5);
    /* 359 and 1 degrees average to north (0, or just below 2 pi in float) */
    UT_NEAR(fcs_wrap_pi(fcs_vote_value(v, two, true, NULL)), 0.0f, 1e-5);
    UT_ASSERT(fcs_vote_value(v, two, true, NULL) < 2.0f * PI_F);
}

/* @verifies LLR-FCS-VOT-004 HLR-FCS-013 */
static void t_vote_majority(void)
{
    bool all[3] = { true, true, true };
    bool two[3] = { true, true, false };
    bool none[3] = { false, false, false };
    bool v1[3] = { true, false, true };
    bool v2[3] = { true, false, false };
    UT_ASSERT(fcs_vote_majority(v1, all));
    UT_ASSERT(!fcs_vote_majority(v2, all));
    UT_ASSERT(!fcs_vote_majority(v2, two)); /* one of two is not a majority */
    UT_ASSERT(!fcs_vote_majority(v1, none));
}

/* ---- Control laws, back to back -------------------------------------------------------------- */

static uint64_t g_state[3][FCS_CLAW_STATE_BYTES / 8u];
static const fcs_claw_ops_t *const k_claws[3] = { &fcs_claw_a, &fcs_claw_b, &fcs_claw_c };

static void claws_init(const float integ[4])
{
    unsigned i;
    for (i = 0; i < 3u; i++) {
        k_claws[i]->init(g_state[i]);
        if (integ != NULL) {
            k_claws[i]->equalize(g_state[i], integ);
        }
    }
}

static void base_input(fcs_claw_in_t *in)
{
    memset(in, 0, sizeof(*in));
    in->law = LAW_NORMAL;
    in->heave_mode = HV_VSPEED;
    in->rates_ok = true;
    in->nr = 100.0f;
    in->coll_max = 1.0f;
    in->lever = 0.5f;
}

/** Run the three implementations side by side; return the largest servo difference. */
static double run_b2b(void (*shape)(fcs_claw_in_t *, unsigned), unsigned steps, fcs_claw_out_t out[3])
{
    fcs_claw_in_t in;
    double worst = 0.0;
    unsigned k, i, a;
    for (k = 0; k < steps; k++) {
        base_input(&in);
        shape(&in, k);
        for (i = 0; i < 3u; i++) {
            k_claws[i]->step(g_state[i], &in, &out[i]);
        }
        for (i = 1; i < 3u; i++) {
            for (a = 0; a < HAL_ACTS; a++) {
                double d = fabs((double)out[i].servo[a] - (double)out[0].servo[a]);
                if (d > worst) worst = d;
            }
        }
    }
    return worst;
}

static void shape_normal(fcs_claw_in_t *in, unsigned k)
{
    float t = FCS_DT * (float)k;
    in->theta = 0.05f * sinf(1.3f * t);
    in->q = 0.065f * cosf(1.3f * t);
    in->phi = 0.08f * sinf(0.9f * t);
    in->p = 0.072f * cosf(0.9f * t);
    in->r = 0.05f * sinf(0.4f * t);
    in->theta_cmd = 0.02f;
    in->phi_cmd = -0.05f;
    in->r_cmd = 0.1f * sinf(0.5f * t);
    in->hdot_cmd = 1.0f;
    in->hdot = 0.5f * sinf(0.7f * t);
}

static void shape_degraded(fcs_claw_in_t *in, unsigned k)
{
    float t = FCS_DT * (float)k;
    in->law = LAW_DEGRADED;
    in->heave_mode = HV_DIRECT;
    in->lever = 0.55f + 0.05f * sinf(t);
    in->q_cmd = 0.1f * sinf(0.8f * t);
    in->q = 0.05f * sinf(0.8f * t + 0.3f);
    in->p_cmd = -0.1f;
    in->p = 0.05f * cosf(t);
    in->r_cmd = 0.05f;
    in->r = 0.02f;
}

static void shape_direct(fcs_claw_in_t *in, unsigned k)
{
    float t = FCS_DT * (float)k;
    in->law = LAW_DIRECT;
    in->heave_mode = HV_DIRECT;
    in->stick_lon = 0.4f * sinf(t);
    in->stick_lat = -0.3f;
    in->pedal = 0.2f;
    in->lever = 0.6f;
    in->q = 0.05f;
    in->p = -0.04f;
    in->r = 0.03f;
}

static void shape_ground(fcs_claw_in_t *in, unsigned k)
{
    (void)k;
    in->on_ground = true;
    in->heave_mode = HV_GROUND;
    in->stick_lon = 0.5f;
    in->stick_lat = -0.5f;
}

/* @verifies LLR-FCS-CLA-003 LLR-FCS-CLA-005 LLR-FCS-CLA-007 LLR-FCS-CLA-011 LLR-FCS-CLB-001 LLR-FCS-CLB-002
   LLR-FCS-CLB-003 LLR-FCS-CLB-004 LLR-FCS-CLB-005 LLR-FCS-CLB-008 LLR-FCS-CLB-009 LLR-FCS-CLB-010
   LLR-FCS-CLC-003 LLR-FCS-CLC-004 LLR-FCS-CLC-005 LLR-FCS-CLC-006 HLR-FCS-041 HLR-FCS-047 */
static void t_claw_normal_agree(void)
{
    const float integ[4] = { 0.0f, 0.0f, 0.0f, 0.45f };
    fcs_claw_out_t out[3];
    double worst;
    claws_init(integ);
    worst = run_b2b(shape_normal, FCS_FRAMES(5000u), out);
    UT_ASSERT(worst < 0.02);
    /* the integrators move the same way */
    UT_NEAR(out[1].integ[INT_HEAVE], out[0].integ[INT_HEAVE], 0.005);
    UT_NEAR(out[2].integ[INT_HEAVE], out[0].integ[INT_HEAVE], 0.005);
    UT_ASSERT(out[0].integ[INT_HEAVE] > 0.45f); /* climb commanded above the measured rate */
}

/* @verifies LLR-FCS-CLA-006 LLR-FCS-CLB-009 LLR-FCS-CLC-005 HLR-FCS-042 */
static void t_claw_degraded_agree(void)
{
    fcs_claw_out_t out[3];
    double worst;
    claws_init(NULL);
    worst = run_b2b(shape_degraded, FCS_FRAMES(5000u), out);
    UT_ASSERT(worst < 0.02);
}

/* @verifies LLR-FCS-CLA-009 LLR-FCS-CLB-009 LLR-FCS-CLC-005 HLR-FCS-043 */
static void t_claw_direct(void)
{
    fcs_claw_out_t out[3];
    fcs_claw_in_t in;
    double worst;
    unsigned i;
    claws_init(NULL);
    worst = run_b2b(shape_direct, FCS_FRAMES(3000u), out);
    UT_ASSERT(worst < 0.01);
    /* After the transition offset has decayed: lon = 0.6 stick + 0.5 q, lat = 0.6 stick - 0.3 p. */
    for (i = 0; i < FCS_FRAMES(10000u); i++) {
        base_input(&in);
        shape_direct(&in, 0u);
        k_claws[0]->step(g_state[0], &in, &out[0]);
    }
    UT_NEAR(out[0].axis[AXIS_LON], 0.6 * 0.0 + 0.5 * 0.05, 0.005);
    UT_NEAR(out[0].axis[AXIS_LAT], 0.6 * -0.3 - 0.3 * -0.04, 0.005);
    UT_NEAR(out[0].axis[AXIS_COLL], 0.6, 0.001);
    UT_NEAR(out[0].integ[INT_PITCH], 0.0, 0.0);
}

/* @verifies LLR-FCS-CLA-001 LLR-FCS-CLA-003 LLR-FCS-CLA-008 LLR-FCS-CLB-006 LLR-FCS-CLC-001 HLR-FCS-044 */
static void t_claw_ground(void)
{
    fcs_claw_out_t out[3];
    double worst;
    unsigned i;
    claws_init(NULL);
    worst = run_b2b(shape_ground, FCS_FRAMES(4000u), out);
    UT_ASSERT(worst < 0.01);
    for (i = 0; i < 3u; i++) {
        UT_NEAR(out[i].axis[AXIS_COLL], 0.05, 0.002);      /* flat pitch */
        UT_NEAR(out[i].axis[AXIS_LON], 0.3 * 0.5, 0.002);  /* 0.3 x stick */
        UT_NEAR(out[i].axis[AXIS_LAT], 0.3 * -0.5, 0.002);
        UT_NEAR(out[i].integ[INT_ROLL], 0.0, 0.0);
    }
}

/* @verifies LLR-FCS-CLA-002 LLR-FCS-CLB-007 LLR-FCS-CLC-002 HLR-FCS-017 */
static void t_claw_equalize(void)
{
    const float integ[4] = { 0.1f, -0.2f, 0.3f, 0.55f };
    fcs_claw_in_t in;
    fcs_claw_out_t out;
    unsigned i, k;
    for (i = 0; i < 3u; i++) {
        k_claws[i]->init(g_state[i]);
        k_claws[i]->equalize(g_state[i], integ);
        base_input(&in); /* zero errors: the integrators must not move */
        in.heave_mode = HV_ALT_HOLD;
        k_claws[i]->step(g_state[i], &in, &out);
        for (k = 0; k < 4u; k++) {
            UT_NEAR(out.integ[k], integ[k], 1e-4);
        }
    }
}

/* @verifies LLR-FCS-CLA-004 LLR-FCS-CLA-011 LLR-FCS-CLB-010 LLR-FCS-CLC-006 HLR-FCS-040 HLR-FCS-045 */
static void t_claw_limits_and_mixing(void)
{
    const float integ[4] = { 0.0f, 0.0f, 0.0f, 0.9f };
    fcs_claw_in_t in;
    fcs_claw_out_t out;
    unsigned i, k;
    for (i = 0; i < 3u; i++) {
        k_claws[i]->init(g_state[i]);
        k_claws[i]->equalize(g_state[i], integ);
        for (k = 0; k < FCS_FRAMES(2000u); k++) {
            base_input(&in);
            in.heave_mode = HV_ALT_HOLD;
            in.coll_max = 0.7f;
            in.hdot_cmd = 3.0f;
            k_claws[i]->step(g_state[i], &in, &out);
        }
        UT_NEAR(out.axis[AXIS_COLL], 0.7, 1e-4);        /* held at the limit */
        UT_ASSERT(out.integ[INT_HEAVE] <= 0.7001f);     /* integrator clipped too */
        /* z0 = 0.6 (2 x 0.7 - 1) = 0.24 on every main-rotor servo with level cyclic */
        UT_NEAR(out.servo[HAL_ACT_LEFT] + out.servo[HAL_ACT_RIGHT], 2.0 * 0.24, 0.01);
        UT_NEAR(out.servo[HAL_ACT_LEFT] - out.servo[HAL_ACT_RIGHT], 0.8 * out.axis[AXIS_LAT], 1e-4);
        UT_NEAR(out.servo[HAL_ACT_FWD], 0.24 - 0.4 * out.axis[AXIS_LON], 0.01);
        UT_NEAR(out.servo[HAL_ACT_TAIL], out.axis[AXIS_PED], 1e-4);
    }
}

/* @verifies LLR-FCS-CLA-011 LLR-FCS-CLB-010 LLR-FCS-CLC-006 HLR-FCS-081 */
static void t_claw_rigging(void)
{
    fcs_claw_in_t in;
    fcs_claw_out_t out;
    unsigned i;
    for (i = 0; i < 3u; i++) {
        k_claws[i]->init(g_state[i]);
        base_input(&in);
        in.on_ground = true;
        in.heave_mode = HV_GROUND;
        in.rig_active = true;
        in.rig[HAL_ACT_FWD] = 0.5f;
        in.rig[HAL_ACT_TAIL] = -1.5f;
        k_claws[i]->step(g_state[i], &in, &out);
        UT_NEAR(out.servo[HAL_ACT_FWD], 0.5, 1e-4);
        UT_NEAR(out.servo[HAL_ACT_LEFT], 0.0, 1e-4);
        UT_NEAR(out.servo[HAL_ACT_TAIL], -1.0, 1e-4); /* limited */
    }
}

/* @verifies LLR-FCS-CLA-010 LLR-FCS-CLB-010 LLR-FCS-CLC-006 HLR-FCS-046 */
static void t_claw_transition_fade(void)
{
    fcs_claw_in_t in;
    fcs_claw_out_t out;
    unsigned i, k;
    for (i = 0; i < 3u; i++) {
        float before, after;
        k_claws[i]->init(g_state[i]);
        for (k = 0; k < FCS_FRAMES(500u); k++) {
            base_input(&in);
            shape_direct(&in, 0u);
            in.stick_lon = 0.8f;
            k_claws[i]->step(g_state[i], &in, &out);
        }
        before = out.axis[AXIS_LON];
        base_input(&in); /* change to NORMAL in flight with no attitude error */
        k_claws[i]->step(g_state[i], &in, &out);
        after = out.axis[AXIS_LON];
        UT_NEAR(after, before, 0.02);   /* no step on the change of law */
        for (k = 0; k < FCS_FRAMES(6000u); k++) {
            base_input(&in);
            k_claws[i]->step(g_state[i], &in, &out);
        }
        UT_NEAR(out.axis[AXIS_LON], 0.0, 0.01); /* the offset has decayed */
    }
}

void suite_fcs(void);
void suite_fcs(void)
{
    static const ut_case_t cases[] = {
        { "utilities: limits, dead band, rate limit", t_util_limits },
        { "utilities: angle wrapping", t_util_wrap },
        { "utilities: middle of three", t_util_median },
        { "vote: middle value, mean, single, none", t_vote_value },
        { "vote: angles across north", t_vote_angle },
        { "vote: discrete majority", t_vote_majority },
        { "control laws A, B, C agree in NORMAL law", t_claw_normal_agree },
        { "control laws A, B, C agree in DEGRADED law", t_claw_degraded_agree },
        { "control laws in DIRECT law", t_claw_direct },
        { "control laws on the ground", t_claw_ground },
        { "control laws: equalisation", t_claw_equalize },
        { "control laws: collective limit and mixing", t_claw_limits_and_mixing },
        { "control laws: rigging override", t_claw_rigging },
        { "control laws: transition offset", t_claw_transition_fade },
    };
    (void)ut_run("Flight control software", cases, UT_COUNT(cases));
}
