/**
 * @file test_fcs.c
 * @brief Unit tests of the flight-control software: utilities, voting and the three
 *        dissimilar control-law implementations (back-to-back).
 */
#include <math.h>
#include <stddef.h>
#include <string.h>

#include "fcs_ccdl.h"
#include "fcs_claw_params.h"
#include "fcs_internal.h"
#include "fcs_maint_params.h"
#include "fcs_ser.h"
#include "fcs_util.h"
#include "fcs_vote_params.h"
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

/* Review R1-007: the mean of two finite values is finite, also when their sum is beyond the
   largest number (fcs_finite passes values up to 3e38), and it is the same number as before for
   ordinary values.
 * @verifies LLR-FCS-VOT-430 HLR-FCS-430 */
static void t_vote_mean_finite(void)
{
    static const float k_pairs[][2] = {
        { 0.10f, 0.12f }, { -0.3f, 0.7f }, { 1.0e-3f, 3.0e-3f }, { 123.456f, -0.001f }, { 0.1f, 0.2f }, { 1.0f / 3.0f, 0.7f }
    };
    bool two[3] = { true, false, true };
    float big[3] = { 2.9e38f, 0.0f, 2.9e38f };
    float mixed[3] = { 2.9e38f, 0.0f, -2.9e38f };
    unsigned i;
    UT_ASSERT(fcs_finite(big[0]));
    UT_ASSERT(fcs_finite(fcs_vote_value(big, two, false, NULL)));
    UT_NEAR(fcs_vote_value(big, two, false, NULL) / 2.9e38f, 1.0, 1e-6);
    UT_NEAR(fcs_vote_value(mixed, two, false, NULL), 0.0, 0.0);
    for (i = 0; i < UT_COUNT(k_pairs); i++) {
        float v[3] = { k_pairs[i][0], 99.0f, k_pairs[i][1] };
        volatile float sum = k_pairs[i][0] + k_pairs[i][1];
        UT_ASSERT(fcs_vote_value(v, two, false, NULL) == (0.5f * sum));
    }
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

/* Large errors, a moving stick and rates: the augmentation reaches its limits. */
static void shape_envelope(fcs_claw_in_t *in, unsigned k)
{
    float t = FCS_DT * (float)k;
    in->law = (k < FCS_FRAMES(3000u)) ? LAW_NORMAL : LAW_DEGRADED;
    in->theta_cmd = 0.4f * sinf(0.5f * t);
    in->q = 0.2f * sinf(t);
    in->phi_cmd = -0.5f;
    in->phi = 0.1f * sinf(t);
    in->p = 0.3f * cosf(t);
    in->q_cmd = 0.3f * sinf(0.4f * t);
    in->p_cmd = -0.4f;
    in->r_cmd = 0.5f * cosf(0.3f * t);
    in->r = 0.1f * sinf(0.9f * t);
    in->stick_lon = 0.3f * sinf(0.7f * t);
    in->stick_lat = -0.4f;
    in->pedal = 0.2f * cosf(0.6f * t);
    in->heave_mode = HV_DIRECT; /* a steady collective: no collective widening */
}

/** Is the augmentation within lo..hi of LLR-FCS-CLA-331 (tolerance for lane B's numbers)? */
static bool in_envelope(double aug, double size, double stick, double stab)
{
    double lo = -size - ((CLAW_KDIR * stick > 0.0) ? CLAW_KDIR * stick : 0.0) + ((stab < 0.0) ? stab : 0.0);
    double hi = size - ((CLAW_KDIR * stick < 0.0) ? CLAW_KDIR * stick : 0.0) + ((stab > 0.0) ? stab : 0.0);
    return (aug >= lo - 0.002) && (aug <= hi + 0.002);
}

/* @verifies LLR-FCS-CLA-330 LLR-FCS-CLA-331 LLR-FCS-CLA-332 LLR-FCS-CLA-333 LLR-FCS-CLB-330 LLR-FCS-CLB-331
   LLR-FCS-CLC-330 LLR-FCS-CLC-331 LLR-FCS-CLC-005 HLR-FCS-333 HLR-FCS-047 */
static void t_claw_envelope(void)
{
    const float integ[4] = { 0.1f, -0.1f, 0.05f, 0.5f };
    fcs_claw_out_t out[3];
    fcs_claw_in_t in;
    double worst;
    unsigned i, k, limited = 0u;
    claws_init(integ);
    worst = run_b2b(shape_envelope, FCS_FRAMES(6000u), out);
    UT_ASSERT(worst < 0.03); /* the three lanes agree at the limits too */
    for (i = 0; i < 3u; i++) {
        float prev[3] = { 0.1f, -0.1f, 0.05f };
        k_claws[i]->init(g_state[i]);
        k_claws[i]->equalize(g_state[i], integ);
        for (k = 0; k < FCS_FRAMES(6000u); k++) {
            double coll, d_lon, d_lat, d_ped, aug;
            unsigned a;
            base_input(&in);
            shape_envelope(&in, k);
            if (k == FCS_FRAMES(3000u)) {
                /* the law changes: the transition offset is not part of the envelope */
                k_claws[i]->init(g_state[i]);
                k_claws[i]->equalize(g_state[i], out[i].integ);
            }
            k_claws[i]->step(g_state[i], &in, &out[i]);
            coll = out[i].axis[AXIS_COLL];
            d_lon = CLAW_KDIR * in.stick_lon + CLAW_KQD * in.q;
            d_lat = CLAW_KDIR * in.stick_lat - CLAW_KPD * in.p;
            d_ped = CLAW_KDIR * in.pedal - CLAW_KPED_FF * (coll - CLAW_COLL_MID) - CLAW_KRD * in.r;
            aug = out[i].axis[AXIS_LON] - d_lon + out[i].integ[INT_PITCH];
            UT_ASSERT(in_envelope(aug, CLAW_AUG_LON, in.stick_lon, CLAW_AUG_WQ * in.q));
            if (fabs(aug) > CLAW_AUG_LON + 0.01) limited++;
            aug = out[i].axis[AXIS_LAT] - d_lat - out[i].integ[INT_ROLL];
            UT_ASSERT(in_envelope(aug, CLAW_AUG_LAT, in.stick_lat, -CLAW_AUG_WP * in.p));
            aug = out[i].axis[AXIS_PED] - d_ped - out[i].integ[INT_YAW];
            UT_ASSERT(in_envelope(aug, CLAW_AUG_PED, in.pedal, -CLAW_AUG_WR * in.r));
            /* the trim moves no faster than its rate */
            for (a = 0; a < 3u; a++) {
                double rate = (a == (unsigned)INT_YAW) ? CLAW_TRIM_RATE_YAW : CLAW_TRIM_RATE;
                UT_ASSERT(fabs((double)out[i].integ[a] - (double)prev[a]) <= rate * FCS_DT * 1.01 + 3e-5);
                prev[a] = out[i].integ[a];
            }
        }
        /* a lasting error: the roll trim runs at its rate the whole time */
        UT_NEAR(out[i].integ[INT_ROLL], -0.1 - CLAW_TRIM_RATE * 6.0, 0.01); /* lane B: the step in Q16.16 */
    }
    UT_ASSERT(limited > 100u); /* the limits were reached, not just respected */
    /* the collective moves by 0.4: pitch and roll may use CLAW_AUG_KC x 0.4 more, then less as the
       followed collective catches up */
    for (i = 0; i < 3u; i++) {
        double big = 0.0, late = 0.0;
        k_claws[i]->init(g_state[i]);
        for (k = 0; k < FCS_FRAMES(12000u); k++) {
            double aug;
            base_input(&in);
            in.heave_mode = HV_DIRECT;
            in.lever = (k < FCS_FRAMES(1000u)) ? 0.5f : 0.9f;
            in.theta_cmd = 0.5f; /* a large error: the augmentation sits on its limit */
            k_claws[i]->step(g_state[i], &in, &out[i]);
            aug = fabs(out[i].axis[AXIS_LON] + out[i].integ[INT_PITCH]);
            UT_ASSERT(aug <= CLAW_AUG_LON + CLAW_AUG_KC * 0.4 + 0.002);
            if (k == FCS_FRAMES(1100u)) big = aug;
            if (k == FCS_FRAMES(12000u) - 1u) late = aug;
        }
        UT_ASSERT(big > CLAW_AUG_LON + 0.3 * CLAW_AUG_KC * 0.4 && late < CLAW_AUG_LON + 0.05 * CLAW_AUG_KC * 0.4);
    }
}

/* @verifies LLR-FCS-CLA-334 LLR-FCS-CLA-335 LLR-FCS-CLB-334 LLR-FCS-CLB-335 LLR-FCS-CLC-334 LLR-FCS-CLC-335
   LLR-FCS-CLA-001 LLR-FCS-CLB-006 LLR-FCS-CLC-001 HLR-FCS-333 HLR-FCS-047 */
static void t_claw_monitor_band(void)
{
    /* frames before the band binds, the current one included (LLR-FCS-CLA-335) */
    const unsigned arm = FCS_FRAMES(CLAW_ENV_ARM);
    const double step = CLAW_ENV_RATE * FCS_DT;
    fcs_claw_out_t out[3];
    fcs_claw_in_t in;
    double at[3];
    unsigned i, k;
    for (i = 0; i < 3u; i++) {
        double f = 0.0, low = 0.0, before = 1.0;
        k_claws[i]->init(g_state[i]);
        for (k = 0; k < FCS_FRAMES(9000u); k++) {
            double x, d;
            base_input(&in);
            in.heave_mode = HV_DIRECT; /* a steady collective: no collective widening */
            /* an attitude error the trim takes seconds to remove, so the monitor's trim takes the
               augmentation in; then its reverse */
            in.theta_cmd = (k < FCS_FRAMES(5000u)) ? -0.03f : 0.03f;
            k_claws[i]->step(g_state[i], &in, &out[i]);
            x = out[i].axis[AXIS_LON]; /* less the rate damping, CLAW_KQD q = 0 */
            if (k + 1u < arm) {
                f = x; /* not binding yet: no limit, the follower is the output */
            } else {
                d = x - f;
                UT_ASSERT(fabs(d) <= CLAW_ENV_CYC + 0.002); /* inside the band about the follower */
                if (d < low) low = d;
                if (k == FCS_FRAMES(4990u)) before = d;
                f += (d > step) ? step : ((d < -step) ? -step : d);
            }
            if (k == FCS_FRAMES(5500u)) at[i] = x;
        }
        UT_ASSERT(fabs(before) < 0.01);                 /* the follower had taken the augmentation in */
        UT_ASSERT(low < -(CLAW_ENV_CYC - 0.005));       /* the reverse was limited by the band */
        UT_ASSERT(out[i].axis[AXIS_LON] - f < -0.05);  /* and the band still holds it back */
    }
    UT_NEAR(at[1], at[0], 0.01);
    UT_NEAR(at[2], at[0], 0.01);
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

/* Review R1-007: an equalisation with a value that is not a number changes no integrator, in each
   of the three laws and for each of the four integrators (before, lanes A and C took the NaN and
   lane B took it as 0).
 * @verifies LLR-FCS-CLA-430 LLR-FCS-CLB-430 LLR-FCS-CLC-430 HLR-FCS-432 */
static void t_claw_equalize_nan(void)
{
    const float integ[4] = { 0.1f, -0.2f, 0.3f, 0.55f };
    const float bad[3] = { NAN, INFINITY, -INFINITY };
    fcs_claw_in_t in;
    fcs_claw_out_t out;
    unsigned i, k, b, j;
    for (i = 0; i < 3u; i++) {
        for (b = 0; b < 3u; b++) {
            for (j = 0; j < 4u; j++) {
                float given[4] = { 0.25f, 0.25f, -0.25f, 0.8f };
                given[j] = bad[b];
                k_claws[i]->init(g_state[i]);
                k_claws[i]->equalize(g_state[i], integ);
                k_claws[i]->equalize(g_state[i], given);
                base_input(&in); /* zero errors: the integrators must not move */
                in.heave_mode = HV_ALT_HOLD;
                k_claws[i]->step(g_state[i], &in, &out);
                for (k = 0; k < 4u; k++) {
                    UT_NEAR(out.integ[k], integ[k], 1e-4);
                }
            }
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
        /* back-calculation: the integrator stops where integrator + 0.06 x 3 m/s is the limit */
        UT_NEAR(out.integ[INT_HEAVE], 0.7 - 0.06 * 3.0, 0.002);
        /* z0 = 0.6 (2 x 0.7 - 1) = 0.24 on every main-rotor servo with level cyclic */
        UT_NEAR(out.servo[HAL_ACT_LEFT] + out.servo[HAL_ACT_RIGHT], 2.0 * 0.24, 0.01);
        UT_NEAR(out.servo[HAL_ACT_LEFT] - out.servo[HAL_ACT_RIGHT], 0.8 * out.axis[AXIS_LAT], 1e-4);
        UT_NEAR(out.servo[HAL_ACT_FWD], 0.24 - 0.4 * out.axis[AXIS_LON], 0.01);
        UT_NEAR(out.servo[HAL_ACT_TAIL], out.axis[AXIS_PED], 1e-4);
    }
}

/**
 * The rotor-droop collective limit follows the present collective (fcs_guidance.c protections):
 * each frame it allows the last collective less 0.0002 per % of droop. Here the rotor is at 90 %
 * and the aircraft climbs 2.5 m/s faster than commanded (proportional term -0.15), as when the
 * lever comes back to the detent after a pull through the soft stop. Only the limit's own rate
 * may come off the collective; before HLR-FCS-200 the integrator was clamped to the limit and
 * lost the proportional term every frame, so the collective reached flat pitch in a few frames.
 */
/* @verifies LLR-FCS-CLA-004 LLR-FCS-CLB-008 LLR-FCS-CLC-004 HLR-FCS-200 */
static void t_claw_heave_limit_backcalc(void)
{
    const float integ[4] = { 0.0f, 0.0f, 0.0f, 0.6f };
    const float droop = 0.0002f * (95.0f - 90.0f); /* limit below the last collective, per frame */
    const unsigned frames = FCS_FRAMES(200u);
    fcs_claw_in_t in;
    fcs_claw_out_t out;
    float last;
    unsigned i, k;
    for (i = 0; i < 3u; i++) {
        k_claws[i]->init(g_state[i]);
        k_claws[i]->equalize(g_state[i], integ);
        last = 0.6f - 0.15f;
        for (k = 0; k < frames; k++) {
            base_input(&in);
            in.hdot_cmd = 0.0f;
            in.hdot = 2.5f;
            in.nr = 90.0f;
            in.coll_max = last - droop;
            k_claws[i]->step(g_state[i], &in, &out);
            UT_ASSERT(out.axis[AXIS_COLL] <= in.coll_max + 1e-4f); /* the limit holds */
            last = out.axis[AXIS_COLL];
        }
        /* the collective came down at the limit's rate, not to flat pitch ... */
        UT_NEAR(out.axis[AXIS_COLL], 0.45 - (double)droop * (double)frames, 0.003);
        /* ... and the integrator kept the proportional term above it */
        UT_NEAR(out.integ[INT_HEAVE] - out.axis[AXIS_COLL], 0.15, 0.003);
        /* limit released: the collective is the integrator plus the proportional term again */
        base_input(&in);
        in.hdot_cmd = 0.0f;
        in.hdot = 2.5f;
        k_claws[i]->step(g_state[i], &in, &out);
        UT_NEAR(out.axis[AXIS_COLL], last, 0.003);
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

/* ---- CCDL receive and cross-lane input monitoring -------------------------------------------- */

static uint8_t g_rx_wire[HAL_CCDL_MAX];
static uint16_t g_rx_len;

static hal_status_t stub_ccdl_recv(void *ctx, uint8_t from, uint8_t ch, void *buf, uint16_t size,
                                   uint16_t *len)
{
    (void)ctx;
    if ((from != 1u) || (ch != CCDL_CH_SENSORS) || (size < g_rx_len)) {
        *len = 0u;
        return HAL_E_INVALID;
    }
    memcpy(buf, g_rx_wire, g_rx_len);
    *len = g_rx_len;
    return HAL_OK;
}

/* Lane B sends a sensor message to lane A, which runs its vote process. */
static bool rx_from_b(fcs_lane_t *l, uint32_t seq, uint8_t lane_field, bool corrupt)
{
    ccdl_sensor_msg_t m;
    memset(&m, 0, sizeof(m));
    m.seq = seq;
    m.lane = lane_field;
    g_rx_len = fcs_ccdl_sens_encode(&m, g_rx_wire);
    if (corrupt) {
        g_rx_wire[FCS_CCDL_HDR_BYTES] ^= 1u;
    }
    fcs_proc_vote(l);
    return l->p0.sens_fresh[1];
}

/** Recompute the CRC-32 trailer of a serialised CCDL message after a change. */
static void reseal(uint8_t *b, uint16_t len)
{
    uint32_t c = azos_crc32(0u, b, (azos_size)(len - FCS_CCDL_CRC_BYTES));
    b[len - 4u] = (uint8_t)c;
    b[len - 3u] = (uint8_t)(c >> 8);
    b[len - 2u] = (uint8_t)(c >> 16);
    b[len - 1u] = (uint8_t)(c >> 24);
}

/* @verifies HLR-FCS-210 HLR-FCS-211 LLR-FCS-CCD-010 LLR-FCS-CCD-011 LLR-FCS-CCD-012 LLR-FCS-CCD-013
   LLR-FCS-CCD-014 LLR-FCS-CCD-015 LLR-FCS-SER-001 LLR-FCS-SER-002 LLR-FCS-SER-003 LLR-FCS-SER-004
   LLR-FCS-SER-005 LLR-FCS-SER-006 LLR-FCS-SER-007 LLR-FCS-SER-008 LLR-FCS-SER-009 LLR-FCS-SER-010
   LLR-FCS-SER-011 LLR-FCS-SER-012 LLR-FCS-SER-013 LLR-FCS-SER-014 LLR-FCS-SER-015 LLR-FCS-SER-016 */
static void t_ccdl_layout(void)
{
    static ccdl_sensor_msg_t s, sb;
    static ccdl_cmd_msg_t c, cb;
    uint8_t w[HAL_CCDL_MAX];
    uint8_t *p;
    uint16_t n;
    unsigned i;
    p = (uint8_t *)&s;
    for (i = 0; i < sizeof(s); i++) p[i] = (uint8_t)(i * 7u + 3u); /* every field non-zero */
    s.seq = 0x01020304u;
    s.lane = 1u;
    s.state = 2u;
    s.valid = 0xA55Au;
    s.imu.p = 0.125f;
    n = fcs_ccdl_sens_encode(&s, w);
    UT_EQ(n, FCS_CCDL_SENS_BYTES);
    UT_ASSERT(n <= HAL_CCDL_MAX);
    /* explicit layout: header, first payload field, CRC trailer */
    UT_EQ(w[0], FCS_CCDL_VERSION);
    UT_EQ(w[1], FCS_CCDL_TYPE_SENSORS);
    UT_EQ(w[2], 1);
    UT_EQ(w[3], 2);
    UT_EQ(w[4], 0x04);
    UT_EQ(w[7], 0x01);
    UT_EQ(w[8], 0x5A);
    UT_EQ(w[9], 0xA5);
    UT_EQ(w[10] | (w[11] << 8) | (w[12] << 16) | ((uint32_t)w[13] << 24), 0x3E000000u); /* 0.125f */
    UT_EQ(azos_load_le32(&w[n - 4u]), azos_crc32(0u, w, (azos_size)(n - 4u)));
    memset(&sb, 0, sizeof(sb));
    UT_EQ(fcs_ccdl_sens_decode(w, n, 1u, &sb), FCS_CCDL_OK);
    UT_EQ(memcmp(&sb.imu, &s.imu, offsetof(hal_imu_t, self_test) + 1u), 0);
    UT_EQ(sb.seq, s.seq);
    UT_EQ(sb.valid, s.valid);
    UT_EQ(memcmp(&sb.air, &s.air, sizeof(s.air)), 0);
    UT_EQ(memcmp(&sb.gnss, &s.gnss, sizeof(s.gnss)), 0);
    UT_EQ(memcmp(sb.eng, s.eng, sizeof(s.eng)), 0);
    UT_EQ(memcmp(sb.sel, s.sel, sizeof(s.sel)), 0);
    UT_EQ(sb.buttons, s.buttons);
    UT_EQ(sb.eng_sw[1], s.eng_sw[1]);
    UT_EQ(sb.route_stat, s.route_stat);
    UT_EQ(sb.route_id, s.route_id);
    UT_EQ(sb.route_crc, s.route_crc);
    /* each check has its own result, in order; a rejected message is left unchanged */
    UT_EQ(fcs_ccdl_sens_decode(w, (uint16_t)(n - 1u), 1u, &sb), FCS_CCDL_E_LENGTH);
    UT_EQ(fcs_ccdl_sens_decode(NULL, n, 1u, &sb), FCS_CCDL_E_LENGTH);
    w[20] ^= 0x40u;
    sb.seq = 77u;
    UT_EQ(fcs_ccdl_sens_decode(w, n, 1u, &sb), FCS_CCDL_E_CRC);
    UT_EQ(sb.seq, 77u);
    w[20] ^= 0x40u;
    w[0] = (uint8_t)(FCS_CCDL_VERSION + 1u);
    reseal(w, n);
    UT_EQ(fcs_ccdl_sens_decode(w, n, 1u, &sb), FCS_CCDL_E_VERSION);
    w[0] = FCS_CCDL_VERSION;
    w[1] = FCS_CCDL_TYPE_COMMANDS;
    reseal(w, n);
    UT_EQ(fcs_ccdl_sens_decode(w, n, 1u, &sb), FCS_CCDL_E_TYPE);
    w[1] = FCS_CCDL_TYPE_SENSORS;
    reseal(w, n);
    UT_EQ(fcs_ccdl_sens_decode(w, n, 2u, &sb), FCS_CCDL_E_LANE);
    UT_EQ(fcs_ccdl_sens_decode(w, n, 1u, &sb), FCS_CCDL_OK);
    UT_EQ(fcs_ccdl_cmd_decode(w, n, 1u, &cb), FCS_CCDL_E_LENGTH); /* a sensor message on channel 1 */

    p = (uint8_t *)&c;
    for (i = 0; i < sizeof(c); i++) p[i] = (uint8_t)(i * 5u + 1u);
    c.lane = 2u;
    c.fms_route_id = 0x11223344u;
    c.fms_route_crc = 0xCAFEF00Du;
    c.fms_leg = 3u;
    c.fms_phase = FMS_CRUISE;
    c.fms_obst_id = 0x0A0B0C0Du;
    c.fms_obst_crc = 0x55667788u;
    c.fms_obst_stat = 4u;
    c.fms_path_crc = 0x99AABBCCu;
    c.tail = (uint8_t)(TLB_DET | TLB_FAIL);
    n = fcs_ccdl_cmd_encode(&c, w);
    UT_EQ(n, FCS_CCDL_CMD_BYTES);
    UT_EQ(w[0], FCS_CCDL_VERSION);
    UT_EQ(w[1], FCS_CCDL_TYPE_COMMANDS);
    UT_EQ(w[n - 20u], 3);        /* FMS leg and phase, then the obstacle list and the path */
    UT_EQ(w[n - 19u], FMS_CRUISE);
    UT_EQ(w[n - 18u], 0x0D);     /* obstacle list number, least significant byte first */
    UT_EQ(w[n - 15u], 0x0A);
    UT_EQ(w[n - 14u], 0x88);     /* its CRC */
    UT_EQ(w[n - 10u], 4);        /* its check */
    UT_EQ(w[n - 9u], 0xCC);      /* path CRC */
    UT_EQ(w[n - 6u], 0x99);
    UT_EQ(w[n - 5u], TLB_DET | TLB_FAIL); /* tail rotor drive flags, just before the message CRC (layout 4) */
    memset(&cb, 0, sizeof(cb));
    UT_EQ(fcs_ccdl_cmd_decode(w, n, 2u, &cb), FCS_CCDL_OK);
    UT_EQ(cb.seq, c.seq);
    UT_EQ(cb.engaged, c.engaged);
    UT_EQ(cb.vote_out, c.vote_out);
    UT_EQ(cb.ap, c.ap);
    UT_EQ(memcmp(cb.servo, c.servo, sizeof(c.servo)), 0);
    UT_EQ(memcmp(cb.integ, c.integ, sizeof(c.integ)), 0);
    UT_EQ(memcmp(cb.guid, c.guid, sizeof(c.guid)), 0);
    UT_EQ(memcmp(cb.cue, c.cue, sizeof(c.cue)), 0);
    UT_EQ(cb.cue_stop, c.cue_stop);
    UT_EQ(memcmp(cb.act, c.act, sizeof(c.act)), 0);
    UT_EQ(cb.fms_route_id, c.fms_route_id);
    UT_EQ(cb.fms_route_crc, c.fms_route_crc);
    UT_EQ(cb.fms_leg, 3);
    UT_EQ(cb.fms_phase, FMS_CRUISE);
    UT_EQ(cb.fms_obst_id, c.fms_obst_id);
    UT_EQ(cb.fms_obst_crc, c.fms_obst_crc);
    UT_EQ(cb.fms_obst_stat, 4);
    UT_EQ(cb.fms_path_crc, c.fms_path_crc);
    UT_EQ(fcs_ccdl_cmd_decode(w, n, 0u, &cb), FCS_CCDL_E_LANE);
    {
        /* the serialiser never writes or reads past its buffer */
        fcs_wr_t wr;
        fcs_rd_t rd;
        uint8_t b[6] = { 0, 0, 0, 0, 0xEE, 0xEE };
        fcs_wr_init(&wr, b, 4u);
        fcs_wr_u16(&wr, 0x1234u);
        fcs_wr_u8(&wr, 0x56u);
        fcs_wr_u16(&wr, 0x789Au); /* does not fit */
        UT_ASSERT(wr.ovf);
        UT_EQ(wr.n, 3);
        UT_EQ(b[3], 0);
        UT_EQ(b[4], 0xEE);
        fcs_rd_init(&rd, b, 3u);
        UT_EQ(fcs_rd_u16(&rd), 0x1234);
        UT_EQ(fcs_rd_u32(&rd), 0u);
        UT_ASSERT(rd.ovf);
        UT_EQ(fcs_rd_u8(&rd), 0x56);
        UT_ASSERT(!fcs_crc_ok(b, 4u));
        fcs_wr_init(&wr, b, 6u);
        fcs_wr_u16(&wr, 0xBEEFu);
        fcs_wr_crc(&wr);
        UT_EQ(wr.n, 6);
        UT_ASSERT(fcs_crc_ok(b, 6u));
    }
}

/* ---- Fault log in NVM ---------------------------------------------------------------------- */

static uint8_t g_nvm[2048];

static hal_status_t stub_nvm_read(void *ctx, uint32_t addr, void *buf, uint32_t len)
{
    (void)ctx;
    if ((addr + len) > sizeof(g_nvm)) return HAL_E_PARAM;
    memcpy(buf, &g_nvm[addr], len);
    return HAL_OK;
}

static hal_status_t stub_nvm_write(void *ctx, uint32_t addr, const void *buf, uint32_t len)
{
    (void)ctx;
    if ((addr + len) > sizeof(g_nvm)) return HAL_E_PARAM;
    memcpy(&g_nvm[addr], buf, len);
    return HAL_OK;
}

/** Write a fault-log header of the version given (byte layout of LLR-FCS-LOG-001). */
static void put_log_header(uint16_t version, uint16_t count, uint16_t head, uint16_t cycles, uint32_t seq)
{
    fcs_wr_t w;
    fcs_wr_init(&w, &g_nvm[LOG_HDR_ADDR], (azos_u16)LOG_HDR_BYTES);
    fcs_wr_u32(&w, LOG_MAGIC);
    fcs_wr_u16(&w, version);
    fcs_wr_u16(&w, count);
    fcs_wr_u16(&w, head);
    fcs_wr_u16(&w, cycles);
    fcs_wr_u32(&w, seq);
    fcs_wr_crc(&w);
}

/* 16-bit fault codes and the site of the detection in the fault log (layout version 3), the
 * two lines of a record, and the migration of version 1 and 2 logs.
 * @verifies HLR-FCS-062 HLR-FCS-214 LLR-FCS-LOG-001 LLR-FCS-LOG-002 LLR-FCS-LOG-003 LLR-FCS-LOG-005
 *           LLR-FCS-LOG-006 LLR-FCS-LOG-007 LLR-FCS-MNT-602 LLR-FCS-MNT-004 LLR-FCS-MNT-021
 *           LLR-FCS-MNT-022 */
static void t_fault_log_v3(void)
{
    static fcs_lane_t l;
    static hal_ops_t ops;
    static hal_t hal;
    char text[128];
    const uint8_t *h = &g_nvm[LOG_HDR_ADDR];
    uint8_t *r = &g_nvm[LOG_REC_ADDR];
    memset(&l, 0, sizeof(l));
    memset(&ops, 0, sizeof(ops));
    ops.nvm_read = stub_nvm_read;
    ops.nvm_write = stub_nvm_write;
    hal.ops = &ops;
    hal.ctx = NULL;
    l.hal = &hal;
    l.lane = 2u;
    memset(g_nvm, 0xFF, sizeof(g_nvm));
    /* blank NVM: formatted, first power cycle */
    fcs_log_init(&l);
    UT_EQ(l.p2.power_cycles, 1);
    UT_EQ(l.p2.log_seq, 1u);
    UT_EQ(l.p2.log_count, 0);
    UT_EQ(azos_load_le32(h), LOG_MAGIC);
    UT_EQ(h[4] | (h[5] << 8), LOG_VERSION);
    UT_EQ(h[10] | (h[11] << 8), 1);
    UT_ASSERT(fcs_crc_ok(h, (azos_u16)LOG_HDR_BYTES));
    /* a fault code above 255 is logged in full */
    l.p2.n_faults = 1u;
    l.p2.faults[0].code = (uint16_t)FLT_FMS_DISAGREE;
    l.p2.faults[0].detail = 6u;
    l.p2.faults[0].source = 0x2405u;  /* lane C, partition 4, process 5 */
    l.p2.faults[0].file = AZOS_FILE_FCS_FMS;
    l.p2.faults[0].func_crc = 0xE1E0u;
    l.p2.faults[0].line = 1234u;
    l.p2.pending[0] = 0u;
    l.p2.n_pending = 1u;
    l.p2.uptime_frames = 2u * FCS_RATE_HZ + FCS_RATE_HZ / 20u; /* 2.05 s */
    UT_ASSERT(fcs_log_write_pending(&l));
    UT_ASSERT(!fcs_log_write_pending(&l));
    UT_EQ(LOG_REC_BYTES, 28u);
    UT_EQ(azos_load_le32(&r[0]), 1u);   /* sequence number */
    UT_EQ(azos_load_le32(&r[4]), 205u); /* 2.05 s in 10 ms */
    UT_EQ(r[8] | (r[9] << 8), 1);       /* power cycle */
    UT_EQ(r[10] | (r[11] << 8), 305);   /* code, little-endian */
    UT_EQ(r[12], 6);                    /* detail */
    UT_EQ(r[13], PH_POWER_UP);
    UT_EQ(r[15], 2);                    /* lane */
    UT_EQ(r[16] | (r[17] << 8), 0x2405); /* source */
    UT_EQ(r[18] | (r[19] << 8), AZOS_FILE_FCS_FMS);
    UT_EQ(r[20] | (r[21] << 8), 0xE1E0); /* function-name CRC */
    UT_EQ(r[22] | (r[23] << 8), 1234);  /* line */
    UT_ASSERT(fcs_crc_ok(r, (azos_u16)LOG_REC_BYTES));
    UT_EQ(l.p2.log_count, 1);
    UT_EQ(l.p2.log_seq, 2u);
    UT_ASSERT(fcs_log_read(&l, 0u, text, sizeof(text)));
    UT_ASSERT(strcmp(text, "#1 PC1 T+2.05s 305 FMS LANE DISAGREE CAUTION DETAIL 6 POWER_UP") == 0);
    UT_ASSERT(strlen(text) < HAL_MAINT_MAX);
    UT_ASSERT(fcs_log_read_site(&l, 0u, text, sizeof(text)));
    UT_ASSERT(strcmp(text, "  SRC C/P4/5 FILE apps/fcs/src/fcs_fms.c LINE 1234 FUNC 0xE1E0") == 0);
    UT_ASSERT(!fcs_log_read(&l, 1u, text, sizeof(text)));
    UT_ASSERT(!fcs_log_read_site(&l, 1u, text, sizeof(text)));
    /* the module and no process; a lane number out of range is printed as a number */
    l.p2.faults[0].source = 0x1FFFu;
    l.p2.faults[0].file = 0u;
    l.p2.pending[0] = 0u;
    l.p2.n_pending = 1u;
    UT_ASSERT(fcs_log_write_pending(&l));
    UT_ASSERT(fcs_log_read_site(&l, 0u, text, sizeof(text)));
    UT_ASSERT(strstr(text, "  SRC B/MOD FILE ? LINE 1234") == text);
    l.p2.faults[0].source = 0x5203u;
    l.p2.pending[0] = 0u;
    l.p2.n_pending = 1u;
    UT_ASSERT(fcs_log_write_pending(&l));
    UT_ASSERT(fcs_log_read_site(&l, 0u, text, sizeof(text)));
    UT_ASSERT(strstr(text, "  SRC 5/P2/3 ") == text);
    fcs_log_clear(&l);
    l.p2.n_faults = 1u;
    l.p2.faults[0].source = 0x2405u;
    l.p2.faults[0].file = AZOS_FILE_FCS_FMS;
    l.p2.pending[0] = 0u;
    l.p2.n_pending = 1u;
    UT_ASSERT(fcs_log_write_pending(&l));
    /* the next power cycle keeps the record (the fourth written: sequence number 4) */
    fcs_log_init(&l);
    UT_EQ(l.p2.power_cycles, 2);
    UT_EQ(l.p2.log_count, 1);
    UT_EQ(l.p2.log_seq, 5u);
    UT_ASSERT(fcs_log_read(&l, 0u, text, sizeof(text)));
    UT_ASSERT(strstr(text, "#4 PC1 T+2.05s 305 FMS LANE DISAGREE") == text);
    /* a damaged record is shown as such, with no site line */
    r[11] ^= 0x01u;
    UT_ASSERT(fcs_log_read(&l, 0u, text, sizeof(text)));
    UT_ASSERT(strstr(text, "CORRUPT RECORD") != NULL);
    UT_ASSERT(!fcs_log_read_site(&l, 0u, text, sizeof(text)));
    /* a version 1 log (8-bit codes): power cycles and sequence number kept, records erased */
    put_log_header(LOG_VERSION_V1, 5u, 5u, 7u, 42u);
    fcs_log_init(&l);
    UT_EQ(l.p2.log_count, 0);
    UT_EQ(l.p2.log_head, 0);
    UT_EQ(l.p2.log_seq, 42u);
    UT_EQ(l.p2.power_cycles, 8);
    UT_EQ(h[4] | (h[5] << 8), LOG_VERSION);
    UT_ASSERT(fcs_crc_ok(h, (azos_u16)LOG_HDR_BYTES));
    UT_ASSERT(!fcs_log_read(&l, 0u, text, sizeof(text)));
    /* a version 2 log (20-byte records, no site): the same, even with more records than now fit */
    put_log_header(LOG_VERSION_V2, (uint16_t)(LOG_CAP + 1u), 3u, 9u, 77u);
    fcs_log_init(&l);
    UT_EQ(l.p2.log_count, 0);
    UT_EQ(l.p2.log_head, 0);
    UT_EQ(l.p2.log_seq, 77u);
    UT_EQ(l.p2.power_cycles, 10);
    UT_EQ(h[4] | (h[5] << 8), LOG_VERSION);
    /* an unknown version, a wrong CRC or an impossible count: formatted */
    put_log_header(LOG_VERSION + 1u, 1u, 1u, 7u, 42u);
    fcs_log_init(&l);
    UT_EQ(l.p2.power_cycles, 1);
    UT_EQ(l.p2.log_seq, 1u);
    put_log_header(LOG_VERSION, 1u, 1u, 7u, 42u);
    g_nvm[LOG_HDR_ADDR + 8u] ^= 0x01u;
    fcs_log_init(&l);
    UT_EQ(l.p2.power_cycles, 1);
    put_log_header(LOG_VERSION, LOG_CAP + 1u, 1u, 7u, 42u);
    fcs_log_init(&l);
    UT_EQ(l.p2.power_cycles, 1);
    UT_EQ(l.p2.log_count, 0);
}

/* @verifies LLR-FCS-CCD-001 LLR-FCS-CCD-002 LLR-FCS-CCD-004 LLR-FCS-VOT-013 HLR-FCS-010 HLR-FCS-211 */
static void t_ccdl_receive_checks(void)
{
    static fcs_lane_t l;
    static hal_ops_t ops;
    static hal_t hal;
    const uint32_t limit = FCS_FRAMES(30u);
    uint32_t k;
    memset(&l, 0, sizeof(l));
    memset(&ops, 0, sizeof(ops));
    ops.ccdl_recv = stub_ccdl_recv;
    hal.ops = &ops;
    hal.ctx = NULL;
    l.hal = &hal;
    l.lane = 0u;
    UT_EQ(rx_from_b(&l, 10u, 1u, false), true);
    UT_EQ(l.p0.sens_stale[1], 0);
    UT_EQ(rx_from_b(&l, 10u, 1u, false), false);   /* repeated */
    UT_EQ(rx_from_b(&l, 9u, 1u, false), false);    /* older: replayed or out of order */
    UT_EQ(rx_from_b(&l, 11u, 2u, false), false);   /* claims to come from lane C */
    UT_EQ(l.p0.ccdl_rej[1][CCDL_CH_SENSORS], 1u << FCS_CCDL_E_LANE);
    UT_EQ(rx_from_b(&l, 11u, 1u, true), false);    /* CRC does not match */
    UT_EQ(l.p0.sens_stale[1], 4);
    UT_EQ(l.p0.ccdl_rej[1][CCDL_CH_SENSORS], (1u << FCS_CCDL_E_LANE) | (1u << FCS_CCDL_E_CRC));
    UT_EQ(l.p0.ccdl_rej_hold[1][CCDL_CH_SENSORS], FCS_CCDL_REJ_HOLD);
    UT_EQ(rx_from_b(&l, 11u, 1u, false), true);
    UT_EQ(l.p0.sens_stale[1], 0);
    /* Lane B restarts and counts again from 3: taken back once its link has gone stale. */
    for (k = 0u; k < limit; k++) {
        UT_EQ(rx_from_b(&l, 3u, 1u, false), false);
    }
    UT_EQ(rx_from_b(&l, 3u, 1u, false), true);
    UT_EQ(rx_from_b(&l, 3u, 1u, false), false);
    /* The counter wraps around. */
    l.p0.last_sens_seq[1] = 0xFFFFFFFEu;
    UT_EQ(rx_from_b(&l, 1u, 1u, false), true);
    UT_EQ(rx_from_b(&l, 0xFFFFFFFFu, 1u, false), false);
}

/* @verifies LLR-FCS-VOT-010 LLR-FCS-VOT-011 LLR-FCS-VOT-012 LLR-FCS-VOT-015 LLR-FCS-VOT-016
   LLR-FCS-VOT-432 HLR-FCS-012 HLR-FCS-013 HLR-FCS-432 */
static void t_vote_inputs_monitored(void)
{
    static fcs_p0_t p0;
    const uint32_t value_persist = FCS_FRAMES(100u);
    const uint32_t discrete_persist = FCS_FRAMES(1000u);
    uint32_t calls = 0u;
    uint8_t l;
    memset(&p0, 0, sizeof(p0));
    for (l = 0; l < 3u; l++) {
        ccdl_sensor_msg_t *m = &p0.rx_sens[l];
        p0.sens_fresh[l] = true;
        m->hyd[0] = 200.0f;
        m->hyd[1] = 205.0f;
        m->bus_volts = 28.0f;
        m->sel[0] = 0.01f;
        m->sel[1] = 300.0f;
        m->sel[2] = 20.0f;
        m->wow = 1u;
        m->eng_sw[0] = HAL_ENG_SW_FLY;
        m->eng_sw[1] = HAL_ENG_SW_FLY;
        m->buttons = 0x5u;
    }
    p0.rx_sens[0].sel[0] = 6.275f;          /* heading either side of north: agrees */
    p0.rx_sens[2].hyd[0] = NAN;             /* not finite: never voted, and counted for it */
    p0.rx_sens[1].sel[1] = 400.0f;          /* lane B's selected altitude is wrong */
    p0.rx_sens[0].wow = 0u;                 /* lane A's weight-on-wheels contact is wrong */
    p0.rx_sens[2].buttons = 0x5u | 0x8u;    /* lane C has a stuck button */

    while (calls + 1u < value_persist) {
        fcs_vote_sensors(&p0);
        calls++;
    }
    UT_EQ(p0.in_failed[IN_SEL_ALT], 0);
    UT_EQ(p0.in_failed[IN_HYD1], 0);
    UT_NEAR(p0.v.hyd[0], 200.0, 1e-3);      /* NaN left out from the first vote */
    fcs_vote_sensors(&p0);
    calls++;
    UT_EQ(p0.in_failed[IN_SEL_ALT], 0x2);   /* lane B latched after 100 ms */
    UT_NEAR(p0.v.sel[1], 300.0, 1e-3);
    UT_NEAR(p0.v.hyd[0], 200.0, 1e-3);
    UT_EQ(p0.in_failed[IN_HYD1], 0x4);      /* lane C latched after 100 ms: a value that is not a number
                                               needs no third lane to tell whose it is (review R1-007) */
    UT_EQ(p0.in_failed[IN_HYD2], 0);
    UT_NEAR(fcs_wrap_pi(p0.v.sel[0] - 0.01f), 0.0, 0.01);
    UT_EQ(p0.in_failed[IN_SEL_HDG], 0);
    UT_EQ(p0.v.wow, true);
    UT_EQ(p0.v.buttons, 0x5u);
    UT_EQ(p0.v.eng_sw[0], HAL_ENG_SW_FLY);
    UT_EQ(p0.in_failed[IN_WOW], 0);

    while (calls + 1u < discrete_persist) {
        fcs_vote_sensors(&p0);
        calls++;
    }
    UT_EQ(p0.in_failed[IN_WOW], 0);
    UT_EQ(p0.in_failed[IN_BUTTONS], 0);
    fcs_vote_sensors(&p0);
    UT_EQ(p0.in_failed[IN_WOW], 0x1);       /* lane A latched after 1 s */
    UT_EQ(p0.in_failed[IN_BUTTONS], 0x4);   /* lane C latched after 1 s */
    UT_EQ(p0.in_failed[IN_ENG_SW1], 0);
    UT_EQ(p0.v.wow, true);                  /* lanes B and C agree */
    UT_EQ(p0.v.buttons, 0x5u);
    UT_NEAR(p0.v.sel[1], 300.0, 1e-3);      /* lanes A and C */
}

/** The three lanes' cockpit discretes, the same in each. */
static void switches(fcs_p0_t *p0, uint8_t wow, uint8_t eng1, uint8_t direct, uint8_t maint)
{
    uint8_t l;
    for (l = 0; l < 3u; l++) {
        ccdl_sensor_msg_t *m = &p0->rx_sens[l];
        p0->sens_fresh[l] = true;
        m->hyd[0] = 200.0f;
        m->hyd[1] = 205.0f;
        m->bus_volts = 28.0f;
        m->wow = wow;
        m->eng_sw[0] = eng1;
        m->eng_sw[1] = HAL_ENG_SW_FLY;
        m->direct_sw = direct;
        m->maint_sw = maint;
    }
}

/** Run the vote n times with the same discretes. */
static void vote_n(fcs_p0_t *p0, uint32_t n)
{
    while (n-- > 0u) {
        fcs_vote_sensors(p0);
    }
}

/* @verifies LLR-FCS-VOT-017 LLR-FCS-VOT-018 HLR-FCS-335 */
static void t_vote_debounce(void)
{
    static fcs_p0_t p0;
    const uint32_t f_ms = 1000u / FCS_RATE_HZ;           /* ms per vote */
    uint32_t i;
    memset(&p0, 0, sizeof(p0));
    /* the first vote is taken as it is: on the ground, engine 1 at FLY */
    switches(&p0, 1u, HAL_ENG_SW_FLY, 0u, 0u);
    vote_n(&p0, 1u);
    UT_EQ(p0.v.wow, true);
    UT_EQ(p0.v.eng_sw[0], HAL_ENG_SW_FLY);
    UT_EQ(p0.v.direct_sw, false);
    /* lift-off with the oleo bouncing: every other vote, then VOT_WOW_DEBOUNCE - 1 votes off the
       ground: still on the ground */
    for (i = 0u; i < 4u * VOT_WOW_DEBOUNCE; i++) {
        switches(&p0, (uint8_t)(i & 1u), HAL_ENG_SW_FLY, 0u, 0u);
        vote_n(&p0, 1u);
        UT_EQ(p0.v.wow, true);
    }
    switches(&p0, 0u, HAL_ENG_SW_FLY, 0u, 0u);
    vote_n(&p0, VOT_WOW_DEBOUNCE - 1u);
    UT_EQ(p0.v.wow, true);
    vote_n(&p0, 1u);
    UT_EQ(p0.v.wow, false);                             /* airborne 50 ms after the last bounce */
    /* touchdown bounce: back on the ground for VOT_WOW_DEBOUNCE - 1 votes, then in the air */
    switches(&p0, 1u, HAL_ENG_SW_FLY, 0u, 0u);
    vote_n(&p0, VOT_WOW_DEBOUNCE - 1u);
    switches(&p0, 0u, HAL_ENG_SW_FLY, 0u, 0u);
    vote_n(&p0, 1u);
    UT_EQ(p0.v.wow, false);
    switches(&p0, 1u, HAL_ENG_SW_FLY, 0u, 0u);
    vote_n(&p0, VOT_WOW_DEBOUNCE);
    UT_EQ(p0.v.wow, true);
    /* DIRECT LAW and maintenance switches bouncing: no change; steady 50 ms: taken */
    for (i = 0u; i < 3u * VOT_SWITCH_DEBOUNCE; i++) {
        uint8_t b = ((i % 3u) == 0u) ? 1u : 0u;
        switches(&p0, 1u, HAL_ENG_SW_FLY, b, b);
        vote_n(&p0, 1u);
        UT_EQ(p0.v.direct_sw, false);
        UT_EQ(p0.v.maint_sw, false);
    }
    switches(&p0, 1u, HAL_ENG_SW_FLY, 1u, 1u);
    vote_n(&p0, VOT_SWITCH_DEBOUNCE);
    UT_EQ(p0.v.direct_sw, true);
    UT_EQ(p0.v.maint_sw, true);
    switches(&p0, 1u, HAL_ENG_SW_FLY, 0u, 1u);
    vote_n(&p0, VOT_SWITCH_DEBOUNCE - 1u);
    UT_EQ(p0.v.direct_sw, true);
    vote_n(&p0, 1u);
    UT_EQ(p0.v.direct_sw, false);
    switches(&p0, 1u, HAL_ENG_SW_FLY, 0u, 0u);
    vote_n(&p0, VOT_SWITCH_DEBOUNCE);
    UT_EQ(p0.v.maint_sw, false);
    /* a break-before-make engine switch moved from FLY to IDLE: 5 ms with neither contact, read
       as OFF; the voted switch goes from FLY to IDLE and is never OFF */
    switches(&p0, 1u, HAL_ENG_SW_OFF, 0u, 0u);
    vote_n(&p0, (5u + f_ms - 1u) / f_ms);
    UT_EQ(p0.v.eng_sw[0], HAL_ENG_SW_FLY);
    switches(&p0, 1u, HAL_ENG_SW_IDLE, 0u, 0u);
    for (i = 0u; i < VOT_ENG_SW_DEBOUNCE - 1u; i++) {
        vote_n(&p0, 1u);
        UT_EQ(p0.v.eng_sw[0], HAL_ENG_SW_FLY);
    }
    vote_n(&p0, 1u);
    UT_EQ(p0.v.eng_sw[0], HAL_ENG_SW_IDLE);
    /* a 20 ms bounce at OFF: still IDLE */
    switches(&p0, 1u, HAL_ENG_SW_OFF, 0u, 0u);
    vote_n(&p0, (20u + f_ms - 1u) / f_ms);
    UT_EQ(p0.v.eng_sw[0], HAL_ENG_SW_IDLE);
    switches(&p0, 1u, HAL_ENG_SW_IDLE, 0u, 0u);
    vote_n(&p0, 3u * VOT_ENG_SW_DEBOUNCE);
    UT_EQ(p0.v.eng_sw[0], HAL_ENG_SW_IDLE);
    /* moved to OFF: taken VOT_ENG_SW_DEBOUNCE votes (100 ms) later */
    switches(&p0, 1u, HAL_ENG_SW_OFF, 0u, 0u);
    vote_n(&p0, VOT_ENG_SW_DEBOUNCE - 1u);
    UT_EQ(p0.v.eng_sw[0], HAL_ENG_SW_IDLE);
    vote_n(&p0, 1u);
    UT_EQ(p0.v.eng_sw[0], HAL_ENG_SW_OFF);
    UT_EQ(p0.v.eng_sw[1], HAL_ENG_SW_FLY);
    /* the miscompare monitors see the votes before the debounce: no input failed */
    for (i = 0u; i < (uint32_t)IN_COUNT; i++) {
        UT_EQ(p0.in_failed[i], 0);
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
        { "vote: the mean of two finite values is finite", t_vote_mean_finite },
        { "vote: angles across north", t_vote_angle },
        { "vote: discrete majority", t_vote_majority },
        { "control laws A, B, C agree in NORMAL law", t_claw_normal_agree },
        { "control laws A, B, C agree in DEGRADED law", t_claw_degraded_agree },
        { "control laws in DIRECT law", t_claw_direct },
        { "control laws: envelope of the augmentation and rate of the trim", t_claw_envelope },
        { "control laws: pitch and roll kept inside the lane monitor's band", t_claw_monitor_band },
        { "control laws on the ground", t_claw_ground },
        { "control laws: equalisation", t_claw_equalize },
        { "control laws: equalisation with a value that is not a number", t_claw_equalize_nan },
        { "control laws: collective limit and mixing", t_claw_limits_and_mixing },
        { "control laws: heave integrator at a moving collective limit", t_claw_heave_limit_backcalc },
        { "control laws: rigging override", t_claw_rigging },
        { "control laws: transition offset", t_claw_transition_fade },
        { "CCDL: byte layout, version, type, lane and CRC checks", t_ccdl_layout },
        { "CCDL: integrity, sender and counter checks", t_ccdl_receive_checks },
        { "fault log: 16-bit codes and site, layout version 3, migrations", t_fault_log_v3 },
        { "vote: cross-lane inputs monitored and isolated", t_vote_inputs_monitored },
        { "vote: weight on wheels, switches and engine switches taken only when steady", t_vote_debounce },
    };
    (void)ut_run("Flight control software", cases, UT_COUNT(cases));
}
