/**
 * @file test_fcs.c
 * @brief Unit tests of the flight-control software: utilities, voting and the three
 *        dissimilar control-law implementations (back-to-back).
 */
#include <math.h>
#include <stddef.h>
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

static ccdl_sensor_msg_t g_rx_msg;

static hal_status_t stub_ccdl_recv(void *ctx, uint8_t from, uint8_t ch, void *buf, uint16_t size,
                                   uint16_t *len)
{
    (void)ctx;
    if ((from != 1u) || (ch != CCDL_CH_SENSORS) || (size < sizeof(g_rx_msg))) {
        *len = 0u;
        return HAL_E_INVALID;
    }
    memcpy(buf, &g_rx_msg, sizeof(g_rx_msg));
    *len = (uint16_t)sizeof(g_rx_msg);
    return HAL_OK;
}

/* Lane B sends a sensor message to lane A, which runs its vote process. */
static bool rx_from_b(fcs_lane_t *l, uint32_t seq, uint8_t lane_field, bool corrupt)
{
    memset(&g_rx_msg, 0, sizeof(g_rx_msg));
    g_rx_msg.seq = seq;
    g_rx_msg.lane = lane_field;
    g_rx_msg.crc = azos_crc32(0u, &g_rx_msg, offsetof(ccdl_sensor_msg_t, crc));
    if (corrupt) {
        g_rx_msg.crc ^= 1u;
    }
    fcs_proc_vote(l);
    return l->p0.sens_fresh[1];
}

/* @verifies LLR-FCS-CCD-001 LLR-FCS-CCD-002 LLR-FCS-VOT-013 HLR-FCS-010 */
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
    UT_EQ(rx_from_b(&l, 11u, 1u, true), false);    /* CRC does not match */
    UT_EQ(l.p0.sens_stale[1], 4);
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
   HLR-FCS-012 HLR-FCS-013 */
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
    p0.rx_sens[2].hyd[0] = NAN;             /* not finite: never voted */
    p0.rx_sens[1].sel[1] = 400.0f;          /* lane B's selected altitude is wrong */
    p0.rx_sens[0].wow = 0u;                 /* lane A's weight-on-wheels contact is wrong */
    p0.rx_sens[2].buttons = 0x5u | 0x8u;    /* lane C has a stuck button */

    while (calls + 1u < value_persist) {
        fcs_vote_sensors(&p0);
        calls++;
    }
    UT_EQ(p0.in_failed[IN_SEL_ALT], 0);
    fcs_vote_sensors(&p0);
    calls++;
    UT_EQ(p0.in_failed[IN_SEL_ALT], 0x2);   /* lane B latched after 100 ms */
    UT_NEAR(p0.v.sel[1], 300.0, 1e-3);
    UT_NEAR(p0.v.hyd[0], 200.0, 1e-3);      /* NaN left out; two lanes, so not monitored */
    UT_EQ(p0.in_failed[IN_HYD1], 0);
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
        { "control laws: heave integrator at a moving collective limit", t_claw_heave_limit_backcalc },
        { "control laws: rigging override", t_claw_rigging },
        { "control laws: transition offset", t_claw_transition_fade },
        { "CCDL: integrity, sender and counter checks", t_ccdl_receive_checks },
        { "vote: cross-lane inputs monitored and isolated", t_vote_inputs_monitored },
    };
    (void)ut_run("Flight control software", cases, UT_COUNT(cases));
}
