/**
 * @file test_cue.c
 * @brief Unit tests of the tactile cues of the active inceptors (apps/fcs/src/fcs_cue.c) and of
 *        the HAL inceptor cue output (hal/sitl/hal_sitl.c).
 */
#include <string.h>

#include "fcs_cue_params.h"
#include "fcs_envelope_params.h"
#include "fcs_internal.h"
#include "hal_sitl.h"
#include "ut.h"

static fcs_p0_t P0;

/** Engine torque in the hover of the tests, %. */
#define TQ 80.0f

/** A lane in a steady hover: NORMAL law, VSPEED heave, both engines flying, every sensor valid. */
static void hover(void)
{
    int i;
    memset(&P0, 0, sizeof(P0));
    P0.phase = PH_HOVER;
    P0.guid.law = LAW_NORMAL;
    P0.guid.heave_mode = HV_VSPEED;
    for (i = 0; i < SG_COUNT; i++) {
        P0.v.ok[i] = true;
    }
    P0.v.wow = false;
    P0.v.nr = 100.0f;
    P0.nav.att_ok = P0.nav.vel_ok = P0.nav.alt_ok = P0.nav.agl_ok = P0.nav.rate_ok = true;
    P0.nav.agl = 50.0f;
    P0.nav.ias = 0.0f;
    P0.eng.state[0] = (uint8_t)ENG_FLY;
    P0.eng.state[1] = (uint8_t)ENG_FLY;
    P0.eng.tq_margin = 40.0f;
    P0.eng.tot_margin = 100.0f;
    P0.eng.n1_margin = 20.0f;
    P0.v.eng[0].torque = TQ;
    P0.v.eng[1].torque = TQ;
    P0.claw_out.axis[AXIS_COLL] = 0.6f;
}

/** Expected lever position for a vertical speed (inverse lever schedule). */
static double lever(double hdot)
{
    double top = FCS_LEVER_DETENT_POS + FCS_LEVER_DETENT;
    double v = top + hdot / FCS_LEVER_CLIMB_MAX * (1.0 - top);
    return v > 1.0 ? 1.0 : v;
}

/* @verifies LLR-FCS-CUE-013 LLR-FCS-CUE-020 HLR-FCS-196 */
static void t_cue_inactive_phase(void)
{
    hover();
    P0.phase = PH_GROUND_OFF;
    P0.cue.fault = (uint8_t)(CUE_FLT_ENG | CUE_FLT_NAV | CUE_FLT_WRITE);
    fcs_cue_compute(&P0);
    UT_EQ(P0.cue.own.valid, false);
    UT_NEAR(P0.cue.own.coll_stop, 1.0, 1e-6);
    UT_ASSERT(P0.cue.own.coll_detent < 0.0f);
    UT_NEAR(P0.cue.own.shaker, 0.0, 1e-6);
    UT_EQ(P0.cue.fault, CUE_FLT_WRITE); /* data faults cleared, the output fault stays with the output */
}

/* @verifies LLR-FCS-CUE-003 LLR-FCS-CUE-004 LLR-FCS-CUE-005 LLR-FCS-CUE-011 LLR-FCS-CUE-012 LLR-FCS-CUE-014
 *           LLR-FCS-CUE-021 HLR-FCS-190 HLR-FCS-191 */
static void t_cue_soft_stop_limits(void)
{
    double w_per_n = 2.0 * CUE_W_PER_TQ / CUE_WEIGHT_N; /* two engines, hover sensitivity */
    hover();
    P0.eng.tq_margin = 10.0f;
    fcs_cue_compute(&P0);
    UT_EQ(P0.cue.own.valid, true);
    UT_NEAR(P0.cue.own.coll_stop, lever(CUE_K_CLIMB_HOVER * 10.0 * w_per_n), 1e-4);
    UT_EQ(P0.cue.own.stop_src, HAL_CUE_STOP_TORQUE);
    UT_EQ(P0.cue.own.oei, false);

    /* TOT closer to its limit than torque: the TOT margin gives the stop */
    hover();
    P0.eng.tq_margin = 10.0f;
    P0.eng.tot_margin = 4.0f;
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.coll_stop, lever(CUE_K_CLIMB_HOVER * 4.0 * CUE_TQF_PER_TOT * TQ * w_per_n), 1e-4);
    UT_EQ(P0.cue.own.stop_src, HAL_CUE_STOP_TOT);

    /* N1 closest */
    hover();
    P0.eng.tq_margin = 10.0f;
    P0.eng.n1_margin = 0.4f;
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.coll_stop, lever(CUE_K_CLIMB_HOVER * 0.4 * CUE_TQF_PER_N1 * TQ * w_per_n), 1e-4);
    /* the torque equivalent goes with the present torque: the same N1 margin at a lower torque
     * leaves less power */
    hover();
    P0.eng.tq_margin = 10.0f;
    P0.eng.n1_margin = 0.4f;
    P0.v.eng[0].torque = P0.v.eng[1].torque = TQ * 0.5f;
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.coll_stop, lever(CUE_K_CLIMB_HOVER * 0.4 * CUE_TQF_PER_N1 * TQ * 0.5 * w_per_n), 1e-3);
    UT_EQ(P0.cue.own.stop_src, HAL_CUE_STOP_N1);

    /* climbing already: the stop is above the present climb; forward flight halves the sensitivity */
    hover();
    P0.eng.tq_margin = 5.0f;
    P0.nav.hdot = 2.0f;
    P0.nav.ias = CUE_V_CLIMB_FWD + 10.0f;
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.coll_stop, lever(2.0 + CUE_K_CLIMB_FWD * 5.0 * w_per_n), 1e-4);

    /* plenty of margin: no stop within the lever travel and no source */
    hover();
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.coll_stop, 1.0, 1e-6);
    UT_EQ(P0.cue.own.stop_src, HAL_CUE_STOP_NONE);

    /* the stop moves through a first-order filter */
    hover();
    P0.eng.tq_margin = 10.0f;
    fcs_cue_compute(&P0);
    {
        double s0 = P0.cue.own.coll_stop;
        double target = lever(CUE_K_CLIMB_HOVER * 2.0 * w_per_n);
        P0.eng.tq_margin = 2.0f;
        fcs_cue_compute(&P0);
        UT_NEAR(P0.cue.own.coll_stop, s0 + (target - s0) * (FCS_DT / CUE_STOP_TAU), 1e-4);
    }
}

/* @verifies LLR-FCS-CUE-003 LLR-FCS-CUE-005 HLR-FCS-192 */
static void t_cue_soft_stop_oei(void)
{
    hover();
    P0.eng.state[1] = (uint8_t)ENG_FAILED;
    P0.eng.state[0] = (uint8_t)ENG_OEI;
    P0.eng.oei = true;
    P0.eng.tq_margin = 8.0f; /* to the OEI limit, as P1 publishes it */
    fcs_cue_compute(&P0);
    UT_EQ(P0.cue.own.oei, true);
    UT_NEAR(P0.cue.own.coll_stop, lever(CUE_K_CLIMB_HOVER * 8.0 * CUE_W_PER_TQ / CUE_WEIGHT_N), 1e-4);
    UT_EQ(P0.cue.own.stop_src, HAL_CUE_STOP_TORQUE);
}

/* @verifies LLR-FCS-CUE-001 LLR-FCS-CUE-002 HLR-FCS-196 HLR-FCS-197 */
static void t_cue_soft_stop_inhibited(void)
{
    hover();
    P0.eng.tq_margin = 1.0f;
    P0.v.wow = true;
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.coll_stop, 1.0, 1e-6);
    UT_EQ(P0.cue.own.stop_src, HAL_CUE_STOP_NONE);

    hover();
    P0.eng.tq_margin = 1.0f;
    P0.phase = PH_AUTOROTATION;
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.coll_stop, 1.0, 1e-6);

    hover();
    P0.eng.tq_margin = 1.0f;
    P0.eng.state[0] = (uint8_t)ENG_IDLE;
    P0.eng.state[1] = (uint8_t)ENG_OFF;
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.coll_stop, 1.0, 1e-6);
    UT_EQ(P0.cue.fault & CUE_FLT_ENG, 0);

    hover();
    P0.eng.tq_margin = 1.0f;
    P0.v.ok[SG_ENG2] = false;
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.coll_stop, 1.0, 1e-6);
    UT_EQ(P0.cue.fault & CUE_FLT_ENG, CUE_FLT_ENG);
    P0.v.ok[SG_ENG2] = true;
    fcs_cue_compute(&P0);
    UT_EQ(P0.cue.fault & CUE_FLT_ENG, 0);
}

/* @verifies LLR-FCS-CUE-004 LLR-FCS-CUE-006 LLR-FCS-CUE-007 LLR-FCS-CUE-008 HLR-FCS-191 HLR-FCS-193 */
static void t_cue_direct_and_detent(void)
{
    int i;
    hover();
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.coll_detent, FCS_LEVER_DETENT_POS, 1e-6);

    /* direct heave: the stop is the collective plus the excess power through the collective sensitivity */
    hover();
    P0.guid.law = LAW_DIRECT;
    P0.guid.heave_mode = HV_DIRECT;
    P0.eng.tq_margin = 10.0f;
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.coll_stop, 0.6 + 10.0 * CUE_W_PER_TQ * 2.0 * CUE_COLL_PER_W, 1e-4);
    /* the trim collective is learned in steady level flight and becomes the detent */
    UT_NEAR(P0.cue.own.coll_detent, 0.6, 1e-4);
    P0.claw_out.axis[AXIS_COLL] = 0.7f;
    for (i = 0; i < 2000; i++) {
        fcs_cue_compute(&P0);
    }
    UT_NEAR(P0.cue.own.coll_detent, 0.7, 1e-3);
    /* climbing: the trim is held */
    P0.nav.hdot = 3.0f;
    P0.claw_out.axis[AXIS_COLL] = 0.9f;
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.coll_detent, 0.7, 1e-3);
    /* on the ground the trim is forgotten: no detent in direct heave */
    P0.v.wow = true;
    fcs_cue_compute(&P0);
    UT_ASSERT(P0.cue.own.coll_detent < 0.0f);

    /* rotor-speed governing (autorotation): no detent */
    hover();
    P0.phase = PH_AUTOROTATION;
    P0.guid.heave_mode = HV_NR_GOV;
    fcs_cue_compute(&P0);
    UT_ASSERT(P0.cue.own.coll_detent < 0.0f);
}

/* @verifies LLR-FCS-CUE-009 LLR-FCS-CUE-010 LLR-FCS-CUE-015 LLR-FCS-CUE-016 LLR-FCS-CUE-017 LLR-FCS-CUE-018
 *           LLR-FCS-CUE-019 LLR-FCS-CUE-030 HLR-FCS-194 HLR-FCS-196 HLR-FCS-197 HLR-FCS-148 */
static void t_cue_shaker(void)
{
    double lim = FCS_ENV_PHI_LIM_FWD;
    double onset = CUE_ENV_ONSET * lim;
    double full = lim + CUE_ENV_OVER;
    hover();
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.shaker, 0.0, 1e-6);
    UT_EQ(P0.cue.own.shaker_src, 0);

    /* bank in forward flight, NORMAL law */
    hover();
    P0.fwd_mode = true;
    P0.nav.ias = 40.0f;
    P0.nav.gs = 40.0f;
    P0.nav.phi = (float)lim;
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.shaker, (lim - onset) / (full - onset), 1e-4);
    UT_EQ(P0.cue.own.shaker_src, HAL_CUE_SRC_BANK);
    /* the same bank in DIRECT law is inside the wider unprotected envelope */
    P0.guid.law = LAW_DIRECT;
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.shaker, 0.0, 1e-6);

    /* pitch at low speed */
    hover();
    P0.nav.theta = -(float)(FCS_ENV_THETA_LIM_TRC + CUE_ENV_OVER);
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.shaker, 1.0, 1e-5);
    UT_EQ(P0.cue.own.shaker_src, HAL_CUE_SRC_PITCH);

    /* speed half way to VNE and rotor speed half way down: largest wins, both reported */
    hover();
    P0.nav.ias = (float)((CUE_VNE_ONSET + CUE_VNE) * 0.5);
    P0.nav.gs = P0.nav.ias;
    P0.v.nr = (float)(CUE_NR_ONSET - (CUE_NR_ONSET - CUE_NR_FULL) * 0.75);
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.shaker, 0.75, 1e-4);
    UT_EQ(P0.cue.own.shaker_src, HAL_CUE_SRC_SPEED | HAL_CUE_SRC_NR_LOW);

    /* vortex ring: descent at low speed away from the ground; none close to the ground */
    hover();
    P0.nav.hdot = -(float)((CUE_VRS_SINK_ONSET + CUE_VRS_SINK_FULL) * 0.5);
    P0.nav.gs = 0.0f;
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.shaker, 0.5, 1e-4);
    UT_EQ(P0.cue.own.shaker_src, HAL_CUE_SRC_VRS);
    P0.nav.gs = (float)CUE_VRS_SPD_CLEAR;
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.shaker, 0.0, 1e-6);
    P0.nav.gs = 0.0f;
    P0.nav.agl = (float)(CUE_VRS_MIN_AGL * 0.5);
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.shaker, 0.0, 1e-6);

    /* obstacle proximity: the FMS's shaker level, airborne only */
    hover();
    P0.fms.prox_lvl = 0.6f;
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.shaker, 0.6, 1e-5);
    UT_EQ(P0.cue.own.shaker_src, HAL_CUE_SRC_OBST);
    P0.v.wow = true;
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.shaker, 0.0, 1e-6);
    P0.fms.prox_lvl = 0.0f;

    /* on the ground: nothing */
    hover();
    P0.v.wow = true;
    P0.nav.phi = (float)full;
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.shaker, 0.0, 1e-6);

    /* airborne without attitude: no bank condition and the navigation-data fault */
    hover();
    P0.nav.att_ok = false;
    P0.nav.phi = (float)full;
    fcs_cue_compute(&P0);
    UT_NEAR(P0.cue.own.shaker, 0.0, 1e-6);
    UT_EQ(P0.cue.fault & CUE_FLT_NAV, CUE_FLT_NAV);
}

/* ---- Vote and HAL output ------------------------------------------------------------------- */

static hal_inceptor_cue_t g_written;
static unsigned g_writes;
static hal_status_t g_ret;

static hal_status_t stub_cue_write(void *ctx, const hal_inceptor_cue_t *cue)
{
    (void)ctx;
    g_written = *cue;
    g_writes++;
    return g_ret;
}

static void set_lane_cue(fcs_lane_t *l, int j, float stop, float detent, float shaker, uint8_t src, uint8_t stop_src,
                         bool valid, bool oei)
{
    fcs_p0_t tmp;
    memset(&tmp, 0, sizeof(tmp));
    tmp.cue.own.coll_stop = stop;
    tmp.cue.own.coll_detent = detent;
    tmp.cue.own.shaker = shaker;
    tmp.cue.own.shaker_src = src;
    tmp.cue.own.stop_src = stop_src;
    tmp.cue.own.valid = valid;
    tmp.cue.own.oei = oei;
    fcs_cue_pack(&tmp, &l->p0.rx_cmd[j]);
}

/* @verifies LLR-FCS-CUE-022 LLR-FCS-CUE-023 LLR-FCS-CUE-024 LLR-FCS-CUE-025 HLR-FCS-195 HLR-FCS-197 HLR-HAL-050 */
static void t_cue_vote_and_output(void)
{
    static fcs_lane_t l;
    static hal_ops_t ops;
    static hal_t hal;
    bool use[HAL_LANES] = { true, true, true };
    memset(&l, 0, sizeof(l));
    memset(&ops, 0, sizeof(ops));
    ops.inceptor_cue_write = stub_cue_write;
    hal.ops = &ops;
    l.hal = &hal;
    g_ret = HAL_OK;
    g_writes = 0u;

    set_lane_cue(&l, 0, 0.6f, 0.5f, 0.2f, HAL_CUE_SRC_BANK, HAL_CUE_STOP_TOT, true, true);
    set_lane_cue(&l, 1, 0.7f, 0.5f, 0.3f, HAL_CUE_SRC_BANK | HAL_CUE_SRC_SPEED, HAL_CUE_STOP_TORQUE, true, true);
    set_lane_cue(&l, 2, 0.95f, -1.0f, 0.9f, HAL_CUE_SRC_SPEED, HAL_CUE_STOP_N1, false, false);
    fcs_cue_output(&l, use);
    UT_EQ(g_writes, 1u);
    UT_NEAR(g_written.coll_stop, 0.7, 1e-6);
    UT_NEAR(g_written.coll_detent, 0.5, 1e-6);
    UT_NEAR(g_written.shaker, 0.3, 1e-6);
    UT_EQ(g_written.shaker_src, HAL_CUE_SRC_BANK | HAL_CUE_SRC_SPEED);
    UT_EQ(g_written.stop_src, HAL_CUE_STOP_TORQUE);
    UT_EQ(g_written.valid, true);
    UT_EQ(g_written.oei, true);
    UT_EQ(l.p0.cue.fault, 0);

    /* two lanes: mean */
    use[2] = false;
    fcs_cue_output(&l, use);
    UT_NEAR(g_written.coll_stop, 0.65, 1e-6);

    /* none: this lane's own cue */
    use[0] = use[1] = false;
    l.p0.cue.own.coll_stop = 0.42f;
    fcs_cue_output(&l, use);
    UT_NEAR(g_written.coll_stop, 0.42, 1e-6);

    /* rejected by the HAL: output fault, cleared when accepted again */
    g_ret = HAL_E_PARAM;
    fcs_cue_output(&l, use);
    UT_EQ(l.p0.cue.fault & CUE_FLT_WRITE, CUE_FLT_WRITE);
    g_ret = HAL_OK;
    fcs_cue_output(&l, use);
    UT_EQ(l.p0.cue.fault & CUE_FLT_WRITE, 0);

    /* a platform without active inceptors: no output, no fault */
    ops.inceptor_cue_write = NULL;
    g_writes = 0u;
    fcs_cue_output(&l, use);
    UT_EQ(g_writes, 0u);
    UT_EQ(l.p0.cue.fault, 0);
}

/* @verifies LLR-HAL-SITL-033 LLR-HAL-SITL-034 LLR-HAL-SITL-035 HLR-HAL-050 HLR-HAL-051 */
static void t_hal_cue_range(void)
{
    static hal_sitl_io_t io;
    static hal_t hal;
    hal_inceptor_cue_t c;
    memset(&io, 0, sizeof(io));
    hal_sitl_bind(&hal, &io);
    UT_ASSERT(hal.ops->inceptor_cue_write != NULL);
    memset(&c, 0, sizeof(c));
    c.coll_stop = 0.8f;
    c.coll_detent = -1.0f;
    c.shaker = 0.5f;
    c.valid = true;
    UT_EQ(hal.ops->inceptor_cue_write(hal.ctx, &c), HAL_OK);
    UT_EQ(io.cue_writes, 1u);
    UT_NEAR(io.cue.coll_stop, 0.8, 1e-6);

    c.coll_stop = 1.5f;
    UT_EQ(hal.ops->inceptor_cue_write(hal.ctx, &c), HAL_E_PARAM);
    c.coll_stop = 0.8f;
    c.shaker = -0.1f;
    UT_EQ(hal.ops->inceptor_cue_write(hal.ctx, &c), HAL_E_PARAM);
    c.shaker = 0.5f;
    c.coll_detent = 1.2f;
    UT_EQ(hal.ops->inceptor_cue_write(hal.ctx, &c), HAL_E_PARAM);
    UT_EQ(hal.ops->inceptor_cue_write(hal.ctx, NULL), HAL_E_PARAM);
    UT_EQ(io.cue_rejects, 4u);
    UT_EQ(io.cue_writes, 1u);
    UT_NEAR(io.cue.coll_stop, 0.8, 1e-6); /* last accepted cue kept */
}

void suite_cue(void);
void suite_cue(void)
{
    static const ut_case_t cases[] = {
        { "cue: none with the rotor stopped", t_cue_inactive_phase },
        { "cue: soft stop at the torque, TOT and N1 limits", t_cue_soft_stop_limits },
        { "cue: soft stop at the OEI limits", t_cue_soft_stop_oei },
        { "cue: soft stop inhibited and engine data fault", t_cue_soft_stop_inhibited },
        { "cue: direct heave stop and detents", t_cue_direct_and_detent },
        { "cue: envelope shaker", t_cue_shaker },
        { "cue: cross-lane vote and HAL output", t_cue_vote_and_output },
        { "HAL: inceptor cue range check", t_hal_cue_range },
    };
    (void)ut_run("Tactile cues", cases, UT_COUNT(cases));
}
