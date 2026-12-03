/**
 * @file test_lane_vote.c
 * @brief Unit tests of the lanes' votes on the bench (lane_bench.h): the sensor group vote, and
 *        the output process frame by frame: the vote of the commands, the cross-lane monitors and
 *        the ballots, the engagement and its relay, the output wrap-around, the equalisation, and
 *        what the lanes do with a value that is not a number (review R1-007, R1-010, R1-014).
 *
 * The other two lanes are their command messages on the CCDL, written by the test and decoded by
 * the lane's own receiver: one command wrong by a chosen amount for a chosen number of frames, a
 * ballot, a silence, a NaN. The cases of the output process use a control law the test controls,
 * so that this lane's command is a chosen value; the cases of the control-law inputs use the
 * three real laws.
 *
 * The cases up to the equalisation were written by the verification engineer with the bench
 * (tests/unit/test_lane_p0.c holds the rest of partition P0).
 */
#include <math.h>
#include <stddef.h>
#include <string.h>

#include "fcs_act_params.h"
#include "fcs_ccdl.h"
#include "fcs_ccdl_params.h"
#include "fcs_claw_params.h"
#include "fcs_cue.h"
#include "fcs_filter_params.h"
#include "fcs_geo.h"
#include "fcs_guid_params.h"
#include "fcs_lane_params.h"
#include "fcs_util.h"
#include "fcs_vote_params.h"
#include "lane_bench.h"
#include "ut.h"

#define PI_F 3.14159265f

/** Lane bits. */
#define BIT_A 0x1u
#define BIT_B 0x2u
#define BIT_C 0x4u

/** Every sensor group valid. */
#define ALL_VALID ((uint16_t)((1u << (unsigned)SG_COUNT) - 1u))

/* ---- A control law the test controls ---------------------------------------------------------- */

static float g_servo[HAL_ACTS];      /* servo commands the law gives */
static float g_integ[INT_COUNT];     /* its integrators */
static float g_axis[AXIS_COUNT];     /* its axis outputs */
static fcs_claw_in_t g_claw_in;      /* the input of its last step */
static void *g_claw_state;           /* the state it was given */
static uint32_t g_steps;             /* steps run */
static uint32_t g_eqs;               /* equalisations */
static float g_eq[INT_COUNT];        /* integrators of the last one */

static void c_init(void *state) { (void)state; }

static void c_step(void *state, const fcs_claw_in_t *in, fcs_claw_out_t *out)
{
    g_claw_in = *in;
    g_claw_state = state;
    g_steps++;
    memcpy(out->servo, g_servo, sizeof(g_servo));
    memcpy(out->integ, g_integ, sizeof(g_integ));
    memcpy(out->axis, g_axis, sizeof(g_axis));
}

static void c_equalize(void *state, const azos_f32 integ[INT_COUNT])
{
    (void)state;
    g_eqs++;
    memcpy(g_eq, integ, sizeof(g_eq));
}

static const fcs_claw_ops_t k_claw = { "bench", c_init, c_step, c_equalize };

/* ---- The lane and the two other lanes --------------------------------------------------------- */

static msg_health_to_fcs_t g_health;       /* what P2 tells P0 */
static bool g_health_on;                   /* P2 writes it every frame */
static ccdl_cmd_msg_t g_peer[HAL_LANES];   /* the other lanes' command messages */
static bool g_peer_on[HAL_LANES];          /* the lane sends one every frame */

static fcs_p0_t *P0(void) { return &LB.lane.p0; }

/** The same command on the four servos of a message. */
static void servo_all(float *servo, float v)
{
    unsigned a;
    for (a = 0u; a < HAL_ACTS; a++) {
        servo[a] = v;
    }
}

/**
 * Put a lane on the bench with the test's control law, its power-up BIT passed, in the hover,
 * and the two other lanes operating and engaged with all commands at 0, but silent until
 * g_peer_on is set.
 */
static void start(uint8_t lane)
{
    uint8_t j;
    UT_EQ(lb_init(lane, false), AZOS_OK);
    P0()->claw = &k_claw;
    P0()->phase = PH_HOVER;
    memset(g_servo, 0, sizeof(g_servo));
    memset(g_integ, 0, sizeof(g_integ));
    memset(g_axis, 0, sizeof(g_axis));
    memset(&g_claw_in, 0, sizeof(g_claw_in));
    g_claw_state = NULL;
    g_steps = 0u;
    g_eqs = 0u;
    memset(g_eq, 0, sizeof(g_eq));
    memset(&g_health, 0, sizeof(g_health));
    g_health.pbit = (uint8_t)BIT_PASS;
    g_health.act_solo = FCS_ACT_SOLO_NONE;
    g_health_on = true;
    memset(g_peer, 0, sizeof(g_peer));
    for (j = 0u; j < HAL_LANES; j++) {
        g_peer[j].lane = j;
        g_peer[j].state = (uint8_t)LS_OPERATE;
        g_peer[j].engaged = 1u;
        g_peer[j].phase = (uint8_t)PH_HOVER;
        g_peer_on[j] = false;
    }
}

/** One frame of the control-law and output processes, after the other lanes and P2 have sent. */
static void frame(void)
{
    uint8_t j;
    for (j = 0u; j < HAL_LANES; j++) {
        if (j != LB.lane.lane) {
            if (g_peer_on[j]) {
                g_peer[j].seq++;
                lb_rx_cmd(j, &g_peer[j]);
            } else {
                LB.rx_len[j][CCDL_CH_COMMANDS] = 0u;
            }
        }
    }
    if (g_health_on) {
        UT_EQ(lb_write(PORT_HEALTH_TO_FCS, &g_health, (uint16_t)sizeof(g_health)), AZOS_OK);
    }
    lb_as(PART_FCS);
    fcs_proc_claw(&LB.lane);
    fcs_proc_output(&LB.lane);
}

static void frames(uint32_t n)
{
    while (n-- > 0u) {
        frame();
    }
}

/** Lane A engaged by itself, then joined by lanes B and C: three engaged lanes. */
static void start_three(void)
{
    start(0u);
    frame();
    UT_EQ(P0()->engaged, true);
    g_peer_on[1] = true;
    g_peer_on[2] = true;
    frame();
    UT_EQ(P0()->engaged_mask, BIT_A | BIT_B | BIT_C);
}

/** Three lanes' IMU: fresh, valid, the same rates. */
static void imu_three(fcs_p0_t *p0, float p)
{
    uint8_t l;
    for (l = 0u; l < HAL_LANES; l++) {
        p0->sens_fresh[l] = true;
        p0->rx_sens[l].valid = ALL_VALID;
        p0->rx_sens[l].imu.p = p;
        p0->rx_sens[l].imu.q = 0.01f;
        p0->rx_sens[l].imu.r = -0.01f;
    }
}

/* @verifies LLR-FCS-VOT-007 LLR-FCS-VOT-008 LLR-FCS-VOT-009 LLR-FCS-VOT-431 HLR-FCS-011 HLR-FCS-012 HLR-FCS-432 */
static void t_vote_group(void)
{
    static fcs_p0_t p0;
    const uint32_t persist = FCS_FRAMES(100u);
    uint32_t k;

    /* who takes part: fresh, valid for the group, not latched failed, every value finite */
    memset(&p0, 0, sizeof(p0));
    imu_three(&p0, 0.10f);
    p0.rx_sens[0].imu.p = 0.11f;
    p0.rx_sens[1].imu.p = 0.12f;
    p0.rx_sens[2].imu.p = 0.13f;
    fcs_vote_sensors(&p0);
    UT_EQ(p0.v.n_src[SG_IMU], 3);
    UT_EQ(p0.v.ok[SG_IMU], true);
    UT_NEAR(p0.v.imu.p, 0.12, 1e-6);
    p0.sens_fresh[2] = false;                               /* lane C's message is not fresh */
    fcs_vote_sensors(&p0);
    UT_EQ(p0.v.n_src[SG_IMU], 2);
    UT_NEAR(p0.v.imu.p, 0.115, 1e-6);
    p0.sens_fresh[2] = true;
    p0.rx_sens[2].valid = (uint16_t)(ALL_VALID & (uint16_t)~(1u << SG_IMU)); /* its IMU is not valid */
    fcs_vote_sensors(&p0);
    UT_EQ(p0.v.n_src[SG_IMU], 2);
    UT_EQ(p0.v.n_src[SG_AHRS], 3);                          /* the other groups are not touched */
    p0.rx_sens[2].valid = ALL_VALID;
    p0.rx_sens[2].imu.ay = NAN;                             /* one of its values is not a number */
    fcs_vote_sensors(&p0);
    UT_EQ(p0.v.n_src[SG_IMU], 2);
    UT_NEAR(p0.v.imu.p, 0.115, 1e-6);
    /* and its IMU is taken as invalid in this lane's copy, to be reported like one that says so
       itself (review R1-007); its other groups are not */
    UT_EQ(p0.rx_sens[2].valid, (uint16_t)(ALL_VALID & (uint16_t)~(1u << SG_IMU)));
    UT_EQ(p0.rx_sens[0].valid, ALL_VALID);
    p0.rx_sens[2].valid = ALL_VALID;
    p0.rx_sens[2].imu.ay = 0.0f;
    p0.sens_failed[SG_IMU] = BIT_C;                         /* it is latched failed */
    fcs_vote_sensors(&p0);
    UT_EQ(p0.v.n_src[SG_IMU], 2);
    p0.sens_failed[SG_IMU] = BIT_A | BIT_C;                 /* one left: still valid */
    fcs_vote_sensors(&p0);
    UT_EQ(p0.v.n_src[SG_IMU], 1);
    UT_EQ(p0.v.ok[SG_IMU], true);
    UT_NEAR(p0.v.imu.p, 0.12, 1e-6);
    p0.sens_failed[SG_IMU] = BIT_A | BIT_B | BIT_C;         /* none: not valid, the last value stays */
    fcs_vote_sensors(&p0);
    UT_EQ(p0.v.n_src[SG_IMU], 0);
    UT_EQ(p0.v.ok[SG_IMU], false);
    UT_NEAR(p0.v.imu.p, 0.12, 1e-6);

    /* three sensors: one away from the vote by more than the threshold for 100 ms is latched */
    memset(&p0, 0, sizeof(p0));
    imu_three(&p0, 0.10f);
    p0.rx_sens[1].imu.p = 0.10f + VOT_THR_RATE + 0.01f;
    for (k = 0u; k + 1u < persist; k++) {
        fcs_vote_sensors(&p0);
    }
    UT_EQ(p0.sens_failed[SG_IMU], 0);
    UT_EQ(p0.sens_miscount[SG_IMU][1], persist - 1u);
    p0.rx_sens[1].imu.p = 0.10f;                            /* one frame in agreement: counted anew */
    fcs_vote_sensors(&p0);
    UT_EQ(p0.sens_miscount[SG_IMU][1], 0);
    p0.rx_sens[1].imu.p = 0.10f + VOT_THR_RATE + 0.01f;
    for (k = 0u; k + 1u < persist; k++) {
        fcs_vote_sensors(&p0);
    }
    UT_EQ(p0.sens_failed[SG_IMU], 0);
    fcs_vote_sensors(&p0);
    UT_EQ(p0.sens_failed[SG_IMU], BIT_B);
    UT_NEAR(p0.v.imu.p, 0.10, 1e-6);
    fcs_vote_sensors(&p0);
    UT_EQ(p0.v.n_src[SG_IMU], 2);                           /* and no longer votes */
    /* within the threshold: never */
    memset(&p0, 0, sizeof(p0));
    imu_three(&p0, 0.10f);
    p0.rx_sens[1].imu.p = 0.10f + VOT_THR_RATE - 0.01f;
    for (k = 0u; k < 4u * persist; k++) {
        fcs_vote_sensors(&p0);
    }
    UT_EQ(p0.sens_failed[SG_IMU], 0);
    /* two sensors: nothing to tell which is wrong, none is latched */
    memset(&p0, 0, sizeof(p0));
    imu_three(&p0, 0.10f);
    p0.sens_fresh[2] = false;
    p0.rx_sens[1].imu.p = 0.50f;
    for (k = 0u; k < 4u * persist; k++) {
        fcs_vote_sensors(&p0);
    }
    UT_EQ(p0.sens_failed[SG_IMU], 0);
    UT_EQ(p0.v.n_src[SG_IMU], 2);
}

/* ---- Output process: the vote of the commands -------------------------------------------------- */

static const float k_own[HAL_ACTS] = { 0.20f, -0.10f, 0.05f, 0.00f };
static const float k_b[HAL_ACTS] = { 0.10f, -0.30f, 0.15f, 0.40f };
static const float k_c[HAL_ACTS] = { 0.30f, -0.20f, 0.10f, -0.40f };

static void expect_cmd(const float want[HAL_ACTS])
{
    unsigned a;
    for (a = 0u; a < HAL_ACTS; a++) {
        UT_NEAR(P0()->servo_voted[a], want[a], 1e-6);
        UT_NEAR(LB.act.pos[a], want[a], 1e-6);
    }
}

/* @verifies LLR-FCS-OUT-002 LLR-FCS-OUT-003 LLR-FCS-OUT-004 HLR-FCS-014 */
static void t_out_vote(void)
{
    static const float k_median[HAL_ACTS] = { 0.20f, -0.20f, 0.10f, 0.00f };
    static const float k_mean_ab[HAL_ACTS] = { 0.15f, -0.20f, 0.10f, 0.20f };
    static const float k_mean_bc[HAL_ACTS] = { 0.20f, -0.25f, 0.125f, 0.00f };
    uint32_t calls_b;

    /* this lane not engaged yet, the two others engaged: the vote of their two commands */
    start(0u);
    P0()->phase = PH_GROUND_OFF;             /* rotor stopped: no command monitoring in this case */
    memcpy(g_servo, k_own, sizeof(k_own));
    memcpy(g_peer[1].servo, k_b, sizeof(k_b));
    memcpy(g_peer[2].servo, k_c, sizeof(k_c));
    g_peer_on[1] = true;
    g_peer_on[2] = true;
    frame();
    UT_EQ(P0()->engaged, false);
    UT_EQ(P0()->cmd_fresh[1], true);
    UT_EQ(P0()->cmd_fresh[2], true);
    UT_EQ(P0()->engaged_mask, BIT_B | BIT_C);
    expect_cmd(k_mean_bc);
    /* each other lane's message is taken from channel 1, this lane's own from nowhere */
    UT_EQ(LB.rx_calls[1][CCDL_CH_COMMANDS], 1u);
    UT_EQ(LB.rx_calls[2][CCDL_CH_COMMANDS], 1u);
    UT_EQ(LB.rx_calls[0][CCDL_CH_COMMANDS], 0u);
    UT_EQ(LB.rx_calls[1][CCDL_CH_SENSORS], 0u);

    /* nobody engaged: this lane's own command */
    start(0u);
    P0()->phase = PH_GROUND_OFF;
    g_health.pbit = (uint8_t)BIT_RUNNING;
    memcpy(g_servo, k_own, sizeof(k_own));
    frame();
    UT_EQ(P0()->engaged, false);
    UT_EQ(P0()->engaged_mask, 0);
    expect_cmd(k_own);

    /* three engaged: the middle value of each servo */
    start(0u);
    P0()->phase = PH_GROUND_OFF;
    memcpy(g_servo, k_own, sizeof(k_own));
    memcpy(g_peer[1].servo, k_b, sizeof(k_b));
    memcpy(g_peer[2].servo, k_c, sizeof(k_c));
    frame();                                  /* alone: engages, its own command */
    UT_EQ(P0()->engaged, true);
    expect_cmd(k_own);
    frame();                                  /* its message now says engaged: a vote of one */
    UT_EQ(P0()->engaged_mask, BIT_A);
    expect_cmd(k_own);
    g_peer_on[1] = true;
    g_peer_on[2] = true;
    frame();
    UT_EQ(P0()->engaged_mask, BIT_A | BIT_B | BIT_C);
    expect_cmd(k_median);
    /* a lane that says it is not engaged does not take part */
    g_peer[2].engaged = 0u;
    frame();
    UT_EQ(P0()->cmd_fresh[2], true);
    UT_EQ(P0()->engaged_mask, BIT_A | BIT_B);
    expect_cmd(k_mean_ab);
    g_peer[2].engaged = 1u;
    frame();
    expect_cmd(k_median);
    /* a lane without a fresh message does not take part: nothing received, */
    g_peer_on[2] = false;
    frame();
    UT_EQ(P0()->cmd_fresh[2], false);
    expect_cmd(k_mean_ab);
    /* the same message again (its counter does not move), */
    lb_rx_cmd(2u, &g_peer[2]);
    lb_as(PART_FCS);
    fcs_proc_claw(&LB.lane);
    calls_b = LB.rx_calls[1][CCDL_CH_COMMANDS];
    g_peer[1].seq++;
    lb_rx_cmd(1u, &g_peer[1]);
    UT_EQ(lb_write(PORT_HEALTH_TO_FCS, &g_health, (uint16_t)sizeof(g_health)), AZOS_OK);
    fcs_proc_output(&LB.lane);
    UT_EQ(LB.rx_calls[1][CCDL_CH_COMMANDS], calls_b + 1u);
    UT_EQ(P0()->cmd_fresh[2], false);
    expect_cmd(k_mean_ab);
    /* or one that fails the checks of the link (a wrong CRC) */
    g_peer[2].seq++;
    lb_rx_cmd(2u, &g_peer[2]);
    LB.rx[2][CCDL_CH_COMMANDS][FCS_CCDL_HDR_BYTES] ^= 1u;
    g_peer[1].seq++;
    lb_rx_cmd(1u, &g_peer[1]);
    fcs_proc_claw(&LB.lane);
    fcs_proc_output(&LB.lane);
    UT_EQ(P0()->cmd_fresh[2], false);
    UT_ASSERT((P0()->ccdl_rej[2][CCDL_CH_COMMANDS] & (1u << FCS_CCDL_E_CRC)) != 0u);
    expect_cmd(k_mean_ab);
    /* fresh again: back in the vote */
    g_peer_on[2] = true;
    frame();
    UT_EQ(P0()->cmd_fresh[2], true);
    expect_cmd(k_median);
    /* a lane voted out does not take part, fresh and engaged as it may say it is */
    P0()->voted_out = BIT_C;
    frame();
    UT_EQ(P0()->cmd_fresh[2], true);
    expect_cmd(k_mean_ab);
}

/* ---- Output process: the monitors -------------------------------------------------------------- */

/* @verifies LLR-FCS-MON-001 LLR-FCS-MON-003 LLR-FCS-MON-431 HLR-FCS-015 HLR-FCS-273 HLR-FCS-431 */
static void t_out_monitor_links(void)
{
    const uint32_t limit = FCS_FRAMES(30u);
    const uint32_t confirm = FCS_FRAMES(1000u);
    ccdl_sensor_msg_t s;
    uint32_t k;

    /* the command channel of lane B falls silent: healthy for 30 ms, then not */
    start_three();
    UT_EQ(P0()->ccdl_ok, BIT_A | BIT_B | BIT_C);
    g_peer_on[1] = false;
    for (k = 1u; k < limit; k++) {
        frame();
        UT_EQ(P0()->cmd_stale[1], k);
        UT_EQ(P0()->ccdl_ok, BIT_A | BIT_B | BIT_C);
        UT_EQ(P0()->vote_out, 0);
    }
    frame();
    UT_EQ(P0()->ccdl_ok, BIT_A | BIT_C);
    UT_EQ(P0()->vote_out, BIT_B);              /* an unhealthy link: voted failed by this lane */
    UT_EQ(P0()->own_cmd.vote_out, BIT_B);      /* and that is its ballot to the others */
    UT_EQ(P0()->voted_out, 0);                 /* one ballot does not vote a lane out */
    /* the second ballot, from lane C's fresh message: lane B is out */
    g_peer[2].vote_out = BIT_B;
    frame();
    UT_EQ(P0()->voted_out, BIT_B);
    /* it stays out when the ballots go and its link is back: lane C's ballot at once, this lane's
       own once the link has been healthy for VOT_LINK_CONFIRM (1 s) */
    g_peer[2].vote_out = 0u;
    g_peer_on[1] = true;
    frames(4u);
    UT_EQ(P0()->ccdl_ok, BIT_A | BIT_B | BIT_C);
    UT_EQ(P0()->vote_out, BIT_B);
    UT_EQ(P0()->voted_out, BIT_B);
    frames(confirm);
    UT_EQ(P0()->vote_out, 0);
    UT_EQ(P0()->voted_out, BIT_B);
    UT_EQ(P0()->engaged_mask, BIT_A | BIT_B | BIT_C); /* it says engaged ... */
    UT_NEAR(P0()->servo_voted[0], 0.0, 0.0);
    g_peer[1].servo[0] = 0.9f;
    frame();
    UT_NEAR(P0()->servo_voted[0], 0.0, 1e-6);   /* ... and has no part in the command */
    /* until the reset */
    g_peer[1].servo[0] = 0.0f;
    g_health.reset_count = 1u;
    frame();
    UT_EQ(P0()->voted_out, 0);
    UT_EQ(P0()->vote_out, 0);

    /* the sensor channel counts as well: lane C sends commands but no sensors */
    start_three();
    memset(&s, 0, sizeof(s));
    s.valid = ALL_VALID;
    for (k = 1u; k <= limit; k++) {
        s.seq = k;
        s.lane = 1u;
        lb_rx_sens(1u, &s);
        fcs_proc_vote(&LB.lane);
        frame();
        UT_EQ(P0()->sens_stale[2], k);
        UT_EQ(P0()->cmd_stale[2], 0);
        UT_EQ(P0()->ccdl_ok, (k < limit) ? (BIT_A | BIT_B | BIT_C) : (BIT_A | BIT_B));
    }
    UT_EQ(P0()->vote_out, BIT_C);

    /* this lane's own link is healthy whatever the others are */
    start(0u);
    frames(4u * limit);
    UT_EQ(P0()->ccdl_ok, BIT_A);
    UT_EQ(P0()->vote_out, BIT_B | BIT_C);
    UT_EQ(P0()->voted_out, 0);                  /* its ballot alone votes nobody out */
    UT_EQ(P0()->engaged, true);

    /* a ballot counts only from a fresh message: lane B's last one voted against C, then B fell
       silent; this lane's ballot against C is then the only one */
    start_three();
    g_peer[1].vote_out = BIT_C;
    frame();
    UT_EQ(P0()->voted_out, 0);                  /* B's ballot alone */
    g_peer_on[1] = false;
    g_peer_on[2] = false;
    frames(limit);
    UT_EQ(P0()->vote_out, BIT_B | BIT_C);
    UT_EQ(P0()->rx_cmd[1].vote_out, BIT_C);     /* still in the stored message */
    UT_EQ(P0()->voted_out, 0);

    /* a lane's ballot against itself does not count, the two others' against this lane do */
    start_three();
    g_peer[1].vote_out = BIT_A | BIT_B;
    frame();
    UT_EQ(P0()->voted_out, 0);
    g_peer[2].vote_out = BIT_A;
    frame();
    UT_EQ(P0()->voted_out, BIT_A);
}

/** Run until lane A votes lane B failed or n frames have passed; the frames it took. */
static uint32_t frames_to_ballot(uint32_t n)
{
    uint32_t k = 0u;
    while ((k < n) && ((P0()->vote_out & BIT_B) == 0u)) {
        frame();
        k++;
    }
    return k;
}

/* @verifies LLR-FCS-MON-002 LLR-FCS-MON-004 LLR-FCS-MON-005 HLR-FCS-015 */
static void t_out_monitor_commands(void)
{
    const uint32_t persist = FCS_FRAMES(50u);
    msg_tlm_fcs_t t;
    unsigned ph;
    uint32_t k;

    /* lane B's tail command 0.07 from the vote: voted failed after 50 ms, not before */
    start_three();
    g_peer[1].servo[HAL_ACT_FWD] = 0.03f;
    g_peer[1].servo[HAL_ACT_TAIL] = 0.07f;
    for (k = 1u; k < persist; k++) {
        frame();
        UT_EQ(P0()->lane_miscount[1], k);
        UT_EQ(P0()->vote_out, 0);
    }
    /* the largest difference of each lane's command from the vote, for telemetry */
    UT_NEAR(P0()->miscompare[0], 0.0, 1e-6);
    UT_NEAR(P0()->miscompare[1], 0.07, 1e-6);
    UT_NEAR(P0()->miscompare[2], 0.0, 1e-6);
    UT_EQ(lb_read(PORT_TLM_FCS, &t, (uint16_t)sizeof(t)), AZOS_OK);
    UT_NEAR(t.miscompare[1], 0.07, 1e-6);
    UT_NEAR(t.miscompare[2], 0.0, 1e-6);
    frame();
    UT_EQ(P0()->vote_out, BIT_B);
    UT_EQ(P0()->engaged, true);                /* this lane goes on */
    UT_EQ(P0()->own_fault, false);

    /* one frame in agreement: counted anew */
    start_three();
    g_peer[1].servo[HAL_ACT_TAIL] = 0.07f;
    frames(persist - 1u);
    g_peer[1].servo[HAL_ACT_TAIL] = 0.0f;
    frame();
    UT_EQ(P0()->lane_miscount[1], 0);
    g_peer[1].servo[HAL_ACT_TAIL] = 0.07f;
    frames(persist - 1u);
    UT_EQ(P0()->vote_out, 0);
    frame();
    UT_EQ(P0()->vote_out, BIT_B);

    /* at the threshold, not above it: never */
    start_three();
    g_peer[1].servo[HAL_ACT_LEFT] = VOT_OUTPUT_THRESHOLD;
    UT_EQ(frames_to_ballot(4u * persist), 4u * persist);
    UT_NEAR(P0()->miscompare[1], VOT_OUTPUT_THRESHOLD, 1e-6);
    /* a lane without a fresh message: no difference recorded */
    g_peer_on[2] = false;
    frame();
    UT_NEAR(P0()->miscompare[2], 0.0, 0.0);

    /* two commands in the vote, 0.2 apart: each is 0.1 from their mean, and both count */
    start_three();
    g_peer[2].engaged = 0u;
    g_peer[1].servo[HAL_ACT_RIGHT] = 0.2f;
    frames(persist - 1u);
    UT_EQ(P0()->vote_out, 0);
    UT_EQ(P0()->own_fault, false);
    frame();
    UT_NEAR(P0()->miscompare[0], 0.1, 1e-6);
    UT_NEAR(P0()->miscompare[1], 0.1, 1e-6);
    UT_EQ(P0()->vote_out, BIT_B);
    UT_EQ(P0()->own_fault, true);

    /* the rotor-stopped phases, of this lane or of the lane compared: rigging and IBIT move the
       servos of one lane, so nothing is counted; every other phase counts */
    for (ph = 0u; ph < (unsigned)PH_COUNT; ph++) {
        bool stopped = (ph == (unsigned)PH_POWER_UP) || (ph == (unsigned)PH_PBIT) ||
                       (ph == (unsigned)PH_GROUND_OFF) || (ph == (unsigned)PH_MAINTENANCE) ||
                       (ph == (unsigned)PH_PBIT_FAIL);
        start_three();
        P0()->phase = (fcs_phase_t)ph;
        g_peer[1].servo[HAL_ACT_TAIL] = 0.5f;
        UT_EQ(frames_to_ballot(3u * persist), stopped ? (3u * persist) : persist);
        UT_EQ(P0()->lane_miscount[1], stopped ? 0u : persist);
        start_three();
        g_peer[1].phase = (uint8_t)ph;
        g_peer[1].servo[HAL_ACT_TAIL] = 0.5f;
        UT_EQ(frames_to_ballot(3u * persist), stopped ? (3u * persist) : persist);
    }
}

/* ---- Output process: the engagement ------------------------------------------------------------ */

/** The relay and the four MCE channels of the last servo command, engaged or not. */
static void expect_relay(bool closed)
{
    unsigned a;
    UT_EQ(P0()->engaged, closed);
    UT_EQ(LB.act.engage, closed);
    for (a = 0u; a < HAL_ACTS; a++) {
        UT_EQ(LB.act.mce[a].engage, closed ? 1 : 0);
    }
}

/* @verifies LLR-FCS-ENG-003 LLR-FCS-ENG-004 LLR-FCS-OUT-006 HLR-FCS-003 HLR-FCS-016 HLR-FCS-018 */
static void t_engage(void)
{
    const uint32_t agree = FCS_FRAMES(1000u);
    uint32_t k;

    /* the power-up BIT runs: PBIT, relay open */
    start(0u);
    g_health.pbit = (uint8_t)BIT_RUNNING;
    frames(3u);
    UT_EQ(P0()->state, LS_PBIT);
    expect_relay(false);
    /* it passes: OPERATE, and with no other lane engaged the relay closes at once */
    g_health.pbit = (uint8_t)BIT_PASS;
    frame();
    UT_EQ(P0()->state, LS_OPERATE);
    expect_relay(true);
    /* it fails: FAILED, relay open */
    start(0u);
    g_health.pbit = (uint8_t)BIT_FAIL;
    frame();
    UT_EQ(P0()->state, LS_FAILED);
    expect_relay(false);
    /* no health message at all: the lane stays in PBIT */
    start(0u);
    g_health_on = false;
    frames(3u);
    UT_EQ(P0()->state, LS_PBIT);
    expect_relay(false);

    /* the IBIT engage test opens the relay (on the ground, rotor stopped) and gives it back */
    start(0u);
    P0()->v.wow = true;
    P0()->v.nr = 0.0f;
    frame();
    expect_relay(true);
    g_health.force_disengage = true;
    frame();
    UT_EQ(P0()->state, LS_OPERATE);
    expect_relay(false);
    g_health.force_disengage = false;
    frame();
    expect_relay(true);

    /* other lanes engaged: this lane joins after its command has agreed with the vote for 1 s */
    start(0u);
    g_peer_on[1] = true;
    g_peer_on[2] = true;
    for (k = 1u; k < agree; k++) {
        frame();
        UT_EQ(P0()->state, LS_OPERATE);
        UT_EQ(P0()->agree_count, k);
        expect_relay(false);
    }
    frame();
    expect_relay(true);
    /* one frame away from the vote on the way: the second starts again */
    start(0u);
    g_peer_on[1] = true;
    g_peer_on[2] = true;
    frames(agree - 1u);
    servo_all(g_servo, VOT_OUTPUT_THRESHOLD + 0.01f);
    frame();
    UT_EQ(P0()->agree_count, 0);
    servo_all(g_servo, 0.0f);
    frames(agree - 1u);
    expect_relay(false);
    frame();
    expect_relay(true);
    /* engaged, it stays engaged when its command differs for a frame */
    servo_all(g_servo, 0.5f);
    frame();
    expect_relay(true);

    /* a latched self-detected fault: FAILED and open; a reset with the power-up BIT passed: OPERATE */
    start(0u);
    frame();
    P0()->wrap_fault = true;
    frame();
    UT_EQ(P0()->own_fault, true);
    UT_EQ(P0()->state, LS_FAILED);
    expect_relay(false);
    frames(3u);
    UT_EQ(P0()->state, LS_FAILED);             /* latched: the cause is gone, the lane is not back */
    expect_relay(false);
    g_health.reset_count = 1u;
    frame();
    UT_EQ(P0()->own_fault, false);
    UT_EQ(P0()->state, LS_OPERATE);
    expect_relay(true);
    /* a reset when the power-up BIT failed does not bring the lane back */
    start(0u);
    g_health.pbit = (uint8_t)BIT_FAIL;
    frame();
    g_health.reset_count = 1u;
    frame();
    UT_EQ(P0()->state, LS_FAILED);
    expect_relay(false);
}

/* @verifies LLR-FCS-ENG-001 LLR-FCS-ENG-002 HLR-FCS-016 HLR-FCS-018 HLR-FCS-272 */
static void t_self_fault_and_reset(void)
{
    const uint32_t persist = FCS_FRAMES(50u);
    const uint32_t agree = FCS_FRAMES(1000u);
    const uint32_t limit = FCS_FRAMES(30u);
    uint32_t k;

    /* this lane's own command away from the vote of three for 50 ms */
    start_three();
    servo_all(g_servo, 0.1f);
    for (k = 1u; k < persist; k++) {
        frame();
        UT_EQ(P0()->lane_miscount[0], k);
        UT_EQ(P0()->own_fault, false);
        expect_relay(true);
    }
    frame();
    UT_EQ(P0()->own_fault, true);
    UT_EQ(P0()->state, LS_FAILED);
    expect_relay(false);
    UT_EQ(P0()->vote_out, 0);                  /* it blames itself, not the others */

    /* the two others vote this lane out */
    start_three();
    g_peer[1].vote_out = BIT_A;
    g_peer[2].vote_out = BIT_A;
    frame();
    UT_EQ(P0()->voted_out, BIT_A);
    UT_EQ(P0()->own_fault, true);
    UT_EQ(P0()->state, LS_FAILED);
    expect_relay(false);
    /* one of them alone does not */
    start_three();
    g_peer[1].vote_out = BIT_A;
    frames(persist);
    UT_EQ(P0()->own_fault, false);
    expect_relay(true);

    /* the reset clears the latched faults, the ballots, the lanes voted out and the counters */
    start_three();
    g_peer_on[2] = false;                      /* lane C silent: this lane's ballot against it, */
    frames(limit);
    UT_EQ(P0()->vote_out, BIT_C);
    g_peer[1].vote_out = BIT_C;                /* lane B's: C is out */
    frame();
    UT_EQ(P0()->voted_out, BIT_C);
    g_peer[1].vote_out = 0u;
    g_peer_on[2] = true;
    servo_all(g_servo, 0.2f);                  /* then this lane's own command 0.1 from the vote of two */
    frames(persist);
    UT_EQ(P0()->own_fault, true);
    UT_EQ(P0()->state, LS_FAILED);
    P0()->wrap_fault = true;
    P0()->wrap_count[HAL_ACT_LEFT] = 3u;
    P0()->lane_miscount[1] = 5u;
    servo_all(g_servo, 0.0f);
    frames(3u);
    UT_EQ(P0()->state, LS_FAILED);             /* nothing comes back by itself */
    UT_EQ(P0()->voted_out, BIT_C);
    g_health.reset_count = 7u;                 /* any new count is a reset */
    frame();
    UT_EQ(P0()->reset_seen, 7u);
    UT_EQ(P0()->own_fault, false);
    UT_EQ(P0()->wrap_fault, false);
    UT_EQ(P0()->vote_out, 0);
    UT_EQ(P0()->voted_out, 0);
    UT_EQ(P0()->lane_miscount[0], 0);
    UT_EQ(P0()->lane_miscount[1], 0);
    UT_EQ(P0()->wrap_count[HAL_ACT_LEFT], 0);
    UT_EQ(P0()->state, LS_OPERATE);
    /* the agreement count starts with the reset: engaged again after 1 s with the others */
    UT_EQ(P0()->agree_count, 1);
    expect_relay(false);
    frames(agree - 2u);
    expect_relay(false);
    frame();
    expect_relay(true);
    /* the same count again is no reset */
    P0()->wrap_fault = true;
    frame();
    UT_EQ(P0()->state, LS_FAILED);
    frames(3u);
    UT_EQ(P0()->state, LS_FAILED);
}

/** One frame with the read-back of every servo drive as it was sent, plus an error on one. */
static void wrap_frame(unsigned act, float error)
{
    memset(LB.wrap_err, 0, sizeof(LB.wrap_err));
    LB.wrap_err[act] = error;
    frame();
    LB.wrap_err[act] = 0.0f;
}

/* @verifies LLR-FCS-WRP-001 LLR-FCS-ENG-002 HLR-FCS-016 */
static void t_wrap(void)
{
    const uint32_t persist = FCS_FRAMES(30u);
    msg_fcs_status_t s;
    uint32_t k;

    start(0u);
    g_servo[HAL_ACT_FWD] = 0.1f;
    g_servo[HAL_ACT_LEFT] = 0.2f;
    g_servo[HAL_ACT_RIGHT] = -0.1f;
    g_servo[HAL_ACT_TAIL] = 0.3f;
    frames(2u);
    expect_relay(true);
    /* the drive read back is the command of the frame before: no fault, also when the command
       moves by four times the threshold from one frame to the next (a comparison with the command
       of this frame, or of two frames before, would count every frame) */
    for (k = 0u; k < 4u * persist; k++) {
        g_servo[HAL_ACT_TAIL] = ((k & 1u) != 0u) ? 0.3f : (0.3f + (4.0f * VOT_WRAP_THRESHOLD));
        wrap_frame(HAL_ACT_TAIL, 0.0f);
        UT_EQ(P0()->wrap_count[HAL_ACT_TAIL], 0);
    }
    UT_EQ(P0()->wrap_fault, false);
    g_servo[HAL_ACT_TAIL] = 0.3f;
    frames(2u);
    /* within the threshold: no fault */
    for (k = 0u; k < 4u * persist; k++) {
        wrap_frame(HAL_ACT_LEFT, VOT_WRAP_THRESHOLD - 0.01f);
    }
    UT_EQ(P0()->wrap_fault, false);
    UT_EQ(P0()->wrap_count[HAL_ACT_LEFT], 0);
    /* above it for 30 ms less a frame, then one good frame: counted anew */
    for (k = 1u; k < persist; k++) {
        wrap_frame(HAL_ACT_LEFT, -(VOT_WRAP_THRESHOLD + 0.01f));
        UT_EQ(P0()->wrap_count[HAL_ACT_LEFT], k);
    }
    wrap_frame(HAL_ACT_LEFT, 0.0f);
    UT_EQ(P0()->wrap_count[HAL_ACT_LEFT], 0);
    UT_EQ(P0()->wrap_fault, false);
    /* for 30 ms: the fault, which this lane latches as its own and opens its relay */
    for (k = 1u; k < persist; k++) {
        wrap_frame(HAL_ACT_TAIL, VOT_WRAP_THRESHOLD + 0.01f);
        UT_EQ(P0()->wrap_fault, false);
        expect_relay(true);
    }
    wrap_frame(HAL_ACT_TAIL, VOT_WRAP_THRESHOLD + 0.01f);
    UT_EQ(P0()->wrap_fault, true);
    UT_EQ(P0()->own_fault, true);
    UT_EQ(P0()->state, LS_FAILED);
    expect_relay(false);
    UT_EQ(lb_read(PORT_FCS_STATUS, &s, (uint16_t)sizeof(s)), AZOS_OK);
    UT_EQ(s.own_wrap_fault, true);

    /* not engaged: nothing is compared */
    start(0u);
    g_health.pbit = (uint8_t)BIT_RUNNING;
    for (k = 0u; k < 4u * persist; k++) {
        wrap_frame(HAL_ACT_FWD, 0.5f);
    }
    UT_EQ(P0()->wrap_fault, false);
    UT_EQ(P0()->wrap_count[HAL_ACT_FWD], 0);
    /* engaged, but the feedback cannot be read: nothing is compared */
    start(0u);
    frames(2u);
    LB.fb_st = HAL_E_INVALID;
    for (k = 0u; k < 4u * persist; k++) {
        wrap_frame(HAL_ACT_FWD, 0.5f);
    }
    UT_EQ(P0()->wrap_fault, false);
    expect_relay(true);
}

/* ---- Output process: equalisation -------------------------------------------------------------- */

/* @verifies LLR-FCS-OUT-007 LLR-FCS-OUT-008 HLR-FCS-017 HLR-FCS-018 */
static void t_out_equalize_law(void)
{
    static const float k_a[INT_COUNT] = { 0.1f, 0.2f, 0.3f, 0.4f };
    static const float k_ib[INT_COUNT] = { 0.2f, 0.1f, 0.5f, 0.6f };
    static const float k_ic[INT_COUNT] = { 0.3f, 0.3f, 0.1f, 0.5f };
    static const float k_mid[INT_COUNT] = { 0.2f, 0.2f, 0.3f, 0.5f };
    static const float k_two[INT_COUNT] = { 0.15f, 0.15f, 0.4f, 0.5f };
    const float coll = 0.62f;
    const float lon = 0.25f;
    const float lat = -0.35f;
    const float i_yaw = 0.12f;
    float z0;
    uint32_t n;
    unsigned k;

    /* three lanes in the vote: this lane's law is set to the middle value of each integrator */
    start_three();
    memcpy(g_integ, k_a, sizeof(k_a));
    memcpy(g_peer[1].integ, k_ib, sizeof(k_ib));
    memcpy(g_peer[2].integ, k_ic, sizeof(k_ic));
    n = g_eqs;
    frame();
    UT_EQ(g_eqs, n + 1u);
    for (k = 0u; k < INT_COUNT; k++) {
        UT_NEAR(g_eq[k], k_mid[k], 1e-6);
    }
    /* two: their mean */
    g_peer[2].engaged = 0u;
    frame();
    UT_EQ(g_eqs, n + 2u);
    for (k = 0u; k < INT_COUNT; k++) {
        UT_NEAR(g_eq[k], k_two[k], 1e-6);
    }
    /* one: nothing to equalise with, and the law is left alone */
    g_peer[1].engaged = 0u;
    frames(3u);
    UT_EQ(g_eqs, n + 2u);

    /* no lane engaged, in flight, servo positions valid: the integrators follow the servos through
       the inverse of the mixing (fwd = z0 - k lon, left = z0 + k lat, right = z0 - k lat, tail =
       pedal, z0 = CLAW_MIX_COLL (CLAW_COLL_SCALE coll - 1), pedal = I_yaw - CLAW_KPED_FF (coll - mid)) */
    start(0u);
    g_health.pbit = (uint8_t)BIT_RUNNING;
    z0 = CLAW_MIX_COLL * ((CLAW_COLL_SCALE * coll) - 1.0f);
    P0()->v.act_pos[HAL_ACT_FWD] = z0 - (CLAW_MIX_CYC * lon);
    P0()->v.act_pos[HAL_ACT_LEFT] = z0 + (CLAW_MIX_CYC * lat);
    P0()->v.act_pos[HAL_ACT_RIGHT] = z0 - (CLAW_MIX_CYC * lat);
    P0()->v.act_pos[HAL_ACT_TAIL] = i_yaw - (CLAW_KPED_FF * (coll - CLAW_COLL_MID));
    P0()->v.ok[SG_LVDT] = true;
    P0()->v.wow = false;
    frame();
    UT_EQ(P0()->engaged_mask, 0);
    UT_EQ(g_eqs, 1u);
    UT_NEAR(g_eq[INT_HEAVE], coll, 1e-5);
    UT_NEAR(g_eq[INT_PITCH], -lon, 1e-5);
    UT_NEAR(g_eq[INT_ROLL], lat, 1e-5);
    UT_NEAR(g_eq[INT_YAW], i_yaw, 1e-5);
    /* not on the ground, */
    P0()->v.wow = true;
    frame();
    UT_EQ(g_eqs, 1u);
    /* not without valid servo positions, */
    P0()->v.wow = false;
    P0()->v.ok[SG_LVDT] = false;
    frame();
    UT_EQ(g_eqs, 1u);
    /* and not while a lane is engaged */
    P0()->v.ok[SG_LVDT] = true;
    frame();
    UT_EQ(g_eqs, 2u);
    g_peer_on[1] = true;
    frame();
    UT_EQ(P0()->engaged_mask, BIT_B);
    UT_EQ(g_eqs, 2u);
}

/** The guidance states of the other two lanes' messages, for the equalisation. */
static void peers_guidance(void)
{
    g_peer[1].guid[GEQ_VX_INT] = 1.0f;     g_peer[2].guid[GEQ_VX_INT] = 3.0f;
    g_peer[1].guid[GEQ_VY_INT] = -1.0f;    g_peer[2].guid[GEQ_VY_INT] = -2.0f;
    g_peer[1].guid[GEQ_VX_CMD] = 10.0f;    g_peer[2].guid[GEQ_VX_CMD] = 12.0f;
    g_peer[1].guid[GEQ_VY_CMD] = 0.5f;     g_peer[2].guid[GEQ_VY_CMD] = 1.5f;
    g_peer[1].guid[GEQ_ALT_REF] = 100.0f;  g_peer[2].guid[GEQ_ALT_REF] = 102.0f;
    g_peer[1].guid[GEQ_PSI_REF] = 3.10f;   g_peer[2].guid[GEQ_PSI_REF] = -3.10f; /* either side of south */
    g_peer[1].guid[GEQ_SPD_REF] = 20.0f;   g_peer[2].guid[GEQ_SPD_REF] = 22.0f;
    g_peer[1].guid[GEQ_RA_GROUND] = 30.0f; g_peer[2].guid[GEQ_RA_GROUND] = 34.0f;
    g_peer[1].guid[GEQ_BARO_BIAS] = 2.0f;  g_peer[2].guid[GEQ_BARO_BIAS] = 4.0f;
    g_peer[1].guid[GEQ_WIND_N] = 5.0f;     g_peer[2].guid[GEQ_WIND_N] = 7.0f;
    g_peer[1].guid[GEQ_WIND_E] = -3.0f;    g_peer[2].guid[GEQ_WIND_E] = -5.0f;
    g_peer[1].pos_ref.lat = 1000;          g_peer[2].pos_ref.lat = 3000;
    g_peer[1].pos_ref.lon = -500;          g_peer[2].pos_ref.lon = -700;
}

/** This lane's own guidance and slow navigation states, away from the others'. */
static void own_guidance(void)
{
    fcs_p0_t *p0 = P0();
    p0->vx_int = 9.0f;
    p0->vy_int = 9.0f;
    p0->guid.vx_cmd = 9.0f;
    p0->guid.vy_cmd = 9.0f;
    p0->alt_ref = 9.0f;
    p0->psi_ref = 0.5f;
    p0->spd_ref = 9.0f;
    p0->pos_ref.lat = 9;
    p0->pos_ref.lon = 9;
    p0->navf.ra_ground = 9.0f;
    p0->navf.baro_bias = 9.0f;
    p0->navf.wind_n = 9.0f;
    p0->navf.wind_e = 9.0f;
}

/* @verifies LLR-FCS-OUT-009 HLR-FCS-018 */
static void t_out_equalize_guidance(void)
{
    fcs_p0_t *p0;

    /* not engaged, two other lanes in the vote: every guidance state is theirs */
    start(0u);
    p0 = P0();
    g_peer_on[1] = true;
    g_peer_on[2] = true;
    peers_guidance();
    own_guidance();
    frame();
    UT_EQ(p0->engaged, false);
    UT_NEAR(p0->vx_int, 2.0, 1e-6);
    UT_NEAR(p0->vy_int, -1.5, 1e-6);
    UT_NEAR(p0->guid.vx_cmd, 11.0, 1e-5);
    UT_NEAR(p0->guid.vy_cmd, 1.0, 1e-6);
    UT_NEAR(p0->alt_ref, 101.0, 1e-4);
    UT_NEAR(p0->spd_ref, 21.0, 1e-5);
    UT_NEAR(fabs(p0->psi_ref), PI_F, 1e-3);   /* voted as an angle: south, not north */
    UT_EQ(p0->pos_ref.lat, 2000);             /* voted as a position */
    UT_EQ(p0->pos_ref.lon, -600);

    /* one other lane in the vote: not enough, this lane keeps its own */
    start(0u);
    p0 = P0();
    g_peer_on[1] = true;
    g_peer_on[2] = true;
    g_peer[2].engaged = 0u;
    peers_guidance();
    own_guidance();
    frames(3u);
    UT_EQ(p0->engaged, false);
    UT_NEAR(p0->vx_int, 9.0, 0.0);
    UT_NEAR(p0->alt_ref, 9.0, 0.0);
    UT_NEAR(p0->psi_ref, 0.5, 0.0);
    UT_EQ(p0->pos_ref.lat, 9);

    /* engaged: its guidance is its own, whatever the others hold */
    start_three();
    p0 = P0();
    peers_guidance();
    own_guidance();
    frames(3u);
    UT_EQ(p0->engaged, true);
    UT_NEAR(p0->vx_int, 9.0, 0.0);
    UT_NEAR(p0->guid.vx_cmd, 9.0, 0.0);
    UT_NEAR(p0->alt_ref, 9.0, 0.0);
    UT_NEAR(p0->psi_ref, 0.5, 0.0);
    UT_NEAR(p0->spd_ref, 9.0, 0.0);
    UT_EQ(p0->pos_ref.lon, 9);
}

/* ---- Output process: its ports, the command written and what it publishes ---------------------- */

/* @verifies LLR-FCS-OUT-001 LLR-FCS-OUT-006 HLR-FCS-001 HLR-FCS-082 */
static void t_out_ports_and_command(void)
{
    static const float k_rig[HAL_ACTS] = { 0.5f, -0.5f, 0.25f, -1.0f };
    static const float k_voted[HAL_ACTS] = { 0.1f, 0.1f, 0.1f, 0.1f };
    static const float k_limited[HAL_ACTS] = { 1.0f, -1.0f, 1.0f, -1.0f };
    msg_eng_to_fcs_t e;
    uint32_t writes;
    uint32_t cues;
    unsigned a;

    /* the engine data: none yet, then the last message of P1 */
    start(0u);
    servo_all(g_servo, 0.1f);
    frame();
    UT_EQ(P0()->eng.state[0], ENG_OFF);
    UT_NEAR(P0()->eng.tq_margin, 0.0, 0.0);
    memset(&e, 0, sizeof(e));
    e.state[0] = (uint8_t)ENG_FLY;
    e.state[1] = (uint8_t)ENG_OEI;
    e.tq_margin = 12.5f;
    e.oei = true;
    UT_EQ(lb_write(PORT_ENG_TO_FCS, &e, (uint16_t)sizeof(e)), AZOS_OK);
    frame();
    UT_EQ(P0()->eng.state[0], ENG_FLY);
    UT_EQ(P0()->eng.state[1], ENG_OEI);
    UT_NEAR(P0()->eng.tq_margin, 12.5, 1e-6);
    UT_EQ(P0()->eng.oei, true);

    /* the health message (on the ground, rotor stopped, maintenance switch on, so that P0 lets
       rigging stand): the rigging command is written in place of the vote, the pump as P2 asks,
       one servo command a frame with the relay of the engagement, and the cues after it */
    P0()->v.wow = true;
    P0()->v.nr = 0.0f;
    P0()->v.maint_sw = true;
    g_health.maint_active = true;
    g_health.rig_active = true;
    memcpy(g_health.rig, k_rig, sizeof(k_rig));
    g_health.aux_pump = true;
    writes = LB.act_writes;
    cues = LB.cue_writes;
    frame();
    UT_EQ(P0()->health.maint_active, true);
    UT_EQ(P0()->health.rig_active, true);
    UT_EQ(LB.act_writes, writes + 1u);
    UT_EQ(LB.cue_writes, cues + 1u);
    for (a = 0u; a < HAL_ACTS; a++) {
        UT_NEAR(LB.act.pos[a], k_rig[a], 1e-6);
        UT_NEAR(P0()->servo_voted[a], k_voted[a], 1e-6);
    }
    UT_EQ(LB.act.aux_pump, true);
    expect_relay(true);
    g_health.aux_pump = false;
    frame();
    UT_EQ(LB.act.aux_pump, false);
    /* the message goes stale: maintenance and rigging off, the rest of it kept, the lane engaged */
    g_health.aux_pump = true;
    frame();
    g_health_on = false;
    lb_advance_us(LNP_REFRESH_STATUS_US + AZOS_TICK_US);
    frame();
    UT_EQ(P0()->health.maint_active, false);
    UT_EQ(P0()->health.rig_active, false);
    expect_cmd(k_voted);
    UT_EQ(P0()->health.pbit, BIT_PASS);
    expect_relay(true);
    g_health_on = true;
    frame();
    UT_EQ(P0()->health.rig_active, true);

    /* not engaged: the same command is written, with the relay open */
    start(0u);
    g_health.pbit = (uint8_t)BIT_RUNNING;
    servo_all(g_servo, 0.1f);
    writes = LB.act_writes;
    frame();
    UT_EQ(LB.act_writes, writes + 1u);
    expect_cmd(k_voted);
    expect_relay(false);

    /* the command written is limited to the servo travel */
    start(0u);
    g_servo[HAL_ACT_FWD] = 1.7f;
    g_servo[HAL_ACT_LEFT] = -1.7f;
    g_servo[HAL_ACT_RIGHT] = 1.0001f;
    g_servo[HAL_ACT_TAIL] = -3.0f;
    frames(2u);
    expect_relay(true);
    for (a = 0u; a < HAL_ACTS; a++) {
        UT_NEAR(LB.act.pos[a], k_limited[a], 0.0);
    }
}

/* @verifies LLR-FCS-OUT-005 HLR-FCS-001 HLR-FCS-090 */
static void t_out_publish(void)
{
    fcs_p0_t *p0;
    msg_fcs_to_eng_t e;
    msg_fcs_status_t s;
    msg_tlm_fcs_t t;
    uint32_t w_eng, w_st, w_tlm;

    start(1u);
    p0 = P0();
    /* nothing published before the first frame */
    UT_EQ(lb_read(PORT_FCS_TO_ENG, &e, (uint16_t)sizeof(e)), AZOS_E_EMPTY);
    UT_EQ(lb_read(PORT_FCS_STATUS, &s, (uint16_t)sizeof(s)), AZOS_E_EMPTY);
    UT_EQ(lb_read(PORT_TLM_FCS, &t, (uint16_t)sizeof(t)), AZOS_E_EMPTY);
    p0->seq = 77u;
    p0->phase = PH_GROUND_RUN;
    p0->law = LAW_DEGRADED;
    p0->guid.law = LAW_DIRECT;
    p0->v.eng[0].n1 = 91.0f;
    p0->v.eng[1].torque = 55.0f;
    p0->v.ok[SG_ENG1] = true;
    p0->v.ok[SG_NR] = true;
    p0->v.eng_sw[0] = HAL_ENG_SW_FLY;
    p0->v.eng_sw[1] = HAL_ENG_SW_IDLE;
    p0->v.nr = 97.5f;
    p0->v.wow = true;
    g_axis[AXIS_COLL] = 0.44f;
    p0->tail.idle = true;
    p0->sens_failed[SG_GNSS] = BIT_C;            /* latched sensor and input failures */
    p0->in_failed[IN_WOW] = BIT_A;
    LB.cue_st = HAL_E_PARAM;                     /* the tactile cue output refused: a cue fault */
    servo_all(g_servo, 0.15f);
    w_eng = LB.os.ports[PORT_FCS_TO_ENG].writes;
    w_st = LB.os.ports[PORT_FCS_STATUS].writes;
    w_tlm = LB.os.ports[PORT_TLM_FCS].writes;
    frame();

    /* the engine-control input */
    UT_EQ(lb_read(PORT_FCS_TO_ENG, &e, (uint16_t)sizeof(e)), AZOS_OK);
    UT_NEAR(e.eng[0].n1, 91.0, 1e-5);
    UT_NEAR(e.eng[1].torque, 55.0, 1e-5);
    UT_EQ(e.eng_ok[0], true);
    UT_EQ(e.eng_ok[1], false);
    UT_EQ(e.eng_sw[0], HAL_ENG_SW_FLY);
    UT_EQ(e.eng_sw[1], HAL_ENG_SW_IDLE);
    UT_NEAR(e.nr, 97.5, 1e-5);
    UT_EQ(e.nr_ok, true);
    UT_NEAR(e.coll, 0.44, 1e-6);
    UT_EQ(e.on_ground, true);
    UT_EQ(e.phase, PH_GROUND_RUN);
    UT_EQ(e.idle_req, true);
    /* the FCS status for fault management */
    UT_EQ(lb_read(PORT_FCS_STATUS, &s, (uint16_t)sizeof(s)), AZOS_OK);
    UT_EQ(s.seq, 77u);
    UT_EQ(s.lane, 1);
    UT_EQ(s.phase, PH_GROUND_RUN);
    UT_EQ(s.law, LAW_DEGRADED);
    UT_EQ(s.law_active, LAW_DIRECT);
    UT_EQ(s.sens_failed[SG_GNSS], BIT_C);
    UT_EQ(s.in_failed[IN_WOW], BIT_A);
    UT_ASSERT((s.cue_fault & CUE_FLT_WRITE) != 0u);
    UT_EQ(s.engaged, 0);                         /* nobody had said engaged when the vote ran */
    UT_EQ(s.lane_states[1], LS_PBIT);            /* this lane's own message, sent before it left PBIT */
    UT_EQ(s.lane_states[0], LS_OFF);             /* no fresh command message from lane A */
    UT_NEAR(s.nr, 97.5, 1e-5);
    UT_EQ(s.on_ground, true);
    /* the P0 telemetry */
    UT_EQ(lb_read(PORT_TLM_FCS, &t, (uint16_t)sizeof(t)), AZOS_OK);
    UT_EQ(t.phase, PH_GROUND_RUN);
    UT_EQ(t.law, LAW_DIRECT);
    UT_EQ(t.lane_state, LS_OPERATE);
    UT_NEAR(t.servo_voted[HAL_ACT_LEFT], 0.15, 1e-6);
    UT_NEAR(t.servo_lane[1][HAL_ACT_LEFT], 0.15, 1e-6);
    UT_NEAR(t.axis[AXIS_COLL], 0.44, 1e-6);
    /* each of the three written once a frame */
    UT_EQ(LB.os.ports[PORT_FCS_TO_ENG].writes, w_eng + 1u);
    UT_EQ(LB.os.ports[PORT_FCS_STATUS].writes, w_st + 1u);
    UT_EQ(LB.os.ports[PORT_TLM_FCS].writes, w_tlm + 1u);
    frame();
    UT_EQ(LB.os.ports[PORT_FCS_TO_ENG].writes, w_eng + 2u);
    UT_EQ(LB.os.ports[PORT_FCS_STATUS].writes, w_st + 2u);
    UT_EQ(LB.os.ports[PORT_TLM_FCS].writes, w_tlm + 2u);
    UT_EQ(lb_read(PORT_FCS_STATUS, &s, (uint16_t)sizeof(s)), AZOS_OK);
    UT_EQ(s.engaged, BIT_B);
    UT_EQ(s.lane_states[1], LS_OPERATE);
}

/* ---- Vote process: the vote follows the receive ------------------------------------------------ */

/* @verifies LLR-FCS-VOT-014 HLR-FCS-010 HLR-FCS-011 */
static void t_vote_after_receive(void)
{
    ccdl_sensor_msg_t s;
    UT_EQ(lb_init(0u, false), AZOS_OK);
    P0()->sens_fresh[0] = true;
    P0()->rx_sens[0].valid = ALL_VALID;
    P0()->rx_sens[0].rotor.nr = 100.0f;
    memset(&s, 0, sizeof(s));
    s.seq = 1u;
    s.lane = 1u;
    s.valid = ALL_VALID;
    s.rotor.nr = 104.0f;
    lb_rx_sens(1u, &s);
    fcs_proc_vote(&LB.lane);
    UT_EQ(P0()->sens_fresh[1], true);
    UT_EQ(P0()->v.n_src[SG_NR], 2);              /* the message received in this call is in its vote */
    UT_NEAR(P0()->v.nr, 102.0, 1e-4);
    LB.rx_len[1][CCDL_CH_SENSORS] = 0u;          /* nothing from lane B in the next frame */
    fcs_proc_vote(&LB.lane);
    UT_EQ(P0()->sens_fresh[1], false);
    UT_EQ(P0()->v.n_src[SG_NR], 1);
    UT_NEAR(P0()->v.nr, 100.0, 1e-4);
}

/* ---- Values that are not numbers in the command messages (review R1-007) ----------------------- */

static const float k_not_finite[] = { NAN, INFINITY, -INFINITY };

/** The servo commands a lane sends: this lane's law, or the message of another lane. */
static float *servo_of(uint8_t lane)
{
    return (lane == LB.lane.lane) ? g_servo : g_peer[lane].servo;
}

/** The integrators a lane sends. */
static float *integ_of(uint8_t lane)
{
    return (lane == LB.lane.lane) ? g_integ : g_peer[lane].integ;
}

/** A lane on the bench engaged by itself, then joined by the two others: three engaged lanes. */
static void three(uint8_t me)
{
    uint8_t j;
    start(me);
    frame();
    UT_EQ(P0()->engaged, true);
    for (j = 0u; j < HAL_LANES; j++) {
        g_peer_on[j] = (j != me);
    }
    frame();
    UT_EQ(P0()->engaged_mask, BIT_A | BIT_B | BIT_C);
}

/** Every servo: the voted command, the command written and the actuator-bus command, all finite. */
static void expect_all(float want)
{
    unsigned a;
    for (a = 0u; a < HAL_ACTS; a++) {
        UT_NEAR(P0()->servo_voted[a], want, 1e-6);
        UT_NEAR(LB.act.pos[a], want, 1e-6);
        UT_NEAR(LB.act.mce[a].pos, want, 1e-6);
    }
}

/* Three engaged lanes, the healthy ones at +0.10 and +0.12 (the review's proof t_vote_nan.c): each
   lane in turn sends NaN, +infinity or -infinity on one servo, seen from each lane. Before the
   fix the vote was NaN (written as -1.0 by every lane) or the wrong lane's value, and no lane was
   counted for a NaN.
 * @verifies LLR-FCS-OUT-003 LLR-FCS-OUT-004 LLR-FCS-OUT-430 LLR-FCS-OUT-431 LLR-FCS-OUT-432 LLR-FCS-OUT-433
 *           LLR-FCS-MON-430 LLR-FCS-MON-003 LLR-FCS-MON-004 LLR-FCS-ENG-001 LLR-FCS-ENG-002
 *           HLR-FCS-430 HLR-FCS-014 HLR-FCS-015 HLR-FCS-016 */
static void t_nan_command_three(void)
{
    const uint32_t persist = FCS_FRAMES(50u);
    msg_tlm_fcs_t t;
    msg_fcs_status_t s;
    unsigned me, bad, b, a;
    uint32_t k;

    for (me = 0u; me < HAL_LANES; me++) {
        for (bad = 0u; bad < HAL_LANES; bad++) {
            for (b = 0u; b < UT_COUNT(k_not_finite); b++) {
                const uint8_t lo = (uint8_t)((bad + 1u) % HAL_LANES);
                const uint8_t hi = (uint8_t)((bad + 2u) % HAL_LANES);
                const uint8_t at = (uint8_t)((me + bad + b) % HAL_ACTS);
                const uint8_t bit = (uint8_t)(1u << bad);
                three((uint8_t)me);
                servo_all(servo_of(lo), 0.10f);
                servo_all(servo_of(hi), 0.12f);
                servo_all(servo_of((uint8_t)bad), 0.11f);
                frames(2u);
                expect_all(0.11f);
                servo_of((uint8_t)bad)[at] = k_not_finite[b];
                for (k = 1u; k <= persist; k++) {
                    frame();
                    expect_all(0.11f);                      /* the mean of the two healthy lanes */
                    UT_EQ(P0()->cmd_nan, bit);
                    UT_NEAR(P0()->miscompare[bad], VOT_MISCOMPARE_NAN, 0.0);
                    UT_EQ(P0()->lane_miscount[bad], k);     /* counted from the first frame */
                    UT_EQ(P0()->lane_miscount[lo], 0);
                    UT_EQ(P0()->lane_miscount[hi], 0);
                    UT_EQ(P0()->voted_out, 0);
                    if (bad == me) {
                        /* its own command: it blames itself after 50 ms, and nobody else */
                        UT_EQ(P0()->vote_out, 0);
                        UT_EQ(P0()->own_fault, k >= persist);
                        UT_EQ(P0()->state, (k >= persist) ? LS_FAILED : LS_OPERATE);
                        expect_relay(k < persist);
                    } else {
                        /* another lane's: this lane's ballot after 50 ms, not before */
                        UT_EQ(P0()->vote_out, (k >= persist) ? bit : 0u);
                        UT_EQ(P0()->own_fault, false);
                        expect_relay(true);
                    }
                }
                /* telemetry and the status hold numbers, and say which lane it was */
                UT_EQ(lb_read(PORT_TLM_FCS, &t, (uint16_t)sizeof(t)), AZOS_OK);
                UT_NEAR(t.miscompare[bad], VOT_MISCOMPARE_NAN, 0.0);
                UT_NEAR(t.servo_lane[bad][at], 0.0, 0.0);
                for (a = 0u; a < HAL_ACTS; a++) {
                    UT_NEAR(t.servo_voted[a], 0.11, 1e-6);
                }
                UT_EQ(lb_read(PORT_FCS_STATUS, &s, (uint16_t)sizeof(s)), AZOS_OK);
                UT_EQ(s.cmd_nan, bit);
                UT_EQ(s.ballot, (bad == me) ? 0u : bit);
                if (bad != me) {
                    /* the other healthy lane's ballot: voted out, and out it stays with a command
                       that is a number again, whatever that number */
                    const uint8_t other = (uint8_t)(HAL_LANES - me - bad);
                    g_peer[other].vote_out = bit;
                    frame();
                    UT_EQ(P0()->voted_out, bit);
                    servo_all(servo_of((uint8_t)bad), 0.9f);
                    frames(3u);
                    UT_EQ(P0()->voted_out, bit);
                    UT_EQ(P0()->cmd_nan, 0);
                    expect_all(0.11f);
                    UT_EQ(lb_read(PORT_FCS_STATUS, &s, (uint16_t)sizeof(s)), AZOS_OK);
                    UT_EQ(s.cmd_nan, bit);                  /* kept for maintenance until the reset */
                    g_peer[other].vote_out = 0u;
                    servo_all(servo_of((uint8_t)bad), 0.11f);
                    g_health.reset_count = 1u;
                    frame();
                    UT_EQ(P0()->voted_out, 0);
                    UT_EQ(P0()->vote_out, 0);
                    UT_EQ(lb_read(PORT_FCS_STATUS, &s, (uint16_t)sizeof(s)), AZOS_OK);
                    UT_EQ(s.cmd_nan, 0);
                }
            }
        }
    }

    /* counted in the rotor-stopped phases too (a command that is not a number is nobody's rigging),
       where a difference between finite commands is not */
    three(0u);
    P0()->phase = PH_GROUND_OFF;
    g_peer[1].phase = (uint8_t)PH_GROUND_OFF;
    g_peer[1].servo[HAL_ACT_TAIL] = 0.5f;
    frames(3u * persist);
    UT_EQ(P0()->vote_out, 0);
    g_peer[1].servo[HAL_ACT_TAIL] = NAN;
    frames(persist - 1u);
    UT_EQ(P0()->vote_out, 0);
    frame();
    UT_EQ(P0()->vote_out, BIT_B);

    /* a lane that is not engaged is not counted for it, and has no part in the vote anyway */
    three(0u);
    g_peer[2].engaged = 0u;
    g_peer[2].servo[HAL_ACT_FWD] = NAN;
    frames(3u * persist);
    UT_EQ(P0()->cmd_nan, BIT_C);
    UT_EQ(P0()->lane_miscount[2], 0);
    UT_EQ(P0()->vote_out, 0);
    UT_NEAR(P0()->miscompare[2], VOT_MISCOMPARE_NAN, 0.0);
    expect_all(0.0f);
}

/* Two lanes engaged, the third lost (the review's worst case: the mean of two with a NaN is NaN,
   and every lane wrote -1.0): the other lane's command is not a number, then this lane's own.
 * @verifies LLR-FCS-OUT-003 LLR-FCS-OUT-004 LLR-FCS-MON-430 LLR-FCS-ENG-002 HLR-FCS-430 HLR-FCS-014 */
static void t_nan_command_two(void)
{
    const uint32_t persist = FCS_FRAMES(50u);
    unsigned me, d, b, own_bad;
    uint32_t k;

    for (me = 0u; me < HAL_LANES; me++) {
        for (d = 1u; d < HAL_LANES; d++) {
            for (b = 0u; b < UT_COUNT(k_not_finite); b++) {
                for (own_bad = 0u; own_bad < 2u; own_bad++) {
                    const uint8_t peer = (uint8_t)((me + d) % HAL_LANES);
                    const uint8_t third = (uint8_t)(HAL_LANES - me - peer);
                    const uint8_t bad = (own_bad != 0u) ? (uint8_t)me : peer;
                    const uint8_t at = (uint8_t)((me + d + b) % HAL_ACTS);
                    three((uint8_t)me);
                    g_peer_on[third] = false;
                    servo_all(servo_of((uint8_t)me), 0.10f);
                    servo_all(servo_of(peer), 0.12f);
                    frames(2u);
                    expect_all(0.11f);                          /* the mean of the two */
                    servo_of(bad)[at] = k_not_finite[b];
                    for (k = 1u; k <= persist; k++) {
                        frame();
                        /* the one command left, at once: no NaN, no -1.0, no step to a limit */
                        expect_all((own_bad != 0u) ? 0.12f : 0.10f);
                        UT_EQ(P0()->lane_miscount[bad], k);     /* counted with one command in the vote */
                        UT_EQ(P0()->voted_out, 0);
                        if (own_bad != 0u) {
                            UT_EQ(P0()->vote_out & (1u << peer), 0);
                            UT_EQ(P0()->own_fault, k >= persist);
                            expect_relay(k < persist);
                        } else {
                            UT_EQ(P0()->vote_out & (1u << peer), (k >= persist) ? (1u << peer) : 0u);
                            UT_EQ(P0()->own_fault, false);
                            expect_relay(true);
                        }
                    }
                }
            }
        }
    }
}

/* An integrator or a guidance state that is not a number (the review's path: two lanes engaged, a
   NaN state in one, and the equalisation wrote it into the other in the same frame).
 * @verifies LLR-FCS-OUT-431 LLR-FCS-OUT-007 LLR-FCS-OUT-009 LLR-FCS-MON-430 HLR-FCS-430 HLR-FCS-017 */
static void t_nan_integrator(void)
{
    static const float k_a[INT_COUNT] = { 0.1f, 0.2f, 0.3f, 0.4f };
    static const float k_ib[INT_COUNT] = { 0.2f, 0.1f, 0.5f, 0.6f };
    static const float k_ic[INT_COUNT] = { 0.3f, 0.3f, 0.1f, 0.5f };
    static const float k_two[INT_COUNT] = { 0.15f, 0.15f, 0.4f, 0.5f };
    static const float k_ab[INT_COUNT] = { 0.15f, 0.15f, 0.4f, 0.5f };
    const uint32_t persist = FCS_FRAMES(50u);
    fcs_p0_t *p0;
    unsigned i, b, own_bad, x;
    uint32_t n, k;

    /* two lanes engaged (A on the bench and B; C lost): B's integrator, then A's own */
    for (i = 0u; i < INT_COUNT; i++) {
        for (b = 0u; b < UT_COUNT(k_not_finite); b++) {
            for (own_bad = 0u; own_bad < 2u; own_bad++) {
                const uint8_t bad = (own_bad != 0u) ? 0u : 1u;
                three(0u);
                g_peer_on[2] = false;
                memcpy(g_integ, k_a, sizeof(k_a));
                memcpy(g_peer[1].integ, k_ib, sizeof(k_ib));
                servo_all(g_servo, 0.10f);
                servo_all(g_peer[1].servo, 0.12f);
                frame();
                for (x = 0u; x < INT_COUNT; x++) {
                    UT_NEAR(g_eq[x], k_two[x], 1e-6);       /* equalised to the mean of the two */
                }
                n = g_eqs;
                integ_of(bad)[i] = k_not_finite[b];
                for (k = 1u; k <= persist; k++) {
                    frame();
                    UT_EQ(g_eqs, n);                        /* one lane left: nothing to equalise with, */
                    for (x = 0u; x < INT_COUNT; x++) {
                        UT_NEAR(g_eq[x], k_two[x], 1e-6);   /* and the law never given the NaN */
                    }
                    expect_all((own_bad != 0u) ? 0.12f : 0.10f); /* that lane is out of the servo vote too */
                    UT_EQ(P0()->lane_miscount[bad], k);
                    UT_EQ(P0()->vote_out & BIT_B, ((own_bad == 0u) && (k >= persist)) ? BIT_B : 0u);
                    UT_EQ(P0()->own_fault, (own_bad != 0u) && (k >= persist));
                }
            }
        }
    }

    /* three lanes engaged, C's integrator: the law is equalised to the mean of A and B */
    three(0u);
    memcpy(g_integ, k_a, sizeof(k_a));
    memcpy(g_peer[1].integ, k_ib, sizeof(k_ib));
    memcpy(g_peer[2].integ, k_ic, sizeof(k_ic));
    g_peer[2].integ[INT_HEAVE] = NAN;
    n = g_eqs;
    frame();
    UT_EQ(g_eqs, n + 1u);
    for (x = 0u; x < INT_COUNT; x++) {
        UT_NEAR(g_eq[x], k_ab[x], 1e-6);
    }
    UT_EQ(P0()->lane_miscount[2], 1);

    /* a guidance state: this lane, not engaged, takes the others' guidance only from messages that
       are numbers throughout; with one such lane left it keeps its own */
    for (i = 0u; i < (unsigned)GEQ_COUNT; i++) {
        start(0u);
        p0 = P0();
        g_peer_on[1] = true;
        g_peer_on[2] = true;
        peers_guidance();
        own_guidance();
        g_peer[1].guid[i] = NAN;
        frames(persist - 1u);
        UT_EQ(p0->engaged, false);
        UT_NEAR(p0->vx_int, 9.0, 0.0);
        UT_NEAR(p0->vy_int, 9.0, 0.0);
        UT_NEAR(p0->guid.vx_cmd, 9.0, 0.0);
        UT_NEAR(p0->alt_ref, 9.0, 0.0);
        UT_NEAR(p0->psi_ref, 0.5, 0.0);
        UT_NEAR(p0->spd_ref, 9.0, 0.0);
        UT_EQ(p0->pos_ref.lat, 9);
        UT_EQ(p0->vote_out, 0);
        frame();
        UT_EQ(p0->vote_out, BIT_B);                         /* and lane B is counted for it */
    }
}

/* No command to take at all: every engaged lane sends a value that is not a number. The last voted
   command is kept (before: -1.0 on every servo), and for a bounded time: the lane counts its own
   command, latches its fault in the frame the count reaches VOT_OUTPUT_PERSIST and opens its relay
   in that frame, so the hold drives the servos for VOT_OUTPUT_PERSIST - 1 frames (44 ms) and never
   for 50 ms or more. What takes over then is outside the lanes (the backup control unit, in the
   scenario tests).
 * @verifies LLR-FCS-OUT-004 LLR-FCS-MON-430 LLR-FCS-ENG-002 HLR-FCS-430 HLR-FCS-016 */
static void t_nan_hold(void)
{
    const uint32_t persist = FCS_FRAMES(50u);
    unsigned me, b, j;
    uint32_t k, held;

    for (me = 0u; me < HAL_LANES; me++) {
        for (b = 0u; b < UT_COUNT(k_not_finite); b++) {
            /* three lanes */
            three((uint8_t)me);
            for (j = 0u; j < HAL_LANES; j++) {
                servo_all(servo_of((uint8_t)j), 0.10f);
            }
            frames(3u);
            expect_all(0.10f);
            for (j = 0u; j < HAL_LANES; j++) {
                servo_of((uint8_t)j)[(j + b) % HAL_ACTS] = k_not_finite[b];
            }
            held = 0u;
            for (k = 1u; k <= 3u * persist; k++) {
                frame();
                expect_all(0.10f);                          /* held, and a number */
                if (LB.act.engage) {
                    held++;
                }
                UT_EQ(P0()->own_fault, k >= persist);
                expect_relay(k < persist);
            }
            UT_EQ(held, persist - 1u);
            UT_ASSERT(held < VOT_OUTPUT_PERSIST);
            UT_EQ(P0()->state, LS_FAILED);
            /* it also voted the two others failed, for their commands */
            UT_EQ(P0()->vote_out, (BIT_A | BIT_B | BIT_C) & ~(1u << me));

            /* one lane engaged by itself */
            start((uint8_t)me);
            servo_all(g_servo, 0.20f);
            frames(2u);
            expect_relay(true);
            expect_all(0.20f);
            g_servo[b % HAL_ACTS] = k_not_finite[b];
            held = 0u;
            for (k = 1u; k <= 3u * persist; k++) {
                frame();
                expect_all(0.20f);
                if (LB.act.engage) {
                    held++;
                }
                expect_relay(k < persist);
            }
            UT_EQ(held, persist - 1u);

            /* no lane engaged (this one in its power-up BIT): it keeps the last command it had,
               with its relay open, and latches nothing */
            start((uint8_t)me);
            g_health.pbit = (uint8_t)BIT_RUNNING;
            servo_all(g_servo, 0.30f);
            frame();
            expect_all(0.30f);
            g_servo[HAL_ACT_LEFT] = k_not_finite[b];
            frames(3u * persist);
            expect_all(0.30f);
            expect_relay(false);
            UT_EQ(P0()->own_fault, false);
        }
    }

    /* a lane that is not engaged does not join while its own command is not a number */
    start(0u);
    g_peer_on[1] = true;
    g_peer_on[2] = true;
    servo_all(g_peer[1].servo, 0.10f);
    servo_all(g_peer[2].servo, 0.10f);
    servo_all(g_servo, 0.10f);
    g_servo[HAL_ACT_TAIL] = NAN;
    frames(FCS_FRAMES(1000u) + 10u);
    expect_relay(false);
    UT_EQ(P0()->agree_count, 0);
    UT_EQ(P0()->own_fault, false);
    UT_NEAR(P0()->miscompare[0], VOT_MISCOMPARE_NAN, 0.0);
    expect_all(0.10f);
    g_servo[HAL_ACT_TAIL] = 0.10f;                          /* a number again: it joins after 1 s */
    frames(FCS_FRAMES(1000u) - 1u);
    expect_relay(false);
    frame();
    expect_relay(true);
}

/* The tactile cues: a lane whose cue is not a number leaves the cue vote, and only that vote.
 * @verifies LLR-FCS-CUE-430 HLR-FCS-430 */
static void t_nan_cue(void)
{
    const uint32_t persist = FCS_FRAMES(50u);
    unsigned v;

    for (v = 0u; v < (unsigned)CUE_V_COUNT; v++) {
        three(0u);
        P0()->cue.own.coll_stop = 0.80f;
        P0()->cue.own.coll_detent = 0.50f;
        P0()->cue.own.shaker = 0.20f;
        g_peer[1].cue[CUE_V_STOP] = 0.70f;
        g_peer[1].cue[CUE_V_DETENT] = 0.40f;
        g_peer[1].cue[CUE_V_SHAKER] = 0.40f;
        g_peer[2].cue[CUE_V_STOP] = 0.90f;
        g_peer[2].cue[CUE_V_DETENT] = 0.60f;
        g_peer[2].cue[CUE_V_SHAKER] = 0.60f;
        frame();
        UT_NEAR(LB.cue.coll_stop, 0.80, 1e-6);              /* the middle of three */
        g_peer[1].cue[v] = NAN;
        frames(3u * persist);
        UT_NEAR(LB.cue.coll_stop, 0.85, 1e-6);              /* the mean of lanes A and C */
        UT_NEAR(LB.cue.coll_detent, 0.55, 1e-6);
        UT_NEAR(LB.cue.shaker, 0.40, 1e-6);
        UT_EQ(P0()->cmd_nan, 0);                            /* lane B stays in the servo vote, */
        UT_EQ(P0()->lane_miscount[1], 0);
        UT_EQ(P0()->vote_out, 0);                           /* and nobody votes it failed for a cue */
        UT_EQ(P0()->engaged_mask, BIT_A | BIT_B | BIT_C);
        /* every lane's cue, this lane's own too: no soft stop, no detent, no shaker, not valid */
        g_peer[2].cue[v] = INFINITY;
        if (v == (unsigned)CUE_V_STOP) {
            P0()->cue.own.coll_stop = NAN;
        } else if (v == (unsigned)CUE_V_DETENT) {
            P0()->cue.own.coll_detent = NAN;
        } else {
            P0()->cue.own.shaker = NAN;
        }
        P0()->cue.own.valid = true;
        frame();
        UT_NEAR(LB.cue.coll_stop, 1.0, 0.0);
        UT_NEAR(LB.cue.coll_detent, -1.0, 0.0);
        UT_NEAR(LB.cue.shaker, 0.0, 0.0);
        UT_EQ(LB.cue.valid, false);
        UT_EQ(P0()->vote_out, 0);
    }
}

/* ---- The ballot for a link (review R1-010) ----------------------------------------------------- */

/** Lane B's messages stop for n frames, then come again (seen from lane A on the bench). */
static void gap_b(uint32_t n)
{
    g_peer_on[1] = false;
    frames(n);
    g_peer_on[1] = true;
}

/* @verifies LLR-FCS-MON-431 LLR-FCS-MON-003 LLR-FCS-MON-002 LLR-FCS-ENG-001 HLR-FCS-431 HLR-FCS-015 */
static void t_ballot_link_rule(void)
{
    const uint32_t limit = FCS_FRAMES(30u);
    const uint32_t persist = FCS_FRAMES(50u);
    const uint32_t confirm = FCS_FRAMES(1000u);
    uint32_t k;
    unsigned c;

    UT_EQ(VOT_LINK_CONFIRM, confirm);
    /* the review's case. Lane A misses lane B for 31 ms: its ballot. The link comes back and stays:
       the ballot is kept for 1 s less a frame and withdrawn in the frame that completes 1 s. */
    three(0u);
    gap_b(limit);
    UT_EQ(P0()->vote_out, BIT_B);
    for (k = 1u; k < confirm; k++) {
        frame();
        UT_EQ(P0()->ccdl_ok, BIT_A | BIT_B | BIT_C);
        UT_EQ(P0()->vote_out, BIT_B);
        UT_EQ(P0()->own_cmd.vote_out, BIT_B);
    }
    frame();
    UT_EQ(P0()->vote_out, 0);
    frame();
    UT_EQ(P0()->own_cmd.vote_out, 0);          /* and the ballot it sends says so */
    /* Much later lane C misses lane B, and sends its ballot for 1 s: one ballot at a time, so lane
       B, which never had two lanes against it at once, is not voted out (before: it was) */
    frames(4u * confirm);
    g_peer[2].vote_out = BIT_B;
    frames(confirm);
    UT_EQ(P0()->voted_out, 0);
    g_peer[2].vote_out = 0u;
    UT_EQ(P0()->engaged_mask, BIT_A | BIT_B | BIT_C);

    /* the second ballot while the first still stands (the last frame before it is withdrawn):
       both lanes see lane B failed within the same second, and it is out */
    three(0u);
    gap_b(limit);
    frames(confirm - 2u);
    UT_EQ(P0()->vote_out, BIT_B);
    g_peer[2].vote_out = BIT_B;
    frame();
    UT_EQ(P0()->vote_out, BIT_B);
    UT_EQ(P0()->voted_out, BIT_B);
    /* out it stays when both ballots have gone */
    g_peer[2].vote_out = 0u;
    frames(2u * confirm);
    UT_EQ(P0()->vote_out, 0);
    UT_EQ(P0()->voted_out, BIT_B);

    /* a link that drops again before it has been healthy for 1 s keeps its ballot: here 31 ms
       every 0.75 s, for six rounds */
    three(0u);
    for (c = 0u; c < 6u; c++) {
        gap_b(limit);
        UT_EQ(P0()->vote_out, BIT_B);
        for (k = 0u; k < FCS_FRAMES(750u); k++) {
            frame();
            UT_EQ(P0()->vote_out, BIT_B);
        }
    }
    /* a gap shorter than the limit raises no ballot and does not restart anything */
    three(0u);
    gap_b(limit - 1u);
    frames(2u);
    UT_EQ(P0()->vote_out, 0);

    /* a lane that stays silent keeps its ballot for good, */
    three(0u);
    g_peer_on[1] = false;
    frames(4u * confirm);
    UT_EQ(P0()->vote_out, BIT_B);
    /* and lanes never heard since the start lose theirs 1 s after they are heard */
    start(0u);
    frames(limit);
    UT_EQ(P0()->vote_out, BIT_B | BIT_C);
    g_peer_on[1] = true;
    g_peer_on[2] = true;
    frames(confirm - 1u);
    UT_EQ(P0()->vote_out, BIT_B | BIT_C);
    frame();
    UT_EQ(P0()->vote_out, 0);

    /* a ballot for a command is not withdrawn by time: lane B's command away from the vote for
       50 ms, then in agreement for 4 s; only the FCC reset takes the ballot back */
    three(0u);
    g_peer[1].servo[HAL_ACT_TAIL] = 0.2f;
    frames(persist);
    UT_EQ(P0()->vote_out, BIT_B);
    g_peer[1].servo[HAL_ACT_TAIL] = 0.0f;
    frames(4u * confirm);
    UT_EQ(P0()->vote_out, BIT_B);
    /* its link dropping and coming back for 1 s on top of that takes nothing back either */
    gap_b(limit);
    frames(confirm + 2u);
    UT_EQ(P0()->vote_out, BIT_B);
    g_health.reset_count = 1u;
    frame();
    UT_EQ(P0()->vote_out, 0);
}

/* ---- The maintenance records: ballots and values that are not numbers ------------------------- */

/** Tracked fault of the bench lane's health partition, or NULL. */
static const fcs_fault_entry_t *fault_of(fcs_fault_t code, uint8_t detail)
{
    const fcs_p2_t *p2 = &LB.lane.p2;
    const fcs_fault_entry_t *f = NULL;
    uint8_t i;
    for (i = 0u; i < p2->n_faults; i++) {
        if ((p2->faults[i].code == (azos_u16)code) && (p2->faults[i].detail == detail)) {
            f = &p2->faults[i];
        }
    }
    return f;
}

/** The health partition takes the FCS status P0 last published and runs its continuous BIT. */
static void health_cbit(msg_fcs_status_t *s)
{
    UT_EQ(lb_read(PORT_FCS_STATUS, s, (uint16_t)sizeof(*s)), AZOS_OK);
    LB.lane.p2.fcs = *s;
    LB.lane.p2.fcs_ok = true;
    lb_as(PART_HEALTH);
    fcs_proc_cbit(&LB.lane);
    lb_as(PART_FCS);
}

static bool fault_active(fcs_fault_t code, uint8_t detail)
{
    const fcs_fault_entry_t *f = fault_of(code, detail);
    return (f != NULL) && f->active;
}

/** Times a fault was detected since the health partition started (0: never). */
static unsigned fault_count(fcs_fault_t code, uint8_t detail)
{
    const fcs_fault_entry_t *f = fault_of(code, detail);
    return (f != NULL) ? f->occurrences : 0u;
}

/* @verifies LLR-FCS-OUT-433 LLR-FCS-HLT-430 LLR-FCS-HLT-431 HLR-FCS-430 HLR-FCS-431 HLR-FCS-432 */
static void t_vote_fault_records(void)
{
    const uint32_t limit = FCS_FRAMES(30u);
    const uint32_t confirm = FCS_FRAMES(1000u);
    msg_fcs_status_t s;
    unsigned c;

    /* a single ballot is in the status and recorded: FLT_LANE_BALLOT with the lane */
    three(0u);
    health_cbit(&s);
    UT_EQ(s.ballot, 0);
    UT_ASSERT(!fault_active(FLT_LANE_BALLOT, 1u));
    gap_b(limit);
    health_cbit(&s);
    UT_EQ(s.ballot, BIT_B);
    UT_ASSERT(fault_active(FLT_LANE_BALLOT, 1u));
    UT_ASSERT(!fault_active(FLT_LANE_BALLOT, 2u));
    UT_ASSERT(!fault_active(FLT_LANE_VOTED_OUT, 1u));
    UT_EQ(fault_count(FLT_LANE_BALLOT, 1u), 1);
    /* withdrawn after 1 s: the record clears; a link that drops every few seconds is seen as
       that, by the count of the times the ballot was raised */
    for (c = 2u; c <= 5u; c++) {
        frames(confirm);
        health_cbit(&s);
        UT_EQ(s.ballot, 0);
        UT_ASSERT(!fault_active(FLT_LANE_BALLOT, 1u));
        frames(2u * confirm);                  /* 3 s between the drops */
        gap_b(limit);
        health_cbit(&s);
        UT_ASSERT(fault_active(FLT_LANE_BALLOT, 1u));
        UT_EQ(fault_count(FLT_LANE_BALLOT, 1u), c);
    }
    /* this lane's own bit is never a ballot */
    UT_ASSERT(fault_of(FLT_LANE_BALLOT, 0u) == NULL);

    /* a message that is not a number, for one frame: recorded with the lane until the reset */
    three(0u);
    g_peer[2].integ[INT_YAW] = NAN;
    frame();
    g_peer[2].integ[INT_YAW] = 0.0f;
    frames(3u);
    health_cbit(&s);
    UT_EQ(s.cmd_nan, BIT_C);
    UT_ASSERT(fault_active(FLT_LANE_CMD_NAN, 2u));
    UT_ASSERT(!fault_active(FLT_LANE_CMD_NAN, 0u));
    UT_ASSERT(!fault_active(FLT_LANE_BALLOT, 2u));     /* one frame is no ballot */
    g_health.reset_count = 1u;
    frame();
    health_cbit(&s);
    UT_EQ(s.cmd_nan, 0);
    UT_ASSERT(!fault_active(FLT_LANE_CMD_NAN, 2u));

    /* a control-law input that is not a number, for one frame: recorded with the input */
    three(0u);
    P0()->nav.q = NAN;
    frame();
    P0()->nav.q = 0.0f;
    frames(3u);
    health_cbit(&s);
    UT_EQ(s.in_nan, (unsigned)CLI_Q + 1u);
    UT_ASSERT(fault_active(FLT_CLAW_INPUT_NAN, (uint8_t)((unsigned)CLI_Q + 1u)));
    UT_ASSERT(!fault_active(FLT_CLAW_INPUT_NAN, (uint8_t)((unsigned)CLI_P + 1u)));
    UT_EQ(P0()->own_fault, false);
    expect_relay(true);
    g_health.reset_count = 1u;
    frame();
    health_cbit(&s);
    UT_EQ(s.in_nan, 0);
    UT_ASSERT(!fault_active(FLT_CLAW_INPUT_NAN, (uint8_t)((unsigned)CLI_Q + 1u)));
}

/* ---- The inputs of the three control laws (review R1-007, question 8) -------------------------- */

/** Frames of a run of one law, and the frames with an input that is not a number. */
#define LI_FRAMES 520u
#define LI_FROM 40u
#define LI_BAD 4u

/** What the law is doing in a run, so that the input poisoned is one it uses. */
typedef enum { LM_NORMAL = 0, LM_DEGRADED, LM_AUTOROT, LM_RIG } li_mode_t;

/** The servo commands of each lane in a run with an input that is not a number, and without. */
static float g_li_bad[HAL_LANES][LI_FRAMES][HAL_ACTS];
static float g_li_ref[HAL_LANES][LI_FRAMES][HAL_ACTS];

/** The mode in which each input is used by the laws. */
static li_mode_t li_mode_of(fcs_claw_input_t which)
{
    li_mode_t m = LM_NORMAL;
    if ((which == CLI_P_CMD) || (which == CLI_Q_CMD) || (which == CLI_LEVER)) {
        m = LM_DEGRADED;
    } else if ((which == CLI_NR) || (which == CLI_COLL_BIAS)) {
        m = LM_AUTOROT;
    } else if (which == CLI_RIG) {
        m = LM_RIG;
    } else {
        /* NORMAL law in flight */
    }
    return m;
}

/** What the control-law process reads in frame k: the same for every lane. */
static void li_sources(fcs_p0_t *p0, li_mode_t mode, uint32_t k)
{
    static const float k_rig[HAL_ACTS] = { 0.2f, -0.2f, 0.1f, 0.3f };
    float t = FCS_DT * (float)k;
    p0->phase = PH_HOVER;
    p0->v.wow = false;
    p0->arl.slide = false;
    p0->nav.rate_ok = true;
    p0->health.rig_active = false;
    p0->tail.fail = false;
    p0->guid.law = LAW_NORMAL;
    p0->guid.heave_mode = HV_VSPEED;
    p0->nav.theta = 0.03f * sinf(1.3f * t);
    p0->nav.q = 0.039f * cosf(1.3f * t);
    p0->nav.phi = 0.04f * sinf(0.9f * t);
    p0->nav.p = 0.036f * cosf(0.9f * t);
    p0->nav.r = 0.03f * sinf(0.4f * t);
    p0->nav.hdot = 0.3f * sinf(0.7f * t);
    p0->v.nr = 100.0f;
    p0->guid.theta_cmd = 0.02f;
    p0->guid.phi_cmd = -0.03f;
    p0->guid.p_cmd = 0.0f;
    p0->guid.q_cmd = 0.0f;
    p0->guid.r_cmd = 0.05f * sinf(0.5f * t);
    p0->guid.hdot_cmd = 0.5f;
    p0->v.inc.lon = 0.1f;
    p0->v.inc.lat = -0.1f;
    p0->v.inc.ped = 0.05f;
    p0->v.inc.coll = 0.5f;
    p0->guid.coll_max = 0.9f;
    p0->guid.coll_bias = 0.0f;
    memset(p0->health.rig, 0, sizeof(p0->health.rig));
    if (mode == LM_DEGRADED) {
        p0->guid.law = LAW_DEGRADED;
        p0->guid.heave_mode = HV_DIRECT;
        p0->guid.q_cmd = 0.05f * sinf(0.8f * t);
        p0->guid.p_cmd = -0.05f;
        p0->v.inc.coll = 0.55f + (0.03f * sinf(t));
    } else if (mode == LM_AUTOROT) {
        p0->guid.heave_mode = HV_NR_GOV;
        p0->v.nr = 99.0f + sinf(0.6f * t);
        p0->guid.coll_bias = 0.05f;
    } else if (mode == LM_RIG) {
        p0->v.wow = true;
        p0->guid.heave_mode = HV_GROUND;
        p0->health.rig_active = true;
        memcpy(p0->health.rig, k_rig, sizeof(k_rig));
    } else {
        /* NORMAL law in flight */
    }
}

/** Put a value in the place one input of the law is read from. */
static void li_poison(fcs_p0_t *p0, fcs_claw_input_t which, float bad)
{
    switch (which) {
    case CLI_THETA: p0->nav.theta = bad; break;
    case CLI_PHI: p0->nav.phi = bad; break;
    case CLI_P: p0->nav.p = bad; break;
    case CLI_Q: p0->nav.q = bad; break;
    case CLI_R: p0->nav.r = bad; break;
    case CLI_HDOT: p0->nav.hdot = bad; break;
    case CLI_NR: p0->v.nr = bad; break;
    case CLI_THETA_CMD: p0->guid.theta_cmd = bad; break;
    case CLI_PHI_CMD: p0->guid.phi_cmd = bad; break;
    case CLI_P_CMD: p0->guid.p_cmd = bad; break;
    case CLI_Q_CMD: p0->guid.q_cmd = bad; break;
    case CLI_R_CMD: p0->guid.r_cmd = bad; break;
    case CLI_HDOT_CMD: p0->guid.hdot_cmd = bad; break;
    case CLI_STICK_LON: p0->v.inc.lon = bad; break;
    case CLI_STICK_LAT: p0->v.inc.lat = bad; break;
    case CLI_PEDAL: p0->v.inc.ped = bad; break;
    case CLI_LEVER: p0->v.inc.coll = bad; break;
    case CLI_COLL_MAX: p0->guid.coll_max = bad; break;
    case CLI_COLL_BIAS: p0->guid.coll_bias = bad; break;
    case CLI_RIG:
    default: p0->health.rig[HAL_ACT_LEFT] = bad; break;
    }
}

/**
 * Run the real law of one lane for LI_FRAMES frames of the control-law process, with one input
 * not a number in LI_BAD frames from LI_FROM (poison false: never), and keep its servo commands.
 * The frames are early in the flight, before the laws keep their outputs to the monitor's band,
 * which is where lanes A and C kept a NaN for good.
 */
static void li_run(uint8_t lane, fcs_claw_input_t which, bool poison, float bad, float out[LI_FRAMES][HAL_ACTS])
{
    static const azos_f32 k_trim[INT_COUNT] = { 0.0f, 0.0f, 0.0f, 0.45f };
    const li_mode_t mode = li_mode_of(which);
    fcs_p0_t *p0;
    uint32_t k;
    unsigned a;

    UT_EQ(lb_init(lane, false), AZOS_OK);
    p0 = P0();
    p0->claw->equalize(p0->claw_state, k_trim);
    for (k = 0u; k < LI_FRAMES; k++) {
        const bool now = poison && (k >= LI_FROM) && (k < (LI_FROM + LI_BAD));
        li_sources(p0, mode, k);
        if (now) {
            li_poison(p0, which, bad);
        }
        lb_as(PART_FCS);
        fcs_proc_claw(&LB.lane);
        for (a = 0u; a < HAL_ACTS; a++) {
            out[k][a] = p0->claw_out.servo[a];
            UT_ASSERT(isfinite(p0->claw_out.servo[a]));
            UT_ASSERT(isfinite(p0->own_cmd.servo[a]));
        }
        for (a = 0u; a < INT_COUNT; a++) {
            UT_ASSERT(isfinite(p0->own_cmd.integ[a]));
        }
        UT_EQ(p0->in_nan, now ? ((unsigned)which + 1u) : 0u);
        UT_EQ(p0->in_nan_count, now ? ((k - LI_FROM) + 1u) : 0u);
    }
    UT_EQ(p0->in_nan_seen, poison ? ((unsigned)which + 1u) : 0u);
}

/** The largest difference between the servo commands of two runs over frames from..to-1. */
static double li_diff(float x[LI_FRAMES][HAL_ACTS], float y[LI_FRAMES][HAL_ACTS], uint32_t from, uint32_t to)
{
    double worst = 0.0;
    uint32_t k;
    unsigned a;
    for (k = from; k < to; k++) {
        for (a = 0u; a < HAL_ACTS; a++) {
            double d = fabs((double)x[k][a] - (double)y[k][a]);
            if (!(d <= worst)) {
                worst = d;      /* also when the difference is not a number */
            }
        }
    }
    return worst;
}

/* Each input of the control law in turn is not a number (NaN, then an infinity) for 4 frames, in
   the mode in which the laws use it: in lanes A and C only, lane B's input clean, and in all three
   lanes. Every command stays a number; no lane's command leaves the others' by the miscompare
   threshold in any frame, so no lane is counted, let alone the healthy lane B voted out by A and C
   agreeing on a limit (before: A and C went to a limit and kept it, B did not); and nothing is left
   of it afterwards.
 * @verifies LLR-FCS-CTL-430 LLR-FCS-CTL-431 HLR-FCS-432 HLR-FCS-047 */
static void t_law_input_nan(void)
{
    static const float k_bad[] = { NAN, INFINITY };
    unsigned w, b, l;

    for (w = 0u; w < (unsigned)CLI_COUNT; w++) {
        for (l = 0u; l < HAL_LANES; l++) {
            li_run((uint8_t)l, (fcs_claw_input_t)w, false, 0.0f, g_li_ref[l]);
        }
        /* without it the three laws agree, as HLR-FCS-047 asks */
        UT_ASSERT(li_diff(g_li_ref[1], g_li_ref[0], 0u, LI_FRAMES) < 0.02);
        UT_ASSERT(li_diff(g_li_ref[2], g_li_ref[0], 0u, LI_FRAMES) < 0.02);
        for (b = 0u; b < UT_COUNT(k_bad); b++) {
            for (l = 0u; l < HAL_LANES; l++) {
                li_run((uint8_t)l, (fcs_claw_input_t)w, true, k_bad[b], g_li_bad[l]);
            }
            /* in all three lanes: they stay together */
            UT_ASSERT(li_diff(g_li_bad[1], g_li_bad[0], 0u, LI_FRAMES) < VOT_OUTPUT_THRESHOLD);
            UT_ASSERT(li_diff(g_li_bad[2], g_li_bad[0], 0u, LI_FRAMES) < VOT_OUTPUT_THRESHOLD);
            UT_ASSERT(li_diff(g_li_bad[2], g_li_bad[1], 0u, LI_FRAMES) < VOT_OUTPUT_THRESHOLD);
            /* in lanes A and C only: they stay with lane B, whose input was clean */
            UT_ASSERT(li_diff(g_li_bad[0], g_li_ref[1], 0u, LI_FRAMES) < VOT_OUTPUT_THRESHOLD);
            UT_ASSERT(li_diff(g_li_bad[2], g_li_ref[1], 0u, LI_FRAMES) < VOT_OUTPUT_THRESHOLD);
            /* nothing is kept of it: 3 s later each lane is where it would have been */
            for (l = 0u; l < HAL_LANES; l++) {
                UT_ASSERT(li_diff(g_li_bad[l], g_li_ref[l], LI_FRAMES - 1u, LI_FRAMES) < 0.02);
            }
        }
    }
}

/* An input that stays not a number: the law is given the last value, the command stays a number,
   and after VOT_OUTPUT_PERSIST frames the lane latches its own fault and opens its relay; the FCC
   reset takes the lane back once the input is a number again. With the real law of each lane.
 * @verifies LLR-FCS-CTL-430 LLR-FCS-ENG-002 LLR-FCS-ENG-001 HLR-FCS-432 HLR-FCS-016 */
static void t_law_input_nan_persists(void)
{
    const uint32_t persist = FCS_FRAMES(50u);
    msg_health_to_fcs_t h;
    fcs_p0_t *p0;
    unsigned l, a;
    uint32_t k;

    for (l = 0u; l < HAL_LANES; l++) {
        UT_EQ(lb_init((uint8_t)l, false), AZOS_OK);
        p0 = P0();
        memset(&h, 0, sizeof(h));
        h.pbit = (uint8_t)BIT_PASS;
        h.act_solo = FCS_ACT_SOLO_NONE;
        for (k = 0u; k < (4u * persist); k++) {
            const bool bad = (k >= persist) && (k < (3u * persist));
            li_sources(p0, LM_NORMAL, k);
            if (bad) {
                p0->nav.phi = NAN;
            }
            UT_EQ(lb_write(PORT_HEALTH_TO_FCS, &h, (uint16_t)sizeof(h)), AZOS_OK);
            lb_as(PART_FCS);
            fcs_proc_claw(&LB.lane);
            fcs_proc_output(&LB.lane);
            for (a = 0u; a < HAL_ACTS; a++) {
                UT_ASSERT(isfinite(LB.act.pos[a]));
                UT_ASSERT(isfinite(LB.act.mce[a].pos));
            }
            /* engaged until the 8th frame in a row, open from that frame on */
            UT_EQ(p0->own_fault, k >= ((2u * persist) - 1u));
            UT_EQ(LB.act.engage, k < ((2u * persist) - 1u));
        }
        UT_EQ(p0->state, LS_FAILED);
        UT_EQ(p0->in_nan_seen, (unsigned)CLI_PHI + 1u);
        h.reset_count = 1u;
        UT_EQ(lb_write(PORT_HEALTH_TO_FCS, &h, (uint16_t)sizeof(h)), AZOS_OK);
        li_sources(p0, LM_NORMAL, k);
        fcs_proc_claw(&LB.lane);
        fcs_proc_output(&LB.lane);
        UT_EQ(p0->own_fault, false);
        UT_EQ(p0->in_nan_seen, 0);
        UT_EQ(p0->state, LS_OPERATE);
        UT_EQ(LB.act.engage, true);
    }
}

/* ---- The guidance: filters and flight-management commands (review R1-007, question 8) --------- */

/** A lane on the bench flying in NORMAL law with valid navigation, for the guidance process. */
static fcs_p0_t *guid_start(bool fwd)
{
    fcs_p0_t *p0;
    UT_EQ(lb_init(0u, false), AZOS_OK);
    p0 = P0();
    p0->phase = fwd ? PH_FORWARD_FLIGHT : PH_HOVER;
    p0->guid.law = LAW_NORMAL;
    p0->v.wow = false;
    p0->fwd_mode = fwd;
    p0->v.ok[SG_AIR] = true;
    p0->v.air.ias = fwd ? 40.0f : 5.0f;
    p0->v.nr = 100.0f;
    p0->v.inc.coll = 0.5f;
    p0->nav.vel_ok = true;
    p0->nav.alt_ok = true;
    p0->nav.att_ok = true;
    p0->nav.tas_ok = true;
    p0->nav.tas = fwd ? 40.0f : 5.0f;
    p0->nav.vx = fwd ? 42.0f : 6.0f;
    p0->nav.vn = p0->nav.vx;
    p0->nav.gs = p0->nav.vx;
    p0->nav.alt = 300.0f;
    p0->nav.ay = 0.3f;
    p0->eng.tq_margin = 50.0f;
    lb_as(PART_FCS);
    return p0;
}

/* @verifies LLR-FCS-GUI-430 LLR-FCS-GUI-431 LLR-FCS-GUI-432 LLR-FCS-GUI-433 LLR-FCS-GUI-434 HLR-FCS-432 */
static void t_guidance_nan(void)
{
    fcs_p0_t *p0;
    unsigned k;

    /* the tail-wind filter: one sample that is not a number, and the filter starts again from 0
       (before: it stayed NaN for the rest of the flight) */
    p0 = guid_start(false);
    for (k = 0u; k < 200u; k++) {
        fcs_proc_guidance(&LB.lane);
    }
    UT_ASSERT(p0->tail_f > 0.1f);
    p0->nav.vx = NAN;
    fcs_proc_guidance(&LB.lane);
    UT_NEAR(p0->tail_f, 0.0, 0.0);
    p0->nav.vx = 6.0f;
    for (k = 0u; k < 200u; k++) {
        fcs_proc_guidance(&LB.lane);
    }
    UT_ASSERT(p0->tail_f > 0.1f);

    /* a measured velocity that is not a number moves neither the velocity integrator (before: to
       the low end of its range, in one frame) nor the attitude command to a limit */
    p0 = guid_start(false);
    for (k = 0u; k < 30u; k++) {
        fcs_proc_guidance(&LB.lane);
    }
    {
        const float vi = p0->vx_int;
        const float th = p0->guid.theta_cmd;
        UT_ASSERT(fabsf(vi) < (GUI_VINT_MAX - 0.01f));
        p0->nav.vx = NAN;
        p0->nav.vy = NAN;
        fcs_proc_guidance(&LB.lane);
        UT_NEAR(p0->vx_int, vi, 0.0);
        UT_NEAR(p0->vy_int, 0.0, 1e-6);
        UT_ASSERT(isfinite(p0->guid.vx_cmd));
        UT_NEAR(p0->guid.theta_cmd, th, 0.05);
        UT_ASSERT(isfinite(p0->guid.phi_cmd));
    }

    /* the lateral specific force of the turn coordination, likewise, and its yaw-rate command */
    p0 = guid_start(true);
    for (k = 0u; k < 200u; k++) {
        fcs_proc_guidance(&LB.lane);
    }
    UT_ASSERT(p0->ay_f > 0.05f);
    UT_ASSERT(isfinite(p0->guid.r_cmd));
    p0->nav.ay = INFINITY;
    fcs_proc_guidance(&LB.lane);
    UT_NEAR(p0->ay_f, 0.0, 0.0);
    UT_ASSERT(isfinite(p0->guid.r_cmd));
    p0->nav.ay = 0.3f;
    for (k = 0u; k < 200u; k++) {
        fcs_proc_guidance(&LB.lane);
    }
    UT_ASSERT(p0->ay_f > 0.05f);
    /* a speed that is not a number is taken as the least speed of the turn coordination */
    p0->nav.phi = 0.2f;
    p0->nav.tas = NAN;
    fcs_proc_guidance(&LB.lane);
    UT_ASSERT(isfinite(p0->guid.r_cmd));
    UT_NEAR(p0->guid.r_cmd, ((FCS_G * sinf(0.2f)) + p0->ay_f) / GUI_V_COORD_MIN, 1e-4);

    /* the flight management's lateral commands are used only while all of them are numbers */
    p0 = guid_start(true);
    p0->ap = AP_FMS;
    p0->fms.cmd.lat = true;
    p0->fms.cmd.spd_cmd = 40.0f;
    p0->fms.cmd.phi_cmd = 0.1f;
    p0->fms.cmd.psi_cmd = 1.0f;
    fcs_proc_guidance(&LB.lane);
    UT_NEAR(p0->guid.phi_cmd, 0.1, 1e-6);           /* the FMS bank command */
    p0->fms.cmd.phi_cmd = NAN;
    fcs_proc_guidance(&LB.lane);
    UT_ASSERT(isfinite(p0->guid.phi_cmd));
    UT_ASSERT(fabsf(p0->guid.phi_cmd - 0.1f) > 0.01f); /* not the FMS command any more */
    p0->fms.cmd.phi_cmd = 0.1f;
    p0->fms.cmd.spd_cmd = INFINITY;
    fcs_proc_guidance(&LB.lane);
    UT_ASSERT(isfinite(p0->spd_ref));
    UT_ASSERT(fabsf(p0->guid.phi_cmd - 0.1f) > 0.01f);
    /* and its vertical command likewise */
    p0 = guid_start(false);
    p0->ap = AP_FMS;
    p0->fms.cmd.vert = true;
    p0->fms.cmd.hdot_cmd = 1.5f;
    p0->fms.cmd.alt_tgt = 400.0f;
    fcs_proc_guidance(&LB.lane);
    UT_NEAR(p0->guid.hdot_cmd, 1.5, 1e-6);
    UT_NEAR(p0->alt_ref, 400.0, 1e-4);
    p0->fms.cmd.alt_tgt = NAN;
    fcs_proc_guidance(&LB.lane);
    UT_ASSERT(isfinite(p0->alt_ref));
    UT_ASSERT(isfinite(p0->guid.hdot_cmd));
    UT_ASSERT(fabsf(p0->guid.hdot_cmd - 1.5f) > 0.1f);
    p0->fms.cmd.alt_tgt = 400.0f;
    p0->fms.cmd.hdot_cmd = NAN;
    fcs_proc_guidance(&LB.lane);
    UT_ASSERT(isfinite(p0->guid.hdot_cmd));
}

/* The vertical filter of the navigation: an estimate that is not a number is set to the reference
   and the filter starts again (before: altitude and vertical speed stayed NaN, and with them an
   input of every lane's control law).
 * @verifies LLR-FCS-NAV-430 HLR-FCS-432 */
static void t_nav_vertical_nan(void)
{
    fcs_p0_t *p0;
    unsigned k, which;

    for (which = 0u; which < 2u; which++) {
        UT_EQ(lb_init(0u, false), AZOS_OK);
        p0 = P0();
        p0->v.ok[SG_GNSS] = true;
        p0->v.gnss.alt = 250.0f;
        p0->v.gnss.vel_d = -1.0f;
        lb_as(PART_FCS);
        for (k = 0u; k < 50u; k++) {
            fcs_proc_nav(&LB.lane);
        }
        UT_EQ(p0->nav.alt_ok, true);
        UT_NEAR(p0->nav.alt, 250.0, 1.0);
        UT_NEAR(p0->nav.hdot, 1.0, 0.1);
        UT_EQ(p0->navf.faults & NF_RESET, 0);
        if (which == 0u) {
            p0->hdot_f = NAN;
        } else {
            p0->alt_f = INFINITY;
        }
        fcs_proc_nav(&LB.lane);
        UT_NEAR(p0->nav.alt, 250.0, 1e-3);          /* the reference, in the same frame */
        UT_NEAR(p0->nav.hdot, 1.0, 1e-3);
        fcs_proc_nav(&LB.lane);
        UT_ASSERT((p0->navf.faults & NF_RESET) != 0u); /* reported */
        for (k = 0u; k < 50u; k++) {
            fcs_proc_nav(&LB.lane);
            UT_ASSERT(isfinite(p0->nav.alt) && isfinite(p0->nav.hdot));
        }
        UT_EQ(p0->nav.alt_ok, true);
        UT_NEAR(p0->nav.alt, 250.0, 1.0);
        UT_NEAR(p0->nav.hdot, 1.0, 0.1);
    }
}

/* The inceptors of a lane: a sample that is not a number makes this lane's inceptors invalid in its
   message (before: the limit of the conditioning made it full deflection, -1.0, marked valid, and
   two such lanes carried the vote).
 * @verifies LLR-FCS-CND-430 HLR-FCS-432 */
static void t_input_stick_nan(void)
{
    const uint16_t bit = (uint16_t)(1u << SG_INCEPT);
    uint16_t valid0;
    unsigned which, k;

    for (which = 0u; which < 4u; which++) {
        UT_EQ(lb_init(0u, false), AZOS_OK);
        LB.inc.lon = 0.2f;
        LB.inc.lat = -0.1f;
        LB.inc.ped = 0.1f;
        LB.inc.coll = 0.6f;
        lb_as(PART_FCS);
        for (k = 0u; k < 200u; k++) {
            fcs_proc_input(&LB.lane);
        }
        UT_ASSERT((P0()->own_sens.valid & bit) != 0u);
        UT_NEAR(P0()->own_sens.inc.lon, 0.2, 1e-3);
        UT_NEAR(P0()->own_sens.inc.coll, 0.6, 1e-3);
        valid0 = P0()->own_sens.valid;
        if (which == 0u) {
            LB.inc.lon = NAN;
        } else if (which == 1u) {
            LB.inc.lat = INFINITY;
        } else if (which == 2u) {
            LB.inc.ped = NAN;
        } else {
            LB.inc.coll = -INFINITY;
        }
        for (k = 0u; k < 20u; k++) {
            fcs_proc_input(&LB.lane);
            if (k == 0u) {
                /* the first such sample is one of the last three: their median may still be a number
                   (the spike filter), and then the inceptors are valid and where they were */
                if ((P0()->own_sens.valid & bit) != 0u) {
                    UT_NEAR(P0()->own_sens.inc.lon, 0.2, 1e-3);
                    UT_NEAR(P0()->own_sens.inc.lat, -0.1, 1e-3);
                    UT_NEAR(P0()->own_sens.inc.ped, 0.1, 1e-3);
                    UT_NEAR(P0()->own_sens.inc.coll, 0.6, 1e-3);
                }
            } else {
                UT_EQ(P0()->own_sens.valid, valid0 & (uint16_t)~bit); /* invalid, and only the inceptors */
            }
        }
        /* a number again: valid again, and the filters start from the sample (no step from a limit) */
        LB.inc.lon = 0.2f;
        LB.inc.lat = -0.1f;
        LB.inc.ped = 0.1f;
        LB.inc.coll = 0.6f;
        for (k = 0u; k < 4u; k++) {
            fcs_proc_input(&LB.lane);
        }
        UT_ASSERT((P0()->own_sens.valid & bit) != 0u);
        UT_NEAR(P0()->own_sens.inc.lon, 0.2, 1e-3);
        UT_NEAR(P0()->own_sens.inc.lat, -0.1, 1e-3);
        UT_NEAR(P0()->own_sens.inc.ped, 0.1, 1e-3);
        UT_NEAR(P0()->own_sens.inc.coll, 0.6, 1e-3);
    }
}

void suite_lane_vote(void);
void suite_lane_vote(void)
{
    static const ut_case_t cases[] = {
        { "lane votes: sensor group vote, who takes part and who is latched", t_vote_group },
        { "lane votes: the sensor vote follows the receive", t_vote_after_receive },
        { "lane votes: output vote of the commands", t_out_vote },
        { "lane votes: link monitor and the ballots", t_out_monitor_links },
        { "lane votes: command monitor, persistence and rotor-stopped phases", t_out_monitor_commands },
        { "lane votes: engagement and the relay", t_engage },
        { "lane votes: self-detected faults and the FCC reset", t_self_fault_and_reset },
        { "lane votes: output wrap-around", t_wrap },
        { "lane votes: control law equalised and servo tracking", t_out_equalize_law },
        { "lane votes: guidance equalised while not engaged", t_out_equalize_guidance },
        { "lane votes: ports read and the servo command written", t_out_ports_and_command },
        { "lane votes: what the output process publishes", t_out_publish },
        { "lane votes: a command that is not a number, three lanes, each lane in turn", t_nan_command_three },
        { "lane votes: a command that is not a number, two lanes engaged", t_nan_command_two },
        { "lane votes: an integrator or a guidance state that is not a number", t_nan_integrator },
        { "lane votes: no command that is a number, the last one held for less than 50 ms", t_nan_hold },
        { "lane votes: a tactile cue that is not a number", t_nan_cue },
        { "lane votes: a link ballot withdrawn after 1 s, two gaps apart vote nobody out", t_ballot_link_rule },
        { "lane votes: ballots and values that are not numbers recorded for maintenance", t_vote_fault_records },
        { "control laws: each input not a number in turn, lanes A and C only and all three", t_law_input_nan },
        { "control laws: an input that stays not a number takes the lane out", t_law_input_nan_persists },
        { "guidance: filters and flight-management commands that are not numbers", t_guidance_nan },
        { "navigation: a vertical estimate that is not a number starts the filter again", t_nav_vertical_nan },
        { "input conditioning: an inceptor sample that is not a number makes the inceptors invalid", t_input_stick_nan },
    };
    (void)ut_run("lane votes on the bench", cases, UT_COUNT(cases));
}
