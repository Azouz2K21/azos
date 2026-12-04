/**
 * @file test_mon.c
 * @brief Unit tests of the lane monitor (apps/monitor): its link frames, its law and unmixing in
 *        integers, its self-tests, the checks of its inputs and read-back, its arming and masks,
 *        the band with its debounce, the relay, the reset on the ground, fail passive, the fault
 *        records, and the independence of its source.
 */
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "mon.h"
#include "mon_link.h"
#include "ut.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846 /* not in strict C99 <math.h> (glibc) */
#endif

#define MON_FILE_ID 99u /* the file of the records this test writes itself */

static mon_t M;
static mon_io_t IO;
static int g_servo[MON_ACTS];      /* commands the channels took, Q15 */
static unsigned g_flags[MON_ACTS]; /* their tap flags */
static unsigned g_ctr[MON_ACTS];   /* lane command counters */
static bool g_tap[MON_ACTS];       /* the channel sends its tap frame */
static bool g_relay_follows;       /* the relay follows its coils */
static bool g_ctr_live;            /* the lanes send new commands */

/* ---- Helpers ---------------------------------------------------------------------------------- */

static int q15(double v)
{
    return (int)lrint(v * (double)MON_Q15_ONE);
}

/** The commands a lane sends for these axes, through the lanes' swashplate mixing. */
static void command(double coll, double lon, double lat, double ped)
{
    double z0 = 0.6 * (2.0 * coll - 1.0);
    g_servo[MON_ACT_FWD] = q15(z0 - 0.4 * lon);
    g_servo[MON_ACT_LEFT] = q15(z0 + 0.4 * lat);
    g_servo[MON_ACT_RIGHT] = q15(z0 - 0.4 * lat);
    g_servo[MON_ACT_TAIL] = q15(ped);
}

static void sticks(double coll, double lon, double lat, double ped)
{
    IO.incept[MON_AX_COLL] = (azos_s16)lrint(coll * MON_INCEPT_FS);
    IO.incept[MON_AX_LON] = (azos_s16)lrint(lon * MON_INCEPT_FS);
    IO.incept[MON_AX_LAT] = (azos_s16)lrint(lat * MON_INCEPT_FS);
    IO.incept[MON_AX_PED] = (azos_s16)lrint(ped * MON_INCEPT_FS);
}

/** Body rates, deg/s. */
static void rates(double p, double q, double r)
{
    IO.gyro[MON_GYRO_P] = (azos_s16)lrint(p * MON_GYRO_LSB_PER_DPS);
    IO.gyro[MON_GYRO_Q] = (azos_s16)lrint(q * MON_GYRO_LSB_PER_DPS);
    IO.gyro[MON_GYRO_R] = (azos_s16)lrint(r * MON_GYRO_LSB_PER_DPS);
}

static void tap(int a)
{
    mon_tap_frame_t t;
    t.act = (azos_u8)a;
    t.ctr = (azos_u8)(g_ctr[a] & MON_TAP_CTR_MASK);
    t.flags = (azos_u8)g_flags[a];
    t.cmd = (azos_s16)g_servo[a];
    mon_tap_encode(&t, IO.rx[a]);
    IO.rx_count[a]++;
}

/** One frame: new sensor samples, a tap frame from each channel, the monitor, the relay. */
static void frame(void)
{
    int a;
    IO.gyro_rx++;
    IO.gyro_seq++;
    IO.incept_rx++;
    IO.incept_ref = (azos_s16)((IO.incept_ref == MON_INCEPT_REF_LO) ? MON_INCEPT_REF_HI : MON_INCEPT_REF_LO);
    IO.osc = (azos_u16)(IO.osc + MON_OSC_PER_FRAME);
    for (a = 0; a < MON_ACTS; a++) {
        if (g_ctr_live) g_ctr[a]++;
        if (g_tap[a]) tap(a);
    }
    mon_step(&M);
    if (g_relay_follows) {
        if ((IO.dout & MON_DOUT_TRIP) != 0u) {
            IO.din = (azos_u8)(IO.din | MON_DIN_OPEN);
        } else if ((IO.dout & MON_DOUT_CLOSE) != 0u) {
            IO.din = (azos_u8)(IO.din & ~MON_DIN_OPEN);
        }
    }
}

static void frames(unsigned n)
{
    while (n-- > 0u) frame();
}

/** Run until tripped or n frames; returns the frames run. */
static unsigned until_trip(unsigned n)
{
    unsigned i;
    for (i = 0; i < n && !M.tripped; i++) frame();
    return i;
}

/** A monitor started in the air (no relay test), the aircraft trimmed, every channel driven. */
static void start(unsigned din)
{
    int a;
    memset(&IO, 0, sizeof(IO));
    memset(&M, 0, sizeof(M));
    sticks(0.5, 0.0, 0.0, 0.0);
    rates(0.0, 0.0, 0.0);
    command(0.5, 0.0, 0.0, 0.0);
    for (a = 0; a < MON_ACTS; a++) {
        g_flags[a] = MON_TAP_F_DRIVEN;
        g_tap[a] = true;
        g_ctr[a] = 0u;
    }
    g_relay_follows = true;
    g_ctr_live = true;
    IO.din = (azos_u8)din;
    mon_init(&M, &IO);
}

/** In the air, past the power-up test, the arming time and the settling: every axis checked. */
static void armed(void)
{
    start(0u);
    frames(MON_PBIT_FRAMES + MON_AIR_FRAMES + MON_SETTLE_FRAMES + 4u);
}

static bool all_watched(void)
{
    return M.watched[0] && M.watched[1] && M.watched[2] && M.watched[3] && M.settle[0] == 0u;
}

static mon_sts_frame_t status(void)
{
    mon_sts_frame_t s;
    memset(&s, 0, sizeof(s));
    UT_ASSERT(mon_sts_decode(IO.tx, &s));
    return s;
}

/** The last fault record. */
static const mon_fault_rec_t *last_rec(void)
{
    return &M.log[(M.log_head + MON_LOG_N - 1u) % MON_LOG_N];
}

/* ---- Link frames ------------------------------------------------------------------------------ */

/* @verifies LLR-MON-LNK-001 LLR-MON-LNK-002 LLR-MON-LNK-003 LLR-MON-LNK-004 LLR-MON-LNK-005 HLR-MON-004 HLR-MON-013 */
static void t_link(void)
{
    static const azos_u8 k_check[] = { '1', '2', '3', '4', '5', '6', '7', '8', '9' };
    mon_tap_frame_t t = { 3u, 9u, MON_TAP_F_DRIVEN, -12345 }, r;
    mon_sts_frame_t s = { 200u, MON_STS_F_OK | 0x0Fu }, q;
    azos_u8 f[MON_TAP_BYTES], g[MON_STS_BYTES];
    unsigned i, b;
    /* CRC-8/AUTOSAR-H2F check value without the final inversion: 0xDF ^ 0xFF = 0x20 */
    UT_EQ(mon_crc8(k_check, sizeof(k_check)), 0x20u);
    UT_EQ(mon_crc8(k_check, 0u), MON_CRC_INIT);
    mon_tap_encode(&t, f);
    memset(&r, 0, sizeof(r));
    UT_ASSERT(mon_tap_decode(f, &r));
    UT_ASSERT(r.act == 3u && r.ctr == 9u && r.flags == MON_TAP_F_DRIVEN && r.cmd == -12345);
    UT_EQ(f[0], MON_SYNC_TAP);
    UT_EQ(f[MON_TAP_O_CMD], 0xCFu); /* -12345 = 0xCFC7, most significant byte first */
    UT_EQ(f[MON_TAP_O_CMD + 1u], 0xC7u);
    for (i = 0; i < MON_TAP_BYTES; i++) {
        for (b = 0; b < 8u; b++) {
            azos_u8 e[MON_TAP_BYTES];
            memcpy(e, f, sizeof(e));
            e[i] ^= (azos_u8)(1u << b);
            memset(&r, 0x5A, sizeof(r));
            UT_ASSERT(!mon_tap_decode(e, &r));
            UT_EQ(r.act, 0x5Au); /* left as it was */
        }
    }
    t.act = 4u; /* beyond the four actuators */
    mon_tap_encode(&t, f);
    UT_ASSERT(!mon_tap_decode(f, &r));
    mon_sts_encode(&s, g);
    UT_ASSERT(mon_sts_decode(g, &q));
    UT_ASSERT(q.seq == 200u && q.flags == (MON_STS_F_OK | 0x0Fu));
    UT_EQ(g[0], MON_SYNC_STS);
    for (i = 0; i < MON_STS_BYTES; i++) {
        for (b = 0; b < 8u; b++) {
            azos_u8 e[MON_STS_BYTES];
            memcpy(e, g, sizeof(e));
            e[i] ^= (azos_u8)(1u << b);
            UT_ASSERT(!mon_sts_decode(e, &q));
        }
    }
}

/* ---- Law, unmixing, median -------------------------------------------------------------------- */

/* @verifies LLR-MON-LAW-001 LLR-MON-LAW-002 LLR-MON-LAW-003 LLR-MON-SEN-001 HLR-MON-006 */
static void t_law(void)
{
    azos_s32 st[MON_AXES] = { 0, 0, 0, 0 }, rt[MON_GYROS] = { 0, 0, 0 }, ax[MON_AXES], sv[MON_ACTS];
    static const azos_s32 k_med[][MON_MEDIAN_N] = { { 1, 2, 3 }, { 3, 2, 1 }, { 2, 3, 1 }, { -5, 7, 7 }, { 0, 0, 0 }, { -9, -2, -4 } };
    static const azos_s32 k_med_exp[] = { 2, 2, 2, 7, 0, -4 };
    double c, x, y, p;
    int worst = 0;
    unsigned i;
    /* lever down, everything else centred: collective 0, the pedal takes the feed-forward */
    mon_law(st, rt, ax);
    UT_EQ(ax[MON_AX_COLL], 0);
    UT_EQ(ax[MON_AX_LON], 0);
    UT_NEAR(ax[MON_AX_PED] / (double)MON_Q15_ONE, 0.6 * 0.5, 0.002);
    /* full stick: 0.6 of the axis */
    st[MON_AX_COLL] = MON_INCEPT_FS / 2;
    st[MON_AX_LON] = MON_INCEPT_FS;
    st[MON_AX_LAT] = -MON_INCEPT_FS;
    st[MON_AX_PED] = MON_INCEPT_FS;
    mon_law(st, rt, ax);
    UT_NEAR(ax[MON_AX_COLL] / (double)MON_Q15_ONE, 0.5, 0.001);
    UT_NEAR(ax[MON_AX_LON] / (double)MON_Q15_ONE, 0.6, 0.002);
    UT_NEAR(ax[MON_AX_LAT] / (double)MON_Q15_ONE, -0.6, 0.002);
    UT_NEAR(ax[MON_AX_PED] / (double)MON_Q15_ONE, 0.6, 0.002);
    /* rate damping: 0.5, 0.3, 0.5 s/rad at 50 deg/s */
    memset(st, 0, sizeof(st));
    st[MON_AX_COLL] = MON_INCEPT_FS / 2;
    rt[MON_GYRO_P] = rt[MON_GYRO_Q] = rt[MON_GYRO_R] = 50 * MON_GYRO_LSB_PER_DPS;
    mon_law(st, rt, ax);
    UT_NEAR(ax[MON_AX_LON] / (double)MON_Q15_ONE, 0.5 * 50.0 * M_PI / 180.0, 0.002);
    UT_NEAR(ax[MON_AX_LAT] / (double)MON_Q15_ONE, -0.3 * 50.0 * M_PI / 180.0, 0.002);
    UT_NEAR(ax[MON_AX_PED] / (double)MON_Q15_ONE, -0.5 * 50.0 * M_PI / 180.0, 0.002);
    /* the unmixing undoes the lanes' mixing over the travel, to a few counts */
    for (c = 0.0; c <= 1.0; c += 0.125) {
        for (x = -1.0; x <= 1.0; x += 0.25) {
            for (y = -1.0; y <= 1.0; y += 0.25) {
                for (p = -1.0; p <= 1.0; p += 1.0) {
                    double z0 = 0.6 * (2.0 * c - 1.0);
                    int d;
                    sv[MON_ACT_FWD] = q15(z0 - 0.4 * x);
                    sv[MON_ACT_LEFT] = q15(z0 + 0.4 * y);
                    sv[MON_ACT_RIGHT] = q15(z0 - 0.4 * y);
                    sv[MON_ACT_TAIL] = q15(p);
                    if (abs(sv[0]) > MON_Q15_ONE || abs(sv[1]) > MON_Q15_ONE || abs(sv[2]) > MON_Q15_ONE) continue;
                    mon_unmix(sv, ax);
                    d = abs(ax[MON_AX_COLL] - q15(c));
                    d = (abs(ax[MON_AX_LON] - q15(x)) > d) ? abs(ax[MON_AX_LON] - q15(x)) : d;
                    d = (abs(ax[MON_AX_LAT] - q15(y)) > d) ? abs(ax[MON_AX_LAT] - q15(y)) : d;
                    d = (abs(ax[MON_AX_PED] - q15(p)) > d) ? abs(ax[MON_AX_PED] - q15(p)) : d;
                    worst = (d > worst) ? d : worst;
                }
            }
        }
    }
    UT_ASSERT(worst <= 4);
    /* limited to the travel */
    sv[MON_ACT_FWD] = -MON_Q15_ONE;
    sv[MON_ACT_LEFT] = sv[MON_ACT_RIGHT] = MON_Q15_ONE;
    sv[MON_ACT_TAIL] = 0;
    mon_unmix(sv, ax);
    UT_EQ(ax[MON_AX_COLL], MON_Q15_ONE);
    UT_EQ(ax[MON_AX_LON], MON_Q15_ONE);
    for (i = 0; i < sizeof(k_med_exp) / sizeof(k_med_exp[0]); i++) {
        UT_EQ(mon_median(k_med[i]), k_med_exp[i]);
    }
}

/* ---- Self-tests ------------------------------------------------------------------------------- */

/* @verifies LLR-MON-BIT-001 LLR-MON-BIT-002 LLR-MON-BIT-003 LLR-MON-BIT-004 HLR-MON-011 HLR-MON-012 */
static void t_self_test(void)
{
    unsigned i;
    start(0u);
    frames(MON_PBIT_FRAMES - 1u);
    UT_EQ(M.state, MON_ST_PBIT);
    UT_ASSERT(!M.ok && (status().flags & MON_STS_F_OK) == 0u);
    frame();
    UT_EQ(M.state, MON_ST_RUN);
    UT_ASSERT(M.ok && !M.kat_fail && (status().flags & MON_STS_F_OK) != 0u);
    /* one late frame now and then is not a clock failure */
    for (i = 0; i < 50u; i++) {
        IO.osc = (azos_u16)(IO.osc + MON_OSC_TOL * 2u);
        frames(3u);
    }
    UT_ASSERT(!M.clock_fail && M.state == MON_ST_RUN);
    /* a frame clock 20 % fast: failed in MON_CLOCK_FRAMES frames, latched */
    for (i = 0; i < MON_CLOCK_FRAMES; i++) {
        UT_ASSERT(!M.clock_fail);
        IO.osc = (azos_u16)(IO.osc - MON_OSC_PER_FRAME / 5u);
        frame();
    }
    UT_ASSERT(M.clock_fail && M.state == MON_ST_FAILED && !M.ok);
    UT_ASSERT(mon_fault_active(&M, MON_FLT_CLOCK));
    frames(100u);
    UT_ASSERT(M.state == MON_ST_FAILED && !M.ok && (status().flags & MON_STS_F_OK) == 0u);
    /* a clock failure in the power-up test: never RUN */
    start(0u);
    for (i = 0; i < MON_PBIT_FRAMES + 10u; i++) {
        IO.osc = (azos_u16)(IO.osc + MON_OSC_PER_FRAME / 4u);
        frame();
    }
    UT_ASSERT(M.state == MON_ST_FAILED && !M.ok);
}

/* ---- Sensors ---------------------------------------------------------------------------------- */

/* @verifies LLR-MON-SEN-002 LLR-MON-SEN-003 LLR-MON-SEN-004 LLR-MON-SEN-005 HLR-MON-003 */
static void t_sensors(void)
{
    unsigned i;
    azos_s16 keep;
    armed();
    UT_ASSERT(M.gyro.ok && M.incept.ok && M.ok);
    /* gyros stale: no new message for MON_STALE_FRAMES frames */
    for (i = 0; i < MON_STALE_FRAMES; i++) {
        UT_ASSERT(M.gyro.ok);
        IO.gyro_rx--; /* the receiver takes nothing */
        IO.gyro_seq--;
        frame();
    }
    UT_ASSERT(!M.gyro.ok && !M.ok && mon_fault_active(&M, MON_FLT_GYRO_STALE));
    frame();
    UT_ASSERT(M.gyro.ok && M.ok && !mon_fault_active(&M, MON_FLT_GYRO_STALE));
    /* gyro messages repeating: the sequence number of the unit stuck */
    for (i = 0; i < MON_GYRO_FROZEN_FRAMES; i++) {
        UT_ASSERT(M.gyro.ok);
        IO.gyro_seq--;
        frame();
    }
    UT_ASSERT(!M.gyro.ok && mon_fault_active(&M, MON_FLT_GYRO_FROZEN));
    frame();
    UT_ASSERT(M.gyro.ok);
    /* at the end of the range, and the unit's own status */
    IO.gyro[MON_GYRO_R] = (azos_s16)MON_GYRO_SAT;
    frame();
    UT_ASSERT(!M.gyro.ok && mon_fault_active(&M, MON_FLT_GYRO_RANGE) && last_rec()->detail == MON_GYRO_R);
    IO.gyro[MON_GYRO_R] = 0;
    IO.gyro_status = 4u;
    frame();
    UT_ASSERT(!M.gyro.ok && mon_fault_active(&M, MON_FLT_GYRO_STATUS) && last_rec()->detail == 4u);
    IO.gyro_status = 0u;
    frame();
    UT_ASSERT(M.gyro.ok && !mon_fault_active(&M, MON_FLT_GYRO_STATUS));
    /* a single wild sample is removed by the median: no jump */
    keep = IO.gyro[MON_GYRO_Q];
    IO.gyro[MON_GYRO_Q] = 20000;
    frame();
    IO.gyro[MON_GYRO_Q] = keep;
    frames(3u);
    UT_ASSERT(M.gyro.ok && !M.gyro_jump);
    /* after a gap the first samples are not compared: a lane restarted while the aircraft turned */
    for (i = 0; i < 10u; i++) {
        IO.gyro_rx--;
        IO.gyro_seq--;
        frame();
    }
    rates(0.0, 30.0, 0.0);
    frames(5u);
    UT_ASSERT(M.gyro.ok && !M.gyro_jump);
    /* a gyro that jumps and stays (a hardover inside the range): latched */
    rates(0.0, 30.0 + 2.0 * MON_GYRO_STEP_MAX / (double)MON_GYRO_LSB_PER_DPS, 0.0);
    frames(3u);
    UT_ASSERT(M.gyro_jump && !M.gyro.ok && mon_fault_active(&M, MON_FLT_GYRO_JUMP) && last_rec()->detail == MON_GYRO_Q);
    rates(0.0, 0.0, 0.0);
    frames(200u);
    UT_ASSERT(M.gyro_jump && !M.ok);

    /* inceptors: stale, a converter repeating its conversion, the reference off, beyond travel */
    armed();
    for (i = 0; i < MON_STALE_FRAMES; i++) {
        IO.incept_rx--;
        IO.incept_ref = (azos_s16)((IO.incept_ref == MON_INCEPT_REF_LO) ? MON_INCEPT_REF_HI : MON_INCEPT_REF_LO);
        frame();
    }
    UT_ASSERT(!M.incept.ok && mon_fault_active(&M, MON_FLT_INCEPT_STALE));
    frame();
    UT_ASSERT(M.incept.ok);
    for (i = 0; i < MON_REF_FROZEN_FRAMES; i++) {
        IO.incept_ref = (azos_s16)((IO.incept_ref == MON_INCEPT_REF_LO) ? MON_INCEPT_REF_HI : MON_INCEPT_REF_LO);
        frame(); /* the reference stays where it was */
    }
    UT_ASSERT(!M.incept.ok && mon_fault_active(&M, MON_FLT_INCEPT_FROZEN));
    frame();
    UT_ASSERT(M.incept.ok);
    IO.incept_ref = (azos_s16)((MON_INCEPT_REF_LO + MON_INCEPT_REF_HI) / 2);
    mon_step(&M);
    UT_ASSERT(!M.incept.ok && mon_fault_active(&M, MON_FLT_INCEPT_RANGE) && last_rec()->detail == MON_DETAIL_REF);
    IO.incept_ref = (azos_s16)MON_INCEPT_REF_HI;
    frames(4u);
    UT_ASSERT(M.incept.ok);
    IO.incept[MON_AX_PED] = (azos_s16)(MON_INCEPT_FS + MON_INCEPT_TOL + 1);
    frame();
    UT_ASSERT(!M.incept.ok && last_rec()->code == MON_FLT_INCEPT_RANGE && last_rec()->detail == MON_AX_PED);
    IO.incept[MON_AX_PED] = (azos_s16)(MON_INCEPT_FS + MON_INCEPT_TOL);
    IO.incept[MON_AX_COLL] = (azos_s16)(-MON_INCEPT_TOL);
    frame();
    UT_ASSERT(M.incept.ok);
    IO.incept[MON_AX_COLL] = (azos_s16)(-MON_INCEPT_TOL - 1);
    frame();
    UT_ASSERT(!M.incept.ok);
}

/* ---- Read-back -------------------------------------------------------------------------------- */

/* @verifies LLR-MON-RBK-001 LLR-MON-RBK-002 LLR-MON-RBK-003 HLR-MON-004 HLR-MON-014 */
static void t_readback(void)
{
    unsigned i;
    armed();
    UT_EQ(M.heard, 0x0Fu);
    UT_EQ(status().flags & MON_STS_HEARD_MASK, 0x0Fu);
    /* the tail channel goes quiet: lost after MON_RB_STALE_FRAMES, only the pedal not checked */
    g_tap[MON_ACT_TAIL] = false;
    frames(MON_RB_STALE_FRAMES - 1u);
    UT_ASSERT(M.rb[MON_ACT_TAIL].valid);
    frame();
    UT_ASSERT(!M.rb[MON_ACT_TAIL].valid && mon_fault_active(&M, MON_FLT_RB_STALE) && last_rec()->detail == MON_ACT_TAIL);
    UT_EQ(status().flags & MON_STS_HEARD_MASK, 0x07u);
    UT_ASSERT(!M.watched[MON_AX_PED] && M.watched[MON_AX_LON]);
    UT_ASSERT(M.ok); /* the monitor itself can still check */
    g_tap[MON_ACT_TAIL] = true;
    frame();
    UT_ASSERT(M.rb[MON_ACT_TAIL].valid && !mon_fault_active(&M, MON_FLT_RB_STALE));
    /* a frame with a bit error is refused, and its command not used */
    g_servo[MON_ACT_LEFT] = q15(0.9);
    tap(MON_ACT_LEFT);
    IO.rx[MON_ACT_LEFT][MON_TAP_O_CMD] ^= 0x10u;
    IO.gyro_rx++;
    IO.gyro_seq++;
    IO.incept_rx++;
    IO.incept_ref = (azos_s16)((IO.incept_ref == MON_INCEPT_REF_LO) ? MON_INCEPT_REF_HI : MON_INCEPT_REF_LO);
    IO.osc = (azos_u16)(IO.osc + MON_OSC_PER_FRAME);
    mon_step(&M);
    UT_ASSERT(mon_fault_active(&M, MON_FLT_RB_CRC) && last_rec()->detail == MON_ACT_LEFT);
    UT_EQ(M.rb[MON_ACT_LEFT].hist[0], g_servo[MON_ACT_RIGHT]); /* not 0.9 */
    command(0.5, 0.0, 0.0, 0.0);
    frame();
    UT_ASSERT(!mon_fault_active(&M, MON_FLT_RB_CRC));
    /* a frame in the wrong slot is refused */
    tap(MON_ACT_FWD);
    memcpy(IO.rx[MON_ACT_RIGHT], IO.rx[MON_ACT_FWD], MON_TAP_BYTES);
    IO.rx_count[MON_ACT_RIGHT]++;
    mon_step(&M);
    UT_ASSERT(mon_fault_active(&M, MON_FLT_RB_CRC) && last_rec()->detail == MON_ACT_RIGHT);
    frame();
    /* the lane counter stuck while the lane drives: frozen after MON_RB_FROZEN_FRAMES */
    g_ctr_live = false;
    frames(MON_RB_FROZEN_FRAMES - 1u);
    UT_ASSERT(M.rb[MON_ACT_FWD].valid);
    frame();
    UT_ASSERT(!M.rb[MON_ACT_FWD].valid && mon_fault_active(&M, MON_FLT_RB_FROZEN));
    UT_EQ(status().flags & MON_STS_HEARD_MASK, 0u);
    UT_ASSERT(!M.watched[MON_AX_LON] && !M.watched[MON_AX_PED] && !M.tripped);
    g_ctr_live = true;
    frame();
    UT_ASSERT(M.rb[MON_ACT_FWD].valid);
    /* the same counter while the lane does not drive is no fault: the backup flies */
    g_ctr_live = false;
    for (i = 0; i < MON_ACTS; i++) g_flags[i] = MON_TAP_F_BACKUP;
    frames(3u * MON_RB_FROZEN_FRAMES);
    UT_ASSERT(M.rb[MON_ACT_FWD].valid && !M.rb[MON_ACT_FWD].driven && !mon_fault_active(&M, MON_FLT_RB_FROZEN));
    UT_ASSERT(!M.watched[MON_AX_LON] && !M.watched[MON_AX_PED]);
}

/* ---- Arming and masks --------------------------------------------------------------------------- */

/* @verifies LLR-MON-ARM-001 LLR-MON-ARM-002 LLR-MON-ARM-003 LLR-MON-ARM-004 LLR-MON-BND-003 HLR-MON-007
 *           HLR-MON-016 */
static void t_arming(void)
{
    unsigned i;
    /* on the ground nothing is checked, whatever the command */
    start(MON_DIN_GROUND);
    frames(MON_PBIT_FRAMES + MON_AIR_FRAMES);
    command(0.5, 0.8, 0.0, 0.0);
    frames(500u);
    UT_ASSERT(!M.tripped && !M.watched[MON_AX_LON] && M.ok);
    /* lift-off: airborne once the discrete has read so for MON_GROUND_FRAMES, checked only after
       MON_AIR_FRAMES more, then re-centred for MON_SETTLE_FRAMES */
    IO.din = 0u;
    frames(MON_GROUND_FRAMES + MON_AIR_FRAMES - 2u);
    UT_ASSERT(!M.watched[MON_AX_LON]);
    frame();
    UT_ASSERT(M.watched[MON_AX_LON] && M.settle[MON_AX_LON] > 0u);
    frames(MON_SETTLE_FRAMES + 50u);
    UT_ASSERT(all_watched() && !M.tripped); /* the offset at the start of the checks is the trim */
    /* a ground glitch in flight, every other frame and then MON_GROUND_FRAMES - 1 long: the watch
       goes on */
    for (i = 0; i < 2u * MON_GROUND_FRAMES; i++) {
        IO.din = ((i & 1u) == 0u) ? MON_DIN_GROUND : 0u;
        frame();
        UT_ASSERT(all_watched());
    }
    IO.din = MON_DIN_GROUND;
    frames(MON_GROUND_FRAMES - 1u);
    IO.din = 0u;
    frame();
    UT_ASSERT(all_watched() && M.air_count > MON_AIR_FRAMES);
    /* on the ground for MON_GROUND_FRAMES: the arming starts again */
    IO.din = MON_DIN_GROUND;
    frames(MON_GROUND_FRAMES);
    IO.din = 0u;
    frame();
    UT_ASSERT(!M.watched[MON_AX_LON]);
    frames(MON_GROUND_FRAMES + MON_AIR_FRAMES + MON_SETTLE_FRAMES);
    UT_ASSERT(all_watched());
    /* DIRECT LAW switch: MON_MASK_LAW_FRAMES without checks, then re-centred */
    IO.din = MON_DIN_DIRECT;
    frame();
    UT_ASSERT(!M.watched[MON_AX_COLL] && M.mask_count > 0u);
    command(0.5, 0.0, 0.0, 0.0); /* the law changes the command by a lot */
    frames(MON_MASK_LAW_FRAMES - 2u);
    UT_ASSERT(!M.watched[MON_AX_COLL]);
    frames(2u + MON_SETTLE_FRAMES + 4u);
    UT_ASSERT(all_watched() && !M.tripped);
    IO.din = 0u;
    frame();
    UT_ASSERT(!M.watched[MON_AX_COLL]);
    frames(MON_MASK_LAW_FRAMES + MON_SETTLE_FRAMES + 4u);
    UT_ASSERT(all_watched());
    /* a channel not driven by the lane: the axes made of it are not checked */
    g_flags[MON_ACT_LEFT] = 0u;
    frame();
    UT_ASSERT(!M.watched[MON_AX_COLL] && !M.watched[MON_AX_LON] && !M.watched[MON_AX_LAT] && M.watched[MON_AX_PED]);
    command(0.5, 0.9, 0.9, 0.0);
    frames(200u);
    UT_ASSERT(!M.tripped);
    g_flags[MON_ACT_LEFT] = MON_TAP_F_DRIVEN;
    frame();
    UT_ASSERT(M.watched[MON_AX_LON] && M.settle[MON_AX_LON] > 0u); /* the mask of engagement */
    frames(MON_SETTLE_FRAMES + 100u);
    UT_ASSERT(!M.tripped);
    /* a monitor not able to check checks nothing */
    for (i = 0; i < MON_STALE_FRAMES; i++) {
        IO.incept_rx--;
        frame();
    }
    UT_ASSERT(!M.ok && !M.watched[MON_AX_PED]);
}

/* ---- Band, debounce, trip ----------------------------------------------------------------------- */

/* @verifies LLR-MON-BND-001 LLR-MON-BND-002 LLR-MON-BND-004 LLR-MON-BND-005 LLR-MON-BND-006 LLR-MON-BND-007 LLR-MON-OUT-001 LLR-MON-OUT-002 HLR-MON-005 HLR-MON-008 */
static void t_band(void)
{
    double band = MON_BAND_LON / (double)MON_Q15_ONE;
    unsigned n, i;
    armed();
    UT_ASSERT(all_watched() && !M.tripped);
    /* a step beyond the band trips in MON_TRIP_FRAMES (plus the median and filter) */
    command(0.5, -(band + 0.08), 0.0, 0.0);
    n = until_trip(200u);
    UT_ASSERT(M.tripped && n >= MON_TRIP_FRAMES && n <= MON_TRIP_FRAMES + 4u);
    UT_EQ(M.trip_axis, MON_AX_LON);
    UT_ASSERT((IO.dout & MON_DOUT_TRIP) != 0u && (status().flags & MON_STS_F_TRIP) != 0u);
    UT_ASSERT(mon_fault_active(&M, MON_FLT_TRIP));
    UT_EQ(last_rec()->code, MON_FLT_TRIP);
    UT_EQ(last_rec()->detail, MON_AX_LON * MON_DETAIL_AXIS + (unsigned)M.trip_why);
    /* latched: the command back in the band changes nothing; the relay stays open */
    command(0.5, 0.0, 0.0, 0.0);
    frames(500u);
    UT_ASSERT(M.tripped && (IO.din & MON_DIN_OPEN) != 0u && !M.watched[MON_AX_LON]);

    /* the counter goes up out of the band and down inside it: excursions that do not add up */
    armed();
    for (i = 0; i < 6u; i++) {
        command(0.5, 0.0, band + 0.1, 0.0);
        frames(MON_TRIP_FRAMES - 12u);
        command(0.5, 0.0, 0.0, 0.0);
        frames(MON_TRIP_FRAMES);
    }
    UT_ASSERT(!M.tripped && M.count_max[MON_AX_LAT] >= MON_EXCURSION_FRAMES);
    UT_ASSERT(mon_fault_active(&M, MON_FLT_EXCURSION) || M.log_count > 0u);
    /* hysteresis: out beyond the edge, still out just inside it */
    armed();
    command(0.5, 0.0, 0.0, MON_BAND_PED / (double)MON_Q15_ONE + 0.03);
    frames(10u);
    UT_ASSERT(M.out[MON_AX_PED]);
    command(0.5, 0.0, 0.0, (MON_BAND_PED - MON_HYST / 2) / (double)MON_Q15_ONE);
    frames(10u);
    UT_ASSERT(M.out[MON_AX_PED]); /* inside the edge but not by MON_HYST */
    n = until_trip(200u);
    UT_ASSERT(M.tripped && M.trip_axis == MON_AX_PED);
    armed();
    command(0.5, 0.0, 0.0, MON_BAND_PED / (double)MON_Q15_ONE + 0.03);
    frames(10u);
    command(0.5, 0.0, 0.0, (MON_BAND_PED - 2 * MON_HYST) / (double)MON_Q15_ONE);
    frames(4u);
    UT_ASSERT(!M.out[MON_AX_PED]);
    frames(400u);
    UT_ASSERT(!M.tripped);

    /* the trim follows a slow change inside the band: 0.4 over 20 s */
    armed();
    for (i = 0; i < 4000u; i++) {
        command(0.5 + 0.4 * i / 4000.0 * 0.5, 0.4 * i / 4000.0, -0.4 * i / 4000.0, 0.4 * i / 4000.0);
        frame();
    }
    UT_ASSERT(!M.tripped);
    /* the cyclic axes follow at up to MON_TRIM_STEP_CYC (no lag at 0.02/s), the pedal with its time constant */
    UT_NEAR(M.trim[MON_AX_LON] / (double)MON_TRIM_ONE / MON_Q15_ONE, 0.4, 0.01);
    UT_NEAR(M.trim[MON_AX_PED] / (double)MON_TRIM_ONE / MON_Q15_ONE, 0.4 - 0.4 * MON_TRIM_DIV / 4000.0, 0.01);
    /* ... and holds while out of the band: a runaway cannot drag it */
    n = 0u;
    for (i = 0; i < 2000u && !M.tripped; i++) {
        command(0.7, fmax(-1.0, 0.4 - 1.0 * i / 200.0), -0.4, 0.4); /* 1.0 per second, to the stop */
        frame();
        n++;
    }
    /* out after about (band + lag) / rate, then the persistence: a trim that followed would never trip */
    UT_ASSERT(M.tripped && n < (unsigned)(1.5 * band * 200.0) + MON_TRIP_FRAMES && M.trip_axis == MON_AX_LON);
    UT_ASSERT(fabs(M.trim[MON_AX_LON] / (double)MON_TRIM_ONE / MON_Q15_ONE - 0.4) < band / 2.0);
    /* a slow runaway (0.125/s, the reference): the trim follows at 0.05/s, so it leaves the band */
    armed();
    n = 0u;
    for (i = 0; i < 2000u && !M.tripped; i++) {
        command(0.5, -0.125 * i / 200.0, 0.0, 0.0);
        frame();
        n++;
    }
    UT_ASSERT(M.tripped && M.trip_axis == MON_AX_LON && n < (unsigned)(band / (0.125 - 0.05) * 200.0) + MON_TRIP_FRAMES + 10u);
    /* the stick, DIRECT LAW off: the centre is the damping alone, the stick widens its own side by
       the direct law's gain; a command the other way gets the bare band */
    armed();
    sticks(0.5, 0.5, 0.0, 0.0);
    command(0.5, 0.6 * 0.5 + band - 0.03, 0.0, 0.0);
    frames(400u);
    UT_ASSERT(!M.tripped && M.center[MON_AX_LON] == 0);
    sticks(0.5, 0.0, 0.0, 0.0);
    command(0.5, 0.0, 0.0, 0.0);
    frames(400u);
    UT_ASSERT(!M.tripped);
    sticks(0.5, 0.5, 0.0, 0.0);
    command(0.5, -band - 0.05, 0.0, 0.0);
    n = until_trip(200u);
    UT_ASSERT(M.tripped && M.trip_axis == MON_AX_LON);
    sticks(0.5, 0.0, 0.0, 0.0);

    /* rate damping beyond the direct law: allowed on the stabilising side only */
    armed();
    for (i = 1; i <= 20u; i++) {
        rates(0.0, (double)i, 0.0); /* the aircraft starts to pitch: 200 deg/s^2 */
        command(0.5, 1.43 * i * M_PI / 180.0, 0.0, 0.0);
        frame();
    }
    frames(400u);
    UT_ASSERT(!M.tripped && M.lim_hi[MON_AX_LON] > MON_BAND_LON && M.lim_lo[MON_AX_LON] == -MON_BAND_LON);
    command(0.5, 0.5 * 20.0 * M_PI / 180.0 - band - 0.08, 0.0, 0.0);
    n = until_trip(200u);
    UT_ASSERT(M.tripped && M.trip_axis == MON_AX_LON);

    /* the rotation stops quickly: the widening falls by MON_WIDEN_FALL per frame, not with it */
    armed();
    for (i = 1; i <= 20u; i++) {
        rates(0.0, (double)i, 0.0);
        command(0.5, 1.43 * i * M_PI / 180.0, 0.0, 0.0);
        frame();
    }
    frames(10u);
    {
        azos_s32 wide = M.lim_hi[MON_AX_LON] - MON_BAND_LON;
        UT_ASSERT(all_watched() && wide > 20 * MON_WIDEN_FALL);
        for (i = 1; i <= 10u; i++) {
            rates(0.0, 20.0 - 2.0 * i, 0.0); /* 0.06 of widening less per frame */
            command(0.5, 1.43 * (20.0 - 2.0 * i) * M_PI / 180.0, 0.0, 0.0);
            frame();
        }
        UT_ASSERT(!M.tripped && all_watched());
        UT_ASSERT(M.lim_hi[MON_AX_LON] - MON_BAND_LON >= wide - 10 * MON_WIDEN_FALL);
        UT_ASSERT(M.lim_hi[MON_AX_LON] - MON_BAND_LON < wide);
        frames(400u);
        UT_ASSERT(M.lim_hi[MON_AX_LON] == MON_BAND_LON && M.lim_lo[MON_AX_LON] == -MON_BAND_LON);
    }

    /* the rate check: a command shaking inside the band trips on rate */
    armed();
    for (i = 0; i < 400u && !M.tripped; i++) {
        command(0.5, ((i % 2u) == 0u) ? 0.2 : -0.2, 0.0, 0.0);
        frame();
    }
    UT_ASSERT(M.tripped && M.trip_why == MON_WHY_RATE && M.trip_axis == MON_AX_LON);
    UT_ASSERT(fabs((double)M.dev[MON_AX_LON]) < MON_BAND_LON);

    /* the collective: with the lever low, a runaway up beyond the band */
    armed();
    sticks(0.2, 0.0, 0.0, 0.0);
    command(0.2, 0.0, 0.0, 0.6 * 0.3);
    frames(MON_TRIM_DIV * 4u);
    UT_ASSERT(!M.tripped);
    command(0.2 + MON_BAND_COLL / (double)MON_Q15_ONE + 0.1, 0.0, 0.0, 0.6 * 0.3);
    n = until_trip(200u);
    UT_ASSERT(M.tripped && M.trip_axis == MON_AX_COLL);
    /* the stick moves: the centre moves with it, no trip */
    armed();
    for (i = 0; i < 400u; i++) {
        double s = sin(i * 0.05);
        sticks(0.5 + 0.2 * s, s, -s, 0.5 * s);
        command(0.5 + 0.2 * s, 0.6 * s, -0.6 * s, 0.6 * 0.5 * s - 0.6 * 0.2 * s);
        frame();
    }
    UT_ASSERT(!M.tripped);
}

/* ---- Relay ------------------------------------------------------------------------------------ */

/* @verifies LLR-MON-RLY-001 LLR-MON-RLY-002 LLR-MON-INI-001 HLR-MON-009 */
static void t_relay(void)
{
    unsigned i;
    /* the test at start on the ground: open, then closed again */
    start(MON_DIN_GROUND);
    frame();
    UT_ASSERT((IO.dout & MON_DOUT_TRIP) != 0u && (IO.din & MON_DIN_OPEN) != 0u);
    frames(MON_RTEST_FRAMES);
    UT_ASSERT((IO.dout & MON_DOUT_CLOSE) != 0u);
    frames(MON_RTEST_FRAMES);
    UT_ASSERT(IO.dout == 0u && (IO.din & MON_DIN_OPEN) == 0u && !M.relay_fail && M.rtest == (azos_u8)MON_RT_NONE);
    frames(MON_PBIT_FRAMES);
    UT_ASSERT(M.ok);
    /* a relay that does not open in the test */
    start(MON_DIN_GROUND);
    g_relay_follows = false;
    frames(MON_RTEST_FRAMES);
    UT_ASSERT(M.relay_fail && last_rec()->code == MON_FLT_RELAY && last_rec()->detail == MON_DETAIL_TEST_OPEN);
    frames(MON_PBIT_FRAMES);
    UT_ASSERT(!M.ok && (status().flags & MON_STS_F_OK) == 0u);
    /* a relay that does not close again */
    start(MON_DIN_GROUND);
    g_relay_follows = false;
    IO.din = (azos_u8)(IO.din | MON_DIN_OPEN);
    M.rtest = (azos_u8)MON_RT_OPENING; /* as if it had started closed */
    frames(2u * MON_RTEST_FRAMES);
    UT_ASSERT(M.relay_fail && last_rec()->detail == MON_DETAIL_TEST_CLOSE);
    /* in the air: no test */
    start(0u);
    frame();
    UT_ASSERT(IO.dout == 0u && M.rtest == (azos_u8)MON_RT_NONE);
    /* a trip that does not open the relay (welded contact) */
    armed();
    g_relay_follows = false;
    command(0.5, 0.0, 0.9, 0.0);
    (void)until_trip(200u);
    UT_ASSERT(M.tripped && !M.relay_fail);
    frames(MON_RELAY_FRAMES);
    UT_ASSERT(M.relay_fail && last_rec()->detail == MON_DETAIL_NOT_OPEN && !M.ok);
    /* a relay that opens without a trip: found, and the monitor stops checking */
    armed();
    IO.din = (azos_u8)(IO.din | MON_DIN_OPEN);
    g_relay_follows = false;
    for (i = 0; i < MON_RELAY_FRAMES - 1u; i++) frame();
    UT_ASSERT(!M.relay_fail);
    frame();
    UT_ASSERT(M.relay_fail && last_rec()->detail == MON_DETAIL_OPEN && !M.ok && !M.tripped);
    /* the relay found open at start: the trip it kept through the power cycle */
    start(MON_DIN_OPEN);
    UT_ASSERT(M.tripped && last_rec()->code == MON_FLT_TRIP && last_rec()->detail == MON_DETAIL_RESTORED);
    frame();
    UT_ASSERT((IO.dout & MON_DOUT_TRIP) != 0u && (status().flags & MON_STS_F_TRIP) != 0u);
}

/* ---- Reset on the ground ------------------------------------------------------------------------ */

/* @verifies LLR-MON-RST-001 LLR-MON-OUT-001 HLR-MON-010 */
static void t_reset(void)
{
    unsigned i;
    armed();
    command(0.5, 0.9, 0.0, 0.0);
    (void)until_trip(200u);
    UT_ASSERT(M.tripped);
    command(0.5, 0.0, 0.0, 0.0);
    /* in the air the button does nothing */
    IO.din = MON_DIN_RESET | MON_DIN_OPEN;
    frames(3u * MON_RESET_FRAMES);
    UT_ASSERT(M.tripped && (IO.din & MON_DIN_OPEN) != 0u);
    /* on the ground: held short of MON_RESET_FRAMES, nothing */
    IO.din = MON_DIN_GROUND | MON_DIN_OPEN;
    frames(10u);
    IO.din = MON_DIN_GROUND | MON_DIN_RESET | MON_DIN_OPEN;
    frames(MON_RESET_FRAMES - 1u);
    UT_ASSERT(M.tripped);
    IO.din = MON_DIN_GROUND | MON_DIN_OPEN;
    frame();
    IO.din = MON_DIN_GROUND | MON_DIN_RESET | MON_DIN_OPEN;
    frames(MON_RESET_FRAMES - 1u);
    UT_ASSERT(M.tripped);
    frame();
    UT_ASSERT(!M.tripped && mon_fault_active(&M, MON_FLT_RESET) && !mon_fault_active(&M, MON_FLT_TRIP));
    UT_ASSERT((IO.dout & MON_DOUT_CLOSE) != 0u && (IO.din & MON_DIN_OPEN) == 0u);
    for (i = 0; i < MON_CLOSE_FRAMES; i++) frame();
    UT_ASSERT(IO.dout == 0u && !M.relay_fail);
    /* held on: no second reset, nothing more */
    frames(3u * MON_RESET_FRAMES);
    UT_ASSERT(!mon_fault_active(&M, MON_FLT_RESET) && IO.dout == 0u);
    /* a relay failure is cleared the same way, by a press after it */
    IO.din = MON_DIN_GROUND;
    frame();
    M.relay_fail = true;
    frame();
    IO.din = MON_DIN_GROUND | MON_DIN_RESET;
    frames(MON_RESET_FRAMES);
    UT_ASSERT(!M.relay_fail);
    /* back in the air the checks resume after the arming time */
    IO.din = 0u;
    frames(MON_GROUND_FRAMES + MON_AIR_FRAMES + MON_SETTLE_FRAMES + 2u);
    UT_ASSERT(all_watched() && M.ok);
}

/* @verifies LLR-MON-RST-001 LLR-MON-RST-002 HLR-MON-016 */
static void t_reset_held(void)
{
    unsigned i;
    /* a trip in the air with MON RESET already held: held through the touchdown, it never resets */
    armed();
    IO.din = MON_DIN_RESET;
    command(0.5, 0.9, 0.0, 0.0);
    (void)until_trip(200u);
    UT_ASSERT(M.tripped && !M.reset_open);
    command(0.5, 0.0, 0.0, 0.0);
    IO.din = MON_DIN_GROUND | MON_DIN_RESET | MON_DIN_OPEN;
    frames(3u * MON_RESET_FRAMES);
    UT_ASSERT(M.tripped && !mon_fault_active(&M, MON_FLT_RESET));
    /* held for MON_RESET_STUCK_FRAMES: reported stuck, still no reset */
    while ((azos_u32)M.reset_held < MON_RESET_STUCK_FRAMES - 1u) frame();
    UT_ASSERT(!mon_fault_active(&M, MON_FLT_RESET_STUCK));
    frame();
    UT_ASSERT(mon_fault_active(&M, MON_FLT_RESET_STUCK) && M.tripped);
    /* a reset chattering in the air with the trip latched: nothing */
    for (i = 0; i < 4u * MON_RESET_FRAMES; i++) {
        IO.din = (azos_u8)(MON_DIN_OPEN | (((i / 7u) & 1u) != 0u ? MON_DIN_RESET : 0u));
        frame();
    }
    UT_ASSERT(M.tripped && !mon_fault_active(&M, MON_FLT_RESET_STUCK));
    /* released, then a fresh press on the ground: one reset */
    IO.din = MON_DIN_GROUND | MON_DIN_OPEN;
    frames(MON_GROUND_FRAMES);
    IO.din = MON_DIN_GROUND | MON_DIN_RESET | MON_DIN_OPEN;
    frames(MON_RESET_FRAMES);
    UT_ASSERT(!M.tripped && mon_fault_active(&M, MON_FLT_RESET));
}

/* ---- Fail passive ------------------------------------------------------------------------------- */

/* @verifies HLR-MON-014 LLR-MON-ARM-002 */
static void t_fail_passive(void)
{
    unsigned k, i;
    /* each failure of the monitor's own, with a command far out of the band: no trip */
    for (k = 0; k < 5u; k++) {
        armed();
        command(0.5, 0.9, 0.9, 0.9);
        for (i = 0; i < 400u; i++) {
            switch (k) {
            case 0: IO.gyro_rx--; break;             /* gyros lost */
            case 1: IO.incept_rx--; break;           /* inceptors lost */
            case 2: IO.osc = (azos_u16)(IO.osc + MON_OSC_PER_FRAME / 2u); break; /* clock */
            case 3: g_ctr_live = false; break;       /* read-back frozen */
            default: g_tap[MON_ACT_FWD] = g_tap[MON_ACT_LEFT] = g_tap[MON_ACT_RIGHT] = g_tap[MON_ACT_TAIL] = false; break;
            }
            frame();
        }
        if (k < 3u) {
            UT_ASSERT(!M.ok && (status().flags & MON_STS_F_OK) == 0u);
        } else {
            UT_EQ(status().flags & MON_STS_HEARD_MASK, 0u);
        }
        UT_ASSERT(!M.tripped && (IO.dout & MON_DOUT_TRIP) == 0u);
    }
}

/* ---- Fault records, frame, outputs -------------------------------------------------------------- */

/* @verifies LLR-MON-FLT-001 LLR-MON-FLT-002 LLR-MON-FLT-003 LLR-MON-FLT-004 LLR-MON-FLT-005 HLR-MON-015 */
static void t_fault_log(void)
{
    const mon_fault_rec_t *r;
    unsigned i;
    start(0u);
    M.frame = 7u;
    MON_FAULT(&M, MON_FLT_RB_STALE, AZOS_TRUE, 3u);
    r = last_rec();
    UT_EQ(M.log_count, 1u);
    UT_ASSERT(r->code == MON_FLT_RB_STALE && r->severity == MON_AZOS_SEV_CAUTION && r->source == MON_ST_PBIT);
    UT_ASSERT(r->time_ms == 7u * MON_FRAME_MS && r->detail == 3u && r->file == MON_FILE_ID);
    UT_ASSERT(strcmp(r->func, "t_fault_log") == 0 && r->line > 0u);
    /* once per occurrence */
    MON_FAULT(&M, MON_FLT_RB_STALE, AZOS_TRUE, 3u);
    UT_EQ(M.log_count, 1u);
    MON_FAULT(&M, MON_FLT_RB_STALE, AZOS_FALSE, 0u);
    UT_ASSERT(!mon_fault_active(&M, MON_FLT_RB_STALE));
    MON_FAULT(&M, MON_FLT_RB_STALE, AZOS_TRUE, 2u);
    UT_EQ(M.log_count, 2u);
    /* a ring of MON_LOG_N records */
    for (i = 0; i < MON_LOG_N + 3u; i++) {
        MON_FAULT(&M, MON_FLT_EXCURSION, AZOS_TRUE, i);
        MON_FAULT(&M, MON_FLT_EXCURSION, AZOS_FALSE, 0u);
    }
    UT_EQ(M.log_count, MON_LOG_N + 5u);
    UT_EQ(last_rec()->detail, MON_LOG_N + 2u);
    /* the catalogue */
    UT_EQ(mon_fault_severity(MON_FLT_TRIP), MON_AZOS_SEV_WARNING);
    UT_EQ(mon_fault_severity(MON_FLT_RESET), MON_AZOS_SEV_INFO);
    UT_EQ(mon_fault_severity(0u), MON_AZOS_SEV_FATAL);
    UT_ASSERT(strlen(mon_fault_text(MON_FLT_TRIP)) > 10u && strcmp(mon_fault_text(30u), "") == 0);
    /* outside the codes tracked, or no monitor: nothing */
    i = M.log_count;
    MON_FAULT(&M, MON_FAULT_CODES, AZOS_TRUE, 0u);
    MON_FAULT(NULL, MON_FLT_TRIP, AZOS_TRUE, 0u);
    UT_EQ(M.log_count, i);
    UT_ASSERT(!mon_fault_active(&M, MON_FAULT_CODES) && !mon_fault_active(NULL, MON_FLT_TRIP));
}

/* @verifies LLR-MON-STP-001 LLR-MON-OUT-002 LLR-MON-INI-001 HLR-MON-001 HLR-MON-002 HLR-MON-013 */
static void t_frame(void)
{
    azos_u8 seq, wdg, cnt;
    unsigned i;
    start(0u);
    frame();
    seq = status().seq;
    for (i = 0; i < 20u; i++) {
        wdg = IO.wdg;
        cnt = IO.tx_count;
        frame();
        UT_EQ(IO.wdg, (azos_u8)(wdg ^ 1u));
        UT_EQ(IO.tx_count, (azos_u8)(cnt + 1u));
    }
    UT_EQ(status().seq, (azos_u8)(seq + 20u));
    UT_EQ(M.frame, 21u);
    /* without registers: PARAM, nothing else; without a monitor: nothing */
    mon_init(&M, NULL);
    mon_step(&M);
    UT_ASSERT(mon_fault_active(&M, MON_FLT_PARAM) && M.frame == 1u);
    mon_step(NULL);
    mon_init(NULL, &IO);
}

/* ---- Independence of the source ----------------------------------------------------------------- */

static bool includes_ok(const char *name, const char *const *allowed, int n_allowed, int *lines)
{
    static const char *const roots[] = { "", "../", "../../" };
    char path[160], line[400];
    FILE *f = NULL;
    bool ok = true;
    unsigned r;
    int i;
    for (r = 0; r < sizeof(roots) / sizeof(roots[0]) && f == NULL; r++) {
        snprintf(path, sizeof(path), "%sapps/monitor/%s", roots[r], name);
        f = fopen(path, "r");
    }
    if (f == NULL) {
        return false;
    }
    while (fgets(line, sizeof(line), f) != NULL) {
        const char *inc = strstr(line, "#include");
        (*lines)++;
        if (inc != NULL) {
            bool found = false;
            for (i = 0; i < n_allowed; i++) found = found || (strstr(inc, allowed[i]) != NULL);
            if (!found) {
                printf("    %s includes %s", name, inc);
                ok = false;
            }
        }
    }
    fclose(f);
    return ok;
}

/* @verifies HLR-MON-001 */
static void t_independent(void)
{
    static const char *const allowed[] = { "<stddef.h>", "\"azos/azos_types.h\"", "\"mon.h\"", "\"mon_link.h\"", "\"mon_params.h\"", "\"mon_faults.h\"" };
    static const char *const files[] = { "mon.c", "mon.h", "mon_link.c", "mon_link.h", "mon_params.h", "mon_faults.h" };
    unsigned i;
    int lines = 0, own = 0;
    for (i = 0; i < sizeof(files) / sizeof(files[0]); i++) {
        int before = lines;
        UT_ASSERT(includes_ok(files[i], allowed, (int)(sizeof(allowed) / sizeof(allowed[0])), &lines));
        if (strstr(files[i], "_params") == NULL && strstr(files[i], "_faults") == NULL) own += lines - before;
    }
    if (!ut_listing()) {
        printf("    lane monitor: %d lines of its own in 4 files (generated headers not counted)\n", own);
    }
    UT_ASSERT(own > 500 && own < 1500); /* small enough to review line by line */
    UT_EQ(sizeof(M.trim[0]), 4u); /* integers only */
    UT_EQ(sizeof(M.rb[0].filt), 4u);
}

void suite_mon(void);

void suite_mon(void)
{
    static const ut_case_t cases[] = {
        { "MON link: CRC-8, tap and status frames, every bit error refused", t_link },
        { "MON law and unmixing in integers, median", t_law },
        { "MON self-test: power-up, known answers, clock against the oscillator", t_self_test },
        { "MON sensors: stale, frozen, range, status, jump; spikes removed", t_sensors },
        { "MON read-back: lost, refused, frozen counter, backup mode", t_readback },
        { "MON arming and masks: ground, lift-off, DIRECT LAW, engagement", t_arming },
        { "MON band: trip time, up/down counter, hysteresis, trim, damping, rate", t_band },
        { "MON relay: test at start, welded, open by itself, kept through power", t_relay },
        { "MON reset on the ground only, held, closing pulse", t_reset },
        { "MON reset held from the air or stuck: no reset, reported; a fresh press resets", t_reset_held },
        { "MON fail passive: its own failures never trip", t_fail_passive },
        { "MON fault records: eight fields, once per occurrence, ring", t_fault_log },
        { "MON frame: watchdog, status every frame, no registers", t_frame },
        { "MON source: no include outside the monitor, size", t_independent },
    };
    (void)ut_run("Lane monitor", cases, UT_COUNT(cases));
}
