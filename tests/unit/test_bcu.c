/**
 * @file test_bcu.c
 * @brief Unit tests of the backup control unit (apps/backup): the backup link frames, the direct
 *        law and the mixing in integers, the sensor checks, what it learns from the motor control
 *        electronics, the engagement logic, the trim, the self-test, the fault records.
 *
 * Two kinds of test. Most feed the unit status frames written by a stub (sts): the right tool for
 * the unit's own logic and for a faulty peer. What a healthy MCE channel really sends is not a
 * matter for a stub (review finding R1-001: a stub sent a flag the MCE never sets in that state),
 * so the restart, the hand-back and the link cases run the unit against the MCE and actuator
 * models themselves (sim/mce.c, sim/actuator.c): the t_real_* cases.
 */
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "actuator.h"
#include "actuator_params.h"
#include "bcu.h"
#include "bcu_link.h"
#include "bus_icd.h"
#include "e2e.h"
#include "mce_icd.h"
#include "ut.h"
#include "world.h"

static bcu_t B;
static bcu_io_t IO;

/* ---- Helpers ---------------------------------------------------------------------------------- */

/** One status frame from an MCE channel into the unit's receive register. */
static void sts(int a, int k, unsigned flags, int pos)
{
    bcu_sts_frame_t s;
    s.act = (azos_u8)a;
    s.ch = (azos_u8)k;
    s.seq = B.seq; /* a channel that takes the unit's frames echoes the number of the last one */
    s.flags = (azos_u8)flags;
    s.pos = (azos_s16)pos;
    bcu_link_sts_encode(&s, IO.rx[a][k]);
    IO.rx_count[a][k]++;
}

/** One frame of the unit; the oscillator of its watchdog has counted one frame meanwhile. */
static void step(void)
{
    IO.osc = (azos_u16)(IO.osc + BCU_OSC_PER_FRAME);
    bcu_step(&B);
}

/** Every channel of every actuator answers with the same flags and its actuator's position. */
static void sts_all(unsigned flags, const int pos[BCU_ACTS])
{
    int a, k;
    for (a = 0; a < BCU_ACTS; a++) {
        for (k = 0; k < (int)BCU_MCE_CH; k++) sts(a, k, flags, pos[a]);
    }
}

static const int k_zero[BCU_ACTS] = { 0, 0, 0, 0 };

/** n frames with fresh sensors and the same answer from every MCE channel. */
static void frames(unsigned n, unsigned flags, const int pos[BCU_ACTS])
{
    unsigned i;
    for (i = 0; i < n; i++) {
        IO.gyro_seq++;
        IO.incept_seq++;
        sts_all(flags, pos);
        step();
    }
}

/** n frames in which the channels of the tail actuator send nothing. */
static void frames_no_tail(unsigned n, unsigned flags, const int pos[BCU_ACTS])
{
    unsigned i;
    int a, k;
    for (i = 0; i < n; i++) {
        IO.gyro_seq++;
        IO.incept_seq++;
        for (a = 0; a < BCU_ACT_TAIL; a++) {
            for (k = 0; k < (int)BCU_MCE_CH; k++) sts(a, k, flags, pos[a]);
        }
        step();
    }
}

static void start(void)
{
    memset(&IO, 0, sizeof(IO));
    IO.incept[BCU_AX_COLL] = (azos_s16)(BCU_INCEPT_FS / 2);
    bcu_init(&B, &IO);
}

static bcu_cmd_frame_t sent(void)
{
    bcu_cmd_frame_t c;
    memset(&c, 0, sizeof(c));
    UT_ASSERT(bcu_link_cmd_decode(IO.tx, &c));
    return c;
}

/* ---- Backup link frames ------------------------------------------------------------------------ */

/* @verifies LLR-BCU-LNK-001 LLR-BCU-LNK-002 LLR-BCU-LNK-003 LLR-BCU-LNK-004 LLR-BCU-LNK-005 LLR-BCU-LNK-006
   LLR-BCU-LNK-007 HLR-BCU-006 */
static void t_link(void)
{
    static const azos_u8 check[] = { '1', '2', '3', '4', '5', '6', '7', '8', '9' };
    bcu_cmd_frame_t c, d;
    bcu_sts_frame_t s, t;
    azos_u8 f[BCU_CMD_BYTES], g[BCU_STS_BYTES];
    unsigned i, bit;
    /* CRC-8 with polynomial 0x9B, start 0xFF, no reflection: the catalogue check value of CRC-8/CDMA2000 */
    UT_EQ(bcu_crc8(check, sizeof(check)), 0xDA);
    UT_EQ(bcu_crc8(check, 0u), 0xFF);
    c.seq = 0x42u;
    c.flags = (azos_u8)BCU_CMD_F_ENGAGE;
    c.pos[0] = 32767;
    c.pos[1] = -32767;
    c.pos[2] = -2;
    c.pos[3] = 0x1234;
    bcu_link_cmd_encode(&c, f);
    UT_EQ(f[0], 0xB5);
    UT_EQ(f[1], 0x42);
    UT_EQ(f[2], 0x01);
    UT_EQ(f[3], 0x7F); /* most significant byte first */
    UT_EQ(f[4], 0xFF);
    UT_EQ(f[7], 0xFF); /* -2 */
    UT_EQ(f[8], 0xFE);
    UT_EQ(f[9], 0x12);
    UT_EQ(f[10], 0x34);
    UT_EQ(f[11], bcu_crc8(f, 11u));
    memset(&d, 0, sizeof(d));
    UT_ASSERT(bcu_link_cmd_decode(f, &d));
    UT_ASSERT(d.seq == c.seq && d.flags == c.flags && memcmp(d.pos, c.pos, sizeof(c.pos)) == 0);
    /* any single bit in error is refused, and the output is left as it was */
    for (i = 0; i < BCU_CMD_BYTES; i++) {
        for (bit = 0; bit < 8u; bit++) {
            f[i] = (azos_u8)(f[i] ^ (1u << bit));
            d.seq = 0x99u;
            UT_ASSERT(!bcu_link_cmd_decode(f, &d));
            UT_EQ(d.seq, 0x99);
            f[i] = (azos_u8)(f[i] ^ (1u << bit));
        }
    }
    s.act = 3u;
    s.ch = 2u;
    s.seq = 7u;
    s.flags = (azos_u8)(BCU_STS_F_LANE | BCU_STS_F_SWITCH);
    s.pos = -12345;
    bcu_link_sts_encode(&s, g);
    UT_EQ(g[0], 0x5B);
    UT_EQ(g[1], 3 * 4 + 2);
    UT_EQ(g[6], bcu_crc8(g, 6u));
    memset(&t, 0, sizeof(t));
    UT_ASSERT(bcu_link_sts_decode(g, &t));
    UT_ASSERT(t.act == 3u && t.ch == 2u && t.seq == 7u && t.flags == s.flags && t.pos == -12345);
    for (i = 0; i < BCU_STS_BYTES; i++) {
        g[i] = (azos_u8)(g[i] ^ 0x10u);
        UT_ASSERT(!bcu_link_sts_decode(g, &t));
        g[i] = (azos_u8)(g[i] ^ 0x10u);
    }
    /* an identity that names no channel (channel 3 of 0..2) or no actuator is refused with a good CRC */
    g[1] = 3u;
    g[6] = bcu_crc8(g, 6u);
    UT_ASSERT(!bcu_link_sts_decode(g, &t));
    g[1] = 16u;
    g[6] = bcu_crc8(g, 6u);
    UT_ASSERT(!bcu_link_sts_decode(g, &t));
}

/* ---- Law and mixing ---------------------------------------------------------------------------- */

/* @verifies LLR-BCU-LAW-001 LLR-BCU-LAW-002 HLR-BCU-004 */
static void t_law(void)
{
    azos_s32 stick[BCU_AXES] = { 0, 0, 0, 0 };
    azos_s32 rate[BCU_GYROS] = { 0, 0, 0 };
    azos_s32 ax[BCU_AXES];
    const double dps10 = 10.0 * (double)BCU_GYRO_LSB_PER_DPS; /* counts of 10 deg/s */
    const double rad10 = 10.0 * 3.14159265358979 / 180.0;
    /* inceptors at rest, lever in the middle */
    stick[BCU_AX_COLL] = BCU_INCEPT_FS / 2;
    bcu_law(stick, rate, ax);
    UT_NEAR(ax[BCU_AX_COLL] / 32767.0, 0.5, 1e-4);
    UT_EQ(ax[BCU_AX_LON], 0);
    UT_EQ(ax[BCU_AX_LAT], 0);
    UT_NEAR(ax[BCU_AX_PED] / 32767.0, 0.0, 1e-4);
    /* full travel gives 0.6 of the axis */
    stick[BCU_AX_LON] = BCU_INCEPT_FS;
    stick[BCU_AX_LAT] = -BCU_INCEPT_FS;
    stick[BCU_AX_PED] = BCU_INCEPT_FS;
    bcu_law(stick, rate, ax);
    UT_NEAR(ax[BCU_AX_LON] / 32767.0, 0.6, 0.002);
    UT_NEAR(ax[BCU_AX_LAT] / 32767.0, -0.6, 0.002);
    UT_NEAR(ax[BCU_AX_PED] / 32767.0, 0.6, 0.002);
    /* rate damping: 0.5, 0.3 and 0.5 s/rad, with the signs of the primary direct law */
    memset(stick, 0, sizeof(stick));
    stick[BCU_AX_COLL] = BCU_INCEPT_FS / 2;
    rate[BCU_GYRO_Q] = (azos_s32)dps10;
    rate[BCU_GYRO_P] = (azos_s32)dps10;
    rate[BCU_GYRO_R] = (azos_s32)dps10;
    bcu_law(stick, rate, ax);
    UT_NEAR(ax[BCU_AX_LON] / 32767.0, 0.5 * rad10, 0.001);
    UT_NEAR(ax[BCU_AX_LAT] / 32767.0, -0.3 * rad10, 0.001);
    UT_NEAR(ax[BCU_AX_PED] / 32767.0, -0.5 * rad10, 0.001);
    /* collective to pedal feedforward: -0.6 per unit of collective above the middle */
    memset(rate, 0, sizeof(rate));
    stick[BCU_AX_COLL] = BCU_INCEPT_FS;
    bcu_law(stick, rate, ax);
    UT_NEAR(ax[BCU_AX_COLL] / 32767.0, 1.0, 1e-4);
    UT_NEAR(ax[BCU_AX_PED] / 32767.0, -0.3, 0.002);
    stick[BCU_AX_COLL] = 0;
    bcu_law(stick, rate, ax);
    UT_NEAR(ax[BCU_AX_PED] / 32767.0, 0.3, 0.002);
    /* the largest inputs do not overflow 32 bits */
    stick[BCU_AX_LON] = 32767;
    rate[BCU_GYRO_Q] = 32767;
    bcu_law(stick, rate, ax);
    UT_ASSERT(ax[BCU_AX_LON] > 32767);
}

/* @verifies LLR-BCU-LAW-003 LLR-BCU-LAW-004 HLR-BCU-005 */
static void t_mix(void)
{
    azos_s32 ax[BCU_AXES] = { 16384, 0, 0, 0 };
    azos_s32 back[BCU_AXES], sv[BCU_ACTS];
    azos_s16 servo[BCU_ACTS];
    int c, lo, la, pe, i;
    bcu_mix(ax, servo);
    UT_NEAR(servo[BCU_ACT_FWD], 0, 1);
    UT_NEAR(servo[BCU_ACT_LEFT], 0, 1);
    UT_NEAR(servo[BCU_ACT_RIGHT], 0, 1);
    UT_EQ(servo[BCU_ACT_TAIL], 0);
    ax[BCU_AX_COLL] = 32767; /* collective up: every swashplate servo up by 0.6 */
    bcu_mix(ax, servo);
    UT_NEAR(servo[BCU_ACT_FWD] / 32767.0, 0.6, 1e-3);
    UT_NEAR(servo[BCU_ACT_LEFT] / 32767.0, 0.6, 1e-3);
    UT_NEAR(servo[BCU_ACT_RIGHT] / 32767.0, 0.6, 1e-3);
    ax[BCU_AX_COLL] = 16384;
    ax[BCU_AX_LON] = 32767; /* forward cyclic: the forward servo down by 0.4 */
    bcu_mix(ax, servo);
    UT_NEAR(servo[BCU_ACT_FWD] / 32767.0, -0.4, 1e-3);
    UT_NEAR(servo[BCU_ACT_LEFT], 0, 1);
    ax[BCU_AX_LON] = 0;
    ax[BCU_AX_LAT] = 32767; /* right cyclic: left servo up, right servo down */
    ax[BCU_AX_PED] = -20000;
    bcu_mix(ax, servo);
    UT_NEAR(servo[BCU_ACT_LEFT] / 32767.0, 0.4, 1e-3);
    UT_NEAR(servo[BCU_ACT_RIGHT] / 32767.0, -0.4, 1e-3);
    UT_EQ(servo[BCU_ACT_TAIL], -20000);
    /* axes beyond their travel are limited before the mix */
    ax[BCU_AX_COLL] = 70000;
    ax[BCU_AX_LON] = -70000;
    ax[BCU_AX_LAT] = 0;
    ax[BCU_AX_PED] = 70000;
    bcu_mix(ax, servo);
    UT_NEAR(servo[BCU_ACT_FWD] / 32767.0, 1.0, 1e-3);
    UT_EQ(servo[BCU_ACT_TAIL], 32767);
    /* unmix is the inverse of mix over the whole travel, within 4 counts of 32767 */
    for (c = 0; c <= 32767; c += 4681) {
        for (lo = -32767; lo <= 32767; lo += 10922) {
            for (la = -32767; la <= 32767; la += 10922) {
                for (pe = -32767; pe <= 32767; pe += 21844) {
                    ax[BCU_AX_COLL] = c;
                    ax[BCU_AX_LON] = lo;
                    ax[BCU_AX_LAT] = la;
                    ax[BCU_AX_PED] = pe;
                    bcu_mix(ax, servo);
                    for (i = 0; i < BCU_ACTS; i++) sv[i] = servo[i];
                    bcu_unmix(sv, back);
                    for (i = 0; i < BCU_AXES; i++) UT_NEAR(back[i], ax[i], 4);
                }
            }
        }
    }
}

/* ---- Sensors ------------------------------------------------------------------------------------ */

/* @verifies LLR-BCU-SEN-001 LLR-BCU-SEN-002 LLR-BCU-SEN-003 LLR-BCU-SEN-004 LLR-BCU-SEN-005 LLR-BCU-INI-002
   HLR-BCU-003 HLR-BCU-014 */
static void t_sensors(void)
{
    unsigned i;
    start();
    IO.gyro[BCU_GYRO_Q] = 500;
    IO.incept[BCU_AX_LON] = 10000;
    /* the gyro set starts failed and is used once confirmed: 200 ms of good samples */
    frames(BCU_SEN_OK_FRAMES - 1u, 0u, k_zero);
    UT_ASSERT(!B.gyro_ok && B.rate[BCU_GYRO_Q] == 0);
    frames(1, 0u, k_zero);
    UT_ASSERT(B.gyro_ok && B.rate[BCU_GYRO_Q] == 500 && B.stick[BCU_AX_LON] == 10000);
    UT_EQ(B.active, 0u);
    UT_EQ(B.gyro_trips, 0u); /* the start is not a failure */
    /* the gyro counter stops: stale at the fourth frame, the rates are then 0 */
    for (i = 0; i < BCU_STALE_FRAMES - 1u; i++) {
        IO.incept_seq++;
        sts_all(0u, k_zero);
        step();
        UT_ASSERT(B.gyro_ok);
    }
    IO.incept_seq++;
    sts_all(0u, k_zero);
    step();
    UT_ASSERT(!B.gyro_ok && B.rate[BCU_GYRO_Q] == 0);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_GYRO_STALE));
    UT_EQ(B.stick[BCU_AX_LON], 10000); /* the stick still commands */
    /* samples again: used after 200 ms without a failure, and the fault clears with it */
    frames(BCU_SEN_OK_FRAMES - 1u, 0u, k_zero);
    UT_ASSERT(!B.gyro_ok && bcu_fault_active(&B, BCU_FLT_GYRO_STALE));
    frames(1, 0u, k_zero);
    UT_ASSERT(B.gyro_ok && !bcu_fault_active(&B, BCU_FLT_GYRO_STALE));
    /* a rate at the end of the range, either way: held for three samples, failed at the fourth */
    IO.gyro[BCU_GYRO_R] = (azos_s16)BCU_GYRO_SAT;
    frames(BCU_SEN_BAD_FRAMES - 1u, 0u, k_zero);
    UT_ASSERT(B.gyro_ok && !bcu_fault_active(&B, BCU_FLT_GYRO_RANGE) && B.rate[BCU_GYRO_Q] == 500);
    IO.gyro[BCU_GYRO_R] = (azos_s16)(-BCU_GYRO_SAT);
    frames(1, 0u, k_zero);
    UT_ASSERT(!B.gyro_ok && bcu_fault_active(&B, BCU_FLT_GYRO_RANGE) && B.rate[BCU_GYRO_Q] == 0);
    IO.gyro[BCU_GYRO_R] = (azos_s16)(BCU_GYRO_SAT - 1);
    frames(BCU_SEN_OK_FRAMES, 0u, k_zero);
    UT_ASSERT(B.gyro_ok && !bcu_fault_active(&B, BCU_FLT_GYRO_RANGE));
    UT_EQ(B.gyro_trips, 2u);
    /* the status word: the third failure keeps the set failed until the unit starts again */
    IO.gyro_status = 4u;
    frames(BCU_SEN_BAD_FRAMES, 0u, k_zero);
    UT_ASSERT(!B.gyro_ok && bcu_fault_active(&B, BCU_FLT_GYRO_STATUS) && bcu_fault_active(&B, BCU_FLT_GYRO_LATCH));
    IO.gyro_status = 0u;
    frames(10u * BCU_SEN_OK_FRAMES, 0u, k_zero);
    UT_ASSERT(!B.gyro_ok && B.rate[BCU_GYRO_Q] == 0 && !bcu_fault_active(&B, BCU_FLT_GYRO_STATUS));
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_GYRO_LATCH));
    UT_EQ(IO.dout & BCU_DOUT_FAULT, BCU_DOUT_FAULT);
    start();
    UT_EQ(B.gyro_trips, 0u);
    /* an inceptor sensor out of range keeps its last valid value at once; reported after four frames */
    IO.incept[BCU_AX_LON] = 10000;
    frames(BCU_SEN_OK_FRAMES, 0u, k_zero);
    IO.incept[BCU_AX_LON] = 32767;
    IO.incept[BCU_AX_LAT] = -2000;
    frames(1, 0u, k_zero);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_INCEPT_RANGE));
    UT_EQ(B.stick[BCU_AX_LON], 10000);
    UT_EQ(B.stick[BCU_AX_LAT], -2000);
    frames(BCU_SEN_BAD_FRAMES - 1u, 0u, k_zero);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_INCEPT_RANGE));
    UT_EQ(B.stick[BCU_AX_LON], 10000);
    IO.incept[BCU_AX_LON] = (azos_s16)(BCU_INCEPT_FS + BCU_INCEPT_TOL); /* in tolerance: limited to full travel */
    frames(2, 0u, k_zero); /* a step: taken when the next sample confirms it */
    UT_EQ(B.stick[BCU_AX_LON], BCU_INCEPT_FS);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_INCEPT_RANGE)); /* clears after 200 ms in range */
    frames(BCU_SEN_OK_FRAMES - 2u, 0u, k_zero);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_INCEPT_RANGE));
    IO.incept[BCU_AX_LON] = 0;
    IO.incept[BCU_AX_COLL] = (azos_s16)(-BCU_INCEPT_TOL - 1); /* a lever below its stop: out of range */
    frames(BCU_SEN_BAD_FRAMES, 0u, k_zero);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_INCEPT_RANGE));
    UT_EQ(B.stick[BCU_AX_COLL], BCU_INCEPT_FS / 2);
    UT_EQ(B.stick[BCU_AX_LON], 0);
    IO.incept[BCU_AX_COLL] = (azos_s16)(-BCU_INCEPT_TOL);
    frames(2, 0u, k_zero);
    UT_EQ(B.stick[BCU_AX_COLL], 0);
    /* the inceptor converter stops: every position holds */
    IO.incept[BCU_AX_PED] = 1000;
    frames(1, 0u, k_zero);
    UT_EQ(B.stick[BCU_AX_PED], 1000);
    IO.incept[BCU_AX_PED] = -1000;
    for (i = 0; i < BCU_STALE_FRAMES; i++) {
        IO.gyro_seq++;
        sts_all(0u, k_zero);
        step();
    }
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_INCEPT_STALE));
    IO.incept[BCU_AX_PED] = 1500;
    IO.gyro_seq++;
    sts_all(0u, k_zero);
    step();
    UT_ASSERT(B.stick[BCU_AX_PED] != 1500);
    frames(1, 0u, k_zero);
    UT_EQ(B.stick[BCU_AX_PED], 1500);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_INCEPT_STALE));
    frames(BCU_SEN_OK_FRAMES, 0u, k_zero);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_INCEPT_STALE));
    UT_ASSERT((IO.dout & BCU_DOUT_FAULT) == 0u);
}

/* One toggling or glitching input at a time, each with its single specified response. */
/* @verifies LLR-BCU-SEN-004 LLR-BCU-SEN-005 LLR-BCU-SEN-006 LLR-BCU-SEN-007 LLR-BCU-LNK-011 LLR-BCU-ROB-001
   LLR-BCU-ROB-002 LLR-BCU-ROB-003 HLR-BCU-014 */
static void t_glitches(void)
{
    unsigned i;
    start();
    IO.gyro[BCU_GYRO_Q] = 500;
    frames(BCU_SEN_OK_FRAMES, 0u, k_zero);
    /* a gyro sample at the end of the range now and then, 8 in a second: the rate of the frame
       before is held, no fault, no failure, no step in the damping */
    for (i = 0; i < BCU_SPIKE_MAX * 20u; i++) {
        IO.gyro[BCU_GYRO_Q] = (azos_s16)(((i % 20u) == 0u) ? BCU_GYRO_SAT : 500);
        frames(1, 0u, k_zero);
        UT_EQ(B.rate[BCU_GYRO_Q], 500);
    }
    UT_ASSERT(B.gyro_ok && !bcu_fault_active(&B, BCU_FLT_GYRO_RANGE) && !bcu_fault_active(&B, BCU_FLT_GYRO_SPIKE));
    UT_EQ(B.gyro_trips, 0u);
    UT_EQ(B.log_count, 0u);
    /* three bad samples of every four, for ever: never four in a row, so the set never fails and
       the rate is up to 15 ms old. Reported as intermittent within the second (review R1,
       question 5); the set stays in use, the rate held */
    start();
    IO.gyro[BCU_GYRO_Q] = 500;
    frames(BCU_SEN_OK_FRAMES, 0u, k_zero);
    for (i = 0; i < 2u * BCU_SPIKE_WINDOW; i++) {
        IO.gyro_status = (azos_u8)(((i % 4u) != 0u) ? 1u : 0u);
        frames(1, 0u, k_zero);
        UT_EQ(B.rate[BCU_GYRO_Q], 500);
        if (i == BCU_SPIKE_MAX + 2u) UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_GYRO_SPIKE)); /* 8 held so far */
        if (i == BCU_SPIKE_MAX + 3u) UT_ASSERT(bcu_fault_active(&B, BCU_FLT_GYRO_SPIKE));  /* the ninth */
    }
    UT_ASSERT(B.gyro_ok && !bcu_fault_active(&B, BCU_FLT_GYRO_STATUS) && bcu_fault_active(&B, BCU_FLT_GYRO_SPIKE));
    UT_EQ(B.gyro_trips, 0u);
    UT_EQ(B.log_count, 1u);
    UT_EQ(IO.dout & BCU_DOUT_FAULT, BCU_DOUT_FAULT);
    IO.gyro_status = 0u; /* good again: reported until the end of the following window */
    frames(2u * BCU_SPIKE_WINDOW, 0u, k_zero);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_GYRO_SPIKE));
    UT_EQ(IO.dout & BCU_DOUT_FAULT, 0u);
    start();
    IO.gyro[BCU_GYRO_Q] = 500;
    frames(BCU_SEN_OK_FRAMES, 0u, k_zero);
    /* a gyro set that fails and recovers again and again: one record per failure, and from the
       third the damping stays off */
    for (i = 0; i < BCU_GYRO_TRIPS; i++) {
        IO.gyro_status = 1u;
        frames(BCU_SEN_BAD_FRAMES, 0u, k_zero);
        IO.gyro_status = 0u;
        frames(BCU_SEN_OK_FRAMES + 20u, 0u, k_zero);
    }
    UT_EQ(B.gyro_trips, BCU_GYRO_TRIPS);
    UT_ASSERT(!B.gyro_ok && B.rate[BCU_GYRO_Q] == 0 && bcu_fault_active(&B, BCU_FLT_GYRO_LATCH));
    /* an inceptor spike is held for its frame: the stick used never moves */
    start();
    IO.incept[BCU_AX_LAT] = 1000;
    frames(2, 0u, k_zero);
    for (i = 0; i < BCU_SPIKE_MAX; i++) {
        IO.incept[BCU_AX_LAT] = 25000;
        frames(1, 0u, k_zero);
        UT_EQ(B.stick[BCU_AX_LAT], 1000);
        IO.incept[BCU_AX_LAT] = 1000;
        frames(10, 0u, k_zero);
        UT_EQ(B.stick[BCU_AX_LAT], 1000);
    }
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_INCEPT_SPIKE)); /* 8 in a second: not reported */
    IO.incept[BCU_AX_LAT] = -25000;
    frames(1, 0u, k_zero);
    IO.incept[BCU_AX_LAT] = 1000;
    frames(1, 0u, k_zero);
    UT_EQ(B.stick[BCU_AX_LAT], 1000);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_INCEPT_SPIKE)); /* the ninth: reported at once */
    frames(BCU_SPIKE_WINDOW, 0u, k_zero);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_INCEPT_SPIKE)); /* until the end of the following window */
    frames(BCU_SPIKE_WINDOW, 0u, k_zero);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_INCEPT_SPIKE));
    /* a step that the next sample confirms is taken one frame late */
    IO.incept[BCU_AX_LAT] = 20000;
    frames(1, 0u, k_zero);
    UT_EQ(B.stick[BCU_AX_LAT], 1000);
    frames(1, 0u, k_zero);
    UT_EQ(B.stick[BCU_AX_LAT], 20000);
    /* the fastest hand (full travel in 0.2 s) is never held */
    for (i = 0; i < 40u; i++) {
        IO.incept[BCU_AX_LAT] = (azos_s16)(20000 - 750 * (int)(i + 1u));
        frames(1, 0u, k_zero);
        UT_EQ(B.stick[BCU_AX_LAT], (int)IO.incept[BCU_AX_LAT]);
    }
    /* a refused status frame every third frame is not used and not reported */
    start();
    frames(10, BCU_STS_F_LANE, k_zero);
    for (i = 0; i < 100u; i++) {
        IO.gyro_seq++;
        IO.incept_seq++;
        sts_all(BCU_STS_F_LANE, k_zero);
        if ((i % 3u) == 1u) {
            IO.rx[2][1][BCU_STS_O_POS] ^= 0x01u;
        }
        step();
    }
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_LINK_CRC));
    UT_EQ(IO.dout & BCU_DOUT_FAULT, 0u);
    /* refused in four frames in a row: reported, and kept until 200 ms of good frames */
    for (i = 0; i < BCU_LINK_BAD_FRAMES; i++) {
        UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_LINK_CRC));
        IO.gyro_seq++;
        IO.incept_seq++;
        sts_all(BCU_STS_F_LANE, k_zero);
        IO.rx[2][1][BCU_STS_O_POS] ^= 0x01u;
        step();
    }
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_LINK_CRC));
    UT_EQ(B.log[(B.log_head + BCU_LOG_N - 1u) % BCU_LOG_N].detail, 2u * BCU_STS_ID_ACT + 1u);
    UT_EQ(IO.dout & BCU_DOUT_FAULT, BCU_DOUT_FAULT);
    frames(BCU_SEN_OK_FRAMES - 1u, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_LINK_CRC));
    frames(1, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_LINK_CRC));
    UT_EQ(IO.dout & BCU_DOUT_FAULT, 0u);
}

/* ---- Backup link input ------------------------------------------------------------------------- */

/* @verifies LLR-BCU-LNK-010 LLR-BCU-LNK-011 LLR-BCU-LNK-012 LLR-BCU-LNK-013 HLR-BCU-006 */
static void t_link_in(void)
{
    unsigned i;
    start();
    /* nothing heard yet: no actuator known */
    IO.gyro_seq++;
    IO.incept_seq++;
    for (i = 0; i < BCU_LINK_TIMEOUT_FRAMES; i++) step();
    UT_EQ(B.n_known, 0);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_LINK_NONE));
    /* three channels: the middle position; flags of any heard channel count */
    sts(0, 0, BCU_STS_F_LANE, 1000);
    sts(0, 1, 0u, 3000);
    sts(0, 2, 0u, -500);
    sts(1, 0, 0u, 400);
    sts(1, 2, BCU_STS_F_BACKUP, 600);
    sts(2, 1, BCU_STS_F_LANE, -7000);
    step();
    UT_EQ(B.n_known, 3);
    UT_EQ(B.n_lane, 2);
    UT_EQ(B.n_backup, 1);
    UT_EQ(B.act_pos[0], 1000);
    UT_EQ(B.act_pos[1], 500); /* mean of two */
    UT_EQ(B.act_pos[2], -7000);
    UT_ASSERT(B.act_known[0] && B.act_known[1] && B.act_known[2] && !B.act_known[3]);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_LINK_NONE));
    /* a channel is heard for BCU_LINK_TIMEOUT_FRAMES - 1 more frames without a new status frame */
    for (i = 1; i < BCU_LINK_TIMEOUT_FRAMES; i++) {
        step();
        UT_EQ(B.n_known, 3);
    }
    step();
    UT_EQ(B.n_known, 0);
    /* a frame with a bad CRC, and one from the wrong place, are not used */
    sts(3, 0, BCU_STS_F_LANE, 100);
    IO.rx[3][0][BCU_STS_O_POS] ^= 0x01u;
    step();
    UT_ASSERT(!B.act_known[3]);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_LINK_CRC)); /* one refused frame is not a fault (t_glitches) */
    sts(3, 0, BCU_STS_F_LANE, 100);
    memcpy(IO.rx[3][1], IO.rx[3][0], BCU_STS_BYTES); /* channel 0's frame in channel 1's register */
    IO.rx_count[3][1]++;
    step();
    UT_ASSERT(B.act_known[3]);
    UT_EQ(B.ch[3][1].age > 0u, 1);
    /* all four known clears the fault, after 200 ms */
    frames(BCU_SEN_OK_FRAMES, BCU_STS_F_LANE, k_zero);
    UT_EQ(B.n_known, 4);
    UT_EQ(B.n_lane, 4);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_LINK_NONE) && !bcu_fault_active(&B, BCU_FLT_NO_CHANNEL));
}

/* ---- Engagement --------------------------------------------------------------------------------- */

/* @verifies LLR-BCU-ENG-001 LLR-BCU-ENG-002 LLR-BCU-ENG-003 LLR-BCU-ENG-004 LLR-BCU-OUT-001 LLR-BCU-OUT-002
   LLR-BCU-STP-001 LLR-BCU-STP-002 HLR-BCU-002 HLR-BCU-007 HLR-BCU-009 HLR-BCU-010 */
static void t_engage_auto(void)
{
    bcu_cmd_frame_t c;
    unsigned seq, wdg;
    start();
    /* not armed: no lane drives anything (power-up), and the unit stays in standby for ever */
    frames(1000, 0u, k_zero);
    UT_ASSERT(!bcu_engaged(&B) && !B.armed);
    UT_EQ(B.frame, 1000u);
    /* armed after one second of every actuator driven by a lane, not a frame earlier */
    frames(BCU_ARM_FRAMES - 1u, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(!B.armed);
    frames(1, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(B.armed && !bcu_engaged(&B));
    c = sent();
    UT_EQ(c.flags, 0);
    UT_EQ(IO.dout, 0);
    seq = c.seq;
    wdg = IO.wdg;
    frames(1, BCU_STS_F_LANE, k_zero);
    UT_EQ(sent().seq, (seq + 1u) & 0xFFu); /* one frame per cycle, numbered */
    UT_ASSERT(IO.wdg != wdg);             /* and the watchdog toggled */
    /* one actuator still driven: the primary system is alive, however long */
    sts(0, 0, BCU_STS_F_LANE, 0);
    frames(0, 0u, k_zero);
    {
        unsigned i;
        for (i = 0; i < 500u; i++) {
            IO.gyro_seq++;
            IO.incept_seq++;
            sts_all(0u, k_zero);
            sts(2, 1, BCU_STS_F_LANE, 0);
            step();
        }
    }
    UT_ASSERT(!bcu_engaged(&B));
    /* on the ground (for 100 ms: debounced) the unit does not engage by itself */
    IO.din = (azos_u8)BCU_DIN_WOW;
    frames(BCU_WOW_FRAMES, BCU_STS_F_LANE, k_zero);
    frames(500, 0u, k_zero);
    UT_ASSERT(!bcu_engaged(&B));
    /* an actuator whose channels are not heard: the state of the primary system is not known */
    frames_no_tail(BCU_LINK_TIMEOUT_FRAMES, 0u, k_zero);
    IO.din = 0u;
    frames_no_tail(500, 0u, k_zero);
    UT_ASSERT(!bcu_engaged(&B) && bcu_fault_active(&B, BCU_FLT_LINK_NONE));
    frames(BCU_SEN_OK_FRAMES, BCU_STS_F_LANE, k_zero); /* the fault clears 200 ms after the tail is heard */
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_LINK_NONE));
    /* airborne, every actuator known, none driven: engaged at the tenth frame */
    frames(BCU_ENGAGE_FRAMES - 1u, 0u, k_zero);
    UT_ASSERT(!bcu_engaged(&B));
    frames(1, 0u, k_zero);
    UT_ASSERT(bcu_engaged(&B) && !B.by_pilot);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_ENGAGE_AUTO) && !bcu_fault_active(&B, BCU_FLT_ENGAGE_PILOT));
    c = sent();
    UT_EQ(c.flags, BCU_CMD_F_ENGAGE);
    UT_EQ(IO.dout & BCU_DOUT_ENGAGED, BCU_DOUT_ENGAGED);
    /* latched: the lanes coming back do not take control back, in the air or on the ground */
    frames(1000, BCU_STS_F_LANE, k_zero);
    IO.din = (azos_u8)BCU_DIN_WOW;
    frames(1000, BCU_STS_F_LANE | BCU_STS_F_BACKUP, k_zero);
    UT_ASSERT(bcu_engaged(&B));
    UT_EQ(sent().flags, BCU_CMD_F_ENGAGE);
    /* engaged with no channel in backup mode on an actuator: reported */
    frames(BCU_LINK_TIMEOUT_FRAMES, 0u, k_zero);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_NO_CHANNEL));
    UT_EQ(IO.dout & BCU_DOUT_FAULT, BCU_DOUT_FAULT);
    frames(BCU_SEN_OK_FRAMES, BCU_STS_F_BACKUP, k_zero);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_NO_CHANNEL));
    UT_EQ(IO.dout & BCU_DOUT_FAULT, 0u);
}

/* @verifies LLR-BCU-ENG-003 LLR-BCU-ENG-004 HLR-BCU-008 HLR-BCU-009 */
static void t_engage_pilot_and_reset(void)
{
    unsigned i;
    start();
    IO.din = (azos_u8)(BCU_DIN_WOW | BCU_DIN_SWITCH);
    /* the guarded switch engages after 20 ms, armed or not, on the ground or not, lanes driving or not */
    frames(BCU_SWITCH_FRAMES - 1u, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(!bcu_engaged(&B));
    frames(1, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(bcu_engaged(&B) && B.by_pilot && bcu_fault_active(&B, BCU_FLT_ENGAGE_PILOT));
    /* a bounce shorter than that does not */
    start();
    for (i = 0; i < 50u; i++) {
        IO.din = (azos_u8)((i % BCU_SWITCH_FRAMES) != 0u ? BCU_DIN_SWITCH : 0u);
        frames(1, BCU_STS_F_LANE, k_zero);
    }
    UT_ASSERT(!bcu_engaged(&B));
    /* reset: only on the ground, with the switch open, with the reset held 0.5 s */
    IO.din = (azos_u8)BCU_DIN_SWITCH;
    frames(BCU_SWITCH_FRAMES, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(bcu_engaged(&B));
    IO.din = (azos_u8)BCU_DIN_RESET; /* in the air */
    frames(1000, BCU_STS_F_BACKUP, k_zero);
    UT_ASSERT(bcu_engaged(&B));
    IO.din = (azos_u8)(BCU_DIN_RESET | BCU_DIN_WOW | BCU_DIN_SWITCH); /* switch still closed */
    frames(1000, BCU_STS_F_BACKUP, k_zero);
    UT_ASSERT(bcu_engaged(&B));
    IO.din = (azos_u8)BCU_DIN_WOW; /* no reset pressed */
    frames(1000, BCU_STS_F_BACKUP, k_zero);
    UT_ASSERT(bcu_engaged(&B));
    IO.din = (azos_u8)(BCU_DIN_RESET | BCU_DIN_WOW);
    frames(BCU_RESET_FRAMES - 1u, BCU_STS_F_BACKUP, k_zero);
    UT_ASSERT(bcu_engaged(&B));
    frames(1, BCU_STS_F_BACKUP, k_zero);
    UT_ASSERT(!bcu_engaged(&B) && !B.armed);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_RESET) && !bcu_fault_active(&B, BCU_FLT_ENGAGE_PILOT));
    UT_EQ(sent().flags, BCU_CMD_F_RESET);
    UT_EQ(IO.dout & BCU_DOUT_ENGAGED, 0u);
    /* the reset flag is sent for 10 frames, then nothing */
    frames(BCU_RESET_SEND_FRAMES - 1u, BCU_STS_F_LANE, k_zero);
    UT_EQ(sent().flags, BCU_CMD_F_RESET);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_RESET));
    frames(1, BCU_STS_F_LANE, k_zero);
    UT_EQ(sent().flags, 0);
    /* after the reset it must be armed again before it engages by itself */
    IO.din = 0u;
    frames(500, 0u, k_zero);
    UT_ASSERT(!bcu_engaged(&B));
}

/* ---- Discretes, hand-back and restart -------------------------------------------------------- */

/* @verifies LLR-BCU-DIN-001 LLR-BCU-ENG-003 LLR-BCU-ENG-004 LLR-BCU-ENG-006 LLR-BCU-ENG-008 LLR-BCU-ENG-009
   LLR-BCU-OUT-002 HLR-BCU-007 HLR-BCU-009 HLR-BCU-013 HLR-BCU-015 */
static void t_discretes(void)
{
    unsigned i;
    start();
    UT_ASSERT(B.wow); /* the unit starts on the ground */
    frames(BCU_ARM_FRAMES, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(B.armed && !B.wow);
    /* on the ground, the oleo switch bouncing open for up to 95 ms at a time while no lane drives:
       the unit stays on the ground and does not engage */
    IO.din = (azos_u8)BCU_DIN_WOW;
    frames(BCU_WOW_FRAMES, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(B.wow);
    for (i = 0; i < 400u; i++) {
        IO.din = (azos_u8)(((i % BCU_WOW_FRAMES) < (BCU_WOW_FRAMES - 1u)) ? 0u : BCU_DIN_WOW);
        frames(1, 0u, k_zero);
        UT_ASSERT(B.wow && !bcu_engaged(&B));
    }
    /* open for 100 ms: airborne, and the unit engages in that frame (the lanes were lost long ago) */
    IO.din = 0u;
    frames(BCU_WOW_FRAMES - 1u, 0u, k_zero);
    UT_ASSERT(B.wow && !bcu_engaged(&B));
    frames(1, 0u, k_zero);
    UT_ASSERT(!B.wow && bcu_engaged(&B));
    /* BACKUP RESET pressed in the air and held through the touchdown: no reset, however long */
    IO.din = (azos_u8)BCU_DIN_RESET;
    frames(100, BCU_STS_F_BACKUP, k_zero);
    IO.din = (azos_u8)(BCU_DIN_RESET | BCU_DIN_WOW);
    frames(4u * BCU_RESET_FRAMES, BCU_STS_F_BACKUP, k_zero);
    UT_ASSERT(bcu_engaged(&B) && !bcu_fault_active(&B, BCU_FLT_RESET_STUCK));
    /* held for 5 s: reported stuck for maintenance; the backup stays available */
    frames(BCU_RESET_STUCK_FRAMES - 100u - 4u * BCU_RESET_FRAMES, BCU_STS_F_BACKUP, k_zero);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_RESET_STUCK) && bcu_engaged(&B));
    UT_EQ(IO.dout & BCU_DOUT_FAULT, 0u);
    UT_EQ(sent().flags & BCU_CMD_F_FAULT, 0u);
    /* released, then pressed again on the ground: the reset after 0.5 s */
    IO.din = (azos_u8)BCU_DIN_WOW;
    frames(1, BCU_STS_F_BACKUP, k_zero);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_RESET_STUCK));
    IO.din = (azos_u8)(BCU_DIN_RESET | BCU_DIN_WOW);
    frames(BCU_RESET_FRAMES - 1u, BCU_STS_F_BACKUP, k_zero);
    UT_ASSERT(bcu_engaged(&B));
    frames(1, BCU_STS_F_BACKUP, k_zero);
    UT_ASSERT(!bcu_engaged(&B) && bcu_fault_active(&B, BCU_FLT_RESET));
    /* hand-back read-back: every channel still in backup mode after the reset flag is reported
       after 200 ms, on the fault output; it clears 200 ms after the channels are back */
    IO.din = (azos_u8)BCU_DIN_WOW;
    frames(BCU_RESET_SEND_FRAMES + BCU_HANDBACK_FRAMES - 2u, BCU_STS_F_LATCH, k_zero);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_HANDBACK));
    frames(2, BCU_STS_F_LATCH, k_zero);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_HANDBACK) && !bcu_engaged(&B));
    UT_EQ(B.log[(B.log_head + BCU_LOG_N - 1u) % BCU_LOG_N].detail, 0u);
    UT_EQ(IO.dout & BCU_DOUT_FAULT, BCU_DOUT_FAULT);
    frames(BCU_SEN_OK_FRAMES, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_HANDBACK));
    /* only the tail left in backup mode: that actuator is named */
    for (i = 0; i < BCU_HANDBACK_FRAMES; i++) {
        IO.gyro_seq++;
        IO.incept_seq++;
        sts_all(BCU_STS_F_LANE, k_zero);
        sts(BCU_ACT_TAIL, 1, BCU_STS_F_LATCH, 0);
        step();
    }
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_HANDBACK));
    UT_EQ(B.log[(B.log_head + BCU_LOG_N - 1u) % BCU_LOG_N].detail, (unsigned)BCU_ACT_TAIL);
    /* "engaged in backup mode" is not the latch: a channel that stands by does not send it, and
       the read-back does not wait for it (R1-006) */
    frames(BCU_SEN_OK_FRAMES, BCU_STS_F_LANE, k_zero);
    frames(2u * BCU_HANDBACK_FRAMES, BCU_STS_F_LANE | BCU_STS_F_BACKUP, k_zero);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_HANDBACK));
}

/* @verifies LLR-BCU-ENG-010 LLR-BCU-ENG-004 LLR-BCU-ENG-009 HLR-BCU-009 HLR-BCU-013 HLR-BCU-015 */
static void t_reset_again(void)
{
    unsigned i;
    start();
    frames(BCU_ARM_FRAMES, BCU_STS_F_LANE, k_zero);
    IO.din = (azos_u8)BCU_DIN_SWITCH;
    frames(BCU_SWITCH_FRAMES, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(bcu_engaged(&B));
    IO.din = (azos_u8)BCU_DIN_WOW;
    frames(BCU_WOW_FRAMES, BCU_STS_F_BACKUP | BCU_STS_F_LATCH, k_zero);
    IO.din = (azos_u8)(BCU_DIN_WOW | BCU_DIN_RESET);
    frames(BCU_RESET_FRAMES, BCU_STS_F_BACKUP | BCU_STS_F_LATCH, k_zero);
    UT_ASSERT(!bcu_engaged(&B) && (sent().flags & BCU_CMD_F_RESET) != 0u);
    /* one channel of the tail missed the ten frames; the button still held from the first press:
       nothing more is sent, however long (a held or stuck button does nothing by itself) */
    for (i = 0; i < 3u * BCU_RESET_FRAMES; i++) {
        IO.gyro_seq++;
        IO.incept_seq++;
        sts_all(BCU_STS_F_LANE, k_zero);
        sts(BCU_ACT_TAIL, 1, BCU_STS_F_LATCH, 0);
        step();
        if (i >= BCU_RESET_SEND_FRAMES) UT_EQ(sent().flags & BCU_CMD_F_RESET, 0u);
    }
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_HANDBACK) && !bcu_engaged(&B));
    /* armed again meanwhile; released, then pressed in the air: nothing */
    frames(BCU_ARM_FRAMES, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(B.armed);
    IO.din = (azos_u8)BCU_DIN_RESET;
    frames(BCU_WOW_FRAMES + 2u * BCU_RESET_FRAMES, BCU_STS_F_LANE, k_zero);
    UT_EQ(sent().flags & BCU_CMD_F_RESET, 0u);
    /* released, on the ground, pressed for 0.5 s: the reset flag again for ten frames, and one
       record; the unit stays in standby and armed */
    IO.din = (azos_u8)BCU_DIN_WOW;
    frames(BCU_WOW_FRAMES, BCU_STS_F_LANE, k_zero);
    IO.din = (azos_u8)(BCU_DIN_WOW | BCU_DIN_RESET);
    frames(BCU_RESET_FRAMES - 1u, BCU_STS_F_LANE, k_zero);
    UT_EQ(sent().flags & BCU_CMD_F_RESET, 0u);
    frames(1, BCU_STS_F_LANE, k_zero);
    UT_EQ(sent().flags & (BCU_CMD_F_RESET | BCU_CMD_F_ENGAGE), BCU_CMD_F_RESET);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_RESET) && !bcu_engaged(&B) && B.armed && !B.resume_ok);
    frames(BCU_RESET_SEND_FRAMES - 1u, BCU_STS_F_LANE, k_zero);
    UT_EQ(sent().flags & BCU_CMD_F_RESET, BCU_CMD_F_RESET);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_RESET));
    frames(1, BCU_STS_F_LANE, k_zero);
    UT_EQ(sent().flags & BCU_CMD_F_RESET, 0u);
    /* still held: not sent a second time */
    frames(3u * BCU_RESET_FRAMES, BCU_STS_F_LANE, k_zero);
    UT_EQ(sent().flags & BCU_CMD_F_RESET, 0u);
    /* a reset discrete closed since the start of the unit never counts */
    start();
    IO.din = (azos_u8)(BCU_DIN_WOW | BCU_DIN_RESET);
    for (i = 0; i < 3u * BCU_RESET_FRAMES; i++) {
        frames(1, BCU_STS_F_LANE, k_zero);
        UT_EQ(sent().flags & BCU_CMD_F_RESET, 0u);
    }
}

/* The unit's side of a restart, with a stub that sends what a waiting channel sends: latched in
   backup mode, not engaged (IR-MCE-04, IR-MCE-06). That the MCE model really sends this is shown
   by t_real_restart_auto and t_real_restart_switch. */
/* @verifies LLR-BCU-ENG-007 LLR-BCU-ENG-011 LLR-BCU-LAW-005 LLR-BCU-INI-002 LLR-BCU-OUT-003 HLR-BCU-016 HLR-BCU-010 */
static void t_resume(void)
{
    static const int pos[BCU_ACTS] = { 2000, 6500, 3500, 9000 };
    static const int pos2[BCU_ACTS] = { 2600, 6000, 3900, 11000 };
    const unsigned wait = BCU_STS_F_LATCH;
    unsigned i;
    int a;
    /* the unit restarts while engaged (watchdog, power): every channel waits, latched, none
       driven by its lane. It takes them back after 50 ms, its first commands where the rams are */
    start();
    frames(BCU_RESUME_CONFIRM_FRAMES - 1u, wait, pos);
    UT_ASSERT(!bcu_engaged(&B));
    UT_EQ(IO.wdg_budget, BCU_RESTARTS_ENGAGED); /* about to take it back: its watchdog may try as when engaged */
    frames(1, wait, pos2);
    UT_ASSERT(bcu_engaged(&B) && B.resumed && !B.by_pilot);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_ENGAGE_RESUME) && !bcu_fault_active(&B, BCU_FLT_ENGAGE_AUTO));
    UT_EQ(sent().flags, BCU_CMD_F_ENGAGE);
    for (a = 0; a < BCU_ACTS; a++) UT_NEAR(B.servo[a], pos2[a], 60); /* the rams of that frame, not of the first */
    UT_EQ(IO.dout & BCU_DOUT_FAULT, 0u);
    UT_EQ(IO.wdg_budget, BCU_RESTARTS_ENGAGED);
    /* the trims are then frozen as after any engagement */
    frames(500, BCU_STS_F_BACKUP | BCU_STS_F_LATCH, k_zero);
    for (a = 0; a < BCU_ACTS; a++) UT_NEAR(B.servo[a], pos2[a], 60);
    /* the confirmation is 20 ms and not one frame: a unit that restarts while it stands by, the
       lanes healthy, and one, two or three status frames in a row that say "latched, not driven"
       on every channel (wrong flags behind a good CRC, twelve times over): no engagement, as
       often as it happens. Nor with the latch bit alone wrong for any time: a lane drives */
    start();
    for (i = 0; i < 12u; i++) {
        frames(1u + (i % 3u), wait, pos);
        UT_ASSERT(!bcu_engaged(&B));
        frames(1, BCU_STS_F_LANE, pos);
        UT_ASSERT(!bcu_engaged(&B));
    }
    frames(BCU_RESUME_FRAMES, BCU_STS_F_LANE | BCU_STS_F_LATCH, pos);
    UT_ASSERT(!bcu_engaged(&B) && !B.resume_ok);
    UT_ASSERT(BCU_RESUME_CONFIRM_FRAMES > 3u);
    /* "engaged in backup mode" without the latch is not what a waiting channel sends (it cannot
       be engaged with no unit to follow) and not what the unit waits for (R1-001) */
    start();
    frames(BCU_RESUME_FRAMES, BCU_STS_F_BACKUP, pos);
    UT_ASSERT(!bcu_engaged(&B));
    /* the guarded switch still closed, as the pilot left it: engaged at the fourth frame, before
       the 50 ms. It is recorded as both, and the trims are set in that frame (R1-002) */
    start();
    IO.din = (azos_u8)BCU_DIN_SWITCH;
    frames(BCU_SWITCH_FRAMES - 1u, wait | BCU_STS_F_SWITCH, pos);
    UT_ASSERT(!bcu_engaged(&B));
    frames(1, wait | BCU_STS_F_SWITCH, pos2);
    UT_ASSERT(bcu_engaged(&B) && B.by_pilot && B.resumed);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_ENGAGE_PILOT) && bcu_fault_active(&B, BCU_FLT_ENGAGE_RESUME));
    for (a = 0; a < BCU_ACTS; a++) UT_NEAR(B.servo[a], pos2[a], 60);
    /* the same with the lanes driving (a unit that restarted in standby, then the switch): the
       trims are set too; it is not a taking back */
    start();
    IO.din = (azos_u8)BCU_DIN_SWITCH;
    frames(BCU_SWITCH_FRAMES - 1u, BCU_STS_F_LANE | BCU_STS_F_SWITCH, pos);
    frames(1, BCU_STS_F_LANE | BCU_STS_F_SWITCH, pos2);
    UT_ASSERT(bcu_engaged(&B) && B.by_pilot && !B.resumed);
    for (a = 0; a < BCU_ACTS; a++) UT_NEAR(B.servo[a], pos2[a], 60);
    /* the switch before any position is known (no status frame yet): engaged all the same
       (HLR-BCU-008), and the trims are set in the first frame that knows the rams */
    start();
    IO.din = (azos_u8)BCU_DIN_SWITCH;
    for (i = 0; i < BCU_SWITCH_FRAMES + 3u; i++) {
        IO.gyro_seq++;
        IO.incept_seq++;
        step();
    }
    UT_ASSERT(bcu_engaged(&B) && B.snap_trim);
    for (a = 0; a < BCU_ACTS; a++) UT_NEAR(B.servo[a], 0, 40);
    frames(1, wait | BCU_STS_F_SWITCH, pos);
    UT_ASSERT(!B.snap_trim);
    for (a = 0; a < BCU_ACTS; a++) UT_NEAR(B.servo[a], pos[a], 60);
    frames(100, BCU_STS_F_BACKUP | BCU_STS_F_LATCH | BCU_STS_F_SWITCH, pos2); /* once: then frozen */
    for (a = 0; a < BCU_ACTS; a++) UT_NEAR(B.servo[a], pos[a], 60);
    /* a lane still driving an actuator: no taking back (the unit never claims a driven actuator),
       and the read-back reports the channels left latched */
    start();
    for (i = 0; i < 2u * BCU_RESUME_FRAMES; i++) {
        IO.gyro_seq++;
        IO.incept_seq++;
        sts_all(wait, pos);
        sts(0, 0, BCU_STS_F_LANE, pos[0]);
        step();
    }
    UT_ASSERT(!bcu_engaged(&B) && bcu_fault_active(&B, BCU_FLT_HANDBACK));
    UT_EQ(IO.wdg_budget, BCU_RESTARTS_STANDBY); /* the first second is over */
    /* after the first second nothing is taken back */
    frames(BCU_RESUME_FRAMES, wait, pos);
    UT_ASSERT(!bcu_engaged(&B));
    /* one actuator without a latched channel: not taken back */
    start();
    for (i = 0; i < BCU_RESUME_FRAMES; i++) {
        IO.gyro_seq++;
        IO.incept_seq++;
        sts_all(wait, pos);
        for (a = 0; a < (int)BCU_MCE_CH; a++) sts(BCU_ACT_LEFT, a, 0u, pos[BCU_ACT_LEFT]);
        step();
    }
    UT_ASSERT(!bcu_engaged(&B));
    /* a power-up with every channel driven by its lane, or none in backup mode: standby */
    start();
    frames(BCU_RESUME_FRAMES, 0u, pos);
    UT_ASSERT(!bcu_engaged(&B));
    UT_EQ(IO.wdg_budget, BCU_RESTARTS_STANDBY);
}

/* ---- Trim --------------------------------------------------------------------------------------- */

/* @verifies LLR-BCU-LAW-005 LLR-BCU-LAW-006 LLR-BCU-INI-001 HLR-BCU-004 HLR-BCU-010 */
static void t_trim(void)
{
    static const int pos[BCU_ACTS] = { 2000, 6500, 3500, 9000 }; /* a hover: collective up, some cyclic, pedal */
    static const int moved[BCU_ACTS] = { -9000, -9000, -9000, -9000 };
    azos_s16 before[BCU_ACTS];
    int a;
    start();
    /* at power-up, before anything is known: lever in the middle gives servos in the middle */
    IO.gyro_seq++;
    IO.incept_seq++;
    step();
    for (a = 0; a < BCU_ACTS; a++) UT_NEAR(B.servo[a], 0, 40);
    /* standing by, the trim brings the unit's own commands onto the positions the lanes hold */
    IO.incept[BCU_AX_LON] = 3000; /* the pilot holds some stick: the trim absorbs it */
    frames(6u * (unsigned)BCU_TRIM_DIV, BCU_STS_F_LANE, pos);
    for (a = 0; a < BCU_ACTS; a++) UT_NEAR(B.servo[a], pos[a], 60);
    UT_NEAR(sent().pos[BCU_ACT_TAIL], pos[BCU_ACT_TAIL], 60);
    /* a unit that has just started has no trim to keep: the first frame that knows every ram sets
       the trims, so its commands are where the lanes hold the rams at once, not after 10 s */
    start();
    IO.incept[BCU_AX_LON] = 3000;
    frames(1, BCU_STS_F_LANE, pos);
    for (a = 0; a < BCU_ACTS; a++) UT_NEAR(B.servo[a], pos[a], 60);
    /* from then on it follows slowly: after one time constant of a step it has covered 63 % of it */
    start();
    frames(1, BCU_STS_F_LANE, k_zero);
    frames((unsigned)BCU_TRIM_DIV, BCU_STS_F_LANE, pos);
    UT_NEAR(B.servo[BCU_ACT_TAIL] / (double)pos[BCU_ACT_TAIL], 0.632, 0.02);
    /* engaged: the trim is frozen whatever the actuators do, and the stick moves the servos around it */
    start();
    frames(6u * (unsigned)BCU_TRIM_DIV, BCU_STS_F_LANE, pos);
    IO.din = (azos_u8)BCU_DIN_SWITCH;
    frames(BCU_SWITCH_FRAMES, BCU_STS_F_LANE, pos);
    UT_ASSERT(bcu_engaged(&B));
    for (a = 0; a < BCU_ACTS; a++) {
        UT_NEAR(B.servo[a], pos[a], 60); /* no step at the engagement */
        before[a] = B.servo[a];
    }
    frames(3000, BCU_STS_F_BACKUP, moved);
    for (a = 0; a < BCU_ACTS; a++) UT_EQ(B.servo[a], before[a]);
    IO.incept[BCU_AX_PED] = 3000; /* 0.1 of travel: 0.06 of tail servo */
    frames(1, BCU_STS_F_BACKUP, moved);
    UT_NEAR((B.servo[BCU_ACT_TAIL] - before[BCU_ACT_TAIL]) / 32767.0, 0.06, 0.002);
    IO.gyro[BCU_GYRO_R] = 500; /* 10 deg/s of yaw rate: -0.087 of tail servo */
    frames(1, BCU_STS_F_BACKUP, moved);
    UT_NEAR((B.servo[BCU_ACT_TAIL] - before[BCU_ACT_TAIL]) / 32767.0, 0.06 - 0.0873, 0.002);
    /* an actuator not known in standby: the trims wait */
    start();
    frames(100, BCU_STS_F_LANE, pos);
    frames_no_tail(BCU_LINK_TIMEOUT_FRAMES, BCU_STS_F_LANE, pos);
    for (a = 0; a < BCU_ACTS; a++) before[a] = B.servo[a];
    frames_no_tail(300, BCU_STS_F_LANE, moved);
    for (a = 0; a < BCU_ACTS; a++) UT_EQ(B.servo[a], before[a]);
}

/* ---- Fault records ------------------------------------------------------------------------------ */

/* @verifies LLR-BCU-FLT-001 LLR-BCU-FLT-002 LLR-BCU-FLT-003 LLR-BCU-FLT-004 LLR-BCU-FLT-005 LLR-BCU-FLT-006
   LLR-BCU-CAT-001 HLR-BCU-011 */
static void t_fault_log(void)
{
    const bcu_fault_rec_t *r;
    unsigned i;
    start();
    frames(7, 0u, k_zero);
    UT_EQ(B.log_count, 0);
    IO.gyro_status = 0x21u;
    frames(BCU_SEN_BAD_FRAMES, 0u, k_zero);
    /* one record with the eight fields */
    UT_EQ(B.log_count, 1);
    r = &B.log[0];
    UT_EQ(r->time_ms, (7u + BCU_SEN_BAD_FRAMES) * BCU_FRAME_MS);
    UT_EQ(r->code, BCU_FLT_GYRO_STATUS);
    UT_EQ(r->severity, BCU_AZOS_SEV_CAUTION);
    UT_EQ(r->source, BCU_ST_STANDBY);
    UT_EQ(r->file, BCU_FILE_BCU);
    UT_ASSERT(r->func != NULL && strcmp(r->func, "gyros") == 0);
    UT_ASSERT(r->line > 0u);
    UT_EQ(r->detail, 0x21u);
    /* not written again while it stays; written again when it comes back */
    frames(50, 0u, k_zero);
    UT_EQ(B.log_count, 1);
    IO.gyro_status = 0u;
    frames(BCU_SEN_OK_FRAMES, 0u, k_zero);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_GYRO_STATUS));
    IO.gyro_status = 1u;
    frames(BCU_SEN_BAD_FRAMES, 0u, k_zero);
    UT_EQ(B.log_count, 2);
    UT_EQ(B.log[1].detail, 1u);
    IO.gyro_status = 0u;
    /* the ring keeps the last BCU_LOG_N records */
    for (i = 0; i < 2u * BCU_LOG_N; i++) {
        bcu_fault(&B, BCU_FLT_PARAM, (i % 2u) == 0u, 1u, "x", 1u, 0u);
    }
    UT_EQ(B.log_count, 2u + BCU_LOG_N);
    UT_EQ(B.log_head, (2u + BCU_LOG_N) % BCU_LOG_N);
    /* catalogue: severity and text of every code used; an unknown code is refused */
    UT_EQ(bcu_fault_severity(BCU_FLT_ENGAGE_AUTO), BCU_AZOS_SEV_WARNING);
    UT_EQ(bcu_fault_severity(BCU_FLT_RESET), BCU_AZOS_SEV_INFO);
    UT_EQ(bcu_fault_severity(200u), BCU_AZOS_SEV_FATAL);
    UT_ASSERT(strstr(bcu_fault_text(BCU_FLT_ENGAGE_PILOT), "guarded") != NULL);
    UT_ASSERT(bcu_fault_text(200u)[0] == '\0');
    i = B.log_count;
    bcu_fault(&B, (azos_u16)BCU_FAULT_CODES, AZOS_TRUE, 1u, "x", 1u, 0u);
    bcu_fault(NULL, BCU_FLT_PARAM, AZOS_TRUE, 1u, "x", 1u, 0u);
    UT_EQ(B.log_count, i);
    UT_ASSERT(!bcu_fault_active(&B, (azos_u16)BCU_FAULT_CODES) && !bcu_fault_active(NULL, BCU_FLT_PARAM));
    /* no registers: reported, nothing else done; a NULL unit: nothing */
    bcu_init(&B, NULL);
    step();
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_PARAM));
    UT_EQ(B.log[0].code, BCU_FLT_PARAM);
    bcu_step(NULL);
    bcu_init(NULL, &IO);
    UT_ASSERT(!bcu_engaged(NULL));
}

/* ---- Guarded switch monitor ---------------------------------------------------------------------- */

/* @verifies LLR-BCU-ENG-005 LLR-BCU-LNK-012 LLR-BCU-OUT-002 LLR-BCU-ROB-001 HLR-BCU-008 HLR-BCU-012 HLR-BCU-014 */
static void t_switch_monitor(void)
{
    unsigned i, n;
    start();
    /* both poles open, then both closed (the unit engages): no disagreement */
    frames(100, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_SWITCH));
    UT_EQ(B.n_heard, BCU_ACTS * (int)BCU_MCE_CH);
    UT_EQ(B.n_switch, 0);
    UT_EQ(sent().flags & BCU_CMD_F_FAULT, 0u);
    /* the pole to the MCE closed alone: reported after 200 ms, not before; the unit does not engage */
    frames(BCU_SWITCH_DIS_FRAMES - 1u, BCU_STS_F_LANE | BCU_STS_F_SWITCH, k_zero);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_SWITCH));
    frames(1, BCU_STS_F_LANE | BCU_STS_F_SWITCH, k_zero);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_SWITCH) && !bcu_engaged(&B));
    UT_EQ(B.n_switch, BCU_ACTS * (int)BCU_MCE_CH);
    UT_EQ(B.log[B.log_count - 1u].detail, 2u);
    /* it is a fault of the unit: the fault output, and the flag that tells the MCE "not available" */
    UT_EQ(IO.dout & BCU_DOUT_FAULT, BCU_DOUT_FAULT);
    UT_EQ(sent().flags & BCU_CMD_F_FAULT, BCU_CMD_F_FAULT);
    /* the disagreement comes and goes every 100 ms: one record, the fault and the flag steady until
       200 ms of agreement */
    n = B.log_count;
    for (i = 0; i < 10u; i++) {
        frames(20, BCU_STS_F_LANE, k_zero);
        UT_ASSERT(bcu_fault_active(&B, BCU_FLT_SWITCH));
        UT_EQ(sent().flags & BCU_CMD_F_FAULT, BCU_CMD_F_FAULT);
        frames(20, BCU_STS_F_LANE | BCU_STS_F_SWITCH, k_zero);
    }
    UT_EQ(B.log_count, n);
    frames(BCU_SEN_OK_FRAMES - 1u, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_SWITCH));
    frames(1, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_SWITCH));
    UT_EQ(sent().flags & BCU_CMD_F_FAULT, 0u);
    /* the pole to the unit closed alone: the unit engages on it (it cannot know which pole is
       wrong), and reports the disagreement; the channels would not follow (IR-MCE-02) */
    IO.din = (azos_u8)BCU_DIN_SWITCH;
    frames(BCU_SWITCH_DIS_FRAMES, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(bcu_engaged(&B) && bcu_fault_active(&B, BCU_FLT_SWITCH));
    UT_EQ(B.log[B.log_count - 1u].detail, 1u);
    /* one channel alone that sees the switch is enough to agree with the unit's pole */
    for (i = 0; i < BCU_SEN_OK_FRAMES; i++) {
        sts_all(BCU_STS_F_LANE, k_zero);
        sts(1, 2, BCU_STS_F_LANE | BCU_STS_F_SWITCH, 0);
        IO.gyro_seq++;
        IO.incept_seq++;
        step();
    }
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_SWITCH));
    UT_EQ(B.n_switch, 1);
    /* nothing heard: no comparison */
    start();
    IO.din = (azos_u8)BCU_DIN_WOW;
    for (i = 0; i < 2u * BCU_SWITCH_DIS_FRAMES; i++) {
        IO.gyro_seq++;
        IO.incept_seq++;
        step();
    }
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_SWITCH));
}

/* ---- Command direction of the link, failed channels ------------------------------------------ */

/** n frames in which every channel answers flags; channel k of actuator a repeats its last status frame. */
static void frames_frozen(unsigned n, unsigned flags, int a, int k)
{
    unsigned i;
    for (i = 0; i < n; i++) {
        azos_u8 keep[BCU_STS_BYTES];
        memcpy(keep, IO.rx[a][k], sizeof(keep));
        IO.gyro_seq++;
        IO.incept_seq++;
        sts_all(flags, k_zero);
        memcpy(IO.rx[a][k], keep, sizeof(keep)); /* the same bytes again: a good CRC, an old sequence number */
        step();
    }
}

/* @verifies LLR-BCU-LNK-014 LLR-BCU-LNK-012 LLR-BCU-OUT-002 HLR-BCU-017 HLR-BCU-006 */
static void t_link_follow(void)
{
    unsigned i;
    start();
    frames(100, BCU_STS_F_LANE, k_zero);
    UT_EQ(B.active, 0u);
    /* one channel of the tail no longer takes the unit's frames (it echoes an old number; its
       status frames still arrive): a maintenance record after 25 ms that names it, and the backup
       stays available, because the tail has two channels that follow */
    for (i = 0; i < BCU_LINK_TIMEOUT_FRAMES; i++) {
        UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_LINK_CHAN));
        frames_frozen(1, BCU_STS_F_LANE, BCU_ACT_TAIL, 2);
    }
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_LINK_CHAN) && !bcu_fault_active(&B, BCU_FLT_LINK_ACT));
    UT_EQ(B.log[(B.log_head + BCU_LOG_N - 1u) % BCU_LOG_N].detail, (unsigned)BCU_ACT_TAIL * BCU_STS_ID_ACT + 2u);
    UT_EQ(bcu_fault_severity(BCU_FLT_LINK_CHAN), BCU_AZOS_SEV_ADVISORY);
    UT_EQ(IO.dout & BCU_DOUT_FAULT, 0u);
    UT_EQ(sent().flags & BCU_CMD_F_FAULT, 0u);
    UT_EQ(B.n_heard, BCU_ACTS * (int)BCU_MCE_CH); /* heard all the same: the old check saw nothing */
    /* it follows again: cleared after 200 ms */
    frames(BCU_SEN_OK_FRAMES - 1u, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_LINK_CHAN));
    frames(1, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_LINK_CHAN));
    /* the three channels of the tail: the backup cannot move that actuator. A fault of the unit,
       on the fault output and in the flag that tells the MCE "not available" */
    for (i = 0; i < BCU_LINK_TIMEOUT_FRAMES; i++) {
        azos_u8 keep[BCU_MCE_CH][BCU_STS_BYTES];
        UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_LINK_ACT));
        memcpy(keep, IO.rx[BCU_ACT_TAIL], sizeof(keep));
        IO.gyro_seq++;
        IO.incept_seq++;
        sts_all(BCU_STS_F_LANE, k_zero);
        memcpy(IO.rx[BCU_ACT_TAIL], keep, sizeof(keep));
        step();
    }
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_LINK_ACT) && !bcu_fault_active(&B, BCU_FLT_LINK_CHAN));
    UT_EQ(B.log[(B.log_head + BCU_LOG_N - 1u) % BCU_LOG_N].detail, (unsigned)BCU_ACT_TAIL);
    UT_EQ(IO.dout & BCU_DOUT_FAULT, BCU_DOUT_FAULT);
    UT_EQ(sent().flags & BCU_CMD_F_FAULT, BCU_CMD_F_FAULT);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_LINK_NONE)); /* every actuator is still heard */
    frames(BCU_SEN_OK_FRAMES, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_LINK_ACT));
    UT_EQ(IO.dout & BCU_DOUT_FAULT, 0u);
    /* a channel that has never taken a frame echoes 0 for ever: found after the start as well */
    start();
    for (i = 0; i < 2u * BCU_LINK_TIMEOUT_FRAMES; i++) {
        bcu_sts_frame_t f;
        IO.gyro_seq++;
        IO.incept_seq++;
        sts_all(BCU_STS_F_LANE, k_zero);
        f.act = (azos_u8)BCU_ACT_FWD;
        f.ch = 0u;
        f.seq = 0u;
        f.flags = (azos_u8)BCU_STS_F_LANE;
        f.pos = 0;
        bcu_link_sts_encode(&f, IO.rx[BCU_ACT_FWD][0]);
        step();
    }
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_LINK_CHAN));
    /* Review R1, question 4, as it stands (FMEA B14, open): an MCE channel that repeats an old
       status frame with "driven by my lane" is found by this check and recorded, but its flag
       still counts, so the unit does not engage by itself when the lanes are lost. The guarded
       switch engages it */
    start();
    frames(BCU_ARM_FRAMES, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(B.armed);
    frames_frozen(500, 0u, BCU_ACT_LEFT, 1); /* its last frame said "driven" */
    UT_ASSERT(!bcu_engaged(&B) && bcu_fault_active(&B, BCU_FLT_LINK_CHAN));
    UT_EQ(B.n_lane, 1);
    IO.din = (azos_u8)BCU_DIN_SWITCH;
    frames_frozen(BCU_SWITCH_FRAMES, 0u, BCU_ACT_LEFT, 1);
    UT_ASSERT(bcu_engaged(&B));
}

/* @verifies LLR-BCU-LNK-010 LLR-BCU-LNK-012 LLR-BCU-LAW-005 HLR-BCU-006 HLR-BCU-010 */
static void t_failed_channel(void)
{
    static const int pos[BCU_ACTS] = { 3000, 3000, 3000, 3000 };
    unsigned i;
    int a;
    azos_s16 before[BCU_ACTS];
    /* review finding R1-009: forward actuator, channel A silent, B failed with its LVDT at the
       stop, C good. The position is C's, not the mean of B and C */
    start();
    for (i = 0; i < 6u * (unsigned)BCU_TRIM_DIV; i++) {
        IO.gyro_seq++;
        IO.incept_seq++;
        sts_all(BCU_STS_F_LANE, pos);
        IO.rx_count[BCU_ACT_FWD][0]--; /* A: nothing new */
        sts(BCU_ACT_FWD, 1, BCU_STS_F_FAILED, 32767);
        step();
    }
    UT_EQ(B.act_pos[BCU_ACT_FWD], 3000);
    UT_EQ(B.n_pos, BCU_ACTS);
    UT_NEAR(B.servo[BCU_ACT_FWD], 3000, 60);
    UT_EQ(B.active, 0u);
    /* three channels, one failed and far off: the mean of the two others (the middle value would
       have been one of them) */
    sts_all(BCU_STS_F_LANE, pos);
    sts(BCU_ACT_LEFT, 0, BCU_STS_F_LANE, 2000);
    sts(BCU_ACT_LEFT, 1, BCU_STS_F_FAILED, -30000);
    sts(BCU_ACT_LEFT, 2, BCU_STS_F_LANE, 4000);
    IO.gyro_seq++;
    IO.incept_seq++;
    step();
    UT_EQ(B.act_pos[BCU_ACT_LEFT], 3000);
    /* every heard channel of an actuator failed: it is known (its channels answer the question
       "does a lane drive you"), but it has no position: the trims wait where they are */
    for (a = 0; a < BCU_ACTS; a++) before[a] = B.servo[a];
    for (i = 0; i < 300u; i++) {
        int k;
        IO.gyro_seq++;
        IO.incept_seq++;
        sts_all(BCU_STS_F_LANE, k_zero);
        for (k = 0; k < (int)BCU_MCE_CH; k++) sts(BCU_ACT_TAIL, k, BCU_STS_F_FAILED, 32767);
        step();
    }
    UT_EQ(B.n_known, BCU_ACTS);
    UT_EQ(B.n_pos, BCU_ACTS - 1);
    for (a = 0; a < BCU_ACTS; a++) UT_EQ(B.servo[a], before[a]);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_LINK_NONE));
}

/* ---- Self-test ------------------------------------------------------------------------------------ */

/* @verifies LLR-BCU-BIT-001 LLR-BCU-BIT-002 LLR-BCU-BIT-003 LLR-BCU-OUT-003 LLR-BCU-STP-001 LLR-BCU-INI-001
   HLR-BCU-018 */
static void t_self_test(void)
{
    bcu_kat_t bad;
    azos_s32 *answers[3];
    unsigned i, f, wdg, tx;
    start();
    /* the stored answers are those of the unit's own arithmetic; any one of the twelve off by one
       count, either way, fails the test, and so does no table */
    UT_ASSERT(B.kat != NULL && bcu_kat(B.kat));
    UT_ASSERT(!bcu_kat(NULL));
    answers[0] = bad.law;
    answers[1] = bad.mix;
    answers[2] = bad.unmix;
    for (f = 0; f < 3u; f++) {
        for (i = 0; i < (unsigned)BCU_AXES; i++) {
            bad = *B.kat;
            answers[f][i] += 1;
            UT_ASSERT(!bcu_kat(&bad));
            answers[f][i] -= 2;
            UT_ASSERT(!bcu_kat(&bad));
        }
    }
    /* and they are the real-number law within a count or two: collective 0.7, and so on */
    UT_NEAR(B.kat->law[BCU_AX_COLL] / 32767.0, 0.7, 1e-4);
    UT_NEAR(B.kat->law[BCU_AX_LON] / 32767.0, 0.6 * 0.3 + 0.5 * (-8.0 * 3.14159265 / 180.0), 2e-3);
    UT_NEAR(B.kat->mix[BCU_ACT_RIGHT] / 32767.0, 0.6 * (2.0 * 0.7 - 1.0) - 0.4 * (B.kat->law[BCU_AX_LAT] / 32767.0), 1e-3);
    /* healthy: the test passes every frame and nothing is reported */
    frames(300, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(!B.halted);
    UT_EQ(B.active, 0u);
    UT_EQ(IO.wdg_budget, BCU_RESTARTS_STANDBY);
    /* a wrong answer (a processor that computes wrongly): in that frame and in every frame after
       it no watchdog toggle, no command frame, the fault output alone, the allowed restarts as they
       were; one record */
    bad = *B.kat;
    bad.mix[BCU_ACT_TAIL] += 1;
    wdg = IO.wdg;
    tx = IO.tx_count;
    B.kat = &bad;
    IO.dout = (azos_u8)BCU_DOUT_ENGAGED;
    IO.wdg_budget = 7u;
    for (i = 0; i < 50u; i++) {
        frames(1, BCU_STS_F_LANE, k_zero);
        UT_ASSERT(B.halted && bcu_fault_active(&B, BCU_FLT_SELFTEST));
        UT_EQ(IO.wdg, wdg);
        UT_EQ(IO.tx_count, tx);
        UT_EQ(IO.dout, BCU_DOUT_FAULT);
        UT_EQ(IO.wdg_budget, 7u);
    }
    UT_EQ(B.log_count, 1u);
    UT_EQ(bcu_fault_severity(BCU_FLT_SELFTEST), BCU_AZOS_SEV_FATAL);
    B.kat = NULL; /* stopped means stopped: a good table later does not start it again */
    frames(5, BCU_STS_F_LANE, k_zero);
    UT_EQ(IO.tx_count, tx);
    /* started again (its watchdog): its own table, the test passes, it runs, and it records that
       it was restarted, for maintenance only */
    IO.restarts = 1u;
    bcu_init(&B, &IO);
    frames(BCU_SEN_OK_FRAMES, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(!B.halted && bcu_fault_active(&B, BCU_FLT_RESTART));
    UT_EQ(B.log[0].detail, 1u);
    UT_ASSERT(IO.wdg != wdg || IO.tx_count != tx);
    UT_EQ(IO.dout & BCU_DOUT_FAULT, 0u);
    UT_EQ(sent().flags & BCU_CMD_F_FAULT, 0u);
    /* restarts allowed: one while it stands by, three while it is engaged */
    UT_EQ(IO.wdg_budget, BCU_RESTARTS_STANDBY);
    IO.din = (azos_u8)BCU_DIN_SWITCH;
    frames(BCU_SWITCH_FRAMES, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(bcu_engaged(&B));
    UT_EQ(IO.wdg_budget, BCU_RESTARTS_ENGAGED);
    /* the frame clock against the oscillator of the watchdog: 10 % either way is in tolerance */
    start();
    for (i = 0; i < 100u; i++) {
        IO.osc = (azos_u16)(IO.osc + ((i % 2u) == 0u ? BCU_OSC_TOL : (0u - BCU_OSC_TOL)));
        frames(1, BCU_STS_F_LANE, k_zero);
    }
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_CLOCK));
    /* one late frame now and then is not a clock failure */
    for (i = 0; i < 100u; i++) {
        if ((i % 10u) == 0u) IO.osc = (azos_u16)(IO.osc + 2u * BCU_OSC_TOL);
        frames(1, BCU_STS_F_LANE, k_zero);
    }
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_CLOCK));
    /* frames one count beyond the tolerance, long: reported at the fourth, on the fault output; the
       unit keeps running; cleared after 200 ms in step */
    for (i = 0; i < BCU_SEN_BAD_FRAMES; i++) {
        UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_CLOCK));
        IO.osc = (azos_u16)(IO.osc + BCU_OSC_TOL + 1u);
        frames(1, BCU_STS_F_LANE, k_zero);
    }
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_CLOCK) && !B.halted);
    UT_EQ(B.log[(B.log_head + BCU_LOG_N - 1u) % BCU_LOG_N].detail, BCU_OSC_PER_FRAME + BCU_OSC_TOL + 1u);
    UT_EQ(IO.dout & BCU_DOUT_FAULT, BCU_DOUT_FAULT);
    frames(BCU_SEN_OK_FRAMES, BCU_STS_F_LANE, k_zero);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_CLOCK));
    /* and short (a frame timer that runs fast), across the wrap of the 16-bit count */
    IO.osc = 65000u;
    bcu_init(&B, &IO);
    for (i = 0; i < BCU_SEN_BAD_FRAMES; i++) {
        IO.osc = (azos_u16)(IO.osc - BCU_OSC_TOL - 1u);
        frames(1, BCU_STS_F_LANE, k_zero);
    }
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_CLOCK));
    UT_EQ(B.log[(B.log_head + BCU_LOG_N - 1u) % BCU_LOG_N].detail, BCU_OSC_PER_FRAME - BCU_OSC_TOL - 1u);
}

/* ---- The unit with the MCE and actuator models (sim/mce.c, sim/actuator.c): no stub ---------- */

static act_sys_t PS;
static heli_t PH;
static heli_in_t PHI;
static e2e_tx_t p_tx[ACT_CH][ACT_N];
static bool p_lane[ACT_CH];     /* the lane runs: engage relay closed, fresh commands */
static double p_cmd[ACT_N];     /* what the lanes command */
static bool p_unit_runs;
static long p_steps;
static uint8_t p_tx_seen;
static uint8_t p_din;
static const double P_DT = WORLD_STEP_US * 1e-6;

/** One frame of the three lanes: a halted lane's watchdog has opened its engage relay; its MCE
    channels stay powered. */
static void p_lanes(void)
{
    uint8_t l, a;
    uint8_t dlc = bus_can_defs[BC_ACT_CMD].dlc;
    for (l = 0; l < ACT_CH; l++) {
        act_sys_power(&PS, l, p_lane[l], true);
        for (a = 0; a < ACT_N && p_lane[l]; a++) {
            hal_mce_cmd_t m;
            uint8_t d[BP_CAN_DATA_MAX];
            memset(&m, 0, sizeof(m));
            m.pos = (float)p_cmd[a];
            m.engage = 1u;
            mce_icd_cmd_encode(&m, d);
            e2e_protect(&p_tx[l][a], bus_can_data_id((uint8_t)BC_ACT_CMD, a, l), d, dlc);
            (void)act_sys_bus_cmd(&PS, l, a, d, dlc);
        }
    }
}

/** One frame of the unit: the status frames the MCE channels really send, its discretes, its
    command frame to every channel. */
static void p_unit(void)
{
    uint8_t a, k;
    IO.gyro_seq++;
    IO.incept_seq++;
    IO.din = p_din;
    act_sys_backup_switch(&PS, (p_din & BCU_DIN_SWITCH) != 0u); /* the second pole of the switch */
    for (a = 0; a < BCU_ACTS; a++) {
        for (k = 0; k < BCU_MCE_CH; k++) {
            uint8_t f[BCU_STS_BYTES];
            if (act_sys_backup_status(&PS, a, k, f)) {
                memcpy(IO.rx[a][k], f, sizeof(f));
                IO.rx_count[a][k]++;
            }
        }
    }
    IO.osc = (azos_u16)(IO.osc + BCU_OSC_PER_FRAME);
    if (p_unit_runs) {
        bcu_step(&B);
        if (IO.tx_count != p_tx_seen) {
            p_tx_seen = IO.tx_count;
            act_sys_backup_cmd(&PS, IO.tx);
        }
    }
}

static void p_step(void)
{
    if ((p_steps % (long)(FCS_DT / P_DT + 0.5)) == 0) p_lanes();
    if ((p_steps % (long)BCUH_TICKS_PER_FRAME) == 0) p_unit();
    act_sys_step(&PS, &PH, &PHI, P_DT);
    p_steps++;
}

static void p_run(double seconds)
{
    long n = (long)(seconds / P_DT + 0.5);
    while (n-- > 0) p_step();
}

/** Run to the end of the unit's next frame. */
static void p_frame(void)
{
    do {
        p_step();
    } while ((p_steps % (long)BCUH_TICKS_PER_FRAME) != 1);
}

static void p_setup(const double cmd[ACT_N])
{
    double pos[ACT_N] = { 0.0, 0.0, 0.0, 0.0 };
    int l;
    memset(&PH, 0, sizeof(PH));
    memset(&PHI, 0, sizeof(PHI));
    memset(p_tx, 0, sizeof(p_tx));
    PH.hyd[0] = PH.hyd[1] = EHSA_P_NOM_BAR;
    PH.omega = LOAD_OMEGA0;
    PH.thrust = 27000.0;
    PHI.act_external = true;
    act_sys_init(&PS, 0x2468ACEu);
    act_sys_reset(&PS, pos);
    for (l = 0; l < ACT_CH; l++) p_lane[l] = true;
    memcpy(p_cmd, cmd, sizeof(p_cmd));
    p_steps = 0;
    p_unit_runs = true;
    p_din = 0u;
    start();
    p_tx_seen = IO.tx_count;
}

/** MCE channels latched in backup mode; with engaged, only those whose power stage is on. */
static int p_backup(bool engaged)
{
    int a, k, n = 0;
    for (a = 0; a < ACT_N; a++) {
        for (k = 0; k < ACT_CH; k++) {
            const mce_chan_t *c = &PS.u[a].ch[k];
            n += (c->bk_mode && (!engaged || c->state == HAL_MCE_ST_ENGAGED)) ? 1 : 0;
        }
    }
    return n;
}

/** MCE channels engaged by their lanes. */
static int p_by_lane(void)
{
    int a, k, n = 0;
    for (a = 0; a < ACT_N; a++) {
        for (k = 0; k < ACT_CH; k++) n += (!PS.u[a].ch[k].bk_mode && PS.u[a].ch[k].state == HAL_MCE_ST_ENGAGED) ? 1 : 0;
    }
    return n;
}

/** Largest difference between a servo command of the unit and its ram, of the half stroke. */
static double p_cmd_step(void)
{
    double worst = 0.0;
    int a;
    for (a = 0; a < ACT_N; a++) {
        double d = fabs((double)B.servo[a] / (double)BCU_Q15_ONE - PS.u[a].x);
        worst = (d > worst) ? d : worst;
    }
    return worst;
}

/** The unit's watchdog restarts it: it is away for gap_s, then starts from nothing on the same
    registers. Returns the frames it took to engage again, or -1 when it did not within 1 s. */
static int p_restart(double gap_s, double *step_at_engage)
{
    int f;
    p_unit_runs = false;
    p_run(gap_s);
    bcu_init(&B, &IO);
    p_tx_seen = IO.tx_count;
    p_unit_runs = true;
    while ((p_steps % (long)BCUH_TICKS_PER_FRAME) != 0) p_step(); /* up to the unit's next frame */
    for (f = 1; f <= (int)BCU_RESUME_FRAMES; f++) {
        p_frame();
        if (bcu_engaged(&B)) {
            *step_at_engage = p_cmd_step();
            return f;
        }
    }
    return -1;
}

static const double k_p_hover[ACT_N] = { 0.10, 0.10, 0.10, 0.10 };

/* Review finding R1-001: three lanes halt, the unit engages by itself; then the unit restarts. */
/* @verifies LLR-BCU-ENG-007 LLR-BCU-ENG-011 LLR-BCU-LNK-012 LLR-BCU-LAW-005 HLR-BCU-016 HLR-BCU-010 HLR-BCU-006 */
static void t_real_restart_auto(void)
{
    static const double gaps[] = { 0.100, 0.005 };
    unsigned g;
    int l;
    p_setup(k_p_hover);
    p_run(2.0);
    UT_ASSERT(B.armed && !bcu_engaged(&B));
    UT_EQ(p_by_lane(), ACT_N * ACT_CH);
    UT_EQ(B.active, 0u);
    for (l = 0; l < ACT_CH; l++) p_lane[l] = false;
    p_run(0.5);
    UT_ASSERT(bcu_engaged(&B) && !B.by_pilot);
    UT_EQ(p_backup(true), ACT_N * ACT_CH);
    for (g = 0; g < sizeof(gaps) / sizeof(gaps[0]); g++) {
        bcu_sts_frame_t s;
        uint8_t fr[BCU_STS_BYTES];
        double step_size = 1.0;
        int frames_to_engage;
        /* while the unit is away every channel stays latched and stands by: it says "latched", not
           "engaged in backup mode" (IR-MCE-04, IR-MCE-06). The first build of the unit waited for
           the second, and a stub sent it */
        p_unit_runs = false;
        p_run(0.050);
        UT_EQ(p_backup(false), ACT_N * ACT_CH);
        UT_EQ(p_backup(true), 0);
        UT_ASSERT(act_sys_backup_status(&PS, 2, 1, fr) && bcu_link_sts_decode(fr, &s));
        UT_EQ(s.flags, BCU_STS_F_LATCH);
        frames_to_engage = p_restart(gaps[g], &step_size);
        if (!ut_listing()) {
            printf("    restart %3.0f ms: engaged again in frame %d, command step %.4f, tail ram %.3f\n", gaps[g] * 1000.0,
                   frames_to_engage, step_size, PS.u[ACT_N - 1].x);
        }
        /* taken back at the fourth frame (20 ms), the first commands where the rams are */
        UT_EQ(frames_to_engage, (int)BCU_RESUME_CONFIRM_FRAMES);
        UT_ASSERT(B.resumed && !B.by_pilot && bcu_fault_active(&B, BCU_FLT_ENGAGE_RESUME));
        UT_ASSERT(step_size < 0.02);
        p_run(0.1);
        UT_EQ(p_backup(true), ACT_N * ACT_CH);
        UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_NO_CHANNEL) && !bcu_fault_active(&B, BCU_FLT_HANDBACK));
        UT_EQ(IO.dout, BCU_DOUT_ENGAGED);
        p_run(5.0);
        UT_ASSERT(bcu_engaged(&B));
        UT_EQ(p_backup(true), ACT_N * ACT_CH);
        UT_ASSERT(p_cmd_step() < 0.02);
    }
}

/* Review finding R1-002: the pilot selected the backup, the switch stays closed, the unit restarts. */
/* @verifies LLR-BCU-ENG-011 LLR-BCU-ENG-003 LLR-BCU-LAW-005 HLR-BCU-016 HLR-BCU-010 HLR-BCU-008 */
static void t_real_restart_switch(void)
{
    static const double held[ACT_N] = { 0.30, 0.10, 0.10, -0.30 };
    double before[ACT_N], step_size = 1.0, moved = 0.0;
    int frames_to_engage, a;
    p_setup(held);
    p_run(15.0); /* the rams went to these positions after the unit's start: the trims follow in 2.56 s */
    UT_ASSERT(p_cmd_step() < 0.02);
    p_din = (uint8_t)BCU_DIN_SWITCH;
    p_run(5.0);
    UT_ASSERT(bcu_engaged(&B) && B.by_pilot);
    UT_EQ(p_backup(true), ACT_N * ACT_CH);
    for (a = 0; a < ACT_N; a++) UT_NEAR(PS.u[a].x, held[a], 0.02);
    frames_to_engage = p_restart(0.100, &step_size);
    /* engaged by the switch at the fourth frame (the taking back needs as long: it is recorded as
       both); its commands are the rams of that frame, not the inceptors alone (which are zero here) */
    UT_EQ(frames_to_engage, (int)BCU_SWITCH_FRAMES);
    UT_ASSERT(B.by_pilot && B.resumed);
    UT_ASSERT(step_size < 0.02);
    for (a = 0; a < ACT_N; a++) before[a] = PS.u[a].x;
    p_run(1.0);
    for (a = 0; a < ACT_N; a++) {
        double d = fabs(PS.u[a].x - before[a]);
        moved = (d > moved) ? d : moved;
    }
    if (!ut_listing()) {
        printf("    restart with the switch closed: command step %.4f, rams moved %.4f in the second after it (FWD %.3f)\n",
               step_size, moved, PS.u[0].x);
    }
    UT_ASSERT(moved < 0.02);
    UT_NEAR(PS.u[0].x, 0.30, 0.02); /* before the fix: 0.002 */
    UT_EQ(p_backup(true), ACT_N * ACT_CH);
}

/* Review finding R1-006: one channel misses the ten frames with the reset flag. */
/* @verifies LLR-BCU-ENG-009 LLR-BCU-ENG-010 LLR-BCU-LNK-012 HLR-BCU-015 HLR-BCU-009 */
static void t_real_handback(void)
{
    p_setup(k_p_hover);
    p_run(2.0);
    p_din = (uint8_t)BCU_DIN_SWITCH;
    p_run(0.5);
    UT_ASSERT(bcu_engaged(&B));
    UT_EQ(p_backup(true), ACT_N * ACT_CH);
    p_din = (uint8_t)BCU_DIN_WOW; /* landed, the switch open */
    p_run(1.0);
    p_din = (uint8_t)(BCU_DIN_WOW | BCU_DIN_RESET);
    p_run(0.495);
    PS.u[0].cf[0].on[MCE_F_HALT] = true; /* channel A of the forward actuator stops for 100 ms */
    p_run(0.100);
    PS.u[0].cf[0].on[MCE_F_HALT] = false;
    UT_ASSERT(!bcu_engaged(&B));
    UT_EQ(p_backup(false), 1);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_HANDBACK)); /* not before its 200 ms */
    /* the read-back: reported 200 ms after the reset flag, naming the forward actuator, on the fault
       output. The button is still held: nothing is sent again */
    p_run(0.3);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_HANDBACK) && PS.u[0].ch[0].bk_mode);
    UT_EQ(B.log[(B.log_head + BCU_LOG_N - 1u) % BCU_LOG_N].detail, 0u);
    UT_EQ(IO.dout & BCU_DOUT_FAULT, BCU_DOUT_FAULT);
    UT_EQ(p_by_lane(), ACT_N * ACT_CH - 1);
    /* released, and pressed again: the flag is sent again, the channel is back with its lane, and
       the report clears */
    p_din = (uint8_t)BCU_DIN_WOW;
    p_run(0.2);
    UT_ASSERT(PS.u[0].ch[0].bk_mode);
    p_din = (uint8_t)(BCU_DIN_WOW | BCU_DIN_RESET);
    p_run(0.6);
    UT_EQ(p_backup(false), 0);
    p_din = (uint8_t)BCU_DIN_WOW;
    p_run(1.0);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_HANDBACK) && !bcu_engaged(&B));
    UT_EQ(IO.dout & BCU_DOUT_FAULT, 0u);
    UT_EQ(p_by_lane(), ACT_N * ACT_CH);
}

/** The "backup available" bit of a channel, as its lane reads it. */
static bool p_available(uint8_t a, uint8_t k)
{
    hal_mce_status_t st;
    memset(&st, 0, sizeof(st));
    return act_sys_status(&PS, k, a, &st) && ((st.disc & HAL_MCE_DISC_BK_LINK) != 0u);
}

/* Review finding R1-008: the link open towards one channel, then towards a whole actuator. */
/* @verifies LLR-BCU-LNK-014 LLR-BCU-OUT-002 HLR-BCU-017 */
static void t_real_link_open(void)
{
    uint8_t a, k;
    int l;
    p_setup(k_p_hover);
    p_run(2.0);
    UT_EQ(B.active, 0u);
    /* lane A's channel of the tail: recorded, named, and the backup still available on every
       other channel (the unit does not put it on its fault output) */
    act_sys_backup_open(&PS, (uint8_t)BCU_ACT_TAIL, 0, true);
    p_run(0.2);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_LINK_CHAN) && !bcu_fault_active(&B, BCU_FLT_LINK_ACT));
    UT_EQ(B.log[(B.log_head + BCU_LOG_N - 1u) % BCU_LOG_N].detail, (unsigned)BCU_ACT_TAIL * BCU_STS_ID_ACT);
    UT_EQ(IO.dout & BCU_DOUT_FAULT, 0u);
    for (a = 0; a < ACT_N; a++) {
        for (k = 0; k < ACT_CH; k++) UT_EQ(p_available(a, k), !(a == (uint8_t)BCU_ACT_TAIL && k == 0u));
    }
    /* the whole branch to the tail: every channel still answers (twelve heard), and the unit
       reports that it cannot move the tail; every channel then says "not available" */
    for (k = 0; k < ACT_CH; k++) act_sys_backup_open(&PS, (uint8_t)BCU_ACT_TAIL, k, true);
    p_run(0.3);
    UT_EQ(B.n_heard, ACT_N * ACT_CH);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_LINK_ACT) && !bcu_fault_active(&B, BCU_FLT_LINK_NONE));
    UT_EQ(B.log[(B.log_head + BCU_LOG_N - 1u) % BCU_LOG_N].detail, (unsigned)BCU_ACT_TAIL);
    UT_EQ(IO.dout & BCU_DOUT_FAULT, BCU_DOUT_FAULT);
    for (a = 0; a < ACT_N; a++) {
        for (k = 0; k < ACT_CH; k++) UT_ASSERT(!p_available(a, k));
    }
    /* and what it means on the day: the lanes lost, the unit engages, the tail does not follow */
    for (l = 0; l < ACT_CH; l++) p_lane[l] = false;
    p_run(0.5);
    UT_ASSERT(bcu_engaged(&B) && bcu_fault_active(&B, BCU_FLT_NO_CHANNEL));
    UT_EQ(p_backup(true), (ACT_N - 1) * ACT_CH);
    /* the branch mended: the tail follows, and the reports clear */
    act_faults_clear(&PS);
    p_run(0.5);
    UT_EQ(p_backup(true), ACT_N * ACT_CH);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_LINK_ACT) && !bcu_fault_active(&B, BCU_FLT_NO_CHANNEL));
}

/* ---- Independence of the source ----------------------------------------------------------------- */

/** True when the line has none of the words the unit must not use, outside comments and strings:
    floating-point types and dynamic memory. in_comment carries a block comment over the lines. */
static bool words_ok(const char *line, bool *in_comment)
{
    static const char *const banned[] = { "float", "double", "azos_f32", "azos_f64", "malloc", "calloc", "realloc", "free", "alloca" };
    const char *c = line;
    bool ok = true;
    while (*c != '\0') {
        if (*in_comment) {
            if (c[0] == '*' && c[1] == '/') {
                *in_comment = false;
                c++;
            }
            c++;
        } else if (c[0] == '/' && c[1] == '*') {
            *in_comment = true;
            c += 2;
        } else if (c[0] == '/' && c[1] == '/') {
            break;
        } else if (*c == '"') {
            c++;
            while (*c != '\0' && *c != '"') c += (*c == '\\' && c[1] != '\0') ? 2 : 1;
            if (*c == '"') c++;
        } else if ((*c >= 'a' && *c <= 'z') || (*c >= 'A' && *c <= 'Z') || *c == '_') {
            char word[40];
            unsigned n = 0u, k;
            while ((*c >= 'a' && *c <= 'z') || (*c >= 'A' && *c <= 'Z') || (*c >= '0' && *c <= '9') || *c == '_') {
                if (n + 1u < sizeof(word)) word[n++] = *c;
                c++;
            }
            word[n] = '\0';
            for (k = 0; k < sizeof(banned) / sizeof(banned[0]); k++) ok = ok && (strcmp(word, banned[k]) != 0);
        } else {
            c++;
        }
    }
    return ok;
}

/** True when every #include of the file is in the allowed list and no line uses a banned word; counts the lines. */
static bool includes_ok(const char *name, const char *const *allowed, int n_allowed, int *lines)
{
    static const char *const roots[] = { "", "../", "../../" };
    char path[160], line[400];
    FILE *f = NULL;
    bool ok = true;
    bool in_comment = false;
    unsigned r;
    int i;
    for (r = 0; r < sizeof(roots) / sizeof(roots[0]) && f == NULL; r++) {
        snprintf(path, sizeof(path), "%sapps/backup/%s", roots[r], name);
        f = fopen(path, "r");
    }
    if (f == NULL) {
        return false;
    }
    while (fgets(line, sizeof(line), f) != NULL) {
        const char *inc = strstr(line, "#include");
        (*lines)++;
        if (!words_ok(line, &in_comment)) {
            printf("    %s uses floating point or dynamic memory: %s", name, line);
            ok = false;
        }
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

/* @verifies HLR-BCU-001 */
static void t_independent(void)
{
    /* the unit's own files, the type names, and NULL: nothing of apps/fcs, the kernel services,
       the port or the HAL */
    static const char *const allowed[] = { "<stddef.h>",     "\"azos/azos_types.h\"", "\"bcu.h\"",
                                           "\"bcu_link.h\"", "\"bcu_params.h\"",      "\"bcu_faults.h\"" };
    static const char *const files[] = { "bcu.c", "bcu.h", "bcu_link.c", "bcu_link.h", "bcu_params.h", "bcu_faults.h" };
    unsigned i;
    int lines = 0, own = 0;
    for (i = 0; i < sizeof(files) / sizeof(files[0]); i++) {
        int before = lines;
        UT_ASSERT(includes_ok(files[i], allowed, (int)(sizeof(allowed) / sizeof(allowed[0])), &lines));
        if (strstr(files[i], "_params") == NULL && strstr(files[i], "_faults") == NULL) own += lines - before;
    }
    if (!ut_listing()) {
        printf("    backup control unit: %d lines of its own in 4 files (generated headers not counted)\n", own);
    }
    UT_ASSERT(own > 500 && own < 1700); /* small enough to review line by line */
    /* no floating point and no dynamic memory: includes_ok read every line of the six files for
       the words. The reader itself is checked here, so that this assertion can fail (review
       finding R1-013: the first version compared sizeof, which an azos_f32 passes too).
       tools/check_rules.py (rule BARE-1) checks the same, and recursion, in CI */
    {
        bool c = false;
        UT_ASSERT(!words_ok("    azos_f32 trim;\n", &c) && !words_ok("x = (float)y;\n", &c) && !words_ok("p = malloc(4u);\n", &c));
        UT_ASSERT(!words_ok("double d; /* note */\n", &c) && !words_ok("    free(p);\n", &c));
        UT_ASSERT(words_ok("azos_s32 trim; /* no float, no malloc */\n", &c) && words_ok("// double\n", &c));
        UT_ASSERT(words_ok("const azos_char *t = \"float\";\n", &c) && words_ok("azos_s32 floating, freed;\n", &c));
        UT_ASSERT(words_ok("/* a block comment that names double\n", &c) && c && words_ok("   and float */ azos_u8 x;\n", &c) && !c);
        UT_ASSERT(!words_ok("/* open */ azos_f64 x; /* and again\n", &c) && c);
    }
}

void suite_bcu(void);

void suite_bcu(void)
{
    static const ut_case_t cases[] = {
        { "BCU link: CRC-8, command and status frames, every bit error refused", t_link },
        { "BCU law: stick gain, rate damping, pedal feedforward, in integers", t_law },
        { "BCU mixing and its inverse over the whole travel", t_mix },
        { "BCU sensors: stale, out of range, failed; what is held; confirmation", t_sensors },
        { "BCU glitches: gyro and stick spikes held, intermittent gyro latched, link noise", t_glitches },
        { "BCU link input: channels heard, middle position, timeouts, bad frames", t_link_in },
        { "BCU engagement by itself: armed, airborne, known, 50 ms, latched", t_engage_auto },
        { "BCU engagement by the guarded switch; reset on the ground only", t_engage_pilot_and_reset },
        { "BCU discretes: weight on wheels debounced, reset needs a fresh press, hand-back", t_discretes },
        { "BCU restart while engaged: the engagement is taken back from the MCE", t_resume },
        { "BCU reset again in standby: a fresh press on the ground sends the flag again", t_reset_again },
        { "BCU link commands: a channel or an actuator that does not take them", t_link_follow },
        { "BCU failed channel: its ram position is not used", t_failed_channel },
        { "BCU self-test: known answers, stop on a wrong one, frame clock, restarts allowed", t_self_test },
        { "BCU with the MCE model: lanes lost, engaged, restart, taken back", t_real_restart_auto },
        { "BCU with the MCE model: restart with the guarded switch closed, no step", t_real_restart_switch },
        { "BCU with the MCE model: a channel misses the reset, read-back, reset again", t_real_handback },
        { "BCU with the MCE model: link open to a channel, then to an actuator", t_real_link_open },
        { "BCU trim: follows in standby, frozen when engaged, no step", t_trim },
        { "BCU fault records: eight fields, once per occurrence, ring", t_fault_log },
        { "BCU guarded switch: the two poles compared, fault flag to the MCE", t_switch_monitor },
        { "BCU source: no include outside the unit, no float, no dynamic memory, size", t_independent },
    };
    (void)ut_run("Backup control unit", cases, UT_COUNT(cases));
}
