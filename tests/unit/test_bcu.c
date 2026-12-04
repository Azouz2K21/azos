/**
 * @file test_bcu.c
 * @brief Unit tests of the backup control unit (apps/backup): the backup link frames, the direct
 *        law and the mixing in integers, the sensor checks, what it learns from the motor control
 *        electronics, the engagement logic, the trim, the fault records; and the arbitration in
 *        the simulated motor control electronics (sim/mce.c).
 */
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "actuator.h"
#include "bcu.h"
#include "bcu_link.h"
#include "ut.h"

static bcu_t B;
static bcu_io_t IO;

/* ---- Helpers ---------------------------------------------------------------------------------- */

/** One status frame from an MCE channel into the unit's receive register. */
static void sts(int a, int k, unsigned flags, int pos)
{
    bcu_sts_frame_t s;
    s.act = (azos_u8)a;
    s.ch = (azos_u8)k;
    s.seq = 0u;
    s.flags = (azos_u8)flags;
    s.pos = (azos_s16)pos;
    bcu_link_sts_encode(&s, IO.rx[a][k]);
    IO.rx_count[a][k]++;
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
        bcu_step(&B);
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
        bcu_step(&B);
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
        bcu_step(&B);
        UT_ASSERT(B.gyro_ok);
    }
    IO.incept_seq++;
    sts_all(0u, k_zero);
    bcu_step(&B);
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
        bcu_step(&B);
    }
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_INCEPT_STALE));
    IO.incept[BCU_AX_PED] = 1500;
    IO.gyro_seq++;
    sts_all(0u, k_zero);
    bcu_step(&B);
    UT_ASSERT(B.stick[BCU_AX_PED] != 1500);
    frames(1, 0u, k_zero);
    UT_EQ(B.stick[BCU_AX_PED], 1500);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_INCEPT_STALE));
    frames(BCU_SEN_OK_FRAMES, 0u, k_zero);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_INCEPT_STALE));
    UT_ASSERT((IO.dout & BCU_DOUT_FAULT) == 0u);
}

/* One toggling or glitching input at a time, each with its single specified response. */
/* @verifies LLR-BCU-SEN-004 LLR-BCU-SEN-005 LLR-BCU-SEN-006 LLR-BCU-LNK-011 LLR-BCU-ROB-001 LLR-BCU-ROB-002
   HLR-BCU-014 */
static void t_glitches(void)
{
    unsigned i;
    start();
    IO.gyro[BCU_GYRO_Q] = 500;
    frames(BCU_SEN_OK_FRAMES, 0u, k_zero);
    /* a gyro sample at the end of the range every third frame: the rate of the frame before is
       held, no fault, no failure, no step in the damping */
    for (i = 0; i < 200u; i++) {
        IO.gyro[BCU_GYRO_Q] = (azos_s16)(((i % 3u) == 0u) ? BCU_GYRO_SAT : 500);
        frames(1, 0u, k_zero);
        UT_EQ(B.rate[BCU_GYRO_Q], 500);
    }
    UT_ASSERT(B.gyro_ok && !bcu_fault_active(&B, BCU_FLT_GYRO_RANGE));
    UT_EQ(B.gyro_trips, 0u);
    UT_EQ(B.log_count, 0u);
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
        bcu_step(&B);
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
        bcu_step(&B);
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
    for (i = 0; i < BCU_LINK_TIMEOUT_FRAMES; i++) bcu_step(&B);
    UT_EQ(B.n_known, 0);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_LINK_NONE));
    /* three channels: the middle position; flags of any heard channel count */
    sts(0, 0, BCU_STS_F_LANE, 1000);
    sts(0, 1, 0u, 3000);
    sts(0, 2, 0u, -500);
    sts(1, 0, 0u, 400);
    sts(1, 2, BCU_STS_F_BACKUP, 600);
    sts(2, 1, BCU_STS_F_LANE, -7000);
    bcu_step(&B);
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
        bcu_step(&B);
        UT_EQ(B.n_known, 3);
    }
    bcu_step(&B);
    UT_EQ(B.n_known, 0);
    /* a frame with a bad CRC, and one from the wrong place, are not used */
    sts(3, 0, BCU_STS_F_LANE, 100);
    IO.rx[3][0][BCU_STS_O_POS] ^= 0x01u;
    bcu_step(&B);
    UT_ASSERT(!B.act_known[3]);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_LINK_CRC)); /* one refused frame is not a fault (t_glitches) */
    sts(3, 0, BCU_STS_F_LANE, 100);
    memcpy(IO.rx[3][1], IO.rx[3][0], BCU_STS_BYTES); /* channel 0's frame in channel 1's register */
    IO.rx_count[3][1]++;
    bcu_step(&B);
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
            bcu_step(&B);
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
    frames(BCU_RESET_SEND_FRAMES + BCU_HANDBACK_FRAMES - 2u, BCU_STS_F_BACKUP, k_zero);
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_HANDBACK));
    frames(2, BCU_STS_F_BACKUP, k_zero);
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
        sts(BCU_ACT_TAIL, 1, BCU_STS_F_BACKUP, 0);
        bcu_step(&B);
    }
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_HANDBACK));
    UT_EQ(B.log[(B.log_head + BCU_LOG_N - 1u) % BCU_LOG_N].detail, (unsigned)BCU_ACT_TAIL);
}

/* @verifies LLR-BCU-ENG-007 LLR-BCU-LAW-005 LLR-BCU-INI-002 HLR-BCU-016 HLR-BCU-010 */
static void t_resume(void)
{
    static const int pos[BCU_ACTS] = { 2000, 6500, 3500, 9000 };
    unsigned i;
    int a;
    /* the unit restarts while engaged (watchdog, power): every channel waits in backup mode, none
       driven by its lane. It takes them back after 50 ms, its first commands where the rams are */
    start();
    frames(BCU_ENGAGE_FRAMES - 1u, BCU_STS_F_BACKUP, pos);
    UT_ASSERT(!bcu_engaged(&B));
    frames(1, BCU_STS_F_BACKUP, pos);
    UT_ASSERT(bcu_engaged(&B) && B.resumed && !B.by_pilot);
    UT_ASSERT(bcu_fault_active(&B, BCU_FLT_ENGAGE_RESUME) && !bcu_fault_active(&B, BCU_FLT_ENGAGE_AUTO));
    UT_EQ(sent().flags, BCU_CMD_F_ENGAGE);
    for (a = 0; a < BCU_ACTS; a++) UT_NEAR(B.servo[a], pos[a], 60);
    UT_EQ(IO.dout & BCU_DOUT_FAULT, 0u);
    /* the trims are then frozen as after any engagement */
    frames(500, BCU_STS_F_BACKUP, k_zero);
    for (a = 0; a < BCU_ACTS; a++) UT_NEAR(B.servo[a], pos[a], 60);
    /* a lane still driving an actuator: no taking back (the unit never claims a driven actuator),
       and the read-back reports the channels left in backup mode */
    start();
    for (i = 0; i < 2u * BCU_RESUME_FRAMES; i++) {
        IO.gyro_seq++;
        IO.incept_seq++;
        sts_all(BCU_STS_F_BACKUP, pos);
        sts(0, 0, BCU_STS_F_LANE, pos[0]);
        bcu_step(&B);
    }
    UT_ASSERT(!bcu_engaged(&B) && bcu_fault_active(&B, BCU_FLT_HANDBACK));
    /* after the first second nothing is taken back */
    frames(BCU_RESUME_FRAMES, BCU_STS_F_BACKUP, pos);
    UT_ASSERT(!bcu_engaged(&B));
    /* a power-up with every channel driven by its lane, or none in backup mode: standby */
    start();
    frames(BCU_RESUME_FRAMES, 0u, pos);
    UT_ASSERT(!bcu_engaged(&B));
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
    bcu_step(&B);
    for (a = 0; a < BCU_ACTS; a++) UT_NEAR(B.servo[a], 0, 40);
    /* standing by, the trim brings the unit's own commands onto the positions the lanes hold */
    IO.incept[BCU_AX_LON] = 3000; /* the pilot holds some stick: the trim absorbs it */
    frames(6u * (unsigned)BCU_TRIM_DIV, BCU_STS_F_LANE, pos);
    for (a = 0; a < BCU_ACTS; a++) UT_NEAR(B.servo[a], pos[a], 60);
    UT_NEAR(sent().pos[BCU_ACT_TAIL], pos[BCU_ACT_TAIL], 60);
    /* after one time constant of a step it has covered 63 % of it */
    start();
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
    bcu_step(&B);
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
        bcu_step(&B);
    }
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_SWITCH));
    UT_EQ(B.n_switch, 1);
    /* nothing heard: no comparison */
    start();
    IO.din = (azos_u8)BCU_DIN_WOW;
    for (i = 0; i < 2u * BCU_SWITCH_DIS_FRAMES; i++) {
        IO.gyro_seq++;
        IO.incept_seq++;
        bcu_step(&B);
    }
    UT_ASSERT(!bcu_fault_active(&B, BCU_FLT_SWITCH));
}

/* ---- Independence of the source ----------------------------------------------------------------- */

/** True when every #include of the file is in the allowed list; counts the lines. */
static bool includes_ok(const char *name, const char *const *allowed, int n_allowed, int *lines)
{
    static const char *const roots[] = { "", "../", "../../" };
    char path[160], line[400];
    FILE *f = NULL;
    bool ok = true;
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
    UT_ASSERT(own > 500 && own < 1500); /* small enough to review line by line */
    /* no floating point in the unit: its data are integers */
    UT_EQ(sizeof(B.trim[0]), 4u);
    UT_EQ(sizeof(B.servo[0]), 2u);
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
        { "BCU trim: follows in standby, frozen when engaged, no step", t_trim },
        { "BCU fault records: eight fields, once per occurrence, ring", t_fault_log },
        { "BCU guarded switch: the two poles compared, fault flag to the MCE", t_switch_monitor },
        { "BCU source: no include outside the unit, size", t_independent },
    };
    (void)ut_run("Backup control unit", cases, UT_COUNT(cases));
}
