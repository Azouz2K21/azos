/**
 * @file test_act.c
 * @brief Unit tests of actuator management: the actuator-bus protocol (mce_icd.c, shared by the
 *        flight computer HAL and the MCE firmware), the channel records exchanged on the CCDL and
 *        published as the actuator view, status acceptance, force-fight equalisation and
 *        disengagement; and of the simulated MCE channels (current, inner and position loops,
 *        engage logic and each self-monitor) on a stand-alone actuator plant.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "actuator_params.h"
#include "bcu_link.h"
#include "bus_icd.h"
#include "commands.h"
#include "e2e.h"
#include "fcs_act.h"
#include "fcs_act_params.h"
#include "fcs_internal.h"
#include "mce_icd.h"
#include "mon_link.h"
#include "ut.h"
#include "world.h"

/* ---- Helpers ----------------------------------------------------------------------------------- */

static uint32_t g_rand = 0x13579BDFu;

static uint32_t rnd(void)
{
    g_rand = g_rand * 1664525u + 1013904223u;
    return g_rand >> 8;
}

/** Write a channel record as fcs_act_pack_ccdl does (state, current in mA), other fields zero. */
static void put_record(uint8_t *r, uint8_t state, uint8_t xalive, float amps)
{
    int16_t ma = (int16_t)(amps * 1000.0f);
    memset(r, 0, FCS_ACT_REC_BYTES);
    r[0] = state;
    r[2] = xalive;
    r[6] = (uint8_t)((uint16_t)ma & 0xFFu);
    r[7] = (uint8_t)((uint16_t)ma >> 8);
}

/* Stand-alone plant: four actuators, three lanes commanding every FCS frame. */
static act_sys_t S;
static heli_t H;
static heli_in_t HI;
static double g_cmd[ACT_N];
static bool g_engage[ACT_CH];
static bool g_lane_on[ACT_CH];
static bool g_reset[ACT_CH];
static int g_corrupt[ACT_CH]; /* commands of the lane still to corrupt */
static e2e_tx_t g_tx[ACT_CH][ACT_N]; /* alive counters of the lanes' servo command frames */
static long g_step;
static const double DT = WORLD_STEP_US * 1e-6;

static void plant_setup(void)
{
    double pos[ACT_N] = { 0.0, 0.0, 0.0, 0.0 };
    uint8_t l;
    memset(&H, 0, sizeof(H));
    memset(&HI, 0, sizeof(HI));
    H.hyd[0] = H.hyd[1] = EHSA_P_NOM_BAR;
    H.omega = LOAD_OMEGA0;
    H.thrust = 27000.0;
    HI.act_external = true;
    act_sys_init(&S, 0x2468ACEu);
    act_sys_reset(&S, pos);
    memset(g_cmd, 0, sizeof(g_cmd));
    for (l = 0; l < ACT_CH; l++) {
        g_engage[l] = true;
        g_lane_on[l] = true;
        g_reset[l] = false;
        g_corrupt[l] = 0;
    }
    memset(g_tx, 0, sizeof(g_tx));
    g_step = 0;
}

/** One FCS frame of servo command frames from every lane (as the HAL sends what fcs_act_output
    gives: mce_icd payload, end-to-end protected, on CAN-A). A corrupted frame has a wrong CRC. */
static void plant_send(void)
{
    uint8_t l, a;
    uint8_t dlc = bus_can_defs[BC_ACT_CMD].dlc;
    for (l = 0; l < ACT_CH; l++) {
        act_sys_power(&S, l, g_lane_on[l], g_lane_on[l]);
        for (a = 0; a < ACT_N; a++) {
            hal_mce_cmd_t m;
            uint8_t d[BP_CAN_DATA_MAX];
            memset(&m, 0, sizeof(m));
            m.pos = (float)g_cmd[a];
            m.engage = g_engage[l] ? 1u : 0u;
            m.reset = g_reset[l] ? 1u : 0u;
            mce_icd_cmd_encode(&m, d);
            e2e_protect(&g_tx[l][a], bus_can_data_id(BC_ACT_CMD, a, l), d, dlc);
            if (g_corrupt[l] > 0) {
                d[BP_E2E_CRC_BYTE] ^= 1u;
            }
            (void)act_sys_bus_cmd(&S, l, a, d, dlc);
        }
        if (g_corrupt[l] > 0) {
            g_corrupt[l]--;
        }
    }
}

static void plant_step(void)
{
    if ((g_step % (long)(FCS_DT / DT + 0.5)) == 0) {
        plant_send();
    }
    act_sys_step(&S, &H, &HI, DT);
    g_step++;
}

static void plant_run(double s)
{
    long n = (long)(s / DT + 0.5);
    while (n-- > 0) {
        plant_step();
    }
}

/** Run until the channel reports a BIT bit (or the time runs out); returns the time taken, s. */
static double plant_until_bit(uint8_t a, uint8_t k, uint32_t bit, double limit)
{
    double t = 0.0;
    while ((t < limit) && ((S.u[a].ch[k].bit & bit) == 0u)) {
        plant_step();
        t += DT;
    }
    return t;
}

static bool all_engaged(void)
{
    uint8_t a, k;
    for (a = 0; a < ACT_N; a++) {
        for (k = 0; k < ACT_CH; k++) {
            if (S.u[a].ch[k].state != HAL_MCE_ST_ENGAGED) return false;
        }
    }
    return true;
}

/* ---- Flight software: bus, records, status acceptance, equalisation ---------------------------- */

/* @verifies HLR-HAL-062 HLR-HAL-040 HLR-HAL-041 LLR-HAL-MCE-001 LLR-HAL-MCE-002 LLR-HAL-MCE-003 LLR-HAL-MCE-004 LLR-HAL-MCE-005 LLR-HAL-MCE-006 */
static void t_act_mce_protocol(void)
{
    int i;
    for (i = 0; i < 300; i++) {
        hal_mce_cmd_t c, cb;
        hal_mce_status_t s, sb;
        uint8_t d[BP_CAN_DATA_MAX];
        uint8_t a = (uint8_t)(rnd() % HAL_ACTS);
        uint8_t l = (uint8_t)(rnd() % HAL_LANES);
        e2e_tx_t tx;
        e2e_rx_t rx;
        uint8_t dlc = bus_can_defs[BC_ACT_CMD].dlc;
        memset(&c, 0, sizeof(c));
        memset(&tx, 0, sizeof(tx));
        memset(&rx, 0, sizeof(rx));
        c.pos = (float)((int)(rnd() % 2001u) - 1000) / 1000.0f;
        c.engage = (uint8_t)(rnd() & 1u);
        c.reset = (uint8_t)(rnd() & 1u);
        mce_icd_cmd_encode(&c, d);
        e2e_protect(&tx, bus_can_data_id(BC_ACT_CMD, a, l), d, dlc);
        /* addressed: another actuator's or lane's data ID fails the CRC */
        UT_EQ(e2e_check(&rx, bus_can_data_id(BC_ACT_CMD, (uint8_t)((a + 1u) % HAL_ACTS), l), d, dlc,
                        BP_E2E_MAX_DELTA), E2E_WRONG_CRC);
        UT_EQ(e2e_check(&rx, bus_can_data_id(BC_ACT_CMD, a, (uint8_t)((l + 1u) % HAL_LANES)), d, dlc,
                        BP_E2E_MAX_DELTA), E2E_WRONG_CRC);
        UT_EQ(e2e_check(&rx, bus_can_data_id(BC_ACT_CMD, a, l), d, dlc, BP_E2E_MAX_DELTA), E2E_INITIAL);
        memset(&cb, 0, sizeof(cb));
        UT_ASSERT(mce_icd_cmd_decode(d, &cb));
        UT_NEAR(cb.pos, c.pos, BP_SCALE_POS);
        UT_EQ(cb.engage, c.engage);
        UT_EQ(cb.reset, c.reset);

        memset(&s, 0, sizeof(s));
        s.state = (uint8_t)(rnd() % 4u);
        s.disc = (uint8_t)(rnd() & 0x0Fu);
        s.xalive = (uint8_t)(rnd() & 7u);
        s.bit = rnd() & 0x1FFFu;
        s.pos = (float)(rnd() % 1000u) / 999.0f;
        s.cmd = -(float)(rnd() % 1000u) / 1000.0f;
        s.current = (float)(rnd() % 4000u) / 1000.0f - 2.0f;
        memset(&sb, 0, sizeof(sb));
        mce_icd_sts1_encode(&s, (rnd() & 1u) != 0u, d);
        UT_EQ(mce_icd_sts1_decode(d, &sb), (d[BP_E2E_CTR_BYTE] & BP_F_ACT_LVDT_OK) != 0u);
        UT_NEAR(sb.pos, s.pos, BP_SCALE_POS);
        UT_NEAR(sb.cmd, s.cmd, BP_SCALE_POS);
        mce_icd_sts2_encode(&s, d);
        mce_icd_sts2_decode(d, &sb);
        UT_EQ(sb.state, s.state);
        UT_EQ(sb.disc, s.disc);
        UT_EQ(sb.xalive, s.xalive);
        UT_EQ(sb.bit, s.bit);
        UT_NEAR(sb.current, s.current, BP_SCALE_CUR);
    }
    {
        /* a position beyond BP_MCE_CMD_RANGE decodes but is refused */
        hal_mce_cmd_t c;
        uint8_t d[BP_CAN_DATA_MAX];
        memset(&c, 0, sizeof(c));
        c.pos = 1.0f;
        mce_icd_cmd_encode(&c, d);
        UT_ASSERT(mce_icd_cmd_decode(d, &c));
        d[BP_E2E_DATA_BYTE] = 0x7Fu; /* field 0 big-endian: +32767 counts, then 0x7FFF -> 1.0 */
        d[BP_E2E_DATA_BYTE + 1u] = 0xFFu;
        UT_ASSERT(mce_icd_cmd_decode(d, &c));
        c.pos = 1.2f;
        mce_icd_cmd_encode(&c, d);
        UT_ASSERT(!mce_icd_cmd_decode(d, &c) || (c.pos <= BP_MCE_CMD_RANGE));
    }
}

/* @verifies HLR-FCS-173 HLR-FCS-184 LLR-FCS-ACT-002 LLR-FCS-ACT-005 LLR-FCS-ACT-006 LLR-FCS-ACT-010 LLR-FCS-ACT-011 LLR-FCS-ACT-015 LLR-FCS-ACT-025 LLR-FCS-ACT-026 LLR-FCS-ACT-027 */
static void t_act_records_and_view(void)
{
    static fcs_act_p0_t A;
    uint8_t v[FCS_ACT_VIEW_BYTES];
    uint8_t cc[FCS_ACT_CCDL_BYTES];
    uint8_t a, k;
    fcs_act_chan_t c;
    fcs_act_unit_t u;
    memset(&A, 0, sizeof(A));
    for (a = 0; a < HAL_ACTS; a++) {
        for (k = 0; k < HAL_LANES; k++) {
            fcs_act_chan_t *p = &A.ch[a][k];
            p->state = (uint8_t)(1u + ((a + k) % 5u));
            p->flags = (uint8_t)(a * 3u + k);
            p->xalive = (uint8_t)(7u - k);
            p->disc = (uint8_t)(a + 1u);
            p->bit = (uint16_t)(0x1234u + a * 16u + k);
            p->current = -1.2345f + (float)a + 0.25f * (float)k;
        }
        A.unit[a].eq = -0.0042f + 0.001f * (float)a;
        A.unit[a].ff_pct = 37.6f + (float)a;
        A.unit[a].flags = (uint8_t)(a + 2u);
    }
    A.ch[3][2].current = 40.0f; /* beyond the 16-bit mA range: limited */
    fcs_act_pack_view(&A, v);
    for (a = 0; a < HAL_ACTS; a++) {
        for (k = 0; k < HAL_LANES; k++) {
            fcs_act_view_chan(v, a, k, &c);
            UT_EQ(c.state, A.ch[a][k].state);
            UT_EQ(c.flags, A.ch[a][k].flags);
            UT_EQ(c.xalive, A.ch[a][k].xalive);
            UT_EQ(c.disc, A.ch[a][k].disc);
            UT_EQ(c.bit, A.ch[a][k].bit);
            if ((a != 3u) || (k != 2u)) {
                UT_NEAR(c.current, A.ch[a][k].current, 1.001e-3);
            }
        }
        fcs_act_view_unit(v, a, &u);
        UT_NEAR(u.eq, A.unit[a].eq, 1.001e-4);
        UT_NEAR(u.ff_pct, floor(A.unit[a].ff_pct), 0.0);
        UT_EQ(u.flags, A.unit[a].flags);
    }
    fcs_act_view_chan(v, 3, 2, &c);
    UT_NEAR(c.current, 32.767, 1e-5);
    fcs_act_view_chan(v, HAL_ACTS, 0, &c);
    UT_EQ(c.state, FCS_CH_NO_DATA);
    fcs_act_view_chan(v, 0, HAL_LANES, &c);
    UT_EQ(c.state, FCS_CH_NO_DATA);
    fcs_act_view_unit(v, HAL_ACTS, &u);
    UT_EQ(u.flags, 0);
    UT_NEAR(u.eq, 0.0, 0.0);
    /* the CCDL carries the sender's own channel of each actuator */
    fcs_act_pack_ccdl(&A, 1, cc);
    for (a = 0; a < HAL_ACTS; a++) {
        const uint8_t *r = &cc[a * FCS_ACT_REC_BYTES];
        int16_t ma = (int16_t)((uint16_t)r[6] | (uint16_t)((uint16_t)r[7] << 8));
        UT_EQ(r[0], A.ch[a][1].state);
        UT_EQ(r[1], A.ch[a][1].flags);
        UT_EQ(r[4] | (r[5] << 8), A.ch[a][1].bit);
        UT_NEAR(ma / 1000.0, A.ch[a][1].current, 1.001e-3);
    }
}

/* @verifies HLR-FCS-171 HLR-FCS-172 HLR-HAL-062 LLR-FCS-ACT-009 LLR-FCS-ACT-012 LLR-FCS-ACT-013 LLR-FCS-ACT-014 */
static void t_act_status_acceptance(void)
{
    static fcs_act_p0_t A;
    static ccdl_cmd_msg_t rx[HAL_LANES];
    hal_act_fb_t fb;
    bool fresh[HAL_LANES] = { true, true, true };
    uint8_t a;
    int f;
    memset(&A, 0, sizeof(A));
    memset(rx, 0, sizeof(rx));
    memset(&fb, 0, sizeof(fb));
    for (a = 0; a < HAL_ACTS; a++) {
        hal_mce_status_t *s = &fb.mce[a];
        s->seq = 1u;
        s->state = HAL_MCE_ST_ENGAGED;
        s->xalive = 7u;
        s->current = 0.5f;
        /* lanes B and C: their channels engaged and hearing lane A's channel */
        put_record(&rx[1].act[a * FCS_ACT_REC_BYTES], FCS_CH_ENGAGED, 7u, 0.0f);
        put_record(&rx[2].act[a * FCS_ACT_REC_BYTES], FCS_CH_ENGAGED, 7u, 0.0f);
    }
    /* nothing accepted yet: lost */
    {
        hal_act_fb_t none;
        memset(&none, 0, sizeof(none));
        fcs_act_input(&A, 0, &none, rx, fresh);
        UT_EQ(A.ch[0][0].state, FCS_CH_LOST);
    }
    fcs_act_input(&A, 0, &fb, rx, fresh);
    UT_EQ(A.ch[0][0].state, FCS_CH_ENGAGED);
    UT_NEAR(A.ch[0][0].current, 0.5, 1e-6);
    UT_EQ(A.ch[0][0].xalive, 7);
    /* no new status: held for two frames, lost on the third; the other channels still hear it,
       so the cause is the bus */
    for (f = 1; f < (int)FCS_ACT_STALE_FRAMES; f++) {
        fcs_act_input(&A, 0, &fb, rx, fresh);
        UT_EQ(A.ch[0][0].state, FCS_CH_ENGAGED);
    }
    fcs_act_input(&A, 0, &fb, rx, fresh);
    UT_EQ(A.ch[0][0].state, FCS_CH_LOST);
    UT_EQ(A.ch[0][0].flags, FCS_ACTF_BUS);
    /* the other channels no longer hear it: halted */
    for (a = 0; a < HAL_ACTS; a++) {
        rx[1].act[a * FCS_ACT_REC_BYTES + 2] = 6u;
        rx[2].act[a * FCS_ACT_REC_BYTES + 2] = 6u;
    }
    fcs_act_input(&A, 0, &fb, rx, fresh);
    UT_EQ(A.ch[0][0].flags, FCS_ACTF_HALT);
    /* no other lane to ask: lost, cause unknown */
    fresh[1] = fresh[2] = false;
    fcs_act_input(&A, 0, &fb, rx, fresh);
    UT_EQ(A.ch[0][0].flags, FCS_ACTF_LOST);
    fresh[1] = fresh[2] = true;
    /* a new status (one more frame accepted by the HAL) recovers it */
    for (a = 0; a < HAL_ACTS; a++) {
        fb.mce[a].seq = 2u;
    }
    fcs_act_input(&A, 0, &fb, rx, fresh);
    UT_EQ(A.ch[1][0].state, FCS_CH_ENGAGED);
    UT_EQ(A.ch[1][0].flags, 0);
    /* status frames rejected by the HAL (end-to-end check): invalid on the third in a row */
    for (f = 0; f < (int)FCS_ACT_BAD_FRAMES; f++) {
        for (a = 0; a < HAL_ACTS; a++) {
            if (a == 1u) {
                fb.mce[a].rejects = (uint8_t)(f + 1);
            } else {
                fb.mce[a].seq = (uint16_t)(10 + f);
            }
        }
        UT_EQ(A.ch[1][0].state, FCS_CH_ENGAGED);
        fcs_act_input(&A, 0, &fb, rx, fresh);
    }
    UT_EQ(A.ch[1][0].state, FCS_CH_LOST);
    UT_EQ(A.ch[1][0].flags, FCS_ACTF_INVALID);
    UT_EQ(A.ch[0][0].state, FCS_CH_ENGAGED); /* the other actuators are not affected */
}

/* @verifies HLR-FCS-170 HLR-FCS-174 HLR-FCS-175 HLR-FCS-176 HLR-FCS-177 LLR-FCS-ACT-016 LLR-FCS-ACT-017 LLR-FCS-ACT-018 LLR-FCS-ACT-021 LLR-FCS-ACT-022 LLR-FCS-ACT-023 LLR-FCS-ACT-024 */
static void t_act_equalisation_and_force_fight(void)
{
    static fcs_act_p0_t A;
    static ccdl_cmd_msg_t rx[HAL_LANES];
    bool fresh[HAL_LANES] = { true, true, true };
    msg_health_to_fcs_t h;
    hal_act_cmd_t cmd;
    float hyd[HAL_HYD] = { 207.0f, 207.0f };
    float eq1;
    uint8_t a;
    int f;
    memset(&A, 0, sizeof(A));
    memset(rx, 0, sizeof(rx));
    memset(&h, 0, sizeof(h));
    memset(&cmd, 0, sizeof(cmd));
    h.act_solo = FCS_ACT_SOLO_NONE;
    for (a = 0; a < HAL_ACTS; a++) {
        cmd.pos[a] = 0.1f;
        put_record(&rx[1].act[a * FCS_ACT_REC_BYTES], FCS_CH_ENGAGED, 7u, 0.0f);
        put_record(&rx[2].act[a * FCS_ACT_REC_BYTES], FCS_CH_ENGAGED, 7u, 0.02f);
        A.ch[a][0].state = FCS_CH_ENGAGED;
        A.ch[a][0].current = 0.32f; /* own channel pushes 0.3 A above the median */
    }
    fcs_act_output(&A, 0, true, &h, rx, fresh, hyd, &cmd);
    eq1 = A.unit[0].eq;
    UT_NEAR(eq1, -FCS_ACT_EQ_GAIN_DDV * 0.3f * FCS_DT, 1e-7);
    UT_NEAR(A.unit[3].eq, -FCS_ACT_EQ_GAIN_EMA * 0.3f * FCS_DT, 1e-7);
    UT_NEAR(A.unit[0].ff_pct, 100.0 * 0.5 * 0.32 / FCS_ACT_RATED_DDV_A, 1e-3);
    UT_NEAR(cmd.mce[0].pos, 0.1f + eq1, 1e-7);
    UT_EQ(cmd.mce[0].engage, 1);
    UT_EQ(cmd.mce[0].reset, 0);
    for (f = 0; f < 2000; f++) {
        fcs_act_output(&A, 0, true, &h, rx, fresh, hyd, &cmd);
    }
    UT_NEAR(A.unit[0].eq, -FCS_ACT_EQ_LIMIT, 1e-7); /* limited */
    UT_EQ(cmd.mce[0].engage, 1); /* 0.3 A is below the force-fight limit (1 A) */
    /* rigging: commanded positions without the equalisation */
    h.rig_active = true;
    fcs_act_output(&A, 0, true, &h, rx, fresh, hyd, &cmd);
    UT_NEAR(cmd.mce[0].pos, 0.1f, 0.0);
    h.rig_active = false;
    /* a fight above the limit: commanded off after FCS_ACT_FF_FRAMES frames, latched */
    A.ch[0][0].current = 1.2f;
    for (f = 1; f < (int)FCS_ACT_FF_FRAMES; f++) {
        fcs_act_output(&A, 0, true, &h, rx, fresh, hyd, &cmd);
    }
    UT_EQ(cmd.mce[0].engage, 1);
    fcs_act_output(&A, 0, true, &h, rx, fresh, hyd, &cmd);
    UT_EQ(cmd.mce[0].engage, 0);
    UT_EQ(A.ch[0][0].flags, FCS_ACTF_FFIGHT | FCS_ACTF_DISENGAGE);
    UT_EQ(cmd.mce[1].engage, 1); /* only that actuator */
    A.ch[0][0].state = FCS_CH_STANDBY;
    A.ch[0][0].current = 0.0f;
    fcs_act_output(&A, 0, true, &h, rx, fresh, hyd, &cmd);
    UT_EQ(cmd.mce[0].engage, 0);
    UT_NEAR(A.unit[0].eq, 0.0, 0.0);
    /* an FCC reset clears it; a reset request goes only to a failed channel, for a few frames */
    A.ch[1][0].state = FCS_CH_FAILED;
    h.reset_count = 1u;
    fcs_act_output(&A, 0, true, &h, rx, fresh, hyd, &cmd);
    UT_EQ(cmd.mce[0].engage, 1);
    UT_EQ(A.ch[0][0].flags, 0);
    UT_EQ(cmd.mce[0].reset, 0);
    UT_EQ(cmd.mce[1].reset, 1);
    for (f = 1; f < (int)FCS_ACT_RESET_FRAMES; f++) {
        fcs_act_output(&A, 0, true, &h, rx, fresh, hyd, &cmd);
    }
    UT_EQ(cmd.mce[1].reset, 1);
    fcs_act_output(&A, 0, true, &h, rx, fresh, hyd, &cmd);
    UT_EQ(cmd.mce[1].reset, 0);
    /* an invalid own status: commanded off */
    A.ch[2][0].flags = FCS_ACTF_INVALID;
    fcs_act_output(&A, 0, true, &h, rx, fresh, hyd, &cmd);
    UT_EQ(cmd.mce[2].engage, 0);
    /* IBIT channel test: only the named lane's channels engage */
    h.act_solo = 1u;
    fcs_act_output(&A, 0, true, &h, rx, fresh, hyd, &cmd);
    UT_EQ(cmd.mce[3].engage, 0);
    h.act_solo = 0u;
    fcs_act_output(&A, 0, true, &h, rx, fresh, hyd, &cmd);
    UT_EQ(cmd.mce[3].engage, 1);
    /* lane not engaged: nothing engages; a silent lane's channels have no data */
    fcs_act_output(&A, 0, false, &h, rx, fresh, hyd, &cmd);
    UT_EQ(cmd.mce[3].engage, 0);
    fresh[2] = false;
    fcs_act_output(&A, 0, true, &h, rx, fresh, hyd, &cmd);
    UT_EQ(A.ch[3][2].state, FCS_CH_NO_DATA);
}

/* @verifies HLR-FCS-178 LLR-FCS-ACT-019 LLR-FCS-ACT-020 */
static void t_act_unit_monitor(void)
{
    static fcs_act_p0_t A;
    static ccdl_cmd_msg_t rx[HAL_LANES];
    bool fresh[HAL_LANES] = { true, true, true };
    msg_health_to_fcs_t h;
    hal_act_cmd_t cmd;
    float hyd[HAL_HYD] = { 207.0f, 207.0f };
    uint8_t a;
    int f;
    memset(&A, 0, sizeof(A));
    memset(rx, 0, sizeof(rx));
    memset(&h, 0, sizeof(h));
    memset(&cmd, 0, sizeof(cmd));
    h.act_solo = FCS_ACT_SOLO_NONE;
    for (a = 0; a < HAL_ACTS; a++) {
        put_record(&rx[1].act[a * FCS_ACT_REC_BYTES], FCS_CH_ENGAGED, 7u, 0.0f);
        put_record(&rx[2].act[a * FCS_ACT_REC_BYTES], FCS_CH_ENGAGED, 7u, 0.0f);
        A.ch[a][0].state = FCS_CH_ENGAGED;
    }
    A.ch[0][0].bit = HAL_MCE_BIT_JAM;
    A.ch[1][0].bit = HAL_MCE_BIT_SEC_SLIDE;
    A.ch[2][0].disc = HAL_MCE_DISC_BYPASS1;
    rx[1].act[3 * FCS_ACT_REC_BYTES + 3] = HAL_MCE_DISC_BYPASS1 | HAL_MCE_DISC_BYPASS2;
    for (f = 1; f < (int)FCS_ACT_UNIT_FRAMES; f++) {
        fcs_act_output(&A, 0, true, &h, rx, fresh, hyd, &cmd);
    }
    UT_EQ(A.unit[0].flags, FCS_ACTU_JAM);
    UT_EQ(A.unit[1].flags, FCS_ACTU_SPOOL);
    UT_EQ(A.unit[2].flags, 0); /* the bypass needs FCS_ACT_UNIT_FRAMES frames */
    UT_EQ(A.unit[3].flags, FCS_ACTU_UNPOWERED);
    fcs_act_output(&A, 0, true, &h, rx, fresh, hyd, &cmd);
    UT_EQ(A.unit[2].flags, FCS_ACTU_BYP1);
    /* without hydraulic pressure an open bypass is normal */
    hyd[0] = 0.0f;
    fcs_act_output(&A, 0, true, &h, rx, fresh, hyd, &cmd);
    UT_EQ(A.unit[2].flags, 0);
    /* no engaged channel while the lane is engaged */
    for (a = 0; a < HAL_LANES; a++) {
        A.ch[1][a].state = FCS_CH_FAILED;
    }
    put_record(&rx[1].act[1 * FCS_ACT_REC_BYTES], FCS_CH_FAILED, 7u, 0.0f);
    put_record(&rx[2].act[1 * FCS_ACT_REC_BYTES], FCS_CH_LOST, 7u, 0.0f);
    for (f = 0; f < (int)FCS_ACT_UNIT_FRAMES; f++) {
        fcs_act_output(&A, 0, true, &h, rx, fresh, hyd, &cmd);
    }
    UT_EQ(A.unit[1].flags & FCS_ACTU_NOCHAN, FCS_ACTU_NOCHAN);
}

/* ---- Simulated MCE channels (verification environment) ------------------------------------------ */

/* The MCE firmware model: current loop, spool/speed loop and position loop. */
static void t_mce_loops(void)
{
    uint8_t a;
    double t, t90[ACT_N] = { 0, 0, 0, 0 }, over[ACT_N] = { 0, 0, 0, 0 };
    plant_setup();
    /* self-test pulse, +10 % then -10 % of the rated current through every coil; rams and motor
       held so that no back-EMF disturbs the current loop */
    for (a = 0; a < ACT_N; a++) HI.act_fault[a] = HELI_ACTF_JAM;
    plant_run(0.02);
    for (a = 0; a < ACT_N; a++) {
        double i0 = MCE_TEST_I_FRAC * act_rated_current(&S.u[a]);
        UT_EQ(S.u[a].ch[0].state, HAL_MCE_ST_TEST);
        UT_NEAR(S.u[a].ch[1].i, i0, 0.03 * i0);
    }
    while (S.u[0].ch[0].test_t < 0.5 * MCE_SELFTEST_TIME + 2.0 * DT) {
        plant_step();
    }
    /* the current reverses within two cycles (1.25 ms) */
    for (a = 0; a < ACT_N; a++) {
        double i0 = MCE_TEST_I_FRAC * act_rated_current(&S.u[a]);
        UT_ASSERT(S.u[a].ch[2].i < -0.85 * i0);
        HI.act_fault[a] = HELI_ACTF_NONE;
    }
    plant_run(0.2);
    UT_ASSERT(all_engaged());
    /* position step: rise to 90 % and overshoot */
    plant_run(0.3);
    for (a = 0; a < ACT_N; a++) g_cmd[a] = 0.2;
    for (t = 0.0; t < 0.5; t += DT) {
        plant_step();
        for (a = 0; a < ACT_N; a++) {
            if ((t90[a] == 0.0) && (S.u[a].x > 0.18)) t90[a] = t;
            over[a] = fmax(over[a], S.u[a].x - 0.2);
        }
    }
    printf("    position step 0.2: 90 %% in %.0f %.0f %.0f %.0f ms, overshoot %.4f %.4f %.4f %.4f, "
           "force fight %.1f %.1f %.1f %.1f %% (no equalisation)\n",
           t90[0] * 1e3, t90[1] * 1e3, t90[2] * 1e3, t90[3] * 1e3, over[0], over[1], over[2], over[3],
           act_force_fight_pct(&S.u[0]), act_force_fight_pct(&S.u[1]), act_force_fight_pct(&S.u[2]),
           act_force_fight_pct(&S.u[3]));
    for (a = 0; a < ACT_N; a++) {
        UT_ASSERT(t90[a] > 0.0 && t90[a] < 0.15); /* rate limited: about 2 strokes/s */
        UT_ASSERT(over[a] < 0.01);
        UT_NEAR(S.u[a].x, 0.2, 0.01);
        UT_ASSERT(act_force_fight_pct(&S.u[a]) < 10.0);
    }
    UT_ASSERT(all_engaged());
}

/* Engage logic: discrete, engage request, fresh commands; command time-out; reset. */
static void t_mce_engage_logic(void)
{
    hal_mce_status_t st;
    plant_setup();
    g_engage[1] = false;
    plant_run(0.3);
    UT_EQ(S.u[0].ch[0].state, HAL_MCE_ST_ENGAGED);
    UT_EQ(S.u[0].ch[1].state, HAL_MCE_ST_STANDBY); /* not requested */
    UT_ASSERT(S.u[0].ch[1].isolated);
    UT_ASSERT(act_sys_status(&S, 0, 0, &st));
    UT_EQ(st.state, HAL_MCE_ST_ENGAGED);
    UT_EQ(st.xalive, 7);
    {
        /* the status frames the channel puts on CAN-A carry it, end-to-end protected */
        hal_mce_status_t rd;
        uint8_t d[BP_CAN_DATA_MAX];
        e2e_rx_t rx;
        memset(&rx, 0, sizeof(rx));
        memset(&rd, 0, sizeof(rd));
        UT_ASSERT(act_sys_bus_status(&S, 0, 0, BC_ACT_STS2, 0.0f, true, d));
        UT_EQ(e2e_check(&rx, bus_can_data_id(BC_ACT_STS2, 0, 0), d, bus_can_defs[BC_ACT_STS2].dlc,
                        BP_E2E_MAX_DELTA), E2E_INITIAL);
        mce_icd_sts2_decode(d, &rd);
        UT_EQ(rd.state, HAL_MCE_ST_ENGAGED);
        UT_EQ(rd.xalive, 7);
        UT_ASSERT(act_sys_bus_status(&S, 0, 0, BC_ACT_STS2, 0.0f, true, d));
        UT_EQ(e2e_check(&rx, bus_can_data_id(BC_ACT_STS2, 0, 0), d, bus_can_defs[BC_ACT_STS2].dlc,
                        BP_E2E_MAX_DELTA), E2E_OK);
        UT_ASSERT(act_sys_bus_status(&S, 0, 0, BC_ACT_STS1, 0.25f, true, d));
        UT_ASSERT(mce_icd_sts1_decode(d, &rd));
        UT_NEAR(rd.pos, 0.25, BP_SCALE_POS); /* the lane's LVDT report */
    }
    g_engage[1] = true;
    plant_run(0.05);
    UT_EQ(S.u[0].ch[1].state, HAL_MCE_ST_ENGAGED);
    /* three corrupted commands are tolerated, the fourth latches CMD_INVALID */
    g_corrupt[2] = (int)MCE_CMD_BAD_LIMIT - 1;
    plant_run(0.05);
    UT_EQ(S.u[0].ch[2].bit, 0);
    g_corrupt[2] = (int)MCE_CMD_BAD_LIMIT;
    plant_run(0.05);
    UT_EQ(S.u[0].ch[2].bit & HAL_MCE_BIT_CMD_INVALID, HAL_MCE_BIT_CMD_INVALID);
    UT_EQ(S.u[0].ch[2].state, HAL_MCE_ST_FAILED);
    UT_ASSERT(S.u[0].ch[2].isolated);
    /* a reset request restarts it: self-test, standby, engaged */
    g_reset[2] = true;
    plant_run(0.02);
    UT_EQ(S.u[0].ch[2].state, HAL_MCE_ST_TEST);
    g_reset[2] = false;
    plant_run(0.2);
    UT_EQ(S.u[0].ch[2].state, HAL_MCE_ST_ENGAGED);
    UT_EQ(S.u[0].ch[2].bit, 0);
    /* the lane powers down: its channels stop reporting; back up, they self-test again */
    g_lane_on[1] = false;
    plant_run(0.02);
    UT_ASSERT(!act_sys_status(&S, 1, 0, &st));
    g_lane_on[1] = true;
    plant_run(0.02);
    UT_EQ(S.u[0].ch[1].state, HAL_MCE_ST_TEST);
    plant_run(0.2);
    UT_EQ(S.u[0].ch[1].state, HAL_MCE_ST_ENGAGED);
}

/* Each self-monitor of an MCE channel: its own BIT bit, within its detection time; the channel
   isolates itself and the actuator keeps tracking on the other two. */
static void t_mce_monitors(void)
{
    static const struct {
        uint8_t act, chan, fault;
        uint32_t bit;
        double limit; /* s */
    } cases[] = {
        { HAL_ACT_FWD, 0, MCE_F_COIL_OPEN, HAL_MCE_BIT_COIL_OPEN, 0.03 },
        { HAL_ACT_FWD, 1, MCE_F_COIL_SHORT, HAL_MCE_BIT_COIL_SHORT, 0.01 },
        { HAL_ACT_FWD, 2, MCE_F_STUCK_ON, HAL_MCE_BIT_PWR_STAGE, 0.005 },
        { HAL_ACT_LEFT, 0, MCE_F_LVDT, HAL_MCE_BIT_LVDT, 0.005 },
        { HAL_ACT_RIGHT, 1, MCE_F_ISENSE, HAL_MCE_BIT_ISENSE, 0.02 },
        { HAL_ACT_RIGHT, 2, MCE_F_BUS, HAL_MCE_BIT_CMD_TIMEOUT, 0.035 },
        { HAL_ACT_TAIL, 0, MCE_F_COIL_OPEN, HAL_MCE_BIT_COIL_OPEN, 0.03 },
        { HAL_ACT_TAIL, 1, MCE_F_COIL_SHORT, HAL_MCE_BIT_COIL_SHORT, 0.01 },
        { HAL_ACT_TAIL, 2, MCE_F_STUCK_ON, HAL_MCE_BIT_PWR_STAGE, 0.005 },
        { HAL_ACT_TAIL, 0, MCE_F_ISENSE, HAL_MCE_BIT_ISENSE, 0.02 },
        { HAL_ACT_TAIL, 1, MCE_F_LVDT, HAL_MCE_BIT_LVDT, 0.005 },
    };
    unsigned i;
    for (i = 0; i < UT_COUNT(cases); i++) {
        uint8_t a = cases[i].act, k = cases[i].chan, j;
        mce_fault_t *f = &S.u[a].cf[k];
        double t, err = 0.0;
        hal_mce_status_t st;
        plant_setup();
        plant_run(0.4);
        UT_ASSERT(all_engaged());
        f->on[cases[i].fault] = true;
        f->isense_bias = (a == HAL_ACT_TAIL) ? ACT_FLT_EMA_ISENSE_BIAS : ACT_FLT_DDV_ISENSE_BIAS;
        t = plant_until_bit(a, k, cases[i].bit, 0.2);
        plant_run(0.01);
        printf("    %-5s channel %c %-10s -> BIT 0x%03x in %5.1f ms\n", sim_act_names[a], 'A' + k,
               act_mce_fault_names[cases[i].fault], (unsigned)S.u[a].ch[k].bit, t * 1e3);
        UT_ASSERT(t <= cases[i].limit);
        UT_EQ(S.u[a].ch[k].state, HAL_MCE_ST_FAILED);
        UT_ASSERT(S.u[a].ch[k].isolated);
        for (j = 0; j < ACT_CH; j++) {
            if (j != k) UT_EQ(S.u[a].ch[j].state, HAL_MCE_ST_ENGAGED);
        }
        if (cases[i].fault == MCE_F_BUS) {
            UT_ASSERT(!act_sys_status(&S, k, a, &st)); /* nothing reaches the lane either */
        }
        /* the actuator follows a step on the remaining channels */
        g_cmd[a] = 0.1;
        plant_run(0.3);
        err = fabs(S.u[a].x - 0.1);
        UT_ASSERT(err < 0.01);
    }
}

/* Processor halt: the hardware watchdog isolates the bridge; the other channels see the
   heartbeat stop; nothing reaches the lane. Over-temperature, ram jam, spool jam, bypass. */
static void t_mce_other_failures(void)
{
    hal_mce_status_t st;
    double t;
    /* halt */
    plant_setup();
    plant_run(0.4);
    S.u[0].cf[1].on[MCE_F_HALT] = true;
    plant_run(MCE_WDG_TIMEOUT - DT);
    UT_ASSERT(!S.u[0].ch[1].isolated);
    plant_run(2.0 * DT);
    UT_ASSERT(S.u[0].ch[1].isolated);
    UT_ASSERT(!act_sys_status(&S, 1, 0, &st));
    UT_ASSERT(act_sys_status(&S, 0, 0, &st));
    UT_EQ(st.xalive, 5); /* channel B silent on the intra-actuator link */
    /* over-temperature: warning, then failure */
    plant_setup();
    plant_run(0.4);
    S.u[1].cf[2].on[MCE_F_OVERTEMP] = true;
    S.u[1].cf[2].overtemp_rate = 200.0;
    t = plant_until_bit(1, 2, HAL_MCE_BIT_TEMP_WARN, 1.0);
    UT_EQ(S.u[1].ch[2].state, HAL_MCE_ST_ENGAGED); /* a warning only */
    t += plant_until_bit(1, 2, HAL_MCE_BIT_OVERTEMP, 1.0);
    printf("    over-temperature at 200 K/s: OVERTEMP after %.0f ms (electronics %.0f degC)\n", t * 1e3,
           S.u[1].ch[2].t_elec);
    UT_ASSERT(t < (MCE_TELEC_LIMIT - MCE_T_AMB) / 200.0 + MCE_TEMP_PERSIST + 0.05);
    plant_run(0.01);
    UT_EQ(S.u[1].ch[2].state, HAL_MCE_ST_FAILED);
    /* ram jam: every channel sees the error, none fails (a jam is the actuator's) */
    plant_setup();
    plant_run(0.4);
    HI.act_fault[HAL_ACT_FWD] = HELI_ACTF_JAM;
    g_cmd[HAL_ACT_FWD] = 0.2;
    t = plant_until_bit(HAL_ACT_FWD, 0, HAL_MCE_BIT_JAM, 1.0);
    printf("    ram jam, 0.2 step: JAM after %.0f ms\n", t * 1e3);
    UT_ASSERT(t < MCE_JAM_PERSIST + 0.05);
    plant_run(0.01);
    UT_ASSERT(all_engaged());
    HI.act_fault[HAL_ACT_FWD] = HELI_ACTF_NONE;
    /* primary spool jam: the secondary slide takes over, the ram still follows */
    plant_setup();
    plant_run(0.4);
    S.u[HAL_ACT_LEFT].f_spool_jam = true;
    plant_run(0.05);
    g_cmd[HAL_ACT_LEFT] = 0.2;
    t = plant_until_bit(HAL_ACT_LEFT, 1, HAL_MCE_BIT_SEC_SLIDE, 1.0);
    plant_run(0.5);
    printf("    spool jam, 0.2 step: secondary slide after %.0f ms, ram at %.3f\n", t * 1e3, S.u[HAL_ACT_LEFT].x);
    UT_ASSERT(t < 0.1);
    UT_NEAR(S.u[HAL_ACT_LEFT].x, 0.2, 0.02);
    UT_ASSERT(all_engaged());
    /* bypass valve of half 1 open: reported, the ram still follows on half 2 */
    plant_setup();
    plant_run(0.4);
    S.u[HAL_ACT_RIGHT].f_bypass[0] = true;
    g_cmd[HAL_ACT_RIGHT] = -0.2;
    plant_run(0.3);
    UT_ASSERT(act_sys_status(&S, 0, HAL_ACT_RIGHT, &st));
    UT_EQ(st.disc & (HAL_MCE_DISC_BYPASS1 | HAL_MCE_DISC_BYPASS2), HAL_MCE_DISC_BYPASS1);
    UT_NEAR(S.u[HAL_ACT_RIGHT].x, -0.2, 0.01);
    /* both hydraulic systems lost: the ram is back-driven, no jam declared */
    H.hyd[0] = H.hyd[1] = 0.0;
    plant_run(0.5);
    UT_EQ(S.u[HAL_ACT_RIGHT].ch[0].bit & HAL_MCE_BIT_JAM, 0);
    UT_ASSERT(act_sys_status(&S, 0, HAL_ACT_RIGHT, &st));
    UT_EQ(st.disc & (HAL_MCE_DISC_BYPASS1 | HAL_MCE_DISC_BYPASS2), HAL_MCE_DISC_BYPASS1 | HAL_MCE_DISC_BYPASS2);
}

/* ---- Backup link and arbitration in the MCE (sim/mce.c; docs/design/backup-fcs.md section 5) ----- */

static uint8_t g_bk_seq;

/** One command frame of the backup control unit to every channel. */
static void bk_send(unsigned flags, double pos, bool corrupt)
{
    bcu_cmd_frame_t c;
    uint8_t f[BCU_CMD_BYTES];
    int a;
    c.seq = ++g_bk_seq;
    c.flags = (uint8_t)flags;
    for (a = 0; a < ACT_N; a++) c.pos[a] = (int16_t)(pos * (double)BCU_Q15_ONE);
    bcu_link_cmd_encode(&c, f);
    if (corrupt) f[BCU_CMD_BYTES - 1] ^= 0x40u;
    act_sys_backup_cmd(&S, f);
}

/** Run s seconds with a backup frame every 5 ms. */
static void bk_run(double s, unsigned flags, double pos)
{
    long n = (long)(s / DT + 0.5), per = (long)(0.005 / DT + 0.5), i;
    for (i = 0; i < n; i++) {
        if ((i % per) == 0) bk_send(flags, pos, false);
        plant_step();
    }
}

/** Channels in backup mode and engaged. */
static int bk_count(void)
{
    int a, k, n = 0;
    for (a = 0; a < ACT_N; a++) {
        for (k = 0; k < ACT_CH; k++) {
            n += (S.u[a].ch[k].bk_mode && S.u[a].ch[k].state == HAL_MCE_ST_ENGAGED) ? 1 : 0;
        }
    }
    return n;
}

static bcu_sts_frame_t bk_status(uint8_t a, uint8_t k)
{
    bcu_sts_frame_t s;
    uint8_t f[BCU_STS_BYTES];
    memset(&s, 0, sizeof(s));
    UT_ASSERT(act_sys_backup_status(&S, a, k, f));
    UT_ASSERT(bcu_link_sts_decode(f, &s));
    return s;
}

/** Discretes of a channel as its lane receives them (through the status 2 frame). */
static uint8_t disc_at_lane(uint8_t a, uint8_t k)
{
    hal_mce_status_t st, rx;
    uint8_t d[BP_CAN_DATA_MAX];
    memset(&st, 0, sizeof(st));
    memset(&rx, 0, sizeof(rx));
    UT_ASSERT(act_sys_status(&S, k, a, &st));
    mce_icd_sts2_encode(&st, d);
    mce_icd_sts2_decode(d, &rx);
    UT_EQ(rx.state, st.state);
    UT_EQ(rx.xalive, st.xalive);
    return rx.disc;
}

/** Send one status frame of lane k's monitor to its MCE channels. */
static void mon_say(uint8_t k, uint8_t seq, uint8_t flags)
{
    mon_sts_frame_t f;
    uint8_t b[MON_STS_BYTES];
    f.seq = seq;
    f.flags = flags;
    mon_sts_encode(&f, b);
    act_sys_mon_status(&S, k, b);
    plant_run(MON_FRAME_US * 1e-6); /* the MCE reports it in its next status */
}

/** The monitor bits of channel k of actuator a, as lane k reads them. */
static uint8_t mon_bits(uint8_t a, uint8_t k)
{
    return (uint8_t)(disc_at_lane(a, k) & (HAL_MCE_DISC_MON_OK | HAL_MCE_DISC_MON_TRIP));
}

/* @verifies HLR-MON-004 HLR-MON-005 HLR-MON-013 LLR-HAL-MCE-005 LLR-HAL-MCE-006 */
static void t_mce_monitor(void)
{
    uint8_t fr[MON_TAP_BYTES];
    mon_tap_frame_t t;
    uint8_t ctr, a;
    plant_setup();
    g_cmd[0] = 0.25;
    plant_run(1.0);
    UT_ASSERT(all_engaged());
    /* the tap: the command the channel took, its counter, driven by its lane */
    UT_ASSERT(act_sys_mon_tap(&S, 0, 1, fr));
    UT_ASSERT(mon_tap_decode(fr, &t));
    UT_EQ(t.act, 0u);
    UT_EQ(t.flags, MON_TAP_F_DRIVEN);
    UT_NEAR(t.cmd / (double)MON_Q15_ONE, 0.25, 0.001);
    ctr = t.ctr;
    plant_run(FCS_DT);
    UT_ASSERT(act_sys_mon_tap(&S, 0, 1, fr) && mon_tap_decode(fr, &t));
    UT_EQ(t.ctr, (uint8_t)((ctr + 1u) & MON_TAP_CTR_MASK));
    UT_ASSERT(!act_sys_mon_tap(&S, ACT_N, 0, fr) && !act_sys_mon_tap(&S, 0, ACT_CH, fr));
    /* no monitor heard: neither bit */
    UT_EQ(mon_bits(0, 1), 0u);
    /* monitor B able to check and hearing every actuator: MON_OK on lane B's channels only */
    mon_say(1, 1u, (uint8_t)(MON_STS_HEARD_MASK | MON_STS_F_OK));
    for (a = 0; a < ACT_N; a++) {
        UT_EQ(mon_bits(a, 1), HAL_MCE_DISC_MON_OK);
        UT_EQ(mon_bits(a, 0), 0u);
    }
    /* not hearing actuator 2: no MON_OK on that channel */
    mon_say(1, 2u, (uint8_t)((MON_STS_HEARD_MASK & ~(1u << 2)) | MON_STS_F_OK));
    UT_EQ(mon_bits(2, 1), 0u);
    UT_EQ(mon_bits(3, 1), HAL_MCE_DISC_MON_OK);
    /* tripped */
    mon_say(1, 3u, (uint8_t)(MON_STS_HEARD_MASK | MON_STS_F_OK | MON_STS_F_TRIP));
    UT_EQ(mon_bits(1, 1), HAL_MCE_DISC_MON_OK | HAL_MCE_DISC_MON_TRIP);
    /* the same frame again is not news: after MCE_MON_TIMEOUT without a new one, no bits */
    plant_run(MCE_MON_TIMEOUT * 0.4);
    mon_say(1, 3u, (uint8_t)(MON_STS_HEARD_MASK | MON_STS_F_OK));
    UT_EQ(mon_bits(1, 1), HAL_MCE_DISC_MON_OK | HAL_MCE_DISC_MON_TRIP);
    plant_run(MCE_MON_TIMEOUT * 0.4);
    UT_EQ(mon_bits(1, 1), 0u);
    /* a frame with a wrong CRC is not taken */
    {
        mon_sts_frame_t f;
        uint8_t b[MON_STS_BYTES];
        f.seq = 9u;
        f.flags = (uint8_t)(MON_STS_HEARD_MASK | MON_STS_F_OK);
        mon_sts_encode(&f, b);
        b[MON_STS_O_CRC] = (uint8_t)(b[MON_STS_O_CRC] ^ 1u);
        act_sys_mon_status(&S, 1, b);
        plant_run(MON_FRAME_US * 1e-6);
        UT_EQ(mon_bits(0, 1), 0u);
        act_sys_mon_status(&S, ACT_CH, b);
    }
    /* status 2 carries the bits both ways (round trip through the frame) */
    mon_say(2, 1u, (uint8_t)(MON_STS_HEARD_MASK | MON_STS_F_OK | MON_STS_F_TRIP));
    UT_EQ(mon_bits(3, 2), HAL_MCE_DISC_MON_OK | HAL_MCE_DISC_MON_TRIP);
}

/* @verifies HLR-HAL-082 LLR-HAL-MCE-005 LLR-HAL-MCE-006 */
static void t_mce_backup(void)
{
    bcu_sts_frame_t s;
    uint8_t f[BCU_STS_BYTES];
    int a, k;
    plant_setup();
    g_bk_seq = 0u;
    plant_run(1.0);
    UT_ASSERT(all_engaged());
    /* no unit heard: neither bit */
    UT_EQ(disc_at_lane(0, 0) & (HAL_MCE_DISC_BACKUP | HAL_MCE_DISC_BK_LINK), 0u);
    /* the unit standing by: heard, available, nothing follows it */
    g_cmd[0] = 0.1;
    bk_run(0.5, 0u, 0.3);
    UT_EQ(bk_count(), 0);
    UT_NEAR(S.u[0].x, 0.1, 0.01);
    s = bk_status(2, 1);
    UT_ASSERT(s.act == 2u && s.ch == 1u && s.flags == BCU_STS_F_LANE);
    UT_NEAR(s.pos / (double)BCU_Q15_ONE, S.u[2].x, 0.01);
    UT_EQ(disc_at_lane(2, 1) & (HAL_MCE_DISC_BACKUP | HAL_MCE_DISC_BK_LINK), HAL_MCE_DISC_BK_LINK);
    /* the unit reports itself degraded: not available */
    bk_run(0.1, BCU_CMD_F_FAULT, 0.3);
    UT_EQ(disc_at_lane(2, 1) & HAL_MCE_DISC_BK_LINK, 0u);
    bk_run(0.1, 0u, 0.3);
    /* a unit that claims the actuators while the lanes drive them, the switch open: no channel
       follows, the rams stay with the lanes, and the lanes are told that the backup is not available */
    bk_run(1.0, BCU_CMD_F_ENGAGE, 0.9);
    UT_EQ(bk_count(), 0);
    UT_ASSERT(all_engaged());
    for (a = 1; a < ACT_N; a++) UT_NEAR(S.u[a].x, 0.0, 0.01);
    UT_NEAR(S.u[0].x, 0.1, 0.01);
    UT_EQ(disc_at_lane(0, 0) & (HAL_MCE_DISC_BACKUP | HAL_MCE_DISC_BK_LINK), 0u);
    /* one lane lost: its channels still do not follow the unit while another channel of the
       actuator is driven by its lane */
    g_lane_on[2] = false;
    bk_run(1.0, BCU_CMD_F_ENGAGE, 0.9);
    UT_EQ(bk_count(), 0);
    UT_NEAR(S.u[0].x, 0.1, 0.01);
    g_lane_on[2] = true;
    bk_run(0.2, 0u, 0.0);
    plant_run(1.0);
    UT_ASSERT(all_engaged());
    /* the guarded switch closed and the unit engaged: every channel follows the unit at once. From
       the cycle it enters backup mode a channel's command is the unit's: it never drives a cycle on
       the last command of the lane it was taken from (review R1, question 7; lane 0.1, unit 0.2) */
    act_sys_backup_switch(&S, true);
    {
        long n = (long)(0.010 / DT + 0.5), per = (long)(0.005 / DT + 0.5), i;
        for (i = 0; i < n; i++) {
            if ((i % per) == 0) bk_send(BCU_CMD_F_ENGAGE, 0.2, false);
            plant_step();
            for (k = 0; k < ACT_CH; k++) {
                const mce_chan_t *c = &S.u[0].ch[k];
                if (c->bk_mode && c->state == HAL_MCE_ST_ENGAGED) UT_NEAR(c->pos_cmd, 0.2, 1e-3);
            }
        }
    }
    UT_EQ(bk_count(), ACT_N * ACT_CH);
    bk_run(0.5, BCU_CMD_F_ENGAGE, 0.2);
    for (a = 0; a < ACT_N; a++) UT_NEAR(S.u[a].x, 0.2, 0.01);
    s = bk_status(3, 2);
    UT_EQ(s.flags, BCU_STS_F_BACKUP | BCU_STS_F_LATCH | BCU_STS_F_SWITCH);
    UT_EQ(disc_at_lane(3, 2) & (HAL_MCE_DISC_BACKUP | HAL_MCE_DISC_BK_LINK), HAL_MCE_DISC_BACKUP | HAL_MCE_DISC_BK_LINK);
    /* the lanes' commands and resets do nothing in backup mode; the switch may open again */
    act_sys_backup_switch(&S, false);
    g_cmd[1] = -0.5;
    for (k = 0; k < ACT_CH; k++) g_reset[k] = true;
    bk_run(0.5, BCU_CMD_F_ENGAGE, 0.2);
    for (k = 0; k < ACT_CH; k++) g_reset[k] = false;
    UT_EQ(bk_count(), ACT_N * ACT_CH);
    UT_NEAR(S.u[1].x, 0.2, 0.01);
    for (a = 0; a < ACT_N; a++) {
        for (k = 0; k < ACT_CH; k++) UT_EQ(S.u[a].ch[k].bit & (HAL_MCE_BIT_CMD_TIMEOUT | HAL_MCE_BIT_CMD_INVALID), 0u);
    }
    /* frames that fail their CRC are not taken: after 25 ms the channels stand by, still in backup mode,
       and the lanes do not get them back */
    {
        long n = (long)(0.060 / DT + 0.5), per = (long)(0.005 / DT + 0.5), i;
        for (i = 0; i < n; i++) {
            if ((i % per) == 0) bk_send(BCU_CMD_F_ENGAGE, -0.8, true);
            plant_step();
        }
    }
    UT_EQ(bk_count(), 0);
    for (a = 0; a < ACT_N; a++) {
        for (k = 0; k < ACT_CH; k++) UT_ASSERT(S.u[a].ch[k].bk_mode && S.u[a].ch[k].state == HAL_MCE_ST_STANDBY);
    }
    UT_ASSERT(fabs(S.u[0].x - 0.2) < 0.05); /* nothing drove the rams to the corrupted command */
    plant_run(0.5);
    UT_ASSERT(!all_engaged() && S.u[0].ch[0].state == HAL_MCE_ST_STANDBY);
    /* standing by with nothing to follow, it says "latched in backup mode" and not "engaged in
       backup mode" (IR-MCE-06): what a restarted unit and the hand-back read-back look for */
    s = bk_status(0, 0);
    UT_EQ(s.flags, BCU_STS_F_LATCH);
    /* the unit back: engaged again */
    bk_run(0.1, BCU_CMD_F_ENGAGE, 0.2);
    UT_EQ(bk_count(), ACT_N * ACT_CH);
    /* a reset flag with the engage flag still set does nothing; alone, it gives the channels back */
    bk_run(0.1, BCU_CMD_F_ENGAGE | BCU_CMD_F_RESET, 0.2);
    UT_EQ(bk_count(), ACT_N * ACT_CH);
    bk_run(0.050, BCU_CMD_F_RESET, 0.2);
    for (a = 0; a < ACT_N; a++) {
        for (k = 0; k < ACT_CH; k++) UT_ASSERT(!S.u[a].ch[k].bk_mode);
    }
    s = bk_status(0, 0);
    UT_EQ(s.flags & (BCU_STS_F_BACKUP | BCU_STS_F_LATCH), 0u);
    bk_run(1.0, 0u, 0.2);
    UT_ASSERT(all_engaged());
    UT_NEAR(S.u[1].x, -0.5, 0.01);
    /* no lane drives any channel (the lanes alive, all standing down): the channels follow an
       engaged unit by themselves, but not before MCE_BACKUP_LANE_DELAY */
    for (k = 0; k < ACT_CH; k++) g_engage[k] = false;
    plant_run(0.008);
    UT_ASSERT(S.u[0].ch[0].state == HAL_MCE_ST_STANDBY);
    bk_run(0.008, BCU_CMD_F_ENGAGE, -0.3);
    UT_EQ(bk_count(), 0);
    bk_run(0.040, BCU_CMD_F_ENGAGE, -0.3);
    UT_EQ(bk_count(), ACT_N * ACT_CH);
    bk_run(0.5, BCU_CMD_F_ENGAGE, -0.3);
    for (a = 0; a < ACT_N; a++) UT_NEAR(S.u[a].x, -0.3, 0.01);
    /* back to the lanes, then the lanes fall silent (halted): the channels time out, and follow
       the unit although their command timeout has latched */
    bk_run(0.050, BCU_CMD_F_RESET, -0.3);
    for (k = 0; k < ACT_CH; k++) g_engage[k] = true;
    bk_run(1.0, 0u, 0.0);
    UT_ASSERT(all_engaged());
    {
        long n = (long)(0.200 / DT + 0.5), per = (long)(0.005 / DT + 0.5), i;
        for (i = 0; i < n; i++) {
            if ((i % per) == 0) bk_send(BCU_CMD_F_ENGAGE, 0.4, false);
            act_sys_step(&S, &H, &HI, DT); /* no lane sends anything */
        }
    }
    UT_EQ(bk_count(), ACT_N * ACT_CH);
    for (a = 0; a < ACT_N; a++) {
        for (k = 0; k < ACT_CH; k++) UT_EQ(S.u[a].ch[k].bit & HAL_MCE_BIT_CMD_TIMEOUT, 0u);
    }
    /* a channel without power sends no status frame */
    act_sys_power(&S, 1, false, false);
    act_sys_step(&S, &H, &HI, DT);
    UT_ASSERT(!act_sys_backup_status(&S, 0, 1, f));
    UT_ASSERT(!act_sys_backup_status(&S, ACT_N, 0, f) && !act_sys_backup_status(&S, 0, ACT_CH, f));
}

/* ---- The backup link as a lane sees it (review finding R1-008) --------------------------------- */

static fcs_act_p0_t g_bv;
static ccdl_cmd_msg_t g_bv_rx[HAL_LANES];
static hal_act_fb_t g_bv_fb;
static bool g_bv_fresh[HAL_LANES];

/** Lane A's status of its channel of actuator a, and the records of lanes B and C: state and
    whether the channel hears the backup control unit. */
static void bv_set(uint8_t a, uint8_t lane, uint8_t state, bool hears)
{
    uint8_t disc = hears ? HAL_MCE_DISC_BK_LINK : 0u;
    if (lane == 0u) {
        g_bv_fb.mce[a].state = (uint8_t)(state - 1u); /* HAL_MCE_ST_* */
        g_bv_fb.mce[a].disc = disc;
    } else {
        put_record(&g_bv_rx[lane].act[a * FCS_ACT_REC_BYTES], state, 7u, 0.0f);
        g_bv_rx[lane].act[a * FCS_ACT_REC_BYTES + FCS_ACT_REC_DISC] = disc;
    }
}

/** Two frames of lane A (the other lanes' records are those of the frame before). */
static void bv_frames(void)
{
    msg_health_to_fcs_t h;
    hal_act_cmd_t cmd;
    float hyd[HAL_HYD] = { 207.0f, 207.0f };
    uint8_t a;
    int f;
    memset(&h, 0, sizeof(h));
    memset(&cmd, 0, sizeof(cmd));
    h.act_solo = FCS_ACT_SOLO_NONE;
    for (f = 0; f < 2; f++) {
        for (a = 0; a < HAL_ACTS; a++) g_bv_fb.mce[a].seq++;
        fcs_act_input(&g_bv, 0, &g_bv_fb, g_bv_rx, g_bv_fresh);
        fcs_act_output(&g_bv, 0, true, &h, g_bv_rx, g_bv_fresh, hyd, &cmd);
    }
}

static void bv_all_hear(void)
{
    uint8_t a, l;
    memset(&g_bv, 0, sizeof(g_bv));
    memset(g_bv_rx, 0, sizeof(g_bv_rx));
    memset(&g_bv_fb, 0, sizeof(g_bv_fb));
    for (l = 0; l < HAL_LANES; l++) {
        g_bv_fresh[l] = true;
        for (a = 0; a < HAL_ACTS; a++) bv_set(a, l, FCS_CH_ENGAGED, true);
    }
}

#define BV_BIT(a, l) (1u << ((a) * FCS_ACT_BK_ID + (l)))

/* @verifies LLR-FCS-ACT-811 LLR-FCS-ACT-812 HLR-FCS-280 HLR-FCS-450 */
static void t_act_backup_view(void)
{
    const uint8_t tail = (uint8_t)HAL_ACT_TAIL;
    uint8_t a;
    /* twelve channels hear the unit */
    bv_all_hear();
    bv_frames();
    UT_ASSERT(g_bv.bk_known && g_bv.bk_link && !g_bv.backup);
    UT_EQ(g_bv.bk_deaf, 0u);
    /* the own channel of the tail does not: recorded, and the backup still reaches the tail */
    bv_set(tail, 0, FCS_CH_ENGAGED, false);
    bv_frames();
    UT_ASSERT(g_bv.bk_link);
    UT_EQ(g_bv.bk_deaf, BV_BIT(tail, 0u));
    /* another lane's channel of another actuator as well: both recorded, the same in every lane */
    bv_set(0, 1, FCS_CH_STANDBY, false);
    bv_frames();
    UT_ASSERT(g_bv.bk_link);
    UT_EQ(g_bv.bk_deaf, BV_BIT(tail, 0u) | BV_BIT(0u, 1u));
    /* no channel of the tail hears it: the backup cannot take over, although three of the lane's
       own four channels hear it (the old rule asked only for one of them) */
    bv_all_hear();
    for (a = 0; a < HAL_LANES; a++) bv_set(tail, a, FCS_CH_ENGAGED, false);
    bv_frames();
    UT_ASSERT(g_bv.bk_known && !g_bv.bk_link);
    UT_EQ(g_bv.bk_deaf, BV_BIT(tail, 0u) | BV_BIT(tail, 1u) | BV_BIT(tail, 2u));
    /* a failed or testing channel that hears it is a hearing channel */
    bv_set(tail, 1, FCS_CH_FAILED, true);
    bv_frames();
    UT_ASSERT(g_bv.bk_link);
    /* one lane lost (no fresh message): nothing is known of its channels. Its old record says its
       tail channel hears the unit; that is not taken. With lane B's hearing: reached */
    bv_all_hear();
    g_bv_fresh[2] = false;
    bv_frames();
    UT_ASSERT(g_bv.bk_link);
    UT_EQ(g_bv.bk_deaf, 0u);
    UT_EQ(g_bv.ch[tail][2].state, FCS_CH_NO_DATA);
    bv_set(tail, 0, FCS_CH_ENGAGED, false);
    bv_frames();
    UT_ASSERT(g_bv.bk_link);
    UT_EQ(g_bv.bk_deaf, BV_BIT(tail, 0u));
    /* lanes A's and B's tail channels deaf, lane C's not known: not knowing is not hearing */
    bv_set(tail, 1, FCS_CH_ENGAGED, false);
    bv_frames();
    UT_ASSERT(!g_bv.bk_link);
    UT_EQ(g_bv.bk_deaf, BV_BIT(tail, 0u) | BV_BIT(tail, 1u));
    /* lane C back: its channel hears, the tail is reached again */
    g_bv_fresh[2] = true;
    bv_frames();
    UT_ASSERT(g_bv.bk_link);
    /* a lane that has lost its own channel's status (LOST in its record) knows nothing of it either */
    bv_all_hear();
    bv_set(tail, 0, FCS_CH_ENGAGED, false);
    bv_set(tail, 1, FCS_CH_LOST, true);
    bv_frames();
    UT_ASSERT(g_bv.bk_link); /* lane C's hears */
    UT_EQ(g_bv.bk_deaf, BV_BIT(tail, 0u));
    bv_set(tail, 2, FCS_CH_LOST, true);
    bv_frames();
    UT_ASSERT(!g_bv.bk_link);
    /* the own channels: none hears the unit (it is off) */
    bv_all_hear();
    for (a = 0; a < HAL_ACTS; a++) bv_set(a, 0, FCS_CH_ENGAGED, false);
    for (a = 0; a < HAL_ACTS; a++) {
        bv_set(a, 1, FCS_CH_ENGAGED, false);
        bv_set(a, 2, FCS_CH_ENGAGED, false);
    }
    bv_frames();
    UT_ASSERT(g_bv.bk_known && !g_bv.bk_link);
    UT_EQ(g_bv.bk_deaf, 0x7777u);
}

void suite_act(void);
void suite_act(void)
{
    static const ut_case_t cases[] = {
        { "actuator bus: one protocol for the FCC HAL and the MCE", t_act_mce_protocol },
        { "actuator records: CCDL and view packing", t_act_records_and_view },
        { "actuator status: acceptance, stale, invalid, lost cause", t_act_status_acceptance },
        { "actuator commands: equalisation, force fight, reset, solo", t_act_equalisation_and_force_fight },
        { "actuator monitors: jam, spool, bypass, no channel", t_act_unit_monitor },
        { "MCE model: current, inner and position loops", t_mce_loops },
        { "MCE model: engage logic, invalid commands, reset, power", t_mce_engage_logic },
        { "MCE model: channel self-monitors", t_mce_monitors },
        { "MCE model: halt, over-temperature, jam, spool, bypass", t_mce_other_failures },
        { "MCE backup link: arbitration between the lane and the backup control unit", t_mce_backup },
        { "MCE monitor link: the tap, the monitor's status, its timeout", t_mce_monitor },
        { "backup link as a lane sees it: one channel deaf, an actuator not reached, a lane lost", t_act_backup_view },
    };
    (void)ut_run("Actuators and MCE", cases, UT_COUNT(cases));
}
