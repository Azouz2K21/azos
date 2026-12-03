/**
 * @file test_ecu.c
 * @brief Unit tests of the engine control units' software (apps/ecu): the frames of the engine bus
 *        against the lanes' encoder, the links, self-test, switch and supervision, governing alone,
 *        the engine control, change-over and tracking, OEI, the caution discrete, fault records
 *        and the independence of the source. A small rig wires two units of two channels as the
 *        aircraft does (docs/design/engine-control-units.md section 2).
 */
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "bus_icd.h"
#include "e2e.h"
#include "ecu.h"
#include "ecu_link.h"
#include "ut.h"

#define T_ENG 2
#define T_CH 2
#define T_LANES 3

/* ---- The rig ----------------------------------------------------------------------------------- */

typedef struct {
    ecu_t u;
    ecu_io_t io;
} chan_t;

static chan_t C[T_ENG][T_CH];
static struct {
    int n_eng;                  /* engines wired (1: engine 1 only) */
    bool lane_on[T_LANES];      /* lane l sends its supervision */
    float coll[T_LANES];        /* what each lane sends */
    float ref[T_LANES];
    unsigned flags[T_LANES];    /* BP_F_* of each lane */
    unsigned sel[T_LANES];      /* selection word */
    bool bad_crc[T_LANES];      /* lane l's frames corrupted */
    e2e_tx_t tx[T_LANES][T_ENG];
    bool xch, xeng;             /* links wired */
    int sel_ch[T_ENG];          /* channel the selection hardware has in control */
    double n1[T_ENG], n2[T_ENG], tot[T_ENG], tq[T_ENG];
    double lever;
    int sw[T_ENG];              /* ECU_SW_* */
    bool both[T_ENG];           /* both switch contacts closed */
    bool wow;
    unsigned wire[T_ENG][T_CH]; /* wire breaks of each channel's sensors */
    bool coil_open[T_ENG][T_CH];
    double fmv[T_ENG];          /* metered fuel */
    bool model;                 /* N2 follows the metered fuel */
    double load[T_ENG];         /* model: fuel the rotor needs above the anticipation */
    int valve;                  /* transfer valve switch: 0 not wired, 1 reports, 2 never reports, 3 stays reporting */
    bool rev[T_ENG];            /* what the switch's line says */
} R;

static bool healthy(int e, int c)
{
    return (C[e][c].io.dout & ECU_DOUT_HEALTHY) != 0u;
}

static bool drives(int e, int c)
{
    return ((C[e][c].io.dout & ECU_DOUT_DRIVE) != 0u) && !R.coil_open[e][c];
}

static void inputs(int e, int c)
{
    ecu_io_t *io = &C[e][c].io;
    unsigned din = 0u;
    int s, l;
    io->sens[ECU_S_N1] = (float)R.n1[e];
    io->sens[ECU_S_N2] = (float)R.n2[e];
    io->sens[ECU_S_TOT] = (float)R.tot[e];
    io->sens[ECU_S_TQ] = (float)R.tq[e];
    io->sens[ECU_S_LEVER] = (float)R.lever;
    for (s = 0; s < ECU_SENS; s++) io->sens_rx[s]++;
    io->sens_wire = (azos_u8)R.wire[e][c];
    if (R.both[e]) {
        din |= ECU_DIN_SW_IDLE | ECU_DIN_SW_FLY;
    } else if (R.sw[e] == ECU_SW_FLY) {
        din |= ECU_DIN_SW_FLY;
    } else if (R.sw[e] == ECU_SW_IDLE) {
        din |= ECU_DIN_SW_IDLE;
    }
    din |= R.wow ? ECU_DIN_WOW : 0u;
    din |= (R.sel_ch[e] == c) ? ECU_DIN_SELECTED : 0u;
    din |= healthy(e, 1 - c) ? ECU_DIN_PARTNER_OK : 0u;
    din |= (e != 0) ? ECU_DIN_ENG2 : 0u;
    din |= (c != 0) ? ECU_DIN_CHB : 0u;
    din |= R.rev[e] ? ECU_DIN_REV : 0u;
    io->din = (azos_u8)din;
    io->fmv = (float)R.fmv[e];
    io->coil_fb = drives(e, c) ? io->coil : 0.0f;
    for (l = 0; l < T_LANES; l++) {
        if (R.lane_on[l]) {
            float v[BP_CAN_FIELDS_MAX];
            azos_u8 d[BP_CAN_DATA_MAX];
            v[0] = R.coll[l];
            v[1] = R.ref[l];
            v[2] = (float)R.sel[l];
            bus_can_pack((azos_u8)BC_ECU_SUP, v, (azos_u8)R.flags[l], d);
            if (c == 0) {
                e2e_protect(&R.tx[l][e], bus_can_data_id((azos_u8)BC_ECU_SUP, (azos_u8)e, (azos_u8)l), d, 8u);
            } else {
                /* the same frame reaches both channels: take channel A's */
                memcpy(d, C[e][0].io.sup[l], sizeof(d));
            }
            if (R.bad_crc[l] && c == 0) d[0] ^= 0x01u;
            io->sup_id[l] = bus_can_id((azos_u8)BC_ECU_SUP, (azos_u8)e, (azos_u8)l);
            io->sup_dlc[l] = 8u;
            memcpy(io->sup[l], d, sizeof(d));
            io->sup_count[l]++;
        }
    }
}

static void rig(int n_eng)
{
    int e, c, l;
    memset(C, 0, sizeof(C));
    memset(&R, 0, sizeof(R));
    R.n_eng = n_eng;
    R.xch = R.xeng = true;
    for (e = 0; e < T_ENG; e++) {
        R.n1[e] = 90.0;
        R.n2[e] = 100.0;
        R.tot[e] = 600.0;
        R.tq[e] = 50.0;
        R.sw[e] = ECU_SW_FLY;
        R.fmv[e] = 0.65;
    }
    R.lever = 0.5;
    for (l = 0; l < T_LANES; l++) {
        R.coll[l] = 0.5f;
        R.ref[l] = 100.0f;
        R.flags[l] = BP_F_VALID;
    }
    for (e = 0; e < n_eng; e++) {
        for (c = 0; c < T_CH; c++) {
            inputs(e, c);
            ecu_init(&C[e][c].u, &C[e][c].io);
        }
    }
}

static void lanes(bool on)
{
    int l;
    for (l = 0; l < T_LANES; l++) R.lane_on[l] = on;
}

/** One frame of every channel, then the links, the selection hardware, the metering unit and the
    engine model. */
static void step(int n)
{
    int k, e, c;
    for (k = 0; k < n; k++) {
        for (e = 0; e < R.n_eng; e++) {
            for (c = 0; c < T_CH; c++) {
                inputs(e, c);
                ecu_step(&C[e][c].u);
            }
        }
        for (e = 0; e < R.n_eng; e++) {
            for (c = 0; c < T_CH && R.xch; c++) {
                memcpy(C[e][1 - c].io.xch, C[e][c].io.xch_tx, ECU_XCH_BYTES);
                C[e][1 - c].io.xch_count++;
            }
            if (R.xeng && R.n_eng == T_ENG) {
                const chan_t *s = &C[e][R.sel_ch[e]];
                for (c = 0; c < T_CH; c++) {
                    memcpy(C[1 - e][c].io.xeng, s->io.xeng_tx, ECU_XENG_BYTES);
                    C[1 - e][c].io.xeng_count++;
                }
            }
            if (!healthy(e, R.sel_ch[e]) && healthy(e, 1 - R.sel_ch[e])) {
                R.sel_ch[e] = 1 - R.sel_ch[e];
            }
            if (drives(e, R.sel_ch[e])) {
                R.fmv[e] = C[e][R.sel_ch[e]].io.coil;
            }
            if (R.valve == 1) {
                R.rev[e] = !drives(e, R.sel_ch[e]);
            } else if (R.valve == 3) {
                R.rev[e] = R.rev[e] || !drives(e, R.sel_ch[e]);
            } else {
                R.rev[e] = false;
            }
            if (R.model) {
                double need = 0.47 + 0.36 * R.lever + R.load[e];
                R.n2[e] += (R.fmv[e] - need) * 100.0 * ECU_DT;
            }
        }
    }
}

static ecu_t *U(int e, int c)
{
    return &C[e][c].u;
}

/* ---- Cases ------------------------------------------------------------------------------------ */

/* @verifies HLR-ECU-005 HLR-ECU-015 LLR-ECU-LNK-001 LLR-ECU-LNK-002 LLR-ECU-LNK-003 LLR-ECU-LNK-004
   LLR-ECU-LNK-005 LLR-ECU-LNK-006 LLR-ECU-LNK-007 LLR-ECU-LNK-008 LLR-ECU-LNK-009 LLR-ECU-LNK-010
   LLR-ECU-LNK-011 LLR-ECU-LNK-012 LLR-ECU-LNK-013 LLR-ECU-STS-002 */
static void t_bus(void)
{
    static const azos_u8 kat[8] = { 0x00, 0x50, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06 };
    float v[BP_CAN_FIELDS_MAX] = { 0.37f, 101.25f, 2.0f };
    azos_u8 d[BP_CAN_DATA_MAX], d2[BP_CAN_DATA_MAX];
    e2e_tx_t tx = { 0u };
    e2e_rx_t rx = { 0u, 0u };
    ecu_sup_frame_t f;
    azos_u16 did;
    int e, l, c, m;
    /* identifiers and data IDs of the ICD, the lanes' and the unit's own computation */
    UT_EQ(bus_can_id((azos_u8)BC_ECU_SUP, 1u, 1u), 0x08DA1405u);
    UT_EQ(ecu_can_id(ECU_FCC_BASE, (azos_u16)(ECU_DOC_SUP + 1u), 1u), 0x08DA1405u);
    UT_EQ(bus_can_id((azos_u8)BC_ECU_STS1, 3u, 2u), 0x0A62160Eu);
    UT_EQ(ecu_can_id(ECU_ECU_BASE, (azos_u16)(ECU_DOC_STS1 + 3u), 2u), 0x0A62160Eu);
    for (e = 0; e < T_ENG; e++) {
        for (l = 0; l < T_LANES; l++) {
            UT_EQ(ecu_data_id((azos_u16)(ECU_DOC_SUP + (unsigned)e), (azos_u8)l),
                  bus_can_data_id((azos_u8)BC_ECU_SUP, (azos_u8)e, (azos_u8)l));
            UT_EQ(ecu_can_id(ECU_FCC_BASE, (azos_u16)(ECU_DOC_SUP + (unsigned)e), (azos_u8)l),
                  bus_can_id((azos_u8)BC_ECU_SUP, (azos_u8)e, (azos_u8)l));
        }
    }
    UT_EQ(ecu_e2e_crc(0x1234u, kat, 8u), 0x96u);
    UT_EQ(ecu_e2e_crc(0x1234u, kat, 8u), e2e_crc(0x1234u, kat, 8u));
    /* a supervision payload of the lanes' encoder, decoded and checked by the unit */
    did = bus_can_data_id((azos_u8)BC_ECU_SUP, 1u, 2u);
    bus_can_pack((azos_u8)BC_ECU_SUP, v, (azos_u8)(BP_F_VALID | BP_F_ECU_GROUND), d);
    e2e_protect(&tx, did, d, 8u);
    UT_EQ(ecu_e2e_check(did, d, 8u, false, 0u), ECU_E2E_INITIAL);
    ecu_sup_decode(d, &f);
    UT_EQ(f.flags, 0x30u);
    UT_NEAR(f.coll, 0.37, 1.0 / 65535.0);
    UT_NEAR(f.nr_ref, 101.25, 0.006);
    UT_EQ(f.sel, 2u);
    memcpy(d2, d, sizeof(d));
    bus_can_pack((azos_u8)BC_ECU_SUP, v, (azos_u8)BP_F_VALID, d);
    e2e_protect(&tx, did, d, 8u);
    UT_EQ(ecu_e2e_check(did, d, 8u, true, (azos_u8)(d2[1] & 0x0Fu)), ECU_E2E_OK);
    UT_EQ(ecu_e2e_check(did, d, 8u, true, (azos_u8)(d[1] & 0x0Fu)), ECU_E2E_REPEATED);
    UT_EQ(ecu_e2e_check(did, d, 8u, true, (azos_u8)(((d[1] & 0x0Fu) + 12u) % 15u)), ECU_E2E_BAD_SEQ);
    UT_EQ(ecu_e2e_check(bus_can_data_id((azos_u8)BC_ECU_SUP, 0u, 2u), d, 8u, true, 0u), ECU_E2E_BAD_CRC);
    UT_EQ(ecu_e2e_check(did, d, 7u, true, 0u), ECU_E2E_BAD_CRC);
    d[5] ^= 0x10u;
    UT_EQ(ecu_e2e_check(did, d, 8u, true, 0u), ECU_E2E_BAD_CRC);
    /* the unit's status payloads, checked and read by the lanes' decoder */
    rig(1);
    lanes(true);
    step(200);
    for (c = 0; c < T_CH; c++) {
        for (m = 0; m < ECU_STS_MSGS; m++) {
            azos_u8 def = (azos_u8)((m == 0) ? BC_ECU_STS1 : BC_ECU_STS2);
            for (l = 0; l < T_LANES; l++) {
                float w[BP_CAN_FIELDS_MAX];
                rx.synced = 0u;
                UT_ASSERT(e2e_accept(e2e_check(&rx, bus_can_data_id(def, (azos_u8)c, (azos_u8)l), C[0][c].io.sts[m][l], 8u,
                                               BP_E2E_MAX_DELTA)));
                UT_ASSERT((C[0][c].io.sts[m][l][1] & BP_F_VALID) != 0u);
                bus_can_unpack(def, C[0][c].io.sts[m][l], w);
                if (m == 0) {
                    UT_EQ(((unsigned)w[0]) & 0x0Fu, U(0, c)->e.state);
                    UT_NEAR(w[1], U(0, c)->e.wf, 0.001);
                    UT_NEAR(w[2], U(0, c)->e.nr_ref, 0.01);
                    UT_EQ((C[0][c].io.sts[m][l][1] & BP_F_ECU_CONTROL) != 0u, c == 0);
                    UT_ASSERT((C[0][c].io.sts[m][l][1] & BP_F_ECU_HEALTHY) != 0u);
                } else {
                    UT_EQ((unsigned)w[0], U(0, c)->faults);
                    UT_EQ(((unsigned)w[1]) & 0x7u, 0x7u); /* three lanes heard */
                    UT_NEAR(w[2], ECU_AEO_TQ_MAX - 50.0, 0.01);
                }
            }
        }
    }
}

/* @verifies LLR-ECU-LNK-014 LLR-ECU-LNK-015 LLR-ECU-LNK-016 LLR-ECU-LNK-017 LLR-ECU-LNK-018
   LLR-ECU-LNK-019 */
static void t_links(void)
{
    ecu_xch_t x, y;
    ecu_xeng_t o, q;
    azos_u8 b[ECU_XCH_BYTES], b2[ECU_XENG_BYTES];
    unsigned i, k, refused = 0u, n = 0u;
    memset(&x, 0, sizeof(x));
    x.seq = 7u;
    x.flags = (azos_u8)(ECU_XCH_F_CONTROL | ECU_XCH_F_GOV);
    x.state = (azos_u8)ECU_ENG_FLY;
    x.abort_reason = 3u;
    x.relights = 2u;
    x.wf = 0.61f;
    x.gov_int = -0.12f;
    x.nr_ref = 99.5f;
    x.sens[ECU_S_N1] = 91.3f;
    x.sens[ECU_S_N2] = 100.2f;
    x.sens[ECU_S_TOT] = 712.4f;
    x.sens[ECU_S_TQ] = -3.5f;
    x.sens[ECU_S_LEVER] = 0.44f;
    for (i = 0; i < ECU_SENS; i++) x.sens_ok[i] = (i != ECU_S_TOT);
    x.start_s = 31u;
    ecu_xch_encode(&x, b);
    UT_ASSERT(ecu_xch_decode(b, &y));
    UT_EQ(y.seq, 7u);
    UT_EQ(y.flags, x.flags);
    UT_EQ(y.state, ECU_ENG_FLY);
    UT_EQ(y.abort_reason, 3u);
    UT_EQ(y.relights, 2u);
    UT_NEAR(y.wf, 0.61, 1e-4);
    UT_NEAR(y.gov_int, -0.12, 1e-4);
    UT_NEAR(y.nr_ref, 99.5, 0.006);
    UT_NEAR(y.sens[ECU_S_N1], 91.3, 0.006);
    UT_NEAR(y.sens[ECU_S_TQ], -3.5, 0.006);
    UT_NEAR(y.sens[ECU_S_LEVER], 0.44, 1e-4);
    UT_ASSERT(!y.sens_ok[ECU_S_TOT] && y.sens_ok[ECU_S_N2]);
    UT_EQ(y.start_s, 31u);
    for (i = 0; i < ECU_XCH_BYTES; i++) {
        for (k = 0; k < 8u; k++) {
            b[i] ^= (azos_u8)(1u << k);
            refused += ecu_xch_decode(b, &y) ? 0u : 1u;
            n++;
            b[i] ^= (azos_u8)(1u << k);
        }
    }
    memset(&o, 0, sizeof(o));
    o.seq = 9u;
    o.flags = (azos_u8)(ECU_XENG_F_CONTROL | ECU_XENG_F_DELIVER | ECU_XENG_F_DATA);
    o.state = (azos_u8)ECU_ENG_OEI;
    o.n1 = 101.0f;
    o.tq = 120.5f;
    o.n2 = 98.7f;
    o.eng = 1u;
    ecu_xeng_encode(&o, b2);
    UT_ASSERT(ecu_xeng_decode(b2, &q));
    UT_EQ(q.state, ECU_ENG_OEI);
    UT_EQ(q.eng, 1u);
    UT_NEAR(q.tq, 120.5, 0.006);
    UT_NEAR(q.n2, 98.7, 0.006);
    for (i = 0; i < ECU_XENG_BYTES; i++) {
        for (k = 0; k < 8u; k++) {
            b2[i] ^= (azos_u8)(1u << k);
            refused += ecu_xeng_decode(b2, &q) ? 0u : 1u;
            n++;
            b2[i] ^= (azos_u8)(1u << k);
        }
    }
    UT_EQ(refused, n); /* every single bit error refused */
    /* the median and the limits */
    UT_NEAR(ecu_median3(3.0f, 1.0f, 2.0f), 2.0, 0.0);
    UT_NEAR(ecu_median3(1.0f, 1.0f, 5.0f), 1.0, 0.0);
    UT_NEAR(ecu_clamp(2.0f, 0.0f, 1.0f), 1.0, 0.0);
    UT_NEAR(ecu_clamp(-2.0f, 0.0f, 1.0f), 0.0, 0.0);
}

/* @verifies HLR-ECU-002 HLR-ECU-003 LLR-ECU-BIT-001 LLR-ECU-INI-001 LLR-ECU-STP-001 LLR-ECU-UTL-001
   LLR-ECU-UTL-002 LLR-ECU-UTL-003 */
static void t_self_test(void)
{
    int k;
    azos_u8 w0;
    rig(1);
    UT_EQ(U(0, 0)->eng, 0u);
    UT_EQ(U(0, 1)->chan, 1u);
    UT_EQ(U(0, 0)->mode, ECU_MODE_AUTONOMOUS);
    w0 = C[0][0].io.wdg;
    for (k = 1; k < (int)ECU_PBIT_FRAMES; k++) {
        step(1);
        UT_EQ(U(0, 0)->state, ECU_ST_PBIT);
        UT_EQ(C[0][0].io.dout & (ECU_DOUT_DRIVE | ECU_DOUT_HEALTHY), 0u); /* drives nothing */
        UT_EQ(U(0, 0)->e.state, ECU_ENG_OFF);                             /* no engine control */
        UT_ASSERT(C[0][0].io.wdg != w0 || (k % 2) == 0);
    }
    step(1);
    UT_EQ(U(0, 0)->state, ECU_ST_RUN);
    UT_ASSERT(!ecu_fault_active(U(0, 0), ECU_FLT_KAT));
    UT_ASSERT(healthy(0, 0) && healthy(0, 1));
    step(1);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_FLY); /* an engine already running: control resumed */
    UT_ASSERT(drives(0, 0) && !drives(0, 1));
    UT_EQ(ecu_e2e_crc((azos_u16)ECU_KAT_DID, (const azos_u8[])ECU_KAT_PAYLOAD, 8u), ECU_KAT_CRC);
}

/* @verifies HLR-ECU-004 LLR-ECU-INP-001 LLR-ECU-INP-002 */
static void t_switch(void)
{
    rig(1);
    R.sw[0] = ECU_SW_IDLE;
    R.wow = true;
    step(1);
    UT_EQ(U(0, 0)->sw, ECU_SW_IDLE); /* the first read is taken as it is */
    UT_ASSERT(U(0, 0)->wow);
    /* a new position after 100 ms */
    R.sw[0] = ECU_SW_FLY;
    step((int)ECU_SW_FRAMES - 1);
    UT_EQ(U(0, 0)->sw, ECU_SW_IDLE);
    step(1);
    UT_EQ(U(0, 0)->sw, ECU_SW_FLY);
    /* a short glitch is not taken */
    R.sw[0] = ECU_SW_OFF;
    step(5);
    R.sw[0] = ECU_SW_FLY;
    step((int)ECU_SW_FRAMES);
    UT_EQ(U(0, 0)->sw, ECU_SW_FLY);
    /* both contacts closed: the last valid position held at once, reported after 100 ms (#98) */
    R.both[0] = true;
    step((int)ECU_SW_BOTH_FRAMES - 1);
    UT_EQ(U(0, 0)->sw, ECU_SW_FLY);
    UT_ASSERT(!ecu_fault_active(U(0, 0), ECU_FLT_SW_BOTH));
    step(1);
    UT_ASSERT(ecu_fault_active(U(0, 0), ECU_FLT_SW_BOTH));
    UT_ASSERT((U(0, 0)->faults & ECU_FW_SW) != 0u);
    R.both[0] = false;
    R.sw[0] = ECU_SW_IDLE;
    step(1);
    UT_ASSERT(!ecu_fault_active(U(0, 0), ECU_FLT_SW_BOTH));
    step((int)ECU_SW_FRAMES);
    UT_EQ(U(0, 0)->sw, ECU_SW_IDLE);
    /* weight on wheels: 50 ms both ways */
    R.wow = false;
    step((int)ECU_WOW_FRAMES - 1);
    UT_ASSERT(U(0, 0)->wow);
    step(1);
    UT_ASSERT(!U(0, 0)->wow);
    R.wow = true;
    step(3);
    R.wow = false;
    step((int)ECU_WOW_FRAMES);
    UT_ASSERT(!U(0, 0)->wow); /* a bounce is not taken */
}

/* @verifies HLR-ECU-005 HLR-ECU-019 LLR-ECU-SUP-001 LLR-ECU-SUP-002 LLR-ECU-SUP-004 */
static void t_supervision(void)
{
    rig(1);
    lanes(true);
    R.coll[0] = 0.4f;
    R.coll[1] = 0.5f;
    R.coll[2] = 0.9f;
    R.ref[0] = 100.0f;
    R.ref[1] = 101.0f;
    R.ref[2] = 104.0f;
    R.flags[0] = BP_F_VALID | BP_F_ECU_GROUND;
    R.flags[1] = BP_F_VALID | BP_F_ECU_GROUND | BP_F_ECU_INHIBIT;
    R.flags[2] = BP_F_VALID | BP_F_ECU_IDLE;
    step((int)ECU_LANES_BACK_FRAMES + 2);
    UT_EQ(U(0, 0)->mode, ECU_MODE_SUPERVISED);
    UT_EQ(U(0, 0)->heard, 0x7u);
    UT_NEAR(U(0, 0)->coll, 0.5, 1e-4);   /* median */
    UT_NEAR(U(0, 0)->nr_ref, 101.0, 0.01);
    UT_ASSERT(U(0, 0)->ground);          /* two of three */
    UT_ASSERT(!U(0, 0)->idle_req);       /* one of three */
    UT_ASSERT(!U(0, 0)->inhibit);
    /* two lanes: the mean; a flag of one of two is taken */
    R.lane_on[2] = false;
    step(10);
    UT_EQ(U(0, 0)->heard, 0x3u);
    UT_NEAR(U(0, 0)->coll, 0.45, 1e-4);
    UT_NEAR(U(0, 0)->nr_ref, 100.5, 0.01);
    UT_ASSERT(U(0, 0)->inhibit);
    /* a reference outside the power-on range is refused whatever the lane */
    R.ref[1] = 110.0f;
    step(10);
    UT_EQ(U(0, 0)->heard, 0x1u);
    UT_ASSERT(ecu_fault_active(U(0, 0), ECU_FLT_SUP_RANGE));
    UT_NEAR(U(0, 0)->nr_ref, 100.0, 0.01);
    R.ref[1] = 101.0f;
    /* a corrupt frame is refused */
    R.bad_crc[0] = true;
    step(10);
    UT_EQ(U(0, 0)->heard, 0x2u);
    UT_ASSERT(ecu_fault_active(U(0, 0), ECU_FLT_SUP_E2E));
    R.bad_crc[0] = false;
    /* OEI training only when every fresh lane selects the same engine */
    R.lane_on[2] = true;
    R.sel[0] = R.sel[1] = R.sel[2] = 1u;
    step(10);
    UT_EQ(U(0, 0)->train, ECU_TRAIN_ENG1);
    R.sel[2] = 2u;
    step(2);
    UT_EQ(U(0, 0)->train, ECU_TRAIN_NONE);
    R.sel[0] = R.sel[1] = R.sel[2] = 3u; /* not used: refused */
    step(10);
    UT_EQ(U(0, 0)->heard, 0u);
}

/* @verifies HLR-ECU-006 HLR-ECU-018 LLR-ECU-SUP-003 LLR-ECU-SUP-004 LLR-ECU-STS-001 LLR-ECU-OUT-002 */
static void t_lanes_lost(void)
{
    int k;
    rig(1);
    lanes(true);
    R.coll[0] = R.coll[1] = R.coll[2] = 0.3f;
    R.ref[0] = R.ref[1] = R.ref[2] = 102.0f;
    R.lever = 0.7;
    R.wow = false;
    R.flags[0] = R.flags[1] = R.flags[2] = BP_F_VALID | BP_F_ECU_GROUND;
    step((int)ECU_LANES_BACK_FRAMES - 1);
    UT_EQ(U(0, 0)->mode, ECU_MODE_AUTONOMOUS); /* starts governing alone */
    step(1);
    UT_EQ(U(0, 0)->mode, ECU_MODE_SUPERVISED);
    UT_NEAR(U(0, 0)->coll, 0.3, 1e-4);
    UT_ASSERT(U(0, 0)->ground);
    /* the lanes fall silent: fresh for 20 ms, then the last references are held for 100 ms, then
       the unit governs alone */
    lanes(false);
    for (k = 1; k < (int)(ECU_SUP_STALE_FRAMES + ECU_LANES_LOST_FRAMES - 1u); k++) {
        step(1);
        UT_EQ(U(0, 0)->mode, ECU_MODE_SUPERVISED);
        UT_NEAR(U(0, 0)->coll, 0.3, 1e-4);
        UT_NEAR(U(0, 0)->nr_ref, 102.0, 0.01);
    }
    step(1);
    UT_EQ(U(0, 0)->mode, ECU_MODE_AUTONOMOUS);
    UT_ASSERT(ecu_fault_active(U(0, 0), ECU_FLT_LANES_LOST));
    UT_NEAR(U(0, 0)->coll, 0.7, 1e-4);       /* its own lever: the anticipation goes on */
    UT_NEAR(U(0, 0)->nr_ref, ECU_NR_REF_AUTO, 0.0);
    UT_ASSERT(!U(0, 0)->ground);              /* its own contact */
    step(4);
    UT_ASSERT((C[0][0].io.sts[ECU_STS1][0][1] & BP_F_ECU_AUTO) != 0u);
    UT_ASSERT((U(0, 0)->faults & ECU_FW_LANES) != 0u);
    /* the loss of the lanes never sets the caution discrete; the engine is still governed */
    UT_EQ(C[0][0].io.dout & ECU_DOUT_CAUTION, 0u);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_FLY);
    UT_ASSERT(drives(0, 0));
    /* a lever sensor lost on both channels: the collective is held */
    R.wire[0][0] = R.wire[0][1] = 1u << ECU_S_LEVER;
    R.lever = 0.2;
    step(2);
    UT_NEAR(U(0, 0)->coll, 0.7, 1e-4);
    R.wire[0][0] = R.wire[0][1] = 0u;
    /* the lanes back for 500 ms: supervised again */
    lanes(true);
    step((int)ECU_LANES_BACK_FRAMES - 1);
    UT_EQ(U(0, 0)->mode, ECU_MODE_AUTONOMOUS);
    step(1);
    UT_EQ(U(0, 0)->mode, ECU_MODE_SUPERVISED);
    UT_ASSERT(!ecu_fault_active(U(0, 0), ECU_FLT_LANES_LOST));
}

/* @verifies HLR-ECU-007 LLR-ECU-CTL-001 LLR-ECU-CTL-003 LLR-ECU-CTL-004 LLR-ECU-CTL-005 LLR-ECU-CTL-006
   LLR-ECU-CTL-007 LLR-ECU-CTL-012 LLR-ECU-CTL-015 LLR-ECU-CTL-017 LLR-ECU-CTL-021 LLR-ECU-CTL-022
   LLR-ECU-CTL-027 */
static void t_start(void)
{
    rig(1);
    R.n1[0] = 0.0;
    R.n2[0] = 0.0;
    R.tot[0] = 20.0;
    R.tq[0] = 0.0;
    R.sw[0] = ECU_SW_OFF;
    R.wow = true;
    R.fmv[0] = 0.0;
    step((int)ECU_PBIT_FRAMES + 5);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_OFF);
    UT_EQ(C[0][0].io.dout & (ECU_DOUT_STARTER | ECU_DOUT_VALVE), 0u);
    R.sw[0] = ECU_SW_IDLE;
    step((int)ECU_SW_FRAMES + 1);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_CRANK);
    UT_ASSERT((C[0][0].io.dout & ECU_DOUT_STARTER) != 0u && (C[0][0].io.dout & ECU_DOUT_VALVE) == 0u);
    UT_EQ(U(0, 1)->e.state, ECU_ENG_CRANK); /* tracked by B */
    UT_EQ(C[0][1].io.dout & ECU_DOUT_STARTER, 0u);
    R.n1[0] = 15.0;
    step(2);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_LIGHTOFF);
    UT_ASSERT((C[0][0].io.dout & (ECU_DOUT_STARTER | ECU_DOUT_IGN | ECU_DOUT_VALVE)) ==
              (ECU_DOUT_STARTER | ECU_DOUT_IGN | ECU_DOUT_VALVE));
    UT_NEAR(C[0][0].io.coil, ECU_WF_START, 0.002);
    R.tot[0] = 450.0;
    step(2);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_ACCEL);
    R.n1[0] = 55.0;
    step(2);
    UT_EQ(C[0][0].io.dout & ECU_DOUT_STARTER, 0u); /* above ECU_N1_STARTER_OFF */
    R.n1[0] = 70.0;
    R.n2[0] = 60.0;
    step(2);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_IDLE);
    /* to FLY, then shut down */
    R.sw[0] = ECU_SW_FLY;
    step((int)ECU_SW_FRAMES + 1);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_FLY);
    R.sw[0] = ECU_SW_OFF;
    step((int)ECU_SW_FRAMES + 1);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_SHUTDOWN);
    UT_EQ(C[0][0].io.dout & ECU_DOUT_VALVE, 0u);
    R.n1[0] = 5.0;
    step(2);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_OFF);
    /* a hot start: dry motoring, then ABORT, reset by the switch at OFF */
    R.n1[0] = 0.0;
    R.tot[0] = 20.0;
    R.sw[0] = ECU_SW_IDLE;
    step((int)ECU_SW_FRAMES + 1);
    R.n1[0] = 20.0;
    step(2);
    R.tot[0] = 850.0;
    step(2);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_MOTOR);
    UT_EQ(U(0, 0)->e.abort_reason, ECU_ABORT_HOT);
    UT_EQ(U(0, 0)->log[(U(0, 0)->log_head + ECU_LOG_N - 1u) % ECU_LOG_N].code, ECU_FLT_START_ABORT);
    UT_EQ(U(0, 0)->log[(U(0, 0)->log_head + ECU_LOG_N - 1u) % ECU_LOG_N].detail, ECU_ABORT_HOT);
    step((int)ECU_MOTOR_FRAMES + 1);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_ABORT);
    R.sw[0] = ECU_SW_OFF;
    step((int)ECU_SW_FRAMES + 1);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_OFF);
    /* the switch back to OFF during the crank aborts at once */
    R.sw[0] = ECU_SW_IDLE;
    R.n1[0] = 0.0;
    R.tot[0] = 20.0;
    step((int)ECU_SW_FRAMES + 1);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_CRANK);
    R.sw[0] = ECU_SW_OFF;
    step((int)ECU_SW_FRAMES + 1);
    UT_EQ(U(0, 0)->e.abort_reason, ECU_ABORT_SWITCH);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_OFF);
    /* no start without a usable N1 */
    R.wire[0][0] = R.wire[0][1] = 1u << ECU_S_N1;
    R.sw[0] = ECU_SW_IDLE;
    step((int)ECU_SW_FRAMES + 1);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_OFF);
}

/* @verifies HLR-ECU-008 HLR-ECU-009 LLR-ECU-CTL-018 LLR-ECU-CTL-019 LLR-ECU-CTL-020 LLR-ECU-CTL-023
   LLR-ECU-CTL-024 LLR-ECU-CTL-026 */
static void t_governing(void)
{
    double lo = 200.0;
    int k;
    rig(1);
    lanes(true);
    R.model = true;
    R.fmv[0] = 0.47 + 0.36 * 0.5;
    step(200);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_FLY);
    UT_NEAR(R.n2[0], 100.0, 0.3);
    /* the rotor needs 5 % more fuel than the anticipation gives: N2 droops and recovers */
    R.load[0] = 0.05;
    for (k = 0; k < 200 * 10; k++) {
        step(1);
        if (R.n2[0] < lo) lo = R.n2[0];
    }
    if (!ut_listing()) printf("    N2 droop %.2f %%, after 10 s %.2f %%\n", 100.0 - lo, R.n2[0]);
    UT_ASSERT(lo > 97.0);
    UT_NEAR(R.n2[0], 100.0, 0.3);
    /* the lever pulled with the lanes: the anticipation follows the lanes' collective */
    R.coll[0] = R.coll[1] = R.coll[2] = 0.8f;
    R.lever = 0.8;
    lo = 200.0;
    for (k = 0; k < 200 * 5; k++) {
        step(1);
        if (R.n2[0] < lo) lo = R.n2[0];
    }
    if (!ut_listing()) printf("    collective 0.5 to 0.8: N2 droop %.2f %%\n", 100.0 - lo);
    UT_ASSERT(lo > 97.5);
    /* a hot engine: the TOT topping loop takes fuel off and reports it */
    R.model = false;
    R.tot[0] = 950.0;
    step(10);
    UT_ASSERT(U(0, 0)->e.limiting);
    UT_ASSERT((C[0][0].io.sts[ECU_STS2][0][1] & BP_F_ECU_LIMIT) != 0u);
    {
        float before = C[0][0].io.coil;
        step(10);
        UT_ASSERT(C[0][0].io.coil < before);
    }
    R.tot[0] = 600.0;
    /* never below the flight-idle floor nor the running minimum */
    R.n2[0] = 115.0;
    step(400);
    UT_ASSERT(C[0][0].io.coil >= ECU_WF_MIN_RUN - 1e-6);
}

/** The torque the topping loop of a channel acts on (LLR-ECU-CTL-031), from its data. */
static double tq_ahead(const ecu_t *u)
{
    return (double)u->e.tq_f2 + ((2.0 * ((double)ECU_TQ_TAU - (double)ECU_DT)) + (double)ECU_TQ_LEAD_S) * (double)u->e.tq_dot;
}

/* @verifies HLR-ECU-023 LLR-ECU-CTL-020 LLR-ECU-CTL-030 LLR-ECU-CTL-031 */
static void t_torque_lead(void)
{
    const double rate = 40.0; /* %/s */
    unsigned seed = 12345u;
    double s_raw = 0.0, s_ahead = 0.0, m_ahead = 0.0, act_at = 0.0, off_at = 0.0;
    int k, n = 0;
    /* a steady torque 1 % under the limit: both stages on it, no rate, the loop does not act */
    rig(1);
    lanes(true);
    R.tq[0] = (double)ECU_AEO_TQ_MAX - 1.0;
    step(200);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_FLY);
    UT_NEAR(U(0, 0)->e.tq_f1, R.tq[0], 0.01);
    UT_NEAR(U(0, 0)->e.tq_f2, R.tq[0], 0.01);
    UT_NEAR(U(0, 0)->e.tq_dot, 0.0, 0.05);
    UT_ASSERT(!U(0, 0)->e.limiting);
    /* the first usable reading sets both stages: no rate from the start value */
    UT_NEAR(U(0, 1)->e.tq_f2, R.tq[0], 0.01);
    /* a rise of 40 %/s from 50 %: the rate is the rise, and the second stage with what the two
       stages are behind (twice the time constant less a frame, at that rate) is the reading */
    R.tq[0] = 50.0;
    step(200);
    for (k = 0; k < 80; k++) {
        R.tq[0] += rate * (double)ECU_DT;
        step(1);
    }
    UT_NEAR(U(0, 0)->e.tq_dot, rate, 0.2);
    UT_NEAR((double)U(0, 0)->e.tq_f2 + (2.0 * ((double)ECU_TQ_TAU - (double)ECU_DT) * (double)U(0, 0)->e.tq_dot), R.tq[0], 0.05);
    UT_ASSERT(!U(0, 0)->e.limiting);
    /* the rise goes on: the loop takes fuel off when the torque ECU_TQ_LEAD_S ahead reaches the
       limit, with the torque itself still that much under it */
    for (k = 0; k < 400 && !U(0, 0)->e.limiting; k++) {
        R.tq[0] += rate * (double)ECU_DT;
        step(1);
    }
    act_at = R.tq[0];
    UT_ASSERT(U(0, 0)->e.limiting);
    UT_NEAR(act_at, (double)ECU_AEO_TQ_MAX - ((double)ECU_TQ_LEAD_S * rate), 0.3);
    {
        float before = C[0][0].io.coil;
        R.tq[0] += rate * (double)ECU_DT;
        step(1);
        UT_ASSERT(C[0][0].io.coil < before);
    }
    /* the torque 5 % over the limit and steady: the loop acts; falling at 40 %/s it lets go when
       the torque ECU_TQ_LEAD_S ahead is back under the limit, the torque itself still above it:
       no fuel is taken off for a torque that is already coming back */
    R.tq[0] = (double)ECU_AEO_TQ_MAX + 5.0;
    step(200);
    UT_ASSERT(U(0, 0)->e.limiting);
    for (k = 0; k < 400 && U(0, 0)->e.limiting; k++) {
        R.tq[0] -= rate * (double)ECU_DT;
        step(1);
    }
    off_at = R.tq[0];
    UT_NEAR(off_at, (double)ECU_AEO_TQ_MAX + ((double)ECU_TQ_LEAD_S * rate), 0.3);
    /* torquemeter noise of 0.3 % 1 sigma, white, on a steady torque: the torque the loop acts on
       is right on average and no noisier than twice the reading */
    R.tq[0] = 60.0;
    step(200);
    for (k = 0; k < 4000; k++) {
        double g = 0.0;
        int i;
        for (i = 0; i < 12; i++) {
            seed = (seed * 1664525u) + 1013904223u;
            g += (double)(seed >> 8) / 16777216.0;
        }
        R.tq[0] = 60.0 + (0.3 * (g - 6.0));
        step(1);
        s_raw += (R.tq[0] - 60.0) * (R.tq[0] - 60.0);
        s_ahead += (tq_ahead(U(0, 0)) - 60.0) * (tq_ahead(U(0, 0)) - 60.0);
        m_ahead += tq_ahead(U(0, 0)) - 60.0;
        n++;
    }
    s_raw = sqrt(s_raw / n);
    s_ahead = sqrt(s_ahead / n);
    m_ahead /= n;
    if (!ut_listing()) {
        printf("    torque rising at %.0f %%/s: the loop acts at %.1f %% (limit %.0f %%), lets go at %.1f %% falling\n", rate,
               act_at, (double)ECU_AEO_TQ_MAX, off_at);
        printf("    torquemeter noise %.2f %% 1 sigma: the torque the loop acts on %.2f %% 1 sigma, mean error %+.3f %%\n",
               s_raw, s_ahead, m_ahead);
    }
    UT_ASSERT(s_raw > 0.25 && s_raw < 0.35);
    UT_ASSERT(s_ahead < 2.0 * s_raw);
    UT_ASSERT(fabs(m_ahead) < 0.02);
    /* no usable torque reading (both channels' torquemeters): no rate, and the stages start again
       on the first reading that is usable */
    R.tq[0] = 60.0;
    step(200);
    R.wire[0][0] = R.wire[0][1] = 1u << ECU_S_TQ;
    R.tq[0] = 70.0;
    step(10);
    UT_ASSERT(!U(0, 0)->use[ECU_S_TQ]);
    UT_ASSERT(!U(0, 0)->e.tq_init);
    UT_NEAR(U(0, 0)->e.tq_dot, 0.0, 0.0);
    R.wire[0][0] = R.wire[0][1] = 0u;
    for (k = 0; k < 2 * (int)ECU_SENS_OK_FRAMES && !U(0, 0)->use[ECU_S_TQ]; k++) {
        step(1);
    }
    UT_ASSERT(U(0, 0)->use[ECU_S_TQ] && U(0, 0)->e.tq_init);
    UT_NEAR(U(0, 0)->e.tq_f2, 70.0, 0.01);
    UT_NEAR(U(0, 0)->e.tq_dot, 0.0, 0.05);
}

/* @verifies HLR-ECU-012 HLR-ECU-013 HLR-ECU-014 HLR-ECU-018 LLR-ECU-SNS-001 LLR-ECU-SNS-002
   LLR-ECU-CHN-001 LLR-ECU-CHN-002 LLR-ECU-CTL-028 LLR-ECU-INP-003 LLR-ECU-OUT-001 LLR-ECU-OUT-002 */
static void t_changeover(void)
{
    double last_a, step_wf;
    int k;
    rig(1);
    lanes(true);
    R.model = true;
    R.fmv[0] = 0.47 + 0.36 * 0.5;
    R.load[0] = 0.03;
    step(600);
    UT_EQ(R.sel_ch[0], 0);
    UT_EQ(U(0, 1)->e.state, ECU_ENG_FLY); /* B tracks A */
    UT_NEAR(U(0, 1)->e.gov_int, U(0, 0)->e.gov_int, 0.01);
    /* A's N1 sensor lost: A takes B's reading and stays in control */
    R.wire[0][0] = 1u << ECU_S_N1;
    step(10);
    UT_ASSERT(ecu_fault_active(U(0, 0), ECU_FLT_SENS_N1));
    UT_ASSERT(!U(0, 0)->sens[ECU_S_N1].ok && U(0, 0)->use[ECU_S_N1]);
    UT_ASSERT(healthy(0, 0) && R.sel_ch[0] == 0);
    /* back after 100 ms of good readings */
    R.wire[0][0] = 0u;
    step((int)ECU_SENS_OK_FRAMES - 1);
    UT_ASSERT(!U(0, 0)->sens[ECU_S_N1].ok);
    step(1);
    UT_ASSERT(U(0, 0)->sens[ECU_S_N1].ok && !ecu_fault_active(U(0, 0), ECU_FLT_SENS_N1));
    /* A's coil open: the current disagrees, A is not healthy, B takes control without a step */
    last_a = C[0][0].io.coil;
    R.coil_open[0][0] = true;
    for (k = 0; k < 20 && R.sel_ch[0] == 0; k++) {
        step(1);
    }
    UT_EQ(R.sel_ch[0], 1);
    UT_ASSERT(k <= (int)ECU_DRIVE_FRAMES + 3);
    UT_ASSERT(ecu_fault_active(U(0, 0), ECU_FLT_DRIVE) && U(0, 0)->drive_fail);
    step(1);
    UT_ASSERT(drives(0, 1));
    UT_ASSERT(ecu_fault_active(U(0, 1), ECU_FLT_CHANGEOVER));
    step_wf = fabs((double)C[0][1].io.coil - last_a);
    if (!ut_listing()) printf("    change-over: fuel step %.4f, N2 %.2f %%\n", step_wf, R.n2[0]);
    UT_ASSERT(step_wf < 0.02);
    UT_EQ(U(0, 1)->e.state, ECU_ENG_FLY);
    /* no automatic return; B's caution discrete after 200 ms of A not healthy */
    R.coil_open[0][0] = false;
    step((int)ECU_CAUTION_FRAMES);
    UT_EQ(R.sel_ch[0], 1);
    UT_ASSERT((C[0][1].io.dout & ECU_DOUT_CAUTION) != 0u);
    UT_ASSERT(ecu_fault_active(U(0, 1), ECU_FLT_PARTNER));
    UT_ASSERT((U(0, 1)->faults & ECU_FW_PARTNER) != 0u);
    for (k = 0; k < 200; k++) step(1);
    UT_NEAR(R.n2[0], 100.0, 0.5);
    /* the cross-channel link cut: no tracking, no fallback, reported */
    R.xch = false;
    step((int)ECU_XCH_STALE_FRAMES + 1);
    UT_ASSERT(ecu_fault_active(U(0, 1), ECU_FLT_XCH) && !U(0, 1)->xch_ok);
}

/* @verifies HLR-ECU-010 HLR-ECU-011 HLR-ECU-019 LLR-ECU-CTL-009 LLR-ECU-CTL-010
   LLR-ECU-CTL-011 LLR-ECU-CTL-013 LLR-ECU-CTL-014 LLR-ECU-CTL-016 LLR-ECU-CTL-025 */
static void t_oei(void)
{
    rig(2);
    lanes(true);
    step(200);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_FLY);
    UT_EQ(U(1, 0)->e.state, ECU_ENG_FLY);
    UT_ASSERT(U(0, 0)->xeng_ok && U(1, 0)->xeng_ok);
    /* engine 2 flames out in flight: it relights; engine 1 takes the OEI ratings */
    R.n1[1] = 30.0;
    R.tq[1] = 5.0;
    step((int)ECU_FAIL_FRAMES + 3);
    UT_EQ(U(1, 0)->e.state, ECU_ENG_RELIGHT);
    UT_EQ(U(1, 0)->e.relights, 1u);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_OEI);
    step(4);
    UT_ASSERT((((unsigned)C[0][0].io.sts[ECU_STS1][0][2] << 8) & ECU_SW_OEI) != 0u);
    /* the torque margin of status 2 is the margin of this engine to its active limit, as it is:
       in OEI at 20 % torque 108 %, more than the 100 % sent by an engine that delivers no power
       (the lanes' own figure for P0 stops at 100 there, LLR-FCS-ENG-027; the unit's does not) */
    {
        float w[BP_CAN_FIELDS_MAX];
        R.tq[0] = 20.0;
        step((int)ECU_STS2_FRAMES + 1);
        UT_EQ(U(0, 0)->e.state, ECU_ENG_OEI);
        bus_can_unpack((azos_u8)BC_ECU_STS2, C[0][0].io.sts[ECU_STS2][0], w);
        UT_NEAR(w[2], ECU_OEI_TQ_MAX - 20.0f, 0.02);
        bus_can_unpack((azos_u8)BC_ECU_STS2, C[1][0].io.sts[ECU_STS2][0], w);
        UT_NEAR(w[2], ECU_TQ_MARGIN_NONE, 0.02); /* the engine relighting: no power */
        R.tq[0] = 50.0;
    }
    /* the relight succeeds: both deliver again and share. The governor of the relit engine starts
       from the relight fuel: the fuel does not step, and its integrator is what that takes (the
       fuel less the anticipation), not 0 (LLR-ECU-CTL-016, LLR-ECU-CTL-018) */
    {
        float wf_relight = 0.0f;
        float gov_int;
        int k;
        R.n1[1] = 88.0;
        R.tq[1] = 48.0;
        for (k = 0; k < 4 && U(1, 0)->e.state == ECU_ENG_RELIGHT; k++) {
            wf_relight = C[1][0].io.coil;
            step(1);
        }
        UT_EQ(U(1, 0)->e.state, ECU_ENG_FLY);
        UT_ASSERT(wf_relight > 0.0f);
        UT_ASSERT(fabs((double)C[1][0].io.coil - (double)wf_relight) <= (double)(ECU_WF_ACC * ECU_DT) + 1e-6);
        gov_int = wf_relight - (ECU_WF_FF0 + (ECU_WF_FF1 * 0.5f));
        if (gov_int < -ECU_GOV_INT_MAX) gov_int = -ECU_GOV_INT_MAX;
        UT_ASSERT(fabs((double)gov_int) > 0.05);
        UT_NEAR(U(1, 0)->e.gov_int, gov_int, 0.02);
        step(3);
    }
    UT_EQ(U(1, 0)->e.state, ECU_ENG_FLY);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_FLY);
    /* the overspeed trip never shuts down the last engine delivering power */
    R.xeng = false;
    step((int)ECU_XENG_STALE_FRAMES + 1);
    UT_ASSERT(ecu_fault_active(U(0, 0), ECU_FLT_XENG));
    R.n2[0] = 125.0;
    step(10);
    UT_ASSERT(!U(0, 0)->e.osp_trip);
    R.n2[0] = 100.0;
    /* OEI by droop without the cross-engine link */
    R.tq[0] = 85.0;
    R.n2[0] = 96.0;
    step((int)ECU_OEI_DROOP_FRAMES - 1);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_FLY);
    step(2);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_OEI);
    R.n2[0] = 99.5;
    R.tq[0] = 70.0;
    step(2);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_FLY);
    /* on the ground the overspeed trips, latched until the switch is set to OFF */
    R.xeng = true;
    R.wow = true;
    lanes(false);
    step((int)ECU_LANES_LOST_FRAMES + (int)ECU_WOW_FRAMES + 2);
    UT_ASSERT(U(0, 0)->ground);
    R.n2[0] = 125.0;
    step((int)ECU_N2_TRIP_FRAMES + 1);
    UT_ASSERT(U(0, 0)->e.osp_trip && U(0, 0)->e.state == ECU_ENG_FAILED);
    UT_ASSERT(ecu_fault_active(U(0, 0), ECU_FLT_OVERSPEED));
    UT_EQ(C[0][0].io.coil, 0.0f);
    R.n2[0] = 100.0;
    R.sw[0] = ECU_SW_OFF;
    step((int)ECU_SW_FRAMES + 1);
    UT_ASSERT(!U(0, 0)->e.osp_trip && U(0, 0)->e.state == ECU_ENG_OFF);
    /* OEI training: engine 1 to flight idle, engine 2 in OEI with the AEO limits */
    rig(2);
    lanes(true);
    step((int)ECU_LANES_BACK_FRAMES + 2);
    R.sel[0] = R.sel[1] = R.sel[2] = 1u;
    step(4);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_IDLE);
    UT_EQ(U(1, 0)->e.state, ECU_ENG_OEI);
    step(4);
    UT_EQ((((unsigned)C[1][0].io.sts[ECU_STS1][0][2] << 8) & ECU_SW_OEI), 0u); /* no OEI ratings */
    R.tq[1] = 100.0;
    step(10);
    UT_ASSERT(U(1, 0)->e.limiting); /* the AEO torque limit holds */
    R.sel[0] = R.sel[1] = R.sel[2] = 0u;
    R.tq[1] = 50.0;
    step(4);
    UT_EQ(U(0, 0)->e.state, ECU_ENG_FLY);
}

/* @verifies HLR-ECU-015 LLR-ECU-FLT-001 LLR-ECU-FLT-002 LLR-ECU-FLT-003 LLR-ECU-FLT-004 LLR-ECU-FLT-005 */
static void t_fault_log(void)
{
    ecu_t *u;
    unsigned i;
    rig(1);
    u = U(0, 0);
    step(3);
    ecu_fault(u, ECU_FLT_XENG, true, 7u, "f", 42u, 1234u);
    ecu_fault(u, ECU_FLT_XENG, true, 7u, "f", 42u, 1234u); /* still active: one record */
    UT_EQ(u->log_count, 1u);
    UT_EQ(u->log[0].code, ECU_FLT_XENG);
    UT_EQ(u->log[0].severity, ecu_fault_severity(ECU_FLT_XENG));
    UT_EQ(u->log[0].file, 7u);
    UT_EQ(u->log[0].line, 42u);
    UT_EQ(u->log[0].detail, 1234u);
    UT_EQ(u->log[0].time_ms, 3u * ECU_FRAME_MS);
    UT_EQ(u->log[0].source, u->e.state);
    UT_ASSERT(strcmp(u->log[0].func, "f") == 0);
    UT_ASSERT(ecu_fault_active(u, ECU_FLT_XENG));
    ecu_fault(u, ECU_FLT_XENG, false, 7u, "f", 42u, 0u);
    UT_ASSERT(!ecu_fault_active(u, ECU_FLT_XENG));
    ecu_fault(u, ECU_FLT_XENG, true, 7u, "f", 43u, 0u); /* a new occurrence */
    UT_EQ(u->log_count, 2u);
    for (i = 0; i < 2u * ECU_LOG_N; i++) {
        ecu_fault(u, ECU_FLT_SUP_E2E, true, 7u, "f", (azos_u16)i, i);
        ecu_fault(u, ECU_FLT_SUP_E2E, false, 7u, "f", (azos_u16)i, i);
    }
    UT_EQ(u->log[(u->log_head + ECU_LOG_N - 1u) % ECU_LOG_N].detail, 2u * ECU_LOG_N - 1u); /* the ring */
    ecu_fault(u, (azos_u16)ECU_FAULT_CODES, true, 7u, "f", 1u, 0u); /* no such code: nothing */
    UT_ASSERT(!ecu_fault_active(u, (azos_u16)ECU_FAULT_CODES));
    UT_EQ(ecu_fault_severity(0x7FFFu), ECU_AZOS_SEV_FATAL);
    UT_ASSERT(strcmp(ecu_fault_text(0x7FFFu), "") == 0);
    UT_ASSERT(strlen(ecu_fault_text(ECU_FLT_LANES_LOST)) > 10u);
}

/** Engine 1 at ground idle on the ground, the lever down, the lanes silent, the channels in RUN;
    then `before` frames short of the moment the reversion test begins. */
static void rig_idle(int valve, int before)
{
    rig(1);
    R.n1[0] = 70.0;
    R.n2[0] = 65.0;
    R.tq[0] = 5.0;
    R.sw[0] = ECU_SW_IDLE;
    R.wow = true;
    R.lever = 0.0;
    R.fmv[0] = 0.30;
    step((int)ECU_PBIT_FRAMES + 2);
    R.valve = valve;
    UT_EQ(U(0, 0)->e.state, ECU_ENG_IDLE);
    UT_ASSERT(U(0, 0)->rev.due && !U(0, 0)->rev.passed);
    while ((int)U(0, 0)->e.timer < (int)ECU_REV_WAIT_FRAMES - before) step(1);
    if (before > 0) {
        UT_EQ(U(0, 0)->rev.phase, ECU_REV_WAIT);
        UT_ASSERT(drives(0, 0));
    }
}

static const ecu_fault_rec_t *last_rec(int e, int c)
{
    const ecu_t *u = U(e, c);
    return &u->log[(u->log_head + ECU_LOG_N - 1u) % ECU_LOG_N];
}

/* @verifies HLR-ECU-017 HLR-ECU-018 HLR-ECU-021 LLR-ECU-REV-001 LLR-ECU-REV-002 LLR-ECU-REV-003
   LLR-ECU-REV-004 LLR-ECU-REV-005 LLR-ECU-REV-006 LLR-ECU-REV-007 LLR-ECU-REV-008 LLR-ECU-OUT-002 */
static void t_reversion(void)
{
    float wf;
    int k;
    /* the test: 10 s after ground idle, 3 s without coil current, the valve back, passed */
    rig_idle(1, 2);
    step(1);
    UT_ASSERT(drives(0, 0) && (C[0][0].io.dout & ECU_DOUT_TEST) == 0u);
    step(1);
    UT_EQ(U(0, 0)->rev.phase, ECU_REV_OPEN);
    UT_ASSERT(!drives(0, 0) && (C[0][0].io.dout & ECU_DOUT_TEST) != 0u);
    UT_ASSERT(healthy(0, 0) && (C[0][0].io.dout & ECU_DOUT_VALVE) != 0u); /* still in control, the shut-off valve open */
    UT_ASSERT((C[0][1].io.dout & (ECU_DOUT_DRIVE | ECU_DOUT_TEST)) == 0u && R.sel_ch[0] == 0); /* no change-over */
    R.fmv[0] = 0.32; /* the metering unit's own governor moves the valve */
    R.n1[0] = 68.5;
    step((int)ECU_REV_OPEN_FRAMES - 2);
    UT_EQ(U(0, 0)->rev.phase, ECU_REV_OPEN);
    UT_ASSERT(!drives(0, 0) && !U(0, 0)->drive_fail);
    wf = (float)R.fmv[0];
    step(2);
    UT_ASSERT(drives(0, 0)); /* driving again, from what is metered: no step */
    UT_NEAR(C[0][0].io.coil, wf, 0.01);
    step(2);
    UT_EQ(U(0, 0)->rev.phase, ECU_REV_WAIT);
    UT_ASSERT(U(0, 0)->rev.passed && !U(0, 0)->rev.failed && !U(0, 0)->rev.due);
    UT_NEAR(U(0, 0)->rev.dip, 1.5, 0.01);
    UT_EQ(last_rec(0, 0)->code, ECU_FLT_REV_PASS);
    UT_EQ(last_rec(0, 0)->detail, 150u);
    UT_ASSERT((C[0][0].io.dout & (ECU_DOUT_TEST | ECU_DOUT_CAUTION)) == 0u);
    UT_ASSERT(U(0, 1)->rev.passed && !U(0, 1)->rev.due); /* the standby holds the same state */
    step((int)ECU_REV_WAIT_FRAMES + (int)ECU_REV_OPEN_FRAMES);
    UT_ASSERT(drives(0, 0) && U(0, 0)->log_count == 1u); /* once per start */

    /* each condition lost with the coil current removed: back in the same frame, the test still due */
    for (k = 0; k < 4; k++) {
        static const azos_u8 why[4] = { ECU_REV_WHY_LEVER, ECU_REV_WHY_WOW, ECU_REV_WHY_SWITCH, ECU_REV_WHY_FAULT };
        int n = 0;
        rig_idle(1, 0);
        step(100);
        UT_EQ(U(0, 0)->rev.phase, ECU_REV_OPEN);
        if (k == 0) R.lever = 0.08;
        if (k == 1) R.wow = false;
        if (k == 2) R.sw[0] = ECU_SW_FLY;
        if (k == 3) R.xch = false; /* the cross-channel link is cut */
        while (U(0, 0)->rev.phase == ECU_REV_OPEN && n < 200) {
            step(1);
            n++;
        }
        UT_ASSERT(n <= (int)ECU_SW_FRAMES + 2); /* the debounce of the input, no more */
        UT_ASSERT(drives(0, 0) && (C[0][0].io.dout & ECU_DOUT_TEST) == 0u);
        UT_ASSERT(U(0, 0)->rev.due && !U(0, 0)->rev.passed && !U(0, 0)->rev.failed);
        UT_ASSERT(ecu_fault_active(U(0, 0), ECU_FLT_REV_ABORT));
        UT_EQ(last_rec(0, 0)->code, ECU_FLT_REV_ABORT);
        UT_EQ(last_rec(0, 0)->detail, why[k]);
        if (k == 0) {
            /* the lever down again: the test begins 10 s after the abort, and passes */
            R.lever = 0.0;
            step((int)ECU_REV_WAIT_FRAMES - 5);
            UT_EQ(U(0, 0)->rev.phase, ECU_REV_WAIT);
            step((int)ECU_REV_OPEN_FRAMES + 20);
            UT_ASSERT(U(0, 0)->rev.passed);
        }
        if (k == 2) {
            /* FLY on the ground without the test: counted once, in both channels */
            step(400);
            UT_EQ(U(0, 0)->e.state, ECU_ENG_FLY);
            UT_EQ(U(0, 0)->rev.skipped, 1u);
            UT_EQ(U(0, 1)->rev.skipped, 1u);
            UT_ASSERT(ecu_fault_active(U(0, 0), ECU_FLT_REV_SKIP));
            UT_ASSERT((C[0][0].io.dout & ECU_DOUT_CAUTION) == 0u);
        }
    }

    /* not on the ground, or the lever up: it never begins */
    rig_idle(1, 40);
    R.wow = false;
    step((int)ECU_REV_WAIT_FRAMES + 50);
    UT_ASSERT(drives(0, 0) && U(0, 0)->rev.phase == ECU_REV_WAIT && U(0, 0)->log_count == 0u);
    rig_idle(1, 40);
    R.lever = 0.06;
    step((int)ECU_REV_WAIT_FRAMES + 50);
    UT_ASSERT(drives(0, 0) && U(0, 0)->rev.phase == ECU_REV_WAIT && U(0, 0)->log_count == 0u);

    /* N1 at the floor: the coil current is back in that frame, and the test has failed */
    rig_idle(1, 0);
    step(50);
    UT_ASSERT(!drives(0, 0));
    R.n1[0] = ECU_REV_N1_FLOOR - 0.5;
    step(1);
    UT_ASSERT(drives(0, 0) && U(0, 0)->rev.failed && !U(0, 0)->rev.passed && !U(0, 0)->rev.due);
    UT_EQ(last_rec(0, 0)->code, ECU_FLT_REV_TEST);
    UT_EQ(last_rec(0, 0)->detail, ECU_REV_WHY_N1);
    UT_EQ(last_rec(0, 0)->severity, ECU_AZOS_SEV_CAUTION);
    R.n1[0] = 70.0;
    step(2);
    UT_ASSERT((C[0][0].io.dout & ECU_DOUT_CAUTION) != 0u && (C[0][1].io.dout & ECU_DOUT_CAUTION) != 0u);
    UT_ASSERT(U(0, 1)->rev.failed);
    step((int)ECU_REV_WAIT_FRAMES + 50);
    UT_ASSERT(drives(0, 0) && U(0, 0)->rev.phase == ECU_REV_WAIT); /* not tried again in this start */

    /* the valve (the lamp line) never reports the reversion: failed after 0.5 s */
    rig_idle(2, 0);
    step((int)ECU_REV_SW_FRAMES - 1);
    UT_ASSERT(!drives(0, 0));
    step(3);
    UT_ASSERT(drives(0, 0) && U(0, 0)->rev.failed);
    UT_EQ(last_rec(0, 0)->detail, ECU_REV_WHY_NO_REV);

    /* the valve does not come back: failed 0.5 s after the channel drives again */
    rig_idle(3, 0);
    step((int)ECU_REV_OPEN_FRAMES + 5);
    UT_EQ(U(0, 0)->rev.phase, ECU_REV_CLOSE);
    UT_ASSERT(drives(0, 0) && (C[0][0].io.dout & ECU_DOUT_TEST) != 0u && !U(0, 0)->rev.failed);
    step((int)ECU_REV_SW_FRAMES);
    UT_ASSERT(U(0, 0)->rev.failed && (C[0][0].io.dout & ECU_DOUT_TEST) == 0u);
    UT_EQ(last_rec(0, 0)->detail, ECU_REV_WHY_NO_BACK);
}

static bool includes_ok(const char *name, const char *const *allowed, int n_allowed, int *lines)
{
    static const char *const roots[] = { "", "../", "../../" };
    char path[160], line[400];
    FILE *f = NULL;
    bool ok = true;
    unsigned r;
    int i;
    for (r = 0; r < sizeof(roots) / sizeof(roots[0]) && f == NULL; r++) {
        snprintf(path, sizeof(path), "%sapps/ecu/%s", roots[r], name);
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

/* @verifies HLR-ECU-001 */
static void t_independent(void)
{
    static const char *const allowed[] = { "<stddef.h>", "\"azos/azos_types.h\"", "\"ecu.h\"", "\"ecu_link.h\"",
                                           "\"ecu_params.h\"", "\"ecu_faults.h\"" };
    static const char *const files[] = { "ecu.c", "ecu_ctl.c", "ecu_rev.c", "ecu.h", "ecu_link.c", "ecu_link.h",
                                         "ecu_params.h", "ecu_faults.h" };
    unsigned i;
    int lines = 0, own = 0;
    for (i = 0; i < sizeof(files) / sizeof(files[0]); i++) {
        int before = lines;
        UT_ASSERT(includes_ok(files[i], allowed, (int)(sizeof(allowed) / sizeof(allowed[0])), &lines));
        if (strstr(files[i], "_params") == NULL && strstr(files[i], "_faults") == NULL) own += lines - before;
    }
    if (!ut_listing()) {
        printf("    engine control unit: %d lines of its own in 6 files (generated headers not counted)\n", own);
    }
    UT_ASSERT(own > 1000 && own < 3000);
}

void suite_ecu(void);

void suite_ecu(void)
{
    static const ut_case_t cases[] = {
        { "ECU bus: identifiers, data IDs and payloads agree with the lanes' encoder", t_bus },
        { "ECU links: cross-channel and cross-engine frames, every bit error refused", t_links },
        { "ECU self-test: 100 ms, no output and no engine control before RUN, control resumed", t_self_test },
        { "ECU engine switch: 100 ms debounce, both contacts hold the last position, ground", t_switch },
        { "ECU supervision: acceptance, median, mean, flags, OEI training only when all agree", t_supervision },
        { "ECU lanes lost: references held 100 ms, governing alone on its lever, back after 500 ms", t_lanes_lost },
        { "ECU start: crank, light-off, acceleration, idle, aborts, shutdown", t_start },
        { "ECU governing: N2 held through a load change and a collective pull, topping, minimum", t_governing },
        { "ECU torque topping: filtered torque and rate, anticipation both ways, torquemeter noise", t_torque_lead },
        { "ECU channels: sensor fallback, coil fault, change-over without a step, caution discrete", t_changeover },
        { "ECU OEI: cross-engine link, by droop without it, overspeed never the last engine, training", t_oei },
        { "ECU fault records: eight fields, once per occurrence, ring", t_fault_log },
        { "ECU reversion test: ground idle only, 3 s, restored at once, pass, aborts, failures", t_reversion },
        { "ECU source: no include outside the unit, size", t_independent },
    };
    (void)ut_run("Engine control units", cases, UT_COUNT(cases));
}
