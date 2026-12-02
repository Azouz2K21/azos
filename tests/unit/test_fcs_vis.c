/**
 * @file test_fcs_vis.c
 * @brief Unit tests of the sensed obstacles in the lanes (apps/fcs/src/fcs_vis.c): the checks of
 *        the reports on a lane's link, the lane message of CCDL channel 2 and the vote, the
 *        persistence and plausibility of a sensed obstacle, the evidence asked of a first
 *        sighting much nearer than expected, the kept obstacles (grow only, never
 *        removed by a failure, forgotten far behind), OBSTACLE AHEAD, VISION FAIL and the
 *        telemetry. The reports are built and serialised as the vision computer does (vis_icd.c).
 */
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "fcs_ccdl.h"
#include "fcs_guid_params.h"
#include "fcs_internal.h"
#include "fcs_ser.h"
#include "fcs_vis.h"
#include "geo_ut.h"
#include "vis_icd.h"
#include "ut.h"

void suite_fcs_vis(void);

/* ---- Helpers --------------------------------------------------------------------------------- */

static fcs_vis_t g_v;
static fcs_vis_nav_t g_nav;
static hal_vis_report_t g_rep;
static azos_u8 g_buf[HAL_VIS_RPT_HDR_BYTES + HAL_VIS_OBST_MAX * HAL_VIS_RPT_REC_BYTES + HAL_VIS_RPT_CRC_BYTES];
static azos_u16 g_len;
static azos_u32 g_frames;   /* frames the HAL has received */
static azos_u32 g_count;    /* message counter of the unit */
static azos_u32 g_pic;      /* frame counter of the pictures */
static azos_u32 g_t_ms;     /* their exposure */

/** A clean state, the aircraft at the reference point, 100 m up over ground at 0 m, still. */
static void reset(void)
{
    fcs_vis_init(&g_v);
    memset(&g_nav, 0, sizeof(g_nav));
    g_nav.pos = ut_ref();
    g_nav.pos_ok = true;
    g_nav.alt = 100.0f;
    g_nav.alt_ok = true;
    g_nav.gnd = 0.0f;
    g_nav.gnd_ok = true;
    memset(&g_rep, 0, sizeof(g_rep));
    g_len = 0u;
    g_frames = 0u;
    g_count = 0u;
    g_pic = 0u;
    g_t_ms = 10000u;
}

/** The aircraft north and east of the reference point (m), at alt (m), with a ground velocity. */
static void nav_at(float n, float e, float alt, float vn, float ve)
{
    g_nav.pos = ut_geo(n, e);
    g_nav.alt = alt;
    g_nav.vn = vn;
    g_nav.ve = ve;
}

/** Start a report of a new picture (dt_ms after the last) with these status bits. */
static void rep_begin(uint8_t status, uint32_t dt_ms)
{
    memset(&g_rep, 0, sizeof(g_rep));
    g_pic++;
    g_t_ms += dt_ms;
    g_rep.version = (azos_u8)HAL_VIS_RPT_VERSION;
    g_rep.status = status;
    g_rep.seq = g_pic;
    g_rep.t_ms = g_t_ms;
    g_rep.age_ms = 150u;
}

/** Add a box north and east of the reference point (m), top above mean sea level. */
static void rep_box(uint8_t id, float n, float e, float hl, float hw, float hdg, float top, uint8_t flags)
{
    hal_vis_obst_t *o = &g_rep.obst[g_rep.n];
    o->id = id;
    o->conf = 80u;
    o->flags = flags;
    o->age = 1u;
    o->pos = ut_geo(n, e);
    o->half_len = hl;
    o->half_wid = hw;
    o->hdg_deg = hdg;
    o->top = top;
    g_rep.n++;
}

/** The unit sends the report (a new message counter) and the lane's HAL receives it. */
static void rep_send(void)
{
    g_count++;
    g_rep.count = g_count;
    g_rep.crc = vis_icd_crc(&g_rep);
    g_len = vis_icd_encode(&g_rep, g_buf, (azos_u16)sizeof(g_buf));
    UT_ASSERT(g_len > 0u);
    g_frames++;
}

/** One FMS step of lane A alone (no other lane heard): link, step, alert, offer. */
static void step(void)
{
    fcs_vis_msg_t m;
    fcs_vis_link(&g_v, g_len > 0u, g_buf, g_len, g_frames);
    fcs_vis_step(&g_v, 0u, &g_nav);
    fcs_vis_alert(&g_v, false, 0u);
    fcs_vis_offer(&g_v, 0u, (azos_u8)LS_OPERATE, &m);
}

static void steps(int n)
{
    int i;
    for (i = 0; i < n; i++) step();
}

/** A picture every 100 ms (4 steps) with one block; the report is sent at its first step. */
static void picture(uint8_t id, float n, float e, float hl, float hw, float top)
{
    rep_begin((uint8_t)(HAL_VIS_ST_VALID | HAL_VIS_ST_CAM_L | HAL_VIS_ST_CAM_R), 100u);
    rep_box(id, n, e, hl, hw, 0.0f, top, 0u);
    rep_send();
    steps(4);
}

static bool flt(fcs_vis_flt_t f)
{
    return (g_v.flt.active & (1u << f)) != 0u;
}

/** North and east (m) of a kept obstacle's centre. */
static void box_ne(const fcs_vis_box_t *b, double *n, double *e)
{
    ut_local(b->pos, n, e);
}

/* ---- Link checks ------------------------------------------------------------------------------ */

/* @verifies HLR-FCS-300 LLR-FCS-FVS-004 LLR-FCS-FVS-005 LLR-FCS-FVS-006 LLR-FCS-FVS-007 LLR-FCS-FVS-002 LLR-FCS-FVS-003 */
static void t_fvs_link(void)
{
    reset();
    steps(40);
    UT_ASSERT(!g_v.heard);
    UT_EQ(g_v.flt.active, 0u); /* nothing heard: no fault */
    rep_begin((uint8_t)HAL_VIS_ST_VALID, 100u);
    rep_send();
    step();
    UT_ASSERT(g_v.heard);
    UT_EQ(g_v.own_age, 0u);
    UT_EQ(g_v.own.count, g_count);
    /* the same message again (the HAL's frame count moves on): counter not ahead */
    g_frames++;
    step();
    UT_ASSERT(flt(FVS_FLT_REPORT));
    UT_EQ(g_v.flt.detail[FVS_FLT_REPORT], FVS_REF_COUNTER);
    UT_EQ(g_v.own_age, 1u);
    /* pictures too old: refused when the report says valid, taken when not (no obstacle is used) */
    rep_begin(0u, 100u);
    g_rep.age_ms = (azos_u16)AZOS_U16_MAX;
    rep_send();
    step();
    UT_EQ(g_v.own.count, g_count);
    rep_begin((uint8_t)HAL_VIS_ST_VALID, 100u);
    g_rep.age_ms = (azos_u16)(FVS_AGE_MAX_MS + 1u);
    rep_send();
    step();
    UT_EQ(g_v.flt.detail[FVS_FLT_REPORT], FVS_REF_AGE);
    UT_ASSERT(g_v.own.count != g_count);
    /* a byte changed on the way: the decoder's result */
    rep_begin((uint8_t)HAL_VIS_ST_VALID, 100u);
    rep_send();
    g_buf[1] ^= 0x10u; /* the status byte */
    step();
    UT_EQ(g_v.flt.detail[FVS_FLT_REPORT], VIS_ICD_E_CRC);
    /* no frame from the HAL: refused as too long */
    g_frames++;
    fcs_vis_link(&g_v, false, NULL, 0u, g_frames);
    UT_EQ(g_v.flt.detail[FVS_FLT_REPORT], FVS_REF_BIG);
    /* the refusal is held FVS_HOLD_MS, then clears */
    steps((int)FMS_STEPS(FVS_HOLD_MS));
    UT_ASSERT(!flt(FVS_FLT_REPORT));
    /* nothing accepted for FVS_LINK_MS since the last: link fault; a good report clears it */
    UT_ASSERT(flt(FVS_FLT_LINK));
    rep_begin((uint8_t)HAL_VIS_ST_VALID, 100u);
    rep_send();
    step();
    UT_ASSERT(!flt(FVS_FLT_LINK));
    steps((int)FMS_STEPS(FVS_LINK_MS) - 2);
    UT_ASSERT(!flt(FVS_FLT_LINK));
    steps(2);
    UT_ASSERT(flt(FVS_FLT_LINK));
}

/* ---- Lane message, vote ----------------------------------------------------------------------- */

/* @verifies HLR-FCS-301 LLR-FCS-FVS-008 LLR-FCS-FVS-009 LLR-FCS-FVS-010 LLR-FCS-FVS-011 */
static void t_fvs_codec(void)
{
    static fcs_vis_msg_t m, d;
    static azos_u8 b[FVS_MSG_BYTES];
    fcs_wr_t w;
    memset(&m, 0, sizeof(m));
    m.lane = 1u;
    m.state = (azos_u8)LS_OPERATE;
    m.seq = 77u;
    m.offered = 1u;
    m.count = 0xA1B2C3D4u;
    m.pic = 12345u;
    m.t_ms = 999u;
    m.status = 0x0Fu;
    m.n = 2u;
    m.obst[0].id = 9u;
    m.obst[0].pos = ut_geo(100.0, 200.0);
    m.obst[0].half_len = 12.5f;
    m.obst[0].top = 321.0f;
    m.obst[1].id = 10u;
    m.obst[1].flags = (azos_u8)HAL_VIS_OF_OPEN;
    m.obst[1].hdg_deg = 45.0f;
    m.set_crc = 0xDEADBEEFu;
    UT_EQ(fcs_vis_msg_encode(&m, b), FVS_MSG_BYTES);
    UT_EQ(FVS_MSG_BYTES, 255);
    UT_EQ(b[0], FCS_CCDL_VERSION);
    UT_EQ(b[1], FVS_MSG_TYPE);
    UT_EQ(b[8], 1u);      /* offered, after the 8-byte header */
    UT_EQ(b[9], 0xD4u);   /* counter, little-endian */
    UT_EQ(b[12], 0xA1u);
    memset(&d, 0, sizeof(d));
    UT_EQ(fcs_vis_msg_decode(b, (azos_u16)FVS_MSG_BYTES, 1u, &d), FCS_CCDL_OK);
    UT_ASSERT(memcmp(&d, &m, sizeof(m)) == 0);
    UT_EQ(fcs_vis_msg_decode(b, (azos_u16)(FVS_MSG_BYTES - 1u), 1u, &d), FCS_CCDL_E_LENGTH);
    UT_EQ(fcs_vis_msg_decode(NULL, (azos_u16)FVS_MSG_BYTES, 1u, &d), FCS_CCDL_E_LENGTH);
    UT_EQ(fcs_vis_msg_decode(b, (azos_u16)FVS_MSG_BYTES, 2u, &d), FCS_CCDL_E_LANE);
    b[20] ^= 1u;
    UT_EQ(fcs_vis_msg_decode(b, (azos_u16)FVS_MSG_BYTES, 1u, &d), FCS_CCDL_E_CRC);
    b[20] ^= 1u;
    /* another version or type, with a good CRC */
    b[0] = (azos_u8)(FCS_CCDL_VERSION + 1u);
    fcs_wr_init(&w, b, (azos_u16)FVS_MSG_BYTES);
    w.n = (azos_u16)(FVS_MSG_BYTES - 4u);
    fcs_wr_crc(&w);
    UT_EQ(fcs_vis_msg_decode(b, (azos_u16)FVS_MSG_BYTES, 1u, &d), FCS_CCDL_E_VERSION);
    b[0] = (azos_u8)FCS_CCDL_VERSION;
    b[1] = (azos_u8)(FVS_MSG_TYPE + 1u);
    w.n = (azos_u16)(FVS_MSG_BYTES - 4u);
    fcs_wr_crc(&w);
    UT_EQ(fcs_vis_msg_decode(b, (azos_u16)FVS_MSG_BYTES, 1u, &d), FCS_CCDL_E_TYPE);
    /* a count above the most: no report offered */
    m.n = (azos_u8)(HAL_VIS_OBST_MAX + 1u);
    (void)fcs_vis_msg_encode(&m, b);
    UT_EQ(fcs_vis_msg_decode(b, (azos_u16)FVS_MSG_BYTES, 1u, &d), FCS_CCDL_OK);
    UT_EQ(d.offered, 0u);
    UT_EQ(d.n, 0u);
}

/** A message of lane l offering the report of counter count, with status and one obstacle at east. */
static fcs_vis_msg_t peer_msg(uint8_t l, uint32_t seq, uint32_t count, float e)
{
    fcs_vis_msg_t m;
    memset(&m, 0, sizeof(m));
    m.lane = l;
    m.state = (azos_u8)LS_OPERATE;
    m.seq = seq;
    m.offered = 1u;
    m.count = count;
    m.pic = count;
    m.t_ms = 1000u + count * 100u;
    m.status = (azos_u8)HAL_VIS_ST_VALID;
    m.n = 1u;
    m.obst[0].id = 3u;
    m.obst[0].conf = 80u;
    m.obst[0].pos = ut_geo(0.0, e);
    m.obst[0].half_len = 10.0f;
    m.obst[0].half_wid = 10.0f;
    m.obst[0].top = 150.0f;
    m.set_crc = 0u;
    return m;
}

/* @verifies HLR-FCS-301 LLR-FCS-FVS-012 LLR-FCS-FVS-013 LLR-FCS-FVS-014 LLR-FCS-FVS-015 LLR-FCS-FVS-016 LLR-FCS-FVS-031 */
static void t_fvs_vote(void)
{
    fcs_vis_msg_t own, b, c;
    int k;
    reset();
    /* lane A's own report (counter 1, obstacle 300 m east) is outvoted by B and C (counter 1, 310 m) */
    rep_begin((uint8_t)HAL_VIS_ST_VALID, 100u);
    rep_box(3u, 0.0f, 300.0f, 10.0f, 10.0f, 0.0f, 150.0f, 0u);
    rep_send();
    fcs_vis_link(&g_v, true, g_buf, g_len, g_frames);
    fcs_vis_offer(&g_v, 0u, (azos_u8)LS_OPERATE, &own);
    UT_EQ(own.offered, 1u);
    UT_EQ(own.count, 1u);
    UT_EQ(own.seq, 1u);
    b = peer_msg(1u, 5u, 1u, 310.0f);
    c = peer_msg(2u, 8u, 1u, 310.0f);
    UT_ASSERT(fcs_vis_peer(&g_v, 1u, &b));
    UT_ASSERT(fcs_vis_peer(&g_v, 2u, &c));
    fcs_vis_link(&g_v, true, g_buf, g_len, g_frames);
    fcs_vis_step(&g_v, 0u, &g_nav);
    UT_ASSERT(g_v.voted);
    UT_EQ(g_v.v_count, 1u);
    UT_EQ(g_v.trk[0].id, 3u);
    UT_EQ(g_v.trk[0].first_ms, b.t_ms); /* B's and C's picture, not A's */
    UT_EQ(g_v.vote_lanes, 1u); /* lane A offered another report with the same counter */
    /* the same message again from B: not fresh */
    UT_ASSERT(!fcs_vis_peer(&g_v, 1u, &b));
    UT_ASSERT(!g_v.fresh[1]);
    /* a lane not operating is not counted: A and B tie, the newest counter wins */
    reset();
    for (k = 0; k < 2; k++) {
        rep_begin((uint8_t)HAL_VIS_ST_VALID, 100u);
        rep_send();
    }
    fcs_vis_link(&g_v, true, g_buf, g_len, g_frames);
    fcs_vis_offer(&g_v, 0u, (azos_u8)LS_OPERATE, &own); /* counter 2 */
    b = peer_msg(1u, 1u, 3u, 310.0f);
    c = peer_msg(2u, 1u, 9u, 310.0f);
    c.state = (azos_u8)LS_FAILED;
    (void)fcs_vis_peer(&g_v, 1u, &b);
    (void)fcs_vis_peer(&g_v, 2u, &c);
    fcs_vis_step(&g_v, 0u, &g_nav);
    UT_EQ(g_v.v_count, 3u);
    /* a lane offering nothing: A's own report */
    b.offered = 0u;
    b.seq = 2u;
    c.seq = 2u;
    (void)fcs_vis_peer(&g_v, 1u, &b);
    (void)fcs_vis_peer(&g_v, 2u, &c);
    fcs_vis_offer(&g_v, 0u, (azos_u8)LS_OPERATE, &own);
    fcs_vis_step(&g_v, 0u, &g_nav);
    UT_EQ(g_v.v_count, 2u);
    /* B keeps another kept set for FVS_VOTE_MS: VISION VOTE with lane B */
    for (k = 0; k < (int)FMS_STEPS(FVS_VOTE_MS); k++) {
        b = peer_msg(1u, (uint32_t)(10 + k), 2u, 310.0f);
        b.offered = 0u;
        b.set_crc = 0x1234u;
        (void)fcs_vis_peer(&g_v, 1u, &b);
        fcs_vis_offer(&g_v, 0u, (azos_u8)LS_OPERATE, &own);
        fcs_vis_step(&g_v, 0u, &g_nav);
        UT_EQ(flt(FVS_FLT_VOTE), k + 1 >= (int)FMS_STEPS(FVS_VOTE_MS));
    }
    UT_EQ(g_v.flt.detail[FVS_FLT_VOTE], 2u);
    (void)fcs_vis_peer(&g_v, 1u, &b); /* not fresh: no disagreement */
    fcs_vis_step(&g_v, 0u, &g_nav);
    UT_ASSERT(!flt(FVS_FLT_VOTE));
}

/* ---- Persistence, plausibility ---------------------------------------------------------------- */

/* @verifies HLR-FCS-302 LLR-FCS-FVS-026 LLR-FCS-FVS-027 LLR-FCS-FVS-028 LLR-FCS-FVS-025 LLR-FCS-FVS-019 */
static void t_fvs_confirm(void)
{
    uint32_t ver;
    int k;
    reset();
    steps(2);
    /* pictures 100 ms apart: the third is only 200 ms after the first, the fourth confirms */
    picture(7u, 0.0f, 300.0f, 10.0f, 10.0f, 150.0f);
    picture(7u, 0.0f, 300.0f, 10.0f, 10.0f, 150.0f);
    picture(7u, 0.0f, 300.0f, 10.0f, 10.0f, 150.0f);
    UT_EQ(g_v.set.n, 0u);
    ver = g_v.set.ver;
    picture(7u, 0.0f, 300.0f, 10.0f, 10.0f, 150.0f);
    UT_EQ(g_v.set.n, 1u);
    UT_ASSERT(g_v.set.ver != ver);
    UT_EQ(g_v.set.box[0].id, 7u);
    UT_NEAR(g_v.set.box[0].top, 150.0, 1e-3);
    /* the same picture repeated in later messages is used once */
    rep_send();
    steps(2);
    UT_EQ(g_v.trk[0].hits, 4u);
    /* an identity seen twice, then gone: forgotten after FVS_DROP_MS; never kept */
    reset();
    steps(2);
    picture(8u, 0.0f, 300.0f, 10.0f, 10.0f, 150.0f);
    picture(8u, 0.0f, 300.0f, 10.0f, 10.0f, 150.0f);
    UT_EQ(g_v.trk[0].id, 8u);
    rep_begin((uint8_t)HAL_VIS_ST_VALID, FVS_DROP_MS);
    rep_send();
    steps(4);
    UT_EQ(g_v.trk[0].id, 0u);
    UT_EQ(g_v.set.n, 0u);
    /* a report without VALID: its obstacles are not used */
    reset();
    steps(2);
    for (k = 0; k < 6; k++) {
        rep_begin((uint8_t)HAL_VIS_ST_CAM_L, 100u);
        rep_box(9u, 0.0f, 300.0f, 10.0f, 10.0f, 0.0f, 150.0f, 0u);
        rep_send();
        steps(4);
    }
    UT_EQ(g_v.trk[0].id, 0u);
    UT_EQ(g_v.set.n, 0u);
}

/* @verifies HLR-FCS-302 LLR-FCS-FVS-017 LLR-FCS-FVS-033 */
static void t_fvs_plausible(void)
{
    static const struct {
        float n, e, hl, hw, top;
    } bad[] = {
        { 0.0f, FVS_PLACE_MAX_M + 20.0f, 10.0f, 10.0f, 150.0f },       /* too far */
        { 0.0f, 300.0f, FVS_HALF_MIN_M * 0.5f, 10.0f, 150.0f },        /* too thin */
        { 0.0f, 300.0f, 10.0f, FVS_HALF_MAX_M + 1.0f, 150.0f },        /* too wide */
        { 0.0f, 300.0f, 10.0f, 10.0f, FVS_TOP_HIGH_M + 10.0f },        /* top too high above the ground */
        { 0.0f, 300.0f, 10.0f, 10.0f, -FVS_TOP_LOW_M - 10.0f },        /* top under the ground */
    };
    unsigned i;
    for (i = 0u; i < UT_COUNT(bad); i++) {
        int k;
        reset();
        steps(2);
        for (k = 0; k < 6; k++) picture(5u, bad[i].n, bad[i].e, bad[i].hl, bad[i].hw, bad[i].top);
        UT_EQ(g_v.set.n, 0u);
        UT_EQ(g_v.trk[0].id, 0u);
        UT_ASSERT(flt(FVS_FLT_IMPLAUSIBLE));
        UT_EQ(g_v.flt.detail[FVS_FLT_IMPLAUSIBLE], 5u);
        steps((int)FMS_STEPS(FVS_HOLD_MS));
        UT_ASSERT(!flt(FVS_FLT_IMPLAUSIBLE));
    }
    /* without a valid position nothing is taken */
    reset();
    g_nav.pos_ok = false;
    steps(2);
    for (i = 0u; i < 6u; i++) picture(5u, 0.0f, 300.0f, 10.0f, 10.0f, 150.0f);
    UT_EQ(g_v.set.n, 0u);
}

/* ---- Kept obstacles --------------------------------------------------------------------------- */

/** Confirm a block (four pictures). */
static void confirm(uint8_t id, float n, float e, float hl, float hw, float top)
{
    int k;
    for (k = 0; k < 4; k++) picture(id, n, e, hl, hw, top);
}

/* @verifies HLR-FCS-303 LLR-FCS-FVS-018 LLR-FCS-FVS-020 LLR-FCS-FVS-021 LLR-FCS-FVS-022 LLR-FCS-FVS-025 */
static void t_fvs_grow(void)
{
    const fcs_vis_box_t *b = &g_v.set.box[0];
    double n, e;
    uint32_t ver;
    reset();
    steps(2);
    confirm(4u, 0.0f, 300.0f, 10.0f, 10.0f, 150.0f);
    UT_EQ(g_v.set.n, 1u);
    /* a smaller, lower estimate: nothing shrinks */
    ver = g_v.set.ver;
    picture(4u, 0.0f, 300.0f, 5.0f, 5.0f, 120.0f);
    UT_EQ(g_v.set.ver, ver);
    UT_NEAR(b->half_len, 10.0, 1e-4);
    UT_NEAR(b->top, 150.0, 1e-4);
    /* within FVS_GROW_TOL_M: unchanged */
    picture(4u, 0.0f, 302.0f, 10.0f, 10.0f, 152.0f);
    UT_EQ(g_v.set.ver, ver);
    /* longer to the east by 20 m: the union, centre moved 10 m east */
    picture(4u, 0.0f, 310.0f, 10.0f, 20.0f, 150.0f);
    UT_ASSERT(g_v.set.ver != ver);
    box_ne(b, &n, &e);
    UT_NEAR(n, 0.0, 0.5);
    UT_NEAR(b->half_len, 10.0, 1e-3);   /* along north */
    UT_NEAR(b->half_wid, 20.0, 0.1);    /* across: 290 to 330 m east */
    UT_NEAR(e, 310.0, 0.5);
    /* its top not seen: raised by FVS_OPEN_TOP_M and marked open */
    rep_begin((uint8_t)HAL_VIS_ST_VALID, 100u);
    rep_box(4u, 0.0f, 310.0f, 10.0f, 20.0f, 0.0f, 160.0f, (uint8_t)HAL_VIS_OF_OPEN);
    rep_send();
    steps(4);
    UT_NEAR(b->top, 160.0 + FVS_OPEN_TOP_M, 1e-3);
    UT_EQ(b->open, 1u);
    /* another identity over the same place: grown into the same kept obstacle */
    confirm(6u, 20.0f, 310.0f, 10.0f, 10.0f, 150.0f);
    UT_EQ(g_v.set.n, 1u);
    UT_NEAR(b->half_len, 20.0, 0.1);
    /* far apart: a second kept obstacle */
    confirm(9u, 200.0f, 300.0f, 10.0f, 10.0f, 150.0f);
    UT_EQ(g_v.set.n, 2u);
}

/* @verifies HLR-FCS-303 LLR-FCS-FVS-023 LLR-FCS-FVS-024 LLR-FCS-FVS-025 LLR-FCS-FVS-033 */
static void t_fvs_full_far(void)
{
    uint8_t i;
    reset();
    steps(2);
    /* FVS_BOX_MAX blocks 60 m apart north, the farthest at the end */
    for (i = 0u; i < (uint8_t)FVS_BOX_MAX; i++) confirm((uint8_t)(i + 1u), 60.0f * i, 300.0f, 5.0f, 5.0f, 150.0f);
    UT_EQ(g_v.set.n, FVS_BOX_MAX);
    /* one more, south: the farthest (north 420 m) is forgotten */
    confirm(30u, -60.0f, 300.0f, 5.0f, 5.0f, 150.0f);
    UT_EQ(g_v.set.n, FVS_BOX_MAX);
    for (i = 0u; i < g_v.set.n; i++) UT_ASSERT(g_v.set.box[i].id != (uint8_t)FVS_BOX_MAX);
    /* the aircraft flies 2.5 km away: every kept obstacle forgotten */
    nav_at(0.0f, 300.0f + FVS_KEEP_M + 500.0f, 100.0f, 0.0f, 0.0f);
    step();
    UT_EQ(g_v.set.n, 0u);
}

/* ---- First sightings much nearer than expected ------------------------------------------------ */

/** A picture with one 4 m block (a map cell) of a confidence. */
static void picture_c(uint8_t id, float n, float e, uint8_t conf)
{
    rep_begin((uint8_t)(HAL_VIS_ST_VALID | HAL_VIS_ST_CAM_L | HAL_VIS_ST_CAM_R), 100u);
    rep_box(id, n, e, 2.0f, 2.0f, 0.0f, 20.0f, 0u);
    g_rep.obst[0].conf = conf;
    rep_send();
    steps(4);
}

/** The slot following an identity (NULL: none). */
static const fcs_vis_trk_t *trk(uint8_t id)
{
    uint32_t t;
    for (t = 0u; t < FVS_TRK_MAX; t++) {
        if (g_v.trk[t].id == id) return &g_v.trk[t];
    }
    return NULL;
}

/** A clean state, the aircraft still, heading hdg (deg), its way recorded for FVS_SEE_LATE_MS. */
static void reset_way(float hdg)
{
    reset();
    g_nav.hdg_ok = true;
    g_nav.hdg = hdg * (float)(3.14159265358979 / 180.0);
    steps((int)(FMS_STEPS(FVS_WAY_MS) * FVS_WAY_N));
    UT_EQ(g_v.way_n, FVS_WAY_N);
}

/* @verifies HLR-FCS-310 HLR-FCS-302 LLR-FCS-FVS-036 LLR-FCS-FVS-037 LLR-FCS-FVS-038 LLR-FCS-FVS-039 LLR-FCS-FVS-042 LLR-FCS-FVS-043 LLR-FCS-FVS-044 LLR-FCS-FVS-027 */
static void t_fvs_close(void)
{
    const fcs_vis_trk_t *k;
    int i;
    /* the way: a record every FVS_WAY_MS, FVS_WAY_N of them, the oldest written over */
    reset();
    g_nav.hdg_ok = true;
    steps((int)FMS_STEPS(FVS_WAY_MS) - 1);
    UT_EQ(g_v.way_n, 0u);
    step();
    UT_EQ(g_v.way_n, 1u);
    UT_ASSERT(g_v.way[0].ok);
    steps((int)(FMS_STEPS(FVS_WAY_MS) * (FVS_WAY_N + 2u)));
    UT_EQ(g_v.way_n, FVS_WAY_N);
    UT_EQ(g_v.way_i, 3u % FVS_WAY_N);
    /* heading east, a weak sighting 60 m ahead that should have been seen long before (the rain
       mission's false obstacle): held back, however long it lasts */
    reset_way(90.0f);
    for (i = 0; i < 20; i++) picture_c(11u, 0.0f, 60.0f, 50u);
    k = trk(11u);
    UT_ASSERT(k != NULL && k->close == 1u && k->hits == 20u);
    UT_EQ(g_v.set.n, 0u);
    /* the same with the unit's confidence rising: believed after FVS_CLOSE_N pictures over
       FVS_CLOSE_MS, not after the usual three over 300 ms */
    reset_way(90.0f);
    for (i = 0; i < 8; i++) {
        picture_c(12u, 0.0f, 60.0f, 80u);
        UT_EQ(g_v.set.n, 0u);
    }
    picture_c(12u, 0.0f, 60.0f, 80u);   /* the ninth, 800 ms after the first */
    UT_EQ(g_v.set.n, 1u);
    /* the confidence asked is FVS_CLOSE_CONF: one point below is not enough */
    reset_way(90.0f);
    for (i = 0; i < 12; i++) picture_c(13u, 0.0f, 60.0f, (uint8_t)(FVS_CLOSE_CONF - 1u));
    UT_EQ(g_v.set.n, 0u);
    picture_c(13u, 0.0f, 60.0f, (uint8_t)FVS_CLOSE_CONF);
    UT_EQ(g_v.set.n, 1u);
    /* a sighting that does not stay where it was first seen while the aircraft moves (it moves
       with it, 10 m a picture): its count starts again at every picture, never believed */
    reset_way(90.0f);
    for (i = 0; i < 12; i++) picture_c(14u, 0.0f, 60.0f + 10.0f * (float)i, 90u);
    k = trk(14u);
    UT_ASSERT(k != NULL && k->hits == 1u);
    UT_EQ(g_v.set.n, 0u);
    /* out of a turn: it was not in view (heading north, the sighting east), so the usual
       persistence: kept at the fourth picture */
    reset_way(0.0f);
    g_nav.hdg = 90.0f * (float)(3.14159265358979 / 180.0);
    for (i = 0; i < 3; i++) picture_c(15u, 0.0f, 60.0f, 50u);
    UT_EQ(trk(15u)->close, 0u);
    UT_EQ(g_v.set.n, 0u);
    picture_c(15u, 0.0f, 60.0f, 50u);
    UT_EQ(g_v.set.n, 1u);
    /* beyond FVS_SEE_M: expected, the usual persistence */
    reset_way(90.0f);
    for (i = 0; i < 4; i++) picture_c(16u, 0.0f, FVS_SEE_M + 10.0f, 50u);
    UT_EQ(trk(16u)->close, 0u);
    UT_EQ(g_v.set.n, 1u);
    /* outside FVS_SEE_HALF_DEG of the heading: not in view, expected */
    reset_way(90.0f);
    for (i = 0; i < 4; i++) picture_c(17u, 60.0f, 60.0f, 50u);   /* 45 deg off */
    UT_EQ(trk(17u)->close, 0u);
    UT_EQ(g_v.set.n, 1u);
    /* the way not yet recorded (just started) or its heading not valid: expected */
    reset();
    g_nav.hdg_ok = true;
    for (i = 0; i < 4; i++) picture_c(18u, 0.0f, 60.0f, 50u);
    UT_EQ(trk(18u)->close, 0u);
    UT_EQ(g_v.set.n, 1u);
    reset_way(90.0f);
    g_nav.hdg_ok = false;
    steps((int)FMS_STEPS(FVS_WAY_MS));
    for (i = 0; i < 4; i++) picture_c(19u, 0.0f, 60.0f, 50u);
    UT_EQ(trk(19u)->close, 0u);
    UT_EQ(g_v.set.n, 1u);
    /* a close sighting on an obstacle already kept is part of it: the usual persistence */
    reset_way(90.0f);
    for (i = 0; i < 9; i++) picture_c(20u, 0.0f, 60.0f, 80u);
    UT_EQ(g_v.set.n, 1u);
    for (i = 0; i < 4; i++) picture_c(21u, 0.0f, 64.0f, 50u);
    k = trk(21u);
    UT_ASSERT(k != NULL && k->close == 1u && k->box == 1u);
    UT_EQ(g_v.set.n, 1u);
}

/* ---- VISION FAIL ------------------------------------------------------------------------------ */

/* @verifies HLR-FCS-308 HLR-FCS-303 LLR-FCS-FVS-031 LLR-FCS-FVS-032 */
static void t_fvs_fail(void)
{
    uint32_t crc;
    int k;
    reset();
    steps(2);
    confirm(4u, 0.0f, 300.0f, 10.0f, 10.0f, 150.0f);
    crc = g_v.set.crc;
    UT_ASSERT(g_v.seen);
    /* reports without VALID (a camera failed): VISION FAIL after FVS_FAIL_MS, the kept obstacle stays */
    for (k = 0; k < (int)(FVS_FAIL_MS / 100u); k++) {
        UT_ASSERT(!flt(FVS_FLT_FAIL));
        rep_begin((uint8_t)HAL_VIS_ST_CAM_R, 100u);
        rep_send();
        steps(4);
    }
    UT_ASSERT(flt(FVS_FLT_FAIL));
    UT_EQ(g_v.flt.detail[FVS_FLT_FAIL], HAL_VIS_ST_CAM_R);
    UT_EQ(g_v.set.n, 1u);
    UT_EQ(g_v.set.crc, crc);
    /* the link silent for a minute: still kept */
    steps((int)FMS_STEPS(60000u));
    UT_ASSERT(flt(FVS_FLT_FAIL));
    UT_ASSERT(flt(FVS_FLT_LINK));
    UT_EQ(g_v.set.n, 1u);
    UT_EQ(g_v.set.crc, crc);
    /* valid again: VISION FAIL off */
    picture(4u, 0.0f, 300.0f, 10.0f, 10.0f, 150.0f);
    UT_ASSERT(!flt(FVS_FLT_FAIL));
    /* a unit never valid since its first report: VISION FAIL FVS_FAIL_MS after FVS_START_MS */
    reset();
    for (k = 0; k < (int)FMS_STEPS(FVS_START_MS); k++) {
        if ((k % 4) == 0) {
            rep_begin(0u, 100u);
            rep_send();
        }
        step();
        UT_ASSERT(!flt(FVS_FLT_FAIL));
    }
    steps(2); /* the first report is voted in the second step */
    UT_ASSERT(flt(FVS_FLT_FAIL));
    UT_ASSERT(!g_v.seen);
    /* no unit (nothing heard): never */
    reset();
    steps((int)FMS_STEPS(FVS_START_MS) * 2);
    UT_EQ(g_v.flt.active, 0u);
}

/* ---- OBSTACLE AHEAD, telemetry ---------------------------------------------------------------- */

/* @verifies HLR-FCS-307 LLR-FCS-FVS-029 LLR-FCS-FVS-030 LLR-FCS-FVS-034 */
static void t_fvs_ahead(void)
{
    int k;
    reset();
    steps(2);
    confirm(4u, 300.0f, 0.0f, 10.0f, 10.0f, 150.0f); /* 300 m north, top 150 m */
    UT_ASSERT(!g_v.ahead);                           /* still */
    nav_at(0.0f, 0.0f, 100.0f, 30.0f, 0.0f);         /* north at 30 m/s: there in 10 s */
    step();
    UT_ASSERT(g_v.ahead);
    UT_ASSERT(flt(FVS_FLT_AHEAD));
    nav_at(0.0f, 0.0f, 100.0f, 0.0f, 30.0f);         /* east: not on the track */
    step();
    UT_ASSERT(!g_v.ahead);
    UT_ASSERT(flt(FVS_FLT_AHEAD));                   /* held FVS_AHEAD_HOLD_MS */
    nav_at(0.0f, -10.0f - FVS_AHEAD_D_M + 1.0f, 100.0f, 30.0f, 0.0f); /* beside, inside 15 m */
    step();
    UT_ASSERT(g_v.ahead);
    nav_at(0.0f, -10.0f - FVS_AHEAD_D_M - 1.0f, 100.0f, 30.0f, 0.0f); /* beside, outside */
    step();
    UT_ASSERT(!g_v.ahead);
    nav_at(0.0f, 0.0f, 150.0f + FVS_AHEAD_H_M + 1.0f, 30.0f, 0.0f);   /* high above its top */
    step();
    UT_ASSERT(!g_v.ahead);
    nav_at(0.0f, 0.0f, 100.0f, 2.0f, 0.0f);          /* slower than FVS_AHEAD_V */
    step();
    UT_ASSERT(!g_v.ahead);
    nav_at(-200.0f, 0.0f, 100.0f, 30.0f, 0.0f);      /* 500 m away: in 16.7 s, beyond FVS_AHEAD_S */
    step();
    UT_ASSERT(!g_v.ahead);
    for (k = 0; k < (int)FMS_STEPS(FVS_AHEAD_HOLD_MS); k++) step();
    UT_ASSERT(!flt(FVS_FLT_AHEAD));
    /* the FMS avoiding, or an obstacle left out of the map */
    fcs_vis_alert(&g_v, true, 0u);
    UT_ASSERT(flt(FVS_FLT_AHEAD));
    fcs_vis_alert(&g_v, false, 2u);
    UT_ASSERT(flt(FVS_FLT_FULL));
    UT_EQ(g_v.flt.detail[FVS_FLT_FULL], 2u);
    fcs_vis_alert(&g_v, false, 0u);
    UT_ASSERT(!flt(FVS_FLT_FULL));
    UT_ASSERT(flt(FVS_FLT_AHEAD));
}

/* @verifies HLR-FCS-309 LLR-FCS-FVS-035 LLR-FCS-FVS-033 */
static void t_fvs_tlm(void)
{
    fcs_vis_tlm_t t;
    int k;
    reset();
    steps(2);
    confirm(4u, 0.0f, 300.0f, 10.0f, 10.0f, 150.0f);
    confirm(5u, 200.0f, 300.0f, 10.0f, 10.0f, 150.0f);
    fcs_vis_tlm(&g_v, &t);
    UT_EQ(t.n, 2u);
    UT_EQ(t.tracks, 2u);
    UT_EQ(t.flags, FVS_TLM_SEEN | FVS_TLM_VALID);
    /* each kept obstacle in turn, FVS_TLM_HOLD_MS each */
    for (k = 0; k < 4; k++) {
        uint8_t i = t.idx;
        UT_ASSERT(i < 2u);
        UT_EQ(t.box.id, g_v.set.box[i].id);
        steps((int)FMS_STEPS(FVS_TLM_HOLD_MS));
        fcs_vis_tlm(&g_v, &t);
        UT_EQ(t.idx, (uint8_t)((i + 1u) % 2u));
    }
}

/* @verifies HLR-FCS-306 */
static void t_fvs_params(void)
{
    /* the stopping distance assumes the automatic hover's deceleration */
    UT_NEAR(FVS_STOP_DECEL, GUI_AH_DECEL, 1e-6);
    UT_EQ(FVS_MSG_BYTES, FVS_MSG_FIXED + HAL_VIS_OBST_MAX * FVS_MSG_OBST_BYTES + 12);
    UT_ASSERT(FVS_MSG_BYTES <= HAL_CCDL_MAX);
}

void suite_fcs_vis(void)
{
    static const ut_case_t cases[] = {
        { "sensed obstacles: link checks", t_fvs_link },
        { "sensed obstacles: lane message codec", t_fvs_codec },
        { "sensed obstacles: vote of the lanes' messages", t_fvs_vote },
        { "sensed obstacles: persistence before keeping", t_fvs_confirm },
        { "sensed obstacles: implausible ones refused", t_fvs_plausible },
        { "sensed obstacles: kept boxes only grow", t_fvs_grow },
        { "sensed obstacles: a first sighting much nearer than expected", t_fvs_close },
        { "sensed obstacles: full set, forgotten far behind", t_fvs_full_far },
        { "sensed obstacles: VISION FAIL keeps what is kept", t_fvs_fail },
        { "sensed obstacles: OBSTACLE AHEAD", t_fvs_ahead },
        { "sensed obstacles: telemetry", t_fvs_tlm },
        { "sensed obstacles: parameters", t_fvs_params },
    };
    (void)ut_run("Sensed obstacles in the lanes", cases, UT_COUNT(cases));
}
