/**
 * @file test_fcs_vis.c
 * @brief Unit tests of the sensed obstacles in the lanes (apps/fcs/src/fcs_vis.c): the checks of
 *        the reports on a lane's link, the lane message of CCDL channel 2 and the vote, the
 *        persistence and plausibility of a sensed obstacle, the evidence asked of a first
 *        sighting much nearer than expected (scaled, with hysteresis of the confidence), the kept
 *        obstacles (grow only, never removed by a failure, forgotten far behind), OBSTACLE AHEAD
 *        and VISION FAIL with their debounce (hysteresis, latch, minimum on and off times, the
 *        stale-data timeout), a detection toggling at the thresholds, and the telemetry. The
 *        reports are built and serialised as the vision computer does (vis_icd.c).
 */
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "fcs_ccdl.h"
#include "fcs_guid_params.h"
#include "fcs_internal.h"
#include "fcs_ser.h"
#include "fcs_health_params.h"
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
static azos_u32 g_bad;      /* frame ends the HAL has refused */
static azos_u32 g_count;    /* message counter of the unit */
static azos_u32 g_pic;      /* frame counter of the pictures */
static azos_u32 g_t_ms;     /* their exposure */

/** A clean state, the aircraft at the reference point, 100 m up over ground at 0 m, still. */
/** What the FMS gives the alert in step(): avoiding, which kept obstacle, how many left out. */
static bool g_avoid;
static uint8_t g_avoid_box;
static uint8_t g_out;

static void reset(void)
{
    fcs_vis_init(&g_v);
    g_avoid = false;
    g_avoid_box = AZOS_U8_MAX;
    g_out = 0u;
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
    g_bad = 0u;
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
    fcs_vis_link(&g_v, g_len > 0u, g_buf, g_len, g_frames, g_bad);
    fcs_vis_step(&g_v, 0u, &g_nav);
    fcs_vis_alert(&g_v, g_avoid, g_avoid_box, g_out);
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

/** A new picture with these status bits and no obstacle, 100 ms after the last (4 steps). */
static void status_pic(uint8_t status)
{
    rep_begin(status, 100u);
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

/* @verifies HLR-FCS-300 HLR-FCS-311 LLR-FCS-FVS-004 LLR-FCS-FVS-005 LLR-FCS-FVS-006 LLR-FCS-FVS-007 LLR-FCS-FVS-002 LLR-FCS-FVS-003 LLR-FCS-FVS-045 */
static void t_fvs_link(void)
{
    int k;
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
    fcs_vis_link(&g_v, false, NULL, 0u, g_frames, g_bad);
    UT_EQ(g_v.flt.detail[FVS_FLT_REPORT], FVS_REF_BIG);
    /* the refusal is held FVS_HOLD_MS, then clears */
    steps((int)FMS_STEPS(FVS_HOLD_MS));
    UT_ASSERT(!flt(FVS_FLT_REPORT));
    /* nothing accepted for FVS_LINK_MS since the last: link fault; it ends once the link has been
       good for FVS_HOLD_MS (a report every step) */
    UT_ASSERT(flt(FVS_FLT_LINK));
    for (k = 1; k < (int)FMS_STEPS(FVS_HOLD_MS); k++) {
        rep_begin((uint8_t)HAL_VIS_ST_VALID, 25u);
        rep_send();
        step();
        UT_ASSERT(flt(FVS_FLT_LINK));
    }
    rep_begin((uint8_t)HAL_VIS_ST_VALID, 25u);
    rep_send();
    step();
    UT_ASSERT(!flt(FVS_FLT_LINK));
    /* silent again: the fault after FVS_LINK_MS (no minimum off-time for a maintenance fault) */
    steps((int)FMS_STEPS(FVS_LINK_MS) - 1);
    UT_ASSERT(!flt(FVS_FLT_LINK));
    step();
    UT_ASSERT(flt(FVS_FLT_LINK));
}

/**
 * A unit whose every report is refused from its first frame (how: the frame the lane's HAL gives
 * at each picture): never heard, nothing kept, its refusals recorded with their reason;
 * FVS_FLT_NOREP FVS_FAIL_MS after the first frame; VISION FAIL FVS_START_MS after it, no sooner;
 * the lidar's latch is set with it but the telemetry does not give LIDAR FAIL.
 */
static void refused_from_start(void (*frame)(void), uint8_t reason, bool at_lane)
{
    fcs_vis_tlm_t t;
    int k;
    reset();
    steps(80); /* the lanes have run 2 s before the unit's first frame */
    UT_EQ(g_v.flt.active, 0u);
    for (k = 0; k < (int)FMS_STEPS(FVS_START_MS); k++) {
        if ((k % 4) == 0) frame();
        step();
        UT_ASSERT(flt(FVS_FLT_REPORT) == at_lane); /* the HAL's refusals are not the lane's */
        if (at_lane) UT_EQ(g_v.flt.detail[FVS_FLT_REPORT], reason);
        UT_ASSERT(!flt(FVS_FLT_FAIL));
        UT_ASSERT(!flt(FVS_FLT_LIDAR));
        UT_ASSERT(flt(FVS_FLT_NOREP) == (k >= (int)FMS_STEPS(FVS_FAIL_MS)));
    }
    step();
    UT_ASSERT(flt(FVS_FLT_FAIL));
    UT_ASSERT(flt(FVS_FLT_NOREP));
    UT_EQ(g_v.flt.detail[FVS_FLT_NOREP], reason);
    UT_ASSERT(flt(FVS_FLT_LIDAR));
    fcs_vis_tlm(&g_v, &t);
    UT_EQ(t.flags, FVS_TLM_FAIL); /* VISION FAIL alone: not LIDAR FAIL */
    UT_ASSERT(!g_v.heard);
    UT_ASSERT(!g_v.seen);
    UT_ASSERT(!flt(FVS_FLT_LINK));
    UT_EQ(g_v.set.n, 0u);
}

/** A version-1 report (a unit built before the lidar bit: its VALID meant both cameras) with a
    correct CRC and an obstacle. */
static void frame_v1(void)
{
    rep_begin((uint8_t)(HAL_VIS_ST_VALID | HAL_VIS_ST_CAM_L | HAL_VIS_ST_CAM_R | HAL_VIS_ST_ALIGN), 100u);
    g_rep.version = 1u;
    rep_box(9u, 0.0f, 300.0f, 10.0f, 10.0f, 0.0f, 150.0f, 0u);
    rep_send();
}

/** A good version-2 report with the lidar, a byte changed on the way. */
static void frame_corrupt(void)
{
    rep_begin((uint8_t)(HAL_VIS_ST_VALID | HAL_VIS_ST_CAM_L | HAL_VIS_ST_CAM_R | HAL_VIS_ST_ALIGN | HAL_VIS_ST_LIDAR), 100u);
    rep_box(9u, 0.0f, 300.0f, 10.0f, 10.0f, 0.0f, 150.0f, 0u);
    rep_send();
    g_buf[1] ^= 0x10u;
}

/** A frame longer than a report: the HAL gives none. */
static void frame_long(void)
{
    g_len = 0u;
    g_frames++;
}

/** A frame that fails the link's frame check: the HAL refuses it and gives nothing new. */
static void frame_bad_line(void)
{
    g_bad++;
}

/**
 * @verifies HLR-FCS-360 HLR-FCS-308 HLR-FCS-363 LLR-FCS-FVS-006 LLR-FCS-FVS-031 LLR-FCS-FVS-032
 *           LLR-FCS-FVS-035 LLR-FCS-FVS-048
 * A report of layout version 1 with a correct CRC, from a unit that sent version 2 before: the
 * lane refuses it for its version (FLT_VIS_REPORT, detail VIS_ICD_E_VERSION), keeps its last
 * version-2 report as its own, counts none of its obstacles and, with nothing else coming, shows
 * VISION FAIL after FVS_FAIL_MS with FVS_FLT_NOREP; what was kept stays; LIDAR FAIL is not given
 * in the telemetry. Version 3 the same. Version-2 reports again without the lidar bit: the
 * no-report fault ends with VISION FAIL and LIDAR FAIL is then given. A unit that sends only
 * version 1 from its first frame, a link corrupt from the first frame and frames too long from
 * the first, and a line whose every frame fails the link's frame check in the HAL (a corrupt
 * link from power-up, counted by the HAL): VISION FAIL FVS_START_MS after the first frame, alone
 * (refused_from_start). One bad frame on the line of a good unit: nothing. A unit that never
 * sends a frame: no fault at all (no configuration says it is fitted).
 */
static void t_fvs_version(void)
{
    const uint8_t cams = (uint8_t)(HAL_VIS_ST_VALID | HAL_VIS_ST_CAM_L | HAL_VIS_ST_CAM_R | HAL_VIS_ST_ALIGN);
    const uint8_t both = (uint8_t)(cams | HAL_VIS_ST_LIDAR);
    fcs_vis_tlm_t t;
    uint32_t count, crc;
    int k;
    UT_EQ(HAL_VIS_RPT_VERSION, 2u);
    reset();
    steps(2);
    for (k = 0; k < 4; k++) {
        rep_begin(both, 100u);
        rep_box(4u, 0.0f, 300.0f, 10.0f, 10.0f, 0.0f, 150.0f, 0u);
        rep_send();
        steps(4);
    }
    UT_EQ(g_v.set.n, 1u);
    UT_ASSERT(g_v.lid_seen);
    count = g_v.own.count;
    crc = g_v.set.crc;
    for (k = 0; k < (int)(FVS_FAIL_MS / 100u); k++) {
        UT_ASSERT(!flt(FVS_FLT_FAIL) && !flt(FVS_FLT_NOREP));
        frame_v1();
        steps(4);
        UT_ASSERT(flt(FVS_FLT_REPORT));
        UT_EQ(g_v.flt.detail[FVS_FLT_REPORT], VIS_ICD_E_VERSION);
        UT_EQ(g_v.own.count, count);
        UT_EQ(g_v.own.version, HAL_VIS_RPT_VERSION);
    }
    UT_ASSERT(flt(FVS_FLT_FAIL));
    UT_ASSERT(flt(FVS_FLT_NOREP));
    UT_EQ(g_v.flt.detail[FVS_FLT_NOREP], VIS_ICD_E_VERSION);
    UT_ASSERT(flt(FVS_FLT_LIDAR)); /* recorded, not told: */
    fcs_vis_tlm(&g_v, &t);
    UT_EQ(t.flags, FVS_TLM_SEEN | FVS_TLM_FAIL | FVS_TLM_VALID | FVS_TLM_CAMS | FVS_TLM_LIDAR);
    UT_EQ(g_v.set.n, 1u);
    UT_EQ(g_v.set.crc, crc);
    for (k = 0; k < (int)FVS_TRK_MAX; k++) UT_ASSERT(g_v.trk[k].id != 9u);
    /* version 3: refused the same way */
    rep_begin(both, 100u);
    g_rep.version = 3u;
    rep_send();
    step();
    UT_EQ(g_v.flt.detail[FVS_FLT_REPORT], VIS_ICD_E_VERSION);
    UT_EQ(g_v.own.count, count);
    /* version 2 again, the cameras alone: VISION FAIL and the no-report fault end together once
       they have been on FVS_FAIL_MIN_ON_MS; LIDAR FAIL is given from then on */
    for (k = 0; k < (int)(FVS_FAIL_MIN_ON_MS / FVS_PIC_MS) + 2; k++) {
        UT_ASSERT(flt(FVS_FLT_FAIL) == flt(FVS_FLT_NOREP));
        fcs_vis_tlm(&g_v, &t);
        UT_ASSERT(((t.flags & FVS_TLM_LFAIL) != 0u) == !flt(FVS_FLT_NOREP));
        status_pic(cams);
    }
    UT_ASSERT(!flt(FVS_FLT_FAIL) && !flt(FVS_FLT_NOREP));
    UT_ASSERT(flt(FVS_FLT_LIDAR));
    fcs_vis_tlm(&g_v, &t);
    UT_EQ(t.flags, FVS_TLM_SEEN | FVS_TLM_VALID | FVS_TLM_CAMS | FVS_TLM_LFAIL);
    /* every report refused from the first frame: another version, a corrupt link, frames too long */
    refused_from_start(frame_v1, (uint8_t)VIS_ICD_E_VERSION, true);
    refused_from_start(frame_corrupt, (uint8_t)VIS_ICD_E_CRC, true);
    refused_from_start(frame_long, (uint8_t)FVS_REF_BIG, true);
    refused_from_start(frame_bad_line, (uint8_t)FVS_REF_FRAME, false);
    /* one bad frame on the line of a good unit: no fault, no refusal recorded */
    reset();
    steps(2);
    for (k = 0; k < 20; k++) {
        if (k == 10) frame_bad_line();
        status_pic(both);
        UT_EQ(g_v.flt.active, 0u);
    }
    /* a unit that never sends a frame, for twice FVS_START_MS: nothing */
    reset();
    steps((int)FMS_STEPS(FVS_START_MS) * 2);
    UT_EQ(g_v.flt.active, 0u);
    UT_ASSERT(!g_v.talked);
    printf("    refused from the first frame (version 1, bad CRC, too long, bad on the line): VISION FAIL %u s after it, alone; silent "
           "from power-up: no fault\n",
           (unsigned)(FVS_START_MS / 1000u));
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
    fcs_vis_link(&g_v, true, g_buf, g_len, g_frames, g_bad);
    fcs_vis_offer(&g_v, 0u, (azos_u8)LS_OPERATE, &own);
    UT_EQ(own.offered, 1u);
    UT_EQ(own.count, 1u);
    UT_EQ(own.seq, 1u);
    b = peer_msg(1u, 5u, 1u, 310.0f);
    c = peer_msg(2u, 8u, 1u, 310.0f);
    UT_ASSERT(fcs_vis_peer(&g_v, 1u, &b));
    UT_ASSERT(fcs_vis_peer(&g_v, 2u, &c));
    fcs_vis_link(&g_v, true, g_buf, g_len, g_frames, g_bad);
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
    fcs_vis_link(&g_v, true, g_buf, g_len, g_frames, g_bad);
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
    /* no disagreement any more: the fault ends after FVS_HOLD_MS */
    (void)fcs_vis_peer(&g_v, 1u, &b); /* not fresh */
    for (k = 1; k < (int)FMS_STEPS(FVS_HOLD_MS); k++) {
        fcs_vis_step(&g_v, 0u, &g_nav);
        UT_ASSERT(flt(FVS_FLT_VOTE));
    }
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

/** A picture without obstacles. */
static void picture_none(void)
{
    rep_begin((uint8_t)(HAL_VIS_ST_VALID | HAL_VIS_ST_CAM_L | HAL_VIS_ST_CAM_R), 100u);
    rep_send();
    steps(4);
}

/** The picture at which a close sighting whose centre is d m away is believed when every picture
    is at FVS_CLOSE_CONF_ON: the fourth (3 pictures over 300 ms), and one more for each
    FVS_CLOSE_STEP_M the centre is inside FVS_SEE_M, at most FVS_CLOSE_EXTRA_N more. */
static int asked(float d)
{
    int e = (int)((FVS_SEE_M - d) / FVS_CLOSE_STEP_M);
    if (e < 0) e = 0;
    if (e > (int)FVS_CLOSE_EXTRA_N) e = (int)FVS_CLOSE_EXTRA_N;
    return (int)(FVS_CONFIRM_MS / FVS_PIC_MS) + 1 + e;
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

/* @verifies HLR-FCS-310 HLR-FCS-302 LLR-FCS-FVS-036 LLR-FCS-FVS-037 LLR-FCS-FVS-038 LLR-FCS-FVS-039 LLR-FCS-FVS-042 LLR-FCS-FVS-043 LLR-FCS-FVS-044 LLR-FCS-FVS-046 LLR-FCS-FVS-027 */
static void t_fvs_close(void)
{
    static const float dist[] = { 190.0f, 120.0f, 60.0f, 20.0f };
    const fcs_vis_trk_t *k;
    uint32_t ver;
    int i, j, need, nh;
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
       mission's false obstacle, at the confidence of a cell just confirmed): counted, never
       believed, however long it lasts */
    reset_way(90.0f);
    for (i = 0; i < 20; i++) picture_c(11u, 0.0f, 60.0f, (uint8_t)FVS_CLOSE_CONF_OFF);
    k = trk(11u);
    UT_ASSERT(k != NULL && k->close == 1u && k->hits == 20u);
    UT_EQ(g_v.set.n, 0u);
    /* the confirmation scales with how much nearer than expected: with the unit's confidence
       high, a sighting 190, 120, 60 or 20 m away is believed at the fourth picture, the fifth,
       the sixth, the sixth (pictures 100 ms apart) */
    UT_ASSERT(asked(dist[0]) == 4 && asked(dist[1]) == 5 && asked(dist[3]) == 4 + (int)FVS_CLOSE_EXTRA_N);
    for (j = 0; j < (int)UT_COUNT(dist); j++) {
        need = asked(dist[j]);
        reset_way(90.0f);
        for (i = 1; i < need; i++) {
            picture_c(12u, 0.0f, dist[j], 80u);
            UT_EQ(g_v.set.n, 0u);
        }
        picture_c(12u, 0.0f, dist[j], 80u);
        UT_EQ(g_v.set.n, 1u);
        k = trk(12u);
        UT_ASSERT(k != NULL && k->close == 1u);
        UT_EQ(k->need, (uint8_t)(FVS_CONFIRM_N + (uint32_t)(need - 4)));
        UT_EQ(k->wait_ms, FVS_CONFIRM_MS + (uint32_t)(need - 4) * FVS_PIC_MS);
    }
    /* the confidence asked is FVS_CLOSE_CONF_ON: pictures one point below count but do not make
       it believed (FVS_CLOSE_CONF_OFF is lower); the first at FVS_CLOSE_CONF_ON does */
    reset_way(90.0f);
    for (i = 0; i < 12; i++) picture_c(13u, 0.0f, 60.0f, (uint8_t)(FVS_CLOSE_CONF_ON - 1u));
    UT_EQ(g_v.set.n, 0u);
    UT_EQ(trk(13u)->hits, 12u);
    picture_c(13u, 0.0f, 60.0f, (uint8_t)FVS_CLOSE_CONF_ON);
    UT_EQ(g_v.set.n, 1u);
    /* the hysteresis of the confidence: toggling between FVS_CLOSE_CONF_ON and one point below,
       believed once, at the first picture at FVS_CLOSE_CONF_ON once enough have been counted, and
       kept whatever the confidence does after (nothing is believed and disbelieved in turn) */
    need = asked(60.0f);
    nh = ((need % 2) == 1) ? need : need + 1; /* odd pictures are at FVS_CLOSE_CONF_ON */
    reset_way(90.0f);
    ver = g_v.set.ver;
    for (i = 1; i < nh; i++) {
        picture_c(22u, 0.0f, 60.0f, (uint8_t)(((i % 2) == 1) ? FVS_CLOSE_CONF_ON : FVS_CLOSE_CONF_ON - 1u));
        UT_EQ(g_v.set.n, 0u);
    }
    picture_c(22u, 0.0f, 60.0f, (uint8_t)FVS_CLOSE_CONF_ON);
    UT_EQ(g_v.set.n, 1u);
    UT_EQ(g_v.set.ver, ver + 1u);
    for (i = 0; i < 20; i++) {
        picture_c(22u, 0.0f, 60.0f, (uint8_t)(((i % 2) == 0) ? FVS_CLOSE_CONF_ON - 1u : 30u));
        UT_EQ(g_v.set.n, 1u);
    }
    UT_EQ(g_v.set.ver, ver + 1u);
    /* toggling between FVS_CLOSE_CONF_ON and below FVS_CLOSE_CONF_OFF: each low picture starts
       the count again, never believed */
    reset_way(90.0f);
    for (i = 0; i < 30; i++) {
        picture_c(23u, 0.0f, 60.0f, (uint8_t)(((i % 2) == 0) ? FVS_CLOSE_CONF_ON : FVS_CLOSE_CONF_OFF - 1u));
        UT_ASSERT(trk(23u)->hits <= 1u);
    }
    UT_EQ(g_v.set.n, 0u);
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
    for (i = 0; i < asked(60.0f); i++) picture_c(20u, 0.0f, 60.0f, 80u);
    UT_EQ(g_v.set.n, 1u);
    for (i = 0; i < 4; i++) picture_c(21u, 0.0f, 64.0f, 50u);
    k = trk(21u);
    UT_ASSERT(k != NULL && k->close == 1u && k->box == 1u);
    UT_EQ(g_v.set.n, 1u);
}

/* ---- VISION FAIL ------------------------------------------------------------------------------ */

/* @verifies HLR-FCS-308 HLR-FCS-303 HLR-FCS-311 LLR-FCS-FVS-031 LLR-FCS-FVS-032 LLR-FCS-FVS-045 */
static void t_fvs_fail(void)
{
    uint32_t crc, frozen;
    uint8_t hits;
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
    /* valid pictures again: VISION FAIL ends once they have come at most FVS_FAIL_OK_MS apart for
       FVS_FAIL_CLEAR_MS (it has been on far longer than FVS_FAIL_MIN_ON_MS); the first picture
       is voted at the second step */
    for (k = 0; k < (int)(FVS_FAIL_CLEAR_MS / FVS_PIC_MS); k++) {
        picture(4u, 0.0f, 300.0f, 10.0f, 10.0f, 150.0f);
        UT_ASSERT(flt(FVS_FLT_FAIL));
    }
    picture(4u, 0.0f, 300.0f, 10.0f, 10.0f, 150.0f);
    UT_ASSERT(!flt(FVS_FLT_FAIL));
    /* silent again: the timeout has run after FVS_FAIL_MS, but VISION FAIL waits until it has
       been off FVS_FAIL_MIN_OFF_MS */
    UT_ASSERT(FVS_FAIL_MIN_OFF_MS >= FVS_FAIL_MS + 2u * FVS_PIC_MS);
    steps((int)FMS_STEPS(FVS_FAIL_MS) + 4);
    UT_ASSERT(g_v.invalid >= (azos_u16)FMS_STEPS(FVS_FAIL_MS));
    UT_ASSERT(!flt(FVS_FLT_FAIL));
    steps((int)FMS_STEPS(FVS_FAIL_MIN_OFF_MS) - (int)FMS_STEPS(FVS_FAIL_MS));
    UT_ASSERT(flt(FVS_FLT_FAIL));
    /* good pictures at once: on at least FVS_FAIL_MIN_ON_MS */
    for (k = 0; k < (int)(FVS_FAIL_MIN_ON_MS / FVS_PIC_MS) - 4; k++) {
        picture(4u, 0.0f, 300.0f, 10.0f, 10.0f, 150.0f);
        UT_ASSERT(flt(FVS_FLT_FAIL));
    }
    for (k = 0; k < 4; k++) picture(4u, 0.0f, 300.0f, 10.0f, 10.0f, 150.0f);
    UT_ASSERT(!flt(FVS_FLT_FAIL));
    /* the stale-data timeout: a unit stuck on one picture, still saying VALID, its reports new
       (message counter) and young by their age: VISION FAIL after FVS_FAIL_MS (here after the
       minimum off-time, which is longer), its obstacles not counted again */
    frozen = g_pic;
    hits = trk(4u)->hits;
    for (k = 0; k < (int)FMS_STEPS(FVS_FAIL_MIN_OFF_MS) + 1; k++) {
        rep_begin((uint8_t)(HAL_VIS_ST_VALID | HAL_VIS_ST_CAM_L | HAL_VIS_ST_CAM_R), 25u);
        rep_box(4u, 0.0f, 300.0f, 10.0f, 10.0f, 0.0f, 150.0f, 0u);
        g_rep.seq = frozen;
        rep_send();
        step();
    }
    UT_ASSERT(flt(FVS_FLT_FAIL));
    UT_ASSERT(!flt(FVS_FLT_LINK));
    UT_EQ(trk(4u)->hits, hits);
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

/* ---- A unit that starts again --------------------------------------------------------------- */

/** A report with this message counter and these status bits, a new picture dt_ms after the last,
    with the obstacles added by add (NULL: none): sent, received by the HAL. */
static void frame_at(uint32_t count, uint8_t status, uint32_t dt_ms, void (*add)(void))
{
    rep_begin(status, dt_ms);
    if (add != NULL) add();
    g_count = count - 1u;
    rep_send();
}

/** After the restart: another obstacle under the old number 4, 600 m east; the kept one, 300 m
    east, under the new number 7. */
static void add_after(void)
{
    rep_box(4u, 0.0f, 600.0f, 10.0f, 10.0f, 0.0f, 150.0f, 0u);
    rep_box(7u, 0.0f, 300.0f, 10.0f, 10.0f, 0.0f, 150.0f, 0u);
}

/**
 * @verifies HLR-FCS-364 HLR-FCS-300 HLR-FCS-303 LLR-FCS-FVS-006 LLR-FCS-FVS-049 LLR-FCS-FVS-050
 * A unit up for 5 million reports (35 h) with an obstacle kept under its number 4 goes silent for
 * 2 s and starts again, counting from 1: its first two reports are refused (counter not ahead),
 * the third is accepted and FLT_VIS_RESTART recorded; the valid report is used at the next step.
 * It numbers another obstacle 4 and the kept one 7: the old number confirms nothing (the new 4 is
 * kept only at its fourth picture, as a second obstacle) and the kept obstacle stays as it was,
 * the new 7 growing it by position. A unit back 0.2 s after its last report, a report every step:
 * accepted FVS_LINK_MS after the last accepted one and not sooner. A run broken by a missing
 * counter starts again. A frozen unit (one report again and again), one old report played again
 * and again, and two old reports in turn: never accepted, VISION FAIL comes.
 */
static void t_fvs_restart(void)
{
    const uint8_t both = (uint8_t)(HAL_VIS_ST_VALID | HAL_VIS_ST_CAM_L | HAL_VIS_ST_CAM_R | HAL_VIS_ST_ALIGN | HAL_VIS_ST_LIDAR);
    fcs_vis_box_t box0;
    uint32_t crc, last;
    int k, at;
    reset();
    steps(2);
    g_count = 5000000u;
    confirm(4u, 0.0f, 300.0f, 10.0f, 10.0f, 150.0f);
    UT_EQ(g_v.set.n, 1u);
    UT_EQ(trk(4u)->box, 1u);
    box0 = g_v.set.box[0];
    crc = g_v.set.crc;
    last = g_v.own.count;
    UT_ASSERT(last > 5000000u);
    steps(80);
    UT_ASSERT(flt(FVS_FLT_FAIL) && flt(FVS_FLT_LINK));
    /* it starts again: counter, frame counter and clock from 0 */
    g_pic = 0u;
    g_t_ms = 0u;
    for (k = 1; k <= 2; k++) {
        frame_at((uint32_t)k, both, 100u, add_after);
        steps(4);
        UT_EQ(g_v.flt.detail[FVS_FLT_REPORT], FVS_REF_COUNTER);
        UT_EQ(g_v.own.count, last);
        UT_ASSERT(!flt(FVS_FLT_RESTART));
        UT_EQ(trk(4u)->box, 1u);
    }
    frame_at(3u, both, 100u, add_after);
    step();
    UT_EQ(g_v.own.count, 3u);
    UT_ASSERT(flt(FVS_FLT_RESTART));
    UT_EQ(g_v.flt.detail[FVS_FLT_RESTART], 1u);
    step(); /* voted: used, as a new session */
    UT_EQ(g_v.invalid, 0u);
    UT_EQ(trk(4u)->box, 0u); /* the old number confirms nothing */
    UT_EQ(trk(4u)->hits, 1u);
    UT_EQ(trk(7u)->hits, 1u);
    UT_EQ(g_v.set.n, 1u);
    UT_EQ(g_v.set.crc, crc);
    steps(2);
    for (k = 4; k <= 5; k++) {
        frame_at((uint32_t)k, both, 100u, add_after);
        steps(4);
        UT_EQ(g_v.own.count, (uint32_t)k);
        UT_EQ(g_v.set.n, 1u);
    }
    frame_at(6u, both, 100u, add_after); /* the fourth picture since the restart */
    steps(4);
    UT_EQ(g_v.set.n, 2u);
    UT_EQ(trk(4u)->box, 2u);
    UT_EQ(trk(7u)->box, 1u); /* the kept obstacle, by position */
    UT_ASSERT(memcmp(&g_v.set.box[0].pos, &box0.pos, sizeof(box0.pos)) == 0);
    UT_NEAR(g_v.set.box[0].half_len, box0.half_len, 1e-6);
    UT_NEAR(g_v.set.box[0].half_wid, box0.half_wid, 1e-6);
    /* the restart fault is held FVS_HOLD_MS from the take-up, then ends */
    UT_ASSERT(flt(FVS_FLT_RESTART));
    for (k = 7; k < 7 + (int)(FVS_HOLD_MS / 100u); k++) {
        frame_at((uint32_t)k, both, 100u, add_after);
        steps(4);
    }
    UT_ASSERT(!flt(FVS_FLT_RESTART));
    /* back 0.2 s after its last report, a report every step: taken up FVS_LINK_MS after the last
       accepted one, not sooner */
    reset();
    steps(2);
    g_count = 70000u;
    for (k = 0; k < 8; k++) status_pic(both);
    last = g_v.own.count;
    UT_EQ(g_v.own_age, 3u); /* accepted at the first of its four steps */
    steps(5); /* 0.2 s after the last accepted report */
    at = -1;
    for (k = 1; k <= 30 && at < 0; k++) {
        frame_at((uint32_t)k, both, 25u, NULL);
        step();
        if (g_v.own.count != last) at = k;
    }
    printf("    back 0.2 s after its last report: taken up %d steps after it (%u ms), at its report %u\n", 8 + at,
           (unsigned)((8 + at) * 25), (unsigned)g_v.own.count);
    UT_EQ(8 + at, (int)FMS_STEPS(FVS_LINK_MS) + 1); /* the first step that finds the own report FVS_LINK_MS old */
    UT_EQ(g_v.own.count, (uint32_t)at);
    UT_EQ(g_v.flt.detail[FVS_FLT_RESTART], 1u);
    /* a run broken by a missing counter starts again: 1, 2, 4, 5, 6 is taken up at 6 */
    reset();
    steps(2);
    g_count = 70000u;
    for (k = 0; k < 8; k++) status_pic(both);
    last = g_v.own.count;
    steps(40);
    {
        static const uint32_t seq[] = { 1u, 2u, 4u, 5u, 6u };
        for (k = 0; k < (int)UT_COUNT(seq); k++) {
            UT_EQ(g_v.own.count, last);
            frame_at(seq[k], both, 25u, NULL);
            step();
        }
        UT_EQ(g_v.own.count, 6u);
    }
    /* a frozen unit: its last report again and again for 5 s */
    reset();
    steps(2);
    g_count = 70000u;
    for (k = 0; k < 8; k++) status_pic(both);
    last = g_v.own.count;
    for (k = 0; k < 200; k++) {
        g_frames++;
        step();
        UT_EQ(g_v.own.count, last);
        UT_EQ(g_v.flt.detail[FVS_FLT_REPORT], FVS_REF_COUNTER);
    }
    UT_ASSERT(flt(FVS_FLT_FAIL));
    UT_ASSERT(!flt(FVS_FLT_RESTART));
    UT_EQ(g_v.rs_n, 1u);
    /* one old report played again and again, then two old reports in turn */
    for (k = 0; k < 200; k++) {
        frame_at(1000u, both, 25u, NULL);
        step();
        UT_EQ(g_v.own.count, last);
    }
    for (k = 0; k < 200; k++) {
        frame_at(1000u + (uint32_t)(k % 2), both, 25u, NULL);
        step();
        UT_EQ(g_v.own.count, last);
        UT_ASSERT(g_v.rs_n <= 2u);
    }
    UT_ASSERT(flt(FVS_FLT_FAIL));
    UT_ASSERT(!flt(FVS_FLT_RESTART));
    UT_EQ(g_v.rs_seen, 0u);
}

/* ---- LIDAR FAIL ------------------------------------------------------------------------------- */

/* @verifies HLR-FCS-361 HLR-FCS-362 LLR-FCS-FVS-047 LLR-FCS-FVS-035 */
static void t_fvs_lidar_fail(void)
{
    const uint8_t both = (uint8_t)(HAL_VIS_ST_VALID | HAL_VIS_ST_CAM_L | HAL_VIS_ST_CAM_R | HAL_VIS_ST_ALIGN | HAL_VIS_ST_LIDAR);
    const uint8_t cams = (uint8_t)(HAL_VIS_ST_VALID | HAL_VIS_ST_CAM_L | HAL_VIS_ST_CAM_R | HAL_VIS_ST_ALIGN);
    const uint8_t lidar = (uint8_t)(HAL_VIS_ST_VALID | HAL_VIS_ST_LIDAR);
    fcs_vis_tlm_t t;
    uint32_t frozen;
    int k;
    reset();
    steps(2);
    for (k = 0; k < 20; k++) status_pic(both);
    UT_ASSERT(g_v.lid_seen);
    UT_EQ(g_v.flt.active, 0u);
    /* the lidar lost, the cameras on: LIDAR FAIL after FVS_FAIL_MS, VISION FAIL not */
    for (k = 0; k < (int)(FVS_FAIL_MS / FVS_PIC_MS); k++) {
        UT_ASSERT(!flt(FVS_FLT_LIDAR));
        status_pic(cams);
    }
    UT_ASSERT(flt(FVS_FLT_LIDAR));
    UT_ASSERT(!flt(FVS_FLT_FAIL));
    UT_EQ(g_v.flt.detail[FVS_FLT_LIDAR], cams);
    fcs_vis_tlm(&g_v, &t);
    UT_EQ(t.flags, FVS_TLM_SEEN | FVS_TLM_VALID | FVS_TLM_CAMS | FVS_TLM_LFAIL);
    /* back: LIDAR FAIL ends after FVS_FAIL_MIN_ON_MS from its start (longer than FVS_FAIL_CLEAR_MS) */
    UT_ASSERT(FVS_FAIL_MIN_ON_MS > FVS_FAIL_CLEAR_MS);
    for (k = 0; k < (int)(FVS_FAIL_MIN_ON_MS / FVS_PIC_MS) - 4; k++) {
        status_pic(both);
        UT_ASSERT(flt(FVS_FLT_LIDAR));
    }
    for (k = 0; k < 4; k++) status_pic(both);
    UT_ASSERT(!flt(FVS_FLT_LIDAR));
    /* the lidar alone (night): neither alert; the telemetry says lidar, not cameras */
    for (k = 0; k < (int)(FVS_FAIL_MIN_OFF_MS / FVS_PIC_MS) * 3; k++) status_pic(lidar);
    UT_EQ(g_v.flt.active, 0u);
    fcs_vis_tlm(&g_v, &t);
    UT_EQ(t.flags, FVS_TLM_SEEN | FVS_TLM_VALID | FVS_TLM_LIDAR);
    /* both lost: both alerts */
    for (k = 0; k < (int)(FVS_FAIL_MIN_OFF_MS / FVS_PIC_MS) + 1; k++) status_pic(0u);
    UT_ASSERT(flt(FVS_FLT_LIDAR));
    UT_ASSERT(flt(FVS_FLT_FAIL));
    fcs_vis_tlm(&g_v, &t);
    UT_EQ(t.flags, FVS_TLM_SEEN | FVS_TLM_FAIL | FVS_TLM_LFAIL);
    /* stale data: one picture again and again with the lidar bit: LIDAR FAIL stays */
    for (k = 0; k < (int)(FVS_FAIL_MIN_ON_MS / FVS_PIC_MS) + 1; k++) status_pic(both);
    UT_ASSERT(!flt(FVS_FLT_LIDAR));
    frozen = g_pic;
    for (k = 0; k < (int)FMS_STEPS(FVS_FAIL_MIN_OFF_MS) + 1; k++) {
        rep_begin(both, 25u);
        g_rep.seq = frozen;
        rep_send();
        step();
    }
    UT_ASSERT(flt(FVS_FLT_LIDAR));
    /* a unit without a lidar from its first report: LIDAR FAIL once it has talked FVS_START_MS */
    reset();
    for (k = 0; k < (int)FMS_STEPS(FVS_START_MS); k++) {
        if ((k % 4) == 0) {
            rep_begin(cams, 100u);
            rep_send();
        }
        step();
        UT_ASSERT(!flt(FVS_FLT_LIDAR));
    }
    steps(2);
    UT_ASSERT(flt(FVS_FLT_LIDAR));
    UT_ASSERT(!flt(FVS_FLT_FAIL));
    UT_ASSERT(!g_v.lid_seen);
    /* no unit: never */
    reset();
    steps((int)FMS_STEPS(FVS_START_MS) * 2);
    UT_EQ(g_v.flt.active, 0u);
}

/* ---- OBSTACLE AHEAD, telemetry ---------------------------------------------------------------- */

/* @verifies HLR-FCS-307 HLR-FCS-311 HLR-FCS-345 LLR-FCS-FVS-029 LLR-FCS-FVS-030 LLR-FCS-FVS-034 LLR-FCS-FVS-045
 *           LLR-FCS-FVS-047 LLR-FCS-FVS-024 LLR-FCS-FVS-025 */
static void t_fvs_ahead(void)
{
    const float side = -10.0f - FVS_AHEAD_D_M; /* east of the aircraft where the inflated box ends */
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
    UT_ASSERT(flt(FVS_FLT_AHEAD));                   /* latched */
    /* beside it: the track 1 m inside FVS_AHEAD_D_M sets ahead; it goes on until the track is
       FVS_AHEAD_HYST_M farther */
    nav_at(0.0f, side + 1.0f, 100.0f, 30.0f, 0.0f);
    step();
    UT_ASSERT(g_v.ahead);
    nav_at(0.0f, side - 1.0f, 100.0f, 30.0f, 0.0f);
    step();
    UT_ASSERT(g_v.ahead);
    nav_at(0.0f, side - FVS_AHEAD_HYST_M - 1.0f, 100.0f, 30.0f, 0.0f);
    step();
    UT_ASSERT(!g_v.ahead);
    nav_at(0.0f, side - 1.0f, 100.0f, 30.0f, 0.0f);
    step();
    UT_ASSERT(!g_v.ahead);
    /* above its top: the same with the height */
    nav_at(0.0f, 0.0f, 150.0f + FVS_AHEAD_H_M - 1.0f, 30.0f, 0.0f);
    step();
    UT_ASSERT(g_v.ahead);
    nav_at(0.0f, 0.0f, 150.0f + FVS_AHEAD_H_M + 1.0f, 30.0f, 0.0f);
    step();
    UT_ASSERT(g_v.ahead);
    nav_at(0.0f, 0.0f, 150.0f + FVS_AHEAD_H_M + FVS_AHEAD_HYST_M + 1.0f, 30.0f, 0.0f);
    step();
    UT_ASSERT(!g_v.ahead);
    nav_at(0.0f, 0.0f, 150.0f + FVS_AHEAD_H_M + 1.0f, 30.0f, 0.0f);
    step();
    UT_ASSERT(!g_v.ahead);
    /* 20 m short of it: the ground speed with FVS_AHEAD_V_HYST */
    nav_at(270.0f, 0.0f, 100.0f, FVS_AHEAD_V + 0.5f, 0.0f);
    step();
    UT_ASSERT(g_v.ahead);
    nav_at(270.0f, 0.0f, 100.0f, FVS_AHEAD_V - 0.5f, 0.0f);
    step();
    UT_ASSERT(g_v.ahead);
    nav_at(270.0f, 0.0f, 100.0f, FVS_AHEAD_V - FVS_AHEAD_V_HYST - 0.5f, 0.0f);
    step();
    UT_ASSERT(!g_v.ahead);
    nav_at(270.0f, 0.0f, 100.0f, FVS_AHEAD_V - 0.5f, 0.0f);
    step();
    UT_ASSERT(!g_v.ahead);
    /* the look ahead: 475 m to the inflated box at 30 m/s is 15.8 s, beyond FVS_AHEAD_S but within
       it plus FVS_AHEAD_HYST_S; 525 m (17.5 s) beyond both */
    UT_ASSERT(475.0f > 30.0f * FVS_AHEAD_S && 475.0f < 30.0f * (FVS_AHEAD_S + FVS_AHEAD_HYST_S));
    UT_ASSERT(525.0f > 30.0f * (FVS_AHEAD_S + FVS_AHEAD_HYST_S));
    nav_at(0.0f, 0.0f, 100.0f, 30.0f, 0.0f);
    step();
    UT_ASSERT(g_v.ahead);
    nav_at(-200.0f, 0.0f, 100.0f, 30.0f, 0.0f);
    step();
    UT_ASSERT(g_v.ahead);
    nav_at(-250.0f, 0.0f, 100.0f, 30.0f, 0.0f);
    step();
    UT_ASSERT(!g_v.ahead);
    nav_at(-200.0f, 0.0f, 100.0f, 30.0f, 0.0f);
    step();
    UT_ASSERT(!g_v.ahead);
    /* the latch: OBSTACLE AHEAD on at once; a condition of one step keeps it FVS_AHEAD_MIN_ON_MS */
    reset();
    steps(2);
    confirm(4u, 300.0f, 0.0f, 10.0f, 10.0f, 150.0f);
    UT_ASSERT(!flt(FVS_FLT_AHEAD));
    nav_at(0.0f, 0.0f, 100.0f, 30.0f, 0.0f);
    step();
    UT_ASSERT(flt(FVS_FLT_AHEAD));
    nav_at(0.0f, 0.0f, 100.0f, 0.0f, 30.0f);
    UT_ASSERT(FVS_AHEAD_MIN_ON_MS > FVS_AHEAD_HOLD_MS);
    for (k = 1; k < (int)FMS_STEPS(FVS_AHEAD_MIN_ON_MS); k++) {
        step();
        UT_ASSERT(flt(FVS_FLT_AHEAD));
    }
    step();
    UT_ASSERT(!flt(FVS_FLT_AHEAD));
    UT_EQ(g_v.told[0], 1u);
    /* the FMS avoiding an obstacle not told at once: not on before it has been off
       FVS_AHEAD_MIN_OFF_MS (an obstacle it gives beyond the kept ones counts as not told) */
    g_avoid = true;
    g_avoid_box = 7u;
    for (k = 1; k < (int)FMS_STEPS(FVS_AHEAD_MIN_OFF_MS); k++) {
        step();
        UT_ASSERT(!flt(FVS_FLT_AHEAD));
    }
    step();
    UT_ASSERT(flt(FVS_FLT_AHEAD));
    /* on longer than FVS_AHEAD_MIN_ON_MS: it ends FVS_AHEAD_HOLD_MS after its condition */
    steps((int)FMS_STEPS(FVS_AHEAD_MIN_ON_MS));
    g_avoid = false;
    for (k = 1; k < (int)FMS_STEPS(FVS_AHEAD_HOLD_MS); k++) {
        step();
        UT_ASSERT(flt(FVS_FLT_AHEAD));
    }
    step();
    UT_ASSERT(!flt(FVS_FLT_AHEAD));
    /* the same obstacle ahead again, and the FMS planning round it again: told, not on again.
       Before HLR-FCS-345 it came on again here, and the CAS off-delay (HLR-FCS-336) could not hide
       it: the off-delay is shorter than the minimum off-time, so a repeat comes after the caution
       has left the crew's list, as a new caution with its voice */
    UT_ASSERT(((double)CAS_OFF_DELAY * 2.0 * (double)AZOS_MINOR_US / 1000.0) < (double)FVS_AHEAD_MIN_OFF_MS);
    steps((int)FMS_STEPS(FVS_AHEAD_MIN_OFF_MS));
    nav_at(0.0f, 0.0f, 100.0f, 30.0f, 0.0f);
    g_avoid = true;
    g_avoid_box = 0u;
    for (k = 0; k < (int)FMS_STEPS(FVS_AHEAD_MIN_ON_MS); k++) {
        step();
        UT_ASSERT(g_v.ahead);
        UT_ASSERT(!flt(FVS_FLT_AHEAD));
    }
    /* ... nor when its box grows */
    picture(4u, 300.0f, 0.0f, 10.0f, 25.0f, 160.0f);
    UT_EQ(g_v.set.n, 1u);
    UT_ASSERT(g_v.set.box[0].half_wid > 20.0f);
    steps(8);
    UT_ASSERT(!flt(FVS_FLT_AHEAD));
    /* a new obstacle ahead, beyond the first (both ahead): on, the new one given */
    g_avoid = false;
    confirm(5u, 400.0f, 0.0f, 10.0f, 10.0f, 150.0f);
    UT_EQ(g_v.set.n, 2u);
    step();
    UT_ASSERT(g_v.ahead);
    UT_ASSERT(flt(FVS_FLT_AHEAD));
    UT_EQ(g_v.told[1], 1u);
    /* forgotten, the first's mark goes with it: the last kept moves into its place, told */
    nav_at(0.0f, 0.0f, 100.0f, 0.0f, 30.0f);
    steps((int)FMS_STEPS(FVS_AHEAD_MIN_ON_MS) + (int)FMS_STEPS(FVS_AHEAD_HOLD_MS) + 1);
    UT_ASSERT(!flt(FVS_FLT_AHEAD));
    nav_at(300.0f + FVS_KEEP_M + 50.0f, 0.0f, 100.0f, 0.0f, 30.0f); /* the first beyond FVS_KEEP_M, the second not */
    step();
    UT_EQ(g_v.set.n, 1u);
    UT_EQ(g_v.told[0], 1u);
    UT_EQ(g_v.told[1], 0u);
    /* an obstacle left out of the map: on; FVS_FLT_FULL while any is */
    steps((int)FMS_STEPS(FVS_AHEAD_MIN_OFF_MS));
    g_out = 2u;
    step();
    UT_ASSERT(flt(FVS_FLT_AHEAD));
    UT_ASSERT(flt(FVS_FLT_FULL));
    UT_EQ(g_v.flt.detail[FVS_FLT_FULL], 2u);
    UT_EQ(g_v.out_told, 2u);
    g_out = 0u;
    step();
    UT_ASSERT(!flt(FVS_FLT_FULL));
    UT_ASSERT(flt(FVS_FLT_AHEAD));
    UT_EQ(g_v.out_told, 0u);
}

/* ---- A detection toggling at the thresholds --------------------------------------------------- */

/* @verifies HLR-FCS-311 HLR-FCS-307 HLR-FCS-308 HLR-FCS-310 LLR-FCS-FVS-030 LLR-FCS-FVS-032 LLR-FCS-FVS-034 LLR-FCS-FVS-044 LLR-FCS-FVS-045 */
static void t_fvs_toggle(void)
{
    const float side = -10.0f - FVS_AHEAD_D_M;
    uint32_t ver;
    int k, c, raw_up, alert_up;
    bool raw, alert;
    /* the track passes a kept box at the edge of the test, in and out (beyond the hysteresis)
       every second for a minute: ahead comes and goes 30 times, the caution once */
    reset();
    steps(2);
    confirm(4u, 300.0f, 0.0f, 10.0f, 10.0f, 150.0f);
    raw = false;
    alert = false;
    raw_up = 0;
    alert_up = 0;
    for (k = 0; k < (int)FMS_STEPS(60000u); k++) {
        bool in = ((k / (int)FMS_STEPS(1000u)) % 2) == 0;
        nav_at(0.0f, in ? side + 1.0f : side - FVS_AHEAD_HYST_M - 1.0f, 100.0f, 30.0f, 0.0f);
        step();
        if (g_v.ahead && !raw) raw_up++;
        if (flt(FVS_FLT_AHEAD) && !alert) alert_up++;
        raw = g_v.ahead;
        alert = flt(FVS_FLT_AHEAD);
    }
    UT_EQ(raw_up, 30);
    UT_EQ(alert_up, 1);
    /* the track dithering half a metre about the edge every step: ahead itself sets once */
    reset();
    steps(2);
    confirm(4u, 300.0f, 0.0f, 10.0f, 10.0f, 150.0f);
    raw = false;
    raw_up = 0;
    for (k = 0; k < (int)FMS_STEPS(10000u); k++) {
        nav_at(0.0f, side + (((k % 2) == 0) ? 0.5f : -0.5f), 100.0f, 30.0f, 0.0f);
        step();
        if (g_v.ahead && !raw) raw_up++;
        raw = g_v.ahead;
    }
    UT_EQ(raw_up, 1);
    /* the unit's reports failing and recovering at the timeout: a second of silence, then half
       a second of pictures, for half a minute: the timeout runs out 18 times, VISION FAIL comes
       once and stays */
    reset();
    steps(2);
    confirm(4u, 0.0f, 300.0f, 10.0f, 10.0f, 150.0f);
    raw = false;
    alert = false;
    raw_up = 0;
    alert_up = 0;
    for (c = 0; c < 18; c++) {
        for (k = 0; k < (int)FMS_STEPS(FVS_FAIL_MS) + 4; k++) {
            step();
            if ((g_v.invalid >= (azos_u16)FMS_STEPS(FVS_FAIL_MS)) && !raw) raw_up++;
            if (flt(FVS_FLT_FAIL) && !alert) alert_up++;
            raw = g_v.invalid >= (azos_u16)FMS_STEPS(FVS_FAIL_MS);
            alert = flt(FVS_FLT_FAIL);
        }
        for (k = 0; k < 5; k++) picture(4u, 0.0f, 300.0f, 10.0f, 10.0f, 150.0f);
        raw = false;
    }
    UT_EQ(raw_up, 18);
    UT_EQ(alert_up, 1);
    UT_ASSERT(flt(FVS_FLT_FAIL));
    /* a close sighting 60 m ahead (top 20 m), the aircraft 10 m up moving at 5 m/s towards it:
       three pictures of it (confidence FVS_CLOSE_CONF_ON, one below, FVS_CLOSE_CONF_ON) and three
       without, for 40 s. It is believed once: the kept set changes once (the flight management
       plans again only when it changes) and OBSTACLE AHEAD comes once */
    reset_way(90.0f);
    nav_at(0.0f, 0.0f, 10.0f, 0.0f, 5.0f);
    ver = g_v.set.ver;
    alert = false;
    alert_up = 0;
    for (c = 0; c < 67; c++) {
        picture_c(24u, 0.0f, 60.0f, (uint8_t)FVS_CLOSE_CONF_ON);
        picture_c(24u, 0.0f, 60.0f, (uint8_t)(FVS_CLOSE_CONF_ON - 1u));
        picture_c(24u, 0.0f, 60.0f, (uint8_t)FVS_CLOSE_CONF_ON);
        if (flt(FVS_FLT_AHEAD) && !alert) alert_up++;
        alert = flt(FVS_FLT_AHEAD);
        for (k = 0; k < 3; k++) {
            picture_none();
            if (flt(FVS_FLT_AHEAD) && !alert) alert_up++;
            alert = flt(FVS_FLT_AHEAD);
        }
    }
    UT_EQ(g_v.set.n, 1u);
    UT_EQ(g_v.set.ver, ver + 1u);
    UT_EQ(alert_up, 1);
    /* one beside the heading (expected) seen for three pictures and gone for longer than
       FVS_DROP_MS, again and again: forgotten each time, never believed, nothing changes */
    reset_way(90.0f);
    ver = g_v.set.ver;
    for (c = 0; c < 20; c++) {
        for (k = 0; k < 3; k++) picture_c(25u, 212.0f, 212.0f, 80u);
        for (k = 0; k < (int)(FVS_DROP_MS / FVS_PIC_MS) + 1; k++) picture_none();
    }
    UT_EQ(g_v.set.n, 0u);
    UT_EQ(g_v.set.ver, ver);
    UT_ASSERT(!flt(FVS_FLT_AHEAD));
}

/* @verifies HLR-FCS-309 HLR-FCS-362 LLR-FCS-FVS-035 LLR-FCS-FVS-033 */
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
    /* the sensors the last report says are available */
    status_pic((uint8_t)(HAL_VIS_ST_VALID | HAL_VIS_ST_CAM_L | HAL_VIS_ST_CAM_R | HAL_VIS_ST_ALIGN | HAL_VIS_ST_LIDAR));
    fcs_vis_tlm(&g_v, &t);
    UT_EQ(t.flags, FVS_TLM_SEEN | FVS_TLM_VALID | FVS_TLM_CAMS | FVS_TLM_LIDAR);
    status_pic((uint8_t)(HAL_VIS_ST_VALID | HAL_VIS_ST_LIDAR));
    fcs_vis_tlm(&g_v, &t);
    UT_EQ(t.flags, FVS_TLM_SEEN | FVS_TLM_VALID | FVS_TLM_LIDAR);
    status_pic((uint8_t)(HAL_VIS_ST_VALID | HAL_VIS_ST_CAM_L | HAL_VIS_ST_CAM_R));
    fcs_vis_tlm(&g_v, &t);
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
        { "sensed obstacles: a version 1 report refused", t_fvs_version },
        { "sensed obstacles: lane message codec", t_fvs_codec },
        { "sensed obstacles: vote of the lanes' messages", t_fvs_vote },
        { "sensed obstacles: persistence before keeping", t_fvs_confirm },
        { "sensed obstacles: implausible ones refused", t_fvs_plausible },
        { "sensed obstacles: kept boxes only grow", t_fvs_grow },
        { "sensed obstacles: a first sighting much nearer than expected", t_fvs_close },
        { "sensed obstacles: full set, forgotten far behind", t_fvs_full_far },
        { "sensed obstacles: VISION FAIL keeps what is kept", t_fvs_fail },
        { "sensed obstacles: a unit that starts again", t_fvs_restart },
        { "sensed obstacles: LIDAR FAIL", t_fvs_lidar_fail },
        { "sensed obstacles: OBSTACLE AHEAD", t_fvs_ahead },
        { "sensed obstacles: a detection toggling at the thresholds", t_fvs_toggle },
        { "sensed obstacles: telemetry", t_fvs_tlm },
        { "sensed obstacles: parameters", t_fvs_params },
    };
    (void)ut_run("Sensed obstacles in the lanes", cases, UT_COUNT(cases));
}
