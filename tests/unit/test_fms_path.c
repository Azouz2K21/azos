/**
 * @file test_fms_path.c
 * @brief Unit tests of the flight management over obstacles (apps/fcs/src/fcs_fms_path.c and its
 *        use in fcs_fms.c): the obstacle list with the route (wait, check, agreement), the path
 *        flown (the route itself without obstacles, a planned path round them), no path, the FMS's
 *        own hover holds, the re-plans, the proximity monitor, the go-around check, the climb
 *        hold and steep descent, and the path in the telemetry.
 */
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "fcs_internal.h"
#include "geo_ut.h"
#include "obst_icd.h"
#include "ut.h"

void suite_fms_path(void);

/* ---- Helpers --------------------------------------------------------------------------------- */

static hal_route_t g_r;
static hal_obstacles_t g_o;
static fcs_fms_t g_f;
static fcs_fms_in_t g_in;
static fcs_fms_out_t g_out;

/** Start a route: upload number, reference point of the unit tests (geo_ut.h), elevation 0. */
static void r_begin(uint32_t id)
{
    memset(&g_r, 0, sizeof(g_r));
    g_r.id = id;
    g_r.ref = ut_ref();
}

/** A waypoint north and east of the reference point (m), uploaded as a WGS-84 position. */
static void r_add(float n, float e, float alt, float spd, uint8_t type)
{
    ut_wpt(&g_r.wpt[g_r.n], n, e, alt, spd, type);
    g_r.n++;
}

static void r_seal(void)
{
    g_r.crc = fcs_fms_route_crc(&g_r);
}

/** The route used by most cases: east along north 0 to a landing point 4 km away. */
static void r_east(uint32_t id)
{
    r_begin(id);
    r_add(0.0f, 2000.0f, 100.0f, 30.0f, HAL_WPT_FLYBY);
    r_add(0.0f, 4000.0f, 0.0f, 20.0f, HAL_WPT_LAND);
    r_seal();
}

/** Start an obstacle list under an upload number. */
static void o_begin(uint32_t id)
{
    memset(&g_o, 0, sizeof(g_o));
    g_o.id = id;
}

static void o_box(float n, float e, float hl, float hw, float hdg, float top)
{
    hal_obst_t *b = &g_o.obst[g_o.n];
    b->kind = (uint8_t)HAL_OBST_BOX;
    b->n = n;
    b->e = e;
    b->half_len = hl;
    b->half_wid = hw;
    b->hdg_deg = hdg;
    b->top = top;
    g_o.n++;
}

static void o_cyl(float n, float e, float r, float top)
{
    hal_obst_t *b = &g_o.obst[g_o.n];
    b->kind = (uint8_t)HAL_OBST_CYLINDER;
    b->n = n;
    b->e = e;
    b->half_len = r;
    b->half_wid = r;
    b->top = top;
    g_o.n++;
}

static void o_seal(void)
{
    g_o.crc = obst_icd_crc(&g_o);
}

/** A clean FMS reading routes and obstacle lists, no peers, airborne at the origin, 100 m, still. */
static void fms_reset(void)
{
    memset(&g_f, 0, sizeof(g_f));
    memset(&g_in, 0, sizeof(g_in));
    g_in.pos = ut_ref();
    g_in.pos_ok = true;
    g_in.route = &g_r;
    g_in.route_rd = true;
    g_in.obst = &g_o;
    g_in.obst_rd = true;
    g_in.obst_sup = true;
    g_in.nav_ok = true;
    g_in.agl_ok = true;
    g_in.alt = 100.0f;
    g_in.agl = 100.0f;
}

/** The aircraft north and east of the reference point (m), given as a WGS-84 position. */
static void put(float n, float e, float alt)
{
    g_in.pos = ut_geo(n, e);
    g_in.upos_n = n; /* the step computes these from the position; set for the functions called alone */
    g_in.upos_e = e;
    g_in.pos_n = n;
    g_in.pos_e = e;
    g_in.alt = alt;
    g_in.agl = alt;
}

static void steps(int n)
{
    int i;
    for (i = 0; i < n; i++) fcs_fms_step(&g_f, &g_in, &g_out);
}

/** Step until the path state leaves PLANNING (at most 4000 steps); returns the steps taken. */
static int until_planned(void)
{
    int n = 0;
    do {
        steps(1);
        n++;
    } while (g_f.pstate == PATH_PLANNING && n < 4000);
    return n;
}

static bool flt(fcs_fms_flt_t code)
{
    return (g_f.flt.active & (1u << code)) != 0u;
}

static fcs_pt_t pt(float n, float e)
{
    fcs_pt_t q;
    q.n = n;
    q.e = e;
    return q;
}

/** No leg of the path flown, from its start, crosses the inflated obstacle k of the map. */
static bool path_clear_of(uint8_t k)
{
    uint32_t ops = 0u;
    fcs_pt_t a = g_f.path_start;
    uint8_t i;
    bool clear = true;
    for (i = 0u; i < g_f.np; i++) {
        fcs_pt_t b = pt(g_f.pt[i].n, g_f.pt[i].e);
        if (fcs_obst_seg_hits(&g_f.map.p[k], a, b, &ops)) clear = false;
        a = b;
    }
    return clear;
}

/* ---- Obstacle list ---------------------------------------------------------------------------- */

/* The list checked by the FMS is sealed with the same CRC function as the simulator's uplink, and
   the reference vectors of docs/icd/avionics-buses.md section 3 hold.
 * @verifies HLR-FCS-140 LLR-FCS-FMP-003 LLR-FCS-FMP-010 */
static void t_fmp_crc_vectors(void)
{
    o_begin(1u);
    UT_EQ(obst_icd_crc(&g_o), 0xFB42DEADu);
    o_begin(7u);
    o_box(100.0f, -50.0f, 20.0f, 2.5f, 45.0f, 60.0f);
    g_o.obst[0].group = 3u;
    o_cyl(-300.5f, 400.25f, 15.0f, 120.0f);
    g_o.obst[1].bottom = 10.0f;
    o_seal();
    UT_EQ(g_o.crc, 0x3FEDBE6Du);
    /* the FMS takes that list with route 7 */
    fms_reset();
    r_east(7u);
    until_planned();
    UT_EQ(g_f.ob_stat, OBST_ICD_OK);
    UT_ASSERT(g_f.map_ok);
    UT_EQ(g_f.map_id, 7u);
    UT_EQ(g_f.map_crc, 0x3FEDBE6Du);
    UT_EQ(g_f.map.n, 2u);
    UT_EQ(g_f.pstate, PATH_READY);
    UT_ASSERT(g_f.avail);
}

/* Without an obstacle the path is the route as uploaded, and the FMS flies exactly as it does
   when the HAL reads no obstacle list.
 * @verifies HLR-FCS-140 HLR-FCS-146 LLR-FCS-FMP-007 LLR-FCS-FMP-010 LLR-FCS-FMP-015 LLR-FCS-FMP-016
             LLR-FCS-FMP-017 LLR-FCS-FMS-005 LLR-FCS-FMS-044 LLR-FCS-FMS-048 LLR-FCS-FMS-075 */
static void t_fmp_route_as_path(void)
{
    static fcs_fms_t f0;
    static fcs_fms_in_t in0;
    fcs_fms_out_t out0;
    uint8_t i;
    int k;
    fms_reset();
    r_east(3u);
    o_begin(3u);
    o_seal();
    g_in.obst_rd = false; /* the list follows the route */
    steps(1);
    UT_ASSERT(g_f.loaded);
    UT_EQ(g_f.pstate, PATH_PLANNING);
    UT_EQ(g_f.np, 0u);
    UT_ASSERT(!g_f.avail);
    UT_EQ(g_f.tlm.path_state, PATH_PLANNING);
    g_in.obst_rd = true;
    steps(1);
    UT_EQ(g_f.pstate, PATH_READY);
    UT_ASSERT(g_f.map_ok);
    UT_EQ(g_f.map.n, 0u);
    UT_EQ(g_f.np, g_r.n);
    UT_EQ(g_f.path_crc, g_r.crc);
    for (i = 0u; i < g_r.n; i++) {
        UT_EQ(g_f.pt[i].wpt, i);
        UT_EQ(g_f.pt[i].flags, 0u);
        UT_ASSERT(fcs_geo_same(g_f.gpt[i], g_r.wpt[i].pos));
        UT_NEAR(g_f.pt[i].alt, (double)g_r.wpt[i].alt_cm * 0.01, 1e-3);
    }
    UT_ASSERT(g_f.avail);
    UT_EQ(g_f.flt.active, 0u);
    /* the same flight without obstacle support: the same commands, step for step */
    memset(&f0, 0, sizeof(f0));
    in0 = g_in;
    in0.obst_sup = false;
    in0.obst = NULL;
    in0.obst_rd = false;
    fcs_fms_step(&f0, &in0, &out0);
    fcs_fms_step(&f0, &in0, &out0);
    g_in.engaged = true;
    in0.engaged = true;
    for (k = 0; k < 800; k++) {
        put(0.0f, 0.75f * (float)k, 100.0f);
        g_in.ve = 30.0f;
        g_in.fwd = true;
        in0.pos = g_in.pos;
        in0.ve = g_in.ve;
        in0.fwd = true;
        in0.alt = g_in.alt;
        in0.agl = g_in.agl;
        fcs_fms_step(&g_f, &g_in, &g_out);
        fcs_fms_step(&f0, &in0, &out0);
        UT_EQ(g_f.phase, f0.phase);
        UT_EQ(g_f.to, f0.to);
        UT_ASSERT(memcmp(&g_f.cmd, &f0.cmd, sizeof(f0.cmd)) == 0);
        UT_ASSERT(memcmp(&g_out, &out0, sizeof(out0)) == 0);
    }
    UT_ASSERT(g_f.started && g_f.cmd.lat);
}

/* The FMS waits for the list of the loaded route: none after 3 s is reported and leaves no path;
   another route's list does not count.
 * @verifies HLR-FCS-140 HLR-FCS-147 LLR-FCS-FMP-012 LLR-FCS-FMP-026 */
static void t_fmp_wait(void)
{
    const int w = (int)FMS_STEPS(PLN_OBST_WAIT_MS);
    fms_reset();
    r_east(4u);
    o_begin(4u);
    o_seal();
    g_in.obst_rd = false;
    steps(w - 1);
    UT_ASSERT(!flt(FMS_FLT_OBST_MISSING));
    UT_EQ(g_f.pstate, PATH_PLANNING);
    steps(1);
    UT_ASSERT(flt(FMS_FLT_OBST_MISSING));
    UT_EQ(g_f.pstate, PATH_FAILED);
    UT_EQ(g_f.tlm.path_state, PATH_FAILED);
    UT_ASSERT(!g_f.avail);
    /* the list of another upload */
    g_o.id = 99u;
    o_seal();
    g_in.obst_rd = true;
    steps(5);
    UT_ASSERT(flt(FMS_FLT_OBST_MISSING));
    UT_ASSERT(!g_f.avail);
    /* the route's own list */
    g_o.id = 4u;
    o_seal();
    steps(1);
    UT_ASSERT(!flt(FMS_FLT_OBST_MISSING));
    UT_EQ(g_f.pstate, PATH_READY);
    UT_ASSERT(g_f.avail);
}

/* A refused list is a fault and leaves the list in use unchanged.
 * @verifies HLR-FCS-140 LLR-FCS-FMP-001 LLR-FCS-FMP-003 LLR-FCS-FMP-004 */
static void t_fmp_refused(void)
{
    uint32_t good;
    fms_reset();
    r_east(5u);
    o_begin(5u);
    o_cyl(3000.0f, 3000.0f, 20.0f, 50.0f);
    o_seal();
    good = g_o.crc;
    until_planned();
    UT_EQ(g_f.pstate, PATH_READY);
    UT_EQ(g_f.map_crc, good);
    /* CRC wrong */
    g_o.crc ^= 1u;
    steps(1);
    UT_ASSERT(flt(FMS_FLT_OBST_CRC));
    UT_ASSERT(!flt(FMS_FLT_OBST_VALUE));
    UT_EQ(g_f.map_crc, good);
    UT_EQ(g_f.pstate, PATH_READY);
    UT_ASSERT(g_f.avail);
    /* an obstacle of no size (the second) */
    o_cyl(-3000.0f, 3000.0f, 20.0f, 50.0f);
    g_o.obst[1].half_len = 0.0f;
    o_seal();
    steps(1);
    UT_ASSERT(!flt(FMS_FLT_OBST_CRC));
    UT_ASSERT(flt(FMS_FLT_OBST_VALUE));
    UT_EQ(g_f.flt.detail[FMS_FLT_OBST_VALUE], 1u);
    UT_EQ(g_f.map_crc, good);
    UT_EQ(g_f.map.n, 1u);
    /* the good list again */
    g_o.n = 1u;
    memset(&g_o.obst[1], 0, sizeof(g_o.obst[1]));
    o_seal();
    UT_EQ(g_o.crc, good);
    steps(1);
    UT_ASSERT(!flt(FMS_FLT_OBST_CRC) && !flt(FMS_FLT_OBST_VALUE));
    UT_EQ(g_f.pstate, PATH_READY);
}

/* The lanes must hold the same list before it is used.
 * @verifies HLR-FCS-140 LLR-FCS-FMP-010 LLR-FCS-FMP-011 */
static void t_fmp_agree(void)
{
    const int a = (int)FMS_STEPS(FMS_AGREE_MS);
    fms_reset();
    r_east(6u);
    o_begin(6u);
    o_seal();
    g_in.n_eq = 2u;
    g_in.eq_lane[0] = 1u;
    g_in.eq_lane[1] = 2u;
    g_in.eq_ob_id[0] = 6u;
    g_in.eq_ob_id[1] = 6u;
    g_in.eq_ob_crc[0] = g_o.crc;
    g_in.eq_ob_crc[1] = g_o.crc ^ 1u; /* lane C holds another list */
    steps(a - 1);
    UT_ASSERT(!g_f.map_ok);
    UT_EQ(g_f.pstate, PATH_PLANNING);
    UT_ASSERT(!flt(FMS_FLT_OBST_MISMATCH));
    steps(1);
    UT_ASSERT(flt(FMS_FLT_OBST_MISMATCH));
    UT_EQ(g_f.flt.detail[FMS_FLT_OBST_MISMATCH], 1u << 2);
    /* lane C refused it */
    g_in.eq_ob_crc[1] = g_o.crc;
    g_in.eq_ob_stat[1] = (uint8_t)OBST_ICD_E_CRC;
    steps(1);
    UT_ASSERT(!g_f.map_ok);
    UT_ASSERT(flt(FMS_FLT_OBST_MISMATCH));
    /* all agree */
    g_in.eq_ob_stat[1] = (uint8_t)OBST_ICD_OK;
    steps(1);
    UT_ASSERT(g_f.map_ok);
    UT_ASSERT(!flt(FMS_FLT_OBST_MISMATCH));
    UT_EQ(g_f.pstate, PATH_READY);
}

/* ---- Path ------------------------------------------------------------------------------------- */

/* A wall too tall to climb over across the route: the FMS plans round it over several steps, flies
   the path planned and sends it page by page.
 * @verifies HLR-FCS-141 HLR-FCS-142 HLR-FCS-144 HLR-FCS-146 LLR-FCS-FMP-005 LLR-FCS-FMP-006
             LLR-FCS-FMP-008 LLR-FCS-FMP-013 LLR-FCS-FMP-026 LLR-FCS-FMS-072 LLR-FCS-FMS-046 */
static void t_fmp_round_wall(void)
{
    static fcs_plan_pt_t got[PLN_PATH_MAX];
    const int hold = (int)FMS_STEPS(PLN_TLM_HOLD_MS);
    uint32_t seen = 0u;
    uint32_t pages;
    bool avoid = false;
    uint8_t i, p0;
    int k, n;
    fms_reset();
    r_east(8u);
    o_begin(8u);
    o_box(0.0f, 1000.0f, 300.0f, 2.0f, 0.0f, 400.0f);
    o_seal();
    n = until_planned();
    UT_EQ(g_f.pstate, PATH_READY);
    UT_ASSERT(n < 4000);
    UT_ASSERT(g_f.plan.steps >= 1u);
    UT_ASSERT(g_f.avail);
    UT_ASSERT(g_f.np > g_r.n);
    UT_EQ(g_f.path_crc, g_f.plan.crc);
    UT_ASSERT(g_f.path_crc != g_r.crc);
    UT_EQ(g_f.pt[g_f.np - 1u].type, HAL_WPT_LAND);
    UT_EQ(g_f.pt[g_f.np - 1u].wpt, 1u);
    UT_NEAR(g_f.pt[g_f.np - 1u].e, 4000.0, 0.02);
    for (i = 0u; i < g_f.np; i++) {
        if ((g_f.pt[i].flags & PLN_F_AVOID) != 0u) avoid = true;
    }
    UT_ASSERT(avoid);
    UT_ASSERT(path_clear_of(0u));
    UT_NEAR(g_f.path_start.n, 0.0, 1e-6);
    UT_NEAR(g_f.rem[0], g_f.rem[1] + g_f.len[1], 1e-2);
    UT_NEAR(g_f.ma_alt, g_f.alt_msl[g_f.np - 1u] + FMS_MA_HGT, 1e-3);
    /* telemetry */
    UT_EQ(g_f.tlm.path_state, PATH_READY);
    UT_EQ(g_f.tlm.path_n, g_f.np);
    UT_EQ(g_f.tlm.path_crc, g_f.path_crc);
    UT_EQ(g_f.tlm.obst_n, 1u);
    UT_EQ(g_f.tlm.plan_err, PLN_E_NONE);
    pages = ((uint32_t)g_f.np + PLN_TLM_PAGE - 1u) / PLN_TLM_PAGE;
    p0 = g_f.tlm.page;
    for (k = 0; k < (int)(pages + 1u) * hold; k++) {
        const fcs_fms_tlm_t *t = &g_f.tlm;
        UT_ASSERT(t->page < pages);
        for (i = 0u; i < PLN_TLM_PAGE; i++) {
            uint32_t j = (uint32_t)t->page * PLN_TLM_PAGE + i;
            if (j < g_f.np) {
                got[j] = t->pg[i];
            } else {
                UT_EQ(t->pg[i].type, 0u);
            }
        }
        seen |= 1u << t->page;
        steps(1);
        if (k < hold - 2) UT_EQ(g_f.tlm.page, p0); /* each page held for PLN_TLM_HOLD_MS */
    }
    UT_EQ(seen, (1u << pages) - 1u);
    for (i = 0u; i < g_f.np; i++) {
        /* the pages give the path in the frame of the route's reference point, the frame of the plan */
        UT_NEAR(got[i].n, g_f.plan.path[i + 1u].n, 0.02);
        UT_NEAR(got[i].e, g_f.plan.path[i + 1u].e, 0.02);
        UT_ASSERT(got[i].alt == g_f.pt[i].alt && got[i].spd == g_f.pt[i].spd);
        UT_ASSERT(got[i].type == g_f.pt[i].type && got[i].flags == g_f.pt[i].flags && got[i].wpt == g_f.pt[i].wpt);
    }
}

/* No path: a landing point inside a margin, an aircraft walled in; in flight the FMS stops in a
   hover where it is.
 * @verifies HLR-FCS-143 HLR-FCS-147 LLR-FCS-FMP-009 LLR-FCS-FMP-014 LLR-FCS-FMP-019
             LLR-FCS-FMP-021 LLR-FCS-FMP-026 LLR-FCS-FMS-075 */
static void t_fmp_no_path(void)
{
    /* the landing point in a block's margin */
    fms_reset();
    r_east(9u);
    o_begin(9u);
    o_cyl(0.0f, 4010.0f, 20.0f, 30.0f);
    o_seal();
    until_planned();
    UT_EQ(g_f.pstate, PATH_FAILED);
    UT_ASSERT(flt(FMS_FLT_PLAN_GOAL));
    UT_ASSERT(!flt(FMS_FLT_NO_PATH));
    UT_EQ(g_f.flt.detail[FMS_FLT_PLAN_GOAL], 1u);
    UT_EQ(g_f.tlm.plan_err, PLN_E_GOAL);
    UT_ASSERT(!g_f.avail);
    /* four walls round the aircraft, too tall to climb over */
    fms_reset();
    r_east(10u);
    o_begin(10u);
    o_box(500.0f, 0.0f, 600.0f, 2.0f, 90.0f, 400.0f);
    o_box(-500.0f, 0.0f, 600.0f, 2.0f, 90.0f, 400.0f);
    o_box(0.0f, 500.0f, 600.0f, 2.0f, 0.0f, 400.0f);
    o_box(0.0f, -500.0f, 600.0f, 2.0f, 0.0f, 400.0f);
    o_seal();
    until_planned();
    UT_EQ(g_f.pstate, PATH_FAILED);
    UT_ASSERT(flt(FMS_FLT_NO_PATH));
    UT_ASSERT(!flt(FMS_FLT_PLAN_GOAL));
    UT_ASSERT(!g_f.avail);
    /* in flight: route 11 without obstacles, then route 12 with the walls */
    fms_reset();
    r_east(11u);
    o_begin(11u);
    o_seal();
    steps(1);
    UT_ASSERT(g_f.avail);
    g_in.engaged = true;
    steps(2);
    UT_ASSERT(g_f.started && g_f.cmd.lat);
    put(10.0f, 20.0f, 100.0f);
    r_east(12u);
    o_begin(12u);
    o_box(500.0f, 0.0f, 600.0f, 2.0f, 90.0f, 400.0f);
    o_box(-500.0f, 0.0f, 600.0f, 2.0f, 90.0f, 400.0f);
    o_box(0.0f, 500.0f, 600.0f, 2.0f, 0.0f, 400.0f);
    o_box(0.0f, -500.0f, 600.0f, 2.0f, 0.0f, 400.0f);
    o_seal();
    steps(1);
    UT_EQ(g_f.route.id, 12u);
    UT_EQ(g_f.pstate, PATH_PLANNING);
    UT_EQ(g_f.np, 2u); /* the path of route 11 is flown meanwhile */
    UT_EQ(g_f.ph_hold, FMS_PH_NONE);
    until_planned();
    UT_EQ(g_f.pstate, PATH_FAILED);
    steps(1);
    UT_EQ(g_f.ph_hold, FMS_PH_NOPATH);
    UT_ASSERT(!g_out.hold); /* the hover mode stops the aircraft and holds where it stops */
    UT_NEAR(g_f.hold_n, 10.0, 0.02); /* the position is a position code: 9 mm */
    UT_NEAR(g_f.hold_e, 20.0, 0.02);
    UT_ASSERT((g_out.ap_set & AP_HOVER) != 0u);
    UT_ASSERT(!g_f.cmd.lat);
    UT_ASSERT(g_f.cmd.vert);
    UT_NEAR(g_f.cmd.alt_tgt, 100.0, 1e-4);
    UT_EQ(g_f.tlm.path_state, PATH_HOLD);
    /* a climb back to the hold altitude */
    put(10.0f, 20.0f, 95.0f);
    steps(1);
    UT_NEAR(g_f.cmd.hdot_cmd, FMS_K_H * 5.0f, 1e-4);
    /* the crew takes the FMS off: the hold ends */
    g_in.engaged = false;
    steps(1);
    UT_EQ(g_f.ph_hold, FMS_PH_NONE);
    UT_ASSERT(g_f.replan);
    UT_EQ(g_out.ap_set & AP_HOVER, 0u);
}

/* A first engagement away from the path's start, and a later one after a hold of the FMS, plan
   again from the present position, hovering meanwhile.
 * @verifies HLR-FCS-146 LLR-FCS-FMP-002 LLR-FCS-FMP-016 LLR-FCS-FMP-020 LLR-FCS-FMP-021 LLR-FCS-FMS-075
 *           LLR-FCS-FMP-036 */
static void t_fmp_join(void)
{
    fms_reset();
    r_east(13u);
    o_begin(13u);
    o_cyl(3000.0f, 3000.0f, 20.0f, 50.0f);
    o_seal();
    until_planned();
    UT_EQ(g_f.pstate, PATH_READY);
    /* close to the start: no new plan */
    put(5.0f, 0.0f, 100.0f);
    g_in.engaged = true;
    steps(1);
    UT_EQ(g_f.pstate, PATH_READY);
    UT_EQ(g_f.ph_hold, FMS_PH_NONE);
    UT_ASSERT(g_f.cmd.lat);
    /* again from 200 m east, as a new mission */
    fms_reset();
    r_east(14u);
    o_begin(14u);
    o_cyl(3000.0f, 3000.0f, 20.0f, 50.0f);
    o_seal();
    until_planned();
    put(0.4f, 200.6f, 100.0f); /* the plan starts from it rounded to 1 m */
    g_in.engaged = true;
    steps(1);
    UT_EQ(g_f.pstate, PATH_PLANNING);
    UT_EQ(g_f.ph_hold, FMS_PH_PLAN);
    UT_ASSERT((g_out.ap_set & AP_HOVER) != 0u);
    UT_ASSERT(!g_f.cmd.lat);
    UT_NEAR(g_f.hold_e, 200.6, 0.02);
    UT_EQ(g_f.tlm.path_state, PATH_PLANNING);
    /* taken off during the hold, then engaged again: a new plan and the hold again */
    g_in.engaged = false;
    steps(1);
    UT_EQ(g_f.ph_hold, FMS_PH_NONE);
    UT_ASSERT(g_f.replan);
    g_in.engaged = true;
    steps(1);
    UT_EQ(g_f.ph_hold, FMS_PH_PLAN);
    UT_ASSERT(!g_f.replan);
    until_planned();
    UT_EQ(g_f.pstate, PATH_READY);
    UT_EQ(g_f.ph_hold, FMS_PH_NONE);
    UT_NEAR(g_f.path_start.n, 0.0, 1e-6);
    UT_NEAR(g_f.path_start.e, 201.0, 1e-6);
    steps(1);
    UT_EQ(g_out.ap_set & AP_HOVER, 0u);
    UT_ASSERT(g_f.cmd.lat);
}

/* An engine failure en route, or a new list for the route in flight, plans again to the active
   waypoint, the path flown being kept until then: from the present position in a hover, from the
   lead-in point in forward flight (from the same one while still flying to it). A new route in
   flight during the mission plans from the lead-in point to its first waypoint.
 * @verifies HLR-FCS-146 LLR-FCS-FMP-006 LLR-FCS-FMP-010 LLR-FCS-FMP-018 LLR-FCS-FMP-035 */
static void t_fmp_replan(void)
{
    fms_reset();
    r_east(15u);
    o_begin(15u);
    o_cyl(3000.0f, 3000.0f, 20.0f, 50.0f);
    o_seal();
    until_planned();
    g_in.engaged = true;
    steps(2);
    UT_ASSERT(g_f.phase == FMS_CLIMB || g_f.phase == FMS_CRUISE);
    put(0.0f, 900.0f, 100.0f);
    steps(1);
    g_in.oei = true;
    until_planned();
    UT_ASSERT(g_f.plan_oei);
    UT_EQ(g_f.ph_hold, FMS_PH_NONE);
    UT_EQ(g_f.pstate, PATH_READY);
    UT_NEAR(g_f.path_start.e, 900.0, 1e-4);
    UT_EQ(g_f.pt[0].wpt, 0u);
    steps(5);
    UT_EQ(g_f.pstate, PATH_READY); /* once only */
    /* a new list for the same route: a block on the leg ahead */
    o_box(0.0f, 1500.0f, 200.0f, 10.0f, 0.0f, 400.0f);
    o_seal();
    until_planned();
    UT_EQ(g_f.map.n, 2u);
    UT_EQ(g_f.pstate, PATH_READY);
    UT_NEAR(g_f.path_start.e, 900.0, 1e-4);
    UT_EQ(g_f.pt[0].wpt, 0u);
    UT_ASSERT(g_f.started);
    UT_ASSERT(path_clear_of(1u));
    /* in forward flight, east at 30 m/s: the engine back, then a new list while flying to the
       lead-in point */
    g_in.fwd = true;
    g_in.ve = 30.0f;
    steps(1);
    g_in.oei = false;
    until_planned();
    UT_EQ(g_f.pstate, PATH_READY);
    UT_ASSERT(g_f.plan_lead);
    UT_NEAR(g_f.path_start.e, 900.0 + 30.0 * PLN_LEAD_S, 1.0);
    UT_ASSERT((g_f.pt[0].flags & PLN_F_START) != 0u);
    UT_EQ(g_f.to, 0u);
    put(0.0f, 920.0f, 100.0f);
    o_box(0.0f, 1800.0f, 200.0f, 10.0f, 0.0f, 400.0f);
    o_seal();
    until_planned();
    UT_EQ(g_f.map.n, 3u);
    UT_EQ(g_f.pstate, PATH_READY);
    UT_NEAR(g_f.path_start.e, 900.0 + 30.0 * PLN_LEAD_S, 1.0);
    UT_ASSERT(path_clear_of(1u) && path_clear_of(2u));
    /* a new route in flight, the mission going on */
    r_begin(16u);
    r_add(300.0f, 2500.0f, 100.0f, 30.0f, HAL_WPT_FLYBY);
    r_add(300.0f, 4500.0f, 0.0f, 20.0f, HAL_WPT_LAND);
    r_seal();
    o_begin(16u);
    o_cyl(3000.0f, 3000.0f, 20.0f, 50.0f);
    o_seal();
    put(0.0f, 1000.0f, 100.0f);
    steps(1);
    until_planned();
    UT_EQ(g_f.pstate, PATH_READY);
    UT_ASSERT(g_f.started);
    UT_EQ(g_f.route.n, 2u);
    UT_NEAR(g_f.path_start.e, 1000.0 + 30.0 * PLN_LEAD_S, 1.0);
    UT_ASSERT((g_f.pt[0].flags & PLN_F_START) != 0u);
    UT_EQ(g_f.pt[1].wpt, 0u);
}

/* ---- Proximity monitor, go-around ------------------------------------------------------------- */

/* @verifies HLR-FCS-148 LLR-FCS-FMP-022 LLR-FCS-FMP-023 LLR-FCS-FMP-024 LLR-FCS-FMP-009 LLR-FCS-FMS-075 */
static void t_fmp_prox(void)
{
    uint32_t ops = 0u;
    float x;
    fms_reset();
    r_east(16u);
    o_begin(16u);
    o_cyl(-3000.0f, -3000.0f, 20.0f, 50.0f);
    o_cyl(1000.0f, 1000.0f, 20.0f, 200.0f); /* the second in upload order */
    o_seal();
    until_planned();
    UT_EQ(g_f.prox, 0u);
    /* 10 m from the cylinder's side, below its top */
    put(1000.0f, 1000.0f - 30.0f, 100.0f);
    steps(1);
    x = fcs_obst_depth(&g_f.map.p[1], pt(1000.0f, 970.0f), &ops) - (PLN_MARGIN - PLN_PROX_D);
    UT_ASSERT(x > 0.0f);
    UT_EQ(g_f.prox, 2u);
    UT_EQ(g_f.tlm.prox, 2u);
    UT_ASSERT(flt(FMS_FLT_PROXIMITY));
    UT_EQ(g_f.flt.detail[FMS_FLT_PROXIMITY], 1u);
    UT_NEAR(g_f.prox_lvl, PLN_PROX_CUE + (1.0f - PLN_PROX_CUE) * x / PLN_PROX_D, 1e-3);
    UT_EQ(g_f.ph_hold, FMS_PH_NONE); /* not engaged: no hold */
    /* 30 m from the side: clear */
    put(1000.0f, 1000.0f - 50.0f, 100.0f);
    steps(1);
    UT_EQ(g_f.prox, 0u);
    UT_ASSERT(!flt(FMS_FLT_PROXIMITY));
    UT_NEAR(g_f.prox_lvl, 0.0, 1e-6);
    /* above the top plus PLN_PROX_V: clear; just below it: close */
    put(1000.0f, 970.0f, 200.0f + PLN_PROX_V + 1.0f);
    steps(1);
    UT_EQ(g_f.prox, 0u);
    put(1000.0f, 970.0f, 200.0f + PLN_PROX_V - 1.0f);
    steps(1);
    UT_EQ(g_f.prox, 2u);
    /* on the ground: nothing */
    g_in.on_ground = true;
    steps(1);
    UT_EQ(g_f.prox, 0u);
    g_in.on_ground = false;
    /* in a mission: the FMS stops where it is and stays in the hover */
    put(0.0f, 0.0f, 100.0f);
    steps(1);
    g_in.engaged = true;
    steps(2);
    UT_ASSERT(g_f.started);
    UT_EQ(g_f.ph_hold, FMS_PH_NONE);
    put(1000.0f, 970.0f, 100.0f);
    steps(1);
    UT_EQ(g_f.ph_hold, FMS_PH_PROX);
    UT_ASSERT((g_out.ap_set & AP_HOVER) != 0u);
    UT_NEAR(g_f.hold_e, 970.0, 0.02);
    UT_EQ(g_f.tlm.path_state, PATH_HOLD);
    put(1000.0f, 900.0f, 100.0f);
    steps(1);
    UT_EQ(g_f.prox, 0u);
    UT_EQ(g_f.ph_hold, FMS_PH_PROX);
    UT_ASSERT((g_out.ap_set & AP_HOVER) != 0u);
    UT_NEAR(g_f.hold_e, 970.0, 0.02);
    g_in.engaged = false;
    steps(1);
    UT_EQ(g_f.ph_hold, FMS_PH_NONE);
}

/** Plan a go-around east from (0, 3800) at the given altitude with the map of the list given. */
static void ga_at(float alt)
{
    put(0.0f, 3800.0f, alt);
    g_f.fin_un = 0.0f;
    g_f.fin_ue = 1.0f;
    fcs_fms_ga_plan(&g_f, &g_in);
}

/** The map of route 17 (east, landing at 4000 m) with the obstacles given in g_o. */
static void ga_map(void)
{
    g_o.id = 17u;
    o_seal();
    until_planned();
    UT_EQ(g_f.pstate, PATH_READY);
}

/* @verifies HLR-FCS-340 LLR-FCS-FMP-340 LLR-FCS-FMP-341 LLR-FCS-FMP-342 LLR-FCS-FMP-343 */
static void t_fmp_ga_geometry(void)
{
    fcs_ga_geo_t g;
    float r0 = 35.0f * 35.0f / (9.80665f * tanf(20.0f * 3.14159265f / 180.0f));
    float r20 = 55.0f * 55.0f / (9.80665f * tanf(30.0f * 3.14159265f / 180.0f));
    UT_NEAR(fcs_fms_ga_radius(0.0f), r0, 0.1);   /* 343 m */
    UT_NEAR(fcs_fms_ga_radius(5.0f), r0, 0.1);   /* 40 m/s at 30 deg: 283 m, less */
    UT_NEAR(fcs_fms_ga_radius(20.0f), r20, 0.1); /* 534 m */
    UT_NEAR(fcs_fms_ga_grad(false), 0.1, 1e-6);
    UT_ASSERT(fcs_fms_ga_grad(true) < fcs_fms_ga_grad(false));
    /* east, to the right (south), 1000 m climb-out, fix 3000 m before the landing point at 4000 */
    fcs_fms_ga_geo(pt(0.0f, 3800.0f), pt(0.0f, 4000.0f), pt(0.0f, 1.0f), 1000.0f, 1.0f, 3000.0f, 300.0f, &g);
    UT_NEAR(g.b.e, 4800.0, 1e-3);
    UT_NEAR(g.c1.n, -300.0, 1e-3);
    UT_NEAR(g.b2.n, -600.0, 1e-3);
    UT_NEAR(g.b2.e, 4800.0, 1e-3);
    UT_NEAR(g.fx.e, 1000.0, 1e-3);
    UT_NEAR(g.c2.n, -300.0, 1e-3);
    UT_NEAR(g.f2.n, -600.0, 1e-3);
    UT_NEAR(g.f2.e, 1000.0, 1e-3);
    UT_NEAR(g.out_len, 3800.0, 1e-3);
    /* to the left the same, north */
    fcs_fms_ga_geo(pt(0.0f, 3800.0f), pt(0.0f, 4000.0f), pt(0.0f, 1.0f), 1000.0f, -1.0f, 3000.0f, 300.0f, &g);
    UT_NEAR(g.c1.n, 300.0, 1e-3);
    UT_NEAR(g.f2.n, 600.0, 1e-3);
    /* round the first half circle to the right: start 0, a quarter pi/2, its end pi */
    fcs_fms_ga_geo(pt(0.0f, 3800.0f), pt(0.0f, 4000.0f), pt(0.0f, 1.0f), 1000.0f, 1.0f, 3000.0f, 300.0f, &g);
    UT_NEAR(fcs_fms_ga_covered(g.c1, g.b, 1.0f, g.b), 0.0, 1e-4);
    UT_NEAR(fcs_fms_ga_covered(g.c1, g.b, 1.0f, pt(-300.0f, 5100.0f)), 3.14159265 / 2.0, 1e-4);
    UT_NEAR(fcs_fms_ga_covered(g.c1, g.b, 1.0f, pt(-600.0f, 4790.0f)), 3.14159265 + 0.0333, 1e-3);
    UT_ASSERT(fcs_fms_ga_covered(g.c1, g.b, 1.0f, pt(-10.0f, 4700.0f)) < 0.0f); /* not yet round */
}

/* @verifies HLR-FCS-149 HLR-FCS-340 HLR-FCS-341 HLR-FCS-342 LLR-FCS-FMP-344 LLR-FCS-FMP-345 LLR-FCS-FMP-346
 *           LLR-FCS-FMP-347 LLR-FCS-FMP-348 LLR-FCS-FMP-349 LLR-FCS-FMP-350 LLR-FCS-FMP-008 */
static void t_fmp_go_around(void)
{
    float r;
    fms_reset();
    r_east(17u);
    o_begin(17u);
    o_cyl(-5000.0f, -5000.0f, 10.0f, 20.0f); /* out of the way */
    ga_map();
    /* nothing near: to the right, fix 3 km out; 100 m to climb at 0.1: 1000 m of climb-out */
    ga_at(30.0f);
    r = fcs_fms_ga_radius(0.0f);
    UT_EQ(g_f.ga_way, FMS_GA_RIGHT);
    UT_NEAR(g_f.ga_dir, 1.0, 0.0);
    UT_NEAR(g_f.ga_len, 1000.0, 0.5);
    UT_NEAR(g_f.ga_r, r, 0.01);
    UT_NEAR(g_f.ga_alt, 150.0, 0.01);
    UT_NEAR(g_f.ga_fix, 3000.0, 0.0);
    UT_ASSERT(!flt(FMS_FLT_GA_BLOCKED) && !flt(FMS_FLT_GA_STRAIGHT) && !flt(FMS_FLT_GA_OTHER));
    UT_ASSERT(g_f.ga_ops > 0u);
    /* the hook for a side a route would name (none does yet): the left first, as the first tried */
    g_f.ga_pref = -1.0f;
    ga_at(30.0f);
    UT_EQ(g_f.ga_way, FMS_GA_LEFT);
    UT_NEAR(g_f.ga_dir, -1.0, 0.0);
    UT_ASSERT(!flt(FMS_FLT_GA_OTHER));
    g_f.ga_pref = 1.0f;
    /* above the climb-out's target: the shortest climb-out */
    ga_at(200.0f);
    UT_NEAR(g_f.ga_len, 30.0f * 2.5f, 0.01);
    /* a wind of 20 m/s widens the racetrack */
    g_in.uwind_n = 20.0f;
    ga_at(30.0f);
    UT_NEAR(g_f.ga_r, fcs_fms_ga_radius(20.0f), 0.01);
    g_in.uwind_n = 0.0f;

    /* an obstacle inside the right turn (east of its centre, on the circle): the left one */
    o_begin(17u);
    o_cyl(-r, 4800.0f + r, 20.0f, 200.0f);
    ga_map();
    ga_at(30.0f);
    UT_EQ(g_f.ga_way, FMS_GA_LEFT);
    UT_NEAR(g_f.ga_dir, -1.0, 0.0);
    UT_ASSERT(flt(FMS_FLT_GA_OTHER));
    UT_EQ(g_f.flt.detail[FMS_FLT_GA_OTHER], FMS_GA_LEFT);
    /* below the altitude reached at the climb-out's end it does not count */
    o_begin(17u);
    o_cyl(-r, 4800.0f + r, 20.0f, 100.0f); /* raised top 115 m, under 130 */
    ga_map();
    ga_at(30.0f);
    UT_EQ(g_f.ga_way, FMS_GA_RIGHT);
    UT_ASSERT(!flt(FMS_FLT_GA_OTHER));
    /* inside the left turn: the right one */
    o_begin(17u);
    o_cyl(r, 4800.0f + r, 20.0f, 200.0f);
    ga_map();
    ga_at(30.0f);
    UT_EQ(g_f.ga_way, FMS_GA_RIGHT);
    UT_ASSERT(!flt(FMS_FLT_GA_OTHER));
    /* on the outbound legs of both sides (fix 3 km): the right one with the fix 2 km out */
    o_begin(17u);
    o_cyl(-2.0f * r, 1500.0f, 20.0f, 200.0f);
    o_cyl(2.0f * r, 1500.0f, 20.0f, 200.0f);
    ga_map();
    ga_at(30.0f);
    UT_EQ(g_f.ga_way, FMS_GA_RIGHT_NEAR);
    UT_NEAR(g_f.ga_fix, 2000.0, 0.0);
    UT_EQ(g_f.flt.detail[FMS_FLT_GA_OTHER], FMS_GA_RIGHT_NEAR);
    /* in the second turn to the right with the fix 2 km out as well: the left one, 2 km */
    o_cyl(-r, 2000.0f - r, 20.0f, 200.0f);
    ga_map();
    ga_at(30.0f);
    UT_EQ(g_f.ga_way, FMS_GA_LEFT_NEAR);
    /* in both first turns: no racetrack; straight ahead to above the highest */
    o_begin(17u);
    o_cyl(-r, 4800.0f + r, 20.0f, 200.0f);
    o_cyl(r, 4800.0f + r, 20.0f, 230.0f);
    ga_map();
    ga_at(30.0f);
    UT_EQ(g_f.ga_way, FMS_GA_STRAIGHT);
    UT_ASSERT(flt(FMS_FLT_GA_STRAIGHT));
    UT_EQ(g_f.flt.detail[FMS_FLT_GA_STRAIGHT], 0u);
    UT_NEAR(g_f.ga_alt, 230.0 + 15.0, 0.5); /* the raised top of the higher */
    UT_ASSERT(!flt(FMS_FLT_GA_OTHER));
    /* ... at most PLN_ALT_MAX above the origin */
    o_begin(17u);
    o_cyl(-r, 4800.0f + r, 20.0f, 600.0f);
    o_cyl(r, 4800.0f + r, 20.0f, 600.0f);
    ga_map();
    ga_at(30.0f);
    UT_EQ(g_f.ga_way, FMS_GA_STRAIGHT);
    UT_NEAR(g_f.ga_alt, 300.0, 0.5);
    /* on the final from the fix, above the approach path: every racetrack re-enters there */
    o_begin(17u);
    o_box(0.0f, 2500.0f, 10.0f, 10.0f, 0.0f, 300.0f);
    ga_map();
    ga_at(30.0f);
    UT_EQ(g_f.ga_way, FMS_GA_STRAIGHT);

    /* the climb-out blocked: hover where it began */
    o_begin(17u);
    o_cyl(0.0f, 4600.0f, 20.0f, 150.0f);
    ga_map();
    ga_at(30.0f);
    UT_EQ(g_f.ga_way, FMS_GA_BLOCKED);
    UT_ASSERT(flt(FMS_FLT_GA_BLOCKED));
    UT_EQ(g_f.flt.detail[FMS_FLT_GA_BLOCKED], 0u);
    UT_ASSERT(!flt(FMS_FLT_GA_STRAIGHT));
    /* above its raised top: clear */
    ga_at(200.0f);
    UT_EQ(g_f.ga_way, FMS_GA_RIGHT);
    UT_ASSERT(!flt(FMS_FLT_GA_BLOCKED));
    /* a new path clears the fault */
    ga_at(30.0f);
    UT_ASSERT(flt(FMS_FLT_GA_BLOCKED));
    o_cyl(-5000.0f, -5000.0f, 10.0f, 20.0f);
    ga_map();
    UT_ASSERT(!flt(FMS_FLT_GA_BLOCKED));
}

/* @verifies HLR-FCS-343 LLR-FCS-FMP-349 LLR-FCS-FMP-350 LLR-FCS-FMP-351 LLR-FCS-FMS-286 */
static void t_fmp_ga_terrain(void)
{
    fms_reset();
    r_east(17u);
    o_begin(17u);
    o_cyl(-5000.0f, -5000.0f, 10.0f, 20.0f);
    ga_map();
    /* route 17 declares no minimum on its landing point: terrain not checked */
    UT_ASSERT(!g_f.ga_tmin_ok);
    UT_NEAR(g_f.ga_pref, 1.0, 0.0);
    ga_at(30.0f);
    UT_EQ(g_f.ga_way, FMS_GA_RIGHT);
    UT_ASSERT(flt(FMS_FLT_GA_NO_TERRAIN));
    /* a minimum at or below the altitude reached at the climb-out's end (130 m) */
    g_f.ga_tmin_ok = true;
    g_f.ga_tmin = 130.0f;
    ga_at(30.0f);
    UT_EQ(g_f.ga_way, FMS_GA_RIGHT);
    UT_ASSERT(!flt(FMS_FLT_GA_NO_TERRAIN));
    /* above it: no racetrack, straight ahead to the minimum */
    g_f.ga_tmin = 180.0f;
    ga_at(30.0f);
    UT_EQ(g_f.ga_way, FMS_GA_STRAIGHT);
    UT_EQ(g_f.flt.detail[FMS_FLT_GA_STRAIGHT], FMS_GA_TERRAIN);
    UT_NEAR(g_f.ga_alt, 180.0, 0.01);
    /* the climb-out blocked: hover, climbing to the higher of the two */
    o_begin(17u);
    o_cyl(0.0f, 4600.0f, 20.0f, 150.0f);
    ga_map();
    g_f.ga_tmin_ok = true;
    g_f.ga_tmin = 180.0f;
    ga_at(30.0f);
    UT_EQ(g_f.ga_way, FMS_GA_BLOCKED);
    UT_NEAR(g_f.ga_alt, 180.0, 0.01);
    /* the landing point's minimum of a route as uploaded */
    r_begin(18u);
    r_add(0.0f, 2000.0f, 100.0f, 30.0f, HAL_WPT_FLYBY);
    r_add(0.0f, 4000.0f, 0.0f, 20.0f, HAL_WPT_LAND);
    g_r.wpt[1].msa_cm = 9000;
    r_seal();
    g_in.obst_sup = false;
    steps(1);
    UT_EQ(g_f.route.id, 18u);
    UT_ASSERT(g_f.ga_tmin_ok);
    UT_NEAR(g_f.ga_tmin, 90.0, 0.01);
    UT_ASSERT(!g_f.msa_ok[1]); /* still not a leg's minimum */
    /* without a map the terrain alone decides */
    ga_at(30.0f);
    UT_EQ(g_f.ga_way, FMS_GA_RIGHT);
    g_f.ga_tmin = 140.0f;
    ga_at(30.0f);
    UT_EQ(g_f.ga_way, FMS_GA_STRAIGHT);
}

/* ---- Climb hold, steep descent, equalisation --------------------------------------------------- */

/** Load route 20 as uploaded (no obstacle support) and make the path these three points. */
static void custom_path(const fcs_plan_pt_t *p)
{
    fms_reset();
    g_in.obst_sup = false;
    g_in.obst = NULL;
    r_begin(20u);
    r_add(0.0f, 1000.0f, 300.0f, 30.0f, HAL_WPT_FLYBY);
    r_add(0.0f, 2000.0f, 300.0f, 30.0f, HAL_WPT_FLYBY);
    r_add(0.0f, 3000.0f, 0.0f, 20.0f, HAL_WPT_LAND);
    r_seal();
    steps(1);
    memcpy(g_f.pt, p, 3u * sizeof(*p));
    g_f.np = 3u;
    fcs_fms_path_geometry(&g_f);
}

/* No descent toward later points before the end of a climb over obstacles; a steep approach's
   vertical descent no faster than PLN_STEEP_VS.
 * @verifies HLR-FCS-146 LLR-FCS-FMS-017 LLR-FCS-FMS-018 LLR-FCS-FMS-073 LLR-FCS-FMS-074 */
static void t_fmp_hold_steep(void)
{
    static const fcs_plan_pt_t k_climb[3] = {
        { 0.0f, 1000.0f, 300.0f, 30.0f, HAL_WPT_FLYBY, PLN_F_CLIMB | PLN_F_HOLD, 0u, 0u },
        { 0.0f, 1100.0f, 20.0f, 30.0f, HAL_WPT_FLYBY, 0u, 1u, 0u },
        { 0.0f, 3000.0f, 0.0f, 20.0f, HAL_WPT_LAND, 0u, 2u, 0u },
    };
    static const fcs_plan_pt_t k_steep[3] = {
        { 0.0f, 1000.0f, 300.0f, 30.0f, HAL_WPT_FLYBY, 0u, 0u, 0u },
        { 0.0f, 3000.0f, 60.0f, 10.0f, HAL_WPT_FLYBY, PLN_F_STEEP, 2u, 0u },
        { 0.0f, 3000.0f, 0.0f, 20.0f, HAL_WPT_LAND, 0u, 2u, 0u },
    };
    fcs_plan_pt_t p[3];
    float with_hold, without;
    int k;
    /* the climb's hold point active: the target stays at the leg level */
    custom_path(k_climb);
    put(0.0f, 0.0f, 300.0f);
    g_in.engaged = true;
    steps(2);
    UT_EQ(g_f.to, 0u);
    with_hold = g_f.cmd.alt_tgt;
    UT_NEAR(with_hold, 300.0, 1e-3);
    UT_NEAR(g_f.tlm.tod, 0.0, 1e-3);
    memcpy(p, k_climb, sizeof(p));
    p[0].flags = 0u;
    custom_path(p);
    put(0.0f, 0.0f, 300.0f);
    g_in.engaged = true;
    steps(2);
    without = g_f.cmd.alt_tgt;
    UT_ASSERT(without < with_hold - 100.0f);
    /* steep approach: on the leg down to the landing point */
    custom_path(k_steep);
    put(0.0f, 3000.0f, 60.0f);
    g_in.engaged = true;
    steps(1);
    g_f.to = 2u;
    g_f.from_n = 0.0f;
    g_f.from_e = 3000.0f;
    for (k = 0; k < 10; k++) {
        steps(1);
        UT_ASSERT(g_f.steep);
        UT_ASSERT(g_f.cmd.hdot_cmd >= -PLN_STEEP_VS - 1e-5f);
    }
    UT_NEAR(g_f.cmd.hdot_cmd, -PLN_STEEP_VS, 1e-4);
    memcpy(p, k_steep, sizeof(p));
    p[1].flags = 0u;
    custom_path(p);
    put(0.0f, 3000.0f, 60.0f);
    g_in.engaged = true;
    steps(1);
    g_f.to = 2u;
    g_f.from_n = 0.0f;
    g_f.from_e = 3000.0f;
    steps(5);
    UT_ASSERT(!g_f.steep);
    UT_ASSERT(g_f.cmd.hdot_cmd < -PLN_STEEP_VS - 1.0f);
}

/* The lanes compare the CRC of the path they fly.
 * @verifies HLR-FCS-140 HLR-FCS-213 LLR-FCS-FMS-064 LLR-FCS-FMS-065 LLR-FCS-FMS-067 LLR-FCS-FMS-068
             LLR-FCS-FMS-069 */
static void t_fmp_path_crc_compared(void)
{
    const int dis = (int)FMS_STEPS(FMS_DISAGREE_MS);
    fms_reset();
    r_east(21u);
    o_begin(21u);
    o_box(0.0f, 1000.0f, 300.0f, 2.0f, 0.0f, 400.0f);
    o_seal();
    until_planned();
    UT_EQ(g_f.pstate, PATH_READY);
    g_in.n_eq = 2u;
    g_in.eq_lane[0] = 1u;
    g_in.eq_lane[1] = 2u;
    g_in.eq_id[0] = g_in.eq_id[1] = g_r.id;
    g_in.eq_crc[0] = g_in.eq_crc[1] = g_r.crc;
    g_in.eq_path_crc[0] = g_f.path_crc;
    g_in.eq_path_crc[1] = g_f.path_crc ^ 1u; /* lane C flies another path */
    g_in.eq_ob_id[0] = g_in.eq_ob_id[1] = g_o.id;
    g_in.eq_ob_crc[0] = g_in.eq_ob_crc[1] = g_o.crc;
    g_in.eq_leg[0] = g_in.eq_leg[1] = g_f.to;
    g_in.eq_phase[0] = g_in.eq_phase[1] = g_f.phase;
    steps(1);
    UT_EQ(g_f.dis_lanes, 1u << 2);
    steps(dis);
    UT_ASSERT(flt(FMS_FLT_DISAGREE));
    UT_EQ(g_f.flt.detail[FMS_FLT_DISAGREE], 1u << 2);
    /* both others fly that other path: no adoption of their leg */
    g_in.eq_path_crc[0] = g_f.path_crc ^ 1u;
    g_in.eq_leg[0] = g_in.eq_leg[1] = 1u;
    steps((int)FMS_STEPS(FMS_EQ_MS) + 2);
    UT_EQ(g_f.eq_count, 0u);
    UT_EQ(g_f.to, 0u);
    g_in.eq_path_crc[0] = g_in.eq_path_crc[1] = g_f.path_crc;
    g_in.eq_leg[0] = g_in.eq_leg[1] = g_f.to;
    steps(1);
    UT_EQ(g_f.dis_lanes, 0u);
    UT_ASSERT(!flt(FMS_FLT_DISAGREE));
}

/* ---- Sensed obstacles ------------------------------------------------------------------------ */

/** A kept sensed box north and east of the reference point (m), top above the origin elevation. */
static void sensed_box(fcs_vis_set_t *s, uint8_t i, float n, float e, float hl, float hw, float top)
{
    fcs_vis_box_t *b = &s->box[i];
    memset(b, 0, sizeof(*b));
    b->pos = ut_geo(n, e);
    b->half_len = hl;
    b->half_wid = hw;
    b->top = top;
    b->id = (uint8_t)(i + 1u);
    if (s->n <= i) s->n = (uint8_t)(i + 1u);
    s->ver++;
    s->crc = s->ver;
}

/** Engaged in cruise east at 30 m/s, at east e, with a route planned round one uploaded cylinder far
    away and the sensed set given. */
static void sensed_cruise(uint32_t id, fcs_vis_set_t *s, float e)
{
    fms_reset();
    memset(s, 0, sizeof(*s));
    g_in.sensed = s;
    r_east(id);
    o_begin(id);
    o_cyl(-3000.0f, -3000.0f, 20.0f, 50.0f);
    o_seal();
    until_planned();
    UT_EQ(g_f.pstate, PATH_READY);
    g_in.engaged = true;
    steps(2);
    UT_ASSERT(g_f.phase == FMS_CLIMB || g_f.phase == FMS_CRUISE);
    put(0.0f, e, 100.0f);
    g_in.vn = 0.0f; /* ground velocity along true north and east */
    g_in.ve = 30.0f;
    steps(1);
}

/* A racetrack flown and a sensed obstacle on its rest, or on what was flown already.
   @verifies HLR-FCS-344 LLR-FCS-FMP-352 LLR-FCS-FMP-353 */
static void t_fmp_ga_sensed(void)
{
    static fcs_vis_set_t s;
    float r;
    fms_reset();
    memset(&s, 0, sizeof(s));
    g_in.sensed = &s;
    r_east(17u);
    o_begin(17u);
    o_cyl(-5000.0f, -5000.0f, 10.0f, 20.0f); /* out of the way */
    ga_map();
    ga_at(30.0f);
    UT_EQ(g_f.ga_way, FMS_GA_RIGHT);
    r = g_f.ga_r;
    /* on the outbound leg (2r south of the final, westbound), halfway */
    g_f.started = true;
    g_f.phase = FMS_GO_AROUND;
    g_f.ga_seg = FMS_GA_SEG_OUT;
    put(-2.0f * r, 3000.0f, 130.0f);
    UT_ASSERT(fcs_fms_ga_rest_clear(&g_f, &g_in));
    /* a sensed obstacle on the part already flown: the go-around goes on */
    sensed_box(&s, 0u, -2.0f * r, 4000.0f, 20.0f, 20.0f, 200.0f);
    fcs_fms_path_step(&g_f, &g_in);
    UT_EQ(g_f.map.n, g_f.map_up + 1u);
    UT_EQ(g_f.ga_seg, FMS_GA_SEG_OUT);
    UT_ASSERT(!g_f.ga_hold);
    UT_ASSERT(!flt(FMS_FLT_GA_BLOCKED));
    /* one lower than the altitude flown (raised top 115 m) ahead on it: no matter */
    sensed_box(&s, 1u, -2.0f * r, 2000.0f, 20.0f, 20.0f, 100.0f);
    fcs_fms_path_step(&g_f, &g_in);
    UT_EQ(g_f.ga_seg, FMS_GA_SEG_OUT);
    /* higher: hover, climbing, FMS GA BLOCKED with that obstacle (map index) */
    sensed_box(&s, 1u, -2.0f * r, 2000.0f, 20.0f, 20.0f, 200.0f);
    fcs_fms_path_step(&g_f, &g_in);
    UT_ASSERT(g_f.ga_hold);
    UT_EQ(g_f.ga_seg, FMS_GA_SEG_NONE);
    UT_ASSERT(!g_f.fix);
    UT_ASSERT(flt(FMS_FLT_GA_BLOCKED));
    UT_EQ(g_f.flt.detail[FMS_FLT_GA_BLOCKED], g_f.map_up + 1u);
    /* the hover is not checked again: a later set does not change it */
    sensed_box(&s, 2u, 3000.0f, 3000.0f, 20.0f, 20.0f, 200.0f);
    fcs_fms_path_step(&g_f, &g_in);
    UT_ASSERT(g_f.ga_hold);
    UT_ASSERT(flt(FMS_FLT_GA_BLOCKED));
}

/* @verifies HLR-FCS-304 HLR-FCS-305 LLR-FCS-FMP-030 LLR-FCS-FMP-031 LLR-FCS-FMP-032 LLR-FCS-FMS-077 */
static void t_fmp_sensed_plan(void)
{
    static fcs_vis_set_t s;
    fcs_obst_poly_t up;
    uint32_t crc;
    int n = 0;
    sensed_cruise(21u, &s, 300.0f);
    UT_EQ(g_f.map_up, 1u);
    UT_EQ(g_f.map.n, 1u);
    up = g_f.map.p[0];
    crc = g_f.path_crc;
    /* a sensed block beside the path: in the map, no plan */
    sensed_box(&s, 0u, 600.0f, 1500.0f, 20.0f, 20.0f, 300.0f);
    steps(1);
    UT_EQ(g_f.map.n, 2u);
    UT_EQ(g_f.sen_ver, s.ver);
    UT_ASSERT(!g_f.sen_avoid);
    UT_EQ(g_f.path_crc, crc);
    /* a second one on the leg, 1.2 km ahead: a plan from here, no hold (beyond the stopping distance) */
    sensed_box(&s, 1u, 0.0f, 1500.0f, 20.0f, 20.0f, 300.0f);
    steps(1);
    UT_EQ(g_f.map.n, 3u);
    UT_EQ(g_f.map_up, 1u);
    UT_ASSERT(g_f.sen_avoid);
    UT_NEAR(g_f.sen_d, 1500.0f - 20.0f - PLN_MARGIN - 300.0f, 2.0);
    UT_EQ(g_f.ph_hold, FMS_PH_NONE);
    while (g_f.sen_avoid && n < 4000) {
        steps(1);
        n++;
    }
    UT_ASSERT(!g_f.sen_avoid);
    UT_EQ(g_f.pstate, PATH_READY);
    UT_ASSERT(g_f.path_crc != crc);
    UT_ASSERT(path_clear_of(2u));
    UT_NEAR(g_f.path_start.e, 300.0, 1.0); /* planned from where the aircraft was */
    UT_EQ(g_f.ph_hold, FMS_PH_NONE);
    /* the uploaded obstacle is untouched */
    UT_EQ(g_f.map_up, 1u);
    UT_ASSERT(memcmp(&g_f.map.p[0], &up, sizeof(up)) == 0);
    /* a change while not on the path (not engaged): the map follows, no plan */
    g_in.engaged = false;
    sensed_box(&s, 2u, -600.0f, 1500.0f, 20.0f, 20.0f, 300.0f);
    steps(1);
    UT_EQ(g_f.map.n, 4u);
}

/* @verifies HLR-FCS-306 HLR-FCS-304 LLR-FCS-FMP-033 LLR-FCS-FMP-034 LLR-FCS-FMP-009 */
static void t_fmp_sensed_stop(void)
{
    static fcs_vis_set_t s;
    float stop = 30.0f * FVS_STOP_REACT_S + 30.0f * 30.0f / (2.0f * FVS_STOP_DECEL) + FVS_STOP_BUF_M;
    int k;
    /* a sensed block 200 m ahead at 30 m/s: inside the stopping distance, hold while planning */
    sensed_cruise(22u, &s, 1300.0f);
    sensed_box(&s, 0u, 0.0f, 1500.0f, 20.0f, 20.0f, 300.0f);
    steps(1);
    UT_ASSERT(g_f.sen_avoid);
    UT_ASSERT(g_f.sen_d >= 0.0f && g_f.sen_d < stop);
    UT_EQ(g_f.plan.state, PLN_BUSY);
    UT_EQ(g_f.ph_hold, FMS_PH_PLAN);
    UT_NEAR(g_f.hold_e, 1300.0f, 1.0);
    for (k = 0; k < 4000 && g_f.sen_avoid; k++) steps(1);
    UT_ASSERT(!g_f.sen_avoid);
    UT_EQ(g_f.pstate, PATH_READY);
    UT_EQ(g_f.ph_hold, FMS_PH_NONE); /* the hold ends with the path */
    /* not engaged: no hold */
    sensed_cruise(23u, &s, 1300.0f);
    g_in.engaged = false;
    sensed_box(&s, 0u, 0.0f, 1500.0f, 20.0f, 20.0f, 300.0f);
    steps(1);
    UT_EQ(g_f.ph_hold, FMS_PH_NONE);
    /* a map with no room for a sensed obstacle: no-path hold */
    fms_reset();
    memset(&s, 0, sizeof(s));
    g_in.sensed = &s;
    r_east(24u);
    o_begin(24u);
    for (k = 0; k < (int)PLN_OBST_MAX - 1; k++) o_cyl(-4000.0f, -3000.0f + 100.0f * (float)k, 5.0f, 50.0f);
    o_seal();
    until_planned();
    g_in.engaged = true;
    steps(2);
    put(0.0f, 300.0f, 100.0f);
    steps(1);
    sensed_box(&s, 0u, 2000.0f, 1000.0f, 10.0f, 10.0f, 300.0f);
    sensed_box(&s, 1u, 2000.0f, 1200.0f, 10.0f, 10.0f, 300.0f);
    steps(1);
    UT_EQ(g_f.map.n, PLN_OBST_MAX);
    UT_EQ(g_f.sen_out, 1u);
    UT_EQ(g_f.ph_hold, FMS_PH_NOPATH);
}

/** Step until the FMS is no longer avoiding (at most 4000 steps). */
static void until_avoided(void)
{
    int k;
    for (k = 0; k < 4000 && g_f.sen_avoid; k++) steps(1);
}

/** Where path point k of the path flown is, in the frame of the route's reference point. */
static fcs_pt_t path_pt(uint8_t k)
{
    fcs_pt_t q;
    fcs_frame_point(&g_f.uf, g_f.gpt[k], &q.n, &q.e);
    return q;
}

/* In forward flight the plan round a sensed obstacle starts at the lead-in point PLN_LEAD_S ahead
   at the ground velocity: the path flown goes there first, a fly-by point at the next point's
   speed; a new plan while flying to it starts from it again; a lead-in point inside a margin, or
   a way there across one, is not used.
 * @verifies HLR-FCS-305 LLR-FCS-FMP-035 LLR-FCS-FMP-006 LLR-FCS-FMP-008 LLR-FCS-FMP-032 LLR-FCS-FMS-256 */
static void t_fmp_sensed_lead(void)
{
    static fcs_vis_set_t s;
    fcs_pt_t l;
    sensed_cruise(25u, &s, 300.0f);
    g_in.fwd = true;
    sensed_box(&s, 0u, 0.0f, 1500.0f, 20.0f, 20.0f, 300.0f);
    steps(1);
    UT_ASSERT(g_f.sen_avoid);
    UT_ASSERT(g_f.plan_lead);
    until_avoided();
    UT_EQ(g_f.pstate, PATH_READY);
    UT_NEAR(g_f.path_start.n, 0.0, 1.0);
    UT_NEAR(g_f.path_start.e, 300.0 + 30.0 * PLN_LEAD_S, 1.0); /* planned from the lead-in point */
    UT_ASSERT(g_f.np >= 2u);
    UT_EQ(g_f.to, 0u);
    UT_ASSERT((g_f.pt[0].flags & PLN_F_START) != 0u); /* flown to first */
    UT_EQ(g_f.pt[0].type, HAL_WPT_FLYBY);
    UT_NEAR(g_f.pt[0].spd, g_f.pt[1].spd, 1e-6);
    l = path_pt(0u);
    UT_NEAR(l.e, 300.0 + 30.0 * PLN_LEAD_S, 1.0);
    UT_ASSERT(path_clear_of(2u));
    /* on the way to it, another sensed obstacle across the path: planned again from it */
    put(0.0f, 330.0f, 100.0f);
    steps(1);
    UT_EQ(g_f.to, 0u);
    sensed_box(&s, 1u, 0.0f, 3000.0f, 20.0f, 20.0f, 300.0f);
    steps(1);
    UT_ASSERT(g_f.sen_avoid);
    UT_ASSERT(g_f.plan_lead);
    until_avoided();
    UT_EQ(g_f.pstate, PATH_READY);
    UT_NEAR(g_f.path_start.e, l.e, 1.0);
    UT_NEAR(g_f.path_start.n, l.n, 1.0);
    UT_ASSERT(path_clear_of(2u) && path_clear_of(3u));
    /* a lead-in point inside a margin: planned from where the aircraft is */
    sensed_cruise(26u, &s, 300.0f);
    g_in.fwd = true;
    sensed_box(&s, 0u, 0.0f, 400.0f, 5.0f, 5.0f, 300.0f);
    steps(1);
    UT_ASSERT(g_f.sen_avoid);
    UT_ASSERT(!g_f.plan_lead);
    until_avoided();
    UT_EQ(g_f.pstate, PATH_READY);
    UT_NEAR(g_f.path_start.e, 300.0, 1.0);
    UT_ASSERT((g_f.pt[0].flags & PLN_F_START) == 0u);
    /* inside the stopping distance, a hover held while planning: the lead-in point is flown while
       ahead in forward flight */
    sensed_cruise(28u, &s, 300.0f);
    g_in.fwd = true;
    sensed_box(&s, 0u, 0.0f, 600.0f, 5.0f, 5.0f, 300.0f);
    steps(1);
    UT_ASSERT(g_f.sen_avoid);
    UT_ASSERT(g_f.plan_lead);
    UT_EQ(g_f.ph_hold, FMS_PH_PLAN);
    until_avoided();
    UT_EQ(g_f.pstate, PATH_READY);
    UT_EQ(g_f.ph_hold, FMS_PH_NONE);
    UT_NEAR(g_f.path_start.e, 300.0 + 30.0 * PLN_LEAD_S, 1.0);
    UT_ASSERT((g_f.pt[0].flags & PLN_F_START) != 0u);
    /* but not once passed, nor out of forward flight (slowed in the hold) */
    sensed_cruise(29u, &s, 300.0f);
    g_in.fwd = true;
    sensed_box(&s, 0u, 0.0f, 600.0f, 5.0f, 5.0f, 300.0f);
    steps(1);
    UT_ASSERT(g_f.plan_lead);
    put(0.0f, 390.0f, 100.0f);
    until_avoided();
    UT_EQ(g_f.pstate, PATH_READY);
    UT_ASSERT((g_f.pt[0].flags & PLN_F_START) == 0u);
    sensed_cruise(30u, &s, 300.0f);
    g_in.fwd = true;
    sensed_box(&s, 0u, 0.0f, 600.0f, 5.0f, 5.0f, 300.0f);
    steps(1);
    UT_ASSERT(g_f.plan_lead);
    g_in.fwd = false;
    g_in.ve = 5.0f;
    until_avoided();
    UT_EQ(g_f.pstate, PATH_READY);
    UT_ASSERT((g_f.pt[0].flags & PLN_F_START) == 0u);
    /* not in forward flight: from where the aircraft is */
    sensed_cruise(27u, &s, 300.0f);
    g_in.fwd = false;
    sensed_box(&s, 0u, 0.0f, 1500.0f, 20.0f, 20.0f, 300.0f);
    steps(1);
    UT_ASSERT(g_f.sen_avoid);
    UT_ASSERT(!g_f.plan_lead);
}

void suite_fms_path(void)
{
    static const ut_case_t cases[] = {
        { "obstacle list CRC: reference vectors, taken by the FMS", t_fmp_crc_vectors },
        { "no obstacle: the route flown as uploaded, commands unchanged", t_fmp_route_as_path },
        { "obstacle list missing, or of another upload", t_fmp_wait },
        { "obstacle list refused: fault, list in use kept", t_fmp_refused },
        { "obstacle list agreed between the lanes", t_fmp_agree },
        { "path round a wall, planned over steps, sent page by page", t_fmp_round_wall },
        { "no path: refused before the flight, hover in flight", t_fmp_no_path },
        { "joining the path: new plan from the present position, hover meanwhile", t_fmp_join },
        { "new plan after an engine failure or a new list in flight", t_fmp_replan },
        { "obstacle proximity monitor: caution, cue, hover", t_fmp_prox },
        { "go-around racetrack: its places, radius and climb", t_fmp_ga_geometry },
        { "go-around racetrack: the check and the choice", t_fmp_go_around },
        { "go-around racetrack: the terrain minimum", t_fmp_ga_terrain },
        { "go-around racetrack: a sensed obstacle on the rest of it", t_fmp_ga_sensed },
        { "no descent before a climb's end, steep approach descent rate", t_fmp_hold_steep },
        { "lanes compare their path CRC", t_fmp_path_crc_compared },
        { "sensed obstacles: in the map after the uploaded ones, a plan round them", t_fmp_sensed_plan },
        { "sensed obstacles: stop short while planning; no room in the map", t_fmp_sensed_stop },
        { "sensed obstacles: in forward flight the plan starts at the lead-in point", t_fmp_sensed_lead },
    };
    ut_run("FMS over obstacles", cases, UT_COUNT(cases));
}
