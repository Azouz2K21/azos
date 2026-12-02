/**
 * @file test_plan.c
 * @brief Unit tests of the obstacle map geometry (apps/fcs/src/fcs_obst.c) and the path planner
 *        (apps/fcs/src/fcs_plan.c): inflation, point, segment and triangle tests; paths round,
 *        over and through obstacles; refusals; the landing point's final approach and steep
 *        approach; bounded work per step.
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "fcs_plan.h"
#include "fcs_fms.h"
#include "ut.h"

void suite_plan(void);

/* ---- Helpers --------------------------------------------------------------------------------- */

static fcs_obst_map_t g_map;
static fcs_plan_req_t g_req;
static fcs_plan_t g_p;
static fcs_plan_t g_p2;

static fcs_pt_t pt(float n, float e)
{
    fcs_pt_t q;
    q.n = n;
    q.e = e;
    return q;
}

static void map_clear(void)
{
    memset(&g_map, 0, sizeof(g_map));
}

static void map_box(float n, float e, float hl, float hw, float hdg, float top)
{
    fcs_obst_inflate(FCS_OBST_BOX, pt(n, e), hl, hw, hdg, top, &g_map.p[g_map.n]);
    g_map.n++;
}

static void map_cyl(float n, float e, float r, float top)
{
    fcs_obst_inflate(FCS_OBST_CYLINDER, pt(n, e), r, r, 0.0f, top, &g_map.p[g_map.n]);
    g_map.n++;
}

/** New request: start (n, e, alt), no wind, FMS climb rate. */
static void req_begin(float n, float e, float alt)
{
    memset(&g_req, 0, sizeof(g_req));
    g_req.start = pt(n, e);
    g_req.start_alt = alt;
    g_req.climb = FMS_CLIMB_MAX;
    g_req.route.id = 1u;
}

static void req_add(float n, float e, float alt, float spd, uint8_t type)
{
    fcs_wpt_t *w = &g_req.route.wpt[g_req.route.n];
    w->n = n;
    w->e = e;
    w->alt = alt;
    w->spd = spd;
    w->type = type;
    g_req.route.n++;
}

/** Run a plan to its end with the given budget per step; returns the steps used. */
static unsigned plan_run(fcs_plan_t *p, uint32_t budget)
{
    unsigned steps = 0u;
    fcs_plan_start(p, &g_req, &g_map);
    while (p->state == PLN_BUSY && steps < 10000000u) {
        fcs_plan_step(p, budget);
        steps++;
    }
    return steps;
}

static fcs_pt_t ppt(const fcs_plan_t *p, unsigned i)
{
    return pt(p->path[i].n, p->path[i].e);
}

/** Every leg of the path outside the margin of every obstacle whose raised top is above the
 *  altitude of the point the leg leads to (the leg's level). The first leg may leave a margin
 *  that holds the start. */
static int path_clear(const fcs_plan_t *p)
{
    unsigned i;
    unsigned j;
    int ok = 1;
    for (i = 1u; i < p->n; i++) {
        for (j = 0u; j < g_map.n; j++) {
            uint32_t ops = 0u;
            const fcs_obst_poly_t *o = &g_map.p[j];
            if (i == 1u && fcs_obst_inside(o, ppt(p, 0u), &ops)) continue;
            float alt = p->path[i].alt;
            if (p->path[i].type == HAL_WPT_LAND) {
                /* the final: on the approach path, not below it over the obstacle */
                float app = p->path[i].alt + fcs_fms_app_height(fcs_obst_dist(o, ppt(p, i)));
                alt = (p->path[i - 1u].alt < app) ? p->path[i - 1u].alt : app;
                if (p->path[i - 1u].flags & PLN_F_STEEP) alt = p->path[i - 1u].alt;
            }
            if (fcs_obst_seg_hits(o, ppt(p, i - 1u), ppt(p, i), &ops) && alt < o->top) {
                printf("    leg %u -> %u crosses obstacle %u (alt %.1f, top %.1f)\n", i - 1u, i, j,
                       (double)p->path[i].alt, (double)o->top);
                ok = 0;
            }
        }
    }
    return ok;
}

/** Path length from the start to the end. */
static float path_len(const fcs_plan_t *p)
{
    float d = 0.0f;
    unsigned i;
    for (i = 1u; i < p->n; i++) d += fcs_pt_dist(ppt(p, i - 1u), ppt(p, i));
    return d;
}

static unsigned count_flag(const fcs_plan_t *p, uint8_t flag)
{
    unsigned i;
    unsigned c = 0u;
    for (i = 0u; i < p->n; i++) {
        if (p->path[i].flags & flag) c++;
    }
    return c;
}

/** The route waypoints from the first one appear in order in the path, unchanged in position. */
static int has_route(const fcs_plan_t *p)
{
    unsigned i;
    unsigned k = g_req.first;
    for (i = 0u; i < p->n && k < g_req.route.n; i++) {
        if ((p->path[i].flags & (PLN_F_START | PLN_F_AVOID | PLN_F_FINAL | PLN_F_STEEP | PLN_F_SLOW)) == 0u &&
            p->path[i].n == g_req.route.wpt[k].n && p->path[i].e == g_req.route.wpt[k].e) {
            k++;
        }
    }
    return k == g_req.route.n;
}

static void dump(const fcs_plan_t *p)
{
    unsigned i;
    printf("    plan state %u err %u bad %u, %u points, %u ops, %u steps\n", p->state, p->err, p->bad, p->n,
           (unsigned)p->ops, (unsigned)p->steps);
    for (i = 0u; i < p->n; i++) {
        printf("      %2u  n %8.1f  e %8.1f  alt %6.1f  spd %5.1f  type %u  flags %02x  wpt %u\n", i,
               (double)p->path[i].n, (double)p->path[i].e, (double)p->path[i].alt, (double)p->path[i].spd,
               p->path[i].type, p->path[i].flags, p->path[i].wpt);
    }
}

/* ---- Geometry -------------------------------------------------------------------------------- */

/* @verifies LLR-FCS-OBS-001 LLR-FCS-OBS-002 LLR-FCS-OBS-003 LLR-FCS-OBS-005 LLR-FCS-OBS-006 LLR-FCS-OBS-011
             HLR-FCS-141 HLR-FCS-148 */
static void t_obst_inflate(void)
{
    fcs_obst_poly_t b;
    fcs_obst_poly_t c;
    uint32_t ops = 0u;
    unsigned i;
    /* a 40 x 10 m box along the north */
    fcs_obst_inflate(FCS_OBST_BOX, pt(100.0f, 200.0f), 20.0f, 5.0f, 0.0f, 60.0f, &b);
    UT_EQ(b.nv, PLN_POLY_MAX);
    UT_NEAR(b.top, 60.0f + PLN_V_CLR, 1e-4);
    /* beside the sides: inside within the margin, outside beyond it */
    UT_ASSERT(fcs_obst_inside(&b, pt(100.0f, 200.0f + 5.0f + PLN_MARGIN - 1.0f), &ops));
    UT_ASSERT(!fcs_obst_inside(&b, pt(100.0f, 200.0f + 5.0f + PLN_MARGIN + 1.0f), &ops));
    UT_ASSERT(fcs_obst_inside(&b, pt(100.0f + 20.0f + PLN_MARGIN - 1.0f, 200.0f), &ops));
    UT_ASSERT(!fcs_obst_inside(&b, pt(100.0f + 20.0f + PLN_MARGIN + 1.0f, 200.0f), &ops));
    /* the margin circle round a corner is inside the octagon (it contains the inflated box) */
    for (i = 0u; i < 16u; i++) {
        float a = (float)i * 0.1f * 1.5707963f;
        fcs_pt_t q = pt(120.0f + (PLN_MARGIN - 0.2f) * cosf(a), 205.0f + (PLN_MARGIN - 0.2f) * sinf(a));
        UT_ASSERT(fcs_obst_inside(&b, q, &ops));
    }
    /* and the octagon's corner cut is no farther than margin / cos(22.5 deg) from the box corner */
    UT_ASSERT(!fcs_obst_inside(&b, pt(120.0f + 0.7072f * PLN_MARGIN * PLN_OCT_SEC + 0.5f,
                                      205.0f + 0.7072f * PLN_MARGIN * PLN_OCT_SEC + 0.5f), &ops));
    /* heading 90: the long axis east-west */
    fcs_obst_inflate(FCS_OBST_BOX, pt(0.0f, 0.0f), 20.0f, 5.0f, 90.0f, 10.0f, &b);
    UT_ASSERT(fcs_obst_inside(&b, pt(0.0f, 20.0f + PLN_MARGIN - 1.0f), &ops));
    UT_ASSERT(!fcs_obst_inside(&b, pt(5.0f + PLN_MARGIN + 1.0f, 0.0f), &ops));
    /* a cylinder of radius 15 */
    fcs_obst_inflate(FCS_OBST_CYLINDER, pt(-50.0f, 30.0f), 15.0f, 15.0f, 0.0f, 100.0f, &c);
    for (i = 0u; i < 36u; i++) {
        float a = (float)i * 0.17453293f;
        UT_ASSERT(fcs_obst_inside(&c, pt(-50.0f + (15.0f + PLN_MARGIN - 0.2f) * cosf(a),
                                         30.0f + (15.0f + PLN_MARGIN - 0.2f) * sinf(a)), &ops));
        UT_ASSERT(!fcs_obst_inside(&c, pt(-50.0f + (15.0f + PLN_MARGIN) * PLN_OCT_SEC * 1.01f * cosf(a),
                                          30.0f + (15.0f + PLN_MARGIN) * PLN_OCT_SEC * 1.01f * sinf(a)), &ops));
    }
    UT_NEAR(c.r, (15.0f + PLN_MARGIN) * PLN_OCT_SEC, 1e-3);
    /* depth inside the octagon: the distance to the nearest edge, negative outside */
    fcs_obst_inflate(FCS_OBST_BOX, pt(100.0f, 200.0f), 20.0f, 5.0f, 0.0f, 60.0f, &b);
    ops = 0u;
    UT_NEAR(fcs_obst_depth(&b, pt(100.0f, 200.0f), &ops), 5.0f + PLN_MARGIN, 1e-3);
    UT_EQ(ops, 1u + PLN_POLY_MAX);
    UT_NEAR(fcs_obst_depth(&b, pt(100.0f, 200.0f + 5.0f + 10.0f), &ops), PLN_MARGIN - 10.0f, 1e-3);
    UT_NEAR(fcs_obst_depth(&b, pt(100.0f, 200.0f + 5.0f + PLN_MARGIN + 3.0f), &ops), -3.0f, 1e-3);
    ops = 0u;
    UT_ASSERT(fcs_obst_depth(&b, pt(100.0f, 2000.0f), &ops) < -1000.0f); /* beyond the bounding circle */
    UT_EQ(ops, 1u);
    UT_NEAR(fcs_pt_dist(pt(0.0f, 0.0f), pt(3.0f, 4.0f)), 5.0, 1e-6);
    /* a negative size counts as 0 */
    fcs_obst_inflate(FCS_OBST_BOX, pt(0.0f, 0.0f), -5.0f, -5.0f, 0.0f, 10.0f, &b);
    UT_ASSERT(fcs_obst_inside(&b, pt(PLN_MARGIN - 1.0f, 0.0f), &ops));
    UT_ASSERT(!fcs_obst_inside(&b, pt(PLN_MARGIN + 1.0f, 0.0f), &ops));
    UT_ASSERT(ops > 0u);
}

/* @verifies LLR-FCS-OBS-004 LLR-FCS-OBS-007 LLR-FCS-OBS-008 LLR-FCS-OBS-009 LLR-FCS-OBS-010 HLR-FCS-141 HLR-FCS-144 */
static void t_obst_segments(void)
{
    fcs_obst_poly_t b;
    uint32_t ops = 0u;
    float t0 = 0.0f;
    float t1 = 0.0f;
    float side = 5.0f + PLN_MARGIN;
    fcs_obst_inflate(FCS_OBST_BOX, pt(0.0f, 0.0f), 20.0f, 5.0f, 0.0f, 50.0f, &b);
    /* through the middle: in over [-side, side] of a 200 m segment */
    UT_ASSERT(fcs_obst_clip(&b, pt(0.0f, -100.0f), pt(0.0f, 100.0f), &t0, &t1, &ops));
    UT_NEAR(t0, (100.0f - side) / 200.0f, 1e-4);
    UT_NEAR(t1, (100.0f + side) / 200.0f, 1e-4);
    UT_ASSERT(fcs_obst_seg_hits(&b, pt(0.0f, -100.0f), pt(0.0f, 100.0f), &ops));
    /* beside it, a little outside the margin: misses */
    UT_ASSERT(!fcs_obst_seg_hits(&b, pt(-100.0f, side + 0.5f), pt(100.0f, side + 0.5f), &ops));
    /* along an edge (touching): misses */
    UT_ASSERT(!fcs_obst_seg_hits(&b, pt(-10.0f, side), pt(10.0f, side), &ops));
    /* ends inside: hits; wholly inside: hits */
    UT_ASSERT(fcs_obst_seg_hits(&b, pt(0.0f, -100.0f), pt(0.0f, 0.0f), &ops));
    UT_ASSERT(fcs_obst_seg_hits(&b, pt(-1.0f, 0.0f), pt(1.0f, 0.0f), &ops));
    /* far away: one operation (bounding circle) */
    ops = 0u;
    UT_ASSERT(!fcs_obst_seg_hits(&b, pt(1000.0f, 0.0f), pt(1000.0f, 50.0f), &ops));
    UT_EQ(ops, 1);
    ops = 0u;
    UT_ASSERT(!fcs_obst_inside(&b, pt(1000.0f, 0.0f), &ops));
    UT_EQ(ops, 1);
    /* parallel to an edge, outside it: no part inside */
    UT_ASSERT(!fcs_obst_clip(&b, pt(-10.0f, side + 1.0f), pt(10.0f, side + 1.0f), &t0, &t1, &ops));
    /* triangle: overlapping, holding the polygon, and clear */
    UT_ASSERT(fcs_obst_tri_hits(&b, pt(0.0f, 0.0f), pt(100.0f, 100.0f), pt(100.0f, -100.0f), &ops));
    UT_ASSERT(fcs_obst_tri_hits(&b, pt(-500.0f, -500.0f), pt(500.0f, 0.0f), pt(-500.0f, 500.0f), &ops));
    UT_ASSERT(!fcs_obst_tri_hits(&b, pt(100.0f, 100.0f), pt(200.0f, 100.0f), pt(150.0f, 200.0f), &ops));
    /* distance: 0 inside, to the nearest side outside */
    UT_NEAR(fcs_obst_dist(&b, pt(0.0f, 0.0f)), 0.0, 1e-6);
    UT_NEAR(fcs_obst_dist(&b, pt(0.0f, side + 10.0f)), 10.0, 1e-3);
    /* the work counter saturates */
    ops = UINT32_MAX - 1u;
    (void)fcs_obst_seg_hits(&b, pt(0.0f, -100.0f), pt(0.0f, 100.0f), &ops);
    UT_EQ(ops, UINT32_MAX);
}

/* ---- Planner --------------------------------------------------------------------------------- */

/* @verifies LLR-FCS-PLN-001 LLR-FCS-PLN-006 LLR-FCS-PLN-010 LLR-FCS-PLN-011 LLR-FCS-PLN-017 LLR-FCS-PLN-028 LLR-FCS-PLN-029 LLR-FCS-PLN-030 LLR-FCS-PLN-032 LLR-FCS-PLN-040 LLR-FCS-PLN-042 LLR-FCS-PLN-043 HLR-FCS-142 */
static void t_plan_no_obstacle(void)
{
    unsigned i;
    map_clear();
    req_begin(0.0f, 0.0f, 0.0f);
    req_add(1000.0f, 0.0f, 100.0f, 40.0f, HAL_WPT_FLYBY);
    req_add(1000.0f, 1500.0f, 120.0f, 40.0f, HAL_WPT_HOVER);
    req_add(3000.0f, 1500.0f, 80.0f, 40.0f, HAL_WPT_FLYOVER);
    req_add(3000.0f, 3000.0f, 0.0f, 30.0f, HAL_WPT_LAND);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_DONE);
    UT_EQ(g_p.err, PLN_E_NONE);
    /* the path is the start and the route, unchanged */
    UT_EQ(g_p.n, 1u + g_req.route.n);
    UT_EQ(g_p.path[0].flags, PLN_F_START);
    for (i = 0u; i < g_req.route.n; i++) {
        const fcs_plan_pt_t *x = &g_p.path[i + 1u];
        const fcs_wpt_t *w = &g_req.route.wpt[i];
        UT_ASSERT(x->n == w->n && x->e == w->e && x->alt == w->alt && x->spd == w->spd);
        UT_EQ(x->type, w->type);
        UT_EQ(x->flags, 0u);
        UT_EQ(x->wpt, i);
    }
    UT_ASSERT(g_p.crc != 0u);
    UT_ASSERT(g_p.steps == 1u);
    /* the same plan from waypoint 2 in flight: start + waypoints 2 and 3 */
    g_req.first = 2u;
    g_req.start = pt(1200.0f, 1500.0f);
    g_req.start_alt = 120.0f;
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_DONE);
    UT_EQ(g_p.n, 3u);
    UT_EQ(g_p.path[0].wpt, 2u);
    UT_EQ(g_p.path[1].wpt, 2u);
    UT_EQ(g_p.path[2].type, HAL_WPT_LAND);
    /* obstacles far from the route change nothing */
    map_box(-5000.0f, -5000.0f, 50.0f, 50.0f, 0.0f, 500.0f);
    map_cyl(8000.0f, 0.0f, 30.0f, 500.0f);
    g_req.first = 0u;
    plan_run(&g_p2, PLN_OPS_STEP);
    UT_EQ(g_p2.state, PLN_DONE);
    UT_EQ(g_p2.n, 1u + g_req.route.n);
    /* a reset planner is idle */
    fcs_plan_reset(&g_p2);
    UT_EQ(g_p2.state, PLN_IDLE);
    UT_EQ(g_p2.n, 0u);
}

/* @verifies LLR-FCS-PLN-002 LLR-FCS-PLN-003 LLR-FCS-PLN-004 LLR-FCS-PLN-005 LLR-FCS-PLN-012 LLR-FCS-PLN-013 LLR-FCS-PLN-014 LLR-FCS-PLN-015 LLR-FCS-PLN-016 LLR-FCS-PLN-018 LLR-FCS-PLN-019 LLR-FCS-PLN-020 LLR-FCS-PLN-021 LLR-FCS-PLN-022 LLR-FCS-PLN-023 LLR-FCS-PLN-024 LLR-FCS-PLN-025 LLR-FCS-PLN-026 HLR-FCS-142 */
static void t_plan_around(void)
{
    float direct = 2000.0f;
    /* a wall across the leg, 600 m long, 200 m high: round its end (shorter than climbing) */
    map_clear();
    map_box(1000.0f, 0.0f, 300.0f, 2.0f, 90.0f, 200.0f);
    req_begin(0.0f, 0.0f, 30.0f);
    req_add(2000.0f, 0.0f, 30.0f, 40.0f, HAL_WPT_HOVER);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_DONE);
    if (g_p.state != PLN_DONE) dump(&g_p);
    UT_ASSERT(path_clear(&g_p));
    UT_ASSERT(has_route(&g_p));
    UT_ASSERT(count_flag(&g_p, PLN_F_AVOID) >= 1u);
    UT_EQ(count_flag(&g_p, PLN_F_CLIMB), 0u);
    UT_ASSERT(path_len(&g_p) > direct);
    UT_ASSERT(path_len(&g_p) < direct + 200.0f);
    UT_EQ(g_p.path[g_p.n - 1u].type, HAL_WPT_HOVER);
    /* avoidance points: route altitude, avoidance speed */
    UT_NEAR(g_p.path[1].alt, 30.0, 1e-3);
    UT_ASSERT(g_p.path[g_p.n - 2u].spd <= PLN_AVOID_SPD);

    /* a tall block (raised top above PLN_ALT_MAX): round it */
    map_clear();
    map_box(1000.0f, 50.0f, 100.0f, 100.0f, 30.0f, 400.0f);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_DONE);
    UT_ASSERT(path_clear(&g_p));
    UT_ASSERT(has_route(&g_p));
    UT_ASSERT(count_flag(&g_p, PLN_F_AVOID) >= 1u);
    UT_EQ(count_flag(&g_p, PLN_F_CLIMB), 0u);

    /* a long leg: a slow-down point PLN_SLOW_D before the first avoidance point */
    map_clear();
    map_cyl(5000.0f, 0.0f, 50.0f, 400.0f);
    req_begin(0.0f, 0.0f, 100.0f);
    req_add(8000.0f, 0.0f, 100.0f, 50.0f, HAL_WPT_FLYBY);
    req_add(8000.0f, 3000.0f, 100.0f, 50.0f, HAL_WPT_HOVER);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_DONE);
    UT_ASSERT(path_clear(&g_p));
    UT_ASSERT(has_route(&g_p));
    UT_EQ(count_flag(&g_p, PLN_F_SLOW), 1u);
    UT_ASSERT(g_p.path[1].flags & PLN_F_SLOW);
    UT_NEAR(g_p.path[1].spd, 50.0, 1e-3);
    UT_NEAR(fcs_pt_dist(ppt(&g_p, 1u), ppt(&g_p, 2u)), PLN_SLOW_D, 0.5);
    UT_NEAR(g_p.path[2].spd, PLN_AVOID_SPD, 1e-3);
    /* the leg after the waypoint is clear and keeps its own speed */
    UT_NEAR(g_p.path[g_p.n - 1u].spd, 50.0, 1e-3);

    /* an obstacle below the leg's lowest altitude is ignored */
    map_clear();
    map_box(1000.0f, 0.0f, 300.0f, 2.0f, 90.0f, 50.0f);
    req_begin(0.0f, 0.0f, 100.0f);
    req_add(2000.0f, 0.0f, 100.0f, 40.0f, HAL_WPT_HOVER);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_DONE);
    UT_EQ(g_p.n, 2u);

    /* starting inside a margin: the first leg leaves it */
    map_clear();
    map_box(0.0f, 30.0f, 10.0f, 10.0f, 0.0f, 400.0f);
    req_begin(0.0f, 0.0f, 30.0f);
    req_add(2000.0f, 0.0f, 30.0f, 40.0f, HAL_WPT_HOVER);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_DONE);
    UT_ASSERT(path_clear(&g_p));
}

/* @verifies LLR-FCS-PLN-012 LLR-FCS-PLN-013 LLR-FCS-PLN-016 LLR-FCS-PLN-018 LLR-FCS-PLN-019 LLR-FCS-PLN-027 LLR-FCS-PLN-009 LLR-FCS-PLN-008 HLR-FCS-142 */
static void t_plan_climb(void)
{
    unsigned i;
    unsigned hold = 0u;
    /* a 4 km long wall 40 m high across the leg at 30 m: climb over it (raised top 55 m) */
    map_clear();
    map_box(1000.0f, 0.0f, 2000.0f, 2.0f, 90.0f, 40.0f);
    req_begin(0.0f, 0.0f, 30.0f);
    req_add(2000.0f, 0.0f, 30.0f, 20.0f, HAL_WPT_HOVER);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_DONE);
    if (g_p.state != PLN_DONE) dump(&g_p);
    UT_ASSERT(path_clear(&g_p));
    UT_ASSERT(has_route(&g_p));
    UT_EQ(count_flag(&g_p, PLN_F_HOLD), 1u);
    for (i = 1u; i < g_p.n; i++) {
        if (g_p.path[i].flags & PLN_F_HOLD) {
            hold = i;
            UT_NEAR(g_p.path[i].alt, 40.0f + PLN_V_CLR, 1e-3);
            /* just past the wall's margin */
            UT_NEAR(g_p.path[i].n, 1000.0f + 2.0f + PLN_MARGIN, 0.1);
        }
    }
    UT_EQ(hold, 1u);
    UT_ASSERT(path_len(&g_p) < 2000.5f);
    /* the hover point after it at its own altitude */
    UT_NEAR(g_p.path[g_p.n - 1u].alt, 30.0, 1e-3);

    /* too close for the climb gradient (35 m in 100 m): round it instead */
    map_clear();
    map_box(130.0f, 0.0f, 300.0f, 2.0f, 90.0f, 40.0f);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_DONE);
    UT_ASSERT(path_clear(&g_p));
    UT_EQ(count_flag(&g_p, PLN_F_CLIMB), 0u);
    UT_ASSERT(count_flag(&g_p, PLN_F_AVOID) >= 1u);

    /* departure from the ground with a fence on the way: climbing to the leg level clears it
     * (no detour, no climb above the level) */
    map_clear();
    map_box(1000.0f, 0.0f, 2000.0f, 1.0f, 90.0f, 5.0f);
    req_begin(0.0f, 0.0f, 0.0f);
    req_add(2000.0f, 0.0f, 100.0f, 40.0f, HAL_WPT_HOVER);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_DONE);
    UT_EQ(count_flag(&g_p, PLN_F_AVOID | PLN_F_SLOW), count_flag(&g_p, PLN_F_HOLD));
    UT_ASSERT(path_len(&g_p) < 2000.5f);
    UT_ASSERT(path_clear(&g_p));

    /* a low wall with a tall tower in the gap of the straight leg: over the wall, round the tower */
    map_clear();
    map_box(1000.0f, 0.0f, 2000.0f, 2.0f, 90.0f, 40.0f);
    map_cyl(1000.0f, 0.0f, 30.0f, 400.0f);
    req_begin(0.0f, 0.0f, 30.0f);
    req_add(2000.0f, 0.0f, 30.0f, 20.0f, HAL_WPT_HOVER);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_DONE);
    UT_ASSERT(path_clear(&g_p));
    UT_ASSERT(count_flag(&g_p, PLN_F_CLIMB) >= 1u);
    UT_EQ(count_flag(&g_p, PLN_F_HOLD), 1u);
}

/* @verifies LLR-FCS-PLN-020 LLR-FCS-PLN-023 LLR-FCS-PLN-026 HLR-FCS-142 */
static void t_plan_channel(void)
{
    unsigned i;
    int through = 0;
    float half = 100.0f;
    float len;
    /* two 1 km blocks along the north, 200 m wide, 400 m high; gap between their faces
     * 2 x margin + 10 m: through the channel */
    float gap = 2.0f * PLN_MARGIN + 10.0f;
    map_clear();
    map_box(500.0f, gap / 2.0f + half, 500.0f, half, 0.0f, 400.0f);
    map_box(500.0f, -(gap / 2.0f + half), 500.0f, half, 0.0f, 400.0f);
    req_begin(-500.0f, 60.0f, 50.0f);
    req_add(1500.0f, -60.0f, 50.0f, 40.0f, HAL_WPT_HOVER);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_DONE);
    if (g_p.state != PLN_DONE) dump(&g_p);
    UT_ASSERT(path_clear(&g_p));
    UT_ASSERT(has_route(&g_p));
    for (i = 1u; i < g_p.n; i++) {
        /* a leg inside the channel */
        float mn = 0.5f * (g_p.path[i - 1u].n + g_p.path[i].n);
        float me = 0.5f * (g_p.path[i - 1u].e + g_p.path[i].e);
        if (mn > 0.0f && mn < 1000.0f && fabsf(me) < gap / 2.0f) through = 1;
    }
    UT_ASSERT(through);
    len = path_len(&g_p);
    UT_ASSERT(len < 2010.0f);

    /* gap 2 x margin - 10 m: too narrow, round the walls */
    gap = 2.0f * PLN_MARGIN - 10.0f;
    map_clear();
    map_box(500.0f, gap / 2.0f + half, 500.0f, half, 0.0f, 400.0f);
    map_box(500.0f, -(gap / 2.0f + half), 500.0f, half, 0.0f, 400.0f);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_DONE);
    UT_ASSERT(path_clear(&g_p));
    through = 0;
    for (i = 1u; i < g_p.n; i++) {
        float mn = 0.5f * (g_p.path[i - 1u].n + g_p.path[i].n);
        float me = 0.5f * (g_p.path[i - 1u].e + g_p.path[i].e);
        if (mn > 0.0f && mn < 1000.0f && fabsf(me) < gap / 2.0f + half) through = 1;
    }
    UT_ASSERT(!through);
    UT_ASSERT(path_len(&g_p) > len + 20.0f);
}

/* @verifies LLR-FCS-PLN-007 LLR-FCS-PLN-028 LLR-FCS-PLN-030 LLR-FCS-PLN-037 LLR-FCS-PLN-038 HLR-FCS-143 */
static void t_plan_refused(void)
{
    /* goal inside an obstacle's margin (whatever its height) */
    map_clear();
    map_box(1000.0f, 0.0f, 50.0f, 50.0f, 0.0f, 10.0f);
    req_begin(0.0f, 0.0f, 30.0f);
    req_add(500.0f, 0.0f, 100.0f, 40.0f, HAL_WPT_FLYBY);
    req_add(1000.0f, 60.0f, 100.0f, 40.0f, HAL_WPT_HOVER);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_FAILED);
    UT_EQ(g_p.err, PLN_E_GOAL);
    UT_EQ(g_p.bad, 1u);
    /* the landing point's descent column too */
    map_clear();
    map_cyl(2000.0f, 10.0f, 5.0f, 20.0f);
    req_begin(0.0f, 0.0f, 0.0f);
    req_add(1000.0f, 0.0f, 100.0f, 40.0f, HAL_WPT_FLYBY);
    req_add(2000.0f, 0.0f, 0.0f, 30.0f, HAL_WPT_LAND);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_FAILED);
    UT_EQ(g_p.err, PLN_E_GOAL);
    UT_EQ(g_p.bad, 1u);

    /* unreachable: a hover point walled in by obstacles too tall to climb */
    map_clear();
    map_box(1000.0f + 150.0f, 0.0f, 2.0f, 200.0f, 0.0f, 500.0f);
    map_box(1000.0f - 150.0f, 0.0f, 2.0f, 200.0f, 0.0f, 500.0f);
    map_box(1000.0f, 150.0f, 200.0f, 2.0f, 0.0f, 500.0f);
    map_box(1000.0f, -150.0f, 200.0f, 2.0f, 0.0f, 500.0f);
    req_begin(0.0f, 0.0f, 30.0f);
    req_add(1000.0f, 0.0f, 30.0f, 40.0f, HAL_WPT_HOVER);
    req_add(3000.0f, 0.0f, 0.0f, 30.0f, HAL_WPT_LAND);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_FAILED);
    UT_EQ(g_p.err, PLN_E_NO_PATH);
    UT_EQ(g_p.bad, 0u);
    /* a landing point walled in too high for a steep approach */
    req_begin(0.0f, 0.0f, 30.0f);
    req_add(1000.0f, -800.0f, 100.0f, 40.0f, HAL_WPT_FLYBY);
    req_add(1000.0f, 0.0f, 0.0f, 30.0f, HAL_WPT_LAND);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_FAILED);
    UT_EQ(g_p.err, PLN_E_NO_PATH);
    UT_EQ(g_p.bad, 1u);
}

/* @verifies LLR-FCS-PLN-031 LLR-FCS-PLN-032 LLR-FCS-PLN-033 LLR-FCS-PLN-034 LLR-FCS-PLN-035 LLR-FCS-PLN-036 LLR-FCS-PLN-037 LLR-FCS-PLN-038 HLR-FCS-145 */
static void t_plan_landing(void)
{
    unsigned i;
    unsigned fin = 0u;
    fcs_pt_t land = pt(3000.0f, 0.0f);
    /* a tower 250 m before the landing point on the last leg: the straight final is blocked; the
     * final along the last leg too; a final turned by one step is clear */
    map_clear();
    map_cyl(2750.0f, 0.0f, 20.0f, 150.0f);
    req_begin(0.0f, 0.0f, 0.0f);
    req_add(1500.0f, 0.0f, 150.0f, 40.0f, HAL_WPT_FLYBY);
    req_add(land.n, land.e, 0.0f, 30.0f, HAL_WPT_LAND);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_DONE);
    if (g_p.state != PLN_DONE) dump(&g_p);
    UT_ASSERT(path_clear(&g_p));
    UT_ASSERT(has_route(&g_p));
    for (i = 0u; i < g_p.n; i++) {
        if (g_p.path[i].flags & PLN_F_FINAL) fin = i;
    }
    UT_EQ(fin, g_p.n - 2u);
    UT_NEAR(fcs_pt_dist(ppt(&g_p, fin), land), PLN_FINAL_LEN, 0.1);
    /* turned 30 deg from the last leg's course */
    UT_NEAR(fabsf(atan2f(land.e - g_p.path[fin].e, land.n - g_p.path[fin].n)), PLN_FINAL_STEP, 1e-3);
    UT_EQ(g_p.path[g_p.n - 1u].type, HAL_WPT_LAND);

    /* with a wind from the east (blowing west) the final comes from the west, into the wind */
    g_req.wind = pt(0.0f, -10.0f);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_DONE);
    UT_ASSERT(path_clear(&g_p));
    fin = g_p.n - 2u;
    UT_ASSERT(g_p.path[fin].flags & PLN_F_FINAL);
    UT_NEAR(g_p.path[fin].n, land.n, 0.1);
    UT_NEAR(g_p.path[fin].e, land.e - PLN_FINAL_LEN, 0.1);

    /* a tower beside the leg but low under the approach path: the straight final is kept */
    map_clear();
    map_cyl(2000.0f, 50.0f, 10.0f, 30.0f);
    g_req.wind = pt(0.0f, 0.0f);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_DONE);
    UT_EQ(g_p.n, 3u);

    /* a courtyard: four blocks round the landing point, 40 m high, 140 m apart: no straight
     * final; a steep approach above the highest block, then down */
    map_clear();
    map_box(land.n + 70.0f + 30.0f, land.e, 30.0f, 100.0f, 0.0f, 40.0f);
    map_box(land.n - 70.0f - 30.0f, land.e, 30.0f, 100.0f, 0.0f, 40.0f);
    map_box(land.n, land.e + 70.0f + 30.0f, 100.0f, 30.0f, 0.0f, 35.0f);
    map_box(land.n, land.e - 70.0f - 30.0f, 100.0f, 30.0f, 0.0f, 35.0f);
    req_begin(0.0f, 0.0f, 0.0f);
    req_add(1500.0f, 0.0f, 150.0f, 40.0f, HAL_WPT_FLYBY);
    req_add(land.n, land.e, 0.0f, 30.0f, HAL_WPT_LAND);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_DONE);
    if (g_p.state != PLN_DONE) dump(&g_p);
    UT_ASSERT(path_clear(&g_p));
    UT_ASSERT(has_route(&g_p));
    UT_EQ(g_p.path[g_p.n - 2u].type, HAL_WPT_HOVER);
    UT_EQ(g_p.path[g_p.n - 2u].flags, PLN_F_STEEP | PLN_F_HOLD);
    UT_NEAR(g_p.path[g_p.n - 2u].n, land.n, 1e-3);
    UT_NEAR(g_p.path[g_p.n - 2u].e, land.e, 1e-3);
    UT_NEAR(g_p.path[g_p.n - 2u].alt, 40.0f + PLN_V_CLR, 1e-3);
    UT_EQ(g_p.path[g_p.n - 1u].type, HAL_WPT_LAND);
    /* low walls: the steep approach starts PLN_STEEP_HGT above the landing point */
    map_clear();
    map_box(land.n + 70.0f + 30.0f, land.e, 30.0f, 100.0f, 0.0f, 5.0f);
    map_box(land.n - 70.0f - 30.0f, land.e, 30.0f, 100.0f, 0.0f, 5.0f);
    map_box(land.n, land.e + 70.0f + 30.0f, 100.0f, 30.0f, 0.0f, 5.0f);
    map_box(land.n, land.e - 70.0f - 30.0f, 100.0f, 30.0f, 0.0f, 5.0f);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_DONE);
    UT_ASSERT(path_clear(&g_p));
}

/* @verifies LLR-FCS-PLN-039 HLR-FCS-142 */
static void t_plan_turns(void)
{
    /* a 90 deg turn at a fly-by waypoint with a block inside the corner, clear of both legs */
    map_clear();
    map_cyl(1800.0f, 200.0f, 10.0f, 400.0f);
    req_begin(0.0f, 0.0f, 100.0f);
    req_add(2000.0f, 0.0f, 100.0f, 40.0f, HAL_WPT_FLYBY);
    req_add(2000.0f, 2000.0f, 100.0f, 40.0f, HAL_WPT_HOVER);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_DONE);
    UT_EQ(g_p.n, 3u);
    UT_EQ(g_p.path[1].type, HAL_WPT_FLYOVER);
    /* outside the corner: fly-by kept */
    map_clear();
    map_cyl(2200.0f, -200.0f, 10.0f, 400.0f);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_DONE);
    UT_EQ(g_p.path[1].type, HAL_WPT_FLYBY);
    /* below the leg: fly-by kept */
    map_clear();
    map_cyl(1800.0f, 200.0f, 10.0f, 50.0f);
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.path[1].type, HAL_WPT_FLYBY);
}

/* @verifies LLR-FCS-PLN-041 LLR-FCS-PLN-044 LLR-FCS-OBS-004 HLR-FCS-143 HLR-FCS-144 */
static void t_plan_work(void)
{
    unsigned i;
    unsigned j;
    unsigned steps;
    uint32_t worst = 0u;
    clock_t c0;
    clock_t c1;
    double ns;
    /* 32 towers in a staggered field crossed diagonally, gaps of about 60 m between margins */
    map_clear();
    for (i = 0u; i < 4u; i++) {
        for (j = 0u; j < 8u; j++) {
            map_cyl(600.0f + 400.0f * (float)i, -875.0f + 250.0f * (float)j + 125.0f * (float)(i & 1u), 60.0f,
                    400.0f);
        }
    }
    UT_EQ(g_map.n, PLN_OBST_MAX);
    req_begin(0.0f, -1000.0f, 50.0f);
    req_add(2400.0f, 1000.0f, 50.0f, 40.0f, HAL_WPT_FLYBY);
    req_add(0.0f, 1000.0f, 50.0f, 40.0f, HAL_WPT_FLYBY);
    req_add(2400.0f, -1000.0f, 50.0f, 40.0f, HAL_WPT_HOVER);
    /* one step at a time with the FMS budget: never more than the budget */
    fcs_plan_start(&g_p, &g_req, &g_map);
    steps = 0u;
    while (g_p.state == PLN_BUSY && steps < 100000u) {
        fcs_plan_step(&g_p, PLN_OPS_STEP);
        worst = (g_p.ops_step > worst) ? g_p.ops_step : worst;
        steps++;
    }
    UT_EQ(g_p.state, PLN_DONE);
    if (g_p.state != PLN_DONE) dump(&g_p);
    UT_ASSERT(path_clear(&g_p));
    UT_ASSERT(has_route(&g_p));
    UT_ASSERT(worst <= PLN_OPS_STEP);
    UT_EQ(g_p.steps, steps);
    /* time per operation, over repeated plans */
    c0 = clock();
    for (j = 0u; j < 50u; j++) plan_run(&g_p2, PLN_OPS_MAX);
    c1 = clock();
    ns = (g_p.ops > 0u) ? (1e9 * (double)(c1 - c0) / (double)CLOCKS_PER_SEC / (50.0 * (double)g_p.ops)) : 0.0;
    printf("    32 obstacles: %u operations in %u steps (%u per step at most), %.1f ns per operation\n",
           (unsigned)g_p.ops, steps, (unsigned)worst, ns);
    /* the smallest budget: one unit per step, at most PLN_UNIT_OPS; the same path */
    worst = 0u;
    fcs_plan_start(&g_p2, &g_req, &g_map);
    steps = 0u;
    while (g_p2.state == PLN_BUSY && steps < 10000000u) {
        fcs_plan_step(&g_p2, 1u);
        worst = (g_p2.ops_step > worst) ? g_p2.ops_step : worst;
        steps++;
    }
    UT_EQ(g_p2.state, PLN_DONE);
    UT_ASSERT(worst <= PLN_UNIT_OPS);
    UT_EQ(g_p2.crc, g_p.crc);
    UT_EQ(g_p2.n, g_p.n);
    UT_ASSERT(memcmp(g_p2.path, g_p.path, sizeof(g_p.path)) == 0);
    /* and a budget large enough for the whole plan in one step */
    plan_run(&g_p2, PLN_OPS_MAX);
    UT_EQ(g_p2.steps, 1u);
    UT_EQ(g_p2.crc, g_p.crc);
    /* a plan stopped by the work limit fails */
    fcs_plan_start(&g_p2, &g_req, &g_map);
    g_p2.ops = PLN_OPS_MAX;
    fcs_plan_step(&g_p2, PLN_OPS_STEP);
    UT_EQ(g_p2.state, PLN_FAILED);
    UT_EQ(g_p2.err, PLN_E_WORK);
    /* the step of a finished plan does nothing */
    fcs_plan_step(&g_p2, PLN_OPS_STEP);
    UT_EQ(g_p2.ops_step, 0u);
}

/* @verifies LLR-FCS-PLN-010 LLR-FCS-PLN-016 HLR-FCS-143 */
static void t_plan_full(void)
{
    unsigned i;
    /* sixteen legs each round a tower: more than PLN_PATH_MAX points */
    map_clear();
    req_begin(0.0f, 0.0f, 50.0f);
    for (i = 0u; i < HAL_ROUTE_MAX; i++) {
        float n = 1000.0f * (float)(i + 1u);
        if (i < PLN_OBST_MAX) map_box(n - 500.0f, 0.0f, 5.0f, 300.0f, 0.0f, 400.0f);
        req_add(n, 0.0f, 50.0f, 20.0f, HAL_WPT_FLYOVER);
    }
    plan_run(&g_p, PLN_OPS_STEP);
    UT_EQ(g_p.state, PLN_FAILED);
    UT_EQ(g_p.err, PLN_E_FULL);
    UT_EQ(g_p.n, PLN_PATH_MAX);
}

void suite_plan(void)
{
    static const ut_case_t cases[] = {
        { "obstacle inflation and point inside", t_obst_inflate },
        { "segment clipping, triangle overlap, distance", t_obst_segments },
        { "no obstacle: the route unchanged", t_plan_no_obstacle },
        { "round a wall and a tall block", t_plan_around },
        { "climb over a low wall", t_plan_climb },
        { "channel: through when wide enough, round when too narrow", t_plan_channel },
        { "refusals: waypoint in a margin, unreachable", t_plan_refused },
        { "landing: final approach direction, into wind, steep approach", t_plan_landing },
        { "fly-by or fly-over at each point", t_plan_turns },
        { "bounded work per step, same path at any budget", t_plan_work },
        { "path longer than its capacity", t_plan_full },
    };
    (void)ut_run("Path planner", cases, UT_COUNT(cases));
}
