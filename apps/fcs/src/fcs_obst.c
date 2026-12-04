/**
 * @file fcs_obst.c
 * @brief Obstacle map geometry: inflation of an obstacle into a convex octagon, and the point,
 *        segment and triangle tests against it (see fcs_obst.h).
 *
 * Every test counts its work in operations (one bounding-circle test or one polygon edge) so
 * that the planner can bound its work per step (PLN_OPS_STEP). Every constant is in
 * fcs_plan_params.h.
 */
#include <math.h>

#include "fcs_obst.h"
#include "fcs_core_params.h"

/**
 * @brief Scalar product of two north-east vectors.
 *
 * @llr LLR-FCS-OBS-001 dot shall return a.n b.n + a.e b.e.
 * @trace HLR-FCS-141
 */
static azos_f32 dot(fcs_pt_t a, fcs_pt_t b)
{
    return (a.n * b.n) + (a.e * b.e);
}

/**
 * @brief Difference of two points.
 *
 * @llr LLR-FCS-OBS-002 sub shall return a - b, component by component.
 * @trace HLR-FCS-141
 */
static fcs_pt_t sub(fcs_pt_t a, fcs_pt_t b)
{
    fcs_pt_t d;
    d.n = a.n - b.n;
    d.e = a.e - b.e;
    return d;
}

/**
 * @brief Distance between two points.
 *
 * @llr LLR-FCS-OBS-003 fcs_pt_dist shall return the distance between two points.
 * @trace HLR-FCS-141
 */
azos_f32 fcs_pt_dist(fcs_pt_t a, fcs_pt_t b)
{
    fcs_pt_t d = sub(a, b);
    return sqrtf(dot(d, d));
}

/**
 * @brief Add one operation to a work counter.
 *
 * @llr LLR-FCS-OBS-004 count shall add the given number of operations to the counter, saturating
 *      at the largest 32-bit value.
 * @trace HLR-FCS-144
 */
static void count(azos_u32 *ops, azos_u32 n)
{
    *ops = (*ops > (AZOS_U32_MAX - n)) ? AZOS_U32_MAX : (*ops + n);
}

/**
 * @brief Inflate one obstacle into its octagon.
 *
 * @llr LLR-FCS-OBS-005 fcs_obst_inflate shall give a box (half length a and half width b along
 *      and across the heading, margin M = PLN_MARGIN, k = PLN_OCT_CHAMFER) the octagon of
 *      vertices (+-(a + M), +-(b + k M)) and (+-(a + k M), +-(b + M)) in its own axes, and a
 *      cylinder (radius = half length) the regular octagon of vertex radius (r + M) PLN_OCT_SEC,
 *      vertices every PLN_OCT_STEP from its heading; it shall compute each edge's outward unit
 *      normal and offset, the centre, the radius of the bounding circle round the centre and the
 *      top raised by PLN_V_CLR. A negative half size shall count as 0.
 * @trace HLR-FCS-141
 */
void fcs_obst_inflate(azos_u8 kind, fcs_pt_t c, azos_f32 half_len, azos_f32 half_wid, azos_f32 hdg_deg,
                      azos_f32 top, fcs_obst_poly_t *p)
{
    azos_f32 psi = hdg_deg * FCS_D2R;
    azos_f32 cp = cosf(psi);
    azos_f32 sp = sinf(psi);
    azos_f32 hl = (half_len > 0.0f) ? half_len : 0.0f;
    azos_f32 hw = (half_wid > 0.0f) ? half_wid : 0.0f;
    azos_f32 a = hl + PLN_MARGIN;
    azos_f32 b = hw + PLN_MARGIN;
    azos_f32 ka = hl + (PLN_MARGIN * PLN_OCT_CHAMFER);
    azos_f32 kb = hw + (PLN_MARGIN * PLN_OCT_CHAMFER);
    /* own axes, in order round the box: x along the heading, y across it */
    const azos_f32 bx[PLN_POLY_MAX] = { a, ka, -ka, -a, -a, -ka, ka, a };
    const azos_f32 by[PLN_POLY_MAX] = { kb, b, b, kb, -kb, -b, -b, -kb };
    azos_f32 rr = (hl + PLN_MARGIN) * PLN_OCT_SEC;
    azos_u32 i;

    p->nv = (azos_u8)PLN_POLY_MAX;
    p->c = c;
    p->r = 0.0f;
    p->top = top + PLN_V_CLR;
    for (i = 0u; i < PLN_POLY_MAX; i++) {
        azos_f32 x;
        azos_f32 y;
        if (kind == (azos_u8)FCS_OBST_CYLINDER) {
            azos_f32 th = psi + ((azos_f32)i * PLN_OCT_STEP);
            x = rr * cosf(th);
            y = rr * sinf(th);
            p->v[i].n = c.n + x;
            p->v[i].e = c.e + y;
        } else {
            x = bx[i];
            y = by[i];
            p->v[i].n = c.n + ((x * cp) - (y * sp));
            p->v[i].e = c.e + ((x * sp) + (y * cp));
        }
    }
    for (i = 0u; i < PLN_POLY_MAX; i++) {
        azos_u32 j = (i + 1u) % PLN_POLY_MAX;
        fcs_pt_t d = sub(p->v[j], p->v[i]);
        fcs_pt_t r = sub(p->v[i], c);
        azos_f32 len = sqrtf(dot(d, d));
        azos_f32 rad = sqrtf(dot(r, r));
        fcs_pt_t nrm;
        nrm.n = (len > 0.0f) ? (d.e / len) : 0.0f;
        nrm.e = (len > 0.0f) ? (-d.n / len) : 0.0f;
        if (dot(nrm, r) < 0.0f) {
            nrm.n = -nrm.n;
            nrm.e = -nrm.e;
        }
        p->nrm[i] = nrm;
        p->off[i] = dot(nrm, p->v[i]);
        p->r = (rad > p->r) ? rad : p->r;
    }
}

/**
 * @brief Whether a point is inside a polygon.
 *
 * @llr LLR-FCS-OBS-006 fcs_obst_inside shall return true when the point is more than PLN_TOUCH
 *      inside every edge of the polygon; a point farther than the bounding radius from the centre
 *      shall be outside after one operation, otherwise each edge shall count one operation.
 * @trace HLR-FCS-141, HLR-FCS-144
 */
azos_bool fcs_obst_inside(const fcs_obst_poly_t *p, fcs_pt_t q, azos_u32 *ops)
{
    azos_bool in = fcs_pt_dist(q, p->c) < p->r;
    azos_u32 i;
    count(ops, 1u);
    for (i = 0u; in && (i < (azos_u32)p->nv); i++) {
        count(ops, 1u);
        in = (dot(p->nrm[i], q) - p->off[i]) < -PLN_TOUCH;
    }
    return in;
}

/**
 * @brief Part of a segment inside a polygon.
 *
 * @llr LLR-FCS-OBS-007 fcs_obst_clip shall clip the segment a + t (b - a), 0 <= t <= 1, to the
 *      polygon edge by edge (Cyrus-Beck): an edge to which the segment is parallel (projection on
 *      its normal below PLN_EPS_DEN) shall remove it unless it lies more than PLN_TOUCH inside the
 *      edge (a segment along the edge only touches it), otherwise each edge
 *      shall narrow [t0, t1]; it shall return true with t0 <= t1 when part of the segment is
 *      inside, one operation per edge.
 * @trace HLR-FCS-141, HLR-FCS-144
 */
azos_bool fcs_obst_clip(const fcs_obst_poly_t *p, fcs_pt_t a, fcs_pt_t b, azos_f32 *t0, azos_f32 *t1,
                        azos_u32 *ops)
{
    fcs_pt_t d = sub(b, a);
    azos_f32 lo = 0.0f;
    azos_f32 hi = 1.0f;
    azos_bool in = true;
    azos_u32 i;
    for (i = 0u; in && (i < (azos_u32)p->nv); i++) {
        azos_f32 num = p->off[i] - dot(p->nrm[i], a);
        azos_f32 den = dot(p->nrm[i], d);
        count(ops, 1u);
        if (fabsf(den) < PLN_EPS_DEN) {
            in = num > PLN_TOUCH;
        } else if (den > 0.0f) {
            azos_f32 t = num / den;
            hi = (t < hi) ? t : hi;
        } else {
            azos_f32 t = num / den;
            lo = (t > lo) ? t : lo;
        }
        in = in && (lo <= hi);
    }
    *t0 = lo;
    *t1 = hi;
    return in;
}

/**
 * @brief Whether a segment crosses a polygon.
 *
 * @llr LLR-FCS-OBS-008 fcs_obst_seg_hits shall return true when the part of the segment inside
 *      the polygon (fcs_obst_clip) is longer than PLN_TOUCH; a segment farther than the bounding
 *      radius from the centre shall miss after one operation.
 * @trace HLR-FCS-141, HLR-FCS-144
 */
azos_bool fcs_obst_seg_hits(const fcs_obst_poly_t *p, fcs_pt_t a, fcs_pt_t b, azos_u32 *ops)
{
    fcs_pt_t d = sub(b, a);
    fcs_pt_t ca = sub(p->c, a);
    azos_f32 dd = dot(d, d);
    azos_f32 t = (dd > 0.0f) ? (dot(ca, d) / dd) : 0.0f;
    fcs_pt_t q;
    azos_bool hit = false;
    t = (t < 0.0f) ? 0.0f : ((t > 1.0f) ? 1.0f : t);
    q.n = a.n + (t * d.n);
    q.e = a.e + (t * d.e);
    count(ops, 1u);
    if (fcs_pt_dist(q, p->c) < p->r) {
        azos_f32 t0 = 0.0f;
        azos_f32 t1 = 0.0f;
        hit = fcs_obst_clip(p, a, b, &t0, &t1, ops) && (((t1 - t0) * sqrtf(dd)) > PLN_TOUCH);
    }
    return hit;
}

/**
 * @brief Whether a triangle overlaps a polygon.
 *
 * @llr LLR-FCS-OBS-009 fcs_obst_tri_hits shall return true when an edge of the triangle crosses
 *      the polygon (fcs_obst_seg_hits) or the polygon's centre is inside the triangle (the
 *      polygon then lies within it).
 * @trace HLR-FCS-141, HLR-FCS-144
 */
azos_bool fcs_obst_tri_hits(const fcs_obst_poly_t *p, fcs_pt_t a, fcs_pt_t b, fcs_pt_t c, azos_u32 *ops)
{
    azos_bool hit = fcs_obst_seg_hits(p, a, b, ops) || fcs_obst_seg_hits(p, b, c, ops) ||
                    fcs_obst_seg_hits(p, c, a, ops);
    if (!hit) {
        fcs_pt_t ab = sub(b, a);
        fcs_pt_t bc = sub(c, b);
        fcs_pt_t ca = sub(a, c);
        fcs_pt_t qa = sub(p->c, a);
        fcs_pt_t qb = sub(p->c, b);
        fcs_pt_t qc = sub(p->c, c);
        azos_f32 s1 = (ab.n * qa.e) - (ab.e * qa.n);
        azos_f32 s2 = (bc.n * qb.e) - (bc.e * qb.n);
        azos_f32 s3 = (ca.n * qc.e) - (ca.e * qc.n);
        count(ops, 1u);
        hit = ((s1 > 0.0f) && (s2 > 0.0f) && (s3 > 0.0f)) || ((s1 < 0.0f) && (s2 < 0.0f) && (s3 < 0.0f));
    }
    return hit;
}

/**
 * @brief Distance from a point to a polygon.
 *
 * @llr LLR-FCS-OBS-010 fcs_obst_dist shall return 0 for a point inside the polygon (every edge
 *      offset not exceeded) and otherwise the shortest distance to its edges.
 * @trace HLR-FCS-141, HLR-FCS-145
 */
azos_f32 fcs_obst_dist(const fcs_obst_poly_t *p, fcs_pt_t q)
{
    azos_f32 best = 0.0f;
    azos_bool inside = true;
    azos_u32 i;
    for (i = 0u; i < (azos_u32)p->nv; i++) {
        inside = inside && ((dot(p->nrm[i], q) - p->off[i]) <= 0.0f);
    }
    if (!inside) {
        best = PLN_INF;
        for (i = 0u; i < (azos_u32)p->nv; i++) {
            fcs_pt_t a = p->v[i];
            fcs_pt_t d = sub(p->v[(i + 1u) % (azos_u32)p->nv], a);
            fcs_pt_t qa = sub(q, a);
            azos_f32 dd = dot(d, d);
            azos_f32 t = (dd > 0.0f) ? (dot(qa, d) / dd) : 0.0f;
            fcs_pt_t x;
            azos_f32 dist;
            t = (t < 0.0f) ? 0.0f : ((t > 1.0f) ? 1.0f : t);
            x.n = a.n + (t * d.n);
            x.e = a.e + (t * d.e);
            dist = fcs_pt_dist(q, x);
            best = (dist < best) ? dist : best;
        }
    }
    return best;
}

/**
 * @brief How far a point is inside a polygon.
 *
 * @llr LLR-FCS-OBS-011 fcs_obst_depth shall return, for a point within the bounding radius, the
 *      smallest of off[i] - nrm[i] . q over the edges (the distance to the nearest edge, positive
 *      inside and negative outside), one operation per edge; for a point outside the bounding
 *      circle it shall return the bounding radius less the distance to the centre (negative)
 *      after one operation.
 * @trace HLR-FCS-148
 */
azos_f32 fcs_obst_depth(const fcs_obst_poly_t *p, fcs_pt_t q, azos_u32 *ops)
{
    azos_f32 dc = fcs_pt_dist(q, p->c);
    azos_f32 depth = p->r - dc;
    azos_u32 i;
    count(ops, 1u);
    if (dc < p->r) {
        depth = PLN_INF;
        for (i = 0u; i < (azos_u32)p->nv; i++) {
            azos_f32 d = p->off[i] - dot(p->nrm[i], q);
            count(ops, 1u);
            depth = (d < depth) ? d : depth;
        }
    }
    return depth;
}
