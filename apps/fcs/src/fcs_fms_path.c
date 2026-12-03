/**
 * @file fcs_fms_path.c
 * @brief Flight management over obstacles: the obstacle list uploaded with the route (check and
 *        cross-lane agreement), the obstacle map, the planner job and the path flown, the FMS's
 *        own hover holds, the obstacle proximity monitor, the go-around check and the path in
 *        the telemetry; and the sensed obstacles kept by the lanes (fcs_vis.c), put in the map
 *        after the uploaded ones, with the plan and the hold they cause.
 *
 * The route and its obstacle list carry the same upload number. When the route is loaded the
 * FMS waits for that list (PATH_PLANNING), agrees it with the other lanes, inflates it into the
 * map and plans; the path replaces the route when the plan is done. Without obstacles the path
 * is the route itself. Every lane plans from the same rounded start, wind and climb rate, so
 * every lane finds the same path, which the lanes compare by its CRC (fcs_fms.c equalise).
 *
 * Requirements: HLR-FCS-140 to HLR-FCS-149, HLR-FCS-304 to HLR-FCS-306 in docs/do178c/SRS-HLR.md;
 * design: docs/design/obstacle-avoidance.md section 8, docs/design/sensed-obstacles.md.
 */
#include <math.h>
#include <stddef.h>
#include <string.h>

#include "fcs_fms.h"
#include "fcs_internal.h"
#include "fcs_util.h"
#include "fcs_util_params.h"
#include "obst_icd.h"

AZOS_STATIC_ASSERT(((azos_u32)FCS_OBST_BOX == (azos_u32)HAL_OBST_BOX) &&
                       ((azos_u32)FCS_OBST_CYLINDER == (azos_u32)HAL_OBST_CYLINDER),
                   fms_obstacle_kinds_match);

/**
 * @brief Report or clear one FMS fault of the path planning.
 *
 * @llr LLR-FCS-FMP-001 path_fault shall set the bit of the given fault in the FMS fault word with
 *      its detail when the fault is active, and clear the bit when it is not.
 * @trace HLR-FCS-132, HLR-FCS-140
 */
static void path_fault(fcs_fms_t *f, fcs_fms_flt_t code, azos_u8 detail, azos_bool active)
{
    azos_u32 bit = (azos_u32)1u << (azos_u32)code;
    if (active) {
        f->flt.active = f->flt.active | bit;
        f->flt.detail[code] = detail;
    } else {
        f->flt.active = f->flt.active & ~bit;
    }
}

/**
 * @brief Round a value to a step.
 *
 * @llr LLR-FCS-FMP-002 quant shall return the multiple of the step nearest to the value (a
 *      value half way rounded away from zero).
 * @trace HLR-FCS-140
 */
static azos_f32 quant(azos_f32 x, azos_f32 step)
{
    return roundf(x / step) * step;
}

/**
 * @brief Check this lane's latest obstacle list.
 *
 * @llr LLR-FCS-FMP-003 An obstacle list read through the HAL with a non-zero upload number and a
 *      number or CRC different from the last list seen shall be checked: its count, then its CRC
 *      (obst_icd_crc of its fields), then its shapes, positions, sizes, headings and heights
 *      (obst_icd_check); a valid list shall be kept as the candidate, and a refused list shall
 *      leave the candidate and the map unchanged.
 * @llr LLR-FCS-FMP-004 While the latest list is refused, a CRC failure shall report
 *      FMS_FLT_OBST_CRC and any other failure FMS_FLT_OBST_VALUE with the obstacle at fault.
 * @trace HLR-FCS-140, HLR-FCS-141
 */
static void obst_read(fcs_fms_t *f, const fcs_fms_in_t *in)
{
    const hal_obstacles_t *o = in->obst;
    if (in->obst_rd && (o != NULL) && (o->id != 0u) && ((o->id != f->ob_id) || (o->crc != f->ob_crc))) {
        azos_u8 bad = 0u;
        f->ob_id = o->id;
        f->ob_crc = o->crc;
        f->ob_stat = (azos_u8)obst_icd_check(o, &bad);
        if ((f->ob_stat != (azos_u8)OBST_ICD_E_COUNT) && (obst_icd_crc(o) != o->crc)) {
            f->ob_stat = (azos_u8)OBST_ICD_E_CRC;
            bad = 0u;
        }
        f->ob_bad = bad;
        if (f->ob_stat == (azos_u8)OBST_ICD_OK) {
            f->ob_cand = *o;
        }
    }
    path_fault(f, FMS_FLT_OBST_CRC, 0u, f->ob_stat == (azos_u8)OBST_ICD_E_CRC);
    path_fault(f, FMS_FLT_OBST_VALUE, f->ob_bad,
               (f->ob_stat != (azos_u8)OBST_ICD_OK) && (f->ob_stat != (azos_u8)OBST_ICD_E_CRC));
}

/**
 * @brief Put the kept sensed obstacles in the map after the uploaded ones.
 *
 * @llr LLR-FCS-FMP-030 sensed_add shall replace the obstacles of the map after the uploaded ones
 *      by the kept sensed obstacles, each inflated as a box (fcs_obst_inflate) from its centre in
 *      the frame of the route's reference point, its half length, half width, heading and its top
 *      above the map's origin elevation, as many as PLN_OBST_MAX leaves room for; it shall record
 *      the set's version and how many were left out. The uploaded obstacles are not changed.
 * @trace HLR-FCS-304
 */
static void sensed_add(fcs_fms_t *f, const fcs_vis_set_t *s)
{
    azos_u8 n = f->map_up;
    azos_u8 out = 0u;
    azos_u8 i;
    if (s != NULL) {
        for (i = 0u; (i < s->n) && (i < (azos_u8)FVS_BOX_MAX); i++) {
            const fcs_vis_box_t *b = &s->box[i];
            if (n < (azos_u8)PLN_OBST_MAX) {
                fcs_pt_t c;
                fcs_frame_point(&f->uf, b->pos, &c.n, &c.e);
                fcs_obst_inflate((azos_u8)FCS_OBST_BOX, c, b->half_len, b->half_wid, b->hdg_deg, b->top - f->map_elev,
                                 &f->map.p[n]);
                n++;
            } else {
                out++;
            }
        }
        f->sen_ver = s->ver;
    }
    for (i = n; (i < f->map.n) && (i < (azos_u8)PLN_OBST_MAX); i++) {
        (void)memset(&f->map.p[i], 0, sizeof(f->map.p[i]));
    }
    f->map.n = n;
    f->sen_out = out;
}

/**
 * @brief Build the obstacle map from the candidate list.
 *
 * @llr LLR-FCS-FMP-005 map_build shall inflate every obstacle of the candidate list (at most
 *      PLN_OBST_MAX) with fcs_obst_inflate from its shape, centre, half length, half width,
 *      heading and top (its bottom is not used: nothing is flown under), and record the map's
 *      upload number, CRC and the loaded route's origin elevation; the kept sensed obstacles
 *      shall follow (sensed_add).
 * @trace HLR-FCS-141, HLR-FCS-304
 */
static void map_build(fcs_fms_t *f, const fcs_vis_set_t *s)
{
    const hal_obstacles_t *o = &f->ob_cand;
    azos_u8 n = (o->n > PLN_OBST_MAX) ? (azos_u8)PLN_OBST_MAX : o->n;
    azos_u8 i;
    (void)memset(&f->map, 0, sizeof(f->map));
    for (i = 0u; i < n; i++) {
        const hal_obst_t *b = &o->obst[i];
        fcs_pt_t c;
        c.n = b->n;
        c.e = b->e;
        fcs_obst_inflate(b->kind, c, b->half_len, b->half_wid, b->hdg_deg, b->top, &f->map.p[i]);
    }
    f->map.n = n;
    f->map_up = n;
    f->map_ok = true;
    f->map_id = o->id;
    f->map_crc = o->crc;
    f->map_elev = f->route.elev;
    sensed_add(f, s);
}

/**
 * @brief Start a plan from a given start.
 *
 * @llr LLR-FCS-FMP-006 plan_begin_at shall start the planner job on the loaded route and the map
 *      from the given start (in the frame of the route's reference point, the frame of the map)
 *      and the present altitude above the reference elevation rounded to PLN_START_Q, the
 *      estimated wind (in the axes of that frame) rounded to PLN_WIND_Q, the given first route
 *      waypoint and the FMS climb rate (FMS_CLIMB_OEI with one engine inoperative, else
 *      FMS_CLIMB_MAX), note whether the start is a lead-in point and the engine state, and set
 *      the path state PLANNING.
 * @trace HLR-FCS-140, HLR-FCS-146, HLR-FCS-305
 */
static void plan_begin_at(fcs_fms_t *f, const fcs_fms_in_t *in, azos_u8 first, fcs_pt_t start, azos_bool lead)
{
    fcs_plan_req_t rq;
    (void)memset(&rq, 0, sizeof(rq));
    rq.route = f->route;
    rq.start = start;
    rq.start_alt = quant(in->alt - f->route.elev, PLN_START_Q);
    rq.first = first;
    rq.wind.n = quant(in->uwind_n, PLN_WIND_Q);
    rq.wind.e = quant(in->uwind_e, PLN_WIND_Q);
    rq.climb = in->oei ? FMS_CLIMB_OEI : FMS_CLIMB_MAX;
    f->plan_lead = lead;
    f->plan_oei = in->oei;
    fcs_plan_start(&f->plan, &rq, &f->map);
    f->pstate = (azos_u8)PATH_PLANNING;
}

/**
 * @brief Start a plan from the present position.
 *
 * @llr LLR-FCS-FMP-036 plan_begin shall start a plan (plan_begin_at) from the present position
 *      rounded to PLN_START_Q, not a lead-in point.
 * @trace HLR-FCS-140, HLR-FCS-146
 */
static void plan_begin(fcs_fms_t *f, const fcs_fms_in_t *in, azos_u8 first)
{
    fcs_pt_t s;
    s.n = quant(in->upos_n, PLN_START_Q);
    s.e = quant(in->upos_e, PLN_START_Q);
    plan_begin_at(f, in, first, s, false);
}

/**
 * @brief Start a plan in forward flight from the lead-in point ahead.
 *
 * @llr LLR-FCS-FMP-035 plan_ahead shall start a plan (plan_begin_at) from a lead-in point: the
 *      present position rounded to PLN_START_Q plus PLN_LEAD_S times the ground velocity (in the
 *      axes of the map's frame, each component rounded to PLN_VEL_Q), rounded to PLN_START_Q; or,
 *      while the active point of the path flown is a lead-in point (PLN_F_START) still ahead
 *      along the ground velocity, that point. The lead-in point shall be used only in forward
 *      flight, airborne, nearer than the given first route waypoint, outside every margin of
 *      the map and with the way to it from the present position crossing none, for obstacles
 *      whose raised top is above the present altitude; otherwise the plan shall start from the
 *      present position.
 * @trace HLR-FCS-305
 */
static void plan_ahead(fcs_fms_t *f, const fcs_fms_in_t *in, azos_u8 first)
{
    fcs_pt_t a;
    fcs_pt_t b;
    azos_f32 vn = quant(in->uvel_n, PLN_VEL_Q);
    azos_f32 ve = quant(in->uvel_e, PLN_VEL_Q);
    azos_f32 z = in->alt - f->map_elev;
    azos_u32 ops = 0u;
    azos_bool ok = in->fwd && !in->on_ground && (first < f->route.n);
    azos_u8 i;
    a.n = quant(in->upos_n, PLN_START_Q);
    a.e = quant(in->upos_e, PLN_START_Q);
    b.n = quant(a.n + (vn * PLN_LEAD_S), PLN_START_Q);
    b.e = quant(a.e + (ve * PLN_LEAD_S), PLN_START_Q);
    if (ok && (f->to == 0u) && (f->np > 0u) && ((f->pt[0].flags & (azos_u8)PLN_F_START) != 0u)) {
        /* still flying to the lead-in point of the path flown: plan again from it */
        fcs_pt_t l;
        fcs_frame_point(&f->uf, f->gpt[0], &l.n, &l.e);
        if ((((l.n - a.n) * vn) + ((l.e - a.e) * ve)) > 0.0f) {
            b = l;
        }
    }
    if (ok) {
        fcs_pt_t w;
        w.n = f->route.wpt[first].n;
        w.e = f->route.wpt[first].e;
        ok = fcs_pt_dist(a, b) < fcs_pt_dist(a, w);
    }
    for (i = 0u; ok && (i < f->map.n) && (i < (azos_u8)PLN_OBST_MAX); i++) {
        const fcs_obst_poly_t *p = &f->map.p[i];
        if ((p->top > z) && (fcs_obst_inside(p, b, &ops) || fcs_obst_seg_hits(p, a, b, &ops))) {
            ok = false;
        }
    }
    plan_begin_at(f, in, first, ok ? b : a, ok);
}

/**
 * @brief Fly the loaded route as uploaded (no obstacle).
 *
 * @llr LLR-FCS-FMP-007 route_path shall load the loaded route as the path (fcs_fms_load), start
 *      the leg at the present position and take the present position as the path's start.
 * @trace HLR-FCS-140, HLR-FCS-146
 */
static void route_path(fcs_fms_t *f, const fcs_fms_in_t *in)
{
    hal_route_t r = f->up;
    fcs_fms_load(f, &r);
    fcs_fms_from_here(f, in);
    f->path_start.n = in->upos_n;
    f->path_start.e = in->upos_e;
}

/**
 * @brief Fly the path of a finished plan.
 *
 * @llr LLR-FCS-FMP-008 path_load shall make the points of the finished plan after its start the
 *      path flown (from its start when the plan started from a lead-in point and, in forward
 *      flight, the start is still ahead of the present position along the ground velocity: the
 *      start then a fly-by point at the speed of the point after it), each with its WGS-84
 *      position (that of the route waypoint for a point within
 *      FMS_EPS_D of it, otherwise the position of the point of the frame of the route's
 *      reference point, fcs_frame_geo), with the plan's CRC and start, compute its geometry
 *      (fcs_fms_path_geometry),
 *      start the leg at the present position, set the path state READY, end a hold kept while
 *      planning and clear the go-around blocked fault.
 * @trace HLR-FCS-146
 */
static void path_load(fcs_fms_t *f, const fcs_fms_in_t *in)
{
    azos_f32 ahead = ((f->plan.path[0].n - in->upos_n) * in->uvel_n) + ((f->plan.path[0].e - in->upos_e) * in->uvel_e);
    azos_bool lead = f->plan_lead && (f->plan.n > 1u) && in->fwd && (ahead > 0.0f);
    azos_u8 s0 = lead ? (azos_u8)0u : (azos_u8)1u;
    azos_u8 n = (f->plan.n > s0) ? (azos_u8)(f->plan.n - s0) : 0u;
    azos_u8 k;
    (void)memset(f->pt, 0, sizeof(f->pt));
    for (k = 0u; (k < n) && (((azos_u32)k + s0) < PLN_PATH_MAX); k++) {
        const fcs_plan_pt_t *q = &f->plan.path[k + s0];
        azos_u8 w = (q->wpt < f->route.n) ? q->wpt : 0u;
        fcs_pt_t a;
        fcs_pt_t b;
        a.n = q->n;
        a.e = q->e;
        b.n = f->route.wpt[w].n;
        b.e = f->route.wpt[w].e;
        f->pt[k] = *q;
        f->gpt[k] = (fcs_pt_dist(a, b) < FMS_EPS_D) ? f->up.wpt[w].pos : fcs_frame_geo(&f->uf, q->n, q->e);
    }
    f->np = k;
    if ((s0 == 0u) && (k > 1u)) {
        f->pt[0].spd = f->pt[1].spd;
        f->pt[0].type = (azos_u8)HAL_WPT_FLYBY;
    }
    f->path_crc = f->plan.crc;
    f->path_start.n = f->plan.path[0].n;
    f->path_start.e = f->plan.path[0].e;
    fcs_fms_path_geometry(f);
    fcs_fms_from_here(f, in);
    f->pstate = (azos_u8)PATH_READY;
    if (f->ph_hold == (azos_u8)FMS_PH_PLAN) {
        f->ph_hold = (azos_u8)FMS_PH_NONE;
    }
    path_fault(f, FMS_FLT_GA_BLOCKED, 0u, false);
}

/**
 * @brief Hold a hover where the aircraft is.
 *
 * @llr LLR-FCS-FMP-009 enter_hold shall, when no hold is kept, record the present position and
 *      altitude as where the hold starts, and keep the more severe of the present hold and the
 *      given one (planning, then no path, then proximity).
 * @trace HLR-FCS-146, HLR-FCS-147, HLR-FCS-148
 */
static void enter_hold(fcs_fms_t *f, const fcs_fms_in_t *in, azos_u8 why)
{
    if (f->ph_hold == (azos_u8)FMS_PH_NONE) {
        f->hold_n = in->upos_n;
        f->hold_e = in->upos_e;
        f->hold_alt = in->alt;
    }
    if (why > f->ph_hold) {
        f->ph_hold = why;
    }
}

/**
 * @brief Agree the obstacle list of the loaded route with the other lanes.
 *
 * @llr LLR-FCS-FMP-010 When this lane's latest list is valid and carries the loaded route's
 *      upload number, and the map does not hold it, the list shall be put in the map
 *      (map_build) once every other fresh, operating lane reports the same upload number and
 *      CRC with a valid check. When the map replaces another list of the same route during a
 *      mission with a path, a plan shall start from the lead-in point (plan_ahead) to the
 *      waypoint the active point leads to, the path flown being kept until it is done;
 *      otherwise an empty map shall make the route the path (route_path), in a mission (a new
 *      route in flight) a plan shall start from the lead-in point (plan_ahead) to waypoint 0, and
 *      any other start shall be a plan from the present position to waypoint 0 (plan_begin).
 * @llr LLR-FCS-FMP-011 Lanes disagreeing for FMS_AGREE_MS shall report FMS_FLT_OBST_MISMATCH
 *      with the disagreeing lanes.
 * @llr LLR-FCS-FMP-012 Without the agreed list of the loaded route for PLN_OBST_WAIT_MS since it
 *      was loaded, the FMS shall report FMS_FLT_OBST_MISSING and a path state PLANNING shall
 *      become FAILED.
 * @trace HLR-FCS-140, HLR-FCS-141, HLR-FCS-147
 */
static void obst_agree(fcs_fms_t *f, const fcs_fms_in_t *in)
{
    azos_u8 n = (in->n_eq < FMS_PEERS) ? in->n_eq : (azos_u8)FMS_PEERS;
    azos_u8 mism = 0u;
    azos_u8 j;
    azos_bool have = f->map_ok && (f->map_id == f->route.id);
    azos_bool own = (f->ob_id == f->route.id) && (f->ob_stat == (azos_u8)OBST_ICD_OK);
    azos_bool missing;
    azos_bool resume = false;
    if (own && (!have || (f->map_crc != f->ob_crc))) {
        for (j = 0u; j < n; j++) {
            if ((in->eq_ob_id[j] != f->ob_id) || (in->eq_ob_crc[j] != f->ob_crc) ||
                (in->eq_ob_stat[j] != (azos_u8)OBST_ICD_OK)) {
                mism = (azos_u8)(mism | (azos_u8)(1u << ((in->eq_lane[j] < HAL_LANES) ? in->eq_lane[j] : 0u)));
            }
        }
        if (mism == 0u) {
            resume = have && f->started && (f->np > 0u);
            map_build(f, in->sensed);
            f->ob_pend = 0u;
            have = true;
            if (resume) {
                plan_ahead(f, in, f->pt[f->to].wpt);
            } else if (f->map.n == 0u) {
                route_path(f, in);
            } else if (f->started) {
                plan_ahead(f, in, 0u);
            } else {
                plan_begin(f, in, 0u);
            }
        } else if (f->ob_pend < AZOS_U16_MAX) {
            f->ob_pend++;
        } else {
            /* saturated */
        }
    } else {
        f->ob_pend = 0u;
    }
    path_fault(f, FMS_FLT_OBST_MISMATCH, mism, f->ob_pend >= FMS_STEPS(FMS_AGREE_MS));
    if (have) {
        f->ob_wait = 0u;
    } else if (f->ob_wait < AZOS_U16_MAX) {
        f->ob_wait++;
    } else {
        /* saturated */
    }
    missing = !have && (f->ob_wait >= FMS_STEPS(PLN_OBST_WAIT_MS));
    if (missing && (f->pstate == (azos_u8)PATH_PLANNING)) {
        f->pstate = (azos_u8)PATH_FAILED;
    }
    path_fault(f, FMS_FLT_OBST_MISSING, 0u, missing);
}

/**
 * @brief Run the planner job.
 *
 * @llr LLR-FCS-FMP-013 While the planner job is busy, each step shall give it PLN_OPS_STEP
 *      operations; a finished plan shall become the path (path_load); a failed plan shall set
 *      the path state FAILED and turn a hold kept while planning into a no-path hold.
 * @llr LLR-FCS-FMP-014 While the path state is FAILED because of a failed plan, the FMS shall
 *      report FMS_FLT_PLAN_GOAL for a waypoint or landing column inside a margin and
 *      FMS_FLT_NO_PATH otherwise, with the route waypoint at fault.
 * @trace HLR-FCS-144, HLR-FCS-146, HLR-FCS-147
 */
static void plan_run(fcs_fms_t *f, const fcs_fms_in_t *in)
{
    azos_bool failed;
    if (f->plan.state == (azos_u8)PLN_BUSY) {
        fcs_plan_step(&f->plan, PLN_OPS_STEP);
        if (f->plan.state == (azos_u8)PLN_DONE) {
            path_load(f, in);
        } else if (f->plan.state == (azos_u8)PLN_FAILED) {
            f->pstate = (azos_u8)PATH_FAILED;
            if (f->ph_hold == (azos_u8)FMS_PH_PLAN) {
                f->ph_hold = (azos_u8)FMS_PH_NOPATH;
            }
        } else {
            /* planning */
        }
    }
    failed = (f->pstate == (azos_u8)PATH_FAILED) && (f->plan.state == (azos_u8)PLN_FAILED);
    path_fault(f, FMS_FLT_PLAN_GOAL, f->plan.bad, failed && (f->plan.err == (azos_u8)PLN_E_GOAL));
    path_fault(f, FMS_FLT_NO_PATH, f->plan.bad, failed && (f->plan.err != (azos_u8)PLN_E_GOAL));
}

/**
 * @brief Where the path flown first crosses a sensed obstacle.
 *
 * @llr LLR-FCS-FMP-031 sensed_cross shall follow the path flown from the aircraft through the
 *      remaining path points (in the frame of the route's reference point) for at most FVS_LOOK_M,
 *      and return the distance along it to the first entry into the margin of a sensed obstacle
 *      of the map that a leg crosses for more than FVS_CLIP_MIN_M (fcs_obst_clip) while the
 *      obstacle's raised top is above the lower of the leg's start (the aircraft for the first
 *      leg) and end altitudes; -1 when none is crossed.
 * @trace HLR-FCS-305, HLR-FCS-306
 */
static azos_f32 sensed_cross(const fcs_fms_t *f, const fcs_fms_in_t *in)
{
    azos_f32 best = -1.0f;
    azos_f32 acc = 0.0f;
    azos_f32 z0 = in->alt;
    azos_u32 ops = 0u;
    fcs_pt_t a;
    azos_u8 k;
    a.n = in->upos_n;
    a.e = in->upos_e;
    for (k = f->to; (k < f->np) && (k < (azos_u8)PLN_PATH_MAX) && (acc <= FVS_LOOK_M) && (best < 0.0f); k++) {
        fcs_pt_t b;
        azos_f32 len;
        azos_f32 z = ((f->alt_msl[k] < z0) ? f->alt_msl[k] : z0) - f->map_elev;
        azos_u8 i;
        fcs_frame_point(&f->uf, f->gpt[k], &b.n, &b.e);
        len = fcs_pt_dist(a, b);
        for (i = f->map_up; (i < f->map.n) && (i < (azos_u8)PLN_OBST_MAX); i++) {
            const fcs_obst_poly_t *p = &f->map.p[i];
            azos_f32 t0 = 0.0f;
            azos_f32 t1 = 1.0f;
            if ((p->top > z) && fcs_obst_clip(p, a, b, &t0, &t1, &ops) && (((t1 - t0) * len) > FVS_CLIP_MIN_M)) {
                azos_f32 d = acc + (t0 * len);
                best = ((best < 0.0f) || (d < best)) ? d : best;
            }
        }
        acc += len;
        a = b;
        z0 = f->alt_msl[k];
    }
    return best;
}

/**
 * @brief The sensed obstacles of one step: the map, the plan and the hold they cause.
 *
 * @llr LLR-FCS-FMP-032 With the agreed map of the loaded route, a version of the kept sensed set
 *      other than the map's, and the planner job not busy, the sensed part of the map shall be
 *      rebuilt (sensed_add). Then, in a mission with a ready path in CLIMB, CRUISE, DESCENT,
 *      APPROACH or GO_AROUND, when the path flown crosses a sensed obstacle (sensed_cross), a plan
 *      shall start from the present position to the waypoint the active point leads to, the path
 *      flown being kept until it is done, and the FMS shall be avoiding a sensed obstacle.
 * @llr LLR-FCS-FMP-033 While avoiding and the plan runs, the FMS, engaged and airborne, shall hold
 *      a hover (enter_hold, planning) once the distance along the path flown to the crossing is
 *      within the stopping distance: the ground speed times FVS_STOP_REACT_S, plus its square over
 *      twice FVS_STOP_DECEL, plus FVS_STOP_BUF_M. Avoiding shall end when the plan is done and its
 *      path ready, or out of a mission; a failed plan keeps it (with the no-path hold).
 * @llr LLR-FCS-FMP-034 With sensed obstacles left out of the map, in a mission, engaged, airborne
 *      and out of TAKEOFF, the FMS shall hold a hover (enter_hold, no path).
 * @trace HLR-FCS-304, HLR-FCS-305, HLR-FCS-306
 */
static void sensed_step(fcs_fms_t *f, const fcs_fms_in_t *in)
{
    const fcs_vis_set_t *s = in->sensed;
    azos_bool have = f->map_ok && (f->map_id == f->route.id);
    azos_bool on_path = f->started && (f->np > 0u) &&
                        ((f->phase == (azos_u8)FMS_CLIMB) || (f->phase == (azos_u8)FMS_CRUISE) ||
                         (f->phase == (azos_u8)FMS_DESCENT) || (f->phase == (azos_u8)FMS_APPROACH) ||
                         (f->phase == (azos_u8)FMS_GO_AROUND));
    f->sen_d = -1.0f;
    if (have && (s != NULL) && (s->ver != f->sen_ver) && (f->plan.state != (azos_u8)PLN_BUSY)) {
        sensed_add(f, s);
        if (on_path && (f->pstate == (azos_u8)PATH_READY)) {
            f->sen_d = sensed_cross(f, in);
            if (f->sen_d >= 0.0f) {
                plan_ahead(f, in, f->pt[f->to].wpt);
                f->sen_avoid = true;
            }
        }
    }
    if (!f->started) {
        f->sen_avoid = false;
    } else if (f->sen_avoid && (f->plan.state == (azos_u8)PLN_BUSY)) {
        azos_f32 v = sqrtf((in->tvn * in->tvn) + (in->tve * in->tve));
        azos_f32 stop = (v * FVS_STOP_REACT_S) + (((v * v) * UTL_HALF) / FVS_STOP_DECEL) + FVS_STOP_BUF_M;
        f->sen_d = sensed_cross(f, in);
        if ((f->sen_d >= 0.0f) && (f->sen_d <= stop) && in->engaged && !in->on_ground) {
            enter_hold(f, in, (azos_u8)FMS_PH_PLAN);
        }
    } else if (f->sen_avoid && (f->pstate == (azos_u8)PATH_READY)) {
        f->sen_avoid = false;
    } else {
        /* not avoiding, or the plan failed (no-path hold) */
    }
    if ((f->sen_out > 0u) && f->started && in->engaged && !in->on_ground && (f->phase != (azos_u8)FMS_TAKEOFF)) {
        enter_hold(f, in, (azos_u8)FMS_PH_NOPATH);
    }
}

/**
 * @brief A route has been loaded while the HAL reads obstacle lists.
 *
 * @llr LLR-FCS-FMP-015 fcs_fms_path_route shall load the candidate route (at most HAL_ROUTE_MAX
 *      waypoints) as uploaded and in the frame of its reference point (fcs_fms_route_local)
 *      without changing the path flown, clear the go-around count and the elevation
 *      monitor, stop the planner job, set the path state PLANNING and restart the wait for the
 *      obstacle list; before the mission it shall also drop the path (the FMS is then not
 *      available) and set the phase PREFLIGHT.
 * @trace HLR-FCS-121, HLR-FCS-140
 */
void fcs_fms_path_route(fcs_fms_t *f)
{
    f->up = f->cand;
    if (f->up.n > HAL_ROUTE_MAX) {
        f->up.n = (azos_u8)HAL_ROUTE_MAX;
    }
    fcs_fms_route_local(&f->up, &f->route, &f->uf);
    fcs_fms_route_msa(f);
    f->lf_ok = false;
    f->loaded = f->route.n > 0u;
    f->ga = 0u;
    f->elev_bad = false;
    f->elev_timer = 0u;
    path_fault(f, FMS_FLT_ELEV, 0u, false);
    fcs_plan_reset(&f->plan);
    f->pstate = (azos_u8)PATH_PLANNING;
    f->ob_wait = 0u;
    f->ob_pend = 0u;
    if (!f->started) {
        f->np = 0u;
        f->phase = (azos_u8)FMS_PREFLIGHT;
    }
}

/**
 * @brief Path planning of one FMS step.
 *
 * @llr LLR-FCS-FMP-016 Each step shall check the obstacle list read (obst_read) and, with the FMS
 *      not engaged, end any hold, asking for a new plan from the present position at the next
 *      engagement.
 * @llr LLR-FCS-FMP-017 With a route loaded, obstacle lists read by the HAL, a valid position and
 *      a finite position, altitude and wind, each step shall agree the list (obst_agree) and run
 *      the planner job (plan_run); a plan is never started from a position that is not valid.
 * @llr LLR-FCS-FMP-018 With obstacles in the map of the loaded route and the path READY, a change
 *      of the one-engine-inoperative state since the plan started, in CLIMB, CRUISE or DESCENT,
 *      shall start a plan from the lead-in point (plan_ahead) to the waypoint the active point
 *      leads to; the path flown shall be kept until it is done.
 * @llr LLR-FCS-FMP-019 With the path FAILED in a mission, the FMS engaged, airborne and out of
 *      TAKEOFF, the FMS shall hold a hover (enter_hold, no path); the sensed obstacles shall then
 *      be taken (sensed_step).
 * @trace HLR-FCS-140, HLR-FCS-146, HLR-FCS-147, HLR-FCS-304
 */
void fcs_fms_path_step(fcs_fms_t *f, const fcs_fms_in_t *in)
{
    azos_bool finite = fcs_finite(in->upos_n) && fcs_finite(in->upos_e) && fcs_finite(in->alt) &&
                       fcs_finite(in->uwind_n) && fcs_finite(in->uwind_e);
    azos_bool en_route = (f->phase == (azos_u8)FMS_CLIMB) || (f->phase == (azos_u8)FMS_CRUISE) ||
                         (f->phase == (azos_u8)FMS_DESCENT);
    obst_read(f, in);
    if (!in->engaged && (f->ph_hold != (azos_u8)FMS_PH_NONE)) {
        f->ph_hold = (azos_u8)FMS_PH_NONE;
        f->replan = true;
    }
    if (f->loaded && in->obst_sup && finite && in->pos_ok) {
        obst_agree(f, in);
        plan_run(f, in);
        if (f->map_ok && (f->map_id == f->route.id) && (f->map.n > 0u) && f->started && (f->np > 0u) &&
            (f->pstate == (azos_u8)PATH_READY) && (in->oei != f->plan_oei) && en_route) {
            plan_ahead(f, in, f->pt[f->to].wpt);
            plan_run(f, in);
        }
        if ((f->pstate == (azos_u8)PATH_FAILED) && f->started && in->engaged && !in->on_ground &&
            (f->phase != (azos_u8)FMS_TAKEOFF)) {
            enter_hold(f, in, (azos_u8)FMS_PH_NOPATH);
        }
        sensed_step(f, in);
    }
}

/**
 * @brief An engagement of the FMS.
 *
 * @llr LLR-FCS-FMP-020 With obstacles in the map of the loaded route, the first engagement of a
 *      mission farther than PLN_JOIN_D from the path's start, or a later engagement after a hold
 *      was ended, shall start a plan from the present position (plan_begin) to the waypoint the
 *      active point leads to and hold a hover until it is done (enter_hold, planning). The request for a new
 *      plan shall then be cleared.
 * @trace HLR-FCS-146
 */
void fcs_fms_path_engage(fcs_fms_t *f, const fcs_fms_in_t *in, azos_bool first)
{
    azos_bool obst = in->obst_sup && f->map_ok && (f->map_id == f->route.id) && (f->map.n > 0u) && (f->np > 0u);
    fcs_pt_t q;
    q.n = in->upos_n;
    q.e = in->upos_e;
    if (obst && ((first && (fcs_pt_dist(q, f->path_start) > PLN_JOIN_D)) || (!first && f->replan))) {
        plan_begin(f, in, f->pt[f->to].wpt);
        enter_hold(f, in, (azos_u8)FMS_PH_PLAN);
    }
    f->replan = false;
}

/**
 * @brief The FMS's own hover hold.
 *
 * @llr LLR-FCS-FMP-021 With a hold kept, airborne and out of TAKEOFF, fcs_fms_path_hold shall
 *      engage HOVER (the guidance decelerates and holds the position where the aircraft stops),
 *      give no lateral command, command the vertical speed FMS_K_H times the error to the hold
 *      altitude (from -FMS_DESC_MAX to FMS_CLIMB_HOVER, none under AUTO LAND), a speed target of
 *      0, and return true; otherwise it shall return false.
 * @trace HLR-FCS-147, HLR-FCS-148
 */
azos_bool fcs_fms_path_hold(fcs_fms_t *f, const fcs_fms_in_t *in, fcs_fms_out_t *out)
{
    azos_bool h = (f->ph_hold != (azos_u8)FMS_PH_NONE) && !in->on_ground && (f->phase != (azos_u8)FMS_TAKEOFF);
    if (h) {
        out->ap_set = (azos_u16)(out->ap_set | AP_HOVER);
        f->cmd.lat = false;
        f->cmd.hdot_cmd = fcs_clamp(FMS_K_H * (f->hold_alt - in->alt), -FMS_DESC_MAX, FMS_CLIMB_HOVER);
        f->cmd.alt_tgt = f->hold_alt;
        f->cmd.vert = !in->auto_land;
        f->tlm.spd_tgt = 0.0f;
    }
    return h;
}

/**
 * @brief Obstacle proximity monitor.
 *
 * @llr LLR-FCS-FMP-022 Airborne with valid navigation and an obstacle map, the FMS shall find the
 *      obstacle the aircraft is deepest into among those whose top plus PLN_PROX_V is above it,
 *      counting only depths beyond PLN_MARGIN - PLN_PROX_D inside the inflated octagon
 *      (fcs_obst_depth): closer than PLN_PROX_D to the obstacle.
 * @llr LLR-FCS-FMP-023 It shall report FMS_FLT_PROXIMITY with that obstacle and give a shaker
 *      level from PLN_PROX_CUE at PLN_PROX_D rising to 1 at the obstacle (0 when none).
 * @llr LLR-FCS-FMP-024 When the proximity starts with the FMS engaged in a mission, the FMS shall
 *      hold a hover (enter_hold, proximity).
 * @trace HLR-FCS-148
 */
void fcs_fms_prox(fcs_fms_t *f, const fcs_fms_in_t *in, azos_bool engaged)
{
    azos_u8 was = f->prox;
    azos_u8 idx = 0u;
    azos_f32 best = 0.0f;
    azos_u32 ops = 0u;
    azos_u8 i;
    if (in->obst_sup && f->map_ok && !in->on_ground && in->nav_ok) {
        fcs_pt_t q;
        azos_f32 z = in->alt - f->map_elev;
        q.n = in->upos_n;
        q.e = in->upos_e;
        for (i = 0u; (i < f->map.n) && (i < PLN_OBST_MAX); i++) {
            const fcs_obst_poly_t *p = &f->map.p[i];
            if (z < ((p->top - PLN_V_CLR) + PLN_PROX_V)) {
                azos_f32 x = fcs_obst_depth(p, q, &ops) - (PLN_MARGIN - PLN_PROX_D);
                if (x > best) {
                    best = x;
                    idx = (azos_u8)(i + 1u);
                }
            }
        }
    }
    f->prox = idx;
    f->prox_lvl = (idx != 0u) ? fcs_clamp(PLN_PROX_CUE + (((1.0f - PLN_PROX_CUE) * best) / PLN_PROX_D), 0.0f, 1.0f)
                              : 0.0f;
    path_fault(f, FMS_FLT_PROXIMITY, (idx != 0u) ? (azos_u8)(idx - 1u) : 0u, idx != 0u);
    if ((idx != 0u) && (was == 0u) && engaged && f->started) {
        enter_hold(f, in, (azos_u8)FMS_PH_PROX);
    }
}

/**
 * @brief Whether a go-around is clear of the obstacles.
 *
 * @llr LLR-FCS-FMP-025 With an obstacle map and a path, in the frame of the route's reference
 *      point (the final track is given in the flight frame, whose axes are those of that frame
 *      at the landing point), fcs_fms_ga_clear shall return false, and
 *      report FMS_FLT_GA_BLOCKED with the obstacle, when an obstacle whose raised top is above
 *      the aircraft crosses the climb-out (PLN_GA_LEN from the present position along the final
 *      track) or the leg from its end to the re-entry fix (FMS_FIX_DIST before the landing point
 *      on the final track), or an obstacle above the approach path (landing point altitude plus
 *      fcs_fms_app_height of its distance) crosses the final from the fix; otherwise it shall
 *      return true and clear the fault.
 * @trace HLR-FCS-149
 */
azos_bool fcs_fms_ga_clear(fcs_fms_t *f, const fcs_fms_in_t *in, azos_f32 un, azos_f32 ue)
{
    azos_bool clear = true;
    azos_u8 hit = 0u;
    azos_u32 ops = 0u;
    azos_u8 i;
    if (in->obst_sup && f->map_ok && (f->np > 0u) && (f->route.n > 0u)) {
        const fcs_wpt_t *land = &f->route.wpt[f->route.n - 1u];
        azos_f32 z = in->alt - f->map_elev;
        fcs_pt_t a;
        fcs_pt_t b;
        fcs_pt_t fx;
        fcs_pt_t l;
        a.n = in->upos_n;
        a.e = in->upos_e;
        b.n = a.n + (un * PLN_GA_LEN);
        b.e = a.e + (ue * PLN_GA_LEN);
        l.n = land->n;
        l.e = land->e;
        fx.n = l.n - (un * FMS_FIX_DIST);
        fx.e = l.e - (ue * FMS_FIX_DIST);
        for (i = 0u; (i < f->map.n) && (i < PLN_OBST_MAX) && clear; i++) {
            const fcs_obst_poly_t *p = &f->map.p[i];
            azos_bool up = p->top > z;
            azos_bool fin = p->top > (land->alt + fcs_fms_app_height(fcs_obst_dist(p, l)));
            azos_bool out = up && (fcs_obst_seg_hits(p, a, b, &ops) || fcs_obst_seg_hits(p, b, fx, &ops));
            azos_bool back = fin && fcs_obst_seg_hits(p, fx, l, &ops);
            if (out || back) {
                clear = false;
                hit = i;
            }
        }
    }
    path_fault(f, FMS_FLT_GA_BLOCKED, hit, !clear);
    return clear;
}

/**
 * @brief The path in the telemetry.
 *
 * @llr LLR-FCS-FMP-026 The FMS telemetry shall give the path state (HOLD while a no-path or
 *      proximity hold is kept), the path's point count, active point and CRC (0 without a path),
 *      the last plan's failure, the obstacles in the map and the obstacle too close, and one page
 *      of PLN_TLM_PAGE path points (in the frame of the route's reference point; zero beyond the
 *      path); each page shall be shown for
 *      PLN_TLM_HOLD_MS, the pages following each other through the path and starting again.
 * @trace HLR-FCS-131, HLR-FCS-146
 */
void fcs_fms_path_tlm(fcs_fms_t *f)
{
    fcs_fms_tlm_t *t = &f->tlm;
    azos_u32 pages = ((azos_u32)f->np + PLN_TLM_PAGE - 1u) / PLN_TLM_PAGE;
    azos_bool hold = (f->ph_hold == (azos_u8)FMS_PH_NOPATH) || (f->ph_hold == (azos_u8)FMS_PH_PROX);
    azos_u32 i;
    pages = (pages > 0u) ? pages : 1u;
    if (f->page_timer < AZOS_U16_MAX) {
        f->page_timer++;
    }
    if (f->page_timer >= FMS_STEPS(PLN_TLM_HOLD_MS)) {
        f->page_timer = 0u;
        f->page = (azos_u8)(f->page + 1u);
    }
    if ((azos_u32)f->page >= pages) {
        f->page = 0u;
    }
    t->path_state = hold ? (azos_u8)PATH_HOLD : f->pstate;
    t->path_n = f->np;
    t->path_leg = f->to;
    t->page = f->page;
    t->path_crc = (f->np > 0u) ? f->path_crc : 0u;
    t->plan_err = f->plan.err;
    t->obst_n = f->map_ok ? f->map.n : 0u;
    t->prox = f->prox;
    for (i = 0u; i < PLN_TLM_PAGE; i++) {
        azos_u32 k = ((azos_u32)f->page * PLN_TLM_PAGE) + i;
        if (k < (azos_u32)f->np) {
            t->pg[i] = f->pt[k];
            fcs_frame_point(&f->uf, f->gpt[k], &t->pg[i].n, &t->pg[i].e);
        } else {
            (void)memset(&t->pg[i], 0, sizeof(t->pg[i]));
        }
    }
}
