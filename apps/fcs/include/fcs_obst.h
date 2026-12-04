/**
 * @file fcs_obst.h
 * @brief Obstacle map of the flight management: obstacles inflated by the safety margin, and the
 *        geometry the path planner and the proximity monitor use.
 *
 * Every obstacle is a vertical prism (a box or a cylinder) standing on the ground. It is inflated
 * by PLN_MARGIN laterally and PLN_V_CLR above its top, and stands for a convex octagon: a box with
 * its four corners cut at 45 deg (the cuts tangent to the margin circles of the corners), a
 * cylinder by the octagon circumscribed to its inflated circle. Both contain the true inflated
 * shape, so a path outside the octagon keeps at least the margin. An obstacle's bottom is not used:
 * the planner never flies under a bridge or a roof. Positions are north and east of the route
 * origin, m; altitudes are above the route origin elevation, m.
 *
 * Requirements: HLR-FCS-141 in docs/do178c/SRS-HLR.md.
 */
#ifndef FCS_OBST_H
#define FCS_OBST_H

#include "azos/azos_types.h"
#include "fcs_plan_params.h"

/** Obstacle kinds (the values of the obstacle list, HAL_OBST_*). */
enum {
    FCS_OBST_BOX = 0,     /**< Box: half length along the heading, half width across. */
    FCS_OBST_CYLINDER = 1 /**< Vertical cylinder: radius = half length. */
};

/** A point north and east of the route origin, m. */
typedef struct {
    azos_f32 n; /**< North, m. */
    azos_f32 e; /**< East, m. */
} fcs_pt_t;

/** One obstacle inflated by the margin: convex polygon, bounding circle and inflated top. */
typedef struct {
    azos_u8 nv;                  /**< Vertices used (PLN_POLY_MAX). */
    fcs_pt_t v[PLN_POLY_MAX];    /**< Vertices in order round the polygon, m. */
    fcs_pt_t nrm[PLN_POLY_MAX];  /**< Outward unit normal of the edge from v[i] to the next vertex. */
    azos_f32 off[PLN_POLY_MAX];  /**< nrm[i] . v[i]: a point p is inside the edge when nrm[i] . p < off[i], m. */
    fcs_pt_t c;                  /**< Centre of the obstacle, m. */
    azos_f32 r;                  /**< Radius of the circle round c that holds every vertex, m. */
    azos_f32 top;                /**< Top plus PLN_V_CLR, m above the route origin elevation. */
} fcs_obst_poly_t;

/** The obstacle map: the inflated obstacles of the loaded obstacle list, in list order. */
typedef struct {
    azos_u8 n;                          /**< Obstacles. */
    fcs_obst_poly_t p[PLN_OBST_MAX];    /**< Their polygons. */
} fcs_obst_map_t;

void fcs_obst_inflate(azos_u8 kind, fcs_pt_t c, azos_f32 half_len, azos_f32 half_wid, azos_f32 hdg_deg,
                      azos_f32 top, fcs_obst_poly_t *p);
azos_bool fcs_obst_inside(const fcs_obst_poly_t *p, fcs_pt_t q, azos_u32 *ops);
azos_bool fcs_obst_clip(const fcs_obst_poly_t *p, fcs_pt_t a, fcs_pt_t b, azos_f32 *t0, azos_f32 *t1,
                        azos_u32 *ops);
azos_bool fcs_obst_seg_hits(const fcs_obst_poly_t *p, fcs_pt_t a, fcs_pt_t b, azos_u32 *ops);
azos_bool fcs_obst_tri_hits(const fcs_obst_poly_t *p, fcs_pt_t a, fcs_pt_t b, fcs_pt_t c, azos_u32 *ops);
azos_f32 fcs_obst_dist(const fcs_obst_poly_t *p, fcs_pt_t q);
azos_f32 fcs_obst_depth(const fcs_obst_poly_t *p, fcs_pt_t q, azos_u32 *ops);
azos_f32 fcs_pt_dist(fcs_pt_t a, fcs_pt_t b);

#endif /* FCS_OBST_H */
