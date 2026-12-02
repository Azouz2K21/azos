/**
 * @file fcs_geo.h
 * @brief Geodesy of the flight software: WGS-84 positions as position codes, and local frames in
 *        metres for the navigation filter, the guidance and the flight management.
 *
 * A position (hal_geo_t) is a latitude and a longitude code of pi / 2^31 rad, as the GNSS
 * receiver sends them. Positions are kept, compared, voted and sent between lanes as these
 * integers. Metres exist only as differences: a frame (fcs_frame_t) is the azimuthal-equidistant
 * projection about a centre, on the sphere of the WGS-84 Gaussian radius of curvature there. The
 * distance and the true bearing from the centre are exact on that sphere, and a great circle
 * through the centre is a straight line. A frame may be turned and moved (fcs_frame_align) so that
 * its coordinates continue those of another frame at its centre: the flight management flies each
 * leg in the frame of the leg's end, written in the coordinates of the route.
 *
 * Every function works in single precision from exact differences of codes: the error of a frame
 * point is about 3e-7 of its distance from the centre (0.2 m at 542 km, under 1 mm within 3 km).
 * Design and error budget: docs/design/long-range-navigation.md.
 *
 * Requirements: HLR-FCS-250 and HLR-FCS-251 in docs/do178c/SRS-HLR.md.
 */
#ifndef FCS_GEO_H
#define FCS_GEO_H

#include "azos/azos_types.h"
#include "fcs_geo_params.h"
#include "hal.h"

/** A local frame in metres. */
typedef struct {
    hal_geo_t ref;       /**< Centre. */
    azos_f32 radius;     /**< Gaussian radius of curvature at the centre, m. */
    azos_f32 sin0, cos0; /**< Sine and cosine of the centre's latitude. */
    azos_f32 on, oe;     /**< Coordinates of the centre in the frame, m (0 unless aligned). */
    azos_f32 rc, rs;     /**< Cosine and sine of the angle from true north at the centre to the
                              frame's north axis, clockwise (1 and 0 unless aligned). */
} fcs_frame_t;

/** A position in a frame, with the map of a velocity there. */
typedef struct {
    azos_f32 n, e;       /**< Coordinates, m. */
    azos_f32 dist;       /**< Distance from the frame's centre, m. */
    azos_f32 jnn, jne;   /**< Frame north velocity per true north and true east velocity there. */
    azos_f32 jen, jee;   /**< Frame east velocity per true north and true east velocity there. */
} fcs_fix_t;

azos_f32 fcs_geo_radius(azos_s32 lat);
azos_s32 fcs_geo_diff(azos_s32 a, azos_s32 b);
azos_bool fcs_geo_valid(hal_geo_t p);
azos_bool fcs_geo_same(hal_geo_t a, hal_geo_t b);
void fcs_geo_scale(azos_s32 lat, azos_f32 *kn, azos_f32 *ke);
azos_s32 fcs_geo_code(azos_s32 base, azos_f32 codes);
void fcs_frame_set(fcs_frame_t *f, hal_geo_t ref);
void fcs_frame_align(fcs_frame_t *f, hal_geo_t ref, const fcs_frame_t *to);
void fcs_frame_fix(const fcs_frame_t *f, hal_geo_t p, fcs_fix_t *x);
void fcs_frame_point(const fcs_frame_t *f, hal_geo_t p, azos_f32 *n, azos_f32 *e);
hal_geo_t fcs_frame_geo(const fcs_frame_t *f, azos_f32 n, azos_f32 e);
void fcs_fix_vel(const fcs_fix_t *x, azos_f32 vn, azos_f32 ve, azos_f32 *fn, azos_f32 *fe);
void fcs_fix_true(const fcs_fix_t *x, azos_f32 fn, azos_f32 fe, azos_f32 *vn, azos_f32 *ve);
void fcs_geo_delta(hal_geo_t from, hal_geo_t to, azos_f32 *dn, azos_f32 *de);
hal_geo_t fcs_geo_offset(hal_geo_t from, azos_f32 dn, azos_f32 de);
hal_geo_t fcs_geo_vote(const hal_geo_t v[HAL_LANES], const azos_bool use[HAL_LANES], azos_u8 *n_used);

#endif /* FCS_GEO_H */
