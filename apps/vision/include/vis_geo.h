/**
 * @file vis_geo.h
 * @brief Positions of the vision computer: WGS-84 position codes (hal_geo_t, pi / 2^31 rad a
 *        code, as the GNSS labels carry them) and metres north and east of a nearby position.
 *
 * Over the two kilometres of the obstacle map the Earth is taken as flat: a code of latitude is
 * VIS_GEO_CODE_RAD times the Gaussian radius of the ellipsoid at the latitude, a code of
 * longitude that times the cosine of the latitude (the error is below 0.1 % of the distance).
 */
#ifndef VIS_GEO_H
#define VIS_GEO_H

#include "hal_vision.h"
#include "vis_params.h"

#ifdef __cplusplus
extern "C" {
#endif

azos_s32 vis_geo_diff(azos_s32 a, azos_s32 b);
void vis_geo_scale(azos_s32 lat, azos_f32 *kn, azos_f32 *ke);
azos_s32 vis_geo_code(azos_s32 base, azos_f32 codes);

#ifdef __cplusplus
}
#endif

#endif /* VIS_GEO_H */
