/**
 * @file vis_geo.c
 * @brief WGS-84 position codes and local metres (see vis_geo.h). Every constant is in
 *        vis_params.h.
 */
#include <math.h>

#include "vis_geo.h"

/**
 * @brief A 32-bit pattern as a two's-complement code.
 *
 * @llr LLR-VIS-GEO-001 code_wrap shall return the signed 32-bit value whose two's-complement
 *      pattern is the given unsigned value.
 * @trace HLR-VIS-030
 */
static azos_s32 code_wrap(azos_u32 u)
{
    azos_s32 s;
    if (u <= (azos_u32)AZOS_S32_MAX) {
        s = (azos_s32)u;
    } else {
        s = -(azos_s32)(~u) - 1;
    }
    return s;
}

/**
 * @brief Difference of two position codes.
 *
 * @llr LLR-VIS-GEO-002 vis_geo_diff shall return a - b modulo 2^32 as a signed value, so that
 *      the difference of two longitudes is the shorter way round.
 * @trace HLR-VIS-030
 */
azos_s32 vis_geo_diff(azos_s32 a, azos_s32 b)
{
    return code_wrap((azos_u32)a - (azos_u32)b);
}

/**
 * @brief Metres of one position code at a latitude.
 *
 * @llr LLR-VIS-GEO-003 vis_geo_scale shall give the metres of one latitude code, VIS_GEO_CODE_RAD
 *      times VIS_GEO_B / (1 - VIS_GEO_E2 sin^2 lat), and of one longitude code, that times the
 *      cosine of the latitude, the cosine not below VIS_GEO_COS_MIN (so that neither is 0).
 * @trace HLR-VIS-030
 */
void vis_geo_scale(azos_s32 lat, azos_f32 *kn, azos_f32 *ke)
{
    azos_f32 phi = (azos_f32)lat * VIS_GEO_CODE_RAD;
    azos_f32 s = sinf(phi);
    azos_f32 c = cosf(phi);
    azos_f32 k = VIS_GEO_CODE_RAD * (VIS_GEO_B / (1.0f - (VIS_GEO_E2 * s * s)));
    *kn = k;
    *ke = k * ((c > VIS_GEO_COS_MIN) ? c : VIS_GEO_COS_MIN);
}

/**
 * @brief Add a number of codes to a position code.
 *
 * @llr LLR-VIS-GEO-004 vis_geo_code shall return the base code plus the number of codes rounded
 *      to the nearest integer (limited to +-VIS_GEO_CODE_LIMIT), modulo 2^32.
 * @trace HLR-VIS-030
 */
azos_s32 vis_geo_code(azos_s32 base, azos_f32 codes)
{
    azos_f32 c = codes;
    azos_s32 d;
    c = (c > VIS_GEO_CODE_LIMIT) ? VIS_GEO_CODE_LIMIT : c;
    c = (c < -VIS_GEO_CODE_LIMIT) ? -VIS_GEO_CODE_LIMIT : c;
    d = (azos_s32)floorf(c + VIS_HALF);
    return code_wrap((azos_u32)base + (azos_u32)d);
}
