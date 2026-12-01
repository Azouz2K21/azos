/* GENERATED from params/fcs_util.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_util_params.h
 * @brief Constants of the flight-software utilities (fcs_util.c).
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/fcs_util.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-UTL-001 fcs_util_params.h shall define each parameter of params/fcs_util.ini
 *      with the value and type written there, and the compilation shall stop when an integer
 *      parameter is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_UTIL_PARAMS_H
#define FCS_UTIL_PARAMS_H

#include "fcs_types.h"

/**
 * One turn, the period of the angle wrapping, rad.
 *
 * Valid range 6.28 .. 6.29 rad. Source: definition.
 */
#define UTL_TWO_PI (2.0f * FCS_PI)

/**
 * Magnitude from which a value counts as not finite (fcs_finite).
 *
 * Just below the largest azos_f32 (AZOS_F32_MAX, 3.4e38): an infinite value and the overflow on its
 * way fail the check, every physical signal of the FCS passes it. Valid range 1.0e38 .. 3.4e38.
 * Source: definition.
 */
#define UTL_FINITE_MAX 3.0e38f

/**
 * Weight of each of two values in their mean (the vote of two lanes, the collective servo position
 * from the left and right servos).
 *
 * Valid range 0.5 .. 0.5. Source: definition.
 */
#define UTL_HALF 0.5f

#endif /* FCS_UTIL_PARAMS_H */
