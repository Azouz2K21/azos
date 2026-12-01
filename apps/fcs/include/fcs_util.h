/**
 * @file fcs_util.h
 * @brief Numeric helpers of the flight control software.
 */
#ifndef FCS_UTIL_H
#define FCS_UTIL_H

#include "azos/azos_types.h"

azos_f32 fcs_clamp(azos_f32 x, azos_f32 lo, azos_f32 hi);
azos_f32 fcs_wrap_pi(azos_f32 a);
azos_f32 fcs_wrap_2pi(azos_f32 a);
azos_f32 fcs_deadband(azos_f32 x, azos_f32 band);
azos_f32 fcs_rate_limit(azos_f32 target, azos_f32 prev, azos_f32 max_step);
azos_f32 fcs_absf(azos_f32 x);
azos_f32 fcs_median3(azos_f32 a, azos_f32 b, azos_f32 c);
azos_bool fcs_finite(azos_f32 x);

#endif /* FCS_UTIL_H */
