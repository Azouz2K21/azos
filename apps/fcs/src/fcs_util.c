/**
 * @file fcs_util.c
 * @brief Numeric helpers of the flight control software.
 */
#include <math.h>

#include "fcs_types.h"
#include "fcs_util.h"
#include "fcs_util_params.h"

/**
 * @brief Limit a value to a range.
 *
 * @llr LLR-FCS-UTL-001 fcs_clamp shall return lo when x < lo, hi when x > hi, and x otherwise;
 *      a NaN input shall return lo.
 * @trace HLR-FCS-040
 */
azos_f32 fcs_clamp(azos_f32 x, azos_f32 lo, azos_f32 hi)
{
    azos_f32 y = x;
    if (!(x >= lo)) {
        y = lo;
    } else if (x > hi) {
        y = hi;
    } else {
        /* in range */
    }
    return y;
}

/**
 * @brief Wrap an angle to [-pi, pi).
 *
 * @llr LLR-FCS-UTL-002 fcs_wrap_pi shall return the angle equal to a modulo 2 pi in [-pi, pi).
 * @trace HLR-FCS-020
 */
azos_f32 fcs_wrap_pi(azos_f32 a)
{
    azos_f32 y = fmodf(a + FCS_PI, UTL_TWO_PI);
    if (y < 0.0f) {
        y += UTL_TWO_PI;
    }
    return y - FCS_PI;
}

/**
 * @brief Wrap an angle to [0, 2 pi).
 *
 * @llr LLR-FCS-UTL-003 fcs_wrap_2pi shall return the angle equal to a modulo 2 pi in [0, 2 pi).
 * @trace HLR-FCS-020
 */
azos_f32 fcs_wrap_2pi(azos_f32 a)
{
    azos_f32 y = fmodf(a, UTL_TWO_PI);
    if (y < 0.0f) {
        y += UTL_TWO_PI;
    }
    if (y >= UTL_TWO_PI) {
        y = 0.0f;
    }
    return y;
}

/**
 * @brief Remove a dead band around zero and rescale the rest to full range.
 *
 * @llr LLR-FCS-UTL-004 fcs_deadband shall return 0 for |x| <= band and otherwise
 *      sign(x) (|x| - band) / (1 - band).
 * @trace HLR-FCS-030
 */
azos_f32 fcs_deadband(azos_f32 x, azos_f32 band)
{
    azos_f32 y = 0.0f;
    if (x > band) {
        y = (x - band) / (1.0f - band);
    } else if (x < -band) {
        y = (x + band) / (1.0f - band);
    } else {
        /* inside the band */
    }
    return y;
}

/**
 * @brief Move a value toward a target by at most a given step.
 *
 * @llr LLR-FCS-UTL-005 fcs_rate_limit shall return the target when it is within max_step of
 *      prev, and prev plus or minus max_step toward the target otherwise.
 * @trace HLR-FCS-040
 */
azos_f32 fcs_rate_limit(azos_f32 target, azos_f32 prev, azos_f32 max_step)
{
    return prev + fcs_clamp(target - prev, -max_step, max_step);
}

/**
 * @brief Absolute value.
 *
 * @llr LLR-FCS-UTL-007 fcs_absf shall return |x|.
 * @trace HLR-FCS-010
 */
azos_f32 fcs_absf(azos_f32 x)
{
    return (x < 0.0f) ? -x : x;
}

/**
 * @brief Middle of three values.
 *
 * @llr LLR-FCS-UTL-008 fcs_median3 shall return the value that is neither the strict largest
 *      nor the strict smallest of its three arguments.
 * @trace HLR-FCS-010
 */
azos_f32 fcs_median3(azos_f32 a, azos_f32 b, azos_f32 c)
{
    azos_f32 m;
    if (a > b) {
        if (b > c) {
            m = b;
        } else if (a > c) {
            m = c;
        } else {
            m = a;
        }
    } else {
        if (a > c) {
            m = a;
        } else if (b > c) {
            m = c;
        } else {
            m = b;
        }
    }
    return m;
}

/**
 * @brief Whether a value is a finite number.
 *
 * @llr LLR-FCS-UTL-009 fcs_finite shall return false for NaN and infinite values and true
 *      otherwise.
 * @trace HLR-FCS-010
 */
azos_bool fcs_finite(azos_f32 x)
{
    return (x == x) && (x < UTL_FINITE_MAX) && (x > -UTL_FINITE_MAX);
}
