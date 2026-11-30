/**
 * @file fcs_util.c
 * @brief Numeric helpers of the flight control software.
 */
#include <math.h>

#include "fcs_types.h"
#include "fcs_util.h"

/**
 * @brief Limit a value to a range.
 *
 * @llr LLR-FCS-UTL-001 fcs_clamp shall return lo when x < lo, hi when x > hi, and x otherwise;
 *      a NaN input shall return lo.
 * @trace HLR-FCS-040
 */
float fcs_clamp(float x, float lo, float hi)
{
    float y = x;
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
float fcs_wrap_pi(float a)
{
    float y = fmodf(a + FCS_PI, 2.0f * FCS_PI);
    if (y < 0.0f) {
        y += 2.0f * FCS_PI;
    }
    return y - FCS_PI;
}

/**
 * @brief Wrap an angle to [0, 2 pi).
 *
 * @llr LLR-FCS-UTL-003 fcs_wrap_2pi shall return the angle equal to a modulo 2 pi in [0, 2 pi).
 * @trace HLR-FCS-020
 */
float fcs_wrap_2pi(float a)
{
    float y = fmodf(a, 2.0f * FCS_PI);
    if (y < 0.0f) {
        y += 2.0f * FCS_PI;
    }
    if (y >= (2.0f * FCS_PI)) {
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
float fcs_deadband(float x, float band)
{
    float y = 0.0f;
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
float fcs_rate_limit(float target, float prev, float max_step)
{
    return prev + fcs_clamp(target - prev, -max_step, max_step);
}

/**
 * @brief First-order low-pass filter step.
 *
 * @llr LLR-FCS-UTL-006 fcs_lowpass shall return prev + alpha (x - prev).
 * @trace HLR-FCS-020
 */
float fcs_lowpass(float prev, float x, float alpha)
{
    return prev + (alpha * (x - prev));
}

/**
 * @brief Absolute value.
 *
 * @llr LLR-FCS-UTL-007 fcs_absf shall return |x|.
 * @trace HLR-FCS-010
 */
float fcs_absf(float x)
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
float fcs_median3(float a, float b, float c)
{
    float m;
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
bool fcs_finite(float x)
{
    return (x == x) && (x < 3.0e38f) && (x > -3.0e38f);
}
