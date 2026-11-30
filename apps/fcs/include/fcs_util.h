/**
 * @file fcs_util.h
 * @brief Numeric helpers of the flight control software.
 */
#ifndef FCS_UTIL_H
#define FCS_UTIL_H

#include <stdbool.h>
#include <stdint.h>

float fcs_clamp(float x, float lo, float hi);
float fcs_wrap_pi(float a);
float fcs_wrap_2pi(float a);
float fcs_deadband(float x, float band);
float fcs_rate_limit(float target, float prev, float max_step);
float fcs_lowpass(float prev, float x, float alpha);
float fcs_absf(float x);
float fcs_median3(float a, float b, float c);
bool fcs_finite(float x);

#endif /* FCS_UTIL_H */
