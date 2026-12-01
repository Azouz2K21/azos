/**
 * @file noise.h
 * @brief Random-process building blocks for the sensor error models (sim/sensors.c).
 *
 * Every generator is an explicit state passed by pointer, so each lane and each sensor has its
 * own reproducible stream: changing the level of one sensor does not change the noise of
 * another. Units are SI unless a name says otherwise. See docs/design/noise-models.md.
 */
#ifndef SIM_NOISE_H
#define SIM_NOISE_H

#include <stdbool.h>
#include <stdint.h>

/** Boltzmann constant, J/K. */
#define NZ_K_BOLTZMANN 1.380649e-23

/** One random stream: xorshift64* with a cached second Gaussian (polar method). */
typedef struct {
    uint64_t s;        /**< Generator state (never 0). */
    double spare;      /**< Second Gaussian of the last pair. */
    bool have_spare;   /**< spare is valid. */
} nz_rng_t;

/** Second-order IIR section (direct form I). */
typedef struct {
    double b0, b1, b2, a1, a2;  /**< Coefficients (a0 = 1). */
    double x1, x2, y1, y2;      /**< Past inputs and outputs. */
    bool primed;                /**< State initialised to the first input. */
} nz_biquad_t;

/** Seed a stream from a 64-bit value (any value, including 0). */
void nz_seed(nz_rng_t *r, uint64_t seed);
/** Mix several integers into one seed (splitmix64 finaliser). */
uint64_t nz_mix(uint64_t a, uint64_t b);
/** Uniform number in [0, 1). */
double nz_uniform(nz_rng_t *r);
/** Standard normal number (Marsaglia polar method). */
double nz_gauss(nz_rng_t *r);
/** True with probability p (p clipped to 0..1). */
bool nz_chance(nz_rng_t *r, double p);

/**
 * First-order Gauss-Markov process, exact discretisation:
 * x' = x e^(-dt/tau) + sigma sqrt(1 - e^(-2 dt/tau)) w. sigma is the steady-state standard
 * deviation. tau <= 0 gives white noise of standard deviation sigma.
 */
double nz_gm(double x, double sigma, double tau, double dt, nz_rng_t *r);
/** Random walk: x + k sqrt(dt) w, k in units per sqrt(s). */
double nz_rw(double x, double k, double dt, nz_rng_t *r);
/** Round to a multiple of lsb (lsb <= 0: no quantisation). */
double nz_quant(double x, double lsb);
/** Clip to [lo, hi]. */
double nz_clip(double x, double lo, double hi);
/** First-order lag: y + (x - y) dt / tau, exact for a held input (tau <= 0: y = x). */
double nz_lag(double y, double x, double tau, double dt);

/**
 * Johnson-Nyquist thermal noise of a resistor, rms volts: sqrt(4 k T R B).
 * @param r_ohm  resistance, ohm
 * @param t_k    absolute temperature, K
 * @param bw_hz  noise bandwidth, Hz
 */
double nz_johnson_vrms(double r_ohm, double t_k, double bw_hz);

/** Design a second-order Butterworth low-pass (bilinear transform with prewarping). */
void nz_biquad_lowpass(nz_biquad_t *f, double fc_hz, double fs_hz);
/** Run one sample through a biquad (the first sample primes the state to steady state). */
double nz_biquad_run(nz_biquad_t *f, double x);

/** Per-sample standard deviation of white noise of density n (units/sqrt(Hz)) sampled at fs. */
double nz_white_sigma(double density, double fs_hz);

#endif /* SIM_NOISE_H */
