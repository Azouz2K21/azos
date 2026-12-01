/**
 * @file noise.c
 * @brief Random-process building blocks for the sensor error models.
 *
 * Generator: xorshift64* (Vigna, "An experimental exploration of Marsaglia's xorshift
 * generators, scrambled", ACM TOMS 2016); seeding with the splitmix64 finaliser. Both are public
 * domain algorithms, written here from their published descriptions.
 */
#include "noise.h"

#include <math.h>

#include "noise_params.h"
#include "phys_params.h"

uint64_t nz_mix(uint64_t a, uint64_t b)
{
    uint64_t z = a + SIM_SM64_GAMMA * (b + 1u);
    z = (z ^ (z >> SIM_SM64_SHIFT1)) * SIM_SM64_MUL1;
    z = (z ^ (z >> SIM_SM64_SHIFT2)) * SIM_SM64_MUL2;
    return z ^ (z >> SIM_SM64_SHIFT3);
}

void nz_seed(nz_rng_t *r, uint64_t seed)
{
    r->s = nz_mix(seed, SIM_STREAM_TAG);
    if (r->s == 0u) {
        r->s = SIM_XS64_STATE0;
    }
    r->have_spare = false;
    r->spare = 0.0;
}

double nz_uniform(nz_rng_t *r)
{
    uint64_t x = r->s;
    x ^= x >> SIM_XS64_A;
    x ^= x << SIM_XS64_B;
    x ^= x >> SIM_XS64_C;
    r->s = x;
    return (double)((x * SIM_XS64_MUL) >> SIM_XS64_DROP) * (1.0 / SIM_XS64_SCALE);
}

double nz_gauss(nz_rng_t *r)
{
    double u, v, s;
    if (r->have_spare) {
        r->have_spare = false;
        return r->spare;
    }
    do {
        u = NZP_UNIFORM_SPAN * nz_uniform(r) - NZP_UNIFORM_SHIFT;
        v = NZP_UNIFORM_SPAN * nz_uniform(r) - NZP_UNIFORM_SHIFT;
        s = u * u + v * v;
    } while (s >= 1.0 || s == 0.0);
    s = sqrt(-SIM_BOX_MULLER_K * log(s) / s);
    r->spare = v * s;
    r->have_spare = true;
    return u * s;
}

bool nz_chance(nz_rng_t *r, double p)
{
    if (p <= 0.0) {
        return false;
    }
    return nz_uniform(r) < p;
}

double nz_gm(double x, double sigma, double tau, double dt, nz_rng_t *r)
{
    double a;
    if (sigma <= 0.0) {
        return (tau > 0.0) ? x * exp(-dt / tau) : 0.0;
    }
    if (tau <= 0.0) {
        return sigma * nz_gauss(r);
    }
    a = exp(-dt / tau);
    return a * x + sigma * sqrt(1.0 - a * a) * nz_gauss(r);
}

double nz_rw(double x, double k, double dt, nz_rng_t *r)
{
    return (k > 0.0) ? x + k * sqrt(dt) * nz_gauss(r) : x;
}

double nz_quant(double x, double lsb)
{
    return (lsb > 0.0) ? lsb * floor(x / lsb + SIM_ROUND_HALF) : x;
}

double nz_clip(double x, double lo, double hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

double nz_lag(double y, double x, double tau, double dt)
{
    return (tau > 0.0) ? y + (x - y) * (1.0 - exp(-dt / tau)) : x;
}

double nz_johnson_vrms(double r_ohm, double t_k, double bw_hz)
{
    double p = 4.0 * PHYS_K_BOLTZMANN * t_k * r_ohm * bw_hz; /* rules: allow MAGIC -- Johnson-Nyquist v^2 = 4 k T R B */
    return (p > 0.0) ? sqrt(p) : 0.0;
}

void nz_biquad_lowpass(nz_biquad_t *f, double fc_hz, double fs_hz)
{
    double k = tan(PHYS_PI * fc_hz / fs_hz);
    double q = 1.0 / sqrt(2.0); /* rules: allow MAGIC -- Butterworth Q = 1 / sqrt(2) */
    double norm = 1.0 / (1.0 + k / q + k * k);
    f->b0 = k * k * norm;
    f->b1 = 2.0 * f->b0; /* rules: allow MAGIC -- bilinear low-pass numerator k^2 (1, 2, 1) */
    f->b2 = f->b0;
    f->a1 = 2.0 * (k * k - 1.0) * norm; /* rules: allow MAGIC -- bilinear low-pass a1 = 2 (k^2 - 1) */
    f->a2 = (1.0 - k / q + k * k) * norm;
    f->x1 = f->x2 = f->y1 = f->y2 = 0.0;
    f->primed = false;
}

double nz_biquad_run(nz_biquad_t *f, double x)
{
    double y;
    if (!f->primed) {
        f->x1 = f->x2 = f->y1 = f->y2 = x;
        f->primed = true;
    }
    y = f->b0 * x + f->b1 * f->x1 + f->b2 * f->x2 - f->a1 * f->y1 - f->a2 * f->y2;
    f->x2 = f->x1;
    f->x1 = x;
    f->y2 = f->y1;
    f->y1 = y;
    return y;
}

double nz_white_sigma(double density, double fs_hz)
{
    return density * sqrt(fs_hz);
}
