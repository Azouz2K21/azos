/**
 * @file test_noise.c
 * @brief Unit tests of the sensor error models (sim/noise.c, sim/sensors.c) and of the flight
 *        software's input conditioning (apps/fcs/src/fcs_cond.c).
 *
 * The error-model tests check the simulated sensors against their datasheet figures with the
 * methods the datasheets use: the Allan deviation (IEEE Std 952) and the power spectral density
 * of a static IMU, and the Johnson-Nyquist noise formula.
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "commands.h"
#include "fcs_ccdl_params.h"
#include "fcs_internal.h"
#include "fcs_util.h"
#include "noise.h"
#include "noise_params.h"
#include "sensors.h"
#include "ut.h"
#include "wmm.h"
#include "wmm_params.h"
#include "world.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846 /* not in strict C99 <math.h> (glibc) */
#endif

/* ---- Helpers ---------------------------------------------------------------------------------- */

/** Overlapping Allan deviation of x[0..n) for clusters of m samples (IEEE Std 952, eq. C.7). */
static double allan(const float *x, size_t n, size_t m)
{
    static double c[400001];
    double sum = 0.0;
    size_t k;
    if (n + 1u > sizeof(c) / sizeof(c[0]) || 2u * m >= n) {
        return -1.0;
    }
    c[0] = 0.0;
    for (k = 0; k < n; k++) {
        c[k + 1u] = c[k] + (double)x[k];
    }
    for (k = 0; k + 2u * m <= n; k++) {
        double a = (c[k + m] - c[k]) / (double)m;
        double b = (c[k + 2u * m] - c[k + m]) / (double)m;
        sum += (b - a) * (b - a);
    }
    return sqrt(sum / (2.0 * (double)(n - 2u * m + 1u)));
}

/**
 * Mean one-sided power spectral density of x over the bins f_lo..f_hi Hz, by averaging
 * periodograms of one-second segments (Welch, rectangular window, no overlap).
 */
static double psd_band(const float *x, size_t n, double fs, int f_lo, int f_hi)
{
    size_t seg = (size_t)fs;
    size_t nseg = n / seg;
    double acc = 0.0;
    size_t s, i;
    int f;
    for (s = 0; s < nseg; s++) {
        const float *y = x + s * seg;
        for (f = f_lo; f <= f_hi; f++) {
            double re = 0.0, im = 0.0;
            for (i = 0; i < seg; i++) {
                double ph = 2.0 * M_PI * (double)f * (double)i / (double)seg;
                re += (double)y[i] * cos(ph);
                im -= (double)y[i] * sin(ph);
            }
            acc += 2.0 * (re * re + im * im) / (fs * (double)seg);
        }
    }
    return acc / (double)(nseg * (size_t)(f_hi - f_lo + 1));
}

/* ---- Sensor error models (simulation) --------------------------------------------------------- */

#define STATIC_S 250u                                     /* static IMU record, s */
#define STATIC_N (STATIC_S * (unsigned)NZP_STEP_HZ)        /* samples */

static world_t g_w;
static float g_gyro[STATIC_N];
static float g_acc[STATIC_N];

/** Record lane A's IMU at rest (rotor stopped) at the simulator step rate. */
static void record_static_imu(void)
{
    static bool done = false;
    size_t k;
    if (done) {
        return;
    }
    world_init(&g_w, "");
    UT_ASSERT(sensors_set_level(&g_w, "nominal"));
    for (k = 0; k < STATIC_N; k++) {
        g_w.us += (uint64_t)(1.0e6 / NZP_STEP_HZ + 0.5);
        sensors_lane(&g_w, 0);
        g_gyro[k] = g_w.lane[0].io.imu.q;
        g_acc[k] = g_w.lane[0].io.imu.ax;
    }
    done = true;
}

/** Allan deviation of the static IMU: angle and velocity random walk as in the datasheet. */
static void t_imu_allan(void)
{
    double g1, g10, a1;
    size_t m1 = (size_t)NZP_STEP_HZ;
    record_static_imu();
    g1 = allan(g_gyro, STATIC_N, m1);
    g10 = allan(g_gyro, STATIC_N, 10u * m1);
    a1 = allan(g_acc, STATIC_N, m1);
    printf("    gyro ADEV %.2f deg/h at 1 s (ARW %.2f), %.2f deg/h at 10 s (%.2f); accel %.3f mg at 1 s (VRW %.3f)\n",
           g1 / NZP_D2R / NZP_PER_HOUR, NZP_GYRO_ARW / NZP_D2R / NZP_PER_HOUR,
           g10 / NZP_D2R / NZP_PER_HOUR, NZP_GYRO_ARW / sqrt(10.0) / NZP_D2R / NZP_PER_HOUR,
           a1 / NZP_MG, NZP_ACC_VRW / NZP_MG);
    /* white noise: sigma(tau) = N / sqrt(tau). Estimation error of the overlapping estimator with
     * T / tau = 250 (25) clusters: about 5 % (15 %) 1 sigma, so 15 % at 1 s and 30 % at 10 s */
    UT_NEAR(g1 / NZP_GYRO_ARW, 1.0, 0.15);
    UT_NEAR(g10 / (NZP_GYRO_ARW / sqrt(10.0)), 1.0, 0.30);
    UT_NEAR(a1 / NZP_ACC_VRW, 1.0, 0.15);
}

/** Power spectral density of the static gyro: flat at 2 N^2 (one-sided) below the IMU filter. */
static void t_imu_psd(void)
{
    double p;
    record_static_imu();
    p = psd_band(g_gyro, 60u * (unsigned)NZP_STEP_HZ, NZP_STEP_HZ, 2, 20);
    printf("    gyro PSD 2..20 Hz: %.3g (rad/s)^2/Hz, expected 2 N^2 = %.3g\n", p,
           2.0 * NZP_GYRO_ARW * NZP_GYRO_ARW);
    UT_NEAR(p / (2.0 * NZP_GYRO_ARW * NZP_GYRO_ARW), 1.0, 0.10);
}

/** Random walk and Gauss-Markov primitives against their Allan-deviation signatures. */
static void t_noise_primitives(void)
{
    static float x[400000];
    nz_rng_t r;
    double v = 0.0, dt = 0.05, k = 2.0, s;
    size_t i, n = sizeof(x) / sizeof(x[0]);
    nz_seed(&r, 12345u);
    /* random walk of rate x: the integral is a random walk with ADEV K sqrt(tau / 3) */
    for (i = 0; i < n; i++) {
        v = nz_rw(v, k, dt, &r);
        x[i] = (float)v;
    }
    /* the derivative of x is white with density K: its ADEV at tau is K / sqrt(tau) */
    for (i = n - 1u; i > 0u; i--) {
        x[i] = (float)((x[i] - x[i - 1u]) / dt);
    }
    x[0] = x[1];
    s = allan(x, n, 20u); /* tau = 1 s */
    UT_NEAR(s / k, 1.0, 0.05);
    /* Gauss-Markov: peak Allan deviation NZP_ALLAN_GM_PEAK sigma near tau = 1.89 T */
    v = 0.0;
    for (i = 0; i < n; i++) {
        v = nz_gm(v, 1.0, 1.0, dt, &r);
        x[i] = (float)v;
    }
    s = allan(x, n, 38u); /* tau = 1.9 s, T = 1 s */
    printf("    Gauss-Markov peak ADEV %.3f sigma (NZP_ALLAN_GM_PEAK %.2f)\n", s, NZP_ALLAN_GM_PEAK);
    UT_NEAR(s, NZP_ALLAN_GM_PEAK, 0.03);
}

/** Johnson-Nyquist noise of a resistor: sqrt(4 k T R B). */
static void t_johnson(void)
{
    /* 5 kohm inceptor potentiometer at 70 deg C over 157 Hz: 0.12 microvolt */
    UT_NEAR(nz_johnson_vrms(5.0e3, 343.15, 157.0), 0.1220e-6, 0.0005e-6);
    /* textbook value: 1 kohm at 300 K in 1 Hz is 4.07 nV */
    UT_NEAR(nz_johnson_vrms(1.0e3, 300.0, 1.0), 4.07e-9, 0.01e-9);
    UT_NEAR(nz_johnson_vrms(0.0, 300.0, 1.0), 0.0, 0.0);
}

/* ---- Flight software: filters ----------------------------------------------------------------- */

/** Steady-state amplitude of a sine of frequency f through a section (last second of 4 s). */
static double gain_at(const fcs_bq_coef_t *c, double f, double fs)
{
    fcs_bq_state_t s;
    bool div = false;
    double amp = 0.0;
    int i, n = (int)(4.0 * fs);
    memset(&s, 0, sizeof(s));
    for (i = 0; i < n; i++) {
        float y = fcs_bq_run(&s, c, (float)sin(2.0 * M_PI * f * (double)i / fs), &div);
        if (i >= n - (int)fs && fabs((double)y) > amp) {
            amp = fabs((double)y);
        }
    }
    UT_ASSERT(!div);
    return amp;
}

/* @verifies LLR-FCS-FLT-001 LLR-FCS-FLT-002 LLR-FCS-FLT-003 HLR-FCS-100 */
static void t_fcs_filters(void)
{
    fcs_bq_coef_t lp, nt;
    fcs_bq_state_t s;
    bool div = false;
    float f0 = FCP_BLADES * FCP_ROTOR_HZ_100; /* 4/rev at 100 % NR */
    fcs_bq_lowpass(&lp, FCP_ACC_LP_HZ, FCP_FS_HZ);
    UT_NEAR(gain_at(&lp, 0.2, FCP_FS_HZ), 1.0, 0.01);
    UT_NEAR(gain_at(&lp, FCP_ACC_LP_HZ, FCP_FS_HZ), sqrt(0.5), 0.02); /* -3 dB at the cut-off */
    UT_ASSERT(gain_at(&lp, 4.0 * FCP_ACC_LP_HZ, FCP_FS_HZ) < 0.08);  /* -24 dB two octaves up */
    fcs_bq_notch(&nt, f0, FCP_NOTCH_Q, FCP_FS_HZ);
    printf("    4/rev notch at %.1f Hz: gain %.3f at f0, %.2f at f0/2, %.2f at 1 Hz\n", (double)f0,
           gain_at(&nt, f0, FCP_FS_HZ), gain_at(&nt, f0 / 2.0, FCP_FS_HZ), gain_at(&nt, 1.0, FCP_FS_HZ));
    UT_ASSERT(gain_at(&nt, f0, FCP_FS_HZ) < 0.02);
    UT_ASSERT(gain_at(&nt, f0 / 2.0, FCP_FS_HZ) > 0.85);
    UT_NEAR(gain_at(&nt, 1.0, FCP_FS_HZ), 1.0, 0.01); /* the flight-dynamics band passes */
    /* primed to the steady state: a constant passes through from the first sample */
    memset(&s, 0, sizeof(s));
    UT_NEAR(fcs_bq_run(&s, &lp, 3.0f, &div), 3.0, 1e-5);
    UT_NEAR(fcs_bq_run(&s, &lp, 3.0f, &div), 3.0, 1e-5);
    UT_ASSERT(!div);
}

/* @verifies LLR-FCS-FLT-004 LLR-FCS-CND-025 HLR-FCS-113 */
static void t_fcs_filter_divergence(void)
{
    fcs_bq_coef_t lp;
    fcs_bq_state_t s;
    bool div = false;
    float y;
    fcs_bq_lowpass(&lp, FCP_ACC_LP_HZ, FCP_FS_HZ);
    memset(&s, 0, sizeof(s));
    (void)fcs_bq_run(&s, &lp, 1.0f, &div);
    y = fcs_bq_run(&s, &lp, INFINITY, &div);
    UT_ASSERT(div);
    UT_ASSERT(!s.primed);       /* reset */
    UT_ASSERT(isinf(y));        /* the input is passed on: the range checks then see it */
    div = false;
    UT_NEAR(fcs_bq_run(&s, &lp, 2.0f, &div), 2.0, 1e-5); /* restarts cleanly */
    UT_ASSERT(!div);
}

/* ---- Flight software: air data ---------------------------------------------------------------- */

/** Impact pressure for a calibrated airspeed (inverse Saint-Venant), Pa. */
static double qc_of_cas(double v)
{
    return FCP_P0 * (pow(1.0 + 0.2 * (v / FCP_A0) * (v / FCP_A0), 3.5) - 1.0);
}

/* @verifies LLR-FCS-CND-001 LLR-FCS-CND-002 LLR-FCS-CND-003 HLR-FCS-104 */
static void t_fcs_air_formulas(void)
{
    double v;
    for (v = 10.0; v <= 90.0; v += 20.0) {
        UT_NEAR(fcs_air_cas((float)qc_of_cas(v)), v, 0.02);
    }
    UT_NEAR(fcs_air_cas(1539.5f), 50.0, 0.02); /* 50 m/s: 1539.5 Pa, 0.5 % above 0.5 rho V^2 */
    UT_NEAR(fcs_air_cas(0.0f), 0.0, 0.0);
    UT_NEAR(fcs_air_cas(-50.0f), 0.0, 0.0);
    UT_NEAR(fcs_air_alt(101325.0f), 0.0, 0.05);
    UT_NEAR(fcs_air_alt(89874.6f), 1000.0, 0.5);  /* ISA 1000 m */
    UT_NEAR(fcs_air_alt(79495.2f), 2000.0, 0.5);  /* ISA 2000 m */
    UT_NEAR(fcs_air_mach((float)qc_of_cas(50.0), 101325.0f), 50.0 / FCP_A0, 1e-4);
    UT_NEAR(fcs_air_mach(1000.0f, 0.0f), 0.0, 0.0);
}

/* ---- Flight software: conditioning of the lane's own sensors ---------------------------------- */

static fcs_p0_t g_p0;

static void healthy_msg(ccdl_sensor_msg_t *m, float k)
{
    memset(m, 0, sizeof(*m));
    m->valid = (uint16_t)((1u << SG_IMU) | (1u << SG_AIR) | (1u << SG_INCEPT) | (1u << SG_MAG) |
                          (1u << SG_ENG1) | (1u << SG_ENG2));
    m->imu.p = 0.01f * k;
    m->imu.ax = 0.1f * k;
    m->imu.az = -9.81f;
    m->imu.temp = 40.0f;
    m->imu.self_test = (uint8_t)HAL_IMU_ST_PASS;
    m->air.p_static = 97000.0f;
    m->air.p_total = 97000.0f + 1500.0f;
    m->air.tat = 15.0f;
    m->air.pitot_heat_a = 4.0f;
    m->air.tat_heat_a = 2.0f;
    m->mag.bx = 17000.0f + k;
    m->mag.by = 1000.0f;
    m->mag.bz = 46000.0f;
    m->inc.coll = 0.5f;
    m->eng[0].tot = 700.0f;
    m->eng[1].tot = 700.0f;
}

/* @verifies LLR-FCS-CND-004 LLR-FCS-CND-005 LLR-FCS-CND-006 LLR-FCS-CND-018 HLR-FCS-106 HLR-FCS-107 */
static void t_fcs_imu_monitors(void)
{
    ccdl_sensor_msg_t m;
    uint32_t i;
    memset(&g_p0, 0, sizeof(g_p0));
    healthy_msg(&m, 1.0f);
    fcs_cond_input(&g_p0, &m);
    UT_EQ(g_p0.cond.faults & (CF_IMU_STATUS | CF_IMU_TEMP | CF_IMU_STUCK | CF_IMU_SELFTEST), 0);
    UT_ASSERT((m.valid & (1u << SG_IMU)) != 0u);
    /* status word: at once */
    healthy_msg(&m, 2.0f);
    m.imu.status = (uint16_t)HAL_IMU_ST_BIT_FAIL;
    fcs_cond_input(&g_p0, &m);
    UT_ASSERT((g_p0.cond.faults & CF_IMU_STATUS) != 0u);
    UT_ASSERT((m.valid & (1u << SG_IMU)) == 0u);
    /* self-test */
    healthy_msg(&m, 3.0f);
    m.imu.self_test = (uint8_t)HAL_IMU_ST_FAIL;
    fcs_cond_input(&g_p0, &m);
    UT_ASSERT((g_p0.cond.faults & CF_IMU_SELFTEST) != 0u);
    /* over-temperature: only after FCP_IMU_TEMP_PERSIST frames */
    for (i = 1u; i <= FCP_IMU_TEMP_PERSIST; i++) {
        healthy_msg(&m, (float)i);
        m.imu.temp = 90.0f;
        fcs_cond_input(&g_p0, &m);
        UT_EQ((g_p0.cond.faults & CF_IMU_TEMP) != 0u, i >= FCP_IMU_TEMP_PERSIST);
    }
    /* frozen output while the vote moves: latched after FCP_IMU_STUCK frames */
    memset(&g_p0, 0, sizeof(g_p0));
    for (i = 0u; i <= FCP_IMU_STUCK + 1u; i++) {
        healthy_msg(&m, 5.0f);
        g_p0.v.imu.p = 0.001f * (float)i; /* the other lanes see motion */
        fcs_cond_input(&g_p0, &m);
    }
    UT_ASSERT((g_p0.cond.faults & CF_IMU_STUCK) != 0u);
    UT_ASSERT((m.valid & (1u << SG_IMU)) == 0u);
    /* ... but not while the aircraft is still (the vote does not move either) */
    memset(&g_p0, 0, sizeof(g_p0));
    for (i = 0u; i < 4u * FCP_IMU_STUCK; i++) {
        healthy_msg(&m, 5.0f);
        fcs_cond_input(&g_p0, &m);
    }
    UT_EQ(g_p0.cond.faults & CF_IMU_STUCK, 0);
}

/* @verifies LLR-FCS-CND-007 LLR-FCS-CND-008 LLR-FCS-CND-009 HLR-FCS-100 HLR-FCS-113 */
static void t_fcs_rotor_notch(void)
{
    ccdl_sensor_msg_t m;
    double amp = 0.0;
    uint32_t i, n = 4u * (uint32_t)FCP_FS_HZ;
    float f0 = FCP_BLADES * FCP_ROTOR_HZ_100;
    memset(&g_p0, 0, sizeof(g_p0));
    g_p0.v.ok[SG_NR] = true;
    g_p0.v.nr = 100.0f;
    for (i = 0u; i < n; i++) {
        healthy_msg(&m, 0.0f);
        /* 4/rev vibration of 0.5 g on the vertical accelerometer and 0.02 rad/s on the pitch gyro */
        m.imu.az = -9.81f + 4.9f * (float)sin(2.0 * M_PI * (double)f0 * (double)i / FCP_FS_HZ);
        m.imu.q = 0.02f * (float)sin(2.0 * M_PI * (double)f0 * (double)i / FCP_FS_HZ);
        m.mag.bx += (float)i;
        fcs_cond_input(&g_p0, &m);
        if (i > n - (uint32_t)FCP_FS_HZ) {
            amp = fmax(amp, fabs((double)m.imu.az + 9.81));
        }
    }
    printf("    0.5 g at 4/rev on az: %.4f g after notch and low-pass\n", amp / 9.81);
    UT_ASSERT(amp < 0.01 * 9.81);
    UT_EQ(g_p0.cond.faults & (CF_NOTCH_SCHED | CF_FILTER), 0);
    /* rotor speed lost in flight: the notch is bypassed and the loss reported */
    g_p0.v.ok[SG_NR] = false;
    g_p0.seq = FCP_NR_STARTUP + 1u;
    healthy_msg(&m, 0.0f);
    fcs_cond_input(&g_p0, &m);
    UT_ASSERT((g_p0.cond.faults & CF_NOTCH_SCHED) != 0u);
    /* a non-finite sample resets the filters and is reported for FCP_EVENT_HOLD frames */
    g_p0.v.ok[SG_NR] = true;
    healthy_msg(&m, 0.0f);
    m.imu.ax = INFINITY;
    fcs_cond_input(&g_p0, &m);
    UT_ASSERT((g_p0.cond.faults & CF_FILTER) != 0u);
    for (i = 1u; i < FCP_EVENT_HOLD; i++) {
        healthy_msg(&m, (float)i);
        fcs_cond_input(&g_p0, &m);
    }
    UT_ASSERT((g_p0.cond.faults & CF_FILTER) != 0u);
    healthy_msg(&m, 1.0f);
    fcs_cond_input(&g_p0, &m);
    UT_EQ(g_p0.cond.faults & CF_FILTER, 0);
}

/* @verifies LLR-FCS-CND-010 LLR-FCS-CND-011 LLR-FCS-CND-012 LLR-FCS-CND-013 HLR-FCS-104 HLR-FCS-105 */
static void t_fcs_air_compute(void)
{
    ccdl_sensor_msg_t m;
    uint32_t i;
    memset(&g_p0, 0, sizeof(g_p0));
    healthy_msg(&m, 0.0f);
    fcs_cond_input(&g_p0, &m);
    UT_NEAR(m.air.ias, fcs_air_cas(1500.0f), 1e-4);
    UT_NEAR(m.air.baro_alt, fcs_air_alt(97000.0f), 1e-3);
    UT_NEAR(m.air.baro_rate, 0.0, 1e-6);
    UT_ASSERT((m.raw_ok & RAW_TAT_OK) != 0u);
    /* a steady 5 m/s climb: the pressure vertical speed follows with the FCP_RATE_TAU lag */
    for (i = 1u; i <= 3u * (uint32_t)FCP_FS_HZ; i++) {
        float h = fcs_air_alt(97000.0f) + 5.0f * (float)i * FCS_DT;
        healthy_msg(&m, 0.0f);
        m.air.p_static = FCP_P0 * powf(1.0f - h / FCP_ISA_H_K, FCP_ISA_H_INV_N);
        m.air.p_total = m.air.p_static + 1500.0f;
        fcs_cond_input(&g_p0, &m);
    }
    UT_NEAR(m.air.baro_rate, 5.0, 0.05);
    /* out of range: invalid at once, reported after FCP_PRESS_PERSIST frames */
    for (i = 1u; i <= FCP_PRESS_PERSIST; i++) {
        healthy_msg(&m, 0.0f);
        m.air.p_static = 5000.0f;
        fcs_cond_input(&g_p0, &m);
        UT_ASSERT((m.valid & (1u << SG_AIR)) == 0u);
        UT_EQ((g_p0.cond.faults & CF_PRESS_RANGE) != 0u, i >= FCP_PRESS_PERSIST);
    }
    /* heaters and the probe */
    memset(&g_p0, 0, sizeof(g_p0));
    for (i = 1u; i <= FCP_HEAT_PERSIST; i++) {
        healthy_msg(&m, 0.0f);
        m.air.pitot_heat_a = 0.0f;
        m.air.tat_heat_a = 0.2f;
        fcs_cond_input(&g_p0, &m);
    }
    UT_ASSERT((g_p0.cond.faults & CF_PITOT_HEAT) != 0u);
    UT_ASSERT((g_p0.cond.faults & CF_TAT_HEAT) != 0u);
    healthy_msg(&m, 0.0f);
    m.air.tat = 150.0f; /* open circuit */
    fcs_cond_input(&g_p0, &m);
    UT_ASSERT((g_p0.cond.faults & CF_TAT_RANGE) != 0u);
    UT_EQ(m.raw_ok & RAW_TAT_OK, 0);
}

/* @verifies LLR-FCS-CND-014 LLR-FCS-CND-015 HLR-FCS-108 */
static void t_fcs_mag_monitors(void)
{
    ccdl_sensor_msg_t m;
    uint32_t i;
    memset(&g_p0, 0, sizeof(g_p0));
    for (i = 1u; i <= FCP_MAG_RANGE_PERSIST; i++) {
        healthy_msg(&m, (float)i);
        m.mag.bz = 1000.0f; /* field strength 17 uT: 66 % low */
        fcs_cond_input(&g_p0, &m);
        UT_EQ((g_p0.cond.faults & CF_MAG_RANGE) != 0u, i >= FCP_MAG_RANGE_PERSIST);
    }
    UT_ASSERT((m.valid & (1u << SG_MAG)) == 0u);
    memset(&g_p0, 0, sizeof(g_p0));
    for (i = 0u; i <= FCP_MAG_STUCK + 1u; i++) {
        healthy_msg(&m, 0.0f);
        g_p0.v.mag.bx = 17000.0f + 10.0f * (float)i; /* the aircraft turns */
        fcs_cond_input(&g_p0, &m);
    }
    UT_ASSERT((g_p0.cond.faults & CF_MAG_STUCK) != 0u);
    UT_ASSERT((m.valid & (1u << SG_MAG)) == 0u);
}

/* @verifies LLR-FCS-CND-016 LLR-FCS-CND-017 HLR-FCS-101 */
static void t_fcs_inceptor_spikes(void)
{
    ccdl_sensor_msg_t m;
    uint32_t i;
    memset(&g_p0, 0, sizeof(g_p0));
    /* single-sample spikes of 0.5 every 25 frames: removed by the median, not reported */
    for (i = 0u; i < 2u * FCP_SPIKE_WINDOW; i++) {
        healthy_msg(&m, 0.0f);
        m.inc.lon = ((i % 25u) == 10u) ? 0.5f : 0.1f;
        fcs_cond_input(&g_p0, &m);
        UT_NEAR(m.inc.lon, 0.1, 1e-4);
    }
    UT_EQ(g_p0.cond.faults & CF_INCEPT_SPIKE, 0);
    /* an intermittent contact: a spike every 4 frames (40 a second) is reported */
    for (i = 0u; i < 2u * FCP_SPIKE_WINDOW; i++) {
        healthy_msg(&m, 0.0f);
        m.inc.lat = ((i % 4u) == 2u) ? -0.6f : 0.0f;
        fcs_cond_input(&g_p0, &m);
    }
    UT_ASSERT((g_p0.cond.faults & CF_INCEPT_SPIKE) != 0u);
}

/* @verifies LLR-FCS-CND-026 HLR-FCS-100 HLR-FCS-119 */
static void t_fcs_tot_lead(void)
{
    ccdl_sensor_msg_t m;
    double tc = 700.0, err = 0.0;
    uint32_t i;
    memset(&g_p0, 0, sizeof(g_p0));
    /* gas temperature ramps 100 deg C/s for 1 s; the thermocouple lags it by FCP_TOT_TAU */
    for (i = 0u; i < 2u * (uint32_t)FCP_FS_HZ; i++) {
        double gas = 700.0 + 100.0 * fmin((double)i / FCP_FS_HZ, 1.0);
        tc += (gas - tc) * (double)FCS_DT / FCP_TOT_TAU;
        healthy_msg(&m, 0.0f);
        m.eng[0].tot = (float)tc;
        fcs_cond_input(&g_p0, &m);
        if (i == (uint32_t)FCP_FS_HZ) {
            err = (double)m.eng[0].tot - gas;
            printf("    TOT ramp 100 deg C/s: probe %.1f deg C behind, compensated %.1f\n", gas - tc, err);
        }
    }
    UT_ASSERT(fabs(err) < 10.0);         /* the probe alone is about 50 deg C behind */
    UT_NEAR(m.eng[0].tot, 800.0, 1.0);   /* and settles on the gas temperature */
}

/* @verifies LLR-FCS-CND-019 LLR-FCS-CND-020 LLR-FCS-CND-021 LLR-FCS-CND-022 HLR-FCS-101 HLR-FCS-102 */
static void t_fcs_pilot_shaping(void)
{
    uint32_t i, accepted = 0u;
    memset(&g_p0, 0, sizeof(g_p0));
    g_p0.v.inc.coll = 0.5f;
    /* cyclic noise of +/-0.055 around the dead band edge: stays centred */
    for (i = 0u; i < 100u; i++) {
        g_p0.v.inc.lon = (i & 1u) ? 0.055f : 0.045f;
        fcs_cond_pilot(&g_p0);
        UT_ASSERT(!g_p0.cond.lon_out);
        UT_NEAR(g_p0.cond.lon, 0.0, 0.0);
    }
    g_p0.v.inc.lon = 0.07f; /* beyond band + hysteresis */
    fcs_cond_pilot(&g_p0);
    UT_ASSERT(g_p0.cond.lon_out);
    UT_NEAR(g_p0.cond.lon, fcs_deadband(0.07f, FCP_STICK_DB), 1e-6);
    g_p0.v.inc.lon = 0.055f; /* inside the hysteresis: stays out */
    fcs_cond_pilot(&g_p0);
    UT_ASSERT(g_p0.cond.lon_out);
    g_p0.v.inc.lon = 0.04f;
    fcs_cond_pilot(&g_p0);
    UT_ASSERT(!g_p0.cond.lon_out);
    /* collective detent with hysteresis */
    g_p0.v.inc.coll = 0.5f + FCP_DETENT + 0.5f * FCP_DETENT_HYST;
    fcs_cond_pilot(&g_p0);
    UT_ASSERT(!g_p0.cond.coll_out);
    g_p0.v.inc.coll = 0.5f + FCP_DETENT + 2.0f * FCP_DETENT_HYST;
    fcs_cond_pilot(&g_p0);
    UT_ASSERT(g_p0.cond.coll_out);
    g_p0.v.inc.coll = 0.5f + FCP_DETENT + 0.5f * FCP_DETENT_HYST;
    fcs_cond_pilot(&g_p0);
    UT_ASSERT(g_p0.cond.coll_out);
    /* a bouncing press (on, off, on within 20 ms) is one press */
    g_p0.v.inc.coll = 0.5f;
    for (i = 0u; i < FCP_BTN_LOCKOUT + 10u; i++) {
        g_p0.v.buttons = (i == 0u || i == 2u || i == 3u) ? (uint32_t)HAL_BTN_HOVER : 0u;
        fcs_cond_pilot(&g_p0);
        accepted += (g_p0.v.buttons != 0u) ? 1u : 0u;
    }
    UT_EQ(accepted, 1);
    /* a second press after the lockout counts */
    g_p0.v.buttons = (uint32_t)HAL_BTN_HOVER;
    fcs_cond_pilot(&g_p0);
    UT_EQ(g_p0.v.buttons, HAL_BTN_HOVER);
    /* held for FCP_BTN_STUCK frames: stuck */
    for (i = 0u; i < FCP_BTN_STUCK; i++) {
        g_p0.v.buttons = (uint32_t)HAL_BTN_AP_ALT;
        fcs_cond_pilot(&g_p0);
    }
    UT_ASSERT(g_p0.cond.btn_stuck);
    g_p0.v.buttons = 0u;
    fcs_cond_pilot(&g_p0);
    UT_ASSERT(!g_p0.cond.btn_stuck);
}

/* @verifies LLR-FCS-CND-023 HLR-FCS-103 */
static void t_fcs_invalid_persistence(void)
{
    static const uint16_t k_persist[SG_COUNT] = FCP_INVALID_PERSIST;
    uint32_t i;
    memset(&g_p0, 0, sizeof(g_p0));
    for (i = 1u; i <= k_persist[SG_GNSS]; i++) {
        UT_EQ(fcs_cond_invalid(&g_p0, SG_GNSS, 1u, true), i >= k_persist[SG_GNSS]);
    }
    UT_ASSERT(!fcs_cond_invalid(&g_p0, SG_GNSS, 1u, false)); /* a valid frame restarts the count */
    UT_ASSERT(!fcs_cond_invalid(&g_p0, SG_GNSS, 1u, true));
    UT_ASSERT(!fcs_cond_invalid(&g_p0, SG_COUNT, 1u, true)); /* out of range */
    UT_ASSERT(!fcs_cond_invalid(&g_p0, SG_GNSS, HAL_LANES, true));
}

/* @verifies LLR-FCS-CND-024 HLR-FCS-112 */
static void t_fcs_detection_codes(void)
{
    static const struct { uint32_t cf; uint16_t nf; fcs_fault_t code; uint8_t detail; } k_map[] = {
        { CF_IMU_STATUS, 0u, FLT_IMU_STATUS, 2u },     { CF_IMU_TEMP, 0u, FLT_IMU_TEMP, 2u },
        { CF_IMU_STUCK, 0u, FLT_IMU_STUCK, 2u },       { CF_IMU_SELFTEST, 0u, FLT_IMU_SELFTEST, 2u },
        { CF_PRESS_RANGE, 0u, FLT_PRESS_RANGE, 2u },   { CF_PITOT_HEAT, 0u, FLT_PITOT_HEAT, 2u },
        { CF_TAT_HEAT, 0u, FLT_TAT_HEAT, 2u },         { CF_TAT_RANGE, 0u, FLT_TAT_RANGE, 2u },
        { CF_MAG_RANGE, 0u, FLT_MAG_RANGE, 2u },       { CF_MAG_STUCK, 0u, FLT_MAG_STUCK, 2u },
        { CF_FILTER, 0u, FLT_COND_FILTER, 2u },        { CF_NOTCH_SCHED, 0u, FLT_NOTCH_SCHED, 2u },
        { CF_INCEPT_SPIKE, 0u, FLT_INCEPT_SPIKE, 2u }, { 0u, NF_AIRSPEED, FLT_AIRSPEED_UNREL, 0u },
        { 0u, NF_BARO_ALT, FLT_BARO_ALT_UNREL, 0u },   { 0u, NF_BARO_VS, FLT_BARO_VS_UNREL, 0u },
        { 0u, NF_HDG, FLT_HDG_DISAGREE, 0u },          { 0u, NF_GNSS_REJECT, FLT_NAV_GNSS_REJECT, 0u },
        { 0u, NF_RESET, FLT_NAV_RESET, 0u },           { 0u, NF_BTN_STUCK, FLT_BTN_STUCK, 0u },
    };
    static fcs_p2_t p2;
    msg_fcs_status_t s;
    unsigned k, j;
    for (k = 0; k < UT_COUNT(k_map); k++) {
        unsigned active = 0;
        memset(&p2, 0, sizeof(p2));
        memset(&s, 0, sizeof(s));
        s.cond_faults = k_map[k].cf;
        s.nav_faults = k_map[k].nf;
        fcs_cond_cbit(&p2, &s, 2u);
        for (j = 0; j < p2.n_faults; j++) {
            if (p2.faults[j].active) {
                active++;
                UT_EQ(p2.faults[j].code, k_map[k].code);
                UT_EQ(p2.faults[j].detail, k_map[k].detail);
            }
        }
        UT_EQ(active, 1); /* exactly one fault, with its own code */
        for (j = 0; j < k; j++) {
            UT_ASSERT(k_map[j].code != k_map[k].code);
        }
        s.cond_faults = 0u;
        s.nav_faults = 0u;
        fcs_cond_cbit(&p2, &s, 2u);
        for (j = 0; j < p2.n_faults; j++) {
            UT_ASSERT(!p2.faults[j].active);
        }
    }
    memset(&p2, 0, sizeof(p2));
    memset(&s, 0, sizeof(s));
    s.tat_miscompare = 1u << 1;
    fcs_cond_cbit(&p2, &s, 0u);
    UT_EQ(p2.n_faults, 1);
    UT_EQ(p2.faults[0].code, FLT_TAT_MISCOMPARE);
    UT_EQ(p2.faults[0].detail, 1);
}

/* WMM2025 against the test values NOAA publishes with the model (WMM2025_TestValues.txt): dates
 * 2025.0 to 2029.5, heights 0 to 100 km, both hemispheres and a pole; and the field the simulator
 * takes at its geo origin. */
static void t_wmm(void)
{
    /* year, height km, lat, lon, X, Y, Z nT, declination deg */
    static const double k_tv[][8] = {
        { 2025.0, 28.0, 89.0, -121.0, -255.388723, -1482.460628, 56194.288771, -99.77 },
        { 2025.0, 51.0, -33.0, 109.0, 21737.778822, -2090.274098, -52710.003920, -5.49 },
        { 2025.0, 18.0, 0.0, 21.0, 29274.811882, 659.800118, -14316.722540, 1.29 },
        { 2025.5, 69.0, 38.0, -144.0, 22510.804524, 5167.636206, 35525.990264, 12.93 },
        { 2026.0, 46.0, -24.0, -122.0, 25846.118652, 6448.863284, -18080.399376, 14.01 },
    };
    static world_t w;
    wmm_field_t f;
    size_t i;
    for (i = 0; i < UT_COUNT(k_tv); i++) {
        wmm_field(k_tv[i][2], k_tv[i][3], k_tv[i][1] * 1000.0, k_tv[i][0], &f);
        UT_NEAR(f.x, k_tv[i][4], 0.01);
        UT_NEAR(f.y, k_tv[i][5], 0.01);
        UT_NEAR(f.z, k_tv[i][6], 0.01);
        UT_NEAR(f.decl * 180.0 / 3.14159265358979323846, k_tv[i][7], 0.006);
        UT_NEAR(f.f, sqrt(f.x * f.x + f.y * f.y + f.z * f.z), 1e-6);
    }
    UT_NEAR(wmm_year_of((time_t)0), WMM_EPOCH, 1e-9);                    /* before the model */
    UT_NEAR(wmm_year_of((time_t)4102444800LL), WMM_EPOCH + WMM_VALID_YEARS, 1e-9); /* 2100 */
    UT_NEAR(wmm_year_of((time_t)1767225600LL), 2026.0, 0.002);          /* 1 January 2026 */
    /* the simulator's field follows the geo origin: the default 52 N 5 E, then Seattle-Tacoma */
    world_init(&w, "");
    UT_NEAR(w.mag_var * 180.0 / 3.14159265358979323846, 2.7, 0.5);
    UT_NEAR(w.mag_ned[AX_Z], 46000.0, 1000.0);
    UT_ASSERT(sim_command(&w, "geo origin 47.4638 -122.308 132 KSEA"));
    UT_NEAR(w.mag_var * 180.0 / 3.14159265358979323846, 14.9, 0.5);
    UT_NEAR(w.mag_ned[AX_Z], 48900.0, 1000.0);
    terrain_free(&w.terrain);
}

/* Magnetic heading with the GNSS magnetic variation: true heading = magnetic heading plus the
 * variation of the last valid fix, invalid until one has been received; a disagreement with the
 * AHRS heading beyond FNP_HDG_DIFF for FNP_HDG_PERSIST frames is reported.
 * @verifies LLR-FCS-NAV-113 LLR-FCS-NAV-114 HLR-FCS-111 HLR-FCS-117 */
static void t_fcs_mag_heading(void)
{
    static fcs_lane_t l;
    fcs_p0_t *p0 = &l.p0;
    const float hm = 0.5f;   /* magnetic heading, rad */
    const float var = 0.26f; /* variation, rad east */
    uint32_t i;
    memset(&l, 0, sizeof(l));
    p0->v.ok[SG_MAG] = true;
    p0->v.ok[SG_AHRS] = true;
    p0->v.mag.bx = 18000.0f * cosf(hm);
    p0->v.mag.by = -18000.0f * sinf(hm);
    p0->v.mag.bz = 48000.0f;
    p0->v.ahrs.psi = hm + var;
    p0->v.gnss.mag_var = var;
    fcs_proc_nav(&l);
    UT_ASSERT(!p0->nav.mag_ok); /* no variation received yet */
    p0->v.ok[SG_GNSS] = true;
    fcs_proc_nav(&l);
    UT_ASSERT(p0->nav.mag_ok);
    UT_NEAR(p0->nav.mag_hdg, hm + var, 1e-4);
    UT_EQ(p0->navf.faults & NF_HDG, 0u);
    /* GNSS lost: the last variation stays in use */
    p0->v.ok[SG_GNSS] = false;
    p0->v.gnss.mag_var = 0.0f;
    fcs_proc_nav(&l);
    UT_ASSERT(p0->nav.mag_ok);
    UT_NEAR(p0->nav.mag_hdg, hm + var, 1e-4);
    /* a banked attitude beyond FNP_MAG_ATT_MAX: no magnetic heading */
    p0->v.ahrs.phi = FNP_MAG_ATT_MAX + 0.01f;
    fcs_proc_nav(&l);
    UT_ASSERT(!p0->nav.mag_ok);
    p0->v.ahrs.phi = 0.0f;
    /* an AHRS heading off by more than FNP_HDG_DIFF: reported after FNP_HDG_PERSIST frames */
    p0->v.ahrs.psi = hm + var + FNP_HDG_DIFF + 0.05f;
    for (i = 1u; i <= FNP_HDG_PERSIST; i++) {
        fcs_proc_nav(&l);
        UT_EQ((p0->navf.faults & NF_HDG) != 0u, i >= FNP_HDG_PERSIST);
    }
}

/* Height above ground from the radar altimeter when valid and in range, none without a source;
 * airspeed from the voted air data, the ground speed without air data or a prediction; load
 * factor -az / g.
 * @verifies HLR-FCS-023 LLR-FCS-NAV-006 LLR-FCS-NAV-202 */
static void t_fcs_agl_airspeed_nz(void)
{
    static fcs_lane_t l;
    fcs_p0_t *p0 = &l.p0;
    memset(&l, 0, sizeof(l));
    p0->v.ok[SG_IMU] = true;
    p0->v.imu.az = -1.2f * FCS_G;
    p0->v.ok[SG_RADALT] = true;
    p0->v.radalt.height = 20.0f;
    p0->v.ok[SG_AIR] = true;
    p0->v.air.ias = 31.0f;
    fcs_proc_nav(&l);
    UT_NEAR(p0->nav.nz, 1.2f, 1e-5);
    UT_ASSERT(p0->nav.ra_ok && p0->nav.agl_ok);
    UT_NEAR(p0->nav.agl, 20.0f, 1e-5);
    UT_EQ(p0->nav.agl_src, (uint8_t)AGL_RADAR);
    UT_NEAR(p0->nav.ias, 31.0f, 1e-5);
    /* radar out of range: no altitude and nothing learned, so no height above ground */
    memset(&l, 0, sizeof(l));
    p0->v.ok[SG_RADALT] = true;
    p0->v.radalt.height = FNP_RADALT_MAX + 1.0f;
    fcs_proc_nav(&l);
    UT_ASSERT(!p0->nav.ra_ok);
    UT_ASSERT(!p0->nav.agl_ok);
    UT_EQ(p0->nav.agl_src, (uint8_t)AGL_NONE);
    /* no air data and no prediction: the ground speed */
    UT_NEAR(p0->nav.ias, p0->nav.gs, 1e-6);
}

/* A radar altimeter without a track is out of range, not failed, in flight unless another one
 * tracks below FNP_RA_OOR_MIN; on the ground it is failed. The height without the radar does not
 * decide (HLR-FCS-350).
 * @verifies HLR-FCS-136 HLR-FCS-350 LLR-FCS-NAV-136 */
static void t_fcs_radar_out_of_range(void)
{
    static fcs_lane_t l;
    fcs_p0_t *p0 = &l.p0;
    azos_u32 k;
    memset(&l, 0, sizeof(l));
    p0->v.ok[SG_RADALT] = true;
    p0->v.radalt.height = FNP_RA_OOR_MIN;
    fcs_proc_nav(&l);
    UT_ASSERT(p0->nav.ra_oor);
    p0->v.radalt.height = FNP_RA_OOR_MIN - 1.0f;
    fcs_proc_nav(&l);
    UT_ASSERT(!p0->nav.ra_oor);
    /* no radar tracks, in flight: out of range, with or without a height above ground */
    memset(&l, 0, sizeof(l));
    p0->v.ok[SG_AIR] = true;
    p0->v.air.baro_alt = 2000.0f;
    for (k = 0u; k <= FNP_V_ALIGN; k++) fcs_proc_nav(&l);
    UT_ASSERT(p0->nav.alt_ok && !p0->nav.agl_ok);
    UT_ASSERT(p0->nav.ra_oor);
    p0->gnd_learned = true;
    p0->ground_elev = 2000.0f - FNP_RA_OOR_MIN + 5.0f; /* the ground learned 595 m below */
    fcs_proc_nav(&l);
    UT_EQ(p0->nav.agl_src, (uint8_t)AGL_HELD);
    UT_ASSERT(p0->nav.ra_oor);
    /* on the ground: never */
    p0->v.wow = true;
    fcs_proc_nav(&l);
    UT_ASSERT(!p0->nav.ra_oor);
    /* a radar that tracks decides, whatever the other height says */
    p0->v.wow = false;
    p0->ground_elev = 0.0f;
    p0->v.ok[SG_RADALT] = true;
    p0->v.radalt.height = 300.0f;
    fcs_proc_nav(&l);
    UT_ASSERT(!p0->nav.ra_oor);
}

/** n frames of the navigation; true when the height above ground was declared invalid in none
 *  but the last one. */
static bool hgt_frames(fcs_lane_t *l, azos_u32 n)
{
    azos_u32 k;
    for (k = 1u; k < n; k++) {
        fcs_proc_nav(l);
        if (l->p0.nav.hgt_inv) {
            return false;
        }
    }
    fcs_proc_nav(l);
    return l->p0.nav.hgt_inv;
}

/* No radar tracks in flight: the height without the radar is used while it confirms the radars
 * above their range (FNP_RA_OOR_MIN) or the attitude is beyond the radar's beam (FNP_HGT_ATT, for
 * FNP_HGT_BEAM_HOLD at most);
 * missing or below it for FNP_HGT_PERSIST the height is
 * declared invalid with its reason, the radars without a track logged for maintenance when the
 * reference is valid; FNP_HGT_HYST of hysteresis; a radar track or the ground ends it at once.
 * @verifies HLR-FCS-351 HLR-FCS-352 LLR-FCS-NAV-351 LLR-FCS-NAV-352 */
static void t_fcs_height_invalid(void)
{
    static fcs_lane_t l;
    fcs_p0_t *p0 = &l.p0;
    azos_u32 k;
    memset(&l, 0, sizeof(l));
    p0->v.ok[SG_AIR] = true;
    p0->v.air.baro_alt = 2000.0f;
    p0->v.ok[SG_IMU] = true;
    p0->v.ok[SG_AHRS] = true;
    p0->v.imu.az = -FCS_G;
    for (k = 0u; k <= FNP_V_ALIGN; k++) fcs_proc_nav(&l);
    UT_ASSERT(p0->nav.alt_ok && p0->nav.att_ok && !p0->nav.hgt_inv);
    for (k = 0u; k < HAL_LANES; k++) {
        p0->sens_fresh[k] = true;
        p0->rx_sens[k].valid = (azos_u16)FCS_CCDL_RA_NCD;
    }
    /* 1. no flight plan, no ground learned: declared after FNP_HGT_PERSIST, reason 1 */
    UT_ASSERT(hgt_frames(&l, FNP_HGT_PERSIST + 1u));
    UT_ASSERT(!p0->nav.agl_ok);
    UT_EQ(p0->nav.agl_src, (uint8_t)AGL_INVALID);
    UT_EQ(p0->navf.faults & (NF_HGT_NOREF | NF_HGT_LOW), NF_HGT_NOREF);
    UT_EQ(p0->nav.ra_nt, 0u);                    /* nothing says the radars should track */
    /* 2. the ground learned 300 m below: still invalid, reason 2, every radar logged */
    p0->gnd_learned = true;
    p0->ground_elev = 1700.0f;
    fcs_proc_nav(&l);
    UT_ASSERT(p0->nav.hgt_inv && !p0->nav.agl_ok);
    UT_EQ(p0->navf.faults & (NF_HGT_NOREF | NF_HGT_LOW), NF_HGT_LOW);
    UT_EQ(p0->nav.ra_nt, 7u);
    /* a stale lane is not logged */
    p0->sens_fresh[1] = false;
    fcs_proc_nav(&l);
    UT_EQ(p0->nav.ra_nt, 5u);
    p0->sens_fresh[1] = true;
    /* within the hysteresis (610 m): kept, the radars no longer logged */
    p0->ground_elev = 2000.0f - FNP_RA_OOR_MIN - 10.0f;
    fcs_proc_nav(&l);
    UT_ASSERT(p0->nav.hgt_inv);
    UT_EQ(p0->nav.ra_nt, 0u);
    /* at FNP_RA_OOR_MIN + FNP_HGT_HYST: ends at once, the held height is used */
    p0->ground_elev = 2000.0f - FNP_RA_OOR_MIN - FNP_HGT_HYST;
    fcs_proc_nav(&l);
    UT_ASSERT(!p0->nav.hgt_inv && p0->nav.agl_ok);
    UT_EQ(p0->nav.agl_src, (uint8_t)AGL_HELD);
    UT_EQ(p0->navf.faults & (NF_HGT_NOREF | NF_HGT_LOW), 0u);
    /* back in the band: not declared again */
    p0->ground_elev = 2000.0f - FNP_RA_OOR_MIN - 10.0f;
    for (k = 0u; k < 2u * FNP_HGT_PERSIST; k++) fcs_proc_nav(&l);
    UT_ASSERT(!p0->nav.hgt_inv && p0->nav.agl_ok);
    /* beyond the radar's beam (FNP_HGT_ATT of bank): no track is expected there, not counted */
    p0->ground_elev = 1700.0f;
    p0->v.ahrs.phi = FNP_HGT_ATT + 0.05f;
    p0->v.imu.az = -FCS_G / cosf(p0->v.ahrs.phi); /* a level turn */
    for (k = 0u; k < 2u * FNP_HGT_PERSIST; k++) fcs_proc_nav(&l);
    UT_ASSERT(!p0->nav.hgt_inv && p0->nav.agl_ok);
    /* ... for FNP_HGT_BEAM_HOLD at most: then declared as within the beam (a sustained turn) */
    UT_ASSERT(hgt_frames(&l, FNP_HGT_BEAM_HOLD - (2u * FNP_HGT_PERSIST) + FNP_HGT_PERSIST + 1u));
    p0->ground_elev = 2000.0f - FNP_RA_OOR_MIN - FNP_HGT_HYST - 1.0f;
    fcs_proc_nav(&l);
    UT_ASSERT(!p0->nav.hgt_inv);
    p0->v.ahrs.phi = 0.0f;
    p0->v.imu.az = -FCS_G;
    /* below it: a frame out of the condition restarts the count */
    p0->ground_elev = 1700.0f;
    for (k = 0u; k < FNP_HGT_PERSIST - 1u; k++) fcs_proc_nav(&l);
    p0->ground_elev = 2000.0f - FNP_RA_OOR_MIN - FNP_HGT_HYST;
    fcs_proc_nav(&l);
    p0->ground_elev = 1700.0f;
    UT_ASSERT(hgt_frames(&l, FNP_HGT_PERSIST + 1u));
    /* declared: beyond the beam it is kept */
    p0->v.ahrs.theta = -(FNP_HGT_ATT + 0.05f);
    fcs_proc_nav(&l);
    UT_ASSERT(p0->nav.hgt_inv);
    p0->v.ahrs.theta = 0.0f;
    /* a radar that tracks ends it at once */
    p0->v.ok[SG_RADALT] = true;
    p0->v.radalt.height = 300.0f;
    fcs_proc_nav(&l);
    UT_ASSERT(!p0->nav.hgt_inv && p0->nav.agl_ok);
    UT_EQ(p0->nav.agl_src, (uint8_t)AGL_RADAR);
    /* on the ground, or without fresh messages: never declared */
    p0->v.ok[SG_RADALT] = false;
    p0->v.wow = true;
    for (k = 0u; k < 2u * FNP_HGT_PERSIST; k++) fcs_proc_nav(&l);
    UT_ASSERT(!p0->nav.hgt_inv);
    p0->v.wow = false;
    for (k = 0u; k < HAL_LANES; k++) {
        p0->sens_fresh[k] = false;
    }
    for (k = 0u; k < 2u * FNP_HGT_PERSIST; k++) fcs_proc_nav(&l);
    UT_ASSERT(!p0->nav.hgt_inv);
    /* failed radars (no NCD): the reference is used, as before */
    for (k = 0u; k < HAL_LANES; k++) {
        p0->sens_fresh[k] = true;
        p0->rx_sens[k].valid = 0u;
    }
    for (k = 0u; k < 2u * FNP_HGT_PERSIST; k++) fcs_proc_nav(&l);
    UT_ASSERT(!p0->nav.hgt_inv && p0->nav.agl_ok);
    UT_NEAR(p0->nav.agl, 300.0f, 1.0f);
}

void suite_noise(void);
void suite_noise(void)
{
    static const ut_case_t cases[] = {
        { "sensor models: static IMU Allan deviation", t_imu_allan },
        { "sensor models: static gyro power spectral density", t_imu_psd },
        { "sensor models: random walk and Gauss-Markov signatures", t_noise_primitives },
        { "sensor models: Johnson-Nyquist noise", t_johnson },
        { "conditioning: low-pass and notch responses", t_fcs_filters },
        { "conditioning: non-finite filter output", t_fcs_filter_divergence },
        { "air data: CAS, pressure altitude, Mach", t_fcs_air_formulas },
        { "conditioning: IMU status, temperature, self-test, frozen output", t_fcs_imu_monitors },
        { "conditioning: rotor notch scheduled with NR", t_fcs_rotor_notch },
        { "conditioning: air data from raw pressures, heaters, probe", t_fcs_air_compute },
        { "conditioning: magnetometer field and frozen output", t_fcs_mag_monitors },
        { "conditioning: inceptor spike filter and spike rate", t_fcs_inceptor_spikes },
        { "conditioning: TOT lag compensation", t_fcs_tot_lead },
        { "conditioning: dead band, detent hysteresis, button debounce", t_fcs_pilot_shaping },
        { "conditioning: invalid persistence per sensor group", t_fcs_invalid_persistence },
        { "navigation: radar altimeter without a track is out of range in flight", t_fcs_radar_out_of_range },
        { "navigation: height above ground declared invalid without a radar track", t_fcs_height_invalid },
        { "conditioning: one fault code per detection", t_fcs_detection_codes },
        { "sensor models: World Magnetic Model WMM2025 against NOAA test values", t_wmm },
        { "navigation: magnetic heading with the GNSS magnetic variation", t_fcs_mag_heading },
        { "navigation: height above ground, airspeed and load factor", t_fcs_agl_airspeed_nz },
    };
    (void)ut_run("Sensor noise and input conditioning", cases, UT_COUNT(cases));
}
