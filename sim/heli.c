/**
 * @file heli.c
 * @brief Helicopter flight dynamics model. See heli.h.
 *
 * Axes: earth north-east-down; body x forward, y right, z down. The main rotor turns
 * anticlockwise seen from above, so its torque reaction yaws the fuselage nose right and the
 * tail rotor pushes the tail to the right.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "heli.h"
#include "heli_params.h"
#include "phys_params.h"

/* Every constant of the model is a parameter of params/sim_heli.ini (heli_params.h); the
   mathematical and physical constants are in params/sim_phys.ini (phys_params.h). */

/** Trim unknowns: collective, longitudinal and lateral cyclic, pedal (servo units), pitch, bank. */
enum { TR_COLL = 0, TR_LON, TR_LAT, TR_PED, TR_THETA, TR_PHI, TR_N };
/** Trim residuals: specific forces, then scaled angular accelerations, about the body axes. */
enum { RS_FX = 0, RS_FY, RS_FZ, RS_MX, RS_MY, RS_MZ, RS_N };
/** Points that must never touch the ground. */
enum { HP_STINGER = 0, HP_NOSE, HP_N };

/** Skid contact points, body axes: front left, front right, rear left, rear right. */
static const double k_skid[HELI_SKID_POINTS][AX_N] = {
    { HELI_SKID_X_FWD, -HELI_SKID_Y, HELI_SKID_Z }, { HELI_SKID_X_FWD, HELI_SKID_Y, HELI_SKID_Z },
    { HELI_SKID_X_AFT, -HELI_SKID_Y, HELI_SKID_Z }, { HELI_SKID_X_AFT, HELI_SKID_Y, HELI_SKID_Z }
};
/** Points that must never touch the ground: tail stinger, nose. */
static const double k_hard[HP_N][AX_N] = {
    { HELI_STINGER_X, 0.0, HELI_STINGER_Z }, { HELI_NOSE_X, 0.0, HELI_NOSE_Z }
};

/** Forces and moments of one evaluation. */
typedef struct {
    double F[AX_N], M[AX_N];   /**< Body force and moment. */
    double T, Ttr;             /**< Thrusts. */
    double P_rotor, P_tr, P_acc; /**< Powers. */
    double beta_f_ss, beta_r_ss; /**< Steady disc tilts. */
    double beta0;              /**< Coning angle. */
    double vi_target;          /**< Quasi-steady induced velocity. */
    double ground_N;           /**< Skid normal force. */
    bool hard_contact;         /**< Stinger or nose touches. */
    double coll, lon, lat;     /**< Decoded swashplate. */
    double tr_deg;             /**< Tail rotor pitch. */
    double Fr[AX_N];           /**< Rotor force. */
    double Q_eng;              /**< Engine torque on the rotor shaft. */
    double cts_be;             /**< Blade loading C_T / sigma that blade-element theory asks for. */
    double cts;                /**< Blade loading C_T / sigma delivered (after stall). */
    double stall;              /**< Stall depth: loading asked beyond the onset, over the stall limit (0 unstalled). */
    double tr_sat;             /**< Tail rotor thrust asked over its stall limit (above 1: saturated). */
    double anchor[HELI_SKID_POINTS][AX_N]; /**< On terrain: skid friction anchors for the next step. */
    bool stuck[HELI_SKID_POINTS]; /**< On terrain: skid in contact (anchor valid). */
} aero_t;

static double clampd(double v, double lo, double hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

/** Soft limit: x up to the onset, then a tanh approach to the maximum (C1 at the onset). */
static double soft_limit(double x, double onset, double max)
{
    double span = max - onset;
    if (x <= onset || span <= 0.0) {
        return (x < max || span > 0.0) ? x : max;
    }
    return onset + span * tanh((x - onset) / span);
}

/** Aircraft mass of the inputs (fuel burned), kg. */
static double mass_of(const heli_in_t *in)
{
    return ((in != NULL) && (in->mass > 0.0)) ? in->mass : HELI_MASS;
}

/** Uniform random in [0, 1). */
static double rnd(uint32_t *s)
{
    uint32_t x = *s;
    x ^= x << SIM_XS32_A;
    x ^= x >> SIM_XS32_B;
    x ^= x << SIM_XS32_C;
    *s = x;
    return (double)(x >> SIM_XS32_DROP) / SIM_XS32_SCALE;
}

/** Standard normal random number. */
static double gauss(uint32_t *s)
{
    double u1 = rnd(s) + SIM_GAUSS_U_MIN;
    double u2 = rnd(s);
    return sqrt(-SIM_BOX_MULLER_K * log(u1)) * cos(PHYS_TWO_PI * u2);
}

/** NED to body direction cosine matrix. */
static void dcm(const heli_t *h, double c[AX_N][AX_N])
{
    double cf = cos(h->phi), sf = sin(h->phi);
    double ct = cos(h->theta), st = sin(h->theta);
    double cp = cos(h->psi), sp = sin(h->psi);
    c[AX_X][AX_X] = ct * cp;
    c[AX_X][AX_Y] = ct * sp;
    c[AX_X][AX_Z] = -st;
    c[AX_Y][AX_X] = sf * st * cp - cf * sp;
    c[AX_Y][AX_Y] = sf * st * sp + cf * cp;
    c[AX_Y][AX_Z] = sf * ct;
    c[AX_Z][AX_X] = cf * st * cp + sf * sp;
    c[AX_Z][AX_Y] = cf * st * sp - sf * cp;
    c[AX_Z][AX_Z] = cf * ct;
}

static void to_body(double c[AX_N][AX_N], const double n[AX_N], double b[AX_N])
{
    int i;
    for (i = 0; i < AX_N; i++) {
        b[i] = c[i][AX_X] * n[AX_X] + c[i][AX_Y] * n[AX_Y] + c[i][AX_Z] * n[AX_Z];
    }
}

static void to_ned(double c[AX_N][AX_N], const double b[AX_N], double n[AX_N])
{
    int i;
    for (i = 0; i < AX_N; i++) {
        n[i] = c[AX_X][i] * b[AX_X] + c[AX_Y][i] * b[AX_Y] + c[AX_Z][i] * b[AX_Z];
    }
}

static void cross(const double a[AX_N], const double b[AX_N], double o[AX_N])
{
    o[AX_X] = a[AX_Y] * b[AX_Z] - a[AX_Z] * b[AX_Y];
    o[AX_Y] = a[AX_Z] * b[AX_X] - a[AX_X] * b[AX_Z];
    o[AX_Z] = a[AX_X] * b[AX_Y] - a[AX_Y] * b[AX_X];
}

/** Ground height above the origin's elevation at (n, e), m: the terrain, or 0 without one. */
static double ground_at(const heli_in_t *in, double n, double e)
{
    return (in->terrain != NULL) ? terrain_height(in->terrain, n, e) : 0.0;
}

/**
 * Skid and hard-point contact on terrain (used only when a terrain is loaded; flat ground keeps
 * the original model below). Penetration and the normal force are along the local ground
 * normal; friction acts in the ground plane: a stuck skid is held by a stiff, damped spring to
 * its anchor (static friction, so the aircraft does not creep down a slope), and slides when the
 * force reaches mu x N.
 */
static void contact_terrain(const heli_t *h, const heli_in_t *in, double c[AX_N][AX_N], aero_t *a)
{
    double om_b[AX_N] = { h->p, h->q, h->r };
    int i, j;
    for (i = 0; i < HELI_SKID_POINTS; i++) {
        double pn[AX_N], P[AX_N], wr[AX_N], vb[AX_N], vn[AX_N], gn[AX_N];
        double fn[AX_N], fb[AX_N], m[AX_N], vt[AX_N], d[AX_N], ft[AX_N];
        double hn, he, gh, norm, depth, vin, dn, N, fm;
        to_ned(c, k_skid[i], pn);
        for (j = 0; j < AX_N; j++) {
            P[j] = h->pos[j] + pn[j];
        }
        gh = terrain_sample(in->terrain, P[AX_X], P[AX_Y], &hn, &he);
        norm = sqrt(hn * hn + he * he + 1.0);
        gn[AX_X] = hn / norm; /* downward unit normal of the surface z + h(n, e) = 0 */
        gn[AX_Y] = he / norm;
        gn[AX_Z] = 1.0 / norm;
        depth = (P[AX_Z] + gh) / norm;
        a->stuck[i] = false;
        if (depth <= 0.0) {
            continue;
        }
        cross(om_b, k_skid[i], wr);
        for (j = 0; j < AX_N; j++) {
            vb[j] = h->vel[j] + wr[j];
        }
        to_ned(c, vb, vn);
        vin = vn[AX_X] * gn[AX_X] + vn[AX_Y] * gn[AX_Y] + vn[AX_Z] * gn[AX_Z];
        N = HELI_SKID_K * depth + HELI_SKID_C * vin;
        if (N < 0.0) {
            N = 0.0;
        }
        /* tangential: spring to the anchor plus damping, limited to mu N */
        if (h->skid_stuck[i]) {
            memcpy(a->anchor[i], h->skid_anchor[i], sizeof(P));
        } else {
            memcpy(a->anchor[i], P, sizeof(P)); /* touchdown: stick where it touched */
        }
        for (j = 0; j < AX_N; j++) {
            d[j] = P[j] - a->anchor[i][j];
        }
        dn = d[AX_X] * gn[AX_X] + d[AX_Y] * gn[AX_Y] + d[AX_Z] * gn[AX_Z];
        for (j = 0; j < AX_N; j++) {
            vt[j] = vn[j] - vin * gn[j];
            ft[j] = -TERRAIN_SKID_KT * (d[j] - dn * gn[j]) - HELI_SKID_CT * vt[j];
        }
        fm = sqrt(ft[AX_X] * ft[AX_X] + ft[AX_Y] * ft[AX_Y] + ft[AX_Z] * ft[AX_Z]);
        if (fm > HELI_SKID_MU * N) {
            double s = (fm > HELI_FRICTION_EPS) ? HELI_SKID_MU * N / fm : 0.0;
            for (j = 0; j < AX_N; j++) {
                ft[j] *= s;
                /* slipping: the anchor follows so the spring carries the limited force */
                a->anchor[i][j] = P[j] + ft[j] / TERRAIN_SKID_KT;
            }
        }
        a->stuck[i] = true;
        for (j = 0; j < AX_N; j++) {
            fn[j] = -N * gn[j] + ft[j];
        }
        to_body(c, fn, fb);
        cross(k_skid[i], fb, m);
        for (j = 0; j < AX_N; j++) {
            a->F[j] += fb[j];
            a->M[j] += m[j];
        }
        a->ground_N += N;
    }
    for (i = 0; i < HP_N; i++) {
        double pn[AX_N];
        to_ned(c, k_hard[i], pn);
        if (h->pos[AX_Z] + pn[AX_Z] +
                ground_at(in, h->pos[AX_X] + pn[AX_X], h->pos[AX_Y] + pn[AX_Y]) > 0.0) {
            a->hard_contact = true;
        }
    }
}

void heli_decode_swash(const double act[HELI_ACTS], double *coll, double *lon, double *lat)
{
    /* Mid position of the left and right servos. */
    double z0 = 0.5 * (act[HELI_ACT_LEFT] + act[HELI_ACT_RIGHT]); /* rules: allow MAGIC -- mean of two */
    *coll = clampd((z0 / HELI_SWASH_COLL + 1.0) * 0.5, 0.0, 1.0); /* rules: allow MAGIC -- -1 .. 1 to 0 .. 1 */
    *lon = clampd((z0 - act[HELI_ACT_FWD]) / HELI_SWASH_CYC, -1.0, 1.0);
    *lat = clampd((act[HELI_ACT_LEFT] - act[HELI_ACT_RIGHT]) / HELI_SWASH_DIFF, -1.0, 1.0);
}

void heli_encode_swash(double coll, double lon, double lat, double ped, double act[HELI_ACTS])
{
    double z0 = HELI_SWASH_COLL * (2.0 * coll - 1.0); /* rules: allow MAGIC -- 0 .. 1 to -1 .. 1 */
    act[HELI_ACT_FWD] = clampd(z0 - HELI_SWASH_CYC * lon, -1.0, 1.0);
    act[HELI_ACT_LEFT] = clampd(z0 + HELI_SWASH_CYC * lat, -1.0, 1.0);
    act[HELI_ACT_RIGHT] = clampd(z0 - HELI_SWASH_CYC * lat, -1.0, 1.0);
    act[HELI_ACT_TAIL] = clampd(ped, -1.0, 1.0);
}

double heli_nr(const heli_t *h)
{
    return PHYS_PERCENT * h->omega / HELI_OMEGA0;
}

double heli_height(const heli_t *h)
{
    return -h->pos[AX_Z];
}

/** Engine power from gas-generator speed, W. */
static double eng_power(double n1)
{
    double x = clampd((n1 - HELI_N1_IDLE) / HELI_N1_P_SPAN, 0.0, HELI_ENG_X_MAX);
    /* above the take-off point the power grows linearly, at the slope of the OEI ratings */
    return HELI_P_ENG_REF * ((x <= 1.0) ? pow(x, HELI_ENG_P_EXP) : 1.0 + HELI_ENG_P_HI_SLOPE * (x - 1.0));
}

/** Steady-state N1 for a fuel demand. */
static double n1_ss_from_wf(double wf)
{
    return HELI_N1_WF0 + HELI_N1_PER_WF * wf;
}


/** Inverse of eng_power. */
static double n1_for_power(double p)
{
    double r = clampd(p / HELI_P_ENG_REF, 0.0, HELI_ENG_P_RATIO_MAX);
    double x = (r <= 1.0) ? pow(r, 1.0 / HELI_ENG_P_EXP) : 1.0 + (r - 1.0) / HELI_ENG_P_HI_SLOPE;
    return HELI_N1_IDLE + HELI_N1_P_SPAN * x;
}

/** Steady corrected TOT from corrected fuel flow and N1, with the steep rise near the ratings, deg C. */
static double tot_corrected(double wfc, double n1c)
{
    double n1c_lim = (n1c > HELI_TOT_N1C_MIN) ? n1c : HELI_TOT_N1C_MIN;
    double n1f = HELI_N1_WF0 + HELI_N1_PER_WF * wfc; /* the N1 the fuel flow would settle at */
    double hi = fmax(n1f - HELI_TOT_HI_N1, 0.0);
    return HELI_TOT_BASE + HELI_TOT_GAIN * wfc * sqrt(PHYS_PERCENT / n1c_lim) + HELI_TOT_HI_K * hi * hi;
}

/** Atmosphere ratios to ISA sea level; zero (not set) means ISA sea level. */
static double atm_sigma(const heli_in_t *in)
{
    return (in->sigma > 0.0) ? in->sigma : 1.0;
}

static double atm_delta(const heli_in_t *in)
{
    return (in->delta > 0.0) ? in->delta : 1.0;
}

static double atm_theta(const heli_in_t *in)
{
    return (in->theta > 0.0) ? in->theta : 1.0;
}

/** Ambient factor of corrected fuel flow and power, delta x sqrt(theta). */
static double atm_dsq(const heli_in_t *in)
{
    return atm_delta(in) * sqrt(atm_theta(in));
}

/** Fuel demand that holds N1 steady in the ambient air (corrected fuel flow x delta sqrt(theta)). */
double heli_trim_wf(double n1, const heli_in_t *in)
{
    double sq = sqrt(atm_theta(in));
    return clampd((n1 / sq - HELI_N1_WF0) / HELI_N1_PER_WF * atm_dsq(in), 0.0, 1.0);
}

/** Engine power in the ambient air: the gas generator runs at corrected speed N1 / sqrt(theta)
    and delivers delta x sqrt(theta) times the sea-level power of that corrected speed, so a hot
    or high day gives less power at the same N1. */
static double eng_power_amb(double n1, const heli_in_t *in)
{
    double th = atm_theta(in);
    return eng_power(n1 / sqrt(th)) * atm_delta(in) * sqrt(th);
}

double heli_engine_power(double n1, const heli_in_t *in)
{
    return eng_power_amb(n1, in);
}


/** Inverse of eng_power_amb. */
static double n1_for_power_amb(double p, const heli_in_t *in)
{
    double th = atm_theta(in);
    return n1_for_power(p / (atm_delta(in) * sqrt(th))) * sqrt(th);
}

/** A temperature at the same corrected operating point as its ISA sea-level value, deg C. */
static double temp_amb(double t_isa, const heli_in_t *in)
{
    return (t_isa + PHYS_C_TO_K) * atm_theta(in) - PHYS_C_TO_K;
}

double heli_engine_tot(double n1, const heli_in_t *in)
{
    double n1c = n1 / sqrt(atm_theta(in));
    return temp_amb(tot_corrected(clampd((n1c - HELI_N1_WF0) / HELI_N1_PER_WF, 0.0, 1.0), n1c), in);
}

/** Mean wind plus the extra wind (no turbulence), NED. */
static void mean_wind(const heli_in_t *in, double w[AX_N])
{
    double from = in->wind_from_deg * PHYS_D2R;
    w[AX_X] = -in->wind_speed * cos(from) + in->wind_extra[AX_X];
    w[AX_Y] = -in->wind_speed * sin(from) + in->wind_extra[AX_Y];
    w[AX_Z] = in->wind_extra[AX_Z];
}

/** Coefficients of a cubic, c0 + c1 z + c2 z^2 + c3 z^3. */
enum { CUB_0 = 0, CUB_1, CUB_2, CUB_3, CUB_N };

/** Solve n <= CUB_N linear equations A x = b (Gaussian elimination, partial pivoting). */
static void solve_small(int n, double A[CUB_N][CUB_N], double b[CUB_N], double x[CUB_N])
{
    int i, j, k;
    for (i = 0; i < n; i++) {
        int piv = i;
        for (j = i + 1; j < n; j++) {
            if (fabs(A[j][i]) > fabs(A[piv][i])) {
                piv = j;
            }
        }
        for (k = 0; k < n; k++) {
            double t = A[i][k];
            A[i][k] = A[piv][k];
            A[piv][k] = t;
        }
        {
            double t = b[i];
            b[i] = b[piv];
            b[piv] = t;
        }
        if (fabs(A[i][i]) < HELI_TRIM_PIVOT_MIN) {
            A[i][i] = HELI_TRIM_PIVOT_MIN;
        }
        for (j = i + 1; j < n; j++) {
            double f = A[j][i] / A[i][i];
            for (k = i; k < n; k++) {
                A[j][k] -= f * A[i][k];
            }
            b[j] -= f * b[i];
        }
    }
    for (i = n - 1; i >= 0; i--) {
        double sum = b[i];
        for (k = i + 1; k < n; k++) {
            sum -= A[i][k] * x[k];
        }
        x[i] = sum / A[i][i];
    }
}

/** Momentum-theory induced velocity v (scaled with vh) at climb ratio z, edgewise ratio x, from start v0; slope dv/dz. */
static double mom_root(double z, double x, double v0, double *dvdz)
{
    double v = v0, s, S;
    int k;
    for (k = 0; k < HELI_VRS_ITER; k++) {
        double g, gv;
        s = z + v;
        S = fmax(sqrt(x * x + s * s), HELI_VRS_EPS);
        g = v * S - 1.0;
        gv = S + v * s / S;
        if (fabs(gv) < HELI_VRS_EPS) {
            break;
        }
        v = fmax(v - g / gv, 0.0);
    }
    s = z + v;
    S = fmax(sqrt(x * x + s * s), HELI_VRS_EPS);
    *dvdz = -(v * s / S) / fmax(S + v * s / S, HELI_VRS_EPS);
    return v;
}

/** Cubic p(z) = c0 + c1 z + c2 z^2 + c3 z^3 and its slope. */
static double cubic(const double c[CUB_N], double z, double *slope)
{
    *slope = c[CUB_1] + 2.0 * c[CUB_2] * z + 3.0 * c[CUB_3] * z * z; /* rules: allow MAGIC -- derivative of a cubic */
    return c[CUB_0] + z * (c[CUB_1] + z * (c[CUB_2] + z * c[CUB_3]));
}

/** Cubic through value and slope at z1, and value and slope at z2 (or value only and no constant term when d2 is NULL). */
static void cubic_fit(double z1, double p1, double d1, double z2, double p2, const double *d2, double c[CUB_N])
{
    double A[CUB_N][CUB_N] = { { 0 } }, b[CUB_N] = { p1, d1, p2, 0.0 }, x[CUB_N] = { 0.0, 0.0, 0.0, 0.0 };
    if (d2 != NULL) {
        double r[CUB_N][CUB_N] = { { 1.0, z1, z1 * z1, z1 * z1 * z1 },
                                   { 0.0, 1.0, 2.0 * z1, 3.0 * z1 * z1 }, /* rules: allow MAGIC -- slope of a cubic */
                                   { 1.0, z2, z2 * z2, z2 * z2 * z2 },
                                   { 0.0, 1.0, 2.0 * z2, 3.0 * z2 * z2 } }; /* rules: allow MAGIC -- slope of a cubic */
        memcpy(A, r, sizeof(A));
        b[CUB_3] = *d2;
        solve_small(CUB_N, A, b, x);
        memcpy(c, x, sizeof(x));
    } else {
        double r[CUB_N][CUB_N] = { { z1, z1 * z1, z1 * z1 * z1, 0.0 },
                                   { 1.0, 2.0 * z1, 3.0 * z1 * z1, 0.0 }, /* rules: allow MAGIC -- slope of a cubic */
                                   { z2, z2 * z2, z2 * z2 * z2, 0.0 },
                                   { 0.0, 0.0, 0.0, 0.0 } };
        memcpy(A, r, sizeof(A));
        solve_small(CUB_3, A, b, x); /* no constant term: three unknowns */
        c[CUB_0] = 0.0;
        c[CUB_1] = x[CUB_0];
        c[CUB_2] = x[CUB_1];
        c[CUB_3] = x[CUB_2];
    }
}

/** Baseline inflow (scaled): momentum theory, its vertical-descent gap bridged by a cubic (Johnson 2005 table 3 step 2). */
static double vrs_baseline(double z, double x, double *dvdz)
{
    double xr = x / HELI_VRS_XC, za, zb;
    if (z >= 0.0 || xr >= 1.0) {
        return mom_root(z, x, fmax(-z, 0.0) + HELI_VRS_V0_HELI, dvdz);
    }
    za = HELI_VRS_ZA + HELI_VRS_Z_SHIFT * xr * xr;
    zb = HELI_VRS_ZB + HELI_VRS_Z_SHIFT * xr * xr;
    if (xr > 0.5) { /* rules: allow MAGIC -- Johnson 2005 table 3 */
        zb += HELI_VRS_ZB_BLEND * (za - zb) * pow(2.0 * xr - 1.0, 3.0); /* rules: allow MAGIC -- table 3 */
    }
    if (z > za) {
        return mom_root(z, x, -z + HELI_VRS_V0_HELI, dvdz);
    }
    if (z < zb) {
        return mom_root(z, x, 0.0, dvdz);
    }
    {
        double da, db, va = mom_root(za, x, -za + HELI_VRS_V0_HELI, &da), vb = mom_root(zb, x, 0.0, &db), c[CUB_N];
        cubic_fit(za, va, da, zb, vb, NULL, c);
        return cubic(c, z, dvdz);
    }
}

/** Induced velocity in vortex ring state, scaled with vh: Johnson, NASA/TP-2005-213477, tables 3 and 4. */
static double vrs_inflow(double z, double x)
{
    double dvb, v = vrs_baseline(z, x, &dvb);
    if (z < 0.0 && x < HELI_VRS_XM) {
        double xm = x / HELI_VRS_XM;
        double wn = pow(1.0 - xm * xm, HELI_VRS_EXP_N), wx = pow(1.0 - xm * xm, HELI_VRS_EXP_X);
        double zmid = 0.5 * (HELI_VRS_ZN + HELI_VRS_ZX); /* rules: allow MAGIC -- midpoint */
        double zhalf = 0.5 * (HELI_VRS_ZN - HELI_VRS_ZX); /* rules: allow MAGIC -- half span */
        double zd = HELI_VRS_ZD, zn = zmid + zhalf * wn, zx = zmid - zhalf * wx;
        double ze = HELI_VRS_ZE + (zx - HELI_VRS_ZX);
        double fade = sqrt(1.0 - pow(xm, HELI_VRS_EXP_M));
        if (z > ze && z < zd) {
            double dn, dx, c[CUB_N], slope, inc;
            double vn = vrs_baseline(zn, x, &dn), vx = vrs_baseline(zx, x, &dx);
            double pn = (HELI_VRS_NN - (zn + vn)) * fade, px = (HELI_VRS_NX - (zx + vx)) * fade;
            double sn = -(1.0 + dn), sx = -(1.0 + dx);
            if (z >= zn) {
                cubic_fit(zd, 0.0, 0.0, zn, pn, &sn, c);
            } else if (z >= zx) {
                cubic_fit(zn, pn, sn, zx, px, &sx, c);
            } else {
                cubic_fit(zx, px, sx, ze, 0.0, NULL, c);
            }
            inc = cubic(c, z, &slope);
            v += HELI_VRS_F * inc;
        }
    }
    return fmax(v, 0.0);
}

double heli_vrs_inflow(double z, double x)
{
    return vrs_inflow(z, x);
}

/** Forces, moments and powers for the present state. */
static void evaluate(const heli_t *h, const heli_in_t *in, aero_t *a, bool ground)
{
    double c[AX_N][AX_N];
    double wb[AX_N], va[AX_N], vh[AX_N];
    double VT, mux, muy, mu2, Vc, lam, CT, T;
    double theta0, B1, A1;
    double nrr = h->omega / HELI_OMEGA0;
    double om = (h->omega > HELI_OMEGA_MIN_AERO) ? h->omega : HELI_OMEGA_MIN_AERO;
    double rho = PHYS_RHO0 * atm_sigma(in);
    int i;

    memset(a, 0, sizeof(*a));
    dcm(h, c);
    to_body(c, h->wind, wb);
    for (i = 0; i < AX_N; i++) {
        va[i] = h->vel[i] - wb[i];
    }
    vh[AX_X] = va[AX_X] + h->q * HELI_HUB_Z;
    vh[AX_Y] = va[AX_Y] - h->p * HELI_HUB_Z;
    vh[AX_Z] = va[AX_Z];

    heli_decode_swash(h->act, &a->coll, &a->lon, &a->lat);
    theta0 = a->coll * HELI_COLL_MAX_DEG * PHYS_D2R;
    B1 = a->lon * HELI_LON_MAX_DEG * PHYS_D2R;
    A1 = a->lat * HELI_LAT_MAX_DEG * PHYS_D2R;

    /* Main rotor thrust (blade element) */
    VT = h->omega * HELI_R_MR;
    if (VT < 1.0) {
        VT = 1.0;
    }
    mux = vh[AX_X] / VT;
    muy = vh[AX_Y] / VT;
    mu2 = mux * mux + muy * muy;
    Vc = -vh[AX_Z];
    lam = (h->vi + Vc) / VT;
    /* Blade-element thrust: C_T = sigma a / 2 (theta0 (1/3 + mu^2 / 2) - lambda / 2). */
    CT = 0.5 * HELI_SIGMA * HELI_A_LIFT * /* rules: allow MAGIC -- formula above */
         (theta0 * (1.0 / 3.0 + 0.5 * mu2) - 0.5 * lam); /* rules: allow MAGIC -- formula above */
    /* Blade stall: C_T / sigma levels off at the stall boundary (falling with mu) and drops in deep stall. */
    {
        double tl_max = fmax(HELI_CTS_MAX0 - HELI_CTS_MAX_MU * sqrt(mu2), HELI_CTS_MAX_MIN);
        double tl_on = HELI_CTS_ONSET * tl_max;
        double tl = CT / HELI_SIGMA;
        a->cts_be = tl;
        if (tl > tl_on) {
            double deep = clampd((tl - tl_max) / tl_max, 0.0, 1.0);
            a->stall = fmin((tl - tl_on) / tl_max, HELI_STALL_DEPTH_MAX);
            tl = soft_limit(tl, tl_on, tl_max) * (1.0 - HELI_STALL_DROP * deep);
        }
        a->cts = tl;
        CT = clampd(tl * HELI_SIGMA, HELI_CT_MIN, HELI_CT_MAX);
        /* stalled: flapping follows the lift the blades still carry, the stall moment adds the rest */
        theta0 -= (a->cts_be - a->cts) / (0.5 * HELI_A_LIFT * (1.0 / 3.0 + 0.5 * mu2)); /* rules: allow MAGIC -- inverse of C_T above */
    }
    T = CT * rho * HELI_A_MR * VT * VT;
    a->T = T;

    /* Induced velocity target: Glauert momentum theory, vortex-ring fit, ground effect */
    {
        /* Momentum theory, hover induced velocity: v_h = sqrt(T / (2 rho A)). */
        double vh0 = sqrt(fabs(T) / (2.0 * rho * HELI_A_MR)); /* rules: allow MAGIC -- formula above */
        double Vhor = sqrt(vh[AX_X] * vh[AX_X] + vh[AX_Y] * vh[AX_Y]);
        double v = (h->vi > HELI_VI_MIN) ? h->vi : HELI_VI_MIN;
        double hub_h = heli_height(h) - HELI_HUB_Z; /* HELI_HUB_Z < 0: hub above the reference point */
        int k;
        if (in->terrain != NULL) {
            hub_h -= terrain_height(in->terrain, h->pos[AX_X], h->pos[AX_Y]); /* above the ground below */
        }
        if (vh0 < HELI_VH0_MIN) {
            v = 0.0;
        } else {
            for (k = 0; k < HELI_INFLOW_ITER; k++) {
                double s = Vc + v;
                double d = sqrt(Vhor * Vhor + s * s);
                double f, df;
                if (d < HELI_INFLOW_D_MIN) {
                    d = HELI_INFLOW_D_MIN;
                }
                f = v - vh0 * vh0 / d;
                df = 1.0 + vh0 * vh0 * s / (d * d * d);
                if (df < HELI_INFLOW_DF_MIN) {
                    df = HELI_INFLOW_DF_MIN;
                }
                v = clampd(v - HELI_INFLOW_RELAX * f / df, 0.0, HELI_INFLOW_MAX_K * vh0 + 1.0);
            }
            if (Vc < 0.0 && Vhor < HELI_VRS_XM * vh0) {
                v = vh0 * vrs_inflow(Vc / vh0, Vhor / vh0); /* descent at low speed: vortex ring state */
            }
            if (hub_h < HELI_IGE_H_MAX_R * HELI_R_MR) {
                /* Hayden: induced power IGE / OGE = 1 / (A + B (2R / z)^2), faded out with speed */
                double zh = (hub_h > HELI_IGE_H_MIN) ? hub_h : HELI_IGE_H_MIN;
                double dz = 2.0 * HELI_R_MR / zh; /* rules: allow MAGIC -- rotor diameter 2R */
                double red = fmax(1.0 - 1.0 / (HELI_IGE_HAYDEN_A + HELI_IGE_HAYDEN_B * dz * dz), 0.0);
                double ratio = Vhor / ((v > 1.0) ? v : 1.0);
                double k_ige = red / (1.0 + ratio * ratio);
                v *= 1.0 - clampd(k_ige, 0.0, HELI_IGE_K_MAX);
            }
            if (T < 0.0) {
                v = 0.0;
            }
        }
        a->vi_target = v;
    }

    /* Flapping: steady disc tilt relative to the shaft */
    {
        /* Blow-back: (8/3 theta0 - 2 lambda) / (1 - mu^2 / 2). */
        double blow = (8.0 / 3.0 * theta0 - 2.0 * lam) / (1.0 - 0.5 * mu2); /* rules: allow MAGIC -- formula above */
        /* body rates: on-axis lag 16 / Lock, gyroscopic cross term for the anticlockwise rotor */
        a->beta_f_ss = clampd(B1 - mux * blow + ((HELI_FLAP_K / HELI_LOCK) * h->q + HELI_FLAP_CROSS * h->p) / om,
                              -HELI_BETA_MAX, HELI_BETA_MAX);
        a->beta_r_ss = clampd(A1 - muy * blow + (-(HELI_FLAP_K / HELI_LOCK) * h->p + HELI_FLAP_CROSS * h->q) / om,
                              -HELI_BETA_MAX, HELI_BETA_MAX);
    }

    /* Coning (output only): each blade's flap equilibrium of lift, centrifugal and hub-spring
       moments, beta0 = Lock / (8 nu^2) (theta0 (1 + mu^2) - 4/3 lambda). The flap frequency ratio
       nu^2 = 1 + K_beta / (I_b Omega^2) uses the per-blade share of the hub stiffness,
       K_beta = 2 HELI_K_HUB / HELI_N_BLADES, and the blade inertia given by the Lock number,
       I_b = rho a c R^4 / Lock. Faded out at low rotor speed, where it is not defined. */
    {
        double chord = HELI_SIGMA * PHYS_PI * HELI_R_MR / HELI_N_BLADES;
        double ib = PHYS_RHO0 * HELI_A_LIFT * chord *
                    pow(HELI_R_MR, 4.0) / HELI_LOCK; /* rules: allow MAGIC -- I_b, formula above */
        double nu2 = 1.0 + (2.0 * HELI_K_HUB / HELI_N_BLADES) / /* rules: allow MAGIC -- K_beta, formula above */
                           (ib * HELI_OMEGA0 * HELI_OMEGA0);
        double fade = clampd(nrr / HELI_CONING_NR_FADE, 0.0, 1.0);
        a->beta0 = clampd(HELI_LOCK / (8.0 * nu2) * /* rules: allow MAGIC -- coning */
                              (theta0 * (1.0 + mu2) - 4.0 / 3.0 * lam), /* rules: allow MAGIC -- coning */
                          HELI_CONING_MIN_RAD,
                          HELI_CONING_MAX_RAD) *
                   fade * fade;
    }

    /* Rotor force and moments */
    {
        double n[AX_N], rh[AX_N] = { 0.0, 0.0, HELI_HUB_Z }, m[AX_N];
        double kh = HELI_K_HUB * nrr * nrr;
        n[AX_X] = sin(h->beta_f);
        n[AX_Y] = sin(h->beta_r);
        n[AX_Z] = -cos(h->beta_f) * cos(h->beta_r);
        for (i = 0; i < AX_N; i++) {
            a->Fr[i] = T * n[i];
            a->F[i] += a->Fr[i];
        }
        cross(rh, a->Fr, m);
        a->M[AX_X] += m[AX_X] + kh * h->beta_r;
        a->M[AX_Y] += m[AX_Y] - kh * h->beta_f;
        a->M[AX_Z] += m[AX_Z];
        /* Retreating-blade stall past the boundary: pitch up and roll to the retreating (left) side. */
        if (a->stall > 1.0 - HELI_CTS_ONSET) {
            double ms = HELI_STALL_M_K * clampd(a->stall - (1.0 - HELI_CTS_ONSET), 0.0, HELI_STALL_M_DEPTH_MAX) *
                        clampd(sqrt(mu2) / HELI_STALL_MU_REF, 0.0, 1.0) * fabs(T) * HELI_R_MR;
            a->M[AX_Y] += ms;
            a->M[AX_X] -= ms;
        }
    }

    /* Rotor power */
    {
        double p_ind = (T > 0.0 && h->vi > 0.0) ? HELI_KAPPA * T * h->vi : T * h->vi;
        /* Profile power sigma delta / 8 rho A (Omega R)^3 (1 + K mu^2), delta = d0 + d2 C_T^2 + stall drag. */
        double stall_over = fmin(a->stall * fmax(HELI_CTS_MAX0 - HELI_CTS_MAX_MU * sqrt(mu2), HELI_CTS_MAX_MIN),
                                 HELI_STALL_OVER_MAX);
        double delta = HELI_CD0 + HELI_CD2 * CT * CT + HELI_CD_STALL_K * stall_over * stall_over;
        double p0 = HELI_SIGMA * delta / 8.0 * rho * HELI_A_MR * /* rules: allow MAGIC -- formula above */
                    VT * VT * VT * (1.0 + HELI_PROFILE_K * mu2);
        double fv = a->Fr[AX_X] * vh[AX_X] + a->Fr[AX_Y] * vh[AX_Y] + a->Fr[AX_Z] * vh[AX_Z];
        if (h->omega < 1.0) {
            p0 = 0.0;
        }
        a->P_rotor = p_ind + p0 + fv;
    }

    /* Tail rotor */
    {
        double vty = va[AX_Y] - h->r * HELI_L_TR - h->p * HELI_Z_TR;
        double nrt = nrr * h->tr_spd; /* after a drive failure the fan runs down: thrust with its speed */
        double ttr;
        double tmax = HELI_TR_T_MAX * nrt * nrt * atm_sigma(in);
        a->tr_deg = HELI_TR_PITCH0 - HELI_TR_PITCH_RANGE * h->act[HELI_ACT_TAIL];
        ttr = (HELI_K_TR * nrt * nrt * a->tr_deg - HELI_KV_TR * vty * nrt) * atm_sigma(in);
        /* fan blade stall: the thrust levels off at its limit, either way */
        if (tmax > HELI_TR_T_EPS) {
            a->tr_sat = fabs(ttr) / tmax;
            ttr = (ttr < 0.0) ? -soft_limit(-ttr, HELI_TR_T_ONSET * tmax, tmax)
                              : soft_limit(ttr, HELI_TR_T_ONSET * tmax, tmax);
        }
        a->Ttr = ttr;
        a->F[AX_Y] += ttr;
        a->M[AX_X] += -HELI_Z_TR * ttr;
        a->M[AX_Z] += -HELI_L_TR * ttr;
        /* Induced power from momentum theory, T sqrt(T / (2 rho A)), plus the profile power. */
        a->P_tr = in->tr_drive_fail
                      ? 0.0
                      : fabs(ttr) * sqrt(fabs(ttr) / (2.0 * rho * HELI_A_TR)) * /* rules: allow MAGIC -- see above */
                            HELI_TR_KAPPA +
                        HELI_TR_P0 * nrr * nrr * nrr *
                            (1.0 + HELI_TR_P_STALL_K * fmax(a->tr_sat - HELI_TR_T_ONSET, 0.0) *
                                       fmax(a->tr_sat - HELI_TR_T_ONSET, 0.0));
    }
    a->P_acc = HELI_P_ACC * clampd(nrr, 0.0, HELI_NR_ACC_MAX);

    /* Engine torque (through the freewheel) and its reaction on the fuselage */
    {
        double qe = 0.0;
        double om_min = HELI_OMEGA_ENG_MIN_FRAC * HELI_OMEGA0;
        double om_e = (h->omega > om_min) ? h->omega : om_min;
        for (i = 0; i < HELI_ENGINES; i++) {
            if (!in->drive_lost[i]) {
                qe += h->eng[i].power / om_e;
            }
        }
        a->Q_eng = qe;
        a->M[AX_Z] += qe - (a->P_tr + a->P_acc) / om;
    }

    /* Side drag of the boom and fin turning in yaw, -K r|r|: a spin settles at a finite rate. */
    a->M[AX_Z] += -HELI_YAW_DRAG_K * atm_sigma(in) * h->r * fabs(h->r);

    /* Fuselage drag, -rho / 2 S v |v| on each axis */
    a->F[AX_X] += -0.5 * rho * HELI_FX_AREA * va[AX_X] * fabs(va[AX_X]); /* rules: allow MAGIC -- drag */
    a->F[AX_Y] += -0.5 * rho * HELI_FY_AREA * va[AX_Y] * fabs(va[AX_Y]); /* rules: allow MAGIC -- drag */
    a->F[AX_Z] += -0.5 * rho * HELI_FZ_AREA * va[AX_Z] * fabs(va[AX_Z]); /* rules: allow MAGIC -- drag */

    /* Horizontal stabiliser and fin, faded in above 5 m/s */
    if (va[AX_X] > HELI_SURF_V0) {
        double fade = clampd((va[AX_X] - HELI_SURF_V0) / HELI_SURF_FADE_V, 0.0, 1.0);
        double qd = 0.5 * rho * /* rules: allow MAGIC -- dynamic pressure rho V^2 / 2 */
                    (va[AX_X] * va[AX_X] + va[AX_Y] * va[AX_Y] + va[AX_Z] * va[AX_Z]);
        double alpha = atan2(va[AX_Z] * (1.0 - HELI_HS_DOWNWASH) + h->q * HELI_L_HS, va[AX_X]);
        double beta = atan2(va[AX_Y] - h->r * HELI_L_VF, va[AX_X]);
        double lhs = qd * HELI_S_HS * HELI_A_SURF *
                     clampd(alpha, -HELI_SURF_ALPHA_MAX, HELI_SURF_ALPHA_MAX) * fade;
        double yvf = qd * HELI_S_VF * HELI_A_SURF *
                     clampd(beta - HELI_VF_CAMBER_DEG * PHYS_D2R, -HELI_SURF_ALPHA_MAX, HELI_SURF_ALPHA_MAX) * fade;
        a->F[AX_Z] += -lhs;
        a->M[AX_Y] += -lhs * HELI_L_HS;
        a->F[AX_Y] += -yvf;
        a->M[AX_Z] += yvf * HELI_L_VF;
        /* fuselage Munk moments, unstable in pitch and yaw: K q sin(2 alpha) / 2 */
        {
            double sa = sin(2.0 * atan2(va[AX_Z], va[AX_X])) * 0.5; /* rules: allow MAGIC -- sin(2 alpha) / 2 */
            double sb = sin(2.0 * atan2(va[AX_Y], va[AX_X])) * 0.5; /* rules: allow MAGIC -- sin(2 beta) / 2 */
            a->M[AX_Y] += HELI_FUS_K_M * qd * fade * sa;
            a->M[AX_Z] -= HELI_FUS_K_N * qd * fade * sb;
        }
    }

    /* Gravity */
    a->F[AX_X] += mass_of(in) * PHYS_G0 * c[AX_X][AX_Z];
    a->F[AX_Y] += mass_of(in) * PHYS_G0 * c[AX_Y][AX_Z];
    a->F[AX_Z] += mass_of(in) * PHYS_G0 * c[AX_Z][AX_Z];

    /* Skids */
    if (ground && in->terrain != NULL) {
        contact_terrain(h, in, c, a);
    } else if (ground) {
        double om_b[AX_N] = { h->p, h->q, h->r };
        for (i = 0; i < HELI_SKID_POINTS; i++) {
            double pn[AX_N], pb[AX_N], vb[AX_N], vn[AX_N], wr[AX_N];
            double depth;
            to_ned(c, k_skid[i], pn);
            depth = h->pos[AX_Z] + pn[AX_Z];
            if (depth > 0.0) {
                double N, fn[AX_N], fb[AX_N], m[AX_N], vt;
                cross(om_b, k_skid[i], wr);
                for (int j = 0; j < AX_N; j++) {
                    vb[j] = h->vel[j] + wr[j];
                }
                to_ned(c, vb, vn);
                N = HELI_SKID_K * depth + HELI_SKID_C * vn[AX_Z];
                if (N < 0.0) {
                    N = 0.0;
                }
                vt = sqrt(vn[AX_X] * vn[AX_X] + vn[AX_Y] * vn[AX_Y]);
                fn[AX_X] = 0.0;
                fn[AX_Y] = 0.0;
                if (vt > HELI_SKID_VT_MIN) {
                    double ft = HELI_SKID_CT * vt;
                    if (ft > HELI_SKID_MU * N) {
                        ft = HELI_SKID_MU * N;
                    }
                    fn[AX_X] = -ft * vn[AX_X] / vt;
                    fn[AX_Y] = -ft * vn[AX_Y] / vt;
                }
                fn[AX_Z] = -N;
                to_body(c, fn, fb);
                cross(k_skid[i], fb, m);
                for (int j = 0; j < AX_N; j++) {
                    a->F[j] += fb[j];
                    a->M[j] += m[j];
                }
                a->ground_N += N;
            }
            (void)pb;
        }
        for (i = 0; i < HP_N; i++) {
            double pn[AX_N];
            to_ned(c, k_hard[i], pn);
            if (h->pos[AX_Z] + pn[AX_Z] > 0.0) {
                a->hard_contact = true;
            }
        }
    }
    (void)in;
}

/** Iterate inflow and flapping to their steady values (trim). */
static void quasi_steady(heli_t *h, const heli_in_t *in, aero_t *a)
{
    int k;
    for (k = 0; k < HELI_QS_ITER; k++) {
        evaluate(h, in, a, false);
        h->vi += HELI_QS_RELAX * (a->vi_target - h->vi);
        h->beta_f = a->beta_f_ss;
        h->beta_r = a->beta_r_ss;
    }
    evaluate(h, in, a, false);
}

/** Trim residuals for controls x = coll, lon, lat, ped, theta, phi. */
static void trim_residual(heli_t *h, const heli_in_t *in, const double x[TR_N],
                          const double vned[AX_N], double res[RS_N])
{
    aero_t a;
    double c[AX_N][AX_N];
    heli_encode_swash(x[TR_COLL], x[TR_LON], x[TR_LAT], x[TR_PED], h->act);
    h->theta = x[TR_THETA];
    h->phi = x[TR_PHI];
    dcm(h, c);
    to_body(c, vned, h->vel);
    h->p = h->q = h->r = 0.0;
    quasi_steady(h, in, &a);
    {
        /* Rotor torque balance: engines deliver exactly the required power. */
        double need = a.P_rotor + a.P_tr + a.P_acc;
        double qe = need / h->omega;
        double qe_now = a.Q_eng;
        a.M[AX_Z] += qe - qe_now;
    }
    res[RS_FX] = a.F[AX_X] / mass_of(in);
    res[RS_FY] = a.F[AX_Y] / mass_of(in);
    res[RS_FZ] = a.F[AX_Z] / mass_of(in);
    res[RS_MX] = HELI_TRIM_M_SCALE * a.M[AX_X] / HELI_IXX;
    res[RS_MY] = HELI_TRIM_M_SCALE * a.M[AX_Y] / HELI_IYY;
    res[RS_MZ] = HELI_TRIM_M_SCALE * a.M[AX_Z] / HELI_IZZ;
}

/** Solve A x = b (6x6) by Gaussian elimination with partial pivoting. */
static int solve6(double A[TR_N][TR_N], double b[TR_N], double x[TR_N])
{
    int i, j, k;
    for (i = 0; i < TR_N; i++) {
        int piv = i;
        for (j = i + 1; j < TR_N; j++) {
            if (fabs(A[j][i]) > fabs(A[piv][i])) {
                piv = j;
            }
        }
        if (fabs(A[piv][i]) < HELI_TRIM_PIVOT_MIN) {
            return -1;
        }
        if (piv != i) {
            for (k = 0; k < TR_N; k++) {
                double t = A[i][k];
                A[i][k] = A[piv][k];
                A[piv][k] = t;
            }
            {
                double t = b[i];
                b[i] = b[piv];
                b[piv] = t;
            }
        }
        for (j = i + 1; j < TR_N; j++) {
            double f = A[j][i] / A[i][i];
            for (k = i; k < TR_N; k++) {
                A[j][k] -= f * A[i][k];
            }
            b[j] -= f * b[i];
        }
    }
    for (i = TR_N - 1; i >= 0; i--) {
        double s = b[i];
        for (k = i + 1; k < TR_N; k++) {
            s -= A[i][k] * x[k];
        }
        x[i] = s / A[i][i];
    }
    return 0;
}

/** Engines lit and sharing the power required in the present state. */
static void engines_share_power(heli_t *h, const heli_in_t *in)
{
    aero_t a;
    double need;
    int i;
    evaluate(h, in, &a, false);
    need = a.P_rotor + a.P_tr + a.P_acc;
    for (i = 0; i < HELI_ENGINES; i++) {
        heli_engine_t *e = &h->eng[i];
        e->lit = true;
        e->power = need / HELI_ENGINES;
        e->n1 = n1_for_power_amb(e->power, in);
        e->tot = heli_engine_tot(e->n1, in);
        e->oil = HELI_OIL_P100 * e->n1 / PHYS_PERCENT;
        e->torque = PHYS_PERCENT * e->power / HELI_P_TQ100;
    }
}

/** Trim the aircraft at the given NED velocity (heading held at h->psi, no rates). Returns
    true when every force and moment residual is small. */
static bool trim(heli_t *h, const heli_in_t *in, const double vned[AX_N], bool from_present)
{
    double x[TR_N] = { HELI_TRIM_COLL0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    double res[RS_N];
    bool ok = true;
    int it, i, j;
    if (from_present) {
        heli_decode_swash(h->act, &x[TR_COLL], &x[TR_LON], &x[TR_LAT]);
        x[TR_PED] = h->act[HELI_ACT_TAIL];
        x[TR_THETA] = h->theta;
        x[TR_PHI] = h->phi;
    } else if (hypot(vned[AX_X], vned[AX_Y]) > HELI_TRIM_FWD_V) {
        x[TR_COLL] = HELI_TRIM_COLL0_FWD;
        x[TR_LON] = HELI_TRIM_LON0_FWD;
        x[TR_THETA] = HELI_TRIM_THETA0_FWD;
    }
    for (it = 0; it < HELI_TRIM_ITER; it++) {
        double J[RS_N][TR_N], dx[TR_N], r0[RS_N];
        trim_residual(h, in, x, vned, r0);
        for (j = 0; j < TR_N; j++) {
            double xp[TR_N];
            memcpy(xp, x, sizeof(xp));
            xp[j] += HELI_TRIM_DX;
            trim_residual(h, in, xp, vned, res);
            for (i = 0; i < RS_N; i++) {
                J[i][j] = (res[i] - r0[i]) / HELI_TRIM_DX;
            }
        }
        for (i = 0; i < RS_N; i++) {
            r0[i] = -r0[i];
        }
        if (solve6(J, r0, dx) != 0) {
            break;
        }
        for (j = 0; j < TR_N; j++) {
            x[j] += clampd(dx[j], -HELI_TRIM_STEP_MAX, HELI_TRIM_STEP_MAX);
        }
        x[TR_COLL] = clampd(x[TR_COLL], 0.0, 1.0);
        x[TR_LON] = clampd(x[TR_LON], -1.0, 1.0);
        x[TR_LAT] = clampd(x[TR_LAT], -1.0, 1.0);
        x[TR_PED] = clampd(x[TR_PED], -1.0, 1.0);
    }
    trim_residual(h, in, x, vned, res);
    for (i = 0; i < RS_N; i++) {
        if (!(fabs(res[i]) < HELI_TRIM_TOL)) {
            ok = false;
        }
    }
    engines_share_power(h, in);
    return ok;
}

void heli_qs_forces(const heli_t *h, const heli_in_t *in, double F[AX_N], double M[AX_N], double *power)
{
    heli_t hc = *h;
    aero_t a;
    int i;
    mean_wind(in, hc.wind);
    quasi_steady(&hc, in, &a);
    /* governed engines: torque reaction of the power required, as in the trim */
    a.M[AX_Z] += (a.P_rotor + a.P_tr + a.P_acc) / hc.omega - a.Q_eng;
    for (i = 0; i < AX_N; i++) {
        F[i] = a.F[i];
        M[i] = a.M[i];
    }
    if (power != NULL) {
        *power = a.P_rotor + a.P_tr + a.P_acc;
    }
}

void heli_update_outputs(heli_t *h, const heli_in_t *in)
{
    double c[AX_N][AX_N];
    aero_t a;
    double vb[AX_N];
    int i;
    mean_wind(in, h->wind);
    for (i = 0; i < AX_N; i++) {
        h->wind[i] += h->gust[i];
    }
    dcm(h, c);
    to_ned(c, h->vel, h->vel_ned);
    evaluate(h, in, &a, true);
    h->thrust = a.T;
    h->tr_thrust = a.Ttr;
    h->power_req = a.P_rotor + a.P_tr + a.P_acc;
    h->power_tr = a.P_tr;
    h->coll_deg = a.coll * HELI_COLL_MAX_DEG;
    h->lon_deg = a.lon * HELI_LON_MAX_DEG;
    h->lat_deg = a.lat * HELI_LAT_MAX_DEG;
    h->tr_deg = a.tr_deg;
    h->coning = a.beta0;
    h->cts = a.cts;
    h->stall = a.stall;
    h->tr_sat = a.tr_sat;
    h->ground_force = a.ground_N;
    h->wow = a.ground_N > HELI_WOW_N;
    for (i = 0; i < AX_N; i++) {
        double gb = mass_of(in) * PHYS_G0 * c[i][AX_Z];
        h->acc[i] = (a.F[i] - gb) / mass_of(in);
    }
    to_body(c, h->wind, vb);
    h->tas = sqrt((h->vel[AX_X] - vb[AX_X]) * (h->vel[AX_X] - vb[AX_X]) +
                  (h->vel[AX_Y] - vb[AX_Y]) * (h->vel[AX_Y] - vb[AX_Y]) +
                  (h->vel[AX_Z] - vb[AX_Z]) * (h->vel[AX_Z] - vb[AX_Z]));
}

void heli_reset(heli_t *h, heli_reset_t mode)
{
    heli_start_t s;
    memset(&s, 0, sizeof(s));
    if (mode == HELI_RESET_HOVER) {
        s.height = HELI_HOVER_HEIGHT;
    } else if (mode == HELI_RESET_CRUISE) {
        s.height = HELI_CRUISE_HEIGHT;
        s.speed = HELI_CRUISE_SPEED;
    }
    (void)heli_start(h, &s, NULL);
}

bool heli_start(heli_t *h, const heli_start_t *s, const heli_in_t *env)
{
    heli_in_t in;
    double vned[AX_N] = { 0.0, 0.0, 0.0 };
    double psi = fmod(s->hdg_deg * PHYS_D2R, PHYS_TWO_PI);
    bool ok = true;
    int i;
    memset(h, 0, sizeof(*h));
    h->tr_spd = 1.0;
    if (env != NULL) {
        in = *env;
    } else {
        memset(&in, 0, sizeof(in));
    }
    h->rng = HELI_RNG_SEED;
    h->hyd[0] = h->hyd[1] = 0.0;
    for (i = 0; i < HELI_ENGINES; i++) {
        h->eng[i].tot = temp_amb(PHYS_T0_C, &in);
    }
    h->psi = (psi < 0.0) ? psi + PHYS_TWO_PI : psi;
    h->pos[AX_X] = s->n;
    h->pos[AX_Y] = s->e;
    mean_wind(&in, h->wind);
    if (!(s->height > 0.0)) {
        h->pos[AX_Z] = -(HELI_SKID_Z - mass_of(&in) * PHYS_G0 / (HELI_SKID_POINTS * HELI_SKID_K));
        if (in.terrain != NULL) {
            /* on terrain: attitude along the slope, skids at their static sink below the ground */
            double c[AX_N][AX_N], hn, he, sum = 0.0;
            (void)terrain_sample(in.terrain, s->n, s->e, &hn, &he);
            h->theta = atan(hn * cos(h->psi) + he * sin(h->psi));
            h->phi = -atan(-hn * sin(h->psi) + he * cos(h->psi));
            dcm(h, c);
            for (i = 0; i < HELI_SKID_POINTS; i++) {
                double pn[AX_N];
                to_ned(c, k_skid[i], pn);
                sum += pn[AX_Z] + terrain_height(in.terrain, s->n + pn[AX_X], s->e + pn[AX_Y]);
            }
            h->pos[AX_Z] = mass_of(&in) * PHYS_G0 / (HELI_SKID_POINTS * HELI_SKID_K) -
                           (1.0 / HELI_SKID_POINTS) * sum; /* static sink below the mean ground height */
        }
        heli_encode_swash(HELI_GROUND_COLL, 0.0, 0.0, HELI_GROUND_PED, h->act);
        if (s->rotor) {
            /* ground run: flat pitch, rotor governed, engines carrying the rotor */
            h->omega = HELI_OMEGA0;
            h->hyd[0] = h->hyd[1] = HELI_HYD_NOMINAL;
            {
                aero_t a;
                evaluate(h, &in, &a, true);
                h->vi = a.vi_target;
            }
            engines_share_power(h, &in);
        }
    } else {
        double c = cos(h->psi), sn = sin(h->psi);
        h->omega = HELI_OMEGA0;
        h->hyd[0] = h->hyd[1] = HELI_HYD_NOMINAL;
        h->pos[AX_Z] = -s->height;
        if (in.terrain != NULL) {
            h->pos[AX_Z] -= terrain_height(in.terrain, s->n, s->e); /* height above the ground there */
        }
        /* above 10 m/s the speed is airspeed along the heading, so the ground velocity carries the
           wind; up to 10 m/s it is ground speed, as the flight control system holds it there */
        vned[AX_X] = s->speed * c + ((s->speed > HELI_START_GS_MAX) ? h->wind[AX_X] : 0.0);
        vned[AX_Y] = s->speed * sn + ((s->speed > HELI_START_GS_MAX) ? h->wind[AX_Y] : 0.0);
        vned[AX_Z] = -s->vs;
        h->vi = HELI_VI_START;
        ok = trim(h, &in, vned, false);
    }
    heli_update_outputs(h, &in);
    return ok;
}

bool heli_retrim(heli_t *h, const heli_in_t *in, double speed, double vs)
{
    double vned[AX_N];
    bool ok;
    vned[AX_X] = speed * cos(h->psi);
    vned[AX_Y] = speed * sin(h->psi);
    vned[AX_Z] = -vs;
    mean_wind(in, h->wind);
    ok = trim(h, in, vned, true);
    heli_update_outputs(h, in);
    return ok;
}

/** Engines: light-off, gas generator, temperature, power. */
static void engines_step(heli_t *h, const heli_in_t *in, double dt)
{
    int i;
    for (i = 0; i < HELI_ENGINES; i++) {
        heli_engine_t *e = &h->eng[i];
        double wf = in->fuel_valve[i] ? clampd(in->wf[i], 0.0, 1.0) : 0.0;
        double sq = sqrt(atm_theta(in));
        double wfc = wf / atm_dsq(in); /* corrected fuel flow: the same corrected N1 and TOT as at sea level */
        double n1ss, tau, totss;
        if (!e->lit && in->fuel_valve[i] && in->ignition[i] && (wf > HELI_ENG_LIGHT_WF) &&
            (e->n1 > HELI_ENG_LIGHT_N1) &&
            !in->flameout[i]) {
            e->lit = true;
        }
        if (e->lit && (!in->fuel_valve[i] || (wf < HELI_ENG_FLAMEOUT_WF) || in->flameout[i])) {
            e->lit = false;
        }
        n1ss = e->lit ? sq * n1_ss_from_wf(wfc) : 0.0;
        if (in->starter[i]) {
            n1ss = e->lit ? n1ss + HELI_STARTER_N1_ADD
                          : ((n1ss > HELI_STARTER_N1) ? n1ss : HELI_STARTER_N1);
        }
        if (in->hungstart[i] && e->lit && (e->n1 < HELI_N1_IDLE) && (n1ss > HELI_HUNG_N1)) {
            n1ss = HELI_HUNG_N1;
        }
        n1ss = clampd(n1ss, 0.0, HELI_N1_MAX);
        if (n1ss > e->n1) {
            tau = e->lit ? HELI_N1_TAU_UP_LIT : HELI_N1_TAU_UP_UNLIT;
        } else {
            tau = e->lit ? HELI_N1_TAU_DN_LIT : HELI_N1_TAU_DN_UNLIT;
        }
        e->n1 += (n1ss - e->n1) * dt / tau;
        if (e->lit) {
            totss = tot_corrected(wfc, e->n1 / sq);
            if (in->hotstart[i] && (e->n1 < HELI_N1_IDLE)) {
                totss += HELI_TOT_HOTSTART;
            }
            e->tot += (temp_amb(totss, in) - e->tot) * dt / HELI_TOT_TAU_LIT;
        } else {
            e->tot += (temp_amb(PHYS_T0_C, in) - e->tot) * dt / HELI_TOT_TAU_COOL;
        }
        e->power = e->lit ? eng_power_amb(e->n1, in) : 0.0;
        {
            double om_min = HELI_OMEGA_ENG_MIN_FRAC * HELI_OMEGA0;
            double om_e = (h->omega > om_min) ? h->omega : om_min;
            e->torque = in->drive_lost[i] ? 0.0 : PHYS_PERCENT * (e->power / om_e) / (HELI_P_TQ100 / HELI_OMEGA0);
        }
        e->oil = HELI_OIL_P100 * e->n1 / PHYS_PERCENT;
    }
}

/** Hydraulic systems and servo actuators. */
static void actuators_step(heli_t *h, const heli_in_t *in, double dt)
{
    double nr = heli_nr(h);
    double pump = HELI_HYD_NOMINAL * clampd((nr - HELI_PUMP_NR0) / HELI_PUMP_NR_SPAN, 0.0, 1.0);
    double tgt[HELI_HYD_SYSTEMS];
    double factor;
    int i;
    tgt[0] = pump;
    tgt[1] = pump;
    if (in->aux_pump && (tgt[0] < HELI_AUX_PUMP_BAR)) {
        tgt[0] = HELI_AUX_PUMP_BAR;
    }
    for (i = 0; i < HELI_HYD_SYSTEMS; i++) {
        if (in->hyd_fail[i]) {
            tgt[i] = 0.0;
        }
        h->hyd[i] += (tgt[i] - h->hyd[i]) * dt / HELI_HYD_TAU;
    }
    if (in->act_external) {
        return; /* rams moved by sim/actuator.c */
    }
    factor = ((h->hyd[0] > HELI_HYD_MIN_BAR) ? HELI_HYD_SHARE : 0.0) +
             ((h->hyd[1] > HELI_HYD_MIN_BAR) ? HELI_HYD_SHARE : 0.0);
    if (factor > 0.0 && factor < 1.0) {
        factor = HELI_ACT_RATE_ONE_SYS;
    }
    for (i = 0; i < HELI_ACTS; i++) {
        double rate = HELI_ACT_RATE * factor;
        double d;
        if (in->act_fault[i] == HELI_ACTF_JAM) {
            rate = 0.0;
        } else if (in->act_fault[i] == HELI_ACTF_SLOW) {
            rate = (rate > HELI_ACT_SLOW_RATE) ? HELI_ACT_SLOW_RATE : rate;
        }
        if (in->act_driven) {
            double lim = rate * dt;
            d = (clampd(in->act_cmd[i], -1.0, 1.0) - h->act[i]) * dt / HELI_ACT_TAU;
            h->act[i] += clampd(d, -lim, lim);
        }
    }
}

/** Mark a crash and freeze the model. */
static void crash(heli_t *h, const char *why)
{
    if (!h->crashed) {
        h->crashed = true;
        snprintf(h->crash_reason, sizeof(h->crash_reason), "%s", why);
    }
}

/**
 * heli_crash shall crash the model as a ground impact does (frozen, crashed, the reason kept), for a crash
 * found outside the model such as an obstacle hit. (TE-OBS-L62)
 */
void heli_crash(heli_t *h, const char *why)
{
    crash(h, why);
}

void heli_step(heli_t *h, const heli_in_t *in, double dt)
{
    aero_t a;
    double c[AX_N][AX_N];
    bool was_wow = h->wow;
    int i;

    if (h->crashed) {
        return;
    }
    h->t += dt;

    /* Wind and turbulence (first-order Gauss-Markov). */
    {
        double sigma = HELI_TURB_SIGMA * clampd(in->turbulence, 0.0, 1.0);
        for (i = 0; i < AX_N; i++) {
            double tau = (i == AX_Z) ? HELI_TURB_TAU_V : HELI_TURB_TAU_H;
            double s = (i == AX_Z) ? HELI_TURB_V_RATIO * sigma : sigma;
            double ph = exp(-dt / tau);
            h->gust[i] = h->gust[i] * ph + s * sqrt(1.0 - ph * ph) * gauss(&h->rng);
        }
        mean_wind(in, h->wind);
        for (i = 0; i < AX_N; i++) {
            h->wind[i] += h->gust[i];
        }
    }

    actuators_step(h, in, dt);
    engines_step(h, in, dt);
    evaluate(h, in, &a, true);
    if (in->terrain != NULL) {
        memcpy(h->skid_anchor, a.anchor, sizeof(h->skid_anchor));
        memcpy(h->skid_stuck, a.stuck, sizeof(h->skid_stuck));
    }

    /* Inflow and flapping lags. */
    {
        double om = (h->omega > HELI_OMEGA_MIN_AERO) ? h->omega : HELI_OMEGA_MIN_AERO;
        double tau_f = clampd(HELI_FLAP_K / (HELI_LOCK * om), HELI_TAU_FLAP_MIN, HELI_TAU_FLAP_MAX);
        h->vi += (a.vi_target - h->vi) * dt / HELI_TAU_INFLOW;
        h->beta_f += (a.beta_f_ss - h->beta_f) * dt / tau_f;
        h->beta_r += (a.beta_r_ss - h->beta_r) * dt / tau_f;
    }

    /* Rotor speed. */
    {
        double om = (h->omega > 1.0) ? h->omega : 1.0;
        double q_load = (a.P_rotor + a.P_tr + a.P_acc) / om;
        double q_fric = HELI_Q_FRIC0 + HELI_Q_FRIC_K * h->omega + in->rotor_brake_nm; /* brake: Coulomb friction */
        double dom;
        if (h->omega < HELI_OMEGA_STOP && a.Q_eng < q_fric) {
            q_load = 0.0;
            q_fric = 0.0;
            h->omega = 0.0;
        }
        dom = (a.Q_eng - q_load - q_fric) / HELI_I_ROTOR;
        h->omega += dom * dt;
        if (h->omega < 0.0) {
            h->omega = 0.0;
        }
    }

    /* Tail rotor speed: geared to the main rotor, or running down behind a failed drive. */
    if (in->tr_drive_fail) {
        h->tr_spd -= h->tr_spd * dt / HELI_TR_RUNDOWN_S;
    } else {
        h->tr_spd = 1.0;
    }

    /* Rigid body (semi-implicit Euler). */
    {
        double u = h->vel[AX_X], v = h->vel[AX_Y], w = h->vel[AX_Z];
        double p = h->p, q = h->q, r = h->r;
        double sf, cf, tt, ct;
        h->vel[AX_X] += (a.F[AX_X] / mass_of(in) - q * w + r * v) * dt;
        h->vel[AX_Y] += (a.F[AX_Y] / mass_of(in) - r * u + p * w) * dt;
        h->vel[AX_Z] += (a.F[AX_Z] / mass_of(in) - p * v + q * u) * dt;
        h->p += ((a.M[AX_X] - (HELI_IZZ - HELI_IYY) * q * r) / HELI_IXX) * dt;
        h->q += ((a.M[AX_Y] - (HELI_IXX - HELI_IZZ) * p * r) / HELI_IYY) * dt;
        h->r += ((a.M[AX_Z] - (HELI_IYY - HELI_IXX) * p * q) / HELI_IZZ) * dt;
        p = h->p;
        q = h->q;
        r = h->r;
        sf = sin(h->phi);
        cf = cos(h->phi);
        ct = cos(h->theta);
        if (fabs(ct) < HELI_COS_THETA_MIN) {
            ct = (ct < 0.0) ? -HELI_COS_THETA_MIN : HELI_COS_THETA_MIN;
        }
        tt = sin(h->theta) / ct;
        h->phi += (p + (q * sf + r * cf) * tt) * dt;
        h->theta += (q * cf - r * sf) * dt;
        h->psi += ((q * sf + r * cf) / ct) * dt;
        h->phi = atan2(sin(h->phi), cos(h->phi));
        h->psi = fmod(h->psi, PHYS_TWO_PI);
        if (h->psi < 0.0) {
            h->psi += PHYS_TWO_PI;
        }
        dcm(h, c);
        to_ned(c, h->vel, h->vel_ned);
        for (i = 0; i < AX_N; i++) {
            h->pos[i] += h->vel_ned[i] * dt;
        }
    }

    /* Outputs. */
    h->thrust = a.T;
    h->tr_thrust = a.Ttr;
    h->power_req = a.P_rotor + a.P_tr + a.P_acc;
    h->coll_deg = a.coll * HELI_COLL_MAX_DEG;
    h->lon_deg = a.lon * HELI_LON_MAX_DEG;
    h->lat_deg = a.lat * HELI_LAT_MAX_DEG;
    h->tr_deg = a.tr_deg;
    h->coning = a.beta0;
    h->cts = a.cts;
    h->stall = a.stall;
    h->tr_sat = a.tr_sat;
    h->ground_force = a.ground_N;
    h->wow = a.ground_N > HELI_WOW_N;
    dcm(h, c);
    for (i = 0; i < AX_N; i++) {
        h->acc[i] = (a.F[i] - mass_of(in) * PHYS_G0 * c[i][AX_Z]) / mass_of(in);
    }
    {
        double vb[AX_N];
        to_body(c, h->wind, vb);
        h->tas = sqrt((h->vel[AX_X] - vb[AX_X]) * (h->vel[AX_X] - vb[AX_X]) +
                      (h->vel[AX_Y] - vb[AX_Y]) * (h->vel[AX_Y] - vb[AX_Y]) +
                      (h->vel[AX_Z] - vb[AX_Z]) * (h->vel[AX_Z] - vb[AX_Z]));
    }

    /* Crash conditions. */
    {
        char why[HELI_CRASH_TEXT];
        double gs = sqrt(h->vel_ned[AX_X] * h->vel_ned[AX_X] + h->vel_ned[AX_Y] * h->vel_ned[AX_Y]);
        double nz = -h->acc[AX_Z] / PHYS_G0;
        if (h->wow && !was_wow) {
            if (h->vel_ned[AX_Z] > HELI_CRASH_VZ) {
                snprintf(why, sizeof(why), "Hard landing (%.1f m/s)", h->vel_ned[AX_Z]);
                crash(h, why);
            } else if (gs > HELI_CRASH_GS) {
                snprintf(why, sizeof(why), "Touchdown too fast (%.0f m/s)", gs);
                crash(h, why);
            } else if (fabs(h->phi) > HELI_CRASH_ATT_DEG * PHYS_D2R ||
                       fabs(h->theta) > HELI_CRASH_ATT_DEG * PHYS_D2R) {
                crash(h, "Touchdown attitude");
            }
        }
        if (h->wow && fabs(h->phi) > HELI_ROLLOVER_DEG * PHYS_D2R) {
            crash(h, "Dynamic rollover");
        }
        if (a.hard_contact) {
            crash(h, "Fuselage or tail strike");
        }
        if (in->terrain == NULL) {
            /* tip height: the hub (HELI_HUB_Z < 0 is above the reference point) less R sin(tilt) */
            if (heli_height(h) - HELI_HUB_Z - HELI_R_MR * sin(fmax(fabs(h->phi), fabs(h->theta))) <
                    HELI_ROTOR_CLEAR &&
                heli_nr(h) > HELI_CRASH_NR_MIN) {
                crash(h, "Main rotor strike");
            }
            if (h->pos[AX_Z] > HELI_CRASH_SINK) {
                crash(h, "Ground impact");
            }
        } else {
            /* on terrain: clearance of points round the disc edge above the ground under each */
            for (i = 0; i < TERRAIN_ROTOR_CHECK_POINTS && heli_nr(h) > HELI_CRASH_NR_MIN; i++) {
                double pb[AX_N], pn[AX_N];
                double az = PHYS_TWO_PI * i / TERRAIN_ROTOR_CHECK_POINTS;
                pb[AX_X] = HELI_R_MR * cos(az);
                pb[AX_Y] = HELI_R_MR * sin(az);
                pb[AX_Z] = HELI_HUB_Z;
                to_ned(c, pb, pn);
                if (-(h->pos[AX_Z] + pn[AX_Z]) -
                        ground_at(in, h->pos[AX_X] + pn[AX_X], h->pos[AX_Y] + pn[AX_Y]) < HELI_ROTOR_CLEAR) {
                    crash(h, "Main rotor strike");
                }
            }
            if (h->pos[AX_Z] + ground_at(in, h->pos[AX_X], h->pos[AX_Y]) > HELI_CRASH_SINK) {
                crash(h, "Ground impact");
            }
        }
        if (h->tas > HELI_VMAX_STRUCT) {
            crash(h, "Structural overspeed");
        }
        if (!h->wow && (nz > HELI_NZ_MAX || nz < HELI_NZ_MIN)) {
            crash(h, "Overstress");
        }
        if (heli_nr(h) > HELI_NR_OVERSPEED) {
            crash(h, "Rotor overspeed");
        }
    }
}
