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

#define PI 3.14159265358979323846
#define D2R (PI / 180.0)
#define R2D (180.0 / PI)
#define RHO 1.225
#define G 9.80665

/* Airframe */
#define MASS 2700.0
#define IXX 1800.0
#define IYY 7000.0
#define IZZ 6000.0
/* Main rotor */
#define R_MR 5.1
#define A_MR (PI * R_MR * R_MR)
#define SIGMA 0.075
#define A_LIFT 5.7
#define CD0 0.011
#define OMEGA0 41.5
#define LOCK 8.0
#define K_HUB 140000.0
#define HUB_Z (-1.5)
#define KAPPA 1.15
#define COLL_MAX_DEG 18.0
#define LON_MAX_DEG 10.0
#define LAT_MAX_DEG 7.0
#define I_ROTOR 2000.0
#define TAU_INFLOW 0.1
/* Tail rotor (ducted) */
#define L_TR 6.0
#define Z_TR (-1.0)
#define K_TR 250.0
#define KV_TR 120.0
#define A_TR 0.8
#define TR_PITCH0 7.0
#define TR_PITCH_RANGE 18.0
/* Fuselage and surfaces */
#define FX_AREA 1.4
#define FY_AREA 8.0
#define FZ_AREA 10.0
#define S_HS 1.5
#define L_HS 5.5
#define S_VF 1.2
#define L_VF 6.0
#define A_SURF 3.5
/* Engines */
#define P_ENG_REF 500000.0
#define P_MCP 450000.0
#define P_ACC 15000.0
/* Actuators and hydraulics */
#define ACT_RATE 2.0
#define ACT_TAU 0.025
#define HYD_NOMINAL 207.0
/* Skids */
#define SKID_K 100000.0
#define SKID_C 8000.0
#define SKID_MU 0.6
#define SKID_CT 20000.0
#define SKID_Z 1.6
#define SKID_KT TERRAIN_SKID_KT /* on terrain (terrain_params.h) */

/** Skid contact points, body axes. */
static const double k_skid[4][3] = {
    { 1.4, -1.1, SKID_Z }, { 1.4, 1.1, SKID_Z }, { -1.6, -1.1, SKID_Z }, { -1.6, 1.1, SKID_Z }
};
/** Points that must never touch the ground: tail stinger, nose. */
static const double k_hard[2][3] = { { -7.0, 0.0, 0.7 }, { 2.4, 0.0, 1.2 } };

/** Forces and moments of one evaluation. */
typedef struct {
    double F[3], M[3];         /**< Body force and moment. */
    double T, Ttr;             /**< Thrusts. */
    double P_rotor, P_tr, P_acc; /**< Powers. */
    double beta_f_ss, beta_r_ss; /**< Steady disc tilts. */
    double beta0;              /**< Coning angle. */
    double vi_target;          /**< Quasi-steady induced velocity. */
    double ground_N;           /**< Skid normal force. */
    bool hard_contact;         /**< Stinger or nose touches. */
    double coll, lon, lat;     /**< Decoded swashplate. */
    double tr_deg;             /**< Tail rotor pitch. */
    double Fr[3];              /**< Rotor force. */
    double Q_eng;              /**< Engine torque on the rotor shaft. */
    double anchor[4][3];       /**< On terrain: skid friction anchors for the next step. */
    bool stuck[4];             /**< On terrain: skid in contact (anchor valid). */
} aero_t;

static double clampd(double v, double lo, double hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

/** Aircraft mass of the inputs (fuel burned), kg. */
static double mass_of(const heli_in_t *in)
{
    return ((in != NULL) && (in->mass > 0.0)) ? in->mass : MASS;
}

/** Uniform random in [0, 1). */
static double rnd(uint32_t *s)
{
    uint32_t x = *s;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *s = x;
    return (double)(x >> 8) / 16777216.0;
}

/** Standard normal random number. */
static double gauss(uint32_t *s)
{
    double u1 = rnd(s) + 1e-12;
    double u2 = rnd(s);
    return sqrt(-2.0 * log(u1)) * cos(2.0 * PI * u2);
}

/** NED to body direction cosine matrix. */
static void dcm(const heli_t *h, double c[3][3])
{
    double cf = cos(h->phi), sf = sin(h->phi);
    double ct = cos(h->theta), st = sin(h->theta);
    double cp = cos(h->psi), sp = sin(h->psi);
    c[0][0] = ct * cp;                   c[0][1] = ct * sp;                   c[0][2] = -st;
    c[1][0] = sf * st * cp - cf * sp;    c[1][1] = sf * st * sp + cf * cp;    c[1][2] = sf * ct;
    c[2][0] = cf * st * cp + sf * sp;    c[2][1] = cf * st * sp - sf * cp;    c[2][2] = cf * ct;
}

static void to_body(double c[3][3], const double n[3], double b[3])
{
    int i;
    for (i = 0; i < 3; i++) {
        b[i] = c[i][0] * n[0] + c[i][1] * n[1] + c[i][2] * n[2];
    }
}

static void to_ned(double c[3][3], const double b[3], double n[3])
{
    int i;
    for (i = 0; i < 3; i++) {
        n[i] = c[0][i] * b[0] + c[1][i] * b[1] + c[2][i] * b[2];
    }
}

static void cross(const double a[3], const double b[3], double o[3])
{
    o[0] = a[1] * b[2] - a[2] * b[1];
    o[1] = a[2] * b[0] - a[0] * b[2];
    o[2] = a[0] * b[1] - a[1] * b[0];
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
static void contact_terrain(const heli_t *h, const heli_in_t *in, double c[3][3], aero_t *a)
{
    double om_b[3] = { h->p, h->q, h->r };
    int i, j;
    for (i = 0; i < 4; i++) {
        double pn[3], P[3], wr[3], vb[3], vn[3], gn[3], fn[3], fb[3], m[3], vt[3], d[3], ft[3];
        double hn, he, gh, norm, depth, vin, dn, N, fm;
        to_ned(c, k_skid[i], pn);
        for (j = 0; j < 3; j++) {
            P[j] = h->pos[j] + pn[j];
        }
        gh = terrain_sample(in->terrain, P[0], P[1], &hn, &he);
        norm = sqrt(hn * hn + he * he + 1.0);
        gn[0] = hn / norm; /* downward unit normal of the surface z + h(n, e) = 0 */
        gn[1] = he / norm;
        gn[2] = 1.0 / norm;
        depth = (P[2] + gh) / norm;
        a->stuck[i] = false;
        if (depth <= 0.0) {
            continue;
        }
        cross(om_b, k_skid[i], wr);
        for (j = 0; j < 3; j++) {
            vb[j] = h->vel[j] + wr[j];
        }
        to_ned(c, vb, vn);
        vin = vn[0] * gn[0] + vn[1] * gn[1] + vn[2] * gn[2];
        N = SKID_K * depth + SKID_C * vin;
        if (N < 0.0) {
            N = 0.0;
        }
        /* tangential: spring to the anchor plus damping, limited to mu N */
        if (h->skid_stuck[i]) {
            memcpy(a->anchor[i], h->skid_anchor[i], sizeof(P));
        } else {
            memcpy(a->anchor[i], P, sizeof(P)); /* touchdown: stick where it touched */
        }
        for (j = 0; j < 3; j++) {
            d[j] = P[j] - a->anchor[i][j];
        }
        dn = d[0] * gn[0] + d[1] * gn[1] + d[2] * gn[2];
        for (j = 0; j < 3; j++) {
            vt[j] = vn[j] - vin * gn[j];
            ft[j] = -SKID_KT * (d[j] - dn * gn[j]) - SKID_CT * vt[j];
        }
        fm = sqrt(ft[0] * ft[0] + ft[1] * ft[1] + ft[2] * ft[2]);
        if (fm > SKID_MU * N) {
            double s = (fm > 1e-9) ? SKID_MU * N / fm : 0.0;
            for (j = 0; j < 3; j++) {
                ft[j] *= s;
                /* slipping: the anchor follows so the spring carries the limited force */
                a->anchor[i][j] = P[j] + ft[j] / SKID_KT;
            }
        }
        a->stuck[i] = true;
        for (j = 0; j < 3; j++) {
            fn[j] = -N * gn[j] + ft[j];
        }
        to_body(c, fn, fb);
        cross(k_skid[i], fb, m);
        for (j = 0; j < 3; j++) {
            a->F[j] += fb[j];
            a->M[j] += m[j];
        }
        a->ground_N += N;
    }
    for (i = 0; i < 2; i++) {
        double pn[3];
        to_ned(c, k_hard[i], pn);
        if (h->pos[2] + pn[2] + ground_at(in, h->pos[0] + pn[0], h->pos[1] + pn[1]) > 0.0) {
            a->hard_contact = true;
        }
    }
}

void heli_decode_swash(const double act[HELI_ACTS], double *coll, double *lon, double *lat)
{
    double z0 = 0.5 * (act[1] + act[2]);
    *coll = clampd((z0 / 0.6 + 1.0) * 0.5, 0.0, 1.0);
    *lon = clampd((z0 - act[0]) / 0.4, -1.0, 1.0);
    *lat = clampd((act[1] - act[2]) / 0.8, -1.0, 1.0);
}

static void encode_swash(double coll, double lon, double lat, double ped, double act[HELI_ACTS])
{
    double z0 = 0.6 * (2.0 * coll - 1.0);
    act[0] = clampd(z0 - 0.4 * lon, -1.0, 1.0);
    act[1] = clampd(z0 + 0.4 * lat, -1.0, 1.0);
    act[2] = clampd(z0 - 0.4 * lat, -1.0, 1.0);
    act[3] = clampd(ped, -1.0, 1.0);
}

double heli_nr(const heli_t *h)
{
    return 100.0 * h->omega / OMEGA0;
}

double heli_height(const heli_t *h)
{
    return -h->pos[2];
}

/** Engine power from gas-generator speed, W. */
static double eng_power(double n1)
{
    double x = clampd((n1 - 62.0) / 38.0, 0.0, 1.4);
    return P_ENG_REF * pow(x, 1.8);
}

/** Steady-state N1 for a fuel demand. */
static double n1_ss_from_wf(double wf)
{
    return 33.0 + 81.0 * wf;
}


/** Inverse of eng_power. */
static double n1_for_power(double p)
{
    double x = pow(clampd(p / P_ENG_REF, 0.0, 1.8), 1.0 / 1.8);
    return 62.0 + 38.0 * x;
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
    return clampd((n1 / sq - 33.0) / 81.0 * atm_dsq(in), 0.0, 1.0);
}

/** Engine power in the ambient air: the gas generator runs at corrected speed N1 / sqrt(theta)
    and delivers delta x sqrt(theta) times the sea-level power of that corrected speed, so a hot
    or high day gives less power at the same N1. */
static double eng_power_amb(double n1, const heli_in_t *in)
{
    double th = atm_theta(in);
    return eng_power(n1 / sqrt(th)) * atm_delta(in) * sqrt(th);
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
    return (t_isa + 273.15) * atm_theta(in) - 273.15;
}

/** Mean wind plus the extra wind (no turbulence), NED. */
static void mean_wind(const heli_in_t *in, double w[3])
{
    double from = in->wind_from_deg * D2R;
    w[0] = -in->wind_speed * cos(from) + in->wind_extra[0];
    w[1] = -in->wind_speed * sin(from) + in->wind_extra[1];
    w[2] = in->wind_extra[2];
}

/** Axial induced velocity from the empirical vortex-ring fit and windmill branch. */
static double axial_fit(double x)
{
    double r;
    if (x >= -2.0) {
        /* Johnson's fit, divided by its hover value so that it joins momentum theory at x = 0
           (the induced-power factor is applied separately). */
        r = (1.15 - 1.125 * x - 1.372 * x * x - 1.718 * x * x * x - 0.655 * x * x * x * x) / 1.15;
    } else {
        r = -x / 2.0 - sqrt(x * x / 4.0 - 1.0);
    }
    return r;
}

/** Forces, moments and powers for the present state. */
static void evaluate(const heli_t *h, const heli_in_t *in, aero_t *a, bool ground)
{
    double c[3][3];
    double wb[3], va[3], vh[3];
    double VT, mux, muy, mu2, Vc, lam, CT, T;
    double theta0, B1, A1;
    double nrr = h->omega / OMEGA0;
    double om = (h->omega > 5.0) ? h->omega : 5.0;
    double rho = RHO * atm_sigma(in);
    int i;

    memset(a, 0, sizeof(*a));
    dcm(h, c);
    to_body(c, h->wind, wb);
    for (i = 0; i < 3; i++) {
        va[i] = h->vel[i] - wb[i];
    }
    vh[0] = va[0] + h->q * HUB_Z;
    vh[1] = va[1] - h->p * HUB_Z;
    vh[2] = va[2];

    heli_decode_swash(h->act, &a->coll, &a->lon, &a->lat);
    theta0 = a->coll * COLL_MAX_DEG * D2R;
    B1 = a->lon * LON_MAX_DEG * D2R;
    A1 = a->lat * LAT_MAX_DEG * D2R;

    /* Main rotor thrust (blade element) */
    VT = h->omega * R_MR;
    if (VT < 1.0) {
        VT = 1.0;
    }
    mux = vh[0] / VT;
    muy = vh[1] / VT;
    mu2 = mux * mux + muy * muy;
    Vc = -vh[2];
    lam = (h->vi + Vc) / VT;
    CT = 0.5 * SIGMA * A_LIFT * (theta0 * (1.0 / 3.0 + 0.5 * mu2) - 0.5 * lam);
    CT = clampd(CT, -0.004, 0.02);
    T = CT * rho * A_MR * VT * VT;
    a->T = T;

    /* Induced velocity target: Glauert momentum theory, vortex-ring fit, ground effect */
    {
        double vh0 = sqrt(fabs(T) / (2.0 * rho * A_MR));
        double Vhor = sqrt(vh[0] * vh[0] + vh[1] * vh[1]);
        double v = (h->vi > 0.1) ? h->vi : 0.1;
        double hub_h = heli_height(h) + 1.5;
        int k;
        if (in->terrain != NULL) {
            hub_h -= terrain_height(in->terrain, h->pos[0], h->pos[1]); /* above the ground below */
        }
        if (vh0 < 0.05) {
            v = 0.0;
        } else {
            for (k = 0; k < 10; k++) {
                double s = Vc + v;
                double d = sqrt(Vhor * Vhor + s * s);
                double f, df;
                if (d < 0.05) {
                    d = 0.05;
                }
                f = v - vh0 * vh0 / d;
                df = 1.0 + vh0 * vh0 * s / (d * d * d);
                if (df < 0.2) {
                    df = 0.2;
                }
                v = clampd(v - 0.7 * f / df, 0.0, 4.0 * vh0 + 1.0);
            }
            if (Vc < 0.0) {
                double x = Vc / vh0;
                double w = clampd(1.0 - Vhor / vh0, 0.0, 1.0);
                v = w * vh0 * axial_fit(x) + (1.0 - w) * v;
            }
            if (hub_h < 4.0 * R_MR) {
                double zr = R_MR / (4.0 * ((hub_h > 0.6) ? hub_h : 0.6));
                double ratio = Vhor / ((v > 1.0) ? v : 1.0);
                double k_ige = zr * zr / (1.0 + ratio * ratio);
                v *= 1.0 - clampd(k_ige, 0.0, 0.5);
            }
            if (T < 0.0) {
                v = 0.0;
            }
        }
        a->vi_target = v;
    }

    /* Flapping: steady disc tilt relative to the shaft */
    {
        double blow = (8.0 / 3.0 * theta0 - 2.0 * lam) / (1.0 - 0.5 * mu2);
        a->beta_f_ss = clampd(B1 - mux * blow + (16.0 / LOCK) * h->q / om, -0.25, 0.25);
        a->beta_r_ss = clampd(A1 - muy * blow - (16.0 / LOCK) * h->p / om, -0.25, 0.25);
    }

    /* Coning (output only): each blade's flap equilibrium of lift, centrifugal and hub-spring
       moments, beta0 = Lock / (8 nu^2) (theta0 (1 + mu^2) - 4/3 lambda). The flap frequency ratio
       nu^2 = 1 + K_beta / (I_b Omega^2) uses the per-blade share of the hub stiffness,
       K_beta = 2 K_HUB / N_BLADES, and the blade inertia given by the Lock number. Faded out at
       low rotor speed, where it is not defined. */
    {
        double chord = SIGMA * PI * R_MR / HELI_N_BLADES;
        double ib = RHO * A_LIFT * chord * pow(R_MR, 4.0) / LOCK; /* rules: allow MAGIC -- Lock number definition, I_b = rho a c R^4 / Lock */
        double nu2 = 1.0 + (2.0 * K_HUB / HELI_N_BLADES) / (ib * OMEGA0 * OMEGA0); /* rules: allow MAGIC -- K_beta = 2 K_HUB / N (formula above) */
        double fade = clampd(nrr / HELI_CONING_NR_FADE, 0.0, 1.0);
        a->beta0 = clampd(LOCK / (8.0 * nu2) * (theta0 * (1.0 + mu2) - 4.0 / 3.0 * lam), /* rules: allow MAGIC -- coning equation (formula above) */
                          HELI_CONING_MIN_RAD,
                          HELI_CONING_MAX_RAD) *
                   fade * fade;
    }

    /* Rotor force and moments */
    {
        double n[3], rh[3] = { 0.0, 0.0, HUB_Z }, m[3];
        double kh = K_HUB * nrr * nrr;
        n[0] = sin(h->beta_f);
        n[1] = sin(h->beta_r);
        n[2] = -cos(h->beta_f) * cos(h->beta_r);
        for (i = 0; i < 3; i++) {
            a->Fr[i] = T * n[i];
            a->F[i] += a->Fr[i];
        }
        cross(rh, a->Fr, m);
        a->M[0] += m[0] + kh * h->beta_r;
        a->M[1] += m[1] - kh * h->beta_f;
        a->M[2] += m[2];
    }

    /* Rotor power */
    {
        double p_ind = (T > 0.0 && h->vi > 0.0) ? KAPPA * T * h->vi : T * h->vi;
        double p0 = SIGMA * CD0 / 8.0 * rho * A_MR * VT * VT * VT * (1.0 + 4.65 * mu2);
        double fv = a->Fr[0] * vh[0] + a->Fr[1] * vh[1] + a->Fr[2] * vh[2];
        if (h->omega < 1.0) {
            p0 = 0.0;
        }
        a->P_rotor = p_ind + p0 + fv;
    }

    /* Tail rotor */
    {
        double vty = va[1] - h->r * L_TR - h->p * Z_TR;
        double ttr;
        a->tr_deg = TR_PITCH0 - TR_PITCH_RANGE * h->act[3];
        ttr = (K_TR * nrr * nrr * a->tr_deg - KV_TR * vty * nrr) * atm_sigma(in);
        if (in->tr_drive_fail) {
            ttr = 0.0; /* the fan stops: no anti-torque thrust and no power */
        }
        a->Ttr = ttr;
        a->F[1] += ttr;
        a->M[0] += -Z_TR * ttr;
        a->M[2] += -L_TR * ttr;
        a->P_tr = in->tr_drive_fail
                      ? 0.0
                      : fabs(ttr) * sqrt(fabs(ttr) / (2.0 * rho * A_TR)) * 1.2 + 8000.0 * nrr * nrr * nrr;
    }
    a->P_acc = P_ACC * clampd(nrr, 0.0, 1.2);

    /* Engine torque (through the freewheel) and its reaction on the fuselage */
    {
        double qe = 0.0;
        double om_e = (h->omega > 0.35 * OMEGA0) ? h->omega : 0.35 * OMEGA0;
        for (i = 0; i < HELI_ENGINES; i++) {
            if (!in->drive_lost[i]) {
                qe += h->eng[i].power / om_e;
            }
        }
        a->Q_eng = qe;
        a->M[2] += qe - (a->P_tr + a->P_acc) / om;
    }

    /* Fuselage drag */
    a->F[0] += -0.5 * rho * FX_AREA * va[0] * fabs(va[0]);
    a->F[1] += -0.5 * rho * FY_AREA * va[1] * fabs(va[1]);
    a->F[2] += -0.5 * rho * FZ_AREA * va[2] * fabs(va[2]);

    /* Horizontal stabiliser and fin, faded in above 5 m/s */
    if (va[0] > 5.0) {
        double fade = clampd((va[0] - 5.0) / 10.0, 0.0, 1.0);
        double qd = 0.5 * rho * (va[0] * va[0] + va[1] * va[1] + va[2] * va[2]);
        double alpha = atan2(va[2] + h->q * L_HS, va[0]);
        double beta = atan2(va[1] - h->r * L_VF, va[0]);
        double lhs = qd * S_HS * A_SURF * clampd(alpha, -0.4, 0.4) * fade;
        double yvf = qd * S_VF * A_SURF * clampd(beta, -0.4, 0.4) * fade;
        a->F[2] += -lhs;
        a->M[1] += -lhs * L_HS;
        a->F[1] += -yvf;
        a->M[2] += yvf * L_VF;
    }

    /* Gravity */
    a->F[0] += mass_of(in) * G * c[0][2];
    a->F[1] += mass_of(in) * G * c[1][2];
    a->F[2] += mass_of(in) * G * c[2][2];

    /* Skids */
    if (ground && in->terrain != NULL) {
        contact_terrain(h, in, c, a);
    } else if (ground) {
        double om_b[3] = { h->p, h->q, h->r };
        for (i = 0; i < 4; i++) {
            double pn[3], pb[3], vb[3], vn[3], wr[3];
            double depth;
            to_ned(c, k_skid[i], pn);
            depth = h->pos[2] + pn[2];
            if (depth > 0.0) {
                double N, fn[3], fb[3], m[3], vt;
                cross(om_b, k_skid[i], wr);
                for (int j = 0; j < 3; j++) {
                    vb[j] = h->vel[j] + wr[j];
                }
                to_ned(c, vb, vn);
                N = SKID_K * depth + SKID_C * vn[2];
                if (N < 0.0) {
                    N = 0.0;
                }
                vt = sqrt(vn[0] * vn[0] + vn[1] * vn[1]);
                fn[0] = 0.0;
                fn[1] = 0.0;
                if (vt > 1e-6) {
                    double ft = SKID_CT * vt;
                    if (ft > SKID_MU * N) {
                        ft = SKID_MU * N;
                    }
                    fn[0] = -ft * vn[0] / vt;
                    fn[1] = -ft * vn[1] / vt;
                }
                fn[2] = -N;
                to_body(c, fn, fb);
                cross(k_skid[i], fb, m);
                for (int j = 0; j < 3; j++) {
                    a->F[j] += fb[j];
                    a->M[j] += m[j];
                }
                a->ground_N += N;
            }
            (void)pb;
        }
        for (i = 0; i < 2; i++) {
            double pn[3];
            to_ned(c, k_hard[i], pn);
            if (h->pos[2] + pn[2] > 0.0) {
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
    for (k = 0; k < 60; k++) {
        evaluate(h, in, a, false);
        h->vi += 0.5 * (a->vi_target - h->vi);
        h->beta_f = a->beta_f_ss;
        h->beta_r = a->beta_r_ss;
    }
    evaluate(h, in, a, false);
}

/** Trim residuals for controls x = coll, lon, lat, ped, theta, phi. */
static void trim_residual(heli_t *h, const heli_in_t *in, const double x[6], const double vned[3],
                          double res[6])
{
    aero_t a;
    double c[3][3];
    encode_swash(x[0], x[1], x[2], x[3], h->act);
    h->theta = x[4];
    h->phi = x[5];
    dcm(h, c);
    to_body(c, vned, h->vel);
    h->p = h->q = h->r = 0.0;
    quasi_steady(h, in, &a);
    {
        /* Rotor torque balance: engines deliver exactly the required power. */
        double need = a.P_rotor + a.P_tr + a.P_acc;
        double qe = need / h->omega;
        double qe_now = a.Q_eng;
        a.M[2] += qe - qe_now;
    }
    res[0] = a.F[0] / mass_of(in);
    res[1] = a.F[1] / mass_of(in);
    res[2] = a.F[2] / mass_of(in);
    res[3] = 10.0 * a.M[0] / IXX;
    res[4] = 10.0 * a.M[1] / IYY;
    res[5] = 10.0 * a.M[2] / IZZ;
}

/** Solve A x = b (6x6) by Gaussian elimination with partial pivoting. */
static int solve6(double A[6][6], double b[6], double x[6])
{
    int i, j, k;
    for (i = 0; i < 6; i++) {
        int piv = i;
        for (j = i + 1; j < 6; j++) {
            if (fabs(A[j][i]) > fabs(A[piv][i])) {
                piv = j;
            }
        }
        if (fabs(A[piv][i]) < 1e-12) {
            return -1;
        }
        if (piv != i) {
            for (k = 0; k < 6; k++) {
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
        for (j = i + 1; j < 6; j++) {
            double f = A[j][i] / A[i][i];
            for (k = i; k < 6; k++) {
                A[j][k] -= f * A[i][k];
            }
            b[j] -= f * b[i];
        }
    }
    for (i = 5; i >= 0; i--) {
        double s = b[i];
        for (k = i + 1; k < 6; k++) {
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
        e->tot = temp_amb(300.0 + 600.0 * heli_trim_wf(e->n1, in) / atm_dsq(in) *
                              sqrt(100.0 * sqrt(atm_theta(in)) / e->n1), in);
        e->oil = 4.5 * e->n1 / 100.0;
        e->torque = 100.0 * e->power / P_MCP;
    }
}

/** Trim the aircraft at the given NED velocity (heading held at h->psi, no rates). Returns
    true when every force and moment residual is small. */
static bool trim(heli_t *h, const heli_in_t *in, const double vned[3])
{
    double x[6] = { 0.52, 0.0, 0.0, 0.0, 0.0, 0.0 };
    double res[6];
    bool ok = true;
    int it, i, j;
    if (hypot(vned[0], vned[1]) > 10.0) {
        x[0] = 0.45;
        x[1] = 0.2;
        x[4] = -0.05;
    }
    for (it = 0; it < 40; it++) {
        double J[6][6], dx[6], r0[6];
        trim_residual(h, in, x, vned, r0);
        for (j = 0; j < 6; j++) {
            double xp[6];
            memcpy(xp, x, sizeof(xp));
            xp[j] += 1e-4;
            trim_residual(h, in, xp, vned, res);
            for (i = 0; i < 6; i++) {
                J[i][j] = (res[i] - r0[i]) / 1e-4;
            }
        }
        for (i = 0; i < 6; i++) {
            r0[i] = -r0[i];
        }
        if (solve6(J, r0, dx) != 0) {
            break;
        }
        for (j = 0; j < 6; j++) {
            x[j] += clampd(dx[j], -0.1, 0.1);
        }
        x[0] = clampd(x[0], 0.0, 1.0);
        x[1] = clampd(x[1], -1.0, 1.0);
        x[2] = clampd(x[2], -1.0, 1.0);
        x[3] = clampd(x[3], -1.0, 1.0);
    }
    trim_residual(h, in, x, vned, res);
    for (i = 0; i < 6; i++) {
        if (!(fabs(res[i]) < 0.05)) {
            ok = false;
        }
    }
    engines_share_power(h, in);
    return ok;
}

void heli_update_outputs(heli_t *h, const heli_in_t *in)
{
    double c[3][3];
    aero_t a;
    double vb[3];
    int i;
    mean_wind(in, h->wind);
    for (i = 0; i < 3; i++) {
        h->wind[i] += h->gust[i];
    }
    dcm(h, c);
    to_ned(c, h->vel, h->vel_ned);
    evaluate(h, in, &a, true);
    h->thrust = a.T;
    h->tr_thrust = a.Ttr;
    h->power_req = a.P_rotor + a.P_tr + a.P_acc;
    h->coll_deg = a.coll * COLL_MAX_DEG;
    h->lon_deg = a.lon * LON_MAX_DEG;
    h->lat_deg = a.lat * LAT_MAX_DEG;
    h->tr_deg = a.tr_deg;
    h->coning = a.beta0;
    h->ground_force = a.ground_N;
    h->wow = a.ground_N > 1000.0;
    for (i = 0; i < 3; i++) {
        double gb = mass_of(in) * G * c[i][2];
        h->acc[i] = (a.F[i] - gb) / mass_of(in);
    }
    to_body(c, h->wind, vb);
    h->tas = sqrt((h->vel[0] - vb[0]) * (h->vel[0] - vb[0]) + (h->vel[1] - vb[1]) * (h->vel[1] - vb[1]) +
                  (h->vel[2] - vb[2]) * (h->vel[2] - vb[2]));
}

void heli_reset(heli_t *h, heli_reset_t mode)
{
    heli_start_t s;
    memset(&s, 0, sizeof(s));
    if (mode == HELI_RESET_HOVER) {
        s.height = 30.0;
    } else if (mode == HELI_RESET_CRUISE) {
        s.height = 300.0;
        s.speed = 40.0;
    }
    (void)heli_start(h, &s, NULL);
}

bool heli_start(heli_t *h, const heli_start_t *s, const heli_in_t *env)
{
    heli_in_t in;
    double vned[3] = { 0.0, 0.0, 0.0 };
    double psi = fmod(s->hdg_deg * D2R, 2.0 * PI);
    bool ok = true;
    int i;
    memset(h, 0, sizeof(*h));
    if (env != NULL) {
        in = *env;
    } else {
        memset(&in, 0, sizeof(in));
    }
    h->rng = 0x2545F491u;
    h->hyd[0] = h->hyd[1] = 0.0;
    for (i = 0; i < HELI_ENGINES; i++) {
        h->eng[i].tot = temp_amb(15.0, &in);
    }
    h->psi = (psi < 0.0) ? psi + 2.0 * PI : psi;
    h->pos[0] = s->n;
    h->pos[1] = s->e;
    mean_wind(&in, h->wind);
    if (!(s->height > 0.0)) {
        h->pos[2] = -(SKID_Z - mass_of(&in) * G / (4.0 * SKID_K));
        if (in.terrain != NULL) {
            /* on terrain: attitude along the slope, skids at their static sink below the ground */
            double c[3][3], hn, he, sum = 0.0;
            (void)terrain_sample(in.terrain, s->n, s->e, &hn, &he);
            h->theta = atan(hn * cos(h->psi) + he * sin(h->psi));
            h->phi = -atan(-hn * sin(h->psi) + he * cos(h->psi));
            dcm(h, c);
            for (i = 0; i < 4; i++) {
                double pn[3];
                to_ned(c, k_skid[i], pn);
                sum += pn[2] + terrain_height(in.terrain, s->n + pn[0], s->e + pn[1]);
            }
            h->pos[2] = mass_of(&in) * G / (4.0 * SKID_K) - 0.25 * sum;
        }
        encode_swash(0.05, 0.0, 0.0, 0.3, h->act);
        if (s->rotor) {
            /* ground run: flat pitch, rotor governed, engines carrying the rotor */
            h->omega = OMEGA0;
            h->hyd[0] = h->hyd[1] = HYD_NOMINAL;
            {
                aero_t a;
                evaluate(h, &in, &a, true);
                h->vi = a.vi_target;
            }
            engines_share_power(h, &in);
        }
    } else {
        double c = cos(h->psi), sn = sin(h->psi);
        h->omega = OMEGA0;
        h->hyd[0] = h->hyd[1] = HYD_NOMINAL;
        h->pos[2] = -s->height;
        if (in.terrain != NULL) {
            h->pos[2] -= terrain_height(in.terrain, s->n, s->e); /* height above the ground there */
        }
        /* above 10 m/s the speed is airspeed along the heading, so the ground velocity carries the
           wind; up to 10 m/s it is ground speed, as the flight control system holds it there */
        vned[0] = s->speed * c + ((s->speed > 10.0) ? h->wind[0] : 0.0);
        vned[1] = s->speed * sn + ((s->speed > 10.0) ? h->wind[1] : 0.0);
        vned[2] = -s->vs;
        h->vi = 11.0;
        ok = trim(h, &in, vned);
    }
    heli_update_outputs(h, &in);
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
        if (!e->lit && in->fuel_valve[i] && in->ignition[i] && (wf > 0.02) && (e->n1 > 10.0) &&
            !in->flameout[i]) {
            e->lit = true;
        }
        if (e->lit && (!in->fuel_valve[i] || (wf < 0.03) || in->flameout[i])) {
            e->lit = false;
        }
        n1ss = e->lit ? sq * n1_ss_from_wf(wfc) : 0.0;
        if (in->starter[i]) {
            n1ss = e->lit ? n1ss + 15.0 : ((n1ss > 25.0) ? n1ss : 25.0);
        }
        if (in->hungstart[i] && e->lit && (e->n1 < 62.0) && (n1ss > 45.0)) {
            n1ss = 45.0;
        }
        n1ss = clampd(n1ss, 0.0, 112.0);
        if (n1ss > e->n1) {
            tau = e->lit ? 0.5 : 2.0;
        } else {
            tau = e->lit ? 0.7 : 3.0;
        }
        e->n1 += (n1ss - e->n1) * dt / tau;
        if (e->lit) {
            double n1c = e->n1 / sq;
            totss = 300.0 + 600.0 * wfc * sqrt(100.0 / ((n1c > 15.0) ? n1c : 15.0));
            if (in->hotstart[i] && (e->n1 < 62.0)) {
                totss += 600.0;
            }
            e->tot += (temp_amb(totss, in) - e->tot) * dt / 1.2;
        } else {
            e->tot += (temp_amb(15.0, in) - e->tot) * dt / 6.0;
        }
        e->power = e->lit ? eng_power_amb(e->n1, in) : 0.0;
        {
            double om_e = (h->omega > 0.35 * OMEGA0) ? h->omega : 0.35 * OMEGA0;
            e->torque = in->drive_lost[i] ? 0.0 : 100.0 * (e->power / om_e) / (P_MCP / OMEGA0);
        }
        e->oil = 4.5 * e->n1 / 100.0;
    }
}

/** Hydraulic systems and servo actuators. */
static void actuators_step(heli_t *h, const heli_in_t *in, double dt)
{
    double nr = heli_nr(h);
    double pump = HYD_NOMINAL * clampd((nr - 30.0) / 30.0, 0.0, 1.0);
    double tgt[2];
    double factor;
    int i;
    tgt[0] = pump;
    tgt[1] = pump;
    if (in->aux_pump && (tgt[0] < 180.0)) {
        tgt[0] = 180.0;
    }
    for (i = 0; i < 2; i++) {
        if (in->hyd_fail[i]) {
            tgt[i] = 0.0;
        }
        h->hyd[i] += (tgt[i] - h->hyd[i]) * dt / 0.3;
    }
    if (in->act_external) {
        return; /* rams moved by sim/actuator.c */
    }
    factor = ((h->hyd[0] > 100.0) ? 0.5 : 0.0) + ((h->hyd[1] > 100.0) ? 0.5 : 0.0);
    if (factor > 0.0 && factor < 1.0) {
        factor = 0.6;
    }
    for (i = 0; i < HELI_ACTS; i++) {
        double rate = ACT_RATE * factor;
        double d;
        if (in->act_fault[i] == 1u) {
            rate = 0.0;
        } else if (in->act_fault[i] == 2u) {
            rate = (rate > 0.15) ? 0.15 : rate;
        }
        if (in->act_driven) {
            double lim = rate * dt;
            d = (clampd(in->act_cmd[i], -1.0, 1.0) - h->act[i]) * dt / ACT_TAU;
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

void heli_step(heli_t *h, const heli_in_t *in, double dt)
{
    aero_t a;
    double c[3][3];
    bool was_wow = h->wow;
    int i;

    if (h->crashed) {
        return;
    }
    h->t += dt;

    /* Wind and turbulence (first-order Gauss-Markov). */
    {
        double sigma = 2.5 * clampd(in->turbulence, 0.0, 1.0);
        for (i = 0; i < 3; i++) {
            double tau = (i == 2) ? 1.5 : 3.0;
            double s = (i == 2) ? 0.5 * sigma : sigma;
            double ph = exp(-dt / tau);
            h->gust[i] = h->gust[i] * ph + s * sqrt(1.0 - ph * ph) * gauss(&h->rng);
        }
        mean_wind(in, h->wind);
        for (i = 0; i < 3; i++) {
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
        double om = (h->omega > 5.0) ? h->omega : 5.0;
        double tau_f = clampd(16.0 / (LOCK * om), 0.02, 0.2);
        h->vi += (a.vi_target - h->vi) * dt / TAU_INFLOW;
        h->beta_f += (a.beta_f_ss - h->beta_f) * dt / tau_f;
        h->beta_r += (a.beta_r_ss - h->beta_r) * dt / tau_f;
    }

    /* Rotor speed. */
    {
        double om = (h->omega > 1.0) ? h->omega : 1.0;
        double q_load = (a.P_rotor + a.P_tr + a.P_acc) / om;
        double q_fric = 20.0 + 2.0 * h->omega;
        double dom;
        if (h->omega < 0.5 && a.Q_eng < q_fric) {
            q_load = 0.0;
            q_fric = 0.0;
            h->omega = 0.0;
        }
        dom = (a.Q_eng - q_load - q_fric) / I_ROTOR;
        h->omega += dom * dt;
        if (h->omega < 0.0) {
            h->omega = 0.0;
        }
    }

    /* Rigid body (semi-implicit Euler). */
    {
        double u = h->vel[0], v = h->vel[1], w = h->vel[2];
        double p = h->p, q = h->q, r = h->r;
        double sf, cf, tt, ct;
        h->vel[0] += (a.F[0] / mass_of(in) - q * w + r * v) * dt;
        h->vel[1] += (a.F[1] / mass_of(in) - r * u + p * w) * dt;
        h->vel[2] += (a.F[2] / mass_of(in) - p * v + q * u) * dt;
        h->p += ((a.M[0] - (IZZ - IYY) * q * r) / IXX) * dt;
        h->q += ((a.M[1] - (IXX - IZZ) * p * r) / IYY) * dt;
        h->r += ((a.M[2] - (IYY - IXX) * p * q) / IZZ) * dt;
        p = h->p;
        q = h->q;
        r = h->r;
        sf = sin(h->phi);
        cf = cos(h->phi);
        ct = cos(h->theta);
        if (fabs(ct) < 0.05) {
            ct = (ct < 0.0) ? -0.05 : 0.05;
        }
        tt = sin(h->theta) / ct;
        h->phi += (p + (q * sf + r * cf) * tt) * dt;
        h->theta += (q * cf - r * sf) * dt;
        h->psi += ((q * sf + r * cf) / ct) * dt;
        h->phi = atan2(sin(h->phi), cos(h->phi));
        h->psi = fmod(h->psi, 2.0 * PI);
        if (h->psi < 0.0) {
            h->psi += 2.0 * PI;
        }
        dcm(h, c);
        to_ned(c, h->vel, h->vel_ned);
        for (i = 0; i < 3; i++) {
            h->pos[i] += h->vel_ned[i] * dt;
        }
    }

    /* Outputs. */
    h->thrust = a.T;
    h->tr_thrust = a.Ttr;
    h->power_req = a.P_rotor + a.P_tr + a.P_acc;
    h->coll_deg = a.coll * COLL_MAX_DEG;
    h->lon_deg = a.lon * LON_MAX_DEG;
    h->lat_deg = a.lat * LAT_MAX_DEG;
    h->tr_deg = a.tr_deg;
    h->coning = a.beta0;
    h->ground_force = a.ground_N;
    h->wow = a.ground_N > 1000.0;
    dcm(h, c);
    for (i = 0; i < 3; i++) {
        h->acc[i] = (a.F[i] - mass_of(in) * G * c[i][2]) / mass_of(in);
    }
    {
        double vb[3];
        to_body(c, h->wind, vb);
        h->tas = sqrt((h->vel[0] - vb[0]) * (h->vel[0] - vb[0]) +
                      (h->vel[1] - vb[1]) * (h->vel[1] - vb[1]) +
                      (h->vel[2] - vb[2]) * (h->vel[2] - vb[2]));
    }

    /* Crash conditions. */
    {
        char why[64];
        double gs = sqrt(h->vel_ned[0] * h->vel_ned[0] + h->vel_ned[1] * h->vel_ned[1]);
        double nz = -h->acc[2] / G;
        if (h->wow && !was_wow) {
            if (h->vel_ned[2] > 3.5) {
                snprintf(why, sizeof(why), "Hard landing (%.1f m/s)", h->vel_ned[2]);
                crash(h, why);
            } else if (gs > 15.0) {
                snprintf(why, sizeof(why), "Touchdown too fast (%.0f m/s)", gs);
                crash(h, why);
            } else if (fabs(h->phi) > 20.0 * D2R || fabs(h->theta) > 20.0 * D2R) {
                crash(h, "Touchdown attitude");
            }
        }
        if (h->wow && fabs(h->phi) > 18.0 * D2R) {
            crash(h, "Dynamic rollover");
        }
        if (a.hard_contact) {
            crash(h, "Fuselage or tail strike");
        }
        if (in->terrain == NULL) {
            if (heli_height(h) + 1.5 - R_MR * sin(fmax(fabs(h->phi), fabs(h->theta))) < 0.3 &&
                heli_nr(h) > 10.0) {
                crash(h, "Main rotor strike");
            }
            if (h->pos[2] > 0.5) {
                crash(h, "Ground impact");
            }
        } else {
            /* on terrain: clearance of points round the disc edge above the ground under each */
            for (i = 0; i < TERRAIN_ROTOR_CHECK_POINTS && heli_nr(h) > 10.0; i++) {
                double pb[3], pn[3];
                double az = 2.0 * PI * i / TERRAIN_ROTOR_CHECK_POINTS;
                pb[0] = R_MR * cos(az);
                pb[1] = R_MR * sin(az);
                pb[2] = HUB_Z;
                to_ned(c, pb, pn);
                if (-(h->pos[2] + pn[2]) - ground_at(in, h->pos[0] + pn[0], h->pos[1] + pn[1]) < 0.3) {
                    crash(h, "Main rotor strike");
                }
            }
            if (h->pos[2] + ground_at(in, h->pos[0], h->pos[1]) > 0.5) {
                crash(h, "Ground impact");
            }
        }
        if (h->tas > 95.0) {
            crash(h, "Structural overspeed");
        }
        if (!h->wow && (nz > 3.5 || nz < -1.0)) {
            crash(h, "Overstress");
        }
        if (heli_nr(h) > 125.0) {
            crash(h, "Rotor overspeed");
        }
    }
}
