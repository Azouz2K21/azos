/** @file fdm_probe.c @brief Flight-model probe of tools/validate_flight_model.py (test equipment). */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "commands.h"
#include "drivetrain.h"
#include "fcs_cue_params.h"
#include "fcs_engine_params.h"
#include "fcs_internal.h"
#include "heli.h"
#include "world.h"

#define PI_ (3.14159265358979323846)
#define R2D (180.0 / PI_)
#define D2R (PI_ / 180.0)
#define DT_MODEL (1.0 / WORLD_STEPS_PER_S)
/** Power-off minimum rotor speed above 1900 kg, % (UK.TC.R.00064 III.9). */
#define NR_OFF_MIN 85.0

static world_t W;

static const char *const k_usage =
    "fdm_probe trim     m=<kg> v=<m/s> hp=<m> dt=<K> [vs=<m/s>]    trim and power\n"
    "fdm_probe lin      m=<kg> v=<m/s> hp=<m> dt=<K>               stability and control derivatives\n"
    "fdm_probe avail    hp=<m> dt=<K>                              power available, AEO and OEI\n"
    "fdm_probe ceiling  m=<kg> oei=<0|1> ige=<0|1> dt=<K> [tq= n1= tot=]  hover ceiling (pressure altitude)\n"
    "fdm_probe hovermass hp=<m> oei=<0|1> ige=<0|1> dt=<K> [tq= n1= tot=] largest hover mass\n"
    "fdm_probe autorot  m=<kg> v=<m/s> hp=<m> dt=<K>               steady autorotation descent rate\n"
    "fdm_probe climb    m=<kg> v=<m/s> hp=<m> dt=<K> p=<kW>        rate of climb at a power\n"
    "fdm_probe vrs      x=<Vx/vh>                                  vortex-ring inflow curve (scaled with vh)\n"
    "fdm_probe vrs_thrust m=<kg> v=<m/s>                           vertical force at hover collective vs descent rate\n"
    "fdm_probe cut      m=<kg> v=<m/s> hp=<m> delay=<s> [lower=1|coll_to=<0..1>] [hold=1] [tend=<s>] [dtp=<s>]\n"
    "                   both engines cut, controls held (collective lowered after delay with lower=1)\n"
    "fdm_probe olsweep  m=<kg> v=<m/s> axis=<lat|lon|ped|coll> amp=<servo> f0=<Hz> f1=<Hz> T=<s>  bare airframe sweep, CSV\n"
    "fdm_probe closed   <start> <fuel kg> <t_end> <dt_print> [\"t:command\" ...]   closed loop, CSV\n"
    "fdm_probe landing  <start> <fuel kg> <eng|tr|none> [\"pre:command\" ...] [\"t:command\" ...] [tend=<s>]\n"
    "                   failure 4 s after the start, flown to the ground, one summary line\n"
    "fdm_probe sweep    <start> <fuel kg> <lon|lat|ped|coll> <amp> <f0 Hz> <f1 Hz> <T s>   frequency sweep, CSV\n"
    "hp: pressure altitude; dt: deviation from ISA temperature\n";

/** Wrap an angle difference to -pi..pi. */
static double wrap(double a)
{
    while (a > PI_) a -= 2.0 * PI_;
    while (a < -PI_) a += 2.0 * PI_;
    return a;
}

/* ---- Arguments ------------------------------------------------------------------------------- */

static double arg(int argc, char **argv, const char *key, double dflt)
{
    size_t n = strlen(key);
    int i;
    for (i = 2; i < argc; i++) {
        if (strncmp(argv[i], key, n) == 0 && argv[i][n] == '=') {
            return atof(argv[i] + n + 1);
        }
    }
    return dflt;
}

/* ---- Atmosphere ------------------------------------------------------------------------------ */

/** ISA ratios at a pressure altitude (m) with a temperature deviation from ISA (K). */
static void isa(double hp, double dtk, heli_in_t *in)
{
    double t_isa = 288.15 - 0.0065 * hp;
    in->delta = pow(1.0 - 2.25577e-5 * hp, 5.25588);
    in->theta = (t_isa + dtk) / 288.15;
    in->sigma = in->delta / in->theta;
}

/* ---- Trim ------------------------------------------------------------------------------------ */

typedef struct {
    bool ok;
    double coll, lon, lat, ped, theta, phi, power, power_tr, cts, tr_thrust;
} trim_t;

static trim_t do_trim(heli_t *h, double m, double v, double vs, const heli_in_t *env, double height)
{
    heli_start_t s;
    heli_in_t in = *env;
    trim_t r;
    memset(&s, 0, sizeof(s));
    s.height = height;
    s.speed = v;
    s.vs = vs;
    in.mass = m;
    r.ok = heli_start(h, &s, &in);
    heli_decode_swash(h->act, &r.coll, &r.lon, &r.lat);
    r.ped = h->act[HELI_ACT_TAIL];
    r.theta = h->theta * R2D;
    r.phi = h->phi * R2D;
    r.power = h->power_req;
    r.power_tr = h->power_tr;
    r.cts = h->cts;
    r.tr_thrust = h->tr_thrust;
    return r;
}

static int cmd_trim(int argc, char **argv)
{
    heli_t h;
    heli_in_t in;
    trim_t r;
    memset(&in, 0, sizeof(in));
    isa(arg(argc, argv, "hp", 0.0), arg(argc, argv, "dt", 0.0), &in);
    r = do_trim(&h, arg(argc, argv, "m", HELI_MASS), arg(argc, argv, "v", 0.0), arg(argc, argv, "vs", 0.0), &in,
                arg(argc, argv, "height", 300.0));
    printf("{\"ok\":%d,\"coll\":%.4f,\"coll_deg\":%.3f,\"lon\":%.4f,\"lat\":%.4f,\"ped\":%.4f,\"theta\":%.3f,"
           "\"phi\":%.3f,\"power_kw\":%.2f,\"tr_kw\":%.2f,\"tq_pct\":%.2f,\"cts\":%.4f,\"tr_n\":%.1f}\n",
           r.ok ? 1 : 0, r.coll, h.coll_deg, r.lon, r.lat, r.ped, r.theta, r.phi, r.power / 1000.0,
           r.power_tr / 1000.0, r.power / 2.0 / CUE_W_PER_TQ, r.cts, r.tr_thrust);
    return 0;
}

/* ---- Linearisation ---------------------------------------------------------------------------- */

static double inertia(int ax)
{
    return (ax == AX_X) ? HELI_IXX : ((ax == AX_Y) ? HELI_IYY : HELI_IZZ);
}

/** Specific forces and angular accelerations (body), quasi-steady, of state h. */
static void accel(const heli_t *h, const heli_in_t *in, double a[6])
{
    double F[AX_N], M[AX_N];
    int i;
    heli_qs_forces(h, in, F, M, NULL);
    for (i = 0; i < AX_N; i++) {
        a[i] = F[i] / in->mass;
        a[AX_N + i] = M[i] / inertia(i);
    }
}

static int cmd_lin(int argc, char **argv)
{
    static const char *const sname[6] = { "u", "v", "w", "p", "q", "r" };
    static const char *const fname[6] = { "X", "Y", "Z", "L", "M", "N" };
    static const char *const cname[4] = { "th0", "b1s", "a1s", "thtr" };
    heli_t h, hp, hm;
    heli_in_t in;
    trim_t r;
    double ap[6], am[6], d[6][6], cd[6][4];
    int i, j;
    memset(&in, 0, sizeof(in));
    isa(arg(argc, argv, "hp", 0.0), arg(argc, argv, "dt", 0.0), &in);
    in.mass = arg(argc, argv, "m", HELI_MASS);
    r = do_trim(&h, in.mass, arg(argc, argv, "v", 0.0), 0.0, &in, 300.0);
    for (j = 0; j < 6; j++) {
        double step = (j < 3) ? 0.5 : 2.0 * D2R;
        hp = h;
        hm = h;
        if (j < 3) {
            hp.vel[j] += step;
            hm.vel[j] -= step;
        } else {
            double *pp = (j == 3) ? &hp.p : ((j == 4) ? &hp.q : &hp.r);
            double *pm = (j == 3) ? &hm.p : ((j == 4) ? &hm.q : &hm.r);
            *pp += step;
            *pm -= step;
        }
        accel(&hp, &in, ap);
        accel(&hm, &in, am);
        for (i = 0; i < 6; i++) {
            d[i][j] = (ap[i] - am[i]) / (2.0 * step);
        }
    }
    /* controls per rad of blade pitch: theta0, B1 (fwd, nose down), A1 (right), fan pitch (more thrust) */
    for (j = 0; j < 4; j++) {
        double c0, lo0, la0, pe0, step;
        heli_decode_swash(h.act, &c0, &lo0, &la0);
        pe0 = h.act[HELI_ACT_TAIL];
        hp = h;
        hm = h;
        switch (j) {
        case 0:
            step = 0.5 / HELI_COLL_MAX_DEG;
            heli_encode_swash(c0 + step, lo0, la0, pe0, hp.act);
            heli_encode_swash(c0 - step, lo0, la0, pe0, hm.act);
            break;
        case 1:
            step = 0.5 / HELI_LON_MAX_DEG;
            heli_encode_swash(c0, lo0 + step, la0, pe0, hp.act);
            heli_encode_swash(c0, lo0 - step, la0, pe0, hm.act);
            break;
        case 2:
            step = 0.5 / HELI_LAT_MAX_DEG;
            heli_encode_swash(c0, lo0, la0 + step, pe0, hp.act);
            heli_encode_swash(c0, lo0, la0 - step, pe0, hm.act);
            break;
        default:
            step = 0.5 / HELI_TR_PITCH_RANGE; /* 0.5 deg of fan pitch, as pedal */
            hp.act[HELI_ACT_TAIL] = pe0 - step;
            hm.act[HELI_ACT_TAIL] = pe0 + step;
            break;
        }
        step = 0.5 * D2R;
        accel(&hp, &in, ap);
        accel(&hm, &in, am);
        for (i = 0; i < 6; i++) {
            cd[i][j] = (ap[i] - am[i]) / (2.0 * step);
        }
    }
    printf("{\"ok\":%d,\"v\":%.2f,\"mass\":%.1f,\"theta0\":%.5f,\"phi0\":%.5f,\"u0\":%.4f,\"v0\":%.4f,\"w0\":%.4f,"
           "\"ixx\":%.1f,\"iyy\":%.1f,\"izz\":%.1f,\"power_kw\":%.2f,\"cts\":%.4f",
           r.ok ? 1 : 0, arg(argc, argv, "v", 0.0), in.mass, h.theta, h.phi, h.vel[0], h.vel[1], h.vel[2],
           HELI_IXX, HELI_IYY, HELI_IZZ, r.power / 1000.0, r.cts);
    for (i = 0; i < 6; i++) {
        for (j = 0; j < 6; j++) {
            printf(",\"%s%s\":%.6g", fname[i], sname[j], d[i][j]);
        }
        for (j = 0; j < 4; j++) {
            printf(",\"%s_%s\":%.6g", fname[i], cname[j], cd[i][j]);
        }
    }
    printf("}\n");
    return 0;
}

/* ---- Power available -------------------------------------------------------------------------- */

/** Largest power of one engine within its N1, TOT and torque (transmission) limits, W. */
static double engine_avail(const heli_in_t *in, double n1_max, double tot_max, double tq_max, int *lim)
{
    double lo = 0.0, hi = n1_max, p, ptq = tq_max * CUE_W_PER_TQ;
    int k;
    *lim = 0;
    if (heli_engine_tot(n1_max, in) <= tot_max) {
        p = heli_engine_power(n1_max, in);
    } else {
        for (k = 0; k < 60; k++) {
            double mid = 0.5 * (lo + hi);
            if (heli_engine_tot(mid, in) > tot_max) hi = mid;
            else lo = mid;
        }
        p = heli_engine_power(lo, in);
        *lim = 1;
    }
    if (p > ptq) {
        p = ptq;
        *lim = 2;
    }
    return p;
}

static const char *const k_lim_name[3] = { "N1", "TOT", "torque" };

static int cmd_avail(int argc, char **argv)
{
    heli_in_t in;
    int la, lo;
    double aeo, oei;
    memset(&in, 0, sizeof(in));
    isa(arg(argc, argv, "hp", 0.0), arg(argc, argv, "dt", 0.0), &in);
    aeo = engine_avail(&in, FCS_ENG_AEO_N1_MAX, FCS_ENG_AEO_TOT_MAX, FCS_ENG_AEO_TQ_MAX, &la);
    oei = engine_avail(&in, FCS_ENG_OEI_N1_MAX, FCS_ENG_OEI_TOT_MAX, FCS_ENG_OEI_TQ_MAX, &lo);
    printf("{\"aeo_kw\":%.2f,\"aeo_lim\":\"%s\",\"oei_kw\":%.2f,\"oei_lim\":\"%s\",\"tot_100\":%.1f,"
           "\"p_100_kw\":%.2f}\n",
           2.0 * aeo / 1000.0, k_lim_name[la], oei / 1000.0, k_lim_name[lo], heli_engine_tot(100.0, &in),
           heli_engine_power(100.0, &in) / 1000.0);
    return 0;
}

/* ---- Hover ceiling ---------------------------------------------------------------------------- */

/** Rating limits: engines, N1 (%), TOT (deg C) and torque (%) from the arguments, AEO or OEI defaults. */
typedef struct {
    int n;
    double n1, tot, tq;
} rating_t;

static rating_t rating_args(int argc, char **argv)
{
    rating_t r;
    int oei = (int)arg(argc, argv, "oei", 0.0);
    r.n = oei ? 1 : 2;
    r.n1 = arg(argc, argv, "n1", oei ? FCS_ENG_OEI_N1_MAX : FCS_ENG_AEO_N1_MAX);
    r.tot = arg(argc, argv, "tot", oei ? FCS_ENG_OEI_TOT_MAX : FCS_ENG_AEO_TOT_MAX);
    r.tq = arg(argc, argv, "tq", oei ? FCS_ENG_OEI_TQ_MAX : FCS_ENG_AEO_TQ_MAX);
    return r;
}

/** Power required minus power available in the hover at pressure altitude hp, W. */
static double hover_margin(double m, double hp, double dtk, const rating_t *rt, double height)
{
    heli_t h;
    heli_in_t in;
    int lim;
    trim_t r;
    memset(&in, 0, sizeof(in));
    isa(hp, dtk, &in);
    r = do_trim(&h, m, 0.0, 0.0, &in, height);
    return r.power - rt->n * engine_avail(&in, rt->n1, rt->tot, rt->tq, &lim);
}

/** Hover height: IGE with the skids 1 m above the ground, OGE at 300 m. */
static double hover_height(int argc, char **argv)
{
    return (arg(argc, argv, "ige", 0.0) > 0.5) ? HELI_SKID_Z + 1.0 : 300.0;
}

static int cmd_ceiling(int argc, char **argv)
{
    double m = arg(argc, argv, "m", HELI_MASS), dtk = arg(argc, argv, "dt", 0.0), height = hover_height(argc, argv);
    double lo = -1000.0, hi = 8000.0;
    rating_t rt = rating_args(argc, argv);
    int k;
    if (hover_margin(m, lo, dtk, &rt, height) > 0.0) {
        printf("{\"ceiling_m\":null}\n");
        return 0;
    }
    if (hover_margin(m, hi, dtk, &rt, height) < 0.0) {
        printf("{\"ceiling_m\":%.0f}\n", hi);
        return 0;
    }
    for (k = 0; k < 30; k++) {
        double mid = 0.5 * (lo + hi);
        if (hover_margin(m, mid, dtk, &rt, height) > 0.0) hi = mid;
        else lo = mid;
    }
    printf("{\"ceiling_m\":%.1f}\n", lo);
    return 0;
}

static int cmd_hovermass(int argc, char **argv)
{
    double hp = arg(argc, argv, "hp", 0.0), dtk = arg(argc, argv, "dt", 0.0), height = hover_height(argc, argv);
    double lo = 1500.0, hi = 4000.0;
    rating_t rt = rating_args(argc, argv);
    int k;
    for (k = 0; k < 30; k++) {
        double mid = 0.5 * (lo + hi);
        if (hover_margin(mid, hp, dtk, &rt, height) > 0.0) hi = mid;
        else lo = mid;
    }
    printf("{\"mass_kg\":%.1f}\n", lo);
    return 0;
}

/* ---- Vortex ring state ------------------------------------------------------------------------- */

static int cmd_vrs(int argc, char **argv)
{
    double x = arg(argc, argv, "x", 0.0), z;
    printf("z,v,net\n");
    for (z = 0.5; z >= -3.0 - 1e-9; z -= 0.02) {
        double v = heli_vrs_inflow(z, x);
        printf("%.3f,%.4f,%.4f\n", z, v, z + v);
    }
    return 0;
}

/** Vertical force over weight at fixed hover collective in a steady descent at vs (m/s) and speed v. */
static int cmd_vrs_thrust(int argc, char **argv)
{
    heli_t h, hc;
    heli_in_t in;
    double m = arg(argc, argv, "m", HELI_MASS), v = arg(argc, argv, "v", 0.0), vs;
    memset(&in, 0, sizeof(in));
    isa(0.0, 0.0, &in);
    (void)do_trim(&h, m, 0.0, 0.0, &in, 300.0);
    in.mass = m;
    printf("vs,fz_over_w,power_kw\n");
    for (vs = 0.0; vs <= 30.0 + 1e-9; vs += 0.25) {
        double F[AX_N], M[AX_N], P;
        hc = h;
        hc.vel[AX_X] = v;
        hc.vel[AX_Z] = vs;
        heli_qs_forces(&hc, &in, F, M, &P);
        printf("%.2f,%.4f,%.1f\n", vs, -F[AX_Z] / (m * PHYS_G0) + 1.0, P / 1000.0);
    }
    return 0;
}

/* ---- Rate of climb at a power ------------------------------------------------------------------- */

static int cmd_climb(int argc, char **argv)
{
    heli_t h, h0;
    heli_in_t in;
    double m = arg(argc, argv, "m", HELI_MASS), v = arg(argc, argv, "v", 33.4), p = arg(argc, argv, "p", 600.0) * 1000.0;
    double vs = 0.0, lo, hi;
    bool ok;
    int k;
    memset(&in, 0, sizeof(in));
    isa(arg(argc, argv, "hp", 0.0), arg(argc, argv, "dt", 0.0), &in);
    (void)do_trim(&h, m, v, 0.0, &in, 1000.0);
    in.mass = m;
    ok = true;
    if (h.power_req > p) {
        printf("{\"ok\":0,\"roc\":null,\"level_kw\":%.2f}\n", h.power_req / 1000.0);
        return 0;
    }
    do {
        h0 = h;
        vs += 1.0;
        ok = heli_retrim(&h, &in, v, vs);
    } while (h.power_req < p && vs < 30.0);
    lo = vs - 1.0;
    hi = vs;
    for (k = 0; k < 25; k++) {
        double mid = 0.5 * (lo + hi);
        heli_t ht = h0;
        ok = heli_retrim(&ht, &in, v, mid);
        if (ht.power_req < p) {
            lo = mid;
            h0 = ht;
        } else {
            hi = mid;
        }
    }
    printf("{\"ok\":%d,\"roc\":%.3f}\n", ok ? 1 : 0, 0.5 * (lo + hi));
    return 0;
}

/* ---- Steady autorotation ---------------------------------------------------------------------- */

/** Descent rate (positive down, m/s) at which the rotor needs no power, at airspeed v. */
static double autorot_rod(double m, double v, const heli_in_t *env, trim_t *out)
{
    heli_t h, h0;
    heli_in_t in = *env;
    double vs = 0.0, lo, hi, p = 1.0;
    bool ok;
    int k;
    trim_t r = do_trim(&h, m, v, 0.0, env, 1000.0);
    in.mass = m;
    ok = r.ok;
    /* continuation: step down in climb rate from the level trim until no power is needed */
    while (vs > -40.0) {
        h0 = h;
        vs -= 1.0;
        ok = heli_retrim(&h, &in, v, vs);
        p = h.power_req;
        if (p <= 0.0) break;
    }
    lo = vs;
    hi = vs + 1.0;
    for (k = 0; k < 30; k++) {
        double mid = 0.5 * (lo + hi);
        heli_t ht = h0;
        ok = heli_retrim(&ht, &in, v, mid);
        if (ht.power_req > 0.0) {
            hi = mid;
            h0 = ht;
        } else {
            lo = mid;
        }
        h = ht;
    }
    heli_decode_swash(h.act, &r.coll, &r.lon, &r.lat);
    r.ok = ok;
    r.theta = h.theta * R2D;
    r.power = h.power_req;
    r.cts = h.cts;
    *out = r;
    return -0.5 * (lo + hi);
}

static int cmd_autorot(int argc, char **argv)
{
    heli_in_t in;
    trim_t r;
    double rod, v = arg(argc, argv, "v", 30.0);
    memset(&in, 0, sizeof(in));
    isa(arg(argc, argv, "hp", 0.0), arg(argc, argv, "dt", 0.0), &in);
    rod = autorot_rod(arg(argc, argv, "m", HELI_MASS), v, &in, &r);
    printf("{\"ok\":%d,\"v\":%.2f,\"rod\":%.3f,\"coll\":%.4f,\"theta\":%.3f,\"cts\":%.4f,\"residual_kw\":%.3f}\n",
           r.ok ? 1 : 0, v, rod, r.coll, r.theta, r.cts, r.power / 1000.0);
    return 0;
}

/* ---- Both engines cut, controls held ----------------------------------------------------------- */

static int cmd_cut(int argc, char **argv)
{
    heli_t h;
    heli_in_t in;
    heli_start_t st;
    trim_t ra;
    double t = 0.0, next = 0.0, delay = arg(argc, argv, "delay", 1.0);
    double tend = arg(argc, argv, "tend", 8.0), dtp = arg(argc, argv, "dtp", 0.05);
    double c0, lo0, la0, pe0, c_auto, c, t_off = -1.0, t_stall = -1.0, nr_min = 200.0, rod_end = 0.0;
    int lower = (int)arg(argc, argv, "lower", 0.0);
    double c_to = arg(argc, argv, "coll_to", -1.0);
    int hold = (int)arg(argc, argv, "hold", 0.0);
    double phi0, th0, psi0;
    memset(&in, 0, sizeof(in));
    memset(&st, 0, sizeof(st));
    isa(arg(argc, argv, "hp", 0.0), arg(argc, argv, "dt", 0.0), &in);
    in.mass = arg(argc, argv, "m", HELI_MASS);
    st.height = arg(argc, argv, "height", 1000.0);
    st.speed = arg(argc, argv, "v", 0.0);
    (void)autorot_rod(in.mass, fmax(st.speed, 20.0), &in, &ra);
    c_auto = ra.coll;
    heli_start(&h, &st, &in);
    heli_decode_swash(h.act, &c0, &lo0, &la0);
    pe0 = h.act[HELI_ACT_TAIL];
    c = c0;
    phi0 = h.phi;
    th0 = h.theta;
    psi0 = h.psi;
    in.fuel_valve[0] = in.fuel_valve[1] = true;
    in.wf[0] = in.wf[1] = heli_trim_wf(h.eng[0].n1, &in);
    printf("t,h,vz,u,nr,power_kw,coll_deg,cts,stall,phi,theta,r,thrust_kn\n");
    while (t < tend) {
        in.fuel_valve[0] = in.fuel_valve[1] = false;
        if (t >= delay && (lower || c_to >= 0.0)) {
            /* servos at their rate limit; collective travel is 2 HELI_SWASH_COLL servo units */
            double tgt = (c_to >= 0.0) ? c_to : c_auto, step = HELI_ACT_RATE / (2.0 * HELI_SWASH_COLL) * DT_MODEL;
            c += fmin(fmax(tgt - c, -step), step);
        }
        if (hold) {
            /* a pilot holding the attitude and heading of the trim with cyclic and pedals */
            heli_encode_swash(c, lo0 + 1.0 * (h.theta - th0) + 0.2 * h.q, la0 - 1.0 * (h.phi - phi0) - 0.2 * h.p,
                              pe0 - 1.0 * wrap(h.psi - psi0) - 0.3 * h.r, h.act);
        } else {
            heli_encode_swash(c, lo0, la0, pe0, h.act);
        }
        if (t >= next - 1e-9) {
            printf("%.3f,%.2f,%.3f,%.2f,%.2f,%.1f,%.3f,%.4f,%.4f,%.2f,%.2f,%.2f,%.2f\n", t, heli_height(&h),
                   -h.vel_ned[2], h.vel[0], heli_nr(&h), h.power_req / 1000.0, h.coll_deg, h.cts, h.stall,
                   h.phi * R2D, h.theta * R2D, h.r * R2D, h.thrust / 1000.0);
            next += dtp;
        }
        heli_step(&h, &in, DT_MODEL);
        if (heli_nr(&h) < nr_min) nr_min = heli_nr(&h);
        if (t_off < 0.0 && heli_nr(&h) < NR_OFF_MIN) t_off = t;
        if (t_stall < 0.0 && h.stall > 0.0) t_stall = t;
        rod_end = -h.vel_ned[AX_Z];
        if (h.crashed) break;
        t += DT_MODEL;
    }
    printf("# {\"t_nr_off_min\":%.3f,\"t_stall\":%.3f,\"nr_min\":%.2f,\"nr_end\":%.2f,\"rod_end\":%.2f,"
           "\"c_auto\":%.4f,\"c0\":%.4f,\"crash\":\"%s\"}\n",
           t_off, t_stall, nr_min, heli_nr(&h), rod_end, c_auto, c0, h.crashed ? h.crash_reason : "");
    return 0;
}

/* ---- Bare-airframe frequency sweep -------------------------------------------------------------- */

static int cmd_olsweep(int argc, char **argv)
{
    heli_t h;
    heli_in_t in;
    trim_t r;
    const char *axis = "lat";
    double amp = arg(argc, argv, "amp", 0.05), f0 = arg(argc, argv, "f0", 0.05), f1 = arg(argc, argv, "f1", 3.0);
    double T = arg(argc, argv, "T", 60.0), t = 0.0, next = 0.0, k, wf0, integ = 0.0;
    double phi0, th0, psi0, c0, lo0, la0, pe0;
    int i;
    for (i = 2; i < argc; i++) {
        if (strncmp(argv[i], "axis=", 5) == 0) axis = argv[i] + 5;
    }
    memset(&in, 0, sizeof(in));
    isa(arg(argc, argv, "hp", 0.0), arg(argc, argv, "dt", 0.0), &in);
    in.mass = arg(argc, argv, "m", HELI_MASS);
    r = do_trim(&h, in.mass, arg(argc, argv, "v", 0.0), 0.0, &in, 1000.0);
    (void)r;
    phi0 = h.phi;
    th0 = h.theta;
    psi0 = h.psi;
    heli_decode_swash(h.act, &c0, &lo0, &la0);
    pe0 = h.act[HELI_ACT_TAIL];
    in.fuel_valve[0] = in.fuel_valve[1] = true;
    wf0 = heli_trim_wf(h.eng[0].n1, &in);
    in.act_driven = true;
    k = log(f1 / f0) / T;
    printf("t,d_lat,d_lon,d_ped,d_coll,p,q,r,phi,theta,psi,vz,u,nr\n");
    while (t <= T + 1e-9) {
        /* exponential sweep on one axis plus a weak attitude hold on all, well below the frequencies of interest */
        double ph = 2.0 * PI_ * f0 * (exp(k * t) - 1.0) / k;
        double fade = fmin(1.0, fmin(t / 2.0, (T - t) / 2.0));
        double sw = amp * fade * sin(ph);
        double dlat = -0.3 * (h.phi - phi0) - 0.05 * h.p;
        double dlon = 0.3 * (h.theta - th0) + 0.05 * h.q;
        double dped = -0.3 * wrap(h.psi - psi0) - 0.1 * h.r;
        double dcol = 0.02 * h.vel_ned[AX_Z];
        double e = (HELI_OMEGA0 - h.omega) / HELI_OMEGA0;
        if (strcmp(axis, "lat") == 0) dlat += sw;
        else if (strcmp(axis, "lon") == 0) dlon += sw;
        else if (strcmp(axis, "ped") == 0) dped += sw;
        else dcol += sw;
        heli_encode_swash(c0 + dcol, lo0 + dlon, la0 + dlat, pe0 + dped, in.act_cmd);
        integ += e * DT_MODEL;
        in.wf[0] = in.wf[1] = fmin(fmax(wf0 + 3.0 * e + 2.0 * integ, 0.0), 1.0);
        if (t >= next - 1e-9) {
            printf("%.5f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.4f,%.4f,%.3f\n", t, dlat, dlon, dped, dcol,
                   h.p, h.q, h.r, h.phi - phi0, h.theta - th0, wrap(h.psi - psi0), -h.vel_ned[AX_Z], h.vel[AX_X],
                   heli_nr(&h));
            next += 1.0 / 160.0;
        }
        heli_step(&h, &in, DT_MODEL);
        if (h.crashed) break;
        t += DT_MODEL;
    }
    return 0;
}

/* ---- Closed loop ------------------------------------------------------------------------------ */

static void boot_world(const char *start, double fuel)
{
    world_init(&W, "");
    if (getenv("FDM_NOISE") == NULL) (void)sensors_set_level(&W, "off");
    drivetrain_set_load(&W.dt, fuel, true);
    if (strcmp(start, "hover") == 0) {
        world_reset(&W, HELI_RESET_HOVER);
    } else if (strcmp(start, "cruise") == 0) {
        world_reset(&W, HELI_RESET_CRUISE);
    } else if (strcmp(start, "ground") != 0) {
        if (!sim_command(&W, start)) {
            fprintf(stderr, "bad start %s\n", start);
            exit(2);
        }
    }
    {
        uint64_t n = (uint64_t)(3.0 * WORLD_STEPS_PER_S), wait = (uint64_t)(15.0 * WORLD_STEPS_PER_S);
        while (W.hold && wait-- > 0u) { /* until every powered lane has engaged */
            world_step(&W);
            sim_tick(&W);
        }
        while (n-- > 0u) {
            world_step(&W);
            sim_tick(&W);
        }
    }
}

static void print_row(double t)
{
    const heli_t *h = &W.heli;
    const fcs_bus_msg_t *m = &W.lane[0].tlm;
    printf("%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,"
           "%.2f,%.4f,%.3f,%.3f,%d,%d,%.0f,%s,%.2f,%.2f,%d,%.2f,%.2f,%.2f,%d,%d,%.3f,%.3f,%u,%d,%d,%.3f,%.3f,%.1f,%.4f",
           t, heli_height(h), -h->vel_ned[2], h->vel[0], h->tas, heli_nr(h), h->eng[0].torque, h->eng[1].torque,
           h->eng[0].n1, h->eng[1].n1, h->power_req / 1000.0, h->phi * R2D, h->theta * R2D, h->psi * R2D,
           h->p * R2D, h->q * R2D, h->r * R2D, h->coll_deg, h->lon_deg, h->lat_deg, h->tr_deg, h->cts, h->stall,
           h->tr_sat, (int)m->fcs.law, (int)m->fcs.phase, W.hin.mass, h->crashed ? h->crash_reason : "-",
           W.lane[0].fcs.p0.guid.theta_cmd * R2D, W.lane[0].fcs.p0.guid.phi_cmd * R2D, (int)W.lane[0].fcs.p0.guid.pitch_mode,
           atan2(h->vel[1] - (-h->wind[0] * sin(h->psi) + h->wind[1] * cos(h->psi)),
                 h->vel[0] - (h->wind[0] * cos(h->psi) + h->wind[1] * sin(h->psi))) * R2D, W.lane[0].fcs.p0.nav.beta * R2D, W.lane[0].fcs.p0.nav.beta_ay * R2D,
           (int)W.lane[0].fcs.p0.arl.stage, (int)W.lane[0].fcs.p0.arl.cushion, W.lane[0].fcs.p0.arl.c0, W.lane[0].fcs.p0.guid.coll_max, (unsigned)W.lane[0].fcs.p0.tail.flags, (int)W.mon[0].mon.tripped + (int)W.mon[1].mon.tripped + (int)W.mon[2].mon.tripped, (int)W.mon[0].mon.trip_axis * 10 + (int)W.mon[0].mon.trip_why, W.lane[0].fcs.p0.nav.ay, W.lane[0].fcs.p0.v.act_pos[HAL_ACT_TAIL], W.heli.eng[0].tot, W.hin.wf[0]);
    printf(",%.2f,%d,%.2f,%.3f,%.2f,%.2f\n", -h->acc[2] / 9.80665, (int)W.lane[0].fcs.p0.arl.entry, W.lane[0].fcs.p0.pl.nr_dot,
           W.lane[0].fcs.p0.arl.c_int, W.lane[0].fcs.p0.spd_ref, W.lane[0].fcs.p0.nav.agl);
}

static const char *const k_hdr = "t,h,vz,u,tas,nr,tq1,tq2,n1a,n1b,power_kw,phi,theta,psi,p,q,r,coll,lon,lat,tr,cts,"
                                 "stall,tr_sat,law,phase,mass,crash,theta_cmd,phi_cmd,pitch_mode,beta,beta_est,beta_meas,ar_stage,ar_cush,c0,coll_max,tail,mon_trips,mon_why,ay,ped_pos,tot1,wf1,nz,ar_entry,nr_dot,c_int,spd_ref,agl\n";

static int cmd_closed(int argc, char **argv)
{
    double tend, dtp, t = 0.0, next = 0.0;
    int i;
    if (argc < 6) return 2;
    boot_world(argv[2], atof(argv[3]));
    tend = atof(argv[4]);
    dtp = atof(argv[5]);
    printf("%s", k_hdr);
    while (t <= tend + 1e-9) {
        for (i = 6; i < argc; i++) {
            double ta = atof(argv[i]);
            const char *c = strchr(argv[i], ':');
            if (c != NULL && ta >= t - 1e-9 && ta < t + DT_MODEL - 1e-9) {
                if (!sim_command(&W, c + 1)) fprintf(stderr, "rejected: %s\n", c + 1);
            }
        }
        if (t >= next - 1e-9) {
            print_row(t);
            next += dtp;
            if (W.heli.crashed) break;
        }
        world_step(&W);
        sim_tick(&W);
        t += DT_MODEL;
    }
    return 0;
}

/* ---- Closed-loop landing after a failure ------------------------------------------------------- */

/** True when every lane is in AUTOROTATION. */
static int all_autorot(void)
{
    int i;
    for (i = 0; i < (int)HAL_LANES; i++) {
        if (W.lane[i].fcs.p0.phase != PH_AUTOROTATION) return 0;
    }
    return 1;
}

static int cmd_landing(int argc, char **argv)
{
    const char *fail;
    double t = 0.0, t_td = -1.0, t_det = -1.0, t_pl = -1.0, nr_min = 999.0, nr_max = 0.0, nr_min_g = 999.0, nr_max_g = 0.0;
    double att_max = 0.0, nz_max = 0.0, sink_max = 0.0, td_sink = 0.0, td_gs = 0.0, td_att = 0.0, td_th = 0.0;
    double td_nr = 0.0, td_r = 0.0, gnd_att = 0.0, h0, v0, tend;
    int i, cush = 0, trips = 0;
    if (argc < 5) return 2;
    world_init(&W, ""); /* sensor noise as in the scenario suite */
    drivetrain_set_load(&W.dt, atof(argv[3]), true);
    for (i = 5; i < argc; i++) { /* "pre:command" before the start, "t:command" after the failure */
        if (strncmp(argv[i], "pre:", 4) == 0 && !sim_command(&W, argv[i] + 4)) fprintf(stderr, "rejected: %s\n", argv[i]);
    }
    if (!sim_command(&W, argv[2])) {
        fprintf(stderr, "bad start %s\n", argv[2]);
        return 2;
    }
    {
        uint64_t n = (uint64_t)(4.0 * WORLD_STEPS_PER_S), wait = (uint64_t)(15.0 * WORLD_STEPS_PER_S);
        while (W.hold && wait-- > 0u) {
            world_step(&W);
            sim_tick(&W);
        }
        while (n-- > 0u) {
            world_step(&W);
            sim_tick(&W);
        }
    }
    fail = argv[4];
    h0 = heli_height(&W.heli);
    v0 = W.heli.tas;
    if (strcmp(fail, "eng") == 0) {
        (void)sim_command(&W, "fault eng 1 flameout");
        (void)sim_command(&W, "fault eng 2 flameout");
    } else if (strcmp(fail, "tr") == 0) {
        (void)sim_command(&W, "fault tr drive");
    } else if (strcmp(fail, "none") != 0) {
        fprintf(stderr, "bad failure %s\n", fail);
        return 2;
    }
    tend = arg(argc, argv, "tend", 240.0);
    while (t < tend && !W.heli.crashed) {
        bool wow0 = W.heli.wow;
        double sink = W.heli.vel_ned[2], g = hypot(W.heli.vel_ned[0], W.heli.vel_ned[1]);
        double att = fmax(fabs(W.heli.phi), fabs(W.heli.theta)) * R2D, nr = heli_nr(&W.heli);
        for (i = 5; i < argc; i++) {
            double ta = atof(argv[i]);
            const char *c = strchr(argv[i], ':');
            if (strncmp(argv[i], "pre:", 4) != 0 && c != NULL && ta >= t - 1e-9 && ta < t + DT_MODEL - 1e-9) {
                if (!sim_command(&W, c + 1)) fprintf(stderr, "rejected: %s\n", c + 1);
            }
        }
        world_step(&W);
        sim_tick(&W);
        t += DT_MODEL;
        if (t_det < 0.0 && all_autorot()) t_det = t;
        if (t_pl < 0.0 && W.lane[0].fcs.p0.pl.lost) t_pl = t;
        cush = cush || W.lane[0].fcs.p0.arl.cushion;
        trips = (int)W.mon[0].mon.tripped + (int)W.mon[1].mon.tripped + (int)W.mon[2].mon.tripped;
        if (t_td < 0.0) {
            if (nr < nr_min) nr_min = nr;
            if (nr > nr_max) nr_max = nr;
            if (!cush && t > 0.5) { /* the glide: from the entry to the cushion */
                if (nr < nr_min_g) nr_min_g = nr;
                if (nr > nr_max_g) nr_max_g = nr;
            }
            if (att > att_max) att_max = att;
            if (sink > sink_max) sink_max = sink;
            if (-W.heli.acc[AX_Z] / 9.80665 > nz_max) nz_max = -W.heli.acc[AX_Z] / 9.80665;
        } else if (att > gnd_att) {
            gnd_att = att;
        }
        if (!wow0 && W.heli.wow && t_td < 0.0) {
            t_td = t;
            td_sink = sink;
            td_gs = g;
            td_att = att;
            td_th = W.heli.theta * R2D;
            td_nr = nr;
            td_r = fabs(W.heli.r) * R2D;
        }
        if (t_td >= 0.0 && t - t_td > 4.0 && hypot(W.heli.vel_ned[0], W.heli.vel_ned[1]) < 1.0) break;
        if (t_td >= 0.0 && t - t_td > 15.0) break;
    }
    if (nr_min_g > 900.0) nr_min_g = nr_min;
    if (nr_max_g < 1.0) nr_max_g = nr_max;
    printf("h0,v0,mass,t_det,t_pl,nr_min,nr_max,nr_min_glide,nr_max_glide,att_max,nz_max,sink_max,touched,t_td,td_sink,"
           "td_gs,td_att,td_theta,td_nr,td_r,gnd_att,trips,crash,crash_after_td\n");
    printf("%.1f,%.1f,%.0f,%.3f,%.3f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.1f,%d,%.1f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%s,%d\n",
           h0, v0, W.hin.mass, t_det, t_pl, nr_min, nr_max, nr_min_g, nr_max_g, att_max, nz_max, sink_max,
           t_td >= 0.0 ? 1 : 0, t_td, td_sink, td_gs, td_att, td_th, td_nr, td_r, gnd_att, trips,
           W.heli.crashed ? W.heli.crash_reason : "-", (W.heli.crashed && t_td >= 0.0 && t > t_td + 0.05) ? 1 : 0);
    return 0;
}

/* ---- Closed-loop frequency sweep --------------------------------------------------------------- */

static int cmd_sweep(int argc, char **argv)
{
    double amp, f0, f1, T, t = 0.0, next = 0.0, base, k;
    double *ax;
    const char *axis;
    if (argc < 9) return 2;
    boot_world(argv[2], atof(argv[3]));
    axis = argv[4];
    amp = atof(argv[5]);
    f0 = atof(argv[6]);
    f1 = atof(argv[7]);
    T = atof(argv[8]);
    if (strcmp(axis, "lon") == 0) ax = &W.ck.lon;
    else if (strcmp(axis, "lat") == 0) ax = &W.ck.lat;
    else if (strcmp(axis, "ped") == 0) ax = &W.ck.ped;
    else ax = &W.ck.coll;
    base = *ax;
    k = log(f1 / f0) / T;
    printf("t_in,inp,%s", k_hdr);
    while (t <= T + 1e-9) {
        /* exponential sweep */
        double ph = 2.0 * PI_ * f0 * (exp(k * t) - 1.0) / k;
        double fade = fmin(1.0, fmin(t / 2.0, (T - t) / 2.0));
        *ax = base + amp * fade * sin(ph);
        if (t >= next - 1e-9) {
            printf("%.5f,%.5f,", t, *ax - base);
            print_row(t);
            next += 1.0 / 160.0;
            if (W.heli.crashed) break;
        }
        world_step(&W);
        sim_tick(&W);
        t += DT_MODEL;
    }
    return 0;
}

int main(int argc, char **argv)
{
    if (argc < 2) {
        fputs(k_usage, stderr);
        return 2;
    }
    if (strcmp(argv[1], "trim") == 0) return cmd_trim(argc, argv);
    if (strcmp(argv[1], "lin") == 0) return cmd_lin(argc, argv);
    if (strcmp(argv[1], "avail") == 0) return cmd_avail(argc, argv);
    if (strcmp(argv[1], "ceiling") == 0) return cmd_ceiling(argc, argv);
    if (strcmp(argv[1], "hovermass") == 0) return cmd_hovermass(argc, argv);
    if (strcmp(argv[1], "autorot") == 0) return cmd_autorot(argc, argv);
    if (strcmp(argv[1], "climb") == 0) return cmd_climb(argc, argv);
    if (strcmp(argv[1], "vrs") == 0) return cmd_vrs(argc, argv);
    if (strcmp(argv[1], "vrs_thrust") == 0) return cmd_vrs_thrust(argc, argv);
    if (strcmp(argv[1], "cut") == 0) return cmd_cut(argc, argv);
    if (strcmp(argv[1], "closed") == 0) return cmd_closed(argc, argv);
    if (strcmp(argv[1], "landing") == 0) return cmd_landing(argc, argv);
    if (strcmp(argv[1], "olsweep") == 0) return cmd_olsweep(argc, argv);
    if (strcmp(argv[1], "sweep") == 0) return cmd_sweep(argc, argv);
    fprintf(stderr, "unknown command %s\n", argv[1]);
    return 2;
}
