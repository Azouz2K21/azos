/**
 * @file sensors.c
 * @brief Sensor error models (see sensors.h, sim/noise_params.h and docs/design/noise-models.md).
 */
#include "sensors.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "noise_params.h"
#include "phys_params.h"
#include "world.h"

static const char *const k_group_names[NZ_COUNT] = {
    "imu", "ahrs", "air", "radalt", "gnss", "incept", "lvdt", "nr", "eng", "hyd", "btn", "vib", "mag", "tat"
};
static const char *const k_level_names[NZ_LEVELS] = { "off", "nominal", "high" };
/** Multiplier of each error category at each level. */
static const double k_level_gain[NZ_LEVELS][NZC_COUNT] = {
    { 0.0, 0.0, 0.0 },
    { 1.0, 1.0, 1.0 },
    { NZP_HIGH_RANDOM, NZP_HIGH_ENV, NZP_HIGH_CAL }
};
static const double k_vib_speed[NZP_VIB_POINTS] = NZP_VIB_SPEEDS;
static const double k_vib_level[NZP_VIB_POINTS] = NZP_VIB_LEVELS;
static const char *const k_pitot_modes[PF_COUNT] = { "none", "blocked", "blocked_sealed", "heater", "water" };
static const char *const k_static_modes[STF_COUNT] = { "none", "blocked" };
static const char *const k_tat_modes[TF_COUNT] = { "none", "heater", "open", "stuck" };
static const char *const k_mag_modes[MF_COUNT] = { "none", "stuck", "bias", "invalid" };
static const char *const k_imu_modes[IF_COUNT] = { "none", "status", "overtemp", "selftest" };

/* ---- Helpers -------------------------------------------------------------------------------- */

static double now(const world_t *w)
{
    return (double)w->us * PHYS_S_PER_US;
}

static double u11(nz_rng_t *r)
{
    return NZP_UNIFORM_SPAN * nz_uniform(r) - NZP_UNIFORM_SHIFT;
}

static double urange(nz_rng_t *r, double lo, double hi)
{
    return lo + (hi - lo) * nz_uniform(r);
}

static bool group_on(const world_t *w, nz_group_t g)
{
    return w->sens.cfg.level != NZ_OFF && w->sens.cfg.scale[g] > 0.0;
}

double sensors_gain(const world_t *w, nz_group_t g, nz_cat_t c)
{
    const noise_cfg_t *cfg = &w->sens.cfg;
    if (cfg->level >= NZ_LEVELS || g >= NZ_COUNT || c >= NZC_COUNT) {
        return 0.0;
    }
    return k_level_gain[cfg->level][c] * cfg->scale[g];
}

const char *sensors_level_name(uint8_t level)
{
    return (level < NZ_LEVELS) ? k_level_names[level] : "?";
}

const char *sensors_group_name(uint8_t g)
{
    return (g < NZ_COUNT) ? k_group_names[g] : "?";
}

/** Linear interpolation in the 4/rev vibration table. */
static double vib_table(double v)
{
    int i;
    if (v <= k_vib_speed[0]) {
        return k_vib_level[0];
    }
    for (i = 1; i < NZP_VIB_POINTS; i++) {
        if (v <= k_vib_speed[i]) {
            double f = (v - k_vib_speed[i - 1]) / (k_vib_speed[i] - k_vib_speed[i - 1]);
            return k_vib_level[i - 1] + f * (k_vib_level[i] - k_vib_level[i - 1]);
        }
    }
    return k_vib_level[NZP_VIB_POINTS - 1];
}

/** Outside air temperature at the aircraft, deg C. */
static double oat_c(const world_t *w)
{
    return (w->env.theta > 0.0) ? w->env.theta * NZP_ISA_T0_K - NZP_C_TO_K : w->env.oat;
}

/** 0 at lo, 1 at hi, clipped. */
static double ramp(double x, double lo, double hi)
{
    return nz_clip((x - lo) / (hi - lo), 0.0, 1.0);
}

/* ---- Unit constants, power-on and flight start ---------------------------------------------- */

/* The unit constants are drawn in one loop per count, and the draw order fixes their values
   for a seed: the arrays drawn in one loop have the same length. */
AZOS_STATIC_ASSERT((int)IMU_MIS_N == (int)IMU_CH_N && (int)SOFT_N == (int)IMU_CH_N, sens_draw_6);
AZOS_STATIC_ASSERT((int)HDG_DEV_N == (int)AX_N, sens_draw_3);
AZOS_STATIC_ASSERT(HAL_HYD == HAL_ENGINES, sens_draw_2);

static void draw_units(sens_lane_t *L, uint32_t seed, uint8_t lane)
{
    nz_rng_t r;
    int k;
    nz_seed(&r, nz_mix(seed, (uint64_t)NZP_SEED_TAG_UNIT + lane));
    for (k = 0; k < IMU_CH_N; k++) {
        L->u_imu_sf[k] = u11(&r);
        L->u_imu_mis[k] = u11(&r);
        L->u_imu_tc[k] = nz_gauss(&r);
        L->u_mag_soft[k] = nz_gauss(&r);
    }
    for (k = 0; k < HDG_DEV_N; k++) {
        L->u_ahrs_dev[k] = nz_gauss(&r);
        L->u_mag_hard[k] = nz_gauss(&r);
    }
    L->u_mount_gain = u11(&r);
    L->u_mount_phase = u11(&r);
    L->u_ahrs_k = u11(&r);
    L->u_ps_lag = u11(&r);
    L->u_ps_pe = nz_gauss(&r);
    L->u_ps_bias = nz_gauss(&r);
    L->u_ps_tc = nz_gauss(&r);
    L->u_dw_ps = nz_gauss(&r);
    L->u_dp0 = nz_gauss(&r);
    L->u_pt_pe = nz_gauss(&r);
    L->u_dw_v = nz_gauss(&r);
    L->u_tat_cal = nz_gauss(&r);
    L->u_ra_sf = nz_gauss(&r);
    L->u_ra_off = nz_gauss(&r);
    L->u_gn_lat = nz_uniform(&r);
    for (k = 0; k < (int)HAL_ENGINES; k++) {
        L->u_tot_tau[k] = u11(&r);
        L->u_tot_cal[k] = nz_gauss(&r);
        L->u_tot_cjc[k] = nz_gauss(&r);
        L->u_tq_off[k] = nz_gauss(&r);
        L->u_hyd_off[k] = nz_gauss(&r);
    }
    for (k = 0; k < INC_N; k++) {
        L->u_inc_off[k] = nz_gauss(&r);
    }
    L->u_bus_off = nz_gauss(&r);
    L->u_bay_rise = u11(&r);
    L->u_ps_side = nz_gauss(&r); /* drawn last: the constants above keep their values */
}

static void power_on(sens_lane_t *L, double t)
{
    int k;
    for (k = 0; k < IMU_CH_N; k++) {
        L->imu_to[k] = nz_gauss(&L->rng[NZ_IMU]);
        L->imu_lp[k].primed = false;
    }
    L->ahrs_lvl[AX_X] = nz_gauss(&L->rng[NZ_AHRS]);
    L->ahrs_lvl[AX_Y] = nz_gauss(&L->rng[NZ_AHRS]);
    L->ahrs_dyn[AX_X] = L->ahrs_dyn[AX_Y] = 0.0;
    for (k = 0; k < NZ_COUNT; k++) {
        L->next[k] = t; /* first sample at once */
    }
    L->imu_slow_next = t;
    L->air_primed = false;
    L->tot_primed = false;
    L->gn_pending = false;
    L->gn_fix = false;
    L->gn_epoch_seen = 0u;
    L->ra_drop_until = 0.0;
    L->gn_outage_until = 0.0;
    L->gn_next_outage = t + NZP_GNSS_OUTAGE_MEAN * -log(1.0 - nz_uniform(&L->rng[NZ_GNSS]));
    L->n_btn = 0u;
}

void sensors_init(world_t *w)
{
    sens_world_t *S = &w->sens;
    uint8_t i;
    int g;
    memset(S, 0, sizeof(*S));
    S->cfg.level = NZ_NOMINAL;
    S->cfg.seed = NZP_SEED_DEFAULT;
    for (g = 0; g < NZ_COUNT; g++) {
        S->cfg.scale[g] = 1.0;
    }
    for (i = 0; i < HAL_LANES; i++) {
        draw_units(&S->lane[i], S->cfg.seed, i);
    }
}

void sensors_set_seed(world_t *w, uint32_t seed)
{
    uint8_t i;
    w->sens.cfg.seed = seed;
    for (i = 0; i < HAL_LANES; i++) {
        draw_units(&w->sens.lane[i], seed, i);
    }
}

void sensors_flight(world_t *w, bool warm)
{
    sens_world_t *S = &w->sens;
    double t = now(w);
    double oat = oat_c(w);
    uint64_t run = nz_mix(S->cfg.seed, (uint64_t)NZP_SEED_TAG_RUN + w->resets);
    uint8_t i;
    int k;

    nz_seed(&S->rng, nz_mix(run, NZP_SEED_TAG_COMMON));
    S->vib_mod = 0.0;
    S->trem_f = 0.0;
    S->trem_mod = 0.0;
    for (k = 0; k < AX_N; k++) {
        S->gn_common[k] = nz_gauss(&S->rng); /* steady state */
    }
    S->gn_next_epoch = t;
    S->primed = false;
    for (i = 0; i < HAL_LANES; i++) {
        sens_lane_t *L = &S->lane[i];
        double rise = NZP_BAY_RISE_C + NZP_BAY_RISE_SPREAD_C * L->u_bay_rise;
        for (k = 0; k < NZ_COUNT; k++) {
            nz_seed(&L->rng[k], nz_mix(run, (uint64_t)i * NZ_COUNT + (uint64_t)k));
        }
        for (k = 0; k < IMU_CH_N; k++) {
            L->imu_bi[k] = nz_gauss(&L->rng[NZ_IMU]);
            L->imu_rrw[k] = 0.0;
            nz_biquad_lowpass(&L->imu_lp[k], NZP_IMU_FILTER_HZ, NZP_STEP_HZ);
        }
        for (k = 0; k < AX_N; k++) {
            L->ahrs_gm[k] = nz_gauss(&L->rng[NZ_AHRS]);
            L->gn_rx[k] = nz_gauss(&L->rng[NZ_GNSS]);
            L->gn_mp[k] = nz_gauss(&L->rng[NZ_GNSS]);
            L->mag_elec[k] = nz_gauss(&L->rng[NZ_MAG]);
        }
        L->dw_ps = nz_gauss(&L->rng[NZ_AIR]);
        L->dw_v = nz_gauss(&L->rng[NZ_AIR]);
        L->water = 0.0;
        L->ice = 0.0;
        L->overtemp = 0.0;
        L->f_pitot = PF_NONE;
        L->f_static = STF_NONE;
        L->f_tat = TF_NONE;
        L->f_mag = MF_NONE;
        L->f_imu = IF_NONE;
        L->powered = w->lane[i].powered;
        L->t_bay = warm ? oat + rise : oat;
        L->t_imu = warm ? L->t_bay + NZP_IMU_SELF_HEAT_C : oat;
        L->next_thermal = t;
        memset(L->emi_until, 0, sizeof(L->emi_until));
        power_on(L, t);
    }
}

void sensors_power(world_t *w, uint8_t lane, bool on)
{
    sens_lane_t *L;
    if (lane >= HAL_LANES) {
        return;
    }
    L = &w->sens.lane[lane];
    if (on && !L->powered) {
        power_on(L, now(w));
    }
    L->powered = on;
}

/* ---- Shared environment ---------------------------------------------------------------------- */

void sensors_common(world_t *w)
{
    sens_world_t *S = &w->sens;
    const heli_t *h = &w->heli;
    double t = now(w);
    double dt = 1.0 / NZP_STEP_HZ;
    double nr = heli_nr(h);
    double kv = sensors_gain(w, NZ_VIB, NZC_ENV);
    double kt = sensors_gain(w, NZ_INCEPT, NZC_ENV);
    double cp = cos(h->psi), sp = sin(h->psi);

    S->t = t;
    S->rotor_az = fmod(S->rotor_az + h->omega * dt, PHYS_TWO_PI);
    S->s1 = sin(S->rotor_az);
    S->c1 = cos(S->rotor_az);
    S->s4 = sin(NZP_BLADES * S->rotor_az);
    S->c4 = cos(NZP_BLADES * S->rotor_az);
    S->s8 = sin(NZP_HARM2 * NZP_BLADES * S->rotor_az);
    S->c8 = cos(NZP_HARM2 * NZP_BLADES * S->rotor_az);
    S->a4 = 0.0;
    S->a1 = 0.0;
    if (kv > 0.0 && nr > NZP_VIB_NR_MIN) {
        double r = nr / NZP_VIB_NR_REF;
        double base = h->wow ? NZP_VIB_GROUND_G : vib_table(h->tas);
        S->vib_mod = nz_gm(S->vib_mod, 1.0, NZP_VIB_MOD_TAU, dt, &S->rng);
        S->a4 = kv * base * r * r * fmax(0.0, 1.0 + NZP_VIB_MOD_SIGMA * S->vib_mod);
        S->a1 = kv * r * r;
    }
    if (kt > 0.0) {
        double f;
        S->trem_f = nz_gm(S->trem_f, 1.0, NZP_TREMOR_HZ_TAU, dt, &S->rng);
        S->trem_mod = nz_gm(S->trem_mod, 1.0, NZP_TREMOR_MOD_TAU, dt, &S->rng);
        f = nz_clip(NZP_TREMOR_HZ + NZP_TREMOR_HZ_SIGMA * S->trem_f, NZP_TREMOR_HZ_MIN, NZP_TREMOR_HZ_MAX);
        S->trem_ph = fmod(S->trem_ph + PHYS_TWO_PI * f * dt, PHYS_TWO_PI);
    }
    /* airspeed along the body axes and sideslip */
    {
        double ct = cos(h->theta), st = sin(h->theta), cf = cos(h->phi), sf = sin(h->phi);
        double wx = ct * cp * h->wind[AX_X] + ct * sp * h->wind[AX_Y] - st * h->wind[AX_Z];
        double wy = (sf * st * cp - cf * sp) * h->wind[AX_X] + (sf * st * sp + cf * cp) * h->wind[AX_Y] +
                    sf * ct * h->wind[AX_Z];
        double vair;
        S->uair = h->vel[AX_X] - wx;
        vair = h->vel[AX_Y] - wy;
        S->beta = atan2(vair, fmax(fabs(S->uair), 1.0));
    }
    /* visible moisture: in cloud (above the cloud base with enough cover) or in rain */
    S->moisture = (w->env.rain > NZP_ICE_RAIN) ||
                  (w->env.cloud_cover > NZP_ICE_CLOUD && heli_height(h) >= w->env.cloud_base);
    /* horizontal acceleration for the AHRS erection errors */
    if (!S->primed) {
        S->vel_prev[AX_X] = h->vel_ned[AX_X];
        S->vel_prev[AX_Y] = h->vel_ned[AX_Y];
        S->ah[AX_X] = S->ah[AX_Y] = 0.0;
        S->primed = true;
    } else {
        double an = (h->vel_ned[AX_X] - S->vel_prev[AX_X]) / dt;
        double ae = (h->vel_ned[AX_Y] - S->vel_prev[AX_Y]) / dt;
        S->vel_prev[AX_X] = h->vel_ned[AX_X];
        S->vel_prev[AX_Y] = h->vel_ned[AX_Y];
        S->ah[AX_X] = nz_lag(S->ah[AX_X], cp * an + sp * ae, NZP_AHRS_ACC_TAU, dt);
        S->ah[AX_Y] = nz_lag(S->ah[AX_Y], -sp * an + cp * ae, NZP_AHRS_ACC_TAU, dt);
    }
    /* GNSS epochs on the satellite time scale: all receivers sample the same instants */
    if (t >= S->gn_next_epoch) {
        int k;
        S->gn_epoch++;
        S->gn_epoch_t = t;
        S->gn_next_epoch += NZP_GNSS_EPOCH;
        if (S->gn_next_epoch <= t) {
            S->gn_next_epoch = t + NZP_GNSS_EPOCH;
        }
        for (k = 0; k < AX_N; k++) {
            S->gn_common[k] = nz_gm(S->gn_common[k], 1.0, NZP_GNSS_COMMON_TAU, NZP_GNSS_EPOCH, &S->rng);
        }
        S->gn_truth[GN_TRUTH_POS + AX_X] = h->pos[AX_X];
        S->gn_truth[GN_TRUTH_POS + AX_Y] = h->pos[AX_Y];
        S->gn_truth[GN_TRUTH_POS + AX_Z] = w->env.elev + heli_height(h);
        S->gn_truth[GN_TRUTH_VEL + AX_X] = h->vel_ned[AX_X];
        S->gn_truth[GN_TRUTH_VEL + AX_Y] = h->vel_ned[AX_Y];
        S->gn_truth[GN_TRUTH_VEL + AX_Z] = h->vel_ned[AX_Z];
        S->gn_agl = heli_height(h) - world_ground(w, h->pos[AX_X], h->pos[AX_Y]);
        world_mag_update(w); /* grid convergence, magnetic field and variation where the aircraft is */
    }
}

/* ---- IMU ------------------------------------------------------------------------------------- */

static void imu_model(world_t *w, uint8_t i, double t)
{
    const sens_world_t *S = &w->sens;
    sens_lane_t *L = &w->sens.lane[i];
    hal_sitl_io_t *io = &w->lane[i].io;
    const heli_t *h = &w->heli;
    double kr = sensors_gain(w, NZ_IMU, NZC_RANDOM);
    double kc = sensors_gain(w, NZ_IMU, NZC_CAL);
    bool on = group_on(w, NZ_IMU);
    double x[IMU_CH_N] = { h->p, h->q, h->r, h->acc[AX_X], h->acc[AX_Y], h->acc[AX_Z] };
    double y[IMU_CH_N];
    double dt = 1.0 / NZP_STEP_HZ;
    uint16_t status = 0u;
    double temp;
    int k;

    /* thermal state of the bay and the IMU */
    if (t >= L->next_thermal) {
        double oat = oat_c(w);
        double rise = NZP_BAY_RISE_C + NZP_BAY_RISE_SPREAD_C * L->u_bay_rise;
        L->t_bay = nz_lag(L->t_bay, L->powered ? oat + rise : oat, NZP_BAY_TAU, NZP_THERMAL_DT);
        L->t_imu = nz_lag(L->t_imu, L->t_bay + (L->powered ? NZP_IMU_SELF_HEAT_C : 0.0), NZP_IMU_TAU,
                          NZP_THERMAL_DT);
        L->next_thermal = t + NZP_THERMAL_DT;
    }
    if (L->f_imu == IF_OVERTEMP) {
        L->overtemp += NZP_IMU_OVERTEMP_RATE * dt;
    }
    temp = L->t_imu + L->overtemp;

    /* slow bias processes */
    if (t >= L->imu_slow_next) {
        for (k = 0; k < IMU_CH_N; k++) {
            L->imu_bi[k] = nz_gm(L->imu_bi[k], 1.0, (k < IMU_AX) ? NZP_GYRO_BI_TAU : NZP_ACC_BI_TAU,
                                 NZP_IMU_SLOW_DT, &L->rng[NZ_IMU]);
            L->imu_rrw[k] = nz_rw(L->imu_rrw[k], 1.0, NZP_IMU_SLOW_DT, &L->rng[NZ_IMU]);
        }
        L->imu_slow_next = t + NZP_IMU_SLOW_DT;
    }

    /* rotor vibration through this lane's mount */
    if (S->a4 > 0.0 || S->a1 > 0.0) {
        double g = 1.0 + NZP_MOUNT_GAIN_SPREAD * L->u_mount_gain;
        double ph = NZP_MOUNT_PHASE_SPREAD * L->u_mount_phase;
        /* The 8/rev phase is twice the 4/rev phase. */
        double cph = cos(ph), sph = sin(ph), c2 = cos(2.0 * ph), s2 = sin(2.0 * ph); /* rules: allow MAGIC -- 8/rev */
        double s4 = S->s4 * cph + S->c4 * sph, c4 = S->c4 * cph - S->s4 * sph; /* 4/rev at the mount */
        double s8 = S->s8 * c2 + S->c8 * s2, c8 = S->c8 * c2 - S->s8 * s2;     /* 8/rev at the mount */
        double a = S->a4 * NZP_G * g;
        double cx = cos(NZP_VIB_X_PHASE), sx = sin(NZP_VIB_X_PHASE);
        double cy = cos(NZP_VIB_Y_PHASE), sy = sin(NZP_VIB_Y_PHASE);
        double ang = S->a4 / NZP_VIB_ANG_REF_G * g;
        x[IMU_AZ] += a * (s4 + NZP_VIB_8REV_RATIO * s8) + S->a1 * NZP_VIB_1REV_Z_G * NZP_G * S->c1;
        x[IMU_AX] += a * NZP_VIB_X_RATIO * ((s4 * cx + c4 * sx) + NZP_VIB_8REV_RATIO * (s8 * cx + c8 * sx));
        x[IMU_AY] += a * NZP_VIB_Y_RATIO * ((s4 * cy + c4 * sy) + NZP_VIB_8REV_RATIO * (s8 * cy + c8 * sy)) +
                S->a1 * NZP_VIB_1REV_Y_G * NZP_G * S->s1;
        x[IMU_P] += ang * NZP_VIB_ANG_PQ * (s4 * cy + c4 * sy);
        x[IMU_Q] += ang * NZP_VIB_ANG_PQ * (s4 * cx + c4 * sx);
        x[IMU_R] += ang * NZP_VIB_ANG_R * c4;
    }

    /* scale factor, misalignment, biases, white noise */
    for (k = 0; k < IMU_CH_N; k++) {
        int b = (k < IMU_AX) ? IMU_P : IMU_AX; /* first channel of the triad */
        double sf = (k < IMU_AX) ? NZP_GYRO_SF : NZP_ACC_SF;
        double mis = (k < IMU_AX) ? NZP_GYRO_MIS : NZP_ACC_MIS;
        double bi = ((k < IMU_AX) ? NZP_GYRO_BI : NZP_ACC_BI) / NZP_ALLAN_GM_PEAK;
        double rrw = (k < IMU_AX) ? NZP_GYRO_RRW : 0.0;
        double to = (k < IMU_AX) ? NZP_GYRO_TURNON : NZP_ACC_TURNON;
        double tc = (k < IMU_AX) ? NZP_GYRO_TC : NZP_ACC_TC;
        double arw = (k < IMU_AX) ? NZP_GYRO_ARW : NZP_ACC_VRW;
        int a1 = b + (k - b + 1) % AX_N, a2 = b + (k - b + AX_N - 1) % AX_N; /* the two other axes */
        double v = x[k] * (1.0 + kc * sf * L->u_imu_sf[k]) +
                   kc * mis * (L->u_imu_mis[(IMU_MIS_PER_AXIS * (k - b)) % IMU_MIS_N] * x[a1] +
                               L->u_imu_mis[(IMU_MIS_PER_AXIS * (k - b) + 1) % IMU_MIS_N] * x[a2]);
        v += kc * (to * L->imu_to[k] + tc * L->u_imu_tc[k] * (temp - NZP_T_CAL_C));
        v += kr * (bi * L->imu_bi[k] + rrw * L->imu_rrw[k]);
        v += kr * nz_white_sigma(arw, NZP_STEP_HZ) * nz_gauss(&L->rng[NZ_IMU]);
        y[k] = nz_biquad_run(&L->imu_lp[k], v); /* the IMU's internal anti-aliasing filter */
    }
    if (!on) {
        for (k = 0; k < IMU_CH_N; k++) {
            y[k] = x[k];
        }
    }
    for (k = 0; k < IMU_CH_N; k++) {
        double range = (k < IMU_AX) ? NZP_GYRO_RANGE : NZP_ACC_RANGE;
        if (fabs(y[k]) > range) {
            status |= (k < IMU_AX) ? HAL_IMU_ST_GYRO_SAT : HAL_IMU_ST_ACC_SAT;
            y[k] = nz_clip(y[k], -range, range);
        }
        if (on) {
            y[k] = nz_quant(y[k], (k < IMU_AX) ? NZP_GYRO_LSB : NZP_ACC_LSB);
        }
    }
    if (temp > NZP_IMU_TEMP_MAX || temp < NZP_IMU_TEMP_MIN) {
        status |= HAL_IMU_ST_TEMP;
    }
    if (L->f_imu == IF_STATUS) {
        status |= HAL_IMU_ST_BIT_FAIL;
    }
    io->imu.p = (float)y[IMU_P];
    io->imu.q = (float)y[IMU_Q];
    io->imu.r = (float)y[IMU_R];
    io->imu.ax = (float)y[IMU_AX];
    io->imu.ay = (float)y[IMU_AY];
    io->imu.az = (float)y[IMU_AZ];
    io->imu.temp = (float)nz_quant(temp, NZP_IMU_TEMP_LSB);
    io->imu.status = status;
    io->imu.self_test = (L->f_imu == IF_SELFTEST) ? HAL_IMU_ST_FAIL : HAL_IMU_ST_PASS;
    io->imu_ok = true;
}

/* ---- AHRS ------------------------------------------------------------------------------------ */

static void ahrs_model(world_t *w, uint8_t i, double t)
{
    const sens_world_t *S = &w->sens;
    sens_lane_t *L = &w->sens.lane[i];
    hal_sitl_io_t *io = &w->lane[i].io;
    const heli_t *h = &w->heli;
    if (!group_on(w, NZ_AHRS)) {
        L->ahrs_out.phi = (float)h->phi;
        L->ahrs_out.theta = (float)h->theta;
        /* true heading: the simulator's heading plus the grid convergence at the aircraft */
        L->ahrs_out.psi = (float)fmod(fmod(h->psi + w->geo_conv, PHYS_TWO_PI) + PHYS_TWO_PI, PHYS_TWO_PI);
    } else if (t >= L->next[NZ_AHRS]) {
        double dt = 1.0 / NZP_AHRS_HZ;
        double kr = sensors_gain(w, NZ_AHRS, NZC_RANDOM);
        double kc = sensors_gain(w, NZ_AHRS, NZC_CAL);
        double ke = sensors_gain(w, NZ_AHRS, NZC_ENV);
        double k = NZP_AHRS_DYN_K * (1.0 + NZP_AHRS_DYN_SPREAD * L->u_ahrs_k);
        double phi, theta, psi;
        nz_rng_t *r = &L->rng[NZ_AHRS];
        L->ahrs_gm[AX_X] = nz_gm(L->ahrs_gm[AX_X], 1.0, NZP_AHRS_GM_TAU, dt, r);
        L->ahrs_gm[AX_Y] = nz_gm(L->ahrs_gm[AX_Y], 1.0, NZP_AHRS_GM_TAU, dt, r);
        L->ahrs_gm[AX_Z] = nz_gm(L->ahrs_gm[AX_Z], 1.0, NZP_AHRS_MAG_TAU, dt, r);
        L->ahrs_dyn[AX_X] = nz_lag(L->ahrs_dyn[AX_X], k * S->ah[AX_Y] / NZP_G, NZP_AHRS_DYN_TAU, dt);
        L->ahrs_dyn[AX_Y] = nz_lag(L->ahrs_dyn[AX_Y], k * S->ah[AX_X] / NZP_G, NZP_AHRS_DYN_TAU, dt);
        phi = h->phi + kc * (NZP_AHRS_LEVEL * L->ahrs_lvl[AX_X] + L->ahrs_dyn[AX_X]) +
              kr * (NZP_AHRS_GM * L->ahrs_gm[AX_X] + NZP_AHRS_WHITE * nz_gauss(r));
        theta = h->theta + kc * (NZP_AHRS_LEVEL * L->ahrs_lvl[AX_Y] + L->ahrs_dyn[AX_Y]) +
                kr * (NZP_AHRS_GM * L->ahrs_gm[AX_Y] + NZP_AHRS_WHITE * nz_gauss(r));
        psi = h->psi + w->geo_conv +
              kc * (NZP_AHRS_DEV_A * L->u_ahrs_dev[HDG_DEV_A] +
                    NZP_AHRS_DEV_BC * (L->u_ahrs_dev[HDG_DEV_B] * sin(h->psi) +
                                       L->u_ahrs_dev[HDG_DEV_C] * cos(h->psi))) +
              ke * NZP_AHRS_MAG_GM * L->ahrs_gm[AX_Z] + kr * NZP_AHRS_HDG_WHITE * nz_gauss(r);
        L->ahrs_out.phi = (float)nz_quant(phi, NZP_AHRS_LSB);
        L->ahrs_out.theta = (float)nz_quant(theta, NZP_AHRS_LSB);
        L->ahrs_out.psi =
            (float)fmod(fmod(nz_quant(psi, NZP_AHRS_LSB), PHYS_TWO_PI) + PHYS_TWO_PI, PHYS_TWO_PI);
        L->next[NZ_AHRS] += dt;
        if (L->next[NZ_AHRS] <= t) {
            L->next[NZ_AHRS] = t + dt * nz_uniform(r); /* resynchronise after a pause */
        }
    }
    io->ahrs = L->ahrs_out;
    io->ahrs_ok = true;
}

/* ---- Pitot-static, air temperature and probe heaters ----------------------------------------- */

void sensors_air_offset(hal_air_t *air, double d)
{
    double rho = NZP_RHO0 * air->p_static / NZP_P0;
    double qc = (double)air->p_total - (double)air->p_static;
    double v = sqrt(fmax(qc, 0.0) / (NZP_HALF * NZP_RHO0)) + d;
    double ps = (double)air->p_static - d * rho * NZP_G;
    air->p_static = (float)ps;
    air->p_total = (float)(ps + NZP_HALF * NZP_RHO0 * v * fabs(v));
}

void sensors_air_hardover(hal_air_t *air)
{
    air->p_static = (float)((double)air->p_static * (1.0 - NZP_AIR_HO_DH * NZP_RHO0 * NZP_G / NZP_P0));
    air->p_total = (float)((double)air->p_static + NZP_HALF * NZP_RHO0 * NZP_AIR_HO_V * NZP_AIR_HO_V);
}

static void air_model(world_t *w, uint8_t i, double t)
{
    const sens_world_t *S = &w->sens;
    sens_lane_t *L = &w->sens.lane[i];
    hal_sitl_io_t *io = &w->lane[i].io;
    const heli_t *h = &w->heli;
    double dt = 1.0 / NZP_AIR_HZ;
    bool on = group_on(w, NZ_AIR), tat_on = group_on(w, NZ_TAT);
    double kr = sensors_gain(w, NZ_AIR, NZC_RANDOM), kc = sensors_gain(w, NZ_AIR, NZC_CAL);
    double ke = sensors_gain(w, NZ_AIR, NZC_ENV);
    double tr = sensors_gain(w, NZ_TAT, NZC_RANDOM), tc = sensors_gain(w, NZ_TAT, NZC_CAL);
    nz_rng_t *r = &L->rng[NZ_AIR];
    double p = NZP_P0 * ((w->env.delta > 0.0) ? w->env.delta : 1.0);
    double tk = NZP_ISA_T0_K * ((w->env.theta > 0.0) ? w->env.theta : 1.0);
    double a = sqrt(NZP_GAMMA * NZP_R_AIR * tk);
    double nr = heli_nr(h);
    double dw = 0.0, vp, mach, qc, dps, ps_port, pt_port, ps, dp, tat;
    bool heater = L->powered && L->f_pitot != PF_HEATER;
    bool tat_heater = L->powered && L->f_tat != TF_HEATER;
    bool icing = S->moisture && (tk - NZP_C_TO_K) < NZP_ICE_SAT_C;

    if (t < L->next[NZ_AIR] && L->air_primed) {
        io->air = L->air_out;
        io->air_ok = true;
        return;
    }
    L->next[NZ_AIR] = (L->next[NZ_AIR] + dt > t) ? L->next[NZ_AIR] + dt : t + dt;

    if (nr > NZP_DW_NR && h->tas < NZP_DW_SPEED) {
        double f = 1.0 - h->tas / NZP_DW_SPEED, rr = nr / NZP_VIB_NR_REF;
        dw = f * f * rr * rr;
    }
    L->dw_ps = nz_gm(L->dw_ps, 1.0, NZP_DW_PS_TAU, dt, r);
    L->dw_v = nz_gm(L->dw_v, 1.0, NZP_DW_V_TAU, dt, r);
    L->water = nz_gm(L->water, 1.0, NZP_WATER_TAU, dt, r);
    L->ice = nz_clip(L->ice + ((icing && !heater) ? NZP_ICE_RATE : -NZP_ICE_MELT) * dt, 0.0, 1.0);

    /* pressures at the probe and the ports (compressible: Saint-Venant) */
    vp = S->uair * (1.0 + kc * NZP_PITOT_PE * L->u_pt_pe) + ke * dw * (NZP_DW_V_BIAS * L->u_dw_v + NZP_DW_V_GM * L->dw_v);
    mach = fmax(vp, 0.0) / a;
    qc = p * (pow(1.0 + NZP_ST_A * mach * mach, NZP_ST_E) - 1.0);
    dps = qc * kc * (NZP_PS_PE * L->u_ps_pe + NZP_PS_BETA * L->u_ps_side * S->beta) +
          ke * dw * (NZP_DW_PS_BIAS * L->u_dw_ps + NZP_DW_PS_GM * L->dw_ps);
    ps_port = p + dps;
    pt_port = ps_port + (1.0 - L->ice) * qc;
    if (L->f_pitot == PF_WATER) {
        pt_port += NZP_WATER_GM * L->water;
    }
    if (!L->air_primed) {
        L->ps_line = ps_port;
        L->pt_line = pt_port;
        L->tat_f = tk * (1.0 + NZP_ST_A * NZP_TAT_RECOVERY * mach * mach) - NZP_C_TO_K;
        L->air_primed = true;
    }
    /* pneumatic lines, blockages */
    if (L->f_static == STF_BLOCKED) {
        if (L->f_static_new) {
            L->ps_frozen = L->ps_line;
            L->f_static_new = false;
        }
        L->ps_line = L->ps_frozen;
    } else {
        L->ps_line = nz_lag(L->ps_line, ps_port, on ? NZP_PS_LAG + NZP_PS_LAG_SPREAD * L->u_ps_lag : 0.0, dt);
    }
    if (L->f_pitot == PF_BLOCKED_SEALED) {
        if (L->f_pitot_new) {
            L->pt_frozen = L->pt_line;
            L->f_pitot_new = false;
        }
        L->pt_line = L->pt_frozen;
    } else if (L->f_pitot == PF_BLOCKED) {
        L->pt_line = nz_lag(L->pt_line, L->ps_line, NZP_BLOCK_TAU, dt); /* drain open: bleeds to static */
    } else {
        double lag = (L->f_pitot == PF_WATER) ? NZP_WATER_LAG : (on ? NZP_PT_LAG : 0.0);
        L->pt_line = nz_lag(L->pt_line, pt_port, lag, dt);
    }
    /* transducers */
    ps = L->ps_line + kc * (NZP_PS_BIAS * L->u_ps_bias + NZP_PS_TC * L->u_ps_tc * (L->t_bay - NZP_T_CAL_C)) +
         kr * NZP_PS_WHITE * nz_gauss(r);
    dp = (L->pt_line - L->ps_line) + kc * NZP_DP_OFFSET * L->u_dp0 + kr * NZP_DP_WHITE * nz_gauss(r);
    L->air_out.p_static = (float)(on ? nz_quant(ps, NZP_P_LSB) : ps);
    L->air_out.p_total = (float)(on ? nz_quant(ps + dp, NZP_P_LSB) : ps + dp);
    L->air_out.pitot_heat_a = (float)(heater ? fmax(0.0, NZP_PITOT_HEAT_A + kr * NZP_HEAT_WHITE_A * nz_gauss(r)) : 0.0);
    L->air_out.tat_heat_a = (float)(tat_heater ? fmax(0.0, NZP_TAT_HEAT_A + tr * NZP_HEAT_WHITE_A * nz_gauss(r)) : 0.0);

    /* total air temperature probe */
    {
        double m_true = h->tas / a;
        double target = tk * (1.0 + NZP_ST_A * NZP_TAT_RECOVERY * m_true * m_true) - NZP_C_TO_K;
        if (tat_heater && tat_on) {
            target += NZP_TAT_DHE_C * fmax(0.0, 1.0 - m_true / NZP_TAT_DHE_MACH);
        }
        if (!tat_heater && icing) {
            target = NZP_TAT_ICE_C;
        }
        L->tat_f = nz_lag(L->tat_f, target, tat_on ? NZP_TAT_LAG : 0.0, dt);
        tat = L->tat_f + tc * NZP_TAT_CAL * L->u_tat_cal + tr * NZP_TAT_WHITE * nz_gauss(&L->rng[NZ_TAT]);
        if (tat_on) {
            tat = nz_quant(tat, NZP_TAT_LSB);
        }
        if (L->f_tat == TF_OPEN) {
            tat = NZP_TAT_OPEN_C;
        } else if (L->f_tat == TF_STUCK) {
            if (L->f_tat_new) {
                L->tat_frozen = L->air_out.tat;
                L->f_tat_new = false;
            }
            tat = L->tat_frozen;
        }
        L->air_out.tat = (float)tat;
    }
    /* computed fields are filled by the flight computer from the raw pressures */
    L->air_out.ias = 0.0f;
    L->air_out.baro_alt = 0.0f;
    L->air_out.baro_rate = 0.0f;
    io->air = L->air_out;
    io->air_ok = true;
}

/* ---- Magnetometer ---------------------------------------------------------------------------- */

static void mag_model(world_t *w, uint8_t i, double t)
{
    const sens_world_t *S = &w->sens;
    sens_lane_t *L = &w->sens.lane[i];
    hal_sitl_io_t *io = &w->lane[i].io;
    const heli_t *h = &w->heli;
    bool on = group_on(w, NZ_MAG);
    if (!on || t >= L->next[NZ_MAG]) {
        double dt = 1.0 / NZP_MAG_HZ;
        double kr = sensors_gain(w, NZ_MAG, NZC_RANDOM), kc = sensors_gain(w, NZ_MAG, NZC_CAL);
        double ke = sensors_gain(w, NZ_MAG, NZC_ENV);
        const double *bn = w->mag_ned; /* the Earth's field at the aircraft (WMM2025), simulator axes */
        double cf = cos(h->phi), sf = sin(h->phi), ct = cos(h->theta), st = sin(h->theta);
        double cp = cos(h->psi), sp = sin(h->psi);
        double c[AX_N][AX_N] = { { ct * cp, ct * sp, -st },
                                 { sf * st * cp - cf * sp, sf * st * sp + cf * cp, sf * ct },
                                 { cf * st * cp + sf * sp, cf * st * sp - sf * cp, cf * ct } };
        double b[AX_N], m[AX_N];
        const double *u = L->u_mag_soft;
        double soft[AX_N][AX_N] = { { u[SOFT_XX], u[SOFT_XY], u[SOFT_XZ] },
                                    { u[SOFT_XY], u[SOFT_YY], u[SOFT_YZ] },
                                    { u[SOFT_XZ], u[SOFT_YZ], u[SOFT_ZZ] } };
        int k, j;
        nz_rng_t *r = &L->rng[NZ_MAG];
        for (k = 0; k < AX_N; k++) {
            b[k] = c[k][AX_X] * bn[AX_X] + c[k][AX_Y] * bn[AX_Y] + c[k][AX_Z] * bn[AX_Z];
        }
        for (k = 0; k < AX_N; k++) {
            m[k] = b[k];
            for (j = 0; j < AX_N; j++) {
                m[k] += kc * NZP_MAG_SOFT * soft[k][j] * b[j];
            }
            m[k] += kc * NZP_MAG_HARD * L->u_mag_hard[k];
            L->mag_elec[k] = nz_gm(L->mag_elec[k], 1.0, NZP_MAG_ELEC_TAU, dt, r);
            m[k] += ke * NZP_MAG_ELEC * L->mag_elec[k] + kr * NZP_MAG_WHITE * nz_gauss(r);
        }
        /* rotor (1/rev) and the pitot heater current (compensated at its nominal value) */
        m[AX_X] += ke * NZP_MAG_ROTOR * S->a1 * S->s1;
        m[AX_Y] += ke * NZP_MAG_ROTOR * S->a1 * S->c1;
        m[AX_Z] += ke * NZP_MAG_HEATER_NT * ((double)L->air_out.pitot_heat_a - NZP_PITOT_HEAT_A);
        if (L->f_mag == MF_BIAS) {
            m[AX_X] += NZP_MAG_BIAS_FAULT;
            m[AX_Y] += NZP_MAG_BIAS_FAULT;
        }
        L->mag_out.bx = (float)(on ? nz_quant(m[AX_X], NZP_MAG_LSB) : m[AX_X]);
        L->mag_out.by = (float)(on ? nz_quant(m[AX_Y], NZP_MAG_LSB) : m[AX_Y]);
        L->mag_out.bz = (float)(on ? nz_quant(m[AX_Z], NZP_MAG_LSB) : m[AX_Z]);
        if (L->f_mag == MF_STUCK) {
            if (L->f_mag_new) {
                L->mag_frozen = io->mag;
                L->f_mag_new = false;
            }
            L->mag_out = L->mag_frozen;
        }
        L->next[NZ_MAG] = (L->next[NZ_MAG] + dt > t) ? L->next[NZ_MAG] + dt : t + dt;
    }
    io->mag = L->mag_out;
    io->mag_ok = (L->f_mag != MF_INVALID);
}

/* ---- Radar altimeter ------------------------------------------------------------------------- */

static void radalt_model(world_t *w, uint8_t i, double t)
{
    sens_lane_t *L = &w->sens.lane[i];
    hal_sitl_io_t *io = &w->lane[i].io;
    const heli_t *h = &w->heli;
    double alt = heli_height(h) - world_ground(w, h->pos[AX_X], h->pos[AX_Y]); /* above the terrain */
    double cc = cos(h->phi) * cos(h->theta);
    double hr = fmax(0.0, (alt - NZP_RA_SKID) / ((cc > NZP_RA_COS_MIN) ? cc : NZP_RA_COS_MIN));
    double att = fmax(fabs(h->phi), fabs(h->theta));
    bool track = hr < NZP_RA_MAX && att < NZP_RA_ATT_MAX;
    if (!group_on(w, NZ_RADALT)) {
        L->ra_out.height = (float)hr;
        L->ra_ok = track;
    } else if (t >= L->next[NZ_RADALT]) {
        double dt = 1.0 / NZP_RA_HZ;
        double kr = sensors_gain(w, NZ_RADALT, NZC_RANDOM), kc = sensors_gain(w, NZ_RADALT, NZC_CAL);
        double ke = sensors_gain(w, NZ_RADALT, NZC_ENV);
        nz_rng_t *r = &L->rng[NZ_RADALT];
        double sev = fmax(ramp(hr, NZP_RA_DROP_H, NZP_RA_MAX), ramp(att, NZP_RA_DROP_ATT, NZP_RA_ATT_MAX));
        double m = hr * (1.0 + kc * NZP_RA_SF * L->u_ra_sf) + kc * NZP_RA_OFFSET * L->u_ra_off +
                   kr * (NZP_RA_WHITE0 + NZP_RA_WHITE_K * hr) * nz_gauss(r);
        if (t >= L->ra_drop_until && sev > 0.0 && nz_chance(r, ke * NZP_RA_DROP_RATE * sev * dt)) {
            L->ra_drop_until = t + urange(r, NZP_RA_DROP_MIN, NZP_RA_DROP_MAX);
        }
        L->ra_out.height = (float)fmax(0.0, nz_quant(m, NZP_RA_LSB));
        L->ra_ok = track && t >= L->ra_drop_until;
        L->next[NZ_RADALT] = (L->next[NZ_RADALT] + dt > t) ? L->next[NZ_RADALT] + dt : t + dt;
    }
    io->radalt = L->ra_out;
    io->radalt_ok = L->ra_ok;
}

/* ---- GNSS ------------------------------------------------------------------------------------ */

static void gnss_model(world_t *w, uint8_t i, double t)
{
    const sens_world_t *S = &w->sens;
    sens_lane_t *L = &w->sens.lane[i];
    hal_sitl_io_t *io = &w->lane[i].io;
    bool on = group_on(w, NZ_GNSS);
    double kr = sensors_gain(w, NZ_GNSS, NZC_RANDOM), ke = sensors_gain(w, NZ_GNSS, NZC_ENV);
    nz_rng_t *r = &L->rng[NZ_GNSS];
    if (L->gn_epoch_seen != S->gn_epoch) {
        double mp = ke * fmax(0.0, 1.0 - S->gn_agl / NZP_GNSS_MP_HEIGHT);
        double sh[AX_N] = { NZP_GNSS_RX_H, NZP_GNSS_RX_H, NZP_GNSS_RX_V };
        double sc[AX_N] = { NZP_GNSS_COMMON_H, NZP_GNSS_COMMON_H, NZP_GNSS_COMMON_V };
        double sw[AX_N] = { NZP_GNSS_WHITE_H, NZP_GNSS_WHITE_H, NZP_GNSS_WHITE_V };
        double sm[AX_N] = { NZP_GNSS_MP_H, NZP_GNSS_MP_H, NZP_GNSS_MP_V };
        double sv[AX_N] = { NZP_GNSS_VEL_H, NZP_GNSS_VEL_H, NZP_GNSS_VEL_V };
        double pos[AX_N], vel[AX_N];
        int k;
        L->gn_epoch_seen = S->gn_epoch;
        for (k = 0; k < AX_N; k++) {
            L->gn_rx[k] = nz_gm(L->gn_rx[k], 1.0, NZP_GNSS_RX_TAU, NZP_GNSS_EPOCH, r);
            L->gn_mp[k] = nz_gm(L->gn_mp[k], 1.0, NZP_GNSS_MP_TAU, NZP_GNSS_EPOCH, r);
            pos[k] = S->gn_truth[GN_TRUTH_POS + k] +
                     kr * (sc[k] * S->gn_common[k] + sh[k] * L->gn_rx[k] + sw[k] * nz_gauss(r)) +
                     mp * sm[k] * L->gn_mp[k];
            vel[k] = S->gn_truth[GN_TRUTH_VEL + k] + kr * sv[k] * nz_gauss(r) + mp * NZP_GNSS_MP_VEL * nz_gauss(r);
            if (on) {
                pos[k] = nz_quant(pos[k], NZP_GNSS_POS_LSB);
            }
        }
        /* the receiver gives WGS-84 latitude and longitude and the velocity along true north and
           east: the simulator's frame turned by the grid convergence at the aircraft */
        L->gn_pend.pos = world_geo(w, pos[AX_X], pos[AX_Y]);
        L->gn_pend.alt = (float)pos[AX_Z];
        L->gn_pend.vel_n = (float)(vel[AX_X] * cos(w->geo_conv) - vel[AX_Y] * sin(w->geo_conv));
        L->gn_pend.vel_e = (float)(vel[AX_X] * sin(w->geo_conv) + vel[AX_Y] * cos(w->geo_conv));
        L->gn_pend.vel_d = (float)vel[AX_Z];
        L->gn_pend.mag_var = (float)w->mag_var; /* WMM2025 at the aircraft (world_mag_update) */
        L->gn_release = S->gn_epoch_t +
                        (on ? NZP_GNSS_LAT_MIN + (NZP_GNSS_LAT_MAX - NZP_GNSS_LAT_MIN) * L->u_gn_lat : 0.0);
        L->gn_pending = true;
    }
    if (L->gn_pending && t >= L->gn_release) {
        L->gn_out = L->gn_pend;
        L->gn_pending = false;
        L->gn_fix = true;
    }
    if (ke > 0.0 && t >= L->gn_next_outage) {
        L->gn_outage_until = t + urange(r, NZP_GNSS_OUTAGE_MIN, NZP_GNSS_OUTAGE_MAX);
        L->gn_next_outage = L->gn_outage_until + NZP_GNSS_OUTAGE_MEAN / ke * -log(1.0 - nz_uniform(r));
    }
    io->gnss = L->gn_out;
    io->gnss_ok = L->gn_fix && t >= L->gn_outage_until;
}

/* ---- Engines, rotor, hydraulics and power ---------------------------------------------------- */

static void engine_model(world_t *w, uint8_t i, double t)
{
    sens_lane_t *L = &w->sens.lane[i];
    hal_sitl_io_t *io = &w->lane[i].io;
    const heli_t *h = &w->heli;
    bool on = group_on(w, NZ_ENG), hon = group_on(w, NZ_HYD);
    uint8_t e;
    double kr = sensors_gain(w, NZ_NR, NZC_RANDOM);
    /* rotor speed: a fresh pickup period every step */
    {
        double nr = heli_nr(h) + kr * NZP_NR_WHITE * nz_gauss(&L->rng[NZ_NR]);
        io->rotor.nr = (float)(group_on(w, NZ_NR) ? nz_quant(nr, NZP_NR_LSB) : heli_nr(h));
        io->rotor_ok = true;
    }
    if (!L->tot_primed) {
        L->tot_f[0] = h->eng[0].tot;
        L->tot_f[1] = h->eng[1].tot;
        L->tot_primed = true;
    }
    if (!on || t >= L->next[NZ_ENG]) {
        double dt = 1.0 / NZP_ENG_HZ;
        double er = sensors_gain(w, NZ_ENG, NZC_RANDOM), ec = sensors_gain(w, NZ_ENG, NZC_CAL);
        nz_rng_t *r = &L->rng[NZ_ENG];
        for (e = 0; e < HAL_ENGINES; e++) {
            /* thermocouple and oil pressure: slow sensors, sampled at the engine data rate */
            double tau = NZP_TOT_TAU * (1.0 + NZP_TOT_TAU_SPREAD * L->u_tot_tau[e]);
            double tot, oil;
            L->tot_f[e] = nz_lag(L->tot_f[e], h->eng[e].tot, on ? tau : 0.0, dt);
            tot = L->tot_f[e] * (1.0 + ec * NZP_TOT_CAL * L->u_tot_cal[e]) +
                  ec * (NZP_TOT_CJC * L->u_tot_cjc[e] + NZP_TOT_CJC_TC * (L->t_bay - NZP_T_CAL_C)) +
                  er * NZP_TOT_WHITE * nz_gauss(r);
            oil = w->dt.oil_press[e] + er * NZP_OIL_WHITE * nz_gauss(r); /* drive-train oil model */
            L->eng_out[e].tot = (float)(on ? nz_quant(tot, NZP_TOT_LSB) : tot);
            L->eng_out[e].oil_press = (float)(on ? nz_quant(oil, NZP_OIL_LSB) : oil);
        }
        L->next[NZ_ENG] = (L->next[NZ_ENG] + dt > t) ? L->next[NZ_ENG] + dt : t + dt;
    }
    {
        /* gas-generator speed pickup and torquemeter: a fresh measurement every step, like NR
         * (the engine control loops run at the frame rate) */
        double er = sensors_gain(w, NZ_ENG, NZC_RANDOM), ec = sensors_gain(w, NZ_ENG, NZC_CAL);
        nz_rng_t *r = &L->rng[NZ_ENG];
        for (e = 0; e < HAL_ENGINES; e++) {
            double n1 = h->eng[e].n1 + er * NZP_N1_WHITE * nz_gauss(r);
            double tq = h->eng[e].torque + ec * NZP_TQ_OFFSET * L->u_tq_off[e] + er * NZP_TQ_WHITE * nz_gauss(r);
            L->eng_out[e].n1 = (float)(on ? nz_quant(n1, NZP_N1_LSB) : n1);
            L->eng_out[e].torque = (float)(on ? nz_quant(tq, NZP_TQ_LSB) : tq);
        }
    }
    if (!hon || t >= L->next[NZ_HYD]) {
        double dt = 1.0 / NZP_ENG_HZ;
        double hr = sensors_gain(w, NZ_HYD, NZC_RANDOM), hc = sensors_gain(w, NZ_HYD, NZC_CAL);
        nz_rng_t *r = &L->rng[NZ_HYD];
        for (e = 0; e < HAL_HYD; e++) {
            L->hyd_out[e] = h->hyd[e] + hc * NZP_HYD_OFFSET * L->u_hyd_off[e] + hr * NZP_HYD_WHITE * nz_gauss(r);
        }
        /* the error of the lane's supply voltage measurement; the voltage itself is the bus's */
        L->bus_out = hc * NZP_BUS_OFFSET * L->u_bus_off + hr * NZP_BUS_WHITE * nz_gauss(r);
        L->next[NZ_HYD] = (L->next[NZ_HYD] + dt > t) ? L->next[NZ_HYD] + dt : t + dt;
    }
    for (e = 0; e < HAL_ENGINES; e++) {
        io->eng[e] = L->eng_out[e];
        io->eng_ok[e] = true;
    }
    io->act_fb.hyd[0] = (float)L->hyd_out[0];
    io->act_fb.hyd[1] = (float)L->hyd_out[1];
    {
        /* the voltage at the input of the lane's power supply (sim/elec.c), every step: the lane
           sees a power interrupt at once, while it runs on its hold-up energy */
        double v = elec_volts(&w->elec, i);
        io->power.bus_volts = (float)((v > 0.0) ? fmax(v + L->bus_out, 0.0) : 0.0);
    }
}

/* ---- Inceptors ------------------------------------------------------------------------------- */

static void inceptor_model(world_t *w, uint8_t i, double t)
{
    const sens_world_t *S = &w->sens;
    sens_lane_t *L = &w->sens.lane[i];
    hal_sitl_io_t *io = &w->lane[i].io;
    const cockpit_t *ck = &w->ck;
    double pilot[INC_N] = { ck->lon, ck->lat, ck->coll, ck->ped };
    double lo[INC_N] = { -1.0, -1.0, 0.0, -1.0 };
    double out[INC_N];
    double kr = sensors_gain(w, NZ_INCEPT, NZC_RANDOM), kc = sensors_gain(w, NZ_INCEPT, NZC_CAL);
    double ke = sensors_gain(w, NZ_INCEPT, NZC_ENV);
    bool on = group_on(w, NZ_INCEPT);
    double dt = 1.0 / NZP_STEP_HZ;
    int c;
    if (on) {
        double mod = fmax(0.0, 1.0 + NZP_TREMOR_MOD_SIGMA * S->trem_mod);
        double bio = NZP_BIODYN * S->a4 / NZP_VIB_ANG_REF_G;
        double tr[INC_N];
        double vj = nz_johnson_vrms(NZP_INC_R, L->t_bay + NZP_C_TO_K, NZP_INC_BW) / NZP_INC_VEXC;
        tr[INC_LON] = NZP_TREMOR_CYCLIC * sin(S->trem_ph) + bio * S->s4;
        tr[INC_LAT] = NZP_TREMOR_CYCLIC * sin(S->trem_ph + NZP_TREMOR_LAT_PHASE) + bio * S->c4;
        tr[INC_COLL] = NZP_TREMOR_COLL * sin(S->trem_ph);
        tr[INC_PED] = NZP_TREMOR_PEDAL * sin(S->trem_ph + NZP_TREMOR_LAT_PHASE);
        for (c = 0; c < INC_N; c++) {
            double span = 1.0 - lo[c];
            double lsb = span / pow(2.0, NZP_INC_BITS); /* rules: allow MAGIC -- 2^bits codes of the converter */
            double x = pilot[c] + ke * mod * tr[c] + kc * NZP_INC_OFFSET * span * L->u_inc_off[c];
            double sig = sqrt(vj * vj * span * span + (NZP_INC_ADC_NOISE * lsb) * (NZP_INC_ADC_NOISE * lsb) +
                              (NZP_INC_REF_NOISE * x) * (NZP_INC_REF_NOISE * x));
            x += kr * sig * nz_gauss(&L->rng[NZ_INCEPT]);
            if (t < L->emi_until[c]) {
                x += L->emi_val[c];
            } else if (nz_chance(&L->rng[NZ_INCEPT], ke * NZP_INC_EMI_RATE * dt)) {
                double sgn = (nz_uniform(&L->rng[NZ_INCEPT]) < NZP_HALF) ? -1.0 : 1.0;
                L->emi_until[c] = t + NZP_INC_EMI_LEN;
                L->emi_val[c] = sgn * span * urange(&L->rng[NZ_INCEPT], NZP_INC_EMI_MIN, NZP_INC_EMI_MAX);
                x += L->emi_val[c];
            }
            out[c] = nz_clip(nz_quant(x - lo[c], lsb) + lo[c], lo[c], 1.0);
        }
    } else {
        for (c = 0; c < INC_N; c++) {
            out[c] = nz_clip(pilot[c], lo[c], 1.0);
        }
    }
    io->inc.lon = (float)out[INC_LON];
    io->inc.lat = (float)out[INC_LAT];
    io->inc.coll = (float)out[INC_COLL];
    io->inc.ped = (float)out[INC_PED];
    io->inc_ok = true;
}

/* ---- Lane entry points ----------------------------------------------------------------------- */

void sensors_lvdt(world_t *w, uint8_t i)
{
    sens_lane_t *L = &w->sens.lane[i];
    hal_sitl_io_t *io = &w->lane[i].io;
    double k = sensors_gain(w, NZ_LVDT, NZC_RANDOM);
    uint8_t a;
    for (a = 0; a < HAL_ACTS; a++) {
        io->act_fb.pos[a] = (float)(w->heli.act[a] + k * NZP_LVDT_WHITE * nz_gauss(&L->rng[NZ_LVDT]));
    }
}

void sensors_lane(world_t *w, uint8_t i)
{
    double t = now(w);
    if (i >= HAL_LANES) {
        return;
    }
    imu_model(w, i, t);
    ahrs_model(w, i, t);
    air_model(w, i, t);
    mag_model(w, i, t);
    radalt_model(w, i, t);
    gnss_model(w, i, t);
    engine_model(w, i, t);
    inceptor_model(w, i, t);
    sensors_lvdt(w, i);
}

/* ---- Buttons --------------------------------------------------------------------------------- */

static void add_edge(sens_lane_t *L, hal_sitl_io_t *io, double t, uint32_t bits)
{
    if (L->n_btn < SENS_BTN_EDGES) {
        L->btn_t[L->n_btn] = t;
        L->btn_b[L->n_btn] = bits;
        L->n_btn++;
    } else {
        io->cockpit.buttons |= bits; /* queue full: latch now */
    }
}

bool sensors_button(world_t *w, uint32_t bits)
{
    double kb = sensors_gain(w, NZ_BTN, NZC_ENV);
    double t = now(w);
    uint8_t i;
    if (kb <= 0.0) {
        return false;
    }
    for (i = 0; i < HAL_LANES; i++) {
        sens_lane_t *L = &w->sens.lane[i];
        hal_sitl_io_t *io = &w->lane[i].io;
        nz_rng_t *r = &L->rng[NZ_BTN];
        double make = t + NZP_BTN_SKEW * nz_uniform(r);
        double hold = urange(r, NZP_BTN_HOLD_MIN, NZP_BTN_HOLD_MAX);
        int n = NZP_BTN_BOUNCE_MIN_N + (int)(nz_uniform(r) * (NZP_BTN_BOUNCE_MAX_N - NZP_BTN_BOUNCE_MIN_N + 1));
        int k;
        add_edge(L, io, make, bits);
        for (k = 0; k < n; k++) {
            add_edge(L, io, make + urange(r, NZP_BTN_BOUNCE_T0, NZP_BTN_BOUNCE_T1 * kb), bits);
        }
        if (nz_chance(r, NZP_BTN_RELEASE_P)) {
            int m = 1 + (int)(nz_uniform(r) * NZP_BTN_RELEASE_MAX_N);
            for (k = 0; k < m; k++) {
                add_edge(L, io, make + hold + NZP_BTN_RELEASE_T1 * nz_uniform(r), bits);
            }
        }
    }
    return true;
}

void sensors_cockpit(world_t *w, uint8_t i)
{
    sens_lane_t *L = &w->sens.lane[i];
    hal_sitl_io_t *io = &w->lane[i].io;
    double t = now(w);
    uint8_t k = 0, n = 0;
    for (k = 0; k < L->n_btn; k++) {
        if (t >= L->btn_t[k]) {
            io->cockpit.buttons |= L->btn_b[k];
        } else {
            L->btn_t[n] = L->btn_t[k];
            L->btn_b[n] = L->btn_b[k];
            n++;
        }
    }
    L->n_btn = n;
}

/* ---- Settings and faults --------------------------------------------------------------------- */

bool sensors_set_level(world_t *w, const char *name)
{
    int l;
    for (l = 0; l < NZ_LEVELS; l++) {
        if (strcmp(name, k_level_names[l]) == 0) {
            w->sens.cfg.level = (uint8_t)l;
            return true;
        }
    }
    return false;
}

bool sensors_set_scale(world_t *w, const char *group, double scale)
{
    int g;
    if (!(scale >= 0.0 && scale <= NZP_SCALE_MAX)) {
        return false;
    }
    if (strcmp(group, "all") == 0) {
        for (g = 0; g < NZ_COUNT; g++) {
            w->sens.cfg.scale[g] = scale;
        }
        return true;
    }
    for (g = 0; g < NZ_COUNT; g++) {
        if (strcmp(group, k_group_names[g]) == 0) {
            w->sens.cfg.scale[g] = scale;
            return true;
        }
    }
    return false;
}

static int find_mode(const char *const *names, int n, const char *s)
{
    int i;
    for (i = 0; i < n; i++) {
        if (strcmp(names[i], s) == 0) {
            return i;
        }
    }
    return -1;
}

void sensors_fault_clear(world_t *w)
{
    uint8_t i;
    for (i = 0; i < HAL_LANES; i++) {
        sens_lane_t *L = &w->sens.lane[i];
        L->f_pitot = PF_NONE;
        L->f_static = STF_NONE;
        L->f_tat = TF_NONE;
        L->f_mag = MF_NONE;
        L->f_imu = IF_NONE;
        L->overtemp = 0.0;
    }
}

/** Words of the "fault <sensor> <lane> <mode>" command. */
enum { TOK_CMD = 0, TOK_SENSOR, TOK_LANE, TOK_MODE, TOK_N };

bool sensors_fault(world_t *w, char **tok, int n, bool *ok)
{
    static const char *const kinds[SENS_FAULT_KINDS] = { "pitot", "static", "tat", "mag", "imu_hw" };
    int kind = find_mode(kinds, SENS_FAULT_KINDS, tok[TOK_SENSOR]);
    int lane, m = -1;
    sens_lane_t *L;
    if (kind < 0) {
        return false;
    }
    *ok = false;
    if (n != TOK_N) {
        return true;
    }
    lane = (tok[TOK_LANE][1] == '\0') ? (tok[TOK_LANE][0] - 'A') : -1;
    if (lane < 0 || lane >= (int)HAL_LANES) {
        lane = (tok[TOK_LANE][1] == '\0') ? (tok[TOK_LANE][0] - 'a') : -1;
    }
    if (lane < 0 || lane >= (int)HAL_LANES) {
        return true;
    }
    L = &w->sens.lane[lane];
    switch (kind) {
    case SFK_PITOT: m = find_mode(k_pitot_modes, PF_COUNT, tok[TOK_MODE]); if (m >= 0) { L->f_pitot = (uint8_t)m; L->f_pitot_new = true; } break;
    case SFK_STATIC: m = find_mode(k_static_modes, STF_COUNT, tok[TOK_MODE]); if (m >= 0) { L->f_static = (uint8_t)m; L->f_static_new = true; } break;
    case SFK_TAT: m = find_mode(k_tat_modes, TF_COUNT, tok[TOK_MODE]); if (m >= 0) { L->f_tat = (uint8_t)m; L->f_tat_new = true; } break;
    case SFK_MAG: m = find_mode(k_mag_modes, MF_COUNT, tok[TOK_MODE]); if (m >= 0) { L->f_mag = (uint8_t)m; L->f_mag_new = true; } break;
    default:
        m = find_mode(k_imu_modes, IF_COUNT, tok[TOK_MODE]);
        if (m >= 0) {
            L->f_imu = (uint8_t)m;
            if (m != IF_OVERTEMP) {
                L->overtemp = 0.0;
            }
        }
        break;
    }
    if (m < 0) {
        return true;
    }
    *ok = true;
    world_event(w, m ? "WARN" : "INFO", "Injected: %s lane %c %s", tok[TOK_SENSOR], 'A' + lane, tok[TOK_MODE]);
    return true;
}

bool sensors_fault_text(const world_t *w, uint8_t lane, int kind, char *t, size_t size)
{
    const sens_lane_t *L = &w->sens.lane[lane];
    const char *name = NULL;
    const char *mode = NULL;
    switch (kind) {
    case SFK_PITOT: if (L->f_pitot != PF_NONE) { name = "pitot"; mode = k_pitot_modes[L->f_pitot]; } break;
    case SFK_STATIC: if (L->f_static != STF_NONE) { name = "static"; mode = k_static_modes[L->f_static]; } break;
    case SFK_TAT: if (L->f_tat != TF_NONE) { name = "tat"; mode = k_tat_modes[L->f_tat]; } break;
    case SFK_MAG: if (L->f_mag != MF_NONE) { name = "mag"; mode = k_mag_modes[L->f_mag]; } break;
    case SFK_IMU_HW: if (L->f_imu != IF_NONE) { name = "imu_hw"; mode = k_imu_modes[L->f_imu]; } break;
    default: break;
    }
    if (name == NULL) {
        return false;
    }
    snprintf(t, size, "%s %c %s", name, 'A' + lane, mode);
    return true;
}

size_t sensors_json(const world_t *w, char *buf, size_t size)
{
    const sens_world_t *S = &w->sens;
    size_t len = 0;
    int g;
    uint8_t i;
#define JS_ADD(...) do { int r_ = snprintf(buf + len, (len < size) ? size - len : 0, __VA_ARGS__); \
                         if (r_ > 0) len += (size_t)r_; } while (0)
    JS_ADD("{\"level\":\"%s\",\"seed\":%u,\"scale\":{", sensors_level_name(S->cfg.level), (unsigned)S->cfg.seed);
    for (g = 0; g < NZ_COUNT; g++) {
        JS_ADD("%s\"%s\":%g", g ? "," : "", k_group_names[g], S->cfg.scale[g]);
    }
    JS_ADD("},\"bay_c\":[");
    for (i = 0; i < HAL_LANES; i++) {
        JS_ADD("%s%.1f", i ? "," : "", S->lane[i].t_bay);
    }
    JS_ADD("],\"imu_c\":[");
    for (i = 0; i < HAL_LANES; i++) {
        JS_ADD("%s%.1f", i ? "," : "", S->lane[i].t_imu + S->lane[i].overtemp);
    }
    JS_ADD("],\"vib_g\":%.3f,\"ice\":[", S->a4);
    for (i = 0; i < HAL_LANES; i++) {
        JS_ADD("%s%.2f", i ? "," : "", S->lane[i].ice);
    }
    JS_ADD("]}");
#undef JS_ADD
    if (len >= size && size > 0) {
        len = size - 1;
    }
    return len;
}
