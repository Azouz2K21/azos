/**
 * @file pad_haptics.c
 * @brief Feedback model of the native game controller: rumble of the two motors from the aircraft
 *        state (seat vibration, rotor and drive train, aerodynamic buffets, turbulence, engine
 *        start, ground contact), failure patterns, the tactile cues of the flight computers, the
 *        DualSense adaptive triggers and the lights. Pure: no controller access.
 *
 * The low-frequency (left, heavy) motor carries what the airframe does at low frequency: 1/rev,
 * vertical bumps, buffet, touchdowns. The high-frequency (right, light) motor carries N/rev, the
 * drive train, lateral jolts, turbulence, engine whine and the shaker. Contributions add as a
 * root sum of squares so that several sources do not saturate the motors at once.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "pad.h"

/** Effect that each pattern belongs to (its switch); -1: always played (test). */
static const int k_pat_fx[PAD_PAT_COUNT] = {
    [PAD_PAT_FLAMEOUT] = PAD_FX_FAIL, [PAD_PAT_TR_DRIVE] = PAD_FX_FAIL, [PAD_PAT_HYD] = PAD_FX_FAIL,
    [PAD_PAT_JAM] = PAD_FX_FAIL, [PAD_PAT_LIGHTOFF] = PAD_FX_ENGINE, [PAD_PAT_HARD_LANDING] = PAD_FX_GROUND,
    [PAD_PAT_CRASH] = PAD_FX_GROUND, [PAD_PAT_TEST] = -1,
};

static double clampd(double v, double lo, double hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

/** 0 at onset, 1 at full, linear between (either order). */
static double ramp(double x, double onset, double full)
{
    return clampd((x - onset) / (full - onset), 0.0, 1.0);
}

/** Triangle: 1 at the centre, 0 at half-width and beyond. */
static double hump(double x, double centre, double half)
{
    return clampd(1.0 - fabs(x - centre) / half, 0.0, 1.0);
}

/** Square wave of the given rate: true in the first half of each cycle. */
static bool square(double t, double hz)
{
    double c = t * hz;
    return (c - floor(c)) < PAD_HALF;
}

/** Uniform noise in -1..1. */
static double noise(pad_haptics_t *h)
{
    double u;
    h->rng = h->rng * PAD_RNG_A + PAD_RNG_C;
    u = (double)(h->rng >> PAD_RNG_SHIFT) * PAD_RNG_SCALE;
    return (u - PAD_HALF) / PAD_HALF;
}

void pad_haptics_reset(pad_haptics_t *h)
{
    int i;
    memset(h, 0, sizeof(*h));
    h->rng = PAD_RNG_SEED;
    for (i = 0; i < PAD_PAT_SLOTS; i++) {
        h->play[i].id = -1;
    }
}

bool pad_haptics_play(pad_haptics_t *h, int id, double gain)
{
    int i;
    if (id < 0 || id >= PAD_PAT_COUNT) {
        return false;
    }
    for (i = 0; i < PAD_PAT_SLOTS; i++) {
        if (h->play[i].id < 0 || h->play[i].id == id) {
            h->play[i].id = id;
            h->play[i].t = 0.0;
            h->play[i].gain = clampd(gain, 0.0, 1.0);
            return true;
        }
    }
    return false;
}

/* ---- Trigger effects (DualSense) ------------------------------------------------------------- */

void pad_trig_off(pad_trig_t *t)
{
    memset(t, 0, sizeof(*t));
    t->data[0] = (uint8_t)PAD_TRIG_MODE_OFF;
    snprintf(t->desc, sizeof(t->desc), "off");
}

/** Zone mask and packed 3-bit values per zone (value - 1); false when every zone is 0. */
static bool pack_zones(pad_trig_t *t, uint8_t mode, const int v[PAD_TRIG_ZONES])
{
    uint32_t mask = 0u;
    uint32_t packed = 0u;
    int z;
    int k;
    memset(t, 0, sizeof(*t));
    for (z = 0; z < PAD_TRIG_ZONES; z++) {
        int s = v[z] > PAD_TRIG_STRENGTH_MAX ? PAD_TRIG_STRENGTH_MAX : v[z];
        if (s > 0) {
            mask |= 1u << (unsigned)z;
            packed |= (uint32_t)(s - 1) << (unsigned)(PAD_TRIG_BITS * z);
        }
    }
    if (mask == 0u) {
        pad_trig_off(t);
        return false;
    }
    t->data[0] = mode;
    t->data[PAD_TRIG_ZONE_BYTE] = (uint8_t)mask;
    t->data[PAD_TRIG_ZONE_BYTE + 1] = (uint8_t)(mask >> PAD_BYTE_BITS);
    for (k = 0; k < PAD_TRIG_FORCE_BYTES; k++) {
        t->data[PAD_TRIG_FORCE_BYTE + k] = (uint8_t)(packed >> (unsigned)(PAD_BYTE_BITS * k));
    }
    return true;
}

void pad_trig_zones(pad_trig_t *t, const int strength[PAD_TRIG_ZONES])
{
    if (pack_zones(t, (uint8_t)PAD_TRIG_MODE_FEEDBACK, strength)) {
        snprintf(t->desc, sizeof(t->desc), "resist zones");
    }
}

void pad_trig_feedback(pad_trig_t *t, int from_zone, int strength)
{
    int v[PAD_TRIG_ZONES];
    int z;
    for (z = 0; z < PAD_TRIG_ZONES; z++) {
        v[z] = (z >= from_zone) ? strength : 0;
    }
    if (pack_zones(t, (uint8_t)PAD_TRIG_MODE_FEEDBACK, v)) {
        snprintf(t->desc, sizeof(t->desc), "resist %d", strength);
    }
}

void pad_trig_vibration(pad_trig_t *t, int from_zone, int amplitude, uint8_t hz)
{
    int v[PAD_TRIG_ZONES];
    int z;
    for (z = 0; z < PAD_TRIG_ZONES; z++) {
        v[z] = (z >= from_zone && hz > 0u) ? amplitude : 0;
    }
    if (pack_zones(t, (uint8_t)PAD_TRIG_MODE_VIBRATION, v)) {
        t->data[PAD_TRIG_FREQ_BYTE] = hz;
        snprintf(t->desc, sizeof(t->desc), "vibrate %d", amplitude);
    }
}

void pad_ds5_packet(uint8_t pkt[PAD_DS5_SIZE], const pad_trig_t trig[PAD_TRIGGERS], uint8_t player, bool mute)
{
    memset(pkt, 0, PAD_DS5_SIZE);
    pkt[PAD_DS5_ENABLE1] = (uint8_t)(PAD_DS5_EN_RIGHT | PAD_DS5_EN_LEFT);
    pkt[PAD_DS5_ENABLE2] = (uint8_t)(PAD_DS5_EN_PLAYER | PAD_DS5_EN_MIC);
    memcpy(&pkt[PAD_DS5_RIGHT_TRIG], trig[PAD_RIGHT].data, PAD_TRIG_BYTES);
    memcpy(&pkt[PAD_DS5_LEFT_TRIG], trig[0].data, PAD_TRIG_BYTES);
    pkt[PAD_DS5_PLAYER] = player;
    pkt[PAD_DS5_MIC_LED] = mute ? 1u : 0u;
}

/* ---- Model ---------------------------------------------------------------------------------- */

/** Start patterns on the rising edges of failures and events. */
static void events(pad_haptics_t *h, const pad_hin_t *in)
{
    int i;
    for (i = 0; i < (int)(sizeof(in->lit) / sizeof(in->lit[0])); i++) {
        if (in->lit[i] && !h->lit_prev[i]) {
            (void)pad_haptics_play(h, PAD_PAT_LIGHTOFF, 1.0);
        }
        if (!in->lit[i] && h->lit_prev[i] && in->eng_on[i] && in->n1[i] > PAD_FLAMEOUT_N1) {
            (void)pad_haptics_play(h, PAD_PAT_FLAMEOUT, 1.0); /* combustion lost with the switch on */
        }
        if (in->hyd_fail[i] && !h->hyd_prev[i]) {
            (void)pad_haptics_play(h, PAD_PAT_HYD, 1.0);
        }
        h->lit_prev[i] = in->lit[i];
        h->hyd_prev[i] = in->hyd_fail[i];
    }
    if (in->tr_drive_fail && !h->tr_prev) {
        (void)pad_haptics_play(h, PAD_PAT_TR_DRIVE, 1.0);
    }
    if (in->act_jam && !h->jam_prev) {
        (void)pad_haptics_play(h, PAD_PAT_JAM, 1.0);
    }
    if (in->crashed && !h->crashed_prev) {
        (void)pad_haptics_play(h, PAD_PAT_CRASH, 1.0);
    }
    if (in->test && !h->test_prev) {
        (void)pad_haptics_play(h, PAD_PAT_TEST, 1.0);
    }
    if (in->wow && !h->wow_prev && !in->crashed) {
        double sink = -h->hdot_prev;
        if (sink >= PAD_TD_HARD) {
            (void)pad_haptics_play(h, PAD_PAT_HARD_LANDING, 1.0);
        } else {
            h->td = fmax(PAD_TD_MIN, sink * PAD_TD_K);
        }
    }
    if (!in->wow) {
        h->hdot_prev = in->hdot;
    }
    h->tr_prev = in->tr_drive_fail;
    h->jam_prev = in->act_jam;
    h->crashed_prev = in->crashed;
    h->test_prev = in->test;
    h->wow_prev = in->wow;
}

/** Advance the patterns; adds their levels to their effects (test pattern to *tlo, *thi). */
static void patterns(pad_haptics_t *h, double dt, double lo[PAD_FX_COUNT], double hi[PAD_FX_COUNT],
                     double *tlo, double *thi, int *playing)
{
    int i;
    for (i = 0; i < PAD_PAT_SLOTS; i++) {
        pad_play_t *p = &h->play[i];
        const pad_pattern_def_t *d;
        double t;
        int k;
        if (p->id < 0) {
            continue;
        }
        d = &pad_patterns[p->id];
        t = p->t;
        for (k = 0; k < d->n && t >= d->steps[k].s; k++) {
            t -= d->steps[k].s;
        }
        if (k >= d->n) {
            p->id = -1;
            continue;
        }
        *playing = p->id;
        if (k_pat_fx[p->id] < 0) {
            *tlo = fmax(*tlo, d->steps[k].lo * p->gain);
            *thi = fmax(*thi, d->steps[k].hi * p->gain);
        } else {
            int f = k_pat_fx[p->id];
            lo[f] = fmax(lo[f], d->steps[k].lo * p->gain);
            hi[f] = fmax(hi[f], d->steps[k].hi * p->gain);
        }
        p->t += dt;
    }
}

/** Trigger effects and trigger rumble from the cues. */
static void triggers(const pad_settings_t *s, const pad_hin_t *in, pad_hout_t *out)
{
    const pad_cue_t *c = &in->cue;
    bool shake = s->fx[PAD_FX_SHAKER] && c->valid && c->shaker > 0.0;
    bool stop = s->fx[PAD_FX_STOP] && c->valid && c->stop < 1.0;
    int amp = 1 + (int)lround((PAD_TRIG_STRENGTH_MAX - 1) * clampd(c->shaker, 0.0, 1.0));
    int i;

    for (i = 0; i < (int)(sizeof(out->trig) / sizeof(out->trig[0])); i++) {
        pad_trig_off(&out->trig[i]);
    }
    out->trig_rumble[0] = out->trig_rumble[PAD_RIGHT] = 0.0;
    if (!s->out[PAD_OUT_TRIGGERS]) {
        return;
    }
    if (s->coll_mode == PAD_COLL_R2) {
        /* R2 is the lever: light resistance, the detent as a firmer zone, the soft stop as a wall */
        int v[PAD_TRIG_ZONES];
        int z;
        for (z = 0; z < PAD_TRIG_ZONES; z++) {
            v[z] = s->pedal_feel;
        }
        if (s->fx[PAD_FX_DETENT] && c->valid && c->detent >= 0.0) {
            z = (int)clampd(floor(c->detent * PAD_TRIG_ZONES), 0.0, PAD_TRIG_ZONES - 1);
            v[z] = PAD_TRIG_DETENT_STRENGTH;
        }
        if (stop) {
            for (z = (int)clampd(floor(c->stop * PAD_TRIG_ZONES), 0.0, PAD_TRIG_ZONES - 1); z < PAD_TRIG_ZONES; z++) {
                v[z] = PAD_TRIG_STOP_STRENGTH;
            }
        }
        pad_trig_zones(&out->trig[PAD_RIGHT], v);
        if (shake) {
            pad_trig_vibration(&out->trig[0], 0, amp, (uint8_t)PAD_TRIG_SHAKER_HZ);
        }
    } else {
        /* triggers are the pedals: a pedal force gradient that stiffens while the lever is pushed
         * into the soft stop, and that shakes with the shaker */
        int strength = s->pedal_feel;
        if (stop && in->stop_push > 0.0) {
            int p = 1 + (int)lround((PAD_TRIG_STRENGTH_MAX - 1) * in->stop_push);
            strength = p > strength ? p : strength;
        }
        for (i = 0; i < (int)(sizeof(out->trig) / sizeof(out->trig[0])); i++) {
            if (shake) {
                pad_trig_vibration(&out->trig[i], 0, amp, (uint8_t)PAD_TRIG_SHAKER_HZ);
            } else if (strength > 0) {
                pad_trig_feedback(&out->trig[i], 0, strength);
            }
        }
    }
    if (shake) {
        out->trig_rumble[0] = out->trig_rumble[PAD_RIGHT] = clampd(c->shaker, 0.0, 1.0) * s->intensity;
    } else if (stop && in->stop_push > 0.0) {
        out->trig_rumble[PAD_RIGHT] = in->stop_push * PAD_HALF * s->intensity;
    }
}

/** Lightbar, player LEDs and mute LED. */
static void lights(const pad_haptics_t *h, const pad_settings_t *s, const pad_hin_t *in, pad_hout_t *out)
{
    static const uint8_t k_lane_led[] = { PAD_PLAYER_LANE_A, PAD_PLAYER_LANE_B, PAD_PLAYER_LANE_C };
    const uint8_t *rgb = s->calm;
    int i;
    if (in->master_warning) {
        rgb = square(h->t, PAD_MW_FLASH_HZ) ? pad_colours[PAD_COL_WARNING] : pad_colours[PAD_COL_WARNING_DIM];
    } else if (in->master_caution) {
        rgb = pad_colours[PAD_COL_CAUTION];
    }
    memcpy(out->rgb, rgb, PAD_RGB);
    out->player = 0u;
    if (s->out[PAD_OUT_PLAYER]) {
        for (i = 0; i < (int)(sizeof(k_lane_led) / sizeof(k_lane_led[0])); i++) {
            if (in->lane_engaged[i]) {
                out->player = (uint8_t)(out->player | k_lane_led[i]);
            }
        }
    }
    out->mute = s->out[PAD_OUT_MUTE] && !in->ap_engaged && in->nr > PAD_NR_TURNING;
}

void pad_haptics_step(pad_haptics_t *h, const pad_settings_t *s, const pad_hin_t *in, double dt, pad_hout_t *out)
{
    double lo[PAD_FX_COUNT];
    double hi[PAD_FX_COUNT];
    double tlo = 0.0;
    double thi = 0.0;
    double lo2 = 0.0;
    double hi2 = 0.0;
    bool turning = in->nr > PAD_NR_TURNING;
    bool air = !in->wow && turning;
    double one_rev;
    double n0;
    double n1;
    double tau_hp = 1.0 / (PAD_TWO_PI * PAD_SEAT_HP_HZ);
    double a;
    double decay;
    int i;

    memset(out, 0, sizeof(*out));
    memset(lo, 0, sizeof(lo));
    memset(hi, 0, sizeof(hi));
    out->pattern = -1;
    dt = clampd(dt, 0.0, PAD_DT_MAX);
    if (!h->init) {
        h->az_prev = in->acc[PAD_Z];
        h->ay_prev = in->acc[1];
        memcpy(h->turb_prev, in->turb_vel, sizeof(h->turb_prev));
        memcpy(h->lit_prev, in->lit, sizeof(h->lit_prev));
        memcpy(h->hyd_prev, in->hyd_fail, sizeof(h->hyd_prev));
        h->wow_prev = in->wow;
        h->tr_prev = in->tr_drive_fail;
        h->jam_prev = in->act_jam;
        h->crashed_prev = in->crashed;
        h->hdot_prev = in->hdot;
        h->init = true;
    }
    h->t += dt;
    decay = exp(-dt / PAD_SEAT_TAU);
    events(h, in);

    /* seat: high-passed vertical (low motor) and lateral (high motor) acceleration, peak envelope */
    a = tau_hp / (tau_hp + dt);
    h->az_hp = a * (h->az_hp + in->acc[PAD_Z] - h->az_prev);
    h->ay_hp = a * (h->ay_hp + in->acc[1] - h->ay_prev);
    h->az_prev = in->acc[PAD_Z];
    h->ay_prev = in->acc[1];
    h->seat_lo = fmax(fabs(h->az_hp) * PAD_SEAT_K_VERT, h->seat_lo * decay);
    h->seat_hi = fmax(fabs(h->ay_hp) * PAD_SEAT_K_LAT, h->seat_hi * decay);
    lo[PAD_FX_SEAT] = h->seat_lo;
    hi[PAD_FX_SEAT] = h->seat_hi;

    /* buffet noise (two filtered random signals) */
    a = dt / (PAD_BUFFET_TAU + dt);
    h->noise[0] += a * (noise(h) - h->noise[0]);
    h->noise[1] += a * (noise(h) - h->noise[1]);
    n0 = clampd(fabs(h->noise[0]) / PAD_HALF, 0.0, 1.0);
    n1 = clampd(fabs(h->noise[1]) / PAD_HALF, 0.0, 1.0);

    /* rotor 1/rev (low motor, beating at the rotor rate) and N/rev, drive train (high motor) */
    h->psi = fmod(h->psi + in->nr * PAD_OMEGA0 * dt, PAD_TWO_PI);
    one_rev = PAD_HALF + PAD_HALF * sin(h->psi);
    if (turning) {
        lo[PAD_FX_ROTOR] = in->vib_1r * PAD_K_1R * one_rev;
        hi[PAD_FX_ROTOR] = in->vib_nr * PAD_K_NR;
        hi[PAD_FX_DRIVE] = in->vib_tr * PAD_K_TR;
    }
    if (air) {
        double etl = hump(in->tas, PAD_ETL_V, PAD_ETL_HALF) * PAD_ETL_LEVEL;
        double vrs = ramp(-in->hdot, PAD_VRS_ONSET * PAD_VH, PAD_VRS_FULL * PAD_VH) *
                     ramp(in->tas, PAD_VRS_SPD_CLEAR * PAD_VH, PAD_VRS_SPD_FULL * PAD_VH) * PAD_VRS_LEVEL;
        lo[PAD_FX_ETL] = etl * (PAD_HALF + PAD_HALF * n0);
        lo[PAD_FX_VRS] = vrs * n0;
        hi[PAD_FX_VRS] = vrs * n1 * PAD_HALF;
        if (in->mu > PAD_STALL_MU_MIN) {
            double lim = PAD_STALL_CT0 - PAD_STALL_CT_MU * in->mu;
            double st = ramp(in->ct_sigma / lim, PAD_STALL_ONSET, PAD_STALL_FULL) * PAD_STALL_LEVEL;
            lo[PAD_FX_STALL] = st * one_rev;
            hi[PAD_FX_STALL] = st * n1;
        }
    }

    /* turbulence and gusts: rate of change of the disturbance velocity */
    {
        double dv = 0.0;
        for (i = 0; i < (int)(sizeof(h->turb_prev) / sizeof(h->turb_prev[0])); i++) {
            double d = in->turb_vel[i] - h->turb_prev[i];
            dv += d * d;
            h->turb_prev[i] = in->turb_vel[i];
        }
        dv = (dt > 0.0) ? sqrt(dv) / dt : 0.0;
        h->turb_env = fmax(dv * PAD_TURB_K, h->turb_env * decay);
        hi[PAD_FX_TURB] = h->turb_env;
        lo[PAD_FX_TURB] = h->turb_env * PAD_HALF * n0;
    }

    /* engine start whine (fades as the rotor comes up) and rotor run-up shake on the ground */
    for (i = 0; i < (int)(sizeof(in->n1) / sizeof(in->n1[0])); i++) {
        double w = PAD_ENG_WHINE * clampd(in->n1[i] / PAD_ENG_IDLE_N1, 0.0, 1.0) * clampd(1.0 - in->nr, 0.0, 1.0);
        hi[PAD_FX_ENGINE] = fmax(hi[PAD_FX_ENGINE], w);
    }
    if (in->wow && turning) {
        lo[PAD_FX_ENGINE] = hump(in->nr, PAD_RUNUP_NR, PAD_RUNUP_HALF) * PAD_RUNUP_LEVEL * one_rev;
    }

    /* ground: touchdown bump, slide on the skids */
    lo[PAD_FX_GROUND] = h->td;
    h->td *= decay;
    if (in->wow && in->gs > PAD_SLIDE_MIN && !in->crashed) {
        hi[PAD_FX_GROUND] = (in->gs - PAD_SLIDE_MIN) * PAD_SLIDE_K;
    }

    /* tactile cues: detent click, soft stop knock, shaker rattle */
    if (in->detent_click) {
        h->click_t = PAD_CLICK_S;
    }
    if (h->click_t > 0.0) {
        lo[PAD_FX_DETENT] = PAD_CLICK_LO;
        hi[PAD_FX_DETENT] = PAD_CLICK_HI;
        h->click_t -= dt;
    }
    if (in->cue.valid && in->stop_push > 0.0 && square(h->t, PAD_STOP_KNOCK_HZ)) {
        lo[PAD_FX_STOP] = PAD_STOP_LO + PAD_STOP_LO_GROW * in->stop_push;
    }
    if (in->cue.valid && in->cue.shaker > 0.0 && square(h->t, PAD_SHAKER_HZ)) {
        hi[PAD_FX_SHAKER] = PAD_SHAKER_HI + PAD_SHAKER_GROW * clampd(in->cue.shaker, 0.0, 1.0);
        lo[PAD_FX_SHAKER] = hi[PAD_FX_SHAKER] * PAD_SHAKER_LO_SHARE;
    }

    patterns(h, dt, lo, hi, &tlo, &thi, &out->pattern);

    for (i = 0; i < PAD_FX_COUNT; i++) {
        out->fx[i] = clampd(fmax(lo[i], hi[i]), 0.0, 1.0);
        if (s->fx[i]) {
            lo2 += lo[i] * lo[i];
            hi2 += hi[i] * hi[i];
        }
    }
    lo2 += tlo * tlo;
    hi2 += thi * thi;
    out->lo = clampd(sqrt(lo2) * s->intensity, 0.0, 1.0);
    out->hi = clampd(sqrt(hi2) * s->intensity, 0.0, 1.0);
    if (out->lo < PAD_MOTOR_DEADBAND) {
        out->lo = 0.0;
    }
    if (out->hi < PAD_MOTOR_DEADBAND) {
        out->hi = 0.0;
    }
    triggers(s, in, out);
    lights(h, s, in, out);
}
