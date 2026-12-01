/**
 * @file mce.c
 * @brief Firmware of one Motor Control Electronics (MCE) channel (verification environment).
 *
 * Each actuator has three MCE channels, one per flight-computer lane. A channel receives its
 * lane's command over the actuator bus, checks it, closes the ram position loop on its own LVDT,
 * the spool (DDV) or speed (EMA) loop and the current loop, monitors its coil, power stage,
 * sensors and temperatures, latches its faults, and reports a status word to its lane. The check
 * words are computed here with a CRC-32 written independently of the flight software, so a unit
 * test comparing both catches a serialisation mismatch. Not airborne software. Parameters:
 * actuator_params.h; design: docs/design/actuators-mce.md.
 */
#include <math.h>
#include <string.h>

#include "actuator.h"
#include "actuator_params.h"

const char *const act_mce_fault_names[MCE_F_COUNT] = {
    "coil_open", "coil_short", "stuck_on", "halt", "bus", "lvdt", "isense", "overtemp"
};

const char *const act_mce_state_names[4] = { "TEST", "STANDBY", "ENGAGED", "FAILED" };

/* ---- Check words ------------------------------------------------------------------------------ */

/** CRC-32 (IEEE 802.3, reflected), table-driven (the flight software computes it bit by bit). */
static uint32_t crc32_bytes(const uint8_t *p, unsigned n)
{
    static uint32_t table[MCE_CRC32_TABLE];
    static bool ready = false;
    uint32_t c = MCE_CRC32_INIT;
    unsigned i, b;
    if (!ready) {
        for (i = 0; i < MCE_CRC32_TABLE; i++) {
            uint32_t t = (uint32_t)i;
            for (b = 0; b < 8u; b++) {
                t = (t & 1u) ? ((t >> 1) ^ MCE_CRC32_POLY) : (t >> 1);
            }
            table[i] = t;
        }
        ready = true;
    }
    for (i = 0; i < n; i++) {
        c = table[(c ^ p[i]) & 0xFFu] ^ (c >> 8);
    }
    return c ^ MCE_CRC32_INIT;
}

static unsigned put_u8(uint8_t *b, unsigned n, uint8_t v)
{
    b[n] = v;
    return n + 1u;
}

static unsigned put_u16(uint8_t *b, unsigned n, uint16_t v)
{
    b[n] = (uint8_t)(v & 0xFFu);
    b[n + 1u] = (uint8_t)(v >> 8);
    return n + 2u;
}

static unsigned put_u32(uint8_t *b, unsigned n, uint32_t v)
{
    unsigned i;
    for (i = 0; i < 4u; i++) {
        b[n + i] = (uint8_t)((v >> (8u * i)) & 0xFFu);
    }
    return n + 4u;
}

static unsigned put_f32(uint8_t *b, unsigned n, float f)
{
    uint32_t u;
    memcpy(&u, &f, sizeof(u));
    return put_u32(b, n, u);
}

uint32_t mce_cmd_check(uint8_t act, uint8_t lane, const hal_mce_cmd_t *c)
{
    uint8_t b[HAL_MCE_CMD_BYTES];
    unsigned n = 0;
    uint8_t flags = (uint8_t)((c->engage ? MCE_CMD_FLAG_ENGAGE : 0u) | (c->reset ? MCE_CMD_FLAG_RESET : 0u));
    n = put_u8(b, n, act);
    n = put_u8(b, n, lane);
    n = put_u8(b, n, c->seq);
    n = put_u8(b, n, flags);
    n = put_f32(b, n, c->pos);
    n = put_u16(b, n, 0u);
    return crc32_bytes(b, n);
}

uint32_t mce_status_check(uint8_t act, uint8_t lane, const hal_mce_status_t *st)
{
    uint8_t b[HAL_MCE_STATUS_BYTES];
    unsigned n = 0;
    n = put_u8(b, n, act);
    n = put_u8(b, n, lane);
    n = put_u16(b, n, st->seq);
    n = put_u8(b, n, st->state);
    n = put_u8(b, n, st->disc);
    n = put_u8(b, n, st->xalive);
    n = put_u8(b, n, st->spare);
    n = put_u32(b, n, st->bit);
    n = put_f32(b, n, st->pos);
    n = put_f32(b, n, st->inner);
    n = put_f32(b, n, st->cmd);
    n = put_f32(b, n, st->current);
    n = put_f32(b, n, st->temp_coil);
    n = put_f32(b, n, st->temp_elec);
    n = put_f32(b, n, st->supply);
    n = put_f32(b, n, st->dp[0]);
    n = put_f32(b, n, st->dp[1]);
    return crc32_bytes(b, n);
}

/* ---- Helpers ------------------------------------------------------------------------------------ */

static double clampd(double x, double lo, double hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

/** Persistence: add dt while cond holds, else restart; true once the time reaches limit. */
static bool persist(double *t, bool cond, double dt, double limit)
{
    *t = cond ? (*t + dt) : 0.0;
    return cond && (*t >= limit);
}

static double imax_of(const act_unit_t *u)
{
    return (u->kind == ACT_KIND_EMA) ? EMA_IMAX : DDV_IMAX;
}

/** Resistance the power stage should see: coil at its measured temperature plus the switches. */
static double r_expected(const act_unit_t *u, const mce_chan_t *c)
{
    double r20 = (u->kind == ACT_KIND_EMA) ? EMA_R20 : DDV_R20;
    return r20 * (1.0 + ACT_ALPHA_CU * (c->t_coil - ACT_T_REF)) + MCE_RDS_OHM;
}

void mce_power_up(mce_chan_t *c)
{
    c->state = HAL_MCE_ST_TEST;
    c->bit = 0u;
    c->test_t = 0.0;
    c->test_imax = 0.0;
    c->have_cmd = false;
    c->cmd_age = 0.0;
    c->bad = 0u;
    c->cmd_engage = false;
    c->integ = 0.0;
    c->v_cmd = 0.0;
    c->i_dem = 0.0;
    c->inner_dem = 0.0;
    c->iabs_f = c->idem_f = c->isense_f = 0.0;
    c->r_num = c->r_den = 0.0;
    c->tm_lvdt = c->tm_open = c->tm_short = c->tm_isense = 0.0;
    c->tm_oc = c->tm_vout = c->tm_temp = c->tm_jam = 0.0;
    c->isolated = true;
}

/* ---- Firmware cycle --------------------------------------------------------------------------- */

/** Actuator-bus input: freshness (new sequence number), check word and range. */
static void command_in(act_sys_t *s, uint8_t a, uint8_t k, double dt)
{
    act_unit_t *u = &s->u[a];
    mce_chan_t *c = &u->ch[k];
    const hal_mce_cmd_t *m = &s->cmd[k].mce[a];
    c->cmd_age += dt;
    if (u->cf[k].on[MCE_F_BUS] || (m->seq == c->last_seq)) {
        return;
    }
    c->last_seq = m->seq;
    if ((m->check == mce_cmd_check(a, k, m)) && isfinite(m->pos) && (fabs((double)m->pos) <= MCE_CMD_RANGE)) {
        bool reset_edge = (m->reset != 0u) && !c->cmd_reset;
        c->cmd_reset = (m->reset != 0u);
        if (reset_edge) {
            mce_power_up(c);
        }
        c->pos_cmd = (double)m->pos;
        c->cmd_engage = (m->engage != 0u);
        c->cmd_age = 0.0;
        c->bad = 0u;
        c->have_cmd = true;
    } else {
        if (c->bad < MCE_CMD_BAD_LIMIT) {
            c->bad++;
        }
        if (c->bad >= MCE_CMD_BAD_LIMIT) {
            c->bit |= HAL_MCE_BIT_CMD_INVALID;
        }
    }
}

/** Ram LVDT: demodulated secondaries, ratiometric position, sum check. */
static void lvdt_in(act_sys_t *s, uint8_t a, uint8_t k, double dt)
{
    act_unit_t *u = &s->u[a];
    mce_chan_t *c = &u->ch[k];
    double x = u->x + c->lvdt_cal + MCE_LVDT_NOISE * act_gauss(s);
    double ta, tb, al, sum;
    if (s->lvdt_hook != NULL) {
        x = s->lvdt_hook(s->lvdt_hook_ctx, (int)a, (int)k, x);
    }
    ta = 0.5 * (1.0 + x);
    tb = 0.5 * (1.0 - x);
    if (u->cf[k].on[MCE_F_LVDT]) {
        tb = 0.0;
    }
    al = dt / (MCE_LVDT_TAU + dt);
    c->lvdt_a += (ta - c->lvdt_a) * al;
    c->lvdt_b += (tb - c->lvdt_b) * al;
    sum = c->lvdt_a + c->lvdt_b;
    if (sum > MCE_LVDT_SUM_MIN) {
        c->pos_meas = (c->lvdt_a - c->lvdt_b) / sum;
    }
    if (persist(&c->tm_lvdt, fabs(sum - 1.0) > MCE_LVDT_SUM_TOL, dt, MCE_LVDT_PERSIST)) {
        c->bit |= HAL_MCE_BIT_LVDT;
    }
}

/** Coil, power-stage and current-sensor monitors on the samples of the last substep. */
static void electrical_monitors(act_unit_t *u, mce_chan_t *c, double dt)
{
    bool ema = (u->kind == ACT_KIND_EMA);
    double imax = imax_of(u);
    double rexp = r_expected(u, c);
    double tol = ema ? MCE_EMA_ISENSE_TOL : MCE_DDV_ISENSE_TOL;

    if (persist(&c->tm_isense, fabs(c->isense_f) > tol, dt, MCE_ISENSE_PERSIST)) {
        c->bit |= HAL_MCE_BIT_ISENSE;
    }
    if (c->state == HAL_MCE_ST_TEST) {
        c->test_imax = fmax(c->test_imax, fabs(c->i_mon));
    }
    if (c->isolated) {
        c->tm_open = c->tm_short = c->tm_oc = c->tm_vout = 0.0;
        return;
    }
    {
        /* the current cannot follow its demand */
        double imin = ema ? MCE_EMA_OPEN_IMIN : MCE_DDV_OPEN_IMIN;
        bool open = (c->idem_f > imin) && (c->iabs_f < MCE_OPEN_IFRAC * c->idem_f);
        if (persist(&c->tm_open, open, dt, MCE_COIL_PERSIST)) {
            c->bit |= HAL_MCE_BIT_COIL_OPEN;
        }
    }
    {
        /* resistance seen by the bridge (filters in mce_inner), armed once settled */
        double i2min = ema ? MCE_EMA_REST_I2 : MCE_DDV_REST_I2;
        bool shorted = (c->on_t >= MCE_REST_SETTLE) && (c->r_den > i2min) &&
                       (c->r_num < MCE_RSHORT_FRAC * rexp * c->r_den);
        if (persist(&c->tm_short, shorted, dt, MCE_COIL_PERSIST)) {
            c->bit |= HAL_MCE_BIT_COIL_SHORT;
        }
    }
    if (persist(&c->tm_oc, c->i_peak > MCE_OVERCURRENT * imax, dt, MCE_OVERCURRENT_PERSIST)) {
        /* over-current: a low impedance means a shorted coil, else the power stage */
        double r = fabs(c->v_b) / fmax(fabs(c->i_mon), ACT_EPS);
        c->bit |= (r < MCE_RSHORT_FRAC * rexp) ? HAL_MCE_BIT_COIL_SHORT : HAL_MCE_BIT_PWR_STAGE;
    }
    if (persist(&c->tm_vout, fabs(c->v_b - c->v_cmd) > MCE_VOUT_TOL * c->vbus, dt, MCE_VOUT_PERSIST)) {
        c->bit |= HAL_MCE_BIT_PWR_STAGE;
    }
}

/** Temperature, supply, secondary-slide and jam monitors. */
static void other_monitors(act_unit_t *u, uint8_t k, double dt)
{
    mce_chan_t *c = &u->ch[k];
    bool hot = (c->t_coil > MCE_TCOIL_LIMIT) || (c->t_elec > MCE_TELEC_LIMIT);
    bool warm = (c->t_coil > MCE_TCOIL_WARN) || (c->t_elec > MCE_TELEC_WARN);
    if (persist(&c->tm_temp, hot, dt, MCE_TEMP_PERSIST)) {
        c->bit |= HAL_MCE_BIT_OVERTEMP;
    }
    c->bit = warm ? (c->bit | HAL_MCE_BIT_TEMP_WARN) : (c->bit & ~HAL_MCE_BIT_TEMP_WARN);
    c->bit = (c->vbus < MCE_UNDERVOLT) ? (c->bit | HAL_MCE_BIT_UNDERVOLT) : (c->bit & ~HAL_MCE_BIT_UNDERVOLT);
    if ((u->kind == ACT_KIND_EHSA) && (fabs(u->xsec) > DDV_SEC_SWITCH_M)) {
        c->bit |= HAL_MCE_BIT_SEC_SLIDE;
    }
    if ((c->state == HAL_MCE_ST_ENGAGED) && !(u->bypass[0] && u->bypass[1])) {
        /* jam: large error, ram not moving although powered, and every engaged channel on the
           intra-actuator link commanding the same and seeing the same error (so one channel's
           faulty LVDT is not a jam) */
        double err = c->pos_cmd - c->pos_meas;
        bool agree = true;
        uint8_t j;
        for (j = 0; j < ACT_CH; j++) {
            const mce_chan_t *o = &u->ch[j];
            if ((j != k) && (c->iccl_age[j] < MCE_ICCL_TIMEOUT) && (o->state == HAL_MCE_ST_ENGAGED)) {
                double oerr = o->pos_cmd - o->pos_meas;
                if ((fabs(o->pos_cmd - c->pos_cmd) > MCE_JAM_CMD_AGREE) || (fabs(oerr) <= MCE_JAM_ERR) ||
                    (oerr * err < 0.0)) {
                    agree = false;
                }
            }
        }
        if ((fabs(err) > MCE_JAM_ERR) && agree) {
            if ((c->tm_jam <= 0.0) || (fabs(c->pos_meas - c->jam_ref) > MCE_JAM_MOVE)) {
                c->jam_ref = c->pos_meas;
                c->tm_jam = dt;
            } else {
                c->tm_jam += dt;
            }
            if (c->tm_jam >= MCE_JAM_PERSIST) {
                c->bit |= HAL_MCE_BIT_JAM;
            }
        } else {
            c->tm_jam = 0.0;
        }
    } else {
        c->tm_jam = 0.0;
    }
}

/** Channel state machine; the power stage runs only engaged or in the self-test. */
static void state_machine(act_unit_t *u, mce_chan_t *c, double dt)
{
    bool failing = (c->bit & HAL_MCE_BIT_FAILING) != 0u;
    bool low = (c->bit & HAL_MCE_BIT_UNDERVOLT) != 0u;
    bool fresh = c->have_cmd && (c->cmd_age <= MCE_CMD_TIMEOUT);
    switch (c->state) {
    case HAL_MCE_ST_TEST:
        c->test_t += dt;
        if (c->test_t >= MCE_SELFTEST_TIME) {
            if (c->test_imax < MCE_TEST_I_MIN * MCE_TEST_I_FRAC * imax_of(u)) {
                c->bit |= HAL_MCE_BIT_COIL_OPEN;
            }
            if ((c->bit & HAL_MCE_BIT_FAILING) != 0u) {
                c->bit |= HAL_MCE_BIT_PBIT;
                c->state = HAL_MCE_ST_FAILED;
            } else {
                c->state = HAL_MCE_ST_STANDBY;
            }
        }
        break;
    case HAL_MCE_ST_STANDBY:
        if (failing) {
            c->state = HAL_MCE_ST_FAILED;
        } else if (c->discrete && c->cmd_engage && fresh && !low) {
            c->state = HAL_MCE_ST_ENGAGED;
            c->integ = 0.0;
        }
        break;
    case HAL_MCE_ST_ENGAGED:
        if (c->cmd_age > MCE_CMD_TIMEOUT) {
            c->bit |= HAL_MCE_BIT_CMD_TIMEOUT;
        }
        if ((c->bit & HAL_MCE_BIT_FAILING) != 0u) {
            c->state = HAL_MCE_ST_FAILED;
        } else if (!c->discrete || !c->cmd_engage || low) {
            c->state = HAL_MCE_ST_STANDBY;
        }
        break;
    default:
        break;
    }
    c->isolated = !((c->state == HAL_MCE_ST_ENGAGED) || (c->state == HAL_MCE_ST_TEST));
}

void mce_cycle(act_sys_t *s, uint8_t a, uint8_t k, double dt)
{
    act_unit_t *u = &s->u[a];
    mce_chan_t *c = &u->ch[k];
    bool ema = (u->kind == ACT_KIND_EMA);

    if (!c->powered) {
        c->isolated = true;
        c->v_cmd = 0.0;
        c->integ = 0.0;
        return;
    }
    if (u->cf[k].on[MCE_F_HALT]) {
        /* the bridge keeps its last demand until the hardware watchdog isolates it */
        c->halt_t += dt;
        if (c->halt_t >= MCE_WDG_TIMEOUT) {
            c->isolated = true;
        }
        return;
    }
    c->halt_t = 0.0;
    c->vbus = MCE_VBUS + MCE_VBUS_NOISE * act_gauss(s);

    command_in(s, a, k, dt);
    c->discrete = s->discrete[k];
    lvdt_in(s, a, k, dt);
    electrical_monitors(u, c, dt);
    other_monitors(u, k, dt);
    state_machine(u, c, dt);

    if (c->state == HAL_MCE_ST_ENGAGED) {
        double err = c->pos_cmd - c->pos_meas;
        if (ema) {
            double vn = clampd(MCE_EMA_POS_KP * err, -EMA_VMAX, EMA_VMAX);
            c->inner_dem = vn * EMA_STROKE_M * 2.0 * ACT_PI * EMA_GEAR / EMA_LEAD_M;
        } else {
            c->inner_dem = clampd(MCE_DDV_POS_KP * err, -MCE_DDV_SPOOL_DEM_MAX, MCE_DDV_SPOOL_DEM_MAX);
        }
    } else {
        c->inner_dem = 0.0;
        c->pos_cmd = c->have_cmd ? c->pos_cmd : c->pos_meas;
    }
    c->i_peak = 0.0;
}

/** Filter coefficients of the inner loop for a substep (computed once per substep length). */
typedef struct {
    double dt, inv_dt, vel, track, rest, cur;
} inner_coef_t;

static const inner_coef_t *inner_coef(double dt)
{
    static inner_coef_t k = { -1.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    if (dt != k.dt) {
        k.dt = dt;
        k.inv_dt = 1.0 / dt;
        k.vel = dt / (MCE_DDV_SPOOL_VTAU + dt);
        k.track = dt / (MCE_ITRACK_TAU + dt);
        k.rest = dt / (MCE_REST_TAU + dt);
        k.cur = dt / (MCE_CUR_REPORT_TAU + dt);
    }
    return &k;
}

void mce_inner(act_sys_t *s, uint8_t a, uint8_t k, double dt)
{
    const inner_coef_t *kc = inner_coef(dt);
    act_unit_t *u = &s->u[a];
    mce_chan_t *c = &u->ch[k];
    bool ema = (u->kind == ACT_KIND_EMA);
    double imax = imax_of(u);
    double inoise = ema ? MCE_EMA_INOISE : MCE_DDV_INOISE;
    double meas, idem = 0.0;

    if (!c->powered || u->cf[k].on[MCE_F_HALT]) {
        return;
    }
    if (ema) {
        meas = u->w + MCE_SPEED_NOISE * act_uniform(s);
    } else {
        meas = u->xs / DDV_STROKE_M + c->inner_cal + MCE_SPOOL_NOISE * act_uniform(s);
        c->vel_f += ((meas - c->inner_meas) * kc->inv_dt - c->vel_f) * kc->vel;
    }
    c->inner_meas = meas;
    c->i_ctl = c->i_b + inoise * act_uniform(s) + (u->cf[k].on[MCE_F_ISENSE] ? u->cf[k].isense_bias : 0.0);
    c->i_mon = c->i_b + inoise * act_uniform(s);
    {
        /* monitor filters on every sample (last substep's drive and current) */
        double al = kc->track;
        double ar = kc->rest;
        double e = ema ? (EMA_KT * meas) : (DDV_KF * c->vel_f * DDV_STROKE_M);
        c->cur_f += (c->i_ctl - c->cur_f) * kc->cur;
        c->isense_f += ((c->i_ctl - c->i_mon) - c->isense_f) * al;
        if (c->isolated) {
            c->iabs_f = c->idem_f = 0.0;
            c->r_num = c->r_den = 0.0;
            c->on_t = 0.0;
        } else {
            c->iabs_f += (fabs(c->i_ctl) - c->iabs_f) * al;
            c->idem_f += (fabs(c->i_dem) - c->idem_f) * al;
            c->r_num += ((c->v_b - e) * c->i_mon - c->r_num) * ar;
            c->r_den += (c->i_mon * c->i_mon - c->r_den) * ar;
            c->on_t += dt;
        }
    }

    if (c->state == HAL_MCE_ST_ENGAGED) {
        double d = ema ? MCE_EMA_DITHER_A : MCE_DDV_DITHER_A;
        c->dither_t += dt;
        if (c->dither_t >= MCE_DITHER_PERIOD) {
            c->dither_t -= MCE_DITHER_PERIOD;
        }
        if (ema) {
            idem = MCE_EMA_SPEED_KP * (c->inner_dem - meas);
        } else {
            idem = MCE_DDV_SPOOL_KP * (c->inner_dem - meas) - MCE_DDV_SPOOL_KD * c->vel_f;
        }
        idem = clampd(idem + ((c->dither_t < 0.5 * MCE_DITHER_PERIOD) ? d : -d), -imax, imax);
    } else if (c->state == HAL_MCE_ST_TEST) {
        idem = ((c->test_t < 0.5 * MCE_SELFTEST_TIME) ? 1.0 : -1.0) * MCE_TEST_I_FRAC * imax;
    }
    c->i_dem = idem;
    if (!c->isolated) {
        double l = ema ? EMA_L : DDV_L;
        double r = ema ? EMA_R20 : DDV_R20;
        double e = idem - c->i_ctl;
        c->integ = clampd(c->integ + MCE_CUR_WC * r * e * dt, -c->vbus, c->vbus);
        c->v_cmd = clampd(MCE_CUR_WC * l * e + c->integ, -c->vbus, c->vbus);
    } else {
        c->integ = 0.0;
        c->v_cmd = 0.0;
    }
}

void mce_status(act_sys_t *s, uint8_t a, uint8_t k)
{
    act_unit_t *u = &s->u[a];
    mce_chan_t *c = &u->ch[k];
    hal_mce_status_t *st = &c->st;
    bool ema = (u->kind == ACT_KIND_EMA);
    uint8_t j, alive = 0u, disc = 0u;
    if (!c->powered || u->cf[k].on[MCE_F_HALT]) {
        return;
    }
    for (j = 0; j < ACT_CH; j++) {
        if ((j == k) || (c->iccl_age[j] < MCE_ICCL_TIMEOUT)) {
            alive = (uint8_t)(alive | (1u << j));
        }
    }
    if (ema) {
        disc = HAL_MCE_DISC_EMA;
    } else {
        disc = (uint8_t)((u->bypass[0] ? HAL_MCE_DISC_BYPASS1 : 0u) | (u->bypass[1] ? HAL_MCE_DISC_BYPASS2 : 0u));
    }
    if (c->discrete) {
        disc = (uint8_t)(disc | HAL_MCE_DISC_ENGAGE_IN);
    }
    c->seq++;
    if (c->seq == 0u) {
        c->seq = 1u; /* 0 means "no status yet" (act_sys_status) */
    }
    st->seq = c->seq;
    st->state = c->state;
    st->disc = disc;
    st->xalive = alive;
    st->spare = 0u;
    st->bit = c->bit;
    st->pos = (float)c->pos_meas;
    st->inner = (float)c->inner_meas;
    st->cmd = (float)c->pos_cmd;
    st->current = (float)c->cur_f;
    st->temp_coil = (float)c->t_coil;
    st->temp_elec = (float)c->t_elec;
    st->supply = (float)c->vbus;
    st->dp[0] = ema ? 0.0f : (float)u->dp[0];
    st->dp[1] = ema ? 0.0f : (float)u->dp[1];
    st->check = mce_status_check(a, k, st);
}
