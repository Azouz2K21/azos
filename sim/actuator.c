/**
 * @file actuator.c
 * @brief Physics of the flight-control actuators and their MCE power stages (verification
 *        environment): coil electrics, direct-drive valve, tandem ram, brushless motor and ball
 *        screw, rotor loads, heating. The MCE firmware is in mce.c.
 *
 * Integration: the MCE firmware cycle and the ram loads run once per world step (1.6 kHz); the
 * inner loops, coil currents, spool and motor dynamics run ACT_SUBSTEPS times per step. Coil
 * currents use the exact solution of the R-L circuit over a substep. Not airborne software.
 */
#include <math.h>
#include <string.h>

#include "actuator.h"
#include "bcu_link.h"
#include "mon_link.h"
#include "actuator_params.h"
#include "bus_icd.h"
#include "mce_icd.h"

static double clampd(double x, double lo, double hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

static double sgn(double x)
{
    return (x > 0.0) ? 1.0 : ((x < 0.0) ? -1.0 : 0.0);
}

static uint32_t xorshift(uint32_t *st)
{
    uint32_t x = *st;
    x ^= x << ACT_XS_A;
    x ^= x >> ACT_XS_B;
    x ^= x << ACT_XS_C;
    *st = x;
    return x;
}

double act_gauss(act_sys_t *s)
{
    double sum = 0.0;
    int i;
    for (i = 0; i < ACT_GAUSS_N; i++) {
        sum += (double)xorshift(&s->rng) * ACT_U32_SCALE;
    }
    return (sum - ACT_GAUSS_MEAN) * ACT_GAUSS_SCALE;
}

double act_uniform(act_sys_t *s)
{
    return ((double)xorshift(&s->rng) * ACT_U32_SCALE * SIM_U11_SPAN - 1.0) * ACT_UNI_SCALE;
}

/** Screw travel per motor radian, m/rad. */
static double ema_lead_per_rad(void)
{
    return EMA_LEAD_M / (PHYS_TWO_PI * EMA_GEAR);
}

double act_rated_current(const act_unit_t *u)
{
    return (u->kind == ACT_KIND_EMA) ? EMA_IMAX : DDV_IMAX;
}

void act_sys_init(act_sys_t *s, uint32_t seed)
{
    uint8_t a, k;
    memset(s, 0, sizeof(*s));
    s->rng = seed | 1u;
    for (k = 0; k < ACT_CH; k++) {
        s->supply[k] = MCE_VBUS;
    }
    for (a = 0; a < ACT_N; a++) {
        act_unit_t *u = &s->u[a];
        u->kind = (a == HAL_ACT_TAIL) ? ACT_KIND_EMA : ACT_KIND_EHSA;
        u->azimuth = (a == HAL_ACT_LEFT) ? LOAD_AZ_LEFT_RAD : ((a == HAL_ACT_RIGHT) ? LOAD_AZ_RIGHT_RAD : 0.0);
        for (k = 0; k < ACT_CH; k++) {
            u->ch[k].lvdt_cal = MCE_LVDT_CAL_SD * act_gauss(s);
            u->ch[k].inner_cal = (u->kind == ACT_KIND_EHSA) ? MCE_SPOOL_CAL_SD * act_gauss(s) : 0.0;
        }
    }
}

void act_faults_clear(act_sys_t *s)
{
    uint8_t a;
    for (a = 0; a < ACT_N; a++) {
        act_unit_t *u = &s->u[a];
        u->f_spool_jam = false;
        u->f_bypass[0] = u->f_bypass[1] = false;
        if (u->spool_jammed) {
            u->spool_jammed = false;
            u->xsec = 0.0;
        }
        memset(u->cf, 0, sizeof(u->cf));
    }
    memset(s->bk_open, 0, sizeof(s->bk_open));
}

void act_sys_reset(act_sys_t *s, const double pos[ACT_N])
{
    uint8_t a, k;
    act_faults_clear(s);
    for (a = 0; a < ACT_N; a++) {
        act_unit_t *u = &s->u[a];
        u->x = clampd(pos[a], -1.0, 1.0);
        u->xdot = 0.0;
        u->xs = u->vs = u->xsec = u->xj = 0.0;
        u->spool_jammed = false;
        u->w = 0.0;
        u->dp[0] = u->dp[1] = 0.0;
        for (k = 0; k < ACT_CH; k++) {
            mce_chan_t *c = &u->ch[k];
            double lc = c->lvdt_cal, ic = c->inner_cal;
            memset(c, 0, sizeof(*c));
            c->lvdt_cal = lc;
            c->inner_cal = ic;
            c->t_coil = c->t_elec = MCE_T_AMB;
            c->lvdt_a = ACT_LVDT_K * (1.0 + u->x);
            c->lvdt_b = ACT_LVDT_K * (1.0 - u->x);
            c->pos_meas = c->pos_cmd = u->x;
            c->vbus = MCE_VBUS;
            c->isolated = true;
            c->powered = false; /* powered up by the next act_sys_command of a powered lane */
        }
    }
}

void act_sys_power(act_sys_t *s, uint8_t lane, bool discrete, bool powered)
{
    uint8_t a;
    if (lane >= ACT_CH) {
        return;
    }
    s->discrete[lane] = discrete;
    for (a = 0; a < ACT_N; a++) {
        mce_chan_t *c = &s->u[a].ch[lane];
        if (powered && !c->powered) {
            c->powered = true;
            mce_power_up(c);
            c->bk_mode = false; /* a power cycle is a reset of the backup latch */
            c->bk_have = false;
            c->bk_engage = c->bk_reset = c->bk_fault = false;
            c->lane_drv = false;
            c->bk_nolane_t = 0.0;
            c->mon_have = false;
            c->rx_new = false; /* a frame left in the mailbox is not a new command */
            memset(&c->e2e_rx, 0, sizeof(c->e2e_rx));
            memset(c->e2e_tx, 0, sizeof(c->e2e_tx));
        } else if (!powered) {
            c->powered = false;
        }
    }
}

void act_sys_supply(act_sys_t *s, uint8_t lane, double volts)
{
    if (lane < ACT_CH) {
        s->supply[lane] = volts;
    }
}

void act_sys_backup_switch(act_sys_t *s, bool closed)
{
    s->bk_switch = closed;
}

void act_sys_backup_open(act_sys_t *s, uint8_t act, uint8_t ch, bool open)
{
    if ((act < ACT_N) && (ch < ACT_CH)) {
        s->bk_open[act][ch] = open;
    }
}

void act_sys_backup_cmd(act_sys_t *s, const uint8_t *frame)
{
    bcu_cmd_frame_t f;
    uint8_t a, k;
    if (!bcu_link_cmd_decode(frame, &f)) {
        return; /* sync or CRC wrong: no channel takes it */
    }
    for (a = 0; a < ACT_N; a++) {
        for (k = 0; k < ACT_CH; k++) {
            mce_chan_t *c = &s->u[a].ch[k];
            if (!c->powered || s->u[a].cf[k].on[MCE_F_HALT] || s->bk_open[a][k]) {
                continue;
            }
            if (c->bk_have && f.seq == c->bk_seq) {
                continue; /* the same frame again is not a new command */
            }
            c->bk_have = true;
            c->bk_seq = f.seq;
            c->bk_age = 0.0;
            c->bk_pos = (double)f.pos[a] / (double)BCU_Q15_ONE;
            c->bk_engage = (f.flags & BCU_CMD_F_ENGAGE) != 0u;
            c->bk_reset = (f.flags & BCU_CMD_F_RESET) != 0u;
            c->bk_fault = (f.flags & BCU_CMD_F_FAULT) != 0u;
        }
    }
}

bool act_sys_backup_status(const act_sys_t *s, uint8_t act, uint8_t ch, uint8_t *frame)
{
    const mce_chan_t *c;
    bcu_sts_frame_t f;
    double x;
    if ((act >= ACT_N) || (ch >= ACT_CH)) {
        return false;
    }
    c = &s->u[act].ch[ch];
    if (!c->powered || s->u[act].cf[ch].on[MCE_F_HALT]) {
        return false;
    }
    x = (c->pos_meas < -1.0) ? -1.0 : ((c->pos_meas > 1.0) ? 1.0 : c->pos_meas);
    f.act = act;
    f.ch = ch;
    f.seq = c->bk_seq;
    f.flags = 0u;
    if (c->lane_drv) f.flags = (uint8_t)(f.flags | BCU_STS_F_LANE);
    if ((c->state == HAL_MCE_ST_ENGAGED) && c->bk_mode) f.flags = (uint8_t)(f.flags | BCU_STS_F_BACKUP);
    if (c->bk_mode) f.flags = (uint8_t)(f.flags | BCU_STS_F_LATCH); /* engaged or standing by (IR-MCE-06) */
    if (c->state == HAL_MCE_ST_FAILED) f.flags = (uint8_t)(f.flags | BCU_STS_F_FAILED);
    if (s->bk_switch) f.flags = (uint8_t)(f.flags | BCU_STS_F_SWITCH);
    f.pos = (int16_t)lrint(x * (double)BCU_Q15_ONE);
    bcu_link_sts_encode(&f, frame);
    return true;
}

bool act_sys_mon_tap(const act_sys_t *s, uint8_t act, uint8_t ch, uint8_t *frame)
{
    const mce_chan_t *c;
    mon_tap_frame_t f;
    double x;
    if ((act >= ACT_N) || (ch >= ACT_CH)) {
        return false;
    }
    c = &s->u[act].ch[ch];
    if (!c->powered || s->u[act].cf[ch].on[MCE_F_HALT]) {
        return false;
    }
    x = (c->pos_cmd < -1.0) ? -1.0 : ((c->pos_cmd > 1.0) ? 1.0 : c->pos_cmd);
    f.act = act;
    f.ctr = c->mon_ctr;
    f.flags = 0u;
    if (c->lane_drv) f.flags = (uint8_t)(f.flags | MON_TAP_F_DRIVEN);
    if (c->bk_mode) f.flags = (uint8_t)(f.flags | MON_TAP_F_BACKUP);
    f.cmd = (int16_t)lrint(x * (double)MON_Q15_ONE);
    mon_tap_encode(&f, frame);
    return true;
}

void act_sys_mon_status(act_sys_t *s, uint8_t ch, const uint8_t *frame)
{
    mon_sts_frame_t f;
    uint8_t a;
    if ((ch >= ACT_CH) || !mon_sts_decode(frame, &f)) {
        return; /* sync or CRC wrong: no channel takes it */
    }
    for (a = 0; a < ACT_N; a++) {
        mce_chan_t *c = &s->u[a].ch[ch];
        if (!c->powered || s->u[a].cf[ch].on[MCE_F_HALT] || (c->mon_have && (f.seq == c->mon_seq))) {
            continue; /* the same frame again is not news */
        }
        c->mon_have = true;
        c->mon_seq = f.seq;
        c->mon_age = 0.0;
        c->mon_flags = f.flags;
    }
}

void act_sys_echo(act_sys_t *s, uint8_t lane, uint8_t act, bool on, double cmd)
{
    if ((lane < ACT_CH) && (act < ACT_N)) {
        s->u[act].ch[lane].echo_on = on;
        s->u[act].ch[lane].echo = cmd;
    }
}

bool act_sys_bus_cmd(act_sys_t *s, uint8_t lane, uint8_t act, const uint8_t *data, uint8_t dlc)
{
    mce_chan_t *c;
    if ((lane >= ACT_CH) || (act >= ACT_N) || (dlc > BP_CAN_DATA_MAX)) {
        return false;
    }
    c = &s->u[act].ch[lane];
    if (!c->powered || s->u[act].cf[lane].on[MCE_F_HALT] || s->u[act].cf[lane].on[MCE_F_BUS]) {
        return false;
    }
    memcpy(c->rx_data, data, BP_CAN_DATA_MAX);
    c->rx_dlc = dlc;
    c->rx_new = true;
    return true;
}

bool act_sys_bus_status(act_sys_t *s, uint8_t lane, uint8_t act, uint8_t def, float lvdt, bool lvdt_ok,
                        uint8_t data[BP_CAN_DATA_MAX])
{
    hal_mce_status_t st;
    mce_chan_t *c;
    if (!act_sys_status(s, lane, act, &st)) {
        return false;
    }
    c = &s->u[act].ch[lane];
    if (def == (uint8_t)BC_ACT_STS1) {
        st.pos = lvdt;
        mce_icd_sts1_encode(&st, lvdt_ok, data);
        e2e_protect(&c->e2e_tx[0], bus_can_data_id(def, act, lane), data, bus_can_defs[def].dlc);
    } else {
        mce_icd_sts2_encode(&st, data);
        e2e_protect(&c->e2e_tx[1], bus_can_data_id((uint8_t)BC_ACT_STS2, act, lane), data,
                    bus_can_defs[BC_ACT_STS2].dlc);
    }
    return true;
}

bool act_sys_status(const act_sys_t *s, uint8_t lane, uint8_t act, hal_mce_status_t *out)
{
    const mce_chan_t *c;
    if ((lane >= ACT_CH) || (act >= ACT_N)) {
        return false;
    }
    c = &s->u[act].ch[lane];
    if (!c->powered || s->u[act].cf[lane].on[MCE_F_HALT] || s->u[act].cf[lane].on[MCE_F_BUS] || (c->seq == 0u)) {
        return false;
    }
    *out = c->st;
    return true;
}

double act_force_fight_pct(const act_unit_t *u)
{
    double lo = 0.0, hi = 0.0;
    uint8_t k, n = 0;
    for (k = 0; k < ACT_CH; k++) {
        const mce_chan_t *c = &u->ch[k];
        if (c->powered && !c->isolated) {
            lo = (n == 0u) ? c->cur_f : fmin(lo, c->cur_f);
            hi = (n == 0u) ? c->cur_f : fmax(hi, c->cur_f);
            n++;
        }
    }
    return (n < ACT_FIGHT_MIN_CH) ? 0.0 : ACT_PERCENT * ACT_FIGHT_K * (hi - lo) / act_rated_current(u);
}

/* ---- Physics ---------------------------------------------------------------------------------- */

/** Rotor loads on the rams (once per step). */
static void loads(act_sys_t *s, const heli_t *h, double dt)
{
    double wr = h->omega / LOAD_OMEGA0;
    double wr2 = wr * wr;
    double steady = LOAD_MR_BASE_N * wr2 + LOAD_MR_PER_KN * fmax(h->thrust, 0.0) / ACT_N_PER_KN;
    uint8_t a;
    s->psi_rotor = fmod(s->psi_rotor + h->omega * dt, PHYS_TWO_PI);
    for (a = 0; a < ACT_N; a++) {
        act_unit_t *u = &s->u[a];
        if (u->kind == ACT_KIND_EMA) {
            u->load = -LOAD_TR_STIFF_N * (u->x - LOAD_TR_FLAT_POS) * wr2;
        } else {
            double vib = LOAD_MR_VIB_FRAC * sin(LOAD_MR_BLADES * (s->psi_rotor + u->azimuth));
            u->load = -steady * (1.0 + vib) - LOAD_MR_STIFF_N * u->x * wr2;
        }
    }
}

/** Circuit seen by a coil for this step: Thevenin equivalent of the power stage (and of a short
    across the coil), total resistance and the R-L decay over a substep. */
static void coil_prepare(act_unit_t *u, uint8_t k, double ds)
{
    mce_chan_t *c = &u->ch[k];
    const mce_fault_t *f = &u->cf[k];
    bool ema = (u->kind == ACT_KIND_EMA);
    double r20 = ema ? EMA_R20 : DDV_R20;
    double l = ema ? EMA_L : DDV_L;
    double rc = r20 * (1.0 + ACT_ALPHA_CU * (c->t_coil - ACT_T_REF));
    bool sh = f->on[MCE_F_COIL_SHORT];
    double rs = ema ? ACT_FLT_EMA_SHORT_OHM : ACT_FLT_DDV_SHORT_OHM;
    c->k_driven = c->powered && !c->isolated;
    if (c->k_driven) {
        c->k_vfac = sh ? (rs / (rs + MCE_RDS_OHM)) : 1.0;
        c->k_rth = sh ? (MCE_RDS_OHM * rs / (MCE_RDS_OHM + rs)) : MCE_RDS_OHM;
    } else {
        c->k_vfac = 0.0;
        c->k_rth = sh ? (rs * MCE_CLAMP_OHM / (rs + MCE_CLAMP_OHM)) : MCE_CLAMP_OHM;
    }
    c->k_rt = rc + c->k_rth;
    c->k_grt = 1.0 / c->k_rt;
    c->k_grds = 1.0 / MCE_RDS_OHM;
    c->k_decay = exp(-c->k_rt * ds / l);
}

/** Coil (or winding set) current over a substep; power-stage output voltage and current. */
static void coil_step(act_unit_t *u, uint8_t k, double vel)
{
    mce_chan_t *c = &u->ch[k];
    const mce_fault_t *f = &u->cf[k];
    double kb = (u->kind == ACT_KIND_EMA) ? EMA_KT : DDV_KF;
    double vb = c->k_driven ? (f->on[MCE_F_STUCK_ON] ? c->vbus : c->v_cmd) : 0.0;
    double vth = vb * c->k_vfac;
    if (f->on[MCE_F_COIL_OPEN]) {
        c->i = 0.0;
    } else {
        double iinf = (vth - kb * vel) * c->k_grt;
        c->i = iinf + (c->i - iinf) * c->k_decay;
    }
    c->v_b = vb;
    c->i_b = c->k_driven ? (vb - (vth - c->k_rth * c->i)) * c->k_grds : 0.0;
    c->i_peak = fmax(c->i_peak, fabs(c->i_b));
}

/** Direct-drive valve: primary slide, or primary and secondary together once jammed. */
static void spool_step(act_unit_t *u, double p_ratio, double dt)
{
    double fm = DDV_KF * (u->ch[ACT_CH_A].i + u->ch[ACT_CH_B].i + u->ch[ACT_CH_C].i);
    double ks = DDV_SPRING + DDV_FLOWFORCE * p_ratio;
    double xmax = DDV_STOP * DDV_STROKE_M;
    double fn = fm - ks * u->xs - DDV_DAMP * u->vs;
    if (u->f_spool_jam && !u->spool_jammed) {
        u->spool_jammed = true;
        u->xj = u->xs;
        u->xsec = 0.0;
    }
    if (!u->spool_jammed) {
        u->vs += fn / DDV_MASS * dt;
        u->xs += u->vs * dt;
    } else if ((u->xsec == 0.0) && (fabs(fn) <= DDV_SEC_PRELOAD)) {
        u->vs = 0.0; /* held by the secondary slide preload */
    } else {
        double dir = (u->xsec != 0.0) ? sgn(u->xsec) : sgn(fn);
        double xn;
        u->vs += (fn - dir * DDV_SEC_PRELOAD - DDV_SEC_SPRING * u->xsec) / DDV_MASS * dt;
        xn = u->xsec + u->vs * dt;
        if (xn * dir < 0.0) {
            xn = 0.0; /* back in its detent */
            u->vs = 0.0;
        }
        u->xsec = xn;
        u->xs = u->xj + u->xsec;
    }
    if (fabs(u->xs) > xmax) {
        u->xs = sgn(u->xs) * xmax;
        u->vs = (u->vs * u->xs > 0.0) ? 0.0 : u->vs;
        if (u->spool_jammed) {
            u->xsec = u->xs - u->xj;
        }
    }
}

/** Tandem ram: quasi-static flow through the metering edges against the load. */
static void ram_step(act_unit_t *u, const heli_t *h, uint8_t fault, double dt)
{
    double xo = u->xs / DDV_STROKE_M;
    double fa = u->load / (EHSA_AREA_M2 * ACT_PA_PER_BAR); /* load, bar on one piston area */
    double psum = 0.0, v = 0.0;
    uint8_t hh, n = 0;
    for (hh = 0; hh < HAL_HYD; hh++) {
        if (!u->bypass[hh]) {
            n++;
            psum += h->hyd[hh];
        }
        u->dp[hh] = 0.0;
    }
    if (n == 0u) {
        v = u->load / EHSA_BYPASS_DAMP / EHSA_STROKE_M; /* back-driven through the bypasses */
    } else {
        double sg = sgn(xo);
        double r2 = (psum + sg * fa) / ((double)n * EHSA_P_NOM_BAR);
        if ((sg == 0.0) || (r2 <= 0.0)) {
            r2 = 0.0; /* closed ports or stalled: hydraulic lock */
            for (hh = 0; hh < HAL_HYD; hh++) {
                u->dp[hh] = u->bypass[hh] ? 0.0 : -fa / (double)n;
            }
        } else {
            v = EHSA_VMAX * xo * sqrt(r2);
            for (hh = 0; hh < HAL_HYD; hh++) {
                u->dp[hh] = u->bypass[hh] ? 0.0 : sg * (h->hyd[hh] - EHSA_P_NOM_BAR * r2);
            }
        }
    }
    if (fault == HELI_ACTF_JAM) {
        v = 0.0;
    } else if (fault == HELI_ACTF_SLOW) {
        v = clampd(v, -EHSA_SLOW_RATE, EHSA_SLOW_RATE);
    }
    u->x += v * dt;
    if (fabs(u->x) >= 1.0) {
        u->x = sgn(u->x);
        v = (v * u->x > 0.0) ? 0.0 : v;
    }
    u->xdot = v;
}

/** Brushless motor, gearbox and ball screw. */
static void ema_step(act_unit_t *u, uint8_t fault, double dt)
{
    double kl = ema_lead_per_rad();
    double tm = EMA_KT * (u->ch[ACT_CH_A].i + u->ch[ACT_CH_B].i + u->ch[ACT_CH_C].i);
    double fl = u->load * kl;
    double tl = (fl * u->w < 0.0) ? (fl / EMA_EFF) : (fl * EMA_EFF);
    double fr = -EMA_COULOMB * clampd(u->w / EMA_FRIC_V, -1.0, 1.0) - EMA_VISC * u->w;
    u->w += (tm + tl + fr) / EMA_J * dt;
    if (fault == HELI_ACTF_JAM) {
        u->w = 0.0;
    } else if (fault == HELI_ACTF_SLOW) {
        double wmax = EMA_SLOW_RATE * EMA_STROKE_M / kl;
        u->w = clampd(u->w, -wmax, wmax);
    }
    u->x += u->w * kl / EMA_STROKE_M * dt;
    if (fabs(u->x) >= 1.0) {
        u->x = sgn(u->x);
        u->w = (u->w * u->x > 0.0) ? 0.0 : u->w;
    }
    u->xdot = u->w * kl / EMA_STROKE_M;
}

/** Coil and electronics temperatures (once per step). */
static void thermal(act_unit_t *u, double dt)
{
    bool ema = (u->kind == ACT_KIND_EMA);
    double r20 = ema ? EMA_R20 : DDV_R20;
    double cth = ema ? EMA_COIL_CTH : DDV_COIL_CTH;
    double rth = ema ? EMA_COIL_RTH : DDV_COIL_RTH;
    uint8_t k;
    for (k = 0; k < ACT_CH; k++) {
        mce_chan_t *c = &u->ch[k];
        double pc = c->i * c->i * r20 * (1.0 + ACT_ALPHA_CU * (c->t_coil - ACT_T_REF));
        double pe = (c->powered ? MCE_IDLE_W : 0.0) + c->i_b * c->i_b * MCE_RDS_OHM;
        c->t_coil += (pc - (c->t_coil - MCE_T_AMB) / rth) / cth * dt;
        c->t_elec += (pe - (c->t_elec - MCE_T_AMB) / MCE_ELEC_RTH) / MCE_ELEC_CTH * dt;
        if (u->cf[k].on[MCE_F_OVERTEMP]) {
            c->t_elec += u->cf[k].overtemp_rate * dt;
        }
    }
}

/** Intra-actuator cross-channel link: heartbeats of the running channels. */
static void iccl(act_unit_t *u, double dt)
{
    uint8_t k, j;
    for (k = 0; k < ACT_CH; k++) {
        bool alive = u->ch[k].powered && !u->cf[k].on[MCE_F_HALT];
        for (j = 0; j < ACT_CH; j++) {
            u->ch[j].iccl_age[k] = alive ? 0.0 : (u->ch[j].iccl_age[k] + dt);
        }
    }
}

void act_sys_step(act_sys_t *s, heli_t *h, const heli_in_t *in, double dt)
{
    double ds = dt / (double)ACT_SUBSTEPS;
    double p_ratio = (h->hyd[0] + h->hyd[1]) / (HELI_HYD_SYSTEMS * EHSA_P_NOM_BAR);
    uint8_t a, k;
    int n;

    loads(s, h, dt);
    for (a = 0; a < ACT_N; a++) {
        act_unit_t *u = &s->u[a];
        if (u->kind == ACT_KIND_EHSA) {
            u->bypass[0] = u->f_bypass[0] || (h->hyd[0] < EHSA_BYPASS_OPEN_BAR);
            u->bypass[1] = u->f_bypass[1] || (h->hyd[1] < EHSA_BYPASS_OPEN_BAR);
        }
        for (k = 0; k < ACT_CH; k++) {
            mce_cycle(s, a, k, dt);
            coil_prepare(u, k, ds);
        }
        iccl(u, dt);
    }
    for (n = 0; n < ACT_SUBSTEPS; n++) {
        for (a = 0; a < ACT_N; a++) {
            act_unit_t *u = &s->u[a];
            double vel = (u->kind == ACT_KIND_EMA) ? u->w : u->vs;
            for (k = 0; k < ACT_CH; k++) {
                mce_inner(s, a, k, ds);
                coil_step(u, k, vel);
            }
            if (u->kind == ACT_KIND_EMA) {
                ema_step(u, in->act_fault[a], ds);
            } else {
                spool_step(u, p_ratio, ds);
                ram_step(u, h, in->act_fault[a], ds);
            }
        }
    }
    for (a = 0; a < ACT_N; a++) {
        thermal(&s->u[a], dt);
        for (k = 0; k < ACT_CH; k++) {
            mce_status(s, a, k);
        }
        h->act[a] = s->u[a].x;
    }
}
