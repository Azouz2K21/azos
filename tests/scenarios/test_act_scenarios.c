/**
 * @file test_act_scenarios.c
 * @brief Closed-loop scenario tests of the actuators and their Motor Control Electronics: every
 *        injectable failure in flight, with its detection time, fault code, crew alert and the
 *        transient on the ram and the aircraft; nominal force fight; reconfiguration and reset;
 *        actuator BIT at power-up and in IBIT. Failures are injected with the ground-station
 *        commands ("fault mce ...", "fault act ...").
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "commands.h"
#include "fcs_act.h"
#include "fcs_act_params.h"
#include "fcs_internal.h"
#include "ut.h"
#include "world.h"

#define R2D (180.0 / 3.14159265358979323846)

static world_t W;

/* ---- Helpers ---------------------------------------------------------------------------------- */

static void step(void)
{
    world_step(&W);
    sim_tick(&W);
}

static void run(double s)
{
    long n = (long)(s * WORLD_STEPS_PER_S + 0.5);
    while (n-- > 0) {
        step();
    }
}

static void boot(heli_reset_t mode)
{
    world_init(&W, "");
    if (mode != HELI_RESET_GROUND) {
        world_reset(&W, mode);
    }
}

static int engaged_lanes(void)
{
    int i, n = 0;
    for (i = 0; i < (int)HAL_LANES; i++) n += W.lane[i].relay ? 1 : 0;
    return n;
}

static bool has_cas(int lane, int c)
{
    const msg_tlm_health_t *h = &W.lane[lane].tlm.health;
    int i;
    for (i = 0; i < h->n_cas && i < (int)FCS_CAS_MAX; i++) {
        if (h->cas[i] == (uint8_t)c) return true;
    }
    return false;
}

static bool any_act_cas(int lane)
{
    int c;
    for (c = CAS_ACT_FWD_FAIL; c <= CAS_ACT_TAIL_DEG; c++) {
        if (has_cas(lane, c)) return true;
    }
    return false;
}

/** Fault table entry of a lane: 1 active, 0 recorded but cleared, -1 never set. */
static int fault_state(int lane, fcs_fault_t code, uint8_t detail)
{
    const fcs_p2_t *p2 = &W.lane[lane].fcs.p2;
    int i;
    for (i = 0; i < p2->n_faults; i++) {
        if ((p2->faults[i].code == (uint16_t)code) && (p2->faults[i].detail == detail)) {
            return p2->faults[i].active ? 1 : 0;
        }
    }
    return -1;
}

/** Number of active actuator fault codes (FLT_MCE_* and FLT_ACT_*) on a lane. */
static int act_faults_active(int lane)
{
    const fcs_p2_t *p2 = &W.lane[lane].fcs.p2;
    int i, n = 0;
    for (i = 0; i < p2->n_faults; i++) {
        uint16_t c = p2->faults[i].code;
        if (p2->faults[i].active && (c >= (uint8_t)FLT_MCE_CMD_TIMEOUT) && (c <= (uint8_t)FLT_ACT_IBIT_CHANNEL)) n++;
    }
    return n;
}

static void view_chan(int lane, uint8_t a, uint8_t k, fcs_act_chan_t *c)
{
    fcs_act_view_chan(W.lane[lane].tlm.fcs.act, a, k, c);
}

static void view_unit(int lane, uint8_t a, fcs_act_unit_t *u)
{
    fcs_act_view_unit(W.lane[lane].tlm.fcs.act, a, u);
}

static uint8_t detail(uint8_t a, uint8_t k)
{
    return (uint8_t)(a * FCS_ACT_DETAIL_STRIDE + k);
}

/** What a failure did, observed from the injection on. */
typedef struct {
    double t_mce;     /**< MCE channel isolated or its link heartbeat stopped, s (-1: never). */
    double t_fault;   /**< Fault code active on every lane, s. */
    double t_cas;     /**< Expected alert on lane A, s. */
    double max_err;   /**< Largest |ram - voted command| of the actuator. */
    double max_att;   /**< Largest pitch or roll change, deg. */
    double max_dpsi;  /**< Largest heading change, deg. */
    double max_dalt;  /**< Largest height change, m. */
    double ff_end;    /**< Force fight over the last second, % rated. */
    bool crashed;
} obs_t;

static double phi0, theta0, psi0, alt0;

static void obs_start(obs_t *o)
{
    memset(o, 0, sizeof(*o));
    o->t_mce = o->t_fault = o->t_cas = -1.0;
    phi0 = W.heli.phi;
    theta0 = W.heli.theta;
    psi0 = W.heli.psi;
    alt0 = heli_height(&W.heli);
}

/** Fly, watching actuator a (channel k, or ACT_CH for the actuator) for the fault code and alert. */
static void observe(obs_t *o, double s, uint8_t a, uint8_t k, fcs_fault_t code, uint8_t det, int cas)
{
    long n, steps = (long)(s * WORLD_STEPS_PER_S + 0.5);
    for (n = 0; n < steps; n++) {
        double t = (double)n / WORLD_STEPS_PER_S;
        const act_unit_t *u = &W.acts.u[a];
        int l, on = 0;
        step();
        if ((o->t_mce < 0.0) && (k < ACT_CH) &&
            (u->ch[k].isolated || (u->ch[(k + 1u) % ACT_CH].iccl_age[k] > 0.0))) {
            o->t_mce = t;
        }
        for (l = 0; l < (int)HAL_LANES; l++) on += (fault_state(l, code, det) == 1) ? 1 : 0;
        if ((o->t_fault < 0.0) && (on == (int)HAL_LANES)) o->t_fault = t;
        if ((o->t_cas < 0.0) && has_cas(0, cas)) o->t_cas = t;
        if (W.lane[0].tlm_ok) {
            o->max_err = fmax(o->max_err, fabs(u->x - W.lane[0].tlm.fcs.servo_voted[a]));
        }
        o->max_att = fmax(o->max_att, fmax(fabs(W.heli.phi - phi0), fabs(W.heli.theta - theta0)) * R2D);
        o->max_dpsi = fmax(o->max_dpsi, fabs(remainder(W.heli.psi - psi0, 2.0 * 3.14159265358979)) * R2D);
        o->max_dalt = fmax(o->max_dalt, fabs(heli_height(&W.heli) - alt0));
        if (t > s - 1.0) o->ff_end = fmax(o->ff_end, act_force_fight_pct(u));
        o->crashed = o->crashed || W.heli.crashed;
    }
}

static void print_obs(const char *what, const obs_t *o)
{
    printf("    %-30s MCE %6.1f ms, fault %6.1f ms, alert %6.1f ms | ram err %.3f, att %.2f deg, "
           "hdg %.2f deg, alt %.2f m, force fight %.1f %%\n",
           what, o->t_mce * 1e3, o->t_fault * 1e3, o->t_cas * 1e3, o->max_err, o->max_att, o->max_dpsi,
           o->max_dalt, o->ff_end);
}

/** Hover, trimmed and settled, all twelve channels engaged. */
static void hover_ready(void)
{
    boot(HELI_RESET_HOVER);
    run(9.0);
}

static bool all_channels_engaged(void)
{
    int a, k;
    for (a = 0; a < ACT_N; a++) {
        for (k = 0; k < ACT_CH; k++) {
            if (W.acts.u[a].ch[k].state != HAL_MCE_ST_ENGAGED) return false;
        }
    }
    return true;
}

/* ---- Nominal --------------------------------------------------------------------------------- */

/* @verifies HLR-FCS-170 HLR-FCS-171 HLR-FCS-173 HLR-FCS-174 HLR-FCS-184 HLR-FCS-185 HLR-HAL-040 HLR-HAL-041 LLR-FCS-INP-601 LLR-FCS-OUT-601 LLR-FCS-OUT-602 LLR-FCS-CTL-601 HLR-HAL-062 LLR-HAL-BUS-175 LLR-HAL-BUS-178 */
static void s_act_nominal_force_fight(void)
{
    double ff_sim = 0.0, ff_fcs = 0.0, eq = 0.0, err = 0.0;
    int a, l, phase;
    hover_ready();
    UT_ASSERT(all_channels_engaged());
    for (phase = 0; phase < 2; phase++) {
        long n;
        if (phase == 1) {
            boot(HELI_RESET_CRUISE);
            run(9.0);
        }
        for (n = 0; n < (long)(24.0 * WORLD_STEPS_PER_S); n++) {
            double t = (double)n / WORLD_STEPS_PER_S;
            W.ck.lon = (t > 2.0 && t < 7.0) ? 0.5 : 0.0;
            W.ck.lat = (t > 8.0 && t < 11.0) ? 0.6 : 0.0;
            W.ck.ped = (t > 12.0 && t < 14.0 && phase == 0) ? 0.6 : 0.0;
            if (phase == 0) W.ck.coll = (t > 15.0 && t < 17.0) ? 0.8 : 0.5;
            step();
            for (a = 0; a < ACT_N; a++) {
                fcs_act_unit_t u;
                ff_sim = fmax(ff_sim, act_force_fight_pct(&W.acts.u[a]));
                err = fmax(err, fabs(W.acts.u[a].x - W.lane[0].tlm.fcs.servo_voted[a]));
                for (l = 0; l < (int)HAL_LANES; l++) {
                    view_unit(l, (uint8_t)a, &u);
                    ff_fcs = fmax(ff_fcs, u.ff_pct);
                    eq = fmax(eq, fabs(u.eq));
                }
            }
        }
        UT_ASSERT(all_channels_engaged());
        for (l = 0; l < (int)HAL_LANES; l++) {
            UT_EQ(act_faults_active(l), 0);
            UT_ASSERT(!any_act_cas(l));
            for (a = 0; a < ACT_N; a++) {
                int k;
                for (k = 0; k < ACT_CH; k++) {
                    fcs_act_chan_t c;
                    view_chan(l, (uint8_t)a, (uint8_t)k, &c);
                    UT_EQ(c.state, FCS_CH_ENGAGED);
                    UT_EQ(c.flags, 0);
                    UT_EQ(c.bit, 0);
                }
            }
        }
        UT_ASSERT(!W.heli.crashed);
    }
    printf("    hover and cruise manoeuvres: force fight %.1f %% (simulated), %.0f %% (FCS view), "
           "largest equalisation %.4f, largest ram lag %.3f\n", ff_sim, ff_fcs, eq, err);
    UT_ASSERT(ff_sim < 3.0);
    UT_ASSERT(ff_fcs < 3.0);
    UT_ASSERT(eq <= FCS_ACT_EQ_LIMIT + 1e-4);
}

/* ---- MCE channel failures ---------------------------------------------------------------------- */

typedef struct {
    const char *cmd;      /**< Injection command. */
    uint8_t act, chan;
    fcs_fault_t code;     /**< Expected fault code (detail actuator * 16 + lane). */
    uint8_t state;        /**< Expected FCS view state of the channel. */
    uint8_t flag;         /**< Expected FCS view flag (0: none). */
    double limit;         /**< Fault code on every lane within, s. */
} chan_case_t;

static const chan_case_t k_chan_cases[] = {
    { "fault mce fwd A coil_open", HAL_ACT_FWD, 0, FLT_MCE_COIL_OPEN, FCS_CH_FAILED, 0, 0.06 },
    { "fault mce left B coil_short", HAL_ACT_LEFT, 1, FLT_MCE_COIL_SHORT, FCS_CH_FAILED, 0, 0.05 },
    { "fault mce right C stuck_on", HAL_ACT_RIGHT, 2, FLT_MCE_PWR_STAGE, FCS_CH_FAILED, 0, 0.05 },
    { "fault mce tail A halt", HAL_ACT_TAIL, 0, FLT_MCE_HALT, FCS_CH_LOST, FCS_ACTF_HALT, 0.06 },
    { "fault mce fwd B bus", HAL_ACT_FWD, 1, FLT_MCE_BUS_LOSS, FCS_CH_LOST, FCS_ACTF_BUS, 0.06 },
    { "fault mce tail C lvdt", HAL_ACT_TAIL, 2, FLT_MCE_LVDT, FCS_CH_FAILED, 0, 0.05 },
    { "fault mce left A isense", HAL_ACT_LEFT, 0, FLT_MCE_ISENSE, FCS_CH_FAILED, 0, 0.06 },
    { "fault mce tail B coil_open", HAL_ACT_TAIL, 1, FLT_MCE_COIL_OPEN, FCS_CH_FAILED, 0, 0.06 },
    { "fault mce right A coil_short", HAL_ACT_RIGHT, 0, FLT_MCE_COIL_SHORT, FCS_CH_FAILED, 0, 0.05 },
    { "fault mce tail C stuck_on", HAL_ACT_TAIL, 2, FLT_MCE_PWR_STAGE, FCS_CH_FAILED, 0, 0.05 },
};

/* @verifies HLR-FCS-171 HLR-FCS-172 HLR-FCS-176 HLR-FCS-178 HLR-FCS-179 HLR-FCS-180 HLR-FCS-184 LLR-FCS-ACT-030 LLR-FCS-ACT-031 LLR-FCS-ACT-032 LLR-FCS-ACT-034 LLR-FCS-HLT-601 LLR-FCS-CAS-601 LLR-FCS-CAS-602 */
static void s_act_channel_failures(void)
{
    unsigned i;
    for (i = 0; i < UT_COUNT(k_chan_cases); i++) {
        const chan_case_t *c = &k_chan_cases[i];
        uint8_t a = c->act, k = c->chan, j;
        int l;
        obs_t o;
        fcs_act_chan_t v;
        hover_ready();
        UT_ASSERT(all_channels_engaged());
        obs_start(&o);
        UT_ASSERT(sim_command(&W, c->cmd));
        observe(&o, 5.0, a, k, c->code, detail(a, k), CAS_ACT_FWD_DEG + a);
        print_obs(c->cmd + 10, &o);
        UT_ASSERT(o.t_fault >= 0.0 && o.t_fault <= c->limit);
        UT_ASSERT(o.t_cas >= 0.0 && o.t_cas <= c->limit + 0.05);
        UT_ASSERT(!has_cas(0, CAS_ACT_FWD_FAIL + a));
        for (l = 0; l < (int)HAL_LANES; l++) {
            view_chan(l, a, k, &v);
            UT_EQ(v.state, c->state);
            if (c->flag != 0u) UT_EQ(v.flags & c->flag, c->flag);
        }
        /* reconfigured: the other two channels carry on, no lane lost, small transient */
        for (j = 0; j < ACT_CH; j++) {
            if (j != k) UT_EQ(W.acts.u[a].ch[j].state, HAL_MCE_ST_ENGAGED);
        }
        UT_EQ(engaged_lanes(), 3);
        UT_ASSERT(!o.crashed);
        UT_ASSERT(o.max_err < 0.02);
        UT_ASSERT(o.max_att < 2.0);
        UT_ASSERT(o.max_dpsi < 3.0);
        UT_ASSERT(o.max_dalt < 1.0);
        UT_ASSERT(o.ff_end < 5.0);
    }
}

/* @verifies HLR-FCS-177 HLR-FCS-179 HLR-FCS-180 LLR-FCS-MNT-601 */
static void s_act_channel_reset(void)
{
    obs_t o;
    fcs_act_chan_t v;
    hover_ready();
    obs_start(&o);
    UT_ASSERT(sim_command(&W, "fault mce right B coil_open"));
    observe(&o, 1.0, HAL_ACT_RIGHT, 1, FLT_MCE_COIL_OPEN, detail(HAL_ACT_RIGHT, 1), CAS_ACT_RIGHT_DEG);
    UT_EQ(W.acts.u[HAL_ACT_RIGHT].ch[1].state, HAL_MCE_ST_FAILED);
    /* latched: repairing the coil alone does not re-engage it */
    UT_ASSERT(sim_command(&W, "fault mce right B none"));
    run(1.0);
    UT_EQ(W.acts.u[HAL_ACT_RIGHT].ch[1].state, HAL_MCE_ST_FAILED);
    UT_ASSERT(has_cas(0, CAS_ACT_RIGHT_DEG));
    /* the crew resets the FCCs: the channel self-tests and re-engages, the alert clears */
    world_button(&W, HAL_BTN_FCC_RESET);
    run(1.0);
    UT_EQ(W.acts.u[HAL_ACT_RIGHT].ch[1].state, HAL_MCE_ST_ENGAGED);
    view_chan(0, HAL_ACT_RIGHT, 1, &v);
    UT_EQ(v.state, FCS_CH_ENGAGED);
    UT_EQ(fault_state(0, FLT_MCE_COIL_OPEN, detail(HAL_ACT_RIGHT, 1)), 0);
    run(1.0); /* the alert goes CAS_OFF_DELAY (1 s) after its condition */
    UT_ASSERT(!any_act_cas(0));
    UT_EQ(engaged_lanes(), 3);
    UT_ASSERT(all_channels_engaged());
    /* the fault log names it */
    {
        uint32_t i, seen = W.rep_count;
        bool named = false;
        world_maint(&W, 0, "faultlog");
        run(0.5);
        for (i = seen; i != W.rep_count; i++) {
            named = named || (strstr(W.rep[i % WORLD_REPLIES].text, "MCE COIL OPEN") != NULL);
        }
        UT_ASSERT(named);
    }
}

/* @verifies HLR-FCS-176 HLR-FCS-178 HLR-FCS-179 HLR-FCS-180 HLR-FCS-181 LLR-FCS-ACT-033 LLR-FCS-CAS-011 HLR-FCS-336 */
static void s_act_second_and_third_channel(void)
{
    obs_t o;
    hover_ready();
    UT_ASSERT(sim_command(&W, "fault mce fwd A coil_open"));
    UT_ASSERT(sim_command(&W, "fault mce fwd B coil_short"));
    obs_start(&o);
    observe(&o, 4.0, HAL_ACT_FWD, 1, FLT_MCE_COIL_SHORT, detail(HAL_ACT_FWD, 1), CAS_ACT_FWD_DEG);
    print_obs("fwd A and B (one channel left)", &o);
    UT_EQ(W.acts.u[HAL_ACT_FWD].ch[2].state, HAL_MCE_ST_ENGAGED);
    UT_ASSERT(has_cas(0, CAS_ACT_FWD_DEG));
    UT_ASSERT(o.max_err < 0.03);
    UT_ASSERT(o.max_att < 2.0);
    UT_ASSERT(!o.crashed);
    /* the last channel fails: no channel left, ACT FWD FAIL */
    obs_start(&o);
    UT_ASSERT(sim_command(&W, "fault mce fwd C coil_open"));
    observe(&o, 1.0, HAL_ACT_FWD, 2, FLT_ACT_NO_CHANNEL, HAL_ACT_FWD, CAS_ACT_FWD_FAIL);
    print_obs("fwd C as well (no channel)", &o);
    UT_ASSERT(o.t_fault >= 0.0 && o.t_fault <= 0.3);
    UT_ASSERT(o.t_cas >= 0.0 && o.t_cas <= 0.3);
    UT_ASSERT(!has_cas(0, CAS_ACT_FWD_DEG)); /* FAIL replaces DEGRADED */
}

/* @verifies HLR-FCS-178 HLR-FCS-179 HLR-FCS-180 */
static void s_act_overtemperature(void)
{
    obs_t o;
    double t_warn = -1.0;
    long n;
    hover_ready();
    obs_start(&o);
    UT_ASSERT(sim_command(&W, "fault mce right C overtemp 30"));
    for (n = 0; n < (long)(5.0 * WORLD_STEPS_PER_S) && t_warn < 0.0; n++) {
        step();
        if (fault_state(0, FLT_MCE_TEMP_WARN, detail(HAL_ACT_RIGHT, 2)) == 1) t_warn = (double)n / WORLD_STEPS_PER_S;
    }
    UT_ASSERT(t_warn > 0.0);
    UT_ASSERT(!any_act_cas(0)); /* a warning only: logged, no alert */
    UT_EQ(W.acts.u[HAL_ACT_RIGHT].ch[2].state, HAL_MCE_ST_ENGAGED);
    observe(&o, 3.0, HAL_ACT_RIGHT, 2, FLT_MCE_OVERTEMP, detail(HAL_ACT_RIGHT, 2), CAS_ACT_RIGHT_DEG);
    printf("    over-temperature 30 K/s: TEMP WARN fault at %.2f s, OVERTEMP fault %.2f s later, alert %.2f s\n",
           t_warn, o.t_fault, o.t_cas);
    UT_ASSERT(o.t_fault > 0.0 && o.t_fault < 1.0);
    UT_EQ(W.acts.u[HAL_ACT_RIGHT].ch[2].state, HAL_MCE_ST_FAILED);
    UT_ASSERT(o.max_err < 0.02);
}

/* ---- Actuator failures --------------------------------------------------------------------------- */

/* @verifies HLR-FCS-178 HLR-FCS-179 HLR-FCS-180 */
static void s_act_spool_jam_and_bypass(void)
{
    obs_t o;
    hover_ready();
    obs_start(&o);
    UT_ASSERT(sim_command(&W, "fault act fwd spool"));
    /* the slide jams near null: unseen until the valve must open further than the secondary
       slide's preload allows, and harmless meanwhile */
    observe(&o, 1.0, HAL_ACT_FWD, ACT_CH, FLT_ACT_SPOOL_JAM, HAL_ACT_FWD, CAS_ACT_FWD_DEG);
    UT_ASSERT(o.max_err < 0.03);
    UT_ASSERT(o.max_att < 1.0);
    /* the crew flies forward: the secondary slide opens the valve, the jam is found */
    obs_start(&o);
    W.ck.lon = 0.4;
    observe(&o, 5.0, HAL_ACT_FWD, ACT_CH, FLT_ACT_SPOOL_JAM, HAL_ACT_FWD, CAS_ACT_FWD_DEG);
    print_obs("fwd main valve slide jam, pitch", &o);
    UT_ASSERT(o.t_fault >= 0.0 && o.t_fault <= 0.3);
    UT_ASSERT(o.t_cas >= 0.0 && o.t_cas <= 0.35);
    UT_ASSERT(all_channels_engaged()); /* the secondary slide meters: nothing to disengage */
    /* still controllable: it stops again on the secondary slide */
    W.ck.lon = 0.0;
    run(20.0);
    UT_ASSERT(!W.heli.crashed);
    UT_ASSERT(hypot(W.heli.vel_ned[0], W.heli.vel_ned[1]) < 1.0);
    UT_NEAR(W.acts.u[HAL_ACT_FWD].x, W.lane[0].tlm.fcs.servo_voted[HAL_ACT_FWD], 0.02);

    hover_ready();
    obs_start(&o);
    UT_ASSERT(sim_command(&W, "fault act left bypass1"));
    observe(&o, 3.0, HAL_ACT_LEFT, ACT_CH, FLT_ACT_BYPASS1, HAL_ACT_LEFT, CAS_ACT_LEFT_DEG);
    print_obs("left bypass valve 1 open", &o);
    UT_ASSERT(o.t_fault >= 0.0 && o.t_fault <= 0.3);
    UT_ASSERT(o.t_cas >= 0.0 && o.t_cas <= 0.35);
    UT_ASSERT(o.max_err < 0.02);
    UT_ASSERT(o.max_att < 2.0);
    UT_ASSERT(all_channels_engaged());
    /* the other half of another servo */
    obs_start(&o);
    UT_ASSERT(sim_command(&W, "fault act right bypass2"));
    observe(&o, 3.0, HAL_ACT_RIGHT, ACT_CH, FLT_ACT_BYPASS2, HAL_ACT_RIGHT, CAS_ACT_RIGHT_DEG);
    print_obs("right bypass valve 2 open", &o);
    UT_ASSERT(o.t_fault >= 0.0 && o.t_fault <= 0.3);
    UT_ASSERT(o.t_cas >= 0.0 && o.t_cas <= 0.35);
    UT_ASSERT(o.max_err < 0.02);
    UT_ASSERT(o.max_att < 2.0);
    UT_ASSERT(all_channels_engaged());
}

/* @verifies HLR-FCS-178 HLR-FCS-179 HLR-FCS-181 */
static void s_act_ram_jam(void)
{
    obs_t o;
    hover_ready();
    UT_ASSERT(sim_command(&W, "fault act fwd jam"));
    run(1.0);
    obs_start(&o);
    W.ck.lon = 0.4; /* a jam shows when the command moves */
    observe(&o, 1.0, HAL_ACT_FWD, ACT_CH, FLT_ACT_RAM_JAM, HAL_ACT_FWD, CAS_ACT_FWD_FAIL);
    W.ck.lon = 0.0;
    observe(&o, 14.0, HAL_ACT_FWD, ACT_CH, FLT_ACT_RAM_JAM, HAL_ACT_FWD, CAS_ACT_FWD_FAIL);
    print_obs("fwd ram jam, then pitch input", &o);
    UT_ASSERT(o.t_fault >= 0.0 && o.t_fault <= 0.25);
    UT_ASSERT(o.t_cas >= 0.0 && o.t_cas <= 0.3);
    UT_ASSERT(all_channels_engaged()); /* no channel is to blame: none is disengaged */
    UT_EQ(engaged_lanes(), 3);
    UT_ASSERT(!o.crashed);
    UT_ASSERT(o.max_att < 15.0);

    hover_ready();
    UT_ASSERT(sim_command(&W, "fault act tail jam"));
    run(0.3);
    obs_start(&o);
    W.ck.ped = 0.4;
    observe(&o, 1.0, HAL_ACT_TAIL, ACT_CH, FLT_ACT_RAM_JAM, HAL_ACT_TAIL, CAS_ACT_TAIL_FAIL);
    W.ck.ped = 0.0;
    observe(&o, 8.0, HAL_ACT_TAIL, ACT_CH, FLT_ACT_RAM_JAM, HAL_ACT_TAIL, CAS_ACT_TAIL_FAIL);
    print_obs("tail ram jam, then pedal input", &o);
    UT_ASSERT(o.t_fault >= 0.0 && o.t_fault <= 0.25);
    UT_ASSERT(o.t_cas >= 0.0 && o.t_cas <= 0.3);
    UT_ASSERT(all_channels_engaged());
    UT_ASSERT(!o.crashed);
    UT_ASSERT(o.max_att < 5.0); /* yaw is lost (no tail-rotor control), pitch and roll held */
}

/** LVDT error model hook: channel C of RIGHT reads 5 % of stroke high. */
static double lvdt_offset(void *ctx, int act, int chan, double reading)
{
    (void)ctx;
    return ((act == HAL_ACT_RIGHT) && (chan == 2)) ? reading + 0.05 : reading;
}

/* @verifies HLR-FCS-174 HLR-FCS-175 HLR-FCS-176 HLR-FCS-179 HLR-FCS-180 */
static void s_act_force_fight_disengage(void)
{
    obs_t o;
    fcs_act_chan_t v;
    hover_ready();
    obs_start(&o);
    W.acts.lvdt_hook = lvdt_offset; /* channel C of RIGHT reads 5 % of stroke high */
    observe(&o, 3.0, HAL_ACT_RIGHT, ACT_CH, FLT_ACT_FORCE_FIGHT, detail(HAL_ACT_RIGHT, 2), CAS_ACT_RIGHT_DEG);
    print_obs("right C LVDT 5 % offset", &o);
    UT_ASSERT(o.t_fault >= 0.0 && o.t_fault <= 0.6);
    UT_ASSERT(o.t_cas >= 0.0 && o.t_cas <= 0.65);
    UT_EQ(W.acts.u[HAL_ACT_RIGHT].ch[2].state, HAL_MCE_ST_STANDBY); /* commanded off by lane C */
    UT_EQ(W.acts.u[HAL_ACT_RIGHT].ch[0].state, HAL_MCE_ST_ENGAGED);
    UT_EQ(W.acts.u[HAL_ACT_RIGHT].ch[1].state, HAL_MCE_ST_ENGAGED);
    view_chan(0, HAL_ACT_RIGHT, 2, &v);
    UT_EQ(v.flags & (FCS_ACTF_FFIGHT | FCS_ACTF_DISENGAGE), FCS_ACTF_FFIGHT | FCS_ACTF_DISENGAGE);
    UT_EQ(fault_state(0, FLT_ACT_RAM_JAM, HAL_ACT_RIGHT), -1); /* one channel's LVDT is not a jam */
    UT_ASSERT(o.max_err < 0.03);
    UT_ASSERT(o.ff_end < 5.0);
    UT_EQ(engaged_lanes(), 3);
    W.acts.lvdt_hook = NULL;
}

/* @verifies HLR-FCS-178 HLR-FCS-181 */
static void s_act_hydraulic_loss(void)
{
    int a;
    hover_ready();
    UT_ASSERT(sim_command(&W, "fault hyd 1 fail"));
    run(4.0);
    /* one system lost: its bypass valves open by design, the other half carries on */
    UT_ASSERT(all_channels_engaged());
    UT_EQ(act_faults_active(0), 0);
    UT_ASSERT(!any_act_cas(0));
    UT_ASSERT(!W.heli.crashed);
    UT_ASSERT(sim_command(&W, "fault hyd 2 fail"));
    run(2.0);
    for (a = 0; a < HAL_ACT_TAIL; a++) {
        UT_ASSERT(has_cas(0, CAS_ACT_FWD_FAIL + a)); /* no hydraulic power on the main rams */
    }
    UT_ASSERT(!has_cas(0, CAS_ACT_TAIL_FAIL)); /* the tail EMA is electric */
}

/* ---- Actuator BIT ------------------------------------------------------------------------------ */

/* @verifies HLR-FCS-182 HLR-FCS-179 HLR-FCS-180 */
static void s_act_pbit_open_coil(void)
{
    fcs_act_chan_t v;
    boot(HELI_RESET_GROUND);
    UT_ASSERT(sim_command(&W, "fault mce left C coil_open")); /* present at power-up */
    run(3.0);
    UT_EQ(W.acts.u[HAL_ACT_LEFT].ch[2].state, HAL_MCE_ST_FAILED);
    UT_EQ(W.acts.u[HAL_ACT_LEFT].ch[2].bit & (HAL_MCE_BIT_PBIT | HAL_MCE_BIT_COIL_OPEN),
          HAL_MCE_BIT_PBIT | HAL_MCE_BIT_COIL_OPEN);
    UT_EQ(fault_state(0, FLT_MCE_PBIT, detail(HAL_ACT_LEFT, 2)), 1);
    UT_EQ(fault_state(0, FLT_MCE_COIL_OPEN, detail(HAL_ACT_LEFT, 2)), 1);
    view_chan(0, HAL_ACT_LEFT, 2, &v);
    UT_EQ(v.state, FCS_CH_FAILED);
    /* the lane itself passes PBIT and engages; the actuator runs on two channels */
    UT_EQ(W.lane[0].tlm.health.pbit, BIT_PASS);
    UT_EQ(W.lane[2].tlm.health.pbit, BIT_PASS);
    UT_EQ(engaged_lanes(), 3);
    UT_EQ(W.acts.u[HAL_ACT_LEFT].ch[0].state, HAL_MCE_ST_ENGAGED);
    UT_ASSERT(has_cas(0, CAS_ACT_LEFT_DEG));
}

/* @verifies HLR-FCS-183 LLR-FCS-BIT-601 LLR-FCS-BIT-602 LLR-FCS-BIT-603 */
static void s_act_ibit_channels(void)
{
    int k;
    boot(HELI_RESET_GROUND);
    run(2.0);
    world_button(&W, HAL_BTN_IBIT);
    for (k = 0; k < 400 && W.lane[0].tlm.health.ibit != BIT_PASS && W.lane[0].tlm.health.ibit != BIT_FAIL; k++) {
        run(0.1);
    }
    UT_EQ(W.lane[0].tlm.health.ibit, BIT_PASS);
    UT_EQ(fault_state(0, FLT_ACT_IBIT_CHANNEL, detail(HAL_ACT_TAIL, 1)), -1);
    UT_ASSERT(all_channels_engaged());
    /* lane B's tail channel cannot move the actuator alone: IBIT fails and names it */
    boot(HELI_RESET_GROUND);
    run(2.0);
    UT_ASSERT(sim_command(&W, "fault mce tail B coil_open"));
    run(0.5);
    world_button(&W, HAL_BTN_IBIT);
    for (k = 0; k < 400 && W.lane[0].tlm.health.ibit != BIT_PASS && W.lane[0].tlm.health.ibit != BIT_FAIL; k++) {
        run(0.1);
    }
    UT_EQ(W.lane[0].tlm.health.ibit, BIT_FAIL);
    UT_EQ(fault_state(0, FLT_ACT_IBIT_CHANNEL, detail(HAL_ACT_TAIL, 1)), 0); /* logged */
}

void suite_act_scenarios(void);
void suite_act_scenarios(void)
{
    static const ut_case_t cases[] = {
        { "actuators: nominal force fight in hover and cruise manoeuvres", s_act_nominal_force_fight },
        { "actuators: each MCE channel failure detected and isolated in flight", s_act_channel_failures },
        { "actuators: failed channel latched until an FCC reset", s_act_channel_reset },
        { "actuators: second and third channel failures", s_act_second_and_third_channel },
        { "actuators: MCE over-temperature warning then failure", s_act_overtemperature },
        { "actuators: main valve slide jam and bypass valve open", s_act_spool_jam_and_bypass },
        { "actuators: ram jam of a swashplate servo and of the tail EMA", s_act_ram_jam },
        { "actuators: force fight from an LVDT offset disengages the channel", s_act_force_fight_disengage },
        { "actuators: hydraulic system losses", s_act_hydraulic_loss },
        { "actuators: open coil at power-up found by the MCE self-test", s_act_pbit_open_coil },
        { "actuators: IBIT channel test", s_act_ibit_channels },
    };
    (void)ut_run("Actuators and MCE in closed loop", cases, UT_COUNT(cases));
}
