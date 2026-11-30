/**
 * @file fcs_engine.c
 * @brief Partition P1: full-authority engine control (start, idle, rotor-speed governing,
 *        limiting, failure detection, one engine inoperative, shutdown).
 */
#include <string.h>

#include "fcs_internal.h"
#include "fcs_util.h"

#define N1_FUEL_ON 12.0f        /**< N1 for ignition and fuel during start, %. */
#define N1_STARTER_OFF 50.0f    /**< N1 for starter cut-out, %. */
#define N1_IDLE_REACHED 66.0f   /**< N1 at which the start is complete, %. */
#define N1_IDLE_REF 70.0f       /**< Ground-idle N1, %. */
#define N1_RUNNING_MIN 55.0f    /**< N1 below which a running engine has failed, %. */
#define N1_STOPPED 8.0f         /**< N1 at which a shut-down engine is stopped, %. */
#define TOT_LIGHTOFF 300.0f     /**< TOT rise that shows light-off, deg C. */
#define TOT_START_MAX 850.0f    /**< TOT limit during start, deg C. */
#define LIGHTOFF_FRAMES 1000u   /**< Time allowed for light-off after fuel on (10 s). */
#define START_FRAMES 4500u      /**< Time allowed for a start (45 s). */
#define FAIL_FRAMES 30u         /**< Failure persistence (0.3 s). */
#define NR_REF 100.0f           /**< Governed rotor speed, %. */
#define K_GOV_P 0.03f           /**< Governor proportional gain, per %. */
#define K_GOV_I 0.04f           /**< Governor integral gain, per % s. */
#define K_IDLE_P 0.01f          /**< Idle governor proportional gain, per %. */
#define K_IDLE_I 0.02f          /**< Idle governor integral gain, per % s. */
#define WF_FF0 0.47f            /**< Fuel feedforward at flat pitch. */
#define WF_FF1 0.36f            /**< Fuel feedforward per unit collective. */
#define WF_START 0.12f          /**< Fuel at light-off. */
#define WF_START_RAMP 0.02f     /**< Start fuel ramp, per s. */
#define WF_MIN_RUN 0.18f        /**< Minimum fuel while running (flame-out protection). */
#define WF_ACC 0.5f             /**< Fuel acceleration limit, per s. */
#define WF_DEC 0.8f             /**< Fuel deceleration limit, per s. */
#define K_LIM 0.004f            /**< Topping-limiter gain, fuel per unit of exceedance. */
#define K_SHARE 0.002f          /**< Torque-sharing gain, fuel per % torque difference. */
#define SHARE_MAX 0.05f         /**< Largest torque-sharing fuel increase. */
#define SHARE_N1_MIN 75.0f      /**< Other engine N1 below which sharing stops, %. */

/** Limits: N1 %, TOT deg C, torque %; all engines operating, then one engine inoperative. */
static const float k_lim_aeo[3] = { 102.0f, 850.0f, 100.0f };
static const float k_lim_oei[3] = { 105.0f, 900.0f, 130.0f };

/**
 * @brief Initialise partition P1.
 *
 * @llr LLR-FCS-ENG-010 The P1 initialisation shall clear the P1 data, leaving both engines
 *      OFF with no fuel.
 * @trace HLR-FCS-050
 */
void fcs_p1_init(void *arg, azos_start_t start)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    (void)start;
    (void)memset(&l->p1, 0, sizeof(l->p1));
}

/**
 * @brief Whether an engine state delivers flight power.
 *
 * @llr LLR-FCS-ENG-011 FLY and OEI shall be the power-delivering states.
 * @trace HLR-FCS-053
 */
static bool delivering(fcs_eng_state_t s)
{
    return (s == ENG_FLY) || (s == ENG_OEI);
}

/**
 * @brief Change an engine's state and restart its state timer.
 *
 * @llr LLR-FCS-ENG-012 A state change shall reset the state timer and the failure counter.
 * @trace HLR-FCS-050
 */
static void set_state(fcs_engine_t *e, fcs_eng_state_t s)
{
    if (e->state != s) {
        e->state = s;
        e->timer = 0u;
        e->fail_count = 0u;
    }
}

/**
 * @brief State transitions of one engine.
 *
 * @llr LLR-FCS-ENG-013 OFF: a switch at IDLE or FLY with valid engine data showing N1 at or
 *      above 66 % (an engine already running when this computer starts) shall resume control in
 *      the state of the switch: in FLY with the fuel demand at WF_FF0 + WF_FF1 x collective and
 *      the governor integrator at 0, in IDLE with the fuel demand and the governor integrator at
 *      0.3. Otherwise a switch at IDLE or FLY, without the maintenance start inhibit, shall
 *      begin a START.
 * @llr LLR-FCS-ENG-014 START: when N1 reaches 66 % the state shall become IDLE; the start shall
 *      ABORT when TOT exceeds 850 deg C, when no light-off (TOT above 300 deg C) is seen within
 *      10 s of fuel on, when it lasts more than 45 s, or when the switch returns to OFF.
 * @llr LLR-FCS-ENG-015 IDLE: switch FLY shall give FLY; switch OFF shall give SHUTDOWN.
 *      FLY and OEI: switch IDLE shall give IDLE; switch OFF shall give SHUTDOWN.
 * @llr LLR-FCS-ENG-016 IDLE, FLY and OEI: N1 below 55 % for 0.3 s shall give FAILED.
 * @llr LLR-FCS-ENG-017 FLY shall become OEI in flight when the other engine does not deliver
 *      power, and OEI shall return to FLY when it does again or on the ground.
 * @llr LLR-FCS-ENG-018 SHUTDOWN shall become OFF when N1 falls below 8 %; FAILED and ABORT shall
 *      become OFF when the switch is set to OFF.
 * @trace HLR-FCS-050, HLR-FCS-051, HLR-FCS-055, HLR-FCS-056, HLR-FCS-057
 */
static void transitions(fcs_p1_t *p1, uint8_t i)
{
    fcs_engine_t *e = &p1->e[i];
    const fcs_engine_t *other = &p1->e[1u - i];
    uint8_t sw = p1->in.eng_sw[i];
    float n1 = p1->in.eng[i].n1;
    float tot = p1->in.eng[i].tot;

    if (e->timer < 0xFFFFu) {
        e->timer++;
    }
    switch (e->state) {
    case ENG_OFF:
        if ((sw != HAL_ENG_SW_OFF) && (n1 >= N1_IDLE_REACHED) && p1->in.eng_ok[i]) {
            /* Engine found running after a restart of this computer: resume control. */
            set_state(e, (sw == HAL_ENG_SW_FLY) ? ENG_FLY : ENG_IDLE);
            e->wf = (sw == HAL_ENG_SW_FLY) ? (WF_FF0 + (WF_FF1 * p1->in.coll)) : 0.3f;
            e->gov_int = (sw == HAL_ENG_SW_FLY) ? 0.0f : e->wf;
            e->lit = true;
        } else if ((sw != HAL_ENG_SW_OFF) && !p1->health.inhibit_start) {
            set_state(e, ENG_START);
            e->lit = false;
            e->abort_reason_hot = false;
            e->tot_peak = tot;
            e->wf = 0.0f;
        }
        break;
    case ENG_START:
        if (tot > e->tot_peak) {
            e->tot_peak = tot;
        }
        if (tot > TOT_LIGHTOFF) {
            e->lit = true;
        }
        if (sw == HAL_ENG_SW_OFF) {
            set_state(e, ENG_ABORT);
        } else if (tot > TOT_START_MAX) {
            e->abort_reason_hot = true;
            set_state(e, ENG_ABORT);
        } else if (e->timer > START_FRAMES) {
            set_state(e, ENG_ABORT);
        } else if ((e->wf > 0.0f) && !e->lit && (e->exceed_tot > LIGHTOFF_FRAMES)) {
            set_state(e, ENG_ABORT);
        } else if (e->lit && (n1 >= N1_IDLE_REACHED)) {
            set_state(e, ENG_IDLE);
            e->gov_int = e->wf;
        } else {
            /* starting */
        }
        if (e->wf > 0.0f) {
            e->exceed_tot = (uint16_t)(e->exceed_tot + 1u); /* frames since fuel on */
        } else {
            e->exceed_tot = 0u;
        }
        break;
    case ENG_IDLE:
    case ENG_FLY:
    case ENG_OEI:
        if (sw == HAL_ENG_SW_OFF) {
            set_state(e, ENG_SHUTDOWN);
        } else if ((sw == HAL_ENG_SW_IDLE) && (e->state != ENG_IDLE)) {
            set_state(e, ENG_IDLE);
            e->gov_int = e->wf;
        } else if ((sw == HAL_ENG_SW_FLY) && (e->state == ENG_IDLE)) {
            set_state(e, ENG_FLY);
            e->gov_int = e->wf;
        } else {
            /* keep */
        }
        if (n1 < N1_RUNNING_MIN) {
            e->fail_count++;
            if (e->fail_count >= FAIL_FRAMES) {
                set_state(e, ENG_FAILED);
                e->failed_latched = true;
            }
        } else {
            e->fail_count = 0u;
        }
        if ((e->state == ENG_FLY) && !p1->in.on_ground && !delivering(other->state)) {
            e->state = ENG_OEI;
        } else if ((e->state == ENG_OEI) && (p1->in.on_ground || delivering(other->state))) {
            e->state = ENG_FLY;
        } else {
            /* unchanged */
        }
        break;
    case ENG_SHUTDOWN:
        if (n1 < N1_STOPPED) {
            set_state(e, ENG_OFF);
        } else if ((sw != HAL_ENG_SW_OFF) && (n1 >= N1_IDLE_REACHED)) {
            set_state(e, ENG_IDLE);
        } else {
            /* spooling down */
        }
        break;
    case ENG_FAILED:
    case ENG_ABORT:
    default:
        if (sw == HAL_ENG_SW_OFF) {
            set_state(e, ENG_OFF);
            e->failed_latched = false;
        }
        break;
    }
}

/**
 * @brief Fuel demand and engine discretes of one engine.
 *
 * @llr LLR-FCS-ENG-019 START: the starter shall run while N1 is below 50 %; ignition and fuel
 *      shall be on from N1 12 %, with fuel starting at WF_START and rising at WF_START_RAMP per
 *      second.
 * @llr LLR-FCS-ENG-020 IDLE: fuel shall be governed to N1 70 % by a PI loop.
 * @llr LLR-FCS-ENG-021 FLY and OEI: fuel shall be the feedforward WF_FF0 + WF_FF1 x collective
 *      plus a PI loop on rotor speed toward 100 %, plus torque sharing when both engines fly and
 *      the other engine's N1 is at least SHARE_N1_MIN: K_SHARE x (other torque - own torque),
 *      limited to 0..SHARE_MAX so that sharing only raises the lower engine. The governor
 *      integrator shall not be reduced by the sharing term.
 * @llr LLR-FCS-ENG-022 FLY and OEI: fuel shall be limited by topping loops on N1, TOT and
 *      torque (AEO limits 102 %, 850 deg C, 100 %; OEI limits 105 %, 900 deg C, 130 %), each
 *      giving the present fuel plus K_LIM x margin (scaled), the smallest applying, with the
 *      governor integrator held at the limited value.
 * @llr LLR-FCS-ENG-023 While running, fuel shall change by at most WF_ACC per second up and
 *      WF_DEC per second down and stay at or above WF_MIN_RUN.
 * @llr LLR-FCS-ENG-024 In OFF, SHUTDOWN, FAILED and ABORT the fuel valve shall be closed, with
 *      no fuel, no ignition and no starter.
 * @trace HLR-FCS-050, HLR-FCS-052, HLR-FCS-053, HLR-FCS-054, HLR-FCS-056, HLR-FCS-057, HLR-FCS-058
 */
static void control(fcs_p1_t *p1, uint8_t i, hal_engine_cmd_t *cmd)
{
    fcs_engine_t *e = &p1->e[i];
    const hal_engine_sens_t *s = &p1->in.eng[i];
    float wf = e->wf;

    cmd->starter[i] = false;
    cmd->ignition[i] = false;
    cmd->fuel_valve[i] = false;

    switch (e->state) {
    case ENG_START:
        cmd->starter[i] = (s->n1 < N1_STARTER_OFF);
        if ((s->n1 >= N1_FUEL_ON) || (e->wf > 0.0f)) {
            cmd->ignition[i] = true;
            cmd->fuel_valve[i] = true;
            wf = (e->wf <= 0.0f) ? WF_START : (e->wf + (WF_START_RAMP * FCS_DT));
            if (s->n1 > 60.0f) {
                wf = e->wf + (K_IDLE_P * (N1_IDLE_REF - s->n1) * FCS_DT * 10.0f);
            }
        }
        break;
    case ENG_IDLE:
        cmd->fuel_valve[i] = true;
        e->gov_int = fcs_clamp(e->gov_int + (K_IDLE_I * (N1_IDLE_REF - s->n1) * FCS_DT), 0.1f, 0.6f);
        wf = e->gov_int + (K_IDLE_P * (N1_IDLE_REF - s->n1));
        break;
    case ENG_FLY:
    case ENG_OEI: {
        const float *lim = (e->state == ENG_OEI) ? k_lim_oei : k_lim_aeo;
        float err = NR_REF - p1->in.nr;
        float wf_lim;
        float share = 0.0f;
        cmd->fuel_valve[i] = true;
        e->gov_int = fcs_clamp(e->gov_int + (K_GOV_I * err * FCS_DT), -0.5f, 0.5f);
        if ((p1->e[0].state == ENG_FLY) && (p1->e[1].state == ENG_FLY) &&
            (p1->in.eng[1u - i].n1 >= SHARE_N1_MIN)) {
            share = fcs_clamp(K_SHARE * (p1->in.eng[1u - i].torque - s->torque), 0.0f, SHARE_MAX);
        }
        wf = WF_FF0 + (WF_FF1 * p1->in.coll) + (K_GOV_P * err) + e->gov_int + share;
        wf_lim = e->wf + (K_LIM * (lim[0] - s->n1) * 2.0f);
        if (wf_lim < wf) {
            wf = wf_lim;
        }
        wf_lim = e->wf + (K_LIM * (lim[1] - s->tot) * 0.1f);
        if (wf_lim < wf) {
            wf = wf_lim;
        }
        wf_lim = e->wf + (K_LIM * (lim[2] - s->torque));
        if (wf_lim < wf) {
            wf = wf_lim;
        }
        {
            float g = wf - (WF_FF0 + (WF_FF1 * p1->in.coll) + (K_GOV_P * err) + share);
            if (g < e->gov_int) {
                e->gov_int = g;
            }
        }
        break;
    }
    case ENG_OFF:
    case ENG_SHUTDOWN:
    case ENG_FAILED:
    case ENG_ABORT:
    default:
        wf = 0.0f;
        break;
    }

    if ((e->state == ENG_IDLE) || delivering(e->state)) {
        wf = fcs_clamp(wf, e->wf - (WF_DEC * FCS_DT), e->wf + (WF_ACC * FCS_DT));
        wf = fcs_clamp(wf, WF_MIN_RUN, 1.0f);
    }
    e->wf = fcs_clamp(wf, 0.0f, 1.0f);
    cmd->wf[i] = e->wf;
}

/**
 * @brief Engine control process (100 Hz).
 *
 * @llr LLR-FCS-ENG-025 The engine process shall read the P0 input (keeping the last accepted
 *      one) and the P2 interlocks; without a fresh P0 input it shall hold the fuel demands.
 * @llr LLR-FCS-ENG-026 With a fresh input it shall update each engine's state and fuel and
 *      write the engine commands through the HAL.
 * @llr LLR-FCS-ENG-027 It shall publish to P0 the engine states, whether no engine delivers
 *      power, whether one engine is inoperative, the smallest torque margin to the active
 *      limit (100 when none delivers power), and whether any engine runs or starts.
 * @trace HLR-FCS-050, HLR-FCS-053, HLR-FCS-054, HLR-FCS-056, HLR-FCS-083
 */
void fcs_proc_engine(void *arg)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_p1_t *p1 = &l->p1;
    hal_engine_cmd_t cmd;
    msg_eng_to_fcs_t o;
    msg_tlm_eng_t t;
    uint8_t i;

    p1->in_ok = (azos_sampling_read(l->os, PORT_FCS_TO_ENG, &p1->in, (uint16_t)sizeof(p1->in),
                                    NULL, NULL) == AZOS_OK);
    if (azos_sampling_read(l->os, PORT_HEALTH_TO_ENG, &p1->health, (uint16_t)sizeof(p1->health),
                           NULL, NULL) != AZOS_OK) {
        p1->health.inhibit_start = false;
    }

    (void)memset(&cmd, 0, sizeof(cmd));
    for (i = 0u; i < HAL_ENGINES; i++) {
        if (p1->in_ok) {
            transitions(p1, i);
            control(p1, i, &cmd);
        } else {
            cmd.wf[i] = p1->e[i].wf;
            cmd.fuel_valve[i] = (p1->e[i].wf > 0.0f);
            cmd.ignition[i] = false;
            cmd.starter[i] = false;
        }
    }
    (void)l->hal->ops->engine_write(l->hal->ctx, &cmd);

    (void)memset(&o, 0, sizeof(o));
    o.tq_margin = 100.0f;
    for (i = 0u; i < HAL_ENGINES; i++) {
        const fcs_engine_t *e = &p1->e[i];
        o.state[i] = (uint8_t)e->state;
        if (delivering(e->state)) {
            const float *lim = (e->state == ENG_OEI) ? k_lim_oei : k_lim_aeo;
            float m = lim[2] - p1->in.eng[i].torque;
            if (m < o.tq_margin) {
                o.tq_margin = m;
            }
        }
        if ((e->state == ENG_IDLE) || delivering(e->state) || (e->state == ENG_START)) {
            o.any_running = true;
        }
        if (e->state == ENG_START) {
            o.any_starting = true;
        }
    }
    o.all_out = !delivering(p1->e[0].state) && !delivering(p1->e[1].state);
    o.oei = (p1->e[0].state == ENG_OEI) || (p1->e[1].state == ENG_OEI);
    (void)azos_sampling_write(l->os, PORT_ENG_TO_FCS, &o, (uint16_t)sizeof(o));

    (void)memset(&t, 0, sizeof(t));
    for (i = 0u; i < HAL_ENGINES; i++) {
        t.state[i] = (uint8_t)p1->e[i].state;
        t.sw[i] = p1->in.eng_sw[i];
        t.wf[i] = p1->e[i].wf;
        t.n1[i] = p1->in.eng[i].n1;
        t.tot[i] = p1->in.eng[i].tot;
        t.tq[i] = p1->in.eng[i].torque;
    }
    t.nr = p1->in.nr;
    (void)azos_sampling_write(l->os, PORT_TLM_ENG, &t, (uint16_t)sizeof(t));
}

/**
 * @brief Engine monitoring process (50 Hz).
 *
 * @llr LLR-FCS-ENG-028 The monitoring process shall publish to P2, per engine, the state and
 *      whether TOT, torque and N1 exceed the active limits (torque by more than 2 %), whether
 *      the start aborted and whether a failure is latched; and whether one engine is
 *      inoperative, the rotor speed and whether the aircraft is airborne.
 * @trace HLR-FCS-054, HLR-FCS-055, HLR-FCS-061
 */
void fcs_proc_eng_monitor(void *arg)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_p1_t *p1 = &l->p1;
    msg_eng_status_t *s = &p1->status;
    uint8_t i;

    (void)memset(s, 0, sizeof(*s));
    for (i = 0u; i < HAL_ENGINES; i++) {
        const fcs_engine_t *e = &p1->e[i];
        const float *lim = (e->state == ENG_OEI) ? k_lim_oei : k_lim_aeo;
        bool running = (e->state == ENG_IDLE) || delivering(e->state);
        s->state[i] = (uint8_t)e->state;
        s->overtemp[i] = running && (p1->in.eng[i].tot > lim[1]);
        s->overtorque[i] = running && (p1->in.eng[i].torque > (lim[2] + 2.0f));
        s->n1_high[i] = running && (p1->in.eng[i].n1 > lim[0]);
        s->abort[i] = (e->state == ENG_ABORT);
        s->failed[i] = e->failed_latched;
    }
    s->oei = (p1->e[0].state == ENG_OEI) || (p1->e[1].state == ENG_OEI);
    s->nr = p1->in.nr;
    s->in_flight = !p1->in.on_ground;
    (void)azos_sampling_write(l->os, PORT_ENG_STATUS, s, (uint16_t)sizeof(*s));
}
