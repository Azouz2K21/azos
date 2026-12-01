/**
 * @file fcs_engine.c
 * @brief Partition P1: full-authority engine control (start sequence with crank, light-off and
 *        acceleration phases, start aborts and dry motoring, idle, rotor-speed governing,
 *        limiting, failure detection and automatic relight, one engine inoperative, shutdown).
 */
#include <string.h>

#include "fcs_drivetrain.h"
#include "fcs_filter_params.h"
#include "fcs_internal.h"
#include "fcs_util.h"

#define N1_FUEL_ON 12.0f        /**< N1 for ignition and fuel during start, %. */
#define N1_STARTER_OFF 50.0f    /**< N1 for starter cut-out, %. */
#define N1_IDLE_REACHED 66.0f   /**< N1 at which the start is complete, %. */
#define N1_IDLE_REF 70.0f       /**< Ground-idle N1, %. */
#define N1_RUNNING_MIN 55.0f    /**< N1 below which a running engine has failed, %. */
#define N1_FLT_IDLE 65.0f       /**< Flight-idle N1: the least N1 governed in FLY and OEI, %. */
#define OEI_EXIT_SHARE 0.8f     /**< Other engine's torque, fraction of own, that ends OEI. */
#define OEI_SPLIT_SHARE 0.5f    /**< Other engine's torque, fraction of own, below which OEI arms. */
#define OEI_SPLIT_TQ 25.0f      /**< Own torque above which the split is judged, %. */
#define OEI_SPLIT_N1 5.0f       /**< Other engine's N1 shortfall that confirms the split, %. */
#define N1_STOPPED 8.0f         /**< N1 at which a shut-down engine is stopped, %. */
#define N1_RELIGHT_MIN 15.0f    /**< N1 below which a relight without the starter is given up, %. */
#define N1_HUNG_RISE 1.0f       /**< Smallest N1 rise in a hung-start window, %. */
#define TOT_LIGHTOFF 300.0f     /**< TOT rise that shows light-off, deg C. */
#define TOT_START_MAX 850.0f    /**< TOT limit during start, deg C. */
#define CRANK_FRAMES FCS_FRAMES(15000u)   /**< Time for the starter to reach N1_FUEL_ON (15 s). */
#define LIGHTOFF_FRAMES FCS_FRAMES(10000u) /**< Time allowed for light-off after fuel on (10 s). */
#define HUNG_FRAMES FCS_FRAMES(10000u)     /**< Hung-start window (10 s). */
#define START_FRAMES FCS_FRAMES(45000u)    /**< Time allowed for a whole start (45 s). */
#define RELIGHT_FRAMES FCS_FRAMES(10000u)  /**< Time allowed for an automatic relight (10 s). */
#define MOTOR_FRAMES FCS_FRAMES(10000u)    /**< Dry motoring after an aborted start (10 s). */
#define FAIL_FRAMES FCS_FRAMES(300u)       /**< Failure persistence (0.3 s). */
#define NR_REF 100.0f           /**< Governed rotor speed, %. */
#define K_GOV_P 0.03f           /**< Governor proportional gain, per %. */
#define K_GOV_I 0.04f           /**< Governor integral gain, per % s. */
#define K_GOV_D 0.02f           /**< Governor rotor-speed-rate damping, per %/s. */
#define NR_DOT_TAU 0.05f        /**< Rotor speed rate filter time constant, s. */
#define NR_RAMP 5.0f            /**< Governor reference ramp at rotor run-up, %/s. */
#define K_IDLE_P 0.01f          /**< Idle governor proportional gain, per %. */
#define K_IDLE_I 0.02f          /**< Idle governor integral gain, per % s. */
#define WF_FF0 0.47f            /**< Fuel feedforward at flat pitch. */
#define WF_FF1 0.36f            /**< Fuel feedforward per unit collective. */
#define WF_START 0.12f          /**< Fuel at light-off. */
#define WF_START_RAMP 0.02f     /**< Start fuel ramp, per s. */
#define WF_RELIGHT 0.3f         /**< Fuel at the start of an automatic relight. */
#define WF_RELIGHT_RAMP 0.1f    /**< Relight fuel ramp, per s. */
#define WF_RELIGHT_MAX 0.6f     /**< Largest relight fuel. */
#define WF_MIN_RUN 0.18f        /**< Minimum fuel while running (flame-out protection). */
#define WF_ACC 0.5f             /**< Fuel acceleration limit, per s. */
#define WF_DEC 0.8f             /**< Fuel deceleration limit, per s. */
#define K_LIM 0.004f            /**< Topping-limiter gain, fuel per unit of exceedance. */
#define K_SHARE 0.002f          /**< Torque-sharing gain, fuel per % torque difference. */
#define SHARE_MAX 0.05f         /**< Largest torque-sharing fuel increase. */
#define SHARE_N1_MIN 75.0f      /**< Other engine N1 below which sharing stops, %. */
#define K_SHARE_I 0.004f        /**< Torque-matching integral gain, fuel per % torque per s. */
#define SHARE_DIFF_MAX 20.0f    /**< Torque difference used by the integral, at most, %. */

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
 * @brief Whether an engine state is a phase of a start.
 *
 * @llr LLR-FCS-ENG-029 CRANK, LIGHTOFF and ACCEL shall be the start phases.
 * @trace HLR-FCS-050, HLR-FCS-051
 */
static bool starting(fcs_eng_state_t s)
{
    return (s == ENG_CRANK) || (s == ENG_LIGHTOFF) || (s == ENG_ACCEL);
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
 * @brief Abort a start.
 *
 * @llr LLR-FCS-ENG-030 An abort shall record its reason and change to the given state: MOTOR
 *      after fuel has been injected (no light-off, hot, hung, too long), ABORT otherwise.
 * @trace HLR-FCS-051
 */
static void abort_start(fcs_engine_t *e, fcs_abort_t reason, fcs_eng_state_t next)
{
    e->abort_reason = (uint8_t)reason;
    set_state(e, next);
}

/**
 * @brief Start-phase transitions of one engine.
 *
 * @llr LLR-FCS-ENG-014 CRANK shall change to LIGHTOFF when N1 reaches 12 %; LIGHTOFF shall
 *      change to ACCEL at light-off (TOT above 300 deg C); ACCEL shall change to IDLE when N1
 *      reaches 66 %, with the idle governor integrator set to the present fuel.
 * @llr LLR-FCS-ENG-031 A start shall abort: to ABORT when the switch returns to OFF (SWITCH) or
 *      when CRANK lasts more than 15 s (CRANK); to MOTOR when LIGHTOFF lasts more than 10 s
 *      without light-off (NO_LIGHT), when TOT exceeds 850 deg C in LIGHTOFF or ACCEL (HOT), when
 *      N1 rises by less than 1 % in any 5 s of ACCEL (HUNG), or when the start has lasted more
 *      than 45 s (TIMEOUT).
 * @trace HLR-FCS-051
 */
static void start_transitions(fcs_engine_t *e, uint8_t sw, float n1, float tot)
{
    if (e->start_timer < 0xFFFFu) {
        e->start_timer++;
    }
    if (tot > TOT_LIGHTOFF) {
        e->lit = true;
    }
    if (sw == HAL_ENG_SW_OFF) {
        abort_start(e, ABORT_SWITCH, ENG_ABORT);
    } else if (e->state == ENG_CRANK) {
        if (n1 >= N1_FUEL_ON) {
            set_state(e, ENG_LIGHTOFF);
        } else if (e->timer > CRANK_FRAMES) {
            abort_start(e, ABORT_CRANK, ENG_ABORT);
        } else {
            /* cranking */
        }
    } else if (tot > TOT_START_MAX) {
        abort_start(e, ABORT_HOT, ENG_MOTOR);
    } else if (e->state == ENG_LIGHTOFF) {
        if (e->lit) {
            set_state(e, ENG_ACCEL);
            e->n1_ref = n1;
        } else if (e->timer > LIGHTOFF_FRAMES) {
            abort_start(e, ABORT_NO_LIGHT, ENG_MOTOR);
        } else {
            /* waiting for light-off */
        }
    } else if (n1 >= N1_IDLE_REACHED) {
        set_state(e, ENG_IDLE);
        e->gov_int = e->wf;
    } else if (e->start_timer > START_FRAMES) {
        abort_start(e, ABORT_TIMEOUT, ENG_MOTOR);
    } else if ((e->timer % HUNG_FRAMES) == 0u) {
        if (n1 < (e->n1_ref + N1_HUNG_RISE)) {
            abort_start(e, ABORT_HUNG, ENG_MOTOR);
        } else {
            e->n1_ref = n1;
        }
    } else {
        /* accelerating */
    }
}

/**
 * @brief State transitions of a running engine (IDLE, FLY, OEI).
 *
 * @llr LLR-FCS-ENG-015 IDLE: switch FLY shall give FLY; switch OFF shall give SHUTDOWN.
 *      FLY and OEI: switch IDLE shall give IDLE; switch OFF shall give SHUTDOWN.
 * @llr LLR-FCS-ENG-016 IDLE, FLY and OEI: N1 below 55 % for 0.3 s shall give RELIGHT with the
 *      fuel demand cleared, counting the attempt, when the aircraft is airborne; otherwise
 *      FAILED with the failure latched.
 * @llr LLR-FCS-ENG-017 FLY shall become OEI in flight when the other engine does not deliver
 *      power, or when it is losing power: with this engine's torque above OEI_SPLIT_TQ, the
 *      other's torque below OEI_SPLIT_SHARE times this engine's and its N1 at least OEI_SPLIT_N1
 *      below this engine's. OEI shall return to FLY on the ground, or when the other engine
 *      delivers power again with a torque of at least OEI_EXIT_SHARE times this engine's, so
 *      that the OEI limits stay while a relit engine accelerates.
 * @trace HLR-FCS-050, HLR-FCS-055, HLR-FCS-056, HLR-FCS-059
 */
static void running_transitions(const fcs_p1_t *p1, fcs_engine_t *e, uint8_t i, uint8_t sw, float n1)
{
    const fcs_engine_t *other = &p1->e[1u - i];
    const hal_engine_sens_t *own_s = &p1->in.eng[i];
    const hal_engine_sens_t *oth_s = &p1->in.eng[1u - i];
    bool shared = delivering(other->state) && (oth_s->torque >= (OEI_EXIT_SHARE * own_s->torque));
    bool split = (own_s->torque > OEI_SPLIT_TQ) && (oth_s->torque < (OEI_SPLIT_SHARE * own_s->torque)) &&
                 (oth_s->n1 < (own_s->n1 - OEI_SPLIT_N1));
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
    if ((n1 < N1_RUNNING_MIN) && (e->state != ENG_SHUTDOWN)) {
        e->fail_count++;
        if (e->fail_count >= FAIL_FRAMES) {
            if (!p1->in.on_ground) {
                set_state(e, ENG_RELIGHT);
                e->wf = 0.0f;
                if (e->relights < 0xFFu) {
                    e->relights++;
                }
            } else {
                set_state(e, ENG_FAILED);
                e->failed_latched = true;
            }
        }
    } else {
        e->fail_count = 0u;
    }
    if ((e->state == ENG_FLY) && !p1->in.on_ground && (!delivering(other->state) || split)) {
        e->state = ENG_OEI;
    } else if ((e->state == ENG_OEI) && (p1->in.on_ground || shared)) {
        e->state = ENG_FLY;
    } else {
        /* unchanged */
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
 *      begin a start in CRANK with no fuel, light-off not seen and no abort reason.
 * @llr LLR-FCS-ENG-032 RELIGHT: switch OFF shall give SHUTDOWN; N1 at or above 66 % shall give
 *      FLY with the governor integrator at 0 when the switch is at FLY, or IDLE with the
 *      governor integrator at the present fuel; more than 10 s, or N1 below 15 %, shall give
 *      FAILED with the failure latched.
 * @llr LLR-FCS-ENG-018 SHUTDOWN shall become OFF when N1 falls below 8 %, or IDLE when the
 *      switch leaves OFF with N1 still at or above 66 %. MOTOR shall become ABORT after 10 s,
 *      or OFF when the switch is set to OFF. FAILED and ABORT shall become OFF when the switch
 *      is set to OFF, clearing the latched failure.
 * @trace HLR-FCS-050, HLR-FCS-051, HLR-FCS-055, HLR-FCS-056, HLR-FCS-057, HLR-FCS-059
 */
static void transitions(fcs_p1_t *p1, uint8_t i)
{
    fcs_engine_t *e = &p1->e[i];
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
            set_state(e, ENG_CRANK);
            e->lit = false;
            e->abort_reason = (uint8_t)ABORT_NONE;
            e->start_timer = 0u;
            e->wf = 0.0f;
        } else {
            /* stays off */
        }
        break;
    case ENG_CRANK:
    case ENG_LIGHTOFF:
    case ENG_ACCEL:
        start_transitions(e, sw, n1, tot);
        break;
    case ENG_IDLE:
    case ENG_FLY:
    case ENG_OEI:
        running_transitions(p1, e, i, sw, n1);
        break;
    case ENG_RELIGHT:
        if (sw == HAL_ENG_SW_OFF) {
            set_state(e, ENG_SHUTDOWN);
        } else if (n1 >= N1_IDLE_REACHED) {
            set_state(e, (sw == HAL_ENG_SW_FLY) ? ENG_FLY : ENG_IDLE);
            e->gov_int = (sw == HAL_ENG_SW_FLY) ? 0.0f : e->wf;
        } else if ((e->timer > RELIGHT_FRAMES) || (n1 < N1_RELIGHT_MIN)) {
            set_state(e, ENG_FAILED);
            e->failed_latched = true;
        } else {
            /* relighting */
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
    case ENG_MOTOR:
        if (sw == HAL_ENG_SW_OFF) {
            set_state(e, ENG_OFF);
        } else if (e->timer > MOTOR_FRAMES) {
            set_state(e, ENG_ABORT);
        } else {
            /* motoring */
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
 * @llr LLR-FCS-ENG-019 CRANK shall command the starter only. LIGHTOFF shall command starter,
 *      ignition and fuel, with fuel starting at WF_START and rising at WF_START_RAMP per second.
 *      ACCEL shall command the starter while N1 is below 50 %, ignition, and fuel rising at
 *      WF_START_RAMP per second, above N1 60 % moved toward the idle N1 by
 *      K_IDLE_P x (70 % - N1) x 10 per second.
 * @llr LLR-FCS-ENG-020 IDLE: fuel shall be governed to N1 70 % by a PI loop.
 * @llr LLR-FCS-ENG-034 On entering FLY or OEI from another state, the governor reference shall
 *      start at the present rotor speed (at most 100 %) and the governor integrator shall be set
 *      so that the fuel does not step; the reference shall then rise to 100 % at NR_RAMP.
 * @llr LLR-FCS-ENG-021 FLY and OEI: fuel shall be the feedforward WF_FF0 + WF_FF1 x collective
 *      plus a PI loop on rotor speed toward the governor reference, plus K_GOV_D times the
 *      reference rate less the filtered rotor speed rate, plus torque sharing when both engines
 *      deliver power (FLY or OEI) and the other engine's N1 is at least SHARE_N1_MIN:
 *      K_SHARE x (other torque - own torque), limited to 0..SHARE_MAX so that sharing only
 *      raises the lower engine. While the other engine's torque is the higher, the governor
 *      integrator shall also rise by K_SHARE_I x the difference (at most SHARE_DIFF_MAX) per
 *      second, so that the torques match. The governor integrator shall not be reduced by the
 *      sharing terms.
 * @llr LLR-FCS-ENG-022 FLY and OEI: the governor fuel, after the rate limits of
 *      LLR-FCS-ENG-023, shall be raised to at least the present fuel plus
 *      K_LIM x 2 x (N1_FLT_IDLE - N1) (the flight-idle loop), and then limited by topping loops
 *      on N1, TOT and torque (AEO limits 102 %, 850 deg C, 100 %; OEI limits 105 %, 900 deg C,
 *      130 %), each giving the present fuel plus K_LIM x margin (scaled), the smallest
 *      applying, and by the N2 topping loop (LLR-FCS-ENG-503); the governor integrator shall
 *      follow the fuel that these loops add or remove.
 * @llr LLR-FCS-ENG-023 While running, fuel shall change by at most WF_ACC per second up and
 *      WF_DEC per second down and stay at or above WF_MIN_RUN.
 * @llr LLR-FCS-ENG-033 RELIGHT shall command ignition and fuel without the starter, the fuel
 *      starting at WF_RELIGHT and rising at WF_RELIGHT_RAMP per second up to WF_RELIGHT_MAX.
 *      MOTOR shall command the starter only, with the fuel valve closed.
 * @llr LLR-FCS-ENG-024 In OFF, SHUTDOWN, FAILED and ABORT the fuel valve shall be closed, with
 *      no fuel, no ignition and no starter.
 * @trace HLR-FCS-049, HLR-FCS-050, HLR-FCS-052, HLR-FCS-053, HLR-FCS-054, HLR-FCS-056, HLR-FCS-057,
 *        HLR-FCS-058, HLR-FCS-059, HLR-FCS-156
 */
static void control(fcs_p1_t *p1, uint8_t i, hal_engine_cmd_t *cmd)
{
    fcs_engine_t *e = &p1->e[i];
    const hal_engine_sens_t *s = &p1->in.eng[i];
    float wf = e->wf;

    cmd->starter[i] = false;
    cmd->ignition[i] = false;
    cmd->fuel_valve[i] = false;
    if (!delivering(e->state)) {
        e->gov_on = false;
    }

    switch (e->state) {
    case ENG_CRANK:
    case ENG_MOTOR:
        cmd->starter[i] = true;
        wf = 0.0f;
        break;
    case ENG_LIGHTOFF:
        cmd->starter[i] = true;
        cmd->ignition[i] = true;
        cmd->fuel_valve[i] = true;
        wf = (e->wf <= 0.0f) ? WF_START : (e->wf + (WF_START_RAMP * FCS_DT));
        break;
    case ENG_ACCEL:
        cmd->starter[i] = (s->n1 < N1_STARTER_OFF);
        cmd->ignition[i] = true;
        cmd->fuel_valve[i] = true;
        wf = e->wf + (WF_START_RAMP * FCS_DT);
        if (s->n1 > 60.0f) {
            wf = e->wf + (K_IDLE_P * (N1_IDLE_REF - s->n1) * FCS_DT * 10.0f);
        }
        break;
    case ENG_RELIGHT:
        cmd->ignition[i] = true;
        cmd->fuel_valve[i] = true;
        wf = (e->wf <= 0.0f) ? WF_RELIGHT
                             : fcs_clamp(e->wf + (WF_RELIGHT_RAMP * FCS_DT), 0.0f, WF_RELIGHT_MAX);
        break;
    case ENG_IDLE:
        cmd->fuel_valve[i] = true;
        e->gov_int = fcs_clamp(e->gov_int + (K_IDLE_I * (N1_IDLE_REF - s->n1) * FCS_DT), 0.1f, 0.6f);
        wf = e->gov_int + (K_IDLE_P * (N1_IDLE_REF - s->n1));
        break;
    case ENG_FLY:
    case ENG_OEI: {
        const float *lim = (e->state == ENG_OEI) ? k_lim_oei : k_lim_aeo;
        float ff = WF_FF0 + (WF_FF1 * p1->in.coll);
        float ref_prev;
        float damp;
        float err;
        float wf_lim;
        float top;
        float share = 0.0f;
        cmd->fuel_valve[i] = true;
        if (!e->gov_on) {
            e->gov_on = true;
            e->nr_ref = fcs_clamp(p1->in.nr, 0.0f, NR_REF);
            e->gov_int = fcs_clamp(e->wf - ff + (K_GOV_D * p1->nr_dot), -0.5f, 0.5f);
        }
        ref_prev = e->nr_ref;
        e->nr_ref = fcs_rate_limit(NR_REF, e->nr_ref, NR_RAMP * FCS_DT);
        damp = K_GOV_D * (((e->nr_ref - ref_prev) / FCS_DT) - p1->nr_dot);
        err = e->nr_ref - p1->in.nr;
        e->gov_int = fcs_clamp(e->gov_int + (K_GOV_I * err * FCS_DT), -0.5f, 0.5f);
        if (delivering(p1->e[0].state) && delivering(p1->e[1].state) &&
            (p1->in.eng[1u - i].n1 >= SHARE_N1_MIN)) {
            float diff = p1->in.eng[1u - i].torque - s->torque;
            share = fcs_clamp(K_SHARE * diff, 0.0f, SHARE_MAX);
            e->gov_int = fcs_clamp(e->gov_int + (K_SHARE_I * fcs_clamp(diff, 0.0f, SHARE_DIFF_MAX) * FCS_DT),
                                   -0.5f, 0.5f);
        }
        wf = ff + (K_GOV_P * err) + damp + e->gov_int + share;
        wf = fcs_clamp(wf, e->wf - (WF_DEC * FCS_DT), e->wf + (WF_ACC * FCS_DT));
        top = wf;
        wf_lim = e->wf + (K_LIM * (N1_FLT_IDLE - s->n1) * 2.0f);
        if (wf_lim > wf) {
            wf = wf_lim;
        }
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
        wf_lim = fcs_dt_n2_topping(&p1->dt, i, e->wf);
        if (wf_lim < wf) {
            wf = wf_lim;
        }
        e->gov_int = fcs_clamp(e->gov_int - (top - wf), -0.5f, 0.5f);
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
 * @brief N2 overspeed protection of one engine.
 *
 * @llr LLR-FCS-ENG-504 The overspeed protection of an engine shall be armed while its fuel
 *      valve may be open (LIGHTOFF, ACCEL, RELIGHT, IDLE, FLY, OEI), except in flight while the
 *      other engine does not deliver power (FLY or OEI), so that the protection never shuts
 *      down the last engine delivering power; its latch shall be cleared in OFF.
 * @llr LLR-FCS-ENG-505 A trip (LLR-FCS-ENG-502) shall change the engine to FAILED with the
 *      failure latched and the fuel demand cleared.
 * @trace HLR-FCS-155
 */
static void overspeed(fcs_p1_t *p1, uint8_t i)
{
    fcs_engine_t *e = &p1->e[i];
    fcs_eng_state_t st = e->state;
    bool fuelled = (st == ENG_LIGHTOFF) || (st == ENG_ACCEL) || (st == ENG_RELIGHT) || (st == ENG_IDLE) ||
                   delivering(st);
    bool last = !p1->in.on_ground && !delivering(p1->e[1u - i].state);
    if (fcs_dt_overspeed(&p1->dt, i, fuelled && !last, st == ENG_OFF)) {
        set_state(e, ENG_FAILED);
        e->failed_latched = true;
        e->wf = 0.0f;
    }
}

/**
 * @brief Engine control process (160 Hz, every minor frame).
 *
 * @llr LLR-FCS-ENG-025 The engine process shall read the P0 input (keeping the last accepted
 *      one) and the P2 interlocks; without a fresh P0 input it shall hold the fuel demands.
 * @llr LLR-FCS-ENG-026 With a fresh input it shall update each engine's state and fuel and
 *      write the engine commands through the HAL.
 * @llr LLR-FCS-ENG-035 With a fresh input it shall first update the rotor speed rate, the
 *      difference of two successive rotor speeds over the frame time filtered with the time
 *      constant NR_DOT_TAU (0 until two samples have been seen).
 * @llr LLR-FCS-ENG-027 It shall publish to P0 the engine states, whether no engine delivers
 *      power, whether one engine is inoperative, the smallest torque margin to the active
 *      limit (100 when none delivers power), the smallest TOT and N1 margins to the active
 *      limits of the engines delivering power (0 when none does), whether any engine starts,
 *      relights or runs, and
 *      whether any engine is in a start phase; and publish telemetry with the states, switches,
 *      fuel, engine data, abort reasons and relight attempts.
 * @llr LLR-FCS-ENG-506 Each frame it shall read the engine monitoring sensors (LLR-FCS-DRV-004)
 *      and, with a fresh input, apply the overspeed protection (LLR-FCS-ENG-504) to each engine
 *      after its state transitions and before its fuel control; it shall publish the fuel state
 *      to P0 and the drive-train telemetry (LLR-FCS-DRV-016) to P3.
 * @trace HLR-FCS-050, HLR-FCS-053, HLR-FCS-054, HLR-FCS-056, HLR-FCS-083, HLR-FCS-090,
 *        HLR-FCS-150, HLR-FCS-155, HLR-FCS-167, HLR-FCS-168, HLR-FCS-191
 */
void fcs_proc_engine(void *arg)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_p1_t *p1 = &l->p1;
    hal_engine_cmd_t cmd;
    msg_eng_to_fcs_t o;
    msg_tlm_eng_t t;
    float oil_press[HAL_ENGINES];
    uint8_t i;
    bool first = true; /* rules: allow TYPES -- until azos_types.h */

    p1->in_ok =(azos_sampling_read(l->os, PORT_FCS_TO_ENG, &p1->in, (uint16_t)sizeof(p1->in),
                                    NULL, NULL) == AZOS_OK);
    if (azos_sampling_read(l->os, PORT_HEALTH_TO_ENG, &p1->health, (uint16_t)sizeof(p1->health),
                           NULL, NULL) != AZOS_OK) {
        p1->health.inhibit_start = false;
    }

    if (p1->in_ok) {
        float d = p1->nr_init ? ((p1->in.nr - p1->nr_prev) / FCS_DT) : 0.0f;
        p1->nr_dot += (d - p1->nr_dot) * (FCS_DT / NR_DOT_TAU);
        p1->nr_prev = p1->in.nr;
        p1->nr_init = true;
    }
    fcs_dt_read_engines(&p1->dt, l->hal);
    (void)memset(&cmd, 0, sizeof(cmd));
    for (i = 0u; i < HAL_ENGINES; i++) {
        if (p1->in_ok) {
            transitions(p1, i);
            overspeed(p1, i);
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
            float m_tot = lim[1] - p1->in.eng[i].tot; /* rules: allow TYPES -- until azos_types.h */
            float m_n1 = lim[0] - p1->in.eng[i].n1; /* rules: allow TYPES -- until azos_types.h */
            if (m < o.tq_margin) {
                o.tq_margin = m;
            }
            if (first || (m_tot < o.tot_margin)) {
                o.tot_margin = m_tot;
            }
            if (first || (m_n1 < o.n1_margin)) {
                o.n1_margin = m_n1;
            }
            first = false;
        }
        if ((e->state == ENG_IDLE) || delivering(e->state) || starting(e->state) ||
            (e->state == ENG_RELIGHT)) {
            o.any_running = true;
        }
        if (starting(e->state)) {
            o.any_starting = true;
        }
    }
    o.all_out = !delivering(p1->e[0].state) && !delivering(p1->e[1].state);
    o.oei = (p1->e[0].state == ENG_OEI) || (p1->e[1].state == ENG_OEI);
    o.fuel = p1->dt.st.fuel;
    (void)azos_sampling_write(l->os, PORT_ENG_TO_FCS, &o, (uint16_t)sizeof(o));

    (void)memset(&t, 0, sizeof(t));
    for (i = 0u; i < HAL_ENGINES; i++) {
        t.state[i] = (uint8_t)p1->e[i].state;
        t.sw[i] = p1->in.eng_sw[i];
        t.wf[i] = p1->e[i].wf;
        t.n1[i] = p1->in.eng[i].n1;
        t.tot[i] = p1->in.eng[i].tot;
        t.tq[i] = p1->in.eng[i].torque;
        t.abort_reason[i] = p1->e[i].abort_reason;
        t.relights[i] = p1->e[i].relights;
        oil_press[i] = p1->in.eng[i].oil_press;
    }
    t.nr = p1->in.nr;
    fcs_dt_telemetry(&p1->dt, oil_press, &t.dt);
    (void)azos_sampling_write(l->os, PORT_TLM_ENG, &t, (uint16_t)sizeof(t));
}

/**
 * @brief Exceedance persistence.
 *
 * @llr LLR-FCS-ENG-101 An engine exceedance shall be reported only after its condition has held
 *      for its persistence (FCP_ENG_TOT_PERSIST for TOT, FCP_ENG_TQ_PERSIST for torque,
 *      FCP_ENG_N1_PERSIST for N1) in consecutive monitor frames; any frame without it shall
 *      reset the count.
 * @trace HLR-FCS-061, HLR-FCS-119
 */
static bool exceeded(uint16_t *n, bool cond, uint32_t limit)
{
    if (!cond) {
        *n = 0u;
    } else if (*n < UINT16_MAX) {
        (*n)++;
    } else {
        /* saturated */
    }
    return (uint32_t)*n >= limit;
}

/**
 * @brief Engine monitoring process (80 Hz, alternate minor frames).
 *
 * @llr LLR-FCS-ENG-028 The monitoring process shall publish to P2, per engine, the state and
 *      whether TOT, torque and N1 exceed the active limits (torque by more than 2 %) with the
 *      persistence of LLR-FCS-ENG-101, whether
 *      the start aborted (MOTOR or ABORT) and why, whether a relight is in progress and whether
 *      a failure is latched; and whether one engine is inoperative, the rotor speed and whether
 *      the aircraft is airborne.
 * @llr LLR-FCS-ENG-507 It shall then read the transmission and fuel sensors, run the
 *      drive-train and fuel monitoring (LLR-FCS-DRV-015) with each engine's running state
 *      (IDLE, FLY or OEI), voted N1 and oil pressure, the rotor speed and their validity, and
 *      publish the detections and the fuel state to P2.
 * @trace HLR-FCS-054, HLR-FCS-055, HLR-FCS-059, HLR-FCS-061, HLR-FCS-150, HLR-FCS-166
 */
void fcs_proc_eng_monitor(void *arg)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_p1_t *p1 = &l->p1;
    msg_eng_status_t *s = &p1->status;
    fcs_dt_ctx_t c;
    uint8_t i;

    (void)memset(s, 0, sizeof(*s));
    for (i = 0u; i < HAL_ENGINES; i++) {
        fcs_engine_t *e = &p1->e[i];
        const float *lim = (e->state == ENG_OEI) ? k_lim_oei : k_lim_aeo;
        bool running = (e->state == ENG_IDLE) || delivering(e->state);
        s->state[i] = (uint8_t)e->state;
        s->overtemp[i] = exceeded(&e->exc_n[0], running && (p1->in.eng[i].tot > lim[1]),
                                  FCP_ENG_TOT_PERSIST);
        s->overtorque[i] = exceeded(&e->exc_n[1], running && (p1->in.eng[i].torque > (lim[2] + 2.0f)),
                                    FCP_ENG_TQ_PERSIST);
        s->n1_high[i] = exceeded(&e->exc_n[2], running && (p1->in.eng[i].n1 > lim[0]),
                                 FCP_ENG_N1_PERSIST);
        s->abort[i] = (e->state == ENG_ABORT) || (e->state == ENG_MOTOR);
        s->abort_reason[i] = e->abort_reason;
        s->relight[i] = (e->state == ENG_RELIGHT);
        s->failed[i] = e->failed_latched;
    }
    s->oei = (p1->e[0].state == ENG_OEI) || (p1->e[1].state == ENG_OEI);
    s->nr = p1->in.nr;
    s->in_flight = !p1->in.on_ground;
    fcs_dt_read_aircraft(&p1->dt, l->hal);
    (void)memset(&c, 0, sizeof(c));
    for (i = 0u; i < HAL_ENGINES; i++) {
        fcs_eng_state_t st = p1->e[i].state;
        c.running[i] = (st == ENG_IDLE) || delivering(st);
        c.n1[i] = p1->in.eng[i].n1;
        c.oil_press[i] = p1->in.eng[i].oil_press;
        c.eng_ok[i] = p1->in_ok && p1->in.eng_ok[i];
    }
    c.nr = p1->in.nr;
    c.nr_ok = p1->in_ok && p1->in.nr_ok;
    fcs_dt_evaluate(&p1->dt, &c);
    s->dt = p1->dt.st;
    (void)azos_sampling_write(l->os, PORT_ENG_STATUS, s, (uint16_t)sizeof(*s));
}
