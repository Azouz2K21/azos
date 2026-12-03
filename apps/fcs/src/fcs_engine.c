/**
 * @file fcs_engine.c
 * @brief Partition P1: supervision of the engine control units and engine monitoring. The fuel
 *        metering units are driven by the engine control units (apps/ecu); P1 sends them the
 *        supervision message, takes the engine states it publishes from their status, monitors the
 *        engines and the units, and keeps the engine control law it had (start sequence, idle,
 *        rotor-speed governing, limiting, relight, one engine inoperative, shutdown) as its own
 *        model: the source of the published engine state when a unit is not heard
 *        (docs/design/engine-control-units.md section 4.1).
 */
#include <string.h>

#include "fcs_drivetrain.h"
#include "fcs_engine_params.h"
#include "fcs_filter_params.h"
#include "fcs_internal.h"
#include "fcs_util.h"

/** Indices of the limits in k_lim_aeo and k_lim_oei. */
enum { LIM_N1 = 0, LIM_TOT, LIM_TQ, LIM_COUNT };

/** Limits: N1 %, TOT deg C, torque %; all engines operating, then one engine inoperative. */
static const azos_f32 k_lim_aeo[LIM_COUNT] = {
    FCS_ENG_AEO_N1_MAX, FCS_ENG_AEO_TOT_MAX, FCS_ENG_AEO_TQ_MAX
};
static const azos_f32 k_lim_oei[LIM_COUNT] = {
    FCS_ENG_OEI_N1_MAX, FCS_ENG_OEI_TOT_MAX, FCS_ENG_OEI_TQ_MAX
};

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
static azos_bool delivering(fcs_eng_state_t s)
{
    return (s == ENG_FLY) || (s == ENG_OEI);
}

/**
 * @brief Whether an engine state is a phase of a start.
 *
 * @llr LLR-FCS-ENG-029 CRANK, LIGHTOFF and ACCEL shall be the start phases.
 * @trace HLR-FCS-050, HLR-FCS-051
 */
static azos_bool starting(fcs_eng_state_t s)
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
    e->abort_reason = (azos_u8)reason;
    set_state(e, next);
}

/**
 * @brief Start-phase transitions of one engine.
 *
 * @llr LLR-FCS-ENG-014 CRANK shall change to LIGHTOFF when N1 reaches 12 %; LIGHTOFF shall
 *      change to ACCEL at light-off (TOT above 300 deg C); ACCEL shall change to IDLE when N1
 *      reaches 66 %, with the idle governor integrator set to the present fuel.
 * @llr LLR-FCS-ENG-031 A start shall abort: to ABORT when the switch returns to OFF (SWITCH) or
 *      when CRANK lasts more than 15 s (CRANK); to MOTOR when LIGHTOFF lasts more than 10 s without
 *      light-off (NO_LIGHT), when TOT exceeds 819 deg C in LIGHTOFF or ACCEL (HOT), when N1 rises
 *      by less than 1 % in a 10 s window of ACCEL (HUNG), or when the start has lasted more than
 *      45 s (TIMEOUT).
 * @trace HLR-FCS-051
 */
static void start_transitions(fcs_engine_t *e, azos_u8 sw, azos_f32 n1, azos_f32 tot)
{
    if (e->start_timer < AZOS_U16_MAX) {
        e->start_timer++;
    }
    if (tot > FCS_ENG_TOT_LIGHTOFF) {
        e->lit = true;
    }
    if (sw == HAL_ENG_SW_OFF) {
        abort_start(e, ABORT_SWITCH, ENG_ABORT);
    } else if (e->state == ENG_CRANK) {
        if (n1 >= FCS_ENG_N1_FUEL_ON) {
            set_state(e, ENG_LIGHTOFF);
        } else if (e->timer > FCS_ENG_CRANK_FRAMES) {
            abort_start(e, ABORT_CRANK, ENG_ABORT);
        } else {
            /* cranking */
        }
    } else if (tot > FCS_ENG_TOT_START_MAX) {
        abort_start(e, ABORT_HOT, ENG_MOTOR);
    } else if (e->state == ENG_LIGHTOFF) {
        if (e->lit) {
            set_state(e, ENG_ACCEL);
            e->n1_ref = n1;
        } else if (e->timer > FCS_ENG_LIGHTOFF_FRAMES) {
            abort_start(e, ABORT_NO_LIGHT, ENG_MOTOR);
        } else {
            /* waiting for light-off */
        }
    } else if (n1 >= FCS_ENG_N1_IDLE_REACHED) {
        set_state(e, ENG_IDLE);
        e->gov_int = e->wf;
    } else if (e->start_timer > FCS_ENG_START_FRAMES) {
        abort_start(e, ABORT_TIMEOUT, ENG_MOTOR);
    } else if ((e->timer % FCS_ENG_HUNG_FRAMES) == 0u) {
        if (n1 < (e->n1_ref + FCS_ENG_N1_HUNG_RISE)) {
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
 * @llr LLR-FCS-ENG-017 FLY shall become OEI in flight when the other engine does not deliver power,
 *      or when it is losing power: with this engine's torque above FCS_ENG_OEI_SPLIT_TQ, the
 *      other's torque below FCS_ENG_OEI_SPLIT_SHARE times this engine's and its N1 at least
 *      FCS_ENG_OEI_SPLIT_N1 below this engine's. OEI shall return to FLY on the ground, or when the
 *      other engine delivers power again with a torque of at least FCS_ENG_OEI_EXIT_SHARE times
 *      this engine's, so that the OEI limits stay while a relit engine accelerates.
 * @trace HLR-FCS-050, HLR-FCS-055, HLR-FCS-056, HLR-FCS-059
 */
static void running_transitions(const fcs_p1_t *p1, fcs_engine_t *e, azos_u8 i, azos_u8 sw, azos_f32 n1)
{
    const fcs_engine_t *other = &p1->e[1u - i];
    const hal_engine_sens_t *own_s = &p1->in.eng[i];
    const hal_engine_sens_t *oth_s = &p1->in.eng[1u - i];
    azos_bool shared = delivering(other->state) &&
                       (oth_s->torque >= (FCS_ENG_OEI_EXIT_SHARE * own_s->torque));
    azos_bool split = (own_s->torque > FCS_ENG_OEI_SPLIT_TQ) &&
                      (oth_s->torque < (FCS_ENG_OEI_SPLIT_SHARE * own_s->torque)) &&
                      (oth_s->n1 < (own_s->n1 - FCS_ENG_OEI_SPLIT_N1));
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
    if ((n1 < FCS_ENG_N1_RUNNING_MIN) && (e->state != ENG_SHUTDOWN)) {
        e->fail_count++;
        if (e->fail_count >= FCS_ENG_FAIL_FRAMES) {
            if (!p1->in.on_ground) {
                set_state(e, ENG_RELIGHT);
                e->wf = 0.0f;
                if (e->relights < AZOS_U8_MAX) {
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
 * @llr LLR-FCS-ENG-013 OFF: a switch at IDLE or FLY with valid engine data showing N1 at or above
 *      66 % (an engine already running when this computer starts) shall resume control in the state
 *      of the switch: in FLY with the fuel demand at FCS_ENG_WF_FF0 + FCS_ENG_WF_FF1 x collective
 *      and the governor integrator at 0, in IDLE with the fuel demand and the governor integrator
 *      at 0.3. Otherwise a switch at IDLE or FLY, without the maintenance start inhibit, shall
 *      begin a start in CRANK with no fuel, light-off not seen and no abort reason.
 * @llr LLR-FCS-ENG-032 RELIGHT: switch OFF shall give SHUTDOWN; N1 at or above 66 % shall give
 *      FLY with the governor integrator at 0 when the switch is at FLY, or IDLE with the
 *      governor integrator at the present fuel; more than 10 s, or N1 below 15 %, shall give
 *      FAILED with the failure latched.
 * @llr LLR-FCS-ENG-018 SHUTDOWN shall become OFF when N1 falls below 8 %, or IDLE when the
 *      switch leaves OFF with N1 still at or above 66 %. MOTOR shall become ABORT after 10 s,
 *      or OFF when the switch is set to OFF. FAILED and ABORT shall become OFF when the switch
 *      is set to OFF, clearing the latched failure.
 * @llr LLR-FCS-ENG-240 While P0 requests idle (automatic autorotative landing), a switch at FLY
 *      shall be taken as a switch at IDLE by the state transitions of the engine.
 * @trace HLR-FCS-050, HLR-FCS-051, HLR-FCS-055, HLR-FCS-056, HLR-FCS-057, HLR-FCS-059, HLR-FCS-239
 */
static void transitions(fcs_p1_t *p1, azos_u8 i)
{
    fcs_engine_t *e = &p1->e[i];
    azos_u8 sw = p1->in.eng_sw[i];
    azos_f32 n1 = p1->in.eng[i].n1;
    azos_f32 tot = p1->in.eng[i].tot;

    if (p1->in.idle_req && (sw == HAL_ENG_SW_FLY)) {
        sw = HAL_ENG_SW_IDLE; /* automatic autorotative landing: as if the switch were at IDLE */
    }

    if (e->timer < AZOS_U16_MAX) {
        e->timer++;
    }
    switch (e->state) {
    case ENG_OFF:
        if ((sw != HAL_ENG_SW_OFF) && (n1 >= FCS_ENG_N1_IDLE_REACHED) && p1->in.eng_ok[i]) {
            /* Engine found running after a restart of this computer: resume control. */
            set_state(e, (sw == HAL_ENG_SW_FLY) ? ENG_FLY : ENG_IDLE);
            e->wf = (sw == HAL_ENG_SW_FLY) ? (FCS_ENG_WF_FF0 + (FCS_ENG_WF_FF1 * p1->in.coll))
                                           : FCS_ENG_WF_RESUME_IDLE;
            e->gov_int = (sw == HAL_ENG_SW_FLY) ? 0.0f : e->wf;
            e->lit = true;
        } else if ((sw != HAL_ENG_SW_OFF) && !p1->health.inhibit_start) {
            set_state(e, ENG_CRANK);
            e->lit = false;
            e->abort_reason = (azos_u8)ABORT_NONE;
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
        } else if (n1 >= FCS_ENG_N1_IDLE_REACHED) {
            set_state(e, (sw == HAL_ENG_SW_FLY) ? ENG_FLY : ENG_IDLE);
            e->gov_int = (sw == HAL_ENG_SW_FLY) ? 0.0f : e->wf;
        } else if ((e->timer > FCS_ENG_RELIGHT_FRAMES) || (n1 < FCS_ENG_N1_RELIGHT_MIN)) {
            set_state(e, ENG_FAILED);
            e->failed_latched = true;
        } else {
            /* relighting */
        }
        break;
    case ENG_SHUTDOWN:
        if (n1 < FCS_ENG_N1_STOPPED) {
            set_state(e, ENG_OFF);
        } else if ((sw != HAL_ENG_SW_OFF) && (n1 >= FCS_ENG_N1_IDLE_REACHED)) {
            set_state(e, ENG_IDLE);
        } else {
            /* spooling down */
        }
        break;
    case ENG_MOTOR:
        if (sw == HAL_ENG_SW_OFF) {
            set_state(e, ENG_OFF);
        } else if (e->timer > FCS_ENG_MOTOR_FRAMES) {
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
 *      ignition and fuel, with fuel starting at FCS_ENG_WF_START and rising at
 *      FCS_ENG_WF_START_RAMP per second. ACCEL shall command the starter while N1 is below 50 %,
 *      ignition, and fuel rising at FCS_ENG_WF_START_RAMP per second, above N1 60 % moved toward
 *      the idle N1 by FCS_ENG_K_IDLE_P x (70 % - N1) x FCS_ENG_ACCEL_IDLE_GAIN per second.
 * @llr LLR-FCS-ENG-020 IDLE: fuel shall be governed to N1 70 % by a PI loop.
 * @llr LLR-FCS-ENG-242 IDLE in flight while P0 requests idle (automatic autorotative landing): the
 *      N1 reference of that loop shall be the flight-idle N1 (FCS_ENG_N1_FLT_IDLE).
 * @llr LLR-FCS-ENG-034 On entering FLY or OEI from another state, the governor reference shall
 *      start at the present rotor speed (at most 100 %) and the governor integrator shall be set
 *      so that the fuel does not step; the reference shall then rise to 100 % at FCS_ENG_NR_RAMP.
 * @llr LLR-FCS-ENG-021 FLY and OEI: fuel shall be the feedforward FCS_ENG_WF_FF0 + FCS_ENG_WF_FF1 x
 *      collective plus a PI loop on rotor speed toward the governor reference, plus FCS_ENG_K_GOV_D
 *      times the reference rate less the filtered rotor speed rate, plus torque sharing when both
 *      engines deliver power (FLY or OEI) and the other engine's N1 is at least
 *      FCS_ENG_SHARE_N1_MIN: FCS_ENG_K_SHARE x (other torque - own torque), limited to
 *      0..FCS_ENG_SHARE_MAX so that sharing only raises the lower engine. While the other engine's
 *      torque is the higher, the governor integrator shall also rise by FCS_ENG_K_SHARE_I x the
 *      difference (at most FCS_ENG_SHARE_DIFF_MAX) per second, so that the torques match. The
 *      governor integrator shall not be reduced by the sharing terms.
 * @llr LLR-FCS-ENG-022 FLY and OEI: the governor fuel, after the rate limits of LLR-FCS-ENG-023,
 *      shall be raised to at least the present fuel plus FCS_ENG_K_LIM x FCS_ENG_LIM_N1_SCALE x
 *      (FCS_ENG_N1_FLT_IDLE - N1) (the flight-idle loop), and then limited by topping loops on N1,
 *      TOT and torque (AEO limits FCS_ENG_AEO_N1_MAX, _TOT_MAX, _TQ_MAX: 100 %, 897 deg C, 78 %;
 *      OEI limits FCS_ENG_OEI_*: 105 %, 1024 deg C, 128 %), each giving the present fuel plus
 *      FCS_ENG_K_LIM x margin x FCS_ENG_LIM_N1_SCALE, FCS_ENG_LIM_TOT_SCALE or
 *      FCS_ENG_LIM_TQ_SCALE, the smallest applying,
 *      and by the N2 topping loop (LLR-FCS-ENG-503); the governor integrator shall follow the fuel
 *      that these loops add or remove.
 * @llr LLR-FCS-ENG-023 While running, fuel shall change by at most FCS_ENG_WF_ACC per second up and
 *      FCS_ENG_WF_DEC per second down and stay at or above FCS_ENG_WF_MIN_RUN.
 * @llr LLR-FCS-ENG-033 RELIGHT shall command ignition and fuel without the starter, the fuel
 *      starting at FCS_ENG_WF_RELIGHT and rising at FCS_ENG_WF_RELIGHT_RAMP per second up to
 *      FCS_ENG_WF_RELIGHT_MAX. MOTOR shall command the starter only, with the fuel valve closed.
 * @llr LLR-FCS-ENG-024 In OFF, SHUTDOWN, FAILED and ABORT the fuel valve shall be closed, with
 *      no fuel, no ignition and no starter.
 * @trace HLR-FCS-049, HLR-FCS-050, HLR-FCS-052, HLR-FCS-053, HLR-FCS-054, HLR-FCS-056, HLR-FCS-057,
 *        HLR-FCS-058, HLR-FCS-059, HLR-FCS-156, HLR-FCS-239
 */
static void control(fcs_p1_t *p1, azos_u8 i, hal_engine_cmd_t *cmd)
{
    fcs_engine_t *e = &p1->e[i];
    const hal_engine_sens_t *s = &p1->in.eng[i];
    azos_f32 wf = e->wf;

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
        wf = (e->wf <= 0.0f) ? FCS_ENG_WF_START : (e->wf + (FCS_ENG_WF_START_RAMP * FCS_DT));
        break;
    case ENG_ACCEL:
        cmd->starter[i] = (s->n1 < FCS_ENG_N1_STARTER_OFF);
        cmd->ignition[i] = true;
        cmd->fuel_valve[i] = true;
        wf = e->wf + (FCS_ENG_WF_START_RAMP * FCS_DT);
        if (s->n1 > FCS_ENG_ACCEL_N1_IDLE) {
            wf = e->wf + (FCS_ENG_K_IDLE_P * (FCS_ENG_N1_IDLE_REF - s->n1) * FCS_DT *
                          FCS_ENG_ACCEL_IDLE_GAIN);
        }
        break;
    case ENG_RELIGHT:
        cmd->ignition[i] = true;
        cmd->fuel_valve[i] = true;
        wf = (e->wf <= 0.0f) ? FCS_ENG_WF_RELIGHT
                             : fcs_clamp(e->wf + (FCS_ENG_WF_RELIGHT_RAMP * FCS_DT), 0.0f,
                                         FCS_ENG_WF_RELIGHT_MAX);
        break;
    case ENG_IDLE: {
        /* In the automatic autorotative landing the engines idle lower: at the flight-idle N1
           their power is below the accessory load, so no torque reaches the airframe. */
        azos_f32 ref = (p1->in.idle_req && !p1->in.on_ground) ? FCS_ENG_N1_FLT_IDLE : FCS_ENG_N1_IDLE_REF;
        cmd->fuel_valve[i] = true;
        e->gov_int = fcs_clamp(e->gov_int + (FCS_ENG_K_IDLE_I * (ref - s->n1) * FCS_DT),
                               FCS_ENG_IDLE_INT_MIN, FCS_ENG_IDLE_INT_MAX);
        wf = e->gov_int + (FCS_ENG_K_IDLE_P * (ref - s->n1));
        break;
    }
    case ENG_FLY:
    case ENG_OEI: {
        const azos_f32 *lim = (e->state == ENG_OEI) ? k_lim_oei : k_lim_aeo;
        azos_f32 ff = FCS_ENG_WF_FF0 + (FCS_ENG_WF_FF1 * p1->in.coll);
        azos_f32 ref_prev;
        azos_f32 damp;
        azos_f32 err;
        azos_f32 wf_lim;
        azos_f32 top;
        azos_f32 share = 0.0f;
        cmd->fuel_valve[i] = true;
        if (!e->gov_on) {
            e->gov_on = true;
            e->nr_ref = fcs_clamp(p1->in.nr, 0.0f, FCS_ENG_NR_REF);
            e->gov_int = fcs_clamp(e->wf - ff + (FCS_ENG_K_GOV_D * p1->nr_dot),
                                   -FCS_ENG_GOV_INT_MAX, FCS_ENG_GOV_INT_MAX);
        }
        ref_prev = e->nr_ref;
        e->nr_ref = fcs_rate_limit(FCS_ENG_NR_REF, e->nr_ref, FCS_ENG_NR_RAMP * FCS_DT);
        damp = FCS_ENG_K_GOV_D * (((e->nr_ref - ref_prev) / FCS_DT) - p1->nr_dot);
        err = e->nr_ref - p1->in.nr;
        e->gov_int = fcs_clamp(e->gov_int + (FCS_ENG_K_GOV_I * err * FCS_DT),
                               -FCS_ENG_GOV_INT_MAX, FCS_ENG_GOV_INT_MAX);
        if (delivering(p1->e[0].state) && delivering(p1->e[1].state) &&
            (p1->in.eng[1u - i].n1 >= FCS_ENG_SHARE_N1_MIN)) {
            azos_f32 diff = p1->in.eng[1u - i].torque - s->torque;
            share = fcs_clamp(FCS_ENG_K_SHARE * diff, 0.0f, FCS_ENG_SHARE_MAX);
            e->gov_int = fcs_clamp(e->gov_int + (FCS_ENG_K_SHARE_I *
                                                 fcs_clamp(diff, 0.0f, FCS_ENG_SHARE_DIFF_MAX) * FCS_DT),
                                   -FCS_ENG_GOV_INT_MAX, FCS_ENG_GOV_INT_MAX);
        }
        wf = ff + (FCS_ENG_K_GOV_P * err) + damp + e->gov_int + share;
        wf = fcs_clamp(wf, e->wf - (FCS_ENG_WF_DEC * FCS_DT), e->wf + (FCS_ENG_WF_ACC * FCS_DT));
        top = wf;
        wf_lim = e->wf + (FCS_ENG_K_LIM * (FCS_ENG_N1_FLT_IDLE - s->n1) * FCS_ENG_LIM_N1_SCALE);
        if (wf_lim > wf) {
            wf = wf_lim;
        }
        wf_lim = e->wf + (FCS_ENG_K_LIM * (lim[LIM_N1] - s->n1) * FCS_ENG_LIM_N1_SCALE);
        if (wf_lim < wf) {
            wf = wf_lim;
        }
        wf_lim = e->wf + (FCS_ENG_K_LIM * (lim[LIM_TOT] - s->tot) * FCS_ENG_LIM_TOT_SCALE);
        if (wf_lim < wf) {
            wf = wf_lim;
        }
        wf_lim = e->wf + (FCS_ENG_K_LIM * (lim[LIM_TQ] - s->torque) * FCS_ENG_LIM_TQ_SCALE);
        if (wf_lim < wf) {
            wf = wf_lim;
        }
        wf_lim = fcs_dt_n2_topping(&p1->dt, i, e->wf);
        if (wf_lim < wf) {
            wf = wf_lim;
        }
        e->gov_int = fcs_clamp(e->gov_int - (top - wf), -FCS_ENG_GOV_INT_MAX, FCS_ENG_GOV_INT_MAX);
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
        wf = fcs_clamp(wf, e->wf - (FCS_ENG_WF_DEC * FCS_DT), e->wf + (FCS_ENG_WF_ACC * FCS_DT));
        wf = fcs_clamp(wf, FCS_ENG_WF_MIN_RUN, 1.0f);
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
static void overspeed(fcs_p1_t *p1, azos_u8 i)
{
    fcs_engine_t *e = &p1->e[i];
    fcs_eng_state_t st = e->state;
    azos_bool fuelled = (st == ENG_LIGHTOFF) || (st == ENG_ACCEL) || (st == ENG_RELIGHT) || (st == ENG_IDLE) ||
                   delivering(st);
    azos_bool last = !p1->in.on_ground && !delivering(p1->e[1u - i].state);
    if (fcs_dt_overspeed(&p1->dt, i, fuelled && !last, st == ENG_OFF)) {
        set_state(e, ENG_FAILED);
        e->failed_latched = true;
        e->wf = 0.0f;
    }
}

/**
 * @brief Supervision of the engine control units.
 *
 * @llr LLR-ECU-FCS-001 send_supervision shall, when the HAL has an ecu_write operation, send the
 *      supervision of both engine control units: valid while the input of P1 was read this frame,
 *      on ground, the idle request and the collective output from that input, the start inhibit
 *      of the health input, the NR reference FCS_ENG_NR_REF and no OEI training.
 * @trace HLR-FCS-400
 */
static void send_supervision(const fcs_lane_t *l)
{
    const fcs_p1_t *p1 = &l->p1;
    hal_ecu_sup_t s;
    if (l->hal->ops->ecu_write != NULL) {
        (void)memset(&s, 0, sizeof(s));
        s.valid = p1->in_ok;
        s.on_ground = p1->in.on_ground;
        s.idle_req = p1->in.idle_req;
        s.inhibit_start = p1->health.inhibit_start;
        s.coll = p1->in.coll;
        s.nr_ref = FCS_ENG_NR_REF;
        s.oei_train = 0u;
        (void)l->hal->ops->ecu_write(l->hal->ctx, &s);
    }
}

/**
 * @brief The status of an engine control unit, and the engine state the lane publishes.
 *
 * @llr LLR-FCS-ENG-600 With an ecu_read operation of the HAL, ecu_follow shall read the status of
 *      both channels of the engine's unit and keep which are valid, which report themselves
 *      healthy, and whether a valid one reports the transfer valve on the reversion governor, the
 *      reversion test running, passed or failed. While a valid status of a channel in control
 *      with an engine state below ENG_STATE_COUNT is read, the engine state, abort reason, relight count,
 *      failure latch and fuel demand published shall be that channel's, with whether it hears no
 *      lane.
 * @llr LLR-FCS-ENG-601 After FCS_ENG_ECU_HOLD_FRAMES without such a status the lane shall publish
 *      those of its own model, first putting the model in the last state the unit reported when
 *      the two differ (governor integrator at the present fuel, failure latch as reported, lit in
 *      a running state); until then the last values of the unit are held.
 * @trace HLR-FCS-401
 */
static void ecu_follow(fcs_lane_t *l, azos_u8 i)
{
    fcs_ecu_view_t *v = &l->p1.ecu[i];
    fcs_engine_t *e = &l->p1.e[i];
    azos_bool found = false;
    azos_u8 c;
    v->rev = false;
    v->rev_test = false;
    v->rev_pass = false;
    v->rev_fail = false;
    for (c = 0u; c < HAL_ECU_CHANNELS; c++) {
        hal_ecu_status_t st;
        (void)memset(&st, 0, sizeof(st));
        v->ok[c] = (l->hal->ops->ecu_read != NULL) && (l->hal->ops->ecu_read(l->hal->ctx, i, c, &st) == HAL_OK);
        v->healthy[c] = v->ok[c] && st.healthy;
        if (v->ok[c]) {
            v->rev = v->rev || st.rev;
            v->rev_test = v->rev_test || st.rev_test;
            v->rev_pass = v->rev_pass || st.rev_pass;
            v->rev_fail = v->rev_fail || st.rev_fail;
            if (st.control && !found && (st.state < (azos_u8)ENG_STATE_COUNT)) {
                found = true;
                v->state = st.state;
                v->abort_reason = st.abort_reason;
                v->relights = st.relights;
                v->failed = st.failed;
                v->wf = st.wf;
                v->autonomous = st.autonomous;
            }
        }
    }
    if (found) {
        v->age = 0u;
        v->unit = true;
    } else if (v->age < AZOS_U16_MAX) {
        v->age++;
    } else {
        /* saturated */
    }
    if (v->unit && ((azos_u32)v->age >= FCS_ENG_ECU_HOLD_FRAMES)) {
        v->unit = false;
        if ((azos_u8)e->state != v->state) {
            set_state(e, (fcs_eng_state_t)v->state);
            e->gov_int = e->wf;
            e->failed_latched = v->failed;
            e->lit = e->lit || (e->state == ENG_IDLE) || delivering(e->state);
        }
    }
    if (!v->unit) {
        v->state = (azos_u8)e->state;
        v->abort_reason = e->abort_reason;
        v->relights = e->relights;
        v->failed = e->failed_latched;
        v->wf = e->wf;
        v->autonomous = false;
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
 *      constant FCS_ENG_NR_DOT_TAU (0 until two samples have been seen).
 * @llr LLR-FCS-ENG-027 It shall publish to P0 the engine states, whether no engine delivers
 *      power, whether one engine is inoperative, the smallest torque margin to the active
 *      limit (100 when none delivers power), the smallest TOT and N1 margins to the active
 *      limits of the engines delivering power (0 when none does), whether any engine starts,
 *      relights or runs, and
 *      whether any engine is in a start phase; and publish telemetry with the states, switches,
 *      fuel, engine data, abort reasons and relight attempts.
 * @llr LLR-FCS-ENG-241 It shall publish to P0 whether the tail gearbox speed is monitored
 *      (LLR-FCS-DRV-240) and whether it is confirmed below the rotor speed (DTS_TR_SPEED).
 * @llr LLR-FCS-ENG-506 Each frame it shall read the engine monitoring sensors (LLR-FCS-DRV-004)
 *      and, with a fresh input, apply the overspeed protection (LLR-FCS-ENG-504) to each engine
 *      after its state transitions and before its fuel control; it shall publish the fuel state
 *      to P0 and the drive-train telemetry (LLR-FCS-DRV-016) to P3.
 * @llr LLR-FCS-ENG-602 After its own model it shall take the status of the engine control units
 *      (LLR-FCS-ENG-600, 601); what it publishes of each engine to P0 and in the telemetry (state,
 *      abort reason, relight count, fuel demand, and what follows from the state) shall be the
 *      published values of LLR-FCS-ENG-600. It shall tell P0 whether every engine published as
 *      delivering power has its state from its unit (the unit's topping loops limit it).
 * @trace HLR-FCS-050, HLR-FCS-053, HLR-FCS-054, HLR-FCS-056, HLR-FCS-083, HLR-FCS-090,
 *        HLR-FCS-150, HLR-FCS-155, HLR-FCS-167, HLR-FCS-168, HLR-FCS-191, HLR-FCS-230, HLR-FCS-401,
 *        HLR-FCS-406
 */
void fcs_proc_engine(void *arg)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_p1_t *p1 = &l->p1;
    hal_engine_cmd_t cmd;
    msg_eng_to_fcs_t o;
    msg_tlm_eng_t t;
    azos_f32 oil_press[HAL_ENGINES];
    azos_u8 i;
    azos_bool first = true;

    p1->in_ok =(azos_sampling_read(l->os, PORT_FCS_TO_ENG, &p1->in, (azos_u16)sizeof(p1->in),
                                    NULL, NULL) == AZOS_OK);
    if (azos_sampling_read(l->os, PORT_HEALTH_TO_ENG, &p1->health, (azos_u16)sizeof(p1->health),
                           NULL, NULL) != AZOS_OK) {
        p1->health.inhibit_start = false;
    }

    if (p1->in_ok) {
        azos_f32 d = p1->nr_init ? ((p1->in.nr - p1->nr_prev) / FCS_DT) : 0.0f;
        p1->nr_dot += (d - p1->nr_dot) * (FCS_DT / FCS_ENG_NR_DOT_TAU);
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
    send_supervision(l);
    for (i = 0u; i < HAL_ENGINES; i++) {
        ecu_follow(l, i);
    }

    (void)memset(&o, 0, sizeof(o));
    o.tq_margin = FCS_ENG_TQ_MARGIN_NONE;
    o.unit_limits = true;
    for (i = 0u; i < HAL_ENGINES; i++) {
        fcs_eng_state_t st = (fcs_eng_state_t)p1->ecu[i].state;
        o.state[i] = (azos_u8)st;
        if (delivering(st)) {
            o.unit_limits = o.unit_limits && p1->ecu[i].unit;
            const azos_f32 *lim = (st == ENG_OEI) ? k_lim_oei : k_lim_aeo;
            azos_f32 m = lim[LIM_TQ] - p1->in.eng[i].torque;
            azos_f32 m_tot = lim[LIM_TOT] - p1->in.eng[i].tot;
            azos_f32 m_n1 = lim[LIM_N1] - p1->in.eng[i].n1;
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
        if ((st == ENG_IDLE) || delivering(st) || starting(st) || (st == ENG_RELIGHT)) {
            o.any_running = true;
        }
        if (starting(st)) {
            o.any_starting = true;
        }
    }
    o.all_out = !delivering((fcs_eng_state_t)p1->ecu[0].state) && !delivering((fcs_eng_state_t)p1->ecu[1].state);
    o.oei = (p1->ecu[0].state == (azos_u8)ENG_OEI) || (p1->ecu[1].state == (azos_u8)ENG_OEI);
    o.fuel = p1->dt.st.fuel;
    o.tr_spd_ok = p1->dt.tr_ok;
    o.tr_spd_low = (p1->dt.st.sys & (azos_u16)(1u << (azos_u8)DTS_TR_SPEED)) != 0u;
    (void)azos_sampling_write(l->os, PORT_ENG_TO_FCS, &o, (azos_u16)sizeof(o));

    (void)memset(&t, 0, sizeof(t));
    for (i = 0u; i < HAL_ENGINES; i++) {
        t.state[i] = p1->ecu[i].state;
        t.sw[i] = p1->in.eng_sw[i];
        t.wf[i] = p1->ecu[i].wf;
        t.n1[i] = p1->in.eng[i].n1;
        t.tot[i] = p1->in.eng[i].tot;
        t.tq[i] = p1->in.eng[i].torque;
        t.abort_reason[i] = p1->ecu[i].abort_reason;
        t.relights[i] = p1->ecu[i].relights;
        oil_press[i] = p1->in.eng[i].oil_press;
    }
    t.nr = p1->in.nr;
    fcs_dt_telemetry(&p1->dt, oil_press, &t.dt);
    (void)azos_sampling_write(l->os, PORT_TLM_ENG, &t, (azos_u16)sizeof(t));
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
static azos_bool exceeded(azos_u16 *n, azos_bool cond, azos_u32 limit)
{
    if (!cond) {
        *n = 0u;
    } else if (*n < AZOS_U16_MAX) {
        (*n)++;
    } else {
        /* saturated */
    }
    return (azos_u32)*n >= limit;
}

/**
 * @brief Monitoring of an engine control unit (monitor frames).
 *
 * @llr LLR-FCS-ENG-610 ecu_monitor shall give, for an engine, the bits EUB_* of its unit:
 *      HEARD while a channel sends a valid status. FUEL_REV when the transfer valve has been
 *      reported on the reversion governor (the engine interface unit's valid monitoring data, or
 *      a channel) for FCP_ECU_REV_PERSIST, or no channel has been heard for
 *      FCP_ECU_SILENT_PERSIST with the engine published as running (IDLE, FLY, OEI) and the engine
 *      interface unit's monitoring data not valid (the valve's position not known). The report of
 *      the valve shall not count while a channel reports its reversion test running, on the
 *      ground, for at most FCP_ECU_TEST_HOLD since that report began (TEST is set meanwhile).
 * @llr LLR-FCS-ENG-611 CHANNEL shall be set when, for FCP_ECU_CH_PERSIST, a channel has been not
 *      heard or not healthy with the other heard, or neither has been heard with the engine
 *      published as running; NO_LANE when the channel in control has
 *      reported that it hears no lane for FCP_ECU_LANES_PERSIST while this lane's own input is
 *      fresh (it sends a valid supervision). On the ground only: REV_FAIL
 *      while a channel reports the reversion test failed; UNTESTED when, for
 *      FCP_ECU_UNTESTED_PERSIST, the engine switch is at FLY, the engine is published as running, a
 *      channel is heard and none reports the test passed or failed.
 * @trace HLR-FCS-402, HLR-FCS-403, HLR-FCS-404, HLR-FCS-405
 */
static azos_u8 ecu_monitor(fcs_p1_t *p1, azos_u8 i)
{
    fcs_ecu_view_t *v = &p1->ecu[i];
    fcs_eng_state_t st = (fcs_eng_state_t)v->state;
    azos_bool running = (st == ENG_IDLE) || delivering(st);
    azos_bool ground = p1->in_ok && p1->in.on_ground;
    azos_bool heard = v->ok[0] || v->ok[1];
    azos_bool valve = v->rev || (p1->dt.mon_ok[i] && p1->dt.mon[i].fuel_rev);
    azos_bool silent = !heard && running && p1->in_ok;
    azos_bool hold;
    azos_u32 bits = heard ? EUB_HEARD : 0u;
    if (!v->rev_test) {
        v->test_n = 0u;
    } else if (v->test_n < AZOS_U16_MAX) {
        v->test_n++;
    } else {
        /* saturated */
    }
    hold = v->rev_test && ground && ((azos_u32)v->test_n <= FCP_ECU_TEST_HOLD);
    bits |= hold ? EUB_TEST : 0u;
    if (exceeded(&v->n[EUP_REV], valve && !hold, FCP_ECU_REV_PERSIST)) {
        bits |= EUB_FUEL_REV;
    }
    if (exceeded(&v->n[EUP_SILENT], silent && !p1->dt.mon_ok[i], FCP_ECU_SILENT_PERSIST)) {
        bits |= EUB_FUEL_REV;
    }
    if (exceeded(&v->n[EUP_CHANNEL], silent || (heard && (!v->healthy[0] || !v->healthy[1])), FCP_ECU_CH_PERSIST)) {
        bits |= EUB_CHANNEL;
    }
    if (exceeded(&v->n[EUP_NO_LANE], v->unit && v->autonomous && p1->in_ok, FCP_ECU_LANES_PERSIST)) {
        bits |= EUB_NO_LANE;
    }
    if (exceeded(&v->n[EUP_UNTESTED],
                 ground && heard && running && (p1->in.eng_sw[i] == HAL_ENG_SW_FLY) && !v->rev_pass && !v->rev_fail,
                 FCP_ECU_UNTESTED_PERSIST)) {
        bits |= EUB_UNTESTED;
    }
    bits |= (ground && heard && v->rev_fail) ? EUB_REV_FAIL : 0u;
    return (azos_u8)bits;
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
 * @llr LLR-FCS-ENG-612 The engine states, abort reasons, relights and failure latches it uses and
 *      publishes shall be the published values of LLR-FCS-ENG-600, and it shall publish the bits of
 *      LLR-FCS-ENG-610 and LLR-FCS-ENG-611 of each unit.
 * @trace HLR-FCS-054, HLR-FCS-055, HLR-FCS-059, HLR-FCS-061, HLR-FCS-150, HLR-FCS-166, HLR-FCS-401
 */
void fcs_proc_eng_monitor(void *arg)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_p1_t *p1 = &l->p1;
    msg_eng_status_t *s = &p1->status;
    fcs_dt_ctx_t c;
    azos_u8 i;

    (void)memset(s, 0, sizeof(*s));
    for (i = 0u; i < HAL_ENGINES; i++) {
        fcs_engine_t *e = &p1->e[i];
        fcs_eng_state_t st = (fcs_eng_state_t)p1->ecu[i].state;
        const azos_f32 *lim = (st == ENG_OEI) ? k_lim_oei : k_lim_aeo;
        azos_bool running = (st == ENG_IDLE) || delivering(st);
        s->state[i] = (azos_u8)st;
        s->ecu[i] = ecu_monitor(p1, i);
        s->overtemp[i] = exceeded(&e->exc_n[EXC_TOT], running && (p1->in.eng[i].tot > lim[LIM_TOT]),
                                  FCP_ENG_TOT_PERSIST);
        s->overtorque[i] = exceeded(&e->exc_n[EXC_TQ],
                                    running && (p1->in.eng[i].torque >
                                                (lim[LIM_TQ] + FCS_ENG_OVERTORQUE_MARGIN)),
                                    FCP_ENG_TQ_PERSIST);
        s->n1_high[i] = exceeded(&e->exc_n[EXC_N1], running && (p1->in.eng[i].n1 > lim[LIM_N1]),
                                 FCP_ENG_N1_PERSIST);
        s->abort[i] = (st == ENG_ABORT) || (st == ENG_MOTOR);
        s->abort_reason[i] = p1->ecu[i].abort_reason;
        s->relight[i] = (st == ENG_RELIGHT);
        s->failed[i] = p1->ecu[i].failed;
    }
    s->oei = (p1->ecu[0].state == (azos_u8)ENG_OEI) || (p1->ecu[1].state == (azos_u8)ENG_OEI);
    s->nr = p1->in.nr;
    s->in_flight = !p1->in.on_ground;
    fcs_dt_read_aircraft(&p1->dt, l->hal);
    (void)memset(&c, 0, sizeof(c));
    for (i = 0u; i < HAL_ENGINES; i++) {
        fcs_eng_state_t st = (fcs_eng_state_t)p1->ecu[i].state;
        c.running[i] = (st == ENG_IDLE) || delivering(st);
        c.n1[i] = p1->in.eng[i].n1;
        c.oil_press[i] = p1->in.eng[i].oil_press;
        c.eng_ok[i] = p1->in_ok && p1->in.eng_ok[i];
    }
    c.nr = p1->in.nr;
    c.nr_ok = p1->in_ok && p1->in.nr_ok;
    fcs_dt_evaluate(&p1->dt, &c);
    s->dt = p1->dt.st;
    (void)azos_sampling_write(l->os, PORT_ENG_STATUS, s, (azos_u16)sizeof(*s));
}
