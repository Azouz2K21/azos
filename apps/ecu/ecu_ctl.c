/**
 * @file ecu_ctl.c
 * @brief Engine control of an engine control unit channel: start sequence with crank, light-off
 *        and acceleration phases, start aborts and dry motoring, idle, N2 governing, limiting,
 *        failure detection and automatic relight, one engine inoperative, N2 overspeed
 *        protection, shutdown; and the tracking of the channel in control by the channel in
 *        standby. The law of partition P1 of the lanes (apps/fcs/src/fcs_engine.c until pull
 *        request 2), re-implemented here with the unit's own helpers and parameters
 *        (docs/design/engine-control-units.md section 5).
 */
#include "ecu.h"

#define ECU_FILE_ID ECU_FILE_CTL

/** Limits: N1 %, TOT deg C, torque %; all engines operating, then one engine inoperative. */
enum { LIM_N1 = 0, LIM_TOT, LIM_TQ, LIM_COUNT };
static const azos_f32 k_lim_aeo[LIM_COUNT] = { ECU_AEO_N1_MAX, ECU_AEO_TOT_MAX, ECU_AEO_TQ_MAX };
static const azos_f32 k_lim_oei[LIM_COUNT] = { ECU_OEI_N1_MAX, ECU_OEI_TOT_MAX, ECU_OEI_TQ_MAX };

/** Filter stages of the torque reading: on a steady rate the second stage is this many time
    constants behind the reading. */
#define ECU_TQ_LAG_STAGES 2.0f

/**
 * @brief Whether an engine state delivers flight power.
 *
 * @llr LLR-ECU-CTL-001 ecu_delivering shall be true for FLY and OEI.
 * @trace HLR-ECU-007, HLR-ECU-010
 */
azos_bool ecu_delivering(azos_u8 state)
{
    return (state == (azos_u8)ECU_ENG_FLY) || (state == (azos_u8)ECU_ENG_OEI);
}

/**
 * @brief Change the engine state and restart its timer.
 *
 * @llr LLR-ECU-CTL-003 A state change shall reset the state timer and the failure counter.
 * @trace HLR-ECU-007
 */
static void set_state(ecu_eng_t *e, ecu_eng_state_t s)
{
    if (e->state != (azos_u8)s) {
        e->state = (azos_u8)s;
        e->timer = 0u;
        e->fail_count = 0u;
    }
}

/**
 * @brief Abort a start.
 *
 * @llr LLR-ECU-CTL-004 An abort shall record its reason, record ECU_FLT_START_ABORT with the
 *      reason, and change to the given state: MOTOR after fuel has been injected, ABORT otherwise.
 * @trace HLR-ECU-007
 */
static void abort_start(ecu_t *u, ecu_abort_t reason, ecu_eng_state_t next)
{
    u->e.abort_reason = (azos_u8)reason;
    ECU_FAULT(u, ECU_FLT_START_ABORT, true, (azos_u32)reason);
    ECU_FAULT(u, ECU_FLT_START_ABORT, false, 0u);
    set_state(&u->e, next);
}

/**
 * @brief Move a value toward a target by at most a step.
 *
 * @llr LLR-ECU-CTL-005 rate_limit shall return the target when it is within the step of the
 *      value, and the value moved by the step toward the target otherwise.
 * @trace HLR-ECU-008
 */
static azos_f32 rate_limit(azos_f32 target, azos_f32 v, azos_f32 step)
{
    return ecu_clamp(target, v - step, v + step);
}

/**
 * @brief Start-phase transitions.
 *
 * @llr LLR-ECU-CTL-006 CRANK shall change to LIGHTOFF when N1 reaches ECU_N1_FUEL_ON; LIGHTOFF to
 *      ACCEL at light-off (TOT above ECU_TOT_LIGHTOFF); ACCEL to IDLE when N1 reaches
 *      ECU_N1_IDLE_REACHED, with the idle governor integrator set to the present fuel.
 * @llr LLR-ECU-CTL-007 A start shall abort: to ABORT when the switch returns to OFF (SWITCH) or
 *      when CRANK lasts more than ECU_CRANK_FRAMES (CRANK); to MOTOR when LIGHTOFF lasts more than
 *      ECU_LIGHTOFF_FRAMES without light-off (NO_LIGHT), when TOT exceeds ECU_TOT_START_MAX in
 *      LIGHTOFF or ACCEL (HOT), when N1 rises by less than ECU_N1_HUNG_RISE in a window of
 *      ECU_HUNG_FRAMES of ACCEL (HUNG), or when the start has lasted more than ECU_START_FRAMES
 *      (TIMEOUT).
 * @trace HLR-ECU-007
 */
static void start_transitions(ecu_t *u, azos_u8 sw, azos_f32 n1, azos_f32 tot)
{
    ecu_eng_t *e = &u->e;
    if (e->start_timer < AZOS_U16_MAX) {
        e->start_timer++;
    }
    if (tot > ECU_TOT_LIGHTOFF) {
        e->lit = true;
    }
    if (sw == (azos_u8)ECU_SW_OFF) {
        abort_start(u, ECU_ABORT_SWITCH, ECU_ENG_ABORT);
    } else if (e->state == (azos_u8)ECU_ENG_CRANK) {
        if (n1 >= ECU_N1_FUEL_ON) {
            set_state(e, ECU_ENG_LIGHTOFF);
        } else if ((azos_u32)e->timer > ECU_CRANK_FRAMES) {
            abort_start(u, ECU_ABORT_CRANK, ECU_ENG_ABORT);
        } else {
            /* cranking */
        }
    } else if (tot > ECU_TOT_START_MAX) {
        abort_start(u, ECU_ABORT_HOT, ECU_ENG_MOTOR);
    } else if (e->state == (azos_u8)ECU_ENG_LIGHTOFF) {
        if (e->lit) {
            set_state(e, ECU_ENG_ACCEL);
            e->n1_ref = n1;
        } else if ((azos_u32)e->timer > ECU_LIGHTOFF_FRAMES) {
            abort_start(u, ECU_ABORT_NO_LIGHT, ECU_ENG_MOTOR);
        } else {
            /* waiting for light-off */
        }
    } else if (n1 >= ECU_N1_IDLE_REACHED) {
        set_state(e, ECU_ENG_IDLE);
        e->gov_int = e->wf;
    } else if ((azos_u32)e->start_timer > ECU_START_FRAMES) {
        abort_start(u, ECU_ABORT_TIMEOUT, ECU_ENG_MOTOR);
    } else if (((azos_u32)e->timer % ECU_HUNG_FRAMES) == 0u) {
        if (n1 < (e->n1_ref + ECU_N1_HUNG_RISE)) {
            abort_start(u, ECU_ABORT_HUNG, ECU_ENG_MOTOR);
        } else {
            e->n1_ref = n1;
        }
    } else {
        /* accelerating */
    }
}

/**
 * @brief Whether the other engine's N1 and torque may be used.
 *
 * @llr LLR-ECU-CTL-009 other_data shall be true when the cross-engine frame is fresh and flags
 *      its N1 and torque usable.
 * @trace HLR-ECU-010
 */
static azos_bool other_data(const ecu_t *u)
{
    return u->xeng_ok && ((u->ox.flags & (azos_u8)ECU_XENG_F_DATA) != 0u);
}

/**
 * @brief OEI entry and exit of a running engine.
 *
 * @llr LLR-ECU-CTL-010 With fresh cross-engine data, FLY shall become OEI in flight when the other
 *      engine does not deliver power, or when it is losing power: own torque above
 *      ECU_OEI_SPLIT_TQ, the other's below ECU_OEI_SPLIT_SHARE times this engine's and its N1 at
 *      least ECU_OEI_SPLIT_N1 below this engine's. OEI shall return to FLY on the ground, or when
 *      the other engine delivers power with a torque of at least ECU_OEI_EXIT_SHARE times this
 *      engine's.
 * @llr LLR-ECU-CTL-011 Without fresh cross-engine data (OEI by droop), FLY shall become OEI in
 *      flight when own torque has been above ECU_AEO_TQ_MAX and N2 below ECU_OEI_DROOP_N2 for
 *      ECU_OEI_DROOP_FRAMES; OEI shall return to FLY on the ground, or when N2 is above the
 *      reference less ECU_OEI_DROOP_EXIT and own torque below ECU_AEO_TQ_MAX.
 * @trace HLR-ECU-010
 */
static void oei_transitions(ecu_t *u)
{
    ecu_eng_t *e = &u->e;
    azos_f32 tq = u->val[ECU_S_TQ];
    azos_f32 n1 = u->val[ECU_S_N1];
    azos_f32 n2 = u->val[ECU_S_N2];
    azos_bool tq_ok = u->use[ECU_S_TQ];
    if (u->xeng_ok) {
        azos_bool data = other_data(u) && tq_ok;
        azos_bool shared = ecu_delivering(u->ox.state) && data && (u->ox.tq >= (ECU_OEI_EXIT_SHARE * tq));
        azos_bool split = data && (tq > ECU_OEI_SPLIT_TQ) && (u->ox.tq < (ECU_OEI_SPLIT_SHARE * tq)) &&
                          (u->ox.n1 < (n1 - ECU_OEI_SPLIT_N1));
        e->droop_count = 0u;
        if ((e->state == (azos_u8)ECU_ENG_FLY) && !u->ground && (!ecu_delivering(u->ox.state) || split)) {
            e->state = (azos_u8)ECU_ENG_OEI;
        } else if ((e->state == (azos_u8)ECU_ENG_OEI) && (u->ground || shared)) {
            e->state = (azos_u8)ECU_ENG_FLY;
        } else {
            /* unchanged */
        }
    } else {
        azos_bool droop = tq_ok && (tq > ECU_AEO_TQ_MAX) && (n2 < ECU_OEI_DROOP_N2) && !u->ground;
        if ((e->state == (azos_u8)ECU_ENG_FLY) && droop) {
            if (e->droop_count < AZOS_U16_MAX) {
                e->droop_count++;
            }
            if ((azos_u32)e->droop_count >= ECU_OEI_DROOP_FRAMES) {
                e->state = (azos_u8)ECU_ENG_OEI;
            }
        } else {
            e->droop_count = 0u;
        }
        if ((e->state == (azos_u8)ECU_ENG_OEI) &&
            (u->ground || ((n2 > (e->nr_ref - ECU_OEI_DROOP_EXIT)) && tq_ok && (tq < ECU_AEO_TQ_MAX)))) {
            e->state = (azos_u8)ECU_ENG_FLY;
        }
    }
}

/**
 * @brief State transitions of a running engine (IDLE, FLY, OEI).
 *
 * @llr LLR-ECU-CTL-012 IDLE: switch FLY shall give FLY; switch OFF shall give SHUTDOWN. FLY and
 *      OEI: switch IDLE shall give IDLE; switch OFF shall give SHUTDOWN. On entering IDLE or FLY the
 *      governor integrator shall be set to the present fuel.
 * @llr LLR-ECU-CTL-013 IDLE, FLY and OEI: N1 below ECU_N1_RUNNING_MIN for ECU_FAIL_FRAMES shall
 *      give RELIGHT with the fuel demand cleared, counting the attempt, in flight; FAILED with the
 *      failure latched and ECU_FLT_ENG_FAIL recorded on the ground. Then the OEI transitions
 *      (LLR-ECU-CTL-010, LLR-ECU-CTL-011) apply.
 * @trace HLR-ECU-007, HLR-ECU-010
 */
static void running_transitions(ecu_t *u, azos_u8 sw, azos_f32 n1)
{
    ecu_eng_t *e = &u->e;
    if (sw == (azos_u8)ECU_SW_OFF) {
        set_state(e, ECU_ENG_SHUTDOWN);
    } else if ((sw == (azos_u8)ECU_SW_IDLE) && (e->state != (azos_u8)ECU_ENG_IDLE)) {
        set_state(e, ECU_ENG_IDLE);
        e->gov_int = e->wf;
    } else if ((sw == (azos_u8)ECU_SW_FLY) && (e->state == (azos_u8)ECU_ENG_IDLE)) {
        set_state(e, ECU_ENG_FLY);
        e->gov_int = e->wf;
    } else {
        /* keep */
    }
    if ((n1 < ECU_N1_RUNNING_MIN) && (e->state != (azos_u8)ECU_ENG_SHUTDOWN)) {
        e->fail_count++;
        if ((azos_u32)e->fail_count >= ECU_FAIL_FRAMES) {
            if (!u->ground) {
                set_state(e, ECU_ENG_RELIGHT);
                e->wf = 0.0f;
                if (e->relights < AZOS_U8_MAX) {
                    e->relights++;
                }
            } else {
                set_state(e, ECU_ENG_FAILED);
                e->failed_latched = true;
                ECU_FAULT(u, ECU_FLT_ENG_FAIL, true, e->state);
            }
        }
    } else {
        e->fail_count = 0u;
    }
    oei_transitions(u);
}

/**
 * @brief Engine switch as the state machine takes it.
 *
 * @llr LLR-ECU-CTL-014 While the idle request is in use, or OEI training selects this engine, a
 *      switch at FLY shall be taken as a switch at IDLE.
 * @trace HLR-ECU-005, HLR-ECU-019
 */
static azos_u8 switch_taken(const ecu_t *u)
{
    azos_bool trained = (u->train == (azos_u8)((azos_u8)ECU_TRAIN_ENG1 + u->eng));
    azos_u8 sw = u->sw;
    if ((u->idle_req || trained) && (sw == (azos_u8)ECU_SW_FLY)) {
        sw = (azos_u8)ECU_SW_IDLE;
    }
    return sw;
}

/**
 * @brief State transitions of the engine.
 *
 * @llr LLR-ECU-CTL-015 OFF: a switch at IDLE or FLY with a usable N1 at or above
 *      ECU_N1_IDLE_REACHED (an engine already running when this channel starts) shall resume control
 *      in the state of the switch: in FLY with the fuel demand at ECU_WF_FF0 + ECU_WF_FF1 x
 *      collective (the governor then starts from that fuel, LLR-ECU-CTL-018), in IDLE with the fuel
 *      demand and the governor integrator at ECU_WF_RESUME_IDLE. Otherwise a switch at IDLE or FLY
 *      without the start inhibit
 *      and with a usable N1 shall begin a start in CRANK with no fuel, light-off not seen and no
 *      abort reason.
 * @llr LLR-ECU-CTL-016 RELIGHT: switch OFF shall give SHUTDOWN; N1 at or above ECU_N1_IDLE_REACHED
 *      shall give FLY when the switch is at FLY (the governor then starts from the present fuel,
 *      LLR-ECU-CTL-018: the relit engine's fuel does not step), or IDLE with the integrator at the
 *      present fuel; more than ECU_RELIGHT_FRAMES, or N1 below ECU_N1_RELIGHT_MIN, shall give FAILED
 *      with the failure latched.
 * @llr LLR-ECU-CTL-017 SHUTDOWN shall become OFF when N1 falls below ECU_N1_STOPPED, or IDLE when
 *      the switch leaves OFF with N1 still at or above ECU_N1_IDLE_REACHED. MOTOR shall become ABORT
 *      after ECU_MOTOR_FRAMES, or OFF when the switch is set to OFF. FAILED and ABORT shall become
 *      OFF when the switch is set to OFF, clearing the latched failure and the overspeed trip.
 * @trace HLR-ECU-007
 */
static void transitions(ecu_t *u)
{
    ecu_eng_t *e = &u->e;
    azos_u8 sw = switch_taken(u);
    azos_f32 n1 = u->val[ECU_S_N1];
    azos_f32 tot = u->use[ECU_S_TOT] ? u->val[ECU_S_TOT] : 0.0f;

    if (e->timer < AZOS_U16_MAX) {
        e->timer++;
    }
    switch (e->state) {
    case ECU_ENG_OFF:
        if ((sw != (azos_u8)ECU_SW_OFF) && (n1 >= ECU_N1_IDLE_REACHED) && u->use[ECU_S_N1]) {
            /* in FLY the governor sets its integrator from this fuel in the same frame
               (LLR-ECU-CTL-018); the idle loop starts from the integrator set here */
            if (sw == (azos_u8)ECU_SW_FLY) {
                set_state(e, ECU_ENG_FLY);
                e->wf = ECU_WF_FF0 + (ECU_WF_FF1 * u->coll);
            } else {
                set_state(e, ECU_ENG_IDLE);
                e->wf = ECU_WF_RESUME_IDLE;
                e->gov_int = e->wf;
            }
            e->lit = true;
        } else if ((sw != (azos_u8)ECU_SW_OFF) && !u->inhibit && u->use[ECU_S_N1]) {
            set_state(e, ECU_ENG_CRANK);
            e->lit = false;
            e->abort_reason = (azos_u8)ECU_ABORT_NONE;
            e->start_timer = 0u;
            e->wf = 0.0f;
        } else {
            /* stays off */
        }
        break;
    case ECU_ENG_CRANK:
    case ECU_ENG_LIGHTOFF:
    case ECU_ENG_ACCEL:
        start_transitions(u, sw, n1, tot);
        break;
    case ECU_ENG_IDLE:
    case ECU_ENG_FLY:
    case ECU_ENG_OEI:
        running_transitions(u, sw, n1);
        break;
    case ECU_ENG_RELIGHT:
        if (sw == (azos_u8)ECU_SW_OFF) {
            set_state(e, ECU_ENG_SHUTDOWN);
        } else if (n1 >= ECU_N1_IDLE_REACHED) {
            if (sw == (azos_u8)ECU_SW_FLY) {
                set_state(e, ECU_ENG_FLY); /* the governor starts from the present fuel (LLR-ECU-CTL-018) */
            } else {
                set_state(e, ECU_ENG_IDLE);
                e->gov_int = e->wf;
            }
        } else if (((azos_u32)e->timer > ECU_RELIGHT_FRAMES) || (n1 < ECU_N1_RELIGHT_MIN)) {
            set_state(e, ECU_ENG_FAILED);
            e->failed_latched = true;
            ECU_FAULT(u, ECU_FLT_ENG_FAIL, true, e->state);
        } else {
            /* relighting */
        }
        break;
    case ECU_ENG_SHUTDOWN:
        if (n1 < ECU_N1_STOPPED) {
            set_state(e, ECU_ENG_OFF);
        } else if ((sw != (azos_u8)ECU_SW_OFF) && (n1 >= ECU_N1_IDLE_REACHED)) {
            set_state(e, ECU_ENG_IDLE);
        } else {
            /* spooling down */
        }
        break;
    case ECU_ENG_MOTOR:
        if (sw == (azos_u8)ECU_SW_OFF) {
            set_state(e, ECU_ENG_OFF);
        } else if ((azos_u32)e->timer > ECU_MOTOR_FRAMES) {
            set_state(e, ECU_ENG_ABORT);
        } else {
            /* motoring */
        }
        break;
    case ECU_ENG_FAILED:
    case ECU_ENG_ABORT:
    default:
        if (sw == (azos_u8)ECU_SW_OFF) {
            set_state(e, ECU_ENG_OFF);
            e->failed_latched = false;
            e->osp_trip = false;
            ECU_FAULT(u, ECU_FLT_ENG_FAIL, false, 0u);
            ECU_FAULT(u, ECU_FLT_OVERSPEED, false, 0u);
        }
        break;
    }
}

/**
 * @brief The speed the governor holds.
 *
 * @llr LLR-ECU-CTL-029 governed_speed shall be the N2 in use; or, while the own torque is usable
 *      and below ECU_ENGAGE_TQ (the engine does not drive the rotor yet) and the other engine
 *      delivers power with usable cross-engine data, the other engine's N2 when it is the higher
 *      (the rotor speed, which a free turbine never exceeds).
 * @trace HLR-ECU-008, HLR-ECU-010
 */
static azos_f32 governed_speed(const ecu_t *u)
{
    azos_f32 n2 = u->val[ECU_S_N2];
    if (u->use[ECU_S_TQ] && (u->val[ECU_S_TQ] < ECU_ENGAGE_TQ) && other_data(u) && ecu_delivering(u->ox.state) &&
        (u->ox.n2 > n2)) {
        n2 = u->ox.n2;
    }
    return n2;
}

/**
 * @brief Fuel of the N2 governor (FLY, OEI), before the limits.
 *
 * @llr LLR-ECU-CTL-018 On entering FLY or OEI from another state, the governor reference shall
 *      start at the present governed speed (LLR-ECU-CTL-029), at most the NR reference in use, and the governor integrator shall
 *      be set so that the fuel does not step; the reference shall then move to the NR reference in
 *      use at ECU_NR_RAMP per second.
 * @llr LLR-ECU-CTL-019 The fuel shall be the feedforward ECU_WF_FF0 + ECU_WF_FF1 x collective plus
 *      a PI loop on the governed speed (LLR-ECU-CTL-029) toward the governor reference (ECU_K_GOV_P, ECU_K_GOV_I, integrator within
 *      +-ECU_GOV_INT_MAX), plus ECU_K_GOV_D times the reference rate less the filtered N2 rate,
 *      plus torque sharing when both engines deliver power, the cross-engine data is usable and the
 *      other engine's N1 is at least ECU_SHARE_N1_MIN: ECU_K_SHARE x (other torque - own torque),
 *      limited to 0..ECU_SHARE_MAX; while the other engine's torque is the higher, the integrator
 *      shall also rise by ECU_K_SHARE_I x the difference (at most ECU_SHARE_DIFF_MAX) per second.
 * @trace HLR-ECU-008
 */
static azos_f32 governor(ecu_t *u)
{
    ecu_eng_t *e = &u->e;
    azos_f32 ff = ECU_WF_FF0 + (ECU_WF_FF1 * u->coll);
    azos_f32 n2 = governed_speed(u);
    azos_f32 share = 0.0f;
    azos_f32 ref_prev;
    azos_f32 damp;
    azos_f32 err;
    if (!e->gov_on) {
        e->gov_on = true;
        e->nr_ref = ecu_clamp(n2, 0.0f, u->nr_ref);
        e->gov_int = ecu_clamp(e->wf - ff + (ECU_K_GOV_D * e->n2_dot), -ECU_GOV_INT_MAX, ECU_GOV_INT_MAX);
    }
    ref_prev = e->nr_ref;
    e->nr_ref = rate_limit(u->nr_ref, e->nr_ref, ECU_NR_RAMP * ECU_DT);
    damp = ECU_K_GOV_D * (((e->nr_ref - ref_prev) / ECU_DT) - e->n2_dot);
    err = e->nr_ref - n2;
    e->gov_int = ecu_clamp(e->gov_int + (ECU_K_GOV_I * err * ECU_DT), -ECU_GOV_INT_MAX, ECU_GOV_INT_MAX);
    if (other_data(u) && ecu_delivering(u->ox.state) && u->use[ECU_S_TQ] && (u->ox.n1 >= ECU_SHARE_N1_MIN)) {
        azos_f32 diff = u->ox.tq - u->val[ECU_S_TQ];
        share = ecu_clamp(ECU_K_SHARE * diff, 0.0f, ECU_SHARE_MAX);
        e->gov_int = ecu_clamp(e->gov_int + (ECU_K_SHARE_I * ecu_clamp(diff, 0.0f, ECU_SHARE_DIFF_MAX) * ECU_DT),
                               -ECU_GOV_INT_MAX, ECU_GOV_INT_MAX);
    }
    return ff + (ECU_K_GOV_P * err) + damp + e->gov_int + share;
}

/**
 * @brief The torque reading through its two filter stages, and its rate.
 *
 * @llr LLR-ECU-CTL-030 With a usable torque reading, tq_filter shall pass it through two first-order
 *      stages of time constant ECU_TQ_TAU, one after the other, and take the torque rate as the
 *      change of the second stage over ECU_DT. The first usable reading shall set both stages to it
 *      (rate 0). Without a usable reading the rate shall be 0 and the next usable reading shall
 *      start the stages again.
 * @trace HLR-ECU-023
 */
static void tq_filter(ecu_t *u)
{
    ecu_eng_t *e = &u->e;
    if (!u->use[ECU_S_TQ]) {
        e->tq_init = false;
        e->tq_dot = 0.0f;
    } else if (!e->tq_init) {
        e->tq_init = true;
        e->tq_f1 = u->val[ECU_S_TQ];
        e->tq_f2 = u->val[ECU_S_TQ];
        e->tq_dot = 0.0f;
    } else {
        azos_f32 before = e->tq_f2;
        e->tq_f1 += (u->val[ECU_S_TQ] - e->tq_f1) * (ECU_DT / ECU_TQ_TAU);
        e->tq_f2 += (e->tq_f1 - e->tq_f2) * (ECU_DT / ECU_TQ_TAU);
        e->tq_dot = (e->tq_f2 - before) / ECU_DT;
    }
}

/**
 * @brief The torque the topping loop acts on: where the torque will be, at its present rate.
 *
 * @llr LLR-ECU-CTL-031 tq_ahead shall return the second filter stage of the torque (LLR-ECU-CTL-030)
 *      plus the torque rate times twice (ECU_TQ_TAU - ECU_DT), which is how far the two stages are
 *      behind the reading on a steady rate, plus the anticipation: the torque rate times
 *      ECU_TQ_LEAD_S. A falling torque is anticipated as a rising one.
 * @trace HLR-ECU-023
 */
static azos_f32 tq_ahead(const ecu_eng_t *e)
{
    return e->tq_f2 + (((ECU_TQ_LAG_STAGES * (ECU_TQ_TAU - ECU_DT)) + ECU_TQ_LEAD_S) * e->tq_dot);
}

/**
 * @brief Limits of the governed fuel (FLY, OEI).
 *
 * @llr LLR-ECU-CTL-020 The governor fuel, after the rate limits ECU_WF_DEC and ECU_WF_ACC per
 *      second, shall be raised to at least the present fuel plus ECU_K_LIM x ECU_LIM_N1_SCALE x
 *      (ECU_N1_FLT_IDLE - N1), then limited by topping loops on N1 (held ECU_N1_TOP_MARGIN under its
 *      limit, so that the steady state is below the limit and not on it), TOT and torque with the active
 *      limits (OEI limits in OEI without OEI training, AEO limits otherwise), each giving the
 *      present fuel plus ECU_K_LIM x margin x its scale, the smallest applying (a TOT or torque loop
 *      only with its reading usable; the torque loop on the anticipated torque of
 *      LLR-ECU-CTL-031), and by the N2 topping loop: for N2 above ECU_N2_TOP the
 *      present fuel plus ECU_K_N2_TOP x (ECU_N2_TOP - N2). The governor integrator shall follow the
 *      fuel these loops add or remove; whether a topping loop reduced the fuel shall be kept.
 * @trace HLR-ECU-009, HLR-ECU-019, HLR-ECU-022, HLR-ECU-023
 */
static azos_f32 limits(ecu_t *u, azos_f32 gov)
{
    ecu_eng_t *e = &u->e;
    const azos_f32 *lim = ((e->state == (azos_u8)ECU_ENG_OEI) && (u->train == (azos_u8)ECU_TRAIN_NONE)) ? k_lim_oei
                                                                                                         : k_lim_aeo;
    azos_f32 n1 = u->val[ECU_S_N1];
    azos_f32 wf = ecu_clamp(gov, e->wf - (ECU_WF_DEC * ECU_DT), e->wf + (ECU_WF_ACC * ECU_DT));
    azos_f32 top = wf;
    azos_f32 floored;
    azos_f32 w;
    w = e->wf + (ECU_K_LIM * (ECU_N1_FLT_IDLE - n1) * ECU_LIM_N1_SCALE);
    if (w > wf) {
        wf = w;
    }
    floored = wf;
    w = e->wf + (ECU_K_LIM * ((lim[LIM_N1] - ECU_N1_TOP_MARGIN) - n1) * ECU_LIM_N1_SCALE);
    if (w < wf) {
        wf = w;
    }
    if (u->use[ECU_S_TOT]) {
        w = e->wf + (ECU_K_LIM * (lim[LIM_TOT] - u->val[ECU_S_TOT]) * ECU_LIM_TOT_SCALE);
        if (w < wf) {
            wf = w;
        }
    }
    if (u->use[ECU_S_TQ]) {
        w = e->wf + (ECU_K_LIM * (lim[LIM_TQ] - tq_ahead(e)) * ECU_LIM_TQ_SCALE);
        if (w < wf) {
            wf = w;
        }
    }
    if (u->use[ECU_S_N2] && (u->val[ECU_S_N2] > ECU_N2_TOP)) {
        w = e->wf + (ECU_K_N2_TOP * (ECU_N2_TOP - u->val[ECU_S_N2]));
        if (w < wf) {
            wf = w;
        }
    }
    e->limiting = (wf < floored);
    e->gov_int = ecu_clamp(e->gov_int - (top - wf), -ECU_GOV_INT_MAX, ECU_GOV_INT_MAX);
    return wf;
}

/**
 * @brief Fuel demand and engine discretes.
 *
 * @llr LLR-ECU-CTL-021 CRANK and MOTOR shall command the starter only, no fuel. LIGHTOFF shall
 *      command starter, ignition and the shut-off valve open, the fuel starting at ECU_WF_START and
 *      rising at ECU_WF_START_RAMP per second. ACCEL shall command the starter while N1 is below
 *      ECU_N1_STARTER_OFF, ignition, the valve open and fuel rising at ECU_WF_START_RAMP per second,
 *      above N1 ECU_ACCEL_N1_IDLE moved toward the idle N1 by ECU_K_IDLE_P x (ECU_N1_IDLE_REF - N1)
 *      x ECU_ACCEL_IDLE_GAIN per second.
 * @llr LLR-ECU-CTL-022 IDLE shall command the valve open and govern the fuel to N1 ECU_N1_IDLE_REF by a PI
 *      loop (ECU_K_IDLE_P, ECU_K_IDLE_I, integrator within ECU_IDLE_INT_MIN..ECU_IDLE_INT_MAX); in
 *      flight while the idle request is in use or OEI training selects this engine, toward
 *      ECU_N1_FLT_IDLE.
 * @llr LLR-ECU-CTL-023 FLY and OEI shall command the valve open and the fuel of LLR-ECU-CTL-018 to
 *      LLR-ECU-CTL-020. RELIGHT shall command ignition and the valve open without the starter, the
 *      fuel starting at ECU_WF_RELIGHT and rising at ECU_WF_RELIGHT_RAMP per second up to
 *      ECU_WF_RELIGHT_MAX. OFF, SHUTDOWN, FAILED and ABORT shall command the valve closed, no fuel,
 *      no ignition and no starter.
 * @llr LLR-ECU-CTL-024 While running (IDLE, FLY, OEI) the fuel shall change by at most ECU_WF_ACC
 *      per second up and ECU_WF_DEC per second down and stay within ECU_WF_MIN_RUN..1; it shall
 *      always stay within 0..1. The governor shall be marked off in any state other than FLY and
 *      OEI.
 * @trace HLR-ECU-007, HLR-ECU-008, HLR-ECU-009, HLR-ECU-019
 */
static void fuel(ecu_t *u)
{
    ecu_eng_t *e = &u->e;
    azos_f32 n1 = u->val[ECU_S_N1];
    azos_f32 wf = e->wf;
    e->starter = false;
    e->ign = false;
    e->valve = false;
    e->limiting = false;
    if (!ecu_delivering(e->state)) {
        e->gov_on = false;
    }
    switch (e->state) {
    case ECU_ENG_CRANK:
    case ECU_ENG_MOTOR:
        e->starter = true;
        wf = 0.0f;
        break;
    case ECU_ENG_LIGHTOFF:
        e->starter = true;
        e->ign = true;
        e->valve = true;
        wf = (e->wf <= 0.0f) ? ECU_WF_START : (e->wf + (ECU_WF_START_RAMP * ECU_DT));
        break;
    case ECU_ENG_ACCEL:
        e->starter = (n1 < ECU_N1_STARTER_OFF);
        e->ign = true;
        e->valve = true;
        wf = e->wf + (ECU_WF_START_RAMP * ECU_DT);
        if (n1 > ECU_ACCEL_N1_IDLE) {
            wf = e->wf + (ECU_K_IDLE_P * (ECU_N1_IDLE_REF - n1) * ECU_DT * ECU_ACCEL_IDLE_GAIN);
        }
        break;
    case ECU_ENG_RELIGHT:
        e->ign = true;
        e->valve = true;
        wf = (e->wf <= 0.0f) ? ECU_WF_RELIGHT
                             : ecu_clamp(e->wf + (ECU_WF_RELIGHT_RAMP * ECU_DT), 0.0f, ECU_WF_RELIGHT_MAX);
        break;
    case ECU_ENG_IDLE: {
        azos_bool low = (u->idle_req || (u->train == (azos_u8)((azos_u8)ECU_TRAIN_ENG1 + u->eng))) && !u->ground;
        azos_f32 ref = low ? ECU_N1_FLT_IDLE : ECU_N1_IDLE_REF;
        e->valve = true;
        e->gov_int = ecu_clamp(e->gov_int + (ECU_K_IDLE_I * (ref - n1) * ECU_DT), ECU_IDLE_INT_MIN, ECU_IDLE_INT_MAX);
        wf = e->gov_int + (ECU_K_IDLE_P * (ref - n1));
        break;
    }
    case ECU_ENG_FLY:
    case ECU_ENG_OEI:
        e->valve = true;
        wf = limits(u, governor(u));
        break;
    case ECU_ENG_OFF:
    case ECU_ENG_SHUTDOWN:
    case ECU_ENG_FAILED:
    case ECU_ENG_ABORT:
    default:
        wf = 0.0f;
        break;
    }
    if ((e->state == (azos_u8)ECU_ENG_IDLE) || ecu_delivering(e->state)) {
        wf = ecu_clamp(wf, e->wf - (ECU_WF_DEC * ECU_DT), e->wf + (ECU_WF_ACC * ECU_DT));
        wf = ecu_clamp(wf, ECU_WF_MIN_RUN, 1.0f);
    }
    e->wf = ecu_clamp(wf, 0.0f, 1.0f);
}

/**
 * @brief N2 overspeed protection.
 *
 * @llr LLR-ECU-CTL-025 The protection shall be armed while the valve may be open (LIGHTOFF, ACCEL,
 *      RELIGHT, IDLE, FLY, OEI), except in flight while the other engine is not known to deliver
 *      power (the cross-engine data not fresh, or the other engine not in FLY or OEI), so that it
 *      never shuts down the last engine delivering power. Armed, a usable N2 above ECU_N2_TRIP for
 *      ECU_N2_TRIP_FRAMES shall latch the trip, record ECU_FLT_OVERSPEED and change the engine to
 *      FAILED with the failure latched and the fuel demand cleared.
 * @trace HLR-ECU-011
 */
static void overspeed(ecu_t *u)
{
    ecu_eng_t *e = &u->e;
    azos_u8 st = e->state;
    azos_bool fuelled = (st == (azos_u8)ECU_ENG_LIGHTOFF) || (st == (azos_u8)ECU_ENG_ACCEL) ||
                        (st == (azos_u8)ECU_ENG_RELIGHT) || (st == (azos_u8)ECU_ENG_IDLE) || ecu_delivering(st);
    azos_bool last = !u->ground && (!u->xeng_ok || !ecu_delivering(u->ox.state));
    azos_bool over = fuelled && !last && u->use[ECU_S_N2] && (u->val[ECU_S_N2] > ECU_N2_TRIP);
    if (!over) {
        e->osp_count = 0u;
    } else if (e->osp_count < AZOS_U16_MAX) {
        e->osp_count++;
    } else {
        /* saturated */
    }
    if (((azos_u32)e->osp_count >= ECU_N2_TRIP_FRAMES) && !e->osp_trip) {
        e->osp_trip = true;
        set_state(e, ECU_ENG_FAILED);
        e->failed_latched = true;
        e->wf = 0.0f;
        ECU_FAULT(u, ECU_FLT_OVERSPEED, true, ecu_clamp(u->val[ECU_S_N2], 0.0f, ECU_N2_MAX));
    }
}

/**
 * @brief N2 rate.
 *
 * @llr LLR-ECU-CTL-026 n2_rate shall update the filtered N2 rate with the difference of two
 *      successive values of the governed speed (LLR-ECU-CTL-029) over ECU_DT, filtered with the time constant ECU_NR_DOT_TAU (0 until
 *      two values have been seen).
 * @trace HLR-ECU-008
 */
static void n2_rate(ecu_t *u)
{
    ecu_eng_t *e = &u->e;
    azos_f32 n2 = governed_speed(u);
    azos_f32 d = e->n2_init ? ((n2 - e->n2_prev) / ECU_DT) : 0.0f;
    e->n2_dot += (d - e->n2_dot) * (ECU_DT / ECU_NR_DOT_TAU);
    e->n2_prev = n2;
    e->n2_init = true;
}

/**
 * @brief One frame of engine control.
 *
 * @llr LLR-ECU-CTL-027 ecu_control shall update the N2 rate and the filtered torque (LLR-ECU-CTL-030),
 *      then the state transitions, the overspeed protection and the fuel demand and discretes, in
 *      this order.
 * @trace HLR-ECU-007, HLR-ECU-008, HLR-ECU-009, HLR-ECU-011, HLR-ECU-023
 */
void ecu_control(ecu_t *u)
{
    n2_rate(u);
    tq_filter(u);
    transitions(u);
    overspeed(u);
    fuel(u);
}

/**
 * @brief Track the channel in control (standby).
 *
 * @llr LLR-ECU-CTL-028 ecu_track shall update the N2 rate and the filtered torque (LLR-ECU-CTL-030,
 *      so that a change-over finds them current), take from the partner's frame the engine
 *      state (restarting the state timer when it changes), the abort reason, the relight count, the
 *      governor reference and integrator and the start timer, set the fuel demand to the metering
 *      valve position, mark the governor on in FLY and OEI and the engine lit in any running state,
 *      and the failure latched in FAILED; it shall command no discrete.
 * @trace HLR-ECU-014
 */
void ecu_track(ecu_t *u)
{
    ecu_eng_t *e = &u->e;
    const ecu_xch_t *p = &u->px;
    n2_rate(u);
    tq_filter(u);
    if (p->state < (azos_u8)ECU_ENG_STATES) {
        set_state(e, (ecu_eng_state_t)p->state);
    }
    e->abort_reason = p->abort_reason;
    e->relights = p->relights;
    e->nr_ref = p->nr_ref;
    e->gov_int = p->gov_int;
    e->start_timer = (azos_u16)((azos_u32)p->start_s * ECU_FRAMES_PER_S);
    e->wf = ecu_clamp(u->io->fmv, 0.0f, 1.0f);
    e->gov_on = ecu_delivering(e->state);
    e->lit = e->lit || ecu_delivering(e->state) || (e->state == (azos_u8)ECU_ENG_IDLE) ||
             (e->state == (azos_u8)ECU_ENG_ACCEL);
    e->failed_latched = (e->state == (azos_u8)ECU_ENG_FAILED);
    e->starter = false;
    e->ign = false;
    e->valve = false;
    e->limiting = false;
}
