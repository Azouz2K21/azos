/**
 * @file fcs_modes.c
 * @brief Flight phase, control-law selection and autopilot mode logic.
 */
#include <math.h>

#include "fcs_internal.h"
#include "fcs_modes_params.h"
#include "fcs_util.h"

/**
 * @brief Whether a phase is a ground phase.
 *
 * @llr LLR-FCS-MOD-001 The ground phases shall be POWER_UP, PBIT, GROUND_OFF, MAINTENANCE,
 *      ENGINE_START, GROUND_IDLE, GROUND_RUN, SHUTDOWN and PBIT_FAIL.
 * @trace HLR-FCS-031
 */
static azos_bool ground_phase(fcs_phase_t ph)
{
    return (ph == PH_POWER_UP) || (ph == PH_PBIT) || (ph == PH_GROUND_OFF) ||
           (ph == PH_MAINTENANCE) || (ph == PH_ENGINE_START) || (ph == PH_GROUND_IDLE) ||
           (ph == PH_GROUND_RUN) || (ph == PH_SHUTDOWN) || (ph == PH_PBIT_FAIL);
}

/**
 * @brief Power loss of both engines from torque and rotor speed, ahead of the engine states.
 *
 * @llr LLR-FCS-MOD-250 Airborne, with every engine's voted torque below MOD_PL_TQ and either the
 *      voted rotor speed below MOD_PL_NR and its rate (filtered with MOD_PL_TAU) below
 *      -MOD_PL_NRDOT, or the rotor speed below MOD_PL_NR_FAST and its rate below
 *      -MOD_PL_NRDOT_FAST, for MOD_PL_FRAMES frames in a row, the power loss shall be declared.
 *      It shall be cleared on the ground; once the engine states have confirmed it (no engine delivering power), when
 *      an engine delivers power again; and without that confirmation within MOD_PL_CONFIRM_FRAMES,
 *      or when an engine's torque exceeds MOD_PL_TQ_CLEAR.
 * @trace HLR-FCS-247
 */
static void power_loss(fcs_p0_t *p0)
{
    fcs_pl_t *pl = &p0->pl;
    azos_f32 raw = (p0->v.nr - pl->nr_prev) / FCS_DT;
    azos_f32 tq = p0->v.eng[0].torque;
    azos_u32 i;
    for (i = 1u; i < (azos_u32)HAL_ENGINES; i++) {
        if (p0->v.eng[i].torque > tq) {
            tq = p0->v.eng[i].torque;
        }
    }
    if (pl->nr_prev <= 0.0f) {
        raw = 0.0f;
    }
    pl->nr_prev = p0->v.nr;
    pl->nr_dot += (raw - pl->nr_dot) * (FCS_DT / MOD_PL_TAU);
    if (p0->v.wow) {
        pl->lost = false;
        pl->n = 0u;
    } else if (!pl->lost) {
        if ((tq < MOD_PL_TQ) && (((p0->v.nr < MOD_PL_NR) && (pl->nr_dot < -MOD_PL_NRDOT)) ||
                                 ((p0->v.nr < MOD_PL_NR_FAST) && (pl->nr_dot < -MOD_PL_NRDOT_FAST)))) {
            pl->n++;
        } else {
            pl->n = 0u;
        }
        if (pl->n >= MOD_PL_FRAMES) {
            pl->lost = true;
            pl->age = 0u;
            pl->n = 0u;
        }
    } else if (p0->eng.all_out) {
        pl->age = AZOS_U16_MAX; /* confirmed: the engine states lead from here */
    } else if ((pl->age == AZOS_U16_MAX) || (tq > MOD_PL_TQ_CLEAR) || (pl->age >= MOD_PL_CONFIRM_FRAMES)) {
        pl->lost = false;
    } else {
        pl->age++;
    }
}

/**
 * @brief Determine the flight phase.
 *
 * @llr LLR-FCS-MOD-002 While the power-up BIT runs the phase shall be PBIT, and after a failed
 *      power-up BIT it shall be PBIT_FAIL.
 * @llr LLR-FCS-MOD-003 With maintenance mode active the phase shall be MAINTENANCE.
 * @llr LLR-FCS-MOD-004 On the ground (weight on wheels) the phase shall be ENGINE_START while an
 *      engine starts; otherwise with an engine running, GROUND_RUN at rotor speed of 95 % or
 *      more and GROUND_IDLE below; with no engine running, SHUTDOWN above 10 % rotor speed and
 *      GROUND_OFF below.
 * @llr LLR-FCS-MOD-005 Airborne the phase shall be AUTOROTATION while no engine delivers power
 *      or the power loss of LLR-FCS-MOD-250 is declared;
 *      TAKEOFF after leaving a ground phase until the height exceeds 3 m; otherwise
 *      FORWARD_FLIGHT in forward-flight mode, LANDING below 3 m while descending faster than
 *      0.2 m/s, and HOVER otherwise. Only a valid height above ground shall count as below
 *      3 m.
 * @trace HLR-FCS-031, HLR-FCS-134, HLR-FCS-247
 */
static fcs_phase_t next_phase(const fcs_p0_t *p0)
{
    const fcs_nav_t *n = &p0->nav;
    fcs_phase_t ph = p0->phase;

    if (p0->health.pbit == (azos_u8)BIT_FAIL) {
        ph = PH_PBIT_FAIL;
    } else if (p0->health.pbit != (azos_u8)BIT_PASS) {
        ph = PH_PBIT;
    } else if (p0->health.maint_active) {
        ph = PH_MAINTENANCE;
    } else if (p0->v.wow) {
        if (p0->eng.any_starting) {
            ph = PH_ENGINE_START;
        } else if (p0->eng.any_running) {
            ph = (p0->v.nr >= MOD_NR_RUN) ? PH_GROUND_RUN : PH_GROUND_IDLE;
        } else {
            ph = (p0->v.nr > MOD_NR_STOPPED) ? PH_SHUTDOWN : PH_GROUND_OFF;
        }
    } else if (p0->eng.all_out || p0->pl.lost) {
        ph = PH_AUTOROTATION;
    } else if (ground_phase(ph) || ((ph == PH_TAKEOFF) && n->agl_ok && (n->agl < MOD_LOW_HEIGHT))) {
        ph = PH_TAKEOFF;
    } else if (p0->fwd_mode) {
        ph = PH_FORWARD_FLIGHT;
    } else if (n->agl_ok && (n->agl < MOD_LOW_HEIGHT) && (n->hdot < MOD_LAND_SINK)) {
        ph = PH_LANDING;
    } else {
        ph = PH_HOVER;
    }
    return ph;
}

/**
 * @brief Select the control law.
 *
 * @llr LLR-FCS-MOD-006 The law shall be DIRECT when the pilot selects direct law or the body
 *      rates are invalid; otherwise DEGRADED when the attitude is invalid; otherwise NORMAL.
 * @llr LLR-FCS-MOD-007 A reversion from NORMAL shall be latched until an FCC reset finds the
 *      conditions for NORMAL restored; a pilot direct-law selection shall not latch.
 * @trace HLR-FCS-032
 */
static void select_law(fcs_p0_t *p0, azos_bool reset)
{
    fcs_law_t sensed = LAW_NORMAL;
    if (!p0->nav.rate_ok) {
        sensed = LAW_DIRECT;
    } else if (!p0->nav.att_ok) {
        sensed = LAW_DEGRADED;
    } else {
        /* NORMAL available */
    }
    if (reset || (sensed > p0->law)) {
        p0->law = sensed;
    }
    p0->guid.law = p0->v.direct_sw ? LAW_DIRECT : p0->law;
}

/**
 * @brief Disengage autopilot modes and annunciate it.
 *
 * @llr LLR-FCS-MOD-008 Removing engaged autopilot modes because of a pilot input or a lost
 *      condition shall start the AP DISCONNECT annunciation for 2 s.
 * @trace HLR-FCS-037
 */
static void ap_drop(fcs_p0_t *p0, azos_u16 modes)
{
    if ((p0->ap & modes) != 0u) {
        p0->ap = (azos_u16)(p0->ap & (azos_u16)~modes);
        p0->ap_disc_timer = MOD_AP_DISC_FRAMES;
    }
}

/**
 * @brief Handle autopilot buttons, pilot overrides and mode availability.
 *
 * @llr LLR-FCS-MOD-009 AP OFF shall clear all autopilot modes. ALT shall toggle altitude
 *      select; HDG heading select; SPD speed select; NAV waypoint navigation (with HDG and SPD
 *      cleared); HOVER hover hold at the present position; AUTO T/O automatic take-off; AUTO
 *      LAND automatic landing.
 * @llr LLR-FCS-MOD-010 A button shall engage its mode only when the mode is available: ALT
 *      needs a valid altitude; HDG, SPD, NAV and HOVER need NORMAL law and valid velocity and
 *      flight; AUTO T/O needs GROUND_RUN; AUTO LAND needs flight below 5 m/s ground speed.
 * @llr LLR-FCS-MOD-011 Moving the collective lever out of the detent shall disengage ALT, AUTO
 *      T/O and AUTO LAND; moving the cyclic out of its dead band longitudinally shall disengage
 *      SPD, NAV, HOVER, AUTO T/O and AUTO LAND; laterally or with the pedals, HDG, NAV and
 *      HOVER (detent and dead bands with the hysteresis of LLR-FCS-CND-020).
 * @llr LLR-FCS-MOD-012 All autopilot modes shall disengage when the law is not NORMAL, and
 *      AUTO LAND shall end at touchdown.
 * @llr LLR-FCS-MOD-201 The FMS button shall drop the FMS mode when it is engaged; otherwise,
 *      when the flight management reports the mode available and the law is NORMAL with valid
 *      velocity and attitude, it shall engage FMS with AUTO T/O and HOVER on the ground and FMS
 *      alone in flight (every other mode dropped), with position hold released. The ALT, HDG,
 *      SPD, NAV, HOVER and AUTO LAND buttons shall drop the FMS mode.
 * @llr LLR-FCS-MOD-202 The pilot overrides of LLR-FCS-MOD-011 (collective out of the detent,
 *      cyclic out of its dead band in either axis, pedals) shall also disengage the FMS mode.
 * @llr LLR-FCS-MOD-243 With the tail rotor drive failure latched in flight, the HOVER and AUTO
 *      LAND buttons shall not engage their modes (AUTO LAND then requests the autorotative
 *      landing, LLR-FCS-TRF-006); with the failure latched on the ground, the AUTO T/O button
 *      shall not engage its mode.
 * @llr LLR-FCS-MOD-203 The modes process shall report why the FMS mode is not engaged after the
 *      crew tried: an FMS button refused gives the first missing condition (no route available,
 *      law not NORMAL, no valid velocity or attitude); the FMS mode dropped by the law or a pilot
 *      override, in the same frame as its engagement or later, gives its cause (law, collective
 *      out of the detent, cyclic out of its dead band, pedals, in that order); an engagement, or a
 *      disengagement by the FMS, AP OFF or another mode button, clears the reason.
 * @llr LLR-FCS-MOD-353 While the height above ground is declared invalid (LLR-FCS-NAV-351) the
 *      AUTO LAND button shall not engage AUTO LAND, and an engaged AUTO LAND shall be dropped
 *      (LLR-FCS-MOD-008), HOVER staying engaged.
 * @trace HLR-FCS-037, HLR-FCS-038, HLR-FCS-101, HLR-FCS-123, HLR-FCS-216, HLR-FCS-235, HLR-FCS-353
 */
static void autopilot(fcs_p0_t *p0)
{
    const fcs_nav_t *n = &p0->nav;
    azos_u32 b = p0->v.buttons;
    azos_bool airborne = !p0->v.wow;
    azos_bool lat_ok = (p0->guid.law == LAW_NORMAL) && n->vel_ok && n->att_ok;
    azos_bool hov_ok = !(p0->tail.fail && airborne); /* hover modes need the tail rotor */
    azos_bool fms_on;

    if ((b & HAL_BTN_AP_OFF) != 0u) {
        p0->ap = 0u;
    }
    if (((b & HAL_BTN_AP_ALT) != 0u) && n->alt_ok) {
        p0->ap = (azos_u16)(p0->ap ^ AP_ALT);
    }
    if (((b & HAL_BTN_AP_HDG) != 0u) && lat_ok && airborne) {
        p0->ap = (azos_u16)((p0->ap ^ AP_HDG) & (azos_u16)~AP_NAV);
    }
    if (((b & HAL_BTN_AP_SPD) != 0u) && lat_ok && airborne) {
        p0->ap = (azos_u16)((p0->ap ^ AP_SPD) & (azos_u16)~AP_NAV);
    }
    if (((b & HAL_BTN_AP_NAV) != 0u) && lat_ok && airborne) {
        p0->ap = (azos_u16)((p0->ap ^ AP_NAV) & (azos_u16)~(AP_HDG | AP_SPD | AP_HOVER));
    }
    if (((b & HAL_BTN_HOVER) != 0u) && lat_ok && airborne && hov_ok) {
        p0->ap = (azos_u16)((p0->ap | AP_HOVER) & (azos_u16)~(AP_NAV | AP_SPD));
        p0->pos_hold = false;
    }
    if (((b & HAL_BTN_AUTO_TO) != 0u) && lat_ok && (p0->phase == PH_GROUND_RUN) && !p0->tail.fail) {
        p0->ap = (azos_u16)(AP_AUTO_TO | AP_HOVER);
        p0->pos_hold = false;
    }
    if (((b & HAL_BTN_AUTO_LAND) != 0u) && lat_ok && airborne && hov_ok && !n->hgt_inv &&
        (n->gs < MOD_AUTOLAND_GS_MAX)) {
        p0->ap = (azos_u16)((p0->ap | AP_AUTO_LAND | AP_HOVER) & (azos_u16)~(AP_ALT | AP_NAV | AP_SPD));
    }
    if ((b & (HAL_BTN_AP_ALT | HAL_BTN_AP_HDG | HAL_BTN_AP_SPD | HAL_BTN_AP_NAV | HAL_BTN_HOVER |
              HAL_BTN_AUTO_LAND | HAL_BTN_AP_OFF)) != 0u) {
        p0->ap = (azos_u16)(p0->ap & (azos_u16)~AP_FMS);
        p0->fms_why = (azos_u8)FMS_WHY_NONE; /* the crew's own choice */
    }
    if ((b & HAL_BTN_FMS) != 0u) {
        if ((p0->ap & AP_FMS) != 0u) {
            p0->ap = (azos_u16)(p0->ap & (azos_u16)~AP_FMS);
            p0->fms_why = (azos_u8)FMS_WHY_NONE;
        } else if (p0->fms.avail && lat_ok) {
            p0->ap = airborne ? (azos_u16)AP_FMS : (azos_u16)(AP_FMS | AP_AUTO_TO | AP_HOVER);
            p0->pos_hold = false;
            p0->fms_why = (azos_u8)FMS_WHY_NONE;
        } else if (!p0->fms.avail) {
            p0->fms_why = (azos_u8)FMS_WHY_ROUTE;
        } else if (p0->guid.law != LAW_NORMAL) {
            p0->fms_why = (azos_u8)FMS_WHY_LAW;
        } else {
            p0->fms_why = (azos_u8)FMS_WHY_NAV;
        }
    }
    fms_on = (p0->ap & AP_FMS) != 0u;

    if (p0->cond.coll_out) {
        ap_drop(p0, (azos_u16)(AP_ALT | AP_AUTO_TO | AP_AUTO_LAND | AP_FMS));
    }
    if (p0->cond.lon_out) {
        ap_drop(p0, (azos_u16)(AP_SPD | AP_NAV | AP_HOVER | AP_AUTO_TO | AP_AUTO_LAND | AP_FMS));
    }
    if (p0->cond.lat_out || p0->cond.ped_out) {
        ap_drop(p0, (azos_u16)(AP_HDG | AP_NAV | AP_HOVER | AP_FMS));
    }
    if (p0->guid.law != LAW_NORMAL) {
        ap_drop(p0, AZOS_U16_MAX); /* every mode */
    }
    if (n->hgt_inv) {
        ap_drop(p0, (azos_u16)AP_AUTO_LAND); /* HOVER stays: the altitude is held */
    }
    if (fms_on && ((p0->ap & AP_FMS) == 0u)) {
        if (p0->guid.law != LAW_NORMAL) {
            p0->fms_why = (azos_u8)FMS_WHY_LAW;
        } else if (p0->cond.coll_out) {
            p0->fms_why = (azos_u8)FMS_WHY_COLL;
        } else if (p0->cond.lon_out || p0->cond.lat_out) {
            p0->fms_why = (azos_u8)FMS_WHY_CYCLIC;
        } else {
            p0->fms_why = (azos_u8)FMS_WHY_PEDALS;
        }
    }
    if (((p0->ap & AP_AUTO_LAND) != 0u) && p0->v.wow) {
        p0->ap = 0u;
    }
    if (p0->ap_disc_timer > 0u) {
        p0->ap_disc_timer--;
    }
}

/**
 * @brief Forward-flight mode from the airspeed, with a ground-speed floor and a fall-back.
 *
 * @llr LLR-FCS-MOD-240 On the ground or without valid velocity the forward-flight mode shall be
 *      off. Otherwise it shall be entered when the law-selection speed is above MOD_FWD_ENTER
 *      and the ground speed along the heading above MOD_FWD_GS_ENTER, and left when that speed is
 *      below MOD_FWD_EXIT or that ground speed below MOD_FWD_GS_EXIT. With air data valid and the
 *      airspeed not declared unreliable, the law-selection speed shall be the voted calibrated
 *      airspeed.
 * @llr LLR-FCS-MOD-241 Without usable air data (invalid, or the airspeed declared unreliable) the
 *      law-selection speed shall be the navigation airspeed (LLR-FCS-NAV-006: the ground velocity
 *      along the heading less the estimated wind) when a wind estimate is held, else the ground
 *      speed along the heading, and while airborne the detection NF_LAW_GS shall be reported.
 * @trace HLR-FCS-034, HLR-FCS-240, HLR-FCS-241
 */
static void forward_mode(fcs_p0_t *p0)
{
    const fcs_nav_t *n = &p0->nav;
    azos_bool air = p0->v.ok[SG_AIR] && !n->ias_unrel;
    azos_f32 v = n->vx;
    if (air) {
        v = p0->v.air.ias;
    } else if (p0->navf.wind_init) {
        v = n->ias;
    } else {
        /* no air data and no wind estimate: the ground speed along the heading */
    }
    if (p0->v.wow || !n->vel_ok) {
        p0->fwd_mode = false;
    } else if (!p0->fwd_mode && (v > MOD_FWD_ENTER) && (n->vx > MOD_FWD_GS_ENTER)) {
        p0->fwd_mode = true;
    } else if (p0->fwd_mode && ((v < MOD_FWD_EXIT) || (n->vx < MOD_FWD_GS_EXIT))) {
        p0->fwd_mode = false;
    } else {
        /* unchanged */
    }
    if (!air && !p0->v.wow) {
        p0->navf.faults |= NF_LAW_GS;
    }
}

/**
 * @brief Mode logic process (160 Hz, every minor frame).
 *
 * @llr LLR-FCS-MOD-013 The modes process shall select the law, update the forward-flight mode
 *      (LLR-FCS-MOD-240, 241), require the stick to be re-centred after leaving it and release
 *      the heading and position holds on every change of it, and then update the autopilot
 *      modes and the flight phase.
 * @llr LLR-FCS-MOD-014 An FCC reset seen by P0 shall be passed to the law selection.
 * @llr LLR-FCS-MOD-242 After the autopilot modes, the modes process shall run the tail rotor
 *      drive failure monitor, vote and response (LLR-FCS-TRF-005 to 009), then the power loss
 *      monitor (LLR-FCS-MOD-250), before the flight phase.
 * @trace HLR-FCS-031, HLR-FCS-032, HLR-FCS-034, HLR-FCS-231, HLR-FCS-247
 */
void fcs_proc_modes(void *arg)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_p0_t *p0 = &l->p0;
    azos_bool reset = (p0->v.buttons & HAL_BTN_FCC_RESET) != 0u;
    azos_bool was_fwd = p0->fwd_mode;

    select_law(p0, reset);
    forward_mode(p0);
    if (was_fwd && !p0->fwd_mode) {
        p0->stick_recentre = true;
    }
    if (p0->fwd_mode != was_fwd) {
        p0->hdg_hold = false;
        p0->pos_hold = false;
    }
    autopilot(p0);
    fcs_tail_step(l);
    power_loss(p0);
    p0->phase = next_phase(p0);
}
