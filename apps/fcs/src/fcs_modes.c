/**
 * @file fcs_modes.c
 * @brief Flight phase, control-law selection and autopilot mode logic.
 */
#include <math.h>

#include "fcs_internal.h"
#include "fcs_util.h"

/** Stick dead band (fraction of travel). */
#define STICK_DB 0.05f
/** Half-width of the collective hold detent around 0.5. */
#define DETENT 0.05f
/** Forward-flight mode entry and exit ground speeds, m/s. */
#define FWD_ENTER 15.0f
#define FWD_EXIT 10.0f
/** Height that ends take-off and starts landing, m. */
#define LOW_HEIGHT 3.0f
/** Rotor speed for ground run, %. */
#define NR_RUN 95.0f
/** Rotor speed below which the rotor counts as stopped, %. */
#define NR_STOPPED 10.0f
/** Frames shown for an autopilot disconnect. */
#define AP_DISC_FRAMES FCS_FRAMES(2000u)

/**
 * @brief Whether a phase is a ground phase.
 *
 * @llr LLR-FCS-MOD-001 The ground phases shall be POWER_UP, PBIT, GROUND_OFF, MAINTENANCE,
 *      ENGINE_START, GROUND_IDLE, GROUND_RUN, SHUTDOWN and PBIT_FAIL.
 * @trace HLR-FCS-031
 */
static bool ground_phase(fcs_phase_t ph)
{
    return (ph == PH_POWER_UP) || (ph == PH_PBIT) || (ph == PH_GROUND_OFF) ||
           (ph == PH_MAINTENANCE) || (ph == PH_ENGINE_START) || (ph == PH_GROUND_IDLE) ||
           (ph == PH_GROUND_RUN) || (ph == PH_SHUTDOWN) || (ph == PH_PBIT_FAIL);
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
 * @llr LLR-FCS-MOD-005 Airborne the phase shall be AUTOROTATION while no engine delivers power;
 *      TAKEOFF after leaving a ground phase until the height exceeds 3 m; otherwise
 *      FORWARD_FLIGHT in forward-flight mode, LANDING below 3 m while descending faster than
 *      0.2 m/s, and HOVER otherwise. Only a valid height above ground shall count as below
 *      3 m.
 * @trace HLR-FCS-031, HLR-FCS-134
 */
static fcs_phase_t next_phase(const fcs_p0_t *p0)
{
    const fcs_nav_t *n = &p0->nav;
    fcs_phase_t ph = p0->phase;

    if (p0->health.pbit == (uint8_t)BIT_FAIL) {
        ph = PH_PBIT_FAIL;
    } else if (p0->health.pbit != (uint8_t)BIT_PASS) {
        ph = PH_PBIT;
    } else if (p0->health.maint_active) {
        ph = PH_MAINTENANCE;
    } else if (p0->v.wow) {
        if (p0->eng.any_starting) {
            ph = PH_ENGINE_START;
        } else if (p0->eng.any_running) {
            ph = (p0->v.nr >= NR_RUN) ? PH_GROUND_RUN : PH_GROUND_IDLE;
        } else {
            ph = (p0->v.nr > NR_STOPPED) ? PH_SHUTDOWN : PH_GROUND_OFF;
        }
    } else if (p0->eng.all_out) {
        ph = PH_AUTOROTATION;
    } else if (ground_phase(ph) || ((ph == PH_TAKEOFF) && n->agl_ok && (n->agl < LOW_HEIGHT))) {
        ph = PH_TAKEOFF;
    } else if (p0->fwd_mode) {
        ph = PH_FORWARD_FLIGHT;
    } else if (n->agl_ok && (n->agl < LOW_HEIGHT) && (n->hdot < -0.2f)) {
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
static void select_law(fcs_p0_t *p0, bool reset)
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
static void ap_drop(fcs_p0_t *p0, uint16_t modes)
{
    if ((p0->ap & modes) != 0u) {
        p0->ap = (uint16_t)(p0->ap & (uint16_t)~modes);
        p0->ap_disc_timer = AP_DISC_FRAMES;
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
 *      HOVER.
 * @llr LLR-FCS-MOD-012 All autopilot modes shall disengage when the law is not NORMAL, and
 *      AUTO LAND shall end at touchdown.
 * @llr LLR-FCS-MOD-201 The FMS button shall drop the FMS mode when it is engaged; otherwise,
 *      when the flight management reports the mode available and the law is NORMAL with valid
 *      velocity and attitude, it shall engage FMS with AUTO T/O and HOVER on the ground and FMS
 *      alone in flight (every other mode dropped), with position hold released. The ALT, HDG,
 *      SPD, NAV, HOVER and AUTO LAND buttons shall drop the FMS mode.
 * @llr LLR-FCS-MOD-202 The pilot overrides of LLR-FCS-MOD-011 (collective out of the detent,
 *      cyclic out of its dead band in either axis, pedals) shall also disengage the FMS mode.
 * @trace HLR-FCS-037, HLR-FCS-038, HLR-FCS-123
 */
static void autopilot(fcs_p0_t *p0)
{
    const fcs_nav_t *n = &p0->nav;
    uint32_t b = p0->v.buttons;
    bool airborne = !p0->v.wow;
    bool lat_ok = (p0->guid.law == LAW_NORMAL) && n->vel_ok && n->att_ok;
    float lever = p0->v.inc.coll;
    float lon = p0->v.inc.lon;
    float lat = p0->v.inc.lat;
    float ped = p0->v.inc.ped;

    if ((b & HAL_BTN_AP_OFF) != 0u) {
        p0->ap = 0u;
    }
    if (((b & HAL_BTN_AP_ALT) != 0u) && n->alt_ok) {
        p0->ap = (uint16_t)(p0->ap ^ AP_ALT);
    }
    if (((b & HAL_BTN_AP_HDG) != 0u) && lat_ok && airborne) {
        p0->ap = (uint16_t)((p0->ap ^ AP_HDG) & (uint16_t)~AP_NAV);
    }
    if (((b & HAL_BTN_AP_SPD) != 0u) && lat_ok && airborne) {
        p0->ap = (uint16_t)((p0->ap ^ AP_SPD) & (uint16_t)~AP_NAV);
    }
    if (((b & HAL_BTN_AP_NAV) != 0u) && lat_ok && airborne) {
        p0->ap = (uint16_t)((p0->ap ^ AP_NAV) & (uint16_t)~(AP_HDG | AP_SPD | AP_HOVER));
    }
    if (((b & HAL_BTN_HOVER) != 0u) && lat_ok && airborne) {
        p0->ap = (uint16_t)((p0->ap | AP_HOVER) & (uint16_t)~(AP_NAV | AP_SPD));
        p0->pos_hold = false;
    }
    if (((b & HAL_BTN_AUTO_TO) != 0u) && lat_ok && (p0->phase == PH_GROUND_RUN)) {
        p0->ap = (uint16_t)(AP_AUTO_TO | AP_HOVER);
        p0->pos_hold = false;
    }
    if (((b & HAL_BTN_AUTO_LAND) != 0u) && lat_ok && airborne && (n->gs < 5.0f)) {
        p0->ap = (uint16_t)((p0->ap | AP_AUTO_LAND | AP_HOVER) & (uint16_t)~(AP_ALT | AP_NAV | AP_SPD));
    }
    if ((b & (HAL_BTN_AP_ALT | HAL_BTN_AP_HDG | HAL_BTN_AP_SPD | HAL_BTN_AP_NAV | HAL_BTN_HOVER |
              HAL_BTN_AUTO_LAND)) != 0u) {
        p0->ap = (uint16_t)(p0->ap & (uint16_t)~AP_FMS);
    }
    if ((b & HAL_BTN_FMS) != 0u) {
        if ((p0->ap & AP_FMS) != 0u) {
            p0->ap = (uint16_t)(p0->ap & (uint16_t)~AP_FMS);
        } else if (p0->fms.avail && lat_ok) {
            p0->ap = airborne ? (uint16_t)AP_FMS : (uint16_t)(AP_FMS | AP_AUTO_TO | AP_HOVER);
            p0->pos_hold = false;
        } else {
            /* not available */
        }
    }

    if (fcs_absf(lever - 0.5f) > DETENT) {
        ap_drop(p0, (uint16_t)(AP_ALT | AP_AUTO_TO | AP_AUTO_LAND | AP_FMS));
    }
    if (fcs_absf(lon) > STICK_DB) {
        ap_drop(p0, (uint16_t)(AP_SPD | AP_NAV | AP_HOVER | AP_AUTO_TO | AP_AUTO_LAND | AP_FMS));
    }
    if ((fcs_absf(lat) > STICK_DB) || (fcs_absf(ped) > STICK_DB)) {
        ap_drop(p0, (uint16_t)(AP_HDG | AP_NAV | AP_HOVER | AP_FMS));
    }
    if (p0->guid.law != LAW_NORMAL) {
        ap_drop(p0, 0xFFFFu);
    }
    if (((p0->ap & AP_AUTO_LAND) != 0u) && p0->v.wow) {
        p0->ap = 0u;
    }
    if (p0->ap_disc_timer > 0u) {
        p0->ap_disc_timer--;
    }
}

/**
 * @brief Mode logic process (160 Hz, every minor frame).
 *
 * @llr LLR-FCS-MOD-013 The modes process shall select the law, enter forward-flight mode when
 *      airborne with forward ground speed above 15 m/s and leave it below 10 m/s or on the
 *      ground, requiring the stick to be re-centred after leaving it, and then update the
 *      autopilot modes and the flight phase.
 * @llr LLR-FCS-MOD-014 An FCC reset seen by P0 shall be passed to the law selection.
 * @trace HLR-FCS-031, HLR-FCS-032, HLR-FCS-034
 */
void fcs_proc_modes(void *arg)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_p0_t *p0 = &l->p0;
    bool reset = (p0->v.buttons & HAL_BTN_FCC_RESET) != 0u;
    bool was_fwd = p0->fwd_mode;

    select_law(p0, reset);
    if (p0->v.wow || !p0->nav.vel_ok) {
        p0->fwd_mode = false;
    } else if (!p0->fwd_mode && (p0->nav.vx > FWD_ENTER)) {
        p0->fwd_mode = true;
    } else if (p0->fwd_mode && (p0->nav.vx < FWD_EXIT)) {
        p0->fwd_mode = false;
    } else {
        /* unchanged */
    }
    if (was_fwd && !p0->fwd_mode) {
        p0->stick_recentre = true;
    }
    if (p0->fwd_mode != was_fwd) {
        p0->hdg_hold = false;
        p0->pos_hold = false;
    }
    autopilot(p0);
    p0->phase = next_phase(p0);
}
