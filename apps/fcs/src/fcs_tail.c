/**
 * @file fcs_tail.c
 * @brief Tail rotor drive failure: detection from two independent kinds of evidence, vote across
 *        the lanes, and the decisions of the automatic response (partition P0); its fault report
 *        (partition P2).
 *
 * A tail rotor drive failure removes the anti-torque thrust: the nose yaws with the rotor torque
 * (to the right for this rotor) and the tail rotor command no longer has any effect. The
 * evidence is:
 *
 * - the tail gearbox output speed against the rotor speed, monitored by P1 from the
 *   transmission sensors of this lane (fcs_drivetrain.c, DTS_TR_SPEED);
 * - the yaw response: the yaw rate stays above its command while the tail servo has moved
 *   against it.
 *
 * A lane detects the failure when both are present (the yaw response alone, with a stronger
 * condition, when the speed is not monitored). The failure is latched when two lanes detect it.
 * The response follows the published procedure for a complete loss of tail rotor thrust (FAA
 * Helicopter Flying Handbook FAA-H-8083-21B, chapter 11, antitorque system failure): with
 * airspeed, continue under reduced power with the fin, then land in autorotation; in the hover
 * or at low speed, engines to idle and land. Design: docs/design/tail-rotor-failure.md.
 */
#include <math.h>

#include "fcs_internal.h"
#include "fcs_fault_log.h"
#include "fcs_util.h"

#define AZOS_FILE_ID AZOS_FILE_FCS_TAIL

/**
 * @brief Persistence counter.
 *
 * @llr LLR-FCS-TRF-001 count shall add 1 to the counter (up to 65535) while the condition is true
 *      and clear it otherwise, and return whether it has reached the limit.
 * @trace HLR-FCS-230
 */
static azos_bool count(azos_u16 *n, azos_bool cond, azos_u32 limit)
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
 * @brief Evidence of this lane.
 *
 * @llr LLR-FCS-TRF-002 The tail servo reference shall start at the voted tail servo position and
 *      follow it with the time constant TRF_PED_TAU while the yaw rate is within TRF_YAW_ERR of
 *      its command; it shall be held otherwise.
 * @llr LLR-FCS-TRF-003 Airborne, outside DIRECT law, with valid rates and servo positions, the
 *      yaw shall count as not answering while the yaw rate exceeds the yaw-rate command of the
 *      last frame by more than TRF_YAW_ERR and the tail servo is more than TRF_PED_DELTA on the
 *      nose-left side of its reference or beyond -TRF_PED_STOP; the yaw evidence shall be that
 *      condition held for TRF_YAW_FRAMES. The strong yaw evidence shall be the same with
 *      TRF_YAW_ERR_STRONG and TRF_PED_DELTA_STRONG, held for TRF_STRONG_FRAMES.
 * @llr LLR-FCS-TRF-004 The speed evidence shall be the tail gearbox speed monitored and confirmed
 *      low by P1. This lane shall detect the failure, airborne, with the speed evidence and the
 *      yaw evidence together, or with the strong yaw evidence when the speed is not monitored.
 *      Speed evidence without yaw evidence for TRF_ONLY_FRAMES airborne shall be flagged
 *      (TLB_SPD_ONLY) and shall not be a detection.
 * @trace HLR-FCS-230
 */
static azos_u8 evidence(fcs_p0_t *p0)
{
    fcs_tail_t *t = &p0->tail;
    const fcs_nav_t *n = &p0->nav;
    azos_f32 pos = p0->v.act_pos[HAL_ACT_TAIL];
    azos_f32 r_err = n->r - p0->guid.r_cmd;
    azos_bool usable = !p0->v.wow && (p0->guid.law != LAW_DIRECT) && n->rate_ok && p0->v.ok[SG_LVDT];
    azos_bool spd = p0->eng.tr_spd_ok && p0->eng.tr_spd_low;
    azos_bool yaw;
    azos_bool strong;
    azos_f32 opp;
    azos_u8 flags = 0u;

    if (!t->ped_init) {
        t->ped_ref = pos;
        t->ped_init = p0->v.ok[SG_LVDT];
    } else if (fcs_absf(r_err) < TRF_YAW_ERR) {
        t->ped_ref += (pos - t->ped_ref) * (FCS_DT / TRF_PED_TAU);
    } else {
        /* held while the yaw is disturbed */
    }
    opp = t->ped_ref - pos; /* positive: the servo has moved to the nose-left side */
    yaw = count(&t->yaw_n,
                usable && (r_err > TRF_YAW_ERR) && ((opp > TRF_PED_DELTA) || (pos < -TRF_PED_STOP)),
                TRF_YAW_FRAMES);
    strong = count(&t->strong_n,
                   usable && (r_err > TRF_YAW_ERR_STRONG) &&
                       ((opp > TRF_PED_DELTA_STRONG) || (pos < -TRF_PED_STOP)),
                   TRF_STRONG_FRAMES);
    if (spd) {
        flags = (azos_u8)(flags | TLB_EV_SPD);
    }
    if (yaw) {
        flags = (azos_u8)(flags | TLB_EV_YAW);
    }
    if (!p0->v.wow && ((spd && yaw) || (!p0->eng.tr_spd_ok && strong))) {
        flags = (azos_u8)(flags | TLB_DET);
    }
    if (count(&t->only_n, spd && !yaw && !p0->v.wow && !t->fail, TRF_ONLY_FRAMES)) {
        flags = (azos_u8)(flags | TLB_SPD_ONLY);
    }
    return flags;
}

/**
 * @brief Airspeed band of the flight under power after the failure.
 *
 * @llr LLR-FCS-TRF-010 fcs_tail_band_speed shall return true, with the speed reference limited
 *      to TRF_V_LO..TRF_V_HI of airspeed (as a ground speed along the heading: plus the filtered
 *      tail-wind component), while the failure is latched in flight without the idle command.
 * @trace HLR-FCS-234
 */
azos_bool fcs_tail_band_speed(const fcs_p0_t *p0, azos_f32 *spd)
{
    azos_bool on = p0->tail.fail && !p0->tail.idle && !p0->v.wow;
    if (on) {
        *spd = fcs_clamp(*spd, TRF_V_LO + p0->tail_f, TRF_V_HI + p0->tail_f);
    }
    return on;
}

/**
 * @brief Tail rotor drive failure: monitor, vote and response decisions (160 Hz, from the modes
 *        process).
 *
 * @llr LLR-FCS-TRF-005 The failure shall be latched when this lane's detection and the detections
 *      in the fresh command messages of the other lanes number at least two, or when this lane
 *      detects it and no other lane's command message is fresh, or when the fresh command
 *      messages of two other lanes carry the latch. An FCC reset shall clear the latch, the idle
 *      command and the landing request when no lane detects the failure.
 * @llr LLR-FCS-TRF-006 With the failure latched in flight, the idle command shall be latched
 *      when the forward-flight mode is off or the airspeed is below TRF_V_IDLE, or when the
 *      autorotative landing is requested; the request shall be set by the AUTO LAND button, by a
 *      valid height above ground below TRF_AGL_FLOOR, and with the flight-management mode engaged
 *      in its APPROACH or LANDING phase when the distance to the landing point is within
 *      TRF_GATE_K times the ground speed times the height above ground over TRF_GATE_SINK, plus
 *      TRF_GATE_D0. The idle command shall also be latched when the fresh command messages of two
 *      other lanes carry it (a lane that restarts joins the others).
 * @llr LLR-FCS-TRF-007 With the failure latched in flight, HOVER, AUTO T/O and AUTO LAND shall be
 *      disengaged (AP DISCONNECT annunciated when one was engaged) and TLB_NO_HOVER reported;
 *      with the idle command, ALT, SPD and NAV shall be disengaged as well.
 * @llr LLR-FCS-TRF-008 While the failure is latched in forward flight with valid velocity above
 *      TRF_TRK_GS_MIN of ground speed, the ground track at the latch shall be remembered as the
 *      track reference; it shall be dropped otherwise.
 * @llr LLR-FCS-TRF-009 The flags of this lane (evidence, detection, latch, idle command, hover
 *      modes not available, speed evidence alone) shall be published for the command message,
 *      the status message and the telemetry.
 * @trace HLR-FCS-231, HLR-FCS-235, HLR-FCS-236, HLR-FCS-237
 */
void fcs_tail_step(fcs_lane_t *l)
{
    fcs_p0_t *p0 = &l->p0;
    fcs_tail_t *t = &p0->tail;
    const fcs_nav_t *n = &p0->nav;
    azos_u8 flags = evidence(p0);
    azos_u8 n_det = ((flags & TLB_DET) != 0u) ? 1u : 0u;
    azos_u8 n_fail = 0u;
    azos_u8 n_idle = 0u;
    azos_u8 n_others = 0u;
    azos_u8 j;

    for (j = 0u; j < HAL_LANES; j++) {
        if ((j != l->lane) && p0->cmd_fresh[j]) {
            n_others++;
            if ((p0->rx_cmd[j].tail & TLB_DET) != 0u) {
                n_det++;
            }
            if ((p0->rx_cmd[j].tail & TLB_FAIL) != 0u) {
                n_fail++;
            }
            if ((p0->rx_cmd[j].tail & TLB_IDLE) != 0u) {
                n_idle++;
            }
        }
    }
    if ((n_det >= TRF_VOTE_MIN) || ((n_det > 0u) && (n_others == 0u)) || (n_fail >= TRF_VOTE_MIN)) {
        t->fail = true;
    } else if (((p0->v.buttons & HAL_BTN_FCC_RESET) != 0u) && (n_det == 0u)) {
        t->fail = false;
        t->idle = false;
        t->land_req = false;
    } else {
        /* unchanged */
    }

    if (t->fail && !p0->v.wow) {
        azos_u16 off = (azos_u16)(AP_HOVER | AP_AUTO_TO | AP_AUTO_LAND);
        if ((p0->v.buttons & HAL_BTN_AUTO_LAND) != 0u) {
            t->land_req = true;
        }
        if (((p0->ap & AP_FMS) != 0u) &&
            ((p0->fms.phase == (azos_u8)FMS_APPROACH) || (p0->fms.phase == (azos_u8)FMS_LANDING)) &&
            n->agl_ok && n->vel_ok && (p0->fms.route.n > 0u)) {
            const hal_wpt_t *w = &p0->fms.route.wpt[p0->fms.route.n - 1u];
            azos_f32 dn = w->n - n->pos_n;
            azos_f32 de = w->e - n->pos_e;
            azos_f32 d = sqrtf((dn * dn) + (de * de));
            if (d < (((TRF_GATE_K * n->gs * n->agl) / TRF_GATE_SINK) + TRF_GATE_D0)) {
                t->land_req = true;
            }
        }
        if (n->agl_ok && (n->agl < TRF_AGL_FLOOR)) {
            t->land_req = true; /* never to the ground under power */
        }
        if (!p0->fwd_mode || (n->ias < TRF_V_IDLE) || t->land_req || (n_idle >= TRF_VOTE_MIN)) {
            t->idle = true; /* latched: the engines stay at idle to the ground */
        }
        if (t->idle) {
            off = (azos_u16)(off | AP_ALT | AP_SPD | AP_NAV);
        }
        if ((p0->ap & off) != 0u) {
            p0->ap = (azos_u16)(p0->ap & (azos_u16)~off);
            p0->ap_disc_timer = TRF_AP_DISC_FRAMES;
        }
        p0->pos_hold = false;
        flags = (azos_u8)(flags | TLB_NO_HOVER);
        if (p0->fwd_mode && n->vel_ok && (n->gs > TRF_TRK_GS_MIN)) {
            if (!t->trk_hold) {
                t->trk_ref = fcs_wrap_2pi(atan2f(n->ve, n->vn));
                t->trk_hold = true;
            }
        } else {
            t->trk_hold = false;
        }
    } else {
        t->trk_hold = false;
    }
    if (t->fail) {
        flags = (azos_u8)(flags | TLB_FAIL);
    }
    if (t->idle) {
        flags = (azos_u8)(flags | TLB_IDLE);
    }
    t->flags = flags;
}

/**
 * @brief Report the tail rotor drive detections as faults (partition P2).
 *
 * @llr LLR-FCS-TRF-011 CBIT shall report, from the flags of the FCS status: FLT_TR_DRIVE_FAIL while
 *      the failure is latched, FLT_TR_AUTOROT while the engines are commanded to idle,
 *      FLT_TR_NO_HOVER while the hover modes are not available, and FLT_TR_SPD_UNCONFIRMED while
 *      the speed evidence stands alone; each with detail 0.
 * @trace HLR-FCS-232, HLR-FCS-235
 */
void fcs_tail_cbit(fcs_p2_t *p2, const msg_fcs_status_t *s)
{
    FCS_FAULT_IF(p2, FLT_TR_DRIVE_FAIL, 0u, (s->tail & TLB_FAIL) != 0u);
    FCS_FAULT_IF(p2, FLT_TR_AUTOROT, 0u, (s->tail & TLB_IDLE) != 0u);
    FCS_FAULT_IF(p2, FLT_TR_NO_HOVER, 0u, (s->tail & TLB_NO_HOVER) != 0u);
    FCS_FAULT_IF(p2, FLT_TR_SPD_UNCONFIRMED, 0u, (s->tail & TLB_SPD_ONLY) != 0u);
}
