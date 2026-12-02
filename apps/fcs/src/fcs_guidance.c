/**
 * @file fcs_guidance.c
 * @brief Outer loops: translational-rate command, speed hold, heading, height and protections.
 */
#include <math.h>

#include "fcs_claw_params.h"
#include "fcs_envelope_params.h"
#include "fcs_geo.h"
#include "fcs_guid_params.h"
#include "fcs_internal.h"
#include "fcs_util.h"
#include "fcs_util_params.h"
#include "fcs_vote_params.h"

/* Guidance parameters: fcs_guid_params.h (params/fcs_guid.ini, docs/design/control-law-design.md
 * section 5). */
#define DETENT FCS_LEVER_DETENT /**< Collective detent half-width. */
#define LEVER_UP (FCS_LEVER_DETENT_POS + DETENT)   /**< Top of the collective detent. */
#define LEVER_DOWN (FCS_LEVER_DETENT_POS - DETENT) /**< Bottom of the collective detent. */
#define THETA_LIM_TRC FCS_ENV_THETA_LIM_TRC /**< Pitch limit at low speed. */
#define THETA_LIM_FWD FCS_ENV_THETA_LIM_FWD /**< Pitch limit in forward flight. */
#define PHI_LIM_TRC FCS_ENV_PHI_LIM_TRC     /**< Bank limit at low speed. */
#define PHI_LIM_FWD FCS_ENV_PHI_LIM_FWD     /**< Bank limit in forward flight. */
#define CLIMB_MAX FCS_LEVER_CLIMB_MAX /**< Full-lever climb rate, m/s. */
#define DESC_MAX FCS_LEVER_DESC_MAX   /**< Full-down-lever descent rate, m/s. */

/**
 * @brief Collective lever to vertical-speed command.
 *
 * @llr LLR-FCS-GUI-001 Lever positions within DETENT of FCS_LEVER_DETENT_POS shall command 0 m/s;
 *      above, the command shall rise linearly to CLIMB_MAX at 1; below, it shall fall linearly to
 *      -DESC_MAX at 0.
 * @trace HLR-FCS-030, HLR-FCS-036
 */
static azos_f32 lever_to_hdot(azos_f32 lever)
{
    azos_f32 h = 0.0f;
    if (lever > LEVER_UP) {
        h = ((lever - LEVER_UP) / (1.0f - LEVER_UP)) * CLIMB_MAX;
    } else if (lever < LEVER_DOWN) {
        h = ((lever - LEVER_DOWN) / LEVER_DOWN) * DESC_MAX;
    } else {
        /* detent */
    }
    return h;
}

/**
 * @brief Rotate a north-east vector into the heading frame.
 *
 * @llr LLR-FCS-GUI-002 to_heading shall return x = n cos(psi) + e sin(psi) and
 *      y = -n sin(psi) + e cos(psi).
 * @trace HLR-FCS-033
 */
static void to_heading(azos_f32 n, azos_f32 e, azos_f32 psi, azos_f32 *x, azos_f32 *y)
{
    azos_f32 c = cosf(psi);
    azos_f32 s = sinf(psi);
    *x = (n * c) + (e * s);
    *y = (-n * s) + (e * c);
}

/**
 * @brief Velocity loop: velocity command to attitude command.
 *
 * @llr LLR-FCS-GUI-003 The velocity loop shall move each velocity command toward its target with
 *      the commanded acceleration (target - command) / GUI_VEL_TAU limited to +-GUI_VEL_ACC_LIM,
 *      integrate GUI_KIV times the velocity error (limited to GUI_VINT_MAX), and command
 *      pitch = -(GUI_KV ex + integral + commanded acceleration) / g and
 *      bank = (GUI_KV ey + integral + commanded acceleration) / g, each limited.
 * @trace HLR-FCS-033, HLR-FCS-040
 */
static void velocity_loop(fcs_p0_t *p0, azos_f32 vx_tgt, azos_f32 vy_tgt, azos_f32 theta_lim,
                          azos_f32 phi_lim)
{
    fcs_guid_t *g = &p0->guid;
    const fcs_nav_t *n = &p0->nav;
    azos_f32 ax_c =
        fcs_clamp((vx_tgt - g->vx_cmd) / GUI_VEL_TAU, -GUI_VEL_ACC_LIM, GUI_VEL_ACC_LIM);
    azos_f32 ay_c =
        fcs_clamp((vy_tgt - g->vy_cmd) / GUI_VEL_TAU, -GUI_VEL_ACC_LIM, GUI_VEL_ACC_LIM);
    azos_f32 ex;
    azos_f32 ey;
    g->vx_cmd += ax_c * FCS_DT;
    g->vy_cmd += ay_c * FCS_DT;
    ex = g->vx_cmd - n->vx;
    ey = g->vy_cmd - n->vy;
    p0->vx_int = fcs_clamp(p0->vx_int + (GUI_KIV * ex * FCS_DT), -GUI_VINT_MAX, GUI_VINT_MAX);
    p0->vy_int = fcs_clamp(p0->vy_int + (GUI_KIV * ey * FCS_DT), -GUI_VINT_MAX, GUI_VINT_MAX);
    g->theta_cmd = fcs_clamp(-((GUI_KV * ex) + p0->vx_int + ax_c) / FCS_G, -theta_lim, theta_lim);
    g->phi_cmd = fcs_clamp(((GUI_KV * ey) + p0->vy_int + ay_c) / FCS_G, -phi_lim, phi_lim);
}

/**
 * @brief Distance and bearing to the waypoint.
 *
 * @llr LLR-FCS-GUI-004 waypoint shall give the horizontal distance and the true bearing in
 *      [0, 2 pi) from the present position to the selected waypoint (fcs_geo_delta: along the
 *      great circle, whatever the distance).
 * @trace HLR-FCS-037, HLR-FCS-250
 */
static azos_f32 waypoint(const fcs_p0_t *p0, azos_f32 *bearing)
{
    azos_f32 dn;
    azos_f32 de;
    fcs_geo_delta(p0->nav.pos, p0->v.wp, &dn, &de);
    *bearing = fcs_wrap_2pi(atan2f(de, dn));
    return sqrtf((dn * dn) + (de * de));
}

/**
 * @brief Whether the flight management gives the lateral and speed commands.
 *
 * @llr LLR-FCS-GUI-201 The flight-management lateral and speed commands shall be used while the
 *      FMS mode is engaged and the flight management marks them valid; its vertical-speed
 *      command likewise.
 * @trace HLR-FCS-123
 */
static azos_bool fms_lat(const fcs_p0_t *p0)
{
    return ((p0->ap & AP_FMS) != 0u) && p0->fms.cmd.lat;
}

/**
 * @brief Whether the flight management gives the vertical-speed command.
 *
 * @llr LLR-FCS-GUI-202 fms_vert shall return true while the FMS mode is engaged and the
 *      flight management marks its vertical-speed command valid.
 * @trace HLR-FCS-123
 */
static azos_bool fms_vert(const fcs_p0_t *p0)
{
    return ((p0->ap & AP_FMS) != 0u) && p0->fms.cmd.vert;
}

/**
 * @brief Extension of the low-speed forward speed range in a tail wind.
 *
 * @llr LLR-FCS-GUI-240 With air data valid, the airspeed not declared unreliable and valid
 *      velocity, the tail-wind component shall be the ground speed along the heading less the
 *      voted calibrated airspeed, filtered with the time constant GUI_TRC_TAIL_TAU; otherwise it
 *      shall be 0. The extension shall be GUI_TRC_TAIL_GAIN times the component above
 *      GUI_TRC_TAIL_DEAD, at least 0 and at most the component and GUI_TRC_TAIL_MAX.
 * @trace HLR-FCS-242
 */
static azos_f32 tail_extension(fcs_p0_t *p0)
{
    const fcs_nav_t *n = &p0->nav;
    azos_f32 raw = 0.0f;
    azos_f32 hi;
    if (p0->v.ok[SG_AIR] && !n->ias_unrel && n->vel_ok) {
        raw = n->vx - p0->v.air.ias;
    }
    p0->tail_f += (raw - p0->tail_f) * (FCS_DT / GUI_TRC_TAIL_TAU);
    hi = fcs_clamp(p0->tail_f, 0.0f, GUI_TRC_TAIL_MAX);
    return fcs_clamp(GUI_TRC_TAIL_GAIN * (p0->tail_f - GUI_TRC_TAIL_DEAD), 0.0f, hi);
}

/**
 * @brief Pitch and roll at low speed: translational-rate command and hover hold.
 *
 * @llr LLR-FCS-GUI-005 At low speed with valid velocity, the cyclic (after the dead band) shall
 *      command forward and lateral ground speed up to GUI_TRC_VX_MAX and GUI_TRC_VY_MAX; after
 *      leaving forward flight the stick shall command nothing until re-centred. Forward cyclic
 *      shall command up to GUI_TRC_VX_MAX plus the tail-wind extension (LLR-FCS-GUI-240).
 * @llr LLR-FCS-GUI-006 With the cyclic centred: NAV shall command a speed toward the waypoint of
 *      min(selected speed, GUI_K_NAV x distance) and change to HOVER within GUI_WP_CAPTURE;
 *      position hold shall command GUI_KPOS times the position error (limited to GUI_POS_VMAX); and
 *      position hold shall engage at the present position when the ground speed falls below
 *      GUI_PHOLD_GS (GUI_PHOLD_GS_HOVER with HOVER).
 * @llr LLR-FCS-GUI-021 With the cyclic centred and HOVER engaged before position hold, the velocity
 *      target shall be the velocity command shortened along its direction by
 *      GUI_AH_DECEL x GUI_VEL_TAU (0 when shorter), so that the command slows at GUI_AH_DECEL along
 *      the ground track.
 * @llr LLR-FCS-GUI-007 Without valid velocity, the cyclic shall command pitch (GUI_ACAH_PITCH_DEG
 *      full aft, nose up) and bank (GUI_ACAH_BANK_DEG full) directly (attitude command, attitude
 *      hold).
 * @llr LLR-FCS-GUI-250 The position-hold reference shall be a WGS-84 position: the navigation
 *      position when the hold engages, the selected waypoint when NAV captures it; the position
 *      error shall be the north and east distance from the estimated position to it
 *      (fcs_nav_delta).
 * @llr LLR-FCS-GUI-203 With the cyclic centred and the FMS commands in use, the velocity target
 *      shall be the FMS ground-velocity command in the heading frame, with position hold
 *      released.
 * @trace HLR-FCS-033, HLR-FCS-037, HLR-FCS-048, HLR-FCS-125, HLR-FCS-242, HLR-FCS-250
 */
static void low_speed(fcs_p0_t *p0, azos_f32 lon, azos_f32 lat, azos_f32 ext)
{
    fcs_guid_t *g = &p0->guid;
    const fcs_nav_t *n = &p0->nav;
    azos_f32 vx_tgt;
    azos_f32 vy_tgt;

    if (!n->vel_ok) {
        g->pitch_mode = AX_ACAH;
        g->roll_mode = AX_ACAH;
        g->theta_cmd = -lon * GUI_ACAH_PITCH_DEG * FCS_D2R;
        g->phi_cmd = lat * GUI_ACAH_BANK_DEG * FCS_D2R;
        g->vx_cmd = n->vx;
        g->vy_cmd = n->vy;
        p0->pos_hold = false;
    } else {
        if (p0->stick_recentre) {
            if ((lon == 0.0f) && (lat == 0.0f)) {
                p0->stick_recentre = false;
            }
            lon = 0.0f;
            lat = 0.0f;
        }
        vx_tgt = lon * ((lon > 0.0f) ? (GUI_TRC_VX_MAX + ext) : GUI_TRC_VX_MAX);
        vy_tgt = lat * GUI_TRC_VY_MAX;
        if ((lon == 0.0f) && (lat == 0.0f)) {
            if (fms_lat(p0)) {
                to_heading(p0->fms.cmd.vn_cmd, p0->fms.cmd.ve_cmd, n->psi, &vx_tgt, &vy_tgt);
                p0->pos_hold = false;
            } else if ((p0->ap & AP_NAV) != 0u) {
                azos_f32 brg;
                azos_f32 dist = waypoint(p0, &brg);
                azos_f32 spd = fcs_clamp(GUI_K_NAV * dist, 0.0f, p0->v.sel[SEL_SPD]);
                if (dist > GUI_NAV_DIST_MIN) {
                    to_heading(cosf(brg) * spd, sinf(brg) * spd, n->psi, &vx_tgt, &vy_tgt);
                }
                if (dist < GUI_WP_CAPTURE) {
                    p0->ap = (azos_u16)((p0->ap & (azos_u16)~AP_NAV) | AP_HOVER);
                    p0->pos_hold = true;
                    p0->pos_ref = p0->v.wp;
                }
            } else if (p0->pos_hold) {
                azos_f32 ex;
                azos_f32 ey;
                azos_f32 dn;
                azos_f32 de;
                fcs_nav_delta(p0, p0->pos_ref, &dn, &de);
                to_heading(dn, de, n->psi, &ex, &ey);
                vx_tgt = fcs_clamp(GUI_KPOS * ex, -GUI_POS_VMAX, GUI_POS_VMAX);
                vy_tgt = fcs_clamp(GUI_KPOS * ey, -GUI_POS_VMAX, GUI_POS_VMAX);
            } else if ((n->gs < GUI_PHOLD_GS) ||
                       (((p0->ap & AP_HOVER) != 0u) && (n->gs < GUI_PHOLD_GS_HOVER))) {
                p0->pos_hold = true;
                p0->pos_ref = n->pos;
            } else if ((p0->ap & AP_HOVER) != 0u) {
                azos_f32 vc = sqrtf((g->vx_cmd * g->vx_cmd) + (g->vy_cmd * g->vy_cmd));
                azos_f32 k = (vc > (GUI_AH_DECEL * GUI_VEL_TAU))
                                 ? (1.0f - ((GUI_AH_DECEL * GUI_VEL_TAU) / vc))
                                 : 0.0f;
                vx_tgt = g->vx_cmd * k;
                vy_tgt = g->vy_cmd * k;
            } else {
                /* decelerating to hover */
            }
        } else {
            p0->pos_hold = false;
        }
        g->pitch_mode = AX_TRC;
        g->roll_mode = AX_TRC;
        velocity_loop(p0, vx_tgt, vy_tgt, THETA_LIM_TRC, PHI_LIM_TRC);
    }
}

/**
 * @brief Pitch and roll in forward flight: speed hold, bank and heading hold.
 *
 * @llr LLR-FCS-GUI-008 On entering forward flight the speed reference shall start at the present
 *      forward speed. HOVER shall move it toward 0 at GUI_AH_DECEL, SPD toward the selected speed
 *      and NAV toward min(selected speed, sqrt(GUI_NAV_2DECEL x (distance - GUI_NAV_STOP_DIST))) at
 *      GUI_SPD_ACC_AP; otherwise the longitudinal stick shall change it at GUI_SPD_ACC_STICK per
 *      unit deflection. It shall stay within 0 to GUI_SPD_MAX and drive the velocity loop (pitch
 *      limited to 25 deg); with HOVER the velocity target shall be the speed reference less
 *      GUI_AH_DECEL x GUI_VEL_TAU (not below 0), so that the deceleration is commanded directly and
 *      not through the integrator.
 * @llr LLR-FCS-GUI-009 The lateral stick shall command bank up to 35 deg and cancel heading hold.
 *      With the stick centred, heading hold shall engage at the present heading once the bank is
 *      below GUI_HDG_CAPTURE_BANK, and shall command bank = GUI_K_PSI_PHI x heading error plus the
 *      bank trim, limited to GUI_PHI_HDG_LIM; HDG shall set the heading reference to the selected
 *      heading, and NAV to the waypoint bearing less the drift angle (ground track minus heading,
 *      with valid velocity and the ground speed above GUI_BETA_V_MIN; the bearing otherwise), so
 *      that the ground track is held on the bearing.
 * @llr LLR-FCS-GUI-208 While forward-flight heading hold is engaged and the heading error is
 *      within GUI_PSI_I_BAND, the bank trim shall integrate GUI_K_PSI_I x heading error, limited
 *      to +/-GUI_PHI_TRIM_MAX; it shall be kept otherwise.
 * @llr LLR-FCS-GUI-204 With the FMS commands in use, the speed reference shall move toward the
 *      FMS speed target at GUI_SPD_ACC_AP and the bank command shall be the FMS bank command, with
 *      heading hold released and the heading reference at the present heading.
 * @trace HLR-FCS-034, HLR-FCS-035, HLR-FCS-037, HLR-FCS-048, HLR-FCS-125, HLR-FCS-127, HLR-FCS-135,
 *        HLR-FCS-244
 */
static void forward(fcs_p0_t *p0, azos_f32 lon, azos_f32 lat)
{
    fcs_guid_t *g = &p0->guid;
    const fcs_nav_t *n = &p0->nav;
    azos_f32 brg = 0.0f;
    azos_f32 dist = waypoint(p0, &brg);
    azos_f32 phi_keep;
    azos_f32 vx_tgt;

    if (!p0->guid_fwd_prev) {
        p0->spd_ref = n->vx;
    }
    if (fms_lat(p0)) {
        p0->spd_ref = fcs_rate_limit(p0->fms.cmd.spd_cmd, p0->spd_ref, GUI_SPD_ACC_AP * FCS_DT);
    } else if ((p0->ap & AP_HOVER) != 0u) {
        p0->spd_ref = fcs_rate_limit(0.0f, p0->spd_ref, GUI_AH_DECEL * FCS_DT);
    } else if ((p0->ap & AP_SPD) != 0u) {
        p0->spd_ref =
            fcs_rate_limit(p0->v.sel[SEL_SPD], p0->spd_ref, GUI_SPD_ACC_AP * FCS_DT);
    } else if ((p0->ap & AP_NAV) != 0u) {
        azos_f32 tgt =
            fcs_clamp(sqrtf(GUI_NAV_2DECEL * fcs_clamp(dist - GUI_NAV_STOP_DIST, 0.0f, GUI_NAV_DIST_MAX)),
                      0.0f, p0->v.sel[SEL_SPD]);
        p0->spd_ref = fcs_rate_limit(tgt, p0->spd_ref, GUI_SPD_ACC_AP * FCS_DT);
    } else {
        p0->spd_ref += lon * GUI_SPD_ACC_STICK * FCS_DT;
    }
    p0->spd_ref = fcs_clamp(p0->spd_ref, 0.0f, GUI_SPD_MAX);
    vx_tgt = p0->spd_ref;
    if (((p0->ap & AP_HOVER) != 0u) && !fms_lat(p0)) {
        vx_tgt = fcs_clamp(p0->spd_ref - (GUI_AH_DECEL * GUI_VEL_TAU), 0.0f, GUI_SPD_MAX);
    }
    g->vy_cmd = 0.0f;
    p0->vy_int *= GUI_VY_INT_DECAY;
    phi_keep = g->phi_cmd;
    g->vx_cmd = p0->spd_ref;
    velocity_loop(p0, vx_tgt, n->vy, THETA_LIM_FWD, PHI_LIM_FWD);
    g->vx_cmd = p0->spd_ref;
    g->phi_cmd = phi_keep;

    if ((p0->ap & AP_HDG) != 0u) {
        p0->hdg_hold = true;
        p0->psi_ref = p0->v.sel[SEL_HDG];
    } else if ((p0->ap & AP_NAV) != 0u) {
        p0->hdg_hold = true;
        p0->psi_ref = brg;
        if (n->vel_ok && (n->gs > GUI_BETA_V_MIN)) {
            /* hold the ground track on the bearing: the heading reference is the bearing less
               the drift angle (the crab angle of a coordinated flight in a cross wind) */
            p0->psi_ref = fcs_wrap_2pi(brg - fcs_wrap_pi(atan2f(n->ve, n->vn) - n->psi));
        }
    } else {
        /* pilot heading */
    }
    if (fms_lat(p0)) {
        g->phi_cmd = p0->fms.cmd.phi_cmd;
        p0->hdg_hold = false;
        p0->psi_ref = n->psi;
    } else if (lat != 0.0f) {
        g->phi_cmd = lat * PHI_LIM_FWD;
        p0->hdg_hold = false;
    } else {
        if (!p0->hdg_hold && (fcs_absf(n->phi) < GUI_HDG_CAPTURE_BANK)) {
            p0->hdg_hold = true;
            p0->psi_ref = n->psi;
        }
        if (p0->hdg_hold) {
            azos_f32 e = fcs_wrap_pi(p0->psi_ref - n->psi);
            if (fcs_absf(e) < GUI_PSI_I_BAND) {
                p0->phi_trim = fcs_clamp(p0->phi_trim + (GUI_K_PSI_I * e * FCS_DT), -GUI_PHI_TRIM_MAX,
                                         GUI_PHI_TRIM_MAX);
            }
            g->phi_cmd =
                fcs_clamp((GUI_K_PSI_PHI * e) + p0->phi_trim, -GUI_PHI_HDG_LIM, GUI_PHI_HDG_LIM);
        } else {
            g->phi_cmd = 0.0f;
        }
    }
    g->pitch_mode = AX_SPEED;
    g->roll_mode = AX_ATTITUDE;
}

/**
 * @brief Yaw axis.
 *
 * @llr LLR-FCS-GUI-010 In forward flight the yaw-rate command shall be the turn rate of the flight
 *      path, (g sin(phi) cos(theta) + ay_f) / max(v, GUI_V_COORD_MIN), where ay_f is the lateral
 *      specific force filtered at GUI_K_AY and v the true airspeed when it is valid and the
 *      airspeed is not declared unreliable, else the ground speed along the heading, plus the
 *      pedal times GUI_R_PEDAL_FWD.
 * @llr LLR-FCS-GUI-011 At low speed the pedals shall command yaw rate up to GUI_R_PEDAL and cancel
 *      heading hold; with the pedals centred, heading hold shall engage at the present heading once
 *      the yaw rate is below GUI_HDG_CAPTURE_RATE and command GUI_K_PSI_R x heading error limited
 *      to GUI_R_HDG_LIM; HDG and NAV (beyond GUI_NAV_HDG_DIST) shall set the heading reference.
 * @llr LLR-FCS-GUI-205 At low speed with the FMS commands in use, heading hold shall hold the
 *      FMS heading command.
 * @llr LLR-FCS-GUI-207 In forward flight, GUI_K_BETA times the sideslip, limited to +/-GUI_R_BETA,
 *      shall be added to the yaw-rate command: the estimated sideslip (LLR-FCS-NAV-241) when it
 *      is valid; otherwise, without usable air data (true airspeed invalid or the airspeed declared
 *      unreliable), with valid velocity and the ground speed above GUI_BETA_V_MIN, the ground
 *      track minus the heading; otherwise nothing.
 * @trace HLR-FCS-035, HLR-FCS-037, HLR-FCS-125, HLR-FCS-135, HLR-FCS-242, HLR-FCS-244
 */
static void yaw(fcs_p0_t *p0, azos_f32 ped)
{
    fcs_guid_t *g = &p0->guid;
    const fcs_nav_t *n = &p0->nav;
    if (p0->fwd_mode) {
        azos_f32 v = (n->tas_ok && !n->ias_unrel) ? n->tas : n->vx;
        azos_f32 a_lat;
        if (v < GUI_V_COORD_MIN) {
            v = GUI_V_COORD_MIN;
        }
        p0->ay_f += GUI_K_AY * (n->ay - p0->ay_f) * FCS_DT;
        a_lat = (FCS_G * sinf(n->phi) * cosf(n->theta)) + p0->ay_f;
        g->r_cmd = (a_lat / v) + (ped * GUI_R_PEDAL_FWD);
        if (n->beta_ok) {
            g->r_cmd += fcs_clamp(GUI_K_BETA * n->beta, -GUI_R_BETA, GUI_R_BETA);
        } else if ((!n->tas_ok || n->ias_unrel) && n->vel_ok && (n->gs > GUI_BETA_V_MIN)) {
            azos_f32 beta = fcs_wrap_pi(atan2f(n->ve, n->vn) - n->psi);
            g->r_cmd += fcs_clamp(GUI_K_BETA * beta, -GUI_R_BETA, GUI_R_BETA);
        } else {
            /* no sideslip information: the turn rate of the flight path alone */
        }
        g->yaw_mode = YAW_COORD;
    } else {
        azos_f32 brg = 0.0f;
        azos_f32 dist = waypoint(p0, &brg);
        if (fms_lat(p0)) {
            p0->hdg_hold = true;
            p0->psi_ref = p0->fms.cmd.psi_cmd;
        } else if ((p0->ap & AP_HDG) != 0u) {
            p0->hdg_hold = true;
            p0->psi_ref = p0->v.sel[SEL_HDG];
        } else if (((p0->ap & AP_NAV) != 0u) && (dist > GUI_NAV_HDG_DIST)) {
            p0->hdg_hold = true;
            p0->psi_ref = brg;
        } else {
            /* pilot heading */
        }
        if (ped != 0.0f) {
            g->r_cmd = ped * GUI_R_PEDAL;
            p0->hdg_hold = false;
        } else {
            if (!p0->hdg_hold && (fcs_absf(n->r) < GUI_HDG_CAPTURE_RATE)) {
                p0->hdg_hold = true;
                p0->psi_ref = n->psi;
            }
            g->r_cmd = p0->hdg_hold
                           ? fcs_clamp(GUI_K_PSI_R * fcs_wrap_pi(p0->psi_ref - n->psi), -GUI_R_HDG_LIM,
                                       GUI_R_HDG_LIM)
                           : 0.0f;
        }
        g->yaw_mode = p0->hdg_hold ? YAW_HDG_HOLD : YAW_RATE;
    }
}

/**
 * @brief Heave axis.
 *
 * @llr LLR-FCS-GUI-012 On the ground the heave mode shall be GROUND unless the lever is above the
 *      detent or AUTO T/O is engaged, which command a climb (lever schedule or GUI_AUTO_TO_RATE).
 * @llr LLR-FCS-GUI-013 In flight: AUTO T/O shall climb at GUI_AUTO_TO_RATE and, at
 *      GUI_AUTO_TO_HEIGHT (or without a valid height above ground), change to altitude hold at the
 *      present altitude; AUTO LAND shall descend at GUI_AUTOLAND_SINK above GUI_AUTOLAND_HEIGHT and
 *      GUI_AUTOLAND_SINK_LOW below it or without a valid height above ground; ALT shall capture the
 *      selected altitude at GUI_K_ALT limited to GUI_ALT_RATE_LIM; with the lever in the detent,
 *      altitude hold shall engage once the vertical speed is below GUI_ALT_CAPTURE_HDOT and hold
 *      with GUI_K_ALT limited to GUI_ALT_HOLD_RATE_LIM; otherwise the lever schedule applies.
 * @llr LLR-FCS-GUI-014 With a valid height the descent command shall be no faster than
 *      GUI_DESC_MIN + GUI_DESC_PER_AGL x height (limited to GUI_DESC_MIN..DESC_MAX); all commands
 *      shall be limited to -DESC_MAX..CLIMB_MAX. Without a valid altitude the heave mode shall be
 *      DIRECT.
 * @llr LLR-FCS-GUI-206 In flight with the FMS vertical command in use (and neither AUTO T/O nor
 *      AUTO LAND engaged), the vertical-speed command shall be the FMS command and the altitude
 *      reference the FMS altitude target, with altitude hold released.
 * @trace HLR-FCS-036, HLR-FCS-038, HLR-FCS-040, HLR-FCS-126, HLR-FCS-134
 */
static void heave(fcs_p0_t *p0)
{
    fcs_guid_t *g = &p0->guid;
    const fcs_nav_t *n = &p0->nav;
    azos_f32 lever = p0->v.inc.coll;
    azos_f32 hdot_pilot = lever_to_hdot(lever);
    azos_bool in_detent = !p0->cond.coll_out;

    g->hdot_cmd = 0.0f;
    if (!n->alt_ok) {
        g->heave_mode = HV_DIRECT;
        p0->alt_hold = false;
    } else if (p0->v.wow) {
        p0->alt_hold = false;
        if ((p0->ap & AP_AUTO_TO) != 0u) {
            g->hdot_cmd = GUI_AUTO_TO_RATE;
            g->heave_mode = HV_VSPEED;
        } else if (lever > LEVER_UP) {
            g->hdot_cmd = hdot_pilot;
            g->heave_mode = HV_VSPEED;
        } else {
            g->heave_mode = HV_GROUND;
        }
    } else {
        if ((p0->ap & AP_AUTO_TO) != 0u) {
            g->hdot_cmd = GUI_AUTO_TO_RATE;
            g->heave_mode = HV_VSPEED;
            if (!n->agl_ok || (n->agl >= GUI_AUTO_TO_HEIGHT)) {
                p0->ap = (azos_u16)(p0->ap & (azos_u16)~AP_AUTO_TO);
                p0->alt_hold = true;
                p0->alt_ref = n->alt;
            }
        } else if ((p0->ap & AP_AUTO_LAND) != 0u) {
            g->hdot_cmd = (n->agl_ok && (n->agl > GUI_AUTOLAND_HEIGHT)) ? -GUI_AUTOLAND_SINK
                                                                         : -GUI_AUTOLAND_SINK_LOW;
            g->heave_mode = HV_VSPEED;
            p0->alt_hold = false;
        } else if (fms_vert(p0)) {
            p0->alt_hold = false;
            p0->alt_ref = p0->fms.cmd.alt_tgt;
            g->hdot_cmd = p0->fms.cmd.hdot_cmd;
            g->heave_mode = HV_VSPEED;
        } else if ((p0->ap & AP_ALT) != 0u) {
            p0->alt_ref = p0->v.sel[SEL_ALT];
            p0->alt_hold = false;
            g->hdot_cmd =
                fcs_clamp(GUI_K_ALT * (p0->alt_ref - n->alt), -GUI_ALT_RATE_LIM, GUI_ALT_RATE_LIM);
            g->heave_mode = HV_ALT_HOLD;
        } else if (in_detent) {
            if (!p0->alt_hold && (fcs_absf(n->hdot) < GUI_ALT_CAPTURE_HDOT)) {
                p0->alt_hold = true;
                p0->alt_ref = n->alt;
            }
            if (p0->alt_hold) {
                g->hdot_cmd = fcs_clamp(GUI_K_ALT * (p0->alt_ref - n->alt), -GUI_ALT_HOLD_RATE_LIM,
                                        GUI_ALT_HOLD_RATE_LIM);
                g->heave_mode = HV_ALT_HOLD;
            } else {
                g->heave_mode = HV_VSPEED;
            }
        } else {
            p0->alt_hold = false;
            g->hdot_cmd = hdot_pilot;
            g->heave_mode = HV_VSPEED;
        }
        if (n->agl_ok) {
            azos_f32 lim =
                fcs_clamp(GUI_DESC_MIN + (GUI_DESC_PER_AGL * n->agl), GUI_DESC_MIN, DESC_MAX);
            if (g->hdot_cmd < -lim) {
                g->hdot_cmd = -lim;
            }
        }
    }
    g->hdot_cmd = fcs_clamp(g->hdot_cmd, -DESC_MAX, CLIMB_MAX);
    g->alt_ref = p0->alt_ref;
}

/**
 * @brief Collective protections.
 *
 * @llr LLR-FCS-GUI-015 The collective limit shall be the present collective plus GUI_K_TQ_COLL per
 *      percent of engine torque margin when the margin is below GUI_TQ_MARGIN_LIM, and 1
 *      otherwise; outside autorotation and below GUI_NR_DROOP rotor speed it shall be lowered
 *      further to the present collective minus GUI_K_NR_COLL per percent below GUI_NR_DROOP. It
 *      shall stay within GUI_COLL_MAX_MIN to 1.
 * @llr LLR-FCS-GUI-020 The present collective used by the protections shall be decoded from the
 *      voted servo command of the previous frame, z0 = (left + right) / 2,
 *      collective = (z0 / CLAW_MIX_COLL + 1) / CLAW_COLL_SCALE, so that every lane computes the
 *      same limit.
 * @trace HLR-FCS-040, HLR-FCS-017
 */
static void protections(fcs_p0_t *p0)
{
    azos_f32 z0 = UTL_HALF * (p0->servo_voted[HAL_ACT_LEFT] + p0->servo_voted[HAL_ACT_RIGHT]);
    azos_f32 c = fcs_clamp(((z0 / CLAW_MIX_COLL) + 1.0f) / CLAW_COLL_SCALE, 0.0f, 1.0f);
    azos_f32 cmax = 1.0f;
    if (p0->eng.tq_margin < GUI_TQ_MARGIN_LIM) {
        cmax = c + (GUI_K_TQ_COLL * p0->eng.tq_margin);
    }
    if ((p0->phase != PH_AUTOROTATION) && (p0->v.nr < GUI_NR_DROOP) && !p0->v.wow) {
        azos_f32 nr_lim = c - (GUI_K_NR_COLL * (GUI_NR_DROOP - p0->v.nr));
        if (nr_lim < cmax) {
            cmax = nr_lim;
        }
    }
    p0->guid.coll_max = fcs_clamp(cmax, GUI_COLL_MAX_MIN, 1.0f);
}

/**
 * @brief Guidance process (160 Hz, every minor frame).
 *
 * @llr LLR-FCS-GUI-016 In NORMAL law in flight, guidance shall update the tail-wind extension
 *      (LLR-FCS-GUI-240) and run the forward-flight or the low-speed pitch and roll laws (by
 *      forward-flight mode), the yaw law and the heave law.
 * @llr LLR-FCS-GUI-017 On the ground in NORMAL law, pitch, roll and yaw modes shall be GROUND
 *      with zero attitude and rate commands, the velocity integrators, holds and velocity
 *      commands reset; the heave law shall still run.
 * @llr LLR-FCS-GUI-018 In DEGRADED law the cyclic shall command pitch rate (GUI_RATE_PITCH_DEG
 *      full, aft nose up), roll rate (GUI_RATE_ROLL_DEG full) and the pedals yaw rate (GUI_R_PEDAL
 *      full), with the heave mode DIRECT; in DIRECT law all modes shall be DIRECT; in maintenance
 *      the pitch and roll modes shall be MAINT and the heave mode GROUND.
 * @llr LLR-FCS-GUI-019 In AUTOROTATION the heave mode shall be NR_GOV with a collective bias of
 *      GUI_AR_LEVER_GAIN x the lever above the detent plus GUI_AR_CUSHION below
 *      GUI_AR_CUSHION_AGL; below GUI_AR_FLARE_AGL with more than GUI_AR_FLARE_VX forward speed the
 *      pitch command shall be at least GUI_AR_FLARE_THETA nose up (flare).
 * @llr LLR-FCS-GUI-022 The hover phase shall be HOLD while HOVER is engaged in flight with
 *      position hold, DECEL while HOVER is engaged in flight without it, and NONE otherwise.
 * @llr LLR-FCS-GUI-023 After the collective protections, guidance shall compute this lane's
 *      tactile cues (LLR-FCS-CUE-001).
 * @trace HLR-FCS-032, HLR-FCS-033, HLR-FCS-034, HLR-FCS-039, HLR-FCS-042, HLR-FCS-043, HLR-FCS-044,
 *        HLR-FCS-048, HLR-FCS-190
 */
void fcs_proc_guidance(void *arg)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_p0_t *p0 = &l->p0;
    fcs_guid_t *g = &p0->guid;
    const fcs_nav_t *n = &p0->nav;
    azos_f32 lon = p0->cond.lon;
    azos_f32 lat = p0->cond.lat;
    azos_f32 ped = p0->cond.ped;

    g->p_cmd = 0.0f;
    g->q_cmd = 0.0f;
    g->coll_bias = 0.0f;
    if (p0->phase == PH_MAINTENANCE) {
        g->pitch_mode = AX_MAINT;
        g->roll_mode = AX_MAINT;
        g->yaw_mode = YAW_GROUND;
        g->heave_mode = HV_GROUND;
    } else if (g->law == LAW_DIRECT) {
        g->pitch_mode = AX_DIRECT;
        g->roll_mode = AX_DIRECT;
        g->yaw_mode = YAW_DIRECT;
        g->heave_mode = HV_DIRECT;
    } else if (g->law == LAW_DEGRADED) {
        g->pitch_mode = AX_RATE;
        g->roll_mode = AX_RATE;
        g->yaw_mode = YAW_RATE;
        g->heave_mode = HV_DIRECT;
        g->q_cmd = -lon * GUI_RATE_PITCH_DEG * FCS_D2R;
        g->p_cmd = lat * GUI_RATE_ROLL_DEG * FCS_D2R;
        g->r_cmd = ped * GUI_R_PEDAL;
    } else if (p0->v.wow) {
        g->pitch_mode = AX_GROUND;
        g->roll_mode = AX_GROUND;
        g->yaw_mode = YAW_GROUND;
        g->theta_cmd = 0.0f;
        g->phi_cmd = 0.0f;
        g->r_cmd = 0.0f;
        g->vx_cmd = 0.0f;
        g->vy_cmd = 0.0f;
        p0->vx_int = 0.0f;
        p0->vy_int = 0.0f;
        p0->pos_hold = false;
        p0->hdg_hold = false;
        heave(p0);
    } else {
        azos_f32 ext = tail_extension(p0);
        if (p0->fwd_mode) {
            forward(p0, lon, lat);
        } else {
            if (p0->guid_fwd_prev || !p0->guid_init) {
                g->vx_cmd = n->vx;
                g->vy_cmd = n->vy;
            }
            low_speed(p0, lon, lat, ext);
        }
        yaw(p0, ped);
        heave(p0);
        p0->guid_init = true;
    }

    if ((p0->phase == PH_AUTOROTATION) && (g->law != LAW_DIRECT)) {
        g->heave_mode = HV_NR_GOV;
        g->coll_bias =
            (p0->v.inc.coll > LEVER_UP) ? (GUI_AR_LEVER_GAIN * (p0->v.inc.coll - LEVER_UP)) : 0.0f;
        if (n->agl_ok && (n->agl < GUI_AR_CUSHION_AGL)) {
            g->coll_bias += GUI_AR_CUSHION;
        }
        if (n->agl_ok && (n->agl < GUI_AR_FLARE_AGL) && (n->vx > GUI_AR_FLARE_VX) &&
            (g->law == LAW_NORMAL)) {
            g->theta_cmd = fcs_clamp(g->theta_cmd, GUI_AR_FLARE_THETA, THETA_LIM_FWD);
        }
    }
    g->psi_ref = p0->psi_ref;
    if (((p0->ap & AP_HOVER) == 0u) || p0->v.wow) {
        p0->hover_phase = (azos_u8)HOVER_NONE;
    } else {
        p0->hover_phase = (azos_u8)(p0->pos_hold ? HOVER_HOLD : HOVER_DECEL);
    }
    p0->guid_fwd_prev = p0->fwd_mode;
    protections(p0);
    fcs_cue_compute(p0);
}
