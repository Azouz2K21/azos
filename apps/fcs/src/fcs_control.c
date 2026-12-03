/**
 * @file fcs_control.c
 * @brief Control-law process: builds the input of this lane's control law, runs it and
 *        broadcasts the result on the CCDL.
 */
#include <stddef.h>
#include <string.h>

#include "fcs_ccdl.h"
#include "fcs_claw_params.h"
#include "fcs_internal.h"
#include "fcs_util.h"

/**
 * @brief One real input of the control law, or the value held when it is not a number.
 *
 * @llr LLR-FCS-CTL-431 law_input shall return x when it is finite (fcs_finite); otherwise it
 *      shall return held and, when no input was found before it in this frame, record which
 *      input it was (1 + its fcs_claw_input_t).
 * @trace HLR-FCS-432
 */
static azos_f32 law_input(fcs_claw_input_t which, azos_f32 x, azos_f32 held, azos_u8 *found)
{
    azos_f32 y = x;
    if (!fcs_finite(x)) {
        y = held;
        if (*found == 0u) {
            *found = (azos_u8)((azos_u8)which + 1u);
        }
    }
    return y;
}

/**
 * @brief Control-law process (160 Hz, every minor frame).
 *
 * @llr LLR-FCS-CTL-001 The control-law process shall fill the control-law input from the
 *      guidance commands, the navigation solution, the voted inceptors, the weight on wheels
 *      and the rigging state, then run this lane's control-law implementation.
 * @llr LLR-FCS-CTL-002 The process shall broadcast on CCDL channel 1 a command message with
 *      the counter, lane, state, engagement, vote-out ballot, phase, law, autopilot modes,
 *      the servo commands and integrators of the control law, the guidance states listed by
 *      GEQ_*, this lane's tactile cue (LLR-FCS-CUE-022), and a CRC-32 of the preceding bytes.
 * @llr LLR-FCS-CTL-601 The command message shall carry this lane's MCE channel records
 *      (fcs_act_pack_ccdl).
 * @llr LLR-FCS-CTL-602 The command message shall carry this lane's flight-management state for
 *      equalisation: the upload number and CRC of the loaded route (0 for none), the active
 *      path point and the mission phase, the upload number, CRC and check of this lane's latest
 *      obstacle list and the CRC of the path flown (0 for none); it shall be serialised with
 *      fcs_ccdl_cmd_encode and sent on CCDL channel 1.
 * @llr LLR-FCS-CTL-241 While the aircraft slides on its skids after an automatic autorotative
 *      landing (LLR-FCS-GUI-238), the control-law input shall not report the aircraft on the
 *      ground, so that the attitude loops hold it level.
 * @llr LLR-FCS-CTL-240 The control-law input shall carry the tail rotor drive failure (yaw loop
 *      off), and the command message this lane's tail rotor drive flags (TLB_*).
 * @llr LLR-FCS-CTL-334 In NORMAL law in flight the process shall move its pitch and roll
 *      references toward the guidance's theta_cmd and phi_cmd by at most CLAW_THETA_REF_RATE and
 *      CLAW_PHI_REF_RATE times the frame period and give them to the law as its attitude
 *      commands; otherwise it shall set the references to the guidance's commands.
 * @llr LLR-FCS-CTL-430 Every real input of the control law (fcs_claw_input_t: the measured
 *      attitude, rates, vertical speed and rotor speed, the commands and limits of the guidance,
 *      the voted inceptors and the rigging commands) shall be given to the law only when it is
 *      finite; one that is not shall be replaced by the value the law was given for it in the
 *      frame before (0 before any; the pitch and roll references for the attitude commands of the
 *      guidance), so that the three dissimilar laws are given the same finite input. The first
 *      such input of the frame shall be recorded for the frame and, for maintenance, until the
 *      next FCC reset, and the frames in a row with one shall be counted (saturating), the count
 *      restarting on a frame without one (LLR-FCS-ENG-002).
 * @trace HLR-FCS-014, HLR-FCS-017, HLR-FCS-041, HLR-FCS-173, HLR-FCS-195, HLR-FCS-210, HLR-FCS-212,
 *        HLR-FCS-141, HLR-FCS-231, HLR-FCS-233, HLR-FCS-334, HLR-FCS-432
 */
void fcs_proc_claw(void *arg)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_p0_t *p0 = &l->p0;
    fcs_claw_in_t *in = &p0->claw_in;
    ccdl_cmd_msg_t *m = &p0->own_cmd;
    azos_u8 wire[FCS_CCDL_CMD_BYTES];
    azos_f32 theta_cmd;
    azos_f32 phi_cmd;
    azos_u8 nan = 0u;
    azos_u8 i;

    in->law = p0->guid.law;
    in->heave_mode = p0->guid.heave_mode;
    in->on_ground = p0->v.wow && !p0->arl.slide;
    in->rates_ok = p0->nav.rate_ok;
    in->rig_active = p0->health.rig_active;
    in->theta = law_input(CLI_THETA, p0->nav.theta, in->theta, &nan);
    in->phi = law_input(CLI_PHI, p0->nav.phi, in->phi, &nan);
    in->p = law_input(CLI_P, p0->nav.p, in->p, &nan);
    in->q = law_input(CLI_Q, p0->nav.q, in->q, &nan);
    in->r = law_input(CLI_R, p0->nav.r, in->r, &nan);
    in->hdot = law_input(CLI_HDOT, p0->nav.hdot, in->hdot, &nan);
    in->nr = law_input(CLI_NR, p0->v.nr, in->nr, &nan);
    theta_cmd = law_input(CLI_THETA_CMD, p0->guid.theta_cmd, p0->theta_ref, &nan);
    phi_cmd = law_input(CLI_PHI_CMD, p0->guid.phi_cmd, p0->phi_ref, &nan);
    if ((in->law == LAW_NORMAL) && !in->on_ground) {
        /* in flight the attitude references move at a limited rate (HLR-FCS-334) */
        p0->theta_ref += fcs_clamp(theta_cmd - p0->theta_ref, -CLAW_THETA_REF_RATE * FCS_DT,
                                   CLAW_THETA_REF_RATE * FCS_DT);
        p0->phi_ref += fcs_clamp(phi_cmd - p0->phi_ref, -CLAW_PHI_REF_RATE * FCS_DT,
                                 CLAW_PHI_REF_RATE * FCS_DT);
    } else {
        p0->theta_ref = theta_cmd;
        p0->phi_ref = phi_cmd;
    }
    in->theta_cmd = p0->theta_ref;
    in->phi_cmd = p0->phi_ref;
    in->p_cmd = law_input(CLI_P_CMD, p0->guid.p_cmd, in->p_cmd, &nan);
    in->q_cmd = law_input(CLI_Q_CMD, p0->guid.q_cmd, in->q_cmd, &nan);
    in->r_cmd = law_input(CLI_R_CMD, p0->guid.r_cmd, in->r_cmd, &nan);
    in->hdot_cmd = law_input(CLI_HDOT_CMD, p0->guid.hdot_cmd, in->hdot_cmd, &nan);
    in->stick_lon = law_input(CLI_STICK_LON, p0->v.inc.lon, in->stick_lon, &nan);
    in->stick_lat = law_input(CLI_STICK_LAT, p0->v.inc.lat, in->stick_lat, &nan);
    in->pedal = law_input(CLI_PEDAL, p0->v.inc.ped, in->pedal, &nan);
    in->lever = law_input(CLI_LEVER, p0->v.inc.coll, in->lever, &nan);
    in->coll_max = law_input(CLI_COLL_MAX, p0->guid.coll_max, in->coll_max, &nan);
    in->coll_bias = law_input(CLI_COLL_BIAS, p0->guid.coll_bias, in->coll_bias, &nan);
    in->yaw_off = p0->tail.fail;
    for (i = 0u; i < HAL_ACTS; i++) {
        in->rig[i] = law_input(CLI_RIG, p0->health.rig[i], in->rig[i], &nan);
    }
    p0->in_nan = nan;
    if (nan == 0u) {
        p0->in_nan_count = 0u;
    } else {
        if (p0->in_nan_seen == 0u) {
            p0->in_nan_seen = nan;
        }
        if (p0->in_nan_count < AZOS_U8_MAX) {
            p0->in_nan_count++;
        }
    }
    p0->claw->step(p0->claw_state, in, &p0->claw_out);

    (void)memset(m, 0, sizeof(*m));
    m->seq = p0->seq;
    m->lane = l->lane;
    m->state = (azos_u8)p0->state;
    m->engaged = p0->engaged ? 1u : 0u;
    m->vote_out = p0->vote_out;
    m->phase = (azos_u8)p0->phase;
    m->law = (azos_u8)p0->guid.law;
    m->ap = p0->ap;
    for (i = 0u; i < HAL_ACTS; i++) {
        m->servo[i] = p0->claw_out.servo[i];
    }
    for (i = 0u; i < INT_COUNT; i++) {
        m->integ[i] = p0->claw_out.integ[i];
    }
    m->guid[GEQ_VX_INT] = p0->vx_int;
    m->guid[GEQ_VY_INT] = p0->vy_int;
    m->guid[GEQ_VX_CMD] = p0->guid.vx_cmd;
    m->guid[GEQ_VY_CMD] = p0->guid.vy_cmd;
    m->pos_ref = p0->pos_ref;
    m->guid[GEQ_ALT_REF] = p0->alt_ref;
    m->guid[GEQ_PSI_REF] = p0->psi_ref;
    m->guid[GEQ_SPD_REF] = p0->spd_ref;
    m->guid[GEQ_RA_GROUND] = p0->navf.ra_ground;
    m->guid[GEQ_BARO_BIAS] = p0->navf.baro_bias;
    m->guid[GEQ_WIND_N] = p0->navf.wind_n;
    m->guid[GEQ_WIND_E] = p0->navf.wind_e;
    fcs_cue_pack(p0, m);
    fcs_act_pack_ccdl(&p0->act, l->lane, m->act);
    m->fms_route_id = p0->fms.loaded ? p0->fms.route.id : 0u;
    m->fms_route_crc = p0->fms.loaded ? p0->fms.route.crc : 0u;
    m->fms_leg = p0->fms.to;
    m->fms_phase = p0->fms.phase;
    m->fms_obst_id = p0->fms.ob_id;
    m->fms_obst_crc = p0->fms.ob_crc;
    m->fms_obst_stat = p0->fms.ob_stat;
    m->fms_path_crc = (p0->fms.np > 0u) ? p0->fms.path_crc : 0u;
    m->tail = p0->tail.flags;
    (void)l->hal->ops->ccdl_send(l->hal->ctx, CCDL_CH_COMMANDS, wire, fcs_ccdl_cmd_encode(m, wire));
}
