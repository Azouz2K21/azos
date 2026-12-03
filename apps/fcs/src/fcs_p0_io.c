/**
 * @file fcs_p0_io.c
 * @brief Partition P0: initialisation, sensor input, CCDL exchange and output voting.
 */
#include <stddef.h>
#include <string.h>

#include "fcs_ccdl.h"
#include "fcs_claw_params.h"
#include "fcs_geo.h"
#include "fcs_internal.h"
#include "fcs_util.h"
#include "fcs_util_params.h"
#include "fcs_vote_params.h"

/**
 * @brief Initialise partition P0.
 *
 * @llr LLR-FCS-P0-001 The P0 initialisation shall clear the P0 data, select the lane's
 *      control-law implementation and initialise its state, and set the lane state to PBIT,
 *      the phase to POWER_UP, the law to NORMAL and the collective limit to 1.
 * @trace HLR-FCS-002, HLR-FCS-003
 */
void fcs_p0_init(void *arg, azos_start_t start)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_p0_t *p0 = &l->p0;
    (void)start;
    (void)memset(p0, 0, sizeof(*p0));
    p0->claw = fcs_claw_for_lane(l->lane);
    p0->claw->init(p0->claw_state);
    p0->state = LS_PBIT;
    p0->phase = PH_POWER_UP;
    p0->law = LAW_NORMAL;
    p0->guid.coll_max = 1.0f;
}

/**
 * @brief Age the rejected-message indications of the CCDL links.
 *
 * @llr LLR-FCS-CCD-003 ccdl_reject_age shall count down the hold time of the rejected-message
 *      indication of each lane and channel and clear the indication when it has run out.
 * @trace HLR-FCS-211
 */
static void ccdl_reject_age(fcs_p0_t *p0)
{
    azos_u8 j;
    azos_u8 ch;
    for (j = 0u; j < (azos_u8)HAL_LANES; j++) {
        for (ch = 0u; ch < (azos_u8)CCDL_CHANNELS; ch++) {
            if (p0->ccdl_rej_hold[j][ch] > 0u) {
                p0->ccdl_rej_hold[j][ch]--;
            } else {
                p0->ccdl_rej[j][ch] = 0u;
            }
        }
    }
}

/**
 * @brief Read this lane's sensors and broadcast them on the CCDL.
 *
 * @llr LLR-FCS-INP-001 The input process shall add one to the minor-frame counter.
 * @llr LLR-FCS-INP-002 The input process shall read every sensor, the cockpit discretes and
 *      the actuator feedback through the HAL and set the valid bit of each group whose read
 *      returned HAL_OK (an engine group needs its engine read, the LVDT group the feedback).
 * @llr LLR-FCS-INP-136 When the radar altimeter read returns HAL_E_NCD (no computed data), the
 *      input process shall set FCS_CCDL_RA_NCD in the validity word; the radar's valid bit
 *      stays clear.
 * @llr LLR-FCS-INP-101 The input process shall read the magnetometer when the HAL provides it
 *      (group SG_MAG), and condition the message with fcs_cond_input before completing it.
 * @llr LLR-FCS-INP-003 The input process shall complete the sensor message with the counter,
 *      lane and lane state, serialise it with fcs_ccdl_sens_encode, send it on CCDL channel 0 and
 *      keep it as this lane's fresh message.
 * @llr LLR-FCS-INP-004 The input process shall first age the rejected-message indications of the
 *      CCDL links (ccdl_reject_age).
 * @llr LLR-FCS-INP-201 The sensor message shall carry this lane's latest route upload number,
 *      route CRC and route validation result from the flight management.
 * @llr LLR-FCS-INP-601 The input process shall pass the actuator feedback (with the MCE
 *      statuses), the received CCDL command messages and their freshness to fcs_act_input.
 * @llr LLR-FCS-INP-801 The input process shall read this lane's supply voltage through the HAL
 *      every frame and give it, with the validity of the read, to fcs_pwr_step.
 * @trace HLR-FCS-010, HLR-FCS-100, HLR-FCS-122, HLR-FCS-136, HLR-FCS-171, HLR-FCS-172, HLR-FCS-270,
 *        HLR-FCS-271
 */
void fcs_proc_input(void *arg)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_p0_t *p0 = &l->p0;
    const hal_ops_t *h = l->hal->ops;
    void *c = l->hal->ctx;
    ccdl_sensor_msg_t *m = &p0->own_sens;
    hal_cockpit_t ck;
    hal_act_fb_t fb;
    hal_power_t pw;
    azos_u8 wire[FCS_CCDL_SENS_BYTES];
    azos_u16 valid = 0u;
    hal_status_t st;
    azos_u8 i;

    ccdl_reject_age(p0);
    p0->seq++;
    (void)memset(m, 0, sizeof(*m));
    if (h->imu_read(c, &m->imu) == HAL_OK) { valid |= (azos_u16)(1u << SG_IMU); }
    if (h->ahrs_read(c, &m->ahrs) == HAL_OK) { valid |= (azos_u16)(1u << SG_AHRS); }
    if (h->air_read(c, &m->air) == HAL_OK) { valid |= (azos_u16)(1u << SG_AIR); }
    st = h->radalt_read(c, &m->radalt);
    if (st == HAL_OK) {
        valid |= (azos_u16)(1u << SG_RADALT);
    } else if (st == HAL_E_NCD) {
        valid |= (azos_u16)FCS_CCDL_RA_NCD;
    } else {
        /* failed, stale or absent: neither bit */
    }
    if (h->gnss_read(c, &m->gnss) == HAL_OK) { valid |= (azos_u16)(1u << SG_GNSS); }
    if (h->inceptors_read(c, &m->inc) == HAL_OK) { valid |= (azos_u16)(1u << SG_INCEPT); }
    if (h->rotor_read(c, &m->rotor) == HAL_OK) { valid |= (azos_u16)(1u << SG_NR); }
    if (h->engine_read(c, 0u, &m->eng[0]) == HAL_OK) { valid |= (azos_u16)(1u << SG_ENG1); }
    if (h->engine_read(c, 1u, &m->eng[1]) == HAL_OK) { valid |= (azos_u16)(1u << SG_ENG2); }
    if ((h->mag_read != NULL) && (h->mag_read(c, &m->mag) == HAL_OK)) {
        valid |= (azos_u16)(1u << SG_MAG);
    }
    (void)memset(&fb, 0, sizeof(fb));
    if (h->act_fb_read(c, &fb) == HAL_OK) { valid |= (azos_u16)(1u << SG_LVDT); }
    for (i = 0u; i < HAL_ACTS; i++) {
        m->act_pos[i] = fb.pos[i];
    }
    m->hyd[0] = fb.hyd[0];
    m->hyd[1] = fb.hyd[1];
    fcs_act_input(&p0->act, l->lane, &fb, p0->rx_cmd, p0->cmd_fresh);
    (void)memset(&pw, 0, sizeof(pw));
    {
        azos_bool pw_ok = (h->power_read(c, &pw) == HAL_OK);
        fcs_pwr_step(&p0->pwr, pw.bus_volts, pw_ok);
    }
    m->bus_volts = pw.bus_volts;
    (void)memset(&ck, 0, sizeof(ck));
    (void)h->cockpit_read(c, &ck);
    m->wow = ck.wow ? 1u : 0u;
    m->eng_sw[0] = ck.eng_switch[0];
    m->eng_sw[1] = ck.eng_switch[1];
    m->maint_sw = ck.maint_switch ? 1u : 0u;
    m->direct_sw = ck.direct_law ? 1u : 0u;
    m->buttons = ck.buttons;
    m->sel[SEL_HDG] = ck.sel_hdg;
    m->sel[SEL_ALT] = ck.sel_alt;
    m->sel[SEL_SPD] = ck.sel_spd;
    m->wp = ck.wp;
    m->route_id = p0->fms.own_id;
    m->route_crc = p0->fms.own_crc;
    m->route_stat = p0->fms.own_stat;
    m->valid = valid;
    fcs_cond_input(p0, m);
    m->seq = p0->seq;
    m->lane = l->lane;
    m->state = (azos_u8)p0->state;
    (void)h->ccdl_send(c, CCDL_CH_SENSORS, wire, fcs_ccdl_sens_encode(m, wire));
    p0->rx_sens[l->lane] = *m;
    p0->sens_fresh[l->lane] = true;
}

/**
 * @brief Receive another lane's message on a CCDL channel and check it.
 *
 * @llr LLR-FCS-CCD-001 A CCDL message shall be accepted as fresh only when the HAL returns it, it
 *      passes the checks of the channel's decoder (fcs_ccdl_sens_decode or fcs_ccdl_cmd_decode:
 *      length, CRC-32, layout version, type and sending lane), and its counter differs from the
 *      last accepted one and is later than it (less than FCS_CCDL_SEQ_HALF ahead, modulo 2^32).
 *      Once the link's stale count has reached VOT_CCDL_STALE_LIMIT, any counter that differs from
 *      the last accepted one shall be accepted, so that a restarted lane is taken back. Only an
 *      accepted message shall replace the lane's stored message.
 * @llr LLR-FCS-CCD-002 Each rejected frame shall add one to the link's stale count (saturating)
 *      and each accepted frame shall reset it.
 * @llr LLR-FCS-CCD-004 A message failing a decoder check shall set the bit (1 << result) of that
 *      check in the rejected-message indication of the lane and channel and hold it for
 *      FCS_CCDL_REJ_HOLD frames.
 * @trace HLR-FCS-010, HLR-FCS-015, HLR-FCS-211
 */
static azos_bool ccdl_receive(fcs_lane_t *l, azos_u8 from, azos_u8 ch)
{
    fcs_p0_t *p0 = &l->p0;
    azos_u8 buf[HAL_CCDL_MAX];
    azos_u16 len = 0u;
    azos_bool ok = AZOS_FALSE;
    azos_bool sens = (ch == (azos_u8)CCDL_CH_SENSORS);
    azos_u32 *last = sens ? &p0->last_sens_seq[from] : &p0->last_cmd_seq[from];
    azos_u8 *stale = sens ? &p0->sens_stale[from] : &p0->cmd_stale[from];
    hal_status_t st = l->hal->ops->ccdl_recv(l->hal->ctx, from, ch, buf, (azos_u16)sizeof(buf), &len);
    if (st == HAL_OK) {
        ccdl_sensor_msg_t sm;
        ccdl_cmd_msg_t cm;
        fcs_ccdl_result_t res;
        azos_u32 seq;
        (void)memset(&sm, 0, sizeof(sm));
        (void)memset(&cm, 0, sizeof(cm));
        res = sens ? fcs_ccdl_sens_decode(buf, len, from, &sm) : fcs_ccdl_cmd_decode(buf, len, from, &cm);
        seq = sens ? sm.seq : cm.seq;
        if (res == FCS_CCDL_OK) {
            azos_u32 ahead = seq - *last;
            if ((ahead != 0u) && ((ahead < FCS_CCDL_SEQ_HALF) || (*stale >= VOT_CCDL_STALE_LIMIT))) {
                ok = AZOS_TRUE;
                *last = seq;
                if (sens) {
                    p0->rx_sens[from] = sm;
                } else {
                    p0->rx_cmd[from] = cm;
                }
            }
        } else {
            p0->ccdl_rej[from][ch] = (azos_u8)(p0->ccdl_rej[from][ch] | (azos_u8)(1u << (azos_u32)res));
            p0->ccdl_rej_hold[from][ch] = FCS_CCDL_REJ_HOLD;
        }
    }
    if (ok) {
        *stale = 0u;
    } else if (*stale < AZOS_U8_MAX) {
        *stale = (azos_u8)(*stale + 1u);
    } else {
        /* saturated */
    }
    return ok;
}

/**
 * @brief Receive the other lanes' sensor messages and vote.
 *
 * @llr LLR-FCS-VOT-013 The vote process shall receive each other lane's sensor message on CCDL
 *      channel 0 (none in simplex mode) and mark it fresh when accepted.
 * @llr LLR-FCS-VOT-014 The vote process shall then vote the sensors.
 * @llr LLR-FCS-VOT-103 After the vote, the vote process shall shape the voted pilot inputs and
 *      debounce the voted buttons with fcs_cond_pilot.
 * @trace HLR-FCS-010, HLR-FCS-011, HLR-FCS-101, HLR-FCS-102
 */
void fcs_proc_vote(void *arg)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_p0_t *p0 = &l->p0;
    azos_u8 j;
    for (j = 0u; j < HAL_LANES; j++) {
        if (j != l->lane) {
            p0->sens_fresh[j] = (!l->simplex) && ccdl_receive(l, j, (azos_u8)CCDL_CH_SENSORS);
        }
    }
    fcs_vote_sensors(p0);
    fcs_cond_pilot(p0);
}

/**
 * @brief Read the latest engine and health messages.
 *
 * @llr LLR-FCS-OUT-001 The output process shall read the engine and health sampling ports and
 *      keep the last accepted message of each; a stale or missing health message shall leave
 *      maintenance and rigging inactive.
 * @llr LLR-FCS-OUT-010 Independently of P2, the servo drive of rigging and IBIT and the IBIT
 *      engage-relay test shall be treated as inactive unless this lane's voted data show weight
 *      on wheels and rotor speed below FCS_MAINT_NR_MAX, and maintenance mode shall also need
 *      the maintenance switch on.
 * @trace HLR-FCS-001, HLR-FCS-080, HLR-FCS-081
 */
static void read_ports(fcs_lane_t *l)
{
    fcs_p0_t *p0 = &l->p0;
    msg_eng_to_fcs_t e;
    msg_health_to_fcs_t h;
    if (azos_sampling_read(l->os, PORT_ENG_TO_FCS, &e, (azos_u16)sizeof(e), NULL, NULL) == AZOS_OK) {
        p0->eng = e;
    }
    if (azos_sampling_read(l->os, PORT_HEALTH_TO_FCS, &h, (azos_u16)sizeof(h), NULL, NULL) == AZOS_OK) {
        p0->health = h;
    } else {
        p0->health.maint_active = false;
        p0->health.rig_active = false;
    }
    if (!p0->v.wow || !(p0->v.nr < FCS_MAINT_NR_MAX)) {
        p0->health.maint_active = false;
        p0->health.rig_active = false;
        p0->health.force_disengage = false;
    } else if (!p0->v.maint_sw) {
        p0->health.maint_active = false;
    } else {
        /* P2's maintenance and rigging requests stand */
    }
}

/**
 * @brief Whether every servo command of a command message is a finite number.
 *
 * @llr LLR-FCS-OUT-430 servo_finite shall return true when each of the servo commands of the
 *      message is finite (fcs_finite: neither NaN nor an infinity).
 * @trace HLR-FCS-430
 */
static azos_bool servo_finite(const ccdl_cmd_msg_t *m)
{
    azos_bool ok = true;
    azos_u8 k;
    for (k = 0u; k < HAL_ACTS; k++) {
        ok = ok && fcs_finite(m->servo[k]);
    }
    return ok;
}

/**
 * @brief Whether every value of a command message that the lanes vote is a finite number.
 *
 * @llr LLR-FCS-OUT-431 cmd_finite shall return true when the servo commands (LLR-FCS-OUT-430),
 *      the control-law integrators and the guidance states (GEQ_*) of the message are all finite.
 * @trace HLR-FCS-430
 */
static azos_bool cmd_finite(const ccdl_cmd_msg_t *m)
{
    azos_bool ok = servo_finite(m);
    azos_u8 k;
    for (k = 0u; k < INT_COUNT; k++) {
        ok = ok && fcs_finite(m->integ[k]);
    }
    for (k = 0u; k < (azos_u8)GEQ_COUNT; k++) {
        ok = ok && fcs_finite(m->guid[k]);
    }
    return ok;
}

/**
 * @brief Vote the servo commands of the engaged lanes.
 *
 * @llr LLR-FCS-OUT-002 The output process shall receive each other lane's command message on
 *      CCDL channel 1 and accept it under the rules of LLR-FCS-CCD-001.
 * @llr LLR-FCS-OUT-003 A lane's command shall take part in the output vote when its message is
 *      fresh, it reports itself engaged, it is not voted out and its message is finite
 *      (LLR-FCS-OUT-431); this lane's own command shall take part under the same rule, its own
 *      message always being fresh.
 * @llr LLR-FCS-OUT-004 Each servo command shall be the value vote (LLR-FCS-VOT-001) of the
 *      taking-part commands; with none taking part, this lane's own command shall be used when
 *      its servo commands are finite (LLR-FCS-OUT-430), and the voted command of the frame before
 *      shall be kept otherwise.
 * @llr LLR-FCS-OUT-432 The lanes whose fresh message is not finite (LLR-FCS-OUT-431) shall be
 *      recorded for this frame and, for maintenance, until the next FCC reset; a servo command
 *      that is not finite shall be recorded as 0 in the commands of each lane kept for telemetry.
 * @trace HLR-FCS-014, HLR-FCS-430
 */
static void vote_outputs(fcs_lane_t *l, azos_bool use[HAL_LANES])
{
    fcs_p0_t *p0 = &l->p0;
    azos_bool own_ok = servo_finite(&p0->own_cmd);
    azos_u8 j;
    azos_u8 a;
    azos_u8 n = 0u;

    p0->engaged_mask = 0u;
    p0->cmd_nan = 0u;
    for (j = 0u; j < HAL_LANES; j++) {
        azos_u8 bit = (azos_u8)(1u << j);
        azos_bool fin;
        if (j == l->lane) {
            p0->cmd_fresh[j] = true;
            p0->rx_cmd[j] = p0->own_cmd;
        } else {
            p0->cmd_fresh[j] = (!l->simplex) && ccdl_receive(l, j, (azos_u8)CCDL_CH_COMMANDS);
        }
        fin = cmd_finite(&p0->rx_cmd[j]);
        if (p0->cmd_fresh[j] && !fin) {
            p0->cmd_nan = (azos_u8)(p0->cmd_nan | bit);
        }
        if (p0->cmd_fresh[j] && (p0->rx_cmd[j].engaged != 0u)) {
            p0->engaged_mask = (azos_u8)(p0->engaged_mask | bit);
        }
        use[j] = p0->cmd_fresh[j] && (p0->rx_cmd[j].engaged != 0u) && ((p0->voted_out & bit) == 0u) && fin;
        for (a = 0u; a < HAL_ACTS; a++) {
            azos_f32 s = p0->rx_cmd[j].servo[a];
            p0->servo_lane[j][a] = fcs_finite(s) ? s : 0.0f;
        }
    }
    p0->cmd_nan_seen = (azos_u8)(p0->cmd_nan_seen | p0->cmd_nan);
    for (a = 0u; a < HAL_ACTS; a++) {
        azos_f32 col[HAL_LANES];
        azos_f32 v;
        for (j = 0u; j < HAL_LANES; j++) {
            col[j] = p0->servo_lane[j][a];
        }
        v = fcs_vote_value(col, use, false, &n);
        if (n > 0u) {
            p0->servo_voted[a] = v;
        } else if (own_ok) {
            p0->servo_voted[a] = p0->own_cmd.servo[a];
        } else {
            /* no command to take: the last voted command stays (for VOT_OUTPUT_PERSIST frames at
               most while this lane is engaged, LLR-FCS-MON-430 and LLR-FCS-ENG-002) */
        }
    }
}

/**
 * @brief Whether a phase has the rotor stopped on the ground (maintenance and BIT phases).
 *
 * @llr LLR-FCS-MON-005 The rotor-stopped phases shall be POWER_UP, PBIT, GROUND_OFF,
 *      MAINTENANCE and PBIT_FAIL.
 * @trace HLR-FCS-015, HLR-FCS-080
 */
static azos_bool rotor_stopped_phase(fcs_phase_t ph)
{
    return (ph == PH_POWER_UP) || (ph == PH_PBIT) || (ph == PH_GROUND_OFF) ||
           (ph == PH_MAINTENANCE) || (ph == PH_PBIT_FAIL);
}

/**
 * @brief Cross-lane monitoring of the commands and CCDL links.
 *
 * @llr LLR-FCS-MON-001 A CCDL link shall be healthy while both its stale counts are below
 *      VOT_CCDL_STALE_LIMIT (30 ms, 5 frames); this lane's own link is always healthy.
 * @llr LLR-FCS-MON-002 When at least two commands took part in the vote, a lane whose command
 *      differs from the vote by more than VOT_OUTPUT_THRESHOLD (0.06) on any servo for
 *      VOT_OUTPUT_PERSIST (50 ms, 8) consecutive frames shall be voted failed by this lane for its
 *      command, until an FCC reset. Command miscompares shall not be counted while this
 *      lane or the compared lane is in a rotor-stopped phase (rigging and IBIT).
 * @llr LLR-FCS-MON-430 A lane that reports itself engaged and is not voted out, and whose fresh
 *      message is not finite (LLR-FCS-OUT-431), shall be counted as miscomparing in that frame,
 *      whatever the number of commands in the vote and the phase; the difference recorded for it
 *      (LLR-FCS-MON-004) shall be VOT_MISCOMPARE_NAN, for a lane that is not engaged too.
 * @llr LLR-FCS-MON-431 A lane whose link is unhealthy, and that is not marked away
 *      (LLR-FCS-MON-801), shall be voted failed by this lane for its link. That ballot shall be
 *      withdrawn when the link has been healthy for VOT_LINK_CONFIRM (1 s, 160) consecutive frames,
 *      and kept until then. This lane's ballot shall be the lanes it votes failed for their
 *      command or for their link.
 * @llr LLR-FCS-MON-003 A lane shall be voted out when the two other lanes (this lane's own
 *      ballot included, other ballots from fresh messages) vote it failed; a voted-out lane
 *      stays out until an FCC reset, whatever becomes of the ballots.
 * @llr LLR-FCS-MON-004 The largest difference of each lane's command from the vote shall be
 *      recorded for telemetry.
 * @llr LLR-FCS-MON-801 Before the links are judged, each other lane's fresh command message
 *      shall be given to fcs_pwr_peer; a lane marked away (it announced its power-down) shall
 *      not be voted failed for its unhealthy link.
 * @trace HLR-FCS-015, HLR-FCS-273, HLR-FCS-430, HLR-FCS-431
 */
static void monitor_lanes(fcs_lane_t *l, const azos_bool use[HAL_LANES])
{
    fcs_p0_t *p0 = &l->p0;
    azos_u8 j;
    azos_u8 k;
    azos_u8 a;
    azos_u8 n_use = 0u;

    for (j = 0u; j < HAL_LANES; j++) {
        n_use = (azos_u8)(n_use + (use[j] ? 1u : 0u));
    }
    p0->ccdl_ok = 0u;
    for (j = 0u; j < HAL_LANES; j++) {
        if (j != l->lane) {
            fcs_pwr_peer(&p0->pwr, j, p0->cmd_fresh[j], p0->rx_cmd[j].state, p0->rx_cmd[j].engaged != 0u);
        }
    }
    for (j = 0u; j < HAL_LANES; j++) {
        azos_u8 bit = (azos_u8)(1u << j);
        azos_bool link = (j == l->lane) || ((p0->sens_stale[j] < VOT_CCDL_STALE_LIMIT) &&
                                            (p0->cmd_stale[j] < VOT_CCDL_STALE_LIMIT));
        azos_bool nan = ((p0->cmd_nan & bit) != 0u);
        azos_bool nan_part = nan && ((p0->engaged_mask & bit) != 0u) && ((p0->voted_out & bit) == 0u);
        azos_f32 worst = 0.0f;
        if (l->simplex && (j != l->lane)) {
            link = false;
        }
        if (link) {
            p0->ccdl_ok = (azos_u8)(p0->ccdl_ok | bit);
            if (p0->link_good[j] < AZOS_U16_MAX) {
                p0->link_good[j]++;
            }
        } else {
            p0->link_good[j] = 0u;
        }
        for (a = 0u; a < HAL_ACTS; a++) {
            azos_f32 d = fcs_absf(p0->servo_lane[j][a] - p0->servo_voted[a]);
            if (d > worst) {
                worst = d;
            }
        }
        if (nan) {
            worst = VOT_MISCOMPARE_NAN;
        }
        p0->miscompare[j] = p0->cmd_fresh[j] ? worst : 0.0f;
        if (nan_part ||
            (use[j] && (n_use >= VOT_COMPARE_MIN) && (worst > VOT_OUTPUT_THRESHOLD) &&
             !rotor_stopped_phase(p0->phase) && !rotor_stopped_phase((fcs_phase_t)p0->rx_cmd[j].phase))) {
            if (p0->lane_miscount[j] < AZOS_U8_MAX) {
                p0->lane_miscount[j]++;
            }
        } else {
            p0->lane_miscount[j] = 0u;
        }
        if ((j != l->lane) && (!l->simplex)) {
            if (p0->lane_miscount[j] >= VOT_OUTPUT_PERSIST) {
                p0->ballot_cmd = (azos_u8)(p0->ballot_cmd | bit);
            }
            if (!link && !fcs_pwr_away(&p0->pwr, j)) {
                p0->ballot_link = (azos_u8)(p0->ballot_link | bit);
            } else if ((azos_u32)p0->link_good[j] >= VOT_LINK_CONFIRM) {
                p0->ballot_link = (azos_u8)(p0->ballot_link & (azos_u8)~bit);
            } else {
                /* healthy again, not yet confirmed (or away): the ballot stays as it is */
            }
        }
    }
    p0->vote_out = (azos_u8)(p0->ballot_cmd | p0->ballot_link);
    p0->own_cmd.vote_out = p0->vote_out;

    for (j = 0u; j < HAL_LANES; j++) {
        azos_u8 votes = 0u;
        for (k = 0u; k < HAL_LANES; k++) {
            azos_u8 ballot = (k == l->lane) ? p0->vote_out : p0->rx_cmd[k].vote_out;
            if ((k != j) && p0->cmd_fresh[k] && ((ballot & (azos_u8)(1u << j)) != 0u)) {
                votes++;
            }
        }
        if (votes >= VOT_BALLOTS_OUT) {
            p0->voted_out = (azos_u8)(p0->voted_out | (1u << j));
        }
    }
}

/**
 * @brief Decide whether this lane's outputs are engaged.
 *
 * @llr LLR-FCS-ENG-001 An accepted FCC reset (a new reset count from P2) shall clear this
 *      lane's latched faults, its vote-outs (its ballots for a command and for a link), voted-out
 *      lanes and miscompare counters, the records of messages and control-law inputs found not
 *      finite, and start the re-engagement agreement count.
 * @llr LLR-FCS-ENG-002 This lane shall latch a self-detected fault when its own command
 *      miscompares with the vote as in LLR-FCS-MON-002 or is not finite as in LLR-FCS-MON-430
 *      for VOT_OUTPUT_PERSIST frames, when an input of its control law has not been finite for
 *      VOT_OUTPUT_PERSIST consecutive frames (LLR-FCS-CTL-430), when it is voted out, or when the
 *      output wrap-around fault is set.
 * @llr LLR-FCS-ENG-003 The lane shall be engaged only when its state is OPERATE, the power-up
 *      BIT passed, no self-detected fault is latched, the IBIT engage test is not active and,
 *      after a reset or start, its command has agreed with the vote (within VOT_OUTPUT_THRESHOLD)
 *      for VOT_REENGAGE_FRAMES (1 s, 160) frames or no other lane is engaged.
 * @llr LLR-FCS-ENG-004 A latched self-detected fault shall set the lane state to FAILED; an
 *      FCC reset with the power-up BIT passed shall set it back to OPERATE. A lane in PBIT shall
 *      change to OPERATE when the power-up BIT passes and to FAILED when it fails.
 * @llr LLR-FCS-ENG-801 While this lane has shut down for loss of its supply (fcs_pwr_down), its
 *      state shall be OFF and it shall not be engaged. When its supply is back before its
 *      hold-up ended, the state shall go from OFF to PBIT (and on as LLR-FCS-ENG-004) and the
 *      re-engagement agreement count shall start again, so that the lane re-engages by itself
 *      only as LLR-FCS-ENG-003.
 * @llr LLR-FCS-ENG-811 While an own MCE channel is in backup mode (the backup control unit flies
 *      the aircraft) the lane shall not be engaged; its state shall stay as it is.
 * @trace HLR-FCS-003, HLR-FCS-016, HLR-FCS-018, HLR-FCS-272, HLR-FCS-274, HLR-FCS-279, HLR-FCS-430,
 *        HLR-FCS-432
 */
static void decide_engage(fcs_lane_t *l)
{
    fcs_p0_t *p0 = &l->p0;
    azos_u8 me = (azos_u8)(1u << l->lane);
    azos_bool others_engaged = ((p0->engaged_mask & (azos_u8)~me) != 0u);

    if (p0->health.reset_count != p0->reset_seen) {
        p0->reset_seen = p0->health.reset_count;
        p0->own_fault = false;
        p0->wrap_fault = false;
        p0->vote_out = 0u;
        p0->ballot_cmd = 0u;
        p0->ballot_link = 0u;
        p0->voted_out = 0u;
        p0->cmd_nan_seen = 0u;
        p0->in_nan_seen = 0u;
        p0->in_nan_count = 0u;
        (void)memset(p0->lane_miscount, 0, sizeof(p0->lane_miscount));
        (void)memset(p0->wrap_count, 0, sizeof(p0->wrap_count));
        p0->agree_count = 0u;
        if (p0->health.pbit == (azos_u8)BIT_PASS) {
            p0->state = LS_OPERATE;
        }
    }
    if ((p0->state == LS_OFF) && !fcs_pwr_down(&p0->pwr)) {
        p0->state = LS_PBIT;
        p0->agree_count = 0u;
    }
    if ((p0->lane_miscount[l->lane] >= VOT_OUTPUT_PERSIST) || (p0->in_nan_count >= VOT_OUTPUT_PERSIST) ||
        ((p0->voted_out & me) != 0u) || p0->wrap_fault) {
        p0->own_fault = true;
    }
    if (p0->own_fault) {
        p0->state = LS_FAILED;
    }
    if ((p0->state == LS_PBIT) && (p0->health.pbit == (azos_u8)BIT_PASS)) {
        p0->state = LS_OPERATE;
    } else if ((p0->state == LS_PBIT) && (p0->health.pbit == (azos_u8)BIT_FAIL)) {
        p0->state = LS_FAILED;
    } else {
        /* no change */
    }

    if (p0->miscompare[l->lane] <= VOT_OUTPUT_THRESHOLD) {
        if (p0->agree_count < AZOS_U16_MAX) {
            p0->agree_count++;
        }
    } else {
        p0->agree_count = 0u;
    }
    p0->engaged = (p0->state == LS_OPERATE) && (p0->health.pbit == (azos_u8)BIT_PASS) &&
                  !p0->own_fault && !p0->health.force_disengage &&
                  ((p0->engaged || (p0->agree_count >= VOT_REENGAGE_FRAMES)) || !others_engaged);
    if (fcs_pwr_down(&p0->pwr)) {
        p0->state = LS_OFF;
        p0->engaged = false;
    }
    if (p0->act.backup) {
        p0->engaged = false;
    }
}

/**
 * @brief Check this lane's output stage by reading back its drive.
 *
 * @llr LLR-FCS-WRP-001 While engaged, the lane shall compare each servo drive read back through the
 *      HAL with the command it sent in the previous frame; a difference above VOT_WRAP_THRESHOLD
 *      (0.05) for VOT_WRAP_PERSIST (30 ms, 5) consecutive frames on any servo shall set the
 *      wrap-around fault.
 * @trace HLR-FCS-016
 */
static void check_wrap(fcs_lane_t *l)
{
    fcs_p0_t *p0 = &l->p0;
    hal_act_fb_t fb;
    azos_u8 a;
    if (p0->engaged && (l->hal->ops->act_fb_read(l->hal->ctx, &fb) == HAL_OK)) {
        for (a = 0u; a < HAL_ACTS; a++) {
            if (fcs_absf(fb.wrap[a] - p0->last_cmd[a]) > VOT_WRAP_THRESHOLD) {
                if (p0->wrap_count[a] < AZOS_U8_MAX) {
                    p0->wrap_count[a]++;
                }
                if (p0->wrap_count[a] >= VOT_WRAP_PERSIST) {
                    p0->wrap_fault = true;
                }
            } else {
                p0->wrap_count[a] = 0u;
            }
        }
    }
}

/**
 * @brief Whether a lane's radar altimeter is out of range, not failed.
 *
 * @llr LLR-FCS-OUT-136 ra_out_of_range shall return true when the lane's sensor message is fresh
 *      with FCS_CCDL_RA_NCD set (no computed data) and the navigation solution allows the radar to
 *      be out of range (ra_oor, LLR-FCS-NAV-136); a radar that reports a failure, a stale one, or
 *      one without data while another tracks below FNP_RA_OOR_MIN or on the ground is not out of
 *      range.
 * @trace HLR-FCS-136, HLR-FCS-350
 */
static azos_bool ra_out_of_range(const fcs_p0_t *p0, azos_u8 lane)
{
    return p0->sens_fresh[lane] && ((p0->rx_sens[lane].valid & (azos_u16)FCS_CCDL_RA_NCD) != 0u) &&
           p0->nav.ra_oor;
}

/**
 * @brief Publish P0 data to the other partitions.
 *
 * @llr LLR-FCS-OUT-005 The output process shall write the engine-control input, the FCS status
 *      for fault management (including the latched sensor and input failures and the tactile
 *      cue faults) and the P0 telemetry to their sampling ports every frame.
 * @llr LLR-FCS-OUT-101 The FCS status shall report a lane's group invalid now when its fresh
 *      message has the valid bit clear, and invalid (for fault reporting) once that has persisted
 *      for the group's time (fcs_cond_invalid); it shall carry this lane's conditioning
 *      detections, the navigation detections and the air temperature probe miscompares.
 * @llr LLR-FCS-OUT-137 The FCS status shall report a lane's radar altimeter that is out of range
 *      (ra_out_of_range) neither invalid now nor invalid, and the radar altimeter group usable
 *      while the voted group is valid or at least one lane's radar altimeter is out of range.
 * @llr LLR-FCS-OUT-352 The FCS status shall carry the lanes whose radar altimeter has no track
 *      low down (fcs_nav_t::ra_nt, LLR-FCS-NAV-352).
 * @llr LLR-FCS-OUT-601 The FCS status and the P0 telemetry shall carry the actuator view of
 *      fcs_act_pack_view.
 * @llr LLR-FCS-OUT-201 The FCS status shall carry the flight-management faults and the P0
 *      telemetry the flight-management telemetry, with the reason of LLR-FCS-MOD-203 why the FMS
 *      mode is not engaged.
 * @llr LLR-FCS-OUT-603 The FCS status shall carry the rejected-message indications of every
 *      CCDL link and channel.
 * @llr LLR-FCS-OUT-241 The engine-control input shall carry the idle request of the automatic
 *      autorotative landing; the FCS status and the P0 telemetry shall carry the tail rotor
 *      drive flags, and the telemetry the stage of the autorotative landing.
 * @llr LLR-FCS-OUT-811 The FCS status and the P0 telemetry shall carry whether an own MCE channel
 *      is in backup mode and whether one hears the backup control unit; the FCS status also
 *      whether an own channel has a fresh status.
 * @llr LLR-FCS-OUT-801 The FCS status and the P0 telemetry shall carry the supply voltage of each
 *      lane from its fresh sensor message (0 and not fresh otherwise), this lane's supply state,
 *      the number of supply interrupts it rode through, and the lanes away after announcing
 *      their power-down; the FCS status also the length of the last interrupt and each lane's
 *      rejoins.
 * @llr LLR-FCS-OUT-433 The FCS status shall carry this lane's ballot (the lanes it votes failed
 *      now), the lanes whose message was found not finite and the first control-law input found
 *      not finite since the last FCC reset (LLR-FCS-OUT-432, LLR-FCS-CTL-430).
 * @llr LLR-FCS-OUT-240 The P0 telemetry shall carry the navigation solution with the lateral
 *      specific force, the estimated sideslip with its validity and the sideslip measured from
 *      the side-force balance (slip indication).
 * @trace HLR-FCS-001, HLR-FCS-090, HLR-FCS-103, HLR-FCS-112, HLR-FCS-131, HLR-FCS-132,
 *        HLR-FCS-136, HLR-FCS-184, HLR-FCS-197, HLR-FCS-211, HLR-FCS-216, HLR-FCS-245, HLR-FCS-270, HLR-FCS-278,
 *        HLR-FCS-232, HLR-FCS-239, HLR-FCS-279, HLR-FCS-280, HLR-FCS-352, HLR-FCS-430, HLR-FCS-431,
 *        HLR-FCS-432
 */
static void publish(fcs_lane_t *l)
{
    fcs_p0_t *p0 = &l->p0;
    msg_fcs_to_eng_t e;
    msg_fcs_status_t s;
    msg_tlm_fcs_t t;
    azos_u8 i;
    azos_u8 j;

    (void)memset(&e, 0, sizeof(e));
    e.eng[0] = p0->v.eng[0];
    e.eng[1] = p0->v.eng[1];
    e.eng_ok[0] = p0->v.ok[SG_ENG1];
    e.eng_ok[1] = p0->v.ok[SG_ENG2];
    e.eng_sw[0] = p0->v.eng_sw[0];
    e.eng_sw[1] = p0->v.eng_sw[1];
    e.nr = p0->v.nr;
    e.nr_ok = p0->v.ok[SG_NR];
    e.coll = p0->claw_out.axis[AXIS_COLL];
    e.on_ground = p0->v.wow;
    e.phase = (azos_u8)p0->phase;
    e.idle_req = p0->tail.idle;
    (void)azos_sampling_write(l->os, PORT_FCS_TO_ENG, &e, (azos_u16)sizeof(e));

    (void)memset(&s, 0, sizeof(s));
    s.seq = p0->seq;
    s.lane = l->lane;
    s.phase = (azos_u8)p0->phase;
    s.law = (azos_u8)p0->law;
    s.law_active = (azos_u8)p0->guid.law;
    s.ap = p0->ap;
    s.ap_disc = (p0->ap_disc_timer > 0u);
    (void)memcpy(s.in_failed, p0->in_failed, sizeof(s.in_failed));
    for (i = 0u; i < (azos_u8)SG_COUNT; i++) {
        s.sens_failed[i] = p0->sens_failed[i];
        s.group_ok[i] = p0->v.ok[i];
        for (j = 0u; j < HAL_LANES; j++) {
            azos_bool invalid = p0->sens_fresh[j] && ((p0->rx_sens[j].valid & (azos_u16)(1u << i)) == 0u);
            if ((i == (azos_u8)SG_RADALT) && invalid && ra_out_of_range(p0, j)) {
                invalid = false;
                s.group_ok[i] = true;
            }
            if (invalid) {
                s.sens_invalid_now[i] = (azos_u8)(s.sens_invalid_now[i] | (1u << j));
            }
            if (fcs_cond_invalid(p0, i, j, invalid)) {
                s.sens_invalid[i] = (azos_u8)(s.sens_invalid[i] | (1u << j));
            }
        }
    }
    s.ccdl_ok = p0->ccdl_ok;
    s.engaged = p0->engaged_mask;
    s.voted_out = p0->voted_out;
    for (j = 0u; j < HAL_LANES; j++) {
        s.lane_states[j] = p0->cmd_fresh[j] ? p0->rx_cmd[j].state : (azos_u8)LS_OFF;
    }
    s.own_wrap_fault = p0->wrap_fault;
    s.own_miscompare = (p0->lane_miscount[l->lane] >= VOT_OUTPUT_PERSIST);
    s.ballot = p0->vote_out;
    s.cmd_nan = p0->cmd_nan_seen;
    s.in_nan = p0->in_nan_seen;
    for (i = 0u; i < HAL_ACTS; i++) {
        s.act_err[i] = p0->v.act_pos[i] - p0->servo_voted[i];
        s.act_pos[i] = p0->v.act_pos[i];
    }
    s.lvdt_ok = p0->v.ok[SG_LVDT];
    s.cue_fault = p0->cue.fault;
    s.hyd[0] = p0->v.hyd[0];
    s.hyd[1] = p0->v.hyd[1];
    s.bus_volts = p0->v.bus_volts;
    for (j = 0u; j < HAL_LANES; j++) {
        if (p0->sens_fresh[j]) {
            s.bus_lane[j] = p0->rx_sens[j].bus_volts;
            s.bus_fresh = (azos_u8)(s.bus_fresh | (1u << j));
        }
        s.pwr_rejoins[j] = p0->pwr.rejoins[j];
    }
    s.pwr_state = p0->pwr.state;
    s.pwr_away = p0->pwr.away;
    s.pwr_interrupts = p0->pwr.interrupts;
    s.pwr_last_frames = p0->pwr.last_frames;
    s.backup_active = p0->act.backup;
    s.backup_link = p0->act.bk_link;
    s.backup_known = p0->act.bk_known;
    s.nr = p0->v.nr;
    s.on_ground = p0->v.wow;
    s.maint_sw = p0->v.maint_sw;
    s.eng_sw[0] = p0->v.eng_sw[0];
    s.eng_sw[1] = p0->v.eng_sw[1];
    s.buttons = p0->v.buttons;
    s.inc = p0->v.inc;
    s.inc_ok = p0->v.ok[SG_INCEPT];
    s.cond_faults = p0->cond.faults;
    s.nav_faults = p0->navf.faults;
    s.ra_notrack = p0->nav.ra_nt;
    s.tat_miscompare = p0->navf.tat_bad;
    fcs_act_pack_view(&p0->act, s.act);
    s.fms = p0->fms.flt;
    s.tail = p0->tail.flags;
    s.vis = p0->vis.flt;
    (void)memcpy(s.ccdl_rej, p0->ccdl_rej, sizeof(s.ccdl_rej));
    (void)azos_sampling_write(l->os, PORT_FCS_STATUS, &s, (azos_u16)sizeof(s));

    (void)memset(&t, 0, sizeof(t));
    t.phase = (azos_u8)p0->phase;
    t.law = (azos_u8)p0->guid.law;
    t.pitch_mode = (azos_u8)p0->guid.pitch_mode;
    t.roll_mode = (azos_u8)p0->guid.roll_mode;
    t.yaw_mode = (azos_u8)p0->guid.yaw_mode;
    t.heave_mode = (azos_u8)p0->guid.heave_mode;
    t.ap = p0->ap;
    t.lane_state = (azos_u8)p0->state;
    t.engaged = p0->engaged_mask;
    t.voted_out = p0->voted_out;
    t.ccdl_ok = p0->ccdl_ok;
    t.hover_phase = p0->hover_phase;
    t.tail = p0->tail.flags;
    t.arl_stage = p0->arl.stage;
    t.nav = p0->nav;
    t.pilot = p0->v.inc;
    t.theta_cmd = p0->guid.theta_cmd;
    t.phi_cmd = p0->guid.phi_cmd;
    t.psi_ref = p0->guid.psi_ref;
    t.hdot_cmd = p0->guid.hdot_cmd;
    t.vx_cmd = p0->guid.vx_cmd;
    t.vy_cmd = p0->guid.vy_cmd;
    t.alt_ref = p0->guid.alt_ref;
    for (i = 0u; i < AXIS_COUNT; i++) {
        t.axis[i] = p0->claw_out.axis[i];
    }
    for (i = 0u; i < HAL_ACTS; i++) {
        t.servo_voted[i] = p0->servo_voted[i];
        for (j = 0u; j < HAL_LANES; j++) {
            t.servo_lane[j][i] = p0->servo_lane[j][i];
        }
    }
    for (j = 0u; j < HAL_LANES; j++) {
        t.miscompare[j] = p0->miscompare[j];
    }
    for (i = 0u; i < SEL_COUNT; i++) {
        t.sel[i] = p0->v.sel[i];
    }
    for (i = 0u; i < (azos_u8)SG_COUNT; i++) {
        t.sens_failed[i] = p0->sens_failed[i];
    }
    fcs_act_pack_view(&p0->act, t.act);
    t.fms = p0->fms.tlm;
    t.fms.why = p0->fms_why;
    for (j = 0u; j < HAL_LANES; j++) {
        t.bus_lane[j] = s.bus_lane[j];
    }
    t.pwr_state = p0->pwr.state;
    t.pwr_away = p0->pwr.away;
    t.pwr_interrupts = p0->pwr.interrupts;
    t.backup = (azos_u8)((p0->act.backup ? 1u : 0u) | (p0->act.bk_link ? FCS_TLM_BACKUP_LINK : 0u));
    fcs_vis_tlm(&p0->vis, &t.vis);
    (void)azos_sampling_write(l->os, PORT_TLM_FCS, &t, (azos_u16)sizeof(t));
}

/**
 * @brief Make the control law's integrators match the measured servo positions.
 *
 * @llr LLR-FCS-OUT-008 With no lane engaged in flight and valid servo positions, the control-law
 *      integrators shall be set from the voted servo positions decoded through the inverse of
 *      the mixing of LLR-FCS-CLA-011: heave = collective, pitch = -longitudinal, roll = lateral,
 *      yaw = pedal minus the collective feedforward (bumpless engagement).
 * @trace HLR-FCS-017, HLR-FCS-018
 */
static void track_servos(fcs_p0_t *p0)
{
    const azos_f32 *s = p0->v.act_pos;
    azos_f32 z0 = UTL_HALF * (s[HAL_ACT_LEFT] + s[HAL_ACT_RIGHT]);
    azos_f32 coll = fcs_clamp(((z0 / CLAW_MIX_COLL) + 1.0f) / CLAW_COLL_SCALE, 0.0f, 1.0f);
    azos_f32 integ[INT_COUNT];
    integ[INT_PITCH] = -fcs_clamp((z0 - s[HAL_ACT_FWD]) / CLAW_MIX_CYC, -1.0f, 1.0f);
    /* left minus right is the lateral axis times the cyclic travel of both servos */
    integ[INT_ROLL] =
        fcs_clamp((s[HAL_ACT_LEFT] - s[HAL_ACT_RIGHT]) / (CLAW_MIX_CYC + CLAW_MIX_CYC), -1.0f, 1.0f);
    integ[INT_YAW] =
        fcs_clamp(s[HAL_ACT_TAIL] + (CLAW_KPED_FF * (coll - CLAW_COLL_MID)), -1.0f, 1.0f);
    integ[INT_HEAVE] = coll;
    p0->claw->equalize(p0->claw_state, integ);
}

/**
 * @brief Bring a disengaged lane's guidance into step with the engaged lanes.
 *
 * @llr LLR-FCS-OUT-009 While this lane is not engaged and at least two other lanes' commands
 *      take part in the output vote, each guidance state of the command message (GEQ_*) shall
 *      be set to the value vote of those lanes' states, the heading reference voted as an angle
 *      and the position-hold reference as a position (fcs_geo_vote),
 *      so that a restarted lane computes the same command before it re-engages.
 * @llr LLR-FCS-OUT-102 In the same way, each slow navigation state (GEQ_RA_GROUND, GEQ_BARO_BIAS,
 *      GEQ_WIND_N, GEQ_WIND_E) shall be set to the value vote of those lanes' states once this
 *      lane has started that estimate itself (its ground elevation, barometric bias or wind
 *      estimate held), so that a restarted lane does not wait for its 30 to 60 s time constants.
 * @trace HLR-FCS-016, HLR-FCS-018, HLR-FCS-114, HLR-FCS-253
 */
static void equalize_guidance(fcs_lane_t *l, const azos_bool use[HAL_LANES])
{
    fcs_p0_t *p0 = &l->p0;
    azos_f32 g[GEQ_COUNT];
    hal_geo_t ref[HAL_LANES];
    azos_u8 k;
    azos_u8 j;
    azos_u8 n = 0u;

    for (k = 0u; k < (azos_u8)GEQ_COUNT; k++) {
        azos_f32 col[HAL_LANES];
        for (j = 0u; j < HAL_LANES; j++) {
            col[j] = p0->rx_cmd[j].guid[k];
        }
        g[k] = fcs_vote_value(col, use, (k == (azos_u8)GEQ_PSI_REF), &n);
    }
    for (j = 0u; j < HAL_LANES; j++) {
        ref[j] = p0->rx_cmd[j].pos_ref;
    }
    if (n >= VOT_EQUALIZE_MIN) {
        p0->vx_int = g[GEQ_VX_INT];
        p0->vy_int = g[GEQ_VY_INT];
        p0->guid.vx_cmd = g[GEQ_VX_CMD];
        p0->guid.vy_cmd = g[GEQ_VY_CMD];
        p0->pos_ref = fcs_geo_vote(ref, use, NULL);
        p0->alt_ref = g[GEQ_ALT_REF];
        p0->psi_ref = g[GEQ_PSI_REF];
        p0->spd_ref = g[GEQ_SPD_REF];
        if (p0->navf.ra_init) {
            p0->navf.ra_ground = g[GEQ_RA_GROUND];
        }
        if (p0->navf.baro_init) {
            p0->navf.baro_bias = g[GEQ_BARO_BIAS];
        }
        if (p0->navf.wind_init) {
            p0->navf.wind_n = g[GEQ_WIND_N];
            p0->navf.wind_e = g[GEQ_WIND_E];
        }
    }
}

/**
 * @brief Vote outputs, monitor lanes, drive the servos and publish.
 *
 * @llr LLR-FCS-OUT-006 The output process shall read its ports, check the output wrap-around,
 *      vote the commands, monitor the lanes, decide the engagement and then write the HAL
 *      servo command: the voted command when engaged (the rigging command when rigging is
 *      active), with the engage relay closed only when engaged, and the auxiliary pump as
 *      requested by P2, and then drive the tactile cues (LLR-FCS-CUE-024).
 * @llr LLR-FCS-OUT-007 After an accepted vote, this lane's control law shall be equalised to
 *      the value vote of the integrators of the lanes that took part.
 * @llr LLR-FCS-OUT-602 Before the servo command is written, the actuator-bus commands shall be
 *      built by fcs_act_output (engagement, P2 commands, CCDL messages, hydraulic pressures),
 *      and the command the wrap-around monitor reads back shall be each actuator's actuator-bus
 *      position command.
 * @trace HLR-FCS-014, HLR-FCS-016, HLR-FCS-017, HLR-FCS-018, HLR-FCS-082, HLR-FCS-170, HLR-FCS-185, HLR-FCS-195
 */
void fcs_proc_output(void *arg)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_p0_t *p0 = &l->p0;
    hal_act_cmd_t cmd;
    azos_bool use[HAL_LANES];
    azos_u8 a;
    azos_u8 j;

    read_ports(l);
    check_wrap(l);
    vote_outputs(l, use);
    monitor_lanes(l, use);
    decide_engage(l);

    (void)memset(&cmd, 0, sizeof(cmd));
    for (a = 0u; a < HAL_ACTS; a++) {
        azos_f32 c = p0->servo_voted[a];
        if (p0->health.rig_active) {
            c = p0->health.rig[a];
        }
        cmd.pos[a] = fcs_clamp(c, -1.0f, 1.0f);
        p0->last_cmd[a] = cmd.pos[a];
    }
    cmd.engage = p0->engaged;
    cmd.aux_pump = p0->health.aux_pump;
    fcs_act_output(&p0->act, l->lane, p0->engaged, &p0->health, p0->rx_cmd, p0->cmd_fresh, p0->v.hyd, &cmd);
    for (a = 0u; a < HAL_ACTS; a++) {
        p0->last_cmd[a] = cmd.mce[a].pos; /* the wrap-around reads back the actuator-bus command */
    }
    (void)l->hal->ops->act_write(l->hal->ctx, &cmd);
    fcs_cue_output(l, use);

    {
        azos_f32 integ[INT_COUNT];
        azos_u8 k;
        azos_u8 n = 0u;
        for (k = 0u; k < INT_COUNT; k++) {
            azos_f32 col[HAL_LANES];
            for (j = 0u; j < HAL_LANES; j++) {
                col[j] = p0->rx_cmd[j].integ[k];
            }
            integ[k] = fcs_vote_value(col, use, false, &n);
        }
        if (n >= VOT_EQUALIZE_MIN) {
            p0->claw->equalize(p0->claw_state, integ);
            if (!p0->engaged) {
                equalize_guidance(l, use);
            }
        } else if ((n == 0u) && p0->v.ok[SG_LVDT] && !p0->v.wow) {
            track_servos(p0);
        } else {
            /* single lane: nothing to equalise with */
        }
    }
    publish(l);
}
