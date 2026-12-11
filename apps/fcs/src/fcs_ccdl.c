/**
 * @file fcs_ccdl.c
 * @brief Cross-channel data link messages: byte-wise, versioned layout with a CRC-32. See
 *        fcs_ccdl.h and docs/icd/avionics-buses.md (section "CCDL messages").
 *
 * Every message is: version, type, sending lane, lane state (one byte each), sequence number
 * (4 bytes), the payload of its type, then the CRC-32 of all the bytes before it. Every multi-byte
 * field is little-endian; values are IEEE-754 single precision, positions are pairs of signed
 * 32-bit position codes (hal_geo_t). A receiver checks, in this order,
 * the length, the CRC, the version, the type and the lane, and reports the first failure.
 */
#include "fcs_ccdl.h"

#include "fcs_ser.h"

AZOS_STATIC_ASSERT(FCS_CCDL_SENS_BYTES <= HAL_CCDL_MAX, ccdl_sensor_message_fits);
AZOS_STATIC_ASSERT(FCS_CCDL_CMD_BYTES <= HAL_CCDL_MAX, ccdl_command_message_fits);
AZOS_STATIC_ASSERT(sizeof(((ccdl_sensor_msg_t *)0)->sel) == (FCS_CCDL_SEL_N * sizeof(azos_f32)), ccdl_sel_count);
AZOS_STATIC_ASSERT(sizeof(((ccdl_cmd_msg_t *)0)->integ) == (FCS_CCDL_INTEG_N * sizeof(azos_f32)), ccdl_integ_count);

/**
 * @brief Write the common header.
 *
 * @llr LLR-FCS-CCD-010 put_header shall write FCS_CCDL_VERSION, the message type, the lane, the
 *      lane state and the sequence number (4 bytes, little-endian).
 * @trace HLR-FCS-210
 */
static void put_header(fcs_wr_t *w, azos_u8 type, azos_u8 lane, azos_u8 state, azos_u32 seq)
{
    fcs_wr_u8(w, FCS_CCDL_VERSION);
    fcs_wr_u8(w, type);
    fcs_wr_u8(w, lane);
    fcs_wr_u8(w, state);
    fcs_wr_u32(w, seq);
}

/**
 * @brief Check a received message before decoding it.
 *
 * @llr LLR-FCS-CCD-011 check_frame shall return, in this order: FCS_CCDL_E_LENGTH when the
 *      length differs from the message size of the channel; FCS_CCDL_E_CRC when the CRC-32
 *      trailer does not match (fcs_crc_ok); FCS_CCDL_E_VERSION when byte 0 is not
 *      FCS_CCDL_VERSION; FCS_CCDL_E_TYPE when byte 1 is not the channel's type; FCS_CCDL_E_LANE
 *      when byte 2 is not the sending lane; otherwise FCS_CCDL_OK.
 * @trace HLR-FCS-211
 */
static fcs_ccdl_result_t check_frame(const azos_u8 *b, azos_u16 len, azos_u16 size, azos_u8 type, azos_u8 from)
{
    fcs_ccdl_result_t r = FCS_CCDL_OK;
    if ((b == NULL) || (len != size)) {
        r = FCS_CCDL_E_LENGTH;
    } else if (!fcs_crc_ok(b, len)) {
        r = FCS_CCDL_E_CRC;
    } else if (b[FCS_CCDL_OFF_VERSION] != FCS_CCDL_VERSION) {
        r = FCS_CCDL_E_VERSION;
    } else if (b[FCS_CCDL_OFF_TYPE] != type) {
        r = FCS_CCDL_E_TYPE;
    } else if (b[FCS_CCDL_OFF_LANE] != from) {
        r = FCS_CCDL_E_LANE;
    } else {
        /* accepted */
    }
    return r;
}

/**
 * @brief Serialise a lane sensor message.
 *
 * @llr LLR-FCS-CCD-012 fcs_ccdl_sens_encode shall write the header (type FCS_CCDL_TYPE_SENSORS),
 *      then the validity word; the IMU rates, specific forces and temperature, status word and
 *      self-test result; AHRS roll, pitch and heading; air data (airspeed, pressure altitude and
 *      rate, total and static pressures, air temperature, pitot and probe heater currents); radar
 *      height; GNSS latitude and longitude (position codes, signed 32-bit), altitude, velocity and
 *      magnetic variation; the four inceptors; rotor speed; each engine's N1, TOT,
 *      torque and oil pressure; the magnetic field; the servo positions; the hydraulic pressures;
 *      the bus voltage; the three cockpit selections (heading, altitude, speed) and the selected
 *      waypoint (latitude and longitude codes); the buttons; weight on wheels, the engine
 *      switches, maintenance and direct-law switches, rotor brake lever, raw flags and route status (one byte each);
 *      the route upload number and CRC; then the CRC-32. It shall return the length written,
 *      FCS_CCDL_SENS_BYTES.
 * @trace HLR-FCS-210, HLR-FCS-253
 */
azos_u16 fcs_ccdl_sens_encode(const ccdl_sensor_msg_t *m, azos_u8 out[FCS_CCDL_SENS_BYTES])
{
    fcs_wr_t w;
    azos_u16 i;
    fcs_wr_init(&w, out, (azos_u16)FCS_CCDL_SENS_BYTES);
    put_header(&w, FCS_CCDL_TYPE_SENSORS, m->lane, m->state, m->seq);
    fcs_wr_u16(&w, m->valid);
    fcs_wr_f32(&w, m->imu.p);
    fcs_wr_f32(&w, m->imu.q);
    fcs_wr_f32(&w, m->imu.r);
    fcs_wr_f32(&w, m->imu.ax);
    fcs_wr_f32(&w, m->imu.ay);
    fcs_wr_f32(&w, m->imu.az);
    fcs_wr_f32(&w, m->imu.temp);
    fcs_wr_u16(&w, m->imu.status);
    fcs_wr_u8(&w, m->imu.self_test);
    fcs_wr_f32(&w, m->ahrs.phi);
    fcs_wr_f32(&w, m->ahrs.theta);
    fcs_wr_f32(&w, m->ahrs.psi);
    fcs_wr_f32(&w, m->air.ias);
    fcs_wr_f32(&w, m->air.baro_alt);
    fcs_wr_f32(&w, m->air.baro_rate);
    fcs_wr_f32(&w, m->air.p_total);
    fcs_wr_f32(&w, m->air.p_static);
    fcs_wr_f32(&w, m->air.tat);
    fcs_wr_f32(&w, m->air.pitot_heat_a);
    fcs_wr_f32(&w, m->air.tat_heat_a);
    fcs_wr_f32(&w, m->radalt.height);
    fcs_wr_s32(&w, m->gnss.pos.lat);
    fcs_wr_s32(&w, m->gnss.pos.lon);
    fcs_wr_f32(&w, m->gnss.alt);
    fcs_wr_f32(&w, m->gnss.vel_n);
    fcs_wr_f32(&w, m->gnss.vel_e);
    fcs_wr_f32(&w, m->gnss.vel_d);
    fcs_wr_f32(&w, m->gnss.mag_var);
    fcs_wr_f32(&w, m->inc.lon);
    fcs_wr_f32(&w, m->inc.lat);
    fcs_wr_f32(&w, m->inc.coll);
    fcs_wr_f32(&w, m->inc.ped);
    fcs_wr_f32(&w, m->rotor.nr);
    for (i = 0u; i < (azos_u16)HAL_ENGINES; i++) {
        fcs_wr_f32(&w, m->eng[i].n1);
        fcs_wr_f32(&w, m->eng[i].tot);
        fcs_wr_f32(&w, m->eng[i].torque);
        fcs_wr_f32(&w, m->eng[i].oil_press);
    }
    fcs_wr_f32(&w, m->mag.bx);
    fcs_wr_f32(&w, m->mag.by);
    fcs_wr_f32(&w, m->mag.bz);
    fcs_wr_f32s(&w, m->act_pos, (azos_u16)HAL_ACTS);
    fcs_wr_f32s(&w, m->hyd, (azos_u16)HAL_HYD);
    fcs_wr_f32(&w, m->bus_volts);
    fcs_wr_f32s(&w, m->sel, (azos_u16)FCS_CCDL_SEL_N);
    fcs_wr_s32(&w, m->wp.lat);
    fcs_wr_s32(&w, m->wp.lon);
    fcs_wr_u32(&w, m->buttons);
    fcs_wr_u8(&w, m->wow);
    for (i = 0u; i < (azos_u16)HAL_ENGINES; i++) {
        fcs_wr_u8(&w, m->eng_sw[i]);
    }
    fcs_wr_u8(&w, m->maint_sw);
    fcs_wr_u8(&w, m->direct_sw);
    fcs_wr_u8(&w, m->rbrk_sw);
    fcs_wr_u8(&w, m->raw_ok);
    fcs_wr_u8(&w, m->route_stat);
    fcs_wr_u32(&w, m->route_id);
    fcs_wr_u32(&w, m->route_crc);
    fcs_wr_crc(&w);
    return w.n;
}

/**
 * @brief Check and deserialise a lane sensor message.
 *
 * @llr LLR-FCS-CCD-013 fcs_ccdl_sens_decode shall check the message (check_frame with
 *      FCS_CCDL_SENS_BYTES and FCS_CCDL_TYPE_SENSORS) and, when it passes, read every field in the
 *      order of LLR-FCS-CCD-012 into the message; it shall leave the message unchanged otherwise
 *      and return the check result.
 * @trace HLR-FCS-210, HLR-FCS-211
 */
fcs_ccdl_result_t fcs_ccdl_sens_decode(const azos_u8 *b, azos_u16 len, azos_u8 from, ccdl_sensor_msg_t *m)
{
    fcs_ccdl_result_t res = check_frame(b, len, (azos_u16)FCS_CCDL_SENS_BYTES, FCS_CCDL_TYPE_SENSORS, from);
    if (res == FCS_CCDL_OK) {
        fcs_rd_t r;
        azos_u16 i;
        fcs_rd_init(&r, b, len);
        (void)fcs_rd_u8(&r); /* version, checked */
        (void)fcs_rd_u8(&r); /* type, checked */
        m->lane = fcs_rd_u8(&r);
        m->state = fcs_rd_u8(&r);
        m->seq = fcs_rd_u32(&r);
        m->valid = fcs_rd_u16(&r);
        m->imu.p = fcs_rd_f32(&r);
        m->imu.q = fcs_rd_f32(&r);
        m->imu.r = fcs_rd_f32(&r);
        m->imu.ax = fcs_rd_f32(&r);
        m->imu.ay = fcs_rd_f32(&r);
        m->imu.az = fcs_rd_f32(&r);
        m->imu.temp = fcs_rd_f32(&r);
        m->imu.status = fcs_rd_u16(&r);
        m->imu.self_test = fcs_rd_u8(&r);
        m->ahrs.phi = fcs_rd_f32(&r);
        m->ahrs.theta = fcs_rd_f32(&r);
        m->ahrs.psi = fcs_rd_f32(&r);
        m->air.ias = fcs_rd_f32(&r);
        m->air.baro_alt = fcs_rd_f32(&r);
        m->air.baro_rate = fcs_rd_f32(&r);
        m->air.p_total = fcs_rd_f32(&r);
        m->air.p_static = fcs_rd_f32(&r);
        m->air.tat = fcs_rd_f32(&r);
        m->air.pitot_heat_a = fcs_rd_f32(&r);
        m->air.tat_heat_a = fcs_rd_f32(&r);
        m->radalt.height = fcs_rd_f32(&r);
        m->gnss.pos.lat = fcs_rd_s32(&r);
        m->gnss.pos.lon = fcs_rd_s32(&r);
        m->gnss.alt = fcs_rd_f32(&r);
        m->gnss.vel_n = fcs_rd_f32(&r);
        m->gnss.vel_e = fcs_rd_f32(&r);
        m->gnss.vel_d = fcs_rd_f32(&r);
        m->gnss.mag_var = fcs_rd_f32(&r);
        m->inc.lon = fcs_rd_f32(&r);
        m->inc.lat = fcs_rd_f32(&r);
        m->inc.coll = fcs_rd_f32(&r);
        m->inc.ped = fcs_rd_f32(&r);
        m->rotor.nr = fcs_rd_f32(&r);
        for (i = 0u; i < (azos_u16)HAL_ENGINES; i++) {
            m->eng[i].n1 = fcs_rd_f32(&r);
            m->eng[i].tot = fcs_rd_f32(&r);
            m->eng[i].torque = fcs_rd_f32(&r);
            m->eng[i].oil_press = fcs_rd_f32(&r);
        }
        m->mag.bx = fcs_rd_f32(&r);
        m->mag.by = fcs_rd_f32(&r);
        m->mag.bz = fcs_rd_f32(&r);
        fcs_rd_f32s(&r, m->act_pos, (azos_u16)HAL_ACTS);
        fcs_rd_f32s(&r, m->hyd, (azos_u16)HAL_HYD);
        m->bus_volts = fcs_rd_f32(&r);
        fcs_rd_f32s(&r, m->sel, (azos_u16)FCS_CCDL_SEL_N);
        m->wp.lat = fcs_rd_s32(&r);
        m->wp.lon = fcs_rd_s32(&r);
        m->buttons = fcs_rd_u32(&r);
        m->wow = fcs_rd_u8(&r);
        for (i = 0u; i < (azos_u16)HAL_ENGINES; i++) {
            m->eng_sw[i] = fcs_rd_u8(&r);
        }
        m->maint_sw = fcs_rd_u8(&r);
        m->direct_sw = fcs_rd_u8(&r);
        m->rbrk_sw = fcs_rd_u8(&r);
        m->raw_ok = fcs_rd_u8(&r);
        m->route_stat = fcs_rd_u8(&r);
        m->route_id = fcs_rd_u32(&r);
        m->route_crc = fcs_rd_u32(&r);
    }
    return res;
}

/**
 * @brief Serialise a lane command message.
 *
 * @llr LLR-FCS-CCD-014 fcs_ccdl_cmd_encode shall write the header (type FCS_CCDL_TYPE_COMMANDS),
 *      then engaged, vote-out ballot, flight phase and law (one byte each), the autopilot modes
 *      (2 bytes), the servo commands, the control-law integrators, the guidance states (GEQ_*),
 *      the position-hold reference (latitude and longitude codes, signed 32-bit),
 *      the cue sources, flags and soft-stop limit (one byte each), the cue values, the MCE
 *      channel records (FCS_ACT_CCDL_BYTES), the active route upload number and CRC (4 bytes
 *      each), the active path point and the mission phase (one byte each), the latest obstacle
 *      list upload number and CRC (4 bytes each) and its check (one byte), the path CRC (4
 *      bytes), the tail rotor drive flags (one byte), then the CRC-32. It shall return the
 *      length written, FCS_CCDL_CMD_BYTES.
 * @trace HLR-FCS-210, HLR-FCS-212, HLR-FCS-141, HLR-FCS-253, HLR-FCS-231
 */
azos_u16 fcs_ccdl_cmd_encode(const ccdl_cmd_msg_t *m, azos_u8 out[FCS_CCDL_CMD_BYTES])
{
    fcs_wr_t w;
    azos_u16 i;
    fcs_wr_init(&w, out, (azos_u16)FCS_CCDL_CMD_BYTES);
    put_header(&w, FCS_CCDL_TYPE_COMMANDS, m->lane, m->state, m->seq);
    fcs_wr_u8(&w, m->engaged);
    fcs_wr_u8(&w, m->vote_out);
    fcs_wr_u8(&w, m->phase);
    fcs_wr_u8(&w, m->law);
    fcs_wr_u16(&w, m->ap);
    fcs_wr_f32s(&w, m->servo, (azos_u16)HAL_ACTS);
    fcs_wr_f32s(&w, m->integ, (azos_u16)FCS_CCDL_INTEG_N);
    fcs_wr_f32s(&w, m->guid, (azos_u16)GEQ_COUNT);
    fcs_wr_s32(&w, m->pos_ref.lat);
    fcs_wr_s32(&w, m->pos_ref.lon);
    fcs_wr_u8(&w, m->cue_src);
    fcs_wr_u8(&w, m->cue_flags);
    fcs_wr_u8(&w, m->cue_stop);
    fcs_wr_f32s(&w, m->cue, (azos_u16)CUE_V_COUNT);
    for (i = 0u; i < (azos_u16)FCS_ACT_CCDL_BYTES; i++) {
        fcs_wr_u8(&w, m->act[i]);
    }
    fcs_wr_u32(&w, m->fms_route_id);
    fcs_wr_u32(&w, m->fms_route_crc);
    fcs_wr_u8(&w, m->fms_leg);
    fcs_wr_u8(&w, m->fms_phase);
    fcs_wr_u32(&w, m->fms_obst_id);
    fcs_wr_u32(&w, m->fms_obst_crc);
    fcs_wr_u8(&w, m->fms_obst_stat);
    fcs_wr_u32(&w, m->fms_path_crc);
    fcs_wr_u8(&w, m->tail);
    fcs_wr_crc(&w);
    return w.n;
}

/**
 * @brief Check and deserialise a lane command message.
 *
 * @llr LLR-FCS-CCD-015 fcs_ccdl_cmd_decode shall check the message (check_frame with
 *      FCS_CCDL_CMD_BYTES and FCS_CCDL_TYPE_COMMANDS) and, when it passes, read every field in the
 *      order of LLR-FCS-CCD-014 into the message; it shall leave the message unchanged otherwise
 *      and return the check result.
 * @trace HLR-FCS-210, HLR-FCS-211, HLR-FCS-212
 */
fcs_ccdl_result_t fcs_ccdl_cmd_decode(const azos_u8 *b, azos_u16 len, azos_u8 from, ccdl_cmd_msg_t *m)
{
    fcs_ccdl_result_t res = check_frame(b, len, (azos_u16)FCS_CCDL_CMD_BYTES, FCS_CCDL_TYPE_COMMANDS, from);
    if (res == FCS_CCDL_OK) {
        fcs_rd_t r;
        azos_u16 i;
        fcs_rd_init(&r, b, len);
        (void)fcs_rd_u8(&r); /* version, checked */
        (void)fcs_rd_u8(&r); /* type, checked */
        m->lane = fcs_rd_u8(&r);
        m->state = fcs_rd_u8(&r);
        m->seq = fcs_rd_u32(&r);
        m->engaged = fcs_rd_u8(&r);
        m->vote_out = fcs_rd_u8(&r);
        m->phase = fcs_rd_u8(&r);
        m->law = fcs_rd_u8(&r);
        m->ap = fcs_rd_u16(&r);
        fcs_rd_f32s(&r, m->servo, (azos_u16)HAL_ACTS);
        fcs_rd_f32s(&r, m->integ, (azos_u16)FCS_CCDL_INTEG_N);
        fcs_rd_f32s(&r, m->guid, (azos_u16)GEQ_COUNT);
        m->pos_ref.lat = fcs_rd_s32(&r);
        m->pos_ref.lon = fcs_rd_s32(&r);
        m->cue_src = fcs_rd_u8(&r);
        m->cue_flags = fcs_rd_u8(&r);
        m->cue_stop = fcs_rd_u8(&r);
        fcs_rd_f32s(&r, m->cue, (azos_u16)CUE_V_COUNT);
        for (i = 0u; i < (azos_u16)FCS_ACT_CCDL_BYTES; i++) {
            m->act[i] = fcs_rd_u8(&r);
        }
        m->fms_route_id = fcs_rd_u32(&r);
        m->fms_route_crc = fcs_rd_u32(&r);
        m->fms_leg = fcs_rd_u8(&r);
        m->fms_phase = fcs_rd_u8(&r);
        m->fms_obst_id = fcs_rd_u32(&r);
        m->fms_obst_crc = fcs_rd_u32(&r);
        m->fms_obst_stat = fcs_rd_u8(&r);
        m->fms_path_crc = fcs_rd_u32(&r);
        m->tail = fcs_rd_u8(&r);
    }
    return res;
}
