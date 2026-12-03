/**
 * @file vision_unit.c
 * @brief The simulated vision computer (vision_unit.h): its AZOS instance and application, and
 *        the hardware behind its HAL. Test-equipment requirements TE-VIS-*: docs/design/vision.md
 *        section 10.
 */
#include "vision_unit.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "phys_params.h"
#include "vis_icd.h"
#include "world.h"

/* The frame grabber holds the cameras' pictures as the HAL gives them. */
AZOS_STATIC_ASSERT((CAM_W == HAL_VIS_W) && (CAM_H == HAL_VIS_H), svu_picture_size);

/** Command words: `vision <verb> <arg> <mode> <value>`. */
enum { SW_VERB = 1, SW_ARG, SW_MODE, SW_VALUE, SW_MAX };

static const char *const k_link_fault[SVU_LINK_COUNT] = { "ok", "off", "corrupt" };
static const char *const k_nav_fault[SVU_NAV_COUNT] = { "ok", "fail", "hdg" };
static const char *const k_lane[HAL_LANES] = { "a", "b", "c" };
static const char *const k_outcome[] = { "none", "mapped", "camera", "align", "nofix", "place", "lidar" };

/** Maintenance names of the vision faults, by code ("" for a code without a fault). */
#define SVU_FAULT_NAME(name, code, text) [code] = text,
static const char *const k_fault_name[AZOS_U32_BITS] = { VIS_FAULTS_MAINT(SVU_FAULT_NAME) };

/** TE-VIS-L01: find shall return the index of a word in a table, -1 when it is not there. */
static int find(const char *const *table, int n, const char *word)
{
    int i;
    for (i = 0; i < n; i++) {
        if (strcmp(table[i], word) == 0) return i;
    }
    return -1;
}

/* ---- HAL of the unit ------------------------------------------------------------------------ */

/** TE-VIS-L02: calib_read shall give the calibration of a camera from its lens and mounting as
    built (sim_camera_lens), the picture size and the nominal tilt; HAL_E_INVALID when a failure of
    the calibration memory is injected or the camera does not exist. */
static hal_status_t calib_read(void *ctx, azos_u8 eye, hal_vis_calib_t *out)
{
    const world_t *w = (const world_t *)ctx;
    cam_lens_t L;
    int i;
    if (w->vis.calib_fail || eye >= (azos_u8)HAL_VIS_EYES) return HAL_E_INVALID;
    sim_camera_lens((int)eye, &L);
    memset(out, 0, sizeof(*out));
    out->width = (azos_u16)CAM_W;
    out->height = (azos_u16)CAM_H;
    out->fx = (float)L.fx;
    out->fy = (float)L.fy;
    out->cx = (float)L.cx;
    out->cy = (float)L.cy;
    out->k1 = (float)L.k1;
    out->k2 = (float)L.k2;
    out->p1 = (float)L.p1;
    out->p2 = (float)L.p2;
    for (i = 0; i < AX_N; i++) {
        out->pos[i] = (float)L.pos[i];
        out->rot[i] = (float)L.rot[i];
    }
    out->tilt = (float)(CAM_TILT_DEG * PHYS_D2R);
    return HAL_OK;
}

/** TE-VIS-L03: frame_read shall give the frame grabber's newest picture of a camera: when the
    cameras delivered a frame with a picture of it that the grabber does not hold yet, copy it in
    first. The exposure time shall be on the unit's clock (its AZOS time less the time since the
    exposure). HAL_E_INVALID when the cameras are off, the camera gave no picture, or the picture
    was exposed before the unit started. */
static hal_status_t frame_read(void *ctx, azos_u8 eye, hal_vis_frame_t *out)
{
    world_t *w = (world_t *)ctx;
    sim_vision_t *v = &w->vis;
    const cam_frame_t *f = sim_camera_frame(w);
    uint64_t now = azos_time_us(&v->os);
    uint64_t ago;
    memset(out, 0, sizeof(*out));
    if (eye >= (azos_u8)HAL_VIS_EYES || !w->cam.on || f->seq == 0u || !f->valid[eye]) return HAL_E_INVALID;
    if (f->seq != v->grab_seq[eye]) {
        memcpy(v->px[eye], f->px[eye], sizeof(v->px[eye]));
        v->grab_seq[eye] = f->seq;
        v->grab_us[eye] = f->t_us;
        v->grab_exp_ms = f->exp_ms;
        v->grab_gain = f->gain;
    }
    ago = w->us - v->grab_us[eye];
    if (ago > now) return HAL_E_INVALID;
    out->px = v->px[eye];
    out->seq = v->grab_seq[eye];
    out->t_us = now - ago;
    out->exp_ms = v->grab_exp_ms;
    out->gain = v->grab_gain;
    return HAL_OK;
}

/** TE-VIS-L22: lid_calib_read shall give the calibration record of the obstacle lidar as built
    (sim_lidar_calib); HAL_E_INVALID when a failure of the calibration memory is injected. */
static hal_status_t lid_calib_read(void *ctx, hal_vis_lid_cal_t *out)
{
    const world_t *w = (const world_t *)ctx;
    if (w->vis.calib_fail) return HAL_E_INVALID;
    sim_lidar_calib(out);
    return HAL_OK;
}

/** TE-VIS-L23: lid_read shall give the newest scan of the obstacle lidar: when it delivered a
    scan the unit does not hold yet, copy it in first. Its time shall be on the unit's clock (as
    frame_read). HAL_E_INVALID when the lidar is off, has delivered no scan, did not deliver the
    last one (failed), or the scan was taken before the unit started. */
static hal_status_t lid_read(void *ctx, hal_vis_scan_t *out)
{
    world_t *w = (world_t *)ctx;
    sim_vision_t *v = &w->vis;
    const sim_lidar_t *l = &w->lid;
    uint64_t now = azos_time_us(&v->os);
    uint64_t ago;
    memset(out, 0, sizeof(*out));
    if (!l->on || l->d_seq == 0u || !l->d_valid) return HAL_E_INVALID;
    if (l->d_seq != v->lid_seq) {
        memcpy(v->lid_beam, l->beam[l->cur], sizeof(v->lid_beam));
        v->lid_seq = l->d_seq;
        v->lid_us = l->d_t_us;
        v->lid_sigma = l->d_sigma;
        v->lid_bg = l->d_bg;
        v->lid_bit = l->d_bit;
    }
    ago = w->us - v->lid_us;
    if (ago > now) return HAL_E_INVALID;
    out->beam = v->lid_beam;
    out->seq = v->lid_seq;
    out->t_us = now - ago;
    out->sigma = (azos_f32)v->lid_sigma;
    out->bg = (azos_f32)v->lid_bg;
    out->bit = v->lid_bit;
    return HAL_OK;
}

/** TE-VIS-L04: nav_read shall give what the source's words carry now (nav_step). */
static hal_status_t nav_read(void *ctx, azos_u8 src, hal_vis_nav_t *out)
{
    const world_t *w = (const world_t *)ctx;
    if (src >= (azos_u8)HAL_VIS_NAV_SOURCES) return HAL_E_INVALID;
    *out = w->vis.nav[src];
    return HAL_OK;
}

/** TE-VIS-L20: ghost_add shall, while an injected false detection lasts and is not in the off
    part of its coming and going (`vision blink`), add the false obstacle
    (SVU_GHOST_ID, a square of SVU_GHOST_HALF_M half sides at its place, its top SVU_GHOST_HEIGHT_M
    above the ground there, its confidence as commanded, its age the pictures since the first
    report it was added to: the same
    in every lane's report) to a valid report that has room for it and no obstacle of that
    identity, and write the report again with its CRC made right; it returns the new length, 0
    when the report is left as it is. */
static azos_u16 ghost_add(world_t *w, const azos_u8 *bytes, azos_u16 len, azos_u8 *out, azos_u16 size)
{
    sim_vision_t *v = &w->vis;
    hal_vis_report_t r;
    hal_vis_obst_t *o;
    azos_u8 bad = 0u;
    uint8_t i;
    if (w->us >= v->ghost_until_us || vis_icd_decode(bytes, len, &r, &bad) != VIS_ICD_OK) return 0u;
    if (v->ghost_on_s > 0.0 && v->ghost_off_s > 0.0 &&
        fmod((double)(w->us - v->ghost_blink_us) / PHYS_US_PER_S, v->ghost_on_s + v->ghost_off_s) >= v->ghost_on_s) {
        return 0u;
    }
    if ((r.status & HAL_VIS_ST_VALID) == 0u || r.n >= (azos_u8)HAL_VIS_OBST_MAX) return 0u;
    for (i = 0u; i < r.n; i++) {
        if (r.obst[i].id == (azos_u8)SVU_GHOST_ID) return 0u;
    }
    o = &r.obst[r.n];
    memset(o, 0, sizeof(*o));
    o->id = (azos_u8)SVU_GHOST_ID;
    o->conf = (azos_u8)v->ghost_conf;
    if (v->ghost_seq0 == 0u) v->ghost_seq0 = r.seq;
    o->age = (azos_u8)((r.seq - v->ghost_seq0 < UINT8_MAX) ? r.seq - v->ghost_seq0 + 1u : UINT8_MAX);
    o->pos = world_geo(w, v->ghost_n, v->ghost_e);
    o->half_len = (float)SVU_GHOST_HALF_M;
    o->half_wid = (float)SVU_GHOST_HALF_M;
    o->top = (float)(w->geo_elev + world_ground(w, v->ghost_n, v->ghost_e) + SVU_GHOST_HEIGHT_M);
    r.n++;
    r.crc = vis_icd_crc(&r);
    v->ghost_sent++;
    return vis_icd_encode(&r, out, size);
}

/** TE-VIS-L05: link_send shall frame the message (hdlc_encode, address HAL_VIS_LINK_ADDR, channel
    HAL_VIS_LINK_CH), with the injected false obstacle added (ghost_add), and queue it in the
    lane's transmitter; HAL_E_HW when the lane does not exist, the message does not frame or the
    transmitter has no room for it. */
static hal_status_t link_send(void *ctx, azos_u8 lane, const azos_u8 *bytes, azos_u16 len)
{
    world_t *w = (world_t *)ctx;
    uint8_t wire[BP_HDLC_WIRE_MAX];
    uint8_t alt[BP_HDLC_INFO_MAX];
    svu_link_t *k;
    azos_u16 n;
    if (lane >= (azos_u8)HAL_LANES) return HAL_E_HW;
    n = ghost_add(w, bytes, len, alt, (azos_u16)sizeof(alt));
    if (n > 0u) {
        bytes = alt;
        len = n;
    }
    k = &w->vis.link[lane];
    n = hdlc_encode((azos_u8)HAL_VIS_LINK_ADDR, (azos_u8)HAL_VIS_LINK_CH, bytes, len, wire, (azos_u16)sizeof(wire));
    if (n == 0u || (size_t)k->tx_n + n > sizeof(k->tx)) return HAL_E_HW;
    memcpy(&k->tx[k->tx_n], wire, n);
    k->tx_n = (uint16_t)(k->tx_n + n);
    return HAL_OK;
}

static const hal_vis_ops_t k_ops = { calib_read, frame_read, nav_read, lid_calib_read, lid_read, link_send };

/* ---- Navigation sources ------------------------------------------------------------------- */

/** TE-VIS-L06: nav_step shall set what each source's words carry: roll, pitch and true heading of
    the aircraft with the source's biases (SVU_ROLL_BIAS_DEG, SVU_PITCH_BIAS_DEG, SVU_HDG_BIAS_DEG,
    and the injected heading bias); the position (with the source's error SVU_GNSS_ERR_*_M),
    altitude above mean sea level and true velocities, sampled every SVU_GNSS_PERIOD_STEPS steps
    (source 2 SVU_GNSS_PHASE_STEPS later); and the height of the aircraft's reference point above
    the ground, valid up to SVU_RADALT_MAX_M. An injected failure leaves no validity bit. */
static void nav_step(world_t *w)
{
    static const double roll[HAL_VIS_NAV_SOURCES] = SVU_ROLL_BIAS_DEG;
    static const double pitch[HAL_VIS_NAV_SOURCES] = SVU_PITCH_BIAS_DEG;
    static const double hdg[HAL_VIS_NAV_SOURCES] = SVU_HDG_BIAS_DEG;
    static const double err_n[HAL_VIS_NAV_SOURCES] = SVU_GNSS_ERR_N_M;
    static const double err_e[HAL_VIS_NAV_SOURCES] = SVU_GNSS_ERR_E_M;
    sim_vision_t *v = &w->vis;
    const heli_t *h = &w->heli;
    double c = cos(w->geo_conv), s = sin(w->geo_conv);
    int i;
    for (i = 0; i < (int)HAL_VIS_NAV_SOURCES; i++) {
        hal_vis_nav_t *o = &v->nav[i];
        double psi = h->psi + w->geo_conv + (hdg[i] * PHYS_D2R);
        double height = -h->pos[AX_Z] - world_ground(w, h->pos[AX_X], h->pos[AX_Y]);
        if (v->nav_fault[i] == (uint8_t)SVU_NAV_HDG) psi += v->nav_bias_deg[i] * PHYS_D2R;
        psi = fmod(fmod(psi, PHYS_TWO_PI) + PHYS_TWO_PI, PHYS_TWO_PI);
        o->phi = (float)(h->phi + roll[i] * PHYS_D2R);
        o->theta = (float)(h->theta + pitch[i] * PHYS_D2R);
        o->psi = (float)psi;
        if ((w->steps + (uint64_t)i * SVU_GNSS_PHASE_STEPS) % SVU_GNSS_PERIOD_STEPS == 0u || o->valid == 0u) {
            o->pos = world_geo(w, h->pos[AX_X] + err_n[i], h->pos[AX_Y] + err_e[i]);
            o->alt = (float)(w->geo_elev - h->pos[AX_Z]);
            o->vel_n = (float)(h->vel_ned[AX_X] * c - h->vel_ned[AX_Y] * s);
            o->vel_e = (float)(h->vel_ned[AX_X] * s + h->vel_ned[AX_Y] * c);
            o->vel_d = (float)h->vel_ned[AX_Z];
        }
        o->height = (float)height;
        o->valid = (uint8_t)(HAL_VIS_NAV_ATT | HAL_VIS_NAV_POS);
        if (height <= SVU_RADALT_MAX_M) o->valid = (uint8_t)(o->valid | HAL_VIS_NAV_HGT);
        if (v->nav_fault[i] == (uint8_t)SVU_NAV_FAIL) o->valid = 0u;
    }
}

/* ---- Links -------------------------------------------------------------------------------- */

/** TE-VIS-L07: wire_byte shall pass one byte of a link through the monitor: a frame that ends
    with the unit's address and channel is decoded (vis_icd_decode) and, when accepted, kept as the
    link's last report with the time; any other ending frame is counted as refused. */
static void wire_byte(world_t *w, svu_link_t *k, uint8_t b)
{
    hdlc_event_t ev = hdlc_rx_byte(&k->mon, b);
    if (ev == HDLC_FRAME) {
        const hdlc_rx_t *m = &k->mon;
        hal_vis_report_t r;
        azos_u8 bad = 0u;
        vis_icd_result_t res = VIS_ICD_E_LENGTH;
        if (m->buf[BP_HDLC_IDX_ADDR] == (uint8_t)HAL_VIS_LINK_ADDR && m->buf[BP_HDLC_IDX_CH] == (uint8_t)HAL_VIS_LINK_CH) {
            res = vis_icd_decode(&m->buf[BP_HDLC_HDR], (azos_u16)(m->len - BP_HDLC_HDR), &r, &bad);
        }
        if (res == VIS_ICD_OK) {
            k->rpt = r;
            k->rpt_us = w->us;
            k->good++;
        } else {
            k->last_err = (uint8_t)res;
            k->bad++;
        }
    } else if (ev != HDLC_NONE) {
        k->last_err = 0u;
        k->bad++;
    } else {
        /* frame in progress */
    }
}

/** TE-VIS-L08: wire_step shall move at most SVU_LINK_BYTES_STEP bytes of each link's transmitter
    onto its wire (1 Mbit/s, 8N1): none arrives on a cut wire, and on a corrupting one the lowest
    bit of every SVU_CORRUPT_EVERY-th byte is flipped; each byte that arrives goes to the monitor
    and into the receive FIFO of the lane's UART. */
static void wire_step(world_t *w)
{
    sim_vision_t *v = &w->vis;
    int i;
    for (i = 0; i < (int)HAL_LANES; i++) {
        svu_link_t *k = &v->link[i];
        uint16_t n = (k->tx_n < SVU_LINK_BYTES_STEP) ? k->tx_n : (uint16_t)SVU_LINK_BYTES_STEP;
        uint16_t j;
        for (j = 0; j < n; j++) {
            uint8_t b = k->tx[j];
            k->bytes++;
            if (k->fault == (uint8_t)SVU_LINK_OFF) continue;
            if (k->fault == (uint8_t)SVU_LINK_CORRUPT && ++v->corrupt_count >= SVU_CORRUPT_EVERY) {
                v->corrupt_count = 0u;
                b ^= 1u;
            }
            wire_byte(w, k, b);
            (void)hal_sitl_fifo_push(&w->lane[i].io.hw.vis_rx, b);
        }
        memmove(k->tx, &k->tx[n], (size_t)(k->tx_n - n));
        k->tx_n = (uint16_t)(k->tx_n - n);
    }
}

/* ---- The unit ------------------------------------------------------------------------------ */

/** TE-VIS-L09: boot shall start the unit: the processor port, the HAL, the application's AZOS
    configuration (vis_app_init) and AZOS; a unit that does not start is reported and stays off. */
static void boot(world_t *w)
{
    sim_vision_t *v = &w->vis;
    int i;
    azos_port_host_init(&v->host, &v->port);
    v->hal.ops = &k_ops;
    v->hal.ctx = w;
    memset(v->grab_seq, 0, sizeof(v->grab_seq));
    v->lid_seq = 0u;
    for (i = 0; i < (int)HAL_LANES; i++) {
        v->link[i].tx_n = 0u;
        hdlc_rx_reset(&v->link[i].mon);
    }
    if (vis_app_init(&v->app, &v->os, &v->port, &v->hal) != AZOS_OK || azos_start(&v->os) != AZOS_OK) {
        world_event(w, "ALERT", "Vision computer failed to start AZOS");
        v->on = false;
        v->running = false;
        return;
    }
    v->running = true;
    v->boots++;
    v->wdg_kicks_seen = v->host.wdg_kicks;
    v->last_kick_us = w->us;
    v->cpu_acc_ms = 0.0;
    v->cpu_seq = 0u;
    if (v->boots > 1u) world_event(w, "INFO", "Vision computer started (start %u)", (unsigned)v->boots);
}

/** TE-VIS-L10: reboot shall stop the unit and start it again SVU_REBOOT_DELAY_MS later. */
static void reboot(world_t *w, const char *why)
{
    sim_vision_t *v = &w->vis;
    world_event(w, "WARN", "Vision computer reset: %s", why);
    v->running = false;
    v->boot_at_us = w->us + (uint64_t)SVU_REBOOT_DELAY_MS * PHYS_US_PER_MS;
}

void sim_vision_init(sim_vision_t *v)
{
    memset(v, 0, sizeof(*v));
}

/** TE-VIS-L11: sim_vision_restart shall start a powered unit again at once (its map and its
    pictures belong to the world before). */
void sim_vision_restart(world_t *w)
{
    sim_vision_t *v = &w->vis;
    v->running = false;
    v->boot_at_us = w->us;
}

/** TE-VIS-L12: sim_vision_step shall set the navigation sources; and for a powered unit start it
    when it is due, run one AZOS tick with the backplane's tick and release time, adding the
    processor time to the picture in work, reset it when AZOS asks or its watchdog is not served
    within WORLD_WDG_TIMEOUT_MS, and move the links' bytes. */
void sim_vision_step(world_t *w)
{
    sim_vision_t *v = &w->vis;
    nav_step(w);
    if (!v->on) return;
    if (!v->running && w->us >= v->boot_at_us) boot(w);
    if (v->running) {
        uint32_t t0 = azos_port_host_cpu_us();
        v->host.now_tick = w->steps;
        v->host.release_us = w->realtime ? azos_port_host_wall_us() : 0u;
        azos_tick(&v->os);
        v->cpu_acc_ms += (double)(uint32_t)(azos_port_host_cpu_us() - t0) / (double)PHYS_US_PER_MS;
        if (v->app.sense.work_seq != v->cpu_seq) {
            v->cpu_ms = v->cpu_acc_ms;
            v->cpu_acc_ms = 0.0;
            v->cpu_seq = v->app.sense.work_seq;
        }
        if (v->host.wdg_kicks != v->wdg_kicks_seen) {
            v->wdg_kicks_seen = v->host.wdg_kicks;
            v->last_kick_us = w->us;
        }
        if (v->host.reset_requested) {
            reboot(w, "AZOS health monitor module reset");
        } else if (w->us - v->last_kick_us > (uint64_t)WORLD_WDG_TIMEOUT_MS * PHYS_US_PER_MS) {
            reboot(w, "watchdog timeout");
        }
    }
    wire_step(w);
}

/** TE-VIS-L13: power shall switch the unit (and the cameras with it) on or off; a unit switched
    on starts at once. */
static void power(world_t *w, bool on)
{
    sim_vision_t *v = &w->vis;
    char *cam[SW_ARG + 1];
    char w0[] = "cam", w1[] = "on";
    if (on == v->on) return;
    v->on = on;
    v->running = false;
    v->boot_at_us = w->us;
    if (on && !w->cam.on) {
        cam[0] = w0;
        cam[SW_VERB] = w1;
        (void)sim_camera_command(w, cam, SW_ARG);
    }
    world_event(w, "INFO", "Vision computer %s", on ? "on" : "off");
}

/** TE-VIS-L14: sim_vision_command shall execute `vision on|off`, `vision reset`,
    `vision calib fail|ok` (at the next start), `vision nav 1|2 ok|fail`, `vision nav 1|2 hdg <deg>`,
    `vision link a|b|c|all ok|off|corrupt`, `vision ghost <ahead m> <s> [<confidence %>]` (a
    false obstacle that far ahead on the heading, in the reports for that long, with that
    confidence, SVU_GHOST_CONF when none is given; 0 s ends it) and `vision blink <on s> <off s>`
    (from now the false obstacle is in the reports for on, out for off, in turn; 0 0: always in),
    and refuse anything else. */
bool sim_vision_command(world_t *w, char **tok, int n)
{
    sim_vision_t *v = &w->vis;
    if (n == SW_ARG && (strcmp(tok[SW_VERB], "on") == 0 || strcmp(tok[SW_VERB], "off") == 0)) {
        power(w, strcmp(tok[SW_VERB], "on") == 0);
        return true;
    }
    if (n == SW_ARG && strcmp(tok[SW_VERB], "reset") == 0) {
        if (!v->on) return false;
        reboot(w, "commanded");
        return true;
    }
    if (n == SW_MODE && strcmp(tok[SW_VERB], "calib") == 0) {
        const int m = find(k_nav_fault, SVU_NAV_HDG, tok[SW_ARG]);
        if (m < 0) return false;
        v->calib_fail = m == SVU_NAV_FAIL;
        world_event(w, v->calib_fail ? "WARN" : "INFO", "Vision calibration memory: %s (at the next start)",
                    v->calib_fail ? "fails its check" : "good");
        return true;
    }
    if ((n == SW_VALUE || n == SW_MAX) && strcmp(tok[SW_VERB], "nav") == 0) {
        const int s = atoi(tok[SW_ARG]) - 1;
        const int m = find(k_nav_fault, SVU_NAV_COUNT, tok[SW_MODE]);
        double bias = 0.0;
        if (s < 0 || s >= (int)HAL_VIS_NAV_SOURCES || m < 0) return false;
        if (m == SVU_NAV_HDG) {
            char *end = NULL;
            if (n != SW_MAX) return false;
            bias = strtod(tok[SW_VALUE], &end);
            if (end == tok[SW_VALUE] || *end != '\0' || !(fabs(bias) <= SVU_NAV_BIAS_MAX_DEG)) return false;
        } else if (n != SW_VALUE) {
            return false;
        }
        v->nav_fault[s] = (uint8_t)m;
        v->nav_bias_deg[s] = bias;
        world_event(w, m == SVU_NAV_OK ? "INFO" : "WARN", "Vision navigation source %d: %s", s + 1,
                    m == SVU_NAV_OK ? "failure removed" : (m == SVU_NAV_FAIL ? "failed" : "heading off"));
        return true;
    }
    if ((n == SW_VALUE || n == SW_MAX) && strcmp(tok[SW_VERB], "ghost") == 0) {
        char *e1 = NULL, *e2 = NULL, *e3 = NULL;
        const double ahead = strtod(tok[SW_ARG], &e1);
        const double secs = strtod(tok[SW_MODE], &e2);
        const double conf = (n == SW_MAX) ? strtod(tok[SW_VALUE], &e3) : (double)SVU_GHOST_CONF;
        const double hdg = w->heli.psi;
        if (*e1 != '\0' || *e2 != '\0' || (e3 != NULL && *e3 != '\0') || !(ahead >= 0.0 && ahead <= SVU_GHOST_RANGE_MAX_M) ||
            !(secs >= 0.0 && secs <= SVU_GHOST_S_MAX) || !(conf >= 0.0 && conf <= (double)HAL_VIS_CONF_MAX)) {
            return false;
        }
        v->ghost_conf = (uint8_t)conf;
        v->ghost_n = w->heli.pos[AX_X] + ahead * cos(hdg);
        v->ghost_e = w->heli.pos[AX_Y] + ahead * sin(hdg);
        v->ghost_s = secs;
        v->ghost_sent = 0u;
        v->ghost_seq0 = 0u;
        v->ghost_until_us = w->us + (uint64_t)(secs * PHYS_US_PER_S);
        world_event(w, secs > 0.0 ? "WARN" : "INFO", "Vision false obstacle %.0f m ahead for %.1f s, confidence %u %%", ahead,
                    secs, (unsigned)v->ghost_conf);
        return true;
    }
    if (n == SW_VALUE && strcmp(tok[SW_VERB], "blink") == 0) {
        char *e1 = NULL, *e2 = NULL;
        const double on_s = strtod(tok[SW_ARG], &e1);
        const double off_s = strtod(tok[SW_MODE], &e2);
        if (*e1 != '\0' || *e2 != '\0' || !(on_s >= 0.0 && on_s <= SVU_GHOST_S_MAX) || !(off_s >= 0.0 && off_s <= SVU_GHOST_S_MAX)) {
            return false;
        }
        v->ghost_on_s = on_s;
        v->ghost_off_s = off_s;
        v->ghost_blink_us = w->us;
        world_event(w, "INFO", "Vision false obstacle in the reports %.2f s, out %.2f s, in turn", on_s, off_s);
        return true;
    }
    if (n == SW_VALUE && strcmp(tok[SW_VERB], "link") == 0) {
        const int l = find(k_lane, HAL_LANES, tok[SW_ARG]);
        const bool all = strcmp(tok[SW_ARG], "all") == 0;
        const int m = find(k_link_fault, SVU_LINK_COUNT, tok[SW_MODE]);
        int i;
        if (m < 0 || (l < 0 && !all)) return false;
        for (i = 0; i < (int)HAL_LANES; i++) {
            if (all || i == l) v->link[i].fault = (uint8_t)m;
        }
        world_event(w, m == SVU_LINK_OK ? "INFO" : "WARN", "Vision link to lane %s: %s", tok[SW_ARG], k_link_fault[m]);
        return true;
    }
    return false;
}

/** TE-VIS-L15: sim_vision_fault_clear shall remove every injected failure of the unit. */
void sim_vision_fault_clear(world_t *w)
{
    sim_vision_t *v = &w->vis;
    int i;
    v->calib_fail = false;
    for (i = 0; i < (int)HAL_VIS_NAV_SOURCES; i++) {
        v->nav_fault[i] = (uint8_t)SVU_NAV_OK;
        v->nav_bias_deg[i] = 0.0;
    }
    for (i = 0; i < (int)HAL_LANES; i++) v->link[i].fault = (uint8_t)SVU_LINK_OK;
    v->ghost_until_us = 0u;
    v->ghost_on_s = 0.0;
    v->ghost_off_s = 0.0;
}

/** TE-VIS-L16: sim_vision_fault_text shall write the command of injected failure item: 0 the
    calibration, then each navigation source, then each link, then the false obstacle (its
    distance now); false when it has none. */
bool sim_vision_fault_text(const world_t *w, int item, char *out, size_t size)
{
    const sim_vision_t *v = &w->vis;
    if (item == 0) {
        if (!v->calib_fail) return false;
        snprintf(out, size, "vision calib fail");
        return true;
    }
    item--;
    if (item < (int)HAL_VIS_NAV_SOURCES) {
        if (v->nav_fault[item] == (uint8_t)SVU_NAV_OK) return false;
        if (v->nav_fault[item] == (uint8_t)SVU_NAV_HDG) snprintf(out, size, "vision nav %d hdg %g", item + 1, v->nav_bias_deg[item]);
        else snprintf(out, size, "vision nav %d fail", item + 1);
        return true;
    }
    item -= (int)HAL_VIS_NAV_SOURCES;
    if (item < (int)HAL_LANES && v->link[item].fault != (uint8_t)SVU_LINK_OK) {
        snprintf(out, size, "vision link %s %s", k_lane[item], k_link_fault[v->link[item].fault]);
        return true;
    }
    if (item == (int)HAL_LANES && w->us < v->ghost_until_us) {
        snprintf(out, size, "vision ghost %.0f m %.1f s", hypot(v->ghost_n - w->heli.pos[AX_X], v->ghost_e - w->heli.pos[AX_Y]),
                 v->ghost_s);
        return true;
    }
    return false;
}

/** Kept sensed obstacles gathered from a lane's telemetry (one per frame in turn). */
static struct {
    uint8_t lane;                         /**< Lane they come from. */
    uint8_t n;                            /**< Obstacles the lane keeps. */
    bool have[FVS_BOX_MAX];               /**< Obstacle i has been gathered. */
    fcs_vis_box_t box[FVS_BOX_MAX];       /**< The obstacles. */
} g_sen;

/** TE-VIS-L21: sim_vision_sensed_json shall gather the kept obstacle of the lane's telemetry (a
    change of lane, or of the number kept, forgets those beyond it) and write
    {"n","tracks","seen","fail","ahead","valid","cams","lidar","lidar_fail",
    "boxes":[{"id","n","e","hl","hw","hdg","top","open"}]}
    with each gathered obstacle's centre in the simulator's frame (m), half sizes (m), heading in
    that frame (deg) and top above mean sea level (m). */
size_t sim_vision_sensed_json(const world_t *w, uint8_t lane, char *out, size_t size)
{
    const sim_lane_t *L = &w->lane[(lane < HAL_LANES) ? lane : 0u];
    const bool ok = L->tlm_ok && L->run == LP_RUNNING;
    const fcs_vis_tlm_t *t = &L->tlm.fcs.vis;
    size_t k = 0u;
    uint8_t i;
    bool first = true;
#define PUT(...)                                                                         \
    do {                                                                                 \
        int r_ = snprintf(out + k, (k < size) ? size - k : 0u, __VA_ARGS__);             \
        if (r_ > 0) k += (size_t)r_;                                                     \
    } while (0)
    if (size == 0u) return 0u;
    out[0] = '\0';
    if (!ok || lane != g_sen.lane || t->n != g_sen.n) {
        for (i = (ok && lane == g_sen.lane) ? t->n : 0u; i < (uint8_t)FVS_BOX_MAX; i++) g_sen.have[i] = false;
        g_sen.lane = lane;
        g_sen.n = ok ? t->n : 0u;
    }
    if (ok && t->idx < t->n && t->idx < (uint8_t)FVS_BOX_MAX) {
        g_sen.box[t->idx] = t->box;
        g_sen.have[t->idx] = true;
    }
    PUT("{\"n\":%u,\"tracks\":%u,\"seen\":%s,\"fail\":%s,\"ahead\":%s,\"valid\":%s,\"cams\":%s,\"lidar\":%s,"
        "\"lidar_fail\":%s,\"boxes\":[",
        ok ? (unsigned)t->n : 0u, ok ? (unsigned)t->tracks : 0u, ok && (t->flags & FVS_TLM_SEEN) ? "true" : "false",
        ok && (t->flags & FVS_TLM_FAIL) ? "true" : "false", ok && (t->flags & FVS_TLM_AHEAD) ? "true" : "false",
        ok && (t->flags & FVS_TLM_VALID) ? "true" : "false", ok && (t->flags & FVS_TLM_CAMS) ? "true" : "false",
        ok && (t->flags & FVS_TLM_LIDAR) ? "true" : "false", ok && (t->flags & FVS_TLM_LFAIL) ? "true" : "false");
    for (i = 0u; i < g_sen.n && i < (uint8_t)FVS_BOX_MAX; i++) {
        const fcs_vis_box_t *b = &g_sen.box[i];
        double n, e;
        if (!g_sen.have[i]) continue;
        world_geo_local(w, (double)b->pos.lat * SVU_DEG_PER_CODE, (double)b->pos.lon * SVU_DEG_PER_CODE, &n, &e);
        PUT("%s{\"id\":%u,\"n\":%.1f,\"e\":%.1f,\"hl\":%.1f,\"hw\":%.1f,\"hdg\":%.1f,\"top\":%.1f,\"open\":%s}",
            first ? "" : ",", (unsigned)b->id, n, e, (double)b->half_len, (double)b->half_wid,
            (double)b->hdg_deg - w->geo_conv / PHYS_D2R, (double)b->top, b->open ? "true" : "false");
        first = false;
    }
    PUT("]}");
#undef PUT
    if (k >= size) {
        k = size - 1u;
        out[k] = '\0';
    }
    return k;
}

const hal_vis_report_t *sim_vision_report(const world_t *w, uint8_t lane)
{
    const svu_link_t *k;
    if (lane >= HAL_LANES) return NULL;
    k = &w->vis.link[lane];
    return (k->rpt_us == 0u) ? NULL : &k->rpt;
}

/** TE-VIS-L17: sim_vision_box shall give the extent in a camera's picture of the eight corners of
    a sensed obstacle's box (its footprint turned from true north to the simulator's north by the
    grid convergence, from the ground under its centre up to its top) that are in front of the
    camera, through the camera's lens; false when none is. */
bool sim_vision_box(const world_t *w, const cam_view_t *view, const cam_lens_t *lens, double n, double e,
                    const hal_vis_obst_t *o, double *x0, double *y0, double *x1, double *y1)
{
    double a = (double)o->hdg_deg * PHYS_D2R - w->geo_conv;
    double ca = cos(a), sa = sin(a);
    double bottom = -world_ground(w, n, e);
    double top = -((double)o->top - w->geo_elev);
    bool any = false;
    int i, j, k;
    for (i = -1; i <= 1; i += SVU_BOX_SIDES) {
        for (j = -1; j <= 1; j += SVU_BOX_SIDES) {
            for (k = 0; k <= 1; k++) {
                double along = i * (double)o->half_len, across = j * (double)o->half_wid;
                double ned[AX_N], pc[AX_N], px, py;
                ned[AX_X] = n + along * ca - across * sa;
                ned[AX_Y] = e + along * sa + across * ca;
                ned[AX_Z] = k ? top : bottom;
                cam_view_point(view, ned, pc);
                if (!cam_lens_project(lens, pc, &px, &py)) continue;
                if (!any || px < *x0) *x0 = px;
                if (!any || px > *x1) *x1 = px;
                if (!any || py < *y0) *y0 = py;
                if (!any || py > *y1) *y1 = py;
                any = true;
            }
        }
    }
    return any;
}

/** TE-VIS-L18: newest shall return the link whose last report is the newest (NULL when none). */
static const svu_link_t *newest(const sim_vision_t *v)
{
    const svu_link_t *best = NULL;
    int i;
    for (i = 0; i < (int)HAL_LANES; i++) {
        const svu_link_t *k = &v->link[i];
        if (k->rpt_us != 0u && (best == NULL || k->rpt_us > best->rpt_us)) best = k;
    }
    return best;
}

/** TE-VIS-L22: sim_vision_newest shall return the newest report a link carried and the time it ended
    on the wire, NULL when none. */
const hal_vis_report_t *sim_vision_newest(const world_t *w, uint64_t *rx_us)
{
    const svu_link_t *k = newest(&w->vis);
    if (k == NULL) return NULL;
    if (rx_us != NULL) *rx_us = k->rpt_us;
    return &k->rpt;
}

/** TE-VIS-L19: sim_vision_json shall write the vision object of the status message
    (docs/icd/ground-station-protocol.md): the unit's state, the newest report a link carried with
    each obstacle's place in the simulator's frame, range and bearing from the aircraft, and its
    box in the left camera's newest picture; the sensing partition's counts; the processor time of
    the last picture; the faults the application holds detected; and each link's counts. An empty
    object when it does not fit. */
size_t sim_vision_json(const world_t *w, char *out, size_t size)
{
    const sim_vision_t *v = &w->vis;
    const svu_link_t *k = newest(v);
    const hal_vis_report_t *r = (k != NULL) ? &k->rpt : NULL;
    const vis_msg_sense_t *m = &v->app.sense.msg;
    const cam_frame_t *f = sim_camera_frame(w);
    cam_lens_t lens;
    size_t at = 0u;
    uint32_t flt = 0u;
    int i, c, len;
    sim_camera_lens(CAM_LEFT, &lens);
#define PUT(...)                                                                     \
    do {                                                                             \
        len = snprintf(out + at, size - at, __VA_ARGS__);                            \
        if (len < 0 || (size_t)len >= size - at) goto full;                          \
        at += (size_t)len;                                                           \
    } while (0)
    PUT("{\"on\":%s,\"running\":%s,\"boots\":%u,\"report\":%s", v->on ? "true" : "false", v->running ? "true" : "false",
        (unsigned)v->boots, r != NULL ? "true" : "false");
    if (r != NULL) {
        PUT(",\"status\":%u,\"valid\":%s,\"lidar\":%s,\"cam_l\":%s,\"cam_r\":%s,\"align\":%s,\"nav\":%s,\"pace\":%s,\"more\":%s,"
            "\"count\":%u,\"seq\":%u,\"age_ms\":%u,\"rpt_age_ms\":%.0f,\"n\":%u",
            (unsigned)r->status, (r->status & HAL_VIS_ST_VALID) ? "true" : "false", (r->status & HAL_VIS_ST_LIDAR) ? "true" : "false",
            (r->status & HAL_VIS_ST_CAM_L) ? "true" : "false",
            (r->status & HAL_VIS_ST_CAM_R) ? "true" : "false", (r->status & HAL_VIS_ST_ALIGN) ? "true" : "false",
            (r->status & HAL_VIS_ST_NAV) ? "true" : "false", (r->status & HAL_VIS_ST_PACE) ? "true" : "false",
            (r->status & HAL_VIS_ST_MORE) ? "true" : "false", (unsigned)r->count, (unsigned)r->seq, (unsigned)r->age_ms,
            (double)(w->us - k->rpt_us) / (double)PHYS_US_PER_MS, (unsigned)r->n);
    }
    PUT(",\"frame\":%u,\"obst\":[", (unsigned)f->seq);
    for (i = 0; r != NULL && i < r->n && i < (int)HAL_VIS_OBST_MAX; i++) {
        const hal_vis_obst_t *o = &r->obst[i];
        double lat = (double)o->pos.lat * SVU_DEG_PER_CODE, lon = (double)o->pos.lon * SVU_DEG_PER_CODE;
        double n, e, dn, de, x0 = 0.0, y0 = 0.0, x1 = 0.0, y1 = 0.0;
        bool box;
        world_geo_local(w, lat, lon, &n, &e);
        dn = n - w->heli.pos[AX_X];
        de = e - w->heli.pos[AX_Y];
        box = f->seq != 0u && sim_vision_box(w, &f->view[CAM_LEFT], &lens, n, e, o, &x0, &y0, &x1, &y1);
        PUT("%s{\"id\":%u,\"conf\":%u,\"age\":%u,\"new\":%s,\"open\":%s,\"n\":%.1f,\"e\":%.1f,\"len\":%.1f,\"wid\":%.1f,"
            "\"hdg\":%.1f,\"top\":%.1f,\"range\":%.1f,\"brg\":%.1f",
            i ? "," : "", (unsigned)o->id, (unsigned)o->conf, (unsigned)o->age, (o->flags & HAL_VIS_OF_NEW) ? "true" : "false",
            (o->flags & HAL_VIS_OF_OPEN) ? "true" : "false", n, e, (double)o->half_len * SVU_BOX_SIDES, (double)o->half_wid * SVU_BOX_SIDES,
            (double)o->hdg_deg, (double)o->top, sqrt(dn * dn + de * de), fmod(atan2(de, dn) / PHYS_D2R + SVU_DEG_TURN, SVU_DEG_TURN));
        if (box) PUT(",\"box\":[%.1f,%.1f,%.1f,%.1f]}", x0, y0, x1, y1);
        else PUT(",\"box\":null}");
    }
    for (i = 0; i < (int)HAL_VIS_EYES; i++) flt |= v->app.sense.flt[i];
    for (i = 0; i < (int)HAL_LANES; i++) flt |= v->app.out.flt[i];
    PUT("],\"pictures\":%u,\"dropped\":%u,\"units\":%u,\"outcome\":\"%s\",\"cpu_ms\":%.2f,",
        (unsigned)m->pictures, (unsigned)m->dropped, (unsigned)m->units,
        (m->outcome < sizeof(k_outcome) / sizeof(k_outcome[0])) ? k_outcome[m->outcome] : "?", v->cpu_ms);
    {
        /* the sensors and the choice between them (docs/design/night-sensing.md section 8) */
        const vis_sense_t *s = &v->app.sense;
        const vis_lid_stats_t *ls = &s->pipe.lid.st;
        PUT("\"sensing\":{\"cams_used\":%s,\"lidar_used\":%s,\"lidar_ready\":%s,\"lidar_check\":%s,\"scan\":%u,"
            "\"reach\":%.0f,\"reach_short\":%s,\"light\":\"%s\",\"exp_gain\":%.1f,\"echoes\":%u,\"ground\":%u,"
            "\"kept\":%u,\"isolated\":%u},\"faults\":[",
            (m->used & VIS_USED_CAMS) ? "true" : "false", (m->used & VIS_USED_LIDAR) ? "true" : "false",
            s->lid_ready ? "true" : "false", s->lid.ok ? "true" : "false", (unsigned)s->lid_seq, (double)s->reach,
            s->shrt.on ? "true" : "false", s->low.on ? "low" : "day", (double)s->eg, (unsigned)ls->echoes, (unsigned)ls->ground,
            (unsigned)ls->kept, (unsigned)ls->isolated);
    }
    for (c = 0, i = 0; v->running && i < (int)AZOS_U32_BITS; i++) {
        if (((flt >> i) & 1u) != 0u && k_fault_name[i] != NULL) PUT("%s\"%s\"", c++ ? "," : "", k_fault_name[i]);
    }
    PUT("],\"links\":[");
    for (i = 0; i < (int)HAL_LANES; i++) {
        const svu_link_t *l = &v->link[i];
        PUT("%s{\"good\":%u,\"bad\":%u,\"err\":%u,\"fault\":\"%s\"}", i ? "," : "", (unsigned)l->good, (unsigned)l->bad,
            (unsigned)l->last_err, k_link_fault[l->fault < SVU_LINK_COUNT ? l->fault : 0]);
    }
    PUT("]}");
#undef PUT
    return at;
full:
    if (size > 0u) {
        snprintf(out, size, "{}");
        return strlen(out);
    }
    return 0u;
}
