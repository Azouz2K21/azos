/**
 * @file pad_sim.c
 * @brief Native game controller linked to the simulation.
 *
 * - Input: the controller's inceptors go straight into the cockpit (world_t::ck, where the sensor
 *   noise of the inceptors is added like for the ground station input) and its buttons into the
 *   same simulator commands the ground station sends (btn, sw). The ground station keeps the
 *   keyboard: an `in` command from it takes control; the controller takes it back when a stick
 *   moves or a button is pressed (as input.js does between keyboard and pad).
 * - Feedback: pad_haptics.c from the aircraft, the lanes' voted tactile cues (HAL inceptor cue
 *   output) and the annunciators; sent to the controller only when a level changes.
 * - Safety: on disconnect the stick and pedals are centred and the lever is held; on exit and on
 *   `pad off` the rumble stops, the trigger effects are switched off and the lights reset.
 * - Image generator: R1 tapped is the next camera, R1 held with the right stick turns the camera
 *   (pad_sim_look); while the image generator's menu is open (pad_sim_set_menu) the controller
 *   does not fly and its menu buttons are counted for the menu (pad_sim_menu_counts).
 * - Virtual controller for tests without a controller (--no-pad): `pad press <button> [s]` and
 *   `pad axis <axis> <value>` drive the same mapping as a native controller.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "commands.h"
#include "pad_sim.h"

/** Kinds of output that can be rejected (one event each until it works again). */
enum { REJ_RUMBLE = 0, REJ_LIGHTBAR, REJ_EFFECT, REJ_TRIG_RUMBLE, REJ_COUNT };
static const char *const k_rej_name[REJ_COUNT] = { "rumble", "lightbar", "trigger and LED effect", "trigger rumble" };

typedef struct {
    pad_settings_t set;              /**< Settings. */
    char cfg_path[PAD_PATH_LEN];     /**< Settings file ("" none). */
    bool allowed;                    /**< Native controller allowed (no --no-pad). */
    bool backend;                    /**< Backend started. */
    char err[PAD_ERR_LEN];           /**< Why the backend is not running. */
    pad_dev_t devs[PAD_MAX_DEVS];    /**< Controllers found. */
    int ndev;                        /**< How many. */
    pad_open_t open;                 /**< The open controller. */
    char lost_name[PAD_NAME_LEN];    /**< The controller that was lost (reconnect event). */
    pad_raw_t raw;                   /**< Its raw state. */
    pad_map_t map;                   /**< Mapping. */
    pad_map_out_t mout;              /**< Last mapping result. */
    bool lever_in_det;               /**< Cockpit lever in the detent band at the last feedback step. */
    double ck_coll;                  /**< Lever this module last wrote to the cockpit (-1: none). */
    bool browser;                    /**< The ground station has control. */
    pad_haptics_t hap;               /**< Feedback model. */
    pad_hin_t hin;                   /**< Its last inputs. */
    pad_hout_t hout;                 /**< Its last output. */
    double now;                      /**< Last poll time, s. */
    double t_poll, t_fb, t_out, t_msg; /**< Last times. */
    double t_rumble;                 /**< Last rumble command. */
    double sent_lo, sent_hi, sent_tl, sent_tr; /**< Last levels sent. */
    uint8_t sent_rgb[PAD_RGB];       /**< Last lightbar sent. */
    uint8_t sent_pkt[PAD_DS5_SIZE];  /**< Last effects packet sent. */
    bool sent_valid;                 /**< sent_* hold what the controller has. */
    bool rej[REJ_COUNT];             /**< Rejection reported. */
    double test_until;               /**< `pad test` running until, s. */
    unsigned cam;                    /**< Camera presses. */
    unsigned glance;                 /**< Glance-at-the-panel presses. */
    unsigned viscam;                 /**< Vision camera inset presses (R3). */
    bool menu;                       /**< The image generator's menu is open: menu buttons, no flying. */
    uint32_t menu_count[PAD_MENU_KEYS]; /**< Menu button presses (PAD_MENU_*). */
    double look_x, look_y;           /**< R1 + right stick, -1..1. */
    bool virt;                       /**< The virtual controller is in use (pad press, pad axis). */
    pad_raw_t vraw;                  /**< Its state. */
    double vrelease[PAD_BTN_COUNT];  /**< When each pressed virtual button is released, s. */
    uint32_t cue_rejects[HAL_LANES]; /**< Cue rejections already reported. */
    bool started;                    /**< pad_sim_init called. */
} pad_sim_t;

static pad_sim_t P;

#define N_SW ((int)(sizeof(sim_sw_names) / sizeof(sim_sw_names[0])))

static double clampd(double v, double lo, double hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static void save(world_t *w)
{
    if (P.cfg_path[0] != '\0' && !pad_settings_save(&P.set, P.cfg_path)) {
        world_event(w, "WARN", "Controller: cannot save the settings to %s", P.cfg_path);
    }
}

/* ---- Cue and feedback inputs ------------------------------------------------------------------ */

static double median3(double a[HAL_LANES], int n)
{
    double t;
    if (n == 1) return a[0];
    if (n == HAL_LANES - 1) return (a[0] + a[1]) * PAD_HALF;
    if (a[0] > a[1]) { t = a[0]; a[0] = a[1]; a[1] = t; }
    if (a[1] > a[n - 1]) { t = a[1]; a[1] = a[n - 1]; a[n - 1] = t; }
    if (a[0] > a[1]) { t = a[0]; a[0] = a[1]; a[1] = t; }
    return a[1];
}

void pad_sim_cue(const world_t *w, pad_cue_t *cue)
{
    double stop[HAL_LANES], det[HAL_LANES], shk[HAL_LANES];
    int n = 0;
    int i;
    memset(cue, 0, sizeof(*cue));
    cue->stop = 1.0;
    cue->detent = -1.0;
    for (i = 0; i < (int)HAL_LANES; i++) {
        const sim_lane_t *L = &w->lane[i];
        const hal_inceptor_cue_t *c = &L->io.cue;
        if (!L->powered || L->run != LP_RUNNING || !c->valid) {
            continue;
        }
        if (n == 0) {
            cue->src = c->shaker_src;
            cue->stop_src = c->stop_src;
            cue->oei = c->oei;
        }
        stop[n] = c->coll_stop;
        det[n] = c->coll_detent;
        shk[n] = c->shaker;
        n++;
    }
    if (n > 0 && n <= (int)HAL_LANES) {
        cue->valid = true;
        cue->stop = median3(stop, n);
        cue->detent = median3(det, n);
        cue->shaker = median3(shk, n);
    }
}

void pad_sim_inputs(const world_t *w, pad_hin_t *in)
{
    const heli_t *h = &w->heli;
    double omega_r = h->omega * PAD_ROTOR_R;
    double rho = PAD_RHO0 * ((w->hin.sigma > 0.0) ? w->hin.sigma : 1.0);
    double area = PAD_TWO_PI * PAD_HALF * PAD_ROTOR_R * PAD_ROTOR_R;
    double nz = -h->acc[PAD_Z] / PAD_G;
    double v;
    uint8_t src = world_fcs_lane(w);
    int i;

    for (i = 0; i < (int)(sizeof(in->acc) / sizeof(in->acc[0])); i++) {
        in->acc[i] = h->acc[i];
        in->turb_vel[i] = h->gust[i] + w->hin.wind_extra[i];
    }
    in->nr = heli_nr(h) / PAD_PCT;
    in->tas = h->tas;
    in->gs = hypot(h->vel_ned[0], h->vel_ned[1]);
    in->hdot = -h->vel_ned[PAD_Z];
    in->mu = (omega_r > 1.0) ? h->tas / omega_r : 0.0;
    in->ct_sigma = (omega_r > 1.0) ? h->thrust / (rho * area * omega_r * omega_r * PAD_ROTOR_SIGMA) : 0.0;
    in->wow = h->wow;
    in->crashed = h->crashed;
    for (i = 0; i < HELI_ENGINES; i++) {
        in->n1[i] = h->eng[i].n1;
        in->lit[i] = h->eng[i].lit;
        in->eng_on[i] = w->ck.eng_sw[i] != 0u;
        in->hyd_fail[i] = w->hyd_fail[i];
    }
#ifdef SIM_DRIVETRAIN_H
    /* HUMS vibration of the drive-train model (sim/drivetrain.c) */
    in->vib_1r = w->dt.vib_1r;
    in->vib_nr = w->dt.vib_nr;
    in->vib_tr = w->dt.vib_tr;
#else
    /* own estimate: grows with the square of the rotor speed, with airspeed and with load */
    v = clampd(h->tas / PAD_VIB_V_REF, 0.0, PAD_VIB_V_MAX);
    in->vib_1r = in->nr * in->nr * (PAD_VIB_1R_BASE + PAD_VIB_1R_SPEED * v * v);
    in->vib_nr = in->nr * in->nr * (PAD_VIB_NR_BASE + PAD_VIB_NR_SPEED * v * v * fabs(nz));
    in->vib_tr = in->nr * in->nr * PAD_VIB_TR_BASE;
#endif
    (void)v;
    (void)nz;
    in->tr_drive_fail = w->tr_drive_fail;
    in->act_jam = false;
    for (i = 0; i < HELI_ACTS; i++) {
        if (w->act_fault[i] == HELI_ACTF_JAM) {
            in->act_jam = true;
        }
    }
    in->master_warning = w->annunc.master_warning;
    in->master_caution = w->annunc.master_caution;
    for (i = 0; i < (int)HAL_LANES; i++) {
        in->lane_engaged[i] = w->lane[i].relay;
    }
    in->ap_engaged = w->lane[src].tlm_ok && (w->lane[src].tlm.fcs.ap != 0u);
}

unsigned pad_sim_camera_count(void)
{
    return P.cam;
}

unsigned pad_sim_glance_count(void)
{
    return P.glance;
}

unsigned pad_sim_viscam_count(void)
{
    return P.viscam;
}

void pad_sim_set_menu(bool open)
{
    P.menu = open;
}

void pad_sim_menu_counts(uint32_t count[PAD_MENU_KEYS])
{
    memcpy(count, P.menu_count, sizeof(P.menu_count));
}

void pad_sim_look(double *x, double *y)
{
    *x = P.look_x;
    *y = P.look_y;
}

bool pad_sim_active(void)
{
    return (P.open.open || P.virt) && P.map.active && !P.browser;
}

void pad_sim_lever(world_t *w, double coll)
{
    if (pad_sim_active()) {
        P.map.coll = clampd(coll, 0.0, 1.0);
        w->ck.coll = P.map.coll;
        P.ck_coll = w->ck.coll;
    }
}

/* ---- Controller selection ------------------------------------------------------------------- */

/** The preferred controller: the selected name, else the first PS5, else the first one. */
static int preferred(void)
{
    int i;
    if (P.set.select[0] != '\0') {
        for (i = 0; i < P.ndev; i++) {
            if (strcmp(P.devs[i].name, P.set.select) == 0) return i;
        }
    }
    for (i = 0; i < P.ndev; i++) {
        if (strcmp(P.devs[i].type, "PS5") == 0) return i;
    }
    return P.ndev > 0 ? 0 : -1;
}

static void reset_sent(void)
{
    P.sent_valid = false;
    memset(P.rej, 0, sizeof(P.rej));
}

static bool open_dev(world_t *w, int k)
{
    char err[PAD_ERR_LEN];
    if (k < 0 || k >= P.ndev) {
        return false;
    }
    if (!pad_native_open(P.devs[k].id, &P.open, err, sizeof(err))) {
        world_event(w, "WARN", "Controller: cannot open %s: %s", P.devs[k].name, err);
        memset(&P.open, 0, sizeof(P.open));
        return false;
    }
    pad_map_reset(&P.map, w->ck.coll);
    reset_sent();
    if (P.lost_name[0] != '\0' && strcmp(P.lost_name, P.open.dev.name) == 0) {
        world_event(w, "INFO", "Controller reconnected: %s (%s)", P.open.dev.name, P.open.conn);
    } else {
        world_event(w, "INFO", "Controller: %s (%s, %s) - native input and feedback", P.open.dev.name, P.open.dev.type,
                    P.open.conn);
    }
    P.lost_name[0] = '\0';
    return true;
}

static void close_dev(void)
{
    pad_native_close();
    memset(&P.open, 0, sizeof(P.open));
    P.map.active = false;
}

static void start_backend(world_t *w)
{
    if (!P.backend) {
        if (!pad_native_init(P.err, sizeof(P.err))) {
            if (strcmp(pad_native_backend(), "none") != 0) {
                world_event(w, "WARN", "Controller: SDL init failed: %s", P.err);
            }
            return;
        }
        P.backend = true;
        P.err[0] = '\0';
    }
    P.ndev = pad_native_list(P.devs, PAD_MAX_DEVS);
    if (!P.open.open) {
        (void)open_dev(w, preferred());
    }
}

void pad_sim_init(world_t *w, const char *nvm_dir, bool native)
{
    memset(&P, 0, sizeof(P));
    pad_settings_default(&P.set);
    if (nvm_dir != NULL && nvm_dir[0] != '\0') {
        snprintf(P.cfg_path, sizeof(P.cfg_path), "%s/%s", nvm_dir, PAD_SETTINGS_FILE);
        (void)pad_settings_load(&P.set, P.cfg_path);
    }
    P.allowed = native;
    P.started = true;
    pad_haptics_reset(&P.hap);
    pad_map_reset(&P.map, w->ck.coll);
    P.test_until = -1.0;
    if (!native) {
        snprintf(P.err, sizeof(P.err), "disabled (--no-pad)");
    } else if (!P.set.native) {
        snprintf(P.err, sizeof(P.err), "off (pad on)");
    } else {
        start_backend(w);
    }
}

void pad_sim_browser_input(void)
{
    if (!P.browser) {
        P.browser = true;
        pad_map_yield(&P.map);
    }
}

/* ---- Poll ----------------------------------------------------------------------------------- */

static void engine_step(world_t *w, int dir)
{
    char cmd[PAD_TEXT_LEN];
    int i;
    for (i = 0; i < HELI_ENGINES; i++) {
        int j = (int)w->ck.eng_sw[i] + dir;
        j = j < 0 ? 0 : (j > N_SW - 1 ? N_SW - 1 : j);
        if (j != (int)w->ck.eng_sw[i]) {
            snprintf(cmd, sizeof(cmd), "sw eng%d %s", i + 1, sim_sw_names[j]);
            (void)sim_command(w, cmd);
        }
    }
}

static void actions(world_t *w, const pad_map_out_t *o, pad_req_t *req)
{
    if (o->act[PAD_ACT_HOVER]) (void)sim_command(w, "btn hover");
    if (o->act[PAD_ACT_AP_OFF]) (void)sim_command(w, "btn ap_off");
    if (o->act[PAD_ACT_ACK]) {
        (void)sim_command(w, "btn mw_ack");
        (void)sim_command(w, "btn mc_ack");
    }
    if (o->act[PAD_ACT_CAMERA]) P.cam++;
    if (o->act[PAD_ACT_GLANCE]) P.glance++;
    if (o->act[PAD_ACT_VISCAM]) P.viscam++;
    if (o->act[PAD_ACT_PAUSE] && req != NULL) req->pause_toggle = true;
    if (o->act[PAD_ACT_ENG_UP]) engine_step(w, 1);
    if (o->act[PAD_ACT_ENG_DOWN]) engine_step(w, -1);
    if (o->act[PAD_ACT_AP_NEXT]) (void)sim_command(w, "ap next");
    if (o->act[PAD_ACT_BACKUP]) (void)sim_command(w, "bcu sw on");
    if (o->act[PAD_ACT_RBRK]) (void)sim_command(w, w->ck.rbrk ? "sw rbrk OFF" : "sw rbrk ON");
}

static void apply_raw(world_t *w, double dt, pad_req_t *req);

static void read_controller(world_t *w, double dt, pad_req_t *req)
{
    int ev = pad_native_poll(&P.raw);
    if (ev == PAD_EV_LOST) {
        snprintf(P.lost_name, sizeof(P.lost_name), "%s", P.open.dev.name);
        if (P.map.active && !P.browser) {
            w->ck.lon = w->ck.lat = w->ck.ped = 0.0; /* centre the stick and pedals, hold the lever */
        }
        world_event(w, "WARN", "Controller lost: %s - stick and pedals centred, collective held", P.lost_name);
        memset(&P.open, 0, sizeof(P.open));
        P.map.active = false;
        P.ndev = pad_native_list(P.devs, PAD_MAX_DEVS);
    } else if (ev == PAD_EV_ADDED || ev == PAD_EV_REMOVED) {
        int before = P.ndev;
        P.ndev = pad_native_list(P.devs, PAD_MAX_DEVS);
        if (!P.open.open) {
            (void)open_dev(w, preferred());
        } else if (P.ndev != before) {
            world_event(w, "INFO", "Controllers: %d connected (pad list, pad select <n>)", P.ndev);
        }
    }
    if (P.open.open) {
        apply_raw(w, dt, req);
    }
}

/** The controller's state (native or virtual) into the cockpit, the actions and the menu. */
static void apply_raw(world_t *w, double dt, pad_req_t *req)
{
    P.look_x = P.look_y = 0.0;
    if (P.menu && P.map.active && !P.browser) {
        pad_map_menu_step(&P.map, &P.raw, P.menu_count); /* the cockpit keeps what it has */
        return;
    }
    if (P.map.active && !P.browser && P.ck_coll >= 0.0 && w->ck.coll != P.ck_coll) {
        /* the lever was moved under the controller (simulator reset, start, scenario): the
         * rate lever carries on from there */
        P.map.coll = w->ck.coll;
    }
    pad_map_step(&P.map, &P.raw, P.set.coll_mode, &P.hin.cue, dt, w->heli.wow, w->ck.coll, &P.mout);
    if (P.mout.took_control) {
        P.browser = false;
    }
    if (P.map.active && !P.browser) {
        w->ck.lon = clampd(P.map.lon, -1.0, 1.0);
        w->ck.lat = clampd(P.map.lat, -1.0, 1.0);
        w->ck.coll = clampd(P.map.coll, 0.0, 1.0);
        w->ck.ped = clampd(P.map.ped, -1.0, 1.0);
        P.ck_coll = w->ck.coll;
        P.look_x = P.mout.look_x;
        P.look_y = P.mout.look_y;
        actions(w, &P.mout, req);
    } else {
        P.ck_coll = -1.0;
    }
}

/** The virtual controller: buttons released when their time is up, then the same mapping. */
static void read_virtual(world_t *w, double dt, pad_req_t *req)
{
    int i;
    P.raw = P.vraw;
    for (i = 0; i < (int)PAD_BTN_COUNT; i++) {
        if ((P.vraw.buttons & (1u << (unsigned)i)) == 0u) {
            continue;
        }
        if (P.vrelease[i] < 0.0) {
            P.vrelease[i] = P.now - P.vrelease[i];
        } else if (P.now >= P.vrelease[i]) {
            P.vraw.buttons &= ~(1u << (unsigned)i);
            P.raw.buttons = P.vraw.buttons;
        }
    }
    apply_raw(w, dt, req);
}

static void rejected(world_t *w, int kind, bool ok)
{
    if (!ok && !P.rej[kind]) {
        world_event(w, "WARN", "Controller: %s rejected: %s", k_rej_name[kind], pad_native_error());
    }
    P.rej[kind] = !ok;
}

static void write_outputs(world_t *w, double now, bool paused)
{
    const pad_hout_t *o = &P.hout;
    double lo = paused ? 0.0 : o->lo;
    double hi = paused ? 0.0 : o->hi;
    if (!P.open.open) {
        return;
    }
    if (P.open.rumble) {
        bool keep = (now - P.t_rumble) * PAD_MS_PER_S >= (double)PAD_RUMBLE_MS * PAD_HALF;
        if (!P.sent_valid || fabs(lo - P.sent_lo) > PAD_RUMBLE_EPS || fabs(hi - P.sent_hi) > PAD_RUMBLE_EPS ||
            ((lo > 0.0 || hi > 0.0) && keep)) {
            rejected(w, REJ_RUMBLE, pad_native_rumble(lo, hi, PAD_RUMBLE_MS));
            P.sent_lo = lo;
            P.sent_hi = hi;
            P.t_rumble = now;
        }
    }
    if (P.open.rgb) {
        const uint8_t *rgb = P.set.out[PAD_OUT_LIGHTBAR] ? o->rgb : pad_colours[PAD_COL_EXIT];
        if (!P.sent_valid || memcmp(rgb, P.sent_rgb, PAD_RGB) != 0) {
            rejected(w, REJ_LIGHTBAR, pad_native_lightbar(rgb));
            memcpy(P.sent_rgb, rgb, PAD_RGB);
        }
    }
    if (P.open.ds5) {
        uint8_t pkt[PAD_DS5_SIZE];
        pad_ds5_packet(pkt, o->trig, o->player, o->mute);
        if (!P.sent_valid || memcmp(pkt, P.sent_pkt, PAD_DS5_SIZE) != 0) {
            rejected(w, REJ_EFFECT, pad_native_effect(pkt));
            memcpy(P.sent_pkt, pkt, PAD_DS5_SIZE);
        }
    } else if (P.open.trig_rumble) {
        double tl = paused ? 0.0 : o->trig_rumble[0];
        double tr = paused ? 0.0 : o->trig_rumble[PAD_RIGHT];
        if (!P.sent_valid || fabs(tl - P.sent_tl) > PAD_RUMBLE_EPS || fabs(tr - P.sent_tr) > PAD_RUMBLE_EPS) {
            rejected(w, REJ_TRIG_RUMBLE, pad_native_trigger_rumble(tl, tr, PAD_RUMBLE_MS));
            P.sent_tl = tl;
            P.sent_tr = tr;
        }
    }
    P.sent_valid = true;
}

/**
 * Soft-stop push and detent click from the cockpit lever, whoever moves it (controller, keyboard
 * or the ground station's gamepad), so that the ground station's rumble has them too.
 */
static void lever_cues(const world_t *w)
{
    const pad_cue_t *c = &P.hin.cue;
    double lever = w->ck.coll;
    bool in_det = c->valid && c->detent >= 0.0 && fabs(lever - c->detent) <= PAD_DETENT_BAND;
    P.hin.stop_push = 0.0;
    if (c->valid && c->stop < 1.0 && lever > c->stop) {
        P.hin.stop_push = clampd((lever - c->stop) / PAD_STOP_PUSH_RANGE, 0.0, 1.0);
    }
    P.hin.detent_click = in_det && !P.lever_in_det;
    P.lever_in_det = in_det;
}

/** `pad test`: trigger resistance and the alert colours on top of the test rumble pattern. */
static void test_overlay(double now)
{
    int i;
    double left = P.test_until - now;
    if (left <= 0.0) {
        return;
    }
    for (i = 0; i < (int)(sizeof(P.hout.trig) / sizeof(P.hout.trig[0])); i++) {
        pad_trig_feedback(&P.hout.trig[i], 0, PAD_TEST_TRIG_STRENGTH);
    }
    memcpy(P.hout.rgb, pad_colours[(left > PAD_TEST_S * PAD_HALF) ? PAD_COL_CAUTION : PAD_COL_WARNING], PAD_RGB);
}

void pad_sim_poll(world_t *w, double now, bool paused, pad_req_t *req)
{
    int i;
    if (!P.started) {
        return;
    }
    P.now = now;
    if (P.t_poll <= 0.0) {
        P.t_poll = P.t_fb = P.t_out = now;
    }
    if ((P.backend || P.virt) && (now - P.t_poll) * PAD_POLL_HZ >= 1.0) {
        double dt = clampd(now - P.t_poll, 0.0, PAD_DT_MAX);
        if (P.open.open || !P.virt) {
            read_controller(w, dt, req);
        } else {
            read_virtual(w, dt, req);
        }
        P.t_poll = now;
    }
    if ((now - P.t_fb) * PAD_FEEDBACK_HZ >= 1.0) {
        double dt = clampd(now - P.t_fb, 0.0, PAD_DT_MAX);
        pad_sim_cue(w, &P.hin.cue);
        pad_sim_inputs(w, &P.hin);
        lever_cues(w);
        P.hin.test = now < P.test_until;
        pad_haptics_step(&P.hap, &P.set, &P.hin, paused ? 0.0 : dt, &P.hout);
        test_overlay(now);
        P.t_fb = now;
        for (i = 0; i < (int)HAL_LANES; i++) {
            uint32_t r = w->lane[i].io.cue_rejects;
            if (r != P.cue_rejects[i]) {
                world_event(w, "WARN", "Lane %c: inceptor cue output rejected by the HAL (%u)", 'A' + i, (unsigned)r);
                P.cue_rejects[i] = r;
            }
        }
    }
    if ((now - P.t_out) * PAD_RUMBLE_HZ >= 1.0) {
        write_outputs(w, now, paused);
        P.t_out = now;
    }
}

/* ---- Command -------------------------------------------------------------------------------- */

/** Start the virtual controller (scripted input for tests): it starts with the controls at rest. */
static void virtual_on(world_t *w)
{
    if (!P.virt) {
        P.virt = true;
        memset(&P.vraw, 0, sizeof(P.vraw));
        pad_map_reset(&P.map, w->ck.coll);
        P.map.fresh = false;
        world_event(w, "INFO", "Controller: virtual controller (pad press, pad axis; pad virtual off)");
    }
}

bool pad_sim_command(world_t *w, const char *line)
{
    char sub[PAD_TEXT_LEN] = "";
    char a1[PAD_NAME_LEN] = "";
    char a2[PAD_NAME_LEN] = "";
    int n = sscanf(line, "pad %23s %63s %63[^\n]", sub, a1, a2);
    int i;
    if (n < 1) {
        return false;
    }
    if (strcmp(sub, "list") == 0 && n == 1) {
        if (P.backend) P.ndev = pad_native_list(P.devs, PAD_MAX_DEVS);
        world_event(w, "INFO", "Controllers (%s): %d%s%s", pad_native_backend(), P.ndev, P.err[0] ? " - " : "", P.err);
        for (i = 0; i < P.ndev; i++) {
            bool cur = P.open.open && P.open.dev.id == P.devs[i].id;
            world_event(w, "INFO", "  %d: %s (%s)%s", i, P.devs[i].name, P.devs[i].type, cur ? " - in use" : "");
        }
        return true;
    }
    if (strcmp(sub, "select") == 0 && n == PAD_CMD_WORDS_1) {
        int k;
        char tail;
        if (sscanf(a1, "%d%c", &k, &tail) != 1 || k < 0 || k >= P.ndev) return false;
        snprintf(P.set.select, sizeof(P.set.select), "%s", P.devs[k].name);
        save(w);
        close_dev();
        return open_dev(w, k);
    }
    if (strcmp(sub, "off") == 0 && n == 1) {
        P.set.native = false;
        save(w);
        close_dev();
        snprintf(P.err, sizeof(P.err), "off (pad on)");
        world_event(w, "INFO", "Controller: native input off - the ground station reads the controller");
        return true;
    }
    if (strcmp(sub, "on") == 0 && n == 1) {
        P.set.native = true;
        save(w);
        if (!P.allowed) {
            world_event(w, "WARN", "Controller: native input disabled by --no-pad");
            return true;
        }
        P.err[0] = '\0';
        start_backend(w);
        return true;
    }
    if (strcmp(sub, "test") == 0 && n == 1) {
        P.test_until = P.now + PAD_TEST_S;
        if (!P.open.open) {
            world_event(w, "INFO", "Controller test: no native controller - the ground station plays the rumble");
        }
        return true;
    }
    if (strcmp(sub, "pulse") == 0 && n == 1) {
        if (!P.open.open) return false;
        rejected(w, REJ_RUMBLE, pad_native_rumble(PAD_PULSE_LEVEL, PAD_PULSE_LEVEL, PAD_PULSE_MS));
        P.t_rumble = P.now;
        return true;
    }
    if (strcmp(sub, "set") == 0 && n == PAD_CMD_WORDS_2) {
        if (!pad_settings_set(&P.set, a1, a2)) return false;
        save(w);
        if (strcmp(a1, "native") == 0) {
            return pad_sim_command(w, P.set.native ? "pad on" : "pad off");
        }
        return true;
    }
    if (strcmp(sub, "save") == 0 && n == 1) {
        save(w);
        return true;
    }
    if (strcmp(sub, "press") == 0 && (n == PAD_CMD_WORDS_1 || n == PAD_CMD_WORDS_2)) {
        double hold = PAD_VIRT_PRESS_S;
        char tail;
        int b = pad_button_index(a1);
        if (b < 0 || (n == PAD_CMD_WORDS_2 && (sscanf(a2, "%lf%c", &hold, &tail) != 1 || !(hold > 0.0) ||
                                                hold > PAD_VIRT_HOLD_MAX_S))) {
            return false;
        }
        virtual_on(w);
        P.vraw.buttons |= 1u << (unsigned)b;
        P.vrelease[b] = -hold; /* counted from the first poll that sees it */
        return true;
    }
    if (strcmp(sub, "axis") == 0 && n == PAD_CMD_WORDS_2) {
        double v;
        char tail;
        int a = pad_axis_index(a1);
        if (a < 0 || sscanf(a2, "%lf%c", &v, &tail) != 1 || !(v >= -1.0 && v <= 1.0)) {
            return false;
        }
        virtual_on(w);
        P.vraw.ax[a] = v;
        return true;
    }
    if (strcmp(sub, "virtual") == 0 && n == PAD_CMD_WORDS_1 && strcmp(a1, "off") == 0) {
        if (P.virt && P.map.active && !P.browser) {
            w->ck.lon = w->ck.lat = w->ck.ped = 0.0; /* as a controller lost */
        }
        P.virt = false;
        memset(&P.vraw, 0, sizeof(P.vraw));
        P.map.active = false;
        return true;
    }
    return false;
}

/* ---- JSON ----------------------------------------------------------------------------------- */

static void status_fields(char *out, size_t n, int *len)
{
    pad_put(out, n, len, "\"backend\":\"%s\",\"enabled\":%s,\"connected\":%s,\"active\":%s,\"name\":", pad_native_backend(),
            (P.allowed && P.set.native) ? "true" : "false", (P.open.open || P.virt) ? "true" : "false",
            pad_sim_active() ? "true" : "false");
    pad_put_str(out, n, len, P.open.open ? P.open.dev.name : (P.virt ? "virtual" : ""));
    pad_put(out, n, len, ",\"kind\":\"%s\",\"conn\":\"%s\",\"count\":%d,\"error\":", P.open.open ? P.open.dev.type : "",
            P.open.open ? P.open.conn : "", P.ndev);
    pad_put_str(out, n, len, P.err);
}

int pad_sim_status_json(char *out, size_t n)
{
    int len = 0;
    if (n == 0u) return 0;
    out[0] = '\0';
    pad_put(out, n, &len, "{");
    status_fields(out, n, &len);
    pad_put(out, n, &len, "}");
    return len;
}

int pad_sim_message(char *out, size_t n, double now)
{
    const pad_hout_t *o = &P.hout;
    const pad_cue_t *c = &P.hin.cue;
    int len = 0;
    int i;
    if (n == 0u || !P.started || (now - P.t_msg) * PAD_MSG_HZ < 1.0) {
        return 0;
    }
    P.t_msg = now;
    out[0] = '\0';
    pad_put(out, n, &len, "{\"type\":\"pad\",");
    status_fields(out, n, &len);
    pad_put(out, n, &len, ",\"caps\":{\"rumble\":%s,\"rgb\":%s,\"player\":%s,\"trig_rumble\":%s,\"ds5\":%s}",
            P.open.rumble ? "true" : "false", P.open.rgb ? "true" : "false", P.open.player ? "true" : "false",
            P.open.trig_rumble ? "true" : "false", P.open.ds5 ? "true" : "false");
    pad_put(out, n, &len, ",\"in\":{\"lon\":%.3f,\"lat\":%.3f,\"coll\":%.3f,\"ped\":%.3f},\"raw\":{\"ax\":[", P.map.lon,
            P.map.lat, P.map.coll, P.map.ped);
    for (i = 0; i < PAD_AX_COUNT; i++) {
        pad_put(out, n, &len, "%s%.3f", i ? "," : "", P.open.open ? P.raw.ax[i] : 0.0);
    }
    pad_put(out, n, &len, "],\"btn\":%u},\"rumble\":{\"lo\":%.3f,\"hi\":%.3f},\"fx\":{",
            P.open.open ? (unsigned)P.raw.buttons : 0u, o->lo, o->hi);
    for (i = 0; i < PAD_FX_COUNT; i++) {
        pad_put(out, n, &len, "%s\"%s\":%.3f", i ? "," : "", pad_fx_names[i], o->fx[i]);
    }
    pad_put(out, n, &len, "},\"trig\":[");
    for (i = 0; i < (int)(sizeof(o->trig) / sizeof(o->trig[0])); i++) {
        pad_put(out, n, &len, "%s", i ? "," : "");
        pad_put_str(out, n, &len, o->trig[i].desc);
    }
    pad_put(out, n, &len, "],\"trig_rumble\":[%.3f,%.3f],\"led\":{\"rgb\":[%u,%u,%u],\"player\":%u,\"mute\":%s},",
            o->trig_rumble[0], o->trig_rumble[PAD_RIGHT], o->rgb[0], o->rgb[1], o->rgb[PAD_RGB - 1], (unsigned)o->player,
            o->mute ? "true" : "false");
    pad_put(out, n, &len, "\"cue\":{\"valid\":%s,\"stop\":%.3f,\"detent\":%.3f,\"shaker\":%.3f,\"src\":%u,\"stop_src\":%u,"
                          "\"oei\":%s,\"push\":%.3f},\"pattern\":",
            c->valid ? "true" : "false", c->stop, c->detent, c->shaker, (unsigned)c->src, (unsigned)c->stop_src,
            c->oei ? "true" : "false", P.hin.stop_push);
    if (o->pattern >= 0) {
        pad_put_str(out, n, &len, pad_patterns[o->pattern].name);
    } else {
        pad_put(out, n, &len, "null");
    }
    pad_put(out, n, &len, ",\"cam\":%u,\"glance\":%u,\"menu\":%s,\"list\":[", P.cam, P.glance, P.menu ? "true" : "false");
    for (i = 0; i < P.ndev; i++) {
        pad_put(out, n, &len, "%s{\"name\":", i ? "," : "");
        pad_put_str(out, n, &len, P.devs[i].name);
        pad_put(out, n, &len, ",\"kind\":\"%s\",\"open\":%s}", P.devs[i].type,
                (P.open.open && P.open.dev.id == P.devs[i].id) ? "true" : "false");
    }
    pad_put(out, n, &len, "],\"settings\":");
    {
        char s[PAD_MSG_LEN];
        (void)pad_settings_json(&P.set, s, sizeof(s));
        pad_put(out, n, &len, "%s", s);
    }
    pad_put(out, n, &len, "}");
    return len;
}

/* ---- Shutdown and probe ----------------------------------------------------------------------- */

void pad_sim_shutdown(world_t *w)
{
    (void)w;
    if (!P.started) return;
    close_dev();
    pad_native_shutdown();
    P.backend = false;
    P.started = false;
}

int pad_sim_probe(const char *nvm_dir, bool pulse)
{
    char err[PAD_ERR_LEN];
    pad_settings_t set;
    char path[PAD_PATH_LEN];
    int i;
    int k;
    pad_open_t info;
    pad_settings_default(&set);
    if (nvm_dir != NULL && nvm_dir[0] != '\0') {
        snprintf(path, sizeof(path), "%s/%s", nvm_dir, PAD_SETTINGS_FILE);
        (void)pad_settings_load(&set, path);
    }
    printf("Controller backend: %s\n", pad_native_backend());
    if (!pad_native_init(err, sizeof(err))) {
        printf("  not available: %s\n", err);
        return 1;
    }
    pad_native_settle(PAD_PROBE_SETTLE_MS);
    P.ndev = pad_native_list(P.devs, PAD_MAX_DEVS);
    P.set = set;
    printf("Controllers: %d\n", P.ndev);
    for (i = 0; i < P.ndev; i++) {
        printf("  %d: %s (%s)\n", i, P.devs[i].name, P.devs[i].type);
    }
    k = preferred();
    if (pulse && k >= 0) {
        if (!pad_native_open(P.devs[k].id, &info, err, sizeof(err))) {
            printf("Open %s: %s\n", P.devs[k].name, err);
        } else {
            bool ok;
            printf("Opened %s over %s: rumble %s, lightbar %s, player LEDs %s, adaptive triggers %s\n", info.dev.name,
                   info.conn, info.rumble ? "yes" : "no", info.rgb ? "yes" : "no", info.player ? "yes" : "no",
                   info.ds5 ? "yes" : "no");
            ok = pad_native_rumble(PAD_PULSE_LEVEL, PAD_PULSE_LEVEL, PAD_PULSE_MS);
            printf("Test pulse (%u ms at %.0f %%): %s\n", (unsigned)PAD_PULSE_MS, PAD_PULSE_LEVEL * PAD_PCT,
                   ok ? "sent" : pad_native_error());
            pad_native_settle(PAD_PULSE_MS + PAD_PROBE_TAIL_MS);
            pad_native_close();
            printf("Controller reset (rumble off, triggers off, lights reset) and closed.\n");
        }
    }
    pad_native_shutdown();
    return k >= 0 ? 0 : 1;
}
