/**
 * @file pad_map.c
 * @brief Inceptor mapping of the native game controller: the same mapping, dead zones, take-over
 *        and actions as the ground station (groundstation/js/input.js), plus the feel of the
 *        collective lever (detent notch and soft stop) when the lever is flown with the stick.
 */
#include <math.h>
#include <string.h>

#include "pad.h"

static double clampd(double v, double lo, double hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static bool pressed(uint32_t buttons, int b)
{
    return (buttons & (1u << (unsigned)b)) != 0u;
}

static int find_name(const char *const *t, int n, const char *name)
{
    int i;
    for (i = 0; i < n; i++) {
        if (t[i] != NULL && strcmp(t[i], name) == 0) {
            return i;
        }
    }
    return -1;
}

int pad_button_index(const char *name)
{
    return find_name(pad_button_names, PAD_BTN_COUNT, name);
}

int pad_axis_index(const char *name)
{
    return find_name(pad_axis_names, PAD_AX_COUNT, name);
}

double pad_deadzone(double x)
{
    double a = fabs(x);
    double v = 0.0;
    if (a >= PAD_DEAD) {
        v = (x < 0.0 ? -1.0 : 1.0) * fmin(1.0, (a - PAD_DEAD) / (1.0 - PAD_DEAD));
    }
    return v;
}

double pad_trigger(double v)
{
    return clampd((v - PAD_TRIG_DEAD) / (1.0 - PAD_TRIG_DEAD), 0.0, 1.0);
}

void pad_map_reset(pad_map_t *m, double coll)
{
    memset(m, 0, sizeof(*m));
    m->coll = clampd(coll, 0.0, 1.0);
    m->fresh = true;
    m->down_done = true;
    m->backup_done = true;
    m->rbrk_done = true;
}

void pad_map_yield(pad_map_t *m)
{
    m->active = false;
    m->have_ref = false;
}

/** Lever rate with the detent notch and the soft stop (stick lever). */
static double lever_rate(pad_map_t *m, double rate, const pad_cue_t *cue, pad_map_out_t *out)
{
    bool in_det = false;
    if (cue != NULL && cue->valid) {
        if (cue->detent >= 0.0) {
            in_det = fabs(m->coll - cue->detent) <= PAD_DETENT_BAND;
            if (in_det) {
                rate *= PAD_DETENT_RATE_FACTOR;
                if (!m->in_detent) {
                    out->detent_click = true;
                }
            }
        }
        if (cue->stop < 1.0 && m->coll >= cue->stop) {
            out->stop_push = clampd((m->coll - cue->stop) / PAD_STOP_PUSH_RANGE, 0.0, 1.0);
            if (rate > 0.0) {
                rate *= PAD_STOP_RATE_FACTOR;
            }
        }
    }
    m->in_detent = in_det;
    return rate;
}

void pad_map_step(pad_map_t *m, const pad_raw_t *r, int coll_mode, const pad_cue_t *cue, double dt,
                  bool on_ground, double coll_now, pad_map_out_t *out)
{
    uint32_t b = r->buttons;
    uint32_t newb;
    bool moved = false;
    int i;

    memset(out, 0, sizeof(*out));
    if (m->fresh) {
        /* a controller that has just appeared: the buttons already held are not new presses */
        m->fresh = false;
        m->prev = b;
        m->down_t = 0.0;
        m->down_done = true;
        m->backup_t = 0.0;
        m->backup_done = true;
        m->rbrk_t = 0.0;
        m->rbrk_done = true;
    }
    newb = b & ~m->prev;
    if (!m->have_ref) {
        for (i = 0; i < PAD_AX_STICKS; i++) {
            m->ref[i] = r->ax[i];
        }
        m->have_ref = true;
    }
    for (i = 0; i < PAD_AX_STICKS; i++) {
        if (fabs(r->ax[i] - m->ref[i]) > PAD_TAKEOVER) {
            moved = true;
        }
    }
    if ((moved || newb != 0u) && !m->active) {
        m->active = true;
        m->coll = clampd(coll_now, 0.0, 1.0); /* start from the lever the cockpit has */
        m->in_detent = false;
        m->r1_look = pressed(b, PAD_BTN_R1); /* R1 already held: no tap on its release */
        out->took_control = true;
    }
    if (m->active) {
        double g = pressed(b, PAD_BTN_L1) ? PAD_FINE : 1.0;
        double lx = pad_deadzone(r->ax[PAD_AX_LX]);
        double ly = pad_deadzone(r->ax[PAD_AX_LY]);
        double rx = pad_deadzone(r->ax[PAD_AX_RX]);
        double ry = pad_deadzone(r->ax[PAD_AX_RY]);
        if (pressed(b, PAD_BTN_R1)) {
            /* R1 held: the right stick turns the image generator's camera; the pedals hold the
               value they had when R1 went down and the lever stays where it is */
            if (pressed(newb, PAD_BTN_R1)) {
                m->r1_look = false;
                m->rx_hold = rx;
            }
            if (fabs(rx) > 0.0 || fabs(ry) > 0.0) {
                m->r1_look = true;
            }
            out->look_x = rx;
            out->look_y = -ry;
            rx = m->rx_hold;
            ry = 0.0;
        } else if (pressed(m->prev, PAD_BTN_R1)) {
            out->act[PAD_ACT_CAMERA] = !m->r1_look; /* a tap: next camera */
            m->r1_look = false;
        }
        m->lon = -ly * g; /* stick forward (up) = +lon */
        m->lat = lx * g;
        if (coll_mode == PAD_COLL_R2) {
            m->ped = clampd(rx, -1.0, 1.0) * g;
            m->coll = pad_trigger(r->ax[PAD_AX_R2]);
            if (cue != NULL && cue->valid && cue->stop < 1.0 && m->coll >= cue->stop) {
                out->stop_push = clampd((m->coll - cue->stop) / PAD_STOP_PUSH_RANGE, 0.0, 1.0);
            }
        } else {
            double rate = -ry * PAD_COLL_RATE;
            m->ped = clampd(rx + pad_trigger(r->ax[PAD_AX_R2]) - pad_trigger(r->ax[PAD_AX_L2]), -1.0, 1.0) * g;
            rate = lever_rate(m, rate, cue, out);
            m->coll = clampd(m->coll + rate * dt, 0.0, 1.0);
            if (pressed(newb, PAD_BTN_TRIANGLE)) {
                m->coll = PAD_LEVER_DETENT;
            }
        }
        out->act[PAD_ACT_HOVER] = pressed(newb, PAD_BTN_CROSS);
        out->act[PAD_ACT_AP_OFF] = pressed(newb, PAD_BTN_CIRCLE);
        out->act[PAD_ACT_ACK] = pressed(newb, PAD_BTN_SQUARE);
        out->act[PAD_ACT_PAUSE] = pressed(newb, PAD_BTN_OPTIONS);
        out->act[PAD_ACT_ENG_UP] = pressed(newb, PAD_BTN_UP);
        out->act[PAD_ACT_GLANCE] = pressed(newb, PAD_BTN_LEFT);
        out->act[PAD_ACT_AP_NEXT] = pressed(newb, PAD_BTN_RIGHT);
        out->act[PAD_ACT_VISCAM] = pressed(newb, PAD_BTN_R3); /* the IG's vision camera inset */
        if (pressed(b, PAD_BTN_DOWN)) {
            m->down_t += dt;
            if (!m->down_done && m->down_t >= PAD_ENG_DOWN_HOLD_S) {
                /* on the ground only: in flight it would put both engines to IDLE */
                out->act[PAD_ACT_ENG_DOWN] = on_ground;
                m->down_done = true;
            }
        } else {
            m->down_t = 0.0;
            m->down_done = false;
        }
        if (pressed(b, PAD_BTN_SHARE)) { /* Create [View]: D-pad right is the next autopilot mode */
            m->backup_t += dt;
            if (!m->backup_done && m->backup_t >= PAD_BACKUP_HOLD_S) {
                out->act[PAD_ACT_BACKUP] = true;
                m->backup_done = true;
            }
        } else {
            m->backup_t = 0.0;
            m->backup_done = false;
        }
        if (pressed(b, PAD_BTN_L3)) { /* L3 held: the rotor brake lever (the hold is its release button) */
            m->rbrk_t += dt;
            if (!m->rbrk_done && m->rbrk_t >= PAD_RBRK_HOLD_S) {
                out->act[PAD_ACT_RBRK] = true;
                m->rbrk_done = true;
            }
        } else {
            m->rbrk_t = 0.0;
            m->rbrk_done = false;
        }
    }
    m->prev = b;
}

void pad_map_menu_step(pad_map_t *m, const pad_raw_t *r, uint32_t count[PAD_MENU_KEYS])
{
    static const int k_btn[PAD_MENU_KEYS] = { PAD_BTN_OPTIONS, PAD_BTN_UP,     PAD_BTN_DOWN, PAD_BTN_CROSS,
                                              PAD_BTN_CIRCLE,  PAD_BTN_LEFT, PAD_BTN_RIGHT };
    uint32_t newb = m->fresh ? 0u : (r->buttons & ~m->prev);
    int i;
    for (i = 0; i < (int)PAD_MENU_KEYS; i++) {
        if (pressed(newb, k_btn[i])) {
            count[i]++;
        }
    }
    /* back to flying: buttons held now are not presses then (prev), D-pad down held in the menu
       does not run the engines down, R1 held in the menu is no camera tap */
    m->fresh = false;
    m->prev = r->buttons;
    m->down_done = true;
    m->r1_look = true;
}
