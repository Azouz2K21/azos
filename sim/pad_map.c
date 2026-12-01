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
        out->took_control = true;
    }
    if (m->active) {
        double g = pressed(b, PAD_BTN_L1) ? PAD_FINE : 1.0;
        double lx = pad_deadzone(r->ax[PAD_AX_LX]);
        double ly = pad_deadzone(r->ax[PAD_AX_LY]);
        double rx = pad_deadzone(r->ax[PAD_AX_RX]);
        double ry = pad_deadzone(r->ax[PAD_AX_RY]);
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
        out->act[PAD_ACT_CAMERA] = pressed(newb, PAD_BTN_R1);
        out->act[PAD_ACT_PAUSE] = pressed(newb, PAD_BTN_OPTIONS);
        out->act[PAD_ACT_ENG_UP] = pressed(newb, PAD_BTN_UP);
        out->act[PAD_ACT_GLANCE] = pressed(newb, PAD_BTN_LEFT);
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
    }
    m->prev = b;
}
