/**
 * @file test_pad.c
 * @brief Unit tests of the native game controller of the simulator: mapping (sim/pad_map.c),
 *        feedback (sim/pad_haptics.c), settings (sim/pad_settings.c), the backend as built for the
 *        tests (sim/pad_native.c without SDL3) and the mapping constants shared with
 *        groundstation/js/input.js. Verification tools, not airborne software.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "hal.h"
#include "pad.h"
#include "ut.h"

static pad_raw_t raw_rest(void)
{
    pad_raw_t r;
    memset(&r, 0, sizeof(r));
    return r;
}

static void press(pad_raw_t *r, int b)
{
    r->buttons |= 1u << (unsigned)b;
}

static void t_pad_deadzones(void)
{
    UT_NEAR(pad_deadzone(0.1), 0.0, 1e-12);
    UT_NEAR(pad_deadzone(-0.1), 0.0, 1e-12);
    UT_NEAR(pad_deadzone(PAD_DEAD + (1.0 - PAD_DEAD) * 0.5), 0.5, 1e-12);
    UT_NEAR(pad_deadzone(-1.0), -1.0, 1e-12);
    UT_NEAR(pad_trigger(PAD_TRIG_DEAD), 0.0, 1e-12);
    UT_NEAR(pad_trigger(1.0), 1.0, 1e-12);
    UT_NEAR(pad_trigger(PAD_TRIG_DEAD + (1.0 - PAD_TRIG_DEAD) * 0.5), 0.5, 1e-12);
}

static void t_pad_map_axes_and_takeover(void)
{
    pad_map_t m;
    pad_map_out_t o;
    pad_raw_t r = raw_rest();
    int i;
    pad_map_reset(&m, 0.2);
    r.ax[PAD_AX_LX] = 0.05; /* resting offset: never takes control */
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.3, &o);
    UT_EQ(m.active, false);
    r.ax[PAD_AX_LX] = 0.05 + PAD_TAKEOVER + 0.01;
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.3, &o);
    UT_EQ(o.took_control, true);
    UT_EQ(m.active, true);
    UT_NEAR(m.coll, 0.3, 1e-12); /* the lever starts where the cockpit has it */
    UT_NEAR(m.lat, pad_deadzone(r.ax[PAD_AX_LX]), 1e-12);
    /* stick forward = +lon, right stick X and the triggers = pedals */
    r = raw_rest();
    r.ax[PAD_AX_LY] = -1.0;
    r.ax[PAD_AX_RX] = 0.5;
    r.ax[PAD_AX_R2] = 1.0;
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.3, &o);
    UT_NEAR(m.lon, 1.0, 1e-12);
    UT_NEAR(m.ped, 1.0, 1e-12);
    r.ax[PAD_AX_L2] = 1.0;
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.3, &o);
    UT_NEAR(m.ped, pad_deadzone(0.5), 1e-12);
    /* L1: fine stick */
    press(&r, PAD_BTN_L1);
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.3, &o);
    UT_NEAR(m.lon, PAD_FINE, 1e-12);
    /* right stick up = lever up at PAD_COLL_RATE per second */
    r = raw_rest();
    r.ax[PAD_AX_RY] = -1.0;
    for (i = 0; i < 100; i++) {
        pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.3, &o);
    }
    UT_NEAR(m.coll, 0.3 + PAD_COLL_RATE, 1e-9);
    /* triangle: lever to the hold detent */
    r = raw_rest();
    press(&r, PAD_BTN_TRIANGLE);
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.3, &o);
    UT_NEAR(m.coll, PAD_LEVER_DETENT, 1e-12);
    /* R2 lever mode: the trigger is the lever, the right stick the pedals */
    r = raw_rest();
    r.ax[PAD_AX_R2] = 1.0;
    r.ax[PAD_AX_RX] = -1.0;
    pad_map_step(&m, &r, PAD_COLL_R2, NULL, 0.01, false, 0.3, &o);
    UT_NEAR(m.coll, 1.0, 1e-12);
    UT_NEAR(m.ped, -1.0, 1e-12);
}

static void t_pad_map_buttons(void)
{
    pad_map_t m;
    pad_map_out_t o;
    pad_raw_t r = raw_rest();
    int i;
    int downs = 0;
    pad_map_reset(&m, 0.0);
    press(&r, PAD_BTN_CROSS); /* held when the controller appears: not a press */
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, true, 0.0, &o);
    UT_EQ(o.act[PAD_ACT_HOVER], false);
    UT_EQ(m.active, false);
    r = raw_rest();
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, true, 0.0, &o);
    press(&r, PAD_BTN_CROSS);
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, true, 0.0, &o);
    UT_EQ(o.act[PAD_ACT_HOVER], true);  /* a new press takes control and acts */
    UT_EQ(m.active, true);
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, true, 0.0, &o);
    UT_EQ(o.act[PAD_ACT_HOVER], false); /* held: once */
    r = raw_rest();
    press(&r, PAD_BTN_CIRCLE);
    press(&r, PAD_BTN_SQUARE);
    press(&r, PAD_BTN_R1);
    press(&r, PAD_BTN_OPTIONS);
    press(&r, PAD_BTN_UP);
    press(&r, PAD_BTN_LEFT);
    press(&r, PAD_BTN_RIGHT);
    press(&r, PAD_BTN_R3);
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, true, 0.0, &o);
    UT_EQ(o.act[PAD_ACT_GLANCE], true);
    UT_EQ(o.act[PAD_ACT_AP_NEXT], true); /* D-pad right: the next autopilot mode */
    UT_EQ(o.act[PAD_ACT_VISCAM], true);  /* R3: the IG's vision camera inset */
    UT_EQ(o.act[PAD_ACT_AP_OFF], true);
    UT_EQ(o.act[PAD_ACT_ACK], true);
    UT_EQ(o.act[PAD_ACT_CAMERA], false); /* R1 acts when released (a tap) */
    UT_EQ(o.act[PAD_ACT_PAUSE], true);
    UT_EQ(o.act[PAD_ACT_ENG_UP], true);
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, true, 0.0, &o);
    UT_EQ(o.act[PAD_ACT_GLANCE], false); /* held: once (each press toggles the glance) */
    UT_EQ(o.act[PAD_ACT_AP_NEXT], false);
    UT_EQ(o.act[PAD_ACT_VISCAM], false); /* held: once (each press shows or hides the inset) */
    r = raw_rest();
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, true, 0.0, &o);
    UT_EQ(o.act[PAD_ACT_CAMERA], true); /* R1 released without looking: next camera */
    /* D-pad down: engines down only after a 1 s hold, once, and only on the ground */
    r = raw_rest();
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, true, 0.0, &o);
    press(&r, PAD_BTN_DOWN);
    for (i = 0; i < 150; i++) {
        pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, true, 0.0, &o);
        downs += o.act[PAD_ACT_ENG_DOWN] ? 1 : 0;
        if (i == 90) {
            UT_EQ(downs, 0);
        }
    }
    UT_EQ(downs, 1);
    r = raw_rest();
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.0, &o);
    press(&r, PAD_BTN_DOWN);
    downs = 0;
    for (i = 0; i < 150; i++) {
        pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.0, &o);
        downs += o.act[PAD_ACT_ENG_DOWN] ? 1 : 0;
    }
    UT_EQ(downs, 0);
    /* Create [View]: the guarded BACKUP FCS switch only after a 2 s hold, once, in the air or on the ground */
    r = raw_rest();
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.0, &o);
    press(&r, PAD_BTN_SHARE);
    downs = 0;
    for (i = 0; i < 300; i++) {
        pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.0, &o);
        downs += o.act[PAD_ACT_BACKUP] ? 1 : 0;
        if (i == 190) {
            UT_EQ(downs, 0);
        }
    }
    UT_EQ(downs, 1);
    r = raw_rest();
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.0, &o);
    press(&r, PAD_BTN_SHARE);
    for (i = 0; i < 150; i++) {
        pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.0, &o);
        downs += o.act[PAD_ACT_BACKUP] ? 1 : 0;
    }
    UT_EQ(downs, 1); /* released before 2 s: nothing */
    /* L3: the rotor brake lever after a PAD_RBRK_HOLD_S hold, once per hold */
    r = raw_rest();
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.0, &o);
    press(&r, PAD_BTN_L3);
    downs = 0;
    for (i = 0; i < 300; i++) {
        pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.0, &o);
        downs += o.act[PAD_ACT_RBRK] ? 1 : 0;
        if (i == 90) {
            UT_EQ(downs, 0);
        }
    }
    UT_EQ(downs, 1);
    /* another source takes control: the sticks' resting place is the new reference */
    r = raw_rest();
    r.ax[PAD_AX_LY] = 0.6;
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.0, &o);
    pad_map_yield(&m);
    UT_EQ(m.active, false);
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.0, &o);
    UT_EQ(m.active, false);
    r.ax[PAD_AX_LY] = 0.6 - PAD_TAKEOVER - 0.01;
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.0, &o);
    UT_EQ(m.active, true);
}

static void t_pad_lever_feel(void)
{
    pad_map_t m;
    pad_map_out_t o;
    pad_raw_t r = raw_rest();
    pad_cue_t c;
    int i;
    int clicks = 0;
    memset(&c, 0, sizeof(c));
    c.valid = true;
    c.stop = 0.7;
    c.detent = 0.5;
    pad_map_reset(&m, 0.4);
    pad_map_step(&m, &r, PAD_COLL_STICK, &c, 0.01, false, 0.4, &o); /* sticks at rest */
    r.ax[PAD_AX_RY] = -1.0; /* full up */
    for (i = 0; i < 40; i++) {
        pad_map_step(&m, &r, PAD_COLL_STICK, &c, 0.01, false, 0.4, &o);
        clicks += o.detent_click ? 1 : 0;
    }
    UT_EQ(clicks, 1);
    /* through the detent the lever moved slower than PAD_COLL_RATE */
    UT_ASSERT(m.coll < 0.4 + 0.4 * PAD_COLL_RATE - 1e-6);
    while (m.coll < c.stop) {
        pad_map_step(&m, &r, PAD_COLL_STICK, &c, 0.01, false, 0.4, &o);
    }
    {
        double before = m.coll;
        pad_map_step(&m, &r, PAD_COLL_STICK, &c, 0.01, false, 0.4, &o);
        UT_NEAR(m.coll - before, PAD_COLL_RATE * PAD_STOP_RATE_FACTOR * 0.01, 1e-9);
        pad_map_step(&m, &r, PAD_COLL_STICK, &c, 0.01, false, 0.4, &o);
        UT_ASSERT(o.stop_push > 0.0);
    }
    /* down is never slowed by the stop */
    r.ax[PAD_AX_RY] = 1.0;
    {
        double before = m.coll;
        pad_map_step(&m, &r, PAD_COLL_STICK, &c, 0.01, false, 0.4, &o);
        UT_NEAR(before - m.coll, PAD_COLL_RATE * 0.01, 1e-9);
    }
}

/* ---- Feedback ------------------------------------------------------------------------------- */

static pad_hin_t hin_hover(void)
{
    pad_hin_t in;
    memset(&in, 0, sizeof(in));
    in.acc[2] = -PAD_G;
    in.nr = 1.0;
    in.n1[0] = in.n1[1] = 95.0;
    in.lit[0] = in.lit[1] = true;
    in.eng_on[0] = in.eng_on[1] = true;
    in.vib_1r = PAD_VIB_1R_BASE;
    in.vib_nr = PAD_VIB_NR_BASE;
    in.vib_tr = PAD_VIB_TR_BASE;
    in.lane_engaged[0] = in.lane_engaged[1] = in.lane_engaged[2] = true;
    in.ap_engaged = true;
    in.cue.valid = true;
    in.cue.stop = 1.0;
    in.cue.detent = 0.5;
    return in;
}

/** Patterns in the slots of the model, as a bit set. */
static unsigned slots(const pad_haptics_t *h)
{
    unsigned b = 0u;
    int i;
    for (i = 0; i < PAD_PAT_SLOTS; i++) {
        if (h->play[i].id >= 0) {
            b |= 1u << (unsigned)h->play[i].id;
        }
    }
    return b;
}

/** Run the model for t seconds at 100 Hz; returns the largest low and high levels and the patterns seen. */
static void run(pad_haptics_t *h, const pad_settings_t *s, pad_hin_t *in, double t, double *lo, double *hi,
                unsigned *patterns, pad_hout_t *last)
{
    int i;
    int n = (int)lround(t * 100.0);
    *lo = *hi = 0.0;
    for (i = 0; i < n; i++) {
        pad_haptics_step(h, s, in, 0.01, last);
        *lo = fmax(*lo, last->lo);
        *hi = fmax(*hi, last->hi);
        if (patterns != NULL) {
            *patterns |= slots(h);
        }
        in->detent_click = false;
    }
}

static void t_haptics_rumble(void)
{
    pad_haptics_t h;
    pad_settings_t s;
    pad_hin_t in = hin_hover();
    pad_hout_t o;
    double lo, hi, lo_fast, hi_fast;
    pad_settings_default(&s);
    s.intensity = 1.0;
    pad_haptics_reset(&h);
    run(&h, &s, &in, 1.0, &lo, &hi, NULL, &o);
    UT_ASSERT(o.fx[PAD_FX_ROTOR] > 0.0);  /* the rotor is felt in a hover */
    UT_NEAR(o.fx[PAD_FX_ETL], 0.0, 1e-12);
    /* translational lift shudder at 8 to 15 m/s, not in cruise */
    in.tas = PAD_ETL_V;
    run(&h, &s, &in, 1.0, &lo, &hi, NULL, &o);
    UT_ASSERT(lo > 0.1);
    in.tas = 40.0;
    run(&h, &s, &in, 0.5, &lo_fast, &hi_fast, NULL, &o);
    UT_NEAR(o.fx[PAD_FX_ETL], 0.0, 1e-12);
    /* vortex ring buffet in a steep slow descent */
    in = hin_hover();
    in.hdot = -PAD_VRS_FULL * PAD_VH;
    run(&h, &s, &in, 1.0, &lo, &hi, NULL, &o);
    UT_ASSERT(lo > 0.2);
    /* retreating blade stall at high advance ratio and blade loading */
    in = hin_hover();
    in.tas = 70.0;
    in.mu = 0.35;
    in.ct_sigma = (PAD_STALL_CT0 - PAD_STALL_CT_MU * in.mu) * PAD_STALL_FULL;
    run(&h, &s, &in, 1.0, &lo, &hi, NULL, &o);
    UT_ASSERT(o.fx[PAD_FX_STALL] > 0.0 && lo > 0.3);
    /* the switch of an effect removes it; intensity 0 silences everything */
    s.fx[PAD_FX_STALL] = false;
    s.fx[PAD_FX_ROTOR] = false;
    s.fx[PAD_FX_DRIVE] = false;
    run(&h, &s, &in, 0.5, &lo, &hi, NULL, &o);
    UT_ASSERT(lo < 0.05 && hi < 0.05);
    pad_settings_default(&s);
    s.intensity = 0.0;
    run(&h, &s, &in, 0.5, &lo, &hi, NULL, &o);
    UT_NEAR(lo + hi, 0.0, 1e-12);
    /* seat: a vertical jolt is felt, then dies away; the steady 1 g is not */
    pad_settings_default(&s);
    s.intensity = 1.0;
    in = hin_hover();
    in.vib_1r = in.vib_nr = in.vib_tr = 0.0;
    run(&h, &s, &in, 2.0, &lo, &hi, NULL, &o);
    UT_ASSERT(o.fx[PAD_FX_SEAT] < 0.01);
    in.acc[2] = -PAD_G - 5.0;
    pad_haptics_step(&h, &s, &in, 0.01, &o);
    UT_ASSERT(o.fx[PAD_FX_SEAT] > 0.5);
    run(&h, &s, &in, 3.0, &lo, &hi, NULL, &o);
    UT_ASSERT(o.fx[PAD_FX_SEAT] < 0.05);
    /* engine start: whine on the high motor while the rotor is slow */
    in = hin_hover();
    in.nr = 0.2;
    in.wow = true;
    run(&h, &s, &in, 0.5, &lo, &hi, NULL, &o);
    UT_ASSERT(o.fx[PAD_FX_ENGINE] > 0.05);
}

static void t_haptics_events(void)
{
    pad_haptics_t h;
    pad_settings_t s;
    pad_hin_t in = hin_hover();
    pad_hout_t o;
    double lo, hi;
    unsigned seen = 0u;
    int a, b;
    pad_settings_default(&s);
    pad_haptics_reset(&h);
    run(&h, &s, &in, 0.2, &lo, &hi, &seen, &o);
    UT_EQ(seen, 0u);
    /* flame-out: combustion lost with the switch on at speed; a shutdown is not a flame-out */
    in.lit[1] = false;
    run(&h, &s, &in, 0.1, &lo, &hi, &seen, &o);
    UT_EQ(seen, 1u << PAD_PAT_FLAMEOUT);
    in = hin_hover();
    run(&h, &s, &in, 2.0, &lo, &hi, NULL, &o);
    seen = 0u;
    in.eng_on[1] = false;
    in.lit[1] = false;
    run(&h, &s, &in, 0.5, &lo, &hi, &seen, &o);
    UT_EQ(seen & (1u << PAD_PAT_FLAMEOUT), 0u);
    /* tail rotor drive, hydraulics, servo jam */
    in = hin_hover();
    run(&h, &s, &in, 2.0, &lo, &hi, NULL, &o);
    seen = 0u;
    in.tr_drive_fail = true;
    in.hyd_fail[0] = true;
    in.act_jam = true;
    run(&h, &s, &in, 0.05, &lo, &hi, &seen, &o);
    UT_EQ(seen, (1u << PAD_PAT_TR_DRIVE) | (1u << PAD_PAT_HYD) | (1u << PAD_PAT_JAM));
    /* hard landing: touchdown after a fast descent */
    in = hin_hover();
    run(&h, &s, &in, 2.0, &lo, &hi, NULL, &o);
    seen = 0u;
    in.hdot = -PAD_TD_HARD - 0.5;
    run(&h, &s, &in, 0.05, &lo, &hi, &seen, &o);
    in.wow = true;
    run(&h, &s, &in, 0.05, &lo, &hi, &seen, &o);
    UT_EQ(seen, 1u << PAD_PAT_HARD_LANDING);
    /* failures switched off: the patterns play but are not felt */
    pad_settings_default(&s);
    s.intensity = 1.0;
    s.fx[PAD_FX_FAIL] = false;
    s.fx[PAD_FX_ROTOR] = s.fx[PAD_FX_DRIVE] = false;
    in = hin_hover();
    run(&h, &s, &in, 2.0, &lo, &hi, NULL, &o);
    in.act_jam = true;
    run(&h, &s, &in, 0.1, &lo, &hi, NULL, &o);
    UT_ASSERT(lo < 0.05 && hi < 0.05);
    /* the failure patterns are distinct: no two have the same steps */
    for (a = 0; a < PAD_PAT_COUNT; a++) {
        UT_ASSERT(pad_patterns[a].n > 0);
        for (b = a + 1; b < PAD_PAT_COUNT; b++) {
            bool same = pad_patterns[a].n == pad_patterns[b].n &&
                        memcmp(pad_patterns[a].steps, pad_patterns[b].steps,
                               sizeof(pad_step_t) * (size_t)pad_patterns[a].n) == 0;
            UT_ASSERT(!same);
        }
    }
}

static void t_haptics_cues_and_triggers(void)
{
    pad_haptics_t h;
    pad_settings_t s;
    pad_hin_t in = hin_hover();
    pad_hout_t o;
    double lo, hi;
    pad_settings_default(&s);
    s.intensity = 1.0;
    s.fx[PAD_FX_ROTOR] = s.fx[PAD_FX_DRIVE] = false;
    pad_haptics_reset(&h);
    run(&h, &s, &in, 0.5, &lo, &hi, NULL, &o);
    /* pedal force gradient on both triggers */
    UT_EQ(o.trig[0].data[0], PAD_TRIG_MODE_FEEDBACK);
    UT_EQ(o.trig[1].data[0], PAD_TRIG_MODE_FEEDBACK);
    /* detent click */
    in.detent_click = true;
    pad_haptics_step(&h, &s, &in, 0.01, &o);
    UT_ASSERT(o.fx[PAD_FX_DETENT] > 0.0 && o.hi > 0.3);
    /* soft stop: knocking low motor and stiffer pedal triggers */
    in.cue.stop = 0.6;
    in.stop_push = 1.0;
    run(&h, &s, &in, 0.5, &lo, &hi, NULL, &o);
    UT_ASSERT(lo >= PAD_STOP_LO);
    UT_EQ(o.trig[1].data[0], PAD_TRIG_MODE_FEEDBACK);
    UT_EQ(o.trig[1].data[PAD_TRIG_FORCE_BYTE] & 0x7u, (unsigned)(PAD_TRIG_STRENGTH_MAX - 1));
    /* shaker: rattling high motor, vibrating triggers */
    in.stop_push = 0.0;
    in.cue.shaker = 1.0;
    in.cue.src = HAL_CUE_SRC_BANK;
    run(&h, &s, &in, 0.5, &lo, &hi, NULL, &o);
    UT_ASSERT(hi >= PAD_SHAKER_HI + PAD_SHAKER_GROW - 1e-9);
    UT_EQ(o.trig[0].data[0], PAD_TRIG_MODE_VIBRATION);
    UT_EQ(o.trig[0].data[PAD_TRIG_FREQ_BYTE], PAD_TRIG_SHAKER_HZ);
    /* R2 lever: soft stop as a wall from its zone, detent as a firmer zone */
    in.cue.shaker = 0.0;
    in.cue.stop = 0.75;
    s.coll_mode = PAD_COLL_R2;
    pad_haptics_step(&h, &s, &in, 0.01, &o);
    {
        uint32_t packed = 0u;
        int k;
        for (k = 0; k < PAD_TRIG_FORCE_BYTES; k++) {
            packed |= (uint32_t)o.trig[1].data[PAD_TRIG_FORCE_BYTE + k] << (8 * k);
        }
        UT_EQ((packed >> (3 * 5)) & 7u, (unsigned)(PAD_TRIG_DETENT_STRENGTH - 1));
        UT_EQ((packed >> (3 * 7)) & 7u, (unsigned)(PAD_TRIG_STOP_STRENGTH - 1));
        UT_EQ((packed >> (3 * 9)) & 7u, (unsigned)(PAD_TRIG_STOP_STRENGTH - 1));
        UT_EQ((packed >> (3 * 2)) & 7u, (unsigned)(s.pedal_feel - 1));
    }
    UT_EQ(o.trig[0].data[0], PAD_TRIG_MODE_OFF);
    /* triggers switched off */
    s.out[PAD_OUT_TRIGGERS] = false;
    pad_haptics_step(&h, &s, &in, 0.01, &o);
    UT_EQ(o.trig[0].data[0], PAD_TRIG_MODE_OFF);
    UT_EQ(o.trig[1].data[0], PAD_TRIG_MODE_OFF);
}

static void t_trigger_encoding(void)
{
    pad_trig_t t;
    uint8_t pkt[PAD_DS5_SIZE];
    pad_trig_t two[2];
    pad_trig_feedback(&t, 0, PAD_TRIG_STRENGTH_MAX);
    UT_EQ(t.data[0], 0x21);
    UT_EQ(t.data[1], 0xFF);
    UT_EQ(t.data[2], 0x03);
    UT_EQ(t.data[3], 0xFF);
    UT_EQ(t.data[4], 0xFF);
    UT_EQ(t.data[5], 0xFF);
    UT_EQ(t.data[6], 0x3F);
    pad_trig_feedback(&t, 5, 1);
    UT_EQ(t.data[1], 0xE0);
    UT_EQ(t.data[2], 0x03);
    UT_EQ(t.data[3], 0x00);
    pad_trig_vibration(&t, 0, 1, 25);
    UT_EQ(t.data[0], 0x26);
    UT_EQ(t.data[9], 25);
    pad_trig_feedback(&t, 0, 0);
    UT_EQ(t.data[0], 0x05);
    pad_trig_off(&two[0]);
    pad_trig_feedback(&two[1], 0, 2);
    pad_ds5_packet(pkt, two, 0x0Eu, true);
    UT_EQ(pkt[0], 0x0C);
    UT_EQ(pkt[1], 0x11);
    UT_EQ(pkt[8], 1);
    UT_EQ(pkt[10], 0x21);
    UT_EQ(pkt[21], 0x05);
    UT_EQ(pkt[43], 0x0E);
}

static void t_haptics_lights(void)
{
    pad_haptics_t h;
    pad_settings_t s;
    pad_hin_t in = hin_hover();
    pad_hout_t o;
    int i;
    bool red = false, dim = false;
    pad_settings_default(&s);
    pad_haptics_reset(&h);
    pad_haptics_step(&h, &s, &in, 0.01, &o);
    UT_EQ(memcmp(o.rgb, s.calm, PAD_RGB), 0);
    UT_EQ(o.player, PAD_PLAYER_LANE_A | PAD_PLAYER_LANE_B | PAD_PLAYER_LANE_C);
    UT_EQ(o.mute, false);
    in.master_caution = true;
    in.lane_engaged[1] = false;
    in.ap_engaged = false;
    pad_haptics_step(&h, &s, &in, 0.01, &o);
    UT_EQ(memcmp(o.rgb, pad_colours[PAD_COL_CAUTION], PAD_RGB), 0);
    UT_EQ(o.player, PAD_PLAYER_LANE_A | PAD_PLAYER_LANE_C);
    UT_EQ(o.mute, true);
    in.master_warning = true;
    for (i = 0; i < 100; i++) {
        pad_haptics_step(&h, &s, &in, 0.01, &o);
        red |= memcmp(o.rgb, pad_colours[PAD_COL_WARNING], PAD_RGB) == 0;
        dim |= memcmp(o.rgb, pad_colours[PAD_COL_WARNING_DIM], PAD_RGB) == 0;
    }
    UT_ASSERT(red && dim); /* flashing */
    s.out[PAD_OUT_PLAYER] = false;
    s.out[PAD_OUT_MUTE] = false;
    pad_haptics_step(&h, &s, &in, 0.01, &o);
    UT_EQ(o.player, 0);
    UT_EQ(o.mute, false);
}

static void t_pad_settings(void)
{
    pad_settings_t s, r;
    char json[PAD_MSG_LEN];
    const char *path = "build_pad_settings_test.cfg";
    pad_settings_default(&s);
    UT_NEAR(s.intensity, PAD_INTENSITY_DEFAULT, 1e-12);
    UT_EQ(pad_settings_set(&s, "intensity", "0.4"), true);
    UT_EQ(pad_settings_set(&s, "intensity", "1.5"), false);
    UT_EQ(pad_settings_set(&s, "fx.shaker", "0"), true);
    UT_EQ(pad_settings_set(&s, "fx.nothing", "0"), false);
    UT_EQ(pad_settings_set(&s, "out.lightbar", "off"), true);
    UT_EQ(pad_settings_set(&s, "coll", "r2"), true);
    UT_EQ(pad_settings_set(&s, "coll", "wheel"), false);
    UT_EQ(pad_settings_set(&s, "pedal_feel", "9"), false);
    UT_EQ(pad_settings_set(&s, "pedal_feel", "4"), true);
    UT_EQ(pad_settings_set(&s, "calm", "10,20,30"), true);
    UT_EQ(pad_settings_set(&s, "calm", "10,20,300"), false);
    UT_EQ(pad_settings_set(&s, "select", "DualSense \"Edge\""), true);
    UT_EQ(pad_settings_set(&s, "bogus", "1"), false);
    UT_EQ(pad_settings_save(&s, path), true);
    pad_settings_default(&r);
    UT_EQ(pad_settings_load(&r, path), true);
    (void)remove(path);
    UT_NEAR(r.intensity, 0.4, 1e-9);
    UT_EQ(r.fx[PAD_FX_SHAKER], false);
    UT_EQ(r.out[PAD_OUT_LIGHTBAR], false);
    UT_EQ(r.coll_mode, PAD_COLL_R2);
    UT_EQ(r.pedal_feel, 4);
    UT_EQ(r.calm[2], 30);
    UT_EQ(strcmp(r.select, s.select), 0);
    UT_EQ(pad_settings_load(&r, "no/such/file.cfg"), false);
    UT_ASSERT(pad_settings_json(&s, json, sizeof(json)) > 0);
    UT_ASSERT(strstr(json, "\"shaker\":false") != NULL);
    UT_ASSERT(strstr(json, "\"select\":\"DualSense \\\"Edge\\\"\"") != NULL);
}

/* The tests link the backend built without SDL3: it must find nothing and accept nothing. */
static void t_pad_backend_without_sdl(void)
{
    char err[PAD_ERR_LEN];
    pad_dev_t d[PAD_MAX_DEVS];
    pad_raw_t r;
    uint8_t rgb[PAD_RGB] = { 0, 0, 0 };
    UT_EQ(strcmp(pad_native_backend(), "none"), 0);
    UT_EQ(pad_native_init(err, sizeof(err)), false);
    UT_ASSERT(strstr(err, "SDL3") != NULL);
    UT_EQ(pad_native_list(d, PAD_MAX_DEVS), 0);
    UT_EQ(pad_native_poll(&r), PAD_EV_NONE);
    UT_EQ(pad_native_open(0u, NULL, err, sizeof(err)), false);
    UT_EQ(pad_native_rumble(0.5, 0.5, 100u), false);
    UT_EQ(pad_native_lightbar(rgb), false);
    pad_native_close();
    pad_native_shutdown();
}

/* R1 held with the right stick turns the IG's camera: no camera change on release, the pedals hold
   the value they had, the lever does not move; a tap still changes the camera. */
static void t_pad_r1_look(void)
{
    pad_map_t m;
    pad_map_out_t o;
    pad_raw_t r = raw_rest();
    double ped0, coll0;
    pad_map_reset(&m, 0.5);
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.5, &o);
    r.ax[PAD_AX_RX] = 0.6; /* pedals right */
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.5, &o);
    UT_ASSERT(m.active);
    ped0 = m.ped;
    coll0 = m.coll;
    UT_ASSERT(ped0 > 0.0);
    press(&r, PAD_BTN_R1);
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.5, &o);
    r.ax[PAD_AX_RX] = -1.0; /* full left: looks left, the pedals stay */
    r.ax[PAD_AX_RY] = -1.0; /* full up: looks up, the lever stays */
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.1, false, 0.5, &o);
    UT_NEAR(o.look_x, -1.0, 1e-12);
    UT_NEAR(o.look_y, 1.0, 1e-12);
    UT_NEAR(m.ped, ped0, 1e-12);
    UT_NEAR(m.coll, coll0, 1e-12);
    r = raw_rest();
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.5, &o);
    UT_EQ(o.act[PAD_ACT_CAMERA], false); /* a look, not a tap */
    UT_NEAR(o.look_x, 0.0, 1e-12);
    press(&r, PAD_BTN_R1);
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.5, &o);
    r = raw_rest();
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.5, &o);
    UT_EQ(o.act[PAD_ACT_CAMERA], true); /* a tap */
}

/* The IG's menu: new presses of the menu buttons are counted; held buttons are no presses
   afterwards. */
static void t_pad_menu_step(void)
{
    pad_map_t m;
    pad_map_out_t o;
    pad_raw_t r = raw_rest();
    uint32_t c[PAD_MENU_KEYS];
    memset(c, 0, sizeof(c));
    pad_map_reset(&m, 0.5);
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, false, 0.5, &o);
    press(&r, PAD_BTN_DOWN);
    pad_map_menu_step(&m, &r, c);
    pad_map_menu_step(&m, &r, c); /* held: once */
    r = raw_rest();
    pad_map_menu_step(&m, &r, c);
    press(&r, PAD_BTN_DOWN);
    pad_map_menu_step(&m, &r, c);
    press(&r, PAD_BTN_CROSS);
    pad_map_menu_step(&m, &r, c);
    press(&r, PAD_BTN_OPTIONS);
    press(&r, PAD_BTN_CIRCLE);
    press(&r, PAD_BTN_UP);
    press(&r, PAD_BTN_LEFT);
    press(&r, PAD_BTN_RIGHT);
    pad_map_menu_step(&m, &r, c);
    UT_EQ(c[PAD_MENU_DOWN], 2u);
    UT_EQ(c[PAD_MENU_SELECT], 1u);
    UT_EQ(c[PAD_MENU_TOGGLE], 1u);
    UT_EQ(c[PAD_MENU_BACK], 1u);
    UT_EQ(c[PAD_MENU_UP], 1u);
    UT_EQ(c[PAD_MENU_LEFT], 1u);
    UT_EQ(c[PAD_MENU_RIGHT], 1u);
    /* back to flying with cross and D-pad down still held: no hover, no engines down */
    pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, true, 0.5, &o);
    UT_EQ(o.act[PAD_ACT_HOVER], false);
    UT_EQ(o.act[PAD_ACT_PAUSE], false);
    {
        int i, downs = 0;
        for (i = 0; i < 150; i++) {
            pad_map_step(&m, &r, PAD_COLL_STICK, NULL, 0.01, true, 0.5, &o);
            downs += o.act[PAD_ACT_ENG_DOWN] ? 1 : 0;
        }
        UT_EQ(downs, 0);
    }
    UT_EQ(pad_button_index("r1"), PAD_BTN_R1);
    UT_EQ(pad_button_index("options"), PAD_BTN_OPTIONS);
    UT_EQ(pad_button_index("nope"), -1);
    UT_EQ(pad_axis_index("ry"), PAD_AX_RY);
}

/** Value of `const NAME = <number>` in input.js; NAN when absent. */
static double js_const(const char *src, const char *name)
{
    char key[64];
    const char *p;
    snprintf(key, sizeof(key), "const %s = ", name);
    p = strstr(src, key);
    return p != NULL ? strtod(p + strlen(key), NULL) : NAN;
}

/* The mapping constants of the simulator and of the ground station are the same. */
static void t_pad_mapping_matches_input_js(void)
{
    static char src[65536];
    static const char *const paths[] = { "groundstation/js/input.js", "../groundstation/js/input.js",
                                         "../../groundstation/js/input.js" };
    FILE *f = NULL;
    size_t n;
    unsigned i;
    for (i = 0; i < UT_COUNT(paths) && f == NULL; i++) {
        f = fopen(paths[i], "rb");
    }
    UT_ASSERT(f != NULL);
    if (f == NULL) {
        return;
    }
    n = fread(src, 1, sizeof(src) - 1u, f);
    fclose(f);
    src[n] = '\0';
    UT_NEAR(js_const(src, "DEAD"), PAD_DEAD, 1e-12);
    UT_NEAR(js_const(src, "TRIG_DEAD"), PAD_TRIG_DEAD, 1e-12);
    UT_NEAR(js_const(src, "FINE"), PAD_FINE, 1e-12);
    UT_NEAR(js_const(src, "COLL_RATE_PAD"), PAD_COLL_RATE, 1e-12);
    UT_NEAR(js_const(src, "TAKEOVER"), PAD_TAKEOVER, 1e-12);
    UT_NEAR(js_const(src, "ENG_DOWN_HOLD_MS") / 1000.0, PAD_ENG_DOWN_HOLD_S, 1e-12);
    UT_NEAR(js_const(src, "BACKUP_HOLD_MS") / 1000.0, PAD_BACKUP_HOLD_S, 1e-12);
    UT_NEAR(js_const(src, "RBRK_HOLD_MS") / 1000.0, PAD_RBRK_HOLD_S, 1e-12);
    UT_ASSERT(strstr(src, "CREATE: 8") != NULL && PAD_BTN_SHARE == 8); /* the BACKUP FCS hold button */
    UT_ASSERT(strstr(src, "CROSS: 0, CIRCLE: 1, SQUARE: 2, TRIANGLE: 3, L1: 4, R1: 5, L2: 6, R2: 7, OPTIONS: 9, L3: 10, R3: 11, UP: 12, DOWN: 13") != NULL);
    UT_EQ(PAD_BTN_L3, 10); /* the rotor brake hold button */
    UT_EQ(PAD_BTN_OPTIONS, 9);
    UT_EQ(PAD_BTN_UP, 12);
    UT_EQ(PAD_BTN_DOWN, 13);
}

void suite_pad(void);
void suite_pad(void)
{
    static const ut_case_t cases[] = {
        { "pad: dead zones", t_pad_deadzones },
        { "pad: axes, take-over, fine stick, lever", t_pad_map_axes_and_takeover },
        { "pad: buttons and actions", t_pad_map_buttons },
        { "pad: R1 tap and look", t_pad_r1_look },
        { "pad: image generator menu", t_pad_menu_step },
        { "pad: lever detent notch and soft stop", t_pad_lever_feel },
        { "pad: rumble from the aircraft", t_haptics_rumble },
        { "pad: failure and event patterns", t_haptics_events },
        { "pad: cues on the motors and triggers", t_haptics_cues_and_triggers },
        { "pad: DualSense trigger and LED encoding", t_trigger_encoding },
        { "pad: lightbar, player and mute LEDs", t_haptics_lights },
        { "pad: settings file and JSON", t_pad_settings },
        { "pad: backend without SDL3", t_pad_backend_without_sdl },
        { "pad: mapping equals the ground station's", t_pad_mapping_matches_input_js },
    };
    (void)ut_run("Game controller", cases, UT_COUNT(cases));
}
