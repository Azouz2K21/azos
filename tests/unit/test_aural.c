/**
 * @file test_aural.c
 * @brief Unit tests of the aural alert sequencer (sim/aural.c) and of the controller's link to the
 *        image generator through the virtual controller (sim/pad_sim.c: R1 tap and look, the
 *        menu buttons, the lever put in the detent). The simulator is test equipment: no
 *        requirement IDs.
 */
#include <string.h>

#include "aural.h"
#include "pad_sim.h"
#include "ut.h"
#include "world.h"

static world_t W;

/* A warning sounds at once, then every AURAL_REPEAT_S until acknowledged; nothing while paused. */
static void t_warning_repeats(void)
{
    aural_t a;
    double t;
    int n = 0;
    aural_init(&a);
    UT_ASSERT(!aural_step(&a, 0.0, false, 0u, NULL, 0));
    UT_ASSERT(aural_step(&a, 1.0, false, 3u, NULL, 0)); /* message 2 (ROTOR LOW) */
    UT_EQ(a.kind, AURAL_WARNING);
    UT_EQ(a.msg, 2);
    for (t = 1.01; t < 1.0 + 3.0 * AURAL_REPEAT_S - 0.01; t += 0.01) {
        n += aural_step(&a, t, false, 3u, NULL, 0) ? 1 : 0;
    }
    UT_EQ(n, 2); /* at 1 + 5 s and 1 + 10 s */
    UT_ASSERT(!aural_step(&a, 30.0, true, 3u, NULL, 0)); /* paused */
    UT_ASSERT(aural_step(&a, 30.0, false, 3u, NULL, 0));
    /* acknowledged: silent */
    n = 0;
    for (t = 30.01; t < 60.0; t += 0.05) {
        n += aural_step(&a, t, false, 0u, NULL, 0) ? 1 : 0;
    }
    UT_EQ(n, 0);
}

/* A caution sounds once; again only after it was acknowledged or went away; advisories never;
   alerts are spaced by AURAL_GAP_S; the warning goes first. */
static void t_cautions_once(void)
{
    aural_t a;
    aural_cas_t c[3];
    double t;
    int n = 0;
    aural_init(&a);
    c[0].msg = 10; /* HYD 1 PRESS */
    c[0].level = (uint8_t)CAS_CAUTION;
    c[0].unack = true;
    c[1].msg = 23; /* GNSS FAIL: advisory */
    c[1].level = (uint8_t)CAS_ADVISORY;
    c[1].unack = true;
    c[2].msg = 12; /* OEI */
    c[2].level = (uint8_t)CAS_CAUTION;
    c[2].unack = true;
    UT_ASSERT(aural_step(&a, 0.0, false, 1u, c, 3)); /* the warning first */
    UT_EQ(a.kind, AURAL_WARNING);
    UT_ASSERT(!aural_step(&a, 0.5, false, 1u, c, 3)); /* spacing */
    UT_ASSERT(aural_step(&a, AURAL_GAP_S, false, 1u, c, 3));
    UT_EQ(a.kind, AURAL_CAUTION);
    UT_EQ(a.msg, 10);
    UT_ASSERT(aural_step(&a, 2.0 * AURAL_GAP_S, false, 1u, c, 3)); /* the warning repeats at 5 s, OEI waits */
    UT_EQ(a.kind, AURAL_WARNING);
    UT_ASSERT(aural_step(&a, 3.0 * AURAL_GAP_S, false, 1u, c, 3));
    UT_EQ(a.msg, 12);
    for (t = 3.0 * AURAL_GAP_S; t < 9.0; t += 0.01) {
        n += (aural_step(&a, t, false, 0u, c, 3) && a.kind == AURAL_CAUTION) ? 1 : 0;
    }
    UT_EQ(n, 0); /* each caution once */
    c[0].unack = false; /* acknowledged, then it comes back */
    (void)aural_step(&a, 10.0, false, 0u, c, 3);
    c[0].unack = true;
    UT_ASSERT(aural_step(&a, 20.0, false, 0u, c, 3));
    UT_EQ(a.msg, 10);
}

static void t_clip_names(void)
{
    char s[32];
    aural_clip_name("ENG 1 FAIL", s, sizeof(s));
    UT_ASSERT(strcmp(s, "eng-1-fail") == 0);
    aural_clip_name("ACT RIGHT DEGRADED", s, sizeof(s));
    UT_ASSERT(strcmp(s, "act-right-degraded") == 0);
    aural_clip_name("  OEI ", s, sizeof(s));
    UT_ASSERT(strcmp(s, "oei") == 0);
    aural_clip_name("ROTOR LOW", s, 6);
    UT_ASSERT(strcmp(s, "rotor") == 0);
    UT_ASSERT(strcmp(aural_kind_name(AURAL_CAUTION), "caution") == 0);
}

/** Poll the controller module for dt seconds from t. */
static double poll_for(double t, double dt)
{
    pad_req_t req;
    double end = t + dt;
    for (; t < end; t += 0.005) {
        memset(&req, 0, sizeof(req));
        pad_sim_poll(&W, t, false, &req);
    }
    return t;
}

/* The virtual controller: R1 tapped is the next camera, R1 held with the right stick a look (no
   camera change); with the IG's menu open the buttons count for the menu and the cockpit does not
   move; the lever goes to the detent on request and stays there. */
static void t_virtual_controller(void)
{
    uint32_t c[PAD_MENU_KEYS];
    double t = 1.0, x, y;
    unsigned cam;
    memset(&W, 0, sizeof(W));
    W.ck.coll = 0.2;
    pad_sim_init(&W, "", false);
    cam = pad_sim_camera_count();
    UT_ASSERT(!pad_sim_command(&W, "pad press nope"));
    UT_ASSERT(!pad_sim_command(&W, "pad axis rx 2"));
    UT_ASSERT(pad_sim_command(&W, "pad press r1"));
    t = poll_for(t, 0.3);
    UT_EQ(pad_sim_camera_count(), cam + 1u);
    UT_ASSERT(pad_sim_active());
    UT_ASSERT(pad_sim_command(&W, "pad press r1 1.0"));
    t = poll_for(t, 0.1);
    UT_ASSERT(pad_sim_command(&W, "pad axis rx 1"));
    t = poll_for(t, 0.1);
    pad_sim_look(&x, &y);
    UT_NEAR(x, 1.0, 1e-9);
    UT_NEAR(W.ck.ped, 0.0, 1e-9); /* the pedals keep their value from before R1 */
    UT_ASSERT(pad_sim_command(&W, "pad axis rx 0"));
    t = poll_for(t, 1.0);
    UT_EQ(pad_sim_camera_count(), cam + 1u); /* a look, not a tap */
    pad_sim_look(&x, &y);
    UT_NEAR(x, 0.0, 0.0);
    /* the menu */
    pad_sim_set_menu(true);
    UT_ASSERT(pad_sim_command(&W, "pad press down"));
    t = poll_for(t, 0.3);
    UT_ASSERT(pad_sim_command(&W, "pad press cross"));
    UT_ASSERT(pad_sim_command(&W, "pad axis lx 1"));
    t = poll_for(t, 0.3);
    pad_sim_menu_counts(c);
    UT_EQ(c[PAD_MENU_DOWN], 1u);
    UT_EQ(c[PAD_MENU_SELECT], 1u);
    UT_NEAR(W.ck.lat, 0.0, 0.0); /* the stick does not fly in the menu */
    pad_sim_set_menu(false);
    UT_ASSERT(pad_sim_command(&W, "pad axis lx 0"));
    /* ENGAGE with the controller: the lever to the detent, where it stays */
    pad_sim_lever(&W, 0.5);
    UT_NEAR(W.ck.coll, 0.5, 0.0);
    t = poll_for(t, 0.5);
    UT_NEAR(W.ck.coll, 0.5, 1e-9);
    /* D-pad right ("ap next") with the lever elsewhere: the lever goes to the detent and the mode
       button waits for the flight computers' lever filter (a timed command), as ENGAGE does */
    W.lane[0].tlm_ok = true;
    W.lane[0].relay = true;
    W.lane[0].run = LP_RUNNING;
    pad_sim_lever(&W, 0.8);
    t = poll_for(t, 0.1);
    W.btn_seen = 0u;
    UT_EQ(W.n_sched, 0u);
    UT_ASSERT(pad_sim_command(&W, "pad press right"));
    t = poll_for(t, 0.1);
    UT_NEAR(W.ck.coll, 0.5, 1e-9);
    UT_EQ(W.n_sched, 1u);
    UT_EQ(W.btn_seen, 0u);
    UT_ASSERT(pad_sim_command(&W, "pad virtual off"));
    UT_ASSERT(!pad_sim_active());
    pad_sim_shutdown(&W);
}

void suite_aural(void);
void suite_aural(void)
{
    static const ut_case_t cases[] = {
        { "aural: a warning repeats until acknowledged", t_warning_repeats },
        { "aural: cautions once, spaced, after the warning", t_cautions_once },
        { "aural: clip names from the texts", t_clip_names },
        { "controller: virtual R1 tap and look, menu, lever to the detent", t_virtual_controller },
    };
    (void)ut_run("Aural alerts and the controller's IG link", cases, UT_COUNT(cases));
}
