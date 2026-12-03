/**
 * @file test_ecu_scenarios.c
 * @brief Closed-loop scenario tests of the engine control units (apps/ecu, sim/ecu_host.c): the
 *        units beside the lanes in shadow (pull request 1: the lanes drive the fuel metering
 *        units), the units with authority ("ecu authority on") in the hover, the cruise and a
 *        collective pull, the units governing alone when the three lanes halt, a channel
 *        change-over in flight and the loss of both channels, and the lanes reading the units'
 *        status on the engine bus. Design and the measured numbers:
 *        docs/design/engine-control-units.md section 10.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "commands.h"
#include "ecu.h"
#include "ecu_host.h"
#include "hal.h"
#include "ut.h"
#include "world.h"

static world_t W;

/* ---- Helpers ---------------------------------------------------------------------------------- */

/** Rotor speed seen over a run. */
typedef struct {
    double lo, hi;
} band_t;

static void band_reset(band_t *b)
{
    b->lo = b->hi = heli_nr(&W.heli);
}

static void run(double s, band_t *b)
{
    long n = (long)(s * WORLD_STEPS_PER_S + 0.5);
    while (n-- > 0) {
        world_step(&W);
        sim_tick(&W);
        if (b != NULL) {
            b->lo = fmin(b->lo, heli_nr(&W.heli));
            b->hi = fmax(b->hi, heli_nr(&W.heli));
        }
    }
}

static void boot(heli_reset_t mode, bool authority)
{
    world_init(&W, "");
    if (authority) {
        UT_ASSERT(sim_command(&W, "ecu authority on"));
    }
    if (mode != HELI_RESET_GROUND) {
        world_reset(&W, mode);
    }
    run(2.0, NULL);
}

static void cmd(const char *c)
{
    UT_ASSERT(sim_command(&W, c));
}

static const ecu_t *chan(unsigned e, unsigned c)
{
    return &W.ecu.ch[e][c].ecu;
}

static bool caution(unsigned e, unsigned c)
{
    return (W.ecu.ch[e][c].io.dout & ECU_DOUT_CAUTION) != 0u;
}

static void say_band(const char *what, const band_t *b)
{
    if (!ut_listing()) printf("    %s: rotor %.2f to %.2f %%\n", what, b->lo, b->hi);
}

static void say_stats(const char *what, const ecu_host_stats_t *s)
{
    if (!ut_listing()) {
        printf("    %s: %u frames compared, |unit - metered| mean %.4f max %.4f, %u over %.2f%s%s\n", what, s->frames,
               (s->frames > 0u) ? s->sum_dwf / (double)s->frames : 0.0, s->max_dwf, s->over, ECUH_SHADOW_WF_TOL,
               (s->over > 0u) ? ", first: " : "", (s->over > 0u) ? s->first : "");
    }
}

/** A collective pull of 0.15 in 1 s from where the lever is, held 8 s, and back in 1 s. */
static void pull(band_t *b)
{
    double c0 = W.ck.coll;
    int k;
    band_reset(b);
    for (k = 0; k < 100; k++) {
        W.ck.coll = c0 + 0.15 * (double)(k + 1) / 100.0;
        run(0.01, b);
    }
    run(8.0, b);
    for (k = 0; k < 100; k++) {
        W.ck.coll = c0 + 0.15 * (double)(99 - k) / 100.0;
        run(0.01, b);
    }
    run(6.0, b);
}

/* ---- Cases ------------------------------------------------------------------------------------ */

/* Shadow: the lanes drive; each unit runs its start and governor beside them on the same engine.
   @verifies HLR-ECU-001 HLR-ECU-005 HLR-ECU-007 HLR-ECU-008 HLR-FCS-400 LLR-ECU-FCS-001 LLR-ECU-BUS-001 */
static void s_shadow(void)
{
    ecu_host_stats_t s;
    unsigned e;
    boot(HELI_RESET_GROUND, false);
    UT_ASSERT(!W.ecu.authority);
    UT_ASSERT(strcmp(ecu_host_state(&W, 0), "A") == 0 && strcmp(ecu_host_state(&W, 1), "A") == 0);
    W.ck.eng_sw[0] = W.ck.eng_sw[1] = HAL_ENG_SW_FLY;
    run(45.0, NULL);
    for (e = 0; e < HAL_ENGINES; e++) {
        UT_EQ(chan(e, 0)->e.state, ECU_ENG_FLY);
        UT_EQ(chan(e, 1)->e.state, ECU_ENG_FLY);
        UT_EQ(chan(e, 0)->e.abort_reason, ECU_ABORT_NONE);
        UT_EQ(chan(e, 0)->mode, ECU_MODE_SUPERVISED);
        UT_EQ(chan(e, 0)->heard, 0x7u);
        UT_ASSERT(chan(e, 0)->ground);
    }
    s = ecu_host_stats_take();
    say_stats("ground start and run-up, the lanes driving", &s);
    run(10.0, NULL);
    s = ecu_host_stats_take();
    say_stats("ground run", &s);
    UT_ASSERT(s.frames > 0u && s.over == 0u && s.changeovers == 0u && s.autonomous == 0u);
    boot(HELI_RESET_HOVER, false);
    run(13.0, NULL);
    (void)ecu_host_stats_take();
    run(20.0, NULL);
    s = ecu_host_stats_take();
    say_stats("hover", &s);
    UT_ASSERT(s.frames > 0u && s.over == 0u);
    UT_ASSERT(!chan(0, 0)->ground);
    boot(HELI_RESET_CRUISE, false);
    run(13.0, NULL);
    (void)ecu_host_stats_take();
    run(20.0, NULL);
    s = ecu_host_stats_take();
    say_stats("cruise", &s);
    UT_ASSERT(s.frames > 0u && s.over == 0u);
}

/* Authority: the units drive the fuel metering units; the rotor speed against the lanes driving.
   @verifies HLR-ECU-008 HLR-ECU-009 HLR-ECU-010 */
static void s_authority(void)
{
    band_t lanes_b, ecu_b, b;
    ecu_host_stats_t s;
    /* the same collective pull from the hover, the lanes then the units driving */
    boot(HELI_RESET_HOVER, false);
    run(13.0, NULL);
    pull(&lanes_b);
    say_band("collective pull in the hover, the lanes driving", &lanes_b);
    boot(HELI_RESET_HOVER, true);
    run(13.0, NULL);
    (void)ecu_host_stats_take();
    pull(&ecu_b);
    say_band("collective pull in the hover, the units driving", &ecu_b);
    s = ecu_host_stats_take();
    UT_ASSERT(s.reversion == 0u && s.changeovers == 0u && s.autonomous == 0u);
    UT_ASSERT(ecu_b.lo > 97.0 && ecu_b.hi < 103.0);
    UT_ASSERT(!W.fmu_reversion && !W.heli.crashed);
    /* authority given in flight: no step */
    boot(HELI_RESET_CRUISE, false);
    run(13.0, NULL);
    band_reset(&b);
    cmd("ecu authority on");
    run(20.0, &b);
    say_band("cruise, authority given to the units in flight", &b);
    UT_ASSERT(b.lo > 98.5 && b.hi < 101.5);
    UT_EQ(chan(0, 0)->e.state, ECU_ENG_FLY);
    UT_EQ(chan(1, 0)->e.state, ECU_ENG_FLY);
}

/* The three lanes halt: no supervision; each unit governs alone on its own lever.
   @verifies HLR-ECU-006 HLR-ECU-018 */
static void s_lanes_silent(void)
{
    band_t b, rev;
    ecu_host_stats_t s;
    unsigned e;
    /* before: the fuel metering units' reversion governors */
    boot(HELI_RESET_HOVER, false);
    run(13.0, NULL);
    band_reset(&rev);
    cmd("fault common halt");
    run(10.0, &rev);
    say_band("three lanes halt in the hover, metering units on their reversion governors", &rev);
    UT_ASSERT(W.fmu_reversion);
    /* after: the units */
    boot(HELI_RESET_HOVER, true);
    run(13.0, NULL);
    (void)ecu_host_stats_take();
    band_reset(&b);
    cmd("fault common halt");
    run(0.11, &b);
    UT_EQ(chan(0, 0)->mode, ECU_MODE_SUPERVISED); /* the last references held */
    run(0.05, &b);
    for (e = 0; e < HAL_ENGINES; e++) {
        UT_EQ(chan(e, 0)->mode, ECU_MODE_AUTONOMOUS);
        UT_EQ(chan(e, 1)->mode, ECU_MODE_AUTONOMOUS);
        UT_ASSERT(ecu_fault_active(chan(e, 0), ECU_FLT_LANES_LOST));
    }
    UT_ASSERT(strcmp(ecu_host_state(&W, 0), "A AUTO") == 0);
    run(10.0, &b);
    say_band("three lanes halt in the hover, the units governing alone", &b);
    s = ecu_host_stats_take();
    UT_ASSERT(s.autonomous > 0u && s.reversion == 0u && s.changeovers == 0u);
    UT_ASSERT(!W.fmu_reversion);
    UT_ASSERT(b.lo > 98.0 && b.hi < 102.0);
    for (e = 0; e < HAL_ENGINES; e++) {
        UT_ASSERT(!caution(e, 0) && !caution(e, 1)); /* not a failure of the unit */
        UT_EQ(chan(e, 0)->e.state, ECU_ENG_FLY);
        UT_NEAR(chan(e, 0)->nr_ref, ECU_NR_REF_AUTO, 0.0);
    }
}

/* A channel lost in flight, then both.
   @verifies HLR-ECU-012 HLR-ECU-013 HLR-ECU-014 HLR-ECU-018 */
static void s_changeover(void)
{
    band_t b;
    ecu_host_stats_t s;
    boot(HELI_RESET_CRUISE, true);
    run(13.0, NULL);
    (void)ecu_host_stats_take();
    band_reset(&b);
    cmd("fault ecu 1 A coil");
    run(0.1, &b);
    UT_EQ(W.ecu.sel[0], 1u);
    UT_ASSERT(strcmp(ecu_host_state(&W, 0), "B") == 0);
    UT_ASSERT(chan(0, 0)->drive_fail);
    run(0.3, &b);
    UT_ASSERT(caution(0, 1) && !caution(1, 0));
    run(10.0, &b);
    say_band("cruise, channel A's coil open, change-over to B", &b);
    s = ecu_host_stats_take();
    if (!ut_listing()) printf("    no coil current for %u ms until B took over\n", s.reversion * ECU_FRAME_MS);
    UT_EQ(s.changeovers, 1u);
    UT_ASSERT(s.reversion <= ECU_DRIVE_FRAMES + 1u); /* the metering unit's own governor for the detection time */
    UT_ASSERT(b.lo > 99.0 && b.hi < 101.0);
    /* channel B halts too: the metering unit governs on its own */
    band_reset(&b);
    cmd("fault ecu 1 B halt");
    run(10.0, &b);
    say_band("cruise, then channel B halts: ENG 1 on its reversion governor", &b);
    UT_ASSERT(strcmp(ecu_host_state(&W, 0), "NONE") == 0);
    UT_ASSERT(W.fmu_reversion);
    s = ecu_host_stats_take();
    UT_ASSERT(s.reversion > 0u);
    UT_ASSERT(b.lo > 97.0 && b.hi < 103.0);
    /* both restart: channel B (selected) takes the running engine back */
    band_reset(&b);
    cmd("fault ecu 1 both none");
    run(10.0, &b);
    say_band("cruise, both channels restart, B resumes control", &b);
    UT_ASSERT(strcmp(ecu_host_state(&W, 0), "B") == 0);
    UT_EQ(chan(0, 1)->e.state, ECU_ENG_FLY);
    UT_ASSERT(!W.fmu_reversion);
    UT_ASSERT(b.lo > 98.0 && b.hi < 102.0);
}

/* The lanes read the units' status on the engine bus.
   @verifies HLR-ECU-015 LLR-ECU-BUS-002 */
static void s_status(void)
{
    hal_t *h;
    hal_ecu_status_t st;
    unsigned e, c;
    boot(HELI_RESET_HOVER, true);
    run(3.0, NULL);
    h = &W.lane[0].hal;
    for (e = 0; e < HAL_ENGINES; e++) {
        for (c = 0; c < ECU_CHANNELS; c++) {
            memset(&st, 0, sizeof(st));
            UT_EQ(h->ops->ecu_read(h->ctx, (azos_u8)e, (azos_u8)c, &st), HAL_OK);
            UT_EQ(st.control, c == 0);
            UT_ASSERT(st.healthy && !st.autonomous);
            UT_EQ(st.state, ECU_ENG_FLY);
            UT_EQ(st.abort_reason, ECU_ABORT_NONE);
            UT_EQ(st.faults, 0u);
            UT_EQ(st.info & 0x7u, 0x7u);
            UT_NEAR(st.nr_ref, chan(e, c)->e.nr_ref, 0.01);
            UT_NEAR(st.wf, chan(e, c)->e.wf, 0.002);
        }
    }
    UT_EQ(h->ops->ecu_read(h->ctx, 2u, 0u, &st), HAL_E_PARAM);
    UT_EQ(h->ops->ecu_read(h->ctx, 0u, 2u, &st), HAL_E_PARAM);
    UT_EQ(h->ops->ecu_read(h->ctx, 0u, 0u, NULL), HAL_E_PARAM);
    /* a channel's transceivers dead: its status goes stale; the other's shows it */
    cmd("fault ecu 2 B bus");
    run(0.5, NULL);
    UT_EQ(h->ops->ecu_read(h->ctx, 1u, 1u, &st), HAL_E_INVALID);
    UT_EQ(h->ops->ecu_read(h->ctx, 1u, 0u, &st), HAL_OK);
    UT_ASSERT(st.control);
    /* channel A of ENG 1 halts: B in control, its partner reported */
    cmd("fault ecu 1 A halt");
    run(0.5, NULL);
    UT_EQ(h->ops->ecu_read(h->ctx, 0u, 0u, &st), HAL_E_INVALID);
    UT_EQ(h->ops->ecu_read(h->ctx, 0u, 1u, &st), HAL_OK);
    UT_ASSERT(st.control && st.healthy);
    UT_ASSERT((st.faults & ECU_FW_PARTNER) != 0u);
    cmd("fault clear");
    UT_ASSERT(ecu_host_fault_text(&W, 0, 0) == NULL);
}

void suite_ecu_scenarios(void);

void suite_ecu_scenarios(void)
{
    static const ut_case_t cases[] = {
        { "engine control units: shadow beside the lanes, ground start, hover, cruise", s_shadow },
        { "engine control units: authority, a collective pull in the hover, given in the cruise", s_authority },
        { "engine control units: three lanes halt, each unit governs alone, no caution", s_lanes_silent },
        { "engine control units: change-over in the cruise, both channels lost, restart", s_changeover },
        { "engine control units: status on the engine bus read by a lane", s_status },
    };
    (void)ut_run("Engine control unit scenarios", cases, UT_COUNT(cases));
}
