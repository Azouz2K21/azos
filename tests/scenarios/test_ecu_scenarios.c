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

/** EUB_* bits lane A has published of either unit since the last boot(). */
static unsigned g_ecu_bits;

static void run(double s, band_t *b)
{
    long n = (long)(s * WORLD_STEPS_PER_S + 0.5);
    while (n-- > 0) {
        world_step(&W);
        sim_tick(&W);
        g_ecu_bits |= (unsigned)W.lane[0].fcs.p1.status.ecu[0] | (unsigned)W.lane[0].fcs.p1.status.ecu[1];
        if (b != NULL) {
            b->lo = fmin(b->lo, heli_nr(&W.heli));
            b->hi = fmax(b->hi, heli_nr(&W.heli));
        }
    }
}

static void boot(heli_reset_t mode, bool authority)
{
    world_init(&W, "");
    g_ecu_bits = 0u;
    UT_ASSERT(W.ecu.authority); /* the units drive the fuel metering units by default */
    if (!authority) {
        UT_ASSERT(sim_command(&W, "ecu authority off")); /* the lanes drive, for the "before" figures */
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
   * @verifies HLR-ECU-001 HLR-ECU-005 HLR-ECU-007 HLR-ECU-008 HLR-FCS-400 LLR-ECU-FCS-001 LLR-ECU-BUS-001 */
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
   * @verifies HLR-ECU-008 HLR-ECU-009 HLR-ECU-010 */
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
   * @verifies HLR-ECU-006 HLR-ECU-018 */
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
   * @verifies HLR-ECU-012 HLR-ECU-013 HLR-ECU-014 HLR-ECU-018 */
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
   * @verifies HLR-ECU-015 LLR-ECU-BUS-002 */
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

/* ---- Pull request 2: the units in control, the reversion and its alerts ----------------------- */

static bool has_cas(int lane, fcs_cas_t c)
{
    const msg_tlm_health_t *h = &W.lane[lane].tlm.health;
    int i;
    for (i = 0; i < h->n_cas && i < (int)FCS_CAS_MAX; i++) {
        if (h->cas[i] == (uint8_t)c) return true;
    }
    return false;
}

/** What a run on the ground or in flight showed of the engine annunciator and the alerts. */
typedef struct {
    double lamp_s[HAL_ENGINES];  /**< Time each ENG n FUEL REV lamp was lit, s. */
    double hold_s[HAL_ENGINES];  /**< Of it, time its master caution input was held off, s. */
    bool mc;                     /**< MASTER CAUTION lit at any step. */
    bool cas_rev;                /**< ENG 1 or ENG 2 FUEL REV listed by lane A at any step. */
    bool drive_gap;              /**< The channel in control of ENG 1 stopped driving at any step. */
    double n1_lo[HAL_ENGINES];   /**< Lowest N1, %. */
    double n1_hi[HAL_ENGINES];   /**< Highest N1, %. */
    band_t nr;                   /**< Rotor speed. */
} seen_t;

static void seen_reset(seen_t *s)
{
    unsigned e;
    memset(s, 0, sizeof(*s));
    band_reset(&s->nr);
    for (e = 0; e < HAL_ENGINES; e++) {
        s->n1_lo[e] = s->n1_hi[e] = W.heli.eng[e].n1;
    }
}

static void watch(double t, seen_t *s)
{
    const double dt = 1.0 / WORLD_STEPS_PER_S;
    long n = (long)(t * WORLD_STEPS_PER_S + 0.5);
    unsigned e;
    while (n-- > 0) {
        run(dt, &s->nr);
        for (e = 0; e < HAL_ENGINES; e++) {
            s->lamp_s[e] += W.ecu.lamp[e].fuel_rev ? dt : 0.0;
            s->hold_s[e] += (W.ecu.lamp[e].fuel_rev && W.ecu.lamp[e].hold) ? dt : 0.0;
            s->n1_lo[e] = fmin(s->n1_lo[e], W.heli.eng[e].n1);
            s->n1_hi[e] = fmax(s->n1_hi[e], W.heli.eng[e].n1);
        }
        s->mc = s->mc || W.annunc.master_caution;
        s->cas_rev = s->cas_rev || has_cas(0, CAS_ENG1_FUEL_REV) || has_cas(0, CAS_ENG2_FUEL_REV);
        s->drive_gap = s->drive_gap || (W.ecu.ch[0][W.ecu.sel[0]].io.dout & ECU_DOUT_DRIVE) == 0u;
    }
}

/** Both engines started to ground idle, the switches at IDLE; the run stops just before the
    reversion tests begin (ECU_REV_WAIT_FRAMES after ground idle). */
static void to_ground_idle(void)
{
    int k;
    boot(HELI_RESET_GROUND, true);
    W.ck.eng_sw[0] = W.ck.eng_sw[1] = HAL_ENG_SW_IDLE;
    for (k = 0; k < 600 && (chan(0, 0)->e.state != ECU_ENG_IDLE || chan(1, 0)->e.state != ECU_ENG_IDLE); k++) {
        run(0.1, NULL);
    }
    UT_EQ(chan(0, 0)->e.state, ECU_ENG_IDLE);
    UT_EQ(chan(1, 0)->e.state, ECU_ENG_IDLE);
    UT_ASSERT(chan(0, 0)->rev.due && !chan(0, 0)->rev.passed);
    run(8.0, NULL);
}

/* Rotor speed with the lanes' own engine law driving ("ecu authority off") and with the units:
   ground start, one engine inoperative in the cruise, a blow-out in the hover and in a low hover
   with its relight. The figures of pull request 1 (lanes governing, the collective limit of then)
   are in docs/design/engine-control-units.md section 10.
   * @verifies HLR-ECU-007 HLR-ECU-008 HLR-ECU-009 HLR-ECU-010 HLR-ECU-022 HLR-FCS-401 HLR-FCS-406 LLR-ECU-CTL-029 LLR-FCS-ENG-602 LLR-FCS-GUI-406 */
static void s_figures(void)
{
    int a, k;
    for (a = 0; a < 2; a++) {
        const char *who = (a == 0) ? "lanes" : "units";
        band_t b;
        double tq = 0.0, tot = 0.0, alt0, alt_lo;
        /* ground start to FLY: the run-up and 10 s governed */
        boot(HELI_RESET_GROUND, a != 0);
        W.ck.eng_sw[0] = W.ck.eng_sw[1] = HAL_ENG_SW_FLY;
        band_reset(&b);
        for (k = 0; k < 450; k++) {
            run(0.1, &b);
            tq = fmax(tq, fmax(W.heli.eng[0].torque, W.heli.eng[1].torque));
            tot = fmax(tot, fmax(W.heli.eng[0].tot, W.heli.eng[1].tot));
        }
        UT_EQ(W.lane[0].tlm.eng.state[0], ENG_FLY);
        UT_EQ(W.lane[0].tlm.eng.state[1], ENG_FLY);
        if (!ut_listing()) printf("    %s, ground start: rotor peak %.2f %%, torque peak %.1f %%, TOT peak %.0f C", who, b.hi, tq, tot);
        UT_ASSERT(b.hi < 104.0 && tq < 100.0 && tot < 850.0);
        band_reset(&b);
        run(10.0, &b);
        if (!ut_listing()) printf(", then %.2f to %.2f %%\n", b.lo, b.hi);
        UT_ASSERT(b.lo > 99.0 && b.hi < 101.0);
        /* one engine inoperative in the cruise: engine 1 flames out for good */
        boot(HELI_RESET_CRUISE, a != 0);
        run(5.0, NULL);
        alt0 = alt_lo = heli_height(&W.heli);
        W.eng_flameout[0] = true;
        band_reset(&b);
        for (k = 0; k < 180; k++) {
            run(0.1, &b);
            alt_lo = fmin(alt_lo, heli_height(&W.heli));
        }
        if (!ut_listing()) {
            printf("    %s, engine 1 out in the cruise (18 s): rotor %.2f to %.2f %%, height lost %.1f m, engine 2 torque %.0f %%\n",
                   who, b.lo, b.hi, alt0 - alt_lo, W.heli.eng[1].torque);
        }
        UT_EQ(W.lane[0].tlm.eng.state[0], ENG_FAILED);
        UT_EQ(W.lane[0].tlm.eng.state[1], ENG_OEI);
        UT_ASSERT(has_cas(0, CAS_ENG1_FAIL) && has_cas(0, CAS_OEI));
        UT_ASSERT(b.lo > 95.0 && b.hi < 104.0 && !W.heli.crashed);
        /* a blow-out of 0.2 s in the hover: OEI, automatic relight, both engines again */
        boot(HELI_RESET_HOVER, a != 0);
        run(5.0, NULL);
        alt0 = alt_lo = heli_height(&W.heli);
        W.eng_blowout[0] = 200;
        band_reset(&b);
        for (k = 0; k < 150; k++) {
            run(0.1, &b);
            alt_lo = fmin(alt_lo, heli_height(&W.heli));
        }
        if (!ut_listing()) {
            printf("    %s, engine 1 blow-out in the hover (15 s): rotor %.2f to %.2f %%, height lost %.1f m, relights %u\n", who,
                   b.lo, b.hi, alt0 - alt_lo, (unsigned)W.lane[0].tlm.eng.relights[0]);
        }
        UT_EQ(W.lane[0].tlm.eng.state[0], ENG_FLY);
        UT_EQ(W.lane[0].tlm.eng.state[1], ENG_FLY);
        UT_EQ(W.lane[0].tlm.eng.relights[0], 1);
        UT_ASSERT(b.lo > 96.9 && b.hi < 104.0 && !W.heli.crashed);
        /* with the units: no more height lost than with the lanes governing (4.0 m, pull request 1) */
        UT_ASSERT(a == 0 || alt0 - alt_lo <= 4.0);
        /* the same blow-out in a low hover, 10 m above the ground */
        world_init(&W, "");
        g_ecu_bits = 0u;
        if (a == 0) cmd("ecu authority off");
        cmd("start air height=10");
        for (k = 0; k < 100 && W.hold; k++) run(0.1, NULL);
        UT_ASSERT(!W.hold);
        run(4.0, NULL);
        /* a start in the air: the units come up with the engines running and the metering units
           do not revert meanwhile (no ENG n FUEL REV at the start) */
        UT_EQ(g_ecu_bits & (EUB_FUEL_REV | EUB_CHANNEL | EUB_NO_LANE), 0u);
        UT_ASSERT(!W.ecu.rev[0] && !W.ecu.rev[1] && !W.fmu_reversion);
        alt_lo = heli_height(&W.heli);
        cmd("fault eng 1 blowout");
        band_reset(&b);
        for (k = 0; k < 200; k++) {
            run(0.1, &b);
            alt_lo = fmin(alt_lo, heli_height(&W.heli));
        }
        if (!ut_listing()) printf("    %s, engine 1 blow-out at 10 m (20 s): rotor %.2f to %.2f %%, lowest height %.1f m\n", who, b.lo, b.hi, alt_lo);
        UT_ASSERT(b.lo > 96.9 && b.hi < 104.0 && alt_lo > 5.0 && !W.heli.crashed);
        UT_ASSERT(a == 0 || alt_lo >= 7.4); /* as with the lanes governing (7.4 m, pull request 1) */
        /* the lever through the soft stop for 8 s at 30 deg C and 2000 m, all engines: the torque
           limit; with the blow-outs above, the worst cases found for the torque (HLR-ECU-022) */
        world_init(&W, "");
        if (a == 0) cmd("ecu authority off");
        cmd("env temp 30");
        cmd("env elev 2000");
        cmd("start air height=60");
        for (k = 0; k < 100 && W.hold; k++) run(0.1, NULL);
        UT_ASSERT(!W.hold);
        run(10.0, NULL);
        cmd("in 0 0 1 0");
        run(8.0, NULL);
        cmd("in 0 0 0.5 0");
        run(10.0, NULL);
        {
            const ecu_host_exceed_t *x = ecu_host_exceed();
            if (!ut_listing()) {
                printf("    %s, torque over its limit through these cases: at most +%.2f %%, %.2f s above the limit, %.2f s above "
                       "limit + %.0f %%; N1 at most +%.2f %%, TOT +%.0f C; lanes' exceedance faults %u\n", who, x->over[ECUX_TQ],
                       x->longest_s[ECUX_TQ], x->alert_s[ECUX_TQ], (double)ECU_TQ_TRANS_BAND, x->over[ECUX_N1], x->over[ECUX_TOT],
                       x->lane_faults);
            }
            UT_ASSERT(x->over[ECUX_TQ] <= (double)ECU_TQ_TRANS_PEAK && x->alert_s[ECUX_TQ] < (double)ECU_TQ_TRANS_S);
            UT_EQ(x->over[ECUX_TOT], 0.0);
            UT_EQ(x->lane_faults, 0u);
        }
    }
}

/* The pre-flight test of the reversion at ground idle: the lamp for 3 s without a caution, the N1
   dip, no fuel step; an abort by the lever; FLY selected before the test: the advisory, cleared
   by 15 s at IDLE.
   * @verifies HLR-ECU-016 HLR-ECU-017 HLR-ECU-020 HLR-ECU-021 HLR-FCS-402 HLR-FCS-405 */
static void s_reversion_test(void)
{
    seen_t s;
    unsigned e;
    to_ground_idle();
    seen_reset(&s);
    watch(7.0, &s); /* 10 s after ground idle: 3 s without coil current, then the valve back */
    for (e = 0; e < HAL_ENGINES; e++) {
        const ecu_t *u = chan(e, 0);
        UT_ASSERT(u->rev.passed && !u->rev.failed && !u->rev.due);
        UT_ASSERT(chan(e, 1)->rev.passed && !chan(e, 1)->rev.due); /* the standby holds the same state */
        UT_ASSERT(s.lamp_s[e] > 2.9 && s.lamp_s[e] < 3.2);          /* the lamp shows the test */
        UT_NEAR(s.hold_s[e], s.lamp_s[e], 0.001);                   /* and never lit MASTER CAUTION */
        UT_ASSERT(s.n1_lo[e] > ECU_REV_N1_FLOOR);
        UT_ASSERT(ecu_fault_active(u, ECU_FLT_REV_PASS));
        if (!ut_listing()) {
            printf("    reversion test ENG %u: lamp %.2f s, N1 %.2f to %.2f %% (dip recorded %.2f %%), fuel at the end %.3f\n",
                   e + 1u, s.lamp_s[e], s.n1_lo[e], s.n1_hi[e], (double)u->rev.dip, W.hin.wf[e]);
        }
        UT_ASSERT(u->rev.dip < 5.0f && s.n1_hi[e] < 75.0);
    }
    UT_ASSERT(s.drive_gap && !s.mc && !s.cas_rev);
    UT_ASSERT(!W.annunc.master_caution && W.annunc.aural == 0u);
    if (!ut_listing()) printf("    reversion test: rotor running up at ground idle, %.1f to %.1f %% in these 7 s\n", s.nr.lo, s.nr.hi);
    /* to FLY: tested, so no advisory */
    W.ck.eng_sw[0] = W.ck.eng_sw[1] = HAL_ENG_SW_FLY;
    run(20.0, NULL);
    UT_EQ(W.lane[0].tlm.eng.state[0], ENG_FLY);
    UT_ASSERT(!has_cas(0, CAS_ENG1_REV_UNTESTED) && !has_cas(0, CAS_ENG2_REV_UNTESTED));
    UT_ASSERT(!has_cas(0, CAS_ENG1_ECU) && !has_cas(0, CAS_ENG1_REV_FAIL) && !has_cas(0, CAS_ENG1_FUEL_REV));
    UT_EQ(chan(0, 0)->rev.skipped, 0u);
    /* from power-up through the start, the test and the run-up: no alert condition of the units
       at any step (no nuisance at power-up), only "heard" and the test's hold-off */
    UT_EQ(g_ecu_bits & (EUB_FUEL_REV | EUB_REV_FAIL | EUB_CHANNEL | EUB_NO_LANE | EUB_UNTESTED), 0u);
    UT_EQ(g_ecu_bits & (EUB_HEARD | EUB_TEST), EUB_HEARD | EUB_TEST);

    /* the lever raised 1 s into the test of engine 1: the coil current is back in the same frame */
    to_ground_idle();
    run(3.0, NULL);
    UT_EQ(chan(0, 0)->rev.phase, ECU_REV_OPEN);
    UT_ASSERT(W.ecu.lamp[0].fuel_rev && W.ecu.lamp[0].hold);
    W.ck.coll = 0.10;
    run(0.03, NULL); /* the lever sensor's next conversions and one frame */
    for (e = 0; e < HAL_ENGINES; e++) {
        UT_EQ(chan(e, 0)->rev.phase, ECU_REV_WAIT);
        UT_ASSERT((W.ecu.ch[e][0].io.dout & ECU_DOUT_DRIVE) != 0u);
        UT_ASSERT(chan(e, 0)->rev.due && !chan(e, 0)->rev.passed && !chan(e, 0)->rev.failed);
        UT_ASSERT(ecu_fault_active(chan(e, 0), ECU_FLT_REV_ABORT));
        UT_ASSERT(!W.ecu.lamp[e].fuel_rev);
    }
    /* FLY with the test not done: counted, and the advisory on the ground; no caution */
    W.ck.coll = 0.0;
    W.ck.eng_sw[0] = W.ck.eng_sw[1] = HAL_ENG_SW_FLY;
    run(20.0, NULL);
    UT_ASSERT(has_cas(0, CAS_ENG1_REV_UNTESTED) && has_cas(0, CAS_ENG2_REV_UNTESTED));
    UT_ASSERT(!W.annunc.master_caution && !W.annunc.master_warning && W.annunc.aural == 0u);
    UT_EQ(chan(0, 0)->rev.skipped, 1u);
    UT_EQ(chan(0, 1)->rev.skipped, 1u);
    UT_ASSERT(ecu_fault_active(chan(0, 0), ECU_FLT_REV_SKIP));
    /* back to IDLE for 15 s: the test runs and the advisory goes */
    W.ck.eng_sw[0] = W.ck.eng_sw[1] = HAL_ENG_SW_IDLE;
    run(15.0, NULL);
    for (e = 0; e < HAL_ENGINES; e++) {
        UT_ASSERT(chan(e, 0)->rev.passed && !chan(e, 0)->rev.due);
        UT_EQ(chan(e, 0)->rev.skipped, 0u);
    }
    W.ck.eng_sw[0] = W.ck.eng_sw[1] = HAL_ENG_SW_FLY;
    run(20.0, NULL);
    UT_ASSERT(!has_cas(0, CAS_ENG1_REV_UNTESTED) && !has_cas(0, CAS_ENG2_REV_UNTESTED));
    /* shutdown: the engines run down and the units lose their alternators; no alert of the units
       and no lamp on the way */
    g_ecu_bits = 0u;
    W.ck.eng_sw[0] = W.ck.eng_sw[1] = HAL_ENG_SW_OFF;
    for (e = 0; e < 600u; e++) {
        run(0.1, NULL);
        UT_ASSERT(!W.ecu.lamp[0].fuel_rev && !W.ecu.lamp[1].fuel_rev && !W.ecu.lamp[0].ecu && !W.ecu.lamp[1].ecu);
    }
    UT_ASSERT(W.heli.eng[0].n1 < 10.0 && W.heli.eng[1].n1 < 10.0);
    UT_EQ(g_ecu_bits & (EUB_FUEL_REV | EUB_REV_FAIL | EUB_CHANNEL | EUB_NO_LANE | EUB_UNTESTED), 0u);
}

/* The three ways the test fails, each on engine 1 with engine 2 passing: the transfer valve stuck
   (N1 falls: coil current back at once), its lamp line open (no report: the lamp never lit), the
   valve staying on the reversion governor (the full caution when the test ends).
   * @verifies HLR-ECU-017 HLR-ECU-018 HLR-ECU-020 HLR-FCS-402 HLR-FCS-403 */
static void s_reversion_failures(void)
{
    static const char *const kind[] = { "revstuck", "revline", "revheld" };
    static const uint8_t why[] = { ECU_REV_WHY_N1, ECU_REV_WHY_NO_REV, ECU_REV_WHY_NO_BACK };
    char line[64];
    unsigned k;
    for (k = 0; k < 3u; k++) {
        seen_t s;
        const ecu_t *u;
        to_ground_idle();
        snprintf(line, sizeof(line), "fault ecu 1 both %s", kind[k]);
        cmd(line);
        seen_reset(&s);
        watch(7.0, &s);
        u = chan(0, 0);
        UT_ASSERT(u->rev.failed && !u->rev.passed && chan(0, 1)->rev.failed);
        UT_EQ(u->log[(u->log_head + ECU_LOG_N - 1u) % ECU_LOG_N].code, ECU_FLT_REV_TEST);
        UT_EQ(u->log[(u->log_head + ECU_LOG_N - 1u) % ECU_LOG_N].detail, why[k]);
        UT_ASSERT(caution(0, 0) && caution(0, 1) && W.ecu.lamp[0].ecu);
        UT_ASSERT(has_cas(0, CAS_ENG1_REV_FAIL) && !has_cas(0, CAS_ENG2_REV_FAIL));
        UT_ASSERT(W.annunc.master_caution);
        UT_ASSERT(chan(1, 0)->rev.passed && !chan(1, 0)->rev.failed); /* engine 2 is not concerned */
        if (!ut_listing()) {
            printf("    %s: ENG 1 lamp %.2f s (held off %.2f s), N1 %.1f to %.1f %%, engine state %u, ENG 1 FUEL REV %s\n", kind[k],
                   s.lamp_s[0], s.hold_s[0], s.n1_lo[0], s.n1_hi[0], (unsigned)u->e.state,
                   has_cas(0, CAS_ENG1_FUEL_REV) ? "on" : "off");
        }
        if (k == 0u) {
            /* nothing metered the fuel: N1 fell to the floor and the channel took the engine back */
            UT_ASSERT(s.lamp_s[0] == 0.0 && s.n1_lo[0] < ECU_REV_N1_FLOOR && s.n1_lo[0] > ECU_N1_RUNNING_MIN);
            UT_EQ(u->e.state, ECU_ENG_IDLE);
            UT_ASSERT(W.heli.eng[0].n1 > 68.0 && !has_cas(0, CAS_ENG1_FUEL_REV) && !has_cas(0, CAS_ENG1_FAIL));
        } else if (k == 1u) {
            /* the valve moved but nothing reported it: the lamp path is what failed */
            UT_ASSERT(s.lamp_s[0] == 0.0 && !has_cas(0, CAS_ENG1_FUEL_REV));
            UT_EQ(u->e.state, ECU_ENG_IDLE);
        } else {
            /* still on the reversion governor after the test: the caution, with MASTER CAUTION */
            UT_ASSERT(W.ecu.lamp[0].fuel_rev && !W.ecu.lamp[0].hold && has_cas(0, CAS_ENG1_FUEL_REV));
            UT_ASSERT(s.hold_s[0] < 3.6);
        }
        /* airborne nothing can be done about a failed test: the caution is for the ground */
        UT_ASSERT(!has_cas(0, CAS_ENG1_REV_UNTESTED));
    }
}

/* The alerts with the lanes alive and with the lanes silent: a channel lost, both channels lost
   (the metering unit reverts, at FLY with droop), the engine switch to IDLE on the reversion.
   * @verifies HLR-ECU-016 HLR-ECU-018 HLR-ECU-020 HLR-FCS-401 HLR-FCS-402 HLR-FCS-404 LLR-FCS-ENG-600 LLR-FCS-ENG-601 LLR-FCS-ENG-610 LLR-FCS-ENG-611 LLR-FCS-ENG-612 LLR-FCS-CAS-850 LLR-FCS-CAS-851 */
static void s_alerts(void)
{
    seen_t s;
    band_t b;
    double wf;
    /* the lanes alive */
    boot(HELI_RESET_HOVER, true);
    run(5.0, NULL);
    UT_ASSERT(!W.annunc.master_caution && !has_cas(0, CAS_ENG1_ECU) && !has_cas(0, CAS_ENG1_REV_UNTESTED));
    cmd("fault ecu 1 A halt");
    run(0.9, NULL);
    UT_ASSERT(!has_cas(0, CAS_ENG1_ECU)); /* 1 s of persistence in the lanes */
    UT_ASSERT(W.ecu.lamp[0].ecu && W.annunc.master_caution); /* the unit's own discrete after 200 ms */
    run(0.4, NULL);
    UT_ASSERT(has_cas(0, CAS_ENG1_ECU) && has_cas(1, CAS_ENG1_ECU) && has_cas(2, CAS_ENG1_ECU));
    UT_ASSERT(!has_cas(0, CAS_ENG2_ECU) && !has_cas(0, CAS_ENG1_FUEL_REV));
    UT_EQ(W.lane[0].tlm.eng.state[0], ENG_FLY); /* from channel B now */
    cmd("fault ecu 1 B halt");
    seen_reset(&s);
    watch(0.2, &s);
    UT_ASSERT(W.ecu.lamp[0].fuel_rev && !W.ecu.lamp[0].hold && W.annunc.master_caution);
    UT_ASSERT(has_cas(0, CAS_ENG1_FUEL_REV) && !has_cas(0, CAS_ENG2_FUEL_REV)); /* at once */
    watch(10.0, &s);
    UT_EQ(W.lane[0].tlm.eng.state[0], ENG_FLY); /* the lane's own model: the engine still delivers */
    UT_ASSERT(has_cas(0, CAS_ENG1_FUEL_REV) && has_cas(0, CAS_ENG1_ECU) && !has_cas(0, CAS_ENG1_FAIL) && !has_cas(0, CAS_OEI));
    say_band("lanes alive, both channels of ENG 1 lost in the hover", &s.nr);
    UT_ASSERT(s.nr.lo > 98.0 && s.nr.hi < 102.0);
    /* a unit that hears no lane while the lanes hear it */
    cmd("fault ecu 2 both rx");
    run(1.0, NULL);
    UT_EQ(chan(1, 0)->mode, ECU_MODE_AUTONOMOUS);
    UT_ASSERT(!has_cas(0, CAS_ENG2_ECU));
    run(0.4, NULL);
    UT_ASSERT(has_cas(0, CAS_ENG2_ECU) && !W.ecu.lamp[1].ecu); /* the lanes' alert only: not a failure of the unit */

    /* the lanes silent: the same failures reach the crew through the engine annunciator */
    boot(HELI_RESET_HOVER, true);
    run(5.0, NULL);
    cmd("fault common halt");
    run(2.0, NULL);
    UT_ASSERT(!W.annunc.master_caution && !W.ecu.lamp[0].ecu && !W.ecu.lamp[1].ecu); /* "no lane heard" lights nothing */
    cmd("fault ecu 1 A halt");
    run(0.5, NULL);
    UT_ASSERT(W.ecu.lamp[0].ecu && !W.ecu.lamp[1].ecu && !W.ecu.lamp[0].fuel_rev && W.annunc.master_caution);
    cmd("fault ecu 1 B halt");
    band_reset(&b);
    run(0.1, &b);
    UT_ASSERT(W.ecu.lamp[0].fuel_rev && !W.ecu.lamp[0].hold && W.annunc.master_caution);
    UT_ASSERT(!W.ecu.lamp[1].fuel_rev && W.fmu_reversion);
    /* both engines on their reversion governors at FLY: droop with the load */
    cmd("fault ecu 2 both halt");
    run(10.0, &b);
    UT_ASSERT(W.ecu.lamp[1].fuel_rev && W.ecu.rev[0] && W.ecu.rev[1]);
    say_band("lanes silent, both units lost in the hover, reversion governors", &b);
    UT_ASSERT(b.lo > 94.0 && b.hi < 110.0);
    /* ENG 1 to IDLE on the reversion: its flow is held, never raised; engine 2 holds the rotor */
    wf = W.hin.wf[0];
    W.ck.eng_sw[0] = HAL_ENG_SW_IDLE;
    band_reset(&b);
    run(10.0, &b);
    say_band("ENG 1 switch to IDLE on the reversion", &b);
    UT_ASSERT(W.heli.eng[0].lit && W.hin.fuel_valve[0] && W.hin.wf[0] <= wf + 0.02 && W.hin.wf[0] >= WORLD_FMU_REV_WF_MIN);
    UT_ASSERT(b.lo > 94.0 && b.hi < 110.0);
    /* OFF still stops it */
    W.ck.eng_sw[0] = HAL_ENG_SW_OFF;
    run(1.0, &b);
    UT_ASSERT(!W.hin.fuel_valve[0]);
}

/** What a full-lever step in the cruise does to the engines. */
typedef struct {
    double over;    /**< Largest torque above the take-off limit, % (negative: never reached). */
    double above_s; /**< Time above the limit, s. */
    double coll;    /**< Rise of the collective the lanes send within 50 ms of the step. */
    double nr_lo;   /**< Lowest rotor speed, %. */
    double climb;   /**< Rate of climb at the end, m/s. */
} step_t;

/** The cruise, optionally with the three static ports blocked, optionally with the lever stepped
    to full travel, for 10 s. */
static step_t lever_step(bool blocked, bool lever)
{
    step_t r = { -1e9, 0.0, 0.0, 1e9, 0.0 };
    double c0;
    int k;
    boot(HELI_RESET_CRUISE, true);
    run(5.0, NULL);
    c0 = (double)chan(0, 0)->coll;
    if (blocked) {
        cmd("fault static A blocked");
        cmd("fault static B blocked");
        cmd("fault static C blocked");
    }
    if (lever) {
        W.ck.coll = 1.0;
    }
    for (k = 0; k < 2000; k++) {
        double tq = fmax(W.heli.eng[0].torque, W.heli.eng[1].torque) - (double)ECU_AEO_TQ_MAX;
        run(0.005, NULL);
        r.over = fmax(r.over, tq);
        r.above_s += (tq > 0.0) ? 0.005 : 0.0;
        r.nr_lo = fmin(r.nr_lo, heli_nr(&W.heli));
        if (k == 9) {
            r.coll = (double)chan(0, 0)->coll - c0;
        }
    }
    r.climb = -W.heli.vel_ned[2];
    UT_ASSERT(!W.heli.crashed);
    return r;
}

/* The two causes of gap G17 apart: the lever stepped to full travel in the cruise, the static ports
   blocked, and both. The step alone drives the torque: above 15 % of torque margin the lanes'
   collective limit is off (GUI_TQ_MARGIN_LIM), so the proportional step of the heave law (0.24 of
   collective) reaches the rotor in 25 ms. The air data fault adds nothing. Before the
   anticipation of the units' torque topping the torque passed its limit by 11.1 % in all three
   runs with the lever (12.4 % with the lanes' own engine control); it now stays within the
   transient band, and the fault alone never brings it to the limit.
   * @verifies HLR-ECU-022 HLR-ECU-023 LLR-ECU-CTL-031 */
static void s_lever_step(void)
{
    step_t alone = lever_step(false, true);
    step_t both = lever_step(true, true);
    step_t fault = lever_step(true, false);
    if (!ut_listing()) {
        printf("    lever step alone: collective +%.2f in 50 ms, torque %+.2f %% of its limit at most, %.2f s above it, rotor "
               "not below %.1f %%, climb %.1f m/s\n", alone.coll, alone.over, alone.above_s, alone.nr_lo, alone.climb);
        printf("    with the static ports blocked: collective +%.2f, torque %+.2f %%, %.2f s above, rotor %.1f %%, climb %.1f m/s\n",
               both.coll, both.over, both.above_s, both.nr_lo, both.climb);
        printf("    static ports blocked, lever in the detent: collective %+.2f, torque %+.2f %% of its limit at most\n", fault.coll,
               fault.over);
    }
    /* the step is what loads the engines, with and without the fault the same */
    UT_ASSERT(fabs(alone.over - both.over) < 0.5);
    /* the fault alone moves neither the collective nor the torque toward the limit */
    UT_ASSERT(fabs(fault.coll) < 0.02 && fault.over < -10.0);
    /* and the units hold the step within the transient band (HLR-ECU-022), for less than its time */
    UT_ASSERT(alone.over < (double)ECU_TQ_TRANS_BAND && both.over < (double)ECU_TQ_TRANS_BAND);
    UT_ASSERT(alone.above_s < (double)ECU_TQ_TRANS_S && both.above_s < (double)ECU_TQ_TRANS_S);
    UT_ASSERT(alone.nr_lo > 94.0 && both.nr_lo > 94.0);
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
        { "engine control units: rotor speed with the lanes and with the units, start, OEI, relight", s_figures },
        { "engine control units: pre-flight reversion test, lamp without caution, abort, untested advisory", s_reversion_test },
        { "engine control units: reversion test failures, valve stuck, lamp line open, valve not back", s_reversion_failures },
        { "engine control units: alerts with the lanes alive and silent, both channels lost, IDLE on reversion", s_alerts },
        { "engine control units: full-lever step in the cruise, alone and with the static ports blocked", s_lever_step },
    };
    (void)ut_run("Engine control unit scenarios", cases, UT_COUNT(cases));
}
