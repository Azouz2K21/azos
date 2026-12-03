/**
 * @file test_bit_scenarios.c
 * @brief Power-up BIT, initiated BIT and the BIT process of partition P2 (fcs_bit.c) in the
 *        closed-loop simulator: the tests in order, each power-up failure with its fault, the
 *        CCDL and sensor waits, the initiated BIT's acceptance, steps, failures and aborts, the
 *        FCC reset count and the master-lamp acknowledgements. Failures are injected as the ground
 *        station does (lane board BIT failures, sensor, hydraulic and actuator faults). Also a
 *        lane restarted in flight taking the running engines back (P1).
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "commands.h"
#include "fcs_bit_params.h"
#include "fcs_internal.h"
#include "ecu.h"
#include "ut.h"
#include "world.h"

static world_t W;

/** IBIT step of a failure record (fcs_bit.c, detail of FLT_IBIT_FAIL). */
enum { IB_PRESSURE = 0, IB_STROKE, IB_CHANNELS, IB_ENGAGE, IB_MEMORY };

static void run(double s)
{
    long n = (long)(s * WORLD_STEPS_PER_S + 0.5);
    while (n-- > 0) {
        world_step(&W);
        sim_tick(&W);
    }
}

static fcs_p2_t *p2_of(int lane)
{
    return &W.lane[lane].fcs.p2;
}

/** Fault table entry of a lane: 1 active, 0 recorded but cleared (an event), -1 never set. */
static int fault_state(int lane, fcs_fault_t code, uint8_t detail)
{
    const fcs_p2_t *p2 = p2_of(lane);
    int i;
    for (i = 0; i < p2->n_faults; i++) {
        if ((p2->faults[i].code == (uint16_t)code) && (p2->faults[i].detail == detail)) {
            return p2->faults[i].active ? 1 : 0;
        }
    }
    return -1;
}

/** Whether a lane has sent a maintenance reply line, since reply count `from`. */
static bool replied(int lane, const char *text, uint32_t from)
{
    uint32_t n = W.rep_count - from;
    uint32_t k;
    if (n > WORLD_REPLIES) n = WORLD_REPLIES;
    for (k = 1; k <= n; k++) {
        const world_reply_t *r = &W.rep[(W.rep_head + WORLD_REPLIES - k) % WORLD_REPLIES];
        if ((r->lane == (uint8_t)lane) && (strcmp(r->text, text) == 0)) return true;
    }
    return false;
}

/** Run until every powered lane's power-up BIT has ended; false after `limit` seconds. */
static bool pbit_done(double limit)
{
    double t;
    for (t = 0.0; t < limit; t += 0.1) {
        int i, running = 0;
        for (i = 0; i < (int)HAL_LANES; i++) {
            if (W.lane[i].powered && (p2_of(i)->pbit != BIT_PASS) && (p2_of(i)->pbit != BIT_FAIL)) running++;
        }
        if (running == 0) return true;
        run(0.1);
    }
    return false;
}

/** Press IBIT on the ground station and run until lane A's IBIT ends; its result. */
static fcs_bit_status_t ibit(double limit)
{
    double t;
    world_button(&W, HAL_BTN_IBIT);
    run(0.2);
    for (t = 0.0; t < limit && p2_of(0)->ibit == BIT_RUNNING; t += 0.1) run(0.1);
    return p2_of(0)->ibit;
}

/** Three healthy lanes: every power-up test passes in order, the lanes wait for the CCDL and
    their sensors, and the result reaches P0; the process counts its frames. */
/* @verifies LLR-FCS-BIT-001 LLR-FCS-BIT-002 LLR-FCS-BIT-003 LLR-FCS-BIT-004 LLR-FCS-BIT-005
             LLR-FCS-BIT-006 LLR-FCS-BIT-008 LLR-FCS-BIT-009 LLR-FCS-BIT-010 LLR-FCS-BIT-018
             LLR-FCS-BIT-020 LLR-FCS-BIT-021 HLR-FCS-060 */
static void s_pbit_pass(void)
{
    uint32_t up0;
    int i;
    world_init(&W, "");
    run(0.5);
    UT_EQ(p2_of(0)->pbit, BIT_RUNNING);
    UT_ASSERT(pbit_done(10.0));
    for (i = 0; i < (int)HAL_LANES; i++) {
        const fcs_p2_t *p2 = p2_of(i);
        UT_EQ(p2->pbit, BIT_PASS);
        UT_EQ(p2->pbit_fault, 0u);
        /* seven tests, one each FCS_BIT_PBIT_STEP_FRAMES frames, before the waits */
        UT_ASSERT(p2->uptime_frames >= 7u * FCS_BIT_PBIT_STEP_FRAMES);
        UT_EQ(fault_state(i, FLT_PBIT_CCDL, (uint8_t)i), -1); /* links healthy in time */
        UT_EQ(W.lane[i].tlm.health.pbit, BIT_PASS);            /* published to P0 */
    }
    up0 = p2_of(0)->uptime_frames;
    run(1.0);
    UT_NEAR((double)(p2_of(0)->uptime_frames - up0), (double)FCS_RATE_HZ, 2.0);
    UT_ASSERT(p2_of(0)->fcs_ok); /* the FCS status port is read */
}

/** Each lane-board BIT failure ends lane B's power-up BIT with its own fault; the other lanes
    pass. A sensor group of lane B that never becomes valid fails it after the sensor wait. */
/* @verifies LLR-FCS-BIT-004 LLR-FCS-BIT-005 LLR-FCS-BIT-007 LLR-FCS-BIT-008 LLR-FCS-BIT-010
             HLR-FCS-060 */
static void s_pbit_failures(void)
{
    static const fcs_fault_t k_code[] = { FLT_PBIT_RAM, FLT_PBIT_ROM, FLT_PBIT_WDG, FLT_PBIT_IO };
    unsigned k;
    for (k = 0; k < UT_COUNT(k_code); k++) {
        hal_sitl_io_t *io;
        double t;
        world_init(&W, "");
        /* the board's BIT flags are set once the lane has booted (the boot clears its I/O) */
        for (t = 0.0; t < 5.0 && W.lane[1].run != LP_RUNNING; t += 0.01) run(0.01);
        io = &W.lane[1].io;
        io->fail_ram = (k == 0u);
        io->fail_rom = (k == 1u);
        io->fail_wdg = (k == 2u);
        io->fail_io = (k == 3u);
        UT_ASSERT(pbit_done(10.0));
        UT_EQ(p2_of(1)->pbit, BIT_FAIL);
        UT_EQ(p2_of(1)->pbit_fault, (uint16_t)k_code[k]);
        UT_EQ(fault_state(1, k_code[k], 1u), 1);
        UT_EQ(p2_of(0)->pbit, BIT_PASS);
        UT_EQ(p2_of(2)->pbit, BIT_PASS);
    }
    world_init(&W, "");
    UT_ASSERT(sim_command(&W, "fault ahrs B invalid"));
    UT_ASSERT(pbit_done(15.0));
    UT_EQ(p2_of(1)->pbit, BIT_FAIL);
    UT_EQ(p2_of(1)->pbit_fault, (uint16_t)FLT_PBIT_SENSORS);
    UT_EQ(p2_of(0)->pbit, BIT_PASS);
}

/** Lane C unpowered: lanes A and B wait for its CCDL link, log the timeout and still pass. */
/* @verifies LLR-FCS-BIT-009 HLR-FCS-060 */
static void s_pbit_ccdl_timeout(void)
{
    world_init(&W, "");
    world_lane_power(&W, 2u, false);
    UT_ASSERT(pbit_done(15.0));
    UT_EQ(p2_of(0)->pbit, BIT_PASS);
    UT_EQ(p2_of(1)->pbit, BIT_PASS);
    UT_EQ(fault_state(0, FLT_PBIT_CCDL, 0u), 0); /* logged as an event */
    UT_EQ(fault_state(1, FLT_PBIT_CCDL, 1u), 0);
}

/** The initiated BIT: rejected while the power-up BIT runs and in flight; accepted on the ground
    with the rotor stopped and the engines off; pressure, stroke, channel, engage-relay and memory
    steps pass, with the auxiliary pump and the engine start inhibit on meanwhile. The FCC RESET
    button counts once the power-up BIT has ended; maintenance mode inhibits an engine start. */
/* @verifies LLR-FCS-BIT-011 LLR-FCS-BIT-012 LLR-FCS-BIT-014 LLR-FCS-BIT-015 LLR-FCS-BIT-016
             LLR-FCS-BIT-017 LLR-FCS-BIT-019 LLR-FCS-BIT-021 HLR-FCS-065 HLR-FCS-080 HLR-FCS-081 */
static void s_ibit_pass(void)
{
    uint32_t r0;
    uint8_t prog = 0u;
    bool pump = false, inhibit = false;
    double t;
    world_init(&W, "");
    run(0.3);
    r0 = W.rep_count;
    world_button(&W, HAL_BTN_FCC_RESET); /* during the power-up BIT: not counted */
    world_button(&W, HAL_BTN_IBIT);
    run(0.3);
    UT_ASSERT(replied(0, "IBIT REJECTED: PBIT not passed", r0));
    UT_EQ(p2_of(0)->reset_count, 0u);
    UT_ASSERT(pbit_done(10.0));
    world_button(&W, HAL_BTN_FCC_RESET);
    run(0.3);
    UT_EQ(p2_of(0)->reset_count, 1u);
    /* maintenance mode: no engine start */
    UT_ASSERT(sim_command(&W, "sw maint ON"));
    run(1.0);
    UT_ASSERT(p2_of(0)->maint);
    UT_ASSERT(sim_command(&W, "sw eng1 IDLE"));
    run(3.0);
    UT_EQ(W.lane[0].fcs.p1.e[0].state, ENG_OFF);
    UT_ASSERT(sim_command(&W, "sw eng1 OFF"));
    UT_ASSERT(sim_command(&W, "sw maint OFF"));
    run(1.0);
    /* accepted and passed */
    r0 = W.rep_count;
    world_button(&W, HAL_BTN_IBIT);
    run(0.2);
    UT_ASSERT(replied(0, "IBIT STARTED", r0));
    for (t = 0.0; t < 60.0 && p2_of(0)->ibit == BIT_RUNNING; t += 0.05) {
        run(0.05);
        UT_ASSERT(p2_of(0)->ibit_progress >= prog || p2_of(0)->ibit != BIT_RUNNING);
        prog = p2_of(0)->ibit_progress;
        pump = pump || W.lane[0].fcs.p0.health.aux_pump;
        inhibit = inhibit || W.lane[0].fcs.p1.health.inhibit_start;
    }
    UT_EQ(p2_of(0)->ibit, BIT_PASS);
    UT_EQ(p2_of(0)->ibit_progress, FCS_BIT_PROG_DONE);
    UT_ASSERT(replied(0, "IBIT PASS", r0));
    UT_ASSERT(pump);
    UT_ASSERT(inhibit);
    UT_ASSERT(!p2_of(0)->ibit_drive && !p2_of(0)->ibit_disengage); /* servos and relay released */
    UT_EQ(fault_state(0, FLT_IBIT_FAIL, IB_MEMORY), -1);
    /* in flight: rejected */
    UT_ASSERT(sim_command(&W, "start air height=60"));
    run(3.0);
    r0 = W.rep_count;
    world_button(&W, HAL_BTN_IBIT);
    run(0.3);
    UT_ASSERT(replied(0, "IBIT REJECTED: aircraft not on ground with rotor stopped", r0));
    UT_ASSERT(p2_of(0)->ibit != BIT_RUNNING);
}

/** The initiated BIT fails at the step that finds the fault, logs FLT_IBIT_FAIL with that step
    and replies IBIT FAIL: no hydraulic pressure, a jammed servo, a RAM failure at the memory
    step. It aborts when the aircraft leaves the ground or an engine leaves OFF; an engine switch
    alone cannot start an engine meanwhile (start inhibited). */
/* @verifies LLR-FCS-BIT-012 LLR-FCS-BIT-013 LLR-FCS-BIT-014 LLR-FCS-BIT-015 LLR-FCS-BIT-017
             HLR-FCS-065 */
static void s_ibit_failures(void)
{
    uint32_t r0;
    double t;
    /* no pressure */
    world_init(&W, "");
    UT_ASSERT(pbit_done(10.0));
    UT_ASSERT(sim_command(&W, "fault hyd 1 fail"));
    UT_ASSERT(sim_command(&W, "fault hyd 2 fail"));
    r0 = W.rep_count;
    UT_EQ(ibit(30.0), BIT_FAIL);
    UT_EQ(fault_state(0, FLT_IBIT_FAIL, IB_PRESSURE), 0);
    UT_ASSERT(replied(0, "IBIT FAIL", r0));
    /* a jammed servo */
    world_init(&W, "");
    UT_ASSERT(pbit_done(10.0));
    UT_ASSERT(sim_command(&W, "fault act fwd jam"));
    UT_EQ(ibit(30.0), BIT_FAIL);
    UT_EQ(fault_state(0, FLT_IBIT_FAIL, IB_STROKE), 0);
    /* RAM failure found by the memory step */
    world_init(&W, "");
    UT_ASSERT(pbit_done(10.0));
    world_button(&W, HAL_BTN_IBIT);
    for (t = 0.0; t < 60.0 && p2_of(0)->ibit_step != IB_ENGAGE; t += 0.05) run(0.05);
    UT_EQ(p2_of(0)->ibit_step, IB_ENGAGE);
    W.lane[0].io.fail_ram = true;
    for (t = 0.0; t < 10.0 && p2_of(0)->ibit == BIT_RUNNING; t += 0.05) run(0.05);
    UT_EQ(p2_of(0)->ibit, BIT_FAIL);
    UT_EQ(fault_state(0, FLT_IBIT_FAIL, IB_MEMORY), 0);
    W.lane[0].io.fail_ram = false;
    /* the aircraft leaves the ground (lifted 0.5 m: weight-on-wheels opens): abort */
    world_init(&W, "");
    UT_ASSERT(pbit_done(10.0));
    world_button(&W, HAL_BTN_IBIT);
    run(1.0);
    UT_EQ(p2_of(0)->ibit, BIT_RUNNING);
    W.heli.pos[2] -= 0.5;
    for (t = 0.0; t < 2.0 && p2_of(0)->ibit == BIT_RUNNING; t += 0.01) run(0.01);
    UT_EQ(p2_of(0)->ibit, BIT_FAIL);
    run(2.0);
    UT_ASSERT(W.heli.wow && !W.heli.crashed);
    /* an engine switch at IDLE during IBIT: no start; an engine leaving OFF (its engine control
       unit in CRANK, as after resuming a running engine) aborts it */
    world_init(&W, "");
    UT_ASSERT(pbit_done(10.0));
    world_button(&W, HAL_BTN_IBIT);
    run(1.0);
    UT_ASSERT(sim_command(&W, "sw eng2 IDLE"));
    run(1.0);
    UT_EQ(p2_of(0)->ibit, BIT_RUNNING);
    UT_EQ(W.lane[0].fcs.p1.e[1].state, ENG_OFF);
    UT_EQ(p2_of(0)->eng.state[1], ENG_OFF);
    /* the lanes publish the state the engine control unit reports (HLR-FCS-401): the unit of
       engine 2 is put in CRANK, both channels */
    W.ecu.ch[1][0].ecu.e.state = (uint8_t)ECU_ENG_CRANK;
    W.ecu.ch[1][1].ecu.e.state = (uint8_t)ECU_ENG_CRANK;
    for (t = 0.0; t < 2.0 && p2_of(0)->ibit == BIT_RUNNING; t += 0.01) run(0.01);
    UT_EQ(p2_of(0)->ibit, BIT_FAIL);
    UT_ASSERT(sim_command(&W, "sw eng2 OFF"));
}

/** MASTER CAUTION and MASTER WARNING pressed on the ground station acknowledge the cautions and
    warnings: the lamps go out while the conditions remain. */
/* @verifies LLR-FCS-BIT-022 HLR-FCS-074 */
static void s_master_ack(void)
{
    world_init(&W, "");
    UT_ASSERT(pbit_done(10.0));
    UT_ASSERT(sim_command(&W, "sw lane C OFF"));
    UT_ASSERT(sim_command(&W, "fault hyd 1 fail"));
    run(3.0);
    UT_ASSERT(p2_of(0)->annunc.master_caution || p2_of(0)->annunc.master_warning);
    world_button(&W, HAL_BTN_MC_ACK);
    run(0.5);
    UT_ASSERT(!p2_of(0)->annunc.master_caution);
    world_button(&W, HAL_BTN_MW_ACK);
    run(0.5);
    UT_ASSERT(!p2_of(0)->annunc.master_warning);
}

/** Lane A restarted in a hover: its engine control starts with both engines OFF, finds them
    running with their switches at FLY and resumes control in FLY without cutting the fuel; the
    rotor and the hover are kept. */
/* @verifies LLR-FCS-ENG-010 LLR-FCS-ENG-013 HLR-FCS-057 */
static void s_lane_restart_resumes_engines(void)
{
    double n1_min = 1e9, nr_min = 1e9, h0;
    bool resumed = false;
    int k;
    world_init(&W, "");
    world_reset(&W, HELI_RESET_HOVER);
    run(10.0);
    h0 = heli_height(&W.heli);
    UT_EQ(W.lane[0].fcs.p1.e[0].state, ENG_FLY);
    UT_ASSERT(sim_command(&W, "sw lane A OFF"));
    run(1.0);
    UT_ASSERT(sim_command(&W, "sw lane A ON"));
    for (k = 0; k < 200; k++) {
        run(0.05);
        n1_min = fmin(n1_min, fmin(W.heli.eng[0].n1, W.heli.eng[1].n1));
        nr_min = fmin(nr_min, heli_nr(&W.heli));
        if (W.lane[0].run == LP_RUNNING && W.lane[0].fcs.p1.e[0].state == ENG_FLY &&
            W.lane[0].fcs.p1.e[1].state == ENG_FLY) {
            resumed = true;
        }
    }
    printf("    lane A restarted in the hover: engines resumed in FLY %s, N1 >= %.1f %%, NR >= %.1f %%\n",
           resumed ? "yes" : "no", n1_min, nr_min);
    UT_ASSERT(resumed);
    UT_ASSERT(n1_min > 80.0); /* no engine ran down */
    UT_ASSERT(nr_min > 97.0);
    UT_ASSERT(fabs(heli_height(&W.heli) - h0) < 3.0);
    UT_ASSERT(!W.heli.crashed);
}

void suite_bit_scenarios(void);
void suite_bit_scenarios(void)
{
    static const ut_case_t cases[] = {
        { "BIT: power-up BIT of three healthy lanes", s_pbit_pass },
        { "BIT: each power-up failure ends the BIT with its fault", s_pbit_failures },
        { "BIT: CCDL link missing at power-up is logged, the BIT passes", s_pbit_ccdl_timeout },
        { "BIT: initiated BIT accepted, run and passed; rejections; reset count", s_ibit_pass },
        { "BIT: initiated BIT failures and abort", s_ibit_failures },
        { "BIT: MASTER CAUTION and MASTER WARNING acknowledged", s_master_ack },
        { "restart: a lane restarted in flight resumes control of the running engines",
          s_lane_restart_resumes_engines },
    };
    (void)ut_run("Built-in test", cases, UT_COUNT(cases));
}
