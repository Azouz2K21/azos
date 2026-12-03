/**
 * @file test_vote_scn.c
 * @brief Closed-loop scenarios of the lanes' votes (review R1-007 and R1-010): a lane whose control
 *        law gives a value that is not a number, in the hover with three lanes and with two; all
 *        three lanes doing so and the backup control unit taking over; a sensor that reads a value
 *        that is not a number, in two lanes and in all three; and CCDL gaps seen by one lane at a
 *        time.
 *
 * The faults are put in by the test, not by the simulator: the control law of a lane is called
 * through a wrapper that can replace a servo command or an integrator of its output, and the HAL
 * of a lane through one that can replace a value of a sensor read or lose the messages of one
 * other lane. Everything behind them is the lanes' own software, the simulator's buses, the
 * actuators and the helicopter.
 *
 * Test equipment: not airborne software.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "bcu_host.h"
#include "commands.h"
#include "fcs_health_params.h"
#include "fcs_internal.h"
#include "fcs_vote_params.h"
#include "nan_watch.h"
#include "scenario.h"
#include "ut.h"
#include "world.h"

#define R2D (180.0 / 3.14159265358979323846)

/** Lane bits. */
#define BIT_A 0x1u
#define BIT_B 0x2u
#define BIT_C 0x4u

static world_t W;

/* ---- The control laws, through a wrapper that can break their output --------------------------- */

typedef enum { LAW_OK = 0, LAW_NAN_SERVO, LAW_INF_SERVO, LAW_NAN_INTEG } law_fault_t;

static const fcs_claw_ops_t *g_law[HAL_LANES]; /* the lanes' own laws */
static law_fault_t g_law_fault[HAL_LANES];

static void law_step(unsigned lane, void *state, const fcs_claw_in_t *in, fcs_claw_out_t *out)
{
    g_law[lane]->step(state, in, out);
    if (g_law_fault[lane] == LAW_NAN_SERVO) {
        out->servo[HAL_ACT_FWD] = NAN;
    } else if (g_law_fault[lane] == LAW_INF_SERVO) {
        out->servo[HAL_ACT_TAIL] = INFINITY;
    } else if (g_law_fault[lane] == LAW_NAN_INTEG) {
        out->integ[INT_HEAVE] = NAN;
    } else {
        /* the law as it is */
    }
}

static void init_a(void *s) { g_law[0]->init(s); }
static void init_b(void *s) { g_law[1]->init(s); }
static void init_c(void *s) { g_law[2]->init(s); }
static void step_a(void *s, const fcs_claw_in_t *in, fcs_claw_out_t *out) { law_step(0u, s, in, out); }
static void step_b(void *s, const fcs_claw_in_t *in, fcs_claw_out_t *out) { law_step(1u, s, in, out); }
static void step_c(void *s, const fcs_claw_in_t *in, fcs_claw_out_t *out) { law_step(2u, s, in, out); }
static void eq_a(void *s, const azos_f32 integ[INT_COUNT]) { g_law[0]->equalize(s, integ); }
static void eq_b(void *s, const azos_f32 integ[INT_COUNT]) { g_law[1]->equalize(s, integ); }
static void eq_c(void *s, const azos_f32 integ[INT_COUNT]) { g_law[2]->equalize(s, integ); }

static const fcs_claw_ops_t k_law_wrap[HAL_LANES] = {
    { "A, through the test", init_a, step_a, eq_a },
    { "B, through the test", init_b, step_b, eq_b },
    { "C, through the test", init_c, step_c, eq_c }
};

/* ---- The HAL, through a wrapper that can break a sensor read or lose a lane's messages --------- */

typedef enum {
    IN_OK = 0, IN_IMU_Q, IN_AHRS_THETA, IN_AIR_PT, IN_RADALT, IN_GNSS_VN, IN_STICK_LON, IN_NR, IN_LVDT,
    IN_KINDS
} in_fault_t;

static const char *const k_in_name[IN_KINDS] = {
    "none", "IMU pitch rate", "AHRS pitch attitude", "pitot pressure", "radar altimeter", "GNSS velocity north",
    "longitudinal cyclic", "rotor speed", "forward servo position"
};
/** The sensor group each of them belongs to. */
static const fcs_sensor_group_t k_in_group[IN_KINDS] = {
    SG_IMU, SG_IMU, SG_AHRS, SG_AIR, SG_RADALT, SG_GNSS, SG_INCEPT, SG_NR, SG_LVDT
};

/** Seconds until the lanes report such a sensor invalid: its persistence (FCP_INVALID_PERSIST: IMU,
 *  AHRS, inceptors, rotor speed and LVDTs 100 ms, air data 0.5 s, radar altimeter 2 s, GNSS 5 s) and a
 *  margin. */
static const double k_in_wait[IN_KINDS] = { 0.0, 1.0, 1.0, 1.5, 3.0, 6.0, 1.0, 1.0, 1.0 };

static const hal_t *g_hal[HAL_LANES]; /* the lanes' own HAL */
static hal_ops_t g_ops[HAL_LANES];
static hal_t g_hal_wrap[HAL_LANES];
static in_fault_t g_in_fault[HAL_LANES];
static uint8_t g_deaf[HAL_LANES];     /* bit j: this lane receives nothing from lane j */

static unsigned lane_of(const void *ctx)
{
    unsigned i, l = 0u;
    for (i = 0u; i < HAL_LANES; i++) {
        if (g_hal[i]->ctx == ctx) {
            l = i;
        }
    }
    return l;
}

#define IN_READ(name, type, kind, field)                               \
    static hal_status_t w_##name(void *ctx, type *out)                 \
    {                                                                  \
        unsigned l = lane_of(ctx);                                     \
        hal_status_t st = g_hal[l]->ops->name(ctx, out);               \
        if (g_in_fault[l] == (kind)) {                                 \
            out->field = NAN;                                          \
        }                                                              \
        return st;                                                     \
    }

IN_READ(imu_read, hal_imu_t, IN_IMU_Q, q)
IN_READ(ahrs_read, hal_ahrs_t, IN_AHRS_THETA, theta)
IN_READ(air_read, hal_air_t, IN_AIR_PT, p_total)
IN_READ(radalt_read, hal_radalt_t, IN_RADALT, height)
IN_READ(gnss_read, hal_gnss_t, IN_GNSS_VN, vel_n)
IN_READ(inceptors_read, hal_inceptors_t, IN_STICK_LON, lon)
IN_READ(rotor_read, hal_rotor_t, IN_NR, nr)
IN_READ(act_fb_read, hal_act_fb_t, IN_LVDT, pos[HAL_ACT_FWD])

static hal_status_t w_ccdl_recv(void *ctx, azos_u8 from, azos_u8 ch, void *buf, azos_u16 size, azos_u16 *len)
{
    unsigned l = lane_of(ctx);
    hal_status_t st = g_hal[l]->ops->ccdl_recv(ctx, from, ch, buf, size, len);
    if ((from < HAL_LANES) && ((g_deaf[l] & (1u << from)) != 0u)) {
        *len = 0u;
        st = HAL_E_INVALID; /* the message is taken off the link and lost */
    }
    return st;
}

/* ---- Helpers ---------------------------------------------------------------------------------- */

/** What the commands and the aircraft did while flying. */
typedef struct {
    double max_att_deg, min_alt, max_alt;
    double max_step;   /**< Largest change of a voted servo command of a lane from one step to the next. */
    double max_ram;    /**< Largest change of a ram position from one step to the next. */
    bool finite;       /**< Every voted command, every command written and every ram position a number. */
    bool crashed;
    double prev_voted[HAL_LANES][HAL_ACTS];
    double prev_ram[HELI_ACTS];
    bool have;
} watch_t;

static void watch_reset(watch_t *wt)
{
    memset(wt, 0, sizeof(*wt));
    wt->min_alt = 1e9;
    wt->max_alt = -1e9;
    wt->finite = true;
}

static void fly(double s, watch_t *wt)
{
    uint64_t n = (uint64_t)(s * WORLD_STEPS_PER_S + 0.5);
    unsigned i, a;
    while (n-- > 0u) {
        world_step(&W);
        sim_tick(&W);
        if (wt != NULL) {
            double att = fmax(fabs(W.heli.phi), fabs(W.heli.theta)) * R2D;
            double h = heli_height(&W.heli);
            if (att > wt->max_att_deg) wt->max_att_deg = att;
            if (h < wt->min_alt) wt->min_alt = h;
            if (h > wt->max_alt) wt->max_alt = h;
            if (W.heli.crashed) wt->crashed = true;
            for (i = 0u; i < HAL_LANES; i++) {
                const fcs_p0_t *p0 = &W.lane[i].fcs.p0;
                for (a = 0u; a < HAL_ACTS; a++) {
                    double v = (double)p0->servo_voted[a];
                    if (!isfinite(v) || !isfinite((double)W.lane[i].io.act_cmd.pos[a]) || !isfinite(W.lane[i].drive[a])) {
                        wt->finite = false;
                    }
                    if (wt->have && (W.lane[i].run == LP_RUNNING) && !(fabs(v - wt->prev_voted[i][a]) <= wt->max_step)) {
                        wt->max_step = fabs(v - wt->prev_voted[i][a]);
                    }
                    wt->prev_voted[i][a] = v;
                }
            }
            for (a = 0u; a < HELI_ACTS; a++) {
                if (!isfinite(W.heli.act[a])) {
                    wt->finite = false;
                }
                if (wt->have && !(fabs(W.heli.act[a] - wt->prev_ram[a]) <= wt->max_ram)) {
                    wt->max_ram = fabs(W.heli.act[a] - wt->prev_ram[a]);
                }
                wt->prev_ram[a] = W.heli.act[a];
            }
            wt->have = true;
        }
    }
}

/** The hover on the three lanes, every lane's law and HAL going through the test's wrappers. */
static void boot_hover(void)
{
    unsigned i;
    world_init(&W, "");
    world_reset(&W, HELI_RESET_HOVER);
    fly(5.0, NULL);
    for (i = 0u; i < HAL_LANES; i++) {
        fcs_lane_t *l = &W.lane[i].fcs;
        g_law[i] = l->p0.claw;
        g_law_fault[i] = LAW_OK;
        l->p0.claw = &k_law_wrap[i];
        g_hal[i] = l->hal;
        g_ops[i] = *l->hal->ops;
        g_ops[i].imu_read = w_imu_read;
        g_ops[i].ahrs_read = w_ahrs_read;
        g_ops[i].air_read = w_air_read;
        g_ops[i].radalt_read = w_radalt_read;
        g_ops[i].gnss_read = w_gnss_read;
        g_ops[i].inceptors_read = w_inceptors_read;
        g_ops[i].rotor_read = w_rotor_read;
        g_ops[i].act_fb_read = w_act_fb_read;
        g_ops[i].ccdl_recv = w_ccdl_recv;
        g_hal_wrap[i].ops = &g_ops[i];
        g_hal_wrap[i].ctx = l->hal->ctx;
        l->hal = &g_hal_wrap[i];
        g_in_fault[i] = IN_OK;
        g_deaf[i] = 0u;
    }
}

static int engaged_lanes(void)
{
    int i, n = 0;
    for (i = 0; i < (int)HAL_LANES; i++) n += W.lane[i].relay ? 1 : 0;
    return n;
}

static bool has_cas(int lane, int c)
{
    const msg_tlm_health_t *h = &W.lane[lane].tlm.health;
    int i;
    for (i = 0; i < h->n_cas && i < (int)FCS_CAS_MAX; i++) {
        if (h->cas[i] == (uint8_t)c) return true;
    }
    return false;
}

static bool fault_on(int lane, fcs_fault_t code, int detail)
{
    const fcs_p2_t *p2 = &W.lane[lane].fcs.p2;
    int i;
    for (i = 0; i < p2->n_faults; i++) {
        if (p2->faults[i].code == (fcs_fault_code_t)code && p2->faults[i].active &&
            (detail < 0 || p2->faults[i].detail == (azos_u8)detail)) {
            return true;
        }
    }
    return false;
}

static unsigned fault_times(int lane, fcs_fault_t code, int detail)
{
    const fcs_p2_t *p2 = &W.lane[lane].fcs.p2;
    unsigned n = 0u;
    int i;
    for (i = 0; i < p2->n_faults; i++) {
        if (p2->faults[i].code == (fcs_fault_code_t)code && p2->faults[i].detail == (azos_u8)detail) {
            n = p2->faults[i].occurrences;
        }
    }
    return n;
}

/** Fly until a lane's relay is open, at most s seconds; the time it took (s when it stayed closed). */
static double fly_until_open(int lane, double s, watch_t *wt)
{
    const double dt = 1.0 / (double)WORLD_STEPS_PER_S;
    double t = 0.0;
    while (t < s && W.lane[lane].relay) {
        fly(dt, wt);
        t += dt;
    }
    return t;
}

/** The hover before a fault: its largest command and ram steps, as the measure of "continuous". */
static void hover_reference(watch_t *ref)
{
    watch_reset(ref);
    fly(3.0, ref);
    UT_ASSERT(ref->finite && !ref->crashed);
    UT_EQ(engaged_lanes(), 3);
}

/** Continuous: no command or ram step larger than in the hover before, with a small allowance. */
static void expect_continuous(const watch_t *wt, const watch_t *ref)
{
    UT_ASSERT(wt->finite);
    UT_ASSERT(wt->max_step <= (3.0 * ref->max_step) + 0.01);
    UT_ASSERT(wt->max_ram <= (3.0 * ref->max_ram) + 0.002);
}

/* ---- Cases ------------------------------------------------------------------------------------ */

/* One lane's control law gives a servo command that is not a number, each lane in turn, with NaN
   and with an infinity. Before the fix: lane B's NaN became the voted command and every lane
   wrote -1.0; lane A's or C's was never counted.
 * @verifies HLR-FCS-430 HLR-FCS-014 HLR-FCS-015 HLR-FCS-016 HLR-FCS-072 */
static void s_lane_nan_command(void)
{
    static const law_fault_t k_kind[] = { LAW_NAN_SERVO, LAW_INF_SERVO };
    unsigned bad, k;
    nan_watch_expect();
    for (bad = 0u; bad < HAL_LANES; bad++) {
        for (k = 0u; k < UT_COUNT(k_kind); k++) {
            const unsigned o1 = (bad + 1u) % HAL_LANES;
            const unsigned o2 = (bad + 2u) % HAL_LANES;
            watch_t ref, wt;
            double t;
            boot_hover();
            hover_reference(&ref);
            g_law_fault[bad] = k_kind[k];
            watch_reset(&wt);
            t = fly_until_open((int)bad, 1.0, &wt);
            /* out within the 50 ms of the monitor and a frame, by itself and by the two others */
            UT_ASSERT(t < 0.075);
            UT_ASSERT(W.lane[o1].relay && W.lane[o2].relay);
            fly(1.0, &wt);
            UT_ASSERT((W.lane[o1].fcs.p0.voted_out & (1u << bad)) != 0u);
            UT_ASSERT((W.lane[o2].fcs.p0.voted_out & (1u << bad)) != 0u);
            UT_EQ(W.lane[bad].fcs.p0.state, LS_FAILED);
            fly(10.0, &wt);
            UT_EQ(engaged_lanes(), 2);
            UT_ASSERT(!wt.crashed);
            expect_continuous(&wt, &ref);
            UT_ASSERT(wt.max_att_deg < ref.max_att_deg + 2.0);
            UT_ASSERT((wt.max_alt - wt.min_alt) < 2.0);
            /* the usual alert, and the record that says why */
            UT_ASSERT(has_cas((int)o1, CAS_LANE_A + (int)bad));
            UT_ASSERT(fault_on((int)o1, FLT_LANE_VOTED_OUT, (int)bad));
            UT_ASSERT(fault_on((int)o1, FLT_LANE_CMD_NAN, (int)bad));
            UT_ASSERT(fault_on((int)bad, FLT_LANE_CMD_NAN, (int)bad));
            printf("    lane %c, %s: out after %.0f ms, largest command step %.4f (hover %.4f), ram step %.5f (hover %.5f), "
                   "attitude %.1f deg\n", 'A' + (int)bad, (k == 0u) ? "NaN" : "infinity", t * 1e3, wt.max_step, ref.max_step,
                   wt.max_ram, ref.max_ram, wt.max_att_deg);
        }
    }
}

/* Two lanes engaged, the third halted before: one of the two gives a command that is not a number,
   then (another flight) an integrator that is not a number. Before the fix the mean of the two was
   NaN and both lanes wrote -1.0 on every servo; the NaN integrator was written into the healthy
   lane by the equalisation.
 * @verifies HLR-FCS-430 HLR-FCS-014 HLR-FCS-016 HLR-FCS-017 HLR-FCS-072 */
static void s_lane_nan_two(void)
{
    static const law_fault_t k_kind[] = { LAW_NAN_SERVO, LAW_NAN_INTEG };
    unsigned lost, k, pick;
    nan_watch_expect();
    for (lost = 0u; lost < HAL_LANES; lost++) {
        for (k = 0u; k < UT_COUNT(k_kind); k++) {
            for (pick = 1u; pick <= 2u; pick++) {
                const unsigned bad = (lost + pick) % HAL_LANES;
                const unsigned good = (lost + 3u - pick) % HAL_LANES;
                watch_t ref, wt;
                double t;
                boot_hover();
                W.lane[lost].lane_fault = LF_HALT;
                fly(3.0, NULL);
                UT_EQ(engaged_lanes(), 2);
                watch_reset(&ref);
                fly(3.0, &ref);
                UT_ASSERT(ref.finite);
                g_law_fault[bad] = k_kind[k];
                watch_reset(&wt);
                t = fly_until_open((int)bad, 1.0, &wt);
                UT_ASSERT(t < 0.075);               /* it takes itself out: the one lane left cannot vote it out */
                UT_ASSERT(W.lane[good].relay);
                fly(10.0, &wt);
                UT_EQ(engaged_lanes(), 1);
                UT_ASSERT(W.lane[good].relay);
                UT_ASSERT(!wt.crashed);
                expect_continuous(&wt, &ref);
                UT_ASSERT(wt.max_att_deg < ref.max_att_deg + 2.0);
                UT_ASSERT((wt.max_alt - wt.min_alt) < 2.0);
                UT_ASSERT(has_cas((int)good, CAS_LANE_A + (int)bad));
                UT_ASSERT(has_cas((int)good, CAS_LANE_A + (int)lost));
                UT_ASSERT(fault_on((int)good, FLT_LANE_CMD_NAN, (int)bad));
                UT_ASSERT(!bcu_host_engaged(&W));   /* one lane flies */
                printf("    lane %c halted, lane %c %s: out after %.0f ms, lane %c alone, largest command step %.4f "
                       "(before %.4f), attitude %.1f deg\n", 'A' + (int)lost, 'A' + (int)bad,
                       (k == 0u) ? "NaN command" : "NaN integrator", t * 1e3, 'A' + (int)good, wt.max_step, ref.max_step,
                       wt.max_att_deg);
            }
        }
    }
}

/* All three lanes give a command that is not a number in the same frame (a common error of the
   three). The last voted command is held: for less than VOT_OUTPUT_PERSIST (50 ms), after which
   every lane has latched its own fault and opened its relay; the backup control unit engages by
   itself on the loss of the lanes and flies. Before the fix every lane wrote -1.0 on every servo.
 * @verifies HLR-FCS-430 HLR-FCS-016 HLR-BCU-007 HLR-BCU-012 HLR-FCS-279 HLR-FCS-072 */
static void s_lanes_nan_backup(void)
{
    const double dt = 1.0 / (double)WORLD_STEPS_PER_S;
    const double bound = (double)VOT_OUTPUT_PERSIST * (double)FCS_DT; /* 50 ms */
    watch_t ref, wt;
    double t = 0.0, t_open = -1.0, t_backup = -1.0;
    double ram0[HELI_ACTS];
    double held = 0.0;
    unsigned i, a;

    nan_watch_expect();
    boot_hover();
    hover_reference(&ref);
    UT_ASSERT(W.bcu.bcu.armed && !bcu_host_engaged(&W));
    for (a = 0u; a < HELI_ACTS; a++) {
        ram0[a] = W.heli.act[a];
    }
    for (i = 0u; i < HAL_LANES; i++) {
        g_law_fault[i] = LAW_NAN_SERVO;
    }
    watch_reset(&wt);
    while (t < 0.5) {
        fly(dt, &wt);
        t += dt;
        if (t_open < 0.0) {
            /* while a lane still drives: the rams stay where the last command put them */
            for (a = 0u; a < HELI_ACTS; a++) {
                if (fabs(W.heli.act[a] - ram0[a]) > held) held = fabs(W.heli.act[a] - ram0[a]);
            }
            if (engaged_lanes() == 0) t_open = t;
        }
        if (t_backup < 0.0 && bcu_host_engaged(&W)) t_backup = t;
    }
    /* the hold: every lane's relay open within the bound and a frame of the sample time */
    UT_ASSERT(t_open > 0.0 && t_open < bound + (double)FCS_DT + 0.002);
    UT_ASSERT(held < 0.01);
    for (i = 0u; i < HAL_LANES; i++) {
        UT_EQ(W.lane[i].fcs.p0.state, LS_FAILED);
        UT_EQ(W.lane[i].fcs.p0.own_fault, true);
    }
    /* the backup unit: by itself, on the loss of the lanes (HLR-BCU-007: 50 ms without a lane) */
    UT_ASSERT(t_backup > 0.0 && t_backup < t_open + 0.120);
    UT_ASSERT(!W.bcu.bcu.by_pilot);
    UT_ASSERT(wt.finite);
    UT_ASSERT(wt.max_ram <= (3.0 * ref.max_ram) + 0.002);     /* no step of the rams at the hand-over */
    fly(3.0, &wt);
    UT_ASSERT(bcu_host_engaged(&W));
    UT_EQ(engaged_lanes(), 0);
    UT_ASSERT(!wt.crashed && wt.finite);
    UT_ASSERT(wt.max_att_deg < 10.0);                         /* inceptors untouched for 3.5 s */
    UT_ASSERT((wt.max_alt - wt.min_alt) < 5.0);
    /* the usual alerts: BACKUP FCS, and the three lanes */
    UT_ASSERT(has_cas(0, CAS_BACKUP_FCS));
    UT_ASSERT(W.annunc.master_warning);
    UT_ASSERT(has_cas(0, CAS_LANE_A) && has_cas(0, CAS_LANE_B) && has_cas(0, CAS_LANE_C));
    UT_ASSERT(fault_on(0, FLT_LANE_CMD_NAN, 0) && fault_on(1, FLT_LANE_CMD_NAN, 1) && fault_on(2, FLT_LANE_CMD_NAN, 2));
    printf("    three lanes: relays open %.1f ms after the first NaN (bound %.0f ms), rams moved %.4f while held, backup "
           "engaged at %.1f ms, attitude %.1f deg in 3.5 s\n", t_open * 1e3, bound * 1e3, held, t_backup * 1e3,
           wt.max_att_deg);
}

/* A sensor that reads a value that is not a number, each class in turn: in lanes A and C only (the
   two lanes whose laws took a NaN the same way, against lane B), and in all three. The sensor is
   reported invalid as any invalid sensor is, the lanes vote the others' or revert as for a lost
   sensor, no lane is voted out or disengages, and the commands stay numbers.
 * @verifies HLR-FCS-432 HLR-FCS-430 HLR-FCS-011 HLR-FCS-012 HLR-FCS-072 */
static void s_sensor_nan(void)
{
    unsigned kind, all, i;
    for (kind = 1u; kind < (unsigned)IN_KINDS; kind++) {
        for (all = 0u; all < 2u; all++) {
            const fcs_sensor_group_t g = k_in_group[kind];
            const uint8_t lanes = (all != 0u) ? (BIT_A | BIT_B | BIT_C) : (BIT_A | BIT_C);
            watch_t ref, wt;
            boot_hover();
            hover_reference(&ref);
            for (i = 0u; i < HAL_LANES; i++) {
                if ((lanes & (1u << i)) != 0u) {
                    g_in_fault[i] = (in_fault_t)kind;
                }
            }
            watch_reset(&wt);
            fly(k_in_wait[kind], &wt);
            /* no lane out, nobody voted failed, every command a number */
            UT_EQ(engaged_lanes(), 3);
            for (i = 0u; i < HAL_LANES; i++) {
                const fcs_p0_t *p0 = &W.lane[i].fcs.p0;
                UT_EQ(p0->voted_out, 0);
                UT_EQ(p0->vote_out, 0);
                UT_EQ(p0->own_fault, false);
                UT_EQ(p0->cmd_nan_seen, 0);
                UT_EQ(p0->in_nan_seen, 0);          /* stopped before the laws */
                UT_EQ(p0->state, LS_OPERATE);
            }
            UT_ASSERT(wt.finite && !wt.crashed);
            UT_ASSERT(!bcu_host_engaged(&W));
            /* the usual fault: each such lane's sensor reported invalid, by every lane */
            for (i = 0u; i < HAL_LANES; i++) {
                if ((lanes & (1u << i)) != 0u) {
                    UT_ASSERT(fault_on(1, FLT_SENSOR_INVALID, ((int)g * (int)HLT_GROUP_DETAIL) + (int)i));
                } else {
                    UT_ASSERT(!fault_on(1, FLT_SENSOR_INVALID, ((int)g * (int)HLT_GROUP_DETAIL) + (int)i));
                }
            }
            UT_EQ(W.lane[1].fcs.p0.v.n_src[g], (all != 0u) ? 0 : 1);
            if (all == 0u) {
                /* lane B's sensor flies the aircraft, as before */
                fly(6.0, &wt);
                UT_EQ(engaged_lanes(), 3);
                UT_ASSERT(wt.finite && !wt.crashed);
                expect_continuous(&wt, &ref);
                UT_ASSERT(wt.max_att_deg < ref.max_att_deg + 3.0);
                UT_ASSERT(has_cas(1, CAS_SENSOR_DEGRADED));
            }
            printf("    %s not a number in %s: sources left %u, attitude %.1f deg, largest command step %.4f (hover %.4f)\n",
                   k_in_name[kind], (all != 0u) ? "all three lanes" : "lanes A and C", (unsigned)W.lane[1].fcs.p0.v.n_src[g],
                   wt.max_att_deg, wt.max_step, ref.max_step);
        }
    }
}

/** Lane `deaf` receives nothing from lane `from` for ms milliseconds. */
static void link_gap(unsigned deaf, unsigned from, double ms, watch_t *wt)
{
    g_deaf[deaf] = (uint8_t)(g_deaf[deaf] | (1u << from));
    fly(ms / 1e3, wt);
    g_deaf[deaf] = (uint8_t)(g_deaf[deaf] & (uint8_t)~(1u << from));
}

/* The review's case R1-010: lane A misses lane B for 40 ms; later lane C misses lane B for 40 ms.
   Each raises its ballot and withdraws it 1 s after the link is back; lane B, which never had two
   lanes against it at once, stays in (before: voted out and its relay forced open at the second
   gap, however long after the first). Each ballot is recorded for maintenance. Two gaps within
   the same second still vote the lane out.
 * @verifies HLR-FCS-431 HLR-FCS-015 HLR-FCS-061 */
static void s_link_gaps_apart(void)
{
    watch_t wt;
    unsigned i;

    boot_hover();
    watch_reset(&wt);
    link_gap(0u, 1u, 40.0, &wt);
    fly(0.05, &wt);
    UT_EQ(W.lane[0].fcs.p0.vote_out, BIT_B);            /* lane A's ballot */
    UT_ASSERT(fault_on(0, FLT_LANE_BALLOT, 1));          /* on record */
    UT_EQ(engaged_lanes(), 3);
    fly(1.2, &wt);
    UT_EQ(W.lane[0].fcs.p0.vote_out, 0);                /* withdrawn: the link has been back for 1 s */
    UT_ASSERT(!fault_on(0, FLT_LANE_BALLOT, 1));
    fly(5.0, &wt);                                       /* "two hours later" */
    link_gap(2u, 1u, 40.0, &wt);
    fly(0.05, &wt);
    UT_EQ(W.lane[2].fcs.p0.vote_out, BIT_B);            /* lane C's ballot, alone */
    UT_ASSERT(fault_on(2, FLT_LANE_BALLOT, 1));
    fly(3.0, &wt);
    UT_EQ(engaged_lanes(), 3);
    UT_ASSERT(W.lane[1].relay && !W.lane[1].forced_open);
    for (i = 0u; i < HAL_LANES; i++) {
        UT_EQ(W.lane[i].fcs.p0.voted_out, 0);
        UT_EQ(W.lane[i].fcs.p0.vote_out, 0);
        UT_EQ(W.lane[i].fcs.p0.state, LS_OPERATE);
        UT_ASSERT(!has_cas((int)i, CAS_LANE_B));
    }
    UT_ASSERT(wt.finite && !wt.crashed);
    /* a link that drops again and again is seen as that: four more gaps, 2 s apart */
    for (i = 0u; i < 4u; i++) {
        fly(2.0, &wt);
        link_gap(0u, 1u, 40.0, &wt);
    }
    fly(0.05, &wt);
    UT_EQ(fault_times(0, FLT_LANE_BALLOT, 1), 5);
    UT_EQ(engaged_lanes(), 3);

    /* both lanes miss lane B within the same second: voted out, as a lane that is failing should be */
    boot_hover();
    watch_reset(&wt);
    link_gap(0u, 1u, 40.0, &wt);
    fly(0.5, &wt);
    link_gap(2u, 1u, 40.0, &wt);
    fly(0.5, &wt);
    UT_ASSERT(!W.lane[1].relay);
    UT_ASSERT((W.lane[0].fcs.p0.voted_out & BIT_B) != 0u && (W.lane[2].fcs.p0.voted_out & BIT_B) != 0u);
    fly(5.0, &wt);
    UT_EQ(engaged_lanes(), 2);
    UT_ASSERT(has_cas(0, CAS_LANE_B));
    UT_ASSERT(wt.finite && !wt.crashed && wt.max_att_deg < 10.0);
}

void suite_vote_scenarios(void);
void suite_vote_scenarios(void)
{
    static const ut_case_t cases[] = {
        { "lane votes: one lane's command not a number, each lane in turn", s_lane_nan_command },
        { "lane votes: two lanes engaged, one gives a command or an integrator not a number", s_lane_nan_two },
        { "lane votes: all three lanes not a number, the command held under 50 ms, backup engages", s_lanes_nan_backup },
        { "lane votes: a sensor not a number, in lanes A and C and in all three", s_sensor_nan },
        { "lane votes: link gaps seen by one lane at a time vote nobody out", s_link_gaps_apart },
    };
    (void)ut_run("Lane votes, closed loop", cases, UT_COUNT(cases));
}
