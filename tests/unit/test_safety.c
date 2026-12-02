/**
 * @file test_safety.c
 * @brief Unit tests of the flight-safety functions: forward-flight mode on airspeed and its
 *        fall-back (fcs_modes.c), the speeds of the turn coordination, the vortex-ring cue and
 *        the low-speed speed range (fcs_guidance.c, fcs_cue.c), and their fault and crew alert.
 */
#include <string.h>

#include "fcs_cue_params.h"
#include "fcs_fault_log.h"
#include "fcs_guid_params.h"
#include "fcs_internal.h"
#include "fcs_modes_params.h"
#include "ut.h"

static fcs_lane_t L;

/** A lane airborne in NORMAL law with every sensor valid, at a ground speed along the heading
 *  and a voted calibrated airspeed. */
static void airborne(float vx, float cas)
{
    int i;
    memset(&L, 0, sizeof(L));
    for (i = 0; i < SG_COUNT; i++) {
        L.p0.v.ok[i] = true;
    }
    L.p0.health.pbit = (uint8_t)BIT_PASS;
    L.p0.phase = PH_HOVER;
    L.p0.law = LAW_NORMAL;
    L.p0.guid.law = LAW_NORMAL;
    L.p0.v.nr = 100.0f;
    L.p0.v.inc.coll = 0.5f;
    L.p0.nav.att_ok = L.p0.nav.rate_ok = L.p0.nav.vel_ok = L.p0.nav.alt_ok = L.p0.nav.agl_ok = true;
    L.p0.nav.tas_ok = true;
    L.p0.nav.agl = 100.0f;
    L.p0.nav.vx = vx;
    L.p0.nav.vn = vx; /* heading north */
    L.p0.nav.gs = (vx < 0.0f) ? -vx : vx;
    L.p0.v.air.ias = cas;
    L.p0.nav.ias = cas;
    L.p0.nav.tas = cas;
    L.p0.eng.state[0] = (uint8_t)ENG_FLY;
    L.p0.eng.state[1] = (uint8_t)ENG_FLY;
    L.p0.eng.tq_margin = 40.0f;
}

/** One frame of the mode logic with the navigation detections cleared as fcs_proc_nav does. */
static bool modes(float vx, float cas)
{
    L.p0.nav.vx = vx;
    L.p0.v.air.ias = cas;
    L.p0.navf.faults = 0u;
    fcs_proc_modes(&L);
    return L.p0.fwd_mode;
}

/* @verifies LLR-FCS-MOD-240 LLR-FCS-MOD-013 HLR-FCS-240 HLR-FCS-034 */
static void t_fwd_mode_airspeed(void)
{
    const float in = MOD_FWD_ENTER, out = MOD_FWD_EXIT, gin = MOD_FWD_GS_ENTER, gout = MOD_FWD_GS_EXIT;
    airborne(0.0f, 0.0f);
    /* calm air: entered above 15 m/s, kept in the band, left below 10 m/s */
    UT_ASSERT(!modes(in - 0.5f, in - 0.5f));
    UT_ASSERT(modes(in + 0.5f, in + 0.5f));
    UT_ASSERT(modes(out + 0.5f, out + 0.5f));
    L.p0.hdg_hold = true;
    L.p0.pos_hold = true;
    UT_ASSERT(!modes(out - 0.5f, out - 0.5f));
    UT_ASSERT(L.p0.stick_recentre);           /* the stick must be centred again */
    UT_ASSERT(!L.p0.hdg_hold && !L.p0.pos_hold); /* holds released on the change */
    UT_ASSERT(!modes(in - 0.5f, in - 0.5f));  /* hysteresis: not re-entered in the band */
    UT_EQ(L.p0.navf.faults & NF_LAW_GS, 0);

    /* 20 m/s head wind: a hover over the spot keeps the low-speed law (ground-speed floor) */
    airborne(0.0f, 20.0f);
    UT_ASSERT(!modes(0.0f, 20.0f));
    UT_ASSERT(!modes(gin - 0.5f, 20.0f + gin - 0.5f));
    /* moving forward over the ground: forward flight at 10 m/s of ground speed, 30 of airspeed,
       where the ground speed alone (10 < 15) never entered it */
    UT_ASSERT(modes(gin + 0.5f, 20.0f + gin + 0.5f));
    UT_ASSERT(modes(10.0f, 30.0f));
    UT_ASSERT(modes(gout + 0.5f, 20.0f + gout + 0.5f));
    /* slowing down to the hover into the wind: left below 2 m/s of ground speed */
    UT_ASSERT(!modes(gout - 0.5f, 20.0f + gout - 0.5f));
    UT_ASSERT(!modes(gin - 0.5f, 20.0f + gin - 0.5f)); /* hysteresis on the ground speed */

    /* 20 m/s tail wind: 18 m/s over the ground is 2 m/s backwards through the air: low speed */
    airborne(18.0f, 0.0f);
    UT_ASSERT(!modes(18.0f, 0.0f));
    UT_ASSERT(!modes(34.0f, 14.0f));
    UT_ASSERT(modes(36.0f, 16.0f));
    UT_ASSERT(modes(31.0f, 11.0f));
    UT_ASSERT(!modes(29.0f, 9.0f)); /* left on airspeed at 29 m/s of ground speed */

    /* on the ground, or without valid velocity: off */
    airborne(40.0f, 40.0f);
    UT_ASSERT(modes(40.0f, 40.0f));
    L.p0.v.wow = true;
    UT_ASSERT(!modes(40.0f, 40.0f));
    L.p0.v.wow = false;
    UT_ASSERT(modes(40.0f, 40.0f));
    L.p0.nav.vel_ok = false;
    UT_ASSERT(!modes(40.0f, 40.0f));
}

/* @verifies LLR-FCS-MOD-241 HLR-FCS-241 */
static void t_fwd_mode_fallback(void)
{
    /* air data invalid, no wind estimate: the ground speed along the heading, and reported */
    airborne(0.0f, 0.0f);
    L.p0.v.ok[SG_AIR] = false;
    UT_ASSERT(!modes(MOD_FWD_ENTER - 0.5f, 99.0f)); /* the airspeed value is not used */
    UT_ASSERT((L.p0.navf.faults & NF_LAW_GS) != 0u);
    UT_ASSERT(modes(MOD_FWD_ENTER + 0.5f, 0.0f));
    UT_ASSERT(modes(MOD_FWD_EXIT + 0.5f, 0.0f));
    UT_ASSERT(!modes(MOD_FWD_EXIT - 0.5f, 0.0f));
    UT_ASSERT((L.p0.navf.faults & NF_LAW_GS) != 0u);

    /* airspeed declared unreliable: the same fall-back */
    airborne(20.0f, 99.0f);
    L.p0.nav.ias_unrel = true;
    UT_ASSERT(modes(20.0f, 0.0f)); /* 20 m/s of ground speed enters; the voted airspeed (0) is not used */
    UT_ASSERT((L.p0.navf.faults & NF_LAW_GS) != 0u);

    /* with a wind estimate held: the navigation airspeed (ground velocity less the wind) */
    airborne(10.0f, 0.0f);
    L.p0.v.ok[SG_AIR] = false;
    L.p0.navf.wind_init = true;
    L.p0.nav.ias = 30.0f; /* 20 m/s head wind remembered */
    UT_ASSERT(modes(10.0f, 0.0f));
    L.p0.nav.ias = 20.0f + MOD_FWD_GS_EXIT - 0.5f;
    UT_ASSERT(!modes(MOD_FWD_GS_EXIT - 0.5f, 0.0f)); /* the ground-speed floor still applies */
    UT_ASSERT((L.p0.navf.faults & NF_LAW_GS) != 0u);

    /* on the ground nothing is reported; with air data back the report ends */
    airborne(0.0f, 0.0f);
    L.p0.v.ok[SG_AIR] = false;
    L.p0.v.wow = true;
    (void)modes(0.0f, 0.0f);
    UT_EQ(L.p0.navf.faults & NF_LAW_GS, 0);
    L.p0.v.wow = false;
    L.p0.v.ok[SG_AIR] = true;
    (void)modes(0.0f, 0.0f);
    UT_EQ(L.p0.navf.faults & NF_LAW_GS, 0);
}

/** Run the guidance long enough for the tail-wind filter and the velocity command model to
 *  settle on a new target (the command model moves at most GUI_VEL_ACC_LIM). */
static void settle_guidance(void)
{
    unsigned n = (unsigned)(60.0 * (double)FCS_RATE_HZ);
    while (n-- > 0u) {
        fcs_proc_guidance(&L);
    }
}

/* @verifies LLR-FCS-GUI-240 LLR-FCS-GUI-005 LLR-FCS-GUI-016 HLR-FCS-242 */
static void t_trc_tail_wind_range(void)
{
    const double vmax = GUI_TRC_VX_MAX, dead = GUI_TRC_TAIL_DEAD, gain = GUI_TRC_TAIL_GAIN;
    /* the velocity target is read back from the command model: vx_cmd settles on the target */
    /* calm air, full forward cyclic: 18 m/s */
    airborne(10.0f, 10.0f);
    L.p0.guid_init = true;
    L.p0.cond.lon = 1.0f;
    settle_guidance();
    UT_NEAR(L.p0.tail_f, 0.0, 1e-3);
    UT_NEAR(L.p0.guid.vx_cmd, vmax, 0.05);
    /* 2 m/s of tail wind is inside the dead band: still 18 m/s */
    airborne(10.0f, 8.0f);
    L.p0.guid_init = true;
    L.p0.cond.lon = 1.0f;
    settle_guidance();
    UT_NEAR(L.p0.tail_f, 2.0, 1e-2);
    UT_NEAR(L.p0.guid.vx_cmd, vmax, 0.05);
    /* 4 m/s: gain x (4 - dead band) */
    airborne(10.0f, 6.0f);
    L.p0.guid_init = true;
    L.p0.cond.lon = 1.0f;
    settle_guidance();
    UT_NEAR(L.p0.guid.vx_cmd, vmax + gain * (4.0 - dead), 0.05);
    /* 20 m/s: the whole component, so full cyclic commands 18 m/s of airspeed */
    airborne(18.0f, -2.0f);
    L.p0.guid_init = true;
    L.p0.cond.lon = 1.0f;
    settle_guidance();
    UT_NEAR(L.p0.tail_f, 20.0, 1e-2);
    UT_NEAR(L.p0.guid.vx_cmd, vmax + 20.0, 0.05);
    /* half cyclic: half of it; aft cyclic: no extension */
    L.p0.cond.lon = 0.5f;
    settle_guidance();
    UT_NEAR(L.p0.guid.vx_cmd, 0.5 * (vmax + 20.0), 0.05);
    L.p0.cond.lon = -1.0f;
    settle_guidance();
    UT_NEAR(L.p0.guid.vx_cmd, -vmax, 0.05);
    /* limited to GUI_TRC_TAIL_MAX */
    airborne(50.0f, 0.0f);
    L.p0.guid_init = true;
    L.p0.cond.lon = 1.0f;
    settle_guidance();
    UT_NEAR(L.p0.guid.vx_cmd, vmax + (double)GUI_TRC_TAIL_MAX, 0.05);
    /* head wind: nothing; no usable air data: nothing */
    airborne(0.0f, 20.0f);
    L.p0.guid_init = true;
    L.p0.cond.lon = 1.0f;
    settle_guidance();
    UT_NEAR(L.p0.guid.vx_cmd, vmax, 0.05);
    airborne(18.0f, -2.0f);
    L.p0.guid_init = true;
    L.p0.v.ok[SG_AIR] = false;
    L.p0.cond.lon = 1.0f;
    settle_guidance();
    UT_NEAR(L.p0.tail_f, 0.0, 1e-3);
    UT_NEAR(L.p0.guid.vx_cmd, vmax, 0.05);
    airborne(18.0f, -2.0f);
    L.p0.guid_init = true;
    L.p0.nav.ias_unrel = true;
    L.p0.cond.lon = 1.0f;
    settle_guidance();
    UT_NEAR(L.p0.guid.vx_cmd, vmax, 0.05);
}

/* @verifies LLR-FCS-GUI-010 HLR-FCS-242 HLR-FCS-035 */
static void t_turn_coordination_speed(void)
{
    const double bank = 0.2;
    double a_lat = (double)FCS_G * sin(bank);
    /* 30 m/s of airspeed, 10 m/s over the ground (20 m/s head wind): the turn rate of the air
       mass, g sin(bank) / TAS, not three times as much */
    airborne(10.0f, 30.0f);
    L.p0.fwd_mode = true;
    L.p0.guid_fwd_prev = true;
    L.p0.guid_init = true;
    L.p0.nav.phi = (float)bank;
    L.p0.nav.vel_ok = false; /* no track term in this check */
    fcs_proc_guidance(&L);
    UT_EQ(L.p0.guid.yaw_mode, YAW_COORD);
    UT_NEAR(L.p0.guid.r_cmd, a_lat / 30.0, 1e-4);
    /* air data invalid, or the airspeed unreliable: the ground speed along the heading */
    L.p0.nav.tas_ok = false;
    L.p0.nav.vx = 25.0f;
    fcs_proc_guidance(&L);
    UT_NEAR(L.p0.guid.r_cmd, a_lat / 25.0, 1e-4);
    L.p0.nav.tas_ok = true;
    L.p0.nav.ias_unrel = true;
    fcs_proc_guidance(&L);
    UT_NEAR(L.p0.guid.r_cmd, a_lat / 25.0, 1e-4);
    /* never below GUI_V_COORD_MIN */
    L.p0.nav.ias_unrel = false;
    L.p0.nav.tas = 3.0f;
    fcs_proc_guidance(&L);
    UT_NEAR(L.p0.guid.r_cmd, a_lat / (double)GUI_V_COORD_MIN, 1e-4);
}

/** Shaker level of the vortex-ring condition alone (bank, pitch, rotor and speed in limits). */
static double vrs_level(void)
{
    fcs_cue_compute(&L.p0);
    return ((L.p0.cue.own.shaker_src & HAL_CUE_SRC_VRS) != 0u) ? (double)L.p0.cue.own.shaker : 0.0;
}

/* @verifies LLR-FCS-CUE-240 LLR-FCS-CUE-016 HLR-FCS-242 HLR-FCS-194 */
static void t_vrs_cue_airspeed(void)
{
    /* a fast descent over a spot in calm air: full vortex-ring risk */
    airborne(0.0f, 0.0f);
    L.p0.nav.hdot = -(float)CUE_VRS_SINK_FULL;
    UT_NEAR(vrs_level(), 1.0, 1e-5);
    /* the same descent over the spot in a 20 m/s wind: the wake is blown clear */
    airborne(0.0f, 20.0f);
    L.p0.nav.hdot = -(float)CUE_VRS_SINK_FULL;
    UT_NEAR(vrs_level(), 0.0, 1e-6);
    /* 20 m/s over the ground down wind in that wind is 0 m/s through the air. The pitot reads
       nothing below CUE_IAS_VALID; with the wind estimate held the risk is seen, where the
       ground speed alone (20 m/s) hid it */
    airborne(20.0f, 0.0f);
    L.p0.nav.hdot = -(float)CUE_VRS_SINK_FULL;
    L.p0.navf.wind_init = true;
    L.p0.nav.wind_n = 20.0f;
    UT_NEAR(vrs_level(), 1.0, 1e-5);
    /* half way down the speed ramp */
    L.p0.nav.wind_n = 20.0f - 0.5f * (CUE_VRS_SPD_CLEAR + CUE_VRS_SPD_FULL);
    UT_NEAR(vrs_level(), 0.5, 1e-4);
    /* without a wind estimate: the ground speed */
    L.p0.navf.wind_init = false;
    UT_NEAR(vrs_level(), 0.0, 1e-6);
}

/* @verifies LLR-FCS-CND-024 HLR-FCS-241 HLR-FCS-072 */
static void t_law_speed_fault_and_alert(void)
{
    static fcs_p2_t p2;
    msg_fcs_status_t s;
    const fcs_cas_def_t *tab = fcs_cas_table();
    unsigned j, active = 0;
    memset(&p2, 0, sizeof(p2));
    memset(&s, 0, sizeof(s));
    s.nav_faults = NF_LAW_GS;
    fcs_cond_cbit(&p2, &s, 1u);
    for (j = 0; j < p2.n_faults; j++) {
        if (p2.faults[j].active) {
            active++;
            UT_EQ(p2.faults[j].code, FLT_LAW_GND_SPEED);
            UT_EQ(p2.faults[j].detail, 0);
        }
    }
    UT_EQ(active, 1);
    s.nav_faults = 0u;
    fcs_cond_cbit(&p2, &s, 1u);
    for (j = 0; j < p2.n_faults; j++) {
        UT_ASSERT(!p2.faults[j].active);
    }
    UT_EQ(fcs_fault_severity(FLT_LAW_GND_SPEED), AZOS_SEV_ADVISORY);
    UT_ASSERT(strcmp(tab[CAS_FCS_GND_SPEED].text, "FCS GND SPEED") == 0);
    UT_EQ(tab[CAS_FCS_GND_SPEED].level, CAS_ADVISORY);
}

void suite_safety(void);
void suite_safety(void)
{
    static const ut_case_t cases[] = {
        { "forward-flight mode on airspeed with the ground-speed floor", t_fwd_mode_airspeed },
        { "forward-flight mode without air data: wind-corrected or ground speed, reported", t_fwd_mode_fallback },
        { "low-speed law: forward speed range extended by the tail wind", t_trc_tail_wind_range },
        { "turn coordination on the true airspeed", t_turn_coordination_speed },
        { "vortex-ring cue on the horizontal airspeed", t_vrs_cue_airspeed },
        { "law selection without air data: fault code and crew alert", t_law_speed_fault_and_alert },
    };
    (void)ut_run("Flight safety", cases, UT_COUNT(cases));
}
