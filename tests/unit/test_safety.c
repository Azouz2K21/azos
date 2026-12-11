/**
 * @file test_safety.c
 * @brief Unit tests of the flight-safety functions: forward-flight mode on airspeed and its
 *        fall-back (fcs_modes.c), the speeds of the turn coordination, the vortex-ring cue and
 *        the low-speed speed range (fcs_guidance.c, fcs_cue.c), their fault and crew alert; the
 *        sideslip estimate from the side-force balance and the wind (fcs_nav.c) and the
 *        coordinated-flight yaw and track laws (fcs_guidance.c); the heave law of the three
 *        lanes coming off the collective limit, their yaw loop off (apps/fcs/lanes); the tail
 *        rotor drive monitor, vote and response decisions (fcs_tail.c); the power loss of both
 *        engines (fcs_modes.c) and the autorotation entry and rotor speed collective
 *        (fcs_guidance.c).
 */
#include <string.h>

#include "fcs_claw_params.h"
#include "fcs_cue_params.h"
#include "fcs_fault_log.h"
#include "fcs_filter_params.h"
#include "fcs_geo.h"
#include "fcs_guid_params.h"
#include "fcs_internal.h"
#include "fcs_modes_params.h"
#include "fcs_nav_params.h"
#include "fcs_util.h"
#include "fcs_util_params.h"
#include "ut.h"

#define D2R (3.14159265358979323846 / 180.0)
#define R2D (180.0 / 3.14159265358979323846)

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

/* @verifies LLR-FCS-GUI-041 LLR-FCS-GUI-015 HLR-FCS-040 */
static void t_direct_law_no_collective_limit(void)
{
    /* overtorque and a drooping rotor: NORMAL law takes the collective down, DIRECT law does not */
    airborne(0.0f, 0.0f);
    L.p0.eng.tq_margin = -5.0f;
    L.p0.v.nr = 90.0f;
    fcs_proc_guidance(&L);
    UT_ASSERT(L.p0.guid.coll_max < 0.9f);
    airborne(0.0f, 0.0f);
    L.p0.law = LAW_DIRECT;
    L.p0.guid.law = LAW_DIRECT;
    L.p0.eng.tq_margin = -5.0f;
    L.p0.v.nr = 90.0f;
    fcs_proc_guidance(&L);
    UT_NEAR(L.p0.guid.coll_max, 1.0, 1e-6);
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

/* ---- Sideslip estimate and coordinated flight (HLR-FCS-243, 244) ------------------------------ */

/** A lateral specific force in steady flight: the bank whose weight component balances it (the
 *  accelerometers of an aircraft that does not accelerate read minus gravity). */
static void nav_ay(float ay)
{
    double phi = asin(-(double)ay / (double)FCS_G);
    L.p0.v.ahrs.phi = (float)phi;
    L.p0.v.imu.ay = ay;
    L.p0.v.imu.az = -(float)((double)FCS_G * cos(phi));
}

/** The satellite position of a navigation run, m north and east of where it began (the anchor
    starts at latitude and longitude 0). */
static double g_sat_n, g_sat_e;

/** Voted sensors of a steady flight heading north at a calibrated airspeed (sea level, ISA), a
 *  ground velocity, a lateral specific force and a tail servo position; every group valid. */
static void nav_flight(float cas, float vn, float ve, float ay, float tail)
{
    int i;
    memset(&L, 0, sizeof(L));
    for (i = 0; i < SG_COUNT; i++) {
        L.p0.v.ok[i] = true;
    }
    L.p0.v.nr = 100.0f;
    L.p0.v.air.ias = cas;
    nav_ay(ay);
    L.p0.v.gnss.vel_n = vn;
    L.p0.v.gnss.vel_e = ve;
    L.p0.v.act_pos[HAL_ACT_TAIL] = tail;
    fcs_nav_anchor(&L.p0); /* the metres of a position code at the navigation anchor */
    g_sat_n = 0.0;
    g_sat_e = 0.0;
}

/** Run the navigation for a time, the satellite position moving with its velocity. */
static void nav_run(double seconds)
{
    unsigned n = (unsigned)(seconds * (double)FCS_RATE_HZ);
    while (n-- > 0u) {
        /* the voted satellite position is given in metres from the navigation anchor, which
           follows the aircraft: the position from where the run began, less the anchor's */
        const fcs_navf_t *f = &L.p0.navf;
        g_sat_n += (double)L.p0.v.gnss.vel_n * (double)FCS_DT;
        g_sat_e += (double)L.p0.v.gnss.vel_e * (double)FCS_DT;
        L.p0.v.gnss_n = (float)(g_sat_n - (double)f->anchor.lat * (double)f->kn);
        L.p0.v.gnss_e = (float)(g_sat_e - (double)f->anchor.lon * (double)f->ke);
        fcs_proc_nav(&L);
    }
}

/** Side force per radian of sideslip at a true and calibrated airspeed, sea level, 100 % NR. */
static double slip_den(double tas, double cas, double sigma)
{
    return (double)FNP_SLIP_TR_SHARE * sigma * (double)FNP_SLIP_TR_KV * tas +
           0.5 * (double)FCP_RHO0 * cas * cas * (double)FNP_SLIP_FIN_SA;
}

/** Quadratic coefficient of the fuselage side force at a calibrated airspeed, N/rad^2. */
static double slip_cq(double cas)
{
    return 0.5 * (double)FCP_RHO0 * cas * cas * (double)FNP_SLIP_FUS_S;
}

/** Lateral specific force of a sideslip with the tail servo at mid-travel (level, no yaw rate):
 *  the tail rotor's side force less those of fin, tail rotor inflow and fuselage. */
static float ay_of_beta(double beta, double tas, double cas)
{
    double ttr = (double)FNP_SLIP_TR_SHARE * (double)FNP_SLIP_TR_K * (double)FNP_SLIP_TR_PITCH0;
    double camber = 0.5 * (double)FCP_RHO0 * cas * cas * (double)FNP_SLIP_FIN_SA * (double)FNP_SLIP_FIN_B0;
    double side = beta * slip_den(tas, cas, 1.0) + slip_cq(cas) * beta * fabs(beta) - camber;
    return (float)((ttr - side) / (double)FNP_SLIP_MASS);
}

/* @verifies LLR-FCS-NAV-240 LLR-FCS-NAV-242 HLR-FCS-243 HLR-FCS-234 */
static void t_slip_side_force_balance(void)
{
    const fcs_nav_t *n = &L.p0.nav;
    double sigma, nr, pitch, k, bal, den, tas;
    /* the first frame gives the balance unfiltered: every term of it against the formula */
    nav_flight(40.0f, 40.0f, 0.0f, 0.30f, 0.20f);
    L.p0.v.nr = 98.0f;
    L.p0.v.imu.r = 0.05f;
    L.p0.v.air.baro_alt = 1500.0f;
    nav_run(FCS_DT);
    UT_ASSERT(n->tas_ok && n->tas > 40.0f); /* thinner air: the true airspeed is above the calibrated */
    tas = (double)n->tas;
    sigma = (40.0 / tas) * (40.0 / tas);
    nr = 98.0 / (double)FNP_SLIP_NR_REF;
    pitch = (double)FNP_SLIP_TR_PITCH0 - (double)FNP_SLIP_TR_RANGE * 0.20;
    k = (double)FNP_SLIP_TR_SHARE * sigma * nr;
    bal = k * ((double)FNP_SLIP_TR_K * nr * pitch + (double)FNP_SLIP_TR_KV * 0.05 * (double)FNP_SLIP_TR_ARM) -
          (double)FNP_SLIP_MASS * 0.30 + 0.5 * (double)FCP_RHO0 * 40.0 * 40.0 * (double)FNP_SLIP_FIN_SA * (double)FNP_SLIP_FIN_B0;
    den = k * (double)FNP_SLIP_TR_KV * tas + 0.5 * (double)FCP_RHO0 * 40.0 * 40.0 * (double)FNP_SLIP_FIN_SA;
    {
        /* balance = den b + cq b |b|: the root with the sign of the balance */
        double cq = slip_cq(40.0);
        double b = (sqrt(den * den + 4.0 * cq * fabs(bal)) - den) / (2.0 * cq);
        UT_NEAR(n->beta_ay, (bal < 0.0) ? -b : b, 2e-4);
        UT_ASSERT(fabs((double)n->beta_ay) < fabs(bal / den)); /* the fuselage carries part of it */
    }
    UT_ASSERT(n->beta_ok); /* full confidence at 40 m/s: valid before any wind estimate */
    UT_NEAR(n->beta, n->beta_ay, 1e-6);

    /* the trimmed cruise of the model (50 m/s, pedal 0.31, 0.47 m/s^2): the fin carries most of the torque, -0.2 deg flown */
    nav_flight(50.0f, 50.0f, 0.0f, 0.47f, 0.31f);
    nav_run(FCS_DT);
    UT_NEAR((double)n->beta_ay * R2D, -0.2, 0.3);
    /* tail rotor drive failed: the fin and the fuselage alone carry the side force, the tail
       servo position does not count (12 deg of sideslip at 50 m/s: 0.61 m/s^2 to the right) */
    nav_flight(50.0f, 50.0f, 0.0f, 0.0f, 0.9f);
    L.p0.tail.fail = true;
    {
        double b = -12.0 * D2R;
        double q = 0.5 * (double)FCP_RHO0 * 50.0 * 50.0;
        double side = q * (double)FNP_SLIP_FIN_SA * (b - (double)FNP_SLIP_FIN_B0) + slip_cq(50.0) * b * fabs(b);
        nav_ay((float)(-side / (double)FNP_SLIP_MASS));
    }
    nav_run(FCS_DT);
    UT_NEAR((double)n->beta_ay * R2D, -12.0, 0.1);

    /* the lateral specific force of 5 deg of sideslip is read back as 5 deg; limited to the maximum */
    nav_flight(50.0f, 50.0f, 0.0f, ay_of_beta(5.0 * D2R, 50.0, 50.0), 0.0f);
    nav_run(FCS_DT);
    UT_NEAR((double)n->beta_ay * R2D, 5.0, 0.1);
    nav_flight(50.0f, 50.0f, 0.0f, ay_of_beta(40.0 * D2R, 50.0, 50.0), 0.0f);
    nav_run(FCS_DT);
    UT_NEAR(n->beta_ay, FNP_SLIP_MAX, 1e-5);
    /* the filter: a step of the specific force arrives with the time constant */
    nav_flight(50.0f, 50.0f, 0.0f, ay_of_beta(0.0, 50.0, 50.0), 0.0f);
    nav_run(FCS_DT);
    UT_NEAR(n->beta_ay, 0.0, 1e-4);
    nav_ay(ay_of_beta(5.0 * D2R, 50.0, 50.0));
    nav_run((double)FNP_SLIP_AY_TAU);
    UT_NEAR((double)n->beta_ay * R2D, 5.0 * (1.0 - exp(-1.0)), 0.15);

    /* confidence: none at 15 m/s, half at 20 m/s (not valid alone), full from 25 m/s */
    nav_flight((float)FNP_SLIP_V0, 15.0f, 0.0f, 0.0f, 0.0f);
    nav_run(FCS_DT);
    UT_NEAR(n->beta_ay, 0.0, 1e-9);
    UT_ASSERT(!n->beta_ok);
    nav_flight(20.0f, 20.0f, 0.0f, 0.0f, 0.0f);
    nav_run(FCS_DT);
    UT_ASSERT(n->beta_ay != 0.0f);
    UT_ASSERT(!n->beta_ok);
    /* not used: on the ground, without rotor speed, servo positions or attitude, or with the
       airspeed declared unreliable */
    nav_flight(50.0f, 50.0f, 0.0f, 0.0f, 0.0f);
    L.p0.v.wow = true;
    nav_run(FCS_DT);
    UT_ASSERT(!n->beta_ok && (n->beta_ay == 0.0f));
    nav_flight(50.0f, 50.0f, 0.0f, 0.0f, 0.0f);
    L.p0.v.ok[SG_NR] = false;
    nav_run(FCS_DT);
    UT_ASSERT(!n->beta_ok);
    nav_flight(50.0f, 50.0f, 0.0f, 0.0f, 0.0f);
    L.p0.v.ok[SG_LVDT] = false;
    nav_run(FCS_DT);
    UT_ASSERT(!n->beta_ok);
    nav_flight(50.0f, 50.0f, 0.0f, 0.0f, 0.0f);
    L.p0.v.ok[SG_AHRS] = false;
    nav_run(FCS_DT);
    UT_ASSERT(!n->beta_ok);
    nav_flight(50.0f, 50.0f, 0.0f, 0.0f, 0.0f);
    L.p0.navf.ias_unrel = true;
    nav_run(FCS_DT);
    UT_ASSERT(!n->beta_ok);
}

/* @verifies LLR-FCS-NAV-110 LLR-FCS-NAV-241 HLR-FCS-243 HLR-FCS-110 */
static void t_slip_wind_estimate(void)
{
    const fcs_nav_t *n = &L.p0.nav;
    const double drift = 8.75; /* m/s to the east at 50 m/s north: 9.9 deg of drift */
    double settle = (double)FNP_SETTLE / (double)FCS_RATE_HZ + 1.0;
    float we;
    /* heading north at 50 m/s through the air, drifting east; the side forces say: no sideslip */
    nav_flight(50.0f, 50.0f, (float)drift, ay_of_beta(0.0, 50.0, 50.0), 0.0f);
    nav_run(settle);
    UT_ASSERT(L.p0.navf.wind_init);
    /* first estimate: velocity minus the airspeed along the heading: the cross wind at once */
    UT_NEAR(n->wind_e, drift, 0.3);
    UT_NEAR(n->wind_n, 0.0, 0.3);
    UT_ASSERT(n->beta_ok);
    UT_NEAR((double)n->beta * R2D, 0.0, 0.3);

    /* the side forces now say 5 deg of sideslip (relative wind from the right): part of the
       drift is the aircraft's own; the cross wind follows with FNP_SLIP_TAU */
    nav_ay(ay_of_beta(5.0 * D2R, 50.0, 50.0));
    nav_run(8.0 * (double)FNP_SLIP_TAU);
    UT_NEAR((double)n->beta_ay * R2D, 5.0, 0.1);
    UT_NEAR((double)n->beta * R2D, 5.0, 0.2);
    UT_NEAR(n->wind_e, drift - 50.0 * sin(5.0 * D2R), 0.2);
    /* the along-heading wind follows the true airspeed (and the cosine of the sideslip) */
    UT_NEAR(n->wind_n, 50.0 - (double)n->tas * cos(5.0 * D2R), 0.3);

    /* a turn of the ground velocity (no wind change) is seen at once through the kinematics */
    L.p0.v.gnss.vel_e = (float)drift + 4.0f; /* 4.6 deg more drift */
    nav_run(2.0);
    UT_ASSERT((double)n->beta * R2D > 6.5);

    /* below 15 m/s of airspeed the cross wind is remembered and the sideslip is not valid */
    L.p0.v.gnss.vel_e = (float)drift;
    nav_run(8.0 * (double)FNP_SLIP_TAU);
    we = n->wind_e;
    L.p0.v.air.ias = 14.0f;
    L.p0.v.gnss.vel_n = 14.0f;
    nav_ay(3.0f); /* whatever the lateral specific force says now */
    nav_run(20.0);
    UT_NEAR(n->wind_e, we, 1e-3);
    UT_ASSERT(!n->beta_ok);
    UT_NEAR(n->beta, 0.0, 1e-9);
}

/* @verifies LLR-FCS-GUI-207 HLR-FCS-244 HLR-FCS-135 */
static void t_yaw_sideslip_feedback(void)
{
    /* wings level, no lateral force: the yaw-rate command is the sideslip term alone */
    airborne(50.0f, 50.0f);
    L.p0.fwd_mode = true;
    L.p0.guid_fwd_prev = true;
    L.p0.guid_init = true;
    L.p0.nav.vn = 50.0f;
    L.p0.nav.ve = 10.0f; /* ground track 11.3 deg right of the heading (a cross wind) */
    L.p0.nav.gs = 51.0f;
    L.p0.nav.beta_ok = true;
    L.p0.nav.beta = 0.05f;
    fcs_proc_guidance(&L);
    UT_NEAR(L.p0.guid.r_cmd, (double)GUI_K_BETA * 0.05, 1e-6); /* toward the relative wind, not the track */
    L.p0.nav.beta = -0.05f;
    fcs_proc_guidance(&L);
    UT_NEAR(L.p0.guid.r_cmd, -(double)GUI_K_BETA * 0.05, 1e-6);
    L.p0.nav.beta = 0.0f; /* coordinated with a crab angle: nothing to do */
    fcs_proc_guidance(&L);
    UT_NEAR(L.p0.guid.r_cmd, 0.0, 1e-6);
    L.p0.nav.beta = 1.0f;
    fcs_proc_guidance(&L);
    UT_NEAR(L.p0.guid.r_cmd, GUI_R_BETA, 1e-6); /* limited */
    /* no estimate, air data usable (wind not yet estimated): no ground-track term either */
    L.p0.nav.beta_ok = false;
    L.p0.nav.beta = 0.0f;
    fcs_proc_guidance(&L);
    UT_NEAR(L.p0.guid.r_cmd, 0.0, 1e-6);
    /* without usable air data: the ground track, as before */
    L.p0.nav.tas_ok = false;
    fcs_proc_guidance(&L);
    UT_NEAR(L.p0.guid.r_cmd, (double)GUI_K_BETA * atan2(10.0, 50.0), 1e-5);
    L.p0.nav.tas_ok = true;
    L.p0.nav.ias_unrel = true;
    fcs_proc_guidance(&L);
    UT_NEAR(L.p0.guid.r_cmd, (double)GUI_K_BETA * atan2(10.0, 50.0), 1e-5);
}

/* @verifies LLR-FCS-GUI-009 HLR-FCS-244 HLR-FCS-037 */
static void t_nav_holds_track(void)
{
    /* NAV to a waypoint due north, heading north, drifting 11.3 deg to the east in a cross wind */
    airborne(50.0f, 50.0f);
    L.p0.fwd_mode = true;
    L.p0.guid_fwd_prev = true;
    L.p0.guid_init = true;
    L.p0.ap = AP_NAV;
    L.p0.v.wp = fcs_geo_offset(L.p0.nav.pos, 5000.0f, 0.0f); /* the selected waypoint is a WGS-84 position */
    L.p0.v.sel[SEL_SPD] = 50.0f;
    L.p0.nav.vn = 50.0f;
    L.p0.nav.ve = 10.0f;
    L.p0.nav.gs = 51.0f;
    fcs_proc_guidance(&L);
    /* heading reference: the bearing (0) less the drift: 348.7 deg, the crab into the wind */
    UT_NEAR(fcs_wrap_pi(L.p0.psi_ref), -atan2(10.0, 50.0), 1e-5);
    UT_ASSERT(L.p0.hdg_hold);
    UT_ASSERT(L.p0.guid.phi_cmd < 0.0f); /* turn left, onto the track */
    /* once crabbed (heading 348.7, track north) the reference is the present heading */
    L.p0.nav.psi = (float)fcs_wrap_2pi(-(float)atan2(10.0, 50.0));
    L.p0.nav.vn = 51.0f;
    L.p0.nav.ve = 0.0f;
    fcs_proc_guidance(&L);
    UT_NEAR(fcs_wrap_pi(L.p0.psi_ref - L.p0.nav.psi), 0.0, 1e-5);
    /* too slow over the ground for a track, or velocity invalid: the bearing itself */
    L.p0.nav.gs = (float)GUI_BETA_V_MIN - 1.0f;
    fcs_proc_guidance(&L);
    UT_NEAR(fcs_wrap_pi(L.p0.psi_ref), 0.0, 1e-6);
}

/* ---- Heave law at the collective limit (HLR-FCS-246) ------------------------------------------- */

static uint64_t g_claw_state[3][FCS_CLAW_STATE_BYTES / 8u];
static const fcs_claw_ops_t *const k_lanes[3] = { &fcs_claw_a, &fcs_claw_b, &fcs_claw_c };

/** Control-law input of a flight in NORMAL law with the vertical-speed law. */
static void heave_input(fcs_claw_in_t *in, float hdot_cmd, float hdot, float coll_max)
{
    memset(in, 0, sizeof(*in));
    in->law = LAW_NORMAL;
    in->heave_mode = HV_VSPEED;
    in->rates_ok = true;
    in->nr = 100.0f;
    in->lever = 0.5f;
    in->hdot_cmd = hdot_cmd;
    in->hdot = hdot;
    in->coll_max = coll_max;
}

/* @verifies LLR-FCS-CLA-240 LLR-FCS-CLB-240 LLR-FCS-CLC-240 LLR-FCS-CLA-004 HLR-FCS-246 HLR-FCS-200 HLR-FCS-047 */
static void t_heave_limit_gives_back(void)
{
    const float integ[4] = { 0.0f, 0.0f, 0.0f, 0.65f };
    const double lim = 0.74;                              /* collective limit of a power-limited climb */
    const double kp = (double)CLAW_KH * (double)CLAW_HV_ERR_MAX; /* the proportional term at its limit: 0.24 */
    fcs_claw_in_t in;
    fcs_claw_out_t out;
    double first[3];
    unsigned i, k;
    for (i = 0; i < 3u; i++) {
        /* a climb the limit does not allow: asking 7.5 m/s, getting 3 m/s, for 8 s */
        k_lanes[i]->init(g_claw_state[i]);
        k_lanes[i]->equalize(g_claw_state[i], integ);
        for (k = 0; k < FCS_FRAMES(8000u); k++) {
            heave_input(&in, 7.5f, 3.0f, (float)lim);
            k_lanes[i]->step(g_claw_state[i], &in, &out);
        }
        UT_NEAR(out.axis[AXIS_COLL], lim, 1e-3);
        /* back-calculation: the integrator sits below the limit by the proportional term */
        UT_NEAR(out.integ[INT_HEAVE], lim - kp, 3e-3);

        /* the lever goes back to the detent in one frame (asking 0, still climbing at 3 m/s): the
           collective comes off the limit by the new proportional term only (0.74 - 0.18), not
           from the lowered integrator (0.50 - 0.18 = 0.32, 0.33 below the hover collective) */
        heave_input(&in, 0.0f, 3.0f, (float)lim);
        k_lanes[i]->step(g_claw_state[i], &in, &out);
        first[i] = (double)out.axis[AXIS_COLL];
        UT_NEAR(out.axis[AXIS_COLL], lim - (double)CLAW_KH * 3.0, 4e-3);
        UT_NEAR(out.integ[INT_HEAVE], lim, 4e-3); /* the integrator is back at the limit */
        /* and nothing more is given on the next frames: the law is the plain PI again */
        heave_input(&in, 0.0f, 3.0f, 1.0f);
        k_lanes[i]->step(g_claw_state[i], &in, &out);
        UT_NEAR(out.axis[AXIS_COLL], first[i], 2e-3);

        /* the same climb, the lever coming back through the filter over ten frames: the collective
           stays at the limit while the proportional term falls to 0, then follows it down */
        k_lanes[i]->init(g_claw_state[i]);
        k_lanes[i]->equalize(g_claw_state[i], integ);
        for (k = 0; k < FCS_FRAMES(8000u); k++) {
            heave_input(&in, 7.5f, 3.0f, (float)lim);
            k_lanes[i]->step(g_claw_state[i], &in, &out);
        }
        for (k = 1; k <= 10u; k++) {
            float cmd = 7.5f * (1.0f - ((float)k / 10.0f));
            heave_input(&in, cmd, 3.0f, (float)lim + 0.004f); /* the limit follows the collective */
            k_lanes[i]->step(g_claw_state[i], &in, &out);
            if (cmd >= 3.0f) {
                UT_NEAR(out.axis[AXIS_COLL], lim, 3e-3);
            }
        }
        UT_NEAR(out.axis[AXIS_COLL], lim - (double)CLAW_KH * 3.0, 6e-3);
        UT_NEAR(out.integ[INT_HEAVE], lim, 6e-3);

        /* the limit lets go while the climb is still asked: no step up (the integrator keeps
           what the limit took, as before) */
        k_lanes[i]->init(g_claw_state[i]);
        k_lanes[i]->equalize(g_claw_state[i], integ);
        for (k = 0; k < FCS_FRAMES(8000u); k++) {
            heave_input(&in, 7.5f, 3.0f, (float)lim);
            k_lanes[i]->step(g_claw_state[i], &in, &out);
        }
        heave_input(&in, 7.5f, 3.0f, 1.0f);
        k_lanes[i]->step(g_claw_state[i], &in, &out);
        UT_NEAR(out.axis[AXIS_COLL], lim, 3e-3);
        UT_NEAR(out.integ[INT_HEAVE], lim - kp, 4e-3);

        /* another heave mode forgets what was lent: back in the vertical-speed law with no
           error the collective is the integrator */
        k_lanes[i]->init(g_claw_state[i]);
        k_lanes[i]->equalize(g_claw_state[i], integ);
        for (k = 0; k < FCS_FRAMES(2000u); k++) {
            heave_input(&in, 7.5f, 3.0f, (float)lim);
            k_lanes[i]->step(g_claw_state[i], &in, &out);
        }
        heave_input(&in, 0.0f, 0.0f, 1.0f);
        in.heave_mode = HV_DIRECT;
        k_lanes[i]->step(g_claw_state[i], &in, &out);
        UT_NEAR(out.axis[AXIS_COLL], 0.5, 1e-3); /* the lever */
        heave_input(&in, 0.0f, 0.0f, 1.0f);
        k_lanes[i]->step(g_claw_state[i], &in, &out);
        UT_NEAR(out.axis[AXIS_COLL], 0.5, 2e-3);
        UT_NEAR(out.integ[INT_HEAVE], 0.5, 2e-3);
    }
    /* the three implementations agree (HLR-FCS-047) */
    UT_NEAR(first[1], first[0], 0.02);
    UT_NEAR(first[2], first[0], 0.02);
}

/* ---- Tail rotor drive failure (HLR-FCS-230 to 235) ---------------------------------------------- */

/** One frame of the tail rotor monitor of lane A, the other lanes' command messages fresh with
 *  the given flags (0xFF: that lane's message is not fresh). */
static void tail_frame(uint8_t flags_b, uint8_t flags_c)
{
    L.lane = 0u;
    L.p0.cmd_fresh[1] = (flags_b != 0xFFu);
    L.p0.cmd_fresh[2] = (flags_c != 0xFFu);
    L.p0.rx_cmd[1].tail = (flags_b != 0xFFu) ? flags_b : 0u;
    L.p0.rx_cmd[2].tail = (flags_c != 0xFFu) ? flags_c : 0u;
    fcs_tail_step(&L);
}

/** A lane in cruise with the tail servo trimmed and the tail gearbox speed monitored. */
static void tail_cruise(void)
{
    unsigned k;
    airborne(50.0f, 50.0f);
    L.p0.fwd_mode = true;
    L.p0.eng.tr_spd_ok = true;
    L.p0.v.act_pos[HAL_ACT_TAIL] = 0.2f;
    for (k = 0; k < 10u; k++) {
        tail_frame(0u, 0u);
    }
    UT_EQ(L.p0.tail.flags, 0);
    UT_NEAR(L.p0.tail.ped_ref, 0.2, 1e-6);
}

/** The drive failure as lane A's sensors see it: speed low, nose yawing right against the servo. */
static void tail_failure_inputs(void)
{
    L.p0.eng.tr_spd_low = true;
    L.p0.nav.r = (float)(TRF_YAW_ERR + 0.02);
    L.p0.v.act_pos[HAL_ACT_TAIL] = 0.2f - (float)TRF_PED_DELTA - 0.02f;
}

/* @verifies LLR-FCS-TRF-001 LLR-FCS-TRF-002 LLR-FCS-TRF-003 LLR-FCS-TRF-004 HLR-FCS-230 */
static void t_tail_evidence(void)
{
    unsigned k;
    /* both kinds of evidence: detected after the persistence of the yaw evidence */
    tail_cruise();
    tail_failure_inputs();
    for (k = 1; k < TRF_YAW_FRAMES; k++) {
        tail_frame(0u, 0u);
        UT_EQ(L.p0.tail.flags & (TLB_EV_YAW | TLB_DET), 0);
        UT_ASSERT((L.p0.tail.flags & TLB_EV_SPD) != 0u);
    }
    tail_frame(0u, 0u);
    UT_EQ(L.p0.tail.flags & (TLB_EV_SPD | TLB_EV_YAW | TLB_DET), TLB_EV_SPD | TLB_EV_YAW | TLB_DET);
    UT_NEAR(L.p0.tail.ped_ref, 0.2, 1e-6); /* the reference is held while the yaw is disturbed */
    UT_ASSERT(!L.p0.tail.fail);            /* one lane alone does not latch with the others on the link */

    /* a gust: the same yaw against the servo, the tail gearbox turning: evidence, no detection */
    tail_cruise();
    tail_failure_inputs();
    L.p0.eng.tr_spd_low = false;
    for (k = 0; k < 4u * TRF_STRONG_FRAMES; k++) {
        tail_frame(0u, 0u);
    }
    UT_EQ(L.p0.tail.flags, TLB_EV_YAW);
    /* the speed low and no yaw disturbance: not a detection; flagged as unconfirmed after 3 s */
    tail_cruise();
    L.p0.eng.tr_spd_low = true;
    for (k = 1; k < TRF_ONLY_FRAMES; k++) {
        tail_frame(0u, 0u);
        UT_EQ(L.p0.tail.flags, TLB_EV_SPD);
    }
    tail_frame(0u, 0u);
    UT_EQ(L.p0.tail.flags, TLB_EV_SPD | TLB_SPD_ONLY);
    /* a pedal step to the left by the pilot: the yaw follows the command, no evidence */
    tail_cruise();
    L.p0.guid.r_cmd = -0.3f;
    L.p0.nav.r = -0.25f;
    L.p0.v.act_pos[HAL_ACT_TAIL] = -0.3f;
    for (k = 0; k < 4u * TRF_STRONG_FRAMES; k++) {
        tail_frame(0u, 0u);
    }
    UT_EQ(L.p0.tail.flags, 0);
    /* speed not monitored: the strong yaw condition for 400 ms */
    tail_cruise();
    L.p0.eng.tr_spd_ok = false;
    tail_failure_inputs();
    for (k = 0; k < 4u * TRF_STRONG_FRAMES; k++) {
        tail_frame(0u, 0u);
    }
    UT_EQ(L.p0.tail.flags & TLB_DET, 0); /* the ordinary condition is not enough */
    L.p0.nav.r = (float)(TRF_YAW_ERR_STRONG + 0.02);
    L.p0.v.act_pos[HAL_ACT_TAIL] = -0.95f; /* at the stop */
    for (k = 1; k < TRF_STRONG_FRAMES; k++) {
        tail_frame(0u, 0u);
        UT_EQ(L.p0.tail.flags & TLB_DET, 0);
    }
    tail_frame(0u, 0u);
    UT_ASSERT((L.p0.tail.flags & TLB_DET) != 0u);
    /* on the ground, or in DIRECT law: no yaw evidence */
    tail_cruise();
    tail_failure_inputs();
    L.p0.v.wow = true;
    for (k = 0; k < 2u * TRF_YAW_FRAMES; k++) {
        tail_frame(0u, 0u);
    }
    UT_EQ(L.p0.tail.flags & (TLB_EV_YAW | TLB_DET), 0);
}

/* @verifies LLR-FCS-TRF-005 LLR-FCS-TRF-006 LLR-FCS-TRF-007 LLR-FCS-TRF-008 LLR-FCS-TRF-009
 *           LLR-FCS-TRF-010 HLR-FCS-231 HLR-FCS-234 HLR-FCS-235 HLR-FCS-236 */
static void t_tail_vote_and_response(void)
{
    unsigned k;
    float spd;
    /* this lane and one other detect: latched; in the band: under power, hover modes off */
    tail_cruise();
    L.p0.ap = (uint16_t)(AP_ALT | AP_HDG | AP_HOVER);
    tail_failure_inputs();
    for (k = 0; k < TRF_YAW_FRAMES; k++) {
        tail_frame(0u, 0u);
    }
    UT_ASSERT(!L.p0.tail.fail);
    tail_frame(TLB_DET, 0u);
    UT_ASSERT(L.p0.tail.fail && !L.p0.tail.idle);
    UT_EQ(L.p0.ap, AP_ALT | AP_HDG);          /* HOVER dropped, AP DISCONNECT shown */
    UT_ASSERT(L.p0.ap_disc_timer > 0u);
    UT_ASSERT((L.p0.tail.flags & (TLB_FAIL | TLB_NO_HOVER)) == (TLB_FAIL | TLB_NO_HOVER));
    UT_EQ(L.p0.tail.flags & TLB_IDLE, 0);
    UT_ASSERT(L.p0.tail.trk_hold);            /* the track of the moment is held */
    UT_NEAR(L.p0.tail.trk_ref, 0.0, 1e-6);
    /* the speed reference is kept inside the band (air speed; no wind here) */
    spd = 40.0f;
    UT_ASSERT(fcs_tail_band_speed(&L.p0, &spd));
    UT_NEAR(spd, TRF_V_LO, 1e-6);
    spd = 80.0f;
    UT_ASSERT(fcs_tail_band_speed(&L.p0, &spd));
    UT_NEAR(spd, TRF_V_HI, 1e-6);
    /* the latch stays when the evidence goes; an FCC reset clears it only then */
    L.p0.nav.r = 0.0f;
    L.p0.v.buttons = HAL_BTN_FCC_RESET;
    tail_frame(0u, 0u);                       /* the tail gearbox still turns slower than the rotor */
    UT_ASSERT(L.p0.tail.fail);
    L.p0.eng.tr_spd_low = false;
    tail_frame(TLB_DET, 0u);                  /* another lane still detects */
    UT_ASSERT(L.p0.tail.fail);
    tail_frame(0u, 0u);
    UT_ASSERT(!L.p0.tail.fail);
    L.p0.v.buttons = 0u;
    spd = 40.0f;
    UT_ASSERT(!fcs_tail_band_speed(&L.p0, &spd));

    /* two other lanes detect, this one does not: latched; two others latched: adopted */
    tail_cruise();
    tail_frame(TLB_DET, TLB_DET);
    UT_ASSERT(L.p0.tail.fail);
    tail_cruise();
    tail_frame(TLB_FAIL, TLB_FAIL);
    UT_ASSERT(L.p0.tail.fail);
    tail_cruise();
    tail_frame(TLB_FAIL, TLB_DET);
    UT_ASSERT(!L.p0.tail.fail);               /* one latch and one detection are not two of either */
    /* alone on the link: this lane's own detection latches */
    tail_cruise();
    tail_failure_inputs();
    for (k = 0; k < TRF_YAW_FRAMES; k++) {
        tail_frame(0xFFu, 0xFFu);
    }
    UT_ASSERT(L.p0.tail.fail);

    /* below the speed of the fin, or in the low-speed law: engines to idle at once */
    tail_cruise();
    L.p0.nav.ias = (float)TRF_V_IDLE - 1.0f;
    L.p0.ap = (uint16_t)(AP_ALT | AP_HDG | AP_SPD);
    tail_frame(TLB_DET, TLB_DET);
    UT_ASSERT(L.p0.tail.fail && L.p0.tail.idle);
    UT_EQ(L.p0.ap, AP_HDG);                   /* ALT and SPD go with the idle command */
    UT_ASSERT((L.p0.tail.flags & TLB_IDLE) != 0u);
    tail_cruise();
    L.p0.fwd_mode = false;
    tail_frame(TLB_DET, TLB_DET);
    UT_ASSERT(L.p0.tail.idle && !L.p0.tail.trk_hold);
    /* under power: AUTO LAND, or less than the floor height, asks for the autorotative landing */
    tail_cruise();
    tail_frame(TLB_DET, TLB_DET);
    UT_ASSERT(L.p0.tail.fail && !L.p0.tail.idle);
    L.p0.v.buttons = HAL_BTN_AUTO_LAND;
    tail_frame(TLB_DET, TLB_DET);
    UT_ASSERT(L.p0.tail.land_req && L.p0.tail.idle);
    tail_cruise();
    tail_frame(TLB_DET, TLB_DET);
    L.p0.nav.agl = (float)TRF_AGL_FLOOR - 1.0f;
    tail_frame(TLB_DET, TLB_DET);
    UT_ASSERT(L.p0.tail.idle);
    /* a lane that restarted: the latch and the idle command of the two others are adopted */
    tail_cruise();
    tail_frame(TLB_FAIL | TLB_IDLE, TLB_FAIL | TLB_IDLE);
    UT_ASSERT(L.p0.tail.fail && L.p0.tail.idle);
    tail_cruise();
    tail_frame(TLB_FAIL | TLB_IDLE, TLB_FAIL);
    UT_ASSERT(L.p0.tail.fail && !L.p0.tail.idle);
    /* on a mission: at the glide distance from the landing point on the approach */
    tail_cruise();
    L.p0.ap = AP_FMS;
    L.p0.fms.phase = (uint8_t)FMS_APPROACH;
    L.p0.fms.tlm.dtg = 1000.0f;               /* 1000 m to go to the landing point */
    L.p0.nav.agl = 100.0f;
    L.p0.nav.gs = 50.0f;
    tail_frame(TLB_DET, TLB_DET);
    UT_ASSERT(L.p0.tail.fail && !L.p0.tail.idle); /* 0.75 x 50 x 100 / 9 + 100 = 517 m: not yet */
    L.p0.fms.tlm.flags = FMS_F_FIX;           /* that distance is to a fix, not to the landing point */
    L.p0.fms.tlm.dtg = 500.0f;
    tail_frame(TLB_DET, TLB_DET);
    UT_ASSERT(!L.p0.tail.idle);
    L.p0.fms.tlm.flags = 0u;
    tail_frame(TLB_DET, TLB_DET);
    UT_ASSERT(L.p0.tail.land_req && L.p0.tail.idle);
}

/* @verifies LLR-FCS-CLA-241 LLR-FCS-CLB-241 LLR-FCS-CLC-241 LLR-FCS-CLA-242 HLR-FCS-233 HLR-FCS-047 */
static void t_claw_yaw_off(void)
{
    const float integ[4] = { 0.0f, 0.0f, 0.3f, 0.5f };
    fcs_claw_in_t in;
    fcs_claw_out_t out;
    double first[3];
    unsigned i, k;
    for (i = 0; i < 3u; i++) {
        k_lanes[i]->init(g_claw_state[i]);
        k_lanes[i]->equalize(g_claw_state[i], integ);
        heave_input(&in, 0.0f, 0.0f, 1.0f);
        in.r_cmd = 0.2f; /* a yaw-rate error that would wind the integrator up */
        for (k = 0; k < 20u; k++) {
            k_lanes[i]->step(g_claw_state[i], &in, &out);
        }
        UT_ASSERT(out.axis[AXIS_PED] > 0.3f);
        /* the drive fails: integrator zero at once, the tail servo fades to mid-travel */
        in.yaw_off = true;
        k_lanes[i]->step(g_claw_state[i], &in, &out);
        first[i] = (double)out.axis[AXIS_PED];
        UT_NEAR(out.integ[INT_YAW], 0.0, 1e-6);
        UT_ASSERT(out.axis[AXIS_PED] > 0.3f); /* no step: the offset fades with 1 s */
        for (k = 0; k < FCS_FRAMES(5000u); k++) {
            k_lanes[i]->step(g_claw_state[i], &in, &out);
        }
        UT_NEAR(out.axis[AXIS_PED], 0.0, 0.01);
        UT_NEAR(out.servo[HAL_ACT_TAIL], 0.0, 0.01);
        UT_NEAR(out.integ[INT_YAW], 0.0, 1e-6);
        /* on the ground and in DIRECT law as well */
        in.on_ground = true;
        in.pedal = 0.5f;
        for (k = 0; k < FCS_FRAMES(5000u); k++) {
            k_lanes[i]->step(g_claw_state[i], &in, &out);
        }
        UT_NEAR(out.axis[AXIS_PED], 0.0, 0.01);
        /* autorotation with a working tail rotor: no collective-to-pedal feedforward */
        k_lanes[i]->init(g_claw_state[i]);
        heave_input(&in, 0.0f, 0.0f, 1.0f);
        in.heave_mode = HV_NR_GOV;
        in.coll_bias = 0.8f;
        k_lanes[i]->step(g_claw_state[i], &in, &out);
        UT_ASSERT(out.axis[AXIS_COLL] > 0.7f);
        UT_NEAR(out.axis[AXIS_PED], 0.0, 0.01); /* -0.6 x 0.3 with the feedforward */
    }
    UT_NEAR(first[1], first[0], 0.02);
    UT_NEAR(first[2], first[0], 0.02);
}

/* Without a height above ground (declared invalid) AUTO LAND is not engaged by its button and an
 * engaged one is dropped with the AP DISCONNECT annunciation, HOVER staying.
 * @verifies LLR-FCS-MOD-353 HLR-FCS-353 */
static void t_autoland_height_invalid(void)
{
    airborne(0.0f, 0.0f);
    L.p0.ap = (uint16_t)AP_HOVER;
    L.p0.nav.hgt_inv = true;
    L.p0.v.buttons = HAL_BTN_AUTO_LAND;
    (void)modes(0.0f, 0.0f);
    UT_EQ(L.p0.ap & (AP_AUTO_LAND | AP_HOVER), AP_HOVER);
    /* with a height: engaged */
    L.p0.nav.hgt_inv = false;
    (void)modes(0.0f, 0.0f);
    L.p0.v.buttons = 0u;
    UT_EQ(L.p0.ap & (AP_AUTO_LAND | AP_HOVER), AP_AUTO_LAND | AP_HOVER);
    UT_EQ(L.p0.ap_disc_timer, 0u);
    /* the height declared invalid in the descent: AUTO LAND dropped, HOVER kept, annunciated */
    L.p0.nav.hgt_inv = true;
    (void)modes(0.0f, 0.0f);
    UT_EQ(L.p0.ap & (AP_AUTO_LAND | AP_HOVER), AP_HOVER);
    UT_ASSERT(L.p0.ap_disc_timer + 1u >= MOD_AP_DISC_FRAMES);
}

/** Frames of the mode logic with both engine torques and the rotor speed moving at a rate. */
static void pl_run(float tq1, float tq2, float nr_rate, unsigned frames)
{
    while (frames-- > 0u) {
        L.p0.v.eng[0].torque = tq1;
        L.p0.v.eng[1].torque = tq2;
        L.p0.v.nr += nr_rate * FCS_DT;
        (void)modes(40.0f, 40.0f);
    }
}

/* Power loss of both engines seen from the torques and the rotor speed, ahead of the engine
 * states; not on one engine, the lever down or a flare; cleared by torque, the confirmation
 * timeout and the ground.
 * @verifies LLR-FCS-MOD-250 LLR-FCS-MOD-005 HLR-FCS-247 */
static void t_power_loss_detect(void)
{
    unsigned n;
    airborne(40.0f, 40.0f);
    pl_run(60.0f, 60.0f, 0.0f, 20u);
    UT_ASSERT(!L.p0.pl.lost);
    /* one engine out: the rotor droops, the other engine still delivers */
    pl_run(0.0f, 60.0f, -20.0f, 80u);
    UT_ASSERT(!L.p0.pl.lost);
    UT_ASSERT(L.p0.phase != PH_AUTOROTATION);
    /* the lever down: no torque, the rotor speed held */
    L.p0.v.nr = 100.0f;
    pl_run(5.0f, 5.0f, 0.0f, 200u);
    UT_ASSERT(!L.p0.pl.lost);
    /* no torque and the rotor speed below the governed band but sinking slowly (a flare ends) */
    L.p0.v.nr = 99.0f;
    L.p0.pl.nr_prev = 99.0f;
    L.p0.pl.nr_dot = 0.0f;
    pl_run(5.0f, 5.0f, -0.5f * MOD_PL_NRDOT, 200u);
    UT_ASSERT(!L.p0.pl.lost);
    /* both engines out at cruise: the rotor decays 20 %/s, declared within 0.1 s */
    L.p0.v.nr = 100.0f;
    pl_run(60.0f, 60.0f, 0.0f, 20u);
    for (n = 0u; (n < 40u) && !L.p0.pl.lost; n++) {
        pl_run(0.0f, 0.0f, -20.0f, 1u);
    }
    UT_ASSERT(L.p0.pl.lost);
    UT_ASSERT(n <= (unsigned)(0.1 * (double)FCS_RATE_HZ));
    UT_EQ(L.p0.phase, PH_AUTOROTATION);
    UT_ASSERT(L.p0.eng.state[0] == (uint8_t)ENG_FLY); /* ahead of the engine states */
    /* an engine delivers again before the engine states confirm: cleared */
    pl_run(MOD_PL_TQ_CLEAR + 5.0f, 0.0f, 0.0f, 1u);
    UT_ASSERT(!L.p0.pl.lost);
    /* declared again and never confirmed: cleared after the confirmation time */
    L.p0.v.nr = 100.0f;
    pl_run(60.0f, 60.0f, 0.0f, 20u);
    pl_run(0.0f, 0.0f, -20.0f, 40u);
    UT_ASSERT(L.p0.pl.lost);
    pl_run(0.0f, 0.0f, 0.0f, (unsigned)MOD_PL_CONFIRM_FRAMES - 30u);
    UT_ASSERT(L.p0.pl.lost);
    pl_run(0.0f, 0.0f, 0.0f, 40u);
    UT_ASSERT(!L.p0.pl.lost);
    /* confirmed by the engine states: kept until an engine delivers again */
    L.p0.v.nr = 100.0f;
    pl_run(60.0f, 60.0f, 0.0f, 20u);
    pl_run(0.0f, 0.0f, -20.0f, 40u);
    L.p0.eng.all_out = true;
    pl_run(0.0f, 0.0f, 0.0f, (unsigned)MOD_PL_CONFIRM_FRAMES + 10u);
    UT_ASSERT(L.p0.pl.lost);
    L.p0.eng.all_out = false;
    pl_run(0.0f, 0.0f, 0.0f, 1u);
    UT_ASSERT(!L.p0.pl.lost);
    /* on the ground: never */
    L.p0.v.wow = true;
    L.p0.v.nr = 100.0f;
    pl_run(0.0f, 0.0f, -20.0f, 40u);
    UT_ASSERT(!L.p0.pl.lost);
}

/** Collective the lanes are commanded, from the guidance bias of the NR_GOV heave mode. */
static float ar_coll(void)
{
    return L.p0.guid.coll_bias + L.p0.claw_out.integ[INT_HEAVE] + (CLAW_KNR * (L.p0.v.nr - CLAW_NR_REF));
}

/** Voted servo positions of a collective (no cyclic), as coll_now() decodes them. */
static void ar_servos(float coll)
{
    float z0 = ((coll * CLAW_COLL_SCALE) - 1.0f) * CLAW_MIX_COLL;
    L.p0.servo_voted[HAL_ACT_LEFT] = z0;
    L.p0.servo_voted[HAL_ACT_RIGHT] = z0;
}

/* Autorotation entry and rotor speed collective, in NORMAL and DEGRADED law; DIRECT law raw.
 * @verifies LLR-FCS-GUI-260 LLR-FCS-GUI-261 LLR-FCS-GUI-262 LLR-FCS-GUI-019 HLR-FCS-248 HLR-FCS-249 */
static void t_autorotation_entry_collective(void)
{
    static const fcs_law_t laws[] = { LAW_NORMAL, LAW_DEGRADED };
    unsigned k;
    for (k = 0u; k < 2u; k++) {
        unsigned n;
        float c0 = 0.6f;
        float c = c0;
        airborne(55.0f, 55.0f);
        L.p0.law = laws[k];
        L.p0.guid.law = laws[k];
        L.p0.fwd_mode = true;
        L.p0.nav.agl = 300.0f;
        L.p0.nav.theta = -0.1f;
        L.p0.phase = PH_AUTOROTATION;
        L.p0.v.nr = 92.0f;
        L.p0.pl.nr_dot = -15.0f;
        ar_servos(c0);
        fcs_proc_guidance(&L);
        UT_EQ(L.p0.guid.heave_mode, HV_NR_GOV);
        UT_ASSERT(L.p0.arl.entry);
        /* the collective falls at the entry rate, the servos following */
        for (n = 0u; n < 20u; n++) {
            float prev = ar_coll();
            ar_servos(prev);
            fcs_proc_guidance(&L);
            UT_NEAR(ar_coll(), prev - (GUI_AR_ENTRY_RATE * FCS_DT), 1e-4);
        }
        if (laws[k] == LAW_NORMAL) {
            /* aft cyclic: the nose held above the entry attitude */
            UT_ASSERT(L.p0.guid.theta_cmd > L.p0.nav.theta + 0.05f);
        }
        /* the predicted rotor speed back at the reference: the entry ends, the law governs */
        L.p0.v.nr = 99.0f;
        L.p0.pl.nr_dot = 3.0f;
        c = ar_coll();
        ar_servos(c);
        fcs_proc_guidance(&L);
        UT_ASSERT(!L.p0.arl.entry);
        /* rotor speed high: the collective rises; low: it falls */
        L.p0.v.nr = 104.0f;
        L.p0.pl.nr_dot = 0.0f;
        c = ar_coll();
        fcs_proc_guidance(&L);
        UT_ASSERT(ar_coll() > c + (GUI_AR_KP_NR * 3.0f));
        L.p0.v.nr = 96.0f;
        fcs_proc_guidance(&L);
        UT_ASSERT(ar_coll() < c - (GUI_AR_KP_NR * 3.0f));
    }
    /* engines idled by the computers: the rotor speed still at the reference, the entry waits for the droop */
    {
        unsigned m;
        for (m = 0u; m < 2u; m++) {
            airborne(55.0f, 55.0f);
            L.p0.fwd_mode = true;
            L.p0.nav.agl = 300.0f;
            L.p0.phase = PH_AUTOROTATION;
            L.p0.v.nr = 100.5f;
            L.p0.pl.nr_dot = 1.0f;
            ar_servos(0.6f);
            fcs_proc_guidance(&L);
            UT_ASSERT(L.p0.arl.entry && !L.p0.arl.droop);
            ar_servos(ar_coll());
            fcs_proc_guidance(&L);
            UT_ASSERT(L.p0.arl.entry); /* at the reference, not yet drooped */
            if (m == 0u) {
                L.p0.v.nr = 97.0f;
                L.p0.pl.nr_dot = -3.0f;
                ar_servos(ar_coll());
                fcs_proc_guidance(&L);
                UT_ASSERT(L.p0.arl.entry && L.p0.arl.droop);
                L.p0.v.nr = 99.5f;
                L.p0.pl.nr_dot = 1.0f; /* back at the reference */
            } else {
                L.p0.v.nr = 100.0f + GUI_AR_ENTRY_NR_OVER + 0.1f; /* power still coming: hand over */
                L.p0.pl.nr_dot = 0.0f;
            }
            ar_servos(ar_coll());
            fcs_proc_guidance(&L);
            UT_ASSERT(!L.p0.arl.entry);
        }
    }
    /* DIRECT law: the lever, no entry */
    airborne(55.0f, 55.0f);
    L.p0.law = LAW_DIRECT;
    L.p0.guid.law = LAW_DIRECT;
    L.p0.phase = PH_AUTOROTATION;
    L.p0.v.nr = 92.0f;
    fcs_proc_guidance(&L);
    UT_EQ(L.p0.guid.heave_mode, HV_DIRECT);
    UT_ASSERT(!L.p0.arl.gov);
}

void suite_safety(void);
void suite_safety(void)
{
    static const ut_case_t cases[] = {
        { "forward-flight mode on airspeed with the ground-speed floor", t_fwd_mode_airspeed },
        { "forward-flight mode without air data: wind-corrected or ground speed, reported", t_fwd_mode_fallback },
        { "low-speed law: forward speed range extended by the tail wind", t_trc_tail_wind_range },
        { "DIRECT law: no collective limit for torque or rotor droop", t_direct_law_no_collective_limit },
        { "turn coordination on the true airspeed", t_turn_coordination_speed },
        { "vortex-ring cue on the horizontal airspeed", t_vrs_cue_airspeed },
        { "law selection without air data: fault code and crew alert", t_law_speed_fault_and_alert },
        { "sideslip from the balance of the side forces", t_slip_side_force_balance },
        { "wind estimate across the heading and the sideslip estimate", t_slip_wind_estimate },
        { "yaw law: sideslip feedback, ground track only without air data", t_yaw_sideslip_feedback },
        { "NAV holds the ground track on the bearing (crab angle)", t_nav_holds_track },
        { "heave law: the collective limit gives the proportional term back", t_heave_limit_gives_back },
        { "tail rotor drive monitor: speed and yaw evidence, persistence, no evidence from gusts or pedal", t_tail_evidence },
        { "tail rotor drive failure: vote, latch, reset, speed band, idle and landing requests", t_tail_vote_and_response },
        { "control laws: yaw loop off, no pedal feedforward in autorotation", t_claw_yaw_off },
        { "AUTO LAND not available without a height above ground", t_autoland_height_invalid },
        { "power loss of both engines: early, not on one engine, the lever down or a flare", t_power_loss_detect },
        { "autorotation entry: collective down, aft cyclic, rotor speed governed; DIRECT raw", t_autorotation_entry_collective },
    };
    (void)ut_run("Flight safety", cases, UT_COUNT(cases));
}
