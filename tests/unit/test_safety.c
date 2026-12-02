/**
 * @file test_safety.c
 * @brief Unit tests of the flight-safety functions: forward-flight mode on airspeed and its
 *        fall-back (fcs_modes.c), the speeds of the turn coordination, the vortex-ring cue and
 *        the low-speed speed range (fcs_guidance.c, fcs_cue.c), their fault and crew alert; the
 *        sideslip estimate from the side-force balance and the wind (fcs_nav.c) and the
 *        coordinated-flight yaw and track laws (fcs_guidance.c); the heave law of the three
 *        lanes coming off the collective limit (apps/fcs/lanes).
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

/** Lateral specific force of a sideslip with the tail servo at mid-travel (level, no yaw rate). */
static float ay_of_beta(double beta, double tas, double cas)
{
    double ttr = (double)FNP_SLIP_TR_SHARE * (double)FNP_SLIP_TR_K * (double)FNP_SLIP_TR_PITCH0;
    return (float)((ttr - beta * slip_den(tas, cas, 1.0)) / (double)FNP_SLIP_MASS);
}

/* @verifies LLR-FCS-NAV-240 HLR-FCS-243 */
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
          (double)FNP_SLIP_MASS * 0.30;
    den = k * (double)FNP_SLIP_TR_KV * tas + 0.5 * (double)FCP_RHO0 * 40.0 * 40.0 * (double)FNP_SLIP_FIN_SA;
    UT_NEAR(n->beta_ay, bal / den, 2e-4);
    UT_ASSERT(n->beta_ok); /* full confidence at 40 m/s: valid before any wind estimate */
    UT_NEAR(n->beta, n->beta_ay, 1e-6);

    /* the trimmed cruise of the model (50 m/s, pedal 0.216, 0.38 m/s^2): about -2 deg, as flown */
    nav_flight(50.0f, 50.0f, 0.0f, 0.38f, 0.216f);
    nav_run(FCS_DT);
    UT_NEAR((double)n->beta_ay * R2D, -1.8, 0.3);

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
        { "sideslip from the balance of the side forces", t_slip_side_force_balance },
        { "wind estimate across the heading and the sideslip estimate", t_slip_wind_estimate },
        { "yaw law: sideslip feedback, ground track only without air data", t_yaw_sideslip_feedback },
        { "NAV holds the ground track on the bearing (crab angle)", t_nav_holds_track },
        { "heave law: the collective limit gives the proportional term back", t_heave_limit_gives_back },
    };
    (void)ut_run("Flight safety", cases, UT_COUNT(cases));
}
