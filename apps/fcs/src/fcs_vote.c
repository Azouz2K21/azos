/**
 * @file fcs_vote.c
 * @brief Cross-lane voting and sensor monitoring.
 *
 * Every lane receives the same three sensor messages (its own and two over the CCDL) and runs
 * the same voting, so all healthy lanes hold identical voted values.
 */
#include <string.h>

#include "fcs_ccdl_params.h"
#include "fcs_cond.h"
#include "fcs_filter_params.h"
#include "fcs_geo.h"
#include "fcs_internal.h"
#include "fcs_util.h"
#include "fcs_util_params.h"
#include "fcs_vote_params.h"

/** Index of the pressure altitude in the air-data group. */
#define SG_AIR_ALT 1u

/* Positions of the values in each sensor group, in the order of the HAL structure fields
 * (group_get, group_put); the last name of each list is the group's number of values. The IMU,
 * inceptor and magnetometer groups use the conditioning indices CND_* (FCP_*_N values). */
enum { GV_AHRS_PHI, GV_AHRS_THETA, GV_AHRS_PSI, GV_AHRS_COUNT };
enum { GV_AIR_IAS, GV_AIR_ALT, GV_AIR_RATE, GV_AIR_COUNT };
enum { GV_RADALT_H, GV_RADALT_COUNT };
enum { GV_GNSS_PN, GV_GNSS_PE, GV_GNSS_ALT, GV_GNSS_VN, GV_GNSS_VE, GV_GNSS_VD, GV_GNSS_MVAR, GV_GNSS_COUNT };
enum { GV_NR, GV_NR_COUNT };
enum { GV_ENG_N1, GV_ENG_TOT, GV_ENG_TORQUE, GV_ENG_OIL, GV_ENG_COUNT };

/** Miscompare thresholds of the monitored values (fcs_vote_params.h). Discretes must match. */
static const azos_f32 k_in_thr[(azos_u8)IN_SEL_WPE + 1u] = {
    VOT_THR_HYD, VOT_THR_HYD, 0.0f /* IN_BUS: not voted (LLR-FCS-VOT-801) */, VOT_THR_SEL_HDG,
    VOT_THR_SEL_ALT, VOT_THR_SEL_SPD, VOT_THR_SEL_WP, VOT_THR_SEL_WP
};

/* The autopilot selections SEL_* are voted as the inputs IN_SEL_HDG .. IN_SEL_SPD, in the same
 * order, and every lane sends them over the CCDL as FCS_CCDL_SEL_N values. The selected waypoint
 * is a position (hal_geo_t), voted as the inputs IN_SEL_WPN and IN_SEL_WPE in metres from one of
 * the lanes' waypoints. */
AZOS_STATIC_ASSERT(((azos_u32)IN_SEL_SPD - (azos_u32)IN_SEL_HDG + 1u) == (azos_u32)SEL_COUNT,
                   vot_sel_inputs);
AZOS_STATIC_ASSERT(FCS_CCDL_SEL_N == (azos_u32)SEL_COUNT, vot_ccdl_sel_count);

/** Voting description of a sensor group. */
typedef struct {
    azos_u8 n;                  /**< Values in the group. */
    azos_s8 angle_index;         /**< Index of a 0..2 pi angle, or -1. */
    azos_f32 thr[VOT_GROUP_MAX];       /**< Miscompare threshold per value. */
} group_def_t;

/** Group definitions, indexed by fcs_sensor_group_t. */
static const group_def_t k_groups[SG_COUNT] = {
    { FCP_IMU_N, -1,
      { VOT_THR_RATE, VOT_THR_RATE, VOT_THR_RATE, VOT_THR_ACCEL, VOT_THR_ACCEL, VOT_THR_ACCEL } },
    { GV_AHRS_COUNT, GV_AHRS_PSI, { VOT_THR_ATT, VOT_THR_ATT, VOT_THR_HDG, 0.0f, 0.0f, 0.0f } },
    { GV_AIR_COUNT, -1, { VOT_THR_IAS, VOT_THR_BARO_ALT, VOT_THR_BARO_RATE, 0.0f, 0.0f, 0.0f } },
    { GV_RADALT_COUNT, -1, { VOT_THR_RADALT, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f } },
    { GV_GNSS_COUNT, -1,
      { VOT_THR_GNSS_POS, VOT_THR_GNSS_POS, VOT_THR_GNSS_POS, VOT_THR_GNSS_VEL, VOT_THR_GNSS_VEL,
        VOT_THR_GNSS_VEL, VOT_THR_GNSS_MVAR } },
    { FCP_INC_N, -1,
      { VOT_THR_INCEPT, VOT_THR_INCEPT, VOT_THR_INCEPT, VOT_THR_INCEPT, 0.0f, 0.0f } },
    { GV_NR_COUNT, -1, { VOT_THR_NR, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f } },
    /* engine 1, then engine 2 */
    { GV_ENG_COUNT, -1, { VOT_THR_N1, VOT_THR_TOT, VOT_THR_TORQUE, VOT_THR_OIL, 0.0f, 0.0f } },
    { GV_ENG_COUNT, -1, { VOT_THR_N1, VOT_THR_TOT, VOT_THR_TORQUE, VOT_THR_OIL, 0.0f, 0.0f } },
    { HAL_ACTS, -1, { VOT_THR_LVDT, VOT_THR_LVDT, VOT_THR_LVDT, VOT_THR_LVDT, 0.0f, 0.0f } },
    { FCP_MAG_N, -1, { FCP_MAG_THR, FCP_MAG_THR, FCP_MAG_THR, 0.0f, 0.0f, 0.0f } }
};

/**
 * @brief Vote one value from up to three lanes.
 *
 * @llr LLR-FCS-VOT-001 fcs_vote_value shall use the values whose use flag is set: the middle
 *      value of three, the mean of two, the single value of one, and 0 when none.
 * @llr LLR-FCS-VOT-002 For an angle, fcs_vote_value shall first express each used value
 *      within pi of the first used value and wrap the result to [0, 2 pi).
 * @llr LLR-FCS-VOT-003 fcs_vote_value shall give the number of values used when n_used is not
 *      NULL.
 * @llr LLR-FCS-VOT-430 The mean of two shall be half of one value plus half of the other, so that
 *      two finite values always give a finite vote (their sum can exceed the largest number).
 * @trace HLR-FCS-011, HLR-FCS-430
 */
azos_f32 fcs_vote_value(const azos_f32 v[HAL_LANES], const azos_bool use[HAL_LANES], azos_bool angle,
                     azos_u8 *n_used)
{
    azos_f32 x[HAL_LANES] = { 0.0f, 0.0f, 0.0f };
    azos_u8 n = 0u;
    azos_u8 i;
    azos_f32 out = 0.0f;

    for (i = 0u; i < HAL_LANES; i++) {
        if (use[i]) {
            x[n] = v[i];
            if (angle && (n > 0u)) {
                x[n] = x[0] + fcs_wrap_pi(v[i] - x[0]);
            }
            n++;
        }
    }
    if (n == VOT_MEDIAN_VALUES) {
        out = fcs_median3(x[0], x[1], x[VOT_MEDIAN_VALUES - 1u]);
    } else if (n == VOT_MEAN_VALUES) {
        out = (UTL_HALF * x[0]) + (UTL_HALF * x[1]);
    } else if (n == 1u) {
        out = x[0];
    } else {
        out = 0.0f;
    }
    if (angle && (n > 0u)) {
        out = fcs_wrap_2pi(out);
    }
    if (n_used != NULL) {
        *n_used = n;
    }
    return out;
}

/**
 * @brief Majority vote of a discrete.
 *
 * @llr LLR-FCS-VOT-004 fcs_vote_majority shall return true when more than half of the used
 *      values are true, and false when no value is used.
 * @trace HLR-FCS-013
 */
azos_bool fcs_vote_majority(const azos_bool v[HAL_LANES], const azos_bool use[HAL_LANES])
{
    azos_u8 n = 0u;
    azos_u8 t = 0u;
    azos_u8 i;
    for (i = 0u; i < HAL_LANES; i++) {
        if (use[i]) {
            n++;
            if (v[i]) {
                t++;
            }
        }
    }
    return (n > 0u) && (t > (azos_u8)(n - t)); /* more true than false */
}

/**
 * @brief Copy the values of one sensor group out of a lane message.
 *
 * @llr LLR-FCS-VOT-005 group_get shall copy the values of the group, in the order of the HAL
 *      structure fields, from the message; the GNSS position shall be given in metres north and
 *      east of the navigation anchor (the differences of the position codes times the metres of
 *      a code there), so that positions are voted and compared in metres.
 * @trace HLR-FCS-011, HLR-FCS-250, HLR-FCS-253
 */
static void group_get(const fcs_navf_t *f, const ccdl_sensor_msg_t *m, fcs_sensor_group_t g,
                      azos_f32 out[VOT_GROUP_MAX])
{
    switch (g) {
    case SG_IMU:
        out[CND_IMU_P] = m->imu.p; out[CND_IMU_Q] = m->imu.q; out[CND_IMU_R] = m->imu.r;
        out[CND_IMU_AX] = m->imu.ax; out[CND_IMU_AY] = m->imu.ay; out[CND_IMU_AZ] = m->imu.az;
        break;
    case SG_AHRS:
        out[GV_AHRS_PHI] = m->ahrs.phi;
        out[GV_AHRS_THETA] = m->ahrs.theta;
        out[GV_AHRS_PSI] = m->ahrs.psi;
        break;
    case SG_AIR:
        out[GV_AIR_IAS] = m->air.ias;
        out[GV_AIR_ALT] = m->air.baro_alt;
        out[GV_AIR_RATE] = m->air.baro_rate;
        break;
    case SG_RADALT:
        out[GV_RADALT_H] = m->radalt.height;
        break;
    case SG_GNSS:
        out[GV_GNSS_PN] = (azos_f32)fcs_geo_diff(m->gnss.pos.lat, f->anchor.lat) * f->kn;
        out[GV_GNSS_PE] = (azos_f32)fcs_geo_diff(m->gnss.pos.lon, f->anchor.lon) * f->ke;
        out[GV_GNSS_ALT] = m->gnss.alt;
        out[GV_GNSS_VN] = m->gnss.vel_n;
        out[GV_GNSS_VE] = m->gnss.vel_e;
        out[GV_GNSS_VD] = m->gnss.vel_d;
        out[GV_GNSS_MVAR] = m->gnss.mag_var;
        break;
    case SG_INCEPT:
        out[CND_INC_LON] = m->inc.lon; out[CND_INC_LAT] = m->inc.lat;
        out[CND_INC_COLL] = m->inc.coll; out[CND_INC_PED] = m->inc.ped;
        break;
    case SG_NR:
        out[GV_NR] = m->rotor.nr;
        break;
    case SG_ENG1:
    case SG_ENG2: {
        const hal_engine_sens_t *e = &m->eng[(g == SG_ENG1) ? 0u : 1u];
        out[GV_ENG_N1] = e->n1; out[GV_ENG_TOT] = e->tot; out[GV_ENG_TORQUE] = e->torque;
        out[GV_ENG_OIL] = e->oil_press;
        break;
    }
    case SG_MAG:
        out[CND_MAG_X] = m->mag.bx; out[CND_MAG_Y] = m->mag.by; out[CND_MAG_Z] = m->mag.bz;
        break;
    case SG_LVDT:
    default:
        out[HAL_ACT_FWD] = m->act_pos[HAL_ACT_FWD]; out[HAL_ACT_LEFT] = m->act_pos[HAL_ACT_LEFT];
        out[HAL_ACT_RIGHT] = m->act_pos[HAL_ACT_RIGHT];
        out[HAL_ACT_TAIL] = m->act_pos[HAL_ACT_TAIL];
        break;
    }
}

/**
 * @brief Store voted values of one sensor group.
 *
 * @llr LLR-FCS-VOT-006 group_put shall write the voted values of the group into the matching
 *      fields of the voted sensor set; the voted GNSS position shall be kept in metres north and
 *      east of the navigation anchor and as the position that many codes from the anchor.
 * @trace HLR-FCS-011, HLR-FCS-250
 */
static void group_put(const fcs_navf_t *f, fcs_voted_t *v, fcs_sensor_group_t g,
                      const azos_f32 in[VOT_GROUP_MAX])
{
    switch (g) {
    case SG_IMU:
        v->imu.p = in[CND_IMU_P]; v->imu.q = in[CND_IMU_Q]; v->imu.r = in[CND_IMU_R];
        v->imu.ax = in[CND_IMU_AX]; v->imu.ay = in[CND_IMU_AY]; v->imu.az = in[CND_IMU_AZ];
        break;
    case SG_AHRS:
        v->ahrs.phi = in[GV_AHRS_PHI];
        v->ahrs.theta = in[GV_AHRS_THETA];
        v->ahrs.psi = in[GV_AHRS_PSI];
        break;
    case SG_AIR:
        v->air.ias = in[GV_AIR_IAS];
        v->air.baro_alt = in[GV_AIR_ALT];
        v->air.baro_rate = in[GV_AIR_RATE];
        break;
    case SG_RADALT:
        v->radalt.height = in[GV_RADALT_H];
        break;
    case SG_GNSS:
        v->gnss_n = in[GV_GNSS_PN];
        v->gnss_e = in[GV_GNSS_PE];
        v->gnss.pos.lat = fcs_geo_code(f->anchor.lat, in[GV_GNSS_PN] / f->kn);
        v->gnss.pos.lon = fcs_geo_code(f->anchor.lon, in[GV_GNSS_PE] / f->ke);
        v->gnss.alt = in[GV_GNSS_ALT];
        v->gnss.vel_n = in[GV_GNSS_VN];
        v->gnss.vel_e = in[GV_GNSS_VE];
        v->gnss.vel_d = in[GV_GNSS_VD];
        v->gnss.mag_var = in[GV_GNSS_MVAR];
        break;
    case SG_INCEPT:
        v->inc.lon = in[CND_INC_LON]; v->inc.lat = in[CND_INC_LAT];
        v->inc.coll = in[CND_INC_COLL]; v->inc.ped = in[CND_INC_PED];
        break;
    case SG_NR:
        v->nr = in[GV_NR];
        break;
    case SG_ENG1:
    case SG_ENG2: {
        hal_engine_sens_t *e = &v->eng[(g == SG_ENG1) ? 0u : 1u];
        e->n1 = in[GV_ENG_N1]; e->tot = in[GV_ENG_TOT]; e->torque = in[GV_ENG_TORQUE];
        e->oil_press = in[GV_ENG_OIL];
        break;
    }
    case SG_MAG:
        v->mag.bx = in[CND_MAG_X]; v->mag.by = in[CND_MAG_Y]; v->mag.bz = in[CND_MAG_Z];
        break;
    case SG_LVDT:
    default:
        v->act_pos[HAL_ACT_FWD] = in[HAL_ACT_FWD]; v->act_pos[HAL_ACT_LEFT] = in[HAL_ACT_LEFT];
        v->act_pos[HAL_ACT_RIGHT] = in[HAL_ACT_RIGHT]; v->act_pos[HAL_ACT_TAIL] = in[HAL_ACT_TAIL];
        break;
    }
}

/**
 * @brief Miscompare threshold of one value of a sensor group.
 *
 * @llr LLR-FCS-VOT-101 The radar-altimeter miscompare threshold shall be the group threshold
 *      plus FCP_RADALT_THR_K times the voted height (the altimeter error grows with height).
 * @llr LLR-FCS-VOT-102 With the voted airspeed below FCP_AIR_LOWSPEED the airspeed and pressure
 *      vertical-speed values shall not be compared (rotor downwash on the pitot-static system);
 *      every other value shall use the group threshold.
 * @trace HLR-FCS-012, HLR-FCS-109
 */
static azos_bool value_compared(fcs_sensor_group_t g, azos_u8 e, const azos_f32 voted[VOT_GROUP_MAX],
                                azos_f32 *thr)
{
    azos_bool compared = true;
    *thr = k_groups[g].thr[e];
    if (g == SG_RADALT) {
        *thr += FCP_RADALT_THR_K * fcs_absf(voted[0]);
    } else if ((g == SG_AIR) && (e != SG_AIR_ALT) && (voted[0] < FCP_AIR_LOWSPEED)) {
        compared = false;
    } else {
        /* group threshold */
    }
    return compared;
}

/**
 * @brief Vote one sensor group and monitor each lane's sensor against the vote.
 *
 * @llr LLR-FCS-VOT-007 A lane's sensor shall take part in the vote of a group only when the
 *      lane's message is fresh, its valid bit for the group is set, the sensor is not latched
 *      failed, and all its values are finite.
 * @llr LLR-FCS-VOT-008 When three sensors take part, a sensor whose difference from the voted value
 *      exceeds the value's threshold (LLR-FCS-VOT-101, LLR-FCS-VOT-102) for any compared value in
 *      VOT_SENSOR_PERSIST (100 ms, 16) consecutive frames shall be latched failed; its counter
 *      shall reset on any agreeing frame.
 * @llr LLR-FCS-VOT-009 The group shall be valid when at least one sensor took part, and the
 *      number of sensors used shall be recorded.
 * @llr LLR-FCS-VOT-250 Before the GNSS group is voted the navigation anchor shall be given its
 *      first position when it has none (fcs_nav_anchor).
 * @llr LLR-FCS-VOT-431 When a lane's fresh message has the valid bit of a group set and one of
 *      the group's values is not finite, the valid bit shall be cleared in this lane's copy of
 *      the message, so that the sensor is reported invalid (LLR-FCS-OUT-101) like one that says
 *      so itself, and not left out of the vote without a word.
 * @trace HLR-FCS-011, HLR-FCS-012, HLR-FCS-250, HLR-FCS-432
 */
static void vote_group(fcs_p0_t *p0, fcs_sensor_group_t g)
{
    const group_def_t *d = &k_groups[g];
    azos_f32 vals[HAL_LANES][VOT_GROUP_MAX];
    azos_f32 voted[VOT_GROUP_MAX];
    azos_bool use[HAL_LANES];
    azos_u8 n = 0u;
    azos_u8 l;
    azos_u8 e;

    if (g == SG_GNSS) {
        fcs_nav_anchor(p0);
    }
    for (l = 0u; l < HAL_LANES; l++) {
        azos_bool ok = p0->sens_fresh[l] && ((p0->rx_sens[l].valid & (azos_u16)(1u << (azos_u8)g)) != 0u) &&
                  ((p0->sens_failed[g] & (azos_u8)(1u << l)) == 0u);
        (void)memset(vals[l], 0, sizeof(vals[l]));
        if (p0->sens_fresh[l]) {
            group_get(&p0->navf, &p0->rx_sens[l], g, vals[l]);
        }
        for (e = 0u; ok && (e < d->n); e++) {
            ok = fcs_finite(vals[l][e]);
        }
        for (e = 0u; p0->sens_fresh[l] && (e < d->n); e++) {
            if (!fcs_finite(vals[l][e])) {
                p0->rx_sens[l].valid = (azos_u16)(p0->rx_sens[l].valid & (azos_u16)~(azos_u16)(1u << (azos_u8)g));
            }
        }
        use[l] = ok;
    }

    for (e = 0u; e < d->n; e++) {
        azos_f32 col[HAL_LANES];
        for (l = 0u; l < HAL_LANES; l++) {
            col[l] = vals[l][e];
        }
        voted[e] = fcs_vote_value(col, use, ((azos_s8)e == d->angle_index), &n);
    }
    for (e = d->n; e < VOT_GROUP_MAX; e++) {
        voted[e] = 0.0f;
    }

    if (n == VOT_MONITOR_VALUES) {
        for (l = 0u; l < HAL_LANES; l++) {
            azos_bool bad = false;
            for (e = 0u; e < d->n; e++) {
                azos_f32 diff = vals[l][e] - voted[e];
                azos_f32 thr;
                if ((azos_s8)e == d->angle_index) {
                    diff = fcs_wrap_pi(diff);
                }
                if (value_compared(g, e, voted, &thr) && (fcs_absf(diff) > thr)) {
                    bad = true;
                }
            }
            if (bad) {
                if (p0->sens_miscount[g][l] < AZOS_U8_MAX) {
                    p0->sens_miscount[g][l]++;
                }
                if (p0->sens_miscount[g][l] >= VOT_SENSOR_PERSIST) {
                    p0->sens_failed[g] = (azos_u8)(p0->sens_failed[g] | (1u << l));
                }
            } else {
                p0->sens_miscount[g][l] = 0u;
            }
        }
    }

    if (n > 0u) {
        group_put(&p0->navf, &p0->v, g, voted);
    }
    p0->v.ok[g] = (n > 0u);
    p0->v.n_src[g] = n;
}

/**
 * @brief Count each lane's miscompare of a monitored input and latch it failed when it persists.
 *
 * @llr LLR-FCS-VOT-016 When three lanes take part in the vote of a monitored input, a lane whose
 *      input miscompares with the vote for VOT_SENSOR_PERSIST (100 ms) consecutive frames for a
 *      value, or VOT_DISCRETE_PERSIST (1 s) for a discrete or the button word, shall have that
 *      input latched failed, which excludes it from the vote; its counter shall reset on any
 *      agreeing frame.
 * @llr LLR-FCS-VOT-432 A lane whose fresh value of a monitored value input is not finite, and not
 *      latched failed yet, shall be counted as miscomparing in that frame whatever the number of
 *      lanes in the vote (a value that is not a number needs nothing to be compared with), and
 *      latched failed after the same VOT_SENSOR_PERSIST frames.
 * @trace HLR-FCS-012, HLR-FCS-013, HLR-FCS-432
 */
static void input_monitor(fcs_p0_t *p0, fcs_input_t item, const azos_bool use[HAL_LANES], azos_u8 n,
                          const azos_bool bad[HAL_LANES], const azos_bool nan[HAL_LANES])
{
    azos_u32 limit = ((azos_u8)item >= (azos_u8)IN_WOW) ? VOT_DISCRETE_PERSIST : VOT_SENSOR_PERSIST;
    azos_u8 l;
    for (l = 0u; l < HAL_LANES; l++) {
        if (nan[l] || ((n == VOT_MONITOR_VALUES) && use[l] && bad[l])) {
            if (p0->in_miscount[item][l] < AZOS_U8_MAX) {
                p0->in_miscount[item][l]++;
            }
            if (p0->in_miscount[item][l] >= limit) {
                p0->in_failed[item] = (azos_u8)(p0->in_failed[item] | (1u << l));
            }
        } else if (n == VOT_MONITOR_VALUES) {
            p0->in_miscount[item][l] = 0u;
        } else {
            /* fewer than three values: nothing tells which lane is wrong, the counts stay */
        }
    }
}

/**
 * @brief Lanes whose value of an input may take part in its vote.
 *
 * @llr LLR-FCS-VOT-015 A lane's input shall take part in its vote only when the lane's message
 *      is fresh, the input is not latched failed for that lane and, for a value, the value is
 *      finite.
 * @trace HLR-FCS-012, HLR-FCS-013
 */
static azos_u8 input_use(const fcs_p0_t *p0, fcs_input_t item, const azos_f32 v[HAL_LANES],
                         azos_bool use[HAL_LANES])
{
    azos_u8 l;
    azos_u8 n = 0u;
    for (l = 0u; l < HAL_LANES; l++) {
        use[l] = p0->sens_fresh[l] && ((p0->in_failed[item] & (azos_u8)(1u << l)) == 0u) &&
                 fcs_finite(v[l]);
        n = (azos_u8)(n + (use[l] ? 1u : 0u));
    }
    return n;
}

/**
 * @brief Vote and monitor one value input (hydraulics, bus voltage, a cockpit selection).
 *
 * @llr LLR-FCS-VOT-011 Hydraulic pressures and the cockpit selections (heading as an angle) shall
 *      be voted as values (LLR-FCS-VOT-001) from the lanes taking part, and a lane shall
 *      miscompare when its value differs from the vote by more than the input's threshold in
 *      k_in_thr.
 * @trace HLR-FCS-011, HLR-FCS-012
 */
static azos_f32 vote_value_input(fcs_p0_t *p0, fcs_input_t item, const azos_f32 v[HAL_LANES])
{
    azos_bool use[HAL_LANES];
    azos_bool bad[HAL_LANES];
    azos_bool nan[HAL_LANES];
    azos_bool angle = (item == IN_SEL_HDG);
    azos_u8 n = input_use(p0, item, v, use);
    azos_f32 out = fcs_vote_value(v, use, angle, NULL);
    azos_u8 l;
    for (l = 0u; l < HAL_LANES; l++) {
        azos_f32 d = v[l] - out;
        if (angle) {
            d = fcs_wrap_pi(d);
        }
        bad[l] = use[l] && (fcs_absf(d) > k_in_thr[item]);
        nan[l] = p0->sens_fresh[l] && ((p0->in_failed[item] & (azos_u8)(1u << l)) == 0u) && !fcs_finite(v[l]);
    }
    input_monitor(p0, item, use, n, bad, nan);
    return out;
}

/**
 * @brief Vote and monitor one discrete input (a switch or the button word).
 *
 * @llr LLR-FCS-VOT-012 Weight on wheels, the maintenance switch and the direct-law switch shall
 *      be majority-voted (LLR-FCS-VOT-004) from the lanes taking part; each engine switch shall
 *      take the middle position; each button shall be set when the majority of the lanes
 *      taking part report it. A lane shall miscompare when its discrete, or its button word,
 *      differs from the vote.
 * @trace HLR-FCS-013
 */
static azos_u32 vote_discrete_input(fcs_p0_t *p0, fcs_input_t item, const azos_u32 v[HAL_LANES])
{
    azos_f32 f[HAL_LANES];
    azos_bool use[HAL_LANES];
    azos_bool bad[HAL_LANES];
    azos_bool none[HAL_LANES];
    azos_bool b[HAL_LANES];
    azos_u32 out = 0u;
    azos_u8 n;
    azos_u8 l;
    azos_u8 i;
    for (l = 0u; l < HAL_LANES; l++) {
        f[l] = (azos_f32)v[l];
    }
    n = input_use(p0, item, f, use);
    if (item == IN_BUTTONS) {
        for (i = 0u; i < VOT_BUTTON_BITS; i++) {
            azos_u32 bit = (azos_u32)1u << i;
            for (l = 0u; l < HAL_LANES; l++) {
                b[l] = ((v[l] & bit) != 0u);
            }
            if (fcs_vote_majority(b, use)) {
                out |= bit;
            }
        }
    } else if ((item == IN_ENG_SW1) || (item == IN_ENG_SW2)) {
        out = (azos_u32)(fcs_vote_value(f, use, false, NULL) + VOT_ENG_SW_ROUND);
    } else {
        for (l = 0u; l < HAL_LANES; l++) {
            b[l] = (v[l] != 0u);
        }
        out = fcs_vote_majority(b, use) ? 1u : 0u;
    }
    for (l = 0u; l < HAL_LANES; l++) {
        bad[l] = use[l] && (v[l] != out);
        none[l] = false; /* a discrete is always a number */
    }
    input_monitor(p0, item, use, n, bad, none);
    return out;
}

/**
 * @brief Vote and monitor the selected waypoint.
 *
 * @llr LLR-FCS-VOT-251 The selected waypoint shall be voted as two value inputs (IN_SEL_WPN,
 *      IN_SEL_WPE, LLR-FCS-VOT-011): each lane's waypoint in metres north and east of the
 *      waypoint of the first lane whose message is fresh (lane A's without one), the differences
 *      of the position codes times the metres of a code there; the voted waypoint shall be that
 *      waypoint moved by the voted metres.
 * @trace HLR-FCS-011, HLR-FCS-012, HLR-FCS-250, HLR-FCS-253
 */
static void vote_waypoint(fcs_p0_t *p0)
{
    hal_geo_t ref = p0->rx_sens[0].wp;
    azos_bool have = false;
    azos_f32 kn;
    azos_f32 ke;
    azos_f32 col[HAL_LANES];
    azos_f32 vn;
    azos_f32 ve;
    azos_u8 l;
    for (l = 0u; l < HAL_LANES; l++) {
        if (p0->sens_fresh[l] && !have) {
            ref = p0->rx_sens[l].wp;
            have = true;
        }
    }
    fcs_geo_scale(ref.lat, &kn, &ke);
    for (l = 0u; l < HAL_LANES; l++) {
        col[l] = (azos_f32)fcs_geo_diff(p0->rx_sens[l].wp.lat, ref.lat) * kn;
    }
    vn = vote_value_input(p0, IN_SEL_WPN, col);
    for (l = 0u; l < HAL_LANES; l++) {
        col[l] = (azos_f32)fcs_geo_diff(p0->rx_sens[l].wp.lon, ref.lon) * ke;
    }
    ve = vote_value_input(p0, IN_SEL_WPE, col);
    p0->v.wp.lat = fcs_geo_code(ref.lat, vn / kn);
    p0->v.wp.lon = fcs_geo_code(ref.lon, ve / ke);
}

/**
 * @brief Debounce of a voted switch.
 *
 * @llr LLR-FCS-VOT-017 settle shall take the first voted value as it is; afterwards a value
 *      other than the one taken shall be taken once it has been voted in limit consecutive
 *      frames (a different new value starts the count again, the value taken stops it), and
 *      settle shall return the value taken.
 * @trace HLR-FCS-335
 */
static azos_u8 settle(fcs_settle_t *s, azos_u8 raw, azos_u32 limit)
{
    if (s->started == 0u) {
        s->started = 1u;
        s->out = raw;
        s->n = 0u;
    } else if (raw == s->out) {
        s->n = 0u;
    } else if ((raw != s->cand) || (s->n == 0u)) {
        s->n = 1u;
    } else if (s->n < AZOS_U8_MAX) {
        s->n++;
    } else {
        /* saturated */
    }
    s->cand = raw;
    if ((azos_u32)s->n >= limit) {
        s->out = raw;
        s->n = 0u;
    }
    return s->out;
}

/**
 * @brief Vote all sensor groups, discretes and cockpit selections.
 *
 * @llr LLR-FCS-VOT-010 fcs_vote_sensors shall vote every sensor group, then every monitored
 *      input (fcs_input_t) with LLR-FCS-VOT-011, LLR-FCS-VOT-012 and LLR-FCS-VOT-251; weight on
 *      wheels and the maintenance and direct-law switches shall be taken as 1 when non-zero.
 * @llr LLR-FCS-VOT-018 The voted weight on wheels shall be used through settle (LLR-FCS-VOT-017)
 *      with VOT_WOW_DEBOUNCE (50 ms), the maintenance and DIRECT LAW switches with
 *      VOT_SWITCH_DEBOUNCE (50 ms) and each engine switch with VOT_ENG_SW_DEBOUNCE (100 ms); the
 *      lanes' miscompare monitors use the votes before the debounce.
 * @llr LLR-FCS-VOT-801 The supply voltage shall not be voted or compared across lanes (each lane
 *      is fed from its own bus): the voted data shall carry this lane's own supply voltage, and
 *      the input IN_BUS shall never be latched failed.
 * @trace HLR-FCS-011, HLR-FCS-013, HLR-FCS-270, HLR-FCS-335
 */
void fcs_vote_sensors(fcs_p0_t *p0)
{
    azos_u8 g;
    azos_u8 l;
    azos_u8 i;
    azos_f32 col[HAL_LANES];
    azos_u32 d[HAL_LANES];

    for (g = 0u; g < (azos_u8)SG_COUNT; g++) {
        vote_group(p0, (fcs_sensor_group_t)g);
    }

    for (i = 0u; i < HAL_HYD; i++) {
        for (l = 0u; l < HAL_LANES; l++) {
            col[l] = p0->rx_sens[l].hyd[i];
        }
        p0->v.hyd[i] = vote_value_input(p0, (fcs_input_t)((azos_u8)IN_HYD1 + i), col);
    }
    p0->v.bus_volts = p0->own_sens.bus_volts;
    for (i = 0u; i < SEL_COUNT; i++) {
        for (l = 0u; l < HAL_LANES; l++) {
            col[l] = p0->rx_sens[l].sel[i];
        }
        p0->v.sel[i] = vote_value_input(p0, (fcs_input_t)((azos_u8)IN_SEL_HDG + i), col);
    }
    vote_waypoint(p0);

    for (l = 0u; l < HAL_LANES; l++) {
        d[l] = (p0->rx_sens[l].wow != 0u) ? 1u : 0u;
    }
    p0->v.wow = (settle(&p0->settle[SET_WOW], (azos_u8)vote_discrete_input(p0, IN_WOW, d),
                        VOT_WOW_DEBOUNCE) != 0u);
    for (l = 0u; l < HAL_LANES; l++) {
        d[l] = (p0->rx_sens[l].maint_sw != 0u) ? 1u : 0u;
    }
    p0->v.maint_sw = (settle(&p0->settle[SET_MAINT], (azos_u8)vote_discrete_input(p0, IN_MAINT_SW, d),
                             VOT_SWITCH_DEBOUNCE) != 0u);
    for (l = 0u; l < HAL_LANES; l++) {
        d[l] = (p0->rx_sens[l].direct_sw != 0u) ? 1u : 0u;
    }
    p0->v.direct_sw = (settle(&p0->settle[SET_DIRECT], (azos_u8)vote_discrete_input(p0, IN_DIRECT_SW, d),
                              VOT_SWITCH_DEBOUNCE) != 0u);
    for (i = 0u; i < HAL_ENGINES; i++) {
        for (l = 0u; l < HAL_LANES; l++) {
            d[l] = p0->rx_sens[l].eng_sw[i];
        }
        p0->v.eng_sw[i] = settle(&p0->settle[(azos_u8)SET_ENG1 + i],
                                 (azos_u8)vote_discrete_input(p0, (fcs_input_t)((azos_u8)IN_ENG_SW1 + i), d),
                                 VOT_ENG_SW_DEBOUNCE);
    }
    for (l = 0u; l < HAL_LANES; l++) {
        d[l] = p0->rx_sens[l].buttons & VOT_BUTTON_MASK;
    }
    p0->v.buttons = vote_discrete_input(p0, IN_BUTTONS, d);
}
