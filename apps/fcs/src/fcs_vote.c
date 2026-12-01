/**
 * @file fcs_vote.c
 * @brief Cross-lane voting and sensor monitoring.
 *
 * Every lane receives the same three sensor messages (its own and two over the CCDL) and runs
 * the same voting, so all healthy lanes hold identical voted values.
 */
#include <string.h>

#include "fcs_filter_params.h"
#include "fcs_internal.h"
#include "fcs_util.h"

/** Index of the pressure altitude in the air-data group. */
#define SG_AIR_ALT 1u

/** Consecutive miscompare frames before a sensor is declared failed (100 ms, 16 frames). */
#define SENSOR_PERSIST FCS_FRAMES(100u)

/** Largest number of values in a sensor group. */
#define GROUP_MAX 6u

/** Consecutive miscompare frames before a lane's discrete or button word is latched (1 s). */
#define DISCRETE_PERSIST FCS_FRAMES(1000u)

/** Miscompare thresholds of the monitored values: hydraulic pressures (bar), bus voltage (V),
 *  selected heading (rad), altitude (m), speed (m/s) and waypoint (m). Discretes must match. */
static const azos_f32 k_in_thr[(azos_u8)IN_SEL_WPE + 1u] = {
    20.0f, 20.0f, 2.0f, 0.035f, 5.0f, 1.0f, 5.0f, 5.0f
};

/** Voting description of a sensor group. */
typedef struct {
    azos_u8 n;                  /**< Values in the group. */
    azos_s8 angle_index;         /**< Index of a 0..2 pi angle, or -1. */
    azos_f32 thr[GROUP_MAX];       /**< Miscompare threshold per value. */
} group_def_t;

/** Group definitions, indexed by fcs_sensor_group_t. */
static const group_def_t k_groups[SG_COUNT] = {
    { 6u, -1, { 0.06f, 0.06f, 0.06f, 2.0f, 2.0f, 2.0f } },       /* IMU */
    { 3u, 2, { 0.06f, 0.06f, 0.10f, 0.0f, 0.0f, 0.0f } },        /* AHRS */
    { 3u, -1, { 4.0f, 20.0f, 2.5f, 0.0f, 0.0f, 0.0f } },         /* air data */
    { 1u, -1, { 4.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f } },          /* radar altimeter */
    { 6u, -1, { 20.0f, 20.0f, 20.0f, 1.5f, 1.5f, 1.5f } },       /* GNSS */
    { 4u, -1, { 0.08f, 0.08f, 0.08f, 0.08f, 0.0f, 0.0f } },      /* inceptors */
    { 1u, -1, { 3.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f } },          /* rotor speed */
    { 4u, -1, { 4.0f, 40.0f, 6.0f, 1.5f, 0.0f, 0.0f } },         /* engine 1 */
    { 4u, -1, { 4.0f, 40.0f, 6.0f, 1.5f, 0.0f, 0.0f } },         /* engine 2 */
    { 4u, -1, { 0.08f, 0.08f, 0.08f, 0.08f, 0.0f, 0.0f } },      /* servo LVDTs */
    { 3u, -1, { FCP_MAG_THR, FCP_MAG_THR, FCP_MAG_THR, 0.0f, 0.0f, 0.0f } } /* magnetometer */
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
 * @trace HLR-FCS-011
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
    if (n == 3u) {
        out = fcs_median3(x[0], x[1], x[2]);
    } else if (n == 2u) {
        out = 0.5f * (x[0] + x[1]);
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
    return (n > 0u) && ((azos_u8)(2u * t) > n);
}

/**
 * @brief Copy the values of one sensor group out of a lane message.
 *
 * @llr LLR-FCS-VOT-005 group_get shall copy the values of the group, in the order of the HAL
 *      structure fields, from the message.
 * @trace HLR-FCS-011
 */
static void group_get(const ccdl_sensor_msg_t *m, fcs_sensor_group_t g, azos_f32 out[GROUP_MAX])
{
    switch (g) {
    case SG_IMU:
        out[0] = m->imu.p; out[1] = m->imu.q; out[2] = m->imu.r;
        out[3] = m->imu.ax; out[4] = m->imu.ay; out[5] = m->imu.az;
        break;
    case SG_AHRS:
        out[0] = m->ahrs.phi; out[1] = m->ahrs.theta; out[2] = m->ahrs.psi;
        break;
    case SG_AIR:
        out[0] = m->air.ias; out[1] = m->air.baro_alt; out[2] = m->air.baro_rate;
        break;
    case SG_RADALT:
        out[0] = m->radalt.height;
        break;
    case SG_GNSS:
        out[0] = m->gnss.pos_n; out[1] = m->gnss.pos_e; out[2] = m->gnss.alt;
        out[3] = m->gnss.vel_n; out[4] = m->gnss.vel_e; out[5] = m->gnss.vel_d;
        break;
    case SG_INCEPT:
        out[0] = m->inc.lon; out[1] = m->inc.lat; out[2] = m->inc.coll; out[3] = m->inc.ped;
        break;
    case SG_NR:
        out[0] = m->rotor.nr;
        break;
    case SG_ENG1:
    case SG_ENG2: {
        const hal_engine_sens_t *e = &m->eng[(g == SG_ENG1) ? 0u : 1u];
        out[0] = e->n1; out[1] = e->tot; out[2] = e->torque; out[3] = e->oil_press;
        break;
    }
    case SG_MAG:
        out[0] = m->mag.bx; out[1] = m->mag.by; out[2] = m->mag.bz;
        break;
    case SG_LVDT:
    default:
        out[0] = m->act_pos[0]; out[1] = m->act_pos[1]; out[2] = m->act_pos[2]; out[3] = m->act_pos[3];
        break;
    }
}

/**
 * @brief Store voted values of one sensor group.
 *
 * @llr LLR-FCS-VOT-006 group_put shall write the voted values of the group into the matching
 *      fields of the voted sensor set.
 * @trace HLR-FCS-011
 */
static void group_put(fcs_voted_t *v, fcs_sensor_group_t g, const azos_f32 in[GROUP_MAX])
{
    switch (g) {
    case SG_IMU:
        v->imu.p = in[0]; v->imu.q = in[1]; v->imu.r = in[2];
        v->imu.ax = in[3]; v->imu.ay = in[4]; v->imu.az = in[5];
        break;
    case SG_AHRS:
        v->ahrs.phi = in[0]; v->ahrs.theta = in[1]; v->ahrs.psi = in[2];
        break;
    case SG_AIR:
        v->air.ias = in[0]; v->air.baro_alt = in[1]; v->air.baro_rate = in[2];
        break;
    case SG_RADALT:
        v->radalt.height = in[0];
        break;
    case SG_GNSS:
        v->gnss.pos_n = in[0]; v->gnss.pos_e = in[1]; v->gnss.alt = in[2];
        v->gnss.vel_n = in[3]; v->gnss.vel_e = in[4]; v->gnss.vel_d = in[5];
        break;
    case SG_INCEPT:
        v->inc.lon = in[0]; v->inc.lat = in[1]; v->inc.coll = in[2]; v->inc.ped = in[3];
        break;
    case SG_NR:
        v->nr = in[0];
        break;
    case SG_ENG1:
    case SG_ENG2: {
        hal_engine_sens_t *e = &v->eng[(g == SG_ENG1) ? 0u : 1u];
        e->n1 = in[0]; e->tot = in[1]; e->torque = in[2]; e->oil_press = in[3];
        break;
    }
    case SG_MAG:
        v->mag.bx = in[0]; v->mag.by = in[1]; v->mag.bz = in[2];
        break;
    case SG_LVDT:
    default:
        v->act_pos[0] = in[0]; v->act_pos[1] = in[1]; v->act_pos[2] = in[2]; v->act_pos[3] = in[3];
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
static azos_bool value_compared(fcs_sensor_group_t g, azos_u8 e, const azos_f32 voted[GROUP_MAX], azos_f32 *thr)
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
 * @llr LLR-FCS-VOT-008 When three sensors take part, a sensor whose difference from the voted
 *      value exceeds the value's threshold (LLR-FCS-VOT-101, LLR-FCS-VOT-102) for any compared
 *      value in SENSOR_PERSIST (100 ms, 16) consecutive frames shall be latched failed; its counter shall reset on any agreeing frame.
 * @llr LLR-FCS-VOT-009 The group shall be valid when at least one sensor took part, and the
 *      number of sensors used shall be recorded.
 * @trace HLR-FCS-011, HLR-FCS-012
 */
static void vote_group(fcs_p0_t *p0, fcs_sensor_group_t g)
{
    const group_def_t *d = &k_groups[g];
    azos_f32 vals[HAL_LANES][GROUP_MAX];
    azos_f32 voted[GROUP_MAX];
    azos_bool use[HAL_LANES];
    azos_u8 n = 0u;
    azos_u8 l;
    azos_u8 e;

    for (l = 0u; l < HAL_LANES; l++) {
        azos_bool ok = p0->sens_fresh[l] && ((p0->rx_sens[l].valid & (azos_u16)(1u << (azos_u8)g)) != 0u) &&
                  ((p0->sens_failed[g] & (azos_u8)(1u << l)) == 0u);
        (void)memset(vals[l], 0, sizeof(vals[l]));
        if (p0->sens_fresh[l]) {
            group_get(&p0->rx_sens[l], g, vals[l]);
        }
        for (e = 0u; ok && (e < d->n); e++) {
            ok = fcs_finite(vals[l][e]);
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
    for (e = d->n; e < GROUP_MAX; e++) {
        voted[e] = 0.0f;
    }

    if (n == 3u) {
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
                if (p0->sens_miscount[g][l] < 255u) {
                    p0->sens_miscount[g][l]++;
                }
                if (p0->sens_miscount[g][l] >= SENSOR_PERSIST) {
                    p0->sens_failed[g] = (azos_u8)(p0->sens_failed[g] | (1u << l));
                }
            } else {
                p0->sens_miscount[g][l] = 0u;
            }
        }
    }

    if (n > 0u) {
        group_put(&p0->v, g, voted);
    }
    p0->v.ok[g] = (n > 0u);
    p0->v.n_src[g] = n;
}

/**
 * @brief Count each lane's miscompare of a monitored input and latch it failed when it persists.
 *
 * @llr LLR-FCS-VOT-016 When three lanes take part in the vote of a monitored input, a lane whose
 *      input miscompares with the vote for SENSOR_PERSIST (100 ms) consecutive frames for a
 *      value, or DISCRETE_PERSIST (1 s) for a discrete or the button word, shall have that
 *      input latched failed, which excludes it from the vote; its counter shall reset on any
 *      agreeing frame.
 * @trace HLR-FCS-012, HLR-FCS-013
 */
static void input_monitor(fcs_p0_t *p0, fcs_input_t item, const azos_bool use[HAL_LANES], azos_u8 n,
                          const azos_bool bad[HAL_LANES])
{
    azos_u32 limit = ((azos_u8)item >= (azos_u8)IN_WOW) ? DISCRETE_PERSIST : SENSOR_PERSIST;
    azos_u8 l;
    if (n == 3u) {
        for (l = 0u; l < HAL_LANES; l++) {
            if (use[l] && bad[l]) {
                if (p0->in_miscount[item][l] < 255u) {
                    p0->in_miscount[item][l]++;
                }
                if (p0->in_miscount[item][l] >= limit) {
                    p0->in_failed[item] = (azos_u8)(p0->in_failed[item] | (1u << l));
                }
            } else {
                p0->in_miscount[item][l] = 0u;
            }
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
 * @llr LLR-FCS-VOT-011 Hydraulic pressures, power-bus voltage and the cockpit selections
 *      (heading as an angle) shall be voted as values (LLR-FCS-VOT-001) from the lanes taking
 *      part, and a lane shall miscompare when its value differs from the vote by more than the
 *      input's threshold in k_in_thr.
 * @trace HLR-FCS-011, HLR-FCS-012
 */
static azos_f32 vote_value_input(fcs_p0_t *p0, fcs_input_t item, const azos_f32 v[HAL_LANES])
{
    azos_bool use[HAL_LANES];
    azos_bool bad[HAL_LANES];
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
    }
    input_monitor(p0, item, use, n, bad);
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
        for (i = 0u; i < 16u; i++) {
            azos_u32 bit = (azos_u32)1u << i;
            for (l = 0u; l < HAL_LANES; l++) {
                b[l] = ((v[l] & bit) != 0u);
            }
            if (fcs_vote_majority(b, use)) {
                out |= bit;
            }
        }
    } else if ((item == IN_ENG_SW1) || (item == IN_ENG_SW2)) {
        out = (azos_u32)(fcs_vote_value(f, use, false, NULL) + 0.25f);
    } else {
        for (l = 0u; l < HAL_LANES; l++) {
            b[l] = (v[l] != 0u);
        }
        out = fcs_vote_majority(b, use) ? 1u : 0u;
    }
    for (l = 0u; l < HAL_LANES; l++) {
        bad[l] = use[l] && (v[l] != out);
    }
    input_monitor(p0, item, use, n, bad);
    return out;
}

/**
 * @brief Vote all sensor groups, discretes and cockpit selections.
 *
 * @llr LLR-FCS-VOT-010 fcs_vote_sensors shall vote every sensor group, then every monitored
 *      input (fcs_input_t) with LLR-FCS-VOT-011 and LLR-FCS-VOT-012; weight on wheels and the
 *      maintenance and direct-law switches shall be taken as 1 when non-zero.
 * @trace HLR-FCS-011, HLR-FCS-013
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
    for (l = 0u; l < HAL_LANES; l++) {
        col[l] = p0->rx_sens[l].bus_volts;
    }
    p0->v.bus_volts = vote_value_input(p0, IN_BUS, col);
    for (i = 0u; i < 5u; i++) {
        for (l = 0u; l < HAL_LANES; l++) {
            col[l] = p0->rx_sens[l].sel[i];
        }
        p0->v.sel[i] = vote_value_input(p0, (fcs_input_t)((azos_u8)IN_SEL_HDG + i), col);
    }

    for (l = 0u; l < HAL_LANES; l++) {
        d[l] = (p0->rx_sens[l].wow != 0u) ? 1u : 0u;
    }
    p0->v.wow = (vote_discrete_input(p0, IN_WOW, d) != 0u);
    for (l = 0u; l < HAL_LANES; l++) {
        d[l] = (p0->rx_sens[l].maint_sw != 0u) ? 1u : 0u;
    }
    p0->v.maint_sw = (vote_discrete_input(p0, IN_MAINT_SW, d) != 0u);
    for (l = 0u; l < HAL_LANES; l++) {
        d[l] = (p0->rx_sens[l].direct_sw != 0u) ? 1u : 0u;
    }
    p0->v.direct_sw = (vote_discrete_input(p0, IN_DIRECT_SW, d) != 0u);
    for (i = 0u; i < HAL_ENGINES; i++) {
        for (l = 0u; l < HAL_LANES; l++) {
            d[l] = p0->rx_sens[l].eng_sw[i];
        }
        p0->v.eng_sw[i] =
            (azos_u8)vote_discrete_input(p0, (fcs_input_t)((azos_u8)IN_ENG_SW1 + i), d);
    }
    for (l = 0u; l < HAL_LANES; l++) {
        d[l] = p0->rx_sens[l].buttons & 0xFFFFu;
    }
    p0->v.buttons = vote_discrete_input(p0, IN_BUTTONS, d);
}
