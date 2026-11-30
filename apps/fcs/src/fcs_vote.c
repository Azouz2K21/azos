/**
 * @file fcs_vote.c
 * @brief Cross-lane voting and sensor monitoring.
 *
 * Every lane receives the same three sensor messages (its own and two over the CCDL) and runs
 * the same voting, so all healthy lanes hold identical voted values.
 */
#include <string.h>

#include "fcs_internal.h"
#include "fcs_util.h"

/** Consecutive miscompare frames before a sensor is declared failed (100 ms, 16 frames). */
#define SENSOR_PERSIST FCS_FRAMES(100u)

/** Largest number of values in a sensor group. */
#define GROUP_MAX 6u

/** Voting description of a sensor group. */
typedef struct {
    uint8_t n;                  /**< Values in the group. */
    int8_t angle_index;         /**< Index of a 0..2 pi angle, or -1. */
    float thr[GROUP_MAX];       /**< Miscompare threshold per value. */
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
    { 4u, -1, { 0.08f, 0.08f, 0.08f, 0.08f, 0.0f, 0.0f } }       /* servo LVDTs */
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
float fcs_vote_value(const float v[HAL_LANES], const bool use[HAL_LANES], bool angle,
                     uint8_t *n_used)
{
    float x[HAL_LANES] = { 0.0f, 0.0f, 0.0f };
    uint8_t n = 0u;
    uint8_t i;
    float out = 0.0f;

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
bool fcs_vote_majority(const bool v[HAL_LANES], const bool use[HAL_LANES])
{
    uint8_t n = 0u;
    uint8_t t = 0u;
    uint8_t i;
    for (i = 0u; i < HAL_LANES; i++) {
        if (use[i]) {
            n++;
            if (v[i]) {
                t++;
            }
        }
    }
    return (n > 0u) && ((uint8_t)(2u * t) > n);
}

/**
 * @brief Copy the values of one sensor group out of a lane message.
 *
 * @llr LLR-FCS-VOT-005 group_get shall copy the values of the group, in the order of the HAL
 *      structure fields, from the message.
 * @trace HLR-FCS-011
 */
static void group_get(const ccdl_sensor_msg_t *m, fcs_sensor_group_t g, float out[GROUP_MAX])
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
static void group_put(fcs_voted_t *v, fcs_sensor_group_t g, const float in[GROUP_MAX])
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
    case SG_LVDT:
    default:
        v->act_pos[0] = in[0]; v->act_pos[1] = in[1]; v->act_pos[2] = in[2]; v->act_pos[3] = in[3];
        break;
    }
}

/**
 * @brief Vote one sensor group and monitor each lane's sensor against the vote.
 *
 * @llr LLR-FCS-VOT-007 A lane's sensor shall take part in the vote of a group only when the
 *      lane's message is fresh, its valid bit for the group is set, the sensor is not latched
 *      failed, and all its values are finite.
 * @llr LLR-FCS-VOT-008 When three sensors take part, a sensor whose difference from the voted
 *      value exceeds the group threshold for any value in SENSOR_PERSIST (100 ms, 16) consecutive
 *      frames shall be latched failed; its counter shall reset on any agreeing frame.
 * @llr LLR-FCS-VOT-009 The group shall be valid when at least one sensor took part, and the
 *      number of sensors used shall be recorded.
 * @trace HLR-FCS-011, HLR-FCS-012
 */
static void vote_group(fcs_p0_t *p0, fcs_sensor_group_t g)
{
    const group_def_t *d = &k_groups[g];
    float vals[HAL_LANES][GROUP_MAX];
    float voted[GROUP_MAX];
    bool use[HAL_LANES];
    uint8_t n = 0u;
    uint8_t l;
    uint8_t e;

    for (l = 0u; l < HAL_LANES; l++) {
        bool ok = p0->sens_fresh[l] && ((p0->rx_sens[l].valid & (uint16_t)(1u << (uint8_t)g)) != 0u) &&
                  ((p0->sens_failed[g] & (uint8_t)(1u << l)) == 0u);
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
        float col[HAL_LANES];
        for (l = 0u; l < HAL_LANES; l++) {
            col[l] = vals[l][e];
        }
        voted[e] = fcs_vote_value(col, use, ((int8_t)e == d->angle_index), &n);
    }
    for (e = d->n; e < GROUP_MAX; e++) {
        voted[e] = 0.0f;
    }

    if (n == 3u) {
        for (l = 0u; l < HAL_LANES; l++) {
            bool bad = false;
            for (e = 0u; e < d->n; e++) {
                float diff = vals[l][e] - voted[e];
                if ((int8_t)e == d->angle_index) {
                    diff = fcs_wrap_pi(diff);
                }
                if (fcs_absf(diff) > d->thr[e]) {
                    bad = true;
                }
            }
            if (bad) {
                if (p0->sens_miscount[g][l] < 255u) {
                    p0->sens_miscount[g][l]++;
                }
                if (p0->sens_miscount[g][l] >= SENSOR_PERSIST) {
                    p0->sens_failed[g] = (uint8_t)(p0->sens_failed[g] | (1u << l));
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
 * @brief Vote all sensor groups, discretes and cockpit selections.
 *
 * @llr LLR-FCS-VOT-010 fcs_vote_sensors shall vote every sensor group.
 * @llr LLR-FCS-VOT-011 Hydraulic pressures, selections (heading as an angle) and power-bus
 *      voltage shall be voted as values from the fresh messages.
 * @llr LLR-FCS-VOT-012 Weight on wheels, the maintenance switch and the direct-law switch shall
 *      be majority-voted from the fresh messages; each engine switch shall take the middle
 *      position; each button shall be set when the majority of fresh messages report it.
 * @trace HLR-FCS-011, HLR-FCS-013
 */
void fcs_vote_sensors(fcs_p0_t *p0)
{
    uint8_t g;
    uint8_t l;
    uint8_t i;
    bool use[HAL_LANES];
    bool b[HAL_LANES];
    float col[HAL_LANES];

    for (g = 0u; g < (uint8_t)SG_COUNT; g++) {
        vote_group(p0, (fcs_sensor_group_t)g);
    }

    for (l = 0u; l < HAL_LANES; l++) {
        use[l] = p0->sens_fresh[l];
    }
    for (i = 0u; i < HAL_HYD; i++) {
        for (l = 0u; l < HAL_LANES; l++) {
            col[l] = p0->rx_sens[l].hyd[i];
        }
        p0->v.hyd[i] = fcs_vote_value(col, use, false, NULL);
    }
    for (i = 0u; i < 5u; i++) {
        for (l = 0u; l < HAL_LANES; l++) {
            col[l] = p0->rx_sens[l].sel[i];
        }
        p0->v.sel[i] = fcs_vote_value(col, use, (i == 0u), NULL);
    }
    for (l = 0u; l < HAL_LANES; l++) {
        col[l] = p0->rx_sens[l].bus_volts;
    }
    p0->v.bus_volts = fcs_vote_value(col, use, false, NULL);

    for (l = 0u; l < HAL_LANES; l++) {
        b[l] = (p0->rx_sens[l].wow != 0u);
    }
    p0->v.wow = fcs_vote_majority(b, use);
    for (l = 0u; l < HAL_LANES; l++) {
        b[l] = (p0->rx_sens[l].maint_sw != 0u);
    }
    p0->v.maint_sw = fcs_vote_majority(b, use);
    for (l = 0u; l < HAL_LANES; l++) {
        b[l] = (p0->rx_sens[l].direct_sw != 0u);
    }
    p0->v.direct_sw = fcs_vote_majority(b, use);
    for (i = 0u; i < HAL_ENGINES; i++) {
        for (l = 0u; l < HAL_LANES; l++) {
            col[l] = (float)p0->rx_sens[l].eng_sw[i];
        }
        p0->v.eng_sw[i] = (uint8_t)(fcs_vote_value(col, use, false, NULL) + 0.25f);
    }
    p0->v.buttons = 0u;
    for (i = 0u; i < 16u; i++) {
        uint32_t bit = (uint32_t)1u << i;
        for (l = 0u; l < HAL_LANES; l++) {
            b[l] = ((p0->rx_sens[l].buttons & bit) != 0u);
        }
        if (fcs_vote_majority(b, use)) {
            p0->v.buttons |= bit;
        }
    }
}
