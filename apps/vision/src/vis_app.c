/**
 * @file vis_app.c
 * @brief The vision computer's application: AZOS configuration, processes, navigation at the
 *        exposure, camera and alignment checks, the report to the lanes (see vis_app.h).
 */
#include <math.h>
#include <string.h>

#include "vis_app.h"
#include "vis_geo.h"
#include "vis_icd.h"

#define AZOS_FILE_ID AZOS_FILE_VIS_APP

/** The three validity bits a navigation source needs. */
#define NAV_ALL ((azos_u8)((azos_u32)HAL_VIS_NAV_ATT | (azos_u32)HAL_VIS_NAV_POS | (azos_u32)HAL_VIS_NAV_HGT))

/** Status bits the sensing partition sets. */
#define ST_SENSE ((azos_u8)((azos_u32)HAL_VIS_ST_CAM_L | (azos_u32)HAL_VIS_ST_CAM_R | (azos_u32)HAL_VIS_ST_ALIGN | (azos_u32)HAL_VIS_ST_NAV |                              (azos_u32)HAL_VIS_ST_LIDAR))

/** Status bits that make a report valid with either sensor. */
#define ST_BASE ((azos_u8)((azos_u32)HAL_VIS_ST_NAV | (azos_u32)HAL_VIS_ST_PACE))

/** Status bits of the cameras that together make them usable. */
#define ST_CAMS ((azos_u8)((azos_u32)HAL_VIS_ST_CAM_L | (azos_u32)HAL_VIS_ST_CAM_R | (azos_u32)HAL_VIS_ST_ALIGN))

/** Every minor frame. */
#define ALL_MINORS ((azos_u16)((1u << AZOS_MINORS_PER_MAJOR) - 1u))

/** First minor frame of the major frame only (40 Hz). */
#define MAJOR 0x0001u

AZOS_STATIC_ASSERT(HAL_VIS_NAV_SOURCES <= HAL_VIS_EYES, vis_nav_sources_fit_fault_state);
AZOS_STATIC_ASSERT(VIS_TICK_STEP_FIRST + VIS_STEPS <= VIS_TICK_REPORT, vis_steps_fit_sense_window);

/** Every fault code has a bit in the application's fault state. */
#define VIS_KBIT(name, code, sev, text) AZOS_STATIC_ASSERT((code) < AZOS_U32_BITS, name##_has_a_bit);
VIS_FAULTS(VIS_KBIT)

/** The catalogue in the form AZOS takes as an application catalogue. */
#define VIS_KDEF(name, code, sev, text) { VIS_FAULT_KCODE(code), (azos_u8)(sev), #name, (text) },
static const azos_fault_def_t k_catalogue[] = { VIS_FAULTS(VIS_KDEF) };
#define VIS_KCOUNT (sizeof(k_catalogue) / sizeof(k_catalogue[0]))
AZOS_STATIC_ASSERT(VIS_KCOUNT <= AZOS_MAX_APP_FAULTS, vis_catalogue_size);

/** Health-monitor rules for errors not attributed to a partition. */
static const azos_hm_rule_t k_module_hm[AZOS_ERR_COUNT] = {
    { AZOS_ACT_LOG, 0u },          /* BUDGET */
    { AZOS_ACT_LOG, 0u },          /* FRAME_OVERRUN */
    { AZOS_ACT_LOG, 0u },          /* ACCESS */
    { AZOS_ACT_LOG, 0u },          /* PORT_OVERFLOW */
    { AZOS_ACT_RESET_MODULE, VIS_HM_SEQUENCE_RESET }, /* SEQUENCE */
    { AZOS_ACT_LOG, 0u },          /* APPLICATION */
    { AZOS_ACT_LOG, 0u },          /* NUMERIC */
    { AZOS_ACT_RESET_MODULE, 0u }, /* HARDWARE */
    { AZOS_ACT_RESET_MODULE, 0u }, /* CONFIG_CRC */
    { AZOS_ACT_LOG, 0u },          /* MEMORY */
    { AZOS_ACT_LOG, 0u },          /* STACK */
    { AZOS_ACT_RESET_MODULE, 0u }  /* IMAGE */
};

/** Rules of both partitions: restart the partition on an integrity error. */
static const azos_hm_rule_t k_part_hm[AZOS_ERR_COUNT] = {
    { AZOS_ACT_LOG, 0u },                /* BUDGET: execution time on a host is not deterministic */
    { AZOS_ACT_LOG, 0u },                /* FRAME_OVERRUN */
    { AZOS_ACT_RESTART_PARTITION, 0u },  /* ACCESS */
    { AZOS_ACT_LOG, 0u },                /* PORT_OVERFLOW */
    { AZOS_ACT_RESET_MODULE, VIS_HM_SEQUENCE_RESET }, /* SEQUENCE */
    { AZOS_ACT_RESTART_PARTITION, VIS_HM_APPLICATION_RESTART }, /* APPLICATION */
    { AZOS_ACT_LOG, 0u },                /* NUMERIC */
    { AZOS_ACT_RESET_MODULE, 0u },       /* HARDWARE */
    { AZOS_ACT_RESET_MODULE, 0u },       /* CONFIG_CRC */
    { AZOS_ACT_RESTART_PARTITION, 0u },  /* MEMORY */
    { AZOS_ACT_LOG, 0u },                /* STACK: host stack use depends on the compiler options */
    { AZOS_ACT_RESET_MODULE, 0u }        /* IMAGE */
};

/**
 * @brief The vision fault catalogue in the form AZOS takes as an application catalogue.
 *
 * @llr LLR-VIS-APP-001 vis_fault_catalogue shall return a table with one entry per fault of
 *      VIS_FAULTS, in its order, whose code is VIS_FAULT_KCODE of the vision code and whose
 *      severity, name and meaning are those of the catalogue, and give the number of entries.
 * @trace HLR-VIS-005
 */
const azos_fault_def_t *vis_fault_catalogue(azos_u16 *count)
{
    if (count != NULL) {
        *count = (azos_u16)VIS_KCOUNT;
    }
    return k_catalogue;
}

/**
 * @brief Make a code inactive in the active-fault table of AZOS, at every source.
 *
 * @llr LLR-VIS-APP-002 release shall clear (azos_fault_clear) every active entry of the AZOS
 *      active-fault table that holds the code.
 * @trace HLR-VIS-005
 */
static void release(azos_t *os, azos_u16 kcode)
{
    azos_u8 i;
    for (i = 0u; i < (azos_u8)AZOS_FAULT_ACTIVE_MAX; i++) {
        azos_fault_active_t f;
        if ((azos_fault_active_read(os, i, &f) == AZOS_OK) && f.active && (f.code == kcode)) {
            (void)azos_fault_clear(os, kcode, f.source);
        }
    }
}

/**
 * @brief Record a fault when it is detected after it was last not detected.
 *
 * @llr LLR-VIS-APP-003 fault_edge shall, when the fault is detected and its bit (1 shifted left by
 *      the code) is clear in the state word, set the bit, release the code (LLR-VIS-APP-002),
 *      record VIS_FAULT_KCODE of the code with the detail at the site (azos_fault_raise) and
 *      release it again, so that AZOS's de-duplication never hides the record; and when it is not
 *      detected, clear the bit.
 * @trace HLR-VIS-005
 */
static void fault_edge(azos_t *os, azos_u32 *state, vis_fault_t code, azos_s32 detail, azos_bool active,
                       const azos_site_t *site)
{
    azos_u32 bit = (azos_u32)1u << (azos_u32)code;
    if (active) {
        if ((*state & bit) == 0u) {
            azos_u16 k = VIS_FAULT_KCODE(code);
            *state |= bit;
            release(os, k);
            (void)azos_fault_raise(os, k, detail, site);
            release(os, k);
        }
    } else {
        *state &= ~bit;
    }
}

/** The monitor of a fault ran here: recorded when it is detected after it was last not detected. */
#define VIS_FAULT_IF(os, state, code, detail, active) fault_edge((os), (state), (code), (azos_s32)(detail), (active), AZOS_SITE)

/**
 * @brief One more result of a check with persistence.
 *
 * @llr LLR-VIS-APP-004 vis_check_update shall, for a good result, set the count of bad results
 *      to 0, count the good one (not above VIS_CHK_GOOD_N) and make the check good when the count
 *      reaches VIS_CHK_GOOD_N; for a bad result, set the count of good results to 0, count the bad
 *      one (not above VIS_CHK_BAD_N) and make the check bad when the count reaches VIS_CHK_BAD_N.
 * @trace HLR-VIS-013
 */
void vis_check_update(vis_check_t *c, azos_bool good)
{
    if (good) {
        c->bad = 0u;
        c->good = (c->good < (azos_u8)VIS_CHK_GOOD_N) ? (azos_u8)(c->good + 1u) : c->good;
        c->ok = (c->good >= (azos_u8)VIS_CHK_GOOD_N) ? AZOS_TRUE : c->ok;
    } else {
        c->good = 0u;
        c->bad = (c->bad < (azos_u8)VIS_CHK_BAD_N) ? (azos_u8)(c->bad + 1u) : c->bad;
        c->ok = (c->bad >= (azos_u8)VIS_CHK_BAD_N) ? AZOS_FALSE : c->ok;
    }
}

/**
 * @brief One more step of a state with hysteresis.
 *
 * @llr LLR-VIS-APP-026 vis_hyst_step shall take as the condition to change the state the clear
 *      condition when the state is on, the set condition when it is off; while that condition does
 *      not hold it shall not be holding; when it holds and was not holding, it shall start holding
 *      at now; and when it has held for at least clear_us (state on) or set_us (state off), the
 *      state shall change and it shall not be holding.
 * @trace HLR-VIS-055, HLR-VIS-056
 */
void vis_hyst_step(vis_hyst_t *h, azos_bool set, azos_bool clear, azos_u64 now, azos_u32 set_us, azos_u32 clear_us)
{
    azos_bool cond = h->on ? clear : set;
    azos_u32 need = h->on ? clear_us : set_us;
    if (!cond) {
        h->holding = AZOS_FALSE;
    } else {
        if (!h->holding) {
            h->holding = AZOS_TRUE;
            h->t0 = now;
        }
        if ((now - h->t0) >= (azos_u64)need) {
            h->on = !h->on;
            h->holding = AZOS_FALSE;
        }
    }
}

/**
 * @brief An angle difference brought to -pi to pi.
 *
 * @llr LLR-VIS-APP-005 wrap_pi shall return the angle less 2 pi when it is above pi, plus 2 pi
 *      when it is below -pi, and the angle otherwise (one turn at most is taken off or added).
 * @trace HLR-VIS-003, HLR-VIS-004
 */
static azos_f32 wrap_pi(azos_f32 a)
{
    azos_f32 r = a;
    if (r > VIS_PI) {
        r -= VIS_TWO_PI;
    } else if (r < -VIS_PI) {
        r += VIS_TWO_PI;
    } else {
        /* already in range */
    }
    return r;
}

/**
 * @brief Choose the navigation source and make the fix.
 *
 * @llr LLR-VIS-APP-006 vis_nav_choose shall take a source as usable when its validity has
 *      HAL_VIS_NAV_ATT, HAL_VIS_NAV_POS and HAL_VIS_NAV_HGT. When both are usable it shall
 *      return, checking in this order, VIS_NAV_ATT when their roll or pitch differ by more than
 *      VIS_NAV_ATT_TOL_RAD, VIS_NAV_HDG when their headings differ (the shorter way round) by more
 *      than VIS_NAV_HDG_TOL_RAD, VIS_NAV_POS when their positions (position code differences times
 *      vis_geo_scale at source 1) are more than VIS_NAV_POS_TOL_M apart, VIS_NAV_HGT when their
 *      heights differ by more than the larger of VIS_NAV_HGT_TOL_M and VIS_NAV_HGT_TOL_REL times
 *      the larger height, and otherwise VIS_NAV_GOOD with source 1. When one is usable it shall
 *      return VIS_NAV_GOOD with that one, and VIS_NAV_NONE when neither is. With a source the fix
 *      shall be its roll, pitch, heading, position, altitude and height, valid; without one, not
 *      valid.
 * @trace HLR-VIS-004
 */
vis_nav_why_t vis_nav_choose(const hal_vis_nav_t nav[HAL_VIS_NAV_SOURCES], vis_fix_t *fix)
{
    const hal_vis_nav_t *use = NULL;
    vis_nav_why_t why = VIS_NAV_GOOD;
    azos_bool ok1 = (nav[HAL_VIS_NAV_1].valid & NAV_ALL) == NAV_ALL;
    azos_bool ok2 = (nav[HAL_VIS_NAV_2].valid & NAV_ALL) == NAV_ALL;
    if (ok1 && ok2) {
        const hal_vis_nav_t *a = &nav[HAL_VIS_NAV_1];
        const hal_vis_nav_t *b = &nav[HAL_VIS_NAV_2];
        azos_f32 kn, ke, dn, de, hmax, htol;
        vis_geo_scale(a->pos.lat, &kn, &ke);
        dn = (azos_f32)vis_geo_diff(b->pos.lat, a->pos.lat) * kn;
        de = (azos_f32)vis_geo_diff(b->pos.lon, a->pos.lon) * ke;
        hmax = (a->height > b->height) ? a->height : b->height;
        htol = VIS_NAV_HGT_TOL_REL * hmax;
        htol = (htol > VIS_NAV_HGT_TOL_M) ? htol : VIS_NAV_HGT_TOL_M;
        if ((fabsf(a->phi - b->phi) > VIS_NAV_ATT_TOL_RAD) || (fabsf(a->theta - b->theta) > VIS_NAV_ATT_TOL_RAD)) {
            why = VIS_NAV_ATT;
        } else if (fabsf(wrap_pi(a->psi - b->psi)) > VIS_NAV_HDG_TOL_RAD) {
            why = VIS_NAV_HDG;
        } else if (((dn * dn) + (de * de)) > (VIS_NAV_POS_TOL_M * VIS_NAV_POS_TOL_M)) {
            why = VIS_NAV_POS;
        } else if (fabsf(a->height - b->height) > htol) {
            why = VIS_NAV_HGT;
        } else {
            use = a;
        }
    } else if (ok1) {
        use = &nav[HAL_VIS_NAV_1];
    } else if (ok2) {
        use = &nav[HAL_VIS_NAV_2];
    } else {
        why = VIS_NAV_NONE;
    }
    (void)memset(fix, 0, sizeof(*fix));
    if (use != NULL) {
        fix->phi = use->phi;
        fix->theta = use->theta;
        fix->psi = use->psi;
        fix->pos = use->pos;
        fix->alt = use->alt;
        fix->height = use->height;
        fix->valid = AZOS_TRUE;
    }
    return why;
}

/**
 * @brief One navigation source between two readings.
 *
 * @llr LLR-VIS-APP-007 nav_mix shall give the source's values the fraction f of the way from the
 *      reading a to the reading b: roll, pitch, altitude, the velocities and the height linearly;
 *      the heading along the shorter way round, brought to 0 to below 2 pi; the position as a's
 *      position codes plus f times the code differences (vis_geo_diff, vis_geo_code); with the
 *      validity bits that both readings have.
 * @trace HLR-VIS-003
 */
static void nav_mix(const hal_vis_nav_t *a, const hal_vis_nav_t *b, azos_f32 f, hal_vis_nav_t *out)
{
    azos_f32 psi = a->psi + (f * wrap_pi(b->psi - a->psi));
    if (psi < 0.0f) {
        psi += VIS_TWO_PI;
    } else if (psi >= VIS_TWO_PI) {
        psi -= VIS_TWO_PI;
    } else {
        /* in range */
    }
    out->phi = a->phi + (f * (b->phi - a->phi));
    out->theta = a->theta + (f * (b->theta - a->theta));
    out->psi = psi;
    out->pos.lat = vis_geo_code(a->pos.lat, f * (azos_f32)vis_geo_diff(b->pos.lat, a->pos.lat));
    out->pos.lon = vis_geo_code(a->pos.lon, f * (azos_f32)vis_geo_diff(b->pos.lon, a->pos.lon));
    out->alt = a->alt + (f * (b->alt - a->alt));
    out->vel_n = a->vel_n + (f * (b->vel_n - a->vel_n));
    out->vel_e = a->vel_e + (f * (b->vel_e - a->vel_e));
    out->vel_d = a->vel_d + (f * (b->vel_d - a->vel_d));
    out->height = a->height + (f * (b->height - a->height));
    out->valid = (azos_u8)(a->valid & b->valid);
}

/**
 * @brief The navigation sources at a time, from the history.
 *
 * @llr LLR-VIS-APP-008 vis_nav_at shall search the n readings of the history (the newest just
 *      before the entry at, going back, the ring of VIS_NAV_RING entries) for the newest whose
 *      time is not after t. When it is the newest of all it shall give that reading when t is at
 *      most VIS_NAV_GAP_US after it and return true, and otherwise return false. When a newer
 *      reading follows it, it shall give each source mixed (nav_mix) the fraction of the time
 *      from that reading to t over the time between the two (0 when they have the same time),
 *      with the time t, and return true. It shall return false when no reading is that old or the
 *      history is empty.
 * @trace HLR-VIS-003
 */
azos_bool vis_nav_at(const vis_nav_sample_t *ring, azos_u8 at, azos_u8 n, azos_u64 t_us, vis_nav_sample_t *out)
{
    azos_bool found = AZOS_FALSE;
    azos_bool done = AZOS_FALSE;
    azos_u8 k;
    for (k = 0u; (k < n) && (k < (azos_u8)VIS_NAV_RING) && !done; k++) {
        azos_u32 idx = ((azos_u32)at + VIS_NAV_RING + VIS_NAV_RING - 1u - (azos_u32)k) % VIS_NAV_RING;
        const vis_nav_sample_t *a = &ring[idx];
        if (a->t_us <= t_us) {
            done = AZOS_TRUE;
            found = AZOS_TRUE;
            if (k == 0u) {
                found = (t_us - a->t_us) <= (azos_u64)VIS_NAV_GAP_US;
                *out = *a;
            } else {
                const vis_nav_sample_t *b = &ring[(idx + 1u) % VIS_NAV_RING];
                azos_f32 f = (b->t_us > a->t_us) ? ((azos_f32)(t_us - a->t_us) / (azos_f32)(b->t_us - a->t_us)) : 0.0f;
                azos_u32 s;
                out->t_us = t_us;
                for (s = 0u; s < HAL_VIS_NAV_SOURCES; s++) {
                    nav_mix(&a->nav[s], &b->nav[s], f, &out->nav[s]);
                }
            }
        }
    }
    return found;
}

/**
 * @brief Carry a source's position forward from the time it last changed.
 *
 * @llr LLR-VIS-APP-009 nav_carry shall, for a source with HAL_VIS_NAV_POS, take its position as
 *      new when none was kept or it differs from the one kept, keeping it with the time now; and
 *      otherwise move the position by the source's north and east velocities and the altitude by
 *      its down velocity over the time since the kept one came, at most VIS_NAV_CARRY_MAX_US
 *      (codes from metres with vis_geo_scale). For a source without it, it shall forget the
 *      position kept.
 * @trace HLR-VIS-003
 */
static void nav_carry(vis_sense_t *s, azos_u8 src, hal_vis_nav_t *nav, azos_u64 now)
{
    if ((nav->valid & (azos_u8)HAL_VIS_NAV_POS) == 0u) {
        s->raw_t[src] = 0u;
    } else if ((s->raw_t[src] == 0u) || (nav->pos.lat != s->raw_pos[src].lat) || (nav->pos.lon != s->raw_pos[src].lon)) {
        s->raw_pos[src] = nav->pos;
        s->raw_t[src] = now;
    } else {
        azos_u64 dt_us = now - s->raw_t[src];
        azos_f32 dt, kn, ke;
        dt_us = (dt_us > (azos_u64)VIS_NAV_CARRY_MAX_US) ? (azos_u64)VIS_NAV_CARRY_MAX_US : dt_us;
        dt = (azos_f32)dt_us / VIS_US_PER_S;
        vis_geo_scale(nav->pos.lat, &kn, &ke);
        nav->pos.lat = vis_geo_code(nav->pos.lat, (nav->vel_n * dt) / kn);
        nav->pos.lon = vis_geo_code(nav->pos.lon, (nav->vel_e * dt) / ke);
        nav->alt -= nav->vel_d * dt;
    }
}

/**
 * @brief Read the navigation sources into the history.
 *
 * @llr LLR-VIS-APP-010 nav_read_all shall write the next entry of the history with the time now
 *      and each source as the HAL gives it (no validity bit when the HAL refuses), its position
 *      carried forward (nav_carry); advance the history; record VIS_FLT_NAV_SOURCE for a source
 *      without attitude, position or height; choose on the new entry (vis_nav_choose), keep
 *      whether the navigation is usable and why, and record VIS_FLT_NAV_DISAGREE (detail: why)
 *      while the sources disagree.
 * @trace HLR-VIS-003, HLR-VIS-004
 */
static void nav_read_all(vis_app_t *a, azos_u64 now)
{
    vis_sense_t *s = &a->sense;
    vis_nav_sample_t *e = &s->ring[s->ring_at];
    vis_fix_t fix;
    vis_nav_why_t why;
    azos_u8 src;
    e->t_us = now;
    for (src = 0u; src < (azos_u8)HAL_VIS_NAV_SOURCES; src++) {
        if (a->hal->ops->nav_read(a->hal->ctx, src, &e->nav[src]) != HAL_OK) {
            (void)memset(&e->nav[src], 0, sizeof(e->nav[src]));
        }
        nav_carry(s, src, &e->nav[src], now);
        VIS_FAULT_IF(a->os, &s->flt[src], VIS_FLT_NAV_SOURCE, src, (e->nav[src].valid & NAV_ALL) != NAV_ALL);
    }
    s->ring_at = (azos_u8)(((azos_u32)s->ring_at + 1u) % VIS_NAV_RING);
    s->ring_n = (s->ring_n < (azos_u8)VIS_NAV_RING) ? (azos_u8)(s->ring_n + 1u) : s->ring_n;
    why = vis_nav_choose(e->nav, &fix);
    s->nav_ok = (why == VIS_NAV_GOOD) ? 1u : 0u;
    s->nav_why = (azos_u8)why;
    VIS_FAULT_IF(a->os, &s->flt[0], VIS_FLT_NAV_DISAGREE, why, (why != VIS_NAV_GOOD) && (why != VIS_NAV_NONE));
}

/**
 * @brief The obstacles of the map that may be reported.
 *
 * @llr LLR-VIS-APP-011 vis_obst_take shall go through the map's obstacles in their order
 *      (nearest first) and give each one whose age is at least VIS_RPT_AGE_MIN and whose range
 *      is at most VIS_RPT_RANGE_MAX_M, up to
 *      HAL_VIS_OBST_MAX of them: its identity, confidence and age; HAL_VIS_OF_OPEN when its top
 *      was not seen and HAL_VIS_OF_NEW when its age is VIS_RPT_AGE_MIN (its first report); its
 *      position, half length and half width; its direction in degrees (times VIS_DEG_PER_RAD,
 *      less HAL_VIS_HDG_MAX when not below it, 0 when below 0); and its top limited to
 *      HAL_VIS_TOP_MIN to HAL_VIS_TOP_MAX. It shall set more when the map had more obstacles than
 *      it holds or more may be reported than HAL_VIS_OBST_MAX, and return the number given.
 * @trace HLR-VIS-032, HLR-VIS-040
 */
azos_u8 vis_obst_take(const vis_map_t *m, hal_vis_obst_t out[HAL_VIS_OBST_MAX], azos_bool *more)
{
    azos_u8 n = 0u;
    azos_u8 i;
    *more = m->more;
    for (i = 0u; (i < m->n_obj) && (i < (azos_u8)VIS_OBJ_MAX); i++) {
        const vis_obj_t *o = &m->obj[i];
        if ((o->age >= (azos_u8)VIS_RPT_AGE_MIN) && (o->range <= VIS_RPT_RANGE_MAX_M)) {
            if (n < (azos_u8)HAL_VIS_OBST_MAX) {
                hal_vis_obst_t *r = &out[n];
                azos_f32 hdg = o->hdg * VIS_DEG_PER_RAD;
                azos_f32 top = o->top;
                hdg = (hdg >= HAL_VIS_HDG_MAX) ? (hdg - HAL_VIS_HDG_MAX) : hdg;
                hdg = (hdg < 0.0f) ? 0.0f : hdg;
                top = (top < HAL_VIS_TOP_MIN) ? HAL_VIS_TOP_MIN : top;
                top = (top > HAL_VIS_TOP_MAX) ? HAL_VIS_TOP_MAX : top;
                (void)memset(r, 0, sizeof(*r));
                r->id = o->id;
                r->conf = o->conf;
                r->age = o->age;
                r->flags = ((o->flags & (azos_u8)VIS_F_OPEN) != 0u) ? (azos_u8)HAL_VIS_OF_OPEN : 0u;
                r->flags = (o->age == (azos_u8)VIS_RPT_AGE_MIN) ? (azos_u8)(r->flags | (azos_u8)HAL_VIS_OF_NEW) : r->flags;
                r->pos = o->pos;
                r->half_len = o->half_len;
                r->half_wid = o->half_wid;
                r->hdg_deg = hdg;
                r->top = top;
                n++;
            } else {
                *more = AZOS_TRUE;
            }
        }
    }
    return n;
}

/**
 * @brief The lidar is usable now.
 *
 * @llr LLR-VIS-APP-027 lidar_ok shall return true when the lidar's calibration was accepted, its
 *      check is good, a scan has come and the newest came at most VIS_LID_TIMEOUT_US ago.
 * @trace HLR-VIS-054, HLR-VIS-057
 */
static azos_bool lidar_ok(const vis_sense_t *s, azos_u64 now)
{
    return s->lid_ready && s->lid.ok && (s->lid_seq != 0u) && ((now - s->lid_t) <= (azos_u64)VIS_LID_TIMEOUT_US);
}

/**
 * @brief Percent of a count in a total.
 *
 * @llr LLR-VIS-APP-028 percent shall return the count times VIS_PERCENT over the total, 0 when the
 *      total is 0.
 * @trace HLR-VIS-054
 */
static azos_u32 percent(azos_u32 count, azos_u32 total)
{
    return (total == 0u) ? 0u : (azos_u32)(((azos_u64)count * (azos_u64)VIS_PERCENT) / (azos_u64)total);
}

/**
 * @brief A picture has been worked on: the checks and the obstacles.
 *
 * @llr LLR-VIS-APP-012 picture_done shall end the picture in work and: when it had a camera pair,
 *      update each camera's check with whether its picture had no check bit (vis_check_update)
 *      and record VIS_FLT_CAM_FROZEN and VIS_FLT_CAM_FLAT (detail: the camera) while the check is
 *      bad and the picture has that bit; when the alignment was checked, update the alignment
 *      check with whether the cameras' part did not stop for it (VIS_OUT_ALIGN) and record
 *      VIS_FLT_ALIGN (detail: offset patches times VIS_ALIGN_DETAIL_SCALE plus tested patches)
 *      while it is bad and the part stopped for it; when its scan was checked, update the lidar
 *      check with whether the scan's own check was clean and its built-in test passed, and record
 *      VIS_FLT_LID_FROZEN (detail: beams with an echo), VIS_FLT_LID_BLOOM (detail: percent
 *      saturated), VIS_FLT_LID_BLIND (detail: percent seeing the window) and VIS_FLT_LID_BIT
 *      (detail: the test's code) while the lidar check is bad and the scan has that cause. By the
 *      outcome it shall record VIS_FLT_NAV_LOST (detail: why the fix was missing) for
 *      VIS_OUT_NOFIX, and take it as gone for VIS_OUT_MAPPED; and for VIS_OUT_MAPPED take the
 *      obstacles (vis_obst_take) with the exposure's frame counter and time into the message, note
 *      the sensors whose sightings went into the map and count the picture. It shall keep the
 *      outcome and the releases used in the message.
 * @trace HLR-VIS-011, HLR-VIS-012, HLR-VIS-013, HLR-VIS-032, HLR-VIS-054
 */
static void picture_done(vis_app_t *a)
{
    vis_sense_t *s = &a->sense;
    const vis_pipe_t *p = &s->pipe;
    azos_u8 out = p->outcome;
    azos_u8 e;
    s->in_work = AZOS_FALSE;
    for (e = 0u; (e < (azos_u8)HAL_VIS_EYES) && p->pair; e++) {
        vis_check_update(&s->cam[e], p->cam[e] == 0u);
        VIS_FAULT_IF(a->os, &s->flt[e], VIS_FLT_CAM_FROZEN, e, !s->cam[e].ok && ((p->cam[e] & (azos_u8)VIS_CAM_FROZEN) != 0u));
        VIS_FAULT_IF(a->os, &s->flt[e], VIS_FLT_CAM_FLAT, e, !s->cam[e].ok && ((p->cam[e] & (azos_u8)VIS_CAM_FLAT) != 0u));
    }
    if (p->aligned) {
        azos_u32 detail = ((azos_u32)p->align.off * VIS_ALIGN_DETAIL_SCALE) + (azos_u32)p->align.tested;
        azos_bool bad = p->cam_out == (azos_u8)VIS_OUT_ALIGN;
        vis_check_update(&s->align, !bad);
        VIS_FAULT_IF(a->os, &s->flt[0], VIS_FLT_ALIGN, detail, !s->align.ok && bad);
    }
    if (p->lchk_done) {
        const vis_lid_stats_t *st = &p->lid.st;
        vis_check_update(&s->lid, (p->lchk == 0u) && (s->work_bit == 0u));
        VIS_FAULT_IF(a->os, &s->flt[0], VIS_FLT_LID_FROZEN, st->echoes, !s->lid.ok && ((p->lchk & (azos_u8)VIS_LCHK_FROZEN) != 0u));
        VIS_FAULT_IF(a->os, &s->flt[0], VIS_FLT_LID_BLOOM, percent(st->sat, st->echoes),
                     !s->lid.ok && ((p->lchk & (azos_u8)VIS_LCHK_BLOOM) != 0u));
        VIS_FAULT_IF(a->os, &s->flt[0], VIS_FLT_LID_BLIND, percent(st->window, HAL_VIS_LID_BEAMS),
                     !s->lid.ok && ((p->lchk & (azos_u8)VIS_LCHK_BLIND) != 0u));
        VIS_FAULT_IF(a->os, &s->flt[0], VIS_FLT_LID_BIT, s->work_bit, !s->lid.ok && (s->work_bit != 0u));
    }
    if (out == (azos_u8)VIS_OUT_NOFIX) {
        VIS_FAULT_IF(a->os, &s->flt[0], VIS_FLT_NAV_LOST, s->fix_why, AZOS_TRUE);
    } else if (out == (azos_u8)VIS_OUT_MAPPED) {
        azos_bool more = AZOS_FALSE;
        VIS_FAULT_IF(a->os, &s->flt[0], VIS_FLT_NAV_LOST, 0, AZOS_FALSE);
        s->msg.n = vis_obst_take(&p->map, s->msg.obst, &more);
        s->msg.more = more ? 1u : 0u;
        s->msg.seq = s->work_seq;
        s->msg.t_us = s->work_t;
        s->msg.used = (azos_u8)((p->cams_done ? (azos_u32)VIS_USED_CAMS : 0u) | (p->lid_use ? (azos_u32)VIS_USED_LIDAR : 0u));
        s->msg.pictures++;
    } else {
        /* stopped by a check or while the map is emptied: the obstacles stay those of the last picture */
    }
    s->msg.outcome = out;
    s->msg.units = (azos_u16)((p->units_last > (azos_u32)AZOS_U16_MAX) ? AZOS_U16_MAX : p->units_last);
}

/**
 * @brief Start the pipeline on an exposure: a picture pair, a lidar scan or both.
 *
 * @llr LLR-VIS-APP-013 start_exposure shall find the navigation at the exposure (the left
 *      picture's, or the scan's without a pair) (vis_nav_at) and the fix from it (vis_nav_choose),
 *      keeping why there is none (VIS_NAV_OLD when the history has no reading round the
 *      exposure); with a pair, count as dropped the pairs between the last pair taken and this one
 *      and keep its frame counter as the last taken; with a scan, keep its scan counter as the
 *      last taken and its built-in test result; keep the frame counter (the pair's, else the
 *      scan's) and the exposure; start the pipeline on them with that fix (vis_pipe_start_with),
 *      the cameras used unless the lidar is usable and a camera's picture check is bad (held over
 *      VIS_CHK_BAD_N bad and VIS_CHK_GOOD_N good pictures: the hysteresis of the hand-over), the
 *      lidar trusted when its check is good and the scan's built-in test passed; and take a
 *      picture as in work when the pipeline started.
 * @trace HLR-VIS-002, HLR-VIS-003, HLR-VIS-051, HLR-VIS-057
 */
static void start_exposure(vis_app_t *a, const hal_vis_frame_t *f, const hal_vis_scan_t *sc, azos_u64 now)
{
    vis_sense_t *s = &a->sense;
    vis_nav_sample_t ns;
    vis_fix_t fix;
    azos_u64 t = (f != NULL) ? f[HAL_VIS_LEFT].t_us : sc->t_us;
    azos_bool use_cams = !(lidar_ok(s, now) && !(s->cam[HAL_VIS_LEFT].ok && s->cam[HAL_VIS_RIGHT].ok));
    azos_bool trust = AZOS_FALSE;
    if (vis_nav_at(s->ring, s->ring_at, s->ring_n, t, &ns)) {
        s->fix_why = (azos_u8)vis_nav_choose(ns.nav, &fix);
    } else {
        (void)memset(&fix, 0, sizeof(fix));
        s->fix_why = (azos_u8)VIS_NAV_OLD;
    }
    if (f != NULL) {
        if ((s->last_seq != 0u) && (f[HAL_VIS_LEFT].seq > (s->last_seq + 1u))) {
            s->msg.dropped += f[HAL_VIS_LEFT].seq - s->last_seq - 1u;
        }
        s->last_seq = f[HAL_VIS_LEFT].seq;
        s->work_seq = f[HAL_VIS_LEFT].seq;
    } else {
        s->work_seq = sc->seq;
    }
    if (sc != NULL) {
        s->lid_taken = sc->seq;
        s->work_bit = sc->bit;
        trust = s->lid.ok && (sc->bit == 0u);
    }
    s->work_t = t;
    vis_pipe_start_with(&s->pipe, (f != NULL) ? f[HAL_VIS_LEFT].px : NULL, (f != NULL) ? f[HAL_VIS_RIGHT].px : NULL,
                        (sc != NULL) ? sc->beam : NULL, use_cams, trust, &fix);
    s->in_work = s->pipe.stage != (azos_u8)VIS_ST_IDLE;
}

/**
 * @brief Look for new pictures.
 *
 * @llr LLR-VIS-APP-014 cams_read shall read both cameras' newest pictures (a refusal or no pixels:
 *      none) and note the time now for a camera whose frame counter changed; for a new left
 *      picture, take its exposure time times gain as the light (vis_hyst_step: low once at least
 *      VIS_LIGHT_LOW_EG for VIS_LIGHT_LOW_US, good once at most VIS_LIGHT_DAY_EG for
 *      VIS_LIGHT_DAY_US); record VIS_FLT_CAM_LOST (detail: the camera) while a camera's last new
 *      picture (or the start of the partition) is more than VIS_CAM_TIMEOUT_US old; when both
 *      cameras gave a picture newer than the last pair taken, record VIS_FLT_CAM_PAIR (detail:
 *      right less left frame counter) while their frame counters differ; and return true (a new
 *      pair) when they are the same and the calibrations were accepted.
 * @trace HLR-VIS-002, HLR-VIS-011, HLR-VIS-056
 */
static azos_bool cams_read(vis_app_t *a, azos_u64 now, hal_vis_frame_t f[HAL_VIS_EYES])
{
    vis_sense_t *s = &a->sense;
    azos_bool got[HAL_VIS_EYES];
    azos_bool pair = AZOS_FALSE;
    azos_u8 e;
    for (e = 0u; e < (azos_u8)HAL_VIS_EYES; e++) {
        got[e] = (a->hal->ops->frame_read(a->hal->ctx, e, &f[e]) == HAL_OK) && (f[e].px != NULL);
        if (got[e] && (f[e].seq != s->cam_seq[e])) {
            s->cam_seq[e] = f[e].seq;
            s->cam_t[e] = now;
            if (e == (azos_u8)HAL_VIS_LEFT) {
                s->eg = f[e].exp_ms * f[e].gain;
                vis_hyst_step(&s->low, s->eg >= VIS_LIGHT_LOW_EG, s->eg <= VIS_LIGHT_DAY_EG, now, VIS_LIGHT_LOW_US, VIS_LIGHT_DAY_US);
            }
        }
        VIS_FAULT_IF(a->os, &s->flt[e], VIS_FLT_CAM_LOST, e, (now - s->cam_t[e]) > (azos_u64)VIS_CAM_TIMEOUT_US);
    }
    if (got[HAL_VIS_LEFT] && got[HAL_VIS_RIGHT] && (f[HAL_VIS_LEFT].seq != s->last_seq) && (f[HAL_VIS_RIGHT].seq != s->last_seq)) {
        azos_bool same = f[HAL_VIS_LEFT].seq == f[HAL_VIS_RIGHT].seq;
        VIS_FAULT_IF(a->os, &s->flt[0], VIS_FLT_CAM_PAIR, (azos_s32)(f[HAL_VIS_RIGHT].seq - f[HAL_VIS_LEFT].seq), !same);
        pair = same && s->ready;
    }
    return pair;
}

/**
 * @brief Look for a new lidar scan.
 *
 * @llr LLR-VIS-APP-029 lid_read_all shall, when the lidar's calibration was accepted, read its
 *      newest scan (a refusal or no beams: none); for a scan whose counter changed, note its
 *      counter, the time now, its frame sync and its built-in test result, work out the reach of
 *      the reference wire from its extinction and background (vis_lid_reach) and step the short
 *      reach (vis_hyst_step: short once below VIS_REACH_SHORT_M for VIS_REACH_SHORT_US, long
 *      enough once at least VIS_REACH_OK_M for VIS_REACH_OK_US), recording VIS_FLT_LID_REACH
 *      (detail: the reach, m) while it is short; record VIS_FLT_LID_LOST (detail: 1 when a scan
 *      ever came) while the last new scan (or the start of the partition) is more than
 *      VIS_LID_TIMEOUT_US old; and return true (a new scan) when the scan read is newer than the
 *      last scan taken.
 * @trace HLR-VIS-051, HLR-VIS-054, HLR-VIS-055
 */
static azos_bool lid_read_all(vis_app_t *a, azos_u64 now, hal_vis_scan_t *sc)
{
    vis_sense_t *s = &a->sense;
    azos_bool got = AZOS_FALSE;
    if (s->lid_ready) {
        got = (a->hal->ops->lid_read(a->hal->ctx, sc) == HAL_OK) && (sc->beam != NULL);
        if (got && (sc->seq != s->lid_seq)) {
            s->lid_seq = sc->seq;
            s->lid_t = now;
            s->lid_exp = sc->t_us;
            s->lid_bit = sc->bit;
            s->reach = vis_lid_reach(&s->pipe.lid.cal, sc->sigma, sc->bg);
            vis_hyst_step(&s->shrt, s->reach < VIS_REACH_SHORT_M, s->reach >= VIS_REACH_OK_M, now, VIS_REACH_SHORT_US,
                          VIS_REACH_OK_US);
        }
        VIS_FAULT_IF(a->os, &s->flt[0], VIS_FLT_LID_REACH, s->reach, s->shrt.on);
        VIS_FAULT_IF(a->os, &s->flt[0], VIS_FLT_LID_LOST, (s->lid_seq != 0u) ? 1u : 0u,
                     (now - s->lid_t) > (azos_u64)VIS_LID_TIMEOUT_US);
    }
    return got && (sc->seq != s->lid_taken);
}

/**
 * @brief Start the pipeline on what came, the two sensors of one frame sync together.
 *
 * @llr LLR-VIS-APP-030 exposure_pick shall, when no picture is in work: start on the pair and the
 *      scan together (start_exposure) when both are new with the same exposure time; else start
 *      on a new pair alone once its scan cannot come (the lidar not usable, or the pair came
 *      VIS_SYNC_WAIT_US ago or more), passing over a new scan older than it; else start on a new
 *      scan alone once its pair cannot come (a camera's last new picture more than
 *      VIS_CAM_TIMEOUT_US old, or the scan came VIS_SYNC_WAIT_US ago or more).
 * @trace HLR-VIS-051
 */
static void exposure_pick(vis_app_t *a, azos_u64 now, const hal_vis_frame_t f[HAL_VIS_EYES], azos_bool pair, const hal_vis_scan_t *sc,
                          azos_bool scan)
{
    vis_sense_t *s = &a->sense;
    if (!s->in_work) {
        azos_bool same = pair && scan && (sc->t_us == f[HAL_VIS_LEFT].t_us);
        azos_bool cams_alive = ((now - s->cam_t[HAL_VIS_LEFT]) <= (azos_u64)VIS_CAM_TIMEOUT_US) &&
                               ((now - s->cam_t[HAL_VIS_RIGHT]) <= (azos_u64)VIS_CAM_TIMEOUT_US) && s->ready;
        if (same) {
            start_exposure(a, f, sc, now);
        } else if (pair && (!lidar_ok(s, now) || ((now - s->cam_t[HAL_VIS_LEFT]) >= (azos_u64)VIS_SYNC_WAIT_US))) {
            if (scan && (sc->t_us < f[HAL_VIS_LEFT].t_us)) {
                s->lid_taken = sc->seq;
            }
            start_exposure(a, f, NULL, now);
        } else if (!pair && scan && (!cams_alive || ((now - s->lid_t) >= (azos_u64)VIS_SYNC_WAIT_US))) {
            start_exposure(a, NULL, sc, now);
        } else {
            /* wait for the other sensor of the frame sync */
        }
    }
}

/**
 * @brief Publish the state of the sensing partition.
 *
 * @llr LLR-VIS-APP-015 publish shall set in the message the bit of each camera whose check is
 *      good, that gave a picture and whose last new picture is at most VIS_CAM_TIMEOUT_US old; the
 *      alignment bit when the calibrations were accepted and the alignment check is good; the
 *      navigation bit when the navigation is usable; the lidar bit when the lidar is usable
 *      (lidar_ok) and its reach is not short; count the message and write it to the port
 *      VIS_PORT_SENSE, recording VIS_FLT_PORT (detail: the status) while the write fails.
 * @trace HLR-VIS-041, HLR-VIS-005, HLR-VIS-058
 */
static void publish(vis_app_t *a, azos_u64 now)
{
    vis_sense_t *s = &a->sense;
    azos_u8 st = 0u;
    azos_status_t w;
    azos_u8 e;
    for (e = 0u; e < (azos_u8)HAL_VIS_EYES; e++) {
        if (s->cam[e].ok && (s->cam_seq[e] != 0u) && ((now - s->cam_t[e]) <= (azos_u64)VIS_CAM_TIMEOUT_US)) {
            st = (azos_u8)(st | (azos_u8)((azos_u32)HAL_VIS_ST_CAM_L << e));
        }
    }
    if (s->ready && s->align.ok) {
        st = (azos_u8)(st | (azos_u8)HAL_VIS_ST_ALIGN);
    }
    if (s->nav_ok != 0u) {
        st = (azos_u8)(st | (azos_u8)HAL_VIS_ST_NAV);
    }
    if (lidar_ok(s, now) && !s->shrt.on) {
        st = (azos_u8)(st | (azos_u8)HAL_VIS_ST_LIDAR);
    }
    s->msg.status = st;
    s->msg.beat++;
    w = azos_sampling_write(a->os, (azos_u8)VIS_PORT_SENSE, &s->msg, (azos_u16)sizeof(s->msg));
    VIS_FAULT_IF(a->os, &s->flt[0], VIS_FLT_PORT, w, w != AZOS_OK);
}

/**
 * @brief Process "input" of partition SENSE (tick 0 of every minor frame).
 *
 * @llr LLR-VIS-APP-016 proc_input shall read the navigation (nav_read_all); when a picture was in
 *      work and the pipeline is idle, finish it (picture_done); look for new pictures (cams_read)
 *      and a new scan (lid_read_all); start on what came (exposure_pick); and publish the state
 *      (publish), all with the AZOS time now.
 * @trace HLR-VIS-001, HLR-VIS-003, HLR-VIS-011, HLR-VIS-051
 */
static void proc_input(void *arg)
{
    vis_app_t *a = (vis_app_t *)arg;
    vis_sense_t *s = &a->sense;
    azos_u64 now = azos_time_us(a->os);
    hal_vis_frame_t f[HAL_VIS_EYES];
    hal_vis_scan_t sc;
    azos_bool pair;
    azos_bool scan;
    nav_read_all(a, now);
    if (s->in_work && (s->pipe.stage == (azos_u8)VIS_ST_IDLE)) {
        picture_done(a);
    }
    (void)memset(f, 0, sizeof(f));
    (void)memset(&sc, 0, sizeof(sc));
    pair = cams_read(a, now, f);
    scan = lid_read_all(a, now, &sc);
    exposure_pick(a, now, f, pair, &sc, scan);
    publish(a, now);
}

/**
 * @brief Process "step 1" to "step 8" of partition SENSE (ticks 1 to 8 of every minor frame).
 *
 * @llr LLR-VIS-APP-017 proc_step shall do one release of the pipeline's work (vis_pipe_step).
 * @trace HLR-VIS-001, HLR-VIS-002
 */
static void proc_step(void *arg)
{
    vis_app_t *a = (vis_app_t *)arg;
    (void)vis_pipe_step(&a->sense.pipe);
}

/**
 * @brief Build the report from the sensing partition's message.
 *
 * @llr LLR-VIS-APP-018 vis_report_build shall clear the report and set: the layout version
 *      HAL_VIS_RPT_VERSION; the message counter; the message's frame counter, its exposure in ms
 *      (the AZOS time divided by VIS_US_PER_MS, modulo 2^32) and the time from it to now in ms,
 *      not above AZOS_U16_MAX (AZOS_U16_MAX when there is no frame counter or the exposure is
 *      after now); the message's camera, alignment, navigation and lidar bits when it is fresh
 *      (none otherwise); HAL_VIS_ST_PACE when it is fresh, has a frame counter and the time from
 *      the exposure is at most VIS_PACE_MAX_US; HAL_VIS_ST_VALID when the navigation and pace bits
 *      are set and either both camera bits and the alignment bit or the lidar bit;
 *      HAL_VIS_ST_MORE when the message says so; the message's obstacles (at most
 *      HAL_VIS_OBST_MAX); and the CRC (vis_icd_crc).
 * @trace HLR-VIS-040, HLR-VIS-041, HLR-VIS-043, HLR-VIS-058
 */
void vis_report_build(const vis_msg_sense_t *s, azos_bool fresh, azos_u64 now_us, azos_u32 count, hal_vis_report_t *r)
{
    azos_u64 age_us = AZOS_U32_MAX;
    azos_u8 st = 0u;
    azos_u8 n = (s->n > (azos_u8)HAL_VIS_OBST_MAX) ? (azos_u8)HAL_VIS_OBST_MAX : s->n;
    azos_u64 age_ms;
    (void)memset(r, 0, sizeof(*r));
    r->version = (azos_u8)HAL_VIS_RPT_VERSION;
    r->count = count;
    r->seq = s->seq;
    r->t_ms = (azos_u32)((s->t_us / VIS_US_PER_MS) & AZOS_U32_MAX);
    if ((s->seq != 0u) && (now_us >= s->t_us)) {
        age_us = now_us - s->t_us;
    }
    age_ms = age_us / VIS_US_PER_MS;
    r->age_ms = (azos_u16)((age_ms > AZOS_U16_MAX) ? AZOS_U16_MAX : age_ms);
    if (fresh) {
        st = (azos_u8)(s->status & ST_SENSE);
        if ((s->seq != 0u) && (age_us <= (azos_u64)VIS_PACE_MAX_US)) {
            st = (azos_u8)(st | (azos_u8)HAL_VIS_ST_PACE);
        }
    }
    if (((st & ST_BASE) == ST_BASE) && (((st & ST_CAMS) == ST_CAMS) || ((st & (azos_u8)HAL_VIS_ST_LIDAR) != 0u))) {
        st = (azos_u8)(st | (azos_u8)HAL_VIS_ST_VALID);
    }
    if (s->more != 0u) {
        st = (azos_u8)(st | (azos_u8)HAL_VIS_ST_MORE);
    }
    r->status = st;
    r->n = n;
    (void)memcpy(r->obst, s->obst, (azos_size)n * sizeof(r->obst[0]));
    r->crc = vis_icd_crc(r);
}

/**
 * @brief Process "report" of partition REPORT (tick 9 of the first minor frame of every major frame).
 *
 * @llr LLR-VIS-APP-019 proc_report shall read the port VIS_PORT_SENSE, taking the message as
 *      fresh only when the read succeeds with the message's length, keeping a stale message as it
 *      is and an absent one as zeros, and recording VIS_FLT_PORT (detail: the status) while the
 *      read fails otherwise; build the report with the next message counter (vis_report_build);
 *      record VIS_FLT_PACE (detail: the report's age) while the report lacks HAL_VIS_ST_PACE and
 *      either the message is stale or it had a frame counter; serialise the report
 *      (vis_icd_encode), recording VIS_FLT_ENCODE (detail: the count) while that gives nothing;
 *      and send it to every lane (link_send), counting the reports each link took and recording
 *      VIS_FLT_LINK (detail: the lane) while a link refuses.
 * @trace HLR-VIS-001, HLR-VIS-040, HLR-VIS-042, HLR-VIS-043, HLR-VIS-005
 */
static void proc_report(void *arg)
{
    vis_app_t *a = (vis_app_t *)arg;
    vis_out_t *o = &a->out;
    vis_msg_sense_t m;
    azos_u16 len = 0u;
    azos_u32 age = 0u;
    azos_u64 now = azos_time_us(a->os);
    azos_status_t st = azos_sampling_read(a->os, (azos_u8)VIS_PORT_SENSE, &m, (azos_u16)sizeof(m), &len, &age);
    azos_bool fresh = (st == AZOS_OK) && (len == (azos_u16)sizeof(m));
    azos_bool stale = st == AZOS_E_STALE;
    azos_u8 lane;
    VIS_FAULT_IF(a->os, &o->flt[0], VIS_FLT_PORT, st, !fresh && !stale && (st != AZOS_E_EMPTY));
    if (!fresh && !stale) {
        (void)memset(&m, 0, sizeof(m));
    }
    o->count++;
    vis_report_build(&m, fresh, now, o->count, &o->rpt);
    VIS_FAULT_IF(a->os, &o->flt[0], VIS_FLT_PACE, o->rpt.age_ms,
                 ((o->rpt.status & (azos_u8)HAL_VIS_ST_PACE) == 0u) && (stale || (m.seq != 0u)));
    o->len = vis_icd_encode(&o->rpt, o->wire, (azos_u16)sizeof(o->wire));
    VIS_FAULT_IF(a->os, &o->flt[0], VIS_FLT_ENCODE, o->rpt.n, o->len == 0u);
    for (lane = 0u; (lane < (azos_u8)HAL_LANES) && (o->len != 0u); lane++) {
        azos_bool took = a->hal->ops->link_send(a->hal->ctx, lane, o->wire, o->len) == HAL_OK;
        o->sent[lane] = took ? (o->sent[lane] + 1u) : o->sent[lane];
        VIS_FAULT_IF(a->os, &o->flt[lane], VIS_FLT_LINK, lane, !took);
    }
}

/**
 * @brief Start of partition SENSE (cold or warm).
 *
 * @llr LLR-VIS-APP-020 sense_init shall clear the partition's data; read both calibrations,
 *      recording VIS_FLT_CALIB (detail: the camera) for one the HAL refuses; initialise the
 *      pipeline with them (zeros for one not read) and take them as accepted when both were read
 *      and it accepts them, recording VIS_FLT_CALIB (detail: VIS_CALIB_REJECTED) when both were
 *      read and it does not; read the lidar's calibration, recording VIS_FLT_LID_CALIB (detail 0)
 *      when the HAL refuses it, and fit the lidar (vis_pipe_lidar) when it was read, taking it as
 *      accepted when the pipeline accepts it and recording VIS_FLT_LID_CALIB (detail 1)
 *      otherwise; and take the time now as the time of each camera's last picture and of the
 *      lidar's last scan (so that a sensor is lost only its timeout after the start).
 * @trace HLR-VIS-001, HLR-VIS-010, HLR-VIS-050
 */
static void sense_init(void *arg, azos_start_t start)
{
    vis_app_t *a = (vis_app_t *)arg;
    vis_sense_t *s = &a->sense;
    hal_vis_calib_t cal[HAL_VIS_EYES];
    hal_vis_lid_cal_t lc;
    azos_bool read = AZOS_TRUE;
    azos_bool ok;
    azos_u64 now = azos_time_us(a->os);
    azos_u8 e;
    (void)start;
    (void)memset(s, 0, sizeof(*s));
    (void)memset(cal, 0, sizeof(cal));
    (void)memset(&lc, 0, sizeof(lc));
    for (e = 0u; e < (azos_u8)HAL_VIS_EYES; e++) {
        if (a->hal->ops->calib_read(a->hal->ctx, e, &cal[e]) != HAL_OK) {
            read = AZOS_FALSE;
            (void)memset(&cal[e], 0, sizeof(cal[e]));
            VIS_FAULT_IF(a->os, &s->flt[e], VIS_FLT_CALIB, e, AZOS_TRUE);
        }
        s->cam_t[e] = now;
    }
    ok = vis_pipe_init(&s->pipe, cal);
    s->ready = read && ok;
    VIS_FAULT_IF(a->os, &s->flt[0], VIS_FLT_CALIB, VIS_CALIB_REJECTED, read && !ok);
    if (a->hal->ops->lid_calib_read(a->hal->ctx, &lc) != HAL_OK) {
        VIS_FAULT_IF(a->os, &s->flt[0], VIS_FLT_LID_CALIB, 0u, AZOS_TRUE);
    } else {
        s->lid_ready = vis_pipe_lidar(&s->pipe, &lc);
        VIS_FAULT_IF(a->os, &s->flt[0], VIS_FLT_LID_CALIB, 1u, !s->lid_ready);
    }
    s->lid_t = now;
}

/**
 * @brief Start of partition REPORT (cold or warm).
 *
 * @llr LLR-VIS-APP-021 report_init shall clear the partition's data (the message counter starts
 *      again from 0).
 * @trace HLR-VIS-001
 */
static void report_init(void *arg, azos_start_t start)
{
    vis_app_t *a = (vis_app_t *)arg;
    (void)start;
    (void)memset(&a->out, 0, sizeof(a->out));
}

/**
 * @brief Fill one schedule-table entry.
 *
 * @llr LLR-VIS-APP-022 set_proc shall fill a process entry with the given name, partition, entry
 *      point, minor mask, tick, budget and criticality, the application as argument, released
 *      every major frame, with a stack budget of VIS_STACK_BYTES.
 * @trace HLR-VIS-001
 */
static void set_proc(vis_app_t *a, azos_u8 idx, const azos_char *name, azos_u8 part, azos_process_fn fn,
                     azos_u16 mask, azos_u8 tick, azos_u32 budget, azos_bool critical)
{
    azos_process_cfg_t *p = &a->procs[idx];
    p->name = name;
    p->partition = part;
    p->entry = fn;
    p->arg = a;
    p->minor_mask = mask;
    p->tick = tick;
    p->major_period = 1u;
    p->major_phase = 0u;
    p->budget_us = budget;
    p->critical = critical;
    p->stack_bytes = VIS_STACK_BYTES;
}

/** Names of the step processes. */
static const azos_char *const k_step_names[VIS_STEPS] = {
    "step1", "step2", "step3", "step4", "step5", "step6", "step7", "step8"
};

/**
 * @brief Build the vision computer's AZOS configuration and initialise AZOS with it.
 *
 * @llr LLR-VIS-APP-023 vis_app_init shall return AZOS_E_PARAM for a NULL argument or HAL
 *      operations table.
 * @llr LLR-VIS-APP-024 vis_app_init shall clear the application, keep the HAL and the AZOS
 *      instance, and configure: partition SENSE (DAL C, ticks VIS_P0_TICKS, start sense_init) and
 *      REPORT (DAL C, ticks VIS_P1_TICKS, start report_init), both with the rules k_part_hm; the
 *      input process (SENSE, tick VIS_TICK_INPUT, every minor frame, budget VIS_BUDGET_INPUT_US,
 *      critical); VIS_STEPS step processes (SENSE, ticks VIS_TICK_STEP_FIRST and up, every minor
 *      frame, budget VIS_BUDGET_STEP_US); the report process (REPORT, tick VIS_TICK_REPORT, first
 *      minor frame, budget VIS_BUDGET_REPORT_US, critical); the sampling port VIS_PORT_SENSE from
 *      SENSE to REPORT of the message's size, refresh VIS_REFRESH_SENSE_US; each partition's data
 *      as a region only it may access; the module rules k_module_hm; format AZOS_CONFIG_FORMAT,
 *      part number "AZOS-VIS-CFG"; every CBIT test; module identity VIS_MODULE_ID; the vision
 *      fault catalogue; and fault authority for both partitions (fault_edge releases the codes
 *      it records).
 * @llr LLR-VIS-APP-025 vis_app_init shall return the result of azos_init with this
 *      configuration.
 * @trace HLR-VIS-001, HLR-VIS-005
 */
azos_status_t vis_app_init(vis_app_t *a, azos_t *os, const azos_port_t *port, const hal_vis_t *hal)
{
    azos_status_t st;
    if ((a == NULL) || (os == NULL) || (port == NULL) || (hal == NULL) || (hal->ops == NULL)) {
        /* no AZOS instance is initialised yet, so there is no fault log to write: the start-up
         * code that called this halts the unit on the status (sim/vision_unit.c) */
        st = AZOS_E_PARAM; /* rules: allow FAULT -- no fault log exists before azos_init */
    } else {
        azos_u8 k;
        (void)memset(a, 0, sizeof(*a));
        a->hal = hal;
        a->os = os;
        a->parts[VIS_PART_SENSE] = (azos_partition_cfg_t){ "SENSE", 'C', VIS_P0_TICKS, sense_init, a, k_part_hm };
        a->parts[VIS_PART_REPORT] = (azos_partition_cfg_t){ "REPORT", 'C', VIS_P1_TICKS, report_init, a, k_part_hm };
        set_proc(a, VIS_PROC_INPUT, "input", VIS_PART_SENSE, proc_input, ALL_MINORS, VIS_TICK_INPUT, VIS_BUDGET_INPUT_US, AZOS_TRUE);
        for (k = 0u; k < (azos_u8)VIS_STEPS; k++) {
            set_proc(a, (azos_u8)(VIS_PROC_STEP_FIRST + k), k_step_names[k], VIS_PART_SENSE, proc_step, ALL_MINORS,
                     (azos_u8)(VIS_TICK_STEP_FIRST + k), VIS_BUDGET_STEP_US, AZOS_FALSE);
        }
        set_proc(a, VIS_PROC_REPORT, "report", VIS_PART_REPORT, proc_report, MAJOR, VIS_TICK_REPORT, VIS_BUDGET_REPORT_US, AZOS_TRUE);
        a->ports[VIS_PORT_SENSE] = (azos_port_cfg_t){ "sense", AZOS_PORT_SAMPLING, VIS_PART_SENSE, VIS_PART_REPORT,
                                                      (azos_u16)sizeof(vis_msg_sense_t), 0u, VIS_REFRESH_SENSE_US };
        a->regions[VIS_PART_SENSE] = (azos_region_cfg_t){ "sense", &a->sense, (azos_u32)sizeof(a->sense), VIS_PART_SENSE, 0u };
        a->regions[VIS_PART_REPORT] = (azos_region_cfg_t){ "report", &a->out, (azos_u32)sizeof(a->out), VIS_PART_REPORT, 0u };
        a->cfg.partitions = a->parts;
        a->cfg.n_partitions = VIS_PART_COUNT;
        a->cfg.processes = a->procs;
        a->cfg.n_processes = VIS_PROC_COUNT;
        a->cfg.ports = a->ports;
        a->cfg.n_ports = VIS_PORT_COUNT;
        a->cfg.module_hm = k_module_hm;
        a->cfg.format = AZOS_CONFIG_FORMAT;
        a->cfg.ident = "AZOS-VIS-CFG";
        a->cfg.regions = a->regions;
        a->cfg.n_regions = VIS_PART_COUNT;
        a->cfg.cbit = AZOS_CBIT_MASK_ALL;
        a->cfg.module_id = VIS_MODULE_ID;
        a->cfg.faults = vis_fault_catalogue(&a->cfg.n_faults);
        a->cfg.fault_authority = (azos_u16)((1u << VIS_PART_SENSE) | (1u << VIS_PART_REPORT));
        st = azos_init(os, &a->cfg, port);
    }
    return st;
}
