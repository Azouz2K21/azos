/**
 * @file fcs_nav.c
 * @brief Navigation: attitude, velocity, position, altitude, vertical speed and height from
 *        complementary filters (inertial + GNSS, barometric back-up); air data (true airspeed,
 *        outside air temperature, density altitude), wind, magnetic heading, and the airspeed,
 *        barometric and heading reliability monitors. Design: docs/design/noise-models.md.
 */
#include <math.h>

#include "fcs_ccdl_params.h"
#include "fcs_geo.h"
#include "fcs_internal.h"
#include "fcs_util.h"
#include "fcs_util_params.h"

/**
 * @brief Vertical acceleration (up) from body specific force and attitude.
 *
 * @llr LLR-FCS-NAV-001 The vertical acceleration shall be the earth-down component of the body
 *      specific force, rotated by roll and pitch, plus gravity, with the sign changed to up.
 * @trace HLR-FCS-022
 */
static azos_f32 accel_up(const hal_imu_t *imu, azos_f32 phi, azos_f32 theta)
{
    azos_f32 sphi = sinf(phi);
    azos_f32 cphi = cosf(phi);
    azos_f32 sth = sinf(theta);
    azos_f32 cth = cosf(theta);
    azos_f32 f_down = (-sth * imu->ax) + (sphi * cth * imu->ay) + (cphi * cth * imu->az);
    return -(f_down + FCS_G);
}

/**
 * @brief Horizontal (north, east) acceleration from body specific force and attitude.
 *
 * @llr LLR-FCS-NAV-101 The north and east accelerations shall be the north and east components
 *      of the body specific force rotated by the body-to-earth direction cosine matrix of roll,
 *      pitch and heading (yaw-pitch-roll order).
 * @trace HLR-FCS-114
 */
static void accel_ne(const hal_imu_t *imu, azos_f32 phi, azos_f32 theta, azos_f32 psi, azos_f32 *an, azos_f32 *ae)
{
    azos_f32 sf = sinf(phi);
    azos_f32 cf = cosf(phi);
    azos_f32 st = sinf(theta);
    azos_f32 ct = cosf(theta);
    azos_f32 sp = sinf(psi);
    azos_f32 cp = cosf(psi);
    *an = (ct * cp * imu->ax) + (((sf * st * cp) - (cf * sp)) * imu->ay) +
          (((cf * st * cp) + (sf * sp)) * imu->az);
    *ae = (ct * sp * imu->ax) + (((sf * st * sp) + (cf * cp)) * imu->ay) +
          (((cf * st * sp) - (sf * cp)) * imu->az);
}

/**
 * @brief Persistence of a reliability declaration.
 *
 * @llr LLR-FCS-NAV-102 A declaration shall be set when its condition has held for the set count
 *      of consecutive frames and cleared when the condition has been absent for FNP_CLEAR_PERSIST
 *      consecutive frames; frames in which the check is not possible shall reset both counts and
 *      keep the declaration.
 * @trace HLR-FCS-115, HLR-FCS-116, HLR-FCS-117
 */
static azos_bool declare(azos_u16 *bad_n, azos_u16 *ok_n, azos_bool checked, azos_bool bad, azos_bool decl, azos_u32 set_n)
{
    azos_bool out = decl;
    if (!checked) {
        *bad_n = 0u;
        *ok_n = 0u;
    } else if (bad) {
        *ok_n = 0u;
        if (*bad_n < UINT16_MAX) {
            (*bad_n)++;
        }
        if ((azos_u32)*bad_n >= set_n) {
            out = true;
        }
    } else {
        *bad_n = 0u;
        if (*ok_n < UINT16_MAX) {
            (*ok_n)++;
        }
        if ((azos_u32)*ok_n >= FNP_CLEAR_PERSIST) {
            out = false;
        }
    }
    return out;
}

/**
 * @brief Set the horizontal filter to the GNSS solution and fill its history.
 *
 * @llr LLR-FCS-NAV-103 A horizontal filter reset shall set the velocity and position estimates
 *      and every delayed estimate to the voted GNSS velocity and position (metres north and east
 *      of the navigation anchor), and restart the settling count.
 * @trace HLR-FCS-114, HLR-FCS-118
 */
static void horiz_reset(fcs_navf_t *f, const fcs_voted_t *v)
{
    const hal_gnss_t *g = &v->gnss;
    azos_u8 i;
    f->vn = g->vel_n;
    f->ve = g->vel_e;
    f->pn = v->gnss_n;
    f->pe = v->gnss_e;
    for (i = 0u; i < FNP_DELAY; i++) {
        f->h_vn[i] = f->vn;
        f->h_ve[i] = f->ve;
        f->h_pn[i] = f->pn;
        f->h_pe[i] = f->pe;
    }
    f->h_init = true;
    f->reject_n = 0u;
    f->coast_n = 0u;
    f->settle_n = 0u;
}

/**
 * @brief Give the navigation anchor its first position.
 *
 * @llr LLR-FCS-NAV-250 Without an anchor, fcs_nav_anchor shall take the GNSS position of the
 *      first lane whose message is fresh with the GNSS valid as the anchor, and compute the
 *      metres of a latitude and of a longitude code there (fcs_geo_scale); without such a lane
 *      the anchor shall stay unset with the scales of its present position.
 * @trace HLR-FCS-250
 */
void fcs_nav_anchor(fcs_p0_t *p0)
{
    fcs_navf_t *f = &p0->navf;
    azos_u8 l;
    if (!f->anchor_ok) {
        for (l = 0u; (l < HAL_LANES) && !f->anchor_ok; l++) {
            if (p0->sens_fresh[l] && ((p0->rx_sens[l].valid & (azos_u16)(1u << (azos_u8)SG_GNSS)) != 0u) &&
                fcs_geo_valid(p0->rx_sens[l].gnss.pos)) {
                f->anchor = p0->rx_sens[l].gnss.pos;
                f->anchor_ok = true;
            }
        }
        fcs_geo_scale(f->anchor.lat, &f->kn, &f->ke);
    }
}

/**
 * @brief North and east distance from the estimated position to a position near it.
 *
 * @llr LLR-FCS-NAV-253 fcs_nav_delta shall give the differences of the position's codes from the
 *      navigation anchor's, times the metres of a code there, less the position estimate (north
 *      and east of the anchor): the distance to the position with the part of the estimate
 *      finer than a code.
 * @trace HLR-FCS-250
 */
void fcs_nav_delta(const fcs_p0_t *p0, hal_geo_t to, azos_f32 *dn, azos_f32 *de)
{
    const fcs_navf_t *f = &p0->navf;
    *dn = ((azos_f32)fcs_geo_diff(to.lat, f->anchor.lat) * f->kn) - f->pn;
    *de = ((azos_f32)fcs_geo_diff(to.lon, f->anchor.lon) * f->ke) - f->pe;
}

/**
 * @brief Keep the navigation anchor near the aircraft.
 *
 * @llr LLR-FCS-NAV-251 When the position estimate is more than FNP_ANCHOR_D north, south, east
 *      or west of the anchor, anchor_follow shall move the anchor by the whole number of codes
 *      nearest to the estimate, subtract the metres of that move from the position estimate and
 *      from every delayed position estimate, and compute the metres of a code at the new anchor.
 * @trace HLR-FCS-250
 */
static void anchor_follow(fcs_navf_t *f)
{
    if ((fcs_absf(f->pn) > FNP_ANCHOR_D) || (fcs_absf(f->pe) > FNP_ANCHOR_D)) {
        hal_geo_t to;
        azos_f32 sn;
        azos_f32 se;
        azos_u8 i;
        to.lat = fcs_geo_code(f->anchor.lat, f->pn / f->kn);
        to.lon = fcs_geo_code(f->anchor.lon, f->pe / f->ke);
        sn = (azos_f32)fcs_geo_diff(to.lat, f->anchor.lat) * f->kn;
        se = (azos_f32)fcs_geo_diff(to.lon, f->anchor.lon) * f->ke;
        f->pn -= sn;
        f->pe -= se;
        for (i = 0u; i < FNP_DELAY; i++) {
            f->h_pn[i] -= sn;
            f->h_pe[i] -= se;
        }
        f->anchor = to;
        fcs_geo_scale(f->anchor.lat, &f->kn, &f->ke);
    }
}

/**
 * @brief Horizontal complementary filter: inertial acceleration corrected toward the GNSS.
 *
 * @llr LLR-FCS-NAV-104 The horizontal filter shall start (LLR-FCS-NAV-103) on the first frame
 *      with the GNSS valid. Each later frame the innovations shall be the voted GNSS velocity and
 *      position minus the estimates of FNP_DELAY frames before (GNSS latency compensation); the
 *      velocity shall integrate the north/east acceleration (0 without attitude) plus FNP_KV times
 *      the velocity innovation plus FNP_KPV times the position innovation, and the position the
 *      velocity plus FNP_KP times the position innovation.
 * @llr LLR-FCS-NAV-105 A GNSS sample whose position innovation exceeds FNP_GATE_POS or whose
 *      velocity innovation exceeds FNP_GATE_VEL shall be rejected (innovations taken as 0).
 *      The filter is settled after FNP_SETTLE consecutive frames using the GNSS. Before that, a
 *      rejected sample shall reset the filter to the GNSS (alignment). After that, rejection for
 *      FNP_REJECT_RESET consecutive frames, or an estimate that is not finite or exceeds
 *      FNP_FINITE_MAX, shall reset the filter to the GNSS (when valid; otherwise stop it) and
 *      report NF_RESET for FCP_EVENT_HOLD frames, and rejection for FNP_REJECT_REPORT consecutive
 *      frames shall report NF_GNSS_REJECT.
 * @llr LLR-FCS-NAV-106 Velocity and position shall be valid while the filter runs and the GNSS
 *      has been used within the last FNP_COAST frames (inertial coasting).
 * @llr LLR-FCS-NAV-117 A reset of a running filter to the GNSS shall add the step it makes in the
 *      position estimate to the position-hold reference, so that position hold does not fly the
 *      step.
 * @llr LLR-FCS-NAV-252 The position estimate is in metres north and east of the navigation
 *      anchor. While the filter runs the anchor shall follow the aircraft (anchor_follow), and
 *      the position shall be given as the anchor moved by the estimate divided by the metres of
 *      a code there (WGS-84 position codes), and in metres from the anchor.
 * @trace HLR-FCS-114, HLR-FCS-118, HLR-FCS-250
 */
static void horiz_filter(fcs_p0_t *p0)
{
    fcs_navf_t *f = &p0->navf;
    fcs_nav_t *n = &p0->nav;
    const fcs_voted_t *v = &p0->v;
    azos_bool gnss = v->ok[SG_GNSS];
    azos_f32 pn_old = f->pn;
    azos_f32 pe_old = f->pe;
    azos_bool shifted = false;

    if (!f->h_init) {
        if (gnss) {
            horiz_reset(f, v);
        }
    } else {
        azos_f32 an = 0.0f;
        azos_f32 ae = 0.0f;
        azos_f32 dvn = 0.0f;
        azos_f32 dve = 0.0f;
        azos_f32 dpn = 0.0f;
        azos_f32 dpe = 0.0f;
        azos_bool used = false;
        if (n->att_ok) {
            accel_ne(&v->imu, n->phi, n->theta, n->psi, &an, &ae);
        }
        if (gnss) {
            dvn = v->gnss.vel_n - f->h_vn[f->head];
            dve = v->gnss.vel_e - f->h_ve[f->head];
            dpn = v->gnss_n - f->h_pn[f->head];
            dpe = v->gnss_e - f->h_pe[f->head];
            used = (sqrtf((dpn * dpn) + (dpe * dpe)) <= FNP_GATE_POS) &&
                   (sqrtf((dvn * dvn) + (dve * dve)) <= FNP_GATE_VEL);
        }
        if (used) {
            f->reject_n = 0u;
            f->coast_n = 0u;
            if (f->settle_n < UINT16_MAX) {
                f->settle_n++;
            }
        } else if (gnss && ((azos_u32)f->settle_n < FNP_SETTLE)) {
            horiz_reset(f, v); /* still aligning: take the GNSS */
            shifted = true;
            dvn = 0.0f;
            dve = 0.0f;
            dpn = 0.0f;
            dpe = 0.0f;
        } else {
            dvn = 0.0f;
            dve = 0.0f;
            dpn = 0.0f;
            dpe = 0.0f;
            if (f->coast_n < UINT16_MAX) {
                f->coast_n++;
            }
            if (!gnss) {
                f->reject_n = 0u;
            } else if (f->reject_n < UINT16_MAX) {
                f->reject_n++;
            } else {
                /* saturated */
            }
        }
        f->vn += (an + (FNP_KV * dvn) + (FNP_KPV * dpn)) * FCS_DT;
        f->ve += (ae + (FNP_KV * dve) + (FNP_KPV * dpe)) * FCS_DT;
        f->pn += (f->vn + (FNP_KP * dpn)) * FCS_DT;
        f->pe += (f->ve + (FNP_KP * dpe)) * FCS_DT;
        if ((azos_u32)f->reject_n >= FNP_REJECT_REPORT) {
            f->faults |= NF_GNSS_REJECT;
        }
        if (!fcs_finite(f->vn) || !fcs_finite(f->ve) || !fcs_finite(f->pn) || !fcs_finite(f->pe) ||
            (fcs_absf(f->pn) > FNP_FINITE_MAX) || (fcs_absf(f->pe) > FNP_FINITE_MAX) ||
            ((azos_u32)f->reject_n >= FNP_REJECT_RESET)) {
            f->reset_hold = (azos_u16)FCP_EVENT_HOLD;
            if (gnss) {
                horiz_reset(f, v);
                shifted = fcs_finite(pn_old) && fcs_finite(pe_old);
            } else {
                f->h_init = false;
            }
        }
    }
    if (shifted) {
        p0->pos_ref.lat = fcs_geo_code(p0->pos_ref.lat, (f->pn - pn_old) / f->kn);
        p0->pos_ref.lon = fcs_geo_code(p0->pos_ref.lon, (f->pe - pe_old) / f->ke);
    }
    if (f->h_init) {
        anchor_follow(f);
    }
    if (f->reset_hold > 0u) {
        f->faults |= NF_RESET;
        f->reset_hold--;
    }
    n->vel_ok = f->h_init && ((azos_u32)f->coast_n < FNP_COAST);
    if (n->vel_ok) {
        azos_f32 cps = cosf(n->psi);
        azos_f32 sps = sinf(n->psi);
        n->vn = f->vn;
        n->ve = f->ve;
        n->vd = gnss ? v->gnss.vel_d : -p0->hdot_f;
        n->pos_n = f->pn;
        n->pos_e = f->pe;
        n->pos.lat = fcs_geo_code(f->anchor.lat, f->pn / f->kn);
        n->pos.lon = fcs_geo_code(f->anchor.lon, f->pe / f->ke);
        n->vx = (n->vn * cps) + (n->ve * sps);
        n->vy = (-n->vn * sps) + (n->ve * cps);
        n->gs = sqrtf((n->vn * n->vn) + (n->ve * n->ve));
    }
}

/**
 * @brief Vertical complementary filter with GNSS reference and barometric back-up.
 *
 * @llr LLR-FCS-NAV-004 Altitude and vertical speed shall come from a complementary filter that
 *      integrates the vertical acceleration and corrects toward a reference altitude and vertical
 *      speed with gains FNP_K_ALT and FNP_K_HDOT; with the GNSS valid the reference shall be the
 *      GNSS altitude and vertical speed compared with the estimates of FNP_DELAY frames before;
 *      otherwise, with air data valid and the pressure altitude not declared unreliable, the
 *      pressure altitude minus the barometric bias and (unless declared unreliable) the pressure
 *      vertical speed compared with the current estimates. The filter shall be reset to the
 *      reference on its first valid frame, and again on the first frame with the GNSS valid when
 *      it was started from the pressure altitude without a barometric bias.
 * @llr LLR-FCS-NAV-116 With GNSS valid and the radar-altimeter height valid and below
 *      FNP_RA_AID_MAX, the ground elevation estimate shall start (also after FNP_RA_STALE frames
 *      without such a frame) at the GNSS altitude minus the radar height and then follow it through
 *      a first-order lag of FNP_GROUND_TAU, scaled down by the GNSS ground speed over
 *      FNP_GROUND_SPEED when slower (the estimate averages over a distance of track: the terrain
 *      under a hovering aircraft does not change, the GNSS height error does), and the altitude
 *      reference shall be that estimate plus the radar height, compared with the current altitude
 *      estimate (radar-aided height: GNSS long-term, radar altimeter short-term).
 * @llr LLR-FCS-NAV-119 Altitude and vertical speed shall be valid while a reference is available
 *      and the filter is aligned: started or realigned on the GNSS or on a pressure altitude with
 *      its barometric bias, or, started on a pressure altitude without a bias, after FNP_V_ALIGN
 *      frames (the pressure vertical speed has settled).
 * @llr LLR-FCS-NAV-118 A realignment of a running filter to the GNSS shall add the step it makes
 *      in the altitude estimate to the altitude reference, so that altitude hold does not fly the
 *      step.
 * @llr LLR-FCS-NAV-107 With GNSS and air data valid for FNP_BARO_INIT consecutive frames, the
 *      barometric bias shall start at the pressure altitude minus the GNSS altitude and then
 *      follow that difference through a first-order lag of FNP_BARO_TAU, frozen while the
 *      pressure altitude is declared unreliable.
 * @llr LLR-FCS-NAV-430 An altitude or vertical-speed estimate that is not finite shall be set to
 *      its reference (0 when the reference is not finite either), the filter shall start again
 *      from the reference in the next frame, and NF_RESET shall be reported for FCP_EVENT_HOLD
 *      frames, so that one value that is not a number does not stay in the two integrators.
 * @trace HLR-FCS-022, HLR-FCS-114, HLR-FCS-116, HLR-FCS-118, HLR-FCS-432
 */
static void vert_filter(fcs_p0_t *p0)
{
    fcs_navf_t *f = &p0->navf;
    fcs_nav_t *n = &p0->nav;
    const fcs_voted_t *v = &p0->v;
    azos_bool gnss = v->ok[SG_GNSS];
    azos_bool baro = v->ok[SG_AIR] && !f->alt_unrel;
    azos_f32 alt_ref = 0.0f;
    azos_f32 hdot_ref = 0.0f;
    azos_f32 alt_prev = p0->alt_f;
    azos_f32 hdot_prev = p0->hdot_f;
    azos_bool ref_ok = true;
    azos_bool realign = false;
    azos_u8 i;

    if (gnss && v->ok[SG_AIR]) {
        azos_f32 d = v->air.baro_alt - v->gnss.alt;
        if (!f->baro_init) {
            f->baro_init_n++;
            if ((azos_u32)f->baro_init_n >= FNP_BARO_INIT) {
                f->baro_bias = d;
                f->baro_init = true;
            }
        } else if (!f->alt_unrel) {
            f->baro_bias += (d - f->baro_bias) * (FCS_DT / FNP_BARO_TAU);
        } else {
            /* frozen while declared unreliable */
        }
    } else if (!f->baro_init) {
        f->baro_init_n = 0u;
    } else {
        /* held */
    }
    if (gnss) {
        alt_ref = v->gnss.alt;
        hdot_ref = -v->gnss.vel_d;
        if (p0->nav_init) {
            alt_prev = f->h_alt[f->head];
            hdot_prev = f->h_hdot[f->head];
        }
    } else if (baro) {
        alt_ref = v->air.baro_alt - (f->baro_init ? f->baro_bias : 0.0f);
        hdot_ref = f->vs_unrel ? p0->hdot_f : v->air.baro_rate;
    } else {
        ref_ok = false;
    }
    if (gnss && p0->nav_init && !f->v_gnss) {
        p0->nav_init = false; /* started on uncorrected pressure altitude: realign to the GNSS */
        realign = true;
    }
    if (gnss && v->ok[SG_RADALT] && (v->radalt.height < FNP_RA_AID_MAX)) {
        azos_f32 g = v->gnss.alt - v->radalt.height;
        azos_f32 gs = sqrtf((v->gnss.vel_n * v->gnss.vel_n) + (v->gnss.vel_e * v->gnss.vel_e));
        if (!f->ra_init || ((azos_u32)f->ra_gap_n >= FNP_RA_STALE)) {
            f->ra_ground = g;
            f->ra_init = true;
        } else {
            f->ra_ground += (g - f->ra_ground) * (FCS_DT / FNP_GROUND_TAU) * fminf(gs / FNP_GROUND_SPEED, 1.0f);
        }
        f->ra_gap_n = 0u;
        alt_ref = f->ra_ground + v->radalt.height;
        alt_prev = p0->alt_f;
    } else if (f->ra_gap_n < UINT16_MAX) {
        f->ra_gap_n++;
    } else {
        /* saturated */
    }

    if (ref_ok) {
        azos_f32 acc = n->att_ok ? accel_up(&v->imu, n->phi, n->theta) : 0.0f;
        if (!p0->nav_init) {
            if (realign) {
                p0->alt_ref += alt_ref - p0->alt_f;
            }
            p0->alt_f = alt_ref;
            p0->hdot_f = hdot_ref;
            alt_prev = alt_ref;
            hdot_prev = hdot_ref;
            for (i = 0u; i < FNP_DELAY; i++) {
                f->h_alt[i] = alt_ref;
                f->h_hdot[i] = hdot_ref;
            }
            p0->nav_init = true;
            f->v_gnss = gnss || f->baro_init;
            f->v_align_n = 0u;
        }
        if (!f->v_gnss && (f->v_align_n < UINT16_MAX)) {
            f->v_align_n++;
        }
        p0->hdot_f += (acc + (FNP_K_HDOT * (hdot_ref - hdot_prev))) * FCS_DT;
        p0->alt_f += (p0->hdot_f + (FNP_K_ALT * (alt_ref - alt_prev))) * FCS_DT;
        if (!fcs_finite(p0->alt_f) || !fcs_finite(p0->hdot_f)) {
            /* as the horizontal filter does: the estimate is set to the reference (0 for a
               reference that is not a number either) and the filter starts again from it */
            p0->alt_f = fcs_finite(alt_ref) ? alt_ref : 0.0f;
            p0->hdot_f = fcs_finite(hdot_ref) ? hdot_ref : 0.0f;
            p0->nav_init = false;
            f->reset_hold = (azos_u16)FCP_EVENT_HOLD;
        }
        n->alt = p0->alt_f;
        n->hdot = p0->hdot_f;
    }
    n->alt_ok = ref_ok && (f->v_gnss || ((azos_u32)f->v_align_n >= FNP_V_ALIGN));
}

/**
 * @brief Vote and monitor the air temperature probes.
 *
 * @llr LLR-FCS-NAV-108 The air temperature shall be voted (LLR-FCS-VOT-001) from the lanes whose
 *      message is fresh, flags RAW_TAT_OK and whose probe is not excluded; with three probes, one
 *      that differs from the vote by more than FCP_TAT_THR for FCP_TAT_PERSIST consecutive frames
 *      shall be excluded (latched) and reported as an air temperature probe miscompare.
 * @trace HLR-FCS-105
 */
static void tat_vote(fcs_p0_t *p0)
{
    fcs_navf_t *f = &p0->navf;
    azos_f32 t[HAL_LANES];
    azos_bool use[HAL_LANES];
    azos_u8 n_used = 0u;
    azos_u8 j;
    for (j = 0u; j < HAL_LANES; j++) {
        azos_u8 bit = (azos_u8)(1u << j);
        t[j] = p0->rx_sens[j].air.tat;
        use[j] = p0->sens_fresh[j] && ((p0->rx_sens[j].raw_ok & RAW_TAT_OK) != 0u) &&
                 ((f->tat_bad & bit) == 0u) && fcs_finite(t[j]);
    }
    f->tat = fcs_vote_value(t, use, false, &n_used);
    f->tat_ok = (n_used > 0u);
    for (j = 0u; j < HAL_LANES; j++) {
        azos_bool off = (n_used == HAL_LANES) && (fcs_absf(t[j] - f->tat) > FCP_TAT_THR);
        if (!off) {
            f->tat_n[j] = 0u;
        } else if (f->tat_n[j] < UINT16_MAX) {
            f->tat_n[j]++;
        } else {
            /* saturated */
        }
        if ((azos_u32)f->tat_n[j] >= FCP_TAT_PERSIST) {
            f->tat_bad = (azos_u8)(f->tat_bad | (1u << j));
        }
    }
}

/**
 * @brief True airspeed, outside air temperature and density altitude from the voted air data.
 *
 * @llr LLR-FCS-NAV-109 With air data valid, the static pressure shall be recovered from the
 *      voted pressure altitude (ISA troposphere), the impact pressure from the voted calibrated
 *      airspeed (Saint-Venant), and the Mach number from both (fcs_air_mach). The static
 *      temperature shall be the voted probe temperature divided by 1 + 0.2 FCP_TAT_RECOVERY M^2
 *      (in kelvin) or, without a probe, the ISA temperature at the pressure altitude; the true
 *      airspeed shall be M sqrt(gamma R T), the density ps / (R T) and the density altitude the
 *      ISA altitude of that density.
 * @trace HLR-FCS-104, HLR-FCS-105
 */
static void air_data(fcs_p0_t *p0)
{
    fcs_navf_t *f = &p0->navf;
    fcs_nav_t *n = &p0->nav;
    const fcs_voted_t *v = &p0->v;
    n->tas_ok = v->ok[SG_AIR];
    if (n->tas_ok) {
        azos_f32 r = v->air.ias / FCP_A0;
        azos_f32 ratio = fcs_clamp(1.0f - (v->air.baro_alt / FCP_ISA_H_K), FCP_ISA_RATIO_MIN,
                                FCP_ISA_RATIO_MAX);
        azos_f32 ps = FCP_P0 * powf(ratio, FCP_ISA_H_INV_N);
        azos_f32 qc = FCP_P0 * (powf(1.0f + (FCP_ST_A * r * r), FCP_ST_E) - 1.0f);
        azos_f32 m = fcs_air_mach(qc, ps);
        azos_f32 ts;
        azos_f32 rho;
        if (f->tat_ok) {
            ts = (f->tat + FCP_C_TO_K) / (1.0f + (FCP_ST_A * FCP_TAT_RECOVERY * m * m));
        } else {
            ts = FCP_T0_K - (FCP_ISA_LAPSE * v->air.baro_alt);
        }
        ts = fcs_clamp(ts, FCP_TS_MIN_K, FCP_TS_MAX_K);
        rho = ps / (FCP_R_AIR * ts);
        n->tas = m * sqrtf(FCP_GAMMA * FCP_R_AIR * ts);
        n->oat = ts - FCP_C_TO_K;
        n->dens_alt = FCP_ISA_H_K * (1.0f - powf(rho / FCP_RHO0, FCP_ISA_RHO_N));
    }
}

/**
 * @brief Sideslip measured from the balance of the side forces.
 *
 * @llr LLR-FCS-NAV-240 With true airspeed, attitude, rotor speed and servo positions valid, the
 *      airspeed not declared unreliable and the aircraft airborne, the side-force balance shall
 *      be FNP_SLIP_TR_SHARE x sigma x nr x (FNP_SLIP_TR_K x nr x tail rotor pitch +
 *      FNP_SLIP_TR_KV x yaw rate x FNP_SLIP_TR_ARM) - FNP_SLIP_MASS x lateral specific force,
 *      with the tail rotor pitch FNP_SLIP_TR_PITCH0 - FNP_SLIP_TR_RANGE x voted tail servo
 *      position, nr the rotor speed over FNP_SLIP_NR_REF and sigma the square of calibrated over true
 *      airspeed (limited to FNP_SLIP_SIGMA_MIN..FNP_SLIP_SIGMA_MAX), filtered with the time
 *      constant FNP_SLIP_AY_TAU (set to its input on the first frame). The measured sideslip b
 *      shall solve balance = den b + cq b |b|, with den = FNP_SLIP_TR_SHARE x sigma x nr x
 *      FNP_SLIP_TR_KV x true airspeed + dynamic pressure x FNP_SLIP_FIN_SA (fin and tail rotor) and
 *      cq = dynamic pressure x FNP_SLIP_FUS_S (fuselage; balance / den when cq is below
 *      FNP_SLIP_CQ_MIN), limited to +-FNP_SLIP_MAX, with the dynamic
 *      pressure FCP_RHO0 / 2 x calibrated airspeed squared; its confidence shall rise from 0 at
 *      FNP_SLIP_V0 to 1 at FNP_SLIP_V1 of calibrated airspeed. Otherwise, or with a divisor below
 *      FNP_SLIP_DEN_MIN, the sideslip and the confidence shall be 0 and the filter restarted.
 * @llr LLR-FCS-NAV-242 With the tail rotor drive failure latched, the tail rotor terms of the
 *      balance and of its divisor shall be 0: the fin alone carries the side force.
 * @trace HLR-FCS-243, HLR-FCS-234
 */
static azos_f32 slip_measure(fcs_p0_t *p0, azos_f32 *conf)
{
    fcs_navf_t *f = &p0->navf;
    const fcs_nav_t *n = &p0->nav;
    const fcs_voted_t *v = &p0->v;
    azos_f32 beta = 0.0f;
    *conf = 0.0f;
    if (n->tas_ok && !f->ias_unrel && n->att_ok && v->ok[SG_NR] && v->ok[SG_LVDT] && !v->wow) {
        azos_f32 cas = v->air.ias;
        azos_f32 ratio = (n->tas > FNP_WIND_TAS_MIN) ? (cas / n->tas) : 1.0f;
        azos_f32 sigma = fcs_clamp(ratio * ratio, FNP_SLIP_SIGMA_MIN, FNP_SLIP_SIGMA_MAX);
        azos_f32 nr = v->nr / FNP_SLIP_NR_REF;
        azos_f32 pitch = FNP_SLIP_TR_PITCH0 - (FNP_SLIP_TR_RANGE * v->act_pos[HAL_ACT_TAIL]);
        azos_f32 k = p0->tail.fail ? 0.0f : (FNP_SLIP_TR_SHARE * sigma * nr);
        azos_f32 bal = (k * ((FNP_SLIP_TR_K * nr * pitch) + (FNP_SLIP_TR_KV * n->r * FNP_SLIP_TR_ARM))) -
                       (FNP_SLIP_MASS * n->ay);
        azos_f32 den = (k * FNP_SLIP_TR_KV * n->tas) + (UTL_HALF * FCP_RHO0 * cas * cas * FNP_SLIP_FIN_SA);
        if (!f->slip_init) {
            f->slip_f = bal;
            f->slip_init = true;
        } else {
            f->slip_f += (bal - f->slip_f) * (FCS_DT / FNP_SLIP_AY_TAU);
        }
        if (den >= FNP_SLIP_DEN_MIN) {
            /* fin and tail rotor are linear in the sideslip, the fuselage quadratic:
               balance = den b + cq b |b| */
            azos_f32 cq = UTL_HALF * FCP_RHO0 * cas * cas * FNP_SLIP_FUS_S;
            azos_f32 mag = fcs_absf(f->slip_f);
            azos_f32 b = (cq > FNP_SLIP_CQ_MIN)
                             ? ((sqrtf((den * den) + (FNP_SLIP_FOUR * cq * mag)) - den) / (cq + cq))
                             : (mag / den);
            beta = fcs_clamp((f->slip_f < 0.0f) ? -b : b, -FNP_SLIP_MAX, FNP_SLIP_MAX);
            *conf = fcs_clamp((cas - FNP_SLIP_V0) / (FNP_SLIP_V1 - FNP_SLIP_V0), 0.0f, 1.0f);
        }
    } else {
        f->slip_init = false;
    }
    return (*conf > 0.0f) ? beta : 0.0f;
}

/**
 * @brief Wind estimate, sideslip estimate and airspeed reliability.
 *
 * @llr LLR-FCS-NAV-110 With true airspeed, velocity and attitude valid, the horizontal filter
 *      settled (FNP_SETTLE), and the true airspeed
 *      above FNP_WIND_TAS_MIN and not declared unreliable, the wind estimate shall be updated in
 *      heading axes: its component along the heading shall follow the ground speed along the
 *      heading less the true airspeed times the cosine of the estimated sideslip through a
 *      first-order lag of FNP_WIND_TAU, only while the true airspeed is within FNP_WIND_FREEZE of
 *      the predicted airspeed; its component across the heading shall follow the lateral ground
 *      speed less the true airspeed times the sine of the measured sideslip (LLR-FCS-NAV-240)
 *      through a first-order lag of FNP_SLIP_TAU divided by the confidence of that measurement,
 *      and shall be kept (in earth axes) without confidence. The first estimate shall be the
 *      velocity minus the true airspeed along the heading turned by the measured sideslip times
 *      its confidence.
 * @llr LLR-FCS-NAV-241 The estimated sideslip shall be the angle of the velocity minus the wind
 *      estimate from the heading, positive with the relative wind from the right, valid while a
 *      wind estimate is held, velocity and attitude are valid, the horizontal filter is settled,
 *      the true airspeed is valid and above FNP_WIND_TAS_MIN and the airspeed is not declared
 *      unreliable. Otherwise it shall be the measured sideslip (LLR-FCS-NAV-240), valid while
 *      that measurement has full confidence; otherwise 0 and invalid.
 * @llr LLR-FCS-NAV-111 The predicted airspeed shall be the component along the heading of the
 *      velocity minus the wind. With the filter settled, a wind held and the measured or predicted airspeed above
 *      FNP_IAS_CHECK_MIN, a difference above FNP_IAS_DIFF shall be a disagreement; persisting
 *      FNP_IAS_PERSIST frames it shall declare the airspeed unreliable (NF_AIRSPEED), cleared
 *      per LLR-FCS-NAV-102.
 * @trace HLR-FCS-110, HLR-FCS-115, HLR-FCS-243
 */
static void wind_airspeed(fcs_p0_t *p0, azos_f32 *pred, azos_bool *pred_ok)
{
    fcs_navf_t *f = &p0->navf;
    fcs_nav_t *n = &p0->nav;
    azos_bool checked = false;
    azos_bool bad = false;
    azos_f32 conf = 0.0f;
    azos_f32 beta_m = slip_measure(p0, &conf);
    *pred_ok = false;
    *pred = 0.0f;
    n->beta = 0.0f;
    n->beta_ok = false;
    n->beta_ay = beta_m;
    if (n->vel_ok && n->att_ok && ((azos_u32)f->settle_n >= FNP_SETTLE)) {
        azos_f32 cps = cosf(n->psi);
        azos_f32 sps = sinf(n->psi);
        if (f->wind_init) {
            *pred = ((n->vn - f->wind_n) * cps) + ((n->ve - f->wind_e) * sps);
            *pred_ok = true;
        }
        if (n->tas_ok) {
            azos_f32 diff = n->tas - *pred;
            checked = *pred_ok && ((n->tas > FNP_IAS_CHECK_MIN) || (*pred > FNP_IAS_CHECK_MIN));
            bad = checked && (fcs_absf(diff) > FNP_IAS_DIFF);
            if ((n->tas > FNP_WIND_TAS_MIN) && !f->ias_unrel) {
                if (!f->wind_init) {
                    azos_f32 b0 = conf * beta_m;
                    f->wind_n = n->vn - (n->tas * cosf(n->psi + b0));
                    f->wind_e = n->ve - (n->tas * sinf(n->psi + b0));
                    f->wind_init = true;
                } else {
                    /* heading axes: x along the heading, y to the right */
                    azos_f32 wx = (f->wind_n * cps) + (f->wind_e * sps);
                    azos_f32 wy = (-f->wind_n * sps) + (f->wind_e * cps);
                    azos_f32 ahead = n->vx - wx;
                    azos_f32 b = atan2f(n->vy - wy, (ahead > FNP_WIND_TAS_MIN) ? ahead : FNP_WIND_TAS_MIN);
                    azos_f32 dx = (fcs_absf(diff) <= FNP_WIND_FREEZE)
                                      ? (((n->vx - (n->tas * cosf(b))) - wx) * (FCS_DT / FNP_WIND_TAU))
                                      : 0.0f;
                    azos_f32 dy = ((n->vy - (n->tas * sinf(beta_m))) - wy) * conf * (FCS_DT / FNP_SLIP_TAU);
                    f->wind_n += (dx * cps) - (dy * sps);
                    f->wind_e += (dx * sps) + (dy * cps);
                }
            }
        }
        if (f->wind_init && n->tas_ok && !f->ias_unrel && (n->tas > FNP_WIND_TAS_MIN)) {
            azos_f32 ax = ((n->vn - f->wind_n) * cps) + ((n->ve - f->wind_e) * sps);
            azos_f32 ay = (-(n->vn - f->wind_n) * sps) + ((n->ve - f->wind_e) * cps);
            n->beta = atan2f(ay, (ax > FNP_WIND_TAS_MIN) ? ax : FNP_WIND_TAS_MIN);
            n->beta_ok = true;
        }
    }
    if (!n->beta_ok && (conf >= 1.0f)) {
        n->beta = beta_m; /* no wind estimate yet, or no velocity: the side-force balance alone */
        n->beta_ok = true;
    }
    f->ias_unrel = declare(&f->ias_n, &f->ias_ok_n, checked, bad, f->ias_unrel, FNP_IAS_PERSIST);
    if (f->ias_unrel) {
        f->faults |= NF_AIRSPEED;
    }
    n->wind_n = f->wind_n;
    n->wind_e = f->wind_e;
    n->ias_unrel = f->ias_unrel;
}

/**
 * @brief Barometric altitude and vertical-speed reliability.
 *
 * @llr LLR-FCS-NAV-112 With GNSS and air data valid and a barometric bias held, a pressure
 *      altitude minus bias that differs from the GNSS altitude by more than FNP_BARO_ALT_DIFF, or
 *      (above FCP_AIR_LOWSPEED airspeed) a pressure vertical speed that differs from the GNSS
 *      vertical speed by more than FNP_BARO_VS_DIFF plus FNP_BARO_VS_REL of it, shall be a
 *      disagreement; persisting FNP_BARO_PERSIST frames it shall declare the pressure altitude
 *      (NF_BARO_ALT) or vertical speed (NF_BARO_VS) unreliable, cleared per LLR-FCS-NAV-102.
 * @trace HLR-FCS-116
 */
static void baro_monitor(fcs_p0_t *p0)
{
    fcs_navf_t *f = &p0->navf;
    const fcs_voted_t *v = &p0->v;
    azos_bool checked = v->ok[SG_GNSS] && v->ok[SG_AIR] && f->baro_init;
    azos_bool vs_checked = checked && (v->air.ias > FCP_AIR_LOWSPEED);
    azos_f32 gvs = -v->gnss.vel_d;
    azos_bool alt_bad = checked &&
                   (fcs_absf(v->air.baro_alt - f->baro_bias - v->gnss.alt) > FNP_BARO_ALT_DIFF);
    azos_bool vs_bad = vs_checked &&
                  (fcs_absf(v->air.baro_rate - gvs) > (FNP_BARO_VS_DIFF + (FNP_BARO_VS_REL * fcs_absf(gvs))));
    f->alt_unrel = declare(&f->alt_n, &f->alt_ok_n, checked, alt_bad, f->alt_unrel, FNP_BARO_PERSIST);
    f->vs_unrel = declare(&f->vs_n, &f->vs_ok_n, vs_checked, vs_bad, f->vs_unrel, FNP_BARO_PERSIST);
    if (f->alt_unrel) {
        f->faults |= NF_BARO_ALT;
    }
    if (f->vs_unrel) {
        f->faults |= NF_BARO_VS;
    }
    p0->nav.baro_unrel = f->alt_unrel;
}

/**
 * @brief Tilt-compensated magnetic heading and its comparison with the AHRS heading.
 *
 * @llr LLR-FCS-NAV-113 The magnetic variation shall be the voted GNSS variation of the last
 *      frame with the GNSS valid. With a variation received, the magnetometer and AHRS valid and
 *      bank and pitch below FNP_MAG_ATT_MAX, the voted body field shall be rotated to the
 *      horizontal plane with the voted roll and pitch; the true heading shall be
 *      atan2(-By_h, Bx_h) plus the magnetic variation, wrapped to [0, 2 pi), and valid; it shall
 *      be invalid otherwise.
 * @llr LLR-FCS-NAV-114 A magnetic heading that differs from the AHRS heading by more than
 *      FNP_HDG_DIFF shall be a disagreement; persisting FNP_HDG_PERSIST frames it shall report
 *      NF_HDG, cleared per LLR-FCS-NAV-102.
 * @trace HLR-FCS-111, HLR-FCS-117
 */
static void mag_heading(fcs_p0_t *p0)
{
    fcs_navf_t *f = &p0->navf;
    fcs_nav_t *n = &p0->nav;
    const fcs_voted_t *v = &p0->v;
    azos_bool bad = false;
    if (v->ok[SG_GNSS]) {
        f->mag_var = v->gnss.mag_var;
        f->mag_var_ok = true;
    }
    n->mag_ok = f->mag_var_ok && v->ok[SG_MAG] && v->ok[SG_AHRS] &&
                (fcs_absf(v->ahrs.phi) < FNP_MAG_ATT_MAX) && (fcs_absf(v->ahrs.theta) < FNP_MAG_ATT_MAX);
    if (n->mag_ok) {
        azos_f32 sf = sinf(v->ahrs.phi);
        azos_f32 cf = cosf(v->ahrs.phi);
        azos_f32 st = sinf(v->ahrs.theta);
        azos_f32 ct = cosf(v->ahrs.theta);
        azos_f32 bxh = (v->mag.bx * ct) + (v->mag.by * sf * st) + (v->mag.bz * cf * st);
        azos_f32 byh = (v->mag.by * cf) - (v->mag.bz * sf);
        n->mag_hdg = fcs_wrap_2pi(atan2f(-byh, bxh) + f->mag_var);
        bad = fcs_absf(fcs_wrap_pi(n->mag_hdg - v->ahrs.psi)) > FNP_HDG_DIFF;
    }
    f->hdg_dis = declare(&f->hdg_n, &f->hdg_ok_n, n->mag_ok, bad, f->hdg_dis, FNP_HDG_PERSIST);
    if (f->hdg_dis) {
        f->faults |= NF_HDG;
    }
}

/**
 * @brief Height above ground when no radar altimeter tracks (HLR-FCS-351, HLR-FCS-352).
 *
 * The radars send no computed data (NCD) when they have no track: above their range, or when
 * they cannot see the ground. Without a radar that tracks, the height without the radar
 * (LLR-FCS-NAV-202) is only an estimate from an elevation measured elsewhere; it is used when it
 * agrees with the radars (at least FNP_RA_OOR_MIN: above the range), and the height is declared
 * invalid when it does not or is missing, rather than guessed.
 *
 * @llr LLR-FCS-NAV-351 The radars shall have no track when, in flight (voted weight on wheels
 *      false) and without a valid voted radar altimeter, at least one lane's fresh sensor message
 *      has FCS_CCDL_RA_NCD set. With no track and the height above ground of LLR-FCS-NAV-202
 *      invalid or below FNP_RA_OOR_MIN for more than FNP_HGT_PERSIST frames, with a valid
 *      attitude within FNP_HGT_ATT in bank and pitch (the radar's beam), the height above
 *      ground shall be declared invalid; the declaration shall end and its count restart when
 *      the radars no longer have no track, or when that height is valid and at least
 *      FNP_RA_OOR_MIN + FNP_HGT_HYST; between FNP_RA_OOR_MIN and that, the count shall restart
 *      and the declaration be kept as it was. With the attitude beyond FNP_HGT_ATT or invalid,
 *      the count shall restart and the declaration be kept as it was for at most
 *      FNP_HGT_BEAM_HOLD such frames since a radar last tracked (or the height without the
 *      radar was last at FNP_RA_OOR_MIN + FNP_HGT_HYST); after them the attitude shall not
 *      matter. While declared, the height above ground shall be 0 and
 *      invalid with source AGL_INVALID, hgt_inv set, and the detection NF_HGT_NOREF (no height
 *      without the radar) or NF_HGT_LOW (that height valid) reported.
 * @llr LLR-FCS-NAV-352 While the height is declared invalid with the height without the radar
 *      valid and below FNP_RA_OOR_MIN, ra_nt shall hold the lanes whose fresh sensor message has
 *      FCS_CCDL_RA_NCD set; otherwise it shall be 0.
 * @trace HLR-FCS-351, HLR-FCS-352
 */
static void hgt_check(fcs_p0_t *p0)
{
    fcs_navf_t *f = &p0->navf;
    fcs_nav_t *n = &p0->nav;
    const fcs_voted_t *v = &p0->v;
    azos_u8 ncd = 0u;
    azos_u8 j;
    azos_bool no_track;
    azos_bool beam;
    azos_bool low = !n->agl_ok || (n->agl < FNP_RA_OOR_MIN);
    for (j = 0u; j < (azos_u8)HAL_LANES; j++) {
        if (p0->sens_fresh[j] && ((p0->rx_sens[j].valid & (azos_u16)FCS_CCDL_RA_NCD) != 0u)) {
            ncd = (azos_u8)(ncd | (azos_u8)(1u << j));
        }
    }
    no_track = (ncd != 0u) && !v->ok[SG_RADALT] && !v->wow;
    beam = n->att_ok && (fcs_absf(n->phi) < FNP_HGT_ATT) && (fcs_absf(n->theta) < FNP_HGT_ATT);
    if (!no_track || (n->agl_ok && (n->agl >= (FNP_RA_OOR_MIN + FNP_HGT_HYST)))) {
        f->hgt_n = 0u;
        f->beam_n = 0u;
        f->hgt_inv = false;
    } else if (low && (beam || (f->beam_n >= FNP_HGT_BEAM_HOLD))) {
        if (f->hgt_n < FNP_HGT_PERSIST) {
            f->hgt_n++;
        } else {
            f->hgt_inv = true;
        }
    } else if (low) {
        f->beam_n++; /* beyond the radar's beam: the reference held, for FNP_HGT_BEAM_HOLD at most */
        f->hgt_n = 0u;
    } else {
        f->hgt_n = 0u; /* within the hysteresis: as it was */
    }
    n->hgt_inv = f->hgt_inv;
    n->ra_nt = 0u;
    if (f->hgt_inv) {
        if (n->agl_ok) {
            f->faults |= (azos_u16)NF_HGT_LOW;
            if (n->agl < FNP_RA_OOR_MIN) {
                n->ra_nt = ncd;
            }
        } else {
            f->faults |= (azos_u16)NF_HGT_NOREF;
        }
        n->agl = 0.0f;
        n->agl_ok = false;
        n->agl_src = (azos_u8)AGL_INVALID;
    }
}

/**
 * @brief Compute the navigation solution from the voted sensors.
 *
 * @llr LLR-FCS-NAV-002 Attitude, rates and the lateral specific force shall be taken from the
 *      voted AHRS and IMU; the attitude shall be valid when both groups are valid and the rates
 *      when the IMU is.
 * @llr LLR-FCS-NAV-003 Velocity and position shall come from the horizontal filter
 *      (LLR-FCS-NAV-104), and the heading-frame velocity shall be vx = vn cos(psi) + ve sin(psi),
 *      vy = -vn sin(psi) + ve cos(psi); ground speed shall be the horizontal magnitude.
 * @llr LLR-FCS-NAV-005 The radar height shall be marked valid (ra_ok) only when the radar
 *      altimeter is valid and reads below FNP_RADALT_MAX; otherwise it shall be 0 and invalid.
 *      While it is valid, height above ground shall be the radar height (source RADAR).
 * @llr LLR-FCS-NAV-201 While the radar height and the altitude are valid, the ground elevation
 *      shall be learned from altitude minus radar height: set to it on the first such frame
 *      since power-up, then filtered with gain NAV_K_GND; it shall be held when they are not.
 * @llr LLR-FCS-NAV-202 Without a valid radar height and with a valid altitude, height above
 *      ground shall be the altitude minus the flight-plan aerodrome elevation when the flight
 *      management gives a valid one (source PLAN), else minus the learned ground elevation
 *      when one was learned (source HELD); otherwise it shall be 0 and invalid (source NONE),
 *      never the altitude alone.
 * @llr LLR-FCS-NAV-136 A radar altimeter without computed data shall be accepted as out of range
 *      (ra_oor), not failed, while the radar group is valid with the voted radar height at least
 *      FNP_RA_OOR_MIN, or while the radar group is not valid and the aircraft is in flight
 *      (voted weight on wheels false); it shall be failed otherwise (another radar tracks below
 *      FNP_RA_OOR_MIN, or on the ground). The height above ground without a radar track is
 *      checked by LLR-FCS-NAV-351.
 * @llr LLR-FCS-NAV-006 Airspeed shall be the voted calibrated airspeed when air data are valid
 *      and not declared unreliable, otherwise the predicted airspeed (LLR-FCS-NAV-111) when
 *      available, otherwise the ground speed; the load factor shall be -az / g.
 * @llr LLR-FCS-NAV-115 The navigation process shall clear the navigation detections each frame,
 *      run the filters and monitors, store the filter estimates in the delay history, and report
 *      NF_BTN_STUCK while a button is stuck.
 * @trace HLR-FCS-020, HLR-FCS-021, HLR-FCS-022, HLR-FCS-023, HLR-FCS-102, HLR-FCS-114,
 *        HLR-FCS-134, HLR-FCS-135, HLR-FCS-136, HLR-FCS-350
 */
void fcs_proc_nav(void *arg)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_p0_t *p0 = &l->p0;
    fcs_navf_t *f = &p0->navf;
    const fcs_voted_t *v = &p0->v;
    fcs_nav_t *n = &p0->nav;
    azos_f32 pred = 0.0f;
    azos_bool pred_ok = false;

    f->faults = 0u;
    n->rate_ok = v->ok[SG_IMU];
    n->att_ok = v->ok[SG_IMU] && v->ok[SG_AHRS];
    n->p = v->imu.p;
    n->q = v->imu.q;
    n->r = v->imu.r;
    n->phi = v->ahrs.phi;
    n->theta = v->ahrs.theta;
    n->psi = v->ahrs.psi;
    n->nz = -v->imu.az / FCS_G;
    n->ay = v->imu.ay;

    horiz_filter(p0);
    vert_filter(p0);
    f->h_vn[f->head] = f->vn;
    f->h_ve[f->head] = f->ve;
    f->h_pn[f->head] = f->pn;
    f->h_pe[f->head] = f->pe;
    f->h_alt[f->head] = p0->alt_f;
    f->h_hdot[f->head] = p0->hdot_f;
    f->head = (azos_u8)((f->head + 1u) % FNP_DELAY);

    n->ra_ok = v->ok[SG_RADALT] && (v->radalt.height < FNP_RADALT_MAX);
    n->ra = n->ra_ok ? v->radalt.height : 0.0f;
    if (n->ra_ok && n->alt_ok) {
        azos_f32 sample = n->alt - v->radalt.height;
        if (!p0->gnd_learned) {
            p0->ground_elev = sample;
            p0->gnd_learned = true;
        } else {
            p0->ground_elev += NAV_K_GND * (sample - p0->ground_elev) * FCS_DT;
        }
    }
    n->gnd_ok = p0->gnd_learned;
    n->gnd_elev = p0->ground_elev;
    if (n->ra_ok) {
        n->agl = n->ra;
        n->agl_ok = true;
        n->agl_src = (azos_u8)AGL_RADAR;
    } else if (n->alt_ok && p0->fms.elev_ok) {
        n->agl = n->alt - p0->fms.elev;
        n->agl_ok = true;
        n->agl_src = (azos_u8)AGL_PLAN;
    } else if (n->alt_ok && p0->gnd_learned) {
        n->agl = n->alt - p0->ground_elev;
        n->agl_ok = true;
        n->agl_src = (azos_u8)AGL_HELD;
    } else {
        n->agl = 0.0f;
        n->agl_ok = false;
        n->agl_src = (azos_u8)AGL_NONE;
    }
    if (v->ok[SG_RADALT]) {
        n->ra_oor = v->radalt.height >= FNP_RA_OOR_MIN;
    } else {
        n->ra_oor = !v->wow;
    }
    hgt_check(p0);

    tat_vote(p0);
    air_data(p0);
    wind_airspeed(p0, &pred, &pred_ok);
    baro_monitor(p0);
    mag_heading(p0);
    if (p0->cond.btn_stuck) {
        f->faults |= NF_BTN_STUCK;
    }

    if (v->ok[SG_AIR] && !f->ias_unrel) {
        n->ias = v->air.ias;
    } else if (pred_ok) {
        n->ias = pred;
    } else {
        n->ias = n->gs;
    }
}
