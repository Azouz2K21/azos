/**
 * @file fcs_nav.c
 * @brief Navigation: attitude, velocity, altitude, vertical speed and height.
 */
#include <math.h>

#include "fcs_internal.h"
#include "fcs_util.h"

/** Complementary-filter gain on the vertical-speed reference, 1/s. */
#define K_HDOT 1.2f
/** Complementary-filter gain on the altitude reference, 1/s. */
#define K_ALT 0.8f
/** Largest radar-altimeter height used (the radar's range), m. */
#define RADALT_MAX 400.0f
/** Gain of the filter on the ground elevation learned from the radar altimeter, 1/s. */
#define K_GND 0.5f

/**
 * @brief Vertical acceleration (up) from body specific force and attitude.
 *
 * @llr LLR-FCS-NAV-001 The vertical acceleration shall be the earth-down component of the body
 *      specific force, rotated by roll and pitch, plus gravity, with the sign changed to up.
 * @trace HLR-FCS-022
 */
static float accel_up(const hal_imu_t *imu, float phi, float theta)
{
    float sphi = sinf(phi);
    float cphi = cosf(phi);
    float sth = sinf(theta);
    float cth = cosf(theta);
    float f_down = (-sth * imu->ax) + (sphi * cth * imu->ay) + (cphi * cth * imu->az);
    return -(f_down + FCS_G);
}

/**
 * @brief Compute the navigation solution from the voted sensors.
 *
 * @llr LLR-FCS-NAV-002 Attitude and rates shall be taken from the voted AHRS and IMU; the
 *      attitude shall be valid when both groups are valid and the rates when the IMU is.
 * @llr LLR-FCS-NAV-003 When the GNSS is valid, velocity and position shall be taken from it,
 *      and the heading-frame velocity shall be vx = vn cos(psi) + ve sin(psi),
 *      vy = -vn sin(psi) + ve cos(psi); ground speed shall be the horizontal magnitude.
 * @llr LLR-FCS-NAV-004 Altitude and vertical speed shall come from a complementary filter
 *      that integrates the vertical acceleration and corrects toward the GNSS (or, without
 *      GNSS, the barometric) altitude and vertical speed with gains K_ALT and K_HDOT; the
 *      filter shall be reset to the reference values on its first valid frame.
 * @llr LLR-FCS-NAV-005 The radar height shall be marked valid (ra_ok) only when the radar
 *      altimeter is valid and reads below RADALT_MAX; otherwise it shall be 0 and invalid.
 *      While it is valid, height above ground shall be the radar height (source RADAR).
 * @llr LLR-FCS-NAV-201 While the radar height and the altitude are valid, the ground elevation
 *      shall be learned from altitude minus radar height: set to it on the first such frame
 *      since power-up, then filtered with gain K_GND; it shall be held when they are not.
 * @llr LLR-FCS-NAV-202 Without a valid radar height and with a valid altitude, height above
 *      ground shall be the altitude minus the flight-plan aerodrome elevation when the flight
 *      management gives a valid one (source PLAN), else minus the learned ground elevation
 *      when one was learned (source HELD); otherwise it shall be 0 and invalid (source NONE),
 *      never the altitude alone.
 * @llr LLR-FCS-NAV-006 Airspeed shall be the voted indicated airspeed when air data are valid
 *      and the ground speed otherwise; the load factor shall be -az / g.
 * @trace HLR-FCS-020, HLR-FCS-021, HLR-FCS-022, HLR-FCS-023, HLR-FCS-134
 */
void fcs_proc_nav(void *arg)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_p0_t *p0 = &l->p0;
    const fcs_voted_t *v = &p0->v;
    fcs_nav_t *n = &p0->nav;
    float alt_ref = 0.0f;
    float hdot_ref = 0.0f;
    bool ref_ok = false;

    n->rate_ok = v->ok[SG_IMU];
    n->att_ok = v->ok[SG_IMU] && v->ok[SG_AHRS];
    n->p = v->imu.p;
    n->q = v->imu.q;
    n->r = v->imu.r;
    n->phi = v->ahrs.phi;
    n->theta = v->ahrs.theta;
    n->psi = v->ahrs.psi;
    n->nz = -v->imu.az / FCS_G;

    n->vel_ok = v->ok[SG_GNSS];
    if (n->vel_ok) {
        float cps = cosf(n->psi);
        float sps = sinf(n->psi);
        n->vn = v->gnss.vel_n;
        n->ve = v->gnss.vel_e;
        n->vd = v->gnss.vel_d;
        n->pos_n = v->gnss.pos_n;
        n->pos_e = v->gnss.pos_e;
        n->vx = (n->vn * cps) + (n->ve * sps);
        n->vy = (-n->vn * sps) + (n->ve * cps);
        n->gs = sqrtf((n->vn * n->vn) + (n->ve * n->ve));
        alt_ref = v->gnss.alt;
        hdot_ref = -v->gnss.vel_d;
        ref_ok = true;
    } else if (v->ok[SG_AIR]) {
        alt_ref = v->air.baro_alt;
        hdot_ref = v->air.baro_rate;
        ref_ok = true;
    } else {
        /* no altitude reference */
    }

    n->alt_ok = ref_ok;
    if (ref_ok) {
        float acc = n->att_ok ? accel_up(&v->imu, n->phi, n->theta) : 0.0f;
        if (!p0->nav_init) {
            p0->alt_f = alt_ref;
            p0->hdot_f = hdot_ref;
            p0->nav_init = true;
        }
        p0->hdot_f += (acc + (K_HDOT * (hdot_ref - p0->hdot_f))) * FCS_DT;
        p0->alt_f += (p0->hdot_f + (K_ALT * (alt_ref - p0->alt_f))) * FCS_DT;
        n->alt = p0->alt_f;
        n->hdot = p0->hdot_f;
    }

    n->ra_ok = v->ok[SG_RADALT] && (v->radalt.height < RADALT_MAX);
    n->ra = n->ra_ok ? v->radalt.height : 0.0f;
    if (n->ra_ok && ref_ok) {
        float sample = n->alt - v->radalt.height;
        if (!p0->gnd_learned) {
            p0->ground_elev = sample;
            p0->gnd_learned = true;
        } else {
            p0->ground_elev += K_GND * (sample - p0->ground_elev) * FCS_DT;
        }
    }
    n->gnd_ok = p0->gnd_learned;
    n->gnd_elev = p0->ground_elev;
    if (n->ra_ok) {
        n->agl = n->ra;
        n->agl_ok = true;
        n->agl_src = (uint8_t)AGL_RADAR;
    } else if (ref_ok && p0->fms.elev_ok) {
        n->agl = n->alt - p0->fms.elev;
        n->agl_ok = true;
        n->agl_src = (uint8_t)AGL_PLAN;
    } else if (ref_ok && p0->gnd_learned) {
        n->agl = n->alt - p0->ground_elev;
        n->agl_ok = true;
        n->agl_src = (uint8_t)AGL_HELD;
    } else {
        n->agl = 0.0f;
        n->agl_ok = false;
        n->agl_src = (uint8_t)AGL_NONE;
    }

    n->ias = v->ok[SG_AIR] ? v->air.ias : n->gs;
}
