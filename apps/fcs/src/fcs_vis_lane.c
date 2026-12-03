/**
 * @file fcs_vis_lane.c
 * @brief The vision use in the lane: reads this lane's link and the other lanes' vision messages
 *        through the HAL before the flight-management step, and sends this lane's message after
 *        it (fcs_vis.c does the work). Called by the flight-management process (fcs_fms.c).
 *
 * Requirements: HLR-FCS-300, HLR-FCS-301 in docs/do178c/SRS-HLR.md.
 */
#include <string.h>

#include "fcs_ccdl.h"
#include "fcs_internal.h"
#include "fcs_vis.h"

AZOS_STATIC_ASSERT(FVS_MSG_BYTES <= HAL_CCDL_MAX, vision_lane_message_fits);
AZOS_STATIC_ASSERT((azos_u32)CCDL_CH_VISION < HAL_CCDL_CHANNELS, vision_channel_exists);

/**
 * @brief Read the link and the other lanes, then run the vision step.
 *
 * @llr LLR-FCS-FVS-040 fcs_vis_lane_in shall read this lane's vision link through the HAL (none
 *      when the HAL has no vis_recv), with its counts of good and of refused frames, and check it
 *      (fcs_vis_link); receive each other lane's
 *      message on CCDL channel 2 (none in simplex mode) and take it when it passes
 *      fcs_vis_msg_decode (fcs_vis_peer), a failed check setting the bit of that check in the
 *      rejected-message indication of the lane and channel for FCS_CCDL_REJ_HOLD frames; and run
 *      fcs_vis_step on the voted position, ground velocity, altitude, learned ground elevation and
 *      heading.
 * @trace HLR-FCS-300, HLR-FCS-301, HLR-FCS-211, HLR-FCS-310
 */
void fcs_vis_lane_in(fcs_lane_t *l)
{
    fcs_p0_t *p0 = &l->p0;
    fcs_vis_t *v = &p0->vis;
    const fcs_nav_t *n = &p0->nav;
    azos_u8 buf[HAL_CCDL_MAX];
    azos_u16 len = 0u;
    azos_u32 frames = v->rx_frames;
    azos_u32 refused = v->rx_refused;
    azos_bool got = AZOS_FALSE;
    fcs_vis_nav_t nav;
    azos_u8 j;
    if (l->hal->ops->vis_recv != NULL) {
        got = l->hal->ops->vis_recv(l->hal->ctx, buf, (azos_u16)sizeof(buf), &len, &frames, &refused) == HAL_OK;
    }
    fcs_vis_link(v, got, buf, len, frames, refused);
    for (j = 0u; j < HAL_LANES; j++) {
        v->fresh[j] = AZOS_FALSE;
        if (!l->simplex && (j != l->lane) &&
            (l->hal->ops->ccdl_recv(l->hal->ctx, j, (azos_u8)CCDL_CH_VISION, buf, (azos_u16)sizeof(buf), &len) == HAL_OK)) {
            fcs_vis_msg_t m;
            azos_u8 res;
            (void)memset(&m, 0, sizeof(m));
            res = fcs_vis_msg_decode(buf, len, j, &m);
            if (res == (azos_u8)FCS_CCDL_OK) {
                (void)fcs_vis_peer(v, j, &m);
            } else {
                p0->ccdl_rej[j][CCDL_CH_VISION] = (azos_u8)(p0->ccdl_rej[j][CCDL_CH_VISION] | (azos_u8)(1u << (azos_u32)res));
                p0->ccdl_rej_hold[j][CCDL_CH_VISION] = FCS_CCDL_REJ_HOLD;
            }
        }
    }
    (void)memset(&nav, 0, sizeof(nav));
    nav.pos_ok = n->vel_ok;
    nav.pos = n->pos;
    nav.vn = n->vn;
    nav.ve = n->ve;
    nav.alt_ok = n->alt_ok;
    nav.alt = n->alt;
    nav.gnd_ok = n->gnd_ok;
    nav.gnd = n->gnd_elev;
    nav.hdg_ok = n->att_ok;
    nav.hdg = n->psi;
    fcs_vis_step(v, l->lane, &nav);
}

/**
 * @brief Alerts and this lane's message after the flight-management step.
 *
 * @llr LLR-FCS-FVS-041 fcs_vis_lane_out shall set the alerts from the flight management's
 *      avoidance of a sensed obstacle (and which, sen_box) and the kept obstacles it left out of its map
 *      (fcs_vis_alert), make this lane's message (fcs_vis_offer) and send it on CCDL channel 2
 *      (not in simplex mode).
 * @trace HLR-FCS-301, HLR-FCS-304, HLR-FCS-307
 */
void fcs_vis_lane_out(fcs_lane_t *l)
{
    fcs_p0_t *p0 = &l->p0;
    fcs_vis_msg_t m;
    azos_u8 wire[FVS_MSG_BYTES];
    fcs_vis_alert(&p0->vis, p0->fms.sen_avoid, p0->fms.sen_box, p0->fms.sen_out);
    fcs_vis_offer(&p0->vis, l->lane, (azos_u8)p0->state, &m);
    if (!l->simplex) {
        (void)l->hal->ops->ccdl_send(l->hal->ctx, (azos_u8)CCDL_CH_VISION, wire, fcs_vis_msg_encode(&m, wire));
    }
}
