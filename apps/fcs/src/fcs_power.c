/**
 * @file fcs_power.c
 * @brief Lane power supply management of partition P0. See fcs_power.h.
 */
#include "fcs_power.h"
#include "fcs_types.h"

/**
 * @brief Follow this lane's supply voltage for one frame.
 *
 * @llr LLR-FCS-PWR-001 With a valid reading below PWR_INT_V, fcs_pwr_step shall count the frame
 *      (saturating), set the state INTERRUPT when it was OK, and set the state DOWN once
 *      PWR_SHUTDOWN_FRAMES frames have been counted.
 * @llr LLR-FCS-PWR-002 With a valid reading at or above PWR_INT_V, fcs_pwr_step shall set the
 *      state OK and clear the frame count; when the state was INTERRUPT it shall first keep the
 *      count as the length of the last interrupt and add one to the number of interrupts ridden
 *      through (saturating).
 * @llr LLR-FCS-PWR-003 An invalid reading shall leave the state and the counts unchanged.
 * @trace HLR-FCS-271, HLR-FCS-272
 */
void fcs_pwr_step(fcs_pwr_t *p, azos_f32 volts, azos_bool valid)
{
    if (!valid) {
        /* the power monitor did not answer: no evidence of a supply loss */
    } else if (volts < PWR_INT_V) {
        if (p->lost_frames < AZOS_U16_MAX) {
            p->lost_frames++;
        }
        if (p->state == (azos_u8)FCS_PWR_OK) {
            p->state = (azos_u8)FCS_PWR_INTERRUPT;
        }
        if (p->lost_frames >= PWR_SHUTDOWN_FRAMES) {
            p->state = (azos_u8)FCS_PWR_DOWN;
        }
    } else {
        if (p->state == (azos_u8)FCS_PWR_INTERRUPT) {
            p->last_frames = p->lost_frames;
            if (p->interrupts < AZOS_U16_MAX) {
                p->interrupts++;
            }
        }
        p->state = (azos_u8)FCS_PWR_OK;
        p->lost_frames = 0u;
    }
}

/**
 * @brief Whether this lane has shut down for loss of its supply.
 *
 * @llr LLR-FCS-PWR-004 fcs_pwr_down shall be true while the state is DOWN.
 * @trace HLR-FCS-272
 */
azos_bool fcs_pwr_down(const fcs_pwr_t *p)
{
    return p->state == (azos_u8)FCS_PWR_DOWN;
}

/**
 * @brief Follow another lane's announced power-down and its return.
 *
 * @llr LLR-FCS-PWR-005 When a fresh command message of another lane reports the lane state OFF
 *      and that lane has rejoined fewer than PWR_REJOIN_MAX times, fcs_pwr_peer shall mark the
 *      lane away.
 * @llr LLR-FCS-PWR-006 When a fresh command message of a lane marked away reports the lane state
 *      OPERATE with its outputs engaged, fcs_pwr_peer shall remove the mark and add one to the
 *      lane's rejoins (saturating).
 * @llr LLR-FCS-PWR-007 A message that is not fresh, or a lane number not below HAL_LANES, shall
 *      change nothing.
 * @trace HLR-FCS-273, HLR-FCS-274
 */
void fcs_pwr_peer(fcs_pwr_t *p, azos_u8 lane, azos_bool fresh, azos_u8 state, azos_bool engaged)
{
    if (fresh && (lane < HAL_LANES)) {
        azos_u8 bit = (azos_u8)(1u << lane);
        if (state == (azos_u8)LS_OFF) {
            if (p->rejoins[lane] < PWR_REJOIN_MAX) {
                p->away = (azos_u8)(p->away | bit);
            }
        } else if (((p->away & bit) != 0u) && (state == (azos_u8)LS_OPERATE) && engaged) {
            p->away = (azos_u8)(p->away & (azos_u8)~bit);
            if (p->rejoins[lane] < AZOS_U8_MAX) {
                p->rejoins[lane]++;
            }
        } else {
            /* no change */
        }
    }
}

/**
 * @brief Whether a lane is away after announcing its power-down.
 *
 * @llr LLR-FCS-PWR-008 fcs_pwr_away shall be true for a lane below HAL_LANES that is marked away.
 * @trace HLR-FCS-273
 */
azos_bool fcs_pwr_away(const fcs_pwr_t *p, azos_u8 lane)
{
    return (lane < HAL_LANES) && ((p->away & (azos_u8)(1u << lane)) != 0u);
}
