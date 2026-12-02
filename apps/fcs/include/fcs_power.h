/**
 * @file fcs_power.h
 * @brief Lane power supply management of partition P0: ride-through of supply interrupts, orderly
 *        shutdown when the supply is lost, and the other lanes' view of a lane that is away
 *        because it lost its power (so that it can rejoin by itself when its power is back).
 *
 * Each lane is fed from its own bus (docs/design/electrical-power.md, feed table) and measures
 * the voltage at the input of its own power supply every frame (hal_power_t). The power supply
 * keeps the lane running for PWR_HOLDUP_MS after its input is lost. Requirements: HLR-FCS-270 to
 * HLR-FCS-274.
 */
#ifndef FCS_POWER_H
#define FCS_POWER_H

#include "azos/azos_types.h"
#include "fcs_power_params.h"
#include "hal.h"

/** State of this lane's supply. */
typedef enum {
    FCS_PWR_OK = 0,    /**< Supply present. */
    FCS_PWR_INTERRUPT, /**< Supply lost: the lane runs on its hold-up energy, all functions kept. */
    FCS_PWR_DOWN       /**< Supply lost for PWR_SHUTDOWN_MS: the lane has disengaged and announced it. */
} fcs_pwr_state_t;

/** Lane power supply management data of P0. */
typedef struct {
    azos_u8 state;              /**< fcs_pwr_state_t. */
    azos_u16 lost_frames;       /**< Frames since the supply was lost (saturating), 0 while present. */
    azos_u16 last_frames;       /**< Length of the last interrupt ridden through, frames. */
    azos_u16 interrupts;        /**< Interrupts ridden through since start (saturating). */
    azos_u8 away;               /**< Bit l: lane l announced its power-down and has not rejoined. */
    azos_u8 rejoins[HAL_LANES]; /**< Rejoins of each lane after an announced power-down (saturating). */
} fcs_pwr_t;

void fcs_pwr_step(fcs_pwr_t *p, azos_f32 volts, azos_bool valid);
azos_bool fcs_pwr_down(const fcs_pwr_t *p);
void fcs_pwr_peer(fcs_pwr_t *p, azos_u8 lane, azos_bool fresh, azos_u8 state, azos_bool engaged);
azos_bool fcs_pwr_away(const fcs_pwr_t *p, azos_u8 lane);

#endif /* FCS_POWER_H */
