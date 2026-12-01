/**
 * @file fcs_act_health.c
 * @brief Actuator health in partition P2: faults and crew alerts from the actuator view that P0
 *        publishes (fcs_act.c).
 *
 * Every finding has its own fault code; the detail of a channel fault is actuator * 16 + lane,
 * of an actuator fault the actuator (bypass: actuator * 16 + half). The faults of a channel whose
 * owning lane is silent (no data) are left as they were.
 */
#include "fcs_act.h"
#include "fcs_act_params.h"
#include "fcs_fault_log.h"
#include "fcs_internal.h"

#define AZOS_FILE_ID AZOS_FILE_FCS_ACT_HEALTH

/** Fault detail of a channel. */
#define ACT_DETAIL(a, k) ((azos_u8)(((a) * FCS_ACT_DETAIL_STRIDE) + (k)))

/**
 * @brief Faults of one MCE channel.
 *
 * @llr LLR-FCS-ACT-030 For a channel with data, each latched MCE BIT bit shall set its own fault
 *      while reported in a valid MCE state: CMD_TIMEOUT FLT_MCE_CMD_TIMEOUT, CMD_INVALID
 *      FLT_MCE_CMD_INVALID, LVDT FLT_MCE_LVDT, COIL_OPEN FLT_MCE_COIL_OPEN, COIL_SHORT
 *      FLT_MCE_COIL_SHORT, PWR_STAGE FLT_MCE_PWR_STAGE, ISENSE FLT_MCE_ISENSE, OVERTEMP
 *      FLT_MCE_OVERTEMP, UNDERVOLT FLT_MCE_UNDERVOLT, TEMP_WARN FLT_MCE_TEMP_WARN and PBIT
 *      FLT_MCE_PBIT, with detail actuator * 16 + lane.
 * @llr LLR-FCS-ACT-031 For a channel with data, the findings of its lane shall set their own
 *      faults: HALT FLT_MCE_HALT, BUS FLT_MCE_BUS_LOSS, INVALID FLT_MCE_STATUS_INVALID, LOST
 *      FLT_MCE_NO_STATUS and FFIGHT FLT_ACT_FORCE_FIGHT.
 * @trace HLR-FCS-179, HLR-FCS-182
 */
static void channel_faults(fcs_p2_t *p2, azos_u8 a, azos_u8 k, const fcs_act_chan_t *c)
{
    azos_u8 d = ACT_DETAIL(a, k);
    azos_bool valid = (c->state >= FCS_CH_TEST) && (c->state <= FCS_CH_FAILED);
    azos_u16 b = valid ? c->bit : 0u;
    FCS_FAULT_IF(p2, FLT_MCE_CMD_TIMEOUT, d, (b & HAL_MCE_BIT_CMD_TIMEOUT) != 0u);
    FCS_FAULT_IF(p2, FLT_MCE_CMD_INVALID, d, (b & HAL_MCE_BIT_CMD_INVALID) != 0u);
    FCS_FAULT_IF(p2, FLT_MCE_LVDT, d, (b & HAL_MCE_BIT_LVDT) != 0u);
    FCS_FAULT_IF(p2, FLT_MCE_COIL_OPEN, d, (b & HAL_MCE_BIT_COIL_OPEN) != 0u);
    FCS_FAULT_IF(p2, FLT_MCE_COIL_SHORT, d, (b & HAL_MCE_BIT_COIL_SHORT) != 0u);
    FCS_FAULT_IF(p2, FLT_MCE_PWR_STAGE, d, (b & HAL_MCE_BIT_PWR_STAGE) != 0u);
    FCS_FAULT_IF(p2, FLT_MCE_ISENSE, d, (b & HAL_MCE_BIT_ISENSE) != 0u);
    FCS_FAULT_IF(p2, FLT_MCE_OVERTEMP, d, (b & HAL_MCE_BIT_OVERTEMP) != 0u);
    FCS_FAULT_IF(p2, FLT_MCE_UNDERVOLT, d, (b & HAL_MCE_BIT_UNDERVOLT) != 0u);
    FCS_FAULT_IF(p2, FLT_MCE_TEMP_WARN, d, (b & HAL_MCE_BIT_TEMP_WARN) != 0u);
    FCS_FAULT_IF(p2, FLT_MCE_PBIT, d, (b & HAL_MCE_BIT_PBIT) != 0u);
    FCS_FAULT_IF(p2, FLT_MCE_HALT, d, (c->flags & FCS_ACTF_HALT) != 0u);
    FCS_FAULT_IF(p2, FLT_MCE_BUS_LOSS, d, (c->flags & FCS_ACTF_BUS) != 0u);
    FCS_FAULT_IF(p2, FLT_MCE_STATUS_INVALID, d, (c->flags & FCS_ACTF_INVALID) != 0u);
    FCS_FAULT_IF(p2, FLT_MCE_NO_STATUS, d, (c->flags & FCS_ACTF_LOST) != 0u);
    FCS_FAULT_IF(p2, FLT_ACT_FORCE_FIGHT, d, (c->flags & FCS_ACTF_FFIGHT) != 0u);
}

/**
 * @brief Actuator faults (continuous BIT).
 *
 * @llr LLR-FCS-ACT-032 With a fresh FCS status, each actuator finding shall set its own fault:
 *      JAM FLT_ACT_RAM_JAM, SPOOL FLT_ACT_SPOOL_JAM, NOCHAN FLT_ACT_NO_CHANNEL (detail actuator),
 *      BYP1 FLT_ACT_BYPASS1 and BYP2 FLT_ACT_BYPASS2 (detail actuator); then each channel with data
 *      shall be checked as in LLR-FCS-ACT-030 and LLR-FCS-ACT-031.
 * @trace HLR-FCS-178, HLR-FCS-179
 */
void fcs_act_cbit(fcs_lane_t *l)
{
    fcs_p2_t *p2 = &l->p2;
    azos_u8 a;
    azos_u8 k;
    if (!p2->fcs_ok) {
        return;
    }
    for (a = 0u; a < HAL_ACTS; a++) {
        fcs_act_unit_t u;
        fcs_act_view_unit(p2->fcs.act, a, &u);
        FCS_FAULT_IF(p2, FLT_ACT_RAM_JAM, a, (u.flags & FCS_ACTU_JAM) != 0u);
        FCS_FAULT_IF(p2, FLT_ACT_SPOOL_JAM, a, (u.flags & FCS_ACTU_SPOOL) != 0u);
        FCS_FAULT_IF(p2, FLT_ACT_NO_CHANNEL, a, (u.flags & FCS_ACTU_NOCHAN) != 0u);
        FCS_FAULT_IF(p2, FLT_ACT_BYPASS1, a, (u.flags & FCS_ACTU_BYP1) != 0u);
        FCS_FAULT_IF(p2, FLT_ACT_BYPASS2, a, (u.flags & FCS_ACTU_BYP2) != 0u);
        for (k = 0u; k < HAL_LANES; k++) {
            fcs_act_chan_t c;
            fcs_act_view_chan(p2->fcs.act, a, k, &c);
            if (c.state != FCS_CH_NO_DATA) {
                channel_faults(p2, a, k, &c);
            }
        }
    }
}

/**
 * @brief Crew alerts of the actuators.
 *
 * @llr LLR-FCS-ACT-033 ACT <actuator> FAIL shall be shown while the actuator is jammed, has no
 *      engaged channel while this lane is engaged, or, in flight, has both bypass valves open.
 * @llr LLR-FCS-ACT-034 ACT <actuator> DEGRADED shall be shown, when ACT <actuator> FAIL is not,
 *      while its main control valve slide is jammed, a bypass valve is open with pressure, or a
 *      channel with data reports a failing MCE BIT bit (HAL_MCE_BIT_FAILING) in a valid state or
 *      a halt, bus-loss, invalid-status, lost-status or force-fight finding. A channel that is
 *      only disengaged (lane disengaged, standby) shall not raise it.
 * @trace HLR-FCS-180, HLR-FCS-181
 */
void fcs_act_cas(const fcs_lane_t *l, azos_bool cond[CAS_COUNT])
{
    const fcs_p2_t *p2 = &l->p2;
    azos_u8 a;
    azos_u8 k;
    if (!p2->fcs_ok) {
        return;
    }
    for (a = 0u; a < HAL_ACTS; a++) {
        fcs_act_unit_t u;
        azos_bool fail;
        azos_bool deg;
        fcs_act_view_unit(p2->fcs.act, a, &u);
        fail = ((u.flags & (FCS_ACTU_JAM | FCS_ACTU_NOCHAN)) != 0u) ||
               (!p2->fcs.on_ground && ((u.flags & FCS_ACTU_UNPOWERED) != 0u));
        deg = (u.flags & (FCS_ACTU_SPOOL | FCS_ACTU_BYP1 | FCS_ACTU_BYP2)) != 0u;
        for (k = 0u; k < HAL_LANES; k++) {
            fcs_act_chan_t c;
            azos_bool valid;
            fcs_act_view_chan(p2->fcs.act, a, k, &c);
            valid = (c.state >= FCS_CH_TEST) && (c.state <= FCS_CH_FAILED);
            if ((valid && ((c.bit & HAL_MCE_BIT_FAILING) != 0u)) ||
                ((c.flags & (FCS_ACTF_HALT | FCS_ACTF_BUS | FCS_ACTF_INVALID | FCS_ACTF_LOST | FCS_ACTF_FFIGHT)) != 0u)) {
                deg = true;
            }
        }
        cond[(azos_u8)CAS_ACT_FWD_FAIL + a] = fail;
        cond[(azos_u8)CAS_ACT_FWD_DEG + a] = deg && !fail;
    }
}
