/**
 * @file mce_icd.c
 * @brief Actuator-bus protocol: encoder and decoder of the servo command and MCE status frames,
 *        shared by the flight computer HAL and the MCE firmware. See mce_icd.h.
 */
#include "mce_icd.h"

#include "bus_icd.h"

/**
 * @brief Payload of a servo command frame.
 *
 * @llr LLR-HAL-MCE-001 mce_icd_cmd_encode shall pack the position command as field 0 of the
 *      servo command entry (bus_can_pack) with flag BP_F_ACT_ENGAGE when engage is set and
 *      BP_F_ACT_RESET when reset is set.
 * @trace HLR-HAL-062
 */
void mce_icd_cmd_encode(const hal_mce_cmd_t *c, azos_u8 data[BP_CAN_DATA_MAX])
{
    azos_f32 v[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
    azos_u8 flags = 0u;
    v[BP_MCE_F_POS] = c->pos;
    if (c->engage != 0u) {
        flags = (azos_u8)(flags | BP_F_ACT_ENGAGE);
    }
    if (c->reset != 0u) {
        flags = (azos_u8)(flags | BP_F_ACT_RESET);
    }
    bus_can_pack((azos_u8)BC_ACT_CMD, v, flags, data);
}

/**
 * @brief Command of a servo command payload.
 *
 * @llr LLR-HAL-MCE-002 mce_icd_cmd_decode shall give the position of field 0 and the engage and
 *      reset flags of a payload, and return false when the position lies outside
 *      -BP_MCE_CMD_RANGE..BP_MCE_CMD_RANGE.
 * @trace HLR-HAL-062
 */
azos_bool mce_icd_cmd_decode(const azos_u8 data[BP_CAN_DATA_MAX], hal_mce_cmd_t *c)
{
    azos_f32 v[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
    bus_can_unpack((azos_u8)BC_ACT_CMD, data, v);
    c->pos = v[BP_MCE_F_POS];
    c->engage = ((data[BP_E2E_CTR_BYTE] & BP_F_ACT_ENGAGE) != 0u) ? 1u : 0u;
    c->reset = ((data[BP_E2E_CTR_BYTE] & BP_F_ACT_RESET) != 0u) ? 1u : 0u;
    return (v[BP_MCE_F_POS] >= -BP_MCE_CMD_RANGE) && (v[BP_MCE_F_POS] <= BP_MCE_CMD_RANGE);
}

/**
 * @brief Payload of an MCE status 1 frame.
 *
 * @llr LLR-HAL-MCE-003 mce_icd_sts1_encode shall pack the LVDT position and the position command
 *      received as fields 0 and 1 of the status 1 entry with flag BP_F_ACT_LVDT_OK when the LVDT
 *      is valid.
 * @trace HLR-HAL-062
 */
void mce_icd_sts1_encode(const hal_mce_status_t *s, azos_bool lvdt_ok, azos_u8 data[BP_CAN_DATA_MAX])
{
    azos_f32 v[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
    v[BP_MCE_F_POS] = s->pos;
    v[BP_MCE_F_CMD] = s->cmd;
    bus_can_pack((azos_u8)BC_ACT_STS1, v, lvdt_ok ? (azos_u8)BP_F_ACT_LVDT_OK : 0u, data);
}

/**
 * @brief Status fields of an MCE status 1 payload.
 *
 * @llr LLR-HAL-MCE-004 mce_icd_sts1_decode shall give the LVDT position and position command of
 *      fields 0 and 1 and return whether the LVDT-valid flag is set.
 * @trace HLR-HAL-062
 */
azos_bool mce_icd_sts1_decode(const azos_u8 data[BP_CAN_DATA_MAX], hal_mce_status_t *s)
{
    azos_f32 v[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
    bus_can_unpack((azos_u8)BC_ACT_STS1, data, v);
    s->pos = v[BP_MCE_F_POS];
    s->cmd = v[BP_MCE_F_CMD];
    return (data[BP_E2E_CTR_BYTE] & BP_F_ACT_LVDT_OK) != 0u;
}

/**
 * @brief Payload of an MCE status 2 frame.
 *
 * @llr LLR-HAL-MCE-005 mce_icd_sts2_encode shall put the discretes (BP_MCE_DISC_MASK) in the flag
 *      nibble, the BIT word (bits 0-15) in field 0, the link bits (BP_MCE_XALIVE_MASK) with the
 *      state at BP_MCE_STATE_SHIFT in field 1 and the current in field 2 of the status 2 entry.
 *      The discretes HAL_MCE_DISC_BACKUP, HAL_MCE_DISC_BK_LINK, HAL_MCE_DISC_MON_OK and
 *      HAL_MCE_DISC_MON_TRIP shall travel in field 1 as the bits BP_MCE_LINK_BACKUP,
 *      BP_MCE_LINK_BK_LINK, BP_MCE_LINK_MON_OK and BP_MCE_LINK_MON_TRIP.
 *      The current travels in the later status so that the force-fight monitor sees it as late
 *      in the frame as possible.
 * @trace HLR-HAL-062, HLR-HAL-082
 */
void mce_icd_sts2_encode(const hal_mce_status_t *s, azos_u8 data[BP_CAN_DATA_MAX])
{
    azos_f32 v[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
    azos_u32 link = ((azos_u32)s->xalive & BP_MCE_XALIVE_MASK) |
                    (((azos_u32)s->state & BP_MCE_STATE_MASK) << BP_MCE_STATE_SHIFT);
    if ((s->disc & HAL_MCE_DISC_BACKUP) != 0u) {
        link |= BP_MCE_LINK_BACKUP;
    }
    if ((s->disc & HAL_MCE_DISC_BK_LINK) != 0u) {
        link |= BP_MCE_LINK_BK_LINK;
    }
    if ((s->disc & HAL_MCE_DISC_MON_OK) != 0u) {
        link |= BP_MCE_LINK_MON_OK;
    }
    if ((s->disc & HAL_MCE_DISC_MON_TRIP) != 0u) {
        link |= BP_MCE_LINK_MON_TRIP;
    }
    v[BP_MCE_F_BIT] = (azos_f32)(s->bit & BP_MCE_BIT_MASK);
    v[BP_MCE_F_LINK] = (azos_f32)link;
    v[BP_MCE_F_CUR] = s->current;
    bus_can_pack((azos_u8)BC_ACT_STS2, v, (azos_u8)((s->disc & BP_MCE_DISC_MASK) << BP_MCE_DISC_SHIFT), data);
}

/**
 * @brief Status fields of an MCE status 2 payload.
 *
 * @llr LLR-HAL-MCE-006 mce_icd_sts2_decode shall give the discretes (those of the flag nibble and
 *      the four of the link word), BIT word, link bits, state and current written by
 *      mce_icd_sts2_encode.
 * @trace HLR-HAL-062, HLR-HAL-082
 */
void mce_icd_sts2_decode(const azos_u8 data[BP_CAN_DATA_MAX], hal_mce_status_t *s)
{
    azos_f32 v[BP_CAN_FIELDS_MAX] = { 0.0f, 0.0f, 0.0f };
    azos_u32 link;
    bus_can_unpack((azos_u8)BC_ACT_STS2, data, v);
    link = (azos_u32)v[BP_MCE_F_LINK];
    s->bit = (azos_u32)v[BP_MCE_F_BIT];
    s->xalive = (azos_u8)(link & BP_MCE_XALIVE_MASK);
    s->state = (azos_u8)((link >> BP_MCE_STATE_SHIFT) & BP_MCE_STATE_MASK);
    s->disc = (azos_u8)((data[BP_E2E_CTR_BYTE] >> BP_MCE_DISC_SHIFT) & BP_MCE_DISC_MASK);
    if ((link & BP_MCE_LINK_BACKUP) != 0u) {
        s->disc = (azos_u8)(s->disc | HAL_MCE_DISC_BACKUP);
    }
    if ((link & BP_MCE_LINK_BK_LINK) != 0u) {
        s->disc = (azos_u8)(s->disc | HAL_MCE_DISC_BK_LINK);
    }
    if ((link & BP_MCE_LINK_MON_OK) != 0u) {
        s->disc = (azos_u8)(s->disc | HAL_MCE_DISC_MON_OK);
    }
    if ((link & BP_MCE_LINK_MON_TRIP) != 0u) {
        s->disc = (azos_u8)(s->disc | HAL_MCE_DISC_MON_TRIP);
    }
    s->current = v[BP_MCE_F_CUR];
}
