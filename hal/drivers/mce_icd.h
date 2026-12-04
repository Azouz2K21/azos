/**
 * @file mce_icd.h
 * @brief Actuator-bus protocol between a lane and its channel of each actuator MCE: the one
 *        encoder and decoder of the servo command frame and the two MCE status frames (CAN-A,
 *        docs/icd/avionics-buses.md section "MCE protocol"), used by the HAL of the flight
 *        computer (hal_sitl_bus.c) and by the simulated MCE firmware (sim/mce.c) alike.
 *
 * The functions fill or read bytes 1-7 of the payload (flag nibble and 16-bit fields, scaled by
 * the catalogue entries BC_ACT_CMD, BC_ACT_STS1 and BC_ACT_STS2 of bus_icd.c). Byte 0 (CRC-8)
 * and the counter nibble of byte 1 are the end-to-end protection, added by e2e_protect and
 * checked by e2e_check with the data ID bus_can_data_id(). Requirements: HLR-HAL-062.
 */
#ifndef HAL_MCE_ICD_H
#define HAL_MCE_ICD_H

#include "azos/azos_types.h"
#include "bus_params.h"
#include "hal.h"

#ifdef __cplusplus
extern "C" {
#endif

void mce_icd_cmd_encode(const hal_mce_cmd_t *c, azos_u8 data[BP_CAN_DATA_MAX]);
azos_bool mce_icd_cmd_decode(const azos_u8 data[BP_CAN_DATA_MAX], hal_mce_cmd_t *c);
void mce_icd_sts1_encode(const hal_mce_status_t *s, azos_bool lvdt_ok, azos_u8 data[BP_CAN_DATA_MAX]);
azos_bool mce_icd_sts1_decode(const azos_u8 data[BP_CAN_DATA_MAX], hal_mce_status_t *s);
void mce_icd_sts2_encode(const hal_mce_status_t *s, azos_u8 data[BP_CAN_DATA_MAX]);
void mce_icd_sts2_decode(const azos_u8 data[BP_CAN_DATA_MAX], hal_mce_status_t *s);

#ifdef __cplusplus
}
#endif

#endif /* HAL_MCE_ICD_H */
