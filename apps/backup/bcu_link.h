/**
 * @file bcu_link.h
 * @brief Frames of the backup link between the backup control unit and the motor control
 *        electronics (MCE): one command frame from the unit to every MCE channel each 5 ms, one
 *        status frame back from each channel. Serialised byte by byte, most significant byte
 *        first, with a sync byte and a CRC-8 (docs/icd/avionics-buses.md section 11).
 *
 * Command frame (BCU_CMD_BYTES): sync BCU_SYNC_CMD, sequence number, flags (BCU_CMD_F_*), the
 * position commands of FWD, LEFT, RIGHT and TAIL (int16, Q15), CRC-8 of the bytes before it.
 * Status frame (BCU_STS_BYTES): sync BCU_SYNC_STS, identity (actuator x 4 + channel), sequence
 * number, flags (BCU_STS_F_*), ram position (int16, Q15), CRC-8.
 *
 * Used by the unit (bcu.c) and by the model of the MCE firmware in the simulator (sim/mce.c).
 */
#ifndef BCU_LINK_H
#define BCU_LINK_H

#include "azos/azos_types.h"
#include "bcu_params.h"

#ifdef __cplusplus
extern "C" {
#endif

/** A command frame, decoded. */
typedef struct {
    azos_u8 seq;                  /**< Sequence number (+1 per frame, wraps). */
    azos_u8 flags;                /**< BCU_CMD_F_*. */
    azos_s16 pos[BCU_LINK_ACTS];  /**< Position commands FWD, LEFT, RIGHT, TAIL, Q15 (BCU_LINK_ACTS of them). */
} bcu_cmd_frame_t;

/** A status frame, decoded. */
typedef struct {
    azos_u8 act;    /**< Actuator, 0 to 3. */
    azos_u8 ch;     /**< Channel, 0 to BCU_MCE_CH - 1. */
    azos_u8 seq;    /**< Sequence number of the last command frame the channel took. */
    azos_u8 flags;  /**< BCU_STS_F_*. */
    azos_s16 pos;   /**< Ram position from the channel's LVDT, Q15. */
} bcu_sts_frame_t;

azos_u8 bcu_crc8(const azos_u8 *data, azos_u32 len);
void bcu_link_cmd_encode(const bcu_cmd_frame_t *c, azos_u8 out[BCU_CMD_BYTES]);
azos_bool bcu_link_cmd_decode(const azos_u8 in[BCU_CMD_BYTES], bcu_cmd_frame_t *c);
void bcu_link_sts_encode(const bcu_sts_frame_t *s, azos_u8 out[BCU_STS_BYTES]);
azos_bool bcu_link_sts_decode(const azos_u8 in[BCU_STS_BYTES], bcu_sts_frame_t *s);

#ifdef __cplusplus
}
#endif

#endif /* BCU_LINK_H */
