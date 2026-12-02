/**
 * @file mon_link.h
 * @brief Frames between a lane monitor and its lane's motor control electronics (MCE) channels
 *        (docs/icd/avionics-buses.md section 12). Serialised byte by byte, most significant byte
 *        first, with a sync byte and a CRC-8.
 *
 * Tap frame (MON_TAP_BYTES), from each MCE channel to its lane's monitor every 5 ms: sync
 * MON_SYNC_TAP, identity and counter (actuator x MON_TAP_ID_ACT + the alive counter of the lane
 * command frame the command came from), flags (MON_TAP_F_*), the position command the channel took
 * (int16, Q15), CRC-8 of the bytes before it.
 * Status frame (MON_STS_BYTES), from the monitor to the four channels every 5 ms: sync
 * MON_SYNC_STS, sequence number, flags (bits MON_STS_HEARD_MASK: the read-back of each actuator is
 * heard; MON_STS_F_OK, MON_STS_F_TRIP), CRC-8.
 *
 * Used by the monitor (mon.c) and by the model of the MCE firmware in the simulator (sim/mce.c).
 */
#ifndef MON_LINK_H
#define MON_LINK_H

#include "azos/azos_types.h"
#include "mon_params.h"

#ifdef __cplusplus
extern "C" {
#endif

/** A tap frame, decoded. */
typedef struct {
    azos_u8 act;    /**< Actuator, 0 to MON_LINK_ACTS - 1. */
    azos_u8 ctr;    /**< Alive counter of the lane command frame the command came from (4 bits). */
    azos_u8 flags;  /**< MON_TAP_F_*. */
    azos_s16 cmd;   /**< Position command the channel took, Q15. */
} mon_tap_frame_t;

/** A status frame, decoded. */
typedef struct {
    azos_u8 seq;    /**< Sequence number (+1 per frame, wraps). */
    azos_u8 flags;  /**< Heard bits, MON_STS_F_OK, MON_STS_F_TRIP. */
} mon_sts_frame_t;

azos_u8 mon_crc8(const azos_u8 *data, azos_u32 len);
void mon_tap_encode(const mon_tap_frame_t *t, azos_u8 out[MON_TAP_BYTES]);
azos_bool mon_tap_decode(const azos_u8 in[MON_TAP_BYTES], mon_tap_frame_t *t);
void mon_sts_encode(const mon_sts_frame_t *s, azos_u8 out[MON_STS_BYTES]);
azos_bool mon_sts_decode(const azos_u8 in[MON_STS_BYTES], mon_sts_frame_t *s);

#ifdef __cplusplus
}
#endif

#endif /* MON_LINK_H */
