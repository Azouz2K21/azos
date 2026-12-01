/**
 * @file fcs_ccdl.h
 * @brief Cross-channel data link messages: the one encoder and decoder of the lane sensor and
 *        lane command messages, with an explicit, versioned byte layout and a CRC-32
 *        (docs/icd/avionics-buses.md, section "CCDL messages"). Used by the lanes (fcs_p0_io.c,
 *        fcs_control.c) and by the simulator's output-relay ballot (sim/world.c).
 */
#ifndef FCS_CCDL_H
#define FCS_CCDL_H

#include "azos/azos_types.h"
#include "fcs_ccdl_params.h"
#include "fcs_types.h"

/** Result of the checks of a received message, in the order they are made. */
typedef enum {
    FCS_CCDL_OK = 0,   /**< Accepted. */
    FCS_CCDL_E_LENGTH, /**< Length is not that of the channel's message. */
    FCS_CCDL_E_CRC,    /**< CRC-32 trailer does not match. */
    FCS_CCDL_E_VERSION, /**< Layout version unknown. */
    FCS_CCDL_E_TYPE,   /**< Message type is not that of the channel. */
    FCS_CCDL_E_LANE,   /**< Lane field is not the sending lane. */
    FCS_CCDL_RESULTS
} fcs_ccdl_result_t;

azos_u16 fcs_ccdl_sens_encode(const ccdl_sensor_msg_t *m, azos_u8 out[FCS_CCDL_SENS_BYTES]);
fcs_ccdl_result_t fcs_ccdl_sens_decode(const azos_u8 *b, azos_u16 len, azos_u8 from, ccdl_sensor_msg_t *m);
azos_u16 fcs_ccdl_cmd_encode(const ccdl_cmd_msg_t *m, azos_u8 out[FCS_CCDL_CMD_BYTES]);
fcs_ccdl_result_t fcs_ccdl_cmd_decode(const azos_u8 *b, azos_u16 len, azos_u8 from, ccdl_cmd_msg_t *m);

#endif /* FCS_CCDL_H */
