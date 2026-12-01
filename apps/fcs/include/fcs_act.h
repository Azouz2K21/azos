/**
 * @file fcs_act.h
 * @brief Actuator management: the lane's MCE channels, force-fight equalisation and monitoring.
 *
 * Every actuator has one Motor Control Electronics (MCE) channel per lane (hal.h). In partition
 * P0 each lane commands its own channel of each actuator over the actuator bus, accepts the
 * channel's status, exchanges its channel data with the other lanes over the CCDL, equalises the
 * force fight between the channels and commands its own channel off when it fights the others.
 * Partition P2 turns the result into faults and crew alerts (fcs_act_health.c).
 *
 * Serialised data are written and read byte by byte (little-endian), never as structures.
 */
#ifndef FCS_ACT_H
#define FCS_ACT_H

#include <stdbool.h>
#include <stdint.h>

#include "fcs_types.h"
#include "hal.h"

/** FCS view of an MCE channel (fcs_act_chan_t::state). */
enum {
    FCS_CH_NO_DATA = 0u, /**< No information (the owning lane is silent). */
    FCS_CH_TEST = 1u,    /**< Self-test (HAL_MCE_ST_TEST). */
    FCS_CH_STANDBY = 2u, /**< Standby (HAL_MCE_ST_STANDBY). */
    FCS_CH_ENGAGED = 3u, /**< Engaged (HAL_MCE_ST_ENGAGED). */
    FCS_CH_FAILED = 4u,  /**< Failed (HAL_MCE_ST_FAILED). */
    FCS_CH_LOST = 5u     /**< The owning lane receives no valid status. */
};

/* Findings of the owning lane on a channel (fcs_act_chan_t::flags). */
#define FCS_ACTF_LOST 0x01u      /**< No status; cause unknown. */
#define FCS_ACTF_HALT 0x02u      /**< No status and silent on the cross-channel link: halted. */
#define FCS_ACTF_BUS 0x04u       /**< No status but alive on the cross-channel link: bus lost. */
#define FCS_ACTF_INVALID 0x08u   /**< Status words fail their check word. */
#define FCS_ACTF_FFIGHT 0x10u    /**< Fights the other channels. */
#define FCS_ACTF_DISENGAGE 0x20u /**< Commanded off by its lane (latched until an FCC reset). */

/* Actuator findings (fcs_act_unit_t::flags). */
#define FCS_ACTU_JAM 0x01u       /**< Ram jammed. */
#define FCS_ACTU_SPOOL 0x02u     /**< Main control valve primary slide jammed (secondary slide moved). */
#define FCS_ACTU_BYP1 0x04u      /**< Bypass of half 1 open with system 1 pressurised. */
#define FCS_ACTU_BYP2 0x08u      /**< Bypass of half 2 open with system 2 pressurised. */
#define FCS_ACTU_NOCHAN 0x10u    /**< No channel engaged while this lane is engaged. */
#define FCS_ACTU_UNPOWERED 0x20u /**< Both halves bypassed: no hydraulic power. */

/** One MCE channel as a lane sees it. */
typedef struct {
    uint8_t state;     /**< FCS_CH_*. */
    uint8_t flags;     /**< FCS_ACTF_*. */
    uint8_t xalive;    /**< Cross-channel link bits reported by the channel. */
    uint8_t disc;      /**< HAL_MCE_DISC_* reported by the channel. */
    uint16_t bit;      /**< HAL_MCE_BIT_* (low 16 bits) reported by the channel. */
    float current;     /**< Channel current, A. */
} fcs_act_chan_t;

/** One actuator as a lane sees it. */
typedef struct {
    float eq;          /**< This lane's equalisation offset, normalised. */
    float ff_pct;      /**< Force fight: half the spread of the engaged channels' currents, % rated. */
    uint8_t flags;     /**< FCS_ACTU_*. */
} fcs_act_unit_t;

/** Actuator management data of P0. */
typedef struct {
    uint8_t seq;                              /**< Command sequence number. */
    hal_mce_status_t st[HAL_ACTS];            /**< Last accepted status of the own channels. */
    bool have[HAL_ACTS];                      /**< A status was accepted since start. */
    uint16_t last_seq[HAL_ACTS];              /**< Sequence number of the last status seen. */
    uint8_t stale[HAL_ACTS];                  /**< Frames without a fresh, intact status. */
    uint8_t bad[HAL_ACTS];                    /**< Consecutive statuses failing the check word. */
    fcs_act_chan_t ch[HAL_ACTS][HAL_LANES];   /**< Every channel (own: status; others: CCDL). */
    fcs_act_unit_t unit[HAL_ACTS];            /**< Every actuator. */
    bool disengage[HAL_ACTS];                 /**< Own channel commanded off (latched). */
    uint8_t ff_count[HAL_ACTS];               /**< Force-fight persistence. */
    uint8_t byp_count[HAL_ACTS][HAL_HYD];     /**< Uncommanded-bypass persistence. */
    uint8_t nochan_count[HAL_ACTS];           /**< No-channel persistence. */
    uint32_t reset_seen;                      /**< FCC reset count handled. */
    uint8_t reset_frames;                     /**< Frames left with the reset request. */
} fcs_act_p0_t;

/** Check word of an MCE command (hal.h serialisation), with azos_crc32. */
uint32_t fcs_act_cmd_check(uint8_t act, uint8_t lane, const hal_mce_cmd_t *c);
/** Check word of an MCE status (hal.h serialisation), with azos_crc32. */
uint32_t fcs_act_status_check(uint8_t act, uint8_t lane, const hal_mce_status_t *st);
/** P0 input: accept the own channels' statuses and classify them. */
void fcs_act_input(fcs_act_p0_t *A, uint8_t lane, const hal_act_fb_t *fb, const ccdl_cmd_msg_t rx[HAL_LANES],
                   const bool fresh[HAL_LANES]);
/** P0: own channel records for the CCDL command message. */
void fcs_act_pack_ccdl(const fcs_act_p0_t *A, uint8_t lane, uint8_t out[FCS_ACT_CCDL_BYTES]);
/**
 * P0 output: take the other lanes' channel records, equalise, monitor force fight and the
 * actuators, and build the bus commands of the own channels (cmd->mce) from cmd->pos.
 */
void fcs_act_output(fcs_act_p0_t *A, uint8_t lane, bool engaged, const msg_health_to_fcs_t *health,
                    const ccdl_cmd_msg_t rx[HAL_LANES], const bool fresh[HAL_LANES], const float hyd[HAL_HYD],
                    hal_act_cmd_t *cmd);
/** P0: the view of every channel and actuator for P2 and telemetry. */
void fcs_act_pack_view(const fcs_act_p0_t *A, uint8_t out[FCS_ACT_VIEW_BYTES]);
/** Read one channel from a view. */
void fcs_act_view_chan(const uint8_t view[FCS_ACT_VIEW_BYTES], uint8_t act, uint8_t lane, fcs_act_chan_t *out);
/** Read one actuator from a view. */
void fcs_act_view_unit(const uint8_t view[FCS_ACT_VIEW_BYTES], uint8_t act, fcs_act_unit_t *out);

/* P2 (fcs_act_health.c): fcs_act_cbit and fcs_act_cas, declared in fcs_internal.h. */

#endif /* FCS_ACT_H */
