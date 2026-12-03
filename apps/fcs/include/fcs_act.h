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

#include "azos/azos_types.h"
#include "fcs_types.h"
#include "hal.h"

/** FCS view of an MCE channel (fcs_act_chan_t::state). */
enum {
    FCS_CH_NO_DATA = 0u, /**< No information (the owning lane is silent). */
    FCS_CH_TEST,         /**< Self-test (HAL_MCE_ST_TEST). */
    FCS_CH_STANDBY,      /**< Standby (HAL_MCE_ST_STANDBY). */
    FCS_CH_ENGAGED,      /**< Engaged (HAL_MCE_ST_ENGAGED). */
    FCS_CH_FAILED,       /**< Failed (HAL_MCE_ST_FAILED). */
    FCS_CH_LOST          /**< The owning lane receives no valid status. */
};

/* Findings of the owning lane on a channel (fcs_act_chan_t::flags), bits in order. */
/** No status; cause unknown. */
#define FCS_ACTF_LOST 1u
/** No status and silent on the cross-channel link: halted. */
#define FCS_ACTF_HALT (FCS_ACTF_LOST << 1u)
/** No status but alive on the cross-channel link: bus lost. */
#define FCS_ACTF_BUS (FCS_ACTF_HALT << 1u)
/** Status words fail their check word. */
#define FCS_ACTF_INVALID (FCS_ACTF_BUS << 1u)
/** Fights the other channels. */
#define FCS_ACTF_FFIGHT (FCS_ACTF_INVALID << 1u)
/** Commanded off by its lane (latched until an FCC reset). */
#define FCS_ACTF_DISENGAGE (FCS_ACTF_FFIGHT << 1u)

/* Actuator findings (fcs_act_unit_t::flags), bits in order. */
/** Ram jammed. */
#define FCS_ACTU_JAM 1u
/** Main control valve primary slide jammed (secondary slide moved). */
#define FCS_ACTU_SPOOL (FCS_ACTU_JAM << 1u)
/** Bypass of half 1 open with system 1 pressurised. */
#define FCS_ACTU_BYP1 (FCS_ACTU_SPOOL << 1u)
/** Bypass of half 2 open with system 2 pressurised. */
#define FCS_ACTU_BYP2 (FCS_ACTU_BYP1 << 1u)
/** No channel engaged while this lane is engaged. */
#define FCS_ACTU_NOCHAN (FCS_ACTU_BYP2 << 1u)
/** Both halves bypassed: no hydraulic power. */
#define FCS_ACTU_UNPOWERED (FCS_ACTU_NOCHAN << 1u)

/** One MCE channel as a lane sees it. */
typedef struct {
    azos_u8 state;     /**< FCS_CH_*. */
    azos_u8 flags;     /**< FCS_ACTF_*. */
    azos_u8 xalive;    /**< Cross-channel link bits reported by the channel. */
    azos_u8 disc;      /**< HAL_MCE_DISC_* reported by the channel. */
    azos_u16 bit;      /**< HAL_MCE_BIT_* (low 16 bits) reported by the channel. */
    azos_f32 current;  /**< Channel current, A. */
} fcs_act_chan_t;

/** One actuator as a lane sees it. */
typedef struct {
    azos_f32 eq;       /**< This lane's equalisation offset, normalised. */
    azos_f32 ff_pct;   /**< Force fight: half the spread of the engaged channels' currents, % rated. */
    azos_u8 flags;     /**< FCS_ACTU_*. */
} fcs_act_unit_t;

/** Actuator management data of P0. */
typedef struct {
    hal_mce_status_t st[HAL_ACTS];            /**< Last accepted status of the own channels. */
    azos_bool have[HAL_ACTS];                 /**< A status was accepted since start. */
    azos_u16 last_seq[HAL_ACTS];              /**< Sequence number of the last status seen (status 2 frames accepted). */
    azos_u8 stale[HAL_ACTS];                  /**< Frames without a fresh, intact status. */
    azos_u8 bad[HAL_ACTS];                    /**< Status frames rejected in a row (end-to-end check, from the HAL). */
    fcs_act_chan_t ch[HAL_ACTS][HAL_LANES];   /**< Every channel (own: status; others: CCDL). */
    fcs_act_unit_t unit[HAL_ACTS];            /**< Every actuator. */
    azos_bool disengage[HAL_ACTS];            /**< Own channel commanded off (latched). */
    azos_u8 ff_count[HAL_ACTS];               /**< Force-fight persistence. */
    azos_u8 byp_count[HAL_ACTS][HAL_HYD];     /**< Uncommanded-bypass persistence. */
    azos_u8 nochan_count[HAL_ACTS];           /**< No-channel persistence. */
    azos_bool backup;                         /**< An own channel with a fresh status is in backup mode. */
    azos_bool bk_link;                        /**< The backup can take over as far as this lane knows: an own channel with a
                                                   fresh status hears the backup control unit, and so does a known
                                                   channel of every actuator. */
    azos_u16 bk_deaf;                         /**< Bit actuator x FCS_ACT_BK_ID + lane: that channel is known and does not hear it. */
    azos_bool bk_known;                       /**< An own channel has a fresh status. */
    azos_u32 reset_seen;                      /**< FCC reset count handled. */
    azos_u8 reset_frames;                     /**< Frames left with the reset request. */
} fcs_act_p0_t;

/** P0 input: accept the own channels' statuses and classify them. */
void fcs_act_input(fcs_act_p0_t *A, azos_u8 lane, const hal_act_fb_t *fb, const ccdl_cmd_msg_t rx[HAL_LANES],
                   const azos_bool fresh[HAL_LANES]);
/** P0: own channel records for the CCDL command message. */
void fcs_act_pack_ccdl(const fcs_act_p0_t *A, azos_u8 lane, azos_u8 out[FCS_ACT_CCDL_BYTES]);
/**
 * P0 output: take the other lanes' channel records, equalise, monitor force fight and the
 * actuators, and build the bus commands of the own channels (cmd->mce) from cmd->pos.
 */
void fcs_act_output(fcs_act_p0_t *A, azos_u8 lane, azos_bool engaged, const msg_health_to_fcs_t *health,
                    const ccdl_cmd_msg_t rx[HAL_LANES], const azos_bool fresh[HAL_LANES], const azos_f32 hyd[HAL_HYD],
                    hal_act_cmd_t *cmd);
/** P0: the view of every channel and actuator for P2 and telemetry. */
void fcs_act_pack_view(const fcs_act_p0_t *A, azos_u8 out[FCS_ACT_VIEW_BYTES]);
/** Read one channel from a view. */
void fcs_act_view_chan(const azos_u8 view[FCS_ACT_VIEW_BYTES], azos_u8 act, azos_u8 lane, fcs_act_chan_t *out);
/** Read one actuator from a view. */
void fcs_act_view_unit(const azos_u8 view[FCS_ACT_VIEW_BYTES], azos_u8 act, fcs_act_unit_t *out);

/* P2 (fcs_act_health.c): fcs_act_cbit and fcs_act_cas, declared in fcs_internal.h. */

#endif /* FCS_ACT_H */
