/**
 * @file fcs_cue.h
 * @brief Tactile cueing of the active inceptors (partition P0): data of the cue computation.
 *
 * Each lane computes a collective soft stop at the engine power limit, a collective detent at
 * hover power or trim and a cyclic and pedal shaker at the envelope limits (fcs_cue.c), sends
 * them to the other lanes in its command message, and drives the inceptor-feel hardware with
 * the cross-lane vote through the HAL (hal_ops_t::inceptor_cue_write). Requirements
 * HLR-FCS-190 to HLR-FCS-197.
 */
#ifndef FCS_CUE_H
#define FCS_CUE_H

#include <stdbool.h>
#include <stdint.h>

#include "hal.h"

/** Flags of a lane's cue in its command message (ccdl_cmd_msg_t::cue_flags). */
enum {
    CUE_FLAG_VALID = 1u << 0, /**< Cue computed from valid data (hal_inceptor_cue_t::valid). */
    CUE_FLAG_OEI = 1u << 1    /**< Soft stop at the OEI limits (hal_inceptor_cue_t::oei). */
};

/** Tactile cue faults reported to P2 (msg_fcs_status_t::cue_fault). */
enum {
    CUE_FLT_WRITE = 1u << 0,           /**< The HAL rejected the cue output (FLT_CUE_WRITE). */
    CUE_FLT_ENG = 1u << 1,             /**< Soft stop without valid engine data (FLT_CUE_ENG_DATA). */
    CUE_FLT_NAV = CUE_FLT_ENG << 1u    /**< Shaker without valid attitude or air data (FLT_CUE_NAV_DATA). */
};

/** Cue state of partition P0. */
typedef struct {
    hal_inceptor_cue_t own;   /**< This lane's cue this frame (before the vote). */
    hal_inceptor_cue_t voted; /**< Cue after the cross-lane vote, as written to the HAL. */
    float stop_f;             /**< Filtered soft-stop lever position, 0..1. */ /* rules: allow TYPES -- until azos_types.h */
    float trim_coll;          /**< Trim collective remembered in steady flight, 0..1. */ /* rules: allow TYPES -- until azos_types.h */
    bool stop_init;           /**< stop_f holds a value. */ /* rules: allow TYPES -- until azos_types.h */
    bool trim_ok;             /**< trim_coll holds a value. */ /* rules: allow TYPES -- until azos_types.h */
    uint8_t fault;            /**< CUE_FLT_* bits of this frame. */ /* rules: allow TYPES -- until azos_types.h */
} fcs_cue_state_t;

#endif /* FCS_CUE_H */
