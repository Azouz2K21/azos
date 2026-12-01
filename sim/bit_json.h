/**
 * @file bit_json.h
 * @brief Built-in-test view of the lanes for the ground station (test equipment, host only).
 *
 * The status message already carries each lane's kernel CBIT results and fault log ("os"), the
 * bus CBIT results ("bus_cbit") and the MCE BIT words (frame signals act.<axis>.<lane>.bits).
 * This module adds what a BIT view still needs: the flight software's power-up and initiated BIT
 * (status, step, runs, failures, time of the last result), the runs of its CBIT process, every
 * FCS fault seen since the simulator started (activations, last time, written to the lane's fault
 * log), the latest bus CBIT fault records, the kernel CBIT records in the lane's RAM and NVM
 * fault logs (the status gives only the newest of each log) and, per MCE channel, the BIT bits
 * that came on and when its BIT last reported. The simulator tracks these each step (bit_track_step); they go as
 * the "bit" object of the status message, and the names of the FCS fault codes once per client
 * in {"type":"bit_config"}. Layout: docs/icd/ground-station-protocol.md, "BIT view".
 */
#ifndef SIM_BIT_JSON_H
#define SIM_BIT_JSON_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "actuator.h"
#include "bit_params.h"
#include "world.h"

/** Results of one kind of BIT (power-up or initiated) of one lane. */
typedef struct {
    uint8_t last;   /**< Status when last seen (fcs_bit_status_t). */
    uint32_t runs;  /**< Runs completed (PASS or FAIL) since the simulator started. */
    uint32_t fails; /**< Runs that ended with FAIL. */
    double t;       /**< Simulator time of the last result, s (negative: none yet). */
} bit_run_t;

/** One FCS fault (code and detail) of one lane. */
typedef struct {
    uint16_t code;  /**< fcs_fault_t (16 bits). */
    uint8_t detail; /**< Detail. */
    bool active;    /**< Active when last seen. */
    bool logged;    /**< Queued for the lane's NVM fault log when last seen. */
    uint32_t n;     /**< Activations seen. */
    double t;       /**< Simulator time of the last activation, s. */
} bit_fault_t;

/** One lane. */
typedef struct {
    uint32_t boots;                /**< Boots of the lane when last seen. */
    bit_run_t pbit;                /**< Power-up BIT. */
    bit_run_t ibit;                /**< Initiated BIT. */
    uint32_t cbit_runs;            /**< Releases of the FCS CBIT process when last seen. */
    double cbit_t;                 /**< Simulator time of its last release seen, s (negative: none). */
    bit_fault_t f[BIT_FAULTS_MAX]; /**< Faults seen since the simulator started. */
    uint8_t n;                     /**< Entries used. */
} bit_lane_t;

/** One MCE channel. */
typedef struct {
    uint32_t bit;  /**< BIT word when last seen (HAL_MCE_BIT_*). */
    uint16_t seq;  /**< Status counter when last seen. */
    uint32_t fails; /**< BIT bits that came on since the simulator started. */
    double t_fail; /**< Simulator time of the last one, s (negative: none). */
    double t_run;  /**< Simulator time of the channel's last status word, s (negative: none). */
} bit_chan_t;

/** What the simulator tracks for the BIT view. */
typedef struct {
    bit_lane_t lane[HAL_LANES];    /**< Lanes. */
    bit_chan_t mce[ACT_N][ACT_CH]; /**< MCE channels by actuator and lane. */
} bit_track_t;

/** Start tracking: nothing seen yet. */
void bit_track_init(bit_track_t *b);

/** Look at the lanes and MCE channels after a simulator step. */
void bit_track_step(bit_track_t *b, const world_t *w);

/**
 * Write the "bit" object of the status message into buf; returns its length, or 0 when it does
 * not fit (buf then holds "null").
 */
size_t bit_json_status(const bit_track_t *b, const world_t *w, char *buf, size_t cap);

/** Write the message {"type":"bit_config",...} into buf; returns its length, or 0 when it does not fit. */
size_t bit_json_config(char *buf, size_t cap);

#endif /* SIM_BIT_JSON_H */
