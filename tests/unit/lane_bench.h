/**
 * @file lane_bench.h
 * @brief One flight-control lane on a bench: the lane's software and its AZOS instance, with a
 *        HAL whose every operation is a stub the test controls, and no simulator behind it.
 *
 * The test calls the lane's processes itself, one at a time, as the partition that owns them
 * (lb_as), and reads and writes the inter-partition ports as the partition at the other end
 * (lb_write, lb_read). AZOS is initialised but not started: no schedule runs and time stands
 * still until the test moves it (lb_advance_us). That gives a test the frame-by-frame control
 * that the closed loop of the simulator does not: one command of one lane wrong by a chosen
 * amount for a chosen number of frames.
 */
#ifndef LANE_BENCH_H
#define LANE_BENCH_H

#include <stdbool.h>
#include <stdint.h>

#include "azos/azos.h"
#include "fcs_internal.h"
#include "fcs_lane.h"
#include "hal.h"

/** Size of the bench's non-volatile memory, bytes. */
#define LB_NVM_BYTES 8192u

/** The lane and everything its stub HAL returns and records. */
typedef struct {
    fcs_lane_t lane;                 /**< The lane under test. */
    azos_t os;                       /**< Its AZOS instance (initialised, not started). */
    hal_t hal;                       /**< HAL of the stubs below. */
    hal_ops_t ops;                   /**< Operations table: a test may set an entry to NULL. */
    uint8_t id;                      /**< Lane strapping the HAL reports. */

    /* What the HAL returns: each group's values and the status of its read. */
    hal_imu_t imu;                   hal_status_t imu_st;
    hal_ahrs_t ahrs;                 hal_status_t ahrs_st;
    hal_air_t air;                   hal_status_t air_st;
    hal_radalt_t radalt;             hal_status_t radalt_st;
    hal_gnss_t gnss;                 hal_status_t gnss_st;
    hal_inceptors_t inc;             hal_status_t inc_st;
    hal_rotor_t rotor;               hal_status_t rotor_st;
    hal_engine_sens_t eng[HAL_ENGINES]; hal_status_t eng_st[HAL_ENGINES];
    hal_mag_t mag;                   hal_status_t mag_st;
    hal_act_fb_t fb;                 hal_status_t fb_st;
    float wrap_err[HAL_ACTS];        /**< Error of the servo drive read back from the command last
                                          written (0: the drive follows the command). */
    bool wrap_open;                  /**< The drive read back is fb.wrap as the test set it. */
    hal_power_t power;               hal_status_t power_st;
    hal_cockpit_t cockpit;           hal_status_t cockpit_st;
    hal_status_t eng_mon_st;         /**< Engine monitoring sensors (HAL_E_INVALID: none). */
    hal_status_t cue_st;             /**< Result of the tactile cue write. */

    /* CCDL: the message waiting from each lane on each channel (length 0: none). */
    uint8_t rx[HAL_LANES][HAL_CCDL_CHANNELS][HAL_CCDL_MAX];
    uint16_t rx_len[HAL_LANES][HAL_CCDL_CHANNELS];
    uint32_t rx_calls[HAL_LANES][HAL_CCDL_CHANNELS]; /**< Receive calls per lane and channel. */

    /* What the lane wrote. */
    hal_act_cmd_t act;               uint32_t act_writes;  /**< Servo command. */
    hal_engine_cmd_t engcmd;         uint32_t eng_writes;  /**< Engine command. */
    hal_ecu_sup_t sup;               uint32_t sup_writes;  /**< Engine control unit supervision. */
    hal_inceptor_cue_t cue;          uint32_t cue_writes;  /**< Tactile cue. */
    hal_annunc_t annunc;             uint32_t annunc_writes; /**< Annunciators. */
    uint8_t tx[HAL_CCDL_CHANNELS][HAL_CCDL_MAX];     /**< Last CCDL message sent per channel. */
    uint16_t tx_len[HAL_CCDL_CHANNELS];
    uint32_t tx_count[HAL_CCDL_CHANNELS];
    uint8_t nvm[LB_NVM_BYTES];       /**< Non-volatile memory. */
} lane_bench_t;

/** The bench (one lane at a time). */
extern lane_bench_t LB;

/**
 * Put a lane on the bench: clear everything, make every HAL read valid with values at rest,
 * build the lane's configuration (fcs_lane_init) and run the cold start of its four partitions.
 * Returns the status of fcs_lane_init.
 */
azos_status_t lb_init(uint8_t lane, bool simplex);

/** Act as a partition (PART_*) for the calls that follow. */
void lb_as(uint8_t part);

/** Write a message to a sampling port as its source partition; the caller's partition is kept. */
azos_status_t lb_write(uint8_t port, const void *msg, uint16_t size);

/** Read a sampling port as its destination partition; the caller's partition is kept. */
azos_status_t lb_read(uint8_t port, void *msg, uint16_t size);

/** Let AZOS time pass without running anything (whole ticks, rounded up). */
void lb_advance_us(uint32_t us);

/** Put a serialised command message of another lane on CCDL channel 1 for the next receive. */
void lb_rx_cmd(uint8_t from, const ccdl_cmd_msg_t *m);

/** Put a serialised sensor message of another lane on CCDL channel 0 for the next receive. */
void lb_rx_sens(uint8_t from, const ccdl_sensor_msg_t *m);

#endif /* LANE_BENCH_H */
