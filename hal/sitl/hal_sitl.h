/**
 * @file hal_sitl.h
 * @brief Software-in-the-loop HAL: the lane's devices are a block of "registers" that the
 *        simulator writes (sensor inputs) and reads (actuator and engine outputs).
 *
 * The simulator owns one ::hal_sitl_io_t per lane and plays the part of the hardware: it
 * fills the input registers before each tick, moves CCDL messages between lanes, and reads
 * the output registers after each tick. The HAL itself only copies data and reports validity,
 * like a device driver.
 */
#ifndef HAL_SITL_H
#define HAL_SITL_H

#include "hal.h"

/** Maintenance reply lines buffered for the simulator. */
#define HAL_SITL_MAINT_LINES 64u

/** One CCDL mailbox. */
typedef struct {
    uint8_t data[HAL_CCDL_MAX]; /**< Message. */
    uint16_t len;               /**< Length, 0 when empty. */
    uint32_t count;             /**< Messages written. */
} hal_sitl_mailbox_t;

/** Device registers of one lane. */
typedef struct {
    /* Inputs written by the simulator. */
    uint8_t lane_id;                       /**< Lane strapping. */
    hal_imu_t imu;                         /**< IMU. */
    hal_ahrs_t ahrs;                       /**< AHRS. */
    hal_air_t air;                         /**< Air data. */
    hal_radalt_t radalt;                   /**< Radar altimeter. */
    hal_gnss_t gnss;                       /**< GNSS. */
    hal_inceptors_t inc;                   /**< Inceptors. */
    hal_rotor_t rotor;                     /**< Rotor speed. */
    hal_engine_sens_t eng[HAL_ENGINES];    /**< Engines. */
    hal_act_fb_t act_fb;                   /**< Actuator feedback. */
    hal_power_t power;                     /**< Power bus. */
    hal_cockpit_t cockpit;                 /**< Cockpit (buttons latched until read). */
    bool imu_ok, ahrs_ok, air_ok, radalt_ok, gnss_ok, inc_ok, rotor_ok; /**< Device valid. */
    bool eng_ok[HAL_ENGINES];              /**< Engine data valid. */
    bool act_fb_ok;                        /**< Actuator feedback valid. */
    hal_engine_mon_t eng_mon[HAL_ENGINES]; /**< Engine monitoring sensors. */
    hal_drivetrain_t drivetrain;           /**< Transmission sensors. */
    hal_fuel_t fuel;                       /**< Fuel system sensors. */
    bool eng_mon_ok[HAL_ENGINES];          /**< Engine monitoring data valid. */
    bool drivetrain_ok, fuel_ok;           /**< Transmission and fuel data valid. */
    hal_sitl_mailbox_t ccdl_rx[HAL_LANES][HAL_CCDL_CHANNELS]; /**< Received, by sender and channel. */
    char maint_in[HAL_MAINT_MAX];          /**< Maintenance line waiting for the lane. */
    uint16_t maint_in_len;                 /**< Its length, 0 when none. */
    bool fail_ram, fail_rom, fail_wdg, fail_io; /**< BIT failure injection. */
    uint32_t rom_crc;                      /**< Program CRC stored at build time. */
    /* Outputs read by the simulator. */
    hal_act_cmd_t act_cmd;                 /**< Servo commands. */
    hal_engine_cmd_t eng_cmd;              /**< Engine commands. */
    hal_annunc_t annunc;                   /**< Crew annunciator outputs. */
    hal_sitl_mailbox_t ccdl_tx[HAL_CCDL_CHANNELS]; /**< Sent, by channel. */
    uint8_t bus[HAL_BUS_MAX];              /**< Last data-bus message. */
    uint16_t bus_len;                      /**< Its length. */
    uint32_t bus_count;                    /**< Messages sent. */
    char maint_out[HAL_SITL_MAINT_LINES][HAL_MAINT_MAX]; /**< Reply lines not yet collected. */
    uint8_t maint_out_n;                   /**< Number of lines. */
    /* Non-volatile memory. */
    uint8_t nvm[HAL_NVM_SIZE];             /**< Contents. */
    bool nvm_dirty;                        /**< Written since the simulator last saved it. */
} hal_sitl_io_t;

void hal_sitl_bind(hal_t *hal, hal_sitl_io_t *io);

#endif /* HAL_SITL_H */
