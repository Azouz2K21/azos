/**
 * @file hal_sitl.h
 * @brief Software-in-the-loop HAL: the lane's devices are a block of "registers" that the
 *        simulator writes (sensor inputs) and reads (actuator and engine outputs).
 *
 * The simulator owns one ::hal_sitl_io_t per lane and plays the part of the hardware. Sensors,
 * engines, actuators and the other lanes are reached through the bus hardware registers ::hw
 * (ARINC 429, CAN, CCDL UART, SPI, I2C, discretes): the simulator's device models encode the
 * device values below into wire frames, and the HAL drivers (hal_sitl_bus.c) decode and check
 * them. The cockpit selections, maintenance port and telemetry bus are still plain registers.
 */
#ifndef HAL_SITL_H
#define HAL_SITL_H

#include "azos/azos_types.h"
#include "hal.h"
#include "hal_sitl_bus.h"

/* Maintenance reply lines buffered for the simulator: HAL_SITL_MAINT_LINES (bus_params.h). */

/** One CCDL mailbox. */
typedef struct {
    azos_u8 data[HAL_CCDL_MAX]; /**< Message. */
    azos_u16 len;               /**< Length, 0 when empty. */
    azos_u32 count;             /**< Messages written. */
} hal_sitl_mailbox_t;

/** Device registers of one lane. */
typedef struct {
    /* Device values written by the simulator; its device models put them on the buses. */
    azos_u8 lane_id;                       /**< Lane strapping. */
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
    azos_bool imu_ok, ahrs_ok, air_ok, radalt_ok, gnss_ok, inc_ok, rotor_ok; /**< Device valid. */
    azos_bool eng_ok[HAL_ENGINES];         /**< Engine data valid. */
    azos_bool act_fb_ok;                   /**< Actuator feedback valid. */
    /* Engine monitoring, transmission and fuel sensors: put on CAN-B by the simulator's EIU, DMU
     * and FQU models (engine data 2 and 3, drive train 1-3, fuel quantity and switches). */
    hal_engine_mon_t eng_mon[HAL_ENGINES]; /**< Engine monitoring sensors. */
    hal_drivetrain_t drivetrain;           /**< Transmission sensors. */
    hal_fuel_t fuel;                       /**< Fuel system sensors. */
    azos_bool eng_mon_ok[HAL_ENGINES];     /**< Engine monitoring data valid. */
    azos_bool drivetrain_ok, fuel_ok;      /**< Transmission and fuel data valid. */
    /* Electrical power system: put on CAN-B by the simulator's electrical power monitor model
     * (electrical voltage, current, battery charge and status messages). */
    hal_elec_t elec;                       /**< Electrical power system as its monitor measures it. */
    azos_bool elec_ok;                     /**< Electrical power monitor data valid. */
    /* Magnetometer: put in its SPI frame by the simulator's device model (the IMU temperature,
     * status and self-test go in the IMU burst, the raw air data in ARINC 429 labels 242, 246,
     * 211, 263 and 264). */
    hal_mag_t mag;                         /**< Magnetometer. */
    azos_bool mag_ok;                      /**< Magnetometer valid. */
    hal_sitl_mailbox_t ccdl_rx[HAL_LANES][HAL_CCDL_CHANNELS]; /**< Decoded by the HAL from the CCDL, by sender and channel. */
    hal_sitl_mailbox_t vis_rx;             /**< Last report decoded by the HAL from the vision computer's link. */
    azos_u32 vis_bad;                      /**< Frames of that link refused (FCS, abort, length, address, control or channel). */
    azos_char maint_in[HAL_MAINT_MAX];     /**< Maintenance line waiting for the lane. */
    azos_u16 maint_in_len;                 /**< Its length, 0 when none. */
    azos_bool fail_ram, fail_rom, fail_wdg, fail_io; /**< BIT failure injection. */
    hal_route_t route;                     /**< Mission data loader: latest uploaded route (sent on CAN-B in segments). */
    azos_bool route_ok;                    /**< A route has been uploaded. */
    hal_obstacles_t obst;                  /**< Mission data loader: latest obstacle list uploaded with the route (sent on CAN-B in segments). */
    azos_bool obst_ok;                     /**< An obstacle list has been uploaded. */
    azos_u32 rom_crc;                      /**< Program CRC stored at build time. */
    /* Outputs. act_cmd and eng_cmd are written by the simulator's actuator (MCE) and engine
     * interface models from the CAN commands they receive, not by the HAL. */
    hal_act_cmd_t act_cmd;                 /**< Servo commands as received by the MCEs (engage: interlock). */
    hal_engine_cmd_t eng_cmd;              /**< Engine commands as received by the EIUs. */
    hal_annunc_t annunc;                   /**< Crew annunciator outputs. */
    hal_inceptor_cue_t cue;                /**< Active-inceptor tactile cues (last accepted write). */
    azos_u32 cue_writes;                   /**< Cue writes accepted. */
    azos_u32 cue_rejects;                  /**< Cue writes rejected by the range check. */
    hal_sitl_mailbox_t ccdl_tx[HAL_CCDL_CHANNELS]; /**< Sent, by channel. */
    azos_u8 bus[HAL_BUS_MAX];              /**< Last data-bus message. */
    azos_u16 bus_len;                      /**< Its length. */
    azos_u32 bus_count;                    /**< Messages sent. */
    azos_char maint_out[HAL_SITL_MAINT_LINES][HAL_MAINT_MAX]; /**< Reply lines not yet collected. */
    azos_u8 maint_out_n;                   /**< Number of lines. */
    /* Non-volatile memory. */
    azos_u8 nvm[HAL_NVM_SIZE];             /**< Contents. */
    azos_bool nvm_dirty;                   /**< Written since the simulator last saved it. */
    /* Bus hardware and HAL bus driver state. */
    hal_sitl_hw_t hw;                      /**< Bus hardware registers. */
    hal_sitl_drv_t drv;                    /**< HAL bus driver state. */
    /* Fault injection of processor time (simulator command "fault os <lane> overrun|stall"). */
    azos_u32 inject_cpu_us;                /**< Processor time the next IMU read keeps busy, us. */
    azos_u32 inject_wait_us;               /**< Real time the next IMU read waits, us. */
} hal_sitl_io_t;

void hal_sitl_bind(hal_t *hal, hal_sitl_io_t *io);

/* HAL operations implemented by the bus drivers (hal_sitl_bus.c); ctx is the register block. */
hal_status_t hal_sitl_imu_read(void *ctx, hal_imu_t *out);
hal_status_t hal_sitl_vis_recv(void *ctx, azos_u8 *buf, azos_u16 size, azos_u16 *len, azos_u32 *count, azos_u32 *refused);
hal_status_t hal_sitl_ecu_write(void *ctx, const hal_ecu_sup_t *sup);
hal_status_t hal_sitl_ecu_read(void *ctx, azos_u8 eng, azos_u8 ch, hal_ecu_status_t *out);
hal_status_t hal_sitl_ahrs_read(void *ctx, hal_ahrs_t *out);
hal_status_t hal_sitl_air_read(void *ctx, hal_air_t *out);
hal_status_t hal_sitl_radalt_read(void *ctx, hal_radalt_t *out);
hal_status_t hal_sitl_gnss_read(void *ctx, hal_gnss_t *out);
hal_status_t hal_sitl_inceptors_read(void *ctx, hal_inceptors_t *out);
hal_status_t hal_sitl_rotor_read(void *ctx, hal_rotor_t *out);
hal_status_t hal_sitl_engine_read(void *ctx, azos_u8 eng, hal_engine_sens_t *out);
hal_status_t hal_sitl_act_fb_read(void *ctx, hal_act_fb_t *out);
hal_status_t hal_sitl_power_read(void *ctx, hal_power_t *out);
hal_status_t hal_sitl_cockpit_read(void *ctx, hal_cockpit_t *out);
hal_status_t hal_sitl_act_write(void *ctx, const hal_act_cmd_t *cmd);
hal_status_t hal_sitl_engine_write(void *ctx, const hal_engine_cmd_t *cmd);
hal_status_t hal_sitl_ccdl_send(void *ctx, azos_u8 ch, const void *msg, azos_u16 len);
hal_status_t hal_sitl_ccdl_recv(void *ctx, azos_u8 from, azos_u8 ch, void *buf, azos_u16 size, azos_u16 *len);
hal_status_t hal_sitl_nvm_read(void *ctx, azos_u32 addr, void *buf, azos_u32 len);
hal_status_t hal_sitl_nvm_write(void *ctx, azos_u32 addr, const void *buf, azos_u32 len);
hal_status_t hal_sitl_bit_io(void *ctx);
hal_status_t hal_sitl_annunc_write(void *ctx, const hal_annunc_t *a);
hal_status_t hal_sitl_engine_mon_read(void *ctx, azos_u8 eng, hal_engine_mon_t *out);
hal_status_t hal_sitl_drivetrain_read(void *ctx, hal_drivetrain_t *out);
hal_status_t hal_sitl_fuel_read(void *ctx, hal_fuel_t *out);
hal_status_t hal_sitl_mag_read(void *ctx, hal_mag_t *out);
hal_status_t hal_sitl_route_read(void *ctx, hal_route_t *out);
hal_status_t hal_sitl_obstacles_read(void *ctx, hal_obstacles_t *out);
hal_status_t hal_sitl_elec_read(void *ctx, hal_elec_t *out);
void hal_sitl_bus_service(hal_sitl_io_t *r);
/* The FRAM bytes addr..addr+len-1 were written outside the HAL (the processor port's AZOS
 * fault-log window): the NVM CBIT learns those pages again. */
void hal_sitl_nvm_written(hal_sitl_io_t *r, azos_u32 addr, azos_u32 len);

#endif /* HAL_SITL_H */
