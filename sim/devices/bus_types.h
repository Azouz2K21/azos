/**
 * @file bus_types.h
 * @brief State of the simulator's avionics bus models (sim/devices): the ARINC 429 sensor
 *        transmitters, the per-lane CAN bus with its remote nodes (actuator MCEs, engine
 *        interface units, drive-train and fuel units), the CCDL link, the SPI and I2C board
 *        devices, injected bus faults and the bus monitor. One ::sim_buses_t lives in world_t.
 */
#ifndef SIM_BUS_TYPES_H
#define SIM_BUS_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#include "dev_params.h"
#include "hal_sitl.h"

/** Buses (and board devices) of a lane that faults can be injected into. The first five are the
 *  ARINC 429 receivers in BP_A429_CH_* order. */
enum {
    BUS_AHRS = 0, BUS_ADC, BUS_RA, BUS_GNSS, BUS_WRAP, BUS_CAN, BUS_CCDL, BUS_IMU, BUS_AIN, BUS_MAG,
    BUS_I2C, BUS_BOARD, BUS_DIN, BUS_N
};

/** Bus fault kinds. */
enum {
    BF_NONE = 0, BF_BER, BF_DROP, BF_BABBLE, BF_STUCK, BF_LABEL, BF_SSM, BF_SDI, BF_OFF, BF_BUSOFF,
    BF_CRC, BF_RCI, BF_DLC, BF_ECHO, BF_NACK, BF_TEMP, BF_VOLT, BF_CURRENT, BF_FRAM, BF_SWITCH, BF_N
};

/** One injected bus fault. */
typedef struct {
    uint8_t kind;     /**< BF_*. */
    double value;     /**< Rate, fraction, probability, temperature, voltage, current, page or engine. */
    bool done;        /**< One-shot faults: applied. */
} bus_fault_t;

/** One ARINC 429 word on the wire. */
typedef struct {
    uint32_t word;    /**< Word. */
    uint64_t t_end;   /**< End of its transmission, us. */
} dev_a429_fly_t;

/** One ARINC 429 line (transmitter to a lane receiver). */
typedef struct {
    dev_a429_fly_t q[DP_A429_QUEUE]; /**< Words in flight, oldest first. */
    uint8_t head;                    /**< Oldest. */
    uint8_t n;                       /**< Count. */
    uint64_t busy_us;                /**< Transmitter busy until, us. */
} dev_a429_line_t;

/** One CAN frame waiting for the bus. */
typedef struct {
    can_frame_t f;     /**< Frame. */
    uint64_t ready_us; /**< Queued at, us. */
    bool fcc;          /**< Sent by the lane's flight control computer. */
} dev_can_pend_t;

/** One completed CAN frame waiting for the lane's next tick. */
typedef struct {
    can_frame_t f;     /**< Frame. */
    uint64_t t_end;    /**< End of frame, us. */
} dev_can_dlv_t;

/** One MCE channel (the lane's channel of a smart actuator). */
typedef struct {
    e2e_rx_t rx;       /**< Command E2E receiver. */
    uint64_t cmd_us;   /**< Last valid command, us. */
    bool have;         /**< A valid command has arrived since power-up. */
    float pos;         /**< Commanded position. */
    bool engage;       /**< Engage flag of the last valid command. */
    uint8_t state;     /**< BP_MCE_*. */
    uint16_t bit;      /**< BIT word. */
} dev_mce_t;

/** One engine interface unit channel. */
typedef struct {
    e2e_rx_t rx;       /**< Command E2E receiver. */
    uint64_t cmd_us;   /**< Last valid command, us. */
    bool have;         /**< A valid command has arrived since power-up. */
    float wf;          /**< Fuel demand 0..1. */
    uint8_t flags;     /**< Command flags (BP_F_ENG_*). */
} dev_eiu_t;

/** The CAN bus of a lane. */
typedef struct {
    dev_can_pend_t pend[DP_CAN_PENDING];   /**< Frames waiting for arbitration. */
    uint8_t n_pend;                        /**< Count. */
    dev_can_dlv_t dlv[DP_CAN_DELIVER];     /**< Frames for the lane's controller, oldest first. */
    uint8_t dlv_head;                      /**< Oldest. */
    uint8_t dlv_n;                         /**< Count. */
    uint64_t bus_us;                       /**< Bus busy until, us. */
    uint64_t next_us[BR_N];                /**< Next transmission of each node message, us. */
    e2e_tx_t tx[BR_N];                     /**< Node message counters. */
    dev_mce_t mce[HAL_ACTS];               /**< MCE channels. */
    dev_eiu_t eiu[HAL_ENGINES];            /**< EIU channels. */
    uint64_t recover_us;                   /**< Bus-off recovery complete at, us (0: not recovering). */
    bool inited;                           /**< Schedules started. */
} dev_can_t;

/** Placeholder raw signals (the lead connects the sensor and engine models after merging). */
typedef struct {
    double p_total_pa, p_static_pa;     /**< Pitot total and static pressure, Pa. */
    double tat_c, sat_c;                /**< Total and static air temperature, deg C. */
    uint8_t probe_dis;                  /**< Probe heat discretes (BP_DIS_*). */
    double mag_nt[3];                   /**< Magnetic field, body axes, nT. */
    double mag_temp_c;                  /**< Magnetometer temperature, deg C. */
    double imu_temp_c;                  /**< IMU temperature, deg C. */
    double act_current[HAL_ACTS];       /**< MCE motor current, A. */
    double act_temp[HAL_ACTS];          /**< MCE temperature, deg C. */
    double act_force[HAL_ACTS];         /**< Force-fight level, %. */
    double eng_oil_temp[HAL_ENGINES];   /**< Engine oil temperature, deg C. */
    double eng_vib[HAL_ENGINES];        /**< Engine vibration, in/s. */
    bool eng_chip[HAL_ENGINES];         /**< Engine chip detector. */
    double eng_n2[HAL_ENGINES];         /**< Power turbine speed, %. */
    double eng_ff[HAL_ENGINES];         /**< Fuel flow, kg/h. */
    double eng_fuel_p[HAL_ENGINES];     /**< Fuel pressure, bar. */
    double mgb_oil_p, mgb_oil_t, tgb_oil_t, tgb_oil_p; /**< Gearbox oil, bar and deg C. */
    double mgb_vib, tgb_vib;            /**< Gearbox vibration, in/s. */
    uint8_t chips;                      /**< Gearbox chip detectors (BP_F_CHIP*). */
    double fuel_temp;                   /**< Fuel temperature, deg C. */
    double board_temp_c;                /**< Lane board temperature, deg C. */
    double lane_current_a;              /**< Lane supply current, A. */
} dev_raw_t;

/** Traffic statistics of one bus of a lane. */
typedef struct {
    uint32_t frames;      /**< Frames since start. */
    uint32_t errors;      /**< Frames corrupted, lost or rejected on the wire since start. */
    uint64_t bits;        /**< Bit times in the present window. */
    uint64_t win_us;      /**< Start of the present window, us. */
    double load;          /**< Load of the last complete window, 0..1. */
    double fps;           /**< Frames per second of the last complete window. */
    uint32_t win_frames;  /**< Frames in the present window. */
} dev_stat_t;

/** Bus devices of one lane. */
typedef struct {
    void *world;                            /**< Owning world (for the transfer functions). */
    uint8_t lane;                           /**< Lane index. */
    bus_fault_t f[BUS_N];                   /**< Injected faults. */
    dev_a429_line_t a429[BP_A429_RX_CH];    /**< ARINC 429 lines into the receivers. */
    uint64_t a429_next[BA_N];               /**< Next transmission of each label, us. */
    uint64_t gnss_us;                       /**< Last GNSS fix sent, us. */
    hal_gnss_t gnss_sent;                   /**< Its values. */
    bool a429_inited;                       /**< Schedules started. */
    dev_can_t can;                          /**< CAN bus. */
    hdlc_rx_t ccdl_mon;                     /**< Monitor deframer of the lane's CCDL transmitter. */
    uint8_t imu_last[BP_ADIS_LEN];          /**< Last IMU burst (stuck fault). */
    bool imu_have;                          /**< imu_last holds a burst. */
    uint8_t ina_ptr;                        /**< INA226 register pointer. */
    uint8_t tmp_ptr;                        /**< TMP117 register pointer. */
    dev_raw_t raw;                          /**< Placeholder raw signals. */
    dev_stat_t st[BUS_N];                   /**< Traffic statistics. */
} dev_lane_t;

/** One frame seen by the bus monitor. */
typedef struct {
    uint64_t t_us;               /**< Time, us. */
    uint32_t id;                 /**< Label, CAN identifier, CCDL lane/channel, chip select or I2C address. */
    uint8_t lane;                /**< Lane. */
    uint8_t bus;                 /**< BUS_*. */
    uint8_t len;                 /**< Bytes on the wire (payload for CAN and CCDL). */
    uint8_t err;                 /**< 1 when corrupted or rejected. */
    uint8_t data[DP_MON_DATA];   /**< First bytes (an ARINC 429 word: least significant byte first). */
} busmon_rec_t;

/** Latest frame of one identifier. */
typedef struct {
    busmon_rec_t r;              /**< Latest frame. */
    uint32_t count;              /**< Frames since start. */
    uint32_t win_count;          /**< Frames in the present window. */
    double rate;                 /**< Frames per second of the last complete window. */
    bool used;                   /**< Entry in use. */
} busmon_id_t;

/** Bus monitor. */
typedef struct {
    busmon_rec_t log[DP_MON_LOG];   /**< Frames, oldest overwritten. */
    uint32_t head;                  /**< Next record. */
    uint32_t count;                 /**< Records written since start. */
    uint32_t sent;                  /**< Records already sent to the ground station. */
    busmon_id_t ids[DP_MON_IDS];    /**< Latest frame per identifier. */
    uint64_t win_us;                /**< Start of the present rate window, us. */
} busmon_t;

/** All bus models. */
typedef struct {
    dev_lane_t lane[HAL_LANES];     /**< Devices of each lane. */
    busmon_t mon;                   /**< Monitor. */
    int8_t watch;                   /**< Lane streamed to the ground station (-1: none). */
    double fuel_kg[HAL_ENGINES];    /**< Fuel quantity per tank (placeholder), kg. */
    uint32_t rng;                   /**< Random state of the fault models. */
} sim_buses_t;

#endif /* SIM_BUS_TYPES_H */
