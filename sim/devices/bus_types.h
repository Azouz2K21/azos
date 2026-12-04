/**
 * @file bus_types.h
 * @brief State of the simulator's avionics bus models (sim/devices): the ARINC 429 sensor
 *        transmitters, the two CAN buses of each lane with their remote nodes (CAN-A: the
 *        actuator MCEs; CAN-B: engine interface units, drive-train monitoring unit, fuel quantity
 *        unit, mission data loader), the CCDL link, the SPI and I2C board devices, injected bus
 *        faults and the bus monitor. One ::sim_buses_t lives in world_t.
 */
#ifndef SIM_BUS_TYPES_H
#define SIM_BUS_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#include "dev_params.h"
#include "hal_sitl.h"

/** Buses (and board devices) of a lane that faults can be injected into. The first five are the
 *  ARINC 429 receivers in BP_A429_CH_* order; BUS_CAN is CAN-A (actuator bus), BUS_CANB CAN-B
 *  (engine and airframe bus), BUS_CANE CAN-E (engine bus to the engine control units). */
enum {
    BUS_AHRS = 0, BUS_ADC, BUS_RA, BUS_GNSS, BUS_WRAP, BUS_CAN, BUS_CANB, BUS_CCDL, BUS_IMU, BUS_AIN,
    BUS_MAG, BUS_I2C, BUS_BOARD, BUS_DIN, BUS_CANE, BUS_N
};

/** Bus fault kinds. */
enum {
    BF_NONE = 0, BF_BER, BF_DROP, BF_BABBLE, BF_STUCK, BF_LABEL, BF_SSM, BF_SDI, BF_OFF, BF_BUSOFF,
    BF_CRC, BF_RCI, BF_DLC, BF_ECHO, BF_NACK, BF_TEMP, BF_VOLT, BF_CURRENT, BF_FRAM, BF_SWITCH, BF_NCD, BF_N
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

/** Bus interface of the lane's channel of one actuator MCE: the servo commands it sees intact
 *  (the engage interlock: a channel engages only on fresh commands carrying the engage flag). */
typedef struct {
    e2e_rx_t rx;       /**< Command E2E receiver. */
    uint64_t cmd_us;   /**< Last intact command, us. */
    bool have;         /**< An intact command has arrived since power-up. */
    float pos;         /**< Its position command. */
    bool engage;       /**< Its engage flag. */
} dev_mce_if_t;

/** One engine interface unit channel. */
typedef struct {
    e2e_rx_t rx;       /**< Command E2E receiver. */
    uint64_t cmd_us;   /**< Last valid command, us. */
    bool have;         /**< A valid command has arrived since power-up. */
    float wf;          /**< Fuel demand 0..1. */
    uint8_t flags;     /**< Command flags (BP_F_ENG_*). */
} dev_eiu_t;

/** One CAN bus of a lane (wire, arbitration and the frames for the lane's controller). */
typedef struct {
    dev_can_pend_t pend[DP_CAN_PENDING];   /**< Frames waiting for arbitration. */
    uint8_t n_pend;                        /**< Count. */
    dev_can_dlv_t dlv[DP_CAN_DELIVER];     /**< Frames for the lane's controller, oldest first. */
    uint8_t dlv_head;                      /**< Oldest. */
    uint8_t dlv_n;                         /**< Count. */
    uint64_t bus_us;                       /**< Bus busy until, us. */
    uint64_t recover_us;                   /**< Bus-off recovery complete at, us (0: not recovering). */
} dev_can_bus_t;

/** The CAN buses of a lane and their remote nodes. */
typedef struct {
    dev_can_bus_t bus[BP_CAN_BUSES];       /**< [BP_CAN_A] actuator bus, [BP_CAN_B] engine and airframe bus, [BP_CAN_E] engine bus. */
    uint64_t next_us[BR_N];                /**< Next transmission of each node message, us. */
    e2e_tx_t tx[BR_N];                     /**< Node message counters (the MCEs keep their own). */
    uint8_t last_ctr[BR_N];                /**< Counter of each node message's last frame (stuck sender fault). */
    dev_mce_if_t mce[HAL_ACTS];            /**< MCE bus interfaces (engage interlock). */
    dev_eiu_t eiu[HAL_ENGINES];            /**< EIU channels. */
    uint8_t route_buf[BP_ROUTE_BYTES_MAX]; /**< Mission data loader: route of the present cycle, serialised. */
    uint16_t route_len;                    /**< Its length, bytes. */
    uint8_t route_seg;                     /**< Segment sent next. */
    uint8_t route_nseg;                    /**< Segments of the present cycle. */
    bool route_valid;                      /**< The loader holds a route in the present cycle. */
    uint8_t obst_buf[BP_OBST_BYTES_MAX];   /**< Mission data loader: obstacle list of the present cycle, serialised. */
    uint16_t obst_len;                     /**< Its length, bytes. */
    uint8_t obst_seg;                      /**< Obstacle segment sent next. */
    uint8_t obst_nseg;                     /**< Obstacle segments of the present cycle. */
    bool obst_valid;                       /**< The loader holds an obstacle list in the present cycle. */
    bool inited;                           /**< Schedules started. */
} dev_can_t;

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
    dev_can_t can;                          /**< CAN buses and their nodes. */
    hdlc_rx_t ccdl_mon;                     /**< Monitor deframer of the lane's CCDL transmitter. */
    uint8_t imu_last[BP_ADIS_LEN];          /**< Last IMU burst (stuck fault). */
    bool imu_have;                          /**< imu_last holds a burst. */
    uint8_t ina_ptr;                        /**< INA226 register pointer. */
    uint8_t tmp_ptr;                        /**< TMP117 register pointer. */
    double board_temp_c;                    /**< Lane board temperature (TMP117), deg C. */
    double lane_current_a;                  /**< Lane supply current (INA226), A. */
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
    uint32_t rng;                   /**< Random state of the fault models. */
} sim_buses_t;

#endif /* SIM_BUS_TYPES_H */
