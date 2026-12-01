/**
 * @file hal_sitl_bus.h
 * @brief SITL bus hardware registers and the HAL bus drivers that decode them.
 *
 * The simulator plays the bus hardware of a lane (::hal_sitl_hw_t): ARINC 429 receivers with
 * time-tagged FIFOs and a transmitter looped back to a wrap-around receiver, a CAN controller
 * (receive FIFO, transmit queue, error counters, bus-off, self-reception of the last frame
 * sent), the CCDL UART FIFOs, SPI and I2C controllers (synchronous transfer functions), discrete
 * inputs and outputs, the rotor speed capture register and a free-running microsecond timer.
 * The HAL decodes the wire data into the hal.h structures, checks it (parity, SDI, SSM, CRC,
 * E2E counter, timeouts, plausibility), reports every detected failure with its own fault code
 * (::hal_sitl_bus_fault) and runs the continuous built-in test (CBIT) of the buses and the board.
 * Constants: bus_params.h. Requirements: HLR-HAL-020 to HLR-HAL-039.
 */
#ifndef HAL_SITL_BUS_H
#define HAL_SITL_BUS_H

#include "bus_icd.h"
#include "bus_params.h"
#include "can.h"
#include "e2e.h"
#include "hal.h"
#include "hdlc.h"
#include "i2c.h"

/** One received ARINC 429 word with its arrival time. */
typedef struct {
    uint32_t word;  /**< Word as received (parity not checked by the receiver). */
    uint32_t t_us;  /**< Arrival time (timer register), us. */
} hal_sitl_a429_word_t;

/** ARINC 429 receive FIFO. */
typedef struct {
    hal_sitl_a429_word_t w[BP_A429_FIFO]; /**< Words. */
    uint8_t head;                         /**< Oldest word. */
    uint8_t n;                            /**< Words held. */
    uint32_t overruns;                    /**< Words lost because the FIFO was full. */
} hal_sitl_a429_fifo_t;

/** One received CAN frame with its arrival time. */
typedef struct {
    can_frame_t f;  /**< Frame. */
    uint32_t t_us;  /**< End-of-frame time, us. */
} hal_sitl_can_rx_t;

/** CAN controller registers. */
typedef struct {
    hal_sitl_can_rx_t rx[BP_CAN_RX_FIFO]; /**< Receive FIFO. */
    uint8_t rx_head;                      /**< Oldest received frame. */
    uint8_t rx_n;                         /**< Frames held. */
    uint32_t rx_overruns;                 /**< Frames lost because the FIFO was full. */
    can_frame_t tx[BP_CAN_TX_QUEUE];      /**< Transmit queue (sent in identifier order by the bus). */
    uint8_t tx_n;                         /**< Frames queued. */
    uint16_t tec;                         /**< Transmit error counter. */
    uint16_t rec;                         /**< Receive error counter. */
    bool bus_off;                         /**< Bus-off: the controller does not transmit. */
    can_frame_t echo;                     /**< Self-reception: the last frame sent successfully. */
    uint32_t echo_count;                  /**< Frames sent successfully. */
    uint32_t tx_bits;                     /**< Bit times of the frames sent successfully. */
    uint32_t bus_errors;                  /**< Error frames while sending or receiving (bus error interrupts). */
} hal_sitl_can_hw_t;

/** Byte FIFO of a UART. */
typedef struct {
    uint8_t b[BP_CCDL_FIFO]; /**< Bytes. */
    uint16_t head;           /**< Oldest byte. */
    uint16_t n;              /**< Bytes held. */
    uint32_t overruns;       /**< Bytes lost because the FIFO was full. */
} hal_sitl_fifo_t;

/** SPI transfer: clock len bytes out of tx and into rx with chip select cs; false on failure. */
typedef bool (*hal_sitl_spi_fn)(void *dev, uint8_t cs, const uint8_t *tx, uint8_t *rx, uint16_t len);
/** I2C transaction of n messages; false when a byte was not acknowledged or the bus timed out. */
typedef bool (*hal_sitl_i2c_fn)(void *dev, hal_i2c_msg_t *msgs, uint8_t n);

/** Bus hardware registers of one lane (written by the simulator and the HAL). */
typedef struct {
    uint32_t time_us;                                /**< Free-running timer, us. */
    hal_sitl_a429_fifo_t a429_rx[BP_A429_RX_CH];     /**< ARINC 429 receivers. */
    uint32_t a429_tx[BP_A429_TX_FIFO];               /**< ARINC 429 transmit FIFO. */
    uint8_t a429_tx_head;                            /**< Oldest word to send. */
    uint8_t a429_tx_n;                               /**< Words to send. */
    hal_sitl_can_hw_t can;                           /**< CAN controller. */
    hal_sitl_fifo_t ccdl_tx;                         /**< CCDL UART transmit FIFO. */
    hal_sitl_fifo_t ccdl_rx[HAL_LANES];              /**< CCDL UART receive FIFOs, by sending lane. */
    uint8_t din;                                     /**< Discrete inputs (BP_DIN_*). */
    uint8_t dout;                                    /**< Discrete outputs (BP_DOUT_*). */
    uint32_t nr_capture;                             /**< Rotor speed period capture, timer counts. */
    hal_sitl_spi_fn spi;                             /**< SPI controller. */
    hal_sitl_i2c_fn i2c;                             /**< I2C controller. */
    void *dev;                                       /**< Device context of the transfer functions. */
} hal_sitl_hw_t;

/** Latest word of a catalogue label. */
typedef struct {
    uint32_t word;  /**< Word. */
    uint32_t t_us;  /**< Arrival time, us. */
    bool seen;      /**< A word has arrived since start. */
    bool tmo;       /**< Timeout reported (cleared by a new word). */
    bool ssm_bad;   /**< Failure-warning or test SSM reported (cleared by normal SSM). */
} hal_sitl_label_t;

/** Latest accepted payload of a received CAN message. */
typedef struct {
    uint8_t data[BP_CAN_DATA_MAX]; /**< Payload. */
    uint32_t t_us;                 /**< Arrival time, us. */
    bool seen;                     /**< A payload was accepted since start. */
    bool tmo;                      /**< Timeout reported (cleared by a new payload). */
    bool invalid;                  /**< Node reports data invalid (reported once). */
    e2e_rx_t e2e;                  /**< End-to-end receiver state. */
} hal_sitl_canmsg_t;

/** Result of one CBIT test. */
typedef struct {
    uint32_t last_us;  /**< Time of the last run, us. */
    uint32_t runs;     /**< Runs since start. */
    uint32_t fails;    /**< Runs that found the condition. */
    uint32_t detail;   /**< Detail word of the last failing run. */
    uint8_t persist;   /**< Consecutive failing runs. */
    uint8_t passes;    /**< Consecutive passing runs. */
    uint8_t level;     /**< Declared result BP_CB_LEVEL_* (persistence reached; cleared after as many passes). */
} hal_sitl_cbit_t;

/** One fault record. */
typedef struct {
    uint32_t t_us;      /**< Time, us. */
    uint16_t code;      /**< BP_FLT_* code. */
    uint8_t sev;        /**< BP_SEV_*. */
    uint8_t src;        /**< BP_SRC_*. */
    const char *file;   /**< Source file of the detection site. */
    const char *func;   /**< Function of the detection site. */
    uint16_t line;      /**< Line of the detection site. */
    uint32_t detail;    /**< Detail word. */
} hal_sitl_fault_t;

/** Statistics of the present CBIT window. */
typedef struct {
    uint32_t a429_words[BP_A429_RX_CH];  /**< Words received. */
    uint32_t a429_parity[BP_A429_RX_CH]; /**< Parity errors. */
    uint32_t a429_ssm[BP_A429_RX_CH];    /**< Failure-warning or test SSM words. */
    uint32_t can_e2e;                    /**< E2E errors. */
    uint32_t can_bits;                   /**< Bit times of the frames received. */
    uint32_t ccdl[HAL_LANES];            /**< CCDL frame errors, by sending lane. */
    uint32_t imu;                        /**< IMU transfer and checksum failures. */
    uint32_t ain;                        /**< Analogue-input failures. */
    uint32_t mag;                        /**< Magnetometer failures. */
    uint32_t i2c;                        /**< I2C failures. */
} hal_sitl_win_t;

/** Decoded signals not yet in hal.h (the lead connects them after merging). */
typedef struct {
    float p_total_pa;              /**< Pitot total pressure, Pa. */
    float p_static_pa;             /**< Static pressure, Pa. */
    float tat_c;                   /**< Total air temperature, deg C. */
    float sat_c;                   /**< Static (outside) air temperature, deg C. */
    uint8_t probe_dis;             /**< Probe heat discretes (BP_DIS_*). */
    bool air_raw_ok;               /**< Raw air data valid. */
    float mag_nt[BP_ADIS_AXES];    /**< Magnetic field, body axes, nT. */
    float mag_temp_c;              /**< Magnetometer temperature, deg C. */
    bool mag_ok;                   /**< Magnetometer valid. */
    float imu_temp_c;              /**< IMU temperature, deg C. */
    uint16_t imu_diag;             /**< IMU DIAG_STAT. */
    float act_force[HAL_ACTS];     /**< MCE force-fight level, %. */
    float act_current[HAL_ACTS];   /**< MCE motor current, A. */
    float act_temp[HAL_ACTS];      /**< MCE temperature, deg C. */
    uint16_t act_bit[HAL_ACTS];    /**< MCE BIT word. */
    uint8_t act_state[HAL_ACTS];   /**< MCE channel state (BP_MCE_*). */
    float eng_oil_temp[HAL_ENGINES]; /**< Engine oil temperature, deg C. */
    float eng_vib[HAL_ENGINES];    /**< Engine vibration, in/s. */
    bool eng_chip[HAL_ENGINES];    /**< Engine chip detector. */
    float eng_n2[HAL_ENGINES];     /**< Power turbine speed, %. */
    float eng_ff[HAL_ENGINES];     /**< Fuel flow, kg/h. */
    float eng_fuel_p[HAL_ENGINES]; /**< Fuel pressure, bar. */
    float mgb_oil_p;               /**< Main gearbox oil pressure, bar. */
    float mgb_oil_t;               /**< Main gearbox oil temperature, deg C. */
    float tgb_oil_t;               /**< Tail gearbox oil temperature, deg C. */
    float tgb_oil_p;               /**< Tail gearbox oil pressure, bar. */
    float mgb_vib;                 /**< Main gearbox vibration, in/s. */
    float tgb_vib;                 /**< Tail gearbox vibration, in/s. */
    uint8_t chips;                 /**< Gearbox chip detectors (BP_F_CHIP1 MGB, 2 TGB, 3 IGB). */
    float fuel_kg[HAL_ENGINES];    /**< Fuel quantity per tank, kg. */
    float fuel_temp;               /**< Fuel temperature, deg C. */
    uint8_t fuel_low;              /**< Low-level flags (BP_F_CHIP1 tank 1, BP_F_CHIP2 tank 2). */
    float board_temp_c;            /**< Lane board temperature, deg C. */
    float lane_current_a;          /**< Lane supply current, A. */
} hal_sitl_ext_t;

/** HAL bus driver state of one lane. */
typedef struct {
    bool init;                                 /**< Initialised since boot. */
    uint32_t init_us;                          /**< Timer value at initialisation (start-up grace). */
    uint32_t svc_us;                           /**< Timer value of the last service. */
    uint32_t a429_ovr[BP_A429_RX_CH];          /**< Receiver overruns already reported. */
    uint32_t can_ovr;                          /**< CAN overruns already reported. */
    uint32_t can_berr;                         /**< CAN bus errors already reported. */
    uint32_t ccdl_ovr[HAL_LANES];              /**< CCDL overruns already reported. */
    uint32_t can_queued_seen;                  /**< Frames queued at the last wrap-around check. */
    hal_sitl_label_t a429[BA_N];               /**< Labels. */
    hal_sitl_canmsg_t can[BR_N];               /**< Received CAN messages. */
    e2e_tx_t can_tx[BT_N];                     /**< Sent CAN messages. */
    can_frame_t can_last;                      /**< Last frame queued. */
    uint32_t can_queued;                       /**< Frames queued since start. */
    uint32_t can_echo_seen;                    /**< Echo count at the last wrap-around check. */
    uint32_t can_tx_bits_seen;                 /**< Sent bit times at the last load check. */
    bool can_busoff;                           /**< Bus-off reported. */
    bool can_passive;                          /**< Error passive reported. */
    hdlc_rx_t ccdl[HAL_LANES];                 /**< CCDL deframers, by sending lane. */
    hal_gnss_t gnss;                           /**< Last coherent GNSS fix. */
    uint32_t gnss_us;                          /**< Arrival of its latitude word, us. */
    bool gnss_have;                            /**< A coherent fix was assembled. */
    uint16_t imu_cntr;                         /**< Last IMU sample counter. */
    uint32_t imu_cntr_us;                      /**< When it last changed, us. */
    bool imu_diag;                             /**< IMU diagnostic fault reported. */
    bool imu_stale;                            /**< IMU stale fault reported. */
    uint32_t ain_us;                           /**< Time of the last analogue-input frame, us. */
    bool ain_done;                             /**< A frame was read at ain_us. */
    bool ain_ok;                               /**< Its CRC and status were good. */
    float ain_v[BP_ADS_CH];                    /**< Channel voltages of the last good frame, V. */
    bool exc_bad;                              /**< Excitation fault reported. */
    uint32_t mag_us;                           /**< Time of the last magnetometer read, us. */
    bool mag_bad;                              /**< Magnetometer status fault reported. */
    uint8_t eng_sw[HAL_ENGINES];               /**< Last valid engine switch positions. */
    bool nr_bad;                               /**< Rotor speed signal fault reported. */
    float vbus;                                /**< Last good bus voltage, V. */
    uint32_t page_crc[BP_FRAM_PAGES];          /**< CRC-32 of each NVM page as last learnt. */
    uint8_t page_known;                        /**< Pages whose CRC is known (bit per page). */
    uint8_t page_next;                         /**< Page checked by the next NVM CBIT run. */
    uint32_t maint_word;                       /**< Last maintenance word sent. */
    uint32_t maint_us;                         /**< When it was sent, us. */
    uint8_t maint_seq;                         /**< Its sequence counter. */
    uint32_t wrap_word;                        /**< Last word received back from the transmitter. */
    uint32_t wrap_us;                          /**< When it was received, us. */
    hal_sitl_cbit_t cbit[BP_CB_N];             /**< CBIT results. */
    hal_sitl_win_t win;                        /**< Statistics of the present CBIT window. */
    hal_sitl_fault_t log[BP_FLT_LOG];          /**< Fault records (ring). */
    uint8_t log_head;                          /**< Next record. */
    uint32_t log_count;                        /**< Records written since start. */
    uint16_t flt_count[BP_FLT_SLOTS];          /**< Detections per code (saturating). */
    uint32_t flt_last_us[BP_FLT_SLOTS];        /**< Time of the last record per code, us. */
    hal_sitl_ext_t ext;                        /**< Decoded signals not yet in hal.h. */
} hal_sitl_drv_t;

/** Report a detected failure, recording the detection site. */
#define HAL_SITL_FAULT(d, hw, code, sev, src, detail) \
    hal_sitl_bus_fault((d), (hw)->time_us, (code), (sev), (src), __FILE__, __func__, (uint16_t)__LINE__, (detail))

void hal_sitl_bus_fault(hal_sitl_drv_t *d, uint32_t t_us, uint16_t code, uint8_t sev, uint8_t src,
                        const char *file, const char *func, uint16_t line, uint32_t detail);
uint16_t hal_sitl_fault_count(const hal_sitl_drv_t *d, uint16_t code);
const char *hal_sitl_cbit_name(uint8_t id);
uint32_t hal_sitl_cbit_period(uint8_t id);

/* Hardware FIFO access (used by the HAL and by the simulator playing the hardware). */
bool hal_sitl_a429_rx_push(hal_sitl_hw_t *hw, uint8_t ch, uint32_t word, uint32_t t_us);
bool hal_sitl_a429_tx_pop(hal_sitl_hw_t *hw, uint32_t *word);
bool hal_sitl_can_rx_push(hal_sitl_hw_t *hw, const can_frame_t *f, uint32_t t_us);
bool hal_sitl_fifo_push(hal_sitl_fifo_t *q, uint8_t b);
bool hal_sitl_fifo_pop(hal_sitl_fifo_t *q, uint8_t *b);

#endif /* HAL_SITL_BUS_H */
