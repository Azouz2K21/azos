/**
 * @file hal_sitl_bus.h
 * @brief SITL bus hardware registers and the HAL bus drivers that decode them.
 *
 * The simulator plays the bus hardware of a lane (::hal_sitl_hw_t): ARINC 429 receivers with
 * time-tagged FIFOs and a transmitter looped back to a wrap-around receiver, a CAN controller
 * (receive FIFO, transmit queue, error counters, bus-off, self-reception of the last frame
 * sent), the CCDL UART FIFOs, SPI and I2C controllers (synchronous transfer functions), discrete
 * inputs and outputs, the rotor speed capture register and a free-running microsecond timer.
 * A lane has two CAN controllers: CAN-A on the actuator bus (MCE channels) and CAN-B on the
 * engine and airframe bus (EIU, DMU, FQU, MDL).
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
#include "obst_icd.h"

/** One received ARINC 429 word with its arrival time. */
typedef struct {
    azos_u32 word;  /**< Word as received (parity not checked by the receiver). */
    azos_u32 t_us;  /**< Arrival time (timer register), us. */
} hal_sitl_a429_word_t;

/** ARINC 429 receive FIFO. */
typedef struct {
    hal_sitl_a429_word_t w[BP_A429_FIFO]; /**< Words. */
    azos_u8 head;                         /**< Oldest word. */
    azos_u8 n;                            /**< Words held. */
    azos_u32 overruns;                    /**< Words lost because the FIFO was full. */
} hal_sitl_a429_fifo_t;

/** One received CAN frame with its arrival time. */
typedef struct {
    can_frame_t f;  /**< Frame. */
    azos_u32 t_us;  /**< End-of-frame time, us. */
} hal_sitl_can_rx_t;

/** CAN controller registers. */
typedef struct {
    hal_sitl_can_rx_t rx[BP_CAN_RX_FIFO]; /**< Receive FIFO. */
    azos_u8 rx_head;                      /**< Oldest received frame. */
    azos_u8 rx_n;                         /**< Frames held. */
    azos_u32 rx_overruns;                 /**< Frames lost because the FIFO was full. */
    can_frame_t tx[BP_CAN_TX_QUEUE];      /**< Transmit queue (sent in identifier order by the bus). */
    azos_u8 tx_n;                         /**< Frames queued. */
    azos_u16 tec;                         /**< Transmit error counter. */
    azos_u16 rec;                         /**< Receive error counter. */
    azos_bool bus_off;                    /**< Bus-off: the controller does not transmit. */
    can_frame_t echo;                     /**< Self-reception: the last frame sent successfully. */
    azos_u32 echo_count;                  /**< Frames sent successfully. */
    azos_u32 tx_bits;                     /**< Bit times of the frames sent successfully. */
    azos_u32 bus_errors;                  /**< Error frames while sending or receiving (bus error interrupts). */
} hal_sitl_can_hw_t;

/** Byte FIFO of a UART. */
typedef struct {
    azos_u8 b[BP_CCDL_FIFO]; /**< Bytes. */
    azos_u16 head;           /**< Oldest byte. */
    azos_u16 n;              /**< Bytes held. */
    azos_u32 overruns;       /**< Bytes lost because the FIFO was full. */
} hal_sitl_fifo_t;

/** SPI transfer: clock len bytes out of tx and into rx with chip select cs; false on failure. */
typedef azos_bool (*hal_sitl_spi_fn)(void *dev, azos_u8 cs, const azos_u8 *tx, azos_u8 *rx, azos_u16 len);
/** I2C transaction of n messages; false when a byte was not acknowledged or the bus timed out. */
typedef azos_bool (*hal_sitl_i2c_fn)(void *dev, hal_i2c_msg_t *msgs, azos_u8 n);

/** Bus hardware registers of one lane (written by the simulator and the HAL). */
typedef struct {
    azos_u32 time_us;                                /**< Free-running timer, us. */
    hal_sitl_a429_fifo_t a429_rx[BP_A429_RX_CH];     /**< ARINC 429 receivers. */
    azos_u32 a429_tx[BP_A429_TX_FIFO];               /**< ARINC 429 transmit FIFO. */
    azos_u8 a429_tx_head;                            /**< Oldest word to send. */
    azos_u8 a429_tx_n;                               /**< Words to send. */
    hal_sitl_can_hw_t can[BP_CAN_BUSES];             /**< CAN controllers: [BP_CAN_A] actuator bus, [BP_CAN_B] engine and airframe bus, [BP_CAN_E] engine bus. */
    hal_sitl_fifo_t ccdl_tx;                         /**< CCDL UART transmit FIFO. */
    hal_sitl_fifo_t ccdl_rx[HAL_LANES];              /**< CCDL UART receive FIFOs, by sending lane. */
    hal_sitl_fifo_t vis_rx;                          /**< Receive FIFO of the UART on the vision computer's RS-422 link. */
    azos_u16 din;                                    /**< Discrete inputs (BP_DIN_*). */
    azos_u8 dout;                                    /**< Discrete outputs (BP_DOUT_*). */
    azos_u32 nr_capture;                             /**< Rotor speed period capture, timer counts. */
    hal_sitl_spi_fn spi;                             /**< SPI controller. */
    hal_sitl_i2c_fn i2c;                             /**< I2C controller. */
    void *dev;                                       /**< Device context of the transfer functions. */
} hal_sitl_hw_t;

/** Latest word of a catalogue label. */
typedef struct {
    azos_u32 word;     /**< Word. */
    azos_u32 t_us;     /**< Arrival time, us. */
    azos_bool seen;    /**< A word has arrived since start. */
    azos_bool tmo;     /**< Timeout reported (cleared by a new word). */
    azos_bool ssm_bad; /**< Failure-warning or test SSM reported (cleared by normal SSM). */
} hal_sitl_label_t;

/** Latest accepted payload of a received CAN message. */
typedef struct {
    azos_u8 data[BP_CAN_DATA_MAX]; /**< Payload. */
    azos_u32 t_us;                 /**< Arrival time, us. */
    azos_bool seen;                /**< A payload was accepted since start. */
    azos_bool tmo;                 /**< Timeout reported (cleared by a new payload). */
    azos_bool invalid;             /**< Node reports data invalid (reported once). */
    e2e_rx_t e2e;                  /**< End-to-end receiver state. */
    azos_u16 count;                /**< Payloads accepted since start (wraps). */
    azos_u8 rejects;               /**< Frames rejected in a row (end-to-end check or length; saturating). */
} hal_sitl_canmsg_t;

/** Result of one CBIT test. */
typedef struct {
    azos_u32 last_us;  /**< Time of the last run, us. */
    azos_u32 runs;     /**< Runs since start. */
    azos_u32 fails;    /**< Runs that found the condition. */
    azos_u32 detail;   /**< Detail word of the last failing run. */
    azos_u8 persist;   /**< Consecutive failing runs. */
    azos_u8 passes;    /**< Consecutive passing runs. */
    azos_u8 level;     /**< Declared result BP_CB_LEVEL_* (persistence reached; cleared after as many passes). */
} hal_sitl_cbit_t;

/** One fault record. */
typedef struct {
    azos_u32 t_us;         /**< Time, us. */
    azos_u16 code;         /**< BP_FLT_* code. */
    azos_u8 sev;           /**< BP_SEV_*. */
    azos_u8 src;           /**< BP_SRC_*. */
    const azos_char *file; /**< Source file of the detection site. */
    const azos_char *func; /**< Function of the detection site. */
    azos_u16 line;         /**< Line of the detection site. */
    azos_u32 detail;       /**< Detail word. */
} hal_sitl_fault_t;

/** Statistics of the present CBIT window. */
typedef struct {
    azos_u32 a429_words[BP_A429_RX_CH];  /**< Words received. */
    azos_u32 a429_parity[BP_A429_RX_CH]; /**< Parity errors. */
    azos_u32 a429_ssm[BP_A429_RX_CH];    /**< Failure-warning or test SSM words. */
    azos_u32 can_e2e[BP_CAN_BUSES];      /**< E2E errors, by bus. */
    azos_u32 can_bits[BP_CAN_BUSES];     /**< Bit times of the frames received, by bus. */
    azos_u32 ccdl[HAL_LANES];            /**< CCDL frame errors, by sending lane. */
    azos_u32 imu;                        /**< IMU transfer and checksum failures. */
    azos_u32 ain;                        /**< Analogue-input failures. */
    azos_u32 mag;                        /**< Magnetometer failures. */
    azos_u32 i2c;                        /**< I2C failures. */
} hal_sitl_win_t;

/** HAL driver state of one CAN controller. */
typedef struct {
    azos_u32 ovr;                  /**< Receive overruns already reported. */
    azos_u32 berr;                 /**< Bus errors already reported. */
    azos_u32 queued_seen;          /**< Frames queued at the last self-reception check. */
    can_frame_t last;              /**< Last frame queued. */
    azos_u32 queued;               /**< Frames queued since start. */
    azos_u32 echo_seen;            /**< Echo count at the last self-reception check. */
    azos_u32 tx_bits_seen;         /**< Sent bit times at the last load check. */
    azos_bool busoff;              /**< Bus-off reported. */
    azos_bool passive;             /**< Error passive reported. */
} hal_sitl_candrv_t;

/** Reassembly of the flight-management route from its CAN-B segments. */
typedef struct {
    azos_u8 buf[BP_ROUTE_BYTES_MAX]; /**< Serialised route being assembled. */
    azos_u8 next;                  /**< Segment expected next (0: waiting for the first). */
    azos_u16 len;                  /**< Serialised length announced by the header (0: not yet known). */
    hal_route_t route;             /**< Last route assembled completely. */
    azos_bool have;                /**< A route was assembled and the loader still reports one. */
} hal_sitl_route_rx_t;

/** Reassembly and check of the obstacle list from its CAN-B segments. */
typedef struct {
    azos_u8 buf[BP_OBST_BYTES_MAX]; /**< Serialised list being assembled. */
    azos_u8 next;                   /**< Segment expected next (0: waiting for the first). */
    azos_u16 len;                   /**< Serialised length announced by the header (0: not yet known). */
    hal_obstacles_t cand;           /**< The list just assembled, decoded and being checked. */
    hal_obstacles_t list;           /**< Last list accepted. */
    azos_bool have;                 /**< A list was accepted, none refused since and the loader still reports one. */
    azos_u8 refused;                /**< obst_icd_result_t of the last list refused (OBST_ICD_OK: none). */
} hal_sitl_obst_rx_t;

/** HAL bus driver state of one lane. */
typedef struct {
    azos_bool init;                            /**< Initialised since boot. */
    azos_u32 init_us;                          /**< Timer value at initialisation (start-up grace). */
    azos_u32 svc_us;                           /**< Timer value of the last service. */
    azos_u32 a429_ovr[BP_A429_RX_CH];          /**< Receiver overruns already reported. */
    azos_u32 ccdl_ovr[HAL_LANES];              /**< CCDL overruns already reported. */
    hal_sitl_label_t a429[BA_N];               /**< Labels. */
    hal_sitl_canmsg_t can[BR_N];               /**< Received CAN messages. */
    e2e_tx_t can_tx[BT_N];                     /**< Sent CAN messages. */
    hal_sitl_candrv_t cand[BP_CAN_BUSES];      /**< CAN controller driver state, by bus. */
    hal_sitl_route_rx_t route;                 /**< Route reassembly. */
    hal_sitl_obst_rx_t obst;                   /**< Obstacle list reassembly. */
    hdlc_rx_t ccdl[HAL_LANES];                 /**< CCDL deframers, by sending lane. */
    hdlc_rx_t vis;                             /**< Deframer of the vision computer's link. */
    hal_gnss_t gnss;                           /**< Last coherent GNSS fix. */
    azos_u32 gnss_us;                          /**< Arrival of its latitude word, us. */
    azos_bool gnss_have;                       /**< A coherent fix was assembled. */
    azos_u16 imu_cntr;                         /**< Last IMU sample counter. */
    azos_u32 imu_cntr_us;                      /**< When it last changed, us. */
    azos_bool imu_diag;                        /**< IMU diagnostic fault reported. */
    azos_bool imu_stale;                       /**< IMU stale fault reported. */
    azos_u32 ain_us;                           /**< Time of the last analogue-input frame, us. */
    azos_bool ain_done;                        /**< A frame was read at ain_us. */
    azos_bool ain_ok;                          /**< Its CRC and status were good. */
    azos_f32 ain_v[BP_ADS_CH];                 /**< Channel voltages of the last good frame, V. */
    azos_bool exc_bad;                         /**< Excitation fault reported. */
    azos_u32 mag_us;                           /**< Time of the last magnetometer read, us. */
    azos_bool mag_bad;                         /**< Magnetometer status fault reported. */
    azos_f32 mag_nt[BP_ADIS_AXES];             /**< Field of the last good magnetometer frame, nT. */
    azos_f32 mag_temp_c;                       /**< Its temperature, deg C. */
    azos_u32 mag_ok_us;                        /**< Time of the last good frame, us. */
    azos_bool mag_have;                        /**< A good frame was read since start. */
    azos_u8 eng_sw[HAL_ENGINES];               /**< Last valid engine switch positions. */
    azos_u8 sw_both[HAL_ENGINES];              /**< Reads in a row with both contacts closed (saturating). */
    azos_bool rbrk;                            /**< Last valid rotor brake lever position (applied). */
    azos_u8 rbrk_bad;                          /**< Reads in a row without a valid lever code (saturating). */
    azos_bool nr_bad;                          /**< Rotor speed signal fault reported. */
    azos_f32 vbus;                             /**< Last good bus voltage, V. */
    azos_u32 page_crc[BP_FRAM_PAGES];          /**< CRC-32 of each NVM page as last learnt. */
    azos_u8 page_known;                        /**< Pages whose CRC is known (bit per page). */
    azos_u8 page_next;                         /**< Page checked by the next NVM CBIT run. */
    azos_u32 maint_word;                       /**< Last maintenance word sent. */
    azos_u32 maint_us;                         /**< When it was sent, us. */
    azos_u8 maint_seq;                         /**< Its sequence counter. */
    azos_u8 maint_page;                        /**< Page of CBIT results it carried (BP_MAINT_PAGES in turn). */
    azos_u32 wrap_word;                        /**< Last word received back from the transmitter. */
    azos_u32 wrap_us;                          /**< When it was received, us. */
    hal_sitl_cbit_t cbit[BP_CB_N];             /**< CBIT results. */
    hal_sitl_win_t win;                        /**< Statistics of the present CBIT window. */
    hal_sitl_fault_t log[BP_FLT_LOG];          /**< Fault records (ring). */
    azos_u8 log_head;                          /**< Next record. */
    azos_u32 log_count;                        /**< Records written since start. */
    azos_u16 flt_count[BP_FLT_SLOTS];          /**< Detections per code (saturating). */
    azos_u32 flt_last_us[BP_FLT_SLOTS];        /**< Time of the last record per code, us. */
} hal_sitl_drv_t;

/** Report a detected failure: the 8-field record of hal_sitl_bus_fault with the detection site. */
#define HAL_FAULT_SITL(d, hw, code, sev, src, detail) \
    hal_sitl_bus_fault((d), (hw)->time_us, (code), (sev), (src), __FILE__, __func__, (azos_u16)__LINE__, (detail))

void hal_sitl_bus_fault(hal_sitl_drv_t *d, azos_u32 t_us, azos_u16 code, azos_u8 sev, azos_u8 src,
                        const azos_char *file, const azos_char *func, azos_u16 line, azos_u32 detail);
azos_u16 hal_sitl_fault_count(const hal_sitl_drv_t *d, azos_u16 code);
const azos_char *hal_sitl_cbit_name(azos_u8 id);
azos_u32 hal_sitl_cbit_period(azos_u8 id);

/* Hardware FIFO access (used by the HAL and by the simulator playing the hardware). */
azos_bool hal_sitl_a429_rx_push(hal_sitl_hw_t *hw, azos_u8 ch, azos_u32 word, azos_u32 t_us);
azos_bool hal_sitl_a429_tx_pop(hal_sitl_hw_t *hw, azos_u32 *word);
azos_bool hal_sitl_can_rx_push(hal_sitl_hw_t *hw, azos_u8 bus, const can_frame_t *f, azos_u32 t_us);
azos_bool hal_sitl_fifo_push(hal_sitl_fifo_t *q, azos_u8 b);
azos_bool hal_sitl_fifo_pop(hal_sitl_fifo_t *q, azos_u8 *b);

#endif /* HAL_SITL_BUS_H */
