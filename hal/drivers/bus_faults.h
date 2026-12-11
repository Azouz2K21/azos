/* GENERATED from faults/hal_bus.ini by tools/gen_faults.py - do not edit. */
/**
 * @file bus_faults.h
 * @brief Fault codes of the HAL bus drivers (ARINC 429, MIL-STD-1553B, RS-422 and the other buses
 *        of bus_params.h).
 *
 * Code space: HAL bus fault log of each lane (hal_sitl_bus_fault, HAL_FAULT_SITL): group (source
 * BP_SRC_*, 0-7) in the high byte, index (0-63) in the low byte. Every code, its severity, text,
 * detection, crew alert and maintenance message is defined in faults/hal_bus.ini; change it there
 * and run python tools/gen_faults.py (docs/design/fault-catalogue.md).
 */
#ifndef BUS_FAULTS_H
#define BUS_FAULTS_H

/**
 * engine_mon_read or ecu_read called with a NULL output or an engine out of range. Detail:
 * engine_mon_read: the engine; ecu_read: 0x100 + 2 x engine + channel.
 */
#define BP_FLT_NULL_ENG_MON 0x0001u
/** drivetrain_read called with a NULL output. Detail: 0. */
#define BP_FLT_NULL_DRIVETRAIN 0x0002u
#define BP_FLT_NULL_FUEL 0x0003u        /**< fuel_read called with a NULL output. Detail: 0. */
#define BP_FLT_NULL_MAG 0x0004u         /**< mag_read called with a NULL output. Detail: 0. */
#define BP_FLT_NULL_ROUTE 0x0005u       /**< route_read called with a NULL output. Detail: 0. */
/** bus_send called with a NULL message or a length above HAL_BUS_MAX. Detail: length. */
#define BP_FLT_BUS_SEND_PARAM 0x0006u
#define BP_FLT_MAINT_SEND_PARAM 0x0007u /**< maint_send called with a NULL message. Detail: 0. */
/** Maintenance reply lines full: a reply line was not sent. Detail: length. */
#define BP_FLT_MAINT_FULL 0x0008u
#define BP_FLT_BIT_RAM 0x0009u          /**< Processor RAM test failed. Detail: 0. */
#define BP_FLT_BIT_ROM_PARAM 0x000Au    /**< bit_rom called with a NULL pointer. Detail: 0. */
#define BP_FLT_BIT_WDG 0x000Bu          /**< Watchdog test failed. Detail: 0. */
/** Tactile cue rejected: NULL, or soft stop, detent or shaker level out of range. Detail: 0. */
#define BP_FLT_CUE_REJECT 0x000Cu
#define BP_FLT_NULL_IMU 0x000Du         /**< imu_read called with a NULL output. Detail: 0. */
#define BP_FLT_NULL_AHRS 0x000Eu        /**< ahrs_read called with a NULL output. Detail: 0. */
#define BP_FLT_NULL_AIR 0x000Fu         /**< air_read called with a NULL output. Detail: 0. */
#define BP_FLT_NULL_RADALT 0x0010u      /**< radalt_read called with a NULL output. Detail: 0. */
#define BP_FLT_NULL_GNSS 0x0011u        /**< gnss_read called with a NULL output. Detail: 0. */
#define BP_FLT_NULL_INCEPTORS 0x0012u   /**< inceptors_read called with a NULL output. Detail: 0. */
#define BP_FLT_NULL_ROTOR 0x0013u       /**< rotor_read called with a NULL output. Detail: 0. */
/** engine_read called with a NULL output or an engine not below HAL_ENGINES. Detail: engine. */
#define BP_FLT_NULL_ENGINE 0x0014u
#define BP_FLT_NULL_ACT_FB 0x0015u      /**< act_fb_read called with a NULL output. Detail: 0. */
#define BP_FLT_NULL_POWER 0x0016u       /**< power_read called with a NULL output. Detail: 0. */
#define BP_FLT_NULL_COCKPIT 0x0017u     /**< cockpit_read called with a NULL output. Detail: 0. */
#define BP_FLT_NULL_ACT_CMD 0x0018u     /**< act_write called with a NULL command. Detail: 0. */
/** engine_write or ecu_write called with a NULL command. Detail: 0 engine_write, 1 ecu_write. */
#define BP_FLT_NULL_ENGINE_CMD 0x0019u
/**
 * ccdl_send called with a NULL message, a channel not below HAL_CCDL_CHANNELS or a length above
 * HAL_CCDL_MAX. Detail: length.
 */
#define BP_FLT_CCDL_SEND_PARAM 0x001Au
/**
 * ccdl_recv called with a NULL pointer, or a lane or channel out of range. Detail: sending lane.
 */
#define BP_FLT_CCDL_RECV_PARAM 0x001Bu
/** nvm_read or nvm_write called with a NULL buffer. Detail: address. */
#define BP_FLT_NULL_NVM 0x001Cu
#define BP_FLT_NULL_ANNUNC 0x001Du      /**< annunc_write called with a NULL argument. Detail: 0. */
#define BP_FLT_BIT_IO 0x001Eu           /**< I/O wrap-around test failed. Detail: 0. */
#define BP_FLT_NULL_OBST 0x001Fu        /**< obstacles_read called with a NULL output. Detail: 0. */
#define BP_FLT_NULL_ELEC 0x0020u        /**< elec_read called with a NULL output. Detail: 0. */
#define BP_FLT_NULL_VIS 0x0021u         /**< vis_recv called with a NULL output. Detail: 0. */
#define BP_FLT_A429_PARITY 0x0101u      /**< Word with even parity. Detail: channel << 8 | label. */
/** Word with the SDI of another installation. Detail: channel << 8 | label. */
#define BP_FLT_A429_SDI 0x0102u
/** SSM failure warning or test (onset). Detail: SSM << 12 | channel << 8 | label. */
#define BP_FLT_A429_SSM 0x0103u
/** Label not refreshed within its timeout (onset). Detail: channel << 8 | label. */
#define BP_FLT_A429_TIMEOUT 0x0104u
#define BP_FLT_A429_BCD 0x0105u         /**< BCD digit above 9. Detail: channel << 8 | label. */
/** Label not in the receiver's catalogue. Detail: channel << 8 | label. */
#define BP_FLT_A429_LABEL 0x0106u
#define BP_FLT_A429_OVERRUN 0x0107u     /**< Receive FIFO overrun. Detail: channel. */
/** Transmit FIFO full: a word was not sent. Detail: label. */
#define BP_FLT_A429_TXFULL 0x0108u
/** GNSS fix words not from one burst: fix not used. Detail: label. */
#define BP_FLT_GNSS_TEAR 0x0109u
/** Payload CRC wrong (corrupt or masquerade). Detail: message index. */
#define BP_FLT_CAN_E2E_CRC 0x0201u
/** Alive counter repeated (stuck sender). Detail: message index. */
#define BP_FLT_CAN_E2E_REP 0x0202u
/** Alive counter jumped (messages lost). Detail: message index. */
#define BP_FLT_CAN_E2E_SEQ 0x0203u
/** Identifier not in the receive catalogue. Detail: identifier bits 2-17. */
#define BP_FLT_CAN_ID 0x0204u
/** Frame with the RCI of another lane. Detail: message index. */
#define BP_FLT_CAN_RCI 0x0205u
/** Frame with an unexpected length. Detail: message index << 8 | DLC. */
#define BP_FLT_CAN_DLC 0x0206u
/** Message not refreshed within its timeout (onset). Detail: message index. */
#define BP_FLT_CAN_TIMEOUT 0x0207u
/** Controller bus-off (onset). Detail: bus << 16 | transmit error count. */
#define BP_FLT_CAN_BUSOFF 0x0208u
/** Receive FIFO overrun. Detail: bus << 16 | frames lost. */
#define BP_FLT_CAN_OVERRUN 0x0209u
/** Transmit queue full: a command was not sent. Detail: message index. */
#define BP_FLT_CAN_TXFULL 0x020Au
/** Node reports its data invalid (onset). Detail: message index. */
#define BP_FLT_CAN_STATUS 0x020Bu
/** Controller error passive (onset). Detail: bus << 16 | TEC << 8 | REC. */
#define BP_FLT_CAN_PASSIVE 0x020Cu
/** Alive counter skipped one value: a message was lost, data accepted. Detail: message index. */
#define BP_FLT_CAN_E2E_LOST 0x020Du
/**
 * Error frames on the bus (bus error interrupt). Detail: bus << 16 | error frames since the last
 * report.
 */
#define BP_FLT_CAN_BUSERR 0x020Eu
/**
 * Route segment out of turn or malformed: route assembly restarted. Detail: segment << 8 | expected
 * segment.
 */
#define BP_FLT_CAN_ROUTE 0x020Fu
/** Route header with more than HAL_ROUTE_MAX waypoints: route not assembled. Detail: count. */
#define BP_FLT_CAN_ROUTE_LEN 0x0210u
/**
 * Obstacle segment out of turn: obstacle list assembly restarted. Detail: segment << 8 | expected
 * segment.
 */
#define BP_FLT_CAN_OBST 0x0211u
/** Obstacle list header with more than HAL_OBST_MAX obstacles: list refused. Detail: count. */
#define BP_FLT_CAN_OBST_LEN 0x0212u
/** Obstacle list CRC-32 wrong: list refused. Detail: upload number. */
#define BP_FLT_CAN_OBST_CRC 0x0213u
/**
 * Obstacle with an unknown kind, a value not finite or out of range, or a bottom not below its top:
 * list refused. Detail: obstacle index << 8 | check (obst_icd_result_t: 3 kind, 4 position, 5 size,
 * 6 heading, 7 heights).
 */
#define BP_FLT_CAN_OBST_VALUE 0x0214u
#define BP_FLT_CCDL_FCS 0x0301u         /**< Frame check sequence wrong. Detail: sending lane. */
#define BP_FLT_CCDL_ABORT 0x0302u       /**< Frame aborted or too long. Detail: sending lane. */
/** Frame with the address of another lane. Detail: sending lane << 8 | address. */
#define BP_FLT_CCDL_ADDR 0x0303u
/** Frame too short, wrong control field or channel. Detail: sending lane. */
#define BP_FLT_CCDL_FORMAT 0x0304u
#define BP_FLT_CCDL_RXOVR 0x0305u       /**< Receive FIFO overrun. Detail: sending lane. */
/** Transmit FIFO full: a message was not sent. Detail: channel. */
#define BP_FLT_CCDL_TXFULL 0x0306u
/** Frame shorter than header and FCS. Detail: sending lane. */
#define BP_FLT_CCDL_SHORT 0x0307u
/** Latest message larger than the receive buffer: not delivered. Detail: message length. */
#define BP_FLT_CCDL_RX_SIZE 0x0308u
#define BP_FLT_IMU_XFER 0x0401u         /**< IMU SPI transfer failed. Detail: 0. */
#define BP_FLT_IMU_SUM 0x0402u          /**< IMU burst checksum wrong. Detail: checksum received. */
#define BP_FLT_IMU_DIAG 0x0403u         /**< IMU diagnostic flags set (onset). Detail: DIAG_STAT. */
#define BP_FLT_IMU_STALE 0x0404u        /**< IMU sample counter stopped (onset). Detail: counter. */
#define BP_FLT_AIN_XFER 0x0411u         /**< Analogue-input SPI transfer failed. Detail: 0. */
/** Analogue-input frame CRC wrong. Detail: CRC received. */
#define BP_FLT_AIN_CRC 0x0412u
/** Analogue-input status: data not ready or device error. Detail: STATUS. */
#define BP_FLT_AIN_STATUS 0x0413u
/** RVDT excitation monitor out of range (onset). Detail: mV. */
#define BP_FLT_AIN_EXC 0x0414u
#define BP_FLT_MAG_XFER 0x0415u         /**< Magnetometer SPI transfer failed. Detail: 0. */
#define BP_FLT_MAG_CRC 0x0416u          /**< Magnetometer frame CRC wrong. Detail: CRC received. */
/** Magnetometer overflow or self-test failure (onset). Detail: STATUS. */
#define BP_FLT_MAG_STATUS 0x0417u
/** Transaction not acknowledged after retries. Detail: address. */
#define BP_FLT_I2C_NACK 0x0501u
#define BP_FLT_I2C_RETRY 0x0502u        /**< Transaction retried. Detail: address. */
#define BP_FLT_I2C_RANGE 0x0503u        /**< Power monitor reading out of range. Detail: raw. */
/** Power monitor reads disagree. Detail: raw difference. */
#define BP_FLT_I2C_AGREE 0x0504u
#define BP_FLT_I2C_ID 0x0505u           /**< Device ID wrong (I/O test). Detail: address. */
#define BP_FLT_I2C_TEMP 0x0506u         /**< Temperature reading implausible. Detail: raw. */
#define BP_FLT_NVM_RANGE 0x0507u        /**< NVM access outside the FRAM. Detail: address. */
/**
 * Engine switch with both contacts closed for 100 ms (the last valid position is kept). Detail:
 * engine.
 */
#define BP_FLT_DIN_SWITCH 0x0601u
#define BP_FLT_NR_SIGNAL 0x0602u        /**< Rotor speed pickup: no signal (onset). Detail: 0. */
/**
 * Rotor brake lever with neither or both contacts closed for 1 s (the last valid position is kept).
 * Detail: contacts read (BP_DIN_RBRK_OFF and BP_DIN_RBRK_ON bits).
 */
#define BP_FLT_DIN_RBRK 0x0603u
/** CBIT: ARINC 429 parity error rate. Detail: channel << 16 | errors. */
#define BP_FLT_CB_A429_PARITY 0x0701u
/** CBIT: ARINC 429 SSM error rate. Detail: channel << 16 | words. */
#define BP_FLT_CB_A429_SSM 0x0702u
/** CBIT: ARINC 429 label refresh. Detail: channel << 8 | label. */
#define BP_FLT_CB_A429_REFRESH 0x0703u
/** CBIT: ARINC 429 wrap-around word missing or different. Detail: word received. */
#define BP_FLT_CB_A429_WRAP 0x0704u
/** CBIT: CAN error passive. Detail: bus << 16 | TEC << 8 | REC. */
#define BP_FLT_CB_CAN_PASSIVE 0x0705u
#define BP_FLT_CB_CAN_BUSOFF 0x0706u    /**< CBIT: CAN bus-off. Detail: bus << 16 | TEC. */
/** CBIT: CAN E2E error rate. Detail: bus << 16 | errors. */
#define BP_FLT_CB_CAN_E2E 0x0707u
#define BP_FLT_CB_CAN_REFRESH 0x0708u   /**< CBIT: CAN message refresh. Detail: message index. */
#define BP_FLT_CB_CAN_LOAD 0x0709u      /**< CBIT: CAN bus load. Detail: bus << 16 | load %. */
/** CBIT: CAN self-reception missing or different. Detail: bus << 16 | frames echoed. */
#define BP_FLT_CB_CAN_WRAP 0x070Au
/** CBIT: CCDL frame error rate. Detail: partner << 16 | errors. */
#define BP_FLT_CB_CCDL 0x070Bu
#define BP_FLT_CB_IMU 0x070Cu           /**< CBIT: IMU SPI failures. Detail: failures. */
#define BP_FLT_CB_AIN 0x070Du           /**< CBIT: analogue-input SPI failures. Detail: failures. */
#define BP_FLT_CB_MAG 0x070Eu           /**< CBIT: magnetometer SPI failures. Detail: failures. */
#define BP_FLT_CB_I2C 0x070Fu           /**< CBIT: I2C failures. Detail: failures. */
/** CBIT: board temperature above the warning limit. Detail: deg C x 10. */
#define BP_FLT_CB_TEMP_WARN 0x0710u
/** CBIT: board temperature above the failure limit or unreadable. Detail: deg C x 10. */
#define BP_FLT_CB_TEMP_FAIL 0x0711u
/** CBIT: power rail outside the warning band. Detail: mV. */
#define BP_FLT_CB_VOLT_WARN 0x0712u
/** CBIT: power rail outside the failure band or unreadable. Detail: mV. */
#define BP_FLT_CB_VOLT_FAIL 0x0713u
/** CBIT: lane current above the warning limit. Detail: mA. */
#define BP_FLT_CB_CUR_WARN 0x0714u
/** CBIT: lane current above the failure limit. Detail: mA. */
#define BP_FLT_CB_CUR_FAIL 0x0715u
/** CBIT: FRAM page read-back CRC differs or unreadable. Detail: page. */
#define BP_FLT_CB_NVM 0x0716u

/**
 * The codes above as X(name, code, severity, text).
 *
 * @llr LLR-HAL-CAT-001 The BP_FLT_* codes and BP_FAULTS shall define every fault of
 *      faults/hal_bus.ini with the code written there, and BP_FAULTS shall list them in its order
 *      with their severity and text. BP_FAULTS_MAINT shall list the same faults in the same order
 *      with their maintenance message.
 * @trace HLR-AZOS-061
 */
#define BP_FAULTS(X)                                                                               \
    X(BP_FLT_NULL_ENG_MON, 0x0001u, AZOS_SEV_ADVISORY,                                             \
      "engine_mon_read or ecu_read called with a NULL output or an engine out of range")           \
    X(BP_FLT_NULL_DRIVETRAIN, 0x0002u, AZOS_SEV_ADVISORY,                                          \
      "drivetrain_read called with a NULL output")                                                 \
    X(BP_FLT_NULL_FUEL, 0x0003u, AZOS_SEV_ADVISORY, "fuel_read called with a NULL output")         \
    X(BP_FLT_NULL_MAG, 0x0004u, AZOS_SEV_ADVISORY, "mag_read called with a NULL output")           \
    X(BP_FLT_NULL_ROUTE, 0x0005u, AZOS_SEV_ADVISORY, "route_read called with a NULL output")       \
    X(BP_FLT_BUS_SEND_PARAM, 0x0006u, AZOS_SEV_ADVISORY,                                           \
      "bus_send called with a NULL message or a length above HAL_BUS_MAX")                         \
    X(BP_FLT_MAINT_SEND_PARAM, 0x0007u, AZOS_SEV_ADVISORY,                                         \
      "maint_send called with a NULL message")                                                     \
    X(BP_FLT_MAINT_FULL, 0x0008u, AZOS_SEV_ADVISORY,                                               \
      "Maintenance reply lines full: a reply line was not sent")                                   \
    X(BP_FLT_BIT_RAM, 0x0009u, AZOS_SEV_CAUTION, "Processor RAM test failed")                      \
    X(BP_FLT_BIT_ROM_PARAM, 0x000Au, AZOS_SEV_ADVISORY, "bit_rom called with a NULL pointer")      \
    X(BP_FLT_BIT_WDG, 0x000Bu, AZOS_SEV_CAUTION, "Watchdog test failed")                           \
    X(BP_FLT_CUE_REJECT, 0x000Cu, AZOS_SEV_ADVISORY,                                               \
      "Tactile cue rejected: NULL, or soft stop, detent or shaker level out of range")             \
    X(BP_FLT_NULL_IMU, 0x000Du, AZOS_SEV_ADVISORY, "imu_read called with a NULL output")           \
    X(BP_FLT_NULL_AHRS, 0x000Eu, AZOS_SEV_ADVISORY, "ahrs_read called with a NULL output")         \
    X(BP_FLT_NULL_AIR, 0x000Fu, AZOS_SEV_ADVISORY, "air_read called with a NULL output")           \
    X(BP_FLT_NULL_RADALT, 0x0010u, AZOS_SEV_ADVISORY, "radalt_read called with a NULL output")     \
    X(BP_FLT_NULL_GNSS, 0x0011u, AZOS_SEV_ADVISORY, "gnss_read called with a NULL output")         \
    X(BP_FLT_NULL_INCEPTORS, 0x0012u, AZOS_SEV_ADVISORY,                                           \
      "inceptors_read called with a NULL output")                                                  \
    X(BP_FLT_NULL_ROTOR, 0x0013u, AZOS_SEV_ADVISORY, "rotor_read called with a NULL output")       \
    X(BP_FLT_NULL_ENGINE, 0x0014u, AZOS_SEV_ADVISORY,                                              \
      "engine_read called with a NULL output or an engine not below HAL_ENGINES")                  \
    X(BP_FLT_NULL_ACT_FB, 0x0015u, AZOS_SEV_ADVISORY, "act_fb_read called with a NULL output")     \
    X(BP_FLT_NULL_POWER, 0x0016u, AZOS_SEV_ADVISORY, "power_read called with a NULL output")       \
    X(BP_FLT_NULL_COCKPIT, 0x0017u, AZOS_SEV_ADVISORY, "cockpit_read called with a NULL output")   \
    X(BP_FLT_NULL_ACT_CMD, 0x0018u, AZOS_SEV_ADVISORY, "act_write called with a NULL command")     \
    X(BP_FLT_NULL_ENGINE_CMD, 0x0019u, AZOS_SEV_ADVISORY,                                          \
      "engine_write or ecu_write called with a NULL command")                                      \
    X(BP_FLT_CCDL_SEND_PARAM, 0x001Au, AZOS_SEV_ADVISORY,                                          \
      "ccdl_send called with a NULL message, a channel not below HAL_CCDL_CHANNELS or a length "   \
      "above HAL_CCDL_MAX")                                                                        \
    X(BP_FLT_CCDL_RECV_PARAM, 0x001Bu, AZOS_SEV_ADVISORY,                                          \
      "ccdl_recv called with a NULL pointer, or a lane or channel out of range")                   \
    X(BP_FLT_NULL_NVM, 0x001Cu, AZOS_SEV_ADVISORY,                                                 \
      "nvm_read or nvm_write called with a NULL buffer")                                           \
    X(BP_FLT_NULL_ANNUNC, 0x001Du, AZOS_SEV_ADVISORY, "annunc_write called with a NULL argument")  \
    X(BP_FLT_BIT_IO, 0x001Eu, AZOS_SEV_CAUTION, "I/O wrap-around test failed")                     \
    X(BP_FLT_NULL_OBST, 0x001Fu, AZOS_SEV_ADVISORY, "obstacles_read called with a NULL output")    \
    X(BP_FLT_NULL_ELEC, 0x0020u, AZOS_SEV_ADVISORY, "elec_read called with a NULL output")         \
    X(BP_FLT_NULL_VIS, 0x0021u, AZOS_SEV_ADVISORY, "vis_recv called with a NULL output")           \
    X(BP_FLT_A429_PARITY, 0x0101u, AZOS_SEV_ADVISORY, "Word with even parity")                     \
    X(BP_FLT_A429_SDI, 0x0102u, AZOS_SEV_ADVISORY, "Word with the SDI of another installation")    \
    X(BP_FLT_A429_SSM, 0x0103u, AZOS_SEV_CAUTION, "SSM failure warning or test (onset)")           \
    X(BP_FLT_A429_TIMEOUT, 0x0104u, AZOS_SEV_CAUTION,                                              \
      "Label not refreshed within its timeout (onset)")                                            \
    X(BP_FLT_A429_BCD, 0x0105u, AZOS_SEV_ADVISORY, "BCD digit above 9")                            \
    X(BP_FLT_A429_LABEL, 0x0106u, AZOS_SEV_ADVISORY, "Label not in the receiver's catalogue")      \
    X(BP_FLT_A429_OVERRUN, 0x0107u, AZOS_SEV_ADVISORY, "Receive FIFO overrun")                     \
    X(BP_FLT_A429_TXFULL, 0x0108u, AZOS_SEV_ADVISORY, "Transmit FIFO full: a word was not sent")   \
    X(BP_FLT_GNSS_TEAR, 0x0109u, AZOS_SEV_ADVISORY,                                                \
      "GNSS fix words not from one burst: fix not used")                                           \
    X(BP_FLT_CAN_E2E_CRC, 0x0201u, AZOS_SEV_ADVISORY,                                              \
      "Payload CRC wrong (corrupt or masquerade)")                                                 \
    X(BP_FLT_CAN_E2E_REP, 0x0202u, AZOS_SEV_ADVISORY, "Alive counter repeated (stuck sender)")     \
    X(BP_FLT_CAN_E2E_SEQ, 0x0203u, AZOS_SEV_ADVISORY, "Alive counter jumped (messages lost)")      \
    X(BP_FLT_CAN_ID, 0x0204u, AZOS_SEV_ADVISORY, "Identifier not in the receive catalogue")        \
    X(BP_FLT_CAN_RCI, 0x0205u, AZOS_SEV_ADVISORY, "Frame with the RCI of another lane")            \
    X(BP_FLT_CAN_DLC, 0x0206u, AZOS_SEV_ADVISORY, "Frame with an unexpected length")               \
    X(BP_FLT_CAN_TIMEOUT, 0x0207u, AZOS_SEV_CAUTION,                                               \
      "Message not refreshed within its timeout (onset)")                                          \
    X(BP_FLT_CAN_BUSOFF, 0x0208u, AZOS_SEV_CAUTION, "Controller bus-off (onset)")                  \
    X(BP_FLT_CAN_OVERRUN, 0x0209u, AZOS_SEV_ADVISORY, "Receive FIFO overrun")                      \
    X(BP_FLT_CAN_TXFULL, 0x020Au, AZOS_SEV_ADVISORY,                                               \
      "Transmit queue full: a command was not sent")                                               \
    X(BP_FLT_CAN_STATUS, 0x020Bu, AZOS_SEV_CAUTION, "Node reports its data invalid (onset)")       \
    X(BP_FLT_CAN_PASSIVE, 0x020Cu, AZOS_SEV_ADVISORY, "Controller error passive (onset)")          \
    X(BP_FLT_CAN_E2E_LOST, 0x020Du, AZOS_SEV_INFO,                                                 \
      "Alive counter skipped one value: a message was lost, data accepted")                        \
    X(BP_FLT_CAN_BUSERR, 0x020Eu, AZOS_SEV_ADVISORY,                                               \
      "Error frames on the bus (bus error interrupt)")                                             \
    X(BP_FLT_CAN_ROUTE, 0x020Fu, AZOS_SEV_ADVISORY,                                                \
      "Route segment out of turn or malformed: route assembly restarted")                          \
    X(BP_FLT_CAN_ROUTE_LEN, 0x0210u, AZOS_SEV_ADVISORY,                                            \
      "Route header with more than HAL_ROUTE_MAX waypoints: route not assembled")                  \
    X(BP_FLT_CAN_OBST, 0x0211u, AZOS_SEV_ADVISORY,                                                 \
      "Obstacle segment out of turn: obstacle list assembly restarted")                            \
    X(BP_FLT_CAN_OBST_LEN, 0x0212u, AZOS_SEV_CAUTION,                                              \
      "Obstacle list header with more than HAL_OBST_MAX obstacles: list refused")                  \
    X(BP_FLT_CAN_OBST_CRC, 0x0213u, AZOS_SEV_CAUTION, "Obstacle list CRC-32 wrong: list refused")  \
    X(BP_FLT_CAN_OBST_VALUE, 0x0214u, AZOS_SEV_CAUTION,                                            \
      "Obstacle with an unknown kind, a value not finite or out of range, or a bottom not "        \
      "below its top: list refused")                                                               \
    X(BP_FLT_CCDL_FCS, 0x0301u, AZOS_SEV_ADVISORY, "Frame check sequence wrong")                   \
    X(BP_FLT_CCDL_ABORT, 0x0302u, AZOS_SEV_ADVISORY, "Frame aborted or too long")                  \
    X(BP_FLT_CCDL_ADDR, 0x0303u, AZOS_SEV_ADVISORY, "Frame with the address of another lane")      \
    X(BP_FLT_CCDL_FORMAT, 0x0304u, AZOS_SEV_ADVISORY,                                              \
      "Frame too short, wrong control field or channel")                                           \
    X(BP_FLT_CCDL_RXOVR, 0x0305u, AZOS_SEV_ADVISORY, "Receive FIFO overrun")                       \
    X(BP_FLT_CCDL_TXFULL, 0x0306u, AZOS_SEV_ADVISORY,                                              \
      "Transmit FIFO full: a message was not sent")                                                \
    X(BP_FLT_CCDL_SHORT, 0x0307u, AZOS_SEV_ADVISORY, "Frame shorter than header and FCS")          \
    X(BP_FLT_CCDL_RX_SIZE, 0x0308u, AZOS_SEV_ADVISORY,                                             \
      "Latest message larger than the receive buffer: not delivered")                              \
    X(BP_FLT_IMU_XFER, 0x0401u, AZOS_SEV_CAUTION, "IMU SPI transfer failed")                       \
    X(BP_FLT_IMU_SUM, 0x0402u, AZOS_SEV_ADVISORY, "IMU burst checksum wrong")                      \
    X(BP_FLT_IMU_DIAG, 0x0403u, AZOS_SEV_CAUTION, "IMU diagnostic flags set (onset)")              \
    X(BP_FLT_IMU_STALE, 0x0404u, AZOS_SEV_CAUTION, "IMU sample counter stopped (onset)")           \
    X(BP_FLT_AIN_XFER, 0x0411u, AZOS_SEV_CAUTION, "Analogue-input SPI transfer failed")            \
    X(BP_FLT_AIN_CRC, 0x0412u, AZOS_SEV_ADVISORY, "Analogue-input frame CRC wrong")                \
    X(BP_FLT_AIN_STATUS, 0x0413u, AZOS_SEV_ADVISORY,                                               \
      "Analogue-input status: data not ready or device error")                                     \
    X(BP_FLT_AIN_EXC, 0x0414u, AZOS_SEV_CAUTION, "RVDT excitation monitor out of range (onset)")   \
    X(BP_FLT_MAG_XFER, 0x0415u, AZOS_SEV_CAUTION, "Magnetometer SPI transfer failed")              \
    X(BP_FLT_MAG_CRC, 0x0416u, AZOS_SEV_ADVISORY, "Magnetometer frame CRC wrong")                  \
    X(BP_FLT_MAG_STATUS, 0x0417u, AZOS_SEV_CAUTION,                                                \
      "Magnetometer overflow or self-test failure (onset)")                                        \
    X(BP_FLT_I2C_NACK, 0x0501u, AZOS_SEV_CAUTION, "Transaction not acknowledged after retries")    \
    X(BP_FLT_I2C_RETRY, 0x0502u, AZOS_SEV_ADVISORY, "Transaction retried")                         \
    X(BP_FLT_I2C_RANGE, 0x0503u, AZOS_SEV_ADVISORY, "Power monitor reading out of range")          \
    X(BP_FLT_I2C_AGREE, 0x0504u, AZOS_SEV_ADVISORY, "Power monitor reads disagree")                \
    X(BP_FLT_I2C_ID, 0x0505u, AZOS_SEV_CAUTION, "Device ID wrong (I/O test)")                      \
    X(BP_FLT_I2C_TEMP, 0x0506u, AZOS_SEV_ADVISORY, "Temperature reading implausible")              \
    X(BP_FLT_NVM_RANGE, 0x0507u, AZOS_SEV_ADVISORY, "NVM access outside the FRAM")                 \
    X(BP_FLT_DIN_SWITCH, 0x0601u, AZOS_SEV_ADVISORY,                                               \
      "Engine switch with both contacts closed for 100 ms (the last valid position is kept)")      \
    X(BP_FLT_NR_SIGNAL, 0x0602u, AZOS_SEV_CAUTION, "Rotor speed pickup: no signal (onset)")        \
    X(BP_FLT_DIN_RBRK, 0x0603u, AZOS_SEV_ADVISORY,                                                 \
      "Rotor brake lever with neither or both contacts closed for 1 s (the last valid position "   \
      "is kept)")                                                                                  \
    X(BP_FLT_CB_A429_PARITY, 0x0701u, AZOS_SEV_CAUTION, "CBIT: ARINC 429 parity error rate")       \
    X(BP_FLT_CB_A429_SSM, 0x0702u, AZOS_SEV_CAUTION, "CBIT: ARINC 429 SSM error rate")             \
    X(BP_FLT_CB_A429_REFRESH, 0x0703u, AZOS_SEV_CAUTION, "CBIT: ARINC 429 label refresh")          \
    X(BP_FLT_CB_A429_WRAP, 0x0704u, AZOS_SEV_CAUTION,                                              \
      "CBIT: ARINC 429 wrap-around word missing or different")                                     \
    X(BP_FLT_CB_CAN_PASSIVE, 0x0705u, AZOS_SEV_ADVISORY, "CBIT: CAN error passive")                \
    X(BP_FLT_CB_CAN_BUSOFF, 0x0706u, AZOS_SEV_CAUTION, "CBIT: CAN bus-off")                        \
    X(BP_FLT_CB_CAN_E2E, 0x0707u, AZOS_SEV_CAUTION, "CBIT: CAN E2E error rate")                    \
    X(BP_FLT_CB_CAN_REFRESH, 0x0708u, AZOS_SEV_CAUTION, "CBIT: CAN message refresh")               \
    X(BP_FLT_CB_CAN_LOAD, 0x0709u, AZOS_SEV_ADVISORY, "CBIT: CAN bus load")                        \
    X(BP_FLT_CB_CAN_WRAP, 0x070Au, AZOS_SEV_CAUTION,                                               \
      "CBIT: CAN self-reception missing or different")                                             \
    X(BP_FLT_CB_CCDL, 0x070Bu, AZOS_SEV_CAUTION, "CBIT: CCDL frame error rate")                    \
    X(BP_FLT_CB_IMU, 0x070Cu, AZOS_SEV_CAUTION, "CBIT: IMU SPI failures")                          \
    X(BP_FLT_CB_AIN, 0x070Du, AZOS_SEV_CAUTION, "CBIT: analogue-input SPI failures")               \
    X(BP_FLT_CB_MAG, 0x070Eu, AZOS_SEV_CAUTION, "CBIT: magnetometer SPI failures")                 \
    X(BP_FLT_CB_I2C, 0x070Fu, AZOS_SEV_CAUTION, "CBIT: I2C failures")                              \
    X(BP_FLT_CB_TEMP_WARN, 0x0710u, AZOS_SEV_ADVISORY,                                             \
      "CBIT: board temperature above the warning limit")                                           \
    X(BP_FLT_CB_TEMP_FAIL, 0x0711u, AZOS_SEV_CAUTION,                                              \
      "CBIT: board temperature above the failure limit or unreadable")                             \
    X(BP_FLT_CB_VOLT_WARN, 0x0712u, AZOS_SEV_ADVISORY,                                             \
      "CBIT: power rail outside the warning band")                                                 \
    X(BP_FLT_CB_VOLT_FAIL, 0x0713u, AZOS_SEV_CAUTION,                                              \
      "CBIT: power rail outside the failure band or unreadable")                                   \
    X(BP_FLT_CB_CUR_WARN, 0x0714u, AZOS_SEV_ADVISORY,                                              \
      "CBIT: lane current above the warning limit")                                                \
    X(BP_FLT_CB_CUR_FAIL, 0x0715u, AZOS_SEV_CAUTION,                                               \
      "CBIT: lane current above the failure limit")                                                \
    X(BP_FLT_CB_NVM, 0x0716u, AZOS_SEV_CAUTION,                                                    \
      "CBIT: FRAM page read-back CRC differs or unreadable")

/**
 * The codes above as X(name, code, maintenance message): the name the maintenance port, the
 * maintenance page and the bus monitor show (maint in faults/hal_bus.ini).
 */
#define BP_FAULTS_MAINT(X)                                                                         \
    X(BP_FLT_NULL_ENG_MON, 0x0001u, "engine mon NULL")                                             \
    X(BP_FLT_NULL_DRIVETRAIN, 0x0002u, "drive train NULL")                                         \
    X(BP_FLT_NULL_FUEL, 0x0003u, "fuel NULL")                                                      \
    X(BP_FLT_NULL_MAG, 0x0004u, "mag NULL")                                                        \
    X(BP_FLT_NULL_ROUTE, 0x0005u, "route NULL")                                                    \
    X(BP_FLT_BUS_SEND_PARAM, 0x0006u, "bus send arg")                                              \
    X(BP_FLT_MAINT_SEND_PARAM, 0x0007u, "maint send NULL")                                         \
    X(BP_FLT_MAINT_FULL, 0x0008u, "maint replies full")                                            \
    X(BP_FLT_BIT_RAM, 0x0009u, "RAM test")                                                         \
    X(BP_FLT_BIT_ROM_PARAM, 0x000Au, "ROM test NULL")                                              \
    X(BP_FLT_BIT_WDG, 0x000Bu, "watchdog test")                                                    \
    X(BP_FLT_CUE_REJECT, 0x000Cu, "cue rejected")                                                  \
    X(BP_FLT_NULL_IMU, 0x000Du, "IMU NULL")                                                        \
    X(BP_FLT_NULL_AHRS, 0x000Eu, "AHRS NULL")                                                      \
    X(BP_FLT_NULL_AIR, 0x000Fu, "air data NULL")                                                   \
    X(BP_FLT_NULL_RADALT, 0x0010u, "radalt NULL")                                                  \
    X(BP_FLT_NULL_GNSS, 0x0011u, "GNSS NULL")                                                      \
    X(BP_FLT_NULL_INCEPTORS, 0x0012u, "inceptors NULL")                                            \
    X(BP_FLT_NULL_ROTOR, 0x0013u, "rotor NULL")                                                    \
    X(BP_FLT_NULL_ENGINE, 0x0014u, "engine NULL")                                                  \
    X(BP_FLT_NULL_ACT_FB, 0x0015u, "servo feedback NULL")                                          \
    X(BP_FLT_NULL_POWER, 0x0016u, "power NULL")                                                    \
    X(BP_FLT_NULL_COCKPIT, 0x0017u, "cockpit NULL")                                                \
    X(BP_FLT_NULL_ACT_CMD, 0x0018u, "servo command NULL")                                          \
    X(BP_FLT_NULL_ENGINE_CMD, 0x0019u, "engine command NULL")                                      \
    X(BP_FLT_CCDL_SEND_PARAM, 0x001Au, "CCDL send arg")                                            \
    X(BP_FLT_CCDL_RECV_PARAM, 0x001Bu, "CCDL receive arg")                                         \
    X(BP_FLT_NULL_NVM, 0x001Cu, "NVM NULL")                                                        \
    X(BP_FLT_NULL_ANNUNC, 0x001Du, "annunciators NULL")                                            \
    X(BP_FLT_BIT_IO, 0x001Eu, "I/O test")                                                          \
    X(BP_FLT_NULL_OBST, 0x001Fu, "obstacles NULL")                                                 \
    X(BP_FLT_NULL_ELEC, 0x0020u, "elec NULL")                                                      \
    X(BP_FLT_NULL_VIS, 0x0021u, "vision link NULL")                                                \
    X(BP_FLT_A429_PARITY, 0x0101u, "A429 parity")                                                  \
    X(BP_FLT_A429_SDI, 0x0102u, "A429 SDI")                                                        \
    X(BP_FLT_A429_SSM, 0x0103u, "A429 SSM fail")                                                   \
    X(BP_FLT_A429_TIMEOUT, 0x0104u, "A429 timeout")                                                \
    X(BP_FLT_A429_BCD, 0x0105u, "A429 BCD digit")                                                  \
    X(BP_FLT_A429_LABEL, 0x0106u, "A429 unknown label")                                            \
    X(BP_FLT_A429_OVERRUN, 0x0107u, "A429 FIFO overrun")                                           \
    X(BP_FLT_A429_TXFULL, 0x0108u, "A429 TX full")                                                 \
    X(BP_FLT_GNSS_TEAR, 0x0109u, "GNSS torn fix")                                                  \
    X(BP_FLT_CAN_E2E_CRC, 0x0201u, "CAN E2E CRC")                                                  \
    X(BP_FLT_CAN_E2E_REP, 0x0202u, "CAN E2E repeated")                                             \
    X(BP_FLT_CAN_E2E_SEQ, 0x0203u, "CAN E2E sequence")                                             \
    X(BP_FLT_CAN_ID, 0x0204u, "CAN unknown ID")                                                    \
    X(BP_FLT_CAN_RCI, 0x0205u, "CAN wrong RCI")                                                    \
    X(BP_FLT_CAN_DLC, 0x0206u, "CAN wrong DLC")                                                    \
    X(BP_FLT_CAN_TIMEOUT, 0x0207u, "CAN timeout")                                                  \
    X(BP_FLT_CAN_BUSOFF, 0x0208u, "CAN bus-off")                                                   \
    X(BP_FLT_CAN_OVERRUN, 0x0209u, "CAN FIFO overrun")                                             \
    X(BP_FLT_CAN_TXFULL, 0x020Au, "CAN TX full")                                                   \
    X(BP_FLT_CAN_STATUS, 0x020Bu, "CAN node invalid")                                              \
    X(BP_FLT_CAN_PASSIVE, 0x020Cu, "CAN error passive")                                            \
    X(BP_FLT_CAN_E2E_LOST, 0x020Du, "CAN E2E lost")                                                \
    X(BP_FLT_CAN_BUSERR, 0x020Eu, "CAN bus error")                                                 \
    X(BP_FLT_CAN_ROUTE, 0x020Fu, "route segment")                                                  \
    X(BP_FLT_CAN_ROUTE_LEN, 0x0210u, "route length")                                               \
    X(BP_FLT_CAN_OBST, 0x0211u, "obstacle segment")                                                \
    X(BP_FLT_CAN_OBST_LEN, 0x0212u, "obstacle count")                                              \
    X(BP_FLT_CAN_OBST_CRC, 0x0213u, "obstacle CRC")                                                \
    X(BP_FLT_CAN_OBST_VALUE, 0x0214u, "obstacle value")                                            \
    X(BP_FLT_CCDL_FCS, 0x0301u, "CCDL FCS")                                                        \
    X(BP_FLT_CCDL_ABORT, 0x0302u, "CCDL abort")                                                    \
    X(BP_FLT_CCDL_ADDR, 0x0303u, "CCDL address")                                                   \
    X(BP_FLT_CCDL_FORMAT, 0x0304u, "CCDL format")                                                  \
    X(BP_FLT_CCDL_RXOVR, 0x0305u, "CCDL RX overrun")                                               \
    X(BP_FLT_CCDL_TXFULL, 0x0306u, "CCDL TX full")                                                 \
    X(BP_FLT_CCDL_SHORT, 0x0307u, "CCDL short frame")                                              \
    X(BP_FLT_CCDL_RX_SIZE, 0x0308u, "CCDL RX too long")                                            \
    X(BP_FLT_IMU_XFER, 0x0401u, "IMU transfer")                                                    \
    X(BP_FLT_IMU_SUM, 0x0402u, "IMU checksum")                                                     \
    X(BP_FLT_IMU_DIAG, 0x0403u, "IMU diagnostic")                                                  \
    X(BP_FLT_IMU_STALE, 0x0404u, "IMU stale")                                                      \
    X(BP_FLT_AIN_XFER, 0x0411u, "ADC transfer")                                                    \
    X(BP_FLT_AIN_CRC, 0x0412u, "ADC CRC")                                                          \
    X(BP_FLT_AIN_STATUS, 0x0413u, "ADC status")                                                    \
    X(BP_FLT_AIN_EXC, 0x0414u, "RVDT excitation")                                                  \
    X(BP_FLT_MAG_XFER, 0x0415u, "MAG transfer")                                                    \
    X(BP_FLT_MAG_CRC, 0x0416u, "MAG CRC")                                                          \
    X(BP_FLT_MAG_STATUS, 0x0417u, "MAG status")                                                    \
    X(BP_FLT_I2C_NACK, 0x0501u, "I2C NACK")                                                        \
    X(BP_FLT_I2C_RETRY, 0x0502u, "I2C retry")                                                      \
    X(BP_FLT_I2C_RANGE, 0x0503u, "VBUS range")                                                     \
    X(BP_FLT_I2C_AGREE, 0x0504u, "VBUS disagree")                                                  \
    X(BP_FLT_I2C_ID, 0x0505u, "I2C device ID")                                                     \
    X(BP_FLT_I2C_TEMP, 0x0506u, "temp implausible")                                                \
    X(BP_FLT_NVM_RANGE, 0x0507u, "NVM range")                                                      \
    X(BP_FLT_DIN_SWITCH, 0x0601u, "engine switch")                                                 \
    X(BP_FLT_NR_SIGNAL, 0x0602u, "NR no signal")                                                   \
    X(BP_FLT_DIN_RBRK, 0x0603u, "rotor brake lever switch")                                        \
    X(BP_FLT_CB_A429_PARITY, 0x0701u, "CBIT A429 parity")                                          \
    X(BP_FLT_CB_A429_SSM, 0x0702u, "CBIT A429 SSM")                                                \
    X(BP_FLT_CB_A429_REFRESH, 0x0703u, "CBIT A429 refresh")                                        \
    X(BP_FLT_CB_A429_WRAP, 0x0704u, "CBIT A429 wrap")                                              \
    X(BP_FLT_CB_CAN_PASSIVE, 0x0705u, "CBIT CAN passive")                                          \
    X(BP_FLT_CB_CAN_BUSOFF, 0x0706u, "CBIT CAN bus-off")                                           \
    X(BP_FLT_CB_CAN_E2E, 0x0707u, "CBIT CAN E2E")                                                  \
    X(BP_FLT_CB_CAN_REFRESH, 0x0708u, "CBIT CAN refresh")                                          \
    X(BP_FLT_CB_CAN_LOAD, 0x0709u, "CBIT CAN load")                                                \
    X(BP_FLT_CB_CAN_WRAP, 0x070Au, "CBIT CAN wrap")                                                \
    X(BP_FLT_CB_CCDL, 0x070Bu, "CBIT CCDL")                                                        \
    X(BP_FLT_CB_IMU, 0x070Cu, "CBIT IMU")                                                          \
    X(BP_FLT_CB_AIN, 0x070Du, "CBIT ADC")                                                          \
    X(BP_FLT_CB_MAG, 0x070Eu, "CBIT MAG")                                                          \
    X(BP_FLT_CB_I2C, 0x070Fu, "CBIT I2C")                                                          \
    X(BP_FLT_CB_TEMP_WARN, 0x0710u, "CBIT temp warn")                                              \
    X(BP_FLT_CB_TEMP_FAIL, 0x0711u, "CBIT temp fail")                                              \
    X(BP_FLT_CB_VOLT_WARN, 0x0712u, "CBIT volt warn")                                              \
    X(BP_FLT_CB_VOLT_FAIL, 0x0713u, "CBIT volt fail")                                              \
    X(BP_FLT_CB_CUR_WARN, 0x0714u, "CBIT current warn")                                            \
    X(BP_FLT_CB_CUR_FAIL, 0x0715u, "CBIT current fail")                                            \
    X(BP_FLT_CB_NVM, 0x0716u, "CBIT NVM CRC")

#endif /* BUS_FAULTS_H */
