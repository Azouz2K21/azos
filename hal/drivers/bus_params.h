/**
 * @file bus_params.h
 * @brief Parameters of the avionics data buses: protocol formats, the message catalogue of the
 *        interface control document (docs/icd/avionics-buses.md), scalings, rates, timeouts,
 *        device registers, continuous built-in test limits and the HAL bus fault codes.
 *
 * Every constant of the bus drivers (hal/drivers) and of the SITL bus HAL (hal/sitl/hal_sitl_bus.c)
 * is defined here with its unit and meaning. The simulator's device models use the same
 * catalogue (sim/devices/dev_params.h holds the simulator-only values). Real literals are float.
 * Requirements: HLR-HAL-020 to HLR-HAL-039.
 */
#ifndef BUS_PARAMS_H
#define BUS_PARAMS_H

/* =============================================================================================
 * General
 * ============================================================================================= */

#define BP_BITS_PER_BYTE 8u               /**< Bits in a byte. */
#define BP_BYTE_MASK 0xFFu                /**< Mask of the low byte. */
#define BP_BYTE_MSB 0x80u                 /**< Most significant bit of a byte. */
#define BP_BYTE1 1u                       /**< Offset of the second byte of a multi-byte field. */
#define BP_BYTE2 2u                       /**< Offset of the third byte of a multi-byte field. */
#define BP_NIBBLE_MASK 0x0Fu              /**< Mask of the low nibble. */
#define BP_NIBBLE_BITS 4u                 /**< Bits in a nibble. */
#define BP_WORD16_BITS 16u                /**< Bits in a 16-bit word. */
#define BP_WORD32_BITS 32u                /**< Bits in a 32-bit word. */
#define BP_US_PER_MS 1000u                /**< Microseconds per millisecond. */
#define BP_US_PER_SEC 1000000u            /**< Microseconds per second. */
#define BP_PCT_U 100u                     /**< Percent per unit (integer). */
#define BP_COUNT_MAX 255u                 /**< Saturation of 8-bit counters. */
#define BP_PCT 100.0f                     /**< Percent per unit. */
#define BP_FT_TO_M 0.3048f                /**< Metres per foot. */
#define BP_KT_TO_MPS 0.514444444f         /**< Metres per second per knot. */
#define BP_FPM_TO_MPS 0.00508f            /**< Metres per second per foot per minute. */
#define BP_TWO_PI_F 6.28318531f           /**< Two pi, rad. */
#define BP_DEG_TO_RAD 0.0174532925f       /**< Radians per degree. */
#define BP_G_MPS2 9.80665f                /**< Standard gravity, m/s^2 per g. */
#define BP_HALF 0.5f                      /**< One half (rounding). */
#define BP_TENTHS 10.0f                   /**< Tenths per unit (fault details). */

/* =============================================================================================
 * CRC parameters (catalogue model: width, poly, init, refin, refout, xorout)
 * ============================================================================================= */

#define BP_CRC8_POLY 0x1Du          /**< CRC-8/SAE-J1850 polynomial x^8+x^4+x^3+x^2+1. */
#define BP_CRC8_INIT 0xFFu          /**< CRC-8/SAE-J1850 initial register. */
#define BP_CRC8_XOROUT 0xFFu        /**< CRC-8/SAE-J1850 final XOR. */
#define BP_CRC15_POLY 0x4599u       /**< CRC-15/CAN polynomial x^15+x^14+x^10+x^8+x^7+x^4+x^3+1. */
#define BP_CRC15_MASK 0x7FFFu       /**< CRC-15 register mask. */
#define BP_CRC15_TOP 14u            /**< CRC-15 register top bit position. */
#define BP_CRC16_POLY 0x1021u       /**< CRC-16/CCITT polynomial x^16+x^12+x^5+1. */
#define BP_CRC16_INIT 0xFFFFu       /**< CRC-16/CCITT-FALSE initial register. */
#define BP_CRC16_TOP 0x8000u        /**< CRC-16 register top bit. */

/* =============================================================================================
 * ARINC 429 word format (integer bit = ARINC bit - 1)
 * ============================================================================================= */

#define BP_A429_LABEL_MASK 0xFFu        /**< Bits 0-7: label, bit-reversed. */
#define BP_A429_SDI_SHIFT 8u            /**< Bits 8-9: SDI. */
#define BP_A429_SDI_MASK 3u             /**< SDI field mask. */
#define BP_A429_DATA_MASK 0x1FFFFF00u   /**< Bits 8-28: SDI and data (20-bit BNR fields use bits 8-9). */
#define BP_A429_SSM_SHIFT 29u           /**< Bits 29-30: SSM. */
#define BP_A429_SSM_MASK 3u             /**< SSM field mask. */
#define BP_A429_PARITY 0x80000000u      /**< Bit 31: parity, set for odd parity. */
#define BP_A429_SIGN_BIT 28u            /**< BNR sign bit (ARINC bit 29). */
#define BP_A429_SIG_MAX 20u             /**< Largest BNR significant bits. */
#define BP_A429_DIS_LSB 10u             /**< Discrete words: first data bit (ARINC bit 11). */
#define BP_A429_BCD_MSD_SHIFT 26u       /**< BCD digit 0 (most significant, 3 bits) at bits 26-28. */
#define BP_A429_BCD_MSD_MASK 7u         /**< BCD digit 0 mask. */
#define BP_A429_BCD_DIGIT_MASK 15u      /**< BCD digit 1-4 mask. */
#define BP_A429_BCD_MAX_DIGIT 9u        /**< Largest valid BCD digit. */
#define BP_A429_BCD_DIGITS 5u           /**< Largest number of BCD digits. */
#define BP_A429_WORD_BITS 36u           /**< Bit times per word on the bus: 32 bits and a 4-bit gap. */
#define BP_A429_SSM_FW 0u               /**< BNR SSM failure warning. */
#define BP_A429_SSM_NCD 1u              /**< BNR SSM no computed data. */
#define BP_A429_SSM_FT 2u               /**< BNR SSM functional test. */
#define BP_A429_SSM_NO 3u               /**< BNR SSM normal operation. */
#define BP_A429_DIS_NO 0u               /**< Discrete and BCD SSM: normal (plus). */
#define BP_A429_DIS_NCD 1u              /**< Discrete and BCD SSM: no computed data. */
#define BP_A429_DIS_FT 2u               /**< Discrete and BCD SSM: functional test. */
#define BP_A429_DIS_FW 3u               /**< Discrete SSM: failure warning (BCD: minus). */
#define BP_A429_BCD_PLUS 0u             /**< BCD SSM: plus, north, east, right, to, above. */
#define BP_A429_BCD_MINUS 3u            /**< BCD SSM: minus, south, west, left, from, below. */
#define BP_A429_FMT_BNR 0u              /**< Catalogue format: binary. */
#define BP_A429_FMT_BCD 1u              /**< Catalogue format: binary-coded decimal. */
#define BP_A429_FMT_DIS 2u              /**< Catalogue format: discrete bits. */
#define BP_A429_FMT_FINE 3u             /**< Catalogue format: fine part of a position (unsigned field). */
#define BP_A429_LABEL_FAULT 0200u       /**< Label corruption used by fault injection (XOR, octal). */

/* =============================================================================================
 * CAN 2.0B frame format and ARINC 825 identifier
 * ============================================================================================= */

#define BP_CAN_DATA_MAX 8u          /**< Largest data length of a classic CAN frame, bytes. */
#define BP_CAN_BITS_MAX 160u        /**< Bit buffer for one frame stream (longest: 157 bits). */
#define BP_CAN_IFS_BITS 3u          /**< Intermission between frames, bit times. */
#define BP_CAN_STUFF_RUN 5u         /**< Equal bits after which a stuff bit is inserted. */
#define BP_CAN_ID_A_BITS 11u        /**< Base identifier bits. */
#define BP_CAN_ID_B_BITS 18u        /**< Identifier extension bits. */
#define BP_CAN_DLC_BITS 4u          /**< Data length code bits. */
#define BP_CAN_CRC_BITS 15u         /**< CRC sequence bits. */
#define BP_CAN_TAIL_BITS 10u        /**< CRC delimiter, ACK slot, ACK delimiter and 7 end-of-frame bits. */
#define BP_CAN_RAW_MAX 118u         /**< Unstuffed bits SOF..CRC, extended frame with 8 bytes. */
#define BP_CAN_IDX_RTR_STD 12u      /**< Unstuffed index of RTR, standard frame. */
#define BP_CAN_IDX_IDE 13u          /**< Unstuffed index of IDE. */
#define BP_CAN_IDX_ID_B 14u         /**< Unstuffed index of the identifier extension. */
#define BP_CAN_IDX_RTR_EXT 32u      /**< Unstuffed index of RTR, extended frame. */
#define BP_CAN_IDX_DLC_STD 15u      /**< Unstuffed index of the DLC, standard frame. */
#define BP_CAN_IDX_DLC_EXT 35u      /**< Unstuffed index of the DLC, extended frame. */
#define BP_CAN_TO_IDE 14u           /**< Unstuffed bits up to and including IDE. */
#define BP_CAN_TO_DLC_STD 19u       /**< Unstuffed bits up to the end of the DLC, standard frame. */
#define BP_CAN_TO_DLC_EXT 39u       /**< Unstuffed bits up to the end of the DLC, extended frame. */
#define BP_CAN_STUFFABLE_STD 34u    /**< Stuffable bits besides data, standard frame. */
#define BP_CAN_STUFFABLE_EXT 54u    /**< Stuffable bits besides data, extended frame. */
#define BP_CAN_STUFF_DIV 4u         /**< Worst case: one stuff bit per 4 bits after the first. */
#define BP_CAN_SRR_IDE 3u           /**< SRR and IDE of an extended frame (both recessive). */
#define BP_CAN_SRR_IDE_BITS 2u      /**< Bits of SRR and IDE. */
#define BP_CAN_CTRL_BITS 3u         /**< RTR, r1, r0 (extended) or RTR, IDE, r0 (standard), all dominant. */
#define BP_CAN_ACK_DELIM 2u         /**< Index of the ACK delimiter after the CRC sequence. */

#define BP_A825_LCC_SHIFT 26u       /**< LCC: bits 26-28. */
#define BP_A825_LCC_MASK 7u         /**< LCC mask. */
#define BP_A825_FID_SHIFT 19u       /**< FID: bits 19-25. */
#define BP_A825_FID_MASK 0x7Fu      /**< FID mask. */
#define BP_A825_LCL_SHIFT 17u       /**< LCL: bit 17. */
#define BP_A825_PVT_SHIFT 16u       /**< PVT: bit 16. */
#define BP_A825_DOC_SHIFT 2u        /**< DOC: bits 2-15. */
#define BP_A825_DOC_MASK 0x3FFFu    /**< DOC mask. */
#define BP_A825_RCI_MASK 3u         /**< RCI: bits 0-1. */
#define BP_A825_LCC_EEC 0u          /**< Logical channel: exception event (highest priority). */
#define BP_A825_LCC_NOC 2u          /**< Logical channel: normal operation. */
#define BP_A825_LCC_NSC 4u          /**< Logical channel: node service. */
#define BP_A825_LCC_TMC 6u          /**< Logical channel: test and maintenance. */

/* =============================================================================================
 * End-to-end protection (CAN payloads)
 * ============================================================================================= */

#define BP_E2E_CRC_BYTE 0u          /**< Payload byte holding the CRC-8. */
#define BP_E2E_CTR_BYTE 1u          /**< Payload byte holding the counter (low nibble) and flags. */
#define BP_E2E_DATA_BYTE 2u         /**< First data byte. */
#define BP_E2E_MIN_LEN 2u           /**< Shortest protected payload, bytes. */
#define BP_E2E_ID_BYTES 2u          /**< Data ID bytes covered by the CRC (low byte first). */
#define BP_E2E_COUNTER_MAX 14u      /**< Counter range 0..14 (15 never sent). */
#define BP_E2E_COUNTER_MOD 15u      /**< Counter modulus. */
#define BP_E2E_FLAGS_MASK 0xF0u     /**< Message flags in the high nibble of byte 1. */
#define BP_E2E_MAX_DELTA 2u         /**< Largest accepted counter jump (one message lost). */
#define BP_E2E_ID_RCI_SHIFT 14u     /**< Data ID = DOC | RCI << 14. */

/* =============================================================================================
 * HDLC framing of the cross-channel data link
 * ============================================================================================= */

#define BP_HDLC_FLAG 0x7Eu          /**< Frame delimiter. */
#define BP_HDLC_ESC 0x7Du           /**< Control escape. */
#define BP_HDLC_XOR 0x20u           /**< An escaped byte is XORed with this value. */
#define BP_HDLC_CTRL_UI 0x03u       /**< Control field: unnumbered information frame. */
#define BP_HDLC_ADDR_BASE 0xA0u     /**< Address field: 0xA0 + sending lane. */
#define BP_HDLC_HDR 3u              /**< Address, control and channel bytes. */
#define BP_HDLC_IDX_ADDR 0u         /**< Index of the address byte. */
#define BP_HDLC_IDX_CTRL 1u         /**< Index of the control byte. */
#define BP_HDLC_IDX_CH 2u           /**< Index of the channel byte. */
#define BP_HDLC_FCS 4u              /**< Frame check sequence: CRC-32, least significant byte first. */
#define BP_HDLC_INFO_MAX 256u       /**< Largest message (HAL_CCDL_MAX), bytes. */
#define BP_HDLC_RAW_MAX 263u        /**< Unstuffed frame: header, message and FCS, bytes. */
#define BP_HDLC_WIRE_MAX 528u       /**< Stuffed frame with two flags, bytes (every byte escaped). */
#define BP_HDLC_FLAGS 2u            /**< Flags per frame (opening and closing). */
#define BP_HDLC_STUFF_MAX 2u        /**< Wire bytes per frame byte at worst (every byte escaped). */

/* =============================================================================================
 * Bus rates
 * ============================================================================================= */

#define BP_A429_HS_BPS 100000u      /**< ARINC 429 high speed, bit/s. */
#define BP_A429_LS_BPS 12500u       /**< ARINC 429 low speed, bit/s. */
#define BP_CAN_A_BPS 1000000u       /**< Lane actuator bus CAN-A (MCE channels only), bit/s. */
#define BP_CAN_B_BPS 500000u        /**< Lane engine and airframe bus CAN-B (EIU, DMU, FQU, MDL), bit/s. */
#define BP_CCDL_BPS 10000000u       /**< CCDL RS-422 link, bit/s. */
#define BP_CCDL_BITS_PER_BYTE 10u   /**< UART 8N1: start, 8 data, stop. */
#define BP_SPI_IMU_HZ 2000000u      /**< IMU SPI clock in burst mode, Hz. */
#define BP_SPI_AIN_HZ 8000000u      /**< Analogue-input ADC SPI clock, Hz. */
#define BP_SPI_MAG_HZ 1000000u      /**< Magnetometer SPI clock, Hz. */
#define BP_I2C_HZ 400000u           /**< Board I2C clock (fast mode), Hz. */
#define BP_I2C_BITS_PER_BYTE 9u     /**< I2C: 8 data bits and the acknowledge bit. */
#define BP_I2C_FRAME_BITS 2u        /**< I2C: START and STOP conditions. */
#define BP_CCDL_PERIOD_US 6250u     /**< Each lane sends its sensor and command messages once per minor frame, us. */
#define BP_BUS_LOAD_MAX_PCT 50u     /**< Design limit of the worst-case load of every bus and link, %. */

/* =============================================================================================
 * ARINC 429 receivers and transmitter of a lane
 * ============================================================================================= */

#define BP_A429_CH_AHRS 0u          /**< Receiver 0: AHRS, high speed. */
#define BP_A429_CH_ADC 1u           /**< Receiver 1: air data computer, high speed. */
#define BP_A429_CH_RA 2u            /**< Receiver 2: radar altimeter, low speed. */
#define BP_A429_CH_GNSS 3u          /**< Receiver 3: GNSS receiver, high speed. */
#define BP_A429_CH_WRAP 4u          /**< Receiver 4: wrap-around of the lane's own transmitter. */
#define BP_A429_RX_CH 5u            /**< Receivers per lane. */
#define BP_A429_FIFO 32u            /**< Receive FIFO per receiver, words. */
#define BP_A429_TX_FIFO 8u          /**< Transmit FIFO, words. */
#define BP_A429_SDI_BASE 1u         /**< SDI of lane A's LRU (installation 1); lane B 2, lane C 3. */

/* AHRS */
#define BP_L_PITCH 0324u            /**< Pitch angle, BNR, deg, + nose up. */
#define BP_L_ROLL 0325u             /**< Roll angle, BNR, deg, + right wing down. */
#define BP_L_THDG 0314u             /**< True heading, BNR, deg, -180..180 (0..360 clockwise). */
#define BP_ATT_SIG 14u              /**< Pitch and roll significant bits. */
#define BP_ATT_RES 0.010986328f     /**< Pitch and roll resolution, deg (180 / 2^14). */
#define BP_HDG_SIG 15u              /**< Heading significant bits. */
#define BP_HDG_RES 0.005493164f     /**< Heading resolution, deg (180 / 2^15). */
#define BP_ATT_PERIOD_US 10000u     /**< Pitch and roll transmit interval, us (100 Hz). */
#define BP_HDG_PERIOD_US 20000u     /**< Heading transmit interval, us (50 Hz). */
/* Air data computer (computed data) */
#define BP_L_PALT 0203u             /**< Pressure altitude, BNR, ft. */
#define BP_L_CAS 0206u              /**< Computed airspeed, BNR, kt. */
#define BP_L_ALT_RATE 0212u         /**< Altitude rate, BNR, ft/min, + up. */
#define BP_PALT_SIG 17u             /**< Pressure altitude significant bits. */
#define BP_PALT_RES 1.0f            /**< Pressure altitude resolution, ft (range 131072). */
#define BP_CAS_SIG 14u              /**< Computed airspeed significant bits. */
#define BP_CAS_RES 0.0625f          /**< Computed airspeed resolution, kt (range 1024). */
#define BP_ALTR_SIG 11u             /**< Altitude rate significant bits. */
#define BP_ALTR_RES 16.0f           /**< Altitude rate resolution, ft/min (range 32768). */
#define BP_ADC_PERIOD_US 20000u     /**< Computed air data interval, us (50 Hz). */
/* Air data module (raw data, same bus): pressures as 20-bit BNR in data bits 9-28 (no SDI) */
#define BP_L_PT 0242u               /**< Total (pitot) pressure, BNR, hPa (mbar). */
#define BP_L_PS 0246u               /**< Static pressure, uncorrected, BNR, hPa. */
#define BP_L_TAT 0211u              /**< Total air temperature, BNR, deg C. */
#define BP_L_PITOT_HEAT 0263u       /**< Pitot probe heater current, BNR, A. */
#define BP_L_TAT_HEAT 0264u         /**< Air temperature probe heater current, BNR, A. */
#define BP_PRESS_SIG 20u            /**< Pressure significant bits (sign in bit 29, data bits 9-28). */
#define BP_PRESS_RES 0.001953125f   /**< Pressure resolution, hPa (range 2048 hPa; 0.195 Pa). */
#define BP_TEMP_SIG 11u             /**< Air temperature significant bits. */
#define BP_TEMP_RES 0.25f           /**< Air temperature resolution, deg C (range 512). */
#define BP_HEAT_SIG 12u             /**< Heater current significant bits. */
#define BP_HEAT_RES 0.0078125f      /**< Heater current resolution, A (range 32 A). */
#define BP_PRESS_PERIOD_US 20000u   /**< Pressure interval, us (50 Hz). */
#define BP_TEMP_PERIOD_US 100000u   /**< Air temperature interval, us (10 Hz). */
#define BP_HEAT_PERIOD_US 200000u   /**< Heater current interval, us (5 Hz). */
#define BP_HPA_TO_PA 100.0f         /**< Pascal per hectopascal. */
/* Radar altimeter */
#define BP_L_RALT 0164u             /**< Radio height, BNR, ft. */
#define BP_RALT_SIG 16u             /**< Radio height significant bits. */
#define BP_RALT_RES 0.125f          /**< Radio height resolution, ft (range 8192). */
#define BP_RALT_PERIOD_US 20000u    /**< Radio height interval, us (50 Hz, low speed). */
/* GNSS receiver (ARINC 743A labels) */
#define BP_L_GLAT 0110u             /**< GNSS latitude: top 21 bits of the position code, BNR 20 + sign (no SDI). */
#define BP_L_GLON 0111u             /**< GNSS longitude: top 21 bits of the position code (no SDI). */
#define BP_L_GLAT_F 0120u           /**< GNSS latitude fine: next 11 bits of the position code. */
#define BP_L_GLON_F 0121u           /**< GNSS longitude fine. */
#define BP_L_GALT 0076u             /**< GNSS altitude (MSL), BNR, 20 bits, ft (no SDI). */
#define BP_L_GVNS 0166u             /**< GNSS north-south velocity, BNR, kt, + north. */
#define BP_L_GVEW 0174u             /**< GNSS east-west velocity, BNR, kt, + east. */
#define BP_L_GVZ 0165u              /**< GNSS vertical velocity, BNR, ft/min, + up. */
#define BP_L_UTC 0125u              /**< UTC hours, minutes, tenths of minutes, BCD (5 digits). */
#define BP_POS_SIG 20u              /**< Coarse latitude and longitude significant bits. */
#define BP_POS_FINE_BITS 11u        /**< Fine latitude and longitude bits. */
#define BP_POS_FINE_LSB 18u         /**< Integer bit of the least significant fine bit (bits 18-28). */
#define BP_POS_FINE_MASK 0x7FFu     /**< Fine part of the 32-bit position code. */
#define BP_GALT_SIG 20u             /**< GNSS altitude significant bits. */
#define BP_GALT_RES 0.125f          /**< GNSS altitude resolution, ft (range 131072). */
#define BP_GVH_SIG 15u              /**< Horizontal velocity significant bits. */
#define BP_GVH_RES 0.125f           /**< Horizontal velocity resolution, kt (range 4096). */
#define BP_GVZ_SIG 15u              /**< Vertical velocity significant bits. */
#define BP_GVZ_RES 1.0f             /**< Vertical velocity resolution, ft/min (range 32768). */
#define BP_UTC_DIGITS 5u            /**< UTC BCD digits: h h m m tenth. */
#define BP_GNSS_PERIOD_US 100000u   /**< GNSS fix output interval, us (10 Hz). */
#define BP_UTC_PERIOD_US 1000000u   /**< UTC output interval, us (1 Hz). */
#define BP_GNSS_BURST_US 5000u      /**< All words of one fix arrive within this time, us. */
/* Position code: 32-bit two's complement, LSB = 180 deg / 2^31 (semicircles x 2^31). */
#define BP_POS_LSB_RAD 1.46291808e-9f   /**< Radians per position code count (pi / 2^31). */
#define BP_NAV_LAT0_CODE 620622816      /**< Navigation origin latitude 52 deg N as a position code. */
#define BP_NAV_LON0_CODE 59652323       /**< Navigation origin longitude 5 deg E as a position code. */
#define BP_EARTH_R_M 6371008.8f         /**< Mean Earth radius of the local projection, m. */
#define BP_COS_LAT0 0.615661475f        /**< cos(52 deg): metres east per metre of longitude arc. */
/* FCC output bus (to the maintenance recorder), looped back to receiver 4 */
#define BP_L_MAINT 0350u            /**< FCC maintenance word: CBIT result page, discrete. */
#define BP_MAINT_PERIOD_US 50000u   /**< Maintenance word interval, us (20 Hz: each page at 10 Hz). */
#define BP_MAINT_SEQ_MASK 3u        /**< Sequence counter in data bits 0-1 (+1 every word). */
#define BP_MAINT_PAGE_SHIFT 2u      /**< Page number in data bit 2 (0: tests 0-15, 1: tests 16-31). */
#define BP_MAINT_PAGE_MASK 1u       /**< Page number field. */
#define BP_MAINT_PAGES 2u           /**< Pages sent in turn. */
#define BP_MAINT_FAIL_SHIFT 3u      /**< CBIT failure bits of the page from data bit 3. */
#define BP_MAINT_FAIL_MASK 0xFFFFu  /**< CBIT failure bits per page (16). */
#define BP_MAINT_PAGE_TESTS 16u     /**< CBIT tests per page (page p carries tests 16 p .. 16 p + 15). */
#define BP_MAINT_DATA_BITS 19u      /**< Data bits of the maintenance word (sequence, page, 16 results). */
/* Receive timeouts */
#define BP_TMO_PERIODS 3u           /**< Timeout in transmit intervals (two words may be lost). */

/* =============================================================================================
 * CAN message catalogue. Each lane has two CAN buses, both ARINC 825 one-to-many identifiers
 * (LCC = NOC, LCL = 1, PVT = 0, RCI = lane), data big-endian, E2E bytes 0-1:
 *   CAN-A (BP_CAN_A, 1 Mbit/s): the actuator bus, the lane channel of each actuator MCE only;
 *   CAN-B (BP_CAN_B, 500 kbit/s): the engine and airframe bus, the engine interface units (EIU),
 *          drive-train monitoring unit (DMU), fuel quantity unit (FQU) and mission data loader (MDL).
 * Worst-case load of each bus from this table: bus_can_load_pct() (limit BP_BUS_LOAD_MAX_PCT).
 * ============================================================================================= */

#define BP_CAN_BUSES 2u             /**< CAN buses per lane. */
#define BP_CAN_A 0u                 /**< Bus index of CAN-A, the actuator bus. */
#define BP_CAN_B 1u                 /**< Bus index of CAN-B, the engine and airframe bus. */
#define BP_FID_FCC 27u              /**< Function code of the flight control computer (ATA 27). */
#define BP_FID_FQU 28u              /**< Function code of the fuel quantity unit (ATA 28). */
#define BP_FID_MDL 46u              /**< Function code of the mission data loader (ATA 46). */
#define BP_FID_DMU 63u              /**< Function code of the drive-train monitoring unit (ATA 63). */
#define BP_FID_MCE 67u              /**< Function code of the actuator motor control electronics (ATA 67). */
#define BP_FID_EIU 73u              /**< Function code of the engine interface units (ATA 73). */
#define BP_CAN_LCL 1u               /**< Local bit set: lane buses are never gatewayed. */
/* Data object codes (base + instance) */
#define BP_DOC_ACT_CMD 0x200u       /**< CAN-A, FCC -> MCE: servo command (position, engage, reset), + actuator (0 FWD .. 3 TAIL). */
#define BP_DOC_ACT_STS1 0x280u      /**< CAN-A, MCE -> FCC: status 1 (LVDT position, command echo, current), + actuator. */
#define BP_DOC_ACT_STS2 0x2A0u      /**< CAN-A, MCE -> FCC: status 2 (discretes, BIT word, state and link), + actuator. */
#define BP_DOC_ENG_CMD 0x300u       /**< CAN-B, FCC -> EIU: engine command, + engine (0, 1). */
#define BP_DOC_ENG_DAT1 0x380u      /**< CAN-B, EIU -> FCC: N1, TOT, torque, + engine. */
#define BP_DOC_ENG_DAT2 0x390u      /**< CAN-B, EIU -> FCC: oil pressure and temperature, chip, filter bypass, + engine. */
#define BP_DOC_ENG_DAT3 0x3A0u      /**< CAN-B, EIU -> FCC: N2, fuel flow, fuel pressure, + engine. */
#define BP_DOC_DRV1 0x3C0u          /**< CAN-B, DMU -> FCC: gearbox oil pressure and temperatures, chips. */
#define BP_DOC_DRV2 0x3C1u          /**< CAN-B, DMU -> FCC: rotor 1/rev, n/rev and tail shaft vibration. */
#define BP_DOC_DRV3 0x3C2u          /**< CAN-B, DMU -> FCC: main gearbox input torque. */
#define BP_DOC_FUEL1 0x3D0u         /**< CAN-B, FQU -> FCC: fuel quantity of the three tanks. */
#define BP_DOC_FUEL2 0x3D1u         /**< CAN-B, FQU -> FCC: low-level, boost and transfer pump switches. */
#define BP_DOC_ROUTE 0x3E0u         /**< CAN-B, MDL -> FCC: flight-management route, one segment per frame. */
/* Data lengths */
#define BP_DLC_CMD 4u               /**< Commands: CRC, counter/flags, one 16-bit field. */
#define BP_DLC_SHORT 6u             /**< Data: CRC, counter/flags, two 16-bit fields. */
#define BP_DLC_FULL 8u              /**< Data: CRC, counter/flags, three 16-bit fields (or a route segment). */
/* Intervals */
#define BP_CMD_PERIOD_US 6250u      /**< Commands: once per minor frame, us (160 Hz). */
#define BP_ACT_STS_PERIOD_US 6250u  /**< MCE statuses 1 and 2: once per minor frame, us (160 Hz). */
#define BP_ACT_STS1_DELAY_US 2500u  /**< MCE status 1 is sent this long after each command is received, us. */
#define BP_ACT_STS2_DELAY_US 3050u  /**< MCE status 2 is sent this long after each command is received, us
                                         (both arrive before the next input tick of the lane, 3.75 ms
                                         after its output tick). */
#define BP_ENG_DAT1_PERIOD_US 5000u /**< Engine data 1, us (200 Hz). */
#define BP_ENG_DAT2_PERIOD_US 20000u /**< Engine data 2, us (50 Hz). */
#define BP_ENG_DAT3_PERIOD_US 5000u /**< Engine data 3, us (200 Hz: N2 feeds the overspeed protection). */
#define BP_DRV_PERIOD_US 100000u    /**< Drive-train data 1 to 3, us (10 Hz). */
#define BP_FUEL_PERIOD_US 200000u   /**< Fuel data 1 and 2, us (5 Hz). */
#define BP_ROUTE_PERIOD_US 5000u    /**< Route segment, us (200 Hz: a 16-waypoint route every 0.29 s). */
#define BP_CMD_TMO_US 18750u        /**< A node drops a lane command channel after 3 minor frames, us. */
/* Flags (high nibble of byte 1) */
#define BP_F_ACT_ENGAGE 0x10u       /**< Servo command: lane requests engagement of this channel. */
#define BP_F_ACT_RESET 0x20u        /**< Servo command: reset latched MCE faults and repeat the self-test. */
#define BP_F_ACT_LVDT_OK 0x10u      /**< MCE status 1: LVDT position valid. */
#define BP_MCE_DISC_SHIFT 4u        /**< MCE status 2: discretes HAL_MCE_DISC_* in the flag nibble. */
#define BP_MCE_DISC_MASK 0x0Fu      /**< MCE status 2: discrete bits. */
#define BP_MCE_XALIVE_MASK 0x07u    /**< MCE status 2 link word: channels heard on the intra-actuator link, bits 0-2. */
#define BP_MCE_STATE_SHIFT 8u       /**< MCE status 2 link word: channel state HAL_MCE_ST_* in bits 8-9. */
#define BP_MCE_STATE_MASK 3u        /**< MCE status 2 link word: state field. */
#define BP_MCE_BIT_MASK 0xFFFFu     /**< MCE status 2: HAL_MCE_BIT_* bits carried (bits 0-15). */
#define BP_MCE_CMD_RANGE 1.05f      /**< An MCE rejects a decoded position command beyond this, normalised. */
#define BP_MCE_F_POS 0u             /**< MCE field index: position (command, status 1 LVDT). */
#define BP_MCE_F_CMD 1u             /**< MCE field index: status 1 command echo. */
#define BP_MCE_F_CUR 2u             /**< MCE field index: status 2 current. */
#define BP_MCE_F_BIT 0u             /**< MCE field index: status 2 BIT word. */
#define BP_MCE_F_LINK 1u            /**< MCE field index: status 2 link word. */
#define BP_F_ENG_STARTER 0x10u      /**< Engine command: starter. */
#define BP_F_ENG_IGN 0x20u          /**< Engine command: igniters. */
#define BP_F_ENG_VALVE 0x40u        /**< Engine command: fuel shut-off valve open. */
#define BP_F_VALID 0x10u            /**< Sensor data messages: data valid; route segment: a route is loaded. */
#define BP_F_ENG_CHIP 0x20u         /**< Engine data 2: engine chip detector bridged. */
#define BP_F_ENG_FILTER 0x40u       /**< Engine data 2: fuel filter impending bypass. */
#define BP_F_ENG_MON_VALID 0x80u    /**< Engine data 2: monitoring data (oil temperature, chip, filter) valid. */
#define BP_F_MGB_CHIP 0x20u         /**< Drive-train data 1: main gearbox chip detector bridged. */
#define BP_F_TGB_CHIP 0x40u         /**< Drive-train data 1: tail gearbox chip detector bridged. */
#define BP_FUEL_LOW_BIT 0x0001u     /**< Fuel data 2 switch word: supply tank 1 low level (tank 2: << 1). */
#define BP_FUEL_BOOST_BIT 0x0004u   /**< Fuel data 2 switch word: boost pump 1 pressure (pump 2: << 1). */
#define BP_FUEL_XFER_BIT 0x0010u    /**< Fuel data 2 switch word: transfer pump 1 pressure (pump 2: << 1). */
/* Route segments: byte 2 segment index, bytes 3-7 five bytes of the route serialised in the order
   of its CRC (fcs_fms_route_crc): id (4), n (1), elev (4), n x (n, e, alt, spd (4 each), type
   (1)), crc (4); integers little-endian, floats as their IEEE-754 bits, zero after the end.
   Segments are sent in turn, 0 to the last, and again. */
#define BP_ROUTE_SEG_BYTE 2u        /**< Byte holding the segment index. */
#define BP_ROUTE_DATA_BYTE 3u       /**< First route byte of a segment. */
#define BP_ROUTE_SEG_LEN 5u         /**< Route bytes per segment. */
#define BP_ROUTE_HDR_BYTES 9u       /**< Serialised route header: id, n, elev. */
#define BP_ROUTE_WPT_BYTES 17u      /**< Serialised waypoint: n, e, alt, spd, type. */
#define BP_ROUTE_CRC_BYTES 4u       /**< Serialised CRC. */
#define BP_ROUTE_BYTES_MAX 285u     /**< Longest serialised route (HAL_ROUTE_MAX waypoints). */
#define BP_ROUTE_SEGS_MAX 57u       /**< Segments of the longest route. */
#define BP_ROUTE_N_BYTE 4u          /**< Offset of the waypoint count in the serialised route. */
#define BP_ROUTE_ELEV_BYTE 5u       /**< Offset of the elevation. */
#define BP_U32_BYTES 4u             /**< Bytes of a 32-bit value. */
/* Field scaling: 16-bit fields at bytes 2-3, 4-5, 6-7 */
#define BP_CAN_FIELDS_MAX 3u        /**< Largest number of 16-bit fields in a message. */
#define BP_CAN_FIELD_BYTES 2u       /**< Bytes per field. */
#define BP_NF_CMD 1u                /**< Fields of a command (BP_DLC_CMD). */
#define BP_NF_SHORT 2u              /**< Fields of a short data message (BP_DLC_SHORT). */
#define BP_NF_FULL 3u               /**< Fields of a full data message (BP_DLC_FULL). */
#define BP_NF_SEGMENT 0u            /**< Fields of a route segment (bytes, not fields). */
#define BP_SCALE_POS 3.05185095e-5f /**< Servo position and command echo LSB (int16, 1 / 32767). */
#define BP_SCALE_CUR 0.001f         /**< MCE coil or winding current LSB, A (int16). */
#define BP_SCALE_TEMP 0.1f          /**< Temperature LSB, deg C (int16). */
#define BP_SCALE_BITW 1.0f          /**< Bit word: unsigned bits (uint16). */
#define BP_SCALE_WF 1.52590219e-5f  /**< Fuel flow demand LSB, fraction of maximum (uint16, 1 / 65535). */
#define BP_SCALE_PCT 0.01f          /**< N1, N2, torque LSB, % (uint16 / int16). */
#define BP_SCALE_PRESS 0.01f        /**< Oil and fuel pressure LSB, bar (uint16). */
#define BP_SCALE_VIB 0.001f         /**< Vibration LSB, in/s peak (uint16). */
#define BP_SCALE_FF 0.1f            /**< Fuel flow LSB, kg/h (uint16). */
#define BP_SCALE_QTY 0.1f           /**< Fuel quantity LSB, kg (uint16). */
#define BP_I16_MAX 32767.0f         /**< Largest int16 code. */
#define BP_I16_MIN (-32768.0f)      /**< Smallest int16 code. */
#define BP_U16_MAX 65535.0f         /**< Largest uint16 code. */
#define BP_U16_RANGE 65536          /**< 2^16, for sign extension. */
#define BP_I16_SIGN 0x8000u         /**< Sign bit of a 16-bit field. */
/* Catalogue sizes */
#define BP_CAN_RX_N 20u             /**< Messages received by a lane: 4 + 4 MCE, 3 x 2 EIU, 3 DMU, 2 FQU, 1 MDL. */
#define BP_CAN_TX_N 6u              /**< Messages sent by a lane: 4 servo and 2 engine commands. */
#define BP_CAN_DEFS 13u             /**< Message definitions (each with its instances). */
#define BP_CAN_RX_FIFO 64u          /**< CAN controller receive FIFO, frames. */
#define BP_CAN_TX_QUEUE 16u         /**< CAN controller transmit queue, frames. */
#define BP_CAN_ERR_PASSIVE 128u     /**< Error count at which a node is error passive. */
#define BP_CAN_ERR_BUSOFF 256u      /**< Transmit error count at which a node goes bus-off. */

/* =============================================================================================
 * Cross-channel data link
 * ============================================================================================= */

#define BP_CCDL_FIFO 1024u          /**< UART FIFO per direction and partner, bytes. */

/* =============================================================================================
 * SPI devices
 * ============================================================================================= */

#define BP_SPI_CS_IMU 0u            /**< Chip select of the IMU. */
#define BP_SPI_CS_AIN 1u            /**< Chip select of the analogue-input ADC. */
#define BP_SPI_CS_MAG 2u            /**< Chip select of the magnetometer. */
#define BP_SPI_MAX 32u              /**< Longest SPI transfer, bytes. */
/* IMU, ADIS1647x-like, 16-bit burst read */
#define BP_ADIS_CMD_BURST 0x6800u   /**< Burst read command word. */
#define BP_ADIS_CMD_STEST_LO 0xE804u /**< Write GLOB_CMD low byte = 0x04: start the sensor self test. */
#define BP_ADIS_CMD_STEST_HI 0xE900u /**< Write GLOB_CMD high byte = 0x00. */
#define BP_ADIS_WORDS 10u           /**< Words after the command: DIAG_STAT, 3 gyro, 3 accel, TEMP, DATA_CNTR, CHECKSUM. */
#define BP_ADIS_LEN 22u             /**< Bytes clocked per burst: command word and 10 words. */
#define BP_ADIS_DATA 2u             /**< Byte offset of DIAG_STAT in the received bytes. */
#define BP_ADIS_SUM_BYTES 18u       /**< Bytes covered by the checksum (DIAG_STAT .. DATA_CNTR). */
#define BP_ADIS_W_DIAG 0u           /**< Word index: DIAG_STAT. */
#define BP_ADIS_W_GYRO 1u           /**< Word index: X_GYRO (Y, Z follow). */
#define BP_ADIS_W_ACCL 4u           /**< Word index: X_ACCL (Y, Z follow). */
#define BP_ADIS_W_TEMP 7u           /**< Word index: TEMP_OUT. */
#define BP_ADIS_W_CNTR 8u           /**< Word index: DATA_CNTR. */
#define BP_ADIS_W_SUM 9u            /**< Word index: CHECKSUM. */
#define BP_ADIS_AXES 3u             /**< Axes per sensor. */
#define BP_ADIS_GYRO_LSB_DPS 0.025f /**< Gyro LSB, deg/s (range +-819 deg/s). */
#define BP_ADIS_ACCL_LSB_G 0.00025f /**< Accelerometer LSB, g (range +-8 g). */
#define BP_ADIS_TEMP_LSB_C 0.1f     /**< Temperature LSB, deg C. */
#define BP_ADIS_DIAG_OVERRUN 0x0002u /**< DIAG_STAT: data path overrun. */
#define BP_ADIS_DIAG_SPI 0x0008u    /**< DIAG_STAT: SPI communication error. */
#define BP_ADIS_DIAG_SENSOR 0x0020u /**< DIAG_STAT: sensor failure (also the self-test result). */
#define BP_ADIS_DIAG_MEMORY 0x0040u /**< DIAG_STAT: memory failure. */
#define BP_ADIS_DIAG_CLOCK 0x0080u  /**< DIAG_STAT: clock error. */
#define BP_ADIS_DIAG_MASK 0x00EEu   /**< DIAG_STAT bits that invalidate the data. */
#define BP_ADIS_DIAG_GYRO_SAT 0x0100u /**< DIAG_STAT (this unit's status bits 8-13): a gyro outside its input range. */
#define BP_ADIS_DIAG_ACCL_SAT 0x0200u /**< DIAG_STAT: an accelerometer outside its input range. */
#define BP_ADIS_DIAG_TEMP 0x0400u   /**< DIAG_STAT: sensor temperature outside the operating range. */
#define BP_ADIS_DIAG_CBIT 0x0800u   /**< DIAG_STAT: internal continuous BIT failed. */
#define BP_ADIS_DIAG_ST_DONE 0x1000u /**< DIAG_STAT: power-on self-test completed. */
#define BP_ADIS_DIAG_ST_FAIL 0x2000u /**< DIAG_STAT: power-on self-test failed. */
#define BP_ADIS_SAMPLE_US 500u      /**< Output data interval, us (2000 samples/s). */
#define BP_IMU_STALE_US 5000u       /**< Data invalid when DATA_CNTR has not changed for this long, us. */
/* Analogue-input ADC, ADS131M08-like: 24-bit words STATUS, CH0..CH7, CRC */
#define BP_ADS_CMD_NULL 0x0000u     /**< NULL command: read the conversion data. */
#define BP_ADS_CH 8u                /**< Channels. */
#define BP_ADS_WORD 3u              /**< Bytes per word. */
#define BP_ADS_LEN 30u              /**< Bytes per frame: 10 words. */
#define BP_ADS_CRC_BYTES 27u        /**< Bytes covered by the CRC: STATUS and channel words. */
#define BP_ADS_CRC_AT 27u           /**< Byte offset of the CRC word (CRC in its top 16 bits). */
#define BP_ADS_DRDY 0x00FFu         /**< STATUS: data-ready bits of the eight channels. */
#define BP_ADS_CRC_ERR 0x1000u      /**< STATUS: the device saw a corrupt command. */
#define BP_ADS_FS_V 1.2f            /**< Full-scale input, V. */
#define BP_ADS_FS_CODE 8388608.0f   /**< Code at full scale (2^23). */
#define BP_ADS_SIGN 0x00800000u     /**< 24-bit sign bit. */
#define BP_ADS_RANGE 0x01000000     /**< 2^24, for sign extension. */
#define BP_ADS_CODE_MAX 8388607.0f  /**< Largest 24-bit code. */
#define BP_ADS_CODE_MIN (-8388608.0f) /**< Smallest 24-bit code. */
#define BP_AIN_LON 0u               /**< Channel: cyclic longitudinal RVDT demodulator, V = position. */
#define BP_AIN_LAT 1u               /**< Channel: cyclic lateral RVDT demodulator. */
#define BP_AIN_COLL 2u              /**< Channel: collective RVDT demodulator, V = lever 0..1. */
#define BP_AIN_PED 3u               /**< Channel: pedal RVDT demodulator. */
#define BP_AIN_HYD1 4u              /**< Channel: hydraulic system 1 pressure transducer. */
#define BP_AIN_HYD2 5u              /**< Channel: hydraulic system 2 pressure transducer. */
#define BP_AIN_EXC 6u               /**< Channel: RVDT excitation monitor. */
#define BP_AIN_VOLT_PER_UNIT 1.0f   /**< Inceptor demodulator output, V per unit position. */
#define BP_AIN_BAR_PER_V 300.0f     /**< Pressure transducer scale, bar per V. */
#define BP_AIN_EXC_MIN_V 0.8f       /**< Excitation monitor, lowest valid, V (nominal 0.9 V). */
#define BP_AIN_EXC_MAX_V 1.0f       /**< Excitation monitor, highest valid, V. */
#define BP_MV_PER_V 1000.0f         /**< Millivolts per volt (and milliamps per amp). */
/* Magnetometer: command, STATUS, X, Y, Z (int24, big-endian), TEMP (int16), CRC-16 */
#define BP_MAG_CMD_READ 0xA4u       /**< Burst read command byte. */
#define BP_MAG_LEN 15u              /**< Bytes per frame: command, status, 3 x 3, 2, CRC 2. */
#define BP_MAG_STATUS 1u            /**< Byte offset of STATUS. */
#define BP_MAG_X 2u                 /**< Byte offset of X (Y and Z follow, 3 bytes each). */
#define BP_MAG_TEMP 11u             /**< Byte offset of TEMP. */
#define BP_MAG_CRC 13u              /**< Byte offset of the CRC (over STATUS .. TEMP). */
#define BP_MAG_CRC_BYTES 12u        /**< Bytes covered by the CRC. */
#define BP_MAG_LSB_NT 1.0f          /**< Field LSB, nT. */
#define BP_MAG_TEMP_LSB_C 0.01f     /**< Temperature LSB, deg C. */
#define BP_MAG_ST_DRDY 0x01u        /**< STATUS: new data. */
#define BP_MAG_ST_OVF 0x02u         /**< STATUS: overflow (field out of range). */
#define BP_MAG_ST_FAIL 0x04u        /**< STATUS: self-test failed. */
#define BP_MAG_PERIOD_US 10000u     /**< Magnetometer read interval, us (100 Hz). */
#define BP_MAG_FRESH_US 30000u      /**< mag_read: field valid while its last good frame is at most this old, us (3 reads). */

/* =============================================================================================
 * I2C devices on the lane board
 * ============================================================================================= */

#define BP_I2C_RD 1u                /**< Message flag: read. */
#define BP_I2C_ADDR_INA226 0x40u    /**< Power monitor address. */
#define BP_I2C_ADDR_TMP117 0x48u    /**< Temperature sensor address. */
#define BP_I2C_ADDR_FRAM 0x50u      /**< FRAM (8 KiB, FM24CL64-like) address. */
#define BP_INA226_CURRENT 0x04u     /**< Current register (calibrated). */
#define BP_INA226_VBUS 0x02u        /**< Bus voltage register. */
#define BP_INA226_MFG 0xFEu         /**< Manufacturer ID register. */
#define BP_INA226_MFG_ID 0x5449u    /**< Manufacturer ID ("TI"). */
#define BP_INA226_VBUS_LSB 0.00125f /**< Bus voltage LSB, V. */
#define BP_INA226_CUR_LSB 0.0001f   /**< Current LSB with the board calibration, A. */
#define BP_TMP117_TEMP 0x00u        /**< Temperature register. */
#define BP_TMP117_ID 0x0Fu          /**< Device ID register. */
#define BP_TMP117_DEV_ID 0x0117u    /**< Device ID (low 12 bits). */
#define BP_TMP117_ID_MASK 0x0FFFu   /**< Device ID mask. */
#define BP_TMP117_LSB_C 0.0078125f  /**< Temperature LSB, deg C. */
#define BP_FRAM_SIZE 8192u          /**< FRAM size, bytes (HAL_NVM_SIZE). */
#define BP_FRAM_CHUNK 64u           /**< Bytes per FRAM transaction. */
#define BP_FRAM_ADDR_BYTES 2u       /**< FRAM memory address bytes (big-endian). */
#define BP_FRAM_PAGE 1024u          /**< NVM page checked by one CBIT run, bytes. */
#define BP_FRAM_PAGES 8u            /**< NVM pages. */
#define BP_I2C_RETRIES 2u           /**< Retries of a transaction that was not acknowledged. */
#define BP_REG_BYTES 2u             /**< Bytes per device register (big-endian). */
#define BP_I2C_MSG_MAX 2u           /**< Messages per transaction (write register, read data). */
#define BP_VBUS_MAX_V 36.0f         /**< Highest plausible bus voltage, V (INA226 range). */
#define BP_VBUS_AGREE_V 0.25f       /**< Two consecutive bus voltage reads must agree within this, V. */
#define BP_TEMP_MIN_C (-55.0f)      /**< Lowest plausible board temperature, deg C. */
#define BP_TEMP_MAX_C 150.0f        /**< Highest plausible board temperature, deg C. */

/* =============================================================================================
 * Discretes and frequency input
 * ============================================================================================= */

#define BP_DIN_WOW 0x01u            /**< Input: weight on wheels (closed on the ground). */
#define BP_DIN_ENG1_IDLE 0x02u      /**< Input: engine 1 switch IDLE contact. */
#define BP_DIN_ENG1_FLY 0x04u       /**< Input: engine 1 switch FLY contact. */
#define BP_DIN_ENG2_IDLE 0x08u      /**< Input: engine 2 switch IDLE contact. */
#define BP_DIN_ENG2_FLY 0x10u       /**< Input: engine 2 switch FLY contact. */
#define BP_DIN_MAINT 0x20u          /**< Input: ground maintenance switch. */
#define BP_DIN_DIRECT 0x40u         /**< Input: direct-law switch. */
#define BP_DIN_RELAY 0x80u          /**< Input: servo engage relay auxiliary contact (read back). */
#define BP_DOUT_ENGAGE 0x01u        /**< Output: servo engage relay coil (through the MCE interlock loop). */
#define BP_DOUT_AUX_PUMP 0x02u      /**< Output: electric hydraulic pump. */
#define BP_DOUT_MW 0x04u            /**< Output: MASTER WARNING lamp. */
#define BP_DOUT_MC 0x08u            /**< Output: MASTER CAUTION lamp. */
#define BP_NR_TIMER_HZ 10000000.0f  /**< Rotor speed capture timer clock, Hz. */
#define BP_NR_TOOTH_HZ 1000.0f      /**< Phonic wheel tooth frequency at 100 % NR, Hz. */
#define BP_NR_NO_SIGNAL 0u          /**< Capture register: no signal (open circuit). */
#define BP_NR_OVERFLOW 0x00FFFFFFu  /**< Capture register: period too long (rotor stopped). */

/* =============================================================================================
 * Continuous built-in test (CBIT): test identities, periods, limits and persistence
 * ============================================================================================= */

#define BP_CB_A429_PARITY 0u        /**< ARINC 429 parity error rate per receiver. */
#define BP_CB_A429_SSM 1u           /**< ARINC 429 failure-warning / test SSM rate. */
#define BP_CB_A429_REFRESH 2u       /**< ARINC 429 label refresh (timeout of any catalogue label). */
#define BP_CB_A429_WRAP 3u          /**< ARINC 429 transmitter wrap-around. */
#define BP_CB_CAN_STATE 4u          /**< CAN controller error state (active, passive, bus-off). */
#define BP_CB_CAN_E2E 5u            /**< CAN end-to-end error rate. */
#define BP_CB_CAN_REFRESH 6u        /**< CAN message refresh (timeout of any catalogue message). */
#define BP_CB_CAN_LOAD 7u           /**< CAN bus load. */
#define BP_CB_CAN_WRAP 8u           /**< CAN transmit self-reception wrap-around. */
#define BP_CB_CCDL 9u               /**< CCDL HDLC frame check and framing error rate. */
#define BP_CB_SPI_IMU 10u           /**< IMU SPI checksum failures. */
#define BP_CB_SPI_AIN 11u           /**< Analogue-input SPI CRC failures. */
#define BP_CB_SPI_MAG 12u           /**< Magnetometer SPI CRC failures. */
#define BP_CB_I2C 13u               /**< I2C acknowledge failures and timeouts. */
#define BP_CB_BRD_TEMP 14u          /**< Board temperature (TMP117). */
#define BP_CB_BRD_POWER 15u         /**< Power rail voltage and current (INA226). */
#define BP_CB_NVM_CRC 16u           /**< FRAM page read-back CRC. */
#define BP_CB_N 17u                 /**< Number of CBIT tests. */

#define BP_CB_FAST_US 10000u        /**< Fast test period, us (100 Hz). */
#define BP_CB_MED_US 100000u        /**< Medium test period, us (10 Hz). */
#define BP_CB_SLOW_US 1000000u      /**< Slow test period (statistics window), us (1 Hz). */
#define BP_CB_PERSIST_1 1u          /**< Persistence: one failing run. */
#define BP_CB_PERSIST_2 2u          /**< Persistence: two consecutive failing runs. */
#define BP_CB_PERSIST_3 3u          /**< Persistence: three consecutive failing runs. */
#define BP_CB_PARITY_PPM 10000u     /**< ARINC 429 parity errors above this per million words fail (1 %). */
#define BP_CB_PARITY_MIN 3u         /**< ... and at least this many errors in the window. */
#define BP_CB_SSM_MAX 10u           /**< Failure-warning or test SSM words per window that fail. */
#define BP_CB_E2E_MAX 5u            /**< CAN E2E errors per window that fail. */
#define BP_CB_LOAD_PCT 70u          /**< Measured load of a CAN bus above this fails, %. */
#define BP_CB_CCDL_MAX 5u           /**< CCDL frame errors per partner per window that fail. */
#define BP_CB_SPI_MAX 3u            /**< SPI check failures per window that fail. */
#define BP_CB_I2C_MAX 3u            /**< I2C failures per window that fail. */
#define BP_CB_TEMP_WARN_C 85.0f     /**< Board temperature warning limit, deg C. */
#define BP_CB_TEMP_FAIL_C 105.0f    /**< Board temperature failure limit, deg C. */
#define BP_CB_VOLT_WARN_LO 24.0f    /**< Power rail low warning, V. */
#define BP_CB_VOLT_WARN_HI 30.5f    /**< Power rail high warning, V. */
#define BP_CB_VOLT_FAIL_LO 22.0f    /**< Power rail low failure, V. */
#define BP_CB_VOLT_FAIL_HI 32.0f    /**< Power rail high failure, V. */
#define BP_CB_CUR_WARN_A 2.5f       /**< Lane current warning, A. */
#define BP_CB_CUR_FAIL_A 3.0f       /**< Lane current failure, A. */
#define BP_CB_WRAP_PERIODS 3u       /**< A wrap-around word must return within this many periods. */
#define BP_PPM 1000000u             /**< Parts per million. */
#define BP_CB_DETAIL_SHIFT 16u      /**< CBIT detail: channel or partner in the high half. */
#define BP_CB_LEVEL_PASS 0u         /**< CBIT result: pass. */
#define BP_CB_LEVEL_WARN 1u         /**< CBIT result: warning limit exceeded. */
#define BP_CB_LEVEL_FAIL 2u         /**< CBIT result: failure. */
#define BP_CB_UNREADABLE 0xFFFFu    /**< CBIT detail: the device could not be read. */
#define BP_DETAIL_CH_SHIFT 8u       /**< Fault detail: channel or index in bits 8-15. */
#define BP_DETAIL_SSM_SHIFT 12u     /**< Fault detail: SSM in bits 12-13. */
#define BP_DETAIL_LOW_MASK 0xFFFFu  /**< Fault and CBIT detail: value in bits 0-15 (with the bus index above). */
#define BP_DETAIL_BUS_SHIFT 16u     /**< Fault and CBIT detail: CAN bus index (BP_CAN_A, BP_CAN_B) in bits 16-23. */

/* =============================================================================================
 * HAL bus fault codes: one per detection site. Reported through hal_sitl_bus_fault() with the
 * time, severity, source, file, function, line and a detail word.
 * ============================================================================================= */

#define BP_SEV_INFO 0u              /**< Severity: information (recovered). */
#define BP_SEV_WARNING 1u           /**< Severity: one message lost or rejected; data still valid. */
#define BP_SEV_FAULT 2u             /**< Severity: data invalid (stale, failed or unavailable). */

#define BP_SRC_HAL 0u               /**< Source: HAL interface (call with a NULL output). */
#define BP_SRC_A429 1u              /**< Source: ARINC 429 receiver or transmitter. */
#define BP_SRC_CAN 2u               /**< Source: CAN controller. */
#define BP_SRC_CCDL 3u              /**< Source: CCDL UART. */
#define BP_SRC_SPI 4u               /**< Source: SPI devices. */
#define BP_SRC_I2C 5u               /**< Source: I2C devices. */
#define BP_SRC_DIO 6u               /**< Source: discretes and frequency input. */
#define BP_SRC_CBIT 7u              /**< Source: continuous built-in test. */

#define BP_FLT_NULL_ENG_MON 0x0001u /**< engine_mon_read called with a NULL output. detail: engine. */
#define BP_FLT_NULL_DRIVETRAIN 0x0002u /**< drivetrain_read called with a NULL output. detail: 0. */
#define BP_FLT_NULL_FUEL 0x0003u    /**< fuel_read called with a NULL output. detail: 0. */
#define BP_FLT_NULL_MAG 0x0004u     /**< mag_read called with a NULL output. detail: 0. */
#define BP_FLT_NULL_ROUTE 0x0005u   /**< route_read called with a NULL output. detail: 0. */
#define BP_FLT_A429_PARITY 0x0101u  /**< Word with even parity. detail: channel << 8 | label. */
#define BP_FLT_A429_SDI 0x0102u     /**< Word with the SDI of another installation. detail: channel << 8 | label. */
#define BP_FLT_A429_SSM 0x0103u     /**< SSM failure warning or test (onset). detail: SSM << 12 | channel << 8 | label. */
#define BP_FLT_A429_TIMEOUT 0x0104u /**< Label not refreshed within its timeout (onset). detail: channel << 8 | label. */
#define BP_FLT_A429_BCD 0x0105u     /**< BCD digit above 9. detail: channel << 8 | label. */
#define BP_FLT_A429_LABEL 0x0106u   /**< Label not in the receiver's catalogue. detail: channel << 8 | label. */
#define BP_FLT_A429_OVERRUN 0x0107u /**< Receive FIFO overrun. detail: channel. */
#define BP_FLT_A429_TXFULL 0x0108u  /**< Transmit FIFO full: a word was not sent. detail: label. */
#define BP_FLT_GNSS_TEAR 0x0109u    /**< GNSS fix words not from one burst: fix not used. detail: label. */
#define BP_FLT_CAN_E2E_CRC 0x0201u  /**< Payload CRC wrong (corrupt or masquerade). detail: message index. */
#define BP_FLT_CAN_E2E_REP 0x0202u  /**< Alive counter repeated (stuck sender). detail: message index. */
#define BP_FLT_CAN_E2E_SEQ 0x0203u  /**< Alive counter jumped (messages lost). detail: message index. */
#define BP_FLT_CAN_ID 0x0204u       /**< Identifier not in the receive catalogue. detail: identifier bits 2-17. */
#define BP_FLT_CAN_RCI 0x0205u      /**< Frame with the RCI of another lane. detail: message index. */
#define BP_FLT_CAN_DLC 0x0206u      /**< Frame with an unexpected length. detail: message index << 8 | DLC. */
#define BP_FLT_CAN_TIMEOUT 0x0207u  /**< Message not refreshed within its timeout (onset). detail: message index. */
#define BP_FLT_CAN_BUSOFF 0x0208u   /**< Controller bus-off (onset). detail: bus << 16 | transmit error count. */
#define BP_FLT_CAN_OVERRUN 0x0209u  /**< Receive FIFO overrun. detail: bus << 16 | frames lost. */
#define BP_FLT_CAN_TXFULL 0x020Au   /**< Transmit queue full: a command was not sent. detail: message index. */
#define BP_FLT_CAN_STATUS 0x020Bu   /**< Node reports its data invalid (onset). detail: message index. */
#define BP_FLT_CAN_PASSIVE 0x020Cu  /**< Controller error passive (onset). detail: bus << 16 | TEC << 8 | REC. */
#define BP_FLT_CAN_E2E_LOST 0x020Du /**< Alive counter skipped one value: a message was lost, data accepted. detail: message index. */
#define BP_FLT_CAN_BUSERR 0x020Eu   /**< Error frames on the bus (bus error interrupt). detail: bus << 16 | error frames since the last report. */
#define BP_FLT_CAN_ROUTE 0x020Fu    /**< Route segment out of turn or malformed: route assembly restarted. detail: segment << 8 | expected segment. */
#define BP_FLT_CAN_ROUTE_LEN 0x0210u /**< Route header with more than HAL_ROUTE_MAX waypoints: route not assembled. detail: count. */
#define BP_FLT_CCDL_FCS 0x0301u     /**< Frame check sequence wrong. detail: sending lane. */
#define BP_FLT_CCDL_ABORT 0x0302u   /**< Frame aborted or too long. detail: sending lane. */
#define BP_FLT_CCDL_ADDR 0x0303u    /**< Frame with the address of another lane. detail: sending lane << 8 | address. */
#define BP_FLT_CCDL_FORMAT 0x0304u  /**< Frame too short, wrong control field or channel. detail: sending lane. */
#define BP_FLT_CCDL_RXOVR 0x0305u   /**< Receive FIFO overrun. detail: sending lane. */
#define BP_FLT_CCDL_TXFULL 0x0306u  /**< Transmit FIFO full: a message was not sent. detail: channel. */
#define BP_FLT_CCDL_SHORT 0x0307u   /**< Frame shorter than header and FCS. detail: sending lane. */
#define BP_FLT_IMU_XFER 0x0401u     /**< IMU SPI transfer failed. detail: 0. */
#define BP_FLT_IMU_SUM 0x0402u      /**< IMU burst checksum wrong. detail: checksum received. */
#define BP_FLT_IMU_DIAG 0x0403u     /**< IMU diagnostic flags set (onset). detail: DIAG_STAT. */
#define BP_FLT_IMU_STALE 0x0404u    /**< IMU sample counter stopped (onset). detail: counter. */
#define BP_FLT_AIN_XFER 0x0411u     /**< Analogue-input SPI transfer failed. detail: 0. */
#define BP_FLT_AIN_CRC 0x0412u      /**< Analogue-input frame CRC wrong. detail: CRC received. */
#define BP_FLT_AIN_STATUS 0x0413u   /**< Analogue-input status: data not ready or device error. detail: STATUS. */
#define BP_FLT_AIN_EXC 0x0414u      /**< RVDT excitation monitor out of range (onset). detail: mV. */
#define BP_FLT_MAG_XFER 0x0415u     /**< Magnetometer SPI transfer failed. detail: 0. */
#define BP_FLT_MAG_CRC 0x0416u      /**< Magnetometer frame CRC wrong. detail: CRC received. */
#define BP_FLT_MAG_STATUS 0x0417u   /**< Magnetometer overflow or self-test failure (onset). detail: STATUS. */
#define BP_FLT_I2C_NACK 0x0501u     /**< Transaction not acknowledged after retries. detail: address. */
#define BP_FLT_I2C_RETRY 0x0502u    /**< Transaction retried. detail: address. */
#define BP_FLT_I2C_RANGE 0x0503u    /**< Power monitor reading out of range. detail: raw. */
#define BP_FLT_I2C_AGREE 0x0504u    /**< Power monitor reads disagree. detail: raw difference. */
#define BP_FLT_I2C_ID 0x0505u       /**< Device ID wrong (I/O test). detail: address. */
#define BP_FLT_I2C_TEMP 0x0506u     /**< Temperature reading implausible. detail: raw. */
#define BP_FLT_NVM_RANGE 0x0507u    /**< NVM access outside the FRAM. detail: address. */
#define BP_FLT_DIN_SWITCH 0x0601u   /**< Engine switch with both contacts closed. detail: engine. */
#define BP_FLT_NR_SIGNAL 0x0602u    /**< Rotor speed pickup: no signal (onset). detail: 0. */
#define BP_FLT_CB_A429_PARITY 0x0701u /**< CBIT: ARINC 429 parity error rate. detail: channel << 16 | errors. */
#define BP_FLT_CB_A429_SSM 0x0702u  /**< CBIT: ARINC 429 SSM error rate. detail: channel << 16 | words. */
#define BP_FLT_CB_A429_REFRESH 0x0703u /**< CBIT: ARINC 429 label refresh. detail: channel << 8 | label. */
#define BP_FLT_CB_A429_WRAP 0x0704u /**< CBIT: ARINC 429 wrap-around word missing or different. detail: word received. */
#define BP_FLT_CB_CAN_PASSIVE 0x0705u /**< CBIT: CAN error passive. detail: bus << 16 | TEC << 8 | REC. */
#define BP_FLT_CB_CAN_BUSOFF 0x0706u /**< CBIT: CAN bus-off. detail: bus << 16 | TEC. */
#define BP_FLT_CB_CAN_E2E 0x0707u   /**< CBIT: CAN E2E error rate. detail: bus << 16 | errors. */
#define BP_FLT_CB_CAN_REFRESH 0x0708u /**< CBIT: CAN message refresh. detail: message index. */
#define BP_FLT_CB_CAN_LOAD 0x0709u  /**< CBIT: CAN bus load. detail: bus << 16 | load %. */
#define BP_FLT_CB_CAN_WRAP 0x070Au  /**< CBIT: CAN self-reception missing or different. detail: bus << 16 | frames echoed. */
#define BP_FLT_CB_CCDL 0x070Bu      /**< CBIT: CCDL frame error rate. detail: partner << 16 | errors. */
#define BP_FLT_CB_IMU 0x070Cu       /**< CBIT: IMU SPI failures. detail: failures. */
#define BP_FLT_CB_AIN 0x070Du       /**< CBIT: analogue-input SPI failures. detail: failures. */
#define BP_FLT_CB_MAG 0x070Eu       /**< CBIT: magnetometer SPI failures. detail: failures. */
#define BP_FLT_CB_I2C 0x070Fu       /**< CBIT: I2C failures. detail: failures. */
#define BP_FLT_CB_TEMP_WARN 0x0710u /**< CBIT: board temperature above the warning limit. detail: deg C x 10. */
#define BP_FLT_CB_TEMP_FAIL 0x0711u /**< CBIT: board temperature above the failure limit or unreadable. detail: deg C x 10. */
#define BP_FLT_CB_VOLT_WARN 0x0712u /**< CBIT: power rail outside the warning band. detail: mV. */
#define BP_FLT_CB_VOLT_FAIL 0x0713u /**< CBIT: power rail outside the failure band or unreadable. detail: mV. */
#define BP_FLT_CB_CUR_WARN 0x0714u  /**< CBIT: lane current above the warning limit. detail: mA. */
#define BP_FLT_CB_CUR_FAIL 0x0715u  /**< CBIT: lane current above the failure limit. detail: mA. */
#define BP_FLT_CB_NVM 0x0716u       /**< CBIT: FRAM page read-back CRC differs or unreadable. detail: page. */
#define BP_FLT_GROUP_SHIFT 8u       /**< Fault code: group in the high byte. */
#define BP_FLT_GROUP_MASK 7u        /**< Fault code: groups 1..7. */
#define BP_FLT_INDEX_MASK 0x1Fu     /**< Fault code: index in group 0..31. */
#define BP_FLT_GROUP_SLOTS 32u      /**< Fault counters per group. */
#define BP_FLT_SLOTS 256u           /**< Fault counters (8 groups x 32). */
#define BP_FLT_LOG 64u              /**< Fault records kept (oldest overwritten). */
#define BP_FLT_REPEAT_US 100000u    /**< A repeat of the same code is logged at most this often, us (always counted). */

#endif /* BUS_PARAMS_H */
