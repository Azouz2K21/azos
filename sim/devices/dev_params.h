/**
 * @file dev_params.h
 * @brief Simulator-only parameters of the avionics bus device models (sim/devices): timing of
 *        the transmitters, behaviour of the remote nodes, placeholder values of signals the
 *        aircraft model does not compute yet, fault-injection defaults and bus monitor sizes.
 *        The protocol, catalogue and limits shared with the flight software are in
 *        hal/drivers/bus_params.h. Each value has its unit and meaning.
 */
#ifndef DEV_PARAMS_H
#define DEV_PARAMS_H

/* ---- Units and conversions ------------------------------------------------------------------- */

#define DP_US_PER_S 1.0e6               /**< Microseconds per second. */
#define DP_US_PER_S_U 1000000u          /**< Microseconds per second (integer). */
#define DP_US_PER_MS 1000u              /**< Microseconds per millisecond. */
#define DP_MS_PER_S 1000.0              /**< Milliseconds per second. */
#define DP_PI 3.14159265358979323846    /**< Pi. */
#define DP_R2D (180.0 / DP_PI)          /**< Degrees per radian. */
#define DP_M_TO_FT 3.28083989501        /**< Feet per metre. */
#define DP_MPS_TO_KT 1.94384449244      /**< Knots per metre per second. */
#define DP_MPS_TO_FPM 196.850393701     /**< Feet per minute per metre per second. */
#define DP_PA_TO_HPA 0.01               /**< Hectopascal per pascal. */
#define DP_K_TO_C 273.15                /**< Kelvin at 0 deg C. */
#define DP_G 9.80665                    /**< Standard gravity, m/s^2. */
#define DP_PCT 100.0                    /**< Percent per unit. */
#define DP_S_PER_H 3600.0               /**< Seconds per hour. */
#define DP_MIN_PER_H 60.0               /**< Minutes per hour. */
#define DP_TENTHS 10.0                  /**< Tenths per unit. */
#define DP_DEC 10u                      /**< Decimal base (BCD digits). */
#define DP_HOURS_PER_DAY 24.0           /**< Hours per day. */
#define DP_W_PER_KW 1000.0              /**< Watts per kilowatt. */
#define DP_HALF 0.5                     /**< One half (rounding, dynamic pressure, kinetic energy). */
#define DP_BYTE_RANGE 256.0             /**< Values of a byte (random bytes). */
#define DP_WORD_RANGE 4294967296.0      /**< Values of a 32-bit word (random words). */
#define DP_HALF_TURN_DEG 180.0          /**< Half a turn, deg. */
#define DP_FULL_TURN_DEG 360.0          /**< A full turn, deg. */
#define DP_LCG_MUL 1664525u             /**< Random generator: linear congruential multiplier. */
#define DP_LCG_ADD 1013904223u          /**< Random generator: increment. */
#define DP_RAND_SHIFT 8u                /**< Random generator: low bits discarded. */
#define DP_RAND_SCALE 16777216.0        /**< Random generator: 2^24, maps the kept bits to [0, 1). */
#define DP_RNG_SEED 0x2468ACEu          /**< Random generator seed of the fault models. */

/* ---- Atmosphere (placeholder raw air data) ---------------------------------------------------- */

#define DP_ISA_P0_PA 101325.0           /**< ISA sea-level pressure, Pa. */
#define DP_ISA_T0_K 288.15              /**< ISA sea-level temperature, K. */
#define DP_ISA_RHO0 1.225               /**< ISA sea-level density, kg/m^3. */
#define DP_CP_AIR 1005.0                /**< Specific heat of air at constant pressure, J/(kg K). */
#define DP_TAT_RECOVERY 1.0             /**< Total air temperature probe recovery factor. */

/* ---- ARINC 429 transmitters ------------------------------------------------------------------- */

#define DP_A429_QUEUE 32u               /**< Words in flight per transmitter (queue to the receiver). */
#define DP_GNSS_MIN_US 90000u           /**< GNSS: a new fix is sent at most this often, us. */
#define DP_A429_BABBLE_GAP 0u           /**< Babbling transmitter: bit times between words (none). */
#define DP_A429_BABBLE_LABEL 0377u      /**< Babbling transmitter: label of the garbage words (octal). */

/* ---- CAN bus ---------------------------------------------------------------------------------- */

#define DP_CAN_PENDING 48u              /**< Frames waiting for the bus per lane (all nodes). */
#define DP_CAN_DELIVER 64u              /**< Frames completed and waiting for the lane's next tick. */
#define DP_CAN_ERRFRAME_BITS 23u        /**< Error frame: 6 flag, up to 6 echo, 8 delimiter, 3 intermission. */
#define DP_CAN_TEC_ERR 8u               /**< Transmit error counter increment per error. */
#define DP_CAN_REC_ERR 1u               /**< Receive error counter increment per error. */
#define DP_CAN_CNT_MAX 255u             /**< Largest receive error count kept. */
#define DP_CAN_RECOVER_US 1408u         /**< Bus-off recovery: 128 x 11 recessive bits at 1 Mbit/s, us. */
#define DP_CAN_BABBLE_DOC 0x3FFFu       /**< Babbling node: data object code of its frames (not in the catalogue). */
#define DP_CAN_BABBLE_P 0.5             /**< Babbling node: default chance to start a frame at each arbitration. */
#define DP_NODE_PHASE_US 125u           /**< Remote nodes: transmit phase step between instances, us. */

/* MCE (smart actuator channel of a lane) */
#define DP_MCE_I_IDLE_A 0.4             /**< Motor current at rest, A. */
#define DP_MCE_I_PER_ERR_A 12.0         /**< Motor current per unit of position error, A. */
#define DP_MCE_I_MAX_A 8.0              /**< Motor current limit, A. */
#define DP_MCE_TEMP_C 42.0              /**< Electronics temperature at rest, deg C. */
#define DP_MCE_TEMP_PER_A 1.5           /**< Temperature rise per amp of motor current, deg C. */
#define DP_FF_PCT_PER_UNIT 500.0        /**< Force-fight level per unit of drive difference to the other engaged channels, %. */
#define DP_FF_PCT_MAX 100.0             /**< Force-fight level limit, %. */

/* EIU, DMU, FQU placeholders (until the engine and drive-train models give these values) */
#define DP_OIL_TEMP_BASE_C 60.0         /**< Engine oil temperature at zero torque (running), deg C. */
#define DP_OIL_TEMP_PER_PCT 0.3         /**< Engine oil temperature rise per % torque, deg C. */
#define DP_ENG_VIB_BASE_IPS 0.05        /**< Engine vibration at zero N1, in/s. */
#define DP_ENG_VIB_PER_PCT 0.002        /**< Engine vibration per % N1, in/s. */
#define DP_SFC_KG_PER_KWH 0.35          /**< Specific fuel consumption, kg/kWh. */
#define DP_FF_IDLE_KG_H 30.0            /**< Fuel flow of a lit engine at zero power, kg/h. */
#define DP_FUEL_P_BAR 3.2               /**< Fuel pressure with the valve open, bar. */
#define DP_MGB_OIL_P_BAR 4.5            /**< Main gearbox oil pressure at 100 % NR, bar. */
#define DP_MGB_OIL_T_C 75.0             /**< Main gearbox oil temperature, deg C. */
#define DP_TGB_OIL_T_C 65.0             /**< Tail gearbox oil temperature, deg C. */
#define DP_TGB_OIL_P_BAR 1.8            /**< Tail gearbox oil pressure at 100 % NR, bar. */
#define DP_GB_VIB_PER_PCT 0.0015        /**< Gearbox vibration per % NR, in/s. */
#define DP_FUEL_TANK_KG 300.0           /**< Fuel per tank at start, kg. */
#define DP_FUEL_LOW_KG 40.0             /**< Low-fuel switch per tank, kg. */
#define DP_FUEL_TEMP_C 15.0             /**< Fuel temperature, deg C. */

/* ---- Lane board, SPI and I2C devices ---------------------------------------------------------- */

#define DP_IMU_TEMP_C 35.0              /**< IMU temperature, deg C. */
#define DP_BOARD_TEMP_C 45.0            /**< Lane board temperature, deg C. */
#define DP_LANE_CURRENT_A 1.2           /**< Lane supply current, A. */
#define DP_EXC_V 0.9                    /**< RVDT excitation monitor, nominal, V. */
#define DP_MAG_N_NT 18000.0             /**< Earth field at the field site, north, nT. */
#define DP_MAG_E_NT 300.0               /**< Earth field, east, nT. */
#define DP_MAG_D_NT 45000.0             /**< Earth field, down, nT. */
#define DP_MAG_TEMP_C 30.0              /**< Magnetometer temperature, deg C. */
#define DP_INA226_DIE_ID 0x2260u        /**< INA226 die ID register value. */
#define DP_INA226_DIE 0xFFu             /**< INA226 die ID register address. */
#define DP_FRAM_PAGE_DEFAULT 7u         /**< Page corrupted by "bus board <lane> fram" without a page. */
#define DP_FRAM_FLIP 0x5Au              /**< XOR applied to the corrupted FRAM byte. */

/* ---- CCDL link -------------------------------------------------------------------------------- */

#define DP_CCDL_BYTES_STEP 625u         /**< Bytes a 10 Mbit/s 8N1 link carries in one 625 us tick. */
#define DP_CCDL_BYTE_NS 1000u           /**< Time of one byte on the link (10 bits at 10 Mbit/s), ns. */
#define DP_NS_PER_US 1000u              /**< Nanoseconds per microsecond. */
#define DP_CCDL_BABBLE_P 0.05           /**< Babbling lane: chance that each byte of its frames is garbled. */

/* ---- Fault injection defaults ----------------------------------------------------------------- */

#define DP_BER_DEFAULT 1.0e-3           /**< Bit error rate when none is given. */
#define DP_DROP_DEFAULT 0.5             /**< Fraction of frames lost when none is given. */
#define DP_NACK_DEFAULT 1.0             /**< Fraction of I2C transactions not acknowledged when none is given. */
#define DP_TEMP_FAULT_C 110.0           /**< Board temperature when none is given, deg C. */
#define DP_VOLT_FAULT_V 20.0            /**< Rail voltage when none is given, V. */
#define DP_CURRENT_FAULT_A 3.5          /**< Lane current when none is given, A. */
#define DP_BYTE_BITS 8u                 /**< Bits per byte. */
#define DP_A429_BITS 32u                /**< Bits per ARINC 429 word. */
#define DP_UART_BITS 10u                /**< Bits per UART character (8N1). */

/* ---- Bus monitor ------------------------------------------------------------------------------ */

#define DP_MON_LOG 4096u                /**< Frames kept in the monitor log (all lanes). */
#define DP_MON_IDS 512u                 /**< Distinct (lane, bus, identifier) entries of the latest-frame table. */
#define DP_MON_SEND 250u                /**< Most log frames sent per monitor message. */
#define DP_MON_DATA 8u                  /**< Bytes of a frame kept by the monitor. */
#define DP_LEN_MAX 255u                 /**< Largest frame length the monitor records (longer: 255). */
#define DP_MON_WINDOW_US 1000000u       /**< Bus load and rate window, us. */
#define DP_MON_FAULTS 24u               /**< HAL fault records sent per monitor message. */
#define DP_JSON_CAP 262144u             /**< Monitor message buffer, bytes. */
#define DP_HASH_MUL 2654435761u         /**< Multiplicative hash of the latest-frame table (Knuth). */

#endif /* DEV_PARAMS_H */
