/* GENERATED from params/sim_dev.ini by tools/gen_params.py - do not edit. */
/**
 * @file dev_params.h
 * @brief Simulator-only parameters of the avionics bus device models (sim/devices): timing of the
 *        transmitters, behaviour of the remote nodes, placeholder values of signals the aircraft
 *        model does not compute yet, fault-injection defaults and bus monitor sizes. The protocol,
 *        catalogue and limits shared with the flight software are in hal/drivers/bus_params.h. Each
 *        value has its unit and meaning.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_dev.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef DEV_PARAMS_H
#define DEV_PARAMS_H

/* ---- Units and conversions ------------------------------------------------------------------- */

/**
 * Microseconds per second.
 *
 * Source: definition. Status: assumed.
 */
#define DP_US_PER_S 1.0e6

/**
 * Microseconds per second.
 *
 * integer. Source: definition. Status: assumed.
 */
#define DP_US_PER_S_U 1000000u

/**
 * Microseconds per millisecond.
 *
 * Source: definition. Status: assumed.
 */
#define DP_US_PER_MS 1000u

/**
 * Milliseconds per second.
 *
 * Source: definition. Status: assumed.
 */
#define DP_MS_PER_S 1000.0

/**
 * Pi.
 *
 * Source: definition. Status: assumed.
 */
#define DP_PI 3.14159265358979323846

/**
 * Degrees per radian.
 *
 * Source: definition. Status: assumed.
 */
#define DP_R2D (180.0 / DP_PI)

/**
 * Feet per metre.
 *
 * Source: definition. Status: assumed.
 */
#define DP_M_TO_FT 3.28083989501

/**
 * Knots per metre per second.
 *
 * Source: definition. Status: assumed.
 */
#define DP_MPS_TO_KT 1.94384449244

/**
 * Feet per minute per metre per second.
 *
 * Source: definition. Status: assumed.
 */
#define DP_MPS_TO_FPM 196.850393701

/**
 * Hectopascal per pascal.
 *
 * Source: definition. Status: assumed.
 */
#define DP_PA_TO_HPA 0.01

/**
 * Standard gravity, m/s^2.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_G 9.80665

/**
 * Percent per unit, %.
 *
 * Source: definition. Status: imported.
 */
#define DP_PCT 100.0

/**
 * Seconds per hour.
 *
 * Source: definition. Status: assumed.
 */
#define DP_S_PER_H 3600.0

/**
 * Bit/s per kbit/s.
 *
 * Source: definition. Status: imported.
 */
#define DP_BPS_PER_KBPS 1000u

/**
 * Minutes per hour.
 *
 * Source: definition. Status: assumed.
 */
#define DP_MIN_PER_H 60.0

/**
 * Tenths per unit.
 *
 * Source: definition. Status: assumed.
 */
#define DP_TENTHS 10.0

/**
 * Decimal base.
 *
 * BCD digits. Source: assumed. Status: assumed.
 */
#define DP_DEC 10u

/**
 * Hours per day.
 *
 * Source: definition. Status: assumed.
 */
#define DP_HOURS_PER_DAY 24.0

/**
 * One half.
 *
 * rounding, dynamic pressure, kinetic energy. Source: definition. Status: assumed.
 */
#define DP_HALF 0.5

/**
 * Values of a byte.
 *
 * random bytes. Source: assumed. Status: assumed.
 */
#define DP_BYTE_RANGE 256.0

/**
 * Values of a 32-bit word.
 *
 * random words. Source: assumed. Status: assumed.
 */
#define DP_WORD_RANGE 4294967296.0

/**
 * Half a turn, deg.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_HALF_TURN_DEG 180.0

/**
 * A full turn, deg.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_FULL_TURN_DEG 360.0

/**
 * Random generator: linear congruential multiplier.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_LCG_MUL 1664525u

/**
 * Random generator: increment.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_LCG_ADD 1013904223u

/**
 * Random generator: low bits discarded, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_RAND_SHIFT 8u

/**
 * Random generator: 2^24, maps the kept bits to [0, 1).
 *
 * Source: assumed. Status: assumed.
 */
#define DP_RAND_SCALE 16777216.0

/**
 * Random generator seed of the fault models.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_RNG_SEED 0x2468ACEu

/* ---- Atmosphere (placeholder raw air data) --------------------------------------------------- */

/* ---- ARINC 429 transmitters ------------------------------------------------------------------ */

/**
 * Words in flight per transmitter.
 *
 * queue to the receiver. Source: standard: ARINC 429 transmitters. Status: assumed.
 */
#define DP_A429_QUEUE 32u

/**
 * GNSS: a new fix is sent at most this often, us.
 *
 * Source: standard: ARINC 429 transmitters. Status: imported.
 */
#define DP_GNSS_MIN_US 90000u

/**
 * Babbling transmitter: bit times between words.
 *
 * none. Source: standard: ARINC 429 transmitters. Status: imported.
 */
#define DP_A429_BABBLE_GAP 0u

/**
 * Babbling transmitter: label of the garbage words.
 *
 * octal. Source: standard: ARINC 429 transmitters. Status: imported.
 */
#define DP_A429_BABBLE_LABEL 0377u

/* ---- CAN bus --------------------------------------------------------------------------------- */

/**
 * Frames waiting for the bus per lane.
 *
 * all nodes. Source: assumed. Status: assumed.
 */
#define DP_CAN_PENDING 48u

/**
 * Frames completed and waiting for the lane's next tick.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_CAN_DELIVER 64u

/**
 * Error frame: 6 flag, up to 6 echo, 8 delimiter, 3 intermission, bits.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_CAN_ERRFRAME_BITS 23u

/**
 * Transmit error counter increment per error.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_CAN_TEC_ERR 8u

/**
 * Receive error counter increment per error.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_CAN_REC_ERR 1u

/**
 * Largest receive error count kept.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_CAN_CNT_MAX 255u

/**
 * Bus-off recovery: 128 x 11 recessive bit times, bits.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_CAN_RECOVER_BITS 1408u

/**
 * Babbling node: data object code of its frames.
 *
 * not in the catalogue. Source: assumed. Status: assumed.
 */
#define DP_CAN_BABBLE_DOC 0x3FFFu

/**
 * Babbling node: default chance to start a frame at each arbitration.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_CAN_BABBLE_P 0.5

/**
 * Remote nodes: transmit phase step between instances, us.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_NODE_PHASE_US 125u

/* ---- Lane board, SPI and I2C devices --------------------------------------------------------- */

/**
 * Lane board temperature, deg C.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_BOARD_TEMP_C 45.0

/**
 * Lane supply current, A.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_LANE_CURRENT_A 1.2

/**
 * RVDT excitation monitor, nominal, V.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_EXC_V 0.9

/**
 * Magnetometer temperature, deg C.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_MAG_TEMP_C 30.0

/**
 * INA226 die ID register value.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_INA226_DIE_ID 0x2260u

/**
 * INA226 die ID register address.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_INA226_DIE 0xFFu

/**
 * Page corrupted by "bus board <lane> fram" without a page.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_FRAM_PAGE_DEFAULT 7u

/**
 * XOR applied to the corrupted FRAM byte.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_FRAM_FLIP 0x5Au

/* ---- CCDL link ------------------------------------------------------------------------------- */

/**
 * Bytes a 10 Mbit/s 8N1 link carries in one 625 us tick.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_CCDL_BYTES_STEP 625u

/**
 * Time of one byte on the link (10 bits at 10 Mbit/s), ns.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_CCDL_BYTE_NS 1000u

/**
 * Nanoseconds per microsecond.
 *
 * Source: definition. Status: assumed.
 */
#define DP_NS_PER_US 1000u

/**
 * Babbling lane: chance that each byte of its frames is garbled.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_CCDL_BABBLE_P 0.05

/* ---- Fault injection defaults ---------------------------------------------------------------- */

/**
 * Bit error rate when none is given.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_BER_DEFAULT 1.0e-3

/**
 * Fraction of frames lost when none is given.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_DROP_DEFAULT 0.5

/**
 * Fraction of I2C transactions not acknowledged when none is given.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_NACK_DEFAULT 1.0

/**
 * Board temperature when none is given, deg C.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_TEMP_FAULT_C 110.0

/**
 * Rail voltage when none is given, V.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_VOLT_FAULT_V 20.0

/**
 * Lane current when none is given, A.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_CURRENT_FAULT_A 3.5

/**
 * Bits per byte, bits.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_BYTE_BITS 8u

/**
 * Bits per ARINC 429 word, bits.
 *
 * Source: standard: Bits per ARINC 429 word. Status: imported.
 */
#define DP_A429_BITS 32u

/**
 * Bits per UART character (8N1), bits.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_UART_BITS 10u

/* ---- Bus monitor ----------------------------------------------------------------------------- */

/**
 * Frames kept in the monitor log.
 *
 * all lanes. Source: assumed. Status: assumed.
 */
#define DP_MON_LOG 4096u

/**
 * Distinct (lane, bus, identifier) entries of the latest-frame table.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_MON_IDS 512u

/**
 * Most log frames sent per monitor message, count.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_MON_SEND 250u

/**
 * Bytes of a frame kept by the monitor.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_MON_DATA 8u

/**
 * Largest frame length the monitor records.
 *
 * longer: 255. Source: assumed. Status: assumed.
 */
#define DP_LEN_MAX 255u

/**
 * Bus load and rate window, us.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_MON_WINDOW_US 1000000u

/**
 * HAL fault records sent per monitor message.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_MON_FAULTS 24u

/**
 * Characters of a name or information text of the message table.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_MON_TEXT 48u

/**
 * Monitor message buffer, bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_JSON_CAP 262144u

/**
 * Multiplicative hash of the latest-frame table.
 *
 * Knuth. Source: assumed. Status: assumed.
 */
#define DP_HASH_MUL 2654435761u

#endif /* DEV_PARAMS_H */
