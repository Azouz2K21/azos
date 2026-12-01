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

#include "bus_params.h"
#include "azos/azos_types.h"

/* ---- Units and conversions ------------------------------------------------------------------- */

/**
 * Microseconds per second, us/s.
 *
 * Source: definition: 1 s = 10^6 us.
 */
#define DP_US_PER_S 1.0e6

/**
 * Microseconds per second, us/s.
 *
 * integer. Source: definition: 1 s = 10^6 us.
 */
#define DP_US_PER_S_U 1000000u

/**
 * Microseconds per millisecond, us/ms.
 *
 * Source: definition: 1 ms = 1000 us.
 */
#define DP_US_PER_MS 1000u

/**
 * Milliseconds per second.
 *
 * Implementation setting of the bus models. Source: assumed. Status: assumed.
 */
#define DP_MS_PER_S 1000.0

/**
 * Pi.
 *
 * Source: definition: pi.
 */
#define DP_PI 3.14159265358979323846

/**
 * Degrees per radian, deg/rad.
 *
 * Source: definition: 180 / pi degrees per radian.
 */
#define DP_R2D (180.0 / DP_PI)

/**
 * Feet per metre, ft/m.
 *
 * Source: definition: international foot, 0.3048 m (1959 agreement).
 */
#define DP_M_TO_FT 3.28083989501

/**
 * Knots per metre per second, kt/(m/s).
 *
 * Source: definition: international nautical mile, 1852 m: 3600 / 1852 kt per m/s.
 */
#define DP_MPS_TO_KT 1.94384449244

/**
 * Feet per minute per metre per second, (ft/min)/(m/s).
 *
 * Source: definition: 60 / 0.3048 ft/min per m/s.
 */
#define DP_MPS_TO_FPM 196.850393701

/**
 * Hectopascal per pascal, hPa/Pa.
 *
 * Source: definition: 1 hPa = 100 Pa.
 */
#define DP_PA_TO_HPA 0.01

/**
 * Standard gravity, m/s^2.
 *
 * Source: standard: 3rd CGPM (1901), standard acceleration of gravity gn. Status: imported.
 */
#define DP_G 9.80665

/**
 * Percent per unit, %.
 *
 * Source: definition. Status: imported.
 */
#define DP_PCT 100.0

/**
 * Seconds per hour, s/h.
 *
 * Source: definition: 3600 s per hour.
 */
#define DP_S_PER_H 3600.0

/**
 * Bit/s per kbit/s.
 *
 * Source: definition. Status: imported.
 */
#define DP_BPS_PER_KBPS 1000u

/**
 * Minutes per hour, min/h.
 *
 * Source: definition: 60 min per hour.
 */
#define DP_MIN_PER_H 60.0

/**
 * Tenths per unit.
 *
 * Source: definition: 10 tenths per unit.
 */
#define DP_TENTHS 10.0

/**
 * Decimal base.
 *
 * BCD digits. Source: definition. Status: imported.
 */
#define DP_DEC 10u

/**
 * Hours per day, h/day.
 *
 * Source: definition: 24 h per day.
 */
#define DP_HOURS_PER_DAY 24.0

/**
 * One half.
 *
 * rounding, dynamic pressure, kinetic energy. Source: definition: one half.
 */
#define DP_HALF 0.5

/**
 * Values of a byte.
 *
 * random bytes. Source: definition: 2^8. Status: imported.
 */
#define DP_BYTE_RANGE 256.0

/**
 * Values of a 32-bit word.
 *
 * random words. Source: definition: 2^32. Status: imported.
 */
#define DP_WORD_RANGE 4294967296.0

/**
 * Half a turn, deg.
 *
 * Source: definition. Status: imported.
 */
#define DP_HALF_TURN_DEG 180.0

/**
 * A full turn, deg.
 *
 * Source: definition. Status: imported.
 */
#define DP_FULL_TURN_DEG 360.0

/**
 * Random generator: linear congruential multiplier.
 *
 * Source: analysis: Press et al., Numerical Recipes in C, 2nd ed. (1992), section 7.1, quick and
 * dirty generator. Status: imported.
 */
#define DP_LCG_MUL 1664525u

/**
 * Random generator: increment.
 *
 * Source: analysis: Press et al., Numerical Recipes in C, 2nd ed. (1992), section 7.1, quick and
 * dirty generator. Status: imported.
 */
#define DP_LCG_ADD 1013904223u

/**
 * Random generator: low bits discarded, bit.
 *
 * Implementation setting of the bus models. Source: assumed. Status: assumed.
 */
#define DP_RAND_SHIFT 8u

/**
 * Random generator: 2^24, maps the kept bits to [0, 1).
 *
 * Source: definition: 2^24, the bits left after DP_RAND_SHIFT. Status: imported.
 */
#define DP_RAND_SCALE 16777216.0

/**
 * Random generator seed of the fault models.
 *
 * Implementation setting of the bus models. Source: assumed. Status: assumed.
 */
#define DP_RNG_SEED 0x2468ACEu

/* ---- Atmosphere (placeholder raw air data) --------------------------------------------------- */

/* ---- ARINC 429 transmitters ------------------------------------------------------------------ */

/**
 * Words in flight per transmitter.
 *
 * queue to the receiver. Source: assumed. Status: assumed.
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

/**
 * Digit of the tens of hours in the UTC word.
 *
 * Valid range 0 .. 0. Source: icd: docs/icd/avionics-buses.md label 125 (UTC hh mm.m, BCD, 5
 * digits). Status: imported.
 */
#define DP_UTC_H10 0u

/**
 * Digit of the hours in the UTC word.
 *
 * Valid range 1 .. 1. Source: icd: docs/icd/avionics-buses.md label 125 (UTC hh mm.m, BCD, 5
 * digits). Status: imported.
 */
#define DP_UTC_H1 1u

/**
 * Digit of the tens of minutes in the UTC word.
 *
 * Valid range 2 .. 2. Source: icd: docs/icd/avionics-buses.md label 125 (UTC hh mm.m, BCD, 5
 * digits). Status: imported.
 */
#define DP_UTC_M10 2u

/**
 * Digit of the minutes in the UTC word.
 *
 * Valid range 3 .. 3. Source: icd: docs/icd/avionics-buses.md label 125 (UTC hh mm.m, BCD, 5
 * digits). Status: imported.
 */
#define DP_UTC_M1 3u

/**
 * Digit of the tenths of a minute in the UTC word.
 *
 * Valid range 4 .. 4. Source: icd: docs/icd/avionics-buses.md label 125 (UTC hh mm.m, BCD, 5
 * digits). Status: imported.
 */
#define DP_UTC_TENTHS 4u

/* ---- CAN bus --------------------------------------------------------------------------------- */

/**
 * Frames waiting for the bus per lane, count.
 *
 * all nodes. Source: assumed. Status: assumed.
 */
#define DP_CAN_PENDING 48u

/**
 * Frames completed and waiting for the lane's next tick, count.
 *
 * Implementation setting of the bus models. Source: assumed. Status: assumed.
 */
#define DP_CAN_DELIVER 64u

/**
 * Error frame: 6 flag, up to 6 echo, 8 delimiter, 3 intermission, bits.
 *
 * Source: standard: ISO 11898-1 (CAN data link layer): error flag, echoed error flags, error
 * delimiter and intermission. Status: imported.
 */
#define DP_CAN_ERRFRAME_BITS 23u

/**
 * Transmit error counter increment per error.
 *
 * Source: standard: ISO 11898-1 (CAN data link layer), fault confinement: transmit error counter +
 * 8 per error. Status: imported.
 */
#define DP_CAN_TEC_ERR 8u

/**
 * Receive error counter increment per error.
 *
 * Source: standard: ISO 11898-1 (CAN data link layer), fault confinement: receive error counter + 1
 * per error. Status: imported.
 */
#define DP_CAN_REC_ERR 1u

/**
 * Largest receive error count kept, count.
 *
 * Implementation setting of the bus models. Source: assumed. Status: assumed.
 */
#define DP_CAN_CNT_MAX 255u

/**
 * Bus-off recovery: 128 x 11 recessive bit times, bits.
 *
 * Source: standard: ISO 11898-1 (CAN data link layer), bus-off recovery: 128 occurrences of 11
 * recessive bits. Status: imported.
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
 * Implementation setting of the bus models. Source: assumed. Status: assumed.
 */
#define DP_CAN_BABBLE_P 0.5

/**
 * Remote nodes: transmit phase step between instances, us.
 *
 * Implementation setting of the bus models. Source: assumed. Status: assumed.
 */
#define DP_NODE_PHASE_US 125u

/* ---- Lane board, SPI and I2C devices --------------------------------------------------------- */

/**
 * Lane board temperature, deg C.
 *
 * Nominal reading of a lane board device in the model; no hardware data. Source: assumed. Status:
 * assumed.
 */
#define DP_BOARD_TEMP_C 45.0

/**
 * Lane supply current, A.
 *
 * Nominal reading of a lane board device in the model; no hardware data. Source: assumed. Status:
 * assumed.
 */
#define DP_LANE_CURRENT_A 1.2

/**
 * RVDT excitation monitor, nominal, V.
 *
 * Nominal reading of a lane board device in the model; no hardware data. Source: assumed. Status:
 * assumed.
 */
#define DP_EXC_V 0.9

/**
 * Magnetometer temperature, deg C.
 *
 * Nominal reading of a lane board device in the model; no hardware data. Source: assumed. Status:
 * assumed.
 */
#define DP_MAG_TEMP_C 30.0

/**
 * INA226 die ID register value.
 *
 * Source: datasheet: TI INA226 (SBOS547), Die ID register reset value 2260h. Status: imported.
 */
#define DP_INA226_DIE_ID 0x2260u

/**
 * INA226 die ID register address.
 *
 * Source: datasheet: TI INA226 (SBOS547), Die ID register address FFh. Status: imported.
 */
#define DP_INA226_DIE 0xFFu

/**
 * Page corrupted by "bus board <lane> fram" without a page.
 *
 * Nominal reading of a lane board device in the model; no hardware data. Source: assumed. Status:
 * assumed.
 */
#define DP_FRAM_PAGE_DEFAULT 7u

/**
 * XOR applied to the corrupted FRAM byte.
 *
 * Nominal reading of a lane board device in the model; no hardware data. Source: assumed. Status:
 * assumed.
 */
#define DP_FRAM_FLIP 0x5Au

/**
 * Offset in its page of the byte the FRAM fault corrupts: the middle of the page, bytes.
 *
 * Valid range 0 .. 65535 bytes. Source: design. Status: imported.
 */
#define DP_FRAM_FLIP_AT (BP_FRAM_PAGE / 2u)

/**
 * Position of the x axis in the gyroscope and accelerometer triples of the IMU burst (also the
 * burst word after BP_ADIS_W_GYRO).
 *
 * Valid range 0 .. 0. Source: datasheet: Analog Devices ADIS16470, burst read (gyroscope then
 * accelerometer, X, Y, Z). Status: imported.
 */
#define DP_ADIS_X 0u

/**
 * Position of the y axis in the IMU burst triples.
 *
 * Valid range 1 .. 1. Source: datasheet: Analog Devices ADIS16470, burst read (gyroscope then
 * accelerometer, X, Y, Z). Status: imported.
 */
#define DP_ADIS_Y 1u

/**
 * Position of the z axis in the IMU burst triples.
 *
 * Valid range 2 .. 2. Source: datasheet: Analog Devices ADIS16470, burst read (gyroscope then
 * accelerometer, X, Y, Z). Status: imported.
 */
#define DP_ADIS_Z 2u

/* ---- CCDL link ------------------------------------------------------------------------------- */

/**
 * Bytes a 10 Mbit/s 8N1 link carries in one 625 us tick, bytes.
 *
 * Source: analysis: 10 Mbit/s / 10 bits per character x 625 us. Status: imported.
 */
#define DP_CCDL_BYTES_STEP 625u

/**
 * Time of one byte on the link (10 bits at 10 Mbit/s), ns, ns.
 *
 * Source: analysis: 10 bits per character at 10 Mbit/s. Status: imported.
 */
#define DP_CCDL_BYTE_NS 1000u

/**
 * Nanoseconds per microsecond, ns/us.
 *
 * Source: definition: 1 us = 1000 ns.
 */
#define DP_NS_PER_US 1000u

/**
 * Babbling lane: chance that each byte of its frames is garbled.
 *
 * Implementation setting of the bus models. Source: assumed. Status: assumed.
 */
#define DP_CCDL_BABBLE_P 0.05

/* ---- Fault injection defaults ---------------------------------------------------------------- */

/**
 * Bit error rate when none is given.
 *
 * Default size of an injected bus or device failure: a test setting. Source: assumed. Status:
 * assumed.
 */
#define DP_BER_DEFAULT 1.0e-3

/**
 * Fraction of frames lost when none is given.
 *
 * Default size of an injected bus or device failure: a test setting. Source: assumed. Status:
 * assumed.
 */
#define DP_DROP_DEFAULT 0.5

/**
 * Fraction of I2C transactions not acknowledged when none is given.
 *
 * Default size of an injected bus or device failure: a test setting. Source: assumed. Status:
 * assumed.
 */
#define DP_NACK_DEFAULT 1.0

/**
 * Board temperature when none is given, deg C.
 *
 * Default size of an injected bus or device failure: a test setting. Source: assumed. Status:
 * assumed.
 */
#define DP_TEMP_FAULT_C 110.0

/**
 * Rail voltage when none is given, V.
 *
 * Default size of an injected bus or device failure: a test setting. Source: assumed. Status:
 * assumed.
 */
#define DP_VOLT_FAULT_V 20.0

/**
 * Lane current when none is given, A.
 *
 * Default size of an injected bus or device failure: a test setting. Source: assumed. Status:
 * assumed.
 */
#define DP_CURRENT_FAULT_A 3.5

/**
 * Bits per byte, bits.
 *
 * Source: definition. Status: imported.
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
 * Source: definition: start bit, 8 data bits, stop bit (8N1). Status: imported.
 */
#define DP_UART_BITS 10u

/* ---- Bus monitor ----------------------------------------------------------------------------- */

/**
 * Frames kept in the monitor log, count.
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
 * Bytes of a frame kept by the monitor, bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_MON_DATA 8u

/**
 * Largest frame length the monitor records, bytes.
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
 * HAL fault records sent per monitor message, count.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_MON_FAULTS 24u

/**
 * Characters of a name or information text of the message table, chars.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_MON_TEXT 48u

/**
 * Size of the identifier column text of a monitored frame (octal label, CAN identifier, CCDL
 * channel, I2C address and register), bytes.
 *
 * Valid range 12 .. 256 bytes. Source: design. Status: imported.
 */
#define DP_MON_ID_TEXT 24u

/**
 * Characters of one byte in the data column: a space and two hex digits, chars.
 *
 * Valid range 3 .. 3 chars. Source: definition. Status: imported.
 */
#define DP_MON_HEX_CHARS 3u

/**
 * Size of the data column text of a monitored frame, bytes.
 *
 * DP_MON_DATA bytes of DP_MON_HEX_CHARS characters each, with room to spare. Valid range 25 .. 256
 * bytes. Source: design. Status: imported.
 */
#define DP_MON_HEX_TEXT 40u

/**
 * Size of the decoded column text of a monitored frame, bytes.
 *
 * Valid range 64 .. 1024 bytes. Source: design. Status: imported.
 */
#define DP_MON_DEC_TEXT 200u

/**
 * Size of the injected fault text of a bus in the monitor message (fault name and value), bytes.
 *
 * Valid range 16 .. 256 bytes. Source: design. Status: imported.
 */
#define DP_MON_FAULT_TEXT 48u

/**
 * Monitor message buffer, bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define DP_JSON_CAP 262144u

/**
 * Multiplicative hash of the latest-frame table.
 *
 * Knuth. Source: analysis: Knuth, The Art of Computer Programming, vol. 3, section 6.4
 * (multiplicative hashing, about 2^32 / golden ratio). Status: imported.
 */
#define DP_HASH_MUL 2654435761u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT((DP_UTC_H10) <= 0u, prm_DP_UTC_H10);
AZOS_STATIC_ASSERT(((DP_UTC_H1) >= 1u) && ((DP_UTC_H1) <= 1u), prm_DP_UTC_H1);
AZOS_STATIC_ASSERT(((DP_UTC_M10) >= 2u) && ((DP_UTC_M10) <= 2u), prm_DP_UTC_M10);
AZOS_STATIC_ASSERT(((DP_UTC_M1) >= 3u) && ((DP_UTC_M1) <= 3u), prm_DP_UTC_M1);
AZOS_STATIC_ASSERT(((DP_UTC_TENTHS) >= 4u) && ((DP_UTC_TENTHS) <= 4u), prm_DP_UTC_TENTHS);
AZOS_STATIC_ASSERT((DP_FRAM_FLIP_AT) <= 65535u, prm_DP_FRAM_FLIP_AT);
AZOS_STATIC_ASSERT((DP_ADIS_X) <= 0u, prm_DP_ADIS_X);
AZOS_STATIC_ASSERT(((DP_ADIS_Y) >= 1u) && ((DP_ADIS_Y) <= 1u), prm_DP_ADIS_Y);
AZOS_STATIC_ASSERT(((DP_ADIS_Z) >= 2u) && ((DP_ADIS_Z) <= 2u), prm_DP_ADIS_Z);
AZOS_STATIC_ASSERT(((DP_MON_ID_TEXT) >= 12u) && ((DP_MON_ID_TEXT) <= 256u), prm_DP_MON_ID_TEXT);
AZOS_STATIC_ASSERT(((DP_MON_HEX_CHARS) >= 3u) && ((DP_MON_HEX_CHARS) <= 3u), prm_DP_MON_HEX_CHARS);
AZOS_STATIC_ASSERT(((DP_MON_HEX_TEXT) >= 25u) && ((DP_MON_HEX_TEXT) <= 256u), prm_DP_MON_HEX_TEXT);
AZOS_STATIC_ASSERT(((DP_MON_DEC_TEXT) >= 64u) && ((DP_MON_DEC_TEXT) <= 1024u), prm_DP_MON_DEC_TEXT);
AZOS_STATIC_ASSERT(((DP_MON_FAULT_TEXT) >= 16u) && ((DP_MON_FAULT_TEXT) <= 256u), prm_DP_MON_FAULT_TEXT);

#endif /* DEV_PARAMS_H */
