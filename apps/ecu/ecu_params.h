/* GENERATED from params/ecu.ini by tools/gen_params.py - do not edit. */
/**
 * @file ecu_params.h
 * @brief Parameters of the engine control units (apps/ecu): frame, number formats, the engine bus
 *        and the links, discretes, self-test, sensor and switch checks, supervision, channel health
 *        and the engine control law.
 *
 * The engine control law is the one of partition P1 of the lanes, moved: each ECU_x has the
 * value of FCS_ENG_x (params/fcs_engine.ini), with every time converted from 6.25 ms frames to
 * 5 ms frames through ECU_FRAMES. Design: docs/design/engine-control-units.md; interfaces:
 * docs/icd/engine-bus.md.
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/ecu.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-ECU-PRM-001 ecu_params.h shall define each parameter of params/ecu.ini with the value
 *      and type written there, and the compilation shall stop when an integer parameter is outside
 *      its min .. max range.
 * @trace HLR-ECU-001
 */
#ifndef ECU_PARAMS_H
#define ECU_PARAMS_H

#include "azos/azos_types.h"

/* ---- Frame ----------------------------------------------------------------------------------- */

/**
 * Frame of an engine control unit channel (200 Hz), us.
 *
 * eight 625 us ticks of the simulator, as the backup unit and the monitors; not the 6.25 ms of the
 * lanes, so that the two never share a timing error. Valid range 1000 .. 20000 us. Source: design:
 * docs/design/engine-control-units.md section 3.
 */
#define ECU_FRAME_US 5000u

/**
 * ECU_FRAME_US in milliseconds, for the fault records, ms.
 *
 * unit conversion. Valid range 1 .. 20 ms. Source: design: docs/design/engine-control-units.md.
 */
#define ECU_FRAME_MS 5u

/**
 * ECU_FRAME_US in seconds, s.
 *
 * unit conversion. Valid range 0.001 .. 0.02 s. Source: design:
 * docs/design/engine-control-units.md.
 */
#define ECU_DT 0.005f

/**
 * Frames per second, frames.
 *
 * 1 s / ECU_FRAME_US. Valid range 50 .. 1000 frames. Source: design:
 * docs/design/engine-control-units.md.
 */
#define ECU_FRAMES_PER_S 200u

/**
 * Frames in a time given in milliseconds, to the nearest frame, frames.
 *
 * half a frame added to round to the nearest. Source: definition.
 */
#define ECU_FRAMES(ms) ((((azos_u32)(ms)) + (ECU_FRAME_MS / 2u)) / ECU_FRAME_MS)

/* ---- Sizes and number formats ---------------------------------------------------------------- */

/**
 * Lanes that supervise the unit: one engine bus each, count.
 *
 * three flight control lanes. Valid range 3 .. 3 count. Source: icd: docs/icd/engine-bus.md section
 * 1.
 */
#define ECU_LANES 3u

/**
 * Channels of a unit, count.
 *
 * dual-channel unit. Valid range 2 .. 2 count. Source: design: docs/design/engine-control-units.md
 * section 2.
 */
#define ECU_CHANNELS 2u

/**
 * Payload of an engine bus message, bytes.
 *
 * CAN data length of every message of the engine bus. Valid range 8 .. 8 bytes. Source: icd:
 * docs/icd/engine-bus.md section 1.2.
 */
#define ECU_CAN_BYTES 8u

/**
 * Length of a cross-channel frame, bytes.
 *
 * the layout of the ICD. Valid range 24 .. 24 bytes. Source: icd: docs/icd/engine-bus.md section 2.
 */
#define ECU_XCH_BYTES 24u

/**
 * Length of a cross-engine frame, bytes.
 *
 * the layout of the ICD. Valid range 12 .. 12 bytes. Source: icd: docs/icd/engine-bus.md section 3.
 */
#define ECU_XENG_BYTES 12u

/**
 * Fault records kept by a channel (a ring), records.
 *
 * more than the fault codes of the unit. Valid range 4 .. 256 records. Source: design:
 * docs/design/engine-control-units.md.
 */
#define ECU_LOG_N 32u

/**
 * Fault codes below this value can be recorded, count.
 *
 * one bit each in a 32-bit word. Valid range 20 .. 32 count. Source: design:
 * docs/design/engine-control-units.md.
 */
#define ECU_FAULT_CODES 32u

/**
 * Multiplier of an index in a fault detail (index x 16 + cause).
 *
 * a nibble for the cause. Valid range 16 .. 16. Source: definition.
 */
#define ECU_DETAIL_SHIFT 16u

/**
 * Added before truncation to round to the nearest count.
 *
 * rounding. Valid range 0.5 .. 0.5. Source: definition.
 */
#define ECU_ROUND 0.5f

/**
 * Weight of each of two values in their mean.
 *
 * mean of two. Valid range 0.5 .. 0.5. Source: definition.
 */
#define ECU_HALF 0.5f

/**
 * A flag is taken when 2 x (lanes that set it) >= lanes heard.
 *
 * at least half. Valid range 2 .. 2. Source: definition.
 */
#define ECU_MAJORITY 2u

/**
 * Largest unsigned 16-bit code, count.
 *
 * 16-bit field. Valid range 65535 .. 65535 count. Source: definition.
 */
#define ECU_U16_MAX 65535u

/**
 * Largest two's complement 16-bit code, count.
 *
 * 16-bit field. Valid range 32767 .. 32767 count. Source: definition.
 */
#define ECU_S16_MAX 32767

/**
 * Unsigned reading not usable, in a link frame.
 *
 * a code no reading uses. Valid range 0xFFFF .. 0xFFFF. Source: icd: docs/icd/engine-bus.md section
 * 2.
 */
#define ECU_U16_NONE 0xFFFFu

/**
 * Signed reading not usable, in a link frame.
 *
 * a code no reading uses (TOT and torque stay far below). Valid range 0x7FFF .. 0x7FFF. Source:
 * icd: docs/icd/engine-bus.md section 2.
 */
#define ECU_S16_NONE 0x7FFFu

/**
 * LSB of a fraction (collective, fuel demand) in a 16-bit field, 1.
 *
 * full range on 16 bits. Valid range 0 .. 1 1. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_SCALE_FRAC (1.0f / 65535.0f)

/**
 * LSB of a percentage in a 16-bit field, %.
 *
 * as the lanes' engine data. Valid range 0.001 .. 0.1 %. Source: icd: docs/icd/engine-bus.md
 * section 1.2.
 */
#define ECU_SCALE_PCT 0.01f

/**
 * LSB of a temperature in a 16-bit field, deg C.
 *
 * as the lanes' engine data. Valid range 0.01 .. 1 deg C. Source: icd: docs/icd/engine-bus.md
 * section 2.
 */
#define ECU_SCALE_TEMP 0.1f

/**
 * LSB of the governor integrator in a cross-channel frame, 1.
 *
 * its full range on a signed 16-bit field. Valid range 0 .. 1 1. Source: icd:
 * docs/icd/engine-bus.md section 2.
 */
#define ECU_SCALE_GOV (ECU_GOV_INT_MAX / 32767.0f)

/**
 * Bits per byte, bits.
 *
 * definition. Valid range 8 .. 8 bits. Source: definition.
 */
#define ECU_BYTE_BITS 8u

/**
 * Mask of one byte.
 *
 * definition. Valid range 0xFF .. 0xFF. Source: definition.
 */
#define ECU_BYTE_MASK 0xFFu

/**
 * Bits per nibble, bits.
 *
 * definition. Valid range 4 .. 4 bits. Source: definition.
 */
#define ECU_NIBBLE_BITS 4u

/**
 * Mask of one nibble.
 *
 * definition. Valid range 0x0F .. 0x0F. Source: definition.
 */
#define ECU_NIBBLE_MASK 0x0Fu

/* ---- Engine bus (CAN-E) and end-to-end protection -------------------------------------------- */

/**
 * CRC-8 polynomial (SAE J1850).
 *
 * the lanes' CAN end-to-end protection. Valid range 0x1D .. 0x1D. Source: icd:
 * docs/icd/avionics-buses.md section 3.
 */
#define ECU_CRC_POLY 0x1Du

/**
 * CRC-8 start value.
 *
 * as the lanes. Valid range 0xFF .. 0xFF. Source: icd: docs/icd/avionics-buses.md section 3.
 */
#define ECU_CRC_INIT 0xFFu

/**
 * Final XOR of the end-to-end CRC.
 *
 * SAE J1850. Valid range 0xFF .. 0xFF. Source: icd: docs/icd/avionics-buses.md section 3.
 */
#define ECU_CRC_XOROUT 0xFFu

/**
 * Top bit of a CRC-8 register.
 *
 * definition. Valid range 0x80 .. 0x80. Source: definition.
 */
#define ECU_CRC_TOP 0x80u

/**
 * Byte of the CRC in a payload.
 *
 * ARINC 825 end-to-end layout of the project. Valid range 0 .. 0. Source: icd:
 * docs/icd/engine-bus.md section 1.
 */
#define ECU_E2E_CRC_BYTE 0u

/**
 * Byte of the alive counter and the flags.
 *
 * as the lanes. Valid range 1 .. 1. Source: icd: docs/icd/engine-bus.md section 1.
 */
#define ECU_E2E_CTR_BYTE 1u

/**
 * First byte of field 0.
 *
 * as the lanes. Valid range 2 .. 2. Source: icd: docs/icd/engine-bus.md section 1.
 */
#define ECU_E2E_DATA_BYTE 2u

/**
 * Bytes of the data ID in the CRC, bytes.
 *
 * as the lanes. Valid range 2 .. 2 bytes. Source: icd: docs/icd/engine-bus.md section 1.
 */
#define ECU_E2E_ID_BYTES 2u

/**
 * Largest alive counter (15 never sent), count.
 *
 * as the lanes. Valid range 14 .. 14 count. Source: icd: docs/icd/engine-bus.md section 1.
 */
#define ECU_E2E_COUNTER_MAX 14u

/**
 * Modulus of the alive counter, count.
 *
 * 0..14. Valid range 15 .. 15 count. Source: icd: docs/icd/engine-bus.md section 1.
 */
#define ECU_E2E_COUNTER_MOD 15u

/**
 * Largest counter step accepted (one message lost), count.
 *
 * as the lanes. Valid range 2 .. 2 count. Source: icd: docs/icd/engine-bus.md section 1.3.
 */
#define ECU_E2E_MAX_DELTA 2u

/**
 * Flags in the counter byte.
 *
 * as the lanes. Valid range 0xF0 .. 0xF0. Source: icd: docs/icd/engine-bus.md section 1.
 */
#define ECU_E2E_FLAGS_MASK 0xF0u

/**
 * Shift of the lane in the data ID, bits.
 *
 * as the lanes. Valid range 14 .. 14 bits. Source: icd: docs/icd/engine-bus.md section 1.1.
 */
#define ECU_E2E_ID_RCI_SHIFT 14u

/**
 * Shift of the data object code in the identifier, bits.
 *
 * ARINC 825 identifier of the project. Valid range 2 .. 2 bits. Source: icd: docs/icd/engine-bus.md
 * section 1.1.
 */
#define ECU_A825_DOC_SHIFT 2u

/**
 * Identifier base of the flight control computers (FID 27).
 *
 * as the lanes' other buses. Valid range 0x08DA0000 .. 0x08DA0000. Source: icd:
 * docs/icd/engine-bus.md section 1.1.
 */
#define ECU_FCC_BASE 0x08DA0000u

/**
 * Identifier base of the engine control units (FID 76).
 *
 * ATA 76, engine controls. Valid range 0x0A620000 .. 0x0A620000. Source: icd:
 * docs/icd/engine-bus.md section 1.1.
 */
#define ECU_ECU_BASE 0x0A620000u

/**
 * Data object code of the supervision of engine 1 (+1 for engine 2).
 *
 * catalogue. Valid range 0x500 .. 0x500. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_DOC_SUP 0x500u

/**
 * Data object code of status 1 (+ 2 x engine + channel).
 *
 * catalogue. Valid range 0x580 .. 0x580. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_DOC_STS1 0x580u

/**
 * Data object code of status 2 (+ 2 x engine + channel).
 *
 * catalogue. Valid range 0x590 .. 0x590. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_DOC_STS2 0x590u

/**
 * Supervision flag: valid.
 *
 * catalogue. Valid range 0x10 .. 0x10. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_SUP_F_VALID 0x10u

/**
 * Supervision flag: on ground.
 *
 * catalogue. Valid range 0x20 .. 0x20. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_SUP_F_GROUND 0x20u

/**
 * Supervision flag: idle request.
 *
 * catalogue. Valid range 0x40 .. 0x40. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_SUP_F_IDLE 0x40u

/**
 * Supervision flag: start inhibit.
 *
 * catalogue. Valid range 0x80 .. 0x80. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_SUP_F_INHIBIT 0x80u

/**
 * OEI training bits of the selection word.
 *
 * catalogue. Valid range 0x3 .. 0x3. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_SEL_TRAIN_MASK 0x3u

/**
 * Status flag: valid.
 *
 * catalogue. Valid range 0x10 .. 0x10. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_STS_F_VALID 0x10u

/**
 * Status 1 flag: in control.
 *
 * catalogue. Valid range 0x20 .. 0x20. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_STS_F_CONTROL 0x20u

/**
 * Status 1 flag: healthy.
 *
 * catalogue. Valid range 0x40 .. 0x40. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_STS_F_HEALTHY 0x40u

/**
 * Status 1 flag: AUTONOMOUS.
 *
 * catalogue. Valid range 0x80 .. 0x80. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_STS_F_AUTO 0x80u

/**
 * Status 2 flag: a topping limit acts.
 *
 * catalogue. Valid range 0x20 .. 0x20. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_STS_F_LIMIT 0x20u

/**
 * Status 2 flag: the reversion test has passed since power-up.
 *
 * catalogue. Valid range 0x40 .. 0x40. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_STS_F_REV_PASS 0x40u

/**
 * Status 2 flag: the reversion test failed.
 *
 * catalogue. Valid range 0x80 .. 0x80. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_STS_F_REV_FAIL 0x80u

/**
 * State word: shift of the abort reason, bits.
 *
 * catalogue. Valid range 4 .. 4 bits. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_SW_ABORT_SHIFT 4u

/**
 * State word: shift of the relight count, bits.
 *
 * catalogue. Valid range 8 .. 8 bits. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_SW_RELIGHT_SHIFT 8u

/**
 * State word: OEI ratings in use.
 *
 * catalogue. Valid range 0x1000 .. 0x1000. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_SW_OEI 0x1000u

/**
 * State word: failure latched.
 *
 * catalogue. Valid range 0x2000 .. 0x2000. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_SW_FAILED 0x2000u

/**
 * State word: overspeed trip latched.
 *
 * catalogue. Valid range 0x4000 .. 0x4000. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_SW_OSP 0x4000u

/**
 * State word: start inhibited.
 *
 * catalogue. Valid range 0x8000 .. 0x8000. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_SW_INHIBIT 0x8000u

/**
 * Information word: shift of the debounced switch, bits.
 *
 * catalogue. Valid range 4 .. 4 bits. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_INFO_SW_SHIFT 4u

/**
 * Information word: ground as used.
 *
 * catalogue. Valid range 0x40 .. 0x40. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_INFO_GROUND 0x40u

/**
 * Information word: shift of the OEI training in use, bits.
 *
 * catalogue. Valid range 8 .. 8 bits. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_INFO_TRAIN_SHIFT 8u

/**
 * Information word: cross-channel link fresh.
 *
 * catalogue. Valid range 0x400 .. 0x400. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_INFO_XCH 0x400u

/**
 * Information word: cross-engine link fresh.
 *
 * catalogue. Valid range 0x800 .. 0x800. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_INFO_XENG 0x800u

/**
 * Information word: caution discrete set.
 *
 * catalogue. Valid range 0x1000 .. 0x1000. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_INFO_CAUTION 0x1000u

/**
 * Information word: the transfer valve of the fuel metering unit reports the reversion.
 *
 * catalogue. Valid range 0x2000 .. 0x2000. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_INFO_REV 0x2000u

/**
 * Information word: the reversion test runs (this channel has removed its coil current, or waits
 * for the transfer valve to come back).
 *
 * catalogue. Valid range 0x4000 .. 0x4000. Source: icd: docs/icd/engine-bus.md section 1.2.
 */
#define ECU_INFO_TEST 0x4000u

/**
 * Fault word bit: own N1 not usable.
 *
 * catalogue. Valid range 0x1 .. 0x1. Source: icd: docs/icd/engine-bus.md section 1.4.
 */
#define ECU_FW_N1 0x1u

/**
 * Fault word bit: own N2 not usable.
 *
 * catalogue. Valid range 0x2 .. 0x2. Source: icd: docs/icd/engine-bus.md section 1.4.
 */
#define ECU_FW_N2 0x2u

/**
 * Fault word bit: own TOT not usable.
 *
 * catalogue. Valid range 0x4 .. 0x4. Source: icd: docs/icd/engine-bus.md section 1.4.
 */
#define ECU_FW_TOT 0x4u

/**
 * Fault word bit: own torque not usable.
 *
 * catalogue. Valid range 0x8 .. 0x8. Source: icd: docs/icd/engine-bus.md section 1.4.
 */
#define ECU_FW_TQ 0x8u

/**
 * Fault word bit: own lever not usable.
 *
 * catalogue. Valid range 0x10 .. 0x10. Source: icd: docs/icd/engine-bus.md section 1.4.
 */
#define ECU_FW_LEVER 0x10u

/**
 * Fault word bit: both switch contacts closed.
 *
 * catalogue. Valid range 0x20 .. 0x20. Source: icd: docs/icd/engine-bus.md section 1.4.
 */
#define ECU_FW_SW 0x20u

/**
 * Fault word bit: cross-channel link lost.
 *
 * catalogue. Valid range 0x40 .. 0x40. Source: icd: docs/icd/engine-bus.md section 1.4.
 */
#define ECU_FW_XCH 0x40u

/**
 * Fault word bit: cross-engine link lost.
 *
 * catalogue. Valid range 0x80 .. 0x80. Source: icd: docs/icd/engine-bus.md section 1.4.
 */
#define ECU_FW_XENG 0x80u

/**
 * Fault word bit: no lane heard.
 *
 * catalogue. Valid range 0x100 .. 0x100. Source: icd: docs/icd/engine-bus.md section 1.4.
 */
#define ECU_FW_LANES 0x100u

/**
 * Fault word bit: coil drive fault.
 *
 * catalogue. Valid range 0x200 .. 0x200. Source: icd: docs/icd/engine-bus.md section 1.4.
 */
#define ECU_FW_DRIVE 0x200u

/**
 * Fault word bit: self-test failed.
 *
 * catalogue. Valid range 0x400 .. 0x400. Source: icd: docs/icd/engine-bus.md section 1.4.
 */
#define ECU_FW_BIT 0x400u

/**
 * Fault word bit: partner not healthy.
 *
 * catalogue. Valid range 0x800 .. 0x800. Source: icd: docs/icd/engine-bus.md section 1.4.
 */
#define ECU_FW_PARTNER 0x800u

/**
 * Frames between two status 1 messages (10 ms), frames.
 *
 * the interval of the catalogue. Valid range 1 .. 20 frames. Source: icd: docs/icd/engine-bus.md
 * section 1.2.
 */
#define ECU_STS1_FRAMES 2u

/**
 * Frames between two status 2 messages (20 ms), frames.
 *
 * the interval of the catalogue. Valid range 1 .. 40 frames. Source: icd: docs/icd/engine-bus.md
 * section 1.2.
 */
#define ECU_STS2_FRAMES 4u

/**
 * Torque margin reported when the engine does not deliver power, %.
 *
 * as the lanes' P1 (FCS_ENG_TQ_MARGIN_NONE). Valid range 100 .. 100 %. Source: icd:
 * docs/icd/engine-bus.md section 1.2.
 */
#define ECU_TQ_MARGIN_NONE 100.0f

/* ---- Cross-channel and cross-engine links ---------------------------------------------------- */

/**
 * Sync byte of a cross-channel frame.
 *
 * alternating bits. Valid range 0xC5 .. 0xC5. Source: icd: docs/icd/engine-bus.md section 2.
 */
#define ECU_SYNC_XCH 0xC5u

/**
 * Sync byte of a cross-engine frame.
 *
 * differs from every other sync byte of the units. Valid range 0x3A .. 0x3A. Source: icd:
 * docs/icd/engine-bus.md section 3.
 */
#define ECU_SYNC_XENG 0x3Au

/**
 * Cross-channel flag: in control.
 *
 * layout. Valid range 0x01 .. 0x01. Source: icd: docs/icd/engine-bus.md section 2.
 */
#define ECU_XCH_F_CONTROL 0x01u

/**
 * Cross-channel flag: healthy.
 *
 * layout. Valid range 0x02 .. 0x02. Source: icd: docs/icd/engine-bus.md section 2.
 */
#define ECU_XCH_F_HEALTHY 0x02u

/**
 * Cross-channel flag: AUTONOMOUS.
 *
 * layout. Valid range 0x04 .. 0x04. Source: icd: docs/icd/engine-bus.md section 2.
 */
#define ECU_XCH_F_AUTO 0x04u

/**
 * Cross-channel flag: governor on.
 *
 * layout. Valid range 0x08 .. 0x08. Source: icd: docs/icd/engine-bus.md section 2.
 */
#define ECU_XCH_F_GOV 0x08u

/**
 * Cross-channel flag: OEI.
 *
 * layout. Valid range 0x10 .. 0x10. Source: icd: docs/icd/engine-bus.md section 2.
 */
#define ECU_XCH_F_OEI 0x10u

/**
 * Cross-channel flag: failure latched.
 *
 * layout. Valid range 0x20 .. 0x20. Source: icd: docs/icd/engine-bus.md section 2.
 */
#define ECU_XCH_F_FAILED 0x20u

/**
 * Cross-channel frame, reversion byte: the test has passed since power-up.
 *
 * layout. Valid range 0x01 .. 0x01. Source: icd: docs/icd/engine-bus.md section 2.
 */
#define ECU_XCH_REV_PASS 0x01u

/**
 * Cross-channel frame, reversion byte: the test failed.
 *
 * layout. Valid range 0x02 .. 0x02. Source: icd: docs/icd/engine-bus.md section 2.
 */
#define ECU_XCH_REV_FAIL 0x02u

/**
 * Cross-channel frame, reversion byte: the test runs.
 *
 * layout. Valid range 0x04 .. 0x04. Source: icd: docs/icd/engine-bus.md section 2.
 */
#define ECU_XCH_REV_RUN 0x04u

/**
 * Cross-channel frame, reversion byte: the test of this start has not been done.
 *
 * layout. Valid range 0x08 .. 0x08. Source: icd: docs/icd/engine-bus.md section 2.
 */
#define ECU_XCH_REV_DUE 0x08u

/**
 * Cross-channel frame, reversion byte: position of the count of starts in a row taken to FLY
 * without a passed test (4 bits, saturating), bits.
 *
 * layout. Valid range 4 .. 4 bits. Source: icd: docs/icd/engine-bus.md section 2.
 */
#define ECU_XCH_REV_SKIP_SHIFT 4u

/**
 * Cross-engine flag: in control.
 *
 * layout. Valid range 0x01 .. 0x01. Source: icd: docs/icd/engine-bus.md section 3.
 */
#define ECU_XENG_F_CONTROL 0x01u

/**
 * Cross-engine flag: delivering power.
 *
 * layout. Valid range 0x02 .. 0x02. Source: icd: docs/icd/engine-bus.md section 3.
 */
#define ECU_XENG_F_DELIVER 0x02u

/**
 * Cross-engine flag: N1 and torque usable.
 *
 * layout. Valid range 0x04 .. 0x04. Source: icd: docs/icd/engine-bus.md section 3.
 */
#define ECU_XENG_F_DATA 0x04u

/**
 * The partner's frame is lost after this long without a new one (20 ms), frames.
 *
 * four frames: one missed frame is not a loss. Valid range 2 .. 40 frames. Source: icd:
 * docs/icd/engine-bus.md section 2.
 */
#define ECU_XCH_STALE_FRAMES 4u

/**
 * The other unit's frame is lost after this long without a new one (20 ms), frames.
 *
 * as the cross-channel link. Valid range 2 .. 40 frames. Source: icd: docs/icd/engine-bus.md
 * section 3.
 */
#define ECU_XENG_STALE_FRAMES 4u

/* ---- Discretes ------------------------------------------------------------------------------- */

/**
 * Discrete input: engine switch IDLE contact closed.
 *
 * pin assignment. Valid range 0x01 .. 0x01. Source: icd: docs/icd/engine-bus.md section 4.
 */
#define ECU_DIN_SW_IDLE 0x01u

/**
 * Discrete input: engine switch FLY contact closed.
 *
 * pin assignment. Valid range 0x02 .. 0x02. Source: icd: docs/icd/engine-bus.md section 4.
 */
#define ECU_DIN_SW_FLY 0x02u

/**
 * Discrete input: weight on wheels.
 *
 * pin assignment. Valid range 0x04 .. 0x04. Source: icd: docs/icd/engine-bus.md section 4.
 */
#define ECU_DIN_WOW 0x04u

/**
 * Discrete input: the selection logic has this channel in control.
 *
 * pin assignment. Valid range 0x08 .. 0x08. Source: icd: docs/icd/engine-bus.md section 4.
 */
#define ECU_DIN_SELECTED 0x08u

/**
 * Discrete input: the partner's HEALTHY discrete.
 *
 * pin assignment. Valid range 0x10 .. 0x10. Source: icd: docs/icd/engine-bus.md section 4.
 */
#define ECU_DIN_PARTNER_OK 0x10u

/**
 * Discrete input: pin programming: engine 2.
 *
 * pin assignment. Valid range 0x20 .. 0x20. Source: icd: docs/icd/engine-bus.md section 4.
 */
#define ECU_DIN_ENG2 0x20u

/**
 * Discrete input: pin programming: channel B.
 *
 * pin assignment. Valid range 0x40 .. 0x40. Source: icd: docs/icd/engine-bus.md section 4.
 */
#define ECU_DIN_CHB 0x40u

/**
 * Discrete input: fuel metering unit transfer valve on its reversion governor.
 *
 * pin assignment. Valid range 0x80 .. 0x80. Source: icd: docs/icd/engine-bus.md section 4.
 */
#define ECU_DIN_REV 0x80u

/**
 * Discrete output: energise the own coil of the torque motor.
 *
 * pin assignment. Valid range 0x01 .. 0x01. Source: icd: docs/icd/engine-bus.md section 4.
 */
#define ECU_DOUT_DRIVE 0x01u

/**
 * Discrete output: HEALTHY.
 *
 * pin assignment. Valid range 0x02 .. 0x02. Source: icd: docs/icd/engine-bus.md section 4.
 */
#define ECU_DOUT_HEALTHY 0x02u

/**
 * Discrete output: open the shut-off valve.
 *
 * pin assignment. Valid range 0x04 .. 0x04. Source: icd: docs/icd/engine-bus.md section 4.
 */
#define ECU_DOUT_VALVE 0x04u

/**
 * Discrete output: starter.
 *
 * pin assignment. Valid range 0x08 .. 0x08. Source: icd: docs/icd/engine-bus.md section 4.
 */
#define ECU_DOUT_STARTER 0x08u

/**
 * Discrete output: igniters.
 *
 * pin assignment. Valid range 0x10 .. 0x10. Source: icd: docs/icd/engine-bus.md section 4.
 */
#define ECU_DOUT_IGN 0x10u

/**
 * Discrete output: caution discrete to the engine annunciator.
 *
 * pin assignment. Valid range 0x20 .. 0x20. Source: icd: docs/icd/engine-bus.md section 4.
 */
#define ECU_DOUT_CAUTION 0x20u

/**
 * Discrete output: reversion test running, to the engine annunciator (holds the master caution
 * input of the ENG n FUEL REV lamp off, on the ground, for a bounded time).
 *
 * pin assignment. Valid range 0x40 .. 0x40. Source: icd: docs/icd/engine-bus.md section 4.
 */
#define ECU_DOUT_TEST 0x40u

/* ---- Self-test ------------------------------------------------------------------------------- */

/**
 * Length of the power-up self-test (100 ms), frames.
 *
 * long enough for every sensor to give ECU_SENS_OK_FRAMES good readings before the channel may
 * control. Valid range 1 .. 200 frames. Source: design: docs/design/engine-control-units.md section
 * 3.
 */
#define ECU_PBIT_FRAMES ECU_FRAMES(100u)

/**
 * Known-answer test: the payload of the ICD's verified end-to-end vector.
 *
 * the CRC path the unit uses for every frame. Source: icd: docs/icd/avionics-buses.md section 3.
 */
#define ECU_KAT_PAYLOAD { 0x00, 0x50, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06 }

/**
 * Known-answer test: its data ID.
 *
 * verified vector. Valid range 0x1234 .. 0x1234. Source: icd: docs/icd/avionics-buses.md section 3.
 */
#define ECU_KAT_DID 0x1234u

/**
 * Known-answer test: its CRC.
 *
 * verified vector. Valid range 0x96 .. 0x96. Source: icd: docs/icd/avionics-buses.md section 3.
 */
#define ECU_KAT_CRC 0x96u

/**
 * Known-answer test: three values for the median.
 *
 * an order the median must sort. Valid range 1 .. 3. Source: definition.
 */
#define ECU_KAT_F { 1.0f, 3.0f, 2.0f }

/**
 * Index of the last value of ECU_KAT_F.
 *
 * three values. Valid range 2 .. 2. Source: definition.
 */
#define ECU_KAT_F_LAST 2u

/**
 * Known-answer test: the median of ECU_KAT_F.
 *
 * definition. Valid range 2 .. 2. Source: definition.
 */
#define ECU_KAT_F_MED 2.0f

/* ---- Sensors --------------------------------------------------------------------------------- */

/**
 * Lowest valid reading of the N1 sensor, %.
 *
 * beyond what the engine or lever can give: a reading outside is a sensor failure. Valid range
 * -10.0 .. 0 %. Source: icd: docs/icd/engine-bus.md section 4.
 */
#define ECU_N1_MIN (-5.0f)

/**
 * Highest valid reading of the N1 sensor, %.
 *
 * beyond what the engine or lever can give. Valid range 65.0 .. 260.0 %. Source: icd:
 * docs/icd/engine-bus.md section 4.
 */
#define ECU_N1_MAX 130.0f

/**
 * Lowest valid reading of the N2 sensor, %.
 *
 * beyond what the engine or lever can give: a reading outside is a sensor failure. Valid range
 * -10.0 .. 0 %. Source: icd: docs/icd/engine-bus.md section 4.
 */
#define ECU_N2_MIN (-5.0f)

/**
 * Highest valid reading of the N2 sensor, %.
 *
 * beyond what the engine or lever can give. Valid range 80.0 .. 320.0 %. Source: icd:
 * docs/icd/engine-bus.md section 4.
 */
#define ECU_N2_MAX 160.0f

/**
 * Lowest valid reading of the TOT sensor, deg C.
 *
 * beyond what the engine or lever can give: a reading outside is a sensor failure. Valid range
 * -120.0 .. 0 deg C. Source: icd: docs/icd/engine-bus.md section 4.
 */
#define ECU_TOT_MIN (-60.0f)

/**
 * Highest valid reading of the TOT sensor, deg C.
 *
 * beyond what the engine or lever can give. Valid range 600.0 .. 2400.0 deg C. Source: icd:
 * docs/icd/engine-bus.md section 4.
 */
#define ECU_TOT_MAX 1200.0f

/**
 * Lowest valid reading of the torque sensor, %.
 *
 * beyond what the engine or lever can give: a reading outside is a sensor failure. Valid range
 * -20.0 .. 0 %. Source: icd: docs/icd/engine-bus.md section 4.
 */
#define ECU_TQ_MIN (-10.0f)

/**
 * Highest valid reading of the torque sensor, %.
 *
 * beyond what the engine or lever can give. Valid range 100.0 .. 400.0 %. Source: icd:
 * docs/icd/engine-bus.md section 4.
 */
#define ECU_TQ_MAX 200.0f

/**
 * Lowest valid reading of the collective lever sensor, 1.
 *
 * beyond what the engine or lever can give: a reading outside is a sensor failure. Valid range -0.1
 * .. 0 1. Source: icd: docs/icd/engine-bus.md section 4.
 */
#define ECU_LEVER_MIN (-0.05f)

/**
 * Highest valid reading of the collective lever sensor, 1.
 *
 * beyond what the engine or lever can give. Valid range 0.525 .. 2.1 1. Source: icd:
 * docs/icd/engine-bus.md section 4.
 */
#define ECU_LEVER_MAX 1.05f

/**
 * A sensor without a new conversion for this long is not usable (20 ms), frames.
 *
 * four frames: one late conversion is not a failure. Valid range 2 .. 40 frames. Source: design:
 * docs/design/engine-control-units.md section 7.2.
 */
#define ECU_SENS_STALE_FRAMES ECU_FRAMES(20u)

/**
 * Good readings in a row before a sensor is usable again (100 ms), frames.
 *
 * a sensor that comes and goes is not used. Valid range 1 .. 400 frames. Source: design:
 * docs/design/engine-control-units.md section 7.2.
 */
#define ECU_SENS_OK_FRAMES ECU_FRAMES(100u)

/* ---- Engine switch and weight on wheels ------------------------------------------------------ */

/**
 * A new engine switch position is taken after it has been read this long (100 ms), frames.
 *
 * the debounce of the lanes (VOT_ENG_SW_DEBOUNCE, #98): longer than the transit of a
 * break-before-make switch and its bounce. Valid range 1 .. 100 frames. Source: design:
 * docs/design/engine-control-units.md section 7.1.
 */
#define ECU_SW_FRAMES ECU_FRAMES(100u)

/**
 * Both contacts closed for this long is recorded (100 ms), frames.
 *
 * as the lanes' HAL (BP_DIN_BOTH_READS): a quick make-before-break transit is not logged. Valid
 * range 1 .. 100 frames. Source: design: docs/design/engine-control-units.md section 7.1.
 */
#define ECU_SW_BOTH_FRAMES ECU_FRAMES(100u)

/**
 * A new weight-on-wheels state is taken after it has been read this long, both ways (50 ms),
 * frames.
 *
 * as the lanes (VOT_WOW_DEBOUNCE): a touchdown bounce does not toggle the ground logic. Valid range
 * 1 .. 100 frames. Source: design: docs/design/engine-control-units.md section 4.
 */
#define ECU_WOW_FRAMES ECU_FRAMES(50u)

/* ---- Supervision by the lanes ---------------------------------------------------------------- */

/**
 * A lane's supervision is fresh for this long after its last accepted frame (20 ms), frames.
 *
 * three intervals of 6.25 ms, as the lanes' CAN receivers. Valid range 2 .. 40 frames. Source: icd:
 * docs/icd/engine-bus.md section 1.3.
 */
#define ECU_SUP_STALE_FRAMES ECU_FRAMES(20u)

/**
 * No fresh lane for this long: AUTONOMOUS (100 ms), frames.
 *
 * long against a lane restart glitch (the persistence the lanes use for an engine switch), short
 * against the time the rotor needs to drift: the governor runs on through it. Valid range 4 .. 400
 * frames. Source: design: docs/design/engine-control-units.md section 4.
 */
#define ECU_LANES_LOST_FRAMES ECU_FRAMES(100u)

/**
 * A fresh lane for this long: back to SUPERVISED (500 ms), frames.
 *
 * a lane that restarts and stops again does not toggle the mode. Valid range 4 .. 2000 frames.
 * Source: design: docs/design/engine-control-units.md section 4.
 */
#define ECU_LANES_BACK_FRAMES ECU_FRAMES(500u)

/**
 * Lowest collective accepted from a lane, 1.
 *
 * the lever's range with a margin. Valid range -0.1 .. 0 1. Source: icd: docs/icd/engine-bus.md
 * section 1.3.
 */
#define ECU_SUP_COLL_MIN (-0.05f)

/**
 * Highest collective accepted from a lane, 1.
 *
 * the lever's range with a margin. Valid range 1 .. 1.1 1. Source: icd: docs/icd/engine-bus.md
 * section 1.3.
 */
#define ECU_SUP_COLL_MAX 1.05f

/**
 * Lowest NR reference accepted from a lane, %.
 *
 * a wrong reference of the lanes cannot take the rotor out of the power-on range. Valid range 95 ..
 * 95 %. Source: design: docs/design/engine-control-units.md section 9.
 */
#define ECU_NR_REF_MIN 95.0f

/**
 * Highest NR reference accepted from a lane, %.
 *
 * as ECU_NR_REF_MIN. Valid range 105 .. 105 %. Source: design: docs/design/engine-control-units.md
 * section 9.
 */
#define ECU_NR_REF_MAX 105.0f

/**
 * NR reference when the unit governs alone, %.
 *
 * the lanes' reference (FCS_ENG_NR_REF). Valid range 100 .. 100 %. Source: design:
 * docs/design/engine-control-units.md section 4.
 */
#define ECU_NR_REF_AUTO 100.0f

/* ---- Channel health -------------------------------------------------------------------------- */

/**
 * Largest difference between the coil current read back and the demand, 1.
 *
 * 5 % of the range: well above the driver's tolerance, well below a fault that matters. Valid range
 * 0.01 .. 0.2 1. Source: design: docs/design/engine-control-units.md section 6.
 */
#define ECU_DRIVE_TOL 0.05f

/**
 * Persistence of the coil drive fault (20 ms), frames.
 *
 * four frames. Valid range 1 .. 40 frames. Source: design: docs/design/engine-control-units.md
 * section 6.
 */
#define ECU_DRIVE_FRAMES ECU_FRAMES(20u)

/**
 * The partner not healthy for this long sets the caution discrete (200 ms), frames.
 *
 * longer than the partner's self-test at a common power-up. Valid range 1 .. 400 frames. Source:
 * design: docs/design/engine-control-units.md section 8.1.
 */
#define ECU_CAUTION_FRAMES ECU_FRAMES(200u)

/* ---- Reversion test -------------------------------------------------------------------------- */

/**
 * Time at ground idle with the switch at IDLE before the reversion test begins (10 s), frames.
 *
 * the idle governor has settled after the start, so the flow held by the reversion is the idle
 * flow; short enough to be over before a normal run-up. Valid range 200 .. 12000 frames. Source:
 * design: docs/design/engine-control-units.md section 8.
 */
#define ECU_REV_WAIT_FRAMES ECU_FRAMES(10000u)

/**
 * Time the channel in control keeps its coil current removed in the reversion test (3 s), frames.
 *
 * agreed with the project lead: long enough to see the gas generator hold on the hydromechanical
 * governor, short for the crew. Valid range 200 .. 2000 frames. Source: design:
 * docs/design/engine-control-units.md section 8.
 */
#define ECU_REV_OPEN_FRAMES ECU_FRAMES(3000u)

/**
 * Time allowed for the transfer valve to report its new position, both ways, in the reversion test
 * (500 ms), frames.
 *
 * several times the travel time of a spring-loaded spool valve. Valid range 20 .. 400 frames.
 * Source: assumed: docs/design/assumed-data.md (engine control units). Status: assumed.
 */
#define ECU_REV_SW_FRAMES ECU_FRAMES(500u)

/**
 * N1 below which the reversion test is stopped at once and counted as failed, %.
 *
 * agreed with the project lead: between the failure threshold ECU_N1_RUNNING_MIN and the ground
 * idle reference, so that the engine is taken back before it is declared failed. Valid range 56 ..
 * 68 %. Source: design: docs/design/engine-control-units.md section 8.
 */
#define ECU_REV_N1_FLOOR 60.0f

/**
 * Collective lever position above which the reversion test does not begin and is aborted, 1.
 *
 * agreed with the project lead: the lever on its lower stop, with the tolerance of the sensor.
 * Valid range 0.01 .. 0.15 1. Source: design: docs/design/engine-control-units.md section 8.
 */
#define ECU_REV_LEVER_MAX 0.05f

/**
 * Largest count of starts in a row taken to FLY without a passed reversion test, starts.
 *
 * four bits of the cross-channel frame. Valid range 15 .. 15 starts. Source: icd:
 * docs/icd/engine-bus.md section 2.
 */
#define ECU_REV_SKIP_MAX 15u

/* ---- Start ----------------------------------------------------------------------------------- */

/**
 * N1 at which start fuel and ignition come on, %.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 5 .. 30 %.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_N1_FUEL_ON in
 * params/fcs_engine.ini).
 */
#define ECU_N1_FUEL_ON 12.0f

/**
 * N1 above which the starter is cut, %.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 30 .. 65 %.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_N1_STARTER_OFF in params/fcs_engine.ini).
 */
#define ECU_N1_STARTER_OFF 50.0f

/**
 * N1 at which a start is complete (and an engine counts as running), %.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 55 .. 75 %.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_N1_IDLE_REACHED in params/fcs_engine.ini).
 */
#define ECU_N1_IDLE_REACHED 66.0f

/**
 * TOT rise that shows light-off, deg C.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 100 .. 500
 * deg C. Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_TOT_LIGHTOFF in params/fcs_engine.ini).
 */
#define ECU_TOT_LIGHTOFF 300.0f

/**
 * TOT limit during a start (hot start), deg C.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 600 .. 900
 * deg C. Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_TOT_START_MAX in params/fcs_engine.ini).
 */
#define ECU_TOT_START_MAX 819.0f

/**
 * Least N1 rise in a window of ECU_HUNG_FRAMES (hung start), %.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.1 .. 5 %.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_N1_HUNG_RISE
 * in params/fcs_engine.ini).
 */
#define ECU_N1_HUNG_RISE 1.0f

/**
 * Longest crank before light-off speed (15 s), frames.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 1 .. 10000
 * frames. Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_CRANK_FRAMES in params/fcs_engine.ini).
 */
#define ECU_CRANK_FRAMES ECU_FRAMES(15000u)

/**
 * Longest wait for light-off (10 s), frames.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 1 .. 10000
 * frames. Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_LIGHTOFF_FRAMES in params/fcs_engine.ini).
 */
#define ECU_LIGHTOFF_FRAMES ECU_FRAMES(10000u)

/**
 * Window of the hung start check (10 s), frames.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 1 .. 10000
 * frames. Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_HUNG_FRAMES in params/fcs_engine.ini).
 */
#define ECU_HUNG_FRAMES ECU_FRAMES(10000u)

/**
 * Longest start (45 s), frames.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 1 .. 20000
 * frames. Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_START_FRAMES in params/fcs_engine.ini).
 */
#define ECU_START_FRAMES ECU_FRAMES(45000u)

/**
 * Dry motoring after an aborted start (10 s), frames.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 1 .. 10000
 * frames. Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_MOTOR_FRAMES in params/fcs_engine.ini).
 */
#define ECU_MOTOR_FRAMES ECU_FRAMES(10000u)

/**
 * Fuel at light-off, 1.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.05 .. 0.3
 * 1. Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_WF_START
 * in params/fcs_engine.ini).
 */
#define ECU_WF_START 0.12f

/**
 * Fuel rise during a start, 1/s.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.005 .. 0.1
 * 1/s. Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_WF_START_RAMP in params/fcs_engine.ini).
 */
#define ECU_WF_START_RAMP 0.02f

/**
 * N1 above which the acceleration closes on the idle N1, %.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 50 .. 66 %.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_ACCEL_N1_IDLE
 * in params/fcs_engine.ini).
 */
#define ECU_ACCEL_N1_IDLE 60.0f

/**
 * Gain of that closing, 1/s.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 1 .. 50 1/s.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_ACCEL_IDLE_GAIN in params/fcs_engine.ini).
 */
#define ECU_ACCEL_IDLE_GAIN 10.0f

/* ---- Idle ------------------------------------------------------------------------------------ */

/**
 * Ground idle N1, %.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 60 .. 80 %.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_N1_IDLE_REF
 * in params/fcs_engine.ini).
 */
#define ECU_N1_IDLE_REF 70.0f

/**
 * Idle governor proportional gain, 1/%.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.001 .. 0.1
 * 1/%. Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_K_IDLE_P
 * in params/fcs_engine.ini).
 */
#define ECU_K_IDLE_P 0.01f

/**
 * Idle governor integral gain, 1/(% s).
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.001 .. 0.1
 * 1/(% s). Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_K_IDLE_I in params/fcs_engine.ini).
 */
#define ECU_K_IDLE_I 0.02f

/**
 * Idle governor integrator, lowest, 1.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0 .. 0.5 1.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_IDLE_INT_MIN
 * in params/fcs_engine.ini).
 */
#define ECU_IDLE_INT_MIN 0.1f

/**
 * Idle governor integrator, highest, 1.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.3 .. 1 1.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_IDLE_INT_MAX
 * in params/fcs_engine.ini).
 */
#define ECU_IDLE_INT_MAX 0.6f

/**
 * Fuel when control of an engine running at idle is resumed, 1.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.1 .. 0.6 1.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_WF_RESUME_IDLE in params/fcs_engine.ini).
 */
#define ECU_WF_RESUME_IDLE 0.3f

/* ---- N2 governor ----------------------------------------------------------------------------- */

/**
 * Rise of the governor reference at run-up, %/s.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 1 .. 20 %/s.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_NR_RAMP in
 * params/fcs_engine.ini).
 */
#define ECU_NR_RAMP 5.0f

/**
 * Time constant of the N2 rate filter, s.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.01 .. 0.5
 * s. Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_NR_DOT_TAU
 * in params/fcs_engine.ini).
 */
#define ECU_NR_DOT_TAU 0.05f

/**
 * N2 governor proportional gain, 1/%.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.005 .. 0.2
 * 1/%. Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_K_GOV_P
 * in params/fcs_engine.ini).
 */
#define ECU_K_GOV_P 0.03f

/**
 * N2 governor integral gain, 1/(% s).
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.005 .. 0.2
 * 1/(% s). Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_K_GOV_I in params/fcs_engine.ini).
 */
#define ECU_K_GOV_I 0.04f

/**
 * N2 governor rate damping, s/%.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0 .. 0.1 s/%.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_K_GOV_D in
 * params/fcs_engine.ini).
 */
#define ECU_K_GOV_D 0.02f

/**
 * N2 governor integrator limit, 1.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.1 .. 1 1.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_GOV_INT_MAX
 * in params/fcs_engine.ini).
 */
#define ECU_GOV_INT_MAX 0.5f

/**
 * Feedforward fuel at the collective down, 1.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.2 .. 0.7 1.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_WF_FF0 in
 * params/fcs_engine.ini).
 */
#define ECU_WF_FF0 0.47f

/**
 * Feedforward fuel per unit collective (anticipation), 1.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.1 .. 0.6 1.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_WF_FF1 in
 * params/fcs_engine.ini).
 */
#define ECU_WF_FF1 0.36f

/**
 * Largest fuel rise while running, 1/s.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.1 .. 2 1/s.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_WF_ACC in
 * params/fcs_engine.ini).
 */
#define ECU_WF_ACC 0.5f

/**
 * Largest fuel fall while running, 1/s.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.1 .. 2 1/s.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_WF_DEC in
 * params/fcs_engine.ini).
 */
#define ECU_WF_DEC 0.8f

/**
 * Least fuel while running (flame-out margin), 1.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.05 .. 0.3
 * 1. Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_WF_MIN_RUN
 * in params/fcs_engine.ini).
 */
#define ECU_WF_MIN_RUN 0.18f

/**
 * Torque sharing gain, 1/%.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0 .. 0.02
 * 1/%. Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_K_SHARE
 * in params/fcs_engine.ini).
 */
#define ECU_K_SHARE 0.002f

/**
 * Largest sharing fuel, 1.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0 .. 0.2 1.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_SHARE_MAX in
 * params/fcs_engine.ini).
 */
#define ECU_SHARE_MAX 0.05f

/**
 * The other engine's least N1 for sharing, %.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 60 .. 90 %.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_SHARE_N1_MIN
 * in params/fcs_engine.ini).
 */
#define ECU_SHARE_N1_MIN 75.0f

/**
 * Sharing integral gain, 1/(% s).
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0 .. 0.05
 * 1/(% s). Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_K_SHARE_I in params/fcs_engine.ini).
 */
#define ECU_K_SHARE_I 0.004f

/**
 * Largest torque difference the sharing integral takes, %.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 1 .. 50 %.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_SHARE_DIFF_MAX in params/fcs_engine.ini).
 */
#define ECU_SHARE_DIFF_MAX 20.0f

/* ---- Limits ---------------------------------------------------------------------------------- */

/**
 * Flight idle N1 (floor of the governed fuel; idle request), %.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 55 .. 75 %.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_N1_FLT_IDLE
 * in params/fcs_engine.ini).
 */
#define ECU_N1_FLT_IDLE 65.0f

/**
 * Topping loop gain, 1.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Tried in pull request 2:
 * 0.0032 (the same gain per second in the unit's 5 ms frame); it changed nothing of note in the
 * one-engine-inoperative cases (design note section 10) and was not kept. Valid range 0.001 .. 0.02
 * 1. Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_K_LIM in
 * params/fcs_engine.ini).
 */
#define ECU_K_LIM 0.004f

/**
 * Scale of the N1 margin in the topping loops, 1/%.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.1 .. 10
 * 1/%. Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_LIM_N1_SCALE in params/fcs_engine.ini).
 */
#define ECU_LIM_N1_SCALE 2.0f

/**
 * Scale of the TOT margin, 1/deg C.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.01 .. 1
 * 1/deg C. Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_LIM_TOT_SCALE in params/fcs_engine.ini).
 */
#define ECU_LIM_TOT_SCALE 0.1f

/**
 * Scale of the torque margin, 1/%.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.01 .. 2
 * 1/%. Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_LIM_TQ_SCALE in params/fcs_engine.ini).
 */
#define ECU_LIM_TQ_SCALE 0.25f

/**
 * N1 limit, all engines operating, %.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 95 .. 105 %.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_AEO_N1_MAX in
 * params/fcs_engine.ini).
 */
#define ECU_AEO_N1_MAX 100.0f

/**
 * TOT limit, all engines operating, deg C.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 800 .. 950
 * deg C. Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_AEO_TOT_MAX in params/fcs_engine.ini).
 */
#define ECU_AEO_TOT_MAX 897.0f

/**
 * Torque limit per engine, all engines operating, %.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 60 .. 100 %.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_AEO_TQ_MAX in
 * params/fcs_engine.ini).
 */
#define ECU_AEO_TQ_MAX 78.0f

/**
 * N1 limit, one engine inoperative, %.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 100 .. 110 %.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_OEI_N1_MAX in
 * params/fcs_engine.ini).
 */
#define ECU_OEI_N1_MAX 105.0f

/**
 * TOT limit, one engine inoperative, deg C.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 900 .. 1100
 * deg C. Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_OEI_TOT_MAX in params/fcs_engine.ini).
 */
#define ECU_OEI_TOT_MAX 1024.0f

/**
 * Torque limit, one engine inoperative, %.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 100 .. 150 %.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_OEI_TQ_MAX in
 * params/fcs_engine.ini).
 */
#define ECU_OEI_TQ_MAX 128.0f

/**
 * N2 above which the N2 topping loop limits the fuel, %.
 *
 * the tuning of the lanes' drive-train functions, moved with the engine control. Valid range 104 ..
 * 115 %. Source: design: docs/design/engine-control-units.md section 5 (FCS_DRV_N2_TOP).
 */
#define ECU_N2_TOP 108.0f

/**
 * Gain of the N2 topping loop, 1/%.
 *
 * as ECU_N2_TOP. Valid range 0.001 .. 0.05 1/%. Source: design: docs/design/engine-control-units.md
 * section 5 (FCS_DRV_K_N2_TOP).
 */
#define ECU_K_N2_TOP 0.008f

/* ---- Failures, relight, OEI, overspeed ------------------------------------------------------- */

/**
 * N1 below which a running engine has failed, %.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 40 .. 65 %.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_N1_RUNNING_MIN in params/fcs_engine.ini).
 */
#define ECU_N1_RUNNING_MIN 55.0f

/**
 * Own torque below which the engine is taken as not yet driving the rotor: the governed speed is
 * then the higher of its own N2 and the N2 of the other engine when that one delivers power (the
 * rotor speed), %.
 *
 * a free turbine below the rotor speed carries no torque (freewheel); above a few percent of torque
 * the freewheel is engaged and the own N2 is the rotor speed, so the other unit's N2 is not needed
 * and not used: a wrong N2 from the other unit cannot reach an engine that carries load. Valid
 * range 2 .. 25 %. Source: design: docs/design/engine-control-units.md section 5.
 */
#define ECU_ENGAGE_TQ 10.0f

/**
 * N1 below its active limit at which the N1 topping loop holds the engine, %.
 *
 * decided by the project lead: a loop that holds the limit itself rides it (measured 99.92 to
 * 100.03 % at the hover ceiling) and is over it half the time; with sensor noise that raises
 * exceedance records. The steady state must sit under the limit (the lanes' own engine control sat
 * 0.3 % under). Valid range 0 .. 1 %. Source: design: docs/design/engine-control-units.md section
 * 10.5.
 */
#define ECU_N1_TOP_MARGIN 0.2f

/**
 * Time constant of each of the two filter stages of the torque reading used by the torque topping
 * loop, s.
 *
 * designed for the torquemeter assumed for the unit (noise 0.3 % 1 sigma at the frame rate, 0.1 %
 * resolution, 20 ms lag; assumed-data.md). The rate is taken from the second stage, 40 ms behind
 * the reading; the torque the loop acts on, rebuilt from that stage, the rate and the anticipation,
 * then carries 0.5 % 1 sigma of that noise, against 0.3 % on the reading (unit test). Two stages of
 * 50 ms were too slow: the rate lagged the pull, the torque passed its limit by 2.7 %, and 0.3 m
 * more height was lost after an engine failure in the hover. The range is the one the sensitivity
 * runs covered (design note section 10.6). Valid range 0.015 .. 0.04 s. Source: design:
 * docs/design/engine-control-units.md section 5.1.
 */
#define ECU_TQ_TAU 0.025f

/**
 * Filter stages of the torque reading: on a steady rate the second stage is this many times
 * (ECU_TQ_TAU less one frame) behind the reading.
 *
 * two first-order stages, one after the other (ecu_ctl.c tq_filter). Valid range 2 .. 2. Source:
 * definition.
 */
#define ECU_TQ_STAGES 2.0f

/**
 * Anticipation of the torque topping loop: the loop acts on the torque this time ahead, at its
 * present rate, s.
 *
 * with the plain loop the torque passed its limit by 6 to 11 % in a fast pull (gap G16 of the
 * verification matrix), and by 8.5 % once the torquemeter was no longer ideal: the gas generator
 * lags the fuel by about 0.5 s, so when the torque reaches the limit the fuel already asks for much
 * more. With this term the loop is damped: for the linear loop (gain 78 per second, lag 0.5 s)
 * critical damping is at 0.15 s; the fuel rate limits and the torquemeter move the best value,
 * which was measured (design note section 10.6): 0.08 s leaves +1.7 %, 0.104 s +0.2 %, 0.112 s
 * none; from 0.136 s on the torque is still more than 1 % under the limit 0.5 s into a pull to the
 * soft stop. Valid range 0 .. 0.5 s. Source: design: docs/design/engine-control-units.md section
 * 5.1.
 */
#define ECU_TQ_LEAD_S 0.112f

/**
 * Transient allowance: torque above its active limit that may not last ECU_TQ_TRANS_S, %.
 *
 * the project's own definition of a torque exceedance (the lanes report the limit + 2 % held for
 * 0.5 s, FCS_ENG_OVERTORQUE_MARGIN, FCP_ENG_TQ_PERSIST). No transient rating of these engines or of
 * the transmission is in the project's data: the allowance is assumed, for the engine supplier to
 * confirm. Valid range 0.5 .. 5 %. Source: assumed: docs/design/assumed-data.md (engine control
 * units). Status: assumed.
 */
#define ECU_TQ_TRANS_BAND 2.0f

/**
 * Transient allowance: longest time the torque may stay above its limit + ECU_TQ_TRANS_BAND, s.
 *
 * as ECU_TQ_TRANS_BAND. Valid range 0.1 .. 2 s. Source: assumed: docs/design/assumed-data.md
 * (engine control units). Status: assumed.
 */
#define ECU_TQ_TRANS_S 0.5f

/**
 * Regression guard of the test suite: the torque shall not pass its active limit by more than this
 * in any test case, %.
 *
 * not a rating: no transient torque rating of these engines or of the transmission is in the
 * project's data, and the engine supplier is to give one. Set from the worst credible case of the
 * sensitivity runs of the anticipation (HLR-ECU-023; design note section 10.6) plus 0.7 %: a
 * full-lever step in the cruise with a torquemeter lag of 50 ms instead of the 20 ms assumed, +4.78
 * % for 0.21 s above the band. As designed the suite stays under +1.2 %. It was 8 % (pull request
 * 2: what the plain loop did on an ideal torque reading, +6.68 %; on the torquemeter now modelled
 * that loop reached +8.5 % and +13.6 %). Valid range 1 .. 15 %. Source: assumed:
 * docs/design/assumed-data.md (engine control units). Status: assumed.
 */
#define ECU_TQ_TRANS_PEAK 5.5f

/**
 * Persistence of the failure detection (0.3 s), frames.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 1 .. 400
 * frames. Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_FAIL_FRAMES in params/fcs_engine.ini).
 */
#define ECU_FAIL_FRAMES ECU_FRAMES(300u)

/**
 * Longest relight (10 s), frames.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 1 .. 10000
 * frames. Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_RELIGHT_FRAMES in params/fcs_engine.ini).
 */
#define ECU_RELIGHT_FRAMES ECU_FRAMES(10000u)

/**
 * N1 below which a relight is given up, %.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 5 .. 30 %.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_N1_RELIGHT_MIN in params/fcs_engine.ini).
 */
#define ECU_N1_RELIGHT_MIN 15.0f

/**
 * Fuel at the start of a relight, 1.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.1 .. 0.6 1.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_WF_RELIGHT in
 * params/fcs_engine.ini).
 */
#define ECU_WF_RELIGHT 0.3f

/**
 * Fuel rise during a relight, 1/s.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.01 .. 0.5
 * 1/s. Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_WF_RELIGHT_RAMP in params/fcs_engine.ini).
 */
#define ECU_WF_RELIGHT_RAMP 0.1f

/**
 * Largest relight fuel, 1.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.3 .. 1 1.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_WF_RELIGHT_MAX in params/fcs_engine.ini).
 */
#define ECU_WF_RELIGHT_MAX 0.6f

/**
 * N1 below which a shut-down engine is OFF, %.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 1 .. 15 %.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_N1_STOPPED in
 * params/fcs_engine.ini).
 */
#define ECU_N1_STOPPED 8.0f

/**
 * OEI ends when the other engine's torque is this share of own, 1.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.5 .. 1 1.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_OEI_EXIT_SHARE in params/fcs_engine.ini).
 */
#define ECU_OEI_EXIT_SHARE 0.8f

/**
 * Losing power: the other's torque below this share of own, 1.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 0.2 .. 0.9 1.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of
 * FCS_ENG_OEI_SPLIT_SHARE in params/fcs_engine.ini).
 */
#define ECU_OEI_SPLIT_SHARE 0.5f

/**
 * Losing power: own torque above this, %.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 5 .. 60 %.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_OEI_SPLIT_TQ
 * in params/fcs_engine.ini).
 */
#define ECU_OEI_SPLIT_TQ 25.0f

/**
 * Losing power: the other's N1 this much below own, %.
 *
 * the tuning of partition P1 of the lanes, moved with the engine control. Valid range 1 .. 20 %.
 * Source: design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_OEI_SPLIT_N1
 * in params/fcs_engine.ini).
 */
#define ECU_OEI_SPLIT_N1 5.0f

/**
 * OEI by droop (no cross-engine link): N2 below this with torque above the AEO limit, %.
 *
 * 3 % of droop at the AEO torque limit: the rotor needs more than one engine gives within its AEO
 * limits; well below the droop of the governor itself. Valid range 94 .. 99 %. Source: design:
 * docs/design/engine-control-units.md section 7.3.
 */
#define ECU_OEI_DROOP_N2 97.0f

/**
 * Persistence of OEI by droop (0.5 s), frames.
 *
 * a collective pull with both engines droops for less. Valid range 1 .. 1000 frames. Source:
 * design: docs/design/engine-control-units.md section 7.3.
 */
#define ECU_OEI_DROOP_FRAMES ECU_FRAMES(500u)

/**
 * OEI by droop ends with N2 within this of the reference and torque below the AEO limit, %.
 *
 * hysteresis against ECU_OEI_DROOP_N2. Valid range 0.5 .. 3 %. Source: design:
 * docs/design/engine-control-units.md section 7.3.
 */
#define ECU_OEI_DROOP_EXIT 1.0f

/**
 * N2 overspeed trip, %.
 *
 * the lanes' value (FCS_DRV_N2_TRIP), moved with the engine control. Valid range 110 .. 125 %.
 * Source: design: docs/design/engine-control-units.md section 5 (FCS_DRV_N2_TRIP).
 */
#define ECU_N2_TRIP 118.0f

/**
 * Persistence of the N2 overspeed trip (10 ms), frames.
 *
 * the lanes' value (FCS_DRV_N2_TRIP_MS). Valid range 1 .. 10 frames. Source: design:
 * docs/design/engine-control-units.md section 5 (FCS_DRV_N2_TRIP_MS).
 */
#define ECU_N2_TRIP_FRAMES ECU_FRAMES(10u)

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((ECU_FRAME_US) >= 1000u) && ((ECU_FRAME_US) <= 20000u), prm_ECU_FRAME_US);
AZOS_STATIC_ASSERT(((ECU_FRAME_MS) >= 1u) && ((ECU_FRAME_MS) <= 20u), prm_ECU_FRAME_MS);
AZOS_STATIC_ASSERT(((ECU_FRAMES_PER_S) >= 50u) && ((ECU_FRAMES_PER_S) <= 1000u), prm_ECU_FRAMES_PER_S);
AZOS_STATIC_ASSERT(((ECU_LANES) >= 3u) && ((ECU_LANES) <= 3u), prm_ECU_LANES);
AZOS_STATIC_ASSERT(((ECU_CHANNELS) >= 2u) && ((ECU_CHANNELS) <= 2u), prm_ECU_CHANNELS);
AZOS_STATIC_ASSERT(((ECU_CAN_BYTES) >= 8u) && ((ECU_CAN_BYTES) <= 8u), prm_ECU_CAN_BYTES);
AZOS_STATIC_ASSERT(((ECU_XCH_BYTES) >= 24u) && ((ECU_XCH_BYTES) <= 24u), prm_ECU_XCH_BYTES);
AZOS_STATIC_ASSERT(((ECU_XENG_BYTES) >= 12u) && ((ECU_XENG_BYTES) <= 12u), prm_ECU_XENG_BYTES);
AZOS_STATIC_ASSERT(((ECU_LOG_N) >= 4u) && ((ECU_LOG_N) <= 256u), prm_ECU_LOG_N);
AZOS_STATIC_ASSERT(((ECU_FAULT_CODES) >= 20u) && ((ECU_FAULT_CODES) <= 32u), prm_ECU_FAULT_CODES);
AZOS_STATIC_ASSERT(((ECU_DETAIL_SHIFT) >= 16u) && ((ECU_DETAIL_SHIFT) <= 16u), prm_ECU_DETAIL_SHIFT);
AZOS_STATIC_ASSERT(((ECU_MAJORITY) >= 2u) && ((ECU_MAJORITY) <= 2u), prm_ECU_MAJORITY);
AZOS_STATIC_ASSERT(((ECU_U16_MAX) >= 65535u) && ((ECU_U16_MAX) <= 65535u), prm_ECU_U16_MAX);
AZOS_STATIC_ASSERT(((ECU_S16_MAX) >= 32767) && ((ECU_S16_MAX) <= 32767), prm_ECU_S16_MAX);
AZOS_STATIC_ASSERT(((ECU_U16_NONE) >= (0xFFFF)) && ((ECU_U16_NONE) <= (0xFFFF)), prm_ECU_U16_NONE);
AZOS_STATIC_ASSERT(((ECU_S16_NONE) >= (0x7FFF)) && ((ECU_S16_NONE) <= (0x7FFF)), prm_ECU_S16_NONE);
AZOS_STATIC_ASSERT(((ECU_BYTE_BITS) >= 8u) && ((ECU_BYTE_BITS) <= 8u), prm_ECU_BYTE_BITS);
AZOS_STATIC_ASSERT(((ECU_BYTE_MASK) >= (0xFF)) && ((ECU_BYTE_MASK) <= (0xFF)), prm_ECU_BYTE_MASK);
AZOS_STATIC_ASSERT(((ECU_NIBBLE_BITS) >= 4u) && ((ECU_NIBBLE_BITS) <= 4u), prm_ECU_NIBBLE_BITS);
AZOS_STATIC_ASSERT(((ECU_NIBBLE_MASK) >= (0x0F)) && ((ECU_NIBBLE_MASK) <= (0x0F)), prm_ECU_NIBBLE_MASK);
AZOS_STATIC_ASSERT(((ECU_CRC_POLY) >= (0x1D)) && ((ECU_CRC_POLY) <= (0x1D)), prm_ECU_CRC_POLY);
AZOS_STATIC_ASSERT(((ECU_CRC_INIT) >= (0xFF)) && ((ECU_CRC_INIT) <= (0xFF)), prm_ECU_CRC_INIT);
AZOS_STATIC_ASSERT(((ECU_CRC_XOROUT) >= (0xFF)) && ((ECU_CRC_XOROUT) <= (0xFF)), prm_ECU_CRC_XOROUT);
AZOS_STATIC_ASSERT(((ECU_CRC_TOP) >= (0x80)) && ((ECU_CRC_TOP) <= (0x80)), prm_ECU_CRC_TOP);
AZOS_STATIC_ASSERT((ECU_E2E_CRC_BYTE) <= 0u, prm_ECU_E2E_CRC_BYTE);
AZOS_STATIC_ASSERT(((ECU_E2E_CTR_BYTE) >= 1u) && ((ECU_E2E_CTR_BYTE) <= 1u), prm_ECU_E2E_CTR_BYTE);
AZOS_STATIC_ASSERT(((ECU_E2E_DATA_BYTE) >= 2u) && ((ECU_E2E_DATA_BYTE) <= 2u), prm_ECU_E2E_DATA_BYTE);
AZOS_STATIC_ASSERT(((ECU_E2E_ID_BYTES) >= 2u) && ((ECU_E2E_ID_BYTES) <= 2u), prm_ECU_E2E_ID_BYTES);
AZOS_STATIC_ASSERT(((ECU_E2E_COUNTER_MAX) >= 14u) && ((ECU_E2E_COUNTER_MAX) <= 14u), prm_ECU_E2E_COUNTER_MAX);
AZOS_STATIC_ASSERT(((ECU_E2E_COUNTER_MOD) >= 15u) && ((ECU_E2E_COUNTER_MOD) <= 15u), prm_ECU_E2E_COUNTER_MOD);
AZOS_STATIC_ASSERT(((ECU_E2E_MAX_DELTA) >= 2u) && ((ECU_E2E_MAX_DELTA) <= 2u), prm_ECU_E2E_MAX_DELTA);
AZOS_STATIC_ASSERT(((ECU_E2E_FLAGS_MASK) >= (0xF0)) && ((ECU_E2E_FLAGS_MASK) <= (0xF0)), prm_ECU_E2E_FLAGS_MASK);
AZOS_STATIC_ASSERT(((ECU_E2E_ID_RCI_SHIFT) >= 14u) && ((ECU_E2E_ID_RCI_SHIFT) <= 14u), prm_ECU_E2E_ID_RCI_SHIFT);
AZOS_STATIC_ASSERT(((ECU_A825_DOC_SHIFT) >= 2u) && ((ECU_A825_DOC_SHIFT) <= 2u), prm_ECU_A825_DOC_SHIFT);
AZOS_STATIC_ASSERT(((ECU_FCC_BASE) >= (0x08DA0000)) && ((ECU_FCC_BASE) <= (0x08DA0000)), prm_ECU_FCC_BASE);
AZOS_STATIC_ASSERT(((ECU_ECU_BASE) >= (0x0A620000)) && ((ECU_ECU_BASE) <= (0x0A620000)), prm_ECU_ECU_BASE);
AZOS_STATIC_ASSERT(((ECU_DOC_SUP) >= (0x500)) && ((ECU_DOC_SUP) <= (0x500)), prm_ECU_DOC_SUP);
AZOS_STATIC_ASSERT(((ECU_DOC_STS1) >= (0x580)) && ((ECU_DOC_STS1) <= (0x580)), prm_ECU_DOC_STS1);
AZOS_STATIC_ASSERT(((ECU_DOC_STS2) >= (0x590)) && ((ECU_DOC_STS2) <= (0x590)), prm_ECU_DOC_STS2);
AZOS_STATIC_ASSERT(((ECU_SUP_F_VALID) >= (0x10)) && ((ECU_SUP_F_VALID) <= (0x10)), prm_ECU_SUP_F_VALID);
AZOS_STATIC_ASSERT(((ECU_SUP_F_GROUND) >= (0x20)) && ((ECU_SUP_F_GROUND) <= (0x20)), prm_ECU_SUP_F_GROUND);
AZOS_STATIC_ASSERT(((ECU_SUP_F_IDLE) >= (0x40)) && ((ECU_SUP_F_IDLE) <= (0x40)), prm_ECU_SUP_F_IDLE);
AZOS_STATIC_ASSERT(((ECU_SUP_F_INHIBIT) >= (0x80)) && ((ECU_SUP_F_INHIBIT) <= (0x80)), prm_ECU_SUP_F_INHIBIT);
AZOS_STATIC_ASSERT(((ECU_SEL_TRAIN_MASK) >= (0x3)) && ((ECU_SEL_TRAIN_MASK) <= (0x3)), prm_ECU_SEL_TRAIN_MASK);
AZOS_STATIC_ASSERT(((ECU_STS_F_VALID) >= (0x10)) && ((ECU_STS_F_VALID) <= (0x10)), prm_ECU_STS_F_VALID);
AZOS_STATIC_ASSERT(((ECU_STS_F_CONTROL) >= (0x20)) && ((ECU_STS_F_CONTROL) <= (0x20)), prm_ECU_STS_F_CONTROL);
AZOS_STATIC_ASSERT(((ECU_STS_F_HEALTHY) >= (0x40)) && ((ECU_STS_F_HEALTHY) <= (0x40)), prm_ECU_STS_F_HEALTHY);
AZOS_STATIC_ASSERT(((ECU_STS_F_AUTO) >= (0x80)) && ((ECU_STS_F_AUTO) <= (0x80)), prm_ECU_STS_F_AUTO);
AZOS_STATIC_ASSERT(((ECU_STS_F_LIMIT) >= (0x20)) && ((ECU_STS_F_LIMIT) <= (0x20)), prm_ECU_STS_F_LIMIT);
AZOS_STATIC_ASSERT(((ECU_STS_F_REV_PASS) >= (0x40)) && ((ECU_STS_F_REV_PASS) <= (0x40)), prm_ECU_STS_F_REV_PASS);
AZOS_STATIC_ASSERT(((ECU_STS_F_REV_FAIL) >= (0x80)) && ((ECU_STS_F_REV_FAIL) <= (0x80)), prm_ECU_STS_F_REV_FAIL);
AZOS_STATIC_ASSERT(((ECU_SW_ABORT_SHIFT) >= 4u) && ((ECU_SW_ABORT_SHIFT) <= 4u), prm_ECU_SW_ABORT_SHIFT);
AZOS_STATIC_ASSERT(((ECU_SW_RELIGHT_SHIFT) >= 8u) && ((ECU_SW_RELIGHT_SHIFT) <= 8u), prm_ECU_SW_RELIGHT_SHIFT);
AZOS_STATIC_ASSERT(((ECU_SW_OEI) >= (0x1000)) && ((ECU_SW_OEI) <= (0x1000)), prm_ECU_SW_OEI);
AZOS_STATIC_ASSERT(((ECU_SW_FAILED) >= (0x2000)) && ((ECU_SW_FAILED) <= (0x2000)), prm_ECU_SW_FAILED);
AZOS_STATIC_ASSERT(((ECU_SW_OSP) >= (0x4000)) && ((ECU_SW_OSP) <= (0x4000)), prm_ECU_SW_OSP);
AZOS_STATIC_ASSERT(((ECU_SW_INHIBIT) >= (0x8000)) && ((ECU_SW_INHIBIT) <= (0x8000)), prm_ECU_SW_INHIBIT);
AZOS_STATIC_ASSERT(((ECU_INFO_SW_SHIFT) >= 4u) && ((ECU_INFO_SW_SHIFT) <= 4u), prm_ECU_INFO_SW_SHIFT);
AZOS_STATIC_ASSERT(((ECU_INFO_GROUND) >= (0x40)) && ((ECU_INFO_GROUND) <= (0x40)), prm_ECU_INFO_GROUND);
AZOS_STATIC_ASSERT(((ECU_INFO_TRAIN_SHIFT) >= 8u) && ((ECU_INFO_TRAIN_SHIFT) <= 8u), prm_ECU_INFO_TRAIN_SHIFT);
AZOS_STATIC_ASSERT(((ECU_INFO_XCH) >= (0x400)) && ((ECU_INFO_XCH) <= (0x400)), prm_ECU_INFO_XCH);
AZOS_STATIC_ASSERT(((ECU_INFO_XENG) >= (0x800)) && ((ECU_INFO_XENG) <= (0x800)), prm_ECU_INFO_XENG);
AZOS_STATIC_ASSERT(((ECU_INFO_CAUTION) >= (0x1000)) && ((ECU_INFO_CAUTION) <= (0x1000)), prm_ECU_INFO_CAUTION);
AZOS_STATIC_ASSERT(((ECU_INFO_REV) >= (0x2000)) && ((ECU_INFO_REV) <= (0x2000)), prm_ECU_INFO_REV);
AZOS_STATIC_ASSERT(((ECU_INFO_TEST) >= (0x4000)) && ((ECU_INFO_TEST) <= (0x4000)), prm_ECU_INFO_TEST);
AZOS_STATIC_ASSERT(((ECU_FW_N1) >= (0x1)) && ((ECU_FW_N1) <= (0x1)), prm_ECU_FW_N1);
AZOS_STATIC_ASSERT(((ECU_FW_N2) >= (0x2)) && ((ECU_FW_N2) <= (0x2)), prm_ECU_FW_N2);
AZOS_STATIC_ASSERT(((ECU_FW_TOT) >= (0x4)) && ((ECU_FW_TOT) <= (0x4)), prm_ECU_FW_TOT);
AZOS_STATIC_ASSERT(((ECU_FW_TQ) >= (0x8)) && ((ECU_FW_TQ) <= (0x8)), prm_ECU_FW_TQ);
AZOS_STATIC_ASSERT(((ECU_FW_LEVER) >= (0x10)) && ((ECU_FW_LEVER) <= (0x10)), prm_ECU_FW_LEVER);
AZOS_STATIC_ASSERT(((ECU_FW_SW) >= (0x20)) && ((ECU_FW_SW) <= (0x20)), prm_ECU_FW_SW);
AZOS_STATIC_ASSERT(((ECU_FW_XCH) >= (0x40)) && ((ECU_FW_XCH) <= (0x40)), prm_ECU_FW_XCH);
AZOS_STATIC_ASSERT(((ECU_FW_XENG) >= (0x80)) && ((ECU_FW_XENG) <= (0x80)), prm_ECU_FW_XENG);
AZOS_STATIC_ASSERT(((ECU_FW_LANES) >= (0x100)) && ((ECU_FW_LANES) <= (0x100)), prm_ECU_FW_LANES);
AZOS_STATIC_ASSERT(((ECU_FW_DRIVE) >= (0x200)) && ((ECU_FW_DRIVE) <= (0x200)), prm_ECU_FW_DRIVE);
AZOS_STATIC_ASSERT(((ECU_FW_BIT) >= (0x400)) && ((ECU_FW_BIT) <= (0x400)), prm_ECU_FW_BIT);
AZOS_STATIC_ASSERT(((ECU_FW_PARTNER) >= (0x800)) && ((ECU_FW_PARTNER) <= (0x800)), prm_ECU_FW_PARTNER);
AZOS_STATIC_ASSERT(((ECU_STS1_FRAMES) >= 1u) && ((ECU_STS1_FRAMES) <= 20u), prm_ECU_STS1_FRAMES);
AZOS_STATIC_ASSERT(((ECU_STS2_FRAMES) >= 1u) && ((ECU_STS2_FRAMES) <= 40u), prm_ECU_STS2_FRAMES);
AZOS_STATIC_ASSERT(((ECU_SYNC_XCH) >= (0xC5)) && ((ECU_SYNC_XCH) <= (0xC5)), prm_ECU_SYNC_XCH);
AZOS_STATIC_ASSERT(((ECU_SYNC_XENG) >= (0x3A)) && ((ECU_SYNC_XENG) <= (0x3A)), prm_ECU_SYNC_XENG);
AZOS_STATIC_ASSERT(((ECU_XCH_F_CONTROL) >= (0x01)) && ((ECU_XCH_F_CONTROL) <= (0x01)), prm_ECU_XCH_F_CONTROL);
AZOS_STATIC_ASSERT(((ECU_XCH_F_HEALTHY) >= (0x02)) && ((ECU_XCH_F_HEALTHY) <= (0x02)), prm_ECU_XCH_F_HEALTHY);
AZOS_STATIC_ASSERT(((ECU_XCH_F_AUTO) >= (0x04)) && ((ECU_XCH_F_AUTO) <= (0x04)), prm_ECU_XCH_F_AUTO);
AZOS_STATIC_ASSERT(((ECU_XCH_F_GOV) >= (0x08)) && ((ECU_XCH_F_GOV) <= (0x08)), prm_ECU_XCH_F_GOV);
AZOS_STATIC_ASSERT(((ECU_XCH_F_OEI) >= (0x10)) && ((ECU_XCH_F_OEI) <= (0x10)), prm_ECU_XCH_F_OEI);
AZOS_STATIC_ASSERT(((ECU_XCH_F_FAILED) >= (0x20)) && ((ECU_XCH_F_FAILED) <= (0x20)), prm_ECU_XCH_F_FAILED);
AZOS_STATIC_ASSERT(((ECU_XCH_REV_PASS) >= (0x01)) && ((ECU_XCH_REV_PASS) <= (0x01)), prm_ECU_XCH_REV_PASS);
AZOS_STATIC_ASSERT(((ECU_XCH_REV_FAIL) >= (0x02)) && ((ECU_XCH_REV_FAIL) <= (0x02)), prm_ECU_XCH_REV_FAIL);
AZOS_STATIC_ASSERT(((ECU_XCH_REV_RUN) >= (0x04)) && ((ECU_XCH_REV_RUN) <= (0x04)), prm_ECU_XCH_REV_RUN);
AZOS_STATIC_ASSERT(((ECU_XCH_REV_DUE) >= (0x08)) && ((ECU_XCH_REV_DUE) <= (0x08)), prm_ECU_XCH_REV_DUE);
AZOS_STATIC_ASSERT(((ECU_XCH_REV_SKIP_SHIFT) >= 4u) && ((ECU_XCH_REV_SKIP_SHIFT) <= 4u), prm_ECU_XCH_REV_SKIP_SHIFT);
AZOS_STATIC_ASSERT(((ECU_XENG_F_CONTROL) >= (0x01)) && ((ECU_XENG_F_CONTROL) <= (0x01)), prm_ECU_XENG_F_CONTROL);
AZOS_STATIC_ASSERT(((ECU_XENG_F_DELIVER) >= (0x02)) && ((ECU_XENG_F_DELIVER) <= (0x02)), prm_ECU_XENG_F_DELIVER);
AZOS_STATIC_ASSERT(((ECU_XENG_F_DATA) >= (0x04)) && ((ECU_XENG_F_DATA) <= (0x04)), prm_ECU_XENG_F_DATA);
AZOS_STATIC_ASSERT(((ECU_XCH_STALE_FRAMES) >= 2u) && ((ECU_XCH_STALE_FRAMES) <= 40u), prm_ECU_XCH_STALE_FRAMES);
AZOS_STATIC_ASSERT(((ECU_XENG_STALE_FRAMES) >= 2u) && ((ECU_XENG_STALE_FRAMES) <= 40u), prm_ECU_XENG_STALE_FRAMES);
AZOS_STATIC_ASSERT(((ECU_DIN_SW_IDLE) >= (0x01)) && ((ECU_DIN_SW_IDLE) <= (0x01)), prm_ECU_DIN_SW_IDLE);
AZOS_STATIC_ASSERT(((ECU_DIN_SW_FLY) >= (0x02)) && ((ECU_DIN_SW_FLY) <= (0x02)), prm_ECU_DIN_SW_FLY);
AZOS_STATIC_ASSERT(((ECU_DIN_WOW) >= (0x04)) && ((ECU_DIN_WOW) <= (0x04)), prm_ECU_DIN_WOW);
AZOS_STATIC_ASSERT(((ECU_DIN_SELECTED) >= (0x08)) && ((ECU_DIN_SELECTED) <= (0x08)), prm_ECU_DIN_SELECTED);
AZOS_STATIC_ASSERT(((ECU_DIN_PARTNER_OK) >= (0x10)) && ((ECU_DIN_PARTNER_OK) <= (0x10)), prm_ECU_DIN_PARTNER_OK);
AZOS_STATIC_ASSERT(((ECU_DIN_ENG2) >= (0x20)) && ((ECU_DIN_ENG2) <= (0x20)), prm_ECU_DIN_ENG2);
AZOS_STATIC_ASSERT(((ECU_DIN_CHB) >= (0x40)) && ((ECU_DIN_CHB) <= (0x40)), prm_ECU_DIN_CHB);
AZOS_STATIC_ASSERT(((ECU_DIN_REV) >= (0x80)) && ((ECU_DIN_REV) <= (0x80)), prm_ECU_DIN_REV);
AZOS_STATIC_ASSERT(((ECU_DOUT_DRIVE) >= (0x01)) && ((ECU_DOUT_DRIVE) <= (0x01)), prm_ECU_DOUT_DRIVE);
AZOS_STATIC_ASSERT(((ECU_DOUT_HEALTHY) >= (0x02)) && ((ECU_DOUT_HEALTHY) <= (0x02)), prm_ECU_DOUT_HEALTHY);
AZOS_STATIC_ASSERT(((ECU_DOUT_VALVE) >= (0x04)) && ((ECU_DOUT_VALVE) <= (0x04)), prm_ECU_DOUT_VALVE);
AZOS_STATIC_ASSERT(((ECU_DOUT_STARTER) >= (0x08)) && ((ECU_DOUT_STARTER) <= (0x08)), prm_ECU_DOUT_STARTER);
AZOS_STATIC_ASSERT(((ECU_DOUT_IGN) >= (0x10)) && ((ECU_DOUT_IGN) <= (0x10)), prm_ECU_DOUT_IGN);
AZOS_STATIC_ASSERT(((ECU_DOUT_CAUTION) >= (0x20)) && ((ECU_DOUT_CAUTION) <= (0x20)), prm_ECU_DOUT_CAUTION);
AZOS_STATIC_ASSERT(((ECU_DOUT_TEST) >= (0x40)) && ((ECU_DOUT_TEST) <= (0x40)), prm_ECU_DOUT_TEST);
AZOS_STATIC_ASSERT(((ECU_PBIT_FRAMES) >= 1u) && ((ECU_PBIT_FRAMES) <= 200u), prm_ECU_PBIT_FRAMES);
AZOS_STATIC_ASSERT(((ECU_KAT_DID) >= (0x1234)) && ((ECU_KAT_DID) <= (0x1234)), prm_ECU_KAT_DID);
AZOS_STATIC_ASSERT(((ECU_KAT_CRC) >= (0x96)) && ((ECU_KAT_CRC) <= (0x96)), prm_ECU_KAT_CRC);
AZOS_STATIC_ASSERT(((ECU_KAT_F_LAST) >= 2u) && ((ECU_KAT_F_LAST) <= 2u), prm_ECU_KAT_F_LAST);
AZOS_STATIC_ASSERT(((ECU_SENS_STALE_FRAMES) >= 2u) && ((ECU_SENS_STALE_FRAMES) <= 40u), prm_ECU_SENS_STALE_FRAMES);
AZOS_STATIC_ASSERT(((ECU_SENS_OK_FRAMES) >= 1u) && ((ECU_SENS_OK_FRAMES) <= 400u), prm_ECU_SENS_OK_FRAMES);
AZOS_STATIC_ASSERT(((ECU_SW_FRAMES) >= 1u) && ((ECU_SW_FRAMES) <= 100u), prm_ECU_SW_FRAMES);
AZOS_STATIC_ASSERT(((ECU_SW_BOTH_FRAMES) >= 1u) && ((ECU_SW_BOTH_FRAMES) <= 100u), prm_ECU_SW_BOTH_FRAMES);
AZOS_STATIC_ASSERT(((ECU_WOW_FRAMES) >= 1u) && ((ECU_WOW_FRAMES) <= 100u), prm_ECU_WOW_FRAMES);
AZOS_STATIC_ASSERT(((ECU_SUP_STALE_FRAMES) >= 2u) && ((ECU_SUP_STALE_FRAMES) <= 40u), prm_ECU_SUP_STALE_FRAMES);
AZOS_STATIC_ASSERT(((ECU_LANES_LOST_FRAMES) >= 4u) && ((ECU_LANES_LOST_FRAMES) <= 400u), prm_ECU_LANES_LOST_FRAMES);
AZOS_STATIC_ASSERT(((ECU_LANES_BACK_FRAMES) >= 4u) && ((ECU_LANES_BACK_FRAMES) <= 2000u), prm_ECU_LANES_BACK_FRAMES);
AZOS_STATIC_ASSERT(((ECU_DRIVE_FRAMES) >= 1u) && ((ECU_DRIVE_FRAMES) <= 40u), prm_ECU_DRIVE_FRAMES);
AZOS_STATIC_ASSERT(((ECU_CAUTION_FRAMES) >= 1u) && ((ECU_CAUTION_FRAMES) <= 400u), prm_ECU_CAUTION_FRAMES);
AZOS_STATIC_ASSERT(((ECU_REV_WAIT_FRAMES) >= 200u) && ((ECU_REV_WAIT_FRAMES) <= 12000u), prm_ECU_REV_WAIT_FRAMES);
AZOS_STATIC_ASSERT(((ECU_REV_OPEN_FRAMES) >= 200u) && ((ECU_REV_OPEN_FRAMES) <= 2000u), prm_ECU_REV_OPEN_FRAMES);
AZOS_STATIC_ASSERT(((ECU_REV_SW_FRAMES) >= 20u) && ((ECU_REV_SW_FRAMES) <= 400u), prm_ECU_REV_SW_FRAMES);
AZOS_STATIC_ASSERT(((ECU_REV_SKIP_MAX) >= 15u) && ((ECU_REV_SKIP_MAX) <= 15u), prm_ECU_REV_SKIP_MAX);
AZOS_STATIC_ASSERT(((ECU_CRANK_FRAMES) >= 1u) && ((ECU_CRANK_FRAMES) <= 10000u), prm_ECU_CRANK_FRAMES);
AZOS_STATIC_ASSERT(((ECU_LIGHTOFF_FRAMES) >= 1u) && ((ECU_LIGHTOFF_FRAMES) <= 10000u), prm_ECU_LIGHTOFF_FRAMES);
AZOS_STATIC_ASSERT(((ECU_HUNG_FRAMES) >= 1u) && ((ECU_HUNG_FRAMES) <= 10000u), prm_ECU_HUNG_FRAMES);
AZOS_STATIC_ASSERT(((ECU_START_FRAMES) >= 1u) && ((ECU_START_FRAMES) <= 20000u), prm_ECU_START_FRAMES);
AZOS_STATIC_ASSERT(((ECU_MOTOR_FRAMES) >= 1u) && ((ECU_MOTOR_FRAMES) <= 10000u), prm_ECU_MOTOR_FRAMES);
AZOS_STATIC_ASSERT(((ECU_FAIL_FRAMES) >= 1u) && ((ECU_FAIL_FRAMES) <= 400u), prm_ECU_FAIL_FRAMES);
AZOS_STATIC_ASSERT(((ECU_RELIGHT_FRAMES) >= 1u) && ((ECU_RELIGHT_FRAMES) <= 10000u), prm_ECU_RELIGHT_FRAMES);
AZOS_STATIC_ASSERT(((ECU_OEI_DROOP_FRAMES) >= 1u) && ((ECU_OEI_DROOP_FRAMES) <= 1000u), prm_ECU_OEI_DROOP_FRAMES);
AZOS_STATIC_ASSERT(((ECU_N2_TRIP_FRAMES) >= 1u) && ((ECU_N2_TRIP_FRAMES) <= 10u), prm_ECU_N2_TRIP_FRAMES);

#endif /* ECU_PARAMS_H */
