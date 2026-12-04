/* GENERATED from params/kernel_faults.ini by tools/gen_params.py - do not edit. */
/**
 * @file azos_fault_params.h
 * @brief Parameters of azos_faults.h (constants that are not catalogue entries).
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/kernel_faults.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-KERNEL-FAULTS-001 azos_fault_params.h shall define each parameter of
 *      params/kernel_faults.ini with the value and type written there, and the compilation shall
 *      stop when an integer parameter is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef AZOS_FAULT_PARAMS_H
#define AZOS_FAULT_PARAMS_H

#include "azos/azos_types.h"

/**
 * First code of the HAL catalogue; codes below belong to the kernel.
 *
 * Source: design: fault-catalogue.md (kernel range 0x0001-0x0FFF).
 */
#define AZOS_FAULT_HAL_FIRST 0x1000u

/**
 * First code of the flight software catalogue.
 *
 * Source: design: fault-catalogue.md (FCS codes written as 0x2000 + code).
 */
#define AZOS_FAULT_APP_FIRST 0x2000u

/**
 * Last code of the flight software catalogue.
 *
 * Source: design: fault-catalogue.md (FCS codes 1-24575 at 0x2000 + code).
 */
#define AZOS_FAULT_APP_LAST 0x7FFFu

/**
 * Severity given to a fault whose code is in no catalogue.
 *
 * A code that no catalogue knows is treated as serious until it is catalogued; not from a safety
 * assessment. Source: assumed. Status: assumed.
 */
#define AZOS_FAULT_UNKNOWN_SEV AZOS_SEV_WARNING

/**
 * Code of an error reported through azos_hm_report: this plus the error class.
 *
 * Source: definition: first code of the reported-error block of faults/kernel.ini
 * (AZOS_FLT_REPORTED_BUDGET, 0x0080).
 */
#define AZOS_FLT_REPORTED_FIRST 0x0080u

/**
 * Detail flag of a memory fault: the refused access was a write.
 *
 * Source: design: fault-catalogue.md (memory faults: region, +0x100 for a write).
 */
#define AZOS_FLT_DETAIL_WRITE 0x100u

/**
 * Detail flag of a CBIT stack fault: a guard word, not a process, failed.
 *
 * Source: design: fault-catalogue.md (CBIT stack fault: guard word lost, 0x100+).
 */
#define AZOS_FLT_DETAIL_GUARD 0x100u

/**
 * Region detail of a memory fault when no region is involved.
 *
 * A region index that no configuration has. Source: assumed. Status: assumed.
 */
#define AZOS_FLT_NO_REGION 0xFFu

/* ---- Fault source field: lane (4 bits), partition (4 bits), process (8 bits) ----------------- */

/**
 * Bit position of the lane (module) number in a fault source, bit.
 *
 * Source: icd: ground-station-protocol.md (src = lane << 12 | partition << 8 | process).
 */
#define AZOS_SRC_LANE_SHIFT 12u

/**
 * Bit position of the partition in a fault source, bit.
 *
 * Source: icd: ground-station-protocol.md (src = lane << 12 | partition << 8 | process).
 */
#define AZOS_SRC_PART_SHIFT 8u

/**
 * Mask of the lane and partition parts of a fault source, after the shift.
 *
 * Source: icd: ground-station-protocol.md (src = lane << 12 | partition << 8 | process).
 */
#define AZOS_SRC_NIBBLE 0x0Fu

/**
 * Mask of the process part of a fault source, mask.
 *
 * Source: icd: ground-station-protocol.md (src = lane << 12 | partition << 8 | process; process
 * 255: none).
 */
#define AZOS_SRC_PROC_MASK 0xFFu

/**
 * Partition part of a fault source when no partition was running.
 *
 * Source: icd: ground-station-protocol.md (partition 15: the module).
 */
#define AZOS_SRC_NO_PART 0x0Fu

/**
 * Largest lane (module) number.
 *
 * Source: definition: largest value of the 4-bit lane field of a fault source.
 */
#define AZOS_MAX_MODULE_ID 15u

/* ---- Fault record encoding (non-volatile memory and record CRC) ------------------------------ */

/**
 * Encoded record, little-endian, 26 bytes:, bytes.
 *
 * | Bytes | Field                                  |
 * |-------|----------------------------------------|
 * | 0-7   | time, us since power-up                |
 * | 8-9   | code                                   |
 * | 10    | severity                               |
 * | 11    | 0 (reserved)                           |
 * | 12-13 | source                                 |
 * | 14-15 | file ID                                |
 * | 16-17 | CRC-16 of the function name            |
 * | 18-19 | line                                   |
 * | 20-23 | detail                                 |
 * | 24-25 | CRC-16 of bytes 0-23 (the record CRC)  |
 *
 * Source: design: field order of LLR-AZOS-FLT-005, packed, with the sizes time 8, code 2, severity
 * 1, zero 1, source 2, file 2, function 2, line 2, detail 4, CRC 2 bytes. Status: imported.
 */
#define AZOS_FAULT_REC_BYTES 26u

/**
 * Bytes of an encoded record covered by its CRC, bytes.
 *
 * Source: design: CRC over the record before the CRC, LLR-AZOS-FLT-007. Status: imported.
 */
#define AZOS_FAULT_REC_CRC_BYTES 24u

/**
 * Byte offsets of the encoded record fields.
 *
 * Source: design: field order of LLR-AZOS-FLT-005, packed, with the sizes time 8, code 2, severity
 * 1, zero 1, source 2, file 2, function 2, line 2, detail 4, CRC 2 bytes. Status: imported.
 */
#define AZOS_FAULT_REC_TIME 0u

/**
 * Byte offsets of the encoded record fields.
 *
 * Source: design: field order of LLR-AZOS-FLT-005, packed, with the sizes time 8, code 2, severity
 * 1, zero 1, source 2, file 2, function 2, line 2, detail 4, CRC 2 bytes. Status: imported.
 */
#define AZOS_FAULT_REC_CODE 8u

/**
 * Byte offsets of the encoded record fields.
 *
 * Source: design: field order of LLR-AZOS-FLT-005, packed, with the sizes time 8, code 2, severity
 * 1, zero 1, source 2, file 2, function 2, line 2, detail 4, CRC 2 bytes. Status: imported.
 */
#define AZOS_FAULT_REC_SEV 10u

/**
 * Byte offsets of the encoded record fields.
 *
 * Source: design: field order of LLR-AZOS-FLT-005, packed, with the sizes time 8, code 2, severity
 * 1, zero 1, source 2, file 2, function 2, line 2, detail 4, CRC 2 bytes. Status: imported.
 */
#define AZOS_FAULT_REC_RESERVED 11u

/**
 * Byte offsets of the encoded record fields.
 *
 * Source: design: field order of LLR-AZOS-FLT-005, packed, with the sizes time 8, code 2, severity
 * 1, zero 1, source 2, file 2, function 2, line 2, detail 4, CRC 2 bytes. Status: imported.
 */
#define AZOS_FAULT_REC_SOURCE 12u

/**
 * Byte offsets of the encoded record fields.
 *
 * Source: design: field order of LLR-AZOS-FLT-005, packed, with the sizes time 8, code 2, severity
 * 1, zero 1, source 2, file 2, function 2, line 2, detail 4, CRC 2 bytes. Status: imported.
 */
#define AZOS_FAULT_REC_FILE 14u

/**
 * Byte offsets of the encoded record fields.
 *
 * Source: design: field order of LLR-AZOS-FLT-005, packed, with the sizes time 8, code 2, severity
 * 1, zero 1, source 2, file 2, function 2, line 2, detail 4, CRC 2 bytes. Status: imported.
 */
#define AZOS_FAULT_REC_FUNC 16u

/**
 * Byte offsets of the encoded record fields.
 *
 * Source: design: field order of LLR-AZOS-FLT-005, packed, with the sizes time 8, code 2, severity
 * 1, zero 1, source 2, file 2, function 2, line 2, detail 4, CRC 2 bytes. Status: imported.
 */
#define AZOS_FAULT_REC_LINE 18u

/**
 * Byte offsets of the encoded record fields.
 *
 * Source: design: field order of LLR-AZOS-FLT-005, packed, with the sizes time 8, code 2, severity
 * 1, zero 1, source 2, file 2, function 2, line 2, detail 4, CRC 2 bytes. Status: imported.
 */
#define AZOS_FAULT_REC_DETAIL 20u

/**
 * Byte offsets of the encoded record fields.
 *
 * Source: design: field order of LLR-AZOS-FLT-005, packed, with the sizes time 8, code 2, severity
 * 1, zero 1, source 2, file 2, function 2, line 2, detail 4, CRC 2 bytes and LLR-AZOS-FLT-007.
 * Status: imported.
 */
#define AZOS_FAULT_REC_CRC 24u

/**
 * Header of the fault log in non-volatile memory, little-endian, 16 bytes: magic (0-3), format
 * (4-5), depth in records (6-7), records ever written (8-11), 0 (12-13), CRC-16 of bytes 0-13
 * (14-15), bytes.
 *
 * The records follow it as a ring of `depth` slots. Source: design: field order of
 * LLR-AZOS-FLT-030, packed, with the sizes magic 4, format 2, depth 2, records written 4, zero 2,
 * CRC 2 bytes. Status: imported.
 */
#define AZOS_FAULT_NVM_HDR_BYTES 16u

/**
 * Header of the fault log in non-volatile memory, little-endian, 16 bytes: magic (0-3), format
 * (4-5), depth in records (6-7), records ever written (8-11), 0 (12-13), CRC-16 of bytes 0-13
 * (14-15).
 *
 * The records follow it as a ring of `depth` slots. Source: design: field order of
 * LLR-AZOS-FLT-030, packed, with the sizes magic 4, format 2, depth 2, records written 4, zero 2,
 * CRC 2 bytes. Status: imported.
 */
#define AZOS_FAULT_NVM_HDR_MAGIC 0u

/**
 * Header of the fault log in non-volatile memory, little-endian, 16 bytes: magic (0-3), format
 * (4-5), depth in records (6-7), records ever written (8-11), 0 (12-13), CRC-16 of bytes 0-13
 * (14-15).
 *
 * The records follow it as a ring of `depth` slots. Source: design: field order of
 * LLR-AZOS-FLT-030, packed, with the sizes magic 4, format 2, depth 2, records written 4, zero 2,
 * CRC 2 bytes. Status: imported.
 */
#define AZOS_FAULT_NVM_HDR_FORMAT 4u

/**
 * Header of the fault log in non-volatile memory, little-endian, 16 bytes: magic (0-3), format
 * (4-5), depth in records (6-7), records ever written (8-11), 0 (12-13), CRC-16 of bytes 0-13
 * (14-15).
 *
 * The records follow it as a ring of `depth` slots. Source: design: field order of
 * LLR-AZOS-FLT-030, packed, with the sizes magic 4, format 2, depth 2, records written 4, zero 2,
 * CRC 2 bytes. Status: imported.
 */
#define AZOS_FAULT_NVM_HDR_DEPTH 6u

/**
 * Header of the fault log in non-volatile memory, little-endian, 16 bytes: magic (0-3), format
 * (4-5), depth in records (6-7), records ever written (8-11), 0 (12-13), CRC-16 of bytes 0-13
 * (14-15).
 *
 * The records follow it as a ring of `depth` slots. Source: design: field order of
 * LLR-AZOS-FLT-030, packed, with the sizes magic 4, format 2, depth 2, records written 4, zero 2,
 * CRC 2 bytes. Status: imported.
 */
#define AZOS_FAULT_NVM_HDR_WRITTEN 8u

/**
 * Header of the fault log in non-volatile memory, little-endian, 16 bytes: magic (0-3), format
 * (4-5), depth in records (6-7), records ever written (8-11), 0 (12-13), CRC-16 of bytes 0-13
 * (14-15).
 *
 * The records follow it as a ring of `depth` slots. Source: design: field order of
 * LLR-AZOS-FLT-030, packed, with the sizes magic 4, format 2, depth 2, records written 4, zero 2,
 * CRC 2 bytes. Status: imported.
 */
#define AZOS_FAULT_NVM_HDR_RESERVED 12u

/**
 * Header of the fault log in non-volatile memory, little-endian, 16 bytes: magic (0-3), format
 * (4-5), depth in records (6-7), records ever written (8-11), 0 (12-13), CRC-16 of bytes 0-13
 * (14-15).
 *
 * The records follow it as a ring of `depth` slots. Source: design: field order of
 * LLR-AZOS-FLT-030, packed, with the sizes magic 4, format 2, depth 2, records written 4, zero 2,
 * CRC 2 bytes. Status: imported.
 */
#define AZOS_FAULT_NVM_HDR_CRC 14u

/**
 * Magic number of the header.
 *
 * "AZFK": AZOS fault log, kernel. Source: definition: "AZFK" in ASCII, little-endian.
 */
#define AZOS_FAULT_NVM_MAGIC 0x4B465A41u

/**
 * Format of the non-volatile fault log.
 *
 * Source: definition: first format of the AZOS NVM fault log (LLR-AZOS-FLT-030).
 */
#define AZOS_FAULT_NVM_FORMAT 1u

/**
 * CRC-16/CCITT-FALSE: polynomial 0x1021, initial value 0xFFFF, no reflection, no final XOR.
 *
 * Source: standard: CRC catalogue CRC-16/IBM-3740 (CRC-16/CCITT-FALSE: init 0xFFFF, check 0x29B1).
 * Status: imported.
 */
#define AZOS_CRC16_INIT 0xFFFFu

/**
 * CRC-16/CCITT-FALSE: polynomial 0x1021, initial value 0xFFFF, no reflection, no final XOR.
 *
 * Source: standard: CRC catalogue CRC-16/IBM-3740 (CRC-16/CCITT-FALSE: poly 0x1021). Status:
 * imported.
 */
#define AZOS_CRC16_POLY 0x1021u

/**
 * Longest function name covered by the name CRC, characters, count.
 *
 * Source: analysis: longer than the longest function name of the airborne code (29 characters,
 * azos_partition_apply_restarts).
 */
#define AZOS_FAULT_NAME_MAX 64u

#endif /* AZOS_FAULT_PARAMS_H */
