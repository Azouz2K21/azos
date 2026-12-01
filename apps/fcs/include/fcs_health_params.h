/* GENERATED from params/fcs_health.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_health_params.h
 * @brief Parameters of partition P2: the FCS fault record (fcs_fault_log.h) and the continuous BIT
 *        monitors (fcs_health.c).
 *
 * Units are those of the signals the monitors read: bar, V, % of nominal rotor speed, ms.
 *
 * Domain: airborne, DAL B. Every value, its unit, range and source is defined in params/fcs_health.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-HLT-001 fcs_health_params.h shall define each parameter of params/fcs_health.ini
 *      with the value and type written there, and the compilation shall stop when an integer
 *      parameter is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_HEALTH_PARAMS_H
#define FCS_HEALTH_PARAMS_H

#include "azos/azos_types.h"

/* ---- FCS fault record (fcs_fault_log.h) ------------------------------------------------------ */

/**
 * Weight of the fault code in the detail of an FLT_FAULT_CLEARED record.
 *
 * The fault's own detail takes the byte below it: fcs_fault_entry_t.detail is 8 bits (AZOS_U8_MAX +
 * 1). Valid range 256 .. 256. Source: definition: faults/fcs.ini FLT_FAULT_CLEARED.
 */
#define FLR_DETAIL_SCALE 256u

/**
 * Weight of the occurrence count in the detail of an FLT_FAULT_CLEARED record.
 *
 * The code takes the 15 bits above the detail byte: FCS codes are 1 .. 24575 (faults/fcs.ini
 * code_max), below 32768. Valid range 8388608 .. 8388608. Source: definition: faults/fcs.ini
 * FLT_FAULT_CLEARED.
 */
#define FLR_OCC_SCALE (FLR_DETAIL_SCALE * 32768u)

/**
 * Largest occurrence count written in an FLT_FAULT_CLEARED record (the count saturates there),
 * count.
 *
 * 255 * FLR_OCC_SCALE + FLR_OCC_SCALE - 1 = 2^31 - 1: the detail stays a positive azos_s32. Valid
 * range 255 .. 255 count. Source: definition: faults/fcs.ini FLT_FAULT_CLEARED.
 */
#define FLR_OCC_MAX 255u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((FLR_DETAIL_SCALE) >= 256u) && ((FLR_DETAIL_SCALE) <= 256u), prm_FLR_DETAIL_SCALE);
AZOS_STATIC_ASSERT(((FLR_OCC_SCALE) >= 8388608u) && ((FLR_OCC_SCALE) <= 8388608u), prm_FLR_OCC_SCALE);
AZOS_STATIC_ASSERT(((FLR_OCC_MAX) >= 255u) && ((FLR_OCC_MAX) <= 255u), prm_FLR_OCC_MAX);

#endif /* FCS_HEALTH_PARAMS_H */
