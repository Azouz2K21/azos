/**
 * @file bus_icd.h
 * @brief Message catalogue of the avionics buses (docs/icd/avionics-buses.md) as tables shared by
 *        the HAL and the simulator's device models: every ARINC 429 label a lane receives or
 *        sends, and every CAN message on the lane's three CAN buses (CAN-A actuator bus, CAN-B
 *        engine and airframe bus, CAN-E engine bus to the engine control units,
 *        docs/icd/engine-bus.md), with format, scaling, rate and bus. The worst-case load of each
 *        bus is computed from the same tables: bus_a429_load_pct (each ARINC 429 receiver),
 *        bus_can_load_pct (CAN-A, CAN-B, CAN-E) and bus_ccdl_load_pct (each lane's CCDL
 *        transmitter).
 *
 * Requirements: HLR-HAL-020, HLR-HAL-022, HLR-HAL-024, HLR-HAL-060, HLR-HAL-066.
 */
#ifndef HAL_BUS_ICD_H
#define HAL_BUS_ICD_H

#include "azos/azos_types.h"

#include "bus_params.h"
#include "hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/** ARINC 429 catalogue entries. */
enum {
    BA_PITCH = 0, BA_ROLL, BA_THDG,                                    /* AHRS */
    BA_PALT, BA_CAS, BA_ALTR, BA_PT, BA_PS, BA_TAT, BA_PHEAT, BA_THEAT, /* air data */
    BA_RALT,                                                           /* radar altimeter */
    BA_GLAT, BA_GLATF, BA_GLON, BA_GLONF, BA_GALT, BA_GVNS, BA_GVEW, BA_GVZ, BA_MVAR, BA_UTC, /* GNSS */
    BA_MAINT,                                                          /* FCC output, wrap-around */
    BA_N
};

/** One ARINC 429 label. */
typedef struct {
    azos_u8 ch;            /**< Receiver (BP_A429_CH_*). */
    azos_u8 label;         /**< Label (octal in the source). */
    azos_u8 fmt;           /**< BP_A429_FMT_*. */
    azos_u8 sig;           /**< BNR significant bits; BCD digits; discrete or fine field width. */
    azos_u8 lsb;           /**< Discrete or fine field: first integer bit. */
    azos_u8 sdi;           /**< 1 when bits 8-9 carry the installation (SDI), 0 when they carry data. */
    azos_f32 res;          /**< BNR resolution in the unit. */
    azos_u32 period_us;    /**< Transmit interval, us. */
    const azos_char *name; /**< Name. */
    const azos_char *unit; /**< Unit of the value. */
} bus_a429_def_t;

/** CAN catalogue entries (each with BP-defined instances). */
enum {
    BC_ACT_CMD = 0, BC_ACT_STS1, BC_ACT_STS2,                          /* CAN-A */
    BC_ENG_CMD, BC_ENG_DAT1, BC_ENG_DAT2, BC_ENG_DAT3, BC_DRV1, BC_DRV2, BC_DRV3, BC_FUEL1, BC_FUEL2,
    BC_ELEC_V, BC_ELEC_A, BC_ELEC_SOC, BC_ELEC_ST, BC_ROUTE, BC_OBST,  /* CAN-B */
    BC_ECU_SUP, BC_ECU_STS1, BC_ECU_STS2,                              /* CAN-E */
    BC_N
};

/** Received CAN message indices (catalogue order, instances consecutive). */
enum {
    BR_ACT_STS1 = 0,
    BR_ACT_STS2 = BR_ACT_STS1 + HAL_ACTS,
    BR_ENG_DAT1 = BR_ACT_STS2 + HAL_ACTS,
    BR_ENG_DAT2 = BR_ENG_DAT1 + HAL_ENGINES,
    BR_ENG_DAT3 = BR_ENG_DAT2 + HAL_ENGINES,
    BR_DRV1 = BR_ENG_DAT3 + HAL_ENGINES,
    BR_DRV2, BR_DRV3, BR_FUEL1, BR_FUEL2,
    BR_ELEC_V,
    BR_ELEC_A = BR_ELEC_V + BP_ELEC_V_COUNT,
    BR_ELEC_SOC = BR_ELEC_A + BP_ELEC_A_COUNT,
    BR_ELEC_ST, BR_ROUTE, BR_OBST,
    BR_ECU_STS1,
    BR_ECU_STS2 = BR_ECU_STS1 + BP_ECU_CHANNELS,
    BR_N = BR_ECU_STS2 + BP_ECU_CHANNELS
};

/** Sent CAN message indices. */
enum {
    BT_ACT_CMD = 0,
    BT_ENG_CMD = BT_ACT_CMD + HAL_ACTS,
    BT_ECU_SUP = BT_ENG_CMD + HAL_ENGINES,
    BT_N = BT_ECU_SUP + HAL_ENGINES
};

/** One 16-bit field of a CAN message. */
typedef struct {
    azos_u8 sgn;           /**< 1: two's complement; 0: unsigned. */
    azos_f32 lsb;          /**< Value of one count, in the unit. */
    const azos_char *name; /**< Name. */
    const azos_char *unit; /**< Unit. */
} bus_can_field_t;

/** One CAN message (all instances). */
typedef struct {
    azos_u16 doc;        /**< ARINC 825 data object code of instance 0. */
    azos_u8 count;       /**< Instances (DOC + instance). */
    azos_u8 fid;         /**< Function code of the sender. */
    azos_u8 dlc;         /**< Data length. */
    azos_u8 rx;          /**< 1: received by the FCC; 0: sent by the FCC. */
    azos_u8 first;       /**< Index of instance 0 in the received or sent list. */
    azos_u32 period_us;  /**< Transmit interval, us. */
    azos_u8 nf;          /**< 16-bit fields at bytes 2-3, 4-5, 6-7. */
    bus_can_field_t f[BP_CAN_FIELDS_MAX]; /**< Fields. */
    const azos_char *name; /**< Name. */
    azos_u8 bus;           /**< Bus: BP_CAN_A, BP_CAN_B or BP_CAN_E. */
} bus_can_def_t;

extern const bus_a429_def_t bus_a429_defs[BA_N];
extern const bus_can_def_t bus_can_defs[BC_N];

azos_u8 bus_a429_find(azos_u8 ch, azos_u8 label);
azos_u32 bus_a429_timeout_us(azos_u8 idx);
azos_u32 bus_a429_bnr_word(azos_u8 idx, azos_f32 value, azos_u8 sdi, azos_u8 ssm);
azos_f32 bus_a429_bnr(azos_u8 idx, azos_u32 w);
azos_u32 bus_can_id(azos_u8 def, azos_u8 inst, azos_u8 lane);
azos_u16 bus_can_data_id(azos_u8 def, azos_u8 inst, azos_u8 lane);
azos_bool bus_can_lookup(azos_u32 id, azos_u8 *def, azos_u8 *inst);
azos_u32 bus_can_timeout_us(azos_u8 def);
void bus_can_pack(azos_u8 def, const azos_f32 *v, azos_u8 flags, azos_u8 *data);
void bus_can_unpack(azos_u8 def, const azos_u8 *data, azos_f32 *v);
azos_u32 bus_can_bps(azos_u8 bus);
azos_f32 bus_can_load_pct(azos_u8 bus);
azos_u32 bus_a429_bps(azos_u8 ch);
azos_f32 bus_a429_load_pct(azos_u8 ch);
azos_f32 bus_ccdl_load_pct(const azos_u16 *len, azos_u8 n, azos_u32 period_us);

#ifdef __cplusplus
}
#endif

#endif /* HAL_BUS_ICD_H */
