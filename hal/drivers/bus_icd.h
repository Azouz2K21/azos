/**
 * @file bus_icd.h
 * @brief Message catalogue of the avionics buses (docs/icd/avionics-buses.md) as tables shared by
 *        the HAL and the simulator's device models: every ARINC 429 label a lane receives or
 *        sends, and every CAN message on the lane's two CAN buses (CAN-A actuator bus, CAN-B
 *        engine and airframe bus), with format, scaling, rate and bus. The worst-case load of each
 *        bus is computed from the same tables: bus_a429_load_pct (each ARINC 429 receiver),
 *        bus_can_load_pct (CAN-A, CAN-B) and bus_ccdl_load_pct (each lane's CCDL transmitter).
 *
 * Requirements: HLR-HAL-020, HLR-HAL-022, HLR-HAL-024, HLR-HAL-060, HLR-HAL-066.
 */
#ifndef HAL_BUS_ICD_H
#define HAL_BUS_ICD_H

#include <stdbool.h>
#include <stdint.h>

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
    BA_GLAT, BA_GLATF, BA_GLON, BA_GLONF, BA_GALT, BA_GVNS, BA_GVEW, BA_GVZ, BA_UTC, /* GNSS */
    BA_MAINT,                                                          /* FCC output, wrap-around */
    BA_N
};

/** One ARINC 429 label. */
typedef struct {
    uint8_t ch;          /**< Receiver (BP_A429_CH_*). */
    uint8_t label;       /**< Label (octal in the source). */
    uint8_t fmt;         /**< BP_A429_FMT_*. */
    uint8_t sig;         /**< BNR significant bits; BCD digits; discrete or fine field width. */
    uint8_t lsb;         /**< Discrete or fine field: first integer bit. */
    uint8_t sdi;         /**< 1 when bits 8-9 carry the installation (SDI), 0 when they carry data. */
    float res;           /**< BNR resolution in the unit. */
    uint32_t period_us;  /**< Transmit interval, us. */
    const char *name;    /**< Name. */
    const char *unit;    /**< Unit of the value. */
} bus_a429_def_t;

/** CAN catalogue entries (each with BP-defined instances). */
enum {
    BC_ACT_CMD = 0, BC_ACT_STS1, BC_ACT_STS2,                          /* CAN-A */
    BC_ENG_CMD, BC_ENG_DAT1, BC_ENG_DAT2, BC_ENG_DAT3, BC_DRV1, BC_DRV2, BC_DRV3, BC_FUEL1, BC_FUEL2,
    BC_ROUTE,                                                          /* CAN-B */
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
    BR_DRV2, BR_DRV3, BR_FUEL1, BR_FUEL2, BR_ROUTE, BR_N
};

/** Sent CAN message indices. */
enum { BT_ACT_CMD = 0, BT_ENG_CMD = BT_ACT_CMD + HAL_ACTS, BT_N = BT_ENG_CMD + HAL_ENGINES };

/** One 16-bit field of a CAN message. */
typedef struct {
    uint8_t sgn;        /**< 1: two's complement; 0: unsigned. */
    float lsb;          /**< Value of one count, in the unit. */
    const char *name;   /**< Name. */
    const char *unit;   /**< Unit. */
} bus_can_field_t;

/** One CAN message (all instances). */
typedef struct {
    uint16_t doc;        /**< ARINC 825 data object code of instance 0. */
    uint8_t count;       /**< Instances (DOC + instance). */
    uint8_t fid;         /**< Function code of the sender. */
    uint8_t dlc;         /**< Data length. */
    uint8_t rx;          /**< 1: received by the FCC; 0: sent by the FCC. */
    uint8_t first;       /**< Index of instance 0 in the received or sent list. */
    uint32_t period_us;  /**< Transmit interval, us. */
    uint8_t nf;          /**< 16-bit fields at bytes 2-3, 4-5, 6-7. */
    bus_can_field_t f[BP_CAN_FIELDS_MAX]; /**< Fields. */
    const char *name;    /**< Name. */
    azos_u8 bus;         /**< Bus: BP_CAN_A or BP_CAN_B. */
} bus_can_def_t;

extern const bus_a429_def_t bus_a429_defs[BA_N];
extern const bus_can_def_t bus_can_defs[BC_N];

uint8_t bus_a429_find(uint8_t ch, uint8_t label);
uint32_t bus_a429_timeout_us(uint8_t idx);
uint32_t bus_a429_bnr_word(uint8_t idx, float value, uint8_t sdi, uint8_t ssm);
float bus_a429_bnr(uint8_t idx, uint32_t w);
uint32_t bus_can_id(uint8_t def, uint8_t inst, uint8_t lane);
uint16_t bus_can_data_id(uint8_t def, uint8_t inst, uint8_t lane);
bool bus_can_lookup(uint32_t id, uint8_t *def, uint8_t *inst);
uint32_t bus_can_timeout_us(uint8_t def);
void bus_can_pack(uint8_t def, const float *v, uint8_t flags, uint8_t *data);
void bus_can_unpack(uint8_t def, const uint8_t *data, float *v);
azos_u32 bus_can_bps(azos_u8 bus);
azos_f32 bus_can_load_pct(azos_u8 bus);
azos_u32 bus_a429_bps(azos_u8 ch);
azos_f32 bus_a429_load_pct(azos_u8 ch);
azos_f32 bus_ccdl_load_pct(const azos_u16 *len, azos_u8 n, azos_u32 period_us);

#ifdef __cplusplus
}
#endif

#endif /* HAL_BUS_ICD_H */
