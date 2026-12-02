/**
 * @file obst_icd.h
 * @brief Obstacle list of the mission data loader: the one serialisation, CRC and check of
 *        hal_obstacles_t (docs/icd/avionics-buses.md section 3, obstacle segments), used by the
 *        HAL of the flight computer (hal_sitl_bus.c, which assembles the list from its CAN-B
 *        segments), by the simulated mission data loader (sim/devices/dev_can.c) and by the flight
 *        software.
 *
 * Serialised list: upload number (4), obstacle count (1), then per obstacle its kind (1), north,
 * east, half length, half width, heading, bottom and top (4 each) and group (1), then the CRC-32
 * (4) of every byte before it (hal_crc32, ISO-HDLC); integers least significant byte first, floats
 * as their IEEE-754 bit patterns. Pad bytes and unused entries are not sent. Constants:
 * bus_params.h (BP_OBST_*). Requirements: HLR-HAL-068, HLR-HAL-069.
 */
#ifndef HAL_OBST_ICD_H
#define HAL_OBST_ICD_H

#include "azos/azos_types.h"
#include "bus_params.h"
#include "hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Result of checking an obstacle list; the value is the check field of BP_FLT_CAN_OBST_VALUE. */
typedef enum {
    OBST_ICD_OK = 0,   /**< Accepted. */
    OBST_ICD_E_COUNT,  /**< More than HAL_OBST_MAX obstacles. */
    OBST_ICD_E_CRC,    /**< The CRC-32 does not match the fields. */
    OBST_ICD_E_KIND,   /**< Unknown kind (not HAL_OBST_*). */
    OBST_ICD_E_POS,    /**< Centre not finite or farther than BP_OBST_POS_MAX north or east. */
    OBST_ICD_E_SIZE,   /**< Half length or half width not above 0 or above BP_OBST_SIZE_MAX. */
    OBST_ICD_E_HDG,    /**< Heading not in 0 to below 360 deg. */
    OBST_ICD_E_HEIGHT, /**< Bottom below BP_OBST_ALT_MIN, top above BP_OBST_ALT_MAX, or top not above bottom. */
    OBST_ICD_E_LENGTH  /**< The bytes given are fewer than the list announces. */
} obst_icd_result_t;

azos_u16 obst_icd_len(azos_u8 n);
azos_u16 obst_icd_encode(const hal_obstacles_t *o, azos_u8 *buf, azos_u16 size);
azos_u32 obst_icd_crc(const hal_obstacles_t *o);
obst_icd_result_t obst_icd_check(const hal_obstacles_t *o, azos_u8 *bad);
obst_icd_result_t obst_icd_decode(const azos_u8 *buf, azos_u16 len, hal_obstacles_t *out, azos_u8 *bad);

#ifdef __cplusplus
}
#endif

#endif /* HAL_OBST_ICD_H */
