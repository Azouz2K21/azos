/**
 * @file vis_icd.h
 * @brief Sensed-obstacle report of the vision computer: the one serialisation, CRC and check of
 *        hal_vis_report_t (docs/icd/avionics-buses.md section 12), used by the vision computer
 *        (apps/vision, the sender), by the lanes' HAL (the receivers) and by the simulator's
 *        monitor of the link.
 *
 * Serialised report: version (1), message counter (4), picture counter (4), exposure time (4),
 * age (2), status (1), obstacle count (1), then per obstacle its identity, confidence, flags and
 * age (1 each), latitude and longitude codes (4 each), half length, half width, heading and top
 * (4 each), then the CRC-32 (4) of every byte before it (hal_crc32, ISO-HDLC); integers least
 * significant byte first, floats as their IEEE-754 bit patterns. Pad bytes and unused entries are
 * not sent. Constants: hal_vision_params.h (HAL_VIS_RPT_*). Requirements: HLR-HAL-100,
 * HLR-HAL-101.
 */
#ifndef HAL_VIS_ICD_H
#define HAL_VIS_ICD_H

#include "azos/azos_types.h"
#include "hal_vis_report.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Result of checking a report. */
typedef enum {
    VIS_ICD_OK = 0,    /**< Accepted. */
    VIS_ICD_E_LENGTH,  /**< Fewer bytes than a header, or not the length the obstacle count gives. */
    VIS_ICD_E_VERSION, /**< Layout version is not HAL_VIS_RPT_VERSION. */
    VIS_ICD_E_COUNT,   /**< More than HAL_VIS_OBST_MAX obstacles. */
    VIS_ICD_E_CRC,     /**< The CRC-32 does not match the fields. */
    VIS_ICD_E_ID,      /**< Identity 0, or two obstacles with the same identity. */
    VIS_ICD_E_POS,     /**< Latitude beyond the poles. */
    VIS_ICD_E_SIZE,    /**< Half length or half width not finite, not above 0 or above HAL_VIS_SIZE_MAX. */
    VIS_ICD_E_HDG,     /**< Heading not finite or not in 0 to below HAL_VIS_HDG_MAX. */
    VIS_ICD_E_TOP,     /**< Top not finite or outside HAL_VIS_TOP_MIN to HAL_VIS_TOP_MAX. */
    VIS_ICD_E_CONF     /**< Confidence above 100 percent or an unknown flag bit. */
} vis_icd_result_t;

azos_u16 vis_icd_len(azos_u8 n);
azos_u16 vis_icd_encode(const hal_vis_report_t *r, azos_u8 *buf, azos_u16 size);
azos_u32 vis_icd_crc(const hal_vis_report_t *r);
vis_icd_result_t vis_icd_check(const hal_vis_report_t *r, azos_u8 *bad);
vis_icd_result_t vis_icd_decode(const azos_u8 *buf, azos_u16 len, hal_vis_report_t *out, azos_u8 *bad);

#ifdef __cplusplus
}
#endif

#endif /* HAL_VIS_ICD_H */
