/* GENERATED from params/hal_vision.ini by tools/gen_params.py - do not edit. */
/**
 * @file hal_vision_params.h
 * @brief Constants of the vision computer's hardware abstraction (hal_vision.h) and of the
 *        sensed-obstacle report it sends to the lanes (hal_vis_report.h, vis_icd.h).
 *
 * Report layout: docs/icd/avionics-buses.md section 12. Vision computer:
 * docs/design/vision.md.
 *
 * Domain: airborne, DAL B. Every value, its unit, range and source is defined in params/hal_vision.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-HAL-VIS-001 hal_vision_params.h shall define each parameter of params/hal_vision.ini
 *      with the value and type written there, and the compilation shall stop when an integer
 *      parameter is outside its min .. max range.
 * @trace HLR-HAL-100
 */
#ifndef HAL_VISION_PARAMS_H
#define HAL_VISION_PARAMS_H

#include "azos/azos_types.h"

/* ---- Vision computer hardware ---------------------------------------------------------------- */

/**
 * Cameras of the pair, count.
 *
 * Valid range 2 .. 2 count. Source: definition.
 */
#define HAL_VIS_EYES 2u

/**
 * Components of a vector in space, count.
 *
 * Valid range 3 .. 3 count. Source: definition.
 */
#define HAL_VIS_AXES 3u

/**
 * Navigation sources the vision computer receives, count.
 *
 * Installations 1 and 2 (docs/design/vision.md section 2). Valid range 1 .. 2 count. Source:
 * design: HLR-VIS-004.
 */
#define HAL_VIS_NAV_SOURCES 2u

/**
 * Width of a camera picture, px.
 *
 * Valid range 64 .. 4096 px. Source: icd: camera pair (docs/design/camera.md).
 */
#define HAL_VIS_W 480u

/**
 * Height of a camera picture, px.
 *
 * Valid range 64 .. 4096 px. Source: icd: camera pair (docs/design/camera.md).
 */
#define HAL_VIS_H 270u

/* ---- Obstacle lidar (docs/design/night-sensing.md) ------------------------------------------- */

/**
 * Beams across a lidar scan (columns), count.
 *
 * Valid range 8 .. 1024 count. Source: icd: obstacle lidar (docs/design/night-sensing.md section
 * 4). Status: assumed.
 */
#define HAL_VIS_LID_COLS 160u

/**
 * Beams down a lidar scan (rows), count.
 *
 * Valid range 8 .. 1024 count. Source: icd: obstacle lidar (docs/design/night-sensing.md section
 * 4). Status: assumed.
 */
#define HAL_VIS_LID_ROWS 96u

/**
 * Beams of a lidar scan, count.
 *
 * Valid range 64 .. 1048576 count. Source: definition.
 */
#define HAL_VIS_LID_BEAMS (HAL_VIS_LID_COLS * HAL_VIS_LID_ROWS)

/**
 * Range of one count of an echo's range word (a 16-bit word spans 3276 m), m.
 *
 * Valid range 0.001 .. 1.0 m. Source: icd: obstacle lidar (docs/design/night-sensing.md section 4).
 * Status: assumed.
 */
#define HAL_VIS_LID_LSB_M 0.05f

/**
 * Strength code of an echo per dB above the detection threshold, 1/dB.
 *
 * Valid range 1.0 .. 16.0 1/dB. Source: icd: obstacle lidar (docs/design/night-sensing.md section
 * 4). Status: assumed.
 */
#define HAL_VIS_LID_AMP_PER_DB 4.0f

/**
 * Strength code of a saturated echo, code.
 *
 * Valid range 1 .. 255 code. Source: icd: obstacle lidar (docs/design/night-sensing.md section 4).
 * Status: assumed.
 */
#define HAL_VIS_LID_AMP_SAT 255u

/* ---- Sensed-obstacle report (avionics-buses.md section 12) ----------------------------------- */

/**
 * Obstacles in one report, count.
 *
 * The nearest 8: 245 bytes, 2.7 ms at 1 Mbit/s. Valid range 1 .. 8 count. Source: icd:
 * avionics-buses.md section 12.
 */
#define HAL_VIS_OBST_MAX 8u

/**
 * Layout version of the report (2: status bit 7 is the obstacle lidar's, HAL_VIS_ST_LIDAR; a
 * version-1 report is refused).
 *
 * Valid range 1 .. 255. Source: icd: avionics-buses.md section 12.
 */
#define HAL_VIS_RPT_VERSION 2u

/**
 * Serialised header: version, message counter, frame counter, exposure, age, status, count, bytes.
 *
 * Valid range 17 .. 17 bytes. Source: icd: avionics-buses.md section 12.
 */
#define HAL_VIS_RPT_HDR_BYTES 17u

/**
 * Serialised obstacle: identity, confidence, flags, age, latitude, longitude, half length, half
 * width, heading, top, bytes.
 *
 * Valid range 28 .. 28 bytes. Source: icd: avionics-buses.md section 12.
 */
#define HAL_VIS_RPT_REC_BYTES 28u

/**
 * Serialised CRC-32, bytes.
 *
 * Valid range 4 .. 4 bytes. Source: icd: avionics-buses.md section 12.
 */
#define HAL_VIS_RPT_CRC_BYTES 4u

/**
 * Offset of the obstacle count in the serialised header, bytes.
 *
 * Valid range 16 .. 16 bytes. Source: icd: avionics-buses.md section 12.
 */
#define HAL_VIS_RPT_N_BYTE 16u

/**
 * Longest serialised report (245 bytes), bytes.
 *
 * Fits one HDLC frame's 256 bytes of information. Valid range 21 .. 256 bytes. Source: definition.
 */
#define HAL_VIS_RPT_MAX_BYTES (HAL_VIS_RPT_HDR_BYTES + (HAL_VIS_OBST_MAX * HAL_VIS_RPT_REC_BYTES) + HAL_VIS_RPT_CRC_BYTES)

/**
 * Latitude code of the poles (90 deg = 2^30 codes of pi / 2^31 rad).
 *
 * Valid range 1073741824 .. 1073741824. Source: definition: hal_geo_t.
 */
#define HAL_VIS_LAT_MAX 1073741824

/**
 * Largest half length or half width of a sensed obstacle, m.
 *
 * The map is 2048 m square: no box is longer than that. Valid range 1.0 .. 10000.0 m. Source: icd:
 * avionics-buses.md section 12.
 */
#define HAL_VIS_SIZE_MAX 1500.0f

/**
 * Heading of the length axis: from 0 to below this (a box is the same turned by 180 deg), deg.
 *
 * Valid range 180.0 .. 180.0 deg. Source: icd: avionics-buses.md section 12.
 */
#define HAL_VIS_HDG_MAX 180.0f

/**
 * Lowest top of a sensed obstacle above mean sea level, m.
 *
 * As the uploaded obstacles (HLR-HAL-069). Valid range -1000.0 .. -1000.0 m. Source: icd:
 * avionics-buses.md section 12.
 */
#define HAL_VIS_TOP_MIN (-1000.0f)

/**
 * Highest top of a sensed obstacle above mean sea level, m.
 *
 * As the uploaded obstacles (HLR-HAL-069). Valid range 10000.0 .. 10000.0 m. Source: icd:
 * avionics-buses.md section 12.
 */
#define HAL_VIS_TOP_MAX 10000.0f

/**
 * Largest confidence, %.
 *
 * Valid range 100 .. 100 %. Source: definition.
 */
#define HAL_VIS_CONF_MAX 100u

/**
 * HDLC address of the vision computer's frames.
 *
 * Apart from the lanes' 0xA0 to 0xA2. Source: icd: avionics-buses.md section 12.
 */
#define HAL_VIS_LINK_ADDR 0xB0u

/**
 * HDLC channel of the report.
 *
 * Source: icd: avionics-buses.md section 12.
 */
#define HAL_VIS_LINK_CH 0u

/**
 * Bit rate of the vision computer's RS-422 link to each lane, bit/s.
 *
 * A report of 245 bytes (about 500 on the wire at worst with stuffing) takes 5 ms of the 25 ms
 * period. Valid range 9600 .. 10000000 bit/s. Source: icd: avionics-buses.md section 12.
 */
#define HAL_VIS_LINK_BPS 1000000u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((HAL_VIS_EYES) >= 2u) && ((HAL_VIS_EYES) <= 2u), prm_HAL_VIS_EYES);
AZOS_STATIC_ASSERT(((HAL_VIS_AXES) >= 3u) && ((HAL_VIS_AXES) <= 3u), prm_HAL_VIS_AXES);
AZOS_STATIC_ASSERT(((HAL_VIS_NAV_SOURCES) >= 1u) && ((HAL_VIS_NAV_SOURCES) <= 2u), prm_HAL_VIS_NAV_SOURCES);
AZOS_STATIC_ASSERT(((HAL_VIS_W) >= 64u) && ((HAL_VIS_W) <= 4096u), prm_HAL_VIS_W);
AZOS_STATIC_ASSERT(((HAL_VIS_H) >= 64u) && ((HAL_VIS_H) <= 4096u), prm_HAL_VIS_H);
AZOS_STATIC_ASSERT(((HAL_VIS_LID_COLS) >= 8u) && ((HAL_VIS_LID_COLS) <= 1024u), prm_HAL_VIS_LID_COLS);
AZOS_STATIC_ASSERT(((HAL_VIS_LID_ROWS) >= 8u) && ((HAL_VIS_LID_ROWS) <= 1024u), prm_HAL_VIS_LID_ROWS);
AZOS_STATIC_ASSERT(((HAL_VIS_LID_BEAMS) >= 64u) && ((HAL_VIS_LID_BEAMS) <= 1048576u), prm_HAL_VIS_LID_BEAMS);
AZOS_STATIC_ASSERT((HAL_VIS_LID_AMP_SAT) >= 1u, prm_HAL_VIS_LID_AMP_SAT);
AZOS_STATIC_ASSERT(((HAL_VIS_OBST_MAX) >= 1u) && ((HAL_VIS_OBST_MAX) <= 8u), prm_HAL_VIS_OBST_MAX);
AZOS_STATIC_ASSERT((HAL_VIS_RPT_VERSION) >= 1u, prm_HAL_VIS_RPT_VERSION);
AZOS_STATIC_ASSERT(((HAL_VIS_RPT_HDR_BYTES) >= 17u) && ((HAL_VIS_RPT_HDR_BYTES) <= 17u), prm_HAL_VIS_RPT_HDR_BYTES);
AZOS_STATIC_ASSERT(((HAL_VIS_RPT_REC_BYTES) >= 28u) && ((HAL_VIS_RPT_REC_BYTES) <= 28u), prm_HAL_VIS_RPT_REC_BYTES);
AZOS_STATIC_ASSERT(((HAL_VIS_RPT_CRC_BYTES) >= 4u) && ((HAL_VIS_RPT_CRC_BYTES) <= 4u), prm_HAL_VIS_RPT_CRC_BYTES);
AZOS_STATIC_ASSERT(((HAL_VIS_RPT_N_BYTE) >= 16u) && ((HAL_VIS_RPT_N_BYTE) <= 16u), prm_HAL_VIS_RPT_N_BYTE);
AZOS_STATIC_ASSERT(((HAL_VIS_RPT_MAX_BYTES) >= 21u) && ((HAL_VIS_RPT_MAX_BYTES) <= 256u), prm_HAL_VIS_RPT_MAX_BYTES);
AZOS_STATIC_ASSERT(((HAL_VIS_LAT_MAX) >= 1073741824) && ((HAL_VIS_LAT_MAX) <= 1073741824), prm_HAL_VIS_LAT_MAX);
AZOS_STATIC_ASSERT(((HAL_VIS_CONF_MAX) >= 100u) && ((HAL_VIS_CONF_MAX) <= 100u), prm_HAL_VIS_CONF_MAX);
AZOS_STATIC_ASSERT(((HAL_VIS_LINK_BPS) >= 9600u) && ((HAL_VIS_LINK_BPS) <= 10000000u), prm_HAL_VIS_LINK_BPS);

#endif /* HAL_VISION_PARAMS_H */
