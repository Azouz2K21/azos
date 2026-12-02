/* TEMPORARY hand-written header: replaced by the one generated from params/vision.ini. */
#ifndef VIS_PARAMS_H
#define VIS_PARAMS_H

#include "azos/azos_types.h"
#include "hal_vision_params.h"

/* Pictures */
#define VIS_W 480u
#define VIS_H 270u
#define VIS_PIX (VIS_W * VIS_H)
#define VIS_HW 240u
#define VIS_HH 135u
#define VIS_HPIX (VIS_HW * VIS_HH)
#define VIS_AXES 3u
#define VIS_F_PX 500.0f
#define VIS_CX 239.5f
#define VIS_CY 134.5f
#define VIS_HALF 0.5f
#define VIS_TWO 2.0f

/* Rectification table */
#define VIS_LUT_FRAC_BITS 7u
#define VIS_LUT_POS_SHIFT 14u
#define VIS_LUT_ONE 128u
#define VIS_LUT_MASK 127u
#define VIS_LUT_NONE 0xFFFFFFFFu
#define VIS_LUT_ROUND 8192u
#define VIS_GREY 128u
#define VIS_BASE_MIN 0.1f
#define VIS_ROT_EPS 1.0e-9f
#define VIS_RECT_MIN 64u

/* Prefilter */
#define VIS_PRE_CAP 31
#define VIS_SOBEL_MID 2
#define VIS_HALF_TAPS_ROUND 2u
#define VIS_HALF_SHIFT 2u
#define VIS_HALF_STEP 2u

/* Matching */
#define VIS_WIN_R 4u
#define VIS_LEVELS 3u
#define VIS_ND_MAX 18u
#define VIS_QW 120u
#define VIS_QH 67u
#define VIS_QPIX (VIS_QW * VIS_QH)
#define VIS_SUB 16
#define VIS_SUB_HALF 8
#define VIS_COST_INF 0x7FFF
#define VIS_TEX_MIN 324
#define VIS_SNR_NUM 3
#define VIS_SNR_DEN 2
#define VIS_UNIQ_NUM 18
#define VIS_UNIQ_DEN 10
#define VIS_LR_MAX 1
#define VIS_DISP_NONE (-1)

/* Ground removal and the table of level columns and disparities */
#define VIS_UW 640u
#define VIS_UC 319.5f
#define VIS_BINS 72u
#define VIS_BIN_SEGS 3u
#define VIS_BIN_START { 0, 128, 384 }
#define VIS_BIN_SHIFT { 2u, 4u, 5u }
#define VIS_BIN_FIRST { 0, 32, 48 }
#define VIS_BIN_SIGMA { 0.12f, 0.25f, 0.5f }
#define VIS_CF_MIN 0.3f
#define VIS_D_MIN16 19
#define VIS_GND_BASE_M 3.0f
#define VIS_GND_SLOPE 0.03f
#define VIS_GND_DERR_PX 0.35f
#define VIS_UP_MAX_M 60.0f
#define VIS_Z_MIN_M 8.0f
#define VIS_SLOPE_ONE 8192.0f
#define VIS_ROW_NONE 0xFFFFu
#define VIS_CELL_COUNT_MAX 2000u
#define VIS_CELL_MIN 6u
#define VIS_RES_BINS 32u
#define VIS_RES_LSB_PX 0.25f
#define VIS_RES_SPAN_PX 4.0f
#define VIS_RES_DG_MIN 1.5f
#define VIS_HITS_MAX 4u

/* Geodesy and numbers */
#define VIS_GEO_CODE_RAD 1.46291808e-9f
#define VIS_GEO_B 6356752.3f
#define VIS_GEO_E2 0.00669437999f
#define VIS_GEO_COS_MIN 0.01f
#define VIS_GEO_CODE_LIMIT 2.0e9f
#define VIS_PI 3.14159265f
#define VIS_BIG 1.0e9f
#define VIS_PERCENT 100u

/* Obstacle map */
#define VIS_MAP_N 512u
#define VIS_MAP_SHIFT 9u
#define VIS_MAP_MASK 511u
#define VIS_MAP_HALF 256u
#define VIS_MAP_CELLS (VIS_MAP_N * VIS_MAP_N)
#define VIS_MAP_CELL_M 4.0f
#define VIS_MAP_CLEAR_ROWS 64u
#define VIS_MAP_JUMP 64
#define VIS_MAP_JOIN 2u
#define VIS_EV_HIT 40u
#define VIS_EV_MAX 240u
#define VIS_EV_CONF 120u
#define VIS_EV_KEEP 60u
#define VIS_EV_FADE 10u
#define VIS_BAND_MAX_M 40.0f
#define VIS_BAND_STEP_M 2.0f
#define VIS_ALT_LSB_M 0.25f
#define VIS_TOP_PULL 4
#define VIS_FREE_RANGE_M 300.0f
#define VIS_EV_CLEAR 40u
#define VIS_EV_SLOW 8u
#define VIS_FADE_K 1.0f
#define VIS_FADE_MARGIN_M 4.0f
#define VIS_LABELS_MAX 512u
#define VIS_OBJ_MAX 8u
#define VIS_BOX_ANGLES 12u
#define VIS_CELLS_MAX 65535u
#define VIS_ID_MAX 255u
#define VIS_ID_GATE_M 12.0f
#define VIS_OPEN_ROWS 24u

/* Work of one release (rows or columns) */
#define VIS_SAMPLE_STEP 7u
#define VIS_SIG_MUL 31u
#define VIS_Q_RECT 30u
#define VIS_Q_PRE 68u
#define VIS_Q_MATCH { 6u, 6u, 17u }
#define VIS_Q_SIGHT 160u
#define VIS_Q_MAP 128u

/* Pyramid levels: full, half, quarter */
#define VIS_LV_ND { 8u, 14u, 18u }
#define VIS_LV_DMIN { 0, 6, 24 }

#endif /* VIS_PARAMS_H */
