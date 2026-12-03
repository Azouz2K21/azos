/* GENERATED from params/vision.ini by tools/gen_params.py - do not edit. */
/**
 * @file vis_params.h
 * @brief Constants of the vision computer's application (apps/vision): rectification, stereo
 *        matching, ground removal, the obstacle map, the picture checks, the work of one release,
 *        the schedule, the navigation at the exposure and the report.
 *
 * Design, reasons for the values and measured performance: docs/design/vision.md.
 *
 * Domain: airborne, DAL C. Every value, its unit, range and source is defined in params/vision.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-VIS-001 vis_params.h shall define each parameter of params/vision.ini with the value
 *      and type written there, and the compilation shall stop when an integer parameter is outside
 *      its min .. max range.
 * @trace HLR-VIS-001
 */
#ifndef VIS_PARAMS_H
#define VIS_PARAMS_H

#include "azos/azos_types.h"
#include "hal_vision_params.h"

/* ---- Pictures -------------------------------------------------------------------------------- */

/**
 * Width of a rectified picture, px.
 *
 * The camera's picture size (CAM_W): the rectified picture keeps every pixel's detail. Valid range
 * 64 .. 4096 px. Source: definition.
 */
#define VIS_W 480u

/**
 * Height of a rectified picture, px.
 *
 * The camera's picture size (CAM_H). Valid range 64 .. 4096 px. Source: definition.
 */
#define VIS_H 270u

/**
 * Pixels of a picture, count.
 *
 * Valid range 4096 .. 16777216 count. Source: definition.
 */
#define VIS_PIX (VIS_W * VIS_H)

/**
 * Width of the half-size pictures (VIS_W / 2), px.
 *
 * Valid range 32 .. 2048 px. Source: definition.
 */
#define VIS_HW 240u

/**
 * Height of the half-size pictures (VIS_H / 2), px.
 *
 * Valid range 32 .. 2048 px. Source: definition.
 */
#define VIS_HH 135u

/**
 * Pixels of a half-size picture, count.
 *
 * Valid range 1024 .. 4194304 count. Source: definition.
 */
#define VIS_HPIX (VIS_HW * VIS_HH)

/**
 * Components of a vector in space, count.
 *
 * Valid range 3 .. 3 count. Source: definition.
 */
#define VIS_AXES 3u

/**
 * Focal length of the rectified pictures, px.
 *
 * The cameras' nominal focal length (CAM_F_PX): every pixel of the middle of the picture keeps its
 * size; a pixel is 0.115 deg. Valid range 50.0 .. 10000.0 px. Source: design:
 * docs/design/vision.md.
 */
#define VIS_F_PX 500.0f

/**
 * Principal point x of the rectified pictures: the middle of the picture, px.
 *
 * Pixel centres at whole numbers: the middle of 480 columns. Valid range 0.0 .. 4096.0 px. Source:
 * definition.
 */
#define VIS_CX 239.5f

/**
 * Principal point y of the rectified pictures: the middle of the picture, px.
 *
 * The middle of 270 rows. Valid range 0.0 .. 4096.0 px. Source: definition.
 */
#define VIS_CY 134.5f

/**
 * One half: rounding to the nearest and the middle of a cell.
 *
 * Valid range 0.5 .. 0.5. Source: definition.
 */
#define VIS_HALF 0.5f

/**
 * Two: factor of the tangential terms of the lens model (hal_vis_calib_t).
 *
 * Valid range 2.0 .. 2.0. Source: definition.
 */
#define VIS_TWO 2.0f

/* ---- Rectification table --------------------------------------------------------------------- */

/**
 * Bits of each interpolation fraction in a table entry, bits.
 *
 * 1/128 px: below the noise of the matcher's 1/16 px; two fractions and a pixel index of 17 bits
 * fit 32 bits. Valid range 1 .. 8 bits. Source: design: docs/design/vision.md.
 */
#define VIS_LUT_FRAC_BITS 7u

/**
 * Shift of the source pixel index in a table entry, and of the interpolated value (2 x
 * VIS_LUT_FRAC_BITS), bits.
 *
 * Valid range 2 .. 16 bits. Source: definition.
 */
#define VIS_LUT_POS_SHIFT 14u

/**
 * One whole pixel in units of the fractions (2^VIS_LUT_FRAC_BITS).
 *
 * Valid range 2 .. 256. Source: definition.
 */
#define VIS_LUT_ONE 128u

/**
 * Mask of one fraction (VIS_LUT_ONE - 1).
 *
 * Valid range 1 .. 255. Source: definition.
 */
#define VIS_LUT_MASK 127u

/**
 * Table entry of a rectified pixel that has no four source pixels round it.
 *
 * Source: definition.
 */
#define VIS_LUT_NONE 0xFFFFFFFFu

/**
 * Half of the product of two fractions' units (2^(VIS_LUT_POS_SHIFT - 1)): rounds the interpolation
 * to the nearest.
 *
 * Valid range 0 .. 65536. Source: definition.
 */
#define VIS_LUT_ROUND 8192u

/**
 * Grey level of a rectified pixel without a source pixel, DN.
 *
 * Mid-grey: no edge in the prefilter at the border of the picture, so the matcher finds no false
 * texture there. Valid range 0 .. 255 DN. Source: design: docs/design/vision.md.
 */
#define VIS_GREY 128u

/**
 * Smallest distance between the two optical centres accepted from the calibrations, m.
 *
 * The baseline is 2.0 m (CAM_BASELINE_M); 0.1 m only refuses a memory that gives both cameras the
 * same place. Valid range 0.01 .. 10.0 m. Source: design: docs/design/vision.md.
 */
#define VIS_BASE_MIN 0.1f

/**
 * Rotation angle below which a rotation vector is taken as none, rad.
 *
 * Avoids the division by the angle; far below a pixel (2.3e-3 rad). Valid range 0.0 .. 0.001 rad.
 * Source: definition.
 */
#define VIS_ROT_EPS 1.0e-9f

/**
 * Smallest width and height of the area where both rectified pictures are complete, px.
 *
 * With the lens and mounting tolerances the area is about 470 x 260 px; below 64 px the calibration
 * cannot be the camera pair's. Valid range 16 .. 4096 px. Source: design: docs/design/vision.md.
 */
#define VIS_RECT_MIN 64u

/* ---- Prefilter and smaller pictures ---------------------------------------------------------- */

/**
 * Largest horizontal gradient of the prefilter, either sign; the prefiltered value is the gradient
 * plus VIS_PRE_CAP, DN.
 *
 * Clipping the gradient makes the sum of absolute differences robust to the brightness differences
 * of the two cameras (exposure, vignetting) and fits a byte. Valid range 1 .. 127 DN. Source:
 * design: docs/design/vision.md.
 */
#define VIS_PRE_CAP 31

/**
 * Weight of the middle row of the Sobel kernel.
 *
 * Valid range 2 .. 2. Source: definition.
 */
#define VIS_SOBEL_MID 2

/**
 * Half of the four pixels averaged to make a half-size pixel: rounds the mean.
 *
 * Valid range 2 .. 2. Source: definition.
 */
#define VIS_HALF_TAPS_ROUND 2u

/**
 * Shift that divides the sum of four pixels by four, bits.
 *
 * Valid range 2 .. 2 bits. Source: definition.
 */
#define VIS_HALF_SHIFT 2u

/**
 * Size ratio of two pyramid levels.
 *
 * Valid range 2 .. 2. Source: definition.
 */
#define VIS_HALF_STEP 2u

/* ---- Stereo matching ------------------------------------------------------------------------- */

/**
 * Half size of the matching window: (2 VIS_WIN_R + 1)^2 pixels, px.
 *
 * 9 x 9: large enough for a distinct sum on the obstacles' and the ground's textures, small enough
 * to keep the edges of a building (1.4 m at 700 m a pixel). Valid range 1 .. 8 px. Source: design:
 * docs/design/vision.md.
 */
#define VIS_WIN_R 4u

/**
 * Picture sizes matched: full, half and quarter, count.
 *
 * The full size alone would need 68 disparities for the nearest obstacles (15 m); the smaller sizes
 * cover the near ones at a quarter of the work. Valid range 1 .. 3 count. Source: design:
 * docs/design/vision.md.
 */
#define VIS_LEVELS 3u

/**
 * Most disparities searched at one size, count.
 *
 * The largest of VIS_LV_ND. Valid range 2 .. 64 count. Source: definition.
 */
#define VIS_ND_MAX 18u

/**
 * Width of the quarter-size pictures (VIS_HW / 2), px.
 *
 * Valid range 16 .. 1024 px. Source: definition.
 */
#define VIS_QW 120u

/**
 * Height of the quarter-size pictures (VIS_HH / 2), px.
 *
 * Valid range 16 .. 1024 px. Source: definition.
 */
#define VIS_QH 67u

/**
 * Pixels of a quarter-size picture, count.
 *
 * Valid range 256 .. 1048576 count. Source: definition.
 */
#define VIS_QPIX (VIS_QW * VIS_QH)

/**
 * Sub-pixel steps of a disparity: disparities are kept in 1/16 px, 1/px.
 *
 * The equiangular fit is good to about 0.1 px on these textures; 1/16 px keeps it without rounding
 * loss. Valid range 2 .. 64 1/px. Source: design: docs/design/vision.md.
 */
#define VIS_SUB 16

/**
 * Half a pixel in sub-pixel steps: the largest correction of the fit, 1/px.
 *
 * Valid range 1 .. 32 1/px. Source: definition.
 */
#define VIS_SUB_HALF 8

/**
 * Window cost of a disparity not searched.
 *
 * The largest 16-bit cost. Valid range 0 .. 32767. Source: definition.
 */
#define VIS_COST_INF 0x7FFF

/**
 * Smallest texture of a window (sum of absolute prefiltered values) for a match, DN.
 *
 * 4 grey levels of gradient a pixel over the 81 pixels: below it the sensor noise makes the best
 * disparity a guess (sweeps on rendered scenes: docs/design/vision.md section 4). Valid range 0 ..
 * 100000 DN. Source: design: docs/design/vision.md.
 */
#define VIS_TEX_MIN 324

/**
 * Weight of the horizontal gradient in the edge-direction picture: a pixel counts |vertical Sobel|
 * - VIS_HZ_K x |horizontal Sobel|.
 *
 * 2: edges within 27 deg of the horizontal count against the window. On such an edge a vertical
 * misalignment of the two pictures of a tenth of a pixel moves the match along the edge by more
 * than 0.2 px (the aperture problem); the slanted horizon in a turn and the far ground smeared
 * along the rows gave the false detections of the evaluation (section 4). Valid range 1 .. 8.
 * Source: design: docs/design/vision.md.
 */
#define VIS_HZ_K 2

/**
 * Largest sum of the edge-direction picture over a window for a match, DN.
 *
 * 0: a window whose near-horizontal edges outweigh the rest is refused. Isotropic texture sums to
 * about -0.8 of its gradient a pixel, a vertical edge to -2 times its gradient; a horizontal edge
 * through the window to about +18 x 31 (two rows saturated). Valid range -2511 .. 2511 DN. Source:
 * design: docs/design/vision.md.
 */
#define VIS_HZ_MAX 0

/**
 * Numerator of the noise check: a match needs VIS_SNR_DEN x texture at least VIS_SNR_NUM x best
 * cost.
 *
 * The best cost must be well below the texture: 2/3 of it; sweeps on rendered scenes. Valid range 1
 * .. 100. Source: design: docs/design/vision.md.
 */
#define VIS_SNR_NUM 3

/**
 * Denominator of the noise check.
 *
 * Valid range 1 .. 100. Source: design: docs/design/vision.md.
 */
#define VIS_SNR_DEN 2

/**
 * Numerator of the uniqueness check: the second best cost (more than a pixel away) must be above
 * VIS_UNIQ_NUM / VIS_UNIQ_DEN x the best.
 *
 * 1.8: repetitive textures (fields, windows of a building) give several near-equal minima; such
 * pixels give false ranges. Valid range 10 .. 100. Source: design: docs/design/vision.md.
 */
#define VIS_UNIQ_NUM 18

/**
 * Denominator of the uniqueness check.
 *
 * Valid range 1 .. 100. Source: design: docs/design/vision.md.
 */
#define VIS_UNIQ_DEN 10

/**
 * Largest difference between the left and the right picture's best match (left-right check), px.
 *
 * One pixel: an occluded or mismatched pixel points back elsewhere. Valid range 0 .. 4 px. Source:
 * design: docs/design/vision.md.
 */
#define VIS_LR_MAX 1

/**
 * Disparity of a pixel without a match.
 *
 * Valid range -1 .. -1. Source: definition.
 */
#define VIS_DISP_NONE (-1)

/* ---- Ground removal and the table of level columns and disparities --------------------------- */

/**
 * Level columns of the table: directions across the field of view, VIS_F_PX to a unit of tangent,
 * count.
 *
 * 480 columns of the picture with up to 25 deg of roll fit 640. Valid range 64 .. 4096 count.
 * Source: design: docs/design/vision.md.
 */
#define VIS_UW 640u

/**
 * Level column of the straight-ahead direction.
 *
 * The middle of VIS_UW. Valid range 0.0 .. 4096.0. Source: definition.
 */
#define VIS_UC 319.5f

/**
 * Disparity bins of each level column, count.
 *
 * 32 + 16 + 24 bins of the three stretches (VIS_BIN_*). Valid range 8 .. 256 count. Source:
 * definition.
 */
#define VIS_BINS 72u

/**
 * Stretches of the disparity bins, each with its own bin width, count.
 *
 * Valid range 1 .. 8 count. Source: definition.
 */
#define VIS_BIN_SEGS 3u

/**
 * First level disparity of each stretch, 1/VIS_SUB px, 1/px.
 *
 * 0, 8 and 24 px: bins of 1/4 px up to 8 px (far: 125 m and beyond), 1 px up to 24 px, 2 px beyond;
 * a bin keeps the range error of its distance. Valid range 0 .. 4096 1/px. Source: design:
 * docs/design/vision.md.
 */
#define VIS_BIN_START { 0, 128, 384 }

/**
 * Shift of the disparity (1/VIS_SUB px) to its bin in each stretch: bin widths 1/4, 1 and 2 px,
 * bits.
 *
 * Valid range 0 .. 8 bits. Source: design: docs/design/vision.md.
 */
#define VIS_BIN_SHIFT { 2u, 4u, 5u }

/**
 * First bin of each stretch, count.
 *
 * Valid range 0 .. 255 count. Source: definition.
 */
#define VIS_BIN_FIRST { 0, 32, 48 }

/**
 * Disparity sigma of a sighting in each stretch, px.
 *
 * About half a bin, and not below the 0.1 px of the sub-pixel fit (sweeps on rendered scenes).
 * Valid range 0.01 .. 10.0 px. Source: design: docs/design/vision.md.
 */
#define VIS_BIN_SIGMA { 0.12f, 0.25f, 0.5f }

/**
 * Smallest level forward part of a pixel's ray for the table.
 *
 * Rays more than 72 deg off the forward direction (steeply down) do not see obstacles ahead. Valid
 * range 0.0 .. 1.0. Source: design: docs/design/vision.md.
 */
#define VIS_CF_MIN 0.3f

/**
 * Smallest level disparity of a sighting, 1/VIS_SUB px, 1/px.
 *
 * 1.2 px: 850 m; beyond it the range sigma exceeds the distance itself. Valid range 1 .. 64 1/px.
 * Source: design: docs/design/vision.md.
 */
#define VIS_D_MIN16 19

/**
 * Height above the ground under which a pixel is ground, at the aircraft, m.
 *
 * Above grass, crops and the roughness of the terrain grid; an obstacle lower than 3 m is no risk
 * at the heights flown. Valid range 0.0 .. 50.0 m. Source: design: docs/design/vision.md.
 */
#define VIS_GND_BASE_M 3.0f

/**
 * Increase of that height with distance (3 %).
 *
 * The terrain rises and falls under the line of sight: 3 m a 100 m. Valid range 0.0 .. 0.5. Source:
 * design: docs/design/vision.md.
 */
#define VIS_GND_SLOPE 0.03f

/**
 * Disparity error taken into that height: the height error of 0.35 px at the pixel's distance, px.
 *
 * About three times the sub-pixel sigma: the ground at long range is not taken for an obstacle.
 * Valid range 0.0 .. 5.0 px. Source: design: docs/design/vision.md.
 */
#define VIS_GND_DERR_PX 0.35f

/**
 * Height of a sighting's bottom above the ground and above the line of sight of the picture's lower
 * border in its direction beyond which it is refused as floating (fixed part), m.
 *
 * Obstacles stand on the ground: a real one reaches down to its foot or out of the bottom of the
 * picture. A sighting hanging high above both is a mismatch: the far, faint ground near the horizon
 * given a disparity of several pixels (false detections over flat ground in the evaluation,
 * docs/design/vision.md section 5). 10 m: the lowest pixels counted above the ground are already
 * the ground tolerance (VIS_GND_BASE_M + VIS_GND_SLOPE x distance) above it; 5 m refused real
 * obstacles (the evaluation found a building in rain only at 160 m). Valid range 0.0 .. 200.0 m.
 * Source: design: docs/design/vision.md.
 */
#define VIS_FLOAT_BASE_M 10.0f

/**
 * The same, part growing with the sighting's forward distance.
 *
 * As the ground tolerance (VIS_GND_SLOPE): the ground under the line of sight rises and falls by
 * about 3 % of the distance. More would let the phantoms of the far ground just below the horizon
 * through (at 370 m they hang 35 to 45 m up; section 5); a crest that hides more of an obstacle's
 * foot than this is a limit (section 12). Valid range 0.0 .. 1.0. Source: design:
 * docs/design/vision.md.
 */
#define VIS_FLOAT_REL 0.03f

/**
 * Highest point above the aircraft counted, m.
 *
 * Anything higher ahead is a cloud edge or a mismatch in the sky; the climb to avoid it is planned
 * from its top anyway. Valid range 1.0 .. 1000.0 m. Source: design: docs/design/vision.md.
 */
#define VIS_UP_MAX_M 60.0f

/**
 * Nearest forward distance counted (and faded), m.
 *
 * The cameras' near focus and the rotor's reach: closer than this the aircraft is already there.
 * Valid range 0.0 .. 100.0 m. Source: design: docs/design/vision.md.
 */
#define VIS_Z_MIN_M 8.0f

/**
 * Units of a slope (up over forward) code in the table, 1/-.
 *
 * Steps of 1.2e-4: 0.1 m at 800 m. Valid range 1.0 .. 65536.0 1/-. Source: definition.
 */
#define VIS_SLOPE_ONE 8192.0f

/**
 * First row of a cell without pixels.
 *
 * Valid range 0 .. 65535. Source: definition.
 */
#define VIS_ROW_NONE 0xFFFFu

/**
 * Largest pixel count of a cell of the table, count.
 *
 * Keeps the sums in range. Valid range 1 .. 65535 count. Source: definition.
 */
#define VIS_CELL_COUNT_MAX 2000u

/**
 * Smallest number of pixels of a sighting (a run of bins with those next to it), count.
 *
 * A single mismatched window spreads over a few pixels; a 30 m building at 800 m covers 20 columns
 * and several rows. Valid range 1 .. 1000 count. Source: design: docs/design/vision.md.
 */
#define VIS_CELL_MIN 6u

/**
 * Bins of the ground residual histogram (measured less predicted ground disparity), count.
 *
 * Valid range 4 .. 256 count. Source: definition.
 */
#define VIS_RES_BINS 32u

/**
 * Width of a residual bin, px.
 *
 * Valid range 0.01 .. 4.0 px. Source: design: docs/design/vision.md.
 */
#define VIS_RES_LSB_PX 0.25f

/**
 * Residual of the first bin (less than 0): the histogram spans -4 to +4 px, px.
 *
 * Valid range 0.5 .. 64.0 px. Source: design: docs/design/vision.md.
 */
#define VIS_RES_SPAN_PX 4.0f

/**
 * Smallest predicted ground disparity whose pixels go into the residual histogram, px.
 *
 * Ground nearer than 670 m: where the prediction is good to a fraction of a pixel. Valid range 0.0
 * .. 64.0 px. Source: design: docs/design/vision.md.
 */
#define VIS_RES_DG_MIN 1.5f

/**
 * Most sightings taken from one level column, nearest first, count.
 *
 * A building in front of a hill, a mast in front of a building: more than four in one direction do
 * not change the plan. Valid range 1 .. 16 count. Source: design: docs/design/vision.md.
 */
#define VIS_HITS_MAX 4u

/* ---- Geodesy and numbers --------------------------------------------------------------------- */

/**
 * Angle of one position code (pi / 2^31), rad.
 *
 * Valid range 1e-10 .. 1e-08 rad. Source: definition: hal_geo_t.
 */
#define VIS_GEO_CODE_RAD 1.46291808e-9f

/**
 * Polar semi-minor axis term of the WGS-84 meridian radius: radius of curvature numerator a (1 -
 * e^2), m.
 *
 * Valid range 6000000.0 .. 7000000.0 m. Source: standard: WGS-84.
 */
#define VIS_GEO_B 6356752.3f

/**
 * First eccentricity squared of WGS-84.
 *
 * Valid range 0.0 .. 0.1. Source: standard: WGS-84.
 */
#define VIS_GEO_E2 0.00669437999f

/**
 * Smallest cosine of the latitude used for the east scale.
 *
 * Within 64 km of a pole; avoids a division by 0. Valid range 0.0 .. 1.0. Source: definition.
 */
#define VIS_GEO_COS_MIN 0.01f

/**
 * Largest step of position codes added at once, count.
 *
 * Inside the signed 32-bit range. Valid range 1000000.0 .. 2100000000.0 count. Source: definition.
 */
#define VIS_GEO_CODE_LIMIT 2.0e9f

/**
 * Pi, rad.
 *
 * Valid range 3.14 .. 3.15 rad. Source: definition.
 */
#define VIS_PI 3.14159265f

/**
 * Two pi: one turn, rad.
 *
 * Valid range 6.28 .. 6.29 rad. Source: definition.
 */
#define VIS_TWO_PI 6.28318531f

/**
 * Degrees of one radian, deg.
 *
 * Valid range 57.29 .. 57.3 deg. Source: definition.
 */
#define VIS_DEG_PER_RAD 57.2957795f

/**
 * Start value of the extents of a group of cells (larger than any map), m.
 *
 * Valid range 1000000.0 .. 1e+30 m. Source: definition.
 */
#define VIS_BIG 1.0e9f

/**
 * Percent of a whole, %.
 *
 * Valid range 100 .. 100 %. Source: definition.
 */
#define VIS_PERCENT 100u

/**
 * Microseconds of a millisecond, us.
 *
 * Valid range 1000 .. 1000 us. Source: definition.
 */
#define VIS_US_PER_MS 1000u

/**
 * Microseconds of a second, us.
 *
 * Valid range 1000000.0 .. 1000000.0 us. Source: definition.
 */
#define VIS_US_PER_S 1.0e6f

/* ---- Obstacle map ---------------------------------------------------------------------------- */

/**
 * Cells of the map along north and along east, count.
 *
 * 2048 m square: the farthest sighting (850 m) and the stopping distance behind the aircraft fit
 * with room to spare. Valid range 64 .. 2048 count. Source: design: docs/design/vision.md.
 */
#define VIS_MAP_N 512u

/**
 * Shift of a row number to a cell index (log2 VIS_MAP_N), bits.
 *
 * Valid range 6 .. 11 bits. Source: definition.
 */
#define VIS_MAP_SHIFT 9u

/**
 * Mask of a ring cell number (VIS_MAP_N - 1).
 *
 * Valid range 63 .. 2047. Source: definition.
 */
#define VIS_MAP_MASK 511u

/**
 * Cells from the aircraft to the window's edge (VIS_MAP_N / 2), count.
 *
 * Valid range 32 .. 1024 count. Source: definition.
 */
#define VIS_MAP_HALF 256u

/**
 * Cells of the map, count.
 *
 * Valid range 4096 .. 4194304 count. Source: definition.
 */
#define VIS_MAP_CELLS (VIS_MAP_N * VIS_MAP_N)

/**
 * Side of a map cell, m.
 *
 * A third of the range sigma at 300 m and a few times the position error: finer cells would only
 * smear, coarser ones would merge a gap between buildings. Valid range 0.5 .. 50.0 m. Source:
 * design: docs/design/vision.md.
 */
#define VIS_MAP_CELL_M 4.0f

/**
 * Rows emptied in one release after a reset, count.
 *
 * 32 kB of cells: well inside a release. Valid range 1 .. 512 count. Source: definition.
 */
#define VIS_MAP_CLEAR_ROWS 64u

/**
 * Move of the aircraft between two pictures, in cells, above which the map is reset, count.
 *
 * 256 m in 0.1 s: a jump of the position, not flight; the map no longer fits the ground. Valid
 * range 1 .. 256 count. Source: design: docs/design/vision.md.
 */
#define VIS_MAP_JUMP 64

/**
 * Cells within which two confirmed cells are one obstacle, count.
 *
 * Joins across one empty cell: a building seen in pieces is one obstacle; two 8 m apart stay two.
 * Valid range 1 .. 8 count. Source: design: docs/design/vision.md.
 */
#define VIS_MAP_JOIN 2u

/**
 * Evidence a cell gains when a sighting's line passes it, count.
 *
 * Valid range 1 .. 255 count. Source: design: docs/design/vision.md.
 */
#define VIS_EV_HIT 40u

/**
 * Largest evidence of a cell, count.
 *
 * Six sightings' worth: a cell long seen fades in a few pictures when it is seen through. Valid
 * range 1 .. 255 count. Source: design: docs/design/vision.md.
 */
#define VIS_EV_MAX 240u

/**
 * Evidence of a confirmed cell, count.
 *
 * Three sightings: a mismatch of one or two pictures never confirms. Valid range 1 .. 255 count.
 * Source: design: docs/design/vision.md.
 */
#define VIS_EV_CONF 120u

/**
 * Evidence that keeps a cell confirmed when it was in an obstacle at the last extraction, count.
 *
 * Hysteresis: an obstacle does not break up while its evidence varies. Valid range 1 .. 255 count.
 * Source: design: docs/design/vision.md.
 */
#define VIS_EV_KEEP 60u

/**
 * Evidence lost per picture by a cell in view in a column without sighting, nearer than
 * VIS_FREE_RANGE_M, count.
 *
 * Slow: a column can miss its sighting for a picture or two. Valid range 0 .. 255 count. Source:
 * design: docs/design/vision.md.
 */
#define VIS_EV_FADE 10u

/**
 * Largest half length of the band of cells a sighting marks along its line, m.
 *
 * At long range the sigma is larger; marking more would make one long smear. Valid range 1.0 ..
 * 500.0 m. Source: design: docs/design/vision.md.
 */
#define VIS_BAND_MAX_M 40.0f

/**
 * Step along a sighting's line, m.
 *
 * Half a cell: no cell of the line is jumped over. Valid range 0.5 .. 10.0 m. Source: design:
 * docs/design/vision.md.
 */
#define VIS_BAND_STEP_M 2.0f

/**
 * Unit of a cell's top, m.
 *
 * 16-bit tops from -8192 to 8191 m. Valid range 0.01 .. 10.0 m. Source: definition.
 */
#define VIS_ALT_LSB_M 0.25f

/**
 * Fraction of the way a cell's top moves to a new sighting's (1/VIS_TOP_PULL), count.
 *
 * Smooths the top over pictures. Valid range 1 .. 64 count. Source: design: docs/design/vision.md.
 */
#define VIS_TOP_PULL 4

/**
 * Distance up to which a column without sighting clears what it shows, m.
 *
 * Where nearly every column of the ground is matched. Valid range 10.0 .. 2000.0 m. Source: design:
 * docs/design/vision.md.
 */
#define VIS_FREE_RANGE_M 300.0f

/**
 * Evidence lost per picture by a cell nearer than the column's nearest sighting (seen through),
 * count.
 *
 * As fast as it is gained: what the camera sees through is not there. Valid range 0 .. 255 count.
 * Source: design: docs/design/vision.md.
 */
#define VIS_EV_CLEAR 40u

/**
 * Evidence lost per picture by a cell hidden behind a sighting or beyond VIS_FREE_RANGE_M, count.
 *
 * Very slow: a hidden obstacle stays in the map for 30 pictures (3 s). Valid range 0 .. 255 count.
 * Source: design: docs/design/vision.md.
 */
#define VIS_EV_SLOW 8u

/**
 * Sigmas of the nearest sighting within which a cell is neither seen through nor hidden.
 *
 * Valid range 0.0 .. 10.0. Source: design: docs/design/vision.md.
 */
#define VIS_FADE_K 1.0f

/**
 * Margin added to that band, m.
 *
 * One cell. Valid range 0.0 .. 100.0 m. Source: design: docs/design/vision.md.
 */
#define VIS_FADE_MARGIN_M 4.0f

/**
 * Most group labels of one extraction, count.
 *
 * Valid range 16 .. 65535 count. Source: design: docs/design/vision.md.
 */
#define VIS_LABELS_MAX 512u

/**
 * Most obstacles taken out of the map (the nearest), count.
 *
 * The report holds 8 (HAL_VIS_OBST_MAX). Valid range 1 .. 255 count. Source: design:
 * docs/design/vision.md.
 */
#define VIS_OBJ_MAX 8u

/**
 * Box directions tried for each group: every 15 deg, count.
 *
 * Within 7.5 deg of a building's side: 4 % more area at most. Valid range 1 .. 90 count. Source:
 * design: docs/design/vision.md.
 */
#define VIS_BOX_ANGLES 12u

/**
 * Largest cell count of an obstacle as kept, count.
 *
 * Valid range 1 .. 65535 count. Source: definition.
 */
#define VIS_CELLS_MAX 65535u

/**
 * Largest obstacle identity, count.
 *
 * One byte in the report. Valid range 1 .. 255 count. Source: definition.
 */
#define VIS_ID_MAX 255u

/**
 * Distance beyond the larger half length within which an obstacle keeps the identity of one of the
 * picture before, m.
 *
 * Three cells: the centre of a box moves as its far side is seen. Valid range 0.0 .. 500.0 m.
 * Source: design: docs/design/vision.md.
 */
#define VIS_ID_GATE_M 12.0f

/**
 * Picture rows from the top in which a sighting's top counts as not seen, count.
 *
 * A building cut by the top of the picture is higher than it looks. Valid range 0 .. 270 count.
 * Source: design: docs/design/vision.md.
 */
#define VIS_OPEN_ROWS 24u

/**
 * Largest age of an obstacle (pictures), count.
 *
 * One byte in the report. Valid range 1 .. 255 count. Source: definition.
 */
#define VIS_AGE_MAX 255u

/* ---- Picture checks -------------------------------------------------------------------------- */

/**
 * Step of the pixels sampled for the picture checks, px.
 *
 * Every seventh pixel: 18 500 pixels a picture, a prime step so the samples do not line up with
 * columns. Valid range 1 .. 64 px. Source: design: docs/design/vision.md.
 */
#define VIS_SAMPLE_STEP 7u

/**
 * Multiplier of the signature of the sampled pixels.
 *
 * Odd: every pixel changes the signature; a picture with sensor noise never has the signature of
 * the one before. Valid range 3 .. 65535. Source: design: docs/design/vision.md.
 */
#define VIS_SIG_MUL 31u

/**
 * Smallest spread (standard deviation) of the sampled grey levels of a picture with contrast, DN.
 *
 * A blinded lens or a camera in the dark gives 1-2 DN of noise; the darkest scene the renderer
 * draws at dusk has more than 8 DN (docs/design/vision.md section 8). Valid range 0.0 .. 64.0 DN.
 * Source: design: docs/design/vision.md.
 */
#define VIS_FLAT_DN 3.0f

/**
 * Alignment patches across the picture, count.
 *
 * Valid range 1 .. 32 count. Source: design: docs/design/vision.md.
 */
#define VIS_AL_NX 8u

/**
 * Alignment patches down the picture, count.
 *
 * Valid range 1 .. 16 count. Source: design: docs/design/vision.md.
 */
#define VIS_AL_NY 3u

/**
 * Alignment patches of a picture pair, count.
 *
 * Valid range 1 .. 512 count. Source: definition.
 */
#define VIS_AL_PATCHES (VIS_AL_NX * VIS_AL_NY)

/**
 * Column of the first alignment patch's centre, px.
 *
 * At least VIS_AL_DX + VIS_AL_R from the left edge, so every shifted patch is inside the picture.
 * Valid range 0 .. 4096 px. Source: definition.
 */
#define VIS_AL_X0 48u

/**
 * Columns between alignment patches, px.
 *
 * Patches up to column 412, the last inside with its radius. Valid range 1 .. 4096 px. Source:
 * design: docs/design/vision.md.
 */
#define VIS_AL_XSTEP 52u

/**
 * Row of the first alignment patch's centre, px.
 *
 * At least VIS_AL_DY + VIS_AL_R from the top. Valid range 0 .. 4096 px. Source: design:
 * docs/design/vision.md.
 */
#define VIS_AL_Y0 50u

/**
 * Rows between alignment patches, px.
 *
 * Rows 50, 130 and 210: the horizon, the far and the near ground. Valid range 1 .. 4096 px. Source:
 * design: docs/design/vision.md.
 */
#define VIS_AL_YSTEP 80u

/**
 * Half size of an alignment patch: 9 x 9 pixels, px.
 *
 * The matcher's window size. Valid range 1 .. 16 px. Source: design: docs/design/vision.md.
 */
#define VIS_AL_R 4u

/**
 * Largest disparity searched for an alignment patch, px.
 *
 * Ground 31 m away and farther: nearly all of the picture rows used. Valid range 1 .. 64 px.
 * Source: design: docs/design/vision.md.
 */
#define VIS_AL_DX 32u

/**
 * Rows searched up and down for an alignment patch, px.
 *
 * A camera knocked 0.5 deg (CAM_SHIFT_DEG) is 4.4 rows off: found with room to spare. Valid range 1
 * .. 16 px. Source: design: docs/design/vision.md.
 */
#define VIS_AL_DY 6u

/**
 * Row offset of a patch's best match taken as aligned, px.
 *
 * The calibration and the rectification are good to a few tenths of a pixel; one row covers the
 * patch's texture shifting the best match. Valid range 0 .. 8 px. Source: design:
 * docs/design/vision.md.
 */
#define VIS_AL_TOL 1

/**
 * Smallest sum of absolute differences of neighbouring pixels down the columns of a patch for it to
 * be tested, DN.
 *
 * About 5 grey levels a pixel: a patch without texture across the rows cannot show a row offset.
 * Texture along the rows is not asked for: the ground seen at a low angle has little (its texture
 * is stretched along the rows), and the column offset is left free. Valid range 0 .. 100000 DN.
 * Source: design: docs/design/vision.md.
 */
#define VIS_AL_TEX_MIN 400u

/**
 * Numerator of the alignment margin: an offset patch's best cost is below VIS_AL_GAIN_NUM /
 * VIS_AL_GAIN_DEN of the best in its own row.
 *
 * 0.7: noise alone does not move the best match to another row with such a margin. Valid range 1 ..
 * 100. Source: design: docs/design/vision.md.
 */
#define VIS_AL_GAIN_NUM 7u

/**
 * Denominator of the alignment margin.
 *
 * Valid range 1 .. 100. Source: design: docs/design/vision.md.
 */
#define VIS_AL_GAIN_DEN 10u

/**
 * Fewest tested patches for an alignment verdict, count.
 *
 * A quarter of the patches: fewer (fog, night) give no verdict and the check keeps its state. Valid
 * range 1 .. 512 count. Source: design: docs/design/vision.md.
 */
#define VIS_AL_MIN_TESTED 6u

/* ---- Work of one release --------------------------------------------------------------------- */

/**
 * Rows of both pictures rectified in one release, count.
 *
 * 9 releases a picture, about 0.15 ms each (docs/design/vision.md section 9). Valid range 1 .. 270
 * count. Source: design: docs/design/vision.md.
 */
#define VIS_Q_RECT 30u

/**
 * Rows of both pictures prefiltered, or of disparities placed in the table, in one release, count.
 *
 * 4 releases a picture. Valid range 1 .. 270 count. Source: design: docs/design/vision.md.
 */
#define VIS_Q_PRE 68u

/**
 * Alignment patches checked in one release, count.
 *
 * 6 releases a picture, about 0.2 ms each. Valid range 1 .. 64 count. Source: design:
 * docs/design/vision.md.
 */
#define VIS_Q_ALIGN 4u

/**
 * Rows matched in one release at the full, half and quarter size, count.
 *
 * The full size searches 8 disparities on 480 columns, the half 14 on 240, the quarter 18 on 120:
 * about 0.15 ms a release each. Valid range 1 .. 270 count. Source: design: docs/design/vision.md.
 */
#define VIS_Q_MATCH { 6u, 6u, 17u }

/**
 * Level columns of sightings added to the map in one release, count.
 *
 * 4 releases a picture. Valid range 1 .. 4096 count. Source: design: docs/design/vision.md.
 */
#define VIS_Q_SIGHT 160u

/**
 * Map rows of a map stage in one release, count.
 *
 * 4 releases a stage. Valid range 1 .. 512 count. Source: design: docs/design/vision.md.
 */
#define VIS_Q_MAP 128u

/* ---- Picture sizes --------------------------------------------------------------------------- */

/**
 * Disparities searched at the full, half and quarter size, count.
 *
 * Each size searches 0 to VIS_LV_ND - 1 of its own pixels: in full-size pixels 0-7 (from infinity
 * to 125 m), 0-26 and 0-68 (15 m, the nearest). Valid range 1 .. 64 count. Source: design:
 * docs/design/vision.md.
 */
#define VIS_LV_ND { 8u, 14u, 18u }

/**
 * Smallest full-size disparity for which a match of the full, half and quarter size is kept, px.
 *
 * The coarser size is matched first and kept: the quarter size gives 24-68 px (42-15 m), the half
 * 6-26 px (167-38 m), the full size the rest, each where its resolution is enough. Valid range 0 ..
 * 255 px. Source: design: docs/design/vision.md.
 */
#define VIS_LV_DMIN { 0, 6, 24 }

/* ---- Schedule (vision computer's AZOS configuration) ----------------------------------------- */

/**
 * Tick window of partition SENSE: ticks 0 to 8 of every minor frame.
 *
 * Nine of the ten ticks: the picture work needs most of the processor. Valid range 1 .. 1023.
 * Source: design: HLR-VIS-001.
 */
#define VIS_P0_TICKS 0x01FFu

/**
 * Tick window of partition REPORT: tick 9 of every minor frame.
 *
 * Valid range 1 .. 1023. Source: design: HLR-VIS-001.
 */
#define VIS_P1_TICKS 0x0200u

/**
 * Tick of the input process, tick.
 *
 * First of the window: the step processes then work on what it started. Valid range 0 .. 9 tick.
 * Source: design: HLR-VIS-001.
 */
#define VIS_TICK_INPUT 0u

/**
 * Tick of the first step process; the others follow one tick each, tick.
 *
 * Valid range 0 .. 9 tick. Source: design: HLR-VIS-001.
 */
#define VIS_TICK_STEP_FIRST 1u

/**
 * Step processes (one release of pipeline work each, every minor frame), count.
 *
 * 128 releases in 100 ms; a picture needs at most 115 (HLR-VIS-002). Valid range 1 .. 9 count.
 * Source: design: HLR-VIS-001.
 */
#define VIS_STEPS 8u

/**
 * Tick of the report process, tick.
 *
 * Valid range 0 .. 9 tick. Source: design: HLR-VIS-001.
 */
#define VIS_TICK_REPORT 9u

/**
 * Execution budget of the input process, us.
 *
 * Two pointer reads, two navigation reads and the interpolation: measured below 20 us on the host.
 * Valid range 1 .. 625 us. Source: design: docs/design/vision.md.
 */
#define VIS_BUDGET_INPUT_US 200u

/**
 * Execution budget of a step process, us.
 *
 * The longest release measured on the host is about 0.3 ms (docs/design/vision.md section 9); the
 * tick is 625 us. Valid range 1 .. 625 us. Source: design: docs/design/vision.md.
 */
#define VIS_BUDGET_STEP_US 500u

/**
 * Execution budget of the report process, us.
 *
 * The report, its CRC, its serialisation and three link writes. Valid range 1 .. 625 us. Source:
 * design: docs/design/vision.md.
 */
#define VIS_BUDGET_REPORT_US 200u

/**
 * Stack budget of each process, bytes.
 *
 * As the lanes' processes (LNP_PROC_STACK_BYTES). Valid range 1024 .. 65536 bytes. Source: design:
 * docs/design/vision.md.
 */
#define VIS_STACK_BYTES 8192u

/**
 * Refresh period of the port SENSE to REPORT, us.
 *
 * Two minor frames: written every minor frame, so a message older than two means the input process
 * stopped. Valid range 625 .. 1000000 us. Source: design: docs/design/vision.md.
 */
#define VIS_REFRESH_SENSE_US 12500u

/**
 * Missed critical releases before the module is reset, count.
 *
 * As the lanes (LNP_HM_SEQUENCE_RESET): one is logged, the second resets the unit. Valid range 1 ..
 * 255 count. Source: design: docs/design/vision.md.
 */
#define VIS_HM_SEQUENCE_RESET 2u

/**
 * Application errors before a partition is restarted, count.
 *
 * As the lanes' support partitions (LNP_HM_APPLICATION_RESTART). Valid range 1 .. 255 count.
 * Source: design: docs/design/vision.md.
 */
#define VIS_HM_APPLICATION_RESTART 3u

/**
 * Module identity in the vision computer's fault records.
 *
 * The lanes are 0 to 2: the vision computer's records are told from theirs. Valid range 0 .. 15.
 * Source: definition.
 */
#define VIS_MODULE_ID 3u

/* ---- Navigation at the exposure -------------------------------------------------------------- */

/**
 * Readings of the navigation history, count.
 *
 * 400 ms at one a minor frame: the camera's latency (60 ms) and the wait for the pipeline (up to
 * 100 ms) with room. Valid range 8 .. 255 count. Source: design: docs/design/vision.md.
 */
#define VIS_NAV_RING 64u

/**
 * Time after the newest reading within which an exposure takes it as it is, us.
 *
 * Two minor frames. Valid range 0 .. 1000000 us. Source: design: docs/design/vision.md.
 */
#define VIS_NAV_GAP_US 12500u

/**
 * Longest time a source's position is carried forward with its velocity, us.
 *
 * Five GNSS periods: a source that stops updating its position is not carried far. Valid range 0 ..
 * 10000000 us. Source: design: docs/design/vision.md.
 */
#define VIS_NAV_CARRY_MAX_US 500000u

/**
 * Largest difference of the two sources' roll or pitch (2 deg), rad.
 *
 * Two AHRS agree within 0.5 deg; 2 deg moves the ground 24 m at 700 m: the sources cannot both be
 * right. Valid range 0.001 .. 1.0 rad. Source: design: docs/design/vision.md.
 */
#define VIS_NAV_ATT_TOL_RAD 0.0349f

/**
 * Largest difference of the two sources' headings (3 deg), rad.
 *
 * Magnetic heading errors of two AHRS. Valid range 0.001 .. 1.0 rad. Source: design:
 * docs/design/vision.md.
 */
#define VIS_NAV_HDG_TOL_RAD 0.0524f

/**
 * Largest distance between the two sources' positions, m.
 *
 * Two GNSS agree within 10 m; a source 30 m off puts the obstacles off by as much. Valid range 1.0
 * .. 10000.0 m. Source: design: docs/design/vision.md.
 */
#define VIS_NAV_POS_TOL_M 30.0f

/**
 * Smallest tolerance of the two sources' heights, m.
 *
 * Two radar altimeters over rough ground. Valid range 0.1 .. 1000.0 m. Source: design:
 * docs/design/vision.md.
 */
#define VIS_NAV_HGT_TOL_M 10.0f

/**
 * Tolerance of the heights as a share of the larger one.
 *
 * Radar altimeter accuracy class. Valid range 0.0 .. 1.0. Source: design: docs/design/vision.md.
 */
#define VIS_NAV_HGT_TOL_REL 0.1f

/* ---- Checks and report ----------------------------------------------------------------------- */

/**
 * Time without a new picture after which a camera is lost, us.
 *
 * Three frame periods. Valid range 100000 .. 10000000 us. Source: design: docs/design/vision.md.
 */
#define VIS_CAM_TIMEOUT_US 300000u

/**
 * Bad results in a row that make a camera or the alignment check bad, count.
 *
 * Valid range 1 .. 255 count. Source: design: docs/design/vision.md.
 */
#define VIS_CHK_BAD_N 2u

/**
 * Good results in a row that make it good again, count.
 *
 * One more than to fail it: no flicker. Valid range 1 .. 255 count. Source: design:
 * docs/design/vision.md.
 */
#define VIS_CHK_GOOD_N 3u

/**
 * Scale of the offset patches in the detail of VIS_FLT_ALIGN.
 *
 * Valid range 256 .. 256. Source: definition.
 */
#define VIS_ALIGN_DETAIL_SCALE 256u

/**
 * Detail of VIS_FLT_CALIB when the calibrations were read but refused.
 *
 * Valid range 2 .. 2. Source: definition.
 */
#define VIS_CALIB_REJECTED 2u

/**
 * Oldest exposure of an obstacle list taken as recent, us.
 *
 * A picture is reported about 160 ms after its exposure: 400 ms allows one picture dropped. Valid
 * range 100000 .. 10000000 us. Source: design: docs/design/vision.md.
 */
#define VIS_PACE_MAX_US 400000u

/**
 * Farthest range (to the obstacle's near side) at which an obstacle is reported, m.
 *
 * The distance error grows with the square of the distance: with the matcher's 0.17 px median
 * disparity error, 1 sigma is about 27 m at 400 m and 110 m at 800 m; and beyond 400 m the pixels
 * at the edge of a near obstacle in front of a far one give thin phantoms between the two
 * (docs/design/vision.md section 9). Farther obstacles stay in the map and are reported when
 * nearer. 400 m covers a stop from about 41 m/s (80 kt) at 3 m/s2 with 1.5 s to react. Valid range
 * 100.0 .. 2000.0 m. Source: design: docs/design/vision.md.
 */
#define VIS_RPT_RANGE_MAX_M 400.0f

/**
 * Pictures in a row an obstacle must have kept its identity before it is reported, count.
 *
 * 0.3 s: a mismatch of a picture or two never reaches the lanes (docs/design/vision.md section 7).
 * Valid range 1 .. 255 count. Source: design: docs/design/vision.md.
 */
#define VIS_RPT_AGE_MIN 3u

/* ---- Obstacle lidar and the choice of sensors ------------------------------------------------ */

/**
 * Columns of the lidar's scan whose ground and obstacle echoes are found in one release, count.
 *
 * 3 releases a scan; with the 3 of the sightings a picture with both sensors needs at most 121 of
 * the 128 releases of 100 ms (HLR-VIS-002, HLR-VIS-059). Valid range 1 .. 160 count. Source:
 * design: docs/design/night-sensing.md.
 */
#define VIS_Q_LGND 54u

/**
 * Columns of the lidar's scan whose kept echoes are added to the map in one release, count.
 *
 * 3 releases a scan (VIS_Q_LGND). Valid range 1 .. 160 count. Source: design:
 * docs/design/night-sensing.md.
 */
#define VIS_Q_LSIGHT 54u

/**
 * Smallest beam step a lidar calibration may give, rad.
 *
 * 0.1 deg: the scan would cover under 16 deg; a record giving less is corrupt. Valid range 0.0 ..
 * 0.01 rad. Source: design: docs/design/night-sensing.md.
 */
#define VIS_LID_STEP_MIN 0.0017f

/**
 * Largest beam step a lidar calibration may give, rad.
 *
 * 0.5 deg: the scan would cover 80 deg, wider than the lidar's window. Valid range 0.001 .. 0.05
 * rad. Source: design: docs/design/night-sensing.md.
 */
#define VIS_LID_STEP_MAX 0.0087f

/**
 * Echoes nearer than this are the lidar's own window (dirt, ice, water), not the world, m.
 *
 * The window is 0.3 m from the optical centre; the lidar gives no echo of the world nearer than 3 m
 * (its receiver is blanked while the pulse leaves). Valid range 0.1 .. 3.0 m. Source: design:
 * docs/design/night-sensing.md. Status: assumed.
 */
#define VIS_LID_WINDOW_M 1.0f

/**
 * A beam's first echo is taken as an echo of its own only when it is at least this much nearer than
 * the last, m.
 *
 * Twice the pulse length of the lidar (3 ns, 0.45 m): two echoes nearer together are one surface.
 * Valid range 0.1 .. 10.0 m. Source: design: docs/design/night-sensing.md. Status: assumed.
 */
#define VIS_LID_DUAL_M 1.0f

/**
 * Largest slope from the ground under the aircraft to the first ground echo of a column.
 *
 * Terrain seldom rises more than 15 % on average over the 100 to 400 m to the lowest beam; a
 * building's face seen in the lowest beam is steeper (from 30 m up, one 60 m ahead is hit 14 m up:
 * 23 %). Valid range 0.0 .. 1.0. Source: design: docs/design/night-sensing.md.
 */
#define VIS_LID_GND_FIRST 0.15f

/**
 * Largest slope between a ground echo and the next one up the column.
 *
 * 35 deg: hillsides steeper than this over 10 m are rock faces, which an obstacle system may
 * report; the face of a building is near vertical. Valid range 0.1 .. 3.0. Source: design:
 * docs/design/night-sensing.md.
 */
#define VIS_LID_SLOPE 0.7f

/**
 * Height tolerance of a ground echo against the slope rules, m.
 *
 * Range noise (5 cm) and the beam's footprint on a slope; grass and low brush. Valid range 0.0 ..
 * 10.0 m. Source: design: docs/design/night-sensing.md.
 */
#define VIS_LID_GND_TOL_M 1.0f

/**
 * An echo that is not ground is an obstacle echo when it stands more than this above the column's
 * ground ..., m.
 *
 * Bushes, cars and terrain roughness stay below it (the cameras' ground tolerance is 3 m). Valid
 * range 0.5 .. 20.0 m. Source: design: docs/design/night-sensing.md.
 */
#define VIS_LID_OBST_BASE_M 2.0f

/**
 * ... plus this part of its range.
 *
 * As the cameras' VIS_GND_SLOPE: the ground under the line of sight rises and falls by about 3 % of
 * the distance. Valid range 0.0 .. 0.2. Source: design: docs/design/night-sensing.md.
 */
#define VIS_LID_OBST_REL 0.03f

/**
 * A neighbour agrees with an obstacle echo when it has an obstacle echo this near in range ..., m.
 *
 * A face slanting 60 deg to the beams moves 2 m in range from one beam to the next at 230 m. Valid
 * range 0.1 .. 20.0 m. Source: design: docs/design/night-sensing.md.
 */
#define VIS_LID_NB_BASE_M 2.0f

/**
 * ... plus this part of the range.
 *
 * Grows with the beam's footprint (0.44 % of the range). Valid range 0.0 .. 0.1. Source: design:
 * docs/design/night-sensing.md.
 */
#define VIS_LID_NB_REL 0.01f

/**
 * Range below which an obstacle echo needs VIS_LID_NB_NEAR_N agreeing neighbours (beyond,
 * VIS_LID_NB_FAR_N), m.
 *
 * Rain drops give echoes up to 50 m; a 3 cm wire 60 m away still fills its beam for a quarter and
 * is seen in two beams of its row at least. Valid range 0.0 .. 500.0 m. Source: design:
 * docs/design/night-sensing.md.
 */
#define VIS_LID_NB_NEAR_M 60.0f

/**
 * Agreeing neighbours an obstacle echo nearer than VIS_LID_NB_NEAR_M needs, count.
 *
 * Two drops of heavy rain within 2 m in range in neighbouring beams: about 1 in 10^5 of the beams.
 * Valid range 1 .. 8 count. Source: design: docs/design/night-sensing.md.
 */
#define VIS_LID_NB_NEAR_N 2u

/**
 * Agreeing neighbours a farther obstacle echo needs, count.
 *
 * A wire far away is seen in one row; the beams beside it along the wire agree. Valid range 1 .. 8
 * count. Source: design: docs/design/night-sensing.md.
 */
#define VIS_LID_NB_FAR_N 1u

/**
 * Obstacle echoes nearer than this that are left out are counted as rain, m.
 *
 * Rain drops give echoes from 4 to 50 m (the lidar's near-field overlap). Valid range 0.0 .. 500.0
 * m. Source: design: docs/design/night-sensing.md. Status: assumed.
 */
#define VIS_LID_RAIN_M 50.0f

/**
 * Sigma of a lidar sighting's distance for the map and its fading, m.
 *
 * Range noise is 5 cm; the beam's footprint is 1.7 m at 400 m and the map's cells are 4 m: one or
 * two cells along the line of sight. Valid range 0.1 .. 20.0 m. Source: design:
 * docs/design/night-sensing.md.
 */
#define VIS_LID_SIGMA_M 1.0f

/**
 * Multiplier of the scan signature (frozen-scan check).
 *
 * Valid range 3 .. 65535. Source: definition.
 */
#define VIS_LID_SIG_MUL 31u

/**
 * Time without a new scan after which the lidar is lost, us.
 *
 * Three scan periods, as the cameras (VIS_CAM_TIMEOUT_US). Valid range 100000 .. 10000000 us.
 * Source: design: docs/design/night-sensing.md.
 */
#define VIS_LID_TIMEOUT_US 300000u

/**
 * Beams with an echo a scan needs before it can be called frozen, count.
 *
 * A scan with nothing in reach (high above the ground) is the same every time without being frozen.
 * Valid range 1 .. 15360 count. Source: design: docs/design/night-sensing.md.
 */
#define VIS_LID_ECHO_MIN 64u

/**
 * Share of the echoes saturated above which the scan is bloomed.
 *
 * On the ground the near ground saturates about a fifth of the beams; a bloomed receiver saturates
 * all of them. Valid range 0.1 .. 1.0. Source: design: docs/design/night-sensing.md.
 */
#define VIS_LID_SAT_SHARE 0.8f

/**
 * Share of the beams with the window's echo first above which the lidar is blind.
 *
 * Half the field behind dirt or ice: the far beams that still see out are too few to rely on. Valid
 * range 0.05 .. 1.0. Source: design: docs/design/night-sensing.md.
 */
#define VIS_LID_BLIND_SHARE 0.5f

/**
 * Diameter of the reference wire whose reach is the lidar's measure of the weather, m.
 *
 * A medium-voltage line conductor, the wire most often struck by helicopters. Valid range 0.003 ..
 * 0.2 m. Source: design: docs/design/night-sensing.md. Status: assumed.
 */
#define VIS_REACH_WIRE_DIA_M 0.025f

/**
 * Reflectance of the reference wire at 1.55 um.
 *
 * Weathered aluminium; the simulator's wires. Valid range 0.01 .. 1.0. Source: design:
 * docs/design/night-sensing.md. Status: assumed.
 */
#define VIS_REACH_WIRE_RHO 0.4f

/**
 * Halvings of the search for the reach, count.
 *
 * 2000 m over 2^20: 2 mm. Valid range 4 .. 40 count. Source: design: docs/design/night-sensing.md.
 */
#define VIS_REACH_ITER 20u

/**
 * Reach of the reference wire below which the lidar does not see far enough (LIDAR not reported),
 * m.
 *
 * The stop from 30 m/s at 3 m/s2 with 1.5 s to react and the 3 scans of confirmation needs 210 m;
 * below 200 m a wire is not seen in time at the route speed. Valid range 50.0 .. 1000.0 m. Source:
 * design: docs/design/night-sensing.md.
 */
#define VIS_REACH_SHORT_M 200.0f

/**
 * Reach at or above which the lidar sees far enough again, m.
 *
 * 50 m of hysteresis: the extinction the lidar measures has a 5 % error. Valid range 50.0 .. 1000.0
 * m. Source: design: docs/design/night-sensing.md.
 */
#define VIS_REACH_OK_M 250.0f

/**
 * Time the reach must stay short before the lidar is taken as not seeing far enough, us.
 *
 * Valid range 100000 .. 60000000 us. Source: design: docs/design/night-sensing.md.
 */
#define VIS_REACH_SHORT_US 1000000u

/**
 * Time the reach must stay long enough before the lidar is taken as seeing far enough again, us.
 *
 * Valid range 100000 .. 60000000 us. Source: design: docs/design/night-sensing.md.
 */
#define VIS_REACH_OK_US 3000000u

/**
 * Exposure times gain at or above which the light is low for the cameras, ms.
 *
 * The cameras' automatic exposure ends at 8 ms and gain 16 (128): from here the pictures darken and
 * their noise grows until the picture check fails. Valid range 1.0 .. 1000.0 ms. Source: design:
 * docs/design/night-sensing.md.
 */
#define VIS_LIGHT_LOW_EG 120.0f

/**
 * Exposure times gain at or below which the light is good again, ms.
 *
 * Half the low-light value: the pictures are at their mean with half the gain. Valid range 1.0 ..
 * 1000.0 ms. Source: design: docs/design/night-sensing.md.
 */
#define VIS_LIGHT_DAY_EG 64.0f

/**
 * Time the light must stay low before the cameras are left out (when the lidar is used), us.
 *
 * Valid range 0 .. 60000000 us. Source: design: docs/design/night-sensing.md.
 */
#define VIS_LIGHT_LOW_US 1000000u

/**
 * Time the light must stay good before the cameras are used again, us.
 *
 * Valid range 0 .. 60000000 us. Source: design: docs/design/night-sensing.md.
 */
#define VIS_LIGHT_DAY_US 3000000u

/**
 * Time a picture pair (or a scan) waits for the scan (or pair) of its frame sync, us.
 *
 * Both come 60 ms after the sync; a third of a frame period covers a late one without holding the
 * pipeline. Valid range 0 .. 100000 us. Source: design: docs/design/night-sensing.md.
 */
#define VIS_SYNC_WAIT_US 30000u

/**
 * An echo is also ground when the next beam up its column hits at least this much farther away,
 * rising no steeper than VIS_LID_SLOPE: the surface goes away from the lidar, m.
 *
 * Terrain hit by successive beams recedes by the beam's spacing times cos(slope) over sin(slope +
 * depression): 0.5 to 5 m at 100 to 400 m; a face standing up recedes only by the range noise (5
 * cm), and rises a whole beam spacing, so the slope rule refuses it. This finds a rising hillside
 * and the terrain behind a crest without the slope from the ground below. Valid range 0.05 .. 20.0
 * m. Source: design: docs/design/night-sensing.md.
 */
#define VIS_LID_GND_RUN_M 0.2f

/**
 * Beams without an echo the ground run rule looks past, up a column, for the next echo, from an
 * echo at least VIS_LID_RAIN_M away.
 *
 * A beam can return nothing (a dark or wet patch, a dropout); without looking past it the lowest
 * echo of a column on a hillside, too high above the ground under the aircraft for the first-ground
 * rule, loses its run rule and is taken for an obstacle (unit test: the ridge with three rows
 * returning nothing). Three beams (0.75 deg) bridge a dropout; beams above the horizon return
 * nothing at all and cost only these few looks. Not nearer than VIS_LID_RAIN_M: there rain's drops
 * give single echoes with nothing next to them, and a look past the empty beams found a farther
 * drop up the column for one drop in ten, took it for ground and with it whatever stood above it in
 * that column (heavy rain, 495 drops in a scan: 443 counted as rain with the look, 484 without).
 * Valid range 0 .. 8. Source: design: docs/design/night-sensing.md.
 */
#define VIS_LID_RUN_GAP 3u

/**
 * Half the depth behind a kept lidar echo taken as occupied until it is seen: each echo marks the
 * map from VIS_LID_SIGMA_M before it to twice this plus VIS_LID_SIGMA_M behind it, m.
 *
 * The lidar sees only the near face of an obstacle; the space behind it is unknown and must not be
 * taken as free, or the planner's 25 m margin is measured from a box as thin as the face and the
 * path passes the unseen back closer (dusk, a 40 m block: 24.7 m with 21 m of depth). 61 m covers
 * the deepest obstacle of the obstacle and vision missions (60 m blocks) and most buildings a route
 * crosses; a deeper one is learned as its sides come into view. The depth shrinks only as it is
 * observed: hidden cells fade slowly (VIS_EV_SLOW), a level column that sees past them clears them
 * and one that sees ground alone fades them within VIS_FREE_RANGE_M (vis_map.c, fade_of). Not above
 * VIS_BAND_MAX_M less VIS_LID_SIGMA_M. Valid range 0.0 .. 39.0 m. Source: design:
 * docs/design/night-sensing.md.
 */
#define VIS_LID_SHADOW_HALF_M 30.0f

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((VIS_W) >= 64u) && ((VIS_W) <= 4096u), prm_VIS_W);
AZOS_STATIC_ASSERT(((VIS_H) >= 64u) && ((VIS_H) <= 4096u), prm_VIS_H);
AZOS_STATIC_ASSERT(((VIS_PIX) >= 4096u) && ((VIS_PIX) <= 16777216u), prm_VIS_PIX);
AZOS_STATIC_ASSERT(((VIS_HW) >= 32u) && ((VIS_HW) <= 2048u), prm_VIS_HW);
AZOS_STATIC_ASSERT(((VIS_HH) >= 32u) && ((VIS_HH) <= 2048u), prm_VIS_HH);
AZOS_STATIC_ASSERT(((VIS_HPIX) >= 1024u) && ((VIS_HPIX) <= 4194304u), prm_VIS_HPIX);
AZOS_STATIC_ASSERT(((VIS_AXES) >= 3u) && ((VIS_AXES) <= 3u), prm_VIS_AXES);
AZOS_STATIC_ASSERT(((VIS_LUT_FRAC_BITS) >= 1u) && ((VIS_LUT_FRAC_BITS) <= 8u), prm_VIS_LUT_FRAC_BITS);
AZOS_STATIC_ASSERT(((VIS_LUT_POS_SHIFT) >= 2u) && ((VIS_LUT_POS_SHIFT) <= 16u), prm_VIS_LUT_POS_SHIFT);
AZOS_STATIC_ASSERT(((VIS_LUT_ONE) >= 2u) && ((VIS_LUT_ONE) <= 256u), prm_VIS_LUT_ONE);
AZOS_STATIC_ASSERT(((VIS_LUT_MASK) >= 1u) && ((VIS_LUT_MASK) <= 255u), prm_VIS_LUT_MASK);
AZOS_STATIC_ASSERT((VIS_LUT_ROUND) <= 65536u, prm_VIS_LUT_ROUND);
AZOS_STATIC_ASSERT((VIS_GREY) <= 255u, prm_VIS_GREY);
AZOS_STATIC_ASSERT(((VIS_RECT_MIN) >= 16u) && ((VIS_RECT_MIN) <= 4096u), prm_VIS_RECT_MIN);
AZOS_STATIC_ASSERT(((VIS_PRE_CAP) >= 1) && ((VIS_PRE_CAP) <= 127), prm_VIS_PRE_CAP);
AZOS_STATIC_ASSERT(((VIS_SOBEL_MID) >= 2) && ((VIS_SOBEL_MID) <= 2), prm_VIS_SOBEL_MID);
AZOS_STATIC_ASSERT(((VIS_HALF_TAPS_ROUND) >= 2u) && ((VIS_HALF_TAPS_ROUND) <= 2u), prm_VIS_HALF_TAPS_ROUND);
AZOS_STATIC_ASSERT(((VIS_HALF_SHIFT) >= 2u) && ((VIS_HALF_SHIFT) <= 2u), prm_VIS_HALF_SHIFT);
AZOS_STATIC_ASSERT(((VIS_HALF_STEP) >= 2u) && ((VIS_HALF_STEP) <= 2u), prm_VIS_HALF_STEP);
AZOS_STATIC_ASSERT(((VIS_WIN_R) >= 1u) && ((VIS_WIN_R) <= 8u), prm_VIS_WIN_R);
AZOS_STATIC_ASSERT(((VIS_LEVELS) >= 1u) && ((VIS_LEVELS) <= 3u), prm_VIS_LEVELS);
AZOS_STATIC_ASSERT(((VIS_ND_MAX) >= 2u) && ((VIS_ND_MAX) <= 64u), prm_VIS_ND_MAX);
AZOS_STATIC_ASSERT(((VIS_QW) >= 16u) && ((VIS_QW) <= 1024u), prm_VIS_QW);
AZOS_STATIC_ASSERT(((VIS_QH) >= 16u) && ((VIS_QH) <= 1024u), prm_VIS_QH);
AZOS_STATIC_ASSERT(((VIS_QPIX) >= 256u) && ((VIS_QPIX) <= 1048576u), prm_VIS_QPIX);
AZOS_STATIC_ASSERT(((VIS_SUB) >= 2) && ((VIS_SUB) <= 64), prm_VIS_SUB);
AZOS_STATIC_ASSERT(((VIS_SUB_HALF) >= 1) && ((VIS_SUB_HALF) <= 32), prm_VIS_SUB_HALF);
AZOS_STATIC_ASSERT(((VIS_COST_INF) >= 0) && ((VIS_COST_INF) <= 32767), prm_VIS_COST_INF);
AZOS_STATIC_ASSERT(((VIS_TEX_MIN) >= 0) && ((VIS_TEX_MIN) <= 100000), prm_VIS_TEX_MIN);
AZOS_STATIC_ASSERT(((VIS_HZ_K) >= 1) && ((VIS_HZ_K) <= 8), prm_VIS_HZ_K);
AZOS_STATIC_ASSERT(((VIS_HZ_MAX) >= (-2511)) && ((VIS_HZ_MAX) <= 2511), prm_VIS_HZ_MAX);
AZOS_STATIC_ASSERT(((VIS_SNR_NUM) >= 1) && ((VIS_SNR_NUM) <= 100), prm_VIS_SNR_NUM);
AZOS_STATIC_ASSERT(((VIS_SNR_DEN) >= 1) && ((VIS_SNR_DEN) <= 100), prm_VIS_SNR_DEN);
AZOS_STATIC_ASSERT(((VIS_UNIQ_NUM) >= 10) && ((VIS_UNIQ_NUM) <= 100), prm_VIS_UNIQ_NUM);
AZOS_STATIC_ASSERT(((VIS_UNIQ_DEN) >= 1) && ((VIS_UNIQ_DEN) <= 100), prm_VIS_UNIQ_DEN);
AZOS_STATIC_ASSERT(((VIS_LR_MAX) >= 0) && ((VIS_LR_MAX) <= 4), prm_VIS_LR_MAX);
AZOS_STATIC_ASSERT(((VIS_DISP_NONE) >= (-1)) && ((VIS_DISP_NONE) <= (-1)), prm_VIS_DISP_NONE);
AZOS_STATIC_ASSERT(((VIS_UW) >= 64u) && ((VIS_UW) <= 4096u), prm_VIS_UW);
AZOS_STATIC_ASSERT(((VIS_BINS) >= 8u) && ((VIS_BINS) <= 256u), prm_VIS_BINS);
AZOS_STATIC_ASSERT(((VIS_BIN_SEGS) >= 1u) && ((VIS_BIN_SEGS) <= 8u), prm_VIS_BIN_SEGS);
AZOS_STATIC_ASSERT(((VIS_D_MIN16) >= 1) && ((VIS_D_MIN16) <= 64), prm_VIS_D_MIN16);
AZOS_STATIC_ASSERT((VIS_ROW_NONE) <= 65535u, prm_VIS_ROW_NONE);
AZOS_STATIC_ASSERT(((VIS_CELL_COUNT_MAX) >= 1u) && ((VIS_CELL_COUNT_MAX) <= 65535u), prm_VIS_CELL_COUNT_MAX);
AZOS_STATIC_ASSERT(((VIS_CELL_MIN) >= 1u) && ((VIS_CELL_MIN) <= 1000u), prm_VIS_CELL_MIN);
AZOS_STATIC_ASSERT(((VIS_RES_BINS) >= 4u) && ((VIS_RES_BINS) <= 256u), prm_VIS_RES_BINS);
AZOS_STATIC_ASSERT(((VIS_HITS_MAX) >= 1u) && ((VIS_HITS_MAX) <= 16u), prm_VIS_HITS_MAX);
AZOS_STATIC_ASSERT(((VIS_PERCENT) >= 100u) && ((VIS_PERCENT) <= 100u), prm_VIS_PERCENT);
AZOS_STATIC_ASSERT(((VIS_US_PER_MS) >= 1000u) && ((VIS_US_PER_MS) <= 1000u), prm_VIS_US_PER_MS);
AZOS_STATIC_ASSERT(((VIS_MAP_N) >= 64u) && ((VIS_MAP_N) <= 2048u), prm_VIS_MAP_N);
AZOS_STATIC_ASSERT(((VIS_MAP_SHIFT) >= 6u) && ((VIS_MAP_SHIFT) <= 11u), prm_VIS_MAP_SHIFT);
AZOS_STATIC_ASSERT(((VIS_MAP_MASK) >= 63u) && ((VIS_MAP_MASK) <= 2047u), prm_VIS_MAP_MASK);
AZOS_STATIC_ASSERT(((VIS_MAP_HALF) >= 32u) && ((VIS_MAP_HALF) <= 1024u), prm_VIS_MAP_HALF);
AZOS_STATIC_ASSERT(((VIS_MAP_CELLS) >= 4096u) && ((VIS_MAP_CELLS) <= 4194304u), prm_VIS_MAP_CELLS);
AZOS_STATIC_ASSERT(((VIS_MAP_CLEAR_ROWS) >= 1u) && ((VIS_MAP_CLEAR_ROWS) <= 512u), prm_VIS_MAP_CLEAR_ROWS);
AZOS_STATIC_ASSERT(((VIS_MAP_JUMP) >= 1) && ((VIS_MAP_JUMP) <= 256), prm_VIS_MAP_JUMP);
AZOS_STATIC_ASSERT(((VIS_MAP_JOIN) >= 1u) && ((VIS_MAP_JOIN) <= 8u), prm_VIS_MAP_JOIN);
AZOS_STATIC_ASSERT(((VIS_EV_HIT) >= 1u) && ((VIS_EV_HIT) <= 255u), prm_VIS_EV_HIT);
AZOS_STATIC_ASSERT(((VIS_EV_MAX) >= 1u) && ((VIS_EV_MAX) <= 255u), prm_VIS_EV_MAX);
AZOS_STATIC_ASSERT(((VIS_EV_CONF) >= 1u) && ((VIS_EV_CONF) <= 255u), prm_VIS_EV_CONF);
AZOS_STATIC_ASSERT(((VIS_EV_KEEP) >= 1u) && ((VIS_EV_KEEP) <= 255u), prm_VIS_EV_KEEP);
AZOS_STATIC_ASSERT((VIS_EV_FADE) <= 255u, prm_VIS_EV_FADE);
AZOS_STATIC_ASSERT(((VIS_TOP_PULL) >= 1) && ((VIS_TOP_PULL) <= 64), prm_VIS_TOP_PULL);
AZOS_STATIC_ASSERT((VIS_EV_CLEAR) <= 255u, prm_VIS_EV_CLEAR);
AZOS_STATIC_ASSERT((VIS_EV_SLOW) <= 255u, prm_VIS_EV_SLOW);
AZOS_STATIC_ASSERT(((VIS_LABELS_MAX) >= 16u) && ((VIS_LABELS_MAX) <= 65535u), prm_VIS_LABELS_MAX);
AZOS_STATIC_ASSERT(((VIS_OBJ_MAX) >= 1u) && ((VIS_OBJ_MAX) <= 255u), prm_VIS_OBJ_MAX);
AZOS_STATIC_ASSERT(((VIS_BOX_ANGLES) >= 1u) && ((VIS_BOX_ANGLES) <= 90u), prm_VIS_BOX_ANGLES);
AZOS_STATIC_ASSERT(((VIS_CELLS_MAX) >= 1u) && ((VIS_CELLS_MAX) <= 65535u), prm_VIS_CELLS_MAX);
AZOS_STATIC_ASSERT(((VIS_ID_MAX) >= 1u) && ((VIS_ID_MAX) <= 255u), prm_VIS_ID_MAX);
AZOS_STATIC_ASSERT((VIS_OPEN_ROWS) <= 270u, prm_VIS_OPEN_ROWS);
AZOS_STATIC_ASSERT(((VIS_AGE_MAX) >= 1u) && ((VIS_AGE_MAX) <= 255u), prm_VIS_AGE_MAX);
AZOS_STATIC_ASSERT(((VIS_SAMPLE_STEP) >= 1u) && ((VIS_SAMPLE_STEP) <= 64u), prm_VIS_SAMPLE_STEP);
AZOS_STATIC_ASSERT(((VIS_SIG_MUL) >= 3u) && ((VIS_SIG_MUL) <= 65535u), prm_VIS_SIG_MUL);
AZOS_STATIC_ASSERT(((VIS_AL_NX) >= 1u) && ((VIS_AL_NX) <= 32u), prm_VIS_AL_NX);
AZOS_STATIC_ASSERT(((VIS_AL_NY) >= 1u) && ((VIS_AL_NY) <= 16u), prm_VIS_AL_NY);
AZOS_STATIC_ASSERT(((VIS_AL_PATCHES) >= 1u) && ((VIS_AL_PATCHES) <= 512u), prm_VIS_AL_PATCHES);
AZOS_STATIC_ASSERT((VIS_AL_X0) <= 4096u, prm_VIS_AL_X0);
AZOS_STATIC_ASSERT(((VIS_AL_XSTEP) >= 1u) && ((VIS_AL_XSTEP) <= 4096u), prm_VIS_AL_XSTEP);
AZOS_STATIC_ASSERT((VIS_AL_Y0) <= 4096u, prm_VIS_AL_Y0);
AZOS_STATIC_ASSERT(((VIS_AL_YSTEP) >= 1u) && ((VIS_AL_YSTEP) <= 4096u), prm_VIS_AL_YSTEP);
AZOS_STATIC_ASSERT(((VIS_AL_R) >= 1u) && ((VIS_AL_R) <= 16u), prm_VIS_AL_R);
AZOS_STATIC_ASSERT(((VIS_AL_DX) >= 1u) && ((VIS_AL_DX) <= 64u), prm_VIS_AL_DX);
AZOS_STATIC_ASSERT(((VIS_AL_DY) >= 1u) && ((VIS_AL_DY) <= 16u), prm_VIS_AL_DY);
AZOS_STATIC_ASSERT(((VIS_AL_TOL) >= 0) && ((VIS_AL_TOL) <= 8), prm_VIS_AL_TOL);
AZOS_STATIC_ASSERT((VIS_AL_TEX_MIN) <= 100000u, prm_VIS_AL_TEX_MIN);
AZOS_STATIC_ASSERT(((VIS_AL_GAIN_NUM) >= 1u) && ((VIS_AL_GAIN_NUM) <= 100u), prm_VIS_AL_GAIN_NUM);
AZOS_STATIC_ASSERT(((VIS_AL_GAIN_DEN) >= 1u) && ((VIS_AL_GAIN_DEN) <= 100u), prm_VIS_AL_GAIN_DEN);
AZOS_STATIC_ASSERT(((VIS_AL_MIN_TESTED) >= 1u) && ((VIS_AL_MIN_TESTED) <= 512u), prm_VIS_AL_MIN_TESTED);
AZOS_STATIC_ASSERT(((VIS_Q_RECT) >= 1u) && ((VIS_Q_RECT) <= 270u), prm_VIS_Q_RECT);
AZOS_STATIC_ASSERT(((VIS_Q_PRE) >= 1u) && ((VIS_Q_PRE) <= 270u), prm_VIS_Q_PRE);
AZOS_STATIC_ASSERT(((VIS_Q_ALIGN) >= 1u) && ((VIS_Q_ALIGN) <= 64u), prm_VIS_Q_ALIGN);
AZOS_STATIC_ASSERT(((VIS_Q_SIGHT) >= 1u) && ((VIS_Q_SIGHT) <= 4096u), prm_VIS_Q_SIGHT);
AZOS_STATIC_ASSERT(((VIS_Q_MAP) >= 1u) && ((VIS_Q_MAP) <= 512u), prm_VIS_Q_MAP);
AZOS_STATIC_ASSERT(((VIS_P0_TICKS) >= 1u) && ((VIS_P0_TICKS) <= 1023u), prm_VIS_P0_TICKS);
AZOS_STATIC_ASSERT(((VIS_P1_TICKS) >= 1u) && ((VIS_P1_TICKS) <= 1023u), prm_VIS_P1_TICKS);
AZOS_STATIC_ASSERT((VIS_TICK_INPUT) <= 9u, prm_VIS_TICK_INPUT);
AZOS_STATIC_ASSERT((VIS_TICK_STEP_FIRST) <= 9u, prm_VIS_TICK_STEP_FIRST);
AZOS_STATIC_ASSERT(((VIS_STEPS) >= 1u) && ((VIS_STEPS) <= 9u), prm_VIS_STEPS);
AZOS_STATIC_ASSERT((VIS_TICK_REPORT) <= 9u, prm_VIS_TICK_REPORT);
AZOS_STATIC_ASSERT(((VIS_BUDGET_INPUT_US) >= 1u) && ((VIS_BUDGET_INPUT_US) <= 625u), prm_VIS_BUDGET_INPUT_US);
AZOS_STATIC_ASSERT(((VIS_BUDGET_STEP_US) >= 1u) && ((VIS_BUDGET_STEP_US) <= 625u), prm_VIS_BUDGET_STEP_US);
AZOS_STATIC_ASSERT(((VIS_BUDGET_REPORT_US) >= 1u) && ((VIS_BUDGET_REPORT_US) <= 625u), prm_VIS_BUDGET_REPORT_US);
AZOS_STATIC_ASSERT(((VIS_STACK_BYTES) >= 1024u) && ((VIS_STACK_BYTES) <= 65536u), prm_VIS_STACK_BYTES);
AZOS_STATIC_ASSERT(((VIS_REFRESH_SENSE_US) >= 625u) && ((VIS_REFRESH_SENSE_US) <= 1000000u), prm_VIS_REFRESH_SENSE_US);
AZOS_STATIC_ASSERT((VIS_HM_SEQUENCE_RESET) >= 1u, prm_VIS_HM_SEQUENCE_RESET);
AZOS_STATIC_ASSERT((VIS_HM_APPLICATION_RESTART) >= 1u, prm_VIS_HM_APPLICATION_RESTART);
AZOS_STATIC_ASSERT((VIS_MODULE_ID) <= 15u, prm_VIS_MODULE_ID);
AZOS_STATIC_ASSERT(((VIS_NAV_RING) >= 8u) && ((VIS_NAV_RING) <= 255u), prm_VIS_NAV_RING);
AZOS_STATIC_ASSERT((VIS_NAV_GAP_US) <= 1000000u, prm_VIS_NAV_GAP_US);
AZOS_STATIC_ASSERT((VIS_NAV_CARRY_MAX_US) <= 10000000u, prm_VIS_NAV_CARRY_MAX_US);
AZOS_STATIC_ASSERT(((VIS_CAM_TIMEOUT_US) >= 100000u) && ((VIS_CAM_TIMEOUT_US) <= 10000000u), prm_VIS_CAM_TIMEOUT_US);
AZOS_STATIC_ASSERT((VIS_CHK_BAD_N) >= 1u, prm_VIS_CHK_BAD_N);
AZOS_STATIC_ASSERT((VIS_CHK_GOOD_N) >= 1u, prm_VIS_CHK_GOOD_N);
AZOS_STATIC_ASSERT(((VIS_ALIGN_DETAIL_SCALE) >= 256u) && ((VIS_ALIGN_DETAIL_SCALE) <= 256u), prm_VIS_ALIGN_DETAIL_SCALE);
AZOS_STATIC_ASSERT(((VIS_CALIB_REJECTED) >= 2u) && ((VIS_CALIB_REJECTED) <= 2u), prm_VIS_CALIB_REJECTED);
AZOS_STATIC_ASSERT(((VIS_PACE_MAX_US) >= 100000u) && ((VIS_PACE_MAX_US) <= 10000000u), prm_VIS_PACE_MAX_US);
AZOS_STATIC_ASSERT((VIS_RPT_AGE_MIN) >= 1u, prm_VIS_RPT_AGE_MIN);
AZOS_STATIC_ASSERT(((VIS_Q_LGND) >= 1u) && ((VIS_Q_LGND) <= 160u), prm_VIS_Q_LGND);
AZOS_STATIC_ASSERT(((VIS_Q_LSIGHT) >= 1u) && ((VIS_Q_LSIGHT) <= 160u), prm_VIS_Q_LSIGHT);
AZOS_STATIC_ASSERT(((VIS_LID_NB_NEAR_N) >= 1u) && ((VIS_LID_NB_NEAR_N) <= 8u), prm_VIS_LID_NB_NEAR_N);
AZOS_STATIC_ASSERT(((VIS_LID_NB_FAR_N) >= 1u) && ((VIS_LID_NB_FAR_N) <= 8u), prm_VIS_LID_NB_FAR_N);
AZOS_STATIC_ASSERT(((VIS_LID_SIG_MUL) >= 3u) && ((VIS_LID_SIG_MUL) <= 65535u), prm_VIS_LID_SIG_MUL);
AZOS_STATIC_ASSERT(((VIS_LID_TIMEOUT_US) >= 100000u) && ((VIS_LID_TIMEOUT_US) <= 10000000u), prm_VIS_LID_TIMEOUT_US);
AZOS_STATIC_ASSERT(((VIS_LID_ECHO_MIN) >= 1u) && ((VIS_LID_ECHO_MIN) <= 15360u), prm_VIS_LID_ECHO_MIN);
AZOS_STATIC_ASSERT(((VIS_REACH_ITER) >= 4u) && ((VIS_REACH_ITER) <= 40u), prm_VIS_REACH_ITER);
AZOS_STATIC_ASSERT(((VIS_REACH_SHORT_US) >= 100000u) && ((VIS_REACH_SHORT_US) <= 60000000u), prm_VIS_REACH_SHORT_US);
AZOS_STATIC_ASSERT(((VIS_REACH_OK_US) >= 100000u) && ((VIS_REACH_OK_US) <= 60000000u), prm_VIS_REACH_OK_US);
AZOS_STATIC_ASSERT((VIS_LIGHT_LOW_US) <= 60000000u, prm_VIS_LIGHT_LOW_US);
AZOS_STATIC_ASSERT((VIS_LIGHT_DAY_US) <= 60000000u, prm_VIS_LIGHT_DAY_US);
AZOS_STATIC_ASSERT((VIS_SYNC_WAIT_US) <= 100000u, prm_VIS_SYNC_WAIT_US);
AZOS_STATIC_ASSERT((VIS_LID_RUN_GAP) <= 8u, prm_VIS_LID_RUN_GAP);

#endif /* VIS_PARAMS_H */
