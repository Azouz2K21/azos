/* GENERATED from params/sim_lidar.ini by tools/gen_params.py - do not edit. */
/**
 * @file lidar_params.h
 * @brief Constants of the simulated obstacle lidar (sim/lidar.c): scan geometry, mounting, link
 *        budget, surfaces, weather, timing and the injected failures. Test equipment, host only.
 *
 * Design, reasons for the values and test-equipment requirements:
 * docs/design/night-sensing.md; the numbers taken for a real unit: docs/design/assumed-data.md.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_lidar.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_LIDAR_PARAMS_H
#define SIM_LIDAR_PARAMS_H

#include "azos/azos_types.h"

/* ---- Scan geometry and mounting -------------------------------------------------------------- */

/**
 * Beams across the scan (columns), count.
 *
 * 160 beams of LID_STEP_DEG: 40 deg wide, the field of the obstacle lidars fitted to helicopters
 * (40 x 30 deg); with LID_ROWS 15 360 beams a scan, 153 600 a second, within what a fibre-laser
 * scanner gives. Valid range 8 .. 1024 count. Source: assumed: obstacle lidars of 40 x 30 deg
 * (LOAM, HELLAS). Status: assumed.
 */
#define LID_COLS 160

/**
 * Beams down the scan (rows), count.
 *
 * 96 beams of LID_STEP_DEG: 24 deg high, centred LID_TILT_DEG below the body axis like the cameras:
 * from 9 deg above the body axis to 15 deg below it. Valid range 8 .. 1024 count. Source: assumed:
 * 24 deg of the 30 deg of a real unit, the rows the vision computer can work in its release budget.
 * Status: assumed.
 */
#define LID_ROWS 96

/**
 * Angle between two beams, across and down; also the beam's square footprint, deg.
 *
 * The beams tile the field without gaps, so a wire across it is in one beam of every column; a 1 m
 * mast fills 3/4 of a beam at 230 m. Valid range 0.01 .. 5.0 deg. Source: assumed. Status: assumed.
 */
#define LID_STEP_DEG 0.25

/**
 * Nominal boresight below the body x axis, deg.
 *
 * The cameras' tilt (CAM_TILT_DEG): the two sensors look at the same scene. Valid range 0.0 .. 30.0
 * deg. Source: design.
 */
#define LID_TILT_DEG 3.0

/**
 * Optical centre ahead of the reference point (body x), m.
 *
 * Under the nose on the camera beam, between the two cameras. Valid range -10.0 .. 10.0 m. Source:
 * assumed. Status: assumed.
 */
#define LID_POS_X_M 2.0

/**
 * Optical centre below the reference point (body z), m.
 *
 * On the camera beam (CAM: 0.9 m), 0.2 m above the cameras' centres. Valid range -5.0 .. 5.0 m.
 * Source: assumed. Status: assumed.
 */
#define LID_POS_Z_M 0.7

/**
 * Mounting error of the unit about its x axis (right), as built, deg.
 *
 * A real installation differs from the drawing by some hundredths of a degree; it is in the unit's
 * calibration record, as the cameras' errors are in theirs. Valid range -2.0 .. 2.0 deg. Source:
 * assumed. Status: assumed.
 */
#define LID_ROT_X_DEG 0.05

/**
 * Mounting error about its y axis (down), as built, deg.
 *
 * Valid range -2.0 .. 2.0 deg. Source: assumed. Status: assumed.
 */
#define LID_ROT_Y_DEG (-0.04)

/**
 * Mounting error about its z axis (along the boresight), as built, deg.
 *
 * Valid range -2.0 .. 2.0 deg. Source: assumed. Status: assumed.
 */
#define LID_ROT_Z_DEG 0.03

/* ---- Link budget and surfaces ---------------------------------------------------------------- */

/**
 * Range at which a 10 % Lambertian surface square to the beam gives the detection threshold,
 * without extinction or daylight, m.
 *
 * The 2 km maximum range of the obstacle lidars (LOAM: 50 m to 2 km); with the wire model below a
 * 20 mm conductor is detected to about 420 m at night in clear air and 360 m at noon, below the 500
 * to 600 m given for 5 to 10 mm wires by the makers (the model is the careful side). Valid range
 * 100.0 .. 20000.0 m. Source: assumed: LOAM, HELLAS published ranges. Status: assumed.
 */
#define LID_R0_M 2000.0

/**
 * Reflectance of the reference surface of LID_R0_M, 1.
 *
 * Valid range 0.01 .. 1.0 1. Source: definition.
 */
#define LID_RHO_REF 0.1

/**
 * Reflectance of the ground at 1.55 um, 1.
 *
 * Dry soil and grass reflect 0.2 to 0.35 at 1.55 um. Valid range 0.01 .. 1.0 1. Source: assumed.
 * Status: assumed.
 */
#define LID_RHO_GROUND 0.25

/**
 * Reflectance of the obstacles' concrete at 1.55 um, 1.
 *
 * Valid range 0.01 .. 1.0 1. Source: assumed. Status: assumed.
 */
#define LID_RHO_CONCRETE 0.3

/**
 * Reflectance of a weathered aluminium conductor at 1.55 um, 1.
 *
 * Valid range 0.01 .. 1.0 1. Source: assumed. Status: assumed.
 */
#define LID_RHO_WIRE 0.4

/**
 * Rise of the detection threshold in full daylight (light 1, a clear noon): the sun's background
 * noise, 1.
 *
 * The threshold rises by half at noon: 18 % less range by day than at night, the order the makers
 * give for sunlit backgrounds. Valid range 0.0 .. 10.0 1. Source: assumed. Status: assumed.
 */
#define LID_BG_K 0.5

/**
 * Return above the threshold at which the receiver saturates (intensity code 255), dB.
 *
 * 10^5 times the threshold: concrete nearer than about 10 m. Saturation is rare in flight, so a
 * scan full of it is a failure (bloom). Valid range 10.0 .. 63.0 dB. Source: assumed. Status:
 * assumed.
 */
#define LID_SAT_DB 50.0

/**
 * Intensity code per dB above the threshold (code 255: saturated), 1/dB.
 *
 * Valid range 1.0 .. 16.0 1/dB. Source: definition: hal_vision.h hal_vis_scan_t.
 */
#define LID_INT_PER_DB 4.0

/**
 * Range gate: echoes nearer are not reported (but the window's own echo when it is obscured), m.
 *
 * Valid range 0.5 .. 50.0 m. Source: assumed. Status: assumed.
 */
#define LID_RANGE_MIN_M 3.0

/**
 * Farthest range reported (the range word's span at 0.05 m: 3276 m), m.
 *
 * Valid range 100.0 .. 3270.0 m. Source: definition.
 */
#define LID_RANGE_MAX_M 3000.0

/**
 * Range noise of an echo, one sigma, m.
 *
 * Pulsed 1.55 um time of flight measures to a few centimetres. Valid range 0.0 .. 5.0 m. Source:
 * assumed. Status: assumed.
 */
#define LID_RANGE_NOISE_M 0.05

/**
 * Sub-rays across and down a beam for the obstacles (LID_SUB^2 a beam): the share of the beam an
 * obstacle covers, count.
 *
 * A mast narrower than a beam returns the share of the light it intercepts; 9 sub-rays give that
 * share to 1/9. Valid range 1 .. 8 count. Source: design.
 */
#define LID_SUB 3

/* ---- Weather and light ----------------------------------------------------------------------- */

/**
 * Wavelength over that of visibility (1550 nm / 550 nm), for the Kim haze model, 1.
 *
 * Valid range 1.0 .. 10.0 1. Source: definition.
 */
#define LID_LAMBDA_RATIO 2.818

/**
 * Visibility above which haze extinction scales with the wavelength to the power -1.3 (Kim): 1.55
 * um sees through haze about four times farther than the eye, m.
 *
 * Valid range 1000.0 .. 50000.0 m. Source: standard: Kim, McArthur, Korevaar (2001), the haze model
 * of free-space optics.
 */
#define LID_KIM_VIS_HI_M 6000.0

/**
 * Exponent of the Kim model above LID_KIM_VIS_HI_M, 1.
 *
 * Valid range 0.0 .. 2.0 1. Source: standard: Kim et al. (2001).
 */
#define LID_KIM_Q_HI 1.3

/**
 * Visibility below which fog's extinction is the same at every wavelength (q = 0); from there to 1
 * km q = V - 0.5 (V in km), from 1 to 6 km q = 0.16 V + 0.34, m.
 *
 * Valid range 100.0 .. 5000.0 m. Source: standard: Kim et al. (2001).
 */
#define LID_KIM_VIS_LO_M 500.0

/**
 * Error of the unit's own measure of the extinction (from the backscatter of its near range),
 * relative, 1.
 *
 * Valid range 0.0 .. 1.0 1. Source: assumed. Status: assumed.
 */
#define LID_EXT_ERR 0.05

/**
 * A beam within this of the sun gets no echo: the sun fills the receiver, deg.
 *
 * Valid range 0.0 .. 10.0 deg. Source: assumed. Status: assumed.
 */
#define LID_SUN_DEG 1.0

/**
 * Share of the beams with an echo from rain drops in the heaviest rain (rain 1), scaled by the
 * rain, 1.
 *
 * Rain's drops near the window give weak first echoes in a few percent of the pulses. Valid range
 * 0.0 .. 1.0 1. Source: assumed. Status: assumed.
 */
#define LID_RAIN_P 0.03

/**
 * Nearest range of a rain echo, m.
 *
 * Valid range 0.5 .. 100.0 m. Source: assumed. Status: assumed.
 */
#define LID_RAIN_NEAR_M 4.0

/**
 * Farthest range of a rain echo (beyond, a drop's echo is below the threshold), m.
 *
 * Valid range 1.0 .. 500.0 m. Source: assumed. Status: assumed.
 */
#define LID_RAIN_FAR_M 50.0

/**
 * Reflectance of the drops a beam meets, as a surface filling it, 1.
 *
 * A rain echo 30 m away is some 6 dB above the threshold, one at 50 m about 2 dB: weak beside any
 * surface. Valid range 0.0 .. 1.0 1. Source: assumed. Status: assumed.
 */
#define LID_RAIN_RHO 0.0001

/* ---- Timing ---------------------------------------------------------------------------------- */

/**
 * Simulation steps between two scans (10 a second), at the cameras' exposure: one frame sync
 * triggers both, steps.
 *
 * Valid range 16 .. 16000 steps. Source: design.
 */
#define LID_PERIOD_STEPS 160u

/**
 * From the scan's reference time to its delivery (60 ms, as the cameras), steps.
 *
 * The unit compensates the scan's own motion with the aircraft's inertial data and gives every
 * point at one reference time, the frame sync. Valid range 1 .. 16000 steps. Source: assumed.
 * Status: assumed.
 */
#define LID_LATENCY_STEPS 96u

/**
 * Columns of the scan drawn in one simulation step, count.
 *
 * 80 steps of 192 beams: done well before the delivery, no step stretched. Valid range 1 .. 1024
 * count. Source: design.
 */
#define LID_COLS_PER_STEP 2

/* ---- Failures -------------------------------------------------------------------------------- */

/**
 * Failure bloom: each echo spreads to the empty beams this far either side, every echo saturated,
 * beams.
 *
 * Valid range 1 .. 16 beams. Source: design.
 */
#define LID_BLOOM_SPREAD 2

/**
 * Failure blind: the obscured window's own echo, given in every beam, m.
 *
 * Valid range 0.05 .. 2.0 m. Source: design.
 */
#define LID_WINDOW_M 0.3

/**
 * Failure blind: share of the beams that still see past the window, as a last echo, 1.
 *
 * Valid range 0.0 .. 1.0 1. Source: design.
 */
#define LID_BLIND_LEAK 0.1

/* ---- Rendering ------------------------------------------------------------------------------- */

/**
 * Obstacle surfaces kept per beam: the nearest with the sub-rays within LID_RES_M of it, then the
 * nearest of the rest with all the rest, count.
 *
 * Valid range 1 .. 4 count. Source: design.
 */
#define LID_OBST_SURFS 2

/**
 * Range resolution: surfaces of a beam nearer together than this give one echo, m.
 *
 * A pulse of a few nanoseconds. Valid range 0.1 .. 10.0 m. Source: assumed. Status: assumed.
 */
#define LID_RES_M 1.5

/**
 * Steepest terrain the ground search allows for: a step is the height above the ground over the
 * ray's descent plus this (45 deg), 1.
 *
 * Valid range 0.1 .. 10.0 1. Source: design.
 */
#define LID_SLOPE_MAX 1.0

/**
 * Shortest step of the ground search (a ridge thinner than this may be stepped over), m.
 *
 * Valid range 0.1 .. 10.0 m. Source: design.
 */
#define LID_MARCH_MIN_M 1.0

/**
 * Longest step of the ground search, m.
 *
 * Valid range 1.0 .. 500.0 m. Source: design.
 */
#define LID_MARCH_MAX_M 50.0

/**
 * A row's ground search starts at this times the ground range of the row below it, 1.
 *
 * The row above looks higher in the same direction: it meets the ground farther. Valid range 0.1 ..
 * 1.0 1. Source: design.
 */
#define LID_MARCH_REUSE 0.9

/**
 * Halvings of the last step of the ground search (a 50 m step to 0.2 m), count.
 *
 * Valid range 1 .. 30 count. Source: design.
 */
#define LID_BISECT 8

/**
 * An obstacle with a corner nearer the lidar's plane than this is searched for in every beam, m.
 *
 * Valid range 0.01 .. 10.0 m. Source: design.
 */
#define LID_NEAR_Z_M 0.5

/**
 * Step from -1 to 1 over an obstacle's corners along and across it, count.
 *
 * Valid range 2 .. 2 count. Source: definition.
 */
#define LID_CORNER_STEP 2

/**
 * A direction component below this is taken as parallel, 1.
 *
 * Valid range 0.0 .. 1.0e-3 1. Source: definition.
 */
#define LID_DIR_EPS 1.0e-9

/**
 * Larger than any range, m.
 *
 * Valid range 1.0e6 .. 1.0e12 m. Source: definition.
 */
#define LID_BIG 1.0e9

/**
 * Seed of the lidar's noise, mixed with the scan counter and the column.
 *
 * Source: definition.
 */
#define LID_SEED 1550u

/* ---- Status message -------------------------------------------------------------------------- */

/**
 * Largest "lidar" object of the status message, bytes.
 *
 * Valid range 128 .. 4096 bytes. Source: design.
 */
#define LID_JSON_MAX 512

/* ---- Numbers --------------------------------------------------------------------------------- */

/**
 * One half, 1.
 *
 * Valid range 0.5 .. 0.5 1. Source: definition.
 */
#define LID_HALF 0.5

/**
 * Two: the light goes out and back, 1.
 *
 * Valid range 2.0 .. 2.0 1. Source: definition.
 */
#define LID_TWO 2.0

/**
 * Decibels per decade of power, 1.
 *
 * Valid range 10.0 .. 10.0 1. Source: definition.
 */
#define LID_TEN 10.0

/**
 * Metres in a kilometre (the Kim model's visibility is in km), m/km.
 *
 * Valid range 1000.0 .. 1000.0 m/km. Source: definition.
 */
#define LID_M_PER_KM 1000.0

/**
 * Kim model from 1 to 6 km: q = LID_KIM_A V + LID_KIM_B, 1/km.
 *
 * Valid range 0.16 .. 0.16 1/km. Source: standard: Kim et al. (2001).
 */
#define LID_KIM_A 0.16

/**
 * Kim model from 1 to 6 km, constant term, 1.
 *
 * Valid range 0.34 .. 0.34 1. Source: standard: Kim et al. (2001).
 */
#define LID_KIM_B 0.34

/**
 * Kim model from 0.5 to 1 km: q = V - LID_KIM_C, km.
 *
 * Valid range 0.5 .. 0.5 km. Source: standard: Kim et al. (2001).
 */
#define LID_KIM_C 0.5

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((LID_COLS) >= 8) && ((LID_COLS) <= 1024), prm_LID_COLS);
AZOS_STATIC_ASSERT(((LID_ROWS) >= 8) && ((LID_ROWS) <= 1024), prm_LID_ROWS);
AZOS_STATIC_ASSERT(((LID_SUB) >= 1) && ((LID_SUB) <= 8), prm_LID_SUB);
AZOS_STATIC_ASSERT(((LID_PERIOD_STEPS) >= 16u) && ((LID_PERIOD_STEPS) <= 16000u), prm_LID_PERIOD_STEPS);
AZOS_STATIC_ASSERT(((LID_LATENCY_STEPS) >= 1u) && ((LID_LATENCY_STEPS) <= 16000u), prm_LID_LATENCY_STEPS);
AZOS_STATIC_ASSERT(((LID_COLS_PER_STEP) >= 1) && ((LID_COLS_PER_STEP) <= 1024), prm_LID_COLS_PER_STEP);
AZOS_STATIC_ASSERT(((LID_BLOOM_SPREAD) >= 1) && ((LID_BLOOM_SPREAD) <= 16), prm_LID_BLOOM_SPREAD);
AZOS_STATIC_ASSERT(((LID_OBST_SURFS) >= 1) && ((LID_OBST_SURFS) <= 4), prm_LID_OBST_SURFS);
AZOS_STATIC_ASSERT(((LID_BISECT) >= 1) && ((LID_BISECT) <= 30), prm_LID_BISECT);
AZOS_STATIC_ASSERT(((LID_CORNER_STEP) >= 2) && ((LID_CORNER_STEP) <= 2), prm_LID_CORNER_STEP);
AZOS_STATIC_ASSERT(((LID_JSON_MAX) >= 128) && ((LID_JSON_MAX) <= 4096), prm_LID_JSON_MAX);

#endif /* SIM_LIDAR_PARAMS_H */
