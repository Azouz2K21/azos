/* GENERATED from params/sim_camera.ini by tools/gen_params.py - do not edit. */
/**
 * @file camera_params.h
 * @brief Constants of the forward stereo camera pair and of its software renderer (sim/camera.c,
 *        sim/cam_render.c, sim/cam_stream.c): geometry, lens, frame timing, sensor, light and
 *        weather, surfaces, the terrain map and the live picture. Test equipment, host only.
 *
 * Design, reasons for the values and test-equipment requirements: docs/design/camera.md.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_camera.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_CAMERA_PARAMS_H
#define SIM_CAMERA_PARAMS_H

#include "azos/azos_types.h"

/* ---- Picture and geometry -------------------------------------------------------------------- */

/**
 * Width of each camera's picture, px.
 *
 * With CAM_F_PX a horizontal field of view of 51 deg (52 deg with the lens distortion): the route
 * ahead and a 25 deg turn; 130 000 pixels a camera keep the renderer and the stereo matcher inside
 * their time budgets. Valid range 64 .. 4096 px. Source: design.
 */
#define CAM_W 480

/**
 * Height of each camera's picture, px.
 *
 * 16:9; a vertical field of view of 30 deg keeps an obstacle at the aircraft's height in the
 * picture from 12 deg nose down to 18 deg nose up with CAM_TILT_DEG. Valid range 64 .. 4096 px.
 * Source: design.
 */
#define CAM_H 270

/**
 * Nominal focal length of both cameras, px.
 *
 * With CAM_BASELINE_M a disparity of 1000 px m / range: 1.4 px at 700 m, the distance flown while
 * stopping from 40 m/s at 1.5 m/s^2 with the detection time; one pixel is 0.115 deg, 1.4 m at 700
 * m. Valid range 50.0 .. 10000.0 px. Source: design.
 */
#define CAM_F_PX 500.0

/**
 * Distance between the two cameras, m.
 *
 * A rigid beam under the nose, its ends 1.0 m either side of the centre line: inside the skid track
 * (2.2 m), so the aircraft is no wider; the widest that fits gives the longest range. Valid range
 * 0.05 .. 10.0 m. Source: design.
 */
#define CAM_BASELINE_M 2.0

/**
 * Cameras ahead of the reference point, body x, m.
 *
 * Under the nose (the nose is at 2.4 m): nothing of the aircraft is in the picture. Valid range
 * -10.0 .. 10.0 m. Source: design.
 */
#define CAM_POS_X_M 2.0

/**
 * Cameras below the reference point, body z (down positive), m.
 *
 * Under the cabin floor, above the skids (1.6 m). Valid range -5.0 .. 5.0 m. Source: design.
 */
#define CAM_POS_Z_M 0.9

/**
 * Optical axes below the body x axis, deg.
 *
 * The aircraft flies 3 to 5 deg nose down in cruise and up to 8 deg nose up while it slows down:
 * the tilt centres the field on that range. Valid range -45.0 .. 45.0 deg. Source: design.
 */
#define CAM_TILT_DEG 3.0

/**
 * Frames held: the one delivered and the one in work, count.
 *
 * Valid range 2 .. 2 count. Source: definition.
 */
#define CAM_BUFFERS 2

/* ---- Lens and mounting as built (also the calibration data), left then right ----------------- */

/**
 * Focal length along x of each camera, px.
 *
 * The right lens 0.24 % longer: two lenses are never equal, and the rectification has to remove it.
 * Valid range 50.0 .. 10000.0 px. Source: assumed: tolerance of a fixed-focus machine-vision lens.
 * Status: assumed.
 */
#define CAM_LENS_FX { 500.0, 501.2 }

/**
 * Focal length along y of each camera, px.
 *
 * Valid range 50.0 .. 10000.0 px. Source: assumed: square pixels. Status: assumed.
 */
#define CAM_LENS_FY { 500.0, 501.2 }

/**
 * Principal point x of each camera (the middle of the picture is 239.5), px.
 *
 * A few pixels off the middle, differently in each camera. Valid range 0.0 .. 4096.0 px. Source:
 * assumed: mounting tolerance of the sensor. Status: assumed.
 */
#define CAM_LENS_CX { 241.3, 237.4 }

/**
 * Principal point y of each camera (the middle of the picture is 134.5), px.
 *
 * Valid range 0.0 .. 4096.0 px. Source: assumed: mounting tolerance of the sensor. Status: assumed.
 */
#define CAM_LENS_CY { 133.3, 135.4 }

/**
 * Radial distortion k1 of each camera (on the squared radius).
 *
 * Barrel distortion of a short lens: 3.4 % (9 px) in the corners. Valid range -1.0 .. 1.0. Source:
 * assumed: 4 mm C-mount lens class. Status: assumed.
 */
#define CAM_LENS_K1 { -0.120, -0.118 }

/**
 * Radial distortion k2 of each camera (on the fourth power of the radius).
 *
 * Valid range -1.0 .. 1.0. Source: assumed. Status: assumed.
 */
#define CAM_LENS_K2 { 0.030, 0.029 }

/**
 * Tangential distortion p1 of each camera.
 *
 * Valid range -0.1 .. 0.1. Source: assumed. Status: assumed.
 */
#define CAM_LENS_P1 { 0.0004, -0.0003 }

/**
 * Tangential distortion p2 of each camera.
 *
 * Valid range -0.1 .. 0.1. Source: assumed. Status: assumed.
 */
#define CAM_LENS_P2 { -0.0002, 0.0005 }

/**
 * Mounting error of each camera about its x axis (right): the picture moves up or down, deg.
 *
 * The left camera is the reference; the right one is 0.10 deg off, 0.9 px: more than the stereo
 * matcher tolerates without rectification. Valid range -5.0 .. 5.0 deg. Source: assumed: mounting
 * tolerance of a machined beam. Status: assumed.
 */
#define CAM_MOUNT_RX_DEG { 0.0, -0.10 }

/**
 * Mounting error of each camera about its y axis (down): the picture moves sideways, deg.
 *
 * 0.15 deg is 1.3 px of disparity, the disparity of an obstacle 770 m away: without calibration
 * every range would be wrong. Valid range -5.0 .. 5.0 deg. Source: assumed. Status: assumed.
 */
#define CAM_MOUNT_RY_DEG { 0.0, 0.15 }

/**
 * Mounting error of each camera about its optical axis, deg.
 *
 * Valid range -5.0 .. 5.0 deg. Source: assumed. Status: assumed.
 */
#define CAM_MOUNT_RZ_DEG { 0.0, 0.08 }

/**
 * Fixed-point steps that invert the lens distortion for the ray table, count.
 *
 * The error falls about tenfold a step for this distortion: below 1e-9 px after 12. Valid range 4
 * .. 100 count. Source: design.
 */
#define CAM_UNDIST_ITER 12

/**
 * Vignetting: the light at a pixel is 1 / (1 + CAM_VIGNETTE r^2)^2 of that on the axis, r the
 * tangent of the ray's angle.
 *
 * 14 % less light in the corners (r^2 = 0.33). Valid range 0.0 .. 5.0. Source: assumed. Status:
 * assumed.
 */
#define CAM_VIGNETTE 0.25

/**
 * Turn of a camera about its x and y axes with the failure shift (knocked out of alignment), deg.
 *
 * 4.4 px up and sideways: rows no longer match and ranges are wrong; the vision computer has to
 * notice. Valid range 0.01 .. 10.0 deg. Source: design.
 */
#define CAM_SHIFT_DEG 0.5

/* ---- Frame timing ---------------------------------------------------------------------------- */

/**
 * Simulation steps between two exposures (160 steps: 10 frames a second), steps.
 *
 * At 40 m/s the aircraft moves 4 m between frames, a hundredth of its stopping distance; five
 * frames confirm an obstacle in half a second. Valid range 16 .. 16000 steps. Source: design.
 */
#define CAM_PERIOD_STEPS 160u

/**
 * Simulation steps from the exposure to the delivery of the frame (96 steps: 60 ms), steps.
 *
 * Read-out and transfer of a real camera; the renderer spreads its work over these steps. Must be
 * below CAM_PERIOD_STEPS and above the pieces of work of a frame, 2 x (1 + CAM_H /
 * CAM_ROWS_PER_STEP) + 1 = 71. Valid range 8 .. 16000 steps. Source: design.
 */
#define CAM_LATENCY_STEPS 96u

/**
 * Rows of one camera drawn in one simulation step, rows.
 *
 * About 0.15 ms of host time a step, a quarter of a 625 us step, so the simulator keeps real time
 * while it draws. Valid range 1 .. 4096 rows. Source: design.
 */
#define CAM_ROWS_PER_STEP 8

/* ---- Sensor and exposure --------------------------------------------------------------------- */

/**
 * Grey levels of a pixel (8 bits), count.
 *
 * Valid range 256 .. 256 count. Source: definition.
 */
#define CAM_DN_LEVELS 256

/**
 * Black level: grey level of a pixel without light, DN.
 *
 * A pedestal keeps the noise of dark pixels from being cut off at 0. Valid range 0.0 .. 64.0 DN.
 * Source: assumed: usual setting of a machine-vision sensor. Status: assumed.
 */
#define CAM_BLACK_DN 4.0

/**
 * Grey levels per electron at gain 1, DN/e-.
 *
 * Full scale (255) at a full well of 10 000 electrons. Valid range 0.0001 .. 10.0 DN/e-. Source:
 * assumed: 1/3 inch global-shutter sensor class, 3.45 um pixels binned 2 x 2. Status: assumed.
 */
#define CAM_DN_PER_E 0.0255

/**
 * Read noise of a pixel, e-.
 *
 * Valid range 0.0 .. 100.0 e-. Source: assumed: global-shutter CMOS sensor class. Status: assumed.
 */
#define CAM_READ_NOISE_E 3.0

/**
 * Grey levels per millisecond of exposure at gain 1 for unit radiance (a white surface lying in the
 * light of a clear noon), DN/ms.
 *
 * A mean scene (radiance 0.25) reaches the target grey level in 0.4 ms at noon. Valid range 1.0 ..
 * 1000000.0 DN/ms. Source: assumed: f/2.8 lens with a neutral filter. Status: assumed.
 */
#define CAM_DN_PER_MS 900.0

/**
 * Shortest exposure time, ms.
 *
 * Valid range 0.001 .. 10.0 ms. Source: assumed: global-shutter sensor class. Status: assumed.
 */
#define CAM_EXP_MIN_MS 0.02

/**
 * Longest exposure time, ms.
 *
 * At 40 m/s the aircraft moves 0.32 m in 8 ms: under a pixel for everything beyond 160 m ahead.
 * Valid range 0.1 .. 100.0 ms. Source: design.
 */
#define CAM_EXP_MAX_MS 8.0

/**
 * Largest analogue gain (24 dB).
 *
 * Valid range 1.0 .. 1000.0. Source: assumed: global-shutter CMOS sensor class. Status: assumed.
 */
#define CAM_GAIN_MAX 16.0

/**
 * Mean grey level above black the automatic exposure aims at, DN.
 *
 * A third of full scale: room for the sky and sunlit concrete above the mean. Valid range 8.0 ..
 * 250.0 DN. Source: design.
 */
#define CAM_AE_TARGET_DN 90.0

/**
 * Share of the exposure error (in stops) corrected from one frame to the next.
 *
 * Settles in about five frames (0.5 s) without overshoot. Valid range 0.01 .. 1.0. Source: design.
 */
#define CAM_AE_RATE 0.5

/**
 * Mean radiance the exposure of the first frame is set for.
 *
 * Valid range 0.01 .. 2.0. Source: design.
 */
#define CAM_AE_START_RAD 0.25

/**
 * Smallest mean grey level the automatic exposure divides by (a black picture), DN.
 *
 * Valid range 0.01 .. 10.0 DN. Source: design.
 */
#define CAM_AE_MEAN_MIN 0.5

/**
 * Smallest light the exposure of the first frame is worked out for.
 *
 * Valid range 1e-12 .. 0.001. Source: design.
 */
#define CAM_ILLUM_MIN 1.0e-9

/**
 * Seed of the pixel noise and of the rain streaks.
 *
 * With the frame number and the camera it gives every frame its own noise, the same in every run.
 * Source: design.
 */
#define CAM_NOISE_SEED 20261201uLL

/**
 * Standard normal numbers in the pixel noise table, count.
 *
 * Valid range 256 .. 1048576 count. Source: design.
 */
#define CAM_GAUSS_LUT 4096

/**
 * Low bits dropped from the 32-bit random number that picks an entry of the noise table, bits.
 *
 * 32 - 20 = 12 bits: an index below CAM_GAUSS_LUT. Valid range 0 .. 31 bits. Source: definition.
 */
#define CAM_GAUSS_DROP 20

/**
 * Largest noise scale of the command cam noise.
 *
 * Valid range 1.0 .. 1000.0. Source: design.
 */
#define CAM_NOISE_SCALE_MAX 10.0

/**
 * Share of the scene a blinded camera still sees (failure blind).
 *
 * Valid range 0.0 .. 1.0. Source: design.
 */
#define CAM_BLIND_T 0.03

/**
 * Radiance of the veil over the picture of a blinded camera.
 *
 * Twice a white surface in the sun: the picture is almost uniform, whatever the exposure. Valid
 * range 0.0 .. 100.0. Source: design.
 */
#define CAM_BLIND_L 2.0

/* ---- Light and weather ----------------------------------------------------------------------- */

/**
 * Latitude for the sun's path, deg.
 *
 * Valid range -90.0 .. 90.0 deg. Source: definition: the 3D view's SKY.LATITUDE
 * (groundstation/js/visual_config.js).
 */
#define CAM_SUN_LAT_DEG 47.0

/**
 * Declination of the sun (early May), deg.
 *
 * Valid range -23.5 .. 23.5 deg. Source: definition: the 3D view's SKY.DECLINATION.
 */
#define CAM_SUN_DEC_DEG 15.0

/**
 * Local solar time of the sun's highest point, h.
 *
 * Valid range 12.0 .. 12.0 h. Source: definition.
 */
#define CAM_NOON_H 12.0

/**
 * Hour angle the sun moves in one hour, deg/h.
 *
 * Valid range 15.0 .. 15.0 deg/h. Source: definition.
 */
#define CAM_DEG_PER_H 15.0

/**
 * Sun elevations of the daylight table, deg.
 *
 * End of astronomical, nautical and civil twilight, sunset, and three heights of the day. Valid
 * range -90.0 .. 90.0 deg. Source: standard: twilight definitions (U.S. Naval Observatory).
 */
#define CAM_LUX_EL_DEG { -18.0, -12.0, -6.0, 0.0, 6.0, 20.0, 60.0 }

/**
 * Decimal logarithm of the light on the ground at each elevation of CAM_LUX_EL_DEG, log10(lx).
 *
 * 0.001 lx on a moonless night, 3.4 lx at the end of civil twilight, 400 lx at sunset, 100 000 lx
 * at noon. Valid range -6.0 .. 6.0 log10(lx). Source: assumed: published daylight and twilight
 * illuminance tables. Status: assumed.
 */
#define CAM_LUX_LOG10 { -3.0, -2.1, 0.53, 2.6, 4.0, 4.7, 5.0 }

/**
 * Base of the decimal logarithm of the daylight table.
 *
 * Valid range 10.0 .. 10.0. Source: definition.
 */
#define CAM_TEN 10.0

/**
 * Share of the daylight a full cloud cover takes away.
 *
 * Valid range 0.0 .. 1.0. Source: assumed. Status: assumed.
 */
#define CAM_CLOUD_DIM 0.7

/**
 * Share of the daylight the heaviest rain takes away.
 *
 * Valid range 0.0 .. 1.0. Source: assumed. Status: assumed.
 */
#define CAM_RAIN_DIM 0.5

/**
 * Sun's share of the light on the ground on a clear day with a high sun (the rest comes from the
 * sky).
 *
 * Valid range 0.0 .. 1.0. Source: assumed: clear-sky direct to global ratio. Status: assumed.
 */
#define CAM_DIRECT_MAX 0.8

/**
 * Sun elevation above which its share of the light is CAM_DIRECT_MAX; below, it falls smoothly to
 * none at the horizon, deg.
 *
 * Valid range 1.0 .. 90.0 deg. Source: design.
 */
#define CAM_DIRECT_EL_DEG 15.0

/**
 * Smallest sine of the sun's elevation in the light on a wall (a sun on the horizon).
 *
 * Valid range 0.01 .. 1.0. Source: design.
 */
#define CAM_SUN_SIN_MIN 0.1

/**
 * Extinction times visibility: the contrast of a black object against the horizon falls to 2 % at
 * the visibility.
 *
 * Valid range 3.912 .. 3.912. Source: standard: Koschmieder's law, ICAO Annex 3 meteorological
 * optical range.
 */
#define CAM_KOSCHMIEDER 3.912

/**
 * Smallest visibility the extinction is worked out for, m.
 *
 * Valid range 1.0 .. 1000.0 m. Source: design.
 */
#define CAM_VIS_MIN_M 10.0

/**
 * Extinction added by the heaviest rain (rain 1): a visibility of 1100 m in the rain alone, 1/m.
 *
 * Valid range 0.0 .. 1.0 1/m. Source: assumed: heavy rain of 25 mm/h. Status: assumed.
 */
#define CAM_RAIN_EXT 0.0035

/**
 * Rain streaks in one picture in the heaviest rain, count.
 *
 * Valid range 0.0 .. 100000.0 count. Source: assumed. Status: assumed.
 */
#define CAM_RAIN_STREAKS 220.0

/**
 * Shortest rain streak, px.
 *
 * Valid range 1 .. 1000 px. Source: design.
 */
#define CAM_RAIN_LEN_MIN 4

/**
 * Spread of the rain streak lengths above the shortest, px.
 *
 * Valid range 0.0 .. 1000.0 px. Source: design.
 */
#define CAM_RAIN_LEN_RANGE 10.0

/**
 * Grey levels a streak adds in the heaviest rain, DN.
 *
 * Valid range 0.0 .. 255.0 DN. Source: assumed. Status: assumed.
 */
#define CAM_RAIN_STREAK_DN 22.0

/**
 * Cloud cover below which no cloud layer is drawn.
 *
 * Valid range 0.0 .. 1.0. Source: design.
 */
#define CAM_CLOUD_MIN_COVER 0.02

/**
 * Cloud cover from which an aircraft above the cloud base is in cloud.
 *
 * Broken or overcast: half the sky and more. Valid range 0.0 .. 1.0. Source: design.
 */
#define CAM_CLOUD_IN_COVER 0.5

/**
 * Visibility inside cloud, m.
 *
 * Valid range 5.0 .. 5000.0 m. Source: assumed: stratus. Status: assumed.
 */
#define CAM_CLOUD_VIS_M 80.0

/**
 * Size of a texel of the cloud layer's texture (it repeats every 6 km), m.
 *
 * Valid range 1.0 .. 1000.0 m. Source: design.
 */
#define CAM_CLOUD_TEXEL_M 24.0

/**
 * Cloud covers of the cloud threshold table.
 *
 * Valid range 0.0 .. 1.0. Source: design.
 */
#define CAM_CLOUD_COVER { 0.0, 0.1, 0.25, 0.5, 0.75, 0.9, 1.0 }

/**
 * Value of the cloud texture (in standard deviations) above which there is cloud, at each cover of
 * CAM_CLOUD_COVER.
 *
 * The share of a normal distribution above the value is the cover; at a full cover no gap is left.
 * Valid range -10.0 .. 10.0. Source: definition: quantiles of the normal distribution.
 */
#define CAM_CLOUD_THR { 3.5, 1.28, 0.674, 0.0, -0.674, -1.28, -3.5 }

/**
 * Width of the texture values over which a cloud's edge fades.
 *
 * Valid range 0.01 .. 10.0. Source: design.
 */
#define CAM_CLOUD_SOFT 0.5

/**
 * Radiance of a clear sky at the horizon (1: a white surface lying in the light on the ground); the
 * radiance at the horizon is also the colour of haze and fog.
 *
 * Valid range 0.0 .. 5.0. Source: assumed: clear-sky luminance of about 8000 cd/m^2 at the horizon
 * against 32 000 for white paper in the sun. Status: assumed.
 */
#define CAM_SKY_HOR 0.30

/**
 * Radiance of a clear sky overhead.
 *
 * Valid range 0.0 .. 5.0. Source: assumed. Status: assumed.
 */
#define CAM_SKY_ZEN 0.12

/**
 * Radiance of the sky under a full cloud cover at the horizon and between the clouds; with the
 * cover the sky goes from the clear values to this one.
 *
 * The CIE overcast sky is a third as bright at the horizon as overhead; lighting the ground with 1,
 * that is 0.43 at the horizon and 1.29 overhead. Valid range 0.0 .. 5.0. Source: standard: CIE
 * standard overcast sky (ISO 15469).
 */
#define CAM_SKY_OVERCAST 0.43

/**
 * Sine of the elevation at which the sky is halfway from the horizon's radiance to the zenith's.
 *
 * Valid range 0.001 .. 10.0. Source: design.
 */
#define CAM_SKY_K 0.15

/**
 * Radiance of the base of scattered cloud.
 *
 * Valid range 0.0 .. 5.0. Source: assumed. Status: assumed.
 */
#define CAM_CLOUD_L 0.60

/**
 * Radiance of the base of a full cloud cover, seen from below.
 *
 * A uniform sky of this radiance lights the ground with 1: the overcast sky is brighter than
 * anything under it; near the horizon it is seen through the haze and falls to CAM_SKY_OVERCAST.
 * Valid range 0.0 .. 5.0. Source: standard: CIE standard overcast sky (ISO 15469).
 */
#define CAM_CLOUD_L_OVERCAST 1.0

/**
 * Depth of the hazy layer of air over the aircraft through which the sky is seen, m.
 *
 * On a clear day the sky 5 deg up keeps three quarters of its own colour; in fog all of it is the
 * fog's. Valid range 10.0 .. 10000.0 m. Source: design.
 */
#define CAM_HAZE_DEPTH_M 300.0

/**
 * Radiance of the sun's disc as the lens spreads it, times the sun's share of the light.
 *
 * Far above full scale: the sun itself is always white. Valid range 0.0 .. 10000.0. Source:
 * assumed: veiling glare of a coated lens. Status: assumed.
 */
#define CAM_GLARE_K 24.0

/**
 * 1 - cosine of the angle from the sun at which the glare is half the disc's (1 deg).
 *
 * At 10 deg from the sun the glare is 0.24, as bright as the ground: the contrast there is halved.
 * Valid range 1e-07 .. 1.0. Source: assumed. Status: assumed.
 */
#define CAM_GLARE_A0 1.5e-4

/**
 * Angle between the sun and the optical axis beyond which no glare is drawn (the sun is behind the
 * lens hood), deg.
 *
 * Valid range 1.0 .. 180.0 deg. Source: design.
 */
#define CAM_GLARE_MAX_DEG 75.0

/**
 * Farthest terrain drawn, m.
 *
 * The terrain grids reach 20 km from the origin. Valid range 1000.0 .. 1000000.0 m. Source: design.
 */
#define CAM_FAR_M 40000.0

/**
 * Visibilities beyond which terrain is not drawn (0.04 % of its contrast is left).
 *
 * Valid range 0.5 .. 10.0. Source: design.
 */
#define CAM_FAR_VIS 2.0

/**
 * Steps of the table of exp(-x), count.
 *
 * Valid range 16 .. 1048576 count. Source: design.
 */
#define CAM_FOG_LUT 1024

/**
 * Extinction lengths at the end of the table of exp(-x): 6e-6 of the light is left.
 *
 * Valid range 1.0 .. 100.0. Source: design.
 */
#define CAM_FOG_X_MAX 12.0

/**
 * Entries after the last step of a table, read when blending at its end, count.
 *
 * Valid range 2 .. 2 count. Source: definition.
 */
#define CAM_LUT_GUARD 2

/**
 * Share of the light left below which the ground's texture is not worked out (under one grey
 * level).
 *
 * Valid range 0.0 .. 1.0. Source: design.
 */
#define CAM_FOG_SKIP 0.004

/* ---- Surfaces and textures ------------------------------------------------------------------- */

/**
 * Side of the fractal texture (a power of two); it repeats after that many texels, texels.
 *
 * Valid range 16 .. 4096 texels. Source: design.
 */
#define CAM_TEX_SIZE 256

/**
 * Levels of the texture: each half the side of the one before (256 down to 4 texels), count.
 *
 * Valid range 2 .. 12 count. Source: design.
 */
#define CAM_TEX_LEVELS 7

/**
 * Storage of the texture with its coarser levels (4/3 of the finest, rounded up), texels.
 *
 * Valid range 512 .. 33554432 texels. Source: design.
 */
#define CAM_TEX_TEXELS (CAM_TEX_SIZE * CAM_TEX_SIZE * 2)

/**
 * Octaves of value noise in the texture: 2, 4 .. 128 lattice cells across it, count.
 *
 * Valid range 1 .. 12 count. Source: design.
 */
#define CAM_TEX_OCTAVES 7

/**
 * Lattice cells across the texture in its coarsest octave, count.
 *
 * Valid range 1 .. 64 count. Source: design.
 */
#define CAM_TEX_CELLS0 2

/**
 * Ratio of the lattice of one octave to the one before.
 *
 * Valid range 2 .. 2. Source: definition.
 */
#define CAM_TEX_LACUNARITY 2

/**
 * Amplitude of one octave relative to the one before.
 *
 * Nearly as much contrast at every scale, so that a surface has detail a few pixels wide at any
 * range, as natural ground and weathered concrete have. Valid range 0.1 .. 1.0. Source: design.
 */
#define CAM_TEX_PERSIST 0.8

/**
 * Seed of the texture's lattice values and of the panel brightness table.
 *
 * Source: design.
 */
#define CAM_TEX_SEED 7919uLL

/**
 * Size of a texel of the fine texture on the ground and on concrete (it repeats every 64 m), m.
 *
 * Valid range 0.01 .. 100.0 m. Source: design.
 */
#define CAM_TEX_TEXEL_M 0.25

/**
 * Size of a texel of the coarse ground texture: fields and patches (it repeats every 1.5 km), m.
 *
 * Valid range 0.1 .. 1000.0 m. Source: design.
 */
#define CAM_MACRO_TEXEL_M 6.0

/**
 * Mean albedo of the ground.
 *
 * Valid range 0.01 .. 1.0. Source: assumed: grass and soil. Status: assumed.
 */
#define CAM_GROUND_ALBEDO 0.22

/**
 * Contrast of the fine ground texture (standard deviation relative to the mean).
 *
 * Valid range 0.0 .. 2.0. Source: assumed. Status: assumed.
 */
#define CAM_GROUND_TEX 0.22

/**
 * Contrast of the coarse ground texture.
 *
 * Valid range 0.0 .. 2.0. Source: assumed. Status: assumed.
 */
#define CAM_GROUND_MACRO 0.30

/**
 * Mean albedo of an obstacle's concrete.
 *
 * Valid range 0.01 .. 1.0. Source: assumed: weathered concrete 0.4 to 0.55. Status: assumed.
 */
#define CAM_CONCRETE_ALBEDO 0.50

/**
 * Contrast of the concrete's texture.
 *
 * Valid range 0.0 .. 2.0. Source: assumed. Status: assumed.
 */
#define CAM_CONCRETE_TEX 0.10

/**
 * Smallest albedo after the textures.
 *
 * Valid range 0.0 .. 1.0. Source: design.
 */
#define CAM_ALBEDO_MIN 0.02

/**
 * Width of a concrete panel, m.
 *
 * Valid range 0.5 .. 100.0 m. Source: definition: the 8 m texture of the obstacles in the 3D view.
 */
#define CAM_PANEL_W_M 8.0

/**
 * Height of a concrete panel (a storey), m.
 *
 * Valid range 0.5 .. 100.0 m. Source: design.
 */
#define CAM_PANEL_H_M 4.0

/**
 * Largest difference of a panel's albedo from the mean (each panel is a little lighter or darker).
 *
 * Valid range 0.0 .. 1.0. Source: assumed. Status: assumed.
 */
#define CAM_PANEL_VAR 0.08

/**
 * Entries of the panel brightness table, count.
 *
 * Valid range 16 .. 65536 count. Source: design.
 */
#define CAM_PANEL_LUT 256u

/**
 * Multiplier of the panel's column in the index of the panel brightness table (a prime).
 *
 * Valid range 1 .. 65535. Source: design.
 */
#define CAM_HASH_A 73u

/**
 * Multiplier of the panel's row in that index (a prime).
 *
 * Valid range 1 .. 65535. Source: design.
 */
#define CAM_HASH_B 151u

/**
 * Multiplier of the obstacle's number in that index (a prime).
 *
 * Valid range 1 .. 65535. Source: design.
 */
#define CAM_HASH_C 31u

/**
 * Width of the joints between panels, m.
 *
 * Valid range 0.0 .. 5.0 m. Source: design.
 */
#define CAM_JOINT_W_M 0.15

/**
 * Share of the light a joint takes away.
 *
 * Valid range 0.0 .. 1.0. Source: design.
 */
#define CAM_JOINT_DARK 0.5

/**
 * Shift of the texture from one face of an obstacle to the next, so that no two faces look the
 * same, m.
 *
 * Valid range 0.0 .. 1000.0 m. Source: design.
 */
#define CAM_FACE_SHIFT_M 37.3

/**
 * Shift of the texture from one obstacle to the next, m.
 *
 * Valid range 0.0 .. 1000.0 m. Source: design.
 */
#define CAM_OBST_SHIFT_M 11.7

/**
 * Largest light of the sun on a wall relative to its light on the ground (a low sun facing the
 * wall).
 *
 * Valid range 1.0 .. 100.0. Source: design.
 */
#define CAM_FACE_DIRECT_MAX 3.0

/**
 * Share of the sky's light a wall receives (it sees half the sky).
 *
 * Valid range 0.0 .. 1.0. Source: definition.
 */
#define CAM_FACE_SKY 0.5

/**
 * Light the ground throws back on a wall or under a roof, relative to the light on the ground (half
 * the ground's albedo).
 *
 * Valid range 0.0 .. 1.0. Source: design.
 */
#define CAM_FACE_BOUNCE 0.11

/**
 * Smallest cosine of incidence when the size a pixel covers on a surface is worked out (3 deg from
 * grazing).
 *
 * Valid range 0.001 .. 1.0. Source: design.
 */
#define CAM_INC_MIN 0.05

/* ---- Geometry of the renderer ---------------------------------------------------------------- */

/**
 * Half: half a pixel, the middle of two values, half the baseline.
 *
 * Valid range 0.5 .. 0.5. Source: definition.
 */
#define CAM_HALF 0.5

/**
 * A quarter: the mean of 2 x 2 texels.
 *
 * Valid range 0.25 .. 0.25. Source: definition.
 */
#define CAM_QUARTER 0.25

/**
 * Two: the tangential terms of the Brown-Conrady model, the smoothstep 3 t^2 - 2 t^3, a full size
 * from a half size.
 *
 * Valid range 2.0 .. 2.0. Source: definition.
 */
#define CAM_TWO 2.0

/**
 * Three: the smoothstep 3 t^2 - 2 t^3.
 *
 * Valid range 3.0 .. 3.0. Source: definition.
 */
#define CAM_HERMITE_3 3.0

/**
 * Nearest distance along the optical axis at which anything is drawn, m.
 *
 * Valid range 0.001 .. 10.0 m. Source: design.
 */
#define CAM_NEAR_M 0.2

/**
 * Distance that stands for the sky in the depth map, m.
 *
 * Valid range 1000000.0 .. 1e+30 m. Source: design.
 */
#define CAM_T_SKY 1.0e9

/**
 * Component of a ray's direction below which the ray runs along a surface.
 *
 * Valid range 1e-12 .. 0.001. Source: design.
 */
#define CAM_DIR_EPS 1.0e-6

/**
 * Rotation vector shorter than which no rotation is applied, rad.
 *
 * Valid range 1e-15 .. 1e-06 rad. Source: design.
 */
#define CAM_ROT_EPS 1.0e-12

/**
 * Obstacle surfaces kept for each pixel: the nearest and the next (seen beside the first's edge),
 * count.
 *
 * Valid range 2 .. 2 count. Source: definition.
 */
#define CAM_LAYERS 2

/**
 * Corners of an obstacle's box, count.
 *
 * Valid range 8 .. 8 count. Source: definition.
 */
#define CAM_BOX_CORNERS 8

/**
 * Bit of a corner's number: at the far end of the length.
 *
 * Valid range 1 .. 1. Source: definition.
 */
#define CAM_CORNER_U 1

/**
 * Bit of a corner's number: at the far side of the width.
 *
 * Valid range 2 .. 2. Source: definition.
 */
#define CAM_CORNER_V 2

/**
 * Bit of a corner's number: at the top.
 *
 * Valid range 4 .. 4. Source: definition.
 */
#define CAM_CORNER_Z 4

/**
 * Pixels added round the corners of an obstacle in the picture (its edges bow between the corners
 * through the lens), px.
 *
 * Valid range 0.0 .. 100.0 px. Source: design.
 */
#define CAM_BBOX_PAD_PX 2.0

/**
 * Apparent size below which an obstacle is searched between the pixel centres, px.
 *
 * Valid range 1.0 .. 100.0 px. Source: design.
 */
#define CAM_FINE_PX 3.0

/**
 * Places per pixel at which an obstacle thinner than a pixel is searched, count.
 *
 * Valid range 2 .. 64 count. Source: design.
 */
#define CAM_FINE_SUB 4

/**
 * Halvings that find where an obstacle's outline crosses a row: 1/64 pixel, count.
 *
 * 0.016 px, a tenth of the stereo matcher's resolution, so the outline is in the same place for
 * both cameras. Valid range 1 .. 30 count. Source: design.
 */
#define CAM_EDGE_ITER 6

/**
 * Most columns of the terrain map, count.
 *
 * Valid range 16 .. 8192 count. Source: design.
 */
#define CAM_LVL_NU 384

/**
 * Most rows of the terrain map, count.
 *
 * Valid range 16 .. 8192 count. Source: design.
 */
#define CAM_LVL_NV 288

/**
 * Columns and rows of the terrain map per unit tangent: half the cameras' focal length, px.
 *
 * Terrain is smooth over two pixels: a 30 m grid is 21 px wide at 700 m. Valid range 10.0 ..
 * 10000.0 px. Source: design.
 */
#define CAM_LVL_F_PX 250.0

/**
 * Points of a cell of the terrain map along one axis (and of a step between two neighbours), count.
 *
 * Valid range 2 .. 2 count. Source: definition.
 */
#define CAM_LVL_CELL 2

/**
 * Pixels between the border rays that size the terrain map, px.
 *
 * Valid range 1 .. 1024 px. Source: design.
 */
#define CAM_LVL_BORDER_STEP 16

/**
 * Smallest forward component of a ray on the terrain map (87 deg from the heading).
 *
 * Valid range 0.001 .. 1.0. Source: design.
 */
#define CAM_LVL_DX_MIN 0.05

/**
 * Shortest step of the march over the terrain, and its first distance, m.
 *
 * Valid range 0.01 .. 100.0 m. Source: design.
 */
#define CAM_LVL_STEP_MIN_M 1.0

/**
 * Step of the march over the terrain as a share of the distance.
 *
 * 12 m at 300 m, under half a 30 m grid cell; 220 steps to 40 km. Valid range 0.001 .. 1.0. Source:
 * design.
 */
#define CAM_LVL_STEP_REL 0.04

/**
 * Relative difference of two neighbours of the terrain map beyond which they are two surfaces (a
 * ridge in front of far ground) and are not blended.
 *
 * Valid range 0.01 .. 1.0. Source: design.
 */
#define CAM_LVL_EDGE 0.25

/* ---- Live picture (sim/cam_stream.c) --------------------------------------------------------- */

/**
 * First four bytes of a picture message.
 *
 * Source: definition: docs/icd/ground-station-protocol.md, Camera.
 */
#define CAM_STREAM_MAGIC "AZCM"

/**
 * Layout of the picture message.
 *
 * Valid range 1 .. 255. Source: definition: docs/icd/ground-station-protocol.md, Camera.
 */
#define CAM_STREAM_VERSION 1

/**
 * Bytes of the picture message before the grey levels, bytes.
 *
 * Valid range 32 .. 32 bytes. Source: definition: docs/icd/ground-station-protocol.md, Camera.
 */
#define CAM_STREAM_HEAD 32

/**
 * Flag of the picture message: the camera delivered a picture.
 *
 * Valid range 1 .. 1. Source: definition: docs/icd/ground-station-protocol.md, Camera.
 */
#define CAM_STREAM_F_VALID 0x1

/**
 * Flag of the picture message: the cameras are switched on.
 *
 * Valid range 2 .. 2. Source: definition: docs/icd/ground-station-protocol.md, Camera.
 */
#define CAM_STREAM_F_ON 0x2

/**
 * Unsent bytes of a watching client above which a picture is not queued for it, bytes.
 *
 * A page that draws slower than 10 pictures a second skips pictures instead of falling behind.
 * Valid range 65536 .. 1073741824 bytes. Source: design.
 */
#define CAM_STREAM_BACKLOG (2u * 1024u * 1024u)

/**
 * Clients that can watch the picture at one time, count.
 *
 * Valid range 1 .. 60 count. Source: design.
 */
#define CAM_STREAM_WATCHERS 8

/**
 * Size of the camera JSON object of the status message, bytes.
 *
 * Valid range 256 .. 65536 bytes. Source: design.
 */
#define CAM_JSON_MAX 640u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((CAM_W) >= 64) && ((CAM_W) <= 4096), prm_CAM_W);
AZOS_STATIC_ASSERT(((CAM_H) >= 64) && ((CAM_H) <= 4096), prm_CAM_H);
AZOS_STATIC_ASSERT(((CAM_BUFFERS) >= 2) && ((CAM_BUFFERS) <= 2), prm_CAM_BUFFERS);
AZOS_STATIC_ASSERT(((CAM_UNDIST_ITER) >= 4) && ((CAM_UNDIST_ITER) <= 100), prm_CAM_UNDIST_ITER);
AZOS_STATIC_ASSERT(((CAM_PERIOD_STEPS) >= 16u) && ((CAM_PERIOD_STEPS) <= 16000u), prm_CAM_PERIOD_STEPS);
AZOS_STATIC_ASSERT(((CAM_LATENCY_STEPS) >= 8u) && ((CAM_LATENCY_STEPS) <= 16000u), prm_CAM_LATENCY_STEPS);
AZOS_STATIC_ASSERT(((CAM_ROWS_PER_STEP) >= 1) && ((CAM_ROWS_PER_STEP) <= 4096), prm_CAM_ROWS_PER_STEP);
AZOS_STATIC_ASSERT(((CAM_DN_LEVELS) >= 256) && ((CAM_DN_LEVELS) <= 256), prm_CAM_DN_LEVELS);
AZOS_STATIC_ASSERT(((CAM_GAUSS_LUT) >= 256) && ((CAM_GAUSS_LUT) <= 1048576), prm_CAM_GAUSS_LUT);
AZOS_STATIC_ASSERT(((CAM_GAUSS_DROP) >= 0) && ((CAM_GAUSS_DROP) <= 31), prm_CAM_GAUSS_DROP);
AZOS_STATIC_ASSERT(((CAM_RAIN_LEN_MIN) >= 1) && ((CAM_RAIN_LEN_MIN) <= 1000), prm_CAM_RAIN_LEN_MIN);
AZOS_STATIC_ASSERT(((CAM_FOG_LUT) >= 16) && ((CAM_FOG_LUT) <= 1048576), prm_CAM_FOG_LUT);
AZOS_STATIC_ASSERT(((CAM_LUT_GUARD) >= 2) && ((CAM_LUT_GUARD) <= 2), prm_CAM_LUT_GUARD);
AZOS_STATIC_ASSERT(((CAM_TEX_SIZE) >= 16) && ((CAM_TEX_SIZE) <= 4096), prm_CAM_TEX_SIZE);
AZOS_STATIC_ASSERT(((CAM_TEX_LEVELS) >= 2) && ((CAM_TEX_LEVELS) <= 12), prm_CAM_TEX_LEVELS);
AZOS_STATIC_ASSERT(((CAM_TEX_TEXELS) >= 512) && ((CAM_TEX_TEXELS) <= 33554432), prm_CAM_TEX_TEXELS);
AZOS_STATIC_ASSERT(((CAM_TEX_OCTAVES) >= 1) && ((CAM_TEX_OCTAVES) <= 12), prm_CAM_TEX_OCTAVES);
AZOS_STATIC_ASSERT(((CAM_TEX_CELLS0) >= 1) && ((CAM_TEX_CELLS0) <= 64), prm_CAM_TEX_CELLS0);
AZOS_STATIC_ASSERT(((CAM_TEX_LACUNARITY) >= 2) && ((CAM_TEX_LACUNARITY) <= 2), prm_CAM_TEX_LACUNARITY);
AZOS_STATIC_ASSERT(((CAM_PANEL_LUT) >= 16u) && ((CAM_PANEL_LUT) <= 65536u), prm_CAM_PANEL_LUT);
AZOS_STATIC_ASSERT(((CAM_HASH_A) >= 1u) && ((CAM_HASH_A) <= 65535u), prm_CAM_HASH_A);
AZOS_STATIC_ASSERT(((CAM_HASH_B) >= 1u) && ((CAM_HASH_B) <= 65535u), prm_CAM_HASH_B);
AZOS_STATIC_ASSERT(((CAM_HASH_C) >= 1u) && ((CAM_HASH_C) <= 65535u), prm_CAM_HASH_C);
AZOS_STATIC_ASSERT(((CAM_LAYERS) >= 2) && ((CAM_LAYERS) <= 2), prm_CAM_LAYERS);
AZOS_STATIC_ASSERT(((CAM_BOX_CORNERS) >= 8) && ((CAM_BOX_CORNERS) <= 8), prm_CAM_BOX_CORNERS);
AZOS_STATIC_ASSERT(((CAM_CORNER_U) >= 1) && ((CAM_CORNER_U) <= 1), prm_CAM_CORNER_U);
AZOS_STATIC_ASSERT(((CAM_CORNER_V) >= 2) && ((CAM_CORNER_V) <= 2), prm_CAM_CORNER_V);
AZOS_STATIC_ASSERT(((CAM_CORNER_Z) >= 4) && ((CAM_CORNER_Z) <= 4), prm_CAM_CORNER_Z);
AZOS_STATIC_ASSERT(((CAM_FINE_SUB) >= 2) && ((CAM_FINE_SUB) <= 64), prm_CAM_FINE_SUB);
AZOS_STATIC_ASSERT(((CAM_EDGE_ITER) >= 1) && ((CAM_EDGE_ITER) <= 30), prm_CAM_EDGE_ITER);
AZOS_STATIC_ASSERT(((CAM_LVL_NU) >= 16) && ((CAM_LVL_NU) <= 8192), prm_CAM_LVL_NU);
AZOS_STATIC_ASSERT(((CAM_LVL_NV) >= 16) && ((CAM_LVL_NV) <= 8192), prm_CAM_LVL_NV);
AZOS_STATIC_ASSERT(((CAM_LVL_CELL) >= 2) && ((CAM_LVL_CELL) <= 2), prm_CAM_LVL_CELL);
AZOS_STATIC_ASSERT(((CAM_LVL_BORDER_STEP) >= 1) && ((CAM_LVL_BORDER_STEP) <= 1024), prm_CAM_LVL_BORDER_STEP);
AZOS_STATIC_ASSERT(((CAM_STREAM_VERSION) >= 1) && ((CAM_STREAM_VERSION) <= 255), prm_CAM_STREAM_VERSION);
AZOS_STATIC_ASSERT(((CAM_STREAM_HEAD) >= 32) && ((CAM_STREAM_HEAD) <= 32), prm_CAM_STREAM_HEAD);
AZOS_STATIC_ASSERT(((CAM_STREAM_F_VALID) >= 1) && ((CAM_STREAM_F_VALID) <= 1), prm_CAM_STREAM_F_VALID);
AZOS_STATIC_ASSERT(((CAM_STREAM_F_ON) >= 2) && ((CAM_STREAM_F_ON) <= 2), prm_CAM_STREAM_F_ON);
AZOS_STATIC_ASSERT(((CAM_STREAM_BACKLOG) >= 65536u) && ((CAM_STREAM_BACKLOG) <= 1073741824u), prm_CAM_STREAM_BACKLOG);
AZOS_STATIC_ASSERT(((CAM_STREAM_WATCHERS) >= 1) && ((CAM_STREAM_WATCHERS) <= 60), prm_CAM_STREAM_WATCHERS);
AZOS_STATIC_ASSERT(((CAM_JSON_MAX) >= 256u) && ((CAM_JSON_MAX) <= 65536u), prm_CAM_JSON_MAX);

#endif /* SIM_CAMERA_PARAMS_H */
