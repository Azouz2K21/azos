/* GENERATED from params/sim_obstacles.ini by tools/gen_params.py - do not edit. */
/**
 * @file obstacles_params.h
 * @brief Constants of the simulated obstacles (sim/obstacles.c): sizes and defaults of the editor's
 *        shapes, the helicopter's collision model, the check rate, the saved sets and the scenario
 *        checks. Test equipment, host only.
 *
 * Design and test-equipment requirements: docs/design/obstacles.md.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_obstacles.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_OBSTACLES_PARAMS_H
#define SIM_OBSTACLES_PARAMS_H

#include "azos/azos_types.h"

/* ---- Storage and text sizes ------------------------------------------------------------------ */

/**
 * Channels in the world at one time (each is two walls and an optional roof), count.
 *
 * A channel takes at least two of the HAL_OBST_MAX obstacles. Valid range 1 .. 255 count. Source:
 * design.
 */
#define OBS_CHANNELS_MAX 16

/**
 * Size of the obstacles JSON object of the status message, bytes.
 *
 * 32 obstacles of about 260 bytes, 16 channels of about 200 bytes and the saved set names. Valid
 * range 1024 .. 1048576 bytes. Source: design.
 */
#define OBS_JSON_MAX 16384u

/**
 * Longest name of a saved obstacle set, terminating NUL included, bytes.
 *
 * Valid range 8 .. 256 bytes. Source: design.
 */
#define OBS_NAME_TEXT 48

/**
 * Saved obstacle sets listed in the status message, count.
 *
 * Valid range 1 .. 1024 count. Source: design.
 */
#define OBS_SETS_MAX 64

/**
 * Longest folder or file path of a saved obstacle set, bytes.
 *
 * Valid range 64 .. 4096 bytes. Source: design.
 */
#define OBS_PATH_TEXT 512

/**
 * Longest line of a saved obstacle set or of an obs command, bytes.
 *
 * Valid range 64 .. 4096 bytes. Source: design.
 */
#define OBS_LINE_TEXT 256

/**
 * Longest description of a collision or of a check result, bytes.
 *
 * Valid range 32 .. 1024 bytes. Source: design.
 */
#define OBS_TEXT 160

/**
 * Largest saved obstacle set file read, bytes.
 *
 * 32 obstacles of under 200 bytes per line. Valid range 1024 .. 1048576 bytes. Source: design.
 */
#define OBS_FILE_MAX 16384

/**
 * Words of an obs command, count.
 *
 * Valid range 4 .. 64 count. Source: design.
 */
#define OBS_TOKENS 24

/**
 * File name extension of a saved obstacle set.
 *
 * Source: definition: obstacle set file format (docs/design/obstacles.md).
 */
#define OBS_EXT ".obs"

/**
 * Folder of the saved obstacle sets when the simulator is not given --obstacles.
 *
 * Source: definition: the obstacles/ folder of the repository.
 */
#define OBS_DIR_DEFAULT "obstacles"

/* ---- Shapes ---------------------------------------------------------------------------------- */

/**
 * Ratio of a half length to a length (and of a midpoint to the sum of two points).
 *
 * Valid range 0.5 .. 0.5. Source: definition.
 */
#define OBS_HALF 0.5

/**
 * Smallest half length, half width or radius of an obstacle, m.
 *
 * A 1 m obstacle cannot slip between two collision checks near it (0.48 m apart at 95 m/s). Valid
 * range 0.1 .. 10.0 m. Source: design.
 */
#define OBS_HALF_MIN_M 0.5

/**
 * Largest half length, half width or radius of an obstacle, m.
 *
 * Valid range 10.0 .. 100000.0 m. Source: icd: the range of hal_obst_t (BP_OBST_SIZE_MAX).
 */
#define OBS_HALF_MAX_M 5000.0

/**
 * Largest distance of an obstacle centre from the origin, north or east, uploaded, m.
 *
 * Obstacles farther from the origin are kept in the world but not uploaded. Valid range 1000.0 ..
 * 8000000.0 m. Source: icd: the range of hal_obst_t (BP_OBST_POS_MAX).
 */
#define OBS_POS_MAX_M 4000000.0

/**
 * Largest top of an obstacle above the ground at its centre, m.
 *
 * Valid range 10.0 .. 10000.0 m. Source: design.
 */
#define OBS_HEIGHT_MAX_M 3000.0

/**
 * Height of a block, cylinder or wall when none is given, m.
 *
 * Valid range 1.0 .. 3000.0 m. Source: design.
 */
#define OBS_HEIGHT_DEFAULT_M 60.0

/**
 * Diameter of a wire when none is given, m.
 *
 * A medium-voltage overhead conductor (ACSR 20 to 30 mm). Valid range 0.005 .. 0.2 m. Source:
 * assumed. Status: assumed.
 */
#define OBS_WIRE_DIA_M 0.025

/**
 * Thinnest wire, m.
 *
 * Valid range 0.001 .. 0.1 m. Source: design.
 */
#define OBS_WIRE_DIA_MIN_M 0.003

/**
 * Thickest wire (thicker: a block or a wall), m.
 *
 * Valid range 0.01 .. 1.0 m. Source: design.
 */
#define OBS_WIRE_DIA_MAX_M 0.2

/**
 * Height of a wire's top above the ground when none is given, m.
 *
 * A distribution line strung between 20 to 30 m poles. Valid range 1.0 .. 300.0 m. Source: assumed.
 * Status: assumed.
 */
#define OBS_WIRE_HEIGHT_M 25.0

/**
 * Thickness of a wall when none is given, m.
 *
 * Valid range 1.0 .. 100.0 m. Source: design.
 */
#define OBS_WALL_THICK_M 3.0

/**
 * Gap between the walls of a channel when none is given, m.
 *
 * Flown through by the planner with its 25 m lateral margin. Valid range 2.0 .. 2000.0 m. Source:
 * design.
 */
#define OBS_CHANNEL_GAP_M 90.0

/**
 * Smallest gap of a channel, m.
 *
 * Valid range 1.0 .. 100.0 m. Source: design.
 */
#define OBS_CHANNEL_GAP_MIN_M 2.0

/**
 * Thickness of a channel's walls when none is given, m.
 *
 * Valid range 1.0 .. 100.0 m. Source: design.
 */
#define OBS_CHANNEL_THICK_M 5.0

/**
 * Height of a channel's walls when none is given, m.
 *
 * Valid range 1.0 .. 3000.0 m. Source: design.
 */
#define OBS_CHANNEL_HEIGHT_M 100.0

/**
 * Thickness of a channel's roof (the roof's top is the walls' top), m.
 *
 * Valid range 1.0 .. 50.0 m. Source: design.
 */
#define OBS_ROOF_THICK_M 3.0

/**
 * Danger margin drawn round the obstacles when the planner does not report its own, m.
 *
 * The lateral margin the flight-management planner keeps (25 m). Valid range 0.0 .. 500.0 m.
 * Source: design: display only; the planner's margin is a flight-software parameter.
 */
#define OBS_DANGER_MARGIN_M 25.0

/* ---- Collision model of the helicopter ------------------------------------------------------- */

/**
 * Simulation steps between two collision checks near an obstacle (8 steps: 200 Hz), steps.
 *
 * At the structural speed limit (95 m/s) the aircraft moves 0.48 m between checks, less than the
 * smallest obstacle (1 m). Valid range 1 .. 1600 steps. Source: design.
 */
#define OBS_CHECK_STEPS 8u

/**
 * Simulation steps between two collision checks when every obstacle is farther than OBS_BROAD_M
 * from the reference point (40 steps: 40 Hz), steps.
 *
 * At 95 m/s the aircraft moves 2.4 m between checks: from beyond OBS_BROAD_M (12 m) it cannot come
 * within the helicopter's reach (7.1 m) before the next check. Valid range 1 .. 1600 steps. Source:
 * design.
 */
#define OBS_FAR_STEPS 40u

/**
 * Distance from the reference point to the nearest obstacle beyond which the checks run at the far
 * rate (OBS_FAR_STEPS), m.
 *
 * The farthest part of the helicopter, the tail stinger, is 7.1 m from the reference point; 12 m
 * leaves 4.9 m for the distance flown between two far checks. Valid range 8.0 .. 100.0 m. Source:
 * design.
 */
#define OBS_BROAD_M 12.0

/**
 * Golden-section steps of each distance search (along a capsule's axis; across a rotor disc,
 * nested), count.
 *
 * The search interval shrinks to 0.618^26 = 3.7e-6 of its length: 0.04 mm on the 10.2 m main rotor
 * disc. Valid range 8 .. 100 count. Source: design.
 */
#define OBS_GOLDEN_ITER 26u

/**
 * Inverse of the golden ratio, (sqrt(5) - 1) / 2: the golden-section search keeps this share of its
 * interval at each step.
 *
 * Valid range 0.6 .. 0.7. Source: definition: golden-section search (Kiefer, 1953).
 */
#define OBS_GOLDEN_INV 0.6180339887498949

/**
 * Radius of the cabin capsule, from the nose to the aft skid cross tube, m.
 *
 * Valid range 0.3 .. 3.0 m. Source: assumed: H135 class cabin about 1.6 m wide and 1.9 m high.
 * Status: assumed.
 */
#define OBS_CABIN_R_M 1.0

/**
 * Height of the cabin capsule's axis on the body z axis (down positive), m.
 *
 * Valid range -2.0 .. 2.0 m. Source: assumed. Status: assumed.
 */
#define OBS_CABIN_Z_M 0.2

/**
 * Radius of each skid tube capsule, m.
 *
 * Valid range 0.02 .. 0.5 m. Source: assumed. Status: assumed.
 */
#define OBS_SKID_R_M 0.1

/**
 * Radius of the tail boom capsule, from the aft cross tube to the stinger, m.
 *
 * Valid range 0.1 .. 2.0 m. Source: assumed. Status: assumed.
 */
#define OBS_BOOM_R_M 0.4

/**
 * Height of the tail boom's front end on the body z axis (down positive), m.
 *
 * Valid range -3.0 .. 2.0 m. Source: assumed. Status: assumed.
 */
#define OBS_BOOM_Z_M (-0.2)

/**
 * Radius of the tail rotor capsule (ducted rotor with its shroud), at the tail rotor arm, m.
 *
 * Valid range 0.2 .. 2.0 m. Source: assumed: H135 class ducted tail rotor of about 1 m diameter.
 * Status: assumed.
 */
#define OBS_TR_R_M 0.6

/**
 * Top of the vertical fin above the tail rotor on the body z axis (down positive), m.
 *
 * Valid range -5.0 .. 0.0 m. Source: assumed. Status: assumed.
 */
#define OBS_FIN_TOP_Z_M (-2.2)

/**
 * Height of the skids above the ground that counts as airborne for the landing check, m.
 *
 * Valid range 0.5 .. 50.0 m. Source: design.
 */
#define OBS_AIRBORNE_M 3.0

/**
 * Ground speed below which a landed aircraft counts as stopped for the landing check, m/s.
 *
 * Valid range 0.1 .. 10.0 m/s. Source: design.
 */
#define OBS_STOPPED_MPS 1.0

/* ---- Scenario checks ------------------------------------------------------------------------- */

/**
 * Checks of one scenario, count.
 *
 * Valid range 1 .. 64 count. Source: design.
 */
#define OBS_CHECKS_MAX 8

/**
 * Largest radius of a landing check, m.
 *
 * Valid range 10.0 .. 100000.0 m. Source: design.
 */
#define OBS_LANDED_R_MAX_M 10000.0

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((OBS_CHANNELS_MAX) >= 1) && ((OBS_CHANNELS_MAX) <= 255), prm_OBS_CHANNELS_MAX);
AZOS_STATIC_ASSERT(((OBS_JSON_MAX) >= 1024u) && ((OBS_JSON_MAX) <= 1048576u), prm_OBS_JSON_MAX);
AZOS_STATIC_ASSERT(((OBS_NAME_TEXT) >= 8) && ((OBS_NAME_TEXT) <= 256), prm_OBS_NAME_TEXT);
AZOS_STATIC_ASSERT(((OBS_SETS_MAX) >= 1) && ((OBS_SETS_MAX) <= 1024), prm_OBS_SETS_MAX);
AZOS_STATIC_ASSERT(((OBS_PATH_TEXT) >= 64) && ((OBS_PATH_TEXT) <= 4096), prm_OBS_PATH_TEXT);
AZOS_STATIC_ASSERT(((OBS_LINE_TEXT) >= 64) && ((OBS_LINE_TEXT) <= 4096), prm_OBS_LINE_TEXT);
AZOS_STATIC_ASSERT(((OBS_TEXT) >= 32) && ((OBS_TEXT) <= 1024), prm_OBS_TEXT);
AZOS_STATIC_ASSERT(((OBS_FILE_MAX) >= 1024) && ((OBS_FILE_MAX) <= 1048576), prm_OBS_FILE_MAX);
AZOS_STATIC_ASSERT(((OBS_TOKENS) >= 4) && ((OBS_TOKENS) <= 64), prm_OBS_TOKENS);
AZOS_STATIC_ASSERT(((OBS_CHECK_STEPS) >= 1u) && ((OBS_CHECK_STEPS) <= 1600u), prm_OBS_CHECK_STEPS);
AZOS_STATIC_ASSERT(((OBS_FAR_STEPS) >= 1u) && ((OBS_FAR_STEPS) <= 1600u), prm_OBS_FAR_STEPS);
AZOS_STATIC_ASSERT(((OBS_GOLDEN_ITER) >= 8u) && ((OBS_GOLDEN_ITER) <= 100u), prm_OBS_GOLDEN_ITER);
AZOS_STATIC_ASSERT(((OBS_CHECKS_MAX) >= 1) && ((OBS_CHECKS_MAX) <= 64), prm_OBS_CHECKS_MAX);

#endif /* SIM_OBSTACLES_PARAMS_H */
