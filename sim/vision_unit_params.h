/* GENERATED from params/sim_vision.ini by tools/gen_params.py - do not edit. */
/**
 * @file vision_unit_params.h
 * @brief Constants of the simulated vision computer (sim/vision_unit.c): its links to the lanes,
 *        its navigation sources and its status message. Test equipment, host only.
 *
 * Design and test-equipment requirements: docs/design/vision.md section 10.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_vision.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_VISION_UNIT_PARAMS_H
#define SIM_VISION_UNIT_PARAMS_H

#include "bus_params.h"
#include "hal_params.h"
#include "hal_vision_params.h"
#include "azos/azos_types.h"

/* ---- Links ----------------------------------------------------------------------------------- */

/**
 * Bytes a link's transmitter queue holds, bytes.
 *
 * Two of the longest frames: a report is sent every 25 ms and leaves the queue in at most 5 ms.
 * Valid range 512 .. 65536 bytes. Source: design: docs/design/vision.md section 10.
 */
#define SVU_TX_BYTES (2u * BP_HDLC_WIRE_MAX)

/**
 * Bytes a link puts on its wire in one simulation step, bytes.
 *
 * The link's bit rate over 10 bits a byte (8N1) and 1600 steps a second: 62 at 1 Mbit/s. Valid
 * range 1 .. 1024 bytes. Source: icd: avionics-buses.md section 12.
 */
#define SVU_LINK_BYTES_STEP (HAL_VIS_LINK_BPS / 16000u)

/**
 * Bytes between two flipped bits on a corrupting link, count.
 *
 * Fewer than the shortest frame on the wire (a report without obstacles, about 27 bytes): every
 * frame gets an error and is refused by its frame check. Valid range 2 .. 100000 count. Source:
 * design: docs/design/vision.md section 10.
 */
#define SVU_CORRUPT_EVERY 13u

/* ---- Navigation sources (installations 1 and 2) ---------------------------------------------- */

/**
 * Roll error of each source, deg.
 *
 * An AHRS of the class assumed (0.1 deg). Valid range -5.0 .. 5.0 deg. Source: assumed: AHRS class.
 * Status: assumed.
 */
#define SVU_ROLL_BIAS_DEG { 0.10, -0.08 }

/**
 * Pitch error of each source, deg.
 *
 * Valid range -5.0 .. 5.0 deg. Source: assumed: AHRS class. Status: assumed.
 */
#define SVU_PITCH_BIAS_DEG { -0.06, 0.09 }

/**
 * True heading error of each source, deg.
 *
 * A magnetic heading after the variation is applied: a few tenths of a degree. Valid range -10.0 ..
 * 10.0 deg. Source: assumed: AHRS class. Status: assumed.
 */
#define SVU_HDG_BIAS_DEG { 0.25, -0.30 }

/**
 * North position error of each source, m.
 *
 * Valid range -100.0 .. 100.0 m. Source: assumed: GNSS class. Status: assumed.
 */
#define SVU_GNSS_ERR_N_M { 1.5, -1.0 }

/**
 * East position error of each source, m.
 *
 * Valid range -100.0 .. 100.0 m. Source: assumed: GNSS class. Status: assumed.
 */
#define SVU_GNSS_ERR_E_M { -1.0, 2.0 }

/**
 * Steps between two position updates of a source (10 Hz), steps.
 *
 * Valid range 1 .. 16000 steps. Source: assumed: GNSS class. Status: assumed.
 */
#define SVU_GNSS_PERIOD_STEPS 160u

/**
 * Steps by which source 2 updates after source 1, steps.
 *
 * Half a period: the two are never in step. Valid range 0 .. 16000 steps. Source: design:
 * docs/design/vision.md section 10.
 */
#define SVU_GNSS_PHASE_STEPS 80u

/**
 * Highest height a source's radar altimeter gives (2500 ft), m.
 *
 * Valid range 10.0 .. 10000.0 m. Source: assumed: radar altimeter class. Status: assumed.
 */
#define SVU_RADALT_MAX_M 760.0

/**
 * Largest heading bias the command takes, deg.
 *
 * Valid range 1.0 .. 180.0 deg. Source: definition.
 */
#define SVU_NAV_BIAS_MAX_DEG 180.0

/* ---- Unit ------------------------------------------------------------------------------------ */

/**
 * Time from a reset of the unit to its start, ms.
 *
 * As a lane (WORLD_REBOOT_DELAY_MS). Valid range 0 .. 10000 ms. Source: design:
 * docs/design/vision.md section 10.
 */
#define SVU_REBOOT_DELAY_MS 200u

/**
 * Injected failure items of the status message: the calibration, each source, each link, the false
 * detection, count.
 *
 * Valid range 1 .. 64 count. Source: definition.
 */
#define SVU_FAULT_ITEMS (1 + HAL_VIS_NAV_SOURCES + HAL_LANES + 1)

/* ---- Injected false detection ---------------------------------------------------------------- */

/**
 * Identity of the false obstacle added to the reports (`vision ghost`).
 *
 * High in the identity range: the unit hands identities out from 1 up, so a real obstacle rarely
 * has it (the false one is left out of a report that has). Valid range 1 .. 255. Source: design:
 * docs/design/sensed-obstacles.md section 7. Status: assumed.
 */
#define SVU_GHOST_ID 250u

/**
 * Half length and half width of the false obstacle, m.
 *
 * A building's size: what a false detection of the stereo looks like (vision.md section 9). Valid
 * range 1.0 .. 100.0 m. Source: design: docs/design/sensed-obstacles.md section 7. Status: assumed.
 */
#define SVU_GHOST_HALF_M 10.0

/**
 * Height of the false obstacle's top above the ground under it, m.
 *
 * Above the missions' cruise heights, so that it lies across the path. Valid range 1.0 .. 1000.0 m.
 * Source: design: docs/design/sensed-obstacles.md section 7. Status: assumed.
 */
#define SVU_GHOST_HEIGHT_M 120.0

/**
 * Confidence given with the false obstacle when the command gives none, percent.
 *
 * Valid range 0 .. 100 percent. Source: definition. Status: assumed.
 */
#define SVU_GHOST_CONF 70u

/**
 * Largest distance ahead the command takes, m.
 *
 * Valid range 1.0 .. 10000.0 m. Source: definition. Status: assumed.
 */
#define SVU_GHOST_RANGE_MAX_M 2000.0

/**
 * Longest time the command takes, s.
 *
 * Valid range 0.1 .. 86400.0 s. Source: definition. Status: assumed.
 */
#define SVU_GHOST_S_MAX 3600.0

/* ---- Status message -------------------------------------------------------------------------- */

/**
 * Largest vision object of the status message, bytes.
 *
 * Eight obstacles of about 220 bytes and the rest. Valid range 1024 .. 65536 bytes. Source: design:
 * docs/design/vision.md section 10.
 */
#define SVU_JSON_MAX 4096u

/**
 * Degrees of one position code (180 / 2^31), deg.
 *
 * Valid range 8.3819e-08 .. 8.382e-08 deg. Source: definition: hal_geo_t.
 */
#define SVU_DEG_PER_CODE 8.381903171539307e-8

/**
 * Sides of a box along each axis (and halves in a whole), count.
 *
 * Valid range 2 .. 2 count. Source: definition.
 */
#define SVU_BOX_SIDES 2

/**
 * Degrees of a turn, deg.
 *
 * Valid range 360.0 .. 360.0 deg. Source: definition.
 */
#define SVU_DEG_TURN 360.0

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((SVU_TX_BYTES) >= 512u) && ((SVU_TX_BYTES) <= 65536u), prm_SVU_TX_BYTES);
AZOS_STATIC_ASSERT(((SVU_LINK_BYTES_STEP) >= 1u) && ((SVU_LINK_BYTES_STEP) <= 1024u), prm_SVU_LINK_BYTES_STEP);
AZOS_STATIC_ASSERT(((SVU_CORRUPT_EVERY) >= 2u) && ((SVU_CORRUPT_EVERY) <= 100000u), prm_SVU_CORRUPT_EVERY);
AZOS_STATIC_ASSERT(((SVU_GNSS_PERIOD_STEPS) >= 1u) && ((SVU_GNSS_PERIOD_STEPS) <= 16000u), prm_SVU_GNSS_PERIOD_STEPS);
AZOS_STATIC_ASSERT((SVU_GNSS_PHASE_STEPS) <= 16000u, prm_SVU_GNSS_PHASE_STEPS);
AZOS_STATIC_ASSERT((SVU_REBOOT_DELAY_MS) <= 10000u, prm_SVU_REBOOT_DELAY_MS);
AZOS_STATIC_ASSERT(((SVU_FAULT_ITEMS) >= 1) && ((SVU_FAULT_ITEMS) <= 64), prm_SVU_FAULT_ITEMS);
AZOS_STATIC_ASSERT(((SVU_GHOST_ID) >= 1u) && ((SVU_GHOST_ID) <= 255u), prm_SVU_GHOST_ID);
AZOS_STATIC_ASSERT((SVU_GHOST_CONF) <= 100u, prm_SVU_GHOST_CONF);
AZOS_STATIC_ASSERT(((SVU_JSON_MAX) >= 1024u) && ((SVU_JSON_MAX) <= 65536u), prm_SVU_JSON_MAX);
AZOS_STATIC_ASSERT(((SVU_BOX_SIDES) >= 2) && ((SVU_BOX_SIDES) <= 2), prm_SVU_BOX_SIDES);

#endif /* SIM_VISION_UNIT_PARAMS_H */
