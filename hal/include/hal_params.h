/* GENERATED from params/hal.ini by tools/gen_params.py - do not edit. */
/**
 * @file hal_params.h
 * @brief Dimensions of the hardware abstraction layer interface (hal.h): lanes, actuators, engines,
 *        hydraulic systems, fuel tanks, message and memory sizes.
 *
 * These values size the arrays of the HAL interface that the flight software and every
 * HAL implementation share; changing one changes the interface. Requirements: HLR-HAL-001 to
 * HLR-HAL-008.
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/hal.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-HAL-001 hal_params.h shall define each parameter of params/hal.ini with the value
 *      and type written there, and the compilation shall stop when an integer parameter is outside
 *      its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef HAL_PARAMS_H
#define HAL_PARAMS_H

#include "azos/azos_types.h"

/* ---- Equipment ------------------------------------------------------------------------------- */

/**
 * Number of lanes of the flight control computer, count.
 *
 * Three lanes tolerate one lane failure with two-out-of-three voting. Valid range 3 .. 3 count.
 * Source: design: triplex flight control computer, HLR-FCS-002 (three lanes running the same
 * software). Status: imported.
 */
#define HAL_LANES 3u

/**
 * Number of flight-control servo actuators (HAL_ACT_*), count.
 *
 * Valid range 4 .. 4 count. Source: design: three swashplate servos and one tail-rotor pitch servo
 * (docs/design/actuators-mce.md). Status: imported.
 */
#define HAL_ACTS 4u

/**
 * Number of engines, count.
 *
 * Valid range 2 .. 2 count. Source: design: twin turboshaft helicopter
 * (docs/design/control-law-design.md, engine control). Status: imported.
 */
#define HAL_ENGINES 2u

/**
 * Channels of each engine control unit (A, B), count.
 *
 * Valid range 2 .. 2 count. Source: design: docs/design/engine-control-units.md section 2.
 */
#define HAL_ECU_CHANNELS 2u

/**
 * Number of hydraulic systems, count.
 *
 * Valid range 2 .. 2 count. Source: design: tandem servo rams on hydraulic systems 1 and 2
 * (docs/design/actuators-mce.md section 1). Status: imported.
 */
#define HAL_HYD 2u

/**
 * Number of fuel tanks: the main tank and one supply tank per engine (HAL_TANK_*), count.
 *
 * Valid range 3 .. 3 count. Source: design: fuel system of hal_fuel_t (one main tank, a supply tank
 * for each engine). Status: imported.
 */
#define HAL_FUEL_TANKS 3u

/* ---- Messages and memory --------------------------------------------------------------------- */

/**
 * Bytes of non-volatile memory available to the application, bytes.
 *
 * Holds the flight software fault log, the AZOS fault log window and the power-up NVM test word.
 * Valid range 1024 .. 65536 bytes. Source: icd: FRAM 8 KiB at I2C address 0x50
 * (docs/icd/avionics-buses.md section 6), HLR-HAL-007. Status: imported.
 */
#define HAL_NVM_SIZE 8192u

/**
 * Largest cross-channel data link message, bytes.
 *
 * Valid range 1 .. 1024 bytes. Source: icd: information field of 1 to 256 bytes of the CCDL HDLC
 * frame (docs/icd/avionics-buses.md section 4), HLR-HAL-006. Status: imported.
 */
#define HAL_CCDL_MAX 256u

/**
 * Number of cross-channel data link channels, count.
 *
 * Valid range 3 .. 3 count. Source: icd: channel byte of the CCDL HDLC frame, 0 sensors, 1 commands
 * and 2 vision (docs/icd/avionics-buses.md section 4), HLR-HAL-006, HLR-FCS-301. Status: imported.
 */
#define HAL_CCDL_CHANNELS 3u

/**
 * Largest data-bus (telemetry) message, bytes.
 *
 * Valid range 1 .. 65535 bytes. Source: design: largest telemetry block of the flight software,
 * HLR-HAL-007. Status: imported.
 */
#define HAL_BUS_MAX 1024u

/**
 * Largest maintenance-port message (text line, terminating NUL included), bytes.
 *
 * Valid range 2 .. 255 bytes. Source: design: maintenance port text line, HLR-HAL-007. Status:
 * imported.
 */
#define HAL_MAINT_MAX 96u

/**
 * Largest number of waypoints in a flight-management route, count.
 *
 * Valid range 2 .. 255 count. Source: icd: size of the route register; a route header with more
 * waypoints is fault 0x0210 (docs/icd/avionics-buses.md section 3, route segments), HLR-HAL-065.
 * Status: imported.
 */
#define HAL_ROUTE_MAX 16u

/**
 * Minimum safe altitude of a waypoint's leg when the loader declares none (hal_wpt_t::msa_cm), cm.
 *
 * The most negative code: no altitude a route can hold, so it cannot be mistaken for one. Valid
 * range -2147483648 .. -2147483648 cm. Source: icd: docs/icd/avionics-buses.md section 3, route
 * segments.
 */
#define HAL_ROUTE_MSA_NONE AZOS_S32_MIN

/**
 * Largest number of obstacles in an obstacle list from the mission data loader, count.
 *
 * Enough for a mission area with several blocks, walls and channels (a channel with a roof takes
 * three); the count is one byte on the bus and the full list takes 194 segments (under 2 s on CAN-B
 * at one segment per 10 ms). Valid range 1 .. 255 count. Source: icd: obstacle segments, a header
 * with more obstacles is fault 0x0212 (docs/icd/avionics-buses.md section 3), HLR-HAL-068.
 */
#define HAL_OBST_MAX 32u

/* ---- Structure layout ------------------------------------------------------------------------ */

/**
 * Padding after a single byte that ends a 32-bit word (hal_wpt_t, hal_route_t, hal_obstacles_t),
 * bytes.
 *
 * Keeps the structures free of implicit padding, so each byte is defined (zero). Valid range 3 .. 3
 * bytes. Source: definition: a 4-byte word less the one byte it pads. Status: imported.
 */
#define HAL_WORD_PAD_BYTES 3u

/**
 * Padding after the two bytes (kind, group) that start an obstacle (hal_obst_t), bytes.
 *
 * Keeps hal_obst_t free of implicit padding, so each byte is defined (zero). Valid range 2 .. 2
 * bytes. Source: definition: a 4-byte word less the two bytes it pads.
 */
#define HAL_OBST_PAD_BYTES 2u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((HAL_LANES) >= 3u) && ((HAL_LANES) <= 3u), prm_HAL_LANES);
AZOS_STATIC_ASSERT(((HAL_ACTS) >= 4u) && ((HAL_ACTS) <= 4u), prm_HAL_ACTS);
AZOS_STATIC_ASSERT(((HAL_ENGINES) >= 2u) && ((HAL_ENGINES) <= 2u), prm_HAL_ENGINES);
AZOS_STATIC_ASSERT(((HAL_ECU_CHANNELS) >= 2u) && ((HAL_ECU_CHANNELS) <= 2u), prm_HAL_ECU_CHANNELS);
AZOS_STATIC_ASSERT(((HAL_HYD) >= 2u) && ((HAL_HYD) <= 2u), prm_HAL_HYD);
AZOS_STATIC_ASSERT(((HAL_FUEL_TANKS) >= 3u) && ((HAL_FUEL_TANKS) <= 3u), prm_HAL_FUEL_TANKS);
AZOS_STATIC_ASSERT(((HAL_NVM_SIZE) >= 1024u) && ((HAL_NVM_SIZE) <= 65536u), prm_HAL_NVM_SIZE);
AZOS_STATIC_ASSERT(((HAL_CCDL_MAX) >= 1u) && ((HAL_CCDL_MAX) <= 1024u), prm_HAL_CCDL_MAX);
AZOS_STATIC_ASSERT(((HAL_CCDL_CHANNELS) >= 3u) && ((HAL_CCDL_CHANNELS) <= 3u), prm_HAL_CCDL_CHANNELS);
AZOS_STATIC_ASSERT(((HAL_BUS_MAX) >= 1u) && ((HAL_BUS_MAX) <= 65535u), prm_HAL_BUS_MAX);
AZOS_STATIC_ASSERT(((HAL_MAINT_MAX) >= 2u) && ((HAL_MAINT_MAX) <= 255u), prm_HAL_MAINT_MAX);
AZOS_STATIC_ASSERT(((HAL_ROUTE_MAX) >= 2u) && ((HAL_ROUTE_MAX) <= 255u), prm_HAL_ROUTE_MAX);
AZOS_STATIC_ASSERT((HAL_ROUTE_MSA_NONE) <= (-2147483648), prm_HAL_ROUTE_MSA_NONE);
AZOS_STATIC_ASSERT(((HAL_OBST_MAX) >= 1u) && ((HAL_OBST_MAX) <= 255u), prm_HAL_OBST_MAX);
AZOS_STATIC_ASSERT(((HAL_WORD_PAD_BYTES) >= 3u) && ((HAL_WORD_PAD_BYTES) <= 3u), prm_HAL_WORD_PAD_BYTES);
AZOS_STATIC_ASSERT(((HAL_OBST_PAD_BYTES) >= 2u) && ((HAL_OBST_PAD_BYTES) <= 2u), prm_HAL_OBST_PAD_BYTES);

#endif /* HAL_PARAMS_H */
