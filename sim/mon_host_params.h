/* GENERATED from params/sim_mon.ini by tools/gen_params.py - do not edit. */
/**
 * @file mon_host_params.h
 * @brief Constants of the simulator's model of the lane monitors' computers, relays and links
 *        (sim/mon_host.c). Not airborne software.
 *
 * Each monitor reads its lane's sensors as the lane's sensor model gives them (sim/sensors.c),
 * through its own receivers; its relay is latching and in series with the lane's engage relay.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_mon.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_MON_HOST_PARAMS_H
#define SIM_MON_HOST_PARAMS_H

#include "phys_params.h"
#include "azos/azos_types.h"

/* ---- Computer -------------------------------------------------------------------------------- */

/**
 * Simulator steps per frame of a lane monitor, steps.
 *
 * MON_FRAME_US (5000 us) / the 625 us simulator step. Valid range 1 .. 64 steps. Source: design:
 * docs/design/lane-monitor.md section 3.
 */
#define MONH_TICKS_PER_FRAME 8u

/**
 * Frames without a toggle of the watchdog output after which the monitor's watchdog bites, frames.
 *
 * 15 ms: the hardware then disables the trip coil and the status frames (fail passive). Valid range
 * 1 .. 255 frames. Source: design: docs/design/lane-monitor.md section 9.
 */
#define MONH_WDG_FRAMES 3u

/**
 * Oscillator counts per frame, as a share of the nominal, while the "clock" failure is injected.
 *
 * the monitor's frame clock runs 18 % fast: three times the tolerance of its check. Valid range 0.1
 * .. 2.0. Source: design: docs/design/lane-monitor.md section 12.
 */
#define MONH_CLOCK_FAULT 0.85

/**
 * Time the MON RESET button stays pressed after the "mon reset" command, s.
 *
 * twice the 0.5 s the monitor asks for (MON_RESET_FRAMES). Valid range 0.1 .. 10.0 s. Source:
 * design: docs/design/lane-monitor.md section 8.
 */
#define MONH_RESET_HOLD_S 1.0

/**
 * Added before floor() to round a value to the nearest count, count.
 *
 * round half up. Valid range 0.5 .. 0.5 count. Source: definition: rounding.
 */
#define MONH_ROUND 0.5

/* ---- Measurement (verification only) --------------------------------------------------------- */

/**
 * Longest line of the margin statistics (AZOS_MON_STATS), chars.
 *
 * one test case's name and twelve numbers. Valid range 64 .. 4096 chars. Source: design:
 * docs/design/lane-monitor.md section 13.
 */
#define MONH_STATS_LINE 256u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((MONH_TICKS_PER_FRAME) >= 1u) && ((MONH_TICKS_PER_FRAME) <= 64u), prm_MONH_TICKS_PER_FRAME);
AZOS_STATIC_ASSERT(((MONH_WDG_FRAMES) >= 1u) && ((MONH_WDG_FRAMES) <= 255u), prm_MONH_WDG_FRAMES);
AZOS_STATIC_ASSERT(((MONH_STATS_LINE) >= 64u) && ((MONH_STATS_LINE) <= 4096u), prm_MONH_STATS_LINE);

#endif /* SIM_MON_HOST_PARAMS_H */
