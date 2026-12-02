/* GENERATED from params/fcs_power.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_power_params.h
 * @brief Parameters of the lane power supply management of partition P0 (fcs_power.c): ride-through
 *        of power interrupts, orderly shutdown and automatic rejoin.
 *
 * The hold-up time is a property of the lane's power supply unit; the value here must be
 * the one of the hardware (the simulator's is ELEC_FCC_HOLDUP_S, params/sim_elec.ini). Design:
 * docs/design/electrical-power.md section 5.
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/fcs_power.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-PWR-001 fcs_power_params.h shall define each parameter of params/fcs_power.ini
 *      with the value and type written there, and the compilation shall stop when an integer
 *      parameter is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_POWER_PARAMS_H
#define FCS_POWER_PARAMS_H

#include "fcs_core_params.h"
#include "azos/azos_types.h"

/* ---- Lane power supply ----------------------------------------------------------------------- */

/**
 * Supply voltage below which the lane takes its supply as interrupted, V.
 *
 * the lane power supply runs on its hold-up energy below this input voltage (ELEC_PSU_MIN_V of the
 * simulated unit); well below the 22 V of normal operation and the 18 V of emergency operation of a
 * 28 V DC system. Valid range 0.0 .. 28.0 V. Source: assumed. Status: assumed.
 */
#define PWR_INT_V 16.0f

/**
 * Hold-up time of the lane power supply at full load, ms.
 *
 * of the order of the 200 ms power interruption of RTCA DO-160G section 16 (category A equipment);
 * no power supply chosen. Valid range 50 .. 10000 ms. Source: assumed. Status: assumed.
 */
#define PWR_HOLDUP_MS 200u

/**
 * Length of a supply interrupt after which the lane shuts down in order, ms.
 *
 * the hold-up time less 50 ms: eight frames to open the engage relay, announce the power-down to
 * the other lanes and write the fault record to NVM. Valid range 25 .. 10000 ms. Source: design:
 * docs/design/electrical-power.md section 5.
 */
#define PWR_SHUTDOWN_MS 150u

/**
 * PWR_SHUTDOWN_MS in 160 Hz frames, frames.
 *
 * unit conversion. Valid range 4 .. 65535 frames. Source: design: docs/design/electrical-power.md
 * section 5.
 */
#define PWR_SHUTDOWN_FRAMES FCS_FRAMES(PWR_SHUTDOWN_MS)

/**
 * Automatic rejoins of a lane after a power loss that the other lanes accept, count.
 *
 * a supply that keeps dropping is a failure: after three power-downs of a lane its next loss is
 * treated as a lane failure and needs an FCC reset. Source: design: docs/design/electrical-power.md
 * section 5.
 */
#define PWR_REJOIN_MAX 3u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((PWR_HOLDUP_MS) >= 50u) && ((PWR_HOLDUP_MS) <= 10000u), prm_PWR_HOLDUP_MS);
AZOS_STATIC_ASSERT(((PWR_SHUTDOWN_MS) >= 25u) && ((PWR_SHUTDOWN_MS) <= 10000u), prm_PWR_SHUTDOWN_MS);
AZOS_STATIC_ASSERT(((PWR_SHUTDOWN_FRAMES) >= 4u) && ((PWR_SHUTDOWN_FRAMES) <= 65535u), prm_PWR_SHUTDOWN_FRAMES);

#endif /* FCS_POWER_PARAMS_H */
