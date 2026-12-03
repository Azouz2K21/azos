/* GENERATED from params/sim_ecu.ini by tools/gen_params.py - do not edit. */
/**
 * @file ecu_host_params.h
 * @brief Constants of the simulator's model of the engine control units: two units of two channels,
 *        their power, sensors, discretes, selection hardware, watchdogs and links, and the fuel
 *        metering unit's torque motor (sim/ecu_host.c). Not airborne software.
 *
 * Each channel reads its engine's N1, TOT and torque (heli.c), N2 (drivetrain.c), the
 * collective lever, its engine switch and the weight-on-wheels contact, and runs the unit's
 * software (apps/ecu) once per ECU_FRAME_US. Design: docs/design/engine-control-units.md.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_ecu.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_ECU_HOST_PARAMS_H
#define SIM_ECU_HOST_PARAMS_H

#include "phys_params.h"
#include "azos/azos_types.h"

/* ---- Computer -------------------------------------------------------------------------------- */

/**
 * Simulator steps per frame of an engine control unit channel, steps.
 *
 * ECU_FRAME_US (5000 us) / the 625 us simulator step. Valid range 1 .. 64 steps. Source: design:
 * docs/design/engine-control-units.md section 3.
 */
#define ECUH_TICKS_PER_FRAME 8u

/**
 * Frames without a toggle of the watchdog output after which a channel's watchdog bites, frames.
 *
 * 15 ms (docs/icd/engine-bus.md section 4): the hardware then drops the channel's coil drive,
 * HEALTHY and caution outputs. Valid range 1 .. 255 frames. Source: icd: docs/icd/engine-bus.md
 * section 4.
 */
#define ECUH_WDG_FRAMES 3u

/**
 * N1 above which the engine's permanent-magnet alternator powers both channels of its unit, %.
 *
 * an alternator on the accessory gearbox gives enough power well below idle; the aircraft buses
 * only power the unit for the start. Valid range 20 .. 66 %. Source: assumed:
 * docs/design/assumed-data.md (engine control units). Status: assumed.
 */
#define ECUH_PMA_N1 40.0

/* ---- Commands and statistics ----------------------------------------------------------------- */

/**
 * Length of the text of the first disagreement kept by the shadow statistics, characters.
 *
 * one line of a test report. Valid range 32 .. 256 characters. Source: definition.
 */
#define ECUH_STATS_LINE 96u

/**
 * Fuel demand difference between the unit in control and the lanes counted as a disagreement in
 * shadow mode, 1.
 *
 * 5 % of the range: the two run the same law on the same engine, a few frames apart. Valid range
 * 0.001 .. 0.5 1. Source: design: docs/design/engine-control-units.md section 10.
 */
#define ECUH_SHADOW_WF_TOL 0.05

/* ---- Sensors of the unit --------------------------------------------------------------------- */

/**
 * Lag of the unit's torquemeter and its input filter, ms.
 *
 * the unit's torque reading is no longer ideal: first-order lag, then the white noise and the
 * resolution of the torquemeter channel of the sensor error models (NZP_TQ_WHITE 0.3 % 1 sigma,
 * NZP_TQ_LSB 0.1 %), at the noise level set in the simulator (off: ideal). No data of a torquemeter
 * or of the unit's input circuit: the engine supplier's to confirm. Valid range 0 .. 100 ms.
 * Source: assumed: docs/design/assumed-data.md (engine control units). Status: assumed.
 */
#define ECUH_TQ_TAU_MS 20u

/**
 * Stream number of the torquemeter noise of ENG 1 channel A; the other channels follow.
 *
 * a random stream of its own for each channel, apart from the lanes' sensors. Valid range 0 ..
 * 0xFFFF. Source: definition.
 */
#define ECUH_TQ_STREAM 0xEC0u

/* ---- Engine annunciator ---------------------------------------------------------------------- */

/**
 * Longest time the TEST discrete of a channel keeps the ENG n FUEL REV lamp from lighting MASTER
 * CAUTION (on the ground only): the timer of the engine annunciator, ms.
 *
 * agreed with the project lead: the test (3 s without coil current, at most 0.5 s for the valve to
 * come back) plus 0.5 s; a channel that holds its TEST discrete longer does not hide a reversion.
 * Valid range 3500 .. 6000 ms. Source: assumed: docs/design/assumed-data.md (engine control units).
 * Status: assumed.
 */
#define ECUH_TEST_HOLD_MS 4000u

/**
 * After a simulator start with an engine running: time its fuel metering unit holds its flow
 * without reverting while the channels of its unit come up, ms.
 *
 * a simulator start in flight stands for a flight in progress, in which the units were already
 * running; their power-up self-test (100 ms) at that instant is an artefact of the start and must
 * not put the engines on their reversion governors and raise ENG n FUEL REV. Three self-test times;
 * a unit that has not come up by then is taken as failed. Valid range 150 .. 1000 ms. Source:
 * definition.
 */
#define ECUH_START_GRACE_MS 300u

/**
 * Frames of a channel between two looks at the lanes' fault logs for an engine exceedance fault
 * (the exceedance survey of the test suite), frames.
 *
 * every 100 ms: a logged fault stays in the log. Valid range 1 .. 200 frames. Source: definition.
 */
#define ECUH_LANE_SCAN 20u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((ECUH_TICKS_PER_FRAME) >= 1u) && ((ECUH_TICKS_PER_FRAME) <= 64u), prm_ECUH_TICKS_PER_FRAME);
AZOS_STATIC_ASSERT(((ECUH_WDG_FRAMES) >= 1u) && ((ECUH_WDG_FRAMES) <= 255u), prm_ECUH_WDG_FRAMES);
AZOS_STATIC_ASSERT(((ECUH_STATS_LINE) >= 32u) && ((ECUH_STATS_LINE) <= 256u), prm_ECUH_STATS_LINE);
AZOS_STATIC_ASSERT((ECUH_TQ_TAU_MS) <= 100u, prm_ECUH_TQ_TAU_MS);
AZOS_STATIC_ASSERT((ECUH_TQ_STREAM) <= (0xFFFF), prm_ECUH_TQ_STREAM);
AZOS_STATIC_ASSERT(((ECUH_TEST_HOLD_MS) >= 3500u) && ((ECUH_TEST_HOLD_MS) <= 6000u), prm_ECUH_TEST_HOLD_MS);
AZOS_STATIC_ASSERT(((ECUH_START_GRACE_MS) >= 150u) && ((ECUH_START_GRACE_MS) <= 1000u), prm_ECUH_START_GRACE_MS);
AZOS_STATIC_ASSERT(((ECUH_LANE_SCAN) >= 1u) && ((ECUH_LANE_SCAN) <= 200u), prm_ECUH_LANE_SCAN);

#endif /* SIM_ECU_HOST_PARAMS_H */
