/* GENERATED from params/sim_bcu.ini by tools/gen_params.py - do not edit. */
/**
 * @file bcu_host_params.h
 * @brief Constants of the simulator's model of the backup control unit's computer and sensors
 *        (sim/bcu_host.c). Not airborne software.
 *
 * The errors of the unit's own rate gyros and inceptor sensors are class figures of small
 * MEMS gyros and of position sensors read by a 16-bit converter; no unit has been chosen.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_bcu.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_BCU_HOST_PARAMS_H
#define SIM_BCU_HOST_PARAMS_H

#include "phys_params.h"
#include "azos/azos_types.h"

/* ---- Computer -------------------------------------------------------------------------------- */

/**
 * Simulator steps per frame of the backup control unit, steps.
 *
 * BCU_FRAME_US (5000 us) / the 625 us simulator step. Valid range 1 .. 64 steps. Source: design:
 * docs/design/backup-fcs.md section 2.
 */
#define BCUH_TICKS_PER_FRAME 8u

/**
 * Simulator steps without a toggle of the watchdog output after which the unit's watchdog bites,
 * steps.
 *
 * 15 ms, three frames of the unit: one late frame is not a stopped processor. Assumed: no watchdog
 * is defined for this unit (docs/design/assumed-data.md). Valid range 9 .. 1024 steps. Source:
 * design: docs/design/backup-fcs.md section 10. Status: assumed.
 */
#define BCUH_WDG_TICKS 24u

/**
 * Simulator steps the watchdog holds the unit in reset before its software starts again, steps.
 *
 * 100 ms: a reset pulse and the start of a small processor without an operating system. Assumed
 * (docs/design/assumed-data.md); the outage of the backup after a restart is this, the 15 ms before
 * it and the 50 ms of BCU_ENGAGE_FRAMES after it. Valid range 1 .. 16000 steps. Source: design:
 * docs/design/backup-fcs.md section 10. Status: assumed.
 */
#define BCUH_RESTART_TICKS 160u

/**
 * Simulator steps added to each frame of the unit while the "clock" failure is injected, steps.
 *
 * a frame of 6.25 ms, 25 % long: outside the 10 % of BCU_OSC_TOL, inside the watchdog's 15 ms.
 * Valid range 1 .. 64 steps. Source: design: docs/design/backup-fcs.md section 10.
 */
#define BCUH_CLOCK_SLOW_TICKS 2u

/**
 * Time the BACKUP RESET button stays pressed after the "bcu reset" command, s.
 *
 * twice the 0.5 s the unit asks for (BCU_RESET_FRAMES). Valid range 0.1 .. 10.0 s. Source: design:
 * docs/design/backup-fcs.md section 6.
 */
#define BCUH_RESET_HOLD_S 1.0

/**
 * Seed of the unit's sensor errors.
 *
 * any fixed value: the errors are the same in every run. Valid range 1 .. 0xFFFFFFFF. Source:
 * design: docs/design/backup-fcs.md section 6.
 */
#define BCUH_SEED 0xBC01u

/**
 * Rounding to the nearest count.
 *
 * definition. Valid range 0.5 .. 0.5. Source: definition.
 */
#define BCUH_ROUND 0.5

/* ---- Sensor errors --------------------------------------------------------------------------- */

/**
 * Bias of a backup rate gyro, 1 sigma, deg/s.
 *
 * class figure of an industrial MEMS gyro without calibration over temperature. Valid range 0.0 ..
 * 10.0 deg/s. Source: assumed. Status: assumed.
 */
#define BCUH_GYRO_BIAS_DPS 0.2

/**
 * Noise of a backup rate gyro per sample, 1 sigma, deg/s.
 *
 * class figure at a 200 Hz sample rate. Valid range 0.0 .. 10.0 deg/s. Source: assumed. Status:
 * assumed.
 */
#define BCUH_GYRO_NOISE_DPS 0.05

/**
 * Offset of a backup inceptor sensor, of full travel, 1 sigma.
 *
 * rigging and sensor tolerance. Valid range 0.0 .. 0.1. Source: assumed. Status: assumed.
 */
#define BCUH_INCEPT_OFFSET 0.003

/**
 * Noise of a backup inceptor sensor per sample, of full travel, 1 sigma.
 *
 * a few counts of a 16-bit converter. Valid range 0.0 .. 0.1. Source: assumed. Status: assumed.
 */
#define BCUH_INCEPT_NOISE 0.0005

/**
 * Status word of the gyro unit with the injected failure.
 *
 * any value but 0. Valid range 1 .. 255. Source: design: docs/design/backup-fcs.md section 6.
 */
#define BCUH_GYRO_FAIL_STATUS 1u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((BCUH_TICKS_PER_FRAME) >= 1u) && ((BCUH_TICKS_PER_FRAME) <= 64u), prm_BCUH_TICKS_PER_FRAME);
AZOS_STATIC_ASSERT(((BCUH_WDG_TICKS) >= 9u) && ((BCUH_WDG_TICKS) <= 1024u), prm_BCUH_WDG_TICKS);
AZOS_STATIC_ASSERT(((BCUH_RESTART_TICKS) >= 1u) && ((BCUH_RESTART_TICKS) <= 16000u), prm_BCUH_RESTART_TICKS);
AZOS_STATIC_ASSERT(((BCUH_CLOCK_SLOW_TICKS) >= 1u) && ((BCUH_CLOCK_SLOW_TICKS) <= 64u), prm_BCUH_CLOCK_SLOW_TICKS);
AZOS_STATIC_ASSERT((BCUH_SEED) >= 1u, prm_BCUH_SEED);
AZOS_STATIC_ASSERT(((BCUH_GYRO_FAIL_STATUS) >= 1u) && ((BCUH_GYRO_FAIL_STATUS) <= 255u), prm_BCUH_GYRO_FAIL_STATUS);

#endif /* SIM_BCU_HOST_PARAMS_H */
