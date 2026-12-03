/* GENERATED from params/fcs_engine.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_engine_params.h
 * @brief Thresholds, times, gains, fuel schedules and limits of the engine control of partition P1
 *        (fcs_engine.c): start sequence, idle, rotor-speed governor, topping loops, torque sharing,
 *        one engine inoperative, failure detection and relight.
 *
 * The values were the hand-written constants of fcs_engine.c. They are described and
 * justified in docs/design/control-law-design.md section 6 (FADEC). Fuel is the normalised fuel
 * demand, 0 (none) to 1 (full); N1, torque and rotor speed NR are in percent of their rated
 * values. Frame counts are full-rate frames (160 Hz) through FCS_FRAMES().
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/fcs_engine.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-ENGINE-001 fcs_engine_params.h shall define each parameter of
 *      params/fcs_engine.ini with the value and type written there, and the compilation shall stop
 *      when an integer parameter is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_ENGINE_PARAMS_H
#define FCS_ENGINE_PARAMS_H

#include "fcs_core_params.h"
#include "azos/azos_types.h"

/* ---- Start sequence -------------------------------------------------------------------------- */

/**
 * N1 at which ignition and fuel are switched on during a start (CRANK to LIGHTOFF), %.
 *
 * Valid range 0 .. 100 %. Source: design: docs/design/control-law-design.md section 6.2. Status:
 * imported.
 */
#define FCS_ENG_N1_FUEL_ON 12.0f

/**
 * N1 above which the starter is cut out in ACCEL, %.
 *
 * Valid range 0 .. 100 %. Source: design: docs/design/control-law-design.md section 6.1. Status:
 * imported.
 */
#define FCS_ENG_N1_STARTER_OFF 50.0f

/**
 * N1 at which a start or relight is complete (to IDLE or FLY), and at or above which an engine
 * found running is taken over, %.
 *
 * Valid range 0 .. 100 %. Source: design: docs/design/control-law-design.md section 6.2, 6.7.
 * Status: imported.
 */
#define FCS_ENG_N1_IDLE_REACHED 66.0f

/**
 * TOT above which light-off is seen (LIGHTOFF to ACCEL), deg C.
 *
 * Valid range 0 .. 1000 deg C. Source: design: docs/design/control-law-design.md section 6.2.
 * Status: imported.
 */
#define FCS_ENG_TOT_LIGHTOFF 300.0f

/**
 * TOT limit during a start: above it the start aborts (HOT), deg C.
 *
 * The Arrius 2B2 starting limit without time limit; the 910 deg C allowed for 5 s covers the
 * overshoot while the fuel is cut and the engine is motored. A normal start of the model peaks at
 * 697 deg C at 15 deg C and 776 deg C at 40 deg C. Valid range 0 .. 1000 deg C. Source: datasheet:
 * EASA TCDS E.029 Arrius 2 series, Issue 09 (15 March 2019), page 9, IV.2.1 (Arrius 2B2 starting:
 * 819 deg C unlimited, 910 deg C for 5 s).
 */
#define FCS_ENG_TOT_START_MAX 819.0f

/**
 * Smallest N1 rise in a hung-start window (FCS_ENG_HUNG_FRAMES) of ACCEL, %.
 *
 * Valid range 0 .. 100 %. Source: design: docs/design/control-law-design.md section 6.2. Status:
 * imported.
 */
#define FCS_ENG_N1_HUNG_RISE 1.0f

/**
 * Time allowed for the starter to bring N1 to FCS_ENG_N1_FUEL_ON (15 s), frames.
 *
 * Within the 16-bit state timer. Valid range 1 .. 65535 frames. Source: design:
 * docs/design/control-law-design.md section 6.2. Status: imported.
 */
#define FCS_ENG_CRANK_FRAMES FCS_FRAMES(15000u)

/**
 * Time allowed for light-off after fuel on (10 s), frames.
 *
 * Within the 16-bit state timer. Valid range 1 .. 65535 frames. Source: design:
 * docs/design/control-law-design.md section 6.2. Status: imported.
 */
#define FCS_ENG_LIGHTOFF_FRAMES FCS_FRAMES(10000u)

/**
 * Hung-start window: N1 is checked once per window of ACCEL (10 s), frames.
 *
 * Within the 16-bit state timer. Valid range 1 .. 65535 frames. Source: design:
 * docs/design/control-law-design.md section 6.2. Status: imported.
 */
#define FCS_ENG_HUNG_FRAMES FCS_FRAMES(10000u)

/**
 * Time allowed for a whole start, from CRANK (45 s), frames.
 *
 * Within the 16-bit start timer. Valid range 1 .. 65535 frames. Source: design:
 * docs/design/control-law-design.md section 6.2. Status: imported.
 */
#define FCS_ENG_START_FRAMES FCS_FRAMES(45000u)

/**
 * Dry motoring after an aborted start (10 s), frames.
 *
 * Blows out the unburnt fuel. Valid range 1 .. 65535 frames. Source: design:
 * docs/design/control-law-design.md section 6.2. Status: imported.
 */
#define FCS_ENG_MOTOR_FRAMES FCS_FRAMES(10000u)

/**
 * Fuel demand at light-off.
 *
 * Valid range 0 .. 1. Source: design: docs/design/control-law-design.md section 6.1. Status:
 * imported.
 */
#define FCS_ENG_WF_START 0.12f

/**
 * Rise of the start fuel demand in LIGHTOFF and ACCEL, 1/s.
 *
 * Valid range 0 .. 1 1/s. Source: design: docs/design/control-law-design.md section 6.1. Status:
 * imported.
 */
#define FCS_ENG_WF_START_RAMP 0.02f

/**
 * N1 above which ACCEL steers the fuel toward the idle N1 instead of ramping it, %.
 *
 * Valid range 0 .. 100 %. Source: design: docs/design/control-law-design.md section 6.1. Status:
 * imported.
 */
#define FCS_ENG_ACCEL_N1_IDLE 60.0f

/**
 * Multiplier of FCS_ENG_K_IDLE_P for the steering toward the idle N1 in ACCEL.
 *
 * 0.1 fuel per % of N1 error per second (LLR-FCS-ENG-019). Valid range 0 .. 100. Source: design:
 * docs/design/control-law-design.md section 6.1. Status: imported.
 */
#define FCS_ENG_ACCEL_IDLE_GAIN 10.0f

/* ---- Idle ------------------------------------------------------------------------------------ */

/**
 * Ground-idle N1, the reference of the idle governor, %.
 *
 * Valid range 0 .. 100 %. Source: design: docs/design/control-law-design.md section 6.1. Status:
 * imported.
 */
#define FCS_ENG_N1_IDLE_REF 70.0f

/**
 * Idle governor proportional gain, fuel per % of N1, 1/%.
 *
 * Valid range 0 .. 1 1/%. Source: design: docs/design/control-law-design.md section 6.1. Status:
 * imported.
 */
#define FCS_ENG_K_IDLE_P 0.01f

/**
 * Idle governor integral gain, fuel per % of N1 per second, 1/(% s).
 *
 * Valid range 0 .. 1 1/(% s). Source: design: docs/design/control-law-design.md section 6.1.
 * Status: imported.
 */
#define FCS_ENG_K_IDLE_I 0.02f

/**
 * Lower limit of the idle governor integrator, fuel.
 *
 * Valid range 0 .. 1. Source: design: docs/design/control-law-design.md section 6.1. Status:
 * imported.
 */
#define FCS_ENG_IDLE_INT_MIN 0.1f

/**
 * Upper limit of the idle governor integrator, fuel.
 *
 * Valid range 0 .. 1. Source: design: docs/design/control-law-design.md section 6.1. Status:
 * imported.
 */
#define FCS_ENG_IDLE_INT_MAX 0.6f

/**
 * Fuel demand when control of an engine found running is resumed with the switch at IDLE.
 *
 * Valid range 0 .. 1. Source: design: docs/design/control-law-design.md section 6.7. Status:
 * imported.
 */
#define FCS_ENG_WF_RESUME_IDLE 0.3f

/* ---- Rotor-speed governor -------------------------------------------------------------------- */

/**
 * Governed rotor speed, %.
 *
 * Valid range 0 .. 120 %. Source: design: docs/design/control-law-design.md section 6.3. Status:
 * imported.
 */
#define FCS_ENG_NR_REF 100.0f

/**
 * Rise of the governor reference at rotor run-up, %/s.
 *
 * Paces a run-up from idle instead of saturating the fuel. Valid range 0 .. 100 %/s. Source:
 * design: docs/design/control-law-design.md section 6.3. Status: imported.
 */
#define FCS_ENG_NR_RAMP 5.0f

/**
 * Time constant of the rotor speed rate filter, s.
 *
 * At least one frame (FCS_DT). Valid range 0.00625 .. 10 s. Source: design:
 * docs/design/control-law-design.md section 6. Status: imported.
 */
#define FCS_ENG_NR_DOT_TAU 0.05f

/**
 * Governor proportional gain, fuel per % of NR, 1/%.
 *
 * Valid range 0 .. 1 1/%. Source: design: docs/design/control-law-design.md section 6.3. Status:
 * imported.
 */
#define FCS_ENG_K_GOV_P 0.03f

/**
 * Governor integral gain, fuel per % of NR per second, 1/(% s).
 *
 * Valid range 0 .. 1 1/(% s). Source: design: docs/design/control-law-design.md section 6.3.
 * Status: imported.
 */
#define FCS_ENG_K_GOV_I 0.04f

/**
 * Governor rotor-speed-rate damping, fuel per %/s of reference rate minus rotor speed rate, s/%.
 *
 * Damps the slow oscillation of the PI loop against the engine and rotor lags. Valid range 0 .. 1
 * s/%. Source: design: docs/design/control-law-design.md section 6.3. Status: imported.
 */
#define FCS_ENG_K_GOV_D 0.02f

/**
 * Limit of the governor integrator, plus or minus, fuel.
 *
 * Valid range 0 .. 1. Source: design: docs/design/control-law-design.md section 6.3. Status:
 * imported.
 */
#define FCS_ENG_GOV_INT_MAX 0.5f

/**
 * Fuel feedforward at flat pitch.
 *
 * With FCS_ENG_WF_FF1 within 0.03 of the trim fuel in hover and cruise. Valid range 0 .. 1. Source:
 * design: docs/design/control-law-design.md section 6.3. Status: imported.
 */
#define FCS_ENG_WF_FF0 0.47f

/**
 * Fuel feedforward per unit of collective axis command.
 *
 * Valid range 0 .. 1. Source: design: docs/design/control-law-design.md section 6.3. Status:
 * imported.
 */
#define FCS_ENG_WF_FF1 0.36f

/* ---- Fuel limits ----------------------------------------------------------------------------- */

/**
 * Largest rise of the fuel demand while running, 1/s.
 *
 * Valid range 0 .. 10 1/s. Source: design: docs/design/control-law-design.md section 6.1. Status:
 * imported.
 */
#define FCS_ENG_WF_ACC 0.5f

/**
 * Largest fall of the fuel demand while running, 1/s.
 *
 * Valid range 0 .. 10 1/s. Source: design: docs/design/control-law-design.md section 6.1. Status:
 * imported.
 */
#define FCS_ENG_WF_DEC 0.8f

/**
 * Least fuel demand while running (flame-out protection).
 *
 * Valid range 0 .. 1. Source: design: docs/design/control-law-design.md section 6.1. Status:
 * imported.
 */
#define FCS_ENG_WF_MIN_RUN 0.18f

/* ---- Topping loops and flight idle ----------------------------------------------------------- */

/**
 * Flight-idle N1: the least N1 governed in FLY and OEI, %.
 *
 * Above the 55 % failure threshold, so a rotor driven by the air gives no false engine failure.
 * Valid range 0 .. 100 %. Source: design: docs/design/control-law-design.md section 6.4. Status:
 * imported.
 */
#define FCS_ENG_N1_FLT_IDLE 65.0f

/**
 * Topping-loop gain, fuel per unit of scaled exceedance (torque in %).
 *
 * Valid range 0 .. 1. Source: design: docs/design/control-law-design.md section 6.4. Status:
 * imported.
 */
#define FCS_ENG_K_LIM 0.004f

/**
 * Scale of an N1 error for the N1 topping and flight-idle loops, 1/%.
 *
 * With FCS_ENG_K_LIM: 0.008 fuel per % of N1. Valid range 0 .. 100 1/%. Source: design:
 * docs/design/control-law-design.md section 6.4. Status: imported.
 */
#define FCS_ENG_LIM_N1_SCALE 2.0f

/**
 * Scale of a TOT error for the TOT topping loop, 1/deg C.
 *
 * With FCS_ENG_K_LIM: 0.0004 fuel per deg C. Valid range 0 .. 100 1/deg C. Source: design:
 * docs/design/control-law-design.md section 6.4. Status: imported.
 */
#define FCS_ENG_LIM_TOT_SCALE 0.1f

/**
 * Scale of a torque error for the torque topping loop, 1/%.
 *
 * With FCS_ENG_K_LIM: 0.001 fuel per % of torque per frame. The torque loop acts in every strong
 * climb since the all-engines limit is the type certificate's 78 % per engine (assumed-data.md). At
 * 1 (0.004) it cut the fuel at the full deceleration rate on a 7 % overshoot and the torque fell to
 * 31 %, a limit cycle with the rotor-droop protection (4 m/s climb at sea level after a hot and
 * high flight, tactile cue scenario); at 0.25 the torque settles at the limit; at 0.1 the hot and
 * high recovery overran. Valid range 0 .. 100 1/%. Source: design:
 * docs/design/control-law-design.md section 6.4.
 */
#define FCS_ENG_LIM_TQ_SCALE 0.25f

/**
 * N1 limit, all engines operating (take-off rating), %.
 *
 * AEO take-off (5 min) gas generator limit 54 117 rpm (100 %); the time limit is the crew's. Valid
 * range 0 .. 120 %. Source: datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026,
 * validation of EASA.R.009), section 15 EC135 T2+, page 118, III.5.3.1 (AEO-TOP).
 */
#define FCS_ENG_AEO_N1_MAX 100.0f

/**
 * TOT limit, all engines operating (take-off rating), deg C.
 *
 * AEO take-off (5 min) TOT limit, the Arrius 2B2 take-off limit of E.029 IV.2.1. Valid range 0 ..
 * 1000 deg C. Source: datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of
 * EASA.R.009), section 15 EC135 T2+, page 118, III.5.3.1 (AEO-TOP).
 */
#define FCS_ENG_AEO_TOT_MAX 897.0f

/**
 * Torque limit of each engine, all engines operating (transmission take-off limit), %.
 *
 * AEO take-off (5 min) transmission torque limit 2 x 78 %: the main gearbox, not the engine, limits
 * the power with both engines. The model's torque scale (HELI_P_MCP, 432 kW at 100 % NR) agrees
 * with the data sheet's within 1 % (557 kW = 128 %, 544 kW = 125 %: 435 kW per 100 %). Valid range
 * 0 .. 200 %. Source: datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of
 * EASA.R.009), section 15 EC135 T2+, page 118, III.5.3.1 (AEO-TOP).
 */
#define FCS_ENG_AEO_TQ_MAX 78.0f

/**
 * N1 limit, one engine inoperative (30-second rating), %.
 *
 * 30 s OEI gas generator limit 56 823 rpm (105 %); the FADEC does not time the OEI ratings, the
 * crew does (2 min: 103.5 %, continuous: 101.3 %). Valid range 0 .. 120 %. Source: datasheet: UK
 * CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009), section 15 EC135
 * T2+, page 118, III.5.3.1 (30 sec OEI-TOP).
 */
#define FCS_ENG_OEI_N1_MAX 105.0f

/**
 * TOT limit, one engine inoperative (30-second rating), deg C.
 *
 * 30 s OEI TOT limit (2 min: 994 deg C, continuous: 942 deg C, timed by the crew). Valid range 0 ..
 * 1200 deg C. Source: datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of
 * EASA.R.009), section 15 EC135 T2+, page 118, III.5.3.1 (30 sec OEI-TOP).
 */
#define FCS_ENG_OEI_TOT_MAX 1024.0f

/**
 * Torque limit, one engine inoperative (30-second rating), %.
 *
 * 30 s OEI torque limit 1 x 128 % (2 min: 125 %, continuous: 89.5 %, timed by the crew). Valid
 * range 0 .. 200 %. Source: datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026,
 * validation of EASA.R.009), section 15 EC135 T2+, page 118, III.5.3.1 (30 sec OEI-TOP).
 */
#define FCS_ENG_OEI_TQ_MAX 128.0f

/**
 * Torque margin published to P0 when no engine delivers power, %.
 *
 * Valid range 0 .. 200 %. Source: design: docs/design/control-law-design.md section 6.8. Status:
 * imported.
 */
#define FCS_ENG_TQ_MARGIN_NONE 100.0f

/**
 * Torque above the active limit before an over-torque is reported, %.
 *
 * Valid range 0 .. 100 %. Source: design: docs/design/control-law-design.md section 6.8. Status:
 * imported.
 */
#define FCS_ENG_OVERTORQUE_MARGIN 2.0f

/* ---- One engine inoperative ------------------------------------------------------------------ */

/**
 * Torque of the other engine, fraction of this engine's, at which OEI ends.
 *
 * Keeps the OEI limits while a relit engine accelerates. Valid range 0 .. 1. Source: design:
 * docs/design/control-law-design.md section 6.5. Status: imported.
 */
#define FCS_ENG_OEI_EXIT_SHARE 0.8f

/**
 * Torque of the other engine, fraction of this engine's, below which a split arms OEI.
 *
 * Valid range 0 .. 1. Source: design: docs/design/control-law-design.md section 6.5. Status:
 * imported.
 */
#define FCS_ENG_OEI_SPLIT_SHARE 0.5f

/**
 * Own torque above which a split is judged, %.
 *
 * Valid range 0 .. 100 %. Source: design: docs/design/control-law-design.md section 6.5. Status:
 * imported.
 */
#define FCS_ENG_OEI_SPLIT_TQ 25.0f

/**
 * Shortfall of the other engine's N1 that confirms a split, %.
 *
 * Torque and N1 must both split, so one failed torque sensor cannot raise the limits. Valid range 0
 * .. 100 %. Source: design: docs/design/control-law-design.md section 6.5. Status: imported.
 */
#define FCS_ENG_OEI_SPLIT_N1 5.0f

/* ---- Torque sharing -------------------------------------------------------------------------- */

/**
 * Torque-sharing gain, fuel per % of torque difference, 1/%.
 *
 * Valid range 0 .. 1 1/%. Source: design: docs/design/control-law-design.md section 6.6. Status:
 * imported.
 */
#define FCS_ENG_K_SHARE 0.002f

/**
 * Largest torque-sharing fuel increase.
 *
 * Only the lower engine gets more fuel. Valid range 0 .. 1. Source: design:
 * docs/design/control-law-design.md section 6.6. Status: imported.
 */
#define FCS_ENG_SHARE_MAX 0.05f

/**
 * N1 of the other engine below which sharing stops, %.
 *
 * Valid range 0 .. 100 %. Source: design: docs/design/control-law-design.md section 6.6. Status:
 * imported.
 */
#define FCS_ENG_SHARE_N1_MIN 75.0f

/**
 * Torque-matching integral gain, fuel per % of torque per second, 1/(% s).
 *
 * Matches the torques after a relight, when the relit engine's governor starts from zero. Valid
 * range 0 .. 1 1/(% s). Source: design: docs/design/control-law-design.md section 6.6. Status:
 * imported.
 */
#define FCS_ENG_K_SHARE_I 0.004f

/**
 * Largest torque difference used by the torque-matching integral, %.
 *
 * Valid range 0 .. 100 %. Source: design: docs/design/control-law-design.md section 6.6. Status:
 * imported.
 */
#define FCS_ENG_SHARE_DIFF_MAX 20.0f

/* ---- Failure detection, relight and shutdown ------------------------------------------------- */

/**
 * N1 below which a running engine has failed, %.
 *
 * Valid range 0 .. 100 %. Source: design: docs/design/control-law-design.md section 6.7. Status:
 * imported.
 */
#define FCS_ENG_N1_RUNNING_MIN 55.0f

/**
 * Persistence of a low N1 before the engine has failed (0.3 s), frames.
 *
 * Valid range 1 .. 65535 frames. Source: design: docs/design/control-law-design.md section 6.7.
 * Status: imported.
 */
#define FCS_ENG_FAIL_FRAMES FCS_FRAMES(300u)

/**
 * Time without a status from a channel in control of an engine control unit before the lane
 * publishes the engine state of its own model (100 ms), frames.
 *
 * longer than a channel change-over (20 ms) and three intervals of status 1 (30 ms), so that the
 * published state does not change source during a change-over; short against the crew's reading of
 * an engine state. Valid range 4 .. 160 frames. Source: design: docs/design/engine-control-units.md
 * section 4.1.
 */
#define FCS_ENG_ECU_HOLD_FRAMES FCS_FRAMES(100u)

/**
 * Time allowed for an automatic relight (10 s), frames.
 *
 * Within the 16-bit state timer. Valid range 1 .. 65535 frames. Source: design:
 * docs/design/control-law-design.md section 6.7. Status: imported.
 */
#define FCS_ENG_RELIGHT_FRAMES FCS_FRAMES(10000u)

/**
 * N1 below which a relight without the starter is given up, %.
 *
 * Valid range 0 .. 100 %. Source: design: docs/design/control-law-design.md section 6.7. Status:
 * imported.
 */
#define FCS_ENG_N1_RELIGHT_MIN 15.0f

/**
 * Fuel demand at the start of an automatic relight.
 *
 * Valid range 0 .. 1. Source: design: docs/design/control-law-design.md section 6.1. Status:
 * imported.
 */
#define FCS_ENG_WF_RELIGHT 0.3f

/**
 * Rise of the relight fuel demand, 1/s.
 *
 * Valid range 0 .. 1 1/s. Source: design: docs/design/control-law-design.md section 6.1. Status:
 * imported.
 */
#define FCS_ENG_WF_RELIGHT_RAMP 0.1f

/**
 * Largest relight fuel demand.
 *
 * Valid range 0 .. 1. Source: design: docs/design/control-law-design.md section 6.1. Status:
 * imported.
 */
#define FCS_ENG_WF_RELIGHT_MAX 0.6f

/**
 * N1 below which a shut-down engine has stopped (SHUTDOWN to OFF), %.
 *
 * Valid range 0 .. 100 %. Source: design: docs/design/control-law-design.md section 6.1. Status:
 * imported.
 */
#define FCS_ENG_N1_STOPPED 8.0f

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((FCS_ENG_CRANK_FRAMES) >= 1u) && ((FCS_ENG_CRANK_FRAMES) <= 65535u), prm_FCS_ENG_CRANK_FRAMES);
AZOS_STATIC_ASSERT(((FCS_ENG_LIGHTOFF_FRAMES) >= 1u) && ((FCS_ENG_LIGHTOFF_FRAMES) <= 65535u), prm_FCS_ENG_LIGHTOFF_FRAMES);
AZOS_STATIC_ASSERT(((FCS_ENG_HUNG_FRAMES) >= 1u) && ((FCS_ENG_HUNG_FRAMES) <= 65535u), prm_FCS_ENG_HUNG_FRAMES);
AZOS_STATIC_ASSERT(((FCS_ENG_START_FRAMES) >= 1u) && ((FCS_ENG_START_FRAMES) <= 65535u), prm_FCS_ENG_START_FRAMES);
AZOS_STATIC_ASSERT(((FCS_ENG_MOTOR_FRAMES) >= 1u) && ((FCS_ENG_MOTOR_FRAMES) <= 65535u), prm_FCS_ENG_MOTOR_FRAMES);
AZOS_STATIC_ASSERT(((FCS_ENG_FAIL_FRAMES) >= 1u) && ((FCS_ENG_FAIL_FRAMES) <= 65535u), prm_FCS_ENG_FAIL_FRAMES);
AZOS_STATIC_ASSERT(((FCS_ENG_ECU_HOLD_FRAMES) >= 4u) && ((FCS_ENG_ECU_HOLD_FRAMES) <= 160u), prm_FCS_ENG_ECU_HOLD_FRAMES);
AZOS_STATIC_ASSERT(((FCS_ENG_RELIGHT_FRAMES) >= 1u) && ((FCS_ENG_RELIGHT_FRAMES) <= 65535u), prm_FCS_ENG_RELIGHT_FRAMES);

#endif /* FCS_ENGINE_PARAMS_H */
