/* GENERATED from params/fcs_lane.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_lane_params.h
 * @brief The lane's AZOS configuration (fcs_lane.c): partition windows, health-monitor thresholds,
 *        schedule, ports and stacks.
 *
 * The tables of docs/design/control-law-design.md sections 2.2 to 2.4 show the same values
 * with their purpose. Ticks are the 625 us ticks of a minor frame (0 .. AZOS_TICKS_PER_MINOR - 1);
 * budgets are processor time per release (docs/design/os-timing.md).
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/fcs_lane.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-LANE-001 fcs_lane_params.h shall define each parameter of params/fcs_lane.ini
 *      with the value and type written there, and the compilation shall stop when an integer
 *      parameter is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_LANE_PARAMS_H
#define FCS_LANE_PARAMS_H

#include "azos/azos_limits.h"
#include "fcs_fms_params.h"

/* ---- Partition windows (ticks of every minor frame) ------------------------------------------ */

/**
 * Ticks of partition P0 FCS: 0 to 4.
 *
 * Input, vote and navigation, modes and guidance, control law, output: one tick each in data-flow
 * order, so a sensor sample reaches the servos in the same minor frame. Valid range 0 .. 1023.
 * Source: design: control-law-design.md 2.2, LLR-FCS-LAN-006.
 */
#define LNP_P0_TICKS 0x001Fu

/**
 * Ticks of partition P1 ENGINE: 5 and 6.
 *
 * Engine control (tick 5) after the FCS output of the same frame, engine monitoring (tick 6). Valid
 * range 0 .. 1023. Source: design: control-law-design.md 2.2, LLR-FCS-LAN-006.
 */
#define LNP_P1_TICKS 0x0060u

/**
 * Ticks of partition P2 HEALTH: 7 and 8.
 *
 * Continuous BIT, fault management and OS health (tick 7), BIT and maintenance (tick 8). Valid
 * range 0 .. 1023. Source: design: control-law-design.md 2.2, LLR-FCS-LAN-006.
 */
#define LNP_P2_TICKS 0x0180u

/**
 * Ticks of partition P3 IO: 9.
 *
 * Telemetry and maintenance I/O in the last tick, after every producer of the frame. Valid range 0
 * .. 1023. Source: design: control-law-design.md 2.2, LLR-FCS-LAN-006.
 */
#define LNP_P3_TICKS 0x0200u

/* ---- Health-monitor thresholds (occurrences before the action) ------------------------------- */

/**
 * Sequence errors (a critical process missed a run) before P0, P1 or the module reset the lane,
 * count.
 *
 * One missed run is logged; the second resets the module, so a lane that keeps missing its critical
 * work stops and is outvoted. Valid range 1 .. 255 count. Source: design: control-law-design.md
 * 2.3.
 */
#define LNP_HM_SEQUENCE_RESET 2u

/**
 * Application errors of P2 or P3 before the partition is restarted, count.
 *
 * The first two are logged; from the third the partition restarts, which does not affect flight (P2
 * and P3 are not flight critical). Valid range 1 .. 255 count. Source: design:
 * control-law-design.md 2.3.
 */
#define LNP_HM_APPLICATION_RESTART 3u

/* ---- Minor-frame masks ----------------------------------------------------------------------- */

/**
 * Bit pattern of the even minor frames of a major frame (0, 2, ...), cut to AZOS_MINORS_PER_MAJOR.
 *
 * 80 Hz processes run in every second minor frame. Source: definition.
 */
#define LNP_MASK_EVEN 0x5555u

/**
 * Bit pattern of the odd minor frames of a major frame (1, 3, ...), cut to AZOS_MINORS_PER_MAJOR.
 *
 * 80 Hz processes that share a tick with an even-frame process run in the other frames. Source:
 * definition.
 */
#define LNP_MASK_ODD 0xAAAAu

/* ---- Schedule: tick of each process ---------------------------------------------------------- */

/**
 * Tick of the input process (P0), tick.
 *
 * Valid range 0 .. 9 tick. Source: design: control-law-design.md 2.2.
 */
#define LNP_TICK_INPUT 0u

/**
 * Tick of the vote process (P0), tick.
 *
 * Valid range 0 .. 9 tick. Source: design: control-law-design.md 2.2.
 */
#define LNP_TICK_VOTE 1u

/**
 * Tick of the navigation process (P0), after the vote of the same tick, tick.
 *
 * Valid range 0 .. 9 tick. Source: design: control-law-design.md 2.2.
 */
#define LNP_TICK_NAV 1u

/**
 * Tick of the modes process (P0), tick.
 *
 * Valid range 0 .. 9 tick. Source: design: control-law-design.md 2.2.
 */
#define LNP_TICK_MODES 2u

/**
 * Tick of the guidance process (P0), after the modes of the same tick, tick.
 *
 * Valid range 0 .. 9 tick. Source: design: control-law-design.md 2.2.
 */
#define LNP_TICK_GUIDANCE 2u

/**
 * Tick of the control-law process (P0), tick.
 *
 * Valid range 0 .. 9 tick. Source: design: control-law-design.md 2.2.
 */
#define LNP_TICK_CLAW 3u

/**
 * Tick of the output process (P0), tick.
 *
 * Valid range 0 .. 9 tick. Source: design: control-law-design.md 2.2.
 */
#define LNP_TICK_OUTPUT 4u

/**
 * Tick of the engine-control process (P1), tick.
 *
 * Valid range 0 .. 9 tick. Source: design: control-law-design.md 2.2.
 */
#define LNP_TICK_ENGINE 5u

/**
 * Tick of the engine-monitoring process (P1), tick.
 *
 * Valid range 0 .. 9 tick. Source: design: control-law-design.md 2.2.
 */
#define LNP_TICK_ENG_MON 6u

/**
 * Tick of the continuous-BIT, fault-management and OS-health processes (P2), tick.
 *
 * Valid range 0 .. 9 tick. Source: design: control-law-design.md 2.2.
 */
#define LNP_TICK_HEALTH 7u

/**
 * Tick of the BIT and maintenance process (P2), tick.
 *
 * Valid range 0 .. 9 tick. Source: design: control-law-design.md 2.2.
 */
#define LNP_TICK_BIT 8u

/**
 * Tick of the telemetry and maintenance I/O processes (P3), tick.
 *
 * Valid range 0 .. 9 tick. Source: design: control-law-design.md 2.2.
 */
#define LNP_TICK_IO 9u

/* ---- Schedule: execution budget of each process ---------------------------------------------- */

/**
 * Budget of the input process, us.
 *
 * Shares tick 0 with the FMS (FMS_BUDGET_US): together within AZOS_TICK_US. Measured on a quiet
 * host: about 50 to 100 us. Valid range 1 .. 625 us. Source: design: control-law-design.md 2.2,
 * os-timing.md section 6.
 */
#define LNP_BUDGET_INPUT_US 300u

/**
 * Budget of the vote process, us.
 *
 * Shares tick 1 with navigation: together within AZOS_TICK_US. Valid range 1 .. 625 us. Source:
 * design: control-law-design.md 2.2.
 */
#define LNP_BUDGET_VOTE_US 300u

/**
 * Budget of the navigation process, us.
 *
 * Shares tick 1 with the vote: together within AZOS_TICK_US. Valid range 1 .. 625 us. Source:
 * design: control-law-design.md 2.2.
 */
#define LNP_BUDGET_NAV_US 250u

/**
 * Budget of the modes process, us.
 *
 * Shares tick 2 with guidance: together within AZOS_TICK_US. Valid range 1 .. 625 us. Source:
 * design: control-law-design.md 2.2.
 */
#define LNP_BUDGET_MODES_US 250u

/**
 * Budget of the guidance process, us.
 *
 * Shares tick 2 with the modes: together within AZOS_TICK_US. Valid range 1 .. 625 us. Source:
 * design: control-law-design.md 2.2.
 */
#define LNP_BUDGET_GUIDANCE_US 300u

/**
 * Budget of the control-law process, us.
 *
 * Alone in tick 3; the rest of the tick is margin. Valid range 1 .. 625 us. Source: design:
 * control-law-design.md 2.2.
 */
#define LNP_BUDGET_CLAW_US 500u

/**
 * Budget of the output process, us.
 *
 * Alone in tick 4. Valid range 1 .. 625 us. Source: design: control-law-design.md 2.2.
 */
#define LNP_BUDGET_OUTPUT_US 500u

/**
 * Budget of the engine-control process, us.
 *
 * Alone in tick 5. Valid range 1 .. 625 us. Source: design: control-law-design.md 2.2.
 */
#define LNP_BUDGET_ENGINE_US 500u

/**
 * Budget of the engine-monitoring process, us.
 *
 * Alone in tick 6 (even minor frames). Valid range 1 .. 625 us. Source: design:
 * control-law-design.md 2.2.
 */
#define LNP_BUDGET_ENG_MON_US 400u

/**
 * Budget of the continuous-BIT process, us.
 *
 * Shares tick 7 of the first minor frame with the OS health check: together within AZOS_TICK_US.
 * Valid range 1 .. 625 us. Source: design: control-law-design.md 2.2.
 */
#define LNP_BUDGET_CBIT_US 350u

/**
 * Budget of the fault-management process, us.
 *
 * Tick 7 of the odd minor frames, where the continuous BIT does not run. Valid range 1 .. 625 us.
 * Source: design: control-law-design.md 2.2.
 */
#define LNP_BUDGET_FAULTS_US 350u

/**
 * Budget of the BIT and maintenance process, us.
 *
 * Alone in tick 8. Valid range 1 .. 625 us. Source: design: control-law-design.md 2.2.
 */
#define LNP_BUDGET_BIT_US 500u

/**
 * Budget of the telemetry and of the maintenance I/O process, us.
 *
 * Tick 9: telemetry in the even minor frames, maintenance I/O in the odd ones. Valid range 1 .. 625
 * us. Source: design: control-law-design.md 2.2.
 */
#define LNP_BUDGET_IO_US 500u

/**
 * Budget of the OS health check, us.
 *
 * Shares tick 7 of the first minor frame with the continuous BIT: together within AZOS_TICK_US.
 * Valid range 1 .. 625 us. Source: design: control-law-design.md 2.2.
 */
#define LNP_BUDGET_OS_HEALTH_US 250u

/* ---- Ports ----------------------------------------------------------------------------------- */

/**
 * Refresh period of the sampling ports between P0 and P1 (fcs_to_eng, eng_to_fcs), us.
 *
 * Written every minor frame (6.25 ms): stale after four missed releases, within the 50 ms of the
 * status ports. Valid range 1 .. 4294967295 us. Source: design: control-law-design.md 2.4.
 */
#define LNP_REFRESH_CTRL_US 30000u

/**
 * Refresh period of the status, health and telemetry sampling ports (fcs_status, eng_status,
 * health_to_fcs, health_to_eng, tlm_fcs, tlm_eng), us.
 *
 * Two major frames: the 80 Hz producers may miss several releases before the reader treats the data
 * as stale. Valid range 1 .. 4294967295 us. Source: design: control-law-design.md 2.4.
 */
#define LNP_REFRESH_STATUS_US 50000u

/**
 * Refresh period of the tlm_health sampling port (P2 to P3), us.
 *
 * Telemetry for the ground station only (DAL D reader): a longer period is enough. Valid range 1 ..
 * 4294967295 us. Source: design: control-law-design.md 2.4.
 */
#define LNP_REFRESH_TLM_HEALTH_US 100000u

/**
 * Depth of the maint_req queuing port (P3 to P2), command lines, count.
 *
 * P2 takes one command per frame (LLR-FCS-MNT-012); a terminal sends one line at a time. Valid
 * range 1 .. 65535 count. Source: design: control-law-design.md 2.4.
 */
#define LNP_MAINT_REQ_DEPTH 4u

/**
 * Depth of the maint_rsp queuing port (P2 to P3), reply lines, count.
 *
 * The longest reply (status with its fault lines, params) is sent within one frame and drained by
 * P3 at 80 Hz. Valid range 8 .. 65535 count. Source: design: control-law-design.md 2.4.
 */
#define LNP_MAINT_RSP_DEPTH 48u

/* ---- Stacks ---------------------------------------------------------------------------------- */

/**
 * Stack budget of every process (host stack, measured by the host port), bytes.
 *
 * Window the host port paints and measures for each release; the processes are not recursive and
 * keep their state in the partition data. Valid range 1 .. 4294967295 bytes. Source: assumed.
 * Status: assumed.
 */
#define LNP_PROC_STACK_BYTES 8192u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT((LNP_P0_TICKS) <= 1023u, prm_LNP_P0_TICKS);
AZOS_STATIC_ASSERT((LNP_P1_TICKS) <= 1023u, prm_LNP_P1_TICKS);
AZOS_STATIC_ASSERT((LNP_P2_TICKS) <= 1023u, prm_LNP_P2_TICKS);
AZOS_STATIC_ASSERT((LNP_P3_TICKS) <= 1023u, prm_LNP_P3_TICKS);
AZOS_STATIC_ASSERT((LNP_HM_SEQUENCE_RESET) >= 1u, prm_LNP_HM_SEQUENCE_RESET);
AZOS_STATIC_ASSERT((LNP_HM_APPLICATION_RESTART) >= 1u, prm_LNP_HM_APPLICATION_RESTART);
AZOS_STATIC_ASSERT((LNP_TICK_INPUT) <= 9u, prm_LNP_TICK_INPUT);
AZOS_STATIC_ASSERT((LNP_TICK_VOTE) <= 9u, prm_LNP_TICK_VOTE);
AZOS_STATIC_ASSERT((LNP_TICK_NAV) <= 9u, prm_LNP_TICK_NAV);
AZOS_STATIC_ASSERT((LNP_TICK_MODES) <= 9u, prm_LNP_TICK_MODES);
AZOS_STATIC_ASSERT((LNP_TICK_GUIDANCE) <= 9u, prm_LNP_TICK_GUIDANCE);
AZOS_STATIC_ASSERT((LNP_TICK_CLAW) <= 9u, prm_LNP_TICK_CLAW);
AZOS_STATIC_ASSERT((LNP_TICK_OUTPUT) <= 9u, prm_LNP_TICK_OUTPUT);
AZOS_STATIC_ASSERT((LNP_TICK_ENGINE) <= 9u, prm_LNP_TICK_ENGINE);
AZOS_STATIC_ASSERT((LNP_TICK_ENG_MON) <= 9u, prm_LNP_TICK_ENG_MON);
AZOS_STATIC_ASSERT((LNP_TICK_HEALTH) <= 9u, prm_LNP_TICK_HEALTH);
AZOS_STATIC_ASSERT((LNP_TICK_BIT) <= 9u, prm_LNP_TICK_BIT);
AZOS_STATIC_ASSERT((LNP_TICK_IO) <= 9u, prm_LNP_TICK_IO);
AZOS_STATIC_ASSERT(((LNP_BUDGET_INPUT_US) >= 1u) && ((LNP_BUDGET_INPUT_US) <= 625u), prm_LNP_BUDGET_INPUT_US);
AZOS_STATIC_ASSERT(((LNP_BUDGET_VOTE_US) >= 1u) && ((LNP_BUDGET_VOTE_US) <= 625u), prm_LNP_BUDGET_VOTE_US);
AZOS_STATIC_ASSERT(((LNP_BUDGET_NAV_US) >= 1u) && ((LNP_BUDGET_NAV_US) <= 625u), prm_LNP_BUDGET_NAV_US);
AZOS_STATIC_ASSERT(((LNP_BUDGET_MODES_US) >= 1u) && ((LNP_BUDGET_MODES_US) <= 625u), prm_LNP_BUDGET_MODES_US);
AZOS_STATIC_ASSERT(((LNP_BUDGET_GUIDANCE_US) >= 1u) && ((LNP_BUDGET_GUIDANCE_US) <= 625u), prm_LNP_BUDGET_GUIDANCE_US);
AZOS_STATIC_ASSERT(((LNP_BUDGET_CLAW_US) >= 1u) && ((LNP_BUDGET_CLAW_US) <= 625u), prm_LNP_BUDGET_CLAW_US);
AZOS_STATIC_ASSERT(((LNP_BUDGET_OUTPUT_US) >= 1u) && ((LNP_BUDGET_OUTPUT_US) <= 625u), prm_LNP_BUDGET_OUTPUT_US);
AZOS_STATIC_ASSERT(((LNP_BUDGET_ENGINE_US) >= 1u) && ((LNP_BUDGET_ENGINE_US) <= 625u), prm_LNP_BUDGET_ENGINE_US);
AZOS_STATIC_ASSERT(((LNP_BUDGET_ENG_MON_US) >= 1u) && ((LNP_BUDGET_ENG_MON_US) <= 625u), prm_LNP_BUDGET_ENG_MON_US);
AZOS_STATIC_ASSERT(((LNP_BUDGET_CBIT_US) >= 1u) && ((LNP_BUDGET_CBIT_US) <= 625u), prm_LNP_BUDGET_CBIT_US);
AZOS_STATIC_ASSERT(((LNP_BUDGET_FAULTS_US) >= 1u) && ((LNP_BUDGET_FAULTS_US) <= 625u), prm_LNP_BUDGET_FAULTS_US);
AZOS_STATIC_ASSERT(((LNP_BUDGET_BIT_US) >= 1u) && ((LNP_BUDGET_BIT_US) <= 625u), prm_LNP_BUDGET_BIT_US);
AZOS_STATIC_ASSERT(((LNP_BUDGET_IO_US) >= 1u) && ((LNP_BUDGET_IO_US) <= 625u), prm_LNP_BUDGET_IO_US);
AZOS_STATIC_ASSERT(((LNP_BUDGET_OS_HEALTH_US) >= 1u) && ((LNP_BUDGET_OS_HEALTH_US) <= 625u), prm_LNP_BUDGET_OS_HEALTH_US);
AZOS_STATIC_ASSERT((LNP_REFRESH_CTRL_US) >= 1u, prm_LNP_REFRESH_CTRL_US);
AZOS_STATIC_ASSERT((LNP_REFRESH_STATUS_US) >= 1u, prm_LNP_REFRESH_STATUS_US);
AZOS_STATIC_ASSERT((LNP_REFRESH_TLM_HEALTH_US) >= 1u, prm_LNP_REFRESH_TLM_HEALTH_US);
AZOS_STATIC_ASSERT((LNP_MAINT_REQ_DEPTH) >= 1u, prm_LNP_MAINT_REQ_DEPTH);
AZOS_STATIC_ASSERT((LNP_MAINT_RSP_DEPTH) >= 8u, prm_LNP_MAINT_RSP_DEPTH);
AZOS_STATIC_ASSERT((LNP_PROC_STACK_BYTES) >= 1u, prm_LNP_PROC_STACK_BYTES);

/* ---- Consistency checks ---------------------------------------------------------------------- */

#if (LNP_BUDGET_INPUT_US + FMS_BUDGET_US) > AZOS_TICK_US
#error "input and FMS budgets exceed tick 0"
#endif
#if (LNP_BUDGET_VOTE_US + LNP_BUDGET_NAV_US) > AZOS_TICK_US
#error "vote and navigation budgets exceed tick 1"
#endif
#if (LNP_BUDGET_MODES_US + LNP_BUDGET_GUIDANCE_US) > AZOS_TICK_US
#error "modes and guidance budgets exceed tick 2"
#endif
#if (LNP_BUDGET_CBIT_US + LNP_BUDGET_OS_HEALTH_US) > AZOS_TICK_US
#error "continuous BIT and OS health budgets exceed tick 7 of the first minor frame"
#endif

#endif /* FCS_LANE_PARAMS_H */
