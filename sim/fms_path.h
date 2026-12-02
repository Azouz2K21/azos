/**
 * @file fms_path.h
 * @brief The flight management's planned path in the simulator status: reassembled from the
 *        telemetry pages of the flight computers (fcs_fms_tlm_t::pg) and written as the "fms"
 *        object of the mission status (docs/icd/ground-station-protocol.md, mission status).
 */
#ifndef SIM_FMS_PATH_H
#define SIM_FMS_PATH_H

#include <stddef.h>
#include <stdint.h>

#include "world.h"

extern const char *const sim_path_state_names[PATH_STATE_COUNT]; /**< OFF, PLANNING, READY, FAILED, HOLD. */
extern const char *const sim_plan_err_names[PLN_E_COUNT];        /**< NONE, GOAL, NO_PATH, FULL, WORK. */

/**
 * Take the path page of the lane's latest telemetry and write the "fms" object (without a
 * leading comma): plan state, active path point, path (null until every page of the present path
 * has been seen) and the planner's settings. Returns the length written (as snprintf).
 */
size_t sim_fms_path_json(const world_t *w, uint8_t lane, char *out, size_t size);

#endif /* SIM_FMS_PATH_H */
