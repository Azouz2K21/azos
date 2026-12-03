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

/**
 * The path the image generator draws (sim/ig_host.c): take the page of the lane's latest telemetry,
 * then give the last complete path of the loaded route (points in the frame of the route's
 * reference point, their count and CRC). *current is false while a newer path is planned or its
 * pages are still arriving (the one given is the one before). False when there is none: no
 * telemetry, no route loaded, or no complete path of this route yet.
 */
bool sim_fms_path_points(const world_t *w, uint8_t lane, const fcs_plan_pt_t **pt, uint8_t *n, uint32_t *crc, bool *current);

#endif /* SIM_FMS_PATH_H */
