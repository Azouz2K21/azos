/**
 * @file os_json.h
 * @brief Operating-system view of the lanes for the ground station (test equipment, host only):
 *        the static AZOS tables (partitions, processes, slack processes, module schedules, CBIT
 *        tests) and the live figures (schedule, partition and process times, CBIT results, fault
 *        log). Message layout: docs/icd/ground-station-protocol.md, "OS view".
 */
#ifndef SIM_OS_JSON_H
#define SIM_OS_JSON_H

#include <stdbool.h>

#include "world.h"

/** Records of each lane's RAM fault log given in the status message. */
#define OS_JSON_FAULTS 12u
/** Records of each lane's NVM fault log (kept across resets) given in the status message. */
#define OS_JSON_NVM_FAULTS 6u

/**
 * The message {"type":"os_config",...} with the static tables of every lane. The text stays
 * valid until the next call.
 */
const char *os_json_config(const world_t *w);

/** The JSON array of the live OS figures of every lane, for "os" in the status message. */
const char *os_json_status(const world_t *w);

/** True once after any lane booted, halted or was switched off (time to resend the tables). */
bool os_json_changed(const world_t *w);

#endif /* SIM_OS_JSON_H */
