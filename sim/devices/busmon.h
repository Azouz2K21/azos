/**
 * @file busmon.h
 * @brief Bus monitor: every frame the bus models put on a wire is logged with its time, bus,
 *        identifier and first bytes; the latest frame of each identifier is kept with its rate.
 *        The ground station's BUS tab receives, for the lane it watches, a rate-limited message
 *        with the per-bus load and error counters, the latest frame per identifier, the new log
 *        frames (capped), the HAL bus fault counters and log, and the CBIT results.
 */
#ifndef SIM_BUSMON_H
#define SIM_BUSMON_H

#include <stddef.h>
#include <stdint.h>

/** Monitor message ({"type":"bus",...}) for the watched lane into buf; 0 when no lane is watched. */
size_t busmon_json(void *world, char *buf, size_t cap);
/** CBIT results of every lane as a JSON array (for the status message); returns the length. */
size_t busmon_cbit_json(const void *world, char *buf, size_t cap);
/** Short name of a HAL bus fault code. */
const char *busmon_fault_name(uint16_t code);

#endif /* SIM_BUSMON_H */
