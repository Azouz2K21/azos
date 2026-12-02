/**
 * @file route_plan.h
 * @brief Flight planning of the simulator's mission data loader (test equipment, not airborne
 *        software): what a route needs before it is uploaded.
 *
 *  - The minimum safe altitude of every leg, from the terrain grids: the highest terrain within
 *    RPL_CORRIDOR_M of the leg plus RPL_CLR_M, or RPL_CLR_MTN_M where the terrain is mountainous
 *    (ICAO Annex 2, 5.1.2). The mission data loader uploads it with the route, under the route's
 *    CRC, and the flight computers refuse a route flown below it (HLR-FCS-255).
 *  - The climb-out from the departure and the descent on the flight management's approach path,
 *    the two stretches flown below the en-route minimum, against the terrain under them.
 *  - Performance from the simulator's helicopter model, trimmed at the mass on board in the
 *    atmosphere of each altitude: hover at the departure and at the destination, the climb to
 *    the highest level and the cruise of every leg, each with its power margin.
 *
 * Design: docs/design/mission-planning.md.
 */
#ifndef SIM_ROUTE_PLAN_H
#define SIM_ROUTE_PLAN_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "route_plan_params.h"
#include "route_plan_types.h"
#include "world.h"

/**
 * Plan a route of the mission data loader (the draft, or the uploaded route) from where the
 * aircraft is, in the present weather and at the present mass.
 */
void route_plan(const world_t *w, const sim_route_t *r, route_plan_t *p);

/** Write the plan as a JSON object (without a leading comma); returns the length written. */
size_t route_plan_json(const route_plan_t *p, char *out, size_t size);

/** Altitude above mean sea level of a waypoint of a route of the mission data loader, m. */
double route_plan_wpt_msl(const world_t *w, const sim_wpt_t *p);

#endif /* SIM_ROUTE_PLAN_H */
