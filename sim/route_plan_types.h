/**
 * @file route_plan_types.h
 * @brief The plan of a route as the simulator's flight planning gives it (sim/route_plan.h):
 *        types only, so that the simulation backplane (world.h) can hold a plan.
 */
#ifndef SIM_ROUTE_PLAN_TYPES_H
#define SIM_ROUTE_PLAN_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#include "hal.h"

/** A stretch of the planned vertical profile against the terrain under it. */
typedef struct {
    bool done;       /**< Checked: the terrain grids hold the stretch. */
    double margin;   /**< Least height of the profile above the surface the terrain must stay
                          under, m (negative: terrain in the way). */
    double at_km;    /**< Where: km from the departure (climb-out) or from the landing point (descent). */
    double terrain;  /**< The terrain there, m above mean sea level. */
    double alt;      /**< The profile there, m above mean sea level. */
    double len_km;   /**< Length of the stretch checked, km. */
} plan_profile_t;

/** One flight condition trimmed on the helicopter model. */
typedef struct {
    bool done;       /**< Computed. */
    bool trim;       /**< The model holds the condition. */
    double alt;      /**< Altitude, m above mean sea level. */
    double tas;      /**< True airspeed, m/s. */
    double vs;       /**< Vertical speed, m/s. */
    double torque;   /**< Torque of each engine, %. */
    double power_kw; /**< Shaft power required, both engines, kW. */
    double avail_kw; /**< Power available at the engine limits there, both engines, kW. */
    double margin;   /**< Power margin, % of the power available (negative: not enough). */
    double ff_kgh;   /**< Fuel flow, both engines, kg/h. */
} plan_perf_t;

/** The fuel of a route. */
typedef struct {
    bool done;          /**< Computed: every condition it needs was trimmed. */
    double taxi_kg;     /**< Start, taxi and take-off allowance, kg. */
    double trip_kg;     /**< The en-route legs: cruise at the planned speed and level in the forecast
                             wind, and the extra of the climbs, kg. */
    double app_kg;      /**< The leg to the landing point, the hover and the landing, kg. */
    double reserve_kg;  /**< Final reserve: FMS_FUEL_RESERVE_S at the last cruise's fuel flow, kg. */
    double required_kg; /**< The four together, kg. */
    double onboard_kg;  /**< Usable fuel on board now, kg. */
    double margin_kg;   /**< On board less required, kg (negative: short). */
    double landing_kg;  /**< Usable fuel at the landing as planned, kg. */
    double time_s;      /**< Flight time planned, s. */
    double reserve_min; /**< The final reserve as a time, min. */
    bool ok;            /**< Done and not short. */
} plan_fuel_t;

/** One leg: from the waypoint before (the aircraft for the first) to waypoint k. */
typedef struct {
    double len_m;      /**< Length, m. */
    double course;     /**< Course in the simulator's frame, deg. */
    double spd;        /**< Ground speed planned, m/s. */
    double level;      /**< Altitude it is flown at, m above mean sea level. */
    double entry;      /**< Altitude it is entered at, m above mean sea level. */
    double level_land; /**< Altitude of its end waypoint, m above mean sea level (the landing point's on the landing leg). */
    bool land;         /**< The leg to the landing point: the approach, no en-route minimum. */
    double cover;      /**< Part of its corridor the terrain grids hold, 0..1. */
    bool has_msa;      /**< A minimum safe altitude could be given (corridor covered, not the approach). */
    double terrain;    /**< Highest terrain of the piece that sets the minimum, m above mean sea level. */
    double t_n, t_e;   /**< Where it is, m north and east of the origin. */
    double t_lat, t_lon; /**< The same, deg. */
    bool mountainous;  /**< That piece is in a mountainous area. */
    double clearance;  /**< Clearance added there, m. */
    double msa;        /**< Minimum safe altitude, m above mean sea level. */
    bool low;          /**< Flown or entered below it. */
    double climb_m;    /**< Distance flown climbing from the entry altitude to the level, m. */
    bool climb_short;  /**< That is more than the leg. */
    plan_perf_t cruise; /**< Cruise at the level and the planned speed. */
    double fuel_kg;    /**< Fuel of the leg, kg (cruise for its length, and the extra of its climb). */
} plan_leg_t;

/** The plan of a route. */
typedef struct {
    uint32_t token;        /**< Number given with the request (the ground station matches its plan). */
    bool valid;            /**< A plan was made. */
    uint8_t n;             /**< Legs (waypoints of the route). */
    plan_leg_t leg[HAL_ROUTE_MAX];
    double dist_m;         /**< Length of the route, m. */
    bool terrain;          /**< Any terrain grid is loaded. */
    bool covered;          /**< Every en-route leg has its minimum (the grids hold its corridor). */
    bool safe;             /**< Covered, and no leg flown or entered below its minimum. */
    int worst;             /**< The leg farthest below its minimum, -1: none. */
    double short_m;        /**< By how much, m. */
    double msa_max;        /**< The highest minimum of the route, m above mean sea level. */
    plan_profile_t climb;  /**< Climb-out from the departure. */
    plan_profile_t descent;/**< Descent and approach to the landing point. */
    bool ga_done;          /**< The go-around terrain minimum was found: the grids hold its area. */
    double ga_msa;         /**< Go-around terrain minimum, m above mean sea level (sent as the landing
                                point's minimum safe altitude, HLR-FCS-343). */
    double ga_terrain;     /**< Highest terrain under the racetracks, m above mean sea level. */
    double ga_half_m;      /**< Half width of the area checked either side of the final, m. */
    double climb_grad;     /**< Climb gradient planned on the first leg, m/m: the FMS's climb rate over
                                its climb speed (the leg's speed when that is lower). */
    double mass_kg;        /**< Mass the performance was computed at, kg. */
    double oat_c;          /**< Air temperature at the field, deg C. */
    plan_perf_t hover_dep; /**< Hover out of ground effect at the departure. */
    plan_perf_t hover_dest;/**< The same at the landing point. */
    plan_perf_t climb_low; /**< Climb at the FMS's rate and climb speed leaving the departure. */
    plan_perf_t climb_top; /**< The same arriving at the highest level. */
    double climb_spd;      /**< Ground speed of the climb on the first leg, m/s. */
    plan_fuel_t fuel;      /**< Fuel required against the fuel on board. */
    bool perf_ok;          /**< Every condition trims with at least RPL_MARGIN_MIN of power margin. */
    double spd_ok;         /**< When the cruise or the climb does not: the highest ground speed, in
                                steps of RPL_SPD_STEP below the fastest leg's, at which the cruise at
                                the lowest and at the highest level and the climb to the highest do,
                                m/s (0: none, or not needed). */
} route_plan_t;

#endif /* SIM_ROUTE_PLAN_TYPES_H */
