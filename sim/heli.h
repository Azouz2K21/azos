/**
 * @file heli.h
 * @brief Flight dynamics model of a light twin-engine helicopter (verification environment).
 *
 * Six-degree-of-freedom rigid body with a main rotor (blade-element thrust, momentum and
 * empirical vortex-ring inflow with a dynamic-inflow lag, first-order tip-path-plane flapping,
 * hub stiffness, ground effect), a ducted tail rotor, fuselage drag, horizontal stabiliser and
 * fin, two turboshaft engines driving the rotor through a freewheel, rotor-speed dynamics,
 * hydraulic servo actuators on a three-servo swashplate, skid ground contact with friction,
 * wind and turbulence. Not airborne software: it only has to be credible enough to exercise
 * the flight software in closed loop.
 */
#ifndef HELI_H
#define HELI_H

#include <stdbool.h>
#include <stdint.h>

#include "heli_params.h"
#include "terrain.h"

/** Indices of the model's 3-vectors and 3x3 matrices: x, y, z of the body axes or north, east,
 *  down. AX_N is the number of axes; AX_H the number of horizontal axes (x and y). */
enum { AX_X = 0, AX_Y, AX_Z, AX_N, AX_H = AX_Z };

/** Servo indices of the act arrays, in the order of the HAL (HAL_ACT_*). */
enum { HELI_ACT_FWD = 0, HELI_ACT_LEFT, HELI_ACT_RIGHT, HELI_ACT_TAIL };

/** Servo failure codes: world_t act_fault, set by `fault act <act> jam|slow` (sim/commands.c) and
    copied to heli_in_t act_fault every step, read by this model and sim/actuator.c. The one list
    of these codes; world.h includes this header. */
typedef enum {
    HELI_ACTF_NONE = 0, /**< No failure. */
    HELI_ACTF_JAM,      /**< The ram seizes where it is. */
    HELI_ACTF_SLOW      /**< The ram rate is limited (HELI_ACT_SLOW_RATE, EHSA_SLOW_RATE, EMA_SLOW_RATE). */
} heli_act_fault_t;

/** Engine state of the model. */
typedef struct {
    double n1;        /**< Gas generator speed, %. */
    double tot;       /**< Turbine outlet temperature, deg C. */
    double power;     /**< Shaft power, W. */
    double torque;    /**< Torque, % of maximum continuous. */
    double oil;       /**< Oil pressure, bar. */
    bool lit;         /**< Combustion. */
} heli_engine_t;

/** Inputs to the model for one step. */
typedef struct {
    double act_cmd[HELI_ACTS];   /**< Servo command (-1..1) when driven. */
    bool act_driven;             /**< At least one lane drives the servos. */
    bool act_external;           /**< Servo positions are set by the actuator model (sim/actuator.c):
                                      only the hydraulic supply is modelled here. */
    double wf[HELI_ENGINES];     /**< Fuel demand 0..1. */
    bool fuel_valve[HELI_ENGINES], ignition[HELI_ENGINES], starter[HELI_ENGINES];
    bool aux_pump;               /**< Electric pump on hydraulic system 1. */
    bool flameout[HELI_ENGINES]; /**< Fault: no combustion possible. */
    bool hotstart[HELI_ENGINES]; /**< Fault: over-fuelling during start. */
    bool hungstart[HELI_ENGINES]; /**< Fault: gas generator stalls below idle during start. */
    bool hyd_fail[HELI_HYD_SYSTEMS]; /**< Fault: hydraulic system lost. */
    uint8_t act_fault[HELI_ACTS];/**< Servo failure, heli_act_fault_t (HELI_ACTF_*). */
    double wind_from_deg;        /**< Wind direction (from). */
    double wind_speed;           /**< Wind speed, m/s. */
    double turbulence;           /**< 0..1. */
    double wind_extra[AX_N];     /**< Wind added to the mean wind (gusts, microburst), NED m/s. */
    double sigma;                /**< Air density / ISA sea level (0 = 1). */
    double delta;                /**< Static pressure / ISA sea level (0 = 1). */
    double theta;                /**< Temperature / ISA sea level (0 = 1). */
    bool tr_drive_fail;          /**< Fault: tail rotor drive shaft failed (the tail rotor runs down: no thrust). */
    double mass;                 /**< Aircraft mass, kg (0 = the reference HELI_MASS); fuel burn. */
    bool drive_lost[HELI_ENGINES]; /**< Engine power not reaching the rotor (freewheel slipping,
                                        main gearbox failed); its torque reads zero. */
    double rotor_brake_nm;       /**< Rotor brake torque on the main rotor shaft, N m (drivetrain.c). */
    const terrain_t *terrain;    /**< Ground heights about the origin; NULL: flat ground at height 0. */
} heli_in_t;

/** Model state and outputs. */
typedef struct {
    double t;                    /**< Time, s. */
    double pos[AX_N];            /**< North, east, down, m. */
    double vel[AX_N];            /**< Body velocity u, v, w, m/s. */
    double phi, theta, psi;      /**< Euler angles, rad. */
    double p, q, r;              /**< Body rates, rad/s. */
    double omega;                /**< Rotor speed, rad/s. */
    double tr_spd;               /**< Tail rotor speed over its geared speed: 1 driven, running down to 0 after a drive failure. */
    double beta_f, beta_r;       /**< Disc tilt forward and right relative to the shaft, rad. */
    double vi;                   /**< Main rotor induced velocity, m/s. */
    double act[HELI_ACTS];       /**< Servo positions. */
    double hyd[HELI_HYD_SYSTEMS]; /**< Hydraulic pressure, bar. */
    heli_engine_t eng[HELI_ENGINES]; /**< Engines. */
    double gust[AX_N];           /**< Turbulence, m/s NED. */
    uint32_t rng;                /**< Random state. */
    double skid_anchor[HELI_SKID_POINTS][AX_N]; /**< On terrain: where each skid sticks (static friction), NED m. */
    bool skid_stuck[HELI_SKID_POINTS]; /**< On terrain: skid_anchor is valid (skid in contact). */
    /* Outputs */
    double wind[AX_N];           /**< Total wind NED, m/s. */
    double acc[AX_N];            /**< Specific force, body, m/s^2. */
    double vel_ned[AX_N];        /**< Velocity NED. */
    double thrust, tr_thrust;    /**< Rotor thrusts, N. */
    double power_req;            /**< Rotor shaft power, W. */
    double power_tr;             /**< Tail rotor share of power_req, W. */
    double coll_deg, lon_deg, lat_deg, tr_deg; /**< Blade pitch, deg. */
    double coning;               /**< Main rotor coning angle, rad. */
    double cts;                  /**< Main rotor blade loading C_T / sigma delivered. */
    double stall;                /**< Main rotor stall depth (loading beyond the onset over the boundary; 0 unstalled). */
    double tr_sat;               /**< Tail rotor thrust asked over its stall limit. */
    double ground_force;         /**< Skid normal force, N. */
    bool wow;                    /**< Skids loaded. */
    bool crashed;                /**< Crash detected (model frozen). */
    char crash_reason[HELI_CRASH_TEXT]; /**< Why. */
    double tas;                  /**< True airspeed. */
} heli_t;

/** Reset conditions. */
typedef enum { HELI_RESET_GROUND = 0, HELI_RESET_HOVER, HELI_RESET_CRUISE } heli_reset_t;

/** Start condition: anywhere, at any heading, speed and vertical speed. */
typedef struct {
    double n, e;       /**< Position, m. */
    double height;     /**< Height of the reference point above the ground, m; 0 = on the skids. */
    double hdg_deg;    /**< Heading, deg. */
    double speed;      /**< Ground speed along the heading, m/s. */
    double vs;         /**< Vertical speed, m/s, positive up. */
    bool rotor;        /**< On the ground: rotor at 100 % and engines running (always in the air). */
} heli_start_t;

void heli_reset(heli_t *h, heli_reset_t mode);
/**
 * Put the aircraft in a start condition, trimmed in the atmosphere and wind of env (NULL: ISA
 * sea level, calm). In the air the rotor is at 100 % and the engines share the power required.
 * Returns false when no trim was found (the state is then the closest one reached).
 */
bool heli_start(heli_t *h, const heli_start_t *s, const heli_in_t *env);
void heli_step(heli_t *h, const heli_in_t *in, double dt);
/** Induced velocity over vh at climb ratio Vz / vh and edgewise ratio Vx / vh in descent at low speed (vortex ring state). */
double heli_vrs_inflow(double z, double x);
/** Trim again from the present controls and attitude at an airspeed along the heading and a climb rate. */
bool heli_retrim(heli_t *h, const heli_in_t *in, double speed, double vs);
/** Mark a crash from outside the model (an obstacle hit, sim/obstacles.c) and freeze it; the
    first reason is kept. */
void heli_crash(heli_t *h, const char *why);
void heli_update_outputs(heli_t *h, const heli_in_t *in);
double heli_nr(const heli_t *h);
double heli_height(const heli_t *h);
void heli_decode_swash(const double act[HELI_ACTS], double *coll, double *lon, double *lat);
/** Servo positions of collective (0..1), cyclic and pedal (-1..1): inverse of heli_decode_swash. */
void heli_encode_swash(double coll, double lon, double lat, double ped, double act[HELI_ACTS]);
/** Quasi-steady body force and moment of state h (rotor at steady state, engines governed), for linearisation. */
void heli_qs_forces(const heli_t *h, const heli_in_t *in, double F[AX_N], double M[AX_N], double *power);
double heli_trim_wf(double n1, const heli_in_t *in);
/** Shaft power of one engine at a gas-generator speed (%) in the ambient air of in, W. */
double heli_engine_power(double n1, const heli_in_t *in);
/** Steady turbine outlet temperature of one engine at a gas-generator speed (%), deg C. */
double heli_engine_tot(double n1, const heli_in_t *in);

#endif /* HELI_H */
