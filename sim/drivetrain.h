/**
 * @file drivetrain.h
 * @brief Simulator model of the power-turbine speeds (N2) and freewheels, the fuel system, the
 *        engine oil systems, the main and tail gearboxes, the chip detectors and the
 *        drive-train vibration, with their failures and the sensors the flight computers read.
 *        Not airborne software. Constants are in drivetrain_params.h.
 *
 * Fuel system: a main tank feeds two supply tanks (one per engine) through two transfer pumps;
 * a boost pump in each supply tank feeds its engine through a filter. Fuel flow follows the
 * fuel demand of the engine control; fuel burned and leaked leaves the tanks, and the aircraft
 * mass follows (heli_in_t::mass).
 *
 * Consequences: a starved engine flames out a few seconds after its feed stops; an engine run
 * without oil pressure seizes; a main gearbox without oil heats up and, if flown on, fails and
 * the drive to both rotors is lost; a slipping freewheel unloads its power turbine, which
 * overspeeds; a failing tail shaft bearing vibrates more and more until the shaft fails.
 *
 * Rotor brake: torque on the main rotor shaft that heats a disc; hot, it fades, then is damaged.
 */
#ifndef SIM_DRIVETRAIN_H
#define SIM_DRIVETRAIN_H

#include <stdbool.h>
#include <stdint.h>

#include "drivetrain_params.h"
#include "hal.h"
#include "heli.h"

/** Per-lane calibration errors of the drive-train sensors (sigma units). */
enum { DT_BIAS_FF = 0, DT_BIAS_QTY, DT_BIAS_N };

/** Injected failures. */
typedef struct {
    double leak_kgh;                  /**< Main tank leak, kg/h (0 = none). */
    bool boost_fail[HELI_ENGINES];    /**< Supply-tank boost pump failed. */
    bool xfer_fail[HELI_ENGINES];     /**< Transfer pump failed. */
    bool filter_clog[HELI_ENGINES];   /**< Fuel filter clogging (contaminated fuel). */
    bool starve[HELI_ENGINES];        /**< Feed line to the engine blocked (starvation). */
    bool oil_leak[HELI_ENGINES];      /**< Engine oil leak. */
    bool oil_hot[HELI_ENGINES];       /**< Engine oil cooler failed. */
    bool mgb_oil_loss;                /**< Main gearbox oil pressure lost (pump or leak). */
    bool chip_eng[HELI_ENGINES];      /**< Debris on an engine chip detector (bearing distress). */
    bool chip_mgb;                    /**< Debris on the main gearbox chip detector. */
    bool chip_tgb;                    /**< Debris on the tail gearbox chip detector. */
    bool freewheel[HELI_ENGINES];     /**< Freewheel slipping: engine power not transmitted. */
    bool vib_mr;                      /**< Main rotor out of track or damaged (1/rev). */
    bool vib_tr;                      /**< Tail drive shaft hanger bearing failing. */
} dt_faults_t;

/** Model state. */
typedef struct {
    double load_kg;                   /**< Fuel load put on board at a start, kg. */
    dt_faults_t f;                    /**< Injected failures. */
    uint32_t rng;                     /**< Sensor noise generator. */
    double lane_bias[HAL_LANES][DT_BIAS_N]; /**< Per-lane calibration errors: flowmeters, probes (sigma units). */
    /* Fuel */
    double tank[HAL_FUEL_TANKS];      /**< Fuel per tank (HAL_TANK_*), kg. */
    double xfer_kgh[HELI_ENGINES];    /**< Transfer flow into each supply tank, kg/h. */
    double ff_kgh[HELI_ENGINES];      /**< Fuel flow to each engine, kg/h. */
    double fuel_press[HELI_ENGINES];  /**< Engine-inlet fuel pressure, bar. */
    double clog[HELI_ENGINES];        /**< Filter clogging, 0 clean .. 1 bypassing. */
    double starve_t[HELI_ENGINES];    /**< Time with no fuel reaching the feed line, s. */
    bool fuel_out[HELI_ENGINES];      /**< Engine starved (no combustion possible). */
    double used_kg;                   /**< Fuel burned since the start, kg. */
    double leaked_kg;                 /**< Fuel leaked since the start, kg. */
    /* Engines */
    double n2[HELI_ENGINES];          /**< Power-turbine speed, %. */
    bool engaged[HELI_ENGINES];       /**< Freewheel engaged (N2 locked to the rotor). */
    double oil_qty[HELI_ENGINES];     /**< Engine oil contents, l. */
    double oil_temp[HELI_ENGINES];    /**< Engine oil temperature, deg C. */
    double oil_press[HELI_ENGINES];   /**< Engine oil pressure, bar. */
    double dry_t[HELI_ENGINES];       /**< Time run without oil pressure, s. */
    double eng_distress[HELI_ENGINES];/**< Bearing distress after a chip, 0..1. */
    bool bearing_failed[HELI_ENGINES];/**< Bearing failed (oil lost). */
    bool seized[HELI_ENGINES];        /**< Engine seized (no combustion, no rotation). */
    /* Transmission */
    double mgb_press;                 /**< Main gearbox oil pressure, bar. */
    double mgb_temp;                  /**< Main gearbox oil temperature, deg C. */
    double tgb_temp;                  /**< Tail gearbox oil temperature, deg C. */
    double mgb_tq;                    /**< Main gearbox input torque, % of the twin-engine limit. */
    double mgb_distress;              /**< Main gearbox distress after a chip, 0..1. */
    double tgb_distress;              /**< Tail gearbox distress after a chip, 0..1. */
    bool mgb_pump_failed;             /**< Main gearbox oil pump lost after the distress. */
    bool mgb_failed;                  /**< Main gearbox failed: no drive to either rotor. */
    bool tgb_failed;                  /**< Tail gearbox failed: no drive to the tail rotor. */
    double vib_1r, vib_nr, vib_tr;    /**< Vibration, in/s. */
    double tr_shaft_t;                /**< Time since the tail shaft bearing started to fail, s. */
    bool tr_shaft_failed;             /**< Tail drive shaft failed. */
    /* Rotor brake */
    bool rbrk_lever;                  /**< Lever applied (cockpit). */
    double rbrk_apply;                /**< Pad application, 0 released .. 1 applied. */
    double rbrk_nm;                   /**< Brake torque on the main rotor shaft, N m. */
    double rbrk_temp;                 /**< Disc temperature, deg C. */
    double rbrk_oat;                  /**< Outside air temperature at the last step, deg C. */
    double rbrk_energy_j;             /**< Energy taken by the brake since the start, J. */
    double rbrk_nr_applied;           /**< Rotor speed when last applied, %. */
    bool rbrk_damaged;                /**< Disc and pads overheated: inspection needed. */
    bool rbrk_failed;                 /**< Pads destroyed: no brake torque. */
} drivetrain_t;

/** Clear the model, its failures and set the default fuel load (full). */
void drivetrain_init(drivetrain_t *d);
/** Set the fuel load of the next start, kg (limited to the tank capacity); with now, also
    put that much on board now (main tank first, the rest in the supply tanks). */
void drivetrain_set_load(drivetrain_t *d, double kg, bool now);
/**
 * Start condition: tanks filled to the load, failures and damage cleared, oil temperatures
 * warm for the engines that run in h and the gearboxes when the rotor turns, otherwise at the
 * outside air temperature (from the temperature ratio of in); N2 of the running engines at the
 * rotor speed.
 */
void drivetrain_start(drivetrain_t *d, const heli_t *h, const heli_in_t *in);
/** Remove every injected failure and repair the damage it caused (tanks are not refilled). */
void drivetrain_clear_faults(drivetrain_t *d);
/** Set the rotor brake lever (true: applied). */
void drivetrain_rotor_brake(drivetrain_t *d, bool applied);
/** Advance the model by dt s with the aircraft state h and its inputs in (fuel demand and
    valves, atmosphere). */
void drivetrain_step(drivetrain_t *d, const heli_t *h, const heli_in_t *in, double dt);
/** Apply the model's consequences to the flight-model inputs: mass, engines that cannot burn
    (starved or seized), drive lost through a freewheel or the main gearbox, tail drive lost. */
void drivetrain_apply(const drivetrain_t *d, heli_in_t *in);
/** Fuel on board, kg. */
double drivetrain_fuel(const drivetrain_t *d);
/** Aircraft mass, kg. */
double drivetrain_mass(const drivetrain_t *d);
/** The injected failures as the words of their "fault" command without "fault" (for example
    "fuel 1 pump" or "fuel main leak 150"); returns how many were written (at most max). */
int drivetrain_injected(const drivetrain_t *d, char out[][DT_INJ_TEXT], int max);
/** Sensor readings of one lane (noise and per-lane calibration errors). */
void drivetrain_sensors(drivetrain_t *d, uint8_t lane, const heli_t *h, hal_engine_mon_t mon[HAL_ENGINES],
                        hal_drivetrain_t *dt, hal_fuel_t *fuel);

#endif /* SIM_DRIVETRAIN_H */
