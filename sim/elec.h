/**
 * @file elec.h
 * @brief Electrical power system of the simulated aircraft: two engine-driven starter-generators,
 *        a battery, external power, DC BUS 1 and DC BUS 2 tied through the battery bus, the
 *        essential bus fed through diodes, two shed buses, contactors with their protection, and
 *        the power supplies (with hold-up) of the consumers. Design: docs/design/electrical-power.md.
 *
 * @verbatim
 *   GEN 1 --GC1-- DC BUS 1 --BTC1-- BATT BUS --BTC2-- DC BUS 2 --GC2-- GEN 2
 *                  |   |               |  |              |   |
 *                SBC1  +--EF1 (diode)--+--|--EF2 (diode)-+  SBC2
 *                  |              EBC (diode)                 |
 *              SHED BUS 1              |                  SHED BUS 2
 *                                   ESS BUS        BATTERY --BC-- BATT BUS --EPU contactor-- EPU
 * @endverbatim
 *
 * Test equipment: not airborne software.
 */
#ifndef SIM_ELEC_H
#define SIM_ELEC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "elec_params.h"
#include "hal.h"

struct world_s;

/** Buses (nodes of the network). */
typedef enum { EL_BUS_1 = 0, EL_BUS_2, EL_BUS_BATT, EL_BUS_ESS, EL_BUS_COUNT } elec_bus_t;

/** Generators. */
enum { EL_GEN_1 = 0, EL_GEN_2, EL_GENS };

/** Essential bus feeders: from DC BUS 1, from DC BUS 2 and from the battery bus (EBC). */
enum { EL_FEED_1 = 0, EL_FEED_2, EL_FEED_BATT, EL_FEEDS };

/** Contactors. */
typedef enum {
    EL_K_GC1 = 0, /**< Generator 1 contactor: GEN 1 to DC BUS 1. */
    EL_K_GC2,     /**< Generator 2 contactor: GEN 2 to DC BUS 2. */
    EL_K_BTC1,    /**< Bus tie contactor 1: DC BUS 1 to BATT BUS. */
    EL_K_BTC2,    /**< Bus tie contactor 2: DC BUS 2 to BATT BUS. */
    EL_K_BC,      /**< Battery contactor: battery to BATT BUS. */
    EL_K_EF1,     /**< Essential bus feeder from DC BUS 1 (diode). */
    EL_K_EF2,     /**< Essential bus feeder from DC BUS 2 (diode). */
    EL_K_EBC,     /**< Essential bus contactor: BATT BUS to ESS BUS (diode). */
    EL_K_SBC1,    /**< Shed bus contactor 1: DC BUS 1 to SHED BUS 1. */
    EL_K_SBC2,    /**< Shed bus contactor 2: DC BUS 2 to SHED BUS 2. */
    EL_K_EPU,     /**< External power contactor: EPU to BATT BUS. */
    EL_K_COUNT
} elec_contactor_t;

/** Consumers. The first HAL_LANES are the flight computer lanes, in lane order. */
typedef enum {
    EL_C_LANE_A = 0, /**< Lane A: computer, sensor set A, MCE channel A of each actuator. */
    EL_C_LANE_B,     /**< Lane B. */
    EL_C_LANE_C,     /**< Lane C. */
    EL_C_BCU,        /**< Backup control unit with its gyros and inceptor sensors. */
    EL_C_PFD,        /**< Primary flight display. */
    EL_C_ND,         /**< Navigation display. */
    EL_C_ENG,        /**< Engine and vehicle display. */
    EL_C_CAS,        /**< Caution and advisory display. */
    EL_C_STBY,       /**< Standby instrument. */
    EL_C_ESS,        /**< Other essential loads. */
    EL_C_MAIN1,      /**< Other loads of DC BUS 1. */
    EL_C_MAIN2,      /**< Other loads of DC BUS 2. */
    EL_C_SHED1,      /**< Shed bus 1 loads. */
    EL_C_SHED2,      /**< Shed bus 2 loads. */
    EL_C_COUNT
} elec_consumer_t;

/** How a source is working in the present solution of the network. */
typedef enum {
    EL_SRC_OFF = 0, /**< Not conducting (reverse biased, or charge not accepted). */
    EL_SRC_VOLT,    /**< Voltage source behind its resistance. */
    EL_SRC_LIMIT    /**< At its current limit. */
} elec_src_mode_t;

/** Feed of one consumer: the row of the feed table (docs/design/electrical-power.md section 2). */
typedef struct {
    const char *name;  /**< Name on the synoptic and in the feed table. */
    const char *key;   /**< Signal name: elec.c.<key>. */
    uint8_t bus;       /**< Bus that feeds it (elec_bus_t). */
    uint8_t via;       /**< Contactor between the bus and the consumer, EL_K_COUNT when direct. */
    double amps;       /**< Load at ELEC_V_NOM, A. */
    double holdup_s;   /**< Hold-up time of its power supply, s (0: none). */
} elec_consumer_def_t;

/** The model. */
typedef struct {
    /* Cockpit switches. */
    bool sw_bat;                   /**< BAT MSTR on. */
    bool sw_gen[EL_GENS];          /**< GEN 1, GEN 2 on. */
    bool sw_tie[EL_GENS];          /**< BUS TIE 1, 2 in NORM (false: OFF). */
    bool sw_shed_emer;             /**< SHED BUS in EMERG (false: NORM). */
    bool sw_epu;                   /**< External power connected and selected. */
    /* Injected failures. */
    bool f_gen[EL_GENS];           /**< Generator failed (no output). */
    bool f_short[EL_BUS_COUNT];    /**< Bus shorted to ground. */
    bool f_bat;                    /**< Battery open circuit. */
    bool f_tie_open[EL_GENS];      /**< Bus tie contactor stuck open. */
    double intr_s[EL_BUS_COUNT];   /**< Injected power interrupt: time left with the bus cut off, s. */
    /* Contactors. */
    bool k_cmd[EL_K_COUNT];        /**< Commanded closed by the control logic. */
    bool k_on[EL_K_COUNT];         /**< Closed. */
    bool k_trip[EL_K_COUNT];       /**< Tripped by its protection: held open until a reset. */
    double k_t[EL_K_COUNT];        /**< Time since the command differs from the state, s. */
    double trip_t[EL_K_COUNT];     /**< Protection timer, s. */
    double uv_t[EL_GENS];          /**< Bus tie second-stage (undervoltage) timers, s. */
    /* Sources. */
    bool gen_ready[EL_GENS];       /**< Generator turning fast enough to deliver. */
    uint8_t gen_mode[EL_GENS];     /**< elec_src_mode_t of each generator. */
    uint8_t bat_mode;              /**< elec_src_mode_t of the battery (LIMIT: charge current limited). */
    bool d_on[EL_FEEDS];           /**< Feeder diode conducting. */
    double soc;                    /**< Battery state of charge, 0..1. */
    /* Solution. */
    double v[EL_BUS_COUNT];        /**< Bus voltages, V. */
    double gen_a[EL_GENS];         /**< Generator currents, A. */
    double bat_a;                  /**< Battery current, A (positive: discharging). */
    double epu_a;                  /**< External power current, A. */
    double tie_a[EL_GENS];         /**< Bus tie currents, A (positive: from the DC bus to the battery bus). */
    double feed_a[EL_FEEDS];       /**< Essential bus feeder currents, A. */
    double load_a[EL_BUS_COUNT];   /**< Load current drawn from each bus, A. */
    int solves;                    /**< Solutions of the network in the last step. */
    /* Consumers. */
    bool c_on[EL_C_COUNT];         /**< Power supply output on. */
    double c_hold[EL_C_COUNT];     /**< Hold-up time left, s. */
    double c_start[EL_C_COUNT];    /**< Time the input has been good while off, s. */
    double t;                      /**< Model time, s. */
} elec_t;

extern const elec_consumer_def_t elec_consumers[EL_C_COUNT];
extern const char *const elec_bus_names[EL_BUS_COUNT];
extern const char *const elec_bus_keys[EL_BUS_COUNT];
extern const char *const elec_contactor_names[EL_K_COUNT];

/** Switches in their flight positions, no failure, battery at ELEC_BAT_SOC_START, everything off. */
void elec_init(elec_t *e);
/** A simulator start: failures removed, trips reset, battery recharged, consumers powered; external
    power connected when the aircraft starts on the ground with the engines off. */
void elec_start(elec_t *e, bool engines_running);
/** One step of dt s. n1 is the gas-generator speed of each engine, %; on_ground lets external power
    stay connected. */
void elec_step(elec_t *e, const double n1[EL_GENS], bool on_ground, double dt);
/** Remove every injected failure and reset the tripped contactors. */
void elec_faults_clear(elec_t *e);
/** Reset the tripped contactors (the crew's GEN and BUS TIE resets). */
void elec_reset(elec_t *e);
/** Open-circuit voltage of the battery at a state of charge, V. */
double elec_bat_ocv(double soc);
/** Voltage at the input of a consumer, V. */
double elec_volts(const elec_t *e, uint8_t consumer);
/** True while the consumer's power supply delivers. */
bool elec_powered(const elec_t *e, uint8_t consumer);
/** True while the generator is on line: contactor closed and delivering. */
bool elec_gen_online(const elec_t *e, uint8_t gen);
/** Time the battery lasts at its present discharge current down to ELEC_BAT_SOC_KNEE, min; negative
    when it is not discharging. */
double elec_endurance_min(const elec_t *e);
/** Status word of the electrical power monitor (HAL_ELEC_ST_* bits, hal.h). */
uint16_t elec_status(const elec_t *e);
/** What the electrical power monitor measures and sends to the flight computers (hal_elec_t). */
void elec_monitor(const elec_t *e, hal_elec_t *out);
/** Number of injected failures present; describes failure i (0-based) into out when out is not NULL. */
int elec_injected(const elec_t *e, int i, char *out, size_t size);
/** "elec ..." (first = 0) and "fault elec ..." (first = 1) commands; false when not understood. */
bool elec_command(struct world_s *w, char **tok, int n, int first);

#endif /* SIM_ELEC_H */
