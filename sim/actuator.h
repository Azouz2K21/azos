/**
 * @file actuator.h
 * @brief Flight-control actuators and their Motor Control Electronics (verification environment).
 *
 * Four actuators, each with one MCE channel per flight-computer lane (docs/design/actuators-mce.md):
 *
 * - FWD, LEFT, RIGHT (swashplate): electro-hydraulic servo actuators. A dual tandem ram, one
 *   half on each hydraulic system with a pressure-operated bypass valve, metered by a jam-tolerant
 *   dual-slide main control valve driven directly by a linear force motor with three coils (a
 *   direct-drive valve, DDV). Each coil is driven by one MCE channel through a PWM H-bridge.
 * - TAIL: electromechanical actuator (EMA). A brushless motor with three independent winding sets,
 *   each driven by one MCE channel through a three-phase inverter (modelled in the rotor d-q
 *   frame, q axis), a gearbox and a ball screw.
 *
 * Each MCE channel receives its lane's servo command frames on the lane's actuator bus (CAN-A,
 * payload of hal/drivers/mce_icd.c, the same encoder and decoder as the flight computer's HAL),
 * checks their end-to-end protection (alive counter and CRC) and range, closes the position loop
 * on its own ram LVDT, an inner loop on its own
 * spool LVDT (DDV) or resolver speed (EMA), and the current loop, monitors itself and sends its
 * status to its lane in two protected status frames. The channels of one actuator force-sum on the spool or
 * motor shaft, so a disagreeing channel fights the others instead of being averaged.
 *
 * Not airborne software. Units SI unless stated; actuator positions normalised -1..1.
 */
#ifndef ACTUATOR_H
#define ACTUATOR_H

#include <stdbool.h>
#include <stdint.h>

#include "actuator_params.h"
#include "bus_params.h"
#include "e2e.h"
#include "hal.h"
#include "heli.h"

/** Actuators: the servos of the aircraft model (HELI_ACT_*). */
#define ACT_N HELI_ACTS
/** MCE channels of an actuator, one per lane; ACT_CH is their count. */
enum { ACT_CH_A = 0, ACT_CH_B, ACT_CH_C, ACT_CH };

/** Actuator technology. */
typedef enum { ACT_KIND_EHSA = 0, ACT_KIND_EMA = 1 } act_kind_t;

/** Injectable failures of one MCE channel (the "fault mce" command). */
typedef enum {
    MCE_F_COIL_OPEN = 0, /**< Coil (DDV) or winding set (EMA) open circuit. */
    MCE_F_COIL_SHORT,    /**< Short across the coil or winding terminals. */
    MCE_F_STUCK_ON,      /**< Power stage stuck on at full supply voltage (runaway drive). */
    MCE_F_HALT,          /**< MCE processor halted. */
    MCE_F_BUS,           /**< MCE lost its actuator bus (no commands in, no status out). */
    MCE_F_LVDT,          /**< One secondary winding of the ram LVDT open. */
    MCE_F_ISENSE,        /**< Bias on the control current sensor. */
    MCE_F_OVERTEMP,      /**< Power-stage cooling lost: electronics heat up. */
    MCE_F_COUNT
} mce_fault_id_t;

/** Injected failures of one MCE channel. */
typedef struct {
    bool on[MCE_F_COUNT];  /**< Failure present, by mce_fault_id_t. */
    double isense_bias;    /**< Current sensor bias, A. */
    double overtemp_rate;  /**< Electronics heating rate, K/s. */
} mce_fault_t;

/** One MCE channel: its electronics, coil and firmware. */
typedef struct {
    /* electronics and coil (plant) */
    bool powered;         /**< Channel supply on (the lane's power). */
    double i;             /**< Coil branch current, A. */
    double i_b;           /**< Power-stage output current, A. */
    double v_b;           /**< Power-stage output voltage, V. */
    double i_peak;        /**< Largest |i_b| in the present cycle, A. */
    double vbus;          /**< Supply voltage, V. */
    double t_coil;        /**< Coil temperature, deg C. */
    double t_elec;        /**< Electronics temperature, deg C. */
    bool isolated;        /**< Power stage isolated (supply switch open, bridge off). */
    bool k_driven;        /**< This step: bridge driving the coil. */
    double k_vfac, k_rth, k_rt, k_decay; /**< This step: Thevenin voltage factor and resistance,
                                              total loop resistance, R-L decay per substep. */
    double k_grt, k_grds; /**< This step: 1 / k_rt and 1 / switch resistance, S. */
    double lvdt_a;        /**< Ram LVDT secondary A after demodulation (normalised, sum 1). */
    double lvdt_b;        /**< Ram LVDT secondary B after demodulation. */
    double lvdt_cal;      /**< Calibration offset of this channel's ram LVDT, normalised. */
    double inner_cal;     /**< Calibration offset of this channel's spool LVDT, rated openings. */
    /* firmware */
    uint8_t state;        /**< HAL_MCE_ST_*. */
    uint32_t bit;         /**< HAL_MCE_BIT_* word. */
    double halt_t;        /**< Time since the processor halted, s. */
    bool have_cmd;        /**< A command was accepted since the last self-test. */
    uint8_t rx_data[BP_CAN_DATA_MAX]; /**< CAN controller mailbox: latest servo command frame. */
    uint8_t rx_dlc;       /**< Its length. */
    bool rx_new;          /**< The mailbox holds a frame the firmware has not read. */
    e2e_rx_t e2e_rx;      /**< End-to-end receiver of the servo commands. */
    e2e_tx_t e2e_tx[ACT_STS_FRAMES]; /**< Alive counters of status frames 1 and 2. */
    double cmd_age;       /**< Time since the last accepted command, s. */
    uint8_t bad;          /**< Consecutive invalid command frames. */
    bool cmd_engage;      /**< Engage request of the last accepted command. */
    bool cmd_reset;       /**< Reset request of the last accepted command. */
    bool discrete;        /**< Lane engage discrete closed. */
    double pos_cmd;       /**< Position command tracked, normalised. */
    double pos_meas;      /**< Ram LVDT reading, normalised. */
    double inner_dem;     /**< Spool demand (rated openings) or speed demand (rad/s). */
    double inner_meas;    /**< Last spool reading (rated openings) or speed (rad/s). */
    double vel_f;         /**< Filtered spool velocity, rated openings/s. */
    double i_dem;         /**< Current demand, A (dither included). */
    double i_ctl;         /**< Control current sensor reading, A. */
    double i_mon;         /**< Monitor current sensor reading, A. */
    double cur_f;         /**< Reported current: control sensor filtered over a dither period, A. */
    double integ;         /**< Current-loop integrator, V. */
    double v_cmd;         /**< Bridge voltage demand, V. */
    double test_t;        /**< Time into the self-test, s. */
    double test_imax;     /**< Largest current seen in the self-test pulse, A. */
    double dither_t;      /**< Dither phase time, s. */
    double iabs_f;        /**< Filtered |current|, A. */
    double idem_f;        /**< Filtered |current demand|, A. */
    double isense_f;      /**< Filtered control - monitor current, A. */
    double r_num;         /**< Resistance estimator: filtered (v - back-EMF) i. */
    double r_den;         /**< Resistance estimator: filtered i^2. */
    double on_t;          /**< Time since the power stage was enabled, s. */
    double jam_ref;       /**< Ram position when the jam condition began, normalised. */
    double tm_lvdt, tm_open, tm_short, tm_isense, tm_oc, tm_vout, tm_temp, tm_jam; /**< Persistence timers, s. */
    double iccl_age[ACT_CH]; /**< Time since the heartbeat of each channel on the intra-actuator link, s. */
    /* backup link (docs/design/backup-fcs.md) */
    bool bk_mode;         /**< Backup mode: the channel follows the backup control unit (latched until its reset). */
    bool bk_have;         /**< A command frame of the backup link was taken since power-up. */
    double bk_age;        /**< Time since the last one, s. */
    double bk_pos;        /**< Its position command for this actuator, normalised. */
    bool bk_engage;       /**< Its engage flag. */
    bool bk_reset;        /**< Its reset flag. */
    bool bk_fault;        /**< Its fault flag: the unit reports itself degraded. */
    uint8_t bk_seq;       /**< Its sequence number. */
    double bk_nolane_t;   /**< Time the channel's lane has not driven it, s. */
    bool lane_drv;        /**< The channel's lane drives it: relay closed, fresh intact commands with the engage flag,
                               no latched failure of the channel, not in backup mode. True also while a low supply
                               keeps the power stage off: the lane is there. */
    uint8_t mon_ctr;      /**< Lane command frames taken since power-up (wraps): the counter of the monitor tap frame. */
    bool mon_have;        /**< A status frame of the lane's monitor was taken since power-up. */
    double mon_age;       /**< Time since the last one, s. */
    uint8_t mon_flags;    /**< Its flags: heard bits, MON_STS_F_OK, MON_STS_F_TRIP. */
    uint8_t mon_seq;      /**< Its sequence number. */
    bool echo_on;         /**< Fault injection: the command echo of the status is echo, not the command taken. */
    double echo;          /**< That echo. */
    uint16_t seq;         /**< Status computations since power-up (0: none yet). */
    hal_mce_status_t st;  /**< Status of the last cycle (state, discretes, link, BIT, position, command, current). */
} mce_chan_t;

/** One actuator. */
typedef struct {
    act_kind_t kind;      /**< Technology. */
    double x;             /**< Ram (rod) position, normalised. */
    double xdot;          /**< Ram speed, normalised 1/s. */
    double load;          /**< External load along the rod, N (positive pushes towards extension). */
    double azimuth;       /**< Position of the servo round the swashplate, rad (vibratory load phase). */
    /* EHSA */
    double xs;            /**< Primary slide position (metering opening), m. */
    double vs;            /**< Primary slide speed, m/s. */
    double xsec;          /**< Secondary slide displacement, m. */
    double xj;            /**< Primary slide opening relative to the secondary when it jammed, m. */
    bool spool_jammed;    /**< The primary slide is jammed in the secondary. */
    bool bypass[HAL_HYD]; /**< Bypass valve of each half open. */
    double dp[HAL_HYD];   /**< Load pressure of each half, bar. */
    /* EMA */
    double w;             /**< Motor speed, rad/s. */
    mce_chan_t ch[ACT_CH]; /**< MCE channels. */
    bool f_spool_jam;     /**< Injected: primary spool jam (EHSA). */
    bool f_bypass[HAL_HYD]; /**< Injected: bypass valve stuck open (EHSA). */
    mce_fault_t cf[ACT_CH]; /**< Injected channel failures. */
} act_unit_t;

/** Hook for an LVDT error model: returns the reading given the ideal reading (normalised). */
typedef double (*act_lvdt_hook_t)(void *ctx, int act, int chan, double reading);

/** All actuators. */
typedef struct {
    act_unit_t u[ACT_N];      /**< Actuators. */
    double psi_rotor;         /**< Main-rotor azimuth, rad (vibratory loads). */
    uint32_t rng;             /**< Random state (sensor noise). */
    act_lvdt_hook_t lvdt_hook; /**< Optional LVDT error model (sensor-noise package), or NULL. */
    void *lvdt_hook_ctx;      /**< Its context. */
    bool discrete[ACT_CH];    /**< Engage discrete of each lane. */
    double supply[ACT_CH];    /**< Supply voltage of each lane's channels (the bus that feeds the lane), V. */
    bool bk_switch;           /**< Guarded BACKUP FCS switch closed (hardwired to every channel). */
    bool bk_open[ACT_N][ACT_CH]; /**< Injected: the backup link is open towards this channel (it takes no command
                                      frame of the unit; its status frames still come back). */
} act_sys_t;

/** Names of the injectable channel failures, by mce_fault_id_t ("coil_open", ...). */
extern const char *const act_mce_fault_names[MCE_F_COUNT];
/** Names of the MCE channel states, by HAL_MCE_ST_*. */
extern const char *const act_mce_state_names[HAL_MCE_ST_FAILED + 1];

/** Set up the actuators (technology, sensor calibration offsets from seed). */
void act_sys_init(act_sys_t *s, uint32_t seed);
/** Power-up of every MCE at the given positions: self-test, no injected failure. */
void act_sys_reset(act_sys_t *s, const double pos[ACT_N]);
/** Remove every injected actuator and MCE failure. */
void act_faults_clear(act_sys_t *s);
/** Engage discrete and power of a lane (inputs of its MCE channels; a channel powering up runs
    its self-test and forgets any command frame and alive counter). */
void act_sys_power(act_sys_t *s, uint8_t lane, bool discrete, bool powered);
/** Supply voltage of a lane's MCE channels, V (MCE_VBUS until it is set). */
void act_sys_supply(act_sys_t *s, uint8_t lane, double volts);
/** A command frame of the backup link (bcu_link.h) reaches every channel; each checks it itself. */
void act_sys_backup_cmd(act_sys_t *s, const uint8_t *frame);
/** The status frame a channel sends back on the backup link; false when it sends none (unpowered
    or halted). */
bool act_sys_backup_status(const act_sys_t *s, uint8_t act, uint8_t ch, uint8_t *frame);
/** The tap frame a channel sends to its lane's monitor (mon_link.h): the command it took; false when
    it sends none (unpowered or halted). */
bool act_sys_mon_tap(const act_sys_t *s, uint8_t act, uint8_t ch, uint8_t *frame);
/** A status frame of lane ch's monitor reaches that lane's four channels; each checks it itself. */
void act_sys_mon_status(act_sys_t *s, uint8_t ch, const uint8_t *frame);
/** The guarded BACKUP FCS switch as every channel sees it. */
void act_sys_backup_switch(act_sys_t *s, bool closed);
/** Fault injection: the backup link open towards a channel, in the command direction only. */
void act_sys_backup_open(act_sys_t *s, uint8_t act, uint8_t ch, bool open);
/** Fault injection of a common software error of the lanes: the channel's status echoes cmd as the
    command it took (what the lane meant to send) while on is true. */
void act_sys_echo(act_sys_t *s, uint8_t lane, uint8_t act, bool on, double cmd);
/** A servo command frame (CAN-A, BC_ACT_CMD) from a lane reaches the CAN controller of its channel
    of an actuator: kept in the mailbox for the next firmware cycle. False when the channel does
    not take it (unpowered, halted or bus lost). */
bool act_sys_bus_cmd(act_sys_t *s, uint8_t lane, uint8_t act, const uint8_t *data, uint8_t dlc);
/** Status frame def (BC_ACT_STS1 or BC_ACT_STS2) of a lane's channel of an actuator as its MCE
    puts it on CAN-A: payload of mce_icd.c, protected with the channel's own alive counter. lvdt and
    lvdt_ok are the ram position report of the lane's LVDT channel (its sensor error model) for
    status 1. False when the channel sends nothing (unpowered, halted, bus lost, no status yet). */
bool act_sys_bus_status(act_sys_t *s, uint8_t lane, uint8_t act, uint8_t def, float lvdt, bool lvdt_ok,
                        uint8_t data[BP_CAN_DATA_MAX]);
/**
 * One world step: MCE firmware, electronics, valve, ram and motor dynamics, rotor loads. Writes
 * the ram positions to h->act. Hydraulic pressures come from h->hyd; jam and slow faults from
 * in->act_fault.
 */
void act_sys_step(act_sys_t *s, heli_t *h, const heli_in_t *in, double dt);
/** Status of a lane's channel of an actuator as last computed (what its status frames carry);
    false when the channel sends none (unpowered or halted MCE, or bus lost). */
bool act_sys_status(const act_sys_t *s, uint8_t lane, uint8_t act, hal_mce_status_t *out);
/** Force fight of an actuator: half the spread of the driving channels' currents (each
    channel's force is proportional to its current), percent of one channel's rated current;
    0 with fewer than two channels driving. */
double act_force_fight_pct(const act_unit_t *u);
/** Rated current of a channel of the actuator, A. */
double act_rated_current(const act_unit_t *u);
/** Standard normal random number (fast approximation) from the actuator generator. */
double act_gauss(act_sys_t *s);
/** Uniform random number of zero mean and unit variance (cheapest noise, per sample). */
double act_uniform(act_sys_t *s);

/* MCE firmware (sim/mce.c), an implementation independent of the flight software. */

/** Power-up (or reset) of a channel: self-test, latches cleared. */
void mce_power_up(mce_chan_t *c);
/** Firmware cycle of channel k (1.6 kHz): command, sensors, outer loop, monitors, state. */
void mce_cycle(act_sys_t *s, uint8_t a, uint8_t k, double dt);
/** Inner loops of channel k (each substep): spool or speed loop and current loop. */
void mce_inner(act_sys_t *s, uint8_t a, uint8_t k, double dt);
/** Fill the status of channel k after the cycle. */
void mce_status(act_sys_t *s, uint8_t a, uint8_t k);

#endif /* ACTUATOR_H */
