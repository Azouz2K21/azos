/**
 * @file mon_host.h
 * @brief The lane monitors' computers in the simulator: one per lane, powered with its lane, reading
 *        that lane's rate gyros and inceptor sensors through its own receivers, the tap frames of
 *        the lane's MCE channels, its discretes, its oscillator and watchdog, and driving its
 *        latching relay, which is in series with the lane's engage relay. Each runs the monitor's
 *        software (apps/monitor) once per MON_FRAME_US.
 *
 * Commands (docs/icd/ground-station-protocol.md):
 *   mon reset                                         press MON RESET (held MONH_RESET_HOLD_S)
 *   fault mon <A|B|C|all> <halt|frozen|gyro|clock|relay|none>   failures of a monitor
 *
 * Verification: AZOS_MON_MEASURE=1 lets every monitor run without ever opening its relay (a trip is
 * counted and cleared); mon_host_stats_take() gives the margins measured since the last call.
 *
 * Test equipment: not airborne software.
 */
#ifndef SIM_MON_HOST_H
#define SIM_MON_HOST_H

#include <stdbool.h>
#include <stdint.h>

#include "hal.h"
#include "mon.h"
#include "mon_host_params.h"

struct world_s;

/** Injected failures of a monitor. */
typedef enum {
    MONF_NONE = 0,
    MONF_HALT,   /**< Its processor halts: no status frame, its watchdog disables the trip coil. */
    MONF_FROZEN, /**< Its tap receivers repeat the last frame of each channel (a frozen read-back). */
    MONF_GYRO,   /**< The lane's gyro messages repeat (sequence number stuck) at its receiver. */
    MONF_CLOCK,  /**< Its frame clock runs fast against the oscillator. */
    MONF_RELAY,  /**< Its relay is welded closed: the trip coil cannot open it. */
    MONF_COUNT
} mon_host_fault_t;

/** One lane's monitor computer. */
typedef struct {
    mon_t mon;                 /**< The monitor's software data. */
    mon_io_t io;               /**< Its device registers. */
    bool powered;              /**< Powered (with its lane). */
    uint32_t ticks;            /**< Simulator steps since its last frame. */
    uint8_t fault;             /**< mon_host_fault_t. */
    bool closed;               /**< Relay contact closed (latching: kept without power). */
    bool wdg_ok;               /**< Its watchdog has not bitten. */
    uint8_t wdg_last;          /**< Watchdog output at the last frame. */
    uint32_t wdg_same;         /**< Frames without a toggle. */
    double osc;                /**< Oscillator count, fractional. */
    uint16_t log_seen;         /**< Fault records already shown as events. */
    uint8_t tx_seen;           /**< Status frames already sent. */
    uint8_t frozen[HAL_ACTS][MON_TAP_BYTES]; /**< Tap frames kept for the "frozen" failure. */
    double e_prev[MON_AXES];   /**< Measurement: meas - center of the last frame. */
    bool e_have[MON_AXES];     /**< Measurement: e_prev is from a checked frame. */
} mon_unit_t;

/** Margins measured since the last mon_host_stats_take(), over every monitor of every world. */
typedef struct {
    double peak[MON_AXES];     /**< Largest deviation as a share of the band edge on its side. */
    double rate[MON_AXES];     /**< Largest change of the deviation in a frame as a share of MON_RATE_MAX. */
    unsigned count[MON_AXES];  /**< Largest confirmation count. */
    unsigned trips;            /**< Trips. */
    char first[MONH_STATS_LINE]; /**< The first trip: lane, axis, reason, time. */
} mon_host_stats_t;

void mon_host_init(struct world_s *w);
/** A simulator start: every monitor powers up again with its relay closed, no failure. */
void mon_host_start(struct world_s *w);
/** One simulator step of every monitor (before the relays are applied). */
void mon_host_step(struct world_s *w);
/** True while the relay of lane's monitor is closed. */
bool mon_host_closed(const struct world_s *w, uint8_t lane);
/** State name for the ground station: OFF, PBIT, OK, TRIPPED, FAILED, HALTED, NO CHECK. */
const char *mon_host_state(const struct world_s *w, uint8_t lane);
/** Injected failure of lane's monitor, or NULL when none. */
const char *mon_host_fault_text(const struct world_s *w, uint8_t lane);
/** Every injected failure of the monitors removed (a halted one restarts). */
void mon_host_fault_clear(struct world_s *w);
/** "mon ..." (first = 0) and "fault mon ..." (first = 1) commands; false when not understood. */
bool mon_host_command(struct world_s *w, char **tok, int n, int first);
/** The margins measured since the last call, and start again. */
mon_host_stats_t mon_host_stats_take(void);
/** Mark the end of a test case in the trace file (verification only; nothing without AZOS_MON_TRACE). */
void mon_host_trace_mark(const char *name);

extern const char *const mon_host_fault_names[MONF_COUNT];

#endif /* SIM_MON_HOST_H */
