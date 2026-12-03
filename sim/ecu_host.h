/**
 * @file ecu_host.h
 * @brief The engine control units in the simulator: one unit per engine, each with two channels A
 *        and B on their own computers. Each channel reads its engine's sensors, the engine switch,
 *        the weight-on-wheels contact and the collective lever through its own inputs, hears the
 *        lanes on the three engine buses (CAN-E), talks to its partner and to the other unit, and
 *        drives its coil of the fuel metering unit's torque motor; the selection hardware gives the
 *        coil drive to channel A first and to B when A is not healthy. Each runs the unit's
 *        software (apps/ecu) once per ECU_FRAME_US.
 *
 * Authority (pull request 1): by default the fuel metering units follow the lanes' engine
 * commands as before ("shadow": the units run beside the lanes and are compared with them);
 * "ecu authority on" gives the metering units to the units, and with no channel driving a unit's
 * metering unit governs on its own (the reversion governor of world.c).
 *
 * Commands (docs/icd/ground-station-protocol.md):
 *   ecu authority <on|off>                                       who drives the metering units
 *   fault ecu <1|2|all> <A|B|both> <halt|n1|n2|lever|xch|xeng|bus|switch|coil|none>
 * Test equipment: not airborne software.
 */
#ifndef SIM_ECU_HOST_H
#define SIM_ECU_HOST_H

#include <stdbool.h>
#include <stdint.h>

#include "ecu.h"
#include "ecu_host_params.h"
#include "hal.h"
#include "noise.h"

struct world_s;

/** Injected failures of a channel. */
typedef enum {
    ECUF_NONE = 0,
    ECUF_HALT,   /**< Its processor halts: its watchdog drops its outputs. */
    ECUF_N1,     /**< Its N1 input reports a wire break. */
    ECUF_N2,     /**< Its N2 input reports a wire break. */
    ECUF_LEVER,  /**< Its collective lever input reports a wire break. */
    ECUF_XCH,    /**< Its cross-channel link is cut (both ways). */
    ECUF_XENG,   /**< Its cross-engine link is cut (both ways). */
    ECUF_BUS,    /**< Its engine bus transceivers are dead: it hears no lane and no lane hears it. */
    ECUF_SWITCH, /**< Both contacts of its engine switch input read closed. */
    ECUF_COIL,   /**< Its coil is open: no current flows. */
    ECUF_RX,     /**< Its engine bus receivers are dead: it hears no lane, the lanes still hear it. */
    ECUF_COUNT
} ecu_host_fault_t;

/** Injected failures of a fuel metering unit. */
typedef enum {
    FMUF_NONE = 0,
    FMUF_STUCK, /**< Its transfer valve is stuck in the normal position: no reversion, the metering valve falls to its null. */
    FMUF_HELD,  /**< Its transfer valve stays on the reversion governor once it has gone there. */
    FMUF_LINE,  /**< The line of its position switch is open: no report to the units, the lanes or the lamp. */
    FMUF_COUNT
} fmu_fault_t;

/** Lamps of the engine annunciator (hard-wired, no software). */
typedef struct {
    bool fuel_rev;  /**< ENG n FUEL REV: lit by the position switch of the transfer valve. */
    bool ecu;       /**< ENG n ECU: lit by the caution discrete of either channel of the unit. */
    bool test;      /**< A channel of the unit holds its TEST discrete (reversion test running). */
    bool hold;      /**< The master caution input of the FUEL REV lamp is held off (test, on the ground, bounded). */
    uint32_t test_us; /**< Time the TEST discrete has been held, us. */
} ecu_lamps_t;

/** One channel of an engine control unit and its computer. */
typedef struct {
    ecu_t ecu;                 /**< The channel's software data. */
    ecu_io_t io;               /**< Its device registers. */
    bool powered;              /**< Powered. */
    uint32_t ticks;            /**< Simulator steps since its last frame. */
    uint8_t fault;             /**< ecu_host_fault_t. */
    bool wdg_ok;               /**< Its watchdog has not bitten. */
    uint8_t wdg_last;          /**< Watchdog output at the last frame. */
    uint32_t wdg_same;         /**< Frames without a toggle. */
    uint16_t log_seen;         /**< Fault records already shown as events. */
    uint32_t sts_seen[ECU_STS_MSGS]; /**< Status payloads already sent. */
    uint32_t xch_seen;         /**< Cross-channel frames already passed to the partner. */
    uint32_t xeng_seen;        /**< Cross-engine frames already passed to the other unit. */
    uint8_t mode_seen;         /**< Mode last shown as an event. */
    bool booted;               /**< It has powered up since the simulator start. */
    bool tq_primed;            /**< Its torquemeter model holds a value. */
    double tq_lag;             /**< Torque behind the lag of its torquemeter, %. */
    nz_rng_t tq_rng;           /**< Noise stream of its torquemeter. */
} ecu_chan_t;

/** The engine control units. */
typedef struct {
    ecu_chan_t ch[HAL_ENGINES][ECU_CHANNELS]; /**< [engine][A, B]. */
    uint8_t sel[HAL_ENGINES];  /**< Channel the selection hardware has in control. */
    bool authority;            /**< The units drive the fuel metering units (the default; "ecu authority off": the lanes do, for comparison). */
    double fmv[HAL_ENGINES];   /**< Fuel metering valve position, 0..1 (what is metered). */
    bool rev[HAL_ENGINES];     /**< Transfer valve of each fuel metering unit on its reversion governor. */
    uint8_t fmu_fault[HAL_ENGINES]; /**< fmu_fault_t. */
    ecu_lamps_t lamp[HAL_ENGINES];  /**< The engine annunciator. */
    bool master_caution;       /**< The engine annunciator's input of MASTER CAUTION. */
    bool tested[HAL_ENGINES];  /**< The simulator started with this engine running: its start, and the reversion test in it, are taken as done. */
    bool driven[HAL_ENGINES];  /**< A channel has driven this engine's metering unit since the simulator start. */
    uint32_t start_us[HAL_ENGINES]; /**< Time since the simulator start while no channel has driven yet, us (saturating at the grace time). */
} ecu_host_t;

/** Comparison of the units with the lanes since the last ecu_host_stats_take(), over every world. */
typedef struct {
    unsigned frames;           /**< Frames of a channel in control with the engine delivering power. */
    double max_dwf;            /**< Largest |fuel demand of the unit - fuel metered|. */
    double sum_dwf;            /**< Sum of |fuel demand of the unit - fuel metered|. */
    unsigned over;             /**< Frames with the difference above ECUH_SHADOW_WF_TOL. */
    unsigned changeovers;      /**< Changes of the selection hardware. */
    unsigned autonomous;       /**< Frames of a channel in control governing alone. */
    unsigned reversion;        /**< Frames of the units with a metering unit on its reversion governor (authority on). */
    char first[ECUH_STATS_LINE]; /**< The first disagreement: engine, channel, values, time. */
} ecu_host_stats_t;

/** Engine limits watched while a unit governs (FLY or OEI): torque, N1, TOT. */
enum { ECUX_TQ = 0, ECUX_N1, ECUX_TOT, ECUX_N };

/** Exceedances of the active limits (AEO, or OEI in the OEI state) with a unit governing, since
    the process started, over every world (verification only). */
typedef struct {
    double over[ECUX_N];       /**< Largest value above the active limit: %, %, deg C (0: never above). */
    double longest_s[ECUX_N];  /**< Longest time continuously above the active limit, s. */
    double alert_s[ECUX_N];    /**< Longest time continuously above the limit plus the transient band (torque: ECU_TQ_TRANS_BAND; N1 and TOT: none). */
    unsigned lane_faults;      /**< Bit q: a lane logged its exceedance fault of quantity q (FLT_ENG_OVERTORQUE, FLT_ENG_N1_HIGH, FLT_ENG_OVERTEMP). */
} ecu_host_exceed_t;

/** The exceedances so far. */
const ecu_host_exceed_t *ecu_host_exceed(void);
/** The exceedances since the last call, and start again. */
ecu_host_exceed_t ecu_host_exceed_take(void);

void ecu_host_init(struct world_s *w);
/** A simulator start: every channel powers up again, no failure, the authority kept. */
void ecu_host_start(struct world_s *w);
/** One simulator step of every channel (after the buses, before the engine commands). */
void ecu_host_step(struct world_s *w);
/** A supervision frame of a lane on its engine bus reaches both channels of the engine's unit. */
void ecu_host_sup(struct world_s *w, uint8_t lane, uint8_t eng, uint32_t id, uint8_t dlc, const uint8_t *data);
/** Engine commands of the units with authority: true when a channel of engine e drives, with its
    fuel demand and discretes in cmd (only engine e written). */
bool ecu_host_engine(const struct world_s *w, uint8_t e, hal_engine_cmd_t *cmd);
/** The line of the transfer valve's position switch of engine e: to both channels, the engine
    interface unit and the ENG n FUEL REV lamp. */
bool ecu_host_lamp_line(const struct world_s *w, uint8_t e);
/** State text of an engine's unit for the ground station: OFF, PBIT, A, B, A AUTO, B AUTO, NONE. */
const char *ecu_host_state(const struct world_s *w, uint8_t e);
/** Injected failure of a channel, or NULL when none. */
const char *ecu_host_fault_text(const struct world_s *w, uint8_t e, uint8_t ch);
/** Every injected failure of the units removed (a halted channel restarts). */
void ecu_host_fault_clear(struct world_s *w);
/** "ecu ..." (first = 0) and "fault ecu ..." (first = 1) commands; false when not understood. */
bool ecu_host_command(struct world_s *w, char **tok, int n, int first);
/** The comparison since the last call, and start again. */
ecu_host_stats_t ecu_host_stats_take(void);

extern const char *const ecu_host_fault_names[ECUF_COUNT];
extern const char *const ecu_host_fmu_fault_names[FMUF_COUNT];

#endif /* SIM_ECU_HOST_H */
