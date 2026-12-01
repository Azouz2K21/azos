/**
 * @file fcs_lane.h
 * @brief One lane of the flight control computer: AZOS configuration and partition data.
 *
 * A lane is an AZOS instance, a HAL and the FCS partitions. Each partition's data are kept in
 * their own structure (p0 to p3) and are touched only by that partition's processes; data
 * cross partitions only through AZOS ports.
 */
#ifndef FCS_LANE_H
#define FCS_LANE_H

#include "azos/azos.h"
#include "fcs_act.h"
#include "fcs_cond.h"
#include "fcs_cue.h"
#include "fcs_types.h"
#include "hal.h"

/** Partition indices. */
enum { PART_FCS = 0, PART_ENGINE = 1, PART_HEALTH = 2, PART_IO = 3, PART_COUNT = 4 };

/** Process indices (schedule table order). */
enum {
    PROC_INPUT = 0, PROC_VOTE, PROC_NAV, PROC_MODES, PROC_GUIDANCE, PROC_CLAW, PROC_OUTPUT,
    PROC_ENGINE, PROC_ENG_MON, PROC_CBIT, PROC_FAULTS, PROC_BIT, PROC_TELEMETRY, PROC_MAINT_IO,
    PROC_OS_HEALTH, PROC_FMS, PROC_COUNT
};

/** Module schedule indices. */
enum { SCHED_FLIGHT = 0, SCHED_MAINT = 1, SCHED_COUNT = 2 };

/**
 * NVM window of the AZOS fault log: after the FCS fault log (bytes 0 to 6207) and before the
 * NVM BIT test word (HAL_NVM_SIZE - 8). The processor port gives AZOS this window only.
 */
#define FCS_NVM_AZOS_LOG_ADDR 6400u
/** Bytes of the AZOS fault log window: a header and AZOS_FAULT_NVM_DEPTH_MAX records. */
#define FCS_NVM_AZOS_LOG_BYTES \
    (AZOS_FAULT_NVM_HDR_BYTES + (AZOS_FAULT_NVM_DEPTH_MAX * AZOS_FAULT_REC_BYTES))

/** Port indices. */
enum {
    PORT_FCS_TO_ENG = 0, PORT_ENG_TO_FCS, PORT_FCS_STATUS, PORT_ENG_STATUS, PORT_HEALTH_TO_FCS,
    PORT_HEALTH_TO_ENG, PORT_TLM_FCS, PORT_TLM_ENG, PORT_TLM_HEALTH, PORT_MAINT_REQ,
    PORT_MAINT_RSP, PORT_COUNT
};

/** Partition P0 (flight control) data. */
typedef struct {
    uint32_t seq;                                /**< Minor frames since start. */
    fcs_lane_state_t state;                      /**< Lane state. */
    ccdl_sensor_msg_t own_sens;                  /**< This lane's sensors this frame. */
    ccdl_sensor_msg_t rx_sens[HAL_LANES];        /**< Sensor messages by lane (own included). */
    bool sens_fresh[HAL_LANES];                  /**< Sensor message fresh and intact. */
    uint32_t last_sens_seq[HAL_LANES];           /**< Last sequence seen per lane. */
    uint8_t sens_stale[HAL_LANES];               /**< Consecutive stale frames per lane. */
    ccdl_cmd_msg_t own_cmd;                      /**< This lane's command message. */
    ccdl_cmd_msg_t rx_cmd[HAL_LANES];            /**< Command messages by lane. */
    bool cmd_fresh[HAL_LANES];                   /**< Command message fresh and intact. */
    uint32_t last_cmd_seq[HAL_LANES];            /**< Last sequence seen per lane. */
    uint8_t cmd_stale[HAL_LANES];                /**< Consecutive stale frames per lane. */
    azos_u8 ccdl_rej[HAL_LANES][CCDL_CHANNELS];      /**< Checks failed by recent messages, bit (1 << fcs_ccdl_result_t). */
    azos_u8 ccdl_rej_hold[HAL_LANES][CCDL_CHANNELS]; /**< Frames left to hold them. */
    uint8_t ccdl_ok;                             /**< Links currently healthy, lane bits. */
    fcs_voted_t v;                               /**< Voted sensors. */
    uint8_t sens_failed[SG_COUNT];               /**< Latched sensor failures, lane bits. */
    uint8_t in_miscount[IN_COUNT][HAL_LANES];    /**< Input miscompare persistence counters. */
    uint8_t in_failed[IN_COUNT];                 /**< Latched input failures, lane bits. */
    uint8_t sens_miscount[SG_COUNT][HAL_LANES];  /**< Miscompare persistence counters. */
    fcs_nav_t nav;                               /**< Navigation solution. */
    float hdot_f, alt_f, ground_elev;            /**< Navigation filter states. */
    bool nav_init;                               /**< Navigation filters initialised. */
    fcs_cond_t cond;                             /**< Input conditioning (fcs_cond.c). */
    fcs_navf_t navf;                             /**< Navigation filters and air-data monitors. */
    bool gnd_learned;                            /**< ground_elev learned from the radar altimeter. */
    float ay_f;                                  /**< Filtered lateral specific force (turn coordination), m/s^2. */
    float phi_trim;                              /**< Bank trim learned by forward-flight heading hold, rad. */
    /* Modes */
    fcs_phase_t phase;                           /**< Flight phase. */
    fcs_law_t law;                               /**< Control law. */
    uint16_t ap;                                 /**< Engaged autopilot modes. */
    bool fwd_mode;                               /**< Forward-flight (speed-hold) mode. */
    bool stick_recentre;                         /**< Wait for a centred stick after mode change. */
    bool hdg_hold;                               /**< Heading hold active. */
    bool alt_hold;                               /**< Altitude hold active. */
    bool pos_hold;                               /**< Position hold active. */
    uint8_t hover_phase;                         /**< Automatic hover phase (fcs_hover_phase_t). */
    float pos_ref_n, pos_ref_e;                  /**< Position hold reference, m. */
    float psi_ref;                               /**< Heading reference, rad. */
    float alt_ref;                               /**< Altitude reference, m. */
    float spd_ref;                               /**< Forward speed reference, m/s. */
    float vy_ref;                                /**< Lateral speed reference, m/s. */
    uint16_t ground_timer;                       /**< Frames on ground. */
    uint16_t degraded_timer;                     /**< Frames with attitude invalid. */
    uint16_t ap_disc_timer;                      /**< Frames to show AP disconnect. */
    /* Guidance */
    fcs_guid_t guid;                             /**< Outer-loop commands. */
    float vx_int, vy_int;                        /**< Velocity-loop integrators. */
    bool guid_fwd_prev;                          /**< Forward-flight mode in the last frame. */
    bool guid_init;                              /**< Guidance references initialised. */
    /* Control law */
    const fcs_claw_ops_t *claw;                  /**< This lane's implementation. */
    uint64_t claw_state[FCS_CLAW_STATE_BYTES / 8u]; /**< Its state (aligned storage). */
    fcs_claw_in_t claw_in;                       /**< Last input. */
    fcs_claw_out_t claw_out;                     /**< Last output. */
    /* Output */
    float servo_voted[HAL_ACTS];                 /**< Voted servo command. */
    float servo_lane[HAL_LANES][HAL_ACTS];       /**< Commands of each lane. */
    float miscompare[HAL_LANES];                 /**< Largest difference from the vote. */
    uint8_t lane_miscount[HAL_LANES];            /**< Miscompare persistence per lane. */
    uint8_t vote_out;                            /**< Lanes this lane votes failed. */
    uint8_t voted_out;                           /**< Lanes voted out by two lanes. */
    uint8_t engaged_mask;                        /**< Lanes reporting engaged. */
    bool engaged;                                /**< This lane's outputs engaged. */
    bool own_fault;                              /**< This lane latched a self-detected fault. */
    bool wrap_fault;                             /**< Output wrap-around fault. */
    uint8_t wrap_count[HAL_ACTS];                /**< Wrap-around persistence. */
    uint16_t agree_count;                        /**< Frames agreeing with the vote (re-engage). */
    float last_cmd[HAL_ACTS];                    /**< Command sent last frame. */
    uint32_t reset_seen;                         /**< Last FCC reset count handled. */
    msg_eng_to_fcs_t eng;                        /**< Latest engine data. */
    fcs_fms_t fms;                               /**< Flight management. */
    msg_health_to_fcs_t health;                  /**< Latest health commands. */
    fcs_cue_state_t cue;                         /**< Tactile cues of the active inceptors. */
    fcs_act_p0_t act;                            /**< Actuator management (fcs_act.c). */
} fcs_p0_t;

/** Per-engine control data of P1. */
typedef struct {
    fcs_eng_state_t state;   /**< Control state. */
    float wf;                /**< Fuel demand, 0..1. */
    float gov_int;           /**< Governor integrator. */
    float nr_ref;            /**< Governor rotor speed reference (ramps up at rotor run-up), %. */
    bool gov_on;             /**< Rotor speed governor running (FLY or OEI) in the last frame. */
    uint16_t timer;          /**< Frames in the current state. */
    uint16_t start_timer;    /**< Frames since the start began (CRANK, LIGHTOFF, ACCEL). */
    uint16_t fail_count;     /**< Failure detection persistence. */
    float n1_ref;            /**< N1 at the start of the hung-start window. */
    bool lit;                /**< Light-off detected. */
    uint8_t abort_reason;    /**< fcs_abort_t of the last start. */
    uint8_t relights;        /**< Automatic relight attempts. */
    bool failed_latched;     /**< Failure detected and not yet cleared. */
    uint16_t exc_n[3];       /**< Exceedance persistence: TOT, torque, N1 (monitor frames). */
} fcs_engine_t;

/** Partition P1 (engine control) data. */
typedef struct {
    fcs_engine_t e[HAL_ENGINES];  /**< Engines. */
    msg_fcs_to_eng_t in;          /**< Latest input from P0. */
    bool in_ok;                   /**< Input fresh. */
    msg_health_to_eng_t health;   /**< Latest interlocks from P2. */
    bool was_flying;              /**< Engines governed in flight before. */
    float nr_prev;                /**< Rotor speed in the last frame, %. */
    float nr_dot;                 /**< Filtered rotor speed rate, %/s. */
    bool nr_init;                 /**< nr_prev holds a sample. */
    msg_eng_status_t status;      /**< Monitoring result. */
    fcs_dt_t dt;                  /**< Drive-train, engine-oil and fuel monitoring. */
} fcs_p1_t;

/** Largest number of faults tracked at once. */
#define FCS_FAULTS_MAX 48u

/** Tracked fault. */
typedef struct {
    fcs_fault_code_t code; /**< fcs_fault_t (16 bits: codes above 255 exist). */
    uint8_t detail;    /**< Fault detail. */
    bool active;       /**< Condition present. */
    bool logged;       /**< Written to the fault log. */
    azos_bool cleared; /**< Its clear written to the AZOS fault log since it was (fcs_fault_log.h). */
    azos_u16 occurrences; /**< Detections since P2 started, each re-detection after a clear counted (saturates). */
    azos_u32 last_frame;  /**< P2 frame count (uptime_frames) at its last detection. */
} fcs_fault_entry_t;

/** Partition P2 (health) data. */
typedef struct {
    msg_fcs_status_t fcs;              /**< Latest FCS status. */
    bool fcs_ok;                       /**< FCS status fresh. */
    uint32_t status_seq;               /**< Counter of the last status whose buttons were handled. */
    msg_eng_status_t eng;              /**< Latest engine status. */
    bool eng_ok;                       /**< Engine status fresh. */
    /* PBIT */
    fcs_bit_status_t pbit;             /**< Power-up BIT status. */
    uint8_t pbit_step;                 /**< Current step. */
    uint16_t pbit_timer;               /**< Frames in the step. */
    fcs_fault_code_t pbit_fault;       /**< First failing check (fcs_fault_t). */
    /* IBIT */
    fcs_bit_status_t ibit;             /**< Initiated BIT status. */
    uint8_t ibit_step;                 /**< Current step. */
    uint16_t ibit_timer;               /**< Frames in the step. */
    uint8_t ibit_progress;             /**< Progress, %. */
    float ibit_cmd[HAL_ACTS];          /**< Servo commands of the stroke test. */
    bool ibit_drive;                   /**< IBIT drives the servos. */
    bool ibit_disengage;               /**< IBIT engage-relay test. */
    uint8_t ibit_solo;                 /**< IBIT channel test: lane whose MCE channels drive alone. */
    /* Maintenance */
    bool maint;                        /**< Maintenance mode active. */
    bool rig_active;                   /**< Rigging active. */
    uint8_t rig_act;                   /**< Actuator rigged, or 0xFF. */
    float rig_pos;                     /**< Rigging command. */
    uint32_t reset_count;              /**< Accepted FCC resets. */
    /* Faults */
    azos_t *os;                        /**< The lane's AZOS instance, for the fault records (fcs_fault_log.h). */
    fcs_fault_entry_t faults[FCS_FAULTS_MAX]; /**< Tracked faults. */
    uint8_t n_faults;                  /**< Entries used. */
    uint16_t persist[16];              /**< Persistence counters of CBIT monitors. */
    uint32_t os_log_seen;              /**< AZOS log entries already processed. */
    uint8_t cas[FCS_CAS_MAX];          /**< Active crew alerts. */
    uint8_t n_cas;                     /**< Number of active alerts. */
    bool cas_on[CAS_COUNT];            /**< Alert condition in the last frame. */
    bool cas_unack[CAS_COUNT];         /**< Warning or caution not yet acknowledged. */
    bool ack_warn;                     /**< MASTER WARNING pressed since the last frame. */
    bool ack_caut;                     /**< MASTER CAUTION pressed since the last frame. */
    hal_annunc_t annunc;               /**< Annunciator outputs. */
    fcs_health_t health;               /**< Lane health. */
    /* Fault log in NVM */
    uint32_t log_seq;                  /**< Next record sequence number. */
    uint16_t log_count;                /**< Records held. */
    uint16_t log_head;                 /**< Next record slot. */
    uint8_t pending[8];                /**< Fault-table entries waiting to be written. */
    uint8_t n_pending;                 /**< Entries waiting. */
    uint32_t uptime_frames;            /**< Minor frames since start (for time stamps). */
    uint16_t power_cycles;             /**< Power-ups recorded in NVM. */
    /* Background checks */
    uint32_t scrub[16];                /**< Background RAM test region. */
    uint8_t slack_phase;               /**< Next background check. */
} fcs_p2_t;

/** Partition P3 (I/O) data. */
typedef struct {
    fcs_bus_msg_t bus;      /**< Telemetry frame. */
    uint32_t seq;           /**< Frames sent. */
} fcs_p3_t;

/** One lane. */
typedef struct {
    uint8_t lane;                                 /**< Lane identity, 0..2. */
    const hal_t *hal;                             /**< Platform. */
    azos_t *os;                                   /**< Operating system instance. */
    bool simplex;                                 /**< Single-lane bench mode (no CCDL partners). */
    azos_partition_cfg_t parts[PART_COUNT];       /**< Partition table. */
    azos_process_cfg_t procs[PROC_COUNT];         /**< Schedule table. */
    azos_slack_cfg_t slack[2];                    /**< Slack processes. */
    azos_port_cfg_t ports[PORT_COUNT];            /**< Port table. */
    azos_region_cfg_t regions[PART_COUNT];        /**< Memory regions: partition data. */
    azos_config_t cfg;                            /**< AZOS configuration. */
    fcs_p0_t p0;                                  /**< Partition P0. */
    fcs_p1_t p1;                                  /**< Partition P1. */
    fcs_p2_t p2;                                  /**< Partition P2. */
    fcs_p3_t p3;                                  /**< Partition P3. */
} fcs_lane_t;

azos_status_t fcs_lane_init(fcs_lane_t *l, azos_t *os, const azos_port_t *port, const hal_t *hal,
                            bool simplex);
const fcs_claw_ops_t *fcs_claw_for_lane(uint8_t lane);

#endif /* FCS_LANE_H */
