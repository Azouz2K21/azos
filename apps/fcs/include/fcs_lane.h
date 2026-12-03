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
#include "fcs_elec.h"
#include "fcs_power.h"
#include "fcs_cond.h"
#include "fcs_cue.h"
#include "fcs_types.h"
#include "hal.h"

/** Partition indices. */
enum { PART_FCS = 0, PART_ENGINE, PART_HEALTH, PART_IO, PART_COUNT };

/** Process indices (schedule table order). */
enum {
    PROC_INPUT = 0, PROC_VOTE, PROC_NAV, PROC_MODES, PROC_GUIDANCE, PROC_CLAW, PROC_OUTPUT,
    PROC_ENGINE, PROC_ENG_MON, PROC_CBIT, PROC_FAULTS, PROC_BIT, PROC_TELEMETRY, PROC_MAINT_IO,
    PROC_OS_HEALTH, PROC_FMS, PROC_COUNT
};

/** Module schedule indices. */
enum { SCHED_FLIGHT = 0, SCHED_MAINT, SCHED_COUNT };

/* NVM window of the AZOS fault log: from FCS_NVM_AZOS_LOG_ADDR (fcs_core_params.h), after the FCS
   fault log and before the NVM BIT test word. The processor port gives AZOS this window only. */
/** Bytes of the AZOS fault log window: a header and AZOS_FAULT_NVM_DEPTH_MAX records. */
#define FCS_NVM_AZOS_LOG_BYTES \
    (AZOS_FAULT_NVM_HDR_BYTES + (AZOS_FAULT_NVM_DEPTH_MAX * AZOS_FAULT_REC_BYTES))

/** Port indices. */
enum {
    PORT_FCS_TO_ENG = 0, PORT_ENG_TO_FCS, PORT_FCS_STATUS, PORT_ENG_STATUS, PORT_HEALTH_TO_FCS,
    PORT_HEALTH_TO_ENG, PORT_TLM_FCS, PORT_TLM_ENG, PORT_TLM_HEALTH, PORT_MAINT_REQ,
    PORT_MAINT_RSP, PORT_COUNT
};

/** Tail rotor drive failure: monitor, cross-lane vote and response (fcs_tail.c, partition P0). */
typedef struct {
    azos_f32 ped_ref;    /**< Slow reference of the tail servo position (its trim), -1..1. */
    azos_bool ped_init;  /**< ped_ref holds a value. */
    azos_u16 yaw_n;      /**< Frames the yaw has not answered the tail rotor command. */
    azos_u16 strong_n;   /**< Frames of the stronger condition used without the speed sensor. */
    azos_u16 only_n;     /**< Frames of speed evidence without yaw evidence. */
    azos_u8 flags;       /**< TLB_* of this lane. */
    azos_bool fail;      /**< Drive failure latched (voted). */
    azos_bool idle;      /**< Engines commanded to idle (latched). */
    azos_bool land_req;  /**< Autorotative landing requested (AUTO LAND, or the flight management). */
    azos_f32 trk_ref;    /**< Ground track held by the roll axis after the failure, rad. */
    azos_bool trk_hold;  /**< trk_ref holds a track. */
} fcs_tail_t;

/** Partition P0 (flight control) data. */
typedef struct {
    azos_u32 seq;                                /**< Minor frames since start. */
    fcs_lane_state_t state;                      /**< Lane state. */
    ccdl_sensor_msg_t own_sens;                  /**< This lane's sensors this frame. */
    ccdl_sensor_msg_t rx_sens[HAL_LANES];        /**< Sensor messages by lane (own included). */
    azos_bool sens_fresh[HAL_LANES];             /**< Sensor message fresh and intact. */
    azos_u32 last_sens_seq[HAL_LANES];           /**< Last sequence seen per lane. */
    azos_u8 sens_stale[HAL_LANES];               /**< Consecutive stale frames per lane. */
    ccdl_cmd_msg_t own_cmd;                      /**< This lane's command message. */
    ccdl_cmd_msg_t rx_cmd[HAL_LANES];            /**< Command messages by lane. */
    azos_bool cmd_fresh[HAL_LANES];              /**< Command message fresh and intact. */
    azos_u32 last_cmd_seq[HAL_LANES];            /**< Last sequence seen per lane. */
    azos_u8 cmd_stale[HAL_LANES];                /**< Consecutive stale frames per lane. */
    azos_u8 ccdl_rej[HAL_LANES][CCDL_CHANNELS];      /**< Checks failed by recent messages, bit (1 << fcs_ccdl_result_t). */
    azos_u8 ccdl_rej_hold[HAL_LANES][CCDL_CHANNELS]; /**< Frames left to hold them. */
    azos_u8 ccdl_ok;                             /**< Links currently healthy, lane bits. */
    fcs_voted_t v;                               /**< Voted sensors. */
    fcs_settle_t settle[SET_COUNT];              /**< Debounce of the voted switches. */
    azos_u8 sens_failed[SG_COUNT];               /**< Latched sensor failures, lane bits. */
    azos_u8 in_miscount[IN_COUNT][HAL_LANES];    /**< Input miscompare persistence counters. */
    azos_u8 in_failed[IN_COUNT];                 /**< Latched input failures, lane bits. */
    azos_u8 sens_miscount[SG_COUNT][HAL_LANES];  /**< Miscompare persistence counters. */
    fcs_nav_t nav;                               /**< Navigation solution. */
    azos_f32 hdot_f, alt_f, ground_elev;         /**< Navigation filter states. */
    azos_bool nav_init;                          /**< Navigation filters initialised. */
    fcs_cond_t cond;                             /**< Input conditioning (fcs_cond.c). */
    fcs_navf_t navf;                             /**< Navigation filters and air-data monitors. */
    azos_bool gnd_learned;                       /**< ground_elev learned from the radar altimeter. */
    azos_f32 ay_f;                               /**< Filtered lateral specific force (turn coordination), m/s^2. */
    azos_f32 phi_trim;                           /**< Bank trim learned by forward-flight heading hold, rad. */
    azos_f32 tail_f;                             /**< Filtered tail-wind component along the heading (low-speed speed range), m/s. */
    /* Modes */
    fcs_phase_t phase;                           /**< Flight phase. */
    fcs_law_t law;                               /**< Control law. */
    azos_u16 ap;                                 /**< Engaged autopilot modes. */
    azos_bool fwd_mode;                          /**< Forward-flight (speed-hold) mode. */
    azos_bool stick_recentre;                    /**< Wait for a centred stick after mode change. */
    azos_bool hdg_hold;                          /**< Heading hold active. */
    azos_bool alt_hold;                          /**< Altitude hold active. */
    azos_bool pos_hold;                          /**< Position hold active. */
    azos_u8 hover_phase;                         /**< Automatic hover phase (fcs_hover_phase_t). */
    hal_geo_t pos_ref;                           /**< Position hold reference, WGS-84. */
    azos_f32 psi_ref;                            /**< Heading reference, rad. */
    azos_f32 alt_ref;                            /**< Altitude reference, m. */
    azos_f32 spd_ref;                            /**< Forward speed reference, m/s. */
    azos_f32 vy_ref;                             /**< Lateral speed reference, m/s. */
    azos_u16 ground_timer;                       /**< Frames on ground. */
    azos_u16 degraded_timer;                     /**< Frames with attitude invalid. */
    azos_u16 ap_disc_timer;                      /**< Frames to show AP disconnect. */
    azos_u8 fms_why;                             /**< fcs_fms_why_t: why the FMS mode is not engaged after the crew tried. */
    /* Guidance */
    fcs_guid_t guid;                             /**< Outer-loop commands. */
    azos_f32 vx_int, vy_int;                     /**< Velocity-loop integrators. */
    azos_bool guid_fwd_prev;                     /**< Forward-flight mode in the last frame. */
    azos_bool guid_init;                         /**< Guidance references initialised. */
    fcs_arl_t arl;                               /**< Automatic autorotative landing. */
    fcs_tail_t tail;                             /**< Tail rotor drive failure monitor and response. */
    /* Control law */
    const fcs_claw_ops_t *claw;                  /**< This lane's implementation. */
    /** Its state (64-bit aligned storage). */
    azos_u64 claw_state[FCS_CLAW_STATE_BYTES / sizeof(azos_u64)];
    fcs_claw_in_t claw_in;                       /**< Last input. */
    azos_f32 theta_ref;                          /**< Pitch reference after the rate limit, rad. */
    azos_f32 phi_ref;                            /**< Roll reference after the rate limit, rad. */
    fcs_claw_out_t claw_out;                     /**< Last output. */
    /* Output */
    azos_f32 servo_voted[HAL_ACTS];              /**< Voted servo command. */
    azos_f32 servo_lane[HAL_LANES][HAL_ACTS];    /**< Commands of each lane. */
    azos_f32 miscompare[HAL_LANES];              /**< Largest difference from the vote. */
    azos_u8 lane_miscount[HAL_LANES];            /**< Miscompare persistence per lane. */
    azos_u8 vote_out;                            /**< Lanes this lane votes failed (its ballot): for their command or their link. */
    azos_u8 ballot_cmd;                          /**< Lanes this lane votes failed for their command, until an FCC reset. */
    azos_u8 ballot_link;                         /**< Lanes this lane votes failed for their link, until the link is confirmed healthy. */
    azos_u16 link_good[HAL_LANES];               /**< Frames in a row each link has been healthy (saturating). */
    azos_u8 cmd_nan;                             /**< Lanes whose fresh command message holds a value that is not finite, this frame. */
    azos_u8 cmd_nan_seen;                        /**< The same, kept until an FCC reset (maintenance). */
    azos_u8 in_nan;                              /**< Control-law input found not finite this frame: 1 + fcs_claw_input_t, 0 for none. */
    azos_u8 in_nan_seen;                         /**< The first one found since the last FCC reset (maintenance). */
    azos_u8 in_nan_count;                        /**< Frames in a row with a control-law input not finite (saturating). */
    azos_u8 voted_out;                           /**< Lanes voted out by two lanes. */
    azos_u8 engaged_mask;                        /**< Lanes reporting engaged. */
    azos_bool engaged;                           /**< This lane's outputs engaged. */
    azos_bool own_fault;                         /**< This lane latched a self-detected fault. */
    azos_bool wrap_fault;                        /**< Output wrap-around fault. */
    azos_u8 wrap_count[HAL_ACTS];                /**< Wrap-around persistence. */
    azos_u16 agree_count;                        /**< Frames agreeing with the vote (re-engage). */
    azos_f32 last_cmd[HAL_ACTS];                 /**< Command sent last frame. */
    azos_u32 reset_seen;                         /**< Last FCC reset count handled. */
    msg_eng_to_fcs_t eng;                        /**< Latest engine data. */
    fcs_fms_t fms;                               /**< Flight management. */
    msg_health_to_fcs_t health;                  /**< Latest health commands. */
    fcs_cue_state_t cue;                         /**< Tactile cues of the active inceptors. */
    fcs_act_p0_t act;                            /**< Actuator management (fcs_act.c). */
    fcs_pwr_t pwr;                               /**< Lane power supply management (fcs_power.c). */
    fcs_vis_t vis;                               /**< The vision computer's reports and the sensed obstacles kept (fcs_vis.c). */
} fcs_p0_t;

/** Exceedance monitors of an engine (fcs_engine_t::exc_n). */
enum { EXC_TOT = 0, EXC_TQ, EXC_N1, EXC_COUNT };

/** Per-engine control data of P1. */
typedef struct {
    fcs_eng_state_t state;   /**< Control state. */
    azos_f32 wf;             /**< Fuel demand, 0..1. */
    azos_f32 gov_int;        /**< Governor integrator. */
    azos_f32 nr_ref;         /**< Governor rotor speed reference (ramps up at rotor run-up), %. */
    azos_bool gov_on;        /**< Rotor speed governor running (FLY or OEI) in the last frame. */
    azos_u16 timer;          /**< Frames in the current state. */
    azos_u16 start_timer;    /**< Frames since the start began (CRANK, LIGHTOFF, ACCEL). */
    azos_u16 fail_count;     /**< Failure detection persistence. */
    azos_f32 n1_ref;         /**< N1 at the start of the hung-start window. */
    azos_bool lit;           /**< Light-off detected. */
    azos_u8 abort_reason;    /**< fcs_abort_t of the last start. */
    azos_u8 relights;        /**< Automatic relight attempts. */
    azos_bool failed_latched; /**< Failure detected and not yet cleared. */
    azos_u16 exc_n[EXC_COUNT]; /**< Exceedance persistence: TOT, torque, N1 (monitor frames). */
} fcs_engine_t;

/** Persistence counters of the engine control unit monitoring (monitor frames). */
enum { EUP_REV = 0, EUP_SILENT, EUP_CHANNEL, EUP_NO_LANE, EUP_UNTESTED, EUP_COUNT };

/** An engine as its engine control unit reports it, and what the lanes publish (HLR-FCS-401). */
typedef struct {
    azos_bool ok[HAL_ECU_CHANNELS];      /**< A valid status of each channel was read this frame. */
    azos_bool healthy[HAL_ECU_CHANNELS]; /**< Each channel reports itself healthy. */
    azos_bool unit;         /**< The engine state published is the unit's: a channel in control is heard. */
    azos_u16 age;           /**< Frames since a channel in control was heard (saturating). */
    azos_u8 state;          /**< Engine state published (fcs_eng_state_t). */
    azos_u8 abort_reason;   /**< Abort reason published. */
    azos_u8 relights;       /**< Relight attempts published. */
    azos_bool failed;       /**< Failure latched, published. */
    azos_f32 wf;            /**< Fuel demand published. */
    azos_bool autonomous;   /**< The channel in control hears no lane. */
    azos_bool rev;          /**< A channel reports the transfer valve on the reversion governor. */
    azos_bool rev_test;     /**< A channel reports its reversion test running. */
    azos_bool rev_pass;     /**< A channel reports the reversion test passed since power-up. */
    azos_bool rev_fail;     /**< A channel reports the reversion test failed. */
    azos_u16 test_n;        /**< Monitor frames the test has been reported running (saturating). */
    azos_u16 n[EUP_COUNT];  /**< Persistence counters. */
} fcs_ecu_view_t;

/** Partition P1 (engine control) data. */
typedef struct {
    fcs_engine_t e[HAL_ENGINES];  /**< Engines: the lane's own model of the engine control. */
    fcs_ecu_view_t ecu[HAL_ENGINES]; /**< The engine control units, and the engine state published. */
    msg_fcs_to_eng_t in;          /**< Latest input from P0. */
    azos_bool in_ok;              /**< Input fresh. */
    msg_health_to_eng_t health;   /**< Latest interlocks from P2. */
    azos_bool was_flying;         /**< Engines governed in flight before. */
    azos_f32 nr_prev;             /**< Rotor speed in the last frame, %. */
    azos_f32 nr_dot;              /**< Filtered rotor speed rate, %/s. */
    azos_bool nr_init;            /**< nr_prev holds a sample. */
    msg_eng_status_t status;      /**< Monitoring result. */
    fcs_dt_t dt;                  /**< Drive-train, engine-oil and fuel monitoring. */
} fcs_p1_t;

/* Largest number of faults tracked at once: FCS_FAULTS_MAX (fcs_core_params.h). */

/** Tracked fault. */
typedef struct {
    fcs_fault_code_t code; /**< fcs_fault_t (16 bits: codes above 255 exist). */
    azos_u8 detail;    /**< Fault detail. */
    azos_bool active;  /**< Condition present. */
    azos_bool logged;  /**< Written to the fault log. */
    azos_bool cleared; /**< Its clear written to the AZOS fault log since it was (fcs_fault_log.h). */
    azos_u16 occurrences; /**< Detections since P2 started, each re-detection after a clear counted (saturates). */
    azos_u32 last_frame;  /**< P2 frame count (uptime_frames) at its last detection. */
    /* Site of the detection queued for the NVM fault log (the record fcs_log_write_pending writes). */
    azos_u16 source;      /**< Fault source: lane, partition and process (azos_fault_source). */
    azos_u16 file;        /**< File ID (azos_files.h). */
    azos_u16 func_crc;    /**< CRC-16 of the function name (azos_fault_name_crc). */
    azos_u16 line;        /**< Line. */
} fcs_fault_entry_t;

/** Partition P2 (health) data. */
typedef struct {
    msg_fcs_status_t fcs;              /**< Latest FCS status. */
    azos_bool fcs_ok;                  /**< FCS status fresh. */
    azos_u32 status_seq;               /**< Counter of the last status whose buttons were handled. */
    msg_eng_status_t eng;              /**< Latest engine status. */
    azos_bool eng_ok;                  /**< Engine status fresh. */
    /* PBIT */
    fcs_bit_status_t pbit;             /**< Power-up BIT status. */
    azos_u8 pbit_step;                 /**< Current step. */
    azos_u16 pbit_timer;               /**< Frames in the step. */
    fcs_fault_code_t pbit_fault;       /**< First failing check (fcs_fault_t). */
    /* IBIT */
    fcs_bit_status_t ibit;             /**< Initiated BIT status. */
    azos_u8 ibit_step;                 /**< Current step. */
    azos_u16 ibit_timer;               /**< Frames in the step. */
    azos_u8 ibit_progress;             /**< Progress, %. */
    azos_f32 ibit_cmd[HAL_ACTS];       /**< Servo commands of the stroke test. */
    azos_bool ibit_drive;              /**< IBIT drives the servos. */
    azos_bool ibit_disengage;          /**< IBIT engage-relay test. */
    azos_u8 ibit_solo;                 /**< IBIT channel test: lane whose MCE channels drive alone. */
    /* Maintenance */
    azos_bool maint;                   /**< Maintenance mode active. */
    azos_bool rig_active;              /**< Rigging active. */
    azos_u8 rig_act;                   /**< Actuator rigged, or 0xFF. */
    azos_f32 rig_pos;                  /**< Rigging command. */
    azos_u32 reset_count;              /**< Accepted FCC resets. */
    /* Faults */
    azos_t *os;                        /**< The lane's AZOS instance, for the fault records (fcs_fault_log.h). */
    fcs_fault_entry_t faults[FCS_FAULTS_MAX]; /**< Tracked faults. */
    azos_u8 n_faults;                  /**< Entries used. */
    azos_u16 persist[FCS_CBIT_PERSIST_MAX]; /**< Persistence counters of CBIT monitors. */
    azos_u32 os_log_seen;              /**< AZOS log entries already processed. */
    azos_u8 cas[FCS_CAS_MAX];          /**< Active crew alerts. */
    azos_u8 n_cas;                     /**< Number of active alerts. */
    azos_bool cas_on[CAS_COUNT];       /**< Alert condition in the last frame. */
    azos_bool cas_unack[CAS_COUNT];    /**< Warning or caution not yet acknowledged. */
    azos_u8 cas_hold[CAS_COUNT];       /**< Runs an alert is still listed after its condition cleared (CAS_OFF_DELAY). */
    azos_bool ack_warn;                /**< MASTER WARNING pressed since the last frame. */
    azos_bool ack_caut;                /**< MASTER CAUTION pressed since the last frame. */
    hal_annunc_t annunc;               /**< Annunciator outputs. */
    fcs_health_t health;               /**< Lane health. */
    /* Fault log in NVM */
    azos_u32 log_seq;                  /**< Next record sequence number. */
    azos_u16 log_count;                /**< Records held. */
    azos_u16 log_head;                 /**< Next record slot. */
    azos_u8 pending[FCS_LOG_PENDING_MAX]; /**< Fault-table entries waiting to be written. */
    azos_u8 n_pending;                 /**< Entries waiting. */
    azos_u32 uptime_frames;            /**< Minor frames since start (for time stamps). */
    azos_u16 power_cycles;             /**< Power-ups recorded in NVM. */
    /* Power and electrical system */
    fcs_elec_t elec;                   /**< Electrical power system monitoring (fcs_elec.c). */
    azos_u16 pwr_int_seen;             /**< Supply interrupts of this lane already recorded. */
    azos_u8 pwr_rejoin_seen[HAL_LANES]; /**< Rejoins of each lane already recorded. */
    /* Background checks */
    azos_u32 scrub[FCS_SCRUB_WORDS];   /**< Background RAM test region. */
    azos_u8 slack_phase;               /**< Next background check. */
} fcs_p2_t;

/** Partition P3 (I/O) data. */
typedef struct {
    fcs_bus_msg_t bus;      /**< Telemetry frame. */
    azos_u32 seq;           /**< Frames sent. */
} fcs_p3_t;

/** One lane. */
typedef struct {
    azos_u8 lane;                                 /**< Lane identity, 0..2. */
    const hal_t *hal;                             /**< Platform. */
    azos_t *os;                                   /**< Operating system instance. */
    azos_bool simplex;                            /**< Single-lane bench mode (no CCDL partners). */
    azos_partition_cfg_t parts[PART_COUNT];       /**< Partition table. */
    azos_process_cfg_t procs[PROC_COUNT];         /**< Schedule table. */
    azos_slack_cfg_t slack[FCS_SLACK_MAX];        /**< Slack processes. */
    azos_port_cfg_t ports[PORT_COUNT];            /**< Port table. */
    azos_region_cfg_t regions[PART_COUNT];        /**< Memory regions: partition data. */
    azos_config_t cfg;                            /**< AZOS configuration. */
    fcs_p0_t p0;                                  /**< Partition P0. */
    fcs_p1_t p1;                                  /**< Partition P1. */
    fcs_p2_t p2;                                  /**< Partition P2. */
    fcs_p3_t p3;                                  /**< Partition P3. */
} fcs_lane_t;

azos_status_t fcs_lane_init(fcs_lane_t *l, azos_t *os, const azos_port_t *port, const hal_t *hal,
                            azos_bool simplex);
const fcs_claw_ops_t *fcs_claw_for_lane(azos_u8 lane);

#endif /* FCS_LANE_H */
