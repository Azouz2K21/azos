/**
 * @file ecu.h
 * @brief Engine control unit (ECU): one channel of the dual-channel full-authority engine control
 *        of one engine. Two units (ENG 1, ENG 2), two channels each (A, B), the same software in
 *        the four, the engine and the channel read from pin-programming discretes.
 *
 * Written apart from the lane software on purpose: it shares no source file with apps/fcs, the AZOS
 * kernel, the HAL, the backup control unit or the lane monitors (only the fixed-width type names of
 * azos_types.h and its own generated parameter and fault headers), and runs as one cyclic function
 * of ECU_FRAME_US without an operating system.
 *
 * Each frame it reads its own engine sensors, collective lever sensor, engine switch contacts and
 * weight-on-wheels contact, the supervision of the three lanes from their engine buses, the frame
 * of its partner channel and the frame of the other engine's unit. It decides whether it governs
 * under the lanes' supervision or alone, runs the engine control (start, idle, rotor speed
 * governing on N2, limits, OEI logic, relight, overspeed protection, shutdown), checks its own
 * health, and drives its coil of the fuel metering valve torque motor and the engine discretes
 * while the unit's selection logic has it in control. In standby it tracks the channel in control.
 *
 * | Item | Where |
 * | --- | --- |
 * | Design | docs/design/engine-control-units.md |
 * | Interfaces | docs/icd/engine-bus.md, ecu_link.h |
 * | Requirements | HLR-ECU-001 to HLR-ECU-023 (docs/do178c/SRS-HLR.md) |
 * | Parameters, fault codes | params/ecu.ini, faults/ecu.ini |
 *
 * Number formats: engineering units in azos_f32 (%, deg C, fraction of the fuel demand range); a
 * time is a number of frames. Every constant is in params/ecu.ini.
 */
#ifndef ECU_H
#define ECU_H

#include "azos/azos_types.h"
#include "ecu_faults.h"
#include "ecu_params.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Software part number and version of the engine control unit. */
#define ECU_VERSION "AZOS-ECU 1.0.0"

/** Engine states, in the order of the engine bus (docs/icd/engine-bus.md section 1.2). */
typedef enum {
    ECU_ENG_OFF = 0, /**< Fuel off, engine stopped. */
    ECU_ENG_CRANK,   /**< Starter turns the engine; no fuel yet. */
    ECU_ENG_LIGHTOFF, /**< Starter, ignition and start fuel; waiting for combustion. */
    ECU_ENG_ACCEL,   /**< Lit; accelerating to ground idle. */
    ECU_ENG_IDLE,    /**< Ground idle, N1 governed. */
    ECU_ENG_FLY,     /**< N2 governed, sharing the load. */
    ECU_ENG_OEI,     /**< Flying with the other engine out: OEI limits. */
    ECU_ENG_RELIGHT, /**< Automatic relight after a flame-out in flight. */
    ECU_ENG_SHUTDOWN, /**< Fuel off, running down. */
    ECU_ENG_MOTOR,   /**< Dry motoring after an aborted start. */
    ECU_ENG_ABORT,   /**< Start aborted; waits for the switch at OFF. */
    ECU_ENG_FAILED,  /**< Failure latched; waits for the switch at OFF. */
    ECU_ENG_STATES
} ecu_eng_state_t;

/** Reason of the last start abort. */
typedef enum {
    ECU_ABORT_NONE = 0, ECU_ABORT_SWITCH, ECU_ABORT_CRANK, ECU_ABORT_NO_LIGHT, ECU_ABORT_HOT,
    ECU_ABORT_HUNG, ECU_ABORT_TIMEOUT
} ecu_abort_t;

/** Engine switch positions (as the lanes' HAL_ENG_SW_*). */
enum { ECU_SW_OFF = 0, ECU_SW_IDLE, ECU_SW_FLY };

/** Sensors of a channel. */
enum { ECU_S_N1 = 0, ECU_S_N2, ECU_S_TOT, ECU_S_TQ, ECU_S_LEVER, ECU_SENS };

/** States of the channel's software. */
typedef enum {
    ECU_ST_PBIT = 0, /**< Power-up self-test: drives nothing. */
    ECU_ST_RUN,      /**< Self-test passed. */
    ECU_ST_FAILED    /**< Self-test failed: drives nothing until a power cycle. */
} ecu_state_t;

/** Governing modes. */
enum { ECU_MODE_SUPERVISED = 0, ECU_MODE_AUTONOMOUS };

/** OEI training selections (supervision selection word, bits 0-1). */
enum { ECU_TRAIN_NONE = 0, ECU_TRAIN_ENG1, ECU_TRAIN_ENG2, ECU_TRAIN_BAD };

/** Status messages to the lanes. */
enum { ECU_STS1 = 0, ECU_STS2, ECU_STS_MSGS };

/** Why a lane's last new supervision frame was refused. */
enum { ECU_REFUSED_NONE = 0, ECU_REFUSED_E2E, ECU_REFUSED_RANGE };

/** Severities of the fault records (the scale of the catalogues; the X-macro writes AZOS_SEV_x). */
typedef enum {
    ECU_AZOS_SEV_INFO = 0, ECU_AZOS_SEV_ADVISORY, ECU_AZOS_SEV_CAUTION, ECU_AZOS_SEV_WARNING, ECU_AZOS_SEV_FATAL
} ecu_severity_t;

/** Source files of the unit, for the fault records. */
enum { ECU_FILE_ECU = 1, ECU_FILE_CTL, ECU_FILE_LINK, ECU_FILE_REV };

/** One fault record: the eight fields of every AZOS fault record. */
typedef struct {
    azos_u32 time_ms;         /**< Time since the channel started, ms. */
    azos_u16 code;            /**< ECU_FLT_*. */
    azos_u8 severity;         /**< ecu_severity_t, from the catalogue. */
    azos_u8 source;           /**< Engine state when it was detected. */
    azos_u16 file;            /**< ECU_FILE_*. */
    azos_u16 line;            /**< Line of the detection. */
    const azos_char *func;    /**< Function of the detection. */
    azos_u32 detail;          /**< Detail, as the catalogue entry says. */
} ecu_fault_rec_t;

/**
 * Device registers of a channel: what its hardware gives it and takes from it. The simulator's
 * model of the units (sim/ecu_host.c) plays the hardware.
 */
typedef struct {
    /* Inputs. */
    azos_f32 sens[ECU_SENS];    /**< Readings: N1 %, N2 %, TOT deg C, torque %, lever 0..1. */
    azos_u8 sens_rx[ECU_SENS];  /**< Conversions done by each converter (wraps). */
    azos_u8 sens_wire;          /**< Bit s: the converter of sensor s reports a wire break. */
    azos_u8 din;                /**< Discrete inputs, ECU_DIN_*. */
    azos_f32 fmv;               /**< Metering valve position: the fuel demand metered, 0..1. */
    azos_f32 coil_fb;           /**< Current read back from the channel's own coil, 0..1 of the demand range. */
    azos_u32 sup_id[ECU_LANES];            /**< Identifier of the latest frame of each lane's engine bus. */
    azos_u8 sup_dlc[ECU_LANES];            /**< Its data length. */
    azos_u8 sup[ECU_LANES][ECU_CAN_BYTES]; /**< Its payload. */
    azos_u8 sup_count[ECU_LANES];          /**< Frames received from each bus (wraps). */
    azos_u8 xch[ECU_XCH_BYTES];  /**< Latest frame of the partner channel. */
    azos_u8 xch_count;           /**< Frames received from it (wraps). */
    azos_u8 xeng[ECU_XENG_BYTES]; /**< Latest frame of the other engine's unit. */
    azos_u8 xeng_count;          /**< Frames received from it (wraps). */
    /* Outputs. */
    azos_f32 coil;              /**< Demand to the channel's own coil, 0..1 (current only with ECU_DOUT_DRIVE). */
    azos_u8 dout;               /**< Discrete outputs, ECU_DOUT_*. */
    azos_u8 wdg;                /**< Watchdog: toggled once per frame. */
    azos_u8 sts[ECU_STS_MSGS][ECU_LANES][ECU_CAN_BYTES]; /**< Status payloads for each lane's bus. */
    azos_u8 sts_count[ECU_STS_MSGS]; /**< Status payloads written (wraps): the controllers send each new one. */
    azos_u8 xch_tx[ECU_XCH_BYTES];   /**< Frame to the partner channel. */
    azos_u8 xch_tx_count;            /**< Frames written (wraps). */
    azos_u8 xeng_tx[ECU_XENG_BYTES]; /**< Frame to the other engine's unit. */
    azos_u8 xeng_tx_count;           /**< Frames written (wraps). */
} ecu_io_t;

/** One sensor as the channel checks it. */
typedef struct {
    azos_u8 rx;        /**< Conversion count of the last frame. */
    azos_u16 stale;    /**< Frames without a new conversion (saturating). */
    azos_u16 good;     /**< Good readings in a row (saturating). */
    azos_bool ok;      /**< Usable. */
    azos_f32 v;        /**< Last usable reading. */
} ecu_sens_t;

/** One lane's supervision as received. */
typedef struct {
    azos_u8 seen;      /**< Frame count of the last frame looked at. */
    azos_u8 last_ctr;  /**< Alive counter of the last accepted frame. */
    azos_bool synced;  /**< A frame has been accepted since the start. */
    azos_u16 age;      /**< Frames since the last accepted frame (saturating). */
    azos_u8 flags;     /**< Flags of the last accepted frame (ECU_SUP_F_*). */
    azos_f32 coll;     /**< Collective output, 0..1. */
    azos_f32 nr_ref;   /**< NR reference, %. */
    azos_u8 train;     /**< OEI training selection. */
    azos_u8 refused;   /**< Its last new frame was refused: 0 no, ECU_REFUSED_E2E, ECU_REFUSED_RANGE. */
} ecu_lane_t;

/** A frame of the partner channel, decoded (docs/icd/engine-bus.md section 2). */
typedef struct {
    azos_u8 seq;       /**< Sequence number. */
    azos_u8 flags;     /**< ECU_XCH_F_*. */
    azos_u8 state;     /**< Engine state. */
    azos_u8 abort_reason; /**< Abort reason of the last start. */
    azos_u8 relights;  /**< Automatic relights (0..15). */
    azos_f32 wf;       /**< Fuel demand. */
    azos_f32 gov_int;  /**< Governor integrator. */
    azos_f32 nr_ref;   /**< N2 reference, %. */
    azos_f32 sens[ECU_SENS]; /**< Its own readings. */
    azos_bool sens_ok[ECU_SENS]; /**< Whether each is usable. */
    azos_u8 start_s;   /**< Start timer, s. */
    azos_u8 rev;       /**< Reversion byte: ECU_XCH_REV_* and the skipped starts. */
} ecu_xch_t;

/** A frame of the other engine's unit, decoded (docs/icd/engine-bus.md section 3). */
typedef struct {
    azos_u8 seq;       /**< Sequence number. */
    azos_u8 flags;     /**< ECU_XENG_F_*. */
    azos_u8 state;     /**< Engine state. */
    azos_f32 n1;       /**< N1, %. */
    azos_f32 tq;       /**< Torque, %. */
    azos_f32 n2;       /**< N2, %. */
    azos_u8 eng;       /**< Engine number of the sender. */
} ecu_xeng_t;

/** Phases of the pre-flight test of the reversion. */
typedef enum {
    ECU_REV_WAIT = 0, /**< Not running. */
    ECU_REV_OPEN,     /**< The coil current is removed: the fuel metering unit must revert. */
    ECU_REV_CLOSE     /**< Driving again: the transfer valve must come back. */
} ecu_rev_phase_t;

/** Why a reversion test stopped (detail of ECU_FLT_REV_TEST and ECU_FLT_REV_ABORT). */
typedef enum {
    ECU_REV_WHY_NONE = 0,
    ECU_REV_WHY_SWITCH,  /**< Abort: the engine switch left IDLE, or the engine left ground idle. */
    ECU_REV_WHY_FAULT,   /**< Abort: a fault of the unit (channel, partner, cross-channel link, N1 or lever sensor). */
    ECU_REV_WHY_WOW,     /**< Abort: the weight came off the wheels. */
    ECU_REV_WHY_LEVER,   /**< Abort: the collective lever was raised. */
    ECU_REV_WHY_N1,      /**< Failed: N1 fell below ECU_REV_N1_FLOOR. */
    ECU_REV_WHY_NO_REV,  /**< Failed: the transfer valve (the lamp line) did not report the reversion. */
    ECU_REV_WHY_NO_BACK  /**< Failed: the transfer valve did not come back when driven again. */
} ecu_rev_why_t;

/** Pre-flight test of the reversion (HLR-ECU-017). */
typedef struct {
    azos_u8 phase;        /**< ecu_rev_phase_t. */
    azos_u16 timer;       /**< Frames in the phase (saturating). */
    azos_bool passed;     /**< A test has passed since power-up. */
    azos_bool failed;     /**< The last test failed (until a test passes or a power cycle). */
    azos_bool due;        /**< The test of this start has not been done. */
    azos_bool noted;      /**< This start was already counted as taken to FLY without a test. */
    azos_u8 skipped;      /**< Starts in a row taken to FLY without a passed test (at most ECU_REV_SKIP_MAX). */
    azos_u8 prev_state;   /**< Engine state of the last frame. */
    azos_f32 n1_start;    /**< N1 when the coil current was removed, %. */
    azos_f32 n1_min;      /**< Lowest N1 since then, %. */
    azos_f32 dip;         /**< N1 dip of the last test that passed, %. */
} ecu_rev_t;

/** Engine control data of the channel. */
typedef struct {
    azos_u8 state;           /**< ecu_eng_state_t. */
    azos_f32 wf;             /**< Fuel demand, 0..1. */
    azos_f32 gov_int;        /**< Governor integrator. */
    azos_f32 nr_ref;         /**< N2 reference (ramps at run-up), %. */
    azos_bool gov_on;        /**< N2 governor running (FLY or OEI) in the last frame. */
    azos_u16 timer;          /**< Frames in the present state (saturating). */
    azos_u16 start_timer;    /**< Frames since the start began (saturating). */
    azos_u16 fail_count;     /**< Failure detection persistence. */
    azos_f32 n1_ref;         /**< N1 at the start of the hung-start window. */
    azos_bool lit;           /**< Light-off seen. */
    azos_u8 abort_reason;    /**< ecu_abort_t of the last start. */
    azos_u8 relights;        /**< Automatic relight attempts. */
    azos_bool failed_latched; /**< Failure detected and not yet cleared. */
    azos_bool osp_trip;      /**< Overspeed trip latched. */
    azos_u16 osp_count;      /**< Overspeed persistence. */
    azos_u16 droop_count;    /**< OEI by droop: persistence. */
    azos_bool limiting;      /**< A topping loop reduced the fuel in the last frame. */
    azos_f32 n2_prev;        /**< N2 of the last frame. */
    azos_f32 n2_dot;         /**< Filtered N2 rate, %/s. */
    azos_bool n2_init;       /**< n2_prev holds a sample. */
    azos_f32 tq_f1;          /**< Torque reading after the first filter stage, %. */
    azos_f32 tq_f2;          /**< Torque reading after the second filter stage, %. */
    azos_f32 tq_dot;         /**< Torque rate, from the two stages, %/s. */
    azos_bool tq_init;       /**< The filter stages hold a reading. */
    azos_bool starter;       /**< Starter command. */
    azos_bool ign;           /**< Igniters command. */
    azos_bool valve;         /**< Shut-off valve open command. */
} ecu_eng_t;

/** The channel's data. */
typedef struct {
    ecu_io_t *io;                 /**< Device registers. */
    azos_u32 frame;               /**< Frames since start. */
    azos_u8 state;                /**< ecu_state_t. */
    azos_u8 eng;                  /**< Engine of this unit (0 ENG 1, 1 ENG 2), pin-programmed. */
    azos_u8 chan;                 /**< Channel (0 A, 1 B), pin-programmed. */
    azos_bool kat_fail;           /**< The known-answer test failed (latched). */
    /* Inputs. */
    ecu_sens_t sens[ECU_SENS];    /**< Own sensors. */
    azos_f32 val[ECU_SENS];       /**< Values used this frame: own, or the partner's. */
    azos_bool use[ECU_SENS];      /**< A value is usable this frame. */
    azos_u8 sw;                   /**< Engine switch, debounced (ECU_SW_*). */
    azos_u8 sw_valid;             /**< Last valid code of the contacts. */
    azos_u8 sw_cand;              /**< Candidate position. */
    azos_u16 sw_count;            /**< Frames the candidate has been read. */
    azos_u16 sw_both;             /**< Frames both contacts have been closed (saturating). */
    azos_bool wow;                /**< Own weight on wheels, debounced. */
    azos_u16 wow_count;           /**< Frames the contact has read other than wow. */
    azos_bool in_started;         /**< The switch and WOW have been read once. */
    ecu_lane_t lane[ECU_LANES];   /**< The lanes' supervision. */
    azos_u8 heard;                /**< Bit l: lane l fresh. */
    azos_u8 mode;                 /**< ECU_MODE_*. */
    azos_u16 lost_count;          /**< Frames without a fresh lane (saturating). */
    azos_u16 back_count;          /**< Frames with a fresh lane while AUTONOMOUS (saturating). */
    azos_f32 coll;                /**< Collective used for the anticipation, 0..1. */
    azos_f32 nr_ref;              /**< NR reference used, %. */
    azos_bool ground;             /**< Ground used. */
    azos_bool idle_req;           /**< Idle request used. */
    azos_bool inhibit;            /**< Start inhibit used. */
    azos_u8 train;                /**< OEI training used (ECU_TRAIN_*). */
    ecu_xch_t px;                 /**< Last frame of the partner. */
    azos_u8 xch_seen;             /**< Frame count of the partner's last frame looked at. */
    azos_u16 xch_age;             /**< Frames since the partner's last good frame (saturating). */
    azos_bool xch_ok;             /**< The partner's frame is fresh. */
    ecu_xeng_t ox;                /**< Last frame of the other engine's unit. */
    azos_u8 xeng_seen;            /**< Frame count of its last frame looked at. */
    azos_u16 xeng_age;            /**< Frames since its last good frame (saturating). */
    azos_bool xeng_ok;            /**< The other unit's frame is fresh. */
    /* Control. */
    ecu_eng_t e;                  /**< Engine control. */
    azos_bool selected;           /**< The selection logic has this channel in control. */
    azos_bool selected_prev;      /**< selected of the last frame. */
    azos_bool healthy;            /**< Able to control (HEALTHY discrete). */
    azos_bool driving;            /**< In control this frame: drives the engine discretes, and the coil except while the reversion test has removed its current. */
    ecu_rev_t rev;                /**< Pre-flight test of the reversion. */
    azos_u16 drive_count;         /**< Frames the coil current has disagreed with the demand. */
    azos_bool drive_fail;         /**< Coil drive fault (latched until a power cycle). */
    azos_bool partner_ok;         /**< The partner channel's HEALTHY discrete. */
    azos_u16 partner_count;       /**< Frames the partner has not been healthy (saturating). */
    azos_bool stby_seen;          /**< The channel has been in RUN out of control (a later control is a change-over). */
    /* Outputs. */
    azos_u8 seq;                  /**< Sequence number of the link frames. */
    azos_u8 sts_ctr[ECU_STS_MSGS][ECU_LANES]; /**< Alive counters of the status messages. */
    azos_u16 faults;              /**< Fault word of status 2 (ECU_FW_*). */
    /* Fault records. */
    azos_u32 active;              /**< Bit c: fault code c detected in its last report. */
    ecu_fault_rec_t log[ECU_LOG_N]; /**< Fault records, a ring. */
    azos_u16 log_head;            /**< Next record. */
    azos_u16 log_count;           /**< Records written since start (saturating). */
} ecu_t;

void ecu_init(ecu_t *u, ecu_io_t *io);
void ecu_step(ecu_t *u);
void ecu_control(ecu_t *u);
void ecu_track(ecu_t *u);
void ecu_rev_test(ecu_t *u);
azos_bool ecu_delivering(azos_u8 state);
azos_bool ecu_fault_active(const ecu_t *u, azos_u16 code);
void ecu_fault(ecu_t *u, azos_u16 code, azos_bool active, azos_u16 file, const azos_char *func,
               azos_u16 line, azos_u32 detail);
azos_u8 ecu_fault_severity(azos_u16 code);
const azos_char *ecu_fault_text(azos_u16 code);
azos_f32 ecu_clamp(azos_f32 v, azos_f32 lo, azos_f32 hi);
azos_f32 ecu_median3(azos_f32 a, azos_f32 b, azos_f32 c);

/** A fault of the channel is detected (active true) or not (false) here. */
#define ECU_FAULT(u, code, active, detail) \
    ecu_fault((u), (azos_u16)(code), (active), (azos_u16)ECU_FILE_ID, __func__, (azos_u16)__LINE__, (azos_u32)(detail))

#ifdef __cplusplus
}
#endif

#endif /* ECU_H */
