/**
 * @file bcu.h
 * @brief Backup control unit (BCU): a small flight control computer of its own that can fly the
 *        helicopter when no primary lane can, or when the pilot selects it.
 *
 * The unit is dissimilar from the triplex primary system on purpose: it shares no source file
 * with apps/fcs, the AZOS kernel or the HAL (only the fixed-width type names of azos_types.h and
 * its own generated parameter and fault headers), it runs as one cyclic function of 5 ms without
 * an operating system, it has its own rate gyros and inceptor position sensors, it computes in
 * integers only, and it reaches the actuators over its own link to the motor control electronics
 * (MCE), which decide whether to follow it. It has one law and no modes: stick to servo with rate
 * damping and fixed gains, around the trim it found while standing by.
 *
 * | Item | Where |
 * | --- | --- |
 * | Design, engagement transient, how it flies | docs/design/backup-fcs.md |
 * | Requirements | HLR-BCU-001 to HLR-BCU-018 (docs/do178c/SRS-HLR.md) |
 * | Backup link frames | bcu_link.h, docs/icd/avionics-buses.md section 11 |
 * | Parameters, fault codes | params/bcu.ini, faults/bcu.ini |
 * | Debounce, confirmation, latches of every input and monitor | docs/design/robustness.md |
 *
 * Number formats: an axis or servo value is Q15 (BCU_Q15_ONE is 1.0; the collective is 0 to 1,
 * the others -1 to 1). A gain is stored times BCU_GAIN_ONE (256). Every division is by a positive
 * constant; no value is shifted right, so the result does not depend on how a compiler shifts a
 * negative number.
 */
#ifndef BCU_H
#define BCU_H

#include "azos/azos_types.h"
#include "bcu_faults.h"
#include "bcu_params.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Software part number and version of the backup control unit. */
#define BCU_VERSION "AZOS-BCU 1.2.0"

/** Control axes. */
enum { BCU_AX_COLL = 0, BCU_AX_LON, BCU_AX_LAT, BCU_AX_PED, BCU_AXES };
/** Actuators, in the order of the command frame. */
enum { BCU_ACT_FWD = 0, BCU_ACT_LEFT, BCU_ACT_RIGHT, BCU_ACT_TAIL, BCU_ACTS };
/** Rate gyro axes (body roll, pitch and yaw rates). */
enum { BCU_GYRO_P = 0, BCU_GYRO_Q, BCU_GYRO_R, BCU_GYROS };

/** States of the unit. */
typedef enum {
    BCU_ST_STANDBY = 0, /**< Following the trim, sending commands the MCE do not use. */
    BCU_ST_ENGAGED      /**< Commanding the servos; latched until the reset on the ground. */
} bcu_state_t;

/** Severities of the fault records (the scale of the catalogues, docs/design/fault-catalogue.md).
    The names let the catalogue's X-macro, which writes AZOS_SEV_x, be used without a kernel header. */
typedef enum {
    BCU_AZOS_SEV_INFO = 0, BCU_AZOS_SEV_ADVISORY, BCU_AZOS_SEV_CAUTION, BCU_AZOS_SEV_WARNING, BCU_AZOS_SEV_FATAL
} bcu_severity_t;

/** Source files of the unit, for the fault records. */
enum { BCU_FILE_BCU = 1, BCU_FILE_LINK };

/** One fault record: the eight fields of every AZOS fault record. */
typedef struct {
    azos_u32 time_ms;         /**< Time since the unit started, ms. */
    azos_u16 code;            /**< BCU_FLT_*. */
    azos_u8 severity;         /**< bcu_severity_t, from the catalogue. */
    azos_u8 source;           /**< State of the unit when it was detected (bcu_state_t). */
    azos_u16 file;            /**< BCU_FILE_*. */
    azos_u16 line;            /**< Line of the detection. */
    const azos_char *func;    /**< Function of the detection. */
    azos_u32 detail;          /**< Detail, as the catalogue entry says. */
} bcu_fault_rec_t;

/**
 * Device registers of the unit: what its hardware gives it and takes from it. The simulator's
 * model of the unit's computer (sim/bcu_host.c) plays the hardware.
 */
typedef struct {
    /* Inputs. */
    azos_s16 gyro[BCU_GYROS];   /**< Rate gyro counts, BCU_GYRO_LSB_PER_DPS per deg/s. */
    azos_u8 gyro_seq;           /**< Sample counter of the gyro unit: changes with every sample. */
    azos_u8 gyro_status;        /**< Status word of the gyro unit, 0 when healthy. */
    azos_s16 incept[BCU_AXES];  /**< Inceptor counts, BCU_INCEPT_FS at full travel (collective 0 .. FS). */
    azos_u8 incept_seq;         /**< Conversion counter of the inceptor converter. */
    azos_u8 din;                /**< Discrete inputs, BCU_DIN_*. */
    azos_u8 rx[BCU_ACTS][BCU_MCE_CH][BCU_STS_BYTES]; /**< Latest status frame of each MCE channel. */
    azos_u8 rx_count[BCU_ACTS][BCU_MCE_CH];          /**< Frames received from it (wraps). */
    azos_u16 osc;               /**< Count of the watchdog's independent oscillator (wraps), BCU_OSC_PER_FRAME per frame. */
    azos_u8 restarts;           /**< Restarts made by the watchdog since power-up (kept by the watchdog, saturating). */
    /* Outputs. */
    azos_u8 tx[BCU_CMD_BYTES];  /**< Command frame of this frame, broadcast to every MCE channel. */
    azos_u8 tx_count;           /**< Command frames written (wraps): the hardware sends on a change. */
    azos_u8 dout;               /**< Discrete outputs, BCU_DOUT_*. */
    azos_u8 wdg;                /**< Watchdog: toggled once per frame. */
    azos_u8 wdg_budget;         /**< Restarts the watchdog may make in all since power-up (BCU_RESTARTS_*), written every frame. */
} bcu_io_t;

/** What the unit knows of one MCE channel from the backup link. */
typedef struct {
    azos_u8 seen;       /**< rx_count when its last frame was taken. */
    azos_u8 age;        /**< Frames since its last valid status frame (saturating). */
    azos_u8 flags;      /**< BCU_STS_F_* of that frame. */
    azos_s16 pos;       /**< Ram position of that frame, Q15. */
    azos_u8 echo;       /**< Sequence number of the unit's command frames that frame echoed. */
    azos_u8 echo_age;   /**< Frames since the echoed sequence number last moved (saturating). */
} bcu_chan_t;

/** Held samples of a sensor counted per window (more than BCU_SPIKE_MAX in BCU_SPIKE_WINDOW frames are reported). */
typedef struct {
    azos_u16 n;      /**< Samples held in this window. */
    azos_u16 win;    /**< Frames of this window. */
    azos_u16 last;   /**< Samples held in the window before (reported). */
    azos_bool hold;  /**< The window before had more than BCU_SPIKE_MAX. */
} bcu_spike_t;

/** Stored inputs and answers of the known-answer test (params/bcu.ini, BCU_KAT_*). */
typedef struct {
    azos_s32 stick[BCU_AXES];  /**< Inceptor counts given to bcu_law. */
    azos_s32 rate[BCU_GYROS];  /**< Gyro counts given to bcu_law. */
    azos_s32 law[BCU_AXES];    /**< Its answer. */
    azos_s32 mix[BCU_ACTS];    /**< The answer of bcu_mix of that. */
    azos_s32 unmix[BCU_AXES];  /**< The answer of bcu_unmix of that. */
} bcu_kat_t;

/**
 * Set and clear confirmation of one condition (docs/design/robustness.md section 2): it is taken
 * as present after a number of frames with it in a row, and as gone after a number of frames
 * without it in a row.
 */
typedef struct {
    azos_u16 on_n;   /**< Frames in a row with the condition (saturating). */
    azos_u16 off_n;  /**< Frames in a row without it (saturating). */
    azos_bool on;    /**< Confirmed present. */
} bcu_confirm_t;

/** The unit's data. */
typedef struct {
    bcu_io_t *io;                       /**< Device registers. */
    azos_u32 frame;                     /**< Frames since start. */
    azos_u8 state;                      /**< bcu_state_t. */
    azos_bool armed;                    /**< The primary lanes were seen driving every actuator. */
    azos_u16 arm_count;                 /**< Frames with every actuator driven by a lane. */
    azos_u16 lost_count;                /**< Frames with no actuator driven by a lane. */
    azos_u16 resume_count;              /**< Frames with every actuator in backup mode and none driven by a lane. */
    azos_u16 switch_count;              /**< Frames the guarded switch has been closed. */
    azos_u16 reset_count;               /**< Frames the reset conditions have been met. */
    azos_u16 reset_send;                /**< Frames left that carry the reset flag. */
    azos_u16 reset_held;                /**< Frames the reset discrete has been closed without a break. */
    azos_bool reset_open_seen;          /**< The reset discrete was seen open since the engagement, or in standby since the last reset. */
    azos_u16 engaged_frames;            /**< Frames since the engagement (saturating). */
    azos_bool by_pilot;                 /**< Engaged by the guarded switch (false: by itself). */
    azos_bool resumed;                  /**< Engaged again after a restart (BCU_FLT_ENGAGE_RESUME). */
    azos_bool resume_ok;                /**< The engagement may still be taken back (start, before any engagement or reset). */
    azos_bool snap_trim;                /**< Set the trims to the measured positions in the next frame that knows them all (true at the start). */
    azos_bool wow;                      /**< Weight on wheels, debounced (true at the start). */
    azos_u16 wow_count;                 /**< Frames in a row the discrete has read the other state. */
    /* Sensors. */
    azos_u8 gyro_seq, incept_seq;       /**< Sample counters of the last frame. */
    azos_u8 gyro_stale, incept_stale;   /**< Frames without a new sample (saturating). */
    azos_bool gyro_ok;                  /**< Rates usable this frame. */
    azos_bool gyro_latched;             /**< Failed BCU_GYRO_TRIPS times: not used until power-up. */
    azos_u8 gyro_trips;                 /**< Failures of the gyro set since the start. */
    bcu_confirm_t gyro_fail;            /**< The gyro set failed (set and clear confirmation). */
    azos_s32 rate[BCU_GYROS];           /**< Rates used, gyro counts (0 when not usable). */
    azos_s32 stick[BCU_AXES];           /**< Inceptor positions used, counts (last valid). */
    azos_s32 pend[BCU_AXES];            /**< A sample that jumped, waiting for the next one to confirm it. */
    azos_bool pending[BCU_AXES];        /**< pend holds such a sample. */
    bcu_spike_t incept_spike;           /**< Inceptor samples held as jumps. */
    bcu_spike_t gyro_spike;             /**< Gyro samples held as out of range or failed. */
    bcu_confirm_t flt[BCU_FAULT_CODES]; /**< Confirmation of each fault indication. */
    /* Law. */
    azos_s32 trim[BCU_AXES];            /**< Trims, Q15 times BCU_TRIM_ONE. */
    azos_s32 axis[BCU_AXES];            /**< Axis commands, Q15. */
    azos_s16 servo[BCU_ACTS];           /**< Servo commands, Q15. */
    /* Backup link. */
    bcu_chan_t ch[BCU_ACTS][BCU_MCE_CH]; /**< MCE channels. */
    azos_s32 act_pos[BCU_ACTS];         /**< Ram position of each actuator (middle of the channels heard that are not failed), Q15. */
    azos_bool act_known[BCU_ACTS];      /**< A channel of the actuator is heard. */
    azos_u8 n_lane;                     /**< Actuators with a channel driven by its lane. */
    azos_u8 n_known;                    /**< Actuators with a channel heard. */
    azos_u8 n_backup;                   /**< Actuators with a channel engaged in backup mode. */
    azos_u8 n_latch;                    /**< Actuators with a channel latched in backup mode (engaged or standing by). */
    azos_u8 n_pos;                      /**< Actuators with a position (a heard channel that does not report itself failed). */
    azos_u8 n_heard;                    /**< MCE channels heard. */
    azos_u8 n_switch;                   /**< MCE channels heard that see the guarded switch closed. */
    azos_u8 bk_mask;                    /**< Bit a: a heard channel of actuator a is latched in backup mode. */
    azos_u8 seq;                        /**< Sequence number of the command frames. */
    /* Self-test. */
    const bcu_kat_t *kat;               /**< Inputs and answers of the known-answer test (the unit's own table). */
    azos_bool halted;                   /**< The known-answer test failed: stopped until bcu_init. */
    azos_u16 osc_prev;                  /**< Oscillator count of the last frame. */
    /* Faults. */
    azos_u32 active;                    /**< Bit c: fault code c detected in the last frame. */
    azos_u32 logged;                    /**< Bit c: a record of code c is in the log since it became active. */
    bcu_fault_rec_t log[BCU_LOG_N];     /**< Fault records, a ring. */
    azos_u16 log_head;                  /**< Next record. */
    azos_u16 log_count;                 /**< Records written since start (saturating). */
} bcu_t;

void bcu_init(bcu_t *b, bcu_io_t *io);
void bcu_step(bcu_t *b);
azos_bool bcu_engaged(const bcu_t *b);
azos_bool bcu_fault_active(const bcu_t *b, azos_u16 code);
void bcu_fault(bcu_t *b, azos_u16 code, azos_bool active, azos_u16 file, const azos_char *func,
               azos_u16 line, azos_u32 detail);
azos_u8 bcu_fault_severity(azos_u16 code);
const azos_char *bcu_fault_text(azos_u16 code);
void bcu_mix(const azos_s32 axis[BCU_AXES], azos_s16 servo[BCU_ACTS]);
void bcu_unmix(const azos_s32 servo[BCU_ACTS], azos_s32 axis[BCU_AXES]);
void bcu_law(const azos_s32 stick[BCU_AXES], const azos_s32 rate[BCU_GYROS], azos_s32 axis[BCU_AXES]);

azos_bool bcu_confirm(bcu_confirm_t *c, azos_bool cond, azos_u32 set, azos_u32 clear);
azos_bool bcu_kat(const bcu_kat_t *t);

/** A fault of the unit is detected (active true) or not (false) here. */
#define BCU_FAULT(b, code, active, detail) \
    bcu_fault((b), (azos_u16)(code), (active), (azos_u16)BCU_FILE_ID, __func__, (azos_u16)__LINE__, (azos_u32)(detail))

/** A fault of the unit whose condition must hold for set frames in a row to be reported, and be
    absent for BCU_SEN_OK_FRAMES frames in a row to clear (bcu_confirm). */
#define BCU_REPORT(b, code, cond, set, detail) \
    BCU_FAULT((b), (code), bcu_confirm(&(b)->flt[(code)], (cond), (set), BCU_SEN_OK_FRAMES), (detail))

#ifdef __cplusplus
}
#endif

#endif /* BCU_H */
