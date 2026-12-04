/**
 * @file mon.h
 * @brief Lane monitor (MON): a small computer beside each primary lane that checks the lane's servo
 *        commands and cuts the lane off when they stay outside the band a correct command must lie in.
 *
 * One per lane (a command/monitor pair). Written apart from the lane software on purpose: it shares
 * no source file with apps/fcs, the AZOS kernel, the HAL or the backup control unit (only the
 * fixed-width type names of azos_types.h and its own generated parameter and fault headers), it
 * runs as one cyclic function of 5 ms without an operating system, and it computes in integers only.
 *
 * Each frame it reads, through its own interfaces, the rate gyros and the inceptor sensors of its
 * lane, the commands its lane's motor control electronics (MCE) channels took (the read-back, one
 * frame per channel on the monitor tap), the weight-on-wheels and DIRECT LAW discretes, and the
 * position of its relay. It computes the direct-law command from the inceptors and the rates, lets
 * a trim follow the difference to the read-back slowly, and opens its relay, which is in series with
 * the lane's engage relay, when the read-back stays outside the band round them. The relay latches:
 * it closes again only on the ground, by MON RESET held. A monitor that cannot check (a self-test
 * failed, an input lost, its relay not following) opens nothing and says so: the MCE channels report
 * it to the lanes, which raise MON FAIL.
 *
 * | Item | Where |
 * | --- | --- |
 * | Design, band, debounce, measured margins | docs/design/lane-monitor.md |
 * | Requirements | HLR-MON-001 to HLR-MON-016 (docs/do178c/SRS-HLR.md) |
 * | Monitor tap and status frames | mon_link.h, docs/icd/avionics-buses.md section 12 |
 * | Parameters, fault codes | params/mon.ini, faults/mon.ini |
 *
 * Number formats: an axis or servo value is Q15 (MON_Q15_ONE is 1.0; the collective 0 to 1, the
 * others -1 to 1). A gain is stored times MON_GAIN_ONE (256). Every division is by a positive
 * constant; no signed value is shifted.
 */
#ifndef MON_H
#define MON_H

#include "azos/azos_types.h"
#include "mon_faults.h"
#include "mon_params.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Software part number and version of the lane monitor. */
#define MON_VERSION "AZOS-MON 1.0.0"

/** Control axes. */
enum { MON_AX_COLL = 0, MON_AX_LON, MON_AX_LAT, MON_AX_PED, MON_AXES };
/** Actuators, in the order of the lane's channels. */
enum { MON_ACT_FWD = 0, MON_ACT_LEFT, MON_ACT_RIGHT, MON_ACT_TAIL, MON_ACTS };
/** Rate gyro axes (body roll, pitch and yaw rates). */
enum { MON_GYRO_P = 0, MON_GYRO_Q, MON_GYRO_R, MON_GYROS };

/** States of the monitor. */
typedef enum {
    MON_ST_PBIT = 0, /**< Power-up self-test: checks nothing yet. */
    MON_ST_RUN,      /**< Self-test passed: checks while armed. */
    MON_ST_FAILED    /**< A self-test failed: checks nothing until a power cycle. */
} mon_state_t;

/** Phases of the relay test at start (mon_t rtest). */
enum { MON_RT_NONE = 0, MON_RT_OPENING, MON_RT_CLOSING };

/** Why a monitor tripped (mon_t trip_why). */
enum { MON_WHY_NONE = 0, MON_WHY_SIZE, MON_WHY_RATE };

/** Severities of the fault records (the scale of the catalogues, docs/design/fault-catalogue.md).
    The names let the catalogue's X-macro, which writes AZOS_SEV_x, be used without a kernel header. */
typedef enum {
    MON_AZOS_SEV_INFO = 0, MON_AZOS_SEV_ADVISORY, MON_AZOS_SEV_CAUTION, MON_AZOS_SEV_WARNING, MON_AZOS_SEV_FATAL
} mon_severity_t;

/** Source files of the monitor, for the fault records. */
enum { MON_FILE_MON = 1, MON_FILE_LINK };

/** One fault record: the eight fields of every AZOS fault record. */
typedef struct {
    azos_u32 time_ms;         /**< Time since the monitor started, ms. */
    azos_u16 code;            /**< MON_FLT_*. */
    azos_u8 severity;         /**< mon_severity_t, from the catalogue. */
    azos_u8 source;           /**< State of the monitor when it was detected (mon_state_t). */
    azos_u16 file;            /**< MON_FILE_*. */
    azos_u16 line;            /**< Line of the detection. */
    const azos_char *func;    /**< Function of the detection. */
    azos_u32 detail;          /**< Detail, as the catalogue entry says. */
} mon_fault_rec_t;

/**
 * Device registers of the monitor: what its hardware gives it and takes from it. The simulator's
 * model of the monitor's computer (sim/mon_host.c) plays the hardware.
 */
typedef struct {
    /* Inputs. */
    azos_s16 gyro[MON_GYROS];   /**< The lane's rate gyros, MON_GYRO_LSB_PER_DPS counts per deg/s. */
    azos_u8 gyro_rx;            /**< Messages taken by the gyro receiver (wraps). */
    azos_u8 gyro_seq;           /**< Sequence number inside the gyro unit's message: advances with every new sample. */
    azos_u8 gyro_status;        /**< Status of the gyro unit, 0 when healthy. */
    azos_s16 incept[MON_AXES];  /**< The lane's inceptor sensors, MON_INCEPT_FS at full travel (collective 0 .. FS). */
    azos_u8 incept_rx;          /**< Conversions done by the inceptor converter (wraps). */
    azos_s16 incept_ref;        /**< Reference channel of the converter: MON_INCEPT_REF_LO and _HI in turn. */
    azos_u8 din;                /**< Discrete inputs, MON_DIN_*. */
    azos_u16 osc;               /**< Count of the independent oscillator of the watchdog (wraps). */
    azos_u8 rx[MON_ACTS][MON_TAP_BYTES]; /**< Latest tap frame of each of the lane's MCE channels. */
    azos_u8 rx_count[MON_ACTS];          /**< Tap frames received from it (wraps). */
    /* Outputs. */
    azos_u8 tx[MON_STS_BYTES];  /**< Status frame of this frame, to the lane's four MCE channels. */
    azos_u8 tx_count;           /**< Status frames written (wraps): the hardware sends each new one. */
    azos_u8 dout;               /**< Discrete outputs, MON_DOUT_*. */
    azos_u8 wdg;                /**< Watchdog: toggled once per frame. */
} mon_io_t;

/** One group of inputs: the gyros or the inceptors. */
typedef struct {
    azos_u8 rx;                 /**< Receiver count of the last frame. */
    azos_u8 tag;                /**< Sequence (gyros) or reference level (inceptors) of the last sample. */
    azos_u8 stale;              /**< Frames without a new sample (saturating). */
    azos_u8 run;                /**< Frames in a row with a new sample (saturating). */
    azos_u16 same;              /**< New samples whose tag did not advance (saturating). */
    azos_s32 hist[MON_AXES][MON_MEDIAN_N]; /**< The last samples, for the median. */
    azos_s32 used[MON_AXES];    /**< Values used: the medians of the histories, counts. */
    azos_s32 prev[MON_AXES];    /**< used of the last frame. */
    azos_bool ok;               /**< Usable this frame. */
} mon_grp_t;

/** What the monitor knows of the command one MCE channel took (the read-back). */
typedef struct {
    azos_u8 seen;        /**< rx_count when its last frame was taken. */
    azos_u8 age;         /**< Frames since its last valid tap frame (saturating). */
    azos_u8 ctr;         /**< Counter of the lane command frame of the last tap frame. */
    azos_u16 same;       /**< Frames the counter has not changed while the lane drives (saturating). */
    azos_u8 flags;       /**< MON_TAP_F_* of the last tap frame. */
    azos_s32 hist[MON_MEDIAN_N]; /**< The last commands taken, Q15, for the median. */
    azos_s32 filt;       /**< Filtered command, Q15 times MON_FILT_ONE. */
    azos_bool valid;     /**< Heard, intact and not frozen. */
    azos_bool driven;    /**< Valid and the lane drives the channel (not in backup mode). */
} mon_rb_t;

/** The monitor's data. */
typedef struct {
    mon_io_t *io;                       /**< Device registers. */
    azos_u32 frame;                     /**< Frames since start. */
    azos_u8 state;                      /**< mon_state_t. */
    azos_bool tripped;                  /**< The relay has been opened: latched until the reset on the ground. */
    azos_u8 trip_axis;                  /**< Axis that tripped (MON_AX_*). */
    azos_u8 trip_why;                   /**< MON_WHY_*. */
    azos_bool kat_fail;                 /**< The known-answer test failed (latched). */
    azos_bool clock_fail;               /**< The frame clock disagreed with the oscillator (latched). */
    azos_bool relay_fail;               /**< The relay does not follow the coils. */
    azos_bool ok;                       /**< Able to check: running, self-tests and inputs good. */
    azos_u8 heard;                      /**< Bit a: the read-back of actuator a is valid. */
    azos_u8 seq;                        /**< Sequence number of the status frames. */
    azos_u16 osc_prev;                  /**< Oscillator count of the last frame. */
    azos_u16 clock_count;               /**< Frames the oscillator disagreed with the frame (decays). */
    azos_u16 relay_count;               /**< Frames the relay has disagreed with the coils. */
    azos_u16 reset_count;               /**< Frames the reset conditions have been met. */
    azos_u16 reset_held;                /**< Frames the reset discrete has been closed (saturating). */
    azos_bool reset_open;               /**< The reset discrete was seen open since the trip or relay failure. */
    azos_u16 close_send;                /**< Frames left of the pulse on the closing coil. */
    azos_bool ground;                   /**< Weight on wheels, debounced (MON_GROUND_FRAMES). */
    azos_u16 ground_count;              /**< Frames the discrete has read other than ground. */
    azos_u16 air_count;                 /**< Frames off the ground (saturating). */
    azos_u16 mask_count;                /**< Frames left of the mask after a change of the DIRECT LAW switch. */
    azos_bool direct;                   /**< DIRECT LAW switch of the last frame. */
    azos_u8 rtest;                      /**< Relay test at start: MON_RT_NONE (none or done), _OPENING, _CLOSING. */
    azos_bool gyro_jump;                /**< A gyro jumped faster than any rotation (latched). */
    /* Sensors. */
    mon_grp_t gyro;                     /**< The lane's rate gyros. */
    mon_grp_t incept;                   /**< The lane's inceptor sensors. */
    /* Read-back and band. */
    mon_rb_t rb[MON_ACTS];              /**< The lane's MCE channels. */
    azos_bool watched[MON_AXES];        /**< The axis was checked in the last frame. */
    azos_u16 settle[MON_AXES];          /**< Frames left before an axis newly watched is checked. */
    azos_s32 center[MON_AXES];          /**< Direct-law command, Q15. */
    azos_s32 meas[MON_AXES];            /**< Read-back as axes, Q15. */
    azos_s32 err_prev[MON_AXES];        /**< meas - center of the last frame. */
    azos_s32 trim[MON_AXES];            /**< Trim: slow follower of meas - center, Q15 times MON_TRIM_ONE. */
    azos_s32 c_slow;                    /**< Measured collective followed with MON_COLL_DIV, Q15 times MON_TRIM_ONE. */
    azos_s32 dev[MON_AXES];             /**< meas - center - trim, Q15. */
    azos_s32 w_hi[MON_AXES];            /**< Widening of the upper edge, held (MON_WIDEN_FALL), Q15. */
    azos_s32 w_lo[MON_AXES];            /**< Widening of the lower edge (negative), held, Q15. */
    azos_s32 lim_hi[MON_AXES];          /**< Upper edge of the band for dev, Q15. */
    azos_s32 lim_lo[MON_AXES];          /**< Lower edge of the band for dev (a negative number), Q15. */
    azos_bool out[MON_AXES];            /**< dev outside the band (with hysteresis). */
    azos_bool rate_out[MON_AXES];       /**< meas - center moved faster than MON_RATE_MAX. */
    azos_u16 count[MON_AXES];           /**< Confirmation counter: up while out, down while in. */
    azos_u16 count_max[MON_AXES];       /**< Largest count since start (an excursion that did not trip). */
    /* Faults. */
    azos_u32 active;                    /**< Bit c: fault code c detected in the last frame. */
    mon_fault_rec_t log[MON_LOG_N];     /**< Fault records, a ring. */
    azos_u16 log_head;                  /**< Next record. */
    azos_u16 log_count;                 /**< Records written since start (saturating). */
} mon_t;

void mon_init(mon_t *m, mon_io_t *io);
void mon_step(mon_t *m);
azos_bool mon_fault_active(const mon_t *m, azos_u16 code);
void mon_fault(mon_t *m, azos_u16 code, azos_bool active, azos_u16 file, const azos_char *func,
               azos_u16 line, azos_u32 detail);
azos_u8 mon_fault_severity(azos_u16 code);
const azos_char *mon_fault_text(azos_u16 code);
void mon_law(const azos_s32 stick[MON_AXES], const azos_s32 rate[MON_GYROS], azos_s32 axis[MON_AXES]);
void mon_unmix(const azos_s32 servo[MON_ACTS], azos_s32 axis[MON_AXES]);
azos_s32 mon_median(const azos_s32 v[MON_MEDIAN_N]);

/** A fault of the monitor is detected (active true) or not (false) here. */
#define MON_FAULT(m, code, active, detail) \
    mon_fault((m), (azos_u16)(code), (active), (azos_u16)MON_FILE_ID, __func__, (azos_u16)__LINE__, (azos_u32)(detail))

#ifdef __cplusplus
}
#endif

#endif /* MON_H */
