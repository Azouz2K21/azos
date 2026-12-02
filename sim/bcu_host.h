/**
 * @file bcu_host.h
 * @brief The backup control unit's computer in the simulator: its power (essential bus), its own
 *        rate gyros and inceptor sensors, its discretes, its link to the motor control
 *        electronics, its watchdog and its failures. It runs the unit's software (apps/backup)
 *        once per BCU_FRAME_US, on its own, beside the three lanes.
 *
 * Commands (docs/icd/ground-station-protocol.md):
 *   bcu sw <on|off>                         guarded BACKUP FCS switch
 *   bcu reset                               press BACKUP RESET (held BCUH_RESET_HOLD_S)
 *   fault bcu <halt|gyro|incept|erroneous|none>   failures of the unit
 *
 * Test equipment: not airborne software.
 */
#ifndef SIM_BCU_HOST_H
#define SIM_BCU_HOST_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bcu.h"
#include "bcu_host_params.h"
#include "noise.h"

struct world_s;

/** Injected failures of the unit. */
typedef enum {
    BCUF_NONE = 0,
    BCUF_HALT,      /**< Its processor halts: no command frame any more. */
    BCUF_GYRO,      /**< Its gyro unit reports a failure (status word). */
    BCUF_INCEPT,    /**< Its inceptor converter stops (no new conversion). */
    BCUF_ERRONEOUS, /**< It sends engaged command frames with every servo hard over, whatever its software computes. */
    BCUF_COUNT
} bcu_host_fault_t;

/** The unit's computer. */
typedef struct {
    bcu_t bcu;                 /**< The unit's software data. */
    bcu_io_t io;               /**< Its device registers. */
    bool powered;              /**< Its power supply delivers. */
    uint32_t ticks;            /**< Simulator steps since its last frame. */
    uint8_t fault;             /**< bcu_host_fault_t. */
    bool sw;                   /**< Guarded BACKUP FCS switch closed (cockpit). */
    double reset_left;         /**< Time BACKUP RESET stays pressed, s. */
    double gyro_bias[BCU_GYROS];   /**< Bias of each gyro, deg/s. */
    double incept_off[BCU_AXES];   /**< Offset of each inceptor sensor, of full travel. */
    nz_rng_t rng;              /**< Random state of its sensor errors. */
    uint16_t log_seen;         /**< Fault records already shown as events. */
    uint8_t tx_seen;           /**< Command frames already sent. */
    bool engaged;              /**< Its "engaged" discrete output. */
    bool acked;                /**< The crew acknowledged the BACKUP FCS warning. */
    uint8_t seq_err;           /**< Sequence number of the erroneous frames. */
} bcu_host_t;

void bcu_host_init(struct world_s *w);
/** A simulator start: the unit powers up again, the switch open, no failure. */
void bcu_host_start(struct world_s *w);
/** One simulator step. */
void bcu_host_step(struct world_s *w);
/** True while the unit's "engaged" output is set. */
bool bcu_host_engaged(const struct world_s *w);
/** State name for the ground station: OFF, STANDBY, ENGAGED, HALTED. */
const char *bcu_host_state(const struct world_s *w);
/** Injected failure of the unit, or NULL when none. */
const char *bcu_host_fault_text(const struct world_s *w);
/** "bcu ..." (first = 0) and "fault bcu ..." (first = 1) commands; false when not understood. */
bool bcu_host_command(struct world_s *w, char **tok, int n, int first);

extern const char *const bcu_host_fault_names[BCUF_COUNT];

#endif /* SIM_BCU_HOST_H */
