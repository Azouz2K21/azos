/**
 * @file vision_unit.h
 * @brief The vision computer as the simulator runs it: a processor module of its own running AZOS
 *        and the vision application (apps/vision), with the hardware its HAL (hal_vision.h)
 *        reaches modelled here: the frame grabber on the forward camera pair (sim/camera.h), the
 *        calibration memory, the receivers of the navigation data of two sensor installations, and
 *        one RS-422 transmitter to each lane with the wire and a monitor that decodes what is on
 *        it. Test equipment, host only. Test-equipment requirements TE-VIS-*:
 *        docs/design/vision.md section 10.
 *
 * The unit is off at the start. `vision on` powers it (and the cameras; the obstacle lidar,
 * sim/lidar.h, is powered with it unless switched off by `lidar off`), `vision off` removes its
 * power. Commands: docs/icd/ground-station-protocol.md ("vision").
 */
#ifndef SIM_VISION_UNIT_H
#define SIM_VISION_UNIT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "azos/azos.h"
#include "azos_port_host.h"
#include "camera.h"
#include "hal_params.h"
#include "hal_vision.h"
#include "hdlc.h"
#include "vis_app.h"
#include "vision_unit_params.h"

struct world_s;

/** Injected failures of a navigation source. */
typedef enum {
    SVU_NAV_OK = 0,   /**< As the aircraft flies (with the source's own errors). */
    SVU_NAV_FAIL,     /**< No validity bit. */
    SVU_NAV_HDG,      /**< Heading off by the given bias. */
    SVU_NAV_COUNT
} svu_nav_fault_t;

/** Injected failures of a link to a lane. */
typedef enum {
    SVU_LINK_OK = 0,  /**< Every byte arrives. */
    SVU_LINK_OFF,     /**< The wire is cut: nothing arrives. */
    SVU_LINK_CORRUPT, /**< One bit of every SVU_CORRUPT_EVERY-th byte is flipped. */
    SVU_LINK_COUNT
} svu_link_fault_t;

/** One link to a lane: transmitter, wire and the monitor's decoding of it. */
typedef struct {
    uint8_t tx[SVU_TX_BYTES];        /**< Bytes queued in the transmitter, oldest first. */
    uint16_t tx_n;                   /**< Bytes queued. */
    uint8_t fault;                   /**< svu_link_fault_t. */
    uint32_t bytes;                  /**< Bytes put on the wire. */
    hdlc_rx_t mon;                   /**< Monitor deframer. */
    uint32_t good;                   /**< Reports the monitor decoded and accepted. */
    uint32_t bad;                    /**< Frames the monitor refused (framing, address or vis_icd_decode). */
    uint8_t last_err;                /**< vis_icd_result_t of the last refused report (0: framing or address). */
    hal_vis_report_t rpt;            /**< Last accepted report. */
    uint64_t rpt_us;                 /**< Simulation time it ended on the wire, us (0: none). */
} svu_link_t;

/** The simulated vision unit. */
typedef struct {
    bool on;                                   /**< Powered. */
    bool running;                              /**< AZOS started and not reset. */
    uint32_t boots;                            /**< Starts since the simulator started. */
    uint64_t boot_at_us;                       /**< Simulation time of the next start (after a reset). */
    bool calib_fail;                           /**< Injected: the calibration memory fails its check. */
    uint8_t nav_fault[HAL_VIS_NAV_SOURCES];    /**< svu_nav_fault_t of each source. */
    double nav_bias_deg[HAL_VIS_NAV_SOURCES];  /**< Heading bias of SVU_NAV_HDG, deg. */
    hal_vis_nav_t nav[HAL_VIS_NAV_SOURCES];    /**< What each source's words carry now. */
    uint32_t wdg_kicks_seen;                   /**< Watchdog services counted. */
    uint64_t last_kick_us;                     /**< Simulation time of the last service. */
    azos_port_host_t host;                     /**< Host processor port state. */
    azos_port_t port;                          /**< Processor port. */
    azos_t os;                                 /**< The unit's AZOS instance. */
    hal_vis_t hal;                             /**< Its HAL: k_ops and the world. */
    vis_app_t app;                             /**< The vision application. */
    uint8_t px[HAL_VIS_EYES][CAM_W * CAM_H];   /**< Frame grabber: the newest picture of each camera. */
    uint32_t grab_seq[HAL_VIS_EYES];           /**< Its frame counter (0: none). */
    uint64_t grab_us[HAL_VIS_EYES];            /**< Its exposure, simulation time, us. */
    float grab_exp_ms;                         /**< Exposure time of the newest pair, ms. */
    float grab_gain;                           /**< Its gain. */
    hal_vis_beam_t lid_beam[HAL_VIS_LID_BEAMS]; /**< Lidar input: the newest scan. */
    uint32_t lid_seq;                          /**< Its counter (0: none). */
    uint64_t lid_us;                           /**< Its frame sync, simulation time, us. */
    double lid_sigma;                          /**< Extinction it measured, 1/m. */
    double lid_bg;                             /**< Background it measured. */
    uint8_t lid_bit;                           /**< Its built-in test result. */
    svu_link_t link[HAL_LANES];                /**< The links to the lanes. */
    uint32_t corrupt_count;                    /**< Bytes since the last corrupted one. */
    double cpu_ms;                             /**< Processor time of the unit's ticks over the last picture, ms (status). */
    double cpu_acc_ms;                         /**< The same, being summed. */
    uint32_t cpu_seq;                          /**< Frame counter of the picture being summed. */
    uint64_t ghost_until_us;                   /**< Injected false detection: added to the reports until then (0: none). */
    double ghost_n, ghost_e;                   /**< Its centre in the simulator's frame, m. */
    double ghost_s;                            /**< Its duration as commanded, s. */
    uint8_t ghost_conf;                        /**< Its confidence, percent (SVU_GHOST_CONF unless commanded). */
    uint32_t ghost_sent;                       /**< Reports it was added to (all links). */
    uint32_t ghost_seq0;                       /**< Frame counter of the first picture it was added to (0: none yet). */
    double ghost_on_s, ghost_off_s;            /**< It comes and goes: in the reports for on, out for off, in turn (0: always in). */
    uint64_t ghost_blink_us;                   /**< When that started. */
} sim_vision_t;

/** Off, no injected failure. */
void sim_vision_init(sim_vision_t *v);
/** A new start of the world: a powered unit starts again. */
void sim_vision_restart(struct world_s *w);
/** Every simulation step, after the cameras: the navigation sources, the unit's tick, the wires. */
void sim_vision_step(struct world_s *w);
/** Execute a `vision` command (tok[0] is "vision"); false when it is refused (nothing changed). */
bool sim_vision_command(struct world_s *w, char **tok, int n);
/** Remove the injected failures (`fault clear`). */
void sim_vision_fault_clear(struct world_s *w);
/** Text of injected failure number item (0 to SVU_FAULT_ITEMS - 1: the calibration, each navigation
    source, each link) for the status message; false when that one has none. */
bool sim_vision_fault_text(const struct world_s *w, int item, char *out, size_t size);
/** Write the "vision" JSON object of the status message; returns its length. */
size_t sim_vision_json(const struct world_s *w, char *out, size_t size);
/** Write the sensed obstacles the lane keeps (its telemetry, gathered one per frame) as a JSON
    object; returns its length. */
size_t sim_vision_sensed_json(const struct world_s *w, uint8_t lane, char *out, size_t size);
/** The last report a lane's link carried (NULL when none yet). */
const hal_vis_report_t *sim_vision_report(const struct world_s *w, uint8_t lane);
/** The newest report any link carried and when it ended on the wire (simulation us); NULL when none
    (the image generator's vision camera inset draws its boxes). */
const hal_vis_report_t *sim_vision_newest(const struct world_s *w, uint64_t *rx_us);
/** Picture place of a sensed obstacle's box in a camera's picture: false when no corner is in
    front of the camera; x0..x1 and y0..y1 the extent of the projected corners (not limited to the
    picture). n and e: the box centre in the simulator's frame, m. */
bool sim_vision_box(const struct world_s *w, const cam_view_t *view, const cam_lens_t *lens, double n, double e,
                    const hal_vis_obst_t *o, double *x0, double *y0, double *x1, double *y1);

#endif /* SIM_VISION_UNIT_H */
