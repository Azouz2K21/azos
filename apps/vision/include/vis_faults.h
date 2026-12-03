/* GENERATED from faults/vision.ini by tools/gen_faults.py - do not edit. */
/**
 * @file vis_faults.h
 * @brief Fault codes of the vision computer (apps/vision).
 *
 * Code space: Fault log of the vision computer's AZOS instance (its own unit, not a lane): codes
 * 1-31, written to the AZOS fault log as 0x2000 + code (application range); one bit each in the
 * application's record of the faults detected and not yet gone (vis_app.h). Every code, its
 * severity, text, detection, crew alert and maintenance message is defined in faults/vision.ini;
 * change it there and run python tools/gen_faults.py (docs/design/fault-catalogue.md).
 */
#ifndef VIS_FAULTS_H
#define VIS_FAULTS_H

#include "azos/azos_types.h"

/** Fault codes recorded in the fault log. */
typedef enum {
    VIS_FLT_NONE = 0,             /**< No fault. */
    /* Cameras and calibration */
    /**
     * Camera calibration not read or not accepted. Detail: 0: the left camera's calibration memory
     * failed its check; 1: the right one's; 2: the calibrations were read but do not give a
     * rectification (vis_rect_init).
     */
    VIS_FLT_CALIB = 1,
    VIS_FLT_CAM_LOST = 2,         /**< Camera sends no picture. Detail: Camera: 0 left, 1 right. */
    VIS_FLT_CAM_FROZEN = 3,       /**< Camera picture frozen. Detail: Camera: 0 left, 1 right. */
    /** Camera picture without contrast. Detail: Camera: 0 left, 1 right. */
    VIS_FLT_CAM_FLAT = 4,
    /**
     * Pictures of the two cameras are not of one exposure. Detail: Frame counter of the right
     * picture less that of the left one.
     */
    VIS_FLT_CAM_PAIR = 5,
    /**
     * Camera pair out of alignment. Detail: Patches matched best in another row * 256 + patches
     * tested.
     */
    VIS_FLT_ALIGN = 6,
    /* Navigation */
    /**
     * Navigation source without attitude, position or height. Detail: Source: 0 installation 1, 1
     * installation 2.
     */
    VIS_FLT_NAV_SOURCE = 7,
    /**
     * Navigation sources disagree. Detail: vis_nav_why_t: 2 roll or pitch, 3 heading, 4 position, 5
     * height.
     */
    VIS_FLT_NAV_DISAGREE = 8,
    /**
     * No navigation for a picture's exposure. Detail: vis_nav_why_t: 1 no source usable, 2 to 5 the
     * sources disagree, 6 no reading brackets the exposure.
     */
    VIS_FLT_NAV_LOST = 9,
    /* Application */
    /** Partition port service failed. Detail: azos_status_t of the service. */
    VIS_FLT_PORT = 10,
    /**
     * Obstacle list not recent. Detail: Age of the obstacle list, ms (saturated at 65535; 65535
     * also when there is none).
     */
    VIS_FLT_PACE = 11,
    /** Link to a lane did not take the report. Detail: Lane: 0 A, 1 B, 2 C. */
    VIS_FLT_LINK = 12,
    /** Report could not be serialised. Detail: Obstacle count of the report. */
    VIS_FLT_ENCODE = 13,
    /* Obstacle lidar */
    /**
     * Lidar calibration not read or not accepted. Detail: 0: the lidar's calibration memory failed
     * its check; 1: the record was read but does not fit the scan (vis_lid_init).
     */
    VIS_FLT_LID_CALIB = 14,
    /**
     * No scan from the obstacle lidar. Detail: 1 when a scan had come since the start, 0 when none
     * ever came.
     */
    VIS_FLT_LID_LOST = 15,
    /** Obstacle lidar scan frozen. Detail: Beams with an echo in the frozen scan. */
    VIS_FLT_LID_FROZEN = 16,
    /**
     * Obstacle lidar receiver saturated (bloomed). Detail: Beams with a saturated echo, percent of
     * the beams with an echo.
     */
    VIS_FLT_LID_BLOOM = 17,
    /**
     * Obstacle lidar window obscured. Detail: Beams whose first echo is the window, percent of the
     * scan.
     */
    VIS_FLT_LID_BLIND = 18,
    /** Obstacle lidar built-in test failed. Detail: The lidar's BIT code. */
    VIS_FLT_LID_BIT = 19,
    /** Obstacle lidar reach short (weather). Detail: Reach of the reference wire, m. */
    VIS_FLT_LID_REACH = 20
} vis_fault_t;

/**
 * A code of vis_fault_t as it is stored (fault log entries, NVM fault records): 16 bits, so codes
 * up to 31 (code_type in faults/vision.ini).
 */
typedef azos_u16 vis_fault_code_t;

/**
 * The codes above as X(name, code, severity, text), for tables of names and severities (severity on
 * the AZOS scale of azos_faults.h).
 *
 * @llr LLR-VIS-CAT-001 vis_fault_t and VIS_FAULTS shall define every fault of faults/vision.ini
 *      with the code written there, and VIS_FAULTS shall list them in its order with their severity
 *      and text. VIS_FAULTS_MAINT shall list the same faults in the same order with their
 *      maintenance message.
 * @trace HLR-VIS-005
 */
#define VIS_FAULTS(X)                                                                              \
    X(VIS_FLT_CALIB, 1u, AZOS_SEV_CAUTION, "Camera calibration not read or not accepted")          \
    X(VIS_FLT_CAM_LOST, 2u, AZOS_SEV_CAUTION, "Camera sends no picture")                           \
    X(VIS_FLT_CAM_FROZEN, 3u, AZOS_SEV_CAUTION, "Camera picture frozen")                           \
    X(VIS_FLT_CAM_FLAT, 4u, AZOS_SEV_CAUTION, "Camera picture without contrast")                   \
    X(VIS_FLT_CAM_PAIR, 5u, AZOS_SEV_CAUTION,                                                      \
      "Pictures of the two cameras are not of one exposure")                                       \
    X(VIS_FLT_ALIGN, 6u, AZOS_SEV_CAUTION, "Camera pair out of alignment")                         \
    X(VIS_FLT_NAV_SOURCE, 7u, AZOS_SEV_ADVISORY,                                                   \
      "Navigation source without attitude, position or height")                                    \
    X(VIS_FLT_NAV_DISAGREE, 8u, AZOS_SEV_CAUTION, "Navigation sources disagree")                   \
    X(VIS_FLT_NAV_LOST, 9u, AZOS_SEV_CAUTION, "No navigation for a picture's exposure")            \
    X(VIS_FLT_PORT, 10u, AZOS_SEV_CAUTION, "Partition port service failed")                        \
    X(VIS_FLT_PACE, 11u, AZOS_SEV_CAUTION, "Obstacle list not recent")                             \
    X(VIS_FLT_LINK, 12u, AZOS_SEV_CAUTION, "Link to a lane did not take the report")               \
    X(VIS_FLT_ENCODE, 13u, AZOS_SEV_CAUTION, "Report could not be serialised")                     \
    X(VIS_FLT_LID_CALIB, 14u, AZOS_SEV_CAUTION, "Lidar calibration not read or not accepted")      \
    X(VIS_FLT_LID_LOST, 15u, AZOS_SEV_CAUTION, "No scan from the obstacle lidar")                  \
    X(VIS_FLT_LID_FROZEN, 16u, AZOS_SEV_CAUTION, "Obstacle lidar scan frozen")                     \
    X(VIS_FLT_LID_BLOOM, 17u, AZOS_SEV_CAUTION, "Obstacle lidar receiver saturated (bloomed)")     \
    X(VIS_FLT_LID_BLIND, 18u, AZOS_SEV_CAUTION, "Obstacle lidar window obscured")                  \
    X(VIS_FLT_LID_BIT, 19u, AZOS_SEV_CAUTION, "Obstacle lidar built-in test failed")               \
    X(VIS_FLT_LID_REACH, 20u, AZOS_SEV_ADVISORY, "Obstacle lidar reach short (weather)")

/**
 * The codes above as X(name, code, maintenance message): the name the maintenance port, the
 * maintenance page and the bus monitor show (maint in faults/vision.ini).
 */
#define VIS_FAULTS_MAINT(X)                                                                        \
    X(VIS_FLT_CALIB, 1u, "VIS CALIBRATION")                                                        \
    X(VIS_FLT_CAM_LOST, 2u, "VIS CAMERA LOST")                                                     \
    X(VIS_FLT_CAM_FROZEN, 3u, "VIS CAMERA FROZEN")                                                 \
    X(VIS_FLT_CAM_FLAT, 4u, "VIS CAMERA NO CONTRAST")                                              \
    X(VIS_FLT_CAM_PAIR, 5u, "VIS CAMERA PAIR")                                                     \
    X(VIS_FLT_ALIGN, 6u, "VIS CAMERA ALIGNMENT")                                                   \
    X(VIS_FLT_NAV_SOURCE, 7u, "VIS NAV SOURCE")                                                    \
    X(VIS_FLT_NAV_DISAGREE, 8u, "VIS NAV DISAGREE")                                                \
    X(VIS_FLT_NAV_LOST, 9u, "VIS NAV LOST")                                                        \
    X(VIS_FLT_PORT, 10u, "VIS PORT")                                                               \
    X(VIS_FLT_PACE, 11u, "VIS PACE")                                                               \
    X(VIS_FLT_LINK, 12u, "VIS LINK")                                                               \
    X(VIS_FLT_ENCODE, 13u, "VIS REPORT ENCODE")                                                    \
    X(VIS_FLT_LID_CALIB, 14u, "VIS LIDAR CALIBRATION")                                             \
    X(VIS_FLT_LID_LOST, 15u, "VIS LIDAR LOST")                                                     \
    X(VIS_FLT_LID_FROZEN, 16u, "VIS LIDAR FROZEN")                                                 \
    X(VIS_FLT_LID_BLOOM, 17u, "VIS LIDAR BLOOM")                                                   \
    X(VIS_FLT_LID_BLIND, 18u, "VIS LIDAR WINDOW")                                                  \
    X(VIS_FLT_LID_BIT, 19u, "VIS LIDAR BIT")                                                       \
    X(VIS_FLT_LID_REACH, 20u, "VIS LIDAR REACH")

#endif /* VIS_FAULTS_H */
