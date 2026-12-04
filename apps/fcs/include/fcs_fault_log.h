/**
 * @file fcs_fault_log.h
 * @brief The FCS fault record: one call at each detection point updates the P2 fault table and
 *        writes the 8-field record of the AZOS fault log.
 *
 * Every failure path of the flight software reports through the macros below. A report gives
 * the P2 data (fcs_p2_t: the fault table and the lane's AZOS instance), a code of the central
 * catalogue (faults/fcs.ini, fcs_faults.h) and the detail of the catalogue entry. The macro adds
 * the place of the call (AZOS_SITE: the file ID that the file defines as AZOS_FILE_ID, the line
 * and the function name) and one service then:
 *
 * - keeps the fault (code, detail) active or inactive in the P2 fault table, which the crew
 *   alerts, the lane health, the maintenance status and the NVM fault log of fcs_maint.c use;
 * - writes the record of the AZOS fault log (azos.h, HLR-AZOS-055): time, code, severity,
 *   source, file, function, line and detail. The code is FCS_FAULT_KCODE(code), the FCS
 *   catalogue placed at the start of the application range of AZOS; the severity is the one of
 *   the catalogue (the FCS catalogue is the application catalogue of each lane's AZOS
 *   configuration, fcs_fault_catalogue); the source is the lane (module identity), the
 *   partition and the process that ran the detection; the time is the AZOS time.
 *
 * Logging policy (no record every frame for a fault that stays detected):
 *
 * - a record is written when a fault (code, detail) is detected for the first time since
 *   power-up or since maintenance cleared the fault log; the same event queues the record of the
 *   NVM fault log (HLR-FCS-062);
 * - when that fault is no longer detected, one FLT_FAULT_CLEARED record is written whose detail
 *   is occurrences * FLR_OCC_SCALE + the fault's code * FLR_DETAIL_SCALE + its detail, with the
 *   occurrences since P2 started (saturated at FLR_OCC_MAX);
 * - later detections and clears of the same fault (an intermittent fault) write nothing more
 *   until the fault log is cleared; the P2 fault table still follows them and counts every
 *   detection (fcs_fault_entry_t.occurrences, with the frame of the last one), which the
 *   maintenance status reports, so intermittency stays visible;
 * - FCS_FAULT_EVENT reports a one-shot event (an AZOS health-monitor event, a BIT step): its
 *   detection record only, no clear record;
 * - a fault that does not fit in the full P2 fault table is still written, and AZOS's own
 *   active-fault table then logs it once per code and source.
 *
 * The state of an FCS fault is the P2 fault table's: after writing a tracked fault's record the
 * service makes the code inactive in AZOS's active-fault table, so that AZOS's de-duplication by
 * code and source never hides the record of another detail of the same code.
 *
 * @code
 * #define AZOS_FILE_ID AZOS_FILE_FCS_HEALTH          // once, after the includes (azos_files.h)
 * FCS_FAULT_IF(p2, FLT_HYD_LOW, 1u, pressure_low);  // every frame: detected or not
 * FCS_FAULT_EVENT(p2, FLT_OS_BUDGET, process);      // a one-shot event
 * @endcode
 */
#ifndef FCS_FAULT_LOG_H
#define FCS_FAULT_LOG_H

#include "fcs_health_params.h"
#include "fcs_lane.h"

/** Code of an FCS catalogue entry in the AZOS fault log (application range of azos_faults.h). */
#define FCS_FAULT_KCODE(code) ((azos_u16)(AZOS_FAULT_APP_FIRST + (azos_u16)(code)))

/** The fault (code, detail) is detected here. */
#define FCS_FAULT(p2, code, detail) fcs_fault_report((p2), (code), (detail), AZOS_TRUE, AZOS_SITE)

/** The fault (code, detail) is no longer detected here. */
#define FCS_FAULT_CLEAR(p2, code, detail) \
    fcs_fault_report((p2), (code), (detail), AZOS_FALSE, AZOS_SITE)

/** The monitor of the fault (code, detail) ran here: detected when active is true. */
#define FCS_FAULT_IF(p2, code, detail, active) \
    fcs_fault_report((p2), (code), (detail), (active), AZOS_SITE)

/** A one-shot event (code, detail) was detected here: detection record, no clear record. */
#define FCS_FAULT_EVENT(p2, code, detail) fcs_fault_event((p2), (code), (detail), AZOS_SITE)

void fcs_fault_report(fcs_p2_t *p2, fcs_fault_t code, azos_u8 detail, azos_bool active,
                      const azos_site_t *site);
void fcs_fault_event(fcs_p2_t *p2, fcs_fault_t code, azos_u8 detail, const azos_site_t *site);
const azos_fault_def_t *fcs_fault_catalogue(azos_u16 *count);
azos_u8 fcs_fault_severity(fcs_fault_t code);

#endif /* FCS_FAULT_LOG_H */
