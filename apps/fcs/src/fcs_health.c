/**
 * @file fcs_health.c
 * @brief Partition P2: continuous BIT monitors, fault management, crew alerting and the
 *        background memory checks.
 */
#include <string.h>

#include "fcs_act.h"
#include "fcs_ccdl.h"
#include "fcs_drivetrain.h"
#include "fcs_fault_log.h"
#include "fcs_maint_params.h"
#include "fcs_internal.h"
#include "fcs_util.h"

#define AZOS_FILE_ID AZOS_FILE_FCS_HEALTH

/** Persistence counter indices (80 Hz). */
enum {
    PS_HYD1 = 0, PS_HYD2, PS_POWER, PS_NR_LOW, PS_NR_HIGH, PS_ACT0, PS_ACT1, PS_ACT2, PS_ACT3,
    PS_POWER_B, PS_POWER_C, /* after PS_POWER (lane A): one counter per lane's supply */
    PS_BACKUP_LINK,
    PS_MON_A, PS_MON_B, PS_MON_C, /* one counter per lane's monitor */
    PS_RELAY,                     /* this lane's engage relay read-back */
    PS_RBRK_ENG, PS_RBRK_NR,      /* rotor brake misuse */
    PS_COUNT
};

AZOS_STATIC_ASSERT((azos_u32)PS_COUNT <= FCS_CBIT_PERSIST_MAX, hlt_persist_counters);

/** Persistence limits, half-rate frames of 12.5 ms (fcs_health_params.h). */
static const azos_u16 k_persist[PS_COUNT] = {
    HLT_PERSIST_HYD, HLT_PERSIST_HYD, HLT_PERSIST_POWER, HLT_PERSIST_NR_LOW, HLT_PERSIST_NR_HIGH,
    HLT_PERSIST_ACT, HLT_PERSIST_ACT, HLT_PERSIST_ACT, HLT_PERSIST_ACT,
    HLT_PERSIST_POWER, HLT_PERSIST_POWER, HLT_PERSIST_BACKUP, HLT_PERSIST_MON, HLT_PERSIST_MON, HLT_PERSIST_MON,
    HLT_PERSIST_RELAY, HLT_PERSIST_RBRK, HLT_PERSIST_RBRK
};

/**
 * @brief Initialise partition P2.
 *
 * @llr LLR-FCS-HLT-001 On a cold start the P2 initialisation shall clear the P2 data, start the
 *      power-up BIT, set no actuator under rigging and open the fault log in NVM.
 * @llr LLR-FCS-HLT-002 On a warm start (partition restart) it shall keep the power-up BIT result,
 *      the FCC reset count and the fault-log position and clear everything else, so that a
 *      restart of P2 does not disengage the lane.
 * @llr LLR-FCS-HLT-701 On either start the P2 data shall be given the lane's AZOS instance, to
 *      which the fault records are written (fcs_fault_log.h).
 * @trace HLR-FCS-060, HLR-FCS-064, HLR-FCS-215
 */
void fcs_p2_init(void *arg, azos_start_t start)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_p2_t *p2 = &l->p2;
    fcs_bit_status_t pbit = p2->pbit;
    azos_u32 resets = p2->reset_count;
    azos_u32 log_seq = p2->log_seq;
    azos_u16 log_count = p2->log_count;
    azos_u16 log_head = p2->log_head;
    azos_u16 cycles = p2->power_cycles;

    (void)memset(p2, 0, sizeof(*p2));
    p2->os = l->os;
    p2->rig_act = MNT_RIG_NONE;
    if ((start == AZOS_START_WARM) && ((pbit == BIT_PASS) || (pbit == BIT_FAIL))) {
        p2->pbit = pbit;
        p2->reset_count = resets;
        p2->log_seq = log_seq;
        p2->log_count = log_count;
        p2->log_head = log_head;
        p2->power_cycles = cycles;
    } else {
        p2->pbit = BIT_RUNNING;
        fcs_log_init(l);
    }
}

/* ---- Fault records (fcs_fault_log.h) ------------------------------------------------------- */

/** The FCS catalogue as the application catalogue of AZOS, each code at FCS_FAULT_KCODE. */
#define FCS_KDEF(name, code, sev, text) { FCS_FAULT_KCODE(code), (azos_u8)(sev), #name, (text) },
static const azos_fault_def_t k_catalogue[] = { FCS_FAULTS(FCS_KDEF) };

/** Every FCS code lies in the application range of AZOS once placed there, and fits the code
 *  field of an FLT_FAULT_CLEARED detail. */
#define FCS_KFITS(name, code, sev, text)                                                    \
    AZOS_STATIC_ASSERT((code) <= (AZOS_FAULT_APP_LAST - AZOS_FAULT_APP_FIRST), kfits_##name); \
    AZOS_STATIC_ASSERT((code) < (FLR_OCC_SCALE / FLR_DETAIL_SCALE), kclr_##name);
FCS_FAULTS(FCS_KFITS)

/** Entries of the FCS catalogue. */
#define FCS_KCOUNT (sizeof(k_catalogue) / sizeof(k_catalogue[0]))
AZOS_STATIC_ASSERT(FCS_KCOUNT <= AZOS_MAX_APP_FAULTS, fcs_catalogue_size);
/** The detail byte of an FLT_FAULT_CLEARED detail holds every fault detail. */
AZOS_STATIC_ASSERT(FLR_DETAIL_SCALE == ((azos_u32)AZOS_U8_MAX + 1u), fcs_clear_detail);

/**
 * @brief The FCS fault catalogue in the form AZOS takes as an application catalogue.
 *
 * @llr LLR-FCS-HLT-702 fcs_fault_catalogue shall return a table with one entry per fault of
 *      FCS_FAULTS, in its order, whose code is FCS_FAULT_KCODE of the FCS code and whose severity,
 *      name and meaning are those of the catalogue, and give the number of entries.
 * @trace HLR-FCS-215, HLR-AZOS-059
 */
const azos_fault_def_t *fcs_fault_catalogue(azos_u16 *count)
{
    if (count != NULL) {
        *count = (azos_u16)FCS_KCOUNT;
    }
    return k_catalogue;
}

/**
 * @brief Catalogue severity of an FCS fault code.
 *
 * @llr LLR-FCS-HLT-703 fcs_fault_severity shall return the catalogue severity of the code, or
 *      AZOS_FAULT_UNKNOWN_SEV for a code that is not in the catalogue.
 * @trace HLR-FCS-215
 */
azos_u8 fcs_fault_severity(fcs_fault_t code)
{
    azos_u8 sev = (azos_u8)AZOS_FAULT_UNKNOWN_SEV;
    azos_u16 k = FCS_FAULT_KCODE(code);
    azos_size i;
    for (i = 0u; i < FCS_KCOUNT; i++) {
        if (k_catalogue[i].code == k) {
            sev = k_catalogue[i].severity;
        }
    }
    return sev;
}

/**
 * @brief Make an FCS code inactive in the active-fault table of AZOS, at every source.
 *
 * @llr LLR-FCS-HLT-704 kernel_release shall clear (azos_fault_clear) every active entry of the
 *      AZOS active-fault table that holds the code.
 * @trace HLR-FCS-215
 */
static void kernel_release(azos_t *os, azos_u16 kcode)
{
    azos_u8 i;
    for (i = 0u; i < (azos_u8)AZOS_FAULT_ACTIVE_MAX; i++) {
        azos_fault_active_t a;
        if ((azos_fault_active_read(os, i, &a) == AZOS_OK) && a.active && (a.code == kcode)) {
            (void)azos_fault_clear(os, kcode, a.source);
        }
    }
}

/**
 * @brief Write the AZOS fault record of a fault that the P2 fault table tracks.
 *
 * @llr LLR-FCS-HLT-705 kernel_record shall, with an AZOS instance, release the code
 *      (LLR-FCS-HLT-704), record FCS_FAULT_KCODE of the code with the detail at the site
 *      (azos_fault_raise: time, severity and source by AZOS) and release the code again, so that
 *      the record is written whatever AZOS's active-fault table holds.
 * @trace HLR-FCS-215, HLR-AZOS-055
 */
static void kernel_record(azos_t *os, fcs_fault_t code, azos_s32 detail, const azos_site_t *site)
{
    if (os != NULL) {
        azos_u16 k = FCS_FAULT_KCODE(code);
        kernel_release(os, k);
        (void)azos_fault_raise(os, k, detail, site);
        kernel_release(os, k);
    }
}

/**
 * @brief Tracked fault of a code and detail, created when it becomes active and there is room.
 *
 * @llr LLR-FCS-HLT-003 The fault table shall find the tracked fault with the given code and
 *      detail, creating it when the fault becomes active and fewer than FCS_FAULTS_MAX are
 *      tracked.
 * @trace HLR-FCS-061
 */
static fcs_fault_entry_t *tracked(fcs_p2_t *p2, fcs_fault_t code, azos_u8 detail, azos_bool active)
{
    azos_u8 i;
    fcs_fault_entry_t *f = NULL;
    for (i = 0u; (i < p2->n_faults) && (f == NULL); i++) {
        if ((p2->faults[i].code == (azos_u16)code) && (p2->faults[i].detail == detail)) {
            f = &p2->faults[i];
        }
    }
    if ((f == NULL) && active && (p2->n_faults < FCS_FAULTS_MAX)) {
        f = &p2->faults[p2->n_faults];
        (void)memset(f, 0, sizeof(*f));
        f->code = (azos_u16)code;
        f->detail = detail;
        p2->n_faults++;
    }
    return f;
}

/**
 * @brief Keep the site of a detection queued for the NVM fault log with its tracked fault.
 *
 * @llr LLR-FCS-HLT-712 keep_site shall set the tracked fault's source to azos_fault_source of the
 *      running partition and process (no partition and no process without an AZOS instance),
 *      and its file ID, function-name CRC (azos_fault_name_crc) and line to those of the site
 *      (file 0, the CRC of no name and line 0 for a NULL site).
 * @trace HLR-FCS-062, HLR-FCS-214, HLR-FCS-215
 */
static void keep_site(const azos_t *os, fcs_fault_entry_t *f, const azos_site_t *site)
{
    f->source = (os != NULL) ? azos_fault_source(os, os->current_partition, os->current_process)
                             : azos_fault_source(NULL, (azos_u8)AZOS_SRC_NO_PART, (azos_u8)AZOS_SRC_PROC_MASK);
    f->file = (site != NULL) ? site->file : 0u;
    f->func_crc = azos_fault_name_crc((site != NULL) ? site->function : NULL);
    f->line = (site != NULL) ? site->line : 0u;
}

/**
 * @brief Report the result of a fault monitor (FCS_FAULT, FCS_FAULT_CLEAR, FCS_FAULT_IF).
 *
 * @llr LLR-FCS-HLT-004 The first activation of a tracked fault after power-up (or after the
 *      fault log was cleared) shall queue it for recording in the fault log when fewer than 8
 *      records are waiting, with the site of the detection (LLR-FCS-HLT-712).
 * @llr LLR-FCS-HLT-706 fcs_fault_report shall set whether the tracked fault (LLR-FCS-HLT-003) is
 *      active and write its AZOS record (LLR-FCS-HLT-705) with the detail when it becomes active
 *      and has not been queued for the fault log since power-up or the last clearing of the log.
 * @llr LLR-FCS-HLT-707 When a tracked fault queued for the fault log becomes inactive for the first
 *      time since, fcs_fault_report shall write an AZOS record of FLT_FAULT_CLEARED whose detail
 *      is its occurrences (LLR-FCS-HLT-711, at most FLR_OCC_MAX) * FLR_OCC_SCALE + the fault's
 *      code * FLR_DETAIL_SCALE + its detail, and write no other clear record of that fault until
 *      the fault log is cleared.
 * @llr LLR-FCS-HLT-711 Each time a tracked fault becomes active, fcs_fault_report shall count the
 *      occurrence (fcs_fault_entry_t.occurrences, saturating at AZOS_U16_MAX) and keep the P2
 *      frame count (uptime_frames) as the time of its last occurrence, whether a record is
 *      written or not.
 * @llr LLR-FCS-HLT-708 An active fault that the full fault table cannot track shall be recorded
 *      with azos_fault_raise without releasing its code, so that AZOS logs it once per code and
 *      source.
 * @trace HLR-FCS-061, HLR-FCS-062, HLR-FCS-215
 */
void fcs_fault_report(fcs_p2_t *p2, fcs_fault_t code, azos_u8 detail, azos_bool active,
                      const azos_site_t *site)
{
    fcs_fault_entry_t *f = tracked(p2, code, detail, active);
    if (f != NULL) {
        if (active && !f->active) {
            if (f->occurrences < AZOS_U16_MAX) {
                f->occurrences++;
            }
            f->last_frame = p2->uptime_frames;
        }
        if (active && !f->active && !f->logged) {
            kernel_record(p2->os, code, (azos_s32)detail, site);
            f->cleared = AZOS_FALSE;
            if (p2->n_pending < sizeof(p2->pending)) {
                p2->pending[p2->n_pending] = (azos_u8)(f - p2->faults);
                p2->n_pending++;
                f->logged = AZOS_TRUE;
                keep_site(p2->os, f, site);
            }
        } else if (!active && f->active && f->logged && !f->cleared) {
            azos_u32 occ = (f->occurrences < FLR_OCC_MAX) ? f->occurrences : FLR_OCC_MAX;
            kernel_record(p2->os, FLT_FAULT_CLEARED,
                          (azos_s32)((occ * FLR_OCC_SCALE) + ((azos_u32)code * FLR_DETAIL_SCALE) + detail),
                          site);
            f->cleared = AZOS_TRUE;
        } else {
            /* no change to record */
        }
        f->active = active;
    } else if (active && (p2->os != NULL)) {
        (void)azos_fault_raise(p2->os, FCS_FAULT_KCODE(code), (azos_s32)detail, site);
    } else {
        /* neither tracked nor detected */
    }
}

/**
 * @brief Report a one-shot event (FCS_FAULT_EVENT).
 *
 * @llr LLR-FCS-HLT-709 fcs_fault_event shall report the fault as active (LLR-FCS-HLT-706) and then
 *      make the tracked fault inactive without a clear record.
 * @trace HLR-FCS-061, HLR-FCS-215
 */
void fcs_fault_event(fcs_p2_t *p2, fcs_fault_t code, azos_u8 detail, const azos_site_t *site)
{
    fcs_fault_entry_t *f;
    fcs_fault_report(p2, code, detail, AZOS_TRUE, site);
    f = tracked(p2, code, detail, AZOS_FALSE);
    if (f != NULL) {
        f->active = AZOS_FALSE;
        f->cleared = AZOS_TRUE;
    }
}

/**
 * @brief Report the result of a fault monitor from a file not yet converted to fcs_fault_log.h.
 *
 * @llr LLR-FCS-HLT-710 fcs_fault_set shall apply fcs_fault_report with its own site (this
 *      function), until every caller uses the macros of fcs_fault_log.h.
 * @trace HLR-FCS-061, HLR-FCS-215
 */
void fcs_fault_set(fcs_p2_t *p2, fcs_fault_t code, azos_u8 detail, azos_bool active)
{
    fcs_fault_report(p2, code, detail, active, AZOS_SITE);
}

/**
 * @brief Whether a tracked fault is active.
 *
 * @llr LLR-FCS-HLT-005 fault_active shall return whether a tracked fault with the given code
 *      and detail (any detail for 0xFF) is active.
 * @trace HLR-FCS-061
 */
static azos_bool fault_active(const fcs_p2_t *p2, fcs_fault_t code, azos_u8 detail)
{
    azos_bool a = false;
    azos_u8 i;
    for (i = 0u; i < p2->n_faults; i++) {
        const fcs_fault_entry_t *f = &p2->faults[i];
        if (f->active && (f->code == (azos_u16)code) && ((detail == FCS_DETAIL_ANY) || (f->detail == detail))) {
            a = true;
        }
    }
    return a;
}

/**
 * @brief Persistence filter of a monitor.
 *
 * @llr LLR-FCS-HLT-006 persist shall count consecutive calls with the condition true (saturating)
 *      and reset the count when it is false, and return true once the count reaches the
 *      monitor's limit.
 * @trace HLR-FCS-061
 */
static azos_bool persist(fcs_p2_t *p2, azos_u8 idx, azos_bool cond)
{
    if (cond) {
        if (p2->persist[idx] < AZOS_U16_MAX) {
            p2->persist[idx]++;
        }
    } else {
        p2->persist[idx] = 0u;
    }
    return p2->persist[idx] >= k_persist[idx];
}

/**
 * @brief Record the AZOS health-monitor events since the last check as faults.
 *
 * @llr LLR-FCS-HLT-007 os_events shall read the AZOS event-log entries written since its last check
 *      (at most AZOS_LOG_DEPTH) and record each as a fault event: budget overruns with the
 *      process, frame overruns, sequence errors and other errors with the error class. A frame
 *      overrun with the fault code AZOS_FLT_DEADLINE (missed frame deadline in real time) shall
 *      be recorded as FLT_OS_DEADLINE, any other frame overrun as FLT_OS_OVERRUN.
 * @trace HLR-FCS-061, HLR-AZOS-013, HLR-FCS-202
 */
static void os_events(fcs_lane_t *l)
{
    fcs_p2_t *p2 = &l->p2;
    azos_u32 n = azos_log_count(l->os);
    azos_u32 fresh = n - p2->os_log_seen;
    azos_u32 k;
    if (fresh > AZOS_LOG_DEPTH) {
        fresh = AZOS_LOG_DEPTH;
    }
    for (k = fresh; k > 0u; k--) {
        azos_log_entry_t e;
        if (azos_log_read(l->os, k - 1u, &e) == AZOS_OK) {
            fcs_fault_t code = FLT_OS_OTHER;
            azos_u8 detail = (azos_u8)e.error;
            if (e.error == AZOS_ERR_BUDGET) {
                code = FLT_OS_BUDGET;
                detail = e.process;
            } else if (e.error == AZOS_ERR_FRAME_OVERRUN) {
                code = (e.code == (azos_u16)AZOS_FLT_DEADLINE) ? FLT_OS_DEADLINE : FLT_OS_OVERRUN;
            } else if (e.error == AZOS_ERR_SEQUENCE) {
                code = FLT_OS_SEQUENCE;
            } else {
                /* other */
            }
            FCS_FAULT_EVENT(p2, code, detail);
        }
    }
    p2->os_log_seen = n;
}

/**
 * @brief Report a fault of a P0 fault word, whose detail may change while it is active.
 *
 * @llr LLR-FCS-HLT-206 word_fault shall first report as inactive every tracked fault of the code
 *      that is active with another detail, then report the fault with its detail
 *      (fcs_fault_report): one detail of a code is active at a time. (The details of the FMS and
 *      vision fault words are a leg, an obstacle, lane bits, the report's status bits, a
 *      refusal's reason: they change while the fault is on, and the fault tracked with the
 *      earlier detail would stay active, and its caution shown, after P0 ended it.)
 * @trace HLR-FCS-061, HLR-FCS-132, HLR-FCS-308, HLR-FCS-311
 */
static void word_fault(fcs_p2_t *p2, fcs_fault_t code, azos_u8 detail, azos_bool active)
{
    azos_u8 i;
    for (i = 0u; i < p2->n_faults; i++) {
        const fcs_fault_entry_t *f = &p2->faults[i];
        if (f->active && (f->code == (azos_u16)code) && (f->detail != detail)) {
            FCS_FAULT_CLEAR(p2, code, f->detail);
        }
    }
    FCS_FAULT_IF(p2, code, detail, active);
}

/**
 * @brief Record the flight-management faults reported by P0.
 *
 * @llr LLR-FCS-HLT-201 fms_faults shall set or clear each flight-management fault (FLT_FMS_*)
 *      from the matching bit of the FMS fault word in the FCS status, with its detail
 *      (word_fault).
 * @trace HLR-FCS-132, HLR-FCS-061
 */
static void fms_faults(fcs_p2_t *p2, const fcs_fms_faults_t *m)
{
    const azos_u8 *d = m->detail;
    azos_u32 a = m->active;
    word_fault(p2, FLT_FMS_ROUTE_CRC, d[FMS_FLT_ROUTE_CRC], (a & (1u << FMS_FLT_ROUTE_CRC)) != 0u);
    word_fault(p2, FLT_FMS_ROUTE_COUNT, d[FMS_FLT_ROUTE_COUNT], (a & (1u << FMS_FLT_ROUTE_COUNT)) != 0u);
    word_fault(p2, FLT_FMS_ROUTE_VALUE, d[FMS_FLT_ROUTE_VALUE], (a & (1u << FMS_FLT_ROUTE_VALUE)) != 0u);
    word_fault(p2, FLT_FMS_ROUTE_TYPE, d[FMS_FLT_ROUTE_TYPE], (a & (1u << FMS_FLT_ROUTE_TYPE)) != 0u);
    word_fault(p2, FLT_FMS_ROUTE_LAND, d[FMS_FLT_ROUTE_LAND], (a & (1u << FMS_FLT_ROUTE_LAND)) != 0u);
    word_fault(p2, FLT_FMS_ROUTE_LEG, d[FMS_FLT_ROUTE_LEG], (a & (1u << FMS_FLT_ROUTE_LEG)) != 0u);
    word_fault(p2, FLT_FMS_ROUTE_FINAL, d[FMS_FLT_ROUTE_FINAL], (a & (1u << FMS_FLT_ROUTE_FINAL)) != 0u);
    word_fault(p2, FLT_FMS_ROUTE_MISMATCH, d[FMS_FLT_ROUTE_MISMATCH],
                  (a & (1u << FMS_FLT_ROUTE_MISMATCH)) != 0u);
    word_fault(p2, FLT_FMS_SEQUENCE, d[FMS_FLT_SEQUENCE], (a & (1u << FMS_FLT_SEQUENCE)) != 0u);
    word_fault(p2, FLT_FMS_UNSTABLE, d[FMS_FLT_UNSTABLE], (a & (1u << FMS_FLT_UNSTABLE)) != 0u);
    word_fault(p2, FLT_FMS_GA_LIMIT, d[FMS_FLT_GA_LIMIT], (a & (1u << FMS_FLT_GA_LIMIT)) != 0u);
    word_fault(p2, FLT_FMS_BANK_LIMIT, d[FMS_FLT_BANK_LIMIT], (a & (1u << FMS_FLT_BANK_LIMIT)) != 0u);
    word_fault(p2, FLT_FMS_PATH_LIMIT, d[FMS_FLT_PATH_LIMIT], (a & (1u << FMS_FLT_PATH_LIMIT)) != 0u);
    word_fault(p2, FLT_FMS_NAV_LOST, d[FMS_FLT_NAV_LOST], (a & (1u << FMS_FLT_NAV_LOST)) != 0u);
    word_fault(p2, FLT_FMS_NAV_RANGE, d[FMS_FLT_NAV_RANGE], (a & (1u << FMS_FLT_NAV_RANGE)) != 0u);
    word_fault(p2, FLT_FMS_ELEV, d[FMS_FLT_ELEV], (a & (1u << FMS_FLT_ELEV)) != 0u);
    word_fault(p2, FLT_FMS_DISAGREE, d[FMS_FLT_DISAGREE], (a & (1u << FMS_FLT_DISAGREE)) != 0u);
    word_fault(p2, FLT_FMS_OBST_CRC, d[FMS_FLT_OBST_CRC], (a & (1u << FMS_FLT_OBST_CRC)) != 0u);
    word_fault(p2, FLT_FMS_OBST_VALUE, d[FMS_FLT_OBST_VALUE], (a & (1u << FMS_FLT_OBST_VALUE)) != 0u);
    word_fault(p2, FLT_FMS_OBST_MISMATCH, d[FMS_FLT_OBST_MISMATCH], (a & (1u << FMS_FLT_OBST_MISMATCH)) != 0u);
    word_fault(p2, FLT_FMS_OBST_MISSING, d[FMS_FLT_OBST_MISSING], (a & (1u << FMS_FLT_OBST_MISSING)) != 0u);
    word_fault(p2, FLT_FMS_PLAN_GOAL, d[FMS_FLT_PLAN_GOAL], (a & (1u << FMS_FLT_PLAN_GOAL)) != 0u);
    word_fault(p2, FLT_FMS_NO_PATH, d[FMS_FLT_NO_PATH], (a & (1u << FMS_FLT_NO_PATH)) != 0u);
    word_fault(p2, FLT_FMS_PROXIMITY, d[FMS_FLT_PROXIMITY], (a & (1u << FMS_FLT_PROXIMITY)) != 0u);
    word_fault(p2, FLT_FMS_GA_BLOCKED, d[FMS_FLT_GA_BLOCKED], (a & (1u << FMS_FLT_GA_BLOCKED)) != 0u);
    word_fault(p2, FLT_FMS_ROUTE_TERRAIN, d[FMS_FLT_ROUTE_TERRAIN],
                  (a & (1u << FMS_FLT_ROUTE_TERRAIN)) != 0u);
    word_fault(p2, FLT_FMS_BELOW_MSA, d[FMS_FLT_BELOW_MSA], (a & (1u << FMS_FLT_BELOW_MSA)) != 0u);
    word_fault(p2, FLT_FMS_FUEL_DEST, d[FMS_FLT_FUEL_DEST], (a & (1u << FMS_FLT_FUEL_DEST)) != 0u);
    word_fault(p2, FLT_FMS_GA_STRAIGHT, d[FMS_FLT_GA_STRAIGHT], (a & (1u << FMS_FLT_GA_STRAIGHT)) != 0u);
    word_fault(p2, FLT_FMS_GA_OTHER, d[FMS_FLT_GA_OTHER], (a & (1u << FMS_FLT_GA_OTHER)) != 0u);
    word_fault(p2, FLT_FMS_GA_NO_TERRAIN, d[FMS_FLT_GA_NO_TERRAIN], (a & (1u << FMS_FLT_GA_NO_TERRAIN)) != 0u);
}

/**
 * @brief Record the faults of the vision use reported by P0.
 *
 * @llr LLR-FCS-HLT-205 vis_faults shall set or clear each fault of the vision use (FLT_VIS_*) from
 *      the matching bit of the vision fault word in the FCS status, with its detail (word_fault).
 * @trace HLR-FCS-300, HLR-FCS-301, HLR-FCS-302, HLR-FCS-304, HLR-FCS-307, HLR-FCS-308, HLR-FCS-361,
 *        HLR-FCS-363, HLR-FCS-364
 */
static void vis_faults(fcs_p2_t *p2, const fcs_vis_faults_t *m)
{
    const azos_u8 *d = m->detail;
    azos_u32 a = m->active;
    word_fault(p2, FLT_VIS_FAIL, d[FVS_FLT_FAIL], (a & (1u << FVS_FLT_FAIL)) != 0u);
    word_fault(p2, FLT_VIS_LIDAR, d[FVS_FLT_LIDAR], (a & (1u << FVS_FLT_LIDAR)) != 0u);
    word_fault(p2, FLT_VIS_NO_REPORT, d[FVS_FLT_NOREP], (a & (1u << FVS_FLT_NOREP)) != 0u);
    word_fault(p2, FLT_VIS_RESTART, d[FVS_FLT_RESTART], (a & (1u << FVS_FLT_RESTART)) != 0u);
    word_fault(p2, FLT_VIS_LINK, d[FVS_FLT_LINK], (a & (1u << FVS_FLT_LINK)) != 0u);
    word_fault(p2, FLT_VIS_REPORT, d[FVS_FLT_REPORT], (a & (1u << FVS_FLT_REPORT)) != 0u);
    word_fault(p2, FLT_VIS_VOTE, d[FVS_FLT_VOTE], (a & (1u << FVS_FLT_VOTE)) != 0u);
    word_fault(p2, FLT_VIS_IMPLAUSIBLE, d[FVS_FLT_IMPLAUSIBLE], (a & (1u << FVS_FLT_IMPLAUSIBLE)) != 0u);
    word_fault(p2, FLT_VIS_AHEAD, d[FVS_FLT_AHEAD], (a & (1u << FVS_FLT_AHEAD)) != 0u);
    word_fault(p2, FLT_VIS_FULL, d[FVS_FLT_FULL], (a & (1u << FVS_FLT_FULL)) != 0u);
}

/**
 * @brief Record the CCDL message rejections reported by P0.
 *
 * @llr LLR-FCS-HLT-602 ccdl_faults shall set or clear, for each sending lane and CCDL channel,
 *      the fault of each receive check (FLT_CCDL_LENGTH, FLT_CCDL_CRC, FLT_CCDL_VERSION,
 *      FLT_CCDL_TYPE, FLT_CCDL_LANE) from the matching bit of the rejected-message indication in
 *      the FCS status, with the detail channel * FCS_CCDL_DETAIL_STRIDE + lane.
 * @trace HLR-FCS-211
 */
static void ccdl_faults(fcs_p2_t *p2, const msg_fcs_status_t *s)
{
    static const fcs_fault_t k_code[FCS_CCDL_RESULTS] = {
        FLT_NONE, FLT_CCDL_LENGTH, FLT_CCDL_CRC, FLT_CCDL_VERSION, FLT_CCDL_TYPE, FLT_CCDL_LANE
    };
    azos_u8 j;
    azos_u8 ch;
    azos_u8 r;
    for (j = 0u; j < (azos_u8)HAL_LANES; j++) {
        for (ch = 0u; ch < (azos_u8)CCDL_CHANNELS; ch++) {
            azos_u8 detail = (azos_u8)((ch * FCS_CCDL_DETAIL_STRIDE) + j);
            for (r = (azos_u8)FCS_CCDL_E_LENGTH; r < (azos_u8)FCS_CCDL_RESULTS; r++) {
                FCS_FAULT_IF(p2, k_code[r], detail, (s->ccdl_rej[j][ch] & (azos_u8)(1u << r)) != 0u);
            }
        }
    }
}

/**
 * @brief The lane monitors, as the MCE channels of each lane report them.
 *
 * @llr LLR-FCS-HLT-841 For each lane, from the actuator view: FLT_MON_TRIP (detail: the lane) shall
 *      be set while a channel of the lane with a valid status (FCS_CH_TEST to FCS_CH_FAILED) reports
 *      HAL_MCE_DISC_MON_TRIP; FLT_MON_FAIL (detail: the lane) when for HLT_PERSIST_MON an engaged
 *      channel of the lane (FCS_CH_ENGAGED), not in backup mode, does not report
 *      HAL_MCE_DISC_MON_OK.
 * @trace HLR-FCS-330, HLR-FCS-331
 */
static void mon_faults(fcs_p2_t *p2)
{
    static const azos_u8 k_ps[HAL_LANES] = { PS_MON_A, PS_MON_B, PS_MON_C };
    azos_u8 k;
    for (k = 0u; k < HAL_LANES; k++) {
        azos_bool trip = AZOS_FALSE;
        azos_bool fail = AZOS_FALSE;
        azos_u8 a;
        for (a = 0u; a < HAL_ACTS; a++) {
            fcs_act_chan_t c;
            azos_bool valid;
            fcs_act_view_chan(p2->fcs.act, a, k, &c);
            valid = (c.state >= FCS_CH_TEST) && (c.state <= FCS_CH_FAILED);
            trip = trip || (valid && ((c.disc & HAL_MCE_DISC_MON_TRIP) != 0u));
            fail = fail || ((c.state == FCS_CH_ENGAGED) && ((c.disc & (HAL_MCE_DISC_BACKUP | HAL_MCE_DISC_MON_OK)) == 0u));
        }
        FCS_FAULT_IF(p2, FLT_MON_TRIP, k, trip);
        FCS_FAULT_IF(p2, FLT_MON_FAIL, k, persist(p2, k_ps[k], fail));
    }
}

/**
 * @brief The read-back of this lane's engage relay through its MCE channels.
 *
 * @llr LLR-FCS-HLT-842 FLT_ENGAGE_RB (detail: this lane) shall be set when, for HLT_PERSIST_RELAY
 *      runs, a channel of this lane with a valid status (FCS_CH_TEST to FCS_CH_FAILED) sees the
 *      lane's engage discrete (HAL_MCE_DISC_ENGAGE_IN) other than this lane's engaged state,
 *      unless this lane is voted out or a channel of this lane reports its monitor tripped
 *      (HAL_MCE_DISC_MON_TRIP): both open the engage line by design.
 * @trace HLR-FCS-337
 */
static void relay_faults(const fcs_lane_t *l, fcs_p2_t *p2)
{
    const msg_fcs_status_t *s = &p2->fcs;
    azos_u8 me = (azos_u8)(1u << l->lane);
    azos_bool engaged = (s->engaged & me) != 0u;
    azos_bool excused = (s->voted_out & me) != 0u;
    azos_bool differs = AZOS_FALSE;
    azos_u8 a;
    for (a = 0u; a < HAL_ACTS; a++) {
        fcs_act_chan_t c;
        fcs_act_view_chan(s->act, a, l->lane, &c);
        if ((c.state >= FCS_CH_TEST) && (c.state <= FCS_CH_FAILED)) {
            excused = excused || ((c.disc & HAL_MCE_DISC_MON_TRIP) != 0u);
            differs = differs || (engaged != ((c.disc & HAL_MCE_DISC_ENGAGE_IN) != 0u));
        }
    }
    FCS_FAULT_IF(p2, FLT_ENGAGE_RB, l->lane, persist(p2, PS_RELAY, differs && !excused));
}

/**
 * @brief Faults of the lanes' power supplies.
 *
 * @llr LLR-FCS-HLT-801 For each lane whose supply voltage is from a fresh message and which is
 *      not away, a supply below HLT_BUS_LOW_V for HLT_PERSIST_POWER (0.2 s) shall set
 *      FLT_POWER_LOW with the lane as detail.
 * @llr LLR-FCS-HLT-802 FLT_PWR_SHUTDOWN (detail: this lane) shall be set while this lane's supply
 *      state is DOWN, FLT_PWR_LANE_AWAY (detail: the lane) while a lane is away after announcing
 *      its power-down, and FLT_PWR_REJOIN_LIMIT (detail: the lane) while a lane has rejoined
 *      PWR_REJOIN_MAX times or more.
 * @llr LLR-FCS-HLT-803 Each new supply interrupt this lane rode through shall be recorded once
 *      as the event FLT_PWR_INTERRUPT with its length in frames (at most 255) as detail, and
 *      each new rejoin of a lane once as the event FLT_PWR_REJOIN with the lane as detail.
 * @trace HLR-FCS-061, HLR-FCS-270, HLR-FCS-271, HLR-FCS-272, HLR-FCS-273, HLR-FCS-274
 */
static void pwr_faults(fcs_p2_t *p2, const msg_fcs_status_t *s, azos_u8 lane)
{
    static const azos_u8 k_ps[HAL_LANES] = { PS_POWER, PS_POWER_B, PS_POWER_C };
    azos_u8 j;
    for (j = 0u; j < HAL_LANES; j++) {
        azos_u8 bit = (azos_u8)(1u << j);
        azos_bool away = (s->pwr_away & bit) != 0u;
        azos_bool low = ((s->bus_fresh & bit) != 0u) && !away && (s->bus_lane[j] < HLT_BUS_LOW_V);
        FCS_FAULT_IF(p2, FLT_POWER_LOW, j, persist(p2, k_ps[j], low));
        FCS_FAULT_IF(p2, FLT_PWR_LANE_AWAY, j, away);
        FCS_FAULT_IF(p2, FLT_PWR_REJOIN_LIMIT, j, s->pwr_rejoins[j] >= PWR_REJOIN_MAX);
        if (s->pwr_rejoins[j] != p2->pwr_rejoin_seen[j]) {
            p2->pwr_rejoin_seen[j] = s->pwr_rejoins[j];
            FCS_FAULT_EVENT(p2, FLT_PWR_REJOIN, j);
        }
    }
    FCS_FAULT_IF(p2, FLT_PWR_SHUTDOWN, lane, s->pwr_state == (azos_u8)FCS_PWR_DOWN);
    if (s->pwr_interrupts != p2->pwr_int_seen) {
        p2->pwr_int_seen = s->pwr_interrupts;
        FCS_FAULT_EVENT(p2, FLT_PWR_INTERRUPT,
                        (s->pwr_last_frames < AZOS_U8_MAX) ? (azos_u8)s->pwr_last_frames : (azos_u8)AZOS_U8_MAX);
    }
}

/**
 * @brief Rotor brake misuse monitors.
 *
 * @llr LLR-FCS-HLT-408 rbrk_faults shall, with the voted rotor brake lever applied, report FLT_RBRK_START for each engine whose switch is not OFF while it is OFF, FLT_RBRK_ENG_RUN for each engine starting, running or relighting once any is for HLT_PERSIST_RBRK, and FLT_RBRK_NR_HIGH when the rotor speed is above HLT_RBRK_NR_MAX or the aircraft is airborne for HLT_PERSIST_RBRK.
 * @trace HLR-FCS-408
 */
static void rbrk_faults(fcs_p2_t *p2, const msg_fcs_status_t *s)
{
    azos_bool on = s->rbrk_sw;
    azos_bool run[HAL_ENGINES];
    azos_bool any = false;
    azos_bool eng_conf;
    azos_u8 e;
    for (e = 0u; e < HAL_ENGINES; e++) {
        azos_u8 st = p2->eng.state[e];
        run[e] = p2->eng_ok && (st >= (azos_u8)ENG_CRANK) && (st <= (azos_u8)ENG_RELIGHT);
        any = any || run[e];
    }
    eng_conf = persist(p2, PS_RBRK_ENG, on && any);
    for (e = 0u; e < HAL_ENGINES; e++) {
        FCS_FAULT_IF(p2, FLT_RBRK_START, e,
                     on && p2->eng_ok && (s->eng_sw[e] != HAL_ENG_SW_OFF) && (p2->eng.state[e] == (azos_u8)ENG_OFF));
        FCS_FAULT_IF(p2, FLT_RBRK_ENG_RUN, e, eng_conf && run[e]);
    }
    FCS_FAULT_IF(p2, FLT_RBRK_NR_HIGH, 0u,
                 persist(p2, PS_RBRK_NR, on && ((s->nr > HLT_RBRK_NR_MAX) || !s->on_ground)));
}

/**
 * @brief Continuous BIT process (80 Hz, alternate minor frames).
 *
 * @llr LLR-FCS-HLT-008 CBIT shall read the engine status port and, with FCS status available,
 *      set the sensor faults (latched miscompare, per group and lane), the
 *      input faults (latched input miscompare, per input and lane), the
 *      CCDL link faults (triplex only), the voted-out lane faults, and this lane's wrap-around
 *      and miscompare faults.
 * @llr LLR-FCS-HLT-101 With FCS status available, CBIT shall set FLT_SENSOR_INVALID per group
 *      and lane while the status reports the lane's group invalid for its persistence time, and
 *      report the conditioning and navigation detections with fcs_cond_cbit.
 * @llr LLR-FCS-HLT-009 With servo positions valid, a lane engaged, hydraulic pressure available
 *      and neither rigging nor IBIT active, a servo tracking error above HLT_ACT_TRACK_ERR for 0.5 s
 *      shall set the actuator fault of that servo.
 * @llr LLR-FCS-HLT-811 With FCS status available, FLT_BACKUP_ACTIVE (detail: this lane) shall be
 *      set while an own MCE channel is in backup mode, and FLT_BACKUP_UNAVAIL (detail: this lane)
 *      when for HLT_PERSIST_BACKUP (1 s) the own channels have a fresh status, none hears the
 *      backup control unit and none is in backup mode.
 * @llr LLR-FCS-HLT-010 With the rotor above HLT_HYD_DRIVEN_NR, a hydraulic system below
 *      HLT_HYD_LOW_BAR for 0.2 s shall set its fault. The lane power faults shall be reported by
 *      pwr_faults and the electrical power system faults by fcs_elec_cbit.
 * @llr LLR-FCS-HLT-011 Airborne, rotor speed for 0.5 s below HLT_NR_LOW while an engine delivers
 *      power (FLY or OEI) or the engine status is not available, or below HLT_NR_LOW_OFF while no
 *      engine delivers power, shall set the rotor-low fault; rotor speed above HLT_NR_HIGH for
 *      0.2 s shall set the rotor-high fault.
 * @llr LLR-FCS-HLT-012 The sensed law DEGRADED or DIRECT shall set the matching law fault.
 * @llr LLR-FCS-HLT-013 With engine status available, the engine failure, start abort,
 *      over-temperature, over-torque and N1 exceedance indications shall set the matching
 *      engine faults.
 * @llr LLR-FCS-HLT-021 With FCS status available, the tactile cue fault bits CUE_FLT_WRITE,
 *      CUE_FLT_ENG and CUE_FLT_NAV shall set the faults FLT_CUE_WRITE, FLT_CUE_ENG_DATA and
 *      FLT_CUE_NAV_DATA of this lane.
 * @llr LLR-FCS-HLT-502 With engine status available, CBIT shall report the drive-train, engine
 *      oil and fuel detections as faults (LLR-FCS-HLT-501).
 * @llr LLR-FCS-HLT-601 With FCS status available, CBIT shall set the actuator and MCE channel
 *      faults of fcs_act_cbit.
 * @llr LLR-FCS-HLT-603 With FCS status available, CBIT shall report the flight-management faults
 *      (fms_faults) and the CCDL message rejections (ccdl_faults).
 * @llr LLR-FCS-HLT-840 With FCS status available, CBIT shall report the lane monitor faults
 *      (mon_faults) and the read-back of this lane's engage relay (relay_faults).
 * @llr LLR-FCS-HLT-409 With FCS status available, CBIT shall report the rotor brake misuse faults (rbrk_faults).
 * @trace HLR-FCS-408, HLR-FCS-061, HLR-FCS-063, HLR-FCS-103, HLR-FCS-112, HLR-FCS-166, HLR-FCS-179, HLR-FCS-197,
 *        HLR-FCS-211, HLR-FCS-213, HLR-FCS-270, HLR-FCS-275, HLR-FCS-279, HLR-FCS-280, HLR-FCS-330,
 *        HLR-FCS-331, HLR-FCS-337
 */
void fcs_proc_cbit(void *arg)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_p2_t *p2 = &l->p2;
    const msg_fcs_status_t *s = &p2->fcs;
    azos_u8 g;
    azos_u8 j;
    azos_u8 a;

    p2->eng_ok = (azos_sampling_read(l->os, PORT_ENG_STATUS, &p2->eng, (azos_u16)sizeof(p2->eng),
                                     NULL, NULL) == AZOS_OK);
    if (p2->fcs_ok) {
        azos_f32 hyd_max = (s->hyd[0] > s->hyd[1]) ? s->hyd[0] : s->hyd[1];
        azos_bool driven = (s->nr > HLT_HYD_DRIVEN_NR);
        azos_bool power_off = p2->eng_ok &&
                              (p2->eng.state[0] != (azos_u8)ENG_FLY) && (p2->eng.state[0] != (azos_u8)ENG_OEI) &&
                              (p2->eng.state[1] != (azos_u8)ENG_FLY) && (p2->eng.state[1] != (azos_u8)ENG_OEI);
        azos_f32 nr_low = power_off ? HLT_NR_LOW_OFF : HLT_NR_LOW;
        for (g = 0u; g < (azos_u8)SG_COUNT; g++) {
            for (j = 0u; j < HAL_LANES; j++) {
                azos_u8 bit = (azos_u8)(1u << j);
                FCS_FAULT_IF(p2, FLT_SENSOR, (azos_u8)((g * HLT_GROUP_DETAIL) + j), (s->sens_failed[g] & bit) != 0u);
                FCS_FAULT_IF(p2, FLT_SENSOR_INVALID, (azos_u8)((g * HLT_GROUP_DETAIL) + j),
                              (s->sens_invalid[g] & bit) != 0u);
            }
        }
        for (g = 0u; g < (azos_u8)IN_COUNT; g++) {
            for (j = 0u; j < HAL_LANES; j++) {
                FCS_FAULT_IF(p2, FLT_INPUT, (azos_u8)((g * HLT_GROUP_DETAIL) + j),
                              (s->in_failed[g] & (azos_u8)(1u << j)) != 0u);
            }
        }
        for (j = 0u; j < HAL_LANES; j++) {
            azos_u8 bit = (azos_u8)(1u << j);
            if (!l->simplex && (j != l->lane)) {
                FCS_FAULT_IF(p2, FLT_CCDL_LINK, j, (s->ccdl_ok & bit) == 0u);
            }
            FCS_FAULT_IF(p2, FLT_LANE_VOTED_OUT, j, (s->voted_out & bit) != 0u);
        }
        FCS_FAULT_IF(p2, FLT_LANE_WRAP, l->lane, s->own_wrap_fault);
        FCS_FAULT_IF(p2, FLT_LANE_MISCOMPARE, l->lane, s->own_miscompare);
        fcs_cond_cbit(p2, s, l->lane);
        for (a = 0u; a < HAL_ACTS; a++) {
            azos_bool watch = s->lvdt_ok && (s->engaged != 0u) && (hyd_max > HLT_HYD_LOW_BAR) &&
                         !p2->rig_active && !p2->ibit_drive;
            azos_bool bad = persist(p2, (azos_u8)(PS_ACT0 + a), watch && (fcs_absf(s->act_err[a]) > HLT_ACT_TRACK_ERR));
            FCS_FAULT_IF(p2, FLT_ACT_TRACK, a, bad);
        }
        FCS_FAULT_IF(p2, FLT_HYD_LOW, 0u, persist(p2, PS_HYD1, driven && (s->hyd[0] < HLT_HYD_LOW_BAR)));
        FCS_FAULT_IF(p2, FLT_HYD_LOW, 1u, persist(p2, PS_HYD2, driven && (s->hyd[1] < HLT_HYD_LOW_BAR)));
        pwr_faults(p2, s, l->lane);
        mon_faults(p2);
        relay_faults(l, p2);
        FCS_FAULT_IF(p2, FLT_BACKUP_ACTIVE, l->lane, s->backup_active);
        FCS_FAULT_IF(p2, FLT_BACKUP_UNAVAIL, l->lane,
                     persist(p2, PS_BACKUP_LINK, s->backup_known && !s->backup_link && !s->backup_active));
        FCS_FAULT_IF(p2, FLT_NR_LOW, 0u, persist(p2, PS_NR_LOW, !s->on_ground && (s->nr < nr_low)));
        FCS_FAULT_IF(p2, FLT_NR_HIGH, 0u, persist(p2, PS_NR_HIGH, s->nr > HLT_NR_HIGH));
        FCS_FAULT_IF(p2, FLT_LAW_DEGRADED, 0u, s->law == (azos_u8)LAW_DEGRADED);
        FCS_FAULT_IF(p2, FLT_LAW_DIRECT, 0u, s->law == (azos_u8)LAW_DIRECT);
        FCS_FAULT_IF(p2, FLT_CUE_WRITE, l->lane, (s->cue_fault & CUE_FLT_WRITE) != 0u);
        FCS_FAULT_IF(p2, FLT_CUE_ENG_DATA, l->lane, (s->cue_fault & CUE_FLT_ENG) != 0u);
        FCS_FAULT_IF(p2, FLT_CUE_NAV_DATA, l->lane, (s->cue_fault & CUE_FLT_NAV) != 0u);
        fcs_act_cbit(l);
        fms_faults(p2, &s->fms);
        vis_faults(p2, &s->vis);
        fcs_tail_cbit(p2, s);
        ccdl_faults(p2, s);
        rbrk_faults(p2, s);
    }
    fcs_elec_cbit(l);
    if (p2->eng_ok) {
        for (j = 0u; j < HAL_ENGINES; j++) {
            FCS_FAULT_IF(p2, FLT_ENG_FAIL, j, p2->eng.failed[j]);
            FCS_FAULT_IF(p2, FLT_ENG_START_ABORT, j, p2->eng.abort[j]);
            FCS_FAULT_IF(p2, FLT_ENG_OVERTEMP, j, p2->eng.overtemp[j]);
            FCS_FAULT_IF(p2, FLT_ENG_OVERTORQUE, j, p2->eng.overtorque[j]);
            FCS_FAULT_IF(p2, FLT_ENG_N1_HIGH, j, p2->eng.n1_high[j]);
            FCS_FAULT_IF(p2, FLT_ENG_FLAMEOUT, j, p2->eng.relight[j]);
            FCS_FAULT_IF(p2, FLT_ECU_FUEL_REV, j, (p2->eng.ecu[j] & EUB_FUEL_REV) != 0u);
            FCS_FAULT_IF(p2, FLT_ECU_REV_FAIL, j, (p2->eng.ecu[j] & EUB_REV_FAIL) != 0u);
            FCS_FAULT_IF(p2, FLT_ECU_CHANNEL, j, (p2->eng.ecu[j] & EUB_CHANNEL) != 0u);
            FCS_FAULT_IF(p2, FLT_ECU_NO_LANE, j, (p2->eng.ecu[j] & EUB_NO_LANE) != 0u);
            FCS_FAULT_IF(p2, FLT_ECU_REV_UNTESTED, j, (p2->eng.ecu[j] & EUB_UNTESTED) != 0u);
        }
        fcs_dt_report_faults(p2, &p2->eng.dt);
    }
}

/**
 * @brief Operating-system health process (40 Hz, once per major frame).
 *
 * @llr LLR-FCS-HLT-020 The OS-health process shall run once per major frame and record the
 *      AZOS health-monitor events written since its last run as in LLR-FCS-HLT-007.
 * @trace HLR-FCS-061, HLR-AZOS-013
 */
void fcs_proc_os_health(void *arg)
{
    os_events((fcs_lane_t *)arg);
}

/**
 * @brief Add a crew alert when its condition holds.
 *
 * @llr LLR-FCS-CAS-002 cas_add shall append the message to the active list when the condition
 *      holds and fewer than FCS_CAS_MAX messages are listed.
 * @trace HLR-FCS-072
 */
static void cas_add(fcs_p2_t *p2, fcs_cas_t msg, azos_bool cond)
{
    if (cond && (p2->n_cas < FCS_CAS_MAX)) {
        p2->cas[p2->n_cas] = (azos_u8)msg;
        p2->n_cas++;
    }
}

/**
 * @brief Whether an engine state reported by P1 is a start phase.
 *
 * @llr LLR-FCS-CAS-004 eng_starting shall be true for the states CRANK, LIGHTOFF and ACCEL.
 * @trace HLR-FCS-072
 */
static azos_bool eng_starting(azos_u8 st)
{
    return (st == (azos_u8)ENG_CRANK) || (st == (azos_u8)ENG_LIGHTOFF) ||
           (st == (azos_u8)ENG_ACCEL);
}

/**
 * @brief Evaluate the crew-alerting conditions.
 *
 * @llr LLR-FCS-CAS-003 The crew alerts shall be evaluated each fault-management frame from the
 *      FCS status, the engine status and the active faults, with the conditions given in the
 *      CAS table of the SRS (HLR-FCS-072), and listed warnings first, then cautions, then
 *      advisories.
 * @llr LLR-FCS-CAS-601 The actuator alerts shall be set by fcs_act_cas.
 * @llr LLR-FCS-CAS-503 The drive-train, engine oil and fuel alerts shall be evaluated last
 *      (LLR-FCS-CAS-501, 502) from the engine status.
 * @llr LLR-FCS-CAS-603 FMS DISAGREE shall be on while FLT_FMS_DISAGREE is active.
 * @llr LLR-FCS-CAS-604 OBSTACLE shall be on while FLT_FMS_PROXIMITY is active, and FMS NO PATH
 *      while FLT_FMS_OBST_MISSING, FLT_FMS_PLAN_GOAL, FLT_FMS_NO_PATH or FLT_FMS_GA_BLOCKED is.
 * @llr LLR-FCS-CAS-812 BACKUP FCS shall be on while FLT_BACKUP_ACTIVE is active and BACKUP FCS FAIL
 *      while FLT_BACKUP_UNAVAIL is active.
 * @llr LLR-FCS-CAS-840 MON TRIP shall be on while FLT_MON_TRIP is active and MON FAIL while
 *      FLT_MON_FAIL is active.
 * @llr LLR-FCS-CAS-842 FMS GA STRAIGHT shall be on while FLT_FMS_GA_STRAIGHT is active.
 * @llr LLR-FCS-CAS-850 For each engine n (fault detail n - 1): ENG n FUEL REV shall be on while
 *      FLT_ECU_FUEL_REV is active, ENG n REV FAIL while FLT_ECU_REV_FAIL is, ENG n REV UNTESTED
 *      while FLT_ECU_REV_UNTESTED is, and ENG n ECU while FLT_ECU_CHANNEL is active, or
 *      FLT_ECU_NO_LANE is active and BACKUP FCS is not on.
 * @llr LLR-FCS-CAS-830 OBSTACLE AHEAD shall be on while FLT_VIS_AHEAD is active (its latch
 *      already covers an obstacle left out of the map, FLT_VIS_FULL), VISION FAIL while
 *      FLT_VIS_FAIL is, and LIDAR FAIL while FLT_VIS_LIDAR is and FLT_VIS_NO_REPORT is not
 *      (LLR-FCS-CAS-010: without a report VISION FAIL alone tells the crew).
 * @llr LLR-FCS-CAS-802 FCC POWER shall be on while FLT_POWER_LOW, FLT_PWR_SHUTDOWN or
 *      FLT_PWR_LANE_AWAY is active; the electrical power system alerts shall be set by
 *      fcs_elec_cas.
 * @llr LLR-FCS-CAS-241 FCS GND SPEED shall be on while FLT_LAW_GND_SPEED is active.
 * @llr LLR-FCS-CAS-242 TAIL ROTOR shall be on while FLT_TR_DRIVE_FAIL is active or the tail gearbox
 *      speed is confirmed low (LLR-FCS-CAS-501, DTS_TR_SPEED),
 *      HOVER UNAVAIL while FLT_TR_NO_HOVER is, and AUTOROT LAND while FLT_TR_AUTOROT is; DUAL ENG
 *      OUT shall not be shown while the flight computers command the engines to idle.
 * @llr LLR-FCS-CAS-352 HEIGHT INVALID shall be on while FLT_HGT_INVALID is active with any
 *      detail; FLT_RA_NO_TRACK shall raise no alert.
 * @llr LLR-FCS-CAS-408 ROTOR BRAKE shall be on while FLT_RBRK_START, FLT_RBRK_ENG_RUN or FLT_RBRK_NR_HIGH is active.
 * @trace HLR-FCS-408, HLR-FCS-072, HLR-FCS-073, HLR-FCS-164, HLR-FCS-180, HLR-FCS-181, HLR-FCS-213,
 *        HLR-FCS-147, HLR-FCS-148, HLR-FCS-149, HLR-FCS-241, HLR-FCS-270, HLR-FCS-277, HLR-FCS-232,
 *        HLR-FCS-235, HLR-FCS-279, HLR-FCS-280, HLR-FCS-307, HLR-FCS-308, HLR-FCS-330, HLR-FCS-331,
 *        HLR-FCS-342, HLR-FCS-352, HLR-FCS-361, HLR-FCS-363, HLR-FCS-402, HLR-FCS-403, HLR-FCS-404, HLR-FCS-405
 */
static void evaluate_cas(const fcs_lane_t *l, fcs_p2_t *p2, azos_bool cond[CAS_COUNT])
{
    const msg_fcs_status_t *s = &p2->fcs;
    const msg_eng_status_t *e = &p2->eng;
    azos_bool fly0 = (e->state[0] == (azos_u8)ENG_FLY) || (e->state[0] == (azos_u8)ENG_OEI);
    azos_bool fly1 = (e->state[1] == (azos_u8)ENG_FLY) || (e->state[1] == (azos_u8)ENG_OEI);
    azos_bool airborne = p2->fcs_ok && !s->on_ground;
    azos_bool booted = p2->fcs_ok && (s->phase != (azos_u8)PH_POWER_UP) && (s->phase != (azos_u8)PH_PBIT);
    azos_u8 j;

    (void)memset(cond, 0, sizeof(azos_bool) * (azos_size)CAS_COUNT);
    cond[CAS_ENG1_FAIL] = p2->eng_ok && (e->failed[0] || e->relight[0] ||
                                         (e->state[0] == (azos_u8)ENG_FAILED));
    cond[CAS_ENG2_FAIL] = p2->eng_ok && (e->failed[1] || e->relight[1] ||
                                         (e->state[1] == (azos_u8)ENG_FAILED));
    cond[CAS_ROTOR_LOW] = fault_active(p2, FLT_NR_LOW, FCS_DETAIL_ANY);
    cond[CAS_ROTOR_HIGH] = fault_active(p2, FLT_NR_HIGH, FCS_DETAIL_ANY);
    cond[CAS_FCS_DIRECT] = p2->fcs_ok && (s->law_active == (azos_u8)LAW_DIRECT);
    cond[CAS_DUAL_ENG_OUT] = airborne && p2->eng_ok && !fly0 && !fly1 && ((s->tail & TLB_IDLE) == 0u);
    cond[CAS_FCS_DEGRADED] = p2->fcs_ok && (s->law_active == (azos_u8)LAW_DEGRADED);
    for (j = 0u; j < HAL_LANES; j++) {
        azos_u8 bit = (azos_u8)(1u << j);
        azos_bool show = booted && (!l->simplex || (j == l->lane)) &&
                    (((s->engaged & bit) == 0u) || ((s->voted_out & bit) != 0u) ||
                     ((s->ccdl_ok & bit) == 0u));
        cond[CAS_LANE_A + j] = show;
    }
    cond[CAS_HYD1] = fault_active(p2, FLT_HYD_LOW, 0u);
    cond[CAS_HYD2] = fault_active(p2, FLT_HYD_LOW, 1u);
    cond[CAS_OEI] = p2->eng_ok && e->oei;
    cond[CAS_ENG1_OVERTEMP] = fault_active(p2, FLT_ENG_OVERTEMP, 0u);
    cond[CAS_ENG2_OVERTEMP] = fault_active(p2, FLT_ENG_OVERTEMP, 1u);
    cond[CAS_ENG1_OVERTQ] = fault_active(p2, FLT_ENG_OVERTORQUE, 0u);
    cond[CAS_ENG2_OVERTQ] = fault_active(p2, FLT_ENG_OVERTORQUE, 1u);
    cond[CAS_ACT_FAIL] = fault_active(p2, FLT_ACT_TRACK, FCS_DETAIL_ANY);
    cond[CAS_AHRS_FAIL] = p2->fcs_ok && !s->group_ok[SG_AHRS];
    cond[CAS_IMU_FAIL] = p2->fcs_ok && !s->group_ok[SG_IMU];
    cond[CAS_ENG1_START_ABORT] = p2->eng_ok && e->abort[0];
    cond[CAS_ENG2_START_ABORT] = p2->eng_ok && e->abort[1];
    cond[CAS_POWER] = fault_active(p2, FLT_POWER_LOW, FCS_DETAIL_ANY) ||
                      fault_active(p2, FLT_PWR_SHUTDOWN, FCS_DETAIL_ANY) ||
                      fault_active(p2, FLT_PWR_LANE_AWAY, FCS_DETAIL_ANY);
    cond[CAS_GNSS_FAIL] = p2->fcs_ok && !s->group_ok[SG_GNSS];
    cond[CAS_RADALT_FAIL] = p2->fcs_ok && !s->group_ok[SG_RADALT];
    cond[CAS_AIR_FAIL] = p2->fcs_ok && !s->group_ok[SG_AIR];
    if (p2->fcs_ok) {
        azos_u8 g;
        for (g = 0u; g < (azos_u8)SG_COUNT; g++) {
            if (s->group_ok[g] && ((s->sens_failed[g] | s->sens_invalid[g]) != 0u)) {
                cond[CAS_SENSOR_DEGRADED] = true;
            }
        }
        for (g = 0u; g < (azos_u8)IN_COUNT; g++) {
            if (s->in_failed[g] != 0u) {
                cond[CAS_SENSOR_DEGRADED] = true;
            }
        }
    }
    cond[CAS_MAINT_MODE] = p2->maint;
    cond[CAS_IBIT] = (p2->ibit == BIT_RUNNING);
    cond[CAS_ENG1_START] = p2->eng_ok && eng_starting(e->state[0]);
    cond[CAS_ENG2_START] = p2->eng_ok && eng_starting(e->state[1]);
    cond[CAS_ENG1_RELIGHT] = p2->eng_ok && e->relight[0];
    cond[CAS_ENG2_RELIGHT] = p2->eng_ok && e->relight[1];
    cond[CAS_AP_DISC] = p2->fcs_ok && s->ap_disc;
    cond[CAS_FCC_FAULT_LOGGED] = p2->fcs_ok && s->on_ground && !p2->maint && (p2->log_count > 0u) &&
                                 (p2->n_faults > 0u);
    cond[CAS_FMS_DISAGREE] = fault_active(p2, FLT_FMS_DISAGREE, FCS_DETAIL_ANY);
    cond[CAS_OBSTACLE] = fault_active(p2, FLT_FMS_PROXIMITY, FCS_DETAIL_ANY);
    cond[CAS_FMS_NO_PATH] = fault_active(p2, FLT_FMS_OBST_MISSING, FCS_DETAIL_ANY) ||
                            fault_active(p2, FLT_FMS_PLAN_GOAL, FCS_DETAIL_ANY) ||
                            fault_active(p2, FLT_FMS_NO_PATH, FCS_DETAIL_ANY) ||
                            fault_active(p2, FLT_FMS_GA_BLOCKED, FCS_DETAIL_ANY);
    cond[CAS_FCS_GND_SPEED] = fault_active(p2, FLT_LAW_GND_SPEED, FCS_DETAIL_ANY);
    cond[CAS_BELOW_MSA] = fault_active(p2, FLT_FMS_BELOW_MSA, FCS_DETAIL_ANY);
    cond[CAS_HOVER_UNAVAIL] = fault_active(p2, FLT_TR_NO_HOVER, FCS_DETAIL_ANY);
    cond[CAS_AUTOROT_LAND] = fault_active(p2, FLT_TR_AUTOROT, FCS_DETAIL_ANY);
    cond[CAS_DEST_FUEL] = fault_active(p2, FLT_FMS_FUEL_DEST, FCS_DETAIL_ANY);
    fcs_act_cas(l, cond);
    fcs_dt_cas(&e->dt, p2->eng_ok, cond);
    fcs_elec_cas(p2, cond);
    if (fault_active(p2, FLT_TR_DRIVE_FAIL, FCS_DETAIL_ANY)) {
        cond[CAS_TAIL_ROTOR] = true; /* also set by the speed monitor alone (fcs_dt_cas) */
    }
    cond[CAS_BACKUP_FCS] = fault_active(p2, FLT_BACKUP_ACTIVE, FCS_DETAIL_ANY);
    cond[CAS_BACKUP_FAIL] = fault_active(p2, FLT_BACKUP_UNAVAIL, FCS_DETAIL_ANY);
    cond[CAS_MON_TRIP] = fault_active(p2, FLT_MON_TRIP, FCS_DETAIL_ANY);
    cond[CAS_MON_FAIL] = fault_active(p2, FLT_MON_FAIL, FCS_DETAIL_ANY);
    cond[CAS_FMS_GA_STRAIGHT] = fault_active(p2, FLT_FMS_GA_STRAIGHT, FCS_DETAIL_ANY);
    for (j = 0u; j < HAL_ENGINES; j++) {
        /* "no lane heard" is folded into BACKUP FCS: its cause is already announced */
        azos_bool no_lane = fault_active(p2, FLT_ECU_NO_LANE, j) && !cond[CAS_BACKUP_FCS];
        cond[(azos_u8)CAS_ENG1_FUEL_REV + j] = fault_active(p2, FLT_ECU_FUEL_REV, j);
        cond[(azos_u8)CAS_ENG1_REV_FAIL + j] = fault_active(p2, FLT_ECU_REV_FAIL, j);
        cond[(azos_u8)CAS_ENG1_ECU + j] = fault_active(p2, FLT_ECU_CHANNEL, j) || no_lane;
        cond[(azos_u8)CAS_ENG1_REV_UNTESTED + j] = fault_active(p2, FLT_ECU_REV_UNTESTED, j);
    }
    cond[CAS_OBST_AHEAD] = fault_active(p2, FLT_VIS_AHEAD, FCS_DETAIL_ANY);
    cond[CAS_VISION_FAIL] = fault_active(p2, FLT_VIS_FAIL, FCS_DETAIL_ANY);
    cond[CAS_HGT_INVALID] = fault_active(p2, FLT_HGT_INVALID, FCS_DETAIL_ANY);
    cond[CAS_LIDAR_FAIL] = fault_active(p2, FLT_VIS_LIDAR, FCS_DETAIL_ANY) && !fault_active(p2, FLT_VIS_NO_REPORT, FCS_DETAIL_ANY);
    cond[CAS_ROTOR_BRAKE] = fault_active(p2, FLT_RBRK_START, FCS_DETAIL_ANY) ||
                            fault_active(p2, FLT_RBRK_ENG_RUN, FCS_DETAIL_ANY) ||
                            fault_active(p2, FLT_RBRK_NR_HIGH, FCS_DETAIL_ANY);
}

/**
 * @brief Whether a crew alert is inhibited now (HLR-FCS-073).
 *
 * @llr LLR-FCS-CAS-010 cas_inhibited shall be true for a lane alert during POWER_UP and PBIT or
 *      without FCS status, and for another lane's alert in simplex operation; for DUAL ENG OUT on
 *      the ground or without FCS status; for FCC FAULT LOGGED in flight, in maintenance mode or
 *      without FCS status; for LIDAR FAIL while FLT_VIS_NO_REPORT is active (no report of the
 *      vision computer is voted: the lidar's state is not known and VISION FAIL tells the crew);
 *      and false otherwise.
 * @trace HLR-FCS-073, HLR-FCS-363
 */
static azos_bool cas_inhibited(const fcs_lane_t *l, const fcs_p2_t *p2, azos_u8 c)
{
    const msg_fcs_status_t *s = &p2->fcs;
    azos_bool booted = p2->fcs_ok && (s->phase != (azos_u8)PH_POWER_UP) && (s->phase != (azos_u8)PH_PBIT);
    azos_bool inh = AZOS_FALSE;
    if ((c >= (azos_u8)CAS_LANE_A) && (c < ((azos_u8)CAS_LANE_A + HAL_LANES))) {
        inh = !booted || (l->simplex && ((azos_u8)(c - (azos_u8)CAS_LANE_A) != l->lane));
    } else if (c == (azos_u8)CAS_DUAL_ENG_OUT) {
        inh = !p2->fcs_ok || s->on_ground;
    } else if (c == (azos_u8)CAS_FCC_FAULT_LOGGED) {
        inh = !p2->fcs_ok || !s->on_ground || p2->maint;
    } else if (c == (azos_u8)CAS_LIDAR_FAIL) {
        inh = fault_active(p2, FLT_VIS_NO_REPORT, FCS_DETAIL_ANY);
    } else {
        /* no inhibition */
    }
    return inh;
}

/**
 * @brief The crew alert that replaces an alert when it comes on, or CAS_COUNT for none.
 *
 * @llr LLR-FCS-CAS-011 cas_replaced_by shall give, for an actuator's DEGRADED alert, the FAIL
 *      alert of the same actuator; for FCS DEGRADED, FCS DIRECT; for FCS DIRECT, FCS DEGRADED;
 *      and CAS_COUNT for every other alert.
 * @trace HLR-FCS-336
 */
static azos_u8 cas_replaced_by(azos_u8 c)
{
    azos_u8 r = (azos_u8)CAS_COUNT;
    if ((c >= (azos_u8)CAS_ACT_FWD_DEG) && (c < ((azos_u8)CAS_ACT_FWD_DEG + HAL_ACTS))) {
        r = (azos_u8)((azos_u8)CAS_ACT_FWD_FAIL + (azos_u8)(c - (azos_u8)CAS_ACT_FWD_DEG));
    } else if (c == (azos_u8)CAS_FCS_DEGRADED) {
        r = (azos_u8)CAS_FCS_DIRECT;
    } else if (c == (azos_u8)CAS_FCS_DIRECT) {
        r = (azos_u8)CAS_FCS_DEGRADED;
    } else {
        /* replaced by none */
    }
    return r;
}

/**
 * @brief Off-delay of the crew alerts.
 *
 * @llr LLR-FCS-CAS-009 A crew alert whose condition is true shall start its hold at CAS_OFF_DELAY
 *      runs. An alert whose condition is false while its hold is not zero, it is not inhibited
 *      (LLR-FCS-CAS-010) and the alert that replaces it (LLR-FCS-CAS-011) has a false condition
 *      shall be taken as true for this run and its hold counted down; otherwise it shall lose
 *      its hold at once. So an alert goes out CAS_OFF_DELAY runs after its condition clears, a
 *      condition back within them continues the alert without a new annunciation, and an alert
 *      replaced by another goes at once.
 * @trace HLR-FCS-336
 */
static void cas_hold(const fcs_lane_t *l, fcs_p2_t *p2, azos_bool cond[CAS_COUNT])
{
    azos_bool raw[CAS_COUNT];
    azos_u8 c;
    (void)memcpy(raw, cond, sizeof(raw));
    for (c = 0u; c < (azos_u8)CAS_COUNT; c++) {
        azos_u8 r = cas_replaced_by(c);
        azos_bool gone = cas_inhibited(l, p2, c) || ((r < (azos_u8)CAS_COUNT) && raw[r]);
        if (raw[c]) {
            p2->cas_hold[c] = (azos_u8)CAS_OFF_DELAY;
        } else if ((p2->cas_hold[c] > 0u) && !gone) {
            p2->cas_hold[c]--;
            cond[c] = AZOS_TRUE;
        } else {
            p2->cas_hold[c] = 0u;
        }
    }
}

/**
 * @brief Master warning and caution, acknowledgement and aural alert.
 *
 * @llr LLR-FCS-CAS-005 A pending acknowledgement of the warnings (cautions) shall mark every
 *      warning (caution) acknowledged and be cleared, before new alerts are taken.
 * @llr LLR-FCS-CAS-006 A warning or caution whose condition has become true since the last frame
 *      shall be unacknowledged; an alert whose condition is false shall be acknowledged.
 * @llr LLR-FCS-CAS-007 MASTER WARNING (MASTER CAUTION) shall be on while any warning (caution)
 *      is unacknowledged; the aural alert shall be the first unacknowledged warning in the order
 *      of the CAS table, as its message number + 1, or 0 when there is none.
 * @llr LLR-FCS-CAS-008 The annunciator outputs shall be written through the HAL every
 *      fault-management frame, independently of the display path through P3.
 * @trace HLR-FCS-074, HLR-HAL-008
 */
static void cas_alerting(const fcs_lane_t *l, fcs_p2_t *p2, const azos_bool cond[CAS_COUNT])
{
    const fcs_cas_def_t *tab = fcs_cas_table();
    azos_u8 c;

    for (c = 0u; c < (azos_u8)CAS_COUNT; c++) {
        if ((p2->ack_warn && (tab[c].level == CAS_WARNING)) ||
            (p2->ack_caut && (tab[c].level == CAS_CAUTION))) {
            p2->cas_unack[c] = false;
        }
    }
    p2->ack_warn = false;
    p2->ack_caut = false;
    (void)memset(&p2->annunc, 0, sizeof(p2->annunc));
    for (c = 0u; c < (azos_u8)CAS_COUNT; c++) {
        if (!cond[c]) {
            p2->cas_unack[c] = false;
        } else if (!p2->cas_on[c] && (tab[c].level >= CAS_CAUTION)) {
            p2->cas_unack[c] = true;
        } else {
            /* unchanged */
        }
        p2->cas_on[c] = cond[c];
        if (p2->cas_unack[c]) {
            if (tab[c].level == CAS_WARNING) {
                p2->annunc.master_warning = true;
                if (p2->annunc.aural == 0u) {
                    p2->annunc.aural = (azos_u8)(c + 1u);
                }
            } else {
                p2->annunc.master_caution = true;
            }
        }
    }
    (void)l->hal->ops->annunc_write(l->hal->ctx, &p2->annunc);
}

/**
 * @brief Fault-management process (80 Hz, alternate minor frames).
 *
 * @llr LLR-FCS-HLT-014 The fault-management process shall list the active crew alerts by level
 *      (LLR-FCS-CAS-003), after their off-delay (LLR-FCS-CAS-009), and update the master warning,
 *      master caution and aural alert (LLR-FCS-CAS-005 to 008).
 * @llr LLR-FCS-HLT-015 The lane health shall be FAILED when the power-up BIT failed or this
 *      lane's state is FAILED, DEGRADED when any tracked fault is active, and OK otherwise.
 * @llr LLR-FCS-HLT-016 The process shall write at most one queued fault record to the fault log
 *      and publish the health telemetry, with the unacknowledged alerts, the master lamps and the
 *      aural alert.
 * @llr LLR-FCS-HLT-410 The health telemetry shall carry the voted rotor brake lever (0 without FCS status).
 * @trace HLR-FCS-061, HLR-FCS-062, HLR-FCS-072, HLR-FCS-074, HLR-FCS-090, HLR-FCS-336, HLR-FCS-407
 */
void fcs_proc_faults(void *arg)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_p2_t *p2 = &l->p2;
    const fcs_cas_def_t *tab = fcs_cas_table();
    azos_bool cond[CAS_COUNT];
    msg_tlm_health_t t;
    azos_u8 lvl;
    azos_u8 c;
    azos_u8 i;
    azos_u16 active = 0u;

    evaluate_cas(l, p2, cond);
    cas_hold(l, p2, cond);
    p2->n_cas = 0u;
    for (lvl = (azos_u8)CAS_WARNING; lvl >= (azos_u8)CAS_ADVISORY; lvl--) {
        for (c = 0u; c < (azos_u8)CAS_COUNT; c++) {
            if ((azos_u8)tab[c].level == lvl) {
                cas_add(p2, (fcs_cas_t)c, cond[c]);
            }
        }
    }
    cas_alerting(l, p2, cond);
    for (i = 0u; i < p2->n_faults; i++) {
        if (p2->faults[i].active) {
            active++;
        }
    }
    if ((p2->pbit == BIT_FAIL) ||
        (p2->fcs_ok && (p2->fcs.lane_states[l->lane] == (azos_u8)LS_FAILED))) {
        p2->health = HEALTH_FAILED;
    } else if (active > 0u) {
        p2->health = HEALTH_DEGRADED;
    } else {
        p2->health = HEALTH_OK;
    }
    (void)fcs_log_write_pending(l);

    (void)memset(&t, 0, sizeof(t));
    t.n_cas = p2->n_cas;
    for (i = 0u; i < p2->n_cas; i++) {
        t.cas[i] = p2->cas[i];
        if (p2->cas_unack[p2->cas[i]]) {
            t.cas_unack = (azos_u16)(t.cas_unack | (azos_u16)(1u << i));
        }
    }
    t.master_warning = p2->annunc.master_warning ? 1u : 0u;
    t.master_caution = p2->annunc.master_caution ? 1u : 0u;
    t.aural = p2->annunc.aural;
    t.rbrk = (p2->fcs_ok && p2->fcs.rbrk_sw) ? 1u : 0u;
    fcs_elec_tlm(&p2->elec, &t.elec);
    t.pbit = (azos_u8)p2->pbit;
    t.ibit = (azos_u8)p2->ibit;
    t.ibit_progress = p2->ibit_progress;
    t.maint_active = p2->maint ? 1u : 0u;
    t.rig_act = p2->rig_active ? p2->rig_act : MNT_RIG_NONE;
    t.rig_pos = p2->rig_pos;
    t.health = (azos_u8)p2->health;
    t.faults_logged = p2->log_count;
    t.faults_active = active;
    (void)azos_sampling_write(l->os, PORT_TLM_HEALTH, &t, (azos_u16)sizeof(t));
}

/**
 * @brief Read one word of the background test region.
 *
 * @llr LLR-FCS-HLT-017 scrub_read shall return the given word of the lane's test region.
 * @trace HLR-FCS-063
 */
static azos_u32 scrub_read(void *ctx, azos_u32 index)
{
    const azos_u32 *w = (const azos_u32 *)ctx;
    return w[index];
}

/**
 * @brief Write one word of the background test region.
 *
 * @llr LLR-FCS-HLT-018 scrub_write shall write the given word of the lane's test region.
 * @trace HLR-FCS-063
 */
static void scrub_write(void *ctx, azos_u32 index, azos_u32 value)
{
    azos_u32 *w = (azos_u32 *)ctx;
    w[index] = value;
}

/**
 * @brief Background health checks (slack time of P2).
 *
 * @llr LLR-FCS-HLT-019 Each slack step shall alternately run the March C- test over the lane's
 *      background test region and the AZOS configuration CRC check; a RAM test failure shall be
 *      reported to the AZOS health monitor as a hardware error (the configuration check reports
 *      its own error). The step shall return false (no more work in this window).
 * @trace HLR-FCS-063, HLR-AZOS-016
 */
azos_bool fcs_slack_health(void *arg)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_p2_t *p2 = &l->p2;
    if (p2->slack_phase == 0u) {
        azos_mem_access_t m = { scrub_read, scrub_write, NULL };
        azos_s32 r;
        m.ctx = p2->scrub;
        r = azos_ram_test(&m, HLT_SCRUB_WORDS);
        if (r != -1) {
            azos_hm_report(l->os, AZOS_ERR_HARDWARE, (azos_u32)r);
        }
        p2->slack_phase = 1u;
    } else {
        (void)azos_config_check(l->os);
        p2->slack_phase = 0u;
    }
    return false;
}
