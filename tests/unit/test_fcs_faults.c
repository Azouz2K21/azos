/**
 * @file test_fcs_faults.c
 * @brief Unit tests of the FCS fault record (apps/fcs/include/fcs_fault_log.h): the fields of the
 *        AZOS fault record, the logging policy (first detection, first clear, no record every
 *        frame), one-shot events, the full fault table, the legacy wrapper fcs_fault_set and the
 *        records of a real detection point in the closed loop of the simulator.
 */
#include <stdio.h>
#include <string.h>

#include "fcs_drivetrain.h"
#include "fcs_fault_log.h"
#include "fcs_internal.h"
#include "fcs_health_params.h"
#include "fcs_maint_params.h"
#include "ut.h"
#include "world.h"

#define AZOS_FILE_ID AZOS_FILE_TEST_FCS_FAULTS

/**
 * Detail of the OS budget event that t_record_event_full_legacy raises itself. A real budget
 * overrun carries the number of the process that overran (0 to PROC_COUNT - 1). The execution
 * clock of the host port is the processor time of the simulator's thread, so on a loaded host a
 * process can really overrun its budget while boot() runs the lanes; P2 then already holds
 * FLT_OS_BUDGET with that process as detail, and an event of the test with the same detail would
 * not be the first of the power-up (seen with 7, the engine process and its 500 us budget). No
 * process has this number.
 */
#define EVENT_DETAIL 200u
AZOS_STATIC_ASSERT((EVENT_DETAIL >= (unsigned)PROC_COUNT) && (EVENT_DETAIL >= (unsigned)AZOS_MAX_PROCESSES) &&
                   (EVENT_DETAIL <= (unsigned)AZOS_U8_MAX), event_detail_is_no_process);

static world_t W;

/** Run the simulator for s seconds. */
static void run(double s)
{
    uint64_t n = (uint64_t)(s * WORLD_STEPS_PER_S + 0.5);
    while (n-- > 0u) {
        world_step(&W);
    }
}

/** Start the simulator on the ground and let the lanes boot. */
static void boot(void)
{
    world_init(&W, "");
    run(2.0);
}

/** Number of FCS codes in the active-fault table of AZOS. */
static unsigned fcs_codes_active(const azos_t *os)
{
    unsigned n = 0u;
    azos_u8 i;
    for (i = 0u; i < (azos_u8)AZOS_FAULT_ACTIVE_MAX; i++) {
        azos_fault_active_t a;
        if ((azos_fault_active_read(os, i, &a) == AZOS_OK) && a.active &&
            (a.code >= AZOS_FAULT_APP_FIRST)) {
            n++;
        }
    }
    return n;
}

/** Records of an AZOS code and detail held in the RAM log of AZOS; the newest in *out. */
static unsigned records_of(const azos_t *os, azos_u16 code, azos_s32 detail, azos_fault_record_t *out)
{
    unsigned n = 0u;
    azos_fault_status_t st;
    azos_u32 age;
    (void)azos_fault_status(os, &st);
    for (age = st.held; age > 0u; age--) {
        azos_fault_record_t r;
        if ((azos_fault_read(os, age - 1u, &r) == AZOS_OK) && (r.code == code) &&
            (r.detail == detail)) {
            n++;
            if (out != NULL) {
                *out = r;
            }
        }
    }
    return n;
}

/** Tracked fault of the P2 table, or NULL. */
static const fcs_fault_entry_t *entry(const fcs_p2_t *p2, fcs_fault_t code, azos_u8 detail)
{
    const fcs_fault_entry_t *f = NULL;
    azos_u8 i;
    for (i = 0u; i < p2->n_faults; i++) {
        if ((p2->faults[i].code == (azos_u16)code) && (p2->faults[i].detail == detail)) {
            f = &p2->faults[i];
        }
    }
    return f;
}

/* The catalogue given to AZOS and the eight fields of a record.
 * @verifies HLR-FCS-215 HLR-AZOS-055 LLR-FCS-HLT-003 LLR-FCS-HLT-701 LLR-FCS-HLT-702 LLR-FCS-HLT-712
 *           LLR-FCS-HLT-703 LLR-FCS-HLT-704 LLR-FCS-HLT-705 LLR-FCS-HLT-706 LLR-FCS-LAN-701 */
static void t_record_fields(void)
{
    azos_t *os;
    fcs_p2_t *p2;
    const azos_fault_def_t *cat;
    const azos_fault_def_t *d;
    azos_fault_record_t r;
    azos_u16 n = 0u;
    azos_u32 before;
    unsigned pending;
    const azos_site_t site = { AZOS_FILE_FCS_HEALTH, 4321u, "probe_detection" };

    boot();
    os = &W.lane[1].os;
    p2 = &W.lane[1].fcs.p2;
    UT_ASSERT(p2->os == os);
    /* the FCS catalogue is the lane's application catalogue, at 0x2000 + code */
    cat = fcs_fault_catalogue(&n);
    UT_ASSERT(cat != NULL);
    UT_EQ(n, W.lane[1].fcs.cfg.n_faults);
    UT_ASSERT(W.lane[1].fcs.cfg.faults == cat);
    UT_EQ(cat[0].code, AZOS_FAULT_APP_FIRST + (azos_u16)FLT_PBIT_CPU);
    d = azos_fault_def(os, FCS_FAULT_KCODE(FLT_HYD_LOW));
    UT_ASSERT(d != NULL);
    UT_EQ(d->severity, AZOS_SEV_CAUTION);
    UT_ASSERT(strcmp(d->name, "FLT_HYD_LOW") == 0);
    UT_EQ(fcs_fault_severity(FLT_ENG_FAIL), AZOS_SEV_WARNING);
    UT_EQ(fcs_fault_severity(FLT_FAULT_CLEARED), AZOS_SEV_INFO);
    UT_EQ(fcs_fault_severity(FLT_NONE), AZOS_FAULT_UNKNOWN_SEV);

    /* a first detection: one record with the eight fields */
    before = azos_fault_count(os);
    pending = p2->n_pending;
    fcs_fault_report(p2, FLT_HYD_LOW, 1u, AZOS_TRUE, &site);
    UT_EQ(azos_fault_count(os), before + 1u);
    UT_EQ(azos_fault_read(os, 0u, &r), AZOS_OK);
    UT_EQ(r.time_us, azos_time_us(os));
    UT_EQ(r.code, AZOS_FAULT_APP_FIRST + (azos_u16)FLT_HYD_LOW);
    UT_EQ(r.severity, AZOS_SEV_CAUTION);
    UT_EQ(r.source, azos_fault_source(os, os->current_partition, os->current_process));
    UT_EQ(r.source >> AZOS_SRC_LANE_SHIFT, 1);
    UT_EQ(r.file, AZOS_FILE_FCS_HEALTH);
    UT_ASSERT(strcmp(azos_file_name(r.file), "apps/fcs/src/fcs_health.c") == 0);
    UT_ASSERT(strcmp(r.function, "probe_detection") == 0);
    UT_EQ(r.line, 4321);
    UT_EQ(r.detail, 1);
    /* ... and the fault table and the NVM fault-log queue as before */
    UT_ASSERT(entry(p2, FLT_HYD_LOW, 1u) != NULL);
    UT_ASSERT(entry(p2, FLT_HYD_LOW, 1u)->active);
    UT_ASSERT(entry(p2, FLT_HYD_LOW, 1u)->logged);
    UT_EQ(p2->n_pending, pending + 1u);
    /* ... with the site of the detection for the NVM fault log: the AZOS record's fields */
    UT_EQ(entry(p2, FLT_HYD_LOW, 1u)->source, r.source);
    UT_EQ(entry(p2, FLT_HYD_LOW, 1u)->file, AZOS_FILE_FCS_HEALTH);
    UT_EQ(entry(p2, FLT_HYD_LOW, 1u)->line, 4321);
    UT_EQ(entry(p2, FLT_HYD_LOW, 1u)->func_crc, r.function_crc);
    UT_EQ(r.function_crc, azos_fault_name_crc("probe_detection"));
    /* AZOS does not hold the FCS fault active: the P2 table does */
    UT_EQ(fcs_codes_active(os), 0u);
    /* another detail of the same code is written too (no de-duplication by code and source) */
    fcs_fault_report(p2, FLT_HYD_LOW, 0u, AZOS_TRUE, &site);
    UT_EQ(azos_fault_count(os), before + 2u);
    UT_EQ(records_of(os, FCS_FAULT_KCODE(FLT_HYD_LOW), 0, NULL), 1u);
}

/* Logging policy: first detection, first clear, nothing for a fault that stays or comes back.
 * @verifies HLR-FCS-215 HLR-FCS-062 LLR-FCS-HLT-004 LLR-FCS-HLT-706 LLR-FCS-HLT-707
 *           LLR-FCS-LOG-004 */
static void t_record_policy(void)
{
    azos_t *os;
    fcs_p2_t *p2;
    azos_fault_record_t r;
    azos_u32 before;
    unsigned k;
    /* occurrences * FLR_OCC_SCALE + code * FLR_DETAIL_SCALE + detail */
    const azos_s32 cleared = (azos_s32)((1u * 8388608u) + ((azos_u32)FLT_POWER_LOW * 256u) + 3u);
    const azos_s32 cleared_12 = (azos_s32)((12u * 8388608u) + ((azos_u32)FLT_POWER_LOW * 256u) + 3u);

    boot();
    os = &W.lane[0].os;
    p2 = &W.lane[0].fcs.p2;
    before = azos_fault_count(os);
    /* detected for many frames: one record (the macro captures this file, function and line) */
    for (k = 0u; k < 50u; k++) {
        FCS_FAULT_IF(p2, FLT_POWER_LOW, 3u, AZOS_TRUE);
    }
    UT_EQ(azos_fault_count(os), before + 1u);
    UT_EQ(azos_fault_read(os, 0u, &r), AZOS_OK);
    UT_EQ(r.file, AZOS_FILE_TEST_FCS_FAULTS);
    UT_ASSERT(strcmp(r.function, "t_record_policy") == 0);
    UT_ASSERT(r.line > 0u);
    UT_EQ(entry(p2, FLT_POWER_LOW, 3u)->occurrences, 1u);
    /* no longer detected: one FLT_FAULT_CLEARED record, 1 occurrence, code and detail */
    for (k = 0u; k < 50u; k++) {
        FCS_FAULT_CLEAR(p2, FLT_POWER_LOW, 3u);
    }
    UT_EQ(azos_fault_count(os), before + 2u);
    UT_EQ(azos_fault_read(os, 0u, &r), AZOS_OK);
    UT_EQ(r.code, FCS_FAULT_KCODE(FLT_FAULT_CLEARED));
    UT_EQ(r.severity, AZOS_SEV_INFO);
    UT_EQ(r.detail, cleared);
    UT_ASSERT(!entry(p2, FLT_POWER_LOW, 3u)->active);
    /* intermittent: the table follows it and counts it, the log does not grow */
    for (k = 0u; k < 20u; k++) {
        FCS_FAULT_IF(p2, FLT_POWER_LOW, 3u, (k % 2u) == 0u);
        UT_EQ(entry(p2, FLT_POWER_LOW, 3u)->active, (k % 2u) == 0u);
    }
    UT_EQ(azos_fault_count(os), before + 2u);
    UT_EQ(entry(p2, FLT_POWER_LOW, 3u)->occurrences, 11u);
    /* maintenance clears the fault log: the next detection and clear are written again */
    fcs_log_clear(&W.lane[0].fcs);
    FCS_FAULT(p2, FLT_POWER_LOW, 3u);
    UT_EQ(azos_fault_count(os), before + 3u);
    FCS_FAULT_CLEAR(p2, FLT_POWER_LOW, 3u);
    UT_EQ(azos_fault_count(os), before + 4u);
    /* this clear record carries the occurrences since P2 started */
    UT_EQ(records_of(os, FCS_FAULT_KCODE(FLT_FAULT_CLEARED), cleared, NULL), 1u);
    UT_EQ(records_of(os, FCS_FAULT_KCODE(FLT_FAULT_CLEARED), cleared_12, NULL), 1u);
    UT_EQ(fcs_codes_active(os), 0u);
}

/* One-shot events, the full fault table and the legacy wrapper.
 * @verifies HLR-FCS-215 LLR-FCS-HLT-708 LLR-FCS-HLT-709 LLR-FCS-HLT-710 */
static void t_record_event_full_legacy(void)
{
    azos_t *os;
    fcs_p2_t *p2;
    azos_fault_record_t r;
    azos_u32 before;
    unsigned k;

    boot();
    os = &W.lane[2].os;
    p2 = &W.lane[2].fcs.p2;
    /* the event of this test is not in the table yet, whatever boot() met (EVENT_DETAIL) */
    UT_ASSERT(entry(p2, FLT_OS_BUDGET, EVENT_DETAIL) == NULL);
    UT_EQ(records_of(os, FCS_FAULT_KCODE(FLT_OS_BUDGET), (azos_s32)EVENT_DETAIL, NULL), 0u);
    before = azos_fault_count(os);
    /* an event: its detection only, never a clear record, once per power-up */
    FCS_FAULT_EVENT(p2, FLT_OS_BUDGET, EVENT_DETAIL);
    UT_EQ(azos_fault_count(os), before + 1u);
    UT_EQ(records_of(os, FCS_FAULT_KCODE(FLT_OS_BUDGET), (azos_s32)EVENT_DETAIL, &r), 1u);
    UT_EQ(r.detail, (azos_s32)EVENT_DETAIL);
    UT_ASSERT(entry(p2, FLT_OS_BUDGET, EVENT_DETAIL) != NULL);
    UT_ASSERT(!entry(p2, FLT_OS_BUDGET, EVENT_DETAIL)->active);
    UT_EQ(entry(p2, FLT_OS_BUDGET, EVENT_DETAIL)->occurrences, 1u);
    FCS_FAULT_EVENT(p2, FLT_OS_BUDGET, EVENT_DETAIL);
    FCS_FAULT_CLEAR(p2, FLT_OS_BUDGET, EVENT_DETAIL);
    UT_EQ(azos_fault_count(os), before + 1u);
    UT_EQ(records_of(os, FCS_FAULT_KCODE(FLT_OS_BUDGET), (azos_s32)EVENT_DETAIL, NULL), 1u);
    UT_EQ(entry(p2, FLT_OS_BUDGET, EVENT_DETAIL)->occurrences, 2u);
    /* the wrapper of the files not yet converted: its own site */
    fcs_fault_set(p2, FLT_LAW_DIRECT, 0u, true);
    UT_EQ(azos_fault_count(os), before + 2u);
    UT_EQ(azos_fault_read(os, 0u, &r), AZOS_OK);
    UT_EQ(r.code, FCS_FAULT_KCODE(FLT_LAW_DIRECT));
    UT_EQ(r.file, AZOS_FILE_FCS_HEALTH);
    UT_ASSERT(strcmp(r.function, "fcs_fault_set") == 0);
    UT_ASSERT(entry(p2, FLT_LAW_DIRECT, 0u)->active);
    /* a full fault table: still written, AZOS logs it once while it stays detected */
    while (p2->n_faults < FCS_FAULTS_MAX) {
        fcs_fault_entry_t *f = &p2->faults[p2->n_faults];
        memset(f, 0, sizeof(*f));
        f->code = (azos_u16)FLT_INPUT;
        f->detail = (azos_u8)(200u + p2->n_faults);
        p2->n_faults++;
    }
    before = azos_fault_count(os);
    for (k = 0u; k < 10u; k++) {
        FCS_FAULT(p2, FLT_NR_HIGH, 0u);
    }
    UT_ASSERT(entry(p2, FLT_NR_HIGH, 0u) == NULL);
    UT_EQ(azos_fault_count(os), before + 1u);
    UT_EQ(azos_fault_read(os, 0u, &r), AZOS_OK);
    UT_EQ(r.code, FCS_FAULT_KCODE(FLT_NR_HIGH));
    /* without an AZOS instance (a P2 table on its own) only the table is kept */
    p2->os = NULL;
    p2->n_faults = 0u;
    FCS_FAULT(p2, FLT_HYD_LOW, 0u);
    UT_ASSERT(entry(p2, FLT_HYD_LOW, 0u)->active);
}

/** True when a maintenance reply of lane A since mark contains the text. */
static azos_bool reply_has(azos_u32 mark, const char *text)
{
    azos_bool found = AZOS_FALSE;
    azos_u32 i = mark;
    if ((W.rep_count - i) > WORLD_REPLIES) {
        i = W.rep_count - WORLD_REPLIES;
    }
    for (; i != W.rep_count; i++) {
        if ((W.rep[i % WORLD_REPLIES].lane == 0u) && (strstr(W.rep[i % WORLD_REPLIES].text, text) != NULL)) {
            found = AZOS_TRUE;
        }
    }
    return found;
}

/* An intermittent fault: 50 detections leave one detection and one clear record, but the fault
 * table counts all 50 with the time of the last, and the maintenance status reports them; the
 * occurrences of the clear record saturate at FLR_OCC_MAX; a full table names the faults not
 * listed.
 * @verifies HLR-FCS-215 HLR-FCS-082 LLR-FCS-HLT-707 LLR-FCS-HLT-711 LLR-FCS-MNT-015
 *           LLR-FCS-MNT-701 */
static void t_record_intermittent(void)
{
    azos_t *os;
    fcs_p2_t *p2;
    const fcs_fault_entry_t *f;
    azos_fault_record_t r;
    azos_u32 last = 0u;
    azos_u32 mark;
    unsigned k;
    char text[64];
    const azos_s32 cleared_1 = (azos_s32)((1u * FLR_OCC_SCALE) + ((azos_u32)FLT_HYD_LOW * FLR_DETAIL_SCALE) + 2u);
    const azos_s32 cleared_max = (azos_s32)((FLR_OCC_MAX * FLR_OCC_SCALE) + ((azos_u32)FLT_HYD_LOW * FLR_DETAIL_SCALE) + 2u);

    boot();
    os = &W.lane[0].os;
    p2 = &W.lane[0].fcs.p2;
    for (k = 0u; k < 50u; k++) {
        FCS_FAULT(p2, FLT_HYD_LOW, 2u);
        last = p2->uptime_frames;
        run(0.05);
        FCS_FAULT_CLEAR(p2, FLT_HYD_LOW, 2u);
        run(0.05);
    }
    f = entry(p2, FLT_HYD_LOW, 2u);
    UT_ASSERT(f != NULL);
    UT_EQ(f->occurrences, 50u);
    UT_EQ(f->last_frame, last);
    UT_ASSERT(last > 0u);
    UT_EQ(records_of(os, FCS_FAULT_KCODE(FLT_HYD_LOW), 2, NULL), 1u);
    UT_EQ(records_of(os, FCS_FAULT_KCODE(FLT_FAULT_CLEARED), cleared_1, NULL), 1u);

    /* the maintenance status lists it with its count and the time of the last detection */
    mark = W.rep_count;
    world_maint(&W, 0u, "status");
    run(0.5);
    (void)snprintf(text, sizeof(text), "INACTIVE HYD PRESS LOW (%u/2) COUNT 50 LAST T+%us",
                   (unsigned)FLT_HYD_LOW, (unsigned)(last / FCS_RATE_HZ));
    UT_ASSERT(reply_has(mark, text));
    UT_ASSERT(reply_has(mark, "END"));

    /* a count above FLR_OCC_MAX saturates in the clear record (written again after a log clear) */
    p2->faults[f - p2->faults].occurrences = 300u;
    fcs_log_clear(&W.lane[0].fcs);
    FCS_FAULT(p2, FLT_HYD_LOW, 2u);
    FCS_FAULT_CLEAR(p2, FLT_HYD_LOW, 2u);
    UT_EQ(azos_fault_read(os, 0u, &r), AZOS_OK);
    UT_EQ(r.detail, cleared_max);
    UT_EQ(f->occurrences, 301u);

    /* more tracked faults than the reply holds: the rest are counted */
    while (p2->n_faults < FCS_FAULTS_MAX) {
        FCS_FAULT_EVENT(p2, FLT_INPUT, (azos_u8)(100u + p2->n_faults));
    }
    mark = W.rep_count;
    world_maint(&W, 0u, "status");
    run(0.5);
    (void)snprintf(text, sizeof(text), "FAULTS NOT LISTED %u",
                   (unsigned)(FCS_FAULTS_MAX - MNT_STATUS_FAULT_LINES));
    UT_ASSERT(reply_has(mark, text));
    UT_ASSERT(reply_has(mark, "END"));
}

/* A real detection point in the closed loop: lane C loses power, lanes A and B record the CCDL
 * link fault from their CBIT process, with lane, partition and process, file, function and
 * line; once, and its clear once when lane C is back.
 * @verifies HLR-FCS-215 HLR-AZOS-055 LLR-FCS-HLT-008 LLR-FCS-HLT-706 LLR-FCS-HLT-707 */
static void t_record_closed_loop(void)
{
    azos_fault_record_t r;
    const azos_t *os;
    const azos_s32 cleared = (azos_s32)((1u * FLR_OCC_SCALE) + ((azos_u32)FLT_CCDL_LINK * FLR_DETAIL_SCALE) + 2u);
    boot();
    run(4.0);
    world_lane_power(&W, 2u, false);
    run(3.0);
    os = &W.lane[0].os;
    UT_EQ(records_of(os, FCS_FAULT_KCODE(FLT_CCDL_LINK), 2, &r), 1u);
    UT_EQ(r.source >> AZOS_SRC_LANE_SHIFT, 0);
    UT_EQ((r.source >> AZOS_SRC_PART_SHIFT) & AZOS_SRC_NIBBLE, PART_HEALTH);
    UT_EQ(r.source & AZOS_SRC_PROC_MASK, PROC_CBIT);
    UT_EQ(r.file, AZOS_FILE_FCS_HEALTH);
    UT_ASSERT(strcmp(r.function, "fcs_proc_cbit") == 0);
    UT_ASSERT(r.line > 0u);
    UT_EQ(r.severity, AZOS_SEV_CAUTION);
    UT_EQ(records_of(&W.lane[1].os, FCS_FAULT_KCODE(FLT_CCDL_LINK), 2, &r), 1u);
    UT_EQ(r.source >> AZOS_SRC_LANE_SHIFT, 1);
    /* still lost three seconds later: no second record */
    run(3.0);
    UT_EQ(records_of(os, FCS_FAULT_KCODE(FLT_CCDL_LINK), 2, NULL), 1u);
    /* lane C back: the clear, once */
    world_lane_power(&W, 2u, true);
    run(8.0);
    UT_ASSERT(!entry(&W.lane[0].fcs.p2, FLT_CCDL_LINK, 2u)->active);
    UT_EQ(records_of(os, FCS_FAULT_KCODE(FLT_FAULT_CLEARED), cleared, &r), 1u);
    UT_EQ(r.file, AZOS_FILE_FCS_HEALTH);
    UT_ASSERT(strcmp(r.function, "fcs_proc_cbit") == 0);
}

/** The drive-train fault codes: per engine (detail: engine), then for the aircraft. */
static const fcs_fault_t k_dt_eng[] = {
    FLT_ENG_OIL_PRESS, FLT_ENG_OIL_TEMP, FLT_ENG_CHIP, FLT_ENG_N2_HIGH, FLT_ENG_OSP_TRIP,
    FLT_ENG_FREEWHEEL, FLT_FUEL_PRESS, FLT_FUEL_FILTER, FLT_FUEL_PUMP, FLT_FUEL_XFER,
    FLT_FUEL_LOW_LEVEL, FLT_ENG_MON_INVALID, FLT_ENG_MON_RANGE
};
static const fcs_fault_t k_dt_sys[] = {
    FLT_MGB_OIL_PRESS, FLT_MGB_OIL_TEMP, FLT_MGB_CHIP, FLT_TGB_CHIP, FLT_TGB_OIL_TEMP,
    FLT_VIB_MR_1R, FLT_VIB_MR_NR, FLT_VIB_TR_SHAFT, FLT_FUEL_LOW_QTY, FLT_FUEL_LEAK,
    FLT_DT_SENS_INVALID, FLT_DT_SENS_RANGE, FLT_FUEL_SENS_INVALID, FLT_FUEL_SENS_RANGE,
    FLT_TR_SPEED_LOW
};

/* Every drive-train detection is reported from its own call: its record names the detection by
 * its line (and its code), the detail names the engine.
 * @verifies HLR-FCS-166 HLR-FCS-215 LLR-FCS-HLT-501 LLR-FCS-DRV-017 LLR-FCS-DRV-018 */
static void t_record_drivetrain_sites(void)
{
    azos_t *os;
    fcs_p2_t *p2;
    fcs_dt_status_t st;
    azos_fault_record_t r;
    azos_u16 lines[UT_COUNT(k_dt_eng) + UT_COUNT(k_dt_sys)];
    unsigned before[UT_COUNT(k_dt_eng)][HAL_ENGINES];
    unsigned before_sys[UT_COUNT(k_dt_sys)];
    unsigned n = 0u;
    unsigned i;
    unsigned k;
    unsigned e;

    boot();
    os = &W.lane[0].os;
    p2 = &W.lane[0].fcs.p2;
    /* nothing detected, the fault log cleared: every detection below is a first one */
    memset(&st, 0, sizeof(st));
    fcs_dt_report_faults(p2, &st);
    fcs_log_clear(&W.lane[0].fcs);
    for (i = 0u; i < UT_COUNT(k_dt_eng); i++) {
        for (e = 0u; e < HAL_ENGINES; e++) {
            before[i][e] = records_of(os, FCS_FAULT_KCODE(k_dt_eng[i]), (azos_s32)e, NULL);
        }
    }
    for (i = 0u; i < UT_COUNT(k_dt_sys); i++) {
        before_sys[i] = records_of(os, FCS_FAULT_KCODE(k_dt_sys[i]), 0, NULL);
    }
    for (e = 0u; e < HAL_ENGINES; e++) {
        st.eng[e] = (azos_u16)((1u << DTE_COUNT) - 1u);
    }
    st.sys = (azos_u16)((1u << DTS_COUNT) - 1u);
    fcs_dt_report_faults(p2, &st);
    for (i = 0u; i < UT_COUNT(k_dt_eng); i++) {
        for (e = 0u; e < HAL_ENGINES; e++) {
            UT_EQ(records_of(os, FCS_FAULT_KCODE(k_dt_eng[i]), (azos_s32)e, &r), before[i][e] + 1u);
            UT_EQ(r.file, AZOS_FILE_FCS_DRIVETRAIN);
            UT_ASSERT(strcmp(r.function, "fcs_dt_report_faults") == 0);
            if (e == 0u) {
                lines[n++] = r.line;
            } else {
                UT_EQ(r.line, lines[n - 1u]); /* both engines: one call, the detail differs */
            }
        }
    }
    for (i = 0u; i < UT_COUNT(k_dt_sys); i++) {
        UT_EQ(records_of(os, FCS_FAULT_KCODE(k_dt_sys[i]), 0, &r), before_sys[i] + 1u);
        UT_EQ(r.file, AZOS_FILE_FCS_DRIVETRAIN);
        lines[n++] = r.line;
    }
    /* one line per detection */
    for (i = 0u; i < n; i++) {
        for (k = i + 1u; k < n; k++) {
            UT_ASSERT(lines[i] != lines[k]);
        }
    }
    UT_EQ(n, (unsigned)DTE_COUNT + (unsigned)DTS_COUNT);
}

/** Whether a lane's fault is active (false when it was never set). */
static bool active(uint8_t lane, fcs_fault_t code, azos_u8 detail)
{
    const fcs_fault_entry_t *f = entry(&W.lane[lane].fcs.p2, code, detail);
    return (f != NULL) && f->active;
}

/** Seconds stepped until done(), up to max_s. */
static double until(bool (*done)(void), double max_s)
{
    double t = 0.0;
    while (!done() && (t < max_s)) {
        world_step(&W);
        t += 1.0 / (double)WORLD_STEPS_PER_S;
    }
    return t;
}

static bool rb_b(void)
{
    return active(1u, FLT_ENGAGE_RB, 1u);
}

/* The engage relay read back through the MCE: a relay that opens by itself is recorded after
 * HLT_PERSIST_RELAY by its own lane only; a glitch is not; a monitor trip is excused.
 * @verifies LLR-FCS-HLT-842 LLR-FCS-HLT-840 HLR-FCS-337 */
static void t_engage_readback(void)
{
    const double run_s = 1.0 / (double)(FCS_RATE_HZ / 2u);
    uint8_t i;
    double t;
    boot();
    run(4.0);
    for (i = 0u; i < HAL_LANES; i++) {
        UT_ASSERT(W.lane[i].relay);
        UT_ASSERT(!active(i, FLT_ENGAGE_RB, i));
    }
    /* lane B's relay opens for 50 ms and closes again (its monitor relay contact): nothing */
    W.mon[1].closed = false;
    run(0.05);
    W.mon[1].closed = true;
    t = until(rb_b, 1.0);
    UT_ASSERT(t >= 1.0);
    /* open for good: recorded by lane B 0.1 s later, by no other lane */
    W.mon[1].closed = false;
    t = until(rb_b, 1.0);
    UT_ASSERT((t >= 0.1 - run_s) && (t <= 0.1 + 3.0 * run_s));
    UT_ASSERT(!active(0u, FLT_ENGAGE_RB, 0u) && !active(2u, FLT_ENGAGE_RB, 2u));
    W.mon[1].closed = true;
    run(1.0);
    UT_ASSERT(!rb_b());
    /* lane C's monitor trips: its relay opens by design, no read-back fault */
    W.mon[2].mon.tripped = true;
    run(1.0);
    UT_ASSERT(active(0u, FLT_MON_TRIP, 2u) || active(2u, FLT_MON_TRIP, 2u));
    UT_ASSERT(!W.lane[2].relay && !active(2u, FLT_ENGAGE_RB, 2u));
}

/** Whether lane A lists a crew alert. */
static bool listed(fcs_cas_t c)
{
    const fcs_p2_t *p2 = &W.lane[0].fcs.p2;
    azos_u8 i;
    bool on = false;
    for (i = 0u; i < p2->n_cas; i++) {
        on = on || (p2->cas[i] == (azos_u8)c);
    }
    return on;
}

static bool direct_listed(void)
{
    return listed(CAS_FCS_DIRECT);
}

static bool direct_active(void)
{
    return W.lane[0].fcs.p2.fcs.law_active == (azos_u8)LAW_DIRECT;
}

static bool direct_gone(void)
{
    return !direct_listed();
}

static bool maint_on(void)
{
    return W.lane[0].fcs.p2.maint;
}

/** Steps for s seconds, checking each step that FCS DIRECT is listed and that MASTER WARNING and
 *  its voice are as given. */
static void chatter_step(double s, bool warn)
{
    int n;
    for (n = 0; n < (int)(s * WORLD_STEPS_PER_S); n++) {
        world_step(&W);
        UT_ASSERT(direct_listed());
        UT_ASSERT(W.annunc.master_warning == warn);
        UT_EQ(W.annunc.aural, warn ? (CAS_FCS_DIRECT + 1) : 0);
    }
}

/* A crew alert stays listed CAS_OFF_DELAY after its condition clears, so a condition that comes
 * and goes does not annunciate again, and a warning's voice goes on until it is acknowledged; it
 * is still listed in the run its condition is true; an inhibited alert goes at once.
 * @verifies LLR-FCS-CAS-009 LLR-FCS-CAS-010 LLR-FCS-HLT-014 HLR-FCS-336 HLR-FCS-073 */
static void t_cas_off_delay(void)
{
    const double run_s = 1.0 / (double)(FCS_RATE_HZ / 2u);
    const double hold_s = (double)CAS_OFF_DELAY * run_s;
    double t_cond;
    double t;
    int k;
    boot();
    run(4.0);
    UT_ASSERT(!direct_listed() && !W.annunc.master_warning);
    /* DIRECT LAW (a warning): listed no later than the fault-management run after the law is
       direct, MASTER WARNING and its voice */
    W.ck.direct_sw = true;
    t_cond = until(direct_active, 1.0);
    t = until(direct_listed, 1.0);
    UT_ASSERT(t_cond < 1.0 && t <= run_s + 1e-9);
    run(0.2);
    UT_ASSERT(W.annunc.master_warning);
    UT_EQ(W.annunc.aural, CAS_FCS_DIRECT + 1);
    /* the switch toggled, off 0.3 s and on 0.2 s: listed throughout, the voice goes on */
    for (k = 0; k < 2; k++) {
        W.ck.direct_sw = false;
        chatter_step(0.3, true);
        W.ck.direct_sw = true;
        chatter_step(0.2, true);
    }
    /* acknowledged: still toggling, no new annunciation */
    world_button(&W, HAL_BTN_MW_ACK);
    run(0.3);
    UT_ASSERT(!W.annunc.master_warning && direct_listed());
    for (k = 0; k < 4; k++) {
        W.ck.direct_sw = false;
        chatter_step(0.3, false);
        W.ck.direct_sw = true;
        chatter_step(0.2, false);
    }
    /* off for good: listed CAS_OFF_DELAY after the law is no longer direct, then gone */
    W.ck.direct_sw = false;
    t_cond = 0.0;
    while (direct_active() && (t_cond < 1.0)) {
        world_step(&W);
        t_cond += 1.0 / (double)WORLD_STEPS_PER_S;
    }
    t = until(direct_gone, 2.0);
    UT_ASSERT((t >= hold_s - run_s) && (t <= hold_s + run_s));
    UT_ASSERT(!W.annunc.master_warning);
    /* back after more than the off-delay: annunciated again */
    W.ck.direct_sw = true;
    run(0.3);
    UT_ASSERT(direct_listed() && W.annunc.master_warning);
    world_button(&W, HAL_BTN_MW_ACK);
    W.ck.direct_sw = false;
    run(2.0);
    /* FCC FAULT LOGGED on the ground; inhibited in maintenance mode: gone at once */
    world_lane_power(&W, 2u, false);
    run(3.0);
    world_lane_power(&W, 2u, true);
    run(8.0);
    UT_ASSERT(listed(CAS_FCC_FAULT_LOGGED));
    W.ck.maint_sw = true;
    t = until(maint_on, 2.0);
    UT_ASSERT(t < 2.0);
    run(2.0 * run_s);
    UT_ASSERT(!listed(CAS_FCC_FAULT_LOGGED) && listed(CAS_MAINT_MODE));
}

void suite_fcs_faults(void);
void suite_fcs_faults(void)
{
    static const ut_case_t cases[] = {
        { "FCS fault record: catalogue and fields", t_record_fields },
        { "FCS fault record: logging policy", t_record_policy },
        { "FCS fault record: events, full table, legacy wrapper", t_record_event_full_legacy },
        { "FCS fault record: intermittent fault counted and reported", t_record_intermittent },
        { "FCS fault record: CBIT detection in the closed loop", t_record_closed_loop },
        { "FCS fault record: each drive-train detection from its own call", t_record_drivetrain_sites },
        { "FCS engage relay read-back: open, glitch, monitor trip", t_engage_readback },
        { "FCS crew alerts: off-delay, no new annunciation while chattering, inhibited at once", t_cas_off_delay },
    };
    (void)ut_run("FCS fault record", cases, UT_COUNT(cases));
}
