/**
 * @file azos_faults.c
 * @brief AZOS fault log: records saying where and when each fault was detected, the
 *        active-fault table, the RAM ring with a CRC per record, its copy in non-volatile
 *        memory, the kernel fault catalogue and the file table.
 */
#include "azos/azos.h"
#include "azos_internal.h"

#define AZOS_FILE_ID AZOS_FILE_KERNEL_FAULTS

/** Kernel fault catalogue. */
static const azos_fault_def_t k_kernel_faults[] = { AZOS_KERNEL_FAULTS(AZOS_FAULT_DEF) };

/** File table. */
static const azos_file_def_t k_files[] = { AZOS_FILE_TABLE(AZOS_FILE_ROW) };

/**
 * @brief Path of a source file from its file ID.
 *
 * @llr LLR-AZOS-FLT-001 azos_file_name shall return the path that the file table of azos_files.h
 *      gives for the file ID, or "?" for an ID that is not in the table.
 * @trace HLR-AZOS-059
 */
const azos_char *azos_file_name(azos_u16 file)
{
    const azos_char *name = k_files[0].path;
    azos_size i;
    for (i = 0u; i < (sizeof(k_files) / sizeof(k_files[0])); i++) {
        if (k_files[i].id == file) {
            name = k_files[i].path;
        }
    }
    return name;
}

/**
 * @brief Catalogue entry of a fault code.
 *
 * @llr LLR-AZOS-FLT-002 azos_fault_def shall return the kernel catalogue entry of the code, or
 *      else the entry of the instance's application catalogue (when the instance and its
 *      configuration are given), or NULL when neither catalogue has the code.
 * @trace HLR-AZOS-059
 */
const azos_fault_def_t *azos_fault_def(const azos_t *os, azos_u16 code)
{
    const azos_fault_def_t *d = NULL;
    azos_size i;
    for (i = 0u; (i < (sizeof(k_kernel_faults) / sizeof(k_kernel_faults[0]))) && (d == NULL);
         i++) {
        if (k_kernel_faults[i].code == code) {
            d = &k_kernel_faults[i];
        }
    }
    if ((d == NULL) && (os != NULL) && (os->cfg != NULL) && (os->cfg->faults != NULL)) {
        for (i = 0u; (i < os->cfg->n_faults) && (d == NULL); i++) {
            if (os->cfg->faults[i].code == code) {
                d = &os->cfg->faults[i];
            }
        }
    }
    return d;
}

/**
 * @brief Check the application fault catalogue and the module identity.
 *
 * @llr LLR-AZOS-FLT-003 The configuration check shall reject a module identity above
 *      AZOS_MAX_MODULE_ID, more than AZOS_MAX_APP_FAULTS application catalogue entries, a missing
 *      catalogue when the count is not zero, and an entry whose code is outside
 *      AZOS_FAULT_HAL_FIRST to AZOS_FAULT_APP_LAST, whose severity is not below AZOS_SEV_COUNT,
 *      whose name is NULL or whose code appears twice.
 * @trace HLR-AZOS-001, HLR-AZOS-059
 */
azos_bool azos_faults_valid(const azos_config_t *cfg)
{
    azos_bool ok = (cfg->module_id <= AZOS_MAX_MODULE_ID) &&
                   (cfg->n_faults <= AZOS_MAX_APP_FAULTS) &&
                   ((cfg->n_faults == 0u) || (cfg->faults != NULL));
    azos_u16 i;
    azos_u16 j;
    for (i = 0u; ok && (i < cfg->n_faults); i++) {
        const azos_fault_def_t *d = &cfg->faults[i];
        if ((d->code < AZOS_FAULT_HAL_FIRST) || (d->code > AZOS_FAULT_APP_LAST) ||
            (d->severity >= (azos_u8)AZOS_SEV_COUNT) || (d->name == NULL)) {
            ok = AZOS_FALSE;
        }
        for (j = (azos_u16)(i + 1u); ok && (j < cfg->n_faults); j++) {
            if (cfg->faults[j].code == d->code) {
                ok = AZOS_FALSE;
            }
        }
    }
    return ok;
}

/**
 * @brief CRC-16 of a function name.
 *
 * @llr LLR-AZOS-FLT-004 The name CRC (azos_fault_name_crc) shall be the CRC-16 of
 *      LLR-AZOS-INT-424 over the characters of the name before its terminator, at most
 *      AZOS_FAULT_NAME_MAX of them; a NULL name has the CRC of no bytes (AZOS_CRC16_INIT).
 * @trace HLR-AZOS-055
 */
azos_u16 azos_fault_name_crc(const azos_char *name)
{
    azos_size n = 0u;
    if (name != NULL) {
        while ((n < AZOS_FAULT_NAME_MAX) && (name[n] != '\0')) {
            n++;
        }
    }
    return azos_crc16((azos_u16)AZOS_CRC16_INIT, name, n);
}

/**
 * @brief Encode a fault record into its 26-byte little-endian form.
 *
 * @llr LLR-AZOS-FLT-005 azos_fault_encode shall write the record's time, code, severity, a zero
 *      byte, source, file ID, function name CRC, line, detail and stored CRC at the offsets
 *      given in azos_faults.h, least significant byte first, whatever the processor's byte
 *      order.
 * @trace HLR-AZOS-055, HLR-AZOS-058
 */
void azos_fault_encode(const azos_fault_record_t *rec, azos_u8 *buf)
{
    azos_store_le64(&buf[AZOS_FAULT_REC_TIME], rec->time_us);
    azos_store_le16(&buf[AZOS_FAULT_REC_CODE], rec->code);
    buf[AZOS_FAULT_REC_SEV] = rec->severity;
    buf[AZOS_FAULT_REC_RESERVED] = 0u;
    azos_store_le16(&buf[AZOS_FAULT_REC_SOURCE], rec->source);
    azos_store_le16(&buf[AZOS_FAULT_REC_FILE], rec->file);
    azos_store_le16(&buf[AZOS_FAULT_REC_FUNC], rec->function_crc);
    azos_store_le16(&buf[AZOS_FAULT_REC_LINE], rec->line);
    azos_store_le32(&buf[AZOS_FAULT_REC_DETAIL], (azos_u32)rec->detail);
    azos_store_le16(&buf[AZOS_FAULT_REC_CRC], rec->crc);
}

/**
 * @brief Decode a 26-byte record read from non-volatile memory.
 *
 * @llr LLR-AZOS-FLT-006 Decoding shall be the inverse of LLR-AZOS-FLT-005 and give a NULL
 *      function name.
 * @trace HLR-AZOS-058
 */
static void decode(const azos_u8 *buf, azos_fault_record_t *rec)
{
    rec->time_us = azos_load_le64(&buf[AZOS_FAULT_REC_TIME]);
    rec->code = azos_load_le16(&buf[AZOS_FAULT_REC_CODE]);
    rec->severity = buf[AZOS_FAULT_REC_SEV];
    rec->source = azos_load_le16(&buf[AZOS_FAULT_REC_SOURCE]);
    rec->file = azos_load_le16(&buf[AZOS_FAULT_REC_FILE]);
    rec->function = NULL;
    rec->function_crc = azos_load_le16(&buf[AZOS_FAULT_REC_FUNC]);
    rec->line = azos_load_le16(&buf[AZOS_FAULT_REC_LINE]);
    rec->detail = azos_u32_to_s32(azos_load_le32(&buf[AZOS_FAULT_REC_DETAIL]));
    rec->crc = azos_load_le16(&buf[AZOS_FAULT_REC_CRC]);
}

/**
 * @brief CRC of a fault record.
 *
 * @llr LLR-AZOS-FLT-007 The record CRC shall be the CRC-16 of the first AZOS_FAULT_REC_CRC_BYTES
 *      bytes of the encoded record.
 * @trace HLR-AZOS-055
 */
static azos_u16 record_crc(const azos_fault_record_t *rec)
{
    azos_u8 buf[AZOS_FAULT_REC_BYTES];
    azos_fault_encode(rec, buf);
    return azos_crc16((azos_u16)AZOS_CRC16_INIT, buf, AZOS_FAULT_REC_CRC_BYTES);
}

/**
 * @brief Source field of a fault.
 *
 * @llr LLR-AZOS-FLT-008 azos_fault_source shall return the module identity (bits 15-12, zero
 *      for a NULL or uninitialised instance), the partition (bits 11-8, AZOS_SRC_NO_PART for
 *      AZOS_NO_PARTITION or any partition not below AZOS_SRC_NO_PART) and the process index
 *      (bits 7-0).
 * @trace HLR-AZOS-055
 */
azos_u16 azos_fault_source(const azos_t *os, azos_u8 partition, azos_u8 process)
{
    azos_u32 lane = 0u;
    azos_u32 part = (partition < AZOS_SRC_NO_PART) ? (azos_u32)partition : AZOS_SRC_NO_PART;
    if ((os != NULL) && (os->cfg != NULL)) {
        lane = (azos_u32)os->cfg->module_id & AZOS_SRC_NIBBLE;
    }
    return (azos_u16)((lane << AZOS_SRC_LANE_SHIFT) | (part << AZOS_SRC_PART_SHIFT) |
                      ((azos_u32)process & AZOS_SRC_PROC_MASK));
}

/**
 * @brief Build a fault record stamped with the current time.
 *
 * @llr LLR-AZOS-FLT-009 A new record shall hold the AZOS time (azos_time_us), the code, the
 *      severity, the source, the site's file ID, function name, name CRC and line, the detail
 *      and the record CRC of LLR-AZOS-FLT-007.
 * @trace HLR-AZOS-055
 */
static void make_record(const azos_t *os, azos_u16 code, azos_u8 severity, azos_u16 source,
                        azos_s32 detail, const azos_site_t *site, azos_fault_record_t *rec)
{
    rec->time_us = azos_time_us(os);
    rec->code = code;
    rec->severity = severity;
    rec->source = source;
    rec->file = site->file;
    rec->function = site->function;
    rec->function_crc = azos_fault_name_crc(site->function);
    rec->line = site->line;
    rec->detail = detail;
    rec->crc = 0u;
    rec->crc = record_crc(rec);
}

/**
 * @brief Severity of a kernel fault code.
 *
 * @llr LLR-AZOS-FLT-010 The severity of a code shall be its catalogue severity, or
 *      AZOS_FAULT_UNKNOWN_SEV when no catalogue has it.
 * @trace HLR-AZOS-059
 */
static azos_u8 severity_of(const azos_t *os, azos_u16 code)
{
    const azos_fault_def_t *d = azos_fault_def(os, code);
    return (d != NULL) ? d->severity : (azos_u8)AZOS_FAULT_UNKNOWN_SEV;
}

/**
 * @brief Store a record in the RAM ring.
 *
 * @llr LLR-AZOS-FLT-011 Storing a record shall write it after the newest record of the ring of
 *      AZOS_FAULT_LOG_DEPTH records, overwriting the oldest one when the ring is full and then
 *      counting an overflow, and add one to the number of records ever written.
 * @trace HLR-AZOS-057
 */
static void ring_put(azos_t *os, const azos_fault_record_t *rec)
{
    azos_fault_log_t *f = &os->flog;
    if (f->total >= AZOS_FAULT_LOG_DEPTH) {
        f->overflows++;
    }
    f->log[f->total % AZOS_FAULT_LOG_DEPTH] = *rec;
    f->total++;
}

/**
 * @brief Append a record and report an overflow of the log.
 *
 * @llr LLR-AZOS-FLT-012 When appending a record overwrites the oldest one and the log overflow
 *      fault is not active, the fault log shall make it active and append an
 *      AZOS_FLT_LOG_OVERFLOW record, attributed to the module, whose detail is the number of
 *      records overwritten so far.
 * @trace HLR-AZOS-057
 */
static void append(azos_t *os, const azos_fault_record_t *rec)
{
    azos_fault_log_t *f = &os->flog;
    azos_bool wraps = (f->total >= AZOS_FAULT_LOG_DEPTH);
    ring_put(os, rec);
    if (wraps && !f->overflow_active) {
        azos_fault_record_t o;
        f->overflow_active = AZOS_TRUE;
        make_record(os, (azos_u16)AZOS_FLT_LOG_OVERFLOW,
                    severity_of(os, (azos_u16)AZOS_FLT_LOG_OVERFLOW),
                    azos_fault_source(os, AZOS_NO_PARTITION, AZOS_NO_PROCESS),
                    azos_u32_to_s32(f->overflows), AZOS_SITE, &o);
        ring_put(os, &o);
    }
}

/**
 * @brief Entry of the active-fault table for a code and source.
 *
 * @llr LLR-AZOS-FLT-013 The active-fault lookup shall return the entry holding the code and
 *      source, or NULL when there is none.
 * @trace HLR-AZOS-056
 */
static azos_fault_active_t *find_entry(azos_t *os, azos_u16 code, azos_u16 source)
{
    azos_fault_active_t *e = NULL;
    azos_u32 i;
    for (i = 0u; (i < AZOS_FAULT_ACTIVE_MAX) && (e == NULL); i++) {
        azos_fault_active_t *a = &os->flog.active[i];
        if ((a->code == code) && (a->source == source) && (a->code != 0u)) {
            e = a;
        }
    }
    return e;
}

/**
 * @brief Entry of the active-fault table for a new fault.
 *
 * @llr LLR-AZOS-FLT-014 A new active-fault entry shall be the first free entry; when none is
 *      free, the cleared entry whose last detection is the oldest; when every entry is active,
 *      none.
 * @trace HLR-AZOS-056
 */
static azos_fault_active_t *new_entry(azos_t *os)
{
    azos_fault_active_t *e = NULL;
    azos_fault_active_t *old = NULL;
    azos_u32 i;
    for (i = 0u; (i < AZOS_FAULT_ACTIVE_MAX) && (e == NULL); i++) {
        azos_fault_active_t *a = &os->flog.active[i];
        if (a->code == 0u) {
            e = a;
        } else if (!a->active && ((old == NULL) || (a->last_us < old->last_us))) {
            old = a;
        } else {
            /* active entry */
        }
    }
    return (e != NULL) ? e : old;
}

/**
 * @brief Note one detection of a fault: count it and log it when it becomes active.
 *
 * @llr LLR-AZOS-FLT-015 When the code and source are active, a detection shall add one to the
 *      occurrence count, record the time of the last detection and count a repeat, without
 *      logging.
 * @llr LLR-AZOS-FLT-016 Otherwise the detection shall make the entry active (taking a new entry
 *      of LLR-AZOS-FLT-014 with an occurrence count of zero when there is none), add one to its
 *      occurrence count, record its severity and the time, and append a record of
 *      LLR-AZOS-FLT-009.
 * @llr LLR-AZOS-FLT-017 When no entry can be taken, the detection shall still be appended and,
 *      unless the active-table full fault is active, the fault log shall make it active and
 *      append an AZOS_FLT_ACTIVE_FULL record attributed to the module, whose detail is the code.
 *      A detection of code 0 (no fault) shall be appended without taking an entry.
 * @trace HLR-AZOS-056, HLR-AZOS-057
 *
 * @return True when the detection was logged.
 */
static azos_bool note(azos_t *os, azos_u16 code, azos_u8 severity, azos_u16 source, azos_s32 detail,
                      const azos_site_t *site)
{
    azos_fault_log_t *f = &os->flog;
    azos_u64 now = azos_time_us(os);
    azos_bool tracked = (code != 0u);
    azos_fault_active_t *e = tracked ? find_entry(os, code, source) : NULL;
    azos_bool logged = AZOS_TRUE;
    azos_fault_record_t r;

    if ((e != NULL) && e->active) {
        e->occurrences++;
        e->last_us = now;
        f->repeats++;
        logged = AZOS_FALSE;
    } else {
        if (tracked && (e == NULL)) {
            e = new_entry(os);
            if (e != NULL) {
                e->code = code;
                e->source = source;
                e->occurrences = 0u;
                e->first_us = now;
            }
        }
        if (e != NULL) {
            e->active = AZOS_TRUE;
            e->severity = severity;
            e->occurrences++;
            e->last_us = now;
            f->n_active++;
        }
        make_record(os, code, severity, source, detail, site, &r);
        append(os, &r);
        if (tracked && (e == NULL) && !f->full_active) {
            f->full_active = AZOS_TRUE;
            make_record(os, (azos_u16)AZOS_FLT_ACTIVE_FULL,
                        severity_of(os, (azos_u16)AZOS_FLT_ACTIVE_FULL),
                        azos_fault_source(os, AZOS_NO_PARTITION, AZOS_NO_PROCESS), (azos_s32)code,
                        AZOS_SITE, &r);
            append(os, &r);
        }
    }
    return logged;
}

/**
 * @brief Record a fault attributed to a partition and process.
 *
 * @llr LLR-AZOS-FLT-018 azos_fault_at shall do nothing and return false for a NULL instance or
 *      site or an uninitialised instance.
 * @llr LLR-AZOS-FLT-019 Otherwise it shall note the detection (LLR-AZOS-FLT-015 to
 *      LLR-AZOS-FLT-017) with the code's severity (LLR-AZOS-FLT-010) and the source of the
 *      partition and process, and return whether it was logged.
 * @llr LLR-AZOS-FLT-020 For a code that no catalogue has (code 0 included), it shall also note an
 *      AZOS_FLT_CODE_UNKNOWN detection at the same source and site whose detail is the code.
 * @trace HLR-AZOS-055, HLR-AZOS-056, HLR-AZOS-059
 */
azos_bool azos_fault_at(azos_t *os, azos_u16 code, azos_u8 partition, azos_u8 process,
                        azos_s32 detail, const azos_site_t *site)
{
    azos_bool logged = AZOS_FALSE;
    if ((os != NULL) && (os->cfg != NULL) && (site != NULL)) {
        const azos_fault_def_t *d = (code != 0u) ? azos_fault_def(os, code) : NULL;
        azos_u16 src = azos_fault_source(os, partition, process);
        if (d != NULL) {
            logged = note(os, code, d->severity, src, detail, site);
        } else {
            logged = note(os, code, (azos_u8)AZOS_FAULT_UNKNOWN_SEV, src, detail, site);
            (void)note(os, (azos_u16)AZOS_FLT_CODE_UNKNOWN,
                       severity_of(os, (azos_u16)AZOS_FLT_CODE_UNKNOWN),
                       src, (azos_s32)code, site);
        }
    }
    return logged;
}

/**
 * @brief Record a fault detected at a site (use AZOS_FAULT to fill the site).
 *
 * @llr LLR-AZOS-FLT-021 azos_fault_raise shall return false for a NULL instance, and otherwise
 *      apply azos_fault_at with the running partition and process.
 * @trace HLR-AZOS-055
 */
azos_bool azos_fault_raise(azos_t *os, azos_u16 code, azos_s32 detail, const azos_site_t *site)
{
    azos_bool logged = AZOS_FALSE;
    if (os != NULL) {
        logged = azos_fault_at(os, code, os->current_partition, os->current_process, detail, site);
    }
    return logged;
}

/**
 * @brief Record a fault detected by a service that only reads the instance.
 *
 * The services that read the instance take it as const; the fault log is written through the
 * instance's own pointer, which azos_init sets, never through a cast.
 *
 * @llr LLR-AZOS-FLT-040 azos_fault_raise_ro shall return false for a NULL instance or one whose
 *      own pointer does not designate it (an instance azos_init has not set up, or a copy), and
 *      otherwise apply azos_fault_raise to the instance through its own pointer.
 * @trace HLR-AZOS-055
 */
azos_bool azos_fault_raise_ro(const azos_t *os, azos_u16 code, azos_s32 detail,
                              const azos_site_t *site)
{
    azos_bool logged = AZOS_FALSE;
    if ((os != NULL) && (os->self == os)) {
        logged = azos_fault_raise(os->self, code, detail, site);
    }
    return logged;
}

/**
 * @brief Number of records ever written to the RAM log.
 *
 * @llr LLR-AZOS-FLT-022 azos_fault_count shall return the number of records ever written, or
 *      zero for NULL.
 * @trace HLR-AZOS-058
 */
azos_u32 azos_fault_count(const azos_t *os)
{
    return (os == NULL) ? 0u : os->flog.total;
}

/**
 * @brief Read a record of the RAM log by age (0 = newest).
 *
 * @llr LLR-AZOS-FLT-023 azos_fault_read shall return AZOS_E_PARAM for a NULL argument, recording
 *      fault AZOS_FLT_LOG_READ_PARAM, or an age not below the number of records held, recording
 *      fault AZOS_FLT_LOG_READ_AGE; otherwise it shall copy the record written age records
 *      before the newest and return AZOS_E_CRC when its CRC does not match its contents,
 *      recording fault AZOS_FLT_LOG_RECORD_CRC, else AZOS_OK (detail of each: the age;
 *      LLR-AZOS-FLT-040).
 * @trace HLR-AZOS-055, HLR-AZOS-058
 */
azos_status_t azos_fault_read(const azos_t *os, azos_u32 age, azos_fault_record_t *out)
{
    azos_status_t st = AZOS_OK;
    if ((os == NULL) || (out == NULL)) {
        (void)AZOS_FAULT_RO(os, (azos_u16)AZOS_FLT_LOG_READ_PARAM, azos_u32_to_s32(age));
        st = AZOS_E_PARAM;
    } else {
        const azos_fault_log_t *f = &os->flog;
        azos_u32 held = (f->total < AZOS_FAULT_LOG_DEPTH) ? f->total : AZOS_FAULT_LOG_DEPTH;
        if (age >= held) {
            (void)AZOS_FAULT_RO(os, (azos_u16)AZOS_FLT_LOG_READ_AGE, azos_u32_to_s32(age));
            st = AZOS_E_PARAM;
        } else {
            *out = f->log[(f->total - 1u - age) % AZOS_FAULT_LOG_DEPTH];
            if (record_crc(out) != out->crc) {
                (void)AZOS_FAULT_RO(os, (azos_u16)AZOS_FLT_LOG_RECORD_CRC, azos_u32_to_s32(age));
                st = AZOS_E_CRC;
            }
        }
    }
    return st;
}

/**
 * @brief Fault log status.
 *
 * @llr LLR-AZOS-FLT-024 azos_fault_status shall return AZOS_E_PARAM for a NULL argument, and
 *      otherwise give the records written and held, overflows, repeats, the number of active
 *      faults (table entries plus the active overflow and table-full faults) and their highest
 *      severity, and the NVM depth, records written, records pending, write errors and records
 *      lost.
 * @trace HLR-AZOS-056, HLR-AZOS-057, HLR-AZOS-058
 */
azos_status_t azos_fault_status(const azos_t *os, azos_fault_status_t *out)
{
    azos_status_t st = AZOS_OK;
    if ((os == NULL) || (out == NULL)) {
        (void)AZOS_FAULT_RO(os, (azos_u16)AZOS_FLT_LOG_STATUS_PARAM, 0);
        st = AZOS_E_PARAM;
    } else {
        const azos_fault_log_t *f = &os->flog;
        azos_u8 worst = (azos_u8)AZOS_SEV_INFO;
        azos_u32 i;
        for (i = 0u; i < AZOS_FAULT_ACTIVE_MAX; i++) {
            if (f->active[i].active && (f->active[i].severity > worst)) {
                worst = f->active[i].severity;
            }
        }
        if ((f->overflow_active || f->full_active) && (worst < (azos_u8)AZOS_SEV_ADVISORY)) {
            worst = (azos_u8)AZOS_SEV_ADVISORY;
        }
        out->records = f->total;
        out->held = (f->total < AZOS_FAULT_LOG_DEPTH) ? f->total : AZOS_FAULT_LOG_DEPTH;
        out->overflows = f->overflows;
        out->repeats = f->repeats;
        out->active = f->n_active + (f->overflow_active ? 1u : 0u) + (f->full_active ? 1u : 0u);
        out->worst_active = worst;
        out->nvm_depth = f->nvm_depth;
        out->nvm_records = f->nvm_written;
        out->nvm_pending = (f->nvm_depth > 0u) ? (f->total - f->nvm_next) : 0u;
        out->nvm_errors = f->nvm_errors;
        out->nvm_lost = f->nvm_lost;
    }
    return st;
}

/**
 * @brief Read an entry of the active-fault table.
 *
 * @llr LLR-AZOS-FLT-025 azos_fault_active_read shall return AZOS_E_PARAM for a NULL argument or
 *      an index not below AZOS_FAULT_ACTIVE_MAX, AZOS_E_EMPTY for a free entry, and otherwise
 *      copy the entry.
 * @trace HLR-AZOS-056
 */
azos_status_t azos_fault_active_read(const azos_t *os, azos_u8 index, azos_fault_active_t *out)
{
    azos_status_t st = AZOS_OK;
    if ((os == NULL) || (out == NULL) || (index >= AZOS_FAULT_ACTIVE_MAX)) {
        (void)AZOS_FAULT_RO(os, (azos_u16)AZOS_FLT_LOG_ACTIVE_PARAM, (azos_s32)index);
        st = AZOS_E_PARAM;
    } else if (os->flog.active[index].code == 0u) {
        st = AZOS_E_EMPTY;
    } else {
        *out = os->flog.active[index];
    }
    return st;
}

/**
 * @brief Whether the caller may clear or erase faults.
 *
 * @llr LLR-AZOS-FLT-026 Clearing and erasing faults shall be allowed outside any partition and
 *      to the partitions named in the configuration's fault authority, and refused to others.
 * @trace HLR-AZOS-056
 */
static azos_bool may_clear(const azos_t *os)
{
    azos_u8 p = os->current_partition;
    return (p == AZOS_NO_PARTITION) ||
           ((p < AZOS_U16_BITS) && ((((azos_u32)os->cfg->fault_authority >> p) & 1u) != 0u));
}

/**
 * @brief Clear an active fault, so that its next detection is logged again.
 *
 * @llr LLR-AZOS-FLT-027 azos_fault_clear shall return AZOS_E_PARAM for a NULL or uninitialised
 *      instance and AZOS_E_ACCESS for a caller without fault authority, recording fault
 *      AZOS_FLT_LOG_CLEAR_ACCESS (detail: the code).
 * @llr LLR-AZOS-FLT-028 For AZOS_FLT_LOG_OVERFLOW or AZOS_FLT_ACTIVE_FULL (any source) it shall
 *      make that fault inactive; for another code it shall return AZOS_E_PARAM when no entry
 *      holds the code and source, recording fault AZOS_FLT_LOG_CLEAR_UNKNOWN (detail: the code),
 *      and otherwise make the entry inactive, keeping its occurrence count. Clearing any fault
 *      shall also make the table-full fault inactive.
 * @trace HLR-AZOS-056
 */
azos_status_t azos_fault_clear(azos_t *os, azos_u16 code, azos_u16 source)
{
    azos_status_t st = AZOS_OK;
    if ((os == NULL) || (os->cfg == NULL)) {
        st = AZOS_E_PARAM; /* rules: allow FAULT -- no initialised instance, no fault log */
    } else if (!may_clear(os)) {
        (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_LOG_CLEAR_ACCESS, (azos_s32)code);
        st = AZOS_E_ACCESS;
    } else if (code == (azos_u16)AZOS_FLT_LOG_OVERFLOW) {
        os->flog.overflow_active = AZOS_FALSE;
    } else if (code == (azos_u16)AZOS_FLT_ACTIVE_FULL) {
        os->flog.full_active = AZOS_FALSE;
    } else {
        azos_fault_active_t *e = find_entry(os, code, source);
        if (e == NULL) {
            (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_LOG_CLEAR_UNKNOWN, (azos_s32)code);
            st = AZOS_E_PARAM;
        } else {
            if (e->active) {
                e->active = AZOS_FALSE;
                os->flog.n_active--;
            }
            os->flog.full_active = AZOS_FALSE;
        }
    }
    return st;
}

/**
 * @brief Clear every active fault.
 *
 * @llr LLR-AZOS-FLT-029 azos_fault_clear_all shall return the errors of LLR-AZOS-FLT-027, with
 *      fault AZOS_FLT_LOG_CLEAR_ALL_ACCESS recorded for a caller without fault authority, and
 *      otherwise make every fault inactive, keeping the occurrence counts.
 * @trace HLR-AZOS-056
 */
azos_status_t azos_fault_clear_all(azos_t *os)
{
    azos_status_t st = AZOS_OK;
    if ((os == NULL) || (os->cfg == NULL)) {
        st = AZOS_E_PARAM; /* rules: allow FAULT -- no initialised instance, no fault log */
    } else if (!may_clear(os)) {
        (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_LOG_CLEAR_ALL_ACCESS, 0);
        st = AZOS_E_ACCESS;
    } else {
        azos_u32 i;
        for (i = 0u; i < AZOS_FAULT_ACTIVE_MAX; i++) {
            os->flog.active[i].active = AZOS_FALSE;
        }
        os->flog.n_active = 0u;
        os->flog.overflow_active = AZOS_FALSE;
        os->flog.full_active = AZOS_FALSE;
    }
    return st;
}

/**
 * @brief Write the header of the NVM log.
 *
 * @llr LLR-AZOS-FLT-030 The NVM header shall hold, little-endian, AZOS_FAULT_NVM_MAGIC,
 *      AZOS_FAULT_NVM_FORMAT, the depth, the records ever written, a zero half-word and the
 *      CRC-16 of the bytes before it, and be written at offset 0.
 * @trace HLR-AZOS-058
 */
static azos_bool nvm_header_write(const azos_t *os, azos_u32 written)
{
    azos_u8 h[AZOS_FAULT_NVM_HDR_BYTES];
    azos_store_le32(&h[AZOS_FAULT_NVM_HDR_MAGIC], AZOS_FAULT_NVM_MAGIC);
    azos_store_le16(&h[AZOS_FAULT_NVM_HDR_FORMAT], (azos_u16)AZOS_FAULT_NVM_FORMAT);
    azos_store_le16(&h[AZOS_FAULT_NVM_HDR_DEPTH], (azos_u16)os->flog.nvm_depth);
    azos_store_le32(&h[AZOS_FAULT_NVM_HDR_WRITTEN], written);
    azos_store_le16(&h[AZOS_FAULT_NVM_HDR_RESERVED], 0u);
    azos_store_le16(&h[AZOS_FAULT_NVM_HDR_CRC],
                    azos_crc16((azos_u16)AZOS_CRC16_INIT, h, AZOS_FAULT_NVM_HDR_CRC));
    return os->port->nvm_write(os->port->ctx, 0u, h, AZOS_FAULT_NVM_HDR_BYTES);
}

/**
 * @brief Open the fault log in non-volatile memory.
 *
 * @llr LLR-AZOS-FLT-031 At initialisation the NVM depth shall be zero when the port lacks an NVM
 *      read or write service or gives fewer bytes than one header and one record, and otherwise
 *      the number of whole records after the header, at most AZOS_FAULT_NVM_DEPTH_MAX.
 * @llr LLR-AZOS-FLT-032 When the NVM header can be read and has the magic number, format, depth
 *      and a matching CRC, the fault log shall continue after the records it says were written;
 *      otherwise it shall start with no record and write a new header.
 * @trace HLR-AZOS-058
 */
void azos_fault_init(azos_t *os)
{
    const azos_port_t *port = os->port;
    azos_fault_log_t *f = &os->flog;
    f->nvm_depth = 0u;
    f->nvm_written = 0u;
    if ((port->nvm_read != NULL) && (port->nvm_write != NULL) &&
        (port->nvm_bytes >= (AZOS_FAULT_NVM_HDR_BYTES + AZOS_FAULT_REC_BYTES))) {
        azos_u8 h[AZOS_FAULT_NVM_HDR_BYTES];
        azos_u32 depth = (port->nvm_bytes - AZOS_FAULT_NVM_HDR_BYTES) / AZOS_FAULT_REC_BYTES;
        f->nvm_depth = (depth < AZOS_FAULT_NVM_DEPTH_MAX) ? depth : AZOS_FAULT_NVM_DEPTH_MAX;
        if (port->nvm_read(port->ctx, 0u, h, AZOS_FAULT_NVM_HDR_BYTES) &&
            (azos_load_le32(&h[AZOS_FAULT_NVM_HDR_MAGIC]) == AZOS_FAULT_NVM_MAGIC) &&
            (azos_load_le16(&h[AZOS_FAULT_NVM_HDR_FORMAT]) == AZOS_FAULT_NVM_FORMAT) &&
            (azos_load_le16(&h[AZOS_FAULT_NVM_HDR_DEPTH]) == f->nvm_depth) &&
            (azos_load_le16(&h[AZOS_FAULT_NVM_HDR_CRC]) ==
             azos_crc16((azos_u16)AZOS_CRC16_INIT, h, AZOS_FAULT_NVM_HDR_CRC))) {
            f->nvm_written = azos_load_le32(&h[AZOS_FAULT_NVM_HDR_WRITTEN]);
        } else if (!nvm_header_write(os, 0u)) {
            f->nvm_errors++;
        } else {
            /* new log */
        }
    }
}

/**
 * @brief Write the oldest RAM record not yet in NVM.
 *
 * @llr LLR-AZOS-FLT-033 When more records are pending than the RAM log holds, the fault log shall
 *      count the overwritten ones as lost, continue with the oldest record held and note an
 *      AZOS_FLT_NVM_LOST detection, attributed to the module, whose detail is the records lost so
 *      far.
 * @llr LLR-AZOS-FLT-034 It shall then write the oldest pending record, encoded with its stored CRC
 *      (LLR-AZOS-FLT-005), to the NVM slot after the newest one (slot = records written modulo
 *      the depth) and the header with one more record written. When both writes succeed the
 *      record shall stop being pending; otherwise it shall stay pending, a write error shall be
 *      counted and an AZOS_FLT_NVM_WRITE detection noted whose detail is the slot's offset.
 * @trace HLR-AZOS-058
 *
 * @return True when a record was written.
 */
static azos_bool nvm_put(azos_t *os)
{
    azos_fault_log_t *f = &os->flog;
    azos_bool ok = AZOS_FALSE;
    azos_u16 module = azos_fault_source(os, AZOS_NO_PARTITION, AZOS_NO_PROCESS);
    if ((f->total - f->nvm_next) > AZOS_FAULT_LOG_DEPTH) {
        azos_u32 first = f->total - AZOS_FAULT_LOG_DEPTH;
        f->nvm_lost += first - f->nvm_next;
        f->nvm_next = first;
        (void)note(os, (azos_u16)AZOS_FLT_NVM_LOST,
                   severity_of(os, (azos_u16)AZOS_FLT_NVM_LOST), module,
                   azos_u32_to_s32(f->nvm_lost), AZOS_SITE);
        if ((f->total - f->nvm_next) > AZOS_FAULT_LOG_DEPTH) {
            f->nvm_next = f->total - AZOS_FAULT_LOG_DEPTH;
        }
    }
    if (f->nvm_next < f->total) {
        azos_u8 buf[AZOS_FAULT_REC_BYTES];
        azos_u32 offset = AZOS_FAULT_NVM_HDR_BYTES +
                          ((f->nvm_written % f->nvm_depth) * AZOS_FAULT_REC_BYTES);
        azos_fault_encode(&f->log[f->nvm_next % AZOS_FAULT_LOG_DEPTH], buf);
        ok = os->port->nvm_write(os->port->ctx, offset, buf, AZOS_FAULT_REC_BYTES) &&
             nvm_header_write(os, f->nvm_written + 1u);
        if (ok) {
            f->nvm_written++;
            f->nvm_next++;
        } else {
            f->nvm_errors++;
            (void)note(os, (azos_u16)AZOS_FLT_NVM_WRITE,
                       severity_of(os, (azos_u16)AZOS_FLT_NVM_WRITE),
                       module, azos_u32_to_s32(offset), AZOS_SITE);
        }
    }
    return ok;
}

/**
 * @brief Write one pending record to NVM (AZOS calls this in slack time).
 *
 * @llr LLR-AZOS-FLT-035 Each NVM step shall write at most one pending record
 *      (LLR-AZOS-FLT-033, LLR-AZOS-FLT-034) and do nothing when the NVM depth is zero or no
 *      record is pending.
 * @trace HLR-AZOS-058
 */
void azos_fault_nvm_step(azos_t *os)
{
    if ((os->flog.nvm_depth > 0u) && (os->flog.nvm_next < os->flog.total)) {
        (void)nvm_put(os);
    }
}

/**
 * @brief Write every pending record to NVM.
 *
 * @llr LLR-AZOS-FLT-036 azos_fault_flush shall return AZOS_E_PARAM for a NULL or uninitialised
 *      instance and AZOS_E_STATE when the NVM depth is zero, recording fault
 *      AZOS_FLT_LOG_FLUSH_NO_NVM; otherwise it shall write pending records until none is
 *      pending, a write fails or AZOS_FAULT_FLUSH_MAX writes were tried, and return AZOS_OK when
 *      none is pending, else record fault AZOS_FLT_LOG_FLUSH_INCOMPLETE (detail: records
 *      pending) and return AZOS_E_STATE.
 * @trace HLR-AZOS-058
 */
azos_status_t azos_fault_flush(azos_t *os)
{
    azos_status_t st = AZOS_OK;
    if ((os == NULL) || (os->cfg == NULL)) {
        st = AZOS_E_PARAM; /* rules: allow FAULT -- no initialised instance, no fault log */
    } else if (os->flog.nvm_depth == 0u) {
        (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_LOG_FLUSH_NO_NVM, 0);
        st = AZOS_E_STATE;
    } else {
        azos_bool ok = AZOS_TRUE;
        azos_u32 n;
        for (n = 0u;
             ok && (os->flog.nvm_next < os->flog.total) && (n < AZOS_FAULT_FLUSH_MAX);
             n++) {
            ok = nvm_put(os);
        }
        if (os->flog.nvm_next < os->flog.total) {
            (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_LOG_FLUSH_INCOMPLETE,
                             azos_u32_to_s32(os->flog.total - os->flog.nvm_next));
            st = AZOS_E_STATE;
        }
    }
    return st;
}

/**
 * @brief Erase the fault log (maintenance, after the log has been read out).
 *
 * @llr LLR-AZOS-FLT-037 azos_fault_erase shall return the errors of LLR-AZOS-FLT-027, with fault
 *      AZOS_FLT_LOG_ERASE_ACCESS recorded for a caller without fault authority, and otherwise
 *      empty the RAM log and the active-fault table, clear its counters and, when
 *      there is NVM, write a header with no record written (counting a write error when that
 *      fails).
 * @trace HLR-AZOS-056, HLR-AZOS-058
 */
azos_status_t azos_fault_erase(azos_t *os)
{
    azos_status_t st = AZOS_OK;
    if ((os == NULL) || (os->cfg == NULL)) {
        st = AZOS_E_PARAM; /* rules: allow FAULT -- no initialised instance, no fault log */
    } else if (!may_clear(os)) {
        (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_LOG_ERASE_ACCESS, 0);
        st = AZOS_E_ACCESS;
    } else {
        azos_fault_log_t *f = &os->flog;
        azos_u32 depth = f->nvm_depth;
        azos_u32 errors = f->nvm_errors;
        azos_u32 i;
        for (i = 0u; i < AZOS_FAULT_ACTIVE_MAX; i++) {
            f->active[i].code = 0u;
            f->active[i].active = AZOS_FALSE;
            f->active[i].occurrences = 0u;
        }
        f->total = 0u;
        f->overflows = 0u;
        f->repeats = 0u;
        f->n_active = 0u;
        f->overflow_active = AZOS_FALSE;
        f->full_active = AZOS_FALSE;
        f->nvm_written = 0u;
        f->nvm_next = 0u;
        f->nvm_lost = 0u;
        if ((depth > 0u) && !nvm_header_write(os, 0u)) {
            errors++;
        }
        f->nvm_errors = errors;
    }
    return st;
}

/**
 * @brief Number of records held in the NVM log.
 *
 * @llr LLR-AZOS-FLT-038 azos_fault_nvm_count shall return the smaller of the records ever
 *      written to NVM and the NVM depth, or zero for NULL.
 * @trace HLR-AZOS-058
 */
azos_u32 azos_fault_nvm_count(const azos_t *os)
{
    azos_u32 n = 0u;
    if (os != NULL) {
        n = (os->flog.nvm_written < os->flog.nvm_depth) ? os->flog.nvm_written : os->flog.nvm_depth;
    }
    return n;
}

/**
 * @brief Read a record of the NVM log by age (0 = newest), for maintenance.
 *
 * @llr LLR-AZOS-FLT-039 azos_fault_nvm_read shall return AZOS_E_PARAM for a NULL argument
 *      (fault AZOS_FLT_LOG_NVM_READ_PARAM) or an age not below azos_fault_nvm_count (fault
 *      AZOS_FLT_LOG_NVM_READ_AGE), AZOS_E_STATE when the NVM depth is zero (fault
 *      AZOS_FLT_LOG_NVM_READ_NO_NVM) or the read fails (fault AZOS_FLT_LOG_NVM_READ_FAIL, detail:
 *      the NVM offset); otherwise it shall decode the record written age records before the
 *      newest (LLR-AZOS-FLT-006) and return AZOS_E_CRC when its CRC does not match (fault
 *      AZOS_FLT_LOG_NVM_RECORD_CRC), else AZOS_OK. It shall record each fault named
 *      (LLR-AZOS-FLT-040), with the age as detail unless another is given.
 * @trace HLR-AZOS-058
 */
azos_status_t azos_fault_nvm_read(const azos_t *os, azos_u32 age, azos_fault_record_t *out)
{
    azos_status_t st = AZOS_OK;
    if ((os == NULL) || (out == NULL) || (os->cfg == NULL)) {
        (void)AZOS_FAULT_RO(os, (azos_u16)AZOS_FLT_LOG_NVM_READ_PARAM, azos_u32_to_s32(age));
        st = AZOS_E_PARAM;
    } else if (os->flog.nvm_depth == 0u) {
        (void)AZOS_FAULT_RO(os, (azos_u16)AZOS_FLT_LOG_NVM_READ_NO_NVM, azos_u32_to_s32(age));
        st = AZOS_E_STATE;
    } else if (age >= azos_fault_nvm_count(os)) {
        (void)AZOS_FAULT_RO(os, (azos_u16)AZOS_FLT_LOG_NVM_READ_AGE, azos_u32_to_s32(age));
        st = AZOS_E_PARAM;
    } else {
        const azos_fault_log_t *f = &os->flog;
        azos_u8 buf[AZOS_FAULT_REC_BYTES];
        azos_u32 slot = (f->nvm_written - 1u - age) % f->nvm_depth;
        azos_u32 offset = AZOS_FAULT_NVM_HDR_BYTES + (slot * AZOS_FAULT_REC_BYTES);
        if (!os->port->nvm_read(os->port->ctx, offset, buf, AZOS_FAULT_REC_BYTES)) {
            (void)AZOS_FAULT_RO(os, (azos_u16)AZOS_FLT_LOG_NVM_READ_FAIL, azos_u32_to_s32(offset));
            st = AZOS_E_STATE;
        } else {
            decode(buf, out);
            if (azos_crc16((azos_u16)AZOS_CRC16_INIT, buf, AZOS_FAULT_REC_CRC_BYTES) != out->crc) {
                (void)AZOS_FAULT_RO(os, (azos_u16)AZOS_FLT_LOG_NVM_RECORD_CRC,
                                    azos_u32_to_s32(age));
                st = AZOS_E_CRC;
            }
        }
    }
    return st;
}
