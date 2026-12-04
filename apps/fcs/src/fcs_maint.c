/**
 * @file fcs_maint.c
 * @brief Partition P2: maintenance mode, maintenance-port commands and the NVM fault log.
 *
 * The maintenance port carries text lines. The airborne code formats text with the small
 * helpers below instead of the C library's formatted I/O.
 */
#include <stddef.h>
#include <string.h>

#include "fcs_fault_log.h"
#include "fcs_internal.h"
#include "fcs_maint_params.h"
#include "fcs_ser.h"
#include "fcs_util.h"

/* The fault records end before the AZOS fault-log window of the lane's NVM. */
AZOS_STATIC_ASSERT((LOG_REC_ADDR + (LOG_CAP * LOG_REC_BYTES)) <= FCS_NVM_AZOS_LOG_ADDR, fault_log_fits_nvm);
/* The faultlog reply (header, two lines per record, END) fits the reply queue. */
AZOS_STATIC_ASSERT((LOG_LIST + LOG_LIST + 1u + 1u) <= LNP_MAINT_RSP_DEPTH, faultlog_reply_fits);

/** Text line under construction. */
typedef struct {
    azos_char *buf;      /**< Destination. */
    azos_u32 size;  /**< Capacity including the terminator. */
    azos_u32 len;   /**< Characters written. */
} line_t;

/**
 * @brief Append a string to a line.
 *
 * @llr LLR-FCS-MNT-001 put_s shall append characters of the string while room remains for the
 *      terminator, keeping the line terminated.
 * @trace HLR-FCS-082
 */
static void put_s(line_t *ln, const azos_char *s)
{
    azos_u32 i = 0u;
    while ((s[i] != '\0') && ((ln->len + 1u) < ln->size)) {
        ln->buf[ln->len] = s[i];
        ln->len++;
        i++;
    }
    ln->buf[ln->len] = '\0';
}

/**
 * @brief Append an unsigned decimal number.
 *
 * @llr LLR-FCS-MNT-002 put_u shall append the decimal digits of the value without leading zeros.
 * @trace HLR-FCS-082
 */
static void put_u(line_t *ln, azos_u32 v)
{
    azos_char d[MNT_U32_DIGITS + 1u];
    azos_u8 n = 0u;
    azos_char s[MNT_DIGIT_STR] = { '\0', '\0' };
    do {
        d[n] = (azos_char)('0' + (azos_char)(v % MNT_DEC_BASE));
        n++;
        v /= MNT_DEC_BASE;
    } while ((v != 0u) && (n < MNT_U32_DIGITS));
    while (n > 0u) {
        n--;
        s[0] = d[n];
        put_s(ln, s);
    }
}

/**
 * @brief Append a value with a sign and three decimals.
 *
 * @llr LLR-FCS-MNT-003 put_f3 shall append the value rounded to three decimals with a leading
 *      sign, limited to +-999999.
 * @trace HLR-FCS-082
 */
static void put_f3(line_t *ln, azos_f32 v)
{
    azos_f32 a = fcs_clamp(fcs_absf(v), 0.0f, MNT_F3_MAX);
    azos_u32 m = (azos_u32)((a * (azos_f32)MNT_F3_SCALE) + MNT_ROUND_HALF);
    azos_u32 frac = m % MNT_F3_SCALE;
    put_s(ln, (v < 0.0f) ? "-" : "+");
    put_u(ln, m / MNT_F3_SCALE);
    put_s(ln, ".");
    if (frac < (MNT_F3_SCALE / MNT_DEC_BASE)) {
        put_s(ln, "0");
    }
    if (frac < MNT_DEC_BASE) {
        put_s(ln, "0");
    }
    put_u(ln, frac);
}

/**
 * @brief Append a 32-bit hexadecimal number.
 *
 * @llr LLR-FCS-MNT-004 put_x shall append "0x" and the given number of upper-case hexadecimal
 *      digits of the value (its low digits, at most MNT_HEX_DIGITS).
 * @trace HLR-FCS-082
 */
static void put_x(line_t *ln, azos_u32 v, azos_u32 digits)
{
    static const azos_char k_hex[] = "0123456789ABCDEF";
    azos_char s[MNT_HEX_PREFIX + MNT_HEX_DIGITS + 1u];
    azos_u32 n = (digits < MNT_HEX_DIGITS) ? digits : MNT_HEX_DIGITS;
    azos_u32 i;
    s[0] = '0';
    s[1] = 'x';
    for (i = 0u; i < n; i++) {
        s[MNT_HEX_PREFIX + i] = k_hex[(v >> (((n - 1u) - i) * MNT_NIBBLE_BITS)) & MNT_NIBBLE_MASK];
    }
    s[MNT_HEX_PREFIX + n] = '\0';
    put_s(ln, s);
}

/** Maintenance message of a fault code. */
typedef struct {
    azos_u16 code;           /**< FCS fault code. */
    const azos_char *name;   /**< Maintenance message (maint in faults/fcs.ini). */
} fault_name_t;

/** Expand an FCS_FAULTS_MAINT entry into a fault_name_t initialiser. */
#define FCS_MAINT_NAME(sym, code, maint) { (azos_u16)(code), (maint) },

/** Every FCS fault code with its maintenance message, generated from the catalogue. */
static const fault_name_t k_fault_names[] = { FCS_FAULTS_MAINT(FCS_MAINT_NAME) };

/** Entries of k_fault_names. */
#define FAULT_NAMES ((azos_size)(sizeof(k_fault_names) / sizeof(k_fault_names[0])))

/**
 * @brief Text name of a fault code.
 *
 * @llr LLR-FCS-MNT-005 fcs_fault_name shall return the maintenance message that the FCS fault
 *      catalogue gives the code (FCS_FAULTS_MAINT, generated from faults/fcs.ini) and "FAULT" for
 *      a code the catalogue does not have.
 * @llr LLR-FCS-MNT-601 fcs_fault_name shall name each actuator and MCE fault code (FLT_MCE_*,
 *      FLT_ACT_*) distinctly.
 * @llr LLR-FCS-MNT-602 fcs_fault_name shall name each CCDL message fault (FLT_CCDL_*) and the FMS
 *      lane disagreement (FLT_FMS_DISAGREE) distinctly.
 * @trace HLR-FCS-062, HLR-FCS-179, HLR-FCS-202, HLR-FCS-211, HLR-FCS-213
 */
const azos_char *fcs_fault_name(azos_u16 code)
{
    const azos_char *n = "FAULT";
    azos_size i;
    for (i = 0u; i < FAULT_NAMES; i++) {
        if (k_fault_names[i].code == code) {
            n = k_fault_names[i].name;
        }
    }
    return n;
}

/**
 * @brief Text name of a flight phase.
 *
 * @llr LLR-FCS-MNT-006 phase_name shall return the name of each phase and "?" otherwise.
 * @trace HLR-FCS-082
 */
static const azos_char *phase_name(azos_u8 ph)
{
    static const azos_char *const k_names[PH_COUNT] = {
        "POWER_UP", "PBIT", "GROUND_OFF", "MAINTENANCE", "ENGINE_START", "GROUND_IDLE",
        "GROUND_RUN", "TAKEOFF", "HOVER", "FORWARD_FLIGHT", "LANDING", "AUTOROTATION",
        "SHUTDOWN", "PBIT_FAIL"
    };
    return (ph < (azos_u8)PH_COUNT) ? k_names[ph] : "?";
}

/**
 * @brief Text name of a BIT status.
 *
 * @llr LLR-FCS-MNT-007 bit_name shall return IDLE, RUNNING, PASS or FAIL.
 * @trace HLR-FCS-082
 */
static const azos_char *bit_name(fcs_bit_status_t b)
{
    const azos_char *n = "IDLE";
    if (b == BIT_RUNNING) {
        n = "RUNNING";
    } else if (b == BIT_PASS) {
        n = "PASS";
    } else if (b == BIT_FAIL) {
        n = "FAIL";
    } else {
        /* idle */
    }
    return n;
}

/**
 * @brief Send one maintenance reply line.
 *
 * @llr LLR-FCS-MNT-008 fcs_maint_reply shall send the text, truncated to HAL_MAINT_MAX - 1
 *      characters, as one message on the maintenance reply queue; a full queue drops it.
 * @trace HLR-FCS-082
 */
void fcs_maint_reply(fcs_lane_t *l, const azos_char *text)
{
    msg_maint_line_t m;
    line_t ln;
    (void)memset(&m, 0, sizeof(m));
    ln.buf = m.text;
    ln.size = (azos_u32)sizeof(m.text);
    ln.len = 0u;
    put_s(&ln, text);
    (void)azos_queuing_send(l->os, PORT_MAINT_RSP, &m, (azos_u16)sizeof(m));
}

/* ---- Fault log ----------------------------------------------------------------------------- */

/**
 * @brief Write the fault-log header from the P2 state.
 *
 * @llr LLR-FCS-LOG-001 write_header shall serialise byte by byte (fcs_ser.h, LOG_HDR_BYTES) the
 *      marker, LOG_VERSION, record count, head, power cycles, next sequence number and a CRC-32
 *      of these, and write them to NVM.
 * @trace HLR-FCS-062, HLR-FCS-214
 */
static void write_header(const fcs_lane_t *l)
{
    const fcs_p2_t *p2 = &l->p2;
    azos_u8 b[LOG_HDR_BYTES];
    fcs_wr_t w;
    fcs_wr_init(&w, b, (azos_u16)LOG_HDR_BYTES);
    fcs_wr_u32(&w, LOG_MAGIC);
    fcs_wr_u16(&w, (azos_u16)LOG_VERSION);
    fcs_wr_u16(&w, p2->log_count);
    fcs_wr_u16(&w, p2->log_head);
    fcs_wr_u16(&w, p2->power_cycles);
    fcs_wr_u32(&w, p2->log_seq);
    fcs_wr_crc(&w);
    (void)l->hal->ops->nvm_write(l->hal->ctx, LOG_HDR_ADDR, b, (azos_u32)w.n);
}

/**
 * @brief Open the fault log at power-up.
 *
 * @llr LLR-FCS-LOG-002 fcs_log_init shall read and deserialise the header; when the read fails,
 *      or its marker or CRC is wrong, or its version is not LOG_VERSION, LOG_VERSION_V2 or
 *      LOG_VERSION_V1, or (version LOG_VERSION) its count or head exceeds LOG_CAP, the log shall
 *      be formatted empty with the sequence number 1 and no power cycle. A version LOG_VERSION_V1
 *      (8-bit fault codes) or LOG_VERSION_V2 (records without the detection site) header shall
 *      keep its power-cycle count and sequence number and erase its records (count and head 0).
 *      It shall then add one to the power-cycle count and write the header (LOG_VERSION).
 * @trace HLR-FCS-062, HLR-FCS-214
 */
void fcs_log_init(fcs_lane_t *l)
{
    fcs_p2_t *p2 = &l->p2;
    azos_u8 b[LOG_HDR_BYTES];
    fcs_rd_t r;
    azos_u32 magic;
    azos_u16 version;
    azos_u16 count;
    azos_u16 head;
    azos_u16 cycles;
    azos_u32 seq;
    azos_bool ok;
    (void)memset(b, 0, sizeof(b));
    ok = (l->hal->ops->nvm_read(l->hal->ctx, LOG_HDR_ADDR, b, (azos_u32)LOG_HDR_BYTES) == HAL_OK) &&
         fcs_crc_ok(b, (azos_u16)LOG_HDR_BYTES);
    fcs_rd_init(&r, b, (azos_u16)LOG_HDR_BYTES);
    magic = fcs_rd_u32(&r);
    version = fcs_rd_u16(&r);
    count = fcs_rd_u16(&r);
    head = fcs_rd_u16(&r);
    cycles = fcs_rd_u16(&r);
    seq = fcs_rd_u32(&r);
    ok = ok && (magic == LOG_MAGIC);
    p2->log_count = 0u;
    p2->log_head = 0u;
    p2->log_seq = 1u;
    p2->power_cycles = 0u;
    if (ok && (version == (azos_u16)LOG_VERSION) && (count <= LOG_CAP) && (head < LOG_CAP)) {
        p2->log_count = count;
        p2->log_head = head;
        p2->log_seq = seq;
        p2->power_cycles = cycles;
    } else if (ok && ((version == (azos_u16)LOG_VERSION_V1) || (version == (azos_u16)LOG_VERSION_V2))) {
        /* migration: the older records (8-bit codes; no detection site) do not fit this layout;
           erase them */
        p2->log_seq = seq;
        p2->power_cycles = cycles;
    } else {
        /* no valid log: formatted empty */
    }
    p2->power_cycles++;
    write_header(l);
}

/**
 * @brief Write the oldest queued fault to the log.
 *
 * @llr LLR-FCS-LOG-003 fcs_log_write_pending shall, when a fault is queued, remove the oldest
 *      from the queue and write a record, serialised byte by byte (fcs_ser.h, LOG_REC_BYTES),
 *      with the next sequence number, the time since power-up in 10 ms, the power cycle, the
 *      16-bit fault code and the detail, the flight phase and law, the lane, the site of the
 *      detection kept with the fault (LLR-FCS-HLT-712: source, file ID, function-name CRC and
 *      line) and a CRC-32, at the head slot; advance the head (wrapping at LOG_CAP), count (up to
 *      LOG_CAP) and sequence number; write the header; and return true. With none queued it shall
 *      return false.
 * @trace HLR-FCS-062, HLR-FCS-214
 */
azos_bool fcs_log_write_pending(fcs_lane_t *l)
{
    fcs_p2_t *p2 = &l->p2;
    azos_bool wrote = false;
    if (p2->n_pending > 0u) {
        const fcs_fault_entry_t *f = &p2->faults[p2->pending[0]];
        azos_u8 b[LOG_REC_BYTES];
        fcs_wr_t w;
        azos_u8 i;
        fcs_wr_init(&w, b, (azos_u16)LOG_REC_BYTES);
        fcs_wr_u32(&w, p2->log_seq);
        fcs_wr_u32(&w, (azos_u32)(((azos_u64)p2->uptime_frames * AZOS_MINOR_US) / LOG_US_PER_CS));
        fcs_wr_u16(&w, p2->power_cycles);
        fcs_wr_u16(&w, f->code);
        fcs_wr_u8(&w, f->detail);
        fcs_wr_u8(&w, p2->fcs_ok ? p2->fcs.phase : (azos_u8)PH_POWER_UP);
        fcs_wr_u8(&w, p2->fcs_ok ? p2->fcs.law_active : (azos_u8)LAW_NORMAL);
        fcs_wr_u8(&w, l->lane);
        fcs_wr_u16(&w, f->source);
        fcs_wr_u16(&w, f->file);
        fcs_wr_u16(&w, f->func_crc);
        fcs_wr_u16(&w, f->line);
        fcs_wr_crc(&w);
        (void)l->hal->ops->nvm_write(l->hal->ctx, LOG_REC_ADDR + ((azos_u32)p2->log_head * LOG_REC_BYTES), b,
                                     (azos_u32)w.n);
        for (i = 1u; i < p2->n_pending; i++) {
            p2->pending[i - 1u] = p2->pending[i];
        }
        p2->n_pending--;
        p2->log_seq++;
        p2->log_head = (azos_u16)((p2->log_head + 1u) % LOG_CAP);
        if (p2->log_count < LOG_CAP) {
            p2->log_count++;
        }
        write_header(l);
        wrote = true;
    }
    return wrote;
}

/**
 * @brief Erase the fault log.
 *
 * @llr LLR-FCS-LOG-004 fcs_log_clear shall empty the log (keeping the power-cycle count and
 *      sequence number), drop queued records, allow every tracked fault to be logged again (its
 *      detection and its clear, fcs_fault_log.h), and write the header.
 * @trace HLR-FCS-062, HLR-FCS-082
 */
void fcs_log_clear(fcs_lane_t *l)
{
    fcs_p2_t *p2 = &l->p2;
    azos_u8 i;
    p2->log_count = 0u;
    p2->log_head = 0u;
    p2->n_pending = 0u;
    for (i = 0u; i < p2->n_faults; i++) {
        p2->faults[i].logged = false;
        p2->faults[i].cleared = AZOS_FALSE;
    }
    write_header(l);
}

/** One fault-log record, deserialised (layout version LOG_VERSION, LLR-FCS-LOG-003). */
typedef struct {
    azos_u32 seq;      /**< Sequence number. */
    azos_u32 time_cs;  /**< Time since power-up, 10 ms. */
    azos_u16 cycle;    /**< Power cycle. */
    azos_u16 code;     /**< FCS fault code. */
    azos_u8 detail;    /**< Detail. */
    azos_u8 phase;     /**< Flight phase. */
    azos_u8 law;       /**< Control law. */
    azos_u8 lane;      /**< Lane. */
    azos_u16 source;   /**< Fault source (azos_fault_source). */
    azos_u16 file;     /**< File ID of the detection. */
    azos_u16 func_crc; /**< CRC-16 of the function name of the detection. */
    azos_u16 line;     /**< Line of the detection. */
} log_rec_t;

/**
 * @brief Read and deserialise one fault-log record.
 *
 * @llr LLR-FCS-LOG-006 log_record shall read the record written age records before the newest
 *      (age below the record count), deserialise its fields (LLR-FCS-LOG-003) and return true
 *      when its CRC matches, and false otherwise or when age is not below the record count.
 * @trace HLR-FCS-062, HLR-FCS-214
 */
static azos_bool log_record(fcs_lane_t *l, azos_u16 age, log_rec_t *rec)
{
    const fcs_p2_t *p2 = &l->p2;
    azos_bool ok = false;
    (void)memset(rec, 0, sizeof(*rec));
    if (age < p2->log_count) {
        azos_u32 slot = ((azos_u32)p2->log_head + LOG_CAP - 1u - (azos_u32)age) % LOG_CAP;
        azos_u8 b[LOG_REC_BYTES];
        fcs_rd_t r;
        (void)memset(b, 0, sizeof(b));
        (void)l->hal->ops->nvm_read(l->hal->ctx, LOG_REC_ADDR + (slot * LOG_REC_BYTES), b, (azos_u32)LOG_REC_BYTES);
        ok = fcs_crc_ok(b, (azos_u16)LOG_REC_BYTES);
        fcs_rd_init(&r, b, (azos_u16)LOG_REC_BYTES);
        rec->seq = fcs_rd_u32(&r);
        rec->time_cs = fcs_rd_u32(&r);
        rec->cycle = fcs_rd_u16(&r);
        rec->code = fcs_rd_u16(&r);
        rec->detail = fcs_rd_u8(&r);
        rec->phase = fcs_rd_u8(&r);
        rec->law = fcs_rd_u8(&r);
        rec->lane = fcs_rd_u8(&r);
        rec->source = fcs_rd_u16(&r);
        rec->file = fcs_rd_u16(&r);
        rec->func_crc = fcs_rd_u16(&r);
        rec->line = fcs_rd_u16(&r);
    }
    return ok;
}

/**
 * @brief Name of a fault severity.
 *
 * @llr LLR-FCS-MNT-021 sev_name shall return INFO, ADVISORY, CAUTION, WARNING or FATAL for the
 *      AZOS severities and "?" otherwise.
 * @trace HLR-FCS-082
 */
static const azos_char *sev_name(azos_u8 sev)
{
    static const azos_char *const k_names[AZOS_SEV_COUNT] = {
        "INFO", "ADVISORY", "CAUTION", "WARNING", "FATAL"
    };
    return (sev < (azos_u8)AZOS_SEV_COUNT) ? k_names[sev] : "?";
}

/**
 * @brief Append a fault source: lane, partition and process.
 *
 * @llr LLR-FCS-MNT-022 put_src shall append the lane of the source (bits 15-12) as a letter from
 *      A (a number when not below HAL_LANES), "/MOD" for the module (partition AZOS_SRC_NO_PART)
 *      or "/P" and the partition, and "/" and the process unless it is AZOS_SRC_PROC_MASK (none).
 * @trace HLR-FCS-082, HLR-FCS-214
 */
static void put_src(line_t *ln, azos_u16 src)
{
    azos_u32 lane = ((azos_u32)src >> AZOS_SRC_LANE_SHIFT) & AZOS_SRC_NIBBLE;
    azos_u32 part = ((azos_u32)src >> AZOS_SRC_PART_SHIFT) & AZOS_SRC_NIBBLE;
    azos_u32 proc = (azos_u32)src & AZOS_SRC_PROC_MASK;
    azos_char s[MNT_DIGIT_STR] = { '\0', '\0' };
    if (lane < HAL_LANES) {
        s[0] = (azos_char)('A' + (azos_char)lane);
        put_s(ln, s);
    } else {
        put_u(ln, lane);
    }
    if (part == AZOS_SRC_NO_PART) {
        put_s(ln, "/MOD");
    } else {
        put_s(ln, "/P");
        put_u(ln, part);
    }
    if (proc != AZOS_SRC_PROC_MASK) {
        put_s(ln, "/");
        put_u(ln, proc);
    }
}

/**
 * @brief Format the first line of one fault-log record.
 *
 * @llr LLR-FCS-LOG-005 fcs_log_read shall return false when age is not below the record count;
 *      otherwise it shall read the record written age records before the newest
 *      (LLR-FCS-LOG-006) and format its sequence number, power cycle, time since power-up in
 *      seconds with two decimals, fault code and name, severity (fcs_fault_severity), detail
 *      and flight phase, or "CORRUPT RECORD" when its CRC does not match, and return true.
 * @trace HLR-FCS-062, HLR-FCS-082, HLR-FCS-214
 */
azos_bool fcs_log_read(fcs_lane_t *l, azos_u16 age, azos_char *text, azos_u32 size)
{
    azos_bool ok = false;
    if ((age < l->p2.log_count) && (text != NULL) && (size > 1u)) {
        log_rec_t rec;
        line_t ln;
        ln.buf = text;
        ln.size = size;
        ln.len = 0u;
        text[0] = '\0';
        if (log_record(l, age, &rec)) {
            azos_u32 frac = rec.time_cs % LOG_CS_PER_S;
            put_s(&ln, "#");
            put_u(&ln, rec.seq);
            put_s(&ln, " PC");
            put_u(&ln, rec.cycle);
            put_s(&ln, " T+");
            put_u(&ln, rec.time_cs / LOG_CS_PER_S);
            put_s(&ln, (frac < MNT_DEC_BASE) ? ".0" : ".");
            put_u(&ln, frac);
            put_s(&ln, "s ");
            put_u(&ln, rec.code);
            put_s(&ln, " ");
            put_s(&ln, fcs_fault_name(rec.code));
            put_s(&ln, " ");
            put_s(&ln, sev_name(fcs_fault_severity((fcs_fault_t)rec.code)));
            put_s(&ln, " DETAIL ");
            put_u(&ln, rec.detail);
            put_s(&ln, " ");
            put_s(&ln, phase_name(rec.phase));
        } else {
            put_s(&ln, "CORRUPT RECORD");
        }
        ok = true;
    }
    return ok;
}

/**
 * @brief Format the second line of one fault-log record: the site of the detection.
 *
 * @llr LLR-FCS-LOG-007 fcs_log_read_site shall return false when age is not below the record
 *      count or the record's CRC does not match (LLR-FCS-LOG-006); otherwise it shall format,
 *      indented, the source (LLR-FCS-MNT-022), the file (azos_file_name of the file ID), the
 *      line and the function-name CRC (four hexadecimal digits) of the detection, and return
 *      true.
 * @trace HLR-FCS-062, HLR-FCS-082, HLR-FCS-214
 */
azos_bool fcs_log_read_site(fcs_lane_t *l, azos_u16 age, azos_char *text, azos_u32 size)
{
    azos_bool ok = false;
    log_rec_t rec;
    if ((text != NULL) && (size > 1u) && log_record(l, age, &rec)) {
        line_t ln;
        ln.buf = text;
        ln.size = size;
        ln.len = 0u;
        text[0] = '\0';
        put_s(&ln, "  SRC ");
        put_src(&ln, rec.source);
        put_s(&ln, " FILE ");
        put_s(&ln, azos_file_name(rec.file));
        put_s(&ln, " LINE ");
        put_u(&ln, rec.line);
        put_s(&ln, " FUNC ");
        put_x(&ln, rec.func_crc, MNT_HEX16_DIGITS);
        ok = true;
    }
    return ok;
}

/* ---- Maintenance mode --------------------------------------------------------------------- */

/**
 * @brief Whether the maintenance interlocks are met.
 *
 * @llr LLR-FCS-MNT-009 The maintenance interlocks shall be met when the FCS status is fresh,
 *      the aircraft is on the ground, the rotor is below FCS_MAINT_NR_MAX and both engines are OFF.
 * @trace HLR-FCS-080
 */
static azos_bool interlocks(const fcs_p2_t *p2)
{
    return p2->fcs_ok && p2->fcs.on_ground && (p2->fcs.nr < FCS_MAINT_NR_MAX) && p2->eng_ok &&
           (p2->eng.state[0] == (azos_u8)ENG_OFF) && (p2->eng.state[1] == (azos_u8)ENG_OFF);
}

/**
 * @brief Maintenance mode logic, once per frame.
 *
 * @llr LLR-FCS-MNT-010 Maintenance mode shall be entered when the maintenance switch is on, the
 *      interlocks are met, the power-up BIT has passed and no IBIT runs.
 * @llr LLR-FCS-MNT-011 Maintenance mode shall be left when the switch is off, the aircraft
 *      leaves the ground or the rotor turns; leaving it shall end rigging.
 * @llr LLR-FCS-MNT-012 One maintenance request per frame shall be taken from the request queue
 *      and executed.
 * @llr LLR-FCS-MNT-401 Every frame, the maintenance logic shall request the AZOS module
 *      schedule MAINT while maintenance mode is active and FLIGHT otherwise.
 * @trace HLR-FCS-080, HLR-FCS-082, HLR-AZOS-031
 */
void fcs_maint_step(fcs_lane_t *l)
{
    fcs_p2_t *p2 = &l->p2;
    msg_maint_line_t m;
    azos_u16 len = 0u;
    if (!p2->maint) {
        if (p2->fcs_ok && p2->fcs.maint_sw && interlocks(p2) && (p2->pbit == BIT_PASS) &&
            (p2->ibit != BIT_RUNNING)) {
            p2->maint = true;
            fcs_maint_reply(l, "MAINTENANCE MODE ON");
        }
    } else if (!p2->fcs_ok || !p2->fcs.maint_sw || !p2->fcs.on_ground ||
               (p2->fcs.nr >= FCS_MAINT_NR_MAX)) {
        p2->maint = false;
        p2->rig_active = false;
        p2->rig_act = MNT_RIG_NONE;
        fcs_maint_reply(l, "MAINTENANCE MODE OFF");
    } else {
        /* stays in maintenance */
    }
    (void)azos_schedule_set(l->os, p2->maint ? (azos_u8)SCHED_MAINT : (azos_u8)SCHED_FLIGHT);
    if (azos_queuing_receive(l->os, PORT_MAINT_REQ, &m, (azos_u16)sizeof(m), &len) == AZOS_OK) {
        m.text[sizeof(m.text) - 1u] = '\0';
        fcs_maint_command(l, m.text);
    }
}

/**
 * @brief Split the next word off a command line.
 *
 * @llr LLR-FCS-MNT-013 next_word shall skip spaces, copy the following non-space characters
 *      (at most size - 1) into the word, and return the position after them.
 * @trace HLR-FCS-082
 */
static const azos_char *next_word(const azos_char *s, azos_char *word, azos_u32 size)
{
    azos_u32 n = 0u;
    while (*s == ' ') {
        s++;
    }
    while ((*s != '\0') && (*s != ' ')) {
        if ((n + 1u) < size) {
            word[n] = *s;
            n++;
        }
        s++;
    }
    word[n] = '\0';
    return s;
}

/**
 * @brief Parse a decimal number such as -0.25.
 *
 * @llr LLR-FCS-MNT-014 parse_num shall accept an optional sign, digits and an optional
 *      fraction, return true with the value for such a word, and false otherwise.
 * @trace HLR-FCS-082
 */
static azos_bool parse_num(const azos_char *w, azos_f32 *out)
{
    azos_f32 v = 0.0f;
    azos_f32 scale = MNT_DEC_STEP;
    azos_f32 sign = 1.0f;
    azos_bool digits = false;
    azos_bool frac = false;
    azos_bool ok = true;
    if ((*w == '-') || (*w == '+')) {
        sign = (*w == '-') ? -1.0f : 1.0f;
        w++;
    }
    while ((*w != '\0') && ok) {
        if ((*w >= '0') && (*w <= '9')) {
            azos_f32 d = (azos_f32)(*w - '0');
            if (frac) {
                v += d * scale;
                scale *= MNT_DEC_STEP;
            } else {
                v = (v * (azos_f32)MNT_DEC_BASE) + d;
            }
            digits = true;
        } else if ((*w == '.') && !frac) {
            frac = true;
        } else {
            ok = false;
        }
        w++;
    }
    *out = sign * v;
    return ok && digits;
}

/** Names of the lane health, one per fcs_health_t value. */
#define HEALTH_NAMES ((azos_u32)HEALTH_FAILED + 1u)

/**
 * @brief Reply with the lane status.
 *
 * @llr LLR-FCS-MNT-015 The status command shall reply with the lane, lane state, health,
 *      power-up and initiated BIT status, maintenance mode, flight phase, the tracked faults and
 *      END.
 * @llr LLR-FCS-MNT-701 The status reply shall give one line per tracked fault, at most
 *      MNT_STATUS_FAULT_LINES: ACTIVE or INACTIVE, its name, code and detail, its occurrences
 *      (LLR-FCS-HLT-711) and the time since P2 started of the last one in seconds; and, when more
 *      faults are tracked, a line with their number.
 * @trace HLR-FCS-082, HLR-FCS-215
 */
static void cmd_status(fcs_lane_t *l)
{
    static const azos_char *const k_state[LS_COUNT] = { "OFF", "BOOT", "PBIT", "OPERATE", "FAILED", "HALTED" };
    static const azos_char *const k_health[HEALTH_NAMES] = { "OK", "DEGRADED", "FAILED" };
    const fcs_p2_t *p2 = &l->p2;
    azos_char buf[HAL_MAINT_MAX];
    line_t ln;
    azos_u8 st = p2->fcs_ok ? p2->fcs.lane_states[l->lane] : (azos_u8)LS_OFF;
    azos_u8 i;

    ln.buf = buf;
    ln.size = (azos_u32)sizeof(buf);
    ln.len = 0u;
    put_s(&ln, "LANE ");
    buf[ln.len] = (azos_char)('A' + (azos_char)l->lane);
    ln.len++;
    buf[ln.len] = '\0';
    put_s(&ln, " STATE ");
    put_s(&ln, (st < (azos_u8)LS_COUNT) ? k_state[st] : "?");
    put_s(&ln, " HEALTH ");
    put_s(&ln, k_health[(azos_u8)p2->health % HEALTH_NAMES]);
    fcs_maint_reply(l, buf);

    ln.len = 0u;
    put_s(&ln, "PBIT ");
    put_s(&ln, bit_name(p2->pbit));
    put_s(&ln, " IBIT ");
    put_s(&ln, bit_name(p2->ibit));
    put_s(&ln, " MAINT ");
    put_s(&ln, p2->maint ? "ON" : "OFF");
    put_s(&ln, " PHASE ");
    put_s(&ln, p2->fcs_ok ? phase_name(p2->fcs.phase) : "?");
    fcs_maint_reply(l, buf);

    for (i = 0u; (i < p2->n_faults) && (i < MNT_STATUS_FAULT_LINES); i++) {
        const fcs_fault_entry_t *f = &p2->faults[i];
        ln.len = 0u;
        put_s(&ln, f->active ? "ACTIVE " : "INACTIVE ");
        put_s(&ln, fcs_fault_name(f->code));
        put_s(&ln, " (");
        put_u(&ln, f->code);
        put_s(&ln, "/");
        put_u(&ln, f->detail);
        put_s(&ln, ") COUNT ");
        put_u(&ln, f->occurrences);
        put_s(&ln, " LAST T+");
        put_u(&ln, f->last_frame / FCS_RATE_HZ);
        put_s(&ln, "s");
        fcs_maint_reply(l, buf);
    }
    if (p2->n_faults > i) {
        ln.len = 0u;
        put_s(&ln, "FAULTS NOT LISTED ");
        put_u(&ln, (azos_u32)p2->n_faults - (azos_u32)i);
        fcs_maint_reply(l, buf);
    }
    fcs_maint_reply(l, "END");
}

/**
 * @brief Reply with the fault log.
 *
 * @llr LLR-FCS-MNT-016 The faultlog command shall reply with the number of records and power
 *      cycles, the newest LOG_LIST records (newest first), each as its first line
 *      (LLR-FCS-LOG-005) followed by its site line (LLR-FCS-LOG-007) when it has one, and END.
 * @trace HLR-FCS-062, HLR-FCS-082
 */
static void cmd_faultlog(fcs_lane_t *l)
{
    azos_char buf[HAL_MAINT_MAX];
    line_t ln;
    azos_u16 age;
    ln.buf = buf;
    ln.size = (azos_u32)sizeof(buf);
    ln.len = 0u;
    put_s(&ln, "FAULT LOG ");
    put_u(&ln, l->p2.log_count);
    put_s(&ln, " RECORDS, POWER CYCLE ");
    put_u(&ln, l->p2.power_cycles);
    fcs_maint_reply(l, buf);
    for (age = 0u; (age < LOG_LIST) && fcs_log_read(l, age, buf, (azos_u32)sizeof(buf)); age++) {
        fcs_maint_reply(l, buf);
        if (fcs_log_read_site(l, age, buf, (azos_u32)sizeof(buf))) {
            fcs_maint_reply(l, buf);
        }
    }
    fcs_maint_reply(l, "END");
}

/**
 * @brief Reply with the software and configuration identification.
 *
 * @llr LLR-FCS-MNT-017 The params command shall reply with the FCS and AZOS versions, the
 *      control-law implementation, the frame structure (tick, minor and major frame in
 *      microseconds and hertz, from azos_limits.h), the configuration CRC, the power cycle
 *      and the time since power-up, then END.
 * @trace HLR-FCS-082
 */
static void cmd_params(fcs_lane_t *l)
{
    azos_char buf[HAL_MAINT_MAX];
    line_t ln;
    ln.buf = buf;
    ln.size = (azos_u32)sizeof(buf);
    ln.len = 0u;
    put_s(&ln, "SW " FCS_VERSION " ON AZOS " AZOS_VERSION);
    fcs_maint_reply(l, buf);
    ln.len = 0u;
    put_s(&ln, "CONTROL LAW ");
    put_s(&ln, fcs_claw_for_lane(l->lane)->name);
    fcs_maint_reply(l, buf);
    ln.len = 0u;
    put_s(&ln, "FRAMES TICK ");
    put_u(&ln, AZOS_TICK_US);
    put_s(&ln, " US, MINOR ");
    put_u(&ln, AZOS_MINOR_US);
    put_s(&ln, " US ");
    put_u(&ln, FCS_RATE_HZ);
    put_s(&ln, " HZ, MAJOR ");
    put_u(&ln, AZOS_MAJOR_US);
    put_s(&ln, " US ");
    put_u(&ln, FCS_RATE_HZ / AZOS_MINORS_PER_MAJOR);
    put_s(&ln, " HZ, CONFIG CRC ");
    put_x(&ln, l->os->config_crc, MNT_HEX_DIGITS);
    fcs_maint_reply(l, buf);
    ln.len = 0u;
    put_s(&ln, "POWER CYCLE ");
    put_u(&ln, l->p2.power_cycles);
    put_s(&ln, " UPTIME ");
    put_u(&ln, l->p2.uptime_frames / FCS_RATE_HZ);
    put_s(&ln, " S");
    fcs_maint_reply(l, buf);
    fcs_maint_reply(l, "END");
}

/**
 * @brief Rigging command.
 *
 * @llr LLR-FCS-MNT-018 "rig off" shall end rigging. "rig <act> <pos>", with act one of fwd,
 *      left, right, tail and pos a number limited to -1..1, shall drive that servo to the
 *      position (others at 0) and reply with the servo and position; a malformed command shall
 *      be rejected.
 * @trace HLR-FCS-081
 */
static void cmd_rig(fcs_lane_t *l, const azos_char *rest)
{
    static const azos_char *const k_act[HAL_ACTS] = { "fwd", "left", "right", "tail" };
    fcs_p2_t *p2 = &l->p2;
    azos_char w1[MNT_ACT_CHARS];
    azos_char w2[MNT_NUM_CHARS];
    azos_char buf[HAL_MAINT_MAX];
    line_t ln;
    azos_f32 pos = 0.0f;
    azos_u8 a;
    azos_u8 act = MNT_RIG_NONE;

    rest = next_word(rest, w1, (azos_u32)sizeof(w1));
    (void)next_word(rest, w2, (azos_u32)sizeof(w2));
    for (a = 0u; a < HAL_ACTS; a++) {
        if (strcmp(w1, k_act[a]) == 0) {
            act = a;
        }
    }
    if (strcmp(w1, "off") == 0) {
        p2->rig_active = false;
        p2->rig_act = MNT_RIG_NONE;
        fcs_maint_reply(l, "RIG OFF");
    } else if ((act == MNT_RIG_NONE) || !parse_num(w2, &pos)) {
        fcs_maint_reply(l, "REJECTED: rig <fwd|left|right|tail> <-1..1> | rig off");
    } else {
        p2->rig_active = true;
        p2->rig_act = act;
        p2->rig_pos = fcs_clamp(pos, -1.0f, 1.0f);
        ln.buf = buf;
        ln.size = (azos_u32)sizeof(buf);
        ln.len = 0u;
        put_s(&ln, "RIG ");
        put_s(&ln, k_act[act]);
        put_s(&ln, " ");
        put_f3(&ln, p2->rig_pos);
        fcs_maint_reply(l, buf);
    }
}

/**
 * @brief Execute a maintenance command.
 *
 * @llr LLR-FCS-MNT-019 The commands status, faultlog, params and ibit shall be accepted at any
 *      time; clearlog and rig only in maintenance mode, otherwise the reply shall be "REJECTED:
 *      not in maintenance mode"; an unknown command shall be answered "UNKNOWN COMMAND".
 * @llr LLR-FCS-MNT-020 clearlog shall erase the fault log and reply "FAULT LOG CLEARED".
 * @trace HLR-FCS-080, HLR-FCS-081, HLR-FCS-082
 */
void fcs_maint_command(fcs_lane_t *l, const azos_char *line)
{
    azos_char cmd[MNT_CMD_CHARS];
    const azos_char *rest = next_word(line, cmd, (azos_u32)sizeof(cmd));
    if (strcmp(cmd, "status") == 0) {
        cmd_status(l);
    } else if (strcmp(cmd, "faultlog") == 0) {
        cmd_faultlog(l);
    } else if (strcmp(cmd, "params") == 0) {
        cmd_params(l);
    } else if (strcmp(cmd, "ibit") == 0) {
        fcs_bit_ibit_start(l);
    } else if ((strcmp(cmd, "clearlog") == 0) || (strcmp(cmd, "rig") == 0)) {
        if (!l->p2.maint) {
            fcs_maint_reply(l, "REJECTED: not in maintenance mode");
        } else if (cmd[0] == 'c') {
            fcs_log_clear(l);
            fcs_maint_reply(l, "FAULT LOG CLEARED");
        } else {
            cmd_rig(l, rest);
        }
    } else {
        fcs_maint_reply(l, "UNKNOWN COMMAND");
    }
}
