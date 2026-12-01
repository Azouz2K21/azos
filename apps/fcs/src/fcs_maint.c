/**
 * @file fcs_maint.c
 * @brief Partition P2: maintenance mode, maintenance-port commands and the NVM fault log.
 *
 * The maintenance port carries text lines. The airborne code formats text with the small
 * helpers below instead of the C library's formatted I/O.
 */
#include <stddef.h>
#include <string.h>

#include "fcs_internal.h"
#include "fcs_maint_params.h"
#include "fcs_ser.h"
#include "fcs_util.h"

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
 * @llr LLR-FCS-MNT-004 put_x shall append "0x" and eight upper-case hexadecimal digits.
 * @trace HLR-FCS-082
 */
static void put_x(line_t *ln, azos_u32 v)
{
    static const azos_char k_hex[] = "0123456789ABCDEF";
    azos_char s[MNT_HEX_PREFIX + MNT_HEX_DIGITS + 1u];
    azos_u8 i;
    s[0] = '0';
    s[1] = 'x';
    for (i = 0u; i < MNT_HEX_DIGITS; i++) {
        s[MNT_HEX_PREFIX + i] =
            k_hex[(v >> (((MNT_HEX_DIGITS - 1u) * MNT_NIBBLE_BITS) - (MNT_NIBBLE_BITS * i))) & MNT_NIBBLE_MASK];
    }
    s[MNT_HEX_PREFIX + MNT_HEX_DIGITS] = '\0';
    put_s(ln, s);
}

/**
 * @brief Text name of a fault code.
 *
 * @llr LLR-FCS-MNT-005 fcs_fault_name shall return the name of each fault code and "FAULT" for an
 *      unknown code.
 * @llr LLR-FCS-MNT-601 fcs_fault_name shall name each actuator and MCE fault code (FLT_MCE_*,
 *      FLT_ACT_*) distinctly.
 * @llr LLR-FCS-MNT-602 fcs_fault_name shall name each CCDL message fault (FLT_CCDL_*) and the FMS
 *      lane disagreement (FLT_FMS_DISAGREE) distinctly.
 * @trace HLR-FCS-062, HLR-FCS-179, HLR-FCS-202, HLR-FCS-211, HLR-FCS-213
 */
const azos_char *fcs_fault_name(azos_u16 code)
{
    const azos_char *n = "FAULT";
    switch (code) {
    case FLT_PBIT_CPU: n = "PBIT CPU"; break;
    case FLT_PBIT_RAM: n = "PBIT RAM"; break;
    case FLT_PBIT_ROM: n = "PBIT ROM CRC"; break;
    case FLT_PBIT_NVM: n = "PBIT NVM"; break;
    case FLT_PBIT_WDG: n = "PBIT WATCHDOG"; break;
    case FLT_PBIT_CONFIG: n = "PBIT CONFIG CRC"; break;
    case FLT_PBIT_IO: n = "PBIT IO WRAP"; break;
    case FLT_PBIT_CCDL: n = "PBIT CCDL"; break;
    case FLT_PBIT_SENSORS: n = "PBIT SENSORS"; break;
    case FLT_SENSOR: n = "SENSOR"; break;
    case FLT_INPUT: n = "INPUT"; break;
    case FLT_CCDL_LINK: n = "CCDL LINK"; break;
    case FLT_LANE_VOTED_OUT: n = "LANE VOTED OUT"; break;
    case FLT_LANE_WRAP: n = "OUTPUT WRAP"; break;
    case FLT_LANE_MISCOMPARE: n = "LANE MISCOMPARE"; break;
    case FLT_OS_BUDGET: n = "OS BUDGET"; break;
    case FLT_OS_OVERRUN: n = "OS FRAME OVERRUN"; break;
    case FLT_OS_SEQUENCE: n = "OS SEQUENCE"; break;
    case FLT_OS_OTHER: n = "OS ERROR"; break;
    case FLT_ACT_TRACK: n = "SERVO TRACKING"; break;
    case FLT_HYD_LOW: n = "HYD PRESS LOW"; break;
    case FLT_POWER_LOW: n = "POWER LOW"; break;
    case FLT_ENG_FAIL: n = "ENGINE FAIL"; break;
    case FLT_ENG_START_ABORT: n = "START ABORT"; break;
    case FLT_ENG_OVERTEMP: n = "ENGINE TOT"; break;
    case FLT_ENG_OVERTORQUE: n = "ENGINE TORQUE"; break;
    case FLT_ENG_N1_HIGH: n = "ENGINE N1"; break;
    case FLT_ENG_FLAMEOUT: n = "ENGINE FLAMEOUT"; break;
    case FLT_NR_LOW: n = "ROTOR LOW"; break;
    case FLT_NR_HIGH: n = "ROTOR HIGH"; break;
    case FLT_LAW_DEGRADED: n = "LAW DEGRADED"; break;
    case FLT_LAW_DIRECT: n = "LAW DIRECT"; break;
    case FLT_IBIT_FAIL: n = "IBIT FAIL"; break;
    case FLT_CUE_WRITE: n = "INCEPTOR CUE OUTPUT"; break;
    case FLT_CUE_ENG_DATA: n = "CUE ENGINE DATA"; break;
    case FLT_CUE_NAV_DATA: n = "CUE NAV DATA"; break;
    case FLT_MCE_CMD_TIMEOUT: n = "MCE CMD TIMEOUT"; break;
    case FLT_MCE_CMD_INVALID: n = "MCE CMD INVALID"; break;
    case FLT_MCE_LVDT: n = "MCE LVDT"; break;
    case FLT_MCE_COIL_OPEN: n = "MCE COIL OPEN"; break;
    case FLT_MCE_COIL_SHORT: n = "MCE COIL SHORT"; break;
    case FLT_MCE_PWR_STAGE: n = "MCE POWER STAGE"; break;
    case FLT_MCE_ISENSE: n = "MCE CURRENT SENSOR"; break;
    case FLT_MCE_OVERTEMP: n = "MCE OVERTEMP"; break;
    case FLT_MCE_UNDERVOLT: n = "MCE UNDERVOLT"; break;
    case FLT_MCE_HALT: n = "MCE HALT"; break;
    case FLT_MCE_BUS_LOSS: n = "MCE BUS LOSS"; break;
    case FLT_MCE_STATUS_INVALID: n = "MCE STATUS INVALID"; break;
    case FLT_MCE_NO_STATUS: n = "MCE NO STATUS"; break;
    case FLT_MCE_PBIT: n = "MCE SELF-TEST"; break;
    case FLT_MCE_TEMP_WARN: n = "MCE TEMP HIGH"; break;
    case FLT_ACT_RAM_JAM: n = "ACT RAM JAM"; break;
    case FLT_ACT_SPOOL_JAM: n = "ACT SPOOL JAM"; break;
    case FLT_ACT_BYPASS1: n = "ACT BYPASS 1 OPEN"; break;
    case FLT_ACT_BYPASS2: n = "ACT BYPASS 2 OPEN"; break;
    case FLT_ACT_FORCE_FIGHT: n = "ACT FORCE FIGHT"; break;
    case FLT_ACT_NO_CHANNEL: n = "ACT NO CHANNEL"; break;
    case FLT_ACT_IBIT_CHANNEL: n = "ACT IBIT CHANNEL"; break;
    case FLT_SENSOR_INVALID: n = "SENSOR INVALID"; break;
    case FLT_IMU_STATUS: n = "IMU STATUS"; break;
    case FLT_IMU_TEMP: n = "IMU TEMP"; break;
    case FLT_IMU_STUCK: n = "IMU FROZEN"; break;
    case FLT_IMU_SELFTEST: n = "IMU SELF-TEST"; break;
    case FLT_PRESS_RANGE: n = "PITOT-STATIC RANGE"; break;
    case FLT_PITOT_HEAT: n = "PITOT HEAT"; break;
    case FLT_TAT_HEAT: n = "TAT PROBE HEAT"; break;
    case FLT_TAT_RANGE: n = "TAT PROBE RANGE"; break;
    case FLT_TAT_MISCOMPARE: n = "TAT PROBE MISCOMPARE"; break;
    case FLT_MAG_RANGE: n = "MAG FIELD RANGE"; break;
    case FLT_MAG_STUCK: n = "MAG FROZEN"; break;
    case FLT_COND_FILTER: n = "INPUT FILTER RESET"; break;
    case FLT_NOTCH_SCHED: n = "ROTOR NOTCH UNSCHEDULED"; break;
    case FLT_INCEPT_SPIKE: n = "INCEPTOR SPIKES"; break;
    case FLT_BTN_STUCK: n = "BUTTON STUCK"; break;
    case FLT_AIRSPEED_UNREL: n = "AIRSPEED UNRELIABLE"; break;
    case FLT_BARO_ALT_UNREL: n = "BARO ALT UNRELIABLE"; break;
    case FLT_BARO_VS_UNREL: n = "BARO VS UNRELIABLE"; break;
    case FLT_HDG_DISAGREE: n = "HEADING DISAGREE"; break;
    case FLT_NAV_GNSS_REJECT: n = "NAV GNSS REJECTED"; break;
    case FLT_NAV_RESET: n = "NAV FILTER RESET"; break;
    case FLT_OS_DEADLINE: n = "OS DEADLINE"; break;
    case FLT_FMS_ROUTE_CRC: n = "FMS ROUTE CRC"; break;
    case FLT_FMS_ROUTE_COUNT: n = "FMS ROUTE COUNT"; break;
    case FLT_FMS_ROUTE_VALUE: n = "FMS ROUTE VALUE"; break;
    case FLT_FMS_ROUTE_TYPE: n = "FMS ROUTE TYPE"; break;
    case FLT_FMS_ROUTE_LAND: n = "FMS ROUTE LANDING"; break;
    case FLT_FMS_ROUTE_LEG: n = "FMS ROUTE LEG"; break;
    case FLT_FMS_ROUTE_FINAL: n = "FMS ROUTE FINAL"; break;
    case FLT_FMS_ROUTE_MISMATCH: n = "FMS ROUTE MISMATCH"; break;
    case FLT_FMS_SEQUENCE: n = "FMS SEQUENCING"; break;
    case FLT_FMS_UNSTABLE: n = "FMS UNSTABLE APPROACH"; break;
    case FLT_FMS_GA_LIMIT: n = "FMS GO-AROUND LIMIT"; break;
    case FLT_FMS_BANK_LIMIT: n = "FMS BANK LIMIT"; break;
    case FLT_FMS_PATH_LIMIT: n = "FMS PATH LIMIT"; break;
    case FLT_FMS_NAV_LOST: n = "FMS NAV INVALID"; break;
    case FLT_FMS_NAV_RANGE: n = "FMS NAV RANGE"; break;
    case FLT_FMS_ELEV: n = "FMS FIELD ELEVATION"; break;
    case FLT_FMS_DISAGREE: n = "FMS LANE DISAGREE"; break;
    case FLT_CCDL_LENGTH: n = "CCDL MSG LENGTH"; break;
    case FLT_CCDL_CRC: n = "CCDL MSG CRC"; break;
    case FLT_CCDL_VERSION: n = "CCDL MSG VERSION"; break;
    case FLT_CCDL_TYPE: n = "CCDL MSG TYPE"; break;
    case FLT_CCDL_LANE: n = "CCDL MSG LANE"; break;
    default: break;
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
 *      or its marker or CRC is wrong, or its count or head exceeds LOG_CAP, or its version is
 *      neither LOG_VERSION nor LOG_VERSION_V1, the log shall be formatted empty with the sequence
 *      number 1 and no power cycle. A version LOG_VERSION_V1 header (8-bit fault codes) shall keep
 *      its power-cycle count and sequence number and erase its records (count and head 0). It
 *      shall then add one to the power-cycle count and write the header (LOG_VERSION).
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
    ok = ok && (magic == LOG_MAGIC) && (count <= LOG_CAP) && (head < LOG_CAP);
    p2->log_count = 0u;
    p2->log_head = 0u;
    p2->log_seq = 1u;
    p2->power_cycles = 0u;
    if (ok && (version == (azos_u16)LOG_VERSION)) {
        p2->log_count = count;
        p2->log_head = head;
        p2->log_seq = seq;
        p2->power_cycles = cycles;
    } else if (ok && (version == (azos_u16)LOG_VERSION_V1)) {
        /* migration: the version 1 records hold 8-bit codes and the old layout; erase them */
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
 *      16-bit fault code and the detail, the flight phase and law, the lane and a CRC-32, at the
 *      head slot; advance the head (wrapping at LOG_CAP), count (up to LOG_CAP) and sequence
 *      number; write the header; and return true. With none queued it shall return false.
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

/**
 * @brief Format one fault-log record.
 *
 * @llr LLR-FCS-LOG-005 fcs_log_read shall return false when age is not below the record count;
 *      otherwise it shall read the record written age records before the newest, deserialise it
 *      (LLR-FCS-LOG-003) and format its sequence number, power cycle, time, fault name, code,
 *      detail and phase, or "CORRUPT RECORD" when its CRC does not match, and return true.
 * @trace HLR-FCS-062, HLR-FCS-082, HLR-FCS-214
 */
azos_bool fcs_log_read(fcs_lane_t *l, azos_u16 age, azos_char *text, azos_u32 size)
{
    const fcs_p2_t *p2 = &l->p2;
    azos_bool ok = false;
    if ((age < p2->log_count) && (text != NULL) && (size > 1u)) {
        azos_u32 slot = ((azos_u32)p2->log_head + LOG_CAP - 1u - (azos_u32)age) % LOG_CAP;
        azos_u8 b[LOG_REC_BYTES];
        line_t ln;
        ln.buf = text;
        ln.size = size;
        ln.len = 0u;
        text[0] = '\0';
        (void)memset(b, 0, sizeof(b));
        (void)l->hal->ops->nvm_read(l->hal->ctx, LOG_REC_ADDR + (slot * LOG_REC_BYTES), b, (azos_u32)LOG_REC_BYTES);
        if (fcs_crc_ok(b, (azos_u16)LOG_REC_BYTES)) {
            fcs_rd_t r;
            azos_u32 seq;
            azos_u32 time_cs;
            azos_u16 cycle;
            azos_u16 code;
            azos_u8 detail;
            fcs_rd_init(&r, b, (azos_u16)LOG_REC_BYTES);
            seq = fcs_rd_u32(&r);
            time_cs = fcs_rd_u32(&r);
            cycle = fcs_rd_u16(&r);
            code = fcs_rd_u16(&r);
            detail = fcs_rd_u8(&r);
            put_s(&ln, "#");
            put_u(&ln, seq);
            put_s(&ln, " PC");
            put_u(&ln, cycle);
            put_s(&ln, " T+");
            put_u(&ln, time_cs / LOG_CS_PER_S);
            put_s(&ln, "s ");
            put_s(&ln, fcs_fault_name(code));
            put_s(&ln, " (");
            put_u(&ln, code);
            put_s(&ln, "/");
            put_u(&ln, detail);
            put_s(&ln, ") ");
            put_s(&ln, phase_name(fcs_rd_u8(&r)));
        } else {
            put_s(&ln, "CORRUPT RECORD");
        }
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
 *      cycles, the newest LOG_LIST records (newest first) and END.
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
    put_x(&ln, l->os->config_crc);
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
