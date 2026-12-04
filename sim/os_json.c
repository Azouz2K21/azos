/**
 * @file os_json.c
 * @brief Operating-system view of the lanes for the ground station (test equipment, host only).
 *
 * Reads each lane's AZOS instance through the public AZOS services (and its configuration
 * tables) and writes JSON text into a static buffer.
 */
#include "os_json.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    char *p;
    size_t n;
    size_t cap;
} obuf_t;

static char g_cfg_text[OS_JSON_CAP];
static char g_sts_text[OS_JSON_CAP];

static void ob_add(obuf_t *b, const char *fmt, ...)
{
    va_list ap;
    int k;
    if (b->n + 1u >= b->cap) return;
    va_start(ap, fmt);
    k = vsnprintf(b->p + b->n, b->cap - b->n, fmt, ap);
    va_end(ap);
    if (k > 0) {
        b->n += (size_t)k;
        if (b->n >= b->cap) b->n = b->cap - 1u; /* truncated: the client rejects the message */
    }
}

static void ob_str(obuf_t *b, const char *s)
{
    ob_add(b, "\"");
    for (; s != NULL && *s != '\0'; s++) {
        unsigned char c = (unsigned char)*s;
        if (c == '"' || c == '\\') ob_add(b, "\\%c", c);
        else if (c < ST_JSON_CTRL_END) ob_add(b, "\\u%04x", c);
        else ob_add(b, "%c", c);
    }
    ob_add(b, "\"");
}

static const char *tf(bool v)
{
    return v ? "true" : "false";
}

static const char *const k_state[] = { "UNINIT", "READY", "RUNNING", "HALTED" };
static const char *const k_mode[] = { "IDLE", "COLD_START", "WARM_START", "NORMAL" };
static const char *const k_verdict[] = { "NOT_RUN", "PASS", "FAIL", "UNAVAILABLE" };
static const char *const k_sev[] = { "INFO", "ADVISORY", "CAUTION", "WARNING", "FATAL" };

static const char *pick(const char *const *names, unsigned n, unsigned i)
{
    return i < n ? names[i] : "?";
}

#define PICK(names, i) pick((names), (unsigned)(sizeof(names) / sizeof((names)[0])), (unsigned)(i))

/** The lane's instance when it holds a configuration, or NULL. */
static const azos_t *lane_os(const sim_lane_t *L)
{
    const azos_t *os = &L->os;
    return (L->powered && L->run != LP_OFF && os->cfg != NULL && azos_state(os) != AZOS_STATE_UNINIT) ? os
                                                                                                      : NULL;
}

static void config_lane(obuf_t *b, const sim_lane_t *L, int i)
{
    const azos_t *os = lane_os(L);
    const azos_config_t *c;
    azos_ident_t id;
    unsigned k, s;
    ob_add(b, "%s{\"id\":\"%c\"", i ? "," : "", 'A' + i);
    if (os == NULL || azos_ident(os, &id) != AZOS_OK) {
        ob_add(b, ",\"valid\":false}");
        return;
    }
    c = os->cfg;
    ob_add(b, ",\"valid\":true,\"version\":");
    ob_str(b, id.kernel_version);
    ob_add(b, ",\"ident\":");
    ob_str(b, id.config_ident);
    ob_add(b, ",\"config_crc\":\"%08X\",\"image_crc\":\"%08X\",\"module_id\":%u,\"cbit_mask\":%u",
           (unsigned)id.config_crc, (unsigned)id.image_crc, (unsigned)c->module_id, (unsigned)c->cbit);
    ob_add(b, ",\"partitions\":[");
    for (k = 0; k < c->n_partitions; k++) {
        const azos_partition_cfg_t *p = &c->partitions[k];
        ob_add(b, "%s{\"name\":", k ? "," : "");
        ob_str(b, p->name);
        ob_add(b, ",\"dal\":\"%c\",\"window\":%u}", p->dal, (unsigned)p->window_mask);
    }
    ob_add(b, "],\"processes\":[");
    for (k = 0; k < c->n_processes; k++) {
        const azos_process_cfg_t *p = &c->processes[k];
        ob_add(b, "%s{\"name\":", k ? "," : "");
        ob_str(b, p->name);
        ob_add(b, ",\"part\":%u,\"minor_mask\":%u,\"tick\":%u,\"major_period\":%u,\"major_phase\":%u,"
                  "\"budget_us\":%u,\"critical\":%s,\"stack_bytes\":%u}",
               (unsigned)p->partition, (unsigned)p->minor_mask, (unsigned)p->tick, (unsigned)p->major_period,
               (unsigned)p->major_phase, (unsigned)p->budget_us, tf(p->critical), (unsigned)p->stack_bytes);
    }
    ob_add(b, "],\"slack\":[");
    for (k = 0; k < c->n_slack; k++) {
        ob_add(b, "%s{\"name\":", k ? "," : "");
        ob_str(b, c->slack[k].name);
        ob_add(b, ",\"part\":%u}", (unsigned)c->slack[k].partition);
    }
    ob_add(b, "],\"schedules\":[");
    for (s = 0; s < (c->n_schedules ? c->n_schedules : 1u); s++) {
        const azos_schedule_cfg_t *sc = (c->n_schedules != 0u) ? &c->schedules[s] : NULL;
        ob_add(b, "%s{\"name\":", s ? "," : "");
        ob_str(b, azos_schedule_name(os, (azos_u8)s));
        ob_add(b, ",\"processes\":%u,\"slack\":%u,\"warm_start\":%u,\"windows\":",
               /* no schedule table: every process and every slack process runs */
               sc ? (unsigned)sc->processes : AZOS_U32_MAX, sc ? (unsigned)sc->slack : AZOS_U16_MAX,
               sc ? (unsigned)sc->warm_start : 0u);
        if (sc != NULL && sc->windows != NULL) {
            ob_add(b, "[");
            for (k = 0; k < c->n_partitions; k++) ob_add(b, "%s%u", k ? "," : "", (unsigned)sc->windows[k]);
            ob_add(b, "]}");
        } else {
            ob_add(b, "null}");
        }
    }
    ob_add(b, "],\"regions\":[");
    for (k = 0; k < c->n_regions; k++) {
        const azos_region_cfg_t *r = &c->regions[k];
        ob_add(b, "%s{\"name\":", k ? "," : "");
        ob_str(b, r->name);
        ob_add(b, ",\"owner\":%u,\"readers\":%u,\"bytes\":%u}", (unsigned)r->owner, (unsigned)r->readers,
               (unsigned)r->size);
    }
    ob_add(b, "]}");
}

const char *os_json_config(const world_t *w)
{
    obuf_t b = { g_cfg_text, 0u, sizeof(g_cfg_text) };
    unsigned k;
    int i;
    g_cfg_text[0] = '\0';
    ob_add(&b, "{\"type\":\"os_config\",\"tick_us\":%u,\"ticks_per_minor\":%u,\"minors_per_major\":%u,"
               "\"major_us\":%u,\"cbit\":[",
           (unsigned)AZOS_TICK_US, (unsigned)AZOS_TICKS_PER_MINOR, (unsigned)AZOS_MINORS_PER_MAJOR,
           (unsigned)AZOS_MAJOR_US);
    for (k = 0; k < AZOS_CBIT_COUNT; k++) {
        ob_add(&b, "%s", k ? "," : "");
        ob_str(&b, azos_cbit_name((azos_u8)k));
    }
    ob_add(&b, "],\"lanes\":[");
    for (i = 0; i < (int)HAL_LANES; i++) config_lane(&b, &w->lane[i], i);
    ob_add(&b, "]}");
    return g_cfg_text;
}

static void fault_record(obuf_t *b, const azos_t *os, const azos_fault_record_t *r, bool first)
{
    const azos_fault_def_t *d = azos_fault_def(os, r->code);
    ob_add(b, "%s{\"t_us\":%llu,\"code\":%u,\"name\":", first ? "" : ",", (unsigned long long)r->time_us,
           (unsigned)r->code);
    ob_str(b, d != NULL ? d->name : "");
    ob_add(b, ",\"sev\":\"%s\",\"src\":%u,\"file\":", PICK(k_sev, r->severity), (unsigned)r->source);
    ob_str(b, azos_file_name(r->file));
    ob_add(b, ",\"func\":");
    ob_str(b, r->function != NULL ? r->function : "");
    ob_add(b, ",\"func_crc\":%u,\"line\":%u,\"detail\":%ld}", (unsigned)r->function_crc, (unsigned)r->line,
           (long)r->detail);
}

static void status_lane(obuf_t *b, const sim_lane_t *L, int i)
{
    const azos_t *os = lane_os(L);
    const azos_config_t *c;
    azos_schedule_status_t ss;
    azos_fault_status_t fs;
    unsigned k, n;
    ob_add(b, "%s{\"id\":\"%c\"", i ? "," : "", 'A' + i);
    if (os == NULL) {
        ob_add(b, ",\"state\":\"%s\"}", L->powered ? "BOOT" : "OFF");
        return;
    }
    c = os->cfg;
    (void)azos_schedule_status(os, &ss);
    ob_add(b, ",\"state\":\"%s\",\"time_us\":%llu,\"major\":%u,\"load\":%u,\"load_max\":%u",
           PICK(k_state, azos_state(os)), (unsigned long long)azos_time_us(os), (unsigned)azos_major_count(os),
           (unsigned)azos_utilisation_pct10(os, false), (unsigned)azos_utilisation_pct10(os, true));
    ob_add(b, ",\"frame_overruns\":%u,\"deadline_misses\":%u", (unsigned)os->frame_overruns,
           (unsigned)os->deadline_misses);
    ob_add(b, ",\"sched\":{\"cur\":%u,\"next\":%u,\"switches\":%u,\"last_major\":%u}", (unsigned)ss.current,
           (unsigned)ss.next, (unsigned)ss.switches, (unsigned)ss.last_switch_major);
    ob_add(b, ",\"parts\":[");
    for (k = 0; k < c->n_partitions; k++) {
        ob_add(b, "%s{\"mode\":\"%s\",\"cpu\":%u,\"cpu_max\":%u,\"restarts\":%u}", k ? "," : "",
               PICK(k_mode, azos_partition_mode(os, (azos_u8)k)),
               (unsigned)azos_partition_cpu_pct10(os, (azos_u8)k, false),
               (unsigned)azos_partition_cpu_pct10(os, (azos_u8)k, true), (unsigned)os->part[k].restarts);
    }
    ob_add(b, "],\"procs\":[");
    for (k = 0; k < c->n_processes; k++) {
        azos_process_stats_t s;
        memset(&s, 0, sizeof(s));
        (void)azos_process_stats(os, (azos_u8)k, &s);
        ob_add(b, "%s{\"rel\":%u,\"over\":%u,\"missed\":%u,\"last\":%u,\"max\":%u,\"min\":%u,\"avg\":%u,"
                  "\"stack\":%u,\"stack_max\":%u,\"on\":%s}",
               k ? "," : "", (unsigned)s.releases, (unsigned)s.overruns, (unsigned)s.missed, (unsigned)s.last_us,
               (unsigned)s.max_us, (unsigned)s.min_us,
               (unsigned)(s.releases ? (s.total_us / s.releases) : 0u), (unsigned)s.stack_last,
               (unsigned)s.stack_max, tf(s.enabled));
    }
    ob_add(b, "],\"cbit\":[");
    for (k = 0; k < AZOS_CBIT_COUNT; k++) {
        azos_cbit_result_t r;
        memset(&r, 0, sizeof(r));
        (void)azos_cbit_result(os, (azos_u8)k, &r);
        ob_add(b, "%s{\"v\":\"%s\",\"period\":%u,\"last_us\":%llu,\"runs\":%u,\"fails\":%u,\"cycles\":%u,"
                  "\"cycle_us\":%u,\"coverage\":%u,\"detail\":%ld}",
               k ? "," : "", PICK(k_verdict, r.verdict), (unsigned)r.period_ticks,
               (unsigned long long)r.last_run_us, (unsigned)r.runs, (unsigned)r.fails, (unsigned)r.cycles,
               (unsigned)r.cycle_us, (unsigned)r.coverage, (long)r.last_detail);
    }
    ob_add(b, "]");
    memset(&fs, 0, sizeof(fs));
    (void)azos_fault_status(os, &fs);
    ob_add(b, ",\"flog\":{\"records\":%u,\"held\":%u,\"overflows\":%u,\"repeats\":%u,\"active\":%u,"
              "\"worst\":\"%s\",\"nvm_depth\":%u,\"nvm_records\":%u,\"nvm_held\":%u,\"nvm_pending\":%u,"
              "\"nvm_errors\":%u,\"nvm_lost\":%u,\"latest\":[",
           (unsigned)fs.records, (unsigned)fs.held, (unsigned)fs.overflows, (unsigned)fs.repeats,
           (unsigned)fs.active, PICK(k_sev, fs.worst_active), (unsigned)fs.nvm_depth, (unsigned)fs.nvm_records,
           (unsigned)azos_fault_nvm_count(os), (unsigned)fs.nvm_pending, (unsigned)fs.nvm_errors,
           (unsigned)fs.nvm_lost);
    n = 0;
    for (k = 0; k < fs.held && n < OS_JSON_FAULTS; k++) {
        azos_fault_record_t r;
        if (azos_fault_read(os, k, &r) == AZOS_OK) {
            fault_record(b, os, &r, n == 0u);
            n++;
        }
    }
    ob_add(b, "],\"nvm_latest\":[");
    n = 0;
    for (k = 0; k < azos_fault_nvm_count(os) && n < OS_JSON_NVM_FAULTS; k++) {
        azos_fault_record_t r;
        if (azos_fault_nvm_read(os, k, &r) == AZOS_OK) {
            fault_record(b, os, &r, n == 0u);
            n++;
        }
    }
    ob_add(b, "],\"active_list\":[");
    n = 0;
    for (k = 0; k < AZOS_FAULT_ACTIVE_MAX; k++) {
        azos_fault_active_t a;
        const azos_fault_def_t *d;
        if (azos_fault_active_read(os, (azos_u8)k, &a) != AZOS_OK) break;
        if (!a.active) continue;
        d = azos_fault_def(os, a.code);
        ob_add(b, "%s{\"code\":%u,\"name\":", n ? "," : "", (unsigned)a.code);
        ob_str(b, d != NULL ? d->name : "");
        ob_add(b, ",\"src\":%u,\"sev\":\"%s\",\"n\":%u,\"first_us\":%llu,\"last_us\":%llu}", (unsigned)a.source,
               PICK(k_sev, a.severity), (unsigned)a.occurrences, (unsigned long long)a.first_us,
               (unsigned long long)a.last_us);
        n++;
    }
    ob_add(b, "]}}");
}

const char *os_json_status(const world_t *w)
{
    obuf_t b = { g_sts_text, 0u, sizeof(g_sts_text) };
    int i;
    g_sts_text[0] = '\0';
    ob_add(&b, "[");
    for (i = 0; i < (int)HAL_LANES; i++) status_lane(&b, &w->lane[i], i);
    ob_add(&b, "]");
    return g_sts_text;
}

bool os_json_changed(const world_t *w)
{
    static uint32_t seen = AZOS_U32_MAX; /* no key seen yet */
    uint32_t key = 0;
    int i;
    for (i = 0; i < (int)HAL_LANES; i++) {
        const sim_lane_t *L = &w->lane[i];
        key = key * OS_JSON_HASH_MUL + L->boots;
        key = key * OS_JSON_HASH_MUL + (uint32_t)(lane_os(L) != NULL);
        key = key * OS_JSON_HASH_MUL + (uint32_t)L->run;
    }
    if (key == seen) return false;
    seen = key;
    return true;
}
