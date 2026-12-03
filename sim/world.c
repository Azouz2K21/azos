/**
 * @file world.c
 * @brief Simulation backplane. See world.h.
 */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "fcs_ccdl.h"
#include "fcs_internal.h"
#include "buses.h"
#include "ig_geo.h"
#include "mission.h"
#include "wmm.h"
#include "world.h"

static const char *const k_sensor_names[SF_COUNT] = { "imu", "ahrs", "air", "radalt", "gnss", "incept", "lvdt", "nr" };
static const char *const k_mode_names[FM_COUNT] = { "none", "freeze", "bias", "noise", "hardover", "invalid", "drift" };
/** Default fault magnitudes in ground-station units. */
static const double k_default_value[SF_COUNT] = WORLD_FAULT_DEFAULTS;

const char *world_sensor_name(uint8_t s)
{
    return (s < SF_COUNT) ? k_sensor_names[s] : "?";
}

const char *world_mode_name(uint8_t m)
{
    return (m < FM_COUNT) ? k_mode_names[m] : "?";
}

double world_ground(const world_t *w, double n, double e)
{
    return terrain_active(&w->terrain) ? terrain_height(&w->terrain, n, e) : 0.0;
}

/**
 * The image generator's ground: terrain.corr follows ground_ig_corr (the IG's terrain minus the
 * simulator's under the aircraft) while the IG sets the ground, and goes back to 0 when it stops.
 * Slow with weight on the skids, so that a new answer lifts a landed aircraft gently; fast in the
 * air, so that a ridge under the aircraft is there at once. Without an image generator nothing
 * changes (the simulator stays deterministic).
 */
void world_ground_corr_step(world_t *w, double dt)
{
    terrain_t *t = &w->terrain;
    double want = w->ground_ig ? w->ground_ig_corr : 0.0;
    double rate = w->heli.wow ? WORLD_GROUND_CORR_RATE_WOW_MPS : WORLD_GROUND_CORR_RATE_AIR_MPS;
    double step = rate * dt;
    double d = want - t->corr;
    if (!w->ground_ig && !t->corr_on) {
        return;
    }
    t->corr += (d > step) ? step : ((d < -step) ? -step : d);
    t->corr_on = w->ground_ig || (t->corr != 0.0);
}

void world_ground_snap(world_t *w)
{
    double d;
    if (!w->ground_snap || (double)(w->ms - w->start_ms) > WORLD_GROUND_SNAP_S * PHYS_MS_PER_S) {
        w->ground_snap = false;
        return;
    }
    d = w->ground_ig_corr - w->terrain.corr;
    w->terrain.corr = w->ground_ig_corr;
    w->terrain.corr_on = true;
    w->heli.pos[AX_Z] -= d; /* z down: the aircraft keeps its height above the ground */
    w->ck.sel_alt += d;
    w->ground_snap = false;
}

double world_agl(const world_t *w)
{
    return heli_height(&w->heli) - world_ground(w, w->heli.pos[AX_X], w->heli.pos[AX_Y]) - HELI_REST_HEIGHT;
}

static double rnd01(uint32_t *s)
{
    uint32_t x = *s;
    x ^= x << SIM_XS32_A;
    x ^= x >> SIM_XS32_B;
    x ^= x << SIM_XS32_C;
    *s = x;
    return (double)(x >> SIM_XS32_DROP) / SIM_XS32_SCALE;
}

static double gauss(uint32_t *s)
{
    double u1 = rnd01(s) + SIM_GAUSS_U_MIN;
    double u2 = rnd01(s);
    return sqrt(-SIM_BOX_MULLER_K * log(u1)) * cos(PHYS_TWO_PI * u2);
}

static double clampd(double v, double lo, double hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

double world_random(world_t *w)
{
    return rnd01(&w->rng);
}

double world_time(const world_t *w)
{
    return (double)w->us * PHYS_S_PER_US;
}

void world_env_defaults(world_t *w)
{
    world_env_t *e = &w->env;
    memset(e, 0, sizeof(*e));
    e->elev = w->geo_elev; /* the field is at the origin */
    e->gust_period = WORLD_GUST_PERIOD_DEF;
    e->oat = PHYS_T0_C;
    e->vis = WORLD_VIS_DEF;
    e->cloud_base = WORLD_CLOUD_BASE_DEF;
    e->cloud_cover = WORLD_CLOUD_COVER_DEF;
    e->hour = WORLD_HOUR_DEF;
    e->mb_radius = WORLD_MB_RADIUS_DEF;
    e->mb_speed = WORLD_MB_SPEED_DEF;
    e->gust_t = -1.0;
    e->sigma = e->delta = e->theta = 1.0;
}

/* ---- Timed commands ------------------------------------------------------------------------- */

bool world_schedule(world_t *w, double t, bool armed, const char *cmd)
{
    world_sched_t *s;
    if (w->n_sched >= WORLD_SCHED || strlen(cmd) >= sizeof(s->cmd)) {
        return false;
    }
    s = &w->sched[w->n_sched++];
    s->t = t;
    s->armed = armed;
    snprintf(s->cmd, sizeof(s->cmd), "%s", cmd);
    return true;
}

void world_schedule_clear(world_t *w)
{
    w->n_sched = 0;
}

double world_schedule_next(const world_t *w)
{
    double best = -1.0;
    uint32_t i;
    for (i = 0; i < w->n_sched; i++) {
        if (w->sched[i].armed) {
            double d = w->sched[i].t - world_time(w);
            if (d < 0.0) d = 0.0;
            if (best < 0.0 || d < best) best = d;
        }
    }
    return best;
}

bool world_schedule_pop(world_t *w, char *out, size_t size)
{
    double now = world_time(w);
    uint32_t i, k = WORLD_SCHED;
    /* commands waiting for the release are armed once the aircraft is released */
    if (!w->hold) {
        for (i = 0; i < w->n_sched; i++) {
            if (!w->sched[i].armed) {
                w->sched[i].t += now;
                w->sched[i].armed = true;
            }
        }
    }
    for (i = 0; i < w->n_sched; i++) {
        if (w->sched[i].armed && w->sched[i].t <= now && (k == WORLD_SCHED || w->sched[i].t < w->sched[k].t)) {
            k = i;
        }
    }
    if (k == WORLD_SCHED) {
        return false;
    }
    snprintf(out, size, "%s", w->sched[k].cmd);
    for (i = k; i + 1u < w->n_sched; i++) {
        w->sched[i] = w->sched[i + 1u];
    }
    w->n_sched--;
    return true;
}

/* ---- Weather -------------------------------------------------------------------------------- */

/** ISA ratios at height h above a field at elevation elev with temperature oat there (lapse
    rate 6.5 K/km; pressure of the standard atmosphere at the altitude). */
void world_atmosphere(const world_env_t *e, double h, double *sigma, double *delta, double *theta)
{
    double alt = e->elev + ((h > 0.0) ? h : 0.0);
    double t = e->oat + PHYS_C_TO_K - PHYS_LAPSE * ((h > 0.0) ? h : 0.0);
    double d = pow(clampd(1.0 - PHYS_ISA_DELTA_K * alt, WORLD_ATM_BASE_MIN, WORLD_ATM_BASE_MAX),
                   PHYS_ISA_DELTA_EXP);
    *delta = d;
    *theta = t / PHYS_T0_K;
    *sigma = d / *theta;
}

double world_wind_factor(const world_env_t *e, double agl)
{
    double prof = 1.0;
    if (e->shear > 0.0) {
        /* power law from the reference height up to the top of the surface layer, constant above */
        double hp = clampd(agl, 1.0, WORLD_SHEAR_H_MAX);
        prof = pow(hp / WORLD_WIND_REF_H, clampd(e->shear, 0.0, WORLD_SHEAR_EXP_MAX));
        prof = clampd(prof, 0.0, WORLD_SHEAR_FACTOR_MAX);
    }
    return prof;
}

/** Wind of a microburst at a point: a downdraft core and a ring of outflow near the ground. */
static void microburst(const world_env_t *e, const double pos[AX_N], double h, double out[AX_N])
{
    double dn = pos[AX_X] - e->mb_n, de = pos[AX_Y] - e->mb_e;
    double r = sqrt(dn * dn + de * de);
    double x = r / ((e->mb_radius > WORLD_MB_RADIUS_MIN) ? e->mb_radius : WORLD_MB_RADIUS_MIN);
    double down = e->mb_speed * exp(-x * x) * clampd(h / WORLD_MB_DOWN_H, 0.0, 1.0);
    double ur = WORLD_MB_OUT_K * e->mb_speed * x *
                exp(0.5 * (1.0 - x * x)) * /* rules: allow MAGIC -- outflow profile x exp((1 - x^2) / 2), 1 at x = 1 */
                exp(-h / WORLD_MB_OUT_H) *
                clampd(WORLD_MB_OUT_MIN + h / WORLD_MB_OUT_RISE_H, WORLD_MB_OUT_MIN, 1.0);
    double rr = (r > 1.0) ? r : 1.0;
    out[AX_X] += ur * dn / rr;
    out[AX_Y] += ur * de / rr;
    out[AX_Z] += down;
}

/** Atmosphere, wind profile, gusts and microburst at the aircraft, into the model inputs. */
static void env_step(world_t *w)
{
    world_env_t *e = &w->env;
    heli_in_t *in = &w->hin;
    double h = heli_height(&w->heli);
    double agl = h; /* height above the ground below (wind near the ground) */
    double dt = (double)WORLD_STEP_US * PHYS_S_PER_US;
    double now = world_time(w);
    double prof = 1.0;
    world_ground_corr_step(w, dt);
    in->terrain = terrain_active(&w->terrain) ? &w->terrain : NULL;
    if (in->terrain != NULL) {
        agl -= terrain_height(&w->terrain, w->heli.pos[AX_X], w->heli.pos[AX_Y]);
    }
    world_atmosphere(e, h, &e->sigma, &e->delta, &e->theta);
    in->sigma = e->sigma;
    in->delta = e->delta;
    in->theta = e->theta;
    prof = world_wind_factor(e, agl);
    in->wind_from_deg = w->wind_from;
    in->wind_speed = w->wind_speed * prof;
    in->turbulence = w->turb;
    in->wind_extra[AX_X] = in->wind_extra[AX_Y] = in->wind_extra[AX_Z] = 0.0;
    if (e->gust_amp > 0.0) {
        if (e->gust_t < 0.0) {
            if (now >= e->gust_next) {
                e->gust_t = 0.0;
                e->gust_len = WORLD_GUST_LEN_MIN + WORLD_GUST_LEN_RANGE * rnd01(&w->rng);
                e->gust_peak = e->gust_amp * (WORLD_GUST_PEAK_MIN + WORLD_GUST_PEAK_RANGE * rnd01(&w->rng));
                e->gust_to = (w->wind_from + PHYS_DEG_HALF_REV + /* downwind, spread about it */
                              WORLD_GUST_DIR_RANGE * (rnd01(&w->rng) - SIM_UNIFORM_MID)) * PHYS_D2R;
                e->gust_vert = WORLD_GUST_VERT_RANGE * e->gust_peak * (rnd01(&w->rng) - SIM_UNIFORM_MID);
            }
        } else {
            e->gust_t += dt;
            if (e->gust_t >= e->gust_len) {
                double gap = -log(1.0 - rnd01(&w->rng)) * /* exponential: random arrivals */
                             ((e->gust_period > WORLD_GUST_GAP_MIN) ? e->gust_period : WORLD_GUST_GAP_MIN);
                e->gust_t = -1.0;
                e->gust_next = now + ((gap > WORLD_GUST_GAP_MIN) ? gap : WORLD_GUST_GAP_MIN);
            }
        }
        if (e->gust_t >= 0.0) {
            /* 1-cosine gust: (1 - cos(2 pi t / T)) / 2 = sin^2(pi t / T) */
            double sg = sin(PHYS_PI * e->gust_t / e->gust_len);
            double g = sg * sg;
            in->wind_extra[AX_X] += g * e->gust_peak * cos(e->gust_to);
            in->wind_extra[AX_Y] += g * e->gust_peak * sin(e->gust_to);
            in->wind_extra[AX_Z] += g * e->gust_vert;
        }
    }
    if (e->mb_on) {
        microburst(e, w->heli.pos, agl, in->wind_extra);
    }
    in->tr_drive_fail = w->tr_drive_fail;
}

void world_event(world_t *w, const char *level, const char *fmt, ...)
{
    world_event_t *e = &w->ev[w->ev_head];
    va_list ap;
    e->t = (double)(w->ms - w->epoch_ms) / PHYS_MS_PER_S;
    snprintf(e->level, sizeof(e->level), "%s", level);
    va_start(ap, fmt);
    vsnprintf(e->text, sizeof(e->text), fmt, ap);
    va_end(ap);
    w->ev_head = (w->ev_head + 1u) % WORLD_EVENTS;
    w->ev_count++;
}

static void nvm_path(const world_t *w, uint8_t i, char *buf, size_t n)
{
    snprintf(buf, n, "%s/lane_%c.nvm", w->nvm_dir, 'A' + i);
}

static void nvm_load(world_t *w, uint8_t i)
{
    char path[WORLD_PATH_LEN];
    FILE *f;
    if (w->nvm_dir[0] == '\0') {
        return;
    }
    nvm_path(w, i, path, sizeof(path));
    f = fopen(path, "rb");
    if (f != NULL) {
        size_t n = fread(w->lane[i].io.nvm, 1, HAL_NVM_SIZE, f);
        (void)n;
        fclose(f);
    }
}

void world_save_nvm(world_t *w)
{
    uint8_t i;
    if (w->nvm_dir[0] == '\0') {
        return;
    }
    for (i = 0; i < HAL_LANES; i++) {
        sim_lane_t *L = &w->lane[i];
        if (L->io.nvm_dirty) {
            char path[WORLD_PATH_LEN];
            FILE *f;
            nvm_path(w, i, path, sizeof(path));
            f = fopen(path, "wb");
            if (f != NULL) {
                fwrite(L->io.nvm, 1, HAL_NVM_SIZE, f);
                fclose(f);
                L->io.nvm_dirty = false;
            }
            L->nvm_saved_ms = w->ms;
        }
    }
}

/** Next major-frame boundary of the lane time base, at least delay ms from now. */
static uint64_t aligned(const world_t *w, uint32_t delay)
{
    uint64_t t = w->ms + delay - w->epoch_ms;
    uint64_t major = AZOS_MAJOR_US / PHYS_US_PER_MS;
    return w->epoch_ms + ((t + major - 1u) / major) * major;
}

static void lane_sensors(world_t *w, uint8_t i);

/** The processor port's NVM write service (azos_port_host), wrapped by lane_azos_nvm_write. */
static azos_bool (*s_port_nvm_write)(void *ctx, azos_u32 offset, const void *data, azos_u32 len);

/**
 * NVM write service of the AZOS fault log. The kernel writes its window of the lane's FRAM model
 * through the processor port, not through the HAL FRAM driver; tell the driver which pages
 * changed so that its NVM CRC CBIT learns them again instead of reporting a corrupted page.
 */
static azos_bool lane_azos_nvm_write(void *ctx, azos_u32 offset, const void *data, azos_u32 len)
{
    sim_lane_t *L = (sim_lane_t *)(void *)((char *)ctx - offsetof(sim_lane_t, host));
    azos_bool ok = s_port_nvm_write(ctx, offset, data, len);
    if (ok) {
        hal_sitl_nvm_written(&L->io, FCS_NVM_AZOS_LOG_ADDR + offset, len);
    }
    return ok;
}

/** Power-on reset of a lane: clear its registers (keeping NVM), start AZOS and the FCS. */
static void lane_boot(world_t *w, uint8_t i)
{
    sim_lane_t *L = &w->lane[i];
    static uint8_t nvm[HAL_NVM_SIZE];
    bool dirty = L->io.nvm_dirty;
    memcpy(nvm, L->io.nvm, sizeof(nvm));
    memset(&L->io, 0, sizeof(L->io));
    memcpy(L->io.nvm, nvm, sizeof(nvm));
    L->io.nvm_dirty = dirty;
    L->io.lane_id = i;
    L->io.rom_crc = WORLD_ROM_CRC;
    memset(&L->frozen, 0, sizeof(L->frozen));
    azos_port_host_init(&L->host, &L->port);
    azos_port_host_attach_nvm(&L->host, &L->port, &L->io.nvm[FCS_NVM_AZOS_LOG_ADDR],
                              FCS_NVM_AZOS_LOG_BYTES, &L->io.nvm_dirty);
    if (L->port.nvm_write != NULL) {
        s_port_nvm_write = L->port.nvm_write;
        L->port.nvm_write = lane_azos_nvm_write;
    }
    hal_sitl_bind(&L->hal, &L->io);
    lane_sensors(w, i);
    buses_lane_boot(w, i);
    if (fcs_lane_init(&L->fcs, &L->os, &L->port, &L->hal, false) != AZOS_OK ||
        azos_start(&L->os) != AZOS_OK) {
        world_event(w, "ALERT", "Lane %c failed to start AZOS", 'A' + i);
        L->run = LP_HALTED;
        return;
    }
    L->run = (L->lane_fault == LF_HALT) ? LP_HALTED : LP_RUNNING;
    L->boots++;
    L->boot_ms = w->ms;
    L->kicks_seen = 0;
    L->last_kick_ms = w->ms;
    L->relay = false;
    L->forced_open = false;
    L->tlm_ok = false;
    L->tlm_count = 0;
    L->ccdl_sent[0] = L->ccdl_sent[1] = 0;
    L->engaged_prev = false;
    L->state_prev = LS_BOOT;
    if (L->boots > 1u) {
        world_event(w, "INFO", "Lane %c booted (boot %u)", 'A' + i, (unsigned)L->boots);
    }
}

/** Schedule a reboot after a reset or watchdog bite. */
static void lane_reboot(world_t *w, uint8_t i, const char *why)
{
    sim_lane_t *L = &w->lane[i];
    world_event(w, "WARN", "Lane %c reset: %s", 'A' + i, why);
    L->run = LP_WAIT_BOOT;
    L->boot_at_ms = aligned(w, WORLD_REBOOT_DELAY_MS);
    L->relay = false;
}

/** Power a lane up or down when its power switch or its power supply (sim/elec.c) changes. */
static void lane_apply_power(world_t *w, uint8_t i)
{
    sim_lane_t *L = &w->lane[i];
    bool on = L->sw && elec_powered(&w->elec, i);
    if (L->powered == on) {
        return;
    }
    L->powered = on;
    sensors_power(w, i, on);
    if (on) {
        L->run = LP_WAIT_BOOT;
        L->boot_at_ms = aligned(w, 1u);
        world_event(w, "INFO", "Lane %c power on", 'A' + i);
    } else {
        L->run = LP_OFF;
        L->relay = false;
        world_event(w, "WARN", "Lane %c power off%s", 'A' + i, L->sw ? " (supply lost)" : "");
    }
}

void world_lane_power(world_t *w, uint8_t i, bool on)
{
    if (i >= HAL_LANES) {
        return;
    }
    w->lane[i].sw = on;
    lane_apply_power(w, i);
}

/** Electrical power system: one step, then the power of the lanes and of their MCE channels. */
static void elec_world_step(world_t *w)
{
    double n1[EL_GENS];
    uint8_t i;
    for (i = 0; i < EL_GENS; i++) {
        n1[i] = w->heli.eng[i].n1;
    }
    elec_step(&w->elec, n1, w->heli.wow, (double)WORLD_STEP_US * PHYS_S_PER_US);
    for (i = 0; i < HAL_LANES; i++) {
        lane_apply_power(w, i);
        act_sys_supply(&w->acts, i, elec_volts(&w->elec, i));
    }
}

void world_common_fault(world_t *w, uint8_t kind, double rate)
{
    uint8_t i, a;
    bool was_halt = (w->common_fault == CF_HALT);
    if (kind >= CF_COUNT) {
        return;
    }
    for (a = 0; a < HELI_ACTS; a++) {
        w->common_cmd[a] = w->acts.u[a].ch[world_fcs_lane(w)].pos_cmd;
    }
    w->common_fault = kind;
    w->common_t0 = world_time(w);
    w->common_rate = rate;
    for (i = 0; i < HAL_LANES; i++) {
        if (kind == CF_HALT) {
            w->lane[i].lane_fault = LF_HALT;
        } else if (was_halt && w->lane[i].lane_fault == LF_HALT) {
            w->lane[i].lane_fault = LF_NONE;
        }
    }
}

double world_common_cmd(const world_t *w, uint8_t act)
{
    double c = w->common_cmd[act % HELI_ACTS];
    if (w->common_fault == CF_RAMP && act == HAL_ACT_FWD) {
        c += w->common_rate * (world_time(w) - w->common_t0);
    }
    return (c < -1.0) ? -1.0 : ((c > 1.0) ? 1.0 : c);
}

void world_button(world_t *w, uint32_t b)
{
    uint8_t i;
    w->btn_seen |= b;
    if ((b & HAL_BTN_MW_ACK) != 0u && bcu_host_engaged(w)) {
        w->bcu.acked = true; /* the warning unit takes the acknowledgement of BACKUP FCS */
    }
    if (sensors_button(w, b)) {
        return; /* make and bounce edges latched by sensors_cockpit */
    }
    for (i = 0; i < HAL_LANES; i++) {
        w->lane[i].io.cockpit.buttons |= b;
    }
}

void world_maint(world_t *w, uint8_t i, const char *text)
{
    sim_lane_t *L;
    size_t n;
    if (i >= HAL_LANES) {
        return;
    }
    L = &w->lane[i];
    n = strlen(text);
    if (n > HAL_MAINT_MAX - 1u) {
        n = HAL_MAINT_MAX - 1u;
    }
    memcpy(L->io.maint_in, text, n);
    L->io.maint_in[n] = '\0';
    L->io.maint_in_len = (uint16_t)n;
}

int32_t world_geo_code(double deg)
{
    /* modulo 2^32: 180 deg east is the code of 180 deg west */
    return (int32_t)(uint32_t)(int64_t)llround(deg / WORLD_GEO_HALF_TURN_DEG * WORLD_GEO_CODES_HALF_TURN);
}

void world_geo_deg(const world_t *w, double n, double e, double *lat, double *lon)
{
    ig_geo_origin_t g;
    ig_geo_set_origin(&g, w->geo_lat, w->geo_lon, w->geo_elev);
    ig_geo_to_geo(&g, n, e, lat, lon);
}

hal_geo_t world_geo(const world_t *w, double n, double e)
{
    hal_geo_t p;
    double lat, lon;
    world_geo_deg(w, n, e, &lat, &lon);
    p.lat = world_geo_code(lat);
    p.lon = world_geo_code(lon);
    return p;
}

void world_geo_local(const world_t *w, double lat, double lon, double *n, double *e)
{
    ig_geo_origin_t g;
    ig_geo_set_origin(&g, w->geo_lat, w->geo_lon, w->geo_elev);
    ig_geo_to_local(&g, lat, lon, n, e);
}

hal_geo_t world_geo_shift(hal_geo_t p, double dn, double de)
{
    double lat = (double)p.lat / WORLD_GEO_CODES_HALF_TURN * WORLD_GEO_HALF_TURN_DEG;
    double m_per_code = ig_geo_gaussian_radius(lat) * PHYS_PI / WORLD_GEO_CODES_HALF_TURN;
    double c = cos(lat * PHYS_D2R);
    hal_geo_t q;
    if (c < WORLD_GEO_COS_MIN) c = WORLD_GEO_COS_MIN;
    q.lat = (int32_t)((uint32_t)p.lat + (uint32_t)(int64_t)llround(dn / m_per_code));
    q.lon = (int32_t)((uint32_t)p.lon + (uint32_t)(int64_t)llround(de / (m_per_code * c)));
    return q;
}

void world_mag_update(world_t *w)
{
    wmm_field_t f;
    ig_geo_origin_t g;
    double lat, lon, cg, sg;
    double n = w->heli.pos[AX_X], e = w->heli.pos[AX_Y];
    ig_geo_set_origin(&g, w->geo_lat, w->geo_lon, w->geo_elev);
    ig_geo_to_geo(&g, n, e, &lat, &lon);
    w->geo_conv = ig_geo_grid_convergence(&g, n, e) * PHYS_D2R;
    wmm_field(lat, lon, w->geo_elev, wmm_year_of(time(NULL)), &f);
    /* the field along the simulator's axes: its north axis points at the true bearing geo_conv */
    cg = cos(w->geo_conv);
    sg = sin(w->geo_conv);
    w->mag_ned[AX_X] = f.x * cg + f.y * sg;
    w->mag_ned[AX_Y] = f.y * cg - f.x * sg;
    w->mag_ned[AX_Z] = f.z;
    w->mag_var = f.decl;
}

void world_init(world_t *w, const char *nvm_dir)
{
    uint8_t i, k;
    memset(w, 0, sizeof(*w));
    snprintf(w->nvm_dir, sizeof(w->nvm_dir), "%s", (nvm_dir != NULL) ? nvm_dir : "");
    w->geo_lat = GEO_DEFAULT_LAT;
    w->geo_lon = GEO_DEFAULT_LON;
    snprintf(w->geo_name, sizeof(w->geo_name), "%s", GEO_DEFAULT_NAME);
    world_mag_update(w);
    snprintf(w->terrain_dir, sizeof(w->terrain_dir), "%s", TERRAIN_DEFAULT_DIR);
    terrain_init(&w->terrain);
    w->rng = WORLD_RNG_SEED;
    buses_init(&w->bus, w);
    elec_init(&w->elec);
    bcu_host_init(w);
    mon_host_init(w);
    ecu_host_init(w);
    for (i = 0; i < HAL_LANES; i++) {
        w->lane[i].powered = true;
        w->lane[i].sw = true;
        for (k = 0; k < WORLD_BIAS_SEEDS; k++) {
            w->lane[i].bias_seed[k] = gauss(&w->rng);
        }
        nvm_load(w, i);
    }
    w->ck.sel_alt = WORLD_SEL_ALT_DEF;
    w->ck.sel_spd = WORLD_SEL_SPD_DEF;
    w->ck.wp_n = WORLD_WP_N_DEF;
    w->ck.wp_e = 0.0;
    act_sys_init(&w->acts, w->rng);
    drivetrain_init(&w->dt);
    sim_obstacles_init(&w->obs, NULL);
    sim_camera_init(&w->cam);
    sim_vision_init(&w->vis);
    sim_lidar_init(&w->lid);
    world_env_defaults(w);
    sensors_init(w);
    world_reset(w, HELI_RESET_GROUND);
}

void world_reset(world_t *w, heli_reset_t mode)
{
    heli_start_t s;
    memset(&s, 0, sizeof(s));
    if (mode == HELI_RESET_HOVER) {
        s.height = HELI_HOVER_HEIGHT;
    } else if (mode == HELI_RESET_CRUISE) {
        s.height = HELI_CRUISE_HEIGHT;
        s.speed = HELI_CRUISE_SPEED;
    }
    (void)world_start(w, &s);
}

bool world_start(world_t *w, const heli_start_t *s)
{
    uint8_t i;
    bool air = s->height > 0.0;
    bool ok;
    memset(&w->hin, 0, sizeof(w->hin));
    memset(&w->heli, 0, sizeof(w->heli));
    w->start_serial++;
    w->start_ms = w->ms;
    w->ground_snap = true;
    /* the image generator's ground of the last place is not this one's: the simulator's own until
       the IG answers here (world_ground_snap) */
    w->terrain.corr = 0.0;
    w->terrain.corr_on = false;
    w->heli.pos[AX_Z] = -(air ? s->height : 0.0);
    w->heli.pos[AX_X] = s->n;
    w->heli.pos[AX_Y] = s->e;
    if (terrain_active(&w->terrain)) {
        w->heli.pos[AX_Z] -= terrain_height(&w->terrain, s->n, s->e);
    }
    env_step(w); /* atmosphere and mean wind at the start point (no gust yet) */
    w->hin.wind_extra[AX_X] = w->hin.wind_extra[AX_Y] = w->hin.wind_extra[AX_Z] = 0.0;
    if (w->env.mb_on) {
        microburst(&w->env, w->heli.pos, air ? s->height : 0.0, w->hin.wind_extra);
    }
    drivetrain_set_load(&w->dt, w->dt.load_kg, true);
    w->hin.mass = drivetrain_mass(&w->dt);
    ok = heli_start(&w->heli, s, &w->hin);
    {
        heli_in_t keep = w->hin;
        memset(&w->hin, 0, sizeof(w->hin));
        w->hin.sigma = keep.sigma;
        w->hin.delta = keep.delta;
        w->hin.theta = keep.theta;
        w->hin.wind_from_deg = keep.wind_from_deg;
        w->hin.wind_speed = keep.wind_speed;
        w->hin.turbulence = keep.turbulence;
        memcpy(w->hin.wind_extra, keep.wind_extra, sizeof(keep.wind_extra));
        w->hin.mass = keep.mass;
        w->hin.terrain = keep.terrain;
    }
    for (i = 0; i < HELI_ENGINES; i++) {
        w->hin.wf[i] = heli_trim_wf(w->heli.eng[i].n1, &w->hin);
        w->hin.fuel_valve[i] = w->heli.eng[i].lit;
        w->fmu_hold[i] = w->hin.wf[i];
    }
    w->fmu_reversion = false;
    drivetrain_start(&w->dt, &w->heli, &w->hin);
    memset(w->hyd_fail, 0, sizeof(w->hyd_fail));
    memset(w->eng_flameout, 0, sizeof(w->eng_flameout));
    memset(w->eng_hotstart, 0, sizeof(w->eng_hotstart));
    memset(w->eng_hungstart, 0, sizeof(w->eng_hungstart));
    memset(w->eng_blowout, 0, sizeof(w->eng_blowout));
    memset(w->act_fault, 0, sizeof(w->act_fault));
    w->tr_drive_fail = false;
    w->ck.lon = w->ck.lat = w->ck.ped = 0.0;
    w->ck.maint_sw = false;
    w->ck.direct_sw = false;
    if (!air && !s->rotor) {
        w->ck.coll = 0.0;
        w->ck.eng_sw[0] = w->ck.eng_sw[1] = HAL_ENG_SW_OFF;
        w->hold = false;
    } else {
        /* engines running: hold the aircraft until the lanes have engaged */
        w->ck.coll = air ? WORLD_COLL_AIR : 0.0;
        w->ck.eng_sw[0] = w->ck.eng_sw[1] = HAL_ENG_SW_FLY;
        w->ck.sel_alt = w->env.elev + heli_height(&w->heli);
        w->ck.sel_hdg_deg = fmod(fmod(s->hdg_deg, PHYS_DEG_REV) + PHYS_DEG_REV, PHYS_DEG_REV);
        w->ck.sel_spd = (s->speed > WORLD_SEL_SPD_MIN) ? s->speed : WORLD_SEL_SPD_DEF;
        w->hold = true;
        w->hold_until_ms = w->ms + WORLD_HOLD_MAX_MS;
    }
    for (i = 0; i < HELI_ACTS; i++) {
        w->hin.act_cmd[i] = w->heli.act[i];
    }
    w->hin.act_external = true;
    act_sys_reset(&w->acts, w->heli.act);
    w->epoch_ms = w->ms;
    w->gnss_hold_t = -1.0;
    w->crash_reported = false;
    sim_obstacles_restart(w);
    sim_camera_restart(w);
    sim_vision_restart(w);
    sim_lidar_restart(w);
    w->resets++;
    sensors_flight(w, air || s->rotor);
    buses_restart(&w->bus);
    elec_start(&w->elec, air || s->rotor);
    bcu_host_start(w);
    mon_host_start(w);
    ecu_host_start(w);
    w->common_fault = CF_NONE;
    for (i = 0; i < HAL_LANES; i++) {
        sim_lane_t *L = &w->lane[i];
        if (L->sw && !L->powered) {
            /* a lane left without supply by the last run: its supply is back */
            L->powered = true;
            sensors_power(w, i, true);
        }
        L->lane_fault = LF_NONE;
        memset(L->sf, 0, sizeof(L->sf));
        memset(&L->io.cockpit, 0, sizeof(L->io.cockpit));
        L->io.fail_ram = L->io.fail_rom = L->io.fail_wdg = L->io.fail_io = false;
        if (L->powered) {
            L->run = LP_WAIT_BOOT;
            L->boot_at_ms = w->ms;
        } else {
            L->run = LP_OFF;
        }
        L->relay = false;
    }
    if (!air) {
        world_event(w, "INFO", "Simulator reset: on the ground, %s", s->rotor ? "engines running" : "engines off");
    } else if (s->speed < 1.0 && fabs(s->vs) < WORLD_MSG_TOL_VS && fabs(s->hdg_deg) < WORLD_MSG_TOL_HDG &&
               fabs(s->n) < WORLD_MSG_TOL_POS && fabs(s->e) < WORLD_MSG_TOL_POS) {
        world_event(w, "INFO", "Simulator reset: hover at %.0f m", s->height);
    } else {
        world_event(w, "INFO",
                    "Simulator reset: %.0f m, heading %03.0f, %.0f m/s, %+.1f m/s vertical at N %.0f E %.0f%s",
                    s->height, fmod(fmod(s->hdg_deg, PHYS_DEG_REV) + PHYS_DEG_REV, PHYS_DEG_REV), s->speed,
                    s->vs, s->n, s->e, ok ? "" : " (not trimmed)");
    }
    return ok;
}

/* ---- Sensors -------------------------------------------------------------------------------- */

/** Fault magnitude in SI units for a group. */
static double fault_value(const sensor_fault_t *f, uint8_t g)
{
    double v = (f->value != 0.0) ? f->value : k_default_value[g];
    if (g == SF_IMU || g == SF_AHRS) {
        v *= PHYS_D2R;
    }
    return v;
}

/** Apply a bias-like offset to the primary fields of a group. */
static void offset_group(hal_sitl_io_t *io, uint8_t g, double d)
{
    float df = (float)d;
    uint8_t a;
    switch (g) {
    case SF_IMU: io->imu.p += df; io->imu.q += df; io->imu.r += df; break;
    case SF_AHRS: io->ahrs.phi += df; io->ahrs.theta += df; break;
    case SF_AIR: sensors_air_offset(&io->air, d); break;
    case SF_RADALT: io->radalt.height += df; break;
    case SF_GNSS:
        io->gnss.pos = world_geo_shift(io->gnss.pos, d, d);
        io->gnss.alt += df;
        io->gnss.vel_n += WORLD_GNSS_VEL_FAULT_H * df;
        io->gnss.vel_e += WORLD_GNSS_VEL_FAULT_H * df;
        io->gnss.vel_d += WORLD_GNSS_VEL_FAULT_V * df;
        break;
    case SF_INCEPT: io->inc.lon += df; io->inc.lat += df; io->inc.ped += df; break;
    case SF_LVDT:
        for (a = 0; a < HAL_ACTS; a++) {
            io->act_fb.pos[a] += df;
        }
        break;
    case SF_NR: default: io->rotor.nr += df; break;
    }
}

/** Copy a group's values between register blocks. */
static void copy_group(hal_sitl_io_t *dst, const hal_sitl_io_t *src, uint8_t g)
{
    switch (g) {
    case SF_IMU: dst->imu = src->imu; break;
    case SF_AHRS: dst->ahrs = src->ahrs; break;
    case SF_AIR: dst->air = src->air; break;
    case SF_RADALT: dst->radalt = src->radalt; break;
    case SF_GNSS: dst->gnss = src->gnss; break;
    case SF_INCEPT: dst->inc = src->inc; break;
    case SF_LVDT: memcpy(dst->act_fb.pos, src->act_fb.pos, sizeof(dst->act_fb.pos)); break;
    case SF_NR: default: dst->rotor = src->rotor; break;
    }
}

static void set_valid(hal_sitl_io_t *io, uint8_t g, bool ok)
{
    switch (g) {
    case SF_IMU: io->imu_ok = ok; break;
    case SF_AHRS: io->ahrs_ok = ok; break;
    case SF_AIR: io->air_ok = ok; break;
    case SF_RADALT: io->radalt_ok = io->radalt_ok && ok; break;
    case SF_GNSS: io->gnss_ok = ok; break;
    case SF_INCEPT: io->inc_ok = ok; break;
    case SF_LVDT: io->act_fb_ok = ok; break;
    case SF_NR: default: io->rotor_ok = ok; break;
    }
}

static void hardover_group(hal_sitl_io_t *io, uint8_t g)
{
    uint8_t a;
    switch (g) {
    case SF_IMU: io->imu.p = io->imu.q = io->imu.r = WORLD_HO_IMU_RATE; break;
    case SF_AHRS: io->ahrs.phi = 1.0f; io->ahrs.theta = 1.0f; break;
    case SF_AIR: sensors_air_hardover(&io->air); break;
    case SF_RADALT: io->radalt.height = 0.0f; break;
    case SF_GNSS:
        io->gnss.pos = world_geo_shift(io->gnss.pos, WORLD_HO_GNSS_N, 0.0);
        io->gnss.alt += WORLD_HO_GNSS_ALT;
        io->gnss.vel_n = WORLD_HO_GNSS_VN;
        break;
    case SF_INCEPT: io->inc.lon = 1.0f; io->inc.lat = 1.0f; break;
    case SF_LVDT:
        for (a = 0; a < HAL_ACTS; a++) {
            io->act_fb.pos[a] = 1.0f;
        }
        break;
    case SF_NR: default: io->rotor.nr = WORLD_HO_NR; break;
    }
}

/** Fill a lane's input registers from the aircraft truth, with noise and injected faults. */
static void lane_sensors(world_t *w, uint8_t i)
{
    sim_lane_t *L = &w->lane[i];
    hal_sitl_io_t *io = &L->io;
    const heli_t *h = &w->heli;
    uint32_t *rng = &w->rng;
    double t = (double)(w->ms - w->epoch_ms) / PHYS_MS_PER_S;
    uint8_t g;
    uint32_t buttons = io->cockpit.buttons;

    sensors_lane(w, i); /* sensor values with their error models (sim/sensors.c) */
    for (g = 0; g < HAL_ENGINES; g++) {
        io->eng_mon_ok[g] = true;
    }
    drivetrain_sensors(&w->dt, i, h, io->eng_mon, &io->drivetrain, &io->fuel);
    for (g = 0; g < HAL_ENGINES; g++) {
        io->eng_mon[g].fuel_rev = ecu_host_lamp_line(w, g); /* the transfer valve switch, through the EIU */
    }
    io->drivetrain_ok = true;
    io->fuel_ok = true;
    elec_monitor(&w->elec, &io->elec);
    io->elec_ok = true;
    io->act_fb.engaged = L->relay;
    io->act_fb_ok = true;
    io->cockpit.wow = h->wow;
    io->cockpit.eng_switch[0] = w->ck.eng_sw[0];
    io->cockpit.eng_switch[1] = w->ck.eng_sw[1];
    io->cockpit.maint_switch = w->ck.maint_sw;
    io->cockpit.direct_law = w->ck.direct_sw;
    io->cockpit.buttons = buttons;
    io->cockpit.sel_hdg = (float)(fmod(w->ck.sel_hdg_deg + PHYS_DEG_REV, PHYS_DEG_REV) * PHYS_D2R);
    io->cockpit.sel_alt = (float)w->ck.sel_alt;
    io->cockpit.sel_spd = (float)w->ck.sel_spd;
    io->cockpit.wp = world_geo(w, w->ck.wp_n, w->ck.wp_e);
    sensors_cockpit(w, i);
    io->route_ok = w->mis.uploaded;
    if (w->mis.uploaded) {
        io->route = w->mis.up;
        if ((w->mis.corrupt & (1u << i)) != 0u) io->route.crc ^= SIM_MISSION_CRC_FLIP;
    }
    io->obst_ok = w->mis.uploaded;
    if (w->mis.uploaded) {
        /* the loader's copy of the obstacle list, refreshed when the upload or its injected fault changes */
        uint32_t crc = w->mis.obst_up.crc ^ (((w->mis.obst_corrupt & (1u << i)) != 0u) ? SIM_MISSION_CRC_FLIP : 0u);
        if (io->obst.id != w->mis.obst_up.id || io->obst.crc != crc || io->obst.n != w->mis.obst_up.n) {
            io->obst = w->mis.obst_up;
            io->obst.crc = crc;
        }
    }

    for (g = 0; g < SF_COUNT; g++) {
        sensor_fault_t *f = &L->sf[g];
        switch (f->mode) {
        case FM_FREEZE:
            if (!f->frozen) {
                copy_group(&L->frozen, io, g);
                f->frozen = true;
            }
            copy_group(io, &L->frozen, g);
            break;
        case FM_BIAS:
            offset_group(io, g, fault_value(f, g));
            break;
        case FM_NOISE:
            offset_group(io, g, fault_value(f, g) * gauss(rng));
            break;
        case FM_HARDOVER:
            hardover_group(io, g);
            break;
        case FM_INVALID:
            set_valid(io, g, false);
            break;
        case FM_DRIFT:
            offset_group(io, g, fault_value(f, g) * (t - f->t0));
            break;
        default:
            break;
        }
    }
}

/* ---- Backplane step -------------------------------------------------------------------------- */

static bool lane_running(const sim_lane_t *L)
{
    return L->run == LP_RUNNING;
}

/** The vote-out ballot carried by a lane's latest command message (decoded with the lanes' own
    CCDL decoder, fcs_ccdl.c), or 0 when there is none or it does not pass its checks. */
static uint8_t ballot(const sim_lane_t *L, uint8_t lane)
{
    const hal_sitl_mailbox_t *m = &L->io.ccdl_tx[CCDL_CH_COMMANDS];
    ccdl_cmd_msg_t c;
    if (!lane_running(L) || (fcs_ccdl_cmd_decode(m->data, m->len, lane, &c) != FCS_CCDL_OK)) {
        return 0u;
    }
    return c.vote_out;
}

/** Servo engage relays (with the 2-out-of-3 hardware disconnect) and actuator command. */
static void relays_and_servos(world_t *w)
{
    uint8_t i, a, n = 0;
    double sum[HELI_ACTS] = { 0.0, 0.0, 0.0, 0.0 };
    for (i = 0; i < HAL_LANES; i++) {
        sim_lane_t *L = &w->lane[i];
        uint8_t o1 = (uint8_t)((i + 1u) % HAL_LANES);
        uint8_t o2 = (uint8_t)((i + HAL_LANES - 1u) % HAL_LANES);
        uint8_t bit = (uint8_t)(1u << i);
        bool wdg_ok = (w->ms - L->last_kick_ms) <= WORLD_WDG_TIMEOUT_MS;
        bool was = L->relay;
        L->forced_open = ((ballot(&w->lane[o1], o1) & bit) != 0u) && ((ballot(&w->lane[o2], o2) & bit) != 0u);
        L->relay = lane_running(L) && L->io.act_cmd.engage && !L->forced_open && wdg_ok;
        if (L->run == LP_HALTED && wdg_ok) {
            L->relay = was; /* a halted lane keeps its last drive until the watchdog bites */
        }
        /* the lane's monitor relay is in series (docs/design/lane-monitor.md section 3) */
        L->relay = L->relay && mon_host_closed(w, i);
        if (lane_running(L)) {
            /* the commands the lane's MCE bus interfaces received this step (a lane with the
             * "hardover" fault sends a wrong but well-formed command, sim/devices/dev_can.c) */
            for (a = 0; a < HELI_ACTS; a++) {
                L->drive[a] = L->io.act_cmd.pos[a];
            }
        }
        act_sys_power(&w->acts, i, L->relay, L->powered);
        if (L->relay) {
            for (a = 0; a < HELI_ACTS; a++) {
                sum[a] += L->drive[a];
            }
            n++;
        }
        if (L->relay != L->engaged_prev && (w->ms - w->epoch_ms) > WORLD_ENGAGE_EVENT_MS) {
            if (L->relay) {
                world_event(w, "INFO", "Lane %c engaged", 'A' + i);
            } else {
                world_event(w, "WARN", "Lane %c disengaged%s", 'A' + i,
                            L->forced_open ? " (2oo3 hardware disconnect)"
                                           : (!wdg_ok ? " (watchdog)" : (!mon_host_closed(w, i) ? " (monitor relay open)" : "")));
            }
        }
        L->engaged_prev = L->relay;
    }
    w->hin.act_driven = (n > 0u);
    if (n > 0u) {
        for (a = 0; a < HELI_ACTS; a++) {
            w->hin.act_cmd[a] = sum[a] / (double)n;
        }
    }
}

/** Cockpit annunciators: a lamp is lit by any running lane; the aural alert of the first lane
 *  that sounds one is played. */
static void annunciators(world_t *w)
{
    int i;
    memset(&w->annunc, 0, sizeof(w->annunc));
    for (i = 0; i < (int)HAL_LANES; i++) {
        const sim_lane_t *L = &w->lane[i];
        if (!lane_running(L)) {
            continue;
        }
        w->annunc.master_warning = w->annunc.master_warning || L->io.annunc.master_warning;
        w->annunc.master_caution = w->annunc.master_caution || L->io.annunc.master_caution;
        if (w->annunc.aural == 0u) {
            w->annunc.aural = L->io.annunc.aural;
        }
    }
    /* the backup control unit lights MASTER WARNING itself: no lane may be alive to do it */
    if (bcu_host_engaged(w) && !w->bcu.acked) {
        w->annunc.master_warning = true;
        if (w->annunc.aural == 0u) {
            w->annunc.aural = (uint8_t)(CAS_BACKUP_FCS + 1u);
        }
    }
    /* the engine annunciator lights MASTER CAUTION through its hard-wired OR with the lanes' output */
    w->annunc.master_caution = w->annunc.master_caution || w->ecu.master_caution;
}

/** Slots of the engine command votes, in the order of the lanes that vote (not lane letters). */
enum { SLOT_A = 0, SLOT_B, SLOT_C };
/** At least half of the n voting lanes (k of them) ask for it. */
#define VOTE_MAJORITY(k, n) ((2u * (k)) >= (n)) /* rules: allow MAGIC -- majority: 2 k >= n */

/** The engine switch's own contact closes the shut-off valve: at OFF for the hold time of the
    valve's solenoid (WORLD_SOV_HOLD_MS), so that the transit between FLY and IDLE does not. */
static bool switch_off(const world_t *w, uint8_t e)
{
    return w->sw_off_us[e] >= WORLD_SOV_HOLD_MS * PHYS_US_PER_MS;
}

/**
 * An engine without its controller. A fuel metering unit that gets no fuel demand (from the lanes,
 * or with "ecu authority on" from a channel of its engine control unit) falls back to its own
 * mechanical governor: from the last demand it adds fuel in proportion to the underspeed of the
 * power turbine (WORLD_FMU_REV_GAIN, a flyweight governor with droop), not below
 * WORLD_FMU_REV_WF_MIN. The engine switch at OFF closes the fuel shut-off valve of its engine
 * directly. With the switch at IDLE the governor is on its idle stop: it holds the last flow and
 * only reduces it on an overspeed, so that the pre-flight test at ground idle does not run the
 * rotor up. No start, no torque or temperature limit, no one-engine-inoperative rating. Assumed:
 * docs/design/assumed-data.md; the function is defined in docs/design/engine-control-units.md
 * section 8 (HLR-ECU-016).
 */
static void engine_reversion(world_t *w, uint8_t e)
{
    if (switch_off(w, e)) {
        w->hin.fuel_valve[e] = false;
    } else if (w->heli.eng[e].lit) {
        double under = 1.0 - w->dt.n2[e] / PHYS_PERCENT;
        double wf;
        if (w->ck.eng_sw[e] == HAL_ENG_SW_IDLE && under > 0.0) {
            under = 0.0; /* idle stop: the last flow is held, and only reduced on an overspeed */
        }
        wf = w->fmu_hold[e] + WORLD_FMU_REV_GAIN * under;
        w->hin.wf[e] = (wf < WORLD_FMU_REV_WF_MIN) ? WORLD_FMU_REV_WF_MIN : ((wf > 1.0) ? 1.0 : wf);
    } else {
        /* not running: nothing starts it */
    }
}

/** With "ecu authority on": each fuel metering unit takes the fuel demand and discretes of the
    channel of its engine control unit that drives its torque motor; the engine switch at OFF
    still closes the shut-off valve directly. False when no channel of engine e drives. */
static bool engine_ecu(world_t *w, uint8_t e)
{
    hal_engine_cmd_t cmd;
    if (!ecu_host_engine(w, e, &cmd)) {
        return false;
    }
    w->hin.wf[e] = cmd.wf[e];
    w->fmu_hold[e] = cmd.wf[e];
    w->hin.fuel_valve[e] = cmd.fuel_valve[e] && !switch_off(w, e);
    w->hin.ignition[e] = cmd.ignition[e];
    w->hin.starter[e] = cmd.starter[e];
    return true;
}

/** Engine interface: median fuel demand and majority discretes of the running lanes. */
static void engine_commands(world_t *w)
{
    uint8_t e, i, n = 0;
    const hal_engine_cmd_t *c[HAL_LANES];
    uint8_t pumps = 0;
    bool rev = false;
    for (i = 0; i < HAL_LANES; i++) {
        if (lane_running(&w->lane[i]) && w->lane[i].tlm_ok && buses_eiu_channel_ok(w, i)) {
            c[n++] = &w->lane[i].io.eng_cmd;
            pumps += w->lane[i].io.act_cmd.aux_pump ? 1u : 0u;
        }
    }
    for (e = 0; n > 0u && e < HELI_ENGINES; e++) {
        double v[HAL_LANES];
        uint8_t valve = 0, ign = 0, st = 0;
        for (i = 0; i < n; i++) {
            v[i] = c[i]->wf[e];
            valve += c[i]->fuel_valve[e] ? 1u : 0u;
            ign += c[i]->ignition[e] ? 1u : 0u;
            st += c[i]->starter[e] ? 1u : 0u;
        }
        if (n == HAL_LANES) {
            double lo = fmin(v[SLOT_A], fmin(v[SLOT_B], v[SLOT_C]));
            double hi = fmax(v[SLOT_A], fmax(v[SLOT_B], v[SLOT_C]));
            w->hin.wf[e] = v[SLOT_A] + v[SLOT_B] + v[SLOT_C] - lo - hi;
        } else if (n == HAL_LANES - 1u) {
            w->hin.wf[e] = 0.5 * (v[SLOT_A] + v[SLOT_B]); /* rules: allow MAGIC -- mean of the two voting lanes */
        } else {
            w->hin.wf[e] = v[SLOT_A];
        }
        w->fmu_hold[e] = w->hin.wf[e];
        w->hin.fuel_valve[e] = VOTE_MAJORITY(valve, n);
        w->hin.ignition[e] = VOTE_MAJORITY(ign, n);
        w->hin.starter[e] = VOTE_MAJORITY(st, n);
    }
    if (n > 0u) {
        w->hin.aux_pump = VOTE_MAJORITY(pumps, n) && pumps > 0u;
    }
    for (e = 0; e < HELI_ENGINES; e++) {
        bool driven;
        if (w->ck.eng_sw[e] != HAL_ENG_SW_OFF) {
            w->sw_off_us[e] = 0u;
        } else if (!switch_off(w, e)) {
            w->sw_off_us[e] += WORLD_STEP_US;
        } else {
            /* held */
        }
        driven = w->ecu.authority ? engine_ecu(w, e) : (n > 0u);
        w->ecu.driven[e] = w->ecu.driven[e] || driven;
        if (w->ecu.authority && w->ecu.tested[e] && !w->ecu.driven[e] &&
            w->ecu.start_us[e] < ECUH_START_GRACE_MS * PHYS_US_PER_MS) {
            /* a start of the simulator with the engine running: the metering unit holds its flow
               while the channels of its unit come up (an artefact of the start, not a reversion) */
            w->ecu.start_us[e] += WORLD_STEP_US;
            w->ecu.fmv[e] = w->hin.wf[e];
            continue;
        }
        /* the transfer valve: spring-loaded to the reversion governor when no coil is energised.
           It is moved by fuel pressure: it goes there only with the engine running, and stays
           until a channel drives again */
        bool held = w->ecu.fmu_fault[e] == (uint8_t)FMUF_HELD && w->ecu.rev[e];
        if (driven && !held) {
            w->ecu.rev[e] = false;
        } else if (w->ecu.fmu_fault[e] == (uint8_t)FMUF_STUCK && !w->ecu.rev[e]) {
            /* stuck in the normal position: the metering valve falls to its null, nothing governs */
            if (switch_off(w, e)) {
                w->hin.fuel_valve[e] = false;
            }
            w->hin.wf[e] = WORLD_FMU_NULL_WF;
            rev = true;
        } else {
            engine_reversion(w, e);
            w->ecu.rev[e] = w->heli.eng[e].lit || w->ecu.rev[e];
            rev = true;
        }
        w->ecu.fmv[e] = w->hin.wf[e];
    }
    if (rev && !w->fmu_reversion && w->heli.eng[0].lit && (w->ms - w->epoch_ms) > WORLD_ENGAGE_EVENT_MS) {
        world_event(w, "ALERT", "%s", w->ecu.authority
                                          ? "No engine control unit channel drives: fuel metering unit on its reversion governor"
                                          : "No lane commands the engines: fuel metering units on their reversion governors");
    }
    w->fmu_reversion = rev;
}

/** Collect telemetry frames and maintenance replies. */
static void collect(world_t *w)
{
    uint8_t i, k;
    for (i = 0; i < HAL_LANES; i++) {
        sim_lane_t *L = &w->lane[i];
        if (L->io.bus_count != L->tlm_count) {
            L->tlm_count = L->io.bus_count;
            if (L->io.bus_len == sizeof(fcs_bus_msg_t)) {
                fcs_bus_msg_t m;
                memcpy(&m, L->io.bus, sizeof(m));
                if (m.magic == FCS_BUS_MAGIC) {
                    L->tlm = m;
                    L->tlm_ok = true;
                }
            }
        }
        for (k = 0; k < L->io.maint_out_n; k++) {
            world_reply_t *r = &w->rep[w->rep_head];
            r->lane = i;
            snprintf(r->text, sizeof(r->text), "%s", L->io.maint_out[k]);
            w->rep_head = (w->rep_head + 1u) % WORLD_REPLIES;
            w->rep_count++;
        }
        L->io.maint_out_n = 0;
        if (L->tlm_ok && lane_running(L)) {
            uint8_t st = L->tlm.fcs.lane_state;
            if (st != L->state_prev) {
                if (st == LS_FAILED) {
                    world_event(w, "ALERT", "Lane %c FAILED (self-detected fault)", 'A' + i);
                } else if (st == LS_OPERATE && L->state_prev == LS_PBIT) {
                    world_event(w, "INFO", "Lane %c PBIT passed", 'A' + i);
                } else if (st == LS_OPERATE && L->state_prev == LS_FAILED) {
                    world_event(w, "INFO", "Lane %c restored by FCC reset", 'A' + i);
                }
                L->state_prev = st;
            }
        }
    }
}

uint8_t world_fcs_lane(const world_t *w)
{
    uint8_t i;
    for (i = 0; i < HAL_LANES; i++) {
        if (w->lane[i].relay && w->lane[i].tlm_ok) {
            return i;
        }
    }
    for (i = 0; i < HAL_LANES; i++) {
        if (lane_running(&w->lane[i]) && w->lane[i].tlm_ok) {
            return i;
        }
    }
    return 0;
}

static world_nan_stats_t g_nan; /* since the last world_nan_take */

world_nan_stats_t world_nan_take(void)
{
    world_nan_stats_t s = g_nan;
    memset(&g_nan, 0, sizeof(g_nan));
    return s;
}

/** An event, once, when a lane begins to hold a record of a value that is not a number: an input
    of its control law or a lane's command message (docs/design/control-law-design.md 2.9). */
static void nan_watch(world_t *w)
{
    uint8_t i;
    for (i = 0; i < HAL_LANES; i++) {
        sim_lane_t *L = &w->lane[i];
        const fcs_p0_t *p0 = &L->fcs.p0;
        bool now = lane_running(L) && ((p0->in_nan_seen != 0u) || (p0->cmd_nan_seen != 0u));
        if (now && !L->nan_seen) {
            world_event(w, "WARN", "Lane %c: a value that is not a number (law input %u, command messages of lanes 0x%X)",
                        'A' + i, (unsigned)p0->in_nan_seen, (unsigned)p0->cmd_nan_seen);
            if (g_nan.count == 0u) {
                (void)snprintf(g_nan.first, sizeof(g_nan.first), "lane %c t=%.2f law input %u, command messages 0x%X", 'A' + i,
                               (double)(w->ms - w->epoch_ms) / PHYS_MS_PER_S, (unsigned)p0->in_nan_seen, (unsigned)p0->cmd_nan_seen);
            }
            g_nan.count++;
        }
        L->nan_seen = now;
    }
}

void world_step(world_t *w)
{
    uint8_t i;
    if (w->heli.crashed) {
        if (!w->crash_reported) {
            w->crash_reported = true;
            world_event(w, "ALERT", "CRASH: %s", w->heli.crash_reason);
            sim_obstacles_crashed(w);
        }
        return;
    }
    w->steps++;
    w->us += WORLD_STEP_US;
    w->ms = w->us / PHYS_US_PER_MS;

    elec_world_step(w); /* bus voltages and the power of every consumer for this step */
    sensors_common(w); /* before a lane boots: its first sensor samples prime the sensor lags */
    for (i = 0; i < HAL_LANES; i++) {
        sim_lane_t *L = &w->lane[i];
        if (L->powered && L->run == LP_WAIT_BOOT && w->ms >= L->boot_at_ms) {
            lane_boot(w, i);
        }
    }

    for (i = 0; i < HAL_LANES; i++) {
        sim_lane_t *L = &w->lane[i];
        if (lane_running(L)) {
            if (L->lane_fault == LF_HALT) {
                L->run = LP_HALTED;
                world_event(w, "ALERT", "Lane %c processor halted", 'A' + i);
                continue;
            }
            lane_sensors(w, i);
            buses_lane_pre(w, i);
            L->host.now_tick = (uint32_t)w->steps;
            /* in real time, the tick is released now: its work must end within the deadline */
            L->host.release_us = w->realtime ? azos_port_host_wall_us() : 0u;
            azos_tick(&L->os);
            if (L->host.wdg_kicks != L->kicks_seen) {
                L->kicks_seen = L->host.wdg_kicks;
                L->last_kick_ms = w->ms;
            }
            if (L->host.reset_requested) {
                lane_reboot(w, i, "AZOS health monitor module reset");
            } else if (w->ms - L->last_kick_ms > WORLD_WDG_TIMEOUT_MS) {
                lane_reboot(w, i, "watchdog timeout");
            }
        } else if (L->run == LP_HALTED && L->lane_fault != LF_HALT && L->powered) {
            lane_reboot(w, i, "processor restarted");
        }
    }

    buses_step(w);
    mon_host_step(w);
    ecu_host_step(w);
    relays_and_servos(w);
    bcu_host_step(w);
    collect(w);
    engine_commands(w);
    annunciators(w);

    w->hin.hyd_fail[0] = w->hyd_fail[0];
    w->hin.hyd_fail[1] = w->hyd_fail[1];
    for (i = 0; i < HELI_ENGINES; i++) {
        w->hin.flameout[i] = w->eng_flameout[i] || (w->eng_blowout[i] > 0);
        if (w->eng_blowout[i] > 0) {
            w->eng_blowout[i]--;
        }
        w->hin.hotstart[i] = w->eng_hotstart[i];
        w->hin.hungstart[i] = w->eng_hungstart[i];
    }
    memcpy(w->hin.act_fault, w->act_fault, sizeof(w->hin.act_fault));
    env_step(w);
    act_sys_step(&w->acts, &w->heli, &w->hin, (double)WORLD_STEP_US * PHYS_S_PER_US);
    drivetrain_step(&w->dt, &w->heli, &w->hin, (double)WORLD_STEP_US * PHYS_S_PER_US);
    drivetrain_apply(&w->dt, &w->hin);
    if (w->terrain.loaded) {
        bool out = !terrain_inside(&w->terrain, w->heli.pos[AX_X], w->heli.pos[AX_Y]);
        if (out != w->off_grid) {
            w->off_grid = out;
            world_event(w, out ? "WARN" : "INFO", "%s",
                        out ? "Aircraft left the terrain grids: ground height held at the nearest grid edge "
                              "(python tools/build_terrain.py --route DEP DEST makes grids along a route)"
                            : "Aircraft back over a terrain grid");
        }
    }

    if (w->hold) {
        uint8_t n_on = 0, n_eng = 0;
        for (i = 0; i < HAL_LANES; i++) {
            if (w->lane[i].powered) {
                n_on++;
                n_eng += w->lane[i].relay ? 1u : 0u;
            }
        }
        if ((n_eng > 0u && n_eng == n_on) || w->ms >= w->hold_until_ms) {
            w->hold = false;
            world_event(w, "INFO", "Aircraft released to the flight control system");
        }
        heli_update_outputs(&w->heli, &w->hin);
    } else {
        heli_step(&w->heli, &w->hin, (double)WORLD_STEP_US * PHYS_S_PER_US);
    }
    sim_obstacles_step(w); /* collisions with the obstacles, closest obstacle, scenario checks */
    sim_camera_step(w);    /* the forward cameras: expose, draw a piece of the frame in work, deliver */
    sim_lidar_step(w);     /* the obstacle lidar: powered with the vision computer, scan, deliver */
    sim_vision_step(w);    /* the vision computer: its navigation inputs, one AZOS tick, its links */

    if (w->ms - w->lane[0].nvm_saved_ms > WORLD_NVM_SAVE_MS) {
        world_save_nvm(w);
        w->lane[0].nvm_saved_ms = w->ms;
    }
    nan_watch(w);
}
