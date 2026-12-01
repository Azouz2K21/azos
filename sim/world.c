/**
 * @file world.c
 * @brief Simulation backplane. See world.h.
 */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "fcs_internal.h"
#include "buses.h"
#include "world.h"

#define PI 3.14159265358979323846
#define D2R (PI / 180.0)
#define WDG_TIMEOUT_MS 250u
#define REBOOT_DELAY_MS 200u
#define SKID_HEIGHT 1.534
#define ROM_CRC 0x5EEDC0DEu

static const char *const k_sensor_names[SF_COUNT] = { "imu", "ahrs", "air", "radalt", "gnss", "incept", "lvdt", "nr" };
static const char *const k_mode_names[FM_COUNT] = { "none", "freeze", "bias", "noise", "hardover", "invalid", "drift" };
/** Default fault magnitudes in ground-station units. */
static const double k_default_value[SF_COUNT] = { 20.0, 10.0, 20.0, 20.0, 50.0, 0.3, 0.3, 10.0 };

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
    return w->terrain.loaded ? terrain_height(&w->terrain, n, e) : 0.0;
}

double world_agl(const world_t *w)
{
    return heli_height(&w->heli) - world_ground(w, w->heli.pos[0], w->heli.pos[1]) - SKID_HEIGHT;
}

static double rnd01(uint32_t *s)
{
    uint32_t x = *s;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *s = x;
    return (double)(x >> 8) / 16777216.0;
}

static double gauss(uint32_t *s)
{
    double u1 = rnd01(s) + 1e-12;
    double u2 = rnd01(s);
    return sqrt(-2.0 * log(u1)) * cos(2.0 * PI * u2);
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
    return (double)w->us * 1.0e-6;
}

void world_env_defaults(world_t *w)
{
    world_env_t *e = &w->env;
    memset(e, 0, sizeof(*e));
    e->elev = w->geo_elev; /* the field is at the origin */
    e->gust_period = 8.0;
    e->oat = 15.0;
    e->vis = 20000.0;
    e->cloud_base = 1500.0;
    e->cloud_cover = 0.25;
    e->hour = 12.0;
    e->mb_radius = 400.0;
    e->mb_speed = 6.0;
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
static void atmosphere(const world_env_t *e, double h, double *sigma, double *delta, double *theta)
{
    double alt = e->elev + ((h > 0.0) ? h : 0.0);
    double t = e->oat + 273.15 - 0.0065 * ((h > 0.0) ? h : 0.0);
    double d = pow(clampd(1.0 - 2.25577e-5 * alt, 0.2, 1.2), 5.25588);
    *delta = d;
    *theta = t / 288.15;
    *sigma = d / *theta;
}

/** Wind of a microburst at a point: a downdraft core and a ring of outflow near the ground. */
static void microburst(const world_env_t *e, const double pos[3], double h, double out[3])
{
    double dn = pos[0] - e->mb_n, de = pos[1] - e->mb_e;
    double r = sqrt(dn * dn + de * de);
    double x = r / ((e->mb_radius > 50.0) ? e->mb_radius : 50.0);
    double down = e->mb_speed * exp(-x * x) * clampd(h / 150.0, 0.0, 1.0);
    double ur = 1.5 * e->mb_speed * x * exp(0.5 * (1.0 - x * x)) * exp(-h / 400.0) *
                clampd(0.4 + h / 50.0, 0.4, 1.0);
    double rr = (r > 1.0) ? r : 1.0;
    out[0] += ur * dn / rr;
    out[1] += ur * de / rr;
    out[2] += down;
}

/** Atmosphere, wind profile, gusts and microburst at the aircraft, into the model inputs. */
static void env_step(world_t *w)
{
    world_env_t *e = &w->env;
    heli_in_t *in = &w->hin;
    double h = heli_height(&w->heli);
    double agl = h; /* height above the ground below (wind near the ground) */
    double dt = (double)WORLD_STEP_US * 1.0e-6;
    double now = world_time(w);
    double prof = 1.0;
    in->terrain = w->terrain.loaded ? &w->terrain : NULL;
    if (in->terrain != NULL) {
        agl -= terrain_height(&w->terrain, w->heli.pos[0], w->heli.pos[1]);
    }
    atmosphere(e, h, &e->sigma, &e->delta, &e->theta);
    in->sigma = e->sigma;
    in->delta = e->delta;
    in->theta = e->theta;
    if (e->shear > 0.0) {
        /* power law from 10 m up to the top of the surface layer, constant above */
        double hp = clampd(agl, 1.0, 300.0);
        prof = pow(hp / 10.0, clampd(e->shear, 0.0, 0.5));
        prof = clampd(prof, 0.0, 2.5);
    }
    in->wind_from_deg = w->wind_from;
    in->wind_speed = w->wind_speed * prof;
    in->turbulence = w->turb;
    in->wind_extra[0] = in->wind_extra[1] = in->wind_extra[2] = 0.0;
    if (e->gust_amp > 0.0) {
        if (e->gust_t < 0.0) {
            if (now >= e->gust_next) {
                e->gust_t = 0.0;
                e->gust_len = 1.5 + 2.5 * rnd01(&w->rng);
                e->gust_peak = e->gust_amp * (0.5 + 0.5 * rnd01(&w->rng));
                e->gust_to = (w->wind_from + 180.0 + 60.0 * (rnd01(&w->rng) - 0.5)) * D2R;
                e->gust_vert = 0.4 * e->gust_peak * (rnd01(&w->rng) - 0.5);
            }
        } else {
            e->gust_t += dt;
            if (e->gust_t >= e->gust_len) {
                double gap = -log(1.0 - rnd01(&w->rng)) * ((e->gust_period > 0.5) ? e->gust_period : 0.5);
                e->gust_t = -1.0;
                e->gust_next = now + ((gap > 0.5) ? gap : 0.5);
            }
        }
        if (e->gust_t >= 0.0) {
            double g = 0.5 * (1.0 - cos(2.0 * PI * e->gust_t / e->gust_len));
            in->wind_extra[0] += g * e->gust_peak * cos(e->gust_to);
            in->wind_extra[1] += g * e->gust_peak * sin(e->gust_to);
            in->wind_extra[2] += g * e->gust_vert;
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
    e->t = (double)(w->ms - w->epoch_ms) / 1000.0;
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
    char path[260];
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
            char path[260];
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
    uint64_t major = AZOS_MAJOR_US / 1000u;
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
    L->io.rom_crc = ROM_CRC;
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
    L->boot_at_ms = aligned(w, REBOOT_DELAY_MS);
    L->relay = false;
}

void world_lane_power(world_t *w, uint8_t i, bool on)
{
    sim_lane_t *L = &w->lane[i];
    if (i >= HAL_LANES || L->powered == on) {
        return;
    }
    L->powered = on;
    if (on) {
        L->run = LP_WAIT_BOOT;
        L->boot_at_ms = aligned(w, 1u);
        world_event(w, "INFO", "Lane %c power on", 'A' + i);
    } else {
        L->run = LP_OFF;
        L->relay = false;
        world_event(w, "WARN", "Lane %c power off", 'A' + i);
    }
}

void world_button(world_t *w, uint32_t b)
{
    uint8_t i;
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

void world_init(world_t *w, const char *nvm_dir)
{
    uint8_t i, k;
    memset(w, 0, sizeof(*w));
    snprintf(w->nvm_dir, sizeof(w->nvm_dir), "%s", (nvm_dir != NULL) ? nvm_dir : "");
    w->geo_lat = GEO_DEFAULT_LAT;
    w->geo_lon = GEO_DEFAULT_LON;
    snprintf(w->geo_name, sizeof(w->geo_name), "%s", GEO_DEFAULT_NAME);
    snprintf(w->terrain_dir, sizeof(w->terrain_dir), "%s", TERRAIN_DEFAULT_DIR);
    terrain_init(&w->terrain);
    w->rng = 0x1234567u;
    buses_init(&w->bus, w);
    for (i = 0; i < HAL_LANES; i++) {
        w->lane[i].powered = true;
        for (k = 0; k < 8; k++) {
            w->lane[i].bias_seed[k] = gauss(&w->rng);
        }
        nvm_load(w, i);
    }
    w->ck.sel_alt = 30.0;
    w->ck.sel_spd = 20.0;
    w->ck.wp_n = 500.0;
    w->ck.wp_e = 0.0;
    act_sys_init(&w->acts, w->rng);
    drivetrain_init(&w->dt);
    world_env_defaults(w);
    world_reset(w, HELI_RESET_GROUND);
}

void world_reset(world_t *w, heli_reset_t mode)
{
    heli_start_t s;
    memset(&s, 0, sizeof(s));
    if (mode == HELI_RESET_HOVER) {
        s.height = 30.0;
    } else if (mode == HELI_RESET_CRUISE) {
        s.height = 300.0;
        s.speed = 40.0;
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
    w->heli.pos[2] = -(air ? s->height : 0.0);
    w->heli.pos[0] = s->n;
    w->heli.pos[1] = s->e;
    if (w->terrain.loaded) {
        w->heli.pos[2] -= terrain_height(&w->terrain, s->n, s->e);
    }
    env_step(w); /* atmosphere and mean wind at the start point (no gust yet) */
    w->hin.wind_extra[0] = w->hin.wind_extra[1] = w->hin.wind_extra[2] = 0.0;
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
        w->ck.coll = air ? 0.5 : 0.0;
        w->ck.eng_sw[0] = w->ck.eng_sw[1] = HAL_ENG_SW_FLY;
        w->ck.sel_alt = w->env.elev + heli_height(&w->heli);
        w->ck.sel_hdg_deg = fmod(fmod(s->hdg_deg, 360.0) + 360.0, 360.0);
        w->ck.sel_spd = (s->speed > 10.0) ? s->speed : 20.0;
        w->hold = true;
        w->hold_until_ms = w->ms + 8000u;
    }
    for (i = 0; i < HELI_ENGINES; i++) {
        w->hin.wf[i] = heli_trim_wf(w->heli.eng[i].n1, &w->hin);
        w->hin.fuel_valve[i] = w->heli.eng[i].lit;
    }
    for (i = 0; i < HELI_ACTS; i++) {
        w->hin.act_cmd[i] = w->heli.act[i];
    }
    w->hin.act_external = true;
    act_sys_reset(&w->acts, w->heli.act);
    w->epoch_ms = w->ms;
    w->gnss_hold_t = -1.0;
    w->crash_reported = false;
    w->resets++;
    buses_restart(&w->bus);
    for (i = 0; i < HAL_LANES; i++) {
        sim_lane_t *L = &w->lane[i];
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
    } else if (s->speed < 1.0 && fabs(s->vs) < 0.1 && fabs(s->hdg_deg) < 0.5 && fabs(s->n) < 0.5 && fabs(s->e) < 0.5) {
        world_event(w, "INFO", "Simulator reset: hover at %.0f m", s->height);
    } else {
        world_event(w, "INFO",
                    "Simulator reset: %.0f m, heading %03.0f, %.0f m/s, %+.1f m/s vertical at N %.0f E %.0f%s",
                    s->height, fmod(fmod(s->hdg_deg, 360.0) + 360.0, 360.0), s->speed, s->vs, s->n, s->e,
                    ok ? "" : " (not trimmed)");
    }
    return ok;
}

/* ---- Sensors -------------------------------------------------------------------------------- */

/** Fault magnitude in SI units for a group. */
static double fault_value(const sensor_fault_t *f, uint8_t g)
{
    double v = (f->value != 0.0) ? f->value : k_default_value[g];
    if (g == SF_IMU || g == SF_AHRS) {
        v *= D2R;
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
    case SF_AIR: io->air.ias += df; io->air.baro_alt += df; io->air.baro_rate += 0.1f * df; break;
    case SF_RADALT: io->radalt.height += df; break;
    case SF_GNSS:
        io->gnss.pos_n += df; io->gnss.pos_e += df; io->gnss.alt += df;
        io->gnss.vel_n += 0.1f * df; io->gnss.vel_e += 0.1f * df; io->gnss.vel_d += 0.05f * df;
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
    case SF_IMU: io->imu.p = io->imu.q = io->imu.r = 2.0f; break;
    case SF_AHRS: io->ahrs.phi = 1.0f; io->ahrs.theta = 1.0f; break;
    case SF_AIR: io->air.ias = 120.0f; io->air.baro_alt += 2000.0f; io->air.baro_rate = 30.0f; break;
    case SF_RADALT: io->radalt.height = 0.0f; break;
    case SF_GNSS: io->gnss.pos_n += 5000.0f; io->gnss.alt += 3000.0f; io->gnss.vel_n = 90.0f; break;
    case SF_INCEPT: io->inc.lon = 1.0f; io->inc.lat = 1.0f; break;
    case SF_LVDT:
        for (a = 0; a < HAL_ACTS; a++) {
            io->act_fb.pos[a] = 1.0f;
        }
        break;
    case SF_NR: default: io->rotor.nr = 130.0f; break;
    }
}

/** Fill a lane's input registers from the aircraft truth, with noise and injected faults. */
static void lane_sensors(world_t *w, uint8_t i)
{
    sim_lane_t *L = &w->lane[i];
    hal_sitl_io_t *io = &L->io;
    const heli_t *h = &w->heli;
    const double *bs = L->bias_seed;
    uint32_t *rng = &w->rng;
    double t = (double)(w->ms - w->epoch_ms) / 1000.0;
    double alt = heli_height(h);
    double cf = cos(h->phi), ct = cos(h->theta);
    double uair;
    uint8_t g, a;
    uint32_t buttons = io->cockpit.buttons;

    {
        double sp = sin(h->psi), cp = cos(h->psi), st = sin(h->theta);
        double wx = ct * cp * h->wind[0] + ct * sp * h->wind[1] - st * h->wind[2];
        uair = h->vel[0] - wx;
    }

    io->imu.p = (float)(h->p + 0.001 * bs[0] + 0.001 * gauss(rng));
    io->imu.q = (float)(h->q + 0.001 * bs[1] + 0.001 * gauss(rng));
    io->imu.r = (float)(h->r + 0.001 * bs[2] + 0.001 * gauss(rng));
    io->imu.ax = (float)(h->acc[0] + 0.03 * gauss(rng));
    io->imu.ay = (float)(h->acc[1] + 0.03 * gauss(rng));
    io->imu.az = (float)(h->acc[2] + 0.03 * gauss(rng));
    io->imu_ok = true;
    io->ahrs.phi = (float)(h->phi + 0.002 * bs[3] + 0.001 * gauss(rng));
    io->ahrs.theta = (float)(h->theta + 0.002 * bs[4] + 0.001 * gauss(rng));
    io->ahrs.psi = (float)fmod(h->psi + 0.002 * bs[5] + 2.0 * PI, 2.0 * PI);
    io->ahrs_ok = true;
    uair *= sqrt(w->env.sigma); /* indicated (equivalent) airspeed */
    io->air.ias = (float)((uair > 0.0 ? uair : 0.0) + ((uair < 15.0) ? 1.0 * gauss(rng) : 0.1 * gauss(rng)));
    if (io->air.ias < 0.0f) {
        io->air.ias = 0.0f;
    }
    io->air.baro_alt = (float)(w->env.elev + alt + 0.5 * bs[6] + 0.1 * gauss(rng));
    io->air.baro_rate = (float)(-h->vel_ned[2] + 0.1 * gauss(rng));
    io->air_ok = true;
    {
        double hr = (alt - world_ground(w, h->pos[0], h->pos[1]) - SKID_HEIGHT) / ((cf * ct > 0.3) ? cf * ct : 0.3);
        io->radalt.height = (float)((hr > 0.0 ? hr : 0.0) + 0.02 * gauss(rng));
        io->radalt_ok = (hr < 750.0) && (fabs(h->phi) < 0.7) && (fabs(h->theta) < 0.7);
    }
    if (t - w->gnss_hold_t >= 0.1 || w->gnss_hold_t < 0.0) {
        w->gnss_hold_t = t;
        w->gnss_truth.pos_n = (float)h->pos[0];
        w->gnss_truth.pos_e = (float)h->pos[1];
        w->gnss_truth.alt = (float)(w->env.elev + alt);
        w->gnss_truth.vel_n = (float)h->vel_ned[0];
        w->gnss_truth.vel_e = (float)h->vel_ned[1];
        w->gnss_truth.vel_d = (float)h->vel_ned[2];
    }
    io->gnss = w->gnss_truth;
    io->gnss.pos_n += (float)(0.2 * bs[7]);
    io->gnss.pos_e += (float)(0.2 * bs[0]);
    io->gnss.alt += (float)(0.2 * bs[1]);
    io->gnss_ok = true;
    io->inc.lon = (float)clampd(w->ck.lon + 0.001 * gauss(rng), -1.0, 1.0);
    io->inc.lat = (float)clampd(w->ck.lat + 0.001 * gauss(rng), -1.0, 1.0);
    io->inc.coll = (float)clampd(w->ck.coll + 0.001 * gauss(rng), 0.0, 1.0);
    io->inc.ped = (float)clampd(w->ck.ped + 0.001 * gauss(rng), -1.0, 1.0);
    io->inc_ok = true;
    io->rotor.nr = (float)(heli_nr(h) + 0.03 * gauss(rng));
    io->rotor_ok = true;
    for (g = 0; g < HAL_ENGINES; g++) {
        io->eng[g].n1 = (float)(h->eng[g].n1 + 0.05 * gauss(rng));
        io->eng[g].tot = (float)(h->eng[g].tot + 1.0 * gauss(rng));
        io->eng[g].torque = (float)(h->eng[g].torque + 0.2 * gauss(rng));
        io->eng[g].oil_press = (float)w->dt.oil_press[g];
        io->eng_ok[g] = true;
        io->eng_mon_ok[g] = true;
    }
    drivetrain_sensors(&w->dt, i, h, io->eng_mon, &io->drivetrain, &io->fuel);
    io->drivetrain_ok = true;
    io->fuel_ok = true;
    for (a = 0; a < HAL_ACTS; a++) {
        io->act_fb.pos[a] = (float)(h->act[a] + 0.001 * gauss(rng));
        io->act_fb.wrap[a] = (float)L->drive[a];
    }
    io->act_fb.hyd[0] = (float)h->hyd[0];
    io->act_fb.hyd[1] = (float)h->hyd[1];
    io->act_fb.engaged = L->relay;
    for (a = 0; a < HAL_ACTS; a++) {
        hal_mce_status_t st;
        if (act_sys_status(&w->acts, i, a, &st)) {
            io->act_fb.mce[a] = st; /* else the last status received stays in the register */
        }
    }
    io->act_fb_ok = true;
    io->power.bus_volts = (float)(28.0 + 0.05 * gauss(rng));
    io->cockpit.wow = h->wow;
    io->cockpit.eng_switch[0] = w->ck.eng_sw[0];
    io->cockpit.eng_switch[1] = w->ck.eng_sw[1];
    io->cockpit.maint_switch = w->ck.maint_sw;
    io->cockpit.direct_law = w->ck.direct_sw;
    io->cockpit.buttons = buttons;
    io->cockpit.sel_hdg = (float)(fmod(w->ck.sel_hdg_deg + 360.0, 360.0) * D2R);
    io->cockpit.sel_alt = (float)w->ck.sel_alt;
    io->cockpit.sel_spd = (float)w->ck.sel_spd;
    io->cockpit.wp_n = (float)w->ck.wp_n;
    io->cockpit.wp_e = (float)w->ck.wp_e;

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

/** The vote-out ballot carried by a lane's latest command message, or 0. */
static uint8_t ballot(const sim_lane_t *L)
{
    const hal_sitl_mailbox_t *m = &L->io.ccdl_tx[CCDL_CH_COMMANDS];
    ccdl_cmd_msg_t c;
    if (!lane_running(L) || m->len != sizeof(c)) {
        return 0u;
    }
    memcpy(&c, m->data, sizeof(c));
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
        uint8_t o2 = (uint8_t)((i + 2u) % HAL_LANES);
        uint8_t bit = (uint8_t)(1u << i);
        bool wdg_ok = (w->ms - L->last_kick_ms) <= WDG_TIMEOUT_MS;
        bool was = L->relay;
        L->forced_open = ((ballot(&w->lane[o1]) & bit) != 0u) && ((ballot(&w->lane[o2]) & bit) != 0u);
        L->relay = lane_running(L) && L->io.act_cmd.engage && !L->forced_open && wdg_ok;
        if (L->run == LP_HALTED && wdg_ok) {
            L->relay = was; /* a halted lane keeps its last drive until the watchdog bites */
        }
        if (lane_running(L)) {
            hal_act_cmd_t c = L->io.act_cmd;
            if (L->lane_fault == LF_HARDOVER) {
                /* a wrong but well-formed command on the actuator bus */
                c.mce[0].pos = 1.0f;
                c.mce[0].check = mce_cmd_check(0u, i, &c.mce[0]);
            }
            for (a = 0; a < HELI_ACTS; a++) {
                L->drive[a] = c.mce[a].pos;
            }
            act_sys_command(&w->acts, i, &c, L->relay, L->powered);
        } else {
            act_sys_command(&w->acts, i, &w->acts.cmd[i], L->relay, L->powered);
        }
        if (L->relay) {
            for (a = 0; a < HELI_ACTS; a++) {
                sum[a] += L->drive[a];
            }
            n++;
        }
        if (L->relay != L->engaged_prev && (w->ms - w->epoch_ms) > 50u) {
            if (L->relay) {
                world_event(w, "INFO", "Lane %c engaged", 'A' + i);
            } else {
                world_event(w, "WARN", "Lane %c disengaged%s", 'A' + i,
                            L->forced_open ? " (2oo3 hardware disconnect)" : (!wdg_ok ? " (watchdog)" : ""));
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
}

/** Engine interface: median fuel demand and majority discretes of the running lanes. */
static void engine_commands(world_t *w)
{
    uint8_t e, i, n = 0;
    const hal_engine_cmd_t *c[HAL_LANES];
    uint8_t pumps = 0;
    for (i = 0; i < HAL_LANES; i++) {
        if (lane_running(&w->lane[i]) && w->lane[i].tlm_ok && buses_eiu_channel_ok(w, i)) {
            c[n++] = &w->lane[i].io.eng_cmd;
            pumps += w->lane[i].io.act_cmd.aux_pump ? 1u : 0u;
        }
    }
    if (n == 0u) {
        return;
    }
    for (e = 0; e < HELI_ENGINES; e++) {
        double v[3];
        uint8_t valve = 0, ign = 0, st = 0;
        for (i = 0; i < n; i++) {
            v[i] = c[i]->wf[e];
            valve += c[i]->fuel_valve[e] ? 1u : 0u;
            ign += c[i]->ignition[e] ? 1u : 0u;
            st += c[i]->starter[e] ? 1u : 0u;
        }
        if (n == 3u) {
            double lo = fmin(v[0], fmin(v[1], v[2]));
            double hi = fmax(v[0], fmax(v[1], v[2]));
            w->hin.wf[e] = v[0] + v[1] + v[2] - lo - hi;
        } else if (n == 2u) {
            w->hin.wf[e] = 0.5 * (v[0] + v[1]);
        } else {
            w->hin.wf[e] = v[0];
        }
        w->hin.fuel_valve[e] = (2u * valve) >= n;
        w->hin.ignition[e] = (2u * ign) >= n;
        w->hin.starter[e] = (2u * st) >= n;
    }
    w->hin.aux_pump = (2u * pumps) >= n && pumps > 0u;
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

void world_step(world_t *w)
{
    uint8_t i;
    if (w->heli.crashed) {
        if (!w->crash_reported) {
            w->crash_reported = true;
            world_event(w, "ALERT", "CRASH: %s", w->heli.crash_reason);
        }
        return;
    }
    w->steps++;
    w->us += WORLD_STEP_US;
    w->ms = w->us / 1000u;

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
            azos_tick(&L->os);
            if (L->host.wdg_kicks != L->kicks_seen) {
                L->kicks_seen = L->host.wdg_kicks;
                L->last_kick_ms = w->ms;
            }
            if (L->host.reset_requested) {
                lane_reboot(w, i, "AZOS health monitor module reset");
            } else if (w->ms - L->last_kick_ms > WDG_TIMEOUT_MS) {
                lane_reboot(w, i, "watchdog timeout");
            }
        } else if (L->run == LP_HALTED && L->lane_fault != LF_HALT && L->powered) {
            lane_reboot(w, i, "processor restarted");
        }
    }

    buses_step(w);
    relays_and_servos(w);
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
    act_sys_step(&w->acts, &w->heli, &w->hin, (double)WORLD_STEP_US * 1.0e-6);
    drivetrain_step(&w->dt, &w->heli, &w->hin, (double)WORLD_STEP_US * 1.0e-6);
    drivetrain_apply(&w->dt, &w->hin);
    if (w->terrain.loaded) {
        bool out = !terrain_inside(&w->terrain, w->heli.pos[0], w->heli.pos[1]);
        if (out != w->off_grid) {
            w->off_grid = out;
            world_event(w, out ? "WARN" : "INFO", "%s", out ? "Aircraft left the terrain grid: ground height held at the grid edge"
                                                            : "Aircraft back over the terrain grid");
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
        heli_step(&w->heli, &w->hin, (double)WORLD_STEP_US * 1.0e-6);
    }

    if (w->ms - w->lane[0].nvm_saved_ms > 2000u) {
        world_save_nvm(w);
        w->lane[0].nvm_saved_ms = w->ms;
    }
}
