/**
 * @file commands.c
 * @brief Simulator command language. See commands.h.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "actuator_params.h"
#include "buses.h"
#include "commands.h"
#include "commands_params.h"
#include "drivetrain_params.h"
#include "mission.h"

#define PI 3.14159265358979323846
#define N_OF(a) ((int)(sizeof(a) / sizeof((a)[0])))

const char *const sim_sw_names[3] = { "OFF", "IDLE", "FLY" };
const char *const sim_act_names[HELI_ACTS] = { "fwd", "left", "right", "tail" };
const char *const sim_lane_fault_names[4] = { "none", "halt", "hardover", "babble" };
const char *const sim_env_presets[] = { "calm", "breezy", "gusty", "storm", "hot_high", "fog", "night", "cold", NULL };

static const char *const k_buttons[] = { "ap_alt", "ap_hdg", "ap_spd", "ap_nav", "hover", "auto_to",
                                         "auto_land", "ap_off", "fcc_reset", "ibit", "mw_ack", "mc_ack",
                                         "fms" };

/** Failures picked by "fault random": the emergencies a crew trains for. */
static const char *const k_random_faults[] = {
    "fault eng 1 flameout", "fault eng 2 flameout", "fault eng 1 blowout", "fault hyd 1 fail",
    "fault hyd 2 fail",     "fault tr drive",       "fault lane B hardover", "fault ahrs A drift",
    "fault air C freeze",   "fault gnss B bias",    "fault act tail slow",  "fault radalt A invalid",
    "fault fuel 1 starve",  "fault fuel 2 pump",    "fault oil mgb loss",   "fault chip mgb on",
    "fault oil 2 leak",     "fault vib tr on",
};

static double clampd(double v, double lo, double hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static bool num(const char *s, double *v)
{
    char *end;
    if (s == NULL) return false;
    *v = strtod(s, &end);
    return end != s && *end == '\0' && isfinite(*v);
}

static int find(const char *const *t, int n, const char *s)
{
    int i;
    for (i = 0; s != NULL && i < n; i++) {
        if (strcmp(t[i], s) == 0) return i;
    }
    return -1;
}

static int lane_of(const char *s)
{
    if (s == NULL || s[0] == '\0' || s[1] != '\0') return -1;
    if (s[0] >= 'A' && s[0] <= 'C') return s[0] - 'A';
    if (s[0] >= 'a' && s[0] <= 'c') return s[0] - 'a';
    return -1;
}

double sim_density_altitude(double sigma)
{
    return 44330.8 * (1.0 - pow((sigma > 0.05) ? sigma : 0.05, 0.234969));
}

/* ---- Faults ----------------------------------------------------------------------------------- */

/**
 * Drive-train, oil and fuel failures (drivetrain.h):
 * `fault fuel 1|2 pump|xfer|filter|starve|none`, `fault fuel main leak [kg/h]|none`,
 * `fault oil 1|2 leak|hot|none`, `fault oil mgb loss|none`, `fault chip eng1|eng2|mgb|tgb on|none`,
 * `fault freewheel 1|2 slip|none`, `fault vib mr|tr on|none`.
 * Returns -1 when the command is not one of these, 0 when it is malformed, 1 when done.
 */
static int cmd_fault_drivetrain(world_t *w, char **tok, int n)
{
    dt_faults_t *f = &w->dt.f;
    const char *sys = tok[1], *unit = tok[2], *mode = tok[3];
    bool none = strcmp(mode, "none") == 0;
    int e = (unit[0] >= '1' && unit[0] <= '2' && unit[1] == '\0') ? unit[0] - '1' : -1;
    double v = DT_LEAK_DEFAULT_KGH;
    if (strcmp(sys, "fuel") == 0) {
        if (strcmp(unit, "main") == 0) {
            if (!none && (strcmp(mode, "leak") != 0 || n > 5 || (n == 5 && !num(tok[4], &v)))) return 0;
            if (none && n != 4) return 0;
            f->leak_kgh = none ? 0.0 : clampd(v, 0.0, DT_LEAK_MAX_KGH);
        } else {
            if (e < 0 || n != 4) return 0;
            if (none) {
                f->boost_fail[e] = f->xfer_fail[e] = f->filter_clog[e] = f->starve[e] = false;
                w->dt.clog[e] = 0.0;
            } else if (strcmp(mode, "pump") == 0) f->boost_fail[e] = true;
            else if (strcmp(mode, "xfer") == 0) f->xfer_fail[e] = true;
            else if (strcmp(mode, "filter") == 0) f->filter_clog[e] = true;
            else if (strcmp(mode, "starve") == 0) f->starve[e] = true;
            else return 0;
        }
    } else if (strcmp(sys, "oil") == 0) {
        if (n != 4) return 0;
        if (strcmp(unit, "mgb") == 0) {
            if (!none && strcmp(mode, "loss") != 0) return 0;
            f->mgb_oil_loss = !none;
            if (none) {
                w->dt.mgb_pump_failed = false;
                w->dt.mgb_failed = false;
            }
        } else {
            if (e < 0) return 0;
            if (none) {
                f->oil_leak[e] = f->oil_hot[e] = false;
                w->dt.oil_qty[e] = DT_OIL_QTY_FULL_L;
                w->dt.dry_t[e] = 0.0;
                w->dt.seized[e] = false;
            } else if (strcmp(mode, "leak") == 0) f->oil_leak[e] = true;
            else if (strcmp(mode, "hot") == 0) f->oil_hot[e] = true;
            else return 0;
        }
    } else if (strcmp(sys, "chip") == 0) {
        bool on = strcmp(mode, "on") == 0;
        if (n != 4 || (!on && !none)) return 0;
        if (strcmp(unit, "eng1") == 0 || strcmp(unit, "eng2") == 0) {
            int k = unit[3] - '1';
            f->chip_eng[k] = on;
            if (none) {
                w->dt.eng_distress[k] = 0.0;
                w->dt.bearing_failed[k] = false;
            }
        } else if (strcmp(unit, "mgb") == 0) {
            f->chip_mgb = on;
            if (none) w->dt.mgb_distress = 0.0;
        } else if (strcmp(unit, "tgb") == 0) {
            f->chip_tgb = on;
            if (none) {
                w->dt.tgb_distress = 0.0;
                w->dt.tgb_failed = false;
            }
        } else {
            return 0;
        }
    } else if (strcmp(sys, "freewheel") == 0) {
        if (e < 0 || n != 4 || (!none && strcmp(mode, "slip") != 0)) return 0;
        f->freewheel[e] = !none;
    } else if (strcmp(sys, "vib") == 0) {
        bool on = strcmp(mode, "on") == 0;
        if (n != 4 || (!on && !none)) return 0;
        if (strcmp(unit, "mr") == 0) {
            f->vib_mr = on;
        } else if (strcmp(unit, "tr") == 0) {
            f->vib_tr = on;
            if (none) {
                w->dt.tr_shaft_t = 0.0;
                w->dt.tr_shaft_failed = false;
            }
        } else {
            return 0;
        }
    } else {
        return -1;
    }
    world_event(w, none ? "INFO" : "WARN", "Injected: %s %s %s%s%s", sys, unit, mode, (n == 5) ? " " : "",
                (n == 5) ? tok[4] : "");
    return 1;
}

static bool cmd_fault(world_t *w, char **tok, int n)
{
    double v = 0.0;
    int i, k;
    if (n == 2 && strcmp(tok[1], "clear") == 0) {
        for (i = 0; i < (int)HAL_LANES; i++) {
            memset(w->lane[i].sf, 0, sizeof(w->lane[i].sf));
            w->lane[i].lane_fault = LF_NONE;
        }
        memset(w->eng_flameout, 0, sizeof(w->eng_flameout));
        memset(w->eng_hotstart, 0, sizeof(w->eng_hotstart));
        memset(w->eng_hungstart, 0, sizeof(w->eng_hungstart));
        memset(w->hyd_fail, 0, sizeof(w->hyd_fail));
        memset(w->act_fault, 0, sizeof(w->act_fault));
        act_faults_clear(&w->acts);
        w->tr_drive_fail = false;
        buses_fault_clear(&w->bus);
        drivetrain_clear_faults(&w->dt);
        sensors_fault_clear(w);
        world_event(w, "INFO", "All injected faults removed");
        return true;
    }
    if (n == 2 && strcmp(tok[1], "random") == 0) {
        int pick = (int)(world_random(w) * (double)N_OF(k_random_faults));
        if (pick >= N_OF(k_random_faults)) pick = N_OF(k_random_faults) - 1;
        world_event(w, "WARN", "Random failure");
        return sim_command(w, k_random_faults[pick]);
    }
    if (n == 3 && strcmp(tok[1], "tr") == 0) {
        if (strcmp(tok[2], "drive") == 0) w->tr_drive_fail = true;
        else if (strcmp(tok[2], "none") == 0) w->tr_drive_fail = false;
        else return false;
        world_event(w, w->tr_drive_fail ? "WARN" : "INFO", "Injected: tail rotor %s",
                    w->tr_drive_fail ? "drive failure" : "drive restored");
        return true;
    }
    {
        bool ok = false;
        if (n >= 2 && sensors_fault(w, tok, n, &ok)) return ok; /* raw-sensor faults (sim/sensors.c) */
    }
    if (n < 4) return false;
    {
        int r = cmd_fault_drivetrain(w, tok, n);
        if (r >= 0) return r > 0;
    }
    if (strcmp(tok[1], "os") == 0) {
        /* AZOS faults for the CBIT and fault-log views: an unexpected trap, or one processor
           known-answer check forced to fail (both end in a module reset and a reboot); and the
           processor's time: "overrun <us>" keeps the processor busy in the next IMU read of the
           lane (a budget overrun), "stall <us>" blocks it there without using the processor
           (a missed frame deadline when the backplane runs in real time). */
        int l = lane_of(tok[2]);
        sim_lane_t *L = (l >= 0) ? &w->lane[l] : NULL;
        if (L == NULL || n > 5) return false;
        if (strcmp(tok[3], "trap") == 0 && n == 4) {
            azos_port_host_trap(&L->host);
        } else if (strcmp(tok[3], "cpu") == 0) {
            if (azos_cbit_cpu_inject(&L->os, (azos_u8)((n == 5) ? atoi(tok[4]) : 1)) != AZOS_OK) return false;
        } else if (strcmp(tok[CMD_FAULT_OS_WHAT], "overrun") == 0 ||
                   strcmp(tok[CMD_FAULT_OS_WHAT], "stall") == 0) {
            int us = (n == CMD_FAULT_OS_TOKENS) ? atoi(tok[CMD_FAULT_OS_VALUE]) : 0;
            if (us <= 0 || us > CMD_FAULT_OS_MAX_US) return false;
            if (strcmp(tok[CMD_FAULT_OS_WHAT], "overrun") == 0) {
                L->io.inject_cpu_us = (uint32_t)us;
            } else {
                L->io.inject_wait_us = (uint32_t)us;
            }
        } else {
            return false;
        }
        world_event(w, "WARN", "Injected: lane %c AZOS %s", 'A' + l, tok[3]);
        return true;
    }
    if (strcmp(tok[1], "lane") == 0) {
        int l = lane_of(tok[2]);
        int m = find(sim_lane_fault_names, 4, tok[3]);
        if (l < 0 || m < 0 || n != 4) return false;
        w->lane[l].lane_fault = (uint8_t)m;
        world_event(w, m ? "WARN" : "INFO", "Injected: lane %c processor %s", 'A' + l, tok[3]);
        return true;
    }
    if (strcmp(tok[1], "eng") == 0 || strcmp(tok[1], "hyd") == 0) {
        int e = atoi(tok[2]) - 1;
        if (e < 0 || e > 1 || n != 4 || tok[2][1] != '\0') return false;
        if (strcmp(tok[1], "eng") == 0) {
            if (strcmp(tok[3], "none") == 0) {
                w->eng_flameout[e] = false;
                w->eng_hotstart[e] = false;
                w->eng_hungstart[e] = false;
            } else if (strcmp(tok[3], "flameout") == 0) {
                w->eng_flameout[e] = true;
            } else if (strcmp(tok[3], "blowout") == 0) {
                w->eng_blowout[e] = (int)(WORLD_STEPS_PER_S / 5u);
            } else if (strcmp(tok[3], "hotstart") == 0) {
                w->eng_hotstart[e] = true;
            } else if (strcmp(tok[3], "hungstart") == 0) {
                w->eng_hungstart[e] = true;
            } else {
                return false;
            }
        } else {
            if (strcmp(tok[3], "none") == 0) w->hyd_fail[e] = false;
            else if (strcmp(tok[3], "fail") == 0) w->hyd_fail[e] = true;
            else return false;
        }
        world_event(w, strcmp(tok[3], "none") ? "WARN" : "INFO", "Injected: %s %d %s", tok[1], e + 1, tok[3]);
        return true;
    }
    if (strcmp(tok[1], "act") == 0) {
        int a = find(sim_act_names, HELI_ACTS, tok[2]);
        act_unit_t *u;
        if (a < 0 || n != 4) return false;
        u = &w->acts.u[a];
        if (strcmp(tok[3], "none") == 0) {
            w->act_fault[a] = 0;
            u->f_spool_jam = false;
            u->spool_jammed = false;
            u->xsec = 0.0;
            u->f_bypass[0] = u->f_bypass[1] = false;
        } else if (strcmp(tok[3], "jam") == 0) {
            w->act_fault[a] = 1;
        } else if (strcmp(tok[3], "slow") == 0) {
            w->act_fault[a] = 2;
        } else if (u->kind == ACT_KIND_EHSA && strcmp(tok[3], "spool") == 0) {
            u->f_spool_jam = true;
        } else if (u->kind == ACT_KIND_EHSA && strcmp(tok[3], "bypass1") == 0) {
            u->f_bypass[0] = true;
        } else if (u->kind == ACT_KIND_EHSA && strcmp(tok[3], "bypass2") == 0) {
            u->f_bypass[1] = true;
        } else {
            return false;
        }
        world_event(w, strcmp(tok[3], "none") ? "WARN" : "INFO", "Injected: actuator %s %s", tok[2], tok[3]);
        return true;
    }
    if (strcmp(tok[1], "mce") == 0) {
        /* fault mce <act> <lane> <failure|none> [value] */
        int a = find(sim_act_names, HELI_ACTS, tok[2]);
        int l = (n >= 4) ? lane_of(tok[3]) : -1;
        int f = (n >= 5) ? find(act_mce_fault_names, MCE_F_COUNT, tok[4]) : -1;
        act_unit_t *u;
        mce_fault_t *cf;
        if (a < 0 || l < 0 || n < 5 || n > 6) return false;
        if (n == 6 && !num(tok[5], &v)) return false;
        u = &w->acts.u[a];
        cf = &u->cf[l];
        if (strcmp(tok[4], "none") == 0) {
            bool was_halted = cf->on[MCE_F_HALT];
            memset(cf, 0, sizeof(*cf));
            if (was_halted && u->ch[l].powered) {
                mce_power_up(&u->ch[l]); /* the processor restarts */
            }
        } else if (f < 0 || (n == 6 && f != MCE_F_ISENSE && f != MCE_F_OVERTEMP)) {
            return false;
        } else {
            cf->on[f] = true;
            if (f == MCE_F_ISENSE) {
                cf->isense_bias = (n == 6) ? v : (u->kind == ACT_KIND_EMA ? ACT_FLT_EMA_ISENSE_BIAS : ACT_FLT_DDV_ISENSE_BIAS);
            } else if (f == MCE_F_OVERTEMP) {
                cf->overtemp_rate = (n == 6) ? v : ACT_FLT_OVERTEMP_RATE;
            }
        }
        world_event(w, strcmp(tok[4], "none") ? "WARN" : "INFO", "Injected: MCE %s channel %c %s%s%s", tok[2],
                    'A' + l, tok[4], n == 6 ? " " : "", n == 6 ? tok[5] : "");
        return true;
    }
    for (k = 0; k < SF_COUNT; k++) {
        if (strcmp(tok[1], world_sensor_name((uint8_t)k)) == 0) break;
    }
    {
        int l = lane_of(tok[2]);
        int m;
        sensor_fault_t *f;
        for (m = 0; m < FM_COUNT; m++) {
            if (strcmp(tok[3], world_mode_name((uint8_t)m)) == 0) break;
        }
        if (k == SF_COUNT || l < 0 || m == FM_COUNT || n > 5) return false;
        if (n == 5 && !num(tok[4], &v)) return false;
        f = &w->lane[l].sf[k];
        f->mode = (uint8_t)m;
        f->value = v;
        f->t0 = (double)(w->ms - w->epoch_ms) / 1000.0;
        f->frozen = false;
        world_event(w, m ? "WARN" : "INFO", "Injected: %s lane %c %s%s%s", tok[1], 'A' + l, tok[3],
                    n == 5 ? " " : "", n == 5 ? tok[4] : "");
    }
    return true;
}

/* ---- Weather ---------------------------------------------------------------------------------- */

static void env_reset(world_t *w)
{
    world_env_defaults(w);
    w->wind_from = 0.0;
    w->wind_speed = 0.0;
    w->turb = 0.0;
}

static bool env_preset(world_t *w, const char *name)
{
    world_env_t *e = &w->env;
    if (find(sim_env_presets, N_OF(sim_env_presets) - 1, name) < 0) return false;
    env_reset(w);
    if (strcmp(name, "breezy") == 0) {
        w->wind_from = 270.0; w->wind_speed = 8.0; w->turb = 0.15; e->shear = 0.14;
    } else if (strcmp(name, "gusty") == 0) {
        w->wind_from = 250.0; w->wind_speed = 12.0; w->turb = 0.35; e->shear = 0.14;
        e->gust_amp = 8.0; e->gust_period = 6.0; e->cloud_cover = 0.6; e->cloud_base = 900.0;
    } else if (strcmp(name, "storm") == 0) {
        w->wind_from = 230.0; w->wind_speed = 16.0; w->turb = 0.6; e->shear = 0.16;
        e->gust_amp = 10.0; e->gust_period = 5.0; e->vis = 3000.0; e->cloud_base = 400.0;
        e->cloud_cover = 0.95; e->rain = 0.8; e->hour = 17.0;
    } else if (strcmp(name, "hot_high") == 0) {
        e->oat = 30.0; e->elev = 2000.0; w->wind_from = 200.0; w->wind_speed = 3.0;
    } else if (strcmp(name, "fog") == 0) {
        e->vis = 400.0; e->cloud_base = 120.0; e->cloud_cover = 1.0; e->oat = 8.0;
        w->wind_from = 90.0; w->wind_speed = 2.0; e->hour = 8.0;
    } else if (strcmp(name, "night") == 0) {
        e->hour = 22.5; e->oat = 10.0; e->cloud_cover = 0.1;
    } else if (strcmp(name, "cold") == 0) {
        e->oat = -25.0; w->wind_from = 340.0; w->wind_speed = 6.0; e->cloud_cover = 0.3;
    }
    world_event(w, "INFO", "Weather: %s", name);
    return true;
}

static bool cmd_env(world_t *w, char **tok, int n)
{
    world_env_t *e = &w->env;
    double a, b, c, d;
    if (n < 2) return false;
    if (strcmp(tok[1], "wind") == 0 && n == 5 && num(tok[2], &a) && num(tok[3], &b) && num(tok[4], &c)) {
        w->wind_from = fmod(fmod(a, 360.0) + 360.0, 360.0);
        w->wind_speed = clampd(b, 0.0, 40.0);
        w->turb = clampd(c, 0.0, 1.0);
        world_event(w, "INFO", "Wind from %.0f deg at %.1f m/s, turbulence %.2f", w->wind_from, w->wind_speed, w->turb);
        return true;
    }
    if (strcmp(tok[1], "shear") == 0 && n == 3 && num(tok[2], &a)) {
        e->shear = clampd(a, 0.0, 0.5);
        world_event(w, "INFO", "Wind shear exponent %.2f (wind at 100 m %.1f x surface)", e->shear,
                    pow(10.0, e->shear));
        return true;
    }
    if (strcmp(tok[1], "gust") == 0 && n == 4 && num(tok[2], &a) && num(tok[3], &b)) {
        e->gust_amp = clampd(a, 0.0, 25.0);
        e->gust_period = clampd(b, 1.0, 120.0);
        e->gust_t = -1.0;
        e->gust_next = world_time(w) + e->gust_period * world_random(w);
        world_event(w, "INFO", "Gusts up to %.0f m/s every %.0f s on average", e->gust_amp, e->gust_period);
        return true;
    }
    if (strcmp(tok[1], "temp") == 0 && n == 3 && num(tok[2], &a)) {
        e->oat = clampd(a, -50.0, 55.0);
        world_event(w, "INFO", "Outside air temperature %.0f deg C", e->oat);
        return true;
    }
    if (strcmp(tok[1], "elev") == 0 && n == 3 && num(tok[2], &a)) {
        e->elev = clampd(a, -400.0, 5000.0);
        world_event(w, "INFO", "Field elevation %.0f m", e->elev);
        return true;
    }
    if (strcmp(tok[1], "vis") == 0 && n == 3 && num(tok[2], &a)) {
        e->vis = clampd(a, 50.0, 50000.0);
        world_event(w, "INFO", "Visibility %.0f m", e->vis);
        return true;
    }
    if (strcmp(tok[1], "cloud") == 0 && n == 4 && num(tok[2], &a) && num(tok[3], &b)) {
        e->cloud_base = clampd(a, 30.0, 6000.0);
        e->cloud_cover = clampd(b, 0.0, 1.0);
        world_event(w, "INFO", "Cloud base %.0f m, cover %.0f %%", e->cloud_base, 100.0 * e->cloud_cover);
        return true;
    }
    if (strcmp(tok[1], "rain") == 0 && n == 3 && num(tok[2], &a)) {
        e->rain = clampd(a, 0.0, 1.0);
        world_event(w, "INFO", "Rain %.0f %%", 100.0 * e->rain);
        return true;
    }
    if (strcmp(tok[1], "time") == 0 && n == 3 && num(tok[2], &a)) {
        e->hour = fmod(fmod(a, 24.0) + 24.0, 24.0);
        world_event(w, "INFO", "Time of day %02d:%02d", (int)e->hour, (int)(fmod(e->hour, 1.0) * 60.0));
        return true;
    }
    if (strcmp(tok[1], "microburst") == 0 && n >= 3) {
        int at = 2;
        if (strcmp(tok[2], "off") == 0 && n == 3) {
            e->mb_on = false;
            world_event(w, "INFO", "Microburst removed");
            return true;
        }
        if (strcmp(tok[2], "ahead") == 0 && n >= 4 && num(tok[3], &a)) {
            double dist = clampd(a, 0.0, 20000.0);
            e->mb_n = w->heli.pos[0] + dist * cos(w->heli.psi);
            e->mb_e = w->heli.pos[1] + dist * sin(w->heli.psi);
            at = 4;
        } else if (n >= 4 && num(tok[2], &a) && num(tok[3], &b)) {
            e->mb_n = a;
            e->mb_e = b;
            at = 4;
        } else {
            return false;
        }
        c = 400.0;
        d = 6.0;
        if (n > at && !num(tok[at], &c)) return false;
        if (n > at + 1 && !num(tok[at + 1], &d)) return false;
        if (n > at + 2) return false;
        e->mb_radius = clampd(c, 100.0, 2000.0);
        e->mb_speed = clampd(d, 1.0, 25.0);
        e->mb_on = true;
        world_event(w, "WARN", "Microburst at N %.0f E %.0f: core %.0f m, downdraft %.0f m/s", e->mb_n, e->mb_e,
                    e->mb_radius, e->mb_speed);
        return true;
    }
    if (strcmp(tok[1], "preset") == 0 && n == 3) {
        return env_preset(w, tok[2]);
    }
    if (strcmp(tok[1], "reset") == 0 && n == 2) {
        env_reset(w);
        drivetrain_set_load(&w->dt, DT_FUEL_DEFAULT_KG, false); /* full tanks at the next start */
        world_event(w, "INFO", "Weather reset: ISA, calm, clear");
        return true;
    }
    if (strcmp(tok[1], "fuel") == 0 && n == 3 && num(tok[2], &a)) {
        drivetrain_set_load(&w->dt, a, true);
        world_event(w, "INFO", "Fuel on board %.0f kg (also at the next start)", w->dt.load_kg);
        return true;
    }
    return false;
}

/* ---- Geo-reference and terrain ---------------------------------------------------------------- */

/** Load a terrain grid made for the present origin; false (and a WARN event) when it cannot. */
static bool terrain_from_file(world_t *w, const char *path)
{
    char err[256];
    terrain_t t;
    terrain_init(&t);
    if (!terrain_load(&t, path, w->geo_elev, err, sizeof(err))) {
        world_event(w, "WARN", "Terrain not loaded: %s", err);
        return false;
    }
    if (fabs(t.lat - w->geo_lat) > TERRAIN_ORIGIN_TOL_DEG || fabs(t.lon - w->geo_lon) > TERRAIN_ORIGIN_TOL_DEG) {
        world_event(w, "WARN", "Terrain not loaded: %s was made for %.5f %.5f, the origin is %.5f %.5f", path, t.lat,
                    t.lon, w->geo_lat, w->geo_lon);
        terrain_free(&t);
        return false;
    }
    terrain_free(&w->terrain);
    w->terrain = t; /* takes the grid */
    w->off_grid = false;
    world_event(w, "INFO", "Terrain: %d x %d points at %.0f m (%.1f x %.1f km), %.0f to %.0f m above the origin",
                t.nx, t.ny, t.spacing, (t.nx - 1) * t.spacing / 1000.0, (t.ny - 1) * t.spacing / 1000.0, t.h_min,
                t.h_max);
    return true;
}

static bool cmd_geo(world_t *w, char **tok, int n)
{
    double lat, lon, elev;
    if (n >= 5 && strcmp(tok[1], "origin") == 0 && num(tok[2], &lat) && num(tok[3], &lon) && num(tok[4], &elev)) {
        char name[sizeof(w->geo_name)] = "";
        char path[400];
        int i, skipped = 0;
        terrain_find_t found;
        if (fabs(lat) > GEO_MAX_LAT_DEG || fabs(lon) > GEO_MAX_LON_DEG || elev < GEO_MIN_ELEV_M || elev > GEO_MAX_ELEV_M) {
            world_event(w, "WARN", "Origin refused: %s %s %s is outside lat +-%.0f, lon +-%.0f, elevation %.0f..%.0f m",
                        tok[2], tok[3], tok[4], GEO_MAX_LAT_DEG, GEO_MAX_LON_DEG, GEO_MIN_ELEV_M, GEO_MAX_ELEV_M);
            return false;
        }
        for (i = 5; i < n; i++) {
            if (strlen(name) + strlen(tok[i]) + 2u > sizeof(name)) break;
            if (i > 5) strcat(name, " ");
            strcat(name, tok[i]);
        }
        w->geo_lat = lat;
        w->geo_lon = lon;
        w->geo_elev = elev;
        snprintf(w->geo_name, sizeof(w->geo_name), "%s", name);
        w->env.elev = clampd(elev, GEO_ENV_ELEV_MIN_M, GEO_ENV_ELEV_MAX_M);
        if (w->env.elev != elev) {
            world_event(w, "WARN", "Field elevation for the atmosphere limited to %.0f m", w->env.elev);
        }
        terrain_free(&w->terrain);
        w->off_grid = false;
        sim_scenario_clear(w);
        world_event(w, "INFO", "Origin %s%s%.5f %.5f, elevation %.0f m", name, name[0] ? ": " : "", lat, lon, elev);
        found = terrain_find(w->terrain_dir, lat, lon, path, sizeof(path), &skipped);
        if (skipped > 0) {
            world_event(w, "WARN", "Terrain folder %s: %d grid file(s) unreadable or corrupt, skipped", w->terrain_dir,
                        skipped);
        }
        if (found == TERRAIN_FOUND) {
            (void)terrain_from_file(w, path);
        } else if (found == TERRAIN_NO_FOLDER) {
            world_event(w, "INFO", "Terrain folder %s not found: flat ground (tools/build_terrain.py makes grids)",
                        w->terrain_dir[0] ? w->terrain_dir : "(none set)");
        } else {
            world_event(w, "INFO", "No terrain grid for this origin in %s: flat ground (tools/build_terrain.py makes one)",
                        w->terrain_dir);
        }
        world_reset(w, HELI_RESET_GROUND);
        return true;
    }
    if (n == 3 && strcmp(tok[1], "terrain") == 0) {
        bool on_ground = w->heli.wow || w->heli.crashed;
        if (strcmp(tok[2], "off") == 0) {
            terrain_free(&w->terrain);
            w->off_grid = false;
            world_event(w, "INFO", "Terrain off: flat ground");
        } else if (!terrain_from_file(w, tok[2])) {
            return false;
        }
        if (on_ground) {
            sim_scenario_clear(w);
            world_reset(w, HELI_RESET_GROUND); /* back on the skids, on the new ground */
        }
        return true;
    }
    return false;
}

/* ---- Timed commands, start and scenarios ------------------------------------------------------ */

static bool cmd_at(world_t *w, char **tok, int n)
{
    char cmd[SCN_CMD];
    double t1, t2;
    int i;
    const char *dots;
    if (n == 2 && strcmp(tok[1], "clear") == 0) {
        world_schedule_clear(w);
        world_event(w, "INFO", "Timed commands cleared");
        return true;
    }
    if (n < 3) return false;
    dots = strstr(tok[1], "..");
    if (dots != NULL) {
        char a[32];
        if ((size_t)(dots - tok[1]) >= sizeof(a)) return false;
        memcpy(a, tok[1], (size_t)(dots - tok[1]));
        a[dots - tok[1]] = '\0';
        if (!num(a, &t1) || !num(dots + 2, &t2) || t1 < 0.0 || t2 <= t1) return false;
        t1 += (t2 - t1) * world_random(w);
    } else if (!num(tok[1], &t1) || t1 < 0.0) {
        return false;
    }
    cmd[0] = '\0';
    for (i = 2; i < n; i++) {
        if (strlen(cmd) + strlen(tok[i]) + 2u > sizeof(cmd)) return false;
        if (i > 2) strcat(cmd, " ");
        strcat(cmd, tok[i]);
    }
    if (!world_schedule(w, world_time(w) + t1, true, cmd)) return false;
    /* the command is not shown, so that a timed failure is a surprise */
    if (dots != NULL) world_event(w, "INFO", "Timed command set at a random time");
    else world_event(w, "INFO", "Timed command set for %.0f s from now", t1);
    return true;
}

void sim_scenario_clear(world_t *w)
{
    world_schedule_clear(w);
    w->scn_active = false;
    w->scn_id[0] = '\0';
    w->scn_name[0] = '\0';
    w->scn_t0 = -1.0;
}

bool sim_scenario_run(world_t *w, const scenario_t *s)
{
    int i;
    sim_scenario_clear(w);
    env_reset(w);
    drivetrain_set_load(&w->dt, DT_FUEL_DEFAULT_KG, false); /* full tanks unless "env fuel" */
    (void)sim_command(w, "fault clear");
    for (i = 0; i < s->n_env; i++) {
        if (!sim_command(w, s->env[i])) {
            world_event(w, "WARN", "Scenario %s: bad line \"%s\"", s->id, s->env[i]);
        }
    }
    if (!world_start(w, &s->start)) {
        world_event(w, "WARN", "Scenario %s: start not trimmed", s->id);
    }
    for (i = 0; i < s->n_ev; i++) {
        const scn_event_t *e = &s->ev[i];
        double t = e->t + ((e->t2 > e->t) ? (e->t2 - e->t) * world_random(w) : 0.0);
        if (!world_schedule(w, t, false, e->cmd)) {
            world_event(w, "WARN", "Scenario %s: too many events", s->id);
            break;
        }
    }
    w->scn_active = true;
    snprintf(w->scn_id, sizeof(w->scn_id), "%s", s->id);
    snprintf(w->scn_name, sizeof(w->scn_name), "%s", s->name);
    world_event(w, "INFO", "Scenario: %s", s->name);
    return true;
}

void sim_tick(world_t *w)
{
    char cmd[SCN_CMD];
    if (w->scn_active && w->scn_t0 < 0.0 && !w->hold) {
        w->scn_t0 = world_time(w);
    }
    while (world_schedule_pop(w, cmd, sizeof(cmd))) {
        if (!sim_command(w, cmd)) {
            world_event(w, "WARN", "Timed command rejected: %s", cmd);
        }
    }
}

/* ---- Interpreter ------------------------------------------------------------------------------ */

bool sim_command(world_t *w, const char *text)
{
    char line[512];
    char *tok[16];
    int n;
    double a, b, c, d;
    snprintf(line, sizeof(line), "%s", text);
    n = scn_split(line, tok, 16);
    if (n == 0) return false;

    if (strcmp(tok[0], "in") == 0) {
        if (n != 5 || !num(tok[1], &a) || !num(tok[2], &b) || !num(tok[3], &c) || !num(tok[4], &d)) return false;
        w->ck.lon = clampd(a, -1, 1);
        w->ck.lat = clampd(b, -1, 1);
        w->ck.coll = clampd(c, 0, 1);
        w->ck.ped = clampd(d, -1, 1);
        return true;
    }
    if (strcmp(tok[0], "btn") == 0 && n == 2) {
        int i = find(k_buttons, N_OF(k_buttons), tok[1]);
        if (i < 0) return false;
        world_button(w, 1u << i);
        return true;
    }
    if (strcmp(tok[0], "sw") == 0 && n >= 3) {
        if ((strcmp(tok[1], "eng1") == 0 || strcmp(tok[1], "eng2") == 0) && n == 3) {
            int v = find(sim_sw_names, 3, tok[2]);
            if (v < 0) return false;
            w->ck.eng_sw[tok[1][3] - '1'] = (uint8_t)v;
            world_event(w, "INFO", "Engine %c switch %s", tok[1][3], tok[2]);
            return true;
        }
        if (strcmp(tok[1], "maint") == 0 && n == 3) {
            if (strcmp(tok[2], "ON") != 0 && strcmp(tok[2], "OFF") != 0) return false;
            w->ck.maint_sw = strcmp(tok[2], "ON") == 0;
            world_event(w, "INFO", "Maintenance switch %s", tok[2]);
            return true;
        }
        if (strcmp(tok[1], "law") == 0 && n == 3) {
            if (strcmp(tok[2], "AUTO") != 0 && strcmp(tok[2], "DIRECT") != 0) return false;
            w->ck.direct_sw = strcmp(tok[2], "DIRECT") == 0;
            world_event(w, w->ck.direct_sw ? "WARN" : "INFO", "Pilot law selection %s", tok[2]);
            return true;
        }
        if (strcmp(tok[1], "lane") == 0 && n == 4 && lane_of(tok[2]) >= 0) {
            if (strcmp(tok[3], "ON") != 0 && strcmp(tok[3], "OFF") != 0) return false;
            world_lane_power(w, (uint8_t)lane_of(tok[2]), strcmp(tok[3], "ON") == 0);
            return true;
        }
        return false;
    }
    if (strcmp(tok[0], "sel") == 0 && n >= 3) {
        if (strcmp(tok[1], "hdg") == 0 && n == 3 && num(tok[2], &a)) {
            w->ck.sel_hdg_deg = fmod(fmod(a, 360.0) + 360.0, 360.0);
            return true;
        }
        if (strcmp(tok[1], "alt") == 0 && n == 3 && num(tok[2], &a)) {
            w->ck.sel_alt = clampd(a, -400.0, 6000.0);
            return true;
        }
        if (strcmp(tok[1], "spd") == 0 && n == 3 && num(tok[2], &a)) {
            w->ck.sel_spd = clampd(a, 0.0, 75.0);
            return true;
        }
        if (strcmp(tok[1], "wp") == 0 && n == 4 && num(tok[2], &a) && num(tok[3], &b)) {
            w->ck.wp_n = a;
            w->ck.wp_e = b;
            return true;
        }
        return false;
    }
    if (strcmp(tok[0], "fault") == 0) {
        return cmd_fault(w, tok, n);
    }
    if (strcmp(tok[0], "route") == 0) {
        return sim_mission_command(w, tok, n);
    }
    if (strcmp(tok[0], "env") == 0) {
        return cmd_env(w, tok, n);
    }
    if (strcmp(tok[0], "noise") == 0) {
        if (n == 2 && strcmp(tok[1], "seed") != 0) {
            if (!sensors_set_level(w, tok[1])) return false;
            world_event(w, "INFO", "Sensor noise %s", tok[1]);
            return true;
        }
        if (n == 3 && strcmp(tok[1], "seed") == 0 && num(tok[2], &a) && a >= 0.0 && a <= 4294967295.0) {
            sensors_set_seed(w, (uint32_t)a);
            world_event(w, "INFO", "Sensor noise seed %u (takes effect at the next start)", (unsigned)a);
            return true;
        }
        if (n == 3 && num(tok[2], &a) && sensors_set_scale(w, tok[1], a)) {
            world_event(w, "INFO", "Sensor noise %s x%g", tok[1], a);
            return true;
        }
        return false;
    }
    if (strcmp(tok[0], "bus") == 0) {
        return buses_command(w, tok, n);
    }
    if (strcmp(tok[0], "geo") == 0 && n >= 2) {
        return cmd_geo(w, tok, n);
    }
    if (strcmp(tok[0], "at") == 0) {
        return cmd_at(w, tok, n);
    }
    if (strcmp(tok[0], "start") == 0) {
        heli_start_t s;
        if (!scn_parse_start(tok + 1, n - 1, &s)) return false;
        sim_scenario_clear(w);
        if (!world_start(w, &s)) {
            world_event(w, "WARN", "Start condition could not be trimmed; closest state used");
        }
        return true;
    }
    if (strcmp(tok[0], "scn") == 0 && n >= 2) {
        if (strcmp(tok[1], "run") == 0 && n == 3) {
            const scenario_t *s = scn_find(tok[2]);
            return (s != NULL) && sim_scenario_run(w, s);
        }
        if (strcmp(tok[1], "stop") == 0 && n == 2) {
            sim_scenario_clear(w);
            world_event(w, "INFO", "Scenario stopped; timed commands cleared");
            return true;
        }
        return false;
    }
    return false;
}
