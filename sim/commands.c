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
#include "mission_params.h"
#include "pad_params.h"
#include "pad_sim.h"
#include "phys_params.h"

#define N_OF(a) ((int)(sizeof(a) / sizeof((a)[0])))

const char *const sim_sw_names[HAL_ENG_SW_FLY + 1] = { "OFF", "IDLE", "FLY" };
const char *const sim_act_names[HELI_ACTS] = { "fwd", "left", "right", "tail" };
const char *const sim_lane_fault_names[LF_BABBLE + 1] = { "none", "halt", "hardover", "babble" };
const char *const sim_common_fault_names[CF_COUNT] = { "none", "halt", "freeze", "ramp" };

/** Separator of the two times of a window (`at 20..90`). */
static const char k_window[] = "..";
/** First word of an obstacle line of a scenario, with its space. */
static const char k_obs_word[] = "obs ";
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
    return CMD_DA_SCALE_M * (1.0 - pow((sigma > CMD_DA_SIGMA_MIN) ? sigma : CMD_DA_SIGMA_MIN, CMD_DA_EXPONENT));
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
    const char *sys = tok[1], *unit = tok[CMD_FAULT_UNIT], *mode = tok[CMD_FAULT_MODE];
    bool none = strcmp(mode, "none") == 0;
    int e = (unit[0] >= '1' && unit[0] <= '2' && unit[1] == '\0') ? unit[0] - '1' : -1;
    double v = DT_LEAK_DEFAULT_KGH;
    if (strcmp(sys, "fuel") == 0) {
        if (strcmp(unit, "main") == 0) {
            if (!none && (strcmp(mode, "leak") != 0 || n > CMD_FAULT_WORDS_VALUE ||
                          (n == CMD_FAULT_WORDS_VALUE && !num(tok[CMD_FAULT_VALUE], &v)))) return 0;
            if (none && n != CMD_FAULT_WORDS) return 0;
            f->leak_kgh = none ? 0.0 : clampd(v, 0.0, DT_LEAK_MAX_KGH);
        } else {
            if (e < 0 || n != CMD_FAULT_WORDS) return 0;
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
        if (n != CMD_FAULT_WORDS) return 0;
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
        if (n != CMD_FAULT_WORDS || (!on && !none)) return 0;
        if (strcmp(unit, "eng1") == 0 || strcmp(unit, "eng2") == 0) {
            int k = unit[CMD_ENG_NAME_DIGIT] - '1';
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
        if (e < 0 || n != CMD_FAULT_WORDS || (!none && strcmp(mode, "slip") != 0)) return 0;
        f->freewheel[e] = !none;
    } else if (strcmp(sys, "vib") == 0) {
        bool on = strcmp(mode, "on") == 0;
        if (n != CMD_FAULT_WORDS || (!on && !none)) return 0;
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
    world_event(w, none ? "INFO" : "WARN", "Injected: %s %s %s%s%s", sys, unit, mode,
                (n == CMD_FAULT_WORDS_VALUE) ? " " : "", (n == CMD_FAULT_WORDS_VALUE) ? tok[CMD_FAULT_VALUE] : "");
    return 1;
}

static bool cmd_fault(world_t *w, char **tok, int n)
{
    double v = 0.0;
    int i, k;
    if (n == CMD_WORDS_NOARG && strcmp(tok[1], "clear") == 0) {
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
        elec_faults_clear(&w->elec);
        sim_camera_fault_clear(w);
        sim_vision_fault_clear(w);
        sim_lidar_fault_clear(w);
        world_common_fault(w, CF_NONE, 0.0);
        w->bcu.fault = BCUF_NONE;
        mon_host_fault_clear(w);
        ecu_host_fault_clear(w);
        world_event(w, "INFO", "All injected faults removed");
        return true;
    }
    if (n >= CMD_WORDS_NOARG && strcmp(tok[1], "elec") == 0) {
        return elec_command(w, tok, n, 1); /* electrical failures (sim/elec.c) */
    }
    if (n >= CMD_WORDS_NOARG && strcmp(tok[1], "bcu") == 0) {
        return bcu_host_command(w, tok, n, 1); /* failures of the backup control unit (sim/bcu_host.c) */
    }
    if (n >= CMD_WORDS_NOARG && strcmp(tok[1], "mon") == 0) {
        return mon_host_command(w, tok, n, 1); /* failures of the lane monitors (sim/mon_host.c) */
    }
    if (n >= CMD_WORDS_NOARG && strcmp(tok[1], "ecu") == 0) {
        return ecu_host_command(w, tok, n, 1); /* failures of the engine control units (sim/ecu_host.c) */
    }
    if (n >= CMD_WORDS_1ARG && strcmp(tok[1], "common") == 0) {
        /* fault common <halt|freeze|ramp [rate per s]|none>: one software error in all three lanes */
        int kind = find(sim_common_fault_names, CF_COUNT, tok[CMD_ARG1]);
        double rate = CMD_COMMON_RAMP_DEF;
        if (kind < 0 || n > CMD_WORDS_2ARG) return false;
        if (n == CMD_WORDS_2ARG && (kind != CF_RAMP || !num(tok[CMD_ARG2], &rate) || fabs(rate) > CMD_COMMON_RAMP_MAX)) return false;
        world_common_fault(w, (uint8_t)kind, rate);
        world_event(w, kind ? "WARN" : "INFO", "Injected: common software fault of the three lanes: %s", tok[CMD_ARG1]);
        return true;
    }
    if (n == CMD_WORDS_NOARG && strcmp(tok[1], "random") == 0) {
        int pick = (int)(world_random(w) * (double)N_OF(k_random_faults));
        if (pick >= N_OF(k_random_faults)) pick = N_OF(k_random_faults) - 1;
        world_event(w, "WARN", "Random failure");
        return sim_command(w, k_random_faults[pick]);
    }
    if (n == CMD_WORDS_1ARG && strcmp(tok[1], "tr") == 0) {
        if (strcmp(tok[CMD_ARG1], "drive") == 0) w->tr_drive_fail = true;
        else if (strcmp(tok[CMD_ARG1], "none") == 0) w->tr_drive_fail = false;
        else return false;
        world_event(w, w->tr_drive_fail ? "WARN" : "INFO", "Injected: tail rotor %s",
                    w->tr_drive_fail ? "drive failure" : "drive restored");
        return true;
    }
    {
        bool ok = false;
        if (n >= CMD_WORDS_NOARG && sensors_fault(w, tok, n, &ok)) return ok; /* raw-sensor faults (sim/sensors.c) */
    }
    if (n < CMD_FAULT_WORDS) return false;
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
        int l = lane_of(tok[CMD_FAULT_UNIT]);
        sim_lane_t *L = (l >= 0) ? &w->lane[l] : NULL;
        if (L == NULL || n > CMD_FAULT_OS_TOKENS) return false;
        if (strcmp(tok[CMD_FAULT_OS_WHAT], "trap") == 0 && n == CMD_FAULT_WORDS) {
            azos_port_host_trap(&L->host);
        } else if (strcmp(tok[CMD_FAULT_OS_WHAT], "cpu") == 0) {
            if (azos_cbit_cpu_inject(&L->os, (azos_u8)((n == CMD_FAULT_OS_TOKENS) ? atoi(tok[CMD_FAULT_OS_VALUE]) : 1)) !=
                AZOS_OK) return false;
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
        world_event(w, "WARN", "Injected: lane %c AZOS %s", 'A' + l, tok[CMD_FAULT_OS_WHAT]);
        return true;
    }
    if (strcmp(tok[1], "lane") == 0) {
        int l = lane_of(tok[CMD_FAULT_UNIT]);
        int m = find(sim_lane_fault_names, N_OF(sim_lane_fault_names), tok[CMD_FAULT_MODE]);
        if (l < 0 || m < 0 || n != CMD_FAULT_WORDS) return false;
        w->lane[l].lane_fault = (uint8_t)m;
        world_event(w, m ? "WARN" : "INFO", "Injected: lane %c processor %s", 'A' + l, tok[CMD_FAULT_MODE]);
        return true;
    }
    if (strcmp(tok[1], "eng") == 0 || strcmp(tok[1], "hyd") == 0) {
        const char *mode = tok[CMD_FAULT_MODE];
        int e = atoi(tok[CMD_FAULT_UNIT]) - 1;
        if (e < 0 || e > 1 || n != CMD_FAULT_WORDS || tok[CMD_FAULT_UNIT][1] != '\0') return false;
        if (strcmp(tok[1], "eng") == 0) {
            if (strcmp(mode, "none") == 0) {
                w->eng_flameout[e] = false;
                w->eng_hotstart[e] = false;
                w->eng_hungstart[e] = false;
            } else if (strcmp(mode, "flameout") == 0) {
                w->eng_flameout[e] = true;
            } else if (strcmp(mode, "blowout") == 0) {
                w->eng_blowout[e] = (int)(WORLD_STEPS_PER_S / CMD_ENG_BLOWOUT_DIV);
            } else if (strcmp(mode, "hotstart") == 0) {
                w->eng_hotstart[e] = true;
            } else if (strcmp(mode, "hungstart") == 0) {
                w->eng_hungstart[e] = true;
            } else {
                return false;
            }
        } else {
            if (strcmp(mode, "none") == 0) w->hyd_fail[e] = false;
            else if (strcmp(mode, "fail") == 0) w->hyd_fail[e] = true;
            else return false;
        }
        world_event(w, strcmp(mode, "none") ? "WARN" : "INFO", "Injected: %s %d %s", tok[1], e + 1, mode);
        return true;
    }
    if (strcmp(tok[1], "act") == 0) {
        const char *mode = tok[CMD_FAULT_MODE];
        int a = find(sim_act_names, HELI_ACTS, tok[CMD_FAULT_UNIT]);
        act_unit_t *u;
        if (a < 0 || n != CMD_FAULT_WORDS) return false;
        u = &w->acts.u[a];
        if (strcmp(mode, "none") == 0) {
            w->act_fault[a] = HELI_ACTF_NONE;
            u->f_spool_jam = false;
            u->spool_jammed = false;
            u->xsec = 0.0;
            u->f_bypass[0] = u->f_bypass[1] = false;
        } else if (strcmp(mode, "jam") == 0) {
            w->act_fault[a] = HELI_ACTF_JAM;
        } else if (strcmp(mode, "slow") == 0) {
            w->act_fault[a] = HELI_ACTF_SLOW;
        } else if (u->kind == ACT_KIND_EHSA && strcmp(mode, "spool") == 0) {
            u->f_spool_jam = true;
        } else if (u->kind == ACT_KIND_EHSA && strcmp(mode, "bypass1") == 0) {
            u->f_bypass[0] = true;
        } else if (u->kind == ACT_KIND_EHSA && strcmp(mode, "bypass2") == 0) {
            u->f_bypass[1] = true;
        } else {
            return false;
        }
        world_event(w, strcmp(mode, "none") ? "WARN" : "INFO", "Injected: actuator %s %s", tok[CMD_FAULT_UNIT], mode);
        return true;
    }
    if (strcmp(tok[1], "mce") == 0) {
        /* fault mce <act> <lane> <failure|none> [value] */
        int a = find(sim_act_names, HELI_ACTS, tok[CMD_FAULT_UNIT]);
        int l = (n > CMD_MCE_LANE) ? lane_of(tok[CMD_MCE_LANE]) : -1;
        int f = (n > CMD_MCE_FAILURE) ? find(act_mce_fault_names, MCE_F_COUNT, tok[CMD_MCE_FAILURE]) : -1;
        bool value = (n == CMD_MCE_WORDS_VALUE);
        act_unit_t *u;
        mce_fault_t *cf;
        if (a < 0 || l < 0 || n < CMD_MCE_WORDS || n > CMD_MCE_WORDS_VALUE) return false;
        if (value && !num(tok[CMD_MCE_VALUE], &v)) return false;
        u = &w->acts.u[a];
        cf = &u->cf[l];
        if (strcmp(tok[CMD_MCE_FAILURE], "none") == 0) {
            bool was_halted = cf->on[MCE_F_HALT];
            memset(cf, 0, sizeof(*cf));
            if (was_halted && u->ch[l].powered) {
                mce_power_up(&u->ch[l]); /* the processor restarts */
            }
        } else if (f < 0 || (value && f != MCE_F_ISENSE && f != MCE_F_OVERTEMP)) {
            return false;
        } else {
            cf->on[f] = true;
            if (f == MCE_F_ISENSE) {
                cf->isense_bias = value ? v : (u->kind == ACT_KIND_EMA ? ACT_FLT_EMA_ISENSE_BIAS : ACT_FLT_DDV_ISENSE_BIAS);
            } else if (f == MCE_F_OVERTEMP) {
                cf->overtemp_rate = value ? v : ACT_FLT_OVERTEMP_RATE;
            }
        }
        world_event(w, strcmp(tok[CMD_MCE_FAILURE], "none") ? "WARN" : "INFO", "Injected: MCE %s channel %c %s%s%s",
                    tok[CMD_FAULT_UNIT], 'A' + l, tok[CMD_MCE_FAILURE], value ? " " : "", value ? tok[CMD_MCE_VALUE] : "");
        return true;
    }
    for (k = 0; k < SF_COUNT; k++) {
        if (strcmp(tok[1], world_sensor_name((uint8_t)k)) == 0) break;
    }
    {
        int l = lane_of(tok[CMD_FAULT_UNIT]);
        int m;
        sensor_fault_t *f;
        for (m = 0; m < FM_COUNT; m++) {
            if (strcmp(tok[CMD_FAULT_MODE], world_mode_name((uint8_t)m)) == 0) break;
        }
        if (k == SF_COUNT || l < 0 || m == FM_COUNT || n > CMD_FAULT_WORDS_VALUE) return false;
        if (n == CMD_FAULT_WORDS_VALUE && !num(tok[CMD_FAULT_VALUE], &v)) return false;
        f = &w->lane[l].sf[k];
        f->mode = (uint8_t)m;
        f->value = v;
        f->t0 = (double)(w->ms - w->epoch_ms) / CMD_MS_PER_S;
        f->frozen = false;
        world_event(w, m ? "WARN" : "INFO", "Injected: %s lane %c %s%s%s", tok[1], 'A' + l, tok[CMD_FAULT_MODE],
                    n == CMD_FAULT_WORDS_VALUE ? " " : "", n == CMD_FAULT_WORDS_VALUE ? tok[CMD_FAULT_VALUE] : "");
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
        w->wind_from = CMD_BREEZY_WIND_FROM_DEG; w->wind_speed = CMD_BREEZY_WIND_MPS; w->turb = CMD_BREEZY_TURB;
        e->shear = CMD_BREEZY_SHEAR;
    } else if (strcmp(name, "gusty") == 0) {
        w->wind_from = CMD_GUSTY_WIND_FROM_DEG; w->wind_speed = CMD_GUSTY_WIND_MPS; w->turb = CMD_GUSTY_TURB;
        e->shear = CMD_GUSTY_SHEAR;
        e->gust_amp = CMD_GUSTY_GUST_MPS; e->gust_period = CMD_GUSTY_GUST_PERIOD_S;
        e->cloud_cover = CMD_GUSTY_CLOUD_COVER; e->cloud_base = CMD_GUSTY_CLOUD_BASE_M;
    } else if (strcmp(name, "storm") == 0) {
        w->wind_from = CMD_STORM_WIND_FROM_DEG; w->wind_speed = CMD_STORM_WIND_MPS; w->turb = CMD_STORM_TURB;
        e->shear = CMD_STORM_SHEAR;
        e->gust_amp = CMD_STORM_GUST_MPS; e->gust_period = CMD_STORM_GUST_PERIOD_S; e->vis = CMD_STORM_VIS_M;
        e->cloud_base = CMD_STORM_CLOUD_BASE_M; e->cloud_cover = CMD_STORM_CLOUD_COVER; e->rain = CMD_STORM_RAIN;
        e->hour = CMD_STORM_HOUR;
    } else if (strcmp(name, "hot_high") == 0) {
        e->oat = CMD_HOT_HIGH_OAT_C; e->elev = CMD_HOT_HIGH_ELEV_M; w->wind_from = CMD_HOT_HIGH_WIND_FROM_DEG;
        w->wind_speed = CMD_HOT_HIGH_WIND_MPS;
    } else if (strcmp(name, "fog") == 0) {
        e->vis = CMD_FOG_VIS_M; e->cloud_base = CMD_FOG_CLOUD_BASE_M; e->cloud_cover = 1.0; e->oat = CMD_FOG_OAT_C;
        w->wind_from = CMD_FOG_WIND_FROM_DEG; w->wind_speed = CMD_FOG_WIND_MPS; e->hour = CMD_FOG_HOUR;
    } else if (strcmp(name, "night") == 0) {
        e->hour = CMD_NIGHT_HOUR; e->oat = CMD_NIGHT_OAT_C; e->cloud_cover = CMD_NIGHT_CLOUD_COVER;
    } else if (strcmp(name, "cold") == 0) {
        e->oat = CMD_COLD_OAT_C; w->wind_from = CMD_COLD_WIND_FROM_DEG; w->wind_speed = CMD_COLD_WIND_MPS;
        e->cloud_cover = CMD_COLD_CLOUD_COVER;
    }
    world_event(w, "INFO", "Weather: %s", name);
    return true;
}

static bool cmd_env(world_t *w, char **tok, int n)
{
    world_env_t *e = &w->env;
    double a, b, c, d;
    if (n < CMD_WORDS_NOARG) return false;
    if (strcmp(tok[1], "wind") == 0 && n == CMD_WORDS_3ARG && num(tok[CMD_ARG1], &a) && num(tok[CMD_ARG2], &b) &&
        num(tok[CMD_ARG3], &c)) {
        w->wind_from = fmod(fmod(a, CMD_TURN_DEG) + CMD_TURN_DEG, CMD_TURN_DEG);
        w->wind_speed = clampd(b, 0.0, CMD_WIND_MAX_MPS);
        w->turb = clampd(c, 0.0, 1.0);
        world_event(w, "INFO", "Wind from %.0f deg at %.1f m/s, turbulence %.2f", w->wind_from, w->wind_speed, w->turb);
        return true;
    }
    if (strcmp(tok[1], "shear") == 0 && n == CMD_WORDS_1ARG && num(tok[CMD_ARG1], &a)) {
        e->shear = clampd(a, 0.0, CMD_SHEAR_MAX);
        world_event(w, "INFO", "Wind shear exponent %.2f (wind at 100 m %.1f x surface)", e->shear,
                    pow(CMD_SHEAR_RATIO, e->shear));
        return true;
    }
    if (strcmp(tok[1], "gust") == 0 && n == CMD_WORDS_2ARG && num(tok[CMD_ARG1], &a) && num(tok[CMD_ARG2], &b)) {
        e->gust_amp = clampd(a, 0.0, CMD_GUST_MAX_MPS);
        e->gust_period = clampd(b, 1.0, CMD_GUST_PERIOD_MAX_S);
        e->gust_t = -1.0;
        e->gust_next = world_time(w) + e->gust_period * world_random(w);
        world_event(w, "INFO", "Gusts up to %.0f m/s every %.0f s on average", e->gust_amp, e->gust_period);
        return true;
    }
    if (strcmp(tok[1], "temp") == 0 && n == CMD_WORDS_1ARG && num(tok[CMD_ARG1], &a)) {
        e->oat = clampd(a, CMD_OAT_MIN_C, CMD_OAT_MAX_C);
        world_event(w, "INFO", "Outside air temperature %.0f deg C", e->oat);
        return true;
    }
    if (strcmp(tok[1], "elev") == 0 && n == CMD_WORDS_1ARG && num(tok[CMD_ARG1], &a)) {
        e->elev = clampd(a, GEO_ENV_ELEV_MIN_M, GEO_ENV_ELEV_MAX_M);
        world_event(w, "INFO", "Field elevation %.0f m", e->elev);
        return true;
    }
    if (strcmp(tok[1], "vis") == 0 && n == CMD_WORDS_1ARG && num(tok[CMD_ARG1], &a)) {
        e->vis = clampd(a, CMD_VIS_MIN_M, CMD_VIS_MAX_M);
        world_event(w, "INFO", "Visibility %.0f m", e->vis);
        return true;
    }
    if (strcmp(tok[1], "cloud") == 0 && n == CMD_WORDS_2ARG && num(tok[CMD_ARG1], &a) && num(tok[CMD_ARG2], &b)) {
        e->cloud_base = clampd(a, CMD_CLOUD_BASE_MIN_M, CMD_CLOUD_BASE_MAX_M);
        e->cloud_cover = clampd(b, 0.0, 1.0);
        world_event(w, "INFO", "Cloud base %.0f m, cover %.0f %%", e->cloud_base, CMD_PCT * e->cloud_cover);
        return true;
    }
    if (strcmp(tok[1], "rain") == 0 && n == CMD_WORDS_1ARG && num(tok[CMD_ARG1], &a)) {
        e->rain = clampd(a, 0.0, 1.0);
        world_event(w, "INFO", "Rain %.0f %%", CMD_PCT * e->rain);
        return true;
    }
    if (strcmp(tok[1], "time") == 0 && n == CMD_WORDS_1ARG && num(tok[CMD_ARG1], &a)) {
        e->hour = fmod(fmod(a, CMD_H_PER_DAY) + CMD_H_PER_DAY, CMD_H_PER_DAY);
        world_event(w, "INFO", "Time of day %02d:%02d", (int)e->hour, (int)(fmod(e->hour, 1.0) * CMD_MIN_PER_H));
        return true;
    }
    if (strcmp(tok[1], "microburst") == 0 && n >= CMD_WORDS_1ARG) {
        int at = CMD_ARG1;
        if (strcmp(tok[CMD_ARG1], "off") == 0 && n == CMD_WORDS_1ARG) {
            e->mb_on = false;
            world_event(w, "INFO", "Microburst removed");
            return true;
        }
        if (strcmp(tok[CMD_ARG1], "ahead") == 0 && n >= CMD_WORDS_2ARG && num(tok[CMD_MB_ARG_DIST], &a)) {
            double dist = clampd(a, 0.0, CMD_MB_DIST_MAX_M);
            e->mb_n = w->heli.pos[0] + dist * cos(w->heli.psi);
            e->mb_e = w->heli.pos[1] + dist * sin(w->heli.psi);
            at = CMD_MB_OPTIONS;
        } else if (n >= CMD_WORDS_2ARG && num(tok[CMD_ARG1], &a) && num(tok[CMD_ARG2], &b)) {
            e->mb_n = a;
            e->mb_e = b;
            at = CMD_MB_OPTIONS;
        } else {
            return false;
        }
        c = CMD_MB_RADIUS_M;
        d = CMD_MB_SPEED_MPS;
        if (n > at && !num(tok[at], &c)) return false;
        if (n > at + 1 && !num(tok[at + 1], &d)) return false;
        if (n > at + CMD_MB_OPTIONS_MAX) return false;
        e->mb_radius = clampd(c, CMD_MB_RADIUS_MIN_M, CMD_MB_RADIUS_MAX_M);
        e->mb_speed = clampd(d, 1.0, CMD_MB_SPEED_MAX_MPS);
        e->mb_on = true;
        world_event(w, "WARN", "Microburst at N %.0f E %.0f: core %.0f m, downdraft %.0f m/s", e->mb_n, e->mb_e,
                    e->mb_radius, e->mb_speed);
        return true;
    }
    if (strcmp(tok[1], "preset") == 0 && n == CMD_WORDS_1ARG) {
        return env_preset(w, tok[CMD_ARG1]);
    }
    if (strcmp(tok[1], "reset") == 0 && n == CMD_WORDS_NOARG) {
        env_reset(w);
        drivetrain_set_load(&w->dt, DT_FUEL_DEFAULT_KG, false); /* full tanks at the next start */
        world_event(w, "INFO", "Weather reset: ISA, calm, clear");
        return true;
    }
    if (strcmp(tok[1], "fuel") == 0 && n == CMD_WORDS_1ARG && num(tok[CMD_ARG1], &a)) {
        drivetrain_set_load(&w->dt, a, true);
        world_event(w, "INFO", "Fuel on board %.0f kg (also at the next start)", w->dt.load_kg);
        return true;
    }
    return false;
}

/* ---- Geo-reference and terrain ---------------------------------------------------------------- */

/** The grids loaded, as an event. */
static void terrain_event(world_t *w)
{
    const terrain_t *t = &w->terrain;
    double fine = 0.0;
    int k;
    if (t->n_patch <= 0) {
        world_event(w, "INFO", "Terrain: %d x %d points at %.0f m (%.1f x %.1f km), %.0f to %.0f m above the origin",
                    t->nx, t->ny, t->spacing, (t->nx - 1) * t->spacing / CMD_M_PER_KM,
                    (t->ny - 1) * t->spacing / CMD_M_PER_KM, t->h_min, t->h_max);
        return;
    }
    for (k = 0; k < t->n_patch; k++) {
        if (k == 0 || t->patch[k].spacing < fine) fine = t->patch[k].spacing;
    }
    world_event(w, "INFO",
                "Terrain: %d x %d points at %.0f m (%.1f x %.1f km) and %d further grid(s) for this origin (routes, "
                "%.0f m and coarser): %.1f M heights, %.0f to %.0f m above the origin",
                t->nx, t->ny, t->spacing, (t->nx - 1) * t->spacing / CMD_M_PER_KM, (t->ny - 1) * t->spacing / CMD_M_PER_KM,
                t->n_patch, fine, (double)t->points / CMD_POINTS_PER_M, t->h_min, t->h_max);
}

/** Load a terrain grid made for the present origin; false (and a WARN event) when it cannot. */
static bool terrain_from_file(world_t *w, const char *path)
{
    char err[CMD_TERRAIN_ERR_TEXT];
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
    terrain_event(w);
    return true;
}

static bool cmd_geo(world_t *w, char **tok, int n)
{
    double lat, lon, elev;
    if (n >= CMD_WORDS_3ARG && strcmp(tok[1], "origin") == 0 && num(tok[CMD_ARG1], &lat) && num(tok[CMD_ARG2], &lon) &&
        num(tok[CMD_ARG3], &elev)) {
        char name[sizeof(w->geo_name)] = "";
        terrain_dir_report_t rep;
        int i;
        terrain_find_t found;
        if (fabs(lat) > GEO_MAX_LAT_DEG || fabs(lon) > GEO_MAX_LON_DEG || elev < GEO_MIN_ELEV_M || elev > GEO_MAX_ELEV_M) {
            world_event(w, "WARN", "Origin refused: %s %s %s is outside lat +-%.0f, lon +-%.0f, elevation %.0f..%.0f m",
                        tok[CMD_ARG1], tok[CMD_ARG2], tok[CMD_ARG3], GEO_MAX_LAT_DEG, GEO_MAX_LON_DEG, GEO_MIN_ELEV_M,
                        GEO_MAX_ELEV_M);
            return false;
        }
        for (i = CMD_GEO_NAME; i < n; i++) {
            if (strlen(name) + strlen(tok[i]) + SCN_JOIN_EXTRA > sizeof(name)) break;
            if (i > CMD_GEO_NAME) strcat(name, " ");
            strcat(name, tok[i]);
        }
        w->geo_lat = lat;
        w->geo_lon = lon;
        w->geo_elev = elev;
        snprintf(w->geo_name, sizeof(w->geo_name), "%s", name);
        world_mag_update(w);
        w->env.elev = clampd(elev, GEO_ENV_ELEV_MIN_M, GEO_ENV_ELEV_MAX_M);
        if (w->env.elev != elev) {
            world_event(w, "WARN", "Field elevation for the atmosphere limited to %.0f m", w->env.elev);
        }
        terrain_free(&w->terrain);
        w->off_grid = false;
        sim_scenario_clear(w);
        world_event(w, "INFO", "Origin %s%s%.5f %.5f, elevation %.0f m", name, name[0] ? ": " : "", lat, lon, elev);
        found = terrain_load_dir(&w->terrain, w->terrain_dir, lat, lon, elev, &rep);
        if (rep.skipped > 0) {
            world_event(w, "WARN", "Terrain folder %s: %d grid file(s) unreadable or corrupt, skipped", w->terrain_dir,
                        rep.skipped);
        }
        if (rep.refused > 0) {
            world_event(w, "WARN", "Terrain: %d of %d grid file(s) for this origin not loaded (%s)", rep.refused, rep.found,
                        rep.err);
        }
        if (found == TERRAIN_FOUND) {
            terrain_event(w);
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
    if (n == CMD_WORDS_1ARG && strcmp(tok[1], "terrain") == 0) {
        bool on_ground = w->heli.wow || w->heli.crashed;
        if (strcmp(tok[CMD_ARG1], "off") == 0) {
            terrain_free(&w->terrain);
            w->off_grid = false;
            world_event(w, "INFO", "Terrain off: flat ground");
        } else if (!terrain_from_file(w, tok[CMD_ARG1])) {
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

/** Load every grid of the present origin from the terrain folder again (after a build). On the
    ground the aircraft is put back where it is, on the new ground. */
static bool terrain_reload(world_t *w)
{
    terrain_dir_report_t rep;
    bool on_ground = w->heli.wow && !w->heli.crashed;
    terrain_find_t found = terrain_load_dir(&w->terrain, w->terrain_dir, w->geo_lat, w->geo_lon, w->geo_elev, &rep);
    w->off_grid = false;
    if (found != TERRAIN_FOUND) {
        world_event(w, "WARN", "No terrain grid for this origin in %s", w->terrain_dir[0] ? w->terrain_dir : "(none set)");
        return false;
    }
    terrain_event(w);
    if (on_ground) {
        char cmd[CMD_LINE_MAX];
        snprintf(cmd, sizeof(cmd), "start %s n=%.2f e=%.2f hdg=%.1f", (heli_nr(&w->heli) > CMD_ROTOR_RUN_NR) ? "ground_run" : "ground",
                 w->heli.pos[AX_X], w->heli.pos[AX_Y], fmod(w->heli.psi / PHYS_D2R + PHYS_DEG_REV, PHYS_DEG_REV));
        (void)sim_command(w, cmd);
    }
    return true;
}

/** `terrain build`: grids along the route being entered (the uploaded one when none is), from
    the origin; `terrain cancel`: stop the build; `terrain reload`: load the origin's grids again. */
static bool cmd_terrain(world_t *w, char **tok, int n)
{
    if (n != CMD_WORDS_NOARG) return false;
    if (strcmp(tok[1], "build") == 0) {
        const sim_route_t *r = (w->mis.draft.n > 0u) ? &w->mis.draft : &w->mis.loc;
        char route[(HAL_ROUTE_MAX + 1 + 1) * TJ_ROUTE_POINT_LEN]; /* the origin, the aircraft, the waypoints */
        size_t k;
        uint8_t i;
        if (r->n == 0u) {
            world_event(w, "WARN", "Terrain not built: no route (enter one first)");
            return false;
        }
        k = (size_t)snprintf(route, sizeof(route), "%.6f,%.6f", w->geo_lat, w->geo_lon);
        if (hypot(w->heli.pos[AX_X], w->heli.pos[AX_Y]) > TJ_START_OFF_M) {
            /* the first leg starts where the aircraft stands (a helipad, a runway end), not at the origin */
            double lat, lon;
            world_geo_deg(w, w->heli.pos[AX_X], w->heli.pos[AX_Y], &lat, &lon);
            k += (size_t)snprintf(route + k, sizeof(route) - k, "/%.6f,%.6f", lat, lon);
        }
        for (i = 0; i < r->n && i < HAL_ROUTE_MAX && k < sizeof(route); i++) {
            k += (size_t)snprintf(route + k, sizeof(route) - k, "/%.6f,%.6f", r->wpt[i].lat, r->wpt[i].lon);
        }
        if (!terrain_job_start(&w->tj, w->www_root, w->terrain_dir, route, w->geo_lat, w->geo_lon)) {
            world_event(w, "WARN", "Terrain not built: %s", (w->tj.state == TJ_RUNNING) ? "a build is running" : w->tj.text);
            return false;
        }
        world_event(w, "INFO", "Building the terrain along the route (%u points) in %s", (unsigned)r->n + 1u, w->terrain_dir);
        return true;
    }
    if (strcmp(tok[1], "cancel") == 0) {
        terrain_job_cancel(&w->tj);
        return true;
    }
    if (strcmp(tok[1], "reload") == 0) {
        return terrain_reload(w);
    }
    return false;
}

void sim_terrain_poll(world_t *w, double now)
{
    if (w->tj.state != TJ_RUNNING || now < w->tj_next) return;
    w->tj_next = now + TJ_POLL_S;
    if (terrain_job_poll(&w->tj)) {
        world_event(w, "INFO", "Terrain built: %s", w->tj.text);
        if (fabs(w->tj.lat - w->geo_lat) < TERRAIN_ORIGIN_TOL_DEG && fabs(w->tj.lon - w->geo_lon) < TERRAIN_ORIGIN_TOL_DEG) {
            (void)terrain_reload(w);
        }
    } else if (w->tj.state == TJ_FAILED) {
        world_event(w, "WARN", "Terrain not built: %s", w->tj.text);
    }
}

/* ---- Timed commands, start and scenarios ------------------------------------------------------ */

static bool cmd_at(world_t *w, char **tok, int n)
{
    char cmd[SCN_CMD];
    double t1, t2;
    int i;
    const char *dots;
    if (n == CMD_WORDS_NOARG && strcmp(tok[1], "clear") == 0) {
        world_schedule_clear(w);
        world_event(w, "INFO", "Timed commands cleared");
        return true;
    }
    if (n < CMD_AT_WORDS_MIN) return false;
    dots = strstr(tok[1], k_window);
    if (dots != NULL) {
        char a[CMD_TIME_TEXT];
        if ((size_t)(dots - tok[1]) >= sizeof(a)) return false;
        memcpy(a, tok[1], (size_t)(dots - tok[1]));
        a[dots - tok[1]] = '\0';
        if (!num(a, &t1) || !num(dots + strlen(k_window), &t2) || t1 < 0.0 || t2 <= t1) return false;
        t1 += (t2 - t1) * world_random(w);
    } else if (!num(tok[1], &t1) || t1 < 0.0) {
        return false;
    }
    cmd[0] = '\0';
    for (i = CMD_AT_COMMAND; i < n; i++) {
        if (strlen(cmd) + strlen(tok[i]) + SCN_JOIN_EXTRA > sizeof(cmd)) return false;
        if (i > CMD_AT_COMMAND) strcat(cmd, " ");
        strcat(cmd, tok[i]);
    }
    if (!world_schedule(w, world_time(w) + t1, true, cmd)) return false;
    /* the command is not shown, so that a timed failure is a surprise */
    if (dots != NULL) world_event(w, "INFO", "Timed command set at a random time");
    else world_event(w, "INFO", "Timed command set for %.0f s from now", t1);
    return true;
}

/** No scenario: its timed commands, its name and its checks gone. */
static void scenario_none(world_t *w)
{
    world_schedule_clear(w);
    w->scn_active = false;
    w->scn_id[0] = '\0';
    w->scn_name[0] = '\0';
    w->scn_t0 = -1.0;
    sim_obstacles_set_checks(w, NULL, 0u);
}

void sim_scenario_clear(world_t *w)
{
    const bool was = w->scn_active;
    scenario_none(w);
    /* back to free flying: the vision computer as fitted (world_t.vis_auto) */
    if (was && w->vis_auto) (void)sim_command(w, "vision on");
}

bool sim_scenario_run(world_t *w, const scenario_t *s)
{
    int i;
    scenario_none(w);
    env_reset(w);
    drivetrain_set_load(&w->dt, DT_FUEL_DEFAULT_KG, false); /* full tanks unless "env fuel" */
    (void)sim_command(w, "fault clear");
    /* a scenario says itself whether the vision computer is on ("vision on" among its lines): off
       otherwise, as the scenario tests run it, also where it is on for free flying */
    if (w->vis_auto) (void)sim_command(w, "vision off");
    for (i = 0; i < s->n_env; i++) {
        if (strncmp(s->env[i], k_obs_word, strlen(k_obs_word)) == 0) {
            (void)sim_command(w, "obs clear"); /* a scenario with obstacles starts from none */
            break;
        }
    }
    for (i = 0; i < s->n_env; i++) {
        if (!sim_command(w, s->env[i])) {
            world_event(w, "WARN", "Scenario %s: bad line \"%s\"", s->id, s->env[i]);
        }
    }
    if (!world_start(w, &s->start)) {
        world_event(w, "WARN", "Scenario %s: start not trimmed", s->id);
    }
    sim_obstacles_set_checks(w, s->checks, (uint8_t)s->n_checks);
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

/* ---- Autopilot without the panel -------------------------------------------------------------- */

/**
 * Press a cockpit button with the collective lever in its hold detent: with the game controller
 * flying, its lever goes to the detent first and the button follows once the flight computers'
 * lever filter has settled (as "route engage" does); otherwise the button is pressed at once.
 */
static bool press_from_detent(world_t *w, const char *button)
{
    char cmd[CMD_LINE_MAX];
    snprintf(cmd, sizeof(cmd), "btn %s", button);
    if (pad_sim_active() && fabs(w->ck.coll - PAD_LEVER_DETENT) > SIM_MISSION_DETENT_TOL) {
        pad_sim_lever(w, PAD_LEVER_DETENT);
        return world_schedule(w, world_time(w) + SIM_MISSION_ENGAGE_DELAY_S, true, cmd);
    }
    return sim_command(w, cmd);
}

/** Set a selection to the present value and engage its mode when it is not ("ap hold"). */
static bool ap_hold(world_t *w, const msg_tlm_fcs_t *f, const char *what)
{
    char cmd[CMD_LINE_MAX];
    uint16_t bit;
    const char *button;
    if (strcmp(what, "alt") == 0) {
        snprintf(cmd, sizeof(cmd), "sel alt %.1f", (double)f->nav.alt);
        bit = (uint16_t)AP_ALT;
        button = "ap_alt";
    } else if (strcmp(what, "hdg") == 0) {
        snprintf(cmd, sizeof(cmd), "sel hdg %.1f", (double)f->nav.psi / PHYS_D2R);
        bit = (uint16_t)AP_HDG;
        button = "ap_hdg";
    } else if (strcmp(what, "spd") == 0) {
        snprintf(cmd, sizeof(cmd), "sel spd %.1f", (f->nav.vx > 0.0f) ? (double)f->nav.vx : 0.0);
        bit = (uint16_t)AP_SPD;
        button = "ap_spd";
    } else {
        return false;
    }
    if (!sim_command(w, cmd)) return false;
    return ((f->ap & bit) != 0u) ? true : press_from_detent(w, button);
}

/**
 * Autopilot without the panel (the controller's D-pad right, the image generator's menu):
 * `ap hold alt|hdg|spd` holds the present altitude, heading or speed (the selection is set to
 * the present value and the mode engaged); `ap next` engages the next mode of the list ALT, HDG,
 * SPD (while the forward-flight law flies), HOVER, AUTO LAND, then autopilot off; on the ground it
 * is AUTO T/O.
 * The flight computers decide whether a mode engages: a refusal comes back as a state note
 * (sim/advice.h).
 */
static bool cmd_ap(world_t *w, char **tok, int n)
{
    const sim_lane_t *SL = &w->lane[world_fcs_lane(w)];
    const msg_tlm_fcs_t *f = &SL->tlm.fcs;
    uint16_t ap;
    bool next = (n == CMD_WORDS_NOARG) && strcmp(tok[1], "next") == 0;
    bool hold = (n == CMD_WORDS_1ARG) && strcmp(tok[1], "hold") == 0;
    if (!next && !hold) return false;
    if (!SL->tlm_ok || SL->run != LP_RUNNING) {
        world_event(w, "REFUSED", "AUTOPILOT not available: the flight computers are not ready");
        return true;
    }
    ap = f->ap;
    if (hold) return ap_hold(w, f, tok[CMD_ARG1]);
    if ((ap & (uint16_t)AP_FMS) != 0u) {
        world_event(w, "REFUSED", "AUTOPILOT step not used: the MISSION is flying (autopilot off takes over)");
        return true;
    }
    if (w->heli.wow) return press_from_detent(w, "auto_to");
    if ((ap & (uint16_t)AP_AUTO_TO) != 0u) {
        world_event(w, "REFUSED", "AUTOPILOT step not used: AUTO T/O is climbing, wait for the hover");
        return true;
    }
    if ((ap & (uint16_t)AP_AUTO_LAND) != 0u) return sim_command(w, "btn ap_off");
    if ((ap & (uint16_t)AP_ALT) == 0u) return ap_hold(w, f, "alt");
    if ((ap & (uint16_t)AP_HDG) == 0u) return ap_hold(w, f, "hdg");
    if ((ap & (uint16_t)(AP_SPD | AP_HOVER)) == 0u && f->phase == (uint8_t)PH_FORWARD_FLIGHT) return ap_hold(w, f, "spd");
    if ((ap & (uint16_t)AP_HOVER) == 0u) return sim_command(w, "btn hover");
    return press_from_detent(w, "auto_land");
}

/* ---- Interpreter ------------------------------------------------------------------------------ */

bool sim_command(world_t *w, const char *text)
{
    char line[CMD_LINE_MAX];
    char *tok[CMD_TOKENS_MAX];
    int n;
    double a, b, c, d;
    snprintf(line, sizeof(line), "%s", text);
    n = scn_split(line, tok, CMD_TOKENS_MAX);
    if (n == 0) return false;

    if (strcmp(tok[0], "in") == 0) {
        if (n != CMD_IN_WORDS || !num(tok[CMD_IN_LON], &a) || !num(tok[CMD_IN_LAT], &b) || !num(tok[CMD_IN_COLL], &c) ||
            !num(tok[CMD_IN_PED], &d)) return false;
        w->ck.lon = clampd(a, -1, 1);
        w->ck.lat = clampd(b, -1, 1);
        w->ck.coll = clampd(c, 0, 1);
        w->ck.ped = clampd(d, -1, 1);
        return true;
    }
    if (strcmp(tok[0], "btn") == 0 && n == CMD_WORDS_NOARG) {
        int i = find(k_buttons, N_OF(k_buttons), tok[1]);
        if (i < 0) return false;
        world_button(w, 1u << i);
        return true;
    }
    if (strcmp(tok[0], "ap") == 0 && n >= CMD_WORDS_NOARG) {
        return cmd_ap(w, tok, n);
    }
    if (strcmp(tok[0], "sw") == 0 && n >= CMD_WORDS_1ARG) {
        const char *pos = tok[CMD_ARG1];
        if ((strcmp(tok[1], "eng1") == 0 || strcmp(tok[1], "eng2") == 0) && n == CMD_WORDS_1ARG) {
            int v = find(sim_sw_names, N_OF(sim_sw_names), pos);
            if (v < 0) return false;
            w->ck.eng_sw[tok[1][CMD_ENG_NAME_DIGIT] - '1'] = (uint8_t)v;
            world_event(w, "INFO", "Engine %c switch %s", tok[1][CMD_ENG_NAME_DIGIT], pos);
            return true;
        }
        if (strcmp(tok[1], "maint") == 0 && n == CMD_WORDS_1ARG) {
            if (strcmp(pos, "ON") != 0 && strcmp(pos, "OFF") != 0) return false;
            w->ck.maint_sw = strcmp(pos, "ON") == 0;
            world_event(w, "INFO", "Maintenance switch %s", pos);
            return true;
        }
        if (strcmp(tok[1], "rbrk") == 0 && n == CMD_WORDS_1ARG) {
            if (strcmp(pos, "ON") != 0 && strcmp(pos, "OFF") != 0) return false;
            w->ck.rbrk = strcmp(pos, "ON") == 0;
            world_event(w, "INFO", "Rotor brake %s (NR %.0f %%)", w->ck.rbrk ? "applied" : "released",
                        heli_nr(&w->heli));
            return true;
        }
        if (strcmp(tok[1], "law") == 0 && n == CMD_WORDS_1ARG) {
            if (strcmp(pos, "AUTO") != 0 && strcmp(pos, "DIRECT") != 0) return false;
            w->ck.direct_sw = strcmp(pos, "DIRECT") == 0;
            world_event(w, w->ck.direct_sw ? "WARN" : "INFO", "Pilot law selection %s", pos);
            return true;
        }
        if (strcmp(tok[1], "lane") == 0 && n == CMD_WORDS_2ARG && lane_of(tok[CMD_ARG1]) >= 0) {
            if (strcmp(tok[CMD_ARG2], "ON") != 0 && strcmp(tok[CMD_ARG2], "OFF") != 0) return false;
            world_lane_power(w, (uint8_t)lane_of(tok[CMD_ARG1]), strcmp(tok[CMD_ARG2], "ON") == 0);
            return true;
        }
        return false;
    }
    if (strcmp(tok[0], "sel") == 0 && n >= CMD_WORDS_1ARG) {
        if (strcmp(tok[1], "hdg") == 0 && n == CMD_WORDS_1ARG && num(tok[CMD_ARG1], &a)) {
            w->ck.sel_hdg_deg = fmod(fmod(a, CMD_TURN_DEG) + CMD_TURN_DEG, CMD_TURN_DEG);
            return true;
        }
        if (strcmp(tok[1], "alt") == 0 && n == CMD_WORDS_1ARG && num(tok[CMD_ARG1], &a)) {
            w->ck.sel_alt = clampd(a, CMD_SEL_ALT_MIN_M, CMD_SEL_ALT_MAX_M);
            return true;
        }
        if (strcmp(tok[1], "spd") == 0 && n == CMD_WORDS_1ARG && num(tok[CMD_ARG1], &a)) {
            w->ck.sel_spd = clampd(a, 0.0, CMD_SEL_SPD_MAX_MPS);
            return true;
        }
        if (strcmp(tok[1], "wp") == 0 && n == CMD_WORDS_2ARG && num(tok[CMD_ARG1], &a) && num(tok[CMD_ARG2], &b)) {
            w->ck.wp_n = a;
            w->ck.wp_e = b;
            return true;
        }
        return false;
    }
    if (strcmp(tok[0], "fault") == 0) {
        return cmd_fault(w, tok, n);
    }
    if (strcmp(tok[0], "elec") == 0 && n >= CMD_WORDS_NOARG) {
        return elec_command(w, tok, n, 0);
    }
    if (strcmp(tok[0], "bcu") == 0 && n >= CMD_WORDS_NOARG) {
        return bcu_host_command(w, tok, n, 0);
    }
    if (strcmp(tok[0], "mon") == 0 && n >= CMD_WORDS_NOARG) {
        return mon_host_command(w, tok, n, 0);
    }
    if (strcmp(tok[0], "ecu") == 0 && n >= CMD_WORDS_NOARG) {
        return ecu_host_command(w, tok, n, 0);
    }
    if (strcmp(tok[0], "route") == 0) {
        return sim_mission_command(w, tok, n);
    }
    if (strcmp(tok[0], "terrain") == 0) {
        return cmd_terrain(w, tok, n);
    }
    if (strcmp(tok[0], "obs") == 0) {
        return sim_obstacles_command(w, tok, n);
    }
    if (strcmp(tok[0], "cam") == 0 && n >= CMD_WORDS_NOARG) {
        return sim_camera_command(w, tok, n);
    }
    if (strcmp(tok[0], "vision") == 0 && n >= CMD_WORDS_NOARG) {
        return sim_vision_command(w, tok, n);
    }
    if (strcmp(tok[0], "lidar") == 0 && n >= CMD_WORDS_NOARG) {
        return sim_lidar_command(w, tok, n);
    }
    if (strcmp(tok[0], "env") == 0) {
        return cmd_env(w, tok, n);
    }
    if (strcmp(tok[0], "noise") == 0) {
        if (n == CMD_WORDS_NOARG && strcmp(tok[1], "seed") != 0) {
            if (!sensors_set_level(w, tok[1])) return false;
            world_event(w, "INFO", "Sensor noise %s", tok[1]);
            return true;
        }
        if (n == CMD_WORDS_1ARG && strcmp(tok[1], "seed") == 0 && num(tok[CMD_ARG1], &a) && a >= 0.0 &&
            a <= (double)UINT32_MAX) {
            sensors_set_seed(w, (uint32_t)a);
            world_event(w, "INFO", "Sensor noise seed %u (takes effect at the next start)", (unsigned)a);
            return true;
        }
        if (n == CMD_WORDS_1ARG && num(tok[CMD_ARG1], &a) && sensors_set_scale(w, tok[1], a)) {
            world_event(w, "INFO", "Sensor noise %s x%g", tok[1], a);
            return true;
        }
        return false;
    }
    if (strcmp(tok[0], "bus") == 0) {
        return buses_command(w, tok, n);
    }
    if (strcmp(tok[0], "geo") == 0 && n >= CMD_WORDS_NOARG) {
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
    if (strcmp(tok[0], "scn") == 0 && n >= CMD_WORDS_NOARG) {
        if (strcmp(tok[1], "run") == 0 && n == CMD_WORDS_1ARG) {
            const scenario_t *s = scn_find(tok[CMD_ARG1]);
            return (s != NULL) && sim_scenario_run(w, s);
        }
        if (strcmp(tok[1], "stop") == 0 && n == CMD_WORDS_NOARG) {
            sim_scenario_clear(w);
            world_event(w, "INFO", "Scenario stopped; timed commands cleared");
            return true;
        }
        return false;
    }
    return false;
}
