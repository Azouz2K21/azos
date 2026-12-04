/**
 * @file pad_params.c
 * @brief Tables of the native game controller: rumble patterns of the failures and events,
 *        lightbar colours and setting names. Levels are 0..1 of each motor; durations in s.
 *
 * The patterns are distinct in rhythm so that a pilot tells them apart without looking:
 * flame-out = bang then a swing (yaw kick) and a fading whine (spool-down); tail rotor drive =
 * double bang then a buzz; hydraulics = two soft thuds then a faint buzz; servo jam = sharp
 * double knock; light-off = soft thump. Model choices, not measured data.
 */
#include "pad.h"

static const pad_step_t k_flameout[] = {
    { 0.08, 0.90, 0.60 }, { 0.06, 0.00, 0.00 }, { 0.25, 0.60, 0.20 }, { 0.40, 0.15, 0.35 }, { 0.30, 0.05, 0.15 },
};
static const pad_step_t k_tr_drive[] = {
    { 0.10, 1.00, 1.00 }, { 0.05, 0.30, 0.00 }, { 0.15, 0.80, 0.90 }, { 0.50, 0.20, 0.60 }, { 0.40, 0.10, 0.30 },
};
static const pad_step_t k_hyd[] = {
    { 0.06, 0.55, 0.00 }, { 0.12, 0.00, 0.00 }, { 0.06, 0.55, 0.00 }, { 0.40, 0.00, 0.18 },
};
static const pad_step_t k_jam[] = {
    { 0.04, 0.30, 1.00 }, { 0.06, 0.60, 0.00 }, { 0.15, 0.00, 0.00 }, { 0.04, 0.30, 0.80 },
};
static const pad_step_t k_lightoff[] = {
    { 0.15, 0.35, 0.10 }, { 0.30, 0.10, 0.20 },
};
static const pad_step_t k_hard_landing[] = {
    { 0.12, 1.00, 0.70 }, { 0.08, 0.20, 0.10 }, { 0.10, 0.70, 0.30 },
};
static const pad_step_t k_crash[] = {
    { 0.50, 1.00, 1.00 }, { 0.30, 0.50, 0.50 },
};
/* `pad test`: low motor, pause, high motor (0.9 s in all). */
static const pad_step_t k_test[] = {
    { 0.40, 0.50, 0.00 }, { 0.10, 0.00, 0.00 }, { 0.40, 0.00, 0.50 },
};

#define N_OF(a) ((int)(sizeof(a) / sizeof((a)[0])))

const pad_pattern_def_t pad_patterns[PAD_PAT_COUNT] = {
    [PAD_PAT_FLAMEOUT] = { "engine flame-out", k_flameout, N_OF(k_flameout) },
    [PAD_PAT_TR_DRIVE] = { "tail rotor drive", k_tr_drive, N_OF(k_tr_drive) },
    [PAD_PAT_HYD] = { "hydraulic failure", k_hyd, N_OF(k_hyd) },
    [PAD_PAT_JAM] = { "servo jam", k_jam, N_OF(k_jam) },
    [PAD_PAT_LIGHTOFF] = { "light-off", k_lightoff, N_OF(k_lightoff) },
    [PAD_PAT_HARD_LANDING] = { "hard landing", k_hard_landing, N_OF(k_hard_landing) },
    [PAD_PAT_CRASH] = { "crash", k_crash, N_OF(k_crash) },
    [PAD_PAT_TEST] = { "test", k_test, N_OF(k_test) },
};

/* Lightbar: calm (default, settings can change it), amber caution, red warning and its dim phase,
 * and the colour left on exit (SDL's player 1 colour). */
const uint8_t pad_colours[PAD_COL_COUNT][PAD_RGB] = {
    [PAD_COL_CALM] = { 0, 48, 64 },
    [PAD_COL_CAUTION] = { 255, 140, 0 },
    [PAD_COL_WARNING] = { 255, 0, 0 },
    [PAD_COL_WARNING_DIM] = { 40, 0, 0 },
    [PAD_COL_EXIT] = { 0, 0, 64 },
};

const char *const pad_fx_names[PAD_FX_COUNT] = {
    [PAD_FX_SEAT] = "seat", [PAD_FX_ROTOR] = "rotor", [PAD_FX_DRIVE] = "drive", [PAD_FX_ETL] = "etl",
    [PAD_FX_VRS] = "vrs", [PAD_FX_STALL] = "stall", [PAD_FX_TURB] = "turb", [PAD_FX_ENGINE] = "engine",
    [PAD_FX_GROUND] = "ground", [PAD_FX_FAIL] = "failures", [PAD_FX_STOP] = "soft_stop",
    [PAD_FX_DETENT] = "detent", [PAD_FX_SHAKER] = "shaker",
};

const char *const pad_out_names[PAD_OUT_COUNT] = {
    [PAD_OUT_TRIGGERS] = "triggers", [PAD_OUT_LIGHTBAR] = "lightbar", [PAD_OUT_PLAYER] = "player_leds",
    [PAD_OUT_MUTE] = "mute_led",
};

const char *const pad_coll_names[PAD_COLL_COUNT] = { [PAD_COLL_STICK] = "stick", [PAD_COLL_R2] = "r2" };

const char *const pad_button_names[PAD_BTN_COUNT] = {
    [PAD_BTN_CROSS] = "cross", [PAD_BTN_CIRCLE] = "circle", [PAD_BTN_SQUARE] = "square",
    [PAD_BTN_TRIANGLE] = "triangle", [PAD_BTN_L1] = "l1", [PAD_BTN_R1] = "r1", [PAD_BTN_L2] = "l2",
    [PAD_BTN_R2] = "r2", [PAD_BTN_SHARE] = "share", [PAD_BTN_OPTIONS] = "options", [PAD_BTN_L3] = "l3",
    [PAD_BTN_R3] = "r3", [PAD_BTN_UP] = "up", [PAD_BTN_DOWN] = "down", [PAD_BTN_LEFT] = "left",
    [PAD_BTN_RIGHT] = "right", [PAD_BTN_PS] = "ps", [PAD_BTN_TOUCHPAD] = "touchpad",
};

const char *const pad_axis_names[PAD_AX_COUNT] = {
    [PAD_AX_LX] = "lx", [PAD_AX_LY] = "ly", [PAD_AX_RX] = "rx", [PAD_AX_RY] = "ry", [PAD_AX_L2] = "l2", [PAD_AX_R2] = "r2",
};
