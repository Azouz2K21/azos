/**
 * @file pad_native.c
 * @brief Controller backend of the simulator. Built with SDL3 (zlib licence, third_party/SDL3,
 *        tools/get_sdl3.sh) when AZOS_HAVE_SDL is defined; otherwise a stub that finds no
 *        controller, so that the simulator, the tests and CI build without SDL.
 *
 * With SDL the controller is read without a window and in the background
 * (SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS), polled by the simulator loop at PAD_POLL_HZ. On
 * close and on exit the rumble is stopped, the trigger effects are switched off and the lights
 * are reset, so that nothing stays set on the controller.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "pad.h"

#ifdef AZOS_HAVE_SDL

#include <SDL3/SDL.h>

/** SDL gamepad buttons and their standard-mapping index (L2 and R2 come from the trigger axes). */
static const struct {
    SDL_GamepadButton sdl;
    int btn;
} k_buttons[] = {
    { SDL_GAMEPAD_BUTTON_SOUTH, PAD_BTN_CROSS },         { SDL_GAMEPAD_BUTTON_EAST, PAD_BTN_CIRCLE },
    { SDL_GAMEPAD_BUTTON_WEST, PAD_BTN_SQUARE },         { SDL_GAMEPAD_BUTTON_NORTH, PAD_BTN_TRIANGLE },
    { SDL_GAMEPAD_BUTTON_LEFT_SHOULDER, PAD_BTN_L1 },    { SDL_GAMEPAD_BUTTON_RIGHT_SHOULDER, PAD_BTN_R1 },
    { SDL_GAMEPAD_BUTTON_BACK, PAD_BTN_SHARE },          { SDL_GAMEPAD_BUTTON_START, PAD_BTN_OPTIONS },
    { SDL_GAMEPAD_BUTTON_LEFT_STICK, PAD_BTN_L3 },       { SDL_GAMEPAD_BUTTON_RIGHT_STICK, PAD_BTN_R3 },
    { SDL_GAMEPAD_BUTTON_DPAD_UP, PAD_BTN_UP },          { SDL_GAMEPAD_BUTTON_DPAD_DOWN, PAD_BTN_DOWN },
    { SDL_GAMEPAD_BUTTON_DPAD_LEFT, PAD_BTN_LEFT },      { SDL_GAMEPAD_BUTTON_DPAD_RIGHT, PAD_BTN_RIGHT },
    { SDL_GAMEPAD_BUTTON_GUIDE, PAD_BTN_PS },            { SDL_GAMEPAD_BUTTON_TOUCHPAD, PAD_BTN_TOUCHPAD },
};

/** SDL gamepad axes in pad_raw_t order. */
static const SDL_GamepadAxis k_axes[PAD_AX_COUNT] = {
    [PAD_AX_LX] = SDL_GAMEPAD_AXIS_LEFTX,          [PAD_AX_LY] = SDL_GAMEPAD_AXIS_LEFTY,
    [PAD_AX_RX] = SDL_GAMEPAD_AXIS_RIGHTX,         [PAD_AX_RY] = SDL_GAMEPAD_AXIS_RIGHTY,
    [PAD_AX_L2] = SDL_GAMEPAD_AXIS_LEFT_TRIGGER,   [PAD_AX_R2] = SDL_GAMEPAD_AXIS_RIGHT_TRIGGER,
};

static bool g_init;
static SDL_Gamepad *g_pad;
static pad_open_t g_info;
static char g_err[PAD_ERR_LEN];

static void fail(const char *what)
{
    snprintf(g_err, sizeof(g_err), "%s: %s", what, SDL_GetError());
}

static const char *type_name(SDL_GamepadType t)
{
    switch (t) {
    case SDL_GAMEPAD_TYPE_PS5: return "PS5";
    case SDL_GAMEPAD_TYPE_PS4: return "PS4";
    case SDL_GAMEPAD_TYPE_PS3: return "PS3";
    case SDL_GAMEPAD_TYPE_XBOX360:
    case SDL_GAMEPAD_TYPE_XBOXONE: return "XBOX";
    case SDL_GAMEPAD_TYPE_NINTENDO_SWITCH_PRO:
    case SDL_GAMEPAD_TYPE_NINTENDO_SWITCH_JOYCON_LEFT:
    case SDL_GAMEPAD_TYPE_NINTENDO_SWITCH_JOYCON_RIGHT:
    case SDL_GAMEPAD_TYPE_NINTENDO_SWITCH_JOYCON_PAIR: return "SWITCH";
    default: return "GAMEPAD";
    }
}

const char *pad_native_backend(void)
{
    return "sdl";
}

bool pad_native_init(char *err, size_t n)
{
    if (g_init) {
        return true;
    }
    /* Ctrl+C stays with the simulator; input with any window in front; no report-mode change on
     * Bluetooth PlayStation controllers until an effect is used; player LEDs are ours. */
    SDL_SetHint(SDL_HINT_NO_SIGNAL_HANDLERS, "1");
    SDL_SetHint(SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS, "1");
    SDL_SetHint(SDL_HINT_JOYSTICK_ENHANCED_REPORTS, "auto");
    SDL_SetHint(SDL_HINT_JOYSTICK_HIDAPI_PS5_PLAYER_LED, "0");
    SDL_SetHint(SDL_HINT_JOYSTICK_THREAD, "1");
    if (!SDL_Init(SDL_INIT_GAMEPAD)) {
        snprintf(err, n, "SDL_Init: %s", SDL_GetError());
        return false;
    }
    g_init = true;
    return true;
}

int pad_native_list(pad_dev_t *out, int max)
{
    int count = 0;
    int k = 0;
    int i;
    SDL_JoystickID *ids;
    if (!g_init) {
        return 0;
    }
    SDL_UpdateGamepads();
    ids = SDL_GetGamepads(&count);
    if (ids == NULL) {
        fail("SDL_GetGamepads");
        return 0;
    }
    for (i = 0; i < count && k < max; i++) {
        const char *name = SDL_GetGamepadNameForID(ids[i]);
        out[k].id = (uint32_t)ids[i];
        snprintf(out[k].name, sizeof(out[k].name), "%s", name != NULL ? name : "controller");
        snprintf(out[k].type, sizeof(out[k].type), "%s", type_name(SDL_GetGamepadTypeForID(ids[i])));
        k++;
    }
    SDL_free(ids);
    return k;
}

/** Stop the rumble, switch the trigger effects off and reset the lights of the open controller. */
static void reset_outputs(void)
{
    if (g_pad == NULL) {
        return;
    }
    if (g_info.rumble) {
        (void)SDL_RumbleGamepad(g_pad, 0, 0, 0);
    }
    if (g_info.trig_rumble) {
        (void)SDL_RumbleGamepadTriggers(g_pad, 0, 0, 0);
    }
    if (g_info.ds5) {
        pad_trig_t off[PAD_TRIGGERS];
        uint8_t pkt[PAD_DS5_SIZE];
        pad_trig_off(&off[0]);
        pad_trig_off(&off[PAD_RIGHT]);
        pad_ds5_packet(pkt, off, 0u, false);
        (void)SDL_SendGamepadEffect(g_pad, pkt, PAD_DS5_SIZE);
    }
    if (g_info.rgb) {
        const uint8_t *c = pad_colours[PAD_COL_EXIT];
        (void)SDL_SetGamepadLED(g_pad, c[0], c[1], c[PAD_RGB - 1]);
    }
}

void pad_native_close(void)
{
    if (g_pad != NULL) {
        reset_outputs();
        SDL_CloseGamepad(g_pad);
        g_pad = NULL;
    }
    memset(&g_info, 0, sizeof(g_info));
}

bool pad_native_open(uint32_t id, pad_open_t *info, char *err, size_t n)
{
    SDL_PropertiesID props;
    SDL_JoystickConnectionState cs;
    const char *name;
    pad_native_close();
    if (!g_init) {
        snprintf(err, n, "SDL not started");
        return false;
    }
    g_pad = SDL_OpenGamepad((SDL_JoystickID)id);
    if (g_pad == NULL) {
        snprintf(err, n, "SDL_OpenGamepad: %s", SDL_GetError());
        return false;
    }
    memset(&g_info, 0, sizeof(g_info));
    g_info.open = true;
    g_info.dev.id = id;
    name = SDL_GetGamepadName(g_pad);
    snprintf(g_info.dev.name, sizeof(g_info.dev.name), "%s", name != NULL ? name : "controller");
    snprintf(g_info.dev.type, sizeof(g_info.dev.type), "%s", type_name(SDL_GetGamepadType(g_pad)));
    props = SDL_GetGamepadProperties(g_pad);
    g_info.rumble = SDL_GetBooleanProperty(props, SDL_PROP_GAMEPAD_CAP_RUMBLE_BOOLEAN, false);
    g_info.rgb = SDL_GetBooleanProperty(props, SDL_PROP_GAMEPAD_CAP_RGB_LED_BOOLEAN, false);
    g_info.player = SDL_GetBooleanProperty(props, SDL_PROP_GAMEPAD_CAP_PLAYER_LED_BOOLEAN, false);
    g_info.trig_rumble = SDL_GetBooleanProperty(props, SDL_PROP_GAMEPAD_CAP_TRIGGER_RUMBLE_BOOLEAN, false);
    g_info.ds5 = (SDL_GetGamepadType(g_pad) == SDL_GAMEPAD_TYPE_PS5);
    cs = SDL_GetGamepadConnectionState(g_pad);
    snprintf(g_info.conn, sizeof(g_info.conn), "%s",
             cs == SDL_JOYSTICK_CONNECTION_WIRED ? "usb" : (cs == SDL_JOYSTICK_CONNECTION_WIRELESS ? "bluetooth" : "unknown"));
    if (info != NULL) {
        *info = g_info;
    }
    return true;
}

int pad_native_poll(pad_raw_t *raw)
{
    SDL_Event e;
    int ev = PAD_EV_NONE;
    int i;
    if (!g_init) {
        return PAD_EV_NONE;
    }
    while (SDL_PollEvent(&e)) {
        if (e.type == SDL_EVENT_GAMEPAD_REMOVED) {
            if (g_pad != NULL && (uint32_t)e.gdevice.which == g_info.dev.id) {
                SDL_CloseGamepad(g_pad); /* gone: nothing to reset */
                g_pad = NULL;
                memset(&g_info, 0, sizeof(g_info));
                ev = PAD_EV_LOST;
            } else if (ev == PAD_EV_NONE) {
                ev = PAD_EV_REMOVED;
            }
        } else if (e.type == SDL_EVENT_GAMEPAD_ADDED) {
            if (ev != PAD_EV_LOST) {
                ev = PAD_EV_ADDED;
            }
        }
    }
    if (g_pad != NULL && raw != NULL) {
        memset(raw, 0, sizeof(*raw));
        for (i = 0; i < PAD_AX_COUNT; i++) {
            double v = (double)SDL_GetGamepadAxis(g_pad, k_axes[i]) / PAD_SDL_AXIS_MAX;
            raw->ax[i] = v < -1.0 ? -1.0 : (v > 1.0 ? 1.0 : v);
        }
        for (i = 0; i < (int)(sizeof(k_buttons) / sizeof(k_buttons[0])); i++) {
            if (SDL_GetGamepadButton(g_pad, k_buttons[i].sdl)) {
                raw->buttons |= 1u << (unsigned)k_buttons[i].btn;
            }
        }
        if (raw->ax[PAD_AX_L2] > PAD_TRIG_PRESSED) {
            raw->buttons |= 1u << (unsigned)PAD_BTN_L2;
        }
        if (raw->ax[PAD_AX_R2] > PAD_TRIG_PRESSED) {
            raw->buttons |= 1u << (unsigned)PAD_BTN_R2;
        }
    }
    return ev;
}

static Uint16 level16(double v)
{
    double x = v < 0.0 ? 0.0 : (v > 1.0 ? 1.0 : v);
    return (Uint16)lround(x * PAD_SDL_RUMBLE_MAX);
}

bool pad_native_rumble(double lo, double hi, uint32_t ms)
{
    if (g_pad == NULL || !g_info.rumble) {
        return false;
    }
    if (!SDL_RumbleGamepad(g_pad, level16(lo), level16(hi), ms)) {
        fail("rumble");
        return false;
    }
    return true;
}

bool pad_native_trigger_rumble(double l, double r, uint32_t ms)
{
    if (g_pad == NULL || !g_info.trig_rumble) {
        return false;
    }
    if (!SDL_RumbleGamepadTriggers(g_pad, level16(l), level16(r), ms)) {
        fail("trigger rumble");
        return false;
    }
    return true;
}

bool pad_native_lightbar(const uint8_t rgb[PAD_RGB])
{
    if (g_pad == NULL || !g_info.rgb) {
        return false;
    }
    if (!SDL_SetGamepadLED(g_pad, rgb[0], rgb[1], rgb[PAD_RGB - 1])) {
        fail("lightbar");
        return false;
    }
    return true;
}

bool pad_native_effect(const uint8_t pkt[PAD_DS5_SIZE])
{
    if (g_pad == NULL || !g_info.ds5) {
        return false;
    }
    if (!SDL_SendGamepadEffect(g_pad, pkt, PAD_DS5_SIZE)) {
        fail("trigger/LED effect");
        return false;
    }
    return true;
}

void pad_native_shutdown(void)
{
    pad_native_close();
    if (g_init) {
        SDL_Quit();
        g_init = false;
    }
}

const char *pad_native_error(void)
{
    return g_err;
}

void pad_native_settle(uint32_t ms)
{
    Uint64 end = SDL_GetTicks() + ms;
    if (!g_init) {
        return;
    }
    while (SDL_GetTicks() < end) {
        SDL_PumpEvents();
        SDL_Delay(1u);
    }
}

#else /* no SDL: stub */

const char *pad_native_backend(void)
{
    return "none";
}

bool pad_native_init(char *err, size_t n)
{
    snprintf(err, n, "built without SDL3 (sh tools/get_sdl3.sh, then make)");
    return false;
}

void pad_native_shutdown(void)
{
}

int pad_native_list(pad_dev_t *out, int max)
{
    (void)out;
    (void)max;
    return 0;
}

bool pad_native_open(uint32_t id, pad_open_t *info, char *err, size_t n)
{
    (void)id;
    if (info != NULL) {
        memset(info, 0, sizeof(*info));
    }
    snprintf(err, n, "built without SDL3");
    return false;
}

void pad_native_close(void)
{
}

int pad_native_poll(pad_raw_t *raw)
{
    (void)raw;
    return PAD_EV_NONE;
}

bool pad_native_rumble(double lo, double hi, uint32_t ms)
{
    (void)lo;
    (void)hi;
    (void)ms;
    return false;
}

bool pad_native_trigger_rumble(double l, double r, uint32_t ms)
{
    (void)l;
    (void)r;
    (void)ms;
    return false;
}

bool pad_native_lightbar(const uint8_t rgb[PAD_RGB])
{
    (void)rgb;
    return false;
}

bool pad_native_effect(const uint8_t pkt[PAD_DS5_SIZE])
{
    (void)pkt;
    return false;
}

const char *pad_native_error(void)
{
    return "built without SDL3";
}

void pad_native_settle(uint32_t ms)
{
    (void)ms;
}

#endif
