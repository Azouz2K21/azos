/**
 * @file pad_params.h
 * @brief Parameters of the native game controller (sim/pad_*.c): the inceptor mapping shared with
 *        the ground station (groundstation/js/input.js, docs/controller.md), the feedback model
 *        and the DualSense output formats. Units and sources are given for each value.
 *
 * The mapping constants must stay equal to the ones of input.js; tests/unit/test_pad.c reads
 * input.js and checks them.
 */
#ifndef SIM_PAD_PARAMS_H
#define SIM_PAD_PARAMS_H

#include <stdint.h>

/* ---- Inceptor mapping (same values as groundstation/js/input.js) ------------------------------- */

/** Stick dead zone, fraction of travel (input.js DEAD). */
#define PAD_DEAD 0.12
/** Trigger dead zone, fraction of travel (input.js TRIG_DEAD). */
#define PAD_TRIG_DEAD 0.05
/** Stick and pedal gain with L1 held (input.js FINE). */
#define PAD_FINE 0.35
/** Collective lever travel per second at full right-stick deflection, 1/s (input.js COLL_RATE_PAD). */
#define PAD_COLL_RATE 0.5
/** Axis movement from its resting position that gives the controller control (input.js). */
#define PAD_TAKEOVER 0.25
/** D-pad down hold time before the engine switches step down, s (input.js ENG_DOWN_HOLD_MS). */
#define PAD_ENG_DOWN_HOLD_S 1.0
/** Collective lever position of the hold detent, 0..1 (input.js TRIANGLE; FCS_LEVER_DETENT_POS). */
#define PAD_LEVER_DETENT 0.5
/** Trigger travel above which L2 / R2 count as pressed buttons (Gamepad API threshold, Chrome). */
#define PAD_TRIG_PRESSED 0.12
/** Weight on wheels above which the aircraft counts as on the ground (input.js sim.wow >= 0.5). */
#define PAD_WOW_GROUND 0.5

/* ---- Lever feel with the collective on the right stick (rate lever) ------------------------- */

/** Lever rate kept while pushing up beyond the soft stop, fraction (soft stop, HLR-FCS-191). */
#define PAD_STOP_RATE_FACTOR 0.25
/** Lever travel beyond the soft stop at which the push cue is at full level, 0..1. */
#define PAD_STOP_PUSH_RANGE 0.05
/** Half-width of the detent band on the lever, 0..1 (FCS_LEVER_DETENT 0.05 / 2). */
#define PAD_DETENT_BAND 0.025
/** Lever rate kept inside the detent band, fraction (a notch the lever slows through). */
#define PAD_DETENT_RATE_FACTOR 0.3

/* ---- Native polling ------------------------------------------------------------------------- */

/** Controller poll rate, Hz (brief: 100 to 250 Hz). */
#define PAD_POLL_HZ 200.0
/** Feedback computation rate, Hz. */
#define PAD_FEEDBACK_HZ 100.0
/** Rumble update rate, Hz (DualSense output reports; one report every 20 ms). */
#define PAD_RUMBLE_HZ 50.0
/** Duration of each rumble command, ms (kept running between updates, stops if the simulator stalls). */
#define PAD_RUMBLE_MS 200u
/** Rumble level change that is sent at once, 0..1. */
#define PAD_RUMBLE_EPS 0.01
/** Ground station "pad" message rate, Hz. */
#define PAD_MSG_HZ 30.0
/** Largest step of the feedback model, s (after a pause or a stall). */
#define PAD_DT_MAX 0.1
/** Raw axis scale of SDL (Sint16 full scale). */
#define PAD_SDL_AXIS_MAX 32767.0
/** Rumble scale of SDL (Uint16 full scale). */
#define PAD_SDL_RUMBLE_MAX 65535.0
/** Test pulse: duration, ms (safety: under 1 s). */
#define PAD_PULSE_MS 300u
/** Test pulse: low and high motor level, 0..1 (mild). */
#define PAD_PULSE_LEVEL 0.25
/** Probe: time for the backend to find the controllers, ms. */
#define PAD_PROBE_SETTLE_MS 600u
/** Probe: time after the pulse before the reset, ms. */
#define PAD_PROBE_TAIL_MS 100u
/** `pad test`: duration of the demonstration (rumble pattern, trigger resistance, lightbar), s. */
#define PAD_TEST_S 1.5
/** `pad test`: trigger resistance (1..8). */
#define PAD_TEST_TRIG_STRENGTH 6
/** Length of the ground station "pad" message, bytes. */
#define PAD_MSG_LEN 4096
/** Words read by `pad <sub> <arg>` (sub and one argument). */
#define PAD_CMD_WORDS_1 2
/** Words read by `pad <sub> <arg1> <arg2>`. */
#define PAD_CMD_WORDS_2 3
/** Most controllers listed. */
#define PAD_MAX_DEVS 8
/** Length of a controller name. */
#define PAD_NAME_LEN 64
/** Length of a short text (type, connection, effect description). */
#define PAD_TEXT_LEN 24
/** Length of an error text. */
#define PAD_ERR_LEN 160

/* ---- Sizes ---------------------------------------------------------------------------------- */

/** Vector components (x, y, z). */
#define PAD_VEC 3
/** Index of the z (down) component. */
#define PAD_Z 2
/** Engines. */
#define PAD_ENGINES 2
/** Hydraulic systems. */
#define PAD_HYD 2
/** Flight control lanes. */
#define PAD_LANES 3
/** Triggers (left, right). */
#define PAD_TRIGGERS 2
/** Index of the right trigger. */
#define PAD_RIGHT 1
/** Filtered noise signals of the buffet. */
#define PAD_NOISES 2
/** Concurrent rumble patterns. */
#define PAD_PAT_SLOTS 4

/* ---- Aircraft data for the feedback model (sim/heli.c) ------------------------------------- */

/** Standard gravity, m/s^2. */
#define PAD_G 9.80665
/** Main rotor radius, m (heli.c R_MR). */
#define PAD_ROTOR_R 5.1
/** Main rotor solidity (heli.c SIGMA). */
#define PAD_ROTOR_SIGMA 0.075
/** Main rotor speed at 100 %, rad/s (heli.c OMEGA0). */
#define PAD_OMEGA0 41.5
/** Main rotor blades (N/rev = 4/rev, about 26 Hz). */
#define PAD_BLADES 4.0
/** Sea-level air density, kg/m^3 (ISA). */
#define PAD_RHO0 1.225
/** Hover induced velocity, m/s (momentum theory at 2700 kg, sea level). */
#define PAD_VH 11.5
/** Two pi. */
#define PAD_TWO_PI 6.283185307179586
/** Percent per unit. */
#define PAD_PCT 100.0

/* ---- Feedback model ------------------------------------------------------------------------- */

/** Seat vibration: high-pass corner of the accelerations, Hz (removes the steady 1 g and trim). */
#define PAD_SEAT_HP_HZ 0.5
/** Seat vibration: low motor level per m/s^2 of high-passed vertical acceleration. */
#define PAD_SEAT_K_VERT 0.18
/** Seat vibration: high motor level per m/s^2 of high-passed lateral acceleration. */
#define PAD_SEAT_K_LAT 0.12
/** Seat vibration: envelope decay time constant, s. */
#define PAD_SEAT_TAU 0.08

/** Own drive-train estimate: 1/rev vibration at rest, in/s (same order as the HUMS model). */
#define PAD_VIB_1R_BASE 0.08
/** Own estimate: 1/rev growth at PAD_VIB_V_REF, in/s. */
#define PAD_VIB_1R_SPEED 0.05
/** Own estimate: N/rev vibration at rest, in/s. */
#define PAD_VIB_NR_BASE 0.15
/** Own estimate: N/rev growth at PAD_VIB_V_REF and 1 g, in/s. */
#define PAD_VIB_NR_SPEED 0.35
/** Own estimate: reference airspeed of the growth terms, m/s. */
#define PAD_VIB_V_REF 70.0
/** Own estimate: largest airspeed ratio used. */
#define PAD_VIB_V_MAX 1.5
/** Milliseconds per second. */
#define PAD_MS_PER_S 1000.0
/** Own estimate: tail drive vibration, in/s. */
#define PAD_VIB_TR_BASE 0.1
/** Motor level per in/s of 1/rev vibration (low motor, modulated at 1/rev). */
#define PAD_K_1R 0.6
/** Motor level per in/s of N/rev vibration (high motor). */
#define PAD_K_NR 0.35
/** Motor level per in/s of tail drive vibration (high motor). */
#define PAD_K_TR 0.3

/** Translational lift shudder: centre airspeed, m/s (brief: 8 to 15 m/s). */
#define PAD_ETL_V 11.5
/** Translational lift shudder: half-width, m/s. */
#define PAD_ETL_HALF 3.5
/** Translational lift shudder: peak low motor level. */
#define PAD_ETL_LEVEL 0.35

/** Vortex ring buffet: descent onset, fraction of PAD_VH (0.35 vh, 4 m/s). */
#define PAD_VRS_ONSET 0.35
/** Vortex ring buffet: full descent, fraction of PAD_VH (0.75 vh). */
#define PAD_VRS_FULL 0.75
/** Vortex ring buffet: airspeed below which it is full, fraction of PAD_VH. */
#define PAD_VRS_SPD_FULL 0.3
/** Vortex ring buffet: airspeed above which there is none, fraction of PAD_VH. */
#define PAD_VRS_SPD_CLEAR 0.9
/** Vortex ring buffet: peak level (both motors, random). */
#define PAD_VRS_LEVEL 0.8
/** Buffet noise filter time constant, s (aperiodic thumping, about 3 Hz). */
#define PAD_BUFFET_TAU 0.05

/** Retreating blade stall: blade loading limit CT/sigma at zero advance ratio (McHugh boundary, simplified). */
#define PAD_STALL_CT0 0.13
/** Retreating blade stall: limit reduction per unit advance ratio. */
#define PAD_STALL_CT_MU 0.15
/** Retreating blade stall: advance ratio below which there is none. */
#define PAD_STALL_MU_MIN 0.2
/** Retreating blade stall: onset, fraction of the limit. */
#define PAD_STALL_ONSET 0.9
/** Retreating blade stall: full, fraction of the limit. */
#define PAD_STALL_FULL 1.1
/** Retreating blade stall: peak level. */
#define PAD_STALL_LEVEL 0.8

/** Turbulence: high motor level per m/s^2 of change of the turbulence and gust velocity. */
#define PAD_TURB_K 0.06

/** Engine start: high motor whine at idle N1. */
#define PAD_ENG_WHINE 0.12
/** Engine start: N1 of ground idle, % (heli.c engine map). */
#define PAD_ENG_IDLE_N1 62.0
/** Rotor run-up: centre of the shake hump, fraction of NR (ground resonance region). */
#define PAD_RUNUP_NR 0.45
/** Rotor run-up: half-width of the hump, fraction of NR. */
#define PAD_RUNUP_HALF 0.15
/** Rotor run-up: hump level. */
#define PAD_RUNUP_LEVEL 0.3
/** Rotor turning: NR above which the rotor vibration is felt, fraction. */
#define PAD_NR_TURNING 0.1

/** Touchdown: level per m/s of sink rate. */
#define PAD_TD_K 0.3
/** Touchdown: smallest level. */
#define PAD_TD_MIN 0.15
/** Hard landing: sink rate, m/s (heli.c crash at 3.5 m/s). */
#define PAD_TD_HARD 2.5
/** Ground slide: high motor level per m/s of ground speed on the skids. */
#define PAD_SLIDE_K 0.08
/** Ground slide: ground speed below which there is none, m/s. */
#define PAD_SLIDE_MIN 0.3

/** Engine flame-out pattern: N1 above which a loss of combustion is a flame-out, %. */
#define PAD_FLAMEOUT_N1 50.0

/** Detent click: low and high motor level. */
#define PAD_CLICK_LO 0.2
/** Detent click: high motor level. */
#define PAD_CLICK_HI 0.6
/** Detent click: duration, s. */
#define PAD_CLICK_S 0.035
/** Soft stop knock: rate, Hz. */
#define PAD_STOP_KNOCK_HZ 8.0
/** Soft stop knock: low motor level at the start of the push and its growth to full push. */
#define PAD_STOP_LO 0.3
/** Soft stop knock: growth to full push. */
#define PAD_STOP_LO_GROW 0.4
/** Shaker: rattle rate, Hz (on/off of the high motor; a stick shaker runs at 10 to 30 Hz). */
#define PAD_SHAKER_HZ 10.0
/** Shaker: high motor level at onset. */
#define PAD_SHAKER_HI 0.35
/** Shaker: growth to full. */
#define PAD_SHAKER_GROW 0.55
/** Shaker: low motor share of the level. */
#define PAD_SHAKER_LO_SHARE 0.3
/** Half of a cycle (square-wave duty). */
#define PAD_HALF 0.5

/** Rumble below this level is sent as 0 (motor dead band). */
#define PAD_MOTOR_DEADBAND 0.03

/** Noise generator: multiplier and increment (Numerical Recipes linear congruential generator). */
#define PAD_RNG_A 1664525u
/** Noise generator: increment. */
#define PAD_RNG_C 1013904223u
/** Noise generator: seed. */
#define PAD_RNG_SEED 12345u
/** Noise generator: low bits dropped. */
#define PAD_RNG_SHIFT 8u
/** Noise generator: scale of the remaining 24 bits to 0..1. */
#define PAD_RNG_SCALE (1.0 / 16777216.0)

/* ---- DualSense adaptive triggers ------------------------------------------------------------ */

/** Bytes of a trigger effect block. */
#define PAD_TRIG_BYTES 11
/** Trigger zones (positions 0..9 along the travel). */
#define PAD_TRIG_ZONES 10
/** Largest trigger effect strength (1..8). */
#define PAD_TRIG_STRENGTH_MAX 8
/** Bits per zone strength in the packed field. */
#define PAD_TRIG_BITS 3
/** Bits in a byte. */
#define PAD_BYTE_BITS 8
/** Effect mode: off. */
#define PAD_TRIG_MODE_OFF 0x05u
/** Effect mode: resistance with a strength per zone. */
#define PAD_TRIG_MODE_FEEDBACK 0x21u
/** Effect mode: vibration with an amplitude per zone and a frequency. */
#define PAD_TRIG_MODE_VIBRATION 0x26u
/** Vibration effect: byte of the frequency. */
#define PAD_TRIG_FREQ_BYTE 9
/** Byte of the zone mask (two bytes, little-endian) in a trigger effect. */
#define PAD_TRIG_ZONE_BYTE 1
/** Byte of the packed strengths (four bytes, little-endian) in a trigger effect. */
#define PAD_TRIG_FORCE_BYTE 3
/** Bytes of the packed strengths. */
#define PAD_TRIG_FORCE_BYTES 4
/** Trigger vibration frequency for the shaker, Hz. */
#define PAD_TRIG_SHAKER_HZ 25u
/** Soft stop strength (1..8) on a collective trigger. */
#define PAD_TRIG_STOP_STRENGTH 8
/** Detent strength (1..8) on a collective trigger. */
#define PAD_TRIG_DETENT_STRENGTH 5

/** DualSense effects packet (SDL_SendGamepadEffect): size, bytes. */
#define PAD_DS5_SIZE 47
/** Byte: enable bits 1 (0x04 right trigger, 0x08 left trigger). */
#define PAD_DS5_ENABLE1 0
/** Byte: enable bits 2 (0x01 mute LED, 0x10 player LEDs). */
#define PAD_DS5_ENABLE2 1
/** Byte: mute LED mode (0 off, 1 on). */
#define PAD_DS5_MIC_LED 8
/** Byte: right trigger effect. */
#define PAD_DS5_RIGHT_TRIG 10
/** Byte: left trigger effect. */
#define PAD_DS5_LEFT_TRIG 21
/** Byte: player LEDs (bits 0..4, left to right). */
#define PAD_DS5_PLAYER 43
/** Enable bit: right trigger effect. */
#define PAD_DS5_EN_RIGHT 0x04u
/** Enable bit: left trigger effect. */
#define PAD_DS5_EN_LEFT 0x08u
/** Enable bit: mute LED. */
#define PAD_DS5_EN_MIC 0x01u
/** Enable bit: player LEDs. */
#define PAD_DS5_EN_PLAYER 0x10u

/* ---- Lights --------------------------------------------------------------------------------- */

/** MASTER WARNING lightbar flash rate, Hz. */
#define PAD_MW_FLASH_HZ 2.0
/** Player LED of lane A, B, C (the three middle LEDs). */
#define PAD_PLAYER_LANE_A 0x02u
/** Player LED of lane B. */
#define PAD_PLAYER_LANE_B 0x04u
/** Player LED of lane C. */
#define PAD_PLAYER_LANE_C 0x08u
/** Colour channels. */
#define PAD_RGB 3

/* ---- Settings ------------------------------------------------------------------------------- */

/** Default master intensity, 0..1. */
#define PAD_INTENSITY_DEFAULT 0.7
/** Default pedal trigger resistance (0 off, 1..8). */
#define PAD_PEDAL_FEEL_DEFAULT 2
/** Settings file name in the NVM folder. */
#define PAD_SETTINGS_FILE "controller.cfg"
/** Longest settings line. */
#define PAD_LINE_LEN 160
/** Longest path. */
#define PAD_PATH_LEN 260

/* ---- Tables (pad_params.c) ----------------------------------------------------------------- */

/** One step of a rumble pattern. */
typedef struct {
    double s;   /**< Duration, s. */
    double lo;  /**< Low-frequency motor level, 0..1. */
    double hi;  /**< High-frequency motor level, 0..1. */
} pad_step_t;

/** A rumble pattern. */
typedef struct {
    const char *name;        /**< Name (ground station). */
    const pad_step_t *steps; /**< Steps. */
    int n;                   /**< Number of steps. */
} pad_pattern_def_t;

/** Rumble patterns (index PAD_PAT_*). */
extern const pad_pattern_def_t pad_patterns[];
/** Lightbar colours (index PAD_COL_*), RGB. */
extern const uint8_t pad_colours[][PAD_RGB];

#endif /* SIM_PAD_PARAMS_H */
