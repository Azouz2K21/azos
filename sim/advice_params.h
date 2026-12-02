/* GENERATED from params/sim_advice.ini by tools/gen_params.py - do not edit. */
/**
 * @file advice_params.h
 * @brief Parameters of the pilot guidance of the simulator (sim/advice.c): the advice of the crew
 *        alerts, the state notes, the autopilot step and the crash record. Test equipment: not
 *        airborne software.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_advice.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_ADVICE_PARAMS_H
#define SIM_ADVICE_PARAMS_H

#include "azos/azos_types.h"

/* ---- Advice of a crew alert (advice/cas.ini, docs/design/alert-advice.md) -------------------- */

/**
 * Most steps of the "do" of one alert, count.
 *
 * The reader is flying: three short steps are what can be read at a glance. Valid range 1 .. 3
 * count. Source: design. Status: assumed.
 */
#define ADVICE_STEPS_MAX 3u

/**
 * Message numbers the advice tracks (the flight computers' CAS_COUNT must be at or below), count.
 *
 * Valid range 64 .. 255 count. Source: design: covers fcs_cas_t with room, as AURAL_MSG_MAX.
 * Status: assumed.
 */
#define ADVICE_MSG_MAX 128u

/**
 * Longest "why" of an alert as served: the sentence of the database and the cause in brackets, with
 * its terminating zero, bytes.
 *
 * Valid range 128 .. 1024 bytes. Source: design: 110 characters of the sentence, an injected
 * failure of ST_INJECTED_TEXT and the words round it. Status: assumed.
 */
#define ADVICE_WHY_TEXT 280u

/**
 * Buffer for the advice of one alert as JSON (why, do, source, cause, fault, live values), bytes.
 *
 * Valid range 1024 .. 8192 bytes. Source: design: three steps and a source of 120 characters, a why
 * of ADVICE_WHY_TEXT and four live values, escaped. Status: assumed.
 */
#define ADVICE_ITEM_JSON 2048u

/**
 * Most injected failures listed in the status and looked at for the cause of an alert, count.
 *
 * Valid range 16 .. 256 count. Source: design: more than the FAULTS tab can show at once. Status:
 * assumed.
 */
#define ADVICE_INJ_MAX 128u

/**
 * Buffer for the "advice" object of the status (the alert to read now with its advice), bytes.
 *
 * Valid range 1024 .. 16384 bytes. Source: design: ADVICE_ITEM_JSON and the message, level and
 * count round it. Status: assumed.
 */
#define ADVICE_STATUS_JSON 3072u

/**
 * Rate at which the simulator looks at the alerts and the aircraft state for the advice and the
 * state notes, Hz.
 *
 * A note follows the pilot's action within a tenth of a second; button presses are kept between two
 * looks, so none is missed. Valid range 4.0 .. 200.0 Hz. Source: design. Status: assumed.
 */
#define ADVICE_STEP_HZ 20.0

/**
 * Detail of a fault of an advice entry that stands for any detail.
 *
 * Valid range -1 .. -1. Source: definition.
 */
#define ADVICE_FAULT_ANY (-1)

/* ---- State notes (events of level NOTE and REFUSED) ------------------------------------------ */

/**
 * Longest state note, with its terminating zero (at most WORLD_EVENT_TEXT_LEN), bytes.
 *
 * Valid range 48 .. 120 bytes. Source: design: one line of the overlay at 1080p. Status: assumed.
 */
#define ADVICE_NOTE_TEXT 112u

/**
 * Most notes one step can give, count.
 *
 * Valid range 2 .. 16 count. Source: design: two engines, the autopilot and a refusal in one step,
 * with room. Status: assumed.
 */
#define ADVICE_NOTES_MAX 6u

/**
 * Time one engine's change waits for the same change of the other engine, so that both give one
 * note ("ENGINES: FLY"), s.
 *
 * The engines are switched together with the controller and reach a state within about a second of
 * each other. Valid range 0.2 .. 5.0 s. Source: design. Status: assumed.
 */
#define ADVICE_ENG_MERGE_S 1.5

/**
 * Time the engaged autopilot modes must stay the same before their change is noted, s.
 *
 * One button changes several modes within a few frames (AUTO T/O with HOVER), and the AP DISCONNECT
 * advisory that names a pilot override follows the drop by a frame. Valid range 0.1 .. 2.0 s.
 * Source: design. Status: assumed.
 */
#define ADVICE_AP_SETTLE_S 0.4

/**
 * Time after a mode button within which the mode must be engaged, else the press is noted as
 * refused with the reason, s.
 *
 * Longer than the button debounce of the lanes (sim/sensors.c) and ADVICE_AP_SETTLE_S. Valid range
 * 0.2 .. 3.0 s. Source: design. Status: assumed.
 */
#define ADVICE_REFUSE_S 0.8

/**
 * Time after an engine switch is moved up within which the engine must leave OFF, ABORT or FAILED,
 * else the note says why it did not start, s.
 *
 * Valid range 0.5 .. 10.0 s. Source: design. Status: assumed.
 */
#define ADVICE_ENG_REFUSE_S 2.0

/**
 * Mode button presses waiting for their result at once, count.
 *
 * Valid range 2 .. 32 count. Source: design. Status: assumed.
 */
#define ADVICE_PENDING_MAX 8u

/**
 * Time after AP OFF within which the autopilot going off is taken as the pilot's own choice (no
 * reason is given in the note), s.
 *
 * Valid range 0.5 .. 10.0 s. Source: design. Status: assumed.
 */
#define ADVICE_BTN_AGAIN_S 3.0

/* ---- Autopilot step (command "ap next", D-pad right) ----------------------------------------- */

/**
 * Ground speed below which the autopilot step skips SPD (speed hold) and goes to HOVER, m/s.
 *
 * Below MOD_FWD_ENTER the flight computers fly the hover law, which holds the ground speed
 * commanded by the stick: a speed reference has nothing to hold. Valid range 5.0 .. 30.0 m/s.
 * Source: design: params/fcs_modes.ini MOD_FWD_ENTER. Status: assumed.
 */
#define ADVICE_HOLD_SPD_MIN 15.0

/* ---- Crash record (status "crash") ----------------------------------------------------------- */

/**
 * Height above the ground at or below which a crash without an obstacle hit is a contact with the
 * ground (above it: a failure in flight), m.
 *
 * The rotor tip of a banked aircraft touches the ground with the reference point up to a rotor
 * radius (5.1 m) above it. Valid range 1.0 .. 30.0 m. Source: design. Status: assumed.
 */
#define ADVICE_CRASH_GROUND_AGL_M 8.0

/**
 * Height above the ground of the hover of "fly again from here", m.
 *
 * As "sim reset hover": clear of the ground, of what was hit and of ground effect. Valid range 3.0
 * .. 300.0 m. Source: design. Status: assumed.
 */
#define ADVICE_AGAIN_HEIGHT_M 30.0

/**
 * Buffer for the crash record as JSON, bytes.
 *
 * Valid range 512 .. 4096 bytes. Source: design. Status: assumed.
 */
#define ADVICE_CRASH_JSON 1024u

/**
 * Longest command of a "fly again" choice, with its terminating zero, bytes.
 *
 * Valid range 64 .. 256 bytes. Source: design. Status: assumed.
 */
#define ADVICE_CMD_TEXT 120u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((ADVICE_STEPS_MAX) >= 1u) && ((ADVICE_STEPS_MAX) <= 3u), prm_ADVICE_STEPS_MAX);
AZOS_STATIC_ASSERT(((ADVICE_MSG_MAX) >= 64u) && ((ADVICE_MSG_MAX) <= 255u), prm_ADVICE_MSG_MAX);
AZOS_STATIC_ASSERT(((ADVICE_WHY_TEXT) >= 128u) && ((ADVICE_WHY_TEXT) <= 1024u), prm_ADVICE_WHY_TEXT);
AZOS_STATIC_ASSERT(((ADVICE_ITEM_JSON) >= 1024u) && ((ADVICE_ITEM_JSON) <= 8192u), prm_ADVICE_ITEM_JSON);
AZOS_STATIC_ASSERT(((ADVICE_INJ_MAX) >= 16u) && ((ADVICE_INJ_MAX) <= 256u), prm_ADVICE_INJ_MAX);
AZOS_STATIC_ASSERT(((ADVICE_STATUS_JSON) >= 1024u) && ((ADVICE_STATUS_JSON) <= 16384u), prm_ADVICE_STATUS_JSON);
AZOS_STATIC_ASSERT(((ADVICE_FAULT_ANY) >= (-1)) && ((ADVICE_FAULT_ANY) <= (-1)), prm_ADVICE_FAULT_ANY);
AZOS_STATIC_ASSERT(((ADVICE_NOTE_TEXT) >= 48u) && ((ADVICE_NOTE_TEXT) <= 120u), prm_ADVICE_NOTE_TEXT);
AZOS_STATIC_ASSERT(((ADVICE_NOTES_MAX) >= 2u) && ((ADVICE_NOTES_MAX) <= 16u), prm_ADVICE_NOTES_MAX);
AZOS_STATIC_ASSERT(((ADVICE_PENDING_MAX) >= 2u) && ((ADVICE_PENDING_MAX) <= 32u), prm_ADVICE_PENDING_MAX);
AZOS_STATIC_ASSERT(((ADVICE_CRASH_JSON) >= 512u) && ((ADVICE_CRASH_JSON) <= 4096u), prm_ADVICE_CRASH_JSON);
AZOS_STATIC_ASSERT(((ADVICE_CMD_TEXT) >= 64u) && ((ADVICE_CMD_TEXT) <= 256u), prm_ADVICE_CMD_TEXT);

#endif /* SIM_ADVICE_PARAMS_H */
