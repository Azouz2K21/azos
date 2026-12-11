/**
 * @file commands.h
 * @brief Simulator command language, shared by the ground station link, scenario files and the
 *        tests. One command per line, words separated by spaces:
 *
 *  - Pilot: `in <lon> <lat> <coll> <ped>`, `btn <name>`, `sw eng1|eng2 OFF|IDLE|FLY`,
 *    `sw maint ON|OFF`, `sw rbrk ON|OFF`, `sw law AUTO|DIRECT`, `sw lane A|B|C ON|OFF`,
 *    `sel hdg|alt|spd <v>`, `sel wp <n> <e>`.
 *  - Faults: `fault <sensor> <lane> <mode> [value]`, `fault lane <lane> none|halt|hardover|babble`,
 *    `fault os <lane> trap|cpu [check]` (AZOS trap or failed processor check),
 *    `fault eng 1|2 none|flameout|blowout|hotstart|hungstart`, `fault hyd 1|2 none|fail`,
 *    `fault act fwd|left|right|tail none|jam|slow`, `fault tr drive|none`, `fault random`,
 *    `fault clear` (also removes bus faults). Drive train, oil and fuel (drivetrain.h):
 *    `fault fuel 1|2 pump|xfer|filter|starve|none`, `fault fuel main leak [kg/h]|none`,
 *    `fault oil 1|2 leak|hot|none`, `fault oil mgb loss|none`,
 *    `fault chip eng1|eng2|mgb|tgb on|none`, `fault freewheel 1|2 slip|none`,
 *    `fault vib mr|tr on|none`.
 *    Raw sensors: `fault pitot <lane> none|blocked|blocked_sealed|heater|water`
 *    (blocked: ram inlet blocked, drain open; blocked_sealed: drain blocked too),
 *    `fault static <lane> none|blocked`, `fault tat <lane> none|heater|open|stuck`,
 *    `fault mag <lane> none|stuck|bias|invalid`, `fault imu_hw <lane> none|status|overtemp|selftest`.
 *  - Sensor noise: `noise off|nominal|high`, `noise <group>|all <scale 0..10>` (groups imu, ahrs,
 *    air, radalt, gnss, incept, lvdt, nr, eng, hyd, btn, vib, mag, tat), `noise seed <n>`.
 *  - Buses: `bus <bus> <lane> <fault> [value]` with bus ahrs|adc|ra|gnss|wrap|can|ccdl|imu|ain|
 *    mag|i2c|board|din and fault none|ber|drop|babble|stuck|label|ssm|sdi|off|busoff|crc|rci|dlc|
 *    echo|nack|temp|volt|current|fram|switch (see docs/icd/ground-station-protocol.md),
 *    `bus clear`, `bus watch <lane>|off` (bus monitor stream).
 *  - Weather: `env wind <from deg> <m/s> <turbulence 0..1>`, `env shear <exponent>` (power law
 *    from 10 m to 300 m),
 *    `env gust <peak m/s> <mean interval s>`, `env temp <deg C>`, `env elev <m>`,
 *    `env vis <m>`, `env cloud <base m> <cover 0..1>`, `env rain <0..1>`, `env time <hour>`,
 *    `env microburst <n> <e> [radius] [downdraft]`, `env microburst ahead <distance m>
 *    [radius] [downdraft]`, `env microburst off`, `env preset <name>`, `env reset`,
 *    `env fuel <kg>` (fuel on board now and at the next start; full tanks after `env reset` and
 *    at the start of a scenario without it).
 *  - Real world: `geo origin <lat> <lon> <elev m> [name]` (origin of north and east, field
 *    elevation, terrain grid from the terrain folder when one matches; the aircraft is reset on
 *    the ground at the origin), `geo terrain <file>|off`.
 *  - Time: `at <s> <command>`, `at <s1>..<s2> <command>` (random time in the window),
 *    `at clear`.
 *  - Missions: `route clear`, `route add <n> <e> <alt> <spd> [flyby|flyover|hover|land]`,
 *    `route activate`, `route load <n,e,alt,spd[,type]> ...`, `route engage`,
 *    `route corrupt [A|B|C]` (see mission.h); `btn fms`.
 *  - Obstacles: `obs add|move|del|clear|list|save|load|sets|know ...` (obstacles.h); `hidden=1`
 *    keeps one from the flight computers.
 *  - Forward cameras: `cam on|off`, `cam fault left|right|both none|fail|freeze|blind|shift`,
 *    `cam noise <scale 0..10>` (camera.h).
 *  - Start: `start ground|ground_run|air [n=] [e=] [height=] [hdg=] [speed=] [vs=]` (speed is
 *    airspeed above 10 m/s, ground speed up to 10 m/s),
 *    `scn run <id>`, `scn stop`.
 */
#ifndef SIM_COMMANDS_H
#define SIM_COMMANDS_H

#include <stdbool.h>

#include "scenario.h"
#include "world.h"

extern const char *const sim_sw_names[HAL_ENG_SW_FLY + 1];     /**< OFF, IDLE, FLY. */
extern const char *const sim_act_names[HELI_ACTS];             /**< fwd, left, right, tail. */
extern const char *const sim_lane_fault_names[LF_BABBLE + 1];  /**< none, halt, hardover, babble. */
extern const char *const sim_common_fault_names[CF_COUNT];
extern const char *const sim_env_presets[];        /**< Weather presets, NULL-terminated. */

/** Execute one command; false when it is not understood (nothing changed). */
bool sim_command(world_t *w, const char *line);
/** Stop the scenario and remove every timed command (no event). */
void sim_scenario_clear(world_t *w);
/** Run the timed commands that are due; call after every world_step. */
void sim_tick(world_t *w);

/**
 * Follow the terrain grids being built (`terrain build`): call it with the clock time (s). When
 * the tool has finished, the grids of the origin are loaded again and, on the ground, the
 * aircraft is put back on its skids on the new ground.
 */
void sim_terrain_poll(world_t *w, double now);
/** Start a scenario: weather, start condition, and its commands queued for the release. */
bool sim_scenario_run(world_t *w, const scenario_t *s);
/** Density altitude for a density ratio, m. */
double sim_density_altitude(double sigma);

#endif
