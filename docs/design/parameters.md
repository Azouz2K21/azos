# Parameter database

Every constant of AZOS (rates, sizes, limits, thresholds, gains, persistence times, interface
codes, simulator model data) is defined in one place: the **parameter database**, one text file
per domain in [`params/`](../../params/). The C headers that the code includes
(`azos_limits.h`, `bus_params.h`, `fcs_*_params.h`, `sim/*_params.h`, ...) are **generated**
from it by `tools/gen_params.py`, at the same paths and with the same macro names as before.
Nobody edits a generated header; the first line of each says so.

The fault codes have their own database in the same format, the **fault catalogue database**
([fault-catalogue.md](fault-catalogue.md)).

Requirement: HLR-AZOS-060 ([SRS-HLR.md](../do178c/SRS-HLR.md)). Coding rule: SCS rule 19
([SCS.md](../do178c/SCS.md)).

## 1 Why

- **One place to review.** A value change is a one-line change of one database entry, with its
  unit, range and source beside it. Reviews, the configuration index and the change history
  look at `params/`, not at 20 headers.
- **Checked ranges.** Each entry has a valid range. The generator checks every value it can
  evaluate (including derived values such as `FCS_FRAMES(500u)`), and the generated header stops
  the compilation when an integer parameter is outside its range (`AZOS_STATIC_ASSERT`), so a
  value set with `-D` on the command line is checked too.
- **Known pedigree.** Each entry says where its value comes from (datasheet, standard, ICD,
  analysis, design choice, definition) or that this is not known yet (`assumed`). The tables in
  section 5 list what still has to be reviewed.
- **In the spirit of a parameter data item.** DO-178C 6.6 and 11.22 describe parameter data
  items: data, separate from the executable code, that configure it and are verified on their
  own. AZOS compiles its parameters into the executable object code, so the database is not a
  parameter data item in the strict sense (no separate load, no separate verification of a
  loaded item). It follows the same discipline up to the build: one identified, reviewed,
  range-checked data set under configuration control ([SCI.md](../do178c/SCI.md) section 2.1,
  [PSAC.md](../do178c/PSAC.md)).

## 2 Format

Plain text, one file per domain, read with the Python standard library only (no TOML or YAML
library is needed, so the tools run on the CI runner's Python 3.9 and in WSL). The format is
made for review: one key per line, aligned, comments kept, small diffs.

```ini
# A comment: a line that starts with # in column 1.
[file]
header    = apps/fcs/include/fcs_nav_params.h
guard     = FCS_NAV_PARAMS_H
domain    = airborne
dal       = A
brief     = Constants of the navigation filters and air-data reliability monitors (fcs_nav.c).
include   = "fcs_types.h"
llr       = LLR-PRM-FCS-NAV-001
trace     = HLR-AZOS-060

[group: Horizontal complementary filter (inertial + GNSS)]

[FNP_DELAY]
type      = azos_u32
value     = 16
unit      = frames
min       = 0
max       = 4294967295
desc      = GNSS delay compensation
rationale = 100 ms: receiver latency 30-80 ms + half of the 10 Hz update
source    = assumed
status    = assumed
```

- **Sections.** `[file]` first (the generated header), then the entries in header order, with
  `[group: title]` sections between them for the `/* ---- title ---- */` comments, and
  `[check: name]` sections for `#if ... #error` consistency checks (keys `fail_if`, `error`).
- **Values.** `key = value`. A value continues on the following lines when they are indented;
  blank lines inside an indented block are kept (for tables and code in `doc`). The key order
  does not matter to the tools; the importers write the order shown.
- **Comments** start with `#` in column 1 and are kept by the importer when it updates a file.

Keys of `[file]`:

| Key | Meaning |
|---|---|
| `header` | Path of the generated header (required) |
| `guard` | Include guard (required) |
| `domain` | `airborne`, `simulator` or `tool` (required) |
| `dal` | Assurance level of the airborne code that uses it, `A` to `E`; `-` for simulator and tools |
| `brief`, `doc` | `@brief` and further text of the header's file comment (`doc` is copied verbatim) |
| `include` | `#include` lines the values need (one per line, with quotes or angle brackets) |
| `include_after` | `#include` lines at the end of the header: a companion with what is not a parameter (`bus_faults.h`, `pad_tables.h`), so that the users of the header still find it there |
| `import` | The hand-written header it was imported from, when it differs from `header` |
| `llr`, `trace` | The low-level requirement the generated header implements, and its HLR (airborne files) |

Keys of a parameter (the section name is the macro name):

| Key | Meaning |
|---|---|
| `type` | Airborne: `azos_u8` .. `azos_u64`, `azos_s8` .. `azos_s64`, `azos_f32`, `azos_f64`. Simulator and tools may also use `int`, `unsigned`, `long`, `float`, `double`, ... A list is `T[]`; `string` is a C string literal; `macro` a function-like macro (with `args`) |
| `value` | A number without suffix (the type gives it: `16` of `azos_u32` becomes `16u`, `0.5` of `azos_f32` becomes `0.5f`), or a C expression copied as written (`FCS_FRAMES(500u)`, `(1.0 / LEG_RATE_HZ)`), or `{ a, b, ... }` for a list |
| `unit` | SI or the unit the code uses (`us`, `frames`, `deg`, `bar`, `kg/h`, `1/s`, ...); `-` for codes, masks and indices; `count` for numbers of things; `?` until it is identified |
| `min`, `max` | Valid range, in the unit of the value; `-inf` / `inf` for an open bound. Both are checked by the generator; for integer types also by the compiler when narrower than the type |
| `desc` | What the value is (one sentence); the first line of the generated comment |
| `rationale` | Why it has this value |
| `doc` | Verbatim text after the description (a table, a list, a code example) |
| `source` | `datasheet`, `standard`, `icd`, `analysis`, `design`, `definition` or `assumed`, optionally followed by `: reference` (`datasheet: ADIS16505 table 1`) |
| `status` | `assumed` (unit or source not identified), `imported` (read from the old header comment, not reviewed), `reviewed` |
| `override` | `yes`: may be set on the compiler command line (`#ifndef NAME`); its range is still checked |
| `dal` | Assurance level of this entry when it differs from the file's |

## 3 Tools and workflow

| Command | What it does |
|---|---|
| `python3 tools/gen_params.py` (`make params`) | Writes the headers, `tests/unit/params_table.h` and the tables of this document |
| `python3 tools/gen_params.py --check` (`make params-check`, CI) | Exit 1 when a generated file differs from what the database gives, a value is outside its range, a name is defined twice (also: a database name `#define`d again in a hand-written file), a key is missing or unknown, or a type does not suit the domain. Prints the parameters that no source names |
| `python3 tools/import_params.py [header ...]` | Reads hand-written headers into the database (below) |
| `python3 tests/tools/test_data_tools.py` (CI) | Tests of the tools themselves |

The unit test `tests/unit/test_params.c` compiles every generated header and checks that the
value the compiler sees equals the value the generator evaluated, and lies in its range.

**Changing a value.** Edit the entry in `params/`, run `make params`, build and test, and commit
the database file and the generated files together. CI fails when they are not in step.

**Adding a parameter.** Add an entry with every key (an entry with `status = assumed` is
accepted and listed in section 5 until reviewed), run `make params`, use the macro in the code.

**Reviewing.** Check unit, range, source and rationale against the reference, then set
`status = reviewed`. The importer never changes the text of a reviewed entry.

**Importing a hand-written header** (work made on a branch that still has hand-written
headers): run `python3 tools/import_params.py path/to/x_params.h`, or without arguments for
every hand-written `*_params.h` and `azos_limits.h`. The importer

- reads each `#define` with its comment: the first sentence becomes `desc`, a trailing
  parenthesis and the following sentences `rationale`, `, unit` at the end of the first sentence
  `unit`, "At most N" / "at least N" the range; tables and code in the comment go to `doc`;
- keeps the literal type exactly (`16u` is `azos_u32`, `0.5f` is `azos_f32` in airborne code,
  `float` in the simulator) and copies expressions as written, with the type the evaluated
  expression has;
- classifies the source by keywords (datasheet, standard, ICD, ...); when it finds no unit or
  source it writes `?` or `assumed` and `status = assumed`;
- merges: new names are added after the previous entry, changed values and types replace the
  old ones, the texts of entries not reviewed yet are refreshed, names no longer in the header
  are removed (`--keep` keeps them), and everything else in the file (comments, reviewed
  entries, ranges set by hand) stays. Running it twice changes nothing.

Headers with the generated banner are never imported, so the importer only reads work that was
made by hand. After merging such work: import, `make params`, build, test.

## 4 What is not a parameter

- Code: a function-like macro is a parameter (type `macro`) only when it converts units
  (`FCS_FRAMES(ms)`); anything that computes stays in C.
- Fault codes: the fault catalogue database ([fault-catalogue.md](fault-catalogue.md)).
- Tables of data (rumble patterns, lookup tables) stay in `*_tables.c` / `*_params.c` files;
  their sizes and indices are parameters, their types are in a hand-written companion header
  (`sim/pad_tables.h`).
- Types, structures and enumerations of the interfaces stay in their headers.

## 5 Summary and tables

Generated by `tools/gen_params.py`; the counts show what is left to review.

<!-- BEGIN GENERATED: parameter-summary (tools/gen_params.py; edits here are overwritten) -->

| Database file | Generated header | Domain | Parameters | Assumed | Imported | Reviewed | Range set | Unused |
|---|---|---|---|---|---|---|---|---|
| `params/bcu.ini` | `apps/backup/bcu_params.h` | airborne A | 73 | 5 | 0 | 68 | 73 | 0 |
| `params/ecu.ini` | `apps/ecu/ecu_params.h` | airborne A | 232 | 4 | 0 | 228 | 230 | 0 |
| `params/fcs_act.ini` | `apps/fcs/include/fcs_act_params.h` | airborne A | 37 | 0 | 37 | 0 | 25 | 0 |
| `params/fcs_bit.ini` | `apps/fcs/include/fcs_bit_params.h` | airborne B | 33 | 0 | 33 | 0 | 26 | 0 |
| `params/fcs_ccdl.ini` | `apps/fcs/include/fcs_ccdl_params.h` | airborne A | 18 | 0 | 18 | 0 | 3 | 0 |
| `params/fcs_claw.ini` | `apps/fcs/include/fcs_claw_params.h` | airborne A | 58 | 16 | 0 | 42 | 58 | 0 |
| `params/fcs_core.ini` | `apps/fcs/include/fcs_core_params.h` | airborne A | 22 | 0 | 21 | 1 | 19 | 0 |
| `params/fcs_cue.ini` | `apps/fcs/include/fcs_cue_params.h` | airborne A | 28 | 13 | 11 | 4 | 1 | 0 |
| `params/fcs_drivetrain.ini` | `apps/fcs/include/fcs_drivetrain_params.h` | airborne B | 59 | 4 | 54 | 1 | 5 | 0 |
| `params/fcs_elec.ini` | `apps/fcs/include/fcs_elec_params.h` | airborne B | 14 | 4 | 0 | 10 | 14 | 0 |
| `params/fcs_engine.ini` | `apps/fcs/include/fcs_engine_params.h` | airborne A | 64 | 0 | 55 | 9 | 64 | 0 |
| `params/fcs_envelope.ini` | `apps/fcs/include/fcs_envelope_params.h` | airborne A | 8 | 0 | 2 | 6 | 0 | 0 |
| `params/fcs_filter.ini` | `apps/fcs/include/fcs_filter_params.h` | airborne A | 90 | 8 | 56 | 26 | 13 | 0 |
| `params/fcs_fms.ini` | `apps/fcs/include/fcs_fms_params.h` | airborne A | 106 | 14 | 4 | 88 | 16 | 0 |
| `params/fcs_geo.ini` | `apps/fcs/include/fcs_geo_params.h` | airborne A | 10 | 0 | 0 | 10 | 10 | 0 |
| `params/fcs_guid.ini` | `apps/fcs/include/fcs_guid_params.h` | airborne A | 123 | 38 | 0 | 85 | 122 | 0 |
| `params/fcs_health.ini` | `apps/fcs/include/fcs_health_params.h` | airborne B | 23 | 1 | 1 | 21 | 23 | 0 |
| `params/fcs_lane.ini` | `apps/fcs/include/fcs_lane_params.h` | airborne A | 40 | 1 | 0 | 39 | 38 | 0 |
| `params/fcs_maint.ini` | `apps/fcs/include/fcs_maint_params.h` | airborne B | 31 | 0 | 1 | 30 | 18 | 0 |
| `params/fcs_modes.ini` | `apps/fcs/include/fcs_modes_params.h` | airborne A | 19 | 2 | 0 | 17 | 19 | 0 |
| `params/fcs_nav.ini` | `apps/fcs/include/fcs_nav_params.h` | airborne A | 62 | 28 | 8 | 26 | 25 | 0 |
| `params/fcs_plan.ini` | `apps/fcs/include/fcs_plan_params.h` | airborne A | 43 | 2 | 0 | 41 | 43 | 0 |
| `params/fcs_power.ini` | `apps/fcs/include/fcs_power_params.h` | airborne A | 5 | 2 | 0 | 3 | 4 | 0 |
| `params/fcs_tail.ini` | `apps/fcs/include/fcs_tail_params.h` | airborne A | 23 | 23 | 0 | 0 | 19 | 0 |
| `params/fcs_util.ini` | `apps/fcs/include/fcs_util_params.h` | airborne A | 3 | 0 | 0 | 3 | 3 | 0 |
| `params/fcs_vis.ini` | `apps/fcs/include/fcs_vis_params.h` | airborne A | 57 | 57 | 0 | 0 | 55 | 0 |
| `params/fcs_vote.ini` | `apps/fcs/include/fcs_vote_params.h` | airborne A | 44 | 0 | 0 | 44 | 43 | 0 |
| `params/hal.ini` | `hal/include/hal_params.h` | airborne A | 16 | 0 | 12 | 4 | 16 | 0 |
| `params/hal_bus.ini` | `hal/drivers/bus_params.h` | airborne A | 590 | 4 | 487 | 99 | 92 | 3 |
| `params/hal_vision.ini` | `hal/include/hal_vision_params.h` | airborne B | 27 | 5 | 0 | 22 | 25 | 0 |
| `params/kernel.ini` | `kernel/include/azos/azos_limits.h` | airborne A | 45 | 3 | 38 | 4 | 6 | 0 |
| `params/kernel_cbit.ini` | `kernel/include/azos/azos_cbit_params.h` | airborne A | 61 | 0 | 61 | 0 | 8 | 0 |
| `params/kernel_faults.ini` | `kernel/include/azos/azos_fault_params.h` | airborne A | 38 | 2 | 21 | 15 | 0 | 0 |
| `params/mon.ini` | `apps/monitor/mon_params.h` | airborne A | 122 | 14 | 0 | 108 | 122 | 0 |
| `params/port_host.ini` | `ports/host/azos_port_host_params.h` | airborne A | 14 | 0 | 10 | 4 | 7 | 0 |
| `params/sim_actuator.ini` | `sim/actuator_params.h` | simulator | 142 | 55 | 71 | 16 | 8 | 0 |
| `params/sim_advice.ini` | `sim/advice_params.h` | simulator | 20 | 19 | 0 | 1 | 20 | 0 |
| `params/sim_app.ini` | `sim/app_params.h` | simulator | 41 | 38 | 0 | 3 | 23 | 0 |
| `params/sim_aural.ini` | `sim/aural_params.h` | simulator | 5 | 3 | 0 | 2 | 5 | 0 |
| `params/sim_bcu.ini` | `sim/bcu_host_params.h` | simulator | 9 | 4 | 0 | 5 | 9 | 0 |
| `params/sim_bit.ini` | `sim/bit_params.h` | simulator | 5 | 5 | 0 | 0 | 0 | 0 |
| `params/sim_camera.ini` | `sim/camera_params.h` | simulator | 151 | 37 | 0 | 114 | 148 | 0 |
| `params/sim_cigi.ini` | `sim/cigi_params.h` | simulator | 135 | 0 | 132 | 3 | 1 | 0 |
| `params/sim_commands.ini` | `sim/commands_params.h` | simulator | 113 | 2 | 108 | 3 | 93 | 0 |
| `params/sim_dev.ini` | `sim/devices/dev_params.h` | simulator | 85 | 31 | 39 | 15 | 14 | 0 |
| `params/sim_drivetrain.ini` | `sim/drivetrain_params.h` | simulator | 110 | 14 | 93 | 3 | 23 | 0 |
| `params/sim_ecu.ini` | `sim/ecu_host_params.h` | simulator | 8 | 2 | 0 | 6 | 8 | 0 |
| `params/sim_elec.ini` | `sim/elec_params.h` | simulator | 64 | 43 | 0 | 21 | 64 | 0 |
| `params/sim_gtiles.ini` | `sim/gtiles_params.h` | simulator | 38 | 26 | 7 | 5 | 6 | 0 |
| `params/sim_heli.ini` | `sim/heli_params.h` | simulator | 214 | 101 | 65 | 48 | 211 | 0 |
| `params/sim_ig.ini` | `sim/ig_params.h` | simulator | 311 | 200 | 18 | 93 | 127 | 0 |
| `params/sim_lidar.ini` | `sim/lidar_params.h` | simulator | 57 | 24 | 0 | 33 | 56 | 0 |
| `params/sim_mission.ini` | `sim/mission_params.h` | simulator | 18 | 10 | 0 | 8 | 11 | 0 |
| `params/sim_mon.ini` | `sim/mon_host_params.h` | simulator | 6 | 0 | 0 | 6 | 6 | 0 |
| `params/sim_noise.ini` | `sim/noise_params.h` | simulator | 244 | 194 | 46 | 4 | 9 | 0 |
| `params/sim_obstacles.ini` | `sim/obstacles_params.h` | simulator | 44 | 9 | 0 | 35 | 42 | 0 |
| `params/sim_pad.ini` | `sim/pad_params.h` | simulator | 151 | 136 | 10 | 5 | 7 | 0 |
| `params/sim_phys.ini` | `sim/phys_params.h` | simulator | 46 | 0 | 46 | 0 | 41 | 0 |
| `params/sim_route_plan.ini` | `sim/route_plan_params.h` | simulator | 29 | 9 | 0 | 20 | 29 | 0 |
| `params/sim_scenario.ini` | `sim/scenario_params.h` | simulator | 30 | 0 | 30 | 0 | 29 | 0 |
| `params/sim_server.ini` | `sim/server_params.h` | simulator | 80 | 4 | 76 | 0 | 76 | 0 |
| `params/sim_status.ini` | `sim/status_params.h` | simulator | 38 | 0 | 37 | 1 | 38 | 0 |
| `params/sim_terrain.ini` | `sim/terrain_params.h` | simulator | 68 | 29 | 22 | 17 | 39 | 0 |
| `params/sim_vision.ini` | `sim/vision_unit_params.h` | simulator | 24 | 13 | 0 | 11 | 24 | 0 |
| `params/sim_wmm.ini` | `sim/wmm_params.h` | simulator | 15 | 0 | 0 | 15 | 11 | 0 |
| `params/sim_world.ini` | `sim/world_params.h` | simulator | 71 | 20 | 48 | 3 | 70 | 0 |
| `params/vision.ini` | `apps/vision/include/vis_params.h` | airborne C | 208 | 5 | 0 | 203 | 207 | 0 |
| **total** |  |  | 4818 | 1283 | 1778 | 1757 | 2700 | 3 |

*Assumed*: unit or source not identified when the header was imported; *Imported*: taken from the header comment, not reviewed yet; *Range set*: valid range narrower than the type (the others still carry the limits of their type, or -inf .. inf); *Unused*: named nowhere in the sources.

<!-- END GENERATED: parameter-summary -->

<!-- BEGIN GENERATED: parameter-tables (tools/gen_params.py; edits here are overwritten) -->

### params/bcu.ini

Header `apps/backup/bcu_params.h`; domain airborne, DAL A; 73 parameters. Parameters of the backup control unit (apps/backup): frame, sensor scaling and checks, the fixed gains of its direct law, mixing, trim, engagement logic and the backup link frames.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `BCU_FRAME_US` | `5000u` |  | azos_u32 | us | 1000 .. 20000 | design: docs/design/backup-fcs.md section 3 | reviewed | Frame of the backup control unit (200 Hz) |
| `BCU_FRAME_MS` | `5u` |  | azos_u32 | ms | 1 .. 20 | design: docs/design/backup-fcs.md section 3 | reviewed | BCU_FRAME_US in milliseconds, for the time stamp of fault records |
| `BCU_Q15_ONE` | `32767` |  | azos_s32 | - | 32767 .. 32767 | definition | reviewed | Full scale of an axis or servo value (1.0 in Q15) |
| `BCU_Q15_HALF` | `16384` |  | azos_s32 | - | 16384 .. 16384 | definition | reviewed | Half of full scale: the middle of the collective |
| `BCU_GAIN_ONE` | `256` |  | azos_s32 | - | 256 .. 256 | design: docs/design/backup-fcs.md section 3 | reviewed | A gain of 1: gains are stored times this |
| `BCU_PAIR` | `2` |  | azos_s32 | - | 2 .. 2 | definition | reviewed | Two: the servos of a pair, the factor of a mean of two |
| `BCU_LINK_ACTS` | `4u` |  | azos_u32 | count | 4 .. 4 | design: docs/design/actuators-mce.md section 1 | reviewed | Actuators: FWD, LEFT, RIGHT, TAIL |
| `BCU_BYTE_BITS` | `8u` |  | azos_u32 | bits | 8 .. 8 | definition | reviewed | Bits per byte |
| `BCU_BYTE_MASK` | `0xFFu` | 255 | azos_u32 | - | 0xFF .. 0xFF | definition | reviewed | Mask of one byte |
| `BCU_MCE_CH` | `3u` |  | azos_u32 | count | 3 .. 3 | design: docs/design/actuators-mce.md section 1 | reviewed | Motor control electronics channels per actuator |
| `BCU_GYRO_LSB_PER_DPS` | `50` |  | azos_s32 | 1/(deg/s) | 1 .. 1000 | assumed | assumed | Counts of the backup rate gyros per deg/s |
| `BCU_GYRO_SAT` | `32000` |  | azos_s32 | counts | 1000 .. 32767 | assumed | assumed | Gyro count at or beyond which a rate is at the end of its range |
| `BCU_INCEPT_FS` | `30000` |  | azos_s32 | counts | 1000 .. 32767 | assumed | assumed | Counts of the backup inceptor sensors at full travel |
| `BCU_INCEPT_TOL` | `1500` |  | azos_s32 | counts | 0 .. 2767 | assumed | assumed | Counts beyond full travel still taken as valid |
| `BCU_STALE_FRAMES` | `4u` |  | azos_u32 | frames | 1 .. 255 | design: docs/design/backup-fcs.md section 3 | reviewed | Frames without a new sample after which a sensor is stale (20 ms) |
| `BCU_KS` | `168` |  | azos_s32 | 1/256 | 0 .. 32767 | design: docs/design/backup-fcs.md section 4 | reviewed | Stick and pedal gain: axis per unit of inceptor travel |
| `BCU_KQ` | `1464` |  | azos_s32 | 1/256 | 0 .. 32767 | design: docs/design/backup-fcs.md section 4 | reviewed | Pitch rate damping: longitudinal axis (Q15) per gyro count |
| `BCU_KP` | `878` |  | azos_s32 | 1/256 | 0 .. 32767 | design: docs/design/backup-fcs.md section 4 | reviewed | Roll rate damping: lateral axis (Q15) per gyro count |
| `BCU_KR` | `1464` |  | azos_s32 | 1/256 | 0 .. 32767 | design: docs/design/backup-fcs.md section 4 | reviewed | Yaw rate damping: pedal axis (Q15) per gyro count |
| `BCU_KFF` | `154` |  | azos_s32 | 1/256 | 0 .. 32767 | design: docs/design/backup-fcs.md section 4 | reviewed | Collective to pedal feedforward: pedal per unit of collective above the middle |
| `BCU_MIX_COLL` | `19660` |  | azos_s32 | Q15 | 0 .. 32767 | design: docs/design/control-law-design.md section 5 (mixing) | reviewed | Servo travel used by the collective (0.6) |
| `BCU_MIX_CYC` | `13107` |  | azos_s32 | Q15 | 0 .. 32767 | design: docs/design/control-law-design.md section 5 (mixing) | reviewed | Servo travel used by the cyclic (0.4) |
| `BCU_TRIM_DIV` | `512` |  | azos_s32 | frames | 1 .. 32767 | design: docs/design/backup-fcs.md section 4 | reviewed | Trim follow-up while in standby: the trim moves by 1 / this of its error per frame |
| `BCU_TRIM_ONE` | `256` |  | azos_s32 | - | 1 .. 32767 | design: docs/design/backup-fcs.md section 4 | reviewed | Scale of the trim states: a trim is kept as Q15 times this |
| `BCU_ARM_FRAMES` | `200u` |  | azos_u32 | frames | 1 .. 65535 | design: docs/design/backup-fcs.md section 3 | reviewed | Frames with every actuator driven by a primary lane before automatic engagement is armed (1 s) |
| `BCU_ENGAGE_FRAMES` | `10u` |  | azos_u32 | frames | 1 .. 65535 | design: docs/design/backup-fcs.md section 3 | reviewed | Frames with no actuator driven by a primary lane before the unit engages by itself (50 ms) |
| `BCU_LINK_TIMEOUT_FRAMES` | `5u` |  | azos_u32 | frames | 1 .. 255 | design: docs/design/backup-fcs.md section 3 | reviewed | Frames without a valid status frame after which a channel is not heard (25 ms) |
| `BCU_SWITCH_FRAMES` | `4u` |  | azos_u32 | frames | 1 .. 255 | design: docs/design/backup-fcs.md section 3 | reviewed | Frames the guarded switch must be closed (20 ms) |
| `BCU_SWITCH_DIS_FRAMES` | `40u` |  | azos_u32 | frames | 2 .. 2000 | design: docs/design/backup-fcs.md section 3 | reviewed | Frames the guarded switch must read differently at the unit and at the MCE channels before it is reported (200 ms) |
| `BCU_RESET_FRAMES` | `100u` |  | azos_u32 | frames | 1 .. 65535 | design: docs/design/backup-fcs.md section 3 | reviewed | Frames the reset discrete must be closed on the ground (0.5 s) |
| `BCU_RESET_SEND_FRAMES` | `10u` |  | azos_u32 | frames | 1 .. 255 | design: docs/design/backup-fcs.md section 3 | reviewed | Command frames that carry the reset flag after a reset (50 ms) |
| `BCU_WOW_FRAMES` | `20u` |  | azos_u32 | frames | 1 .. 255 | design: docs/design/robustness.md section 3 | reviewed | Frames the weight-on-wheels discrete must read a new state, in a row, before the unit takes it (100 ms) |
| `BCU_SEN_BAD_FRAMES` | `4u` |  | azos_u32 | frames | 1 .. 255 | design: docs/design/robustness.md section 3 | reviewed | Frames in a row with a gyro sample out of range or with a failure status, or an inceptor position out of range, before the sensor is failed and its fault reported (20 ms) |
| `BCU_SEN_OK_FRAMES` | `40u` |  | azos_u32 | frames | 1 .. 2000 | design: docs/design/robustness.md section 3 | reviewed | Frames in a row without the condition before a failed gyro set is used again, and before any fault indication of the unit clears (200 ms) |
| `BCU_GYRO_TRIPS` | `3u` |  | azos_u32 | count | 1 .. 255 | design: docs/design/robustness.md section 3 | reviewed | Failures of the gyro set after which it stays failed until the unit is powered again |
| `BCU_INCEPT_JUMP` | `3000` |  | azos_s32 | counts | 1 .. 60000 | design: docs/design/robustness.md section 3 | reviewed | Change of an inceptor position in one frame beyond which the sample is held until the next one confirms it (10 % of travel in 5 ms) |
| `BCU_SPIKE_WINDOW` | `200u` |  | azos_u32 | frames | 1 .. 65535 | design: docs/design/robustness.md section 3 | reviewed | Window over which the held inceptor samples are counted (1 s) |
| `BCU_SPIKE_MAX` | `8u` |  | azos_u32 | count | 1 .. 65535 | design: docs/design/robustness.md section 3 | reviewed | More held inceptor samples than this in a window: intermittent inceptor sensor |
| `BCU_LINK_BAD_FRAMES` | `4u` |  | azos_u32 | frames | 1 .. 255 | design: docs/design/robustness.md section 3 | reviewed | Frames in a row in which a status frame is refused before the backup link fault is reported (20 ms) |
| `BCU_RESET_STUCK_FRAMES` | `1000u` |  | azos_u32 | frames | 1 .. 65535 | design: docs/design/robustness.md section 3 | reviewed | Frames the BACKUP RESET discrete is closed without a break before it is reported stuck (5 s) |
| `BCU_HANDBACK_FRAMES` | `40u` |  | azos_u32 | frames | 1 .. 2000 | design: docs/design/robustness.md section 3 | reviewed | Frames a heard MCE channel may still report backup mode with the unit in standby, after the reset flag, before the hand-back is reported failed (200 ms) |
| `BCU_RESUME_FRAMES` | `200u` |  | azos_u32 | frames | 1 .. 65535 | design: docs/design/robustness.md section 3 | reviewed | Frames after the start of the unit in which it takes the engagement back from the MCE channels (1 s) |
| `BCU_DIN_SWITCH` | `0x01u` | 1 | azos_u32 | - | 1 .. 255 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Discrete input: guarded BACKUP FCS switch closed |
| `BCU_DIN_WOW` | `0x02u` | 2 | azos_u32 | - | 1 .. 255 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Discrete input: weight on wheels (the unit's own switch) |
| `BCU_DIN_RESET` | `0x04u` | 4 | azos_u32 | - | 1 .. 255 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Discrete input: BACKUP RESET pressed |
| `BCU_DOUT_ENGAGED` | `0x01u` | 1 | azos_u32 | - | 1 .. 255 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Discrete output: backup engaged (BACKUP FCS warning and master warning) |
| `BCU_DOUT_FAULT` | `0x02u` | 2 | azos_u32 | - | 1 .. 255 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Discrete output: the unit has an active fault |
| `BCU_CMD_BYTES` | `12u` |  | azos_u32 | bytes | 12 .. 12 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Length of the command frame |
| `BCU_STS_BYTES` | `7u` |  | azos_u32 | bytes | 7 .. 7 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Length of a status frame |
| `BCU_SYNC_CMD` | `0xB5u` | 181 | azos_u32 | - | 0 .. 255 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | First byte of a command frame |
| `BCU_SYNC_STS` | `0x5Bu` | 91 | azos_u32 | - | 0 .. 255 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | First byte of a status frame |
| `BCU_CMD_O_SEQ` | `1u` |  | azos_u32 | - | 1 .. 1 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Command frame: offset of the sequence number |
| `BCU_CMD_O_FLAGS` | `2u` |  | azos_u32 | - | 2 .. 2 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Command frame: offset of the flags |
| `BCU_CMD_O_POS` | `3u` |  | azos_u32 | - | 3 .. 3 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Command frame: offset of the first position (FWD, LEFT, RIGHT, TAIL, 2 bytes each, most significant first) |
| `BCU_CMD_O_CRC` | `11u` |  | azos_u32 | - | 11 .. 11 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Command frame: offset of the CRC |
| `BCU_CMD_F_ENGAGE` | `0x01u` | 1 | azos_u32 | - | 1 .. 255 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Command flag: the backup is engaged |
| `BCU_CMD_F_RESET` | `0x02u` | 2 | azos_u32 | - | 1 .. 255 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Command flag: reset on the ground, go back to the lanes |
| `BCU_CMD_F_FAULT` | `0x04u` | 4 | azos_u32 | - | 1 .. 255 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Command flag: the unit has an active sensor or link fault (it is degraded) |
| `BCU_STS_O_ID` | `1u` |  | azos_u32 | - | 1 .. 1 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Status frame: offset of the identity (actuator x 4 + channel) |
| `BCU_STS_O_SEQ` | `2u` |  | azos_u32 | - | 2 .. 2 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Status frame: offset of the sequence number |
| `BCU_STS_O_FLAGS` | `3u` |  | azos_u32 | - | 3 .. 3 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Status frame: offset of the flags |
| `BCU_STS_O_POS` | `4u` |  | azos_u32 | - | 4 .. 4 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Status frame: offset of the ram position (2 bytes, most significant first) |
| `BCU_STS_O_CRC` | `6u` |  | azos_u32 | - | 6 .. 6 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Status frame: offset of the CRC |
| `BCU_STS_ID_ACT` | `4u` |  | azos_u32 | - | 4 .. 4 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Status identity: actuator x this + channel |
| `BCU_STS_F_LANE` | `0x01u` | 1 | azos_u32 | - | 1 .. 255 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Status flag: the primary lane of the channel drives it (relay closed, fresh commands, no channel failure) |
| `BCU_STS_F_BACKUP` | `0x02u` | 2 | azos_u32 | - | 1 .. 255 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Status flag: the channel is in backup mode (it follows the backup link) |
| `BCU_STS_F_FAILED` | `0x04u` | 4 | azos_u32 | - | 1 .. 255 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Status flag: the channel has a latched hardware failure |
| `BCU_STS_F_SWITCH` | `0x08u` | 8 | azos_u32 | - | 1 .. 255 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Status flag: the channel sees the guarded switch closed |
| `BCU_CRC_POLY` | `0x9Bu` | 155 | azos_u32 | - | 1 .. 255 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Polynomial of the frame CRC-8 (x^8 + x^7 + x^4 + x^3 + x + 1), most significant bit first |
| `BCU_CRC_INIT` | `0xFFu` | 255 | azos_u32 | - | 0 .. 255 | icd: docs/icd/avionics-buses.md section 11 (backup link) | reviewed | Start value of the frame CRC-8 |
| `BCU_CRC_TOP` | `0x80u` | 128 | azos_u32 | - | 0x80 .. 0x80 | definition | reviewed | Most significant bit of the CRC register |
| `BCU_LOG_N` | `16u` |  | azos_u32 | records | 4 .. 255 | assumed | assumed | Fault records kept (the oldest is overwritten) |
| `BCU_FAULT_CODES` | `32u` |  | azos_u32 | count | 13 .. 32 | design: docs/design/backup-fcs.md section 3 | reviewed | Fault codes tracked as active (one bit each) |

### params/ecu.ini

Header `apps/ecu/ecu_params.h`; domain airborne, DAL A; 232 parameters. Parameters of the engine control units (apps/ecu): frame, number formats, the engine bus and the links, discretes, self-test, sensor and switch checks, supervision, channel health and the engine control law.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `ECU_FRAME_US` | `5000u` |  | azos_u32 | us | 1000 .. 20000 | design: docs/design/engine-control-units.md section 3 | reviewed | Frame of an engine control unit channel (200 Hz) |
| `ECU_FRAME_MS` | `5u` |  | azos_u32 | ms | 1 .. 20 | design: docs/design/engine-control-units.md | reviewed | ECU_FRAME_US in milliseconds, for the fault records |
| `ECU_DT` | `0.005f` |  | azos_f32 | s | 0.001 .. 0.02 | design: docs/design/engine-control-units.md | reviewed | ECU_FRAME_US in seconds |
| `ECU_FRAMES_PER_S` | `200u` |  | azos_u32 | frames | 50 .. 1000 | design: docs/design/engine-control-units.md | reviewed | Frames per second |
| `ECU_FRAMES` | `((((azos_u32)(ms)) + (ECU_FRAME_MS / 2u)) / ECU_FRAME_MS)` |  | macro | frames |  | definition | reviewed | Frames in a time given in milliseconds, to the nearest frame |
| `ECU_LANES` | `3u` |  | azos_u32 | count | 3 .. 3 | icd: docs/icd/engine-bus.md section 1 | reviewed | Lanes that supervise the unit: one engine bus each |
| `ECU_CHANNELS` | `2u` |  | azos_u32 | count | 2 .. 2 | design: docs/design/engine-control-units.md section 2 | reviewed | Channels of a unit |
| `ECU_CAN_BYTES` | `8u` |  | azos_u32 | bytes | 8 .. 8 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Payload of an engine bus message |
| `ECU_XCH_BYTES` | `24u` |  | azos_u32 | bytes | 24 .. 24 | icd: docs/icd/engine-bus.md section 2 | reviewed | Length of a cross-channel frame |
| `ECU_XENG_BYTES` | `12u` |  | azos_u32 | bytes | 12 .. 12 | icd: docs/icd/engine-bus.md section 3 | reviewed | Length of a cross-engine frame |
| `ECU_LOG_N` | `32u` |  | azos_u32 | records | 4 .. 256 | design: docs/design/engine-control-units.md | reviewed | Fault records kept by a channel (a ring) |
| `ECU_FAULT_CODES` | `32u` |  | azos_u32 | count | 20 .. 32 | design: docs/design/engine-control-units.md | reviewed | Fault codes below this value can be recorded |
| `ECU_DETAIL_SHIFT` | `16u` |  | azos_u32 | - | 16 .. 16 | definition | reviewed | Multiplier of an index in a fault detail (index x 16 + cause) |
| `ECU_ROUND` | `0.5f` |  | azos_f32 | - | 0.5 .. 0.5 | definition | reviewed | Added before truncation to round to the nearest count |
| `ECU_HALF` | `0.5f` |  | azos_f32 | - | 0.5 .. 0.5 | definition | reviewed | Weight of each of two values in their mean |
| `ECU_MAJORITY` | `2u` |  | azos_u32 | - | 2 .. 2 | definition | reviewed | A flag is taken when 2 x (lanes that set it) >= lanes heard |
| `ECU_U16_MAX` | `65535u` |  | azos_u32 | count | 65535 .. 65535 | definition | reviewed | Largest unsigned 16-bit code |
| `ECU_S16_MAX` | `32767` |  | azos_s32 | count | 32767 .. 32767 | definition | reviewed | Largest two's complement 16-bit code |
| `ECU_U16_NONE` | `0xFFFFu` | 65535 | azos_u32 | - | 0xFFFF .. 0xFFFF | icd: docs/icd/engine-bus.md section 2 | reviewed | Unsigned reading not usable, in a link frame |
| `ECU_S16_NONE` | `0x7FFFu` | 32767 | azos_u32 | - | 0x7FFF .. 0x7FFF | icd: docs/icd/engine-bus.md section 2 | reviewed | Signed reading not usable, in a link frame |
| `ECU_SCALE_FRAC` | `(1.0f / 65535.0f)` | 1.525902e-05 | azos_f32 | 1 | 0 .. 1 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | LSB of a fraction (collective, fuel demand) in a 16-bit field |
| `ECU_SCALE_PCT` | `0.01f` |  | azos_f32 | % | 0.001 .. 0.1 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | LSB of a percentage in a 16-bit field |
| `ECU_SCALE_TEMP` | `0.1f` |  | azos_f32 | deg C | 0.01 .. 1 | icd: docs/icd/engine-bus.md section 2 | reviewed | LSB of a temperature in a 16-bit field |
| `ECU_SCALE_GOV` | `(ECU_GOV_INT_MAX / 32767.0f)` | 1.525925e-05 | azos_f32 | 1 | 0 .. 1 | icd: docs/icd/engine-bus.md section 2 | reviewed | LSB of the governor integrator in a cross-channel frame |
| `ECU_BYTE_BITS` | `8u` |  | azos_u32 | bits | 8 .. 8 | definition | reviewed | Bits per byte |
| `ECU_BYTE_MASK` | `0xFFu` | 255 | azos_u32 | - | 0xFF .. 0xFF | definition | reviewed | Mask of one byte |
| `ECU_NIBBLE_BITS` | `4u` |  | azos_u32 | bits | 4 .. 4 | definition | reviewed | Bits per nibble |
| `ECU_NIBBLE_MASK` | `0x0Fu` | 15 | azos_u32 | - | 0x0F .. 0x0F | definition | reviewed | Mask of one nibble |
| `ECU_CRC_POLY` | `0x1Du` | 29 | azos_u32 | - | 0x1D .. 0x1D | icd: docs/icd/avionics-buses.md section 3 | reviewed | CRC-8 polynomial (SAE J1850) |
| `ECU_CRC_INIT` | `0xFFu` | 255 | azos_u32 | - | 0xFF .. 0xFF | icd: docs/icd/avionics-buses.md section 3 | reviewed | CRC-8 start value |
| `ECU_CRC_XOROUT` | `0xFFu` | 255 | azos_u32 | - | 0xFF .. 0xFF | icd: docs/icd/avionics-buses.md section 3 | reviewed | Final XOR of the end-to-end CRC |
| `ECU_CRC_TOP` | `0x80u` | 128 | azos_u32 | - | 0x80 .. 0x80 | definition | reviewed | Top bit of a CRC-8 register |
| `ECU_E2E_CRC_BYTE` | `0u` |  | azos_u32 | - | 0 .. 0 | icd: docs/icd/engine-bus.md section 1 | reviewed | Byte of the CRC in a payload |
| `ECU_E2E_CTR_BYTE` | `1u` |  | azos_u32 | - | 1 .. 1 | icd: docs/icd/engine-bus.md section 1 | reviewed | Byte of the alive counter and the flags |
| `ECU_E2E_DATA_BYTE` | `2u` |  | azos_u32 | - | 2 .. 2 | icd: docs/icd/engine-bus.md section 1 | reviewed | First byte of field 0 |
| `ECU_E2E_ID_BYTES` | `2u` |  | azos_u32 | bytes | 2 .. 2 | icd: docs/icd/engine-bus.md section 1 | reviewed | Bytes of the data ID in the CRC |
| `ECU_E2E_COUNTER_MAX` | `14u` |  | azos_u32 | count | 14 .. 14 | icd: docs/icd/engine-bus.md section 1 | reviewed | Largest alive counter (15 never sent) |
| `ECU_E2E_COUNTER_MOD` | `15u` |  | azos_u32 | count | 15 .. 15 | icd: docs/icd/engine-bus.md section 1 | reviewed | Modulus of the alive counter |
| `ECU_E2E_MAX_DELTA` | `2u` |  | azos_u32 | count | 2 .. 2 | icd: docs/icd/engine-bus.md section 1.3 | reviewed | Largest counter step accepted (one message lost) |
| `ECU_E2E_FLAGS_MASK` | `0xF0u` | 240 | azos_u32 | - | 0xF0 .. 0xF0 | icd: docs/icd/engine-bus.md section 1 | reviewed | Flags in the counter byte |
| `ECU_E2E_ID_RCI_SHIFT` | `14u` |  | azos_u32 | bits | 14 .. 14 | icd: docs/icd/engine-bus.md section 1.1 | reviewed | Shift of the lane in the data ID |
| `ECU_A825_DOC_SHIFT` | `2u` |  | azos_u32 | bits | 2 .. 2 | icd: docs/icd/engine-bus.md section 1.1 | reviewed | Shift of the data object code in the identifier |
| `ECU_FCC_BASE` | `0x08DA0000u` | 148504576 | azos_u32 | - | 0x08DA0000 .. 0x08DA0000 | icd: docs/icd/engine-bus.md section 1.1 | reviewed | Identifier base of the flight control computers (FID 27) |
| `ECU_ECU_BASE` | `0x0A620000u` | 174194688 | azos_u32 | - | 0x0A620000 .. 0x0A620000 | icd: docs/icd/engine-bus.md section 1.1 | reviewed | Identifier base of the engine control units (FID 76) |
| `ECU_DOC_SUP` | `0x500u` | 1280 | azos_u32 | - | 0x500 .. 0x500 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Data object code of the supervision of engine 1 (+1 for engine 2) |
| `ECU_DOC_STS1` | `0x580u` | 1408 | azos_u32 | - | 0x580 .. 0x580 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Data object code of status 1 (+ 2 x engine + channel) |
| `ECU_DOC_STS2` | `0x590u` | 1424 | azos_u32 | - | 0x590 .. 0x590 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Data object code of status 2 (+ 2 x engine + channel) |
| `ECU_SUP_F_VALID` | `0x10u` | 16 | azos_u32 | - | 0x10 .. 0x10 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Supervision flag: valid |
| `ECU_SUP_F_GROUND` | `0x20u` | 32 | azos_u32 | - | 0x20 .. 0x20 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Supervision flag: on ground |
| `ECU_SUP_F_IDLE` | `0x40u` | 64 | azos_u32 | - | 0x40 .. 0x40 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Supervision flag: idle request |
| `ECU_SUP_F_INHIBIT` | `0x80u` | 128 | azos_u32 | - | 0x80 .. 0x80 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Supervision flag: start inhibit |
| `ECU_SEL_TRAIN_MASK` | `0x3u` | 3 | azos_u32 | - | 0x3 .. 0x3 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | OEI training bits of the selection word |
| `ECU_STS_F_VALID` | `0x10u` | 16 | azos_u32 | - | 0x10 .. 0x10 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Status flag: valid |
| `ECU_STS_F_CONTROL` | `0x20u` | 32 | azos_u32 | - | 0x20 .. 0x20 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Status 1 flag: in control |
| `ECU_STS_F_HEALTHY` | `0x40u` | 64 | azos_u32 | - | 0x40 .. 0x40 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Status 1 flag: healthy |
| `ECU_STS_F_AUTO` | `0x80u` | 128 | azos_u32 | - | 0x80 .. 0x80 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Status 1 flag: AUTONOMOUS |
| `ECU_STS_F_LIMIT` | `0x20u` | 32 | azos_u32 | - | 0x20 .. 0x20 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Status 2 flag: a topping limit acts |
| `ECU_STS_F_REV_PASS` | `0x40u` | 64 | azos_u32 | - | 0x40 .. 0x40 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Status 2 flag: the reversion test has passed since power-up |
| `ECU_STS_F_REV_FAIL` | `0x80u` | 128 | azos_u32 | - | 0x80 .. 0x80 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Status 2 flag: the reversion test failed |
| `ECU_SW_ABORT_SHIFT` | `4u` |  | azos_u32 | bits | 4 .. 4 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | State word: shift of the abort reason |
| `ECU_SW_RELIGHT_SHIFT` | `8u` |  | azos_u32 | bits | 8 .. 8 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | State word: shift of the relight count |
| `ECU_SW_OEI` | `0x1000u` | 4096 | azos_u32 | - | 0x1000 .. 0x1000 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | State word: OEI ratings in use |
| `ECU_SW_FAILED` | `0x2000u` | 8192 | azos_u32 | - | 0x2000 .. 0x2000 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | State word: failure latched |
| `ECU_SW_OSP` | `0x4000u` | 16384 | azos_u32 | - | 0x4000 .. 0x4000 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | State word: overspeed trip latched |
| `ECU_SW_INHIBIT` | `0x8000u` | 32768 | azos_u32 | - | 0x8000 .. 0x8000 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | State word: start inhibited |
| `ECU_INFO_SW_SHIFT` | `4u` |  | azos_u32 | bits | 4 .. 4 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Information word: shift of the debounced switch |
| `ECU_INFO_GROUND` | `0x40u` | 64 | azos_u32 | - | 0x40 .. 0x40 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Information word: ground as used |
| `ECU_INFO_TRAIN_SHIFT` | `8u` |  | azos_u32 | bits | 8 .. 8 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Information word: shift of the OEI training in use |
| `ECU_INFO_XCH` | `0x400u` | 1024 | azos_u32 | - | 0x400 .. 0x400 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Information word: cross-channel link fresh |
| `ECU_INFO_XENG` | `0x800u` | 2048 | azos_u32 | - | 0x800 .. 0x800 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Information word: cross-engine link fresh |
| `ECU_INFO_CAUTION` | `0x1000u` | 4096 | azos_u32 | - | 0x1000 .. 0x1000 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Information word: caution discrete set |
| `ECU_INFO_REV` | `0x2000u` | 8192 | azos_u32 | - | 0x2000 .. 0x2000 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Information word: the transfer valve of the fuel metering unit reports the reversion |
| `ECU_INFO_TEST` | `0x4000u` | 16384 | azos_u32 | - | 0x4000 .. 0x4000 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Information word: the reversion test runs (this channel has removed its coil current, or waits for the transfer valve to come back) |
| `ECU_FW_N1` | `0x1u` | 1 | azos_u16 | - | 0x1 .. 0x1 | icd: docs/icd/engine-bus.md section 1.4 | reviewed | Fault word bit: own N1 not usable |
| `ECU_FW_N2` | `0x2u` | 2 | azos_u16 | - | 0x2 .. 0x2 | icd: docs/icd/engine-bus.md section 1.4 | reviewed | Fault word bit: own N2 not usable |
| `ECU_FW_TOT` | `0x4u` | 4 | azos_u16 | - | 0x4 .. 0x4 | icd: docs/icd/engine-bus.md section 1.4 | reviewed | Fault word bit: own TOT not usable |
| `ECU_FW_TQ` | `0x8u` | 8 | azos_u16 | - | 0x8 .. 0x8 | icd: docs/icd/engine-bus.md section 1.4 | reviewed | Fault word bit: own torque not usable |
| `ECU_FW_LEVER` | `0x10u` | 16 | azos_u16 | - | 0x10 .. 0x10 | icd: docs/icd/engine-bus.md section 1.4 | reviewed | Fault word bit: own lever not usable |
| `ECU_FW_SW` | `0x20u` | 32 | azos_u16 | - | 0x20 .. 0x20 | icd: docs/icd/engine-bus.md section 1.4 | reviewed | Fault word bit: both switch contacts closed |
| `ECU_FW_XCH` | `0x40u` | 64 | azos_u16 | - | 0x40 .. 0x40 | icd: docs/icd/engine-bus.md section 1.4 | reviewed | Fault word bit: cross-channel link lost |
| `ECU_FW_XENG` | `0x80u` | 128 | azos_u16 | - | 0x80 .. 0x80 | icd: docs/icd/engine-bus.md section 1.4 | reviewed | Fault word bit: cross-engine link lost |
| `ECU_FW_LANES` | `0x100u` | 256 | azos_u16 | - | 0x100 .. 0x100 | icd: docs/icd/engine-bus.md section 1.4 | reviewed | Fault word bit: no lane heard |
| `ECU_FW_DRIVE` | `0x200u` | 512 | azos_u16 | - | 0x200 .. 0x200 | icd: docs/icd/engine-bus.md section 1.4 | reviewed | Fault word bit: coil drive fault |
| `ECU_FW_BIT` | `0x400u` | 1024 | azos_u16 | - | 0x400 .. 0x400 | icd: docs/icd/engine-bus.md section 1.4 | reviewed | Fault word bit: self-test failed |
| `ECU_FW_PARTNER` | `0x800u` | 2048 | azos_u16 | - | 0x800 .. 0x800 | icd: docs/icd/engine-bus.md section 1.4 | reviewed | Fault word bit: partner not healthy |
| `ECU_STS1_FRAMES` | `2u` |  | azos_u32 | frames | 1 .. 20 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Frames between two status 1 messages (10 ms) |
| `ECU_STS2_FRAMES` | `4u` |  | azos_u32 | frames | 1 .. 40 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Frames between two status 2 messages (20 ms) |
| `ECU_TQ_MARGIN_NONE` | `100.0f` |  | azos_f32 | % | 100 .. 100 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Torque margin reported when the engine does not deliver power |
| `ECU_SYNC_XCH` | `0xC5u` | 197 | azos_u32 | - | 0xC5 .. 0xC5 | icd: docs/icd/engine-bus.md section 2 | reviewed | Sync byte of a cross-channel frame |
| `ECU_SYNC_XENG` | `0x3Au` | 58 | azos_u32 | - | 0x3A .. 0x3A | icd: docs/icd/engine-bus.md section 3 | reviewed | Sync byte of a cross-engine frame |
| `ECU_XCH_F_CONTROL` | `0x01u` | 1 | azos_u32 | - | 0x01 .. 0x01 | icd: docs/icd/engine-bus.md section 2 | reviewed | Cross-channel flag: in control |
| `ECU_XCH_F_HEALTHY` | `0x02u` | 2 | azos_u32 | - | 0x02 .. 0x02 | icd: docs/icd/engine-bus.md section 2 | reviewed | Cross-channel flag: healthy |
| `ECU_XCH_F_AUTO` | `0x04u` | 4 | azos_u32 | - | 0x04 .. 0x04 | icd: docs/icd/engine-bus.md section 2 | reviewed | Cross-channel flag: AUTONOMOUS |
| `ECU_XCH_F_GOV` | `0x08u` | 8 | azos_u32 | - | 0x08 .. 0x08 | icd: docs/icd/engine-bus.md section 2 | reviewed | Cross-channel flag: governor on |
| `ECU_XCH_F_OEI` | `0x10u` | 16 | azos_u32 | - | 0x10 .. 0x10 | icd: docs/icd/engine-bus.md section 2 | reviewed | Cross-channel flag: OEI |
| `ECU_XCH_F_FAILED` | `0x20u` | 32 | azos_u32 | - | 0x20 .. 0x20 | icd: docs/icd/engine-bus.md section 2 | reviewed | Cross-channel flag: failure latched |
| `ECU_XCH_REV_PASS` | `0x01u` | 1 | azos_u32 | - | 0x01 .. 0x01 | icd: docs/icd/engine-bus.md section 2 | reviewed | Cross-channel frame, reversion byte: the test has passed since power-up |
| `ECU_XCH_REV_FAIL` | `0x02u` | 2 | azos_u32 | - | 0x02 .. 0x02 | icd: docs/icd/engine-bus.md section 2 | reviewed | Cross-channel frame, reversion byte: the test failed |
| `ECU_XCH_REV_RUN` | `0x04u` | 4 | azos_u32 | - | 0x04 .. 0x04 | icd: docs/icd/engine-bus.md section 2 | reviewed | Cross-channel frame, reversion byte: the test runs |
| `ECU_XCH_REV_DUE` | `0x08u` | 8 | azos_u32 | - | 0x08 .. 0x08 | icd: docs/icd/engine-bus.md section 2 | reviewed | Cross-channel frame, reversion byte: the test of this start has not been done |
| `ECU_XCH_REV_SKIP_SHIFT` | `4u` |  | azos_u32 | bits | 4 .. 4 | icd: docs/icd/engine-bus.md section 2 | reviewed | Cross-channel frame, reversion byte: position of the count of starts in a row taken to FLY without a passed test (4 bits, saturating) |
| `ECU_XENG_F_CONTROL` | `0x01u` | 1 | azos_u32 | - | 0x01 .. 0x01 | icd: docs/icd/engine-bus.md section 3 | reviewed | Cross-engine flag: in control |
| `ECU_XENG_F_DELIVER` | `0x02u` | 2 | azos_u32 | - | 0x02 .. 0x02 | icd: docs/icd/engine-bus.md section 3 | reviewed | Cross-engine flag: delivering power |
| `ECU_XENG_F_DATA` | `0x04u` | 4 | azos_u32 | - | 0x04 .. 0x04 | icd: docs/icd/engine-bus.md section 3 | reviewed | Cross-engine flag: N1 and torque usable |
| `ECU_XCH_STALE_FRAMES` | `4u` |  | azos_u32 | frames | 2 .. 40 | icd: docs/icd/engine-bus.md section 2 | reviewed | The partner's frame is lost after this long without a new one (20 ms) |
| `ECU_XENG_STALE_FRAMES` | `4u` |  | azos_u32 | frames | 2 .. 40 | icd: docs/icd/engine-bus.md section 3 | reviewed | The other unit's frame is lost after this long without a new one (20 ms) |
| `ECU_DIN_SW_IDLE` | `0x01u` | 1 | azos_u32 | - | 0x01 .. 0x01 | icd: docs/icd/engine-bus.md section 4 | reviewed | Discrete input: engine switch IDLE contact closed |
| `ECU_DIN_SW_FLY` | `0x02u` | 2 | azos_u32 | - | 0x02 .. 0x02 | icd: docs/icd/engine-bus.md section 4 | reviewed | Discrete input: engine switch FLY contact closed |
| `ECU_DIN_WOW` | `0x04u` | 4 | azos_u32 | - | 0x04 .. 0x04 | icd: docs/icd/engine-bus.md section 4 | reviewed | Discrete input: weight on wheels |
| `ECU_DIN_SELECTED` | `0x08u` | 8 | azos_u32 | - | 0x08 .. 0x08 | icd: docs/icd/engine-bus.md section 4 | reviewed | Discrete input: the selection logic has this channel in control |
| `ECU_DIN_PARTNER_OK` | `0x10u` | 16 | azos_u32 | - | 0x10 .. 0x10 | icd: docs/icd/engine-bus.md section 4 | reviewed | Discrete input: the partner's HEALTHY discrete |
| `ECU_DIN_ENG2` | `0x20u` | 32 | azos_u32 | - | 0x20 .. 0x20 | icd: docs/icd/engine-bus.md section 4 | reviewed | Discrete input: pin programming: engine 2 |
| `ECU_DIN_CHB` | `0x40u` | 64 | azos_u32 | - | 0x40 .. 0x40 | icd: docs/icd/engine-bus.md section 4 | reviewed | Discrete input: pin programming: channel B |
| `ECU_DIN_REV` | `0x80u` | 128 | azos_u32 | - | 0x80 .. 0x80 | icd: docs/icd/engine-bus.md section 4 | reviewed | Discrete input: fuel metering unit transfer valve on its reversion governor |
| `ECU_DOUT_DRIVE` | `0x01u` | 1 | azos_u32 | - | 0x01 .. 0x01 | icd: docs/icd/engine-bus.md section 4 | reviewed | Discrete output: energise the own coil of the torque motor |
| `ECU_DOUT_HEALTHY` | `0x02u` | 2 | azos_u32 | - | 0x02 .. 0x02 | icd: docs/icd/engine-bus.md section 4 | reviewed | Discrete output: HEALTHY |
| `ECU_DOUT_VALVE` | `0x04u` | 4 | azos_u32 | - | 0x04 .. 0x04 | icd: docs/icd/engine-bus.md section 4 | reviewed | Discrete output: open the shut-off valve |
| `ECU_DOUT_STARTER` | `0x08u` | 8 | azos_u32 | - | 0x08 .. 0x08 | icd: docs/icd/engine-bus.md section 4 | reviewed | Discrete output: starter |
| `ECU_DOUT_IGN` | `0x10u` | 16 | azos_u32 | - | 0x10 .. 0x10 | icd: docs/icd/engine-bus.md section 4 | reviewed | Discrete output: igniters |
| `ECU_DOUT_CAUTION` | `0x20u` | 32 | azos_u32 | - | 0x20 .. 0x20 | icd: docs/icd/engine-bus.md section 4 | reviewed | Discrete output: caution discrete to the engine annunciator |
| `ECU_DOUT_TEST` | `0x40u` | 64 | azos_u32 | - | 0x40 .. 0x40 | icd: docs/icd/engine-bus.md section 4 | reviewed | Discrete output: reversion test running, to the engine annunciator (holds the master caution input of the ENG n FUEL REV lamp off, on the ground, for a bounded time) |
| `ECU_PBIT_FRAMES` | `ECU_FRAMES(100u)` | 20 | azos_u32 | frames | 1 .. 200 | design: docs/design/engine-control-units.md section 3 | reviewed | Length of the power-up self-test (100 ms) |
| `ECU_KAT_PAYLOAD` | `{ 0x00, 0x50, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06 }` |  | azos_u8[] | - | (type) | icd: docs/icd/avionics-buses.md section 3 | reviewed | Known-answer test: the payload of the ICD's verified end-to-end vector |
| `ECU_KAT_DID` | `0x1234u` | 4660 | azos_u32 | - | 0x1234 .. 0x1234 | icd: docs/icd/avionics-buses.md section 3 | reviewed | Known-answer test: its data ID |
| `ECU_KAT_CRC` | `0x96u` | 150 | azos_u32 | - | 0x96 .. 0x96 | icd: docs/icd/avionics-buses.md section 3 | reviewed | Known-answer test: its CRC |
| `ECU_KAT_F` | `{ 1.0f, 3.0f, 2.0f }` |  | azos_f32[] | - | 1 .. 3 | definition | reviewed | Known-answer test: three values for the median |
| `ECU_KAT_F_LAST` | `2u` |  | azos_u32 | - | 2 .. 2 | definition | reviewed | Index of the last value of ECU_KAT_F |
| `ECU_KAT_F_MED` | `2.0f` |  | azos_f32 | - | 2 .. 2 | definition | reviewed | Known-answer test: the median of ECU_KAT_F |
| `ECU_N1_MIN` | `(-5.0f)` | -5.0 | azos_f32 | % | -10.0 .. 0 | icd: docs/icd/engine-bus.md section 4 | reviewed | Lowest valid reading of the N1 sensor |
| `ECU_N1_MAX` | `130.0f` |  | azos_f32 | % | 65.0 .. 260.0 | icd: docs/icd/engine-bus.md section 4 | reviewed | Highest valid reading of the N1 sensor |
| `ECU_N2_MIN` | `(-5.0f)` | -5.0 | azos_f32 | % | -10.0 .. 0 | icd: docs/icd/engine-bus.md section 4 | reviewed | Lowest valid reading of the N2 sensor |
| `ECU_N2_MAX` | `160.0f` |  | azos_f32 | % | 80.0 .. 320.0 | icd: docs/icd/engine-bus.md section 4 | reviewed | Highest valid reading of the N2 sensor |
| `ECU_TOT_MIN` | `(-60.0f)` | -60.0 | azos_f32 | deg C | -120.0 .. 0 | icd: docs/icd/engine-bus.md section 4 | reviewed | Lowest valid reading of the TOT sensor |
| `ECU_TOT_MAX` | `1200.0f` |  | azos_f32 | deg C | 600.0 .. 2400.0 | icd: docs/icd/engine-bus.md section 4 | reviewed | Highest valid reading of the TOT sensor |
| `ECU_TQ_MIN` | `(-10.0f)` | -10.0 | azos_f32 | % | -20.0 .. 0 | icd: docs/icd/engine-bus.md section 4 | reviewed | Lowest valid reading of the torque sensor |
| `ECU_TQ_MAX` | `200.0f` |  | azos_f32 | % | 100.0 .. 400.0 | icd: docs/icd/engine-bus.md section 4 | reviewed | Highest valid reading of the torque sensor |
| `ECU_LEVER_MIN` | `(-0.05f)` | -0.05 | azos_f32 | 1 | -0.1 .. 0 | icd: docs/icd/engine-bus.md section 4 | reviewed | Lowest valid reading of the collective lever sensor |
| `ECU_LEVER_MAX` | `1.05f` |  | azos_f32 | 1 | 0.525 .. 2.1 | icd: docs/icd/engine-bus.md section 4 | reviewed | Highest valid reading of the collective lever sensor |
| `ECU_SENS_STALE_FRAMES` | `ECU_FRAMES(20u)` | 4 | azos_u32 | frames | 2 .. 40 | design: docs/design/engine-control-units.md section 7.2 | reviewed | A sensor without a new conversion for this long is not usable (20 ms) |
| `ECU_SENS_OK_FRAMES` | `ECU_FRAMES(100u)` | 20 | azos_u32 | frames | 1 .. 400 | design: docs/design/engine-control-units.md section 7.2 | reviewed | Good readings in a row before a sensor is usable again (100 ms) |
| `ECU_SW_FRAMES` | `ECU_FRAMES(100u)` | 20 | azos_u32 | frames | 1 .. 100 | design: docs/design/engine-control-units.md section 7.1 | reviewed | A new engine switch position is taken after it has been read this long (100 ms) |
| `ECU_SW_BOTH_FRAMES` | `ECU_FRAMES(100u)` | 20 | azos_u32 | frames | 1 .. 100 | design: docs/design/engine-control-units.md section 7.1 | reviewed | Both contacts closed for this long is recorded (100 ms) |
| `ECU_WOW_FRAMES` | `ECU_FRAMES(50u)` | 10 | azos_u32 | frames | 1 .. 100 | design: docs/design/engine-control-units.md section 4 | reviewed | A new weight-on-wheels state is taken after it has been read this long, both ways (50 ms) |
| `ECU_SUP_STALE_FRAMES` | `ECU_FRAMES(20u)` | 4 | azos_u32 | frames | 2 .. 40 | icd: docs/icd/engine-bus.md section 1.3 | reviewed | A lane's supervision is fresh for this long after its last accepted frame (20 ms) |
| `ECU_LANES_LOST_FRAMES` | `ECU_FRAMES(100u)` | 20 | azos_u32 | frames | 4 .. 400 | design: docs/design/engine-control-units.md section 4 | reviewed | No fresh lane for this long: AUTONOMOUS (100 ms) |
| `ECU_LANES_BACK_FRAMES` | `ECU_FRAMES(500u)` | 100 | azos_u32 | frames | 4 .. 2000 | design: docs/design/engine-control-units.md section 4 | reviewed | A fresh lane for this long: back to SUPERVISED (500 ms) |
| `ECU_SUP_COLL_MIN` | `(-0.05f)` | -0.05 | azos_f32 | 1 | -0.1 .. 0 | icd: docs/icd/engine-bus.md section 1.3 | reviewed | Lowest collective accepted from a lane |
| `ECU_SUP_COLL_MAX` | `1.05f` |  | azos_f32 | 1 | 1 .. 1.1 | icd: docs/icd/engine-bus.md section 1.3 | reviewed | Highest collective accepted from a lane |
| `ECU_NR_REF_MIN` | `95.0f` |  | azos_f32 | % | 95 .. 95 | design: docs/design/engine-control-units.md section 9 | reviewed | Lowest NR reference accepted from a lane |
| `ECU_NR_REF_MAX` | `105.0f` |  | azos_f32 | % | 105 .. 105 | design: docs/design/engine-control-units.md section 9 | reviewed | Highest NR reference accepted from a lane |
| `ECU_NR_REF_AUTO` | `100.0f` |  | azos_f32 | % | 100 .. 100 | design: docs/design/engine-control-units.md section 4 | reviewed | NR reference when the unit governs alone |
| `ECU_DRIVE_TOL` | `0.05f` |  | azos_f32 | 1 | 0.01 .. 0.2 | design: docs/design/engine-control-units.md section 6 | reviewed | Largest difference between the coil current read back and the demand |
| `ECU_DRIVE_FRAMES` | `ECU_FRAMES(20u)` | 4 | azos_u32 | frames | 1 .. 40 | design: docs/design/engine-control-units.md section 6 | reviewed | Persistence of the coil drive fault (20 ms) |
| `ECU_CAUTION_FRAMES` | `ECU_FRAMES(200u)` | 40 | azos_u32 | frames | 1 .. 400 | design: docs/design/engine-control-units.md section 8.1 | reviewed | The partner not healthy for this long sets the caution discrete (200 ms) |
| `ECU_REV_WAIT_FRAMES` | `ECU_FRAMES(10000u)` | 2000 | azos_u32 | frames | 200 .. 12000 | design: docs/design/engine-control-units.md section 8 | reviewed | Time at ground idle with the switch at IDLE before the reversion test begins (10 s) |
| `ECU_REV_OPEN_FRAMES` | `ECU_FRAMES(3000u)` | 600 | azos_u32 | frames | 200 .. 2000 | design: docs/design/engine-control-units.md section 8 | reviewed | Time the channel in control keeps its coil current removed in the reversion test (3 s) |
| `ECU_REV_SW_FRAMES` | `ECU_FRAMES(500u)` | 100 | azos_u32 | frames | 20 .. 400 | assumed: docs/design/assumed-data.md (engine control units) | assumed | Time allowed for the transfer valve to report its new position, both ways, in the reversion test (500 ms) |
| `ECU_REV_N1_FLOOR` | `60.0f` |  | azos_f32 | % | 56 .. 68 | design: docs/design/engine-control-units.md section 8 | reviewed | N1 below which the reversion test is stopped at once and counted as failed |
| `ECU_REV_LEVER_MAX` | `0.05f` |  | azos_f32 | 1 | 0.01 .. 0.15 | design: docs/design/engine-control-units.md section 8 | reviewed | Collective lever position above which the reversion test does not begin and is aborted |
| `ECU_REV_SKIP_MAX` | `15u` |  | azos_u32 | starts | 15 .. 15 | icd: docs/icd/engine-bus.md section 2 | reviewed | Largest count of starts in a row taken to FLY without a passed reversion test |
| `ECU_N1_FUEL_ON` | `12.0f` |  | azos_f32 | % | 5 .. 30 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_N1_FUEL_ON in params/fcs_engine.ini) | reviewed | N1 at which start fuel and ignition come on |
| `ECU_N1_STARTER_OFF` | `50.0f` |  | azos_f32 | % | 30 .. 65 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_N1_STARTER_OFF in params/fcs_engine.ini) | reviewed | N1 above which the starter is cut |
| `ECU_N1_IDLE_REACHED` | `66.0f` |  | azos_f32 | % | 55 .. 75 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_N1_IDLE_REACHED in params/fcs_engine.ini) | reviewed | N1 at which a start is complete (and an engine counts as running) |
| `ECU_TOT_LIGHTOFF` | `300.0f` |  | azos_f32 | deg C | 100 .. 500 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_TOT_LIGHTOFF in params/fcs_engine.ini) | reviewed | TOT rise that shows light-off |
| `ECU_TOT_START_MAX` | `819.0f` |  | azos_f32 | deg C | 600 .. 900 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_TOT_START_MAX in params/fcs_engine.ini) | reviewed | TOT limit during a start (hot start) |
| `ECU_N1_HUNG_RISE` | `1.0f` |  | azos_f32 | % | 0.1 .. 5 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_N1_HUNG_RISE in params/fcs_engine.ini) | reviewed | Least N1 rise in a window of ECU_HUNG_FRAMES (hung start) |
| `ECU_CRANK_FRAMES` | `ECU_FRAMES(15000u)` | 3000 | azos_u32 | frames | 1 .. 10000 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_CRANK_FRAMES in params/fcs_engine.ini) | reviewed | Longest crank before light-off speed (15 s) |
| `ECU_LIGHTOFF_FRAMES` | `ECU_FRAMES(10000u)` | 2000 | azos_u32 | frames | 1 .. 10000 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_LIGHTOFF_FRAMES in params/fcs_engine.ini) | reviewed | Longest wait for light-off (10 s) |
| `ECU_HUNG_FRAMES` | `ECU_FRAMES(10000u)` | 2000 | azos_u32 | frames | 1 .. 10000 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_HUNG_FRAMES in params/fcs_engine.ini) | reviewed | Window of the hung start check (10 s) |
| `ECU_START_FRAMES` | `ECU_FRAMES(45000u)` | 9000 | azos_u32 | frames | 1 .. 20000 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_START_FRAMES in params/fcs_engine.ini) | reviewed | Longest start (45 s) |
| `ECU_MOTOR_FRAMES` | `ECU_FRAMES(10000u)` | 2000 | azos_u32 | frames | 1 .. 10000 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_MOTOR_FRAMES in params/fcs_engine.ini) | reviewed | Dry motoring after an aborted start (10 s) |
| `ECU_WF_START` | `0.12f` |  | azos_f32 | 1 | 0.05 .. 0.3 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_WF_START in params/fcs_engine.ini) | reviewed | Fuel at light-off |
| `ECU_WF_START_RAMP` | `0.02f` |  | azos_f32 | 1/s | 0.005 .. 0.1 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_WF_START_RAMP in params/fcs_engine.ini) | reviewed | Fuel rise during a start |
| `ECU_ACCEL_N1_IDLE` | `60.0f` |  | azos_f32 | % | 50 .. 66 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_ACCEL_N1_IDLE in params/fcs_engine.ini) | reviewed | N1 above which the acceleration closes on the idle N1 |
| `ECU_ACCEL_IDLE_GAIN` | `10.0f` |  | azos_f32 | 1/s | 1 .. 50 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_ACCEL_IDLE_GAIN in params/fcs_engine.ini) | reviewed | Gain of that closing |
| `ECU_N1_IDLE_REF` | `70.0f` |  | azos_f32 | % | 60 .. 80 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_N1_IDLE_REF in params/fcs_engine.ini) | reviewed | Ground idle N1 |
| `ECU_K_IDLE_P` | `0.01f` |  | azos_f32 | 1/% | 0.001 .. 0.1 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_K_IDLE_P in params/fcs_engine.ini) | reviewed | Idle governor proportional gain |
| `ECU_K_IDLE_I` | `0.02f` |  | azos_f32 | 1/(% s) | 0.001 .. 0.1 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_K_IDLE_I in params/fcs_engine.ini) | reviewed | Idle governor integral gain |
| `ECU_IDLE_INT_MIN` | `0.1f` |  | azos_f32 | 1 | 0 .. 0.5 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_IDLE_INT_MIN in params/fcs_engine.ini) | reviewed | Idle governor integrator, lowest |
| `ECU_IDLE_INT_MAX` | `0.6f` |  | azos_f32 | 1 | 0.3 .. 1 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_IDLE_INT_MAX in params/fcs_engine.ini) | reviewed | Idle governor integrator, highest |
| `ECU_WF_RESUME_IDLE` | `0.3f` |  | azos_f32 | 1 | 0.1 .. 0.6 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_WF_RESUME_IDLE in params/fcs_engine.ini) | reviewed | Fuel when control of an engine running at idle is resumed |
| `ECU_NR_RAMP` | `5.0f` |  | azos_f32 | %/s | 1 .. 20 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_NR_RAMP in params/fcs_engine.ini) | reviewed | Rise of the governor reference at run-up |
| `ECU_NR_DOT_TAU` | `0.05f` |  | azos_f32 | s | 0.01 .. 0.5 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_NR_DOT_TAU in params/fcs_engine.ini) | reviewed | Time constant of the N2 rate filter |
| `ECU_K_GOV_P` | `0.03f` |  | azos_f32 | 1/% | 0.005 .. 0.2 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_K_GOV_P in params/fcs_engine.ini) | reviewed | N2 governor proportional gain |
| `ECU_K_GOV_I` | `0.04f` |  | azos_f32 | 1/(% s) | 0.005 .. 0.2 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_K_GOV_I in params/fcs_engine.ini) | reviewed | N2 governor integral gain |
| `ECU_K_GOV_D` | `0.02f` |  | azos_f32 | s/% | 0 .. 0.1 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_K_GOV_D in params/fcs_engine.ini) | reviewed | N2 governor rate damping |
| `ECU_GOV_INT_MAX` | `0.5f` |  | azos_f32 | 1 | 0.1 .. 1 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_GOV_INT_MAX in params/fcs_engine.ini) | reviewed | N2 governor integrator limit |
| `ECU_WF_FF0` | `0.47f` |  | azos_f32 | 1 | 0.2 .. 0.7 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_WF_FF0 in params/fcs_engine.ini) | reviewed | Feedforward fuel at the collective down |
| `ECU_WF_FF1` | `0.36f` |  | azos_f32 | 1 | 0.1 .. 0.6 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_WF_FF1 in params/fcs_engine.ini) | reviewed | Feedforward fuel per unit collective (anticipation) |
| `ECU_WF_ACC` | `0.5f` |  | azos_f32 | 1/s | 0.1 .. 2 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_WF_ACC in params/fcs_engine.ini) | reviewed | Largest fuel rise while running |
| `ECU_WF_DEC` | `0.8f` |  | azos_f32 | 1/s | 0.1 .. 2 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_WF_DEC in params/fcs_engine.ini) | reviewed | Largest fuel fall while running |
| `ECU_WF_MIN_RUN` | `0.18f` |  | azos_f32 | 1 | 0.05 .. 0.3 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_WF_MIN_RUN in params/fcs_engine.ini) | reviewed | Least fuel while running (flame-out margin) |
| `ECU_K_SHARE` | `0.002f` |  | azos_f32 | 1/% | 0 .. 0.02 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_K_SHARE in params/fcs_engine.ini) | reviewed | Torque sharing gain |
| `ECU_SHARE_MAX` | `0.05f` |  | azos_f32 | 1 | 0 .. 0.2 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_SHARE_MAX in params/fcs_engine.ini) | reviewed | Largest sharing fuel |
| `ECU_SHARE_N1_MIN` | `75.0f` |  | azos_f32 | % | 60 .. 90 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_SHARE_N1_MIN in params/fcs_engine.ini) | reviewed | The other engine's least N1 for sharing |
| `ECU_K_SHARE_I` | `0.004f` |  | azos_f32 | 1/(% s) | 0 .. 0.05 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_K_SHARE_I in params/fcs_engine.ini) | reviewed | Sharing integral gain |
| `ECU_SHARE_DIFF_MAX` | `20.0f` |  | azos_f32 | % | 1 .. 50 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_SHARE_DIFF_MAX in params/fcs_engine.ini) | reviewed | Largest torque difference the sharing integral takes |
| `ECU_N1_FLT_IDLE` | `65.0f` |  | azos_f32 | % | 55 .. 75 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_N1_FLT_IDLE in params/fcs_engine.ini) | reviewed | Flight idle N1 (floor of the governed fuel; idle request) |
| `ECU_K_LIM` | `0.004f` |  | azos_f32 | 1 | 0.001 .. 0.02 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_K_LIM in params/fcs_engine.ini) | reviewed | Topping loop gain |
| `ECU_LIM_N1_SCALE` | `2.0f` |  | azos_f32 | 1/% | 0.1 .. 10 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_LIM_N1_SCALE in params/fcs_engine.ini) | reviewed | Scale of the N1 margin in the topping loops |
| `ECU_LIM_TOT_SCALE` | `0.1f` |  | azos_f32 | 1/deg C | 0.01 .. 1 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_LIM_TOT_SCALE in params/fcs_engine.ini) | reviewed | Scale of the TOT margin |
| `ECU_LIM_TQ_SCALE` | `0.25f` |  | azos_f32 | 1/% | 0.01 .. 2 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_LIM_TQ_SCALE in params/fcs_engine.ini) | reviewed | Scale of the torque margin |
| `ECU_AEO_N1_MAX` | `100.0f` |  | azos_f32 | % | 95 .. 105 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_AEO_N1_MAX in params/fcs_engine.ini) | reviewed | N1 limit, all engines operating |
| `ECU_AEO_TOT_MAX` | `897.0f` |  | azos_f32 | deg C | 800 .. 950 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_AEO_TOT_MAX in params/fcs_engine.ini) | reviewed | TOT limit, all engines operating |
| `ECU_AEO_TQ_MAX` | `78.0f` |  | azos_f32 | % | 60 .. 100 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_AEO_TQ_MAX in params/fcs_engine.ini) | reviewed | Torque limit per engine, all engines operating |
| `ECU_OEI_N1_MAX` | `105.0f` |  | azos_f32 | % | 100 .. 110 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_OEI_N1_MAX in params/fcs_engine.ini) | reviewed | N1 limit, one engine inoperative |
| `ECU_OEI_TOT_MAX` | `1024.0f` |  | azos_f32 | deg C | 900 .. 1100 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_OEI_TOT_MAX in params/fcs_engine.ini) | reviewed | TOT limit, one engine inoperative |
| `ECU_OEI_TQ_MAX` | `128.0f` |  | azos_f32 | % | 100 .. 150 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_OEI_TQ_MAX in params/fcs_engine.ini) | reviewed | Torque limit, one engine inoperative |
| `ECU_N2_TOP` | `108.0f` |  | azos_f32 | % | 104 .. 115 | design: docs/design/engine-control-units.md section 5 (FCS_DRV_N2_TOP) | reviewed | N2 above which the N2 topping loop limits the fuel |
| `ECU_K_N2_TOP` | `0.008f` |  | azos_f32 | 1/% | 0.001 .. 0.05 | design: docs/design/engine-control-units.md section 5 (FCS_DRV_K_N2_TOP) | reviewed | Gain of the N2 topping loop |
| `ECU_N1_RUNNING_MIN` | `55.0f` |  | azos_f32 | % | 40 .. 65 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_N1_RUNNING_MIN in params/fcs_engine.ini) | reviewed | N1 below which a running engine has failed |
| `ECU_ENGAGE_TQ` | `10.0f` |  | azos_f32 | % | 2 .. 25 | design: docs/design/engine-control-units.md section 5 | reviewed | Own torque below which the engine is taken as not yet driving the rotor: the governed speed is then the higher of its own N2 and the N2 of the other engine when that one delivers power (the rotor speed) |
| `ECU_N1_TOP_MARGIN` | `0.2f` |  | azos_f32 | % | 0 .. 1 | design: docs/design/engine-control-units.md section 10.5 | reviewed | N1 below its active limit at which the N1 topping loop holds the engine |
| `ECU_TQ_TRANS_BAND` | `2.0f` |  | azos_f32 | % | 0.5 .. 5 | assumed: docs/design/assumed-data.md (engine control units) | assumed | Transient allowance: torque above its active limit that may not last ECU_TQ_TRANS_S |
| `ECU_TQ_TRANS_S` | `0.5f` |  | azos_f32 | s | 0.1 .. 2 | assumed: docs/design/assumed-data.md (engine control units) | assumed | Transient allowance: longest time the torque may stay above its limit + ECU_TQ_TRANS_BAND |
| `ECU_TQ_TRANS_PEAK` | `11.0f` |  | azos_f32 | % | 1 .. 15 | assumed: docs/design/assumed-data.md (engine control units) | assumed | Regression guard of the test suite: the torque shall not pass its active limit by more than this in any test case |
| `ECU_FAIL_FRAMES` | `ECU_FRAMES(300u)` | 60 | azos_u32 | frames | 1 .. 400 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_FAIL_FRAMES in params/fcs_engine.ini) | reviewed | Persistence of the failure detection (0.3 s) |
| `ECU_RELIGHT_FRAMES` | `ECU_FRAMES(10000u)` | 2000 | azos_u32 | frames | 1 .. 10000 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_RELIGHT_FRAMES in params/fcs_engine.ini) | reviewed | Longest relight (10 s) |
| `ECU_N1_RELIGHT_MIN` | `15.0f` |  | azos_f32 | % | 5 .. 30 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_N1_RELIGHT_MIN in params/fcs_engine.ini) | reviewed | N1 below which a relight is given up |
| `ECU_WF_RELIGHT` | `0.3f` |  | azos_f32 | 1 | 0.1 .. 0.6 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_WF_RELIGHT in params/fcs_engine.ini) | reviewed | Fuel at the start of a relight |
| `ECU_WF_RELIGHT_RAMP` | `0.1f` |  | azos_f32 | 1/s | 0.01 .. 0.5 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_WF_RELIGHT_RAMP in params/fcs_engine.ini) | reviewed | Fuel rise during a relight |
| `ECU_WF_RELIGHT_MAX` | `0.6f` |  | azos_f32 | 1 | 0.3 .. 1 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_WF_RELIGHT_MAX in params/fcs_engine.ini) | reviewed | Largest relight fuel |
| `ECU_N1_STOPPED` | `8.0f` |  | azos_f32 | % | 1 .. 15 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_N1_STOPPED in params/fcs_engine.ini) | reviewed | N1 below which a shut-down engine is OFF |
| `ECU_OEI_EXIT_SHARE` | `0.8f` |  | azos_f32 | 1 | 0.5 .. 1 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_OEI_EXIT_SHARE in params/fcs_engine.ini) | reviewed | OEI ends when the other engine's torque is this share of own |
| `ECU_OEI_SPLIT_SHARE` | `0.5f` |  | azos_f32 | 1 | 0.2 .. 0.9 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_OEI_SPLIT_SHARE in params/fcs_engine.ini) | reviewed | Losing power: the other's torque below this share of own |
| `ECU_OEI_SPLIT_TQ` | `25.0f` |  | azos_f32 | % | 5 .. 60 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_OEI_SPLIT_TQ in params/fcs_engine.ini) | reviewed | Losing power: own torque above this |
| `ECU_OEI_SPLIT_N1` | `5.0f` |  | azos_f32 | % | 1 .. 20 | design: docs/design/engine-control-units.md section 5 (the value of FCS_ENG_OEI_SPLIT_N1 in params/fcs_engine.ini) | reviewed | Losing power: the other's N1 this much below own |
| `ECU_OEI_DROOP_N2` | `97.0f` |  | azos_f32 | % | 94 .. 99 | design: docs/design/engine-control-units.md section 7.3 | reviewed | OEI by droop (no cross-engine link): N2 below this with torque above the AEO limit |
| `ECU_OEI_DROOP_FRAMES` | `ECU_FRAMES(500u)` | 100 | azos_u32 | frames | 1 .. 1000 | design: docs/design/engine-control-units.md section 7.3 | reviewed | Persistence of OEI by droop (0.5 s) |
| `ECU_OEI_DROOP_EXIT` | `1.0f` |  | azos_f32 | % | 0.5 .. 3 | design: docs/design/engine-control-units.md section 7.3 | reviewed | OEI by droop ends with N2 within this of the reference and torque below the AEO limit |
| `ECU_N2_TRIP` | `118.0f` |  | azos_f32 | % | 110 .. 125 | design: docs/design/engine-control-units.md section 5 (FCS_DRV_N2_TRIP) | reviewed | N2 overspeed trip |
| `ECU_N2_TRIP_FRAMES` | `ECU_FRAMES(10u)` | 2 | azos_u32 | frames | 1 .. 10 | design: docs/design/engine-control-units.md section 5 (FCS_DRV_N2_TRIP_MS) | reviewed | Persistence of the N2 overspeed trip (10 ms) |

### params/fcs_act.ini

Header `apps/fcs/include/fcs_act_params.h`; domain airborne, DAL A; 37 parameters. Parameters of actuator management (fcs_act.c, fcs_act_health.c and the actuator steps of fcs_bit.c), each with its unit and source.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `FCS_ACT_STALE_FRAMES` | `3u` |  | azos_u32 | - | (type) | icd: the MCE sends its status frames once per FCC frame,... | imported | Frames without a fresh, intact MCE status before the channel counts as lost |
| `FCS_ACT_BAD_FRAMES` | `3u` |  | azos_u32 | - | (type) | analysis | imported | Consecutive status frames rejected by their end-to-end check before the status counts as invalid |
| `FCS_ACT_DETAIL_STRIDE` | `16u` |  | azos_u32 | - | (type) | design: docs/design/actuators-mce.md section 5 (faults) | imported | Fault detail of a channel: actuator \* FCS_ACT_DETAIL_STRIDE + lane |
| `FCS_ACT_COUNT_MAX` | `255u` |  | azos_u32 | frames | 0 .. 255 | definition | imported | Largest value of the saturating frame counters |
| `FCS_ACT_RESET_FRAMES` | `4u` |  | azos_u32 | frames | 1 .. 255 | design: docs/design/actuators-mce.md section 5 | imported | Frames the reset request is held after an FCC reset |
| `FCS_ACT_SOLO_NONE` | `0xFFu` | 255 | azos_u32 | - | 0 .. 255 | definition | imported | Value of msg_health_to_fcs_t::act_solo when no channel test runs |
| `FCS_ACT_RATED_DDV_A` | `2.0f` |  | azos_f32 | A | 0 .. inf | design: docs/design/actuators-mce.md section 3, params/sim_actuator.ini DDV_IMAX | imported | Rated current of a DDV coil channel |
| `FCS_ACT_RATED_EMA_A` | `12.0f` |  | azos_f32 | A | 0 .. inf | design: docs/design/actuators-mce.md section 3, params/sim_actuator.ini EMA_IMAX | imported | Rated current of an EMA winding-set channel |
| `FCS_ACT_EQ_GAIN_DDV` | `0.03f` |  | azos_f32 | 1/(A s) | 0 .. inf | analysis: docs/design/actuators-mce.md section 5 (equalisation) | imported | Equalisation gain, normalised command per A of current above the median per s |
| `FCS_ACT_EQ_GAIN_EMA` | `0.0028f` |  | azos_f32 | 1/(A s) | 0 .. inf | analysis: docs/design/actuators-mce.md section 5 (equalisation) | imported | Equalisation gain (EMA): 362 A per unit of command, 1 s time constant |
| `FCS_ACT_EQ_LIMIT` | `0.01f` |  | azos_f32 | - | 0 .. inf | analysis: docs/design/actuators-mce.md section 5 (equalisation) | imported | Largest equalisation offset, normalised |
| `FCS_ACT_FF_LIMIT` | `0.5f` |  | azos_f32 | - | 0 .. 1 | design: docs/design/actuators-mce.md section 5 (force-fight monitor) | imported | Force-fight limit: own channel current minus the median, fraction of the rated current |
| `FCS_ACT_FF_MIN_CH` | `2u` |  | azos_u32 | count | 2 .. 3 | definition | imported | Engaged channels needed to compare currents (force-fight level and equalisation) |
| `FCS_ACT_FF_SPREAD` | `0.5f` |  | azos_f32 | - | 0 .. 1 | definition | imported | Force-fight level of an actuator as a fraction of the spread of its engaged channels' currents |
| `FCS_ACT_FF_FRAMES` | `FCS_FRAMES(500u)` | 80 | azos_u32 | frames | (type) | analysis | imported | Force-fight persistence before the own channel is disengaged (500 ms) |
| `FCS_ACT_PCT` | `100.0f` |  | azos_f32 | % | any | definition | imported | Percent per unit |
| `FCS_ACT_PCT_MAX` | `255.0f` |  | azos_f32 | % | 0 .. 255 | definition | imported | Largest force-fight level reported, percent |
| `FCS_ACT_BYPASS_BAR` | `100.0f` |  | azos_f32 | bar | any | analysis | imported | System pressure above which an open bypass valve is uncommanded |
| `FCS_ACT_UNIT_FRAMES` | `FCS_FRAMES(200u)` | 32 | azos_u32 | frames | (type) | analysis | imported | Persistence of the bypass and no-channel monitors (200 ms) |
| `FCS_ACT_MA_PER_A` | `1000.0f` |  | azos_f32 | mA per A | any | definition | imported | Current scale of the records |
| `FCS_ACT_REC_STATE` | `0u` |  | azos_u32 | bytes | 0 .. 7 | design: docs/design/actuators-mce.md section 2 (channel record) | imported | Byte of the channel state (FCS_CH_\*) in a channel record |
| `FCS_ACT_REC_FLAGS` | `1u` |  | azos_u32 | bytes | 0 .. 7 | design: docs/design/actuators-mce.md section 2 (channel record) | imported | Byte of the lane flags (FCS_ACTF_\*) in a channel record |
| `FCS_ACT_REC_XALIVE` | `2u` |  | azos_u32 | bytes | 0 .. 7 | design: docs/design/actuators-mce.md section 2 (channel record) | imported | Byte of the cross-channel link bits in a channel record |
| `FCS_ACT_REC_DISC` | `3u` |  | azos_u32 | bytes | 0 .. 7 | design: docs/design/actuators-mce.md section 2 (channel record) | imported | Byte of the discretes (HAL_MCE_DISC_\*) in a channel record |
| `FCS_ACT_REC_BIT` | `4u` |  | azos_u32 | bytes | 0 .. 6 | design: docs/design/actuators-mce.md section 2 (channel record) | imported | First byte of the BIT word (16 bits, little-endian) in a channel record |
| `FCS_ACT_REC_CURRENT` | `6u` |  | azos_u32 | bytes | 0 .. 6 | design: docs/design/actuators-mce.md section 2 (channel record) | imported | First byte of the current (signed 16 bits in mA, little-endian) in a channel record |
| `FCS_ACT_UNIT_EQ` | `0u` |  | azos_u32 | bytes | 0 .. 2 | design: docs/design/actuators-mce.md section 2 (actuator record) | imported | First byte of the equalisation offset (signed 16 bits, FCS_ACT_EQ_SCALE) in an actuator record |
| `FCS_ACT_UNIT_FF` | `2u` |  | azos_u32 | bytes | 0 .. 3 | design: docs/design/actuators-mce.md section 2 (actuator record) | imported | Byte of the force-fight level (percent) in an actuator record |
| `FCS_ACT_UNIT_FLAGS` | `3u` |  | azos_u32 | bytes | 0 .. 3 | design: docs/design/actuators-mce.md section 2 (actuator record) | imported | Byte of the actuator flags (FCS_ACTU_\*) in an actuator record |
| `FCS_ACT_EQ_SCALE` | `10000.0f` |  | azos_f32 | 1/unit | 0 .. inf | design: docs/design/actuators-mce.md section 2 (records) | imported | Equalisation scale of the records, 1e-4 per unit |
| `FCS_ACT_I16_MAX` | `32767.0f` |  | azos_f32 | counts | any | definition | imported | Limits of a signed 16-bit record field |
| `FCS_ACT_I16_MIN` | `(-32767.0f)` | -32767.0 | azos_f32 | counts | any | definition | imported | Limits of a signed 16-bit record field |
| `FCS_ACT_IBIT_SLOT_FRAMES` | `FCS_FRAMES(1500u)` | 240 | azos_u32 | frames | (type) | analysis: Sized: the 0.3 stroke takes 0.3 s with one coil, the rest is settling | imported | IBIT channel test: time each lane's channels drive alone (1.5 s) |
| `FCS_ACT_IBIT_CHECK_FRAMES` | `FCS_FRAMES(1200u)` | 192 | azos_u32 | frames | (type) | design: docs/design/actuators-mce.md section 5 (BIT) | imported | IBIT channel test: frames at the start of a slot before the position is checked (1.2 s) |
| `FCS_ACT_IBIT_STROKE` | `0.3f` |  | azos_f32 | - | -1 .. 1 | design: docs/design/actuators-mce.md section 5 (BIT) | imported | IBIT channel test: stroke commanded with one lane's channels alone, normalised |
| `FCS_ACT_IBIT_TOL` | `0.1f` |  | azos_f32 | - | 0 .. 1 | design: docs/design/actuators-mce.md section 5 (BIT) | imported | IBIT channel test: position tolerance, normalised |
| `FCS_ACT_IBIT_PROGRESS` | `80u` |  | azos_u32 | % | 0 .. 100 | design: display of the IBIT progress (fcs_bit.c) | imported | IBIT progress shown during the channel test, percent, plus the lane in test |

### params/fcs_bit.ini

Header `apps/fcs/include/fcs_bit_params.h`; domain airborne, DAL B; 33 parameters. Steps, times, test patterns and limits of the power-up and initiated BIT of partition P2 (fcs_bit.c).

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `FCS_BIT_PBIT_STEP_FRAMES` | `FCS_FRAMES(120u)` | 19 | azos_u32 | frames | 1 .. 65535 | design: docs/design/control-law-design.md section 7.1 | imported | Frames each power-up BIT step takes (120 ms) |
| `FCS_BIT_PBIT_WAIT_FRAMES` | `FCS_FRAMES(3000u)` | 480 | azos_u32 | frames | 1 .. 65535 | design: docs/design/control-law-design.md section 7.1 | imported | Frames to wait at power-up for the CCDL links to the other lanes, then for the own sensors to be valid (3 s each) |
| `FCS_BIT_CCDL_ALL` | `((1u << HAL_LANES) - 1u)` | 7 | azos_u32 | - | 1 .. 255 | definition | imported | Link bits of msg_fcs_status_t::ccdl_ok (one per lane) when the CCDL links to all lanes are up |
| `FCS_BIT_NVM_TEST_ADDR` | `(HAL_NVM_SIZE - 8u)` | 8184 | azos_u32 | bytes | 0 .. 8188 | design: NVM map in fcs_lane.h and fcs_core_params.h | imported | NVM address of the power-up BIT test word: the last 8 bytes of the NVM |
| `FCS_BIT_NVM_PATTERN` | `0xA5C30F96u` | 2781024150 | azos_u32 | - | (type) | definition | imported | First pattern of the NVM write and read-back test; the second is its complement |
| `FCS_BIT_KAT_CRC_CHECK` | `0xCBF43926u` | 3421780262 | azos_u32 | - | (type) | standard: CRC-32/ISO-HDLC check value (ISO/IEC 13239) | imported | CRC-32 of the ASCII string "123456789" (the check value of the algorithm) |
| `FCS_BIT_KAT_WORD` | `0x5A5A5A5Au` | 1515870810 | azos_u32 | - | (type) | definition | imported | Operand of the exclusive-or and shift tests |
| `FCS_BIT_KAT_WORD_INV` | `0xA5A5A5A5u` | 2779096485 | azos_u32 | - | (type) | definition | imported | Known answer of FCS_BIT_KAT_WORD exclusive-or all ones |
| `FCS_BIT_KAT_SHIFT` | `4u` |  | azos_u32 | bits | 1 .. 31 | definition | imported | Shift of the shift tests |
| `FCS_BIT_KAT_WORD_SHR` | `0x05A5A5A5u` | 94741925 | azos_u32 | - | (type) | definition | imported | Known answer of FCS_BIT_KAT_WORD shifted right by FCS_BIT_KAT_SHIFT |
| `FCS_BIT_KAT_WORD_SHL` | `0xA5A5A5A0u` | 2779096480 | azos_u32 | - | (type) | definition | imported | Known answer of FCS_BIT_KAT_WORD shifted left by FCS_BIT_KAT_SHIFT (32 bits) |
| `FCS_BIT_KAT_MUL_A` | `12345u` |  | azos_u32 | - | 1 .. 65535 | definition | imported | First factor of the multiply and divide tests |
| `FCS_BIT_KAT_MUL_B` | `6789u` |  | azos_u32 | - | 1 .. 65535 | definition | imported | Second factor of the multiply and divide tests |
| `FCS_BIT_KAT_PRODUCT` | `83810205u` |  | azos_u32 | - | (type) | definition | imported | Known answer of FCS_BIT_KAT_MUL_A times FCS_BIT_KAT_MUL_B |
| `FCS_BIT_KAT_F` | `1.5f` |  | azos_f32 | - | 1.5 .. 1.5 | definition | imported | Operand of the single-precision tests |
| `FCS_BIT_KAT_F_MUL` | `2.0f` |  | azos_f32 | - | 2.0 .. 2.0 | definition | imported | Factor of the single-precision multiply test |
| `FCS_BIT_KAT_F_PRODUCT` | `3.0f` |  | azos_f32 | - | 3.0 .. 3.0 | definition | imported | Known answer of FCS_BIT_KAT_F times FCS_BIT_KAT_F_MUL |
| `FCS_BIT_KAT_F_ADD` | `2.5f` |  | azos_f32 | - | 2.5 .. 2.5 | definition | imported | Addend of the single-precision divide test, 1 / (FCS_BIT_KAT_F + FCS_BIT_KAT_F_ADD) |
| `FCS_BIT_KAT_F_RECIP` | `0.25f` |  | azos_f32 | - | 0.25 .. 0.25 | definition | imported | Known answer of 1 / (FCS_BIT_KAT_F + FCS_BIT_KAT_F_ADD) |
| `FCS_BIT_IBIT_PRESS_BAR` | `150.0f` |  | azos_f32 | bar | 0 .. 350 | design: docs/design/control-law-design.md section 7.3 | imported | Hydraulic pressure a system must reach in the IBIT pressure step |
| `FCS_BIT_IBIT_PRESS_FRAMES` | `FCS_FRAMES(3000u)` | 480 | azos_u32 | frames | 1 .. 65535 | design: docs/design/control-law-design.md section 7.3 | imported | Time allowed for the IBIT pressure step (3 s) |
| `FCS_BIT_IBIT_STROKE_N` | `3u` |  | azos_u32 | count | 1 .. 255 | design: docs/design/control-law-design.md section 7.3 | imported | Positions of each servo in the IBIT stroke test (FCS_BIT_IBIT_STROKE_POS) |
| `FCS_BIT_IBIT_STROKE_POS` | `{ 0.5f, -0.5f, 0.0f }` |  | azos_f32[] | - | -1 .. 1 | design: docs/design/control-law-design.md section 7.3 | imported | Positions of the IBIT stroke test, normalised (+0.5, -0.5, then back to neutral) |
| `FCS_BIT_IBIT_STROKE_FRAMES` | `FCS_FRAMES(1200u)` | 192 | azos_u32 | frames | 1 .. 65535 | design: docs/design/control-law-design.md section 7.3 | imported | Frames each servo position is held in the IBIT stroke test (1.2 s) |
| `FCS_BIT_IBIT_STROKE_TOL` | `0.1f` |  | azos_f32 | - | 0 .. 1 | design: docs/design/control-law-design.md section 7.3 | imported | Servo position tolerance of the IBIT stroke test, normalised |
| `FCS_BIT_IBIT_OPEN_FRAMES` | `FCS_FRAMES(300u)` | 48 | azos_u32 | frames | 1 .. 65535 | design: docs/design/control-law-design.md section 7.3 | imported | Frames the engage relay is commanded open in the IBIT engage step (0.3 s) |
| `FCS_BIT_IBIT_CLOSED_FRAMES` | `FCS_FRAMES(1800u)` | 288 | azos_u32 | frames | 1 .. 65535 | design: docs/design/control-law-design.md section 7.3 | imported | Frames from the start of the IBIT engage step to the check that the relay is closed again (1.8 s) |
| `FCS_BIT_PROG_PRESSURE` | `5u` |  | azos_u32 | % | 0 .. 100 | definition | imported | IBIT progress during the pressure step |
| `FCS_BIT_PROG_STROKE` | `10u` |  | azos_u32 | % | 0 .. 100 | definition | imported | IBIT progress at the start of the stroke step |
| `FCS_BIT_PROG_STROKE_SPAN` | `(FCS_ACT_IBIT_PROGRESS - FCS_BIT_PROG_STROKE)` | 70 | azos_u32 | % | 0 .. 100 | definition | imported | IBIT progress added over the stroke step |
| `FCS_BIT_PROG_ENGAGE` | `85u` |  | azos_u32 | % | 0 .. 100 | definition | imported | IBIT progress during the engage step |
| `FCS_BIT_PROG_MEMORY` | `95u` |  | azos_u32 | % | 0 .. 100 | definition | imported | IBIT progress during the memory step |
| `FCS_BIT_PROG_DONE` | `100u` |  | azos_u32 | % | 100 .. 100 | definition | imported | IBIT progress at the end, passed or failed |

### params/fcs_ccdl.ini

Header `apps/fcs/include/fcs_ccdl_params.h`; domain airborne, DAL A; 18 parameters. Parameters of the cross-channel data link messages (fcs_ccdl.c, fcs_p0_io.c and the CCDL faults of fcs_health.c), each with its unit and source.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `FCS_CCDL_VERSION` | `8u` |  | azos_u32 | - | (type) | icd | imported | Layout version in byte 0 of every message |
| `FCS_CCDL_RA_NCD` | `0x8000u` | 32768 | azos_u32 | - | 0 .. 65535 | icd | imported | Bit of the sensor message's validity word: this lane's radar altimeter sends no computed data (HAL_E_NCD); its valid bit (SG_RADALT) is then clear |
| `FCS_CCDL_TYPE_SENSORS` | `0x53u` | 83 | azos_u32 | - | (type) | icd | imported | Message type in byte 1: lane sensor message (channel 0), ASCII 'S' |
| `FCS_CCDL_TYPE_COMMANDS` | `0x43u` | 67 | azos_u32 | - | (type) | icd | imported | Message type in byte 1: lane command message (channel 1), ASCII 'C' |
| `FCS_CCDL_HDR_BYTES` | `8u` |  | azos_u32 | bytes | (type) | icd | imported | Header: version, type, lane, lane state (one byte each), sequence number |
| `FCS_CCDL_CRC_BYTES` | `4u` |  | azos_u32 | bytes | (type) | icd | imported | Trailer: CRC-32 of every byte before it, little-endian |
| `FCS_CCDL_OFF_VERSION` | `0u` |  | azos_u32 | - | (type) | icd | imported | Byte offsets of the header fields |
| `FCS_CCDL_OFF_TYPE` | `1u` |  | azos_u32 | - | (type) | icd | imported | Byte offsets of the header fields |
| `FCS_CCDL_OFF_LANE` | `2u` |  | azos_u32 | - | (type) | icd | imported | Byte offsets of the header fields |
| `FCS_CCDL_SENS_PAYLOAD` | `241u` |  | azos_u32 | bytes | (type) | icd: ccdl_sensor_msg_t (fcs_types.h), serialised by fcs_ccdl.c | imported | Payload of the sensor message: validity (2), IMU (31), AHRS (12), air data (32), radar altimeter (4), GNSS (28), inceptors (16), rotor (4), engines (32), magnetometer (12), servo positions (16), hydraulics (8), bus voltage (4), selections (12), selected waypoint (8), buttons (4), discretes (8), route upload (8) bytes |
| `FCS_CCDL_SENS_BYTES` | `(FCS_CCDL_HDR_BYTES + FCS_CCDL_SENS_PAYLOAD + FCS_CCDL_CR...` | 253 | azos_u32 | bytes | (type) | icd | imported | Whole sensor message |
| `FCS_CCDL_CMD_PAYLOAD` | `161u` |  | azos_u32 | - | (type) | icd | imported | Payload of the command message: state bytes and modes (6), servo commands (16), integrators (16), guidance states (44), position-hold reference (8), cue bytes (3), cue values (12), MCE channel records (32), FMS state (10), obstacle list and path (13), tail rotor drive flags (1) bytes |
| `FCS_CCDL_CMD_BYTES` | `(FCS_CCDL_HDR_BYTES + FCS_CCDL_CMD_PAYLOAD + FCS_CCDL_CRC...` | 173 | azos_u32 | bytes | (type) | icd | imported | Whole command message |
| `FCS_CCDL_INTEG_N` | `4u` |  | azos_u32 | - | (type) | icd | imported | Control-law integrators carried in the command message |
| `FCS_CCDL_SEL_N` | `3u` |  | azos_u32 | count | 3 .. 3 | icd: ccdl_sensor_msg_t::sel (fcs_types.h) | imported | Cockpit selections carried in the sensor message |
| `FCS_CCDL_SEQ_HALF` | `0x80000000u` | 2147483648 | azos_u32 | - | (type) | standard: RFC 1982 (serial number arithmetic) | imported | A counter less than this ahead of the last accepted one (modulo 2^32) is newer |
| `FCS_CCDL_REJ_HOLD` | `16u` |  | azos_u32 | frames | 1 .. 255 | analysis: CBIT sampling period (fcs_health.c, 80 Hz) | imported | Frames a rejected-message indication is held for fault management |
| `FCS_CCDL_DETAIL_STRIDE` | `16u` |  | azos_u32 | - | (type) | definition | imported | Fault detail of a rejected message: channel \* stride + sending lane |

### params/fcs_claw.ini

Header `apps/fcs/include/fcs_claw_params.h`; domain airborne, DAL A; 58 parameters. Gains, limits and mixing of the common control-law specification, used by the three dissimilar lanes (claw_a.c, claw_b.c, claw_c.c), and the number formats of lanes B and C.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `CLAW_KTH` | `3.3f` |  | azos_f32 | 1/rad | 0 .. 100 | design: control-law-design.md 3.8 | reviewed | Pitch attitude gain |
| `CLAW_KITH` | `1.0f` |  | azos_f32 | 1/(rad s) | 0 .. 100 | design: control-law-design.md 3.8 | reviewed | Pitch attitude integral gain |
| `CLAW_KQ` | `1.43f` |  | azos_f32 | s/rad | 0 .. 100 | design: control-law-design.md 3.8 | reviewed | Pitch rate damping |
| `CLAW_KPH` | `2.41f` |  | azos_f32 | 1/rad | 0 .. 100 | design: control-law-design.md 3.8 | reviewed | Roll attitude gain |
| `CLAW_KIPH` | `0.7f` |  | azos_f32 | 1/(rad s) | 0 .. 100 | design: control-law-design.md 3.8 | reviewed | Roll attitude integral gain |
| `CLAW_KP` | `0.535f` |  | azos_f32 | s/rad | 0 .. 100 | design: control-law-design.md 3.8 | reviewed | Roll rate damping |
| `CLAW_KR` | `1.0f` |  | azos_f32 | s/rad | 0 .. 100 | design: control-law-design.md 3.8 | reviewed | Yaw rate gain |
| `CLAW_KIR` | `1.5f` |  | azos_f32 | 1/rad | 0 .. 100 | design: control-law-design.md 3.8 | reviewed | Yaw rate integral gain |
| `CLAW_KPED_FF` | `0.6f` |  | azos_f32 | - | 0 .. 2 | design: control-law-design.md 3.8 | reviewed | Collective-to-pedal feedforward, pedal per unit collective above CLAW_COLL_MID |
| `CLAW_COLL_MID` | `0.5f` |  | azos_f32 | - | 0 .. 1 | design: control-law-design.md 3.2 | reviewed | Collective at which the pedal feedforward is zero (the middle of the 0 .. 1 travel) |
| `CLAW_INT_ATT` | `0.8f` |  | azos_f32 | - | 0 .. 1 | design: control-law-design.md 3.8, 3.10 | assumed | Pitch and roll integrator limit (fraction of the cyclic authority) |
| `CLAW_INT_YAW` | `0.8f` |  | azos_f32 | - | 0 .. 1 | design: control-law-design.md 3.8 | reviewed | Yaw integrator limit (fraction of the pedal authority) |
| `CLAW_KH` | `0.06f` |  | azos_f32 | s/m | 0 .. 10 | design: control-law-design.md 3.8 | reviewed | Vertical-speed gain (collective per m/s of error) |
| `CLAW_KIH` | `0.04f` |  | azos_f32 | 1/m | 0 .. 10 | design: control-law-design.md 3.8 | reviewed | Vertical-speed integral gain |
| `CLAW_HV_ERR_MAX` | `4.0f` |  | azos_f32 | m/s | 0 .. 20 | design: control-law-design.md 3.8 | reviewed | Largest vertical-speed error used by the heave loop |
| `CLAW_GROUND_RAMP` | `0.25f` |  | azos_f32 | 1/s | 0 .. 10 | design: control-law-design.md 3.8 | reviewed | Collective ramp added on the ground while a climb is commanded (take-off) |
| `CLAW_FLAT_PITCH` | `0.05f` |  | azos_f32 | - | 0 .. 1 | design: control-law-design.md 3.8 | reviewed | Ground collective (flat pitch), and the heave integrator after a reset |
| `CLAW_GROUND_SLEW` | `0.3f` |  | azos_f32 | 1/s | 0 .. 10 | design: control-law-design.md 3.2 | reviewed | Rate at which the ground heave mode (HV_GROUND) moves the collective to flat pitch |
| `CLAW_NR_REF` | `100.0f` |  | azos_f32 | % | 90 .. 110 | design: control-law-design.md 3.2 | reviewed | Rotor speed the collective governs to in autorotation (HV_NR_GOV) |
| `CLAW_KNR` | `0.005f` |  | azos_f32 | 1/% | 0 .. 1 | design: control-law-design.md 3.8 | reviewed | Autorotation rotor-speed gain (collective per % of NR error) |
| `CLAW_KINR` | `0.00539f` |  | azos_f32 | 1/(% s) | 0 .. 1 | design: control-law-design.md 3.8 | reviewed | Autorotation rotor-speed integral gain |
| `CLAW_KQR` | `0.8f` |  | azos_f32 | s/rad | 0 .. 100 | design: control-law-design.md 3.8 | reviewed | DEGRADED pitch-rate gain |
| `CLAW_KIQR` | `1.0f` |  | azos_f32 | 1/rad | 0 .. 100 | design: control-law-design.md 3.8 | reviewed | DEGRADED pitch-rate integral gain (the integral of a rate error is an attitude error: a centred stick holds the attitude) |
| `CLAW_KPR` | `0.4f` |  | azos_f32 | s/rad | 0 .. 100 | design: control-law-design.md 3.8 | reviewed | DEGRADED roll-rate gain |
| `CLAW_KIPR` | `0.8f` |  | azos_f32 | 1/rad | 0 .. 100 | design: control-law-design.md 3.8 | reviewed | DEGRADED roll-rate integral gain |
| `CLAW_KDIR` | `0.6f` |  | azos_f32 | - | 0 .. 1 | design: control-law-design.md 3.8 | reviewed | DIRECT-law stick gain, also the pedal gain on the ground |
| `CLAW_KQD` | `0.5f` |  | azos_f32 | s/rad | 0 .. 10 | design: control-law-design.md 3.8 | reviewed | DIRECT-law pitch damping |
| `CLAW_KPD` | `0.3f` |  | azos_f32 | s/rad | 0 .. 10 | design: control-law-design.md 3.8 | reviewed | DIRECT-law roll damping |
| `CLAW_KRD` | `0.5f` |  | azos_f32 | s/rad | 0 .. 10 | design: control-law-design.md 3.8 | reviewed | DIRECT-law yaw damping |
| `CLAW_GROUND_STICK` | `0.3f` |  | azos_f32 | - | 0 .. 1 | design: control-law-design.md 3.5 | reviewed | Cyclic authority on the ground in NORMAL law (axis per unit stick) |
| `CLAW_THETA_REF_RATE` | `0.349f` |  | azos_f32 | rad/s | 0.01 .. 2 | design: control-law-design.md 3.10 | assumed | Largest rate of the pitch attitude reference given to the NORMAL law in flight (10 deg/s) |
| `CLAW_PHI_REF_RATE` | `0.524f` |  | azos_f32 | rad/s | 0.01 .. 3 | design: control-law-design.md 3.10 | assumed | Largest rate of the roll attitude reference given to the NORMAL law in flight (20 deg/s) |
| `CLAW_AUG_LON` | `0.12f` |  | azos_f32 | 1 | 0 .. 1 | design: control-law-design.md 3.10 | assumed | Largest augmentation of the pitch axis: NORMAL or DEGRADED output minus direct law minus trim |
| `CLAW_AUG_LAT` | `0.12f` |  | azos_f32 | 1 | 0 .. 1 | design: control-law-design.md 3.10 | assumed | Largest augmentation of the roll axis |
| `CLAW_AUG_PED` | `0.4f` |  | azos_f32 | 1 | 0 .. 1 | design: control-law-design.md 3.10 | assumed | Largest augmentation of the yaw axis |
| `CLAW_AUG_WQ` | `1.719f` |  | azos_f32 | s/rad | 0 .. 10 | design: control-law-design.md 3.10 | assumed | Widening of the pitch augmentation on the side that opposes the pitch rate (0.03 per deg/s) |
| `CLAW_AUG_WP` | `1.719f` |  | azos_f32 | s/rad | 0 .. 10 | design: control-law-design.md 3.10 | assumed | Widening of the roll augmentation on the side that opposes the roll rate (0.03 per deg/s) |
| `CLAW_AUG_WR` | `1.719f` |  | azos_f32 | s/rad | 0 .. 10 | design: control-law-design.md 3.10 | assumed | Widening of the yaw augmentation on the side that opposes the yaw rate (0.03 per deg/s) |
| `CLAW_AUG_KC` | `1.5f` |  | azos_f32 | 1 | 0 .. 5 | design: control-law-design.md 3.10 | assumed | Widening of the pitch and roll augmentation per unit of collective away from the followed collective |
| `CLAW_AUG_TC` | `3.0f` |  | azos_f32 | s | 0.1 .. 30 | design: control-law-design.md 3.10 | assumed | Time constant with which the envelope follows the collective |
| `CLAW_ENV_CYC` | `0.14f` |  | azos_f32 | - | 0 .. 1 | design: control-law-design.md 3.10, lane-monitor.md 13.2 | assumed | Half-width of the band of the lane monitor the pitch and roll outputs are kept in |
| `CLAW_ENV_RATE` | `0.035f` |  | azos_f32 | 1/s | 0 .. 1 | design: control-law-design.md 3.10 | assumed | Rate at which the lanes follow their pitch and roll outputs (the monitor's trim) |
| `CLAW_ENV_ARM` | `2100u` |  | azos_u32 | ms | 0 .. 30000 | design: control-law-design.md 3.10 | assumed | Time in NORMAL or DEGRADED law in flight before the lanes keep to the monitor's band |
| `CLAW_TRIM_RATE` | `0.035f` |  | azos_f32 | 1/s | 0.001 .. 1 | design: control-law-design.md 3.10 | assumed | Largest rate of the pitch and roll integrators (the trim) in NORMAL and DEGRADED laws |
| `CLAW_TRIM_RATE_YAW` | `0.2f` |  | azos_f32 | 1/s | 0.001 .. 2 | design: control-law-design.md 3.10 | assumed | Largest rate of the yaw integrator in NORMAL and DEGRADED laws |
| `CLAW_COLL_SCALE` | `2.0f` |  | azos_f32 | - | 2 .. 2 | design: control-law-design.md 3.7 | reviewed | Collective 0 .. 1 to the symmetric -1 .. 1: z0 = CLAW_MIX_COLL (CLAW_COLL_SCALE u_coll - 1) |
| `CLAW_MIX_COLL` | `0.6f` |  | azos_f32 | - | 0 .. 1 | design: control-law-design.md 3.7 | reviewed | Travel of the three swashplate servos per unit symmetric collective (z0) |
| `CLAW_MIX_CYC` | `0.4f` |  | azos_f32 | - | 0 .. 1 | design: control-law-design.md 3.7 | reviewed | Servo travel per unit cyclic axis: forward servo against the longitudinal axis, left and right servos with and against the lateral axis |
| `CLB_ONE` | `65536` |  | azos_s32 | - | 65536 .. 65536 | design: control-law-design.md 3.9 | reviewed | 1.0 in Q16.16 (16 fractional bits) |
| `CLB_HALF_LSB` | `(CLB_ONE / 2)` | 32768 | azos_s32 | - | 32768 .. 32768 | design: control-law-design.md 3.9 | reviewed | Half a Q16.16 step of a 64-bit product (2^15), added before the floor division to round to nearest |
| `CLB_SCALE` | `((azos_f32)CLB_ONE)` | 65536.0 | azos_f32 | - | 65536 .. 65536 | design: control-law-design.md 3.9 | reviewed | Q16.16 scale for the conversion of the inputs and outputs (q_from, q_to) |
| `CLB_SCALE_D` | `((azos_f64)CLB_ONE)` | 65536.0 | azos_f64 | - | 65536 .. 65536 | design: control-law-design.md 3.9 | reviewed | Q16.16 scale in double precision, for the constants built at compile time (Q() in claw_b.c) |
| `CLB_ROUND` | `0.5f` |  | azos_f32 | - | 0.5 .. 0.5 | design: control-law-design.md 3.9 | reviewed | Half a step, added (or taken off below zero) before the conversion to an integer rounds to nearest |
| `CLB_ROUND_D` | `0.5` |  | azos_f64 | - | 0.5 .. 0.5 | design: control-law-design.md 3.9 | reviewed | CLB_ROUND in double precision, for the constants built at compile time |
| `CLB_SAT` | `2147483520.0f` |  | azos_f32 | - | 2147483520 .. 2147483520 | design: control-law-design.md 3.9 | reviewed | Scaled input from which q_from saturates to the azos_s32 range |
| `CLB_DT` | `((azos_f64)AZOS_MINOR_US * 1.0e-6)` | 0.00625 | azos_f64 | s | 0.001 .. 0.02 | design: control-law-design.md 3.9 | reviewed | Frame period in double precision, folded into lane B's integral gains and fader at compile time |
| `CLC_TUSTIN` | `0.5f` |  | azos_f32 | - | 0.5 .. 0.5 | design: control-law-design.md 3.9 | reviewed | Weight of each of the two error samples of the trapezoidal (Tustin) step: x += ki dt (e + e_prev) CLC_TUSTIN |
| `CLC_HEAVE_STEP_LIM` | `2.0f` |  | azos_f32 | - | 1 .. 10 | design: control-law-design.md 3.9 | reviewed | Limit of lane C's heave Tustin step before the 0 .. 1 clamp |

### params/fcs_core.ini

Header `apps/fcs/include/fcs_core_params.h`; domain airborne, DAL A; 22 parameters. Core constants of the flight control software: frame timing, physical constants, the sizes of the inter-partition messages and of the partition tables (fcs_types.h, fcs_lane.h).

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `FCS_RATE_HZ` | `(1000000u / AZOS_MINOR_US)` | 160 | azos_u32 | Hz | 1 .. 1000000 | definition | imported | Rate of the full-rate processes, which run every minor frame (160) |
| `FCS_DT` | `((azos_f32)AZOS_MINOR_US * 1.0e-6f)` | 0.00625 | azos_f32 | s | 0 .. 1 | definition | imported | Period of the full-rate processes (6.25 ms) |
| `FCS_DT_HALF` | `(2.0f * FCS_DT)` | 0.0125 | azos_f32 | s | 0 .. 1 | definition | imported | Period of the half-rate processes, which run in alternate minor frames (12.5 ms) |
| `FCS_FRAMES` | `((((azos_u32)(ms) * 1000u) + (AZOS_MINOR_US / 2u)) / AZOS...` |  | macro | frames |  | definition | imported | Full-rate frames in a time given in milliseconds, to the nearest frame |
| `FCS_HALF_FRAMES` | `((((azos_u32)(ms) * 1000u) + AZOS_MINOR_US) / (2u * AZOS_...` |  | macro | frames |  | definition | imported | Half-rate frames in a time given in milliseconds, to the nearest frame |
| `FCS_G` | `9.80665f` |  | azos_f32 | m/s^2 | 9.8 .. 9.81 | standard: ISO 80000-3 (standard acceleration of free fall) | imported | Gravity |
| `FCS_PI` | `3.14159265f` | 3.141593 | azos_f32 | - | 3.14159 .. 3.1416 | definition | imported | Pi |
| `FCS_D2R` | `(FCS_PI / 180.0f)` | 0.01745329 | azos_f32 | rad/deg | 0 .. 1 | definition | imported | Degrees to radians |
| `FCS_MAINT_NR_MAX` | `5.0f` |  | azos_f32 | % | 0 .. 100 | design: HLR-FCS-065, HLR-FCS-080 (docs/do178c/SRS-HLR.md) | imported | Rotor speed below which maintenance mode, rigging and the initiated BIT are allowed |
| `FCS_ACT_REC_BYTES` | `8u` |  | azos_u32 | bytes | 8 .. 8 | design: docs/design/actuators-mce.md (channel record) | imported | Serialised record of one MCE channel (fcs_act.c) |
| `FCS_ACT_UNIT_BYTES` | `4u` |  | azos_u32 | bytes | 4 .. 4 | design: docs/design/actuators-mce.md (actuator record) | imported | Serialised record of one actuator (fcs_act.c) |
| `FCS_BUS_MAGIC` | `0x415A4F53u` | 1096437587 | azos_u32 | - | (type) | icd: fcs_bus_msg_t (fcs_types.h), decoded by the simulator | imported | Marker of a telemetry frame on the display data bus (fcs_bus_msg_t::magic) |
| `FCS_BUS_PAD_BYTES` | `3u` |  | azos_u32 | bytes | 3 .. 3 | icd: fcs_bus_msg_t (fcs_types.h) | imported | Alignment bytes after the sending lane in a telemetry frame (fcs_bus_msg_t::pad) |
| `FCS_CLAW_STATE_BYTES` | `256u` |  | azos_u32 | bytes | 8 .. 65535 | design | imported | Size of a control-law state (largest implementation, apps/fcs/lanes) |
| `FCS_CAS_MAX` | `16u` |  | azos_u32 | count | 1 .. 16 | design | imported | Largest number of crew-alerting messages shown at once |
| `FCS_FAULTS_MAX` | `48u` |  | azos_u32 | count | 1 .. 255 | design | imported | Largest number of faults tracked at once by partition P2 |
| `FCS_TLM_BACKUP_LINK` | `2u` |  | azos_u32 | - | 2 .. 2 | design: docs/design/backup-fcs.md section 5 | reviewed | Telemetry: bit of msg_tlm_fcs_t backup that says the backup link is heard (bit 0: backup mode) |
| `FCS_CBIT_PERSIST_MAX` | `20u` |  | azos_u32 | count | 1 .. 255 | design | imported | Persistence counters of the CBIT monitors of partition P2 (fcs_p2_t::persist) |
| `FCS_LOG_PENDING_MAX` | `8u` |  | azos_u32 | count | 1 .. 255 | design | imported | Faults waiting to be written to the NVM fault log (fcs_p2_t::pending) |
| `FCS_SCRUB_WORDS` | `16u` |  | azos_u32 | words | 1 .. 65535 | design | imported | 32-bit words of the P2 RAM test region (fcs_p2_t::scrub) |
| `FCS_SLACK_MAX` | `2u` |  | azos_u32 | count | 1 .. AZOS_MAX_SLACK | design | imported | Slack processes a lane can configure (fcs_lane_t::slack) |
| `FCS_NVM_AZOS_LOG_ADDR` | `6400u` |  | azos_u32 | bytes | 0 .. 8191 | design: NVM map in fcs_lane.h and fcs_maint_params.h | imported | NVM address of the AZOS fault log window |

### params/fcs_cue.ini

Header `apps/fcs/include/fcs_cue_params.h`; domain airborne, DAL A; 28 parameters. Parameters of the tactile cues of the active inceptors (fcs_cue.c), with units and sources. Requirements HLR-FCS-190 to HLR-FCS-197.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `CUE_TQF_PER_TOT` | `0.003f` |  | azos_f32 | 1/deg C | any | analysis: engine model TOT map fitted to the Arrius 2B2 ratings (sim_heli.ini HELI_TOT_HI_N1) | imported | Torque equivalent of 1 deg C of TOT margin, fraction of the present torque per deg C |
| `CUE_TQF_PER_N1` | `0.05f` |  | azos_f32 | 1/% | any | analysis: engine model power law, checked in the simulator | imported | Torque equivalent of 1 % of N1 margin, fraction of the present torque per %: engine power goes as ((N1c - 62) / 38)^1.8 in the model, so dP / P = 1.8 / (N1c - 62) = 0.047 to 0.054 per % from 100 to 95 % corrected N1 |
| `CUE_W_PER_TQ` | `4107.0f` |  | azos_f32 | W (410.7 kW / 100 %) | any | definition | imported | Shaft power of one engine per % torque at 100 % rotor speed (HELI_P_TQ100 / 100) |
| `CUE_WEIGHT_N` | `26478.0f` |  | azos_f32 | N | any | definition: gross mass 2700 kg (control-law-design.md 8.1, the simulated aircraft) x standard gravity 9.80665 m/s^2 (CGPM 1901) | reviewed | Nominal gross weight, N (2700 kg x 9.80665 m/s^2) |
| `CUE_K_CLIMB_HOVER` | `2.0f` |  | azos_f32 | (m/s)/(W/N) | any | analysis: momentum theory | imported | Climb rate per unit of excess power over weight in a hover, (m/s)/(W/N): momentum theory, dP/dVc = W/2 |
| `CUE_K_CLIMB_FWD` | `1.0f` |  | azos_f32 | (m/s)/(W/N) | any | analysis: momentum theory | imported | Climb rate per unit of excess power over weight in forward flight, (m/s)/(W/N): dP/dVc = W |
| `CUE_V_CLIMB_FWD` | `23.0f` |  | azos_f32 | m/s | any | analysis: about 2 x hover induced velocity 11.5 m/s | imported | Airspeed from which the forward-flight climb sensitivity applies |
| `CUE_COLL_PER_W` | `8.5e-7f` | 8.5e-07 | azos_f32 | 1/W | any | definition | imported | Collective lever travel per W of rotor power in a hover |
| `CUE_STOP_TAU` | `0.5f` |  | azos_f32 | s | any | assumed | assumed | Time constant of the soft-stop position filter |
| `CUE_NR_REF` | `100.0f` |  | azos_f32 | % | any | definition | imported | Rotor speed for full shaft power per % torque |
| `CUE_TRIM_HDOT` | `0.5f` |  | azos_f32 | m/s | any | assumed | assumed | Largest vertical speed at which the trim collective is learned |
| `CUE_TRIM_PHI` | `(10.0f * FCS_D2R)` | 0.1745329 | azos_f32 | rad | any | assumed | assumed | Largest bank at which the trim collective is learned |
| `CUE_TRIM_TAU` | `2.0f` |  | azos_f32 | s | any | assumed | assumed | Time constant of the trim collective filter |
| `CUE_ENV_ONSET` | `0.9f` |  | azos_f32 | - | any | assumed | assumed | Fraction of an attitude limit at which the shaker starts |
| `CUE_ENV_OVER` | `(3.0f * FCS_D2R)` | 0.05235988 | azos_f32 | rad | any | assumed | assumed | Attitude beyond the limit at which the shaker is at full level |
| `CUE_PHI_LIM_DIRECT` | `(45.0f * FCS_D2R)` | 0.7853982 | azos_f32 | rad | any | assumed | assumed | Bank envelope without protection (DEGRADED and DIRECT laws) |
| `CUE_THETA_LIM_DIRECT` | `(30.0f * FCS_D2R)` | 0.5235988 | azos_f32 | rad | any | definition | imported | Pitch envelope without protection (DEGRADED and DIRECT laws) |
| `CUE_VNE_ONSET` | `76.0f` |  | azos_f32 | m/s | any | assumed | assumed | Airspeed at which the speed shaker starts |
| `CUE_VNE` | `79.7f` |  | azos_f32 | m/s | any | datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009), section 15 EC135 T2+, page 119, III.8 | reviewed | Never-exceed speed (indicated airspeed at mean sea level): full speed shaker |
| `CUE_IAS_VALID` | `15.0f` |  | azos_f32 | m/s | any | design: HLR-FCS-109 and HLR-FCS-110 (airspeed not used below 15 m/s, rotor downwash) | reviewed | Lowest airspeed at which the airspeed is used |
| `CUE_NR_ONSET` | `97.0f` |  | azos_f32 | % | any | datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009), section 15 EC135 T2+, III.9 (power-on minimum rotor speed 97 %) | reviewed | Rotor speed at which the low-rotor shaker starts |
| `CUE_NR_FULL` | `90.0f` |  | azos_f32 | % | any | assumed | assumed | Rotor speed at which the low-rotor shaker is at full level |
| `CUE_VRS_SINK_ONSET` | `4.0f` |  | azos_f32 | m/s | any | assumed | assumed | Descent rate at which the vortex-ring shaker starts |
| `CUE_VRS_SINK_FULL` | `7.0f` |  | azos_f32 | m/s | any | assumed | assumed | Descent rate of full vortex-ring shaker |
| `CUE_VRS_SPD_FULL` | `6.0f` |  | azos_f32 | m/s | any | assumed | assumed | Speed (airspeed when usable, else ground speed) below which the vortex-ring risk is full |
| `CUE_VRS_SPD_CLEAR` | `12.0f` |  | azos_f32 | m/s | any | analysis: about the hover induced velocity | imported | Speed (airspeed when usable, else ground speed) above which the wake is swept clear: no vortex-ring risk |
| `CUE_VRS_MIN_AGL` | `10.0f` |  | azos_f32 | m | any | assumed | assumed | Height above ground below which the vortex-ring shaker is inhibited (landing) |
| `CUE_BYTE_BITS` | `8u` |  | azos_u32 | bits | 8 .. 8 | definition | imported | Bits of a cue flag byte voted bit by bit |

### params/fcs_drivetrain.ini

Header `apps/fcs/include/fcs_drivetrain_params.h`; domain airborne, DAL B; 59 parameters. Limits, persistence times and constants of the drive-train, engine-oil and fuel monitoring (fcs_drivetrain.c) and of the N2 overspeed protection (fcs_engine.c).

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `FCS_DRV_N1_MON` | `60.0f` |  | azos_f32 | % | any | design: Design choice: just below flight idle | imported | N1 at or above which a running engine's oil pressure is monitored |
| `FCS_DRV_ENG_OIL_P_MIN` | `1.3f` |  | azos_f32 | bar | any | datasheet: EASA TCDS E.029 Arrius 2 series, Issue 09 (15 March 2019), page 9, IV.3.2 | reviewed | Lowest engine oil pressure while running |
| `FCS_DRV_ENG_OIL_P_MS` | `2000u` |  | azos_u32 | ms | (type) | design | imported | Persistence of the engine oil pressure monitor |
| `FCS_DRV_ENG_OIL_T_MAX` | `115.0f` |  | azos_f32 | deg C | any | design | imported | Highest engine oil temperature |
| `FCS_DRV_TEMP_MS` | `2000u` |  | azos_u32 | ms | (type) | design: Design choice | imported | Persistence of the oil, gearbox and fuel pressure and temperature monitors |
| `FCS_DRV_CHIP_MS` | `1000u` |  | azos_u32 | ms | (type) | design: Design choice: filters a momentary contact of fine particles | imported | Persistence of the chip detector monitors |
| `FCS_DRV_N2_HIGH` | `110.0f` |  | azos_f32 | % | any | design | imported | N2 above which the overspeed alert is given |
| `FCS_DRV_N2_HIGH_MS` | `200u` |  | azos_u32 | ms | (type) | design: Design choice | imported | Persistence of the N2 alert |
| `FCS_DRV_N2_TRIP` | `118.0f` |  | azos_f32 | % | any | design | imported | N2 at which the overspeed protection shuts the engine down |
| `FCS_DRV_N2_TRIP_MS` | `10u` |  | azos_u32 | ms | (type) | design: Design choice: an unloaded power turbine accelerates by several... | imported | Persistence of the overspeed trip |
| `FCS_DRV_N2_TOP` | `108.0f` |  | azos_f32 | % | any | design: Design choice: above the 104 % rotor speed reached in normal... | imported | N2 above which the N2 topping loop reduces the fuel |
| `FCS_DRV_K_N2_TOP` | `0.008f` |  | azos_f32 | 1/% | 0 .. 1 | design: docs/design/control-law-design.md section 6.4 | imported | Gain of the N2 topping loop, fuel demand per % of N2 above FCS_DRV_N2_TOP |
| `FCS_DRV_FREEWHEEL_SPLIT` | `5.0f` |  | azos_f32 | % | any | design: Design choice: well above the sensor tolerances | imported | N2 above the rotor speed that shows a slipping freewheel while running |
| `FCS_DRV_FREEWHEEL_MS` | `500u` |  | azos_u32 | ms | (type) | design: Design choice | imported | Persistence of the freewheel monitor |
| `FCS_DRV_FUEL_P_MIN` | `0.5f` |  | azos_f32 | bar | any | design | imported | Lowest engine-inlet fuel pressure while running |
| `FCS_DRV_FUEL_P_MS` | `1000u` |  | azos_u32 | ms | (type) | design: Design choice | imported | Persistence of the fuel pressure monitor |
| `FCS_DRV_DISCRETE_MS` | `2000u` |  | azos_u32 | ms | (type) | design: Design choice | imported | Persistence of the filter, pump and transfer pump discretes |
| `FCS_DRV_XFER_MAIN_MIN` | `15.0f` |  | azos_f32 | kg | any | design: Design choice: the pumps are uncovered, and their pressure... | imported | Main-tank fuel above which a transfer pump must deliver |
| `FCS_DRV_LOW_LEVEL_MS` | `10000u` |  | azos_u32 | ms | (type) | design: Class figure: about 10 s, so that slosh in manoeuvres does not alert | imported | Persistence of the supply-tank low-level switches |
| `FCS_DRV_NR_DRIVEN` | `70.0f` |  | azos_f32 | % | any | design: Design choice | imported | Rotor speed above which the gearbox oil pump is driven and its pressure monitored |
| `FCS_DRV_MGB_OIL_P_MIN` | `1.5f` |  | azos_f32 | bar | any | design | imported | Lowest main gearbox oil pressure |
| `FCS_DRV_MGB_OIL_T_MAX` | `110.0f` |  | azos_f32 | deg C | any | design | imported | Highest main gearbox oil temperature |
| `FCS_DRV_TGB_OIL_T_MAX` | `110.0f` |  | azos_f32 | deg C | any | design | imported | Highest tail gearbox oil temperature |
| `FCS_DRV_VIB_1R_MAX` | `0.5f` |  | azos_f32 | in/s | any | design | imported | Highest main rotor 1/rev vibration |
| `FCS_DRV_VIB_NR_MAX` | `1.0f` |  | azos_f32 | in/s | any | design | imported | Highest main rotor blade-passage vibration |
| `FCS_DRV_VIB_TR_MAX` | `0.75f` |  | azos_f32 | in/s | any | design | imported | Highest tail drive shaft vibration |
| `FCS_DRV_VIB_MS` | `5000u` |  | azos_u32 | ms | (type) | design: Design choice: HUMS levels are averaged over several seconds | imported | Persistence of the vibration monitors |
| `FCS_DRV_FUEL_LOW_KG` | `50.0f` |  | azos_f32 | kg | any | design: Class figure: about 10 min at a cruise burn of 240 kg/h, close to... | imported | Fuel on board below which FUEL LOW is given |
| `FCS_DRV_FUEL_LOW_MS` | `10000u` |  | azos_u32 | ms | (type) | design: Design choice | imported | Persistence of the low-fuel quantity monitor |
| `FCS_DRV_UNUSABLE_KG` | `3.0f` |  | azos_f32 | kg | any | design | imported | Fuel that cannot be used (left in the tanks and lines) |
| `FCS_DRV_QTY_TAU_S` | `5.0f` |  | azos_f32 | s | any | design: Design choice: removes probe noise and slosh | imported | Time constant of the fuel quantity filter |
| `FCS_DRV_BURN_TAU_S` | `10.0f` |  | azos_f32 | s | any | design: Design choice: steadies the endurance | imported | Time constant of the fuel flow (burn) filter |
| `FCS_DRV_BURN_MIN_KGH` | `20.0f` |  | azos_f32 | kg/h | any | design: Design choice | imported | Burn below which no endurance is computed |
| `FCS_DRV_ENDURANCE_MAX_MIN` | `999.0f` |  | azos_f32 | min | any | design: Design choice | imported | Largest endurance reported |
| `FCS_DRV_QTY_MAX_KG` | `600.0f` |  | azos_f32 | kg | any | design: Design choice: above the largest tank | imported | Fuel per tank above which a quantity reading is out of range |
| `FCS_DRV_QTY_MIN_KG` | `(-5.0f)` | -5.0 | azos_f32 | kg | any | design: Design choice: probe tolerance below empty | imported | Fuel per tank below which a quantity reading is out of range |
| `FCS_DRV_LEAK_WINDOW_S` | `15.0f` |  | azos_f32 | s | any | design: Design choice | imported | Length of one window of the leak monitor |
| `FCS_DRV_LEAK_WINDOWS` | `3u` |  | azos_u32 | - | (type) | design: Design choice | imported | Windows in a row with an excess loss that confirm a leak |
| `FCS_DRV_LEAK_KGH` | `60.0f` |  | azos_f32 | kg/h | any | design: Design choice: well above the flowmeter and probe tolerances | imported | Loss in excess of the measured burn that counts as a leak |
| `FCS_DRV_S_PER_H` | `3600.0f` |  | azos_f32 | s/h | 3600 .. 3600 | definition | imported | Seconds per hour |
| `FCS_DRV_S_PER_MIN` | `60.0f` |  | azos_f32 | s/min | 60 .. 60 | definition | imported | Seconds per minute |
| `FCS_DRV_WF_MAX` | `1.0f` |  | azos_f32 | - | 1 .. 1 | icd: hal_engine_cmd_t::wf (hal.h) | imported | Largest fuel demand: the N2 topping loop gives this when it does not limit, 0..1 |
| `FCS_DRV_LATCHED_MS` | `0u` |  | azos_u32 | ms | (type) | definition | imported | Persistence of a detection already confirmed elsewhere (the overspeed trip, latched at full rate; the leak, confirmed over several windows) |
| `FCS_DRV_N2_MIN` | `(-5.0f)` | -5.0 | azos_f32 | % | any | design: Design choice: wider than any physical speed | imported | N2 reading range |
| `FCS_DRV_N2_MAX` | `160.0f` |  | azos_f32 | % | any | design: Design choice: wider than any physical speed | imported | N2 reading range |
| `FCS_DRV_FF_MIN` | `(-5.0f)` | -5.0 | azos_f32 | kg/h | any | design: Design choice | imported | Fuel flow reading range |
| `FCS_DRV_FF_MAX` | `400.0f` |  | azos_f32 | kg/h | any | design: Design choice | imported | Fuel flow reading range |
| `FCS_DRV_PRESS_MIN` | `(-0.5f)` | -0.5 | azos_f32 | bar | any | design: Design choice | imported | Pressure reading range |
| `FCS_DRV_PRESS_MAX` | `10.0f` |  | azos_f32 | bar | any | design: Design choice | imported | Pressure reading range |
| `FCS_DRV_TEMP_MIN` | `(-60.0f)` | -60.0 | azos_f32 | deg C | any | design: Design choice | imported | Temperature reading range |
| `FCS_DRV_TEMP_MAX` | `200.0f` |  | azos_f32 | deg C | any | design: Design choice | imported | Temperature reading range |
| `FCS_DRV_TQ_MIN` | `(-10.0f)` | -10.0 | azos_f32 | % | any | design: Design choice | imported | Torque reading range |
| `FCS_DRV_TQ_MAX` | `200.0f` |  | azos_f32 | % | any | design: Design choice | imported | Torque reading range |
| `FCS_DRV_VIB_MIN` | `(-0.1f)` | -0.1 | azos_f32 | in/s | any | design: Design choice | imported | Vibration reading range |
| `FCS_DRV_VIB_MAX` | `10.0f` |  | azos_f32 | in/s | any | design: Design choice | imported | Vibration reading range |
| `FCS_DRV_TR_SPD_DIFF` | `15.0f` |  | azos_f32 | % | 0 .. 100 | design: tail-rotor-failure.md | assumed | Tail gearbox output speed below the rotor speed by more than this: drive lost |
| `FCS_DRV_TR_SPD_MS` | `100u` |  | azos_u32 | ms | (type) | design: tail-rotor-failure.md | assumed | Persistence of the tail gearbox speed monitor |
| `FCS_DRV_TR_SPD_MIN` | `0.0f` |  | azos_f32 | % | any | design: tail-rotor-failure.md | assumed | Tail gearbox speed reading range |
| `FCS_DRV_TR_SPD_MAX` | `150.0f` |  | azos_f32 | % | any | design: tail-rotor-failure.md | assumed | Tail gearbox speed reading range |

### params/fcs_elec.ini

Header `apps/fcs/include/fcs_elec_params.h`; domain airborne, DAL B; 14 parameters. Parameters of the electrical power system monitoring of partition P2 (fcs_elec.c).

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `ELC_BUS_OFF_V` | `16.0f` |  | azos_f32 | V | 0.0 .. 28.0 | design: docs/design/electrical-power.md section 5 | reviewed | Bus voltage below which a bus is off |
| `ELC_BAT_DISCH_A` | `2.0f` |  | azos_f32 | A | 0.0 .. 100.0 | assumed | assumed | Battery current above which the battery is discharging |
| `ELC_BAT_CAP_AH` | `40.0f` |  | azos_f32 | Ah | 1.0 .. 200.0 | assumed | assumed | Battery capacity used for the endurance |
| `ELC_SOC_RESERVE` | `10.0f` |  | azos_f32 | % | 0.0 .. 50.0 | assumed | assumed | State of charge taken as not usable |
| `ELC_ENDURANCE_LOW_MIN` | `5.0f` |  | azos_f32 | min | 0.0 .. 60.0 | assumed | assumed | Battery endurance below which BATT LOW is raised |
| `ELC_ENDURANCE_MAX_MIN` | `999.0f` |  | azos_f32 | min | 1.0 .. 10000.0 | design: docs/design/electrical-power.md section 5 | reviewed | Largest endurance reported |
| `ELC_ENDURANCE_NONE` | `(-1.0f)` | -1.0 | azos_f32 | min | -1.0 .. -1.0 | design: docs/design/electrical-power.md section 5 | reviewed | Endurance reported while the battery is not the only source |
| `ELC_MIN_PER_H` | `60.0f` |  | azos_f32 | min/h | 60.0 .. 60.0 | definition | reviewed | Minutes per hour |
| `ELC_PCT` | `100.0f` |  | azos_f32 | % | 100.0 .. 100.0 | definition | reviewed | Percent of a ratio of 1 |
| `ELC_PERSIST_DATA` | `FCS_HALF_FRAMES(1000u)` | 80 | azos_u32 | frames | 1 .. 65535 | design: docs/design/electrical-power.md section 5 | reviewed | Electrical data missing or invalid, 1 s |
| `ELC_PERSIST_GEN` | `FCS_HALF_FRAMES(1000u)` | 80 | azos_u32 | frames | 1 .. 65535 | design: docs/design/electrical-power.md section 5 | reviewed | Generator off line with its engine running, 1 s |
| `ELC_PERSIST_BUS` | `FCS_HALF_FRAMES(500u)` | 40 | azos_u32 | frames | 1 .. 65535 | design: docs/design/electrical-power.md section 5 | reviewed | Bus off, 0.5 s |
| `ELC_PERSIST_BATT` | `FCS_HALF_FRAMES(1000u)` | 80 | azos_u32 | frames | 1 .. 65535 | design: docs/design/electrical-power.md section 5 | reviewed | Battery only, battery low, battery off line or bus tie open, 1 s |
| `ELC_PERSIST_DISCH` | `FCS_HALF_FRAMES(10000u)` | 800 | azos_u32 | frames | 1 .. 65535 | design: docs/design/electrical-power.md section 5 | reviewed | Battery discharging with a generator on line, 10 s |

### params/fcs_engine.ini

Header `apps/fcs/include/fcs_engine_params.h`; domain airborne, DAL A; 64 parameters. Thresholds, times, gains, fuel schedules and limits of the engine control of partition P1 (fcs_engine.c): start sequence, idle, rotor-speed governor, topping loops, torque sharing, one engine inoperative, failure detection and relight.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `FCS_ENG_N1_FUEL_ON` | `12.0f` |  | azos_f32 | % | 0 .. 100 | design: docs/design/control-law-design.md section 6.2 | imported | N1 at which ignition and fuel are switched on during a start (CRANK to LIGHTOFF) |
| `FCS_ENG_N1_STARTER_OFF` | `50.0f` |  | azos_f32 | % | 0 .. 100 | design: docs/design/control-law-design.md section 6.1 | imported | N1 above which the starter is cut out in ACCEL |
| `FCS_ENG_N1_IDLE_REACHED` | `66.0f` |  | azos_f32 | % | 0 .. 100 | design: docs/design/control-law-design.md section 6.2, 6.7 | imported | N1 at which a start or relight is complete (to IDLE or FLY), and at or above which an engine found running is taken over |
| `FCS_ENG_TOT_LIGHTOFF` | `300.0f` |  | azos_f32 | deg C | 0 .. 1000 | design: docs/design/control-law-design.md section 6.2 | imported | TOT above which light-off is seen (LIGHTOFF to ACCEL) |
| `FCS_ENG_TOT_START_MAX` | `819.0f` |  | azos_f32 | deg C | 0 .. 1000 | datasheet: EASA TCDS E.029 Arrius 2 series, Issue 09 (15 March 2019), page 9, IV.2.1 (Arrius 2B2 starting: 819 deg C unlimited, 910 deg C for 5 s) | reviewed | TOT limit during a start: above it the start aborts (HOT) |
| `FCS_ENG_N1_HUNG_RISE` | `1.0f` |  | azos_f32 | % | 0 .. 100 | design: docs/design/control-law-design.md section 6.2 | imported | Smallest N1 rise in a hung-start window (FCS_ENG_HUNG_FRAMES) of ACCEL |
| `FCS_ENG_CRANK_FRAMES` | `FCS_FRAMES(15000u)` | 2400 | azos_u32 | frames | 1 .. 65535 | design: docs/design/control-law-design.md section 6.2 | imported | Time allowed for the starter to bring N1 to FCS_ENG_N1_FUEL_ON (15 s) |
| `FCS_ENG_LIGHTOFF_FRAMES` | `FCS_FRAMES(10000u)` | 1600 | azos_u32 | frames | 1 .. 65535 | design: docs/design/control-law-design.md section 6.2 | imported | Time allowed for light-off after fuel on (10 s) |
| `FCS_ENG_HUNG_FRAMES` | `FCS_FRAMES(10000u)` | 1600 | azos_u32 | frames | 1 .. 65535 | design: docs/design/control-law-design.md section 6.2 | imported | Hung-start window: N1 is checked once per window of ACCEL (10 s) |
| `FCS_ENG_START_FRAMES` | `FCS_FRAMES(45000u)` | 7200 | azos_u32 | frames | 1 .. 65535 | design: docs/design/control-law-design.md section 6.2 | imported | Time allowed for a whole start, from CRANK (45 s) |
| `FCS_ENG_MOTOR_FRAMES` | `FCS_FRAMES(10000u)` | 1600 | azos_u32 | frames | 1 .. 65535 | design: docs/design/control-law-design.md section 6.2 | imported | Dry motoring after an aborted start (10 s) |
| `FCS_ENG_WF_START` | `0.12f` |  | azos_f32 | - | 0 .. 1 | design: docs/design/control-law-design.md section 6.1 | imported | Fuel demand at light-off |
| `FCS_ENG_WF_START_RAMP` | `0.02f` |  | azos_f32 | 1/s | 0 .. 1 | design: docs/design/control-law-design.md section 6.1 | imported | Rise of the start fuel demand in LIGHTOFF and ACCEL |
| `FCS_ENG_ACCEL_N1_IDLE` | `60.0f` |  | azos_f32 | % | 0 .. 100 | design: docs/design/control-law-design.md section 6.1 | imported | N1 above which ACCEL steers the fuel toward the idle N1 instead of ramping it |
| `FCS_ENG_ACCEL_IDLE_GAIN` | `10.0f` |  | azos_f32 | - | 0 .. 100 | design: docs/design/control-law-design.md section 6.1 | imported | Multiplier of FCS_ENG_K_IDLE_P for the steering toward the idle N1 in ACCEL |
| `FCS_ENG_N1_IDLE_REF` | `70.0f` |  | azos_f32 | % | 0 .. 100 | design: docs/design/control-law-design.md section 6.1 | imported | Ground-idle N1, the reference of the idle governor |
| `FCS_ENG_K_IDLE_P` | `0.01f` |  | azos_f32 | 1/% | 0 .. 1 | design: docs/design/control-law-design.md section 6.1 | imported | Idle governor proportional gain, fuel per % of N1 |
| `FCS_ENG_K_IDLE_I` | `0.02f` |  | azos_f32 | 1/(% s) | 0 .. 1 | design: docs/design/control-law-design.md section 6.1 | imported | Idle governor integral gain, fuel per % of N1 per second |
| `FCS_ENG_IDLE_INT_MIN` | `0.1f` |  | azos_f32 | - | 0 .. 1 | design: docs/design/control-law-design.md section 6.1 | imported | Lower limit of the idle governor integrator, fuel |
| `FCS_ENG_IDLE_INT_MAX` | `0.6f` |  | azos_f32 | - | 0 .. 1 | design: docs/design/control-law-design.md section 6.1 | imported | Upper limit of the idle governor integrator, fuel |
| `FCS_ENG_WF_RESUME_IDLE` | `0.3f` |  | azos_f32 | - | 0 .. 1 | design: docs/design/control-law-design.md section 6.7 | imported | Fuel demand when control of an engine found running is resumed with the switch at IDLE |
| `FCS_ENG_NR_REF` | `100.0f` |  | azos_f32 | % | 0 .. 120 | design: docs/design/control-law-design.md section 6.3 | imported | Governed rotor speed |
| `FCS_ENG_NR_RAMP` | `5.0f` |  | azos_f32 | %/s | 0 .. 100 | design: docs/design/control-law-design.md section 6.3 | imported | Rise of the governor reference at rotor run-up |
| `FCS_ENG_NR_DOT_TAU` | `0.05f` |  | azos_f32 | s | 0.00625 .. 10 | design: docs/design/control-law-design.md section 6 | imported | Time constant of the rotor speed rate filter |
| `FCS_ENG_K_GOV_P` | `0.03f` |  | azos_f32 | 1/% | 0 .. 1 | design: docs/design/control-law-design.md section 6.3 | imported | Governor proportional gain, fuel per % of NR |
| `FCS_ENG_K_GOV_I` | `0.04f` |  | azos_f32 | 1/(% s) | 0 .. 1 | design: docs/design/control-law-design.md section 6.3 | imported | Governor integral gain, fuel per % of NR per second |
| `FCS_ENG_K_GOV_D` | `0.02f` |  | azos_f32 | s/% | 0 .. 1 | design: docs/design/control-law-design.md section 6.3 | imported | Governor rotor-speed-rate damping, fuel per %/s of reference rate minus rotor speed rate |
| `FCS_ENG_GOV_INT_MAX` | `0.5f` |  | azos_f32 | - | 0 .. 1 | design: docs/design/control-law-design.md section 6.3 | imported | Limit of the governor integrator, plus or minus, fuel |
| `FCS_ENG_WF_FF0` | `0.47f` |  | azos_f32 | - | 0 .. 1 | design: docs/design/control-law-design.md section 6.3 | imported | Fuel feedforward at flat pitch |
| `FCS_ENG_WF_FF1` | `0.36f` |  | azos_f32 | - | 0 .. 1 | design: docs/design/control-law-design.md section 6.3 | imported | Fuel feedforward per unit of collective axis command |
| `FCS_ENG_WF_ACC` | `0.5f` |  | azos_f32 | 1/s | 0 .. 10 | design: docs/design/control-law-design.md section 6.1 | imported | Largest rise of the fuel demand while running |
| `FCS_ENG_WF_DEC` | `0.8f` |  | azos_f32 | 1/s | 0 .. 10 | design: docs/design/control-law-design.md section 6.1 | imported | Largest fall of the fuel demand while running |
| `FCS_ENG_WF_MIN_RUN` | `0.18f` |  | azos_f32 | - | 0 .. 1 | design: docs/design/control-law-design.md section 6.1 | imported | Least fuel demand while running (flame-out protection) |
| `FCS_ENG_N1_FLT_IDLE` | `65.0f` |  | azos_f32 | % | 0 .. 100 | design: docs/design/control-law-design.md section 6.4 | imported | Flight-idle N1: the least N1 governed in FLY and OEI |
| `FCS_ENG_K_LIM` | `0.004f` |  | azos_f32 | - | 0 .. 1 | design: docs/design/control-law-design.md section 6.4 | imported | Topping-loop gain, fuel per unit of scaled exceedance (torque in %) |
| `FCS_ENG_LIM_N1_SCALE` | `2.0f` |  | azos_f32 | 1/% | 0 .. 100 | design: docs/design/control-law-design.md section 6.4 | imported | Scale of an N1 error for the N1 topping and flight-idle loops |
| `FCS_ENG_LIM_TOT_SCALE` | `0.1f` |  | azos_f32 | 1/deg C | 0 .. 100 | design: docs/design/control-law-design.md section 6.4 | imported | Scale of a TOT error for the TOT topping loop |
| `FCS_ENG_LIM_TQ_SCALE` | `0.25f` |  | azos_f32 | 1/% | 0 .. 100 | design: docs/design/control-law-design.md section 6.4 | reviewed | Scale of a torque error for the torque topping loop |
| `FCS_ENG_AEO_N1_MAX` | `100.0f` |  | azos_f32 | % | 0 .. 120 | datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009), section 15 EC135 T2+, page 118, III.5.3.1 (AEO-TOP) | reviewed | N1 limit, all engines operating (take-off rating) |
| `FCS_ENG_AEO_TOT_MAX` | `897.0f` |  | azos_f32 | deg C | 0 .. 1000 | datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009), section 15 EC135 T2+, page 118, III.5.3.1 (AEO-TOP) | reviewed | TOT limit, all engines operating (take-off rating) |
| `FCS_ENG_AEO_TQ_MAX` | `78.0f` |  | azos_f32 | % | 0 .. 200 | datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009), section 15 EC135 T2+, page 118, III.5.3.1 (AEO-TOP) | reviewed | Torque limit of each engine, all engines operating (transmission take-off limit) |
| `FCS_ENG_OEI_N1_MAX` | `105.0f` |  | azos_f32 | % | 0 .. 120 | datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009), section 15 EC135 T2+, page 118, III.5.3.1 (30 sec OEI-TOP) | reviewed | N1 limit, one engine inoperative (30-second rating) |
| `FCS_ENG_OEI_TOT_MAX` | `1024.0f` |  | azos_f32 | deg C | 0 .. 1200 | datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009), section 15 EC135 T2+, page 118, III.5.3.1 (30 sec OEI-TOP) | reviewed | TOT limit, one engine inoperative (30-second rating) |
| `FCS_ENG_OEI_TQ_MAX` | `128.0f` |  | azos_f32 | % | 0 .. 200 | datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009), section 15 EC135 T2+, page 118, III.5.3.1 (30 sec OEI-TOP) | reviewed | Torque limit, one engine inoperative (30-second rating) |
| `FCS_ENG_TQ_MARGIN_NONE` | `100.0f` |  | azos_f32 | % | 0 .. 200 | design: docs/design/control-law-design.md section 6.8 | imported | Torque margin published to P0 when no engine delivers power |
| `FCS_ENG_OVERTORQUE_MARGIN` | `2.0f` |  | azos_f32 | % | 0 .. 100 | design: docs/design/control-law-design.md section 6.8 | imported | Torque above the active limit before an over-torque is reported |
| `FCS_ENG_OEI_EXIT_SHARE` | `0.8f` |  | azos_f32 | - | 0 .. 1 | design: docs/design/control-law-design.md section 6.5 | imported | Torque of the other engine, fraction of this engine's, at which OEI ends |
| `FCS_ENG_OEI_SPLIT_SHARE` | `0.5f` |  | azos_f32 | - | 0 .. 1 | design: docs/design/control-law-design.md section 6.5 | imported | Torque of the other engine, fraction of this engine's, below which a split arms OEI |
| `FCS_ENG_OEI_SPLIT_TQ` | `25.0f` |  | azos_f32 | % | 0 .. 100 | design: docs/design/control-law-design.md section 6.5 | imported | Own torque above which a split is judged |
| `FCS_ENG_OEI_SPLIT_N1` | `5.0f` |  | azos_f32 | % | 0 .. 100 | design: docs/design/control-law-design.md section 6.5 | imported | Shortfall of the other engine's N1 that confirms a split |
| `FCS_ENG_K_SHARE` | `0.002f` |  | azos_f32 | 1/% | 0 .. 1 | design: docs/design/control-law-design.md section 6.6 | imported | Torque-sharing gain, fuel per % of torque difference |
| `FCS_ENG_SHARE_MAX` | `0.05f` |  | azos_f32 | - | 0 .. 1 | design: docs/design/control-law-design.md section 6.6 | imported | Largest torque-sharing fuel increase |
| `FCS_ENG_SHARE_N1_MIN` | `75.0f` |  | azos_f32 | % | 0 .. 100 | design: docs/design/control-law-design.md section 6.6 | imported | N1 of the other engine below which sharing stops |
| `FCS_ENG_K_SHARE_I` | `0.004f` |  | azos_f32 | 1/(% s) | 0 .. 1 | design: docs/design/control-law-design.md section 6.6 | imported | Torque-matching integral gain, fuel per % of torque per second |
| `FCS_ENG_SHARE_DIFF_MAX` | `20.0f` |  | azos_f32 | % | 0 .. 100 | design: docs/design/control-law-design.md section 6.6 | imported | Largest torque difference used by the torque-matching integral |
| `FCS_ENG_N1_RUNNING_MIN` | `55.0f` |  | azos_f32 | % | 0 .. 100 | design: docs/design/control-law-design.md section 6.7 | imported | N1 below which a running engine has failed |
| `FCS_ENG_FAIL_FRAMES` | `FCS_FRAMES(300u)` | 48 | azos_u32 | frames | 1 .. 65535 | design: docs/design/control-law-design.md section 6.7 | imported | Persistence of a low N1 before the engine has failed (0.3 s) |
| `FCS_ENG_ECU_HOLD_FRAMES` | `FCS_FRAMES(100u)` | 16 | azos_u32 | frames | 4 .. 160 | design: docs/design/engine-control-units.md section 4.1 | reviewed | Time without a status from a channel in control of an engine control unit before the lane publishes the engine state of its own model (100 ms) |
| `FCS_ENG_RELIGHT_FRAMES` | `FCS_FRAMES(10000u)` | 1600 | azos_u32 | frames | 1 .. 65535 | design: docs/design/control-law-design.md section 6.7 | imported | Time allowed for an automatic relight (10 s) |
| `FCS_ENG_N1_RELIGHT_MIN` | `15.0f` |  | azos_f32 | % | 0 .. 100 | design: docs/design/control-law-design.md section 6.7 | imported | N1 below which a relight without the starter is given up |
| `FCS_ENG_WF_RELIGHT` | `0.3f` |  | azos_f32 | - | 0 .. 1 | design: docs/design/control-law-design.md section 6.1 | imported | Fuel demand at the start of an automatic relight |
| `FCS_ENG_WF_RELIGHT_RAMP` | `0.1f` |  | azos_f32 | 1/s | 0 .. 1 | design: docs/design/control-law-design.md section 6.1 | imported | Rise of the relight fuel demand |
| `FCS_ENG_WF_RELIGHT_MAX` | `0.6f` |  | azos_f32 | - | 0 .. 1 | design: docs/design/control-law-design.md section 6.1 | imported | Largest relight fuel demand |
| `FCS_ENG_N1_STOPPED` | `8.0f` |  | azos_f32 | % | 0 .. 100 | design: docs/design/control-law-design.md section 6.1 | imported | N1 below which a shut-down engine has stopped (SHUTDOWN to OFF) |

### params/fcs_envelope.ini

Header `apps/fcs/include/fcs_envelope_params.h`; domain airborne, DAL A; 8 parameters. Collective lever schedule and attitude limits of the NORMAL law, shared by the guidance (fcs_guidance.c) and the tactile cues (fcs_cue.c) so that the cues sit exactly where the protections act.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `FCS_LEVER_DETENT_POS` | `0.5f` |  | azos_f32 | - | any | design: control-law-design.md 5.1 (detent 0.45..0.55, HLR-FCS-030) | reviewed | Lever position of the centre of the hold detent (zero vertical-speed command), 0..1 |
| `FCS_LEVER_DETENT` | `0.05f` |  | azos_f32 | lever 0..1 | any | design: control-law-design.md 5.1 (detent 0.45..0.55, HLR-FCS-030) | reviewed | Half-width of the hold detent |
| `FCS_LEVER_CLIMB_MAX` | `7.5f` |  | azos_f32 | m/s | any | design: control-law-design.md 5.1 and 5.8 (+7.5 m/s at full up) | reviewed | Climb rate commanded with the lever fully up |
| `FCS_LEVER_DESC_MAX` | `5.0f` |  | azos_f32 | m/s | any | design: control-law-design.md 5.1 and 5.8 (-5 m/s at full down) | reviewed | Descent rate commanded with the lever fully down |
| `FCS_ENV_THETA_LIM_TRC` | `(20.0f * FCS_D2R)` | 0.3490658 | azos_f32 | rad | any | definition | imported | Pitch attitude limit at low speed (translational-rate command) |
| `FCS_ENV_THETA_LIM_FWD` | `(25.0f * FCS_D2R)` | 0.4363323 | azos_f32 | rad | any | definition | imported | Pitch attitude limit in forward flight |
| `FCS_ENV_PHI_LIM_TRC` | `(20.0f * FCS_D2R)` | 0.3490658 | azos_f32 | rad | any | design: control-law-design.md 5.8 (bank command 20 deg at low speed) | reviewed | Bank limit at low speed |
| `FCS_ENV_PHI_LIM_FWD` | `(35.0f * FCS_D2R)` | 0.6108652 | azos_f32 | rad | any | design: control-law-design.md 5.8 (bank command 35 deg in forward flight) | reviewed | Bank limit in forward flight |

### params/fcs_filter.ini

Header `apps/fcs/include/fcs_filter_params.h`; domain airborne, DAL A; 90 parameters. Constants of the input conditioning (fcs_cond.c): filters, pilot-input shaping, button debounce, raw air-data computation and the sensor monitors added for noise tolerance.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `FCP_PI` | `3.14159265f` | 3.141593 | azos_f32 | ? | any | definition | imported | pi |
| `FCP_P0` | `101325.0f` |  | azos_f32 | Pa | any | standard: ICAO Doc 7488 | imported | ISA sea-level pressure |
| `FCP_A0` | `340.294f` |  | azos_f32 | m/s | any | standard: ICAO Doc 7488 | imported | ISA sea-level speed of sound |
| `FCP_T0_K` | `288.15f` |  | azos_f32 | K | any | standard: ISA sea-level temperature, K | imported | ISA sea-level temperature |
| `FCP_C_TO_K` | `273.15f` |  | azos_f32 | K | any | definition | imported | Celsius to kelvin |
| `FCP_R_AIR` | `287.05287f` | 287.0529 | azos_f32 | J/(kg K) | any | standard: ISO 2533 (standard atmosphere) | imported | Specific gas constant of dry air |
| `FCP_GAMMA` | `1.4f` |  | azos_f32 | ? | any | standard: ISO 2533 (standard atmosphere) | imported | Ratio of specific heats |
| `FCP_RHO0` | `1.225f` |  | azos_f32 | kg/m^3 | any | standard: ISA sea-level density, kg/m^3 | imported | ISA sea-level density |
| `FCP_ST_A` | `0.2f` |  | azos_f32 | ? | any | definition | imported | Saint-Venant: (gamma - 1) / 2 |
| `FCP_ST_E` | `3.5f` |  | azos_f32 | ? | any | definition | imported | Saint-Venant: gamma / |
| `FCP_ST_INV_E` | `0.2857143f` |  | azos_f32 | ? | any | definition | imported | 1 / FCP_ST_E = 2/7 |
| `FCP_ST_K` | `5.0f` |  | azos_f32 | ? | any | definition | imported | 2 / |
| `FCP_ISA_H_K` | `44330.77f` |  | azos_f32 | m | any | standard: ISA troposphere: h = K | imported | ISA troposphere: h = K (1 - (p/p0)^N) |
| `FCP_ISA_H_N` | `0.1902632f` |  | azos_f32 | ? | any | standard: ISO 2533 (standard atmosphere) | imported | ISA troposphere exponent R L / g |
| `FCP_ISA_RHO_N` | `0.2349690f` | 0.234969 | azos_f32 | ? | any | standard: ISO 2533 (standard atmosphere) | imported | ISA troposphere density exponent 1 / (g / (L R) - 1) |
| `FCP_ISA_H_INV_N` | `5.255876f` |  | azos_f32 | ? | any | standard: ISO 2533 (standard atmosphere) | imported | 1 / FCP_ISA_H_N: p / p0 = (1 - h / K)^5.255876 |
| `FCP_ISA_LAPSE` | `0.0065f` |  | azos_f32 | K/m | any | standard: ISA troposphere temperature lapse rate, K/m | imported | ISA troposphere temperature lapse rate |
| `FCP_ISA_RATIO_MIN` | `0.5f` |  | azos_f32 | - | any | analysis: ISA (ICAO Doc 7488) pressure altitude h = K (1 - (p / p0)^0.1903), K 44330.8 m: a ratio of 0.5 is h 22 km | reviewed | Lowest 1 - h / K used (h about 22 km), keeps powf in range |
| `FCP_ISA_RATIO_MAX` | `1.2f` |  | azos_f32 | - | any | analysis: ISA (ICAO Doc 7488) pressure altitude h = K (1 - (p / p0)^0.1903), K 44330.8 m: a ratio of 1.2 is h -8.9 km | reviewed | Highest 1 - h / K used |
| `FCP_TS_MIN_K` | `180.0f` |  | azos_f32 | K | any | assumed | assumed | Lowest static temperature used |
| `FCP_TS_MAX_K` | `350.0f` |  | azos_f32 | K | any | assumed | assumed | Highest static temperature used |
| `FCP_TAT_RECOVERY` | `0.98f` |  | azos_f32 | - | any | assumed | assumed | Air temperature probe recovery factor |
| `FCP_BLADES` | `4.0f` |  | azos_f32 | ? | any | design: docs/design/noise-models.md section 3 | imported | Main-rotor blades: notch at the 4/rev blade-passage frequency |
| `FCP_ROTOR_HZ_100` | `6.605f` |  | azos_f32 | Hz | any | design: params/sim_pad.ini PAD_OMEGA0 | imported | Rotor frequency at 100 % NR (41.5 rad/s) |
| `FCP_NR_FULL` | `100.0f` |  | azos_f32 | % | any | definition | imported | NR of FCP_ROTOR_HZ_100 |
| `FCP_NOTCH_NR_MIN` | `50.0f` |  | azos_f32 | % | any | design: docs/design/noise-models.md section 3 | imported | Below this NR the notch is bypassed (no rotor vibration to remove) |
| `FCP_NOTCH_Q` | `3.0f` |  | azos_f32 | ? | any | design: docs/design/noise-models.md section 3 | imported | Notch quality factor: -3 dB width f0/3 (8.8 Hz at 26.4 Hz), 2.2 deg lag at 3 Hz |
| `FCP_ACC_LP_HZ` | `10.0f` |  | azos_f32 | Hz | any | design: docs/design/noise-models.md section 3 | imported | Accelerometer 2nd-order Butterworth low-pass |
| `FCP_FS_HZ` | `((azos_f32)FCS_RATE_HZ)` | 160.0 | azos_f32 | Hz | 1 .. inf | definition | imported | Filter sample rate (FCS frame) |
| `FCP_TUSTIN_K` | `(2.0f * FCP_FS_HZ)` | 320.0 | azos_f32 | 1/s | 0 .. inf | definition | imported | Constant 2/T of the bilinear (Tustin) transform s = (2/T) (z - 1) / (z + 1) at the filter sample rate (TOT lead compensation) |
| `FCP_NYQ_MARGIN` | `0.45f` |  | azos_f32 | - | any | assumed | assumed | Highest notch frequency as a fraction of the sample rate |
| `FCP_BW_Q` | `0.70710678f` | 0.7071068 | azos_f32 | ? | any | definition | imported | Butterworth quality factor 1/sqrt(2) |
| `FCP_EVENT_HOLD` | `FCS_FRAMES(1000u)` | 160 | azos_u32 | frames | (type) | assumed | assumed | Frames a one-frame event (filter reset) stays reported, so the 40 Hz fault process sees it (1 s) |
| `FCP_NR_STARTUP` | `FCS_FRAMES(1000u)` | 160 | azos_u32 | frames | (type) | design: HLR-FCS-113 (after the first second of operation) | reviewed | Frames after start before an invalid rotor speed is reported (1 s) |
| `FCP_TOT_TAU` | `0.6f` |  | azos_f32 | s | any | datasheet | imported | TOT thermocouple time constant cancelled by the lead compensation |
| `FCP_TOT_LEAD_F` | `0.05f` |  | azos_f32 | s | any | design: docs/design/noise-models.md section 3 | imported | Lead-compensation filter time constant |
| `FCP_STICK_LP_HZ` | `8.0f` |  | azos_f32 | Hz | any | design: docs/design/noise-models.md section 3 | imported | Inceptor 2nd-order low-pass |
| `FCP_SPIKE_THR` | `0.02f` |  | azos_f32 | fraction of half-span | any | assumed | assumed | A sample this far from both neighbours, in the same direction, is a spike (10x tremor, 1 % of span) |
| `FCP_SPIKE_WINDOW` | `FCS_FRAMES(1000u)` | 160 | azos_u32 | frames (1 s) | (type) | design: noise-models.md section 5 (FLT_INCEPT_SPIKE: more than 8 spikes in 1 s) | reviewed | Spike-rate window |
| `FCP_SPIKE_MAX` | `8u` |  | azos_u32 | count | (type) | design: noise-models.md section 5 (FLT_INCEPT_SPIKE: more than 8 spikes in 1 s) | reviewed | More spikes than this in a window: intermittent inceptor sensor |
| `FCP_STICK_DB` | `0.05f` |  | azos_f32 | fraction | any | design: control-law-design.md 5.1 (dead band of 0.05) | reviewed | Cyclic and pedal dead band |
| `FCP_STICK_HYST` | `0.01f` |  | azos_f32 | ? | any | design: docs/design/noise-models.md section 3 | imported | Hysteresis above the dead band to leave the centre |
| `FCP_DETENT` | `0.05f` |  | azos_f32 | - | any | design: control-law-design.md 5.1 (detent 0.45..0.55) | reviewed | Collective detent half-width around mid lever |
| `FCP_DETENT_HYST` | `0.01f` |  | azos_f32 | ? | any | design: docs/design/noise-models.md section 3 | imported | Hysteresis to leave the detent |
| `FCP_LEVER_MID` | `0.5f` |  | azos_f32 | - | any | design: control-law-design.md 5.1 (detent 0.45..0.55) | reviewed | Collective detent centre |
| `FCP_BTNS` | `16u` |  | azos_u32 | count | (type) | definition: the low 16 bits of the button word, which hold the 13 HAL_BTN_\* buttons (hal.h) | reviewed | Buttons in the button word |
| `FCP_BTN_LOCKOUT` | `FCS_FRAMES(350u)` | 56 | azos_u32 | frames | (type) | design: covers press and release bounce of a press up to 0.35 s | imported | Frames a button is ignored after an accepted press |
| `FCP_BTN_STUCK` | `FCS_FRAMES(5000u)` | 800 | azos_u32 | frames | (type) | design: docs/design/noise-models.md section 3 | imported | Frames pressed without a break before the button counts as stuck (5 s) |
| `FCP_IMU_TEMP_MIN` | `(-40.0f)` | -40.0 | azos_f32 | deg C | any | datasheet: STIM300 datasheet | imported | Lowest operating IMU temperature |
| `FCP_IMU_TEMP_MAX` | `85.0f` |  | azos_f32 | deg C | any | datasheet: STIM300 datasheet | imported | Highest operating IMU temperature |
| `FCP_IMU_TEMP_PERSIST` | `FCS_FRAMES(1000u)` | 160 | azos_u32 | frames | (type) | design: HLR-FCS-106 (outside -40 to 85 deg C for 1 s) | reviewed | Over-temperature persistence (1 s) |
| `FCP_IMU_STATUS_BAD` | `(HAL_IMU_ST_GYRO_SAT \| HAL_IMU_ST_ACC_SAT \| HAL_IMU_ST_BI...` | 11 | azos_u32 | - | (type) | design: HLR-FCS-106 (a saturation or a BIT failure) | reviewed | Status bits that invalidate the IMU data |
| `FCP_IMU_N` | `6u` |  | azos_u32 | count | 6 .. 6 | definition | imported | IMU values: p, q, r, ax, ay, az |
| `FCP_IMU_ACC0` | `3u` |  | azos_u32 | count | 3 .. 3 | definition | imported | Index of the first acceleration |
| `FCP_MAG_N` | `3u` |  | azos_u32 | count | 3 .. 3 | definition | imported | Magnetometer values: bx, by, bz |
| `FCP_INC_N` | `4u` |  | azos_u32 | count | 4 .. 4 | definition | imported | Inceptors: lon, lat, coll, ped |
| `FCP_MEDIAN_HIST` | `2u` |  | azos_u32 | count | 2 .. 2 | definition | imported | Past raw samples kept per inceptor for the spike filter (fcs_cond_t::stick_hist) |
| `FCP_IMU_STUCK` | `FCS_FRAMES(100u)` | 16 | azos_u32 | frames | (type) | design: HLR-FCS-107 (identical for 100 ms) | reviewed | Identical raw IMU frames, while the vote changes, that mean a frozen IMU (100 ms) |
| `FCP_MAG_STUCK` | `FCS_FRAMES(1000u)` | 160 | azos_u32 | frames | (type) | design: HLR-FCS-108 (identical for 1 s) | reviewed | Identical raw magnetometer frames, while the vote changes, that mean a frozen sensor |
| `FCP_MOVE_RATE` | `1.0e-4f` | 0.0001 | azos_f32 | rad/s | any | analysis: above filter rounding, below sensor noise | imported | Voted rate change per frame that counts as motion |
| `FCP_MOVE_ACC` | `1.0e-3f` | 0.001 | azos_f32 | m/s^2 | any | assumed | assumed | Voted acceleration change per frame that counts as motion |
| `FCP_MOVE_MAG` | `1.0f` |  | azos_f32 | nT | any | assumed | assumed | Voted field change per frame that counts as motion |
| `FCP_PS_MIN` | `10000.0f` |  | azos_f32 | Pa | any | analysis: ISA (ICAO Doc 7488): 10 kPa is about 16.2 km, above the service ceiling | reviewed | Lowest plausible static pressure |
| `FCP_PS_MAX` | `110000.0f` |  | azos_f32 | Pa | any | analysis: ISA (ICAO Doc 7488): 110 kPa is about -700 m, below any airfield on a low-pressure day | reviewed | Highest plausible static pressure |
| `FCP_QC_MIN` | `(-500.0f)` | -500.0 | azos_f32 | Pa | any | analysis: negative: noise and gusts at rest | imported | Lowest plausible impact pressure |
| `FCP_QC_MAX` | `20000.0f` |  | azos_f32 | Pa | any | analysis: about 175 m/s | imported | Highest plausible impact pressure |
| `FCP_PRESS_PERSIST` | `FCS_FRAMES(100u)` | 16 | azos_u32 | frames | (type) | design: HLR-FCS-104 (reported after 100 ms) | reviewed | Pressure out-of-range persistence (100 ms) |
| `FCP_RATE_TAU` | `0.5f` |  | azos_f32 | s | any | design: docs/design/noise-models.md section 3 | imported | Pressure vertical-speed filter time constant |
| `FCP_TAT_MIN` | `(-70.0f)` | -70.0 | azos_f32 | deg C | any | design: noise-models.md section 5 (FLT_TAT_RANGE: TAT outside -70 to 100 deg C) | reviewed | Lowest plausible air temperature probe reading |
| `FCP_TAT_MAX` | `100.0f` |  | azos_f32 | deg C | any | design: noise-models.md section 5 (FLT_TAT_RANGE: TAT outside -70 to 100 deg C) | reviewed | Highest plausible air temperature probe reading |
| `FCP_HEAT_MIN_A` | `1.0f` |  | azos_f32 | A | any | design: docs/design/noise-models.md section 3 | imported | Probe heater current below which the heater has failed |
| `FCP_HEAT_PERSIST` | `FCS_FRAMES(2000u)` | 320 | azos_u32 | frames | (type) | design: docs/design/noise-models.md section 3 | imported | Heater-current persistence (2 s) |
| `FCP_MAG_F_NOM` | `49500.0f` |  | azos_f32 | nT | any | standard: WMM2025 at 52 N 5 E | imported | Expected field strength at the operating area |
| `FCP_MAG_F_TOL` | `0.3f` |  | azos_f32 | fraction | any | design: docs/design/noise-models.md section 3 | imported | Allowed field-strength deviation |
| `FCP_MAG_RANGE_PERSIST` | `FCS_FRAMES(1000u)` | 160 | azos_u32 | frames | (type) | design: docs/design/noise-models.md section 3 | imported | Field-strength persistence (1 s) |
| `FCP_RADALT_THR_K` | `0.06f` |  | azos_f32 | fraction | any | analysis: 2 x 3 sigma of 0.5 % scale error, high level | imported | Radar-altimeter miscompare threshold growth with height (2 x 3 sigma of 0.5 % scale error, high level) |
| `FCP_AIR_LOWSPEED` | `15.0f` |  | azos_f32 | m/s | any | design: Cross-lane monitor tuning for noise tolerance (fcs_vote.c) | imported | Below this voted airspeed the airspeed and pressure vertical-speed miscompares are not counted (rotor downwash) |
| `FCP_MAG_THR` | `4000.0f` |  | azos_f32 | nT | any | analysis: above 3.5 sigma of the lane-to-lane difference at level high:... | imported | Magnetometer miscompare threshold per axis |
| `FCP_TAT_THR` | `5.0f` |  | azos_f32 | deg C | any | design: Cross-lane monitor tuning for noise tolerance (fcs_vote.c) | imported | Air temperature probe miscompare threshold |
| `FCP_TAT_PERSIST` | `FCS_FRAMES(10000u)` | 1600 | azos_u32 | frames | (type) | design: Cross-lane monitor tuning for noise tolerance (fcs_vote.c) | imported | Air temperature probe miscompare persistence (10 s) |
| `FCP_INVALID_PERSIST` | `{ FCS_FRAMES(100u), FCS_FRAMES(100u), FCS_FRAMES(500u), F...` |  | azos_u32[] | frames | (type) | design: Cross-lane monitor tuning for noise tolerance (fcs_vote.c) | imported | Persistence of a sensor's invalid indication before it is reported, frames, by sensor group: IMU, AHRS 100 ms; air data 0.5 s; radar altimeter 2 s (dropouts at the range limit and in steep bank); GNSS 5 s (short outages); inceptors, rotor speed, LVDTs 100 ms; engines 0.5 s; magnetometer 1 s |
| `FCP_ENG_TOT_PERSIST` | `FCS_HALF_FRAMES(1000u)` | 80 | azos_u32 | half-rate frames | (type) | analysis: thermocouple noise and lag | imported | TOT above the limit for 1 s (thermocouple noise and lag), monitor frames |
| `FCP_ENG_TQ_PERSIST` | `FCS_HALF_FRAMES(500u)` | 40 | azos_u32 | half-rate frames | (type) | design: HLR-FCS-119 (0.5 s for torque) | reviewed | Torque above the limit for 0.5 s, monitor frames |
| `FCP_ENG_N1_PERSIST` | `FCS_HALF_FRAMES(500u)` | 40 | azos_u32 | half-rate frames | (type) | design: HLR-FCS-119 (0.5 s for N1) | reviewed | N1 above the limit for 0.5 s, monitor frames |
| `FCP_ECU_REV_PERSIST` | `FCS_HALF_FRAMES(50u)` | 4 | azos_u32 | half-rate frames | 1 .. 80 | design: docs/design/engine-control-units.md section 8.1 | reviewed | The transfer valve of a fuel metering unit reported on its reversion governor for 50 ms, monitor frames, before ENG n FUEL REV |
| `FCP_ECU_SILENT_PERSIST` | `FCS_HALF_FRAMES(500u)` | 40 | azos_u32 | half-rate frames | 8 .. 400 | design: docs/design/engine-control-units.md section 8.1 | reviewed | No status from either channel of the unit of a running engine for 0.5 s, monitor frames, before ENG n FUEL REV |
| `FCP_ECU_CH_PERSIST` | `FCS_HALF_FRAMES(1000u)` | 80 | azos_u32 | half-rate frames | 8 .. 800 | design: docs/design/engine-control-units.md section 8.1 | reviewed | A channel of a unit not healthy or not heard for 1 s, monitor frames, before ENG n ECU |
| `FCP_ECU_LANES_PERSIST` | `FCS_HALF_FRAMES(1000u)` | 80 | azos_u32 | half-rate frames | 50 .. 800 | design: docs/design/engine-control-units.md section 8.1 | reviewed | The channel in control reporting that it hears no lane for 1 s, monitor frames, before ENG n ECU |
| `FCP_ECU_UNTESTED_PERSIST` | `FCS_HALF_FRAMES(500u)` | 40 | azos_u32 | half-rate frames | 8 .. 800 | design: docs/design/engine-control-units.md section 8.1 | reviewed | FLY selected on the ground with a running engine and no reversion test passed for 0.5 s, monitor frames, before ENG n REV UNTESTED |
| `FCP_ECU_TEST_HOLD` | `FCS_HALF_FRAMES(4000u)` | 320 | azos_u32 | half-rate frames | 280 .. 480 | design: docs/design/engine-control-units.md section 8.1 | reviewed | Longest time the report "reversion test running" keeps ENG n FUEL REV off, on the ground (4 s), monitor frames |

### params/fcs_fms.ini

Header `apps/fcs/include/fcs_fms_params.h`; domain airborne, DAL A; 106 parameters. Flight-management parameters: every constant of the FMS in one place.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `FMS_DT` | `((azos_f32)AZOS_MAJOR_US * 1.0e-6f)` | 0.025 | azos_f32 | s | any | definition: AZOS_MAJOR_US, the FMS step runs once per major frame (HLR-FCS-120) | reviewed | FMS period |
| `FMS_STEPS` | `((((azos_u32)(ms) * 1000u) + (AZOS_MAJOR_US / 2u)) / AZOS...` |  | macro | - |  | definition: milliseconds to FMS steps of AZOS_MAJOR_US, rounded to the nearest | reviewed | Number of FMS steps in ms milliseconds |
| `FMS_POS_MAX` | `GEO_FRAME_MAX` | 4000000.0 | azos_f32 | m | 1000.0 .. 8.0e6 | analysis: long-range-navigation.md section 4 (error budget and limits) | reviewed | Largest distance of a waypoint from the route's reference point, and longest leg |
| `FMS_CM` | `0.01f` |  | azos_f32 | m | 0.0099 .. 0.0101 | icd: docs/icd/avionics-buses.md section 3, route segments | reviewed | Metres of one unit of the uploaded altitudes (cm) and metres per second of one unit of the uploaded speeds (cm/s) |
| `FMS_ALT_MIN` | `(-500.0f)` | -500.0 | azos_f32 | m | any | design: control-law-design.md 5.9 (altitudes with the origin elevation -500 to 6000 m) | reviewed | Lowest waypoint or origin altitude above mean sea level |
| `FMS_ALT_MAX` | `6000.0f` |  | azos_f32 | m | any | design: control-law-design.md 5.9 (altitudes with the origin elevation -500 to 6000 m) | reviewed | Highest waypoint or origin altitude above mean sea level |
| `FMS_SPD_MIN` | `5.0f` |  | azos_f32 | m/s | any | design: control-law-design.md 5.9 (speeds 5 to 75 m/s) | reviewed | Lowest leg speed |
| `FMS_SPD_MAX` | `75.0f` |  | azos_f32 | m/s | any | design: control-law-design.md 5.4, equal to GUI_SPD_MAX, the guidance speed-reference limit | reviewed | Highest leg speed |
| `FMS_LEG_MIN` | `50.0f` |  | azos_f32 | m | any | design: HLR-FCS-121 | reviewed | Shortest leg between two consecutive waypoints |
| `FMS_FINAL_MIN` | `500.0f` |  | azos_f32 | m | any | design: HLR-FCS-121 | reviewed | Shortest final leg (to the landing point), m: room to settle on the approach |
| `FMS_AGREE_MS` | `1000u` |  | azos_u32 | ms | (type) | design: HLR-FCS-122 | reviewed | Time a valid upload may wait for the other lanes to agree before it is rejected |
| `FMS_CRC_POLY` | `0xEDB88320u` | 3988292384 | azos_u32 | - | (type) | standard: IEEE 802.3 CRC-32, polynomial 0x04C11DB7 bit-reversed | reviewed | Route CRC-32: reflected polynomial |
| `FMS_CRC_INIT` | `0xFFFFFFFFu` | 4294967295 | azos_u32 | - | (type) | standard: IEEE 802.3 CRC-32, initial value and final exclusive-or 0xFFFFFFFF | reviewed | Route CRC-32: initial register value and final exclusive-or |
| `FMS_CRC_BITS` | `8u` |  | azos_u32 | bits | (type) | definition: bits of a byte | reviewed | Route CRC-32: bits per byte processed |
| `FMS_BYTE_MASK` | `0xFFu` | 255 | azos_u32 | mask | (type) | definition: the 8 bits of a byte | reviewed | Mask of the least significant byte of a word |
| `FMS_DISC_MS` | `2000u` |  | azos_u32 | ms | (type) | assumed | assumed | AP DISCONNECT annunciation after the FMS drops itself |
| `FMS_L1_PER_V` | `4.5f` |  | azos_f32 | s | any | analysis: Park, Deyst and How, AIAA 2004-4900, L1 = zeta T V / pi with zeta 0.707 and T 20 s | reviewed | L1 distance per m/s of ground speed, s: zeta T / pi with damping 0.707 and period 20 s |
| `FMS_L1_MIN` | `60.0f` |  | azos_f32 | m | any | design: control-law-design.md 5.9 (L1 = max(60 m, 4.5 s x V)) | reviewed | Shortest L1 distance |
| `FMS_L1_GAIN` | `2.0f` |  | azos_f32 | - | any | analysis: Park, Deyst and How, AIAA 2004-4900, a = 2 V^2 sin(eta) / L1 | reviewed | Lateral acceleration gain of the L1 law (a = K V^2 sin(eta) / L1), dimensionless |
| `FMS_PHI_MAX` | `(30.0f * 0.0174532925f)` | 0.5235988 | azos_f32 | rad | any | design: HLR-FCS-125 | reviewed | Largest bank command of the FMS |
| `FMS_PHI_TURN` | `(20.0f * 0.0174532925f)` | 0.3490658 | azos_f32 | rad | any | design: HLR-FCS-124 | reviewed | Bank used to plan fly-by turns |
| `FMS_PHI_RATE` | `(10.0f * 0.0174532925f)` | 0.1745329 | azos_f32 | rad/s | any | design: HLR-FCS-125 | reviewed | Bank-command rate limit |
| `FMS_TURN_MAX` | `(120.0f * 0.0174532925f)` | 2.094395 | azos_f32 | rad | any | design: HLR-FCS-124 | reviewed | Largest track change flown as a fly-by turn; larger changes are flown over |
| `FMS_TURN_MIN` | `(1.0f * 0.0174532925f)` | 0.01745329 | azos_f32 | rad | any | design: HLR-FCS-124 | reviewed | Smallest track change flown as a turn; smaller changes are sequenced at the waypoint |
| `FMS_ICPT_FRAC` | `0.70710678f` | 0.7071068 | azos_f32 | - | any | analysis: with the reference point L1 ahead, a cross-track error of L1 / sqrt(2) gives the 45 deg intercept of HLR-FCS-125 | reviewed | Cross-track error, as a fraction of L1, beyond which the path is intercepted at 45 deg |
| `FMS_ARC_AHEAD_MAX` | `1.5707963f` | 1.570796 | azos_f32 | rad | any | assumed | assumed | Largest angle around a turn's centre between the aircraft and its reference point |
| `FMS_TURN_V_MIN` | `10.0f` |  | azos_f32 | m/s | any | design: control-law-design.md 5.9 (turns planned at the present ground speed, at least 10 m/s) | reviewed | Lowest speed used to plan a turn |
| `FMS_TURN_LEAD_FRAC` | `0.5f` |  | azos_f32 | - | any | design: HLR-FCS-124 (lead at most half of either leg) | reviewed | Largest fraction of either adjacent leg taken by a fly-by turn's lead distance |
| `FMS_K_XT` | `0.2f` |  | azos_f32 | 1/s | any | design: control-law-design.md 5.9 (0.2 /s times the cross-track error at low speed) | reviewed | Low-speed cross-track gain: lateral speed per m of cross-track error |
| `FMS_VXT_MAX` | `3.0f` |  | azos_f32 | m/s | any | design: control-law-design.md 5.9 (at most 3 m/s across) | reviewed | Low-speed cross-track speed limit |
| `FMS_K_H` | `0.25f` |  | azos_f32 | 1/s | any | design: control-law-design.md 5.9 (0.25 /s times the altitude error) | reviewed | Altitude-error gain of the vertical path |
| `FMS_T_LOOK` | `2.0f` |  | azos_f32 | s | any | design: control-law-design.md 5.9 (rate of change of the target over 2 s of flight) | reviewed | Look-ahead used for the vertical feed-forward |
| `FMS_CLIMB_MAX` | `4.0f` |  | azos_f32 | m/s | any | design: HLR-FCS-126 | reviewed | Largest climb rate in forward flight |
| `FMS_CLIMB_HOVER` | `1.5f` |  | azos_f32 | m/s | any | design: HLR-FCS-126 | reviewed | Climb rate allowed in the hover (rising linearly to FMS_CLIMB_MAX at FMS_CLIMB_V) |
| `FMS_CLIMB_V` | `15.0f` |  | azos_f32 | m/s | any | design: control-law-design.md 5.9 (1.5 m/s in the hover rising to 4 m/s at 15 m/s) | reviewed | Ground speed from which the full climb rate is allowed |
| `FMS_CLIMB_OEI` | `1.0f` |  | azos_f32 | m/s | any | design: HLR-FCS-130 | reviewed | Largest climb rate with one engine inoperative |
| `FMS_DESC_MAX` | `4.0f` |  | azos_f32 | m/s | any | design: HLR-FCS-126 | reviewed | Largest descent rate |
| `FMS_TAN_DESC` | `0.0699268f` |  | azos_f32 | m/m | any | design: HLR-FCS-126 (tan 4 deg) | reviewed | Gradient of en-route descents (4 deg) |
| `FMS_TAN_APP` | `0.1227846f` |  | azos_f32 | m/m | any | design: HLR-FCS-128 (tan 7 deg) | reviewed | Gradient of the final approach glide path (7 deg) |
| `FMS_HOVER_HGT` | `15.0f` |  | azos_f32 | m | any | design: HLR-FCS-128 | reviewed | Hover height above the landing point at the end of the approach |
| `FMS_FLOOR_HGT` | `15.0f` |  | azos_f32 | m | any | design: HLR-FCS-126 | reviewed | Lowest height above the ground of the vertical path (radar height floor) |
| `FMS_D_FAF` | `2000.0f` |  | azos_f32 | m | any | design: HLR-FCS-127 | reviewed | Distance of the final approach fix from the landing point |
| `FMS_CRZ_CAPTURE` | `5.0f` |  | azos_f32 | m | any | assumed | assumed | CLIMB becomes CRUISE within this distance below the altitude target |
| `FMS_CRZ_LEAVE` | `30.0f` |  | azos_f32 | m | any | assumed | assumed | CRUISE becomes CLIMB more than this distance below the altitude target |
| `FMS_DESC_MARGIN` | `1.0f` |  | azos_f32 | m | any | assumed | assumed | The altitude target counts as a descent this far below the leg level |
| `FMS_V_APP` | `25.0f` |  | azos_f32 | m/s | any | design: HLR-FCS-127 | reviewed | Approach ground speed at the final approach fix |
| `FMS_A_SLOW` | `0.3f` |  | azos_f32 | m/s^2 | any | design: HLR-FCS-127 | reviewed | Deceleration before the final approach fix |
| `FMS_A_FIN` | `0.4f` |  | azos_f32 | m/s^2 | any | design: HLR-FCS-127 | reviewed | Deceleration to the hover on the final approach and at hover points |
| `FMS_K_STOP` | `0.35f` |  | azos_f32 | 1/s | any | assumed | assumed | Speed per m of distance close to a stop (position-capture gain) |
| `FMS_V_OEI` | `35.0f` |  | azos_f32 | m/s | any | design: HLR-FCS-130 | reviewed | Safe single-engine speed (close to the minimum-power speed) |
| `FMS_CAPTURE_D` | `3.0f` |  | azos_f32 | m | any | design: HLR-FCS-128 (within 3 m of the point) | reviewed | Distance from a hover or landing point that counts as over it |
| `FMS_CAPTURE_GS` | `1.5f` |  | azos_f32 | m/s | any | design: control-law-design.md 5.9 (within 3 m of the landing point and below 1.5 m/s) | reviewed | Ground speed below which a hover or landing point can be captured |
| `FMS_DWELL_MS` | `10000u` |  | azos_u32 | ms | (type) | design: HLR-FCS-124 | reviewed | Hover time at a hover point |
| `FMS_LAND_DH` | `3.0f` |  | azos_f32 | m | any | design: HLR-FCS-128 | reviewed | Landing hover: largest height error before AUTO LAND |
| `FMS_LAND_GS` | `0.7f` |  | azos_f32 | m/s | any | design: HLR-FCS-128 | reviewed | Landing hover: largest ground speed before AUTO LAND |
| `FMS_LAND_STABLE_MS` | `3000u` |  | azos_u32 | ms | (type) | design: HLR-FCS-128 | reviewed | Landing hover: time stable before AUTO LAND |
| `FMS_LAND_WAIT_MS` | `20000u` |  | azos_u32 | ms | (type) | design: control-law-design.md 5.9 (or after 20 s within 5 m of the point) | reviewed | Landing hover: AUTO LAND after this time even if not yet stable |
| `FMS_LAND_WAIT_D` | `5.0f` |  | azos_f32 | m | any | design: control-law-design.md 5.9 (or after 20 s within 5 m of the point) | reviewed | Landing hover: largest distance from the landing point for the late AUTO LAND |
| `FMS_LAND_VS_OEI` | `0.4f` |  | azos_f32 | m/s | any | analysis: FMS descent instead of AUTO LAND, whose step to its descent rate... | imported | Descent rate to touchdown with one engine inoperative (FMS descent instead of AUTO LAND, whose step to its descent rate would leave no torque margin) |
| `FMS_LAND_VS_RAMP` | `0.05f` |  | azos_f32 | m/s^2 | any | assumed | assumed | Rate of change of the vertical-speed command of that descent |
| `FMS_ETA_LAND` | `25.0f` |  | azos_f32 | s | any | assumed | assumed | Time allowed for touchdown and landing hover in the time estimate |
| `FMS_ETA_FRAC` | `0.5f` |  | azos_f32 | - | any | assumed | assumed | Fraction of the leg speed below which the ground speed is not used for the time estimate |
| `FMS_ETA_V_MIN` | `5.0f` |  | azos_f32 | m/s | any | assumed | assumed | Lowest speed used for the time estimate |
| `FMS_GATE_HGT` | `150.0f` |  | azos_f32 | m | any | design: HLR-FCS-129 | reviewed | Gates are monitored below this height above the landing point (decision height) |
| `FMS_GATE_D_MIN` | `60.0f` |  | azos_f32 | m | any | design: control-law-design.md 5.9 (more than 60 m to go) | reviewed | Gates are no longer monitored this close to the landing point (final deceleration) |
| `FMS_GATE_H_MIN` | `10.0f` |  | azos_f32 | m | any | design: HLR-FCS-129 | reviewed | Smallest glide-path gate (altitude off the path) |
| `FMS_GATE_H_K` | `0.15f` |  | azos_f32 | - | any | design: HLR-FCS-129 (15 % of the height) | reviewed | Glide-path gate per m of height above the landing point |
| `FMS_GATE_V_FAST` | `8.0f` |  | azos_f32 | m/s | any | design: HLR-FCS-129 | reviewed | Gate on ground speed above the target |
| `FMS_GATE_V_SLOW` | `10.0f` |  | azos_f32 | m/s | any | design: HLR-FCS-129 | reviewed | Gate on ground speed below the target |
| `FMS_GATE_XT` | `40.0f` |  | azos_f32 | m | any | design: HLR-FCS-129 | reviewed | Gate on cross-track error |
| `FMS_GATE_MS` | `2000u` |  | azos_u32 | ms | (type) | design: HLR-FCS-129 | reviewed | Time outside a gate before a go-around |
| `FMS_MA_HGT` | `150.0f` |  | azos_f32 | m | any | design: HLR-FCS-129 | reviewed | Missed-approach height above the landing point |
| `FMS_MA_SPD` | `30.0f` |  | azos_f32 | m/s | any | design: HLR-FCS-129 | reviewed | Missed-approach ground speed |
| `FMS_MA_CAPTURE` | `20.0f` |  | azos_f32 | m | any | assumed | assumed | The climb-out ends this close below the missed-approach altitude |
| `FMS_FIX_DIST` | `3000.0f` |  | azos_f32 | m | any | design: HLR-FCS-129 | reviewed | Distance of the re-entry fix before the landing point on the final track |
| `FMS_FIX_SPD` | `35.0f` |  | azos_f32 | m/s | any | assumed | assumed | Ground speed to the re-entry fix |
| `FMS_GA_MAX` | `2u` |  | azos_u32 | count | (type) | design: HLR-FCS-129 (after two go-arounds) | reviewed | Go-arounds flown with a new approach; after more, the FMS hovers at the missed-approach altitude and leaves the landing to the pilot |
| `FMS_LIM_MS` | `3000u` |  | azos_u32 | ms | (type) | design: HLR-FCS-132 | reviewed | Bank command at its limit for this long reports a guidance limit |
| `FMS_LIM_XT` | `50.0f` |  | azos_f32 | m | any | design: control-law-design.md 5.9 (bank at its limit for 3 s within 50 m of the path) | reviewed | The bank limit is monitored only this close to the path (leg line or turn arc) |
| `FMS_PEERS` | `2u` |  | azos_u32 | count | (type) | definition: HAL_LANES - 1, the other lanes of a triplex | reviewed | Largest number of other lanes whose route status is compared |
| `FMS_EQ_MIN_PEERS` | `2u` |  | azos_u32 | count | (type) | design: HLR-FCS-212 (two other operating lanes) | reviewed | Other lanes that must agree among themselves before a lane takes their mission state |
| `FMS_EQ_MS` | `250u` |  | azos_u32 | ms | (type) | analysis | imported | Time a lane alone may differ from the agreeing other lanes before it takes their active leg and phase |
| `FMS_DISAGREE_MS` | `1000u` |  | azos_u32 | ms | (type) | analysis | imported | Time another lane may disagree on the active route, leg or phase (after equalisation) before the disagreement is reported |
| `FMS_BUDGET_US` | `300u` |  | azos_u32 | us | (type) | analysis: Execution budget of the FMS process, us | imported | Execution budget of the FMS process |
| `FMS_U32_BYTES` | `4u` |  | azos_u32 | bytes | (type) | definition: bytes of a 32-bit field | reviewed | Bytes in a serialised 32-bit field of the route CRC |
| `NAV_K_GND` | `0.5f` |  | azos_f32 | 1/s | any | assumed | assumed | Gain of the filter on the ground elevation learned from the radar altimeter |
| `FMS_ELEV_NEAR` | `500.0f` |  | azos_f32 | m | any | design: control-law-design.md 5.9 (within 500 m of the aerodrome) | reviewed | Distance from the departure (route origin) or the landing point within which the ground under the aircraft is taken to be that aerodrome |
| `FMS_ELEV_TOL` | `30.0f` |  | azos_f32 | m | any | design: HLR-FCS-134 | reviewed | Largest difference between the radar-learned ground elevation and the aerodrome elevation |
| `FMS_ELEV_MS` | `2000u` |  | azos_u32 | ms | (type) | design: HLR-FCS-134 | reviewed | Time the difference must persist to trip the monitor |
| `FMS_PATH_DEV_MAX` | `60.0f` |  | azos_f32 | m | any | design: HLR-FCS-132 | reviewed | Altitude off the vertical path in descent or approach that reports a guidance limit |
| `FMS_SEQ_OVERSHOOT` | `200.0f` |  | azos_f32 | m | any | design: control-law-design.md 5.9 (a stop point overflown by more than 200 m) | reviewed | Overshoot past a hover or landing point that reports a sequencing error |
| `FMS_V_CLIMB` | `50.0f` |  | azos_f32 | m/s | 20.0 .. 75.0 | analysis: mission-planning.md section 4 | reviewed | Climb speed: the speed target is not above it while the mission climbs to its altitude target |
| `FMS_V_DESC` | `50.0f` |  | azos_f32 | m/s | 20.0 .. 57.0 | analysis: mission-planning.md section 6 | reviewed | Descent speed: the speed target is not above it in DESCENT and APPROACH |
| `FMS_CLIMB_BAND` | `50.0f` |  | azos_f32 | m | 5.0 .. 500.0 | design: mission-planning.md section 6 | reviewed | The mission is climbing when its altitude target is more than this above the aircraft |
| `FMS_CLIMB_BAND_OFF` | `15.0f` |  | azos_f32 | m | 1.0 .. 100.0 | design: mission-planning.md section 6 | reviewed | The climb has ended when the altitude target is less than this above the aircraft |
| `FMS_ACCEL_CRZ` | `0.25f` |  | azos_f32 | m/s2 | 0.02 .. 2.0 | analysis: mission-planning.md section 4 | reviewed | Rate at which the speed target above the climb speed is granted, and taken back |
| `FMS_ACCEL_UP_LO` | `5.0f` |  | azos_f32 | m | 0.5 .. 50.0 | design: mission-planning.md section 6 | reviewed | The speed target above the climb speed rises while the altitude target is less than this above the aircraft |
| `FMS_ACCEL_UP_HI` | `15.0f` |  | azos_f32 | m | 1.0 .. 100.0 | design: mission-planning.md section 6 | reviewed | The speed target above the climb speed falls while the altitude target is more than this above the aircraft |
| `FMS_MSA_TOL` | `30.0f` |  | azos_f32 | m | 5.0 .. 150.0 | design: mission-planning.md section 6 | reviewed | Height below the minimum safe altitude at which the aircraft is reported below it |
| `FMS_MSA_MS` | `3000u` |  | azos_u32 | ms | 500 .. 20000 | design: mission-planning.md section 6 | reviewed | Time below the minimum safe altitude before it is reported |
| `FMS_MSA_CLIMB_GRAD` | `0.033f` |  | azos_f32 | m/m | 0.01 .. 0.1 | standard: ICAO Doc 8168 (PANS-OPS) Volume II, departure procedures, procedure design gradient 3.3 % | reviewed | Gradient of the climb-out line, from the place and altitude at which the mission started, below which the en-route minimum does not apply yet |
| `FMS_EPS_D` | `0.1f` |  | azos_f32 | m | any | assumed | assumed | Smallest distance used for a unit vector |
| `FMS_FUEL_RESERVE_S` | `1800.0f` |  | azos_f32 | s | 600.0 .. 3600.0 | standard: 14 CFR 91.167(a)(3) (IFR fuel requirements, helicopters: 30 minutes); ICAO Annex 6 Part III, Section II, 2.3.6.3 | reviewed | Final reserve: the fuel for this time at the present burn must be on board at the destination |
| `FMS_FUEL_MS` | `30000u` |  | azos_u32 | ms | 1000 .. 300000 | design: mission-planning.md section 8 | reviewed | Time the predicted fuel at the destination is below the final reserve before it is reported |
| `FMS_FUEL_HYST` | `5.0f` |  | azos_f32 | kg | 0.0 .. 50.0 | design: mission-planning.md section 8 | reviewed | The fuel caution clears when the prediction is this much above the final reserve |
| `FMS_S_PER_H` | `3600.0f` |  | azos_f32 | s/h | 3600.0 .. 3600.0 | definition | reviewed | Seconds in an hour (fuel burn is in kg/h) |

### params/fcs_geo.ini

Header `apps/fcs/include/fcs_geo_params.h`; domain airborne, DAL A; 10 parameters. Constants of the geodesy of the flight software (fcs_geo.c): WGS-84 positions as position codes, local frames and their limits.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `GEO_CODE_RAD` | `1.46291808e-9f` | 1.462918e-09 | azos_f32 | rad | 1.4629e-9 .. 1.4630e-9 | icd: docs/icd/avionics-buses.md section 2 (GNSS position code) | reviewed | Angle of one position code (pi / 2^31) |
| `GEO_WGS84_B` | `6356752.3f` | 6356752 | azos_f32 | m | 6356752.0 .. 6356753.0 | standard: NIMA TR8350.2 (WGS 84), a = 6378137 m, 1/f = 298.257223563 | reviewed | WGS-84 semi-minor axis b = a sqrt(1 - e^2) |
| `GEO_WGS84_E2` | `0.00669437999f` | 0.00669438 | azos_f32 | - | 0.00669 .. 0.0067 | standard: NIMA TR8350.2 (WGS 84), e^2 = f (2 - f) | reviewed | WGS-84 first eccentricity squared |
| `GEO_LAT_MAX` | `1061826702` |  | azos_s32 | codes | 0 .. 1073741824 | design: long-range-navigation.md section 2 | reviewed | Largest latitude of a position used, north or south (89 deg) |
| `GEO_COS_MIN` | `0.0174524f` |  | azos_f32 | - | 0.017 .. 0.018 | definition: cos(89 deg) | reviewed | Smallest cosine of the latitude in the metres of a longitude code (fcs_geo_scale) |
| `GEO_LAT_POLE` | `1073741824` |  | azos_s32 | codes | 1073741824 .. 1073741824 | definition: a quarter turn of position codes | reviewed | Latitude code of the north pole (90 deg, 2^30 codes) |
| `GEO_CODE_LIMIT` | `2147483520.0f` |  | azos_f32 | codes | 2147483000.0 .. 2147483647.0 | definition: IEEE 754 binary32, 2^31 - 128 | reviewed | Largest code difference converted from single precision to a 32-bit integer |
| `GEO_INV_ITER` | `4u` |  | azos_u32 | count | 1 .. 16 | analysis: tests/unit/test_geo.c (round trip to 5000 km) | reviewed | Newton steps of the latitude of a frame point (fcs_frame_geo) |
| `GEO_TINY` | `1.0e-30f` | 1e-30 | azos_f32 | - | 1.0e-36 .. 1.0e-20 | definition | reviewed | Sine of an angular distance below which two positions are taken as the same point |
| `GEO_FRAME_MAX` | `4.0e6f` | 4000000.0 | azos_f32 | m | 1.0e3 .. 8.0e6 | analysis: long-range-navigation.md section 4 (error budget) | reviewed | Largest distance of a point from the centre of a frame |

### params/fcs_guid.ini

Header `apps/fcs/include/fcs_guid_params.h`; domain airborne, DAL A; 123 parameters. Guidance parameters (fcs_guidance.c): command models, outer-loop gains, mode thresholds and the collective protections.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `GUI_VEL_TAU` | `1.0f` |  | azos_f32 | s | 0.1 .. 10 | design: control-law-design.md 5.2 | reviewed | Time constant of the velocity command model |
| `GUI_VEL_ACC_LIM` | `2.0f` |  | azos_f32 | m/s^2 | 0 .. 10 | design: control-law-design.md 5.2 | reviewed | Largest acceleration of the velocity command model |
| `GUI_KV` | `0.5f` |  | azos_f32 | 1/s | 0 .. 10 | design: control-law-design.md 5.2 | reviewed | Velocity loop gain |
| `GUI_KIV` | `0.08f` |  | azos_f32 | 1/s^2 | 0 .. 10 | design: control-law-design.md 5.2 | reviewed | Velocity loop integral gain |
| `GUI_VINT_MAX` | `2.5f` |  | azos_f32 | m/s^2 | 0 .. 10 | design: control-law-design.md 3.7 | reviewed | Velocity integrator limit (anti-windup) |
| `GUI_ACAH_PITCH_DEG` | `15.0f` |  | azos_f32 | deg | 0 .. 45 | design: control-law-design.md 5.3 | reviewed | Pitch command at full aft cyclic without valid velocity (attitude command, attitude hold) |
| `GUI_ACAH_BANK_DEG` | `20.0f` |  | azos_f32 | deg | 0 .. 45 | design: control-law-design.md 5.3 | reviewed | Bank command at full lateral cyclic without valid velocity |
| `GUI_TRC_VX_MAX` | `18.0f` |  | azos_f32 | m/s | 0 .. 50 | design: control-law-design.md 5.3 | reviewed | Forward speed target at full longitudinal cyclic (translational-rate command) |
| `GUI_TRC_VY_MAX` | `8.0f` |  | azos_f32 | m/s | 0 .. 50 | design: control-law-design.md 5.3 | reviewed | Sideways speed target at full lateral cyclic |
| `GUI_TRC_TAIL_DEAD` | `3.0f` |  | azos_f32 | m/s | 0 .. 20 | design: control-law-design.md 5.3 | assumed | Tail-wind component (ground speed along the heading less the voted airspeed) below which the translational-rate speed range is not extended |
| `GUI_TRC_TAIL_GAIN` | `2.0f` |  | azos_f32 | - | 1 .. 10 | design: control-law-design.md 5.3 | assumed | Extension of the forward speed range per m/s of tail-wind component above GUI_TRC_TAIL_DEAD, up to the whole component |
| `GUI_TRC_TAIL_MAX` | `30.0f` |  | azos_f32 | m/s | 0 .. 60 | design: control-law-design.md 5.3 | assumed | Largest extension of the forward speed range |
| `GUI_TRC_TAIL_TAU` | `2.0f` |  | azos_f32 | s | 0.1 .. 30 | design: control-law-design.md 5.3 | assumed | Time constant of the filter of the tail-wind component |
| `GUI_K_NAV` | `0.3f` |  | azos_f32 | 1/s | 0 .. 10 | design: control-law-design.md 5.3 | reviewed | Low-speed NAV: speed toward the waypoint per metre of distance (at most the selected speed) |
| `GUI_NAV_DIST_MIN` | `0.1f` |  | azos_f32 | m | 0 .. 3 | definition | reviewed | Distance to the waypoint below which no direction toward it is computed |
| `GUI_WP_CAPTURE` | `3.0f` |  | azos_f32 | m | 0 .. 100 | design: control-law-design.md 5.3 | reviewed | Distance at which low-speed NAV changes to HOVER with the position held at the waypoint |
| `GUI_KPOS` | `0.35f` |  | azos_f32 | 1/s | 0 .. 10 | design: control-law-design.md 5.3 | reviewed | Position hold gain (velocity target per metre of position error) |
| `GUI_POS_VMAX` | `5.0f` |  | azos_f32 | m/s | 0 .. 20 | design: control-law-design.md 5.3 | reviewed | Largest velocity target of position hold |
| `GUI_PHOLD_GS` | `0.5f` |  | azos_f32 | m/s | 0 .. 5 | design: control-law-design.md 5.3 | reviewed | Ground speed below which position hold engages at the present position |
| `GUI_PHOLD_GS_HOVER` | `1.0f` |  | azos_f32 | m/s | 0 .. 5 | design: control-law-design.md 5.3 | reviewed | Ground speed below which position hold engages with HOVER |
| `GUI_AH_DECEL` | `1.5f` |  | azos_f32 | m/s^2 | 0 .. 5 | design: control-law-design.md 5.3 | reviewed | Deceleration of HOVER (automatic hover), and the rate at which it winds the speed reference down in forward flight |
| `GUI_SPD_MAX` | `75.0f` |  | azos_f32 | m/s | 0 .. 100 | design: control-law-design.md 5.4 | reviewed | Largest speed reference |
| `GUI_SPD_ACC_STICK` | `2.5f` |  | azos_f32 | m/s^2 | 0 .. 10 | design: control-law-design.md 5.4 | reviewed | Speed reference change per unit longitudinal stick (speed beep) |
| `GUI_SPD_ACC_AP` | `1.5f` |  | azos_f32 | m/s^2 | 0 .. 10 | design: control-law-design.md 5.4 | reviewed | Speed reference change rate of SPD, NAV and the FMS |
| `GUI_NAV_DECEL` | `0.8f` |  | azos_f32 | m/s^2 | 0.1 .. 5 | design: control-law-design.md 5.4 | reviewed | Forward-flight NAV: deceleration that brings the speed down to stop at GUI_NAV_STOP_DIST before the waypoint |
| `GUI_NAV_2DECEL` | `(2.0f * GUI_NAV_DECEL)` | 1.6 | azos_f32 | m/s^2 | 0.2 .. 10 | definition | reviewed | Twice GUI_NAV_DECEL: the NAV speed target is sqrt(GUI_NAV_2DECEL x (distance - GUI_NAV_STOP_DIST)) |
| `GUI_NAV_STOP_DIST` | `40.0f` |  | azos_f32 | m | 0 .. 1000 | design: control-law-design.md 5.4 | reviewed | Distance before the waypoint at which the forward-flight NAV speed target reaches zero |
| `GUI_NAV_DIST_MAX` | `1.0e6f` | 1000000.0 | azos_f32 | m | 1000 .. 1.0e7 | definition | reviewed | Largest distance used for the forward-flight NAV speed target |
| `GUI_VY_INT_DECAY` | `0.99f` |  | azos_f32 | - | 0 .. 1 | design: control-law-design.md 5.4 | reviewed | Decay per frame of the lateral velocity integrator in forward flight (1 % per frame) |
| `GUI_HDG_CAPTURE_BANK` | `(5.0f * FCS_D2R)` | 0.08726646 | azos_f32 | rad | 0 .. 0.5 | design: control-law-design.md 5.4 | reviewed | Bank below which forward-flight heading hold engages at the present heading |
| `GUI_K_PSI_PHI` | `2.0f` |  | azos_f32 | rad/rad | 0 .. 10 | design: control-law-design.md 5.5 | reviewed | Forward-flight heading hold: bank command per radian of heading error |
| `GUI_PHI_HDG_LIM` | `(20.0f * FCS_D2R)` | 0.3490658 | azos_f32 | rad | 0 .. 1 | design: control-law-design.md 5.8 | reviewed | Largest bank command of heading hold |
| `GUI_K_PSI_I` | `0.08f` |  | azos_f32 | 1/s | 0 .. 1 | design: control-law-design.md 5.4 | reviewed | Integral gain of forward-flight heading hold (heading error to bank trim) |
| `GUI_PSI_I_BAND` | `(5.0f * 0.0174532925f)` | 0.08726646 | azos_f32 | rad | 0 .. 0.5 | design: control-law-design.md 5.4 | reviewed | Heading error within which the bank trim integrates |
| `GUI_PHI_TRIM_MAX` | `(5.0f * 0.0174532925f)` | 0.08726646 | azos_f32 | rad | 0 .. 0.5 | design: control-law-design.md 5.4 | reviewed | Largest bank trim of forward-flight heading hold |
| `GUI_V_COORD_MIN` | `10.0f` |  | azos_f32 | m/s | 1 .. 50 | design: control-law-design.md 5.5 | reviewed | Smallest speed used to turn a lateral acceleration into a turn rate |
| `GUI_K_AY` | `1.0f` |  | azos_f32 | 1/s | 0 .. 100 | design: control-law-design.md 5.5 | reviewed | Bandwidth of the filter on the lateral specific force used for turn coordination |
| `GUI_BETA_V_MIN` | `10.0f` |  | azos_f32 | m/s | 0 .. 50 | design: control-law-design.md 5.5 | reviewed | Ground speed above which the nose is turned toward the ground track |
| `GUI_K_BETA` | `0.2f` |  | azos_f32 | 1/s | 0 .. 10 | design: control-law-design.md 5.5 | reviewed | Track-minus-heading (sideslip over the ground) to yaw rate |
| `GUI_R_BETA` | `(3.0f * 0.0174532925f)` | 0.05235988 | azos_f32 | rad/s | 0 .. 1 | design: control-law-design.md 5.5 | reviewed | Largest yaw rate added to turn the nose toward the ground track |
| `GUI_R_PEDAL_FWD` | `(10.0f * FCS_D2R)` | 0.1745329 | azos_f32 | rad/s | 0 .. 2 | design: control-law-design.md 5.5 | reviewed | Yaw rate added at full pedal in forward flight |
| `GUI_R_PEDAL` | `(30.0f * FCS_D2R)` | 0.5235988 | azos_f32 | rad/s | 0 .. 2 | design: control-law-design.md 5.5 | reviewed | Yaw rate at full pedal at low speed and in DEGRADED law |
| `GUI_HDG_CAPTURE_RATE` | `(3.0f * FCS_D2R)` | 0.05235988 | azos_f32 | rad/s | 0 .. 1 | design: control-law-design.md 5.5 | reviewed | Yaw rate below which low-speed heading hold engages at the present heading |
| `GUI_K_PSI_R` | `1.5f` |  | azos_f32 | 1/s | 0 .. 10 | design: control-law-design.md 5.5 | reviewed | Low-speed heading hold: yaw rate per radian of heading error |
| `GUI_R_HDG_LIM` | `(20.0f * FCS_D2R)` | 0.3490658 | azos_f32 | rad/s | 0 .. 2 | design: control-law-design.md 5.8 | reviewed | Largest yaw-rate command of low-speed heading hold |
| `GUI_NAV_HDG_DIST` | `10.0f` |  | azos_f32 | m | 0 .. 1000 | design: control-law-design.md 5.5 | reviewed | Distance to the waypoint beyond which low-speed NAV sets the held heading to the bearing |
| `GUI_AUTO_TO_RATE` | `1.5f` |  | azos_f32 | m/s | 0 .. 7.5 | design: control-law-design.md 5.6 | reviewed | Climb rate of AUTO T/O |
| `GUI_AUTO_TO_HEIGHT` | `10.0f` |  | azos_f32 | m | 0 .. 100 | design: control-law-design.md 5.6 | reviewed | Height above ground at which AUTO T/O changes to altitude hold |
| `GUI_AUTOLAND_HEIGHT` | `5.0f` |  | azos_f32 | m | 0 .. 100 | design: control-law-design.md 5.6 | reviewed | Height above ground below which AUTO LAND descends at GUI_AUTOLAND_SINK_LOW |
| `GUI_AUTOLAND_SINK` | `1.0f` |  | azos_f32 | m/s | 0 .. 5 | design: control-law-design.md 5.6 | reviewed | Descent rate of AUTO LAND above GUI_AUTOLAND_HEIGHT |
| `GUI_AUTOLAND_SINK_LOW` | `0.5f` |  | azos_f32 | m/s | 0 .. 5 | design: control-law-design.md 5.6 | reviewed | Descent rate of AUTO LAND below GUI_AUTOLAND_HEIGHT or without a valid height above ground |
| `GUI_K_ALT` | `0.6f` |  | azos_f32 | 1/s | 0 .. 10 | design: control-law-design.md 5.6 | reviewed | Altitude hold gain (vertical-speed command per metre of altitude error) |
| `GUI_ALT_RATE_LIM` | `3.0f` |  | azos_f32 | m/s | 0 .. 7.5 | design: control-law-design.md 5.6 | reviewed | Largest vertical-speed command of ALT (capture of the selected altitude) |
| `GUI_ALT_HOLD_RATE_LIM` | `2.0f` |  | azos_f32 | m/s | 0 .. 7.5 | design: control-law-design.md 5.6 | reviewed | Largest vertical-speed command of altitude hold with the lever in the detent |
| `GUI_ALT_CAPTURE_HDOT` | `0.5f` |  | azos_f32 | m/s | 0 .. 5 | design: control-law-design.md 5.6 | reviewed | Vertical speed below which altitude hold engages with the lever in the detent |
| `GUI_DESC_MIN` | `0.5f` |  | azos_f32 | m/s | 0 .. 5 | design: control-law-design.md 5.6 | reviewed | Descent-rate limit at the ground |
| `GUI_DESC_PER_AGL` | `0.2f` |  | azos_f32 | 1/s | 0 .. 1 | design: control-law-design.md 5.6 | reviewed | Increase of the descent-rate limit per metre of height above ground (up to the lever full-down rate) |
| `GUI_AR_LEVER_GAIN` | `1.2f` |  | azos_f32 | - | 0 .. 5 | design: control-law-design.md 5.7 | reviewed | Collective bias per unit lever above the detent in autorotation |
| `GUI_AR_CUSHION_AGL` | `5.0f` |  | azos_f32 | m | 0 .. 50 | design: control-law-design.md 5.7 | reviewed | Height above ground below which the cushion is added outside NORMAL law |
| `GUI_AR_CUSHION` | `0.35f` |  | azos_f32 | - | 0 .. 1 | design: control-law-design.md 5.7 | reviewed | Collective bias of the cushion outside NORMAL law |
| `GUI_AR_V_GLIDE` | `30.0f` |  | azos_f32 | m/s | 15 .. 60 | analysis: control-law-design.md 5.7 (steady autorotation of the model) | assumed | Airspeed of the automatic autorotative glide |
| `GUI_AR_ACCEL_AGL` | `120.0f` |  | azos_f32 | m | 0 .. 1000 | design: control-law-design.md 5.7 | assumed | Height above ground above which an aircraft slower than the glide speed accelerates to it |
| `GUI_AR_FLARE_T` | `3.74f` |  | azos_f32 | s | 0.5 .. 10 | design: control-law-design.md 5.7 | assumed | Time to the ground at the present rate of descent at which the flare begins |
| `GUI_AR_FLARE_AGL` | `32.4f` |  | azos_f32 | m | 0 .. 200 | design: control-law-design.md 5.7 | assumed | Greatest height above ground at which the flare begins |
| `GUI_AR_FLARE_VX` | `8.5f` |  | azos_f32 | m/s | 0 .. 50 | design: control-law-design.md 5.7 | reviewed | Ground speed along the heading above which the flare is flown, and below which it ends |
| `GUI_AR_FLARE_THETA` | `(23.0f * FCS_D2R)` | 0.4014257 | azos_f32 | rad | 0 .. 0.5 | design: control-law-design.md 5.7 | assumed | Nose-up pitch command of the flare |
| `GUI_AR_CUSH_AGL` | `36.4f` |  | azos_f32 | m | 1 .. 100 | design: control-law-design.md (automatic autorotative landing) | assumed | Height above ground below which the cushion of the automatic autorotative landing may begin |
| `GUI_AR_COLL_RATE` | `0.55f` |  | azos_f32 | 1/s | 0.01 .. 5 | design: control-law-design.md (automatic autorotative landing) | assumed | Fastest rise of the collective in the automatic autorotative landing |
| `GUI_AR_SINK_MIN` | `1.0f` |  | azos_f32 | m/s | 0.1 .. 5 | design: control-law-design.md (automatic autorotative landing) | assumed | Least rate of descent used for the time left to the level-off height in the flare |
| `GUI_AR_TGO_MIN` | `0.5f` |  | azos_f32 | s | 0.1 .. 5 | design: control-law-design.md (automatic autorotative landing) | assumed | Least time left to the level-off height used for the deceleration of the flare |
| `GUI_AR_THETA_RATE` | `(9.4f * FCS_D2R)` | 0.1640609 | azos_f32 | rad/s | 0.01 .. 2 | design: control-law-design.md 5.7 | assumed | Rate at which the pitch command of the flare and of the landing attitude is reached |
| `GUI_AR_LEVEL_AGL` | `5.74f` |  | azos_f32 | m | 0 .. 50 | design: control-law-design.md 5.7 | assumed | Height above ground below which the flare ends and the landing attitude is held |
| `GUI_AR_LAND_THETA` | `(5.0f * FCS_D2R)` | 0.08726646 | azos_f32 | rad | 0 .. 0.3 | design: control-law-design.md 5.7 | assumed | Nose-up pitch held for the touchdown, and the largest pitch command below GUI_AR_LEVEL_AGL |
| `GUI_AR_TD_SINK` | `0.85f` |  | azos_f32 | m/s | 0 .. 5 | design: control-law-design.md 5.7 | assumed | Rate of descent of the cushion profile at the ground |
| `GUI_AR_DECEL` | `3.46f` |  | azos_f32 | m/s^2 | 0.1 .. 20 | design: control-law-design.md 5.7 | assumed | Deceleration of the cushion profile: rate of descent allowed at a height h is sqrt(GUI_AR_TD_SINK^2 + 2 GUI_AR_DECEL h) |
| `GUI_AR_CUSH_MARGIN` | `0.0f` |  | azos_f32 | m/s | 0 .. 10 | design: control-law-design.md 5.7 | assumed | The cushion begins when the rate of descent is within this of the cushion profile |
| `GUI_AR_KP` | `0.211f` |  | azos_f32 | s/m | 0 .. 1 | design: control-law-design.md 5.7 | assumed | Cushion: collective per m/s of rate of descent above the profile |
| `GUI_AR_KI` | `0.0525f` |  | azos_f32 | 1/m | 0 .. 5 | design: control-law-design.md 5.7 | assumed | Cushion: collective per second per m/s of rate of descent above the profile |
| `GUI_AR_INT_MAX` | `0.6f` |  | azos_f32 | - | 0 .. 1 | design: control-law-design.md 5.7 | assumed | Limit of the cushion integral |
| `GUI_AR_DECEL_HOV` | `1.5f` |  | azos_f32 | m/s^2 | 0.1 .. 20 | analysis: control-law-design.md 5.7 (scan with the simulator) | assumed | Deceleration of the cushion profile of a landing without a flare (entered in the low-speed law) |
| `GUI_AR_ENTRY_RATE` | `3.0f` |  | azos_f32 | 1/s | 0.1 .. 20 | design: control-law-design.md 5.7 | reviewed | Rate at which the collective comes down in the entry to autorotation |
| `GUI_AR_ENTRY_NR_OVER` | `2.0f` |  | azos_f32 | % | 0.5 .. 6 | analysis: tests/scenarios/test_safety_scn.c s_tr_climb_out, s_tr_cruise, s_tr_mission | reviewed | Predicted rotor speed above the reference that ends the entry before the rotor has drooped |
| `GUI_AR_NR_LEAD` | `0.8f` |  | azos_f32 | s | 0 .. 3 | design: control-law-design.md 5.7 | reviewed | Time ahead at the present rotor speed rate for the rotor speed the autorotation collective governs (the predicted rotor speed) |
| `GUI_AR_KP_NR` | `0.035f` |  | azos_f32 | 1/% | 0 .. 1 | design: control-law-design.md 5.7 | reviewed | Collective per percent of predicted rotor speed error in autorotation |
| `GUI_AR_KI_NR` | `0.00539f` |  | azos_f32 | 1/(% s) | 0 .. 1 | design: control-law-design.md 5.7 | reviewed | Collective per second per percent of predicted rotor speed error in autorotation |
| `GUI_AR_SPD_RATE` | `2.5f` |  | azos_f32 | m/s^2 | 0.1 .. 5 | design: control-law-design.md 5.7 | reviewed | Rate at which the speed reference comes down to the glide speed after the entry (it goes up at GUI_SPD_ACC_AP) |
| `GUI_AR_WIND_MIN` | `3.0f` |  | azos_f32 | m/s | 0 .. 20 | design: control-law-design.md 5.7 | reviewed | Estimated wind above which the autorotative glide turns into the wind |
| `GUI_AR_TURN_RATE` | `(6.0f * FCS_D2R)` | 0.1047198 | azos_f32 | rad/s | 0 .. 0.5 | design: control-law-design.md 5.7 | reviewed | Rate of the heading reference in the turn into the wind of the autorotative glide |
| `GUI_AR_TURN_AGL` | `60.0f` |  | azos_f32 | m | 0 .. 500 | standard: FAA-H-8083-21B chapter 11 (autorotation with turns) | reviewed | Height above ground below which the autorotative glide turns no further |
| `GUI_AR_ENTRY_NZ` | `1.0f` |  | azos_f32 | g | 0.3 .. 2 | design: control-law-design.md 5.7 | reviewed | Load factor held in the entry to autorotation at 100 % rotor speed, scaled with the square of the rotor speed |
| `GUI_AR_ENTRY_KNZ` | `(20.0f * FCS_D2R)` | 0.3490658 | azos_f32 | rad/(s g) | 0 .. 5 | design: control-law-design.md 5.7 | reviewed | Pitch command rate per g of load factor below GUI_AR_ENTRY_NZ in the entry |
| `GUI_AR_ENTRY_THETA` | `(20.0f * FCS_D2R)` | 0.3490658 | azos_f32 | rad | 0 .. 0.5 | design: control-law-design.md 5.7 | reviewed | Largest pitch command, nose up or down, of the entry to autorotation |
| `GUI_AR_ENTRY_LEAD` | `(4.0f * FCS_D2R)` | 0.06981317 | azos_f32 | rad | 0 .. 0.5 | design: control-law-design.md 5.7 | reviewed | Largest difference between the pitch command of the entry and the pitch attitude |
| `GUI_AR_ENTRY_KV` | `(1.0f * FCS_D2R)` | 0.01745329 | azos_f32 | rad/(m/s) | 0 .. 0.1 | design: control-law-design.md 5.7 | reviewed | Nose-up step of the pitch command at the start of the entry per m/s of airspeed above the glide speed |
| `GUI_AR_ENTRY_FLARE` | `(15.0f * FCS_D2R)` | 0.2617994 | azos_f32 | rad | 0 .. 0.4 | design: control-law-design.md 5.7 | reviewed | Largest nose-up step of the pitch command at the start of the entry |
| `GUI_AR_NR_FLARE` | `102.0f` |  | azos_f32 | % | 100 .. 106 | datasheet: UK CAA TCDS UK.TC.R.00064 III.9; analysis: tools/autorot_sweep.py | reviewed | Rotor speed the autorotation collective holds after the flare begins, at the glide speed |
| `GUI_AR_NR_FLARE_DV` | `15.0f` |  | azos_f32 | m/s | 1 .. 50 | analysis: closed-loop entry sweep (tools/autorot_sweep.py) | reviewed | Ground speed above the glide speed over which the flare rotor speed falls back to CLAW_NR_REF |
| `GUI_AR_NR_REF_RATE` | `4.0f` |  | azos_f32 | %/s | 0.1 .. 100 | design: control-law-design.md 5.7 | reviewed | Rate of change of the rotor speed the autorotation collective holds |
| `GUI_AR_HOLD_AGL` | `11.8f` |  | azos_f32 | m | 0 .. 50 | analysis: control-law-design.md 5.7 (scan with the simulator) | assumed | Height above ground below which, in the low-speed law, the cushion begins at once (the collective is held, not lowered for rotor speed) |
| `GUI_AR_E_NEG` | `1.5f` |  | azos_f32 | m/s | 0 .. 20 | design: control-law-design.md 5.7 | assumed | Largest rate of descent below the cushion profile that lowers the cushion collective |
| `GUI_AR_FLOOR` | `4.96f` |  | azos_f32 | m | 0 .. 50 | analysis: control-law-design.md 5.7 (scan with the simulator) | assumed | Height above ground at which the cushion profile ends during the flare |
| `GUI_AR_FLOOR_RATE` | `2.0f` |  | azos_f32 | m/s | 0.1 .. 20 | design: control-law-design.md 5.7 | assumed | Rate at which the end of the cushion profile comes down to the ground after the flare |
| `GUI_AR_V_FLOOR` | `1.78f` |  | azos_f32 | m/s | 0 .. 5 | design: control-law-design.md 5.7 | assumed | Rate of descent of the cushion profile at GUI_AR_FLOOR during the flare |
| `GUI_AR_V_FINAL` | `1.92f` |  | azos_f32 | m/s | 0.1 .. 5 | design: control-law-design.md 5.7 | assumed | Largest rate of descent of the cushion profile after a flare |
| `GUI_AR_THETA_RATE_DN` | `(10.8f * FCS_D2R)` | 0.1884956 | azos_f32 | rad/s | 0.01 .. 2 | design: control-law-design.md 5.7 | assumed | Rate at which the tilt of the autorotative landing comes back down toward level |
| `GUI_AR_TAIL_RATE` | `(109.8f * FCS_D2R)` | 1.916372 | azos_f32 | rad/s | 0.01 .. 5 | design: control-law-design.md 5.7 | assumed | Pitch rate down the tail clearance counts on to bring the attitude back before the ground |
| `GUI_AR_TAIL_ARM` | `7.0f` |  | azos_f32 | m | 1 .. 20 | assumed: data of the aircraft model, params/sim_heli.ini HELI_STINGER_X | assumed | Distance of the tail stinger behind the reference point (tail clearance of the pitch command) |
| `GUI_AR_TAIL_MARGIN` | `0.6f` |  | azos_f32 | m | 0 .. 5 | design: control-law-design.md 5.7 | assumed | Height above ground kept under the tail stinger by the pitch limit |
| `GUI_AR_TAIL_LEAD` | `0.386f` |  | azos_f32 | s | 0 .. 5 | design: control-law-design.md 5.7 | assumed | Time ahead at the present rate of descent for which the tail clearance is computed |
| `GUI_AR_TAIL_SIN_MAX` | `0.4f` |  | azos_f32 | rad | 0 .. 1 | design: control-law-design.md 5.7 | assumed | Largest pitch command the tail clearance allows (no limit above it) |
| `GUI_RATE_PITCH_DEG` | `20.0f` |  | azos_f32 | deg/s | 0 .. 100 | design: control-law-design.md 3.3 | reviewed | Pitch rate command at full aft cyclic in DEGRADED law (nose up) |
| `GUI_RATE_ROLL_DEG` | `40.0f` |  | azos_f32 | deg/s | 0 .. 100 | design: control-law-design.md 3.3 | reviewed | Roll rate command at full lateral cyclic in DEGRADED law |
| `GUI_TQ_MARGIN_LIM` | `15.0f` |  | azos_f32 | % | 0 .. 100 | design: control-law-design.md 5.8 | reviewed | Engine torque margin below which the collective limit follows the present collective |
| `GUI_K_TQ_COLL` | `0.0005f` |  | azos_f32 | 1/% | 0 .. 0.01 | design: control-law-design.md 5.8 | reviewed | Collective the limit allows above the present collective per % of torque margin, per frame |
| `GUI_TQ_LANE_TOP_MARGIN` | `2.9f` |  | azos_f32 | % | 0 .. 10 | design: docs/design/engine-control-units.md section 10.4 (measured) | reviewed | Torque margin the lanes' own engine control left at the torque limit: the working point the collective limit (GUI_K_TQ_COLL, GUI_TQ_MARGIN_LIM) was tuned at |
| `GUI_TQ_UNIT_TOP_MARGIN` | `0.5f` |  | azos_f32 | % | 0 .. 10 | design: docs/design/engine-control-units.md section 10.4 (measured) | reviewed | Torque margin the engine control units leave at the torque limit |
| `GUI_NR_DROOP` | `98.0f` |  | azos_f32 | % | 80 .. 100 | design: control-law-design.md 5.8 | reviewed | Rotor speed below which, airborne and outside autorotation, the collective limit lowers |
| `GUI_K_NR_COLL` | `0.0002f` |  | azos_f32 | 1/% | 0 .. 0.01 | design: control-law-design.md 5.8 | reviewed | Collective the limit takes off per % of rotor speed below GUI_NR_DROOP, per frame |
| `GUI_COLL_MAX_MIN` | `0.05f` |  | azos_f32 | - | 0 .. 1 | design: control-law-design.md 5.8 | reviewed | Lowest collective limit |
| `GUI_AR_TRK_GS_MIN` | `3.0f` |  | azos_f32 | m/s | 0 .. 30 | design: control-law-design.md 5.7 | assumed | Ground speed above which the flare tilts the rotor against the ground velocity instead of along the heading |
| `GUI_AR_SLIDE_GS` | `2.0f` |  | azos_f32 | m/s | 0 .. 20 | design: control-law-design.md 5.7 | assumed | Ground speed above which, on the skids after an automatic autorotative landing, the attitude loops stay closed |
| `GUI_AR_SLIDE_COLL_RATE` | `0.25f` |  | azos_f32 | 1/s | 0.01 .. 10 | design: control-law-design.md 5.7 | reviewed | Rate at which the collective comes down in the slide after an autorotative landing |
| `GUI_AR_SLIDE_FRAMES` | `FCS_FRAMES(8000u)` | 1280 | azos_u16 | frames | (type) | design: control-law-design.md 5.7 | assumed | Longest time the attitude loops stay closed on the ground after the landing (8 s) |

### params/fcs_health.ini

Header `apps/fcs/include/fcs_health_params.h`; domain airborne, DAL B; 23 parameters. Parameters of partition P2: the FCS fault record (fcs_fault_log.h) and the continuous BIT monitors (fcs_health.c).

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `FLR_DETAIL_SCALE` | `256u` |  | azos_u32 | - | 256 .. 256 | definition: faults/fcs.ini FLT_FAULT_CLEARED | reviewed | Weight of the fault code in the detail of an FLT_FAULT_CLEARED record |
| `FLR_OCC_SCALE` | `(FLR_DETAIL_SCALE * 32768u)` | 8388608 | azos_u32 | - | 8388608 .. 8388608 | definition: faults/fcs.ini FLT_FAULT_CLEARED | reviewed | Weight of the occurrence count in the detail of an FLT_FAULT_CLEARED record |
| `FLR_OCC_MAX` | `255u` |  | azos_u32 | count | 255 .. 255 | definition: faults/fcs.ini FLT_FAULT_CLEARED | reviewed | Largest occurrence count written in an FLT_FAULT_CLEARED record (the count saturates there) |
| `HLT_HYD_LOW_BAR` | `100.0f` |  | azos_f32 | bar | 0 .. inf | design: control-law-design.md 7.2 | reviewed | Hydraulic pressure below which a driven system is low, and above which servo tracking is monitored |
| `HLT_HYD_DRIVEN_NR` | `60.0f` |  | azos_f32 | % | 0 .. 120 | design: control-law-design.md 7.2 | reviewed | Rotor speed above which the gearbox-driven pumps must give pressure (hydraulic-low monitor armed) |
| `HLT_BUS_LOW_V` | `22.0f` |  | azos_f32 | V | 0 .. inf | standard: MIL-STD-704F 28 V DC normal steady state 22 to 29 V | reviewed | Lane supply voltage below which the FCC power is low |
| `HLT_NR_LOW` | `97.0f` |  | azos_f32 | % | 0 .. HLT_NR_HIGH | datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009), section 15 EC135 T2+, page 119, III.9 | reviewed | Rotor speed below which, airborne with an engine delivering power, the rotor-low fault is set |
| `HLT_NR_LOW_OFF` | `85.0f` |  | azos_f32 | % | 0 .. HLT_NR_LOW | datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009), section 15 EC135 T2+, page 119, III.9 | reviewed | Rotor speed below which, airborne with no engine delivering power, the rotor-low fault is set |
| `HLT_NR_HIGH` | `106.0f` |  | azos_f32 | % | 100 .. 120 | datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009), section 15 EC135 T2+, page 119, III.9 | reviewed | Rotor speed above which the rotor-high fault is set |
| `HLT_ACT_TRACK_ERR` | `0.15f` |  | azos_f32 | - | 0 .. 2 | design: control-law-design.md 7.2 | reviewed | Servo tracking error (position against the voted command, fraction of the -1 .. 1 travel) that counts as a fault |
| `HLT_PERSIST_HYD` | `FCS_HALF_FRAMES(200u)` | 16 | azos_u32 | frames | 1 .. 65535 | design: control-law-design.md 7.2 | reviewed | Persistence of a hydraulic-low condition, 0.2 s in 80 Hz runs of the CBIT process |
| `HLT_PERSIST_POWER` | `FCS_HALF_FRAMES(200u)` | 16 | azos_u32 | frames | 1 .. 65535 | design: control-law-design.md 7.2 | reviewed | Persistence of a bus-low condition, 0.2 s in 80 Hz runs |
| `HLT_PERSIST_MON` | `FCS_HALF_FRAMES(1000u)` | 80 | azos_u32 | frames | 1 .. 65535 | design: docs/design/lane-monitor.md section 10 | reviewed | Persistence of "a lane monitor is not able to check", 1 s in 80 Hz runs |
| `HLT_PERSIST_BACKUP` | `FCS_HALF_FRAMES(1000u)` | 80 | azos_u32 | frames | 1 .. 65535 | design: docs/design/backup-fcs.md section 5 | reviewed | Persistence of "the backup control unit is not heard", 1 s in 80 Hz runs |
| `HLT_PERSIST_NR_LOW` | `FCS_HALF_FRAMES(500u)` | 40 | azos_u32 | frames | 1 .. 65535 | design: control-law-design.md 7.2 | reviewed | Persistence of a rotor-low condition, 0.5 s in 80 Hz runs |
| `HLT_PERSIST_NR_HIGH` | `FCS_HALF_FRAMES(200u)` | 16 | azos_u32 | frames | 1 .. 65535 | design: control-law-design.md 7.2 | reviewed | Persistence of a rotor-high condition, 0.2 s in 80 Hz runs |
| `HLT_PERSIST_ACT` | `FCS_HALF_FRAMES(500u)` | 40 | azos_u32 | frames | 1 .. 65535 | design: control-law-design.md 7.2 | reviewed | Persistence of a servo tracking error, 0.5 s in 80 Hz runs |
| `HLT_PERSIST_RELAY` | `FCS_HALF_FRAMES(100u)` | 8 | azos_u32 | frames | 1 .. 65535 | design: docs/design/robustness.md section 6 | reviewed | Persistence of a disagreement between this lane's engaged state and the engage discrete its MCE channels see, 0.1 s in 80 Hz runs |
| `HLT_PERSIST_RBRK` | `FCS_HALF_FRAMES(500u)` | 40 | azos_u32 | frames | 1 .. 65535 | assumed | assumed | Persistence of the rotor brake applied with an engine running or the rotor above HLT_RBRK_NR_MAX, 0.5 s in 80 Hz runs |
| `HLT_RBRK_NR_MAX` | `50.0f` |  | azos_f32 | % | 0 .. 100 | datasheet: AAIB-28975 (EC175 flight manual); Airbus Helicopters SIN 2868-S-00 (EC135) | imported | Highest rotor speed at which the rotor brake may be applied (above it: FLT_RBRK_NR_HIGH) |
| `CAS_OFF_DELAY` | `FCS_HALF_FRAMES(1000u)` | 80 | azos_u32 | frames | 1 .. 255 | design: docs/design/robustness.md section 6 | reviewed | Runs a crew alert stays listed after its condition has cleared, 1 s in 80 Hz runs |
| `HLT_GROUP_DETAIL` | `16u` |  | azos_u32 | - | 4 .. 64 | definition: faults/fcs.ini FLT_SENSOR, FLT_SENSOR_INVALID, FLT_INPUT | reviewed | Weight of the group in the detail of a sensor or input fault: group \* HLT_GROUP_DETAIL + lane |
| `HLT_SCRUB_WORDS` | `16u` |  | azos_u32 | words | 1 .. 4294967295 | design: control-law-design.md 2.2 | reviewed | Words of the background RAM test region (March C- in slack time) |

### params/fcs_lane.ini

Header `apps/fcs/include/fcs_lane_params.h`; domain airborne, DAL A; 40 parameters. The lane's AZOS configuration (fcs_lane.c): partition windows, health-monitor thresholds, schedule, ports and stacks.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `LNP_P0_TICKS` | `0x001Fu` | 31 | azos_u16 | - | 0 .. 1023 | design: control-law-design.md 2.2, LLR-FCS-LAN-006 | reviewed | Ticks of partition P0 FCS: 0 to 4 |
| `LNP_P1_TICKS` | `0x0060u` | 96 | azos_u16 | - | 0 .. 1023 | design: control-law-design.md 2.2, LLR-FCS-LAN-006 | reviewed | Ticks of partition P1 ENGINE: 5 and 6 |
| `LNP_P2_TICKS` | `0x0180u` | 384 | azos_u16 | - | 0 .. 1023 | design: control-law-design.md 2.2, LLR-FCS-LAN-006 | reviewed | Ticks of partition P2 HEALTH: 7 and 8 |
| `LNP_P3_TICKS` | `0x0200u` | 512 | azos_u16 | - | 0 .. 1023 | design: control-law-design.md 2.2, LLR-FCS-LAN-006 | reviewed | Ticks of partition P3 IO: 9 |
| `LNP_HM_SEQUENCE_RESET` | `2u` |  | azos_u8 | count | 1 .. 255 | design: control-law-design.md 2.3 | reviewed | Sequence errors (a critical process missed a run) before P0, P1 or the module reset the lane |
| `LNP_HM_APPLICATION_RESTART` | `3u` |  | azos_u8 | count | 1 .. 255 | design: control-law-design.md 2.3 | reviewed | Application errors of P2 or P3 before the partition is restarted |
| `LNP_MASK_EVEN` | `0x5555u` | 21845 | azos_u16 | - | (type) | definition | reviewed | Bit pattern of the even minor frames of a major frame (0, 2, ...), cut to AZOS_MINORS_PER_MAJOR |
| `LNP_MASK_ODD` | `0xAAAAu` | 43690 | azos_u16 | - | (type) | definition | reviewed | Bit pattern of the odd minor frames of a major frame (1, 3, ...), cut to AZOS_MINORS_PER_MAJOR |
| `LNP_TICK_INPUT` | `0u` |  | azos_u8 | tick | 0 .. 9 | design: control-law-design.md 2.2 | reviewed | Tick of the input process (P0) |
| `LNP_TICK_VOTE` | `1u` |  | azos_u8 | tick | 0 .. 9 | design: control-law-design.md 2.2 | reviewed | Tick of the vote process (P0) |
| `LNP_TICK_NAV` | `1u` |  | azos_u8 | tick | 0 .. 9 | design: control-law-design.md 2.2 | reviewed | Tick of the navigation process (P0), after the vote of the same tick |
| `LNP_TICK_MODES` | `2u` |  | azos_u8 | tick | 0 .. 9 | design: control-law-design.md 2.2 | reviewed | Tick of the modes process (P0) |
| `LNP_TICK_GUIDANCE` | `2u` |  | azos_u8 | tick | 0 .. 9 | design: control-law-design.md 2.2 | reviewed | Tick of the guidance process (P0), after the modes of the same tick |
| `LNP_TICK_CLAW` | `3u` |  | azos_u8 | tick | 0 .. 9 | design: control-law-design.md 2.2 | reviewed | Tick of the control-law process (P0) |
| `LNP_TICK_OUTPUT` | `4u` |  | azos_u8 | tick | 0 .. 9 | design: control-law-design.md 2.2 | reviewed | Tick of the output process (P0) |
| `LNP_TICK_ENGINE` | `5u` |  | azos_u8 | tick | 0 .. 9 | design: control-law-design.md 2.2 | reviewed | Tick of the engine-control process (P1) |
| `LNP_TICK_ENG_MON` | `6u` |  | azos_u8 | tick | 0 .. 9 | design: control-law-design.md 2.2 | reviewed | Tick of the engine-monitoring process (P1) |
| `LNP_TICK_HEALTH` | `7u` |  | azos_u8 | tick | 0 .. 9 | design: control-law-design.md 2.2 | reviewed | Tick of the continuous-BIT, fault-management and OS-health processes (P2) |
| `LNP_TICK_BIT` | `8u` |  | azos_u8 | tick | 0 .. 9 | design: control-law-design.md 2.2 | reviewed | Tick of the BIT and maintenance process (P2) |
| `LNP_TICK_IO` | `9u` |  | azos_u8 | tick | 0 .. 9 | design: control-law-design.md 2.2 | reviewed | Tick of the telemetry and maintenance I/O processes (P3) |
| `LNP_BUDGET_INPUT_US` | `300u` |  | azos_u32 | us | 1 .. 625 | design: control-law-design.md 2.2, os-timing.md section 6 | reviewed | Budget of the input process |
| `LNP_BUDGET_VOTE_US` | `300u` |  | azos_u32 | us | 1 .. 625 | design: control-law-design.md 2.2 | reviewed | Budget of the vote process |
| `LNP_BUDGET_NAV_US` | `250u` |  | azos_u32 | us | 1 .. 625 | design: control-law-design.md 2.2 | reviewed | Budget of the navigation process |
| `LNP_BUDGET_MODES_US` | `250u` |  | azos_u32 | us | 1 .. 625 | design: control-law-design.md 2.2 | reviewed | Budget of the modes process |
| `LNP_BUDGET_GUIDANCE_US` | `300u` |  | azos_u32 | us | 1 .. 625 | design: control-law-design.md 2.2 | reviewed | Budget of the guidance process |
| `LNP_BUDGET_CLAW_US` | `500u` |  | azos_u32 | us | 1 .. 625 | design: control-law-design.md 2.2 | reviewed | Budget of the control-law process |
| `LNP_BUDGET_OUTPUT_US` | `500u` |  | azos_u32 | us | 1 .. 625 | design: control-law-design.md 2.2 | reviewed | Budget of the output process |
| `LNP_BUDGET_ENGINE_US` | `500u` |  | azos_u32 | us | 1 .. 625 | design: control-law-design.md 2.2 | reviewed | Budget of the engine-control process |
| `LNP_BUDGET_ENG_MON_US` | `400u` |  | azos_u32 | us | 1 .. 625 | design: control-law-design.md 2.2 | reviewed | Budget of the engine-monitoring process |
| `LNP_BUDGET_CBIT_US` | `350u` |  | azos_u32 | us | 1 .. 625 | design: control-law-design.md 2.2 | reviewed | Budget of the continuous-BIT process |
| `LNP_BUDGET_FAULTS_US` | `350u` |  | azos_u32 | us | 1 .. 625 | design: control-law-design.md 2.2 | reviewed | Budget of the fault-management process |
| `LNP_BUDGET_BIT_US` | `500u` |  | azos_u32 | us | 1 .. 625 | design: control-law-design.md 2.2 | reviewed | Budget of the BIT and maintenance process |
| `LNP_BUDGET_IO_US` | `500u` |  | azos_u32 | us | 1 .. 625 | design: control-law-design.md 2.2 | reviewed | Budget of the telemetry and of the maintenance I/O process |
| `LNP_BUDGET_OS_HEALTH_US` | `250u` |  | azos_u32 | us | 1 .. 625 | design: control-law-design.md 2.2 | reviewed | Budget of the OS health check |
| `LNP_REFRESH_CTRL_US` | `30000u` |  | azos_u32 | us | 1 .. 4294967295 | design: control-law-design.md 2.4 | reviewed | Refresh period of the sampling ports between P0 and P1 (fcs_to_eng, eng_to_fcs) |
| `LNP_REFRESH_STATUS_US` | `50000u` |  | azos_u32 | us | 1 .. 4294967295 | design: control-law-design.md 2.4 | reviewed | Refresh period of the status, health and telemetry sampling ports (fcs_status, eng_status, health_to_fcs, health_to_eng, tlm_fcs, tlm_eng) |
| `LNP_REFRESH_TLM_HEALTH_US` | `100000u` |  | azos_u32 | us | 1 .. 4294967295 | design: control-law-design.md 2.4 | reviewed | Refresh period of the tlm_health sampling port (P2 to P3) |
| `LNP_MAINT_REQ_DEPTH` | `4u` |  | azos_u16 | count | 1 .. 65535 | design: control-law-design.md 2.4 | reviewed | Depth of the maint_req queuing port (P3 to P2), command lines |
| `LNP_MAINT_RSP_DEPTH` | `48u` |  | azos_u16 | count | 8 .. 65535 | design: control-law-design.md 2.4 | reviewed | Depth of the maint_rsp queuing port (P2 to P3), reply lines |
| `LNP_PROC_STACK_BYTES` | `8192u` |  | azos_u32 | bytes | 1 .. 4294967295 | assumed | assumed | Stack budget of every process (host stack, measured by the host port) |

### params/fcs_maint.ini

Header `apps/fcs/include/fcs_maint_params.h`; domain airborne, DAL B; 31 parameters. Parameters of the NVM fault log and of the maintenance replies (fcs_maint.c), each with its unit and source.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `LOG_MAGIC` | `0x4C465A41u` | 1279679041 | azos_u32 | ? | (type) | icd: avionics-buses.md NVM fault log, layout version 3 | reviewed | Fault-log header marker |
| `LOG_VERSION` | `3u` |  | azos_u32 | - | (type) | icd: avionics-buses.md NVM fault log, layout version 3 | reviewed | Fault-log format version: 3, byte-wise records with 16-bit fault codes and the site of the detection (source, file, function-name CRC, line) |
| `LOG_VERSION_V1` | `1u` |  | azos_u32 | - | (type) | icd: avionics-buses.md NVM fault log, layout version 3 | reviewed | Format version 1 (8-bit fault codes, records as laid out in RAM): at power-up its power-cycle count and sequence number are kept and its records erased |
| `LOG_VERSION_V2` | `2u` |  | azos_u32 | - | (type) | icd: avionics-buses.md NVM fault log, layout version 3 | reviewed | Format version 2 (20-byte records without the site of the detection): at power-up its power-cycle count and sequence number are kept and its records erased |
| `LOG_HDR_ADDR` | `0u` |  | azos_u32 | - | (type) | icd: avionics-buses.md NVM fault log, layout version 3 | reviewed | NVM address of the fault-log header |
| `LOG_HDR_BYTES` | `20u` |  | azos_u32 | bytes | (type) | icd: avionics-buses.md NVM fault log, layout version 3 | reviewed | Header: marker (4), version (2), record count (2), head (2), power cycles (2), next sequence number (4) and CRC-32 of these (4) bytes, little-endian |
| `LOG_REC_ADDR` | `64u` |  | azos_u32 | - | (type) | icd: avionics-buses.md NVM fault log, layout version 3 | reviewed | NVM address of the first fault record |
| `LOG_REC_BYTES` | `28u` |  | azos_u32 | bytes | (type) | icd: avionics-buses.md NVM fault log, layout version 3 | reviewed | Record: sequence number (4), time since power-up in 10 ms (4), power cycle (2), fault code (2), detail, flight phase, law and lane (1 each), source (2), file ID (2), function-name CRC (2), line (2) and CRC-32 of these (4) bytes, little-endian |
| `LOG_CAP` | `200u` |  | azos_u32 | count | (type) | icd: avionics-buses.md NVM fault log, layout version 3 (records 0..199) | reviewed | Fault records held |
| `LOG_LIST` | `20u` |  | azos_u32 | - | (type) | analysis | imported | Records listed by the faultlog command |
| `LOG_US_PER_CS` | `10000u` |  | azos_u32 | us | (type) | icd: avionics-buses.md NVM fault log, layout version 3 (time since power-up in 10 ms) | reviewed | Time stamp unit of a record: 10 ms per count |
| `LOG_CS_PER_S` | `100u` |  | azos_u32 | count | (type) | icd: avionics-buses.md NVM fault log, layout version 3 (time since power-up in 10 ms) | reviewed | Time stamp counts per second |
| `FCS_DETAIL_ANY` | `0xFFu` | 255 | azos_u32 | ? | (type) | definition | reviewed | Fault detail that matches any detail when asking whether a fault is active |
| `MNT_STATUS_FAULT_LINES` | `(LNP_MAINT_RSP_DEPTH - 4u)` | 44 | azos_u32 | count | 1 .. 255 | design: control-law-design.md 2.4 | reviewed | Fault lines of the status reply at most |
| `MNT_LINES_PER_FRAME` | `8u` |  | azos_u32 | count | 1 .. LNP_MAINT_RSP_DEPTH | design: fcs_io.c fcs_proc_maint_io | reviewed | Reply lines that the maintenance I/O process (P3) passes to the maintenance port per run |
| `MNT_RIG_NONE` | `0xFFu` | 255 | azos_u8 | - | 0xFF .. 0xFF | definition: fcs_lane.h fcs_p2_t.rig_act, fcs_types.h msg_tlm_health_t.rig_act | reviewed | Actuator index meaning that no actuator is being rigged |
| `MNT_DEC_BASE` | `10u` |  | azos_u32 | - | 10 .. 10 | definition | reviewed | Base of the decimal numbers in the replies |
| `MNT_U32_DIGITS` | `10u` |  | azos_u32 | count | 10 .. 10 | definition | reviewed | Decimal digits of the largest azos_u32 (4294967295) |
| `MNT_DIGIT_STR` | `2u` |  | azos_u32 | bytes | 2 .. 2 | definition | reviewed | Characters of a one-digit string: the digit and the terminator |
| `MNT_F3_SCALE` | `1000u` |  | azos_u32 | - | 1000 .. 1000 | definition | reviewed | Scale of a number written with three decimals (put_f3) |
| `MNT_F3_MAX` | `999999.0f` |  | azos_f32 | - | 0 .. 4294967.0 | definition | reviewed | Largest magnitude written with three decimals; larger values are written as this |
| `MNT_ROUND_HALF` | `0.5f` |  | azos_f32 | - | 0.5 .. 0.5 | definition | reviewed | Added before the conversion to an integer, which truncates, to round to the nearest |
| `MNT_DEC_STEP` | `0.1f` |  | azos_f32 | - | 0 .. 1 | definition | reviewed | Weight of the first decimal of a number typed in a command (parse_num); each further decimal is MNT_DEC_STEP times smaller |
| `MNT_HEX_DIGITS` | `8u` |  | azos_u32 | count | 8 .. 8 | definition | reviewed | Hexadecimal digits of an azos_u32 (put_x) |
| `MNT_HEX16_DIGITS` | `4u` |  | azos_u32 | count | 1 .. MNT_HEX_DIGITS | definition: 16 bits at 4 bits per hexadecimal digit | reviewed | Hexadecimal digits of an azos_u16 (put_x): the function-name CRC of a fault record |
| `MNT_HEX_PREFIX` | `2u` |  | azos_u32 | count | 2 .. 2 | definition | reviewed | Characters of the hexadecimal prefix "0x" |
| `MNT_NIBBLE_BITS` | `4u` |  | azos_u32 | bits | 4 .. 4 | definition | reviewed | Bits of one hexadecimal digit |
| `MNT_NIBBLE_MASK` | `0xFu` | 15 | azos_u32 | - | 0xF .. 0xF | definition | reviewed | Mask of one hexadecimal digit |
| `MNT_CMD_CHARS` | `16u` |  | azos_u32 | bytes | 9 .. HAL_MAINT_MAX | design: fcs_maint.c fcs_maint_command | reviewed | Buffer of the command word of a maintenance line, with its terminator |
| `MNT_ACT_CHARS` | `8u` |  | azos_u32 | bytes | 6 .. HAL_MAINT_MAX | design: fcs_maint.c cmd_rig | reviewed | Buffer of the actuator word of the rig command, with its terminator |
| `MNT_NUM_CHARS` | `16u` |  | azos_u32 | bytes | 8 .. HAL_MAINT_MAX | design: fcs_maint.c cmd_rig | reviewed | Buffer of the position word of the rig command, with its terminator |

### params/fcs_modes.ini

Header `apps/fcs/include/fcs_modes_params.h`; domain airborne, DAL A; 19 parameters. Thresholds of the flight-phase and autopilot mode logic (fcs_modes.c).

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `MOD_FWD_ENTER` | `15.0f` |  | azos_f32 | m/s | MOD_FWD_EXIT .. inf | design: control-law-design.md 4.3 | reviewed | Voted calibrated airspeed above which the forward-flight mode is entered (ground speed along the heading when air data are not usable) |
| `MOD_FWD_EXIT` | `10.0f` |  | azos_f32 | m/s | 0 .. inf | design: control-law-design.md 4.3 | reviewed | Voted calibrated airspeed below which the forward-flight mode is left (ground speed along the heading when air data are not usable) |
| `MOD_FWD_GS_ENTER` | `5.0f` |  | azos_f32 | m/s | MOD_FWD_GS_EXIT .. inf | design: control-law-design.md 4.3 | assumed | Ground speed along the heading that the forward-flight mode also needs to be entered on airspeed |
| `MOD_FWD_GS_EXIT` | `2.0f` |  | azos_f32 | m/s | 0 .. inf | design: control-law-design.md 4.3 | assumed | Ground speed along the heading below which the forward-flight mode is left whatever the airspeed |
| `MOD_LOW_HEIGHT` | `3.0f` |  | azos_f32 | m | 0 .. inf | design: control-law-design.md 4.4 | reviewed | Height above ground that ends take-off and below which a descent is a landing |
| `MOD_LAND_SINK` | `(-0.2f)` | -0.2 | azos_f32 | m/s | -inf .. 0 | design: control-law-design.md 4.4 | reviewed | Vertical speed (up positive) below which the aircraft counts as descending for the landing phase |
| `MOD_NR_RUN` | `95.0f` |  | azos_f32 | % | 0 .. 120 | design: control-law-design.md 4.4 | reviewed | Rotor speed at which the ground idle phase becomes ground run |
| `MOD_NR_STOPPED` | `10.0f` |  | azos_f32 | % | 0 .. 120 | design: control-law-design.md 4.4 | reviewed | Rotor speed below which the rotor counts as stopped (shutdown ends) |
| `MOD_PL_TQ` | `5.0f` |  | azos_f32 | % | 0 .. 50 | analysis: control-law-design.md 5.7 (transients flown with the simulator) | reviewed | Torque below which an engine counts as giving no power for the power loss detection |
| `MOD_PL_TQ_CLEAR` | `20.0f` |  | azos_f32 | % | MOD_PL_TQ .. 100 | design: control-law-design.md 5.7 | reviewed | Torque of an engine above which a power loss not confirmed by the engine states is cleared |
| `MOD_PL_NR` | `98.0f` |  | azos_f32 | % | 80 .. 100 | analysis: control-law-design.md 5.7 (transients flown with the simulator) | reviewed | Rotor speed below which a rotor speed decay (MOD_PL_NRDOT) with no engine torque is a power loss |
| `MOD_PL_NRDOT` | `2.0f` |  | azos_f32 | %/s | 0 .. 50 | analysis: flight-model-validation.md (NR-1 to NR-3) | reviewed | Rotor speed decay (filtered rate, negative) needed below MOD_PL_NR |
| `MOD_PL_NR_FAST` | `99.5f` |  | azos_f32 | % | MOD_PL_NR .. 100 | design: control-law-design.md 5.7 | reviewed | Rotor speed below which a fast rotor speed decay (MOD_PL_NRDOT_FAST) with no engine torque is a power loss |
| `MOD_PL_NRDOT_FAST` | `6.0f` |  | azos_f32 | %/s | MOD_PL_NRDOT .. 50 | analysis: control-law-design.md 5.7 (transients flown with the simulator) | reviewed | Rotor speed decay (filtered rate, negative) needed below MOD_PL_NR_FAST |
| `MOD_PL_TAU` | `0.05f` |  | azos_f32 | s | 0.00625 .. 1 | design: control-law-design.md 6 | reviewed | Time constant of the rotor speed rate filter of the power loss detection |
| `MOD_PL_FRAMES` | `FCS_FRAMES(50u)` | 8 | azos_u32 | frames | 1 .. 160 | design: control-law-design.md 5.7 | reviewed | Frames the power loss condition must hold before the power loss is declared, 0.1 s |
| `MOD_PL_CONFIRM_FRAMES` | `FCS_FRAMES(3000u)` | 480 | azos_u32 | frames | 1 .. 16000 | design: control-law-design.md 5.7 | reviewed | Time within which the engine states must confirm a power loss, 3 s |
| `MOD_AP_DISC_FRAMES` | `FCS_FRAMES(2000u)` | 320 | azos_u32 | frames | 1 .. 65535 | design: control-law-design.md 4.5 | reviewed | Time the AP DISCONNECT advisory is shown after a reversion, 2 s |
| `MOD_AUTOLAND_GS_MAX` | `5.0f` |  | azos_f32 | m/s | 0 .. inf | design: control-law-design.md 4.5 | reviewed | Largest ground speed at which AUTO LAND is accepted |

### params/fcs_nav.ini

Header `apps/fcs/include/fcs_nav_params.h`; domain airborne, DAL A; 62 parameters. Constants of the navigation filters and air-data reliability monitors (fcs_nav.c).

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `FNP_DELAY` | `16u` |  | azos_u32 | frames | (type) | design: noise-models.md section 4 (16-frame, 100 ms buffer) | reviewed | GNSS delay compensation |
| `FNP_KV` | `0.8f` |  | azos_f32 | 1/s | any | design: noise-models.md section 4 (Kv 0.8/s) | reviewed | Velocity correction from the velocity innovation |
| `FNP_KPV` | `0.1f` |  | azos_f32 | 1/s^2 | any | design: noise-models.md section 4 (Kpv 0.1/s^2) | reviewed | Velocity correction from the position innovation |
| `FNP_KP` | `0.5f` |  | azos_f32 | 1/s | any | design: noise-models.md section 4 (Kp 0.5/s) | reviewed | Position correction from the position innovation |
| `FNP_GATE_POS` | `30.0f` |  | azos_f32 | m | any | design: noise-models.md section 4 (gates 30 m and 5 m/s) | reviewed | GNSS position innovation gate |
| `FNP_GATE_VEL` | `5.0f` |  | azos_f32 | m/s | any | design: noise-models.md section 4 (gates 30 m and 5 m/s) | reviewed | GNSS velocity innovation gate |
| `FNP_REJECT_RESET` | `FCS_FRAMES(2000u)` | 320 | azos_u32 | frames | (type) | design: SRS-HLR.md HLR-FCS-118 | reviewed | Frames of continuous rejection before the filter is reset to the GNSS |
| `FNP_REJECT_REPORT` | `FCS_FRAMES(1000u)` | 160 | azos_u32 | frames | (type) | design: SRS-HLR.md HLR-FCS-118 | reviewed | Frames of continuous rejection before it is reported |
| `FNP_COAST` | `FCS_FRAMES(5000u)` | 800 | azos_u32 | frames | (type) | design: SRS-HLR.md HLR-FCS-114 | reviewed | Inertial coasting allowed without GNSS (5 s) |
| `FNP_SETTLE` | `FCS_FRAMES(5000u)` | 800 | azos_u32 | frames | (type) | analysis: 5 s, about 3.5 time constants | imported | Consecutive frames using the GNSS before the filter counts as settled |
| `FNP_FINITE_MAX` | `1.0e6f` | 1000000.0 | azos_f32 | - | any | assumed | assumed | Filter states beyond this magnitude count as diverged |
| `FNP_ANCHOR_D` | `500.0f` |  | azos_f32 | m | 50.0 .. 5000.0 | analysis: long-range-navigation.md section 3 | reviewed | Distance north, south, east or west of the navigation anchor at which the anchor is moved to the aircraft |
| `FNP_K_HDOT` | `1.2f` |  | azos_f32 | 1/s | any | design | imported | Vertical-speed correction from the vertical-speed innovation |
| `FNP_K_ALT` | `0.8f` |  | azos_f32 | 1/s | any | design | imported | Altitude correction from the altitude innovation |
| `FNP_BARO_TAU` | `60.0f` |  | azos_f32 | s | any | design: noise-models.md section 4 (barometric bias with tau 60 s) | reviewed | Barometric-minus-GNSS altitude bias estimator time constant |
| `FNP_BARO_INIT` | `FCS_FRAMES(1000u)` | 160 | azos_u32 | frames | (type) | assumed | assumed | Frames with GNSS and air data valid before the barometric bias is initialised (1 s) |
| `FNP_RADALT_MAX` | `400.0f` |  | azos_f32 | m | any | design | imported | Largest radar-altimeter height used |
| `FNP_RA_OOR_MIN` | `600.0f` |  | azos_f32 | m | 0 .. 762 | design | assumed | Least height above ground at which a radar altimeter's no computed data is confirmed out of range: the voted radar height of another radar that tracks, or the height above ground without the radar when none tracks |
| `FNP_HGT_PERSIST` | `FCS_FRAMES(2000u)` | 320 | azos_u32 | frames | (type) | design: SRS-HLR.md HLR-FCS-351 | assumed | Time for which no radar tracks and the height without the radar does not confirm the radars out of range before the height above ground is declared invalid (2 s) |
| `FNP_HGT_HYST` | `20.0f` |  | azos_f32 | m | 0 .. 162 | design: SRS-HLR.md HLR-FCS-351 | assumed | Hysteresis above FNP_RA_OOR_MIN of the height without the radar that ends a declaration of an invalid height above ground |
| `FNP_HGT_ATT` | `0.436f` |  | azos_f32 | rad | 0 .. 0.7 | design: SRS-HLR.md HLR-FCS-351 | assumed | Bank or pitch beyond which a radar altimeter without a track is expected (its beam misses the ground) and does not count toward declaring the height above ground invalid |
| `FNP_HGT_BEAM_HOLD` | `FCS_FRAMES(10000u)` | 1600 | azos_u32 | frames | (type) | design: SRS-HLR.md HLR-FCS-351 | assumed | Longest time for which an attitude beyond FNP_HGT_ATT keeps the height without the radar in use while no radar tracks (10 s); after it the height is declared invalid as within the beam |
| `FNP_V_ALIGN` | `FCS_FRAMES(1000u)` | 160 | azos_u32 | frames | (type) | design: noise-models.md section 4 (valid only after 1 s) | reviewed | Frames before a vertical filter started on an unbiased pressure altitude is valid |
| `FNP_RA_AID_MAX` | `50.0f` |  | azos_f32 | m | any | analysis: low hover and landing: GNSS height noise of 1-2 m with multipath... | imported | Radar-aided altitude below this radar height |
| `FNP_GROUND_TAU` | `30.0f` |  | azos_f32 | s | any | analysis: averages GNSS height noise | imported | Ground elevation estimator time constant at and above FNP_GROUND_SPEED |
| `FNP_GROUND_SPEED` | `10.0f` |  | azos_f32 | m/s | any | design: noise-models.md section 4 (tau 30 s at and above 10 m/s) | reviewed | Ground speed below which the ground elevation time constant grows as 1 / speed |
| `FNP_RA_STALE` | `FCS_FRAMES(2000u)` | 320 | azos_u32 | frames | (type) | assumed | assumed | Frames without radar aiding after which the ground elevation estimate restarts (2 s) |
| `FNP_WIND_TAU` | `60.0f` |  | azos_f32 | s | any | design: SRS-HLR.md HLR-FCS-110 | reviewed | Wind estimator time constant |
| `FNP_WIND_TAS_MIN` | `15.0f` |  | azos_f32 | m/s | any | design: SRS-HLR.md HLR-FCS-110 | reviewed | Wind estimated only above this true airspeed |
| `FNP_WIND_FREEZE` | `5.0f` |  | azos_f32 | m/s | any | design: noise-models.md section 4 (wind frozen while the difference exceeds 5 m/s) | reviewed | Wind estimate frozen while airspeed and predicted airspeed differ by more than this |
| `FNP_IAS_CHECK_MIN` | `20.0f` |  | azos_f32 | m/s | any | analysis: Airspeed checked when the measured or predicted airspeed exceeds... | imported | Airspeed checked when the measured or predicted airspeed exceeds this |
| `FNP_IAS_DIFF` | `10.0f` |  | azos_f32 | m/s | any | design: SRS-HLR.md HLR-FCS-115 | reviewed | Airspeed minus (GNSS velocity - wind) beyond this is a disagreement |
| `FNP_IAS_PERSIST` | `FCS_FRAMES(3000u)` | 480 | azos_u32 | frames | (type) | design: SRS-HLR.md HLR-FCS-115 | reviewed | Disagreement persistence before airspeed is unreliable (3 s) |
| `FNP_CLEAR_PERSIST` | `FCS_FRAMES(10000u)` | 1600 | azos_u32 | frames | (type) | design: SRS-HLR.md HLR-FCS-115, HLR-FCS-116, HLR-FCS-117 | reviewed | Agreement persistence before an unreliable declaration clears (10 s) |
| `FNP_BARO_ALT_DIFF` | `60.0f` |  | azos_f32 | m | any | design: SRS-HLR.md HLR-FCS-116 | reviewed | Pressure altitude minus bias minus GNSS altitude beyond this is a disagreement |
| `FNP_BARO_VS_DIFF` | `3.0f` |  | azos_f32 | m/s | any | design: SRS-HLR.md HLR-FCS-116 | reviewed | Pressure vertical speed minus GNSS vertical speed: fixed part |
| `FNP_BARO_VS_REL` | `0.2f` |  | azos_f32 | - | any | design: HLR-FCS-116 (3 m/s plus 20 %) | reviewed | ... plus this fraction of the GNSS vertical speed |
| `FNP_BARO_PERSIST` | `FCS_FRAMES(5000u)` | 800 | azos_u32 | frames | (type) | design: SRS-HLR.md HLR-FCS-116 | reviewed | Barometric disagreement persistence (5 s) |
| `FNP_HDG_DIFF` | `0.1745329f` |  | azos_f32 | rad | any | design: SRS-HLR.md HLR-FCS-117 | reviewed | Magnetic minus AHRS heading beyond this is a disagreement |
| `FNP_HDG_PERSIST` | `FCS_FRAMES(5000u)` | 800 | azos_u32 | frames | (type) | design: SRS-HLR.md HLR-FCS-117 | reviewed | Heading disagreement persistence (5 s) |
| `FNP_MAG_ATT_MAX` | `0.7f` |  | azos_f32 | rad | any | analysis: Magnetic heading computed only below this bank and pitch, rad | imported | Magnetic heading computed only below this bank and pitch |
| `FNP_SLIP_MASS` | `2700.0f` |  | azos_f32 | kg | 1000 .. 5000 | assumed: data of the aircraft model, params/sim_heli.ini HELI_MASS | assumed | Aircraft mass used to turn the lateral specific force into a side force |
| `FNP_SLIP_TR_K` | `250.0f` |  | azos_f32 | N/deg | 0 .. 5000 | assumed: data of the aircraft model, params/sim_heli.ini HELI_K_TR | assumed | Tail rotor thrust per degree of blade pitch at 100 % rotor speed and sea-level density |
| `FNP_SLIP_NR_REF` | `100.0f` |  | azos_f32 | % | 50 .. 150 | assumed: data of the aircraft model, params/sim_heli.ini HELI_K_TR (thrust at 100 % rotor speed) | assumed | Rotor speed at which the tail rotor thrust constants are given |
| `FNP_SLIP_TR_KV` | `120.0f` |  | azos_f32 | N s/m | 0 .. 5000 | assumed: data of the aircraft model, params/sim_heli.ini HELI_KV_TR | assumed | Tail rotor thrust lost per m/s of sideways airspeed at the tail, at 100 % rotor speed and sea-level density |
| `FNP_SLIP_TR_PITCH0` | `7.0f` |  | azos_f32 | deg | -30 .. 30 | assumed: data of the aircraft model, params/sim_heli.ini HELI_TR_PITCH0 | assumed | Tail rotor blade pitch with the tail actuator at mid-travel |
| `FNP_SLIP_TR_RANGE` | `18.0f` |  | azos_f32 | deg | 0 .. 60 | assumed: data of the aircraft model, params/sim_heli.ini HELI_TR_PITCH_RANGE | assumed | Tail rotor blade pitch removed per unit of tail actuator position (nose-right pedal lowers the pitch) |
| `FNP_SLIP_TR_ARM` | `6.0f` |  | azos_f32 | m | 0 .. 20 | assumed: data of the aircraft model, params/sim_heli.ini HELI_L_TR | assumed | Distance of the tail rotor behind the reference point (sideways airspeed at the tail from the yaw rate) |
| `FNP_SLIP_TR_SHARE` | `0.853f` |  | azos_f32 | - | 0 .. 1 | analysis: control-law-design.md 5.5 (model data HELI_Z_TR, HELI_HUB_Z, HELI_K_HUB, HELI_MASS) | assumed | Share of the tail rotor thrust that remains as side force on the aircraft |
| `FNP_SLIP_FIN_SA` | `4.41f` |  | azos_f32 | m^2 | 0 .. 50 | assumed: data of the aircraft model, params/sim_heli.ini HELI_S_VF x HELI_A_SURF | assumed | Side force of the fin per unit of dynamic pressure and radian of sideslip (area 1.26 m^2 x lift slope 3.5 /rad) |
| `FNP_SLIP_FIN_B0` | `0.1396f` |  | azos_f32 | rad | 0 .. 0.3 | assumed: data of the aircraft model, params/sim_heli.ini HELI_VF_CAMBER_DEG | assumed | Sideslip of zero side force of the fin (camber and incidence, 8 deg): at zero sideslip the fin pushes to the right and carries anti-torque |
| `FNP_SLIP_V0` | `15.0f` |  | azos_f32 | m/s | 0 .. FNP_SLIP_V1 | design: control-law-design.md 5.5 | assumed | Calibrated airspeed below which the lateral specific force is not used for the sideslip |
| `FNP_SLIP_V1` | `25.0f` |  | azos_f32 | m/s | 1 .. 100 | design: control-law-design.md 5.5 | assumed | Calibrated airspeed from which the lateral specific force is used in full |
| `FNP_SLIP_AY_TAU` | `1.0f` |  | azos_f32 | s | 0.05 .. 30 | design: control-law-design.md 5.5 | assumed | Time constant of the filter of the side-force balance (lateral specific force, tail rotor pitch, yaw rate) |
| `FNP_SLIP_TAU` | `5.0f` |  | azos_f32 | s | 0.5 .. 120 | design: control-law-design.md 5.5 | assumed | Time constant with which the cross-heading wind follows the sideslip measured from the side force |
| `FNP_SLIP_MAX` | `0.35f` |  | azos_f32 | rad | 0 .. 1.5 | design: control-law-design.md 5.5 | assumed | Largest sideslip the side-force balance reports |
| `FNP_SLIP_DEN_MIN` | `500.0f` |  | azos_f32 | N/rad | 1 .. 100000 | design: control-law-design.md 5.5 | assumed | Smallest side force per radian of sideslip for which the balance is solved |
| `FNP_SLIP_SIGMA_MIN` | `0.4f` |  | azos_f32 | - | 0.05 .. 1 | design: control-law-design.md 5.5 | assumed | Smallest density ratio used for the tail rotor thrust |
| `FNP_SLIP_SIGMA_MAX` | `1.3f` |  | azos_f32 | - | 1 .. 2 | design: control-law-design.md 5.5 | assumed | Largest density ratio used for the tail rotor thrust |
| `FNP_SLIP_FUS_S` | `8.0f` |  | azos_f32 | m^2 | 0 .. 100 | assumed: data of the aircraft model, params/sim_heli.ini HELI_FY_AREA | assumed | Side area of the fuselage: its side force is dynamic pressure x this x sideslip x \|sideslip\| |
| `FNP_SLIP_CQ_MIN` | `1.0f` |  | azos_f32 | N/rad^2 | 0 .. 1000 | design: control-law-design.md 5.5 | assumed | Smallest quadratic coefficient for which the quadratic balance is solved |
| `FNP_SLIP_FOUR` | `4.0f` |  | azos_f32 | - | 4 .. 4 | definition: roots of a x^2 + b x - c = 0 | reviewed | Factor 4 of the discriminant of the quadratic side-force balance |

### params/fcs_plan.ini

Header `apps/fcs/include/fcs_plan_params.h`; domain airborne, DAL A; 43 parameters. Obstacle map and path planner of the flight management (fcs_obst.c, fcs_plan.c).

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `PLN_OBST_MAX` | `32u` |  | azos_u32 | count | 1 .. 32 | icd: HAL_OBST_MAX of the obstacle list (hal.h) | reviewed | Largest number of obstacles in the obstacle map |
| `PLN_POLY_MAX` | `8u` |  | azos_u32 | count | 8 .. 8 | design: obstacle-avoidance.md section 2 | reviewed | Vertices of the polygon that stands for one inflated obstacle |
| `PLN_NODES` | `((PLN_OBST_MAX * PLN_POLY_MAX) + 2u)` | 258 | azos_u32 | count | 3 .. 65535 | design: obstacle-avoidance.md section 3 | reviewed | Nodes of one search: every polygon vertex, the start and the goal |
| `PLN_PATH_MAX` | `48u` |  | azos_u32 | count | 16 .. 255 | design: obstacle-avoidance.md section 4 | reviewed | Points of the planned path (route waypoints and avoidance points) |
| `PLN_MARGIN` | `25.0f` |  | azos_f32 | m | 5.1 .. 200.0 | analysis: obstacle-avoidance.md section 2 | reviewed | Lateral safety margin added round every obstacle |
| `PLN_V_CLR` | `15.0f` |  | azos_f32 | m | 0.0 .. 200.0 | design: FMS_FLOOR_HGT, obstacle-avoidance.md section 2 | reviewed | Vertical clearance added above every obstacle top |
| `PLN_ALT_MAX` | `300.0f` |  | azos_f32 | m | 0.0 .. 6000.0 | design: obstacle-avoidance.md section 3 | reviewed | Highest altitude, above the route origin elevation, to which the planner climbs over obstacles |
| `PLN_NODE_OFS` | `2.0f` |  | azos_f32 | m | 0.1 .. 20.0 | design: obstacle-avoidance.md section 3 | reviewed | Distance by which a search node is placed outside its polygon vertex |
| `PLN_TOUCH` | `0.05f` |  | azos_f32 | m | 0.0 .. 1.0 | analysis: 24-bit mantissa at 20 km gives 2 mm; 25 times that | reviewed | Length of a segment inside a polygon below which the segment only touches it |
| `PLN_EPS_DEN` | `1.0e-6f` | 1e-06 | azos_f32 | m | 0.0 .. 1.0 | analysis: rounding of the dot product | reviewed | Projection of a segment on an edge normal below which the segment is parallel to the edge |
| `PLN_OCT_SEC` | `1.0823922f` | 1.082392 | azos_f32 | - | 1.0823 .. 1.0824 | definition | reviewed | Ratio of the vertex radius to the inscribed radius of a regular octagon, 1 / cos 22.5 deg |
| `PLN_OCT_CHAMFER` | `0.41421356f` | 0.4142136 | azos_f32 | - | 0.4142 .. 0.4143 | definition | reviewed | Corner cut of the octagon round an inflated box, tan 22.5 deg (sqrt 2 - 1) of the margin |
| `PLN_OCT_STEP` | `(FCS_PI / 4.0f)` | 0.7853982 | azos_f32 | rad | 0.785 .. 0.786 | definition | reviewed | Angle between two vertices of the octagon |
| `PLN_AVOID_SPD` | `20.0f` |  | azos_f32 | m/s | 5.0 .. 75.0 | analysis: obstacle-avoidance.md section 4 | reviewed | Largest ground speed on a leg to an avoidance point |
| `PLN_SLOW_D` | `600.0f` |  | azos_f32 | m | 0.0 .. 5000.0 | analysis: (40^2 - 20^2) / (2 x 1.5) = 400 m, plus 50 % | reviewed | Distance before the first avoidance point of a leg where the speed is reduced |
| `PLN_CLIMB_K` | `0.75f` |  | azos_f32 | - | 0.1 .. 1.0 | design: obstacle-avoidance.md section 3 | reviewed | Fraction of the FMS climb rate counted on when a climb over an obstacle is planned |
| `PLN_CLIMB_W` | `2.0f` |  | azos_f32 | m/m | 0.0 .. 100.0 | design: obstacle-avoidance.md section 3 | reviewed | Cost, in metres of path, of each metre climbed above the leg level (and descended again) |
| `PLN_PT_MIN` | `5.0f` |  | azos_f32 | m | 0.5 .. 50.0 | design: obstacle-avoidance.md section 4 | reviewed | Distance below which two consecutive path points are merged |
| `PLN_FINAL_LEN` | `500.0f` |  | azos_f32 | m | 100.0 .. 5000.0 | design: FMS_FINAL_MIN | reviewed | Length of the straight final approach kept clear before the landing point |
| `PLN_FINAL_DIRS` | `12u` |  | azos_u32 | count | 1 .. 36 | design: obstacle-avoidance.md section 5 | reviewed | Final approach directions tried: along the last leg, into the wind, then every PLN_FINAL_STEP |
| `PLN_FINAL_STEP` | `(FCS_PI / 6.0f)` | 0.5235988 | azos_f32 | rad | 0.1 .. 3.15 | design: obstacle-avoidance.md section 5 | reviewed | Angle between two final approach directions tried |
| `PLN_WIND_MIN` | `3.0f` |  | azos_f32 | m/s | 0.0 .. 30.0 | design: obstacle-avoidance.md section 5 | reviewed | Wind speed above which the into-wind final is tried second |
| `PLN_LAND_RING` | `100.0f` |  | azos_f32 | m | 0.0 .. 1000.0 | design: obstacle-avoidance.md section 5 | reviewed | Distance round the landing point whose obstacles set the height of a steep approach |
| `PLN_STEEP_HGT` | `30.0f` |  | azos_f32 | m | 15.0 .. 300.0 | design: obstacle-avoidance.md section 5 | reviewed | Lowest height above the landing point of the point where a steep approach starts its vertical descent |
| `PLN_OPS_STEP` | `3000u` |  | azos_u32 | count | 100 .. 1000000 | analysis: obstacle-avoidance.md section 6 | reviewed | Planner operations per FMS step |
| `PLN_OPS_MAX` | `6000000u` |  | azos_u32 | count | 1000 .. 4294967295 | analysis: obstacle-avoidance.md section 6 | reviewed | Planner operations after which a plan is abandoned |
| `PLN_UNIT_OPS` | `(PLN_NODES * 2u)` | 516 | azos_u32 | count | 1 .. 1000000 | analysis: obstacle-avoidance.md section 6 | reviewed | Most operations one unit of planner work does |
| `PLN_INF` | `1.0e30f` | 1e+30 | azos_f32 | m | 1.0e20 .. 3.0e38 | definition | reviewed | Path cost of a node not reached |
| `PLN_START_Q` | `1.0f` |  | azos_f32 | m | 0.01 .. 10.0 | design: obstacle-avoidance.md section 8 | reviewed | Step to which the start position and altitude of a plan are rounded |
| `PLN_LEAD_S` | `2.5f` |  | azos_f32 | s | 0.0 .. 10.0 | analysis: obstacle-avoidance.md section 8, tools/obstacle_sweep.py | reviewed | Time ahead, at the present ground velocity, of the lead-in point a plan in forward flight starts from |
| `PLN_VEL_Q` | `1.0f` |  | azos_f32 | m/s | 0.1 .. 5.0 | design: obstacle-avoidance.md section 8 | reviewed | Step to which the ground velocity giving the lead-in point is rounded |
| `PLN_WIND_Q` | `1.0f` |  | azos_f32 | m/s | 0.1 .. 5.0 | design: obstacle-avoidance.md section 8 | reviewed | Step to which the wind components given to the planner are rounded |
| `PLN_OBST_WAIT_MS` | `3000u` |  | azos_u32 | ms | 100 .. 60000 | icd: avionics-buses.md section 3, obstacle segments | reviewed | Longest wait, after a route is loaded, for the obstacle list of that route |
| `PLN_JOIN_D` | `10.0f` |  | azos_f32 | m | 1.0 .. 100.0 | design: obstacle-avoidance.md section 8 | reviewed | Largest distance between the present position and the start of the path when the mission starts |
| `PLN_PROX_D` | `15.0f` |  | azos_f32 | m | 5.1 .. 25.0 | design: obstacle-avoidance.md section 8 | reviewed | Horizontal distance from an obstacle below which the OBSTACLE caution comes on |
| `PLN_PROX_V` | `10.0f` |  | azos_f32 | m | 0.0 .. 15.0 | design: obstacle-avoidance.md section 8 | reviewed | Height above an obstacle's top below which it counts for the OBSTACLE caution |
| `PLN_PROX_CUE` | `0.5f` |  | azos_f32 | - | 0.1 .. 1.0 | design: obstacle-avoidance.md section 8 | assumed | Shaker level at the proximity distance PLN_PROX_D, rising to 1 at the obstacle |
| `PLN_STEEP_VS` | `1.5f` |  | azos_f32 | m/s | 0.5 .. 4.0 | analysis: obstacle-avoidance.md section 8 | assumed | Largest descent rate of the vertical descent of a steep approach |
| `PLN_GA_LEN` | `1500.0f` |  | azos_f32 | m | 100.0 .. 5000.0 | analysis: FMS_MA_HGT, FMS_CLIMB_MAX, PLN_CLIMB_K, FMS_MA_SPD, docs/design/obstacle-avoidance.md section 9 | reviewed | Longest climb-out of a go-around before its first turn |
| `PLN_GA_FIX_NEAR` | `2000.0f` |  | azos_f32 | m | 1000.0 .. 3000.0 | analysis: fcs_fms_app_height, FMS_MA_HGT, docs/design/obstacle-avoidance.md section 9 | reviewed | Distance before the landing point of the nearer re-entry fix of a go-around |
| `PLN_GA_ARC_N` | `12u` |  | azos_u32 | count | 4 .. 64 | analysis: docs/design/obstacle-avoidance.md section 9 | reviewed | Pieces of a go-around half circle checked against the obstacles |
| `PLN_TLM_PAGE` | `8u` |  | azos_u32 | count | 1 .. 48 | icd: fcs_fms_tlm_t (fcs_fms.h) | reviewed | Path points in one telemetry frame |
| `PLN_TLM_HOLD_MS` | `500u` |  | azos_u32 | ms | 25 .. 5000 | icd: ground-station-protocol.md, mission status | reviewed | Time each page of the path stays in the telemetry |

### params/fcs_power.ini

Header `apps/fcs/include/fcs_power_params.h`; domain airborne, DAL A; 5 parameters. Parameters of the lane power supply management of partition P0 (fcs_power.c): ride-through of power interrupts, orderly shutdown and automatic rejoin.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `PWR_INT_V` | `16.0f` |  | azos_f32 | V | 0.0 .. 28.0 | assumed | assumed | Supply voltage below which the lane takes its supply as interrupted |
| `PWR_HOLDUP_MS` | `200u` |  | azos_u32 | ms | 50 .. 10000 | assumed | assumed | Hold-up time of the lane power supply at full load |
| `PWR_SHUTDOWN_MS` | `150u` |  | azos_u32 | ms | 25 .. 10000 | design: docs/design/electrical-power.md section 5 | reviewed | Length of a supply interrupt after which the lane shuts down in order |
| `PWR_SHUTDOWN_FRAMES` | `FCS_FRAMES(PWR_SHUTDOWN_MS)` | 24 | azos_u32 | frames | 4 .. 65535 | design: docs/design/electrical-power.md section 5 | reviewed | PWR_SHUTDOWN_MS in 160 Hz frames |
| `PWR_REJOIN_MAX` | `3u` |  | azos_u8 | count | (type) | design: docs/design/electrical-power.md section 5 | reviewed | Automatic rejoins of a lane after a power loss that the other lanes accept |

### params/fcs_tail.ini

Header `apps/fcs/include/fcs_tail_params.h`; domain airborne, DAL A; 23 parameters. Tail rotor drive failure: thresholds of the monitor and the vote, and the numbers of the automatic response (fcs_tail.c).

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `TRF_YAW_ERR` | `(4.0f * FCS_D2R)` | 0.06981317 | azos_f32 | rad/s | 0 .. 2 | design: tail-rotor-failure.md | assumed | Yaw rate above its command beyond which the yaw counts as disturbed |
| `TRF_YAW_ERR_STRONG` | `(15.0f * FCS_D2R)` | 0.2617994 | azos_f32 | rad/s | 0 .. 3 | design: tail-rotor-failure.md | assumed | The same for the detection without the tail gearbox speed |
| `TRF_PED_DELTA` | `0.12f` |  | azos_f32 | - | 0 .. 2 | design: tail-rotor-failure.md | assumed | Tail servo travel to the nose-left side of its reference with which the yaw counts as commanded against |
| `TRF_PED_DELTA_STRONG` | `0.4f` |  | azos_f32 | - | 0 .. 2 | design: tail-rotor-failure.md | assumed | The same for the detection without the tail gearbox speed |
| `TRF_PED_STOP` | `0.9f` |  | azos_f32 | - | 0 .. 1 | design: tail-rotor-failure.md | assumed | Tail servo position beyond which it counts as at the nose-left stop |
| `TRF_PED_TAU` | `2.0f` |  | azos_f32 | s | 0.1 .. 60 | design: tail-rotor-failure.md | assumed | Time constant of the tail servo reference (its trim position) |
| `TRF_YAW_FRAMES` | `FCS_FRAMES(100u)` | 16 | azos_u32 | frames | (type) | design: tail-rotor-failure.md | assumed | Persistence of the yaw evidence (100 ms) |
| `TRF_STRONG_FRAMES` | `FCS_FRAMES(400u)` | 64 | azos_u32 | frames | (type) | design: tail-rotor-failure.md | assumed | Persistence of the strong yaw evidence (400 ms) |
| `TRF_ONLY_FRAMES` | `FCS_FRAMES(3000u)` | 480 | azos_u32 | frames | (type) | design: tail-rotor-failure.md | assumed | Time of speed evidence without yaw evidence after which the speed sensing is suspected (3 s) |
| `TRF_VOTE_MIN` | `2u` |  | azos_u8 | lanes | 1 .. 3 | design: tail-rotor-failure.md | assumed | Lanes that must detect the failure for the latch |
| `TRF_V_LO` | `52.0f` |  | azos_f32 | m/s | 20 .. 80 | design: tail-rotor-failure.md | assumed | Lowest airspeed of the speed reference after the failure |
| `TRF_V_HI` | `65.0f` |  | azos_f32 | m/s | TRF_V_LO .. 90 | design: tail-rotor-failure.md | assumed | Highest airspeed of the speed reference after the failure |
| `TRF_V_IDLE` | `36.0f` |  | azos_f32 | m/s | 10 .. TRF_V_LO | design: tail-rotor-failure.md | assumed | Airspeed below which the engines are commanded to idle at once |
| `TRF_BETA_LIM` | `(14.0f * FCS_D2R)` | 0.2443461 | azos_f32 | rad | 0 .. 0.6 | design: tail-rotor-failure.md | assumed | Sideslip beyond which the collective is lowered |
| `TRF_K_BETA_COLL` | `0.006f` |  | azos_f32 | 1/rad | 0 .. 1 | design: tail-rotor-failure.md | assumed | Collective taken off per frame and radian of sideslip beyond TRF_BETA_LIM |
| `TRF_COLL_UP` | `0.0005f` |  | azos_f32 | - | 0 .. 1 | design: tail-rotor-failure.md | assumed | Collective the limit lets through per frame after the failure |
| `TRF_TRK_GS_MIN` | `10.0f` |  | azos_f32 | m/s | 0 .. 50 | design: tail-rotor-failure.md | assumed | Ground speed above which the ground track is held after the failure |
| `TRF_AP_DISC_FRAMES` | `FCS_FRAMES(2000u)` | 320 | azos_u16 | frames | (type) | design: tail-rotor-failure.md | assumed | Time AP DISCONNECT is shown when the failure drops autopilot modes (2 s) |
| `TRF_GATE_SINK` | `9.0f` |  | azos_f32 | m/s | 1 .. 30 | design: tail-rotor-failure.md | assumed | Rate of descent of the autorotative glide used to place its start |
| `TRF_GATE_K` | `0.75f` |  | azos_f32 | - | 0.1 .. 2 | design: tail-rotor-failure.md | assumed | Share of the present ground speed that the glide keeps on average |
| `TRF_GATE_D0` | `100.0f` |  | azos_f32 | m | -1000 .. 2000 | design: tail-rotor-failure.md | assumed | Distance added for the flare and the last metres |
| `TRF_GATE_AGL` | `100.0f` |  | azos_f32 | m | 20 .. 1000 | design: tail-rotor-failure.md | assumed | Height above ground below which a mission does not descend under power after the failure |
| `TRF_AGL_FLOOR` | `40.0f` |  | azos_f32 | m | 5 .. 500 | design: tail-rotor-failure.md | assumed | Height above ground below which, with the failure latched under power, the autorotative landing is started whatever the mode |

### params/fcs_util.ini

Header `apps/fcs/include/fcs_util_params.h`; domain airborne, DAL A; 3 parameters. Constants of the flight-software utilities (fcs_util.c).

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `UTL_TWO_PI` | `(2.0f * FCS_PI)` | 6.283185 | azos_f32 | rad | 6.28 .. 6.29 | definition | reviewed | One turn, the period of the angle wrapping |
| `UTL_FINITE_MAX` | `3.0e38f` | 3e+38 | azos_f32 | - | 1.0e38 .. 3.4e38 | definition | reviewed | Magnitude from which a value counts as not finite (fcs_finite) |
| `UTL_HALF` | `0.5f` |  | azos_f32 | - | 0.5 .. 0.5 | definition | reviewed | Weight of each of two values in their mean (the vote of two lanes, the collective servo position from the left and right servos) |

### params/fcs_vis.ini

Header `apps/fcs/include/fcs_vis_params.h`; domain airborne, DAL A; 57 parameters. Sensed obstacles in the lanes: checks of the vision computer's reports, their vote across the lanes, the persistence and plausibility a sensed obstacle needs before the flight management acts on it (fcs_vis.c).

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `FVS_TRK_MAX` | `16u` |  | azos_u32 | count | 8 .. 64 | design: sensed-obstacles.md | assumed | Vision identities followed at once |
| `FVS_BOX_MAX` | `8u` |  | azos_u32 | count | 1 .. 32 | design: sensed-obstacles.md | assumed | Sensed obstacles the lanes keep and put in the obstacle map |
| `FVS_FRESH_MS` | `150u` |  | azos_u32 | ms | 25 .. 1000 | design: sensed-obstacles.md | assumed | Time a lane offers its last accepted report to the vote after it arrived |
| `FVS_AGE_MAX_MS` | `400u` |  | azos_u32 | ms | 100 .. 2000 | design: sensed-obstacles.md | assumed | Report refused when its pictures were exposed longer ago than this when it was sent |
| `FVS_LINK_MS` | `500u` |  | azos_u32 | ms | 50 .. 5000 | design: sensed-obstacles.md | assumed | Own link without an accepted new report this long, once the vision computer has been heard: VIS LINK |
| `FVS_FAIL_MS` | `1000u` |  | azos_u32 | ms | 100 .. 10000 | design: sensed-obstacles.md | assumed | The stale-data timeout: no valid voted report of a new picture this long, once one has been seen (or the unit has talked for FVS_START_MS), sets VISION FAIL |
| `FVS_FAIL_OK_MS` | `300u` |  | azos_u32 | ms | 25 .. 1000 | design: sensed-obstacles.md | assumed | VISION FAIL ends only while valid reports of new pictures come at most this far apart |
| `FVS_FAIL_CLEAR_MS` | `2000u` |  | azos_u32 | ms | 0 .. 30000 | design: sensed-obstacles.md | assumed | and has done so for this long |
| `FVS_FAIL_MIN_ON_MS` | `5000u` |  | azos_u32 | ms | 0 .. 60000 | design: sensed-obstacles.md | assumed | VISION FAIL, once set, stays at least this long |
| `FVS_FAIL_MIN_OFF_MS` | `2000u` |  | azos_u32 | ms | 0 .. 60000 | design: sensed-obstacles.md | assumed | VISION FAIL, once ended, is not set again for at least this long |
| `FVS_START_MS` | `10000u` |  | azos_u32 | ms | 1000 .. 15000 | design: sensed-obstacles.md | assumed | A unit whose reports have never been valid this long after its first one has failed (VISION FAIL) |
| `FVS_VOTE_MS` | `1000u` |  | azos_u32 | ms | 100 .. 10000 | design: sensed-obstacles.md | assumed | Lanes offering reports without a majority this long: VIS VOTE |
| `FVS_CONFIRM_MS` | `300u` |  | azos_u32 | ms | 0 .. 5000 | design: sensed-obstacles.md | assumed | An identity must have been in the voted reports for this long before the lanes act on it |
| `FVS_CONFIRM_N` | `3u` |  | azos_u32 | count | 1 .. 255 | design: sensed-obstacles.md | assumed | and in at least this many of its pictures |
| `FVS_DROP_MS` | `1000u` |  | azos_u32 | ms | 100 .. 10000 | design: sensed-obstacles.md | assumed | An identity not yet acted on is forgotten when not seen for this long |
| `FVS_RESYNC_N` | `3u` |  | azos_u32 | frames | 2 .. 20 | design: sensed-obstacles.md | assumed | Good reports in a row, their message counters rising by exactly 1, that make a lane take up a new sequence of counters once it has accepted none for FVS_LINK_MS: the unit started again |
| `FVS_HOLD_MS` | `2000u` |  | azos_u32 | ms | 0 .. 60000 | design: sensed-obstacles.md | assumed | A refused report or obstacle keeps its maintenance fault this long; VIS LINK and VIS VOTE end only when their condition has been false this long |
| `FVS_PLACE_MAX_M` | `700.0f` |  | azos_f32 | m | 100 .. 5000 | design: sensed-obstacles.md | assumed | A sensed obstacle whose centre is farther from the aircraft is refused as implausible |
| `FVS_HALF_MIN_M` | `0.5f` |  | azos_f32 | m | 0 .. 10 | design: sensed-obstacles.md | assumed | Smallest half length or half width of a plausible sensed obstacle |
| `FVS_HALF_MAX_M` | `600.0f` |  | azos_f32 | m | 10 .. 1500 | design: sensed-obstacles.md | assumed | Largest half length or half width of a plausible sensed obstacle |
| `FVS_TOP_LOW_M` | `50.0f` |  | azos_f32 | m | 0 .. 1000 | design: sensed-obstacles.md | assumed | A sensed obstacle whose top is more than this below the ground under the aircraft is refused as implausible |
| `FVS_TOP_HIGH_M` | `1500.0f` |  | azos_f32 | m | 100 .. 10000 | design: sensed-obstacles.md | assumed | and whose top is more than this above it |
| `FVS_SEE_M` | `200.0f` |  | azos_f32 | m | 50 .. 700 | analysis: tests/eval/vis_eval.c (vision.md section 9.1) | assumed | Range within which the vision computer reports an obstacle in view in any weather and light it calls valid |
| `FVS_SEE_HALF_DEG` | `20.0f` |  | azos_f32 | deg | 1 .. 25 | design: sensed-obstacles.md | assumed | An obstacle counts as in view when its centre is within this angle of the heading |
| `FVS_SEE_LATE_MS` | `1500u` |  | azos_u32 | ms | 500 .. 10000 | design: sensed-obstacles.md | assumed | A first sighting is much nearer than expected when the obstacle had been in view within FVS_SEE_M for this long before it |
| `FVS_WAY_MS` | `250u` |  | azos_u32 | ms | 25 .. 1000 | design: sensed-obstacles.md | assumed | The aircraft's position and heading are recorded this often for the test |
| `FVS_WAY_N` | `((FVS_SEE_LATE_MS / FVS_WAY_MS) + 1u)` | 7 | azos_u32 | count | 2 .. 64 | design: sensed-obstacles.md | assumed | Records kept: the present one and those of the last FVS_SEE_LATE_MS |
| `FVS_PIC_MS` | `100u` |  | azos_u32 | ms | 25 .. 1000 | design: docs/design/vision.md | assumed | The vision computer's picture period: each more picture asked of an identity is this much more time |
| `FVS_CLOSE_STEP_M` | `70.0f` |  | azos_f32 | m | 1 .. 700 | analysis: tests/scenarios/test_vision_missions.c, tests/eval/vis_eval.c (sensed-obstacles.md section 4.1) | assumed | A first sighting much nearer than expected must be counted in one more picture, and wait FVS_PIC_MS more, for each this much its centre is inside FVS_SEE_M |
| `FVS_CLOSE_EXTRA_N` | `2u` |  | azos_u32 | count | 0 .. 10 | design: sensed-obstacles.md | assumed | Most pictures asked beyond FVS_CONFIRM_N |
| `FVS_CLOSE_CONF_ON` | `60u` |  | azos_u32 | % | 0 .. 100 | analysis: tests/scenarios/test_vision_missions.c, tests/eval/vis_eval.c (sensed-obstacles.md section 4.1) | assumed | An identity first sighted much nearer than expected is believed only on a report whose confidence is at least this |
| `FVS_CLOSE_CONF_OFF` | `50u` |  | azos_u32 | % | 0 .. 100 | design: sensed-obstacles.md | assumed | and its count starts again on a report whose confidence is below this; in between, the picture counts but does not make it believed |
| `FVS_GROW_TOL_M` | `3.0f` |  | azos_f32 | m | 0 .. 50 | design: sensed-obstacles.md | assumed | A kept obstacle's box grows to hold the newly reported box when that passes it by more than this |
| `FVS_OPEN_TOP_M` | `300.0f` |  | azos_f32 | m | 0 .. 2000 | design: sensed-obstacles.md | assumed | Added to the top of an obstacle whose top was not seen (above the picture) |
| `FVS_KEEP_M` | `2000.0f` |  | azos_f32 | m | 500 .. 20000 | design: sensed-obstacles.md | assumed | A kept sensed obstacle is forgotten once its centre is this far from the aircraft |
| `FVS_AHEAD_S` | `15.0f` |  | azos_f32 | s | 1 .. 120 | design: sensed-obstacles.md | assumed | OBSTACLE AHEAD: a kept obstacle within this time along the ground track |
| `FVS_AHEAD_D_M` | `15.0f` |  | azos_f32 | m | 0 .. 200 | design: sensed-obstacles.md | assumed | and passing closer than this beside its footprint |
| `FVS_AHEAD_H_M` | `15.0f` |  | azos_f32 | m | 0 .. 200 | design: sensed-obstacles.md | assumed | and with the aircraft lower than this above its top |
| `FVS_AHEAD_V` | `3.0f` |  | azos_f32 | m/s | 0 .. 20 | design: sensed-obstacles.md | assumed | Ground speed below which no obstacle counts as ahead |
| `FVS_AHEAD_HYST_M` | `5.0f` |  | azos_f32 | m | 0 .. 100 | design: sensed-obstacles.md | assumed | Once an obstacle is ahead, the test goes on with FVS_AHEAD_D_M and FVS_AHEAD_H_M this much larger |
| `FVS_AHEAD_HYST_S` | `2.0f` |  | azos_f32 | s | 0 .. 60 | design: sensed-obstacles.md | assumed | and with FVS_AHEAD_S this much longer |
| `FVS_AHEAD_V_HYST` | `1.0f` |  | azos_f32 | m/s | 0 .. 10 | design: sensed-obstacles.md | assumed | and with FVS_AHEAD_V this much lower |
| `FVS_AHEAD_HOLD_MS` | `3000u` |  | azos_u32 | ms | 0 .. 30000 | design: sensed-obstacles.md | assumed | OBSTACLE AHEAD ends only when its condition has been false this long |
| `FVS_AHEAD_MIN_ON_MS` | `5000u` |  | azos_u32 | ms | 0 .. 60000 | design: sensed-obstacles.md | assumed | OBSTACLE AHEAD, once set, stays at least this long |
| `FVS_AHEAD_MIN_OFF_MS` | `2000u` |  | azos_u32 | ms | 0 .. 60000 | design: sensed-obstacles.md | assumed | OBSTACLE AHEAD, once ended, is not set again for at least this long |
| `FVS_STOP_DECEL` | `1.5f` |  | azos_f32 | m/s^2 | 0.1 .. 5 | design: sensed-obstacles.md | assumed | Deceleration counted on to stop: that of the automatic hover the hold engages |
| `FVS_STOP_REACT_S` | `1.0f` |  | azos_f32 | s | 0 .. 10 | design: sensed-obstacles.md | assumed | Time from the hold to the deceleration counted on to stop |
| `FVS_STOP_BUF_M` | `30.0f` |  | azos_f32 | m | 0 .. 500 | design: sensed-obstacles.md | assumed | Added to the stopping distance: the hold starts while the obstacle's margin is farther than the stop plus this |
| `FVS_LOOK_M` | `3000.0f` |  | azos_f32 | m | 100 .. 20000 | design: sensed-obstacles.md | assumed | Distance along the path flown checked against the kept obstacles |
| `FVS_CLIP_MIN_M` | `1.0f` |  | azos_f32 | m | 0 .. 20 | design: sensed-obstacles.md | assumed | A path leg crosses an obstacle's margin when more than this of it lies inside |
| `FVS_MSG_TYPE` | `0x56u` | 86 | azos_u32 | - | 0 .. 255 | icd | assumed | Message type in byte 1: lane vision message (channel 2), ASCII 'V' |
| `FVS_MSG_OBST_BYTES` | `28u` |  | azos_u32 | bytes | 28 .. 28 | icd | assumed | One obstacle in the message: identity, confidence, flags, age (one byte each), latitude and longitude codes, half length, half width, heading and top |
| `FVS_MSG_FIXED` | `19u` |  | azos_u32 | bytes | 19 .. 19 | icd | assumed | Payload before and after the obstacles: offered (1), message counter (4), frame counter (4), exposure (4), status (1), obstacle count (1), kept set CRC (4) |
| `FVS_MSG_PAYLOAD` | `(FVS_MSG_FIXED + (HAL_VIS_OBST_MAX * FVS_MSG_OBST_BYTES))` | 243 | azos_u32 | bytes | (type) | icd | assumed | Payload of the vision message |
| `FVS_MSG_BYTES` | `(FCS_CCDL_HDR_BYTES + FVS_MSG_PAYLOAD + FCS_CCDL_CRC_BYTES)` | 255 | azos_u32 | bytes | (type) | icd | assumed | Whole vision message |
| `FVS_BOX_BYTES` | `26u` |  | azos_u32 | bytes | 26 .. 26 | design: sensed-obstacles.md | assumed | One kept obstacle serialised for the set CRC: latitude and longitude codes, half length, half width, heading, top, identity, open |
| `FVS_TLM_HOLD_MS` | `500u` |  | azos_u32 | ms | 25 .. 5000 | design: sensed-obstacles.md | assumed | Each kept obstacle is given in the telemetry for this long, in turn |

### params/fcs_vote.ini

Header `apps/fcs/include/fcs_vote_params.h`; domain airborne, DAL A; 44 parameters. Cross-lane voting and monitoring: sensor and input voting (fcs_vote.c), output voting, lane monitoring, engagement and equalisation (fcs_p0_io.c).

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `VOT_MEDIAN_VALUES` | `3u` |  | azos_u32 | count | 3 .. 3 | design: control-law-design.md 2.6 | reviewed | Used values voted by their median (mid-value select) |
| `VOT_MEAN_VALUES` | `(VOT_MEDIAN_VALUES - 1u)` | 2 | azos_u32 | count | 2 .. 2 | design: control-law-design.md 2.6 | reviewed | Used values voted by their mean (one lane of the triplex excluded) |
| `VOT_MONITOR_VALUES` | `VOT_MEDIAN_VALUES` | 3 | azos_u32 | count | 3 .. 3 | design: control-law-design.md 2.6 | reviewed | Used values needed to monitor a sensor group or input, that is to count a lane's miscompares with the vote |
| `VOT_GROUP_MAX` | `7u` |  | azos_u32 | count | 1 .. 255 | definition: fcs_vote.c k_groups | reviewed | Largest number of values in a sensor group (GNSS: seven) |
| `VOT_ENG_SW_ROUND` | `0.25f` |  | azos_f32 | - | 0 .. 0.5 | design: control-law-design.md 2.6 | reviewed | Added to the voted engine-switch position before it is truncated to a position |
| `VOT_BUTTON_BITS` | `16u` |  | azos_u32 | bits | 13 .. 32 | icd: hal.h HAL_BTN_\* | reviewed | Bits of the button word voted one by one (bit-wise majority) |
| `VOT_BUTTON_MASK` | `((1u << VOT_BUTTON_BITS) - 1u)` | 65535 | azos_u32 | - | (type) | icd: hal.h HAL_BTN_\* | reviewed | The voted bits of the button word |
| `VOT_SENSOR_PERSIST` | `FCS_FRAMES(100u)` | 16 | azos_u32 | frames | 1 .. 255 | design: control-law-design.md 2.6 | reviewed | Consecutive miscompare frames before a sensor, or a monitored input value, is latched failed (100 ms, 16 frames) |
| `VOT_DISCRETE_PERSIST` | `FCS_FRAMES(1000u)` | 160 | azos_u32 | frames | 1 .. 255 | design: control-law-design.md 2.6 | reviewed | Consecutive miscompare frames before a lane's discrete, engine switch or button word is latched failed (1 s, 160 frames) |
| `VOT_THR_RATE` | `0.06f` |  | azos_f32 | rad/s | 0 .. inf | design: control-law-design.md 2.6 | reviewed | Miscompare threshold of the IMU body rates p, q, r |
| `VOT_THR_ACCEL` | `2.0f` |  | azos_f32 | m/s^2 | 0 .. inf | design: control-law-design.md 2.6 | reviewed | Miscompare threshold of the IMU accelerations ax, ay, az |
| `VOT_THR_ATT` | `0.06f` |  | azos_f32 | rad | 0 .. inf | design: control-law-design.md 2.6 | reviewed | Miscompare threshold of the AHRS bank and pitch angles |
| `VOT_THR_HDG` | `0.10f` | 0.1 | azos_f32 | rad | 0 .. inf | design: control-law-design.md 2.6 | reviewed | Miscompare threshold of the AHRS heading (compared on the circle) |
| `VOT_THR_IAS` | `4.0f` |  | azos_f32 | m/s | 0 .. inf | design: control-law-design.md 2.6 | reviewed | Miscompare threshold of the indicated airspeed |
| `VOT_THR_BARO_ALT` | `20.0f` |  | azos_f32 | m | 0 .. inf | design: control-law-design.md 2.6 | reviewed | Miscompare threshold of the barometric altitude |
| `VOT_THR_BARO_RATE` | `2.5f` |  | azos_f32 | m/s | 0 .. inf | design: control-law-design.md 2.6 | reviewed | Miscompare threshold of the barometric vertical speed |
| `VOT_THR_RADALT` | `4.0f` |  | azos_f32 | m | 0 .. inf | design: control-law-design.md 2.6 | reviewed | Miscompare threshold of the radar-altimeter height near the ground (it grows with height by FCP_RADALT_THR_K) |
| `VOT_THR_GNSS_POS` | `20.0f` |  | azos_f32 | m | 0 .. inf | design: control-law-design.md 2.6 | reviewed | Miscompare threshold of the GNSS position north, east and altitude |
| `VOT_THR_GNSS_MVAR` | `0.01745329f` |  | azos_f32 | rad (1 deg) | 0 .. inf | design: control-law-design.md 2.6 | reviewed | Miscompare threshold of the GNSS magnetic variation |
| `VOT_THR_GNSS_VEL` | `1.5f` |  | azos_f32 | m/s | 0 .. inf | design: control-law-design.md 2.6 | reviewed | Miscompare threshold of the GNSS velocities north, east and down |
| `VOT_THR_INCEPT` | `0.08f` |  | azos_f32 | - | 0 .. 2 | design: control-law-design.md 2.6 | reviewed | Miscompare threshold of the inceptor positions (fraction of full travel) |
| `VOT_THR_NR` | `3.0f` |  | azos_f32 | % | 0 .. inf | design: control-law-design.md 2.6 | reviewed | Miscompare threshold of the rotor speed |
| `VOT_THR_N1` | `4.0f` |  | azos_f32 | % | 0 .. inf | design: control-law-design.md 2.6 | reviewed | Miscompare threshold of an engine's gas-generator speed N1 |
| `VOT_THR_TOT` | `40.0f` |  | azos_f32 | degC | 0 .. inf | design: control-law-design.md 2.6 | reviewed | Miscompare threshold of an engine's turbine outlet temperature |
| `VOT_THR_TORQUE` | `6.0f` |  | azos_f32 | % | 0 .. inf | design: control-law-design.md 2.6 | reviewed | Miscompare threshold of an engine's torque |
| `VOT_THR_OIL` | `1.5f` |  | azos_f32 | bar | 0 .. inf | design: control-law-design.md 2.6 | reviewed | Miscompare threshold of an engine's oil pressure |
| `VOT_THR_LVDT` | `0.08f` |  | azos_f32 | - | 0 .. 2 | design: control-law-design.md 2.6 | reviewed | Miscompare threshold of the servo positions (LVDTs, fraction of the -1 .. 1 travel) |
| `VOT_THR_HYD` | `20.0f` |  | azos_f32 | bar | 0 .. inf | design: control-law-design.md 2.6 | reviewed | Miscompare threshold of the hydraulic pressures |
| `VOT_THR_SEL_HDG` | `0.035f` |  | azos_f32 | rad | 0 .. inf | design: control-law-design.md 2.6 | reviewed | Miscompare threshold of the selected heading (2 deg) |
| `VOT_THR_SEL_ALT` | `5.0f` |  | azos_f32 | m | 0 .. inf | design: control-law-design.md 2.6 | reviewed | Miscompare threshold of the selected altitude |
| `VOT_THR_SEL_SPD` | `1.0f` |  | azos_f32 | m/s | 0 .. inf | design: control-law-design.md 2.6 | reviewed | Miscompare threshold of the selected speed |
| `VOT_THR_SEL_WP` | `5.0f` |  | azos_f32 | m | 0 .. inf | design: control-law-design.md 2.6 | reviewed | Miscompare threshold of the waypoint position north and east |
| `VOT_WOW_DEBOUNCE` | `FCS_FRAMES(50u)` | 8 | azos_u32 | frames | 1 .. 255 | design: docs/design/robustness.md section 6 | reviewed | Frames a new voted weight-on-wheels state must be steady before it is taken, both ways (50 ms) |
| `VOT_SWITCH_DEBOUNCE` | `FCS_FRAMES(50u)` | 8 | azos_u32 | frames | 1 .. 255 | design: docs/design/robustness.md section 6 | reviewed | Frames a new voted DIRECT LAW or maintenance switch state must be steady before it is taken, both ways (50 ms) |
| `VOT_ENG_SW_DEBOUNCE` | `FCS_FRAMES(100u)` | 16 | azos_u32 | frames | 1 .. 255 | design: docs/design/robustness.md section 6 | reviewed | Frames a new voted engine switch position must be steady before it is taken (100 ms) |
| `VOT_CCDL_STALE_LIMIT` | `FCS_FRAMES(30u)` | 5 | azos_u32 | frames | 1 .. 65535 | design: control-law-design.md 2.5 | reviewed | Consecutive stale frames before a CCDL link is declared down (30 ms, 5 frames) |
| `VOT_OUTPUT_THRESHOLD` | `0.06f` |  | azos_f32 | - | 0 .. 2 | design: control-law-design.md 3.9 | reviewed | Servo command difference from the vote that counts as a miscompare (fraction of the -1 .. 1 travel) |
| `VOT_OUTPUT_PERSIST` | `FCS_FRAMES(50u)` | 8 | azos_u32 | frames | 1 .. 255 | design: control-law-design.md 2.7 | reviewed | Consecutive miscompare frames before a lane puts another lane in its ballot, or counts its own fault (50 ms, 8 frames) |
| `VOT_COMPARE_MIN` | `2u` |  | azos_u32 | count | 2 .. 3 | design: control-law-design.md 2.7 | reviewed | Used commands needed to count output miscompares |
| `VOT_BALLOTS_OUT` | `(HAL_LANES - 1u)` | 2 | azos_u32 | count | 2 .. 2 | design: control-law-design.md 2.7 | reviewed | Ballots from fresh command messages that vote a lane out |
| `VOT_WRAP_THRESHOLD` | `0.05f` |  | azos_f32 | - | 0 .. 2 | design: control-law-design.md 2.7 | reviewed | Difference between the servo drive read back and the command sent that counts as a wrap-around fault (fraction of the -1 .. 1 travel) |
| `VOT_WRAP_PERSIST` | `FCS_FRAMES(30u)` | 5 | azos_u32 | frames | 1 .. 255 | design: control-law-design.md 2.7 | reviewed | Consecutive wrap-around fault frames before the lane counts its own fault and disengages (30 ms, 5 frames) |
| `VOT_REENGAGE_FRAMES` | `FCS_FRAMES(1000u)` | 160 | azos_u32 | frames | 1 .. 65535 | design: control-law-design.md 2.7 | reviewed | Frames of agreement with the vote needed to engage after a reset or start, while another lane is engaged (1 s, 160 frames) |
| `VOT_EQUALIZE_MIN` | `2u` |  | azos_u32 | count | 2 .. 3 | design: control-law-design.md 2.8 | reviewed | Used lanes needed to set the control-law integrators (and, while disengaged, the guidance states) to their vote |

### params/hal.ini

Header `hal/include/hal_params.h`; domain airborne, DAL A; 16 parameters. Dimensions of the hardware abstraction layer interface (hal.h): lanes, actuators, engines, hydraulic systems, fuel tanks, message and memory sizes.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `HAL_LANES` | `3u` |  | azos_u32 | count | 3 .. 3 | design: triplex flight control computer, HLR-FCS-002 (three lanes running the same software) | imported | Number of lanes of the flight control computer |
| `HAL_ACTS` | `4u` |  | azos_u32 | count | 4 .. 4 | design: three swashplate servos and one tail-rotor pitch servo (docs/design/actuators-mce.md) | imported | Number of flight-control servo actuators (HAL_ACT_\*) |
| `HAL_ENGINES` | `2u` |  | azos_u32 | count | 2 .. 2 | design: twin turboshaft helicopter (docs/design/control-law-design.md, engine control) | imported | Number of engines |
| `HAL_ECU_CHANNELS` | `2u` |  | azos_u32 | count | 2 .. 2 | design: docs/design/engine-control-units.md section 2 | reviewed | Channels of each engine control unit (A, B) |
| `HAL_HYD` | `2u` |  | azos_u32 | count | 2 .. 2 | design: tandem servo rams on hydraulic systems 1 and 2 (docs/design/actuators-mce.md section 1) | imported | Number of hydraulic systems |
| `HAL_FUEL_TANKS` | `3u` |  | azos_u32 | count | 3 .. 3 | design: fuel system of hal_fuel_t (one main tank, a supply tank for each engine) | imported | Number of fuel tanks: the main tank and one supply tank per engine (HAL_TANK_\*) |
| `HAL_NVM_SIZE` | `8192u` |  | azos_u32 | bytes | 1024 .. 65536 | icd: FRAM 8 KiB at I2C address 0x50 (docs/icd/avionics-buses.md section 6), HLR-HAL-007 | imported | Bytes of non-volatile memory available to the application |
| `HAL_CCDL_MAX` | `256u` |  | azos_u32 | bytes | 1 .. 1024 | icd: information field of 1 to 256 bytes of the CCDL HDLC frame (docs/icd/avionics-buses.md section 4), HLR-HAL-006 | imported | Largest cross-channel data link message |
| `HAL_CCDL_CHANNELS` | `3u` |  | azos_u32 | count | 3 .. 3 | icd: channel byte of the CCDL HDLC frame, 0 sensors, 1 commands and 2 vision (docs/icd/avionics-buses.md section 4), HLR-HAL-006, HLR-FCS-301 | imported | Number of cross-channel data link channels |
| `HAL_BUS_MAX` | `1024u` |  | azos_u32 | bytes | 1 .. 65535 | design: largest telemetry block of the flight software, HLR-HAL-007 | imported | Largest data-bus (telemetry) message |
| `HAL_MAINT_MAX` | `96u` |  | azos_u32 | bytes | 2 .. 255 | design: maintenance port text line, HLR-HAL-007 | imported | Largest maintenance-port message (text line, terminating NUL included) |
| `HAL_ROUTE_MAX` | `16u` |  | azos_u32 | count | 2 .. 255 | icd: size of the route register; a route header with more waypoints is fault 0x0210 (docs/icd/avionics-buses.md section 3, route segments), HLR-HAL-065 | imported | Largest number of waypoints in a flight-management route |
| `HAL_ROUTE_MSA_NONE` | `AZOS_S32_MIN` |  | azos_s32 | cm | -2147483648 .. -2147483648 | icd: docs/icd/avionics-buses.md section 3, route segments | reviewed | Minimum safe altitude of a waypoint's leg when the loader declares none (hal_wpt_t::msa_cm) |
| `HAL_OBST_MAX` | `32u` |  | azos_u32 | count | 1 .. 255 | icd: obstacle segments, a header with more obstacles is fault 0x0212 (docs/icd/avionics-buses.md section 3), HLR-HAL-068 | reviewed | Largest number of obstacles in an obstacle list from the mission data loader |
| `HAL_WORD_PAD_BYTES` | `3u` |  | azos_u32 | bytes | 3 .. 3 | definition: a 4-byte word less the one byte it pads | imported | Padding after a single byte that ends a 32-bit word (hal_wpt_t, hal_route_t, hal_obstacles_t) |
| `HAL_OBST_PAD_BYTES` | `2u` |  | azos_u32 | bytes | 2 .. 2 | definition: a 4-byte word less the two bytes it pads | reviewed | Padding after the two bytes (kind, group) that start an obstacle (hal_obst_t) |

### params/hal_bus.ini

Header `hal/drivers/bus_params.h`; domain airborne, DAL A; 590 parameters. Parameters of the avionics data buses: protocol formats, the message catalogue of the interface control document (docs/icd/avionics-buses.md), scalings, rates, timeouts, device registers, continuous built-in test limits and the HAL bus fault codes.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `BP_BITS_PER_BYTE` | `8u` |  | azos_u32 | - | (type) | definition | imported | Bits in a byte |
| `BP_BYTE_MASK` | `0xFFu` | 255 | azos_u32 | mask | (type) | definition: the eight bits of a byte | imported | Mask of the low byte |
| `BP_BYTE_MSB` | `0x80u` | 128 | azos_u32 | count | (type) | definition: bit 7, the most significant bit of a byte | imported | Most significant bit of a byte |
| `BP_BYTE1` | `1u` |  | azos_u32 | - | (type) | definition: offset of the second byte of a field | imported | Offset of the second byte of a multi-byte field |
| `BP_BYTE2` | `2u` |  | azos_u32 | - | (type) | definition: offset of the third byte of a field | imported | Offset of the third byte of a multi-byte field |
| `BP_NIBBLE_MASK` | `0x0Fu` | 15 | azos_u32 | mask | (type) | definition: the four bits of a nibble | imported | Mask of the low nibble |
| `BP_NIBBLE_BITS` | `4u` |  | azos_u32 | bits | (type) | definition | imported | Bits in a nibble |
| `BP_WORD16_BITS` | `16u` |  | azos_u32 | bits | (type) | definition | imported | Bits in a 16-bit word |
| `BP_WORD32_BITS` | `32u` |  | azos_u32 | bits | (type) | definition | imported | Bits in a 32-bit word |
| `BP_US_PER_SEC` | `1000000u` |  | azos_u32 | ? | (type) | definition: SI prefix micro | imported | Microseconds per second |
| `BP_PCT_U` | `100u` |  | azos_u32 | ? | (type) | definition: per cent | imported | Percent per unit |
| `BP_COUNT_MAX` | `255u` |  | azos_u32 | - | (type) | definition: largest value of an 8-bit unsigned counter | imported | Saturation of 8-bit counters |
| `BP_PCT` | `100.0f` |  | azos_f32 | % | any | definition | imported | Percent per unit |
| `BP_FT_TO_M` | `0.3048f` |  | azos_f32 | ? | any | definition: international foot (1959), exactly 0.3048 m | imported | Metres per foot |
| `BP_KT_TO_MPS` | `0.514444444f` | 0.5144445 | azos_f32 | ? | any | definition: knot: one international nautical mile (1852 m) per hour | imported | Metres per second per knot |
| `BP_FPM_TO_MPS` | `0.00508f` |  | azos_f32 | ? | any | definition: 0.3048 m per 60 s | imported | Metres per second per foot per minute |
| `BP_TWO_PI_F` | `6.28318531f` | 6.283185 | azos_f32 | rad | any | definition | imported | Two pi |
| `BP_DEG_TO_RAD` | `0.0174532925f` | 0.01745329 | azos_f32 | ? | any | definition: pi / 180 | imported | Radians per degree |
| `BP_G_MPS2` | `9.80665f` |  | azos_f32 | m/s^2 per g | any | standard: standard acceleration of gravity, 3rd CGPM (1901), ISO 80000-3 | imported | Standard gravity |
| `BP_HALF` | `0.5f` |  | azos_f32 | ? | any | definition: one half (rounding to nearest) | imported | One half |
| `BP_TENTHS` | `10.0f` |  | azos_f32 | ? | any | definition: tenths per unit | imported | Tenths per unit |
| `BP_CRC8_POLY` | `0x1Du` | 29 | azos_u32 | ? | (type) | standard: CRC catalogue CRC-8/SAE-J1850 (poly 0x1D, init 0xFF, xorout 0xFF); icd: docs/icd/avionics-buses.md section 3, payload and end-to-end protection | imported | CRC-8/SAE-J1850 polynomial x^8+x^4+x^3+x^2+1 |
| `BP_CRC8_INIT` | `0xFFu` | 255 | azos_u32 | - | (type) | standard: CRC-8/SAE-J1850 initial register | imported | CRC-8/SAE-J1850 initial register |
| `BP_CRC8_XOROUT` | `0xFFu` | 255 | azos_u32 | ? | (type) | standard: CRC catalogue CRC-8/SAE-J1850 (xorout 0xFF); icd: docs/icd/avionics-buses.md section 3, payload and end-to-end protection | imported | CRC-8/SAE-J1850 final XOR |
| `BP_CRC15_POLY` | `0x4599u` | 17817 | azos_u32 | ? | (type) | standard: Bosch CAN Specification 2.0 part B and ISO 11898-1, CRC field (generator x^15+x^14+x^10+x^8+x^7+x^4+x^3+1) | imported | CRC-15/CAN polynomial x^15+x^14+x^10+x^8+x^7+x^4+x^3+1 |
| `BP_CRC15_MASK` | `0x7FFFu` | 32767 | azos_u32 | mask | (type) | standard: Bosch CAN Specification 2.0 part B and ISO 11898-1, 15-bit CRC sequence | imported | CRC-15 register mask |
| `BP_CRC15_TOP` | `14u` |  | azos_u32 | - | (type) | standard: Bosch CAN Specification 2.0 part B and ISO 11898-1, 15-bit CRC register (top bit 14) | imported | CRC-15 register top bit position |
| `BP_CRC16_POLY` | `0x1021u` | 4129 | azos_u32 | ? | (type) | standard: CRC catalogue CRC-16/IBM-3740 (CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, check 0x29B1); icd: docs/icd/avionics-buses.md section 5 | imported | CRC-16/CCITT polynomial x^16+x^12+x^5+1 |
| `BP_CRC16_INIT` | `0xFFFFu` | 65535 | azos_u32 | - | (type) | standard: CRC catalogue CRC-16/IBM-3740 (CRC-16/CCITT-FALSE: init 0xFFFF); icd: docs/icd/avionics-buses.md section 5 | imported | CRC-16/CCITT-FALSE initial register |
| `BP_CRC16_TOP` | `0x8000u` | 32768 | azos_u32 | - | (type) | definition: bit 15, the top bit of a 16-bit CRC register | imported | CRC-16 register top bit |
| `BP_A429_LABEL_MASK` | `0xFFu` | 255 | azos_u32 | bit-reversed | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | Bits 0-7: label |
| `BP_A429_SDI_SHIFT` | `8u` |  | azos_u32 | bit | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | Bits 8-9: SDI |
| `BP_A429_SDI_MASK` | `3u` |  | azos_u32 | mask | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | SDI field mask |
| `BP_A429_DATA_MASK` | `0x1FFFFF00u` | 536870656 | azos_u32 | mask | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | Bits 8-28: SDI and data |
| `BP_A429_SSM_SHIFT` | `29u` |  | azos_u32 | bit | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | Bits 29-30: SSM |
| `BP_A429_SSM_MASK` | `3u` |  | azos_u32 | mask | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | SSM field mask |
| `BP_A429_PARITY` | `0x80000000u` | 2147483648 | azos_u32 | - | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | Bit 31: parity, set for odd parity |
| `BP_A429_SIGN_BIT` | `28u` |  | azos_u32 | - | (type) | standard: ARINC bit 29 | imported | BNR sign bit |
| `BP_A429_SIG_MAX` | `20u` |  | azos_u32 | - | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | Largest BNR significant bits |
| `BP_A429_DIS_LSB` | `10u` |  | azos_u32 | - | (type) | standard: ARINC bit 11 | imported | Discrete words: first data bit |
| `BP_A429_BCD_MSD_SHIFT` | `26u` |  | azos_u32 | bit | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | BCD digit 0 (most significant, 3 bits) at bits 26-28 |
| `BP_A429_BCD_MSD_MASK` | `7u` |  | azos_u32 | mask | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | BCD digit 0 mask |
| `BP_A429_BCD_DIGIT_MASK` | `15u` |  | azos_u32 | mask | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | BCD digit 1-4 mask |
| `BP_A429_BCD_MAX_DIGIT` | `9u` |  | azos_u32 | ? | (type) | definition: binary-coded decimal digit 0-9; icd: docs/icd/avionics-buses.md section 2, receive validation | imported | Largest valid BCD digit |
| `BP_A429_BCD_DIGITS` | `5u` |  | azos_u32 | count | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | Largest number of BCD digits |
| `BP_A429_WORD_BITS` | `36u` |  | azos_u32 | bits | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | Bit times per word on the bus: 32 bits and a 4-bit gap |
| `BP_A429_SSM_FW` | `0u` |  | azos_u32 | - | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | BNR SSM failure warning |
| `BP_A429_SSM_NCD` | `1u` |  | azos_u32 | - | (type) | analysis: BNR SSM no computed data | imported | BNR SSM no computed data |
| `BP_A429_SSM_FT` | `2u` |  | azos_u32 | - | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | BNR SSM functional test |
| `BP_A429_SSM_NO` | `3u` |  | azos_u32 | - | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | BNR SSM normal operation |
| `BP_A429_DIS_NO` | `0u` |  | azos_u32 | - | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | Discrete and BCD SSM: normal |
| `BP_A429_DIS_FT` | `2u` |  | azos_u32 | - | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | Discrete and BCD SSM: functional test |
| `BP_A429_DIS_FW` | `3u` |  | azos_u32 | - | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | Discrete SSM: failure warning |
| `BP_A429_BCD_PLUS` | `0u` |  | azos_u32 | - | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | BCD SSM: plus, north, east, right, to, above |
| `BP_A429_BCD_MINUS` | `3u` |  | azos_u32 | - | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | BCD SSM: minus, south, west, left, from, below |
| `BP_A429_FMT_BNR` | `0u` |  | azos_u32 | - | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | Catalogue format: binary |
| `BP_A429_FMT_BCD` | `1u` |  | azos_u32 | - | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | Catalogue format: binary-coded decimal |
| `BP_A429_FMT_DIS` | `2u` |  | azos_u32 | - | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | Catalogue format: discrete bits |
| `BP_A429_FMT_FINE` | `3u` |  | azos_u32 | - | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | Catalogue format: fine part of a position |
| `BP_A429_LABEL_FAULT` | `0200u` | 128 | azos_u32 | - | (type) | standard: ARINC 429 word format (integer bit = ARINC bit - 1) | imported | Label corruption used by fault injection |
| `BP_CAN_DATA_MAX` | `8u` |  | azos_u32 | bytes | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | Largest data length of a classic CAN frame |
| `BP_CAN_BITS_MAX` | `160u` |  | azos_u32 | - | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | Bit buffer for one frame stream |
| `BP_CAN_IFS_BITS` | `3u` |  | azos_u32 | bit times | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | Intermission between frames |
| `BP_CAN_STUFF_RUN` | `5u` |  | azos_u32 | - | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | Equal bits after which a stuff bit is inserted |
| `BP_CAN_ID_A_BITS` | `11u` |  | azos_u32 | bits | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | Base identifier bits |
| `BP_CAN_ID_B_BITS` | `18u` |  | azos_u32 | bits | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | Identifier extension bits |
| `BP_CAN_DLC_BITS` | `4u` |  | azos_u32 | bits | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | Data length code bits |
| `BP_CAN_CRC_BITS` | `15u` |  | azos_u32 | bits | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | CRC sequence bits |
| `BP_CAN_TAIL_BITS` | `10u` |  | azos_u32 | bits | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | CRC delimiter, ACK slot, ACK delimiter and 7 end-of-frame bits |
| `BP_CAN_RAW_MAX` | `118u` |  | azos_u32 | - | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | Unstuffed bits SOF..CRC, extended frame with 8 bytes |
| `BP_CAN_IDX_RTR_STD` | `12u` |  | azos_u32 | - | (type) | standard: Unstuffed index of RTR, standard frame | imported | Unstuffed index of RTR, standard frame |
| `BP_CAN_IDX_IDE` | `13u` |  | azos_u32 | - | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | Unstuffed index of IDE |
| `BP_CAN_IDX_ID_B` | `14u` |  | azos_u32 | - | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | Unstuffed index of the identifier extension |
| `BP_CAN_IDX_RTR_EXT` | `32u` |  | azos_u32 | - | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | Unstuffed index of RTR, extended frame |
| `BP_CAN_IDX_DLC_STD` | `15u` |  | azos_u32 | - | (type) | standard: Unstuffed index of the DLC, standard frame | imported | Unstuffed index of the DLC, standard frame |
| `BP_CAN_IDX_DLC_EXT` | `35u` |  | azos_u32 | - | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | Unstuffed index of the DLC, extended frame |
| `BP_CAN_TO_IDE` | `14u` |  | azos_u32 | - | (type) | definition | imported | Unstuffed bits up to and including IDE |
| `BP_CAN_TO_DLC_STD` | `19u` |  | azos_u32 | - | (type) | definition | imported | Unstuffed bits up to the end of the DLC, standard frame |
| `BP_CAN_TO_DLC_EXT` | `39u` |  | azos_u32 | - | (type) | definition | imported | Unstuffed bits up to the end of the DLC, extended frame |
| `BP_CAN_STUFFABLE_STD` | `34u` |  | azos_u32 | - | (type) | standard: Stuffable bits besides data, standard frame | imported | Stuffable bits besides data, standard frame |
| `BP_CAN_STUFFABLE_EXT` | `54u` |  | azos_u32 | - | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | Stuffable bits besides data, extended frame |
| `BP_CAN_STUFF_DIV` | `4u` |  | azos_u32 | - | (type) | analysis: Worst case: one stuff bit per 4 bits after the first | imported | Worst case: one stuff bit per 4 bits after the first |
| `BP_CAN_SRR_IDE` | `3u` |  | azos_u32 | ? | (type) | standard: Bosch CAN Specification 2.0 part B, extended frame (SRR and IDE recessive) | imported | SRR and IDE of an extended frame |
| `BP_CAN_SRR_IDE_BITS` | `2u` |  | azos_u32 | bits | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | Bits of SRR and IDE |
| `BP_CAN_CTRL_BITS` | `3u` |  | azos_u32 | bits | (type) | standard | imported | RTR, r1, r0 (extended) or RTR, IDE, r0 (standard), all dominant |
| `BP_CAN_ACK_DELIM` | `2u` |  | azos_u32 | - | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | Index of the ACK delimiter after the CRC sequence |
| `BP_A825_LCC_SHIFT` | `26u` |  | azos_u32 | bit | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | LCC: bits 26-28 |
| `BP_A825_LCC_MASK` | `7u` |  | azos_u32 | mask | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | LCC mask |
| `BP_A825_FID_SHIFT` | `19u` |  | azos_u32 | bit | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | FID: bits 19-25 |
| `BP_A825_FID_MASK` | `0x7Fu` | 127 | azos_u32 | mask | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | FID mask |
| `BP_A825_LCL_SHIFT` | `17u` |  | azos_u32 | bit | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | LCL: bit 17 |
| `BP_A825_PVT_SHIFT` | `16u` |  | azos_u32 | bit | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | PVT: bit 16 |
| `BP_A825_DOC_SHIFT` | `2u` |  | azos_u32 | bit | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | DOC: bits 2-15 |
| `BP_A825_DOC_MASK` | `0x3FFFu` | 16383 | azos_u32 | mask | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | DOC mask |
| `BP_A825_RCI_MASK` | `3u` |  | azos_u32 | mask | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | RCI: bits 0-1 |
| `BP_A825_LCC_EEC` | `0u` |  | azos_u32 | - | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | Logical channel: exception event |
| `BP_A825_LCC_NOC` | `2u` |  | azos_u32 | - | (type) | standard: CAN 2.0B frame format and ARINC 825 identifier | imported | Logical channel: normal operation |
| `BP_E2E_CRC_BYTE` | `0u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 3, payload and end-to-end protection (byte 0 CRC-8) | imported | Payload byte holding the CRC-8 |
| `BP_E2E_CTR_BYTE` | `1u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 3, payload and end-to-end protection (byte 1 counter and flags) | imported | Payload byte holding the counter (low nibble) and flags |
| `BP_E2E_DATA_BYTE` | `2u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 3, payload and end-to-end protection (fields from byte 2) | imported | First data byte |
| `BP_E2E_MIN_LEN` | `2u` |  | azos_u32 | bytes | (type) | icd: docs/icd/avionics-buses.md section 3, payload and end-to-end protection (bytes 0-1 always present) | imported | Shortest protected payload |
| `BP_E2E_ID_BYTES` | `2u` |  | azos_u32 | bytes | (type) | icd: docs/icd/avionics-buses.md section 3, payload and end-to-end protection (16-bit data ID, low byte first) | imported | Data ID bytes covered by the CRC |
| `BP_E2E_COUNTER_MAX` | `14u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 3, payload and end-to-end protection (counter 0..14) | imported | Counter range 0..14 |
| `BP_E2E_COUNTER_MOD` | `15u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 3, payload and end-to-end protection (counter 0..14, 15 never sent) | imported | Counter modulus |
| `BP_E2E_FLAGS_MASK` | `0xF0u` | 240 | azos_u32 | mask | (type) | icd: docs/icd/avionics-buses.md section 3, payload and end-to-end protection (flags in bits 4-7) | imported | Message flags in the high nibble of byte 1 |
| `BP_E2E_MAX_DELTA` | `2u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 3, payload and end-to-end protection (jump of more than 2 rejected) | imported | Largest accepted counter jump |
| `BP_E2E_ID_RCI_SHIFT` | `14u` |  | azos_u32 | bit | (type) | icd: docs/icd/avionics-buses.md section 3, payload and end-to-end protection (data ID DOC \| RCI &lt;&lt; 14) | imported | Data ID = DOC \| RCI &lt;&lt; 14 |
| `BP_HDLC_FLAG` | `0x7Eu` | 126 | azos_u32 | - | (type) | standard: RFC 1662 section 4.2 and ISO/IEC 13239 (flag sequence); icd: docs/icd/avionics-buses.md section 4, HDLC frame | imported | Frame delimiter |
| `BP_HDLC_ESC` | `0x7Du` | 125 | azos_u32 | ? | (type) | standard: RFC 1662 section 4.2 (control escape); icd: docs/icd/avionics-buses.md section 4, HDLC frame | imported | Control escape |
| `BP_HDLC_XOR` | `0x20u` | 32 | azos_u32 | - | (type) | standard: RFC 1662 section 4.2 (escaped octet XOR 0x20); icd: docs/icd/avionics-buses.md section 4, HDLC frame | imported | An escaped byte is XORed with this value |
| `BP_HDLC_CTRL_UI` | `0x03u` | 3 | azos_u32 | ? | (type) | standard: ISO/IEC 13239 unnumbered information command, P/F 0; icd: docs/icd/avionics-buses.md section 4, HDLC frame | imported | Control field: unnumbered information frame |
| `BP_HDLC_ADDR_BASE` | `0xA0u` | 160 | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 4, HDLC frame (address 0xA0 + sending lane) | imported | Address field: 0xA0 + sending lane |
| `BP_HDLC_HDR` | `3u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 4, HDLC frame (address, control, channel) | imported | Address, control and channel bytes |
| `BP_HDLC_IDX_ADDR` | `0u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 4, HDLC frame (field order) | imported | Index of the address byte |
| `BP_HDLC_IDX_CTRL` | `1u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 4, HDLC frame (field order) | imported | Index of the control byte |
| `BP_HDLC_IDX_CH` | `2u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 4, HDLC frame (field order) | imported | Index of the channel byte |
| `BP_HDLC_FCS` | `4u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 4, HDLC frame (FCS: CRC-32, least significant byte first) | imported | Frame check sequence: CRC-32, least significant byte first |
| `BP_HDLC_INFO_MAX` | `256u` |  | azos_u32 | bytes | (type) | icd: docs/icd/avionics-buses.md section 4, HDLC frame (information 1-256 bytes) | imported | Largest message (HAL_CCDL_MAX) |
| `BP_HDLC_RAW_MAX` | `263u` |  | azos_u32 | bytes | (type) | icd: docs/icd/avionics-buses.md section 4, HDLC frame (3 header, 256 information and 4 FCS bytes) | imported | Unstuffed frame: header, message and FCS |
| `BP_HDLC_WIRE_MAX` | `528u` |  | azos_u32 | bytes | (type) | icd: docs/icd/avionics-buses.md section 4, HDLC frame (263 bytes, each stuffed to 2, and 2 flags) | imported | Stuffed frame with two flags |
| `BP_HDLC_FLAGS` | `2u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 4, HDLC frame (opening and closing flag) | imported | Flags per frame |
| `BP_HDLC_STUFF_MAX` | `2u` |  | azos_u32 | - | (type) | standard: RFC 1662 section 4.2 (an escaped octet is sent as two) | imported | Wire bytes per frame byte at worst |
| `BP_A429_HS_BPS` | `100000u` |  | azos_u32 | bit/s | (type) | standard: ARINC 429 high speed, bit/s | imported | ARINC 429 high speed |
| `BP_A429_LS_BPS` | `12500u` |  | azos_u32 | bit/s | (type) | standard: ARINC 429 low speed, bit/s | imported | ARINC 429 low speed |
| `BP_CAN_A_BPS` | `1000000u` |  | azos_u32 | bit/s | (type) | icd: docs/icd/avionics-buses.md section 1 and 3 (CAN-A 1 Mbit/s) | imported | Lane actuator bus CAN-A (MCE channels only) |
| `BP_CAN_B_BPS` | `500000u` |  | azos_u32 | bit/s | (type) | icd: docs/icd/avionics-buses.md section 1 and 3 (CAN-B 500 kbit/s) | imported | Lane engine and airframe bus CAN-B (EIU, DMU, FQU, MDL) |
| `BP_CAN_E_BPS` | `500000u` |  | azos_u32 | bit/s | 125000 .. 1000000 | icd: docs/icd/engine-bus.md section 1 | reviewed | Lane engine bus CAN-E (the four engine control unit channels) |
| `BP_CCDL_BPS` | `10000000u` |  | azos_u32 | bit/s | (type) | icd: docs/icd/avionics-buses.md section 1 and 4 (RS-422 10 Mbit/s) | imported | CCDL RS-422 link |
| `BP_CCDL_BITS_PER_BYTE` | `10u` |  | azos_u32 | - | (type) | definition | imported | UART 8N1: start, 8 data, stop |
| `BP_SPI_IMU_HZ` | `2000000u` |  | azos_u32 | Hz | (type) | icd: docs/icd/avionics-buses.md section 5 (IMU SPI 2 MHz) | imported | IMU SPI clock in burst mode |
| `BP_SPI_AIN_HZ` | `8000000u` |  | azos_u32 | Hz | (type) | icd: docs/icd/avionics-buses.md section 5 (ADC SPI 8 MHz) | imported | Analogue-input ADC SPI clock |
| `BP_SPI_MAG_HZ` | `1000000u` |  | azos_u32 | Hz | (type) | icd: docs/icd/avionics-buses.md section 5 (magnetometer SPI 1 MHz) | imported | Magnetometer SPI clock |
| `BP_I2C_HZ` | `400000u` |  | azos_u32 | Hz | (type) | standard: NXP UM10204 I2C-bus specification, fast mode; icd: docs/icd/avionics-buses.md section 6 | imported | Board I2C clock (fast mode) |
| `BP_I2C_BITS_PER_BYTE` | `9u` |  | azos_u32 | - | (type) | definition | imported | I2C: 8 data bits and the acknowledge bit |
| `BP_I2C_FRAME_BITS` | `2u` |  | azos_u32 | bits | (type) | standard: NXP UM10204 I2C-bus specification (START and STOP conditions) | imported | I2C: START and STOP conditions |
| `BP_CCDL_PERIOD_US` | `6250u` |  | azos_u32 | us | (type) | icd: docs/icd/avionics-buses.md section 2 and 4 (one message per channel each 160 Hz minor frame) | imported | Each lane sends its sensor and command messages once per minor frame |
| `BP_BUS_LOAD_MAX_PCT` | `50u` |  | azos_u32 | % | (type) | design: Design limit of the worst-case load of every bus and link, % | imported | Design limit of the worst-case load of every bus and link |
| `BP_A429_CH_AHRS` | `0u` |  | azos_u32 | - | (type) | icd: avionics-buses.md section 1 (bus load table: AHRS on receiver 0) | reviewed | Receiver 0: AHRS, high speed |
| `BP_A429_CH_ADC` | `1u` |  | azos_u32 | - | (type) | icd: avionics-buses.md section 1 (bus load table: ADC on receiver 1) | reviewed | Receiver 1: air data computer, high speed |
| `BP_A429_CH_RA` | `2u` |  | azos_u32 | - | (type) | icd: avionics-buses.md section 1 (bus load table: RA on receiver 2) | reviewed | Receiver 2: radar altimeter, low speed |
| `BP_A429_CH_GNSS` | `3u` |  | azos_u32 | - | (type) | icd: avionics-buses.md section 1 (bus load table: GNSS on receiver 3) | reviewed | Receiver 3: GNSS receiver, high speed |
| `BP_A429_CH_WRAP` | `4u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 1 (wrap-around receiver 4) | imported | Receiver 4: wrap-around of the lane's own transmitter |
| `BP_A429_RX_CH` | `5u` |  | azos_u32 | count | (type) | icd: avionics-buses.md section 1 (receivers 0 to 3, and the transmitter looped to receiver 4) | reviewed | Receivers per lane |
| `BP_A429_FIFO` | `32u` |  | azos_u32 | words | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Receive FIFO per receiver |
| `BP_A429_TX_FIFO` | `8u` |  | azos_u32 | words | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Transmit FIFO |
| `BP_A429_SDI_BASE` | `1u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 2, word format (SDI: lane A 1, B 2, C 3) | imported | SDI of lane A's LRU (installation 1); lane B 2, lane C 3 |
| `BP_L_PITCH` | `0324u` | 212 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 2, label catalogue (ARINC 429 label 324, pitch angle) | imported | Pitch angle, BNR, deg, + nose up |
| `BP_L_ROLL` | `0325u` | 213 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 2, label catalogue (ARINC 429 label 325, roll angle) | imported | Roll angle, BNR, deg, + right wing down |
| `BP_L_THDG` | `0314u` | 204 | azos_u32 | -180..180 | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | True heading, BNR, deg |
| `BP_ATT_SIG` | `14u` |  | azos_u32 | - | (type) | definition | imported | Pitch and roll significant bits |
| `BP_ATT_RES` | `0.010986328f` | 0.01098633 | azos_f32 | deg (180 / 2^14) | any | definition | imported | Pitch and roll resolution |
| `BP_HDG_SIG` | `15u` |  | azos_u32 | - | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Heading significant bits |
| `BP_HDG_RES` | `0.005493164f` |  | azos_f32 | deg (180 / 2^15) | any | standard: ARINC 429 receivers and transmitter of a lane | imported | Heading resolution |
| `BP_ATT_PERIOD_US` | `10000u` |  | azos_u32 | us (100 Hz) | (type) | definition | imported | Pitch and roll transmit interval |
| `BP_HDG_PERIOD_US` | `20000u` |  | azos_u32 | us (50 Hz) | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Heading transmit interval |
| `BP_L_PALT` | `0203u` | 131 | azos_u32 | ft | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Pressure altitude, BNR |
| `BP_L_CAS` | `0206u` | 134 | azos_u32 | kt | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Computed airspeed, BNR |
| `BP_L_ALT_RATE` | `0212u` | 138 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 2, label catalogue (ARINC 429 label 212, altitude rate) | imported | Altitude rate, BNR, ft/min, + up |
| `BP_PALT_SIG` | `17u` |  | azos_u32 | - | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Pressure altitude significant bits |
| `BP_PALT_RES` | `1.0f` |  | azos_f32 | ft | any | standard: ARINC 429 receivers and transmitter of a lane | imported | Pressure altitude resolution |
| `BP_CAS_SIG` | `14u` |  | azos_u32 | - | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Computed airspeed significant bits |
| `BP_CAS_RES` | `0.0625f` |  | azos_f32 | kt | any | standard: ARINC 429 receivers and transmitter of a lane | imported | Computed airspeed resolution |
| `BP_ALTR_SIG` | `11u` |  | azos_u32 | - | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Altitude rate significant bits |
| `BP_ALTR_RES` | `16.0f` |  | azos_f32 | ft/min | any | standard: ARINC 429 receivers and transmitter of a lane | imported | Altitude rate resolution |
| `BP_ADC_PERIOD_US` | `20000u` |  | azos_u32 | us (50 Hz) | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Computed air data interval |
| `BP_L_PT` | `0242u` | 162 | azos_u32 | hPa | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Total (pitot) pressure, BNR |
| `BP_L_PS` | `0246u` | 166 | azos_u32 | hPa | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Static pressure, uncorrected, BNR |
| `BP_L_TAT` | `0211u` | 137 | azos_u32 | deg C | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Total air temperature, BNR |
| `BP_L_PITOT_HEAT` | `0263u` | 179 | azos_u32 | A | (type) | definition | imported | Pitot probe heater current, BNR |
| `BP_L_TAT_HEAT` | `0264u` | 180 | azos_u32 | A | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Air temperature probe heater current, BNR |
| `BP_PRESS_SIG` | `20u` |  | azos_u32 | - | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Pressure significant bits |
| `BP_PRESS_RES` | `0.001953125f` |  | azos_f32 | hPa | any | standard: ARINC 429 receivers and transmitter of a lane | imported | Pressure resolution |
| `BP_TEMP_SIG` | `11u` |  | azos_u32 | - | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Air temperature significant bits |
| `BP_TEMP_RES` | `0.25f` |  | azos_f32 | deg C | any | standard: ARINC 429 receivers and transmitter of a lane | imported | Air temperature resolution |
| `BP_HEAT_SIG` | `12u` |  | azos_u32 | - | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Heater current significant bits |
| `BP_HEAT_RES` | `0.0078125f` |  | azos_f32 | A | any | standard: ARINC 429 receivers and transmitter of a lane | imported | Heater current resolution |
| `BP_PRESS_PERIOD_US` | `20000u` |  | azos_u32 | us (50 Hz) | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Pressure interval |
| `BP_TEMP_PERIOD_US` | `100000u` |  | azos_u32 | us (10 Hz) | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Air temperature interval |
| `BP_HEAT_PERIOD_US` | `200000u` |  | azos_u32 | us (5 Hz) | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Heater current interval |
| `BP_HPA_TO_PA` | `100.0f` |  | azos_f32 | ? | any | definition: SI prefix hecto | imported | Pascal per hectopascal |
| `BP_L_RALT` | `0164u` | 116 | azos_u32 | ft | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Radio height, BNR |
| `BP_RALT_SIG` | `16u` |  | azos_u32 | - | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Radio height significant bits |
| `BP_RALT_RES` | `0.125f` |  | azos_f32 | ft | any | standard: ARINC 429 receivers and transmitter of a lane | imported | Radio height resolution |
| `BP_RALT_PERIOD_US` | `20000u` |  | azos_u32 | us | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Radio height interval |
| `BP_L_GLAT` | `0110u` | 72 | azos_u32 | - | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | GNSS latitude: top 21 bits of the position code, BNR 20 + sign |
| `BP_L_GLON` | `0111u` | 73 | azos_u32 | - | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | GNSS longitude: top 21 bits of the position code |
| `BP_L_GLAT_F` | `0120u` | 80 | azos_u32 | - | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | GNSS latitude fine: next 11 bits of the position code |
| `BP_L_GLON_F` | `0121u` | 81 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 2, label catalogue (label 121, GNSS longitude fine) | imported | GNSS longitude fine |
| `BP_L_GALT` | `0076u` | 62 | azos_u32 | ft | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | GNSS altitude (MSL), BNR, 20 bits |
| `BP_L_GVNS` | `0166u` | 118 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 2, label catalogue (label 166, GNSS N-S velocity) | imported | GNSS north-south velocity, BNR, kt, + north |
| `BP_L_GVEW` | `0174u` | 124 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 2, label catalogue (label 174, GNSS E-W velocity) | imported | GNSS east-west velocity, BNR, kt, + east |
| `BP_L_GVZ` | `0165u` | 117 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 2, label catalogue (label 165, GNSS vertical velocity) | imported | GNSS vertical velocity, BNR, ft/min, + up |
| `BP_L_MVAR` | `0147u` | 103 | azos_u32 | -180..180 | (type) | icd: docs/icd/avionics-buses.md section 2, label catalogue (label 147, magnetic variation, BNR) | reviewed | Magnetic variation at the present position, BNR, deg, east positive |
| `BP_L_UTC` | `0125u` | 85 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 2, label catalogue (label 125, UTC, BCD) | imported | UTC hours, minutes, tenths of minutes, BCD |
| `BP_POS_SIG` | `20u` |  | azos_u32 | - | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Coarse latitude and longitude significant bits |
| `BP_POS_FINE_BITS` | `11u` |  | azos_u32 | bits | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Fine latitude and longitude bits |
| `BP_POS_FINE_LSB` | `18u` |  | azos_u32 | - | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Integer bit of the least significant fine bit |
| `BP_POS_FINE_MASK` | `0x7FFu` | 2047 | azos_u32 | mask | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Fine part of the 32-bit position code |
| `BP_GALT_SIG` | `20u` |  | azos_u32 | - | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | GNSS altitude significant bits |
| `BP_GALT_RES` | `0.125f` |  | azos_f32 | ft | any | standard: ARINC 429 receivers and transmitter of a lane | imported | GNSS altitude resolution |
| `BP_GVH_SIG` | `15u` |  | azos_u32 | - | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Horizontal velocity significant bits |
| `BP_GVH_RES` | `0.125f` |  | azos_f32 | kt | any | standard: ARINC 429 receivers and transmitter of a lane | imported | Horizontal velocity resolution |
| `BP_GVZ_SIG` | `15u` |  | azos_u32 | - | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Vertical velocity significant bits |
| `BP_GVZ_RES` | `1.0f` |  | azos_f32 | ft/min | any | standard: ARINC 429 receivers and transmitter of a lane | imported | Vertical velocity resolution |
| `BP_UTC_DIGITS` | `5u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 2, label catalogue (label 125: hh mm.m, 5 BCD digits) | imported | UTC BCD digits: h h m m tenth |
| `BP_GNSS_PERIOD_US` | `100000u` |  | azos_u32 | us (10 Hz) | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | GNSS fix output interval |
| `BP_UTC_PERIOD_US` | `1000000u` |  | azos_u32 | us (1 Hz) | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | UTC output interval |
| `BP_GNSS_BURST_US` | `5000u` |  | azos_u32 | us | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | All words of one fix arrive within this time |
| `BP_L_MAINT` | `0350u` | 232 | azos_u32 | - | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | FCC maintenance word: CBIT result page, discrete |
| `BP_MAINT_PERIOD_US` | `50000u` |  | azos_u32 | us | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Maintenance word interval |
| `BP_MAINT_SEQ_MASK` | `3u` |  | azos_u32 | mask | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Sequence counter in data bits 0-1 |
| `BP_MAINT_PAGE_SHIFT` | `2u` |  | azos_u32 | bit | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Page number in data bit 2 |
| `BP_MAINT_PAGE_MASK` | `1u` |  | azos_u32 | mask | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Page number field |
| `BP_MAINT_PAGES` | `2u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 2, maintenance word label 350 (two pages in turn) | imported | Pages sent in turn |
| `BP_MAINT_FAIL_SHIFT` | `3u` |  | azos_u32 | bit | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | CBIT failure bits of the page from data bit 3 |
| `BP_MAINT_FAIL_MASK` | `0xFFFFu` | 65535 | azos_u32 | mask | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | CBIT failure bits per page (16) |
| `BP_MAINT_PAGE_TESTS` | `16u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 2, maintenance word label 350 (page 0 tests 0-15, page 1 tests 16-31) | imported | CBIT tests per page |
| `BP_MAINT_DATA_BITS` | `19u` |  | azos_u32 | bits | (type) | standard: ARINC 429 receivers and transmitter of a lane | imported | Data bits of the maintenance word |
| `BP_TMO_PERIODS` | `3u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 2, receive validation (refreshed within 3 transmit intervals) | imported | Timeout in transmit intervals |
| `BP_CAN_BUSES` | `3u` |  | azos_u32 | count | 3 .. 3 | icd: docs/icd/avionics-buses.md section 3 (CAN-A and CAN-B of each lane) and docs/icd/engine-bus.md section 1 (CAN-E) | reviewed | CAN buses per lane: CAN-A, CAN-B and the engine bus CAN-E |
| `BP_CAN_A` | `0u` |  | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Bus index of CAN-A, the actuator bus |
| `BP_CAN_B` | `1u` |  | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Bus index of CAN-B, the engine and airframe bus |
| `BP_CAN_E` | `2u` |  | azos_u32 | - | 0 .. 2 | icd: docs/icd/engine-bus.md section 1 | reviewed | Bus index of CAN-E, the engine bus to the engine control units |
| `BP_FID_FCC` | `27u` |  | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Function code of the flight control computer |
| `BP_FID_FQU` | `28u` |  | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Function code of the fuel quantity unit |
| `BP_FID_MDL` | `46u` |  | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Function code of the mission data loader |
| `BP_FID_DMU` | `63u` |  | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Function code of the drive-train monitoring unit |
| `BP_FID_MCE` | `67u` |  | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Function code of the actuator motor control electronics |
| `BP_FID_EIU` | `73u` |  | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Function code of the engine interface units |
| `BP_CAN_LCL` | `1u` |  | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Local bit set: lane buses are never gatewayed |
| `BP_DOC_ACT_CMD` | `0x200u` | 512 | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | CAN-A, FCC -> MCE: servo command (position, engage, reset), + actuator |
| `BP_DOC_ACT_STS1` | `0x280u` | 640 | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | CAN-A, MCE -> FCC: status 1 (LVDT position, command echo, current), + actuator |
| `BP_DOC_ACT_STS2` | `0x2A0u` | 672 | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | CAN-A, MCE -> FCC: status 2 (discretes, BIT word, state and link), + actuator |
| `BP_DOC_ENG_CMD` | `0x300u` | 768 | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | CAN-B, FCC -> EIU: engine command, + engine (0, 1) |
| `BP_DOC_ENG_DAT1` | `0x380u` | 896 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 3, message catalogue (engine data 1) | imported | CAN-B, EIU -> FCC: N1, TOT, torque, + engine |
| `BP_DOC_ENG_DAT2` | `0x390u` | 912 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 3, message catalogue (engine data 2) | imported | CAN-B, EIU -> FCC: oil pressure and temperature, chip, filter bypass, + engine |
| `BP_DOC_ENG_DAT3` | `0x3A0u` | 928 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 3, message catalogue (engine data 3) | imported | CAN-B, EIU -> FCC: N2, fuel flow, fuel pressure, + engine |
| `BP_DOC_DRV1` | `0x3C0u` | 960 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 3, message catalogue (drive train 1) | imported | CAN-B, DMU -> FCC: gearbox oil pressure and temperatures, chips |
| `BP_DOC_DRV2` | `0x3C1u` | 961 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 3, message catalogue (drive train 2) | imported | CAN-B, DMU -> FCC: rotor 1/rev, n/rev and tail shaft vibration |
| `BP_DOC_DRV3` | `0x3C2u` | 962 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 3, message catalogue (drive train 3) | imported | CAN-B, DMU -> FCC: main gearbox input torque, tail gearbox output speed |
| `BP_DOC_FUEL1` | `0x3D0u` | 976 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 3, message catalogue (fuel quantity) | imported | CAN-B, FQU -> FCC: fuel quantity of the three tanks |
| `BP_DOC_FUEL2` | `0x3D1u` | 977 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 3, message catalogue (fuel switches) | imported | CAN-B, FQU -> FCC: low-level, boost and transfer pump switches |
| `BP_DOC_ROUTE` | `0x3E0u` | 992 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 3, message catalogue (route segment) | imported | CAN-B, MDL -> FCC: flight-management route, one segment per frame |
| `BP_DOC_OBST` | `0x3E1u` | 993 | azos_u32 | - | 0 .. 0x3FFF | icd: docs/icd/avionics-buses.md section 3, message catalogue (obstacle segment) | reviewed | CAN-B, MDL -> FCC: obstacle list, one segment per frame |
| `BP_DLC_CMD` | `4u` |  | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Commands: CRC, counter/flags, one 16-bit field |
| `BP_DLC_SHORT` | `6u` |  | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Data: CRC, counter/flags, two 16-bit fields |
| `BP_DLC_FULL` | `8u` |  | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Data: CRC, counter/flags, three 16-bit fields |
| `BP_CMD_PERIOD_US` | `6250u` |  | azos_u32 | us (160 Hz) | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Commands: once per minor frame |
| `BP_ACT_STS_PERIOD_US` | `6250u` |  | azos_u32 | us (160 Hz) | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | MCE statuses 1 and 2: once per minor frame |
| `BP_ACT_STS1_DELAY_US` | `2500u` |  | azos_u32 | us | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | MCE status 1 is sent this long after each command is received |
| `BP_ACT_STS2_DELAY_US` | `3050u` |  | azos_u32 | us | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | MCE status 2 is sent this long after each command is received |
| `BP_ENG_DAT1_PERIOD_US` | `5000u` |  | azos_u32 | us (200 Hz) | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Engine data 1 |
| `BP_ENG_DAT2_PERIOD_US` | `20000u` |  | azos_u32 | us (50 Hz) | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Engine data 2 |
| `BP_ENG_DAT3_PERIOD_US` | `5000u` |  | azos_u32 | us | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Engine data 3 |
| `BP_DRV_PERIOD_US` | `100000u` |  | azos_u32 | us (10 Hz) | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Drive-train data 1 to 3 |
| `BP_FUEL_PERIOD_US` | `200000u` |  | azos_u32 | us (5 Hz) | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Fuel data 1 and 2 |
| `BP_ROUTE_PERIOD_US` | `5000u` |  | azos_u32 | us | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Route segment |
| `BP_OBST_PERIOD_US` | `10000u` |  | azos_u32 | us | 5000 .. 1000000 | analysis: docs/icd/avionics-buses.md section 3, bus load and message catalogue | reviewed | Obstacle segment |
| `BP_CMD_TMO_US` | `18750u` |  | azos_u32 | us | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | A node drops a lane command channel after 3 minor frames |
| `BP_F_ACT_ENGAGE` | `0x10u` | 16 | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Servo command: lane requests engagement of this channel |
| `BP_F_ACT_RESET` | `0x20u` | 32 | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Servo command: reset latched MCE faults and repeat the self-test |
| `BP_F_ACT_LVDT_OK` | `0x10u` | 16 | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | MCE status 1: LVDT position valid |
| `BP_MCE_DISC_SHIFT` | `4u` |  | azos_u32 | bit | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | MCE status 2: discretes HAL_MCE_DISC_\* in the flag nibble |
| `BP_MCE_DISC_MASK` | `0x0Fu` | 15 | azos_u32 | mask | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | MCE status 2: discrete bits |
| `BP_MCE_XALIVE_MASK` | `0x07u` | 7 | azos_u32 | bits 0-2 | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | MCE status 2 link word: channels heard on the intra-actuator link |
| `BP_F_ENG_STARTER` | `0x10u` | 16 | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Engine command: starter |
| `BP_F_ENG_IGN` | `0x20u` | 32 | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Engine command: igniters |
| `BP_F_ENG_VALVE` | `0x40u` | 64 | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Engine command: fuel shut-off valve open |
| `BP_F_VALID` | `0x10u` | 16 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 3, message catalogue (flags, byte 1 bits 4-7) | imported | Sensor data messages: data valid; route segment: a route is loaded; obstacle segment: an obstacle list is loaded |
| `BP_F_ENG_CHIP` | `0x20u` | 32 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 3, message catalogue (engine data 2 flags) | imported | Engine data 2: engine chip detector bridged |
| `BP_F_ENG_FILTER` | `0x40u` | 64 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 3, message catalogue (engine data 2 flags) | imported | Engine data 2: fuel filter impending bypass |
| `BP_F_ENG_REV` | `0x20u` | 32 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 3, message catalogue (engine data 3 flags) | reviewed | Engine data 3: the transfer valve of the fuel metering unit is on its reversion governor |
| `BP_F_ENG_MON_VALID` | `0x80u` | 128 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 3, message catalogue (engine data 2 flags) | imported | Engine data 2: monitoring data (oil temperature, chip, filter) valid |
| `BP_F_MGB_CHIP` | `0x20u` | 32 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 3, message catalogue (drive train 1 flags) | imported | Drive-train data 1: main gearbox chip detector bridged |
| `BP_F_TGB_CHIP` | `0x40u` | 64 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 3, message catalogue (drive train 1 flags) | imported | Drive-train data 1: tail gearbox chip detector bridged |
| `BP_FUEL_LOW_BIT` | `0x0001u` | 1 | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Fuel data 2 switch word: supply tank 1 low level |
| `BP_FUEL_BOOST_BIT` | `0x0004u` | 4 | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Fuel data 2 switch word: boost pump 1 pressure |
| `BP_FUEL_XFER_BIT` | `0x0010u` | 16 | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Fuel data 2 switch word: transfer pump 1 pressure |
| `BP_ROUTE_SEG_BYTE` | `2u` |  | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Byte holding the segment index (route and obstacle segments) |
| `BP_ROUTE_DATA_BYTE` | `3u` |  | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | First route or obstacle list byte of a segment |
| `BP_ROUTE_SEG_LEN` | `5u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 3, route segments (five route bytes per segment) | imported | Route or obstacle list bytes per segment |
| `BP_ROUTE_HDR_BYTES` | `17u` |  | azos_u32 | bytes | (type) | icd: docs/icd/avionics-buses.md section 3, route segments | reviewed | Serialised route header: id, n, reference latitude, longitude and elevation |
| `BP_ROUTE_WPT_BYTES` | `19u` |  | azos_u32 | bytes | (type) | icd: docs/icd/avionics-buses.md section 3, route segments | reviewed | Serialised waypoint: latitude, longitude, altitude, minimum safe altitude, speed, type |
| `BP_ROUTE_CRC_BYTES` | `4u` |  | azos_u32 | bytes | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Serialised CRC |
| `BP_ROUTE_BYTES_MAX` | `325u` |  | azos_u32 | bytes | (type) | icd: docs/icd/avionics-buses.md section 3, route segments (16-waypoint route, 325 bytes) | reviewed | Longest serialised route |
| `BP_ROUTE_N_BYTE` | `4u` |  | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Offset of the waypoint count in the serialised route |
| `BP_ROUTE_ELEV_BYTE` | `13u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 3, route segments | reviewed | Offset of the reference elevation |
| `BP_ROUTE_REF_BYTE` | `5u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 3, route segments | reviewed | Offset of the reference point (latitude, then longitude) in the serialised route |
| `BP_OBST_HDR_BYTES` | `5u` |  | azos_u32 | bytes | 5 .. 5 | icd: docs/icd/avionics-buses.md section 3, obstacle segments | reviewed | Serialised obstacle list header: upload number (4), obstacle count (1) |
| `BP_OBST_N_BYTE` | `4u` |  | azos_u32 | - | 4 .. 4 | icd: docs/icd/avionics-buses.md section 3, obstacle segments | reviewed | Offset of the obstacle count in the serialised obstacle list |
| `BP_OBST_REC_BYTES` | `30u` |  | azos_u32 | bytes | 30 .. 30 | icd: docs/icd/avionics-buses.md section 3, obstacle segments | reviewed | Serialised obstacle: kind (1), north, east, half length, half width, heading, bottom, top (4 each), group (1) |
| `BP_OBST_CRC_BYTES` | `4u` |  | azos_u32 | bytes | 4 .. 4 | icd: docs/icd/avionics-buses.md section 3, obstacle segments | reviewed | Serialised CRC-32 of the obstacle list |
| `BP_OBST_BYTES_MAX` | `969u` |  | azos_u32 | bytes | 969 .. 969 | icd: docs/icd/avionics-buses.md section 3, obstacle segments (32 obstacles, 969 bytes) | reviewed | Longest serialised obstacle list |
| `BP_OBST_SEGS_MAX` | `194u` |  | azos_u32 | count | 1 .. 255 | icd: docs/icd/avionics-buses.md section 3, obstacle segments (194 segments) | reviewed | Segments of the longest obstacle list (five bytes each); the segment index is one byte |
| `BP_OBST_POS_MAX` | `4.0e6f` | 4000000.0 | azos_f32 | m | 1000.0 .. 8.0e6 | design: same limit as the route waypoints (HLR-FCS-252) | reviewed | Largest distance of an obstacle centre from the route's reference point, north or east |
| `BP_OBST_SIZE_MAX` | `5000.0f` |  | azos_f32 | m | 1.0 .. 100000.0 | design: obstacle model, docs/icd/avionics-buses.md section 3 | reviewed | Largest half length or half width (radius) of an obstacle |
| `BP_OBST_ALT_MIN` | `(-1000.0f)` | -1000.0 | azos_f32 | m | -10000.0 .. 0.0 | design: obstacle model, docs/icd/avionics-buses.md section 3 | reviewed | Lowest bottom of an obstacle above the route's origin elevation |
| `BP_OBST_ALT_MAX` | `10000.0f` |  | azos_f32 | m | 100.0 .. 20000.0 | design: obstacle model, docs/icd/avionics-buses.md section 3 | reviewed | Highest top of an obstacle above the route's origin elevation |
| `BP_OBST_HDG_MAX` | `360.0f` |  | azos_f32 | deg | 360.0 .. 360.0 | definition: a full turn | reviewed | Heading of an obstacle's length axis: from 0 to below this value |
| `BP_U32_BYTES` | `4u` |  | azos_u32 | bytes | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Bytes of a 32-bit value |
| `BP_U16_BYTES` | `2u` |  | azos_u32 | bytes | 2 .. 2 | definition | reviewed | Bytes of a 16-bit value |
| `BP_MCE_STATE_SHIFT` | `8u` |  | azos_u32 | bit | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | MCE status 2 link word: channel state HAL_MCE_ST_\* in bits 8-9 |
| `BP_MCE_STATE_MASK` | `3u` |  | azos_u32 | mask | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | MCE status 2 link word: state field |
| `BP_MCE_LINK_BACKUP` | `0x0400u` | 1024 | azos_u32 | mask | 0 .. 65535 | icd: docs/icd/avionics-buses.md section 3, message catalogue (MCE status 2) | reviewed | MCE status 2 link word: the channel is in backup mode (HAL_MCE_DISC_BACKUP) |
| `BP_MCE_LINK_BK_LINK` | `0x0800u` | 2048 | azos_u32 | mask | 0 .. 65535 | icd: docs/icd/avionics-buses.md section 3, message catalogue (MCE status 2) | reviewed | MCE status 2 link word: the channel hears the backup control unit (HAL_MCE_DISC_BK_LINK) |
| `BP_MCE_LINK_MON_OK` | `0x1000u` | 4096 | azos_u32 | mask | 0 .. 65535 | icd: docs/icd/avionics-buses.md section 3, message catalogue (MCE status 2) | reviewed | MCE status 2 link word: the lane's monitor is heard, able to check and hears this channel (HAL_MCE_DISC_MON_OK) |
| `BP_MCE_LINK_MON_TRIP` | `0x2000u` | 8192 | azos_u32 | mask | 0 .. 65535 | icd: docs/icd/avionics-buses.md section 3, message catalogue (MCE status 2) | reviewed | MCE status 2 link word: the lane's monitor has tripped (HAL_MCE_DISC_MON_TRIP) |
| `BP_MCE_BIT_MASK` | `0xFFFFu` | 65535 | azos_u32 | mask | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | MCE status 2: HAL_MCE_BIT_\* bits carried |
| `BP_MCE_CMD_RANGE` | `1.05f` |  | azos_f32 | ? | any | icd: docs/icd/avionics-buses.md section 3, MCE protocol (position beyond +-1.05 rejected) | imported | An MCE rejects a decoded position command beyond this, normalised |
| `BP_MCE_F_POS` | `0u` |  | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | MCE field index: position |
| `BP_MCE_F_CMD` | `1u` |  | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | MCE field index: status 1 command echo |
| `BP_MCE_F_CUR` | `2u` |  | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | MCE field index: status 2 current |
| `BP_MCE_F_BIT` | `0u` |  | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | MCE field index: status 2 BIT word |
| `BP_MCE_F_LINK` | `1u` |  | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | MCE field index: status 2 link word |
| `BP_CAN_FIELDS_MAX` | `3u` |  | azos_u32 | count | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Largest number of 16-bit fields in a message |
| `BP_CAN_FIELD_BYTES` | `2u` |  | azos_u32 | bytes | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Bytes per field |
| `BP_NF_CMD` | `1u` |  | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Fields of a command |
| `BP_NF_SHORT` | `2u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 3, payload (fields in bytes 2-5 of a 6-byte message) | imported | Fields of a short data message |
| `BP_NF_FULL` | `3u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 3, payload (fields 0, 1, 2 in bytes 2-7) | imported | Fields of a full data message |
| `BP_NF_SEGMENT` | `0u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 3, message catalogue (route segment: bytes, no 16-bit fields) | imported | Fields of a route or obstacle segment |
| `BP_SCALE_POS` | `3.05185095e-5f` | 3.051851e-05 | azos_f32 | ? | any | icd: docs/icd/avionics-buses.md section 3, message catalogue (position int16, 1/32767) | imported | Servo position and command echo LSB |
| `BP_SCALE_CUR` | `0.001f` |  | azos_f32 | A | any | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | MCE coil or winding current LSB |
| `BP_SCALE_TEMP` | `0.1f` |  | azos_f32 | deg C | any | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Temperature LSB |
| `BP_SCALE_BITW` | `1.0f` |  | azos_f32 | ? | any | icd: docs/icd/avionics-buses.md section 3, message catalogue (BIT word uint16, one bit per flag) | imported | Bit word: unsigned bits |
| `BP_SCALE_WF` | `1.52590219e-5f` | 1.525902e-05 | azos_f32 | fraction of maximum | any | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Fuel flow demand LSB |
| `BP_SCALE_PCT` | `0.01f` |  | azos_f32 | % | any | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | N1, N2, torque LSB |
| `BP_SCALE_PRESS` | `0.01f` |  | azos_f32 | bar | any | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Oil and fuel pressure LSB |
| `BP_SCALE_VIB` | `0.001f` |  | azos_f32 | in/s peak | any | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Vibration LSB |
| `BP_SCALE_FF` | `0.1f` |  | azos_f32 | kg/h | any | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Fuel flow LSB |
| `BP_SCALE_QTY` | `0.1f` |  | azos_f32 | kg | any | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Fuel quantity LSB |
| `BP_I16_MAX` | `32767.0f` |  | azos_f32 | ? | any | definition: largest 16-bit two's-complement code | imported | Largest int16 code |
| `BP_I16_MIN` | `(-32768.0f)` | -32768.0 | azos_f32 | ? | any | definition: smallest 16-bit two's-complement code | imported | Smallest int16 code |
| `BP_U16_MAX` | `65535.0f` |  | azos_f32 | ? | any | definition: largest 16-bit unsigned code | imported | Largest uint16 code |
| `BP_U16_RANGE` | `65536` |  | azos_s32 | ? | (type) | definition: 2^16 | imported | 2^16, for sign extension |
| `BP_I16_SIGN` | `0x8000u` | 32768 | azos_u32 | - | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | Sign bit of a 16-bit field |
| `BP_CAN_RX_FIFO` | `64u` |  | azos_u32 | frames | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | CAN controller receive FIFO |
| `BP_CAN_TX_QUEUE` | `16u` |  | azos_u32 | frames | (type) | standard: CAN message catalogue Each lane has two CAN buses, both ARINC 825 | imported | CAN controller transmit queue |
| `BP_CAN_ERR_PASSIVE` | `128u` |  | azos_u32 | ? | (type) | standard: ISO 11898-1 fault confinement (error passive at 128); icd: docs/icd/avionics-buses.md section 3, frame length and bus timing | imported | Error count at which a node is error passive |
| `BP_CAN_ERR_BUSOFF` | `256u` |  | azos_u32 | ? | (type) | standard: ISO 11898-1 fault confinement (bus-off at a transmit error count of 256); icd: docs/icd/avionics-buses.md section 3, frame length and bus timing | imported | Transmit error count at which a node goes bus-off |
| `BP_CCDL_FIFO` | `1024u` |  | azos_u32 | bytes | (type) | assumed | assumed | UART FIFO per direction and partner |
| `BP_SPI_CS_IMU` | `0u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (chip select 0) | imported | Chip select of the IMU |
| `BP_SPI_CS_AIN` | `1u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (chip select 1) | imported | Chip select of the analogue-input ADC |
| `BP_SPI_CS_MAG` | `2u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (chip select 2) | imported | Chip select of the magnetometer |
| `BP_ADIS_CMD_BURST` | `0x6800u` | 26624 | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (burst command 0x6800) | imported | Burst read command word |
| `BP_ADIS_WORDS` | `10u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (DIAG_STAT, 3 gyro, 3 accel, TEMP_OUT, DATA_CNTR, CHECKSUM) | imported | Words after the command: DIAG_STAT, 3 gyro, 3 accel, TEMP, DATA_CNTR, CHECKSUM |
| `BP_ADIS_LEN` | `22u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (22-byte burst) | imported | Bytes clocked per burst: command word and 10 words |
| `BP_ADIS_DATA` | `2u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (DIAG_STAT follows the 2-byte command word) | imported | Byte offset of DIAG_STAT in the received bytes |
| `BP_ADIS_SUM_BYTES` | `18u` |  | azos_u32 | bytes | (type) | icd: docs/icd/avionics-buses.md section 5 (16-bit sum of the 18 bytes DIAG_STAT..DATA_CNTR) | imported | Bytes covered by the checksum |
| `BP_ADIS_W_DIAG` | `0u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (burst word order) | imported | Word index: DIAG_STAT |
| `BP_ADIS_W_GYRO` | `1u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (burst word order) | imported | Word index: X_GYRO |
| `BP_ADIS_W_ACCL` | `4u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (burst word order) | imported | Word index: X_ACCL |
| `BP_ADIS_W_TEMP` | `7u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (burst word order) | imported | Word index: TEMP_OUT |
| `BP_ADIS_W_CNTR` | `8u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (burst word order) | imported | Word index: DATA_CNTR |
| `BP_ADIS_W_SUM` | `9u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (burst word order) | imported | Word index: CHECKSUM |
| `BP_ADIS_AXES` | `3u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 5 (X/Y/Z gyro and accelerometer) | imported | Axes per sensor |
| `BP_ADIS_GYRO_LSB_DPS` | `0.025f` |  | azos_f32 | deg/s | any | icd: docs/icd/avionics-buses.md section 5, IMU details (gyro LSB 0.025 deg/s) | imported | Gyro LSB |
| `BP_ADIS_ACCL_LSB_G` | `0.00025f` |  | azos_f32 | g | any | icd: docs/icd/avionics-buses.md section 5, IMU details (accelerometer LSB 0.25 mg) | imported | Accelerometer LSB |
| `BP_ADIS_TEMP_LSB_C` | `0.1f` |  | azos_f32 | deg C | any | icd: docs/icd/avionics-buses.md section 5, IMU details (temperature LSB 0.1 deg C) | imported | Temperature LSB |
| `BP_ADIS_DIAG_SENSOR` | `0x0020u` | 32 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 5, IMU details (DIAG_STAT 0x20 sensor failure) | imported | DIAG_STAT: sensor failure |
| `BP_ADIS_DIAG_MASK` | `0x00EEu` | 238 | azos_u32 | mask | (type) | icd: docs/icd/avionics-buses.md section 5, IMU details (data invalid for mask 0x00EE) | imported | DIAG_STAT bits that invalidate the data |
| `BP_ADIS_DIAG_GYRO_SAT` | `0x0100u` | 256 | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5, IMU details (status bit 8) | imported | DIAG_STAT (this unit's status bits 8-13): a gyro outside its input range |
| `BP_ADIS_DIAG_ACCL_SAT` | `0x0200u` | 512 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 5, IMU details (status bit 9) | imported | DIAG_STAT: an accelerometer outside its input range |
| `BP_ADIS_DIAG_TEMP` | `0x0400u` | 1024 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 5, IMU details (status bit 10) | imported | DIAG_STAT: sensor temperature outside the operating range |
| `BP_ADIS_DIAG_CBIT` | `0x0800u` | 2048 | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5, IMU details (status bit 11) | imported | DIAG_STAT: internal continuous BIT failed |
| `BP_ADIS_DIAG_ST_DONE` | `0x1000u` | 4096 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 5, IMU details (self-test done, bit 12) | imported | DIAG_STAT: power-on self-test completed |
| `BP_ADIS_DIAG_ST_FAIL` | `0x2000u` | 8192 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 5, IMU details (self-test failed, bit 13) | imported | DIAG_STAT: power-on self-test failed |
| `BP_ADIS_SAMPLE_US` | `500u` |  | azos_u32 | us | (type) | icd: docs/icd/avionics-buses.md section 5 (device output 2 kHz) | imported | Output data interval |
| `BP_IMU_STALE_US` | `5000u` |  | azos_u32 | us | (type) | icd: docs/icd/avionics-buses.md section 5, IMU details (stopped sample counter: invalid after 5 ms) | imported | Data invalid when DATA_CNTR has not changed for this long |
| `BP_ADS_CH` | `8u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 5 (CH0..CH7) | imported | Channels |
| `BP_ADS_WORD` | `3u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (24-bit words) | imported | Bytes per word |
| `BP_ADS_LEN` | `30u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 5 (30-byte frame) | imported | Bytes per frame: 10 words |
| `BP_ADS_CRC_BYTES` | `27u` |  | azos_u32 | bytes | (type) | icd: docs/icd/avionics-buses.md section 5 (CRC over 27 bytes) | imported | Bytes covered by the CRC: STATUS and channel words |
| `BP_ADS_CRC_AT` | `27u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (CRC in word 9, bytes 27-29) | imported | Byte offset of the CRC word |
| `BP_ADS_DRDY` | `0x00FFu` | 255 | azos_u32 | - | (type) | datasheet: TI ADS131M08, STATUS register DRDY7..DRDY0 (bits 7-0) | imported | STATUS: data-ready bits of the eight channels |
| `BP_ADS_CRC_ERR` | `0x1000u` | 4096 | azos_u32 | - | (type) | datasheet: TI ADS131M08, STATUS register CRC_ERR (bit 12) | imported | STATUS: the device saw a corrupt command |
| `BP_ADS_FS_V` | `1.2f` |  | azos_f32 | V | any | icd: docs/icd/avionics-buses.md section 5 (full scale 1.2 V) | imported | Full-scale input |
| `BP_ADS_FS_CODE` | `8388608.0f` |  | azos_f32 | ? | any | definition: 2^23, full scale of a 24-bit two's-complement code | imported | Code at full scale (2^23) |
| `BP_ADS_SIGN` | `0x00800000u` | 8388608 | azos_u32 | - | (type) | definition: sign bit of a 24-bit two's-complement code | imported | 24-bit sign bit |
| `BP_ADS_RANGE` | `0x01000000` | 16777216 | azos_s32 | ? | (type) | definition: 2^24 | imported | 2^24, for sign extension |
| `BP_ADS_CODE_MAX` | `8388607.0f` |  | azos_f32 | ? | any | definition: largest 24-bit two's-complement code | imported | Largest 24-bit code |
| `BP_ADS_CODE_MIN` | `(-8388608.0f)` | -8388608.0 | azos_f32 | ? | any | definition: smallest 24-bit two's-complement code | imported | Smallest 24-bit code |
| `BP_AIN_LON` | `0u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (inceptors on CH0-3) | imported | Channel: cyclic longitudinal RVDT demodulator, V = position |
| `BP_AIN_LAT` | `1u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (inceptors on CH0-3) | imported | Channel: cyclic lateral RVDT demodulator |
| `BP_AIN_COLL` | `2u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (inceptors on CH0-3) | imported | Channel: collective RVDT demodulator, V = lever 0..1 |
| `BP_AIN_PED` | `3u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (inceptors on CH0-3) | imported | Channel: pedal RVDT demodulator |
| `BP_AIN_HYD1` | `4u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (hydraulics on CH4-5) | imported | Channel: hydraulic system 1 pressure transducer |
| `BP_AIN_HYD2` | `5u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (hydraulics on CH4-5) | imported | Channel: hydraulic system 2 pressure transducer |
| `BP_AIN_EXC` | `6u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (RVDT excitation on CH6) | imported | Channel: RVDT excitation monitor |
| `BP_AIN_VOLT_PER_UNIT` | `1.0f` |  | azos_f32 | V per unit position | any | definition | imported | Inceptor demodulator output |
| `BP_AIN_BAR_PER_V` | `300.0f` |  | azos_f32 | bar per V | any | definition | imported | Pressure transducer scale |
| `BP_AIN_EXC_MIN_V` | `0.8f` |  | azos_f32 | V | any | icd: docs/icd/avionics-buses.md section 5 (RVDT excitation valid 0.8-1.0 V) | imported | Excitation monitor, lowest valid |
| `BP_AIN_EXC_MAX_V` | `1.0f` |  | azos_f32 | V | any | icd: docs/icd/avionics-buses.md section 5 (RVDT excitation valid 0.8-1.0 V) | imported | Excitation monitor, highest valid |
| `BP_MV_PER_V` | `1000.0f` |  | azos_f32 | ? | any | definition: SI prefix milli | imported | Millivolts per volt |
| `BP_MAG_CMD_READ` | `0xA4u` | 164 | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (magnetometer command 0xA4) | imported | Burst read command byte |
| `BP_MAG_LEN` | `15u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (15-byte magnetometer frame) | imported | Bytes per frame: command, status, 3 x 3, 2, CRC 2 |
| `BP_MAG_STATUS` | `1u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (magnetometer frame order) | imported | Byte offset of STATUS |
| `BP_MAG_X` | `2u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (magnetometer frame order) | imported | Byte offset of X |
| `BP_MAG_TEMP` | `11u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (magnetometer frame order) | imported | Byte offset of TEMP |
| `BP_MAG_CRC` | `13u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 5 (magnetometer frame order) | imported | Byte offset of the CRC |
| `BP_MAG_CRC_BYTES` | `12u` |  | azos_u32 | bytes | (type) | icd: docs/icd/avionics-buses.md section 5 (CRC over STATUS..TEMP, 12 bytes) | imported | Bytes covered by the CRC |
| `BP_MAG_LSB_NT` | `1.0f` |  | azos_f32 | nT | any | icd: docs/icd/avionics-buses.md section 5 (X/Y/Z int24 nT) | imported | Field LSB |
| `BP_MAG_TEMP_LSB_C` | `0.01f` |  | azos_f32 | deg C | any | icd: docs/icd/avionics-buses.md section 5 (TEMP int16 0.01 deg C) | imported | Temperature LSB |
| `BP_MAG_ST_DRDY` | `0x01u` | 1 | azos_u32 | - | (type) | assumed | assumed | STATUS: new data |
| `BP_MAG_ST_OVF` | `0x02u` | 2 | azos_u32 | - | (type) | assumed | assumed | STATUS: overflow |
| `BP_MAG_ST_FAIL` | `0x04u` | 4 | azos_u32 | - | (type) | assumed | assumed | STATUS: self-test failed |
| `BP_MAG_PERIOD_US` | `10000u` |  | azos_u32 | us (100 Hz) | (type) | icd: docs/icd/avionics-buses.md section 5 (read interval 10 ms) | imported | Magnetometer read interval |
| `BP_MAG_FRESH_US` | `30000u` |  | azos_u32 | us | (type) | icd: docs/icd/avionics-buses.md section 5 (valid while the last good frame is at most 30 ms old) | imported | mag_read: field valid while its last good frame is at most this old |
| `BP_I2C_RD` | `1u` |  | azos_u32 | - | (type) | standard: NXP UM10204 I2C-bus specification (R/W bit 1: read) | imported | Message flag: read |
| `BP_I2C_ADDR_INA226` | `0x40u` | 64 | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 6 | imported | Power monitor address |
| `BP_I2C_ADDR_TMP117` | `0x48u` | 72 | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 6 | imported | Temperature sensor address |
| `BP_I2C_ADDR_FRAM` | `0x50u` | 80 | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 6 | imported | FRAM (8 KiB, FM24CL64-like) address |
| `BP_INA226_CURRENT` | `0x04u` | 4 | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 6; datasheet: TI INA226 register map | imported | Current register |
| `BP_INA226_VBUS` | `0x02u` | 2 | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 6; datasheet: TI INA226 register map | imported | Bus voltage register |
| `BP_INA226_MFG` | `0xFEu` | 254 | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 6; datasheet: TI INA226 register map | imported | Manufacturer ID register |
| `BP_INA226_MFG_ID` | `0x5449u` | 21577 | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 6; datasheet: TI INA226 manufacturer ID | imported | Manufacturer ID ("TI") |
| `BP_INA226_VBUS_LSB` | `0.00125f` |  | azos_f32 | V | any | icd: docs/icd/avionics-buses.md section 6; datasheet: TI INA226 bus voltage LSB 1.25 mV | imported | Bus voltage LSB |
| `BP_INA226_CUR_LSB` | `0.0001f` |  | azos_f32 | A | any | icd: docs/icd/avionics-buses.md section 6 (current int16 x 0.1 mA with the board calibration) | imported | Current LSB with the board calibration |
| `BP_TMP117_TEMP` | `0x00u` | 0 | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 6; datasheet: TI TMP117 register map | imported | Temperature register |
| `BP_TMP117_ID` | `0x0Fu` | 15 | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 6; datasheet: TI TMP117 register map | imported | Device ID register |
| `BP_TMP117_DEV_ID` | `0x0117u` | 279 | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 6; datasheet: TI TMP117 device ID | imported | Device ID |
| `BP_TMP117_ID_MASK` | `0x0FFFu` | 4095 | azos_u32 | mask | (type) | icd: docs/icd/avionics-buses.md section 6 (device ID in the low 12 bits) | imported | Device ID mask |
| `BP_TMP117_LSB_C` | `0.0078125f` |  | azos_f32 | deg C | any | icd: docs/icd/avionics-buses.md section 6; datasheet: TI TMP117 temperature LSB 7.8125 m deg C | imported | Temperature LSB |
| `BP_FRAM_SIZE` | `8192u` |  | azos_u32 | bytes | (type) | icd: docs/icd/avionics-buses.md section 6 (FRAM 8 KiB) | imported | FRAM size |
| `BP_FRAM_CHUNK` | `64u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 6 (64-byte chunks) | imported | Bytes per FRAM transaction |
| `BP_FRAM_ADDR_BYTES` | `2u` |  | azos_u32 | bytes | (type) | icd: docs/icd/avionics-buses.md section 6 (2-byte address) | imported | FRAM memory address bytes |
| `BP_FRAM_PAGE` | `1024u` |  | azos_u32 | bytes | (type) | icd: docs/icd/avionics-buses.md section 6 (CBIT checks one 1 KiB page per second) | imported | NVM page checked by one CBIT run |
| `BP_FRAM_PAGES` | `8u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 6 (8 KiB in 1 KiB pages) | imported | NVM pages |
| `BP_I2C_RETRIES` | `2u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 6 (a transaction not acknowledged is retried twice) | imported | Retries of a transaction that was not acknowledged |
| `BP_REG_BYTES` | `2u` |  | azos_u32 | bytes | (type) | icd: docs/icd/avionics-buses.md section 6 (16-bit registers) | imported | Bytes per device register |
| `BP_I2C_MSG_MAX` | `2u` |  | azos_u32 | count | (type) | standard: NXP UM10204 I2C-bus specification, combined format (write the register, repeated START, read the data) | reviewed | Messages per transaction |
| `BP_VBUS_MAX_V` | `36.0f` |  | azos_f32 | V | any | datasheet: TI INA226 (SBOS547), bus voltage 0 to 36 V | reviewed | Highest plausible bus voltage |
| `BP_VBUS_AGREE_V` | `0.25f` |  | azos_f32 | V | any | icd: docs/icd/avionics-buses.md section 6 (two reads must agree within 0.25 V) | imported | Two consecutive bus voltage reads must agree within this |
| `BP_TEMP_MIN_C` | `(-55.0f)` | -55.0 | azos_f32 | deg C | any | datasheet: TI TMP117 (SNOSD82), operating range -55 to 150 deg C | reviewed | Lowest plausible board temperature |
| `BP_TEMP_MAX_C` | `150.0f` |  | azos_f32 | deg C | any | datasheet: TI TMP117 (SNOSD82), operating range -55 to 150 deg C | reviewed | Highest plausible board temperature |
| `BP_DIN_WOW` | `0x01u` | 1 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 7 | imported | Input: weight on wheels |
| `BP_DIN_ENG1_IDLE` | `0x02u` | 2 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 7 | imported | Input: engine 1 switch IDLE contact |
| `BP_DIN_ENG1_FLY` | `0x04u` | 4 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 7 | imported | Input: engine 1 switch FLY contact |
| `BP_DIN_ENG2_IDLE` | `0x08u` | 8 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 7 | imported | Input: engine 2 switch IDLE contact |
| `BP_DIN_ENG2_FLY` | `0x10u` | 16 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 7 | imported | Input: engine 2 switch FLY contact |
| `BP_DIN_MAINT` | `0x20u` | 32 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 7 | imported | Input: ground maintenance switch |
| `BP_DIN_DIRECT` | `0x40u` | 64 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 7 | imported | Input: direct-law switch |
| `BP_DIN_RELAY` | `0x80u` | 128 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 7 | imported | Input: servo engage relay auxiliary contact |
| `BP_DIN_RBRK_OFF` | `0x100u` | 256 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 7 | imported | Input: rotor brake lever released contact (closed with the lever fully released) |
| `BP_DIN_RBRK_ON` | `0x200u` | 512 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 7 | imported | Input: rotor brake lever applied contact (closed with the lever away from released) |
| `BP_DIN_RBRK_BAD_READS` | `160u` |  | azos_u32 | reads | 1 .. 255 | design: docs/design/robustness.md section 6 | imported | Consecutive reads of the rotor brake lever with neither or both contacts closed before BP_FLT_DIN_RBRK is reported (1 s at the lanes' 160 Hz) |
| `BP_DIN_BOTH_READS` | `16u` |  | azos_u32 | reads | 1 .. 255 | design: docs/design/robustness.md section 6 | reviewed | Consecutive reads of an engine switch with both its IDLE and FLY contacts closed before BP_FLT_DIN_SWITCH is reported (100 ms at the lanes' 160 Hz) |
| `BP_DOUT_ENGAGE` | `0x01u` | 1 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 7 | imported | Output: servo engage relay coil |
| `BP_DOUT_AUX_PUMP` | `0x02u` | 2 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 7 | imported | Output: electric hydraulic pump |
| `BP_DOUT_MW` | `0x04u` | 4 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 7 | imported | Output: MASTER WARNING lamp |
| `BP_DOUT_MC` | `0x08u` | 8 | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 7 | imported | Output: MASTER CAUTION lamp |
| `BP_NR_TIMER_HZ` | `10000000.0f` |  | azos_f32 | Hz | any | icd: docs/icd/avionics-buses.md section 7 (10 MHz capture timer) | imported | Rotor speed capture timer clock |
| `BP_NR_TOOTH_HZ` | `1000.0f` |  | azos_f32 | Hz | any | icd: docs/icd/avionics-buses.md section 7 (1 kHz at 100 % NR) | imported | Phonic wheel tooth frequency at 100 % NR |
| `BP_NR_NO_SIGNAL` | `0u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 7 (0 means no signal) | imported | Capture register: no signal |
| `BP_NR_OVERFLOW` | `0x00FFFFFFu` | 16777215 | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 7 (0xFFFFFF means stopped) | imported | Capture register: period too long |
| `BP_CB_A429_PARITY` | `0u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 9 (test 0) | imported | ARINC 429 parity error rate per receiver |
| `BP_CB_A429_SSM` | `1u` |  | azos_u32 | - | (type) | standard: ARINC 429 failure-warning / test SSM rate | imported | ARINC 429 failure-warning / test SSM rate |
| `BP_CB_A429_REFRESH` | `2u` |  | azos_u32 | - | (type) | standard: ARINC 429 label refresh | imported | ARINC 429 label refresh |
| `BP_CB_A429_WRAP` | `3u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 9 (test 3) | imported | ARINC 429 transmitter wrap-around |
| `BP_CB_CAN_STATE` | `4u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 9 (test 4) | imported | CAN controller error state |
| `BP_CB_CAN_E2E` | `5u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 9 (test 5) | imported | CAN end-to-end error rate |
| `BP_CB_CAN_REFRESH` | `6u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 9 (test 6) | imported | CAN message refresh |
| `BP_CB_CAN_LOAD` | `7u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 9 (test 7) | imported | CAN bus load |
| `BP_CB_CAN_WRAP` | `8u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 9 (test 8) | imported | CAN transmit self-reception wrap-around |
| `BP_CB_CCDL` | `9u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 9 (test 9) | imported | CCDL HDLC frame check and framing error rate |
| `BP_CB_SPI_IMU` | `10u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 9 (test 10) | imported | IMU SPI checksum failures |
| `BP_CB_SPI_AIN` | `11u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 9 (test 11) | imported | Analogue-input SPI CRC failures |
| `BP_CB_SPI_MAG` | `12u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 9 (test 12) | imported | Magnetometer SPI CRC failures |
| `BP_CB_I2C` | `13u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 9 (test 13) | imported | I2C acknowledge failures and timeouts |
| `BP_CB_BRD_TEMP` | `14u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 9 (test 14) | imported | Board temperature |
| `BP_CB_BRD_POWER` | `15u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 9 (test 15) | imported | Power rail voltage and current |
| `BP_CB_NVM_CRC` | `16u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 9 (test 16) | imported | FRAM page read-back CRC |
| `BP_CB_N` | `17u` |  | azos_u32 | count | (type) | icd: docs/icd/avionics-buses.md section 9 (17 tests) | imported | Number of CBIT tests |
| `BP_CB_FAST_US` | `10000u` |  | azos_u32 | us (100 Hz) | (type) | icd: docs/icd/avionics-buses.md section 9 (period 10 ms) | imported | Fast test period |
| `BP_CB_MED_US` | `100000u` |  | azos_u32 | us (10 Hz) | (type) | icd: docs/icd/avionics-buses.md section 9 (period 100 ms) | imported | Medium test period |
| `BP_CB_SLOW_US` | `1000000u` |  | azos_u32 | us (1 Hz) | (type) | icd: docs/icd/avionics-buses.md section 9 (period 1 s) | imported | Slow test period (statistics window) |
| `BP_CB_PERSIST_1` | `1u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 9 (persistence 1) | imported | Persistence: one failing run |
| `BP_CB_PERSIST_2` | `2u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 9 (persistence 2) | imported | Persistence: two consecutive failing runs |
| `BP_CB_PARITY_PPM` | `10000u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 9 (parity errors above 1 % of words) | imported | ARINC 429 parity errors above this per million words fail (1 %) |
| `BP_CB_PARITY_MIN` | `3u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 9 (and at least 3 errors) | imported | ... and at least this many errors in the window |
| `BP_CB_SSM_MAX` | `10u` |  | azos_u32 | - | (type) | icd: docs/icd/avionics-buses.md section 9 (10 failure or test words) | imported | Failure-warning or test SSM words per window that fail |
| `BP_CB_E2E_MAX` | `5u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 9 (5 E2E errors on a bus) | imported | CAN E2E errors per window that fail |
| `BP_CB_LOAD_PCT` | `70u` |  | azos_u32 | % | (type) | icd: docs/icd/avionics-buses.md section 9 (load above 70 %) | imported | Measured load of a CAN bus above this fails |
| `BP_CB_CCDL_MAX` | `5u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 9 (5 frame errors from a partner) | imported | CCDL frame errors per partner per window that fail |
| `BP_CB_SPI_MAX` | `3u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 9 (3 checksum, CRC or transfer failures) | imported | SPI check failures per window that fail |
| `BP_CB_I2C_MAX` | `3u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 9 (3 failed transactions) | imported | I2C failures per window that fail |
| `BP_CB_TEMP_WARN_C` | `85.0f` |  | azos_f32 | deg C | any | icd: docs/icd/avionics-buses.md section 9 (warning above 85 deg C) | imported | Board temperature warning limit |
| `BP_CB_TEMP_FAIL_C` | `105.0f` |  | azos_f32 | deg C | any | icd: docs/icd/avionics-buses.md section 9 (failure above 105 deg C) | imported | Board temperature failure limit |
| `BP_CB_VOLT_WARN_LO` | `24.0f` |  | azos_f32 | V | any | icd: docs/icd/avionics-buses.md section 9 (voltage warning outside 24-30.5 V) | imported | Power rail low warning |
| `BP_CB_VOLT_WARN_HI` | `30.5f` |  | azos_f32 | V | any | icd: docs/icd/avionics-buses.md section 9 (voltage warning outside 24-30.5 V) | imported | Power rail high warning |
| `BP_CB_VOLT_FAIL_LO` | `22.0f` |  | azos_f32 | V | any | icd: docs/icd/avionics-buses.md section 9 (voltage failure outside 22-32 V) | imported | Power rail low failure |
| `BP_CB_VOLT_FAIL_HI` | `32.0f` |  | azos_f32 | V | any | icd: docs/icd/avionics-buses.md section 9 (voltage failure outside 22-32 V) | imported | Power rail high failure |
| `BP_CB_CUR_WARN_A` | `2.5f` |  | azos_f32 | A | any | icd: docs/icd/avionics-buses.md section 9 (current warning above 2.5 A) | imported | Lane current warning |
| `BP_CB_CUR_FAIL_A` | `3.0f` |  | azos_f32 | A | any | icd: docs/icd/avionics-buses.md section 9 (current failure above 3.0 A) | imported | Lane current failure |
| `BP_PPM` | `1000000u` |  | azos_u32 | ? | (type) | definition: parts per million | imported | Parts per million |
| `BP_CB_DETAIL_SHIFT` | `16u` |  | azos_u32 | bit | (type) | design: faults/hal_bus.ini (detail partner &lt;&lt; 16 \| errors) | reviewed | CBIT detail: channel or partner in the high half |
| `BP_CB_LEVEL_PASS` | `0u` |  | azos_u32 | - | (type) | definition: CBIT results pass, warn and fail in rising order (avionics-buses.md section 9) | reviewed | CBIT result: pass |
| `BP_CB_LEVEL_WARN` | `1u` |  | azos_u32 | - | (type) | definition: CBIT results pass, warn and fail in rising order (avionics-buses.md section 9) | reviewed | CBIT result: warning limit exceeded |
| `BP_CB_LEVEL_FAIL` | `2u` |  | azos_u32 | - | (type) | definition: CBIT results pass, warn and fail in rising order (avionics-buses.md section 9) | reviewed | CBIT result: failure |
| `BP_CB_UNREADABLE` | `0xFFFFu` | 65535 | azos_u32 | - | (type) | definition: above every detail a reading gives (at most 36000 mV) | reviewed | CBIT detail: the device could not be read |
| `BP_DETAIL_CH_SHIFT` | `8u` |  | azos_u32 | bit | (type) | design: faults/hal_bus.ini (detail channel &lt;&lt; 8 \| label) | reviewed | Fault detail: channel or index in bits 8-15 |
| `BP_DETAIL_SSM_SHIFT` | `12u` |  | azos_u32 | bit | (type) | design: faults/hal_bus.ini (detail SSM &lt;&lt; 12 \| channel &lt;&lt; 8 \| label) | reviewed | Fault detail: SSM in bits 12-13 |
| `BP_DETAIL_LOW_MASK` | `0xFFFFu` | 65535 | azos_u32 | mask | (type) | design: faults/hal_bus.ini (detail bus &lt;&lt; 16 \| TEC &lt;&lt; 8 \| REC) | reviewed | Fault and CBIT detail: value in bits 0-15 |
| `BP_DETAIL_BUS_SHIFT` | `16u` |  | azos_u32 | bit | (type) | design: faults/hal_bus.ini (detail bus &lt;&lt; 16 \| TEC &lt;&lt; 8 \| REC) | reviewed | Fault and CBIT detail: CAN bus index (BP_CAN_A, BP_CAN_B) in bits 16-23 |
| `BP_SEV_INFO` | `0u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 8 (severity 0 info) | imported | Severity: information |
| `BP_SEV_WARNING` | `1u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 8 (severity 1 warning) | imported | Severity: one message lost or rejected; data still valid |
| `BP_SEV_FAULT` | `2u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 8 (severity 2 fault) | imported | Severity: data invalid |
| `BP_SRC_HAL` | `0u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 8 (code group 0x00xx) | imported | Source: HAL interface |
| `BP_SRC_A429` | `1u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 8 (code group 0x01xx) | imported | Source: ARINC 429 receiver or transmitter |
| `BP_SRC_CAN` | `2u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 8 (code group 0x02xx) | imported | Source: CAN controller |
| `BP_SRC_CCDL` | `3u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 8 (code group 0x03xx) | imported | Source: CCDL UART |
| `BP_SRC_SPI` | `4u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 8 (code group 0x04xx) | imported | Source: SPI devices |
| `BP_SRC_I2C` | `5u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 8 (code group 0x05xx) | imported | Source: I2C devices |
| `BP_SRC_DIO` | `6u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 8 (code group 0x06xx) | imported | Source: discretes and frequency input |
| `BP_SRC_CBIT` | `7u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 8 (code group 0x07xx) | imported | Source: continuous built-in test |
| `BP_FLT_GROUP_SHIFT` | `8u` |  | azos_u32 | bit | (type) | icd: docs/icd/avionics-buses.md section 8 (the group in the high byte of the code) | imported | Fault code: group in the high byte |
| `BP_FLT_GROUP_MASK` | `7u` |  | azos_u32 | mask | (type) | icd: avionics-buses.md section 8 (code groups 0x00xx to 0x07xx) | reviewed | Fault code: groups 1..7 |
| `BP_FLT_INDEX_MASK` | `0x3Fu` | 63 | azos_u32 | mask | (type) | design: fault-catalogue.md (hal_bus: index 0-63 in the low byte) | reviewed | Fault code: index in group 0..63 |
| `BP_FLT_GROUP_SLOTS` | `64u` |  | azos_u32 | count | (type) | design: fault-catalogue.md (hal_bus: index 0-63 in the low byte) | reviewed | Fault counters per group |
| `BP_FLT_SLOTS` | `512u` |  | azos_u32 | count | (type) | design: fault-catalogue.md (8 groups of 64 codes) | reviewed | Fault counters |
| `BP_FLT_LOG` | `64u` |  | azos_u32 | ? | (type) | icd: docs/icd/avionics-buses.md section 8 (the last 64 records are kept) | imported | Fault records kept |
| `BP_FLT_REPEAT_US` | `100000u` |  | azos_u32 | us | (type) | icd: docs/icd/avionics-buses.md section 8 (a code is recorded at most every 100 ms) | imported | A repeat of the same code is logged at most this often |
| `BP_ENG1_F_N1` | `0u` |  | azos_u32 | - | 0 .. 2 | icd: docs/icd/avionics-buses.md section 3, message catalogue, field order of engine data 1 | imported | Engine data 1 field index: N1 |
| `BP_ENG1_F_TOT` | `1u` |  | azos_u32 | - | 0 .. 2 | icd: docs/icd/avionics-buses.md section 3, message catalogue, field order of engine data 1 | imported | Engine data 1 field index: turbine outlet temperature |
| `BP_ENG1_F_TORQUE` | `2u` |  | azos_u32 | - | 0 .. 2 | icd: docs/icd/avionics-buses.md section 3, message catalogue, field order of engine data 1 | imported | Engine data 1 field index: torque |
| `BP_ENG2_F_OIL_PRESS` | `0u` |  | azos_u32 | - | 0 .. 2 | icd: docs/icd/avionics-buses.md section 3, message catalogue, field order of engine data 2 | imported | Engine data 2 field index: oil pressure |
| `BP_ENG2_F_OIL_TEMP` | `1u` |  | azos_u32 | - | 0 .. 2 | icd: docs/icd/avionics-buses.md section 3, message catalogue, field order of engine data 2 | imported | Engine data 2 field index: oil temperature |
| `BP_ENG3_F_N2` | `0u` |  | azos_u32 | - | 0 .. 2 | icd: docs/icd/avionics-buses.md section 3, message catalogue, field order of engine data 3 | imported | Engine data 3 field index: N2 |
| `BP_ENG3_F_FUEL_FLOW` | `1u` |  | azos_u32 | - | 0 .. 2 | icd: docs/icd/avionics-buses.md section 3, message catalogue, field order of engine data 3 | imported | Engine data 3 field index: fuel flow |
| `BP_ENG3_F_FUEL_PRESS` | `2u` |  | azos_u32 | - | 0 .. 2 | icd: docs/icd/avionics-buses.md section 3, message catalogue, field order of engine data 3 | imported | Engine data 3 field index: fuel pressure |
| `BP_DRV1_F_MGB_OIL_PRESS` | `0u` |  | azos_u32 | - | 0 .. 2 | icd: docs/icd/avionics-buses.md section 3, message catalogue, field order of drive train 1 | imported | Drive train 1 field index: MGB oil pressure |
| `BP_DRV1_F_MGB_OIL_TEMP` | `1u` |  | azos_u32 | - | 0 .. 2 | icd: docs/icd/avionics-buses.md section 3, message catalogue, field order of drive train 1 | imported | Drive train 1 field index: MGB oil temperature |
| `BP_DRV1_F_TGB_OIL_TEMP` | `2u` |  | azos_u32 | - | 0 .. 2 | icd: docs/icd/avionics-buses.md section 3, message catalogue, field order of drive train 1 | imported | Drive train 1 field index: TGB oil temperature |
| `BP_DRV2_F_VIB_1R` | `0u` |  | azos_u32 | - | 0 .. 2 | icd: docs/icd/avionics-buses.md section 3, message catalogue, field order of drive train 2 | imported | Drive train 2 field index: 1/rev vibration |
| `BP_DRV2_F_VIB_NR` | `1u` |  | azos_u32 | - | 0 .. 2 | icd: docs/icd/avionics-buses.md section 3, message catalogue, field order of drive train 2 | imported | Drive train 2 field index: N/rev vibration |
| `BP_DRV2_F_VIB_TR_SHAFT` | `2u` |  | azos_u32 | - | 0 .. 2 | icd: docs/icd/avionics-buses.md section 3, message catalogue, field order of drive train 2 | imported | Drive train 2 field index: tail-rotor shaft vibration |
| `BP_DRV3_F_MGB_TORQUE` | `0u` |  | azos_u32 | - | 0 .. 2 | icd: docs/icd/avionics-buses.md section 3, message catalogue, field order of drive train 3 | imported | Drive train 3 field index: MGB input torque |
| `BP_DRV3_F_TR_SPEED` | `1u` |  | azos_u32 | - | 0 .. 2 | icd: docs/icd/avionics-buses.md section 3, message catalogue, field order of drive train 3 | imported | Drive train 3 field index: tail gearbox output speed |
| `BP_ADIS_X` | `0u` |  | azos_u32 | - | 0 .. 2 | datasheet: ADIS16470 burst read, X, Y, Z order of the gyro and accelerometer outputs | imported | Index of the X axis in the gyro and accelerometer words of an IMU burst |
| `BP_ADIS_Y` | `1u` |  | azos_u32 | - | 0 .. 2 | datasheet: ADIS16470 burst read, X, Y, Z order of the gyro and accelerometer outputs | imported | Index of the Y axis in the gyro and accelerometer words of an IMU burst |
| `BP_ADIS_Z` | `2u` |  | azos_u32 | - | 0 .. 2 | datasheet: ADIS16470 burst read, X, Y, Z order of the gyro and accelerometer outputs | imported | Index of the Z axis in the gyro and accelerometer words of an IMU burst |
| `BP_HDLC_ESC_BYTES` | `2u` |  | azos_u32 | bytes | 2 .. 2 | standard: RFC 1662 section 4.2 (octet stuffing), as ISO/IEC 13239 | imported | Bytes an escaped byte takes on the wire: BP_HDLC_ESC and the byte XOR BP_HDLC_XOR |
| `HAL_SITL_MAINT_LINES` | `64u` |  | azos_u32 | count | 1 .. 1024 | design: longest maintenance reply (the fault log read-out, one line per record) collected once per simulator step | imported | Maintenance reply lines the SITL HAL buffers for the simulator |
| `BP_FID_EPM` | `124u` |  | azos_u32 | - | 74 .. 127 | icd: docs/icd/avionics-buses.md section 3, message catalogue (electrical data) | reviewed | Function code of the electrical power monitor |
| `BP_DOC_ELEC_V` | `0x3F0u` | 1008 | azos_u32 | - | 0 .. 0x3FFF | icd: docs/icd/avionics-buses.md section 3, message catalogue (electrical data) | reviewed | CAN-B, EPM -> FCC: bus voltage; instances DC BUS 1, DC BUS 2, essential bus, battery bus |
| `BP_DOC_ELEC_A` | `0x3F8u` | 1016 | azos_u32 | - | 0 .. 0x3FFF | icd: docs/icd/avionics-buses.md section 3, message catalogue (electrical data) | reviewed | CAN-B, EPM -> FCC: current; instances generator 1, generator 2, battery (positive: discharging) |
| `BP_DOC_ELEC_SOC` | `0x3FCu` | 1020 | azos_u32 | - | 0 .. 0x3FFF | icd: docs/icd/avionics-buses.md section 3, message catalogue (electrical data) | reviewed | CAN-B, EPM -> FCC: battery state of charge |
| `BP_DOC_ELEC_ST` | `0x3FDu` | 1021 | azos_u32 | - | 0 .. 0x3FFF | icd: docs/icd/avionics-buses.md section 3, message catalogue (electrical data) | reviewed | CAN-B, EPM -> FCC: status word (HAL_ELEC_ST_\*) |
| `BP_ELEC_PERIOD_US` | `200000u` |  | azos_u32 | us (5 Hz) | 6250 .. 1000000 | icd: docs/icd/avionics-buses.md section 3, message catalogue (electrical data) | reviewed | Electrical data messages |
| `BP_SCALE_VOLT` | `0.01f` |  | azos_f32 | V | 0.0 .. 1.0 | icd: docs/icd/avionics-buses.md section 3, message catalogue (electrical data) | reviewed | Voltage LSB |
| `BP_SCALE_AMP` | `0.1f` |  | azos_f32 | A | 0.0 .. 10.0 | icd: docs/icd/avionics-buses.md section 3, message catalogue (electrical data) | reviewed | Current LSB |
| `BP_ELEC_V_COUNT` | `4u` |  | azos_u32 | count | 4 .. 4 | icd: docs/icd/avionics-buses.md section 3, message catalogue (electrical data) | reviewed | Instances of the electrical voltage message |
| `BP_ELEC_V_BUS1` | `0u` |  | azos_u32 | - | 0 .. 3 | icd: docs/icd/avionics-buses.md section 3, message catalogue (electrical data) | reviewed | Electrical voltage instance: DC BUS 1 |
| `BP_ELEC_V_BUS2` | `1u` |  | azos_u32 | - | 0 .. 3 | icd: docs/icd/avionics-buses.md section 3, message catalogue (electrical data) | reviewed | Electrical voltage instance: DC BUS 2 |
| `BP_ELEC_V_ESS` | `2u` |  | azos_u32 | - | 0 .. 3 | icd: docs/icd/avionics-buses.md section 3, message catalogue (electrical data) | reviewed | Electrical voltage instance: essential bus |
| `BP_ELEC_V_BATT` | `3u` |  | azos_u32 | - | 0 .. 3 | icd: docs/icd/avionics-buses.md section 3, message catalogue (electrical data) | reviewed | Electrical voltage instance: battery bus |
| `BP_ELEC_A_COUNT` | `3u` |  | azos_u32 | count | 3 .. 3 | icd: docs/icd/avionics-buses.md section 3, message catalogue (electrical data) | reviewed | Instances of the electrical current message |
| `BP_ELEC_A_GEN1` | `0u` |  | azos_u32 | - | 0 .. 2 | icd: docs/icd/avionics-buses.md section 3, message catalogue (electrical data) | reviewed | Electrical current instance: generator 1 |
| `BP_ELEC_A_GEN2` | `1u` |  | azos_u32 | - | 0 .. 2 | icd: docs/icd/avionics-buses.md section 3, message catalogue (electrical data) | reviewed | Electrical current instance: generator 2 |
| `BP_ELEC_A_BAT` | `2u` |  | azos_u32 | - | 0 .. 2 | icd: docs/icd/avionics-buses.md section 3, message catalogue (electrical data) | reviewed | Electrical current instance: battery (positive: discharging) |
| `BP_FID_ECU` | `76u` |  | azos_u32 | - | 0 .. 127 | icd: docs/icd/engine-bus.md section 1.1 | reviewed | ARINC 825 function code of the engine control units (ATA 76, engine controls) |
| `BP_DOC_ECU_SUP` | `0x500u` | 1280 | azos_u32 | - | 0 .. 0x3FFF | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Data object code of the supervision of engine 1 (engine 2: + 1), sent by the lanes |
| `BP_DOC_ECU_STS1` | `0x580u` | 1408 | azos_u32 | - | 0 .. 0x3FFF | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Data object code of ECU status 1 of engine 1 channel A (+ 2 x engine + channel) |
| `BP_DOC_ECU_STS2` | `0x590u` | 1424 | azos_u32 | - | 0 .. 0x3FFF | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Data object code of ECU status 2 of engine 1 channel A (+ 2 x engine + channel) |
| `BP_ECU_CHANNELS` | `4u` |  | azos_u32 | count | 4 .. 4 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Instances of an ECU status message: two engines x two channels (instance 2 x engine + channel) |
| `BP_ECU_CH_PER_ENG` | `2u` |  | azos_u32 | count | 2 .. 2 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Channels of an engine control unit (A, B) |
| `BP_ECU_STS1_PERIOD_US` | `10000u` |  | azos_u32 | us | 5000 .. 100000 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Transmit interval of ECU status 1 |
| `BP_ECU_STS2_PERIOD_US` | `20000u` |  | azos_u32 | us | 5000 .. 100000 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Transmit interval of ECU status 2 |
| `BP_F_ECU_GROUND` | `0x20u` | 32 | azos_u32 | - | 0x20 .. 0x20 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Supervision flag: on ground |
| `BP_F_ECU_IDLE` | `0x40u` | 64 | azos_u32 | - | 0x40 .. 0x40 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Supervision flag: idle request |
| `BP_F_ECU_INHIBIT` | `0x80u` | 128 | azos_u32 | - | 0x80 .. 0x80 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Supervision flag: start inhibit |
| `BP_F_ECU_CONTROL` | `0x20u` | 32 | azos_u32 | - | 0x20 .. 0x20 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Status 1 flag: the channel is in control |
| `BP_F_ECU_HEALTHY` | `0x40u` | 64 | azos_u32 | - | 0x40 .. 0x40 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Status 1 flag: the channel is healthy |
| `BP_F_ECU_AUTO` | `0x80u` | 128 | azos_u32 | - | 0x80 .. 0x80 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Status 1 flag: the channel governs alone (AUTONOMOUS) |
| `BP_F_ECU_LIMIT` | `0x20u` | 32 | azos_u32 | - | 0x20 .. 0x20 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Status 2 flag: a topping limit acts |
| `BP_F_ECU_REV_PASS` | `0x40u` | 64 | azos_u32 | - | 0x40 .. 0x40 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Status 2 flag: the reversion test has passed since power-up |
| `BP_F_ECU_REV_FAIL` | `0x80u` | 128 | azos_u32 | - | 0x80 .. 0x80 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Status 2 flag: the reversion test failed |
| `BP_ECU_STATE_MASK` | `0x0Fu` | 15 | azos_u32 | - | 0x0F .. 0x0F | icd: docs/icd/engine-bus.md section 1.2 | reviewed | State word of status 1: bits of the engine state |
| `BP_ECU_ABORT_SHIFT` | `4u` |  | azos_u32 | bits | 4 .. 4 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | State word of status 1: shift of the abort reason (4 bits) |
| `BP_ECU_RELIGHT_SHIFT` | `8u` |  | azos_u32 | bits | 8 .. 8 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | State word of status 1: shift of the relight count (4 bits) |
| `BP_ECU_SW_OEI` | `0x1000u` | 4096 | azos_u32 | - | 0x1000 .. 0x1000 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | State word of status 1: OEI ratings in use |
| `BP_ECU_SW_FAILED` | `0x2000u` | 8192 | azos_u32 | - | 0x2000 .. 0x2000 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | State word of status 1: failure latched |
| `BP_ECU_SW_OSP` | `0x4000u` | 16384 | azos_u32 | - | 0x4000 .. 0x4000 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | State word of status 1: N2 overspeed trip latched |
| `BP_ECU_SW_INHIBIT` | `0x8000u` | 32768 | azos_u32 | - | 0x8000 .. 0x8000 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | State word of status 1: start inhibited |
| `BP_ECU_INFO_REV` | `0x2000u` | 8192 | azos_u32 | - | 0x2000 .. 0x2000 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Information word of status 2: the transfer valve reports the reversion |
| `BP_ECU_INFO_TEST` | `0x4000u` | 16384 | azos_u32 | - | 0x4000 .. 0x4000 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Information word of status 2: the reversion test runs |
| `BP_ECU_SUP_F_SEL` | `2u` |  | azos_u32 | - | 2 .. 2 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Field of the supervision that holds the selection word (OEI training in bits 0-1) |
| `BP_ECU_STS_F_WORD` | `0u` |  | azos_u32 | - | 0 .. 0 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Field of ECU status 1 (state word) and status 2 (fault word) |
| `BP_ECU_STS_F_WF` | `1u` |  | azos_u32 | - | 1 .. 1 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Field of ECU status 1 (fuel demand) and status 2 (information word) |
| `BP_ECU_STS_F_REF` | `2u` |  | azos_u32 | - | 2 .. 2 | icd: docs/icd/engine-bus.md section 1.2 | reviewed | Field of ECU status 1 (N2 reference) and status 2 (torque margin) |
| `BP_ECU_DETAIL_READ` | `0x100u` | 256 | azos_u32 | - | 0x100 .. 0x100 | definition | reviewed | Detail of BP_FLT_NULL_ENG_MON from ecu_read: this value + 2 x engine + channel |

### params/hal_vision.ini

Header `hal/include/hal_vision_params.h`; domain airborne, DAL B; 27 parameters. Constants of the vision computer's hardware abstraction (hal_vision.h) and of the sensed-obstacle report it sends to the lanes (hal_vis_report.h, vis_icd.h).

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `HAL_VIS_EYES` | `2u` |  | azos_u32 | count | 2 .. 2 | definition | reviewed | Cameras of the pair |
| `HAL_VIS_AXES` | `3u` |  | azos_u32 | count | 3 .. 3 | definition | reviewed | Components of a vector in space |
| `HAL_VIS_NAV_SOURCES` | `2u` |  | azos_u32 | count | 1 .. 2 | design: HLR-VIS-004 | reviewed | Navigation sources the vision computer receives |
| `HAL_VIS_W` | `480u` |  | azos_u32 | px | 64 .. 4096 | icd: camera pair (docs/design/camera.md) | reviewed | Width of a camera picture |
| `HAL_VIS_H` | `270u` |  | azos_u32 | px | 64 .. 4096 | icd: camera pair (docs/design/camera.md) | reviewed | Height of a camera picture |
| `HAL_VIS_LID_COLS` | `160u` |  | azos_u32 | count | 8 .. 1024 | icd: obstacle lidar (docs/design/night-sensing.md section 4) | assumed | Beams across a lidar scan (columns) |
| `HAL_VIS_LID_ROWS` | `96u` |  | azos_u32 | count | 8 .. 1024 | icd: obstacle lidar (docs/design/night-sensing.md section 4) | assumed | Beams down a lidar scan (rows) |
| `HAL_VIS_LID_BEAMS` | `(HAL_VIS_LID_COLS * HAL_VIS_LID_ROWS)` | 15360 | azos_u32 | count | 64 .. 1048576 | definition | reviewed | Beams of a lidar scan |
| `HAL_VIS_LID_LSB_M` | `0.05f` |  | azos_f32 | m | 0.001 .. 1.0 | icd: obstacle lidar (docs/design/night-sensing.md section 4) | assumed | Range of one count of an echo's range word (a 16-bit word spans 3276 m) |
| `HAL_VIS_LID_AMP_PER_DB` | `4.0f` |  | azos_f32 | 1/dB | 1.0 .. 16.0 | icd: obstacle lidar (docs/design/night-sensing.md section 4) | assumed | Strength code of an echo per dB above the detection threshold |
| `HAL_VIS_LID_AMP_SAT` | `255u` |  | azos_u8 | code | 1 .. 255 | icd: obstacle lidar (docs/design/night-sensing.md section 4) | assumed | Strength code of a saturated echo |
| `HAL_VIS_OBST_MAX` | `8u` |  | azos_u32 | count | 1 .. 8 | icd: avionics-buses.md section 12 | reviewed | Obstacles in one report |
| `HAL_VIS_RPT_VERSION` | `2u` |  | azos_u8 | - | 1 .. 255 | icd: avionics-buses.md section 12 | reviewed | Layout version of the report (2: status bit 7 is the obstacle lidar's, HAL_VIS_ST_LIDAR; a version-1 report is refused) |
| `HAL_VIS_RPT_HDR_BYTES` | `17u` |  | azos_u32 | bytes | 17 .. 17 | icd: avionics-buses.md section 12 | reviewed | Serialised header: version, message counter, frame counter, exposure, age, status, count |
| `HAL_VIS_RPT_REC_BYTES` | `28u` |  | azos_u32 | bytes | 28 .. 28 | icd: avionics-buses.md section 12 | reviewed | Serialised obstacle: identity, confidence, flags, age, latitude, longitude, half length, half width, heading, top |
| `HAL_VIS_RPT_CRC_BYTES` | `4u` |  | azos_u32 | bytes | 4 .. 4 | icd: avionics-buses.md section 12 | reviewed | Serialised CRC-32 |
| `HAL_VIS_RPT_N_BYTE` | `16u` |  | azos_u32 | bytes | 16 .. 16 | icd: avionics-buses.md section 12 | reviewed | Offset of the obstacle count in the serialised header |
| `HAL_VIS_RPT_MAX_BYTES` | `(HAL_VIS_RPT_HDR_BYTES + (HAL_VIS_OBST_MAX * HAL_VIS_RPT_...` | 245 | azos_u32 | bytes | 21 .. 256 | definition | reviewed | Longest serialised report (245 bytes) |
| `HAL_VIS_LAT_MAX` | `1073741824` |  | azos_s32 | - | 1073741824 .. 1073741824 | definition: hal_geo_t | reviewed | Latitude code of the poles (90 deg = 2^30 codes of pi / 2^31 rad) |
| `HAL_VIS_SIZE_MAX` | `1500.0f` |  | azos_f32 | m | 1.0 .. 10000.0 | icd: avionics-buses.md section 12 | reviewed | Largest half length or half width of a sensed obstacle |
| `HAL_VIS_HDG_MAX` | `180.0f` |  | azos_f32 | deg | 180.0 .. 180.0 | icd: avionics-buses.md section 12 | reviewed | Heading of the length axis: from 0 to below this (a box is the same turned by 180 deg) |
| `HAL_VIS_TOP_MIN` | `(-1000.0f)` | -1000.0 | azos_f32 | m | -1000.0 .. -1000.0 | icd: avionics-buses.md section 12 | reviewed | Lowest top of a sensed obstacle above mean sea level |
| `HAL_VIS_TOP_MAX` | `10000.0f` |  | azos_f32 | m | 10000.0 .. 10000.0 | icd: avionics-buses.md section 12 | reviewed | Highest top of a sensed obstacle above mean sea level |
| `HAL_VIS_CONF_MAX` | `100u` |  | azos_u8 | % | 100 .. 100 | definition | reviewed | Largest confidence |
| `HAL_VIS_LINK_ADDR` | `0xB0u` | 176 | azos_u8 | - | (type) | icd: avionics-buses.md section 12 | reviewed | HDLC address of the vision computer's frames |
| `HAL_VIS_LINK_CH` | `0u` |  | azos_u8 | - | (type) | icd: avionics-buses.md section 12 | reviewed | HDLC channel of the report |
| `HAL_VIS_LINK_BPS` | `1000000u` |  | azos_u32 | bit/s | 9600 .. 10000000 | icd: avionics-buses.md section 12 | reviewed | Bit rate of the vision computer's RS-422 link to each lane |

### params/kernel.ini

Header `kernel/include/azos/azos_limits.h`; domain airborne, DAL A; 45 parameters. AZOS build-time limits, time base and kernel constants.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `AZOS_TICK_US` | `625u` |  | azos_u32 | us | (type) | design: build option | imported | Length of one tick in microseconds |
| `AZOS_TICKS_PER_MINOR` | `10u` |  | azos_u32 | ? | 0 .. 16 | design: docs/design/control-law-design.md section 2.2 (time base), 10 ticks per minor frame | imported | Ticks in one minor frame |
| `AZOS_MINORS_PER_MAJOR` | `4u` |  | azos_u32 | ? | 0 .. 16 | design: docs/design/control-law-design.md section 2.2 (time base), 4 minor frames per major frame | imported | Minor frames in one major frame |
| `AZOS_MAX_PARTITIONS` | `8u` |  | azos_u32 | count | (type) | design: build option | imported | Largest number of partitions in a configuration |
| `AZOS_MAX_PROCESSES` | `32u` |  | azos_u32 | count | (type) | design: build option | imported | Largest number of time-triggered processes in a configuration |
| `AZOS_MAX_SLACK` | `8u` |  | azos_u32 | count | (type) | design: build option | imported | Largest number of slack (background) processes in a configuration |
| `AZOS_MAX_PORTS` | `32u` |  | azos_u32 | count | (type) | design: build option | imported | Largest number of communication ports in a configuration |
| `AZOS_PORT_POOL_BYTES` | `16384u` |  | azos_u32 | bytes | (type) | design: build option | imported | Bytes of static storage shared by all port buffers |
| `AZOS_LOG_DEPTH` | `64u` |  | azos_u32 | count | (type) | assumed | assumed | Entries in the health-monitor event log |
| `AZOS_SLACK_LIMIT_US` | `440u` |  | azos_u32 | us | (type) | design: build option | imported | Part of each tick, in microseconds, after which no slack process is started (70 %) |
| `AZOS_MAX_SCHEDULES` | `4u` |  | azos_u32 | count | (type) | standard: ARINC 653 Part 2 | imported | Largest number of module schedules in a configuration |
| `AZOS_MAX_REGIONS` | `16u` |  | azos_u32 | count | (type) | design: build option | imported | Largest number of memory regions in a configuration |
| `AZOS_CBIT_CRC_BYTES` | `128u` |  | azos_u32 | bytes | (type) | design: build option | imported | Bytes covered by one step of a CBIT CRC check |
| `AZOS_CBIT_RAM_WORDS` | `16u` |  | azos_u32 | - | 0 .. 64 | design: build option | imported | 32-bit words covered by one step of the CBIT RAM test |
| `AZOS_CBIT_PERIOD_RAM` | `1u` |  | azos_u32 | in ticks | (type) | design: build option | imported | Shortest interval between two steps of each CBIT test |
| `AZOS_CBIT_PERIOD_CODE` | `1u` |  | azos_u32 | in ticks | (type) | design: build option | imported | Shortest interval between two steps of each CBIT test |
| `AZOS_CBIT_PERIOD_CONFIG` | `2u` |  | azos_u32 | in ticks | (type) | design: build option | imported | Shortest interval between two steps of each CBIT test |
| `AZOS_CBIT_PERIOD_CPU` | `40u` |  | azos_u32 | in ticks | (type) | design: build option | imported | Shortest interval between two steps of each CBIT test |
| `AZOS_CBIT_PERIOD_TIMER` | `40u` |  | azos_u32 | in ticks | (type) | design: build option | imported | Shortest interval between two steps of each CBIT test |
| `AZOS_CBIT_PERIOD_WDG` | `40u` |  | azos_u32 | in ticks | (type) | design: build option | imported | Shortest interval between two steps of each CBIT test |
| `AZOS_CBIT_PERIOD_STACK` | `160u` |  | azos_u32 | in ticks | (type) | design: build option | imported | Shortest interval between two steps of each CBIT test |
| `AZOS_CBIT_PERIOD_TRAP` | `160u` |  | azos_u32 | in ticks | (type) | design: build option | imported | Shortest interval between two steps of each CBIT test |
| `AZOS_CBIT_TIMER_TOL_US` | `625u` |  | azos_u32 | us | (type) | design: build option | imported | Largest difference between tick time and the port's reference clock over one check |
| `AZOS_FAULT_LOG_DEPTH` | `64u` |  | azos_u32 | count | (type) | assumed | assumed | Records held by the fault log in RAM |
| `AZOS_FAULT_ACTIVE_MAX` | `32u` |  | azos_u32 | count | (type) | assumed | assumed | Entries of the active-fault table |
| `AZOS_MAX_APP_FAULTS` | `512u` |  | azos_u32 | count | (type) | design: build option | imported | Largest number of entries of an application fault catalogue |
| `AZOS_FAULT_NVM_DEPTH_MAX` | `64u` |  | azos_u32 | count | (type) | design: build option | imported | Largest number of records of the fault log in non-volatile memory |
| `AZOS_STACK_GUARD_BYTES` | `64u` |  | azos_u32 | bytes | (type) | analysis: Bytes of stack painted beyond a process's stack budget, so that an... | imported | Bytes of stack painted beyond a process's stack budget, so that an overrun is seen |
| `AZOS_GUARD_PATTERN` | `0x5AFEC0DEu` | 1526644958 | azos_u32 | - | (type) | definition: any pattern unlikely to be written by accident (HLR-AZOS-047) | reviewed | Pattern of the guard words at both ends of the AZOS instance |
| `AZOS_CBIT_WDG_MIN_US` | `(AZOS_MAJOR_US / 2u)` | 12500 | azos_u32 | us | (type) | design: HLR-AZOS-045 (half to twice the major frame) | reviewed | Watchdog service window: shortest and longest interval between two services |
| `AZOS_CBIT_WDG_MAX_US` | `(AZOS_MAJOR_US * 2u)` | 50000 | azos_u32 | us | (type) | design: HLR-AZOS-045 (half to twice the major frame) | reviewed | Watchdog service window: shortest and longest interval between two services |
| `AZOS_CBIT_WORD_BYTES` | `4u` |  | azos_u32 | bytes | (type) | definition: bytes of a 32-bit word | imported | Bytes of one RAM test word |
| `AZOS_CBIT_CPU_CHECKS` | `16u` |  | azos_u32 | count | (type) | design: the known-answer checks of azos_cbit.c (KAT_\* enumeration, checked by a static assertion) | imported | Number of known-answer checks of the CBIT processor test |
| `AZOS_MARCH_ZERO` | `0x00000000u` | 0 | azos_u32 | - | (type) | standard: March C- memory test (A. J. van de Goor), all-zero data background | imported | Word patterns of the March C- test |
| `AZOS_MARCH_ONE` | `0xFFFFFFFFu` | 4294967295 | azos_u32 | - | (type) | standard: March C- memory test (A. J. van de Goor), all-one data background | imported | Word patterns of the March C- test |
| `AZOS_PORT_SLOT_HEADER` | `2u` |  | azos_u32 | bytes | (type) | definition: the azos_u16 length stored before each queuing-port message | reviewed | Bytes of the length field that precedes each queuing-port message slot |
| `AZOS_CFG_FIXED_TABLES` | `8u` |  | azos_u32 | ? | (type) | design: the fixed configuration tables of azos_integrity.c (CFG_TABLE_\* enumeration, checked by a static assertion) | imported | Configuration tables covered by the configuration CRC before the per-partition ones |
| `AZOS_MINOR_US` | `(AZOS_TICK_US * AZOS_TICKS_PER_MINOR)` | 6250 | azos_s32 | us | (type) | design: docs/design/control-law-design.md section 2.2 (time base), minor frame 6.25 ms | imported | Microseconds in one minor frame |
| `AZOS_MAJOR_US` | `(AZOS_MINOR_US * AZOS_MINORS_PER_MAJOR)` | 25000 | azos_s32 | us | (type) | design: docs/design/control-law-design.md section 2.2 (time base), major frame 25 ms | imported | Microseconds in one major frame |
| `AZOS_MINOR_MASK_ALL` | `((azos_u16)((1u << AZOS_MINORS_PER_MAJOR) - 1u))` | 15 | azos_u32 | - | (type) | definition: one bit per minor frame of the major frame | imported | Bits of a minor-frame mask that name existing minor frames |
| `AZOS_TICK_MASK_ALL` | `((azos_u16)((1u << AZOS_TICKS_PER_MINOR) - 1u))` | 1023 | azos_u32 | - | (type) | definition: one bit per tick of the minor frame | imported | Bits of a window mask that name existing ticks |
| `AZOS_CONFIG_FORMAT` | `2u` |  | azos_u32 | - | 1 .. 65535 | definition: layout version of azos_config_t (azos.h), checked by azos_init (LLR-AZOS-CFG-413); version 2 is the layout with module schedules and memory regions | imported | Configuration format accepted by this kernel (azos_config_t.format) |
| `AZOS_PCT10_FULL` | `1000u` |  | azos_u32 | 0.1 % | 1000 .. 1000 | definition: 100 % = 1000 tenths of a percent | imported | A whole processor in tenths of a percent: the scale of the loads and partition shares |
| `AZOS_RAM_TEST_INVALID` | `(-2)` |  | azos_s32 | - | -2 .. -2 | definition: LLR-AZOS-INT-004; word indices are 0 or more and -1 means every word passed | imported | azos_ram_test result for a NULL accessor, a missing read or write function or zero words |
| `AZOS_FAULT_FLUSH_MAX` | `(AZOS_FAULT_LOG_DEPTH + 2u)` | 66 | azos_u32 | count | (type) | design: LLR-AZOS-FLT-036 | imported | Most NVM record writes one azos_fault_flush tries |

### params/kernel_cbit.ini

Header `kernel/include/azos/azos_cbit_params.h`; domain airborne, DAL A; 61 parameters. Constants of the continuous built-in tests (azos_cbit.c): fault detail layout, watchdog and stack coverage counts, and the operands and known answers of the processor known-answer test.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `AZOS_CBIT_RAM_AREA_SHIFT` | `24u` |  | azos_u32 | bits | 0 .. 31 | definition: detail layout of AZOS_FLT_CBIT_RAM in faults/kernel.ini (area x 2^24 + byte offset) | imported | Position of the RAM area index in the detail of an AZOS_FLT_CBIT_RAM record |
| `AZOS_CBIT_RAM_OFFSET_MASK` | `0x00FFFFFFu` | 16777215 | azos_u32 | - | (type) | definition: detail layout of AZOS_FLT_CBIT_RAM in faults/kernel.ini | imported | Bits of the byte offset in the detail of an AZOS_FLT_CBIT_RAM record |
| `AZOS_CBIT_WDG_MIN_SERVICES` | `2u` |  | azos_u32 | count | 2 .. 2 | definition: an interval needs two services | imported | Watchdog services seen before the service interval is checked |
| `AZOS_CBIT_STACK_GUARDS` | `2u` |  | azos_u32 | count | 2 .. 2 | definition: struct azos guard_head and guard_tail (azos.h) | imported | Guard words of the AZOS instance counted in the stack test coverage |
| `AZOS_KAT_X` | `0x12345678u` | 305419896 | azos_u32 | - | (type) | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | First 32-bit integer operand |
| `AZOS_KAT_Y` | `0x9ABCDEF0u` | 2596069104 | azos_u32 | - | (type) | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | Second 32-bit integer operand |
| `AZOS_KAT_CHECKER_A` | `0xAAAAAAAAu` | 2863311530 | azos_u32 | - | (type) | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | Checkerboard word of the register check (odd bits set) |
| `AZOS_KAT_CHECKER_B` | `0x55555555u` | 1431655765 | azos_u32 | - | (type) | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | Checkerboard word of the register check (even bits set), complement of AZOS_KAT_CHECKER_A |
| `AZOS_KAT_ORDER_WORD` | `0x01020304u` | 16909060 | azos_u32 | - | (type) | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | Word whose first byte in memory shows the processor's byte order |
| `AZOS_KAT_ORDER_LSB` | `0x04u` | 4 | azos_u32 | - | (type) | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | Least significant byte of AZOS_KAT_ORDER_WORD (first in memory when little-endian) |
| `AZOS_KAT_ORDER_MSB` | `0x01u` | 1 | azos_u32 | - | (type) | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | Most significant byte of AZOS_KAT_ORDER_WORD (first in memory when big-endian) |
| `AZOS_KAT_SN` | `(-7)` |  | azos_s32 | - | (type) | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | Signed dividend |
| `AZOS_KAT_SD` | `2` |  | azos_s32 | - | (type) | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | Signed divisor |
| `AZOS_KAT_QA` | `0x0123456789ABCDEFuLL` | 81985529216486895 | azos_u64 | - | (type) | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | First 64-bit operand |
| `AZOS_KAT_QB` | `0xFEDCBA9876543211uLL` | 18364758544493064721 | azos_u64 | - | (type) | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | Second 64-bit operand, 2^64 - AZOS_KAT_QA |
| `AZOS_KAT_FA` | `1.5f` |  | azos_f32 | - | any | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | First binary32 operand |
| `AZOS_KAT_FB` | `2.25f` |  | azos_f32 | - | any | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | Second binary32 operand |
| `AZOS_KAT_DA` | `10.0` |  | azos_f64 | - | any | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | First binary64 operand |
| `AZOS_KAT_DB` | `4.0` |  | azos_f64 | - | any | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | Second binary64 operand |
| `AZOS_KAT_SHIFT_NIBBLE` | `4u` |  | azos_u32 | bits | 1 .. 31 | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | Short shift of check 4 |
| `AZOS_KAT_SHIFT_BYTE` | `8u` |  | azos_u32 | bits | 1 .. 31 | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | Byte shift of check 4 |
| `AZOS_KAT_ROTATE` | `13u` |  | azos_u32 | bits | 1 .. 31 | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | Left rotation of check 5 |
| `AZOS_KAT_SHIFT_WIDE` | `36u` |  | azos_u32 | bits | 33 .. 63 | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | 64-bit right shift across the word boundary of check 10 |
| `AZOS_KAT_SHIFT_MID` | `20u` |  | azos_u32 | bits | 1 .. 31 | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | 64-bit left shift of check 10 |
| `AZOS_KAT_DIV3` | `3u` |  | azos_u32 | - | (type) | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | Divisor of checks 8 and 11 |
| `AZOS_KAT_MOD7` | `7u` |  | azos_u32 | - | (type) | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | Divisor of the remainder of check 8 |
| `AZOS_KAT_POW2_32` | `0x100000000uLL` | 4294967296 | azos_u64 | - | (type) | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | 2^32, divisor of the 64-bit remainder of check 11 |
| `AZOS_KAT_TRUNC_SCALE` | `1.25` |  | azos_f64 | - | any | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | Factor of the binary64 to integer conversion of check 13 |
| `AZOS_KAT_DENORMAL_SCALE` | `0.5f` |  | azos_f32 | - | any | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | Factor that takes the smallest normal number into the denormal range (check 14) |
| `AZOS_KAT_DENORMAL_UNSCALE` | `2.0f` |  | azos_f32 | - | any | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | Inverse of AZOS_KAT_DENORMAL_SCALE: brings the denormal back to the smallest normal |
| `AZOS_KAT_DENORMAL_SCALE64` | `0.5` |  | azos_f64 | - | any | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | binary64 counterpart of AZOS_KAT_DENORMAL_SCALE |
| `AZOS_KAT_DENORMAL_UNSCALE64` | `2.0` |  | azos_f64 | - | any | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | binary64 counterpart of AZOS_KAT_DENORMAL_UNSCALE |
| `AZOS_KAT_OVERFLOW_SCALE` | `2.0f` |  | azos_f32 | - | any | design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013) | imported | Factor that takes AZOS_F32_MAX to infinity (check 15) |
| `AZOS_KAT_X_PLUS_Y` | `0xACF13568u` | 2901489000 | azos_u32 | - | (type) | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | AZOS_KAT_X + AZOS_KAT_Y modulo 2^32 |
| `AZOS_KAT_Y_MINUS_X` | `0x88888878u` | 2290649208 | azos_u32 | - | (type) | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | AZOS_KAT_Y - AZOS_KAT_X |
| `AZOS_KAT_X_AND_Y` | `0x12345670u` | 305419888 | azos_u32 | - | (type) | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | AZOS_KAT_X AND AZOS_KAT_Y |
| `AZOS_KAT_X_OR_Y` | `0x9ABCDEF8u` | 2596069112 | azos_u32 | - | (type) | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | AZOS_KAT_X OR AZOS_KAT_Y |
| `AZOS_KAT_X_XOR_Y` | `0x88888888u` | 2290649224 | azos_u32 | - | (type) | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | AZOS_KAT_X XOR AZOS_KAT_Y |
| `AZOS_KAT_NOT_X` | `0xEDCBA987u` | 3989547399 | azos_u32 | - | (type) | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | NOT AZOS_KAT_X |
| `AZOS_KAT_U32_MSB` | `0x80000000u` | 2147483648 | azos_u32 | - | (type) | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | One shifted to bit 31 |
| `AZOS_KAT_X_SHL` | `0x23456780u` | 591751040 | azos_u32 | - | (type) | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | AZOS_KAT_X shifted left by AZOS_KAT_SHIFT_NIBBLE |
| `AZOS_KAT_X_SHR` | `0x00123456u` | 1193046 | azos_u32 | - | (type) | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | AZOS_KAT_X shifted right by AZOS_KAT_SHIFT_BYTE |
| `AZOS_KAT_X_ROTL` | `0x8ACF0246u` | 2328822342 | azos_u32 | - | (type) | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | AZOS_KAT_X rotated left by AZOS_KAT_ROTATE |
| `AZOS_KAT_ONES_SQUARED` | `0xFFFFFFFE00000001uLL` | 18446744065119617025 | azos_u64 | - | (type) | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | (2^32 - 1) x (2^32 - 1), the full 64-bit product |
| `AZOS_KAT_X_TIMES_Y` | `0x242D2080u` | 606937216 | azos_u32 | - | (type) | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | AZOS_KAT_X x AZOS_KAT_Y modulo 2^32 |
| `AZOS_KAT_ONES_DIV3` | `0x55555555u` | 1431655765 | azos_u32 | - | (type) | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | (2^32 - 1) / AZOS_KAT_DIV3 |
| `AZOS_KAT_ONES_MOD7` | `3u` |  | azos_u32 | - | (type) | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | (2^32 - 1) modulo AZOS_KAT_MOD7 |
| `AZOS_KAT_SN_DIV_SD` | `(-3)` |  | azos_s32 | - | (type) | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | AZOS_KAT_SN / AZOS_KAT_SD, truncated toward zero |
| `AZOS_KAT_SN_MOD_SD` | `(-1)` |  | azos_s32 | - | (type) | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | AZOS_KAT_SN % AZOS_KAT_SD (sign of the dividend) |
| `AZOS_KAT_QA_SHR` | `0x123456uLL` | 1193046 | azos_u64 | - | (type) | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | AZOS_KAT_QA shifted right by AZOS_KAT_SHIFT_WIDE |
| `AZOS_KAT_QA_SHL` | `0x56789ABCDEF00000uLL` | 6230900220451880960 | azos_u64 | - | (type) | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | AZOS_KAT_QA shifted left by AZOS_KAT_SHIFT_MID modulo 2^64 |
| `AZOS_KAT_U64_DIV_ONES` | `0x100000001uLL` | 4294967297 | azos_u64 | - | (type) | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | (2^64 - 1) / (2^32 - 1) |
| `AZOS_KAT_QA_LOW` | `0x89ABCDEFuLL` | 2309737967 | azos_u64 | - | (type) | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | AZOS_KAT_QA modulo 2^32 |
| `AZOS_KAT_FA_TIMES_FB` | `3.375f` |  | azos_f32 | - | any | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | AZOS_KAT_FA x AZOS_KAT_FB |
| `AZOS_KAT_FA_PLUS_FB` | `3.75f` |  | azos_f32 | - | any | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | AZOS_KAT_FA + AZOS_KAT_FB |
| `AZOS_KAT_FB_MINUS_FA` | `0.75f` |  | azos_f32 | - | any | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | AZOS_KAT_FB - AZOS_KAT_FA |
| `AZOS_KAT_FB_DIV_FA` | `1.5f` |  | azos_f32 | - | any | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | AZOS_KAT_FB / AZOS_KAT_FA |
| `AZOS_KAT_DA_DIV_DB` | `2.5` |  | azos_f64 | - | any | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | AZOS_KAT_DA / AZOS_KAT_DB |
| `AZOS_KAT_DA_TIMES_DB` | `40.0` |  | azos_f64 | - | any | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | AZOS_KAT_DA x AZOS_KAT_DB |
| `AZOS_KAT_DA_MINUS_DB` | `6.0` |  | azos_f64 | - | any | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | AZOS_KAT_DA - AZOS_KAT_DB |
| `AZOS_KAT_TRUNC_RESULT` | `12` |  | azos_s32 | - | (type) | definition: exact result of the operation, computed independently (Python, arbitrary precision) | imported | AZOS_KAT_DA x AZOS_KAT_TRUNC_SCALE (12.5) converted to an integer (truncation) |

### params/kernel_faults.ini

Header `kernel/include/azos/azos_fault_params.h`; domain airborne, DAL A; 38 parameters. Parameters of azos_faults.h (constants that are not catalogue entries).

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `AZOS_FAULT_HAL_FIRST` | `0x1000u` | 4096 | azos_u32 | - | (type) | design: fault-catalogue.md (kernel range 0x0001-0x0FFF) | reviewed | First code of the HAL catalogue; codes below belong to the kernel |
| `AZOS_FAULT_APP_FIRST` | `0x2000u` | 8192 | azos_u32 | - | (type) | design: fault-catalogue.md (FCS codes written as 0x2000 + code) | reviewed | First code of the flight software catalogue |
| `AZOS_FAULT_APP_LAST` | `0x7FFFu` | 32767 | azos_u32 | - | (type) | design: fault-catalogue.md (FCS codes 1-24575 at 0x2000 + code) | reviewed | Last code of the flight software catalogue |
| `AZOS_FAULT_UNKNOWN_SEV` | `AZOS_SEV_WARNING` |  | azos_s32 | - | (type) | assumed | assumed | Severity given to a fault whose code is in no catalogue |
| `AZOS_FLT_REPORTED_FIRST` | `0x0080u` | 128 | azos_u32 | - | (type) | definition: first code of the reported-error block of faults/kernel.ini (AZOS_FLT_REPORTED_BUDGET, 0x0080) | reviewed | Code of an error reported through azos_hm_report: this plus the error class |
| `AZOS_FLT_DETAIL_WRITE` | `0x100u` | 256 | azos_u32 | - | (type) | design: fault-catalogue.md (memory faults: region, +0x100 for a write) | reviewed | Detail flag of a memory fault: the refused access was a write |
| `AZOS_FLT_DETAIL_GUARD` | `0x100u` | 256 | azos_u32 | - | (type) | design: fault-catalogue.md (CBIT stack fault: guard word lost, 0x100+) | reviewed | Detail flag of a CBIT stack fault: a guard word, not a process, failed |
| `AZOS_FLT_NO_REGION` | `0xFFu` | 255 | azos_u32 | - | (type) | assumed | assumed | Region detail of a memory fault when no region is involved |
| `AZOS_SRC_LANE_SHIFT` | `12u` |  | azos_u32 | bit | (type) | icd: ground-station-protocol.md (src = lane &lt;&lt; 12 \| partition &lt;&lt; 8 \| process) | reviewed | Bit position of the lane (module) number in a fault source |
| `AZOS_SRC_PART_SHIFT` | `8u` |  | azos_u32 | bit | (type) | icd: ground-station-protocol.md (src = lane &lt;&lt; 12 \| partition &lt;&lt; 8 \| process) | reviewed | Bit position of the partition in a fault source |
| `AZOS_SRC_NIBBLE` | `0x0Fu` | 15 | azos_u32 | - | (type) | icd: ground-station-protocol.md (src = lane &lt;&lt; 12 \| partition &lt;&lt; 8 \| process) | reviewed | Mask of the lane and partition parts of a fault source, after the shift |
| `AZOS_SRC_PROC_MASK` | `0xFFu` | 255 | azos_u32 | mask | (type) | icd: ground-station-protocol.md (src = lane &lt;&lt; 12 \| partition &lt;&lt; 8 \| process; process 255: none) | reviewed | Mask of the process part of a fault source |
| `AZOS_SRC_NO_PART` | `0x0Fu` | 15 | azos_u32 | - | (type) | icd: ground-station-protocol.md (partition 15: the module) | reviewed | Partition part of a fault source when no partition was running |
| `AZOS_MAX_MODULE_ID` | `15u` |  | azos_u32 | - | (type) | definition: largest value of the 4-bit lane field of a fault source | reviewed | Largest lane (module) number |
| `AZOS_FAULT_REC_BYTES` | `26u` |  | azos_u32 | bytes | (type) | design: field order of LLR-AZOS-FLT-005, packed, with the sizes time 8, code 2, severity 1, zero 1, source 2, file 2, function 2, line 2, detail 4, CRC 2 bytes | imported | Encoded record, little-endian, 26 bytes: |
| `AZOS_FAULT_REC_CRC_BYTES` | `24u` |  | azos_u32 | bytes | (type) | design: CRC over the record before the CRC, LLR-AZOS-FLT-007 | imported | Bytes of an encoded record covered by its CRC |
| `AZOS_FAULT_REC_TIME` | `0u` |  | azos_u32 | - | (type) | design: field order of LLR-AZOS-FLT-005, packed, with the sizes time 8, code 2, severity 1, zero 1, source 2, file 2, function 2, line 2, detail 4, CRC 2 bytes | imported | Byte offsets of the encoded record fields |
| `AZOS_FAULT_REC_CODE` | `8u` |  | azos_u32 | - | (type) | design: field order of LLR-AZOS-FLT-005, packed, with the sizes time 8, code 2, severity 1, zero 1, source 2, file 2, function 2, line 2, detail 4, CRC 2 bytes | imported | Byte offsets of the encoded record fields |
| `AZOS_FAULT_REC_SEV` | `10u` |  | azos_u32 | - | (type) | design: field order of LLR-AZOS-FLT-005, packed, with the sizes time 8, code 2, severity 1, zero 1, source 2, file 2, function 2, line 2, detail 4, CRC 2 bytes | imported | Byte offsets of the encoded record fields |
| `AZOS_FAULT_REC_RESERVED` | `11u` |  | azos_u32 | - | (type) | design: field order of LLR-AZOS-FLT-005, packed, with the sizes time 8, code 2, severity 1, zero 1, source 2, file 2, function 2, line 2, detail 4, CRC 2 bytes | imported | Byte offsets of the encoded record fields |
| `AZOS_FAULT_REC_SOURCE` | `12u` |  | azos_u32 | - | (type) | design: field order of LLR-AZOS-FLT-005, packed, with the sizes time 8, code 2, severity 1, zero 1, source 2, file 2, function 2, line 2, detail 4, CRC 2 bytes | imported | Byte offsets of the encoded record fields |
| `AZOS_FAULT_REC_FILE` | `14u` |  | azos_u32 | - | (type) | design: field order of LLR-AZOS-FLT-005, packed, with the sizes time 8, code 2, severity 1, zero 1, source 2, file 2, function 2, line 2, detail 4, CRC 2 bytes | imported | Byte offsets of the encoded record fields |
| `AZOS_FAULT_REC_FUNC` | `16u` |  | azos_u32 | - | (type) | design: field order of LLR-AZOS-FLT-005, packed, with the sizes time 8, code 2, severity 1, zero 1, source 2, file 2, function 2, line 2, detail 4, CRC 2 bytes | imported | Byte offsets of the encoded record fields |
| `AZOS_FAULT_REC_LINE` | `18u` |  | azos_u32 | - | (type) | design: field order of LLR-AZOS-FLT-005, packed, with the sizes time 8, code 2, severity 1, zero 1, source 2, file 2, function 2, line 2, detail 4, CRC 2 bytes | imported | Byte offsets of the encoded record fields |
| `AZOS_FAULT_REC_DETAIL` | `20u` |  | azos_u32 | - | (type) | design: field order of LLR-AZOS-FLT-005, packed, with the sizes time 8, code 2, severity 1, zero 1, source 2, file 2, function 2, line 2, detail 4, CRC 2 bytes | imported | Byte offsets of the encoded record fields |
| `AZOS_FAULT_REC_CRC` | `24u` |  | azos_u32 | - | (type) | design: field order of LLR-AZOS-FLT-005, packed, with the sizes time 8, code 2, severity 1, zero 1, source 2, file 2, function 2, line 2, detail 4, CRC 2 bytes and LLR-AZOS-FLT-007 | imported | Byte offsets of the encoded record fields |
| `AZOS_FAULT_NVM_HDR_BYTES` | `16u` |  | azos_u32 | bytes | (type) | design: field order of LLR-AZOS-FLT-030, packed, with the sizes magic 4, format 2, depth 2, records written 4, zero 2, CRC 2 bytes | imported | Header of the fault log in non-volatile memory, little-endian, 16 bytes: magic (0-3), format (4-5), depth in records (6-7), records ever written (8-11), 0 (12-13), CRC-16 of bytes 0-13 (14-15) |
| `AZOS_FAULT_NVM_HDR_MAGIC` | `0u` |  | azos_u32 | - | (type) | design: field order of LLR-AZOS-FLT-030, packed, with the sizes magic 4, format 2, depth 2, records written 4, zero 2, CRC 2 bytes | imported | Header of the fault log in non-volatile memory, little-endian, 16 bytes: magic (0-3), format (4-5), depth in records (6-7), records ever written (8-11), 0 (12-13), CRC-16 of bytes 0-13 (14-15) |
| `AZOS_FAULT_NVM_HDR_FORMAT` | `4u` |  | azos_u32 | - | (type) | design: field order of LLR-AZOS-FLT-030, packed, with the sizes magic 4, format 2, depth 2, records written 4, zero 2, CRC 2 bytes | imported | Header of the fault log in non-volatile memory, little-endian, 16 bytes: magic (0-3), format (4-5), depth in records (6-7), records ever written (8-11), 0 (12-13), CRC-16 of bytes 0-13 (14-15) |
| `AZOS_FAULT_NVM_HDR_DEPTH` | `6u` |  | azos_u32 | - | (type) | design: field order of LLR-AZOS-FLT-030, packed, with the sizes magic 4, format 2, depth 2, records written 4, zero 2, CRC 2 bytes | imported | Header of the fault log in non-volatile memory, little-endian, 16 bytes: magic (0-3), format (4-5), depth in records (6-7), records ever written (8-11), 0 (12-13), CRC-16 of bytes 0-13 (14-15) |
| `AZOS_FAULT_NVM_HDR_WRITTEN` | `8u` |  | azos_u32 | - | (type) | design: field order of LLR-AZOS-FLT-030, packed, with the sizes magic 4, format 2, depth 2, records written 4, zero 2, CRC 2 bytes | imported | Header of the fault log in non-volatile memory, little-endian, 16 bytes: magic (0-3), format (4-5), depth in records (6-7), records ever written (8-11), 0 (12-13), CRC-16 of bytes 0-13 (14-15) |
| `AZOS_FAULT_NVM_HDR_RESERVED` | `12u` |  | azos_u32 | - | (type) | design: field order of LLR-AZOS-FLT-030, packed, with the sizes magic 4, format 2, depth 2, records written 4, zero 2, CRC 2 bytes | imported | Header of the fault log in non-volatile memory, little-endian, 16 bytes: magic (0-3), format (4-5), depth in records (6-7), records ever written (8-11), 0 (12-13), CRC-16 of bytes 0-13 (14-15) |
| `AZOS_FAULT_NVM_HDR_CRC` | `14u` |  | azos_u32 | - | (type) | design: field order of LLR-AZOS-FLT-030, packed, with the sizes magic 4, format 2, depth 2, records written 4, zero 2, CRC 2 bytes | imported | Header of the fault log in non-volatile memory, little-endian, 16 bytes: magic (0-3), format (4-5), depth in records (6-7), records ever written (8-11), 0 (12-13), CRC-16 of bytes 0-13 (14-15) |
| `AZOS_FAULT_NVM_MAGIC` | `0x4B465A41u` | 1262901825 | azos_u32 | - | (type) | definition: "AZFK" in ASCII, little-endian | reviewed | Magic number of the header |
| `AZOS_FAULT_NVM_FORMAT` | `1u` |  | azos_u32 | - | (type) | definition: first format of the AZOS NVM fault log (LLR-AZOS-FLT-030) | reviewed | Format of the non-volatile fault log |
| `AZOS_CRC16_INIT` | `0xFFFFu` | 65535 | azos_u32 | ? | (type) | standard: CRC catalogue CRC-16/IBM-3740 (CRC-16/CCITT-FALSE: init 0xFFFF, check 0x29B1) | imported | CRC-16/CCITT-FALSE: polynomial 0x1021, initial value 0xFFFF, no reflection, no final XOR |
| `AZOS_CRC16_POLY` | `0x1021u` | 4129 | azos_u32 | ? | (type) | standard: CRC catalogue CRC-16/IBM-3740 (CRC-16/CCITT-FALSE: poly 0x1021) | imported | CRC-16/CCITT-FALSE: polynomial 0x1021, initial value 0xFFFF, no reflection, no final XOR |
| `AZOS_FAULT_NAME_MAX` | `64u` |  | azos_u32 | count | (type) | analysis: longer than the longest function name of the airborne code (29 characters, azos_partition_apply_restarts) | reviewed | Longest function name covered by the name CRC, characters |

### params/mon.ini

Header `apps/monitor/mon_params.h`; domain airborne, DAL A; 122 parameters. Parameters of the lane monitor (apps/monitor): frame, sensor scaling and checks, the direct law at the centre of the band, the band, its debounce and masks, the self-tests and the monitor link frames.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `MON_FRAME_US` | `5000u` |  | azos_u32 | us | 1000 .. 20000 | design: docs/design/lane-monitor.md section 2 | reviewed | Frame of the lane monitor (200 Hz) |
| `MON_FRAME_MS` | `5u` |  | azos_u32 | ms | 1 .. 20 | design: docs/design/lane-monitor.md section 2 | reviewed | MON_FRAME_US in milliseconds, for the time stamp of fault records |
| `MON_Q15_ONE` | `32767` |  | azos_s32 | Q15 | 32767 .. 32767 | definition: Q15 format | reviewed | 1.0 as a Q15 axis or servo value |
| `MON_Q15_HALF` | `16384` |  | azos_s32 | Q15 | 16384 .. 16384 | definition: Q15 format | reviewed | 0.5 as a Q15 value (collective at mid travel) |
| `MON_GAIN_ONE` | `256` |  | azos_s32 | 1/256 | 256 .. 256 | design: docs/design/lane-monitor.md section 4 | reviewed | Gain of 1.0: gains are stored times 256 |
| `MON_PAIR` | `2` |  | azos_s32 | count | 2 .. 2 | definition: arithmetic | reviewed | Two: the number of items in a pair (the two side servos, the two coils, half of a value) |
| `MON_BYTE_BITS` | `8u` |  | azos_u32 | bits | 8 .. 8 | definition: byte | reviewed | Bits in a byte |
| `MON_BYTE_MASK` | `0xFFu` | 255 | azos_u32 | mask | 1 .. 255 | definition: byte | reviewed | Mask of the low byte |
| `MON_MEDIAN_N` | `3u` |  | azos_u32 | samples | 3 .. 3 | design: docs/design/lane-monitor.md section 5 | reviewed | Samples in the median of each input and read-back |
| `MON_FILT_ONE` | `16` |  | azos_s32 | 1/16 | 1 .. 256 | design: docs/design/lane-monitor.md section 5 | reviewed | Extra fractional bits of the filtered read-back |
| `MON_FILT_DIV` | `2` |  | azos_s32 | frames | 1 .. 64 | design: docs/design/lane-monitor.md section 5 | reviewed | Time constant of the read-back filter, frames: it moves by 1/MON_FILT_DIV of its error per frame |
| `MON_TRIM_ONE` | `256` |  | azos_s32 | 1/256 | 1 .. 1024 | design: docs/design/lane-monitor.md section 6 | reviewed | Extra fractional bits of the trim |
| `MON_GYRO_LSB_PER_DPS` | `50` |  | azos_s32 | counts/(deg/s) | 1 .. 1000 | assumed | assumed | Gyro counts per deg/s |
| `MON_GYRO_SAT` | `32000` |  | azos_s32 | counts | 1000 .. 32767 | assumed | assumed | Gyro count at or beyond which a rate is at the end of its range |
| `MON_GYRO_STEP_MAX` | `500` |  | azos_s32 | counts/frame | 50 .. 32767 | design: docs/design/lane-monitor.md section 5 | assumed | Largest change of a used rate from one frame to the next (10 deg/s in 5 ms) |
| `MON_GYRO_FROZEN_FRAMES` | `3u` |  | azos_u32 | samples | 2 .. 255 | design: docs/design/lane-monitor.md section 5 | reviewed | Gyro messages in a row with the same sequence number after which the gyros are frozen |
| `MON_INCEPT_FS` | `30000` |  | azos_s32 | counts | 1000 .. 32767 | assumed | assumed | Counts of the inceptor sensors at full travel |
| `MON_INCEPT_TOL` | `1500` |  | azos_s32 | counts | 0 .. 2767 | assumed | assumed | Counts beyond full travel still taken as valid |
| `MON_INCEPT_REF_LO` | `6000` |  | azos_s32 | counts | 0 .. 32767 | design: docs/design/lane-monitor.md section 5 | reviewed | Low level of the converter's reference channel |
| `MON_INCEPT_REF_HI` | `24000` |  | azos_s32 | counts | 0 .. 32767 | design: docs/design/lane-monitor.md section 5 | reviewed | High level of the converter's reference channel |
| `MON_INCEPT_REF_TOL` | `600` |  | azos_s32 | counts | 0 .. 9000 | assumed | assumed | Tolerance of the reference levels |
| `MON_REF_FROZEN_FRAMES` | `3u` |  | azos_u32 | samples | 2 .. 255 | design: docs/design/lane-monitor.md section 5 | reviewed | Conversions in a row with the same reference level after which the inceptor converter is frozen |
| `MON_STALE_FRAMES` | `4u` |  | azos_u32 | frames | 1 .. 255 | design: docs/design/lane-monitor.md section 5 | reviewed | Frames without a new sample after which a sensor group is stale (20 ms) |
| `MON_KS` | `168` |  | azos_s32 | 1/256 | 0 .. 32767 | design: docs/design/lane-monitor.md section 4 | reviewed | Stick and pedal gain: axis per unit of inceptor travel |
| `MON_KQ` | `1464` |  | azos_s32 | 1/256 | 0 .. 32767 | design: docs/design/lane-monitor.md section 4 | reviewed | Pitch rate damping of the direct law: longitudinal axis (Q15) per gyro count |
| `MON_KP` | `878` |  | azos_s32 | 1/256 | 0 .. 32767 | design: docs/design/lane-monitor.md section 4 | reviewed | Roll rate damping of the direct law: lateral axis (Q15) per gyro count |
| `MON_KR` | `1464` |  | azos_s32 | 1/256 | 0 .. 32767 | design: docs/design/lane-monitor.md section 4 | reviewed | Yaw rate damping of the direct law: pedal axis (Q15) per gyro count |
| `MON_KFF` | `154` |  | azos_s32 | 1/256 | 0 .. 32767 | design: docs/design/lane-monitor.md section 4 | reviewed | Collective to pedal feed-forward of the direct law |
| `MON_MIX_COLL` | `19660` |  | azos_s32 | Q15 | 1 .. 32767 | design: docs/design/lane-monitor.md section 4 | reviewed | Collective share of the swashplate mixing (0.6) |
| `MON_MIX_CYC` | `13107` |  | azos_s32 | Q15 | 2 .. 32767 | design: docs/design/lane-monitor.md section 4 | reviewed | Cyclic share of the swashplate mixing (0.4) |
| `MON_BAND_COLL` | `19660` |  | azos_s32 | Q15 | 0 .. 32767 | analysis: docs/design/lane-monitor.md section 13 (every scenario traced frame by frame) | reviewed | Half-width of the band of the collective axis (0.60) |
| `MON_BAND_LON` | `6554` |  | azos_s32 | Q15 | 0 .. 32767 | analysis: docs/design/lane-monitor.md section 13 (every scenario traced frame by frame) | reviewed | Half-width of the longitudinal band: 0.2 of full authority |
| `MON_BAND_LAT` | `6554` |  | azos_s32 | Q15 | 0 .. 32767 | analysis: docs/design/lane-monitor.md section 13 (every scenario traced frame by frame) | reviewed | Half-width of the lateral band: 0.2 of full authority |
| `MON_BAND_PED` | `19660` |  | azos_s32 | Q15 | 0 .. 32767 | analysis: docs/design/lane-monitor.md section 13 (every scenario traced frame by frame) | reviewed | Half-width of the band of the pedal axis on the side that pushes the aircraft (0.60) |
| `MON_WIDEN_FALL` | `328` |  | azos_s32 | Q15 per frame | 1 .. 32767 | analysis: docs/design/lane-monitor.md section 13.1 | assumed | Largest fall of the widening of a band edge in one frame (2 per second) |
| `MON_WQ` | `5033` |  | azos_s32 | 1/256 | 0 .. 32767 | analysis: docs/design/lane-monitor.md section 13 (every scenario traced frame by frame) | reviewed | Widening of the longitudinal band on the stabilising side per pitch rate count (0.03 per deg/s) |
| `MON_WP` | `5033` |  | azos_s32 | 1/256 | 0 .. 32767 | analysis: docs/design/lane-monitor.md section 13 (every scenario traced frame by frame) | reviewed | Widening of the lateral band on the stabilising side per roll rate count (0.03 per deg/s) |
| `MON_WR` | `5033` |  | azos_s32 | 1/256 | 0 .. 32767 | analysis: docs/design/lane-monitor.md section 13 (every scenario traced frame by frame) | reviewed | Widening of the pedal band on the stabilising side per yaw rate count (0.03 per deg/s) |
| `MON_WSTICK` | `168` |  | azos_s32 | 1/256 | 0 .. 32767 | design: control-law-design.md 3.10, lane-monitor.md section 6 | assumed | Widening of the cyclic and pedal bands on the side of the pilot's input, per inceptor count (0.6 of authority per unit of travel, the direct law's stick gain) |
| `MON_HYST` | `655` |  | azos_s32 | Q15 | 0 .. 8192 | analysis: docs/design/lane-monitor.md section 13 (every scenario traced frame by frame) | reviewed | Hysteresis: an axis out of the band comes back in only this far inside its edge (0.02) |
| `MON_RATE_MAX` | `3277` |  | azos_s32 | Q15/frame | 1 .. 32767 | analysis: docs/design/lane-monitor.md section 13 (every scenario traced frame by frame) | reviewed | Largest change of the deviation from the direct law in one frame (0.1 in 5 ms) |
| `MON_TRIM_DIV` | `400` |  | azos_s32 | frames | 1 .. 32767 | analysis: docs/design/lane-monitor.md section 13 (every scenario traced frame by frame) | reviewed | Time constant of the trim of the collective and pedal axes, frames: it follows the deviation by 1/MON_TRIM_DIV per frame while in the band (2 s) |
| `MON_TRIM_STEP_CYC` | `1468` |  | azos_s32 | 1/256 Q15 per frame | 1 .. 1000000 | design: control-law-design.md 3.10, lane-monitor.md section 6 | assumed | Largest step of the trim of the longitudinal and lateral axes in one frame (0.035/s) |
| `MON_KC` | `384` |  | azos_s32 | 1/256 | 0 .. 32767 | design: control-law-design.md 3.10, lane-monitor.md section 6 | assumed | Widening of the longitudinal and lateral bands per unit of measured collective away from the followed collective (1.5) |
| `MON_COLL_DIV` | `600` |  | azos_s32 | frames | 1 .. 32767 | design: control-law-design.md 3.10 | assumed | Time constant with which the band follows the measured collective (3 s) |
| `MON_TRIP_FRAMES` | `25u` |  | azos_u32 | frames | 1 .. 65535 | analysis: docs/design/lane-monitor.md section 13 (every scenario traced frame by frame) | reviewed | Confirmation count that trips the monitor (125 ms out of the band) |
| `MON_EXCURSION_FRAMES` | `12u` |  | azos_u32 | frames | 1 .. 65535 | design: docs/design/lane-monitor.md section 7 | reviewed | Confirmation count reported as an excursion (half of the trip, rounded down) |
| `MON_SETTLE_FRAMES` | `20u` |  | azos_u32 | frames | 0 .. 65535 | design: docs/design/lane-monitor.md section 8 | reviewed | Frames an axis newly watched is re-centred before it is checked (100 ms) |
| `MON_AIR_FRAMES` | `400u` |  | azos_u32 | frames | 0 .. 65535 | design: docs/design/lane-monitor.md section 8 | reviewed | Frames off the ground before the band is checked (2 s) |
| `MON_MASK_LAW_FRAMES` | `400u` |  | azos_u32 | frames | 0 .. 65535 | design: docs/design/lane-monitor.md section 8 | reviewed | Frames the band is not checked after the DIRECT LAW switch changes (2 s) |
| `MON_PBIT_FRAMES` | `40u` |  | azos_u32 | frames | 1 .. 65535 | design: docs/design/lane-monitor.md section 9 | reviewed | Frames of the power-up self-test (200 ms) |
| `MON_RTEST_FRAMES` | `10u` |  | azos_u32 | frames | 2 .. 255 | design: docs/design/lane-monitor.md section 9 | assumed | Frames each coil is driven in the relay test at start (50 ms) |
| `MON_RELAY_FRAMES` | `10u` |  | azos_u32 | frames | 1 .. 255 | design: docs/design/lane-monitor.md section 9 | assumed | Frames the relay contact may disagree with its coils (50 ms) |
| `MON_RESET_FRAMES` | `100u` |  | azos_u32 | frames | 1 .. 65535 | design: docs/design/lane-monitor.md section 8 | reviewed | Frames MON RESET must be held on the ground to clear a trip (0.5 s) |
| `MON_CLOSE_FRAMES` | `10u` |  | azos_u32 | frames | 1 .. 255 | design: docs/design/lane-monitor.md section 8 | reviewed | Frames the closing coil is pulsed by a reset (50 ms) |
| `MON_RESET_STUCK_FRAMES` | `1000u` |  | azos_u32 | frames | 1 .. 65535 | design: docs/design/robustness.md section 6 | reviewed | Frames the MON RESET discrete may stay closed before it is reported stuck (5 s) |
| `MON_GROUND_FRAMES` | `10u` |  | azos_u32 | frames | 1 .. 255 | design: docs/design/robustness.md section 6 | reviewed | Frames a new state of the monitor's weight-on-wheels discrete must be steady before it is taken, both ways (50 ms) |
| `MON_OSC_PER_FRAME` | `5000u` |  | azos_u32 | counts | 1 .. 65535 | design: docs/design/lane-monitor.md section 9 | reviewed | Counts of the 1 MHz oscillator in one frame |
| `MON_OSC_TOL` | `250u` |  | azos_u32 | counts | 0 .. 5000 | design: docs/design/lane-monitor.md section 9 | assumed | Tolerance of the counts in one frame (5 %) |
| `MON_CLOCK_FRAMES` | `4u` |  | azos_u32 | frames | 1 .. 65535 | design: docs/design/lane-monitor.md section 9 | reviewed | Net frames out of tolerance that fail the clock (up one per frame out, down one per frame in) |
| `MON_DIN_GROUND` | `0x01u` | 1 | azos_u32 | bit | 1 .. 255 | design: docs/design/lane-monitor.md section 3 | reviewed | Discrete input: weight on wheels (on the ground) |
| `MON_DIN_DIRECT` | `0x02u` | 2 | azos_u32 | bit | 1 .. 255 | design: docs/design/lane-monitor.md section 3 | reviewed | Discrete input: DIRECT LAW switch selected |
| `MON_DIN_RESET` | `0x04u` | 4 | azos_u32 | bit | 1 .. 255 | design: docs/design/lane-monitor.md section 3 | reviewed | Discrete input: MON RESET pressed |
| `MON_DIN_OPEN` | `0x08u` | 8 | azos_u32 | bit | 1 .. 255 | design: docs/design/lane-monitor.md section 3 | reviewed | Discrete input: auxiliary contact of the relay reads open |
| `MON_DOUT_TRIP` | `0x01u` | 1 | azos_u32 | bit | 1 .. 255 | design: docs/design/lane-monitor.md section 3 | reviewed | Discrete output: drive the trip coil (opens the relay) |
| `MON_DOUT_CLOSE` | `0x02u` | 2 | azos_u32 | bit | 1 .. 255 | design: docs/design/lane-monitor.md section 3 | reviewed | Discrete output: drive the closing coil |
| `MON_TAP_BYTES` | `6u` |  | azos_u32 | bytes | 6 .. 6 | icd: docs/icd/avionics-buses.md section 12 | reviewed | Length of a tap frame |
| `MON_TAP_O_ID` | `1u` |  | azos_u32 | byte | 1 .. 1 | icd: docs/icd/avionics-buses.md section 12 | reviewed | Tap frame: offset of the identity and counter |
| `MON_TAP_O_FLAGS` | `2u` |  | azos_u32 | byte | 2 .. 2 | icd: docs/icd/avionics-buses.md section 12 | reviewed | Tap frame: offset of the flags |
| `MON_TAP_O_CMD` | `3u` |  | azos_u32 | byte | 3 .. 3 | icd: docs/icd/avionics-buses.md section 12 | reviewed | Tap frame: offset of the command (two bytes, most significant first) |
| `MON_TAP_O_CRC` | `5u` |  | azos_u32 | byte | 5 .. 5 | icd: docs/icd/avionics-buses.md section 12 | reviewed | Tap frame: offset of the CRC |
| `MON_TAP_ID_ACT` | `16u` |  | azos_u32 | count | 16 .. 16 | icd: docs/icd/avionics-buses.md section 12 | reviewed | Tap frame identity: actuator x MON_TAP_ID_ACT + counter |
| `MON_TAP_CTR_MASK` | `0x0Fu` | 15 | azos_u32 | mask | 1 .. 255 | icd: docs/icd/avionics-buses.md section 12 | reviewed | Mask of the counter in the identity byte |
| `MON_TAP_F_DRIVEN` | `0x01u` | 1 | azos_u32 | bit | 1 .. 255 | icd: docs/icd/avionics-buses.md section 12 | reviewed | Tap flag: the channel's lane drives it (the command is the lane's) |
| `MON_TAP_F_BACKUP` | `0x02u` | 2 | azos_u32 | bit | 1 .. 255 | icd: docs/icd/avionics-buses.md section 12 | reviewed | Tap flag: the channel is in backup mode (the command is the backup unit's) |
| `MON_LINK_ACTS` | `4u` |  | azos_u32 | count | 4 .. 4 | icd: docs/icd/avionics-buses.md section 12 | reviewed | Actuators on the monitor link |
| `MON_SYNC_TAP` | `0xA7u` | 167 | azos_u32 | byte | 1 .. 255 | icd: docs/icd/avionics-buses.md section 12 | reviewed | Sync byte of a tap frame |
| `MON_STS_BYTES` | `4u` |  | azos_u32 | bytes | 4 .. 4 | icd: docs/icd/avionics-buses.md section 12 | reviewed | Length of a status frame |
| `MON_STS_O_SEQ` | `1u` |  | azos_u32 | byte | 1 .. 1 | icd: docs/icd/avionics-buses.md section 12 | reviewed | Status frame: offset of the sequence number |
| `MON_STS_O_FLAGS` | `2u` |  | azos_u32 | byte | 2 .. 2 | icd: docs/icd/avionics-buses.md section 12 | reviewed | Status frame: offset of the flags |
| `MON_STS_O_CRC` | `3u` |  | azos_u32 | byte | 3 .. 3 | icd: docs/icd/avionics-buses.md section 12 | reviewed | Status frame: offset of the CRC |
| `MON_STS_HEARD_MASK` | `0x0Fu` | 15 | azos_u32 | mask | 1 .. 255 | icd: docs/icd/avionics-buses.md section 12 | reviewed | Status flags: bit a, the read-back of actuator a is heard and valid |
| `MON_STS_F_OK` | `0x10u` | 16 | azos_u32 | bit | 1 .. 255 | icd: docs/icd/avionics-buses.md section 12 | reviewed | Status flag: the monitor is able to check |
| `MON_STS_F_TRIP` | `0x20u` | 32 | azos_u32 | bit | 1 .. 255 | icd: docs/icd/avionics-buses.md section 12 | reviewed | Status flag: the monitor has tripped |
| `MON_SYNC_STS` | `0xA9u` | 169 | azos_u32 | byte | 1 .. 255 | icd: docs/icd/avionics-buses.md section 12 | reviewed | Sync byte of a status frame |
| `MON_CRC_POLY` | `0x2Fu` | 47 | azos_u32 | polynomial | 1 .. 255 | icd: docs/icd/avionics-buses.md section 12 | reviewed | Polynomial of the frame CRC-8 (x^8 + x^5 + x^3 + x^2 + x + 1), most significant bit first |
| `MON_CRC_INIT` | `0xFFu` | 255 | azos_u32 | byte | 1 .. 255 | icd: docs/icd/avionics-buses.md section 12 | reviewed | Start value of the frame CRC-8 |
| `MON_CRC_TOP` | `0x80u` | 128 | azos_u32 | bit | 1 .. 255 | icd: docs/icd/avionics-buses.md section 12 | reviewed | Top bit of the CRC register |
| `MON_RB_STALE_FRAMES` | `4u` |  | azos_u32 | frames | 1 .. 255 | design: docs/design/lane-monitor.md section 5 | reviewed | Frames without a valid tap frame after which a read-back is lost (20 ms) |
| `MON_RB_FROZEN_FRAMES` | `10u` |  | azos_u32 | frames | 1 .. 255 | design: docs/design/lane-monitor.md section 5 | reviewed | Tap frames in a row with the same lane command counter, the lane driving, after which the read-back is frozen (50 ms) |
| `MON_LOG_N` | `16u` |  | azos_u32 | records | 1 .. 255 | design: docs/design/lane-monitor.md section 10 | reviewed | Fault records kept in the ring |
| `MON_FAULT_CODES` | `32u` |  | azos_u32 | count | 19 .. 32 | design: docs/design/lane-monitor.md section 10 | reviewed | Fault codes tracked as active (one bit each) |
| `MON_DETAIL_AXIS` | `16u` |  | azos_u32 | count | 16 .. 16 | design: docs/design/lane-monitor.md section 10 | reviewed | Detail of a trip: axis x MON_DETAIL_AXIS + reason (1 size, 2 rate) |
| `MON_DETAIL_RESTORED` | `255u` |  | azos_u32 | code | 255 .. 255 | design: docs/design/lane-monitor.md section 10 | reviewed | Detail of a trip found at start: the relay was open |
| `MON_DETAIL_NOT_OPEN` | `1u` |  | azos_u32 | code | 1 .. 1 | design: docs/design/lane-monitor.md section 10 | reviewed | Detail of a relay failure: tripped but the contact stays closed |
| `MON_DETAIL_OPEN` | `2u` |  | azos_u32 | code | 2 .. 2 | design: docs/design/lane-monitor.md section 10 | reviewed | Detail of a relay failure: open without a trip |
| `MON_DETAIL_TEST_OPEN` | `3u` |  | azos_u32 | code | 3 .. 3 | design: docs/design/lane-monitor.md section 10 | reviewed | Detail of a relay failure: did not open in the test at start |
| `MON_DETAIL_TEST_CLOSE` | `4u` |  | azos_u32 | code | 4 .. 4 | design: docs/design/lane-monitor.md section 10 | reviewed | Detail of a relay failure: did not close again in the test at start |
| `MON_DETAIL_REF` | `4u` |  | azos_u32 | code | 4 .. 4 | design: docs/design/lane-monitor.md section 10 | reviewed | Detail of an inceptor range fault: the reference channel |
| `MON_KAT_STICK_COLL` | `15000` |  | azos_s32 | counts | 15000 .. 15000 | design: docs/design/lane-monitor.md section 9 | reviewed | Known-answer test: collective at mid travel |
| `MON_KAT_STICK_LON` | `6000` |  | azos_s32 | counts | 6000 .. 6000 | design: docs/design/lane-monitor.md section 9 | reviewed | Known-answer test: longitudinal stick |
| `MON_KAT_STICK_LAT` | `(-3000)` |  | azos_s32 | counts | -3000 .. -3000 | design: docs/design/lane-monitor.md section 9 | reviewed | Known-answer test: lateral stick |
| `MON_KAT_STICK_PED` | `9000` |  | azos_s32 | counts | 9000 .. 9000 | design: docs/design/lane-monitor.md section 9 | reviewed | Known-answer test: pedal |
| `MON_KAT_RATE_P` | `500` |  | azos_s32 | counts | 500 .. 500 | design: docs/design/lane-monitor.md section 9 | reviewed | Known-answer test: roll rate |
| `MON_KAT_RATE_Q` | `(-800)` |  | azos_s32 | counts | -800 .. -800 | design: docs/design/lane-monitor.md section 9 | reviewed | Known-answer test: pitch rate |
| `MON_KAT_RATE_R` | `250` |  | azos_s32 | counts | 250 .. 250 | design: docs/design/lane-monitor.md section 9 | reviewed | Known-answer test: yaw rate |
| `MON_KAT_EXP_COLL` | `16383` |  | azos_s32 | Q15 | 16383 .. 16383 | design: docs/design/lane-monitor.md section 9 | reviewed | Known-answer test: expected collective of the law |
| `MON_KAT_EXP_LON` | `(-637)` |  | azos_s32 | Q15 | -637 .. -637 | design: docs/design/lane-monitor.md section 9 | reviewed | Known-answer test: expected longitudinal axis of the law |
| `MON_KAT_EXP_LAT` | `(-3683)` |  | azos_s32 | Q15 | -3683 .. -3683 | design: docs/design/lane-monitor.md section 9 | reviewed | Known-answer test: expected lateral axis of the law |
| `MON_KAT_EXP_PED` | `4477` |  | azos_s32 | Q15 | 4477 .. 4477 | design: docs/design/lane-monitor.md section 9 | reviewed | Known-answer test: expected pedal axis of the law |
| `MON_KAT_SERVO_FWD` | `4000` |  | azos_s32 | Q15 | 4000 .. 4000 | design: docs/design/lane-monitor.md section 9 | reviewed | Known-answer test: forward servo |
| `MON_KAT_SERVO_LEFT` | `9000` |  | azos_s32 | Q15 | 9000 .. 9000 | design: docs/design/lane-monitor.md section 9 | reviewed | Known-answer test: left servo |
| `MON_KAT_SERVO_RIGHT` | `(-2000)` |  | azos_s32 | Q15 | -2000 .. -2000 | design: docs/design/lane-monitor.md section 9 | reviewed | Known-answer test: right servo |
| `MON_KAT_SERVO_TAIL` | `(-5000)` |  | azos_s32 | Q15 | -5000 .. -5000 | design: docs/design/lane-monitor.md section 9 | reviewed | Known-answer test: tail servo |
| `MON_KAT_EXP_UCOLL` | `19300` |  | azos_s32 | Q15 | 19300 .. 19300 | design: docs/design/lane-monitor.md section 9 | reviewed | Known-answer test: expected collective of the unmixing |
| `MON_KAT_EXP_ULON` | `(-1250)` |  | azos_s32 | Q15 | -1250 .. -1250 | design: docs/design/lane-monitor.md section 9 | reviewed | Known-answer test: expected longitudinal axis of the unmixing |
| `MON_KAT_EXP_ULAT` | `13750` |  | azos_s32 | Q15 | 13750 .. 13750 | design: docs/design/lane-monitor.md section 9 | reviewed | Known-answer test: expected lateral axis of the unmixing |
| `MON_KAT_EXP_UPED` | `(-5000)` |  | azos_s32 | Q15 | -5000 .. -5000 | design: docs/design/lane-monitor.md section 9 | reviewed | Known-answer test: expected pedal axis of the unmixing |
| `MON_KAT_MED_A` | `7` |  | azos_s32 | count | 7 .. 7 | design: docs/design/lane-monitor.md section 9 | reviewed | Known-answer test: first value of the median |
| `MON_KAT_MED_B` | `(-3)` |  | azos_s32 | count | -3 .. -3 | design: docs/design/lane-monitor.md section 9 | reviewed | Known-answer test: second value of the median |
| `MON_KAT_MED_C` | `12` |  | azos_s32 | count | 12 .. 12 | design: docs/design/lane-monitor.md section 9 | reviewed | Known-answer test: third value of the median |
| `MON_KAT_EXP_MED` | `7` |  | azos_s32 | count | 7 .. 7 | design: docs/design/lane-monitor.md section 9 | reviewed | Known-answer test: expected median |

### params/port_host.ini

Header `ports/host/azos_port_host_params.h`; domain airborne, DAL A; 14 parameters. Parameters of the host processor port (azos_port_host.c), with units and sources. Requirements HLR-AZOS-071 to HLR-AZOS-073.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `AZOS_PORT_HOST_US_PER_S` | `1000000u` |  | azos_u32 | ? | (type) | definition: SI prefix micro | imported | Microseconds per second |
| `AZOS_PORT_HOST_US_PER_MS` | `1000u` |  | azos_u32 | ? | (type) | definition: SI prefixes micro and milli | imported | Microseconds per millisecond |
| `AZOS_PORT_HOST_NS_PER_US` | `1000u` |  | azos_u32 | ? | (type) | definition: SI prefixes nano and micro | imported | Nanoseconds per microsecond |
| `AZOS_PORT_HOST_DEADLINE_US` | `(2u * AZOS_MAJOR_US)` | 50000 | azos_u32 | us | (type) | design: HLR-AZOS-072 (two major frames (50 ms)) | reviewed | Frame deadline of the host port, us: two major frames (50 ms) |
| `AZOS_PORT_HOST_CAL_US` | `10000u` |  | azos_u32 | us | 1000 .. 1000000 | analysis: docs/design/os-timing.md section 3 | imported | Windows execution clock: real time over which the rate of the time-stamp counter is measured against the performance counter |
| `AZOS_PORT_HOST_CPU_READ_US` | `100u` |  | azos_u32 | us | (type) | design: A shorter stretch is counted in real time: it cannot hide a... | imported | Execution clock: real time after which the processor time is read again |
| `AZOS_PORT_HOST_EXEC_ERR_US` | `10u` |  | azos_u32 | us | 0 .. 250 | analysis: docs/design/os-timing.md section 3 | imported | Execution clock: largest amount by which a release of up to 10 ms of processor time is measured short of its processor time |
| `AZOS_PORT_HOST_STACK_WINDOW` | `16384u` |  | azos_u32 | bytes | 256 .. 1048576 | design: twice the process stack budget of the flight software (PROC_STACK_BYTES, 8 KiB, fcs_lane.c) | imported | Bytes of host stack painted below the release point for the stack measurement |
| `AZOS_PORT_HOST_STACK_MARGIN` | `256u` |  | azos_u32 | bytes | 0 .. 4096 | design: frame of the painting and scanning functions themselves | imported | Bytes left unpainted directly below the painting function's frame |
| `AZOS_PORT_HOST_STACK_PATTERN` | `0xA5C35A3Cu` | 2781043260 | azos_u32 | - | (type) | design: a word unlikely as data (neither a small integer, a pointer, nor a float near 0 or 1) | imported | Pattern written to unused stack |
| `AZOS_PORT_HOST_STACK_WORD` | `4u` |  | azos_u32 | bytes | 4 .. 4 | definition: size of the pattern word (azos_u32) | imported | Bytes of one stack word painted and scanned |
| `AZOS_PORT_HOST_STACK_PAIR_BYTES` | `(2u * AZOS_PORT_HOST_STACK_WORD)` | 8 | azos_u32 | bytes | 8 .. 8 | definition: size of azos_u64 | reviewed | Bytes of a double word: two stack words painted or compared in one access |
| `AZOS_PORT_HOST_STACK_PAIR` | `0xA5C35A3CA5C35A3CuLL` | 11944489853242268220 | azos_u64 | - | (type) | definition: AZOS_PORT_HOST_STACK_PATTERN twice (checked at compile time in azos_port_host.c) | reviewed | The stack pattern in both words of a double word |
| `AZOS_PORT_HOST_STACK_GROUP_BYTES` | `(4u * AZOS_PORT_HOST_STACK_PAIR_BYTES)` | 32 | azos_u32 | bytes | 32 .. 32 | design: see AZOS_PORT_HOST_STACK_PAIR_BYTES | reviewed | Bytes of the four double words painted or compared in one step of the loop |

### params/sim_actuator.ini

Header `sim/actuator_params.h`; domain simulator; 142 parameters. Parameters of the actuator and Motor Control Electronics (MCE) models (verification environment, sim/actuator.c and sim/mce.c).

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `ACT_SUBSTEPS` | `8` |  | int | ? | (type) | design: cost measured in the design note | assumed | Substeps of the electrical, spool and motor dynamics per 625 us world step |
| `ACT_EPS` | `1.0e-9` | 1e-09 | double | ? | any | assumed | assumed | Smallest divisor used to avoid a division by zero |
| `ACT_GAUSS_N` | `4` |  | int | ? | (type) | assumed | assumed | Uniform samples summed for a fast approximately normal random number |
| `ACT_GAUSS_SCALE` | `1.7320508075688772` | 1.732051 | double | - | any | definition: sqrt(12 / ACT_GAUSS_N), the inverse standard deviation of that sum | reviewed | Scale of that sum (sqrt(12 / ACT_GAUSS_N)) for unit variance |
| `ACT_STS_FRAMES` | `2` |  | int | - | (type) | assumed | assumed | MCE status frames sent per actuator command period |
| `ACT_GAUSS_MEAN` | `2.0` |  | double | - | any | definition: mean of the sum of ACT_GAUSS_N uniform numbers on [0, 1) (Irwin-Hall), N / 2 | reviewed | Mean of that sum |
| `ACT_PERCENT` | `100.0` |  | double | - | any | definition: 100 % per unit | reviewed | Fraction to percent |
| `ACT_UNI_SCALE` | `1.7320508075688772` | 1.732051 | double | - | any | definition: sqrt(3), the inverse standard deviation of a uniform number on [-1, 1) | reviewed | Scale of a uniform random number on [-1, 1) to unit variance |
| `ACT_U32_SCALE` | `2.3283064365386963e-10` | 2.328306e-10 | double | - | any | definition: 2^-32, one count of a 32-bit integer on [0, 1) | reviewed | Scale of a 32-bit random integer to [0, 1) |
| `ACT_XS_A` | `13` |  | int | bit | (type) | standard: G. Marsaglia, Xorshift RNGs, Journal of Statistical Software 8(14), 2003: xorshift32 shifts 13, 17, 5 | reviewed | Shifts of the xorshift32 generator |
| `ACT_XS_B` | `17` |  | int | bit | (type) | standard: G. Marsaglia, Xorshift RNGs, Journal of Statistical Software 8(14), 2003: xorshift32 shifts 13, 17, 5 | reviewed | Shifts of the xorshift32 generator |
| `ACT_XS_C` | `5` |  | int | bit | (type) | standard: G. Marsaglia, Xorshift RNGs, Journal of Statistical Software 8(14), 2003: xorshift32 shifts 13, 17, 5 | reviewed | Shifts of the xorshift32 generator |
| `EHSA_STROKE_M` | `0.045` |  | double | ? | any | assumed | assumed | Half stroke, m: normalised position 1 = 45 mm from mid stroke |
| `EHSA_AREA_M2` | `6.0e-4` | 0.0006 | double | m^2 | any | definition | imported | Piston area of each tandem half |
| `EHSA_VMAX` | `2.0` |  | double | ? | any | assumed | assumed | No-load rate at rated spool opening and nominal pressure, normalised 1/s (90 mm/s) |
| `EHSA_P_NOM_BAR` | `207.0` |  | double | bar | any | assumed | assumed | Nominal supply pressure |
| `EHSA_BYPASS_OPEN_BAR` | `60.0` |  | double | bar | any | design | imported | Supply pressure below which the spring-loaded bypass valve of a half opens |
| `EHSA_BYPASS_DAMP` | `4.0e5` | 400000.0 | double | N s/m | any | design | imported | Damping of a ram with both halves bypassed (back-driven through the bypass orifices) |
| `EHSA_SLOW_RATE` | `0.15` |  | double | ? | any | assumed | assumed | Rate of the "slow" fault (filter clogged, binding), normalised 1/s |
| `ACT_PA_PER_BAR` | `1.0e5` | 100000.0 | double | Pa/bar | any | definition: 1 bar = 100 kPa (SI brochure) | reviewed | Pascals per bar |
| `DDV_STROKE_M` | `0.5e-3` | 0.0005 | double | m | any | design: Typical DDV | imported | Rated spool opening |
| `DDV_STOP` | `1.15` |  | double | ? | any | assumed | assumed | Spool mechanical stop, multiple of the rated opening |
| `DDV_MASS` | `0.06` |  | double | kg | any | design | imported | Moving mass (spool and armature) |
| `DDV_SPRING` | `4.0e4` | 40000.0 | double | N/m | any | assumed | assumed | Centring spring rate |
| `DDV_FLOWFORCE` | `6.0e3` | 6000.0 | double | N/m | any | design | imported | Steady flow-force gradient at nominal pressure |
| `DDV_DAMP` | `30.0` |  | double | N s/m | any | design | imported | Viscous damping of the spool |
| `DDV_KF` | `12.0` |  | double | N/A | any | analysis: Sized: two coils at the current limit overpower one coil driven at... | imported | Force constant of one coil |
| `DDV_R20` | `8.0` |  | double | ohm | any | design | imported | Coil resistance at 20 deg C |
| `DDV_L` | `6.0e-3` | 0.006 | double | H | any | design | imported | Coil inductance |
| `DDV_IMAX` | `2.0` |  | double | A | any | analysis: Sized: three coils give 3.1 x the force of rated opening | imported | MCE current limit per coil |
| `DDV_SEC_PRELOAD` | `15.0` |  | double | N | any | design | imported | Breakout preload of the jam-tolerant secondary slide |
| `DDV_SEC_SPRING` | `4.0e4` | 40000.0 | double | N/m | any | design | imported | Spring rate of the secondary slide cartridge |
| `DDV_SEC_SWITCH_M` | `0.05e-3` | 5e-05 | double | m | any | design | imported | Secondary-slide displacement switch threshold |
| `EMA_STROKE_M` | `0.030` | 0.03 | double | ? | any | assumed | assumed | Half stroke, m: normalised position 1 = 30 mm |
| `EMA_LEAD_M` | `0.005` |  | double | m per revolution | any | design | imported | Ball-screw lead |
| `EMA_GEAR` | `4.0` |  | double | ? | any | assumed | assumed | Gearbox reduction, motor turns per screw turn |
| `EMA_EFF` | `0.85` |  | double | ? | any | assumed | assumed | Mechanical efficiency of gearbox and screw |
| `EMA_KT` | `0.05` |  | double | N m/A | any | design: Typical for a 28 V servo motor | imported | Torque constant of one winding set |
| `EMA_R20` | `0.6` |  | double | ohm | any | design | imported | Winding-set resistance at 20 deg C (q-axis equivalent) |
| `EMA_L` | `1.2e-3` | 0.0012 | double | H | any | design | imported | Winding-set inductance (q-axis) |
| `EMA_J` | `3.0e-5` | 3e-05 | double | kg m^2 | any | design | imported | Rotor and reflected load inertia |
| `EMA_COULOMB` | `0.01` |  | double | N m | any | design | imported | Coulomb friction at the motor |
| `EMA_VISC` | `2.0e-5` | 2e-05 | double | N m s/rad | any | design | imported | Viscous friction at the motor |
| `EMA_FRIC_V` | `2.0` |  | double | rad/s | any | assumed | assumed | Speed below which Coulomb friction is ramped (numerical) |
| `EMA_IMAX` | `12.0` |  | double | A | any | analysis: Sized: one set alone carries twice the largest tail load | imported | MCE current limit per winding set |
| `EMA_SLOW_RATE` | `0.15` |  | double | ? | any | assumed | assumed | Rate of the "slow" fault (binding screw), normalised 1/s |
| `EMA_VMAX` | `2.0` |  | double | ? | any | assumed | assumed | Largest speed demand of the EMA position loop, normalised 1/s |
| `LOAD_MR_BASE_N` | `600.0` |  | double | N | any | design | imported | Main-rotor servo load at 100 % rotor speed with no thrust |
| `LOAD_MR_PER_KN` | `120.0` |  | double | N | any | definition | imported | Main-rotor servo load per kN of rotor thrust |
| `LOAD_MR_STIFF_N` | `1500.0` |  | double | N per normalised unit | any | assumed | assumed | Main-rotor servo load gradient with servo position (propeller moment) |
| `LOAD_MR_VIB_FRAC` | `0.10` | 0.1 | double | ? | any | assumed | assumed | 4/rev vibratory servo load, fraction of the steady load |
| `LOAD_MR_BLADES` | `4.0` |  | double | ? | any | assumed | assumed | Blades of the main rotor |
| `ACT_N_PER_KN` | `1000.0` |  | double | N/kN | any | definition: 1 kN = 1000 N | reviewed | Newtons per kN |
| `LOAD_TR_STIFF_N` | `800.0` |  | double | N per normalised unit | any | assumed | assumed | Tail-rotor actuator load gradient (propeller moment towards flat pitch) |
| `LOAD_TR_FLAT_POS` | `0.389` |  | double | ? | any | assumed | assumed | Tail-rotor actuator position of flat pitch |
| `LOAD_AZ_LEFT_RAD` | `1.5707963267948966` | 1.570796 | double | rad | any | definition: the left servo 90 deg round the swashplate from the forward one | reviewed | Position of the LEFT and RIGHT servos round the swashplate from FWD |
| `LOAD_AZ_RIGHT_RAD` | `(-1.5707963267948966)` | -1.570796 | double | rad | any | definition: the right servo -90 deg round the swashplate from the forward one | reviewed | Position of the LEFT and RIGHT servos round the swashplate from FWD |
| `LOAD_OMEGA0` | `41.5` |  | double | ? | any | assumed | assumed | Nominal rotor speed, rad/s (heli.c OMEGA0), for the speed-squared scaling of rotor loads |
| `MCE_VBUS` | `28.0` |  | double | V | any | assumed | assumed | Nominal channel supply |
| `MCE_CLAMP_OHM` | `30.0` |  | double | ohm | any | design | imported | Resistance of the freewheel clamp seen by a coil when its power stage is isolated |
| `MCE_RDS_OHM` | `0.05` |  | double | ohm | any | design: Typical MOSFET bridge | imported | On-resistance of the power stage (two switches in series) |
| `MCE_IDLE_W` | `1.5` |  | double | W | any | design | imported | Fixed losses of the channel electronics |
| `MCE_T_AMB` | `40.0` |  | double | deg C | any | design | imported | Ambient temperature in the actuator bay |
| `DDV_COIL_CTH` | `25.0` |  | double | J/K | any | design | imported | Coil thermal capacity |
| `DDV_COIL_RTH` | `3.0` |  | double | K/W | any | design | imported | Coil thermal resistance to ambient |
| `EMA_COIL_CTH` | `150.0` |  | double | J/K | any | design | imported | Winding-set thermal capacity |
| `EMA_COIL_RTH` | `0.8` |  | double | K/W | any | design | imported | Winding-set thermal resistance to ambient |
| `MCE_ELEC_CTH` | `60.0` |  | double | J/K | any | design | imported | Electronics (power stage) thermal capacity |
| `MCE_ELEC_RTH` | `1.2` |  | double | K/W | any | design | imported | Electronics thermal resistance to ambient |
| `ACT_ALPHA_CU` | `0.00393` |  | double | 1/K | any | standard: IEC 60028, annealed copper, 0.00393 /K at 20 deg C | reviewed | Temperature coefficient of copper resistance |
| `ACT_T_REF` | `20.0` |  | double | deg C | any | assumed | assumed | Reference temperature of the coil resistances |
| `MCE_CUR_WC` | `5027.0` |  | double | ? | any | assumed | assumed | Current-loop crossover, rad/s (800 Hz): the PI zero cancels the coil pole |
| `MCE_DDV_POS_KP` | `33.0` |  | double | ? | any | assumed | assumed | DDV ram loop: spool demand (rated openings) per unit position error |
| `MCE_DDV_SPOOL_DEM_MAX` | `1.6` |  | double | ? | any | assumed | assumed | Largest spool demand, rated openings |
| `MCE_DDV_SPOOL_KP` | `1.0` |  | double | ? | any | assumed | assumed | DDV spool loop proportional gain, A per rated opening of spool error |
| `MCE_DDV_SPOOL_KD` | `1.0e-3` | 0.001 | double | ? | any | assumed | assumed | DDV spool loop velocity gain, A per rated opening per s |
| `MCE_DDV_SPOOL_VTAU` | `2.0e-4` | 0.0002 | double | s | any | analysis | imported | DDV spool velocity filter time constant |
| `MCE_EMA_POS_KP` | `40.0` |  | double | 1/s | any | analysis | imported | EMA position loop: speed demand per unit position error |
| `MCE_EMA_SPEED_KP` | `0.06` |  | double | A per rad/s | any | analysis | imported | EMA speed loop proportional gain |
| `MCE_DDV_DITHER_A` | `0.05` |  | double | ? | any | assumed | assumed | Dither current added to the demand (coil continuity and resistance monitors), A, DDV |
| `MCE_EMA_DITHER_A` | `0.3` |  | double | ? | any | assumed | assumed | Dither current, A, EMA |
| `MCE_DITHER_PERIOD` | `0.005` |  | double | s | any | design | imported | Dither period |
| `MCE_TEST_I_FRAC` | `0.1` |  | double | ? | any | assumed | assumed | Self-test current, fraction of the current limit |
| `MCE_CUR_REPORT_TAU` | `0.005` |  | double | s | any | analysis | imported | Filter of the reported current (removes the dither) |
| `MCE_CMD_TIMEOUT` | `0.025` |  | double | s | any | analysis | imported | Command timeout: an engaged channel with no fresh, intact command for this long latches CMD_TIMEOUT |
| `MCE_BACKUP_TIMEOUT` | `0.025` |  | double | s | 0.005 .. 1.0 | design: docs/design/backup-fcs.md section 5 | reviewed | Backup link timeout: a channel without a new, intact command frame of the backup control unit for this long does not hear it |
| `MCE_MON_TIMEOUT` | `0.025` |  | double | s | 0.005 .. 1.0 | design: docs/design/lane-monitor.md section 11 | reviewed | Monitor link timeout: a channel without a new, intact status frame of its lane's monitor for this long does not report the monitor able to check (nor tripped) |
| `MCE_BACKUP_LANE_DELAY` | `0.02` |  | double | s | 0.0 .. 1.0 | design: docs/design/backup-fcs.md section 5 | reviewed | Time a channel's own lane must not have driven it before it follows an engaged backup control unit without the guarded switch |
| `MCE_CMD_BAD_LIMIT` | `4u` |  | unsigned | - | (type) | analysis | imported | Consecutive invalid command frames (end-to-end check or range) that latch CMD_INVALID |
| `MCE_LVDT_SUM_TOL` | `0.15` |  | double | fraction of nominal | any | design | imported | LVDT secondary-sum tolerance |
| `MCE_LVDT_SUM_MIN` | `0.01` |  | double | fraction | any | assumed | assumed | Smallest LVDT secondary sum used to compute a position (open-winding guard) |
| `MCE_LVDT_TAU` | `5.0e-4` | 0.0005 | double | s | any | design | imported | LVDT demodulator filter time constant |
| `MCE_LVDT_PERSIST` | `0.002` |  | double | s | any | analysis | imported | LVDT sum monitor persistence |
| `MCE_DDV_OPEN_IMIN` | `0.012` |  | double | A | any | analysis | imported | Open coil: smallest filtered \|current demand\| for the test |
| `MCE_EMA_OPEN_IMIN` | `0.1` |  | double | A | any | analysis | imported | Same |
| `MCE_OPEN_IFRAC` | `0.3` |  | double | ? | any | assumed | assumed | Open coil: filtered \|current\| below this fraction of the filtered \|demand\| |
| `MCE_ITRACK_TAU` | `0.002` |  | double | s | any | analysis | imported | Current monitor filter time constant |
| `MCE_COIL_PERSIST` | `0.010` | 0.01 | double | s | any | analysis | imported | Open-coil and short-coil monitor persistence |
| `MCE_RSHORT_FRAC` | `0.4` |  | double | ? | any | assumed | assumed | Resistance estimate below this fraction of the expected resistance means a short |
| `MCE_REST_TAU` | `0.01` |  | double | s | any | analysis | imported | Resistance estimator filter time constant |
| `MCE_REST_SETTLE` | `0.03` |  | double | s | any | assumed | assumed | Time after the power stage is enabled before the short monitor is armed |
| `MCE_DDV_REST_I2` | `4.0e-4` | 0.0004 | double | A^2 | any | assumed | assumed | Smallest filtered current squared for a resistance estimate |
| `MCE_EMA_REST_I2` | `1.0e-2` | 0.01 | double | A^2 | any | assumed | assumed | Smallest filtered current squared for a resistance estimate |
| `MCE_DDV_ISENSE_TOL` | `0.15` |  | double | A | any | design | imported | Control/monitor current sensor disagreement |
| `MCE_EMA_ISENSE_TOL` | `1.5` |  | double | A | any | assumed | assumed | Control/monitor current sensor disagreement |
| `MCE_ISENSE_PERSIST` | `0.010` | 0.01 | double | s | any | analysis | imported | Current sensor monitor persistence |
| `MCE_DDV_INOISE` | `0.002` |  | double | ? | any | assumed | assumed | Current sensor noise, A rms (DDV): 0.1 % of the 2 A range |
| `MCE_EMA_INOISE` | `0.02` |  | double | ? | any | assumed | assumed | Current sensor noise, A rms (EMA): 0.17 % of the 12 A range |
| `MCE_OVERCURRENT` | `1.25` |  | double | ? | any | assumed | assumed | Over-current trip, multiple of the current limit |
| `MCE_OVERCURRENT_PERSIST` | `0.0005` |  | double | s | any | design | imported | Over-current persistence |
| `MCE_VOUT_TOL` | `0.3` |  | double | fraction of the supply | any | analysis: Power-stage output monitor: measured minus demanded voltage,... | imported | Power-stage output monitor: measured minus demanded voltage |
| `MCE_VOUT_PERSIST` | `0.002` |  | double | s | any | analysis | imported | Power-stage output monitor persistence |
| `MCE_TCOIL_WARN` | `160.0` |  | double | deg C | any | design | imported | Coil temperature warning |
| `MCE_TCOIL_LIMIT` | `180.0` |  | double | deg C | any | design | imported | Coil temperature limit |
| `MCE_TELEC_WARN` | `110.0` |  | double | deg C | any | design | imported | Electronics temperature warning |
| `MCE_TELEC_LIMIT` | `125.0` |  | double | deg C | any | design | imported | Electronics temperature limit |
| `MCE_TEMP_PERSIST` | `0.05` |  | double | s | any | analysis | imported | Over-temperature persistence |
| `MCE_UNDERVOLT` | `18.0` |  | double | V | any | standard: MIL-STD-704 abnormal | imported | Supply under-voltage limit |
| `MCE_WDG_TIMEOUT` | `0.010` | 0.01 | double | s | any | design | imported | MCE hardware watchdog: a halted processor has its power stage isolated after this |
| `MCE_ICCL_TIMEOUT` | `0.005` |  | double | s | any | analysis | imported | Intra-actuator cross-channel link heartbeat timeout |
| `MCE_JAM_ERR` | `0.02` |  | double | ? | any | assumed | assumed | Jam monitor: position error, normalised |
| `MCE_JAM_MOVE` | `0.005` |  | double | ? | any | assumed | assumed | Jam monitor: largest ram movement over the persistence time for a jam, normalised |
| `MCE_JAM_CMD_AGREE` | `0.02` |  | double | ? | any | assumed | assumed | Jam monitor: largest difference between the commands of the engaged channels, normalised |
| `MCE_JAM_PERSIST` | `0.10` | 0.1 | double | s | any | analysis | imported | Jam monitor persistence |
| `MCE_SELFTEST_TIME` | `0.10` | 0.1 | double | s | any | design | imported | Duration of the power-up and reset self-test |
| `MCE_TEST_I_MIN` | `0.5` |  | double | ? | any | analysis: Self-test coil pulse: the measured current must reach this... | assumed | Self-test coil pulse: the measured current must reach this fraction of the test current |
| `MCE_LVDT_NOISE` | `3.0e-4` | 0.0003 | double | ? | any | assumed | assumed | LVDT noise, normalised rms |
| `MCE_LVDT_CAL_SD` | `1.5e-3` | 0.0015 | double | ? | any | assumed | assumed | Standard deviation of each channel's LVDT calibration offset, normalised |
| `MCE_SPOOL_CAL_SD` | `0.01` |  | double | ? | any | assumed | assumed | Standard deviation of each channel's spool LVDT calibration offset, rated openings |
| `MCE_SPOOL_NOISE` | `5.0e-4` | 0.0005 | double | ? | any | assumed | assumed | Spool LVDT noise, rated openings rms (0.25 um) |
| `MCE_SPEED_NOISE` | `0.5` |  | double | rad/s rms | any | design | imported | Resolver speed noise |
| `MCE_VBUS_NOISE` | `0.05` |  | double | V rms | any | design | imported | Supply voltage noise |
| `ACT_FLT_DDV_SHORT_OHM` | `0.5` |  | double | ohm | any | assumed | assumed | Coil short: resistance of the short across the coil terminals |
| `ACT_FLT_EMA_SHORT_OHM` | `0.05` |  | double | ohm | any | assumed | assumed | Winding short: resistance of the short across the winding-set terminals |
| `ACT_FLT_DDV_ISENSE_BIAS` | `0.5` |  | double | A | any | assumed | assumed | Current sensor bias injected by default |
| `ACT_FLT_EMA_ISENSE_BIAS` | `5.0` |  | double | A | any | assumed | assumed | Current sensor bias injected by default |
| `ACT_FLT_OVERTEMP_RATE` | `20.0` |  | double | K/s | any | assumed | assumed | Over-temperature failure: heating rate of the power stage injected by default |
| `ACT_LVDT_K` | `0.5` |  | double | - | 0.5 .. 0.5 | definition: ratiometric LVDT demodulation | imported | LVDT secondary amplitudes per unit of the excitation: a = K (1 + x), b = K (1 - x), so that a + b is constant and a - b is the position x (-1 .. 1) |
| `ACT_FIGHT_MIN_CH` | `2u` |  | unsigned | count | 2 .. 2 | definition: a force fight is between two or more channels | imported | Channels that must be driving before a force fight is measured |
| `ACT_FIGHT_K` | `0.5` |  | double | - | 0.5 .. 0.5 | definition | imported | Force fight: this fraction of the spread of the channel currents, so that two channels driving +i and -i fight with i |
| `MCE_DITHER_DUTY` | `0.5` |  | double | - | 0.5 .. 0.5 | design | imported | Fraction of the dither period spent at +d (a symmetric square wave) |
| `MCE_SELFTEST_SPLIT` | `0.5` |  | double | - | 0.5 .. 0.5 | design | imported | Fraction of the power-up self test spent driving positive current (the rest negative) |

### params/sim_advice.ini

Header `sim/advice_params.h`; domain simulator; 20 parameters. Parameters of the pilot guidance of the simulator (sim/advice.c): the advice of the crew alerts, the state notes, the autopilot step and the crash record. Test equipment: not airborne software.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `ADVICE_STEPS_MAX` | `3u` |  | unsigned | count | 1 .. 3 | design | assumed | Most steps of the "do" of one alert |
| `ADVICE_MSG_MAX` | `128u` |  | unsigned | count | 64 .. 255 | design: covers fcs_cas_t with room, as AURAL_MSG_MAX | assumed | Message numbers the advice tracks (the flight computers' CAS_COUNT must be at or below) |
| `ADVICE_WHY_TEXT` | `280u` |  | unsigned | bytes | 128 .. 1024 | design: 110 characters of the sentence, an injected failure of ST_INJECTED_TEXT and the words round it | assumed | Longest "why" of an alert as served: the sentence of the database and the cause in brackets, with its terminating zero |
| `ADVICE_ITEM_JSON` | `2048u` |  | unsigned | bytes | 1024 .. 8192 | design: three steps and a source of 120 characters, a why of ADVICE_WHY_TEXT and four live values, escaped | assumed | Buffer for the advice of one alert as JSON (why, do, source, cause, fault, live values) |
| `ADVICE_INJ_MAX` | `128u` |  | unsigned | count | 16 .. 256 | design: more than the FAULTS tab can show at once | assumed | Most injected failures listed in the status and looked at for the cause of an alert |
| `ADVICE_STATUS_JSON` | `3072u` |  | unsigned | bytes | 1024 .. 16384 | design: ADVICE_ITEM_JSON and the message, level and count round it | assumed | Buffer for the "advice" object of the status (the alert to read now with its advice) |
| `ADVICE_STEP_HZ` | `20.0` |  | double | Hz | 4.0 .. 200.0 | design | assumed | Rate at which the simulator looks at the alerts and the aircraft state for the advice and the state notes |
| `ADVICE_FAULT_ANY` | `(-1)` |  | int | - | -1 .. -1 | definition | reviewed | Detail of a fault of an advice entry that stands for any detail |
| `ADVICE_NOTE_TEXT` | `112u` |  | unsigned | bytes | 48 .. 120 | design: one line of the overlay at 1080p | assumed | Longest state note, with its terminating zero (at most WORLD_EVENT_TEXT_LEN) |
| `ADVICE_NOTES_MAX` | `6u` |  | unsigned | count | 2 .. 16 | design: two engines, the autopilot and a refusal in one step, with room | assumed | Most notes one step can give |
| `ADVICE_ENG_MERGE_S` | `1.5` |  | double | s | 0.2 .. 5.0 | design | assumed | Time one engine's change waits for the same change of the other engine, so that both give one note ("ENGINES: FLY") |
| `ADVICE_AP_SETTLE_S` | `0.4` |  | double | s | 0.1 .. 2.0 | design | assumed | Time the engaged autopilot modes must stay the same before their change is noted |
| `ADVICE_REFUSE_S` | `0.8` |  | double | s | 0.2 .. 3.0 | design | assumed | Time after a mode button within which the mode must be engaged, else the press is noted as refused with the reason |
| `ADVICE_ENG_REFUSE_S` | `2.0` |  | double | s | 0.5 .. 10.0 | design | assumed | Time after an engine switch is moved up within which the engine must leave OFF, ABORT or FAILED, else the note says why it did not start |
| `ADVICE_PENDING_MAX` | `8u` |  | unsigned | count | 2 .. 32 | design | assumed | Mode button presses waiting for their result at once |
| `ADVICE_BTN_AGAIN_S` | `3.0` |  | double | s | 0.5 .. 10.0 | design | assumed | Time after AP OFF within which the autopilot going off is taken as the pilot's own choice (no reason is given in the note) |
| `ADVICE_CRASH_GROUND_AGL_M` | `8.0` |  | double | m | 1.0 .. 30.0 | design | assumed | Height above the ground at or below which a crash without an obstacle hit is a contact with the ground (above it: a failure in flight) |
| `ADVICE_AGAIN_HEIGHT_M` | `30.0` |  | double | m | 3.0 .. 300.0 | design | assumed | Height above the ground of the hover of "fly again from here" |
| `ADVICE_CRASH_JSON` | `1024u` |  | unsigned | bytes | 512 .. 4096 | design | assumed | Buffer for the crash record as JSON |
| `ADVICE_CMD_TEXT` | `120u` |  | unsigned | bytes | 64 .. 256 | design | assumed | Longest command of a "fly again" choice, with its terminating zero |

### params/sim_app.ini

Header `sim/app_params.h`; domain simulator; 41 parameters. Parameters of the AZOS desktop app host (sim/app_host.c): the pages the simulator opens in app windows (ui open), the Unreal image generator it starts and stops (ig start, ig stop), the app settings kept next to local_config.json, the instance file the Start-menu starter reads, and the monitors. Test equipment: not airborne software.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `APP_PAGE_COUNT` | `5` |  | int | count | 1 .. 16 | design | assumed | Pages "ui open" knows: launcher, telemetry, groundstation, mission, scenarios |
| `APP_TITLE_MAX` | `64` |  | int | bytes | 16 .. 256 | design | assumed | Longest window title of an app page, with its terminating NUL |
| `APP_URL_MAX` | `160` |  | int | bytes | 64 .. 1024 | design | assumed | Longest address of an app page (http://localhost:&lt;port>/&lt;page>?&lt;query>), with its NUL |
| `APP_PATH_MAX` | `520` |  | int | bytes | 260 .. 4096 | definition: MAX_PATH of the Win32 API | assumed | Longest file path the app host builds (browser, profile, IG executable, settings), with its NUL |
| `APP_CMDLINE_MAX` | `4096` |  | int | bytes | 1024 .. 32768 | design | assumed | Longest command line the app host starts (browser or image generator), with its NUL |
| `APP_LAUNCHER_W` | `820` |  | int | px | 400 .. 4096 | design | assumed | Width of the launcher window |
| `APP_LAUNCHER_H` | `860` |  | int | px | 300 .. 4096 | design | assumed | Height of the launcher window |
| `APP_LAUNCHER_MARGIN` | `2` |  | int | count | 1 .. 8 | definition: halves centre the window | assumed | The launcher window is centred: (monitor size - window size) / APP_LAUNCHER_MARGIN from the monitor's corner |
| `APP_TAG_TIMEOUT_S` | `30.0` |  | double | s | 1.0 .. 300.0 | design | assumed | How long the app host looks for a new app window to give it the AZOS taskbar identity |
| `APP_TAG_POLL_S` | `0.25` |  | double | s | 0.05 .. 5.0 | design | assumed | Period of the search for new app windows while one is awaited |
| `APP_TAG_PENDING` | `8` |  | int | count | 1 .. 32 | design | assumed | App windows awaited at once |
| `APP_AUMID` | `"Azouz2K21.AZOS"` |  | string | - |  | design | assumed | Application User Model ID of the AZOS Start-menu shortcut and of the app windows, so the taskbar groups them under the pinned AZOS entry (tools/app/install.ps1 uses the same) |
| `APP_WINDOW_CLASS` | `"Chrome_WidgetWin_1"` |  | string | - |  | definition: Chromium's top-level window class on Windows | assumed | Window class of a Chromium (Edge, Chrome) top-level window: only such windows are tagged or raised |
| `APP_PROFILE_DIR` | `"AZOS\\browser"` |  | string | - |  | design | assumed | Browser profile of the app windows, under %LOCALAPPDATA%: the user's own browser profile is left alone, and the windows open without tabs, address bar or first-run pages |
| `APP_ENV_PROFILE` | `"AZOS_BROWSER_PROFILE"` |  | string | - |  | design | assumed | Environment variable that gives another browser profile folder (tests) |
| `APP_ENV_BROWSER` | `"AZOS_BROWSER"` |  | string | - |  | design | assumed | Environment variable that names the browser executable (Edge or Chrome) to use |
| `APP_SETTINGS_FILE` | `"app_settings.json"` |  | string | - |  | design | assumed | The app settings, in the ground station folder next to local_config.json (gitignored) |
| `APP_INSTANCE_FILE` | `"sitl_instance.json"` |  | string | - |  | design | assumed | The running simulator's process ID and port, next to its NVM folder (beside geo_origin.cfg), for the Start-menu starter; removed when the simulator stops |
| `APP_PORT_FIRST` | `8090` |  | int | - | 1024 .. 65535 | design | assumed | First HTTP port the simulator started by the AZOS app (--app) tries when --port is not given |
| `APP_PORT_COUNT` | `10` |  | int | count | 1 .. 1000 | design | assumed | HTTP ports tried by the simulator started by the AZOS app, from APP_PORT_FIRST up (8090 to 8099); tools/app/azos_app.pyw looks for a running simulator on 8080 to 8099 |
| `APP_FILE_MAX` | `2048` |  | int | bytes | 256 .. 65536 | design | assumed | Largest settings file read |
| `APP_JSON_MAX` | `3072` |  | int | bytes | 512 .. 65536 | design | assumed | Largest "app" object of the status message (settings, monitors, IG process) |
| `APP_MSG_MAX` | `200` |  | int | bytes | 64 .. 1024 | design | assumed | Longest last-action message of the app host shown by the launcher |
| `APP_MONITORS_MAX` | `8` |  | int | count | 1 .. 32 | design | assumed | Monitors listed; a monitor number is 1 to this |
| `APP_MONITOR_POLL_S` | `5.0` |  | double | s | 0.5 .. 60.0 | design | assumed | Period of the monitor enumeration (a monitor plugged in or out appears in the list) |
| `APP_DECIMAL` | `10` |  | int | - | 10 .. 10 | definition | reviewed | Base of the numbers in monitor device names and command arguments |
| `APP_CIGI_PORT_DEFAULT` | `47100` |  | int | - | 1024 .. 65535 | icd: docs/icd/cigi-ig.md | assumed | UDP port the IG listens on for CIGI when started by the app (CigiPort in the IG's DefaultGame.ini) |
| `APP_PORT_MAX` | `65535` |  | int | - | 65535 .. 65535 | standard: RFC 793 and RFC 768, 16-bit port field | reviewed | Highest UDP or TCP port number |
| `APP_IG_HOST` | `"127.0.0.1"` |  | string | - |  | design | assumed | Address the simulator sends CIGI to after starting the IG on this computer |
| `APP_ENV_IG_PACKAGE` | `"AZOS_IG_PACKAGE"` |  | string | - |  | design | assumed | Environment variable of the packaged IG folder (as ig/unreal/run_ig.bat) |
| `APP_IG_PACKAGE_DEFAULT` | `"D:\\AzosIG\\package"` |  | string | - |  | design | assumed | Packaged IG folder when AZOS_IG_PACKAGE is not set (ig/unreal/build.ps1, run_ig.bat) |
| `APP_IG_PACKAGE_EXE` | `"Windows\\AzosIG.exe"` |  | string | - |  | design | assumed | The packaged IG's executable in its folder |
| `APP_IG_PACKAGE_USER` | `"user"` |  | string | - |  | design | assumed | The packaged IG's user folder (-userdir) in its folder, as run_ig.bat |
| `APP_ENV_UE_DIR` | `"AZOS_UE_DIR"` |  | string | - |  | design | assumed | Environment variable of the Unreal Engine folder (as run_ig.bat) |
| `APP_UE_DIR_DEFAULT` | `"D:\\Epic Games\\UE_5.8"` |  | string | - |  | design | assumed | Unreal Engine folder when AZOS_UE_DIR is not set |
| `APP_UE_EDITOR_EXE` | `"Engine\\Binaries\\Win64\\UnrealEditor.exe"` |  | string | - |  | design | assumed | The editor executable in the engine folder (the IG runs in its game mode, -game) |
| `APP_ENV_WORK_DIR` | `"AZOS_WORK_DIR"` |  | string | - |  | design | assumed | Environment variable of the IG's work folder (caches, project user folder; as run_ig.bat) |
| `APP_WORK_DIR_DEFAULT` | `"D:\\AzosIG"` |  | string | - |  | design | assumed | IG work folder when AZOS_WORK_DIR is not set (ig/unreal/setup.ps1) |
| `APP_UPROJECT` | `"ig\\unreal\\AzosIG\\AzosIG.uproject"` |  | string | - |  | design | assumed | The IG's Unreal project in the repository |
| `APP_QUIT_LINGER_S` | `0.5` |  | double | s | 0.1 .. 5.0 | design | assumed | After app quit, how long the simulator keeps serving so the app windows get the quit message before it stops |
| `APP_ORPHAN_QUIT_S` | `120.0` |  | double | s | 10.0 .. 86400.0 | design | reviewed | A simulator started by the AZOS app quits after this long with no window, no ground station and no IG |

### params/sim_aural.ini

Header `sim/aural_params.h`; domain simulator; 5 parameters. Parameters of the aural alert sequencer (sim/aural.c): when a warning repeats, the spacing of the alerts and the size of the message set. Test equipment: not airborne software.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `AURAL_REPEAT_S` | `5.0` |  | double | s | 2.0 .. 30.0 | design | assumed | A warning not yet acknowledged sounds again after this time |
| `AURAL_GAP_S` | `2.5` |  | double | s | 0.5 .. 10.0 | design | assumed | Shortest time from one alert to the next, so that they do not talk over each other |
| `AURAL_MSG_MAX` | `128u` |  | unsigned | count | 64 .. 128 | design: covers fcs_cas_t with room | assumed | Message numbers the sequencer tracks (the flight computers' CAS_COUNT must be below) |
| `AURAL_BITS_PER_WORD` | `32u` |  | unsigned | bits | 32 .. 32 | definition | reviewed | Bits in one word of the sounded-caution set |
| `AURAL_MSG_WORDS` | `(AURAL_MSG_MAX / AURAL_BITS_PER_WORD)` | 4 | unsigned | count | 2 .. 4 | definition | reviewed | Words of the sounded-caution set |

### params/sim_bcu.ini

Header `sim/bcu_host_params.h`; domain simulator; 9 parameters. Constants of the simulator's model of the backup control unit's computer and sensors (sim/bcu_host.c). Not airborne software.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `BCUH_TICKS_PER_FRAME` | `8u` |  | unsigned | steps | 1 .. 64 | design: docs/design/backup-fcs.md section 2 | reviewed | Simulator steps per frame of the backup control unit |
| `BCUH_RESET_HOLD_S` | `1.0` |  | double | s | 0.1 .. 10.0 | design: docs/design/backup-fcs.md section 6 | reviewed | Time the BACKUP RESET button stays pressed after the "bcu reset" command |
| `BCUH_SEED` | `0xBC01u` | 48129 | unsigned | - | 1 .. 0xFFFFFFFF | design: docs/design/backup-fcs.md section 6 | reviewed | Seed of the unit's sensor errors |
| `BCUH_ROUND` | `0.5` |  | double | - | 0.5 .. 0.5 | definition | reviewed | Rounding to the nearest count |
| `BCUH_GYRO_BIAS_DPS` | `0.2` |  | double | deg/s | 0.0 .. 10.0 | assumed | assumed | Bias of a backup rate gyro, 1 sigma |
| `BCUH_GYRO_NOISE_DPS` | `0.05` |  | double | deg/s | 0.0 .. 10.0 | assumed | assumed | Noise of a backup rate gyro per sample, 1 sigma |
| `BCUH_INCEPT_OFFSET` | `0.003` |  | double | - | 0.0 .. 0.1 | assumed | assumed | Offset of a backup inceptor sensor, of full travel, 1 sigma |
| `BCUH_INCEPT_NOISE` | `0.0005` |  | double | - | 0.0 .. 0.1 | assumed | assumed | Noise of a backup inceptor sensor per sample, of full travel, 1 sigma |
| `BCUH_GYRO_FAIL_STATUS` | `1u` |  | unsigned | - | 1 .. 255 | design: docs/design/backup-fcs.md section 6 | reviewed | Status word of the gyro unit with the injected failure |

### params/sim_bit.ini

Header `sim/bit_params.h`; domain simulator; 5 parameters. Sizes of the built-in-test view of the lanes (sim/bit_json.c): faults tracked, records sent and text buffers. Test equipment, host only.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `BIT_FAULTS_MAX` | `96u` |  | unsigned | - | (type) | assumed | assumed | FCS faults (code and detail) tracked per lane since the simulator started |
| `BIT_BUS_RECS` | `8u` |  | unsigned | - | (type) | assumed | assumed | Latest bus CBIT fault records of each lane in the status message |
| `BIT_FCS_CODES` | `512u` |  | unsigned | - | (type) | assumed | assumed | FCS fault codes looked up for the name catalogue |
| `BIT_STATUS_MAX` | `49152u` |  | unsigned | - | (type) | assumed | assumed | Bytes of the "bit" object of the status message |
| `BIT_CONFIG_MAX` | `12288u` |  | unsigned | - | (type) | assumed | assumed | Bytes of the {"type":"bit_config"} message |

### params/sim_camera.ini

Header `sim/camera_params.h`; domain simulator; 151 parameters. Constants of the forward stereo camera pair and of its software renderer (sim/camera.c, sim/cam_render.c, sim/cam_stream.c): geometry, lens, frame timing, sensor, light and weather, surfaces, the terrain map and the live picture. Test equipment, host only.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `CAM_W` | `480` |  | int | px | 64 .. 4096 | design | reviewed | Width of each camera's picture |
| `CAM_H` | `270` |  | int | px | 64 .. 4096 | design | reviewed | Height of each camera's picture |
| `CAM_F_PX` | `500.0` |  | double | px | 50.0 .. 10000.0 | design | reviewed | Nominal focal length of both cameras |
| `CAM_BASELINE_M` | `2.0` |  | double | m | 0.05 .. 10.0 | design | reviewed | Distance between the two cameras |
| `CAM_POS_X_M` | `2.0` |  | double | m | -10.0 .. 10.0 | design | reviewed | Cameras ahead of the reference point, body x |
| `CAM_POS_Z_M` | `0.9` |  | double | m | -5.0 .. 5.0 | design | reviewed | Cameras below the reference point, body z (down positive) |
| `CAM_TILT_DEG` | `3.0` |  | double | deg | -45.0 .. 45.0 | design | reviewed | Optical axes below the body x axis |
| `CAM_BUFFERS` | `2` |  | int | count | 2 .. 2 | definition | reviewed | Frames held: the one delivered and the one in work |
| `CAM_LENS_FX` | `{ 500.0, 501.2 }` |  | double[] | px | 50.0 .. 10000.0 | assumed: tolerance of a fixed-focus machine-vision lens | assumed | Focal length along x of each camera |
| `CAM_LENS_FY` | `{ 500.0, 501.2 }` |  | double[] | px | 50.0 .. 10000.0 | assumed: square pixels | assumed | Focal length along y of each camera |
| `CAM_LENS_CX` | `{ 241.3, 237.4 }` |  | double[] | px | 0.0 .. 4096.0 | assumed: mounting tolerance of the sensor | assumed | Principal point x of each camera (the middle of the picture is 239.5) |
| `CAM_LENS_CY` | `{ 133.3, 135.4 }` |  | double[] | px | 0.0 .. 4096.0 | assumed: mounting tolerance of the sensor | assumed | Principal point y of each camera (the middle of the picture is 134.5) |
| `CAM_LENS_K1` | `{ -0.120, -0.118 }` |  | double[] | - | -1.0 .. 1.0 | assumed: 4 mm C-mount lens class | assumed | Radial distortion k1 of each camera (on the squared radius) |
| `CAM_LENS_K2` | `{ 0.030, 0.029 }` |  | double[] | - | -1.0 .. 1.0 | assumed | assumed | Radial distortion k2 of each camera (on the fourth power of the radius) |
| `CAM_LENS_P1` | `{ 0.0004, -0.0003 }` |  | double[] | - | -0.1 .. 0.1 | assumed | assumed | Tangential distortion p1 of each camera |
| `CAM_LENS_P2` | `{ -0.0002, 0.0005 }` |  | double[] | - | -0.1 .. 0.1 | assumed | assumed | Tangential distortion p2 of each camera |
| `CAM_MOUNT_RX_DEG` | `{ 0.0, -0.10 }` |  | double[] | deg | -5.0 .. 5.0 | assumed: mounting tolerance of a machined beam | assumed | Mounting error of each camera about its x axis (right): the picture moves up or down |
| `CAM_MOUNT_RY_DEG` | `{ 0.0, 0.15 }` |  | double[] | deg | -5.0 .. 5.0 | assumed | assumed | Mounting error of each camera about its y axis (down): the picture moves sideways |
| `CAM_MOUNT_RZ_DEG` | `{ 0.0, 0.08 }` |  | double[] | deg | -5.0 .. 5.0 | assumed | assumed | Mounting error of each camera about its optical axis |
| `CAM_UNDIST_ITER` | `12` |  | int | count | 4 .. 100 | design | reviewed | Fixed-point steps that invert the lens distortion for the ray table |
| `CAM_VIGNETTE` | `0.25` |  | double | - | 0.0 .. 5.0 | assumed | assumed | Vignetting: the light at a pixel is 1 / (1 + CAM_VIGNETTE r^2)^2 of that on the axis, r the tangent of the ray's angle |
| `CAM_SHIFT_DEG` | `0.5` |  | double | deg | 0.01 .. 10.0 | design | reviewed | Turn of a camera about its x and y axes with the failure shift (knocked out of alignment) |
| `CAM_PERIOD_STEPS` | `160u` |  | unsigned | steps | 16 .. 16000 | design | reviewed | Simulation steps between two exposures (160 steps: 10 frames a second) |
| `CAM_LATENCY_STEPS` | `96u` |  | unsigned | steps | 8 .. 16000 | design | reviewed | Simulation steps from the exposure to the delivery of the frame (96 steps: 60 ms) |
| `CAM_ROWS_PER_STEP` | `8` |  | int | rows | 1 .. 4096 | design | reviewed | Rows of one camera drawn in one simulation step |
| `CAM_DN_LEVELS` | `256` |  | int | count | 256 .. 256 | definition | reviewed | Grey levels of a pixel (8 bits) |
| `CAM_BLACK_DN` | `4.0` |  | double | DN | 0.0 .. 64.0 | assumed: usual setting of a machine-vision sensor | assumed | Black level: grey level of a pixel without light |
| `CAM_DN_PER_E` | `0.0255` |  | double | DN/e- | 0.0001 .. 10.0 | assumed: 1/3 inch global-shutter sensor class, 3.45 um pixels binned 2 x 2 | assumed | Grey levels per electron at gain 1 |
| `CAM_READ_NOISE_E` | `3.0` |  | double | e- | 0.0 .. 100.0 | assumed: global-shutter CMOS sensor class | assumed | Read noise of a pixel |
| `CAM_DN_PER_MS` | `900.0` |  | double | DN/ms | 1.0 .. 1000000.0 | assumed: f/2.8 lens with a neutral filter | assumed | Grey levels per millisecond of exposure at gain 1 for unit radiance (a white surface lying in the light of a clear noon) |
| `CAM_EXP_MIN_MS` | `0.02` |  | double | ms | 0.001 .. 10.0 | assumed: global-shutter sensor class | assumed | Shortest exposure time |
| `CAM_EXP_MAX_MS` | `8.0` |  | double | ms | 0.1 .. 100.0 | design | reviewed | Longest exposure time |
| `CAM_GAIN_MAX` | `16.0` |  | double | - | 1.0 .. 1000.0 | assumed: global-shutter CMOS sensor class | assumed | Largest analogue gain (24 dB) |
| `CAM_AE_TARGET_DN` | `90.0` |  | double | DN | 8.0 .. 250.0 | design | reviewed | Mean grey level above black the automatic exposure aims at |
| `CAM_AE_RATE` | `0.5` |  | double | - | 0.01 .. 1.0 | design | reviewed | Share of the exposure error (in stops) corrected from one frame to the next |
| `CAM_AE_START_RAD` | `0.25` |  | double | - | 0.01 .. 2.0 | design | reviewed | Mean radiance the exposure of the first frame is set for |
| `CAM_AE_MEAN_MIN` | `0.5` |  | double | DN | 0.01 .. 10.0 | design | reviewed | Smallest mean grey level the automatic exposure divides by (a black picture) |
| `CAM_ILLUM_MIN` | `1.0e-9` | 1e-09 | double | - | 1e-12 .. 0.001 | design | reviewed | Smallest light the exposure of the first frame is worked out for |
| `CAM_NOISE_SEED` | `20261201uLL` |  | unsigned long long | - | (type) | design | reviewed | Seed of the pixel noise and of the rain streaks |
| `CAM_GAUSS_LUT` | `4096` |  | int | count | 256 .. 1048576 | design | reviewed | Standard normal numbers in the pixel noise table |
| `CAM_GAUSS_DROP` | `20` |  | int | bits | 0 .. 31 | definition | reviewed | Low bits dropped from the 32-bit random number that picks an entry of the noise table |
| `CAM_NOISE_SCALE_MAX` | `10.0` |  | double | - | 1.0 .. 1000.0 | design | reviewed | Largest noise scale of the command cam noise |
| `CAM_BLIND_T` | `0.03` |  | double | - | 0.0 .. 1.0 | design | reviewed | Share of the scene a blinded camera still sees (failure blind) |
| `CAM_BLIND_L` | `2.0` |  | double | - | 0.0 .. 100.0 | design | reviewed | Radiance of the veil over the picture of a blinded camera |
| `CAM_SUN_LAT_DEG` | `47.0` |  | double | deg | -90.0 .. 90.0 | definition: the 3D view's SKY.LATITUDE (groundstation/js/visual_config.js) | reviewed | Latitude for the sun's path |
| `CAM_SUN_DEC_DEG` | `15.0` |  | double | deg | -23.5 .. 23.5 | definition: the 3D view's SKY.DECLINATION | reviewed | Declination of the sun (early May) |
| `CAM_NOON_H` | `12.0` |  | double | h | 12.0 .. 12.0 | definition | reviewed | Local solar time of the sun's highest point |
| `CAM_DEG_PER_H` | `15.0` |  | double | deg/h | 15.0 .. 15.0 | definition | reviewed | Hour angle the sun moves in one hour |
| `CAM_LUX_EL_DEG` | `{ -18.0, -12.0, -6.0, 0.0, 6.0, 20.0, 60.0 }` |  | double[] | deg | -90.0 .. 90.0 | standard: twilight definitions (U.S. Naval Observatory) | reviewed | Sun elevations of the daylight table |
| `CAM_LUX_LOG10` | `{ -3.0, -2.1, 0.53, 2.6, 4.0, 4.7, 5.0 }` |  | double[] | log10(lx) | -6.0 .. 6.0 | assumed: published daylight and twilight illuminance tables | assumed | Decimal logarithm of the light on the ground at each elevation of CAM_LUX_EL_DEG |
| `CAM_TEN` | `10.0` |  | double | - | 10.0 .. 10.0 | definition | reviewed | Base of the decimal logarithm of the daylight table |
| `CAM_CLOUD_DIM` | `0.7` |  | double | - | 0.0 .. 1.0 | assumed | assumed | Share of the daylight a full cloud cover takes away |
| `CAM_RAIN_DIM` | `0.5` |  | double | - | 0.0 .. 1.0 | assumed | assumed | Share of the daylight the heaviest rain takes away |
| `CAM_DIRECT_MAX` | `0.8` |  | double | - | 0.0 .. 1.0 | assumed: clear-sky direct to global ratio | assumed | Sun's share of the light on the ground on a clear day with a high sun (the rest comes from the sky) |
| `CAM_DIRECT_EL_DEG` | `15.0` |  | double | deg | 1.0 .. 90.0 | design | reviewed | Sun elevation above which its share of the light is CAM_DIRECT_MAX; below, it falls smoothly to none at the horizon |
| `CAM_SUN_SIN_MIN` | `0.1` |  | double | - | 0.01 .. 1.0 | design | reviewed | Smallest sine of the sun's elevation in the light on a wall (a sun on the horizon) |
| `CAM_KOSCHMIEDER` | `3.912` |  | double | - | 3.912 .. 3.912 | standard: Koschmieder's law, ICAO Annex 3 meteorological optical range | reviewed | Extinction times visibility: the contrast of a black object against the horizon falls to 2 % at the visibility |
| `CAM_VIS_MIN_M` | `10.0` |  | double | m | 1.0 .. 1000.0 | design | reviewed | Smallest visibility the extinction is worked out for |
| `CAM_RAIN_EXT` | `0.0035` |  | double | 1/m | 0.0 .. 1.0 | assumed: heavy rain of 25 mm/h | assumed | Extinction added by the heaviest rain (rain 1): a visibility of 1100 m in the rain alone |
| `CAM_RAIN_STREAKS` | `220.0` |  | double | count | 0.0 .. 100000.0 | assumed | assumed | Rain streaks in one picture in the heaviest rain |
| `CAM_RAIN_LEN_MIN` | `4` |  | int | px | 1 .. 1000 | design | reviewed | Shortest rain streak |
| `CAM_RAIN_LEN_RANGE` | `10.0` |  | double | px | 0.0 .. 1000.0 | design | reviewed | Spread of the rain streak lengths above the shortest |
| `CAM_RAIN_STREAK_DN` | `22.0` |  | double | DN | 0.0 .. 255.0 | assumed | assumed | Grey levels a streak adds in the heaviest rain |
| `CAM_CLOUD_MIN_COVER` | `0.02` |  | double | - | 0.0 .. 1.0 | design | reviewed | Cloud cover below which no cloud layer is drawn |
| `CAM_CLOUD_IN_COVER` | `0.5` |  | double | - | 0.0 .. 1.0 | design | reviewed | Cloud cover from which an aircraft above the cloud base is in cloud |
| `CAM_CLOUD_VIS_M` | `80.0` |  | double | m | 5.0 .. 5000.0 | assumed: stratus | assumed | Visibility inside cloud |
| `CAM_CLOUD_TEXEL_M` | `24.0` |  | double | m | 1.0 .. 1000.0 | design | reviewed | Size of a texel of the cloud layer's texture (it repeats every 6 km) |
| `CAM_CLOUD_COVER` | `{ 0.0, 0.1, 0.25, 0.5, 0.75, 0.9, 1.0 }` |  | double[] | - | 0.0 .. 1.0 | design | reviewed | Cloud covers of the cloud threshold table |
| `CAM_CLOUD_THR` | `{ 3.5, 1.28, 0.674, 0.0, -0.674, -1.28, -3.5 }` |  | double[] | - | -10.0 .. 10.0 | definition: quantiles of the normal distribution | reviewed | Value of the cloud texture (in standard deviations) above which there is cloud, at each cover of CAM_CLOUD_COVER |
| `CAM_CLOUD_SOFT` | `0.5` |  | double | - | 0.01 .. 10.0 | design | reviewed | Width of the texture values over which a cloud's edge fades |
| `CAM_SKY_HOR` | `0.30` | 0.3 | double | - | 0.0 .. 5.0 | assumed: clear-sky luminance of about 8000 cd/m^2 at the horizon against 32 000 for white paper in the sun | assumed | Radiance of a clear sky at the horizon (1: a white surface lying in the light on the ground); the radiance at the horizon is also the colour of haze and fog |
| `CAM_SKY_ZEN` | `0.12` |  | double | - | 0.0 .. 5.0 | assumed | assumed | Radiance of a clear sky overhead |
| `CAM_SKY_OVERCAST` | `0.43` |  | double | - | 0.0 .. 5.0 | standard: CIE standard overcast sky (ISO 15469) | reviewed | Radiance of the sky under a full cloud cover at the horizon and between the clouds; with the cover the sky goes from the clear values to this one |
| `CAM_SKY_K` | `0.15` |  | double | - | 0.001 .. 10.0 | design | reviewed | Sine of the elevation at which the sky is halfway from the horizon's radiance to the zenith's |
| `CAM_CLOUD_L` | `0.60` | 0.6 | double | - | 0.0 .. 5.0 | assumed | assumed | Radiance of the base of scattered cloud |
| `CAM_CLOUD_L_OVERCAST` | `1.0` |  | double | - | 0.0 .. 5.0 | standard: CIE standard overcast sky (ISO 15469) | reviewed | Radiance of the base of a full cloud cover, seen from below |
| `CAM_HAZE_DEPTH_M` | `300.0` |  | double | m | 10.0 .. 10000.0 | design | reviewed | Depth of the hazy layer of air over the aircraft through which the sky is seen |
| `CAM_GLARE_K` | `24.0` |  | double | - | 0.0 .. 10000.0 | assumed: veiling glare of a coated lens | assumed | Radiance of the sun's disc as the lens spreads it, times the sun's share of the light |
| `CAM_GLARE_A0` | `1.5e-4` | 0.00015 | double | - | 1e-07 .. 1.0 | assumed | assumed | 1 - cosine of the angle from the sun at which the glare is half the disc's (1 deg) |
| `CAM_GLARE_MAX_DEG` | `75.0` |  | double | deg | 1.0 .. 180.0 | design | reviewed | Angle between the sun and the optical axis beyond which no glare is drawn (the sun is behind the lens hood) |
| `CAM_FAR_M` | `40000.0` |  | double | m | 1000.0 .. 1000000.0 | design | reviewed | Farthest terrain drawn |
| `CAM_FAR_VIS` | `2.0` |  | double | - | 0.5 .. 10.0 | design | reviewed | Visibilities beyond which terrain is not drawn (0.04 % of its contrast is left) |
| `CAM_FOG_LUT` | `1024` |  | int | count | 16 .. 1048576 | design | reviewed | Steps of the table of exp(-x) |
| `CAM_FOG_X_MAX` | `12.0` |  | double | - | 1.0 .. 100.0 | design | reviewed | Extinction lengths at the end of the table of exp(-x): 6e-6 of the light is left |
| `CAM_LUT_GUARD` | `2` |  | int | count | 2 .. 2 | definition | reviewed | Entries after the last step of a table, read when blending at its end |
| `CAM_FOG_SKIP` | `0.004` |  | double | - | 0.0 .. 1.0 | design | reviewed | Share of the light left below which the ground's texture is not worked out (under one grey level) |
| `CAM_TEX_SIZE` | `256` |  | int | texels | 16 .. 4096 | design | reviewed | Side of the fractal texture (a power of two); it repeats after that many texels |
| `CAM_TEX_LEVELS` | `7` |  | int | count | 2 .. 12 | design | reviewed | Levels of the texture: each half the side of the one before (256 down to 4 texels) |
| `CAM_TEX_TEXELS` | `(CAM_TEX_SIZE * CAM_TEX_SIZE * 2)` | 131072 | int | texels | 512 .. 33554432 | design | reviewed | Storage of the texture with its coarser levels (4/3 of the finest, rounded up) |
| `CAM_TEX_OCTAVES` | `7` |  | int | count | 1 .. 12 | design | reviewed | Octaves of value noise in the texture: 2, 4 .. 128 lattice cells across it |
| `CAM_TEX_CELLS0` | `2` |  | int | count | 1 .. 64 | design | reviewed | Lattice cells across the texture in its coarsest octave |
| `CAM_TEX_LACUNARITY` | `2` |  | int | - | 2 .. 2 | definition | reviewed | Ratio of the lattice of one octave to the one before |
| `CAM_TEX_PERSIST` | `0.8` |  | double | - | 0.1 .. 1.0 | design | reviewed | Amplitude of one octave relative to the one before |
| `CAM_TEX_SEED` | `7919uLL` |  | unsigned long long | - | (type) | design | reviewed | Seed of the texture's lattice values and of the panel brightness table |
| `CAM_TEX_TEXEL_M` | `0.25` |  | double | m | 0.01 .. 100.0 | design | reviewed | Size of a texel of the fine texture on the ground and on concrete (it repeats every 64 m) |
| `CAM_MACRO_TEXEL_M` | `6.0` |  | double | m | 0.1 .. 1000.0 | design | reviewed | Size of a texel of the coarse ground texture: fields and patches (it repeats every 1.5 km) |
| `CAM_GROUND_ALBEDO` | `0.22` |  | double | - | 0.01 .. 1.0 | assumed: grass and soil | assumed | Mean albedo of the ground |
| `CAM_GROUND_TEX` | `0.22` |  | double | - | 0.0 .. 2.0 | assumed | assumed | Contrast of the fine ground texture (standard deviation relative to the mean) |
| `CAM_GROUND_MACRO` | `0.30` | 0.3 | double | - | 0.0 .. 2.0 | assumed | assumed | Contrast of the coarse ground texture |
| `CAM_CONCRETE_ALBEDO` | `0.50` | 0.5 | double | - | 0.01 .. 1.0 | assumed: weathered concrete 0.4 to 0.55 | assumed | Mean albedo of an obstacle's concrete |
| `CAM_CONCRETE_TEX` | `0.10` | 0.1 | double | - | 0.0 .. 2.0 | assumed | assumed | Contrast of the concrete's texture |
| `CAM_ALBEDO_MIN` | `0.02` |  | double | - | 0.0 .. 1.0 | design | reviewed | Smallest albedo after the textures |
| `CAM_PANEL_W_M` | `8.0` |  | double | m | 0.5 .. 100.0 | definition: the 8 m texture of the obstacles in the 3D view | reviewed | Width of a concrete panel |
| `CAM_PANEL_H_M` | `4.0` |  | double | m | 0.5 .. 100.0 | design | reviewed | Height of a concrete panel (a storey) |
| `CAM_PANEL_VAR` | `0.08` |  | double | - | 0.0 .. 1.0 | assumed | assumed | Largest difference of a panel's albedo from the mean (each panel is a little lighter or darker) |
| `CAM_PANEL_LUT` | `256u` |  | unsigned | count | 16 .. 65536 | design | reviewed | Entries of the panel brightness table |
| `CAM_HASH_A` | `73u` |  | unsigned | - | 1 .. 65535 | design | reviewed | Multiplier of the panel's column in the index of the panel brightness table (a prime) |
| `CAM_HASH_B` | `151u` |  | unsigned | - | 1 .. 65535 | design | reviewed | Multiplier of the panel's row in that index (a prime) |
| `CAM_HASH_C` | `31u` |  | unsigned | - | 1 .. 65535 | design | reviewed | Multiplier of the obstacle's number in that index (a prime) |
| `CAM_JOINT_W_M` | `0.15` |  | double | m | 0.0 .. 5.0 | design | reviewed | Width of the joints between panels |
| `CAM_JOINT_DARK` | `0.5` |  | double | - | 0.0 .. 1.0 | design | reviewed | Share of the light a joint takes away |
| `CAM_FACE_SHIFT_M` | `37.3` |  | double | m | 0.0 .. 1000.0 | design | reviewed | Shift of the texture from one face of an obstacle to the next, so that no two faces look the same |
| `CAM_OBST_SHIFT_M` | `11.7` |  | double | m | 0.0 .. 1000.0 | design | reviewed | Shift of the texture from one obstacle to the next |
| `CAM_FACE_DIRECT_MAX` | `3.0` |  | double | - | 1.0 .. 100.0 | design | reviewed | Largest light of the sun on a wall relative to its light on the ground (a low sun facing the wall) |
| `CAM_FACE_SKY` | `0.5` |  | double | - | 0.0 .. 1.0 | definition | reviewed | Share of the sky's light a wall receives (it sees half the sky) |
| `CAM_FACE_BOUNCE` | `0.11` |  | double | - | 0.0 .. 1.0 | design | reviewed | Light the ground throws back on a wall or under a roof, relative to the light on the ground (half the ground's albedo) |
| `CAM_INC_MIN` | `0.05` |  | double | - | 0.001 .. 1.0 | design | reviewed | Smallest cosine of incidence when the size a pixel covers on a surface is worked out (3 deg from grazing) |
| `CAM_HALF` | `0.5` |  | double | - | 0.5 .. 0.5 | definition | reviewed | Half: half a pixel, the middle of two values, half the baseline |
| `CAM_QUARTER` | `0.25` |  | double | - | 0.25 .. 0.25 | definition | reviewed | A quarter: the mean of 2 x 2 texels |
| `CAM_TWO` | `2.0` |  | double | - | 2.0 .. 2.0 | definition | reviewed | Two: the tangential terms of the Brown-Conrady model, the smoothstep 3 t^2 - 2 t^3, a full size from a half size |
| `CAM_HERMITE_3` | `3.0` |  | double | - | 3.0 .. 3.0 | definition | reviewed | Three: the smoothstep 3 t^2 - 2 t^3 |
| `CAM_NEAR_M` | `0.2` |  | double | m | 0.001 .. 10.0 | design | reviewed | Nearest distance along the optical axis at which anything is drawn |
| `CAM_T_SKY` | `1.0e9` | 1000000000.0 | double | m | 1000000.0 .. 1e+30 | design | reviewed | Distance that stands for the sky in the depth map |
| `CAM_DIR_EPS` | `1.0e-6` | 1e-06 | double | - | 1e-12 .. 0.001 | design | reviewed | Component of a ray's direction below which the ray runs along a surface |
| `CAM_ROT_EPS` | `1.0e-12` | 1e-12 | double | rad | 1e-15 .. 1e-06 | design | reviewed | Rotation vector shorter than which no rotation is applied |
| `CAM_LAYERS` | `2` |  | int | count | 2 .. 2 | definition | reviewed | Obstacle surfaces kept for each pixel: the nearest and the next (seen beside the first's edge) |
| `CAM_BOX_CORNERS` | `8` |  | int | count | 8 .. 8 | definition | reviewed | Corners of an obstacle's box |
| `CAM_CORNER_U` | `1` |  | int | - | 1 .. 1 | definition | reviewed | Bit of a corner's number: at the far end of the length |
| `CAM_CORNER_V` | `2` |  | int | - | 2 .. 2 | definition | reviewed | Bit of a corner's number: at the far side of the width |
| `CAM_CORNER_Z` | `4` |  | int | - | 4 .. 4 | definition | reviewed | Bit of a corner's number: at the top |
| `CAM_BBOX_PAD_PX` | `2.0` |  | double | px | 0.0 .. 100.0 | design | reviewed | Pixels added round the corners of an obstacle in the picture (its edges bow between the corners through the lens) |
| `CAM_FINE_PX` | `3.0` |  | double | px | 1.0 .. 100.0 | design | reviewed | Apparent size below which an obstacle is searched between the pixel centres |
| `CAM_FINE_SUB` | `4` |  | int | count | 2 .. 64 | design | reviewed | Places per pixel at which an obstacle thinner than a pixel is searched |
| `CAM_EDGE_ITER` | `6` |  | int | count | 1 .. 30 | design | reviewed | Halvings that find where an obstacle's outline crosses a row: 1/64 pixel |
| `CAM_LVL_NU` | `384` |  | int | count | 16 .. 8192 | design | reviewed | Most columns of the terrain map |
| `CAM_LVL_NV` | `288` |  | int | count | 16 .. 8192 | design | reviewed | Most rows of the terrain map |
| `CAM_LVL_F_PX` | `250.0` |  | double | px | 10.0 .. 10000.0 | design | reviewed | Columns and rows of the terrain map per unit tangent: half the cameras' focal length |
| `CAM_LVL_CELL` | `2` |  | int | count | 2 .. 2 | definition | reviewed | Points of a cell of the terrain map along one axis (and of a step between two neighbours) |
| `CAM_LVL_BORDER_STEP` | `16` |  | int | px | 1 .. 1024 | design | reviewed | Pixels between the border rays that size the terrain map |
| `CAM_LVL_DX_MIN` | `0.05` |  | double | - | 0.001 .. 1.0 | design | reviewed | Smallest forward component of a ray on the terrain map (87 deg from the heading) |
| `CAM_LVL_STEP_MIN_M` | `1.0` |  | double | m | 0.01 .. 100.0 | design | reviewed | Shortest step of the march over the terrain, and its first distance |
| `CAM_LVL_STEP_REL` | `0.04` |  | double | - | 0.001 .. 1.0 | design | reviewed | Step of the march over the terrain as a share of the distance |
| `CAM_LVL_EDGE` | `0.25` |  | double | - | 0.01 .. 1.0 | design | reviewed | Relative difference of two neighbours of the terrain map beyond which they are two surfaces (a ridge in front of far ground) and are not blended |
| `CAM_STREAM_MAGIC` | `"AZCM"` |  | string | - |  | definition: docs/icd/ground-station-protocol.md, Camera | reviewed | First four bytes of a picture message |
| `CAM_STREAM_VERSION` | `1` |  | int | - | 1 .. 255 | definition: docs/icd/ground-station-protocol.md, Camera | reviewed | Layout of the picture message |
| `CAM_STREAM_HEAD` | `32` |  | int | bytes | 32 .. 32 | definition: docs/icd/ground-station-protocol.md, Camera | reviewed | Bytes of the picture message before the grey levels |
| `CAM_STREAM_F_VALID` | `0x1` | 1 | int | - | 1 .. 1 | definition: docs/icd/ground-station-protocol.md, Camera | reviewed | Flag of the picture message: the camera delivered a picture |
| `CAM_STREAM_F_ON` | `0x2` | 2 | int | - | 2 .. 2 | definition: docs/icd/ground-station-protocol.md, Camera | reviewed | Flag of the picture message: the cameras are switched on |
| `CAM_STREAM_BACKLOG` | `(2u * 1024u * 1024u)` | 2097152 | unsigned | bytes | 65536 .. 1073741824 | design | reviewed | Unsent bytes of a watching client above which a picture is not queued for it |
| `CAM_STREAM_WATCHERS` | `8` |  | int | count | 1 .. 60 | design | reviewed | Clients that can watch the picture at one time |
| `CAM_JSON_MAX` | `640u` |  | unsigned | bytes | 256 .. 65536 | design | reviewed | Size of the camera JSON object of the status message |

### params/sim_cigi.ini

Header `sim/cigi_params.h`; domain simulator; 135 parameters. Constants of the CIGI 3.3 subset used between the simulator (host) and the image generator (docs/icd/cigi-ig.md). Values are from the CIGI 3.3 ICD (SISO, Nov. 2008): packet identifiers and sizes (Table 1), field positions and bit fields (one figure per packet). Test equipment: not airborne software.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `CIGI_MAJOR_VERSION` | `3u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), IG Control and Start of Frame, byte 2 | imported | Major version |
| `CIGI_MINOR_VERSION` | `3u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO), minor version 3 in IG Control | reviewed | Minor version 3 = CIGI 3.3 |
| `CIGI_MAGIC` | `0x8000u` | 32768 | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), IG Control and Start of Frame, Byte Swap Magic Number | imported | Byte-swap magic number as written by the sender |
| `CIGI_MAGIC_SWAPPED` | `0x0080u` | 128 | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Byte Swap Magic Number read in the other byte order | imported | The magic number read with the wrong byte order |
| `CIGI_HEADER_BYTES` | `2u` |  | unsigned | bytes | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), packet header: Packet ID and Packet Size, one byte each | imported | Packet ID and Packet Size |
| `CIGI_US_PER_TICK` | `10u` |  | unsigned | us | (type) | standard: CIGI ICD version 3.3 (SISO), IG Control timestamp in 10 us ticks | reviewed | Microseconds per timestamp tick |
| `CIGI_COMPONENT_WORDS` | `6u` |  | unsigned | count | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Component Control, Component Data 1 to 6 | imported | Component Data words in a Component Control packet |
| `CIGI_VERSION_OFFSET` | `2u` |  | unsigned | bytes | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), IG Control and Start of Frame, byte 2 | imported | Byte of the major version in IG Control / Start of Frame |
| `CIGI_MAGIC_OFFSET` | `6u` |  | unsigned | bytes | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), IG Control and Start of Frame, bytes 6-7 | imported | First byte of the magic number in IG Control / Start of Frame |
| `CIGI_ID_IG_CTRL` | `1u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers) | imported | Packet ID of IG Control |
| `CIGI_ID_ENTITY_CTRL` | `2u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers) | imported | Packet ID of Entity Control |
| `CIGI_ID_COMPONENT_CTRL` | `4u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers) | imported | Packet ID of Component Control |
| `CIGI_ID_ARTPART_CTRL` | `6u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers) | imported | Packet ID of Articulated Part Control |
| `CIGI_ID_RATE_CTRL` | `8u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers) | imported | Packet ID of Rate Control |
| `CIGI_ID_CELESTIAL_CTRL` | `9u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers) | imported | Packet ID of Celestial Sphere Control |
| `CIGI_ID_ATMOS_CTRL` | `10u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers) | imported | Packet ID of Atmosphere Control |
| `CIGI_ID_WEATHER_CTRL` | `12u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers) | imported | Packet ID of Weather Control |
| `CIGI_ID_VIEW_CTRL` | `16u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers) | imported | Packet ID of View Control |
| `CIGI_ID_VIEW_DEF` | `21u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers) | imported | Packet ID of View Definition |
| `CIGI_ID_HOT_REQ` | `24u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers) | imported | Packet ID of HAT/HOT Request |
| `CIGI_ID_SOF` | `101u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers) | imported | Packet ID of Start of Frame |
| `CIGI_ID_HOT_RESP` | `102u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers) | imported | Packet ID of HAT/HOT Response |
| `CIGI_ID_HOT_XRESP` | `103u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers) | imported | Packet ID of HAT/HOT Extended Response |
| `CIGI_ID_COLL_SEG_DEF` | `22u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers) | imported | Packet ID of Collision Detection Segment Definition (host to IG) |
| `CIGI_ID_COLL_SEG_NOTIF` | `113u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers) | imported | Packet ID of Collision Detection Segment Notification (IG to host) |
| `CIGI_ID_EVENT` | `116u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers) | imported | Packet ID of Event Notification (IG to host) |
| `CIGI_SIZE_IG_CTRL` | `24u` |  | unsigned | bytes | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes) | imported | Size of the IG Control packet |
| `CIGI_SIZE_ENTITY_CTRL` | `48u` |  | unsigned | bytes | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes) | imported | Size of the Entity Control packet |
| `CIGI_SIZE_COMPONENT_CTRL` | `32u` |  | unsigned | bytes | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes) | imported | Size of the Component Control packet |
| `CIGI_SIZE_ARTPART_CTRL` | `32u` |  | unsigned | bytes | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes) | imported | Size of the Articulated Part Control packet |
| `CIGI_SIZE_RATE_CTRL` | `32u` |  | unsigned | bytes | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes) | imported | Size of the Rate Control packet |
| `CIGI_SIZE_CELESTIAL_CTRL` | `16u` |  | unsigned | bytes | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes) | imported | Size of the Celestial Sphere Control packet |
| `CIGI_SIZE_ATMOS_CTRL` | `32u` |  | unsigned | bytes | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes) | imported | Size of the Atmosphere Control packet |
| `CIGI_SIZE_WEATHER_CTRL` | `56u` |  | unsigned | bytes | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes) | imported | Size of the Weather Control packet |
| `CIGI_SIZE_VIEW_CTRL` | `32u` |  | unsigned | bytes | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes) | imported | Size of the View Control packet |
| `CIGI_SIZE_VIEW_DEF` | `32u` |  | unsigned | bytes | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes) | imported | Size of the View Definition packet |
| `CIGI_SIZE_HOT_REQ` | `32u` |  | unsigned | bytes | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes) | imported | Size of the HAT/HOT Request packet |
| `CIGI_SIZE_SOF` | `24u` |  | unsigned | bytes | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes) | imported | Size of the Start of Frame packet |
| `CIGI_SIZE_HOT_RESP` | `16u` |  | unsigned | bytes | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes) | imported | Size of the HAT/HOT Response packet |
| `CIGI_SIZE_HOT_XRESP` | `40u` |  | unsigned | bytes | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes) | imported | Size of the HAT/HOT Extended Response packet |
| `CIGI_SIZE_COLL_SEG_DEF` | `40u` |  | unsigned | bytes | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes) | imported | Size of the Collision Detection Segment Definition packet |
| `CIGI_SIZE_COLL_SEG_NOTIF` | `16u` |  | unsigned | bytes | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes) | imported | Size of the Collision Detection Segment Notification packet |
| `CIGI_SIZE_EVENT` | `16u` |  | unsigned | bytes | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes) | imported | Size of the Event Notification packet |
| `CIGI_EVENT_WORDS` | `3u` |  | unsigned | words | 3 .. 3 | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Event Notification (Event Data 1 to 3) | imported | Event Data words of an Event Notification |
| `CIGI_BITS_PER_BYTE` | `8u` |  | unsigned | bits | (type) | definition: 8 bits per byte | reviewed | Bits per byte |
| `CIGI_BYTE_MASK` | `0xFFu` | 255 | unsigned | mask | (type) | definition | imported | Mask of one byte |
| `CIGI_U16_BYTES` | `2u` |  | unsigned | bytes | (type) | definition | imported | Bytes of a 16-bit field |
| `CIGI_U32_BYTES` | `4u` |  | unsigned | bytes | (type) | definition | imported | Bytes of a 32-bit field |
| `CIGI_U64_BYTES` | `8u` |  | unsigned | bytes | (type) | definition | imported | Bytes of a 64-bit field |
| `CIGI_U32_BITS` | `32u` |  | unsigned | bits | (type) | definition | imported | Bits of a 32-bit field |
| `CIGI_FLAG_MASK` | `0x01u` | 1 | unsigned | mask | (type) | definition | imported | One-bit field |
| `CIGI_2BIT_MASK` | `0x03u` | 3 | unsigned | mask | (type) | definition | imported | Two-bit field |
| `CIGI_3BIT_MASK` | `0x07u` | 7 | unsigned | mask | (type) | definition | imported | Three-bit field |
| `CIGI_4BIT_MASK` | `0x0Fu` | 15 | unsigned | mask | (type) | definition | imported | Four-bit field |
| `CIGI_6BIT_MASK` | `0x3Fu` | 63 | unsigned | mask | (type) | definition | imported | Six-bit field |
| `CIGI_MODE_SHIFT` | `0u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), IG Control and Start of Frame packet layout | imported | IG Mode, 2 bits |
| `CIGI_TSVALID_SHIFT` | `2u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), IG Control and Start of Frame packet layout | imported | Timestamp Valid |
| `CIGI_IGC_EXTRAP_SHIFT` | `3u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), IG Control packet layout | imported | IG Control: Extrapolation/Interpolation Enable |
| `CIGI_SOF_ERM_SHIFT` | `3u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Start of Frame packet layout | imported | Start of Frame: Earth Reference Model |
| `CIGI_MINOR_SHIFT` | `4u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), IG Control and Start of Frame packet layout | imported | Minor Version, 4 bits |
| `CIGI_ENT_STATE_SHIFT` | `0u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control packet layout | imported | Entity State, 2 bits |
| `CIGI_ENT_ATTACH_SHIFT` | `2u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control packet layout | imported | Entity Control: Attach State |
| `CIGI_ENT_COLLISION_SHIFT` | `3u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control packet layout | imported | Entity Control: Collision Detection Enable |
| `CIGI_ENT_INHERIT_SHIFT` | `4u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control packet layout | imported | Entity Control: Inherit Alpha |
| `CIGI_ENT_CLAMP_SHIFT` | `5u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control packet layout | imported | Ground/Ocean Clamp, 2 bits |
| `CIGI_ENT_ANIM_DIR_SHIFT` | `0u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control packet layout | imported | Entity Control byte 5 |
| `CIGI_ENT_ANIM_LOOP_SHIFT` | `1u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control packet layout | imported | Entity Control byte 5 |
| `CIGI_ENT_ANIM_STATE_SHIFT` | `2u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control packet layout | imported | Animation State, 2 bits |
| `CIGI_ENT_EXTRAP_SHIFT` | `4u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control packet layout | imported | Linear Extrapolation/Interpolation Enable |
| `CIGI_ART_ENABLE_SHIFT` | `0u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Articulated Part Control packet layout | imported | Articulated Part Enable |
| `CIGI_ART_X_SHIFT` | `1u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Articulated Part Control packet layout | imported | Articulated Part Control: X Offset Enable |
| `CIGI_ART_Y_SHIFT` | `2u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Articulated Part Control packet layout | imported | Articulated Part Control: Y Offset Enable |
| `CIGI_ART_Z_SHIFT` | `3u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Articulated Part Control packet layout | imported | Articulated Part Control: Z Offset Enable |
| `CIGI_ART_ROLL_SHIFT` | `4u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Articulated Part Control packet layout | imported | Articulated Part Control: Roll Enable |
| `CIGI_ART_PITCH_SHIFT` | `5u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Articulated Part Control packet layout | imported | Articulated Part Control: Pitch Enable |
| `CIGI_ART_YAW_SHIFT` | `6u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Articulated Part Control packet layout | imported | Articulated Part Control: Yaw Enable |
| `CIGI_VIEW_X_SHIFT` | `0u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Control packet layout | imported | View Control: X Offset Enable; the others follow |
| `CIGI_VIEW_Y_SHIFT` | `1u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Control packet layout | imported | View Control: Y Offset Enable |
| `CIGI_VIEW_Z_SHIFT` | `2u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Control packet layout | imported | View Control: Z Offset Enable |
| `CIGI_VIEW_ROLL_SHIFT` | `3u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Control packet layout | imported | View Control: Roll Enable |
| `CIGI_VIEW_PITCH_SHIFT` | `4u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Control packet layout | imported | View Control: Pitch Enable |
| `CIGI_VIEW_YAW_SHIFT` | `5u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Control packet layout | imported | View Control: Yaw Enable |
| `CIGI_RATE_PART_SHIFT` | `0u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Rate Control packet layout | imported | Apply to Articulated Part |
| `CIGI_RATE_LOCAL_SHIFT` | `1u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Rate Control packet layout | imported | Coordinate System |
| `CIGI_CEL_EPHEMERIS_SHIFT` | `0u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Celestial Sphere Control packet layout | imported | Celestial Sphere Control byte 4 |
| `CIGI_CEL_SUN_SHIFT` | `1u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Celestial Sphere Control packet layout | imported | Celestial Sphere Control byte 4 |
| `CIGI_CEL_MOON_SHIFT` | `2u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Celestial Sphere Control packet layout | imported | Celestial Sphere Control byte 4 |
| `CIGI_CEL_STARS_SHIFT` | `3u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Celestial Sphere Control packet layout | imported | Celestial Sphere Control byte 4 |
| `CIGI_CEL_DATE_VALID_SHIFT` | `4u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Celestial Sphere Control packet layout | imported | Celestial Sphere Control byte 4 |
| `CIGI_WX_ENABLE_SHIFT` | `0u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control packet layout | imported | Weather Control byte 6 and byte 7 |
| `CIGI_WX_SCUD_SHIFT` | `1u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control packet layout | imported | Weather Control byte 6 and byte 7 |
| `CIGI_WX_RANDOM_WINDS_SHIFT` | `2u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control packet layout | imported | Weather Control byte 6 and byte 7 |
| `CIGI_WX_LIGHTNING_SHIFT` | `3u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control packet layout | imported | Weather Control byte 6 and byte 7 |
| `CIGI_WX_CLOUD_TYPE_SHIFT` | `4u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control packet layout | imported | Cloud Type, 4 bits |
| `CIGI_WX_SCOPE_SHIFT` | `0u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control packet layout | imported | Scope, 2 bits |
| `CIGI_WX_SEVERITY_SHIFT` | `2u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control packet layout | imported | Severity, 3 bits |
| `CIGI_VDEF_NEAR_SHIFT` | `0u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Definition packet layout | imported | View Definition byte 5 and byte 6 |
| `CIGI_VDEF_FAR_SHIFT` | `1u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Definition packet layout | imported | View Definition byte 5 and byte 6 |
| `CIGI_VDEF_LEFT_SHIFT` | `2u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Definition packet layout | imported | View Definition byte 5 and byte 6 |
| `CIGI_VDEF_RIGHT_SHIFT` | `3u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Definition packet layout | imported | View Definition byte 5 and byte 6 |
| `CIGI_VDEF_TOP_SHIFT` | `4u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Definition packet layout | imported | View Definition byte 5 and byte 6 |
| `CIGI_VDEF_BOTTOM_SHIFT` | `5u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Definition packet layout | imported | View Definition byte 5 and byte 6 |
| `CIGI_VDEF_MIRROR_SHIFT` | `6u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Definition packet layout | imported | Mirror Mode, 2 bits |
| `CIGI_VDEF_PIXREP_SHIFT` | `0u` |  | unsigned | bit | (type) | definition | imported | Pixel Replication Mode, 3 bits |
| `CIGI_VDEF_PROJ_SHIFT` | `3u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Definition packet layout | imported | Projection Type |
| `CIGI_VDEF_REORDER_SHIFT` | `4u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Definition packet layout | imported | Reorder |
| `CIGI_VDEF_TYPE_SHIFT` | `5u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Definition packet layout | imported | View Type, 3 bits |
| `CIGI_HOTQ_TYPE_SHIFT` | `0u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), HAT/HOT Request packet layout | imported | Request Type, 2 bits |
| `CIGI_HOTQ_COORD_SHIFT` | `2u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), HAT/HOT Request packet layout | imported | Coordinate System |
| `CIGI_HOTR_VALID_SHIFT` | `0u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), HAT/HOT Response packet layout | imported | HAT/HOT Response byte 4 and HAT/HOT Extended Response byte 4 |
| `CIGI_HOTR_TYPE_SHIFT` | `1u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), HAT/HOT Response packet layout | imported | Response Type |
| `CIGI_HOTR_LSN_SHIFT` | `4u` |  | unsigned | bit | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), HAT/HOT Response packet layout | imported | Host Frame Number LSN, 4 bits |
| `CIGI_IG_MODE_OPERATE` | `1u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), IG Control, IG Mode | imported | IG Mode value Operate |
| `CIGI_ENTITY_ACTIVE` | `1u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control, Entity State | imported | Entity State value Active |
| `CIGI_ENTITY_DESTROYED` | `2u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control, Entity State | imported | Entity State value Destroyed: the IG removes the entity |
| `CIGI_CLAMP_NON_CONFORMAL` | `1u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control, Ground/Ocean Clamp | imported | Ground/Ocean Clamp value Non-Conformal: the IG puts the entity on its terrain, attitude as sent |
| `CIGI_HOT_TYPE_HOT` | `1u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), HAT/HOT Request, Request Type | imported | HAT/HOT Request Type value HOT |
| `CIGI_HOT_TYPE_EXTENDED` | `2u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), HAT/HOT Request, Request Type | imported | HAT/HOT Request Type value Extended |
| `CIGI_HOT_COORD_GEODETIC` | `0u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), HAT/HOT Request, Coordinate System | imported | HAT/HOT Request Coordinate System value Geodetic |
| `CIGI_HOT_COORD_ENTITY` | `1u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), HAT/HOT Request, Coordinate System | imported | HAT/HOT Request Coordinate System value Entity |
| `CIGI_CLASS_ENTITY` | `0u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Component Control, Component Class | imported | Component Class value Entity |
| `CIGI_CLASS_VIEW` | `1u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Component Control, Component Class | imported | Component Class value View |
| `CIGI_CLASS_SYSTEM` | `13u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Component Control, Component Class | imported | Component Class value System |
| `CIGI_LAYER_CLOUD1` | `1u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control, Layer ID | imported | Weather layer identifier Cloud 1 |
| `CIGI_LAYER_RAIN` | `4u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control, Layer ID | imported | Weather layer identifier Rain |
| `CIGI_CLOUD_NONE` | `0u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control, Cloud Type | imported | Cloud Type value None |
| `CIGI_CLOUD_CUMULONIMBUS` | `6u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control, Cloud Type | imported | Cloud Type value Cumulonimbus |
| `CIGI_CLOUD_CUMULUS` | `7u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control, Cloud Type | imported | Cloud Type value Cumulus |
| `CIGI_CLOUD_NIMBOSTRATUS` | `8u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control, Cloud Type | imported | Cloud Type value Nimbostratus |
| `CIGI_CLOUD_STRATOCUMULUS` | `9u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control, Cloud Type | imported | Cloud Type value Stratocumulus |
| `CIGI_CLOUD_STRATUS` | `10u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control, Cloud Type | imported | Cloud Type value Stratus |
| `CIGI_SCOPE_GLOBAL` | `0u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control, Scope | imported | Weather Scope value Global |
| `CIGI_SEVERITY_MAX` | `5u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control, Severity (0 to 5) | imported | Largest weather Severity |
| `CIGI_DATE_MONTH_SCALE` | `1000000u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Celestial Sphere Control, Date (MMDDYYYY) | imported | Date = month x 1000000 + day x 10000 + year: weight of the month |
| `CIGI_DATE_DAY_SCALE` | `10000u` |  | unsigned | - | (type) | standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Celestial Sphere Control, Date (MMDDYYYY) | imported | Weight of the day in the Date |

### params/sim_commands.ini

Header `sim/commands_params.h`; domain simulator; 113 parameters. Parameters of the simulator's text commands (commands.c, and the commands the main loop and the bus models handle): word positions of the command syntax, limits and defaults of the arguments, and the weather presets. Test equipment, host only.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `CMD_LINE_MAX` | `512` |  | int | bytes | 64 .. 65536 | design | imported | Longest command line the interpreter takes, with its terminating NUL (longer text is cut) |
| `CMD_TOKENS_MAX` | `16` |  | int | count | 8 .. 256 | design | imported | Most words of a command (more are ignored) |
| `CMD_ARG1` | `2` |  | int | - | 2 .. 2 | definition: command syntax (sim/commands.h) | imported | Position of the first argument, after the verb and its object (`sel hdg &lt;deg>`, `env wind &lt;from> ...`) |
| `CMD_ARG2` | `(CMD_ARG1 + 1)` | 3 | int | - | 3 .. 3 | definition: command syntax (sim/commands.h) | imported | Position of the second argument |
| `CMD_ARG3` | `(CMD_ARG2 + 1)` | 4 | int | - | 4 .. 4 | definition: command syntax (sim/commands.h) | imported | Position of the third argument |
| `CMD_WORDS_NOARG` | `(CMD_ARG1)` | 2 | int | count | 2 .. 2 | definition: command syntax (sim/commands.h) | imported | Words of a command with a verb and an object only (`fault clear`, `sim pause`) |
| `CMD_WORDS_1ARG` | `(CMD_ARG2)` | 3 | int | count | 3 .. 3 | definition: command syntax (sim/commands.h) | imported | Words of a command with one argument after its object |
| `CMD_WORDS_2ARG` | `(CMD_ARG3)` | 4 | int | count | 4 .. 4 | definition: command syntax (sim/commands.h) | imported | Words of a command with two arguments after its object |
| `CMD_WORDS_3ARG` | `(CMD_ARG3 + 1)` | 5 | int | count | 5 .. 5 | definition: command syntax (sim/commands.h) | imported | Words of a command with three arguments after its object |
| `CMD_TIME_TEXT` | `32` |  | int | bytes | 8 .. 64 | design | imported | Longest first time of a time window (`at T1..T2`), with its terminating NUL |
| `CMD_AT_COMMAND` | `(CMD_ARG1)` | 2 | int | - | 2 .. 2 | definition: command syntax (sim/commands.h) | imported | Position of the first word of the timed command in `at &lt;s> &lt;command>` |
| `CMD_AT_WORDS_MIN` | `(CMD_AT_COMMAND + 1)` | 3 | int | count | 3 .. 3 | definition: command syntax (sim/commands.h) | imported | Fewest words of an at command: at, the time and a one-word command |
| `CMD_ENG_NAME_DIGIT` | `3` |  | int | - | 3 .. 3 | definition: command syntax (sim/commands.h) | imported | Position of the engine number in the words eng1 and eng2 (`sw eng1 FLY`, `fault chip eng2 on`) |
| `CMD_IN_LON` | `1` |  | int | - | 1 .. 1 | definition: command syntax (sim/commands.h) | imported | Position of the longitudinal stick in `in &lt;lon> &lt;lat> &lt;coll> &lt;ped>` |
| `CMD_IN_LAT` | `(CMD_IN_LON + 1)` | 2 | int | - | 2 .. 2 | definition: command syntax (sim/commands.h) | imported | Position of the lateral stick in `in` |
| `CMD_IN_COLL` | `(CMD_IN_LAT + 1)` | 3 | int | - | 3 .. 3 | definition: command syntax (sim/commands.h) | imported | Position of the collective in `in` |
| `CMD_IN_PED` | `(CMD_IN_COLL + 1)` | 4 | int | - | 4 .. 4 | definition: command syntax (sim/commands.h) | imported | Position of the pedals in `in` |
| `CMD_IN_WORDS` | `(CMD_IN_PED + 1)` | 5 | int | count | 5 .. 5 | definition: command syntax (sim/commands.h) | imported | Words of an `in` command |
| `CMD_SEL_ALT_MIN_M` | `(-400.0)` |  | double | m | -inf .. 0 | design | imported | Lowest selected altitude (`sel alt`) |
| `CMD_SEL_ALT_MAX_M` | `6000.0` |  | double | m | 0 .. inf | design | imported | Highest selected altitude (`sel alt`) |
| `CMD_SEL_SPD_MAX_MPS` | `75.0` |  | double | m/s | 0 .. inf | design | imported | Highest selected speed (`sel spd`) |
| `CMD_SIM_SPEED_MIN` | `0.25` |  | double | - | 0.01 .. 1 | design | imported | Slowest simulation speed of `sim speed` (times real time) |
| `CMD_SIM_SPEED_MAX` | `4.0` |  | double | - | 1 .. 16 | design | imported | Fastest simulation speed of `sim speed` (times real time) |
| `CMD_FAULT_UNIT` | `(CMD_ARG1)` | 2 | int | - | 2 .. 2 | definition: command syntax (sim/commands.h) | imported | Position of the unit, lane or engine number in `fault &lt;system> &lt;unit> &lt;mode> [value]` |
| `CMD_FAULT_MODE` | `(CMD_FAULT_UNIT + 1)` | 3 | int | - | 3 .. 3 | definition: command syntax (sim/commands.h) | imported | Position of the failure mode in `fault &lt;system> &lt;unit> &lt;mode> [value]` |
| `CMD_FAULT_VALUE` | `(CMD_FAULT_MODE + 1)` | 4 | int | - | 4 .. 4 | definition: command syntax (sim/commands.h) | imported | Position of the optional value in `fault &lt;system> &lt;unit> &lt;mode> [value]` |
| `CMD_FAULT_WORDS` | `(CMD_FAULT_VALUE)` | 4 | int | count | 4 .. 4 | definition: command syntax (sim/commands.h) | imported | Words of a failure command without its value |
| `CMD_FAULT_WORDS_VALUE` | `(CMD_FAULT_VALUE + 1)` | 5 | int | count | 5 .. 5 | definition: command syntax (sim/commands.h) | imported | Words of a failure command with its value |
| `CMD_MCE_LANE` | `(CMD_FAULT_UNIT + 1)` | 3 | int | - | 3 .. 3 | definition: command syntax (sim/commands.h) | imported | Position of the lane in `fault mce &lt;act> &lt;lane> &lt;failure> [value]` |
| `CMD_MCE_FAILURE` | `(CMD_MCE_LANE + 1)` | 4 | int | - | 4 .. 4 | definition: command syntax (sim/commands.h) | imported | Position of the failure in `fault mce &lt;act> &lt;lane> &lt;failure> [value]` |
| `CMD_MCE_VALUE` | `(CMD_MCE_FAILURE + 1)` | 5 | int | - | 5 .. 5 | definition: command syntax (sim/commands.h) | imported | Position of the optional value in `fault mce &lt;act> &lt;lane> &lt;failure> [value]` |
| `CMD_MCE_WORDS` | `(CMD_MCE_VALUE)` | 5 | int | count | 5 .. 5 | definition: command syntax (sim/commands.h) | imported | Words of an MCE failure command without its value |
| `CMD_MCE_WORDS_VALUE` | `(CMD_MCE_VALUE + 1)` | 6 | int | count | 6 .. 6 | definition: command syntax (sim/commands.h) | imported | Words of an MCE failure command with its value |
| `CMD_FAULT_OS_TOKENS` | `(CMD_FAULT_WORDS_VALUE)` | 5 | int | count | 5 .. 5 | definition: command syntax (sim/commands.h) | imported | Words of "fault os &lt;lane> overrun &lt;us>" and "fault os &lt;lane> stall &lt;us>" |
| `CMD_FAULT_OS_WHAT` | `(CMD_FAULT_MODE)` | 3 | int | - | 3 .. 3 | definition: command syntax (sim/commands.h) | imported | Position of the injection's name (trap, cpu, overrun, stall) in "fault os &lt;lane> ..." |
| `CMD_FAULT_OS_VALUE` | `(CMD_FAULT_VALUE)` | 4 | int | - | 4 .. 4 | definition: command syntax (sim/commands.h) | imported | Position of the value in "fault os &lt;lane> &lt;what> &lt;value>" |
| `CMD_COMMON_RAMP_DEF` | `0.05` |  | double | 1/s | -1.0 .. 1.0 | design: docs/design/backup-fcs.md section 7 | reviewed | Runaway of the forward servo command of "fault common ramp" when no rate is given, half strokes per second |
| `CMD_COMMON_RAMP_MAX` | `2.0` |  | double | 1/s | 0.0 .. 10.0 | design: docs/design/backup-fcs.md section 7 | reviewed | Largest runaway rate "fault common ramp" takes |
| `CMD_FAULT_OS_MAX_US` | `1000000` |  | int | us | 1 .. 10000000 | analysis: 20 x AZOS_PORT_HOST_DEADLINE_US (50 ms); budgets of fcs_lane.c | imported | Largest processor time (overrun) or real time (stall) injected |
| `CMD_ENG_BLOWOUT_DIV` | `5u` |  | unsigned | 1/s | 1 .. 1000 | assumed | assumed | Divisor of one second giving the length of an injected engine blow-out (1/5 s = 0.2 s of simulation steps) |
| `CMD_WIND_MAX_MPS` | `40.0` |  | double | m/s | 0 .. inf | design | imported | Strongest mean wind (`env wind`) |
| `CMD_SHEAR_MAX` | `0.5` |  | double | - | 0 .. 1 | design | imported | Largest wind shear exponent (`env shear`, power law from 10 m) |
| `CMD_SHEAR_RATIO` | `10.0` |  | double | - | 10 .. 10 | definition | imported | Ratio of the heights compared in the shear message: wind at 100 m over the wind at the 10 m reference height |
| `CMD_GUST_MAX_MPS` | `25.0` |  | double | m/s | 0 .. inf | design | imported | Strongest gust peak (`env gust`) |
| `CMD_GUST_PERIOD_MAX_S` | `120.0` |  | double | s | 1 .. inf | design | imported | Longest mean interval between gusts (`env gust`) |
| `CMD_VIS_MIN_M` | `50.0` |  | double | m | 1 .. inf | design | imported | Lowest visibility (`env vis`) |
| `CMD_VIS_MAX_M` | `50000.0` |  | double | m | 1000 .. inf | design | imported | Highest visibility (`env vis`) |
| `CMD_CLOUD_BASE_MIN_M` | `30.0` |  | double | m | 0 .. inf | design | imported | Lowest cloud base above the field (`env cloud`) |
| `CMD_CLOUD_BASE_MAX_M` | `6000.0` |  | double | m | 0 .. inf | design | imported | Highest cloud base above the field (`env cloud`) |
| `CMD_OAT_MIN_C` | `(-50.0)` |  | double | degC | -inf .. 0 | design | imported | Lowest outside air temperature at the field (`env temp`) |
| `CMD_OAT_MAX_C` | `55.0` |  | double | degC | 0 .. inf | design | imported | Highest outside air temperature at the field (`env temp`) |
| `CMD_MB_ARG_DIST` | `(CMD_ARG2)` | 3 | int | - | 3 .. 3 | definition: command syntax (sim/commands.h) | imported | Position of the distance in `env microburst ahead &lt;distance m> [radius] [downdraft]` |
| `CMD_MB_OPTIONS` | `(CMD_ARG3)` | 4 | int | - | 4 .. 4 | definition: command syntax (sim/commands.h) | imported | Position of the first optional argument (the core radius) of `env microburst` |
| `CMD_MB_OPTIONS_MAX` | `2` |  | int | count | 2 .. 2 | definition: command syntax (sim/commands.h) | imported | Optional arguments of `env microburst`: core radius and peak downdraft |
| `CMD_MB_DIST_MAX_M` | `20000.0` |  | double | m | 0 .. inf | design | imported | Farthest microburst placed ahead (`env microburst ahead`) |
| `CMD_MB_RADIUS_M` | `400.0` |  | double | m | 100 .. 2000 | design | imported | Core radius of a microburst when none is given |
| `CMD_MB_RADIUS_MIN_M` | `100.0` |  | double | m | 1 .. inf | design | imported | Smallest microburst core radius |
| `CMD_MB_RADIUS_MAX_M` | `2000.0` |  | double | m | 1 .. inf | analysis: Fujita (1985), a microburst is an outflow under 4 km across | imported | Largest microburst core radius |
| `CMD_MB_SPEED_MPS` | `6.0` |  | double | m/s | 1 .. 25 | design | imported | Peak downdraft of a microburst when none is given |
| `CMD_MB_SPEED_MAX_MPS` | `25.0` |  | double | m/s | 1 .. inf | design | imported | Strongest microburst downdraft |
| `CMD_TURN_DEG` | `360.0` |  | double | deg | 360 .. 360 | definition | imported | Degrees in a full turn |
| `CMD_H_PER_DAY` | `24.0` |  | double | h | 24 .. 24 | definition | imported | Hours in a day |
| `CMD_MIN_PER_H` | `60.0` |  | double | min/h | 60 .. 60 | definition | imported | Minutes per hour |
| `CMD_PCT` | `100.0` |  | double | % | 100 .. 100 | definition | imported | Percent in one |
| `CMD_MS_PER_S` | `1000.0` |  | double | ms/s | 1000 .. 1000 | definition | imported | Milliseconds per second |
| `CMD_M_PER_KM` | `1000.0` |  | double | m/km | 1000 .. 1000 | definition | imported | Metres per kilometre |
| `CMD_POINTS_PER_M` | `1000000.0` |  | double | points/M | 1000000 .. 1000000 | definition | assumed | Heights per million, for the terrain event |
| `CMD_DA_SCALE_M` | `44330.8` |  | double | m | 44330 .. 44331 | standard: ICAO Doc 7488/3, Manual of the ICAO Standard Atmosphere (troposphere) | imported | Height scale of the density altitude: sea-level temperature over the lapse rate, T0 / L = 288.15 K / 0.0065 K/m |
| `CMD_DA_EXPONENT` | `0.234969` |  | double | - | 0.2349 .. 0.235 | standard: ICAO Doc 7488/3, Manual of the ICAO Standard Atmosphere (troposphere) | imported | Exponent of the density ratio in the density altitude: 1 / (g / (R L) - 1) = 1 / 4.25588 |
| `CMD_DA_SIGMA_MIN` | `0.05` |  | double | - | 0.001 .. 1 | design | imported | Smallest density ratio used for the density altitude |
| `CMD_TERRAIN_ERR_TEXT` | `256` |  | int | bytes | 64 .. 4096 | design | imported | Size of the error text of a terrain grid that does not load |
| `CMD_GEO_NAME` | `(CMD_ARG3 + 1)` | 5 | int | - | 5 .. 5 | definition: command syntax (sim/commands.h) | imported | Position of the first word of the name in `geo origin &lt;lat> &lt;lon> &lt;elev m> [name]` |
| `CMD_BREEZY_WIND_FROM_DEG` | `270.0` |  | double | deg | 0 .. 360 | design: a recognisable training condition | imported | Preset breezy: wind direction (from) |
| `CMD_BREEZY_WIND_MPS` | `8.0` |  | double | m/s | any | design: a recognisable training condition | imported | Preset breezy: mean wind speed |
| `CMD_BREEZY_TURB` | `0.15` |  | double | - | 0 .. 1 | design: a recognisable training condition | imported | Preset breezy: turbulence |
| `CMD_BREEZY_SHEAR` | `0.14` |  | double | - | 0 .. 1 | design: a recognisable training condition | imported | Preset breezy: shear exponent |
| `CMD_GUSTY_WIND_FROM_DEG` | `250.0` |  | double | deg | 0 .. 360 | design: a recognisable training condition | imported | Preset gusty: wind direction (from) |
| `CMD_GUSTY_WIND_MPS` | `12.0` |  | double | m/s | any | design: a recognisable training condition | imported | Preset gusty: mean wind speed |
| `CMD_GUSTY_TURB` | `0.35` |  | double | - | 0 .. 1 | design: a recognisable training condition | imported | Preset gusty: turbulence |
| `CMD_GUSTY_SHEAR` | `0.14` |  | double | - | 0 .. 1 | design: a recognisable training condition | imported | Preset gusty: shear exponent |
| `CMD_GUSTY_GUST_MPS` | `8.0` |  | double | m/s | any | design: a recognisable training condition | imported | Preset gusty: gust peak |
| `CMD_GUSTY_GUST_PERIOD_S` | `6.0` |  | double | s | any | design: a recognisable training condition | imported | Preset gusty: mean interval between gusts |
| `CMD_GUSTY_CLOUD_COVER` | `0.6` |  | double | - | 0 .. 1 | design: a recognisable training condition | imported | Preset gusty: cloud cover |
| `CMD_GUSTY_CLOUD_BASE_M` | `900.0` |  | double | m | any | design: a recognisable training condition | imported | Preset gusty: cloud base above the field |
| `CMD_STORM_WIND_FROM_DEG` | `230.0` |  | double | deg | 0 .. 360 | design: a recognisable training condition | imported | Preset storm: wind direction (from) |
| `CMD_STORM_WIND_MPS` | `16.0` |  | double | m/s | any | design: a recognisable training condition | imported | Preset storm: mean wind speed |
| `CMD_STORM_TURB` | `0.6` |  | double | - | 0 .. 1 | design: a recognisable training condition | imported | Preset storm: turbulence |
| `CMD_STORM_SHEAR` | `0.16` |  | double | - | 0 .. 1 | design: a recognisable training condition | imported | Preset storm: shear exponent |
| `CMD_STORM_GUST_MPS` | `10.0` |  | double | m/s | any | design: a recognisable training condition | imported | Preset storm: gust peak |
| `CMD_STORM_GUST_PERIOD_S` | `5.0` |  | double | s | any | design: a recognisable training condition | imported | Preset storm: mean interval between gusts |
| `CMD_STORM_VIS_M` | `3000.0` |  | double | m | any | design: a recognisable training condition | imported | Preset storm: visibility |
| `CMD_STORM_CLOUD_BASE_M` | `400.0` |  | double | m | any | design: a recognisable training condition | imported | Preset storm: cloud base above the field |
| `CMD_STORM_CLOUD_COVER` | `0.95` |  | double | - | 0 .. 1 | design: a recognisable training condition | imported | Preset storm: cloud cover |
| `CMD_STORM_RAIN` | `0.8` |  | double | - | 0 .. 1 | design: a recognisable training condition | imported | Preset storm: rain (0 .. 1) |
| `CMD_STORM_HOUR` | `17.0` |  | double | h | 0 .. 24 | design: a recognisable training condition | imported | Preset storm: local time |
| `CMD_HOT_HIGH_OAT_C` | `30.0` |  | double | degC | any | design: a recognisable training condition | imported | Preset hot_high: outside air temperature at the field |
| `CMD_HOT_HIGH_ELEV_M` | `2000.0` |  | double | m | any | design: a recognisable training condition | imported | Preset hot_high: field elevation |
| `CMD_HOT_HIGH_WIND_FROM_DEG` | `200.0` |  | double | deg | 0 .. 360 | design: a recognisable training condition | imported | Preset hot_high: wind direction (from) |
| `CMD_HOT_HIGH_WIND_MPS` | `3.0` |  | double | m/s | any | design: a recognisable training condition | imported | Preset hot_high: mean wind speed |
| `CMD_FOG_VIS_M` | `400.0` |  | double | m | any | design: a recognisable training condition | imported | Preset fog: visibility |
| `CMD_FOG_CLOUD_BASE_M` | `120.0` |  | double | m | any | design: a recognisable training condition | imported | Preset fog: cloud base above the field |
| `CMD_FOG_OAT_C` | `8.0` |  | double | degC | any | design: a recognisable training condition | imported | Preset fog: outside air temperature at the field |
| `CMD_FOG_WIND_FROM_DEG` | `90.0` |  | double | deg | 0 .. 360 | design: a recognisable training condition | imported | Preset fog: wind direction (from) |
| `CMD_FOG_WIND_MPS` | `2.0` |  | double | m/s | any | design: a recognisable training condition | imported | Preset fog: mean wind speed |
| `CMD_FOG_HOUR` | `8.0` |  | double | h | 0 .. 24 | design: a recognisable training condition | imported | Preset fog: local time |
| `CMD_NIGHT_HOUR` | `22.5` |  | double | h | 0 .. 24 | design: a recognisable training condition | imported | Preset night: local time |
| `CMD_NIGHT_OAT_C` | `10.0` |  | double | degC | any | design: a recognisable training condition | imported | Preset night: outside air temperature at the field |
| `CMD_NIGHT_CLOUD_COVER` | `0.1` |  | double | - | 0 .. 1 | design: a recognisable training condition | imported | Preset night: cloud cover |
| `CMD_COLD_OAT_C` | `(-25.0)` |  | double | degC | any | design: a recognisable training condition | imported | Preset cold: outside air temperature at the field |
| `CMD_COLD_WIND_FROM_DEG` | `340.0` |  | double | deg | 0 .. 360 | design: a recognisable training condition | imported | Preset cold: wind direction (from) |
| `CMD_COLD_WIND_MPS` | `6.0` |  | double | m/s | any | design: a recognisable training condition | imported | Preset cold: mean wind speed |
| `CMD_COLD_CLOUD_COVER` | `0.3` |  | double | - | 0 .. 1 | design: a recognisable training condition | imported | Preset cold: cloud cover |
| `CMD_ROTOR_RUN_NR` | `50.0` |  | double | % | 1.0 .. 99.0 | design: mission-planning.md section 5 | reviewed | Rotor speed above which the aircraft on the ground is put back with its rotor turning after new terrain is loaded |

### params/sim_dev.ini

Header `sim/devices/dev_params.h`; domain simulator; 85 parameters. Simulator-only parameters of the avionics bus device models (sim/devices): timing of the transmitters, behaviour of the remote nodes, placeholder values of signals the aircraft model does not compute yet, fault-injection defaults and bus monitor sizes. The protocol, catalogue and limits shared with the flight software are in hal/drivers/bus_params.h. Each value has its unit and meaning.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `DP_US_PER_S` | `1.0e6` | 1000000.0 | double | us/s | any | definition: 1 s = 10^6 us | reviewed | Microseconds per second |
| `DP_US_PER_S_U` | `1000000u` |  | unsigned | us/s | (type) | definition: 1 s = 10^6 us | reviewed | Microseconds per second |
| `DP_US_PER_MS` | `1000u` |  | unsigned | us/ms | (type) | definition: 1 ms = 1000 us | reviewed | Microseconds per millisecond |
| `DP_PI` | `3.14159265358979323846` | 3.141593 | double | - | any | definition: pi | reviewed | Pi |
| `DP_R2D` | `(180.0 / DP_PI)` | 57.29578 | double | deg/rad | any | definition: 180 / pi degrees per radian | reviewed | Degrees per radian |
| `DP_M_TO_FT` | `3.28083989501` | 3.28084 | double | ft/m | any | definition: international foot, 0.3048 m (1959 agreement) | reviewed | Feet per metre |
| `DP_MPS_TO_KT` | `1.94384449244` | 1.943844 | double | kt/(m/s) | any | definition: international nautical mile, 1852 m: 3600 / 1852 kt per m/s | reviewed | Knots per metre per second |
| `DP_MPS_TO_FPM` | `196.850393701` | 196.8504 | double | (ft/min)/(m/s) | any | definition: 60 / 0.3048 ft/min per m/s | reviewed | Feet per minute per metre per second |
| `DP_PA_TO_HPA` | `0.01` |  | double | hPa/Pa | any | definition: 1 hPa = 100 Pa | reviewed | Hectopascal per pascal |
| `DP_G` | `9.80665` |  | double | m/s^2 | any | standard: 3rd CGPM (1901), standard acceleration of gravity gn | imported | Standard gravity |
| `DP_PCT` | `100.0` |  | double | % | any | definition | imported | Percent per unit |
| `DP_S_PER_H` | `3600.0` |  | double | s/h | any | definition: 3600 s per hour | reviewed | Seconds per hour |
| `DP_BPS_PER_KBPS` | `1000u` |  | unsigned | - | (type) | definition | imported | Bit/s per kbit/s |
| `DP_MIN_PER_H` | `60.0` |  | double | min/h | any | definition: 60 min per hour | reviewed | Minutes per hour |
| `DP_TENTHS` | `10.0` |  | double | - | any | definition: 10 tenths per unit | reviewed | Tenths per unit |
| `DP_DEC` | `10u` |  | unsigned | - | (type) | definition | imported | Decimal base |
| `DP_HOURS_PER_DAY` | `24.0` |  | double | h/day | any | definition: 24 h per day | reviewed | Hours per day |
| `DP_HALF` | `0.5` |  | double | - | any | definition: one half | reviewed | One half |
| `DP_BYTE_RANGE` | `256.0` |  | double | - | any | definition: 2^8 | imported | Values of a byte |
| `DP_WORD_RANGE` | `4294967296.0` |  | double | - | any | definition: 2^32 | imported | Values of a 32-bit word |
| `DP_HALF_TURN_DEG` | `180.0` |  | double | deg | any | definition | imported | Half a turn |
| `DP_FULL_TURN_DEG` | `360.0` |  | double | deg | any | definition | imported | A full turn |
| `DP_LCG_MUL` | `1664525u` |  | unsigned | - | (type) | analysis: Press et al., Numerical Recipes in C, 2nd ed. (1992), section 7.1, quick and dirty generator | imported | Random generator: linear congruential multiplier |
| `DP_LCG_ADD` | `1013904223u` |  | unsigned | - | (type) | analysis: Press et al., Numerical Recipes in C, 2nd ed. (1992), section 7.1, quick and dirty generator | imported | Random generator: increment |
| `DP_RAND_SHIFT` | `8u` |  | unsigned | bit | (type) | assumed | assumed | Random generator: low bits discarded |
| `DP_RAND_SCALE` | `16777216.0` |  | double | - | any | definition: 2^24, the bits left after DP_RAND_SHIFT | imported | Random generator: 2^24, maps the kept bits to [0, 1) |
| `DP_RNG_SEED` | `0x2468ACEu` | 38177486 | unsigned | - | (type) | assumed | assumed | Random generator seed of the fault models |
| `DP_A429_QUEUE` | `32u` |  | unsigned | ? | (type) | assumed | assumed | Words in flight per transmitter |
| `DP_GNSS_MIN_US` | `90000u` |  | unsigned | us | (type) | standard: ARINC 429 transmitters | imported | GNSS: a new fix is sent at most this often |
| `DP_A429_BABBLE_LABEL` | `0377u` | 255 | unsigned | - | (type) | standard: ARINC 429 transmitters | imported | Babbling transmitter: label of the garbage words |
| `DP_UTC_H10` | `0u` |  | unsigned | - | 0 .. 0 | icd: docs/icd/avionics-buses.md label 125 (UTC hh mm.m, BCD, 5 digits) | imported | Digit of the tens of hours in the UTC word |
| `DP_UTC_H1` | `1u` |  | unsigned | - | 1 .. 1 | icd: docs/icd/avionics-buses.md label 125 (UTC hh mm.m, BCD, 5 digits) | imported | Digit of the hours in the UTC word |
| `DP_UTC_M10` | `2u` |  | unsigned | - | 2 .. 2 | icd: docs/icd/avionics-buses.md label 125 (UTC hh mm.m, BCD, 5 digits) | imported | Digit of the tens of minutes in the UTC word |
| `DP_UTC_M1` | `3u` |  | unsigned | - | 3 .. 3 | icd: docs/icd/avionics-buses.md label 125 (UTC hh mm.m, BCD, 5 digits) | imported | Digit of the minutes in the UTC word |
| `DP_UTC_TENTHS` | `4u` |  | unsigned | - | 4 .. 4 | icd: docs/icd/avionics-buses.md label 125 (UTC hh mm.m, BCD, 5 digits) | imported | Digit of the tenths of a minute in the UTC word |
| `DP_CAN_PENDING` | `48u` |  | unsigned | count | (type) | assumed | assumed | Frames waiting for the bus per lane |
| `DP_CAN_DELIVER` | `64u` |  | unsigned | count | (type) | assumed | assumed | Frames completed and waiting for the lane's next tick |
| `DP_CAN_ERRFRAME_BITS` | `23u` |  | unsigned | bits | (type) | standard: ISO 11898-1 (CAN data link layer): error flag, echoed error flags, error delimiter and intermission | imported | Error frame: 6 flag, up to 6 echo, 8 delimiter, 3 intermission |
| `DP_CAN_TEC_ERR` | `8u` |  | unsigned | - | (type) | standard: ISO 11898-1 (CAN data link layer), fault confinement: transmit error counter + 8 per error | imported | Transmit error counter increment per error |
| `DP_CAN_REC_ERR` | `1u` |  | unsigned | - | (type) | standard: ISO 11898-1 (CAN data link layer), fault confinement: receive error counter + 1 per error | imported | Receive error counter increment per error |
| `DP_CAN_CNT_MAX` | `255u` |  | unsigned | count | (type) | assumed | assumed | Largest receive error count kept |
| `DP_CAN_RECOVER_BITS` | `1408u` |  | unsigned | bits | (type) | standard: ISO 11898-1 (CAN data link layer), bus-off recovery: 128 occurrences of 11 recessive bits | imported | Bus-off recovery: 128 x 11 recessive bit times |
| `DP_CAN_BABBLE_DOC` | `0x3FFFu` | 16383 | unsigned | - | (type) | assumed | assumed | Babbling node: data object code of its frames |
| `DP_CAN_BABBLE_P` | `0.5` |  | double | - | any | assumed | assumed | Babbling node: default chance to start a frame at each arbitration |
| `DP_NODE_PHASE_US` | `125u` |  | unsigned | us | (type) | assumed | assumed | Remote nodes: transmit phase step between instances |
| `DP_BOARD_TEMP_C` | `45.0` |  | double | deg C | any | assumed | assumed | Lane board temperature |
| `DP_LANE_CURRENT_A` | `1.2` |  | double | A | any | assumed | assumed | Lane supply current |
| `DP_EXC_V` | `0.9` |  | double | V | any | assumed | assumed | RVDT excitation monitor, nominal |
| `DP_MAG_TEMP_C` | `30.0` |  | double | deg C | any | assumed | assumed | Magnetometer temperature |
| `DP_INA226_DIE_ID` | `0x2260u` | 8800 | unsigned | - | (type) | datasheet: TI INA226 (SBOS547), Die ID register reset value 2260h | imported | INA226 die ID register value |
| `DP_INA226_DIE` | `0xFFu` | 255 | unsigned | - | (type) | datasheet: TI INA226 (SBOS547), Die ID register address FFh | imported | INA226 die ID register address |
| `DP_FRAM_PAGE_DEFAULT` | `7u` |  | unsigned | - | (type) | assumed | assumed | Page corrupted by "bus board &lt;lane> fram" without a page |
| `DP_FRAM_FLIP` | `0x5Au` | 90 | unsigned | - | (type) | assumed | assumed | XOR applied to the corrupted FRAM byte |
| `DP_FRAM_FLIP_AT` | `(BP_FRAM_PAGE / 2u)` | 512 | unsigned | bytes | 0 .. 65535 | design | imported | Offset in its page of the byte the FRAM fault corrupts: the middle of the page |
| `DP_ADIS_X` | `0u` |  | unsigned | - | 0 .. 0 | datasheet: Analog Devices ADIS16470, burst read (gyroscope then accelerometer, X, Y, Z) | imported | Position of the x axis in the gyroscope and accelerometer triples of the IMU burst (also the burst word after BP_ADIS_W_GYRO) |
| `DP_ADIS_Y` | `1u` |  | unsigned | - | 1 .. 1 | datasheet: Analog Devices ADIS16470, burst read (gyroscope then accelerometer, X, Y, Z) | imported | Position of the y axis in the IMU burst triples |
| `DP_ADIS_Z` | `2u` |  | unsigned | - | 2 .. 2 | datasheet: Analog Devices ADIS16470, burst read (gyroscope then accelerometer, X, Y, Z) | imported | Position of the z axis in the IMU burst triples |
| `DP_CCDL_BYTES_STEP` | `625u` |  | unsigned | bytes | (type) | analysis: 10 Mbit/s / 10 bits per character x 625 us | imported | Bytes a 10 Mbit/s 8N1 link carries in one 625 us tick |
| `DP_CCDL_BYTE_NS` | `1000u` |  | unsigned | ns | (type) | analysis: 10 bits per character at 10 Mbit/s | imported | Time of one byte on the link (10 bits at 10 Mbit/s), ns |
| `DP_NS_PER_US` | `1000u` |  | unsigned | ns/us | (type) | definition: 1 us = 1000 ns | reviewed | Nanoseconds per microsecond |
| `DP_CCDL_BABBLE_P` | `0.05` |  | double | - | any | assumed | assumed | Babbling lane: chance that each byte of its frames is garbled |
| `DP_BER_DEFAULT` | `1.0e-3` | 0.001 | double | - | any | assumed | assumed | Bit error rate when none is given |
| `DP_DROP_DEFAULT` | `0.5` |  | double | - | any | assumed | assumed | Fraction of frames lost when none is given |
| `DP_NACK_DEFAULT` | `1.0` |  | double | - | any | assumed | assumed | Fraction of I2C transactions not acknowledged when none is given |
| `DP_TEMP_FAULT_C` | `110.0` |  | double | deg C | any | assumed | assumed | Board temperature when none is given |
| `DP_VOLT_FAULT_V` | `20.0` |  | double | V | any | assumed | assumed | Rail voltage when none is given |
| `DP_CURRENT_FAULT_A` | `3.5` |  | double | A | any | assumed | assumed | Lane current when none is given |
| `DP_BYTE_BITS` | `8u` |  | unsigned | bits | (type) | definition | imported | Bits per byte |
| `DP_A429_BITS` | `32u` |  | unsigned | bits | (type) | standard: Bits per ARINC 429 word | imported | Bits per ARINC 429 word |
| `DP_UART_BITS` | `10u` |  | unsigned | bits | (type) | definition: start bit, 8 data bits, stop bit (8N1) | imported | Bits per UART character (8N1) |
| `DP_MON_LOG` | `4096u` |  | unsigned | count | (type) | assumed | assumed | Frames kept in the monitor log |
| `DP_MON_IDS` | `512u` |  | unsigned | - | (type) | assumed | assumed | Distinct (lane, bus, identifier) entries of the latest-frame table |
| `DP_MON_SEND` | `250u` |  | unsigned | count | (type) | assumed | assumed | Most log frames sent per monitor message |
| `DP_MON_DATA` | `8u` |  | unsigned | bytes | (type) | assumed | assumed | Bytes of a frame kept by the monitor |
| `DP_LEN_MAX` | `255u` |  | unsigned | bytes | (type) | assumed | assumed | Largest frame length the monitor records |
| `DP_MON_WINDOW_US` | `1000000u` |  | unsigned | us | (type) | assumed | assumed | Bus load and rate window |
| `DP_MON_FAULTS` | `24u` |  | unsigned | count | (type) | assumed | assumed | HAL fault records sent per monitor message |
| `DP_MON_TEXT` | `48u` |  | unsigned | chars | (type) | assumed | assumed | Characters of a name or information text of the message table |
| `DP_MON_ID_TEXT` | `24u` |  | unsigned | bytes | 12 .. 256 | design | imported | Size of the identifier column text of a monitored frame (octal label, CAN identifier, CCDL channel, I2C address and register) |
| `DP_MON_HEX_CHARS` | `3u` |  | unsigned | chars | 3 .. 3 | definition | imported | Characters of one byte in the data column: a space and two hex digits |
| `DP_MON_HEX_TEXT` | `40u` |  | unsigned | bytes | 25 .. 256 | design | imported | Size of the data column text of a monitored frame |
| `DP_MON_DEC_TEXT` | `200u` |  | unsigned | bytes | 64 .. 1024 | design | imported | Size of the decoded column text of a monitored frame |
| `DP_MON_FAULT_TEXT` | `48u` |  | unsigned | bytes | 16 .. 256 | design | imported | Size of the injected fault text of a bus in the monitor message (fault name and value) |
| `DP_JSON_CAP` | `262144u` |  | unsigned | bytes | (type) | assumed | assumed | Monitor message buffer |
| `DP_HASH_MUL` | `2654435761u` |  | unsigned | - | (type) | analysis: Knuth, The Art of Computer Programming, vol. 3, section 6.4 (multiplicative hashing, about 2^32 / golden ratio) | imported | Multiplicative hash of the latest-frame table |

### params/sim_drivetrain.ini

Header `sim/drivetrain_params.h`; domain simulator; 110 parameters. Constants of the simulator's drive-train, engine-oil and fuel-system model (sim/drivetrain.c). Not airborne software.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `DT_ISA_T0_K` | `PHYS_T0_K` | 288.15 | double | K | PHYS_T0_K .. PHYS_T0_K | standard: ICAO standard atmosphere | imported | ISA sea-level temperature (PHYS_T0_K) |
| `DT_C_TO_K` | `PHYS_C_TO_K` | 273.15 | double | K | PHYS_C_TO_K .. PHYS_C_TO_K | definition | imported | Celsius to kelvin offset (PHYS_C_TO_K) |
| `DT_MASS_REF_KG` | `HELI_MASS` | 2700.0 | double | kg | HELI_MASS .. HELI_MASS | analysis: equal to HELI_MASS by construction | imported | Mass with the default fuel load |
| `DT_FUEL_DEFAULT_KG` | `(DT_MAIN_CAP_KG + 2.0 * DT_SUPPLY_CAP_KG)` | 560.0 | double | kg | any | definition: sum of the tank capacities | reviewed | Default fuel load (full tanks) |
| `DT_ZFM_KG` | `(DT_MASS_REF_KG - DT_FUEL_DEFAULT_KG)` | 2140.0 | double | kg | any | analysis: DT_MASS_REF_KG less DT_FUEL_DEFAULT_KG, by construction | reviewed | Zero-fuel mass (crew, payload and empty aircraft) |
| `DT_MAIN_CAP_KG` | `500.0` |  | double | kg | any | analysis: 700.5 l usable fuel (UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009), section 15 EC135 T2+, III.7.1, tank from s/n 0250) at 0.80 kg/l (Jet A-1, ASTM D1655: 0.775 to 0.840 kg/l at 15 deg C) is 560 kg | reviewed | Main tank capacity |
| `DT_SUPPLY_CAP_KG` | `30.0` |  | double | kg | any | design | imported | Capacity of each supply tank (one per engine) |
| `DT_LOW_LEVEL_KG` | `20.0` |  | double | kg | any | design: Model choice: with the main tank empty, both switches close with... | imported | Fuel in a supply tank below which its low-level switch closes |
| `DT_MAIN_UNUSABLE_KG` | `1.0` |  | double | kg | any | design | imported | Fuel in the main tank below which the transfer pumps are uncovered (no delivery) |
| `DT_XFER_CAP_KGH` | `300.0` |  | double | kg/h | any | design: Class figure: well above the largest engine demand, so that the... | imported | Delivery of one transfer pump (main tank to its supply tank) |
| `DT_LEAK_DEFAULT_KGH` | `150.0` |  | double | kg/h | any | design | imported | Default leak rate of the main tank for "fault fuel main leak" |
| `DT_LEAK_MAX_KGH` | `2000.0` |  | double | kg/h | any | design | imported | Largest leak rate accepted by the command |
| `DT_FF_MAX_KGH` | `200.0` |  | double | kg/h | any | design: Model choice: wf is the metering-valve flow as a fraction of maximum | imported | Fuel mass flow at full fuel demand (wf = 1) |
| `DT_BOOST_PRESS_BAR` | `1.2` |  | double | bar gauge | any | design | imported | Engine-inlet fuel pressure with the boost pump running and a clean filter |
| `DT_SUCTION_PRESS_BAR` | `0.25` |  | double | bar gauge | any | design | imported | Engine-inlet fuel pressure with the boost pump failed (engine-driven pump suction feed) |
| `DT_SUCTION_DELTA_MIN` | `0.692` |  | double | - | any | standard: Source: ISA pressure ratio at 3000 m | imported | Static pressure ratio below which suction feed cannot keep the engine fed (vapour) |
| `DT_FILTER_DP_CLEAN` | `0.05` |  | double | bar | any | design | imported | Pressure drop across a clean fuel filter |
| `DT_FILTER_DP_BYPASS` | `0.45` |  | double | bar | any | design | imported | Filter differential pressure at which the bypass valve opens |
| `DT_FILTER_DP_IMPENDING` | `0.35` |  | double | bar | any | design | imported | Filter differential pressure that closes the impending-bypass switch |
| `DT_FILTER_CLOG_S` | `40.0` |  | double | s | any | design | imported | Time for a clogging filter to go from clean to bypass |
| `DT_FUEL_PRESS_TAU_S` | `0.3` |  | double | s | any | design | imported | Engine-inlet fuel pressure time constant |
| `DT_STARVE_DELAY_S` | `3.0` |  | double | s | any | design | imported | Time an engine keeps running on the fuel left in its feed line after the feed stops |
| `DT_NR_MAX_FRAC` | `1.2` |  | double | - | any | design | imported | Largest rotor (or N1) speed ratio used in the pump-pressure and temperature laws |
| `DT_OMEGA0` | `HELI_OMEGA0` | 41.36 | double | rad/s | HELI_OMEGA0 .. HELI_OMEGA0 | analysis: equal to HELI_OMEGA0 by construction | imported | Rotor speed at 100 % |
| `DT_PT_INERTIA` | `25.0` |  | double | kg m^2 | any | design: Model choice: about 0.1 kg m^2 at 6000 rpm output, referred... | imported | Power-turbine inertia referred to rotor speed |
| `DT_PT_DRAG_W` | `6000.0` |  | double | W | any | design: Model choice: slightly above flight-idle power | imported | Power absorbed by an unloaded power turbine at 100 % (windage and bearings) |
| `DT_N2_MAX` | `160.0` |  | double | % | any | design | imported | Highest power-turbine speed the model reaches |
| `DT_OIL_PRESS_PER_N1` | `4.5` |  | double | bar | any | definition | imported | Engine oil pressure per unit N1 (pressure at N1 100 %) |
| `DT_OIL_QTY_FULL_L` | `6.0` |  | double | l | any | design | imported | Oil tank contents when full |
| `DT_OIL_QTY_LOW_L` | `3.0` |  | double | l | any | design | imported | Oil contents below which the pump starts to draw air and pressure falls |
| `DT_OIL_QTY_EMPTY_L` | `1.5` |  | double | l | any | design | imported | Oil contents at which the pump delivers no pressure |
| `DT_OIL_LEAK_LPM` | `2.0` |  | double | l/min | any | design: Model choice: pressure starts to fall about 1.5 min after the leak... | imported | Default oil leak rate for "fault oil 1\|2 leak" |
| `DT_OIL_LEAK_N1` | `10.0` |  | double | % | any | assumed | assumed | N1 above which the engine is turning fast enough for the leak to be pressure driven |
| `DT_OIL_T_VISC` | `100.0` |  | double | deg C | any | design | imported | Oil temperature above which the pressure falls (viscosity) |
| `DT_OIL_P_TEMP_COEF` | `0.01` |  | double | fraction per deg C | any | design | imported | Fall of oil pressure per deg C above DT_OIL_T_VISC |
| `DT_OIL_P_TEMP_MIN` | `0.5` |  | double | - | any | design | imported | Lowest pressure fraction from the viscosity effect |
| `DT_OIL_PRESS_TAU_S` | `0.5` |  | double | s | any | design | imported | Oil pressure time constant |
| `DT_OIL_T_RISE_IDLE` | `35.0` |  | double | deg C | any | standard: about 50 deg C at idle on a standard day | imported | Oil temperature rise above outside air at idle |
| `DT_OIL_T_RISE_POWER` | `15.0` |  | double | deg C | any | standard: Model choice: about 60 deg C in cruise and 66 deg C in the hover... | imported | Further oil temperature rise at DT_OIL_P_REF_W of engine power |
| `DT_OIL_P_REF_W` | `250000.0` |  | double | W | any | design | imported | Engine power for DT_OIL_T_RISE_POWER |
| `DT_OIL_T_IDLE_N1` | `60.0` |  | double | % | any | design | imported | N1 at which the idle temperature rise is fully reached |
| `DT_OIL_T_COOLER_FAIL` | `70.0` |  | double | deg C | any | design: Model choice: crosses 115 deg C about 3 min after the failure in... | imported | Extra oil temperature rise with the oil cooler failed ("fault oil 1\|2 hot") |
| `DT_OIL_T_DISTRESS` | `25.0` |  | double | deg C | any | design | imported | Extra oil temperature rise from a distressed bearing at full distress |
| `DT_OIL_T_DRY` | `60.0` |  | double | deg C | any | assumed | assumed | Extra oil temperature rise when the oil has run out (no flow, friction heat) |
| `DT_OIL_T_TAU_S` | `120.0` |  | double | s | any | design | imported | Oil temperature time constant with the engine running |
| `DT_OIL_T_TAU_COOL_S` | `900.0` |  | double | s | any | design | imported | Oil temperature time constant with the engine stopped (cooling) |
| `DT_OIL_P_DRY_BAR` | `0.3` |  | double | bar | any | design | imported | Oil pressure below which the bearings run dry |
| `DT_OIL_DRY_RUN_S` | `60.0` |  | double | s | any | design: Class figure: engines are typically shown to run 30 s or more... | imported | Time a running engine survives without oil pressure before its bearings seize |
| `DT_OIL_DRY_N1` | `50.0` |  | double | % | any | design | imported | N1 above which a dry engine is loaded enough to wear its bearings |
| `DT_ENG_CHIP_FAIL_S` | `900.0` |  | double | s | any | design | imported | Time from a bridged engine chip detector to bearing failure if the engine is kept running |
| `DT_MGB_PRESS_BAR` | `4.0` |  | double | bar gauge | any | design | imported | Main gearbox oil pressure at 100 % rotor speed |
| `DT_MGB_PRESS_LOSS` | `0.05` |  | double | - | any | design | imported | Pressure fraction left after "fault oil mgb loss" (pump or leak) |
| `DT_MGB_PRESS_TAU_S` | `1.0` |  | double | s | any | design | imported | Main gearbox oil pressure time constant |
| `DT_MGB_T_RISE_IDLE` | `38.0` |  | double | deg C | any | design | imported | Main gearbox oil temperature rise above outside air at 100 % rotor speed, no load |
| `DT_MGB_T_RISE_POWER` | `10.0` |  | double | deg C | any | standard: Model choice: about 60 deg C in cruise and 64 deg C in the hover... | imported | Further rise at DT_MGB_P_REF_W of transmitted power |
| `DT_MGB_P_REF_W` | `500000.0` |  | double | W | any | assumed | assumed | Transmitted power for the temperature rises |
| `DT_MGB_T_TAU_S` | `600.0` |  | double | s | any | design | imported | Main gearbox oil temperature time constant with oil pressure |
| `DT_MGB_T_DRY_RISE` | `300.0` |  | double | deg C | any | design: Model choice: in cruise | imported | Equilibrium temperature rise without oil pressure at DT_MGB_P_REF_W, added to the no-load rise |
| `DT_MGB_T_DRY_TAU_S` | `1200.0` |  | double | s | any | design | imported | Main gearbox temperature time constant without oil pressure |
| `DT_MGB_T_SEIZE` | `160.0` |  | double | deg C | any | standard: CS 29.927 | imported | Main gearbox oil temperature at which the gearbox fails and the drive is lost |
| `DT_MGB_T_DISTRESS` | `20.0` |  | double | deg C | any | design | imported | Extra main gearbox temperature rise at full bearing distress |
| `DT_MGB_CHIP_FAIL_S` | `1800.0` |  | double | s | any | design | imported | Time from a bridged main gearbox chip detector to the loss of its oil pump |
| `DT_TGB_T_RISE_IDLE` | `20.0` |  | double | deg C | any | assumed | assumed | Tail gearbox oil temperature rise above outside air at 100 % rotor speed |
| `DT_TGB_T_RISE_POWER` | `15.0` |  | double | deg C | any | design | imported | Further rise at DT_MGB_P_REF_W of main rotor power |
| `DT_TGB_T_TAU_S` | `300.0` |  | double | s | any | design | imported | Tail gearbox temperature time constant |
| `DT_TGB_T_DISTRESS` | `90.0` |  | double | deg C | any | design: Model choice: passes the 110 deg C limit of the flight software... | imported | Extra tail gearbox temperature rise at full bearing distress |
| `DT_TGB_CHIP_FAIL_S` | `1200.0` |  | double | s | any | design | imported | Time from a bridged tail gearbox chip detector to the loss of the tail rotor drive |
| `DT_P_MCP_W` | `HELI_P_TQ100` | 410700.0 | double | W | HELI_P_TQ100 .. HELI_P_TQ100 | analysis: equal to HELI_P_TQ100 by construction | imported | Shaft power of one engine at 100 % torque, the torque scale (HELI_P_TQ100) |
| `DT_VIB_1R_BASE` | `0.08` |  | double | in/s | any | design | imported | Main rotor 1/rev vibration of a well-tracked rotor |
| `DT_VIB_1R_SPEED` | `0.05` |  | double | in/s | any | design | imported | 1/rev growth at DT_VIB_V_REF of airspeed |
| `DT_VIB_1R_FAULT` | `0.6` |  | double | in/s | any | design | imported | 1/rev added by a damaged or out-of-track blade ("fault vib mr on") |
| `DT_VIB_NR_BASE` | `0.15` |  | double | in/s | any | design | imported | Blade-passage (4/rev) vibration in the hover |
| `DT_VIB_NR_TRANS` | `0.2` |  | double | in/s | any | design | imported | 4/rev peak added in transition (blade-vortex interaction) |
| `DT_VIB_V_TRANS` | `10.0` |  | double | m/s | any | design | imported | Airspeed of the transition peak |
| `DT_VIB_TRANS_WIDTH` | `5.0` |  | double | m/s | any | design | imported | Width of the transition peak |
| `DT_VIB_NR_SPEED` | `0.35` |  | double | in/s | any | design | imported | 4/rev growth at DT_VIB_V_REF of airspeed |
| `DT_VIB_V_REF` | `70.0` |  | double | m/s | any | analysis: about VNE of the class | imported | Reference airspeed of the vibration growth |
| `DT_VIB_TR_BASE` | `0.1` |  | double | in/s | any | design | imported | Tail drive shaft vibration with healthy hanger bearings |
| `DT_VIB_TR_GROWTH` | `0.006` |  | double | in/s per s | any | design: Model choice: passes 0.75 in/s after about 110 s | imported | Growth of tail shaft vibration with a failing hanger bearing ("fault vib tr on") |
| `DT_VIB_TR_FAIL` | `2.5` |  | double | in/s | any | design: Model choice: about 6.7 min after the bearing starts to fail | imported | Tail shaft vibration at which the shaft fails and the tail rotor drive is lost |
| `DT_VIB_TR_DISTRESS` | `0.5` |  | double | in/s | any | design | imported | Tail shaft vibration added at full tail gearbox distress |
| `DT_SN_N2` | `0.05` |  | double | % | any | design | imported | N2 sensor noise (1 sigma) |
| `DT_SN_FF` | `0.5` |  | double | kg/h | any | design | imported | Fuel flowmeter noise (1 sigma) |
| `DT_SB_FF` | `0.01` |  | double | fraction of reading | any | design | imported | Fuel flowmeter calibration error per lane (1 sigma) |
| `DT_SN_PRESS` | `0.01` |  | double | bar | any | design | imported | Fuel pressure transducer noise (1 sigma) |
| `DT_SN_TEMP` | `0.3` |  | double | deg C | any | design | imported | Temperature probe noise (1 sigma) |
| `DT_SN_MGB_PRESS` | `0.02` |  | double | bar | any | design | imported | Gearbox oil pressure transducer noise (1 sigma) |
| `DT_SN_TQ` | `0.2` |  | double | % | any | analysis: 1 sigma | imported | Torque noise (1 sigma) |
| `DT_SN_VIB` | `0.01` |  | double | in/s | any | design | imported | Vibration amplitude noise (1 sigma) |
| `DT_SN_QTY` | `0.3` |  | double | kg | any | design | imported | Fuel quantity probe noise (1 sigma) |
| `DT_SB_QTY` | `0.01` |  | double | fraction of reading | any | design | imported | Fuel quantity probe calibration error per lane (1 sigma) |
| `DT_RNG_SEED` | `0x5EED1234u` | 1592594996 | unsigned | - | (type) | analysis: Random-number seed of the model's own sensor noise, - | imported | Random-number seed of the model's own sensor noise |
| `DT_RBRK_Q_MAX_NM` | `350.0` |  | double | N m | 0.0 .. 20000.0 | assumed: AAIB-28975 run-down time, torque from analysis | assumed | Rotor brake torque on the main rotor shaft, lever fully applied, cold disc |
| `DT_RBRK_APPLY_TAU_S` | `0.5` |  | double | s | 0.05 .. 5.0 | assumed | assumed | Time constant of the brake pads following the lever (cable and spring box) |
| `DT_RBRK_DISC_J_PER_K` | `540.0` |  | double | J/K | 100.0 .. 100000.0 | assumed | assumed | Heat capacity of the brake disc and pads |
| `DT_RBRK_COOL_TAU_S` | `600.0` |  | double | s | 10.0 .. 10000.0 | assumed | assumed | Time constant of the brake disc cooling to the outside air |
| `DT_RBRK_T_FADE` | `400.0` |  | double | deg C | 0.0 .. 2000.0 | assumed | assumed | Disc temperature above which the brake starts to fade |
| `DT_RBRK_T_FADE_END` | `700.0` |  | double | deg C | 0.0 .. 2000.0 | assumed | assumed | Disc temperature at which the fade reaches DT_RBRK_FADE_MIN |
| `DT_RBRK_FADE_MIN` | `0.3` |  | double | - | 0.0 .. 1.0 | assumed | assumed | Fraction of the brake torque left when fully faded |
| `DT_RBRK_T_DAMAGE` | `350.0` |  | double | deg C | 0.0 .. 2000.0 | assumed: AAIB-28975, AAIB 3/2019 | assumed | Disc temperature at which the disc and pads are damaged (latched until repaired) |
| `DT_RBRK_DAMAGED_FRAC` | `0.6` |  | double | - | 0.0 .. 1.0 | assumed: AAIB-28975 | assumed | Fraction of the brake torque left once the disc and pads are damaged (glazed) |
| `DT_RBRK_T_FAIL` | `650.0` |  | double | deg C | 0.0 .. 2000.0 | assumed | assumed | Disc temperature at which the pads are destroyed: the brake gives no torque |
| `DT_RBRK_NR_LIMIT` | `50.0` |  | double | % | 0.0 .. 100.0 | datasheet: AAIB-28975 (EC175 flight manual); Airbus Helicopters SIN 2868-S-00 (EC135) | imported | Highest rotor speed at which the brake may be applied in normal use (event when above) |
| `DT_RBRK_APPLIED` | `0.05` |  | double | - | 0.0 .. 1.0 | design: model choice | imported | Pad application above which the brake counts as applied (events, signals) |
| `DT_NR_TURNING` | `50.0` |  | double | % | 10.0 .. 100.0 | design: model choice | imported | Rotor speed above which the gearboxes turn under load (chip distress grows) |
| `DT_NR_STOPPED` | `10.0` |  | double | % | 0.0 .. 50.0 | design: model choice | imported | Rotor speed below which the gearboxes are stopped (they cool to the outside air; an engine that is not lit counts as engaged) |
| `DT_PT_OMEGA_MIN_FRAC` | `0.05` |  | double | - | 0.01 .. 0.5 | design: numerical guard | imported | Lowest power-turbine speed used in its acceleration, fraction of DT_OMEGA0 (no division by a stopped turbine) |
| `DT_SUPPLY_TANKS` | `2` |  | int | count | 2 .. 2 | icd: fuel system of hal.h (HAL_TANK_\*) | imported | Supply tanks, one per engine (HAL_TANK_SUPPLY1, HAL_TANK_SUPPLY2); fuel loaded goes to them first in equal shares |
| `DT_INJ_TEXT` | `40` |  | int | bytes | 16 .. 256 | design | imported | Longest text of an injected failure (drivetrain_injected), with its terminating zero |
| `DT_INJ_MAX` | `32` |  | int | count | 8 .. 256 | design | imported | Most injected failures listed at once |

### params/sim_ecu.ini

Header `sim/ecu_host_params.h`; domain simulator; 8 parameters. Constants of the simulator's model of the engine control units: two units of two channels, their power, sensors, discretes, selection hardware, watchdogs and links, and the fuel metering unit's torque motor (sim/ecu_host.c). Not airborne software.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `ECUH_TICKS_PER_FRAME` | `8u` |  | unsigned | steps | 1 .. 64 | design: docs/design/engine-control-units.md section 3 | reviewed | Simulator steps per frame of an engine control unit channel |
| `ECUH_WDG_FRAMES` | `3u` |  | unsigned | frames | 1 .. 255 | icd: docs/icd/engine-bus.md section 4 | reviewed | Frames without a toggle of the watchdog output after which a channel's watchdog bites |
| `ECUH_PMA_N1` | `40.0` |  | double | % | 20 .. 66 | assumed: docs/design/assumed-data.md (engine control units) | assumed | N1 above which the engine's permanent-magnet alternator powers both channels of its unit |
| `ECUH_STATS_LINE` | `96u` |  | unsigned | characters | 32 .. 256 | definition | reviewed | Length of the text of the first disagreement kept by the shadow statistics |
| `ECUH_SHADOW_WF_TOL` | `0.05` |  | double | 1 | 0.001 .. 0.5 | design: docs/design/engine-control-units.md section 10 | reviewed | Fuel demand difference between the unit in control and the lanes counted as a disagreement in shadow mode |
| `ECUH_TEST_HOLD_MS` | `4000u` |  | unsigned | ms | 3500 .. 6000 | assumed: docs/design/assumed-data.md (engine control units) | assumed | Longest time the TEST discrete of a channel keeps the ENG n FUEL REV lamp from lighting MASTER CAUTION (on the ground only): the timer of the engine annunciator |
| `ECUH_START_GRACE_MS` | `300u` |  | unsigned | ms | 150 .. 1000 | definition | reviewed | After a simulator start with an engine running: time its fuel metering unit holds its flow without reverting while the channels of its unit come up |
| `ECUH_LANE_SCAN` | `20u` |  | unsigned | frames | 1 .. 200 | definition | reviewed | Frames of a channel between two looks at the lanes' fault logs for an engine exceedance fault (the exceedance survey of the test suite) |

### params/sim_elec.ini

Header `sim/elec_params.h`; domain simulator; 64 parameters. Constants of the simulator's electrical power system model (sim/elec.c). Not airborne software.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `ELEC_S_PER_H` | `3600.0` |  | double | s/h | 3600.0 .. 3600.0 | definition | reviewed | Seconds per hour |
| `ELEC_PCT` | `100.0` |  | double | % | 100.0 .. 100.0 | definition | reviewed | Percent of a ratio of 1 |
| `ELEC_MS_PER_S` | `1000.0` |  | double | ms/s | 1000.0 .. 1000.0 | definition | reviewed | Milliseconds per second |
| `ELEC_MIN_PER_H` | `60.0` |  | double | min/h | 60.0 .. 60.0 | definition | reviewed | Minutes per hour |
| `ELEC_SOLVE_ITERS` | `8` |  | int | count | 1 .. 64 | design: docs/design/electrical-power.md section 3 | reviewed | Most solutions of the network per step while the diodes and the source limits settle |
| `ELEC_G_LEAK` | `1.0e-6` | 1e-06 | double | S | 0.0 .. 1.0 | design: docs/design/electrical-power.md section 3 | reviewed | Leak conductance of every bus to ground |
| `ELEC_V_NOM` | `28.0` |  | double | V | 0.0 .. 40.0 | standard: MIL-STD-704F 28 V DC system | reviewed | Nominal system voltage |
| `ELEC_GEN_V` | `28.0` |  | double | V | 22.0 .. 29.0 | standard: MIL-STD-704F 28 V DC normal steady state 22 to 29 V | reviewed | Regulated generator voltage |
| `ELEC_GEN_R` | `0.004` |  | double | ohm | 0.0 .. 1.0 | assumed | assumed | Generator and feeder resistance |
| `ELEC_GEN_I_RATED` | `160.0` |  | double | A | 0.0 .. 1000.0 | assumed | assumed | Rated generator current |
| `ELEC_GEN_I_LIMIT` | `240.0` |  | double | A | 0.0 .. 2000.0 | assumed | assumed | Generator current limit |
| `ELEC_GEN_CUTIN_N1` | `50.0` |  | double | % | 0.0 .. 110.0 | assumed | assumed | Gas-generator speed above which a generator can come on line |
| `ELEC_GEN_CUTOUT_N1` | `45.0` |  | double | % | 0.0 .. 110.0 | assumed | assumed | Gas-generator speed below which a generator drops off line |
| `ELEC_GEN_TRIP_S` | `0.1` |  | double | s | 0.0 .. 10.0 | assumed | assumed | Time in current limit with its bus below ELEC_UV_V after which a generator contactor trips |
| `ELEC_BAT_CAP_AH` | `40.0` |  | double | Ah | 1.0 .. 200.0 | assumed | assumed | Battery capacity |
| `ELEC_BAT_V_FULL` | `25.6` |  | double | V | 0.0 .. 40.0 | assumed | assumed | Open-circuit voltage at full charge |
| `ELEC_BAT_V_KNEE` | `23.6` |  | double | V | 0.0 .. 40.0 | assumed | assumed | Open-circuit voltage at the knee of the discharge curve |
| `ELEC_BAT_SOC_KNEE` | `0.1` |  | double | - | 0.01 .. 0.99 | assumed | assumed | State of charge at the knee |
| `ELEC_BAT_V_EMPTY` | `18.0` |  | double | V | 0.0 .. 40.0 | assumed | assumed | Open-circuit voltage when empty |
| `ELEC_BAT_R` | `0.02` |  | double | ohm | 0.0 .. 1.0 | assumed | assumed | Battery internal resistance |
| `ELEC_BAT_CHARGE_MAX_A` | `40.0` |  | double | A | 0.0 .. 1000.0 | assumed | assumed | Largest charging current |
| `ELEC_BAT_TAPER` | `0.2` |  | double | - | 0.01 .. 1.0 | assumed | assumed | Charge missing below which the charging current tapers: the limit is ELEC_BAT_CHARGE_MAX_A times (1 - state of charge) / ELEC_BAT_TAPER, at most ELEC_BAT_CHARGE_MAX_A |
| `ELEC_BAT_CHARGE_EFF` | `0.9` |  | double | - | 0.1 .. 1.0 | assumed | assumed | Charge efficiency |
| `ELEC_BAT_SOC_START` | `0.95` |  | double | - | 0.0 .. 1.0 | assumed | assumed | State of charge at a simulator start |
| `ELEC_BAT_TRIP_A` | `500.0` |  | double | A | 0.0 .. 5000.0 | assumed | assumed | Battery discharge current that trips the battery contactor |
| `ELEC_BAT_TRIP_S` | `0.06` |  | double | s | 0.0 .. 10.0 | assumed | assumed | Time above ELEC_BAT_TRIP_A before the battery contactor trips |
| `ELEC_EPU_V` | `28.0` |  | double | V | 0.0 .. 40.0 | standard: MIL-STD-704F 28 V DC system | reviewed | External power unit voltage |
| `ELEC_EPU_R` | `0.005` |  | double | ohm | 0.0 .. 1.0 | assumed | assumed | External power unit and cable resistance |
| `ELEC_R_TIE` | `0.002` |  | double | ohm | 0.0 .. 1.0 | assumed | assumed | Resistance of a bus tie contactor and its cables |
| `ELEC_R_FEED` | `0.01` |  | double | ohm | 0.0 .. 1.0 | assumed | assumed | Resistance of an essential bus feeder (diode slope and cable) |
| `ELEC_V_DIODE` | `0.4` |  | double | V | 0.0 .. 2.0 | assumed | assumed | Forward drop of a feeder diode |
| `ELEC_R_SHORT` | `0.005` |  | double | ohm | 0.0001 .. 10.0 | design: fault injection, docs/design/electrical-power.md section 6 | reviewed | Resistance of an injected bus short to ground |
| `ELEC_UV_V` | `16.0` |  | double | V | 0.0 .. 28.0 | standard: MIL-STD-704F 28 V DC abnormal limits, with margin | reviewed | Bus voltage below which a bus is taken as collapsed |
| `ELEC_TIE_TRIP_A` | `400.0` |  | double | A | 0.0 .. 5000.0 | assumed | assumed | Bus tie current that trips the tie (first stage) |
| `ELEC_TIE_TRIP_S` | `0.02` |  | double | s | 0.0 .. 10.0 | assumed | assumed | Time above ELEC_TIE_TRIP_A before a bus tie trips |
| `ELEC_TIE_UV_TRIP_S` | `0.05` |  | double | s | 0.0 .. 10.0 | assumed | assumed | Time with a tied bus below ELEC_UV_V and a source in its limit before the bus ties open (second stage) |
| `ELEC_FEED_TRIP_A` | `100.0` |  | double | A | 0.0 .. 5000.0 | assumed | assumed | Essential bus feeder current that trips the feeder |
| `ELEC_FEED_TRIP_S` | `0.02` |  | double | s | 0.0 .. 10.0 | assumed | assumed | Time above ELEC_FEED_TRIP_A before a feeder trips |
| `ELEC_CONTACTOR_S` | `0.01` |  | double | s | 0.0 .. 1.0 | assumed | assumed | Time a contactor takes to open or close |
| `ELEC_PSU_MIN_V` | `16.0` |  | double | V | 0.0 .. 28.0 | assumed | assumed | Input voltage below which a power supply runs on its hold-up energy |
| `ELEC_PSU_START_V` | `18.0` |  | double | V | 0.0 .. 28.0 | standard: MIL-STD-704F 28 V DC emergency steady state 18 to 29 V | reviewed | Input voltage needed to start a power supply |
| `ELEC_PSU_START_S` | `0.02` |  | double | s | 0.0 .. 10.0 | assumed | assumed | Time the input must stay above ELEC_PSU_START_V before a power supply starts |
| `ELEC_FCC_HOLDUP_S` | `0.2` |  | double | s | 0.0 .. 10.0 | assumed | assumed | Hold-up time of a flight computer lane (computer, its sensor set and the logic of its MCE channels) |
| `ELEC_DISP_HOLDUP_S` | `0.05` |  | double | s | 0.0 .. 10.0 | assumed | assumed | Hold-up time of a display |
| `ELEC_PSU_RECHARGE_S` | `1.0` |  | double | s | 0.01 .. 60.0 | assumed | assumed | Time to recharge an empty hold-up reservoir |
| `ELEC_LOAD_LANE_A` | `8.0` |  | double | A | 0.0 .. 100.0 | assumed | assumed | One flight computer lane with its sensor set and its four MCE channels |
| `ELEC_LOAD_BCU_A` | `4.0` |  | double | A | 0.0 .. 100.0 | assumed | assumed | Backup control unit with its rate gyros and inceptor sensors |
| `ELEC_LOAD_PFD_A` | `3.0` |  | double | A | 0.0 .. 100.0 | assumed | assumed | Primary flight display |
| `ELEC_LOAD_ND_A` | `3.0` |  | double | A | 0.0 .. 100.0 | assumed | assumed | Navigation display |
| `ELEC_LOAD_ENG_A` | `3.0` |  | double | A | 0.0 .. 100.0 | assumed | assumed | Engine and vehicle display |
| `ELEC_LOAD_CAS_A` | `2.0` |  | double | A | 0.0 .. 100.0 | assumed | assumed | Caution and advisory display |
| `ELEC_LOAD_STBY_A` | `1.0` |  | double | A | 0.0 .. 100.0 | assumed | assumed | Standby instrument |
| `ELEC_LOAD_ESS_A` | `12.0` |  | double | A | 0.0 .. 200.0 | assumed | assumed | Other essential loads: radios, audio, engine control units, warning unit |
| `ELEC_LOAD_MAIN_A` | `16.0` |  | double | A | 0.0 .. 200.0 | assumed | assumed | Other loads of DC BUS 1 or of DC BUS 2: fuel pumps, probe heating, lights |
| `ELEC_LOAD_SHED_A` | `25.0` |  | double | A | 0.0 .. 200.0 | assumed | assumed | Loads of one shed bus: cabin, mission equipment, landing light |
| `ELEC_INTR_MAX_MS` | `60000.0` |  | double | ms | 1.0 .. 600000.0 | design: fault injection | reviewed | Longest injected power interrupt |
| `ELEC_SOC_CMD_MAX` | `100.0` |  | double | % | 0.0 .. 100.0 | definition | reviewed | Largest state of charge the "elec soc" command takes |
| `ELEC_CMD_WORDS_SW` | `4` |  | int | count | 4 .. 4 | icd: docs/icd/ground-station-protocol.md | reviewed | Words of "elec sw &lt;switch> &lt;position>" |
| `ELEC_CMD_WORDS_FAULT` | `5` |  | int | count | 5 .. 5 | icd: docs/icd/ground-station-protocol.md | reviewed | Words of "fault elec &lt;unit> &lt;n> &lt;mode>" |
| `ELEC_CMD_UNIT` | `2` |  | int | - | 2 .. 2 | icd: docs/icd/ground-station-protocol.md | reviewed | Word of the unit in "fault elec &lt;unit> &lt;n> &lt;mode>" and of the sub-command in "elec &lt;sub> ..." |
| `ELEC_CMD_WHICH` | `3` |  | int | - | 3 .. 3 | icd: docs/icd/ground-station-protocol.md | reviewed | Word of the unit number or name |
| `ELEC_CMD_MODE` | `4` |  | int | - | 4 .. 4 | icd: docs/icd/ground-station-protocol.md | reviewed | Word of the failure mode or value |
| `ELEC_CMD_WORDS_SOC` | `3` |  | int | count | 3 .. 3 | icd: docs/icd/ground-station-protocol.md | reviewed | Words of "elec soc &lt;percent>" and "elec reset" plus one |
| `ELEC_NAME_LEN` | `16` |  | int | bytes | 8 .. 64 | design | reviewed | Longest name of a bus, contactor or consumer with its terminator |

### params/sim_gtiles.ini

Header `sim/gtiles_params.h`; domain simulator; 38 parameters. Parameters of the shared Google Photorealistic 3D Tiles budget (sim/gtiles.c).

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `GTILES_DIR_WINDOWS` | `"AzosIG"` |  | string | - |  | assumed | assumed | Folder of the usage file under %LOCALAPPDATA% (Windows), shared with the Unreal IG |
| `GTILES_DIR_XDG` | `"azos"` |  | string | - |  | assumed | assumed | Folder of the usage file under $XDG_STATE_HOME, or under $HOME/GTILES_HOME_STATE |
| `GTILES_HOME_STATE` | `".local/state"` |  | string | - |  | assumed | assumed | State folder under the home folder when $XDG_STATE_HOME is not set |
| `GTILES_FILE_NAME` | `"google_tiles_usage.json"` |  | string | - |  | assumed | assumed | Name of the usage file |
| `GTILES_TMP_SUFFIX` | `".tmp"` |  | string | - |  | assumed | assumed | Suffix of the temporary file written before it is renamed over the usage file |
| `GTILES_FORMAT_VERSION` | `1` |  | int | - | (type) | assumed | assumed | Format version written in the file |
| `GTILES_KEEP_DAYS` | `62` |  | int | ? | (type) | assumed | assumed | UTC days kept in the file ("days"), most recent first |
| `GTILES_KEEP_MONTHS` | `24` |  | int | ? | (type) | assumed | assumed | UTC months kept in the file ("months"), most recent first |
| `GTILES_FILE_MAX` | `16384u` |  | unsigned | bytes | (type) | analysis: 62 days and 24 months take about 2 kB | imported | Largest usage file read |
| `GTILES_DAY_CHARS` | `10u` |  | unsigned | count | (type) | standard: ISO 8601 calendar date YYYY-MM-DD, 10 characters | reviewed | Characters of a day key "YYYY-MM-DD" and of a month key "YYYY-MM" |
| `GTILES_MONTH_CHARS` | `7u` |  | unsigned | count | (type) | standard: ISO 8601 year and month YYYY-MM, 7 characters | reviewed | Characters of a day key "YYYY-MM-DD" and of a month key "YYYY-MM" |
| `GTILES_KEY_MAX` | `12u` |  | unsigned | ? | (type) | assumed | assumed | Room for a day key and its terminating NUL |
| `GTILES_PATH_MAX` | `520u` |  | unsigned | ? | (type) | assumed | assumed | Longest path of the usage file and of the settings file |
| `GTILES_TRIES` | `20` |  | int | ? | (type) | assumed | assumed | Attempts to read or replace the usage file while another program (the IG) holds it |
| `GTILES_RETRY_MS` | `10u` |  | unsigned | ms | (type) | assumed | assumed | ... and the wait between two attempts |
| `GTILES_NS_PER_MS` | `1000000L` |  | long | ns/ms | (type) | definition: 1 ms = 10^6 ns | reviewed | Nanoseconds per millisecond |
| `GTILES_JSON_U_DIGITS` | `4` |  | int | count | (type) | standard: RFC 8259 section 7, \\u escape with four hexadecimal digits | reviewed | Hexadecimal digits of a JSON \\u escape |
| `GTILES_JSON_DEPTH` | `16` |  | int | ? | (type) | assumed | assumed | Deepest nesting of JSON values skipped |
| `GTILES_NOTE_MAX` | `160u` |  | unsigned | ? | (type) | analysis: Room for a note about the caps | assumed | Room for a note about the caps |
| `GTILES_MONTHLY_CAP_DEFAULT` | `900` |  | int | ? | (type) | assumed | assumed | Monthly cap when "googleTilesMonthlyCap" is absent: below Google's 1,000 free requests a month |
| `GTILES_NO_CAP` | `(-1)` |  | int | ? | (type) | assumed | assumed | No daily cap |
| `GTILES_CAP_MAX` | `2147483647.0` |  | double | - | any | definition: largest 32-bit signed integer, 2^31 - 1 | reviewed | Largest cap accepted |
| `GTILES_FIELD_MONTHLY` | `"googleTilesMonthlyCap"` |  | string | - |  | assumed | assumed | Field names in local_config.json |
| `GTILES_FIELD_DAILY` | `"googleTilesDailyCap"` |  | string | - |  | assumed | assumed | Field names in local_config.json |
| `GTILES_URL` | `"/api/google-tiles"` |  | string | - |  | assumed | assumed | Path of the endpoint: GET reads the counts and caps, POST {"delta": n} adds n requests |
| `GTILES_BODY_MAX` | `1024u` |  | unsigned | bytes | (type) | assumed | assumed | Largest request body accepted |
| `GTILES_DELTA_MAX` | `100000.0` |  | double | ? | any | assumed | assumed | Largest delta accepted in one POST |
| `GTILES_REPLY_MAX` | `640u` |  | unsigned | bytes | (type) | assumed | assumed | Largest answer |
| `GTILES_HOST_LOCALHOST` | `"localhost:"` |  | string | - |  | assumed | assumed | Host headers accepted |
| `GTILES_HOST_LOOPBACK` | `"127.0.0.1:"` |  | string | - |  | assumed | assumed | Host headers accepted |
| `GTILES_ORIGIN_LOCALHOST` | `"http://" GTILES_HOST_LOCALHOST` |  | string | - |  | assumed | assumed | Origin headers accepted |
| `GTILES_ORIGIN_LOOPBACK` | `"http://" GTILES_HOST_LOOPBACK` |  | string | - |  | assumed | assumed | Origin headers accepted |
| `GTILES_HTTP_OK` | `(SRV_HTTP_OK)` | 200 | int | - | 100 .. 599 | standard: RFC 9110 section 15 (SRV_HTTP_OK, sim/server_params.h) | imported | HTTP status of the endpoint for success (GET, or POST accepted) |
| `GTILES_HTTP_BAD_REQUEST` | `(SRV_HTTP_BAD_REQUEST)` | 400 | int | - | 100 .. 599 | standard: RFC 9110 section 15 (SRV_HTTP_BAD_REQUEST, sim/server_params.h) | imported | HTTP status of the endpoint for a malformed POST body |
| `GTILES_HTTP_FORBIDDEN` | `(SRV_HTTP_FORBIDDEN)` | 403 | int | - | 100 .. 599 | standard: RFC 9110 section 15 (SRV_HTTP_FORBIDDEN, sim/server_params.h) | imported | HTTP status of the endpoint for a request from a page of another site |
| `GTILES_HTTP_NOT_ALLOWED` | `(SRV_HTTP_NOT_ALLOWED)` | 405 | int | - | 100 .. 599 | standard: RFC 9110 section 15 (SRV_HTTP_NOT_ALLOWED, sim/server_params.h) | imported | HTTP status of the endpoint for a method other than GET or POST |
| `GTILES_HTTP_TOO_LARGE` | `(SRV_HTTP_TOO_LARGE)` | 413 | int | - | 100 .. 599 | standard: RFC 9110 section 15 (SRV_HTTP_TOO_LARGE, sim/server_params.h) | imported | HTTP status of the endpoint for a body over GTILES_BODY_MAX |
| `GTILES_HTTP_UNAVAILABLE` | `(SRV_HTTP_UNAVAILABLE)` | 503 | int | - | 100 .. 599 | standard: RFC 9110 section 15 (SRV_HTTP_UNAVAILABLE, sim/server_params.h) | imported | HTTP status of the endpoint when there is no folder for the usage file, or the file cannot be read or written |

### params/sim_heli.ini

Header `sim/heli_params.h`; domain simulator; 214 parameters. Constants of the helicopter flight dynamics model (sim/heli.c, sim/heli.h): airframe, main and tail rotor, fuselage, engines, hydraulics, skids, trim and crash limits.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `HELI_ACTS` | `4` |  | int | count | 4 .. 4 | definition | imported | Servo actuators in the model: swashplate forward, left, right, and tail rotor |
| `HELI_ENGINES` | `2` |  | int | count | 1 .. 2 | datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009), section 15 EC135 T2+, III.2 and III.5.1 (two independent free turbines, 2 x Arrius 2B2) | reviewed | Engines in the model |
| `HELI_HYD_SYSTEMS` | `2` |  | int | count | 1 .. 2 | definition: docs/design/actuators-mce.md | imported | Hydraulic systems (each servo is a tandem ram, one half on each system) |
| `HELI_CRASH_TEXT` | `64` |  | int | bytes | 16 .. 256 | design | imported | Size of the crash reason text, with its terminating zero |
| `HELI_MASS` | `2700.0` |  | double | kg | 1500.0 .. 3500.0 | assumed | assumed | Reference aircraft mass (when the inputs give none) |
| `HELI_IXX` | `1800.0` |  | double | kg m^2 | 500.0 .. 5000.0 | assumed | assumed | Roll moment of inertia |
| `HELI_IYY` | `7000.0` |  | double | kg m^2 | 1000.0 .. 20000.0 | assumed | assumed | Pitch moment of inertia |
| `HELI_IZZ` | `6000.0` |  | double | kg m^2 | 1000.0 .. 20000.0 | assumed | assumed | Yaw moment of inertia |
| `HELI_SKID_POINTS` | `4` |  | int | count | 4 .. 4 | definition | imported | Skid contact points: front and rear cross tube on each skid |
| `HELI_SKID_X_FWD` | `1.4` |  | double | m | 0.0 .. 3.0 | assumed: skid gear of a light twin, about 3 m between the cross tubes | assumed | Front skid contact points ahead of the reference point |
| `HELI_SKID_X_AFT` | `(-1.6)` |  | double | m | -3.0 .. 0.0 | assumed: skid gear of a light twin, about 3 m between the cross tubes | assumed | Rear skid contact points (behind the reference point, so negative) |
| `HELI_SKID_Y` | `1.1` |  | double | m | 0.5 .. 2.0 | assumed: skid track of about 2.2 m | assumed | Skids left and right of the centre line (half the skid track) |
| `HELI_SKID_Z` | `1.6` |  | double | m | 0.5 .. 3.0 | assumed | assumed | Skid contact points below the reference point |
| `HELI_REST_HEIGHT` | `1.534` |  | double | m | 0.5 .. 3.0 | analysis: static equilibrium on the skid springs | imported | Height of the reference point above flat ground with the aircraft resting on its skids (the zero of the height above ground and of the radar altimeter) |
| `HELI_STINGER_X` | `(-7.0)` |  | double | m | -12.0 .. -3.0 | assumed: ducted tail rotor about 6 m behind the reference point (HELI_L_TR) | assumed | Tail stinger (lowest point of the tail) behind the reference point |
| `HELI_STINGER_Z` | `0.7` |  | double | m | 0.0 .. 2.0 | assumed | assumed | Tail stinger below the reference point: touches the ground at about 10 deg nose up |
| `HELI_NOSE_X` | `2.4` |  | double | m | 1.0 .. 5.0 | assumed | assumed | Nose (lowest point of the cabin front) ahead of the reference point |
| `HELI_NOSE_Z` | `1.2` |  | double | m | 0.0 .. 2.0 | assumed | assumed | Nose below the reference point |
| `HELI_N_BLADES` | `4` |  | int | count | 2 .. 7 | datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009), section 15 EC135 T2+, III.2 (bearingless main rotor, 4 blades) | reviewed | Main rotor blades |
| `HELI_R_MR` | `5.1` |  | double | m | 3.0 .. 8.0 | datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009), section 15 EC135 T2+, III.4.2 (main rotor diameter 10.20 m) | reviewed | Main rotor radius |
| `HELI_A_MR` | `(PHYS_PI * HELI_R_MR * HELI_R_MR)` | 81.71282 | double | m^2 | 28.0 .. 202.0 | definition | imported | Main rotor disc area pi R^2 |
| `HELI_SIGMA` | `0.0724` |  | double | - | 0.03 .. 0.15 | datasheet: S. Seher-Weiss, Comparing Different Approaches for Modeling the Vertical Motion of the EC 135, 40th European Rotorcraft Forum (2014), table 1 | reviewed | Main rotor solidity N c / (pi R) |
| `HELI_A_LIFT` | `5.6` |  | double | 1/rad | 4.0 .. 6.5 | datasheet: S. Seher-Weiss, Comparing Different Approaches for Modeling the Vertical Motion of the EC 135, 40th European Rotorcraft Forum (2014), table 1 | reviewed | Blade lift-curve slope |
| `HELI_CD0` | `0.011` |  | double | - | 0.006 .. 0.02 | assumed: textbook value (Johnson, Helicopter Theory) | assumed | Blade profile drag coefficient |
| `HELI_CD2` | `38.66` |  | double | - | 0.0 .. 100.0 | analysis: fit to the EC135 Technical Data hover and VH power (flight-model-validation.md, HOGE-1, OEI-1, LVL-1) | reviewed | Rise of the mean blade profile drag with the thrust coefficient: delta = HELI_CD0 + HELI_CD2 C_T^2 |
| `HELI_OMEGA0` | `41.36` |  | double | rad/s | 25.0 .. 60.0 | datasheet: S. Seher-Weiss, Comparing Different Approaches for Modeling the Vertical Motion of the EC 135, 40th European Rotorcraft Forum (2014), table 1; 395 rpm in Doleschel and Emmerling, The EC135 Drive Train, ERF 2007, figure 2 | reviewed | Main rotor speed at 100 % NR |
| `HELI_LOCK` | `7.35` |  | double | - | 4.0 .. 12.0 | datasheet: S. Seher-Weiss, Comparing Different Approaches for Modeling the Vertical Motion of the EC 135, 40th European Rotorcraft Forum (2014), table 1 | reviewed | Blade Lock number gamma = rho a c R^4 / I_b |
| `HELI_K_HUB` | `114600.0` |  | double | N m/rad | 0.0 .. 500000.0 | datasheet: K. Kampa, B. Enenkl, G. Polz, G. Roth, Aeromechanic Aspects in the Design of the EC135, 23rd European Rotorcraft Forum (1997), page 38.2 | reviewed | Hub moment stiffness per radian of disc tilt at 100 % NR (scaled with NR^2) |
| `HELI_HUB_Z` | `(-1.5)` |  | double | m | -3.0 .. 0.0 | assumed | assumed | Hub position on the body z axis: 1.5 m above the reference point (z down, so negative) |
| `HELI_KAPPA` | `1.15` |  | double | - | 1.0 .. 1.3 | analysis: textbook value kappa = 1.15 (W. Johnson, Helicopter Theory, 1980) | imported | Induced power factor of momentum theory; also the hover value of Johnson's vortex-ring fit |
| `HELI_COLL_MAX_DEG` | `18.0` |  | double | deg | 10.0 .. 25.0 | assumed | assumed | Collective pitch at full collective (0 at minimum) |
| `HELI_LON_MAX_DEG` | `10.9` |  | double | deg | 5.0 .. 20.0 | datasheet: K. Kampa, B. Enenkl, G. Polz, G. Roth, Aeromechanic Aspects in the Design of the EC135, 23rd European Rotorcraft Forum (1997), table 3 page 38.11 | reviewed | Longitudinal cyclic at full stick |
| `HELI_LAT_MAX_DEG` | `7.5` |  | double | deg | 3.0 .. 15.0 | datasheet: K. Kampa, B. Enenkl, G. Polz, G. Roth, Aeromechanic Aspects in the Design of the EC135, 23rd European Rotorcraft Forum (1997), table 3 page 38.11 | reviewed | Lateral cyclic at full stick |
| `HELI_I_ROTOR` | `1150.0` |  | double | kg m^2 | 500.0 .. 5000.0 | analysis: fit to AAIB report 3/2015 (G-SPAO), section 1.16.4 | reviewed | Polar moment of inertia of the rotor and drive train about the shaft |
| `HELI_TAU_INFLOW` | `0.1` |  | double | s | 0.01 .. 1.0 | assumed | assumed | Dynamic-inflow time constant |
| `HELI_CT_MIN` | `(-0.004)` |  | double | - | -0.01 .. 0.0 | design: numerical guard | imported | Lowest thrust coefficient (blade stall is not modelled) |
| `HELI_CT_MAX` | `0.02` |  | double | - | 0.01 .. 0.05 | design: numerical guard | imported | Highest thrust coefficient: a numerical guard above the stall boundary (blade stall: HELI_CTS_MAX0) |
| `HELI_CTS_MAX0` | `0.153` |  | double | - | 0.08 .. 0.25 | datasheet: F. H. Harris, NASA/SP-2015-215959 vol. III (2015), figure 2-23 (McHugh, Clark and Soloman, NASA CR-145217, 1977) | reviewed | Stall boundary of the main rotor in the hover: the largest mean blade loading C_T / sigma |
| `HELI_CTS_MAX_MU` | `0.11` |  | double | - | 0.0 .. 0.5 | datasheet: F. H. Harris, NASA/SP-2015-215959 vol. III (2015), figure 2-23 (McHugh, Clark and Soloman, NASA CR-145217, 1977) | reviewed | Fall of the stall boundary C_T / sigma per unit of advance ratio (retreating-blade stall) |
| `HELI_CTS_MAX_MIN` | `0.08` |  | double | - | 0.02 .. 0.2 | design: numerical guard | reviewed | Lowest stall boundary C_T / sigma at any advance ratio |
| `HELI_CTS_ONSET` | `0.85` |  | double | - | 0.5 .. 1.0 | assumed | assumed | Stall onset as a share of the stall boundary: below it the blade-element thrust is used unchanged |
| `HELI_STALL_DROP` | `0.25` |  | double | - | 0.0 .. 0.6 | assumed | assumed | Thrust lost in deep stall: share of the stall-limited thrust lost when the loading asked is twice the boundary |
| `HELI_CD_STALL_K` | `5.0` |  | double | - | 0.0 .. 50.0 | assumed | assumed | Rise of the mean profile drag coefficient with the square of the blade loading asked beyond the stall onset |
| `HELI_STALL_M_K` | `0.15` |  | double | - | 0.0 .. 1.0 | assumed | assumed | Retreating-blade stall moment per unit stall depth past the boundary, times T R (pitch up and roll left) |
| `HELI_STALL_M_DEPTH_MAX` | `0.5` |  | double | - | 0.0 .. 1.0 | assumed | assumed | Stall depth past the boundary beyond which the retreating-blade stall moment grows no more |
| `HELI_STALL_MU_REF` | `0.2` |  | double | - | 0.01 .. 0.5 | assumed | assumed | Advance ratio at which the stall moment reaches its full value (none in the hover) |
| `HELI_STALL_DEPTH_MAX` | `2.0` |  | double | - | 1.0 .. 10.0 | design: numerical guard | reviewed | Largest stall depth of the model output and the stall moment |
| `HELI_STALL_OVER_MAX` | `0.1` |  | double | - | 0.01 .. 0.5 | assumed | assumed | Largest blade loading C_T / sigma beyond the stall onset counted in the stall profile drag |
| `HELI_PROFILE_K` | `4.65` |  | double | - | 3.0 .. 5.0 | analysis: K = 4.65 (R. W. Prouty, Helicopter Performance, Stability, and Control; W. Z. Stepniewski and C. N. Keys, Rotary-Wing Aerodynamics) | imported | Factor of the advance ratio in the profile power, P0 = sigma Cd0 / 8 rho A (Omega R)^3 (1 + K mu^2) |
| `HELI_FLAP_K` | `16.0` |  | double | - | 16.0 .. 16.0 | definition: first-order tip-path-plane dynamics (Padfield, Helicopter Flight Dynamics, chapter 3) | imported | Numerator of the first-order flapping terms: disc time constant 16 / (gamma Omega) and lag of the disc behind a pitching or rolling shaft (16 / gamma) q / Omega |
| `HELI_FLAP_CROSS` | `1.0` |  | double | - | 0.0 .. 2.0 | analysis: G. D. Padfield, Helicopter Flight Dynamics, 2nd ed. (2007), section 3.2.1 (hover flapping response to body rates) | reviewed | Gyroscopic cross-coupling of the tip-path plane: off-axis tilt per body rate over rotor speed |
| `HELI_BETA_MAX` | `0.25` |  | double | rad | 0.1 .. 0.5 | design: flapping stop of the model | imported | Largest steady disc tilt relative to the shaft |
| `HELI_TAU_FLAP_MIN` | `0.02` |  | double | s | 0.005 .. 0.05 | design: numerical guard | imported | Shortest flapping time constant (the integration step is 625 us) |
| `HELI_TAU_FLAP_MAX` | `0.2` |  | double | s | 0.1 .. 1.0 | design: numerical guard | imported | Longest flapping time constant (rotor slowing down) |
| `HELI_OMEGA_MIN_AERO` | `5.0` |  | double | rad/s | 1.0 .. 10.0 | design: numerical guard | imported | Smallest rotor speed used in the flapping and torque terms (no division by a stopped rotor) |
| `HELI_CONING_MIN_RAD` | `(-0.05)` |  | double | rad | any | assumed | assumed | Lower limit of the coning output |
| `HELI_CONING_MAX_RAD` | `0.15` |  | double | rad | any | assumed | assumed | Upper limit of the coning output |
| `HELI_CONING_NR_FADE` | `0.3` |  | double | ? | any | assumed | assumed | Rotor speed / 100 % below which the coning output fades to zero |
| `HELI_SWASH_COLL` | `0.6` |  | double | - | 0.1 .. 1.0 | design: rigging of the model | imported | Servo travel from mid to full or minimum collective |
| `HELI_SWASH_CYC` | `0.4` |  | double | - | 0.1 .. 1.0 | design: rigging of the model | imported | Servo travel for full cyclic (forward servo for longitudinal, left and right servos in opposition for lateral) |
| `HELI_SWASH_DIFF` | `(2.0 * HELI_SWASH_CYC)` | 0.8 | double | - | 0.2 .. 2.0 | definition | imported | Difference between the left and right servos at full lateral cyclic |
| `HELI_VI_START` | `11.0` |  | double | m/s | 5.0 .. 20.0 | analysis: momentum theory at the reference mass | imported | First guess of the induced velocity for an air start (about the hover value sqrt(T / (2 rho A)) = 11.5 m/s at 2700 kg) |
| `HELI_VI_MIN` | `0.1` |  | double | m/s | 0.01 .. 1.0 | design: numerical guard | imported | Smallest start value of the inflow iteration |
| `HELI_VH0_MIN` | `0.05` |  | double | m/s | 0.0 .. 1.0 | design: numerical guard | imported | Hover induced velocity below which the rotor is taken as unloaded (no inflow) |
| `HELI_INFLOW_ITER` | `10` |  | int | count | 1 .. 100 | design: numerical method (started from the present induced velocity) | imported | Newton iterations of the momentum-theory inflow per evaluation |
| `HELI_INFLOW_D_MIN` | `0.05` |  | double | m/s | 0.001 .. 1.0 | design: numerical guard | imported | Smallest resultant velocity at the disc in the inflow iteration (no division by zero) |
| `HELI_INFLOW_DF_MIN` | `0.2` |  | double | - | 0.01 .. 1.0 | design: numerical guard | imported | Smallest derivative of the inflow residual (keeps the Newton step bounded) |
| `HELI_INFLOW_RELAX` | `0.7` |  | double | - | 0.1 .. 1.0 | design: numerical method | imported | Relaxation of the Newton step of the inflow iteration |
| `HELI_INFLOW_MAX_K` | `4.0` |  | double | - | 1.0 .. 10.0 | design: numerical guard | imported | Largest inflow in units of the hover induced velocity (plus 1 m/s) |
| `HELI_VRS_XC` | `0.75` |  | double | - | 0.5 .. 1.0 | analysis: W. Johnson, Model for Vortex Ring State Influence on Rotorcraft Flight Dynamics, NASA/TP-2005-213477 (2005), table 4 | reviewed | Edgewise ratio Vx / vh above which the baseline inflow is momentum theory (point C) |
| `HELI_VRS_ZA` | `(-1.5)` |  | double | - | -2.0 .. -1.0 | analysis: W. Johnson, Model for Vortex Ring State Influence on Rotorcraft Flight Dynamics, NASA/TP-2005-213477 (2005), table 4 | reviewed | Climb ratio Vz / vh where the baseline cubic leaves the helicopter branch (point A) |
| `HELI_VRS_ZB` | `(-2.1)` |  | double | - | -3.0 .. -2.0 | analysis: W. Johnson, Model for Vortex Ring State Influence on Rotorcraft Flight Dynamics, NASA/TP-2005-213477 (2005), table 4 | reviewed | Climb ratio Vz / vh where the baseline cubic joins the windmill branch (point B) |
| `HELI_VRS_Z_SHIFT` | `0.2` |  | double | - | 0.2 .. 0.2 | analysis: W. Johnson, NASA/TP-2005-213477 (2005), table 3 (algorithm) | reviewed | Shift of points A and B with (Vx / VxC)^2 |
| `HELI_VRS_ZB_BLEND` | `0.7` |  | double | - | 0.7 .. 0.7 | analysis: W. Johnson, NASA/TP-2005-213477 (2005), table 3 (algorithm) | reviewed | Blend of point B toward A above Vx = VxC / 2 |
| `HELI_VRS_XM` | `0.95` |  | double | - | 0.5 .. 1.2 | analysis: W. Johnson, Model for Vortex Ring State Influence on Rotorcraft Flight Dynamics, NASA/TP-2005-213477 (2005), table 4 | reviewed | Edgewise ratio Vx / vh at which the vortex ring state ends (point M) |
| `HELI_VRS_ZD` | `(-0.2)` |  | double | - | -0.5 .. 0.0 | analysis: W. Johnson, Model for Vortex Ring State Influence on Rotorcraft Flight Dynamics, NASA/TP-2005-213477 (2005), table 4 | reviewed | Climb ratio where the vortex-ring increment starts (point D) |
| `HELI_VRS_ZN` | `(-0.45)` |  | double | - | -1.0 .. -0.2 | analysis: W. Johnson, Model for Vortex Ring State Influence on Rotorcraft Flight Dynamics, NASA/TP-2005-213477 (2005), table 4 | reviewed | Climb ratio of the inflow minimum, upper edge of the unstable region (point N) |
| `HELI_VRS_NN` | `0.85` |  | double | - | 0.5 .. 1.2 | analysis: W. Johnson, Model for Vortex Ring State Influence on Rotorcraft Flight Dynamics, NASA/TP-2005-213477 (2005), table 4 | reviewed | Net inflow (Vz + v) / vh at point N |
| `HELI_VRS_ZX` | `(-1.5)` |  | double | - | -2.0 .. -1.0 | analysis: W. Johnson, Model for Vortex Ring State Influence on Rotorcraft Flight Dynamics, NASA/TP-2005-213477 (2005), table 4 | reviewed | Climb ratio of the inflow maximum, lower edge of the unstable region (point X) |
| `HELI_VRS_NX` | `1.25` |  | double | - | 0.8 .. 1.6 | analysis: W. Johnson, Model for Vortex Ring State Influence on Rotorcraft Flight Dynamics, NASA/TP-2005-213477 (2005), table 4 | reviewed | Net inflow (Vz + v) / vh at point X |
| `HELI_VRS_ZE` | `(-2.0)` |  | double | - | -2.5 .. -1.5 | analysis: W. Johnson, Model for Vortex Ring State Influence on Rotorcraft Flight Dynamics, NASA/TP-2005-213477 (2005), table 4 | reviewed | Climb ratio where the increment returns to zero (point E) |
| `HELI_VRS_EXP_N` | `0.2` |  | double | - | 0.2 .. 0.2 | analysis: W. Johnson, NASA/TP-2005-213477 (2005), table 3 (algorithm) | reviewed | Exponent of the shape of the boundary at N with Vx |
| `HELI_VRS_EXP_X` | `1.5` |  | double | - | 1.5 .. 1.5 | analysis: W. Johnson, NASA/TP-2005-213477 (2005), table 3 (algorithm) | reviewed | Exponent of the shape of the boundary at X with Vx |
| `HELI_VRS_EXP_M` | `6.0` |  | double | - | 6.0 .. 6.0 | analysis: W. Johnson, NASA/TP-2005-213477 (2005), table 3 (algorithm) | reviewed | Exponent of the fade of the increment with Vx / VxM |
| `HELI_VRS_F` | `1.0` |  | double | - | 0.0 .. 1.5 | analysis: W. Johnson, Model for Vortex Ring State Influence on Rotorcraft Flight Dynamics, NASA/TP-2005-213477 (2005), table 4 | reviewed | Factor on the vortex-ring increment (f of Johnson's model) |
| `HELI_VRS_V0_HELI` | `1.5` |  | double | - | 1.0 .. 3.0 | design: numerical method | reviewed | Start of the Newton iteration above the helicopter-branch root, scaled with vh |
| `HELI_VRS_ITER` | `20` |  | int | count | 5 .. 100 | design: numerical method | reviewed | Newton iterations of the momentum equation of the vortex-ring model |
| `HELI_VRS_EPS` | `1e-6` | 1e-06 | double | - | 1e-9 .. 1e-3 | design: numerical guard | reviewed | Smallest divisor of the vortex-ring model |
| `HELI_IGE_H_MAX_R` | `4.0` |  | double | R | 2.0 .. 6.0 | design: model choice | imported | Hub height, in rotor radii, above which there is no ground effect |
| `HELI_IGE_HAYDEN_A` | `0.9926` |  | double | - | 0.9926 .. 0.9926 | datasheet: J. S. Hayden, The Effect of the Ground on Helicopter Hovering Power Required, 32nd Annual Forum of the American Helicopter Society (1976), fit to flight-test data | reviewed | Hayden's ground effect: induced power IGE / OGE = 1 / (A + B (2R / z)^2), constant A |
| `HELI_IGE_HAYDEN_B` | `0.0379` |  | double | - | 0.0379 .. 0.0379 | datasheet: J. S. Hayden, The Effect of the Ground on Helicopter Hovering Power Required, 32nd Annual Forum of the American Helicopter Society (1976), fit to flight-test data | reviewed | Hayden's ground effect: constant B |
| `HELI_IGE_H_MIN` | `0.6` |  | double | m | 0.1 .. 2.0 | design: numerical guard | imported | Smallest hub height used in the ground-effect term (no division by zero below the ground) |
| `HELI_IGE_K_MAX` | `0.5` |  | double | - | 0.1 .. 0.9 | design: model choice | imported | Largest reduction of the inflow in ground effect |
| `HELI_L_TR` | `6.0` |  | double | m | 3.0 .. 10.0 | assumed: H135 class, ducted tail rotor | assumed | Tail rotor arm behind the reference point |
| `HELI_Z_TR` | `(-1.0)` |  | double | m | -3.0 .. 1.0 | assumed | assumed | Tail rotor position on the body z axis: 1 m above the reference point (z down, so negative) |
| `HELI_K_TR` | `250.0` |  | double | N/deg | 50.0 .. 1000.0 | assumed: sized for the hover anti-torque within the pedal range | assumed | Tail rotor thrust per degree of blade pitch at 100 % NR |
| `HELI_KV_TR` | `120.0` |  | double | N s/m | 0.0 .. 500.0 | assumed | assumed | Tail rotor thrust lost per m/s of sideways air through the duct, at 100 % NR |
| `HELI_A_TR` | `0.785` |  | double | m^2 | 0.3 .. 2.0 | datasheet: UK CAA TCDS UK.TC.R.00064 Issue 03 (29 January 2026, validation of EASA.R.009), section 15 EC135 T2+, III.4.3 (tail rotor diameter 1.00 m) | reviewed | Tail rotor (duct) disc area |
| `HELI_TR_PITCH0` | `7.0` |  | double | deg | 0.0 .. 15.0 | assumed | assumed | Tail rotor pitch with the tail servo centred |
| `HELI_TR_PITCH_RANGE` | `18.0` |  | double | deg | 5.0 .. 40.0 | assumed | assumed | Tail rotor pitch change from centre to full tail servo |
| `HELI_TR_KAPPA` | `1.2` |  | double | - | 1.0 .. 1.5 | assumed: a little above the main rotor's (small fan, duct losses) | assumed | Induced power factor of the tail rotor |
| `HELI_TR_P0` | `8000.0` |  | double | W | 0.0 .. 50000.0 | assumed | assumed | Tail rotor profile power at 100 % NR (scaled with NR^3) |
| `HELI_TR_RUNDOWN_S` | `0.4` |  | double | s | 0.01 .. 60 | assumed | assumed | Time constant with which the tail rotor runs down behind a failed drive shaft |
| `HELI_TR_T_MAX` | `3800.0` |  | double | N | 1000.0 .. 10000.0 | analysis: from the Fenestron geometry of Vialle and Arnaud, A New Generation of Fenestron on EC135, 19th ERF (1993); C_T / sigma assumed | assumed | Stall limit of the Fenestron thrust at 100 % rotor speed in ISA sea-level air (either direction) |
| `HELI_TR_T_ONSET` | `0.85` |  | double | - | 0.5 .. 1.0 | assumed | assumed | Fenestron stall onset as a share of its thrust limit |
| `HELI_TR_P_STALL_K` | `20.0` |  | double | - | 0.0 .. 200.0 | assumed | assumed | Rise of the Fenestron profile power with the square of the thrust asked beyond the stall onset (share of the limit) |
| `HELI_TR_T_EPS` | `1.0` |  | double | N | 0.0 .. 100.0 | design: numerical guard | reviewed | Thrust limit below which the Fenestron stall is not applied (fan stopped) |
| `HELI_FX_AREA` | `1.4` |  | double | m^2 | 0.5 .. 5.0 | assumed | assumed | Fuselage drag area, forward |
| `HELI_FY_AREA` | `8.0` |  | double | m^2 | 2.0 .. 20.0 | assumed | assumed | Fuselage drag area, sideways |
| `HELI_FZ_AREA` | `10.0` |  | double | m^2 | 2.0 .. 30.0 | assumed | assumed | Fuselage drag area, vertical |
| `HELI_YAW_DRAG_K` | `630.0` |  | double | N m s^2/rad^2 | 0.0 .. 5000.0 | analysis: strip estimate from the EC135 general arrangement (Kampa et al., ERF 1997); drag coefficients assumed | assumed | Yaw damping of the fuselage, tail boom and fin turning in still air: yaw moment -K r \|r\| at ISA sea-level density |
| `HELI_S_HS` | `1.35` |  | double | m^2 | 0.5 .. 4.0 | datasheet: K. Kampa, B. Enenkl, G. Polz, G. Roth, Aeromechanic Aspects in the Design of the EC135, 23rd European Rotorcraft Forum (1997), pages 38.9 and 38.10 | reviewed | Horizontal stabiliser area |
| `HELI_L_HS` | `5.5` |  | double | m | 2.0 .. 10.0 | assumed | assumed | Horizontal stabiliser arm behind the reference point |
| `HELI_HS_DOWNWASH` | `0.4` |  | double | - | 0.0 .. 0.8 | assumed: usual range for a stabiliser behind a main rotor (Padfield 2007, section 4.2.4) | assumed | Downwash gradient at the horizontal stabiliser in forward flight (d epsilon / d alpha) |
| `HELI_FUS_K_M` | `6.0` |  | double | m^3 | 0.0 .. 40.0 | assumed: Munk slender-body moment applied to an EC135-sized fuselage | assumed | Fuselage pitching moment per dynamic pressure, M = K q sin(2 alpha) / 2 (Munk moment, unstable) |
| `HELI_FUS_K_N` | `12.0` |  | double | m^3 | 0.0 .. 40.0 | assumed: Munk slender-body moment applied to an EC135-sized fuselage | assumed | Fuselage yawing moment per dynamic pressure, N = -K q sin(2 beta) / 2 (Munk moment, unstable) |
| `HELI_S_VF` | `1.26` |  | double | m^2 | 0.3 .. 4.0 | datasheet: K. Kampa, B. Enenkl, G. Polz, G. Roth, Aeromechanic Aspects in the Design of the EC135, 23rd European Rotorcraft Forum (1997), pages 38.9 and 38.10 | reviewed | Vertical fin area |
| `HELI_VF_CAMBER_DEG` | `8.0` |  | double | deg | 0.0 .. 15.0 | assumed: design aim of Zwicker, Configuration and Program Status of the EC135, 19th European Rotorcraft Forum (1993), paper D1, figure 13 | assumed | Sideslip of zero side force of the fin (camber and incidence): it carries anti-torque in forward flight |
| `HELI_L_VF` | `6.0` |  | double | m | 2.0 .. 10.0 | assumed | assumed | Vertical fin arm behind the reference point |
| `HELI_A_SURF` | `3.5` |  | double | 1/rad | 2.0 .. 6.3 | assumed | assumed | Lift-curve slope of the stabiliser and fin |
| `HELI_SURF_V0` | `5.0` |  | double | m/s | 0.0 .. 20.0 | assumed | assumed | Airspeed above which the stabiliser and fin start to act (below it they sit in the downwash) |
| `HELI_SURF_FADE_V` | `10.0` |  | double | m/s | 1.0 .. 30.0 | assumed | assumed | Airspeed band over which the stabiliser and fin fade in (full effect from 15 m/s) |
| `HELI_SURF_ALPHA_MAX` | `0.4` |  | double | rad | 0.1 .. 0.6 | assumed: about 23 deg, the stall of a low-aspect-ratio surface | assumed | Largest angle of attack or sideslip of the stabiliser and fin (stall) |
| `HELI_P_ACC` | `15000.0` |  | double | W | 0.0 .. 50000.0 | assumed | assumed | Accessory power (gearbox, pumps, generators) at 100 % NR |
| `HELI_NR_ACC_MAX` | `1.2` |  | double | - | 1.0 .. 1.5 | assumed | assumed | Rotor speed / 100 % above which the accessory power stops growing |
| `HELI_OMEGA_ENG_MIN_FRAC` | `0.35` |  | double | - | 0.1 .. 1.0 | design: numerical guard | imported | Smallest rotor speed, as a fraction of 100 % NR, used to turn engine power into shaft torque (an engine starting against a stopped rotor) |
| `HELI_Q_FRIC0` | `20.0` |  | double | N m | 0.0 .. 200.0 | assumed | assumed | Drive-train friction torque at rest |
| `HELI_Q_FRIC_K` | `2.0` |  | double | N m s/rad | 0.0 .. 20.0 | assumed | assumed | Drive-train friction torque per rad/s of rotor speed |
| `HELI_OMEGA_STOP` | `0.5` |  | double | rad/s | 0.0 .. 2.0 | design: numerical guard | imported | Rotor speed below which friction holds a rotor that the engines do not drive |
| `HELI_P_ENG_REF` | `480000.0` |  | double | W | 200000.0 .. 1000000.0 | datasheet: EASA TCDS E.029 Arrius 2 series, Issue 09 (15 March 2019), page 7, III.6 (ratings) and page 10, IV.4.1 (N1) | reviewed | Engine power at N1 100 % (sea level, ISA) |
| `HELI_P_MCP` | `432000.0` |  | double | W | 200000.0 .. 1000000.0 | datasheet: EASA TCDS E.029 Arrius 2 series, Issue 09 (15 March 2019), page 7, III.6 (ratings) | reviewed | Maximum continuous power rating of one engine |
| `HELI_P_TQ100` | `410700.0` |  | double | W | 200000.0 .. 1000000.0 | datasheet: Doleschel and Emmerling, The EC135 Drive Train, ERF 2007 (ECD-0159-07-PUB), table 1 page 2 (100 % torque 665 N m) and figure 2 page 3 (5898 rpm); Eurocopter EC135 Technical Data 135.08.101.01 E (2006) page 9 (transmission limits) | reviewed | Shaft power of one engine at 100 % torque and 100 % NR (the torque scale) |
| `HELI_N1_IDLE` | `62.0` |  | double | % | 40.0 .. 80.0 | assumed | assumed | Gas generator speed of ground idle: the power map gives zero power there, and hot and hung starts act below it |
| `HELI_N1_P_SPAN` | `(PHYS_PERCENT - HELI_N1_IDLE)` | 38.0 | double | % | 20.0 .. 60.0 | definition | imported | Gas generator speed span from ground idle to 100 %, over which the power map rises to HELI_P_ENG_REF |
| `HELI_ENG_X_MAX` | `1.4` |  | double | - | 1.0 .. 2.0 | design: model choice | imported | Largest normalised gas generator speed of the power map (N1 about 115 %) |
| `HELI_ENG_P_EXP` | `1.8` |  | double | - | 1.0 .. 3.0 | assumed: shape of a turboshaft power-speed characteristic | assumed | Exponent of the power map P = P_ref x^n, x = (N1 - idle) / (100 - idle) |
| `HELI_ENG_P_HI_SLOPE` | `1.22` |  | double | - | 0.5 .. 2.0 | datasheet: EASA TCDS E.029 Arrius 2 series, Issue 09, page 7 III.6 (ratings), and UK.TC.R.00064 III.5.3.1 (N1 limits of the ratings) | reviewed | Slope of the power over (N1 - idle) / span above the take-off point, in units of the take-off power |
| `HELI_ENG_P_RATIO_MAX` | `1.8` |  | double | - | 1.0 .. 3.0 | design: model choice | imported | Largest power ratio P / P_ref given to the inverse power map (about HELI_ENG_X_MAX^n) |
| `HELI_N1_WF0` | `33.0` |  | double | % | 0.0 .. 60.0 | assumed: gives ground idle near wf 0.36 and 100 % near wf 0.83 | assumed | Steady corrected N1 at zero fuel demand of the fuel map N1 = a + b wf |
| `HELI_N1_PER_WF` | `81.0` |  | double | % | 40.0 .. 120.0 | assumed | assumed | Steady corrected N1 per unit of fuel demand (slope of the fuel map) |
| `HELI_N1_MAX` | `112.0` |  | double | % | 100.0 .. 130.0 | assumed | assumed | Largest steady gas generator speed (overspeed protection of the engine control) |
| `HELI_ENG_LIGHT_WF` | `0.02` |  | double | - | 0.0 .. 0.2 | assumed | assumed | Smallest fuel demand for light-off |
| `HELI_ENG_LIGHT_N1` | `10.0` |  | double | % | 5.0 .. 30.0 | assumed: usual light-off window of a turboshaft start (above about 10 % N1) | assumed | Smallest gas generator speed for light-off |
| `HELI_ENG_FLAMEOUT_WF` | `0.03` |  | double | - | 0.0 .. 0.2 | assumed | assumed | Fuel demand below which a lit engine flames out (above the light-off value: hysteresis) |
| `HELI_STARTER_N1_ADD` | `15.0` |  | double | % | 0.0 .. 40.0 | assumed | assumed | Gas generator speed the starter adds to a lit engine (assisted acceleration) |
| `HELI_STARTER_N1` | `25.0` |  | double | % | 10.0 .. 40.0 | assumed: usual starter motoring speed of 20 to 25 % N1 | assumed | Gas generator speed the starter holds an unlit engine at (dry motoring) |
| `HELI_HUNG_N1` | `45.0` |  | double | % | 20.0 .. 60.0 | assumed | assumed | Gas generator speed a hung start stagnates at (below ground idle) |
| `HELI_N1_TAU_UP_LIT` | `0.5` |  | double | s | 0.1 .. 5.0 | assumed | assumed | Gas generator acceleration time constant, lit |
| `HELI_N1_TAU_UP_UNLIT` | `2.0` |  | double | s | 0.1 .. 10.0 | assumed | assumed | Gas generator acceleration time constant on the starter, unlit |
| `HELI_N1_TAU_DN_LIT` | `0.7` |  | double | s | 0.1 .. 5.0 | assumed | assumed | Gas generator deceleration time constant, lit |
| `HELI_N1_TAU_DN_UNLIT` | `3.0` |  | double | s | 0.1 .. 20.0 | assumed | assumed | Gas generator run-down time constant, unlit |
| `HELI_TOT_BASE` | `300.0` |  | double | deg C | 100.0 .. 600.0 | assumed | assumed | Corrected turbine outlet temperature at zero fuel demand of the map TOT = a + b wc sqrt(100 / N1c) |
| `HELI_TOT_GAIN` | `600.0` |  | double | deg C | 100.0 .. 1200.0 | assumed | assumed | Corrected turbine outlet temperature per unit of corrected fuel flow at 100 % N1 |
| `HELI_TOT_HI_N1` | `88.1` |  | double | % | 70.0 .. 100.0 | analysis: fit to UK.TC.R.00064 III.5.3.1 (N1 and TOT limits of each rating) and EASA E.029 IV.2.1 | reviewed | Corrected N1 above which the TOT rises steeply toward the rating limits |
| `HELI_TOT_HI_K` | `0.713` |  | double | deg C/%^2 | 0.0 .. 5.0 | analysis: fit to UK.TC.R.00064 III.5.3.1 | reviewed | Quadratic TOT rise above HELI_TOT_HI_N1 |
| `HELI_TOT_N1C_MIN` | `15.0` |  | double | % | 1.0 .. 30.0 | design: numerical guard | imported | Smallest corrected N1 in the temperature map (no division by a stopped gas generator) |
| `HELI_TOT_HOTSTART` | `600.0` |  | double | deg C | 100.0 .. 1000.0 | assumed: enough to pass the start limit of the flight software | assumed | Extra turbine outlet temperature of an injected hot start below ground idle |
| `HELI_TOT_TAU_LIT` | `1.2` |  | double | s | 0.1 .. 10.0 | assumed | assumed | Turbine outlet temperature lag, lit |
| `HELI_TOT_TAU_COOL` | `6.0` |  | double | s | 1.0 .. 60.0 | assumed | assumed | Turbine outlet temperature cooling time constant, unlit |
| `HELI_OIL_P100` | `4.5` |  | double | bar | 1.0 .. 10.0 | assumed | assumed | Engine oil pressure at 100 % N1 (proportional to N1) |
| `HELI_ACT_RATE` | `2.0` |  | double | 1/s | 0.5 .. 10.0 | assumed: full travel in 1 s | assumed | Servo rate limit with both hydraulic systems (full travel is 2) |
| `HELI_ACT_TAU` | `0.025` |  | double | s | 0.005 .. 0.2 | assumed: servo bandwidth of about 6 Hz | assumed | Servo time constant |
| `HELI_HYD_NOMINAL` | `207.0` |  | double | bar | 100.0 .. 350.0 | assumed: 3000 psi class system | assumed | Hydraulic pressure delivered by the gearbox pumps at speed |
| `HELI_PUMP_NR0` | `30.0` |  | double | % | 0.0 .. 60.0 | assumed | assumed | Rotor speed at which the gearbox pumps start to build pressure |
| `HELI_PUMP_NR_SPAN` | `30.0` |  | double | % | 5.0 .. 60.0 | assumed | assumed | Rotor speed band over which the pump pressure rises to nominal (nominal from 60 % NR) |
| `HELI_AUX_PUMP_BAR` | `180.0` |  | double | bar | 100.0 .. 250.0 | assumed | assumed | Pressure the electric auxiliary pump holds system 1 at (IBIT, rigging) |
| `HELI_HYD_TAU` | `0.3` |  | double | s | 0.05 .. 2.0 | assumed | assumed | Hydraulic pressure time constant |
| `HELI_HYD_MIN_BAR` | `100.0` |  | double | bar | 20.0 .. 200.0 | assumed | assumed | Pressure above which a hydraulic system powers its half of the servos |
| `HELI_HYD_SHARE` | `0.5` |  | double | - | 0.5 .. 0.5 | definition: tandem ram, one half on each system | imported | Share of the servo rate of one hydraulic system (two systems give the full rate) |
| `HELI_ACT_RATE_ONE_SYS` | `0.6` |  | double | - | 0.5 .. 1.0 | assumed | assumed | Servo rate factor with one hydraulic system (a tandem ram moves faster than half rate on one system: the other half bypasses) |
| `HELI_ACT_SLOW_RATE` | `0.15` |  | double | 1/s | 0.01 .. 1.0 | design: fault injection | imported | Rate limit of a servo with the injected "slow" fault |
| `HELI_SKID_K` | `100000.0` |  | double | N/m | 10000.0 .. 1000000.0 | assumed | assumed | Skid contact stiffness per contact point |
| `HELI_SKID_C` | `8000.0` |  | double | N s/m | 0.0 .. 50000.0 | assumed | assumed | Skid contact damping per contact point |
| `HELI_SKID_MU` | `0.6` |  | double | - | 0.1 .. 1.0 | assumed: steel skid shoe on concrete or grass | assumed | Skid friction coefficient (sliding) |
| `HELI_SKID_CT` | `20000.0` |  | double | N s/m | 1000.0 .. 100000.0 | assumed | assumed | Skid friction slope at low sliding speed |
| `HELI_SKID_VT_MIN` | `1e-6` | 1e-06 | double | m/s | 1e-9 .. 1e-3 | design: numerical guard | imported | Sliding speed below which a skid on flat ground has no friction direction |
| `HELI_FRICTION_EPS` | `1e-9` | 1e-09 | double | N | 1e-12 .. 1e-6 | design: numerical guard | imported | Friction force below which a skid on terrain is not scaled to the friction limit |
| `HELI_WOW_N` | `1000.0` |  | double | N | 100.0 .. 10000.0 | assumed: a few per cent of the weight | assumed | Skid normal force above which the skids are loaded (weight on wheels) |
| `HELI_TURB_SIGMA` | `2.5` |  | double | m/s | 0.0 .. 10.0 | assumed | assumed | Horizontal turbulence standard deviation at intensity 1 |
| `HELI_TURB_TAU_H` | `3.0` |  | double | s | 0.1 .. 20.0 | assumed | assumed | Correlation time of the horizontal turbulence |
| `HELI_TURB_TAU_V` | `1.5` |  | double | s | 0.1 .. 20.0 | assumed | assumed | Correlation time of the vertical turbulence |
| `HELI_TURB_V_RATIO` | `0.5` |  | double | - | 0.1 .. 1.0 | assumed: vertical turbulence is weaker near the ground | assumed | Vertical turbulence standard deviation as a fraction of the horizontal one |
| `HELI_QS_ITER` | `60` |  | int | count | 10 .. 1000 | design: numerical method | imported | Iterations of inflow and flapping towards their steady values in each trim evaluation |
| `HELI_QS_RELAX` | `0.5` |  | double | - | 0.1 .. 1.0 | design: numerical method | imported | Relaxation of the inflow towards its target in each of those iterations |
| `HELI_TRIM_ITER` | `40` |  | int | count | 5 .. 200 | design: numerical method | imported | Newton iterations of the trim |
| `HELI_TRIM_DX` | `1e-4` | 0.0001 | double | - | 1e-7 .. 1e-2 | design: numerical method | imported | Perturbation of each trim variable for the numerical Jacobian |
| `HELI_TRIM_STEP_MAX` | `0.1` |  | double | - | 0.01 .. 1.0 | design: numerical method | imported | Largest change of a trim variable in one Newton iteration |
| `HELI_TRIM_TOL` | `0.05` |  | double | m/s^2 | 0.001 .. 1.0 | design: numerical method | imported | Largest residual (acceleration, or scaled angular acceleration) of a successful trim |
| `HELI_TRIM_M_SCALE` | `10.0` |  | double | m | 1.0 .. 100.0 | design: numerical method | imported | Weight of the angular-acceleration residuals against the linear ones in the trim |
| `HELI_TRIM_PIVOT_MIN` | `1e-12` |  | double | - | 1e-15 .. 1e-6 | design: numerical method | imported | Smallest pivot of the trim Jacobian (singular below) |
| `HELI_TRIM_COLL0` | `0.52` |  | double | - | 0.0 .. 1.0 | analysis: trim table | imported | First guess of the collective (hover trim, control-law-design.md 8.11) |
| `HELI_TRIM_FWD_V` | `10.0` |  | double | m/s | 1.0 .. 30.0 | design: numerical method | imported | Ground speed above which the trim starts from the forward-flight guess |
| `HELI_TRIM_COLL0_FWD` | `0.45` |  | double | - | 0.0 .. 1.0 | analysis: trim table | imported | First guess of the collective in forward flight |
| `HELI_TRIM_LON0_FWD` | `0.2` |  | double | - | -1.0 .. 1.0 | analysis: trim table | imported | First guess of the longitudinal cyclic in forward flight |
| `HELI_TRIM_THETA0_FWD` | `(-0.05)` |  | double | rad | -0.5 .. 0.5 | analysis: trim table | imported | First guess of the pitch attitude in forward flight |
| `HELI_COS_THETA_MIN` | `0.05` |  | double | - | 0.001 .. 0.2 | design: numerical guard | imported | Smallest \|cos theta\| in the Euler-angle kinematics (no division by zero at 90 deg pitch) |
| `HELI_HOVER_HEIGHT` | `30.0` |  | double | m | 5.0 .. 300.0 | design | imported | Height of the hover reset |
| `HELI_CRUISE_HEIGHT` | `300.0` |  | double | m | 50.0 .. 3000.0 | design | imported | Height of the cruise reset |
| `HELI_CRUISE_SPEED` | `40.0` |  | double | m/s | 10.0 .. 80.0 | design | imported | Speed of the cruise reset (about the speed of least power, trim table) |
| `HELI_START_GS_MAX` | `10.0` |  | double | m/s | 0.0 .. 30.0 | design | imported | Start speeds up to this are ground speeds (the flight control system holds ground speed there); above it they are airspeeds along the heading |
| `HELI_GROUND_COLL` | `0.05` |  | double | - | 0.0 .. 0.3 | design | imported | Collective servo setting on the ground (flat pitch) |
| `HELI_GROUND_PED` | `0.3` |  | double | - | -1.0 .. 1.0 | design | imported | Pedal servo setting on the ground (about the anti-torque of flat pitch) |
| `HELI_RNG_SEED` | `0x2545F491u` | 625341585 | unsigned | - | 1 .. 4294967295 | design | imported | Seed of the turbulence generator (any value except 0) |
| `HELI_CRASH_VZ` | `3.5` |  | double | m/s | 1.0 .. 10.0 | assumed: of the order of the limit drop of CS 27.725 (skid gear energy absorption) | assumed | Touchdown sink rate above which the landing is a crash |
| `HELI_CRASH_GS` | `15.0` |  | double | m/s | 5.0 .. 30.0 | assumed | assumed | Touchdown ground speed above which the landing is a crash |
| `HELI_CRASH_ATT_DEG` | `20.0` |  | double | deg | 5.0 .. 45.0 | assumed | assumed | Bank or pitch at touchdown above which the landing is a crash |
| `HELI_ROLLOVER_DEG` | `18.0` |  | double | deg | 5.0 .. 45.0 | assumed: static rollover angle of a skid helicopter is about 30 deg; dynamic rollover happens earlier | assumed | Bank on the ground above which the aircraft rolls over (dynamic rollover) |
| `HELI_ROTOR_CLEAR` | `0.3` |  | double | m | 0.0 .. 2.0 | design | imported | Rotor tip clearance above the ground below which the main rotor strikes |
| `HELI_CRASH_NR_MIN` | `10.0` |  | double | % | 0.0 .. 50.0 | design | imported | Rotor speed above which a tip touching the ground is a rotor strike |
| `HELI_CRASH_SINK` | `0.5` |  | double | m | 0.1 .. 2.0 | design | imported | Depth of the reference point below the ground that is a ground impact |
| `HELI_VMAX_STRUCT` | `95.0` |  | double | m/s | 60.0 .. 150.0 | assumed | assumed | True airspeed above which the structure fails (well above the VNE of the class, about 80 m/s) |
| `HELI_NZ_MAX` | `3.5` |  | double | g | 2.0 .. 6.0 | standard: CS 27.337 | imported | Airborne load factor above which the aircraft is overstressed |
| `HELI_NZ_MIN` | `(-1.0)` |  | double | g | -3.0 .. 0.0 | standard: CS 27.337 | imported | Airborne load factor below which the aircraft is overstressed |
| `HELI_NR_OVERSPEED` | `125.0` |  | double | % | 105.0 .. 150.0 | assumed | assumed | Rotor speed above which the rotor fails (overspeed) |

### params/sim_ig.ini

Header `sim/ig_params.h`; domain simulator; 311 parameters. Parameters of the image generator link (sim/ig_host.c, sim/ig_geo.c): network, rates, identifiers of the parts and components defined in docs/icd/cigi-ig.md, the geometry that turns the model's state into part angles, and the weather mapping. Units in the names or comments. Test equipment: not airborne software.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `IG_PI` | `3.14159265358979323846` | 3.141593 | double | - | any | definition: pi | reviewed | (Units and mathematics) |
| `IG_DEG_PER_RAD` | `(180.0 / IG_PI)` | 57.29578 | double | deg/rad | any | definition: 180 / pi degrees per radian | reviewed | (Units and mathematics) |
| `IG_RAD_PER_DEG` | `(IG_PI / 180.0)` | 0.01745329 | double | rad/deg | any | definition: pi / 180 radians per degree | reviewed | (Units and mathematics) |
| `IG_TWO_PI` | `(2.0 * IG_PI)` | 6.283185 | double | rad | any | definition: 2 pi, a full turn in radians | reviewed | (Units and mathematics) |
| `IG_FULL_CIRCLE_DEG` | `360.0` |  | double | deg | any | definition: a full turn | reviewed | (Units and mathematics) |
| `IG_HALF_CIRCLE_DEG` | `180.0` |  | double | deg | any | definition: half a turn | reviewed | (Units and mathematics) |
| `IG_LON_WRAP_OFFSET_DEG` | `540.0` |  | double | deg | any | definition: 360 + 180, so ((lon + 540) % 360) - 180 is in -180..180 | reviewed | geo.js: ((lon + 540) % 360) - 180 |
| `IG_S_PER_US` | `1.0e-6` | 1e-06 | double | s/us | any | definition: 1 us = 10^-6 s | reviewed | (Units and mathematics) |
| `IG_US_PER_MS` | `1000uLL` |  | unsigned long long | us/ms | 1000 .. 1000 | definition | reviewed | Microseconds per millisecond (the start of the simulation time in the IG Control timestamp) |
| `IG_MS_PER_S` | `1000.0` |  | double | ms/s | any | definition: 1 s = 1000 ms | reviewed | (Units and mathematics) |
| `IG_PERCENT` | `100.0` |  | double | - | any | definition: 100 % per unit | reviewed | (Units and mathematics) |
| `IG_HALF` | `0.5` |  | double | - | any | definition: one half | reviewed | (Units and mathematics) |
| `IG_G_MPS2` | `9.80665` |  | double | m/s^2 | any | standard: standard acceleration of gravity, 3rd CGPM (1901) | reviewed | (Units and mathematics) |
| `IG_WGS84_A_M` | `6378137.0` |  | double | m | any | standard: NIMA TR8350.2, WGS 84 semi-major axis 6378137 m | reviewed | (Geodesy) |
| `IG_WGS84_F` | `(1.0 / 298.257223563)` | 0.003352811 | double | - | any | standard: NIMA TR8350.2, WGS 84 flattening 1 / 298.257223563 | reviewed | (Geodesy) |
| `IG_WGS84_E2` | `(IG_WGS84_F * (2.0 - IG_WGS84_F))` | 0.00669438 | double | - | any | definition: first eccentricity squared f (2 - f) of the WGS 84 ellipsoid | reviewed | First eccentricity squared |
| `IG_GEO_TINY_ANGLE_RAD` | `1.0e-12` | 1e-12 | double | rad | any | assumed | assumed | Below this the point is the origin |
| `IG_GEO_TINY_DIST_M` | `1.0e-6` | 1e-06 | double | ? | any | assumed | assumed | Below this the point is the origin |
| `IG_GEO_CONVERGENCE_STEP_M` | `100.0` |  | double | ? | any | assumed | assumed | Step north used to find the grid convergence |
| `IG_DEFAULT_ORIGIN_LAT_DEG` | `52.0` |  | double | deg | any | assumed | assumed | geo.js DEFAULT_ORIGIN |
| `IG_DEFAULT_ORIGIN_LON_DEG` | `5.0` |  | double | deg | any | assumed | assumed | (Geodesy) |
| `IG_DEFAULT_ORIGIN_ELEV_M` | `0.0` |  | double | ? | any | assumed | assumed | (Geodesy) |
| `IG_LAT_LIMIT_DEG` | `90.0` |  | double | deg | any | definition: latitude of the poles | reviewed | (Geodesy) |
| `IG_ELEV_MIN_M` | `(-500.0)` |  | double | ? | any | assumed | assumed | (Geodesy) |
| `IG_ELEV_MAX_M` | `9000.0` |  | double | ? | any | assumed | assumed | (Geodesy) |
| `IG_PORT_MAX` | `65535L` |  | long | - | (type) | standard: RFC 768, 16-bit UDP port number | reviewed | (Network) |
| `IG_DECIMAL` | `10` |  | int | - | (type) | definition: decimal number base | reviewed | Number base of ports in the command text |
| `IG_MSG_MAX_BYTES` | `1400u` |  | unsigned | bytes | (type) | icd: cigi-ig.md Transport (largest message 1400 bytes; below the 1472-byte UDP payload of a 1500-byte Ethernet frame) | reviewed | Largest message: one Ethernet frame less IP and UDP headers |
| `IG_RX_BUF_BYTES` | `2048u` |  | unsigned | bytes | (type) | assumed | assumed | Receive buffer |
| `IG_RX_MAX_PER_POLL` | `64u` |  | unsigned | ? | (type) | assumed | assumed | Messages read per poll at most |
| `IG_ADDR_TEXT_MAX` | `96u` |  | unsigned | ? | (type) | assumed | assumed | "host:port" text |
| `IG_HOST_TEXT_MAX` | `80u` |  | unsigned | - | (type) | assumed | assumed | Host name or address |
| `IG_WINSOCK_MAJOR` | `2u` |  | unsigned | - | (type) | standard: Windows Sockets 2.2 (WSAStartup version 2.2) | reviewed | Winsock version requested |
| `IG_WINSOCK_MINOR` | `2u` |  | unsigned | - | (type) | standard: Windows Sockets 2.2 (WSAStartup version 2.2) | reviewed | (Network) |
| `IG_REPORT_EVERY` | `600u` |  | unsigned | ? | (type) | assumed | assumed | Repeated link failures: event for the first and then every 600th |
| `IG_FRAME_HZ` | `60.0` |  | double | Hz | any | icd: cigi-ig.md Timing (one message per frame at 60 Hz) | reviewed | Entity, rates and articulated parts every frame |
| `IG_COMPONENT_EVERY` | `6u` |  | unsigned | frames | (type) | icd: cigi-ig.md Timing (Component Control at f % 6 == 1, 10 Hz) | reviewed | Components (lights, engines, rotor, system, view mode): 10 Hz |
| `IG_COMPONENT_PHASE` | `1u` |  | unsigned | frames | (type) | icd: cigi-ig.md Timing (Component Control at f % 6 == 1, 10 Hz) | reviewed | (Rates) |
| `IG_HOT_EVERY` | `2u` |  | unsigned | frames | 1 .. 8 | icd: cigi-ig.md Timing (HAT/HOT Request at f % 2 == 0, 30 Hz) | reviewed | HOT requests: 30 Hz |
| `IG_HOT_PHASE` | `0u` |  | unsigned | frames | 0 .. 7 | icd: cigi-ig.md Timing (HAT/HOT Request at f % 2 == 0, 30 Hz) | reviewed | (Rates) |
| `IG_ENV_EVERY` | `60u` |  | unsigned | frames | (type) | icd: cigi-ig.md Timing (Celestial Sphere, Atmosphere, Weather at f % 60 == 2, 1 Hz) | reviewed | Celestial, atmosphere, weather: 1 Hz |
| `IG_ENV_PHASE` | `2u` |  | unsigned | frames | (type) | icd: cigi-ig.md Timing (Celestial Sphere, Atmosphere, Weather at f % 60 == 2, 1 Hz) | reviewed | (Rates) |
| `IG_VIEW_EVERY` | `60u` |  | unsigned | frames | (type) | icd: cigi-ig.md Timing (View Definition and View Control at f % 60 == 3, 1 Hz) | reviewed | View definition and control: 1 Hz |
| `IG_VIEW_PHASE` | `3u` |  | unsigned | frames | (type) | icd: cigi-ig.md Timing (View Definition and View Control at f % 60 == 3, 1 Hz) | reviewed | (Rates) |
| `IG_WEB_EVERY` | `60u` |  | unsigned | ? | (type) | assumed | assumed | System web server component (the simulator's HTTP port): 1 Hz |
| `IG_WEB_PHASE` | `5u` |  | unsigned | ? | (type) | assumed | assumed | (Rates) |
| `IG_LINK_TIMEOUT_S` | `1.0` |  | double | s | any | icd: cigi-ig.md Timing (connected while a Start of Frame arrived within the last 1.0 s) | reviewed | No Start of Frame for this long: IG disconnected |
| `IG_FPS_WINDOW_S` | `1.0` |  | double | ? | any | assumed | assumed | IG frame-rate averaging window |
| `IG_TX_HISTORY` | `64u` |  | unsigned | ? | (type) | assumed | assumed | Send times kept for the round-trip latency |
| `IG_HOT_STALE_S` | `2.0` |  | double | ? | any | assumed | assumed | A HOT answer older than this is no longer used |
| `IG_OWNSHIP_ID` | `0u` |  | unsigned | - | (type) | icd: cigi-ig.md Entity Control (Entity ID 0) | reviewed | (Identifiers) |
| `IG_OWNSHIP_TYPE` | `135u` |  | unsigned | - | (type) | icd: Identifiers (docs/icd/cigi-ig.md) | imported | Entity type of the light twin in the IG's model table |
| `IG_VIEW_ID` | `0u` |  | unsigned | - | (type) | icd: cigi-ig.md View Definition (view 0, group 0) | reviewed | (Identifiers) |
| `IG_VIEW_GROUP` | `0u` |  | unsigned | - | (type) | icd: cigi-ig.md View Definition (view 0, group 0) | reviewed | (Identifiers) |
| `IG_DATABASE` | `0` |  | int | - | (type) | icd: cigi-ig.md IG Control (Database Number 0) | reviewed | Global (round-earth) database: no load requests |
| `IG_PART_MR_HUB` | `1u` |  | unsigned | deg | (type) | icd: Identifiers (docs/icd/cigi-ig.md) | imported | Yaw = rotor azimuth (blade 1 over the tail = 0) |
| `IG_PART_MR_BLADE1` | `2u` |  | unsigned | deg | (type) | icd: Identifiers (docs/icd/cigi-ig.md) | imported | Blades 1..4: roll = pitch, pitch = flap, yaw = lead-lag |
| `IG_PART_SWASHPLATE` | `6u` |  | unsigned | deg | (type) | icd: Identifiers (docs/icd/cigi-ig.md) | imported | z = -rise (m), roll = right side down, pitch = front up |
| `IG_PART_SERVO_FWD` | `7u` |  | unsigned | m | (type) | icd: Identifiers (docs/icd/cigi-ig.md) | imported | Servo rams fwd, left, right, tail: x = extension |
| `IG_PART_TR_HUB` | `11u` |  | unsigned | deg | (type) | icd: Identifiers (docs/icd/cigi-ig.md) | imported | Yaw = fan azimuth |
| `IG_PART_TR_BLADES` | `12u` |  | unsigned | deg | (type) | icd: Identifiers (docs/icd/cigi-ig.md) | imported | Roll = fan blade pitch |
| `IG_PART_CYCLIC` | `13u` |  | unsigned | deg | (type) | definition | imported | Pitch = stick forward, roll = stick right |
| `IG_PART_COLLECTIVE` | `14u` |  | unsigned | deg | (type) | definition | imported | Pitch = lever up |
| `IG_PART_PEDALS` | `15u` |  | unsigned | m | (type) | icd: Identifiers (docs/icd/cigi-ig.md) | imported | x = right pedal forward |
| `IG_PART_SKIDS` | `16u` |  | unsigned | m | (type) | icd: Identifiers (docs/icd/cigi-ig.md) | imported | z = gear travel relative to the fuselage (down positive) |
| `IG_PART_SEARCHLIGHT` | `17u` |  | unsigned | deg | (type) | icd: Identifiers (docs/icd/cigi-ig.md) | imported | Yaw = pan right, pitch = tilt up |
| `IG_COMP_NAV_LIGHTS` | `1u` |  | unsigned | - | (type) | icd: cigi-ig.md Component Control (Entity component 1, navigation lights) | reviewed | Components of the ownship |
| `IG_COMP_STROBE` | `2u` |  | unsigned | - | (type) | icd: cigi-ig.md Component Control (Entity component 2, anti-collision strobes) | reviewed | Components of the ownship |
| `IG_COMP_LANDING_LIGHT` | `3u` |  | unsigned | - | (type) | icd: cigi-ig.md Component Control (Entity component 3, landing light) | reviewed | Components of the ownship |
| `IG_COMP_SEARCHLIGHT` | `4u` |  | unsigned | - | (type) | icd: cigi-ig.md Component Control (Entity component 4, searchlight) | reviewed | Components of the ownship |
| `IG_COMP_ENGINE1` | `5u` |  | unsigned | - | (type) | icd: cigi-ig.md Component Control (Entity components 5, 6, engines 1 and 2) | reviewed | Engine 2 is IG_COMP_ENGINE1 + 1 |
| `IG_COMP_ROTOR` | `7u` |  | unsigned | - | (type) | icd: cigi-ig.md Component Control (Entity component 7, main rotor) | reviewed | (Identifiers) |
| `IG_COMP_SYS_ORIGIN` | `1u` |  | unsigned | - | (type) | icd: cigi-ig.md Component Control (System component 1, geodetic origin) | reviewed | Components of the system (class System) and of the view |
| `IG_COMP_SYS_STATE` | `2u` |  | unsigned | - | (type) | icd: Identifiers (docs/icd/cigi-ig.md) | imported | Components of the system (class System) and of the view |
| `IG_COMP_SYS_WEB` | `3u` |  | unsigned | - | (type) | icd: Identifiers (docs/icd/cigi-ig.md) | assumed | System component: the simulator's web server (State 1, Component Data 1 = its HTTP port), so the IG finds the display pages |
| `IG_COMP_VIEW_MODE` | `1u` |  | unsigned | - | (type) | icd: Identifiers (docs/icd/cigi-ig.md) | imported | Components of the system (class System) and of the view |
| `IG_COMP_VIEW_GLANCE` | `2u` |  | unsigned | - | (type) | icd: Identifiers (docs/icd/cigi-ig.md) | assumed | View component: the cockpit view's glance at the panel (Component Data 1 = the glance presses, 2-6 = the glance look) |
| `IG_WORD_A` | `0u` |  | unsigned | - | (type) | icd: Identifiers (docs/icd/cigi-ig.md) | imported | Component Data 1 |
| `IG_WORD_B` | `1u` |  | unsigned | - | (type) | icd: cigi-ig.md Component Control (data words 1 to 6, at indices 0 to 5) | reviewed | (Identifiers) |
| `IG_WORD_C` | `2u` |  | unsigned | - | (type) | icd: cigi-ig.md Component Control (data words 1 to 6, at indices 0 to 5) | reviewed | (Identifiers) |
| `IG_WORD_D` | `3u` |  | unsigned | - | (type) | icd: cigi-ig.md Component Control (data words 1 to 6, at indices 0 to 5) | reviewed | (Identifiers) |
| `IG_WORD_E` | `4u` |  | unsigned | - | (type) | icd: cigi-ig.md Component Control (data words 1 to 6, at indices 0 to 5) | reviewed | (Identifiers) |
| `IG_WORD_F` | `5u` |  | unsigned | - | (type) | icd: cigi-ig.md Component Control (data words 1 to 6, at indices 0 to 5) | reviewed | (Identifiers) |
| `IG_ACT_FWD` | `0u` |  | unsigned | - | (type) | definition: order of the servos in the model (forward, left, right, tail) | reviewed | Servo order in the model |
| `IG_ACT_LEFT` | `1u` |  | unsigned | - | (type) | definition: order of the servos in the model (forward, left, right, tail) | reviewed | Servo order in the model |
| `IG_ACT_RIGHT` | `2u` |  | unsigned | - | (type) | definition: order of the servos in the model (forward, left, right, tail) | reviewed | Servo order in the model |
| `IG_ACT_TAIL` | `3u` |  | unsigned | - | (type) | definition: order of the servos in the model (forward, left, right, tail) | reviewed | Servo order in the model |
| `IG_ALPHA_OPAQUE` | `255u` |  | unsigned | - | (type) | icd: cigi-ig.md Entity Control (Alpha 255) | reviewed | Entity alpha |
| `IG_COS_MIN` | `1.0e-3` | 0.001 | double | ? | any | assumed | assumed | Euler rates: cos(pitch) kept above this |
| `IG_NUM_TEXT_MAX` | `32u` |  | unsigned | - | (type) | icd: Identifiers (docs/icd/cigi-ig.md) | imported | One number in the status text |
| `IG_HOT_ID_OWNSHIP` | `0u` |  | unsigned | - | (type) | icd: Identifiers (docs/icd/cigi-ig.md) | imported | HOT requests |
| `IG_HOT_QUERIES` | `8u` |  | unsigned | count | (type) | icd: cigi-ig.md HAT/HOT Request (identifiers 1..8 for the point queries) | reviewed | Point queries kept ("hot &lt;n> &lt;e>"); identifiers 1..8 |
| `IG_MR_BLADES` | `4u` |  | unsigned | ? | (type) | assumed | assumed | (Rotor and drive geometry) |
| `IG_OMEGA_NOMINAL_RAD_S` | `41.5` |  | double | ? | any | assumed | assumed | 100 % rotor speed |
| `IG_TR_GEAR_RATIO` | `9.07` |  | double | - | any | assumed | assumed | Fenestron to main rotor speed: the one value of the simulator, the ground station (visual_config.js TR_RATIO), the Unreal IG (AzosIG.h TrGearRatio) and the mock IG (tools/mock_cigi_ig.py TR_GEAR); tools/check_rules.py --check keeps them equal |
| `IG_NR_TURNING_PCT` | `5.0` |  | double | % | any | icd: cigi-ig.md Component Control (main rotor state 1 when Nr > 5 %) | reviewed | Rotor component "turning" above this rotor speed |
| `IG_CONING_AT_1G_DEG` | `2.5` |  | double | deg | any | assumed | assumed | Coning with thrust = weight at 100 % |
| `IG_CONING_MIN_DEG` | `(-2.0)` |  | double | deg | any | assumed | assumed | (Rotor and drive geometry) |
| `IG_CONING_MAX_DEG` | `8.0` |  | double | deg | any | assumed | assumed | (Rotor and drive geometry) |
| `IG_DROOP_DEG` | `1.5` |  | double | deg | any | assumed | assumed | Static droop of a stopped blade |
| `IG_LAG_AT_MCP_DEG` | `1.2` |  | double | deg | any | assumed | assumed | Blade lag behind the hub at maximum continuous power |
| `IG_MCP_W` | `HELI_P_MCP` | 432000.0 | double | W | HELI_P_MCP .. HELI_P_MCP | analysis: equal to HELI_P_MCP by construction | reviewed | Maximum continuous power of one engine, the scale of the blade lead-lag animation |
| `IG_MASS_KG` | `2700.0` |  | double | kg | any | assumed | assumed | Mass of the model |
| `IG_SERVO_STROKE_M` | `0.045` |  | double | ? | any | assumed | assumed | Main servo extension at command +1 |
| `IG_TAIL_SERVO_STROKE_M` | `0.030` | 0.03 | double | ? | any | assumed | assumed | Tail servo extension at command +1 |
| `IG_SWASH_FWD_ARM_M` | `0.25` |  | double | ? | any | assumed | assumed | Forward servo ahead of the mast |
| `IG_SWASH_AFT_ARM_M` | `0.125` |  | double | ? | any | assumed | assumed | Left and right servos behind the mast |
| `IG_SWASH_SIDE_ARM_M` | `0.2165` |  | double | ? | any | assumed | assumed | Left and right servos either side of the centre line |
| `IG_CYCLIC_TRAVEL_DEG` | `12.0` |  | double | deg | any | assumed | assumed | Stick angle at full deflection |
| `IG_COLLECTIVE_TRAVEL_DEG` | `20.0` |  | double | deg | any | assumed | assumed | Lever angle from bottom to top |
| `IG_PEDAL_TRAVEL_M` | `0.08` |  | double | ? | any | assumed | assumed | Pedal travel at full deflection |
| `IG_SKID_STIFFNESS_N_PER_M` | `400000.0` |  | double | ? | any | assumed | assumed | Four contact points of 100 kN/m |
| `IG_SKID_TRAVEL_MAX_M` | `0.15` |  | double | ? | any | assumed | assumed | (Rotor and drive geometry) |
| `IG_EYE_X_M` | `1.42` |  | double | m | any | design: heli-model.md (Eye point and glass) and cigi-ig.md View Control (eye at x 1.42 m) | reviewed | Pilot's design eye (right-hand seat) ahead of the reference point |
| `IG_EYE_Y_M` | `0.38` |  | double | m | any | design: heli-model.md (Eye point and glass) and cigi-ig.md View Control (y 0.38 m) | reviewed | Pilot's eye right of the centre line (right-hand seat) |
| `IG_EYE_Z_M` | `(-0.18)` |  | double | m | any | design: heli-model.md (Eye point and glass) and cigi-ig.md View Control (z -0.18 m) | reviewed | Pilot's eye above the reference point (body z is down) |
| `IG_FOV_DEFAULT_DEG` | `96.01` |  | double | deg | any | icd: cigi-ig.md View Definition (FOV 96.01 deg by default, ig fov 20..150) | reviewed | Horizontal field of view: the cockpit view's resting look |
| `IG_VIEW_YAW_DEG` | `0.0` |  | double | deg | -180.0 .. 180.0 | design: docs/design/heli-model.md (Eye point and glass) | assumed | Cockpit view's resting look: yaw right of the nose (View Control) |
| `IG_VIEW_PITCH_DEG` | `(-12.0)` |  | double | deg | -90.0 .. 90.0 | design: docs/design/heli-model.md (Eye point and glass) | assumed | Cockpit view's resting look: pitch above the aircraft's nose (View Control) |
| `IG_GLANCE_YAW_DEG` | `(-15.0)` |  | double | deg | -180.0 .. 180.0 | design: docs/design/heli-model.md (Eye point and glass) | assumed | Glance at the panel: yaw right of the nose (15 deg left, toward the panel centre) |
| `IG_GLANCE_PITCH_DEG` | `(-24.0)` |  | double | deg | -90.0 .. 90.0 | design: docs/design/heli-model.md (Eye point and glass) | assumed | Glance at the panel: pitch above the nose (all five displays in view) |
| `IG_GLANCE_FOV_DEG` | `96.01` |  | double | deg | 1.0 .. 170.0 | design: docs/design/heli-model.md (Eye point and glass) | assumed | Glance at the panel: horizontal field of view |
| `IG_GLANCE_TIME_S` | `0.6` |  | double | s | 0.0 .. 10.0 | design: docs/design/heli-model.md (Eye point and glass) | assumed | Glance at the panel: eased in and out over this time (smoothstep) |
| `IG_GLANCE_HOLD_S` | `0.35` |  | double | s | 0.0 .. 10.0 | design: docs/design/heli-model.md (Eye point and glass) | assumed | Glance key (the IG's P) held this long or longer: the glance ends on release |
| `IG_FOV_MIN_DEG` | `20.0` |  | double | deg | any | icd: cigi-ig.md View Definition (FOV 90 deg by default, ig fov 20..150) | reviewed | (Views) |
| `IG_FOV_MAX_DEG` | `150.0` |  | double | deg | any | icd: cigi-ig.md View Definition (FOV 90 deg by default, ig fov 20..150) | reviewed | (Views) |
| `IG_NEAR_M` | `0.05` |  | double | m | any | icd: cigi-ig.md View Definition (near 0.05 m, far 300 km) | reviewed | (Views) |
| `IG_FAR_M` | `300000.0` |  | double | m | any | icd: cigi-ig.md View Definition (near 0.05 m, far 300 km) | reviewed | (Views) |
| `IG_TOWER_N_M` | `(-250.0)` |  | double | ? | any | analysis: Default tower eye about the origin | assumed | Default tower eye about the origin |
| `IG_TOWER_E_M` | `180.0` |  | double | ? | any | assumed | assumed | (Views) |
| `IG_TOWER_HEIGHT_M` | `25.0` |  | double | ? | any | assumed | assumed | Above the origin's elevation |
| `IG_SEARCH_PAN_DEFAULT_DEG` | `0.0` |  | double | deg | any | assumed | assumed | (Views) |
| `IG_SEARCH_TILT_DEFAULT_DEG` | `(-20.0)` |  | double | deg | any | assumed | assumed | (Views) |
| `IG_SEARCH_PAN_LIMIT_DEG` | `120.0` |  | double | deg | any | assumed | assumed | (Views) |
| `IG_SEARCH_TILT_MIN_DEG` | `(-90.0)` |  | double | deg | any | assumed | assumed | (Views) |
| `IG_SEARCH_TILT_MAX_DEG` | `10.0` |  | double | deg | any | assumed | assumed | (Views) |
| `IG_LANDING_LIGHT_HEIGHT_M` | `150.0` |  | double | m | any | icd: cigi-ig.md Component Control (landing light below 150 m with Nr above 50 %) | reviewed | Landing light on below this height with the rotor turning |
| `IG_LANDING_LIGHT_NR_PCT` | `50.0` |  | double | % | any | icd: cigi-ig.md Component Control (landing light below 150 m with Nr above 50 %) | reviewed | (Lights) |
| `IG_QNH_HPA` | `1013.25` |  | double | hPa | any | icd: cigi-ig.md Atmosphere Control (Barometric Pressure 1013.25 hPa, the ISA sea-level pressure of ICAO Doc 7488) | reviewed | (Weather and time) |
| `IG_HUMIDITY_DRY_PCT` | `50.0` |  | double | % | any | assumed | assumed | Humidity with no rain and good visibility |
| `IG_HUMIDITY_WET_PCT` | `95.0` |  | double | % | any | assumed | assumed | Humidity in rain or fog |
| `IG_FOG_VIS_M` | `1000.0` |  | double | ? | any | assumed | assumed | Visibility below which the air counts as fog |
| `IG_CLOUD_THICK_MIN_M` | `300.0` |  | double | ? | any | assumed | assumed | Cloud layer thickness at no cover |
| `IG_CLOUD_THICK_PER_COVER_M` | `1500.0` |  | double | ? | any | assumed | assumed | ... plus this times the cover |
| `IG_CLOUD_TRANSITION_M` | `150.0` |  | double | ? | any | assumed | assumed | (Weather and time) |
| `IG_CLOUD_VIS_M` | `60.0` |  | double | ? | any | assumed | assumed | Visibility inside the cloud |
| `IG_COVER_OVERCAST` | `0.875` |  | double | - | any | definition: 7 oktas of 8 (WMO cloud amount in eighths) | reviewed | 7 oktas and more: stratus |
| `IG_COVER_BROKEN` | `0.5` |  | double | - | any | definition: 4 oktas of 8 (WMO cloud amount in eighths) | reviewed | 4 oktas and more: stratocumulus; less: cumulus |
| `IG_RAIN_HEAVY` | `0.7` |  | double | ? | any | assumed | assumed | Rain above this under broken cloud: cumulonimbus |
| `IG_HOURS_PER_DAY` | `24.0` |  | double | h/day | any | definition: 24 h per day | reviewed | (Weather and time) |
| `IG_MINUTES_PER_HOUR` | `60.0` |  | double | min/h | any | definition: 60 min per hour | reviewed | (Weather and time) |
| `IG_DEG_PER_HOUR` | `15.0` |  | double | deg/h | any | definition: 360 deg in 24 h of mean solar time | reviewed | Earth rotation: local mean solar time = UTC + lon / 15 |
| `IG_TM_YEAR_BASE` | `1900` |  | int | - | (type) | standard: ISO/IEC 9899 (C) struct tm, tm_year counts from 1900 | reviewed | struct tm years |
| `IG_TM_MONTH_BASE` | `1` |  | int | - | (type) | standard: ISO/IEC 9899 (C) struct tm, tm_mon counts from 0 | reviewed | struct tm months start at 0 |
| `IG_NOON_H` | `12` |  | int | ? | (type) | assumed | assumed | Hour used when normalising a date |
| `IG_YEAR_MIN` | `1900` |  | int | ? | (type) | assumed | assumed | (Weather and time) |
| `IG_YEAR_MAX` | `2200` |  | int | ? | (type) | assumed | assumed | (Weather and time) |
| `IG_MONTHS` | `12` |  | int | count | (type) | definition: 12 months per year | reviewed | (Weather and time) |
| `IG_DAYS_MAX` | `31` |  | int | count | (type) | definition: longest month, 31 days | reviewed | (Weather and time) |
| `IG_DATE_FIELDS` | `3` |  | int | count | (type) | definition: year, month and day of yyyy-mm-dd | reviewed | yyyy-mm-dd |
| `IG_CMD_MAX` | `256u` |  | unsigned | - | (type) | assumed | assumed | Command line copy |
| `IG_CMD_TOKENS` | `8u` |  | unsigned | ? | (type) | assumed | assumed | (Text) |
| `IG_STATUS_JSON_MAX` | `1536u` |  | unsigned | - | (type) | icd: Status object for the ground station | imported | Status object for the ground station |
| `IG_ARGS_SUB` | `2` |  | int | ? | (type) | assumed | assumed | "ig &lt;sub>", "hot" + 1 |
| `IG_ARGS_SUB1` | `3` |  | int | ? | (type) | assumed | assumed | "ig &lt;sub> &lt;a>" |
| `IG_ARGS_SUB2` | `4` |  | int | ? | (type) | assumed | assumed | "ig &lt;sub> &lt;a> &lt;b>", "hot &lt;n> &lt;e>" is IG_ARGS_SUB1 |
| `IG_ARGS_SUB3` | `5` |  | int | ? | (type) | assumed | assumed | "ig &lt;sub> &lt;a> &lt;b> &lt;c>" |
| `IG_TOK_A` | `2` |  | int | ? | (type) | assumed | assumed | Token of the first argument of "ig &lt;sub>" |
| `IG_TOK_B` | `3` |  | int | ? | (type) | assumed | assumed | (Text) |
| `IG_TOK_C` | `4` |  | int | ? | (type) | assumed | assumed | (Text) |
| `IG_TOK_HOT_N` | `1` |  | int | ? | (type) | assumed | assumed | "hot &lt;n> &lt;e>" |
| `IG_TOK_HOT_E` | `2` |  | int | ? | (type) | assumed | assumed | (Text) |
| `IG_NED_DOWN` | `2u` |  | unsigned | - | (type) | definition: index of the down component of a north-east-down vector | reviewed | Down component of a north-east-down vector |
| `IG_COMP_SYS_AURAL` | `4u` |  | unsigned | - | (type) | icd: docs/icd/cigi-ig.md (IG state event, components of the host) | assumed | System component: the aural alert to play (State: 0 none, 1 warning, 2 caution; Data 1 = alerts so far, 2 = message number, 3 = 1 while an unacknowledged warning repeats, 4 = 1 when the IG plays the alerts) |
| `IG_COMP_SYS_MENU` | `5u` |  | unsigned | - | (type) | icd: docs/icd/cigi-ig.md (IG state event, components of the host) | assumed | System component: the controller's presses for the IG menu (Data 1 = open or close, 2 = up, 3 = down, 4 = select, 5 = back, 6 = left in the low 16 bits and right in the high 16 bits) |
| `IG_COMP_SYS_AURAL_TEXT` | `6u` |  | unsigned | - | (type) | icd: docs/icd/cigi-ig.md (IG state event, components of the host) | assumed | System component: the text of the aural alert (Data 1 to 6: up to 24 ASCII characters, 4 a word, first character in the high byte) |
| `IG_COMP_VIEW_LOOK` | `3u` |  | unsigned | - | (type) | icd: docs/icd/cigi-ig.md (IG state event, components of the host) | assumed | View component: the controller's look (State 1 while turning; Data 1 = right stick x, 2 = right stick y, -1..1, 3 = full-deflection rate deg/s) |
| `IG_EVENT_STATE` | `1u` |  | unsigned | - | 0 .. 65535 | icd: docs/icd/cigi-ig.md (IG state event, components of the host) | assumed | Event Notification identifier of the IG state event (IG to host, in every IG message) |
| `IG_EVT_WORD_FLAGS` | `0u` |  | unsigned | - | 0 .. 2 | icd: docs/icd/cigi-ig.md (IG state event, components of the host) | assumed | IG state event: Event Data 1 holds the flags and the view |
| `IG_EVT_WORD_VOLUME` | `1u` |  | unsigned | - | 0 .. 2 | icd: docs/icd/cigi-ig.md (IG state event, components of the host) | assumed | IG state event: Event Data 2 holds the volume (float 0..1) |
| `IG_EVT_WORD_REQUEST` | `2u` |  | unsigned | - | 0 .. 2 | icd: docs/icd/cigi-ig.md (IG state event, components of the host) | assumed | IG state event: Event Data 3 holds the latest request (serial in the low 16 bits, code in bits 16..23) |
| `IG_EVT_MENU_OPEN` | `1u` |  | unsigned | - | (type) | icd: docs/icd/cigi-ig.md (IG state event, components of the host) | assumed | IG state flag: the menu is open |
| `IG_EVT_SOUND_ON` | `2u` |  | unsigned | - | (type) | icd: docs/icd/cigi-ig.md (IG state event, components of the host) | assumed | IG state flag: the IG plays sound (and the aural alerts) |
| `IG_EVT_MENU_AVAIL` | `4u` |  | unsigned | - | (type) | icd: docs/icd/cigi-ig.md (IG state event, components of the host) | assumed | IG state flag: the IG has a menu (OPTIONS opens it) |
| `IG_EVT_VIEW_SHIFT` | `8u` |  | unsigned | bits | 0 .. 31 | icd: docs/icd/cigi-ig.md (IG state event, components of the host) | assumed | IG state flags: the IG's view (0..4) in bits 8..11 |
| `IG_EVT_VIEW_MASK` | `15u` |  | unsigned | - | (type) | icd: docs/icd/cigi-ig.md (IG state event, components of the host) | assumed | IG state flags: mask of the view after the shift |
| `IG_MENU_KEYS` | `7u` |  | unsigned | count | 7 .. 7 | icd: docs/icd/cigi-ig.md (IG state event, components of the host) | assumed | Menu counters: open or close, up, down, select, back, left, right (the order of PAD_MENU_\*) |
| `IG_MENU_KEY_TOGGLE` | `0u` |  | unsigned | - | 0 .. 6 | icd: docs/icd/cigi-ig.md (IG state event, components of the host) | assumed | Menu counter of open or close (OPTIONS) |
| `IG_MENU_KEY_UP` | `1u` |  | unsigned | - | 0 .. 6 | icd: docs/icd/cigi-ig.md (IG state event, components of the host) | assumed | Menu counter of up (D-pad up) |
| `IG_MENU_KEY_DOWN` | `2u` |  | unsigned | - | 0 .. 6 | icd: docs/icd/cigi-ig.md (IG state event, components of the host) | assumed | Menu counter of down (D-pad down) |
| `IG_MENU_KEY_SELECT` | `3u` |  | unsigned | - | 0 .. 6 | icd: docs/icd/cigi-ig.md (IG state event, components of the host) | assumed | Menu counter of select (cross) |
| `IG_MENU_KEY_BACK` | `4u` |  | unsigned | - | 0 .. 6 | icd: docs/icd/cigi-ig.md (IG state event, components of the host) | assumed | Menu counter of back (circle) |
| `IG_MENU_KEY_LEFT` | `5u` |  | unsigned | - | 0 .. 6 | icd: docs/icd/cigi-ig.md (IG state event, components of the host) | assumed | Menu counter of left (D-pad left) |
| `IG_MENU_KEY_RIGHT` | `6u` |  | unsigned | - | 0 .. 6 | icd: docs/icd/cigi-ig.md (IG state event, components of the host) | assumed | Menu counter of right (D-pad right) |
| `IG_U16_MASK` | `65535u` |  | unsigned | - | (type) | definition | reviewed | Low 16 bits of a data word |
| `IG_U16_BITS` | `16u` |  | unsigned | bits | 0 .. 32 | definition | reviewed | Bits of a half word |
| `IG_U8_MASK` | `255u` |  | unsigned | - | (type) | definition | reviewed | Low 8 bits |
| `IG_CHARS_PER_WORD` | `4u` |  | unsigned | count | 4 .. 4 | definition | reviewed | ASCII characters in a component data word |
| `IG_BITS_PER_CHAR` | `8u` |  | unsigned | bits | 8 .. 8 | definition | reviewed | Bits of a character |
| `IG_AURAL_TEXT_MAX` | `25u` |  | unsigned | bytes | 1 .. 25 | icd: docs/icd/cigi-ig.md (IG state event, components of the host) | assumed | Aural alert text with its terminating zero (24 characters fit the six data words) |
| `IG_CMD_QUEUE` | `8u` |  | unsigned | count | 1 .. 64 | design | assumed | Commands the IG can have waiting for the simulator (ig_host_pop_command) |
| `IG_HOT_ASKS` | `16u` |  | unsigned | count | 16 .. 16 | standard: CIGI ICD version 3.3, HAT/HOT Response (Host Frame Number LSN, 4 bits) | reviewed | Ownship terrain requests kept to match their answers: one per value of the 4-bit Host Frame Number LSN of the HOT response |
| `IG_VIEW_ACK_MSGS` | `30u` |  | unsigned | count | 1 .. 600 | design | assumed | IG messages after a view command of the host in which an older view of the IG's is not followed (about 0.5 s at 60 Hz) |
| `IG_LOOK_RATE_DEG_S` | `90.0` |  | double | deg/s | 10.0 .. 360.0 | design | assumed | Camera turn rate of the controller's look at full right-stick deflection |
| `IG_GROUND_MSL_MIN_M` | `(-500.0)` |  | double | m | -1000.0 .. 0.0 | design | assumed | Lowest IG terrain answer used as the ground (below: no terrain, the last answer holds) |
| `IG_GROUND_MSL_MAX_M` | `9000.0` |  | double | m | 1000.0 .. 10000.0 | design | assumed | Highest IG terrain answer used as the ground |
| `IG_HOT_LEAD_MAX_S` | `0.2` |  | double | s | 0.0 .. 1.0 | design | assumed | Longest lead of the terrain request ahead of the aircraft (its velocity times the round trip and half the request period) |
| `IG_HULL_SEG_MAX` | `40u` |  | unsigned | count | 33 .. 255 | design | assumed | Collision detection segments of the hull at most (Segment ID is 8 bits) |
| `IG_HULL_SIDES_CABIN` | `6u` |  | unsigned | count | 3 .. 16 | design | assumed | Lines along the fuselage capsule, on its surface |
| `IG_HULL_SIDES_BOOM` | `4u` |  | unsigned | count | 3 .. 16 | design | assumed | Lines along the tail boom capsule, on its surface |
| `IG_HULL_SPOKES_MR` | `4u` |  | unsigned | count | 1 .. 16 | design | assumed | Diameters of the main rotor disc |
| `IG_HULL_RIM_MR` | `12u` |  | unsigned | count | 3 .. 32 | design | assumed | Chords round the edge of the main rotor disc |
| `IG_HULL_SPOKES_TR` | `2u` |  | unsigned | count | 1 .. 16 | design | assumed | Diameters of the tail rotor disc |
| `IG_MAT_TERRAIN` | `1u` |  | unsigned | - | 1 .. 1 | icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash screen) | assumed | Material Mask bit and Material Code of the terrain |
| `IG_MAT_BUILDING` | `2u` |  | unsigned | - | 2 .. 2 | icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash screen) | assumed | Material Mask bit and Material Code of a building |
| `IG_COLL_ARM_S` | `2.0` |  | double | s | 0.0 .. 60.0 | design | assumed | After a start, and after an IG connects, a contact with the scenery counts once the hull has been clear of it for this long |
| `IG_COLL_ARM_MOVE_M` | `3.0` |  | double | m | 0.0 .. 50.0 | design | assumed | After a start check that found the spot clear, a contact with the scenery counts as soon as the aircraft has moved this far from the checked spot |
| `IG_COLL_TERRAIN_S` | `0.3` |  | double | s | 0.0 .. 5.0 | design | assumed | A rotor contact with the terrain counts when it lasts this long |
| `IG_COLL_GAP_S` | `0.2` |  | double | s | 0.0 .. 5.0 | design | assumed | A terrain contact that stops for this long starts afresh |
| `IG_BELOW_TOL_M` | `3.0` |  | double | m | 0.5 .. 50.0 | design | assumed | Skids this far under the terrain the IG draws, in the air: the aircraft is in the picture's ground |
| `IG_BELOW_COUNT` | `3u` |  | unsigned | count | 1 .. 30 | design | assumed | Terrain answers in a row with the skids under the drawn terrain before the flight ends as a crash (0.1 s at 30 Hz) |
| `IG_SPOT_WAIT_S` | `45.0` |  | double | s | 1.0 .. 600.0 | design | assumed | The simulator waits this long for the IG to check a start spot, then starts where it is |
| `IG_SPOT_MOVES_MAX` | `3u` |  | unsigned | count | 1 .. 10 | design | assumed | Moves to a clear spot for one start at most |
| `IG_SPOT_NEW_MS` | `2000u` |  | unsigned | ms | (type) | design | assumed | A start counts as new for the start check for this long (simulation time); later only an aircraft on the ground is checked when an IG connects |
| `IG_SPOT_ORIGIN_M` | `1.0` |  | double | m | 0.0 .. 100.0 | design | assumed | A ground start this near the origin is at the start location: its heading is kept for "fly again from the start location" |
| `IG_EVENT_SPOT` | `2u` |  | unsigned | - | 2 .. 2 | icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash screen) | assumed | Event Notification identifier of the start check answer (IG to host) |
| `IG_SPOT_RESULT_SHIFT` | `16u` |  | unsigned | bit | 16 .. 16 | icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash screen) | assumed | Start check answer, Event Data 1: the result above the 16-bit serial |
| `IG_SPOT_REASON_SHIFT` | `24u` |  | unsigned | bit | 24 .. 24 | icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash screen) | assumed | Start check answer, Event Data 1: the reason above the result |
| `IG_COMP_SYS_CRASH_TEXT` | `7u` |  | unsigned | - | (type) | icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash screen) | assumed | System component: why the aircraft crashed (State 1 = it hit something, 2 = another crash; Instance ID = part 0 to 2 of the text; Data 1 to 6 = 24 ASCII characters, 4 a word, first character in the high byte) |
| `IG_CRASH_HIT` | `1u` |  | unsigned | - | 1 .. 1 | icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash screen) | assumed | Crash text State: the aircraft hit an obstacle, a building or the terrain (COLLISION) |
| `IG_CRASH_OTHER` | `2u` |  | unsigned | - | 2 .. 2 | icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash screen) | assumed | Crash text State: any other crash (CRASHED) |
| `IG_CRASH_TEXT_PARTS` | `3u` |  | unsigned | count | 1 .. 8 | design | assumed | Crash text components sent together (24 characters each) |
| `IG_TEXT_CHARS` | `24u` |  | unsigned | bytes | 24 .. 24 | standard: CIGI ICD version 3.3, Component Control (six 32-bit data words) | reviewed | Characters in the six data words of a text component |
| `IG_SCENE_PHASE` | `3u` |  | unsigned | frames | 0 .. 5 | icd: cigi-ig.md Timing | assumed | Frame phase of the 10 Hz crash text: f % IG_COMPONENT_EVERY == IG_SCENE_PHASE |
| `IG_STATE_FLAG_GROUND` | `1u` |  | unsigned | - | 1 .. 1 | icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash screen) | assumed | Simulation state component, Data 3 bit 0: the aircraft is on the ground (skids loaded) |
| `IG_STATE_FLAG_CHECK` | `2u` |  | unsigned | - | 2 .. 2 | icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash screen) | assumed | Simulation state component, Data 3 bit 1: the simulator waits for the start check (the IG hides the picture) |
| `IG_STATE_FLAG_MOVED` | `4u` |  | unsigned | - | 4 .. 4 | icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash screen) | assumed | Simulation state component, Data 3 bit 2: this start was moved to a clear spot (Data 5: how far) |
| `IG_STATE_FLAG_SIM_GROUND` | `8u` |  | unsigned | - | 8 .. 8 | icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash screen) | assumed | Simulation state component, Data 3 bit 3: Data 4 holds the simulator's ground under the aircraft (the IG draws it where it has no terrain) |
| `IG_EVT_SOLID` | `32u` |  | unsigned | - | 32 .. 32 | icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash screen) | assumed | IG state flags, bit 5: the IG reports contacts of the hull with its scenery and checks start spots |
| `IG_EVT_NO_SCENERY` | `64u` |  | unsigned | - | 64 .. 64 | icd: docs/icd/cigi-ig.md (Solid scenery) | assumed | IG state flags, bit 6: the IG's scenery did not load where the aircraft is (network): it draws flat ground at the simulator's height (status ig.no_scenery, the overlay page's note) |
| `IG_SPOT_AIR_M` | `1.0` |  | double | m | 0.1 .. 10.0 | design | assumed | Skids higher than this above the ground: the aircraft is in the air for the start check |
| `IG_COMP_SYS_AIDS` | `8u` |  | unsigned | - | (type) | icd: docs/icd/cigi-ig.md (Pilot aids) | assumed | System component: pilot aids (State 1; Data 1 = engaged autopilot modes, the flight computers' AP_\* bits; Data 2 = IG_AIDS_FLAG_\* bits) |
| `IG_AIDS_PHASE` | `5u` |  | unsigned | frames | 0 .. 5 | icd: cigi-ig.md Timing | assumed | Frame phase of the 10 Hz pilot aids component: f % IG_COMPONENT_EVERY == IG_AIDS_PHASE |
| `IG_AIDS_FLAG_REQUESTS` | `1u` |  | unsigned | - | 1 .. 1 | icd: docs/icd/cigi-ig.md (Pilot aids) | assumed | Pilot aids, Data 2 bit 0: the simulator takes the engine switch and autopilot requests of the IG's menu (an older one does not: the IG leaves those rows out) |
| `IG_AIDS_FLAG_FCS` | `2u` |  | unsigned | - | 2 .. 2 | icd: docs/icd/cigi-ig.md (Pilot aids) | assumed | Pilot aids, Data 2 bit 1: Data 1 holds the autopilot modes of the flight computers (their telemetry is coming) |
| `IG_AIDS_FLAG_GUIDE` | `4u` |  | unsigned | - | 4 .. 4 | icd: docs/icd/cigi-ig.md (Pilot aids) | assumed | Pilot aids, Data 2 bit 2: the simulator has the pilot guidance (overlay page, ui help and ui advice): the IG offers its help and advice rows |
| `IG_AIDS_FLAG_ADVICE` | `8u` |  | unsigned | - | 8 .. 8 | icd: docs/icd/cigi-ig.md (Pilot aids) | assumed | Pilot aids, Data 2 bit 3: alert advice is shown on the overlay (ui advice on) |
| `IG_AIDS_FLAG_HELP` | `16u` |  | unsigned | - | 16 .. 16 | icd: docs/icd/cigi-ig.md (Pilot aids) | assumed | Pilot aids, Data 2 bit 4: the controls and help card is shown on the overlay (ui help on) |
| `IG_AIDS_FLAG_MASTER_WARNING` | `32u` |  | unsigned | - | 32 .. 32 | icd: docs/icd/cigi-ig.md (Pilot aids) | assumed | Pilot aids, Data 2 bit 5: the cockpit's MASTER WARNING lamp is lit (the IG flashes it) |
| `IG_AIDS_FLAG_MASTER_CAUTION` | `64u` |  | unsigned | - | 64 .. 64 | icd: docs/icd/cigi-ig.md (Pilot aids) | assumed | Pilot aids, Data 2 bit 6: the cockpit's MASTER CAUTION lamp is lit |
| `IG_ENG_SW_GIVEN` | `1u` |  | unsigned | - | 1 .. 1 | icd: docs/icd/cigi-ig.md Component Control (Entity components 5, 6) | assumed | Engine components, Data 4 = the engine control switch position (HAL_ENG_SW_\*: 0 OFF, 1 IDLE, 2 FLY) + this; 0: not given (an older simulator) |
| `IG_ENG_STATE_GIVEN` | `1u` |  | unsigned | - | 1 .. 1 | icd: docs/icd/cigi-ig.md Component Control (Entity components 5, 6) | assumed | Engine components, Data 5 = the engine control state of the flight computers (fcs_eng_state_t: 0 OFF, 1 CRANK, 2 LIGHTOFF, 3 ACCEL, 4 IDLE, 5 FLY, 6 OEI, 7 RELIGHT, 8 SHUTDOWN, 9 MOTOR, 10 ABORT, 11 FAILED) + this; 0: not known (no flight computer telemetry, or an older simulator) |
| `IG_OBST_ENTITY_BASE` | `1000u` |  | unsigned | - | 1 .. 65503 | icd: docs/icd/cigi-ig.md (Obstacles) | assumed | Entity ID of the first obstacle: obstacle k of the set (0 to HAL_OBST_MAX - 1) is entity IG_OBST_ENTITY_BASE + k |
| `IG_OBST_TYPE_BASE` | `200u` |  | unsigned | - | 1 .. 65531 | icd: docs/icd/cigi-ig.md (Obstacles) | assumed | Entity Type of a block; cylinder, wall and roof follow (the type is this plus the shape, obs_shape_t) |
| `IG_DEST_ENTITY_ID` | `1100u` |  | unsigned | - | 1 .. 65535 | icd: docs/icd/cigi-ig.md (Obstacles) | assumed | Entity ID of the mission destination marker |
| `IG_DEST_TYPE` | `210u` |  | unsigned | - | 1 .. 65535 | icd: docs/icd/cigi-ig.md (Obstacles) | assumed | Entity Type of the mission destination marker |
| `IG_COMP_OBST_SHAPE` | `20u` |  | unsigned | - | (type) | icd: docs/icd/cigi-ig.md (Obstacles) | assumed | Entity component of an obstacle entity (Instance ID = its Entity ID): its shape (State) and sizes (Data 1 = half length m, 2 = half width m, 3 = height m, floats; 4 = flags; 5 = obstacle number and channel group; 6 = radius of the simulator's Earth sphere m, float) |
| `IG_OBST_FLAG_GROUNDED` | `1u` |  | unsigned | - | 1 .. 1 | icd: docs/icd/cigi-ig.md (Obstacles) | assumed | Obstacle shape, Data 4 bit 0: the obstacle stands on the ground (the IG draws it down to its terrain) |
| `IG_OBST_FLAG_HIDDEN` | `2u` |  | unsigned | - | 2 .. 2 | icd: docs/icd/cigi-ig.md (Obstacles) | assumed | Obstacle shape, Data 4 bit 1: the obstacle is hidden from the flight computers (the IG draws it all the same) |
| `IG_OBST_GROUP_SHIFT` | `16u` |  | unsigned | bit | 16 .. 16 | icd: docs/icd/cigi-ig.md (Obstacles) | assumed | Obstacle shape, Data 5: the channel group above the 16-bit obstacle number |
| `IG_OBST_GROUNDED_M` | `5.0` |  | double | m | 0.0 .. 100.0 | design | assumed | An obstacle whose bottom is less than this above the simulator's ground under its centre stands on the ground |
| `IG_COMP_SYS_OBST` | `9u` |  | unsigned | - | (type) | icd: docs/icd/cigi-ig.md (Obstacles) | assumed | System component: the obstacle set (Data 1 = revision, 2 = obstacles, 3 = obstacle number of the proximity alert, 4 = obstacle number hit, 5 = flags: bit 0 a destination is marked) |
| `IG_SET_FLAG_DEST` | `1u` |  | unsigned | - | 1 .. 1 | icd: docs/icd/cigi-ig.md (Obstacles) | assumed | Obstacle set, Data 5 bit 0: the destination marker entity is active |
| `IG_OBST_SLOTS` | `33u` |  | unsigned | - | 2 .. 256 | icd: docs/icd/cigi-ig.md (Obstacles) | assumed | Entity slots the obstacles take turns in: one per obstacle of the set (HAL_OBST_MAX, 32), and the destination marker |
| `IG_FILL_STEADY` | `1u` |  | unsigned | count | 1 .. 32 | design | assumed | Obstacle slots sent in every frame when nothing changed (all 33 in 0.55 s: a late IG has them within a second) |
| `IG_OBST_GONE_SENDS` | `3u` |  | unsigned | - | 1 .. 60 | icd: docs/icd/cigi-ig.md (Obstacles) | assumed | An obstacle slot no longer used is sent as destroyed this many times (each pass of the slots), then left alone |
| `IG_EVT_DEST_DRAWN` | `16u` |  | unsigned | - | 16 .. 16 | icd: docs/icd/cigi-ig.md (Obstacles) | assumed | IG state flags, bit 4: the IG draws the destination marker |
| `IG_EVT_OBST_SHIFT` | `16u` |  | unsigned | bit | 16 .. 16 | icd: docs/icd/cigi-ig.md (Obstacles) | assumed | IG state flags, bits 16-23: obstacles the IG draws |
| `IG_EVT_OBST_MASK` | `255u` |  | unsigned | - | 255 .. 255 | icd: docs/icd/cigi-ig.md (Obstacles) | assumed | IG state flags: mask of the obstacle count after the shift |
| `IG_COMP_SYS_ROUTE` | `10u` |  | unsigned | - | (type) | icd: docs/icd/cigi-ig.md (Route) | assumed | System component: the FMS route (State 1: a route is sent; Data 1-2 = latitude and 3-4 = longitude of its reference point, deg, doubles; 5 = route serial; 6 = points, active point, path state and flags) |
| `IG_COMP_SYS_ROUTE_PT` | `11u` |  | unsigned | - | (type) | icd: docs/icd/cigi-ig.md (Route) | assumed | System component, Instance ID = the point (0 .. PLN_PATH_MAX - 1): one point of the route (Data 1 = latitude and 2 = longitude from the reference point, deg, floats; 3 = altitude m MSL; 4 = fly-by turn radius m, 0 none; 5 = type, flags and route waypoint; 6 = route serial) |
| `IG_ROUTE_ACTIVE_SHIFT` | `8u` |  | unsigned | bit | 8 .. 8 | icd: docs/icd/cigi-ig.md (Route) | assumed | Route, Data 6: the active point (the point the FMS flies to; point 0 straight from the aircraft) in bits 8-15, above the point count in bits 0-7 |
| `IG_ROUTE_STATE_SHIFT` | `16u` |  | unsigned | bit | 16 .. 16 | icd: docs/icd/cigi-ig.md (Route) | assumed | Route, Data 6: the path state (fcs_path_state_t: 0 OFF, 1 PLANNING, 2 READY, 3 FAILED, 4 HOLD) in bits 16-23 |
| `IG_ROUTE_FLAGS_SHIFT` | `24u` |  | unsigned | bit | 24 .. 24 | icd: docs/icd/cigi-ig.md (Route) | assumed | Route, Data 6: the flags (IG_ROUTE_FLAG_\*) in bits 24-31 |
| `IG_ROUTE_FLAG_ENGAGED` | `1u` |  | unsigned | - | 1 .. 1 | icd: docs/icd/cigi-ig.md (Route) | assumed | Route flags, bit 0: the FMS mode is engaged |
| `IG_ROUTE_FLAG_UNDERWAY` | `2u` |  | unsigned | - | 2 .. 2 | icd: docs/icd/cigi-ig.md (Route) | assumed | Route flags, bit 1: the mission is under way (take-off to landing): the active point is the one flown to |
| `IG_ROUTE_FLAG_TURN` | `4u` |  | unsigned | - | 4 .. 4 | icd: docs/icd/cigi-ig.md (Route) | assumed | Route flags, bit 2: the aircraft flies the fly-by turn at the point before the active one |
| `IG_ROUTE_FLAG_REPLAN` | `8u` |  | unsigned | - | 8 .. 8 | icd: docs/icd/cigi-ig.md (Route) | assumed | Route flags, bit 3: the points sent are the last complete path while a new one is planned or arrives |
| `IG_RPT_FLAGS_SHIFT` | `8u` |  | unsigned | bit | 8 .. 8 | icd: docs/icd/cigi-ig.md (Route) | assumed | Route point, Data 5: the planner's flags (PLN_F_\*) in bits 8-15, above the waypoint type (HAL_WPT_\*) in bits 0-7 |
| `IG_RPT_WPT_SHIFT` | `16u` |  | unsigned | bit | 16 .. 16 | icd: docs/icd/cigi-ig.md (Route) | assumed | Route point, Data 5: the route waypoint the point is, or leads to, in bits 16-23 |
| `IG_ROUTE_FILL_STEADY` | `1u` |  | unsigned | count | 1 .. 48 | design | assumed | Route points sent in every frame when nothing changed (all 48 in 0.8 s: an IG that missed one has it within a second) |
| `IG_DEG_PER_GEO_CODE` | `8.381903171539307e-8` | 8.381903e-08 | double | deg | 8.381903171539307e-8 .. 8.381903171539307e-8 | definition: hal/include/hal.h hal_geo_t (pi / 2^31 rad a code) | reviewed | Degrees of one position code of a WGS-84 position (hal_geo_t): 180 / 2^31 |
| `IG_CM_PER_M` | `100.0` |  | double | cm/m | 100.0 .. 100.0 | definition | reviewed | Centimetres in a metre (the route's reference elevation is in cm) |
| `IG_COMP_SYS_VISION` | `12u` |  | unsigned | - | (type) | icd: docs/icd/cigi-ig.md (Vision camera) | assumed | System component: the vision computer's latest report (Data 1 = flags, 2 = report status bits HAL_VIS_ST_\*, 3 = obstacles reported, 4 = report counter, 5 = picture frame counter, 6 = age of the picture ms) |
| `IG_VIS_FLAG_ON` | `1u` |  | unsigned | - | 1 .. 1 | icd: docs/icd/cigi-ig.md (Vision camera) | assumed | Vision report, Data 1 bit 0: the vision computer is powered |
| `IG_VIS_FLAG_REPORT` | `2u` |  | unsigned | - | 2 .. 2 | icd: docs/icd/cigi-ig.md (Vision camera) | assumed | Vision report, Data 1 bit 1: a report has arrived on a link to the lanes (Data 2 to 6 are its) |
| `IG_VIS_FLAG_CAMERAS` | `4u` |  | unsigned | - | 4 .. 4 | icd: docs/icd/cigi-ig.md (Vision camera) | assumed | Vision report, Data 1 bit 2: the cameras are powered |
| `IG_SENSED_ENTITY_BASE` | `1200u` |  | unsigned | - | 1 .. 65527 | icd: docs/icd/cigi-ig.md (Vision camera) | assumed | Entity ID of the first sensed box: obstacle k of the vision computer's report (0 to HAL_VIS_OBST_MAX - 1) is entity IG_SENSED_ENTITY_BASE + k |
| `IG_SENSED_TYPE` | `220u` |  | unsigned | - | 1 .. 65535 | icd: docs/icd/cigi-ig.md (Vision camera) | assumed | Entity Type of a sensed box (the IG draws it over the vision camera's picture, not in the world) |
| `IG_COMP_SENSED_BOX` | `21u` |  | unsigned | - | (type) | icd: docs/icd/cigi-ig.md (Vision camera) | assumed | Entity component of a sensed box (Instance ID = its Entity ID): State = flags; Data 1 = half length m, 2 = half width m, 3 = height m (floats); 4 = identity, confidence % and age; 5 = picture frame counter of the report |
| `IG_SENSED_FLAG_OPEN` | `1u` |  | unsigned | - | 1 .. 1 | icd: docs/icd/cigi-ig.md (Vision camera) | assumed | Sensed box State bit 0: its top was not seen (it is at least the height given) |
| `IG_SENSED_FLAG_NEW` | `2u` |  | unsigned | - | 2 .. 2 | icd: docs/icd/cigi-ig.md (Vision camera) | assumed | Sensed box State bit 1: first reported with this picture |
| `IG_SENSED_CONF_SHIFT` | `8u` |  | unsigned | bit | 8 .. 8 | icd: docs/icd/cigi-ig.md (Vision camera) | assumed | Sensed box, Data 4: the confidence % in bits 8-15, above the identity in bits 0-7 |
| `IG_SENSED_AGE_SHIFT` | `16u` |  | unsigned | bit | 16 .. 16 | icd: docs/icd/cigi-ig.md (Vision camera) | assumed | Sensed box, Data 4: the pictures it has been reported in, bits 16-23 |
| `IG_SENSED_MIN_HEIGHT_M` | `1.0` |  | double | m | 0.1 .. 10.0 | design | assumed | Least height of a sensed box sent (its top below the ground under it, where the IG's terrain and the simulator's differ) |
| `IG_VISCAM_VIEW_ID` | `1u` |  | unsigned | - | 1 .. 65535 | icd: docs/icd/cigi-ig.md (Vision camera) | assumed | View ID (component Instance ID) of the vision camera: the left camera of the forward stereo pair (view 0 is the pilot's) |
| `IG_COMP_VIEW_VISCAM` | `4u` |  | unsigned | - | (type) | icd: docs/icd/cigi-ig.md (Vision camera) | assumed | View component of the vision camera: State 1 the cameras are powered; Data 1-3 = place x forward, y right, z down m from the reference point, 4 = pitch deg (up positive), 5 = focal length px (floats), 6 = width px (bits 0-11), height px (bits 12-23), frames per second (bits 24-31) |
| `IG_COMP_VIEW_VISCAM_PRESS` | `5u` |  | unsigned | - | (type) | icd: docs/icd/cigi-ig.md (Vision camera) | assumed | View component of the vision camera: Data 1 = presses that show or hide the IG's vision camera inset (controller R3 and "ig camera"), counted since the start |
| `IG_VISCAM_SIZE_MASK` | `4095u` |  | unsigned | - | 4095 .. 4095 | icd: docs/icd/cigi-ig.md (Vision camera) | assumed | Vision camera, Data 6: mask of the width and of the height (12 bits each) |
| `IG_VISCAM_H_SHIFT` | `12u` |  | unsigned | bit | 12 .. 12 | icd: docs/icd/cigi-ig.md (Vision camera) | assumed | Vision camera, Data 6: the height in pixels in bits 12-23 |
| `IG_VISCAM_FPS_SHIFT` | `24u` |  | unsigned | bit | 24 .. 24 | icd: docs/icd/cigi-ig.md (Vision camera) | assumed | Vision camera, Data 6: the frames per second in bits 24-31 |
| `IG_EVT_ROUTE_ON` | `8u` |  | unsigned | - | 8 .. 8 | icd: docs/icd/cigi-ig.md (Route) | assumed | IG state flags, bit 3: the IG's "Show route" is on (it draws the route the host sends) |
| `IG_EVT_VISCAM_ON` | `128u` |  | unsigned | - | 128 .. 128 | icd: docs/icd/cigi-ig.md (Vision camera) | assumed | IG state flags, bit 7: the IG shows the vision camera inset |
| `IG_EVT_ROUTE_SHIFT` | `24u` |  | unsigned | bit | 24 .. 24 | icd: docs/icd/cigi-ig.md (Route) | assumed | IG state flags, bits 24-31: route points the IG draws |
| `IG_EVT_ROUTE_MASK` | `255u` |  | unsigned | - | 255 .. 255 | icd: docs/icd/cigi-ig.md (Route) | assumed | IG state flags: mask of the route point count after the shift |
| `IG_OWNER_PORT_OFFSET` | `1000u` |  | unsigned | - | 1 .. 32767 | design | reviewed | The owner port of an IG on this computer: the IG's UDP port plus this (minus when that passes 65535) |
| `IG_OWNER_WAIT_S` | `1.0` |  | double | s | 0.1 .. 10.0 | design | reviewed | How long a simulator taking the IG waits for the one that has it to let go before it sends anyway |
| `IG_OWNER_RETRY_S` | `0.1` |  | double | s | 0.01 .. 1.0 | design | reviewed | Interval of the attempts to take the owner port while another simulator holds it |
| `IG_OWNER_MSG_MAX` | `64u` |  | unsigned | bytes | 32 .. 256 | design | reviewed | Largest owner message read or written ("AZOS-IG-RELEASE &lt;port> &lt;pid> &lt;IG address> &lt;IG port>") |
| `IG_OWNER_RELEASE` | `"AZOS-IG-RELEASE"` |  | string | - |  | design | reviewed | First word of the message that asks the simulator holding an IG to let go of it |
| `IG_MENU_RELEASE_S` | `10.0` |  | double | s | 2.0 .. 600.0 | design | reviewed | The IG silent this long with its menu open (killed, hung): the menu's pause is given back |

### params/sim_lidar.ini

Header `sim/lidar_params.h`; domain simulator; 57 parameters. Constants of the simulated obstacle lidar (sim/lidar.c): scan geometry, mounting, link budget, surfaces, weather, timing and the injected failures. Test equipment, host only.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `LID_COLS` | `160` |  | int | count | 8 .. 1024 | assumed: obstacle lidars of 40 x 30 deg (LOAM, HELLAS) | assumed | Beams across the scan (columns) |
| `LID_ROWS` | `96` |  | int | count | 8 .. 1024 | assumed: 24 deg of the 30 deg of a real unit, the rows the vision computer can work in its release budget | assumed | Beams down the scan (rows) |
| `LID_STEP_DEG` | `0.25` |  | double | deg | 0.01 .. 5.0 | assumed | assumed | Angle between two beams, across and down; also the beam's square footprint |
| `LID_TILT_DEG` | `3.0` |  | double | deg | 0.0 .. 30.0 | design | reviewed | Nominal boresight below the body x axis |
| `LID_POS_X_M` | `2.0` |  | double | m | -10.0 .. 10.0 | assumed | assumed | Optical centre ahead of the reference point (body x) |
| `LID_POS_Z_M` | `0.7` |  | double | m | -5.0 .. 5.0 | assumed | assumed | Optical centre below the reference point (body z) |
| `LID_ROT_X_DEG` | `0.05` |  | double | deg | -2.0 .. 2.0 | assumed | assumed | Mounting error of the unit about its x axis (right), as built |
| `LID_ROT_Y_DEG` | `(-0.04)` |  | double | deg | -2.0 .. 2.0 | assumed | assumed | Mounting error about its y axis (down), as built |
| `LID_ROT_Z_DEG` | `0.03` |  | double | deg | -2.0 .. 2.0 | assumed | assumed | Mounting error about its z axis (along the boresight), as built |
| `LID_R0_M` | `2000.0` |  | double | m | 100.0 .. 20000.0 | assumed: LOAM, HELLAS published ranges | assumed | Range at which a 10 % Lambertian surface square to the beam gives the detection threshold, without extinction or daylight |
| `LID_RHO_REF` | `0.1` |  | double | 1 | 0.01 .. 1.0 | definition | reviewed | Reflectance of the reference surface of LID_R0_M |
| `LID_RHO_GROUND` | `0.25` |  | double | 1 | 0.01 .. 1.0 | assumed | assumed | Reflectance of the ground at 1.55 um |
| `LID_RHO_CONCRETE` | `0.3` |  | double | 1 | 0.01 .. 1.0 | assumed | assumed | Reflectance of the obstacles' concrete at 1.55 um |
| `LID_RHO_WIRE` | `0.4` |  | double | 1 | 0.01 .. 1.0 | assumed | assumed | Reflectance of a weathered aluminium conductor at 1.55 um |
| `LID_BG_K` | `0.5` |  | double | 1 | 0.0 .. 10.0 | assumed | assumed | Rise of the detection threshold in full daylight (light 1, a clear noon): the sun's background noise |
| `LID_SAT_DB` | `50.0` |  | double | dB | 10.0 .. 63.0 | assumed | assumed | Return above the threshold at which the receiver saturates (intensity code 255) |
| `LID_INT_PER_DB` | `4.0` |  | double | 1/dB | 1.0 .. 16.0 | definition: hal_vision.h hal_vis_scan_t | reviewed | Intensity code per dB above the threshold (code 255: saturated) |
| `LID_RANGE_MIN_M` | `3.0` |  | double | m | 0.5 .. 50.0 | assumed | assumed | Range gate: echoes nearer are not reported (but the window's own echo when it is obscured) |
| `LID_RANGE_MAX_M` | `3000.0` |  | double | m | 100.0 .. 3270.0 | definition | reviewed | Farthest range reported (the range word's span at 0.05 m: 3276 m) |
| `LID_RANGE_NOISE_M` | `0.05` |  | double | m | 0.0 .. 5.0 | assumed | assumed | Range noise of an echo, one sigma |
| `LID_SUB` | `3` |  | int | count | 1 .. 8 | design | reviewed | Sub-rays across and down a beam for the obstacles (LID_SUB^2 a beam): the share of the beam an obstacle covers |
| `LID_LAMBDA_RATIO` | `2.818` |  | double | 1 | 1.0 .. 10.0 | definition | reviewed | Wavelength over that of visibility (1550 nm / 550 nm), for the Kim haze model |
| `LID_KIM_VIS_HI_M` | `6000.0` |  | double | m | 1000.0 .. 50000.0 | standard: Kim, McArthur, Korevaar (2001), the haze model of free-space optics | reviewed | Visibility above which haze extinction scales with the wavelength to the power -1.3 (Kim): 1.55 um sees through haze about four times farther than the eye |
| `LID_KIM_Q_HI` | `1.3` |  | double | 1 | 0.0 .. 2.0 | standard: Kim et al. (2001) | reviewed | Exponent of the Kim model above LID_KIM_VIS_HI_M |
| `LID_KIM_VIS_LO_M` | `500.0` |  | double | m | 100.0 .. 5000.0 | standard: Kim et al. (2001) | reviewed | Visibility below which fog's extinction is the same at every wavelength (q = 0); from there to 1 km q = V - 0.5 (V in km), from 1 to 6 km q = 0.16 V + 0.34 |
| `LID_EXT_ERR` | `0.05` |  | double | 1 | 0.0 .. 1.0 | assumed | assumed | Error of the unit's own measure of the extinction (from the backscatter of its near range), relative |
| `LID_SUN_DEG` | `1.0` |  | double | deg | 0.0 .. 10.0 | assumed | assumed | A beam within this of the sun gets no echo: the sun fills the receiver |
| `LID_RAIN_P` | `0.03` |  | double | 1 | 0.0 .. 1.0 | assumed | assumed | Share of the beams with an echo from rain drops in the heaviest rain (rain 1), scaled by the rain |
| `LID_RAIN_NEAR_M` | `4.0` |  | double | m | 0.5 .. 100.0 | assumed | assumed | Nearest range of a rain echo |
| `LID_RAIN_FAR_M` | `50.0` |  | double | m | 1.0 .. 500.0 | assumed | assumed | Farthest range of a rain echo (beyond, a drop's echo is below the threshold) |
| `LID_RAIN_RHO` | `0.0001` |  | double | 1 | 0.0 .. 1.0 | assumed | assumed | Reflectance of the drops a beam meets, as a surface filling it |
| `LID_PERIOD_STEPS` | `160u` |  | unsigned | steps | 16 .. 16000 | design | reviewed | Simulation steps between two scans (10 a second), at the cameras' exposure: one frame sync triggers both |
| `LID_LATENCY_STEPS` | `96u` |  | unsigned | steps | 1 .. 16000 | assumed | assumed | From the scan's reference time to its delivery (60 ms, as the cameras) |
| `LID_COLS_PER_STEP` | `2` |  | int | count | 1 .. 1024 | design | reviewed | Columns of the scan drawn in one simulation step |
| `LID_BLOOM_SPREAD` | `2` |  | int | beams | 1 .. 16 | design | reviewed | Failure bloom: each echo spreads to the empty beams this far either side, every echo saturated |
| `LID_WINDOW_M` | `0.3` |  | double | m | 0.05 .. 2.0 | design | reviewed | Failure blind: the obscured window's own echo, given in every beam |
| `LID_BLIND_LEAK` | `0.1` |  | double | 1 | 0.0 .. 1.0 | design | reviewed | Failure blind: share of the beams that still see past the window, as a last echo |
| `LID_OBST_SURFS` | `2` |  | int | count | 1 .. 4 | design | reviewed | Obstacle surfaces kept per beam: the nearest with the sub-rays within LID_RES_M of it, then the nearest of the rest with all the rest |
| `LID_RES_M` | `1.5` |  | double | m | 0.1 .. 10.0 | assumed | assumed | Range resolution: surfaces of a beam nearer together than this give one echo |
| `LID_SLOPE_MAX` | `1.0` |  | double | 1 | 0.1 .. 10.0 | design | reviewed | Steepest terrain the ground search allows for: a step is the height above the ground over the ray's descent plus this (45 deg) |
| `LID_MARCH_MIN_M` | `1.0` |  | double | m | 0.1 .. 10.0 | design | reviewed | Shortest step of the ground search (a ridge thinner than this may be stepped over) |
| `LID_MARCH_MAX_M` | `50.0` |  | double | m | 1.0 .. 500.0 | design | reviewed | Longest step of the ground search |
| `LID_MARCH_REUSE` | `0.9` |  | double | 1 | 0.1 .. 1.0 | design | reviewed | A row's ground search starts at this times the ground range of the row below it |
| `LID_BISECT` | `8` |  | int | count | 1 .. 30 | design | reviewed | Halvings of the last step of the ground search (a 50 m step to 0.2 m) |
| `LID_NEAR_Z_M` | `0.5` |  | double | m | 0.01 .. 10.0 | design | reviewed | An obstacle with a corner nearer the lidar's plane than this is searched for in every beam |
| `LID_CORNER_STEP` | `2` |  | int | count | 2 .. 2 | definition | reviewed | Step from -1 to 1 over an obstacle's corners along and across it |
| `LID_DIR_EPS` | `1.0e-9` | 1e-09 | double | 1 | 0.0 .. 1.0e-3 | definition | reviewed | A direction component below this is taken as parallel |
| `LID_BIG` | `1.0e9` | 1000000000.0 | double | m | 1.0e6 .. 1.0e12 | definition | reviewed | Larger than any range |
| `LID_SEED` | `1550u` |  | unsigned | - | (type) | definition | reviewed | Seed of the lidar's noise, mixed with the scan counter and the column |
| `LID_JSON_MAX` | `512` |  | int | bytes | 128 .. 4096 | design | reviewed | Largest "lidar" object of the status message |
| `LID_HALF` | `0.5` |  | double | 1 | 0.5 .. 0.5 | definition | reviewed | One half |
| `LID_TWO` | `2.0` |  | double | 1 | 2.0 .. 2.0 | definition | reviewed | Two: the light goes out and back |
| `LID_TEN` | `10.0` |  | double | 1 | 10.0 .. 10.0 | definition | reviewed | Decibels per decade of power |
| `LID_M_PER_KM` | `1000.0` |  | double | m/km | 1000.0 .. 1000.0 | definition | reviewed | Metres in a kilometre (the Kim model's visibility is in km) |
| `LID_KIM_A` | `0.16` |  | double | 1/km | 0.16 .. 0.16 | standard: Kim et al. (2001) | reviewed | Kim model from 1 to 6 km: q = LID_KIM_A V + LID_KIM_B |
| `LID_KIM_B` | `0.34` |  | double | 1 | 0.34 .. 0.34 | standard: Kim et al. (2001) | reviewed | Kim model from 1 to 6 km, constant term |
| `LID_KIM_C` | `0.5` |  | double | km | 0.5 .. 0.5 | standard: Kim et al. (2001) | reviewed | Kim model from 0.5 to 1 km: q = V - LID_KIM_C |

### params/sim_mission.ini

Header `sim/mission_params.h`; domain simulator; 18 parameters. Constants of the simulator's mission data loader (sim/mission.c), in one block.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `SIM_MISSION_JSON_MAX` | `32768u` |  | unsigned | bytes | (type) | assumed | assumed | Size of the mission JSON object written by sim_mission_json |
| `SIM_MISSION_CRC_FLIP` | `1u` |  | unsigned | - | (type) | assumed | assumed | Bit flipped in a lane's route CRC by `route corrupt` |
| `SIM_MISSION_WPT_TEXT` | `128` |  | int | bytes | (type) | assumed | assumed | Longest waypoint text of `route load` (n,e,alt,spd,type) |
| `SIM_MISSION_REASON_MAX` | `160` |  | int | bytes | (type) | assumed | assumed | Longest route-status reason in the mission JSON |
| `SIM_MISSION_R2D` | `(180.0 / 3.14159265358979)` | 57.29578 | double | deg/rad | any | definition: 180 / pi degrees per radian | reviewed | Degrees per radian |
| `SIM_MISSION_DEG_TURN` | `360.0` |  | double | deg | any | definition: a full turn | reviewed | Degrees in a full turn |
| `SIM_MISSION_ARG` | `2` |  | int | - | (type) | assumed | assumed | Position of the first argument in a `route` command |
| `SIM_MISSION_ENGAGE_DELAY_S` | `0.5` |  | double | s | 0.1 .. 2.0 | design | assumed | "route engage" with the game controller: from putting its lever in the detent to the FMS button |
| `SIM_MISSION_TERRAIN_STEP_M` | `500.0` |  | double | m | 10.0 .. 5000.0 | design | assumed | An uploaded route is checked against the simulator's terrain grids every this many metres |
| `SIM_MISSION_TERRAIN_MID` | `0.5` |  | double | - | 0.5 .. 0.5 | definition | assumed | Fraction along each checked piece of a route where the terrain grids are looked up (its middle) |
| `SIM_MISSION_M_PER_KM` | `1000.0` |  | double | m/km | 1000 .. 1000 | definition | assumed | Metres per kilometre |
| `SIM_MISSION_CM_PER_M` | `100.0` |  | double | cm/m | 100 .. 100 | icd: docs/icd/avionics-buses.md section 3, route segments | reviewed | Units of the uploaded altitudes (cm) and speeds (cm/s) per metre (per m/s) |
| `SIM_MISSION_S32_MIN` | `(-2147483648.0)` |  | double | - | -2147483648.0 .. -2147483648.0 | definition | reviewed | Lowest value of a signed 32-bit field of the route |
| `SIM_MISSION_S32_MAX` | `2147483647.0` |  | double | - | 2147483647.0 .. 2147483647.0 | definition | reviewed | Highest value of a signed 32-bit field of the route |
| `SIM_MISSION_U16_MAX` | `65535.0` |  | double | - | 65535.0 .. 65535.0 | definition | reviewed | Highest value of the 16-bit speed field of the route (655.35 m/s) |
| `SIM_MISSION_U32_MAX` | `4294967295.0` |  | double | - | 4294967295.0 .. 4294967295.0 | definition | reviewed | Highest number of a plan request (`route plan &lt;number>`) |
| `SIM_MISSION_PERCENT` | `100.0` |  | double | % | 100 .. 100 | definition | reviewed | Per cent of a ratio |
| `SIM_MISSION_DETENT_TOL` | `0.01` |  | double | - | 0.0 .. 0.05 | design | assumed | "route engage" leaves the game controller's lever alone when it is this close to the detent |

### params/sim_mon.ini

Header `sim/mon_host_params.h`; domain simulator; 6 parameters. Constants of the simulator's model of the lane monitors' computers, relays and links (sim/mon_host.c). Not airborne software.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `MONH_TICKS_PER_FRAME` | `8u` |  | unsigned | steps | 1 .. 64 | design: docs/design/lane-monitor.md section 2 | reviewed | Simulator steps per frame of a lane monitor |
| `MONH_WDG_FRAMES` | `3u` |  | unsigned | frames | 1 .. 255 | design: docs/design/lane-monitor.md section 9 | reviewed | Frames without a toggle of the watchdog output after which the monitor's watchdog bites |
| `MONH_CLOCK_FAULT` | `0.85` |  | double | - | 0.1 .. 2.0 | design: docs/design/lane-monitor.md section 12 | reviewed | Oscillator counts per frame, as a share of the nominal, while the "clock" failure is injected |
| `MONH_RESET_HOLD_S` | `1.0` |  | double | s | 0.1 .. 10.0 | design: docs/design/lane-monitor.md section 8 | reviewed | Time the MON RESET button stays pressed after the "mon reset" command |
| `MONH_ROUND` | `0.5` |  | double | count | 0.5 .. 0.5 | definition: rounding | reviewed | Added before floor() to round a value to the nearest count |
| `MONH_STATS_LINE` | `256u` |  | unsigned | chars | 64 .. 4096 | design: docs/design/lane-monitor.md section 13 | reviewed | Longest line of the margin statistics (AZOS_MON_STATS) |

### params/sim_noise.ini

Header `sim/noise_params.h`; domain simulator; 244 parameters. Every constant of the simulator sensor error models (sim/sensors.c, sim/noise.c).

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `NZP_PI` | `PHYS_PI` | 3.141593 | double | - | PHYS_PI .. PHYS_PI | definition | imported | pi (the simulator value, PHYS_PI) |
| `NZP_D2R` | `(NZP_PI / 180.0)` | 0.01745329 | double | rad/deg | any | definition | imported | Degrees to radians |
| `NZP_G` | `PHYS_G0` | 9.80665 | double | m/s^2 | PHYS_G0 .. PHYS_G0 | standard: ISO 80000-3 | imported | Standard gravity (PHYS_G0) |
| `NZP_RHO0` | `PHYS_RHO0` | 1.225 | double | kg/m^3 | PHYS_RHO0 .. PHYS_RHO0 | standard: ICAO Doc 7488 | imported | ISA sea-level density (PHYS_RHO0) |
| `NZP_ISA_T0_K` | `PHYS_T0_K` | 288.15 | double | K | PHYS_T0_K .. PHYS_T0_K | standard: ICAO Doc 7488 | imported | ISA sea-level temperature (PHYS_T0_K) |
| `NZP_C_TO_K` | `PHYS_C_TO_K` | 273.15 | double | K | PHYS_C_TO_K .. PHYS_C_TO_K | standard: BIPM SI Brochure, 9th edition, 2019 | imported | Celsius to kelvin offset (PHYS_C_TO_K) |
| `NZP_FT` | `0.3048` |  | double | m | 0.3048 .. 0.3048 | definition: international foot, exactly 0.3048 m (1959 agreement) | imported | Foot |
| `NZP_MG` | `(1.0e-3 * NZP_G)` | 0.00980665 | double | m/s^2 | any | definition | imported | Milli-g (1e-3 NZP_G) |
| `NZP_PER_HOUR` | `(1.0 / 3600.0)` | 0.0002777778 | double | h/s | any | definition | imported | Per hour to per second |
| `NZP_SQRT_HOUR` | `60.0` |  | double | sqrt(s/h) | any | definition | imported | sqrt(3600 s): unit/sqrt(h) to unit/sqrt(s) |
| `NZP_UNIFORM_SPAN` | `SIM_U11_SPAN` | 2.0 | double | - | any | definition | imported | U(0,1) to U(-1,1): 2u - 1 |
| `NZP_UNIFORM_SHIFT` | `1.0` |  | double | - | any | definition | imported | U(0,1) to U(-1,1): 2u - 1 |
| `NZP_STEP_HZ` | `1600.0` |  | double | Hz | any | assumed | assumed | Simulator step (AZOS tick) |
| `NZP_SEED_DEFAULT` | `1u` |  | unsigned | ? | (type) | analysis: Default noise seed | assumed | Default noise seed |
| `NZP_SEED_TAG_UNIT` | `0x554E4954u` | 1431193940 | unsigned | ? | (type) | assumed | assumed | Seed stream tag: unit constants |
| `NZP_SEED_TAG_RUN` | `0x52554E30u` | 1381322288 | unsigned | ? | (type) | analysis: Seed stream tag: run-time noise | assumed | Seed stream tag: run-time noise |
| `NZP_SEED_TAG_COMMON` | `0x434F4D4Du` | 1129270605 | unsigned | ? | (type) | assumed | assumed | Seed stream tag: shared environment |
| `NZP_IMU_SLOW_DT` | `0.01` |  | double | s | any | assumed | assumed | Update period of the IMU bias processes |
| `NZP_SCALE_MAX` | `10.0` |  | double | ? | any | analysis: Largest per-sensor scale accepted by "noise" | assumed | Largest per-sensor scale accepted by "noise" |
| `NZP_HIGH_RANDOM` | `2.5` |  | double | ? | any | assumed: Assumed harsh environment | assumed | Level "high": multiplier on white noise and random processes |
| `NZP_HIGH_ENV` | `2.0` |  | double | ? | any | assumed | assumed | Level "high": multiplier on environmental disturbances |
| `NZP_HIGH_CAL` | `1.5` |  | double | ? | any | assumed | assumed | Level "high": multiplier on calibration constants (biases, scale factors, misalignment, offsets): units at the edge of their specification |
| `NZP_THERMAL_DT` | `1.0` |  | double | s | any | assumed: Avionics bay thermal model (assumed) | assumed | Thermal model update period |
| `NZP_BAY_RISE_C` | `22.0` |  | double | deg C | any | assumed | assumed | Powered bay temperature above OAT |
| `NZP_BAY_RISE_SPREAD_C` | `4.0` |  | double | deg C | any | assumed: Avionics bay thermal model (assumed) | assumed | Lane-to-lane spread of the rise (uniform +/-) |
| `NZP_BAY_TAU` | `900.0` |  | double | s | any | assumed | assumed | Bay thermal time constant |
| `NZP_IMU_SELF_HEAT_C` | `8.0` |  | double | deg C | any | assumed | assumed | IMU internal rise above the bay |
| `NZP_IMU_TAU` | `300.0` |  | double | s | any | assumed | assumed | IMU thermal time constant |
| `NZP_T_CAL_C` | `25.0` |  | double | deg C | any | assumed: Avionics bay thermal model (assumed) | assumed | Calibration reference temperature |
| `NZP_IMU_FILTER_HZ` | `66.0` |  | double | Hz | any | datasheet: STIM300 option 16..262 Hz | imported | Internal -3 dB filter |
| `NZP_GYRO_ARW` | `(0.15 * NZP_D2R / NZP_SQRT_HOUR)` | 4.363323e-05 | double | rad/sqrt(s) | any | datasheet | imported | ARW 0.15 deg/sqrt(h) (datasheet) |
| `NZP_GYRO_BI` | `(0.3 * NZP_D2R * NZP_PER_HOUR)` | 1.454441e-06 | double | rad/s | any | datasheet | imported | Bias instability 0.3 deg/h (datasheet) |
| `NZP_GYRO_BI_TAU` | `300.0` |  | double | s | any | assumed | assumed | Correlation time of the bias-instability process |
| `NZP_GYRO_RRW` | `(0.02 * NZP_D2R * NZP_PER_HOUR / NZP_SQRT_HOUR)` | 1.616046e-09 | double | rad/s/sqrt(s) | any | assumed | assumed | Rate random walk 0.02 deg/h/sqrt(h) (assumed) |
| `NZP_GYRO_TURNON` | `(5.0 * NZP_D2R * NZP_PER_HOUR)` | 2.424068e-05 | double | rad/s | any | assumed | assumed | Turn-on bias 1 sigma 5 deg/h (assumed) |
| `NZP_GYRO_TC` | `(0.1 * NZP_D2R * NZP_PER_HOUR)` | 4.848137e-07 | double | rad/s/K | any | assumed: assumed, within the +/-10 deg/h rms gradient spec | assumed | Residual bias tempco 1 sigma 0.1 deg/h/K (assumed, within the +/-10 deg/h rms gradient spec) |
| `NZP_GYRO_SF` | `500.0e-6` | 0.0005 | double | ? | any | assumed | assumed | Scale-factor accuracy +/-500 ppm (datasheet), bound |
| `NZP_GYRO_MIS` | `1.0e-3` | 0.001 | double | rad | any | datasheet | imported | Misalignment +/-1 mrad (datasheet), bound |
| `NZP_GYRO_RANGE` | `(400.0 * NZP_D2R)` | 6.981317 | double | rad/s | any | datasheet | imported | Input range +/-400 deg/s (datasheet) |
| `NZP_GYRO_LSB` | `(0.22 * NZP_D2R * NZP_PER_HOUR)` | 1.06659e-06 | double | rad/s | any | datasheet | imported | Output resolution 0.22 deg/h (datasheet) |
| `NZP_ACC_VRW` | `(0.07 / NZP_SQRT_HOUR)` | 0.001166667 | double | m/s/sqrt(s) | any | datasheet | imported | VRW 0.07 m/s/sqrt(h) (datasheet) |
| `NZP_ACC_BI` | `(0.05 * NZP_MG)` | 0.0004903325 | double | m/s^2 | any | datasheet | imported | Bias instability 0.05 mg (datasheet) |
| `NZP_ACC_BI_TAU` | `300.0` |  | double | s | any | assumed | assumed | Correlation time of the accelerometer bias process |
| `NZP_ACC_TURNON` | `(0.75 * NZP_MG)` | 0.007354988 | double | m/s^2 | any | assumed: assumed, within the +/-2 mg rms gradient spec | assumed | Turn-on bias 1 sigma 0.75 mg (assumed, within the +/-2 mg rms gradient spec) |
| `NZP_ACC_TC` | `(0.02 * NZP_MG)` | 0.000196133 | double | m/s^2/K | any | assumed | assumed | Residual bias tempco 1 sigma 0.02 mg/K (assumed) |
| `NZP_ACC_SF` | `300.0e-6` | 0.0003 | double | fraction | any | assumed | assumed | Scale-factor error bound 300 ppm (assumed) |
| `NZP_ACC_MIS` | `1.0e-3` | 0.001 | double | rad | any | datasheet | imported | Misalignment +/-1 mrad (datasheet), bound |
| `NZP_ACC_RANGE` | `(10.0 * NZP_G)` | 98.0665 | double | m/s^2 | any | datasheet: STIM300 10 g variant | imported | Input range +/-10 g (STIM300 10 g variant) |
| `NZP_ACC_LSB` | `(2.0e-6 * NZP_G)` | 1.96133e-05 | double | m/s^2 | any | assumed: assumed from 24-bit output | assumed | Output resolution about 2 micro-g (assumed from 24-bit output) |
| `NZP_ALLAN_GM_PEAK` | `0.62` |  | double | - | any | standard: IEEE Std 952-1997 Annex C: Allan deviation of a first-order Gauss-Markov process peaks at 0.62 of its sigma | reviewed | Peak Allan deviation of a Gauss-Markov process / its sigma |
| `NZP_BLADES` | `4.0` |  | double | ? | any | assumed: Rotor vibration environment (assumed light-twin levels, see docs) | assumed | Main-rotor blades: dominant vibration at 4/rev |
| `NZP_HARM2` | `2.0` |  | double | ? | any | assumed: Rotor vibration environment (assumed light-twin levels, see docs) | assumed | Second blade-passage harmonic (8/rev) multiple of N/rev |
| `NZP_VIB_POINTS` | `10` |  | int | ? | (type) | assumed: Rotor vibration environment (assumed light-twin levels, see docs) | assumed | Points of the 4/rev level table |
| `NZP_VIB_SPEEDS` | `{ 0.0, 5.0, 10.0, 15.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70....` |  | double[] | m/s | any | assumed: Rotor vibration environment (assumed light-twin levels, see docs) | assumed | True airspeed of the 4/rev level table |
| `NZP_VIB_LEVELS` | `{ 0.05, 0.07, 0.10, 0.12, 0.10, 0.05, 0.04, 0.05, 0.07, 0...` |  | double[] | ? | any | assumed: levels assumed, of the order of the 0.1 g crew-station criteria of... | assumed | 4/rev vertical acceleration amplitude at the IMU, g: hover, transition peak near 15 m/s, minimum in cruise, rising at high speed |
| `NZP_VIB_GROUND_G` | `0.03` |  | double | g | any | assumed | assumed | 4/rev level on the skids at 100 % NR |
| `NZP_VIB_NR_MIN` | `20.0` |  | double | % | any | assumed | assumed | No rotor vibration below this NR |
| `NZP_VIB_NR_REF` | `100.0` |  | double | % | any | assumed: Rotor vibration environment (assumed light-twin levels, see docs) | assumed | Reference NR of the table |
| `NZP_VIB_X_RATIO` | `0.35` |  | double | ? | any | assumed | assumed | Longitudinal / vertical 4/rev amplitude |
| `NZP_VIB_Y_RATIO` | `0.45` |  | double | ? | any | assumed | assumed | Lateral / vertical 4/rev amplitude |
| `NZP_VIB_X_PHASE` | `(40.0 * NZP_D2R)` | 0.6981317 | double | rad | any | assumed | assumed | Longitudinal phase relative to vertical |
| `NZP_VIB_Y_PHASE` | `(-70.0 * NZP_D2R)` | -1.22173 | double | rad | any | assumed | assumed | Lateral phase relative to vertical |
| `NZP_VIB_8REV_RATIO` | `0.3` |  | double | ? | any | assumed | assumed | 8/rev / 4/rev amplitude |
| `NZP_VIB_1REV_Y_G` | `0.015` |  | double | g | any | assumed | assumed | 1/rev lateral (rotor imbalance after track and balance, ~0.2 in/s) |
| `NZP_VIB_1REV_Z_G` | `0.007` |  | double | g | any | assumed | assumed | 1/rev vertical |
| `NZP_VIB_ANG_REF_G` | `0.08` |  | double | g | any | assumed: Rotor vibration environment (assumed light-twin levels, see docs) | assumed | 4/rev level at which the angular amplitudes below apply |
| `NZP_VIB_ANG_PQ` | `(0.25 * NZP_D2R)` | 0.004363323 | double | rad/s | any | assumed | assumed | 4/rev roll and pitch rate amplitude |
| `NZP_VIB_ANG_R` | `(0.08 * NZP_D2R)` | 0.001396263 | double | rad/s | any | assumed | assumed | 4/rev yaw rate amplitude |
| `NZP_VIB_MOD_SIGMA` | `0.15` |  | double | ? | any | assumed | assumed | Relative amplitude modulation (beating), 1 sigma |
| `NZP_VIB_MOD_TAU` | `2.0` |  | double | s | any | assumed | assumed | Modulation correlation time |
| `NZP_MOUNT_GAIN_SPREAD` | `0.15` |  | double | fraction | any | assumed | assumed | Lane IMU mount transmissibility spread (uniform +/-) |
| `NZP_MOUNT_PHASE_SPREAD` | `(15.0 * NZP_D2R)` | 0.2617994 | double | rad | any | assumed | assumed | Lane IMU mount phase spread at 4/rev (uniform +/-) |
| `NZP_AHRS_HZ` | `100.0` |  | double | Hz | any | standard: ARINC 429 attitude, assumed | imported | Output rate |
| `NZP_AHRS_LEVEL` | `(0.15 * NZP_D2R)` | 0.002617994 | double | rad | any | analysis: Levelling error per power-on, 1 sigma, rad | imported | Levelling error per power-on, 1 sigma |
| `NZP_AHRS_GM` | `(0.05 * NZP_D2R)` | 0.0008726646 | double | rad | any | assumed | assumed | Slow attitude wander, 1 sigma |
| `NZP_AHRS_GM_TAU` | `60.0` |  | double | s | any | assumed | assumed | Wander correlation time |
| `NZP_AHRS_DYN_K` | `0.05` |  | double | rad/rad | any | assumed | assumed | Erection error per unit horizontal accel/g |
| `NZP_AHRS_DYN_SPREAD` | `0.3` |  | double | fraction | any | assumed: AHRS (assumed certified-AHRS class) | assumed | Lane spread of the erection gain (uniform +/-) |
| `NZP_AHRS_DYN_TAU` | `30.0` |  | double | s | any | assumed | assumed | Erection time constant |
| `NZP_AHRS_ACC_TAU` | `1.0` |  | double | s | any | assumed | assumed | Smoothing of the horizontal acceleration |
| `NZP_AHRS_WHITE` | `(0.01 * NZP_D2R)` | 0.0001745329 | double | rad | any | assumed | assumed | Attitude output noise, 1 sigma |
| `NZP_AHRS_DEV_A` | `(0.3 * NZP_D2R)` | 0.005235988 | double | rad | any | assumed | assumed | Residual compass deviation, constant term, 1 sigma |
| `NZP_AHRS_DEV_BC` | `(0.4 * NZP_D2R)` | 0.006981317 | double | rad | any | assumed | assumed | Residual compass deviation, one-cycle terms, 1 sigma |
| `NZP_AHRS_MAG_GM` | `(0.3 * NZP_D2R)` | 0.005235988 | double | rad | any | assumed | assumed | Magnetic disturbance, 1 sigma |
| `NZP_AHRS_MAG_TAU` | `20.0` |  | double | s | any | assumed | assumed | Magnetic disturbance correlation time |
| `NZP_AHRS_HDG_WHITE` | `(0.02 * NZP_D2R)` | 0.0003490659 | double | rad | any | assumed | assumed | Heading output noise, 1 sigma |
| `NZP_AHRS_LSB` | `(180.0 / 32768.0 * NZP_D2R)` | 9.58738e-05 | double | rad | any | standard: ARINC 429 BNR attitude resolution | imported | ARINC 429 BNR attitude resolution (15 bits for 180 deg) |
| `NZP_AIR_HZ` | `32.0` |  | double | Hz | any | standard: ARINC 429 class, assumed | imported | Output rate of the pressure and temperature words |
| `NZP_HALF` | `0.5` |  | double | - | any | definition: q = rho V^2 / 2 | reviewed | Dynamic pressure q = 1/2 rho V^2 |
| `NZP_AIR_HO_V` | `120.0` |  | double | m/s | any | assumed | assumed | "fault air hardover": airspeed read |
| `NZP_AIR_HO_DH` | `2000.0` |  | double | m | any | assumed | assumed | "fault air hardover": altitude error |
| `NZP_RA_HZ` | `50.0` |  | double | Hz | any | assumed | assumed | Output rate |
| `NZP_RA_SKID` | `HELI_REST_HEIGHT` | 1.534 | double | m | any | standard: Radar altimeter (assumed low-range radio altimeter, ED-30 / DO-155 | imported | Radar altimeter antenna height above the ground with the aircraft on its skids (HELI_REST_HEIGHT) |
| `NZP_RA_COS_MIN` | `0.3` |  | double | ? | any | assumed | assumed | Smallest cos(phi) cos(theta) of the slant-range model |
| `NZP_RA_SF` | `0.005` |  | double | fraction | any | assumed: assumed: 2 % at 3 sigma class | assumed | Scale error per unit, 1 sigma |
| `NZP_RA_OFFSET` | `0.1` |  | double | m | any | assumed | assumed | Zero offset per unit, 1 sigma |
| `NZP_RA_WHITE0` | `0.05` |  | double | m | any | assumed | assumed | Noise at zero height, 1 sigma |
| `NZP_RA_WHITE_K` | `0.004` |  | double | fraction of height | any | assumed | assumed | Noise growth with height, 1 sigma |
| `NZP_RA_LSB` | `(0.125 * NZP_FT)` | 0.0381 | double | m | any | standard: ARINC 429 label 164 | imported | Radio-height resolution 0.125 ft (ARINC 429 label 164) |
| `NZP_RA_MAX` | `762.0` |  | double | m | any | standard: Radar altimeter (assumed low-range radio altimeter, ED-30 / DO-155 | imported | Maximum range 2500 ft |
| `NZP_RA_DROP_H` | `600.0` |  | double | m | any | assumed | assumed | Dropouts start this far up the range |
| `NZP_RA_ATT_MAX` | `(40.0 * NZP_D2R)` | 0.6981317 | double | rad | any | assumed | assumed | No track beyond this bank or pitch |
| `NZP_RA_DROP_ATT` | `(25.0 * NZP_D2R)` | 0.4363323 | double | rad | any | assumed | assumed | Dropouts start at this bank or pitch |
| `NZP_RA_DROP_RATE` | `2.0` |  | double | 1/s | any | assumed | assumed | Dropout rate at the edge of the envelope |
| `NZP_RA_DROP_MIN` | `0.1` |  | double | s | any | assumed | assumed | Shortest dropout |
| `NZP_RA_DROP_MAX` | `0.6` |  | double | s | any | assumed | assumed | Longest dropout |
| `NZP_GNSS_EPOCH` | `0.1` |  | double | s | any | datasheet: datasheet maximum update rate | imported | Navigation epoch 10 Hz |
| `NZP_GNSS_COMMON_H` | `1.0` |  | double | m | any | assumed | assumed | Common-mode horizontal error (atmosphere, ephemeris), 1 sigma per axis |
| `NZP_GNSS_COMMON_V` | `2.0` |  | double | m | any | assumed | assumed | Common-mode vertical error, 1 sigma |
| `NZP_GNSS_COMMON_TAU` | `300.0` |  | double | s | any | assumed | assumed | Common-mode correlation time |
| `NZP_GNSS_RX_H` | `0.4` |  | double | m | any | assumed | assumed | Receiver horizontal error, 1 sigma per axis |
| `NZP_GNSS_RX_V` | `0.8` |  | double | m | any | assumed | assumed | Receiver vertical error, 1 sigma |
| `NZP_GNSS_RX_TAU` | `30.0` |  | double | s | any | assumed | assumed | Receiver error correlation time |
| `NZP_GNSS_WHITE_H` | `0.1` |  | double | m | any | assumed | assumed | Epoch-to-epoch horizontal noise, 1 sigma |
| `NZP_GNSS_WHITE_V` | `0.2` |  | double | m | any | assumed | assumed | Epoch-to-epoch vertical noise, 1 sigma |
| `NZP_GNSS_VEL_H` | `0.05` |  | double | m/s | any | datasheet: datasheet 0.05 m/s | imported | Horizontal velocity noise, 1 sigma |
| `NZP_GNSS_VEL_V` | `0.1` |  | double | m/s | any | assumed: assumed 2 x horizontal | assumed | Vertical velocity noise, 1 sigma |
| `NZP_GNSS_MP_HEIGHT` | `20.0` |  | double | m | any | assumed | assumed | Ground multipath below this height |
| `NZP_GNSS_MP_H` | `1.0` |  | double | m | any | assumed | assumed | Multipath horizontal error at the ground, 1 sigma |
| `NZP_GNSS_MP_V` | `1.5` |  | double | m | any | assumed | assumed | Multipath vertical error at the ground, 1 sigma |
| `NZP_GNSS_MP_TAU` | `5.0` |  | double | s | any | assumed | assumed | Multipath correlation time |
| `NZP_GNSS_MP_VEL` | `0.1` |  | double | m/s | any | assumed | assumed | Multipath velocity noise at the ground, 1 sigma |
| `NZP_GNSS_LAT_MIN` | `0.030` | 0.03 | double | s | any | assumed | assumed | Shortest output latency after the epoch |
| `NZP_GNSS_LAT_MAX` | `0.080` | 0.08 | double | s | any | assumed | assumed | Longest output latency after the epoch |
| `NZP_GNSS_OUTAGE_MEAN` | `900.0` |  | double | s | any | assumed | assumed | Mean time between outages per receiver |
| `NZP_GNSS_OUTAGE_MIN` | `0.5` |  | double | s | any | assumed | assumed | Shortest outage |
| `NZP_GNSS_OUTAGE_MAX` | `3.0` |  | double | s | any | assumed | assumed | Longest outage |
| `NZP_GNSS_POS_LSB` | `0.01` |  | double | m | any | assumed | assumed | Position resolution |
| `NZP_ENG_HZ` | `50.0` |  | double | Hz | any | assumed | assumed | Engine data rate |
| `NZP_N1_WHITE` | `0.03` |  | double | % | any | assumed | assumed | N1 pickup jitter, 1 sigma |
| `NZP_N1_LSB` | `0.01` |  | double | % | any | assumed: Engine and rotor sensors (assumed FADEC-class channels) | assumed | N1 resolution |
| `NZP_TOT_TAU` | `0.6` |  | double | s | any | assumed: assumed, exposed junction in hot gas | assumed | TOT thermocouple time constant |
| `NZP_TOT_TAU_SPREAD` | `0.03` |  | double | fraction | any | assumed: Engine and rotor sensors (assumed FADEC-class channels) | assumed | Lane spread of the time constant (uniform +/-) |
| `NZP_TOT_CAL` | `0.0025` |  | double | fraction of reading | any | standard: ASTM E230 type K standard limits 0.75 % at 3 sigma | imported | Thermocouple calibration error, 1 sigma |
| `NZP_TOT_CJC` | `0.5` |  | double | deg C | any | assumed | assumed | Cold-junction compensation error, 1 sigma |
| `NZP_TOT_CJC_TC` | `0.02` |  | double | deg C/K | any | assumed | assumed | Cold-junction error per kelvin of bay temperature from calibration |
| `NZP_TOT_WHITE` | `0.5` |  | double | deg C | any | assumed | assumed | TOT noise, 1 sigma |
| `NZP_TOT_LSB` | `0.25` |  | double | deg C | any | assumed: Engine and rotor sensors (assumed FADEC-class channels) | assumed | TOT resolution |
| `NZP_TQ_WHITE` | `0.3` |  | double | % | any | assumed | assumed | Torque noise, 1 sigma |
| `NZP_TQ_OFFSET` | `0.3` |  | double | % | any | assumed | assumed | Torque offset per channel, 1 sigma |
| `NZP_TQ_LSB` | `0.1` |  | double | % | any | assumed: Engine and rotor sensors (assumed FADEC-class channels) | assumed | Torque resolution |
| `NZP_OIL_WHITE` | `0.02` |  | double | bar | any | assumed | assumed | Oil pressure noise, 1 sigma |
| `NZP_OIL_LSB` | `0.01` |  | double | bar | any | assumed: Engine and rotor sensors (assumed FADEC-class channels) | assumed | Oil pressure resolution |
| `NZP_NR_WHITE` | `0.015` |  | double | % | any | assumed | assumed | Rotor speed pickup jitter, 1 sigma |
| `NZP_NR_LSB` | `0.01` |  | double | % | any | assumed: Engine and rotor sensors (assumed FADEC-class channels) | assumed | Rotor speed resolution |
| `NZP_LVDT_WHITE` | `0.001` |  | double | ? | any | analysis: Position noise, 1 sigma, position units | assumed | Position noise, 1 sigma, position units |
| `NZP_P0` | `101325.0` |  | double | Pa | any | standard: ICAO Doc 7488 | imported | ISA sea-level pressure |
| `NZP_GAMMA` | `1.4` |  | double | - | any | standard: ratio of specific heats of air, 1.4, as in the ISA (ICAO Doc 7488) | reviewed | Ratio of specific heats of air |
| `NZP_R_AIR` | `287.05287` | 287.0529 | double | J/(kg K) | any | standard: ICAO Doc 7488 | imported | Specific gas constant of dry air |
| `NZP_ST_A` | `0.2` |  | double | ? | any | assumed: Pitot-static system (raw pressures; assumed resonant-silicon | assumed | Saint-Venant: (gamma - 1) / 2 |
| `NZP_ST_E` | `3.5` |  | double | ? | any | assumed: Pitot-static system (raw pressures; assumed resonant-silicon | assumed | Saint-Venant: gamma / |
| `NZP_PS_BIAS` | `6.0` |  | double | Pa | any | analysis: Static transducer bias, 1 sigma, Pa | imported | Static transducer bias, 1 sigma |
| `NZP_PS_TC` | `0.25` |  | double | Pa/K | any | assumed | assumed | Static transducer bias tempco, 1 sigma |
| `NZP_PS_WHITE` | `0.25` |  | double | Pa | any | assumed | assumed | Static pressure noise, 1 sigma |
| `NZP_P_LSB` | `0.1` |  | double | Pa | any | assumed: assumed 24-bit digital transducer | assumed | Pressure resolution |
| `NZP_PS_LAG` | `0.25` |  | double | s | any | assumed | assumed | Static line pneumatic lag |
| `NZP_PS_LAG_SPREAD` | `0.05` |  | double | s | any | assumed: Pitot-static system (raw pressures; assumed resonant-silicon | assumed | Lane spread of the static lag (uniform +/-) |
| `NZP_PT_LAG` | `0.1` |  | double | s | any | definition | imported | Pitot line pneumatic lag |
| `NZP_PS_PE` | `0.01` |  | double | ? | any | assumed | assumed | Static-source position error, 1 sigma, fraction of impact pressure |
| `NZP_PS_BETA` | `0.05` |  | double | ? | any | assumed | assumed | Residual static error per radian of sideslip of a cross-plumbed left/right port pair (port asymmetry), 1 sigma, fraction of impact pressure |
| `NZP_DP_WHITE` | `1.5` |  | double | Pa | any | assumed | assumed | Impact-pressure noise, 1 sigma |
| `NZP_DP_OFFSET` | `2.0` |  | double | Pa | any | assumed | assumed | Impact-pressure zero offset, 1 sigma |
| `NZP_PITOT_PE` | `0.01` |  | double | fraction | any | definition | imported | Pitot airspeed position error, 1 sigma |
| `NZP_DW_SPEED` | `15.0` |  | double | m/s | any | assumed: about 30 kt, assumed | assumed | Rotor downwash affects the pitot-static system below this airspeed |
| `NZP_DW_NR` | `50.0` |  | double | % | any | assumed | assumed | Downwash present above this NR |
| `NZP_DW_PS_BIAS` | `18.0` |  | double | Pa | any | assumed: about 1.5 m, assumed | assumed | Hover static error per port, 1 sigma |
| `NZP_DW_PS_GM` | `7.0` |  | double | Pa | any | assumed: about 0.6 m, assumed | assumed | Hover static fluctuation, 1 sigma |
| `NZP_DW_PS_TAU` | `1.5` |  | double | s | any | assumed | assumed | Hover static fluctuation correlation time |
| `NZP_DW_V_BIAS` | `2.0` |  | double | m/s | any | assumed | assumed | Hover pitot error per probe, 1 sigma |
| `NZP_DW_V_GM` | `3.0` |  | double | m/s | any | assumed | assumed | Hover pitot fluctuation, 1 sigma |
| `NZP_DW_V_TAU` | `0.5` |  | double | s | any | assumed | assumed | Hover pitot fluctuation correlation time |
| `NZP_PITOT_HEAT_A` | `4.0` |  | double | A | any | definition | imported | Pitot heater current |
| `NZP_HEAT_WHITE_A` | `0.05` |  | double | A | any | assumed | assumed | Heater current measurement noise, 1 sigma |
| `NZP_ICE_SAT_C` | `5.0` |  | double | deg C | any | assumed: Pitot-static system (raw pressures; assumed resonant-silicon | assumed | Icing possible below this static air temperature |
| `NZP_ICE_RAIN` | `0.05` |  | double | ? | 0 .. 1 | assumed: Pitot-static system (raw pressures; assumed resonant-silicon | assumed | Rain intensity (0..1) counted as visible moisture |
| `NZP_ICE_CLOUD` | `0.5` |  | double | ? | 0 .. 1 | assumed: Pitot-static system (raw pressures; assumed resonant-silicon | assumed | Cloud cover (0..1) counted as visible moisture inside the cloud |
| `NZP_ICE_RATE` | `(1.0 / 60.0)` | 0.01666667 | double | ? | any | assumed | assumed | Ice growth on an unheated probe, fraction of full blockage per s |
| `NZP_ICE_MELT` | `(1.0 / 20.0)` | 0.05 | double | fraction per s | any | assumed | assumed | Ice loss when heated or out of icing |
| `NZP_BLOCK_TAU` | `2.0` |  | double | s | any | assumed | assumed | Leak time constant of a blocked line with the drain open |
| `NZP_WATER_LAG` | `2.0` |  | double | s | any | definition | imported | Pitot line lag with water in the line |
| `NZP_WATER_GM` | `50.0` |  | double | Pa | any | assumed | assumed | Water-in-line pressure disturbance, 1 sigma |
| `NZP_WATER_TAU` | `5.0` |  | double | s | any | assumed | assumed | Water-in-line disturbance correlation time |
| `NZP_TAT_RECOVERY` | `0.98` |  | double | ? | any | assumed | assumed | Recovery factor |
| `NZP_TAT_DHE_C` | `1.0` |  | double | deg C | any | assumed | assumed | De-icing heater error at zero speed |
| `NZP_TAT_DHE_MACH` | `0.3` |  | double | ? | any | assumed | assumed | Mach number at which the heater error has vanished |
| `NZP_TAT_CAL` | `0.1` |  | double | deg C | any | standard: IEC 60751 class A: 0.15 + 0.002 \|T\| at 3 sigma | imported | RTD calibration error, 1 sigma |
| `NZP_TAT_WHITE` | `0.05` |  | double | deg C | any | assumed | assumed | TAT noise, 1 sigma |
| `NZP_TAT_LAG` | `2.0` |  | double | s | any | assumed | assumed | Probe time constant |
| `NZP_TAT_LSB` | `0.25` |  | double | deg C | any | icd: avionics-buses.md section 2, label catalogue (label 211, BNR, 0.25 deg C) | reviewed | TAT resolution 0.25 deg C |
| `NZP_TAT_HEAT_A` | `2.0` |  | double | A | any | assumed | assumed | TAT probe heater current |
| `NZP_TAT_OPEN_C` | `500.0` |  | double | deg C | any | assumed | assumed | Reading of an open-circuit RTD (input clamps high) |
| `NZP_TAT_ICE_C` | `0.0` |  | double | deg C | any | assumed: Air temperature probe (assumed heated platinum-RTD total air | assumed | An iced probe reads the ice temperature |
| `NZP_MAG_HARD` | `100.0` |  | double | nT | any | assumed | assumed | Residual hard iron after compensation, 1 sigma per axis |
| `NZP_MAG_SOFT` | `0.01` |  | double | fraction | any | assumed | assumed | Residual soft iron after compensation, 1 sigma per term |
| `NZP_MAG_ELEC` | `50.0` |  | double | nT | any | assumed | assumed | Disturbance from electrical loads, 1 sigma per axis |
| `NZP_MAG_ELEC_TAU` | `10.0` |  | double | s | any | assumed | assumed | Electrical disturbance correlation time |
| `NZP_MAG_HEATER_NT` | `30.0` |  | double | nT per A along z | any | assumed | assumed | Field of the pitot heater current at the sensor |
| `NZP_MAG_ROTOR` | `30.0` |  | double | nT | any | assumed | assumed | 1/rev rotor disturbance, amplitude |
| `NZP_MAG_WHITE` | `5.0` |  | double | nT | any | datasheet: Honeywell HMR2300 class | imported | Sensor noise, 1 sigma |
| `NZP_MAG_LSB` | `6.7` |  | double | nT | any | datasheet: HMR2300 datasheet | imported | Resolution 67 micro-gauss |
| `NZP_MAG_HZ` | `50.0` |  | double | Hz | any | assumed | assumed | Output rate |
| `NZP_MAG_BIAS_FAULT` | `5000.0` |  | double | nT | any | assumed | assumed | "fault mag bias": a magnetised part near the sensor |
| `NZP_IMU_TEMP_MAX` | `85.0` |  | double | deg C | any | datasheet: STIM300 datasheet | imported | Upper operating temperature |
| `NZP_IMU_TEMP_MIN` | `(-40.0)` |  | double | deg C | any | datasheet: STIM300 datasheet | imported | Lower operating temperature |
| `NZP_IMU_OVERTEMP_RATE` | `0.5` |  | double | deg C/s | any | assumed | assumed | Temperature ramp of the over-temperature fault |
| `NZP_IMU_TEMP_LSB` | `0.01` |  | double | deg C | any | assumed | assumed | Temperature resolution |
| `NZP_INC_R` | `5000.0` |  | double | ohm | any | assumed | assumed | Potentiometer resistance |
| `NZP_INC_BW` | `157.0` |  | double | Hz | any | assumed: Pilot inceptors (assumed 5 kOhm potentiometers, 12-bit ADC) | assumed | Noise bandwidth of the 100 Hz RC input filter (pi/2 x 100 Hz) |
| `NZP_INC_VEXC` | `10.0` |  | double | V | any | assumed | assumed | Potentiometer excitation |
| `NZP_INC_BITS` | `12.0` |  | double | bits | any | assumed: Pilot inceptors (assumed 5 kOhm potentiometers, 12-bit ADC) | assumed | ADC resolution |
| `NZP_INC_ADC_NOISE` | `0.5` |  | double | ? | any | assumed | assumed | ADC input noise, 1 sigma, LSB |
| `NZP_INC_REF_NOISE` | `10.0e-6` | 1e-05 | double | fraction of reading | any | assumed | assumed | ADC reference noise, 1 sigma |
| `NZP_INC_OFFSET` | `0.003` |  | double | fraction of span | any | assumed | assumed | Rigging offset per lane, 1 sigma |
| `NZP_INC_EMI_RATE` | `0.02` |  | double | 1/s | any | assumed | assumed | EMI spike rate per channel |
| `NZP_INC_EMI_MIN` | `0.01` |  | double | fraction of span | any | assumed | assumed | Smallest spike |
| `NZP_INC_EMI_MAX` | `0.05` |  | double | fraction of span | any | assumed | assumed | Largest spike |
| `NZP_INC_EMI_LEN` | `(1.0 / 160.0)` | 0.00625 | double | s | any | assumed: Pilot inceptors (assumed 5 kOhm potentiometers, 12-bit ADC) | assumed | Spike duration: one FCS sample (6.25 ms) |
| `NZP_TREMOR_HZ` | `10.0` |  | double | Hz | any | assumed: Pilot inceptors (assumed 5 kOhm potentiometers, 12-bit ADC) | assumed | Physiological tremor centre frequency |
| `NZP_TREMOR_HZ_SIGMA` | `0.7` |  | double | Hz | any | assumed | assumed | Tremor frequency wander, 1 sigma |
| `NZP_TREMOR_HZ_TAU` | `3.0` |  | double | s | any | assumed | assumed | Tremor frequency correlation time |
| `NZP_TREMOR_HZ_MIN` | `8.0` |  | double | Hz | any | assumed: Pilot inceptors (assumed 5 kOhm potentiometers, 12-bit ADC) | assumed | Tremor band lower edge |
| `NZP_TREMOR_HZ_MAX` | `12.0` |  | double | Hz | any | assumed: Pilot inceptors (assumed 5 kOhm potentiometers, 12-bit ADC) | assumed | Tremor band upper edge |
| `NZP_TREMOR_CYCLIC` | `0.002` |  | double | fraction of half-span | any | assumed | assumed | Tremor at the cyclic, amplitude |
| `NZP_TREMOR_PEDAL` | `0.001` |  | double | ? | any | assumed | assumed | Tremor at the pedals, amplitude |
| `NZP_TREMOR_COLL` | `0.0005` |  | double | ? | any | assumed | assumed | Tremor at the collective, amplitude |
| `NZP_TREMOR_MOD_SIGMA` | `0.5` |  | double | fraction | any | assumed | assumed | Tremor amplitude modulation, 1 sigma |
| `NZP_TREMOR_MOD_TAU` | `1.0` |  | double | s | any | assumed | assumed | Tremor amplitude modulation correlation time |
| `NZP_TREMOR_LAT_PHASE` | `(NZP_PI / 3.0)` | 1.047198 | double | rad | any | assumed | assumed | Phase of the lateral tremor relative to longitudinal |
| `NZP_BIODYN` | `0.0015` |  | double | ? | any | assumed | assumed | 4/rev biodynamic feedthrough at the cyclic at NZP_VIB_ANG_REF_G, amplitude |
| `NZP_BTN_SKEW` | `0.001` |  | double | s | any | assumed | assumed | Largest make-time skew between the poles of one button |
| `NZP_BTN_BOUNCE_MIN_N` | `1` |  | int | count | (type) | assumed | assumed | Fewest extra make edges on press |
| `NZP_BTN_BOUNCE_MAX_N` | `4` |  | int | count | (type) | assumed | assumed | Most extra make edges on press |
| `NZP_BTN_BOUNCE_T0` | `0.0003` |  | double | s | any | assumed | assumed | Earliest bounce edge after the make |
| `NZP_BTN_BOUNCE_T1` | `0.008` |  | double | s | any | assumed | assumed | Latest bounce edge after the make |
| `NZP_BTN_HOLD_MIN` | `0.08` |  | double | s | any | assumed | assumed | Shortest press |
| `NZP_BTN_HOLD_MAX` | `0.25` |  | double | s | any | assumed | assumed | Longest press |
| `NZP_BTN_RELEASE_P` | `0.5` |  | double | ? | any | assumed | assumed | Probability of re-make edges on release |
| `NZP_BTN_RELEASE_MAX_N` | `2` |  | int | count | (type) | design: Most re-make edges on release | imported | Most re-make edges on release |
| `NZP_BTN_RELEASE_T1` | `0.003` |  | double | s | any | assumed | assumed | Latest re-make edge after the release |
| `SENS_BTN_EDGES` | `32` |  | int | count | 8 .. 256 | design | imported | Pending button edges kept per lane (the make, bounce and release edges of presses not yet latched) |
| `NZP_HYD_WHITE` | `0.5` |  | double | bar | any | assumed: assumed 0.2 % of 250 bar FS | assumed | Pressure transducer noise, 1 sigma |
| `NZP_HYD_OFFSET` | `1.0` |  | double | bar | any | assumed | assumed | Pressure transducer offset, 1 sigma |
| `NZP_BUS_WHITE` | `0.05` |  | double | V | any | assumed | assumed | Bus voltage measurement noise, 1 sigma |
| `NZP_BUS_OFFSET` | `0.1` |  | double | V | any | assumed | assumed | Bus voltage measurement offset, 1 sigma |

### params/sim_obstacles.ini

Header `sim/obstacles_params.h`; domain simulator; 44 parameters. Constants of the simulated obstacles (sim/obstacles.c): sizes and defaults of the editor's shapes, the helicopter's collision model, the check rate, the saved sets and the scenario checks. Test equipment, host only.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `OBS_CHANNELS_MAX` | `16` |  | int | count | 1 .. 255 | design | reviewed | Channels in the world at one time (each is two walls and an optional roof) |
| `OBS_JSON_MAX` | `16384u` |  | unsigned | bytes | 1024 .. 1048576 | design | reviewed | Size of the obstacles JSON object of the status message |
| `OBS_NAME_TEXT` | `48` |  | int | bytes | 8 .. 256 | design | reviewed | Longest name of a saved obstacle set, terminating NUL included |
| `OBS_SETS_MAX` | `64` |  | int | count | 1 .. 1024 | design | reviewed | Saved obstacle sets listed in the status message |
| `OBS_PATH_TEXT` | `512` |  | int | bytes | 64 .. 4096 | design | reviewed | Longest folder or file path of a saved obstacle set |
| `OBS_LINE_TEXT` | `256` |  | int | bytes | 64 .. 4096 | design | reviewed | Longest line of a saved obstacle set or of an obs command |
| `OBS_TEXT` | `160` |  | int | bytes | 32 .. 1024 | design | reviewed | Longest description of a collision or of a check result |
| `OBS_FILE_MAX` | `16384` |  | int | bytes | 1024 .. 1048576 | design | reviewed | Largest saved obstacle set file read |
| `OBS_TOKENS` | `24` |  | int | count | 4 .. 64 | design | reviewed | Words of an obs command |
| `OBS_EXT` | `".obs"` |  | string | - |  | definition: obstacle set file format (docs/design/obstacles.md) | reviewed | File name extension of a saved obstacle set |
| `OBS_DIR_DEFAULT` | `"obstacles"` |  | string | - |  | definition: the obstacles/ folder of the repository | reviewed | Folder of the saved obstacle sets when the simulator is not given --obstacles |
| `OBS_HALF` | `0.5` |  | double | - | 0.5 .. 0.5 | definition | reviewed | Ratio of a half length to a length (and of a midpoint to the sum of two points) |
| `OBS_HALF_MIN_M` | `0.5` |  | double | m | 0.1 .. 10.0 | design | reviewed | Smallest half length, half width or radius of an obstacle |
| `OBS_HALF_MAX_M` | `5000.0` |  | double | m | 10.0 .. 100000.0 | icd: the range of hal_obst_t (BP_OBST_SIZE_MAX) | reviewed | Largest half length, half width or radius of an obstacle |
| `OBS_POS_MAX_M` | `4000000.0` |  | double | m | 1000.0 .. 8000000.0 | icd: the range of hal_obst_t (BP_OBST_POS_MAX) | reviewed | Largest distance of an obstacle centre from the origin, north or east, uploaded |
| `OBS_HEIGHT_MAX_M` | `3000.0` |  | double | m | 10.0 .. 10000.0 | design | reviewed | Largest top of an obstacle above the ground at its centre |
| `OBS_HEIGHT_DEFAULT_M` | `60.0` |  | double | m | 1.0 .. 3000.0 | design | reviewed | Height of a block, cylinder or wall when none is given |
| `OBS_WIRE_DIA_M` | `0.025` |  | double | m | 0.005 .. 0.2 | assumed | assumed | Diameter of a wire when none is given |
| `OBS_WIRE_DIA_MIN_M` | `0.003` |  | double | m | 0.001 .. 0.1 | design | reviewed | Thinnest wire |
| `OBS_WIRE_DIA_MAX_M` | `0.2` |  | double | m | 0.01 .. 1.0 | design | reviewed | Thickest wire (thicker: a block or a wall) |
| `OBS_WIRE_HEIGHT_M` | `25.0` |  | double | m | 1.0 .. 300.0 | assumed | assumed | Height of a wire's top above the ground when none is given |
| `OBS_WALL_THICK_M` | `3.0` |  | double | m | 1.0 .. 100.0 | design | reviewed | Thickness of a wall when none is given |
| `OBS_CHANNEL_GAP_M` | `90.0` |  | double | m | 2.0 .. 2000.0 | design | reviewed | Gap between the walls of a channel when none is given |
| `OBS_CHANNEL_GAP_MIN_M` | `2.0` |  | double | m | 1.0 .. 100.0 | design | reviewed | Smallest gap of a channel |
| `OBS_CHANNEL_THICK_M` | `5.0` |  | double | m | 1.0 .. 100.0 | design | reviewed | Thickness of a channel's walls when none is given |
| `OBS_CHANNEL_HEIGHT_M` | `100.0` |  | double | m | 1.0 .. 3000.0 | design | reviewed | Height of a channel's walls when none is given |
| `OBS_ROOF_THICK_M` | `3.0` |  | double | m | 1.0 .. 50.0 | design | reviewed | Thickness of a channel's roof (the roof's top is the walls' top) |
| `OBS_DANGER_MARGIN_M` | `25.0` |  | double | m | 0.0 .. 500.0 | design: display only; the planner's margin is a flight-software parameter | reviewed | Danger margin drawn round the obstacles when the planner does not report its own |
| `OBS_CHECK_STEPS` | `8u` |  | unsigned | steps | 1 .. 1600 | design | reviewed | Simulation steps between two collision checks near an obstacle (8 steps: 200 Hz) |
| `OBS_FAR_STEPS` | `40u` |  | unsigned | steps | 1 .. 1600 | design | reviewed | Simulation steps between two collision checks when every obstacle is farther than OBS_BROAD_M from the reference point (40 steps: 40 Hz) |
| `OBS_BROAD_M` | `12.0` |  | double | m | 8.0 .. 100.0 | design | reviewed | Distance from the reference point to the nearest obstacle beyond which the checks run at the far rate (OBS_FAR_STEPS) |
| `OBS_GOLDEN_ITER` | `26u` |  | unsigned | count | 8 .. 100 | design | reviewed | Golden-section steps of each distance search (along a capsule's axis; across a rotor disc, nested) |
| `OBS_GOLDEN_INV` | `0.6180339887498949` | 0.618034 | double | - | 0.6 .. 0.7 | definition: golden-section search (Kiefer, 1953) | reviewed | Inverse of the golden ratio, (sqrt(5) - 1) / 2: the golden-section search keeps this share of its interval at each step |
| `OBS_CABIN_R_M` | `1.0` |  | double | m | 0.3 .. 3.0 | assumed: H135 class cabin about 1.6 m wide and 1.9 m high | assumed | Radius of the cabin capsule, from the nose to the aft skid cross tube |
| `OBS_CABIN_Z_M` | `0.2` |  | double | m | -2.0 .. 2.0 | assumed | assumed | Height of the cabin capsule's axis on the body z axis (down positive) |
| `OBS_SKID_R_M` | `0.1` |  | double | m | 0.02 .. 0.5 | assumed | assumed | Radius of each skid tube capsule |
| `OBS_BOOM_R_M` | `0.4` |  | double | m | 0.1 .. 2.0 | assumed | assumed | Radius of the tail boom capsule, from the aft cross tube to the stinger |
| `OBS_BOOM_Z_M` | `(-0.2)` |  | double | m | -3.0 .. 2.0 | assumed | assumed | Height of the tail boom's front end on the body z axis (down positive) |
| `OBS_TR_R_M` | `0.6` |  | double | m | 0.2 .. 2.0 | assumed: H135 class ducted tail rotor of about 1 m diameter | assumed | Radius of the tail rotor capsule (ducted rotor with its shroud), at the tail rotor arm |
| `OBS_FIN_TOP_Z_M` | `(-2.2)` |  | double | m | -5.0 .. 0.0 | assumed | assumed | Top of the vertical fin above the tail rotor on the body z axis (down positive) |
| `OBS_AIRBORNE_M` | `3.0` |  | double | m | 0.5 .. 50.0 | design | reviewed | Height of the skids above the ground that counts as airborne for the landing check |
| `OBS_STOPPED_MPS` | `1.0` |  | double | m/s | 0.1 .. 10.0 | design | reviewed | Ground speed below which a landed aircraft counts as stopped for the landing check |
| `OBS_CHECKS_MAX` | `8` |  | int | count | 1 .. 64 | design | reviewed | Checks of one scenario |
| `OBS_LANDED_R_MAX_M` | `10000.0` |  | double | m | 10.0 .. 100000.0 | design | reviewed | Largest radius of a landing check |

### params/sim_pad.ini

Header `sim/pad_params.h`; domain simulator; 151 parameters. Parameters of the native game controller (sim/pad_\*.c): the inceptor mapping shared with the ground station (groundstation/js/input.js, docs/controller.md), the feedback model and the DualSense output formats. Units and sources are given for each value.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `PAD_DEAD` | `0.12` |  | double | fraction of travel | any | icd: input.js DEAD | imported | Stick dead zone |
| `PAD_TRIG_DEAD` | `0.05` |  | double | fraction of travel | any | icd: input.js TRIG_DEAD | imported | Trigger dead zone |
| `PAD_FINE` | `0.35` |  | double | ? | any | assumed | assumed | Stick and pedal gain with L1 held |
| `PAD_COLL_RATE` | `0.5` |  | double | 1/s | any | icd: input.js COLL_RATE_PAD | imported | Collective lever travel per second at full right-stick deflection |
| `PAD_TAKEOVER` | `0.25` |  | double | ? | any | assumed | assumed | Axis movement from its resting position that gives the controller control |
| `PAD_RBRK_HOLD_S` | `1.0` |  | double | s | 0.5 .. 10.0 | icd: input.js RBRK_HOLD_MS | imported | L3 hold time before the rotor brake lever moves (applied or released) |
| `PAD_BACKUP_HOLD_S` | `2.0` |  | double | s | 0.5 .. 10.0 | icd: input.js BACKUP_HOLD_MS | reviewed | Create [View] hold time before the guarded BACKUP FCS switch closes |
| `PAD_ENG_DOWN_HOLD_S` | `1.0` |  | double | s | any | icd: input.js ENG_DOWN_HOLD_MS | imported | D-pad down hold time before the engine switches step down |
| `PAD_LEVER_DETENT` | `0.5` |  | double | ? | 0 .. 1 | icd: input.js TRIANGLE | assumed | Collective lever position of the hold detent, 0..1 |
| `PAD_TRIG_PRESSED` | `0.12` |  | double | ? | any | assumed | assumed | Trigger travel above which L2 / R2 count as pressed buttons |
| `PAD_STOP_RATE_FACTOR` | `0.25` |  | double | fraction | any | assumed | assumed | Lever rate kept while pushing up beyond the soft stop |
| `PAD_STOP_PUSH_RANGE` | `0.05` |  | double | ? | any | assumed | assumed | Lever travel beyond the soft stop at which the push cue is at full level, 0..1 |
| `PAD_DETENT_BAND` | `0.025` |  | double | ? | 0 .. 1 | assumed | assumed | Half-width of the detent band on the lever, 0..1 |
| `PAD_DETENT_RATE_FACTOR` | `0.3` |  | double | fraction | any | assumed | assumed | Lever rate kept inside the detent band |
| `PAD_POLL_HZ` | `200.0` |  | double | Hz | any | assumed | assumed | Controller poll rate |
| `PAD_FEEDBACK_HZ` | `100.0` |  | double | Hz | any | assumed | assumed | Feedback computation rate |
| `PAD_RUMBLE_HZ` | `50.0` |  | double | Hz | any | assumed | assumed | Rumble update rate |
| `PAD_RUMBLE_MS` | `200u` |  | unsigned | ms | (type) | assumed | assumed | Duration of each rumble command |
| `PAD_RUMBLE_EPS` | `0.01` |  | double | ? | any | assumed | assumed | Rumble level change that is sent at once, 0..1 |
| `PAD_MSG_HZ` | `30.0` |  | double | Hz | any | assumed | assumed | Ground station "pad" message rate |
| `PAD_DT_MAX` | `0.1` |  | double | s | any | assumed | assumed | Largest step of the feedback model |
| `PAD_SDL_AXIS_MAX` | `32767.0` |  | double | ? | any | assumed | assumed | Raw axis scale of SDL |
| `PAD_SDL_RUMBLE_MAX` | `65535.0` |  | double | ? | any | assumed | assumed | Rumble scale of SDL |
| `PAD_PULSE_MS` | `300u` |  | unsigned | ms | (type) | assumed | assumed | Test pulse: duration |
| `PAD_PULSE_LEVEL` | `0.25` |  | double | ? | 0 .. 1 | assumed | assumed | Test pulse: low and high motor level, 0..1 |
| `PAD_PROBE_SETTLE_MS` | `600u` |  | unsigned | ms | (type) | assumed | assumed | Probe: time for the backend to find the controllers |
| `PAD_PROBE_TAIL_MS` | `100u` |  | unsigned | ms | (type) | assumed | assumed | Probe: time after the pulse before the reset |
| `PAD_TEST_S` | `1.5` |  | double | s | any | assumed | assumed | `pad test`: duration of the demonstration (rumble pattern, trigger resistance, lightbar) |
| `PAD_TEST_TRIG_STRENGTH` | `6` |  | int | ? | (type) | assumed | assumed | `pad test`: trigger resistance (1..8) |
| `PAD_MSG_LEN` | `4096` |  | int | bytes | (type) | icd: Length of the ground station "pad" message, bytes | imported | Length of the ground station "pad" message |
| `PAD_CMD_WORDS_1` | `2` |  | int | ? | (type) | assumed | assumed | Words read by `pad &lt;sub> &lt;arg>` |
| `PAD_CMD_WORDS_2` | `3` |  | int | ? | (type) | assumed | assumed | Words read by `pad &lt;sub> &lt;arg1> &lt;arg2>` |
| `PAD_MAX_DEVS` | `8` |  | int | count | (type) | assumed | assumed | Most controllers listed |
| `PAD_NAME_LEN` | `64` |  | int | ? | (type) | assumed | assumed | Length of a controller name |
| `PAD_TEXT_LEN` | `24` |  | int | ? | (type) | assumed | assumed | Length of a short text |
| `PAD_ERR_LEN` | `160` |  | int | ? | (type) | assumed | assumed | Length of an error text |
| `PAD_VEC` | `3` |  | int | ? | (type) | assumed | assumed | Vector components (x, y, z) |
| `PAD_Z` | `2` |  | int | - | (type) | assumed | assumed | Index of the z (down) component |
| `PAD_ENGINES` | `2` |  | int | ? | (type) | assumed | assumed | Engines |
| `PAD_HYD` | `2` |  | int | ? | (type) | assumed | assumed | Hydraulic systems |
| `PAD_LANES` | `3` |  | int | ? | (type) | assumed | assumed | Flight control lanes |
| `PAD_TRIGGERS` | `2` |  | int | ? | (type) | assumed | assumed | Triggers |
| `PAD_RIGHT` | `1` |  | int | - | (type) | assumed | assumed | Index of the right trigger |
| `PAD_NOISES` | `2` |  | int | ? | (type) | analysis: Filtered noise signals of the buffet | assumed | Filtered noise signals of the buffet |
| `PAD_PAT_SLOTS` | `4` |  | int | ? | (type) | assumed | assumed | Concurrent rumble patterns |
| `PAD_G` | `9.80665` |  | double | m/s^2 | any | standard: standard acceleration of gravity, 3rd CGPM (1901) | reviewed | Standard gravity |
| `PAD_ROTOR_R` | `5.1` |  | double | m | any | assumed | assumed | Main rotor radius |
| `PAD_ROTOR_SIGMA` | `0.075` |  | double | ? | any | assumed | assumed | Main rotor solidity |
| `PAD_OMEGA0` | `41.5` |  | double | rad/s | any | assumed | assumed | Main rotor speed at 100 % |
| `PAD_RHO0` | `1.225` |  | double | kg/m^3 | any | standard | imported | Sea-level air density |
| `PAD_VH` | `11.5` |  | double | m/s | any | assumed | assumed | Hover induced velocity |
| `PAD_TWO_PI` | `6.283185307179586` | 6.283185 | double | rad | any | definition: 2 pi, a full turn in radians | reviewed | Two pi |
| `PAD_PCT` | `100.0` |  | double | % | any | definition | imported | Percent per unit |
| `PAD_SEAT_HP_HZ` | `0.5` |  | double | Hz | any | assumed | assumed | Seat vibration: high-pass corner of the accelerations |
| `PAD_SEAT_K_VERT` | `0.18` |  | double | ? | any | assumed | assumed | Seat vibration: low motor level per m/s^2 of high-passed vertical acceleration |
| `PAD_SEAT_K_LAT` | `0.12` |  | double | ? | any | assumed | assumed | Seat vibration: high motor level per m/s^2 of high-passed lateral acceleration |
| `PAD_SEAT_TAU` | `0.08` |  | double | s | any | assumed | assumed | Seat vibration: envelope decay time constant |
| `PAD_VIB_1R_BASE` | `0.08` |  | double | in/s | any | assumed | assumed | Own drive-train estimate: 1/rev vibration at rest |
| `PAD_VIB_1R_SPEED` | `0.05` |  | double | in/s | any | assumed | assumed | Own estimate: 1/rev growth at PAD_VIB_V_REF |
| `PAD_VIB_NR_BASE` | `0.15` |  | double | in/s | any | assumed | assumed | Own estimate: N/rev vibration at rest |
| `PAD_VIB_NR_SPEED` | `0.35` |  | double | in/s | any | assumed | assumed | Own estimate: N/rev growth at PAD_VIB_V_REF and 1 g |
| `PAD_VIB_V_REF` | `70.0` |  | double | m/s | any | assumed | assumed | Own estimate: reference airspeed of the growth terms |
| `PAD_VIB_V_MAX` | `1.5` |  | double | ? | any | assumed | assumed | Own estimate: largest airspeed ratio used |
| `PAD_MS_PER_S` | `1000.0` |  | double | ms/s | any | definition: 1 s = 1000 ms | reviewed | Milliseconds per second |
| `PAD_VIB_TR_BASE` | `0.1` |  | double | in/s | any | assumed | assumed | Own estimate: tail drive vibration |
| `PAD_K_1R` | `0.6` |  | double | ? | any | assumed | assumed | Motor level per in/s of 1/rev vibration |
| `PAD_K_NR` | `0.35` |  | double | ? | any | assumed | assumed | Motor level per in/s of N/rev vibration |
| `PAD_K_TR` | `0.3` |  | double | ? | any | assumed | assumed | Motor level per in/s of tail drive vibration |
| `PAD_ETL_V` | `11.5` |  | double | m/s | any | assumed | assumed | Translational lift shudder: centre airspeed |
| `PAD_ETL_HALF` | `3.5` |  | double | m/s | any | assumed | assumed | Translational lift shudder: half-width |
| `PAD_ETL_LEVEL` | `0.35` |  | double | ? | any | assumed | assumed | Translational lift shudder: peak low motor level |
| `PAD_VRS_ONSET` | `0.35` |  | double | ? | any | assumed | assumed | Vortex ring buffet: descent onset, fraction of PAD_VH (0.35 vh, 4 m/s) |
| `PAD_VRS_FULL` | `0.75` |  | double | ? | any | assumed | assumed | Vortex ring buffet: full descent, fraction of PAD_VH (0.75 vh) |
| `PAD_VRS_SPD_FULL` | `0.3` |  | double | fraction of PAD_VH | any | assumed | assumed | Vortex ring buffet: airspeed below which it is full |
| `PAD_VRS_SPD_CLEAR` | `0.9` |  | double | fraction of PAD_VH | any | assumed | assumed | Vortex ring buffet: airspeed above which there is none |
| `PAD_VRS_LEVEL` | `0.8` |  | double | ? | any | assumed | assumed | Vortex ring buffet: peak level |
| `PAD_BUFFET_TAU` | `0.05` |  | double | s | any | analysis: Buffet noise filter time constant, s | imported | Buffet noise filter time constant |
| `PAD_STALL_CT0` | `0.13` |  | double | ? | any | analysis: Retreating blade stall: blade loading limit CT/sigma at zero... | assumed | Retreating blade stall: blade loading limit CT/sigma at zero advance ratio |
| `PAD_STALL_CT_MU` | `0.15` |  | double | ? | any | assumed | assumed | Retreating blade stall: limit reduction per unit advance ratio |
| `PAD_STALL_MU_MIN` | `0.2` |  | double | ? | any | assumed | assumed | Retreating blade stall: advance ratio below which there is none |
| `PAD_STALL_ONSET` | `0.9` |  | double | fraction of the limit | any | assumed | assumed | Retreating blade stall: onset |
| `PAD_STALL_FULL` | `1.1` |  | double | fraction of the limit | any | assumed | assumed | Retreating blade stall: full |
| `PAD_STALL_LEVEL` | `0.8` |  | double | ? | any | assumed | assumed | Retreating blade stall: peak level |
| `PAD_TURB_K` | `0.06` |  | double | ? | any | assumed | assumed | Turbulence: high motor level per m/s^2 of change of the turbulence and gust velocity |
| `PAD_ENG_WHINE` | `0.12` |  | double | ? | any | assumed | assumed | Engine start: high motor whine at idle N1 |
| `PAD_ENG_IDLE_N1` | `62.0` |  | double | % | any | assumed | assumed | Engine start: N1 of ground idle |
| `PAD_RUNUP_NR` | `0.45` |  | double | fraction of NR | any | assumed | assumed | Rotor run-up: centre of the shake hump |
| `PAD_RUNUP_HALF` | `0.15` |  | double | fraction of NR | any | assumed | assumed | Rotor run-up: half-width of the hump |
| `PAD_RUNUP_LEVEL` | `0.3` |  | double | ? | any | assumed | assumed | Rotor run-up: hump level |
| `PAD_NR_TURNING` | `0.1` |  | double | fraction | any | assumed | assumed | Rotor turning: NR above which the rotor vibration is felt |
| `PAD_TD_K` | `0.3` |  | double | ? | any | assumed | assumed | Touchdown: level per m/s of sink rate |
| `PAD_TD_MIN` | `0.15` |  | double | ? | any | assumed | assumed | Touchdown: smallest level |
| `PAD_TD_HARD` | `2.5` |  | double | m/s | any | assumed | assumed | Hard landing: sink rate |
| `PAD_SLIDE_K` | `0.08` |  | double | ? | any | assumed | assumed | Ground slide: high motor level per m/s of ground speed on the skids |
| `PAD_SLIDE_MIN` | `0.3` |  | double | m/s | any | assumed | assumed | Ground slide: ground speed below which there is none |
| `PAD_FLAMEOUT_N1` | `50.0` |  | double | % | any | assumed | assumed | Engine flame-out pattern: N1 above which a loss of combustion is a flame-out |
| `PAD_CLICK_LO` | `0.2` |  | double | ? | any | assumed | assumed | Detent click: low and high motor level |
| `PAD_CLICK_HI` | `0.6` |  | double | ? | any | assumed | assumed | Detent click: high motor level |
| `PAD_CLICK_S` | `0.035` |  | double | s | any | assumed | assumed | Detent click: duration |
| `PAD_STOP_KNOCK_HZ` | `8.0` |  | double | Hz | any | assumed | assumed | Soft stop knock: rate |
| `PAD_STOP_LO` | `0.3` |  | double | ? | any | assumed | assumed | Soft stop knock: low motor level at the start of the push and its growth to full push |
| `PAD_STOP_LO_GROW` | `0.4` |  | double | ? | any | assumed | assumed | Soft stop knock: growth to full push |
| `PAD_SHAKER_HZ` | `10.0` |  | double | Hz | any | assumed | assumed | Shaker: rattle rate |
| `PAD_SHAKER_HI` | `0.35` |  | double | ? | any | assumed | assumed | Shaker: high motor level at onset |
| `PAD_SHAKER_GROW` | `0.55` |  | double | ? | any | assumed | assumed | Shaker: growth to full |
| `PAD_SHAKER_LO_SHARE` | `0.3` |  | double | ? | any | assumed | assumed | Shaker: low motor share of the level |
| `PAD_HALF` | `0.5` |  | double | - | any | definition: half of a cycle | reviewed | Half of a cycle |
| `PAD_MOTOR_DEADBAND` | `0.03` |  | double | ? | any | assumed | assumed | Rumble below this level is sent as 0 |
| `PAD_RNG_A` | `1664525u` |  | unsigned | ? | (type) | assumed | assumed | Noise generator: multiplier and increment |
| `PAD_RNG_C` | `1013904223u` |  | unsigned | ? | (type) | assumed | assumed | Noise generator: increment |
| `PAD_RNG_SEED` | `12345u` |  | unsigned | ? | (type) | assumed | assumed | Noise generator: seed |
| `PAD_RNG_SHIFT` | `8u` |  | unsigned | bit | (type) | assumed | assumed | Noise generator: low bits dropped |
| `PAD_RNG_SCALE` | `(1.0 / 16777216.0)` | 5.960464e-08 | double | ? | any | assumed | assumed | Noise generator: scale of the remaining 24 bits to 0..1 |
| `PAD_TRIG_BYTES` | `11` |  | int | bytes | (type) | assumed | assumed | Bytes of a trigger effect block |
| `PAD_TRIG_ZONES` | `10` |  | int | ? | (type) | assumed | assumed | Trigger zones |
| `PAD_TRIG_STRENGTH_MAX` | `8` |  | int | ? | (type) | assumed | assumed | Largest trigger effect strength (1..8) |
| `PAD_TRIG_BITS` | `3` |  | int | bits | (type) | assumed | assumed | Bits per zone strength in the packed field |
| `PAD_BYTE_BITS` | `8` |  | int | bits | (type) | definition | imported | Bits in a byte |
| `PAD_TRIG_MODE_OFF` | `0x05u` | 5 | unsigned | - | (type) | assumed | assumed | Effect mode: off |
| `PAD_TRIG_MODE_FEEDBACK` | `0x21u` | 33 | unsigned | - | (type) | assumed | assumed | Effect mode: resistance with a strength per zone |
| `PAD_TRIG_MODE_VIBRATION` | `0x26u` | 38 | unsigned | - | (type) | assumed | assumed | Effect mode: vibration with an amplitude per zone and a frequency |
| `PAD_TRIG_FREQ_BYTE` | `9` |  | int | - | (type) | assumed | assumed | Vibration effect: byte of the frequency |
| `PAD_TRIG_ZONE_BYTE` | `1` |  | int | - | (type) | assumed | assumed | Byte of the zone mask (two bytes, little-endian) in a trigger effect |
| `PAD_TRIG_FORCE_BYTE` | `3` |  | int | - | (type) | assumed | assumed | Byte of the packed strengths (four bytes, little-endian) in a trigger effect |
| `PAD_TRIG_FORCE_BYTES` | `4` |  | int | bytes | (type) | assumed | assumed | Bytes of the packed strengths |
| `PAD_TRIG_SHAKER_HZ` | `25u` |  | unsigned | Hz | (type) | assumed | assumed | Trigger vibration frequency for the shaker |
| `PAD_TRIG_STOP_STRENGTH` | `8` |  | int | ? | (type) | assumed | assumed | Soft stop strength (1..8) on a collective trigger |
| `PAD_TRIG_DETENT_STRENGTH` | `5` |  | int | ? | (type) | assumed | assumed | Detent strength (1..8) on a collective trigger |
| `PAD_DS5_SIZE` | `47` |  | int | bytes | (type) | assumed | assumed | DualSense effects packet (SDL_SendGamepadEffect): size |
| `PAD_DS5_ENABLE1` | `0` |  | int | - | (type) | assumed | assumed | Byte: enable bits 1 |
| `PAD_DS5_ENABLE2` | `1` |  | int | - | (type) | assumed | assumed | Byte: enable bits 2 |
| `PAD_DS5_MIC_LED` | `8` |  | int | - | (type) | assumed | assumed | Byte: mute LED mode |
| `PAD_DS5_RIGHT_TRIG` | `10` |  | int | - | (type) | assumed | assumed | Byte: right trigger effect |
| `PAD_DS5_LEFT_TRIG` | `21` |  | int | - | (type) | assumed | assumed | Byte: left trigger effect |
| `PAD_DS5_PLAYER` | `43` |  | int | - | (type) | assumed | assumed | Byte: player LEDs |
| `PAD_DS5_EN_RIGHT` | `0x04u` | 4 | unsigned | - | (type) | assumed | assumed | Enable bit: right trigger effect |
| `PAD_DS5_EN_LEFT` | `0x08u` | 8 | unsigned | - | (type) | assumed | assumed | Enable bit: left trigger effect |
| `PAD_DS5_EN_MIC` | `0x01u` | 1 | unsigned | - | (type) | assumed | assumed | Enable bit: mute LED |
| `PAD_DS5_EN_PLAYER` | `0x10u` | 16 | unsigned | - | (type) | assumed | assumed | Enable bit: player LEDs |
| `PAD_MW_FLASH_HZ` | `2.0` |  | double | Hz | any | assumed | assumed | MASTER WARNING lightbar flash rate |
| `PAD_PLAYER_LANE_A` | `0x02u` | 2 | unsigned | ? | (type) | assumed | assumed | Player LED of lane A, B, C |
| `PAD_PLAYER_LANE_B` | `0x04u` | 4 | unsigned | ? | (type) | assumed | assumed | Player LED of lane B |
| `PAD_PLAYER_LANE_C` | `0x08u` | 8 | unsigned | ? | (type) | assumed | assumed | Player LED of lane C |
| `PAD_RGB` | `3` |  | int | ? | (type) | assumed | assumed | Colour channels |
| `PAD_INTENSITY_DEFAULT` | `0.7` |  | double | ? | any | assumed | assumed | Default master intensity, 0..1 |
| `PAD_PEDAL_FEEL_DEFAULT` | `2` |  | int | ? | (type) | assumed | assumed | Default pedal trigger resistance |
| `PAD_SETTINGS_FILE` | `"controller.cfg"` |  | string | - |  | assumed | assumed | Settings file name in the NVM folder |
| `PAD_LINE_LEN` | `160` |  | int | ? | (type) | assumed | assumed | Longest settings line |
| `PAD_PATH_LEN` | `260` |  | int | ? | (type) | assumed | assumed | Longest path |
| `PAD_VIRT_PRESS_S` | `0.1` |  | double | s | 0.02 .. 1.0 | design | assumed | How long "pad press &lt;button>" holds the button when no time is given |
| `PAD_VIRT_HOLD_MAX_S` | `60.0` |  | double | s | 1.0 .. 3600.0 | design | assumed | Longest press of "pad press &lt;button> &lt;s>" |

### params/sim_phys.ini

Header `sim/phys_params.h`; domain simulator; 46 parameters. Mathematical and physical constants, unit conversions and random-number generator constants shared by the simulator models (sim/heli.c, sim/world.c, sim/sensors.c, sim/drivetrain.c, sim/noise.c).

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `PHYS_PI` | `3.14159265358979323846` | 3.141593 | double | - | 3.14159 .. 3.1416 | definition | imported | pi |
| `PHYS_TWO_PI` | `(2.0 * PHYS_PI)` | 6.283185 | double | rad | 6.2831 .. 6.2832 | definition | imported | One revolution |
| `PHYS_D2R` | `(PHYS_PI / 180.0)` | 0.01745329 | double | rad/deg | 0.0174 .. 0.0175 | definition | imported | Degrees to radians |
| `PHYS_DEG_REV` | `360.0` |  | double | deg | 360.0 .. 360.0 | definition | imported | Degrees in one revolution (headings are wrapped to 0 .. 360) |
| `PHYS_DEG_HALF_REV` | `180.0` |  | double | deg | 180.0 .. 180.0 | definition | imported | Degrees in half a revolution (the wind blows towards its direction "from" + 180 deg) |
| `PHYS_PERCENT` | `100.0` |  | double | % | 100.0 .. 100.0 | definition | imported | Per cent of a ratio of 1 (rotor speed, gas generator speed, torque) |
| `PHYS_S_PER_US` | `1.0e-6` | 1e-06 | double | s/us | 1.0e-6 .. 1.0e-6 | definition: SI prefix micro | imported | Microseconds to seconds |
| `PHYS_MS_PER_S` | `1000.0` |  | double | ms/s | 1000.0 .. 1000.0 | definition: SI prefix milli | imported | Milliseconds in one second |
| `PHYS_US_PER_MS` | `1000u` |  | unsigned | us/ms | 1000 .. 1000 | definition: SI prefixes | imported | Microseconds in one millisecond (integer times of the backplane) |
| `PHYS_US_PER_S` | `1000000u` |  | unsigned | us/s | 1000000 .. 1000000 | definition: SI prefix micro | imported | Microseconds in one second (integer times of the backplane) |
| `PHYS_S_PER_MIN` | `60.0` |  | double | s/min | 60.0 .. 60.0 | definition: SI Brochure table 8 (non-SI units accepted for use with the SI) | imported | Seconds in one minute |
| `PHYS_S_PER_H` | `3600.0` |  | double | s/h | 3600.0 .. 3600.0 | definition: SI Brochure table 8 (non-SI units accepted for use with the SI) | imported | Seconds in one hour |
| `PHYS_G0` | `9.80665` |  | double | m/s^2 | 9.80665 .. 9.80665 | standard: ISO 80000-3 (3rd CGPM, 1901); ICAO Doc 7488/3 | imported | Standard acceleration of gravity |
| `PHYS_RHO0` | `1.225` |  | double | kg/m^3 | 1.225 .. 1.225 | standard: ICAO Doc 7488/3, table of sea-level values | imported | ISA air density at mean sea level |
| `PHYS_T0_K` | `288.15` |  | double | K | 288.15 .. 288.15 | standard: ICAO Doc 7488/3 | imported | ISA temperature at mean sea level |
| `PHYS_C_TO_K` | `273.15` |  | double | K | 273.15 .. 273.15 | definition: SI Brochure 2.3.1, t/deg C = T/K - 273.15 | imported | Kelvin temperature of 0 deg C |
| `PHYS_T0_C` | `(PHYS_T0_K - PHYS_C_TO_K)` | 15.0 | double | deg C | 15.0 .. 15.0 | standard: ICAO Doc 7488/3 | imported | ISA temperature at mean sea level in degrees Celsius |
| `PHYS_LAPSE` | `0.0065` |  | double | K/m | 0.0065 .. 0.0065 | standard: ICAO Doc 7488/3 | imported | ISA temperature gradient of the troposphere (temperature falls 6.5 K per km) |
| `PHYS_K_BOLTZMANN` | `1.380649e-23` |  | double | J/K | 1.380649e-23 .. 1.380649e-23 | standard: CODATA 2018 recommended values (BIPM SI Brochure, 9th edition, 2019) | imported | Boltzmann constant (exact since the 2019 redefinition of the SI units) |
| `PHYS_ISA_DELTA_K` | `2.25577e-5` | 2.25577e-05 | double | 1/m | 2.2557e-5 .. 2.2558e-5 | standard: ICAO Doc 7488/3 (derived from the gradient and sea-level temperature) | imported | Coefficient of the troposphere pressure ratio delta = (1 - k h)^n |
| `PHYS_ISA_DELTA_EXP` | `5.25588` |  | double | - | 5.2558 .. 5.2559 | standard: ICAO Doc 7488/3 (derived from g0, R and the gradient) | imported | Exponent of the troposphere pressure ratio delta = (1 - k h)^n |
| `SIM_XS32_A` | `13` |  | int | bits | 13 .. 13 | definition: G. Marsaglia, Xorshift RNGs, Journal of Statistical Software 8(14), 2003 | imported | First left shift of the 32-bit xorshift generator (x ^= x &lt;&lt; a) |
| `SIM_XS32_B` | `17` |  | int | bits | 17 .. 17 | definition: G. Marsaglia, Xorshift RNGs, Journal of Statistical Software 8(14), 2003 | imported | Right shift of the 32-bit xorshift generator (x ^= x >> b) |
| `SIM_XS32_C` | `5` |  | int | bits | 5 .. 5 | definition: G. Marsaglia, Xorshift RNGs, Journal of Statistical Software 8(14), 2003 | imported | Second left shift of the 32-bit xorshift generator (x ^= x &lt;&lt; c) |
| `SIM_XS32_DROP` | `8` |  | int | bits | 8 .. 8 | design | imported | Low bits of the 32-bit state dropped to make a uniform number: the top 24 bits are kept |
| `SIM_XS32_SCALE` | `16777216.0` |  | double | - | 16777216.0 .. 16777216.0 | definition | imported | 2^24: the kept 24 bits divided by it give a uniform number in [0, 1) |
| `SIM_XS32_MID` | `0.5` |  | double | - | 0.5 .. 0.5 | design | imported | Offset of the kept 24 bits to the middle of their interval, so that the uniform number is in (0, 1) and never 0 (drivetrain.c) |
| `SIM_UNIFORM_MID` | `0.5` |  | double | - | 0.5 .. 0.5 | design | imported | Middle of the unit interval: u - SIM_UNIFORM_MID is uniform in -0.5 .. 0.5 for u uniform in 0 .. 1 |
| `SIM_U11_SPAN` | `2.0` |  | double | - | 2.0 .. 2.0 | definition | imported | Width of the interval -1 .. 1: SIM_U11_SPAN u - 1 is uniform in -1 .. 1 for u uniform in 0 .. 1 |
| `SIM_GAUSS_U_MIN` | `1e-12` |  | double | - | 1e-15 .. 1e-9 | design | imported | Added to the uniform number before its logarithm in the Box-Muller transform (no log(0)) |
| `SIM_BOX_MULLER_K` | `2.0` |  | double | - | 2.0 .. 2.0 | definition: G. E. P. Box and M. E. Muller, Annals of Mathematical Statistics 29(2), 1958; polar form G. Marsaglia and T. A. Bray, SIAM Review 6(3), 1964 | imported | Factor of the Box-Muller transform z = sqrt(-K ln u1) cos(2 pi u2), and of its polar form z = u sqrt(-K ln s / s) |
| `SIM_SM64_GAMMA` | `0x9E3779B97F4A7C15uLL` | 11400714819323198485 | unsigned long long | - | (type) | definition: G. L. Steele, D. Lea and C. H. Flood, Fast splittable pseudorandom number generators, OOPSLA 2014 | imported | Increment of the splitmix64 generator (2^64 divided by the golden ratio, odd) |
| `SIM_SM64_SHIFT1` | `30` |  | int | bits | 30 .. 30 | definition: S. Vigna, splitmix64.c (public domain reference code, prng.di.unimi.it) | imported | First right shift of the splitmix64 finaliser |
| `SIM_SM64_MUL1` | `0xBF58476D1CE4E5B9uLL` | 13787848793156543929 | unsigned long long | - | (type) | definition: S. Vigna, splitmix64.c (public domain reference code, prng.di.unimi.it) | imported | First multiplier of the splitmix64 finaliser |
| `SIM_SM64_SHIFT2` | `27` |  | int | bits | 27 .. 27 | definition: S. Vigna, splitmix64.c (public domain reference code, prng.di.unimi.it) | imported | Second right shift of the splitmix64 finaliser |
| `SIM_SM64_MUL2` | `0x94D049BB133111EBuLL` | 10723151780598845931 | unsigned long long | - | (type) | definition: S. Vigna, splitmix64.c (public domain reference code, prng.di.unimi.it) | imported | Second multiplier of the splitmix64 finaliser |
| `SIM_SM64_SHIFT3` | `31` |  | int | bits | 31 .. 31 | definition: S. Vigna, splitmix64.c (public domain reference code, prng.di.unimi.it) | imported | Last right shift of the splitmix64 finaliser |
| `SIM_STREAM_TAG` | `0x5EED5EEDu` | 1592614637 | unsigned | - | (type) | design | imported | Second word mixed with the seed of a stream (nz_seed) |
| `SIM_XS64_A` | `12` |  | int | bits | 12 .. 12 | definition: S. Vigna, An experimental exploration of Marsaglia's xorshift generators, scrambled, ACM Transactions on Mathematical Software 42(4), 2016 | imported | First right shift of the xorshift64\* generator (x ^= x >> a) |
| `SIM_XS64_B` | `25` |  | int | bits | 25 .. 25 | definition: S. Vigna, ACM Transactions on Mathematical Software 42(4), 2016 | imported | Left shift of the xorshift64\* generator (x ^= x &lt;&lt; b) |
| `SIM_XS64_C` | `27` |  | int | bits | 27 .. 27 | definition: S. Vigna, ACM Transactions on Mathematical Software 42(4), 2016 | imported | Second right shift of the xorshift64\* generator (x ^= x >> c) |
| `SIM_XS64_MUL` | `0x2545F4914F6CDD1DuLL` | 2685821657736338717 | unsigned long long | - | (type) | definition: S. Vigna, ACM Transactions on Mathematical Software 42(4), 2016 | imported | Output multiplier of the xorshift64\* generator |
| `SIM_XS64_STATE0` | `SIM_XS64_MUL` | 2685821657736338717 | unsigned long long | - | 1 .. 18446744073709551615 | design | imported | State used when a seed mixes to 0 (the generator state must never be 0) |
| `SIM_XS64_DROP` | `11` |  | int | bits | 11 .. 11 | definition: IEEE 754 binary64 has a 53-bit significand | imported | Low bits dropped from the 64-bit output, keeping the 53 bits of a binary64 mantissa |
| `SIM_XS64_SCALE` | `9007199254740992.0` | 9.007199e+15 | double | - | 9007199254740992.0 .. 9007199254740992.0 | definition | imported | 2^53: the kept 53 bits divided by it give a uniform number in [0, 1) |
| `SIM_ROUND_HALF` | `0.5` |  | double | - | 0.5 .. 0.5 | definition | imported | Half a step: floor(x / lsb + SIM_ROUND_HALF) rounds x to the nearest step (quantisation) |

### params/sim_route_plan.ini

Header `sim/route_plan_params.h`; domain simulator; 29 parameters. Constants of the simulator's flight planning (sim/route_plan.c): minimum safe altitudes from the terrain grids, the climb-out and descent checks, performance and fuel.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `RPL_CORRIDOR_M` | `8000.0` |  | double | m | 500.0 .. 20000.0 | standard: ICAO Annex 2, Rules of the Air, 5.1.2 (IFR minimum levels) | reviewed | Distance either side of a leg (and round the waypoints between legs) in which the highest terrain sets the leg's minimum safe altitude |
| `RPL_CLR_M` | `300.0` |  | double | m | 50.0 .. 1000.0 | standard: ICAO Annex 2, Rules of the Air, 5.1.2 b) | reviewed | Clearance above the highest terrain of the corridor, outside mountainous areas |
| `RPL_CLR_MTN_M` | `600.0` |  | double | m | 50.0 .. 1500.0 | standard: ICAO Annex 2, Rules of the Air, 5.1.2 a) | reviewed | Clearance above the highest terrain of the corridor over high terrain and in mountainous areas |
| `RPL_RELIEF_M` | `900.0` |  | double | m | 100.0 .. 3000.0 | standard: ICAO Doc 8168 (PANS-OPS) Volume II, definitions, mountainous area | reviewed | Change of terrain elevation that makes an area mountainous |
| `RPL_CHUNK_M` | `9250.0` |  | double | m | 1000.0 .. 20000.0 | design: mission-planning.md section 2 | reviewed | Length of the pieces of a leg whose corridor is searched for the highest and lowest terrain |
| `RPL_STEP_M` | `60.0` |  | double | m | 10.0 .. 500.0 | design: mission-planning.md section 2 | reviewed | Spacing of the points of the corridor looked at, along and across the leg |
| `RPL_COVER_MIN` | `0.995` |  | double | - | 0.5 .. 1.0 | design: mission-planning.md section 2 | reviewed | Part of a leg's corridor the terrain grids must hold for the leg to be given a minimum safe altitude |
| `RPL_MSA_ROUND_M` | `10.0` |  | double | m | 1.0 .. 100.0 | design: mission-planning.md section 2 | reviewed | A minimum safe altitude is rounded up to a multiple of this |
| `RPL_TERM_CORRIDOR_M` | `1000.0` |  | double | m | 100.0 .. 8000.0 | assumed | assumed | Distance either side of the climb-out and of the approach path in which the terrain is checked against them |
| `RPL_DEP_MOC` | `0.008` |  | double | m/m | 0.0 .. 0.05 | standard: ICAO Doc 8168 (PANS-OPS) Volume II, departure procedures | reviewed | Clearance of the climb-out above the terrain, per metre flown from the departure |
| `RPL_TERM_CLR_M` | `150.0` |  | double | m | 30.0 .. 600.0 | standard: ICAO Doc 8168 (PANS-OPS) Volume II, approach segments | reviewed | Largest clearance asked under the climb-out and the approach path |
| `RPL_APP_CLR_FRAC` | `0.5` |  | double | - | 0.1 .. 0.9 | assumed | assumed | Clearance asked under the approach path, as a part of its height above the landing point |
| `RPL_DEP_SKIP_M` | `1000.0` |  | double | m | 0.0 .. 5000.0 | assumed | assumed | Distance from the departure at which the check of the climb-out begins |
| `RPL_APP_SKIP_M` | `300.0` |  | double | m | 0.0 .. 2000.0 | assumed | assumed | Distance from the landing point at which the check of the approach path begins |
| `RPL_PROFILE_STEP_M` | `250.0` |  | double | m | 50.0 .. 2000.0 | design: mission-planning.md section 3 | reviewed | Length of the pieces of the climb-out and of the approach checked against the terrain |
| `RPL_GA_CLR_M` | `50.0` |  | double | m | 15.0 .. 300.0 | assumed | assumed | Clearance over the highest terrain under the go-around racetracks, for the go-around terrain minimum |
| `RPL_GA_WIND_MS` | `20.0` |  | double | m/s | 0.0 .. 40.0 | assumed | assumed | Wind assumed for the size of the go-around racetracks whose terrain is checked |
| `RPL_PERF_HEIGHT_M` | `300.0` |  | double | m | 50.0 .. 1000.0 | design: mission-planning.md section 4 | reviewed | Height above the model's ground at which the cruise and the climb are trimmed |
| `RPL_HOVER_HEIGHT_M` | `30.0` |  | double | m | 5.0 .. 200.0 | design: mission-planning.md section 4 | reviewed | Height above the ground of the hover trimmed at the departure and at the destination |
| `RPL_MARGIN_MIN` | `5.0` |  | double | % | 0.0 .. 50.0 | assumed | assumed | Smallest power margin (power available less power required, % of the available) for a flight condition to count as flyable |
| `RPL_M_PER_KM` | `1000.0` |  | double | m/km | 1000 .. 1000 | definition | reviewed | Metres per kilometre |
| `RPL_W_PER_KW` | `1000.0` |  | double | W/kW | 1000 .. 1000 | definition | reviewed | Watts per kilowatt |
| `RPL_SPD_STEP` | `5.0` |  | double | m/s | 1.0 .. 20.0 | design: mission-planning.md section 4 | reviewed | Step in which a slower cruise speed is tried when the power does not allow the planned one |
| `RPL_SPD_MIN` | `30.0` |  | double | m/s | 10.0 .. 75.0 | design: mission-planning.md section 4 | reviewed | Lowest cruise speed tried when the power does not allow the planned one |
| `RPL_FUEL_TO_S` | `180.0` |  | double | s | 0.0 .. 1800.0 | assumed | assumed | Start, taxi and take-off allowance: this time at the fuel flow of the hover at the departure |
| `RPL_FUEL_LAND_S` | `120.0` |  | double | s | 0.0 .. 1800.0 | assumed | assumed | Landing allowance: this time at the fuel flow of the hover at the destination |
| `RPL_S_PER_H` | `3600.0` |  | double | s/h | 3600.0 .. 3600.0 | definition | reviewed | Seconds in an hour |
| `RPL_S_PER_MIN` | `60.0` |  | double | s/min | 60.0 .. 60.0 | definition | reviewed | Seconds in a minute |
| `RPL_HALF_DIV` | `2.0` |  | double | - | 2.0 .. 2.0 | definition | reviewed | Divisor of a mean of two values |

### params/sim_scenario.ini

Header `sim/scenario_params.h`; domain simulator; 30 parameters. Constants of the simulator's scenario files (sim/scenario.c): library and text sizes, directive limits and the limits of a start condition. Test equipment, host only.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `SCN_MAX` | `64` |  | int | count | 1 .. 1024 | design | imported | Scenarios in the library (more files are not loaded) |
| `SCN_LINES` | `40` |  | int | count | 1 .. 1024 | design | imported | Setup lines (env, geo) and timed events of one scenario, each |
| `SCN_CMD` | `128` |  | int | bytes | 16 .. 4096 | design | imported | Longest command of a scenario line or of a timed command, with its terminating NUL |
| `SCN_ID_TEXT` | `40` |  | int | bytes | 8 .. 256 | design | imported | Longest scenario identifier (file name without .scn), with its terminating NUL |
| `SCN_NAME_TEXT` | `96` |  | int | bytes | 16 .. 1024 | design | imported | Longest title, with its terminating NUL |
| `SCN_CATEGORY_TEXT` | `24` |  | int | bytes | 8 .. 256 | design | imported | Longest category (group in the ground station), with its terminating NUL |
| `SCN_DESC_TEXT` | `480` |  | int | bytes | 32 .. 4096 | design | imported | Longest description (desc lines joined), with its terminating NUL |
| `SCN_LINE_TEXT` | `512` |  | int | bytes | 64 .. 4096 | design | imported | Longest line of a scenario file, with its terminating NUL (a longer line is an error) |
| `SCN_TOKENS` | `24` |  | int | count | 4 .. 256 | design | imported | Most words of a scenario line (more are ignored) |
| `SCN_FILE_MAX` | `32768` |  | int | bytes | 1024 .. 1048576 | design | imported | Largest scenario file read (the rest is ignored) |
| `SCN_PATH_TEXT` | `512` |  | int | bytes | 64 .. 4096 | design | imported | Longest path of a scenario file, with its terminating NUL |
| `SCN_ERR_TEXT` | `160` |  | int | bytes | 32 .. 1024 | design | imported | Size of the error text of a scenario that does not parse |
| `SCN_KEY_TEXT` | `16` |  | int | bytes | 8 .. 64 | design | imported | Longest key of a start condition (n, e, height, hdg, speed, vs), with its terminating NUL |
| `SCN_TIME_TEXT` | `32` |  | int | bytes | 8 .. 64 | design | imported | Longest first time of a time window (`at T1..T2`), with its terminating NUL |
| `SCN_JOIN_EXTRA` | `2u` |  | unsigned | bytes | 2 .. 2 | definition | imported | Room each word needs when words are joined into a command, besides its own characters: the separating space and the terminating NUL |
| `SCN_EXT` | `".scn"` |  | string | - |  | definition: scenario file format (sim/scenario.h) | imported | File name extension of a scenario file |
| `SCN_ORDER_DEFAULT` | `50` |  | int | - | 0 .. 999 | definition: scenario file format (sim/scenario.h) | imported | Position of a scenario in its category when the file has no order line |
| `SCN_ORDER_MAX` | `999.0` |  | double | - | 0 .. 999 | definition: scenario file format (sim/scenario.h) | imported | Largest position given by an order line |
| `SCN_ORDER_WORDS` | `2` |  | int | count | 2 .. 2 | definition: scenario file format (sim/scenario.h) | imported | Words of an order line: order and the position |
| `SCN_AT_COMMAND` | `2` |  | int | - | 2 .. 2 | definition: scenario file format (sim/scenario.h) | imported | Position of the first word of the command in an `at &lt;time> &lt;command>` line |
| `SCN_AT_WORDS_MIN` | `(SCN_AT_COMMAND + 1)` | 3 | int | count | 3 .. 3 | definition: scenario file format (sim/scenario.h) | imported | Fewest words of an at line: at, the time and a one-word command |
| `SCN_TIME_MAX_S` | `36000.0` |  | double | s | 1 .. 86400 | design | imported | Latest time of a timed command after the release |
| `SCN_RANK_OTHER` | `99` |  | int | - | 5 .. 1000 | design | imported | Sort rank of a category that is not one of the known ones (Normal, Emergencies, Systems, Weather, Training): after them |
| `SCN_AIR_HEIGHT_M` | `30.0` |  | double | m | 3 .. 3000 | design | imported | Height of an air start without height= |
| `SCN_POS_MAX_M` | `2000000.0` |  | double | m | 0 .. inf | design | imported | Largest distance north (n=) or east (e=) of a start from the origin |
| `SCN_TURN_DEG` | `360.0` |  | double | deg | 360 .. 360 | definition | imported | Degrees in a full turn (hdg= is wrapped to 0 .. 360) |
| `SCN_HEIGHT_MIN_M` | `3.0` |  | double | m | 0 .. 3000 | design | imported | Lowest height of an air start (height=) |
| `SCN_HEIGHT_MAX_M` | `3000.0` |  | double | m | 3 .. inf | design | imported | Highest height of an air start (height=) |
| `SCN_SPEED_MAX_MPS` | `75.0` |  | double | m/s | 0 .. inf | design | imported | Highest speed of an air start (speed=) |
| `SCN_VS_MAX_MPS` | `8.0` |  | double | m/s | 0 .. inf | design | imported | Largest vertical speed of an air start (vs=), up or down |

### params/sim_server.ini

Header `sim/server_params.h`; domain simulator; 80 parameters. Constants of the simulator's HTTP and WebSocket server for the ground station (sim/server.c): connection limits and buffer sizes, the HTTP status codes it answers with (RFC 9110), the WebSocket framing of RFC 6455 and the SHA-1 (FIPS 180-4) and base64 (RFC 4648) of the WebSocket handshake. Test equipment, host only.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `SERVER_MAX_CLIENTS` | `32` |  | int | count | 1 .. 60 | design | assumed | Largest number of simultaneous connections (WebSockets and HTTP requests) |
| `SRV_LISTEN_BACKLOG` | `(SERVER_MAX_CLIENTS)` | 32 | int | count | 1 .. 128 | design | imported | Connections the operating system queues before the server accepts them (listen backlog) |
| `SRV_DEFAULT_PORT` | `8080` |  | int | - | 1 .. 65535 | icd: docs/icd/ground-station-protocol.md, Transport | imported | TCP port of the ground station when --port is not given (http://localhost:8080/) |
| `SRV_PORT_SEARCH` | `20` |  | int | count | 1 .. 1000 | design | assumed | Ports tried, from SRV_DEFAULT_PORT up, when --port is not given and the default port is in use |
| `SRV_APP_URL` | `"/api/app"` |  | string | - |  | icd: docs/icd/ground-station-protocol.md, AZOS app | assumed | Path of the app endpoint: GET the instance (process ID, port), POST "open &lt;page>" (ui open) |
| `SRV_APP_REPLY_MAX` | `512` |  | int | bytes | 128 .. 8192 | design | assumed | Largest answer of the app endpoint |
| `SRV_IN_MAX` | `(64u * 1024u)` | 65536 | unsigned | bytes | 4096 .. 16777216 | design | imported | Receive buffer of each connection: one HTTP request (header and body) or the WebSocket frames not processed yet |
| `SRV_MSG_MAX` | `(64u * 1024u)` | 65536 | unsigned | bytes | 512 .. 16777216 | design | imported | Longest WebSocket message kept after joining its fragments (the rest is dropped) |
| `SRV_OUT_INITIAL` | `65536u` |  | unsigned | bytes | 1024 .. 16777216 | design | imported | First size of a connection's send buffer; it doubles when a message does not fit |
| `SRV_OUT_GROWTH` | `2u` |  | unsigned | - | 2 .. 16 | design | imported | Factor by which a send buffer grows when a message does not fit |
| `SRV_OUT_DROP` | `(8u * 1024u * 1024u)` | 8388608 | unsigned | bytes | 65536 .. 1073741824 | design | imported | Unsent data above which a WebSocket client that does not read is dropped |
| `SRV_ROOT_TEXT` | `512` |  | int | bytes | 16 .. 4096 | design | imported | Longest path of the folder served (--root), with its terminating NUL |
| `SRV_URL_TEXT` | `512` |  | int | bytes | 16 .. 4096 | design | imported | Longest URL path of a request kept, with its terminating NUL |
| `SRV_FILE_PATH` | `(SRV_ROOT_TEXT + SRV_URL_TEXT)` | 1024 | int | bytes | 32 .. 8192 | design | imported | Longest file path served: the root folder followed by the URL path |
| `SRV_HEADER_TEXT` | `256` |  | int | bytes | 128 .. 4096 | design | imported | Size of the response header of a file or of an error |
| `SRV_METHOD_TEXT` | `8` |  | int | bytes | 4 .. 64 | design | imported | Longest HTTP method word kept, with its terminating NUL (GET, POST, OPTIONS) |
| `SRV_REQUEST_FIELDS` | `2` |  | int | count | 2 .. 2 | standard: RFC 9112 section 3 (method SP request-target SP HTTP-version) | imported | Fields read from the request line: the method and the URL |
| `SRV_WS_KEY_TEXT` | `128` |  | int | bytes | 32 .. 1024 | design | imported | Longest Sec-WebSocket-Key header value kept, with its terminating NUL |
| `SRV_UPGRADE_TEXT` | `64` |  | int | bytes | 16 .. 1024 | design | imported | Longest Upgrade header value kept, with its terminating NUL |
| `SRV_ACCEPT_INPUT` | `256` |  | int | bytes | 64 .. 1024 | design | imported | Size of the text hashed for Sec-WebSocket-Accept: the client's key followed by SRV_WS_GUID |
| `SRV_ACCEPT_TEXT` | `64` |  | int | bytes | 29 .. 1024 | design | imported | Size of the Sec-WebSocket-Accept value: the base64 text of a SHA-1 digest (28 characters) and its terminating NUL |
| `SRV_RESPONSE_TEXT` | `256` |  | int | bytes | 128 .. 1024 | design | imported | Size of the 101 Switching Protocols response |
| `SRV_MS_PER_S` | `1000` |  | int | ms/s | 1000 .. 1000 | definition | imported | Milliseconds per second |
| `SRV_US_PER_MS` | `1000` |  | int | us/ms | 1000 .. 1000 | definition | imported | Microseconds per millisecond |
| `SRV_WINSOCK_MAJOR` | `2` |  | int | - | 2 .. 2 | standard: Microsoft Windows Sockets 2 API, WSAStartup (version 2.2) | imported | Major version of the Windows Sockets interface requested from WSAStartup |
| `SRV_WINSOCK_MINOR` | `2` |  | int | - | 0 .. 2 | standard: Microsoft Windows Sockets 2 API, WSAStartup (version 2.2) | imported | Minor version of the Windows Sockets interface requested from WSAStartup |
| `SRV_HTTP_OK` | `200` |  | int | - | 100 .. 599 | standard: RFC 9110 section 15.3.1 | imported | HTTP status OK: the request succeeded |
| `SRV_HTTP_BAD_REQUEST` | `400` |  | int | - | 100 .. 599 | standard: RFC 9110 section 15.5.1 | imported | HTTP status Bad Request: the request is malformed |
| `SRV_HTTP_FORBIDDEN` | `403` |  | int | - | 100 .. 599 | standard: RFC 9110 section 15.5.4 | imported | HTTP status Forbidden: a path outside the served folder, or an API request from another site |
| `SRV_HTTP_NOT_FOUND` | `404` |  | int | - | 100 .. 599 | standard: RFC 9110 section 15.5.5 | imported | HTTP status Not Found: no such file |
| `SRV_HTTP_NOT_ALLOWED` | `405` |  | int | - | 100 .. 599 | standard: RFC 9110 section 15.5.6 | imported | HTTP status Method Not Allowed: a method other than GET for a file |
| `SRV_HTTP_TOO_LARGE` | `413` |  | int | - | 100 .. 599 | standard: RFC 9110 section 15.5.14 | imported | HTTP status Content Too Large: a request body over GTILES_BODY_MAX |
| `SRV_HTTP_HEADER_TOO_LARGE` | `431` |  | int | - | 100 .. 599 | standard: RFC 6585 section 5 | imported | HTTP status Request Header Fields Too Large: a request header that fills SRV_IN_MAX |
| `SRV_HTTP_UNAVAILABLE` | `503` |  | int | - | 100 .. 599 | standard: RFC 9110 section 15.6.4 | imported | HTTP status Service Unavailable: the endpoint cannot serve the request now |
| `SRV_WS_FIN` | `0x80` | 128 | int | - | 0 .. 255 | standard: RFC 6455 section 5.2 | imported | FIN bit of header byte 0: last fragment of a message |
| `SRV_WS_OPCODE_MASK` | `0x0F` | 15 | int | - | 0 .. 255 | standard: RFC 6455 section 5.2 | imported | Opcode bits of header byte 0 |
| `SRV_WS_MASKED` | `0x80` | 128 | int | - | 0 .. 255 | standard: RFC 6455 section 5.2 | imported | MASK bit of header byte 1: the payload is masked (every client-to-server frame) |
| `SRV_WS_LEN_MASK` | `0x7Fu` | 127 | unsigned | - | 0 .. 255 | standard: RFC 6455 section 5.2 | imported | Payload length bits of header byte 1 |
| `SRV_WS_LEN16` | `126u` |  | unsigned | - | 126 .. 126 | standard: RFC 6455 section 5.2 | imported | Payload length code for a 16-bit extended length; shorter payloads have their length in the 7 bits |
| `SRV_WS_LEN64` | `127u` |  | unsigned | - | 127 .. 127 | standard: RFC 6455 section 5.2 | imported | Payload length code for a 64-bit extended length |
| `SRV_WS_LEN16_LIMIT` | `65536u` |  | unsigned | bytes | 65536 .. 65536 | standard: RFC 6455 section 5.2 | imported | Payload lengths below this fit the 16-bit extended length |
| `SRV_WS_HEAD` | `2u` |  | unsigned | bytes | 2 .. 2 | standard: RFC 6455 section 5.2 | imported | Bytes of the basic frame header (header bytes 0 and 1) |
| `SRV_WS_EXT16_BYTES` | `2u` |  | unsigned | bytes | 2 .. 2 | standard: RFC 6455 section 5.2 | imported | Bytes of the 16-bit extended length |
| `SRV_WS_EXT64_BYTES` | `8u` |  | unsigned | bytes | 8 .. 8 | standard: RFC 6455 section 5.2 | imported | Bytes of the 64-bit extended length |
| `SRV_WS_HEAD16` | `(SRV_WS_HEAD + SRV_WS_EXT16_BYTES)` | 4 | unsigned | bytes | 4 .. 4 | standard: RFC 6455 section 5.2 | imported | Bytes of a frame header with a 16-bit extended length (without masking key) |
| `SRV_WS_HEAD64` | `(SRV_WS_HEAD + SRV_WS_EXT64_BYTES)` | 10 | unsigned | bytes | 10 .. 10 | standard: RFC 6455 section 5.2 | imported | Bytes of a frame header with a 64-bit extended length (without masking key): the longest header the server sends |
| `SRV_WS_MASK_BYTES` | `4u` |  | unsigned | bytes | 4 .. 4 | standard: RFC 6455 section 5.3 | imported | Bytes of the masking key of a client frame |
| `SRV_WS_CLOSE_ECHO` | `2u` |  | unsigned | bytes | 2 .. 2 | standard: RFC 6455 section 5.5.1 | imported | Bytes of a close frame's payload echoed in the reply: the 2-byte status code |
| `SRV_WS_OP_CONT` | `0x0` | 0 | int | - | 0 .. 15 | standard: RFC 6455 section 5.2 and 11.8 | imported | WebSocket opcode: continuation frame |
| `SRV_WS_OP_TEXT` | `0x1` | 1 | int | - | 0 .. 15 | standard: RFC 6455 section 5.2 and 11.8 | imported | WebSocket opcode: text frame |
| `SRV_WS_OP_BINARY` | `0x2` | 2 | int | - | 0 .. 15 | standard: RFC 6455 section 5.2 and 11.8 | imported | WebSocket opcode: binary frame |
| `SRV_WS_OP_CLOSE` | `0x8` | 8 | int | - | 0 .. 15 | standard: RFC 6455 section 5.2 and 11.8 | imported | WebSocket opcode: connection close |
| `SRV_WS_OP_PING` | `0x9` | 9 | int | - | 0 .. 15 | standard: RFC 6455 section 5.2 and 11.8 | imported | WebSocket opcode: ping |
| `SRV_WS_OP_PONG` | `0xA` | 10 | int | - | 0 .. 15 | standard: RFC 6455 section 5.2 and 11.8 | imported | WebSocket opcode: pong |
| `SRV_WS_GUID` | `"258EAFA5-E914-47DA-95CA-C5AB0DC85B11"` |  | string | - |  | standard: RFC 6455 section 1.3 | imported | GUID appended to the client's key before hashing it for Sec-WebSocket-Accept |
| `SRV_SHA1_DIGEST` | `20u` |  | unsigned | bytes | 20 .. 20 | standard: FIPS 180-4 section 6.1 | imported | Bytes of a SHA-1 message digest (160 bits) |
| `SRV_SHA1_WORDS` | `5` |  | int | count | 5 .. 5 | standard: FIPS 180-4 section 6.1 | imported | 32-bit words of the SHA-1 hash value (H0 to H4) |
| `SRV_SHA1_H` | `{ 0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E...` |  | unsigned[] | - | (type) | standard: FIPS 180-4 section 5.3.1 | imported | Initial hash value H0 to H4 |
| `SRV_SHA1_K` | `{ 0x5A827999, 0x6ED9EBA1, 0x8F1BBCDC, 0xCA62C1D6 }` |  | unsigned[] | - | (type) | standard: FIPS 180-4 section 4.2.1 | imported | Round constants, one per stage of SRV_SHA1_STAGE_ROUNDS rounds |
| `SRV_SHA1_BLOCK` | `64u` |  | unsigned | bytes | 64 .. 64 | standard: FIPS 180-4 section 5.1.1 | imported | Bytes of a message block (512 bits) |
| `SRV_SHA1_BLOCK_WORDS` | `16` |  | int | count | 16 .. 16 | standard: FIPS 180-4 section 6.1.2 | imported | 32-bit words of a message block |
| `SRV_SHA1_LEN_BYTES` | `8u` |  | unsigned | bytes | 8 .. 8 | standard: FIPS 180-4 section 5.1.1 | imported | Bytes of the message length (in bits) at the end of the padded message |
| `SRV_SHA1_PAD` | `0x80u` | 128 | unsigned | - | 0 .. 255 | standard: FIPS 180-4 section 5.1.1 | imported | First padding byte: a 1 bit, then zeros |
| `SRV_SHA1_WORD_BYTES` | `4u` |  | unsigned | bytes | 4 .. 4 | standard: FIPS 180-4 section 3.1 | imported | Bytes of a word (big-endian) |
| `SRV_SHA1_WORD_BITS` | `32` |  | int | bits | 32 .. 32 | standard: FIPS 180-4 section 2.1 | imported | Bits of a word |
| `SRV_SHA1_ROUNDS` | `80` |  | int | count | 80 .. 80 | standard: FIPS 180-4 section 6.1.2 | imported | Rounds of the compression function, and words of the message schedule |
| `SRV_SHA1_STAGE_ROUNDS` | `20` |  | int | count | 20 .. 20 | standard: FIPS 180-4 section 4.1.1 | imported | Rounds of each stage (same function and round constant) |
| `SRV_SHA1_PARITY_FIRST` | `(SRV_SHA1_STAGE_ROUNDS)` | 20 | int | - | 20 .. 20 | standard: FIPS 180-4 section 4.1.1 | imported | First round of the first Parity stage (rounds 20 to 39) |
| `SRV_SHA1_MAJ_FIRST` | `(2 * SRV_SHA1_STAGE_ROUNDS)` | 40 | int | - | 40 .. 40 | standard: FIPS 180-4 section 4.1.1 | imported | First round of the Maj stage (rounds 40 to 59) |
| `SRV_SHA1_MAJ_END` | `(3 * SRV_SHA1_STAGE_ROUNDS)` | 60 | int | - | 60 .. 60 | standard: FIPS 180-4 section 4.1.1 | imported | First round after the Maj stage (the second Parity stage, rounds 60 to 79) |
| `SRV_SHA1_TAP_A` | `3` |  | int | words | 3 .. 3 | standard: FIPS 180-4 section 6.1.2 | imported | Message schedule: W(t) uses W(t - 3) |
| `SRV_SHA1_TAP_B` | `8` |  | int | words | 8 .. 8 | standard: FIPS 180-4 section 6.1.2 | imported | Message schedule: W(t) uses W(t - 8) |
| `SRV_SHA1_TAP_C` | `14` |  | int | words | 14 .. 14 | standard: FIPS 180-4 section 6.1.2 | imported | Message schedule: W(t) uses W(t - 14) |
| `SRV_SHA1_TAP_D` | `16` |  | int | words | 16 .. 16 | standard: FIPS 180-4 section 6.1.2 | imported | Message schedule: W(t) uses W(t - 16) |
| `SRV_SHA1_ROT_A` | `5` |  | int | bits | 5 .. 5 | standard: FIPS 180-4 section 6.1.2 | imported | Left rotation of the working variable a in a round |
| `SRV_SHA1_ROT_B` | `30` |  | int | bits | 30 .. 30 | standard: FIPS 180-4 section 6.1.2 | imported | Left rotation of the working variable b in a round |
| `SRV_B64_IN_BYTES` | `3u` |  | unsigned | bytes | 3 .. 3 | standard: RFC 4648 section 4 | imported | Bytes encoded by each group of characters |
| `SRV_B64_OUT_CHARS` | `4u` |  | unsigned | count | 4 .. 4 | standard: RFC 4648 section 4 | imported | Characters of each group |
| `SRV_B64_BITS` | `6` |  | int | bits | 6 .. 6 | standard: RFC 4648 section 4 | imported | Bits encoded by each character |
| `SRV_B64_MASK` | `63u` |  | unsigned | - | 63 .. 63 | standard: RFC 4648 section 4 | imported | Mask of the bits of one character (2^6 - 1) |

### params/sim_status.ini

Header `sim/status_params.h`; domain simulator; 38 parameters. Constants of the simulator's main loop and of its messages to the ground station (sim/sitl_main.c, sim/os_json.c): rates, buffer and text sizes, unit conversions and the OS view limits. Test equipment, host only.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `ST_FRAME_HZ` | `30.0` |  | double | Hz | 1 .. 100 | icd: docs/icd/ground-station-protocol.md (schema rate_hz) | imported | Rate of the frame messages (every signal's value) to the ground station |
| `ST_STATUS_HZ` | `4.0` |  | double | Hz | 0.5 .. 30 | icd: docs/icd/ground-station-protocol.md | imported | Rate of the status messages (modes, lanes, faults, weather, OS view) |
| `ST_BUS_HZ` | `5.0` |  | double | Hz | 0.5 .. 30 | icd: docs/icd/ground-station-protocol.md | imported | Rate of the bus monitor messages while the BUS tab watches a lane |
| `ST_MAX_STEPS` | `400u` |  | unsigned | count | 1 .. 100000 | design | imported | Most simulation steps run in one pass of the main loop |
| `ST_DT_MAX_S` | `0.1` |  | double | s | 0.001 .. 1 | design | imported | Longest real time counted between two passes of the main loop |
| `ST_S_PER_NS` | `1e-09` |  | double | s/ns | 1e-09 .. 1e-09 | definition | imported | Seconds per nanosecond (POSIX clock) |
| `ST_MS_PER_S` | `1000.0` |  | double | ms/s | 1000 .. 1000 | definition | imported | Milliseconds per second |
| `ST_EXIT_USAGE` | `2` |  | int | - | 2 .. 2 | definition: exit status 2 for incorrect usage (Bash builtins, GNU tools) | imported | Exit status of azos_sitl for a wrong command line or an unknown --scenario |
| `ST_PATH_TEXT` | `260` |  | int | bytes | 64 .. 4096 | definition: MAX_PATH of the Win32 API | imported | Longest folder path azos_sitl creates for the lane NVM, with its terminating NUL |
| `ST_URL_TEXT` | `64` |  | int | bytes | 32 .. 256 | design | imported | Size of the ground station address opened in the browser (http://localhost:&lt;port>/) |
| `ST_SHELL_TEXT` | `128` |  | int | bytes | 64 .. 1024 | design | imported | Size of the command that opens the browser on Linux and macOS |
| `ST_CMD_TOKENS` | `12` |  | int | count | 4 .. 64 | design | imported | Words of a ground station command looked at by the main loop's own commands (sim, scn list); the whole line goes on to sim_command (CMD_TOKENS_MAX words) |
| `ST_NUM_FIXED_ABOVE` | `1.0e5` | 100000.0 | double | - | 1.0e3 .. 1.0e9 | design | reviewed | Values from this size up are sent with two decimals instead of six significant digits |
| `ST_JSON_INITIAL` | `(128u * 1024u)` | 131072 | unsigned | bytes | 1024 .. 16777216 | design | imported | First size of the message buffer (it doubles when a message does not fit) |
| `ST_JSON_GROWTH` | `2u` |  | unsigned | - | 2 .. 2 | design | imported | Factor by which the message buffer grows |
| `ST_JSON_CTRL_END` | `0x20u` | 32 | unsigned | - | 32 .. 32 | standard: RFC 8259 section 7 (control characters U+0000 to U+001F must be escaped) | imported | First character code that a JSON string may hold unescaped; codes below are written as \\u00XX |
| `ST_SIGNAL_NAME_TEXT` | `48` |  | int | bytes | 16 .. 256 | design | imported | Longest signal name built in the schema (act.&lt;actuator>.&lt;channel>.&lt;field>), with its terminating NUL |
| `ST_GROUP_TEXT` | `24` |  | int | bytes | 16 .. 256 | design | imported | Size of a signal group name built for each lane ("Raw sensors A") |
| `ST_LANE_GROUP_TEXT` | `8` |  | int | bytes | 8 .. 256 | design | imported | Size of the signal group name of a lane ("Lane A") |
| `ST_INJECTED_TEXT` | `96` |  | int | bytes | 32 .. 1024 | design | imported | Size of one line of the status message's list of injected failures |
| `ST_RIG_TEXT` | `32` |  | int | bytes | 16 .. 256 | design | imported | Size of the rigging text of the status message (actuator and position) |
| `ST_CBIT_JSON` | `32768` |  | int | bytes | 1024 .. 1048576 | design | imported | Size of the bus CBIT list of the status message (busmon_cbit_json) |
| `ST_NOISE_JSON` | `2048` |  | int | bytes | 256 .. 65536 | design | imported | Size of the sensor noise settings of the status message (sensors_json) |
| `ST_PI` | `3.14159265358979323846` | 3.141593 | double | - | 3.14159 .. 3.1416 | definition | imported | Pi |
| `ST_DEG_PER_RAD` | `(180.0 / ST_PI)` | 57.29578 | double | deg/rad | 57.29 .. 57.3 | definition | imported | Degrees per radian (angles are sent in degrees) |
| `ST_TURN_DEG` | `360.0` |  | double | deg | 360 .. 360 | definition | imported | Degrees in a full turn |
| `ST_WRAP_OFFSET_DEG` | `(2.0 * ST_TURN_DEG)` | 720.0 | double | deg | 720 .. 720 | definition | imported | Two full turns added to a heading before it is wrapped to 0 .. 360 deg, so that fmod sees a positive angle for any heading down to -720 deg |
| `ST_G0` | `9.80665` |  | double | m/s^2 | 9.80665 .. 9.80665 | standard: 3rd CGPM (1901), standard acceleration of gravity gn | imported | Standard acceleration of gravity (load factor nz in g) |
| `ST_ISA_LAPSE_K_PER_M` | `0.0065` |  | double | K/m | 0.0065 .. 0.0065 | standard: ICAO Doc 7488/3, Manual of the ICAO Standard Atmosphere (troposphere) | imported | Temperature lapse rate of the ISA troposphere (outside air temperature at the aircraft from the temperature at the field) |
| `ST_KILO` | `1000.0` |  | double | - | 1000 .. 1000 | definition | imported | SI prefix kilo (N to kN, W to kW) |
| `ST_PCT10_PER_PCT` | `10.0` |  | double | - | 10 .. 10 | icd: apps/fcs/include/fcs_types.h, msg_tlm_t cpu_pct10 in 0.1 % | imported | Tenths of a percent per percent (lane CPU load in the telemetry, cpu_pct10) |
| `ST_WF_TO_KGH` | `DT_FF_MAX_KGH` | 200.0 | double | kg/h | 0 .. inf | design: DT_FF_MAX_KGH (params/sim_drivetrain.ini) | imported | Fuel flow shown for a fuel demand (wf) of 1 of the FCS engine telemetry |
| `ST_BYPASS1_BIT` | `1` |  | int | - | 1 .. 1 | icd: docs/icd/ground-station-protocol.md (act.&lt;actuator>.bypass: bit 0, half 1) | imported | Bit of bypass valve 1 in the signal act.&lt;actuator>.bypass |
| `ST_BYPASS2_BIT` | `2` |  | int | - | 2 .. 2 | icd: docs/icd/ground-station-protocol.md (act.&lt;actuator>.bypass: bit 1, half 2) | imported | Bit of bypass valve 2 in the signal act.&lt;actuator>.bypass |
| `OS_JSON_CAP` | `(128u * 1024u)` | 131072 | unsigned | bytes | 4096 .. 16777216 | design | imported | Size of each OS view text buffer (os_config message, os array of the status message) |
| `OS_JSON_FAULTS` | `12u` |  | unsigned | count | 1 .. 256 | design | imported | Records of each lane's RAM fault log given in the status message |
| `OS_JSON_NVM_FAULTS` | `6u` |  | unsigned | count | 1 .. 256 | design | imported | Records of each lane's NVM fault log (kept across resets) given in the status message |
| `OS_JSON_HASH_MUL` | `31u` |  | unsigned | - | 3 .. 4294967295 | design | imported | Multiplier of the hash of the lanes' boot counts and run states that tells when to resend the OS tables |

### params/sim_terrain.ini

Header `sim/terrain_params.h`; domain simulator; 68 parameters. Constants of the real-world terrain and geo-reference in the simulator (sim/terrain.c, sim/commands.c "geo", sim/heli.c terrain contact, sim/world.c), with units and meaning. Test equipment, not airborne software.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `TERRAIN_MAGIC` | `"AZOSTER1"` |  | string | - |  | icd: terrain grid file format (sim/terrain.h, tools/build_terrain.py) | imported | File signature, 8 characters, first bytes of every grid file |
| `TERRAIN_MAGIC_LEN` | `8` |  | int | bytes | 8 .. 8 | icd: terrain grid file format (sim/terrain.h, tools/build_terrain.py) | imported | Length of the signature |
| `TERRAIN_F64_SIZE` | `8` |  | int | bytes | 8 .. 8 | icd: terrain grid file format (sim/terrain.h, tools/build_terrain.py) | imported | Size of a double field of the header (IEEE 754 binary64, little-endian) |
| `TERRAIN_U32_SIZE` | `4` |  | int | bytes | 4 .. 4 | icd: terrain grid file format (sim/terrain.h, tools/build_terrain.py) | imported | Size of a uint32 field of the header (little-endian) |
| `TERRAIN_H_SIZE` | `4u` |  | unsigned | bytes | 4 .. 4 | icd: terrain grid file format (sim/terrain.h, tools/build_terrain.py) | imported | Size of one height after the header (IEEE 754 binary32, little-endian) |
| `TERRAIN_OFS_LAT` | `TERRAIN_MAGIC_LEN` | 8 | int | bytes | 8 .. 8 | icd: terrain grid file format (sim/terrain.h, tools/build_terrain.py) | imported | Header offset: Origin latitude (double, deg WGS 84) |
| `TERRAIN_OFS_LON` | `(TERRAIN_OFS_LAT + TERRAIN_F64_SIZE)` | 16 | int | bytes | 16 .. 16 | icd: terrain grid file format (sim/terrain.h, tools/build_terrain.py) | imported | Header offset: Origin longitude (double, deg WGS 84) |
| `TERRAIN_OFS_ELEV` | `(TERRAIN_OFS_LON + TERRAIN_F64_SIZE)` | 24 | int | bytes | 24 .. 24 | icd: terrain grid file format (sim/terrain.h, tools/build_terrain.py) | imported | Header offset: Elevation the heights are relative to (double, m above MSL) |
| `TERRAIN_OFS_SPACING` | `(TERRAIN_OFS_ELEV + TERRAIN_F64_SIZE)` | 32 | int | bytes | 32 .. 32 | icd: terrain grid file format (sim/terrain.h, tools/build_terrain.py) | imported | Header offset: Grid spacing (double, m) |
| `TERRAIN_OFS_N0` | `(TERRAIN_OFS_SPACING + TERRAIN_F64_SIZE)` | 40 | int | bytes | 40 .. 40 | icd: terrain grid file format (sim/terrain.h, tools/build_terrain.py) | imported | Header offset: North of grid point (0, 0) (double, m) |
| `TERRAIN_OFS_E0` | `(TERRAIN_OFS_N0 + TERRAIN_F64_SIZE)` | 48 | int | bytes | 48 .. 48 | icd: terrain grid file format (sim/terrain.h, tools/build_terrain.py) | imported | Header offset: East of grid point (0, 0) (double, m) |
| `TERRAIN_OFS_NX` | `(TERRAIN_OFS_E0 + TERRAIN_F64_SIZE)` | 56 | int | bytes | 56 .. 56 | icd: terrain grid file format (sim/terrain.h, tools/build_terrain.py) | imported | Header offset: Columns, eastward (uint32) |
| `TERRAIN_OFS_NY` | `(TERRAIN_OFS_NX + TERRAIN_U32_SIZE)` | 60 | int | bytes | 60 .. 60 | icd: terrain grid file format (sim/terrain.h, tools/build_terrain.py) | imported | Header offset: Rows, northward (uint32) |
| `TERRAIN_HEADER` | `(TERRAIN_OFS_NY + TERRAIN_U32_SIZE)` | 64 | int | bytes | 64 .. 64 | icd: terrain grid file format (sim/terrain.h, tools/build_terrain.py) | imported | Header size: signature, 6 doubles, 2 uint32; the heights follow |
| `TERRAIN_FILE_LAT_MAX` | `90.0` |  | double | deg | 90.0 .. 90.0 | definition: WGS 84 latitude range | imported | Largest latitude magnitude a grid file may give (a larger one is a bad header) |
| `TERRAIN_FILE_LON_MAX` | `180.0` |  | double | deg | 180.0 .. 180.0 | definition: WGS 84 longitude range | imported | Largest longitude magnitude a grid file may give (a larger one is a bad header) |
| `TERRAIN_PATH_LEN` | `200` |  | int | bytes | 64 .. 4096 | design | imported | Size of the file name kept with a loaded grid, with its terminating zero |
| `TERRAIN_FIND_PATH_LEN` | `400` |  | int | bytes | 260 .. 4096 | design | imported | Size of a candidate path (folder, file name, terminating zero) while searching a folder |
| `TERRAIN_CELL_POINTS` | `2` |  | int | points | 2 .. 2 | definition: bilinear interpolation between the two neighbouring points of each axis | imported | Grid points of one cell along an axis: the last cell of a side of n points starts at point n - TERRAIN_CELL_POINTS |
| `TERRAIN_H_SENTINEL` | `1e30` | 1e+30 | double | m | 1e30 .. 1e30 | design: numerical guard | imported | Start of the search for the lowest and highest grid height (beyond any real height) |
| `TERRAIN_EXT` | `".azt"` |  | string | - |  | assumed | assumed | File name extension of grid files searched in the terrain folder |
| `TERRAIN_MAX_POINTS` | `4000` |  | int | points | (type) | assumed | assumed | Largest grid side accepted |
| `TERRAIN_MAX_GRIDS` | `256` |  | int | grids | 1 .. 4096 | design | assumed | Most grids loaded for one origin: the origin's grid and the patches along routes |
| `TERRAIN_MAX_TOTAL_POINTS` | `32000000` |  | int | points | 16 .. 200000000 | design | assumed | Most heights held in all the grids of an origin together |
| `TERRAIN_MIN_POINTS` | `2` |  | int | points | (type) | assumed | assumed | Smallest grid side accepted |
| `TERRAIN_MIN_SPACING_M` | `1.0` |  | double | m | any | assumed | assumed | Finest grid spacing accepted |
| `TERRAIN_MAX_SPACING_M` | `10000.0` |  | double | m | any | assumed | assumed | Coarsest grid spacing accepted |
| `TERRAIN_ORIGIN_TOL_DEG` | `1e-4` | 0.0001 | double | deg | any | analysis: 1e-4 deg is about 11 m | imported | A grid belongs to an origin when its origin is within this |
| `TERRAIN_DEFAULT_DIR` | `"terrain_cache"` |  | string | - |  | assumed | assumed | Default folder searched for a grid after "geo origin" |
| `GEO_DEFAULT_LAT` | `52.0` |  | double | ? | any | assumed | assumed | Default origin latitude, deg: the simulator's own pad |
| `GEO_DEFAULT_LON` | `5.0` |  | double | deg | any | assumed | assumed | Default origin longitude |
| `GEO_DEFAULT_NAME` | `"AZOS pad"` |  | string | - |  | assumed | assumed | Default origin name |
| `GEO_START_LAT` | `47.46380` | 47.4638 | double | deg | -90.0 .. 90.0 | design: KSEA, runway 16L area | assumed | Latitude of the simulator's start location when no origin was saved (sim/geo_start.c): Seattle-Tacoma (KSEA) |
| `GEO_START_LON` | `(-122.30800)` | -122.308 | double | deg | -180.0 .. 180.0 | design: KSEA, runway 16L area | assumed | Longitude of the start location when no origin was saved |
| `GEO_START_ELEV_M` | `132.0` |  | double | m | GEO_MIN_ELEV_M .. GEO_MAX_ELEV_M | design: KSEA field elevation, 433 ft | assumed | Field elevation of the start location when no origin was saved |
| `GEO_START_NAME` | `"KSEA"` |  | string | - |  | design | assumed | Name of the start location when no origin was saved |
| `GEO_SAVE_FILE` | `"geo_origin.cfg"` |  | string | - |  | design | assumed | File, next to the NVM folder, that keeps the last geo origin the user set, as a "geo origin" command line; read at the next start |
| `GEO_SPOT_FILE` | `"data/airport_spots.txt"` |  | string | - |  | design | assumed | Table of airport start spots in the ground station folder (tools/gen_airport_spots.py): a helipad, or the low end of the longest runway, of each airport that has one with coordinates |
| `GEO_SPOT_ARP_M` | `30.0` |  | double | m | 1.0 .. 1000.0 | design | assumed | A geo origin this near an airport's reference point is that airport: a start at the origin is a start on the airport's spot (sim/geo_start.c) |
| `GEO_SPOT_TEXT` | `32u` |  | unsigned | bytes | 24 .. 64 | design | assumed | Name of a start spot with its terminating zero ("KLAX RWY 7L") |
| `GEO_SPOT_LINE_MAX` | `160u` |  | unsigned | bytes | 96 .. 1024 | design | assumed | Longest line of the start spot table |
| `GEO_SPOT_FIELDS` | `8` |  | int | count | 8 .. 8 | design: tools/gen_airport_spots.py | assumed | Fields of a line of the start spot table |
| `GEO_SPOT_DIRS` | `8u` |  | unsigned | count | 8 .. 8 | definition | reviewed | Compass points used to say where a start spot is from the reference point |
| `GEO_MAX_LAT_DEG` | `89.0` |  | double | deg | any | assumed | assumed | Largest origin latitude accepted |
| `GEO_MAX_LON_DEG` | `180.0` |  | double | deg | any | assumed | assumed | Largest origin longitude magnitude accepted |
| `GEO_MIN_ELEV_M` | `(-500.0)` |  | double | m above MSL | any | analysis: the Dead Sea shore is about -430 m | imported | Lowest origin elevation accepted |
| `GEO_MAX_ELEV_M` | `9000.0` |  | double | m above MSL | any | assumed | assumed | Highest origin elevation accepted |
| `GEO_ENV_ELEV_MIN_M` | `(-400.0)` |  | double | ? | any | assumed | assumed | Field elevation range of the atmosphere model ("env elev"), m: the origin elevation is clamped to it |
| `GEO_ENV_ELEV_MAX_M` | `5000.0` |  | double | ? | any | assumed | assumed | Field elevation range of the atmosphere model ("env elev"), m: the origin elevation is clamped to it |
| `GS_LOCAL_CONFIG_URL` | `"/local_config.json"` |  | string | - |  | assumed | assumed | URL of the optional, gitignored ground-station settings file |
| `TERRAIN_SKID_KT` | `60000.0` |  | double | N/m | any | assumed | assumed | Tangential stiffness of a stuck skid (static friction spring) |
| `TERRAIN_ROTOR_CHECK_POINTS` | `8` |  | int | ? | (type) | assumed | assumed | Points round the main rotor disc edge checked against the ground for a rotor strike |
| `TJ_TOOL` | `"tools/build_terrain.py"` |  | string | - |  | design: mission-planning.md section 5 | reviewed | The terrain tool, relative to the folder that holds the ground-station folder |
| `TJ_PYTHON_WIN` | `"python"` |  | string | - |  | design: mission-planning.md section 5 | reviewed | Python 3 interpreter started on Windows when AZOS_PYTHON is not set |
| `TJ_PYTHON_POSIX` | `"python3"` |  | string | - |  | design: mission-planning.md section 5 | reviewed | Python 3 interpreter started on other systems when AZOS_PYTHON is not set |
| `TJ_ENV_PYTHON` | `"AZOS_PYTHON"` |  | string | - |  | design: mission-planning.md section 5 | reviewed | Environment variable that names the Python 3 interpreter |
| `TJ_ENV_TOOL` | `"AZOS_TERRAIN_TOOL"` |  | string | - |  | design: mission-planning.md section 5 | reviewed | Environment variable that names the terrain tool (a test puts a stand-in there) |
| `TJ_LOG_NAME` | `"build_terrain.log"` |  | string | - |  | design: mission-planning.md section 5 | reviewed | The tool's progress file in the terrain folder |
| `TJ_TEXT_LEN` | `200` |  | int | bytes | 40 .. 1000 | definition | reviewed | Room for a line of progress or the reason of a failure |
| `TJ_PATH_LEN` | `512` |  | int | bytes | 64 .. 4096 | definition | reviewed | Room for the path of the tool and of its log |
| `TJ_CMD_LEN` | `4096` |  | int | bytes | 512 .. 32000 | definition | reviewed | Room for the command that starts the tool |
| `TJ_LINE_LEN` | `512` |  | int | bytes | 64 .. 4096 | definition | reviewed | Room for one line of the tool's log |
| `TJ_PROGRESS_FIELDS` | `2` |  | int | count | 2 .. 2 | definition | reviewed | Numbers of a PROGRESS line: steps done and in all |
| `TJ_EXIT_NO_EXEC` | `127` |  | int | - | 127 .. 127 | standard: POSIX sh | reviewed | Exit status of a shell that did not find the program |
| `TJ_EXIT_NO_PYTHON` | `9009` |  | int | - | 9009 .. 9009 | definition | reviewed | Exit status of the Windows command processor that did not find the program |
| `TJ_POLL_S` | `0.5` |  | double | s | 0.05 .. 10.0 | design: mission-planning.md section 5 | reviewed | Time between two looks at the tool's progress |
| `TJ_ROUTE_POINT_LEN` | `40` |  | int | bytes | 24 .. 100 | definition | reviewed | Room for one point "lat,lon/" of the route given to the tool |
| `TJ_START_OFF_M` | `50.0` |  | double | m | 1.0 .. 1000.0 | design: mission-planning.md section 5 | reviewed | The aircraft farther than this from the origin is a point of the route given to the terrain tool |

### params/sim_vision.ini

Header `sim/vision_unit_params.h`; domain simulator; 24 parameters. Constants of the simulated vision computer (sim/vision_unit.c): its links to the lanes, its navigation sources and its status message. Test equipment, host only.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `SVU_TX_BYTES` | `(2u * BP_HDLC_WIRE_MAX)` | 1056 | unsigned | bytes | 512 .. 65536 | design: docs/design/vision.md section 10 | reviewed | Bytes a link's transmitter queue holds |
| `SVU_LINK_BYTES_STEP` | `(HAL_VIS_LINK_BPS / 16000u)` | 62 | unsigned | bytes | 1 .. 1024 | icd: avionics-buses.md section 12 | reviewed | Bytes a link puts on its wire in one simulation step |
| `SVU_CORRUPT_EVERY` | `13u` |  | unsigned | count | 2 .. 100000 | design: docs/design/vision.md section 10 | reviewed | Bytes between two flipped bits on a corrupting link |
| `SVU_ROLL_BIAS_DEG` | `{ 0.10, -0.08 }` |  | double[] | deg | -5.0 .. 5.0 | assumed: AHRS class | assumed | Roll error of each source |
| `SVU_PITCH_BIAS_DEG` | `{ -0.06, 0.09 }` |  | double[] | deg | -5.0 .. 5.0 | assumed: AHRS class | assumed | Pitch error of each source |
| `SVU_HDG_BIAS_DEG` | `{ 0.25, -0.30 }` |  | double[] | deg | -10.0 .. 10.0 | assumed: AHRS class | assumed | True heading error of each source |
| `SVU_GNSS_ERR_N_M` | `{ 1.5, -1.0 }` |  | double[] | m | -100.0 .. 100.0 | assumed: GNSS class | assumed | North position error of each source |
| `SVU_GNSS_ERR_E_M` | `{ -1.0, 2.0 }` |  | double[] | m | -100.0 .. 100.0 | assumed: GNSS class | assumed | East position error of each source |
| `SVU_GNSS_PERIOD_STEPS` | `160u` |  | unsigned | steps | 1 .. 16000 | assumed: GNSS class | assumed | Steps between two position updates of a source (10 Hz) |
| `SVU_GNSS_PHASE_STEPS` | `80u` |  | unsigned | steps | 0 .. 16000 | design: docs/design/vision.md section 10 | reviewed | Steps by which source 2 updates after source 1 |
| `SVU_RADALT_MAX_M` | `760.0` |  | double | m | 10.0 .. 10000.0 | assumed: radar altimeter class | assumed | Highest height a source's radar altimeter gives (2500 ft) |
| `SVU_NAV_BIAS_MAX_DEG` | `180.0` |  | double | deg | 1.0 .. 180.0 | definition | reviewed | Largest heading bias the command takes |
| `SVU_REBOOT_DELAY_MS` | `200u` |  | unsigned | ms | 0 .. 10000 | design: docs/design/vision.md section 10 | reviewed | Time from a reset of the unit to its start |
| `SVU_FAULT_ITEMS` | `(1 + HAL_VIS_NAV_SOURCES + HAL_LANES + 1)` | 7 | int | count | 1 .. 64 | definition | reviewed | Injected failure items of the status message: the calibration, each source, each link, the false detection |
| `SVU_GHOST_ID` | `250u` |  | unsigned | - | 1 .. 255 | design: docs/design/sensed-obstacles.md section 7 | assumed | Identity of the false obstacle added to the reports (`vision ghost`) |
| `SVU_GHOST_HALF_M` | `10.0` |  | double | m | 1.0 .. 100.0 | design: docs/design/sensed-obstacles.md section 7 | assumed | Half length and half width of the false obstacle |
| `SVU_GHOST_HEIGHT_M` | `120.0` |  | double | m | 1.0 .. 1000.0 | design: docs/design/sensed-obstacles.md section 7 | assumed | Height of the false obstacle's top above the ground under it |
| `SVU_GHOST_CONF` | `70u` |  | unsigned | percent | 0 .. 100 | definition | assumed | Confidence given with the false obstacle when the command gives none |
| `SVU_GHOST_RANGE_MAX_M` | `2000.0` |  | double | m | 1.0 .. 10000.0 | definition | assumed | Largest distance ahead the command takes |
| `SVU_GHOST_S_MAX` | `3600.0` |  | double | s | 0.1 .. 86400.0 | definition | assumed | Longest time the command takes |
| `SVU_JSON_MAX` | `4096u` |  | unsigned | bytes | 1024 .. 65536 | design: docs/design/vision.md section 10 | reviewed | Largest vision object of the status message |
| `SVU_DEG_PER_CODE` | `8.381903171539307e-8` | 8.381903e-08 | double | deg | 8.3819e-08 .. 8.382e-08 | definition: hal_geo_t | reviewed | Degrees of one position code (180 / 2^31) |
| `SVU_BOX_SIDES` | `2` |  | int | count | 2 .. 2 | definition | reviewed | Sides of a box along each axis (and halves in a whole) |
| `SVU_DEG_TURN` | `360.0` |  | double | deg | 360.0 .. 360.0 | definition | reviewed | Degrees of a turn |

### params/sim_wmm.ini

Header `sim/wmm_params.h`; domain simulator; 15 parameters. The World Magnetic Model WMM2025 (sim/wmm.c): the Earth's main field for the simulated magnetometer and the GNSS receiver's magnetic variation.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `WMM_EPOCH` | `2025.0` |  | double | year | 2025.0 .. 2025.0 | standard: World Magnetic Model WMM2025, NOAA NCEI and BGS, coefficient file WMM.COF (WMM-2025, 11/13/2024, released December 2024), public domain | reviewed | Epoch of the coefficients (decimal year) |
| `WMM_VALID_YEARS` | `5.0` |  | double | year | 5.0 .. 5.0 | standard: World Magnetic Model WMM2025, NOAA NCEI and BGS, coefficient file WMM.COF (WMM-2025, 11/13/2024, released December 2024), public domain | reviewed | Years after the epoch for which the model is valid (2025.0 to 2030.0) |
| `WMM_N_MAX` | `12` |  | int | count | 12 .. 12 | standard: World Magnetic Model WMM2025, NOAA NCEI and BGS, coefficient file WMM.COF (WMM-2025, 11/13/2024, released December 2024), public domain | reviewed | Highest degree of the expansion |
| `WMM_N_TERMS` | `(WMM_N_MAX * (WMM_N_MAX + 3) / 2)` | 90 | int | count | 90 .. 90 | definition | reviewed | Number of (n, m) terms, n = 1..WMM_N_MAX, m = 0..n |
| `WMM_RE_M` | `6371200.0` |  | double | m | 6371200.0 .. 6371200.0 | standard: WMM2025 technical report, section 1.2 (a = 6371.2 km) | reviewed | Geomagnetic reference radius |
| `WMM_WGS84_A_M` | `6378137.0` |  | double | m | 6378137.0 .. 6378137.0 | standard: NIMA TR8350.2, WGS 84 semi-major axis 6378137 m | reviewed | WGS 84 semi-major axis |
| `WMM_WGS84_INV_F` | `298.257223563` | 298.2572 | double | - | 298.257223563 .. 298.257223563 | standard: NIMA TR8350.2, WGS 84 flattening 1 / 298.257223563 | reviewed | WGS 84 inverse flattening |
| `WMM_LEGENDRE_K` | `2.0` |  | double | - | 2.0 .. 2.0 | definition | reviewed | The 2 of the Legendre recursions (2n - 1) and of the Schmidt normalisation sqrt(2 (n - m)! / (n + m)!) |
| `WMM_S_PER_YEAR` | `31557600.0` |  | double | s | 31557600.0 .. 31557600.0 | definition: Julian year, 365.25 d of 86 400 s | reviewed | Seconds of a decimal year (Julian year of 365.25 days), to turn a date into a decimal year |
| `WMM_COS_LAT_MIN` | `1.0e-10` | 1e-10 | double | - | 0 .. 1.0e-3 | design: sim/wmm.c | reviewed | Smallest cosine of the geocentric latitude the east component is divided by |
| `WMM_UNIX_EPOCH_YEAR` | `1970.0` |  | double | year | 1970.0 .. 1970.0 | definition: POSIX time | reviewed | Decimal year of the host clock's zero (1 January 1970 UTC) |
| `WMM_G` | `{ -29351.8, -1410.8, -2556.6, 2951.1, 1649.3, 1361.0, -24...` |  | double[] | nT | any | standard: World Magnetic Model WMM2025, NOAA NCEI and BGS, coefficient file WMM.COF (WMM-2025, 11/13/2024, released December 2024), public domain | reviewed | Main-field coefficient g(n, m) at the epoch |
| `WMM_H` | `{ 0.0, 4545.4, 0.0, -3133.6, -815.1, 0.0, -56.6, 237.5, -...` |  | double[] | nT | any | standard: World Magnetic Model WMM2025, NOAA NCEI and BGS, coefficient file WMM.COF (WMM-2025, 11/13/2024, released December 2024), public domain | reviewed | Main-field coefficient h(n, m) at the epoch (0 for m = 0) |
| `WMM_GDOT` | `{ 12.0, 9.7, -11.6, -5.2, -8.0, -1.3, -4.2, 0.4, -15.6, -...` |  | double[] | nT/year | any | standard: World Magnetic Model WMM2025, NOAA NCEI and BGS, coefficient file WMM.COF (WMM-2025, 11/13/2024, released December 2024), public domain | reviewed | Secular variation of g(n, m) |
| `WMM_HDOT` | `{ 0.0, -21.5, 0.0, -27.7, -12.1, 0.0, 4.0, -0.3, -4.1, 0....` |  | double[] | nT/year | any | standard: World Magnetic Model WMM2025, NOAA NCEI and BGS, coefficient file WMM.COF (WMM-2025, 11/13/2024, released December 2024), public domain | reviewed | Secular variation of h(n, m) (0 for m = 0) |

### params/sim_world.ini

Header `sim/world_params.h`; domain simulator; 71 parameters. Constants of the simulation backplane (sim/world.c, sim/world.h): lane watchdog and reboot, ring and text sizes, default weather, atmosphere, wind profile, gusts, microburst and the magnitudes of the injected sensor faults.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `WORLD_FMU_REV_GAIN` | `3.0` |  | double | 1/1 | 0.0 .. 20.0 | assumed | assumed | Reversion governor of a fuel metering unit: fuel demand added per unit of power turbine underspeed (0.03 of the fuel demand range per 1 % of speed) while no lane commands the engine |
| `WORLD_FMU_REV_WF_MIN` | `0.25` |  | double | - | 0.0 .. 1.0 | assumed | assumed | Reversion governor: lowest fuel demand (the engine is not put out by an overspeed) |
| `WORLD_FMU_NULL_WF` | `0.05` |  | double | - | 0.0 .. 0.2 | assumed: docs/design/assumed-data.md (engine control units) | assumed | Fuel metered when no coil is energised and the transfer valve is stuck in the normal position (injected failure): the metering valve at the null of its torque motor |
| `WORLD_SOV_HOLD_MS` | `100u` |  | unsigned | ms | 30 .. 300 | assumed: docs/design/assumed-data.md (engine control units) | assumed | Time the engine switch must stay out of IDLE and FLY before its own contact closes the fuel shut-off valve, whatever the engine control unit commands (the hold time of the valve's solenoid) |
| `WORLD_WDG_TIMEOUT_MS` | `250u` |  | unsigned | ms | 50 .. 2000 | design: lane hardware watchdog of the simulated computer | imported | Lane watchdog: time without a service before the lane is reset |
| `WORLD_REBOOT_DELAY_MS` | `200u` |  | unsigned | ms | 1 .. 5000 | design | imported | Delay from a lane reset to its reboot (then aligned to a major frame) |
| `WORLD_ROM_CRC` | `0x5EEDC0DEu` | 1592639710 | unsigned | - | (type) | design: any fixed value; the lanes learn it | imported | Program CRC the simulated lanes report to the PBIT program-memory test |
| `WORLD_RNG_SEED` | `0x1234567u` | 19088743 | unsigned | - | 1 .. 4294967295 | design: any value except 0 | imported | Seed of the backplane random generator (sensor calibration offsets, fault noise, gusts) |
| `WORLD_BIAS_SEEDS` | `8` |  | int | count | 1 .. 64 | design | imported | Per-lane sensor calibration offsets drawn at start (one per sensor group) |
| `WORLD_ENGAGE_EVENT_MS` | `50u` |  | unsigned | ms | 0 .. 1000 | design | imported | Time after a start during which servo engage and disengage events are not reported |
| `WORLD_HOLD_MAX_MS` | `8000u` |  | unsigned | ms | 1000 .. 60000 | design | imported | Longest hold of the aircraft after an air or rotor-running start while the lanes engage |
| `WORLD_NVM_SAVE_MS` | `2000u` |  | unsigned | ms | 100 .. 60000 | design | imported | Period of the lane NVM saves to files |
| `WORLD_EVENTS` | `32` |  | int | count | 8 .. 1024 | design | imported | Events kept in the ring for the ground station |
| `WORLD_EVENT_LEVEL_LEN` | `8` |  | int | bytes | 6 .. 32 | design | imported | Size of an event level text ("INFO", "WARN", "ALERT"), with its terminating zero |
| `WORLD_EVENT_TEXT_LEN` | `120` |  | int | bytes | 32 .. 1024 | design | imported | Size of an event text, with its terminating zero |
| `WORLD_REPLIES` | `128` |  | int | count | 8 .. 1024 | design | imported | Maintenance reply lines kept in the ring for the ground station |
| `WORLD_SCHED` | `64` |  | int | count | 8 .. 1024 | design | imported | Timed commands waiting at most (scenario events and the "at" command) |
| `WORLD_CMD_LEN` | `128` |  | int | bytes | 32 .. 1024 | design | imported | Size of a timed command, with its terminating zero |
| `WORLD_SCN_ID_LEN` | `40` |  | int | bytes | 8 .. 256 | design | imported | Size of a scenario identifier, with its terminating zero |
| `WORLD_SCN_NAME_LEN` | `96` |  | int | bytes | 16 .. 256 | design | imported | Size of a scenario name, with its terminating zero |
| `WORLD_DIR_LEN` | `200` |  | int | bytes | 64 .. 1024 | design | imported | Size of a folder name (lane NVM files, terrain grids), with its terminating zero |
| `WORLD_PATH_LEN` | `260` |  | int | bytes | 260 .. 4096 | icd: Windows API, MAX_PATH = 260 | imported | Size of a file path (folder, file name and terminating zero) |
| `WORLD_GEO_NAME_LEN` | `64` |  | int | bytes | 16 .. 256 | design | imported | Size of the geo origin name, with its terminating zero |
| `WORLD_GUST_PERIOD_DEF` | `8.0` |  | double | s | 0.5 .. 120.0 | design | imported | Mean time between discrete gusts (when gusts are switched on) |
| `WORLD_VIS_DEF` | `20000.0` |  | double | m | 100.0 .. 100000.0 | design: clear day | imported | Visibility (display and camera) |
| `WORLD_CLOUD_BASE_DEF` | `1500.0` |  | double | m | 30.0 .. 10000.0 | design | imported | Cloud base above the field (display and camera) |
| `WORLD_CLOUD_COVER_DEF` | `0.25` |  | double | - | 0.0 .. 1.0 | design: few clouds | imported | Cloud cover (display and camera) |
| `WORLD_HOUR_DEF` | `12.0` |  | double | h | 0.0 .. 24.0 | design: noon | imported | Local time of day (display and camera) |
| `WORLD_MB_RADIUS_DEF` | `400.0` |  | double | m | 50.0 .. 3000.0 | design | imported | Microburst downdraft core radius |
| `WORLD_MB_SPEED_DEF` | `6.0` |  | double | m/s | 0.0 .. 30.0 | design | imported | Microburst peak downdraft |
| `WORLD_ATM_BASE_MIN` | `0.2` |  | double | - | 0.0 .. 0.5 | design: numerical guard, beyond the troposphere formula | imported | Lowest base 1 - k h of the pressure-ratio power (about 13 km pressure altitude) |
| `WORLD_ATM_BASE_MAX` | `1.2` |  | double | - | 1.0 .. 2.0 | design: numerical guard | imported | Highest base 1 - k h of the pressure-ratio power (far below sea level) |
| `WORLD_WIND_REF_H` | `10.0` |  | double | m | 10.0 .. 10.0 | standard: WMO Guide to Instruments and Methods of Observation (WMO-No. 8), surface wind measured 10 m above the ground | imported | Height of the reported mean wind |
| `WORLD_SHEAR_H_MAX` | `300.0` |  | double | m | 50.0 .. 1000.0 | assumed: depth of the surface layer of the atmospheric boundary layer | assumed | Top of the surface layer: above it the wind no longer grows with height |
| `WORLD_SHEAR_EXP_MAX` | `0.5` |  | double | - | 0.1 .. 1.0 | assumed | assumed | Largest exponent of the wind profile (h / 10 m)^n |
| `WORLD_SHEAR_FACTOR_MAX` | `2.5` |  | double | - | 1.0 .. 5.0 | design: numerical guard | imported | Largest factor of the 10 m wind given by the profile |
| `WORLD_GUST_LEN_MIN` | `1.5` |  | double | s | 0.1 .. 10.0 | assumed | assumed | Shortest gust |
| `WORLD_GUST_LEN_RANGE` | `2.5` |  | double | s | 0.0 .. 20.0 | assumed | assumed | Spread of the gust length (uniform, from the shortest) |
| `WORLD_GUST_PEAK_MIN` | `0.5` |  | double | - | 0.0 .. 1.0 | assumed | assumed | Smallest gust peak as a fraction of the set amplitude |
| `WORLD_GUST_PEAK_RANGE` | `0.5` |  | double | - | 0.0 .. 1.0 | assumed | assumed | Spread of the gust peak as a fraction of the set amplitude (uniform, from the smallest) |
| `WORLD_GUST_DIR_RANGE` | `60.0` |  | double | deg | 0.0 .. 180.0 | assumed | assumed | Spread of the gust direction about downwind (uniform, plus or minus half of it) |
| `WORLD_GUST_VERT_RANGE` | `0.4` |  | double | - | 0.0 .. 1.0 | assumed | assumed | Spread of the vertical gust as a fraction of the peak (uniform, plus or minus half of it) |
| `WORLD_GUST_GAP_MIN` | `0.5` |  | double | s | 0.0 .. 10.0 | design | imported | Shortest gap between gusts, and shortest mean period |
| `WORLD_MB_RADIUS_MIN` | `50.0` |  | double | m | 1.0 .. 500.0 | design: numerical guard | imported | Smallest core radius used (no division by zero) |
| `WORLD_MB_DOWN_H` | `150.0` |  | double | m | 10.0 .. 1000.0 | assumed: shape after the analytic downburst of R. M. Oseguera and R. L. Bowles, NASA TM-100632, 1988 | assumed | Height above the ground over which the downdraft grows from zero to its peak |
| `WORLD_MB_OUT_K` | `1.5` |  | double | - | 0.5 .. 3.0 | assumed: outflows of observed microbursts are stronger than their downdrafts near the ground | assumed | Peak radial outflow as a multiple of the peak downdraft |
| `WORLD_MB_OUT_H` | `400.0` |  | double | m | 50.0 .. 2000.0 | assumed: shape after the analytic downburst of R. M. Oseguera and R. L. Bowles, NASA TM-100632, 1988 | assumed | Height scale of the exponential decay of the outflow |
| `WORLD_MB_OUT_MIN` | `0.4` |  | double | - | 0.0 .. 1.0 | assumed | assumed | Outflow factor at the ground (the wall jet is slowed by friction) |
| `WORLD_MB_OUT_RISE_H` | `50.0` |  | double | m | 1.0 .. 500.0 | assumed | assumed | Height scale of the outflow factor near the ground, WORLD_MB_OUT_MIN + h / WORLD_MB_OUT_RISE_H, at most 1 (reached 30 m above the ground) |
| `WORLD_SEL_ALT_DEF` | `30.0` |  | double | m | 0.0 .. 3000.0 | design | imported | Selected altitude at simulator start |
| `WORLD_SEL_SPD_DEF` | `20.0` |  | double | m/s | 0.0 .. 80.0 | design | imported | Selected speed at simulator start, and after a start at a speed up to WORLD_SEL_SPD_MIN |
| `WORLD_SEL_SPD_MIN` | `10.0` |  | double | m/s | 0.0 .. 80.0 | design | imported | Start speed above which it becomes the selected speed (a slower start is a hover start and selects WORLD_SEL_SPD_DEF) |
| `WORLD_WP_N_DEF` | `500.0` |  | double | m | -10000.0 .. 10000.0 | design | imported | Selected waypoint north of the origin at simulator start |
| `WORLD_COLL_AIR` | `0.5` |  | double | - | 0.0 .. 1.0 | design | imported | Cockpit collective after an air start (mid; the flight control system holds the aircraft) |
| `WORLD_MSG_TOL_VS` | `0.1` |  | double | m/s | 0.0 .. 1.0 | design | imported | Vertical speed below which a start is reported as a plain hover |
| `WORLD_MSG_TOL_HDG` | `0.5` |  | double | deg | 0.0 .. 10.0 | design | imported | Heading below which a start is reported as a plain hover |
| `WORLD_MSG_TOL_POS` | `0.5` |  | double | m | 0.0 .. 10.0 | design | imported | Distance from the origin (north and east) below which a start is reported as a plain hover |
| `WORLD_FAULT_DEFAULTS` | `{ 20.0, 10.0, 20.0, 20.0, 50.0, 0.3, 0.3, 10.0 }` |  | double[] | - | 0.0 .. 100.0 | design: fault injection | imported | Default fault magnitude of each sensor group (SF_\*), in ground-station units: IMU deg/s, AHRS deg, air data m and m/s, radar altimeter m, GNSS m, inceptors and LVDTs in their -1 .. 1 range, NR % |
| `WORLD_GNSS_VEL_FAULT_H` | `0.1f` |  | float | (m/s)/m | 0.0 .. 1.0 | design: fault injection | imported | Horizontal GNSS velocity offset per metre of a position fault (bias, noise and drift) |
| `WORLD_GNSS_VEL_FAULT_V` | `0.05f` |  | float | (m/s)/m | 0.0 .. 1.0 | design: fault injection | imported | Vertical GNSS velocity offset per metre of a position fault (bias, noise and drift) |
| `WORLD_HO_IMU_RATE` | `2.0f` |  | float | rad/s | 0.5 .. 10.0 | design: fault injection, well beyond any manoeuvre | imported | Body rates of the IMU hard-over fault (all three axes) |
| `WORLD_GEO_HALF_TURN_DEG` | `180.0` |  | double | deg | 180.0 .. 180.0 | definition | reviewed | Half a turn: the angle of 2^31 position codes |
| `WORLD_GEO_CODES_HALF_TURN` | `2147483648.0` |  | double | codes | 2147483648.0 .. 2147483648.0 | icd: docs/icd/avionics-buses.md section 2 (GNSS position code) | reviewed | Position codes in half a turn (2^31): the GNSS position code of the buses, pi / 2^31 rad a code |
| `WORLD_GEO_COS_MIN` | `0.0174524` |  | double | - | 0.017 .. 0.018 | definition: cos(GEO_MAX_LAT_DEG) | reviewed | Smallest cosine of the latitude in the metres of a longitude code (cos 89 deg, the origins stop there) |
| `WORLD_HO_GNSS_N` | `5000.0f` |  | float | m | 100.0 .. 100000.0 | design: fault injection | imported | North position jump of the GNSS hard-over fault |
| `WORLD_HO_GNSS_ALT` | `3000.0f` |  | float | m | 100.0 .. 100000.0 | design: fault injection | imported | Altitude jump of the GNSS hard-over fault |
| `WORLD_HO_GNSS_VN` | `90.0f` |  | float | m/s | 10.0 .. 1000.0 | design: fault injection | imported | North velocity of the GNSS hard-over fault |
| `WORLD_HO_NR` | `130.0f` |  | float | % | 105.0 .. 200.0 | design: fault injection, above the rotor overspeed | imported | Rotor speed of the NR sensor hard-over fault |
| `WORLD_GROUND_CORR_RATE_WOW_MPS` | `0.5` |  | double | m/s | 0.05 .. 5.0 | design | assumed | Slew of the image generator's ground correction with weight on the skids |
| `WORLD_GROUND_SNAP_S` | `30.0` |  | double | s | 1.0 .. 120.0 | design | assumed | After a start, the image generator's first ground answer within this time is taken at once, the aircraft moving with the ground |
| `WORLD_GROUND_CORR_RATE_AIR_MPS` | `60.0` |  | double | m/s | 1.0 .. 1000.0 | design | assumed | Slew of the image generator's ground correction in the air |

### params/vision.ini

Header `apps/vision/include/vis_params.h`; domain airborne, DAL C; 208 parameters. Constants of the vision computer's application (apps/vision): rectification, stereo matching, ground removal, the obstacle map, the picture checks, the work of one release, the schedule, the navigation at the exposure and the report.

| Name | Value | Evaluates to | Type | Unit | Range | Source | Status | Meaning |
|---|---|---|---|---|---|---|---|---|
| `VIS_W` | `480u` |  | azos_u32 | px | 64 .. 4096 | definition | reviewed | Width of a rectified picture |
| `VIS_H` | `270u` |  | azos_u32 | px | 64 .. 4096 | definition | reviewed | Height of a rectified picture |
| `VIS_PIX` | `(VIS_W * VIS_H)` | 129600 | azos_u32 | count | 4096 .. 16777216 | definition | reviewed | Pixels of a picture |
| `VIS_HW` | `240u` |  | azos_u32 | px | 32 .. 2048 | definition | reviewed | Width of the half-size pictures (VIS_W / 2) |
| `VIS_HH` | `135u` |  | azos_u32 | px | 32 .. 2048 | definition | reviewed | Height of the half-size pictures (VIS_H / 2) |
| `VIS_HPIX` | `(VIS_HW * VIS_HH)` | 32400 | azos_u32 | count | 1024 .. 4194304 | definition | reviewed | Pixels of a half-size picture |
| `VIS_AXES` | `3u` |  | azos_u32 | count | 3 .. 3 | definition | reviewed | Components of a vector in space |
| `VIS_F_PX` | `500.0f` |  | azos_f32 | px | 50.0 .. 10000.0 | design: docs/design/vision.md | reviewed | Focal length of the rectified pictures |
| `VIS_CX` | `239.5f` |  | azos_f32 | px | 0.0 .. 4096.0 | definition | reviewed | Principal point x of the rectified pictures: the middle of the picture |
| `VIS_CY` | `134.5f` |  | azos_f32 | px | 0.0 .. 4096.0 | definition | reviewed | Principal point y of the rectified pictures: the middle of the picture |
| `VIS_HALF` | `0.5f` |  | azos_f32 | - | 0.5 .. 0.5 | definition | reviewed | One half: rounding to the nearest and the middle of a cell |
| `VIS_TWO` | `2.0f` |  | azos_f32 | - | 2.0 .. 2.0 | definition | reviewed | Two: factor of the tangential terms of the lens model (hal_vis_calib_t) |
| `VIS_LUT_FRAC_BITS` | `7u` |  | azos_u32 | bits | 1 .. 8 | design: docs/design/vision.md | reviewed | Bits of each interpolation fraction in a table entry |
| `VIS_LUT_POS_SHIFT` | `14u` |  | azos_u32 | bits | 2 .. 16 | definition | reviewed | Shift of the source pixel index in a table entry, and of the interpolated value (2 x VIS_LUT_FRAC_BITS) |
| `VIS_LUT_ONE` | `128u` |  | azos_u32 | - | 2 .. 256 | definition | reviewed | One whole pixel in units of the fractions (2^VIS_LUT_FRAC_BITS) |
| `VIS_LUT_MASK` | `127u` |  | azos_u32 | - | 1 .. 255 | definition | reviewed | Mask of one fraction (VIS_LUT_ONE - 1) |
| `VIS_LUT_NONE` | `0xFFFFFFFFu` | 4294967295 | azos_u32 | - | (type) | definition | reviewed | Table entry of a rectified pixel that has no four source pixels round it |
| `VIS_LUT_ROUND` | `8192u` |  | azos_u32 | - | 0 .. 65536 | definition | reviewed | Half of the product of two fractions' units (2^(VIS_LUT_POS_SHIFT - 1)): rounds the interpolation to the nearest |
| `VIS_GREY` | `128u` |  | azos_u32 | DN | 0 .. 255 | design: docs/design/vision.md | reviewed | Grey level of a rectified pixel without a source pixel |
| `VIS_BASE_MIN` | `0.1f` |  | azos_f32 | m | 0.01 .. 10.0 | design: docs/design/vision.md | reviewed | Smallest distance between the two optical centres accepted from the calibrations |
| `VIS_ROT_EPS` | `1.0e-9f` | 1e-09 | azos_f32 | rad | 0.0 .. 0.001 | definition | reviewed | Rotation angle below which a rotation vector is taken as none |
| `VIS_RECT_MIN` | `64u` |  | azos_u32 | px | 16 .. 4096 | design: docs/design/vision.md | reviewed | Smallest width and height of the area where both rectified pictures are complete |
| `VIS_PRE_CAP` | `31` |  | azos_s32 | DN | 1 .. 127 | design: docs/design/vision.md | reviewed | Largest horizontal gradient of the prefilter, either sign; the prefiltered value is the gradient plus VIS_PRE_CAP |
| `VIS_SOBEL_MID` | `2` |  | azos_s32 | - | 2 .. 2 | definition | reviewed | Weight of the middle row of the Sobel kernel |
| `VIS_HALF_TAPS_ROUND` | `2u` |  | azos_u32 | - | 2 .. 2 | definition | reviewed | Half of the four pixels averaged to make a half-size pixel: rounds the mean |
| `VIS_HALF_SHIFT` | `2u` |  | azos_u32 | bits | 2 .. 2 | definition | reviewed | Shift that divides the sum of four pixels by four |
| `VIS_HALF_STEP` | `2u` |  | azos_u32 | - | 2 .. 2 | definition | reviewed | Size ratio of two pyramid levels |
| `VIS_WIN_R` | `4u` |  | azos_u32 | px | 1 .. 8 | design: docs/design/vision.md | reviewed | Half size of the matching window: (2 VIS_WIN_R + 1)^2 pixels |
| `VIS_LEVELS` | `3u` |  | azos_u32 | count | 1 .. 3 | design: docs/design/vision.md | reviewed | Picture sizes matched: full, half and quarter |
| `VIS_ND_MAX` | `18u` |  | azos_u32 | count | 2 .. 64 | definition | reviewed | Most disparities searched at one size |
| `VIS_QW` | `120u` |  | azos_u32 | px | 16 .. 1024 | definition | reviewed | Width of the quarter-size pictures (VIS_HW / 2) |
| `VIS_QH` | `67u` |  | azos_u32 | px | 16 .. 1024 | definition | reviewed | Height of the quarter-size pictures (VIS_HH / 2) |
| `VIS_QPIX` | `(VIS_QW * VIS_QH)` | 8040 | azos_u32 | count | 256 .. 1048576 | definition | reviewed | Pixels of a quarter-size picture |
| `VIS_SUB` | `16` |  | azos_s32 | 1/px | 2 .. 64 | design: docs/design/vision.md | reviewed | Sub-pixel steps of a disparity: disparities are kept in 1/16 px |
| `VIS_SUB_HALF` | `8` |  | azos_s32 | 1/px | 1 .. 32 | definition | reviewed | Half a pixel in sub-pixel steps: the largest correction of the fit |
| `VIS_COST_INF` | `0x7FFF` | 32767 | azos_s32 | - | 0 .. 32767 | definition | reviewed | Window cost of a disparity not searched |
| `VIS_TEX_MIN` | `324` |  | azos_s32 | DN | 0 .. 100000 | design: docs/design/vision.md | reviewed | Smallest texture of a window (sum of absolute prefiltered values) for a match |
| `VIS_HZ_K` | `2` |  | azos_s32 | - | 1 .. 8 | design: docs/design/vision.md | reviewed | Weight of the horizontal gradient in the edge-direction picture: a pixel counts \|vertical Sobel\| - VIS_HZ_K x \|horizontal Sobel\| |
| `VIS_HZ_MAX` | `0` |  | azos_s32 | DN | -2511 .. 2511 | design: docs/design/vision.md | reviewed | Largest sum of the edge-direction picture over a window for a match |
| `VIS_SNR_NUM` | `3` |  | azos_s32 | - | 1 .. 100 | design: docs/design/vision.md | reviewed | Numerator of the noise check: a match needs VIS_SNR_DEN x texture at least VIS_SNR_NUM x best cost |
| `VIS_SNR_DEN` | `2` |  | azos_s32 | - | 1 .. 100 | design: docs/design/vision.md | reviewed | Denominator of the noise check |
| `VIS_UNIQ_NUM` | `18` |  | azos_s32 | - | 10 .. 100 | design: docs/design/vision.md | reviewed | Numerator of the uniqueness check: the second best cost (more than a pixel away) must be above VIS_UNIQ_NUM / VIS_UNIQ_DEN x the best |
| `VIS_UNIQ_DEN` | `10` |  | azos_s32 | - | 1 .. 100 | design: docs/design/vision.md | reviewed | Denominator of the uniqueness check |
| `VIS_LR_MAX` | `1` |  | azos_s32 | px | 0 .. 4 | design: docs/design/vision.md | reviewed | Largest difference between the left and the right picture's best match (left-right check) |
| `VIS_DISP_NONE` | `(-1)` |  | azos_s32 | - | -1 .. -1 | definition | reviewed | Disparity of a pixel without a match |
| `VIS_UW` | `640u` |  | azos_u32 | count | 64 .. 4096 | design: docs/design/vision.md | reviewed | Level columns of the table: directions across the field of view, VIS_F_PX to a unit of tangent |
| `VIS_UC` | `319.5f` |  | azos_f32 | - | 0.0 .. 4096.0 | definition | reviewed | Level column of the straight-ahead direction |
| `VIS_BINS` | `72u` |  | azos_u32 | count | 8 .. 256 | definition | reviewed | Disparity bins of each level column |
| `VIS_BIN_SEGS` | `3u` |  | azos_u32 | count | 1 .. 8 | definition | reviewed | Stretches of the disparity bins, each with its own bin width |
| `VIS_BIN_START` | `{ 0, 128, 384 }` |  | azos_s32[] | 1/px | 0 .. 4096 | design: docs/design/vision.md | reviewed | First level disparity of each stretch, 1/VIS_SUB px |
| `VIS_BIN_SHIFT` | `{ 2u, 4u, 5u }` |  | azos_u32[] | bits | 0 .. 8 | design: docs/design/vision.md | reviewed | Shift of the disparity (1/VIS_SUB px) to its bin in each stretch: bin widths 1/4, 1 and 2 px |
| `VIS_BIN_FIRST` | `{ 0, 32, 48 }` |  | azos_s32[] | count | 0 .. 255 | definition | reviewed | First bin of each stretch |
| `VIS_BIN_SIGMA` | `{ 0.12f, 0.25f, 0.5f }` |  | azos_f32[] | px | 0.01 .. 10.0 | design: docs/design/vision.md | reviewed | Disparity sigma of a sighting in each stretch |
| `VIS_CF_MIN` | `0.3f` |  | azos_f32 | - | 0.0 .. 1.0 | design: docs/design/vision.md | reviewed | Smallest level forward part of a pixel's ray for the table |
| `VIS_D_MIN16` | `19` |  | azos_s32 | 1/px | 1 .. 64 | design: docs/design/vision.md | reviewed | Smallest level disparity of a sighting, 1/VIS_SUB px |
| `VIS_GND_BASE_M` | `3.0f` |  | azos_f32 | m | 0.0 .. 50.0 | design: docs/design/vision.md | reviewed | Height above the ground under which a pixel is ground, at the aircraft |
| `VIS_GND_SLOPE` | `0.03f` |  | azos_f32 | - | 0.0 .. 0.5 | design: docs/design/vision.md | reviewed | Increase of that height with distance (3 %) |
| `VIS_GND_DERR_PX` | `0.35f` |  | azos_f32 | px | 0.0 .. 5.0 | design: docs/design/vision.md | reviewed | Disparity error taken into that height: the height error of 0.35 px at the pixel's distance |
| `VIS_FLOAT_BASE_M` | `10.0f` |  | azos_f32 | m | 0.0 .. 200.0 | design: docs/design/vision.md | reviewed | Height of a sighting's bottom above the ground and above the line of sight of the picture's lower border in its direction beyond which it is refused as floating (fixed part) |
| `VIS_FLOAT_REL` | `0.03f` |  | azos_f32 | - | 0.0 .. 1.0 | design: docs/design/vision.md | reviewed | The same, part growing with the sighting's forward distance |
| `VIS_UP_MAX_M` | `60.0f` |  | azos_f32 | m | 1.0 .. 1000.0 | design: docs/design/vision.md | reviewed | Highest point above the aircraft counted |
| `VIS_Z_MIN_M` | `8.0f` |  | azos_f32 | m | 0.0 .. 100.0 | design: docs/design/vision.md | reviewed | Nearest forward distance counted (and faded) |
| `VIS_SLOPE_ONE` | `8192.0f` |  | azos_f32 | 1/- | 1.0 .. 65536.0 | definition | reviewed | Units of a slope (up over forward) code in the table |
| `VIS_ROW_NONE` | `0xFFFFu` | 65535 | azos_u32 | - | 0 .. 65535 | definition | reviewed | First row of a cell without pixels |
| `VIS_CELL_COUNT_MAX` | `2000u` |  | azos_u32 | count | 1 .. 65535 | definition | reviewed | Largest pixel count of a cell of the table |
| `VIS_CELL_MIN` | `6u` |  | azos_u32 | count | 1 .. 1000 | design: docs/design/vision.md | reviewed | Smallest number of pixels of a sighting (a run of bins with those next to it) |
| `VIS_RES_BINS` | `32u` |  | azos_u32 | count | 4 .. 256 | definition | reviewed | Bins of the ground residual histogram (measured less predicted ground disparity) |
| `VIS_RES_LSB_PX` | `0.25f` |  | azos_f32 | px | 0.01 .. 4.0 | design: docs/design/vision.md | reviewed | Width of a residual bin |
| `VIS_RES_SPAN_PX` | `4.0f` |  | azos_f32 | px | 0.5 .. 64.0 | design: docs/design/vision.md | reviewed | Residual of the first bin (less than 0): the histogram spans -4 to +4 px |
| `VIS_RES_DG_MIN` | `1.5f` |  | azos_f32 | px | 0.0 .. 64.0 | design: docs/design/vision.md | reviewed | Smallest predicted ground disparity whose pixels go into the residual histogram |
| `VIS_HITS_MAX` | `4u` |  | azos_u32 | count | 1 .. 16 | design: docs/design/vision.md | reviewed | Most sightings taken from one level column, nearest first |
| `VIS_GEO_CODE_RAD` | `1.46291808e-9f` | 1.462918e-09 | azos_f32 | rad | 1e-10 .. 1e-08 | definition: hal_geo_t | reviewed | Angle of one position code (pi / 2^31) |
| `VIS_GEO_B` | `6356752.3f` | 6356752 | azos_f32 | m | 6000000.0 .. 7000000.0 | standard: WGS-84 | reviewed | Polar semi-minor axis term of the WGS-84 meridian radius: radius of curvature numerator a (1 - e^2) |
| `VIS_GEO_E2` | `0.00669437999f` | 0.00669438 | azos_f32 | - | 0.0 .. 0.1 | standard: WGS-84 | reviewed | First eccentricity squared of WGS-84 |
| `VIS_GEO_COS_MIN` | `0.01f` |  | azos_f32 | - | 0.0 .. 1.0 | definition | reviewed | Smallest cosine of the latitude used for the east scale |
| `VIS_GEO_CODE_LIMIT` | `2.0e9f` | 2000000000.0 | azos_f32 | count | 1000000.0 .. 2100000000.0 | definition | reviewed | Largest step of position codes added at once |
| `VIS_PI` | `3.14159265f` | 3.141593 | azos_f32 | rad | 3.14 .. 3.15 | definition | reviewed | Pi |
| `VIS_TWO_PI` | `6.28318531f` | 6.283185 | azos_f32 | rad | 6.28 .. 6.29 | definition | reviewed | Two pi: one turn |
| `VIS_DEG_PER_RAD` | `57.2957795f` | 57.29578 | azos_f32 | deg | 57.29 .. 57.3 | definition | reviewed | Degrees of one radian |
| `VIS_BIG` | `1.0e9f` | 1000000000.0 | azos_f32 | m | 1000000.0 .. 1e+30 | definition | reviewed | Start value of the extents of a group of cells (larger than any map) |
| `VIS_PERCENT` | `100u` |  | azos_u32 | % | 100 .. 100 | definition | reviewed | Percent of a whole |
| `VIS_US_PER_MS` | `1000u` |  | azos_u32 | us | 1000 .. 1000 | definition | reviewed | Microseconds of a millisecond |
| `VIS_US_PER_S` | `1.0e6f` | 1000000.0 | azos_f32 | us | 1000000.0 .. 1000000.0 | definition | reviewed | Microseconds of a second |
| `VIS_MAP_N` | `512u` |  | azos_u32 | count | 64 .. 2048 | design: docs/design/vision.md | reviewed | Cells of the map along north and along east |
| `VIS_MAP_SHIFT` | `9u` |  | azos_u32 | bits | 6 .. 11 | definition | reviewed | Shift of a row number to a cell index (log2 VIS_MAP_N) |
| `VIS_MAP_MASK` | `511u` |  | azos_u32 | - | 63 .. 2047 | definition | reviewed | Mask of a ring cell number (VIS_MAP_N - 1) |
| `VIS_MAP_HALF` | `256u` |  | azos_u32 | count | 32 .. 1024 | definition | reviewed | Cells from the aircraft to the window's edge (VIS_MAP_N / 2) |
| `VIS_MAP_CELLS` | `(VIS_MAP_N * VIS_MAP_N)` | 262144 | azos_u32 | count | 4096 .. 4194304 | definition | reviewed | Cells of the map |
| `VIS_MAP_CELL_M` | `4.0f` |  | azos_f32 | m | 0.5 .. 50.0 | design: docs/design/vision.md | reviewed | Side of a map cell |
| `VIS_MAP_CLEAR_ROWS` | `64u` |  | azos_u32 | count | 1 .. 512 | definition | reviewed | Rows emptied in one release after a reset |
| `VIS_MAP_JUMP` | `64` |  | azos_s32 | count | 1 .. 256 | design: docs/design/vision.md | reviewed | Move of the aircraft between two pictures, in cells, above which the map is reset |
| `VIS_MAP_JOIN` | `2u` |  | azos_u32 | count | 1 .. 8 | design: docs/design/vision.md | reviewed | Cells within which two confirmed cells are one obstacle |
| `VIS_EV_HIT` | `40u` |  | azos_u32 | count | 1 .. 255 | design: docs/design/vision.md | reviewed | Evidence a cell gains when a sighting's line passes it |
| `VIS_EV_MAX` | `240u` |  | azos_u32 | count | 1 .. 255 | design: docs/design/vision.md | reviewed | Largest evidence of a cell |
| `VIS_EV_CONF` | `120u` |  | azos_u32 | count | 1 .. 255 | design: docs/design/vision.md | reviewed | Evidence of a confirmed cell |
| `VIS_EV_KEEP` | `60u` |  | azos_u32 | count | 1 .. 255 | design: docs/design/vision.md | reviewed | Evidence that keeps a cell confirmed when it was in an obstacle at the last extraction |
| `VIS_EV_FADE` | `10u` |  | azos_u32 | count | 0 .. 255 | design: docs/design/vision.md | reviewed | Evidence lost per picture by a cell in view in a column without sighting, nearer than VIS_FREE_RANGE_M |
| `VIS_BAND_MAX_M` | `40.0f` |  | azos_f32 | m | 1.0 .. 500.0 | design: docs/design/vision.md | reviewed | Largest half length of the band of cells a sighting marks along its line |
| `VIS_BAND_STEP_M` | `2.0f` |  | azos_f32 | m | 0.5 .. 10.0 | design: docs/design/vision.md | reviewed | Step along a sighting's line |
| `VIS_ALT_LSB_M` | `0.25f` |  | azos_f32 | m | 0.01 .. 10.0 | definition | reviewed | Unit of a cell's top |
| `VIS_TOP_PULL` | `4` |  | azos_s32 | count | 1 .. 64 | design: docs/design/vision.md | reviewed | Fraction of the way a cell's top moves to a new sighting's (1/VIS_TOP_PULL) |
| `VIS_FREE_RANGE_M` | `300.0f` |  | azos_f32 | m | 10.0 .. 2000.0 | design: docs/design/vision.md | reviewed | Distance up to which a column without sighting clears what it shows |
| `VIS_EV_CLEAR` | `40u` |  | azos_u32 | count | 0 .. 255 | design: docs/design/vision.md | reviewed | Evidence lost per picture by a cell nearer than the column's nearest sighting (seen through) |
| `VIS_EV_SLOW` | `8u` |  | azos_u32 | count | 0 .. 255 | design: docs/design/vision.md | reviewed | Evidence lost per picture by a cell hidden behind a sighting or beyond VIS_FREE_RANGE_M |
| `VIS_FADE_K` | `1.0f` |  | azos_f32 | - | 0.0 .. 10.0 | design: docs/design/vision.md | reviewed | Sigmas of the nearest sighting within which a cell is neither seen through nor hidden |
| `VIS_FADE_MARGIN_M` | `4.0f` |  | azos_f32 | m | 0.0 .. 100.0 | design: docs/design/vision.md | reviewed | Margin added to that band |
| `VIS_LABELS_MAX` | `512u` |  | azos_u32 | count | 16 .. 65535 | design: docs/design/vision.md | reviewed | Most group labels of one extraction |
| `VIS_OBJ_MAX` | `8u` |  | azos_u32 | count | 1 .. 255 | design: docs/design/vision.md | reviewed | Most obstacles taken out of the map (the nearest) |
| `VIS_BOX_ANGLES` | `12u` |  | azos_u32 | count | 1 .. 90 | design: docs/design/vision.md | reviewed | Box directions tried for each group: every 15 deg |
| `VIS_CELLS_MAX` | `65535u` |  | azos_u32 | count | 1 .. 65535 | definition | reviewed | Largest cell count of an obstacle as kept |
| `VIS_ID_MAX` | `255u` |  | azos_u32 | count | 1 .. 255 | definition | reviewed | Largest obstacle identity |
| `VIS_ID_GATE_M` | `12.0f` |  | azos_f32 | m | 0.0 .. 500.0 | design: docs/design/vision.md | reviewed | Distance beyond the larger half length within which an obstacle keeps the identity of one of the picture before |
| `VIS_OPEN_ROWS` | `24u` |  | azos_u32 | count | 0 .. 270 | design: docs/design/vision.md | reviewed | Picture rows from the top in which a sighting's top counts as not seen |
| `VIS_AGE_MAX` | `255u` |  | azos_u32 | count | 1 .. 255 | definition | reviewed | Largest age of an obstacle (pictures) |
| `VIS_SAMPLE_STEP` | `7u` |  | azos_u32 | px | 1 .. 64 | design: docs/design/vision.md | reviewed | Step of the pixels sampled for the picture checks |
| `VIS_SIG_MUL` | `31u` |  | azos_u32 | - | 3 .. 65535 | design: docs/design/vision.md | reviewed | Multiplier of the signature of the sampled pixels |
| `VIS_FLAT_DN` | `3.0f` |  | azos_f32 | DN | 0.0 .. 64.0 | design: docs/design/vision.md | reviewed | Smallest spread (standard deviation) of the sampled grey levels of a picture with contrast |
| `VIS_AL_NX` | `8u` |  | azos_u32 | count | 1 .. 32 | design: docs/design/vision.md | reviewed | Alignment patches across the picture |
| `VIS_AL_NY` | `3u` |  | azos_u32 | count | 1 .. 16 | design: docs/design/vision.md | reviewed | Alignment patches down the picture |
| `VIS_AL_PATCHES` | `(VIS_AL_NX * VIS_AL_NY)` | 24 | azos_u32 | count | 1 .. 512 | definition | reviewed | Alignment patches of a picture pair |
| `VIS_AL_X0` | `48u` |  | azos_u32 | px | 0 .. 4096 | definition | reviewed | Column of the first alignment patch's centre |
| `VIS_AL_XSTEP` | `52u` |  | azos_u32 | px | 1 .. 4096 | design: docs/design/vision.md | reviewed | Columns between alignment patches |
| `VIS_AL_Y0` | `50u` |  | azos_u32 | px | 0 .. 4096 | design: docs/design/vision.md | reviewed | Row of the first alignment patch's centre |
| `VIS_AL_YSTEP` | `80u` |  | azos_u32 | px | 1 .. 4096 | design: docs/design/vision.md | reviewed | Rows between alignment patches |
| `VIS_AL_R` | `4u` |  | azos_u32 | px | 1 .. 16 | design: docs/design/vision.md | reviewed | Half size of an alignment patch: 9 x 9 pixels |
| `VIS_AL_DX` | `32u` |  | azos_u32 | px | 1 .. 64 | design: docs/design/vision.md | reviewed | Largest disparity searched for an alignment patch |
| `VIS_AL_DY` | `6u` |  | azos_u32 | px | 1 .. 16 | design: docs/design/vision.md | reviewed | Rows searched up and down for an alignment patch |
| `VIS_AL_TOL` | `1` |  | azos_s32 | px | 0 .. 8 | design: docs/design/vision.md | reviewed | Row offset of a patch's best match taken as aligned |
| `VIS_AL_TEX_MIN` | `400u` |  | azos_u32 | DN | 0 .. 100000 | design: docs/design/vision.md | reviewed | Smallest sum of absolute differences of neighbouring pixels down the columns of a patch for it to be tested |
| `VIS_AL_GAIN_NUM` | `7u` |  | azos_u32 | - | 1 .. 100 | design: docs/design/vision.md | reviewed | Numerator of the alignment margin: an offset patch's best cost is below VIS_AL_GAIN_NUM / VIS_AL_GAIN_DEN of the best in its own row |
| `VIS_AL_GAIN_DEN` | `10u` |  | azos_u32 | - | 1 .. 100 | design: docs/design/vision.md | reviewed | Denominator of the alignment margin |
| `VIS_AL_MIN_TESTED` | `6u` |  | azos_u32 | count | 1 .. 512 | design: docs/design/vision.md | reviewed | Fewest tested patches for an alignment verdict |
| `VIS_Q_RECT` | `30u` |  | azos_u32 | count | 1 .. 270 | design: docs/design/vision.md | reviewed | Rows of both pictures rectified in one release |
| `VIS_Q_PRE` | `68u` |  | azos_u32 | count | 1 .. 270 | design: docs/design/vision.md | reviewed | Rows of both pictures prefiltered, or of disparities placed in the table, in one release |
| `VIS_Q_ALIGN` | `4u` |  | azos_u32 | count | 1 .. 64 | design: docs/design/vision.md | reviewed | Alignment patches checked in one release |
| `VIS_Q_MATCH` | `{ 6u, 6u, 17u }` |  | azos_u32[] | count | 1 .. 270 | design: docs/design/vision.md | reviewed | Rows matched in one release at the full, half and quarter size |
| `VIS_Q_SIGHT` | `160u` |  | azos_u32 | count | 1 .. 4096 | design: docs/design/vision.md | reviewed | Level columns of sightings added to the map in one release |
| `VIS_Q_MAP` | `128u` |  | azos_u32 | count | 1 .. 512 | design: docs/design/vision.md | reviewed | Map rows of a map stage in one release |
| `VIS_LV_ND` | `{ 8u, 14u, 18u }` |  | azos_u32[] | count | 1 .. 64 | design: docs/design/vision.md | reviewed | Disparities searched at the full, half and quarter size |
| `VIS_LV_DMIN` | `{ 0, 6, 24 }` |  | azos_s32[] | px | 0 .. 255 | design: docs/design/vision.md | reviewed | Smallest full-size disparity for which a match of the full, half and quarter size is kept |
| `VIS_P0_TICKS` | `0x01FFu` | 511 | azos_u16 | - | 1 .. 1023 | design: HLR-VIS-001 | reviewed | Tick window of partition SENSE: ticks 0 to 8 of every minor frame |
| `VIS_P1_TICKS` | `0x0200u` | 512 | azos_u16 | - | 1 .. 1023 | design: HLR-VIS-001 | reviewed | Tick window of partition REPORT: tick 9 of every minor frame |
| `VIS_TICK_INPUT` | `0u` |  | azos_u8 | tick | 0 .. 9 | design: HLR-VIS-001 | reviewed | Tick of the input process |
| `VIS_TICK_STEP_FIRST` | `1u` |  | azos_u8 | tick | 0 .. 9 | design: HLR-VIS-001 | reviewed | Tick of the first step process; the others follow one tick each |
| `VIS_STEPS` | `8u` |  | azos_u32 | count | 1 .. 9 | design: HLR-VIS-001 | reviewed | Step processes (one release of pipeline work each, every minor frame) |
| `VIS_TICK_REPORT` | `9u` |  | azos_u8 | tick | 0 .. 9 | design: HLR-VIS-001 | reviewed | Tick of the report process |
| `VIS_BUDGET_INPUT_US` | `200u` |  | azos_u32 | us | 1 .. 625 | design: docs/design/vision.md | reviewed | Execution budget of the input process |
| `VIS_BUDGET_STEP_US` | `500u` |  | azos_u32 | us | 1 .. 625 | design: docs/design/vision.md | reviewed | Execution budget of a step process |
| `VIS_BUDGET_REPORT_US` | `200u` |  | azos_u32 | us | 1 .. 625 | design: docs/design/vision.md | reviewed | Execution budget of the report process |
| `VIS_STACK_BYTES` | `8192u` |  | azos_u32 | bytes | 1024 .. 65536 | design: docs/design/vision.md | reviewed | Stack budget of each process |
| `VIS_REFRESH_SENSE_US` | `12500u` |  | azos_u32 | us | 625 .. 1000000 | design: docs/design/vision.md | reviewed | Refresh period of the port SENSE to REPORT |
| `VIS_HM_SEQUENCE_RESET` | `2u` |  | azos_u8 | count | 1 .. 255 | design: docs/design/vision.md | reviewed | Missed critical releases before the module is reset |
| `VIS_HM_APPLICATION_RESTART` | `3u` |  | azos_u8 | count | 1 .. 255 | design: docs/design/vision.md | reviewed | Application errors before a partition is restarted |
| `VIS_MODULE_ID` | `3u` |  | azos_u8 | - | 0 .. 15 | definition | reviewed | Module identity in the vision computer's fault records |
| `VIS_NAV_RING` | `64u` |  | azos_u32 | count | 8 .. 255 | design: docs/design/vision.md | reviewed | Readings of the navigation history |
| `VIS_NAV_GAP_US` | `12500u` |  | azos_u32 | us | 0 .. 1000000 | design: docs/design/vision.md | reviewed | Time after the newest reading within which an exposure takes it as it is |
| `VIS_NAV_CARRY_MAX_US` | `500000u` |  | azos_u32 | us | 0 .. 10000000 | design: docs/design/vision.md | reviewed | Longest time a source's position is carried forward with its velocity |
| `VIS_NAV_ATT_TOL_RAD` | `0.0349f` |  | azos_f32 | rad | 0.001 .. 1.0 | design: docs/design/vision.md | reviewed | Largest difference of the two sources' roll or pitch (2 deg) |
| `VIS_NAV_HDG_TOL_RAD` | `0.0524f` |  | azos_f32 | rad | 0.001 .. 1.0 | design: docs/design/vision.md | reviewed | Largest difference of the two sources' headings (3 deg) |
| `VIS_NAV_POS_TOL_M` | `30.0f` |  | azos_f32 | m | 1.0 .. 10000.0 | design: docs/design/vision.md | reviewed | Largest distance between the two sources' positions |
| `VIS_NAV_HGT_TOL_M` | `10.0f` |  | azos_f32 | m | 0.1 .. 1000.0 | design: docs/design/vision.md | reviewed | Smallest tolerance of the two sources' heights |
| `VIS_NAV_HGT_TOL_REL` | `0.1f` |  | azos_f32 | - | 0.0 .. 1.0 | design: docs/design/vision.md | reviewed | Tolerance of the heights as a share of the larger one |
| `VIS_CAM_TIMEOUT_US` | `300000u` |  | azos_u32 | us | 100000 .. 10000000 | design: docs/design/vision.md | reviewed | Time without a new picture after which a camera is lost |
| `VIS_CHK_BAD_N` | `2u` |  | azos_u8 | count | 1 .. 255 | design: docs/design/vision.md | reviewed | Bad results in a row that make a camera or the alignment check bad |
| `VIS_CHK_GOOD_N` | `3u` |  | azos_u8 | count | 1 .. 255 | design: docs/design/vision.md | reviewed | Good results in a row that make it good again |
| `VIS_ALIGN_DETAIL_SCALE` | `256u` |  | azos_u32 | - | 256 .. 256 | definition | reviewed | Scale of the offset patches in the detail of VIS_FLT_ALIGN |
| `VIS_CALIB_REJECTED` | `2u` |  | azos_u32 | - | 2 .. 2 | definition | reviewed | Detail of VIS_FLT_CALIB when the calibrations were read but refused |
| `VIS_PACE_MAX_US` | `400000u` |  | azos_u32 | us | 100000 .. 10000000 | design: docs/design/vision.md | reviewed | Oldest exposure of an obstacle list taken as recent |
| `VIS_RPT_RANGE_MAX_M` | `400.0f` |  | azos_f32 | m | 100.0 .. 2000.0 | design: docs/design/vision.md | reviewed | Farthest range (to the obstacle's near side) at which an obstacle is reported |
| `VIS_RPT_AGE_MIN` | `3u` |  | azos_u8 | count | 1 .. 255 | design: docs/design/vision.md | reviewed | Pictures in a row an obstacle must have kept its identity before it is reported |
| `VIS_Q_LGND` | `54u` |  | azos_u32 | count | 1 .. 160 | design: docs/design/night-sensing.md | reviewed | Columns of the lidar's scan whose ground and obstacle echoes are found in one release |
| `VIS_Q_LSIGHT` | `54u` |  | azos_u32 | count | 1 .. 160 | design: docs/design/night-sensing.md | reviewed | Columns of the lidar's scan whose kept echoes are added to the map in one release |
| `VIS_LID_STEP_MIN` | `0.0017f` |  | azos_f32 | rad | 0.0 .. 0.01 | design: docs/design/night-sensing.md | reviewed | Smallest beam step a lidar calibration may give |
| `VIS_LID_STEP_MAX` | `0.0087f` |  | azos_f32 | rad | 0.001 .. 0.05 | design: docs/design/night-sensing.md | reviewed | Largest beam step a lidar calibration may give |
| `VIS_LID_WINDOW_M` | `1.0f` |  | azos_f32 | m | 0.1 .. 3.0 | design: docs/design/night-sensing.md | assumed | Echoes nearer than this are the lidar's own window (dirt, ice, water), not the world |
| `VIS_LID_DUAL_M` | `1.0f` |  | azos_f32 | m | 0.1 .. 10.0 | design: docs/design/night-sensing.md | assumed | A beam's first echo is taken as an echo of its own only when it is at least this much nearer than the last |
| `VIS_LID_GND_FIRST` | `0.15f` |  | azos_f32 | - | 0.0 .. 1.0 | design: docs/design/night-sensing.md | reviewed | Largest slope from the ground under the aircraft to the first ground echo of a column |
| `VIS_LID_SLOPE` | `0.7f` |  | azos_f32 | - | 0.1 .. 3.0 | design: docs/design/night-sensing.md | reviewed | Largest slope between a ground echo and the next one up the column |
| `VIS_LID_GND_TOL_M` | `1.0f` |  | azos_f32 | m | 0.0 .. 10.0 | design: docs/design/night-sensing.md | reviewed | Height tolerance of a ground echo against the slope rules |
| `VIS_LID_OBST_BASE_M` | `2.0f` |  | azos_f32 | m | 0.5 .. 20.0 | design: docs/design/night-sensing.md | reviewed | An echo that is not ground is an obstacle echo when it stands more than this above the column's ground ... |
| `VIS_LID_OBST_REL` | `0.03f` |  | azos_f32 | - | 0.0 .. 0.2 | design: docs/design/night-sensing.md | reviewed | ... plus this part of its range |
| `VIS_LID_NB_BASE_M` | `2.0f` |  | azos_f32 | m | 0.1 .. 20.0 | design: docs/design/night-sensing.md | reviewed | A neighbour agrees with an obstacle echo when it has an obstacle echo this near in range ... |
| `VIS_LID_NB_REL` | `0.01f` |  | azos_f32 | - | 0.0 .. 0.1 | design: docs/design/night-sensing.md | reviewed | ... plus this part of the range |
| `VIS_LID_NB_NEAR_M` | `60.0f` |  | azos_f32 | m | 0.0 .. 500.0 | design: docs/design/night-sensing.md | reviewed | Range below which an obstacle echo needs VIS_LID_NB_NEAR_N agreeing neighbours (beyond, VIS_LID_NB_FAR_N) |
| `VIS_LID_NB_NEAR_N` | `2u` |  | azos_u32 | count | 1 .. 8 | design: docs/design/night-sensing.md | reviewed | Agreeing neighbours an obstacle echo nearer than VIS_LID_NB_NEAR_M needs |
| `VIS_LID_NB_FAR_N` | `1u` |  | azos_u32 | count | 1 .. 8 | design: docs/design/night-sensing.md | reviewed | Agreeing neighbours a farther obstacle echo needs |
| `VIS_LID_RAIN_M` | `50.0f` |  | azos_f32 | m | 0.0 .. 500.0 | design: docs/design/night-sensing.md | assumed | Obstacle echoes nearer than this that are left out are counted as rain |
| `VIS_LID_SIGMA_M` | `1.0f` |  | azos_f32 | m | 0.1 .. 20.0 | design: docs/design/night-sensing.md | reviewed | Sigma of a lidar sighting's distance for the map and its fading |
| `VIS_LID_SIG_MUL` | `31u` |  | azos_u32 | - | 3 .. 65535 | definition | reviewed | Multiplier of the scan signature (frozen-scan check) |
| `VIS_LID_TIMEOUT_US` | `300000u` |  | azos_u32 | us | 100000 .. 10000000 | design: docs/design/night-sensing.md | reviewed | Time without a new scan after which the lidar is lost |
| `VIS_LID_ECHO_MIN` | `64u` |  | azos_u32 | count | 1 .. 15360 | design: docs/design/night-sensing.md | reviewed | Beams with an echo a scan needs before it can be called frozen |
| `VIS_LID_SAT_SHARE` | `0.8f` |  | azos_f32 | - | 0.1 .. 1.0 | design: docs/design/night-sensing.md | reviewed | Share of the echoes saturated above which the scan is bloomed |
| `VIS_LID_BLIND_SHARE` | `0.5f` |  | azos_f32 | - | 0.05 .. 1.0 | design: docs/design/night-sensing.md | reviewed | Share of the beams with the window's echo first above which the lidar is blind |
| `VIS_REACH_WIRE_DIA_M` | `0.025f` |  | azos_f32 | m | 0.003 .. 0.2 | design: docs/design/night-sensing.md | assumed | Diameter of the reference wire whose reach is the lidar's measure of the weather |
| `VIS_REACH_WIRE_RHO` | `0.4f` |  | azos_f32 | - | 0.01 .. 1.0 | design: docs/design/night-sensing.md | assumed | Reflectance of the reference wire at 1.55 um |
| `VIS_REACH_ITER` | `20u` |  | azos_u32 | count | 4 .. 40 | design: docs/design/night-sensing.md | reviewed | Halvings of the search for the reach |
| `VIS_REACH_SHORT_M` | `200.0f` |  | azos_f32 | m | 50.0 .. 1000.0 | design: docs/design/night-sensing.md | reviewed | Reach of the reference wire below which the lidar does not see far enough (LIDAR not reported) |
| `VIS_REACH_OK_M` | `250.0f` |  | azos_f32 | m | 50.0 .. 1000.0 | design: docs/design/night-sensing.md | reviewed | Reach at or above which the lidar sees far enough again |
| `VIS_REACH_SHORT_US` | `1000000u` |  | azos_u32 | us | 100000 .. 60000000 | design: docs/design/night-sensing.md | reviewed | Time the reach must stay short before the lidar is taken as not seeing far enough |
| `VIS_REACH_OK_US` | `3000000u` |  | azos_u32 | us | 100000 .. 60000000 | design: docs/design/night-sensing.md | reviewed | Time the reach must stay long enough before the lidar is taken as seeing far enough again |
| `VIS_LIGHT_LOW_EG` | `120.0f` |  | azos_f32 | ms | 1.0 .. 1000.0 | design: docs/design/night-sensing.md | reviewed | Exposure times gain at or above which the light is low for the cameras |
| `VIS_LIGHT_DAY_EG` | `64.0f` |  | azos_f32 | ms | 1.0 .. 1000.0 | design: docs/design/night-sensing.md | reviewed | Exposure times gain at or below which the light is good again |
| `VIS_LIGHT_LOW_US` | `1000000u` |  | azos_u32 | us | 0 .. 60000000 | design: docs/design/night-sensing.md | reviewed | Time the light must stay low before the cameras are left out (when the lidar is used) |
| `VIS_LIGHT_DAY_US` | `3000000u` |  | azos_u32 | us | 0 .. 60000000 | design: docs/design/night-sensing.md | reviewed | Time the light must stay good before the cameras are used again |
| `VIS_SYNC_WAIT_US` | `30000u` |  | azos_u32 | us | 0 .. 100000 | design: docs/design/night-sensing.md | reviewed | Time a picture pair (or a scan) waits for the scan (or pair) of its frame sync |
| `VIS_LID_GND_RUN_M` | `0.2f` |  | azos_f32 | m | 0.05 .. 20.0 | design: docs/design/night-sensing.md | reviewed | An echo is also ground when the next beam up its column hits at least this much farther away, rising no steeper than VIS_LID_SLOPE: the surface goes away from the lidar |
| `VIS_LID_RUN_GAP` | `3u` |  | azos_u32 | - | 0 .. 8 | design: docs/design/night-sensing.md | reviewed | Beams without an echo the ground run rule looks past, up a column, for the next echo, from an echo at least VIS_LID_RAIN_M away |
| `VIS_LID_SHADOW_HALF_M` | `30.0f` |  | azos_f32 | m | 0.0 .. 39.0 | design: docs/design/night-sensing.md | reviewed | Half the depth behind a kept lidar echo taken as occupied until it is seen: each echo marks the map from VIS_LID_SIGMA_M before it to twice this plus VIS_LID_SIGMA_M behind it |

<!-- END GENERATED: parameter-tables -->
