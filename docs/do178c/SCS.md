# Software Code Standards (SCS)

| Document | Revision | Status |
|---|---|---|
| AZOS-SCS | Draft C (`develop`, 2026-12-02) | Demonstration project. Not reviewed by a certification authority. No qualified static analysis tool is used. |

## 1 Scope

This standard applies to the airborne code: `kernel/`, `ports/`, `hal/` and `apps/`. Test code
(`tests/`) and the simulator (`sim/`) are verification tools and only need to build with the
simulation warning set (`WARN_SIM` in the `Makefile`).

## 2 Language and compiler options

- ISO C99 (`-std=c99`), with `-D_POSIX_C_SOURCE=200809L` for the host port's clock.
- Airborne code is compiled with the `Makefile` warning set `WARN_AIR`:

  ```
  -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wdouble-promotion -Wstrict-prototypes
  -Wmissing-prototypes -Wcast-qual -Wundef -Wformat=2 -Werror
  ```

  Every warning is an error. In practice this enforces: no implicit narrowing or sign
  conversions (`-Wconversion`), no silent promotion of `float` to `double`
  (`-Wdouble-promotion`), full prototypes and a prototype in scope for every external function
  (`-Wstrict-prototypes`, `-Wmissing-prototypes`), no shadowed names, no cast that removes
  `const`, and no use of undefined macros in `#if`.
- Release builds use `-O2 -g`; coverage builds use `-O0 -g --coverage` (`make coverage`).

## 3 Rules

These rules are inspired by MISRA C:2012 but are not a claim of MISRA compliance. The "Check"
column says how conformance was checked for the current baseline; "script" means a simple
text search over the airborne sources (no qualified tool).

| # | Rule | Followed? | Check |
|---|---|---|---|
| 1 | No dynamic memory: no `malloc`, `calloc`, `realloc`, `free` | yes | script |
| 2 | No recursion, direct or indirect | yes for direct calls; calls through function pointers (HAL operations, control-law operations, process entry points) not analysed | script (call graph of direct calls) |
| 3 | No `goto`, `setjmp`, `longjmp`, `continue` | yes | script |
| 4 | No `<stdio.h>`, `<stdlib.h>`, variadic functions, `union`, `#pragma` | yes, with one deviation (D8) | script |
| 5 | One `return` per function, at the end | yes | script |
| 6 | Every `if` / `else` / loop body in braces | yes | script |
| 7 | Every `switch` has a `default` | yes (11 of 11) | script |
| 8 | An `if ... else if` chain ends with `else` (an empty `else` carries a comment) | yes (D1 closed) | script |
| 9 | Kernel and ports: only the project types of `azos_types.h` (`azos_u8` to `azos_f64`, `azos_bool`, `azos_char`, `azos_size`), mapped by the port's `azos_port_types.h` and checked by static assertions (HLR-AZOS-054). HAL and flight software: integer types from `<stdint.h>`, `bool` from `<stdbool.h>`. Unsigned constants with `u` | yes (D2 closed); superseded by rule 18, which now covers the HAL and the flight software too | compiler (static assertions), script, review |
| 10 | Ignored function results are cast to `(void)` | yes for the library and HAL calls sampled | review (sample) |
| 11 | No floating-point equality tests | deviation (D3) | script |
| 12 | Function-like macros only for constants evaluated at compile time | yes, with deviations D4 and D7 | script |
| 13 | `volatile` only for data shared with the tick interrupt, to stop the compiler folding BIT computations and for the stack paint of the host port | yes (`azos.h`, `azos_cbit.c`, `fcs_bit.c`, `azos_port_host.c`) | script |
| 14 | Object-like macros for named constants; conditional compilation only for include guards, `extern "C"` guards, build-time limits (`azos_limits.h`) and the host port's platform selection | yes | script |
| 15 | File-local functions and data are `static`; external functions are declared in a header | yes (enforced by `-Wmissing-prototypes`) | compiler |
| 16 | Every function has a Doxygen block with `@llr` and `@trace` (SDS-standards.md) | yes (646 functions found, all with LLRs; 41 more LLRs on generated parameter headers and macros) | `tools/trace.py`, script |
| 17 | Partition code touches only its own partition data (`p0` to `p3`) | not checked mechanically | review |
| 18 | TYPES: no built-in C type (`int`, `unsigned`, `char`, `float`, `double`, `bool`, `size_t`, `uint8_t`, ...) outside the central types header `azos_types.h` and each port's type mapping, so that a new processor changes one file (MISRA C:2012 Dir 4.6). Supersedes rule 9 once the types header exists | yes: no finding in the baseline (`apps/fcs`, `kernel/`, `ports/`, `hal/`) | `tools/check_rules.py` (ratchet) |
| 19 | MAGIC: no numeric constant other than `0` and `1` in code; every other value is a named parameter of the parameter database (`params/*.ini`: type, value, unit, range, source; [parameters.md](../design/parameters.md)) and every fault code an entry of the fault catalogue database (`faults/*.ini`; [fault-catalogue.md](../design/fault-catalogue.md)). The headers generated from them (banner `GENERATED from ... - do not edit`) are the only headers exempt; a hand-written `*_params.h` is checked like any other file. The types headers, the file catalogue (`*_files.h`) and data-only lookup tables (`*_tables.c/h`, `*_params.c`) are definition places too. Also applied to the simulator | yes: no finding (`apps/fcs`, `kernel/`, `ports/`, `hal/`, `sim/`); 35 waived lines, section 4.1 | `tools/check_rules.py` (ratchet); `tools/gen_params.py --check`, `tools/gen_faults.py --check` |
| 20 | FAULT: every failure path reports a fault before it returns or records an error status (`AZOS_E_*` except `AZOS_E_EMPTY`, `HAL_E_*`): a call to the health monitor (`azos_hm_report`, `AZOS_HM_RAISE`), the fault log (`AZOS_FAULT`, or `AZOS_FAULT_RO` in a service that only reads the instance), the HAL fault ring (`HAL_FAULT_SITL`) or the FCS fault record (`FCS_FAULT*` of `fcs_fault_log.h`; `fcs_fault_set` until every caller is converted) in the same block. Each detection point has its own fault code | yes: no finding; 10 waived lines (`kernel/`, `hal/sitl/`, `fcs_lane.c`), section 4.1 | `tools/check_rules.py` (ratchet) |

Rules 18 to 20 are checked by `tools/check_rules.py` in CI (`make rules`). The code meets them:
`python tools/check_rules.py --check` reports 0 findings on 2026-12-01, and
`tools/rules_baseline.json` lists no file. The check stays a ratchet: the baseline holds the number of
findings per rule and file, and the check fails when a count grows or a new file has findings.
When a change removes findings, `python tools/check_rules.py --update-baseline` records the lower
counts. A single line can be waived with a comment naming the rule and the reason, for example
`/* rules: allow MAGIC -- byte 2 of the ARINC 429 word, ICD table 4 */`; waivers are reviewed.
`--list RULE [path]` prints every finding with its line.

The MAGIC findings are removed by moving each literal into the parameter database (or the fault
catalogue database for a fault code) and using its name; `--update-baseline` then locks the gain.
The databases have their own checks in CI (`make params-check`): the generated headers must be in
step with the databases, every value inside its range, every name and fault code defined once,
and every fault code used in the sources present in its catalogue. Since the headers are
generated, the finding counts of rule 19 no longer include the hand-written parameter headers
of the past (they are gone); the baseline counts the literals left in code.

## 4 Known deviations

| ID | Where | Deviation | Reason or action |
|---|---|---|---|
| D1 | `apps/fcs/src/fcs_engine.c`, `transitions()`, state `ENG_OFF` | `if ... else if` without a final `else` | closed: the chain ends with a commented empty `else`; a script over the airborne files finds no other chain without one |
| D2 | `apps/fcs/lanes/claw_c.c` | plain `int` for `law_prev`, `ground_prev` and a local | closed: `azos_s32` (rule 18) |
| D3 | `apps/fcs/src/fcs_guidance.c` (`low_speed`, `forward`, `yaw`); `apps/fcs/src/fcs_bit.c` (`cpu_test`); `kernel/src/azos_cbit.c` (`cpu_check`) | `==` / `!=` with a `float` or `double` | guidance compares with the exact `0.0f` returned by `fcs_deadband` for a centred inceptor; the processor tests check exact results that are exactly representable (including denormals, infinity and the NaN test `x != x`). Accepted, to be confirmed by review |
| D4 | `apps/fcs/lanes/claw_b.c` | macros `Q(x)`, `QP(g)` and `QP_DT(g)` convert a constant or a parameter to Q16.16 using `double` arithmetic | evaluated by the compiler for constant arguments only; no `double` at run time |
| D5 | `ports/host`, `hal/sitl`, `apps/fcs` | casts from `void *` to an object pointer (process, hook, port and HAL context arguments) | needed by the generic `void *ctx` and `void *arg` interfaces; to be reviewed case by case |
| D6 | airborne code | C library functions `memset`, `memcpy`, `strcmp`, `strlen`, `sinf`, `cosf`, `tanf`, `atanf`, `atan2f`, `sqrtf`, `powf`, `floorf`, `fminf`, `fmodf` (and in the host port only, the clock services of Windows and POSIX) | library code is not verified (PSAC.md section 4) |
| D7 | `kernel/include/azos/azos.h`, `azos_faults.h`, `azos_files.h`, `azos_types.h`, `kernel/src/azos_internal.h`, `hal/sitl/hal_sitl_bus.h`, `apps/fcs/include/fcs_fault_log.h`, `apps/fcs/src/fcs_health.c` | function-like macros that are not compile-time constants: `AZOS_SITE`, `AZOS_FAULT`, `AZOS_FAULT_RO`, `AZOS_HM_REPORT`, `AZOS_HM_RAISE`, `HAL_FAULT_SITL`, `FCS_FAULT`, `FCS_FAULT_CLEAR`, `FCS_FAULT_IF`, `FCS_FAULT_EVENT` (they capture `__LINE__`, `__func__` and the file ID at the place of the call, which a function cannot), `AZOS_PROC_BIT`, `FCS_FAULT_KCODE` (application fault code to kernel fault code), `ACT_DETAIL` (`fcs_act_health.c`: actuator and channel in one fault detail byte), the X-macro catalogues `AZOS_KERNEL_FAULTS` and `AZOS_FILE_TABLE` with their expanders (and `FCS_KDEF`, `FCS_KFITS`, which expand `FCS_FAULTS` into the application catalogue of AZOS and its range checks), and `AZOS_STATIC_ASSERT` | each argument is used once and parenthesised; the catalogues keep each code, name and file in one place (HLR-AZOS-059). The fault catalogues `AZOS_KERNEL_FAULTS`, `BP_FAULTS` (`bus_faults.h`) and `FCS_FAULTS` (`fcs_faults.h`) are generated from the fault catalogue database (HLR-AZOS-061). Accepted, to be confirmed by review |
| D8 | `apps/fcs/src/fcs_ser.c` (`fcs_f32_bits_t`) | `union` of an `azos_f32` and an `azos_u32` to read the IEEE-754 bits of a value for serialisation (the route is all integers since HLR-FCS-252: `fcs_fms.c` no longer has one) | the bits are written and read in the same function; both types are 4 bytes (static assertions of `azos_types.h`), and the compiler and target are assumed to use IEEE-754 single precision. `memcpy` would do the same without a `union`. Accepted, to be confirmed by review |

### 4.1 Waivers

Each line below carries `/* rules: allow RULE -- reason */` and is not counted by
`tools/check_rules.py`. The list is every such line in the repository on 2026-12-02
(`git grep -n "rules: allow" -- '*.c' '*.h'`; `tools/check_rules.py` itself has one in its
help text). A waiver is reviewed with the change that adds it; none has a review record yet
(SVCP.md section 2.6).

| File | Function | Rule | Lines | What the literal or the path is |
|---|---|---|---:|---|
| `apps/fcs/src/fcs_act.c` | `force_fight` | MAGIC | 1 | 0.5: mean of the two MCE channel currents when only two report |
| `apps/fcs/src/fcs_cond.c` | `fcs_bq_lowpass`, `fcs_bq_notch` | MAGIC | 3 | 2: coefficients of the bilinear transform |
| `apps/fcs/src/fcs_fms.c` | `fcs_fms_turn_plan` | MAGIC | 1 | 0.5: tangent of the half turn angle |
| `apps/fcs/src/fcs_fms.c` | `fcs_fms_stop_speed`, `fcs_fms_app_speed` | MAGIC | 2 | 2: v^2 = v0^2 + 2 a d (LLR-FCS-FMS-012, -013) |
| `apps/fcs/src/fcs_fms.c` | `path_ref` | MAGIC | 1 | 2: the turn angle from its lead, lead = r tan(change / 2) |
| `apps/fcs/src/fcs_lane.c` | `fcs_lane_init` | FAULT | 1 | `AZOS_E_PARAM` before `azos_init`: no fault log exists yet |
| `apps/vision/src/vis_app.c` | `vis_app_init` | FAULT | 1 | as above, for the vision computer |
| `kernel/src/azos_core.c` | `azos_init`, `azos_start` | FAULT | 2 | `AZOS_E_PARAM` for a null or uninitialised instance: no fault log to write to |
| `kernel/src/azos_faults.c` | `azos_fault_clear`, `azos_fault_clear_all`, `azos_fault_flush`, `azos_fault_erase` | FAULT | 4 | as above |
| `hal/sitl/hal_sitl_bus.c` | `hal_sitl_radalt_read` | FAULT | 2 | `HAL_E_NCD`: the radar out of track above its range is not a failure (HLR-FCS-136); the receiver recorded `BP_FLT_A429_TIMEOUT` or `_SSM` |
| `hal/sitl/hal_sitl_bus.c` | `hal_sitl_power_read` | FAULT | 1 | `HAL_E_HW`: `i2c_xfer` recorded `BP_FLT_I2C_NACK` |
| `hal/sitl/hal_sitl_bus.c` | `hal_sitl_ccdl_recv` | FAULT | 1 | `HAL_E_INVALID`: no message yet is not a failure |
| `hal/sitl/hal_sitl_bus.c` | `hal_sitl_vis_recv` | FAULT | 1 | `HAL_E_INVALID`: no vision report yet is not a failure |
| `hal/sitl/hal_sitl_bus.c` | `hal_sitl_bit_io` | FAULT | 1 | `HAL_E_HW`: `ain_sample` recorded `BP_FLT_AIN_XFER`, `_CRC` or `_STATUS` |
| `sim/heli.c` | `heli_decode_swash`, `heli_encode_swash` | MAGIC | 3 | 0.5 and 2: mean of two servos; collective -1 .. 1 to 0 .. 1 and back |
| `sim/heli.c` | `cubic`, `cubic_fit` | MAGIC | 4 | 2 and 3: slope of a cubic |
| `sim/heli.c` | `vrs_baseline`, `vrs_inflow` | MAGIC | 4 | Johnson 2005 table 3: 0.5, 2 and 3 of the boundary shape; midpoint and half span |
| `sim/heli.c` | `evaluate` | MAGIC | 17 | factors of the blade-element thrust, momentum-theory induced velocity and power, blow-back, blade inertia from the Lock number, flap frequency, coning, profile power, ground effect (2R), fuselage drag, Munk moments and dynamic pressure (each formula is in the comment above its line) |
| `sim/noise.c` | `nz_johnson_vrms` | MAGIC | 1 | 4: Johnson-Nyquist v^2 = 4 k T R B |
| `sim/noise.c` | `nz_biquad_lowpass` | MAGIC | 3 | Butterworth Q = 1 / sqrt(2); bilinear low-pass coefficients |
| `sim/sensors.c` | `imu_model` | MAGIC | 1 | 2: the 8/rev phase is twice the 4/rev phase |
| `sim/sensors.c` | `inceptor_model` | MAGIC | 1 | 2: 2^bits codes of the converter |
| `sim/world.c` | `microburst`, `env_step` | MAGIC | 2 | 0.5: microburst outflow profile; 1-cosine gust |
| `sim/world.c` | macro `VOTE_MAJORITY`, `engine_commands` | MAGIC | 2 | 2: majority 2 k >= n; 0.5: mean of the two voting lanes |

<!--n:waivers-->63<!--/n--> lines: <!--n:waivers_magic-->49<!--/n--> MAGIC (<!--n:waivers_magic_air-->9<!--/n--> airborne, <!--n:waivers_magic_sim-->40<!--/n--> simulator) and <!--n:waivers_fault-->14<!--/n--> FAULT (airborne). Every waiver line is at most 120
characters.

## 5 Style

- Four spaces, no tabs (followed). Lines up to 100 characters (target). Measured on 2026-12-02,
  1026 hand-written lines of the airborne code are longer (kernel 2, HAL 269 of which 85 in the
  SITL HAL, flight software 470, vision computer 166, lane monitor 84, backup unit 35), 167 of
  them over 120 characters, the longest 216 (`fcs_vis.h`); the generated headers are not
  counted. To be tidied (on 2026-12-01: 414 lines).
- Names in `lower_snake_case`; macros and enumeration constants in `UPPER_SNAKE_CASE`. External
  functions start with `azos_` (kernel and port), `hal_` (HAL) or `fcs_` (flight software).
- Constants with units in the comment (`/**< Rotor speed low warning in flight, %. */`).

## 6 Planned improvement

Run a static analyser with a MISRA C:2012 rule set (for example cppcheck with its MISRA addon)
in CI, record its version in SCI.md, and replace the script checks above by its report. Tool
qualification would still be needed for any credit.
