# Software Code Standards (SCS)

| Document | Revision | Status |
|---|---|---|
| AZOS-SCS | Draft A | Demonstration project. Not reviewed by a certification authority. No qualified static analysis tool is used. |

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
| 4 | No `<stdio.h>`, `<stdlib.h>`, variadic functions, `union`, `#pragma` | yes | script |
| 5 | One `return` per function, at the end | yes, except `azos_port_host_clock_us`, which has one `return` per platform branch of `#if` | script |
| 6 | Every `if` / `else` / loop body in braces | yes | script |
| 7 | Every `switch` has a `default` | yes (11 of 11) | script |
| 8 | An `if ... else if` chain ends with `else` (an empty `else` carries a comment) | yes, with one deviation (D1) | script |
| 9 | Kernel and ports: only the project types of `azos_types.h` (`azos_u8` to `azos_f64`, `azos_bool`, `azos_char`, `azos_size`), mapped by the port's `azos_port_types.h` and checked by static assertions (HLR-AZOS-054). HAL and flight software: integer types from `<stdint.h>`, `bool` from `<stdbool.h>`. Unsigned constants with `u` | yes, with one deviation (D2) | compiler (static assertions), script, review |
| 10 | Ignored function results are cast to `(void)` | yes for the library and HAL calls sampled | review (sample) |
| 11 | No floating-point equality tests | deviation (D3) | script |
| 12 | Function-like macros only for constants evaluated at compile time | yes, with deviations D4 and D7 | script |
| 13 | `volatile` only for data shared with the tick interrupt and to stop the compiler folding BIT computations | yes (`azos.h`, `fcs_bit.c`) | script |
| 14 | Object-like macros for named constants; conditional compilation only for include guards, `extern "C"` guards, build-time limits (`azos_limits.h`) and the host port's platform selection | yes | script |
| 15 | File-local functions and data are `static`; external functions are declared in a header | yes (enforced by `-Wmissing-prototypes`) | compiler |
| 16 | Every function has a Doxygen block with `@llr` and `@trace` (SDS-standards.md) | yes (317 functions found, all with LLRs) | `tools/trace.py`, script |
| 17 | Partition code touches only its own partition data (`p0` to `p3`) | not checked mechanically | review |

## 4 Known deviations

| ID | Where | Deviation | Reason or action |
|---|---|---|---|
| D1 | `apps/fcs/src/fcs_engine.c`, `transitions()`, state `ENG_OFF` | `if ... else if` without a final `else` | to be fixed (problem report) |
| D2 | `apps/fcs/lanes/claw_c.c` | plain `int` for `law_prev`, `ground_prev` and a local | to be replaced by fixed-width types |
| D3 | `apps/fcs/src/fcs_guidance.c` (`low_speed`, `forward`, `yaw`); `apps/fcs/src/fcs_bit.c` (`cpu_test`); `kernel/src/azos_cbit.c` (`cpu_check`) | `==` / `!=` with a `float` or `double` | guidance compares with the exact `0.0f` returned by `fcs_deadband` for a centred inceptor; the processor tests check exact results that are exactly representable (including denormals, infinity and the NaN test `x != x`). Accepted, to be confirmed by review |
| D4 | `apps/fcs/lanes/claw_b.c` | macro `Q(x)` converts a constant to Q16.16 using `double` arithmetic | evaluated by the compiler for constant arguments only; no `double` at run time |
| D5 | `ports/host`, `hal/sitl`, `apps/fcs` | casts from `void *` to an object pointer (process, hook, port and HAL context arguments) | needed by the generic `void *ctx` and `void *arg` interfaces; to be reviewed case by case |
| D6 | airborne code | C library functions `memset`, `memcpy`, `strcmp`, `strlen`, `sinf`, `cosf`, `tanf`, `sqrtf`, `atan2f`, `fmodf` | library code is not verified (PSAC.md section 4) |
| D7 | `kernel/include/azos/azos.h`, `azos_faults.h`, `azos_files.h`, `azos_types.h`, `kernel/src/azos_internal.h` | function-like macros that are not compile-time constants: `AZOS_SITE`, `AZOS_FAULT`, `AZOS_HM_REPORT`, `AZOS_HM_RAISE` (they capture `__LINE__`, `__func__` and the file ID at the place of the call, which a function cannot), `AZOS_PROC_BIT`, the X-macro catalogues `AZOS_KERNEL_FAULTS` and `AZOS_FILE_TABLE` with their expanders, and `AZOS_STATIC_ASSERT` | each argument is used once and parenthesised; the catalogues keep each code, name and file in one place (HLR-AZOS-059). Accepted, to be confirmed by review |

## 5 Style

- Four spaces, no tabs (followed). Lines up to 100 characters (target: 79 lines in the airborne
  code are longer, the longest 120; to be tidied).
- Names in `lower_snake_case`; macros and enumeration constants in `UPPER_SNAKE_CASE`. External
  functions start with `azos_` (kernel and port), `hal_` (HAL) or `fcs_` (flight software).
- Constants with units in the comment (`/**< Rotor speed low warning in flight, %. */`).

## 6 Planned improvement

Run a static analyser with a MISRA C:2012 rule set (for example cppcheck with its MISRA addon)
in CI, record its version in SCI.md, and replace the script checks above by its report. Tool
qualification would still be needed for any credit.
