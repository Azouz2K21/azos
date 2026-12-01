# Software Design Standards

| Document | Revision | Status |
|---|---|---|
| AZOS-SDSTD | Draft A | Demonstration project. Not reviewed by a certification authority. |

The design of AZOS is recorded in the source itself: architecture in the kernel interface
(`kernel/include/azos/azos.h`) and the lane configuration (`apps/fcs/include/fcs_lane.h`,
`apps/fcs/src/fcs_lane.c`), and the low-level requirements in the Doxygen block of every
function. [SDD-LLR.md](SDD-LLR.md) is generated from those blocks by `tools/trace.py --sdd`.

## 1 The function block

Every function in `kernel/`, `ports/`, `hal/` and `apps/` (static functions included) is
preceded by a Doxygen block of this form:

```c
/**
 * @brief Collective protections.
 *
 * @llr LLR-FCS-GUI-015 The collective limit shall be the present collective plus 0.0005 per
 *      percent of engine torque margin when the margin is below 15 %, and 1 otherwise; ...
 * @llr LLR-FCS-GUI-020 The present collective used by the protections shall be decoded from
 *      the voted servo command of the previous frame, ...
 * @trace HLR-FCS-040, HLR-FCS-017
 */
static void protections(fcs_p0_t *p0)
```

(from `apps/fcs/src/fcs_guidance.c`, requirement text shortened here)

Rules:

1. `@brief` says in one line what the function is for.
2. One `@llr` per low-level requirement: the tag, the LLR ID, then the requirement text
   written to [SRS-standards.md](SRS-standards.md). Text that wraps continues on lines that
   start with ` *` followed by at least two spaces (the code uses six, aligning under the text).
3. Exactly one `@trace` per block, after the `@llr` tags, naming the parent HLRs of all LLRs
   of the block, comma-separated. If the LLRs of one function have different parents, the line
   names the union; a reviewer checks each LLR against the HLRs named.
4. `@param` and `@return` are optional: the LLRs state the interface behaviour. They are used
   where a parameter's direction or lifetime needs saying (for example `azos_init`).
5. A block for a trivial function may be one line: `/** @llr LLR-... text. @trace HLR-... */`.
6. An LLR describes behaviour that can be tested at the function's interface (inputs, outputs,
   state changes). An LLR may refer to another LLR ("shall follow LLR-HAL-SITL-002"), but must
   still contain "shall".
7. An LLR belongs to the function that implements it. Behaviour spread over several functions is
   stated in the function that decides it (for example the dispatcher) and the helpers carry
   their own LLRs.
8. Types, constants and variables use ordinary Doxygen comments (`/** ... */` or `/**< ... */`)
   and carry no `@llr`.

The Doxyfile at the repository root defines `@llr`, `@trace` and `@verifies` as aliases so that
Doxygen shows them as "Low-level requirement:", "Traces to:" and "Verifies:" paragraphs.

## 2 Module codes

| Code | Module | File |
|---|---|---|
| `AZOS-CFG`, `SCH`, `TIM`, `STA`, `SLK`, `WDG` | configuration check, scheduler, time base, statistics, slack, watchdog | `kernel/src/azos_core.c` |
| `AZOS-HM`, `LOG` | health monitor, event log | `kernel/src/azos_hm.c` |
| `AZOS-INT` | integrity services | `kernel/src/azos_integrity.c` |
| `AZOS-PAR` | partition modes | `kernel/src/azos_partition.c` |
| `AZOS-PRT` | ports | `kernel/src/azos_ports.c` |
| `PORT-HOST` | host processor port | `ports/host/azos_port_host.c` |
| `HAL-SITL` | SITL HAL | `hal/sitl/hal_sitl.c` |
| `FCS-LAN`, `CAS-001` | lane configuration, CAS table | `apps/fcs/src/fcs_lane.c` |
| `FCS-P0`, `INP`, `CCD`, `VOT-013/014`, `OUT`, `MON`, `ENG-001..004`, `WRP` | P0 input, CCDL, output vote, lane monitoring, engagement | `apps/fcs/src/fcs_p0_io.c` |
| `FCS-VOT` | voting | `apps/fcs/src/fcs_vote.c` |
| `FCS-NAV` | navigation | `apps/fcs/src/fcs_nav.c` |
| `FCS-MOD` | phases, laws, autopilot modes | `apps/fcs/src/fcs_modes.c` |
| `FCS-GUI` | guidance and protections | `apps/fcs/src/fcs_guidance.c` |
| `FCS-CTL` | control-law process | `apps/fcs/src/fcs_control.c` |
| `FCS-CLA`, `CLB`, `CLC` | control law of lane A, B, C | `apps/fcs/lanes/claw_a.c`, `claw_b.c`, `claw_c.c` |
| `FCS-ENG-010..028` | engine control | `apps/fcs/src/fcs_engine.c` |
| `FCS-BIT` | power-up and initiated BIT | `apps/fcs/src/fcs_bit.c` |
| `FCS-HLT`, `CAS-002/003` | CBIT, fault management, crew alerting | `apps/fcs/src/fcs_health.c` |
| `FCS-MNT`, `LOG` | maintenance commands, fault log | `apps/fcs/src/fcs_maint.c` |
| `FCS-IO` | P3 telemetry and maintenance I/O | `apps/fcs/src/fcs_io.c` |
| `FCS-UTL` | numeric utilities | `apps/fcs/src/fcs_util.c` |

`ENG` is used for two modules (lane engagement and engine control). The numbers do not clash,
but new LLRs for lane engagement should use a new code (for example `EGG`); see SAS.md.

## 3 Design rules

1. **Partition data.** Each FCS partition has its own data structure (`p0` to `p3` in
   `fcs_lane_t`). A process reads and writes only the structure of its own partition. Data
   cross partitions only through AZOS ports, and each port has one writer and one reader
   partition.
2. **Time.** Processes run to completion within their budget and never wait. Rates are set only
   by the schedule table; a process that runs at half rate (80 Hz) is scheduled in even or
   odd minor frames, not by a counter of its own. Times are written in milliseconds and
   converted with `FCS_FRAMES` or `FCS_HALF_FRAMES`, never as bare frame counts.
3. **Static storage.** No heap. Arrays are sized by named constants (`azos_limits.h`,
   `hal.h`, `fcs_types.h`).
4. **Inputs are untrusted.** A message from another lane or partition is used only when it is
   fresh and intact (CRC-32 for CCDL messages, the sampling port age for partition messages);
   otherwise the last good value or a safe default is used, as stated in the LLRs.
5. **Devices through the HAL.** No airborne file includes a platform header except
   `ports/host/azos_port_host.c` (host clocks: real time and the thread's processor time) and
   `hal/sitl/` (register block).
6. **One function, one job.** A process function reads its inputs, calls helpers that each
   own a part of the behaviour (and their LLRs), and publishes its outputs.
