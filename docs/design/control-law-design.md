# Control-law design

This document explains how AZOS flies its helicopter. It covers the redundant computer
architecture, the control laws, the mode logic, the guidance loops, the engine control (FADEC),
health monitoring and crew alerting, and the simulator model that all of it is tested against.

It is written for engineers who are new to the project. You do not need to know helicopters or
flight control: every special word is explained when it first appears, and the
[glossary](glossary.md) explains all of them again, with every variable and constant of the
code.

**How to read the references.** `apps/fcs/lanes/claw_a.c:claw_a_step` means the function (or
table) `claw_a_step` in that file, relative to the repository root. Requirement numbers such
as HLR-FCS-041 are in [docs/do178c/SRS-HLR.md](../do178c/SRS-HLR.md). Low-level requirements
(LLR-...) are in the source comments and collected in
[docs/do178c/SDD-LLR.md](../do178c/SDD-LLR.md).

**Code and analysis.** The statements about what the software does were first checked against
the code on `develop` at commit 573c173 and checked again, with everything merged since, at
commit 5e6d96e (section 10 lists what that check found and how it was resolved). Paragraphs
and tables marked **Analysis** are different:
they are calculations made for this document from the simulator model (linearised hover
derivatives, closed-loop poles, trim tables). They are not in the code and are not
requirements. They explain why the gains give a sensible response.

**Numbers.** Gains, limits and thresholds belong to the AZOS simulation model, not to a real
helicopter (SRS-HLR.md, section 1).

## Contents

1. [The system on one page](#1-the-system-on-one-page)
2. [Architecture](#2-architecture)
3. [Control laws](#3-control-laws)
4. [Response types and mode logic](#4-response-types-and-mode-logic)
5. [Guidance](#5-guidance)
6. [Engine control (FADEC)](#6-engine-control-fadec)
7. [Health, BIT, fault management and crew alerting](#7-health-bit-fault-management-and-crew-alerting)
8. [Simulator model](#8-simulator-model)
9. [Verification](#9-verification)
10. [Known inconsistencies](#10-known-inconsistencies)
11. [Functions described in their own documents](#11-functions-described-in-their-own-documents)

## 1 The system on one page

AZOS is a *fly-by-wire* flight control system: the pilot's controls are read by computers, and
the computers drive the hydraulic servos that move the rotor blades. There is no mechanical
link. To survive a failure, there are three identical computers, called *lanes* A, B and C.

```mermaid
flowchart LR
    PILOT["Pilot: cyclic, collective lever, pedals, buttons"]
    SA["Sensors of lane A"]
    SB["Sensors of lane B"]
    SC["Sensors of lane C"]
    LA["Lane A computer"]
    LB["Lane B computer"]
    LC["Lane C computer"]
    RA["Engage relay A"]
    RB["Engage relay B"]
    RC["Engage relay C"]
    SV["Four servos: forward, left, right, tail"]
    EI["Engine interface: median fuel demand"]
    HELI["Helicopter: rotor, engines, airframe"]
    PILOT --> SA
    PILOT --> SB
    PILOT --> SC
    SA --> LA
    SB --> LB
    SC --> LC
    LA ---|CCDL| LB
    LB ---|CCDL| LC
    LA ---|CCDL| LC
    LA --> RA
    LB --> RB
    LC --> RC
    RA --> SV
    RB --> SV
    RC --> SV
    LA --> EI
    LB --> EI
    LC --> EI
    SV --> HELI
    EI --> HELI
    HELI --> SA
    HELI --> SB
    HELI --> SC
```

In words:

- Each lane has **its own sensors** (gyros, attitude, air data, radar altimeter, GNSS,
  magnetometer, its own pick-off of the pilot's controls, rotor speed, engine data, servo
  positions) and its own channel of the engine, drive-train and fuel monitoring units.
- The lanes exchange their sensor values and their commands over the *CCDL* (cross-channel data
  link). Each lane then uses the **vote** of the three values, so all lanes work from the same
  numbers and one bad sensor is outvoted.
- Each lane computes the **whole** control law. The three lanes use three different
  implementations of the same equations (floating point, fixed point, state space), so a single
  software error cannot fail all three. This is called *dissimilarity*.
- Each lane commands its **own channel** of each of the four actuators over its actuator bus, and
  closes its own **engage relay**, which is the engage discrete of those channels. The three
  channels of one actuator push on the same mechanism, so their forces add; a channel whose relay
  is open is isolated (`sim/world.c:relays_and_servos`, `sim/actuator.c`;
  [actuators-mce.md](actuators-mce.md)).
- The engines get the **median** fuel demand of the running lanes and the majority of their
  on/off commands (`sim/world.c:engine_commands`).
- A lane that disagrees with the others is **voted out**: it opens its own relay, and when both
  other lanes vote against it, hardware opens it too (the *2-out-of-3 hardware disconnect*).

Each lane runs the AZOS real-time kernel with four *partitions* (protected software
containers). The next section describes them.

## 2 Architecture

### 2.1 Partitions

A partition has its own memory, its own time windows in the schedule and its own error
handling, so a fault in one partition cannot corrupt another. AZOS follows the ideas of the
ARINC 653 avionics standard.

| Partition | DAL | Time window (ticks of each minor frame) | What it does | Error rules |
|---|---|---|---|---|
| P0 FCS | A | 0 to 4 (mask `0x001F`) | sensor exchange, input conditioning and voting, navigation, modes, flight management, guidance, tactile cues, control law, output voting and monitoring, actuator commands and MCE channel monitoring | `k_critical_hm` |
| P1 ENGINE | A | 5 and 6 (`0x0060`) | the FADEC of both engines; drive-train, engine-oil and fuel monitoring and the fuel state | `k_critical_hm` |
| P2 HEALTH | B | 7 and 8 (`0x0180`) | built-in test, fault management, crew alerting, maintenance, fault log; selects the module schedule and owns the fault-log authority | `k_support_hm` |
| P3 IO | D | 9 (`0x0200`) | telemetry to the ground station, maintenance command lines | `k_support_hm` |

Source: `apps/fcs/src/fcs_lane.c:fcs_lane_init` (masks `LNP_P0_TICKS` to `LNP_P3_TICKS` of
`params/fcs_lane.ini`). The *DAL* (design assurance level, A is the most critical) of each
partition comes from the failure analysis in [docs/do178c/FHA.md](../do178c/FHA.md). Each
partition's data (`p0` to `p3` of `fcs_lane_t`) is also a memory region of the kernel
(`fcs_lane.c:set_region`), so every port service checks the caller's buffers against it
(section 2.4).

The separation matters. P2 is only DAL B, so the DAL A partition P0 does not trust it with
anything that could move a servo in flight: P0 ignores P2's rigging and test servo drive unless
its **own** voted data show weight on wheels and the rotor below 5 %
(`apps/fcs/src/fcs_p0_io.c:read_ports`, LLR-FCS-OUT-010, added by commit 4ce8ea6).

### 2.2 Time base and schedule

| Unit | Length | Rate | Constant |
|---|---|---|---|
| Tick | 625 µs | 1600 Hz | `AZOS_TICK_US` |
| Minor frame | 10 ticks = 6.25 ms | 160 Hz | `AZOS_MINOR_US`, `FCS_DT` |
| Major frame | 4 minor frames = 25 ms | 40 Hz | `AZOS_MINORS_PER_MAJOR` |

Commit 2793ef8 moved the time base from a 1 ms tick, 10 ms minor frame and 100 ms major frame to
these values. Every timer in the flight software is written as a time (`FCS_FRAMES(ms)`), so each
kept its duration.

The schedule is a fixed table (`apps/fcs/src/fcs_lane.c:fcs_lane_init`, calls of `set_proc`):

| Process | Partition | Function | Runs in | Rate | Tick | Budget (µs) | Critical |
|---|---|---|---|---|---|---|---|
| input | P0 | `fcs_p0_io.c:fcs_proc_input` | every minor frame | 160 Hz | 0 | 300 | yes |
| fms | P0 | `fcs_fms.c:fcs_proc_fms` | first of the major frame | 40 Hz | 0 | 300 | yes |
| vote | P0 | `fcs_p0_io.c:fcs_proc_vote` | every | 160 Hz | 1 | 300 | yes |
| nav | P0 | `fcs_nav.c:fcs_proc_nav` | every | 160 Hz | 1 | 250 | yes |
| modes | P0 | `fcs_modes.c:fcs_proc_modes` | every | 160 Hz | 2 | 250 | yes |
| guidance | P0 | `fcs_guidance.c:fcs_proc_guidance` | every | 160 Hz | 2 | 300 | yes |
| claw | P0 | `fcs_control.c:fcs_proc_claw` | every | 160 Hz | 3 | 500 | yes |
| output | P0 | `fcs_p0_io.c:fcs_proc_output` | every | 160 Hz | 4 | 500 | yes |
| engine | P1 | `fcs_engine.c:fcs_proc_engine` | every | 160 Hz | 5 | 500 | yes |
| eng_mon | P1 | `fcs_engine.c:fcs_proc_eng_monitor` | even | 80 Hz | 6 | 400 | no |
| cbit | P2 | `fcs_health.c:fcs_proc_cbit` | even | 80 Hz | 7 | 350 | no |
| faults | P2 | `fcs_health.c:fcs_proc_faults` | odd | 80 Hz | 7 | 350 | no |
| bit_maint | P2 | `fcs_bit.c:fcs_proc_bit` | every | 160 Hz | 8 | 500 | no |
| telemetry | P3 | `fcs_io.c:fcs_proc_telemetry` | even | 80 Hz | 9 | 500 | no |
| maint_io | P3 | `fcs_io.c:fcs_proc_maint_io` | odd | 80 Hz | 9 | 500 | no |
| os_health | P2 | `fcs_health.c:fcs_proc_os_health` | first of the major frame | 40 Hz | 7 | 250 | no |

The budgets are the parameters `LNP_BUDGET_*_US` of `params/fcs_lane.ini` (`FMS_BUDGET_US` of
`params/fcs_fms.ini` for `fms`) and the ticks `LNP_TICK_*`.

The order inside one minor frame is the order of the data flow: read the sensors and, once per
major frame, step the flight management (tick 0), vote and estimate (tick 1), choose the modes
and compute the commands (tick 2), run the control law (tick 3), vote the outputs and drive the
servos (tick 4). A sensor sample therefore reaches the servos in the same minor frame, about
2.5 ms after it was read. (The sample itself is older when it is read: it travelled over the
avionics buses first, section 11.)

The table above is the schedule `FLIGHT`. The lane configuration has a second *module schedule*,
`MAINT` (`fcs_lane.c:k_schedules`); P2, the only partition allowed to change schedules
(`schedule_authority`), selects `MAINT` while maintenance mode is active and `FLIGHT` otherwise
(`fcs_maint.c`, `azos_schedule_set`), and the kernel changes schedules only at a major-frame
boundary (HLR-AZOS-030 to 032). Both schedules release the same processes; `MAINT` gives
ground-only functions a schedule of their own that does not touch the flight schedule.

A *critical* process must run every time it is due. At the end of each major frame the kernel
counts the runs of every critical process; a shortfall is a *sequence error*, and the watchdog is
serviced only when there was none (`kernel/src/azos_core.c:end_major`). In the simulator a lane
whose watchdog is not serviced for 250 ms is reset (`sim/world.c:world_step`).

A *slack* process, `health_slack` (`apps/fcs/src/fcs_health.c:fcs_slack_health`), uses spare
time: it alternates a March C- RAM test over 16 words (`HLT_SCRUB_WORDS`) with a check of the
kernel configuration CRC. After the slack processes the kernel runs its own continuous BIT
(`azos_cbit_step`, enabled for every test by `AZOS_CBIT_MASK_ALL`): RAM, code and configuration
CRC-32, processor known answers, timer cross-check, watchdog window, stacks and guard words, and
traps (HLR-AZOS-041 to 048).

### 2.3 Health-monitor rules

When the kernel detects an error it applies the rule of the partition for that error class
(`apps/fcs/src/fcs_lane.c`, tables `k_critical_hm`, `k_support_hm`, `k_module_hm`). A rule has an
action and a threshold: below the threshold the error is only logged, from the threshold on the
action is taken (`kernel/src/azos_hm.c:azos_hm_raise`).

| Error class | P0, P1 (`k_critical_hm`) | P2, P3 (`k_support_hm`) | Not attributed (`k_module_hm`) |
|---|---|---|---|
| BUDGET (a process ran too long) | log (host timing is not deterministic; measured in processor time, [os-timing.md](os-timing.md)) | log | log |
| FRAME_OVERRUN (a tick came before the last one's work ended; on the host, a tick's work ended over 50 ms late in real time) | log | log | log |
| ACCESS (port or memory outside the partition) | reset the module | restart the partition | log |
| PORT_OVERFLOW | log | log | log |
| SEQUENCE (a critical process missed a run) | reset the module from the 2nd | log | reset the module from the 2nd |
| APPLICATION | log | restart the partition from the 3rd | log |
| NUMERIC | log | log | log |
| HARDWARE (for example the RAM test) | reset the module | reset the module | reset the module |
| CONFIG_CRC | reset the module | reset the module | reset the module |
| MEMORY (a buffer outside the caller's memory regions) | reset the module | restart the partition | log |
| STACK (stack use over the budget, damaged guard words) | log (host stack use depends on the compiler options) | log | log |
| IMAGE (code image CRC) | reset the module | reset the module | reset the module |

The thresholds "from the 2nd" and "from the 3rd" are `LNP_HM_SEQUENCE_RESET` and
`LNP_HM_APPLICATION_RESTART`. Every health-monitor error is also written to the kernel's event
log and to its central fault log with the fault code of its detection point (LLR-AZOS-HM-005,
LLR-AZOS-HM-410; section 7.4). "Reset the module" reboots the whole lane. The flight-critical
partitions fail-stop on an integrity error: a lane that has lost its integrity stops and is
outvoted rather than going on with corrupt data. P2 and P3 are restarted, because losing them for a moment does not affect
flight.

### 2.4 Data flow and ports

Partitions talk only through kernel *ports*. A *sampling port* holds the latest message; a read
returns it with its age, and reports it stale when it is older than the port's refresh period
(`kernel/src/azos_ports.c:azos_sampling_read`). A *queuing port* is a first-in first-out queue.

```mermaid
flowchart LR
    subgraph P0["P0 FCS, DAL A"]
        IN["input"] --> VO["vote"] --> NA["nav"] --> MO["modes"] --> GU["guidance"] --> CL["claw"] --> OU["output"]
    end
    subgraph P1["P1 ENGINE, DAL A"]
        EN["engine"]
        EM["eng_mon"]
    end
    subgraph P2["P2 HEALTH, DAL B"]
        CB["cbit"]
        FA["faults"]
        BI["bit_maint"]
    end
    subgraph P3["P3 IO, DAL D"]
        TL["telemetry"]
        MI["maint_io"]
    end
    OU -->|fcs_to_eng| EN
    EN -->|eng_to_fcs| OU
    OU -->|fcs_status| BI
    EM -->|eng_status| CB
    BI -->|health_to_fcs| OU
    BI -->|health_to_eng| EN
    OU -->|tlm_fcs| TL
    EN -->|tlm_eng| TL
    FA -->|tlm_health| TL
    MI -->|maint_req| BI
    BI -->|maint_rsp| MI
```

| Port | Kind | From, to | Refresh or depth | Main contents |
|---|---|---|---|---|
| `fcs_to_eng` | sampling | P0 to P1 | 30 ms | voted engine sensors, engine switches, rotor speed, collective axis command, weight on wheels, phase (`fcs_p0_io.c:publish`) |
| `eng_to_fcs` | sampling | P1 to P0 | 30 ms | engine states, smallest torque, TOT and N1 margins, any running, any starting, all out, OEI, fuel state (`fcs_engine.c:fcs_proc_engine`) |
| `fcs_status` | sampling | P0 to P2 | 50 ms | phase, laws, autopilot, sensor and input failures, CCDL links and rejected messages, engaged and voted-out lanes, servo errors, hydraulics, bus, buttons, conditioning, navigation, cue, actuator (MCE) and flight-management detections |
| `eng_status` | sampling | P1 to P2 | 50 ms | engine states and exceedances, aborts, relights, failures, drive-train, oil and fuel detections (`fcs_engine.c:fcs_proc_eng_monitor`) |
| `health_to_fcs` | sampling | P2 to P0 | 50 ms | PBIT status, maintenance and rigging, rig drive, auxiliary pump, reset count, IBIT relay test, IBIT channel test (one lane's MCE channels alone) |
| `health_to_eng` | sampling | P2 to P1 | 50 ms | engine start inhibit |
| `tlm_fcs`, `tlm_eng` | sampling | P0, P1 to P3 | 50 ms | telemetry for the ground station |
| `tlm_health` | sampling | P2 to P3 | 100 ms | CAS list, master lamps, BIT, health |
| `maint_req` | queuing | P3 to P2 | 4 messages | maintenance command lines |
| `maint_rsp` | queuing | P2 to P3 | 48 messages | maintenance reply lines |

The CCDL is not a kernel port: it goes through the hardware abstraction layer (`hal_ops_t`
functions `ccdl_send` and `ccdl_recv`).

### 2.5 The cross-channel data link (CCDL)

Each lane sends two messages every minor frame, on two channels:

```mermaid
sequenceDiagram
    participant A as Lane A
    participant B as Lane B
    participant C as Lane C
    Note over A,C: tick 0, input
    A->>B: sensor message, channel 0
    A->>C: sensor message, channel 0
    Note over A,C: tick 1, vote, each lane votes the three sensor messages
    Note over A,C: tick 3, claw
    A->>B: command message, channel 1
    A->>C: command message, channel 1
    Note over A,C: tick 4, output, each lane votes the three commands
```

(Lanes B and C send the same messages; the diagram shows lane A only.)

- The **sensor message** (`ccdl_sensor_msg_t`, sent by `fcs_p0_io.c:fcs_proc_input`) holds every
  sensor reading (IMU, AHRS, air data, radar altimeter, GNSS, inceptors, rotor speed, both
  engines, magnetometer, servo positions, hydraulics, bus voltage), the autopilot selections, the
  cockpit discretes and buttons, a valid bit per sensor group, the flags of the raw values outside
  the groups (`raw_ok`), the lane's state, its route validation (status, upload number and CRC of
  the latest route) and a message counter.
- The **command message** (`ccdl_cmd_msg_t`, sent by `fcs_control.c:fcs_proc_claw`) holds the
  four servo commands, the four control-law integrators, thirteen guidance states (`GEQ_*`: nine
  guidance references and integrators and four slow navigation states, section 2.8), the lane's
  state, engaged flag, phase, law, autopilot modes and vote-out *ballot*, its tactile cues
  (soft stop, detent, shaker level and sources), the state of its four MCE channels (section
  2.7) and its active route (upload number, CRC, leg and mission phase, section 5.9).

The structures exist only in memory. On the link each message is serialised byte by byte, with
a header (type, layout version, sending lane) and a CRC-32 (`apps/fcs/src/fcs_ccdl.c`; the byte
layout is in [avionics-buses.md](../icd/avionics-buses.md)).

A received message is accepted (`fcs_p0_io.c:ccdl_receive`, LLR-FCS-CCD-001) only when:

1. the channel's decoder (`fcs_ccdl_sens_decode`, `fcs_ccdl_cmd_decode`) accepts its length,
   CRC-32, layout version, type and sending lane, and
2. its counter differs from the last accepted one and is later (less than `FCS_CCDL_SEQ_HALF`,
   2³¹, ahead). This rejects a *replayed* (old, resent) message. Once the link's stale count
   has reached `VOT_CCDL_STALE_LIMIT` any new counter is accepted, so a lane that rebooted and
   restarted its counter is taken back.

A message that fails a decoder check sets that check's bit in the lane's rejected-message
indication for `FCS_CCDL_REJ_HOLD` (16 frames, 100 ms); P2 reports each check with its own
fault code, `FLT_CCDL_LENGTH` (300) to `FLT_CCDL_LANE` (304) (LLR-FCS-CCD-004,
LLR-FCS-HLT-602). Each rejected frame adds one to the link's stale count; an accepted
frame resets it. A link is **down** when the sensor or command stale count reaches
`VOT_CCDL_STALE_LIMIT` (5 frames, 30 ms) (`fcs_p0_io.c:monitor_lanes`).

### 2.6 Sensor voting

Every lane votes every sensor group with the same rule (`apps/fcs/src/fcs_vote.c:vote_group`):

- A lane's group is **used** when its message is fresh, its valid bit is set, it has not been
  declared failed, and every value is a finite number.
- The voted value is the **median** of three used values, the **mean** of two, or the single
  value (`fcs_vote.c:fcs_vote_value`). The median is also called *mid-value select*: one wrong
  value, however wrong, cannot get through. Angles (heading) are voted on the circle.
- **Monitoring** needs three values: a lane whose value differs from the vote by more than the
  threshold for `VOT_SENSOR_PERSIST` (16 frames, 100 ms) in a row is declared failed. The failure
  is *latched*: it stays until an FCC reset.
- A group is valid (`v.ok[g]`) while at least one lane provides it.

| Group | Values | Miscompare thresholds |
|---|---|---|
| IMU | p, q, r (rad/s); ax, ay, az (m/s²) | 0.06 rad/s; 2.0 m/s² |
| AHRS | φ, θ, ψ (rad) | 0.06, 0.06, 0.10 rad |
| Air data | IAS (m/s), baro altitude (m), baro rate (m/s) | 4, 20, 2.5; IAS and baro rate are not compared below 15 m/s (`FCP_AIR_LOWSPEED`, rotor downwash) |
| Radar altimeter | height (m) | 4 + 0.06 × height (`FCP_RADALT_THR_K`, scale error) |
| GNSS | north, east, altitude (m); velocities (m/s) | 20 m; 1.5 m/s |
| Inceptors | lon, lat, coll, ped | 0.08 |
| Rotor speed | NR (%) | 3 |
| Engine 1, engine 2 | N1 (%), TOT (°C), torque (%), oil pressure (bar) | 4, 40, 6, 1.5 |
| Servo positions (LVDT) | four positions | 0.08 |
| Magnetometer | body field x, y, z (nT) | 4000 (`FCP_MAG_THR`) |

Source: `fcs_vote_params.h` (`params/fcs_vote.ini`) and, for the magnetometer and the
radar-altimeter and air-data rules, `fcs_filter_params.h` (`params/fcs_filter.ini`), used by
the table `k_groups` and `fcs_vote.c:value_compared`. Why these thresholds hold at the `high`
sensor-error level is in [noise-models.md](noise-models.md) section 3.

Other inputs are voted one by one (`fcs_vote.c:vote_value_input`, `vote_discrete_input`):
hydraulic pressures (threshold 20 bar), the selected heading (0.035 rad),
altitude (5 m), speed (1 m/s) and waypoint (5 m) use the median; weight on wheels and the
switches use the majority (more than half of the used lanes); each button bit uses its own
majority; the engine switches use the median rounded. Discretes must disagree for
`VOT_DISCRETE_PERSIST` (1 s) before a lane's input is latched as failed.

### 2.7 Output voting, lane monitoring and engagement

Every frame, in tick 4, each lane runs `fcs_p0_io.c:fcs_proc_output`:

```mermaid
flowchart TB
    A["read_ports: engine and health messages, P0's own maintenance interlock"] --> B["check_wrap: read back the servo drive"]
    B --> C["vote_outputs: median of the commands of the engaged, not voted-out lanes"]
    C --> D["monitor_lanes: CCDL links, miscompares, ballots, vote out"]
    D --> E["decide_engage: lane state and engage relay"]
    E --> F["fcs_act_output, act_write: actuator-bus commands, relay; fcs_cue_output: tactile cues"]
    F --> G["equalise: integrators and guidance states"]
    G --> H["publish: ports to P1, P2 and P3"]
```

**Output vote** (`fcs_p0_io.c:vote_outputs`). A lane's command is *used* when it is fresh, the lane
says it is engaged, and it has not been voted out. Each servo command is the median (or mean, or
single value) of the used commands. With no used command the lane uses its own.

**Monitoring** (`fcs_p0_io.c:monitor_lanes`). For each lane j:

- the *miscompare* is the largest difference, over the four servos, between lane j's command and
  the vote;
- the miscompare counter counts up while lane j is used, at least two lanes are used, the
  miscompare is above `VOT_OUTPUT_THRESHOLD` (0.06), and neither this lane nor lane j is in a phase
  with the rotor stopped (POWER_UP, PBIT, GROUND_OFF, MAINTENANCE, PBIT_FAIL); otherwise it
  resets;
- this lane puts lane j in its **ballot** when the counter reaches `VOT_OUTPUT_PERSIST` (8 frames,
  50 ms) or the CCDL link to lane j is down.

A lane is **voted out** when at least two ballots from fresh messages name it. The vote-out is
latched until an FCC reset.

**Wrap-around** (`fcs_p0_io.c:check_wrap`). While engaged, a lane reads back each actuator's
position against the position command it sent on its actuator bus. A difference above
`VOT_WRAP_THRESHOLD` (0.05) for `VOT_WRAP_PERSIST` (5 frames, 30 ms) is a wrap fault: the lane's
own output hardware is not doing what it was told.

**Actuator channels** (`apps/fcs/src/fcs_act.c`). Each lane commands its own channel of each
actuator's motor control electronics (MCE) over its actuator bus. It checks the channel's
status messages, uses the other lanes' channel records (carried in the command message) to tell
a halted channel from a deaf one, trims its command to share the load with the other channels
(equalisation), and commands its channel off on a lost status or a force fight
([actuators-mce.md](actuators-mce.md) section 5).

**Engagement** (`fcs_p0_io.c:decide_engage`). The lane state follows this diagram:

```mermaid
stateDiagram-v2
    [*] --> PBIT
    PBIT --> OPERATE: PBIT passed
    PBIT --> FAILED: PBIT failed
    OPERATE --> FAILED: own fault
    FAILED --> OPERATE: FCC reset and PBIT passed
```

An *own fault* is: this lane's own miscompare counter reached 8, or this lane is voted out, or it
has a wrap fault. Then the lane is engaged (its relay closed) when **all** of these hold:

- the state is OPERATE and PBIT passed;
- there is no own fault and P2 does not force a disengagement (IBIT relay test);
- the lane was already engaged, **or** its command has agreed with the vote for
  `VOT_REENGAGE_FRAMES` (160 frames, 1 s), **or** no other lane is engaged.

The last rule makes the first lane to finish PBIT engage at once, and makes a lane coming back
after a reset wait until it agrees with the others.

An **FCC reset** (cockpit button) is counted by P2 and seen by P0 as a new reset count. It
clears the own faults, the ballots, the vote-outs, the counters and the agreement count, and
returns a FAILED lane to OPERATE if PBIT passed.

In the simulator, hardware does the rest (`sim/world.c:relays_and_servos`): a lane's relay is
closed only when the lane is running, asks to engage, is not named in the ballots of **both**
other lanes, and its watchdog is alive. A halted lane keeps its relay until its watchdog bites
(250 ms).

The lane states OFF, BOOT and HALTED of `fcs_lane_state_t` are *observer* states: a lane never
sets them for itself. A lane reports OFF for another lane whose command messages are not fresh
(`fcs_p0_io.c:publish`), and the simulator reports OFF, BOOT or HALTED for a lane that is
powered off, still starting, or halted by its kernel (`sim/sitl_main.c:lane_state_name`). The
numeric codes are part of the CCDL state byte, so the enumeration keeps them.

### 2.8 Equalisation and tracking

Each lane integrates its own errors. Small differences (sensor noise before the vote, rounding
in fixed point) would make the three integrators drift apart until the monitors voted out a
healthy lane. To prevent this, every frame, after the servos are driven
(`fcs_p0_io.c:fcs_proc_output`):

- **Integrator equalisation.** With at least two used lanes, each lane sets its four control-law
  integrators to the vote of the integrators in the used lanes' command messages
  (`claw->equalize`, HLR-FCS-017).
- **Guidance equalisation.** A lane that is **not** engaged also takes the vote of the nine
  guidance states (velocity-loop integrators and commands, position, altitude, heading and
  speed references) (`fcs_p0_io.c:equalize_guidance`, LLR-FCS-OUT-009). Without this, a
  restarted lane's command differed from the vote by about 0.09 and could never re-engage
  (commit 2df2e4d). In the same way it takes the vote of the four slow navigation states
  (ground elevation, barometric bias, wind north and east) once it has started each estimate
  itself, so that it does not wait for their 30 to 60 s time constants (LLR-FCS-OUT-102).
- **Tracking.** With no used lane at all, the servo positions valid and the aircraft airborne,
  each lane sets its integrators so that its output equals the present servo positions: the
  inverse of the mixing (`fcs_p0_io.c:track_servos`). The first lane to engage then takes over
  without a jump (*bumpless*).

## 3 Control laws

### 3.1 Interface, axes and signs

The control law of each lane is a table of three functions, `fcs_claw_ops_t` (`init`, `step`,
`equalize`), so the rest of the software does not know which implementation it runs. Lane A
uses `fcs_claw_a`, lane B `fcs_claw_b`, lane C `fcs_claw_c`
(`apps/fcs/src/fcs_lane.c:fcs_claw_for_lane`).

Inputs (`fcs_claw_in_t`, filled by `fcs_control.c:fcs_proc_claw`): the active law and heave mode,
weight on wheels, attitude θ φ and body rates p q r, vertical speed ḣ, rotor speed NR, the
commands from guidance (θ_cmd, φ_cmd, p_cmd, q_cmd, r_cmd, ḣ_cmd), the raw pilot inputs, the
collective limit, the collective bias, and the rigging commands.

Outputs (`fcs_claw_out_t`): four **axis** commands, four **servo** commands and the four
integrators.

| Axis | Range | Positive means | Moves |
|---|---|---|---|
| Collective (`AXIS_COLL`) | 0..1 | more blade pitch, more thrust | all main-rotor blades together, 0 to 18° |
| Longitudinal (`AXIS_LON`) | −1..1 | **nose down**, the same sense as forward stick | longitudinal cyclic B1, ±10° |
| Lateral (`AXIS_LAT`) | −1..1 | roll right | lateral cyclic A1, ±7° |
| Pedal (`AXIS_PED`) | −1..1 | nose right | tail-rotor pitch, 7° − 18°·pedal |

Because the longitudinal axis is nose-down positive while the pitch attitude θ is nose-up
positive, the pitch equations below carry a minus sign.

### 3.2 NORMAL law

NORMAL law is the full law, used when attitude and body rates are valid (HLR-FCS-041). In flight
it gives:

**Pitch and roll: attitude command with rate damping and integral action.**
`apps/fcs/lanes/claw_a.c:claw_a_step`, LLR-FCS-CLA-005:

$$e_\theta = \theta_{cmd} - \theta, \qquad I_p \mathrel{+}= K_{I\theta}\, e_\theta\, \Delta t, \quad |I_p| \le 0.5$$

$$u_{lon} = -\left(K_\theta\, e_\theta + I_p - K_q\, q\right)$$

$$e_\phi = \phi_{cmd} - \phi, \qquad I_r \mathrel{+}= K_{I\phi}\, e_\phi\, \Delta t, \quad |I_r| \le 0.5$$

$$u_{lat} = K_\phi\, e_\phi + I_r - K_p\, p$$

The proportional term pushes toward the commanded attitude, the rate term opposes the measured
rate (it damps the motion), and the integrator removes the steady error: it finds the cyclic
needed to *trim* (hold the attitude against the steady aerodynamic moments).

These are the loop terms. Since 2026-12 the output is not the loop terms themselves but the
direct law plus the integrator plus the loop terms' difference from the direct law, limited to an
envelope, and the attitude references reach the law at a limited rate: section 3.10. Inside the
envelope the law is the one written here.

**Yaw: rate command with collective feedforward** (LLR-FCS-CLA-007):

$$e_r = r_{cmd} - r, \qquad I_y \mathrel{+}= K_{Ir}\, e_r\, \Delta t, \quad |I_y| \le 0.8$$

$$u_{ped} = -K_{ff}\,(u_{coll} - 0.5) + K_r\, e_r + I_y$$

More collective means more rotor torque, which turns the fuselage the other way; the tail rotor
must push harder. The *feedforward* term $-K_{ff}(u_{coll}-0.5)$ adds that pedal at once,
instead of waiting for a yaw error.

**Heave (collective): the commanded heave mode** (`claw_a.c:heave_a`, LLR-FCS-CLA-003). The
guidance chooses the mode (section 5.6):

| Heave mode | Collective output | Integrator |
|---|---|---|
| `HV_VSPEED`, `HV_ALT_HOLD` | $u_{coll} = I_h + K_h\, e_h$, with $e_h = \text{clamp}(\dot h_{cmd} - \dot h, \pm 4\ \text{m/s})$ | $I_h \mathrel{+}= K_{Ih}\, e_h\, \Delta t$, plus 0.25/s on the ground while a climb is commanded; clamped 0..1 |
| `HV_NR_GOV` (autorotation) | $u_{coll} = I_h + K_{NR}\,(NR - 100) + \text{bias}$ | $I_h \mathrel{+}= K_{INR}\,(NR - 100)\,\Delta t$, clamped 0..1 |
| `HV_GROUND` | $u_{coll} = I_h$ | moves toward flat pitch 0.05 at 0.3/s |
| `HV_DIRECT` | $u_{coll} = $ lever | set to the lever |

The output is clamped to 0..collective limit, and when the output before that clamp exceeds the
limit the excess is taken off the integrator, which stays within 0..1 (LLR-FCS-CLA-004,
HLR-FCS-200). This is the *anti-windup* of the heave axis, by back-calculation: while the
protections hold the collective down, the integrator settles where integrator plus proportional
term equals the limit, so it cannot grow behind the limit, and the proportional term is never
lost. Section 5.8 explains why the integrator must not simply be clamped to the limit.

**Coming off the limit** (LLR-FCS-CLA-240, HLR-FCS-246). Back-calculation has a price while the
demand is *above* the limit: with a vertical-speed error at its 4 m/s limit the integrator sits
0.24 below the collective limit. If the demand then falls (the lever goes back to the detent in
a climb that the power limit did not allow), the proportional term changes sign and the
collective would start from the lowered integrator: limit − 2 × 0.24. Each lane therefore keeps
the amount the limit has taken off its integrator (*lent*, never more than the positive
proportional term) and the limit at which it was taken; while something is lent and the
collective falls below that limit, the integrator gets it back, so the collective stays at the
limit until the proportional term has fallen to zero and then follows it down. A limit that
lets go while the demand lasts finds integrator plus proportional term at the old limit, as
before: no step. Section 5.8 has the measurements.

In autorotation the logic is reversed from normal flight: if NR is above 100 %, the rotor has
energy to spare, so the collective goes **up** to use it; if NR falls, the collective goes down to
let the air drive the rotor faster.

### 3.3 DEGRADED law

DEGRADED law is used when the attitude is lost but the body rates are valid (HLR-FCS-042,
LLR-FCS-CLA-006). Pitch and roll become *rate command*: the guidance sets
q_cmd = −20°/s × lon and p_cmd = 40°/s × lat (`fcs_guidance.c:fcs_proc_guidance`).

$$u_{lon} = -\left(K_{qr}\,(q_{cmd} - q) + I_p\right), \qquad I_p \mathrel{+}= K_{Iqr}\,(q_{cmd}-q)\,\Delta t$$

$$u_{lat} = K_{pr}\,(p_{cmd} - p) + I_r, \qquad I_r \mathrel{+}= K_{Ipr}\,(p_{cmd}-p)\,\Delta t$$

The integrator of a rate error is an attitude error, so a centred stick holds the attitude that
was reached. Yaw is the same as in NORMAL law, with r_cmd = 30°/s × pedal. The heave mode is
`HV_DIRECT`: the lever sets the collective. DEGRADED law applies on the ground too; only NORMAL
law has a separate ground branch.

### 3.4 DIRECT law

DIRECT law is the last resort, used when the body rates are lost or when the pilot selects it
with the direct-law switch (HLR-FCS-043, LLR-FCS-CLA-009). The servos follow the controls, with
rate damping while the rates are still valid, and no integrators:

$$u_{lon} = K_{dir}\,\text{lon} + K_{qd}\,q, \qquad u_{lat} = K_{dir}\,\text{lat} - K_{pd}\,p$$

$$u_{ped} = K_{dir}\,\text{ped} - K_{ff}\,(u_{coll} - 0.5) - K_{rd}\,r, \qquad u_{coll} = \text{lever}$$

(The $K_{qd}$, $K_{pd}$, $K_{rd}$ terms are dropped when the rates are invalid.) The three
integrators are held at zero.

No protection acts in DIRECT law (LLR-FCS-GUI-041): the collective limit is 1, so the lever can
overtorque the engines, droop the rotor or, after a double engine failure, stall it, as with a
mechanical control. What the aircraft then does is measured in `tests/scenarios/test_departure_scn.c`:

| Case | Result |
|---|---|
| Tail rotor drive failure in the hover, pedal at its stop | 200 deg/s of yaw in 3 s, nearly three turns in 6 s; engines to idle and the lever down: the spin falls below half, a vertical autorotation |
| Both engines lost at 40 m/s, lever held | rotor down to 64 %, 53 deg of attitude, 86 deg of heading and 19 m/s of descent within 8 s: loss of control |
| The same, lever down after 1 s | rotor 80 to 100 %, a steady autorotation at 12 m/s down |
| Lever down 0.15 in the hover, spot held, then above the hover collective | descent 14.5 m/s, then 19.5 m/s: more collective deepens the vortex ring |
| The same, nose 15 deg down after the lever comes up | 1.4 m/s down after 10 s: out of the ring with speed |

### 3.5 On the ground

On the ground in NORMAL law (HLR-FCS-044, LLR-FCS-CLA-008) the attitude integrators are held at
zero, the cyclic has 0.3 of its flight authority ($u_{lon} = 0.3\,\text{lon}$,
$u_{lat} = 0.3\,\text{lat}$), and the pedals drive the tail rotor directly
($u_{ped} = -K_{ff}\,(u_{coll} - 0.5) + K_{dir}\,\text{ped}$). The collective is in `HV_GROUND` (flat pitch)
unless a climb is commanded. A helicopter on its skids cannot respond to an attitude command, so
an integrator would wind up and the aircraft could tip over (*dynamic rollover*) when it lifts.

### 3.6 Law-change fader

A change of law or of weight on wheels must not cause a jump (HLR-FCS-046, LLR-FCS-CLA-010). At
the change, each axis keeps the difference between its last output and its new output as an
offset, and the offset decays by `A_FADE` = 1 − Δt per frame:

$$o \leftarrow (y_{prev} + o) - y_{new}\ \text{(at a change)}, \qquad o \leftarrow (1 - \Delta t)\, o\ \text{(every frame)}, \qquad u = y + o$$

$(1-\Delta t)^{1/\Delta t} \approx e^{-1}$, so the offset fades with a 1 s time constant.

### 3.7 Limits and mixing

After the fader, the axis commands are clamped (collective 0..1, the others −1..1) and mixed into
the four servos (HLR-FCS-045, LLR-FCS-CLA-011):

$$z_0 = 0.6\,(2\,u_{coll} - 1)$$

$$s_{fwd} = z_0 - 0.4\,u_{lon}, \qquad s_{left} = z_0 + 0.4\,u_{lat}, \qquad s_{right} = z_0 - 0.4\,u_{lat}, \qquad s_{tail} = u_{ped}$$

each clamped to −1..1. Moving all three swashplate servos together changes the collective;
moving the forward servo alone tilts the plate fore and aft; moving left against right tilts it
sideways. The simulator decodes the same geometry (`sim/heli.c:heli_decode_swash`). While
rigging is active (maintenance on the ground), the servo outputs are the rigging commands
instead.

**Anti-windup summary.** Every integrator is clamped: ±0.5 in pitch and roll, ±0.8 in yaw, 0..1
in heave, where the collective limit also takes its excess off the integrator
(back-calculation) and the integrator gets the proportional part of it back when the demand
falls (section 3.2). The guidance velocity integrators are clamped to ±2.5 m/s² (section 5.2) and the governor
integrator to ±0.5 with back-calculation (section 6.4).

### 3.8 Gains

The gains are parameters of the common control-law specification in `params/fcs_claw.ini`
(`fcs_claw_params.h`), shared by the three lanes: lane A uses them as `azos_f32`, lane B converts
them to Q16.16 at compile time (`B_*` in `claw_b.c`), lane C holds them in its gain-set tables
(`k_normal`, `k_degraded`, `k_heave`, `k_nr`, `k_direct`). The values have not changed since the
first commit of the flight software (e950912), except the fader constant (rewritten as 1 − Δt
when the frame rate changed, 2793ef8) and the heave error limit (added in 2df2e4d); until the
parameter database they were `#define`s in each lane (A_KTH and so on in `claw_a.c`, since renamed).

| Gain | Value | Unit | Meaning | Reasoning |
|---|---|---|---|---|
| `CLAW_KTH` | 3.3 | per rad | pitch attitude | full longitudinal axis at 0.30 rad (17°) of pitch error |
| `CLAW_KITH` | 1.0 | per rad s | pitch integral | trims out a steady error in about 3 s (Analysis below) |
| `CLAW_KQ` | 1.43 | per rad/s | pitch rate damping | makes the pitch response critically damped (Analysis) |
| `CLAW_KPH` | 2.41 | per rad | roll attitude | full lateral axis at 0.41 rad (24°) |
| `CLAW_KIPH` | 0.7 | per rad s | roll integral | |
| `CLAW_KP` | 0.535 | per rad/s | roll rate damping | the roll axis is lighter and more damped than pitch |
| `CLAW_KR` | 1.0 | per rad/s | yaw rate | |
| `CLAW_KIR` | 1.5 | per rad | yaw integral | holds the heading against the torque changes |
| `CLAW_KPED_FF` | 0.6 | per unit collective | pedal feedforward | zero at collective 0.5, close to the hover collective 0.52 (Analysis) |
| `CLAW_KH` | 0.06 | per m/s | vertical speed | |
| `CLAW_KIH` | 0.04 | per m | vertical-speed integral | |
| `CLAW_HV_ERR_MAX` | 4 | m/s | heave error limit | stops a large error from slamming the collective (2df2e4d) |
| `CLAW_GROUND_RAMP` | 0.25 | per s | take-off collective ramp | flat pitch to hover collective in about 2 s |
| `CLAW_FLAT_PITCH` | 0.05 | | ground collective | |
| `CLAW_KNR` | 0.02 | per % | autorotation NR gain | 5 % of NR error moves the collective by 0.1 |
| `CLAW_KINR` | 0.01 | per % s | autorotation NR integral | |
| `CLAW_KQR`, `CLAW_KIQR` | 0.8, 1.0 | | DEGRADED pitch rate | |
| `CLAW_KPR`, `CLAW_KIPR` | 0.4, 0.8 | | DEGRADED roll rate | |
| `CLAW_KDIR` | 0.6 | | DIRECT stick gain | 0.6 of full authority at full stick |
| `CLAW_KQD`, `CLAW_KPD`, `CLAW_KRD` | 0.5, 0.3, 0.5 | per rad/s | DIRECT damping | adds damping without integrators (Analysis) |
| `CLAW_INT_ATT`, `CLAW_INT_YAW` | 0.8, 0.8 | | integrator limits | most of the authority for trim: with the envelope the trim holds the whole steady cyclic (0.5 until 2026-12) |
| `CLAW_AUG_LON`, `CLAW_AUG_LAT`, `CLAW_AUG_PED` | 0.12, 0.12, 0.4 | | augmentation limits (section 3.10) | the monitor's band 0.2 less 0.08 for its own sensors; the pedal band is not narrowed |
| `CLAW_ENV_CYC`, `CLAW_ENV_RATE`, `CLAW_ENV_ARM` | 0.14, 0.035/s, 2.1 s | | the monitor's band kept to (section 3.10) | the monitor's band 0.2 less 0.06; its trim's rate; its start of watching |
| `CLAW_AUG_WQ`, `CLAW_AUG_WP`, `CLAW_AUG_WR` | 1.719 | per rad/s | widening on the damping side | 0.03 per deg/s, as the monitor; more than the extra damping of the loops |
| `CLAW_AUG_KC`, `CLAW_AUG_TC` | 1.5, 3 s | | collective widening | the cyclic trim moves with the collective at speed (section 3.10) |
| `CLAW_TRIM_RATE`, `CLAW_TRIM_RATE_YAW` | 0.035, 0.2 | per s | rate of the integrators | the trim changes of speed changes; 0.03/s overstressed the autorotative landing from 45 m/s |
| `CLAW_THETA_REF_RATE`, `CLAW_PHI_REF_RATE` | 20, 30 | deg/s | rate of the attitude references | steps become ramps; 10 deg/s in pitch spoiled the hover stop |
| fader (`A_FADE`, `B_FADE`, `k_fade`) | 1 − Δt | | fader | 1 s time constant; each lane derives it from the frame period (`FCS_DT`, lane B `CLB_DT`) |

**Analysis: hover dynamics of the model.** Small open-loop steps of each control from a 300 m
hover trim (a probe program linked with `sim/heli.c`, not part of the repository) give these
approximate derivatives:

| Axis | Control power | Damping |
|---|---|---|
| Pitch | q̇ ≈ −4.5 rad/s² per unit lon (nose down) | M_q ≈ −1.24 /s |
| Roll | ṗ ≈ 12.2 rad/s² per unit lat | L_p ≈ −4.8 /s |
| Yaw | ṙ ≈ 5 rad/s² per unit pedal | N_r ≈ −0.72 /s |
| Heave | ≈ 22 m/s² per unit collective (after the inflow lag) | Z_w ≈ −0.4 /s |

As a check, the pitch control power follows from the model: the moment per radian of disc tilt
is about 1.5 m × T + K_HUB ≈ 1.5 × 26 400 + 140 000 ≈ 180 000 N m/rad; 10° of cyclic per unit
gives 31 000 N m, divided by I_yy = 7000 kg m² is 4.5 rad/s².

**Analysis: closed-loop poles.** With these derivatives, and the attitude, flapping and servo lags
(time constants of 25 to 50 ms) neglected:

| Loop | Characteristic equation | Poles (rad/s) |
|---|---|---|
| Pitch, P + rate | $s^2 + (1.24 + 4.5 K_q)s + 4.5 K_\theta$ | −3.84 ± 0.35j (ωn 3.84, ζ 0.99) |
| Pitch, with integral | add $4.5 K_{I\theta}$ | −4.75, −2.56, −0.37 |
| Roll, P + rate | $s^2 + (4.8 + 12.2 K_p)s + 12.2 K_\phi$ | −7.3, −4.0 |
| Roll, with integral | | −7.6, −3.4, −0.33 |
| Yaw rate, P | $s + 0.72 + 5 K_r$ | −5.7 |
| Yaw rate, with integral | | −3.7, −2.0 |
| Heave, PI | $s^2 + (0.4 + 22 K_h)s + 22 K_{Ih}$ | ωn 0.94, ζ 0.92 |
| DEGRADED pitch | | −3.6, −1.26 |
| DEGRADED roll | | −8.5, −1.14 |
| DIRECT damping | | pitch −3.5, roll −8.5, yaw −3.2 (open loop −1.24, −4.8, −0.72) |

So the attitude loops are well damped with no overshoot, about 3 to 7 times faster than the
velocity loop that drives them (section 5.2), and the slow integrator poles (0.3 to 0.4 rad/s)
only take out the trim. DIRECT damping makes the pitch and yaw axes three to four times more
damped than the bare aircraft.

**Analysis: pedal feedforward.** In the trimmed hover the collective is 0.52 and the pedal
−0.010; the feedforward gives −0.6 × 0.02 = −0.012. At 30 m/s the collective is 0.37 and the trim
pedal 0.15, of which the feedforward gives 0.08; the yaw integrator and the vertical fin supply
the rest (trim table in section 8.11).

### 3.9 Three dissimilar implementations

| | Lane A | Lane B | Lane C |
|---|---|---|---|
| File | `apps/fcs/lanes/claw_a.c` | `apps/fcs/lanes/claw_b.c` | `apps/fcs/lanes/claw_c.c` |
| Name string | "A: float, parallel PI, forward Euler" | "B: Q16.16 fixed point" | "C: state space, trapezoidal integration" |
| Arithmetic | single-precision float | 32-bit integers, 16 fractional bits, saturating | single-precision float |
| Structure | one hand-written equation per axis | the same, in integer operations | loops over the three axes with gain-set tables and a sign vector `k_sign = {−1, 1, 1}` |
| Integration | forward Euler: $I \mathrel{+}= K_I e\,\Delta t$ | forward Euler with $K_I\Delta t$ pre-scaled into one constant | trapezoidal (Tustin): $x \mathrel{+}= K_I\,\Delta t\,(e + e_{prev})/2$ |
| Mixing | explicit equations | explicit equations in Q16.16 | a 4 × 4 matrix and a bias vector |
| Step function | `claw_a.c:claw_a_step` | `claw_b.c:claw_b_step` | `claw_c.c:claw_c_step` |

**Lane B arithmetic.** `claw_b.c:q_from` converts with rounding and saturation; `q_add` saturates;
`q_mul` forms the 64-bit product and rounds it to nearest (adds 2¹⁵, then a floor division by
2¹⁶); `q_lim` clamps. Constants are built at compile time from the `azos_f32` parameters by the `Q()` macro, with the
frame period (`CLB_DT`, in double precision) folded into the integral gains (`B_KITH_DT` = 1.0 × 0.00625 rounded to 410/65536). Lane
B's integration quantises small errors to zero: with `B_KIH_DT` = 16, a vertical-speed error below
0.031 m/s adds nothing; with `B_KINR_DT` = 4, an NR error below 0.125 % adds nothing. This does not
accumulate, because equalisation sets lane B's integrators to the vote every frame.

**Lane C details.** In the heave and NR integrators, the Tustin step is first clamped to ±2 (heave)
or ±1 (NR) and then to 0..1. The stored previous error is reset in the ground and direct
branches, so the first step after a branch change is not trapezoidal on stale data.

**Equivalence.** HLR-FCS-047 requires the three implementations, given the same inputs, to agree
within the output monitor threshold (0.06) in every law. The unit tests run the three lanes
back to back on shaped inputs and require agreement within 0.02 (`tests/unit/test_fcs.c`:
`t_claw_normal_agree`, `t_claw_degraded_agree`, `t_claw_direct`, `t_claw_ground`,
`t_claw_equalize`, `t_claw_limits_and_mixing`, `t_claw_rigging`, `t_claw_transition_fade`).

### 3.10 The envelope: direct law, bounded augmentation, rate-limited trim

Each lane has a monitor beside it (`docs/design/lane-monitor.md`) that knows only the direct law,
the inceptors, the rates and the collective it reads back. For the monitor to catch a slow wrong
command, a correct lane must stay close to what the monitor can compute. In NORMAL and DEGRADED
laws in flight each of pitch, roll and yaw is therefore built from three parts (HLR-FCS-333,
LLR-FCS-CLA-330 to LLR-FCS-CLA-333):

$$u = \underbrace{K_{dir}\,s + D\,\omega}_{\text{direct law}} + \underbrace{T}_{\text{trim}} + \text{clamp}\big(u_{loop} - (K_{dir}\,s + D\,\omega),\ lo,\ hi\big)$$

- **Direct law**: the DIRECT-law output with its rate damping (section 3.4), plus the pedal
  feedforward in yaw. The monitor computes the same.
- **Trim** $T$: the integrator of the axis ($-I_p$ in pitch, $I_r$, $I_y$), whose change per frame
  is limited to `CLAW_TRIM_RATE` (0.035/s) in pitch and roll and `CLAW_TRIM_RATE_YAW` (0.2/s) in
  yaw, plus, in pitch and roll, `CLAW_AUG_KC` (1.5) times the change of the followed collective.
  Its limit `CLAW_INT_ATT` is 0.8 (was 0.5): the trim must now hold the whole steady cyclic; at
  0.5 the 70 m/s cruise of the missions reached 60 m/s only.
- **Augmentation**: the loop terms of section 3.2 (3.3 in DEGRADED) minus the direct law, limited
  to `CLAW_AUG_LON` / `CLAW_AUG_LAT` (0.12) or `CLAW_AUG_PED` (0.4) either side, widened
  - on the side that opposes the body rate by `CLAW_AUG_WQ`, `CLAW_AUG_WP`, `CLAW_AUG_WR` (0.03 per
    deg/s) times the rate: the extra damping of the loops is never cut;
  - on the side opposite the pilot's input by $K_{dir}$ times the input: in NORMAL law the stick
    commands an attitude, so the attitude loop takes back what the direct law gives the stick;
  - in pitch and roll by `CLAW_AUG_KC` times |collective − followed collective|, the collective
    being followed with a time constant `CLAW_AUG_TC` (3 s).

Unclamped, $u = u_{loop} + T$: the law of section 3.2. The clamp is what changes the handling.

**The monitor's band, kept to** (LLR-FCS-CLA-334 and 335). The monitor cannot see $T$: its trim
follows the read-back, so it takes in whatever augmentation the output holds for seconds. In a
long acceleration toward an obstacle the attitude lagged its reference by 1.6 deg for over 2 s,
the augmentation sat at +0.095, and the monitor's trim followed the whole output; when the
guidance then commanded the stop, the augmentation went to -0.09 and the output left the
monitor's band by 0.03 (lane A tripped in 24 of 179 scenario cases). An envelope about $T$ alone
cannot prevent that. Each lane therefore also follows its own pitch and roll outputs, less the
direct law's rate damping, exactly as the monitor follows the read-back (at `CLAW_ENV_RATE`,
0.035/s, plus the collective step), and keeps each output within `CLAW_ENV_CYC` (0.14) of that
followed value, widened as the monitor widens its band (rate, stick, collective). The monitor's
band is 0.2: 0.06 is left for its own sensors, read-back filter and timing. The lane starts
keeping to it `CLAW_ENV_ARM` (2.1 s) after lift-off or the end of DIRECT law, when the monitor
starts watching and sets its trim to the read-back; until then the followed value is the output.
A correct lane then cannot leave the monitor's band by its own command, whatever the augmentation
has been; the limit binds only after a lasting augmentation reverses, and then holds the output
back by up to 0.06 at first, by less as the followed value moves at 0.035/s.

**Why the collective widens the envelope.** At speed the cyclic trim of the model moves with the
collective: in the autorotation entries the longitudinal axis moves by about 1.4 per unit of
collective, and the rotor speed governor moves the collective by 0.5 in 0.6 s. Neither a trim
limited to 0.03/s nor an augmentation of 0.12 follows that; without the widening the automatic
autorotative landings end in an overstress (measured: an augmentation of 0.4 is still not
enough). The widening is computed from the collective, which the monitor reads back, so it costs
the monitor nothing when the collective is steady; while the collective moves, the band is wider
(section 14 of the monitor note).

**The attitude references** (HLR-FCS-334, LLR-FCS-CTL-334). In NORMAL law in flight the pitch and
roll references the guidance gives move toward the law at no more than `CLAW_THETA_REF_RATE`
(20 deg/s) and `CLAW_PHI_REF_RATE` (30 deg/s), in `fcs_control.c`. A step (mode change, capture,
the stick in the cruise) becomes a ramp; the attitude error, and with it the augmentation, stays
small. 10 deg/s in pitch doubled the overshoot of the translational-rate stop in the hover; 20
deg/s leaves it at 0.6 m/s.

**What the monitor does with it.** Centre: the direct law without the stick (the stick only
widens its side) unless DIRECT LAW is selected; band 0.2 in pitch and roll (the lanes keep to
0.14), widened by the rate, the stick and the collective as above; trim following at 0.035/s plus
the collective step; a trip after 125 ms out of the band. The pedal and collective bands are not
narrowed (0.6). `docs/design/lane-monitor.md` sections 6 and 13.

### 3.11 Handling before and after the envelope

Measured on the same scenarios with the law of PR #94 (before: references stepped, no envelope,
`CLAW_INT_ATT` 0.5) and the law of section 3.10 (after). The handling suite is
`tests/scenarios/test_handling_scn.c` (8 cases); the other rows are scenario cases that print
these numbers. Times are from the input to 90 % of the change and to staying within 10 % of it;
overshoot is past the final value.

| Manoeuvre | Measure | Before | After |
|---|---|---|---|
| Hover, stick 0.5 forward (translational rate) | 90 %, overshoot, settled | 3.66 s, 0.42 m/s, 3.86 s | 3.84 s, 0.38 m/s, 4.04 s |
| | nose down in the first 3 s | 15.2 deg | 15.9 deg |
| Hover, stick centred (stop) | 90 %, overshoot, settled | 3.70 s, 0.34 m/s, 3.90 s | 3.88 s, 0.50 m/s, 4.06 s |
| Cruise 40 m/s, stick 0.5 right (bank) | 90 %, overshoot, settled | 0.64 s, 1.57 deg, 3.34 s | 1.00 s, 0.76 deg, 1.12 s |
| Cruise, stick centred (wings level) | 90 %, overshoot, settled | 0.72 s, 3.02 deg, 2.94 s | 1.48 s, 2.46 deg, 3.48 s |
| Cruise, stick 0.3 aft for 5 s | nose up; airspeed back, settled | 4.6 deg; 39.9 to 36.6 m/s, 6.20 s | the same |
| Hover, pedal 0.5 for 2 s | yaw rate, turn; heading settled | 15.2 deg/s, 29.6 deg; 0.16 s | 14.8 deg/s, 29.1 deg; 0.18 s |
| Hover, lever up 0.15 and back | 90 %, overshoot, settled | 1.14 s, 0.20 m/s, 0.96 s | the same (the heave law is unchanged) |
| Engine failure, hover (20 s) | pitch, bank, height lost, NR | 0.6, 0.9 deg, 22.4 m, 97.1 % | 0.6, 0.9 deg, 22.5 m, 97.1 % |
| Engine failure, cruise (20 s) | pitch, bank, height lost | 0.5, 2.2 deg, 1.1 m | the same |
| Tail rotor drive failure, cruise 50 m/s (20 s) | pitch, bank, pitch/roll rate, height lost | 9.8, 6.4 deg, 11.2 deg/s, 46.1 m | 10.6, 6.9 deg, 10.6 deg/s, 48.4 m |
| Tail rotor drive failure, collective lowered | largest attitude, height lost | 15 deg, 62 m | 16 deg, 68 m |
| Tail rotor drive failure, AUTO LAND | touchdown | 1.71 m/s | 1.70 m/s |
| Go-around of an unstable approach (15 s) | pitch, bank, pitch/roll rate | 22.1, 23.0 deg, 15.6 deg/s | 11.6, 23.5 deg, 14.6 deg/s |
| Mission with a go-around | touchdown | 0.43 m from the point at 0.34 m/s | the same |
| HOVER from the cruise | largest attitude, height band | 8.7 deg, 300.0 to 302.2 m | 8.7 deg, 300.0 to 302.4 m |
| Autorotative landing, both engines, from 30 m/s and 45 m/s | touchdown | 1.81, 1.88 m/s | 1.81, 1.79 m/s |
| Microburst in the hover | height band | 149.5 to 151.1 m | the same |
| Missions: the 70 m/s cruise | airspeed reached | 70 m/s | 70 m/s (60 m/s with `CLAW_INT_ATT` 0.5) |

What changed in feel:

- **Roll is softer to start and quicker to settle.** The bank reference moves at 30 deg/s, so a
  stick step takes 1.0 s to 90 % instead of 0.64 s, with half the overshoot and settled in 1.1 s
  instead of 3.3 s. Rolling back to wings level takes 1.5 s instead of 0.7 s: the bank reference
  runs down at the same rate.
- **Pitch is much gentler in the go-around**: 11.6 deg of pitch instead of 22.1 deg, because the
  pitch reference moves at 20 deg/s instead of stepping. The go-around itself (height lost,
  second approach, touchdown) is the same.
- **The hover translation is 0.2 s slower** both ways, with a 0.5 m/s overshoot at the stop
  (0.34 before); the pitch reference lags the guidance by up to 11.6 deg in the stop. 10 deg/s
  doubled that overshoot; 20 deg/s is the compromise.
- **The tail rotor drive failure** costs 2 m more height in the cruise and 6 m more when the
  collective is lowered; the attitudes are within 1 deg of before.
- **Unchanged**: the speed response, the yaw and heave responses, engine failures, the
  autorotative landings (within 0.1 m/s at touchdown), the hover holds and the missions.

## 4 Response types and mode logic

The *response type* is what a pilot input commands: a velocity, an attitude, a rate or a servo
position. It depends on the law, on whether the aircraft is on the ground, and on its speed.
`apps/fcs/src/fcs_modes.c:fcs_proc_modes` chooses the law, the forward-flight mode, the autopilot
modes and the flight phase; `apps/fcs/src/fcs_guidance.c:fcs_proc_guidance` then sets the axis
modes and the commands.

### 4.1 Law selection and reversion

`fcs_modes.c:select_law` (HLR-FCS-032):

- The **sensed** law is DIRECT when the body rates are invalid (IMU group lost), otherwise
  DEGRADED when the attitude is invalid (IMU or AHRS group lost), otherwise NORMAL
  (`fcs_nav.c:fcs_proc_nav` sets `rate_ok` and `att_ok`).
- The **latched** law only gets worse: it takes the sensed law when that is worse. An FCC reset
  sets it to the sensed law, so it is the only way back up.
- The **active** law is DIRECT while the pilot's direct-law switch is on, otherwise the latched
  law. The switch is not latched: switching it off returns to the latched law.

```mermaid
stateDiagram-v2
    [*] --> NORMAL
    NORMAL --> DEGRADED: attitude invalid
    NORMAL --> DIRECT: body rates invalid
    DEGRADED --> DIRECT: body rates invalid
    DEGRADED --> NORMAL: FCC reset with attitude valid
    DIRECT --> DEGRADED: FCC reset with rates valid and attitude invalid
    DIRECT --> NORMAL: FCC reset with rates and attitude valid
```

Latching stops the law from toggling on an intermittent sensor fault. Any law other than NORMAL
drops every autopilot mode.

### 4.2 Response types

| Situation | Pitch and roll mode | What the cyclic commands | Yaw mode | Heave mode |
|---|---|---|---|---|
| NORMAL, on the ground | `AX_GROUND` | 0.3 of the flight authority, straight to the servos | `YAW_GROUND`: pedals straight to the tail rotor | `HV_GROUND`, or `HV_VSPEED` when the lever is above the detent or AUTO T/O runs |
| NORMAL, airborne, low speed, GNSS valid | `AX_TRC` | *translational rate command* (TRC): ground velocity, 18 m/s forward and 8 m/s sideways at full stick; centred stick holds position | `YAW_RATE` (30°/s at full pedal) or `YAW_HDG_HOLD` | `HV_VSPEED` or `HV_ALT_HOLD` |
| NORMAL, airborne, low speed, GNSS invalid | `AX_ACAH` | *attitude command, attitude hold* (ACAH): 15° of pitch and 20° of bank at full stick | as above | as above |
| NORMAL, forward flight | pitch `AX_SPEED`, roll `AX_ATTITUDE` | longitudinal: changes a speed reference (2.5 m/s² at full stick); lateral: bank angle, 35° at full stick | `YAW_COORD`: turn coordination plus 10°/s at full pedal | as above |
| DEGRADED | `AX_RATE` | pitch rate 20°/s, roll rate 40°/s at full stick | `YAW_RATE` | `HV_DIRECT` |
| DIRECT | `AX_DIRECT` | servo position (0.6 at full stick) plus damping | `YAW_DIRECT` | `HV_DIRECT` |
| Maintenance phase | `AX_MAINT` | (ground law; rigging may drive the servos) | `YAW_GROUND` | `HV_GROUND` |

Two overrides apply on top of the table: with no altitude reference (neither GNSS nor air data)
the heave mode is `HV_DIRECT` (the lever sets the collective), and in autorotation, in any law
except DIRECT, it is `HV_NR_GOV` (section 5.7). The autorotation flare is not an axis mode: the
pitch mode stays as in the table and the flare bounds the pitch command (section 5.7).

### 4.3 Forward-flight mode

The FCS changes from low-speed to forward-flight behaviour on the **airspeed**
(`fcs_modes.c:forward_mode`, HLR-FCS-034, HLR-FCS-240, HLR-FCS-241). The forward-flight law turns
by bank, coordinates the turn in the air mass and relies on the fin: it belongs to an
aerodynamic regime, and only the airspeed says which one the aircraft is in. The speed is the
voted calibrated airspeed. The gap between 15 and 10 m/s is *hysteresis*: it stops the mode from
toggling near one speed.

A ground-speed floor goes with it. Holding a spot over the ground is a ground-referenced task
whatever the wind, and only the low-speed law has a lateral ground-speed loop and position hold;
so the mode also needs 5 m/s of ground speed along the heading (`vx`) to be entered, and is left
below 2 m/s.

```mermaid
stateDiagram-v2
    [*] --> LowSpeed
    LowSpeed --> Forward: airborne, velocity valid, airspeed above 15 m/s and vx above 5 m/s
    Forward --> LowSpeed: airspeed below 10 m/s
    Forward --> LowSpeed: vx below 2 m/s
    Forward --> LowSpeed: on the ground or velocity invalid
```

| Situation | Before (ground speed above 15 m/s) | Now |
|---|---|---|
| Calm air | forward flight above 15 m/s, low speed below 10 m/s | the same (airspeed and ground speed are equal) |
| 30 m/s of airspeed into a 20 m/s head wind (10 m/s over the ground) | hover law at 30 m/s of airspeed: no turn coordination, sideways cyclic commands a sideslip | forward flight |
| Hover over a spot in a 20 m/s head wind | hover law | hover law (ground-speed floor), position held within 2 m |
| 15 m/s over the ground in a 20 m/s tail wind | forward-flight law at 5 m/s backwards through the air | low-speed law until the airspeed is 15 m/s (35 m/s over the ground) |
| HOVER pressed in cruise with a 20 m/s tail wind | hover law from 10 m/s of ground speed, 10 m/s backwards through the air | hover law from 10 m/s of airspeed (30 m/s over the ground): the low-speed law flies the rest of the deceleration along the ground track |

**Without usable air data** (invalid in every lane, or the airspeed declared unreliable by the
monitor of HLR-FCS-115) the same rule runs on the navigation airspeed of `fcs_nav.c`: the ground
velocity along the heading less the last estimated wind when a wind estimate is held, else the
ground speed along the heading (`vx`). With the wind remembered the law does not change at the
moment of the loss. While airborne this is reported: `NF_LAW_GS` in the status message, fault
`FLT_LAW_GND_SPEED` (240), advisory **FCS GND SPEED** (section 7.5).

On every change the heading hold and the position hold are released. On entry, the speed
reference starts at the present `vx` (`fcs_guidance.c:forward`). On exit, the velocity commands
start at the present velocity and the cyclic is **ignored until it is centred**
(`stick_recentre`, `fcs_guidance.c:low_speed`): a pilot who was holding the stick forward to
increase the speed reference would otherwise suddenly command 18 m/s of TRC.

**Where the airspeed is used and where the ground speed** (HLR-FCS-242; every use of a speed in
the flight software was reviewed when the law selection changed):

| Function | Speed | Why |
|---|---|---|
| Forward-flight mode | calibrated airspeed, floor on ground speed | above |
| Turn coordination (section 5.5) | true airspeed, else `vx` | the sideslip rate is $a_y + g\sin\phi\cos\theta - r\,u_{air}$: a turn is coordinated in the air mass. On ground speed, at 30 m/s into a 20 m/s wind the yaw rate commanded for a bank was three times too large |
| Speed limit cue (VNE) | airspeed | unchanged: `fcs_cue.c` already used it |
| Vortex-ring cue | horizontal airspeed: the voted airspeed above 15 m/s, else ground velocity less the estimated wind, else ground speed | the rotor meets its wake at low airspeed. On ground speed, a descent at 20 m/s down wind in a 20 m/s wind (no airspeed) gave no cue, and a descent over a spot in that wind gave a false one |
| HOVER deceleration, position hold, AUTO LAND (below 5 m/s) | ground speed | stopping over a spot and landing are referred to the ground; the law change during the deceleration now follows the airspeed |
| Translational-rate command | ground speed, forward range extended by the tail wind (section 5.3) | the pilot positions the aircraft over the ground |
| Speed reference of forward flight, SPD, flight management | ground speed along the heading | unchanged. A selected speed is a ground speed, so a head wind adds to the airspeed flown; holding an airspeed instead is not part of this change |
| Autorotation flare (section 5.7) | ground speed along the heading | the flare is there to reduce the touchdown ground speed |

### 4.4 Flight phases

The phase labels what the aircraft is doing; modes, monitors and alerts use it (HLR-FCS-031). It
is recomputed every frame by `fcs_modes.c:next_phase`:

```mermaid
flowchart TB
    S{"PBIT failed?"} -->|yes| PF["PBIT_FAIL"]
    S -->|no| P{"PBIT passed?"}
    P -->|no| PB["PBIT"]
    P -->|yes| M{"maintenance mode?"}
    M -->|yes| MA["MAINTENANCE"]
    M -->|no| W{"weight on wheels?"}
    W -->|yes| ST{"an engine starting?"}
    ST -->|yes| ES["ENGINE_START"]
    ST -->|no| RU{"an engine running?"}
    RU -->|yes| NR{"NR at least 95 %?"}
    NR -->|yes| GR["GROUND_RUN"]
    NR -->|no| GI["GROUND_IDLE"]
    RU -->|no| RT{"NR above 10 %?"}
    RT -->|yes| SD["SHUTDOWN"]
    RT -->|no| GO["GROUND_OFF"]
    W -->|no| AO{"no engine delivering power?"}
    AO -->|yes| AR["AUTOROTATION"]
    AO -->|no| TO{"was on the ground, or TAKEOFF below 3 m?"}
    TO -->|yes| TK["TAKEOFF"]
    TO -->|no| FW{"forward-flight mode?"}
    FW -->|yes| FF["FORWARD_FLIGHT"]
    FW -->|no| LD{"below 3 m and descending faster than 0.2 m/s?"}
    LD -->|yes| LA["LANDING"]
    LD -->|no| HO["HOVER"]
```

A lane starts in POWER_UP (`fcs_p0_io.c:fcs_p0_init`) and is in PBIT from the next frame. A
normal flight goes through the phases like this:

```mermaid
stateDiagram-v2
    [*] --> POWER_UP
    POWER_UP --> PBIT
    PBIT --> GROUND_OFF: PBIT passed
    GROUND_OFF --> ENGINE_START: switch to IDLE
    ENGINE_START --> GROUND_IDLE: engines at idle
    GROUND_IDLE --> GROUND_RUN: switches to FLY, NR 95 %
    GROUND_RUN --> TAKEOFF: lift-off
    TAKEOFF --> HOVER: above 3 m
    HOVER --> FORWARD_FLIGHT: airspeed above 15 m/s
    FORWARD_FLIGHT --> HOVER: airspeed below 10 m/s
    HOVER --> LANDING: below 3 m, descending
    LANDING --> GROUND_RUN: touchdown
    GROUND_RUN --> SHUTDOWN: switches to OFF
    SHUTDOWN --> GROUND_OFF: NR below 10 %
```

### 4.5 Autopilot modes

Autopilot modes are bits in `p0->ap` (`AP_*`), set by cockpit buttons in
`fcs_modes.c:autopilot` (HLR-FCS-037). A button press is seen for one frame (the HAL latches it
until read). Several modes need *lateral availability*: NORMAL law, velocity valid and attitude
valid.

| Mode | Button action | Needs | What it does | Dropped by |
|---|---|---|---|---|
| ALT | toggles | altitude valid | climbs or descends to the selected altitude at up to 3 m/s, then holds it | lever out of the detent |
| HDG | toggles, clears NAV | lateral availability, airborne | turns to and holds the selected heading | lateral stick or pedal |
| SPD | toggles, clears NAV | lateral availability, airborne | in forward flight, moves the speed reference to the selected speed at 1.5 m/s² | longitudinal stick |
| NAV | toggles, clears HDG, SPD, HOVER | lateral availability, airborne | flies to the selected waypoint and changes to HOVER there | any stick or pedal |
| HOVER | sets (does not toggle), clears NAV and SPD | lateral availability, airborne | brings the aircraft to a hover from any speed and holds position | any stick or pedal |
| AUTO T/O | sets AUTO T/O and HOVER, clears the rest | lateral availability, phase GROUND_RUN | climbs at 1.5 m/s to 10 m, then holds altitude and position | lever out of the detent, longitudinal stick |
| AUTO LAND | adds AUTO LAND and HOVER, clears ALT, NAV, SPD | lateral availability, airborne, ground speed below 5 m/s | descends at 1 m/s, 0.5 m/s below 5 m, until touchdown | lever out of the detent, longitudinal stick |
| FMS | toggles; on the ground sets FMS with AUTO T/O and HOVER, in flight FMS alone (every other mode dropped, position hold released) | lateral availability; the flight management reports the mode available: a route loaded in every lane and valid navigation, in flight or in GROUND_RUN before the mission | flies the loaded route: take-off, climb, cruise, descent, approach, landing (section 5.9) | lever out of the detent, cyclic out of its dead band, pedals; the ALT, HDG, SPD, NAV, HOVER and AUTO LAND buttons; invalid navigation (LLR-FCS-MOD-201, 202, LLR-FCS-FMS-049) |
| AP OFF | clears every mode | | | |

Every mode is also dropped when the law is not NORMAL. When modes are dropped by a pilot input or
a reversion (`fcs_modes.c:ap_drop`), the advisory AP DISCONNECT is shown for 2 s. Modes that end
normally (AUTO T/O reaching 10 m, NAV reaching its waypoint, AUTO LAND at touchdown) do not raise
it. The lever "detent" is 0.45..0.55: **the lever must stay there**, or ALT, AUTO T/O and AUTO
LAND drop at once.

**Automatic hover** (HLR-FCS-048, commit 4ed210e). HOVER pressed at any speed stops the aircraft:

```mermaid
stateDiagram-v2
    [*] --> NONE
    NONE --> DECEL: HOVER pressed, airborne
    DECEL --> HOLD: position hold engaged, ground speed below 1 m/s
    DECEL --> NONE: stick, pedal, AP OFF or reversion
    HOLD --> NONE: stick, pedal, AP OFF or reversion
    HOLD --> NONE: on the ground
```

In forward flight HOVER winds the speed reference down to zero at 1.5 m/s² and feeds that
deceleration forward to the velocity loop (section 5.4). Below 10 m/s of airspeed (or 2 m/s of
ground speed, section 4.3) the low-speed law takes over and slows the velocity command along the
ground track at the same rate (section 5.3). Below
1 m/s it captures the present position. Before the deceleration was fed forward, the change to
the low-speed law gave a 14.6° pitch step; with it the deceleration is a steady attitude of about
8° nose up. The phase (DECEL, HOLD) is reported for the flight-mode annunciator (FMA).

**Automatic take-off and landing** (HLR-FCS-038):

```mermaid
stateDiagram-v2
    [*] --> GroundRun
    GroundRun --> Climb: AUTO T/O pressed, lever in detent
    Climb --> HoverHold: 10 m above ground
    HoverHold --> Descent: AUTO LAND pressed
    Descent --> OnGround: touchdown, all modes cleared
```

On the ground the climb command adds the take-off ramp to the collective (0.25 per second) until
the skids lift. At 10 m AUTO T/O clears itself, altitude hold captures the present altitude and
HOVER holds position.

## 5 Guidance

Guidance (`apps/fcs/src/fcs_guidance.c:fcs_proc_guidance`) is the *outer loop*: it turns pilot
inputs and autopilot modes into the commands the control law follows (attitude, rates, vertical
speed). It runs every minor frame, just before the control law. Its gains, limits and thresholds
are the parameters `GUI_*` of `params/fcs_guid.ini` (`fcs_guid_params.h`).

### 5.1 Inceptor shaping

- The cyclic and pedals pass through a dead band of 0.05, rescaled so that full deflection is
  still 1: $y = \text{sign}(x)\,(|x| - 0.05)/0.95$ (`apps/fcs/src/fcs_util.c:fcs_deadband`).
- The collective lever gives a vertical-speed command (`fcs_guidance.c:lever_to_hdot`,
  HLR-FCS-030): zero in the detent 0.45..0.55, rising linearly to +7.5 m/s at full up and to
  −5 m/s at full down.

### 5.2 Velocity loop

`fcs_guidance.c:velocity_loop` turns a target ground velocity into pitch and bank commands. It
is used by TRC, position hold, NAV and HOVER at low speed, and for the speed axis in forward
flight.

A *command model* first smooths the target into a commanded velocity with a 1 s time constant and
at most 2 m/s² (so a step of the stick gives a smooth, predictable acceleration):

$$a_c = \text{clamp}\!\left(\frac{v_{tgt} - v_{cmd}}{\tau},\ \pm 2\ \text{m/s}^2\right), \qquad v_{cmd} \mathrel{+}= a_c\,\Delta t, \qquad \tau = 1\ \text{s}$$

Then a PI loop on the velocity error, with the commanded acceleration fed forward:

$$e = v_{cmd} - v, \qquad I \mathrel{+}= K_{IV}\, e\, \Delta t, \quad |I| \le 2.5\ \text{m/s}^2$$

$$\theta_{cmd} = -\frac{K_V\, e_x + I_x + a_{cx}}{g}, \qquad \phi_{cmd} = \frac{K_V\, e_y + I_y + a_{cy}}{g}$$

with $K_V$ = 0.5 /s and $K_{IV}$ = 0.08 /s². Tilting the rotor by an angle θ gives a horizontal
acceleration of about g·θ, so dividing the wanted acceleration by g gives the attitude. Nose down
accelerates forward, hence the minus sign. θ_cmd and φ_cmd are clamped to 20° at low speed (25°
and 35° in forward flight).

**Analysis.** With a fast attitude loop the velocity loop is $s^2 + K_V s + K_{IV}$ = $s^2 + 0.5s +
0.08$: ωn 0.28 rad/s, ζ 0.88, about seven times slower than the pitch attitude loop, which is
what lets the two loops be designed separately.

### 5.3 Low speed: TRC, position hold and waypoints

`fcs_guidance.c:low_speed` (HLR-FCS-033):

- **Without GNSS velocity**: ACAH. θ_cmd = −15° × lon, φ_cmd = 20° × lat. The velocity commands
  follow the measured velocity, ready for when GNSS returns.
- **With GNSS velocity**, the velocity target is the stick times 18 m/s (forward) and 8 m/s
  (sideways), in heading axes. Forward stick commands up to 18 m/s plus the *tail-wind
  extension* (`fcs_guidance.c:tail_extension`, HLR-FCS-242): the tail-wind component is `vx`
  less the voted airspeed, filtered at 2 s; the extension is twice the component above 3 m/s (the
  pitot-static error at low speed stays inside), at most the whole component and 30 m/s. In a
  20 m/s tail wind full stick therefore commands 38 m/s over the ground, 18 m/s of airspeed,
  above the 15 m/s of the forward-flight mode; without it the aircraft stopped accelerating at
  18 m/s of ground speed, flying backwards through the air, and could not leave the hover law.
  With the stick centred:
  - **NAV**: fly toward the waypoint at 0.3 × distance (m/s), at most the selected speed; within
    3 m, change NAV to HOVER with the position held at the waypoint.
  - **Position hold** (once engaged): target velocity = 0.35 /s × position error, at most 5 m/s.
  - Position hold **engages** at the present position when the ground speed is below 0.5 m/s,
    or below 1 m/s with HOVER.
  - **HOVER** while still faster: the target is the present command scaled down by
    $k = 1 - 1.5\,\tau/|v_{cmd}|$, so the command model decelerates along the track at
    1.5 m/s².
  - Otherwise the target is zero (the aircraft slows down at up to 2 m/s²).
- Any stick input releases position hold.

### 5.4 Forward flight: speed and bank

`fcs_guidance.c:forward` (HLR-FCS-034):

- The **speed reference** starts at the present `vx`. Then: HOVER winds it to zero at 1.5 m/s²;
  SPD moves it to the selected speed at 1.5 m/s²; NAV moves it to
  $\min(\sqrt{1.6\,\max(d - 40, 0)},\ v_{sel})$ at 1.5 m/s², which is the speed from which a
  0.8 m/s² deceleration stops 40 m before the waypoint; otherwise the longitudinal stick changes it
  at 2.5 m/s² per unit stick. It is limited to 0..75 m/s.
- The velocity loop runs on the forward axis only, with the commanded velocity held at the speed
  reference. With HOVER the target is the reference minus 1.5 m/s, so the loop sees a commanded
  deceleration of 1.5 m/s² and feeds it forward. The loop's bank output is discarded and the
  lateral integrator decays by 1 % per frame.
- **Bank**: with lateral stick, φ_cmd = 35° × lat and heading hold is released. With the stick
  centred, heading hold engages (capturing the present heading) once the bank is below 5°, and
  then φ_cmd = 2 × heading error + bank trim, at most 20°. The bank trim integrates
  0.08 /s × heading error while the error is within 5° (at most ±5°): straight flight without
  sideslip needs a small bank against the tail rotor's side force (about 2.3° left at 50 m/s),
  which a proportional loop could only hold with a steady heading error. HDG and NAV set the
  held heading (the selected heading, or the bearing to the waypoint).

### 5.5 Yaw: heading hold, turn coordination and sideslip

`fcs_guidance.c:yaw` (HLR-FCS-035, HLR-FCS-135, HLR-FCS-244):

- **Forward flight**: $r_{cmd} = (g \sin\phi \cos\theta + a_y) / \max(V, 10) + k_\beta\,\hat\beta +
  10°/\text{s} \times \text{ped}$, with $V$ the true airspeed (the ground speed along the heading
  without usable air data, section 4.3). The first term is the turn rate of the flight path in
  the air mass, from the bank and the lateral specific force $a_y$ (IMU, filtered at 1 /s), so
  the pilot turns with the cyclic alone. It is zero in any straight flight, also at the small
  bank that balances the tail rotor's side force; the former $g \tan\phi / V$ made wings-level
  the only straight flight, and the aircraft balanced the tail rotor with 15° of sideslip instead
  (ten minutes of ALT/HDG/SPD cruise). The second term removes the sideslip: $\hat\beta$ is the
  estimate below, $k_\beta$ = 0.2 /s, at most ±3°/s. Constants in `fcs_guid_params.h`.
- **Low speed**: pedal gives 30°/s at full deflection and releases heading hold. With the pedals
  centred, heading hold engages (capturing the present heading) once the yaw rate is below 3°/s,
  then $r_{cmd}$ = 1.5 /s × heading error, at most 20°/s. HDG sets the held heading, and NAV does
  too while the waypoint is more than 10 m away.

**Analysis.** In forward flight the heading loop is $\dot\psi = g\phi/V$ with $\phi = 2\,\Delta\psi$:
a first-order loop with its pole at 2g/V, 0.49 rad/s at 40 m/s. At low speed the pole is at
1.5 rad/s.

**Sideslip estimate** (`fcs_nav.c:slip_measure`, `wind_airspeed`; HLR-FCS-243). The aircraft has
no sideslip sensor. Until this change the yaw law used the ground track as its reference
($\beta_g$ = track − heading): right in calm air, wrong in wind, where track minus heading is the
drift angle. With 10 m/s across a 50 m/s cruise the nose followed the track and the aircraft flew
with 11.6° of sideslip, on missions and in ALT/HDG/SPD cruise alike (HDG then held the *track* on
the selected heading by slipping).

What a pilot uses is the slip ball: the lateral specific force $a_y$. In a helicopter the ball
alone is not the sideslip, because the tail rotor pushes sideways all the time: the trimmed
cruise at 50 m/s has $a_y$ = +0.38 m/s² at zero sideslip, balanced by 2.3° of left bank. Centring
the ball would mean wings level and several degrees of sideslip (the 15° finding above was that
mistake in another form). So the tail rotor's side force is taken out first. The side forces on
the aircraft are

$$m\,a_y = k_s\,T_{tr} + Y_{fin}, \qquad T_{tr} = \sigma\,n\,\big(K\,n\,\theta_{tr} - K_v\,(V\beta - r\,l)\big), \qquad Y_{fin} = -q\,S a\,\beta$$

with $\theta_{tr} = 7° - 18° \times$ tail servo position (the voted servo position, so the
measurement follows what the tail rotor does, not what is commanded), $n$ = NR/100,
$\sigma = (V_{CAS}/V_{TAS})^2$ the density ratio, $q = \tfrac12\rho_0 V_{CAS}^2$, $l$ = 6 m, and
$k_s$ = 0.853: the tail rotor is 1 m above the reference point, the main rotor disc tilts to
balance its rolling moment, $T_{tr} \times 1\,\text{m} = (1.5\,\text{m} \times W + K_{hub}) \times$ tilt,
and the tilted thrust takes $W / (1.5\,W + K_{hub})$ = 0.147 of it back. Solved for the sideslip:

$$\beta_m = \frac{k_s\,\sigma\,n\,(K\,n\,\theta_{tr} + K_v\,r\,l) - m\,a_y}{k_s\,\sigma\,n\,K_v\,V + q\,S a}$$

The numerator is filtered at 1 s (rotor vibration; a roll input tilts the disc and gives about
0.2 m/s² for a second). The constants are those of the aircraft model (`FNP_SLIP_*` in
`params/fcs_nav.ini`, status *assumed*: on an aircraft they would come from flight test). Check
with the trim table: 50 m/s, tail servo 0.216, $a_y$ = 0.38 m/s² gives (663 − 1026) N / 11 548 N/rad
= −1.8°; the model flies that trim at −2.1°.

| Airspeed | Side force per degree of sideslip (divisor) | 0.05 m/s² of accelerometer error is |
|---|---|---|
| 15 m/s | 20 N | 6.6° (not used: confidence 0) |
| 25 m/s | 68 N | 2.0° (confidence 1 from here) |
| 50 m/s | 202 N | 0.7° |
| 70 m/s | 357 N | 0.4° |

The fuselage side force (quadratic in the sideslip, 4 % of the fin's at 3°) is left out; the mass
is the reference mass (20 % of mass error is 1° at 50 m/s).

**Wind across the heading.** The measurement is noisy in turbulence and absent at low speed, so
it does not drive the yaw law directly. It corrects the wind estimate, and the sideslip estimate
is kinematic:

$$\hat\beta = \text{angle of } (\mathbf v_{ground} - \hat{\mathbf w}) \text{ from the heading}$$

`wind_airspeed` updates the wind in heading axes. Along the heading it follows ground speed less
true airspeed as before (60 s, frozen while airspeed and prediction differ by more than 5 m/s).
Across the heading it follows $v_y - V \sin\beta_m$ with a time constant of 5 s divided by the
confidence of the measurement (0 below 15 m/s of calibrated airspeed, 1 from 25 m/s): with no
confidence the cross wind is remembered in earth axes. Before, the cross component was pulled
toward "no sideslip" with the 60 s lag, which together with the ground-track yaw term could not
tell a cross wind from a sideslip. A change of ground velocity or heading shows in $\hat\beta$ at
once; a change of wind shows through the side forces in a few seconds. Before a wind estimate
exists (the first seconds after the navigation filter starts) $\hat\beta$ is $\beta_m$ itself
when its confidence is full. Without usable air data there is no estimate and the yaw law falls
back to the ground track.

**Holding a track with a crab angle** (HLR-FCS-244). The flight management steers by bank on the
ground velocity (L1, section 5.9), so its legs were already tracks; with the nose now in the
relative wind the heading settles a crab angle away. NAV used to hold the *heading* on the
bearing of the waypoint, which in a cross wind flies a curved pursuit; its heading reference is
now the bearing less the drift angle (ground track minus heading), which holds the track on the
bearing. HDG holds the selected heading, as its name says: in a cross wind the aircraft now
drifts with the air instead of slipping to keep the track on the heading.

Measured (`tests/scenarios/test_safety_scn.c`, nominal sensor noise):

| Case | Before | Now |
|---|---|---|
| ALT/HDG/SPD at 50 m/s, 10 m/s cross wind, 200 s: sideslip | 11.6° | at most 0.39°; estimate within 0.39° of the truth |
| same: heading and track | heading 90.8°, track 90.5° (slipping) | heading 90.4°, track 11.1° down wind of it |
| same: wind estimate | −0.3 / 0.0 m/s (the cross wind not seen) | −10.2 / −0.1 m/s |
| wind step to 340°/16 m/s (5 m/s more cross wind at once) | | 6.2° at the step, at most 0.64° from 30 s on |
| turbulence 0.4 with 6 m/s gusts, 180 s | | rms 0.8°, at most 3.9° |
| Mission leg at 50 m/s, 10 m/s cross wind, 180 s | sideslip about 11° | at most 0.39°; cross-track at most 15.5 m; nose 11.0° into the wind |
| ALT/HDG/SPD in calm air, 10 minutes (HLR-FCS-135; it once built 15° in 200 s) | at most 3° | at most 2.37° (the first seconds after the start), 0.2° in the steady cruise; turns to 180° and back 0.51° |
| Turn at 13° of bank, 37 m/s of airspeed in a 20 m/s wind | 6.5° | 0.5° |

The primary flight display shows the slip ball ($a_y$ as an inclinometer shows it, ±8° of
apparent tilt) under the aircraft symbol, with $\hat\beta$ in degrees beside it (HLR-FCS-245;
telemetry signals `fcs.ay`, `fcs.beta`, `fcs.beta_ay`).

![Primary flight display in a 10 m/s cross wind at 50 m/s: heading 090, the track diamond 11 deg down wind, the slip ball and the estimated sideslip above the heading readout](../images/pfd-slip.png)

### 5.6 Heave: vertical speed and height

`fcs_guidance.c:heave` (HLR-FCS-036) chooses the heave mode and the vertical-speed command:

| Condition | Mode | Command ḣ_cmd |
|---|---|---|
| no altitude reference | `HV_DIRECT` | (lever sets the collective) |
| on the ground, AUTO T/O | `HV_VSPEED` | +1.5 m/s |
| on the ground, lever above the detent | `HV_VSPEED` | lever schedule |
| on the ground, otherwise | `HV_GROUND` | 0 |
| airborne, AUTO T/O | `HV_VSPEED` | +1.5 m/s until 10 m above ground |
| airborne, AUTO LAND | `HV_VSPEED` | −1 m/s above 5 m, −0.5 m/s below |
| airborne, ALT | `HV_ALT_HOLD` | 0.6 /s × (selected altitude − altitude), at most ±3 m/s |
| airborne, lever in the detent | `HV_VSPEED` until the vertical speed is below 0.5 m/s, then `HV_ALT_HOLD` | 0 at first, then 0.6 /s × (held altitude − altitude), at most ±2 m/s |
| airborne, lever out of the detent | `HV_VSPEED` | lever schedule |

Then, with a valid height above ground, the descent rate is limited to $0.5 + 0.2 \times$ AGL
(m/s), between 0.5 and 5 m/s: near the ground the FCS will not descend fast. Finally ḣ_cmd is
clamped to −5..+7.5 m/s.

The altitude and vertical speed come from a *complementary filter* (`fcs_nav.c:fcs_proc_nav`):
the vertical acceleration from the IMU is integrated, and pulled toward the GNSS (or, without
GNSS, barometric) reference:

$$\dot{\hat h}_v = a_{up} + 1.2\,(\dot h_{ref} - \hat h_v), \qquad \dot{\hat h} = \hat h_v + 0.8\,(h_{ref} - \hat h)$$

The height above ground is the radar altimeter below 400 m (which also updates the known ground
elevation); otherwise the altitude minus the flight-plan aerodrome elevation when the flight
management gives a valid one (section 5.9), else minus the ground elevation learned from the
radar, else invalid (`fcs_nav.c:fcs_proc_nav`, LLR-FCS-NAV-005, 201, 202; HLR-FCS-134).

**Radar altimeter out of range (HLR-FCS-136, HLR-FCS-350).** The radar tracks to 2500 ft (762 m)
above the ground and above that sends its height with SSM no computed data (NCD). The HAL tells
NCD apart from a failure (`HAL_E_NCD`), the lane sets `FCS_CCDL_RA_NCD` in its sensor message,
and every lane takes NCD as *no track*, as a radar altimeter means it: in flight an NCD radar is
out of range, not failed, unless another radar tracks below `FNP_RA_OOR_MIN` (600 m), which is a
real cross-check; on the ground it is failed (`fcs_nav.c` LLR-FCS-NAV-136, `fcs_p0_io.c`
LLR-FCS-OUT-136, 137). The height without the radar no longer decides: it is an elevation
measured elsewhere (the plan's aerodrome, the last ground seen), and with ground more than 162 m
below it, or with none at all (no plan, no ground learned: a start in the air above the range),
it turned a working radar into RADALT FAIL and three sensor faults. An out-of-range radar is not
invalid and keeps the radar group usable, so a cruise above the range shows no RADALT FAIL and
logs nothing. Still reported: a radar that sends failure warning or goes stale at any height, one
with NCD beside another that tracks low (within its persistence, 2 s), and one that reads wrong
with a normal SSM (the vote).

**Height declared invalid (HLR-FCS-351 to 353).** When no radar tracks, the FCS uses the height
without the radar only while it confirms the radars above their range (at least 600 m). When
that height is missing, or below 600 m, the two disagree and the FCS cannot tell which is
wrong: as on aircraft that lose the radio altitude, it does not guess. After `FNP_HGT_PERSIST`
(2 s), with the bank and pitch within the radar's beam (`FNP_HGT_ATT`, 25 deg: beyond it a
radar altimeter loses the ground by design, in a steep turn or an upset; for at most
`FNP_HGT_BEAM_HOLD`, 10 s, the time a recovery takes, so that a sustained steep turn does not
fly on the held height), the height above
ground is declared invalid (`fcs_nav.c` hgt_check(), LLR-FCS-NAV-351):
source `INVALID`, the radar height dashes, fault `FLT_HGT_INVALID` (385, detail 1 no reference,
2 reference below 600 m) and the caution HEIGHT INVALID with its aural alert. It ends at once
when a radar tracks or on the ground, or with the reference at 620 m (`FNP_HGT_HYST`, 20 m), and
the caution then goes after the off-delay of every alert (1 s, HLR-FCS-336). With the reference
valid and below 600 m every radar without a track is also logged as `FLT_RA_NO_TRACK` (386,
detail the lane) for maintenance, with no crew alert: a common-mode radar problem stays in the
fault log. The modes that need the height: the AUTO LAND button is refused, an engaged AUTO LAND
is dropped (AP DISCONNECT) and HOVER holds the altitude, and the FMS holds the hover over the
landing point instead of engaging AUTO LAND (`fcs_modes.c` LLR-FCS-MOD-353, `fcs_fms.c`
LLR-FCS-FMS-353); the height-based descent limit and the automatic autorotation flare behave as
without a height. The altitude itself loses only the radar aid of HLR-FCS-118 (GNSS height, as
with RADALT FAIL). In the scenario `s_ra_autoland_no_height` all three radars stop tracking at
8 m in AUTO LAND: dropped 2.0 s later at 5.9 m, the descent arrested 0.4 m lower, then the hover
holds 4.0 to 6.3 m for 30 s (radars failed instead: 4.7 to 6.2 m; radars working: 6.5 to 6.7 m).
With all radars failed (failure warning) nothing changes: RADALT FAIL, the reference used.

| Radars | Height without the radar | Height used | Crew | Fault log |
|---|---|---|---|---|
| one tracks | any | radar below 400 m, else the reference | - | - |
| none tracks (NCD), in flight | at least 600 m | the reference | - | - |
| none tracks (NCD), in flight | below 600 m for 2 s | none (invalid) | HEIGHT INVALID | 385 detail 2, 386 per lane |
| none tracks (NCD), in flight | none for 2 s | none (invalid) | HEIGHT INVALID | 385 detail 1 |
| all failed (FW or stale) | any | the reference, else none | RADALT FAIL | sensor faults |

**Analysis.** With the heave PI of section 3.2, altitude hold gives
$s^3 + 1.72 s^2 + 1.67 s + 0.53 = 0$: a pair at ωn 1.03 rad/s, ζ 0.59, and a real pole at
−0.5 rad/s.

### 5.7 Autorotation

When no engine delivers power in flight, the phase is AUTOROTATION: after a failure of both
engines, or when the flight computers have commanded the engines to idle after a tail rotor
drive failure (section 6.4). The phase is also entered on the power loss below, ahead of the
engine states. The heave mode is then `HV_NR_GOV` in any law except DIRECT: guidance sets the
collective through the bias of the lanes' governor (section 3.2), the lever adds 1.2 × (lever −
0.55) above the detent, so the pilot can still pull collective, and the rotor-droop collective
limit is not applied (section 5.8). In this mode the control laws add no pedal for the
collective. DIRECT law has none of this: the lever is the collective.

**Power loss of both engines** (`fcs_modes.c:power_loss`, HLR-FCS-247). The engine states
confirm a flame-out when N1 has been below 55 % for 0.3 s, about 1.5 s after it. A rotor at
cruise power loses 23 % per second (flight-model-validation.md), so by then it was below the
85 % power-off minimum of the type certificate and, above about 55 m/s, lost. P0 therefore
declares the power loss from what it sees at once:

| Condition (all, for 0.05 s) | Value | Why |
|---|---|---|
| larger voted engine torque | below 5 % | a flamed-out engine reads 0 at once (the freewheel overruns) |
| voted rotor speed and its rate (filtered 0.05 s) | below 98 % and falling faster than 2 %/s, or below 99.5 % and falling faster than 6 %/s | governed, the rotor stays within 99.9 to 100.3 %; without power it falls 10 to 23 %/s |

It clears on the ground, when an engine torque exceeds 20 %, when the engine states have
confirmed it and an engine delivers again, or after 3 s without that confirmation. Flown with
the simulator without a failure (lever from full down to full up in the hover and at 40 and
65 m/s, full aft cyclic at 40 and 65 m/s, one engine out at 2700 kg in the hover and at 40 and
65 m/s, the hover ceiling pull), the larger torque never fell below 24.6 % with the rotor below
98 %, and the rotor never fell faster than 1.45 %/s with both torques below 15 % and the rotor
below 100 %. One transient comes closer: after the lever is put fully down at 65 m/s and back
to the detent, the collective and the engine governors fall into a 4.5 s oscillation of torque
(10 to 90 %) and rotor speed (85 to 104 %) that was there before this work; its torque minimum,
9.7 %, sets the 5 %. From cruise the power loss is declared 0.06 to 0.11 s after the flame-out
(`s_autorotation_entry`); `s_power_loss_no_nuisance` flies one engine out at 65 m/s and in the
hover and the lever fully down at 40 m/s without it.

**Entry** (`fcs_guidance.c:ar_rotor_collective`, `autorotation`, HLR-FCS-248). The FAA
procedure is "simultaneous down collective, aft cyclic" (FAA-H-8083-21B chapter 11, p. 11-3); the
EC135 checklist keeps the rotor speed within limits with the collective and flies 60 KIAS for
the least rate of descent (AAIB 3/2015 appendix A). In NORMAL and DEGRADED law the collective
falls at `GUI_AR_ENTRY_RATE` (the full range in a third of a second) until the rotor speed
predicted `GUI_AR_NR_LEAD` ahead has drooped and is back at 100 %. When the flight computers idle
the engines (a tail rotor drive failure) the rotor speed is still at 100 % as AUTOROTATION
begins; the entry waits for the droop, or hands over at `GUI_AR_ENTRY_NR_OVER` above the
reference if the rotor speed rises instead. Ending it at once left the cruise collective in the
integral part: the collective came down over 2 s instead of at once and the glide flew at 96 %.
In NORMAL law in forward flight with the cyclic centred
the pitch command at the same time steps up by `GUI_AR_ENTRY_KV` per m/s above the glide speed
(at most `GUI_AR_ENTRY_FLARE`) and then integrates toward the load factor 1 g × (NR/100)², the
blade loading of the trim: as the collective goes the nose tucks and the disc unloads (0.3 g at
65 m/s), and an unloaded rotor does not recover. Below the glide speed it does not pitch up
(there is no airspeed to trade). At the end of the entry the speed loop takes over without a
step (its integrator is set to the attitude) and brings the airspeed down to the glide speed at
`GUI_AR_SPD_RATE` (up at the autopilot's 1.5 m/s²: a dive costs height).

**Rotor speed** (HLR-FCS-249). After the entry the collective is a proportional-integral law on
the predicted rotor speed (`GUI_AR_KP_NR`, `GUI_AR_KI_NR`), the integral starting from the
collective at the end of the entry. The governor it replaces worked on the present rotor speed
and its integrator wound down to 0 during the entry, so the rotor came back with no collective
and overshot: 110 % after the 40 m/s entry, against the 106 % power-off maximum of the TCDS
(UK.TC.R.00064 III.9). After a flare the reference rises to `GUI_AR_NR_FLARE` (102 %) at the
glide speed, staying at 100 % from `GUI_AR_NR_FLARE_DV` above it, at `GUI_AR_NR_REF_RATE`: the
stored rotor speed is the energy of the cushion, and a fast flare loads the rotor enough on its
own (at 104 % the touchdowns were softer but up to 14.7 m/s over the ground, at 100 % slower
but up to 3.0 m/s down). Entries at 2700 kg, calm air (`s_autorotation_entry`; NR from 0.5 s after the failure to
the cushion):

| Entry | Power loss after | NR min | NR max | Touchdown |
|---|---|---|---|---|
| 400 m, 20 m/s | 0.08 s | 89.8 % | 103.0 % | 2.40 m/s, 13.2 m/s |
| 400 m, 40 m/s | 0.10 s | 90.7 % | 103.2 % | 2.40 m/s, 13.1 m/s |
| 400 m, 55 m/s | 0.07 s | 89.1 % | 103.1 % | 2.39 m/s, 13.3 m/s |
| 400 m, 65 m/s | 0.06 s | 85.3 % | 104.1 % | 2.41 m/s, 13.1 m/s |
| hover, 150 m | 0.07 s | 87.2 % | 102.8 % | in the avoid area ([autorotation-envelope.md](autorotation-envelope.md)) |
| hover, 300 m | 0.07 s | 87.2 % | 102.9 % | in the avoid area |
| hover, 500 m | 0.07 s | 87.3 % | 103.0 % | 2.37 m/s, 13.4 m/s |

Before: NR 70 to 82 % at the bottom of the entry and 107 to 111 % on the way back; the 60 and
65 m/s entries were lost.

**NORMAL law: the automatic autorotative landing** (`fcs_guidance.c:autorotation`, HLR-FCS-039,
HLR-FCS-238). With the cyclic centred the flight computers fly the landing in four stages:

| Stage | From | What is flown |
|---|---|---|
| GLIDE | entry | the entry above, then 30 m/s of airspeed (the present airspeed when slower and below 120 m); the collective governs rotor speed; the heading is held, or above `GUI_AR_TURN_AGL` with more than `GUI_AR_WIND_MIN` of wind (and the tail rotor working) turned into the wind at `GUI_AR_TURN_RATE` |
| FLARE | height below `GUI_AR_FLARE_T` of the present rate of descent (at most `GUI_AR_FLARE_AGL`), ground speed above `GUI_AR_FLARE_VX` | tilt back against the ground velocity to the tilt whose deceleration, g tan θ, brings the ground speed to `GUI_AR_FLARE_VX` by `GUI_AR_LEVEL_AGL` at the present rate of descent (at most `GUI_AR_FLARE_THETA`); the collective follows a profile of rate of descent against height that ends `GUI_AR_FLOOR` above the ground |
| LEVEL | ground speed below `GUI_AR_FLARE_VX`, or height below `GUI_AR_LEVEL_AGL` | `GUI_AR_LAND_THETA` nose up, reached at `GUI_AR_THETA_RATE_DN`; the profile is taken down to the ground at `GUI_AR_V_FINAL` at most, `GUI_AR_TD_SINK` at the ground |
| Slide | on the skids faster than 2 m/s | attitude held level by the closed attitude loops, for 8 s at most; the collective comes down at `GUI_AR_SLIDE_COLL_RATE` |

The *cushion* is the collective law of the last two stages: the profile is the rate of descent
√(v² + 2 a h) at the height h above its floor, with a = `GUI_AR_DECEL` after a flare or in
forward flight and `GUI_AR_DECEL_HOV` from the hover, followed by a proportional-integral law on
the rate of descent (`GUI_AR_KP`, `GUI_AR_KI`). It starts below `GUI_AR_CUSH_AGL` when the rate
of descent comes within `GUI_AR_CUSH_MARGIN` of the profile, and from a hover below
`GUI_AR_HOLD_AGL` at once. After a flare the collective rises at most `GUI_AR_COLL_RATE` per
second, so that the lane monitors' trim (2 s) can follow it.

The pitch command never exceeds what lets the tail, 7 m behind, stay 0.6 m clear: the height
left after `GUI_AR_TAIL_LEAD` at the present rate of descent, over the tail arm plus the height
lost while the nose comes down at `GUI_AR_TAIL_RATE`. A vertical autorotation (low-speed law,
below `GUI_AR_ACCEL_AGL`) is flown level, pitch and bank within ±`GUI_AR_LAND_THETA`: holding the
spot with a tilt costs thrust the cushion needs.

**Retuned for the rotor of the AAIB data** (1150 kg m² instead of 2000, 2026-12-11; the
flight-model note). The rotor-speed governor's gains were scaled with the inertia, since the
loop gain of collective on rotor speed goes as 1/I; with the old gains the glide had a 4 s
oscillation of rotor speed and descent with the collective on its stop. The flare and cushion
constants were then set by a search over the closed-loop landings of the scenario cases (both
engines failed from 200 m at 30 m/s and from 150 m at 45 m/s, the tail rotor climb-out and the
cruise AUTO LAND), with the values in `params/fcs_guid.ini`. The numbers and the scans behind
the first design are in [tail-rotor-failure.md](tail-rotor-failure.md) section 6.

Measured (`s_autorotative_landing`, both engines failed at 30 m/s and 200 m, and at 45 m/s and
150 m): touchdown at 2.45 and 2.64 m/s of descent and 13.1 and 12.5 m/s over the ground, within
4.1° of level, NR 73 and 71 %, the nose dipping to 6.8 and 8.3° in the run-on (2.4 and 2.5 m/s,
13 m/s and 11° before this work). Over heights, speeds, masses and winds
(`tools/autorot_sweep.py`) every entry of the safe envelope lands and keeps the rotor speed in
its limits; the entries it cannot land, the avoid area of the height-velocity diagram, are in
[autorotation-envelope.md](autorotation-envelope.md).

**Into the wind.** A tail wind adds to the ground speed at the touchdown and a cross wind drifts
the aircraft: in calm air the law touches down at 12 to 14 m/s over the ground, so 5 m/s of tail
wind or 8 m/s across put every landing above the 14 m/s bound. The landing is made into the
wind, the turn completed by 200 ft (FAA-H-8083-21B chapter 11): above `GUI_AR_TURN_AGL` the
heading reference turns toward the wind at twice the standard rate (18° of bank at the glide
speed). A 90° turn takes 15 s, about 180 m of height; a 180° turn 30 s. With the tail rotor
failed the nose is where the fin puts it, and there is no turn; with HDG, NAV or a mission
engaged the crew's or the mission's heading is kept.

**Run-on.** At the touchdown the lanes' heave mode used to change to GROUND and the collective
fell from the cushion to flat pitch in 0.4 s. The skids then carried the whole weight at 12 m/s,
and their friction below the centre of gravity pitched the nose down 10 to 14° (a fuselage strike
at 14°). In the slide the collective now comes down at `GUI_AR_SLIDE_COLL_RATE`: 1 to 3° less
nose-down.

**DEGRADED law** has the entry collective and the rotor speed law above (no pitch: the pilot
flies the cyclic), and below 5 m above ground a further +0.35 of collective; the pilot flies the
flare.

### 5.8 Envelope protections

HLR-FCS-040 asks for fixed limits on attitude, rate, acceleration and speed, a descent-rate limit
near the ground, and a collective limit.

| Quantity | Limit | Where |
|---|---|---|
| Pitch command | 20° at low speed, 25° in forward flight | `velocity_loop` clamps |
| Bank command | 20° at low speed, 35° in forward flight, 20° in heading hold | `velocity_loop`, `forward` |
| Yaw-rate command | 30°/s at low speed, 20°/s in heading hold | `yaw` |
| Commanded acceleration | 2 m/s² (command model), 1.5 m/s² (SPD, NAV, HOVER) | `velocity_loop`, `forward` |
| Speed | 18 m/s forward and 8 m/s sideways (TRC), 5 m/s (position hold), 75 m/s (speed reference) | `low_speed`, `forward` |
| Vertical speed | +7.5 / −5 m/s; descent at most 0.5 + 0.2 × AGL | `heave` |
| Collective | torque margin and rotor droop (below) | `fcs_guidance.c:protections` |

**Collective limit.** `protections` computes the present collective $c$ from the voted servo
commands (the inverse of the mixing) and then:

- if the torque margin $m$ (in %) is below 15: $c_{max} = c + 0.0005\,m$, otherwise $c_{max} = 1$;
- **with the engine control units in control of every engine that delivers power** (HLR-FCS-406,
  since 2026-12-03; the normal case): $m$ is the margin plus 2.4 %
  (`GUI_TQ_LANE_TOP_MARGIN` less `GUI_TQ_UNIT_TOP_MARGIN`). This limit was tuned with the lanes'
  own engine control, which stopped 2.9 % short of the torque limit; the units hold the engines
  0.5 % from it, and without the calibration the limit held the collective back at the limit.
  Measured, with the alternatives tried: [engine-control-units.md](engine-control-units.md)
  section 10.4;
- if airborne, not in autorotation and NR below `GUI_NR_DROOP` (98 %):
  $c_{max} \leftarrow \min\big(c_{max},\ c - 0.0002\,(98 - NR)\big)$;

and clamps the result to 0.05..1; in DIRECT law the limit is 1 (section 3.4). Because $c$ is the present collective, this works per frame:
with a positive margin the collective may rise by at most 0.0005 × margin per frame (0.08 per
second per % of margin); with a negative margin (overtorque) it must come down; with a drooping
rotor it must come down by 0.0002 per % per frame. The torque margin is the smallest margin of the
engines delivering power, from P1. The droop gain was reduced to 0.0002 after closed-loop testing
showed the earlier, harder limit overstressed the aircraft after an engine failure (commit
2df2e4d).

The droop threshold is 1 % above the ROTOR LOW alert, the type certificate's power-on minimum
of 97 % (assumed-data.md section 5, c). It was 95 %, below the alert: after a pull through the
soft stop at 30 °C and 2000 m, with the engines at the 2 x 78 % torque limit, the rotor then took
5.9 s to come back into the band (HLR-FCS-201 asks 5 s); at 98 % it stays in the band.

**The limit and the heave integrator (HLR-FCS-200, HLR-FCS-201).** The account below was measured
with the threshold at 95 % and the engine limits before the type-certificate data (850 °C TOT).
Because $c_{max}$ is set from
the present collective, the heave law must not clamp its integrator to it. Until this was fixed
the lanes did: $I_h \leftarrow \min(I_h, c_{max})$. Then, with the rotor drooped, the collective
in frame $k$ is $c_k = I_h + K_h e_h$ and the limit for frame $k+1$ is
$c_k - 0.0002\,(95 - NR)$, so the clamp sets $I_h$ to $I_h + K_h e_h - 0.0002\,(95 - NR)$. While
the aircraft climbs faster than commanded ($e_h < 0$) every frame takes the whole proportional
term off the integrator once more. This is exactly the state when the pilot pulls through the
soft stop on a hot day and lets the lever back into the detent: the pull has drooped the rotor
below 95 % at the TOT limit and the aircraft is climbing at 2 to 6 m/s against a command of 0,
so $K_h e_h$ is −0.12 to −0.24 (the error is limited to 4 m/s) and the collective went from
17° to flat pitch within a few frames.

What followed looked like an engine-governing fault, but the FADEC was doing its job:

1. With the collective at flat pitch the aircraft sank: 46 m from a 60 m hover at 30 °C and
   2000 m (`env preset hot_high`), and 74 m (to 4 m above the ground) at 35 °C and 2500 m.
2. The height hold had captured the height at the top of the pull and climbed back to it at up
   to 2 m/s, which at these conditions needs the TOT-limited power.
3. The rotor drooped below 95 % again; the limit then pulled the collective down, NR recovered
   above 95 % and the limit disappeared, so the proportional term put the collective back up by
   about 1°. NR cycled between 90 and 95 % with a period of about 3.5 s, for more than 30 s at
   35 °C and 2500 m, until the aircraft was back at the held height.

With back-calculation ($I_h \mathrel{-}= u_{coll} - c_{max}$ when $u_{coll} > c_{max}$) only the
limit's own 0.0002 per % per frame comes off, and the collective returns to the heave law as soon
as NR is back above 95 %. Measured in the scenario tests (`tests/scenarios/test_cue_scenarios.c`):

| Case | Before | After |
|---|---|---|
| 30 °C, 2000 m, lever at the top 0.5 s: height lost after the detent | 46.6 m | 0.7 m |
| same: NR back within 97..103 % after the detent | 10.0 s | 3.0 s |
| 30 °C, 2000 m, lever at the top 3.5 s: height lost / NR back in band | 29 m / 8.3 s | none / 0.2 s |
| 35 °C, 2500 m, lever at 0.9 for 8 s: height lost after the detent | 74 m | 3.3 m |
| same: NR below 95 % after the detent | the whole 30 s (92.7..95.1 %) | until 6.2 s, then 96.5..97.5 % |

**The lever back in the detent (HLR-FCS-246).** A second effect of the same limit was left, and
the type-certificate limits made it worse at the hover ceiling. During a pull through the soft
stop on a hot day the climb is limited by the engines: the vertical-speed error stays at its
4 m/s limit, and back-calculation holds the heave integrator at $c_{max} - K_h e$ = 0.74 − 0.24 =
0.50. When the lever returns to the detent the command is 0, the aircraft still climbs at 2 to
4 m/s, and the proportional term becomes −0.12 to −0.24:

1. the collective fell from 0.74 to 0.30 in 0.2 s (the hover needs 0.655);
2. the governor followed the collective down (feedforward) and the engines ran down to 35 %
   torque and 87 % N1 while the aircraft went from +2.2 to −2.1 m/s in 1.4 s;
3. the height hold then asked for the collective back; the engines needed 1.5 s to spool up,
   reached the torque limit (80 %), and the rotor drooped to 97.2 %, where the rotor-droop limit
   held the collective for another 3 s.

At 30 °C and 2000 m that cost 3.1 m. At 35 °C and 2500 m the hover itself takes N1 99.8 % with
the rotor at 98.5 %: there is no power to stop a sink, the rotor stayed at 97.9 % under the droop
limit, and the aircraft lost 19.8 m in 23 s before it climbed back at 0.5 m/s. The governor did
what it should; the cause was the collective command. The lanes now give the proportional term
back to the integrator as the demand falls (section 3.2), so the collective leaves the limit by
the present proportional term only. Measured (`tests/scenarios/test_safety_scn.c`:
`s_hot_high_pull_and_back`; lever at the top for 8 s from a 60 m hover):

| Case | Before | After |
|---|---|---|
| 30 °C, 2000 m: lowest collective after the detent (hover 0.655) | 0.30 | 0.52 |
| same: lowest engine torque | 35 % | 55 % |
| same: height lost after the detent | 3.1 m | 0.0 m |
| same: NR from 5 s after the detent | 97.2..100.4 % | 99.9..100.3 % |
| 35 °C, 2500 m (hover ceiling): height lost | 19.8 m | 1.1 m |
| same: NR from 5 s after the detent | 96.8..98.8 % | 98.4..99.5 % |
| same: NR from 30 s to 60 s | 97.8..98.0 % (below the hover's 98.5 %) | at least 98.8 % |
| 30 °C, 2000 m, lever at the top 0.5 s / 3.5 s / 15 s: height lost | 2.3 / 3.6 / 2.9 m | none |
| 40 °C, 2000 m and 30 °C, 2500 m, 8 s: height lost | 3.2 m, 3.8 m | 0.4 m, 0.5 m |
| 15 °C, sea level, 8 s (not power-limited) | none | none |

With the type-certificate limits the model engines reach the N1 limit (100 %) before the TOT
limit (897 °C) on hot days: at 35 °C and 2500 m with 2700 kg the hover takes N1 99.7 % with the
rotor at 98.5 %, at the hover ceiling, and at 40 °C the rotor-droop limit gives height away
(5 m in 4 s) to hold the rotor. Above the ceiling HLR-FCS-201 leaves the rotor to HLR-FCS-040.
The soft stop accounts for the torque, TOT and N1 margins (`fcs_cue.c`), while this collective
limit uses the torque margin and the rotor droop.

### 5.9 Flight management and missions

The flight management (`apps/fcs/src/fcs_fms.c`, HLR-FCS-120 to 134, 212 and 213) flies
a route uploaded from the mission data loader. It runs once per major frame (40 Hz, process
`fms`, section 2.2) in P0, before the vote of that minor frame, and gives guidance its targets
for the next 25 ms; guidance follows them only while the FMS mode is engaged (section 4.5). Its
parameters are `FMS_*` of `params/fcs_fms.ini`.

**Route upload.** A route has up to 16 waypoints (`HAL_ROUTE_MAX`), each a WGS-84 position
(latitude and longitude as position codes), an altitude above mean sea level, the minimum safe
altitude of the leg to it (or none), a speed and a type: *fly-by*
(turn before the waypoint), *fly-over*, *hover* (stop, hover 10 s, go on) or *landing point*
(the last waypoint); and a reference point with its elevation (the departure). It arrives over
the engine and airframe bus in route segments
([avionics-buses.md](../icd/avionics-buses.md) section 3) with an upload number and a CRC-32
over its serialised fields (`fcs_fms_route_crc`). Each lane checks it (`fcs_fms_route_check`):
the CRC, the waypoint count, every value in range (latitudes within 89°, waypoints within
4000 km of the reference point and legs no longer, altitudes −500 to 6000 m, speeds 5 to
75 m/s), the waypoint types, the landing point last, legs of at
least 50 m, a final leg of at least 500 m, and no leg flown or entered below the minimum safe
altitude it declares. Each failed check is its own fault
(`FLT_FMS_ROUTE_CRC` 130 to `FLT_FMS_ROUTE_FINAL` 136, `FLT_FMS_ROUTE_TERRAIN` 260). The lanes
keep the route as positions and fly each leg as the great circle to its end, in a frame centred
there ([long-range-navigation.md](long-range-navigation.md)): no distance from the departure
limits a route. A valid route is loaded only when every
other fresh, operating lane reports the same upload number and CRC as valid (the sensor message
carries them, section 2.5); after 1 s of disagreement the status is MISMATCH
(`FLT_FMS_ROUTE_MISMATCH`, 137).

**Mission phases.** PREFLIGHT, TAKEOFF (AUTO T/O), CLIMB, CRUISE, DESCENT, APPROACH, LANDING,
LANDED and GO_AROUND (`fcs_fms_phase_t`). FMS engaged on the ground starts the mission with
AUTO T/O; when AUTO T/O ends, the FMS climbs to the first leg's altitude and flies the legs.

**Lateral guidance.** In forward flight the FMS commands a bank angle from the L1 guidance law,
$a = 2V^2\sin\eta/L_1$, toward a reference point on the leg at a distance
$L_1 = \max(60\,\text{m}, 4.5\,\text{s} \times V)$ (a 45° intercept beyond 0.71 $L_1$ off the leg),
as a bank of $\arctan(a/g)$ limited to 30° and 10°/s. Fly-by waypoints with a track change of
1° to 120° are turned on a circle tangent to both legs, planned at 20° of bank and the present
ground speed (at least 10 m/s); the turn starts at the lead distance $r\tan(\Delta\chi/2)$
before the waypoint and the lead is limited to half of either leg. At low speed it commands a
ground velocity along the leg plus 0.2 /s times the cross-track error (at most 3 m/s across).
Guidance flies the bank, speed and heading commands through the forward-flight and low-speed
laws of sections 5.3 to 5.5.

**Vertical guidance.** Each leg is flown at the level of its waypoint. The altitude target is
the lowest of that level and the descent ceilings of the waypoints ahead: a 4° path above each
later waypoint and, for the landing point, the approach profile (15 m of hover height plus a 7°
path within 2000 m of the landing point and the 4° path beyond). The top of descent is where a
ceiling first cuts the level. The vertical-speed command is the rate of change of the target
over 2 s of flight plus 0.25 /s times the altitude error, limited to a 4 m/s descent and a
climb of 1.5 m/s in the hover rising to 4 m/s at 15 m/s (1 m/s with one engine inoperative). The
target is never less than 15 m above the ground under the aircraft.

**Speed.** The leg speed, limited on the approach so that the aircraft slows at 0.3 m/s² to
25 m/s at 2000 m and then stops at the landing point at 0.4 m/s²; 35 m/s with one engine
inoperative.

**Approach, landing and go-around.** In APPROACH, with the altitude target less than 150 m above
the landing point and more than 60 m to go, the FMS checks *stabilised-approach gates*: altitude within the larger of 10 m and 15 % of the
height, speed not more than 8 m/s fast or 10 m/s slow, cross-track within 40 m. Outside a gate for
2 s it reports an unstable approach (`FLT_FMS_UNSTABLE`, 139) and goes around: it climbs to 150 m
above the landing point at 30 m/s, flies to a re-entry fix 3000 m before the landing point on the
final track and flies the final leg again. From the third go-around on it hovers at the fix
instead (`FLT_FMS_GA_LIMIT`). Within 3 m of the landing point and below 1.5 m/s it changes to LANDING:
HOVER holds the point, and AUTO LAND is engaged once the aircraft is within 3 m of the hover
height and below 0.7 m/s for 3 s (or after 20 s within 5 m of the point). With one engine
inoperative the FMS flies its own descent to touchdown at 0.4 m/s instead of AUTO LAND.

**Cross-lane equalisation.** Each lane's command message carries its active route, waypoint and
mission phase. A lane that disagrees with both others while they agree with each other on its
route, for 250 ms, takes their waypoint and phase. A disagreement left for 1 s is reported
(`FLT_FMS_DISAGREE`, 305; caution FMS DISAGREE).

**Aerodrome elevation.** The FMS gives navigation the elevation of the departure (before
DESCENT) or of the landing point (from DESCENT on), used for the height above ground when the
radar altimeter is out of range (LLR-FCS-NAV-202). A ground elevation learned from the radar
within 500 m of the aerodrome that differs from it by more than 30 m for 2 s trips a monitor
(`FLT_FMS_ELEV`, 145) and stops that use.

**Monitoring.** A bank command at its limit for 3 s within 50 m of the path
(`FLT_FMS_BANK_LIMIT`), an altitude more than 60 m off the target in DESCENT or APPROACH
(`FLT_FMS_PATH_LIMIT`), a stop point overflown by more than 200 m (`FLT_FMS_SEQUENCE`), and
invalid or non-finite navigation with the FMS engaged (`FLT_FMS_NAV_LOST`, `FLT_FMS_NAV_RANGE`:
the FMS mode drops with AP DISCONNECT).

## 6 Engine control (FADEC)

Partition P1 of each lane is the *FADEC* (full authority digital engine control) of both engines
(`apps/fcs/src/fcs_engine.c`, HLR-FCS-050 to 059). Every minor frame `fcs_proc_engine`:

1. reads `fcs_to_eng` (voted N1, TOT, torque, engine switches, rotor speed, collective, weight on
   wheels) and the start inhibit from P2;
2. filters the rate of change of rotor speed with a 0.05 s time constant;
3. reads each engine's monitoring sensors (N2, fuel flow, fuel and oil pressures, oil
   temperature, chip detector) over the engine bus (`fcs_drivetrain.c:fcs_dt_read_engines`);
4. for each engine runs the state machine (`transitions`), the N2 overspeed protection
   (`overspeed`, section 6.8) and the fuel law (`control`);
5. writes the commands (fuel demand 0..1, fuel valve, ignition, starter) through the HAL;
6. publishes the engine states, margins and fuel state to P0 and telemetry to P3.

If `fcs_to_eng` is stale, the engines keep their last fuel demand, with ignition and starter off.

### 6.1 Engine state machine

```mermaid
stateDiagram-v2
    [*] --> OFF
    OFF --> CRANK: switch IDLE or FLY, start not inhibited
    OFF --> IDLE: found running, switch IDLE
    OFF --> FLY: found running, switch FLY
    CRANK --> LIGHTOFF: N1 reaches 12 %
    CRANK --> ABORT: switch OFF, or 15 s
    LIGHTOFF --> ACCEL: lit, TOT above 300 deg C
    LIGHTOFF --> MOTOR: no light-off in 10 s, or TOT above 819 deg C
    LIGHTOFF --> ABORT: switch OFF
    ACCEL --> IDLE: N1 reaches 66 %
    ACCEL --> MOTOR: hot, hung or 45 s timeout
    ACCEL --> ABORT: switch OFF
    IDLE --> FLY: switch FLY
    FLY --> IDLE: switch IDLE
    OEI --> IDLE: switch IDLE
    FLY --> OEI: airborne, other engine out or split
    OEI --> FLY: on the ground, or other engine sharing again
    IDLE --> SHUTDOWN: switch OFF
    FLY --> SHUTDOWN: switch OFF
    OEI --> SHUTDOWN: switch OFF
    IDLE --> RELIGHT: N1 below 55 % for 0.3 s, airborne
    FLY --> RELIGHT: N1 below 55 % for 0.3 s, airborne
    OEI --> RELIGHT: N1 below 55 % for 0.3 s, airborne
    IDLE --> FAILED: N1 below 55 % for 0.3 s, on the ground
    FLY --> FAILED: N1 below 55 % for 0.3 s, on the ground
    RELIGHT --> IDLE: N1 reaches 66 %, switch IDLE
    RELIGHT --> FLY: N1 reaches 66 %, switch FLY
    RELIGHT --> FAILED: 10 s, or N1 below 15 %
    RELIGHT --> SHUTDOWN: switch OFF
    SHUTDOWN --> OFF: N1 below 8 %
    SHUTDOWN --> IDLE: switch on, N1 at least 66 %
    MOTOR --> ABORT: after 10 s
    MOTOR --> OFF: switch OFF
    ABORT --> OFF: switch OFF
    FAILED --> OFF: switch OFF
```

Source: `fcs_engine.c:transitions`, `start_transitions`, `running_transitions`. FLY and OEI are the
states that *deliver* power (`fcs_engine.c:delivering`); CRANK, LIGHTOFF and ACCEL are *starting*
(`fcs_engine.c:starting`). A failure on the ground (from IDLE, FLY or OEI) and a failed relight are
latched (`failed_latched`) until the switch goes to OFF.

| State | Starter | Ignition | Fuel valve | Fuel demand |
|---|---|---|---|---|
| OFF, SHUTDOWN, FAILED, ABORT | off | off | closed | 0 |
| CRANK, MOTOR | on | off | closed | 0 |
| LIGHTOFF | on | on | open | 0.12, rising 0.02/s |
| ACCEL | on below N1 50 % | on | open | rising 0.02/s; above N1 60 %, integral control toward 70 % |
| IDLE | off | off | open | PI on N1 to 70 % |
| FLY, OEI | off | off | open | rotor-speed governor with limits (6.3, 6.4) |
| RELIGHT | off | on | open | 0.3, rising 0.1/s to at most 0.6 |

Source: `fcs_engine.c:control` (HLR-FCS-052). In IDLE, FLY and OEI the fuel demand is finally rate
limited (+0.5/s, −0.8/s) and kept at or above 0.18, which protects against a *flame-out* (the
flame going out from too little fuel).

### 6.2 Start and start aborts

When the switch leaves OFF, the start is automatic (HLR-FCS-051): crank with the starter, add
ignition and fuel at N1 12 %, accelerate after *light-off* (TOT rises above 300 °C), and change to
IDLE at N1 66 %.

| Abort reason | Condition | Next state |
|---|---|---|
| SWITCH | switch back to OFF during the start | ABORT |
| CRANK | N1 below 12 % after 15 s of cranking | ABORT |
| NO_LIGHT | no light-off within 10 s of fuel on | MOTOR |
| HOT | TOT above 819 °C in LIGHTOFF or ACCEL (*hot start*): the unlimited starting TOT of the Arrius 2B2 (E.029 IV.2.1) | MOTOR |
| HUNG | in ACCEL, N1 rose less than 1 % in a 10 s window (*hung start*) | MOTOR |
| TIMEOUT | the whole start took more than 45 s | MOTOR |

After an abort with fuel injected, MOTOR turns the engine for 10 s with the starter and no fuel
(*dry motoring*) to blow out unburnt fuel, then waits in ABORT for the switch to go to OFF. P2
inhibits starts in maintenance mode and during IBIT (`health_to_eng`).

### 6.3 Rotor-speed governor

In FLY and OEI the FADEC holds main rotor speed NR at 100 % by setting the fuel
(`fcs_engine.c:control`, HLR-FCS-053):

$$w_{ff} = 0.47 + 0.36\,c \qquad (c = \text{collective axis command})$$

$$e = NR_{ref} - NR, \qquad NR_{ref} \text{ rising at 5 per cent per second to 100}$$

$$d = K_D\,(\dot{NR}_{ref} - \dot{NR}_f), \qquad I \mathrel{+}= K_I\, e\, \Delta t,\ |I| \le 0.5$$

$$w_{gov} = w_{ff} + K_P\, e + d + I + w_{share}$$

then rate limited (+0.5/s, −0.8/s), with $K_P$ = 0.03 per %, $K_I$ = 0.04 per % s and $K_D$ = 0.02
per %/s.

- **Feedforward.** More collective needs more power, so fuel is added as soon as the collective
  moves, before NR drops.
- **Bumpless entry.** When the governor takes over (entering FLY or OEI from a state that does
  not deliver power), the reference starts at the present NR and the integrator is set so that the
  fuel continues from its present value.
- **Run-up ramp.** The reference rises at 5 %/s, so a rotor run-up from idle is paced instead of
  saturating the fuel.
- **Rate damping.** The term $d$ damps the slow oscillation of the PI loop against the engine and
  rotor lags.

Commit db4cc1a added the last three and measured the improvement with a governor test driver:

| Case | Before | After |
|---|---|---|
| Run-up from IDLE, peak torque | 115 % | 35 % |
| One engine OFF to FLY, peak torque | 138 % | 69 % |
| Hover, NR band | 99.1..100.6 % | 99.86..100.25 % |
| Cruise, NR band | 99.8..100.1 % | 99.95..100.06 % |

**Analysis.** The feedforward is close to the fuel the model needs: in the 30 m hover trim each
engine needs a fuel demand of 0.69 at collective 0.52, and the feedforward gives 0.66; at 30 m/s it
needs 0.605 at collective 0.37, and the feedforward gives 0.603. The governor's PI therefore only
corrects small errors.

### 6.4 Topping loops and flight idle

After the governor, four limiters bound the fuel (`fcs_engine.c:control`, HLR-FCS-054 and 049).
Each computes a bound from the last fuel demand $w$ and the distance to its limit:

$$w_{idle} = w + 0.008\,(65 - N1), \qquad w_{N1} = w + 0.008\,(N1_{lim} - N1)$$

$$w_{TOT} = w + 0.0004\,(TOT_{lim} - TOT), \qquad w_{tq} = w + 0.001\,(tq_{lim} - tq)$$

$$w_{new} = \min\big(\max(w_{gov}, w_{idle}),\ w_{N1},\ w_{TOT},\ w_{tq}\big)$$

Because each bound is the last fuel plus a term proportional to the error, a limiter that is in
control acts as an **integral** controller on its variable: per second (160 frames) 1.28 per % of
N1, 0.064 per °C of TOT and 0.16 per % of torque. The torque gain is a quarter of the others'
base gain (`FCS_ENG_LIM_TQ_SCALE`): with the 2 x 78 % transmission limit the torque limiter is in
control in every full-power climb at sea level, and at the full gain it limit-cycled against the
fuel rate limits (torque 84 % to 31 % in a vertical climb after a hot-and-high flight); at 0.1 it
was too slow to stop an overshoot in the hot-and-high recovery. Far from a limit the bound is far above the
governor's fuel and has no effect, so the limiters do not disturb normal governing. The
flight-idle floor is applied first, so the topping limits win over it.

| Limit | Both engines (AEO) | One engine inoperative (OEI) |
|---|---|---|
| N1 | 100 % | 105 % |
| TOT | 897 °C | 1024 °C |
| Torque | 78 % (transmission) | 128 % |

The limits are the installed take-off (AEO) and 30 s OEI limits of the EC135 T2+ type certificate
(UK.TC.R.00064 Issue 03, page 118, III.5.3.1). 100 % torque is 410.7 kW of one engine (665 N m
at 5898 rpm, Doleschel and Emmerling, ERF 2007), so 2 x 78 % is the 640 kW take-off limit of the
main gearbox and 128 % is its 526 kW 30 s OEI limit (EC135 technical data). The
maximum continuous and the OEI 2 min and continuous ratings, which need rating timers, are not
implemented (assumed-data.md section 4).

Source: `fcs_engine.c`, tables `k_lim_aeo` and `k_lim_oei`; the values are in `params/fcs_engine.ini`
(`FCS_ENG_AEO_*_MAX`, `FCS_ENG_OEI_*_MAX`).

**Anti-windup by back-calculation.** After limiting, the governor integrator is reduced by what
the limiters removed: $I \mathrel{-}= (w_{gov} - w_{new})$. While a limit holds the fuel, the
integrator follows the fuel actually delivered, so there is no surge when the limit is left
(commit 1113eab: the topping loops act on the rate-limited governor fuel and the integrator
follows only what they change, so NR holds near the TOT limit on a hot day).

**Flight idle** (HLR-FCS-049, commit 1113eab). When the air drives the rotor (a flare, a quick
deceleration, a strong gust) NR rises above 100 % and the governor cuts fuel. Without a floor a
lit engine fell below the 55 % failure threshold, and with both engines this was a false dual
engine failure: relights, warnings, and the phase changing to autorotation. The storm scenario
found it. Now the engines stay at 65 % N1 or above and the rotor overspeeds above them instead
(a *needle split*).

**Idle command of the flight computers** (HLR-FCS-239). After a tail rotor drive failure P0 can
ask P1 for the engines at idle (`msg_fcs_to_eng_t.idle_req`): P1 then treats an engine switch at
FLY as a switch at IDLE, and in flight governs N1 to the flight idle speed of 65 % instead of
the ground idle of 70 %. At 70 % each engine still delivers 29 kW to the rotor; at 65 % it
delivers 5 kW, less than the accessories take, so no torque is left to turn the fuselage. P1
also tells P0 whether the tail gearbox speed is monitored and whether it is low
(`msg_eng_to_fcs_t.tr_spd_ok`, `.tr_spd_low`, `fcs_drivetrain.c`, HLR-FCS-230).

### 6.5 One engine inoperative (OEI)

`fcs_engine.c:running_transitions` (HLR-FCS-056):

- **FLY to OEI**, airborne, when the other engine is not delivering power, **or** when it is
  losing power: this engine's torque above 25 %, the other's below half of it, **and** the other's
  N1 at least 5 % lower (a *split*).
- **OEI to FLY** on the ground, or when the other engine delivers power again and carries at least
  80 % of this engine's torque.

The split arms the OEI limits within about half a second of a flame-out, long before the failed
engine's N1 falls to 55 %. Requiring both torque and N1 to split stops a single failed torque
sensor from raising the limits. Keeping OEI until the relit engine carries 80 % avoids losing the
contingency power while it is still accelerating, which near the ground would mean a hard landing.

### 6.6 Torque sharing

With both engines delivering power and the other engine's N1 at least 75 %
(`fcs_engine.c:control`, HLR-FCS-058):

$$\Delta = tq_{other} - tq_{own}, \qquad w_{share} = \text{clamp}(0.002\,\Delta,\ 0,\ 0.05), \qquad I \mathrel{+}= 0.004\,\text{clamp}(\Delta, 0, 20)\,\Delta t$$

Only the **lower** engine gets more fuel. An earlier version also took fuel from the higher
engine; when one engine was failing, sharing pulled fuel from the good engine, the rotor drooped
and the droop protection cut the collective hard enough to overstress the aircraft (commit
2df2e4d). The integral term matches the torques after a relight, when the relit engine's governor
starts from zero.

### 6.7 Failure detection and relight

An engine in IDLE, FLY or OEI whose N1 stays below 55 % for 0.3 s has failed (HLR-FCS-055):

- **airborne**: RELIGHT (the relight fuel schedule starts again and the relight count goes up);
- **on the ground**: FAILED, latched.

RELIGHT (HLR-FCS-059) uses ignition and a rising fuel schedule without the starter. At N1 66 % the
engine returns to the state of its switch (FLY or IDLE). After 10 s, or if N1 falls below 15 %, it
is FAILED (latched). Switching to OFF shuts it down. While one engine relights, the other is in OEI.

**Resuming control** (HLR-FCS-057). A lane that restarts in flight finds the engines running.
From OFF, with the switch at IDLE or FLY, valid engine data and N1 at least 66 %, P1 takes over in
the state of the switch without cutting fuel: FLY with the feedforward fuel, or IDLE with 0.3.

### 6.8 Outputs and monitoring

`fcs_engine.c:fcs_proc_engine` publishes to P0: each engine's state, the **torque margin** (the
smallest of torque limit minus torque over the engines delivering power, 100 when none), the
smallest **TOT and N1 margins** (0 when none delivers), *any running* (IDLE, delivering,
starting or relighting), *any starting*, *all out* (no engine delivering), *OEI* and the **fuel
state** (fuel on board, burn and endurance). P0 uses the torque margin for the collective limit,
the three margins for the collective soft stop (section 5.8), *all out* for the AUTOROTATION
phase, the fuel state for the flight management, and the others for the ground phases.

`fcs_engine.c:fcs_proc_eng_monitor` (80 Hz) reports to P2, for a running engine: over-temperature
(TOT above its limit), over-torque (torque above its limit + 2 %) and N1 high; and for any engine:
abort (ABORT or MOTOR), relight in progress, and the latched failure.

**N2 protection** (`apps/fcs/src/fcs_drivetrain.c`, HLR-FCS-155, 156). Above 108 % N2
(`FCS_DRV_N2_TOP`) a topping loop limits the fuel demand like the other topping loops of
section 6.4. Above 118 % (`FCS_DRV_N2_TRIP`) for 10 ms the engine is tripped to FAILED, its fuel
cut. The trip is armed only while the engine's fuel valve may be open and never, in flight, for
the last engine delivering power.

**Drive-train and fuel monitoring** (`fcs_drivetrain.c:fcs_dt_evaluate`, called by
`fcs_proc_eng_monitor`, HLR-FCS-150 to 168). From the engine, transmission and fuel sensors on the
engine and airframe bus, P1 detects, each with its own persistence (`FCS_DRV_*_MS`):

| Group | Detections |
|---|---|
| Each engine (`DTE_*`) | oil pressure low (below 1.3 bar with N1 at or above 60 %), oil temperature above 115 °C, chip, N2 above 110 %, overspeed trip, freewheel slip (N2 above the rotor speed), engine-inlet fuel pressure low, fuel filter impending bypass, boost and transfer pumps of its side, supply-tank low level of its side, its sensors invalid or out of range |
| Aircraft (`DTS_*`) | main gearbox oil pressure below 1.5 bar with the rotor driven (NR above 70 %), main and tail gearbox oil temperature above 110 °C, main and tail gearbox chips, main-rotor 1/rev and blade-passage vibration, tail-shaft vibration, fuel low (below 50 kg), fuel leak (fuel on board falling more than 60 kg/h faster than the measured burn in three 15 s windows in a row), transmission and fuel sensors invalid or out of range |

It also computes the fuel state: fuel on board (the tank sum, filtered over 5 s), burn (the two
fuel flows, filtered over 10 s) and endurance ((fuel − 3 kg unusable) / burn). P2 reports each
detection with its own fault code and raises the crew alerts of section 7.5 (ENG n OIL PRESS,
MGB OIL PRESS, FUEL LOW and the others).

## 7 Health, BIT, fault management and crew alerting

Partition P2 (DAL B) watches the lane and the aircraft and tells the crew. *BIT* means built-in
test.

### 7.1 Power-up BIT (PBIT)

`apps/fcs/src/fcs_bit.c:fcs_bit_pbit_step` runs at power-up:

1. CPU, RAM, program memory (ROM CRC), kernel configuration CRC, NVM, watchdog and I/O
   wrap-around tests, one every `FCS_BIT_PBIT_STEP_FRAMES` (120 ms, rounded to 19 frames, 118.75
   ms). A failure ends PBIT with FAIL and logs the step.
2. In triplex operation, wait up to 3 s for the CCDL links to the other two lanes. If they do not come up, the fault
   is logged but PBIT goes on (the lane can fly alone).
3. Wait up to 3 s for this lane's own IMU, AHRS, inceptor, rotor-speed and servo-position sensors
   to be valid; then PASS, otherwise FAIL.

A lane whose PBIT failed stays in phase PBIT_FAIL and never engages. A warm restart of P2 keeps the
PBIT result (`fcs_health.c:fcs_p2_init`). Each MCE channel runs its own self-test at power-up; a
failed one is logged (`FLT_MCE_PBIT`) but does not fail the lane's PBIT, and the actuator runs on
its other channels (HLR-FCS-182).

### 7.2 Continuous BIT (CBIT)

`apps/fcs/src/fcs_health.c:fcs_proc_cbit` (80 Hz) turns status into *faults*:

| Fault | Condition | Persistence |
|---|---|---|
| Sensor, per group and lane | latched miscompare, or the lane reports the group invalid | (voting: 100 ms) |
| Input, per input and lane | latched input miscompare | (voting: 100 ms or 1 s) |
| CCDL link | link to another lane down | (30 ms) |
| Lane voted out | any lane voted out | |
| Own wrap-around, own miscompare | from P0 | |
| Actuator tracking, per servo | servo position differs from the vote by more than 0.15, while positions are valid, a lane is engaged, hydraulics above 100 bar, and no rigging or IBIT | 0.5 s |
| Hydraulic system low | rotor above 60 % and pressure below 100 bar | 0.2 s |
| Lane supply low | a lane's own supply below 22 V (each lane has its own bus: [electrical-power.md](electrical-power.md)) | 0.2 s |
| Rotor low | airborne and NR below 97 % with an engine delivering power, below 85 % with none (type certificate III.9) | 0.5 s |
| Rotor high | NR above 106 % | 0.2 s |
| Law DEGRADED, law DIRECT | latched law | |
| Engine failure, start abort, over-temperature, over-torque, N1 high, flame-out | from P1 | |
| Sensor invalid, per group and lane | the lane reports the group invalid for its persistence time | per group, 0.1 to 5 s ([noise-models.md](noise-models.md) section 3) |
| Conditioning and navigation detections (codes 200 to 221) | from P0 (`fcs_cond_cbit`) | in P0 |
| Tactile cue (codes 91 to 93) | cue output not written, engine or navigation data invalid | |
| Drive train, engine oil and fuel | from P1 (section 6.8) | in P1 |
| Actuators and MCE channels (codes 100 to 126) | from P0 (`fcs_act_cbit`, [actuators-mce.md](actuators-mce.md) section 5) | in P0 |
| Flight management (codes 130 to 145, 305) | from P0 (section 5.9) | in P0 |
| CCDL message rejected (codes 300 to 304) | from P0 (section 2.5) | held 100 ms |

The OS-health process (`fcs_health.c:fcs_proc_os_health`, 40 Hz) also records the kernel's
health-monitor events (budget overruns, frame overruns, missed frame deadlines, sequence errors)
as fault events (`FLT_OS_BUDGET` 40, `FLT_OS_OVERRUN` 41, `FLT_OS_DEADLINE` 230;
[os-timing.md](os-timing.md)). The HAL's bus and device monitors report to their own fault log
and CBIT table ([avionics-buses.md](../icd/avionics-buses.md) sections 8 and 9), and the AZOS
kernel runs its own continuous BIT in slack time (section 2.2).

### 7.3 Initiated BIT (IBIT)

The IBIT button starts a test of the servo system (`fcs_bit.c:fcs_bit_ibit_start`,
`fcs_bit_ibit_step`, HLR-FCS-065). It is accepted only on the ground with the rotor below 5 %, both
engines OFF, PBIT passed and no IBIT already running. Steps:

1. **Pressure**: with the auxiliary pump running, a hydraulic system must reach 150 bar within
   3 s.
2. **Stroke**: each servo in turn is driven to +0.5, −0.5 and 0, for 1.2 s each, and must reach
   each position within 0.1. (It was 0.6 s, shorter than the travel time from the parked position,
   so a healthy aircraft failed; commit 2df2e4d.)
3. **Engage relay**: commanded open for 0.3 s, read back open; read back closed at 1.8 s.
4. **Memory**: RAM and program memory tests.

IBIT aborts with FAIL if the aircraft leaves the ground or an engine leaves OFF.

### 7.4 Fault log and health summary

Every detection point reports through one macro of `apps/fcs/include/fcs_fault_log.h`
(HLR-FCS-215): `FCS_FAULT_IF(p2, code, detail, detected)` for a monitor that runs every frame,
`FCS_FAULT` / `FCS_FAULT_CLEAR` for a detection or its end, `FCS_FAULT_EVENT` for a one-shot
event (an AZOS health-monitor event, a BIT step). The macro adds the place of the call
(`AZOS_SITE`: the file ID of `azos_files.h` that the file defines as `AZOS_FILE_ID`, the line and
`__func__`) and `fcs_health.c:fcs_fault_report` then does two things:

- **P2 fault table.** It keeps each fault (code, detail) active or inactive. The crew alerts, the
  lane health, the maintenance `status` command and the BIT tab read this table. The first time a
  fault becomes active it is queued once for the NVM fault log; `fcs_maint.c:fcs_log_write_pending`
  writes at most one record per frame to non-volatile memory (200 records of 28 bytes with the
  site of the detection, oldest overwritten, header and records protected by CRC-32; layout
  version 3, [avionics-buses.md](../icd/avionics-buses.md) section 4). The log survives a power
  cycle.
- **AZOS fault record.** It writes the 8-field record of the kernel's fault log (HLR-AZOS-055):
  the AZOS time, the code (`FCS_FAULT_KCODE`: the FCS catalogue placed at 0x2000, the start of
  the application range), the severity of the catalogue (`faults/fcs.ini`; `fcs_lane.c` gives the
  FCS catalogue to AZOS as the lane's application catalogue), the source (lane, partition,
  process that ran the detection), the file, function and line, and the detail. The kernel keeps
  it in its RAM ring with a CRC-16 and copies it to its NVM window in slack time, so the record
  survives a reset; the ground station's OS tab shows the eight fields.

| Event | Record in the AZOS fault log |
|---|---|
| first detection of (code, detail) since power-up or since `clearlog` | the fault's code, with its detail |
| the same fault no longer detected, the first time after that | `FLT_FAULT_CLEARED` (INFO), detail = occurrences * 8388608 + code * 256 + detail (`FLR_OCC_SCALE`, `FLR_DETAIL_SCALE`; occurrences saturate at 255) |
| the fault stays detected, or comes and goes again | none (the P2 table follows it) |
| `FCS_FAULT_EVENT` | the detection only, never a clear |
| a new fault when the P2 table (48 faults) is full | the fault's code; AZOS logs it once per code and source |

So a fault that persists or chatters writes at most two records per power cycle. Its
intermittency is not lost: the P2 table counts every detection of each fault since P2 started
(`fcs_fault_entry_t.occurrences`, a re-detection after a clear counts) with the frame of the last
one (`last_frame`). The maintenance `status` command lists every tracked fault as
`ACTIVE|INACTIVE <name> (<code>/<detail>) COUNT <n> LAST T+<s>s`, and the clear record carries
the count at the time it is written (so after a `clearlog` it shows how often the fault came
back before). The state of an
FCS fault is the P2 table's: after writing a tracked fault's record, `fcs_fault_report` clears the
code from AZOS's active-fault table, so that the kernel's de-duplication (by code and source) never
hides the record of another detail of the same code. `fcs_fault_set(p2, code, detail, active)`
remains as a thin wrapper for the files not converted yet; its records carry its own site.

The lane's health (`fcs_health.c:fcs_proc_faults`) is FAILED when PBIT failed or the lane's state
is FAILED, DEGRADED when any fault is active, and OK otherwise.

### 7.5 Crew alerting (CAS)

The *crew alerting system* lists messages in three levels: **warnings** (red, act now),
**cautions** (amber, act soon) and **advisories** (cyan, information). The table is
`apps/fcs/src/fcs_lane.c:k_cas`; the conditions are in `fcs_health.c:evaluate_cas` (HLR-FCS-072).

| Message | Level | Shown when |
|---|---|---|
| ENG 1 FAIL, ENG 2 FAIL | warning | the engine failed (latched), is relighting, or is FAILED |
| ROTOR LOW | warning | rotor-low fault active |
| ROTOR HIGH | warning | rotor-high fault active |
| FCS DIRECT | warning | active law is DIRECT |
| DUAL ENG OUT | warning | airborne and no engine in FLY or OEI |
| FCS DEGRADED | caution | active law is DEGRADED |
| FCC LANE A, B, C | caution | after PBIT, the lane is not engaged, voted out, or its CCDL link is down |
| HYD 1 PRESS, HYD 2 PRESS | caution | hydraulic-low fault of that system |
| OEI | caution | an engine is in OEI |
| ENG 1 TOT HIGH, ENG 2 TOT HIGH | caution | over-temperature fault |
| ENG 1 OVERTORQUE, ENG 2 OVERTORQUE | caution | over-torque fault |
| ACTUATOR | caution | any actuator tracking fault |
| AHRS FAIL, IMU FAIL | caution | no valid AHRS (IMU) in any lane |
| ENG 1 START ABORT, ENG 2 START ABORT | caution | engine in ABORT or MOTOR |
| FCC POWER | caution | a lane's supply low, a lane shut down for loss of supply, or a lane away after announcing its power-down ([electrical-power.md](electrical-power.md)) |
| GNSS FAIL, RADALT FAIL, AIR DATA FAIL | advisory | no valid GNSS (radar altimeter, air data) in any lane; a radar altimeter out of range (no computed data 600 m or more above the ground, HLR-FCS-136) is not a failure |
| SENSOR DEGRADED | advisory | a valid group has a failed or invalid lane, or any input has a failed lane |
| MAINT MODE | advisory | maintenance mode |
| IBIT IN PROGRESS | advisory | IBIT running |
| ENG 1 STARTING, ENG 2 STARTING | advisory | engine in CRANK, LIGHTOFF or ACCEL |
| AP DISCONNECT | advisory | for 2 s after modes were dropped |
| FCC FAULT LOGGED | advisory | on the ground, not in maintenance, with logged faults and a fault in the table |
| ENG 1 RELIGHT, ENG 2 RELIGHT | advisory | engine relighting |
| ENG 1 OIL PRESS, ENG 2 OIL PRESS | warning | engine oil pressure low (section 6.8) |
| MGB OIL PRESS, MGB OIL TEMP | warning | main gearbox oil pressure low, oil temperature high |
| ENG 1 OVERSPEED, ENG 2 OVERSPEED | warning | N2 high, or the overspeed trip latched |
| ENG 1 OIL TEMP, ENG 2 OIL TEMP | caution | engine oil temperature high |
| ENG 1 CHIP, ENG 2 CHIP, MGB CHIP, TGB CHIP | caution | chip detector of that engine or gearbox |
| TGB OIL TEMP | caution | tail gearbox oil temperature high |
| FUEL LOW | caution | fuel below 50 kg, or a supply-tank low-level switch |
| FUEL 1 PRESS, FUEL 2 PRESS | caution | engine-inlet fuel pressure low |
| FUEL 1 FILTER, FUEL 2 FILTER | caution | fuel filter impending bypass |
| FUEL 1 PUMP, FUEL 2 PUMP | caution | boost pump of that side |
| XFER PUMP | caution | transfer pump of either side |
| FUEL LEAK | caution | fuel leak detection |
| VIBRATION | caution | any vibration detection |
| ACT FWD FAIL, ACT LEFT FAIL, ACT RIGHT FAIL, ACT TAIL FAIL | warning | ram jammed, no channel engaged, or in flight both bypasses open ([actuators-mce.md](actuators-mce.md) section 5) |
| ACT FWD DEGRADED, ACT LEFT DEGRADED, ACT RIGHT DEGRADED, ACT TAIL DEGRADED | caution | slide jammed, a bypass open with pressure, or a channel failed, halted, lost or force fighting; not with FAIL |
| FMS DISAGREE | caution | the lanes' flight management disagrees (section 5.9) |
| OBSTACLE | caution | closer to an obstacle than 15 m ([obstacle-avoidance.md](obstacle-avoidance.md)) |
| FMS NO PATH | caution | no path round the obstacles for the loaded route |
| FCS GND SPEED | advisory | airborne without usable air data: the forward-flight mode is selected on ground speed less the last wind (section 4.3) |
| TAIL ROTOR | warning | tail rotor drive failure latched, or tail gearbox speed confirmed below the rotor speed ([tail-rotor-failure.md](tail-rotor-failure.md)) |
| AUTOROT LAND | caution | the flight computers command the engines to idle after a tail rotor drive failure: automatic autorotative landing |
| HOVER UNAVAIL | advisory | airborne with the tail rotor drive failure latched: HOVER, AUTO T/O and AUTO LAND as a hover landing are refused |

SENSOR DEGRADED is also raised by a drive-train, engine-monitoring or fuel sensor detection. The
drive-train alerts need the engine status to be available (`fcs_drivetrain.c:fcs_dt_cas`); the
actuator alerts are set by `fcs_act_health.c:fcs_act_cas`. Requirement: HLR-FCS-072, Table 1.

That is 73 messages here; with the ten of the electrical power system
([electrical-power.md](electrical-power.md)), BELOW MSA of the flight management and the two of
the backup control unit, BACKUP FCS and BACKUP FCS FAIL ([backup-fcs.md](backup-fcs.md)), the
table has 86: 20 warnings, 51 cautions and 15 advisories. DUAL ENG OUT is not shown for engines at idle by the command of the flight computers
(AUTOROT LAND is). The list sent to the display is
sorted warnings first, then cautions, then advisories, at most 16 at a time (`FCS_CAS_MAX`).

### 7.6 Master warning, master caution and aural alert

`fcs_health.c:cas_alerting` (commit ed5cd9f) gives each warning and caution an
*acknowledged* flag:

```mermaid
stateDiagram-v2
    [*] --> Off
    Off --> Unacknowledged: condition true, warning or caution
    Off --> Acknowledged: condition true, advisory
    Unacknowledged --> Acknowledged: MASTER WARNING or MASTER CAUTION lamp pressed
    Unacknowledged --> Off: condition false for CAS_OFF_DELAY, inhibited or replaced
    Acknowledged --> Off: condition false for CAS_OFF_DELAY, inhibited or replaced
```

- *Off-delay* (`fcs_health.c:cas_hold`, HLR-FCS-336): an alert stays in its state, listed, for
  CAS_OFF_DELAY (1 s) after its condition clears, so a condition at the edge of its threshold does
  not make the message, the lamp and the voice come and go; a condition back within it continues
  the alert without a new annunciation. There is no on-delay: an alert is listed in the run its
  condition becomes true. An inhibited alert (HLR-FCS-073) goes at once, and so does an alert
  replaced by another: an actuator's DEGRADED by its FAIL, FCS DEGRADED and FCS DIRECT by each
  other.

- The MASTER WARNING lamp is lit while any warning is unacknowledged, the MASTER CAUTION lamp while
  any caution is. Pressing a lamp acknowledges all the alerts of its level.
- The *aural alert* is the first unacknowledged warning in table order (sent as its number + 1, 0
  for none).
- P2 writes the lamps and the aural alert straight to the hardware every fault-management frame
  (80 Hz), not through P3,
  so they do not depend on the DAL D partition. In the simulator a lamp is lit if any running lane
  lights it (`sim/world.c:annunciators`).

### 7.7 Maintenance and rigging

Maintenance mode (`fcs_maint.c:fcs_maint_step`) needs the maintenance switch, PBIT passed, no IBIT,
and the interlocks of `fcs_maint.c:interlocks`: on the ground, rotor below 5 %, both engines OFF.
In maintenance mode, *rigging* (`rig <servo> <position>`) drives one servo to a position for
adjustment, and the fault log can be cleared. As described in section 2.1, P0 applies P2's servo
drive only if its own voted data agree that the aircraft is on the ground with the rotor stopped.

## 8 Simulator model

The simulator (`sim/`) runs the three lanes' real flight software against a helicopter model:
*software in the loop* (SITL). It is a test tool, not flight software. This section gives the
equations so that you can tell a control problem from a model artefact.

### 8.1 Integration

`sim/world.c:world_step` advances everything by one AZOS tick, 625 µs (1600 steps per second): it
runs one tick of each lane, delivers the CCDL messages, applies the relays and the engine
interface, updates the weather (`sim/world.c:env_step`), and then steps the model
(`sim/heli.c:heli_step`). After a start or reset the aircraft is held in place until every
powered lane has engaged (or a time-out). The rigid body is integrated with a
semi-implicit Euler step (velocities first, then attitude and position with the new rates):

$$\dot u = F_x/m - qw + rv, \qquad \dot v = F_y/m - ru + pw, \qquad \dot w = F_z/m - pv + qu$$

$$I_{xx}\dot p = L - (I_{zz} - I_{yy})qr, \quad I_{yy}\dot q = M - (I_{xx} - I_{zz})pr, \quad I_{zz}\dot r = N - (I_{yy} - I_{xx})pq$$

with Euler-angle kinematics for φ, θ, ψ. Mass 2700 kg; I_xx 1800, I_yy 7000, I_zz 6000 kg m²
(assumed: no EC135 inertias are published; I_xx is close to the Bo 105's 1803 kg m² at 2200 kg).
The values of this section were mapped to EC135 data; the sources, the comparison and what is
still different are in [flight-model-validation.md](flight-model-validation.md).

### 8.2 Atmosphere

`sim/world.c:atmosphere` (ISA with a field temperature and elevation):

$$\delta = (1 - 2.25577\times10^{-5}\,(h_{field} + h))^{5.25588}, \qquad \theta = \frac{T_{field} + 273.15 - 0.0065\,h}{288.15}, \qquad \sigma = \delta/\theta$$

δ, θ and σ are the pressure, temperature and density ratios to ISA sea level; the base of the
power is clamped to 0.2..1.2. The *density altitude* shown to the user is
$44\,330.8\,(1 - \sigma^{0.234969})$ m (`sim/commands.c:sim_density_altitude`).

### 8.3 Wind, turbulence, gusts, shear and microburst

- **Mean wind and shear** (`sim/world.c:env_step`): the 10 m wind times $(h/10)^{n}$, with $h$
  clamped to 1..300 m, the exponent $n$ to 0..0.5 and the factor to at most 2.5.
- **Turbulence** (`sim/heli.c:heli_step`): a first-order Gauss-Markov process per axis with
  σ = 2.5 m/s × intensity (half that vertically) and time constants 3 s (horizontal) and 1.5 s
  (vertical).
- **Gusts** (`env_step`): 1-cosine gusts, $g(t) = \tfrac12(1 - \cos(2\pi t/T))$, lasting 1.5 to
  4 s, with a peak of 50 to 100 % of the set amplitude, blowing downwind ±30°, with a vertical part
  of up to ±20 % of the peak. The gaps between gusts are random (exponential, with the set mean
  period, at least 0.5 s).
- **Microburst** (`sim/world.c:microburst`): with $x = r/R$ (R at least 50 m), a downdraft
  $V e^{-x^2}\,\text{clamp}(h/150, 0, 1)$ and a radial outflow
  $1.5\,V\,x\,e^{(1-x^2)/2}\,e^{-h/400}\,\text{clamp}(0.4 + h/50, 0.4, 1)$. Flying through it gives
  a head wind, then a downdraft, then a tail wind.

The weather presets (`sim/commands.c:env_preset`):

| Preset | Settings |
|---|---|
| breezy | wind 270° 8 m/s, turbulence 0.15, shear 0.14 |
| gusty | wind 250° 12 m/s, turbulence 0.35, shear 0.14, gusts 8 m/s every 6 s, cloud 0.6 at 900 m |
| storm | wind 230° 16 m/s, turbulence 0.6, shear 0.16, gusts 10 m/s every 5 s, visibility 3000 m, cloud base 400 m cover 0.95, rain 0.8, 17:00 |
| hot_high | 30 °C, field elevation 2000 m, wind 200° 3 m/s |
| fog | visibility 400 m, cloud 120 m cover 1, 8 °C, wind 090° 2 m/s, 08:00 |
| night | 22:30, 10 °C, cloud 0.1 |
| cold | −25 °C, wind 340° 6 m/s, cloud 0.3 |

### 8.4 Main rotor

`sim/heli.c:evaluate`. The swashplate servos are decoded into collective θ₀ (0 to 18°),
longitudinal cyclic B₁ (±10.9°) and lateral cyclic A₁ (±7.5°), the EC135's 21.8° and 15° ranges.
Air velocities are taken at the hub, 1.5 m above the reference point. The rotor turns
anticlockwise seen from above, at 395 rpm (41.36 rad/s) at 100 % NR.

**Thrust** (blade-element theory), with tip speed ΩR, advance ratios $\mu_x = u_h/\Omega R$,
$\mu_y = v_h/\Omega R$, climb speed $V_c$ and induced velocity $v_i$:

$$\lambda = \frac{v_i + V_c}{\Omega R}, \qquad C_T = \frac{\sigma a}{2}\left[\theta_0\left(\frac13 + \frac{\mu^2}{2}\right) - \frac{\lambda}{2}\right], \qquad T = C_T\,\rho A (\Omega R)^2$$

with solidity σ = 0.0724, lift slope a = 5.6 /rad.

**Blade stall.** The blade loading $C_T/\sigma$ cannot exceed McHugh's boundary,
$(C_T/\sigma)_{max} = 0.153 - 0.11\,\mu$ (at least 0.08; McHugh's line from μ 0.1 to 0.4 within
0.004). Above 85 % of it the loading levels off smoothly, and beyond the boundary it drops by up to
25 % (deep stall). The stall depth $s = (C_T/\sigma - 0.85\,(C_T/\sigma)_{max})/(C_T/\sigma)_{max}$
(at most 2) adds profile drag; past the boundary itself ($s > 0.15$) it adds, in forward flight, a
nose-up and roll-left moment $0.15\,\min(s - 0.15, 0.5)\,\min(\mu/0.2, 1)\,T R$ (retreating-blade
stall), and the flapping follows the lift the blades still carry. A 35 deg turn at 97 kt stays at
the onset. With the rotor speed low, the same collective gives a higher blade loading: the rotor stalls,
its drag rises and the speed falls faster. This is what makes a double engine failure with the
collective held unrecoverable.

**Induced velocity (inflow).** The target is found by Newton iteration of Glauert's momentum
theory, $v = v_h^2 / \sqrt{V_{hor}^2 + (V_c + v)^2}$ with $v_h = \sqrt{T/(2\rho A)}$. In a descent
slower than $0.95\,v_h$ horizontally it is replaced by Johnson's *vortex ring state* model (NASA
TP-2005-213477, tables 3 and 4, `sim/heli.c:vrs_inflow`): the inflow rises above momentum theory
from a descent of $0.2\,v_h$, peaks at $1.25\,v_h$ near $1.5\,v_h$ of descent, and joins the windmill
state beyond $2\,v_h$. At a fixed collective the thrust first rises with the descent rate and then
falls; descending faster then needs more collective, and more collective makes it worse. In
*ground effect* (hub below 4R) the induced velocity is reduced by Hayden's flight-test fit,
$1 - 1/(0.9926 + 0.0379\,(2R/z)^2)$, faded out with $1/(1 + (V_{hor}/v)^2)$, at most 50 %. The
actual $v_i$ follows the target with a 0.1 s lag (*dynamic inflow*).

**Flapping.** The disc tilts relative to the shaft, forward ($\beta_f$) and right ($\beta_r$):

$$\beta_{f,ss} = B_1 - \mu_x\,\frac{\tfrac83\theta_0 - 2\lambda}{1 - \mu^2/2} + \frac{16}{\gamma}\,\frac{q}{\Omega} + \frac{p}{\Omega}, \qquad \beta_{r,ss} = A_1 - \mu_y\,\frac{\tfrac83\theta_0 - 2\lambda}{1 - \mu^2/2} - \frac{16}{\gamma}\,\frac{p}{\Omega} + \frac{q}{\Omega}$$

clamped to ±0.25 rad, followed with a lag $\tau_f = 16/(\gamma\Omega)$ (0.053 s at 100 % NR), with Lock
number γ = 7.35. The middle term is the *blow-back* of the disc in forward flight; the $16/\gamma$
term makes the disc lag behind a pitching or rolling shaft, which is the rotor's natural damping;
the last term is the gyroscopic cross-coupling of a rotor turning anticlockwise (Padfield,
section 3.2): a roll rate tilts the disc in pitch and a pitch rate tilts it in roll.

**Forces and moments.** The thrust acts along the disc normal
$(\sin\beta_f,\ \sin\beta_r,\ -\cos\beta_f\cos\beta_r)$ at the hub; the hub stiffness adds a moment
$K_{hub}\,(NR/100)^2$ per radian of tilt ($K_{hub}$ = 114 600 N m/rad, the EC135's 2000 N m/deg)
in roll and pitch.

**Power.** Induced $\kappa T v_i$ (κ = 1.15), profile
$\tfrac{\sigma\delta}{8}\rho A(\Omega R)^3(1 + 4.65\mu^2)$ with
$\delta = 0.011 + 38.66\,C_T^2$ plus the stall drag, and the work of the rotor force on the air
($\mathbf F \cdot \mathbf v_h$).

### 8.5 Tail rotor

A ducted fan (Fenestron) 6 m behind and 1 m above the reference point:

$$T_{tr} = \sigma_{atm}\left[250\,(NR/100)^2\,\theta_{tr} - 120\,v_{ty}\,(NR/100)\right], \qquad \theta_{tr} = 7° - 18° \times \text{pedal}$$

where $v_{ty}$ is the sideways air speed at the tail. The fan blades stall: above 85 % of
3800 N (times $\sigma_{atm}(NR/100)^2$) the thrust levels off, either way, and its profile power
rises. Its power is $1.2\,|T|\sqrt{|T|/(2\rho A_{tr})} + 8000\,(NR/100)^3$ W (76 kW in the hover at
2700 kg). The fin is cambered (8°), so that in cruise it carries most of the anti-torque and the fan
little (13 kW at 60 m/s). A *tail rotor drive failure* (`fault tr drive`) breaks the shaft: the
fan runs down with a time constant of 0.4 s (`HELI_TR_RUNDOWN_S`), its thrust and power go with
the square and the cube of its speed, and the tail gearbox output speed sensor (in % of its speed
at 100 % NR) shows it. With no fan thrust the main rotor torque yaws the aircraft nose left; the
side drag of the boom and fin, $-630\,\sigma_{atm}\,r|r|$ N m, holds the spin at a finite rate. In
cruise the fin alone holds the heading with a sideslip. What the flight computers do then is in
[tail-rotor-failure.md](tail-rotor-failure.md).

### 8.6 Fuselage and tail surfaces

Fuselage drag $-\tfrac12\rho S\,v|v|$ per body axis (1.4 m² forward, 8 m² sideways, 10 m² vertical).
The horizontal stabiliser (1.35 m², 5.5 m arm) and the fin (1.26 m², 6 m arm, 8° camber) give lift
$\tfrac12\rho V^2 S\,a\,\alpha$ (a = 3.5 /rad, α clamped to ±0.4 rad), faded in between 5 and 15 m/s;
the stabiliser sees 40 % of the angle of attack, the rest being cancelled by the rotor downwash.
They give pitch and yaw stability in forward flight. The fuselage itself is unstable in pitch and
yaw: its Munk moments are $K\,\tfrac12\rho V^2 \sin(2\alpha)/2$ with $K$ = 6 m³ in pitch and
12 m³ in yaw.

### 8.7 Rotor speed

$$I_R\,\dot\Omega = Q_{eng} - \frac{P_{rotor} + P_{tr} + P_{acc}}{\Omega} - (20 + 2\Omega)$$

with $I_R$ = 1150 kg m², accessory power 15 kW at 100 % NR, and a friction torque. $I_R$ is fitted
to the AAIB report on G-SPAO: after a double engine failure at 40 kt with the collective held, the
rotor speed falls to 60 to 70 % in 2 to 3 s (section 3 of
[flight-model-validation.md](flight-model-validation.md)). The engine torque goes through a
*freewheel*: engines can drive the rotor but never brake it. Its reaction yaws the fuselage, which
the tail rotor balances.

#### 8.7.1 Rotor brake

A caliper on a disc of the main rotor drive, worked from a lever in the cockpit
(`sim/drivetrain.c`, `rbrk_step`; constants `DT_RBRK_*` in `params/sim_drivetrain.ini`). The
brake torque adds to the friction term above, so it slows the rotor and, once stopped, holds it
against any engine torque below it:

$$Q_{brk} = Q_{max}\,a\,f(T)\,(0.6\text{ if damaged}), \qquad C\,\dot T = Q_{brk}\,\Omega - C\,\frac{T - T_{oat}}{\tau_c}$$

- $a$, the pad application, follows the lever with a 0.5 s lag; $Q_{max}$ = 350 N m on the main
  rotor shaft.
- $f(T)$ fades linearly from 1 at 400 °C to 0.3 at 700 °C; the disc and pads ($C$ = 540 J/K,
  $\tau_c$ = 600 s) are damaged at 350 °C (a latch, cleared by `fault clear`) and destroyed at
  650 °C (no torque).
- With both engines off and the brake applied at 45 % NR the rotor stops 23 s later, the disc at
  about 136 °C; free, the rotor takes 43 s from 100 % to 10 %. Airbus gives 20 to 40 s from 50 %
  NR (AAIB bulletin AAIB-28975).
- Applied at 100 % NR with the engines at FLY, the governor holds the rotor against the brake:
  the disc is damaged after 13 s and the pads destroyed after about 25 s.
- The reaction of the brake on the fuselage (a yaw moment) is not modelled.

The lever reaches the lanes as two contacts (released, applied: HLR-HAL-103); the lanes vote it
(HLR-FCS-407), raise ROTOR BRAKE when it is applied with an engine switched on or running, above
50 % NR or in flight (HLR-FCS-408), and inhibit the engine starts while it is applied on the
ground (HLR-FCS-409; the engine control units take the same inhibit, HLR-FCS-400).

### 8.8 Engines

`sim/heli.c:engines_step` models each engine on *corrected* parameters, so that the same map works
at any altitude and temperature:

$$w_c = \frac{w_f}{\delta\sqrt\theta}, \qquad N1_{ss} = \sqrt\theta\,(33 + 81\,w_c)$$

N1 follows $N1_{ss}$ with a lag of 0.5 s (rising) or 0.7 s (falling) while lit. The starter adds
15 % (or holds at least 25 % unlit). With $x = (N1/\sqrt\theta - 62)/38$:

$$P = \delta\sqrt\theta \times 480\ \text{kW} \times \begin{cases} x^{1.8} & x \le 1 \\ 1 + 1.22\,(x - 1) & x > 1 \end{cases}$$

The slope above 100 % N1 matches the Arrius 2B2's OEI ratings (E.029). The turbine outlet
temperature is

$$TOT_{ss} = 300 + 600\,w_c\sqrt{100/N1_c} + 0.713\,\max(N1_f - 88.1, 0)^2 \text{ (corrected, °C)}, \text{ lag } 1.2\ \text{s}$$

where $N1_f = 33 + 81\,w_c$; the last term puts the TOT limits (897, 994 and 1024 °C) at the
power of the take-off, 2 min OEI and 30 s OEI ratings at sea level. Torque is
$100\,(P/\Omega_e)/(P_{100}/\Omega_0)$ % with $P_{100}$ = 410.7 kW: 100 % torque is 665 N m at
5898 rpm of the engine output shaft (Doleschel and Emmerling, The EC135 Drive Train, ERF 2007). The transmission limits (78 % each AEO
for take-off, 128 % OEI for 30 s) then come out at the EC135 gearbox ratings (2 × 320 kW,
526 kW). The engine lights with fuel, ignition and N1 above 10 %, and flames out below a fuel
demand of 0.03. Hot and hung starts and flame-outs can be injected. A hot or high day (small
δ√θ) gives less power at the same N1 and a higher TOT.

### 8.9 Hydraulics and servos

`sim/heli.c:actuators_step`: each gearbox pump gives $207 \times \text{clamp}((NR - 30)/30, 0, 1)$
bar, with a 0.3 s lag; the auxiliary pump, when P2 commands it (IBIT, rigging), holds system 1 at
at least 180 bar.

The four actuators are modelled by `sim/actuator.c` (`act_sys_step`; `sim/world.c:world_start`
sets `heli_in_t.act_external`): the three swashplate servos are tandem electro-hydraulic servo
actuators, each driven by a direct-drive valve with one coil per lane, and the tail actuator is
an electromechanical actuator with one winding set per lane. Each lane's MCE channel closes its
own position loop on its own sensors, and the three channels' forces add on the valve or the
motor. The model covers the coils, power stages, valve slides, rams, loads, temperatures and the
failure modes of [actuators-mce.md](actuators-mce.md) sections 1 and 6. (The first-order servo
of `actuators_step`, a 25 ms time constant and a rate limit of 2 per second with both hydraulic
systems and 1.2 with one, now serves only the model's own tests, which run without the actuator
model.)

### 8.10 Ground contact and crash detection

The ground is the terrain under each contact point: a height grid about the simulator's origin
when one is installed for it (`sim/terrain.c`, bilinear between grid points, built by
`tools/build_terrain.py`), otherwise flat at the origin's elevation. The same heights feed the
radar altimeter and the wind near the ground. Four skid points are springs and dampers (100 kN/m, 8 kN s/m) with friction
$\min(20\,000\,v_t,\ 0.6\,N)$. Weight on wheels is a skid force above 1000 N. Two hard points (tail
and nose) detect a strike. `sim/heli.c:heli_step` declares a crash for:

| Crash | Condition |
|---|---|
| Hard landing | touchdown faster than 3.5 m/s down |
| Touchdown too fast | touchdown above 15 m/s ground speed |
| Touchdown attitude | touchdown with more than 20° of bank or pitch |
| Dynamic rollover | more than 18° of bank on the ground |
| Fuselage or tail strike | a hard point below the ground |
| Main rotor strike | rotor tip within 0.3 m of the ground with NR above 10 % |
| Ground impact | reference point 0.5 m below the ground |
| Structural overspeed | true airspeed above 95 m/s |
| Overstress | airborne load factor above 3.5 g or below −1 g |
| Rotor overspeed | NR above 125 % |

### 8.11 Trim

`sim/heli.c:trim` solves for the collective, cyclic, pedal, pitch and bank that zero all six
accelerations (Newton iteration with a numerical Jacobian, `solve6`), and `heli_start` uses it
to start in a trimmed hover or cruise. `heli_reset` offers ground, hover (30 m) and cruise (300 m,
40 m/s).

**Analysis: trim table** (2700 kg, ISA sea level, no wind; `build/fdm_probe trim`, the same
trim as `heli_start`):

| Condition | Collective | Lon | Pedal | Pitch | Bank | Power | Torque per engine | Fenestron |
|---|---|---|---|---|---|---|---|---|
| Hover, 30 m | 0.54 | 0.00 | −0.02 | 0.0° | −3.3° | 545 kW | 66 % | 76 kW |
| Hover, 2 m (ground effect) | 0.48 | 0.00 | 0.06 | 0.0° | −2.7° | 444 kW | 54 % | 58 kW |
| 10 m/s | 0.51 | 0.08 | 0.02 | −0.2° | −2.9° | 480 kW | 58 % | 64 kW |
| 20 m/s | 0.43 | 0.15 | 0.14 | −0.7° | −2.3° | 365 kW | 44 % | 40 kW |
| 30 m/s | 0.40 | 0.22 | 0.21 | −1.6° | −2.1° | 313 kW | 38 % | 27 kW |
| 40 m/s | 0.39 | 0.29 | 0.26 | −2.7° | −2.2° | 311 kW | 38 % | 19 kW |
| 50 m/s | 0.40 | 0.39 | 0.30 | −4.1° | −2.6° | 348 kW | 42 % | 14 kW |
| 60 m/s | 0.43 | 0.51 | 0.31 | −5.7° | −3.3° | 423 kW | 52 % | 13 kW |
| 70 m/s | 0.47 | 0.66 | 0.29 | −7.3° | −4.3° | 540 kW | 66 % | 13 kW |

The power falls from hover to a minimum near 35 m/s (70 kt, the EC135's best rate of climb speed
is 65 kt), then rises with drag. The small left bank in the hover balances the tail rotor's sideways thrust. The hover
collective, 0.54, is close to 0.5: the pedal feedforward is zero there, and in DEGRADED or DIRECT
law, where the lever sets the collective directly, a lever at mid-travel is close to the hover.

### 8.12 The backplane

`sim/world.c` connects the lanes to the model like an aircraft's wiring:

- **Sensors** (`world.c:lane_sensors`): each lane reads its own sensor units, with the error
  models of [noise-models.md](noise-models.md) (`sim/sensors.c`: noise, bias, drift, scale
  factor, lag, vibration, dropouts), the drive-train and fuel sensors (`sim/drivetrain.c`), the
  cockpit and the uploaded route, and then any injected sensor fault (freeze, bias, noise,
  hardover, invalid, drift).
- **Buses** (`sim/devices/buses.c`, `buses_lane_pre` and `buses_step`): the values travel to the
  lane as ARINC 429 words, CAN frames, SPI and I2C transfers and discretes, with their timing,
  error checks and injected bus faults ([avionics-buses.md](../icd/avionics-buses.md) section 1).
- **CCDL** (`sim/devices/dev_ccdl.c`): each lane's RS-422 UART moves at most 625 bytes per tick
  to the other lanes' receivers, which read them at their next tick; injected faults corrupt,
  lose or add bytes (the babble fault among them).
- **Relays and actuators** (`world.c:relays_and_servos`): section 2.7. A lane's relay is the
  engage discrete of its MCE channels in the actuator model; the hardover lane fault makes the
  lane send a wrong but well-formed position command to the first actuator
  (`sim/devices/dev_can.c`).
- **Engine interface** (`world.c:engine_commands`): the median fuel demand of the running lanes
  (the mean of two, or the single one), and each on/off command by at least half of them.
- **Lamps** (`world.c:annunciators`): a lamp is lit if any running lane lights it.

## 9 Verification

The control laws and logic are verified by unit tests and closed-loop scenario tests (see
[docs/do178c/SVCP.md](../do178c/SVCP.md); the trace from requirement to test is in
[docs/do178c/trace-matrix.md](../do178c/trace-matrix.md)).

| Area | Tests |
|---|---|
| Control-law equivalence and behaviour | `tests/unit/test_fcs.c`: `t_claw_normal_agree`, `t_claw_degraded_agree`, `t_claw_direct`, `t_claw_ground`, `t_claw_equalize`, `t_claw_limits_and_mixing`, `t_claw_heave_limit_backcalc`, `t_claw_rigging`, `t_claw_transition_fade` |
| Pull through the soft stop and back (HLR-FCS-200, 201, 246) | `tests/scenarios/test_cue_scenarios.c`: `s_cue_power_limit_climb`, `s_cue_pull_through_stop_nr_settles`; `tests/scenarios/test_safety_scn.c`: `s_hot_high_pull_and_back`; `tests/unit/test_safety.c`: `t_heave_limit_gives_back` |
| Voting and CCDL | `t_vote_value`, `t_vote_angle`, `t_vote_majority`, `t_ccdl_receive_checks`, `t_vote_inputs_monitored` |
| Start-up and engines | `tests/scenarios/test_scenarios.c`: `s_power_up`, `s_engine_start`, `s_rotor_governing`, `s_engine_hung_start`, `s_flight_idle_floor`, `s_hot_and_high` |
| Flying | `s_takeoff_and_hover`, `s_hover_hold_in_wind`, `s_translational_rate`, `s_cruise_speed_and_heading`, `s_auto_hover_from_cruise`, `s_start_anywhere`, `s_gusts_and_shear`, `s_microburst` |
| Redundancy | `s_lane_hardover`, `s_lane_halt`, `s_lane_power_cycle_and_reset`, `s_single_sensor_bias`, `s_attitude_loss_reversion`, `s_ccdl_babble` |
| Engine failures | `s_one_engine_inoperative`, `s_engine_relight`, `s_autorotation_entry`, `s_blowout_low_hover`, `s_tail_rotor_drive_failure`, `s_timed_and_random_failures` |
| Tail rotor drive failure and autorotative landing (HLR-FCS-230 to 239) | `tests/scenarios/test_safety_scn.c`: `s_tr_cruise`, `s_tr_hover`, `s_tr_climb_out`, `s_tr_mission`, `s_tr_no_nuisance`, `s_autorotative_landing`; `tests/unit/test_safety.c`: `t_tail_evidence`, `t_tail_vote_and_response`, `t_claw_yaw_off`; pass criteria in [tail-rotor-failure.md](tail-rotor-failure.md) section 8 |
| Health and alerting | `s_master_warning_caution`, `s_ibit`, `s_fault_log_survives_power_cycle` |
| Maintenance and partitioning | `s_maintenance_and_rigging`, `s_maintenance_interlocks`, `s_health_partition_cannot_drive_servos_in_flight` |
| Scenario library | `s_scenario_library` (every scenario in `scenarios/` is flown) |
| Flight management and missions (section 5.9) | `tests/unit/test_fms.c` (15 cases: route CRC and checks, geometry, L1, turns, profiles, agreement, equalisation, sequencing, gates, OEI, navigation monitoring, aerodrome elevation); `tests/scenarios/test_missions.c`: `s_route_rejection`, `s_fms_equalisation`, `s_mission_calm`, `s_mission_wind`, `s_mission_go_around`, `s_mission_oei`, `s_mission_pilot_override`, `s_agl_elevated_field`, `s_ap_cruise_sideslip` |
| Tactile cues (section 5.8) | `tests/unit/test_cue.c`; `tests/scenarios/test_cue_scenarios.c` |
| Drive train, fuel and N2 protection (section 6.8) | `tests/unit/test_drivetrain.c`; `tests/scenarios/test_drivetrain_scn.c` (ten cases, from `d_no_false_alerts` to `d_vibration`) |
| Actuators and MCE channels (section 2.7) | `tests/unit/test_act.c`; `tests/scenarios/test_act_scenarios.c` (eleven cases, from `s_act_nominal_force_fight` to `s_act_ibit_channels`) |
| Sideslip estimate and coordinated flight in wind (section 5.5, HLR-FCS-243 to 245) | `tests/unit/test_safety.c`: `t_slip_side_force_balance`, `t_slip_wind_estimate`, `t_yaw_sideslip_feedback`, `t_nav_holds_track`; `tests/scenarios/test_safety_scn.c`: `s_coord_cross_wind_cruise`, `s_coord_mission_cross_wind`; `tests/scenarios/test_missions.c`: `s_ap_cruise_sideslip` |
| Forward-flight law on airspeed (section 4.3, HLR-FCS-240 to 242) | `tests/unit/test_safety.c`: `t_fwd_mode_airspeed`, `t_fwd_mode_fallback`, `t_trc_tail_wind_range`, `t_turn_coordination_speed`, `t_vrs_cue_airspeed`, `t_law_speed_fault_and_alert`; `tests/scenarios/test_safety_scn.c`: `s_law_head_wind`, `s_law_tail_wind`, `s_law_air_data_lost` (20 m/s head and tail winds) |
| Sensor errors, conditioning and navigation monitors | `tests/unit/test_noise.c`; `tests/scenarios/test_noise_scn.c` ([noise-models.md](noise-models.md) section 6) |
| Avionics buses and CCDL message checks | `tests/unit/test_buses.c`; `tests/scenarios/test_bus_faults.c`: `b_nominal`, `b_fault_injection`, `b_busoff_recovery`, `b_fault_log_records`, `b_ccdl_message_checks` |
| Kernel services (schedule, ports, health monitor, memory regions, CBIT, fault log, host clocks) | `tests/unit/test_azos.c`, `tests/unit/test_azos_os.c` |
| BIT, fault codes and fault records | `tests/unit/test_bit.c`, `tests/unit/test_fcs_faults.c` |
| Parameter database and fault catalogues | `tests/unit/test_params.c` (every generated parameter's value and range, the fault catalogues) |

## 10 Known inconsistencies

There are none open. The table records what the checks of this document against the code found
and how each was resolved: by a change to the code (with the test that covers it), or by a change
to a document where the code was right.

| Where | What was found | Resolution |
|---|---|---|
| `apps/fcs/include/fcs_types.h`, `AX_FLARE` | an axis mode for the flare was defined but never set: the flare keeps the pitch mode and bounds θ_cmd (section 5.7) | code: `AX_FLARE` removed, the flare documented on the enumeration (LLR-FCS-GUI-019). Test: compile-time checks in `sim/sitl_main.c` that each status name table has one name per value of its enumeration (phase, law, engine state, start abort, lane state, axis, yaw and heave modes), so a mode added or removed without its name no longer builds; unit and scenario suites unchanged |
| `sim/sitl_main.c`, status field `armed` | the ground-station protocol has an `armed` list of modes, always sent as `[]` | document: every AZOS autopilot mode engages when its button is pressed, there is no armed (waiting to capture) state; the field is kept for display compatibility and documented as always empty ([ground-station-protocol.md](../icd/ground-station-protocol.md)) |
| `docs/icd/ground-station-protocol.md`, example | showed the lane `impl` as "float, parallel PID" | document: the example now shows "float, parallel PI, forward Euler", lane A's name without its "A: " tag, as the simulator sends it |
| `apps/fcs/lanes/claw_a.c`, gain comment | referred to a section of SDD-LLR.md that does not exist | code comment: already corrected on `develop` (it cites section 3.8 of this document) |
| `fcs_lane_state_t` | LS_OFF, LS_BOOT and LS_HALTED are never set by the flight software for itself | document: they are observer states (section 2.7); the simulator now reports them through the same name table as the other states (`lane_state_name`), and their numeric codes stay because they are part of the CCDL state byte |
| sections 2, 5, 6, 7 and 8 of this document | the schedule, health-monitor rules, ports, CCDL messages, vote groups, autopilot modes, PBIT timing, CBIT sources, crew alerts, engine monitoring and simulator backplane had changed with the features merged since commit 573c173 (flight management, tactile cues, drive train, actuators and MCE, noise models, avionics buses, RTOS services) | document: those sections rewritten from the code at commit 5e6d96e; section 5.9 added |
| NVM fault log after pull request #55 (layout version 3) | `FCS_NVM_AZOS_LOG_ADDR` said the FCS log ends at byte 6207; HLR-FCS-062 and HLR-FCS-214 gave 256 records of 20 bytes (layout version 2); section 7.4 said 256 records | document: the log ends at byte 5663 (200 records of 28 bytes from byte 64, with the site of the detection); HLR-FCS-062, HLR-FCS-214, section 7.4, fault-catalogue.md and the layout parameters name layout version 3 |
| `docs/icd/ground-station-protocol.md`, `status` example | the example held `...see "OS view"...` placeholders, so it was not valid JSON and the glossary printed an error in place of its status table | document: the `os` and `bit` objects are shortened to valid JSON; the glossary lists the 106 status fields again |
| `docs/design/heli-model.md`, design eye | gave `AIRCRAFT.EYE` (1.42, 0.18, 0.38) as body axes; that triple is the ground station's frame (forward, up, right) | document: body (1.42, 0.38, -0.18), as `IG_EYE_*` and cigi-ig.md |
| `tools/gen_glossary.py`, curated constants | held descriptions of `heli.c`, `world.c`, `sitl_main.c`, `server.c` and `commands.c` defines that are now parameters with their own descriptions | tool: the 70 stale descriptions removed; the glossary output is unchanged |

## 11 Functions described in their own documents

Several functions that the control laws depend on have their own design documents. This section
says where each one meets this document.

**Sensor error models and input filters** ([noise-models.md](noise-models.md)). The simulator
gives every sensor the errors of a real unit (section 8.12), and P0 conditions the inputs before
the cross-lane exchange (`fcs_cond.c`, section 3 of that document). The filters that sit inside
the feedback loops of section 3 are the IMU's own 66 Hz second-order low-pass and the 4/rev notch
on the body rates; the accelerometer low-pass feeds only the navigation filters, and the
inceptor median and 8 Hz low-pass shape only the pilot's command.

**Analysis: filter and transport lag in the attitude loops.** The closed-loop poles of section 3.8
put the pitch loop at about 4 rad/s and the roll loop at up to 8 rad/s, with lags of 25 to 50 ms
neglected. At those frequencies the 4/rev notch (Q = 3 at 26.4 Hz) adds 0.5° (4 rad/s) and 0.9°
(8 rad/s) of phase lag, and the IMU's low-pass a group delay of √2 / (2π × 66 Hz) = 3.4 ms. The
attitude reaches the lane as ARINC 429 words every 10 ms with a 2 ms latency budget, so it is at
most 12 ms old when it is read; 12 ms is 2.8° at 4 rad/s and 5.5° at 8 rad/s. Together these are
less than the lags the pole analysis already neglects. The inceptor filters (one frame for the
median of three, √2 / (2π × 8 Hz) = 28 ms for the low-pass) delay the pilot's command by about
34 ms; they are outside the stabilisation loops and set the direct-law response delay.

**Avionics buses** ([avionics-buses.md](../icd/avionics-buses.md)). Each lane reads its sensors
over its own buses: AHRS, air data, radar altimeter and GNSS on ARINC 429, the actuators on CAN-A,
the engine, drive-train, fuel and mission data units on CAN-B (ARINC 825 with end-to-end
protection), the IMU, inceptor ADC and magnetometer on SPI, and the board devices on I2C; the CCDL
is an RS-422 HDLC link with CRC-32. The buses sit between the sensors and the `input` process of
P0 (tick 0, section 2.2): `input` reads what the HAL drivers have received, and the ICD gives each
message's latency budget ("age", 2 to 10 ms for the ARINC 429 labels, 2 to 5 ms on CAN). The
sensor message then crosses the CCDL in the same minor frame. The HAL's own bus monitors, fault
codes and CBIT are in sections 8 and 9 of the ICD.

**Tail rotor drive failure** ([tail-rotor-failure.md](tail-rotor-failure.md)). Detection from
the tail gearbox speed and the yaw response, voted across the lanes; the yaw loop of the three
control laws switched off (integrator zero, tail servo command at mid-travel, faded as a law
change, section 3.6); flight on the fin between 52 and 65 m/s with the track held and the
collective limited by the sideslip (sections 5.5 and 5.8); the engines to idle (section 6.4) and
the automatic autorotative landing (section 5.7); the alerts TAIL ROTOR, AUTOROT LAND and HOVER
UNAVAIL (section 7.5).

**Flight management and missions.** Section 5.9 and the FMS row of section 4.5. The route upload
and the cross-lane FMS messages are in [avionics-buses.md](../icd/avionics-buses.md) sections 3
and 4.

**RTOS services.** Sections 2.2 to 2.4 describe the kernel services the FCS uses: the schedule
and module schedules, the health-monitor rules, ports, memory regions, slack processes, CBIT and
the central fault log. How the host port measures execution time and the frame deadline is in
[os-timing.md](os-timing.md); the requirements are HLR-AZOS-001 to 073 in
[SRS-HLR.md](../do178c/SRS-HLR.md).

**Terrain and imagery.** The model's ground follows a terrain grid when one is installed for the
simulator's origin (section 8.10), so the radar altimeter, the skid contact and the wind near the
ground see real elevations. The flight software is not changed by it: it measures height above
ground with the radar altimeter and, above the radar's range, from the flight plan's aerodrome
elevation or the last learned ground elevation (section 5.6). The image generator that draws the
scene ([cigi-ig.md](../icd/cigi-ig.md), [google-tiles-budget.md](google-tiles-budget.md)) is
outside the flight software.

**Graphics and audio.** The ground station draws the displays and plays the aircraft sound and
the aural alerts; none of it feeds back into the flight software. The aural alert leaves P2 as a
number, the crew-alert message number plus one (section 7.6), and the simulator turns it into the
message text through the same table as the flight software (`fcs_cas_table`, in
`sim/sitl_main.c`), so the numbering cannot drift between the two.
