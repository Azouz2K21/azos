# Glossary and data dictionary

This page explains the words, abbreviations and variable names used in AZOS. It is written for
engineers who are new to helicopters, to flight control or to the project.

It has two parts:

- **Terms** (hand-written): what each word means in general, and what it means in AZOS.
- **Data dictionary** (generated from the code by `tools/gen_glossary.py`): every ground-station
  signal, every field of the status message, every structure field, every `#define` constant and
  every enumeration, with units and meanings taken from the source comments.

The design of the control laws, the engine control and the simulator is in
[control-law-design.md](control-law-design.md). The index of the design notes is in
[README.md](README.md).

**Numbers.** Gains, limits and thresholds in AZOS belong to its simulation model, not to a real
helicopter (see `docs/do178c/SRS-HLR.md`, section 1).

## Contents

1. [How to regenerate the data dictionary](#how-to-regenerate-the-data-dictionary)
2. [Units, axes and signs](#units-axes-and-signs)
3. [Helicopter and flight terms](#helicopter-and-flight-terms)
4. [Flight control terms](#flight-control-terms)
5. [Redundancy and fault tolerance terms](#redundancy-and-fault-tolerance-terms)
6. [Engine and FADEC terms](#engine-and-fadec-terms)
7. [RTOS terms (AZOS kernel)](#rtos-terms-azos-kernel)
8. [DO-178C and safety terms](#do-178c-and-safety-terms)
9. [Simulator and ground station terms](#simulator-and-ground-station-terms)
10. [Abbreviations](#abbreviations)
11. [Name prefixes in the code](#name-prefixes-in-the-code)
12. [Data dictionary (generated)](#data-dictionary-generated)
13. [To be added after merge](#to-be-added-after-merge)

## How to regenerate the data dictionary

The tables of section 12 are built from the source tree. After you change the code (or merge a
branch), run from the repository root:

```
python3 tools/gen_glossary.py           # rewrite the generated tables in this file
python3 tools/gen_glossary.py --check   # exit 1 if the tables are out of date (for CI)
```

The script needs only Python 3 (no packages). It replaces the text between each pair of
`<!-- BEGIN GENERATED: ... -->` and `<!-- END GENERATED: ... -->` markers and leaves everything
else in this file alone, so you can edit the hand-written parts freely. Running it twice gives
the same file.

It finds new files by itself: every header in `apps/*/include`, `apps/*/src`, `hal/include`,
`kernel/include/azos` and `sim`, and every `.c` file in `apps/*/src`, `apps/*/lanes` and
`sim`. It takes the meaning and unit of each item from the comment next to it, so **the best way
to improve the dictionary is to comment the code**: `#define X 1.0f /**< What it is, unit. */`.
Text after the last comma of a comment is shown as the unit when it looks like one (`%`, `m/s`,
`deg`, `0..1`, ...). Items that have no comment (the constants of `sim/heli.c`, the ground-station
signals) take their meaning from the `CURATED_*` tables at the top of the script: add a line
there when you add such an item. A signal with no meaning shows "no description yet".

## Units, axes and signs

| Quantity | Convention | Source |
|---|---|---|
| Units | SI everywhere in the code: metres, seconds, radians, rad/s, m/s². The ground station shows degrees. | `hal/include/hal.h` (file comment) |
| Engine values | N1, torque and rotor speed in percent; TOT in degrees Celsius. | `hal/include/hal.h` |
| Body axes | x forward, y right, z down. Rates p (roll), q (pitch), r (yaw) about x, y, z. | `hal_imu_t` |
| Attitude | Roll φ (`phi`) right wing down positive; pitch θ (`theta`) nose up positive; heading ψ (`psi`) 0 to 2π from north, clockwise. | `hal_ahrs_t` |
| Earth axes | North, east, down (NED) in the model and for GNSS velocity; heights in the HAL and FCS are metres **up**. | `hal_gnss_t`, `sim/heli.h` |
| Heading frame | `vx` is ground speed along the heading, `vy` to the right of it. | `fcs_nav.c:fcs_proc_nav` |
| Pilot inceptors | Cyclic `lon` forward positive and `lat` right positive, −1..1; collective lever `coll` 0..1 (up is more pitch); pedals `ped` right positive, −1..1. | `hal_inceptors_t` |
| Control-law axes | Collective 0..1; longitudinal −1..1 with **nose-down positive** (the same sense as forward stick); lateral −1..1 right positive; pedal −1..1 right (nose right) positive. | `fcs_claw_out_t`, `claw_c.c:k_sign` |
| Servo positions | −1..1 for the forward, left, right and tail servos. | `hal_act_cmd_t` |
| Rotor speed NR | 100 % = 41.5 rad/s (about 396 rpm). | `sim/heli.c:OMEGA0` |
| Torque | 100 % = 450 kW per engine at 100 % NR (`P_MCP`). | `sim/heli.c:engines_step` |
| Frame | "Frame" alone means a minor frame: 6.25 ms (160 Hz). A half-rate frame is 12.5 ms (80 Hz). Counts of frames are written with `FCS_FRAMES(ms)` or `FCS_HALF_FRAMES(ms)`. | `apps/fcs/include/fcs_types.h` |

## Helicopter and flight terms

| Term | Meaning | In AZOS |
|---|---|---|
| Main rotor | The large rotor on top. It gives lift (thrust) and, by tilting, the forces that move and turn the aircraft. | Radius 5.1 m, 100 % NR = 41.5 rad/s (`sim/heli.c`). |
| NR | Main rotor speed, in percent of its nominal speed. Turbine helicopters keep NR almost constant; the engines are governed to hold it. | Governed to 100 % by the FADEC (`fcs_engine.c:control`); warnings below 95 % in flight and above 108 %. |
| Collective | The lever at the pilot's left. It changes the pitch of all main-rotor blades together, so the thrust goes up or down. | Lever 0..1. Blade pitch 0 to 18°. In NORMAL law the lever commands vertical speed, not blade pitch. |
| Cyclic | The stick between the pilot's knees. It tilts the rotor disc forward, back or sideways by changing the blade pitch once per revolution. | Longitudinal (B1) up to 10°, lateral (A1) up to 7° (`sim/heli.c`). In NORMAL law the stick commands velocity or attitude. |
| Pedals | They change the tail-rotor blade pitch, so the nose turns left or right (yaw). | In NORMAL law they command yaw rate. |
| Swashplate | The mechanism under the rotor that turns the collective and cyclic commands into blade pitch. Three servos move it. | Forward, left and right servos (`HAL_ACT_FWD`, `HAL_ACT_LEFT`, `HAL_ACT_RIGHT`). |
| Mixing | Turning the four axis commands (collective, longitudinal, lateral, pedal) into servo positions. | fwd = z0 − 0.4·lon, left = z0 + 0.4·lat, right = z0 − 0.4·lat, z0 = 0.6(2·coll − 1); tail = pedal (`claw_a.c:claw_a_step`). |
| Tail rotor | The small rotor at the tail. It pushes sideways to cancel the main rotor's torque (anti-torque) and to yaw the aircraft. | Ducted fan, 7° pitch with the tail servo centred, ±18° range (`sim/heli.c`). |
| Torque reaction | The fuselage tries to turn the opposite way to the rotor. The tail rotor balances it. | The model applies the engine torque to the fuselage (`sim/heli.c:evaluate`). |
| Flapping | Blades move up and down as they turn. The result is a tilt of the rotor disc relative to the shaft. | Two disc-tilt angles, forward `beta_f` and right `beta_r`, with a first-order lag (`sim/heli.c:heli_step`). |
| Coning | The blades rise into a shallow cone because of their lift. | Not modelled separately; the model only uses the disc tilt. |
| Lock number | Ratio of aerodynamic to inertial forces on a blade. It sets how fast and how much the disc follows a pitch rate. | `LOCK` = 8. |
| Hub stiffness | A hingeless or stiff hub passes a moment to the fuselage when the disc tilts. | `K_HUB` = 140 000 N m/rad at 100 % NR. |
| Inflow, induced velocity | Air the rotor pushes down through the disc. More thrust needs more inflow, which costs power. | `vi`: about 11.5 m/s in a 30 m hover (trim of `sim/heli.c`), lag 0.1 s. |
| Translational lift | In forward flight the rotor meets fresh air, the inflow falls and less power is needed. | Trimmed power: 535 kW in hover, 316 kW at 30 m/s (trim of `sim/heli.c`). |
| Ground effect | Close to the ground the inflow is reduced, so a hover needs less power. | Below a hub height of 4 rotor radii, inflow reduced by up to 50 % (`sim/heli.c:evaluate`); hover at 2 m needs 479 kW instead of 535 kW. |
| Vortex ring state | In a steep, slow descent the rotor sinks into its own wake and loses thrust. | Johnson's vortex ring state inflow model (NASA/TP-2005-213477) at low forward speed (`sim/heli.c:vrs_inflow`). |
| Autorotation | Flight with no engine power. Air flowing up through the rotor keeps it turning; the pilot lowers the collective to keep NR, then flares and cushions at the bottom. | Flight phase `PH_AUTOROTATION`; the collective governs NR (heave mode `HV_NR_GOV`). |
| Flare | Raising the nose near the ground to slow down and to store rotor energy before landing. | In autorotation below 25 m and above 8 m/s, the pitch command is held at 12° or more (`fcs_guidance.c:fcs_proc_guidance`). |
| Hover | Flight at (nearly) zero speed over a point. | Phase `PH_HOVER`; automatic hover by the HOVER mode. |
| Weight on wheels (WOW) | The landing gear (here, skids) carries weight. | Model: skid force above 1000 N (`sim/heli.c:heli_step`). FCS: voted discrete `v.wow`. |
| Dynamic rollover | Rolling over on the ground around one skid. | Crash detected above 18° of bank on the ground (`sim/heli.c:heli_step`); the ground law keeps the cyclic authority low. |
| Trim | The control positions and attitude for steady flight. | `sim/heli.c:trim` solves for them; the FCS integrators hold them in flight. |
| AGL | Height above ground level. | `nav.agl`: radar altimeter below 400 m, else altitude minus the last known ground elevation. |
| TAS, IAS, GS | True airspeed (speed through the air), indicated airspeed (what the air-data sensor shows; TAS·√σ), ground speed. | IAS is unreliable below about 15 m/s; the FCS uses ground speed instead when air data is invalid. |
| ISA | International Standard Atmosphere: 15 °C and 1.225 kg/m³ at sea level, temperature falling 6.5 K per km. | `sim/world.c:atmosphere`. |
| σ, δ, θ | Air density, pressure and temperature divided by their ISA sea-level values. | `env.sigma`, `env.delta`, `env.theta`. |
| Density altitude | The ISA altitude that has the same air density as the present air. Hot or high air has a high density altitude: less lift and engine power. | `sim/commands.c:sim_density_altitude`: 44 330.8·(1 − σ^0.234969) m. |
| Hot and high | High field elevation and temperature: the engines give less power. | Weather preset `hot_high`: 30 °C at 2000 m. |
| Wind shear | Wind that changes with height. | Power law: wind at height h = 10 m wind × (h/10)^shear, up to 300 m (`sim/world.c:env_step`). |
| Gust | A short change of wind. | 1-cosine gusts of 1.5 to 4 s (`sim/world.c:env_step`). |
| Turbulence | Continuous random wind changes. | Gauss-Markov process, σ = 2.5 m/s × intensity (`sim/heli.c:heli_step`). |
| Microburst | A strong downdraft that spreads out near the ground: head wind, then downdraft, then tail wind. | `sim/world.c:microburst`. |
| Load factor nz | Lift divided by weight, in g. 1 in level flight. | `nav.nz`; crash above 3.5 g or below −1 g. |
| Needle split | The rotor turns faster than the engines can drive it, so the freewheel separates them. | Possible because flight idle (65 % N1) holds the engines while the air drives the rotor (HLR-FCS-049). |
| Freewheel | A one-way clutch: the engines can drive the rotor, but the rotor cannot drive the engines. | Engine torque is never negative in the model (`sim/heli.c:evaluate`). |

## Flight control terms

| Term | Meaning | In AZOS |
|---|---|---|
| FCS, fly-by-wire | Flight control system. In fly-by-wire, computers read the pilot's controls and drive the servos; there is no mechanical link. | Three lanes (computers), each running AZOS with four partitions. |
| Control law | The equations that turn pilot and sensor inputs into servo commands. | Three laws: NORMAL, DEGRADED and DIRECT, each written three times (lanes A, B, C). |
| NORMAL law | The full law, with all sensors. | Attitude command with rate damping and integral in pitch and roll; yaw-rate command; vertical-speed command (HLR-FCS-041). |
| DEGRADED law | A reduced law after a loss of attitude data. | Rate command in pitch and roll; the lever drives the collective (HLR-FCS-042). |
| DIRECT law | The most basic law: stick to servo, plus rate damping if rates are available. | Selected when body rates are lost, or by the pilot's direct-law switch (HLR-FCS-043). |
| Reversion | Changing to a lower law after a failure. | NORMAL → DEGRADED → DIRECT (`fcs_modes.c:select_law`). |
| Latching | A condition that stays set after its cause goes away, until a deliberate reset. | Law reversions, failed sensors and voted-out lanes latch until an FCC reset. |
| Inner loop, outer loop | The inner loop controls fast variables (attitude, rate). The outer loop controls slow ones (velocity, position, height, heading) by giving commands to the inner loop. | Inner: the control law (process `claw`, 160 Hz). Outer: guidance (process `guidance`, 160 Hz). |
| Response type | What the pilot's control commands. | TRC, ACAH, attitude, rate, direct (below). |
| TRC | Translational rate command: the stick commands a ground velocity; centred stick holds position. | At low speed with GNSS: full stick = 18 m/s forward, 8 m/s sideways. |
| ACAH | Attitude command, attitude hold: the stick commands an attitude; centred stick holds level. | At low speed without velocity data: full stick = 15° pitch, 20° bank. |
| Rate command | The stick commands an angular rate; centred stick holds the attitude reached. | DEGRADED law: full stick = 20°/s pitch, 40°/s roll, 30°/s yaw. |
| Speed hold | In forward flight the stick changes a speed reference instead of the pitch. | `AX_SPEED`: 2.5 m/s² per unit stick; limit 75 m/s. |
| Heading hold | The FCS keeps the heading when the pilot is not turning. | Engages when the yaw rate is below 3°/s (low speed) or the bank below 5° (forward flight). |
| Turn coordination | Yawing at the rate that matches the bank angle, so the aircraft does not slip or skid. | r = g·tan φ / V in forward flight (`fcs_guidance.c:yaw`). |
| Altitude hold | The FCS keeps the height when the lever is in its detent. | Engages when the vertical speed is below 0.5 m/s with the lever centred. |
| Position hold | The FCS keeps the aircraft over a point. | Engages when ground speed is below 0.5 m/s (1 m/s with HOVER) with the stick centred. |
| Detent | A soft notch in a control's travel. | The collective detent is 0.45..0.55: there the lever commands no climb or descent. |
| Dead band | A small range around centre that is ignored. | 0.05 on the stick and pedals (`fcs_util.c:fcs_deadband`). |
| PI, PID | Proportional-integral(-derivative) controller: output = Kp·error + Ki·∫error (+ Kd·d(error)/dt). | Attitude loops are PI on the attitude error plus rate damping on the measured rate. |
| Proportional gain | Output per unit of error. | For example `A_KTH` = 3.3 per radian of pitch error. |
| Integral gain, integrator | The integrator adds up the error over time, so a steady error is removed (trim). | `A_KITH` = 1.0 per radian-second; integrators are limited to ±0.5 (±0.8 in yaw). |
| Rate damping | A term against the measured rate, which stops overshoot. | `A_KQ` = 1.43 per rad/s of pitch rate. |
| Feedforward | A term computed from the command or a known effect, added without waiting for an error. | Collective-to-pedal feedforward; governor fuel feedforward from collective; HOVER deceleration. |
| Saturation, limit | The largest value a signal may take. | Axis outputs ±1 (collective 0..1); servo commands ±1. |
| Anti-windup | Stopping an integrator from growing while its output is limited, so it does not overshoot later. | Integrator clamping in the control laws, the heave integrator capped at the collective limit, back-calculation in the governor (`fcs_engine.c:control`). |
| Rate limit | The largest change of a signal per second. | Ground collective 0.3 /s; fuel 0.5 /s up and 0.8 /s down; governor reference 5 %/s. |
| Command model | A filter that turns the pilot's step input into a smooth command. | Velocity command: first order, 1 s, at most 2 m/s² (`fcs_guidance.c:velocity_loop`). |
| Transition fader | Keeps the output continuous when the law changes, then fades the difference out. | Decays by `1 − FCS_DT` per frame: a 1 s time constant (HLR-FCS-046). |
| Bumpless transfer | Switching control without a jump in the output. | Fader, integrator tracking and equalisation. |
| Equalisation | Making every lane use the same integrator values, so dissimilar code cannot drift apart. | Each frame, every lane sets its integrators to the vote of the lanes in the output vote (`fcs_p0_io.c:fcs_proc_output`). |
| Tracking | Setting the integrators so that the law's output equals the present servo positions. | With no lane engaged in flight (`fcs_p0_io.c:track_servos`). |
| Forward Euler | Integration by x += rate·dt. | Lane A. |
| Tustin, trapezoidal rule | Integration by x += dt·(e + e_prev)/2. | Lane C. |
| Fixed point, Q16.16 | Numbers stored as integers with 16 fractional bits: value = integer / 65536. | Lane B. |
| Gain set | A table of gains used together. | Lane C has one gain set per law (`k_normal`, `k_degraded`). |
| Envelope protection | Limits that keep the aircraft within safe attitudes, rates, speeds and engine limits. | Attitude and speed limits in guidance; the collective limit (HLR-FCS-040). |
| Collective limit | An upper limit on the collective that stops an engine overtorque or a rotor droop. | `guid.coll_max` (`fcs_guidance.c:protections`). |
| Flight phase | A label for what the aircraft is doing, used by the logic. | 14 phases from POWER_UP to PBIT_FAIL (`fcs_modes.c:next_phase`). |
| Autopilot (AP) modes | Upper modes that fly part of the task. | ALT, HDG, SPD, NAV, HOVER, AUTO T/O, AUTO LAND (`fcs_modes.c:autopilot`). |
| FMA | Flight mode annunciator: the display row that shows the active modes. | On the ground station: axis modes, AP modes and the HOVER phase. |
| AP DISCONNECT | Advisory shown when the FCS drops an autopilot mode. | Shown for 2 s. |
| Navigation solution | Best estimate of attitude, velocity, height and so on, from the voted sensors. | `fcs_nav_t`, process `nav`. |
| Complementary filter | Blends a fast but drifting signal (accelerometer) with a slow but accurate one (GNSS or baro). | Vertical speed and altitude (`fcs_nav.c:fcs_proc_nav`). |
| Flight envelope | The range of speed, height, attitude and load the aircraft may fly in. | Model crash limits: 95 m/s TAS, nz −1..3.5 g. |

## Redundancy and fault tolerance terms

| Term | Meaning | In AZOS |
|---|---|---|
| Lane, channel | One of the redundant flight control computers, with its own sensors. | Lanes A, B, C (`HAL_LANES` = 3). |
| Triplex | Three lanes. One failure can be found by comparing with the other two. | |
| Simplex | One lane alone. | `fcs_lane_t::simplex`: single-lane bench mode with no CCDL partners. The simulator always runs three lanes. |
| Dissimilarity | Writing the same function in different ways so one software error cannot fail all lanes. | Three control-law implementations: float (A), fixed point (B), state space (C). |
| Common-mode failure | One cause that fails several lanes at once. | Dissimilar control laws guard against it; the rest of the code is common. |
| CCDL | Cross-channel data link: the link over which lanes exchange data. | Two channels: sensors (0) and commands (1), each message with a CRC-32 and a counter. |
| Voting | Choosing one value from the lanes' values. | Median of three, mean of two (`fcs_vote.c:fcs_vote_value`). |
| Mid-value select | Taking the middle of three values. One wrong value, however wrong, cannot pass. | Same as the median of three. |
| Majority vote | For on/off signals: true if more than half say true. | `fcs_vote.c:fcs_vote_majority`. |
| Monitor | A check that compares a value with a reference and flags a difference. | Sensor, input, command and wrap-around monitors. |
| Miscompare | A value that differs from the vote by more than its threshold. | For example 0.06 for servo commands. |
| Persistence | A miscompare must last for some time before it counts, so noise does not trip the monitor. | 100 ms for sensors, 50 ms for commands, 1 s for discretes. |
| Vote out | The other lanes agree that a lane is bad and stop using it. | Two ballots against a lane vote it out; latched until an FCC reset. |
| Ballot | A lane's opinion of which lanes are bad. | `vote_out` bit mask in the command message. |
| 2oo3 hardware disconnect | Two out of three: hardware opens a lane's relay when both other lanes vote it out. | Modelled in `sim/world.c:relays_and_servos`. |
| Engage relay | A switch between a lane and the servos. Open means the lane has no effect. | Closed only when the lane decides to engage (`fcs_p0_io.c:decide_engage`). |
| Engagement | A lane drives the servos. | Needs OPERATE, PBIT passed and no own fault; after a reset, 1 s of agreement with the vote (or no other lane engaged). |
| Wrap-around | Reading back an output to check that the hardware drives what was commanded. | Servo drive read back; 0.05 for 30 ms sets a fault (`fcs_p0_io.c:check_wrap`). |
| Watchdog | A timer that resets a computer if the software stops servicing it. | Serviced only when every critical process ran; 250 ms in the simulator. |
| Hardover | A failure that drives a signal to full scale. | Lane fault and sensor fault in the simulator. |
| Babble | A failed transmitter that sends garbage. | Lane fault: corrupted CCDL messages. |
| Stale | Data that has not been refreshed in time. | A CCDL link is down after 5 stale frames (30 ms). |
| Replay | An old message sent again. | Rejected: a message counter must be newer by less than 2³¹ (`fcs_p0_io.c:ccdl_receive`). |
| CRC-32 | A 32-bit check value; a corrupted message does not match. | CCDL messages, NVM, AZOS configuration. |
| FCC reset | A pilot button that clears latched faults and lets failed lanes try again. | `HAL_BTN_FCC_RESET`; handled in P0 and P2. |
| Fail-operational | Still working after one failure. | Triplex lanes; two lanes can still vote and fly. |
| Command/monitor pair (COM/MON) | A computer that commands, with a second, separately written computer beside it that checks the commands and can cut the first off. | Each lane with its lane monitor (`apps/monitor`): the monitor reads back the commands the MCE channels took and opens a relay in series with the lane's engage relay when they stay outside its band ([lane-monitor.md](lane-monitor.md)). |
| Band (lane monitor) | The range a correct lane's command must lie in: the direct law plus what the normal law may add, in size and rate. | 0.6 of authority on the side that pushes the aircraft, widened with the body rate and the stick; trip after a net 0.5 s outside. |
| Fail passive | After a failure, doing nothing rather than something wrong. | A lane monitor that cannot check never trips its lane; it reports MON FAIL. |
| Latching relay | A relay that keeps its position without power; one coil opens it, another closes it. | The lane monitor's relay: a trip survives a restart; only MON RESET on the ground closes it again. |

## Engine and FADEC terms

| Term | Meaning | In AZOS |
|---|---|---|
| FADEC | Full authority digital engine control: the computer that controls fuel, start and limits. | Partition P1 of each lane (`fcs_engine.c`). |
| Turboshaft | A gas turbine that drives a shaft (here, the rotor gearbox) instead of making thrust. | Two engines. |
| N1 | Gas generator speed, in percent. More fuel, more N1, more power. | Idle 70 %, flight idle 65 %, limit 102 % (105 % OEI). |
| TOT | Turbine outlet temperature. The hottest limit of the engine. | Limit 850 °C (900 °C OEI); start limit 850 °C. |
| Torque | Engine output torque in percent. | Limit 100 % (130 % OEI). |
| Fuel flow demand `wf` | The fuel the FADEC asks for, 0..1 of maximum. | Shown as kg/h with 1.0 = 200 kg/h, the flow of the drive-train model at full demand (`ST_WF_TO_KGH` = `DT_FF_MAX_KGH`). |
| Governor | The loop that sets fuel to hold rotor speed. | Feedforward + PI + rate damping on NR (HLR-FCS-053). |
| Topping | Limit loops that cut fuel before N1, TOT or torque exceed their limits. | `fcs_engine.c:control` (HLR-FCS-054). |
| Flight idle | The lowest N1 the governor may use in flight. | 65 % (HLR-FCS-049). |
| Ground idle | Engine running at low power on the ground. | State IDLE: N1 governed to 70 %. |
| Engine control switch | OFF, IDLE or FLY, one per engine. | `HAL_ENG_SW_*`. |
| Crank | The starter turns the engine before fuel is added. | State CRANK, until N1 reaches 12 % (15 s allowed). |
| Light-off | Ignition of the fuel; TOT rises. | State LIGHTOFF; lit when TOT exceeds 300 °C (10 s allowed). |
| Starter | Electric motor that turns the engine during a start. | Off above 50 % N1. |
| Hot start | A start where TOT goes too high. | Abort above 850 °C, then dry motoring. |
| Hung start | A start where N1 stops rising below idle. | Abort if N1 rises less than 1 % in a 10 s window. |
| Start abort | Stopping a start because something is wrong. | Reasons: switch, crank, no light, hot, hung, timeout (`fcs_abort_t`). |
| Motoring | Turning the engine with the starter and no fuel, to blow out unburnt fuel. | State MOTOR for 10 s after an abort. |
| Flame-out | The flame goes out; the engine stops making power. | The model flames out below 0.03 fuel demand (`sim/heli.c:engines_step`). |
| Relight | Re-igniting an engine that flamed out in flight. | State RELIGHT, automatic, up to 10 s. |
| OEI, AEO | One engine inoperative; all engines operative. | State OEI raises the limits of the remaining engine. |
| Contingency rating | Higher limits allowed for a short time after an engine failure. | The OEI limits. |
| Split | One engine's torque and N1 fall well below the other's: it is losing power. | Arms OEI before the failed engine is declared failed (HLR-FCS-056). |
| Torque sharing | Adjusting fuel so both engines carry the same load. | Only raises the lower engine (HLR-FCS-058). |
| MCP | Maximum continuous power. | 450 kW per engine (`P_MCP`), 100 % torque at 100 % NR. |
| Corrected parameters | Engine values scaled to sea-level ISA: N1/√θ, fuel/(δ√θ). They make the engine map work at any altitude and temperature. | `sim/heli.c:engines_step`. |
| Back-calculation | An anti-windup method: when a limit cuts the output, the integrator is reduced by the amount cut. | Governor integrator (`fcs_engine.c:control`). |

## RTOS terms (AZOS kernel)

| Term | Meaning | In AZOS |
|---|---|---|
| RTOS | Real-time operating system: runs tasks at fixed times with a guaranteed worst case. | AZOS, `kernel/`. |
| ARINC 653 | An avionics standard for partitioned operating systems. AZOS follows its ideas (partitions, ports, health monitor), not its API. | |
| Partition | A protected container for software: its own memory, its own time windows, its own failure handling. | P0 FCS, P1 ENGINE, P2 HEALTH, P3 IO (`fcs_lane.c:fcs_lane_init`). |
| Time partitioning | Each partition may run only in its own time windows. | Window = a mask of ticks in the minor frame. |
| Process | A function the scheduler runs at fixed times. | 15 processes; see `PROC_*` in the enumerations. |
| Tick | The basic time slot of the scheduler. | 625 µs (1.6 kHz), `AZOS_TICK_US`. |
| Minor frame | A group of ticks that repeats. | 10 ticks = 6.25 ms (160 Hz). |
| Major frame | A group of minor frames; the whole schedule repeats once per major frame. | 4 minor frames = 25 ms (40 Hz). |
| Schedule table | The fixed list of which process runs in which tick of which minor frame. | Built by `set_proc` calls in `fcs_lane.c:fcs_lane_init`. |
| Budget | The longest time a process may run. | For example 500 µs for the control law. |
| Overrun | A process ran past its budget (budget overrun), or a tick's work was not finished when the next tick came (frame overrun). | Logged; counted in telemetry. |
| Critical process | A process whose missed release is a sequence error and stops the watchdog service. | All P0 processes and the P1 engine process. |
| Slack process | A background task that runs in spare time. | `health_slack`: RAM test and configuration check. |
| Sampling port | A port that holds the latest message; reading does not consume it. It has a refresh period: older data is reported stale. | Most inter-partition data (refresh 30 to 100 ms). |
| Queuing port | A first-in first-out queue of messages. | Maintenance requests and replies. |
| Health monitor (HM) | The kernel part that handles errors with a rule per error class. | Actions: IGNORE, LOG, RESTART_PARTITION, STOP_PARTITION, RESET_MODULE. |
| Error class | A kind of error. | Budget, frame overrun, access, port overflow, sequence, application, numeric, hardware, configuration CRC. |
| Module | The whole computer (one lane). | A module reset reboots the lane. |
| Cold start, warm start | Start after power-up; restart after an error. | `AZOS_START_COLD`, `AZOS_START_WARM`. |
| Event log | The record of health-monitor events. | 64 entries, circular. |
| Port (processor port) | The small layer between AZOS and the hardware: a microsecond clock, the watchdog, module reset and interrupt locking (`azos_port_t`). | `ports/host/` for a desktop OS. |
| HAL | Hardware abstraction layer: the table of functions the application uses for every device. | `hal/include/hal.h`. |
| March C- | A RAM test that writes and reads patterns up and down the memory. | 16-word region, in the slack process. |

## DO-178C and safety terms

| Term | Meaning | In AZOS |
|---|---|---|
| DO-178C | The standard for airborne software in civil aviation. | The project follows its structure as a template. |
| DAL | Design assurance level, A (most critical) to E. It sets how much verification is needed. | P0 and P1 level A, P2 level B, P3 level D (`docs/do178c/FHA.md`). |
| FHA | Functional hazard assessment: failure conditions and their severity. | `docs/do178c/FHA.md`. |
| HLR | High-level requirement: what the software must do. | `docs/do178c/SRS-HLR.md`, IDs like HLR-FCS-041. |
| LLR | Low-level requirement: how a function does it; detailed enough to code from. | `@llr` tags in the source, collected in `SDD-LLR.md`. |
| Traceability | Links from requirement to design to code to test, both ways. | `@trace` and `@verifies` tags; `tools/trace.py`. |
| PSAC, SDP, SVP, SCMP, SQAP | The plans: certification, development, verification, configuration management, quality assurance. | `docs/do178c/`. |
| SRS (standards), SDS, SCS | Requirements, design and code standards. | `SRS-standards.md`, `SDS-standards.md`, `SCS.md`. |
| SDD | Software design description. | `SDD-LLR.md` (generated). |
| SVCP | Software verification cases and procedures. | `SVCP.md`. |
| SCI | Software configuration index: the list of items and versions that make up the build. | `SCI.md`. |
| SAS | Software accomplishment summary: the final status against the plans. | `SAS.md`. |
| Structural coverage | Measuring which code the tests ran: statements, decisions, and (level A) MC/DC. | `make coverage`; MC/DC is planned, not achieved (`SAS.md`). |
| MC/DC | Modified condition/decision coverage: each condition shown to affect its decision independently. | |
| Robustness test | A test with abnormal inputs. | Fault injection in the scenario tests. |
| Parameter data item (PDI) | DO-178C 6.6 and 11.22: data, separate from the executable code, that configure the software and are verified on their own (for example a loadable configuration table). | None in the strict sense: the values are compiled in. The parameter database follows the same discipline up to the build (`docs/design/parameters.md`). |
| Parameter database | The one place where every constant is defined, with type, value, unit, valid range, source and review status. | `params/*.ini`; headers generated by `tools/gen_params.py` (HLR-AZOS-060). |
| Fault catalogue database | The one place where every fault code is defined, with severity, meaning, detection, crew alert and maintenance message. | `faults/*.ini`; headers and ground-station module generated by `tools/gen_faults.py` (HLR-AZOS-061). |
| Generated header | A header written by a tool from a database; its first line says `GENERATED from ... - do not edit`. Change the database and regenerate. | `azos_limits.h`, `azos_faults.h`, `bus_params.h`, `fcs_*_params.h`, `fcs_faults.h`, `sim/*_params.h`, ... (`make params`). |
| Assumed (entry status) | A database entry whose unit or source has not been identified yet; `imported` means taken from an old comment and not reviewed, `reviewed` that its unit, range and source were checked. | `status` key; counts in `parameters.md` section 5. |

## Simulator and ground station terms

| Term | Meaning | In AZOS |
|---|---|---|
| SITL | Software in the loop: the real flight software runs against a simulated aircraft. | `azos_sitl`, `sim/sitl_main.c`. |
| Backplane | The simulated hardware that connects the three lanes, sensors, relays and servos. | `sim/world.c`. |
| Six degrees of freedom (6-DOF) | A model with three translations and three rotations. | `sim/heli.c:heli_step`. |
| Scenario | A scripted flight: start condition, weather and timed failures. | `scenarios/*.scn`, `sim/scenario.c`. |
| Fault injection | Making a part fail on purpose to test the reaction. | `fault` command (`sim/commands.c:cmd_fault`). |
| Ground station | The browser display: map, instruments, signals, engines, CAS, lanes. | `groundstation/`. |
| Signal | A named value sent to the ground station in every `frame` message (30 Hz). | [Ground-station signals](#ground-station-signals) |
| Status message | A JSON message with the discrete state, sent 4 times a second. | [Status message fields](#status-message-fields) |
| CAS | Crew alerting system: the list of warnings (red), cautions (amber) and advisories (cyan). | 35 messages (`fcs_lane.c:k_cas`). |
| Master warning, master caution | Flashing lamps that light for a new warning or caution until the pilot presses them. | MW/MC acknowledge buttons. |
| Aural alert | A spoken or tone alert for a warning. | The first unacknowledged warning (`fcs_health.c:cas_alerting`). |
| Forward cameras, stereo pair | Two cameras side by side that look ahead and are exposed at the same instant. A thing nearer than the horizon is at a different place in the two pictures; the difference gives its distance. | `sim/camera.c`, drawn by `sim/cam_render.c` ([camera.md](camera.md)). |
| Baseline | The distance between the two cameras of a stereo pair. | `CAM_BASELINE_M`, 2.0 m. |
| Disparity | How many pixels apart a point is in the left and the right picture: focal length × baseline / distance. | 1000 px·m / distance: 2.5 px at 400 m. |
| Lens distortion | A real lens bends straight lines, more toward the corners (barrel distortion). | The Brown-Conrady model, `cam_lens_project`; 9 px in the corners. |
| Calibration data | The measured lens and mounting of each camera (focal length, principal point, distortion, mounting error), which a vision computer needs to undo them. | `sim_camera_lens`, `cam_lens_t`. |
| Rectification | Redrawing the two pictures as two ideal, parallel cameras would have taken them, so that a point is on the same row in both. | The vision computer's first step, `vis_rect.c` ([vision.md](vision.md) section 3). |
| Exposure, gain | How long the sensor collects light for a picture, and how much its signal is amplified afterwards. A camera lengthens the exposure and then raises the gain as the light goes; the noise rises with the gain. | `exposure_set`, `frame_finish` (`sim/camera.c`). |
| Visibility (meteorological optical range) | The distance at which a black object keeps 2 % of its contrast against the horizon; contrast falls as exp(−3.912 × distance / visibility) (Koschmieder). | `env vis`; `CAM_KOSCHMIEDER`. |
| Hidden obstacle | An obstacle that stands in the simulated world but is not sent to the flight computers with the route: they can only see it. | `obs add ... hidden=1`, the HIDDEN tick of the MISSION tab ([obstacles.md](obstacles.md)). |
| Ground truth | What is really there, known because the simulator made it: here the true distance and the obstacle behind every pixel, to check a vision algorithm against. | `sim_camera_capture` (depth and id maps). |
| Vision computer | A unit of its own, outside the three lanes, that finds obstacles in the forward cameras' pictures and reports them to the lanes, which check the reports and decide what to do. | `apps/vision`, simulated by `sim/vision_unit.c` ([vision.md](vision.md)). |
| Stereo matching, block matching | Finding, for each pixel of the left picture, how far along its row the same small window is in the right picture: its disparity. | Sum of absolute differences of 9 × 9 windows, `vis_stereo.c`. |
| SAD | Sum of absolute differences: the cost of a match, the smaller the better. | `vis_match_row`. |
| Left-right check | A match is kept only when the right picture's own best match points back to the same pixel; occluded pixels fail it. | `VIS_LR_MAX`. |
| Sub-pixel disparity | The disparity to a fraction of a pixel, from a parabola through the costs round the best. | A sixteenth of a pixel, `VIS_SUB`. |
| Aperture problem | Along an edge, a window matches equally well anywhere on the edge: a stereo match on a near-horizontal edge slides along it with the slightest vertical misalignment of the two pictures. | Windows dominated by such edges get no disparity: the edge-direction picture, `vis_hz_rows`, `VIS_HZ_MAX` ([vision.md](vision.md) section 4). |
| Ground removal | Taking away the matched pixels that lie on the ground, from the attitude and height of the aircraft, so that only what stands up remains. | `vis_cells_row` ([vision.md](vision.md) section 5). |
| Sighting | A run of pixels standing above the ground at about one distance in one direction of one picture: the vision computer's raw find. | `vis_cells_hits`. |
| Obstacle map (evidence grid) | A grid of 4 m cells fixed to the ground in which sightings add evidence and what the camera sees through loses it, so that obstacles build up over pictures and noise is forgotten. | `vis_map.c`, 512 × 512 cells. |
| Sensed-obstacle report | The vision computer's message to each lane, 40 times a second: counter, picture time, status and up to 8 obstacles as boxes, with a CRC. | [avionics-buses.md](../icd/avionics-buses.md) section 12, `vis_icd.c`. |

## Abbreviations

| Abbreviation | Meaning |
|---|---|
| A1, B1 | Lateral and longitudinal cyclic blade pitch |
| ACAH | Attitude command, attitude hold |
| AEO | All engines operative |
| AGL | Above ground level |
| AHRS | Attitude and heading reference system |
| ALT | Altitude (autopilot mode) |
| AP | Autopilot |
| AUTO T/O | Automatic take-off |
| BIT, PBIT, CBIT, IBIT | Built-in test: power-up, continuous, initiated |
| CAS | Crew alerting system (in the FCS). In aerodynamics CAS also means calibrated airspeed, which AZOS does not use. |
| CCDL | Cross-channel data link |
| CRC | Cyclic redundancy check |
| DAL | Design assurance level |
| FADEC | Full authority digital engine control |
| FBW | Fly-by-wire |
| FCC | Flight control computer |
| FCS | Flight control system |
| FHA | Functional hazard assessment |
| FMA | Flight mode annunciator |
| GNSS | Global navigation satellite system (GPS and others) |
| GS | Ground speed |
| HAL | Hardware abstraction layer |
| HDG | Heading |
| HLR, LLR | High-level, low-level requirement |
| HM | Health monitor |
| IAS, TAS | Indicated, true airspeed |
| ICD | Interface control document |
| IMU | Inertial measurement unit (rate gyros and accelerometers) |
| ISA | International Standard Atmosphere |
| LVDT | Linear variable differential transformer: a servo position sensor |
| MCP | Maximum continuous power |
| MW, MC | Master warning, master caution |
| N1 | Gas generator speed |
| NAV | Navigation (autopilot mode) |
| NED | North, east, down |
| NR | Main rotor speed |
| NVM | Non-volatile memory |
| OAT | Outside air temperature |
| OEI | One engine inoperative |
| PI, PID | Proportional-integral(-derivative) |
| Q16.16 | Fixed-point format with 16 integer and 16 fractional bits |
| RADALT | Radar altimeter |
| RTOS | Real-time operating system |
| SITL | Software in the loop |
| SPD | Speed (autopilot mode) |
| TOT | Turbine outlet temperature |
| TRC | Translational rate command |
| WOW | Weight on wheels |

## Name prefixes in the code

| Prefix | Meaning | Defined in |
|---|---|---|
| `PH_` | Flight phase | `fcs_types.h` (`fcs_phase_t`) |
| `LAW_` | Control law | `fcs_types.h` |
| `AX_`, `YAW_`, `HV_` | Pitch/roll, yaw and heave axis modes | `fcs_types.h` |
| `AP_` | Autopilot mode bit | `fcs_types.h` |
| `HOVER_` | Phase of the automatic hover | `fcs_types.h` |
| `ENG_`, `ABORT_` | Engine control state, start abort reason | `fcs_types.h` |
| `LS_`, `HEALTH_`, `BIT_` | Lane state, health summary, BIT status | `fcs_types.h` |
| `SG_`, `IN_` | Voted sensor group, other voted input | `fcs_types.h` |
| `CAS_` | Crew-alerting message or level | `fcs_types.h`, table in `fcs_lane.c` |
| `FLT_` | Fault code in the fault log | `fcs_faults.h` (generated from `faults/fcs.ini`), included by `fcs_types.h` |
| `AZOS_FLT_`, `BP_FLT_` | Kernel fault code, HAL bus fault code | `azos_faults.h`, `bus_faults.h` (generated from `faults/`) |
| `GEQ_` | Guidance state carried for equalisation | `fcs_types.h` |
| `AXIS_`, `INT_` | Index of an axis output, of an integrator | `fcs_types.h` |
| `PART_`, `PROC_`, `PORT_` | Partition, process and port indices | `fcs_lane.h` |
| `HAL_` | HAL constant, button bit, actuator index | `hal.h` |
| `AZOS_` | Kernel constant, status, error class, action | `azos.h`, `azos_limits.h` |
| `A_`, `B_`, `C`'s `k_` tables | Gains of lanes A (float), B (Q16.16) and C (gain-set tables) | `apps/fcs/lanes/claw_*.c` |
| `SF_`, `FM_`, `LF_`, `LP_` | Simulator: faulted sensor group, fault mode, lane fault, lane power state | `sim/world.h` |
| `CAM_`, `cam_` | Simulator: the forward cameras and their renderer (constant, failure, pixel identity; type and function) | `sim/camera.h`, `sim/camera_params.h` |
| `OBS_`, `sim_obst` | Simulator: the obstacles of the world | `sim/obstacles.h` |
| `VIS_`, `vis_` | Vision computer (constant, fault, type and function) | `apps/vision/include/` |
| `HAL_VIS_`, `hal_vis_` | Vision computer's hardware interface and sensed-obstacle report | `hal_vision.h`, `hal_vis_report.h` |
| `SVU_`, `sim_vision` | Simulator: the simulated vision computer unit | `sim/vision_unit.h` |
| `TE-OBS-`, `TE-CAM-`, `TE-VIS-` | Requirements of the test equipment (simulator and ground station): obstacles, cameras, vision unit; `-Lnn` the low-level ones | [obstacles.md](obstacles.md), [camera.md](camera.md), [vision.md](vision.md) |
| `p0`, `p1`, `p2`, `p3` | The data of partitions P0 to P3 inside `fcs_lane_t` | `fcs_lane.h` |
| `v.` | Voted sensor data (`fcs_voted_t`) | `fcs_types.h` |
| `nav.`, `guid.` | Navigation solution, guidance commands | `fcs_types.h` |
| `_cmd`, `_ref` | A command, a reference (target) | |
| `_ok` | Validity flag | |
| `_FRAMES` | A time in frames, written as `FCS_FRAMES(milliseconds)` | |

## Data dictionary (generated)

The tables between the markers below are generated. Do not edit them by hand:
edit the source comments or the `CURATED_*` tables in `tools/gen_glossary.py`, then rerun it.

### Ground-station signals

The values of every `frame` message, in order. The ground station draws them in its SIGNALS
tab. `sim.*` values are the truth of the model; `fcs.*` and `lane*.*` values are what the flight
software sees and does.

<!-- BEGIN GENERATED: signals (tools/gen_glossary.py; edits here are overwritten) -->

Generated from `signals()` in `sim/sitl_main.c`: 273 signals (205 rows; `{A,B,C}` stands for one signal per letter). The order is the order of the values in every `frame` message. *Computed from* is the expression in the source (`h` is the aircraft model, `f`, `e` and `hl` the P0, P1 and P2 telemetry of the lane shown, `L` a backplane lane); FCS values are NaN (JSON `null`) while that lane's telemetry is not available.

#### Aircraft (truth)

| Signal | Unit / values | Meaning | Computed from |
|---|---|---|---|
| `sim.pos_n` | m | Aircraft position north of the start origin | `h->pos[VEC_X]` |
| `sim.pos_e` | m | Aircraft position east of the start origin | `h->pos[VEC_Y]` |
| `sim.alt` | m | Height of the aircraft reference point above the ground (field) | `heli_height(h)` |
| `sim.agl` | m | Skid height above the simulator's ground (flat, or the terrain grid), truth | `world_agl(&W)` |
| `sim.ground` | m | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `world_ground(&W, h->pos[VEC_X], h->pos[VEC_Y])` |
| `sim.vn` | m/s | Ground velocity, north component | `h->vel_ned[VEC_X]` |
| `sim.ve` | m/s | Ground velocity, east component | `h->vel_ned[VEC_Y]` |
| `sim.vd` | m/s | Ground velocity, down component (positive = descending) | `h->vel_ned[VEC_Z]` |
| `sim.u` | m/s | Body-axis velocity, forward | `h->vel[VEC_X]` |
| `sim.v` | m/s | Body-axis velocity, right | `h->vel[VEC_Y]` |
| `sim.w` | m/s | Body-axis velocity, down | `h->vel[VEC_Z]` |
| `sim.tas` | m/s | True airspeed (velocity relative to the air mass, wind and gusts included) | `h->tas` |
| `sim.gs` | m/s | Ground speed (horizontal) | `sqrt(h->vel_ned[VEC_X] * h->vel_ned[VEC_X] + h->vel_ned[VEC_Y] * h->vel_ned[VEC_Y])` |
| `sim.phi` | deg | Roll (bank) angle, right wing down positive | `h->phi * ST_DEG_PER_RAD` |
| `sim.theta` | deg | Pitch angle, nose up positive | `h->theta * ST_DEG_PER_RAD` |
| `sim.psi` | deg | Heading, 0 to 360 deg | `deg360(h->psi)` |
| `sim.p` | deg/s | Roll rate (body x) | `h->p * ST_DEG_PER_RAD` |
| `sim.q` | deg/s | Pitch rate (body y) | `h->q * ST_DEG_PER_RAD` |
| `sim.r` | deg/s | Yaw rate (body z) | `h->r * ST_DEG_PER_RAD` |
| `sim.nz` | g | Normal load factor (1 g in steady level flight) | `-h->acc[VEC_Z] / ST_G0` |
| `sim.wow` |  | Weight on wheels: skids loaded (0/1) | `h->wow ? 1.0 : 0.0` |
| `sim.wind_n` | m/s | Total wind at the aircraft, north component (mean wind, shear, gusts, turbulence, microburst) | `wn` |
| `sim.wind_e` | m/s | Total wind at the aircraft, east component | `we` |
| `sim.wind_d` | m/s | Total wind at the aircraft, down component (positive = downdraft) | `h->wind[VEC_Z]` |
| `sim.oat` | degC | Outside air temperature at the aircraft (field temperature less 6.5 K/km) | `W.env.oat - ST_ISA_LAPSE_K_PER_M * heli_height(h)` |
| `sim.dens_alt` | m | Density altitude at the aircraft | `sim_density_altitude(W.env.sigma)` |

#### Obstacles (truth)

| Signal | Unit / values | Meaning | Computed from |
|---|---|---|---|
| `obs.closest` | m | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `W.obs.closest` |
| `obs.closest_id` |  | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `(double)W.obs.closest_id` |
| `obs.collision` |  | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `W.obs.collided ? 1.0 : 0.0` |

#### Rotor and engines (truth)

| Signal | Unit / values | Meaning | Computed from |
|---|---|---|---|
| `sim.nr` | % | Main rotor speed, percent of nominal (41.5 rad/s) | `heli_nr(h)` |
| `sim.thrust_kn` | kN | Main rotor thrust | `h->thrust / ST_KILO` |
| `sim.power_kw` | kW | Shaft power required by the main rotor, tail rotor and accessories | `h->power_req / ST_KILO` |
| `sim.tr_thrust_kn` | kN | Tail rotor thrust (positive pushes the tail right) | `h->tr_thrust / ST_KILO` |
| `sim.tr_speed` | % | Tail gearbox output speed, in % of its speed at 100 % NR (it runs down after a tail rotor drive failure) | `heli_nr(h) * h->tr_spd` |
| `sim.flap_fwd_deg` | deg | Main rotor tip-path plane tilt forward, relative to the shaft (3D view) | `h->beta_f * ST_DEG_PER_RAD` |
| `sim.flap_right_deg` | deg | Main rotor tip-path plane tilt to the right, relative to the shaft (3D view) | `h->beta_r * ST_DEG_PER_RAD` |
| `sim.coning_deg` | deg | Main rotor blade coning angle (3D view) | `h->coning * ST_DEG_PER_RAD` |
| `sim.inflow` | m/s | Induced velocity through the main rotor disc (3D view downwash) | `h->vi` |
| `sim.eng{1,2}_n1` | % | Engine gas-generator speed N1 (model truth) | `h->eng[k].n1` |
| `sim.eng{1,2}_tot` | degC | Engine turbine outlet temperature (model truth) | `h->eng[k].tot` |
| `sim.eng{1,2}_tq` | % | Engine torque, percent of maximum continuous (model truth) | `h->eng[k].torque` |
| `sim.eng{1,2}_running` |  | Engine combustion lit (0/1) | `h->eng[k].lit ? 1.0 : 0.0` |
| `sim.eng{1,2}_starter` |  | Engine starter motor engaged (0/1) | `W.hin.starter[k] ? 1.0 : 0.0` |

#### Drive train and fuel (truth)

| Signal | Unit / values | Meaning | Computed from |
|---|---|---|---|
| `sim.eng{1,2}_n2` | % | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->n2[k]` |
| `sim.eng{1,2}_ff` | kg/h | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->ff_kgh[k]` |
| `sim.eng{1,2}_fuel_press` | bar | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->fuel_press[k]` |
| `sim.eng{1,2}_oil_press` | bar | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->oil_press[k]` |
| `sim.eng{1,2}_oil_temp` | degC | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->oil_temp[k]` |
| `sim.eng{1,2}_oil_qty` | l | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->oil_qty[k]` |
| `sim.fuel_main` | kg | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->tank[HAL_TANK_MAIN]` |
| `sim.fuel_supply1` | kg | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->tank[HAL_TANK_SUPPLY1]` |
| `sim.fuel_supply2` | kg | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->tank[HAL_TANK_SUPPLY2]` |
| `sim.fuel_total` | kg | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `drivetrain_fuel(d)` |
| `sim.fuel_used` | kg | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->used_kg` |
| `sim.mass` | kg | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `drivetrain_mass(d)` |
| `sim.mgb_oil_press` | bar | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->mgb_press` |
| `sim.mgb_oil_temp` | degC | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->mgb_temp` |
| `sim.tgb_oil_temp` | degC | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->tgb_temp` |
| `sim.mgb_tq` | % | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->mgb_tq` |
| `sim.vib_1r` | in/s | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->vib_1r` |
| `sim.vib_nr` | in/s | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->vib_nr` |
| `sim.vib_tr` | in/s | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->vib_tr` |
| `sim.rbrk_lever` |  | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `W.ck.rbrk ? 1.0 : 0.0` |
| `sim.rbrk_apply` |  | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->rbrk_apply` |
| `sim.rbrk_torque` | N m | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->rbrk_nm` |
| `sim.rbrk_disc_temp` | degC | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->rbrk_temp` |
| `sim.rbrk_energy` | J | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->rbrk_energy_j` |
| `sim.rbrk_damaged` |  | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->rbrk_damaged ? 1.0 : 0.0` |
| `sim.rbrk_failed` |  | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->rbrk_failed ? 1.0 : 0.0` |

#### Actuators (truth)

| Signal | Unit / values | Meaning | Computed from |
|---|---|---|---|
| `sim.act_fwd` |  | Forward swashplate servo position, -1 to 1 | `h->act[HAL_ACT_FWD]` |
| `sim.act_left` |  | Left swashplate servo position, -1 to 1 | `h->act[HAL_ACT_LEFT]` |
| `sim.act_right` |  | Right swashplate servo position, -1 to 1 | `h->act[HAL_ACT_RIGHT]` |
| `sim.act_tail` |  | Tail rotor pitch servo position, -1 to 1 | `h->act[HAL_ACT_TAIL]` |
| `sim.coll_deg` | deg | Main rotor collective blade pitch | `h->coll_deg` |
| `sim.lon_deg` | deg | Longitudinal cyclic blade pitch (B1, forward positive) | `h->lon_deg` |
| `sim.lat_deg` | deg | Lateral cyclic blade pitch (A1, right positive) | `h->lat_deg` |
| `sim.tr_deg` | deg | Tail rotor blade pitch | `h->tr_deg` |
| `sim.hyd1` | bar | Hydraulic system 1 pressure | `h->hyd[0]` |
| `sim.hyd2` | bar | Hydraulic system 2 pressure | `h->hyd[1]` |

#### FCS

| Signal | Unit / values | Meaning | Computed from |
|---|---|---|---|
| `fcs.phase` | enum: POWER_UP, PBIT, GROUND_OFF, MAINTENANCE, ENGINE_START, GROUND_IDLE, GROUND_RUN, TAKEOFF, HOVER, FORWARD_FLIGHT, LANDING, AUTOROTATION, SHUTDOWN, PBIT_FAIL | Flight phase (fcs_phase_t) | `f->phase` |
| `fcs.law` | enum: NORMAL, DEGRADED, DIRECT | Control law in use (fcs_law_t), pilot direct-law selection included | `f->law` |
| `fcs.hover` | enum: NONE, DECEL, HOLD | Automatic hover phase for the flight-mode annunciator | `f->hover_phase` |
| `fcs.autorot_landing` | enum: OFF, GLIDE, FLARE, LEVEL | Stage of the automatic autorotative landing (HLR-FCS-238) | `f->arl_stage` |
| `fcs.tr_fail` |  | 1 when the tail rotor drive failure is latched (voted across the lanes) | `(((f->tail & (unsigned)TLB_FAIL) != 0u) ? 1.0 : 0.0)` |
| `fcs.tr_speed_low` |  | 1 when the tail gearbox speed is confirmed below the rotor speed (speed evidence) | `(((f->tail & (unsigned)TLB_EV_SPD) != 0u) ? 1.0 : 0.0)` |
| `fcs.tr_yaw_evidence` |  | 1 when the yaw does not answer the tail rotor command (yaw evidence) | `(((f->tail & (unsigned)TLB_EV_YAW) != 0u) ? 1.0 : 0.0)` |
| `fcs.tr_idle` |  | 1 when the flight computers command the engines to idle (automatic autorotative landing) | `(((f->tail & (unsigned)TLB_IDLE) != 0u) ? 1.0 : 0.0)` |
| `fcs.phi` | deg | Roll angle from the voted AHRS (navigation solution) | `f->nav.phi * ST_DEG_PER_RAD` |
| `fcs.theta` | deg | Pitch angle from the voted AHRS | `f->nav.theta * ST_DEG_PER_RAD` |
| `fcs.psi` | deg | Heading from the voted AHRS | `deg360(f->nav.psi)` |
| `fcs.p` | deg/s | Roll rate from the voted IMU | `f->nav.p * ST_DEG_PER_RAD` |
| `fcs.q` | deg/s | Pitch rate from the voted IMU | `f->nav.q * ST_DEG_PER_RAD` |
| `fcs.r` | deg/s | Yaw rate from the voted IMU | `f->nav.r * ST_DEG_PER_RAD` |
| `fcs.ias` | m/s | Airspeed used by the FCS (indicated airspeed, or ground speed without air data) | `f->nav.ias` |
| `fcs.gs` | m/s | Ground speed from the voted GNSS | `f->nav.gs` |
| `fcs.alt` | m | Altitude from the vertical complementary filter | `f->nav.alt` |
| `fcs.agl` | m | Height above ground: radar altimeter in range, else altitude minus the flight plan's aerodrome elevation or the learned ground elevation; null when none is valid | `(ok && f->nav.agl_ok) ? f->nav.agl : X` |
| `fcs.ra` | m | Radar altimeter height; null when the radar is invalid or above its 400 m range (PFD shows RA ---) | `(ok && f->nav.ra_ok) ? f->nav.ra : X` |
| `fcs.agl_src` | enum: NONE, RADAR, PLAN, HELD, INVALID | Source of fcs.agl: radar, flight-plan elevation, held learned elevation, or none | `f->nav.agl_src` |
| `fcs.gnd_elev` | m | Ground elevation learned from altitude minus radar height (held above the radar's range) | `(ok && f->nav.gnd_ok) ? f->nav.gnd_elev : X` |
| `fcs.hdot` | m/s | Vertical speed from the complementary filter, up positive | `f->nav.hdot` |
| `fcs.vx` | m/s | Ground speed forward along the heading | `f->nav.vx` |
| `fcs.vy` | m/s | Ground speed to the right of the heading | `f->nav.vy` |
| `fcs.nr` | % | Rotor speed as seen by the engine partition P1 | `e->nr` |
| `fcs.pilot_lon` |  | Voted longitudinal cyclic, -1 to 1, forward positive | `f->pilot.lon` |
| `fcs.pilot_lat` |  | Voted lateral cyclic, -1 to 1, right positive | `f->pilot.lat` |
| `fcs.pilot_coll` |  | Voted collective lever, 0 to 1 | `f->pilot.coll` |
| `fcs.pilot_ped` |  | Voted pedals, -1 to 1, right positive | `f->pilot.ped` |
| `fcs.cmd_theta` | deg | Pitch attitude command from guidance | `f->theta_cmd * ST_DEG_PER_RAD` |
| `fcs.cmd_phi` | deg | Bank angle command from guidance | `f->phi_cmd * ST_DEG_PER_RAD` |
| `fcs.cmd_psi` | deg | Heading reference | `deg360(f->psi_ref)` |
| `fcs.cmd_hdot` | m/s | Vertical speed command | `f->hdot_cmd` |
| `fcs.cmd_vx` | m/s | Forward velocity command (TRC) or speed reference (forward flight) | `f->vx_cmd` |
| `fcs.cmd_vy` | m/s | Lateral velocity command | `f->vy_cmd` |
| `fcs.cmd_alt` | m | Altitude reference | `f->alt_ref` |
| `fcs.out_coll` |  | Control-law collective axis output, 0 to 1 | `f->axis[AXIS_COLL]` |
| `fcs.out_lon` |  | Control-law longitudinal axis output, -1 to 1 (nose-down positive) | `f->axis[AXIS_LON]` |
| `fcs.out_lat` |  | Control-law lateral axis output, -1 to 1 | `f->axis[AXIS_LAT]` |
| `fcs.out_ped` |  | Control-law pedal axis output, -1 to 1 | `f->axis[AXIS_PED]` |
| `fcs.servo_fwd` |  | Voted forward servo command | `f->servo_voted[HAL_ACT_FWD]` |
| `fcs.servo_left` |  | Voted left servo command | `f->servo_voted[HAL_ACT_LEFT]` |
| `fcs.servo_right` |  | Voted right servo command | `f->servo_voted[HAL_ACT_RIGHT]` |
| `fcs.servo_tail` |  | Voted tail servo command | `f->servo_voted[HAL_ACT_TAIL]` |
| `fcs.eng1_state` | enum: OFF, CRANK, LIGHTOFF, ACCEL, IDLE, FLY, OEI, RELIGHT, SHUTDOWN, MOTOR, ABORT, FAILED | Engine control state of the FADEC (fcs_eng_state_t) | `e->state[0]` |
| `fcs.eng1_wf` | kg/h | Fuel flow demand (0..1 of maximum, shown as kg/h with 1.0 = DT_FF_MAX_KGH, 200 kg/h) | `e->wf[0] * ST_WF_TO_KGH` |
| `fcs.eng1_abort` | enum: NONE, SWITCH, CRANK, NO LIGHT, HOT, HUNG, TIMEOUT | Reason of the last start abort (fcs_abort_t) | `e->abort_reason[0]` |
| `fcs.eng1_relights` |  | Automatic relight attempts since power-up | `e->relights[0]` |
| `fcs.eng2_state` | enum: OFF, CRANK, LIGHTOFF, ACCEL, IDLE, FLY, OEI, RELIGHT, SHUTDOWN, MOTOR, ABORT, FAILED | Engine control state of the FADEC (fcs_eng_state_t) | `e->state[1]` |
| `fcs.eng2_wf` | kg/h | Fuel flow demand (0..1 of maximum, shown as kg/h with 1.0 = DT_FF_MAX_KGH, 200 kg/h) | `e->wf[1] * ST_WF_TO_KGH` |
| `fcs.eng2_abort` | enum: NONE, SWITCH, CRANK, NO LIGHT, HOT, HUNG, TIMEOUT | Reason of the last start abort (fcs_abort_t) | `e->abort_reason[1]` |
| `fcs.eng2_relights` |  | Automatic relight attempts since power-up | `e->relights[1]` |
| `fcs.cas_warn` |  | Number of active warnings | `cw` |
| `fcs.cas_caut` |  | Number of active cautions | `cc` |
| `sim.master_warning` |  | MASTER WARNING lamp as lit by the lanes through the HAL (0/1) | `W.annunc.master_warning ? 1.0 : 0.0` |
| `sim.master_caution` |  | MASTER CAUTION lamp as lit by the lanes through the HAL (0/1) | `W.annunc.master_caution ? 1.0 : 0.0` |
| `fcs.cas_adv` |  | Number of active advisories | `ca` |

#### FCS air data and heading

| Signal | Unit / values | Meaning | Computed from |
|---|---|---|---|
| `fcs.tas` | m/s | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `ok && f->nav.tas_ok ? f->nav.tas : X` |
| `fcs.oat` | degC | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `ok && f->nav.tas_ok ? f->nav.oat : X` |
| `fcs.dens_alt` | m | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `ok && f->nav.tas_ok ? f->nav.dens_alt : X` |
| `fcs.wind_n` | m/s | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `f->nav.wind_n` |
| `fcs.wind_e` | m/s | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `f->nav.wind_e` |
| `fcs.ay` | m/s2 | Lateral specific force of the navigation filter (the slip ball) | `f->nav.ay` |
| `fcs.beta` | deg | Sideslip estimate used by the yaw law (positive: wind from the right) | `ok && f->nav.beta_ok ? f->nav.beta * ST_DEG_PER_RAD : X` |
| `fcs.beta_ay` | deg | Sideslip measured from the side-force balance alone | `ok && f->nav.beta_ok ? f->nav.beta_ay * ST_DEG_PER_RAD : X` |
| `fcs.mag_hdg` | deg | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `ok && f->nav.mag_ok ? deg360(f->nav.mag_hdg) : X` |
| `fcs.ias_unreliable` |  | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `(f->nav.ias_unrel ? 1.0 : 0.0)` |
| `fcs.baro_unreliable` |  | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `(f->nav.baro_unrel ? 1.0 : 0.0)` |

#### Raw sensors {A,B,C}

| Signal | Unit / values | Meaning | Computed from |
|---|---|---|---|
| `raw{A,B,C}.p_static` | Pa | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `R->air_out.p_static` |
| `raw{A,B,C}.p_total` | Pa | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `R->air_out.p_total` |
| `raw{A,B,C}.tat` | degC | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `R->air_out.tat` |
| `raw{A,B,C}.pitot_heat` | A | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `R->air_out.pitot_heat_a` |
| `raw{A,B,C}.tat_heat` | A | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `R->air_out.tat_heat_a` |
| `raw{A,B,C}.mag_bx` | nT | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `R->mag_out.bx` |
| `raw{A,B,C}.mag_by` | nT | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `R->mag_out.by` |
| `raw{A,B,C}.mag_bz` | nT | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `R->mag_out.bz` |
| `raw{A,B,C}.imu_temp` | degC | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `W.lane[i].io.imu.temp` |
| `raw{A,B,C}.imu_status` |  | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `W.lane[i].io.imu.status` |
| `raw{A,B,C}.bay_temp` | degC | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `R->t_bay` |

#### Drive train and fuel (FCS)

| Signal | Unit / values | Meaning | Computed from |
|---|---|---|---|
| `fcs.eng{1,2}_n2` | % | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->n2[k]` |
| `fcs.eng{1,2}_ff` | kg/h | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->fuel_flow[k]` |
| `fcs.eng{1,2}_fuel_press` | bar | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->fuel_press[k]` |
| `fcs.eng{1,2}_oil_press` | bar | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->oil_press[k]` |
| `fcs.eng{1,2}_oil_temp` | degC | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->oil_temp[k]` |
| `fcs.mgb_oil_press` | bar | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->mgb_press` |
| `fcs.mgb_oil_temp` | degC | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->mgb_temp` |
| `fcs.tgb_oil_temp` | degC | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->tgb_temp` |
| `fcs.mgb_tq` | % | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->mgb_tq` |
| `fcs.rotor_brake` |  | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `(double)hl->rbrk` |
| `fcs.vib_1r` | in/s | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->vib[VIB_1R]` |
| `fcs.vib_nr` | in/s | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->vib[VIB_NR]` |
| `fcs.vib_tr` | in/s | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->vib[VIB_TR]` |
| `fcs.fuel_main` | kg | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->qty[HAL_TANK_MAIN]` |
| `fcs.fuel_supply1` | kg | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->qty[HAL_TANK_SUPPLY1]` |
| `fcs.fuel_supply2` | kg | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->qty[HAL_TANK_SUPPLY2]` |
| `fcs.fuel_qty` | kg | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `(ok && d->st.fuel.valid) ? d->st.fuel.qty_kg : X` |
| `fcs.fuel_burn` | kg/h | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `d->st.fuel.burn_kgh` |
| `fcs.fuel_endurance` | min | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `(ok && d->st.fuel.endurance_ok) ? d->st.fuel.endurance_min : X` |
| `fcs.fuel_low` |  | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `(d->st.fuel.low ? 1.0 : 0.0)` |
| `k_disc_name[k]` |  | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `(((d->discretes & k_disc[k]) != 0u) ? 1.0 : 0.0)` |

#### FMS

| Signal | Unit / values | Meaning | Computed from |
|---|---|---|---|
| `fms.phase` | enum: PREFLIGHT, TAKEOFF, CLIMB, CRUISE, DESCENT, APPROACH, LANDING, LANDED, GO_AROUND | Mission phase of the flight-management system | `f->fms.phase` |
| `fms.leg` |  | Index of the active waypoint (0 = first) | `f->fms.leg` |
| `fms.engaged` |  | FMS mode engaged (1) or not (0) | `((f->fms.flags & FMS_F_ENGAGED) ? 1.0 : 0.0)` |
| `fms.dtg` | m | Distance to go along the route to the landing point | `f->fms.dtg` |
| `fms.eta` | s | Time to go to the landing point | `f->fms.eta` |
| `fms.xte` | m | Cross-track error from the active leg, positive right | `f->fms.xte` |
| `fms.alt_tgt` | m | Altitude target of the vertical profile (above mean sea level) | `f->fms.alt_tgt` |
| `fms.alt_dev` | m | Altitude minus the altitude target | `f->fms.path_dev` |
| `fms.spd_tgt` | m/s | Ground speed target | `f->fms.spd_tgt` |
| `fms.wpt_dist` | m | Distance to the active waypoint | `f->fms.wpt_dist` |
| `fms.go_arounds` |  | Go-arounds flown in this mission | `f->fms.go_arounds` |

#### Lane {A,B,C}

| Signal | Unit / values | Meaning | Computed from |
|---|---|---|---|
| `lane{A,B,C}.engaged` |  | Servo engage relay of the lane closed (hardware, 0/1) | `L->relay ? 1.0 : 0.0` |
| `lane{A,B,C}.health` | enum: OK, DEGRADED, FAILED | Lane health from P2 (FAILED when the lane is not running) | `L->tlm.health.health` |
| `lane{A,B,C}.servo_fwd` |  | The lane's own forward servo command before voting | `L->tlm.fcs.servo_lane[i][HAL_ACT_FWD]` |
| `lane{A,B,C}.servo_left` |  | The lane's own left servo command before voting | `L->tlm.fcs.servo_lane[i][HAL_ACT_LEFT]` |
| `lane{A,B,C}.servo_right` |  | The lane's own right servo command before voting | `L->tlm.fcs.servo_lane[i][HAL_ACT_RIGHT]` |
| `lane{A,B,C}.servo_tail` |  | The lane's own tail servo command before voting | `L->tlm.fcs.servo_lane[i][HAL_ACT_TAIL]` |
| `lane{A,B,C}.miscompare` |  | Largest difference between this lane's servo commands and the vote, as seen by the telemetry lane | `f->miscompare[i]` |
| `lane{A,B,C}.cpu` | % | Processor load of the last minor frame | `L->tlm.cpu_pct10 / ST_PCT10_PER_PCT` |
| `lane{A,B,C}.claw_us` | us | Execution time of the control-law process | `L->tlm.claw_us` |
| `lane{A,B,C}.overruns` |  | Execution-budget overruns of all processes since boot | `L->tlm.overruns` |
| `lane{A,B,C}.powered` |  | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `L->powered ? 1.0 : 0.0` |
| `lane{A,B,C}.supply_v` | V | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `L->tlm.fcs.bus_lane[i]` |
| `lane{A,B,C}.pwr` | enum: OK, INTERRUPT, DOWN | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `L->tlm.fcs.pwr_state` |
| `lane{A,B,C}.pwr_interrupts` |  | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `L->tlm.fcs.pwr_interrupts` |
| `lane{A,B,C}.away` |  | (no description yet: add it to CURATED_SIGNALS in tools/gen_glossary.py) | `(((f->pwr_away >> i) & 1u) ? 1.0 : 0.0)` |

<!-- END GENERATED: signals -->

### Status message fields

The discrete state of the simulation, sent four times a second (`docs/icd/ground-station-protocol.md`).

<!-- BEGIN GENERATED: status (tools/gen_glossary.py; edits here are overwritten) -->

Generated from the `status` example and its notes in `docs/icd/ground-station-protocol.md`: 141 fields. `[]` marks a field of every element of an array.

| Field | Type | Example | Meaning |
|---|---|---|---|
| `type` | string | `"status"` | Message type, always "status" |
| `t` | number | `12.3` | Simulation time, s |
| `paused` | boolean | `false` | Simulation paused |
| `speed` | number | `1.0` | Simulation speed factor (0.25 to 4) |
| `crashed` | boolean | `false` | The crash detector of the model has fired; the model is frozen |
| `crash_reason` | string | `""` | Why the model crashed (empty otherwise) |
| `pause.by` | string | `""` | Who paused the simulation while `paused`: `ig_menu` (the IG's menu is open), `ig_start_check` (the IG checks the start spot), `ground_station` (a page's PAUSE), `controller` (OPTIONS without the IG's menu), `command` (a scenario, the console); empty when running. The ground station shows a PAUSED banner with it and a RESUME button. |
| `phase` | string | `"HOVER"` | Flight phase of the lane used for telemetry |
| `law` | string | `"NORMAL"` | Control law in use |
| `modes.pitch` | string | `"TRC"` | Pitch axis mode (fcs_axis_mode_t) |
| `modes.roll` | string | `"TRC"` | Roll axis mode (fcs_axis_mode_t) |
| `modes.yaw` | string | `"HDG HOLD"` | Yaw axis mode (fcs_yaw_mode_t) |
| `modes.heave` | string | `"ALT HOLD"` | Heave (collective) axis mode (fcs_heave_mode_t) |
| `modes.ap` | array of string | `["ALT", "HDG", "HOVER"]` | Engaged autopilot modes |
| `modes.armed` | array | `[]` | Always empty. Every AZOS autopilot mode engages when its button is pressed; none waits armed for a capture condition. The field is kept so that displays written for armed modes keep working. |
| `modes.hover` | string | `"HOLD"` | Phase of the automatic hover while HOVER is engaged in flight: `DECEL` (slowing down at 1.5 m/s^2) or `HOLD` (holding the position); `null` otherwise. |
| `sel.hdg` | number | `90.0` | Selected heading, deg |
| `sel.alt` | number | `30.0` | Selected altitude, m |
| `sel.spd` | number | `20.0` | Selected speed, m/s |
| `sel.wp_n` | number | `500.0` | Waypoint north, m |
| `sel.wp_e` | number | `0.0` | Waypoint east, m |
| `lanes[].id` | string | `"A"` | Lane letter |
| `lanes[].engaged` | boolean | `true` | Servo engage relay closed |
| `lanes[].state` | string | `"OPERATE"` | Lane state: `OFF`, `BOOT`, `PBIT`, `OPERATE`, `FAILED`, `HALTED`. `PBIT`, `OPERATE` and `FAILED` are the state the lane's software reports; `OFF` (lane powered off), `BOOT` (powered, software not running yet or no telemetry) and `HALTED` (stopped by its kernel) are the simulator's view of the processor ([control-law-design.md](../design/control-law-design.md) section 2.7). |
| `lanes[].health` | string | `"OK"` | Lane health from P2: `OK`, `DEGRADED`, `FAILED`. |
| `lanes[].pbit` | string | `"PASS"` | Power-up BIT status |
| `lanes[].impl` | string | `"float, parallel PI, forward Euler"` | The name of the lane's control-law implementation without its lane tag ("A: "). |
| `lanes[].cpu_pct` | number | `11.2` | Processor load of the last minor frame, % |
| `lanes[].max_exec_us` | number | `140` | Largest control-law execution time, us |
| `lanes[].overruns` | number | `0` | Execution-budget overruns |
| `lanes[].miscompares` | number | `0` | Times the lane's command miscompared with the vote (counted by the simulator) |
| `lanes[].faults` | number | `0` | Faults active in the lane's P2 |
| `lanes[].boots` | number | `1` | The number of times the lane has started since the simulator started. |
| `engines[].id` | number | `1` | Engine number |
| `engines[].switch` | string | `"FLY"` | Engine control switch: OFF, IDLE, FLY |
| `engines[].state` | string | `"FLY"` | Engine control state of the FADEC: `OFF`, `CRANK`, `LIGHTOFF`, `ACCEL`, `IDLE`, `FLY`, `OEI`, `RELIGHT`, `SHUTDOWN`, `MOTOR`, `ABORT`, `FAILED`. The displays show it in words: `STARTING` for the three start states, `FLY (OEI)`, `STOPPING`, `ABORTED` (`engineWord` in `js/engines.js`). |
| `engines[].abort` | string | `"NONE"` | Reason of the last start abort: `NONE`, `SWITCH`, `CRANK`, `NO LIGHT`, `HOT`, `HUNG`, `TIMEOUT`. |
| `engines[].relights` | number | `0` | Automatic relight attempts since power-up. |
| `fuel.valid` | boolean | `true` | `valid` is false while a tank gauge is invalid or out of range. |
| `fuel.qty_kg` | number | `412.6` | The fuel state the flight computer computes (source lane, HLR-FCS-163/168): `qty_kg` (filtered total of the three tank gauges), `burn_kgh` (filtered total of the two fuel-flow meters), `endurance_min` (usable fuel over the burn; `null` while the burn is below 20 kg/h or the quantity is invalid), `low` (the FUEL LOW caution condition: under 50 kg for 10 s, or a supply-tank low-level switch for 10 s). |
| `fuel.burn_kgh` | number | `238.4` | The fuel state the flight computer computes (source lane, HLR-FCS-163/168): `qty_kg` (filtered total of the three tank gauges), `burn_kgh` (filtered total of the two fuel-flow meters), `endurance_min` (usable fuel over the burn; `null` while the burn is below 20 kg/h or the quantity is invalid), `low` (the FUEL LOW caution condition: under 50 kg for 10 s, or a supply-tank low-level switch for 10 s). |
| `fuel.endurance_min` | number | `103.8` | The fuel state the flight computer computes (source lane, HLR-FCS-163/168): `qty_kg` (filtered total of the three tank gauges), `burn_kgh` (filtered total of the two fuel-flow meters), `endurance_min` (usable fuel over the burn; `null` while the burn is below 20 kg/h or the quantity is invalid), `low` (the FUEL LOW caution condition: under 50 kg for 10 s, or a supply-tank low-level switch for 10 s). |
| `fuel.low` | boolean | `false` | The fuel state the flight computer computes (source lane, HLR-FCS-163/168): `qty_kg` (filtered total of the three tank gauges), `burn_kgh` (filtered total of the two fuel-flow meters), `endurance_min` (usable fuel over the burn; `null` while the burn is below 20 kg/h or the quantity is invalid), `low` (the FUEL LOW caution condition: under 50 kg for 10 s, or a supply-tank low-level switch for 10 s). |
| `cas[].level` | string | `"WARNING"` | Alert level: `WARNING` (red), `CAUTION` (amber), `ADVISORY` (cyan). Sorted most severe first. |
| `cas[].text` | string | `"ENG 1 FAIL"` | Message text |
| `cas[].new` | boolean | `true` | The warning or caution has not been acknowledged yet (it flashes). |
| `cas[].why` | string | `"..."` |  |
| `cas[].do` | array of string | `["..."]` |  |
| `cas[].source` | string | `"..."` |  |
| `cas[].cause` | string | `"eng 1 flameout"` |  |
| `cas[].fault` | null | `null` |  |
| `cas[].values` | array | `[]` |  |
| `advice.current.msg` | number | `0` |  |
| `advice.current.text` | string | `"ENG 1 FAIL"` |  |
| `advice.current.level` | string | `"WARNING"` |  |
| `advice.current.why` | string | `"..."` |  |
| `advice.current.do` | array of string | `["..."]` |  |
| `advice.current.source` | string | `"..."` |  |
| `advice.current.cause` | string | `"eng 1 flameout"` |  |
| `advice.current.fault` | null | `null` |  |
| `advice.current.values` | array | `[]` |  |
| `advice.unack` | number | `1` |  |
| `crash.crashed` | boolean | `false` |  |
| `annunc.master_warning` | boolean | `true` | MASTER WARNING lamp |
| `annunc.master_caution` | boolean | `false` | MASTER CAUTION lamp |
| `annunc.aural` | string | `"ENG 1 FAIL"` | Text of the alert the aural generator sounds, or null |
| `maint.active` | boolean | `false` | Maintenance mode active |
| `maint.ibit` | string | `"IDLE"` | Initiated BIT status |
| `maint.ibit_progress` | number | `0` | Initiated BIT progress, % |
| `maint.rig` | string | `""` | Servo being rigged, empty when none |
| `injected` | array of string | `["ahrs B bias 10", "fuel 2 pump", "ch...` | One string per injected failure, in the words of its `fault` command without `fault` (sensor faults, `lane B halt`, `eng 1 flameout`, `fuel 2 pump`, `fuel main leak 150`, `oil mgb loss`, `chip eng1 on`, `freewheel 1 slip`, `vib tr on`, ...); bus faults as `bus &lt;bus> &lt;lane> &lt;fault> [value]`. Sending `fault &lt;first word> &lt;second word> none` (for a bus fault `bus &lt;bus> &lt;lane> none`) removes it. |
| `bus_cbit[].lane` | string | `"A"` |  |
| `bus_cbit[].tests[].id` | number | `0` |  |
| `bus_cbit[].tests[].name` | string | `"A429 parity rate"` |  |
| `bus_cbit[].tests[].period_ms` | number | `1000` |  |
| `bus_cbit[].tests[].last_s` | number | `12.0` |  |
| `bus_cbit[].tests[].runs` | number | `12` |  |
| `bus_cbit[].tests[].fails` | number | `0` |  |
| `bus_cbit[].tests[].level` | number | `0` |  |
| `bus_cbit[].tests[].detail` | number | `0` |  |
| `scenario.active` | boolean | `true` | A scenario is running |
| `scenario.id` | string | `"eng1_fail_cruise"` | Scenario identifier (file name without .scn) |
| `scenario.name` | string | `"Engine 1 failure in cruise"` | Scenario name |
| `scenario.t` | number | `3.7` | Seconds since the aircraft was released to the flight control system (`null` while the lanes engage). |
| `scenario.pending` | number | `1` | Timed commands still to run, from the scenario or from `at`. |
| `scenario.next` | number | `11.3` | Seconds until the next one, or `null`. |
| `env.wind_from` | number | `230` | Direction the mean wind blows from, deg |
| `env.wind_speed` | number | `16` | Mean wind speed at 10 m above the ground, m/s |
| `env.turb` | number | `0.6` | Turbulence intensity, 0..1 |
| `env.shear` | number | `0.16` | Wind shear exponent: the wind at height h is the 10 m wind times (h / 10 m)^shear (to 300 m) |
| `env.gust_amp` | number | `10` | Largest peak of the discrete gusts, m/s (0 = no gusts) |
| `env.gust_period` | number | `5` | Mean time between gusts, s |
| `env.oat` | number | `15` | Outside air temperature at the field, deg C |
| `env.elev` | number | `0` | Field elevation, m |
| `env.vis` | number | `3000` | Visibility, m (display and camera only) |
| `env.cloud_base` | number | `400` | Cloud base above the field, m (display and camera only) |
| `env.cloud_cover` | number | `0.95` | Cloud cover, 0..1 (display and camera only) |
| `env.rain` | number | `0.8` | Rain, 0..1 (display and camera only) |
| `env.hour` | number | `17` | Local time of day, h (display and camera only) |
| `env.dens_alt` | number | `400` | Density altitude at the aircraft, m |
| `env.sigma` | number | `0.962` | Air density at the aircraft divided by the ISA sea-level density |
| `env.microburst.n` | number | `2739` | Microburst centre north, m |
| `env.microburst.e` | number | `593` | Microburst centre east, m |
| `env.microburst.radius` | number | `400` | Microburst core radius, m |
| `env.microburst.speed` | number | `8` | Microburst peak downdraft, m/s |
| `geo.lat` | number | `47.447942` | `lat`, `lon`: origin, degrees WGS84, 7 decimals. |
| `geo.lon` | number | `-122.310276` | `lat`, `lon`: origin, degrees WGS84, 7 decimals. |
| `geo.elev` | number | `119.1` | Origin elevation, metres above mean sea level. |
| `geo.name` | string | `"KSEA RWY 16L"` | Free text (may be empty). |
| `geo.terrain` | boolean | `true` | A terrain grid is loaded (otherwise the ground is flat at the origin's elevation). At start: the last origin set with `geo origin` from the ground station, kept in `geo_origin.cfg` next to the NVM folder (`--nvm`), else `47.46380`, `-122.30800`, `132`, `KSEA`; a `--scenario` with its own origin replaces it. The simulation library's own default (tests, `world_init`) is `52.0`, `5.0`, `0`, `AZOS pad`. |
| `os[].id` | string | `"A"` |  |
| `os[].state` | string | `"RUNNING"` |  |
| `bit.t` | number | `12.3` |  |
| `bit.lanes` | array | `[]` |  |
| `bit.mce` | array | `[]` |  |
| `pad.backend` | string | `"sdl"` | One of `sdl` (built with SDL3) or `none`. |
| `pad.enabled` | boolean | `true` | Native input allowed (not `--no-pad`) and switched on (`pad on`). |
| `pad.connected` | boolean | `true` | A controller is open. |
| `pad.active` | boolean | `true` | It has control of the cockpit inceptors (it takes control when a stick moves; an `in` command from the ground station takes it back). While `enabled` and `connected` are true the ground station does not read the gamepad itself, and sends `in` only while the keyboard flies. |
| `pad.name` | string | `"DualSense Wireless Controller"` |  |
| `pad.kind` | string | `"PS5"` | One of `PS5`, `PS4`, `XBOX`, ...; `conn`: `usb` or `bluetooth`; `count`: controllers found; `error`: why there is none. |
| `pad.conn` | string | `"usb"` |  |
| `pad.count` | number | `1` |  |
| `pad.error` | string | `""` |  |
| `camera.on` | boolean | `true` |  |
| `camera.w` | number | `480` |  |
| `camera.h` | number | `270` |  |
| `camera.hz` | number | `10.0` |  |
| `camera.latency_ms` | number | `60.0` |  |
| `camera.baseline_m` | number | `2.0` |  |
| `camera.f_px` | number | `500.0` |  |
| `camera.seq` | number | `123` |  |
| `camera.t` | number | `12.3` |  |
| `camera.exp_ms` | number | `0.427` |  |
| `camera.gain` | number | `1.0` |  |
| `camera.mean` | array of number | `[94.0, 93.8]` |  |
| `camera.valid` | array of boolean | `[true, true]` |  |
| `camera.fault` | array of string | `["none", "none"]` |  |
| `camera.noise` | number | `1.0` |  |
| `camera.frame_ms` | number | `9.5` |  |
| `camera.slice_ms` | number | `0.18` |  |

<!-- END GENERATED: status -->

### Structures

<!-- BEGIN GENERATED: structs (tools/gen_glossary.py; edits here are overwritten) -->

Generated from 138 headers: every `typedef struct`, 312 structures with 3932 fields. Unit and meaning come from the comment of each field.

#### `apps/fcs/include/fcs_act.h`

**`fcs_act_chan_t`**: One MCE channel as a lane sees it.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `state` | `azos_u8` |  | FCS_CH_\* |
| `flags` | `azos_u8` |  | FCS_ACTF_\* |
| `xalive` | `azos_u8` |  | Cross-channel link bits reported by the channel |
| `disc` | `azos_u8` |  | HAL_MCE_DISC_\* reported by the channel |
| `bit` | `azos_u16` |  | HAL_MCE_BIT_\* (low 16 bits) reported by the channel |
| `current` | `azos_f32` |  | Channel current, A |

**`fcs_act_unit_t`**: One actuator as a lane sees it.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `eq` | `azos_f32` |  | This lane's equalisation offset, normalised |
| `ff_pct` | `azos_f32` | % rated | Force fight: half the spread of the engaged channels' currents |
| `flags` | `azos_u8` |  | FCS_ACTU_\* |

**`fcs_act_p0_t`**: Actuator management data of P0.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `st` | `hal_mce_status_t[HAL_ACTS]` |  | Last accepted status of the own channels |
| `have` | `azos_bool[HAL_ACTS]` |  | A status was accepted since start |
| `last_seq` | `azos_u16[HAL_ACTS]` |  | Sequence number of the last status seen (status 2 frames accepted) |
| `stale` | `azos_u8[HAL_ACTS]` |  | Frames without a fresh, intact status |
| `bad` | `azos_u8[HAL_ACTS]` |  | Status frames rejected in a row (end-to-end check, from the HAL) |
| `ch` | `fcs_act_chan_t[HAL_ACTS][HAL_LANES]` |  | Every channel (own: status; others: CCDL) |
| `unit` | `fcs_act_unit_t[HAL_ACTS]` |  | Every actuator |
| `disengage` | `azos_bool[HAL_ACTS]` |  | Own channel commanded off (latched) |
| `ff_count` | `azos_u8[HAL_ACTS]` |  | Force-fight persistence |
| `byp_count` | `azos_u8[HAL_ACTS][HAL_HYD]` |  | Uncommanded-bypass persistence |
| `nochan_count` | `azos_u8[HAL_ACTS]` |  | No-channel persistence |
| `backup` | `azos_bool` |  | An own channel with a fresh status is in backup mode |
| `bk_link` | `azos_bool` |  | An own channel with a fresh status hears the backup control unit |
| `bk_known` | `azos_bool` |  | An own channel has a fresh status |
| `reset_seen` | `azos_u32` |  | FCC reset count handled |
| `reset_frames` | `azos_u8` |  | Frames left with the reset request |

#### `apps/fcs/include/fcs_cond.h`

**`fcs_bq_coef_t`**: Second-order IIR section coefficients (a0 = 1).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `b0` | `azos_f32` |  |  |
| `b1` | `azos_f32` |  |  |
| `b2` | `azos_f32` |  |  |
| `a1` | `azos_f32` |  |  |
| `a2` | `azos_f32` |  |  |

**`fcs_bq_state_t`**: Second-order IIR section state (direct form I).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `x1` | `azos_f32` |  |  |
| `x2` | `azos_f32` |  |  |
| `y1` | `azos_f32` |  |  |
| `y2` | `azos_f32` |  |  |
| `primed` | `azos_bool` |  | Initialised to steady state on the first sample |

**`fcs_cond_t`**: Input-conditioning state of one lane (partition P0).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `notch` | `fcs_bq_state_t[FCP_IMU_N]` |  | Rotor notch on p, q, r, ax, ay, az |
| `acc_lp` | `fcs_bq_state_t[FCP_IMU_N-FCP_IMU_ACC0]` |  | Accelerometer low-pass |
| `stick_lp` | `fcs_bq_state_t[FCP_INC_N]` |  | Inceptor low-pass |
| `stick_hist` | `azos_f32[FCP_INC_N][FCP_MEDIAN_HIST]` |  | Last raw inceptor samples, newest first |
| `stick_init` | `azos_bool` |  | Inceptor history initialised |
| `spike_n` | `azos_u16` |  | Spikes in the current window |
| `spike_win` | `azos_u16` |  | Frames into the window |
| `spike_hold` | `azos_bool` |  | The last window had too many spikes |
| `filter_hold` | `azos_u16` |  | Frames left to report a non-finite filter output |
| `imu_prev` | `azos_f32[FCP_IMU_N]` |  | Raw IMU of the last frame |
| `imu_same` | `azos_u16` |  | Identical raw IMU frames while the vote changed |
| `mag_prev` | `azos_f32[FCP_MAG_N]` |  | Raw magnetometer of the last frame |
| `mag_same` | `azos_u16` |  | Identical raw magnetometer frames while the vote changed |
| `vimu_prev` | `azos_f32[FCP_IMU_N]` |  | Voted IMU of the last frame |
| `vmag_prev` | `azos_f32[FCP_MAG_N]` |  | Voted magnetometer of the last frame |
| `imu_stuck` | `azos_bool` |  | Latched frozen-sensor detections |
| `mag_stuck` | `azos_bool` |  | Latched frozen-sensor detections |
| `imu_temp_n` | `azos_u16` |  | IMU over-temperature persistence |
| `press_n` | `azos_u16` |  | Pressure out-of-range persistence |
| `pitot_heat_n` | `azos_u16` |  | Heater-current persistence |
| `tat_heat_n` | `azos_u16` |  | Heater-current persistence |
| `mag_range_n` | `azos_u16` |  | Field-strength persistence |
| `tot_x` | `azos_f32[HAL_ENGINES]` | deg C | TOT lead compensation: last input |
| `tot_y` | `azos_f32[HAL_ENGINES]` | deg C | TOT lead compensation: last output |
| `tot_init` | `azos_bool[HAL_ENGINES]` |  | TOT lead compensation initialised |
| `alt_prev` | `azos_f32` | m | Pressure altitude of the last frame |
| `rate_f` | `azos_f32` | m/s | Filtered pressure vertical speed |
| `air_init` | `azos_bool` |  | Air-data rate filter initialised |
| `faults` | `azos_u32` |  | CF_\* detections this frame |
| `lon_out` | `azos_bool` |  | Stick outside the dead band (with hysteresis) |
| `lat_out` | `azos_bool` |  | Stick outside the dead band (with hysteresis) |
| `ped_out` | `azos_bool` |  | Stick outside the dead band (with hysteresis) |
| `coll_out` | `azos_bool` |  | Collective outside the detent (with hysteresis) |
| `lon` | `azos_f32` |  | Shaped stick: 0 in the dead band, rescaled outside |
| `lat` | `azos_f32` |  | Shaped stick: 0 in the dead band, rescaled outside |
| `ped` | `azos_f32` |  | Shaped stick: 0 in the dead band, rescaled outside |
| `btn_lock` | `azos_u16[FCP_BTNS]` |  | Lockout frames left per button |
| `btn_held` | `azos_u16[FCP_BTNS]` |  | Consecutive frames reported per button |
| `btn_stuck` | `azos_bool` |  | A button is stuck |
| `invalid_n` | `azos_u16[SG_COUNT][HAL_LANES]` |  | Invalid-indication persistence counters |

**`fcs_navf_t`**: Navigation-filter state (partition P0).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `vn` | `azos_f32` | m) estimates | Horizontal velocity (true north and east, m/s) and position (north and east of the anchor |
| `ve` | `azos_f32` | m) estimates | Horizontal velocity (true north and east, m/s) and position (north and east of the anchor |
| `pn` | `azos_f32` | m) estimates | Horizontal velocity (true north and east, m/s) and position (north and east of the anchor |
| `pe` | `azos_f32` | m) estimates | Horizontal velocity (true north and east, m/s) and position (north and east of the anchor |
| `anchor` | `hal_geo_t` |  | Navigation anchor: the WGS-84 position the horizontal position estimates and the voted GNSS position are measured from; it follows the aircraft |
| `anchor_ok` | `azos_bool` |  | The anchor has been given a position |
| `kn` | `azos_f32` |  | Metres of a latitude and of a longitude code at the anchor |
| `ke` | `azos_f32` |  | Metres of a latitude and of a longitude code at the anchor |
| `h_vn` | `azos_f32[FNP_DELAY]` |  | Past estimates |
| `h_ve` | `azos_f32[FNP_DELAY]` |  | Past estimates |
| `h_pn` | `azos_f32[FNP_DELAY]` |  | Past estimates |
| `h_pe` | `azos_f32[FNP_DELAY]` |  | Past estimates |
| `alt` | `azos_f32` |  | Vertical estimates |
| `hdot` | `azos_f32` |  | Vertical estimates |
| `h_alt` | `azos_f32[FNP_DELAY]` |  |  |
| `h_hdot` | `azos_f32[FNP_DELAY]` |  |  |
| `head` | `azos_u8` |  | Ring position of the oldest estimate |
| `h_init` | `azos_bool` |  | Horizontal and vertical filters initialised |
| `v_init` | `azos_bool` |  | Horizontal and vertical filters initialised |
| `reject_n` | `azos_u16` |  | Frames of continuous GNSS rejection |
| `coast_n` | `azos_u16` |  | Frames without GNSS |
| `reset_hold` | `azos_u16` |  | Frames left to report a filter reset |
| `settle_n` | `azos_u16` |  | Consecutive frames using the GNSS since the last reset |
| `v_gnss` | `azos_bool` |  | Vertical filter aligned to the GNSS (or a biased pressure altitude) |
| `v_align_n` | `azos_u16` |  | Frames since the vertical filter started on an unbiased pressure altitude |
| `ra_ground` | `azos_f32` | m | Ground elevation under the aircraft (GNSS minus radar height) |
| `ra_init` | `azos_bool` |  | Ground elevation estimate valid |
| `ra_gap_n` | `azos_u16` |  | Frames without a radar-aided altitude reference |
| `baro_bias` | `azos_f32` | m | Pressure altitude minus GNSS altitude |
| `baro_init` | `azos_bool` |  |  |
| `baro_init_n` | `azos_u16` |  | Frames with GNSS and air data valid before initialisation |
| `wind_n` | `azos_f32` | m/s | Wind estimate |
| `wind_e` | `azos_f32` | m/s | Wind estimate |
| `wind_init` | `azos_bool` |  |  |
| `slip_f` | `azos_f32` | N | Filtered side-force balance of the sideslip measurement |
| `slip_init` | `azos_bool` |  | slip_f holds a sample |
| `ias_n` | `azos_u16` |  | Disagreement persistence counters |
| `alt_n` | `azos_u16` |  | Disagreement persistence counters |
| `vs_n` | `azos_u16` |  | Disagreement persistence counters |
| `hdg_n` | `azos_u16` |  | Disagreement persistence counters |
| `ias_ok_n` | `azos_u16` |  | Agreement persistence counters |
| `alt_ok_n` | `azos_u16` |  | Agreement persistence counters |
| `vs_ok_n` | `azos_u16` |  | Agreement persistence counters |
| `hdg_ok_n` | `azos_u16` |  | Agreement persistence counters |
| `ias_unrel` | `azos_bool` |  | Declarations |
| `alt_unrel` | `azos_bool` |  | Declarations |
| `vs_unrel` | `azos_bool` |  | Declarations |
| `hdg_dis` | `azos_bool` |  | Declarations |
| `mag_var` | `azos_f32` | rad east | Magnetic variation of the last valid GNSS fix |
| `mag_var_ok` | `azos_bool` |  | A magnetic variation has been received |
| `tat_n` | `azos_u16[HAL_LANES]` |  | Air temperature probe miscompare persistence |
| `tat_bad` | `azos_u8` |  | Lanes whose air temperature probe is excluded |
| `tat` | `azos_f32` | deg C | Voted air temperature probe reading |
| `tat_ok` | `azos_bool` |  |  |
| `hgt_n` | `azos_u32` |  | Frames without a radar track and without a height that confirms the radars out of range (LLR-FCS-NAV-351) |
| `beam_n` | `azos_u32` |  | Frames of those beyond the radar's beam, since a radar last tracked (bounded by FNP_HGT_BEAM_HOLD) |
| `hgt_inv` | `azos_bool` |  | Height above ground declared invalid |
| `faults` | `azos_u16` |  | NF_\* detections this frame |

#### `apps/fcs/include/fcs_cue.h`

**`fcs_cue_state_t`**: Cue state of partition P0.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `own` | `hal_inceptor_cue_t` |  | This lane's cue this frame (before the vote) |
| `voted` | `hal_inceptor_cue_t` |  | Cue after the cross-lane vote, as written to the HAL |
| `stop_f` | `azos_f32` | 0..1 | Filtered soft-stop lever position |
| `trim_coll` | `azos_f32` | 0..1 | Trim collective remembered in steady flight |
| `stop_init` | `azos_bool` |  | stop_f holds a value |
| `trim_ok` | `azos_bool` |  | trim_coll holds a value |
| `fault` | `azos_u8` |  | CUE_FLT_\* bits of this frame |

#### `apps/fcs/include/fcs_dt_types.h`

**`fcs_fuel_state_t`**: Fuel state for the displays and the flight management (P1 to P0, P2 and P3).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `qty_kg` | `azos_f32` |  | Fuel on board, kg (sum of the tanks, filtered) |
| `burn_kgh` | `azos_f32` | kg/h | Fuel flow of both engines (filtered) |
| `endurance_min` | `azos_f32` |  | Usable fuel at the present burn, min (0 when not computed) |
| `valid` | `azos_bool` |  | Quantity valid |
| `endurance_ok` | `azos_bool` |  | Endurance computed: quantity and flows valid, burn above the minimum |
| `low` | `azos_bool` |  | FUEL LOW: quantity low or a supply-tank low-level switch closed |
| `pad` | `azos_u8` |  | Alignment |

**`fcs_dt_status_t`**: Drive-train monitoring result (P1 to P2).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `eng` | `azos_u16[HAL_ENGINES]` | bits | Confirmed detections per engine (1 &lt;&lt; DTE_\*) |
| `sys` | `azos_u16` | bits | Confirmed aircraft detections (1 &lt;&lt; DTS_\*) |
| `pad` | `azos_u16` |  | Alignment |
| `fuel` | `fcs_fuel_state_t` |  | Fuel state |

**`fcs_dt_tlm_t`**: Drive-train and fuel telemetry (P1 to P3): the last valid readings; the sensor detections (DTE_SENS_\*, DTS_\*_SENS_\*) tell when they are not valid.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `n2` | `azos_f32[HAL_ENGINES]` | % | Power-turbine speed |
| `fuel_flow` | `azos_f32[HAL_ENGINES]` | kg/h | Fuel flow |
| `fuel_press` | `azos_f32[HAL_ENGINES]` | bar | Engine-inlet fuel pressure |
| `oil_press` | `azos_f32[HAL_ENGINES]` | bar | Engine oil pressure (voted) |
| `oil_temp` | `azos_f32[HAL_ENGINES]` | deg C | Engine oil temperature |
| `mgb_press` | `azos_f32` | bar | Main gearbox oil pressure |
| `mgb_temp` | `azos_f32` | deg C | Main gearbox oil temperature |
| `tgb_temp` | `azos_f32` | deg C | Tail gearbox oil temperature |
| `mgb_tq` | `azos_f32` | % | Main gearbox torque |
| `vib` | `azos_f32[DT_VIB_COUNT]` |  | Vibration 1/rev, 4/rev and tail shaft (DT_VIB_\*), in/s |
| `qty` | `azos_f32[HAL_FUEL_TANKS]` | kg | Fuel per tank (HAL_TANK_\*) |
| `discretes` | `azos_u16` |  | Bits DTD_\* |
| `pad` | `azos_u16` |  | Alignment |
| `st` | `fcs_dt_status_t` |  | Detections and fuel state |

**`fcs_dt_t`**: Drive-train monitoring state of partition P1.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `mon` | `hal_engine_mon_t[HAL_ENGINES]` |  | Engine monitoring sensors, last valid reading |
| `mon_ok` | `azos_bool[HAL_ENGINES]` |  | Engine monitoring read valid this frame |
| `dt` | `hal_drivetrain_t` |  | Transmission sensors, last valid reading |
| `dt_ok` | `azos_bool` |  | Transmission read valid this frame |
| `fuel` | `hal_fuel_t` |  | Fuel sensors, last valid reading |
| `fuel_ok` | `azos_bool` |  | Fuel read valid this frame |
| `eng_cnt` | `azos_u16[HAL_ENGINES][DTE_COUNT]` | half-rate frames | Persistence counters |
| `sys_cnt` | `azos_u16[DTS_COUNT]` | half-rate frames | Persistence counters |
| `osp_cnt` | `azos_u16[HAL_ENGINES]` |  | Overspeed persistence, full-rate frames |
| `osp_trip` | `azos_bool[HAL_ENGINES]` |  | Overspeed trip latched until the engine is OFF |
| `qty_f` | `azos_f32` | kg | Filtered fuel on board |
| `burn_f` | `azos_f32` | kg/h | Filtered fuel flow of both engines |
| `fuel_init` | `azos_bool` |  | Quantity filter holds a value |
| `burn_init` | `azos_bool` |  | Burn filter holds a value |
| `leak_q0` | `azos_f32` | kg | Filtered fuel at the start of the leak window |
| `leak_burn` | `azos_f32` | kg | Fuel measured burned in the window |
| `leak_t` | `azos_f32` | s | Time into the window |
| `leak_n` | `azos_u8` |  | Windows in a row with an excess loss |
| `st` | `fcs_dt_status_t` |  | Latest result |
| `tr_ok` | `azos_bool` |  | Tail gearbox speed monitored (sensors usable, rotor speed valid and driven) |

**`fcs_dt_ctx_t`**: Engine context of the monitors, from the engine control of P1.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `running` | `azos_bool[HAL_ENGINES]` |  | Engine in IDLE, FLY or OEI |
| `n1` | `azos_f32[HAL_ENGINES]` | % | Voted N1 |
| `oil_press` | `azos_f32[HAL_ENGINES]` | bar | Voted engine oil pressure |
| `eng_ok` | `azos_bool[HAL_ENGINES]` |  | Voted engine data valid |
| `nr` | `azos_f32` | % | Rotor speed |
| `nr_ok` | `azos_bool` |  | Rotor speed valid |

#### `apps/fcs/include/fcs_elec.h`

**`fcs_elec_t`**: Electrical monitoring data of P2.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `d` | `hal_elec_t` |  | Last valid data of the electrical power monitor |
| `ok` | `azos_bool` |  | The data were valid in the last run |
| `count` | `azos_u16[ELC_M_COUNT]` |  | Persistence counters, 80 Hz runs |
| `det` | `azos_bool[ELC_M_COUNT]` |  | Confirmed detections |
| `endurance_min` | `azos_f32` |  | Battery endurance, min; ELC_ENDURANCE_NONE unless on battery only |

#### `apps/fcs/include/fcs_fms.h`

**`fcs_fms_faults_t`**: FMS faults reported to P2 (bit f of active: fault f active, with detail[f]).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `active` | `azos_u32` |  | Active faults, bit per fcs_fms_flt_t |
| `detail` | `azos_u8[FMS_FLT_COUNT]` |  | Detail of each fault |

**`fcs_fms_tlm_t`**: Flight-management telemetry (part of the P0 telemetry).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `phase` | `azos_u8` |  | fcs_fms_phase_t |
| `route_stat` | `azos_u8` |  | fcs_route_stat_t of the latest upload |
| `leg` | `azos_u8` |  | Active waypoint (the leg flown leads to it) |
| `n_wpt` | `azos_u8` |  | Waypoints of the loaded route |
| `flags` | `azos_u8` |  | FMS_F_\* bits |
| `go_arounds` | `azos_u8` |  | Go-arounds flown in this mission |
| `bad` | `azos_u8` |  | Failing waypoint (or count) of a rejected upload |
| `why` | `azos_u8` |  | fcs_fms_why_t: why the last FMS engagement was refused or dropped |
| `route_id` | `azos_u32` |  | Upload number of the loaded route, 0 for none |
| `dtg` | `azos_f32` | m | Distance to go along the route |
| `eta` | `azos_f32` | s | Estimated time to touchdown |
| `xte` | `azos_f32` |  | Cross-track error, m, right of the path positive |
| `alt_tgt` | `azos_f32` | m | Altitude target on the vertical path |
| `spd_tgt` | `azos_f32` | m/s | Ground-speed target |
| `wpt_dist` | `azos_f32` | m | Distance to the active waypoint |
| `crs` | `azos_f32` | rad | Desired track |
| `path_dev` | `azos_f32` | m | Altitude minus the altitude target |
| `tod` | `azos_f32` | m | Distance to the top of descent (0: none ahead) |
| `path_state` | `azos_u8` |  | fcs_path_state_t |
| `path_n` | `azos_u8` |  | Points of the path flown |
| `path_leg` | `azos_u8` |  | Active point of the path (leg is the route waypoint it leads to) |
| `page` | `azos_u8` |  | Page of the path in pg: points from page x PLN_TLM_PAGE on |
| `path_crc` | `azos_u32` |  | CRC of the path flown (the route CRC when it is the route itself) |
| `plan_err` | `azos_u8` |  | fcs_plan_err_t of the last plan |
| `obst_n` | `azos_u8` |  | Obstacles in the map |
| `prox` | `azos_u8` |  | Obstacle closer than PLN_PROX_D, plus 1 (0: none) |
| `flags2` | `azos_u8` |  | FMS_F2_\* bits |
| `msa` | `azos_f32` | m above mean sea level | Minimum safe altitude of the active leg (0: none) |
| `min_alt` | `azos_f32` | m above mean sea level | The minimum that applies now: the lowest of msa, the climb-out line and the approach path (0: none) |
| `fuel_dest` | `azos_f32` | kg | Usable fuel predicted at the destination (FMS_F2_FUEL) |
| `fuel_res` | `azos_f32` | kg | Final reserve at the cruise's burn (FMS_F2_FUEL) |
| `pg` | `fcs_plan_pt_t[PLN_TLM_PAGE]` |  | Points of the page (beyond path_n: zero) |

**`fcs_fms_cmd_t`**: Flight-management commands to the guidance.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `lat` | `azos_bool` |  | Lateral and speed commands valid |
| `vert` | `azos_bool` |  | Vertical-speed command valid |
| `phi_cmd` | `azos_f32` | rad | Bank command in forward flight |
| `spd_cmd` | `azos_f32` | m/s | Forward ground-speed target in forward flight |
| `vn_cmd` | `azos_f32` | m/s | North ground-velocity command at low speed |
| `ve_cmd` | `azos_f32` | m/s | East ground-velocity command at low speed |
| `psi_cmd` | `azos_f32` | rad | Heading command at low speed |
| `hdot_cmd` | `azos_f32` | m/s up | Vertical-speed command |
| `alt_tgt` | `azos_f32` | m | Altitude target (shown as the altitude reference) |

**`fcs_fms_in_t`**: Inputs of one flight-management step.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `route` | `const hal_route_t *` |  | Route read through the HAL (NULL or route_rd false: none) |
| `route_rd` | `azos_bool` |  | The route read succeeded |
| `n_peer` | `azos_u8` |  | Other lanes fresh and operating |
| `peer_id` | `azos_u32[FMS_PEERS]` |  | Their upload numbers |
| `peer_crc` | `azos_u32[FMS_PEERS]` |  | Their route CRCs |
| `peer_stat` | `azos_u8[FMS_PEERS]` |  | Their validation results (fcs_route_stat_t) |
| `peer_lane` | `azos_u8[FMS_PEERS]` |  | Their lane numbers |
| `n_eq` | `azos_u8` |  | Other lanes with a fresh command message, operating |
| `eq_id` | `azos_u32[FMS_PEERS]` |  | Their active (loaded) route upload numbers, 0 for none |
| `eq_crc` | `azos_u32[FMS_PEERS]` |  | Their active route CRCs |
| `eq_leg` | `azos_u8[FMS_PEERS]` |  | Their active waypoints |
| `eq_phase` | `azos_u8[FMS_PEERS]` |  | Their mission phases (fcs_fms_phase_t) |
| `eq_lane` | `azos_u8[FMS_PEERS]` |  | Their lane numbers |
| `eq_ob_id` | `azos_u32[FMS_PEERS]` |  | Their latest obstacle list upload numbers (0: none) |
| `eq_ob_crc` | `azos_u32[FMS_PEERS]` |  | Their CRCs |
| `eq_ob_stat` | `azos_u8[FMS_PEERS]` |  | Their checks (obst_icd_result_t, 0: valid) |
| `eq_path_crc` | `azos_u32[FMS_PEERS]` |  | Their path CRCs (0: no path) |
| `obst` | `const hal_obstacles_t *` |  | Obstacle list read through the HAL |
| `obst_rd` | `azos_bool` |  | The obstacle list read succeeded |
| `obst_sup` | `azos_bool` |  | The HAL reads obstacle lists (else the route is flown as uploaded) |
| `sensed` | `const fcs_vis_set_t *` |  | Sensed obstacles kept by the lanes (fcs_vis.c; NULL: none) |
| `wind_n` | `azos_f32` | m/s | Estimated wind (toward) |
| `wind_e` | `azos_f32` | m/s | Estimated wind (toward) |
| `engaged` | `azos_bool` |  | FMS mode engaged |
| `on_ground` | `azos_bool` |  | Weight on wheels |
| `gnd_run` | `azos_bool` |  | Flight phase GROUND_RUN (rotor at flight speed on the ground) |
| `nav_ok` | `azos_bool` |  | NORMAL law with valid attitude, velocity, position and altitude |
| `auto_to` | `azos_bool` |  | AUTO T/O engaged |
| `auto_land` | `azos_bool` |  | AUTO LAND engaged |
| `fwd` | `azos_bool` |  | Guidance in forward-flight mode |
| `oei` | `azos_bool` |  | One engine inoperative |
| `no_ga` | `azos_bool` |  | No go-around: the tail rotor drive has failed (the approach ends in an autorotative landing) |
| `agl_ok` | `azos_bool` |  | Height above ground valid |
| `hgt_inv` | `azos_bool` |  | Height above ground declared invalid (no radar track, HLR-FCS-351): no AUTO LAND |
| `ra_ok` | `azos_bool` |  | Radar height valid and within the radar's range |
| `gnd_ok` | `azos_bool` |  | Ground elevation learned from the radar altimeter |
| `gnd_elev` | `azos_f32` | m above mean sea level | That ground elevation (filtered) |
| `pos` | `hal_geo_t` |  | Position, WGS-84 |
| `pos_ok` | `azos_bool` |  | The position is valid (the horizontal navigation filter runs) |
| `fuel_ok` | `azos_bool` |  | fuel_kg and burn_kgh are valid (quantity and both fuel flows) |
| `fuel_kg` | `azos_f32` | kg | Usable fuel on board |
| `burn_kgh` | `azos_f32` | kg/h | Fuel flow of both engines (filtered) |
| `alt` | `azos_f32` | m | Altitude above mean sea level |
| `agl` | `azos_f32` | m | Height above ground |
| `vn` | `azos_f32` |  | Ground velocity, m/s: given along true north and east; inside the step, in the axes of the flight frame at the aircraft |
| `ve` | `azos_f32` |  | Ground velocity, m/s: given along true north and east; inside the step, in the axes of the flight frame at the aircraft |
| `tvn` | `azos_f32` | m/s | Ground velocity along true north and east |
| `tve` | `azos_f32` | m/s | Ground velocity along true north and east |
| `pos_n` | `azos_f32` | m | Position in the flight frame (route coordinates) |
| `pos_e` | `azos_f32` | m | Position in the flight frame (route coordinates) |
| `upos_n` | `azos_f32` | m | Position in the frame of the route's reference point (the frame of the obstacle map) |
| `upos_e` | `azos_f32` | m | Position in the frame of the route's reference point (the frame of the obstacle map) |
| `uwind_n` | `azos_f32` | m/s | The wind in the axes of that frame at the aircraft |
| `uwind_e` | `azos_f32` | m/s | The wind in the axes of that frame at the aircraft |
| `uvel_n` | `azos_f32` | m/s | The ground velocity in the axes of that frame |
| `uvel_e` | `azos_f32` | m/s | The ground velocity in the axes of that frame |

**`fcs_fms_out_t`**: Outputs of one flight-management step besides the guidance commands.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `ap_set` | `azos_u16` |  | Autopilot modes to engage (AP_\* bits) |
| `ap_clr` | `azos_u16` |  | Autopilot modes to drop (AP_\* bits) |
| `disc` | `azos_bool` |  | Annunciate an autopilot disconnect (FMS dropped by a lost condition) |
| `hold` | `azos_bool` |  | Engage position hold at hold_g |
| `hold_g` | `hal_geo_t` |  | Position hold point, WGS-84 |

**`fcs_fms_t`**: Flight-management state of one lane.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `cand` | `hal_route_t` |  | This lane's latest valid upload (WGS-84, as uploaded) |
| `own_id` | `azos_u32` |  | Upload number read through the HAL (0: none) |
| `own_crc` | `azos_u32` |  | Its CRC |
| `own_stat` | `azos_u8` |  | Its validation result (fcs_route_stat_t) |
| `bad` | `azos_u8` |  | Waypoint (or count) that failed the validation |
| `stat` | `azos_u8` |  | Status reported: validation and agreement |
| `pend` | `azos_u16` |  | FMS steps spent waiting for agreement |
| `loaded` | `azos_bool` |  | A route is loaded |
| `up` | `hal_route_t` |  | The loaded route as uploaded (WGS-84) |
| `route` | `fcs_route_t` | m | The loaded route in the frame of its reference point |
| `uf` | `fcs_frame_t` |  | The frame of the route's reference point: obstacle map, path planning and the path in the telemetry |
| `lf` | `fcs_frame_t` |  | The flight frame: centred on the active path point, in the coordinates of uf there (fcs_frame_align) |
| `lf_ok` | `azos_bool` |  | lf, pt[] and the leg start are those of the active point |
| `fx` | `fcs_fix_t` |  | The aircraft in the flight frame in this step |
| `gpt` | `hal_geo_t[PLN_PATH_MAX]` |  | Path points, WGS-84 |
| `msa` | `azos_f32[HAL_ROUTE_MAX]` | m above mean sea level | Minimum safe altitude of the leg to each route waypoint |
| `msa_ok` | `azos_bool[HAL_ROUTE_MAX]` |  | The leg declares one (and is not the landing leg) |
| `dep_ok` | `azos_bool` |  | dep_g and dep_alt are those of this mission's start |
| `dep_g` | `hal_geo_t` |  | Where the mission started (the first engagement), WGS-84 |
| `dep_alt` | `azos_f32` | m above mean sea level | Altitude there then |
| `msa_timer` | `azos_u16` |  | Consecutive steps below the minimum that applies |
| `min_alt` | `azos_f32` | m | The minimum that applies now (0: none) |
| `fuel_pred` | `azos_bool` |  | fuel_dest and fuel_res are a prediction of this mission |
| `fuel_low` | `azos_bool` |  | The prediction is below the final reserve, time passed |
| `fuel_timer` | `azos_u16` |  | Consecutive steps with the prediction below the reserve |
| `fuel_dest` | `azos_f32` | kg | Usable fuel predicted at the destination |
| `fuel_res` | `azos_f32` | kg | Final reserve at the cruise's burn |
| `burn_crz` | `azos_f32` | kg/h | Fuel flow of the cruise: the present one in CRUISE, kept after |
| `from_g` | `hal_geo_t` |  | Start of the active leg, WGS-84 |
| `alt_msl` | `azos_f32[PLN_PATH_MAX]` | m | Path point altitudes above mean sea level |
| `len` | `azos_f32[PLN_PATH_MAX]` | m | Length of the leg from path point k - 1 to k (k >= 1) |
| `rem` | `azos_f32[PLN_PATH_MAX]` | m | Path distance from point k to the last one |
| `phase` | `azos_u8` |  | fcs_fms_phase_t |
| `to` | `azos_u8` |  | Active point of the path flown |
| `ga` | `azos_u8` |  | Go-arounds flown |
| `started` | `azos_bool` |  | Mission under way |
| `was_engaged` | `azos_bool` |  | FMS mode engaged in the last step |
| `avail` | `azos_bool` |  | FMS mode can be engaged (set by the process) |
| `oei` | `azos_bool` |  | OEI limits applied |
| `from_n` | `azos_f32` | m | Start of the active leg in the flight frame |
| `from_e` | `azos_f32` | m | Start of the active leg in the flight frame |
| `fix` | `azos_bool` |  | Flying to the go-around re-entry fix |
| `fix_n` | `azos_f32` | m | Re-entry fix |
| `fix_e` | `azos_f32` | m | Re-entry fix |
| `reentry` | `azos_bool` |  | Final approach after a go-around (missed-approach level) |
| `fin_un` | `azos_f32` |  | Final approach track when the go-around began |
| `fin_ue` | `azos_f32` |  | Final approach track when the go-around began |
| `ga_hold` | `azos_bool` |  | Hover in the go-around: after the last one, at the end of a straight climb-out, or the climb-out blocked |
| `ga_way` | `azos_u8` |  | The go-around planned (FMS_GA_\*) |
| `ga_seg` | `azos_u8` |  | Its segment flown (FMS_GA_SEG_\*) |
| `ga_len` | `azos_f32` | m | Length of its climb-out |
| `ga_r` | `azos_f32` | m | Radius of its half circles |
| `ga_dir` | `azos_f32` |  | Side of its racetrack: 1 right, -1 left |
| `ga_fix` | `azos_f32` | m | Distance of its re-entry fix before the landing point |
| `ga_alt` | `azos_f32` | m above mean sea level | Its altitude target |
| `ga_zb` | `azos_f32` |  | Lowest altitude assumed after the climb-out, m above the map's origin elevation (obstacles below it do not count there) |
| `ga_an` | `azos_f32` | m | Start of its climb-out in the flight frame |
| `ga_ae` | `azos_f32` | m | Start of its climb-out in the flight frame |
| `ga_ag` | `hal_geo_t` |  | The same, WGS-84 |
| `ga_ua` | `fcs_pt_t` | m | The same in the frame of the route's reference point |
| `ga_tmin_ok` | `azos_bool` |  | The route declares a go-around terrain minimum (the landing point's msa_cm) |
| `ga_tmin` | `azos_f32` | m above mean sea level | That minimum |
| `ga_pref` | `azos_f32` |  | Side of the first racetrack tried: 1 right. Hook for a side the route would name; no route gives one yet |
| `ga_ops` | `azos_u32` |  | Operations of the last go-around check |
| `oei_land` | `azos_bool` |  | Landing hover stable with one engine out: FMS descent |
| `elev_ok` | `azos_bool` |  | elev valid (route loaded, elevation monitor not tripped) |
| `elev_bad` | `azos_bool` |  | Elevation monitor tripped for the loaded route |
| `elev_timer` | `azos_u16` |  | Consecutive steps with the elevations disagreeing |
| `elev` | `azos_f32` | m MSL | Aerodrome elevation for the height estimate |
| `turn` | `azos_bool` |  | Flying a fly-by turn |
| `tc_n` | `azos_f32` | m | Turn centre |
| `tc_e` | `azos_f32` | m | Turn centre |
| `t_r` | `azos_f32` | m | Turn radius |
| `t_exit` | `azos_f32` | m | Along-track distance on the new leg where the turn ends |
| `t_dir` | `azos_f32` |  | Turn direction: 1 right, -1 left |
| `pl_ok` | `azos_bool` |  | A fly-by turn is planned at the end of the active leg |
| `pl_cn` | `azos_f32` | m | Its centre |
| `pl_ce` | `azos_f32` | m | Its centre |
| `pl_r` | `azos_f32` | m | Its radius |
| `pl_dir` | `azos_f32` |  | Its direction: 1 right, -1 left |
| `pl_s1` | `azos_f32` | m | Along-track distance on the active leg where it starts |
| `dwell` | `azos_bool` |  | Hovering over a hover point |
| `gates` | `azos_bool` |  | Stabilised-approach gates armed |
| `ramp_on` | `azos_bool` |  | Descending from the altitude target the active leg began at (ramp_alt) |
| `ramp_alt` | `azos_f32` | m above mean sea level | Altitude target when the active leg began |
| `climb_spd` | `azos_bool` |  | Climbing to the altitude target: the speed target is limited to FMS_V_CLIMB |
| `spd_grant` | `azos_f32` | m/s | Speed target granted above FMS_V_CLIMB |
| `spd_rising` | `azos_bool` |  | The grant is rising toward the leg's speed: the aircraft accelerates |
| `unstable` | `azos_bool` |  | Outside a gate in this step |
| `timer` | `azos_u16` |  | Steps in the dwell or in the landing hover |
| `stable` | `azos_u16` |  | Consecutive steps stable in the landing hover |
| `gate_timer` | `azos_u16` |  | Consecutive steps outside a stabilised-approach gate |
| `lim_timer` | `azos_u16` |  | Steps with the bank command at its limit |
| `gate_bits` | `azos_u8` |  | Gates exceeded in this step (FMS_GATE_\*) |
| `ma_alt` | `azos_f32` | m | Missed-approach altitude |
| `phi_prev` | `azos_f32` | rad | Bank command of the last step |
| `cmd` | `fcs_fms_cmd_t` |  | Commands to the guidance |
| `tlm` | `fcs_fms_tlm_t` |  | Telemetry |
| `flt` | `fcs_fms_faults_t` |  | Faults reported to P2 |
| `eq_timer` | `azos_u16` |  | Consecutive steps this lane alone differs from agreeing lanes |
| `dis_timer` | `azos_u16` |  | Consecutive steps with another lane disagreeing |
| `eq_count` | `azos_u16` |  | Equalisations made (state taken from the other lanes) |
| `dis_lanes` | `azos_u8` |  | Lanes disagreeing in the last step, bit per lane |
| `ob_cand` | `hal_obstacles_t` |  | This lane's latest valid obstacle list |
| `ob_id` | `azos_u32` |  | Upload number of the latest list read (0: none) |
| `ob_crc` | `azos_u32` |  | Its CRC |
| `ob_stat` | `azos_u8` |  | Its check (obst_icd_result_t, 0: valid) |
| `ob_bad` | `azos_u8` |  | Obstacle at fault in it |
| `ob_wait` | `azos_u16` |  | Steps since the route was loaded without its agreed obstacle list |
| `ob_pend` | `azos_u16` |  | Steps waiting for the other lanes to agree on the list |
| `map_ok` | `azos_bool` |  | The map holds the agreed list of the loaded route |
| `map_id` | `azos_u32` |  | Upload number of the list in the map |
| `map_crc` | `azos_u32` |  | Its CRC |
| `map_elev` | `azos_f32` | m MSL | Origin elevation of the route of the map |
| `map` | `fcs_obst_map_t` |  | Obstacles inflated by the margin |
| `plan` | `fcs_plan_t` |  | Planner job |
| `pstate` | `azos_u8` |  | fcs_path_state_t |
| `np` | `azos_u8` |  | Points of the path flown (0: none) |
| `ph_hold` | `azos_u8` |  | FMS_PH_\*: hover held by the FMS |
| `replan` | `azos_bool` |  | Plan again from the present position at the next engagement |
| `plan_oei` | `azos_bool` |  | One engine out when the running or last plan started |
| `plan_lead` | `azos_bool` |  | The running or last plan started from a lead-in point (fcs_fms_path.c), which the path flown may go to first |
| `path_start` | `fcs_pt_t` | m | Where the plan of the path started |
| `steep` | `azos_bool` |  | The active leg is the vertical descent of a steep approach |
| `pt` | `fcs_plan_pt_t[PLN_PATH_MAX]` |  | Path flown: route waypoints and avoidance points, in the flight frame (the frame of the reference point until the first step after a load) |
| `path_crc` | `azos_u32` |  | Its CRC (the route CRC when it is the route itself) |
| `hold_n` | `azos_f32` | m | Where the FMS's own hold started |
| `hold_e` | `azos_f32` | m | Where the FMS's own hold started |
| `hold_alt` | `azos_f32` | m MSL | Altitude then, held |
| `prox` | `azos_u8` |  | Obstacle closer than PLN_PROX_D, plus 1 (0: none) |
| `prox_lvl` | `azos_f32` |  | Proximity shaker level (0 to 1) |
| `map_up` | `azos_u8` |  | Obstacles of the uploaded list in the map (the sensed ones follow) |
| `sen_ver` | `azos_u32` |  | Version of the sensed set in the map (fcs_vis_set_t::ver) |
| `sen_out` | `azos_u8` |  | Sensed obstacles left out of the map (no room) |
| `sen_avoid` | `azos_bool` |  | Avoiding a sensed obstacle: a plan started because the path flown crossed one and not yet done, or the hold it caused |
| `sen_d` | `azos_f32` | m | Distance along the path flown to the first sensed obstacle it crosses (-1: none) |
| `sen_box` | `azos_u8` |  | The kept sensed obstacle avoided (its index in the kept set; AZOS_U8_MAX: none known) |
| `page_timer` | `azos_u16` |  | Steps the telemetry page has been shown |
| `page` | `azos_u8` |  | Telemetry page shown |

**`fcs_ga_geo_t`**: The places of a go-around racetrack (fcs_fms_ga_geo), in one frame. The climb-out runs from a to b along the final track u; the first half circle (centre c1) ends at b2, the outbound leg runs from b2 to f2 parallel to the final track, and the second half circle (centre c2) ends at the re-entry fix fx on the final track, the landing point l ahead.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `a` | `fcs_pt_t` |  |  |
| `b` | `fcs_pt_t` |  |  |
| `c1` | `fcs_pt_t` |  |  |
| `b2` | `fcs_pt_t` |  |  |
| `f2` | `fcs_pt_t` |  |  |
| `c2` | `fcs_pt_t` |  |  |
| `fx` | `fcs_pt_t` |  |  |
| `l` | `fcs_pt_t` |  |  |
| `u` | `fcs_pt_t` |  | Final track, unit vector |
| `s` | `fcs_pt_t` |  | Unit vector across it toward the racetrack's side |
| `r` | `azos_f32` | m | Radius of the half circles |
| `dir` | `azos_f32` |  | 1 right, -1 left |
| `len` | `azos_f32` | m | Climb-out length |
| `out_len` | `azos_f32` | m | Outbound leg length (negative: the fix is beyond the climb-out) |

**`fcs_fms_turn_t`**: Turn plan of a fly-by waypoint (fcs_fms_turn_plan).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `lead` | `azos_f32` | m | Distance before the waypoint where the turn starts |
| `radius` | `azos_f32` | m | Turn radius |
| `dir` | `azos_f32` |  | 1 for a right turn, -1 for a left turn |

#### `apps/fcs/include/fcs_geo.h`

**`fcs_frame_t`**: A local frame in metres.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `ref` | `hal_geo_t` |  | Centre |
| `radius` | `azos_f32` | m | Gaussian radius of curvature at the centre |
| `sin0` | `azos_f32` |  | Sine and cosine of the centre's latitude |
| `cos0` | `azos_f32` |  | Sine and cosine of the centre's latitude |
| `on` | `azos_f32` | m | Coordinates of the centre in the frame (0 unless aligned) |
| `oe` | `azos_f32` | m | Coordinates of the centre in the frame (0 unless aligned) |
| `rc` | `azos_f32` |  | Cosine and sine of the angle from true north at the centre to the frame's north axis, clockwise (1 and 0 unless aligned) |
| `rs` | `azos_f32` |  | Cosine and sine of the angle from true north at the centre to the frame's north axis, clockwise (1 and 0 unless aligned) |

**`fcs_fix_t`**: A position in a frame, with the map of a velocity there.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `n` | `azos_f32` | m | Coordinates |
| `e` | `azos_f32` | m | Coordinates |
| `dist` | `azos_f32` | m | Distance from the frame's centre |
| `jnn` | `azos_f32` |  | Frame north velocity per true north and true east velocity there |
| `jne` | `azos_f32` |  | Frame north velocity per true north and true east velocity there |
| `jen` | `azos_f32` |  | Frame east velocity per true north and true east velocity there |
| `jee` | `azos_f32` |  | Frame east velocity per true north and true east velocity there |

#### `apps/fcs/include/fcs_lane.h`

**`fcs_tail_t`**: Tail rotor drive failure: monitor, cross-lane vote and response (fcs_tail.c, partition P0).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `ped_ref` | `azos_f32` | -1..1 | Slow reference of the tail servo position (its trim) |
| `ped_init` | `azos_bool` |  | ped_ref holds a value |
| `yaw_n` | `azos_u16` |  | Frames the yaw has not answered the tail rotor command |
| `strong_n` | `azos_u16` |  | Frames of the stronger condition used without the speed sensor |
| `only_n` | `azos_u16` |  | Frames of speed evidence without yaw evidence |
| `flags` | `azos_u8` |  | TLB_\* of this lane |
| `fail` | `azos_bool` |  | Drive failure latched (voted) |
| `idle` | `azos_bool` |  | Engines commanded to idle (latched) |
| `land_req` | `azos_bool` |  | Autorotative landing requested (AUTO LAND, or the flight management) |
| `trk_ref` | `azos_f32` | rad | Ground track held by the roll axis after the failure |
| `trk_hold` | `azos_bool` |  | trk_ref holds a track |

**`fcs_p0_t`**: Partition P0 (flight control) data.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `seq` | `azos_u32` |  | Minor frames since start |
| `state` | `fcs_lane_state_t` |  | Lane state |
| `own_sens` | `ccdl_sensor_msg_t` |  | This lane's sensors this frame |
| `rx_sens` | `ccdl_sensor_msg_t[HAL_LANES]` |  | Sensor messages by lane (own included) |
| `sens_fresh` | `azos_bool[HAL_LANES]` |  | Sensor message fresh and intact |
| `last_sens_seq` | `azos_u32[HAL_LANES]` |  | Last sequence seen per lane |
| `sens_stale` | `azos_u8[HAL_LANES]` |  | Consecutive stale frames per lane |
| `own_cmd` | `ccdl_cmd_msg_t` |  | This lane's command message |
| `rx_cmd` | `ccdl_cmd_msg_t[HAL_LANES]` |  | Command messages by lane |
| `cmd_fresh` | `azos_bool[HAL_LANES]` |  | Command message fresh and intact |
| `last_cmd_seq` | `azos_u32[HAL_LANES]` |  | Last sequence seen per lane |
| `cmd_stale` | `azos_u8[HAL_LANES]` |  | Consecutive stale frames per lane |
| `ccdl_rej` | `azos_u8[HAL_LANES][CCDL_CHANNELS]` |  | Checks failed by recent messages, bit (1 &lt;&lt; fcs_ccdl_result_t) |
| `ccdl_rej_hold` | `azos_u8[HAL_LANES][CCDL_CHANNELS]` |  | Frames left to hold them |
| `ccdl_ok` | `azos_u8` | lane bits | Links currently healthy |
| `v` | `fcs_voted_t` |  | Voted sensors |
| `settle` | `fcs_settle_t[SET_COUNT]` |  | Debounce of the voted switches |
| `sens_failed` | `azos_u8[SG_COUNT]` | lane bits | Latched sensor failures |
| `in_miscount` | `azos_u8[IN_COUNT][HAL_LANES]` |  | Input miscompare persistence counters |
| `in_failed` | `azos_u8[IN_COUNT]` | lane bits | Latched input failures |
| `sens_miscount` | `azos_u8[SG_COUNT][HAL_LANES]` |  | Miscompare persistence counters |
| `nav` | `fcs_nav_t` |  | Navigation solution |
| `hdot_f` | `azos_f32` |  | Navigation filter states |
| `alt_f` | `azos_f32` |  | Navigation filter states |
| `ground_elev` | `azos_f32` |  | Navigation filter states |
| `nav_init` | `azos_bool` |  | Navigation filters initialised |
| `cond` | `fcs_cond_t` |  | Input conditioning (fcs_cond.c) |
| `navf` | `fcs_navf_t` |  | Navigation filters and air-data monitors |
| `gnd_learned` | `azos_bool` |  | ground_elev learned from the radar altimeter |
| `ay_f` | `azos_f32` | m/s^2 | Filtered lateral specific force (turn coordination) |
| `phi_trim` | `azos_f32` | rad | Bank trim learned by forward-flight heading hold |
| `tail_f` | `azos_f32` | m/s | Filtered tail-wind component along the heading (low-speed speed range) |
| `phase` | `fcs_phase_t` |  | Flight phase |
| `law` | `fcs_law_t` |  | Control law |
| `ap` | `azos_u16` |  | Engaged autopilot modes |
| `fwd_mode` | `azos_bool` |  | Forward-flight (speed-hold) mode |
| `stick_recentre` | `azos_bool` |  | Wait for a centred stick after mode change |
| `hdg_hold` | `azos_bool` |  | Heading hold active |
| `alt_hold` | `azos_bool` |  | Altitude hold active |
| `pos_hold` | `azos_bool` |  | Position hold active |
| `hover_phase` | `azos_u8` |  | Automatic hover phase (fcs_hover_phase_t) |
| `pos_ref` | `hal_geo_t` |  | Position hold reference, WGS-84 |
| `psi_ref` | `azos_f32` | rad | Heading reference |
| `alt_ref` | `azos_f32` | m | Altitude reference |
| `spd_ref` | `azos_f32` | m/s | Forward speed reference |
| `vy_ref` | `azos_f32` | m/s | Lateral speed reference |
| `ground_timer` | `azos_u16` |  | Frames on ground |
| `degraded_timer` | `azos_u16` |  | Frames with attitude invalid |
| `ap_disc_timer` | `azos_u16` |  | Frames to show AP disconnect |
| `fms_why` | `azos_u8` |  | fcs_fms_why_t: why the FMS mode is not engaged after the crew tried |
| `guid` | `fcs_guid_t` |  | Outer-loop commands |
| `vx_int` | `azos_f32` |  | Velocity-loop integrators |
| `vy_int` | `azos_f32` |  | Velocity-loop integrators |
| `guid_fwd_prev` | `azos_bool` |  | Forward-flight mode in the last frame |
| `guid_init` | `azos_bool` |  | Guidance references initialised |
| `arl` | `fcs_arl_t` |  | Automatic autorotative landing |
| `pl` | `fcs_pl_t` |  | Power loss of both engines (early autorotation) |
| `tail` | `fcs_tail_t` |  | Tail rotor drive failure monitor and response |
| `claw` | `const fcs_claw_ops_t *` |  | This lane's implementation |
| `claw_state` | `azos_u64[FCS_CLAW_STATE_BYTES/sizeof(azos_u64)]` |  | Its state (64-bit aligned storage) |
| `claw_in` | `fcs_claw_in_t` |  | Last input |
| `theta_ref` | `azos_f32` | rad | Pitch reference after the rate limit |
| `phi_ref` | `azos_f32` | rad | Roll reference after the rate limit |
| `claw_out` | `fcs_claw_out_t` |  | Last output |
| `servo_voted` | `azos_f32[HAL_ACTS]` |  | Voted servo command |
| `servo_lane` | `azos_f32[HAL_LANES][HAL_ACTS]` |  | Commands of each lane |
| `miscompare` | `azos_f32[HAL_LANES]` |  | Largest difference from the vote |
| `lane_miscount` | `azos_u8[HAL_LANES]` |  | Miscompare persistence per lane |
| `vote_out` | `azos_u8` |  | Lanes this lane votes failed |
| `voted_out` | `azos_u8` |  | Lanes voted out by two lanes |
| `engaged_mask` | `azos_u8` |  | Lanes reporting engaged |
| `engaged` | `azos_bool` |  | This lane's outputs engaged |
| `own_fault` | `azos_bool` |  | This lane latched a self-detected fault |
| `wrap_fault` | `azos_bool` |  | Output wrap-around fault |
| `wrap_count` | `azos_u8[HAL_ACTS]` |  | Wrap-around persistence |
| `agree_count` | `azos_u16` |  | Frames agreeing with the vote (re-engage) |
| `last_cmd` | `azos_f32[HAL_ACTS]` |  | Command sent last frame |
| `reset_seen` | `azos_u32` |  | Last FCC reset count handled |
| `eng` | `msg_eng_to_fcs_t` |  | Latest engine data |
| `fms` | `fcs_fms_t` |  | Flight management |
| `health` | `msg_health_to_fcs_t` |  | Latest health commands |
| `cue` | `fcs_cue_state_t` |  | Tactile cues of the active inceptors |
| `act` | `fcs_act_p0_t` |  | Actuator management (fcs_act.c) |
| `pwr` | `fcs_pwr_t` |  | Lane power supply management (fcs_power.c) |
| `vis` | `fcs_vis_t` |  | The vision computer's reports and the sensed obstacles kept (fcs_vis.c) |

**`fcs_engine_t`**: Per-engine control data of P1.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `state` | `fcs_eng_state_t` |  | Control state |
| `wf` | `azos_f32` | 0..1 | Fuel demand |
| `gov_int` | `azos_f32` |  | Governor integrator |
| `nr_ref` | `azos_f32` | % | Governor rotor speed reference (ramps up at rotor run-up) |
| `gov_on` | `azos_bool` |  | Rotor speed governor running (FLY or OEI) in the last frame |
| `timer` | `azos_u16` |  | Frames in the current state |
| `start_timer` | `azos_u16` |  | Frames since the start began (CRANK, LIGHTOFF, ACCEL) |
| `fail_count` | `azos_u16` |  | Failure detection persistence |
| `n1_ref` | `azos_f32` |  | N1 at the start of the hung-start window |
| `lit` | `azos_bool` |  | Light-off detected |
| `abort_reason` | `azos_u8` |  | fcs_abort_t of the last start |
| `relights` | `azos_u8` |  | Automatic relight attempts |
| `failed_latched` | `azos_bool` |  | Failure detected and not yet cleared |
| `exc_n` | `azos_u16[EXC_COUNT]` |  | Exceedance persistence: TOT, torque, N1 (monitor frames) |

**`fcs_ecu_view_t`**: An engine as its engine control unit reports it, and what the lanes publish (HLR-FCS-401).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `ok` | `azos_bool[HAL_ECU_CHANNELS]` |  | A valid status of each channel was read this frame |
| `healthy` | `azos_bool[HAL_ECU_CHANNELS]` |  | Each channel reports itself healthy |
| `unit` | `azos_bool` |  | The engine state published is the unit's: a channel in control is heard |
| `age` | `azos_u16` |  | Frames since a channel in control was heard (saturating) |
| `state` | `azos_u8` |  | Engine state published (fcs_eng_state_t) |
| `abort_reason` | `azos_u8` |  | Abort reason published |
| `relights` | `azos_u8` |  | Relight attempts published |
| `failed` | `azos_bool` |  | Failure latched, published |
| `wf` | `azos_f32` |  | Fuel demand published |
| `autonomous` | `azos_bool` |  | The channel in control hears no lane |
| `rev` | `azos_bool` |  | A channel reports the transfer valve on the reversion governor |
| `rev_test` | `azos_bool` |  | A channel reports its reversion test running |
| `rev_pass` | `azos_bool` |  | A channel reports the reversion test passed since power-up |
| `rev_fail` | `azos_bool` |  | A channel reports the reversion test failed |
| `test_n` | `azos_u16` |  | Monitor frames the test has been reported running (saturating) |
| `n` | `azos_u16[EUP_COUNT]` |  | Persistence counters |

**`fcs_p1_t`**: Partition P1 (engine control) data.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `e` | `fcs_engine_t[HAL_ENGINES]` |  | Engines: the lane's own model of the engine control |
| `ecu` | `fcs_ecu_view_t[HAL_ENGINES]` |  | The engine control units, and the engine state published |
| `in` | `msg_fcs_to_eng_t` |  | Latest input from P0 |
| `in_ok` | `azos_bool` |  | Input fresh |
| `health` | `msg_health_to_eng_t` |  | Latest interlocks from P2 |
| `was_flying` | `azos_bool` |  | Engines governed in flight before |
| `nr_prev` | `azos_f32` | % | Rotor speed in the last frame |
| `nr_dot` | `azos_f32` | %/s | Filtered rotor speed rate |
| `nr_init` | `azos_bool` |  | nr_prev holds a sample |
| `status` | `msg_eng_status_t` |  | Monitoring result |
| `dt` | `fcs_dt_t` |  | Drive-train, engine-oil and fuel monitoring |

**`fcs_fault_entry_t`**: Tracked fault.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `code` | `fcs_fault_code_t` |  | fcs_fault_t (16 bits: codes above 255 exist) |
| `detail` | `azos_u8` |  | Fault detail |
| `active` | `azos_bool` |  | Condition present |
| `logged` | `azos_bool` |  | Written to the fault log |
| `cleared` | `azos_bool` |  | Its clear written to the AZOS fault log since it was (fcs_fault_log.h) |
| `occurrences` | `azos_u16` |  | Detections since P2 started, each re-detection after a clear counted (saturates) |
| `last_frame` | `azos_u32` |  | P2 frame count (uptime_frames) at its last detection |
| `source` | `azos_u16` |  | Fault source: lane, partition and process (azos_fault_source) |
| `file` | `azos_u16` |  | File ID (azos_files.h) |
| `func_crc` | `azos_u16` |  | CRC-16 of the function name (azos_fault_name_crc) |
| `line` | `azos_u16` |  | Line |

**`fcs_p2_t`**: Partition P2 (health) data.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `fcs` | `msg_fcs_status_t` |  | Latest FCS status |
| `fcs_ok` | `azos_bool` |  | FCS status fresh |
| `status_seq` | `azos_u32` |  | Counter of the last status whose buttons were handled |
| `eng` | `msg_eng_status_t` |  | Latest engine status |
| `eng_ok` | `azos_bool` |  | Engine status fresh |
| `pbit` | `fcs_bit_status_t` |  | Power-up BIT status |
| `pbit_step` | `azos_u8` |  | Current step |
| `pbit_timer` | `azos_u16` |  | Frames in the step |
| `pbit_fault` | `fcs_fault_code_t` |  | First failing check (fcs_fault_t) |
| `ibit` | `fcs_bit_status_t` |  | Initiated BIT status |
| `ibit_step` | `azos_u8` |  | Current step |
| `ibit_timer` | `azos_u16` |  | Frames in the step |
| `ibit_progress` | `azos_u8` | % | Progress |
| `ibit_cmd` | `azos_f32[HAL_ACTS]` |  | Servo commands of the stroke test |
| `ibit_drive` | `azos_bool` |  | IBIT drives the servos |
| `ibit_disengage` | `azos_bool` |  | IBIT engage-relay test |
| `ibit_solo` | `azos_u8` |  | IBIT channel test: lane whose MCE channels drive alone |
| `maint` | `azos_bool` |  | Maintenance mode active |
| `rig_active` | `azos_bool` |  | Rigging active |
| `rig_act` | `azos_u8` |  | Actuator rigged, or 0xFF |
| `rig_pos` | `azos_f32` |  | Rigging command |
| `reset_count` | `azos_u32` |  | Accepted FCC resets |
| `os` | `azos_t *` |  | The lane's AZOS instance, for the fault records (fcs_fault_log.h) |
| `faults` | `fcs_fault_entry_t[FCS_FAULTS_MAX]` |  | Tracked faults |
| `n_faults` | `azos_u8` |  | Entries used |
| `persist` | `azos_u16[FCS_CBIT_PERSIST_MAX]` |  | Persistence counters of CBIT monitors |
| `os_log_seen` | `azos_u32` |  | AZOS log entries already processed |
| `cas` | `azos_u8[FCS_CAS_MAX]` |  | Active crew alerts |
| `n_cas` | `azos_u8` |  | Number of active alerts |
| `cas_on` | `azos_bool[CAS_COUNT]` |  | Alert condition in the last frame |
| `cas_unack` | `azos_bool[CAS_COUNT]` |  | Warning or caution not yet acknowledged |
| `cas_hold` | `azos_u8[CAS_COUNT]` |  | Runs an alert is still listed after its condition cleared (CAS_OFF_DELAY) |
| `ack_warn` | `azos_bool` |  | MASTER WARNING pressed since the last frame |
| `ack_caut` | `azos_bool` |  | MASTER CAUTION pressed since the last frame |
| `annunc` | `hal_annunc_t` |  | Annunciator outputs |
| `health` | `fcs_health_t` |  | Lane health |
| `log_seq` | `azos_u32` |  | Next record sequence number |
| `log_count` | `azos_u16` |  | Records held |
| `log_head` | `azos_u16` |  | Next record slot |
| `pending` | `azos_u8[FCS_LOG_PENDING_MAX]` |  | Fault-table entries waiting to be written |
| `n_pending` | `azos_u8` |  | Entries waiting |
| `uptime_frames` | `azos_u32` |  | Minor frames since start (for time stamps) |
| `power_cycles` | `azos_u16` |  | Power-ups recorded in NVM |
| `elec` | `fcs_elec_t` |  | Electrical power system monitoring (fcs_elec.c) |
| `pwr_int_seen` | `azos_u16` |  | Supply interrupts of this lane already recorded |
| `pwr_rejoin_seen` | `azos_u8[HAL_LANES]` |  | Rejoins of each lane already recorded |
| `scrub` | `azos_u32[FCS_SCRUB_WORDS]` |  | Background RAM test region |
| `slack_phase` | `azos_u8` |  | Next background check |

**`fcs_p3_t`**: Partition P3 (I/O) data.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `bus` | `fcs_bus_msg_t` |  | Telemetry frame |
| `seq` | `azos_u32` |  | Frames sent |

**`fcs_lane_t`**: One lane.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `lane` | `azos_u8` | 0..2 | Lane identity |
| `hal` | `const hal_t *` |  | Platform |
| `os` | `azos_t *` |  | Operating system instance |
| `simplex` | `azos_bool` |  | Single-lane bench mode (no CCDL partners) |
| `parts` | `azos_partition_cfg_t[PART_COUNT]` |  | Partition table |
| `procs` | `azos_process_cfg_t[PROC_COUNT]` |  | Schedule table |
| `slack` | `azos_slack_cfg_t[FCS_SLACK_MAX]` |  | Slack processes |
| `ports` | `azos_port_cfg_t[PORT_COUNT]` |  | Port table |
| `regions` | `azos_region_cfg_t[PART_COUNT]` |  | Memory regions: partition data |
| `cfg` | `azos_config_t` |  | AZOS configuration |
| `p0` | `fcs_p0_t` |  | Partition P0 |
| `p1` | `fcs_p1_t` |  | Partition P1 |
| `p2` | `fcs_p2_t` |  | Partition P2 |
| `p3` | `fcs_p3_t` |  | Partition P3 |

#### `apps/fcs/include/fcs_obst.h`

**`fcs_pt_t`**: A point north and east of the route origin, m.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `n` | `azos_f32` | m | North |
| `e` | `azos_f32` | m | East |

**`fcs_obst_poly_t`**: One obstacle inflated by the margin: convex polygon, bounding circle and inflated top.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `nv` | `azos_u8` |  | Vertices used (PLN_POLY_MAX) |
| `v` | `fcs_pt_t[PLN_POLY_MAX]` | m | Vertices in order round the polygon |
| `nrm` | `fcs_pt_t[PLN_POLY_MAX]` |  | Outward unit normal of the edge from v[i] to the next vertex |
| `off` | `azos_f32[PLN_POLY_MAX]` | m | nrm[i] . v[i]: a point p is inside the edge when nrm[i] . p &lt; off[i] |
| `c` | `fcs_pt_t` | m | Centre of the obstacle |
| `r` | `azos_f32` | m | Radius of the circle round c that holds every vertex |
| `top` | `azos_f32` |  | Top plus PLN_V_CLR, m above the route origin elevation |

**`fcs_obst_map_t`**: The obstacle map: the inflated obstacles of the loaded obstacle list, in list order.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `n` | `azos_u8` |  | Obstacles |
| `p` | `fcs_obst_poly_t[PLN_OBST_MAX]` |  | Their polygons |

#### `apps/fcs/include/fcs_plan.h`

**`fcs_plan_pt_t`**: One point of the planned path.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `n` | `azos_f32` | m | North of the route reference point |
| `e` | `azos_f32` | m | East of the route reference point |
| `alt` | `azos_f32` |  | Altitude, m above the route reference elevation |
| `spd` | `azos_f32` | m/s | Ground speed on the leg to this point |
| `type` | `azos_u8` |  | HAL_WPT_\* |
| `flags` | `azos_u8` |  | PLN_F_\* |
| `wpt` | `azos_u8` |  | Route waypoint this point is, or leads to |
| `pad` | `azos_u8` |  | Always 0 |

**`fcs_wpt_t`**: One waypoint of a route in the frame of the route's reference point.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `n` | `azos_f32` | m | North and east of the reference point |
| `e` | `azos_f32` | m | North and east of the reference point |
| `alt` | `azos_f32` | m | Altitude above the reference elevation |
| `spd` | `azos_f32` | m/s | Ground speed on the leg to this waypoint |
| `type` | `azos_u8` |  | HAL_WPT_\* |
| `pad` | `azos_u8[HAL_WORD_PAD_BYTES]` |  | Alignment (zero) |

**`fcs_route_t`**: A route in metres: the uploaded route (hal_route_t, WGS-84) in the frame of its reference point (north and east of it, the azimuthal-equidistant projection about it: the frame of the route's obstacle list), altitudes above the reference elevation (fcs_fms_route_local).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `id` | `azos_u32` |  | Upload number, 0 = none |
| `n` | `azos_u8` |  | Waypoints used |
| `pad` | `azos_u8[HAL_WORD_PAD_BYTES]` |  | Alignment (zero) |
| `elev` | `azos_f32` | m | Reference elevation above mean sea level |
| `wpt` | `fcs_wpt_t[HAL_ROUTE_MAX]` |  | Waypoints in flying order |
| `crc` | `azos_u32` |  | CRC-32 of the uploaded route |

**`fcs_plan_req_t`**: What to plan.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `route` | `fcs_route_t` |  | The loaded route; altitudes above its reference elevation |
| `start` | `fcs_pt_t` | m | Present position or departure |
| `start_alt` | `azos_f32` |  | Altitude there, m above the route origin elevation |
| `first` | `azos_u8` |  | First route waypoint to fly to |
| `wind` | `fcs_pt_t` | m/s | Wind velocity (toward) |
| `climb` | `azos_f32` |  | FMS climb rate, m/s (FMS_CLIMB_MAX, FMS_CLIMB_OEI with one engine out) |

**`fcs_plan_sv_t`**: Path search over one leg (internal).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `rel` | `azos_u32` |  | Obstacles flown round |
| `band` | `azos_u32` |  | Obstacles flown over: their entry is checked against the climb |
| `set` | `azos_u32` |  | Obstacles whose vertices are search nodes |
| `add` | `azos_u32` |  | Obstacles whose vertices are still to be added |
| `h` | `azos_f32` | m | Altitude of the search |
| `cum` | `azos_f32` | m | Path length before segment s |
| `len` | `azos_f32` | m | Path length |
| `c2t` | `azos_f32` |  | Where on segment c2s the last obstacle flown over is left (0 .. 1) |
| `nn` | `azos_u16` |  | Nodes: 0 the leg start, 1 its end, then obstacle vertices |
| `u` | `azos_u16` |  | Node being expanded |
| `cand` | `azos_u16` |  | Next candidate of the expansion |
| `m` | `azos_u16` |  | Nodes on the path found |
| `s` | `azos_u16` |  | Segment being checked |
| `c2s` | `azos_u16` |  | Segment where the last obstacle flown over is left |
| `bo` | `azos_u8` |  | Obstacle whose vertices are being added |
| `bv` | `azos_u8` |  | Its vertex |
| `j` | `azos_u8` |  | Obstacle being checked |
| `ret` | `azos_u8` |  | Stage to return to |
| `ok` | `azos_bool` |  | Path found |
| `crossed` | `azos_bool` |  | The path flies over an obstacle |
| `np` | `fcs_pt_t[PLN_NODES]` | m | Node positions |
| `ng` | `azos_f32[PLN_NODES]` | m | Path length from the start |
| `npar` | `azos_u16[PLN_NODES]` |  | Previous node on the best path |
| `nst` | `azos_u8[PLN_NODES]` |  | New, open or closed |
| `seq` | `azos_u16[PLN_NODES]` |  | Nodes of the path found, start to end |

**`fcs_plan_leg_t`**: One leg: a path from the tail of the path to a target point (internal).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `a` | `fcs_pt_t` |  | Leg start (the path's tail) |
| `t` | `fcs_pt_t` |  | Leg end |
| `z_a` | `azos_f32` | m | Lowest altitude at the leg start |
| `level` | `azos_f32` | m | Level of the leg |
| `z_lo` | `azos_f32` | m | Lowest altitude on the leg |
| `spd` | `azos_f32` | m/s | Route speed of the leg |
| `grad` | `azos_f32` | m/m | Climb gradient counted on |
| `hb` | `azos_f32` | m | Climb altitude |
| `cost` | `azos_f32` | m | Cost of the best path |
| `best_len` | `azos_f32` | m | Length of the best path |
| `best_h` | `azos_f32` | m | Altitude flown up to the climb's end |
| `c2t` | `azos_f32` |  | Climb end on segment c2s (0 .. 1) |
| `rel_lo` | `azos_u32` |  | Obstacles above the lowest altitude on the leg |
| `esc` | `azos_u32` |  | Obstacles whose margin holds the leg start |
| `hit` | `azos_u32` |  | Obstacles the straight leg crosses |
| `c2s` | `azos_u16` |  | Segment of the climb end |
| `nb` | `azos_u8` |  | Points of the best path, start and end included |
| `ret` | `azos_u8` |  | Stage to return to |
| `wpt` | `azos_u8` |  | Route waypoint the leg leads to |
| `allow_b` | `azos_bool` |  | A climb may be tried |
| `climb` | `azos_bool` |  | The best path climbs over obstacles |
| `ok` | `azos_bool` |  | A path was found |
| `full` | `azos_bool` |  | A path was found but had too many points |
| `q` | `fcs_pt_t[PLN_PATH_MAX]` |  | Best path, start to end |

**`fcs_plan_t`**: The planner job.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `state` | `azos_u8` |  | fcs_plan_state_t |
| `err` | `azos_u8` |  | fcs_plan_err_t |
| `bad` | `azos_u8` |  | Route waypoint at fault |
| `n` | `azos_u8` |  | Points of the path |
| `path` | `fcs_plan_pt_t[PLN_PATH_MAX]` |  | The path; point 0 is the start |
| `crc` | `azos_u32` |  | CRC-32 of the path (changes with every new path) |
| `ops` | `azos_u32` |  | Operations of this plan |
| `ops_step` | `azos_u32` |  | Operations of the last step |
| `steps` | `azos_u32` |  | Steps of this plan |
| `req` | `fcs_plan_req_t` |  | What is planned |
| `map` | `const fcs_obst_map_t *` |  | The obstacle map (unchanged while planning) |
| `st` | `azos_u8` |  | Stage |
| `k` | `azos_u8` |  | Route leg |
| `i` | `azos_u8` |  | Waypoint or path point being checked |
| `j` | `azos_u8` |  | Obstacle being checked |
| `c` | `azos_u8` |  | Final approach direction tried |
| `flag` | `azos_bool` |  | Stage flag: blocked, or candidate refused |
| `tail` | `fcs_pt_t` |  | Last point of the path |
| `z_tail` | `azos_f32` | m | Lowest altitude there |
| `f` | `fcs_pt_t` |  | Final approach point or steep approach point |
| `hs` | `azos_f32` | m | Steep approach height |
| `fin_rel` | `azos_u32` |  | Obstacles above the final approach path |
| `tri_a` | `fcs_pt_t` |  | Fly-by turn area of the point being checked: on the leg in, |
| `tri_b` | `fcs_pt_t` |  | the point, |
| `tri_c` | `fcs_pt_t` |  | and on the leg out |
| `rel_pt` | `azos_u32[PLN_PATH_MAX]` |  | Obstacles relevant to the leg to each point |
| `lj` | `fcs_plan_leg_t` |  | Leg being planned |
| `sv` | `fcs_plan_sv_t` |  | Search being run |

#### `apps/fcs/include/fcs_power.h`

**`fcs_pwr_t`**: Lane power supply management data of P0.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `state` | `azos_u8` |  | fcs_pwr_state_t |
| `lost_frames` | `azos_u16` |  | Frames since the supply was lost (saturating), 0 while present |
| `last_frames` | `azos_u16` | frames | Length of the last interrupt ridden through |
| `interrupts` | `azos_u16` |  | Interrupts ridden through since start (saturating) |
| `away` | `azos_u8` |  | Bit l: lane l announced its power-down and has not rejoined |
| `rejoins` | `azos_u8[HAL_LANES]` |  | Rejoins of each lane after an announced power-down (saturating) |

#### `apps/fcs/include/fcs_ser.h`

**`fcs_wr_t`**: Writer over a byte buffer.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `b` | `azos_u8 *` |  | Buffer |
| `cap` | `azos_u16` | bytes | Its size |
| `n` | `azos_u16` |  | Bytes written |
| `ovf` | `azos_bool` |  | A write did not fit (nothing written past cap) |

**`fcs_rd_t`**: Reader over a byte buffer.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `b` | `const azos_u8 *` |  | Buffer |
| `len` | `azos_u16` |  | Bytes available |
| `n` | `azos_u16` |  | Bytes read |
| `ovf` | `azos_bool` |  | A read went past len (it returned 0) |

#### `apps/fcs/include/fcs_types.h`

**`ccdl_sensor_msg_t`**: Lane sensor message, broadcast at tick 0 of every minor frame (channel 0). In memory only: on the link it is serialised byte by byte by fcs_ccdl.c (docs/icd/avionics-buses.md).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `seq` | `azos_u32` |  | Sender's minor-frame counter |
| `lane` | `azos_u8` |  | Sender |
| `state` | `azos_u8` |  | Sender's fcs_lane_state_t |
| `valid` | `azos_u16` |  | Bit g set: group g read valid |
| `imu` | `hal_imu_t` |  | IMU |
| `ahrs` | `hal_ahrs_t` |  | AHRS |
| `air` | `hal_air_t` |  | Air data |
| `radalt` | `hal_radalt_t` |  | Radar altimeter |
| `gnss` | `hal_gnss_t` |  | GNSS |
| `inc` | `hal_inceptors_t` |  | Inceptors |
| `rotor` | `hal_rotor_t` |  | Rotor speed |
| `eng` | `hal_engine_sens_t[HAL_ENGINES]` |  | Engines |
| `mag` | `hal_mag_t` |  | Magnetometer |
| `act_pos` | `azos_f32[HAL_ACTS]` |  | Servo LVDTs |
| `hyd` | `azos_f32[HAL_HYD]` |  | Hydraulic pressure |
| `bus_volts` | `azos_f32` | V | Sender's own supply voltage (the bus that feeds it) |
| `sel` | `azos_f32[SEL_COUNT]` |  | Selected heading, altitude, speed |
| `wp` | `hal_geo_t` |  | Selected waypoint, WGS-84 |
| `buttons` | `azos_u32` |  | Buttons pressed this frame |
| `wow` | `azos_u8` |  | Weight on wheels |
| `eng_sw` | `azos_u8[HAL_ENGINES]` |  | Engine switches |
| `maint_sw` | `azos_u8` |  | Maintenance switch |
| `direct_sw` | `azos_u8` |  | Direct-law switch |
| `rbrk_sw` | `azos_u8` |  | Rotor brake lever applied |
| `raw_ok` | `azos_u8` |  | RAW_\* flags of raw values outside the sensor groups |
| `route_stat` | `azos_u8` |  | Sender's route validation (fcs_route_stat_t) |
| `route_id` | `azos_u32` |  | Sender's latest route upload number |
| `route_crc` | `azos_u32` |  | Its CRC |

**`ccdl_cmd_msg_t`**: Lane command message, broadcast after the control law (channel 1). In memory only: on the link it is serialised byte by byte by fcs_ccdl.c (docs/icd/avionics-buses.md).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `seq` | `azos_u32` |  | Sender's minor-frame counter |
| `lane` | `azos_u8` |  | Sender |
| `state` | `azos_u8` |  | Sender's fcs_lane_state_t |
| `engaged` | `azos_u8` |  | Sender's servo outputs engaged |
| `vote_out` | `azos_u8` |  | Bit l set: sender votes lane l failed |
| `phase` | `azos_u8` |  | Sender's flight phase |
| `law` | `azos_u8` |  | Sender's control law |
| `ap` | `azos_u16` |  | Sender's autopilot modes |
| `servo` | `azos_f32[HAL_ACTS]` |  | Sender's own servo commands before voting |
| `integ` | `azos_f32[INT_COUNT]` |  | Sender's control-law integrators (INT_\*) |
| `guid` | `azos_f32[GEQ_COUNT]` |  | Sender's guidance states (GEQ_\*) |
| `pos_ref` | `hal_geo_t` |  | Sender's position-hold reference, WGS-84 |
| `cue_src` | `azos_u8` |  | Sender's shaker sources (HAL_CUE_SRC_\*) |
| `cue_flags` | `azos_u8` |  | Sender's cue flags (CUE_FLAG_\*, fcs_cue.h) |
| `cue_stop` | `azos_u8` |  | Sender's soft-stop limit (HAL_CUE_STOP_\*) |
| `cue` | `azos_f32[CUE_V_COUNT]` |  | Sender's tactile cues before voting (CUE_V_\*) |
| `act` | `azos_u8[FCS_ACT_CCDL_BYTES]` |  | Sender's MCE channels, serialised (fcs_act_pack_ccdl) |
| `fms_route_id` | `azos_u32` |  | Sender's active (loaded) route upload number, 0 for none |
| `fms_route_crc` | `azos_u32` |  | Its CRC |
| `fms_leg` | `azos_u8` |  | Sender's active waypoint |
| `fms_phase` | `azos_u8` |  | Sender's mission phase (fcs_fms_phase_t) |
| `fms_obst_id` | `azos_u32` |  | Sender's latest obstacle list upload number, 0 for none |
| `fms_obst_crc` | `azos_u32` |  | Its CRC |
| `fms_obst_stat` | `azos_u8` |  | Its check by the sender (obst_icd_result_t, 0: valid) |
| `fms_path_crc` | `azos_u32` |  | CRC of the sender's path flown, 0 for none |
| `tail` | `azos_u8` |  | Sender's tail rotor drive monitor and response (TLB_\*) |

**`fcs_voted_t`**: Sensor values after cross-lane voting.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `imu` | `hal_imu_t` |  | IMU |
| `ahrs` | `hal_ahrs_t` |  | AHRS |
| `air` | `hal_air_t` |  | Air data |
| `radalt` | `hal_radalt_t` |  | Radar altimeter |
| `gnss` | `hal_gnss_t` |  | GNSS |
| `inc` | `hal_inceptors_t` |  | Inceptors |
| `nr` | `azos_f32` | % | Rotor speed |
| `eng` | `hal_engine_sens_t[HAL_ENGINES]` |  | Engines |
| `mag` | `hal_mag_t` |  | Magnetometer, nT |
| `act_pos` | `azos_f32[HAL_ACTS]` |  | Servo positions |
| `hyd` | `azos_f32[HAL_HYD]` | bar | Hydraulics |
| `bus_volts` | `azos_f32` | V | This lane's own supply voltage (not voted: each lane has its own bus) |
| `sel` | `azos_f32[SEL_COUNT]` |  | Autopilot selections (SEL_\*) |
| `wp` | `hal_geo_t` |  | Selected waypoint, WGS-84 (voted) |
| `gnss_n` | `azos_f32` | m | Voted GNSS position north and east of the navigation anchor (fcs_navf_t::anchor) |
| `gnss_e` | `azos_f32` | m | Voted GNSS position north and east of the navigation anchor (fcs_navf_t::anchor) |
| `buttons` | `azos_u32` |  | Buttons pressed (majority) |
| `ok` | `azos_bool[SG_COUNT]` |  | At least one valid source |
| `n_src` | `azos_u8[SG_COUNT]` |  | Number of sources used |
| `wow` | `azos_bool` |  | Weight on wheels (majority) |
| `eng_sw` | `azos_u8[HAL_ENGINES]` |  | Engine switches (majority) |
| `maint_sw` | `azos_bool` |  | Maintenance switch (majority) |
| `direct_sw` | `azos_bool` |  | Direct-law switch (majority) |
| `rbrk_sw` | `azos_bool` |  | Rotor brake lever applied (majority) |

**`fcs_settle_t`**: Debounce of one voted switch: a new value is taken once it has been steady.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `out` | `azos_u8` |  | Value taken |
| `cand` | `azos_u8` |  | New value being confirmed |
| `n` | `azos_u8` |  | Frames it has been steady |
| `started` | `azos_u8` |  | 1 once the first vote has been taken as it is |

**`fcs_arl_t`**: Automatic autorotative landing (guidance state, partition P0).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `stage` | `azos_u8` |  | fcs_arl_stage_t |
| `cushion` | `azos_bool` |  | The collective follows the cushion profile |
| `flared` | `azos_bool` |  | A flare was flown (forward-flight landing) |
| `floor` | `azos_f32` | m | Height at which the cushion profile ends for now (the flare is flown above it) |
| `c0` | `azos_f32` |  | Collective when the cushion began |
| `c_last` | `azos_f32` |  | Landing collective of the last frame |
| `integ` | `azos_f32` |  | Cushion integral, collective |
| `theta` | `azos_f32` | rad | Pitch command of the flare and the landing attitude |
| `v_glide` | `azos_f32` | m/s | Airspeed target of the glide |
| `slide` | `azos_bool` |  | On the skids after the landing and still sliding: attitude held level |
| `slide_n` | `azos_u16` |  | Frames of the slide |
| `entry` | `azos_bool` |  | Entry: the collective down, the attitude held, until the rotor speed is back |
| `gov` | `azos_bool` |  | The autorotation collective law runs (NORMAL and DEGRADED law) |
| `droop` | `azos_bool` |  | The predicted rotor speed has been below the reference in the entry |
| `c_int` | `azos_f32` |  | Integral part of the rotor-speed collective |
| `theta_hold` | `azos_f32` | rad | Pitch attitude at the entry: the least pitch command of the entry |
| `nr_ref` | `azos_f32` | % | Rotor speed the autorotation collective holds |

**`fcs_pl_t`**: Power loss of both engines seen from torque and rotor speed (P0, ahead of the engine states).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `lost` | `azos_bool` |  | Both engines without torque and the rotor speed decaying: autorotation |
| `n` | `azos_u16` |  | Frames the condition has held |
| `age` | `azos_u16` |  | Frames since the detection without the engine states' confirmation |
| `nr_prev` | `azos_f32` | % | Rotor speed of the last frame |
| `nr_dot` | `azos_f32` | %/s | Filtered rotor speed rate |

**`fcs_nav_t`**: Navigation solution.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `phi` | `azos_f32` | rad | Attitude |
| `theta` | `azos_f32` | rad | Attitude |
| `psi` | `azos_f32` | rad | Attitude |
| `p` | `azos_f32` | rad/s | Body rates |
| `q` | `azos_f32` | rad/s | Body rates |
| `r` | `azos_f32` | rad/s | Body rates |
| `vn` | `azos_f32` | m/s | Ground velocity along true north, east and down |
| `ve` | `azos_f32` | m/s | Ground velocity along true north, east and down |
| `vd` | `azos_f32` | m/s | Ground velocity along true north, east and down |
| `vx` | `azos_f32` | m/s | Ground velocity in the heading frame (forward, right) |
| `vy` | `azos_f32` | m/s | Ground velocity in the heading frame (forward, right) |
| `gs` | `azos_f32` | m/s | Ground speed |
| `pos` | `hal_geo_t` |  | Position, WGS-84 (position codes) |
| `pos_n` | `azos_f32` | m | Position north and east of the navigation anchor (the anchor follows the aircraft: use pos) |
| `pos_e` | `azos_f32` | m | Position north and east of the navigation anchor (the anchor follows the aircraft: use pos) |
| `alt` | `azos_f32` | m | Altitude |
| `hdot` | `azos_f32` | m/s up | Vertical speed |
| `agl` | `azos_f32` | m | Height above ground (0 when agl_ok is false) |
| `ra` | `azos_f32` | m | Radar height (0 when ra_ok is false) |
| `gnd_elev` | `azos_f32` | m MSL | Ground elevation learned from the radar altimeter |
| `agl_src` | `azos_u8` |  | Source of the height above ground (fcs_agl_src_t) |
| `ias` | `azos_f32` | m/s | Airspeed |
| `nz` | `azos_f32` | g | Normal load factor |
| `ay` | `azos_f32` | m/s^2 | Lateral specific force, body y (right) |
| `tas` | `azos_f32` | m/s | True airspeed from the air data |
| `oat` | `azos_f32` | deg C | Outside (static) air temperature |
| `dens_alt` | `azos_f32` | m | Density altitude |
| `wind_n` | `azos_f32` | m/s | Estimated wind (air mass velocity) |
| `wind_e` | `azos_f32` | m/s | Estimated wind (air mass velocity) |
| `beta` | `azos_f32` |  | Estimated sideslip, rad: positive with the relative wind from the right (0 when beta_ok is false) |
| `beta_ay` | `azos_f32` | rad | Sideslip measured from the side-force balance (0 without confidence) |
| `mag_hdg` | `azos_f32` | rad | True heading from the magnetometers (tilt-compensated) |
| `tas_ok` | `azos_bool` |  | True airspeed, temperature and density altitude valid |
| `beta_ok` | `azos_bool` |  | Sideslip estimate valid |
| `mag_ok` | `azos_bool` |  | Magnetic heading valid |
| `ias_unrel` | `azos_bool` |  | Airspeed declared unreliable (synthetic airspeed in ias) |
| `baro_unrel` | `azos_bool` |  | Pressure altitude declared unreliable |
| `att_ok` | `azos_bool` |  | Attitude and rates valid |
| `rate_ok` | `azos_bool` |  | Rates valid |
| `vel_ok` | `azos_bool` |  | Velocity and position valid |
| `alt_ok` | `azos_bool` |  | Altitude and vertical speed valid |
| `agl_ok` | `azos_bool` |  | Height valid |
| `ra_ok` | `azos_bool` |  | Radar height valid and within the radar's range |
| `gnd_ok` | `azos_bool` |  | Ground elevation learned since power-up |
| `ra_oor` | `azos_bool` |  | A radar altimeter without computed data is not failed (LLR-FCS-NAV-136): in flight, with no other radar tracking below FNP_RA_OOR_MIN |
| `hgt_inv` | `azos_bool` |  | Height above ground declared invalid (LLR-FCS-NAV-351) |
| `ra_nt` | `azos_u8` |  | Bit per lane: its radar altimeter has no track while the height without the radar is valid and below FNP_RA_OOR_MIN, the height declared invalid (LLR-FCS-NAV-352): for the fault log |

**`fcs_guid_t`**: Outer-loop commands to the control law.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `law` | `fcs_law_t` |  | Active law |
| `pitch_mode` | `fcs_axis_mode_t` |  | Pitch mode |
| `roll_mode` | `fcs_axis_mode_t` |  | Roll mode |
| `yaw_mode` | `fcs_yaw_mode_t` |  | Yaw mode |
| `heave_mode` | `fcs_heave_mode_t` |  | Heave mode |
| `theta_cmd` | `azos_f32` | rad | Attitude commands |
| `phi_cmd` | `azos_f32` | rad | Attitude commands |
| `p_cmd` | `azos_f32` | rad/s | Rate commands (degraded law) |
| `q_cmd` | `azos_f32` | rad/s | Rate commands (degraded law) |
| `r_cmd` | `azos_f32` | rad/s | Yaw-rate command |
| `hdot_cmd` | `azos_f32` | m/s up | Vertical-speed command |
| `coll_max` | `azos_f32` | 0..1 | Collective limit from protections |
| `coll_bias` | `azos_f32` | 0..1 | Pilot cushion collective in autorotation |
| `vx_cmd` | `azos_f32` | m/s | Velocity commands |
| `vy_cmd` | `azos_f32` | m/s | Velocity commands |
| `psi_ref` | `azos_f32` | rad | Heading reference |
| `alt_ref` | `azos_f32` | m | Altitude reference |

**`fcs_claw_in_t`**: Input of the dissimilar control-law implementations.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `law` | `fcs_law_t` |  | Active law |
| `heave_mode` | `fcs_heave_mode_t` |  | Heave mode |
| `on_ground` | `azos_bool` |  | Weight on wheels |
| `rates_ok` | `azos_bool` |  | Body rates valid (direct-law damping) |
| `rig_active` | `azos_bool` |  | Maintenance rigging drives the servos |
| `theta` | `azos_f32` | rad | Measured attitude |
| `phi` | `azos_f32` | rad | Measured attitude |
| `p` | `azos_f32` | rad/s | Measured rates |
| `q` | `azos_f32` | rad/s | Measured rates |
| `r` | `azos_f32` | rad/s | Measured rates |
| `hdot` | `azos_f32` | m/s up | Measured vertical speed |
| `nr` | `azos_f32` | % | Rotor speed |
| `theta_cmd` | `azos_f32` | rad | Attitude commands |
| `phi_cmd` | `azos_f32` | rad | Attitude commands |
| `p_cmd` | `azos_f32` | rad/s | Rate commands |
| `q_cmd` | `azos_f32` | rad/s | Rate commands |
| `r_cmd` | `azos_f32` | rad/s | Rate commands |
| `hdot_cmd` | `azos_f32` | m/s | Vertical-speed command |
| `stick_lon` | `azos_f32` | -1..1 | Pilot cyclic |
| `stick_lat` | `azos_f32` | -1..1 | Pilot cyclic |
| `pedal` | `azos_f32` | -1..1 | Pilot pedals |
| `lever` | `azos_f32` | 0..1 | Pilot collective lever |
| `coll_max` | `azos_f32` | 0..1 | Collective limit |
| `coll_bias` | `azos_f32` | 0..1 | Collective added in NR governing |
| `rig` | `azos_f32[HAL_ACTS]` |  | Rigging servo commands |
| `yaw_off` | `azos_bool` |  | Tail rotor drive failed: no yaw loop, tail servo at mid-travel |

**`fcs_claw_out_t`**: Output of a control-law implementation.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `axis` | `azos_f32[AXIS_COUNT]` |  | Collective 0..1, longitudinal, lateral, pedal -1..1 |
| `servo` | `azos_f32[HAL_ACTS]` | -1..1 | Mixed servo commands |
| `integ` | `azos_f32[INT_COUNT]` |  | Integrators: pitch, roll, yaw, heave |

**`fcs_claw_ops_t`**: A control-law implementation.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `name` | `const azos_char *` |  | Description |
| `init` | `void (*)(void *state)` |  | Reset all states |
| `step` | `void (*)(void *state, const fcs_claw_in_t *in, fcs_claw_out_t *out)` |  | One step |
| `equalize` | `void (*)(void *state, const azos_f32 integ[INT_COUNT])` |  | Set integrators |

**`msg_fcs_to_eng_t`**: P0 to P1: data for engine control.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `eng` | `hal_engine_sens_t[HAL_ENGINES]` |  | Voted engine sensors |
| `eng_ok` | `azos_bool[HAL_ENGINES]` |  | Engine sensors valid |
| `eng_sw` | `azos_u8[HAL_ENGINES]` |  | Engine switches |
| `nr` | `azos_f32` | % | Rotor speed |
| `nr_ok` | `azos_bool` |  | Rotor speed valid |
| `coll` | `azos_f32` | 0..1 | Collective output (anticipation) |
| `on_ground` | `azos_bool` |  | Weight on wheels |
| `phase` | `azos_u8` |  | Flight phase |
| `idle_req` | `azos_bool` |  | Automatic autorotative landing: engines at FLY to IDLE |

**`msg_eng_to_fcs_t`**: P1 to P0: engine state for the flight phase and protections.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `state` | `azos_u8[HAL_ENGINES]` |  | fcs_eng_state_t per engine |
| `all_out` | `azos_bool` |  | No engine is delivering power |
| `oei` | `azos_bool` |  | One engine inoperative in flight |
| `tq_margin` | `azos_f32` | % | Smallest torque margin to the active limit |
| `any_running` | `azos_bool` |  | At least one engine starting, relighting or running |
| `any_starting` | `azos_bool` |  | At least one engine in CRANK, LIGHTOFF or ACCEL |
| `fuel` | `fcs_fuel_state_t` |  | Fuel on board, burn and endurance (flight management) |
| `tot_margin` | `azos_f32` | deg C | Smallest TOT margin to the active limit (0: none delivers) |
| `n1_margin` | `azos_f32` | % | Smallest N1 margin to the active limit (0: none delivers) |
| `tr_spd_ok` | `azos_bool` |  | Tail gearbox speed monitored: transmission sensors valid and in range, rotor driven |
| `tr_spd_low` | `azos_bool` |  | Tail gearbox speed below the rotor speed, confirmed (DTS_TR_SPEED) |
| `unit_limits` | `azos_bool` |  | Every engine delivering power is controlled by its engine control unit (its limits are the unit's topping loops) |

**`msg_fcs_status_t`**: P0 to P2: monitor results for fault management.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `seq` | `azos_u32` |  | Minor-frame counter |
| `lane` | `azos_u8` |  | This lane |
| `phase` | `azos_u8` |  | Flight phase |
| `law` | `azos_u8` |  | Control law from the sensor state (latched) |
| `law_active` | `azos_u8` |  | Control law in use (pilot direct-law selection included) |
| `ap` | `azos_u16` |  | Autopilot modes |
| `ap_disc` | `azos_bool` |  | Autopilot disconnect annunciation |
| `sens_failed` | `azos_u8[SG_COUNT]` |  | Bit l: lane l's sensor in this group failed (latched) |
| `sens_invalid` | `azos_u8[SG_COUNT]` |  | Bit l: lane l has reported this group invalid for its persistence time |
| `sens_invalid_now` | `azos_u8[SG_COUNT]` |  | Bit l: lane l reports this group invalid now |
| `in_failed` | `azos_u8[IN_COUNT]` |  | Bit l: lane l's input (fcs_input_t) failed (latched) |
| `group_ok` | `azos_bool[SG_COUNT]` |  | Group has a valid voted value |
| `ccdl_ok` | `azos_u8` |  | Bit l: messages from lane l fresh and intact |
| `engaged` | `azos_u8` |  | Bit l: lane l engaged |
| `voted_out` | `azos_u8` |  | Bit l: lane l voted out |
| `lane_states` | `azos_u8[HAL_LANES]` |  | Lane states as reported |
| `own_wrap_fault` | `azos_bool` |  | This lane's output stage failed its wrap-around |
| `own_miscompare` | `azos_bool` |  | This lane's command differed from the vote |
| `act_err` | `azos_f32[HAL_ACTS]` |  | Servo position minus voted command |
| `hyd` | `azos_f32[HAL_HYD]` | bar | Hydraulics |
| `bus_volts` | `azos_f32` | V | This lane's supply voltage |
| `bus_lane` | `azos_f32[HAL_LANES]` | V | Supply voltage of each lane (0 for a lane without a fresh message) |
| `bus_fresh` | `azos_u8` |  | Bit l: bus_lane[l] is from a fresh message |
| `pwr_state` | `azos_u8` |  | This lane's supply state (fcs_pwr_state_t) |
| `pwr_away` | `azos_u8` |  | Bit l: lane l announced its power-down and has not rejoined |
| `pwr_rejoins` | `azos_u8[HAL_LANES]` |  | Rejoins of each lane after an announced power-down |
| `backup_active` | `azos_bool` |  | An own MCE channel is in backup mode: the backup control unit flies |
| `backup_link` | `azos_bool` |  | An own MCE channel hears the backup control unit |
| `backup_known` | `azos_bool` |  | A fresh status of an own MCE channel says so |
| `pwr_interrupts` | `azos_u16` |  | Supply interrupts this lane rode through since start |
| `pwr_last_frames` | `azos_u16` | frames | Length of the last one |
| `nr` | `azos_f32` | % | Rotor speed |
| `on_ground` | `azos_bool` |  | Weight on wheels |
| `maint_sw` | `azos_bool` |  | Maintenance switch |
| `eng_sw` | `azos_u8[HAL_ENGINES]` |  | Engine switches |
| `rbrk_sw` | `azos_bool` |  | Rotor brake lever applied (voted) |
| `buttons` | `azos_u32` |  | Buttons pressed |
| `inc` | `hal_inceptors_t` |  | Voted inceptors |
| `inc_ok` | `azos_bool` |  | Inceptors valid |
| `act_pos` | `azos_f32[HAL_ACTS]` |  | Voted servo positions |
| `lvdt_ok` | `azos_bool` |  | Servo positions valid |
| `cond_faults` | `azos_u32` |  | This lane's conditioning detections (CF_\*) |
| `nav_faults` | `azos_u16` |  | Navigation and cross-lane detections (NF_\*) |
| `ra_notrack` | `azos_u8` |  | Bit l: lane l's radar altimeter has no track low down (fcs_nav_t::ra_nt) |
| `tat_miscompare` | `azos_u8` |  | Bit l: lane l's air temperature probe disagrees |
| `cue_fault` | `azos_u8` |  | Tactile cue faults (CUE_FLT_\*, fcs_cue.h) |
| `act` | `azos_u8[FCS_ACT_VIEW_BYTES]` |  | Actuators and MCE channels, serialised (fcs_act_pack_view) |
| `fms` | `fcs_fms_faults_t` |  | Flight-management faults |
| `ccdl_rej` | `azos_u8[HAL_LANES][CCDL_CHANNELS]` |  | CCDL messages rejected recently, bit (1 &lt;&lt; fcs_ccdl_result_t) per check, by sending lane and channel |
| `tail` | `azos_u8` |  | Tail rotor drive monitor and response (TLB_\*) |
| `vis` | `fcs_vis_faults_t` |  | Faults of the vision use (fcs_vis.c) |

**`msg_eng_status_t`**: P1 to P2: engine monitoring.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `state` | `azos_u8[HAL_ENGINES]` |  | fcs_eng_state_t |
| `overtemp` | `azos_bool[HAL_ENGINES]` |  | TOT above limit |
| `overtorque` | `azos_bool[HAL_ENGINES]` |  | Torque above limit |
| `n1_high` | `azos_bool[HAL_ENGINES]` |  | N1 above limit |
| `abort` | `azos_bool[HAL_ENGINES]` |  | Start aborted (MOTOR or ABORT) |
| `abort_reason` | `azos_u8[HAL_ENGINES]` |  | fcs_abort_t of the last start |
| `relight` | `azos_bool[HAL_ENGINES]` |  | Automatic relight in progress |
| `failed` | `azos_bool[HAL_ENGINES]` |  | Engine failure detected |
| `oei` | `azos_bool` |  | One engine inoperative |
| `nr` | `azos_f32` | % | Rotor speed |
| `in_flight` | `azos_bool` |  | Airborne |
| `ecu` | `azos_u8[HAL_ENGINES]` |  | The engine control units (EUB_\*) |
| `dt` | `fcs_dt_status_t` |  | Drive-train, oil and fuel detections and fuel state |

**`msg_health_to_fcs_t`**: P2 to P0: built-in-test and maintenance commands.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `pbit` | `azos_u8` |  | fcs_bit_status_t of power-up BIT |
| `maint_active` | `azos_bool` |  | Maintenance mode active |
| `rig_active` | `azos_bool` |  | Rigging or IBIT drives the servos |
| `rig` | `azos_f32[HAL_ACTS]` |  | Servo commands for rigging or IBIT |
| `aux_pump` | `azos_bool` |  | Run the electric hydraulic pump |
| `reset_count` | `azos_u32` |  | Increments on each accepted FCC reset |
| `force_disengage` | `azos_bool` |  | IBIT engage test: open the relay |
| `act_solo` | `azos_u8` |  | IBIT channel test: only this lane's MCE channels engaged (0xFF: all) |

**`msg_health_to_eng_t`**: P2 to P1: maintenance interlocks.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `inhibit_start` | `azos_bool` |  | Maintenance mode: engine start inhibited |

**`msg_tlm_fcs_t`**: Telemetry from P0.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `phase` | `azos_u8` |  | Modes |
| `law` | `azos_u8` |  | Modes |
| `pitch_mode` | `azos_u8` |  | Modes |
| `roll_mode` | `azos_u8` |  | Modes |
| `yaw_mode` | `azos_u8` |  | Modes |
| `heave_mode` | `azos_u8` |  | Modes |
| `ap` | `azos_u16` |  | Autopilot modes |
| `lane_state` | `azos_u8` |  | This lane's state |
| `engaged` | `azos_u8` | bits | Engaged lanes |
| `voted_out` | `azos_u8` | bits | Voted-out lanes |
| `ccdl_ok` | `azos_u8` | bits | Fresh CCDL links |
| `hover_phase` | `azos_u8` |  | Automatic hover phase (fcs_hover_phase_t) |
| `tail` | `azos_u8` |  | Tail rotor drive monitor and response (TLB_\*) |
| `nav` | `fcs_nav_t` |  | Navigation solution |
| `pilot` | `hal_inceptors_t` |  | Voted inceptors |
| `theta_cmd` | `azos_f32` |  | Commands |
| `phi_cmd` | `azos_f32` |  | Commands |
| `psi_ref` | `azos_f32` |  | Commands |
| `hdot_cmd` | `azos_f32` |  | Commands |
| `vx_cmd` | `azos_f32` |  | Commands |
| `vy_cmd` | `azos_f32` |  | Commands |
| `alt_ref` | `azos_f32` |  | Commands |
| `axis` | `azos_f32[AXIS_COUNT]` |  | Control-law axis outputs |
| `servo_voted` | `azos_f32[HAL_ACTS]` |  | Voted servo commands |
| `servo_lane` | `azos_f32[HAL_LANES][HAL_ACTS]` |  | Each lane's command before voting |
| `miscompare` | `azos_f32[HAL_LANES]` |  | Largest difference from the vote per lane |
| `sel` | `azos_f32[SEL_COUNT]` |  | Autopilot selections |
| `sens_failed` | `azos_u8[SG_COUNT]` | lane bits | Failed sensors per group |
| `act` | `azos_u8[FCS_ACT_VIEW_BYTES]` |  | Actuators and MCE channels, serialised (fcs_act_pack_view) |
| `fms` | `fcs_fms_tlm_t` |  | Flight management |
| `bus_lane` | `azos_f32[HAL_LANES]` | V | Supply voltage of each lane (0 without a fresh message) |
| `pwr_state` | `azos_u8` |  | This lane's supply state (fcs_pwr_state_t) |
| `pwr_away` | `azos_u8` | bits | Lanes away after announcing their power-down |
| `pwr_interrupts` | `azos_u16` |  | Supply interrupts this lane rode through since start |
| `arl_stage` | `azos_u8` |  | Automatic autorotative landing stage (fcs_arl_stage_t) |
| `backup` | `azos_u8` |  | Bit 0: backup mode seen on an own MCE channel; bit 1: backup link heard |
| `vis` | `fcs_vis_tlm_t` |  | Sensed obstacles kept: summary and one of them per frame (fcs_vis_tlm) |

**`msg_tlm_eng_t`**: Telemetry from P1.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `state` | `azos_u8[HAL_ENGINES]` |  | Engine states |
| `sw` | `azos_u8[HAL_ENGINES]` |  | Switch positions |
| `wf` | `azos_f32[HAL_ENGINES]` |  | Fuel demand |
| `n1` | `azos_f32[HAL_ENGINES]` |  | Voted engine data |
| `tot` | `azos_f32[HAL_ENGINES]` |  | Voted engine data |
| `tq` | `azos_f32[HAL_ENGINES]` |  | Voted engine data |
| `nr` | `azos_f32` |  | Rotor speed |
| `abort_reason` | `azos_u8[HAL_ENGINES]` |  | fcs_abort_t of the last start |
| `relights` | `azos_u8[HAL_ENGINES]` |  | Automatic relight attempts since power-up |
| `dt` | `fcs_dt_tlm_t` |  | Drive train, engine oil and fuel |

**`fcs_elec_tlm_t`**: Electrical power system as P2 monitors it (msg_tlm_health_t::elec, fcs_elec.c).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `d` | `hal_elec_t` |  | Last valid data of the electrical power monitor |
| `endurance_min` | `azos_f32` |  | Battery endurance, min (negative: the battery is not the only source) |
| `det` | `azos_u16` |  | Bit m: monitor m (fcs_elec_mon_t, fcs_elec.h) confirmed |
| `ok` | `azos_u8` |  | The data are valid |
| `pad` | `azos_u8` |  | Alignment (zero) |

**`msg_tlm_health_t`**: Telemetry from P2.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `n_cas` | `azos_u8` |  | Active messages |
| `cas` | `azos_u8[FCS_CAS_MAX]` |  | Active messages, most severe first |
| `pbit` | `azos_u8` |  | Power-up BIT status |
| `ibit` | `azos_u8` |  | Initiated BIT status |
| `ibit_progress` | `azos_u8` | % | Initiated BIT progress |
| `maint_active` | `azos_u8` |  | Maintenance mode |
| `rig_act` | `azos_u8` |  | Actuator being rigged, or 0xFF |
| `health` | `azos_u8` |  | fcs_health_t of this lane |
| `faults_logged` | `azos_u16` |  | Fault-log entries |
| `faults_active` | `azos_u16` |  | Faults currently active |
| `rig_pos` | `azos_f32` |  | Rigging command |
| `cas_unack` | `azos_u16` |  | Bit i: cas[i] not yet acknowledged |
| `master_warning` | `azos_u8` |  | MASTER WARNING lamp on |
| `master_caution` | `azos_u8` |  | MASTER CAUTION lamp on |
| `aural` | `azos_u8` |  | Aural alert: message number + 1, 0 for none |
| `rbrk` | `azos_u8` |  | Rotor brake lever applied (voted, as P2 has it) |
| `elec` | `fcs_elec_tlm_t` |  | Electrical power system |

**`fcs_bus_msg_t`**: Telemetry frame sent on the display data bus by P3.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `magic` | `azos_u32` |  | FCS_BUS_MAGIC (fcs_core_params.h) |
| `seq` | `azos_u32` |  | Frame counter |
| `lane` | `azos_u8` |  | Sending lane |
| `pad` | `azos_u8[FCS_BUS_PAD_BYTES]` |  | Alignment |
| `fcs` | `msg_tlm_fcs_t` |  | From P0 |
| `eng` | `msg_tlm_eng_t` |  | From P1 |
| `health` | `msg_tlm_health_t` |  | From P2 |
| `cpu_pct10` | `azos_u16` |  | Last minor-frame load, 0.1 % |
| `cpu_max_pct10` | `azos_u16` |  | Largest minor-frame load, 0.1 % |
| `claw_us` | `azos_u16` | us | Control-law process execution time |
| `claw_max_us` | `azos_u16` | us | Largest control-law execution time |
| `overruns` | `azos_u32` |  | Budget overruns, all processes |
| `os_events` | `azos_u32` |  | AZOS event-log entries |

**`msg_maint_line_t`**: Maintenance request or reply line.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `text` | `azos_char[HAL_MAINT_MAX]` |  | NUL-terminated text |

**`fcs_cas_def_t`**: Crew-alerting message definition.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `text` | `const azos_char *` |  | Message text |
| `level` | `fcs_cas_level_t` |  | Level |

#### `apps/fcs/include/fcs_vis.h`

**`fcs_vis_faults_t`**: Faults reported to P2 (bit f of active: fault f active, with detail[f]).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `active` | `azos_u32` |  | Active faults, bit per fcs_vis_flt_t |
| `detail` | `azos_u8[FVS_FLT_COUNT]` |  | Detail of each fault |

**`fcs_vis_box_t`**: One sensed obstacle kept by the lanes: a box standing on the ground.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `pos` | `hal_geo_t` |  | Centre of the footprint, WGS-84 |
| `half_len` | `azos_f32` | m | Half length along hdg_deg |
| `half_wid` | `azos_f32` | m | Half width |
| `hdg_deg` | `azos_f32` | deg | Direction of the length axis from true north |
| `top` | `azos_f32` | m | Top above mean sea level (raised by FVS_OPEN_TOP_M when it was not seen) |
| `id` | `azos_u8` |  | Vision identity that made or last grew it |
| `open` | `azos_u8` |  | 1: its top was never seen |

**`fcs_vis_set_t`**: The kept sensed obstacles: what the flight management puts in its map.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `n` | `azos_u8` |  | Obstacles kept |
| `ver` | `azos_u32` |  | One more at every change of the set |
| `crc` | `azos_u32` |  | CRC-32 of the set, compared across the lanes |
| `box` | `fcs_vis_box_t[FVS_BOX_MAX]` |  | The obstacles |

**`fcs_vis_trk_t`**: An identity of the vision computer followed by the lanes.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `id` | `azos_u8` |  | Identity, 0: free slot |
| `hits` | `azos_u8` |  | Pictures counted toward belief since its count started (saturates) |
| `box` | `azos_u8` |  | Kept obstacle it made or grew, plus 1 (0: not yet confirmed) |
| `first_ms` | `azos_u32` | ms | Exposure of the picture its count started at (vision computer clock) |
| `last_ms` | `azos_u32` | ms | Exposure of its last picture |
| `last_pic` | `azos_u32` |  | Frame counter of its last picture |
| `close` | `azos_u8` |  | 1: first sighted much nearer than the unit should have seen it: more evidence asked |
| `need` | `azos_u8` |  | Pictures it must be counted in to be believed (0: none of its pictures used yet) |
| `wait_ms` | `azos_u32` | ms | and the time they must span |
| `foot` | `fcs_vis_box_t` |  | Footprint of its first sighting (of the latest, for a close one that moved off it) |

**`fcs_vis_latch_t`**: A crew or maintenance alert with debounce: set and release conditions, a release delay, a minimum on-time and a minimum off-time (latch_step in fcs_vis.c).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `on` | `azos_u8` |  | 1: the alert is on |
| `t_state` | `azos_u16` |  | Steps since it last changed (saturates; AZOS_U16_MAX at start) |
| `t_clear` | `azos_u16` |  | Steps its release condition has held without a break |

**`fcs_vis_msg_t`**: The vision message of CCDL channel 2: the sender's latest accepted report and its kept set.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `lane` | `azos_u8` |  | Sending lane |
| `state` | `azos_u8` |  | Sender's lane state |
| `seq` | `azos_u32` |  | Sender's message sequence number |
| `offered` | `azos_u8` |  | 1: a report follows (accepted within FVS_FRESH_MS), 0: none |
| `count` | `azos_u32` |  | The report's message counter |
| `pic` | `azos_u32` |  | Its frame counter |
| `t_ms` | `azos_u32` | ms | Exposure of its pictures |
| `status` | `azos_u8` |  | Its status bits (HAL_VIS_ST_\*) |
| `n` | `azos_u8` |  | Its obstacles |
| `obst` | `hal_vis_obst_t[HAL_VIS_OBST_MAX]` |  | The obstacles (zero beyond n) |
| `set_crc` | `azos_u32` |  | CRC of the sender's kept set (fcs_vis_set_t::crc) |

**`fcs_vis_nav_t`**: Navigation for one step.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `pos_ok` | `azos_bool` |  | Position and velocity valid |
| `pos` | `hal_geo_t` |  | Position, WGS-84 |
| `vn` | `azos_f32` | m/s | Ground velocity along true north and east |
| `ve` | `azos_f32` | m/s | Ground velocity along true north and east |
| `alt_ok` | `azos_bool` |  | Altitude valid |
| `alt` | `azos_f32` | m | Altitude above mean sea level |
| `gnd_ok` | `azos_bool` |  | Ground elevation under the aircraft known |
| `gnd` | `azos_f32` | m above mean sea level | That elevation |
| `hdg_ok` | `azos_bool` |  | Heading valid |
| `hdg` | `azos_f32` | rad: where the cameras look | True heading |

**`fcs_vis_way_t`**: A record of the aircraft's way: where it was and where the cameras looked.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `ok` | `azos_bool` |  | Position and heading valid |
| `pos` | `hal_geo_t` |  | Position, WGS-84 |
| `hdg` | `azos_f32` | rad | True heading |

**`fcs_vis_tlm_t`**: Vision part of the lane telemetry.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `n` | `azos_u8` |  | Obstacles kept |
| `flags` | `azos_u8` |  | FVS_TLM_\* bits |
| `idx` | `azos_u8` |  | Index of the obstacle given in box (meaningful below n) |
| `tracks` | `azos_u8` |  | Identities followed |
| `box` | `fcs_vis_box_t` |  | Kept obstacle idx |

**`fcs_vis_t`**: State of the vision use in one lane.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `heard` | `azos_bool` |  | A report has been accepted on the link since start |
| `rx_frames` | `azos_u32` |  | Frames the HAL had received at the last read |
| `rx_refused` | `azos_u32` |  | Frame ends the HAL had refused at the last read |
| `bad_hold` | `azos_u16` |  | Steps since the HAL last refused one are fewer than FVS_HOLD_MS: this many left |
| `last_count` | `azos_u32` |  | Message counter of the last accepted report |
| `own` | `hal_vis_report_t` |  | The last accepted report |
| `own_age` | `azos_u16` |  | Steps since it was accepted (saturates) |
| `ref_hold` | `azos_u16` |  | Steps the report-refused fault stays (FVS_HOLD_MS after the last refusal) |
| `ref` | `azos_u8` |  | Why the last report was refused (fcs_vis_refuse_t or vis_icd_result_t) |
| `rs_n` | `azos_u8` |  | Good reports in a row, behind the last accepted counter, each counter 1 above the one before (saturates): a new sequence taking shape |
| `rs_last` | `azos_u32` |  | Message counter of the last of them |
| `rs_seen` | `azos_u8` |  | New sequences taken up since start (saturates) |
| `rs_hold` | `azos_u16` |  | Steps the restart fault stays |
| `sent` | `fcs_vis_msg_t` |  | This lane's message of the last step, as sent |
| `tx_seq` | `azos_u32` |  | Its sequence number |
| `rx` | `fcs_vis_msg_t[HAL_LANES]` |  | The other lanes' latest messages |
| `fresh` | `azos_bool[HAL_LANES]` |  | Lane j's message was received in this step |
| `rx_seq` | `azos_u32[HAL_LANES]` |  | Sequence number of lane j's latest accepted message |
| `voted` | `azos_bool` |  | A report has been voted since start |
| `v_count` | `azos_u32` |  | Message counter of the last voted report |
| `v_pic` | `azos_u32` |  | Frame counter of the last picture whose obstacles were used |
| `v_status` | `azos_u8` |  | Status bits of the last voted report |
| `vote_bad` | `azos_u16` |  | Consecutive steps with lanes in disagreement |
| `vote_lanes` | `azos_u8` |  | Lanes disagreeing, bit per lane |
| `seen` | `azos_bool` |  | A valid voted report has been seen: the unit is fitted |
| `talked` | `azos_bool` |  | A frame has come on this lane's link (accepted or refused) or a report has been voted: the unit is fitted |
| `talk` | `azos_u16` |  | Steps since it first did (saturates; counted by fcs_vis_link) |
| `quiet` | `azos_u16` |  | Steps since the last new voted report, or since the unit first talked (saturates; counted by fcs_vis_link) |
| `rep_l` | `fcs_vis_latch_t` |  | No report voted (FVS_FLT_NOREP) |
| `invalid` | `azos_u16` |  | Steps since the last valid voted report of a new picture (saturates) |
| `fail_l` | `fcs_vis_latch_t` |  | VISION FAIL |
| `lid_seen` | `azos_bool` |  | A valid voted report with the lidar bit has been seen |
| `lid_invalid` | `azos_u16` |  | Steps since the last valid voted report of a new picture with the lidar bit (saturates) |
| `lid_l` | `fcs_vis_latch_t` |  | LIDAR FAIL |
| `link_l` | `fcs_vis_latch_t` |  | VIS LINK |
| `vote_l` | `fcs_vis_latch_t` |  | VIS VOTE |
| `impl_hold` | `azos_u16` |  | Steps the implausible fault stays |
| `impl_id` | `azos_u8` |  | Identity refused last |
| `trk` | `fcs_vis_trk_t[FVS_TRK_MAX]` |  | Identities followed |
| `set` | `fcs_vis_set_t` |  | Kept obstacles |
| `way` | `fcs_vis_way_t[FVS_WAY_N]` |  | The aircraft's way: the present record and those of the last FVS_SEE_LATE_MS |
| `way_i` | `azos_u8` |  | Next record written |
| `way_n` | `azos_u8` |  | Records held |
| `way_timer` | `azos_u16` |  | Steps since the last record |
| `ahead` | `azos_bool` |  | A kept obstacle is ahead (velocity check, with hysteresis) |
| `ahead_box` | `azos_u8` |  | Which |
| `ahead_l` | `fcs_vis_latch_t` |  | OBSTACLE AHEAD |
| `told` | `azos_u8[FVS_BOX_MAX]` |  | 1: kept obstacle i has had its OBSTACLE AHEAD (it stays with the obstacle as it grows; a new one starts at 0) |
| `out_told` | `azos_u8` |  | Obstacles left out of the map when OBSTACLE AHEAD last told it |
| `tlm_idx` | `azos_u8` |  | Kept obstacle shown in the telemetry |
| `tlm_timer` | `azos_u16` |  | Steps it has been shown |
| `flt` | `fcs_vis_faults_t` |  | Faults reported to P2 |

#### `apps/vision/include/vis_app.h`

**`vis_nav_sample_t`**: The navigation sources as the input process read them at one time.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `t_us` | `azos_u64` | us | AZOS time of the reading |
| `nav` | `hal_vis_nav_t[HAL_VIS_NAV_SOURCES]` |  | Each source, its position carried forward (vis_app.c nav_carry) |

**`vis_msg_sense_t`**: Message of the port "sense": the state of the sensing partition.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `beat` | `azos_u32` |  | One more in every message |
| `seq` | `azos_u32` |  | Frame counter of the last picture whose obstacles were taken out (0: none yet) |
| `t_us` | `azos_u64` | us | Its exposure, AZOS time |
| `pictures` | `azos_u32` |  | Pictures whose obstacles were taken out since the partition started |
| `dropped` | `azos_u32` |  | Picture pairs not worked on since then (the pipeline was busy, or the pair incomplete) |
| `units` | `azos_u16` |  | Releases the last finished picture used |
| `status` | `azos_u8` |  | HAL_VIS_ST_CAM_L, _CAM_R, _ALIGN, _NAV and _LIDAR as they are now |
| `outcome` | `azos_u8` |  | vis_outcome_t of the last finished picture |
| `more` | `azos_u8` |  | More obstacles than the report holds |
| `n` | `azos_u8` |  | Obstacles used |
| `used` | `azos_u8` |  | VIS_USED_\* bits: the sensors whose sightings went into the map with the last finished picture |
| `pad` | `azos_u8` |  | Alignment (zero) |
| `obst` | `hal_vis_obst_t[HAL_VIS_OBST_MAX]` |  | Obstacles of that picture seen in at least VIS_RPT_AGE_MIN pictures, nearest first |

**`vis_hyst_t`**: A state with hysteresis: it changes once the condition to change it has held for a time.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `on` | `azos_bool` |  | State |
| `holding` | `azos_bool` |  | The condition to change it holds |
| `t0` | `azos_u64` | us | Since when, AZOS time |

**`vis_check_t`**: A check with persistence: bad after VIS_CHK_BAD_N bad results in a row, good again after VIS_CHK_GOOD_N good ones.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `bad` | `azos_u8` |  | Bad results in a row |
| `good` | `azos_u8` |  | Good results in a row |
| `ok` | `azos_bool` |  | State |

**`vis_sense_t`**: Data of partition SENSE (its memory region).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `pipe` | `vis_pipe_t` |  | The pipeline |
| `ready` | `azos_bool` |  | The calibrations were read and accepted |
| `in_work` | `azos_bool` |  | A picture pair is in the pipeline |
| `work_seq` | `azos_u32` |  | Its frame counter |
| `work_t` | `azos_u64` | us | Its exposure, AZOS time |
| `fix_why` | `azos_u8` |  | vis_nav_why_t of its fix |
| `ring` | `vis_nav_sample_t[VIS_NAV_RING]` |  | Navigation history, oldest overwritten |
| `ring_at` | `azos_u8` |  | Next entry to write |
| `ring_n` | `azos_u8` |  | Entries written (up to VIS_NAV_RING) |
| `raw_pos` | `hal_geo_t[HAL_VIS_NAV_SOURCES]` |  | Per source: the position as the source last gave it |
| `raw_t` | `azos_u64[HAL_VIS_NAV_SOURCES]` | us | Per source: when that position first came (0: never) |
| `last_seq` | `azos_u32` |  | Frame counter of the last pair taken or passed over |
| `cam_seq` | `azos_u32[HAL_VIS_EYES]` |  | Per camera: frame counter of its newest picture |
| `cam_t` | `azos_u64[HAL_VIS_EYES]` |  | Per camera: AZOS time its newest picture came (0: none yet) |
| `cam` | `vis_check_t[HAL_VIS_EYES]` |  | Per camera: the picture checks (frozen, flat) |
| `align` | `vis_check_t` |  | The alignment check |
| `nav_ok` | `azos_u8` |  | Navigation usable now (vis_nav_choose on the newest reading) |
| `nav_why` | `azos_u8` |  | vis_nav_why_t of the last choice |
| `flt` | `azos_u32[HAL_VIS_EYES]` |  | Bit c of entry k: fault code c with detail k (or of a fault without a camera detail, entry 0) detected and not yet gone |
| `lid_ready` | `azos_bool` |  | The lidar's calibration was read and accepted |
| `lid_seq` | `azos_u32` |  | Scan counter of its newest scan (0: none yet) |
| `lid_t` | `azos_u64` |  | AZOS time its newest scan came (the start of the partition before one) |
| `lid_exp` | `azos_u64` | us | Frame sync of its newest scan, AZOS time |
| `lid_taken` | `azos_u32` |  | Scan counter of the last scan taken or passed over |
| `lid_bit` | `azos_u8` |  | Built-in test result of its newest scan |
| `work_bit` | `azos_u8` |  | Built-in test result of the scan in work |
| `lid` | `vis_check_t` |  | The lidar check (frozen, bloomed, blind, BIT) of the scans worked on |
| `reach` | `azos_f32` | m | Reach of the reference wire at the newest scan |
| `shrt` | `vis_hyst_t` |  | The reach is short (HLR-VIS-055) |
| `eg` | `azos_f32` | ms | Exposure time times gain of the newest pictures |
| `low` | `vis_hyst_t` |  | The light is low for the cameras (HLR-VIS-056) |
| `msg` | `vis_msg_sense_t` |  | The message of the port |

**`vis_out_t`**: Data of partition REPORT (its memory region).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `count` | `azos_u32` |  | Message counter of the last report |
| `rpt` | `hal_vis_report_t` |  | The last report |
| `wire` | `azos_u8[HAL_VIS_RPT_MAX_BYTES]` |  | It serialised |
| `len` | `azos_u16` |  | Its length |
| `sent` | `azos_u32[HAL_LANES]` |  | Per lane: reports the link took |
| `flt` | `azos_u32[HAL_LANES]` |  | Bit c of entry k: fault code c for lane k (or of a fault without a lane detail, entry 0) detected and not yet gone |

**`vis_app_t`**: The application.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `hal` | `const hal_vis_t *` |  | The vision computer's hardware |
| `os` | `azos_t *` |  | Its AZOS instance |
| `sense` | `vis_sense_t` |  | P0 data |
| `out` | `vis_out_t` |  | P1 data |
| `parts` | `azos_partition_cfg_t[VIS_PART_COUNT]` |  | Partition table |
| `procs` | `azos_process_cfg_t[VIS_PROC_COUNT]` |  | Schedule table |
| `ports` | `azos_port_cfg_t[VIS_PORT_COUNT]` |  | Port table |
| `regions` | `azos_region_cfg_t[VIS_PART_COUNT]` |  | Memory regions: each partition's data |
| `cfg` | `azos_config_t` |  | The configuration |

#### `apps/vision/include/vis_ground.h`

**`vis_view_t`**: How the rectified camera sees the level world at one exposure.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `fwd` | `azos_f32[VIS_AXES]` |  | Level forward in rectified camera axes |
| `right` | `azos_f32[VIS_AXES]` |  | Level right in rectified camera axes |
| `down` | `azos_f32[VIS_AXES]` |  | Down in rectified camera axes |
| `cam_h` | `azos_f32` | m | Left optical centre above the ground under the aircraft |
| `cam_fwd` | `azos_f32` | m | Left optical centre ahead of the aircraft reference point, level axes |
| `cam_right` | `azos_f32` | m | Left optical centre right of the aircraft reference point, level axes |
| `fb` | `azos_f32` |  | Disparity times distance: VIS_F_PX times the baseline, px m |
| `ax` | `azos_f32[VIS_W]` |  | Per picture column: (x - VIS_CX) / VIS_F_PX |

**`vis_cells_t`**: Counts of one picture's matched pixels and the table of level columns and disparities.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `n` | `azos_u16[VIS_BINS][VIS_UW]` |  | Pixels above the ground per disparity bin and level column |
| `frac` | `azos_u16[VIS_BINS][VIS_UW]` |  | Sum of their level disparities above the start of the bin, 1/VIS_SUB px |
| `top` | `azos_s16[VIS_BINS][VIS_UW]` |  | Smallest slope of them (the highest pixel), 1/VIS_SLOPE_ONE |
| `bot` | `azos_s16[VIS_BINS][VIS_UW]` |  | Largest slope of them (the lowest pixel), 1/VIS_SLOPE_ONE |
| `row` | `azos_u16[VIS_BINS][VIS_UW]` |  | First picture row of them |
| `seen` | `azos_u8[VIS_UW]` |  | A matched pixel fell in this level column |
| `high` | `azos_u8[VIS_UW]` |  | A pixel of this level column is higher above the camera than is counted |
| `edge` | `azos_f32[VIS_UW]` |  | Largest slope (down over forward) of a pixel on the picture's border in this level column (-VIS_BIG: none) |
| `valid` | `azos_u32` |  | Matched pixels placed |
| `ground` | `azos_u32` |  | Of them on the ground (inside the tolerance) |
| `above` | `azos_u32` |  | Above the ground and counted in the table |
| `below` | `azos_u32` |  | Below the ground by more than the tolerance |
| `out` | `azos_u32` |  | Above the ground but not counted: too high, too near or too far |
| `resid` | `azos_u32[VIS_RES_BINS]` |  | Histogram of disparity minus the disparity of the ground at that pixel |

**`vis_hit_t`**: One sighting: a full run of cells of a level column.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `fwd` | `azos_f32` | m | Ahead of the aircraft reference point, level axes |
| `right` | `azos_f32` | m | Right of it |
| `sigma` | `azos_f32` | m | Standard deviation of fwd from the disparity error |
| `top` | `azos_f32` | m | Highest pixel above the ground, at the sighting's distance |
| `bot` | `azos_f32` | m | Lowest pixel above the ground, at the sighting's distance |
| `n` | `azos_u16` |  | Pixels |
| `open` | `azos_bool` |  | The top is not known: it is in the first rows of the picture or higher than is counted |

#### `apps/vision/include/vis_lidar.h`

**`vis_lid_stats_t`**: Counts of the scan in work.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `echoes` | `azos_u32` |  | Beams with an echo |
| `ground` | `azos_u32` |  | Beams whose last echo is ground |
| `obst` | `azos_u32` |  | Obstacle echoes |
| `kept` | `azos_u32` |  | Of them kept and added to the map |
| `isolated` | `azos_u32` |  | Obstacle echoes nearer than VIS_LID_RAIN_M not kept (rain, noise) |
| `sat` | `azos_u32` |  | Beams with an echo saturated |
| `window` | `azos_u32` |  | Beams whose first echo is nearer than VIS_LID_WINDOW_M (the window) |
| `sig` | `azos_u32` |  | Signature of the echoes (frozen-scan check) |

**`vis_lid_out_t`**: Where the aircraft was and what the map's fade needs, for the sightings of a scan.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `cpsi` | `azos_f32` |  | Cosine and sine of the true heading |
| `spsi` | `azos_f32` |  | Cosine and sine of the true heading |
| `alt` | `azos_f32` | m | Altitude above mean sea level of the aircraft reference point |
| `seen` | `azos_u8 *` |  | Per level column: an echo fell in it (VIS_UW entries, set here) |
| `nearest` | `azos_f32 *` | m | Per level column: forward distance of the nearest sighting (0: none; lowered here) |
| `sigma` | `azos_f32 *` | m | Per level column: sigma of that sighting's distance |

**`vis_lidar_t`**: The lidar's data in the pipeline.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `cal` | `hal_vis_lid_cal_t` |  | Its calibration |
| `axes` | `vis_mat_t` |  | Its as-built axes in body axes (from lidar to body) |
| `sa` | `azos_f32[HAL_VIS_LID_COLS]` |  | Per column: sine of its azimuth |
| `ca` | `azos_f32[HAL_VIS_LID_COLS]` |  | Per column: cosine of it |
| `se` | `azos_f32[HAL_VIS_LID_ROWS]` |  | Per row: sine of its elevation |
| `ce` | `azos_f32[HAL_VIS_LID_ROWS]` |  | Per row: cosine of it |
| `ok` | `azos_bool` |  | The calibration was accepted |
| `beam` | `hal_vis_beam_t[HAL_VIS_LID_BEAMS]` |  | The scan in work, as it came |
| `cls` | `azos_u8[HAL_VIS_LID_BEAMS]` |  | Per beam: VIS_LC_\* bits |
| `lv` | `vis_mat_t` |  | From lidar axes to level axes at the scan |
| `org` | `azos_f32[VIS_AXES]` | m | The lidar's optical centre in level axes |
| `height` | `azos_f32` | m | Aircraft reference point above the ground under it |
| `st` | `vis_lid_stats_t` |  | Counts of the scan in work |

#### `apps/vision/include/vis_map.h`

**`vis_obj_t`**: An obstacle taken from the map.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `id` | `azos_u8` |  | Identity kept from picture to picture (1 to VIS_ID_MAX; 0: none) |
| `conf` | `azos_u8` | percent of VIS_EV_MAX | Confidence: mean evidence of its cells |
| `flags` | `azos_u8` |  | VIS_F_OPEN, VIS_F_NEW |
| `age` | `azos_u8` |  | Pictures in a row it has been taken out of the map with this identity (saturates at VIS_AGE_MAX) |
| `cells` | `azos_u16` |  | Map cells |
| `n` | `azos_f32` | m | Centre north and east of the map anchor |
| `e` | `azos_f32` | m | Centre north and east of the map anchor |
| `half_len` | `azos_f32` | m | Half length along hdg |
| `half_wid` | `azos_f32` | m | Half width across hdg |
| `hdg` | `azos_f32` | rad | Direction of the length axis from true north (0 to below pi) |
| `top` | `azos_f32` | m | Top above mean sea level |
| `range` | `azos_f32` | m | From the aircraft to the centre less the half length, not below 0 |
| `pos` | `hal_geo_t` |  | Centre, WGS-84 |

**`vis_group_t`**: Running sums of one group of joined cells.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `cells` | `azos_u32` |  | Cells |
| `ev` | `azos_u32` |  | Sum of their evidence |
| `a0` | `azos_f32[VIS_BOX_ANGLES]` |  | Per direction: smallest place of a cell along it, cells |
| `a1` | `azos_f32[VIS_BOX_ANGLES]` |  | Per direction: largest place along it |
| `b0` | `azos_f32[VIS_BOX_ANGLES]` |  | Per direction: smallest place across it |
| `b1` | `azos_f32[VIS_BOX_ANGLES]` |  | Per direction: largest place across it |
| `top` | `azos_s16` |  | Highest top of its cells, VIS_ALT_LSB_M |
| `flags` | `azos_u8` |  | VIS_F_OPEN when any cell has it |

**`vis_map_t`**: The map.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `anchor` | `hal_geo_t` |  | WGS-84 position of the origin of the map's metres |
| `kn` | `azos_f32` |  | Metres of one position code north and east at the anchor |
| `ke` | `azos_f32` |  | Metres of one position code north and east at the anchor |
| `placed` | `azos_bool` |  | The anchor is set and the window is valid |
| `clear_row` | `azos_u16` |  | Rows still to empty after a reset (0: none) |
| `gi` | `azos_s32` |  | Cell numbers (north, east) of the window's first row and column |
| `gj` | `azos_s32` |  | Cell numbers (north, east) of the window's first row and column |
| `ac_n` | `azos_f32` | m | Aircraft north and east of the anchor |
| `ac_e` | `azos_f32` | m | Aircraft north and east of the anchor |
| `ev` | `azos_u8[VIS_MAP_CELLS]` |  | Evidence, 0 to VIS_EV_MAX |
| `flag` | `azos_u8[VIS_MAP_CELLS]` |  | VIS_F_HIT, VIS_F_OPEN |
| `top` | `azos_s16[VIS_MAP_CELLS]` |  | Top above mean sea level, VIS_ALT_LSB_M |
| `label` | `azos_u16[VIS_MAP_CELLS]` |  | Group label of the cell at the last extraction (0: none) |
| `rows` | `azos_u16[VIS_MAP_N]` |  | Per ring row: its cells with evidence |
| `parent` | `azos_u16[VIS_LABELS_MAX]` |  | Label joined to (itself: a group) |
| `n_labels` | `azos_u16` |  | Labels given in this extraction |
| `group` | `vis_group_t[VIS_LABELS_MAX]` |  | Sums per group label |
| `obj` | `vis_obj_t[VIS_OBJ_MAX]` |  | Obstacles of the present picture, nearest first |
| `n_obj` | `azos_u8` |  | Their number |
| `prev` | `vis_obj_t[VIS_OBJ_MAX]` |  | Obstacles of the picture before |
| `n_prev` | `azos_u8` |  | Their number |
| `next_id` | `azos_u8` |  | Identity given last |
| `more` | `azos_bool` |  | There were more groups or labels than can be held |
| `dir_n` | `azos_f32[VIS_BOX_ANGLES]` |  | North part of the unit vector of each box direction |
| `dir_e` | `azos_f32[VIS_BOX_ANGLES]` |  | East part of it |

**`vis_look_t`**: What the map needs to know about the present picture to let unseen cells fade.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `cpsi` | `azos_f32` |  | Cosine and sine of the true heading |
| `spsi` | `azos_f32` |  | Cosine and sine of the true heading |
| `seen` | `const azos_u8 *` |  | Per level column: a matched pixel fell in it (VIS_UW entries) |
| `nearest` | `const azos_f32 *` | m | Per level column: forward distance of the nearest sighting (0: none) |
| `sigma` | `const azos_f32 *` | m | Per level column: sigma of that sighting's distance |

#### `apps/vision/include/vis_mon.h`

**`vis_pic_t`**: What was measured on one camera's picture as it came.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `sum` | `azos_u32` |  | Sum of the sampled pixels |
| `sq` | `azos_u32` |  | Sum of their squares |
| `n` | `azos_u32` |  | Sampled pixels |
| `sig` | `azos_u32` |  | Signature of the sampled pixels: two pictures with the same signature are taken as the same picture |

**`vis_align_t`**: Result of the alignment check of one picture pair.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `tested` | `azos_u8` |  | Patches with enough texture across and along the rows |
| `off` | `azos_u8` |  | Of them, those that match clearly better in another row |
| `dy` | `azos_s8[VIS_AL_PATCHES]` |  | Per patch: row offset of the best match (0 when not tested) |

#### `apps/vision/include/vis_pipe.h`

**`vis_fix_t`**: Where the aircraft was when the pictures were taken.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `phi` | `azos_f32` | rad | Roll, pitch and true heading |
| `theta` | `azos_f32` | rad | Roll, pitch and true heading |
| `psi` | `azos_f32` | rad | Roll, pitch and true heading |
| `pos` | `hal_geo_t` |  | Position, WGS-84 |
| `alt` | `azos_f32` | m | Altitude above mean sea level |
| `height` | `azos_f32` | m | Aircraft reference point above the ground under it |
| `valid` | `azos_bool` |  | All of them are known |

**`vis_pipe_t`**: State and working memory of the pipeline.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `rect` | `vis_rect_t` |  | Rectification data |
| `match` | `vis_match_t` |  | Matcher |
| `view` | `vis_view_t` |  | View of the present picture |
| `cells` | `vis_cells_t` |  | Table of level columns and disparities |
| `map` | `vis_map_t` |  | Obstacle map |
| `img` | `azos_u8[HAL_VIS_EYES][VIS_PIX]` |  | Rectified pictures |
| `pre` | `azos_u8[HAL_VIS_EYES][VIS_PIX]` |  | Prefiltered, full size |
| `hz` | `azos_u8[VIS_PIX]` |  | Edge-direction picture of the left camera, full size |
| `hhz` | `azos_u8[VIS_HPIX]` |  | The same, half size |
| `qhz` | `azos_u8[VIS_QPIX]` |  | The same, quarter size |
| `half` | `azos_u8[HAL_VIS_EYES][VIS_HPIX]` |  | Half size |
| `hpre` | `azos_u8[HAL_VIS_EYES][VIS_HPIX]` |  | Prefiltered, half size |
| `quar` | `azos_u8[HAL_VIS_EYES][VIS_QPIX]` |  | Quarter size |
| `qpre` | `azos_u8[HAL_VIS_EYES][VIS_QPIX]` |  | Prefiltered, quarter size |
| `disp` | `azos_s16[VIS_PIX]` |  | Disparity of the left picture, 1/VIS_SUB px of the full size (VIS_DISP_NONE: none) |
| `row` | `azos_s16[VIS_W]` |  | One matched row |
| `nearest` | `azos_f32[VIS_UW]` | m | Per level column: forward distance of the nearest sighting (0: none) |
| `nsig` | `azos_f32[VIS_UW]` | m | Per level column: sigma of that sighting's distance |
| `src` | `const azos_u8 *[HAL_VIS_EYES]` |  | The pictures in work, as the cameras gave them |
| `fix` | `vis_fix_t` |  | Where the aircraft was at the exposure |
| `stage` | `azos_u8` |  | vis_stage_t |
| `level` | `azos_u8` |  | Size being matched (0: full) |
| `at` | `azos_u16` |  | Next row, column or step of the stage |
| `units` | `azos_u32` |  | Releases used by the picture in work |
| `units_last` | `azos_u32` |  | Releases the last finished picture used |
| `pic` | `vis_pic_t[HAL_VIS_EYES]` |  | Measures of the pictures as they came |
| `prev_sig` | `azos_u32[HAL_VIS_EYES]` |  | Signature of each camera's last picture |
| `have_prev` | `azos_bool` |  | A picture pair was measured before |
| `cam` | `azos_u8[HAL_VIS_EYES]` |  | VIS_CAM_\* bits of each camera's present picture |
| `align` | `vis_align_t` |  | Alignment check of the present pair |
| `outcome` | `azos_u8` |  | vis_outcome_t of the last finished picture |
| `mstats` | `vis_match_stats_t[VIS_LEVELS]` |  | Matcher counts per size of the present picture |
| `sightings` | `azos_u16` |  | Sightings of the present picture |
| `floating` | `azos_u16` |  | Sightings of the present picture refused as floating |
| `mapped` | `azos_bool` |  | The present picture's sightings went into the map |
| `lid` | `vis_lidar_t` |  | The lidar's data and its scan in work |
| `seen` | `azos_u8[VIS_UW]` |  | Per level column: a matched pixel or a lidar echo fell in it |
| `pair` | `azos_bool` |  | The exposure in work has a camera pair |
| `cams` | `azos_bool` |  | Its pictures are matched (the cameras are used) |
| `cams_done` | `azos_bool` |  | Their sightings go to the map (the cameras' part reached its table) |
| `aligned` | `azos_bool` |  | The alignment of its pair was checked |
| `scan` | `azos_bool` |  | It has a lidar scan |
| `lid_trust` | `azos_bool` |  | The scan's echoes may go to the map (the lidar's check is good) |
| `lid_use` | `azos_bool` |  | They do: trusted, and the scan's own check is clean |
| `lchk_done` | `azos_bool` |  | The scan was checked |
| `lchk` | `azos_u8` |  | VIS_LCHK_\* bits of that check |
| `cam_out` | `azos_u8` |  | VIS_OUT_CAMERA or VIS_OUT_ALIGN when the cameras' part failed so (else VIS_OUT_NONE) |
| `lid_prev_sig` | `azos_u32` |  | Signature of the last scan checked |
| `lid_have_prev` | `azos_bool` |  | A scan was checked before |

#### `apps/vision/include/vis_rect.h`

**`vis_mat_t`**: A 3 x 3 matrix: m[i][j] is row i, column j.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `m` | `azos_f32[VIS_AXES][VIS_AXES]` |  | Elements |

**`vis_rect_t`**: Rectification data of the camera pair, built once from the calibrations.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `lut` | `azos_u32[HAL_VIS_EYES][VIS_PIX]` |  | Per rectified pixel and camera: the place in the camera's picture that it is taken from: index of the top left of the four pixels, then the weights of the right column and of the lower row in 1/VIS_LUT_ONE; VIS_LUT_NONE when the place is outside the picture |
| `axes` | `vis_mat_t` |  | Rectified camera axes in body axes: column j is axis j (from rectified to body axes) |
| `eye` | `vis_mat_t[HAL_VIS_EYES]` |  | From rectified to each camera's as-built axes |
| `pos` | `azos_f32[VIS_AXES]` | m | Left optical centre in body axes |
| `base` | `azos_f32` | m | Distance between the optical centres |
| `x0` | `azos_u16` |  | Rectangle (inclusive) inside which both rectified pictures are complete |
| `x1` | `azos_u16` |  | Rectangle (inclusive) inside which both rectified pictures are complete |
| `y0` | `azos_u16` |  | Rectangle (inclusive) inside which both rectified pictures are complete |
| `y1` | `azos_u16` |  | Rectangle (inclusive) inside which both rectified pictures are complete |
| `ok` | `azos_bool` |  | The table was built from two acceptable calibrations |

#### `apps/vision/include/vis_stereo.h`

**`vis_match_stats_t`**: What became of the pixels of the rows matched since vis_match_begin.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `tried` | `azos_u32` |  | Pixels inside the matching rectangle |
| `valid` | `azos_u32` |  | Pixels given a disparity |
| `flat` | `azos_u32` |  | Refused: not enough texture in the window |
| `edge` | `azos_u32` |  | Refused: near-horizontal edges outweigh the rest of the window |
| `noisy` | `azos_u32` |  | Refused: the best match is not good enough for its texture |
| `twofold` | `azos_u32` |  | Refused: another disparity matches nearly as well |
| `onesided` | `azos_u32` |  | Refused: the right picture's own best match is elsewhere |
| `limit` | `azos_u32` |  | Refused: the best match is at the end of the search range |

**`vis_match_t`**: State of the matcher for one pair of pictures.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `w` | `azos_u16` |  | Picture size, px |
| `h` | `azos_u16` |  | Picture size, px |
| `x0` | `azos_u16` |  | Rectangle (inclusive) inside which both pictures are complete |
| `x1` | `azos_u16` |  | Rectangle (inclusive) inside which both pictures are complete |
| `y0` | `azos_u16` |  | Rectangle (inclusive) inside which both pictures are complete |
| `y1` | `azos_u16` |  | Rectangle (inclusive) inside which both pictures are complete |
| `nd` | `azos_u16` |  | Disparities searched: 0 to nd - 1 |
| `y` | `azos_u16` |  | Next row to match |
| `col` | `azos_s16[VIS_ND_MAX][VIS_W]` |  | Per disparity and column: \|left - right\| summed over the window's rows |
| `cost` | `azos_s16[VIS_ND_MAX][VIS_W]` |  | Per disparity and column: the same summed over the window |
| `tcol` | `azos_s16[VIS_W]` |  | Per column: texture of the left picture summed over the window's rows |
| `tex` | `azos_s16[VIS_W]` |  | Per column: the same summed over the window |
| `zcol` | `azos_s16[VIS_W]` |  | Per column: edge-direction picture less VIS_PRE_CAP summed over the window's rows |
| `zs` | `azos_s16[VIS_W]` |  | Per column: the same summed over the window |
| `best` | `azos_s16[VIS_W]` |  | Smallest cost of the left pixel |
| `bd` | `azos_s16[VIS_W]` |  | Disparity of best |
| `stats` | `vis_match_stats_t` |  | Counts since vis_match_begin |

#### `hal/include/hal.h`

**`hal_geo_t`**: A WGS-84 position as two position codes of pi / 2^31 rad (9.3 mm of latitude): the 32-bit two's-complement code of the GNSS position labels (docs/icd/avionics-buses.md section 2). North and east positive; the longitude wraps at +-180 deg by itself.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `lat` | `azos_s32` |  | Latitude code |
| `lon` | `azos_s32` |  | Longitude code |

**`hal_wpt_t`**: One flight-management waypoint: scaled integers, as they are sent (route segments).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `pos` | `hal_geo_t` |  | Position, WGS-84 |
| `alt_cm` | `azos_s32` |  | Altitude above mean sea level, cm |
| `msa_cm` | `azos_s32` |  | Minimum safe altitude of the leg to this waypoint above mean sea level, cm; at the landing point the go-around terrain minimum (HLR-FCS-343); HAL_ROUTE_MSA_NONE when the loader declares none |
| `spd_cms` | `azos_u16` |  | Ground speed on the leg to this waypoint, cm/s |
| `type` | `azos_u8` |  | HAL_WPT_\* |
| `pad` | `azos_u8` |  | Alignment (zero): the waypoint is 20 bytes |

**`hal_route_t`**: A flight-management route as uploaded by the mission data loader.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `id` | `azos_u32` |  | Upload number; changes with every upload, 0 = none |
| `n` | `azos_u8` |  | Waypoints used |
| `pad` | `azos_u8[HAL_WORD_PAD_BYTES]` |  | Alignment (zero) |
| `ref` | `hal_geo_t` |  | Reference point: the centre of the frame of the route's obstacle list (the departure) |
| `ref_elev_cm` | `azos_s32` |  | Its elevation above mean sea level, cm: the departure aerodrome's, and the datum of the obstacle heights |
| `wpt` | `hal_wpt_t[HAL_ROUTE_MAX]` |  | Waypoints in flying order |
| `crc` | `azos_u32` |  | CRC-32 of the serialised fields (fcs_fms_route_crc) |

**`hal_obst_t`**: One obstacle: a vertical prism from bottom to top, in the frame of the reference point of the route it was uploaded with (north and east of it, m: the azimuthal-equidistant projection about it) and above that point's elevation (docs/icd/avionics-buses.md section 3, obstacle segments). A bottom above 0 leaves a gap under it (a bridge, an overhang or the roof of a tunnel).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `kind` | `azos_u8` |  | HAL_OBST_\* |
| `group` | `azos_u8` |  | Editor group (0 = none): the walls and roof of one channel share it. The flight software does not use it |
| `pad` | `azos_u8[HAL_OBST_PAD_BYTES]` |  | Alignment (zero): the obstacle is 32 bytes |
| `n` | `azos_f32` |  | Centre, m north and east of the route's reference point |
| `e` | `azos_f32` |  | Centre, m north and east of the route's reference point |
| `half_len` | `azos_f32` | m | Half length along the heading (cylinder: the radius) |
| `half_wid` | `azos_f32` | m | Half width across the heading (cylinder: equal to half_len, which alone sets the shape) |
| `hdg_deg` | `azos_f32` | deg | Heading of the length axis from true north (0 to below 360) |
| `bottom` | `azos_f32` | m | Bottom above the route's reference elevation |
| `top` | `azos_f32` | m | Top above the route's reference elevation (above the bottom) |

**`hal_obstacles_t`**: The obstacle list uploaded by the mission data loader with a route.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `id` | `azos_u32` |  | Upload number: that of the route it was uploaded with; 0 = none |
| `n` | `azos_u8` |  | Obstacles used (0: an empty list was uploaded) |
| `pad` | `azos_u8[HAL_WORD_PAD_BYTES]` |  | Alignment (zero) |
| `obst` | `hal_obst_t[HAL_OBST_MAX]` |  | Obstacles; unused entries zero |
| `crc` | `azos_u32` |  | CRC-32 of the serialised fields (obst_icd_crc, hal/drivers/obst_icd.h) |

**`hal_imu_t`**: Inertial measurement unit (body axes x forward, y right, z down).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `p` | `azos_f32` | rad/s | Angular rates |
| `q` | `azos_f32` | rad/s | Angular rates |
| `r` | `azos_f32` | rad/s | Angular rates |
| `ax` | `azos_f32` | m/s^2 | Specific force |
| `ay` | `azos_f32` | m/s^2 | Specific force |
| `az` | `azos_f32` | m/s^2 | Specific force |
| `temp` | `azos_f32` | deg C | Sensor temperature |
| `status` | `azos_u16` |  | HAL_IMU_ST_\* bits, 0 when healthy |
| `self_test` | `azos_u8` |  | Power-on self-test result, HAL_IMU_ST_NOT_RUN/PASS/FAIL |

**`hal_ahrs_t`**: Attitude and heading reference.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `phi` | `azos_f32` | rad | Roll, pitch, heading (heading 0..2 pi) |
| `theta` | `azos_f32` | rad | Roll, pitch, heading (heading 0..2 pi) |
| `psi` | `azos_f32` | rad | Roll, pitch, heading (heading 0..2 pi) |

**`hal_air_t`**: Air data: raw probe measurements of this lane (pitot-static, air temperature, probe heaters) and the air data computed from them by the flight computer.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `ias` | `azos_f32` | m/s | Computed (indicated) airspeed (unreliable below about 15 m/s) |
| `baro_alt` | `azos_f32` | m | Pressure altitude |
| `baro_rate` | `azos_f32` | m/s up | Pressure altitude rate |
| `p_total` | `azos_f32` |  | Raw: pitot (total) pressure, Pa |
| `p_static` | `azos_f32` |  | Raw: static pressure, Pa |
| `tat` | `azos_f32` | deg C | Raw: total air temperature probe |
| `pitot_heat_a` | `azos_f32` |  | Raw: pitot heater current, A |
| `tat_heat_a` | `azos_f32` |  | Raw: air temperature probe heater current, A |

**`hal_mag_t`**: Three-axis magnetometer (body axes x forward, y right, z down).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `bx` | `azos_f32` |  | Magnetic flux density, nT |
| `by` | `azos_f32` |  | Magnetic flux density, nT |
| `bz` | `azos_f32` |  | Magnetic flux density, nT |

**`hal_radalt_t`**: Radar altimeter.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `height` | `azos_f32` | m | Height above ground |

**`hal_gnss_t`**: Satellite navigation receiver.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `pos` | `hal_geo_t` |  | Position, WGS-84 (labels 110/120 and 111/121) |
| `alt` | `azos_f32` | m | Altitude above mean sea level |
| `vel_n` | `azos_f32` | m/s | Velocity along true north, east and down at the position |
| `vel_e` | `azos_f32` | m/s | Velocity along true north, east and down at the position |
| `vel_d` | `azos_f32` | m/s | Velocity along true north, east and down at the position |
| `mag_var` | `azos_f32` | rad | Magnetic variation at the position (east positive) |

**`hal_inceptors_t`**: Pilot inceptor position sensors.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `lon` | `azos_f32` | -1..1 | Cyclic, forward positive |
| `lat` | `azos_f32` | -1..1 | Cyclic, right positive |
| `coll` | `azos_f32` | 0..1 | Collective lever |
| `ped` | `azos_f32` | -1..1 | Pedals, right positive |

**`hal_rotor_t`**: Rotor speed sensor.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `nr` | `azos_f32` | percent of nominal | Main rotor speed |

**`hal_engine_sens_t`**: Engine sensors.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `n1` | `azos_f32` | percent | Gas-generator speed |
| `tot` | `azos_f32` | deg C | Turbine outlet temperature |
| `torque` | `azos_f32` | percent of maximum continuous | Output torque |
| `oil_press` | `azos_f32` | bar | Oil pressure |

**`hal_engine_mon_t`**: Engine monitoring sensors (power turbine, fuel feed and oil), one set per engine. Read by each lane for monitoring only; not exchanged on the cross-channel data link.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `n2` | `azos_f32` | percent of nominal | Power-turbine speed (100 % drives the rotor at 100 %) |
| `fuel_flow` | `azos_f32` | kg/h | Fuel mass flow to the engine (flowmeter) |
| `fuel_press` | `azos_f32` | bar gauge | Fuel pressure at the engine inlet, downstream of the filter |
| `oil_temp` | `azos_f32` | deg C | Engine oil temperature |
| `chip` | `azos_bool` |  | Engine magnetic chip detector bridged by debris |
| `filter_bypass` | `azos_bool` |  | Fuel filter impending-bypass switch (differential pressure high) |
| `fuel_rev` | `azos_bool` |  | Transfer valve of the fuel metering unit on its reversion governor (position switch) |

**`hal_drivetrain_t`**: Transmission sensors: gearbox oil systems, chip detectors, torque and vibration.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `mgb_oil_press` | `azos_f32` | bar gauge | Main gearbox oil pressure |
| `mgb_oil_temp` | `azos_f32` | deg C | Main gearbox oil temperature |
| `tgb_oil_temp` | `azos_f32` | deg C | Tail gearbox oil temperature |
| `mgb_torque` | `azos_f32` | percent of the twin-engine limit | Main gearbox input torque |
| `vib_1r` | `azos_f32` |  | Main rotor once-per-revolution vibration (cabin vertical), in/s |
| `vib_nr` | `azos_f32` |  | Main rotor blade-passage (4 per revolution) vibration, in/s |
| `vib_tr_shaft` | `azos_f32` |  | Tail drive shaft hanger-bearing vibration, in/s |
| `tr_speed` | `azos_f32` |  | Tail gearbox output speed, percent of its speed at 100 % rotor speed |
| `mgb_chip` | `azos_bool` |  | Main gearbox chip detector bridged |
| `tgb_chip` | `azos_bool` |  | Tail gearbox chip detector bridged |

**`hal_fuel_t`**: Fuel system sensors.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `qty` | `azos_f32[HAL_FUEL_TANKS]` | kg | Fuel mass per tank (HAL_TANK_\*), capacitance probes |
| `low_level` | `azos_bool[HAL_ENGINES]` |  | Supply-tank low-level switch: fuel below the switch |
| `boost_press` | `azos_bool[HAL_ENGINES]` |  | Supply-tank boost pump pressure switch: pump delivering |
| `xfer_press` | `azos_bool[HAL_ENGINES]` |  | Transfer pump pressure switch: pump delivering |

**`hal_mce_cmd_t`**: Command from this lane to its channel of one actuator's MCE, sent every FCC frame (160 Hz) as the actuator-bus servo command frame (CAN-A, docs/icd/avionics-buses.md, encoded and decoded by hal/drivers/mce_icd.c on both sides). Freshness and integrity are the frame's end-to-end protection (alive counter and CRC-8 over the data ID); the MCE accepts a command only when that check passes and \|pos\| &lt;= BP_MCE_CMD_RANGE.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `pos` | `azos_f32` |  | Ram position demand, normalised -1..1 (force-fight equalisation included) |
| `engage` | `azos_u8` |  | 1: engage this channel (needs the lane's engage discrete closed too) |
| `reset` | `azos_u8` |  | 1: clear the channel's latched faults and repeat its self-test |

**`hal_mce_status_t`**: Status of this lane's channel of one actuator's MCE, decoded by the HAL from the channel's two status frames (CAN-A, 160 Hz each, docs/icd/avionics-buses.md, mce_icd.c). seq counts the status 2 frames accepted (state, BIT, discretes, link); rejects counts the status frames rejected by the end-to-end check in a row.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `seq` | `azos_u16` |  | Status 2 frames accepted since start (+1 each; 0: none yet) |
| `state` | `azos_u8` |  | HAL_MCE_ST_\* |
| `disc` | `azos_u8` |  | HAL_MCE_DISC_\* discretes |
| `xalive` | `azos_u8` |  | Bit k: channel k of this actuator is heard on the intra-actuator link |
| `rejects` | `azos_u8` |  | Status frames rejected by the end-to-end check in a row (saturating) |
| `bit` | `azos_u32` |  | HAL_MCE_BIT_\* built-in-test word |
| `pos` | `azos_f32` |  | Ram position from this channel's LVDT, normalised -1..1 (status 1) |
| `cmd` | `azos_f32` | -1..1 | Position command the channel received (status 1) |
| `current` | `azos_f32` |  | Coil (DDV) or q-axis winding (EMA) current, A (status 1) |

**`hal_act_fb_t`**: Actuator and hydraulic feedback.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `pos` | `azos_f32[HAL_ACTS]` | -1..1 | Servo position (LVDT) |
| `wrap` | `azos_f32[HAL_ACTS]` | -1..1 | This lane's servo drive read back |
| `hyd` | `azos_f32[HAL_HYD]` | bar | Hydraulic pressure |
| `engaged` | `azos_bool` |  | This lane's servo engage relay closed (read back) |
| `mce` | `hal_mce_status_t[HAL_ACTS]` |  | Latest status of this lane's MCE channel of each actuator |

**`hal_power_t`**: Electrical power monitor of the lane: the voltage at the input of its own power supply.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `bus_volts` | `azos_f32` | V | Lane power input (the bus that feeds this lane) |

**`hal_elec_t`**: Aircraft electrical power system as its monitor reports it (electrical voltage, current, battery charge and status messages on CAN-B, docs/icd/avionics-buses.md). Read by each lane for monitoring and crew alerting only; not exchanged on the cross-channel data link.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `bus_volts` | `azos_f32[HAL_ELEC_BUS_COUNT]` | V | Bus voltages (HAL_ELEC_BUS\*) |
| `gen_amps` | `azos_f32[HAL_ENGINES]` |  | Generator load currents, A |
| `bat_amps` | `azos_f32` |  | Battery current, A (positive: discharging) |
| `bat_volts` | `azos_f32` | V | Battery bus voltage |
| `bat_soc` | `azos_f32` | percent | Battery state of charge |
| `status` | `azos_u16` |  | HAL_ELEC_ST_\* bits |

**`hal_cockpit_t`**: Cockpit discretes and autopilot panel.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `wow` | `azos_bool` |  | Weight on wheels (this lane's switch) |
| `eng_switch` | `azos_u8[HAL_ENGINES]` |  | HAL_ENG_SW_\* per engine |
| `maint_switch` | `azos_bool` |  | Ground maintenance switch |
| `rotor_brake` | `azos_bool` |  | Rotor brake lever away from released |
| `direct_law` | `azos_bool` |  | Pilot-selected direct law |
| `buttons` | `azos_u32` |  | HAL_BTN_\* pressed since the last read |
| `sel_hdg` | `azos_f32` | rad | Selected heading |
| `sel_alt` | `azos_f32` | m | Selected altitude |
| `sel_spd` | `azos_f32` | m/s | Selected ground speed |
| `wp` | `hal_geo_t` |  | Selected waypoint, WGS-84 |

**`hal_act_cmd_t`**: Servo commands of this lane.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `pos` | `azos_f32[HAL_ACTS]` | -1..1 | Commanded servo position |
| `engage` | `azos_bool` |  | Close this lane's servo engage relay (engage discrete to its MCE channels) |
| `aux_pump` | `azos_bool` |  | Run the electric hydraulic pump (ground only) |
| `mce` | `hal_mce_cmd_t[HAL_ACTS]` |  | Actuator-bus command to this lane's MCE channel of each actuator |

**`hal_engine_cmd_t`**: Engine commands of this lane.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `wf` | `azos_f32[HAL_ENGINES]` | 0..1 of maximum | Fuel flow demand |
| `starter` | `azos_bool[HAL_ENGINES]` |  | Starter motor |
| `ignition` | `azos_bool[HAL_ENGINES]` |  | Igniters |
| `fuel_valve` | `azos_bool[HAL_ENGINES]` |  | Fuel shut-off valve open |

**`hal_ecu_sup_t`**: Supervision of the engine control units by this lane (docs/icd/engine-bus.md section 1.2): the same for both engines.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `valid` | `azos_bool` |  | The lane's inputs are valid |
| `on_ground` | `azos_bool` |  | On ground |
| `idle_req` | `azos_bool` |  | Idle request (a switch at FLY taken as IDLE) |
| `inhibit_start` | `azos_bool` |  | Start inhibit |
| `coll` | `azos_f32` | 0..1 | Collective output |
| `nr_ref` | `azos_f32` | % | NR reference |
| `oei_train` | `azos_u8` |  | OEI training: 0 none, 1 engine 1, 2 engine 2 |

**`hal_ecu_status_t`**: Status of one engine control unit channel as this lane receives it (docs/icd/engine-bus.md section 1.2).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `control` | `azos_bool` |  | The channel is in control |
| `healthy` | `azos_bool` |  | The channel is healthy |
| `autonomous` | `azos_bool` |  | The channel governs alone (no lane heard) |
| `limiting` | `azos_bool` |  | A topping limit acts |
| `failed` | `azos_bool` |  | Engine failure latched (state word) |
| `rev_pass` | `azos_bool` |  | The reversion test has passed since power-up |
| `rev_fail` | `azos_bool` |  | The reversion test failed |
| `rev` | `azos_bool` |  | The transfer valve reports the reversion to this channel |
| `rev_test` | `azos_bool` |  | The reversion test runs |
| `state` | `azos_u8` |  | Engine state (fcs_eng_state_t order) |
| `abort_reason` | `azos_u8` |  | Last start abort reason |
| `relights` | `azos_u8` |  | Relight attempts (saturating at 15) |
| `state_word` | `azos_u16` |  | State word of status 1 |
| `faults` | `azos_u16` |  | Fault word of status 2 |
| `info` | `azos_u16` |  | Information word of status 2 |
| `wf` | `azos_f32` | 0..1 | Fuel demand |
| `nr_ref` | `azos_f32` | % | N2 reference in use |
| `tq_margin` | `azos_f32` | % | Torque margin to the limit in use |

**`hal_annunc_t`**: Crew annunciator outputs: master lamps and aural alert generator.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `master_warning` | `azos_bool` |  | MASTER WARNING lamp (flashing red) |
| `master_caution` | `azos_bool` |  | MASTER CAUTION lamp (amber) |
| `aural` | `azos_u8` |  | Aural alert to sound: crew-alert message number + 1, 0 for none |

**`hal_inceptor_cue_t`**: Tactile cues for active (force-feel) inceptors. Lever positions use the collective lever scale 0..1 of hal_inceptors_t.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `coll_stop` | `azos_f32` | 0..1 | Lever position of the power-limit soft stop (1: no stop) |
| `coll_detent` | `azos_f32` | 0..1; negative: no detent | Lever position of the detent |
| `shaker` | `azos_f32` | 0..1 | Cyclic and pedal shaker level |
| `shaker_src` | `azos_u8` |  | HAL_CUE_SRC_\* bits of the conditions driving the shaker |
| `stop_src` | `azos_u8` |  | HAL_CUE_STOP_\* limit that places the soft stop |
| `oei` | `azos_bool` |  | The soft stop is at the one-engine-inoperative limits |
| `valid` | `azos_bool` |  | Cues computed from valid data; false: inceptor feel at rest |

**`hal_ops_t`**: Operations a platform provides. Each returns HAL_OK when the data are valid.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `lane_id` | `azos_u8 (*)(void *ctx)` | 0..2 | Lane strapping |
| `imu_read` | `hal_status_t (*)(void *ctx, hal_imu_t *out)` |  | Read the IMU |
| `ahrs_read` | `hal_status_t (*)(void *ctx, hal_ahrs_t *out)` |  | Read the AHRS |
| `air_read` | `hal_status_t (*)(void *ctx, hal_air_t *out)` |  | Read air data |
| `radalt_read` | `hal_status_t (*)(void *ctx, hal_radalt_t *out)` |  | Read the radar altimeter |
| `gnss_read` | `hal_status_t (*)(void *ctx, hal_gnss_t *out)` |  | Read the GNSS receiver |
| `inceptors_read` | `hal_status_t (*)(void *ctx, hal_inceptors_t *out)` |  | Read the inceptors |
| `rotor_read` | `hal_status_t (*)(void *ctx, hal_rotor_t *out)` |  | Read rotor speed |
| `engine_read` | `hal_status_t (*)(void *ctx, azos_u8 eng, hal_engine_sens_t *out)` |  | Read an engine |
| `act_fb_read` | `hal_status_t (*)(void *ctx, hal_act_fb_t *out)` |  | Read actuator feedback |
| `power_read` | `hal_status_t (*)(void *ctx, hal_power_t *out)` |  | Read the power bus |
| `cockpit_read` | `hal_status_t (*)(void *ctx, hal_cockpit_t *out)` |  | Read cockpit discretes |
| `act_write` | `hal_status_t (*)(void *ctx, const hal_act_cmd_t *cmd)` |  | Drive the servos |
| `engine_write` | `hal_status_t (*)(void *ctx, const hal_engine_cmd_t *cmd)` |  | Drive the engines |
| `ccdl_send` | `hal_status_t (*)(void *ctx, azos_u8 ch, const void *msg, azos_u16 len)` |  | Broadcast on the CCDL |
| `ccdl_recv` | `hal_status_t (*)(void *ctx, azos_u8 from, azos_u8 ch, void *buf, azos_u16 size, azos_u16 *len)` |  | Latest CCDL message from a lane |
| `bus_send` | `hal_status_t (*)(void *ctx, const void *msg, azos_u16 len)` |  | Send on the display data bus |
| `maint_recv` | `azos_u16 (*)(void *ctx, void *buf, azos_u16 size)` |  | Maintenance port input; bytes read |
| `maint_send` | `hal_status_t (*)(void *ctx, const void *msg, azos_u16 len)` |  | Maintenance port output |
| `nvm_read` | `hal_status_t (*)(void *ctx, azos_u32 addr, void *buf, azos_u32 len)` |  | Read NVM |
| `nvm_write` | `hal_status_t (*)(void *ctx, azos_u32 addr, const void *buf, azos_u32 len)` |  | Write NVM |
| `bit_ram` | `hal_status_t (*)(void *ctx)` |  | RAM test of the test region |
| `bit_rom` | `hal_status_t (*)(void *ctx, azos_u32 *computed, azos_u32 *expected)` |  | Program CRC |
| `bit_wdg` | `hal_status_t (*)(void *ctx)` |  | Watchdog circuit test |
| `bit_io` | `hal_status_t (*)(void *ctx)` |  | Analog and discrete wrap-around test |
| `annunc_write` | `hal_status_t (*)(void *ctx, const hal_annunc_t *a)` |  | Drive the crew annunciators (master lamps and aural alert generator) |
| `engine_mon_read` | `hal_status_t (*)(void *ctx, azos_u8 eng, hal_engine_mon_t *out)` |  | Read an engine's monitoring sensors (N2, fuel flow and pressure, oil temperature, chip) |
| `drivetrain_read` | `hal_status_t (*)(void *ctx, hal_drivetrain_t *out)` |  | Read the transmission sensors |
| `fuel_read` | `hal_status_t (*)(void *ctx, hal_fuel_t *out)` |  | Read the fuel system sensors |
| `inceptor_cue_write` | `hal_status_t (*)(void *ctx, const hal_inceptor_cue_t *cue)` |  | Drive the active-inceptor tactile cues (collective soft stop and detent, shaker) |
| `mag_read` | `hal_status_t (*)(void *ctx, hal_mag_t *out)` |  | Read the magnetometer (may be NULL on a platform without one) |
| `route_read` | `hal_status_t (*)(void *ctx, hal_route_t *out)` |  | Latest flight-management route from the mission data loader (HAL_E_INVALID: none) |
| `obstacles_read` | `hal_status_t (*)(void *ctx, hal_obstacles_t *out)` |  | Latest obstacle list from the mission data loader, checked (HAL_E_INVALID: none uploaded, or the last upload was refused) |
| `elec_read` | `hal_status_t (*)(void *ctx, hal_elec_t *out)` |  | Read the aircraft's electrical power system (may be NULL on a platform without a monitor) |
| `vis_recv` | `hal_status_t (*)(void *ctx, azos_u8 *buf, azos_u16 size, azos_u16 *len, azos_u32 *count, azos_u32 *refused)` |  | Latest sensed-obstacle report received from the vision computer (may be NULL on a platform without its link): the information field of the last good frame of its RS-422 link (avionics-buses.md section 12) and the number of such frames since start (HAL_E_INVALID: none yet); and the number of frame ends of that link refused since start (a wrong frame check, an abort, another address, control or channel, too long): a line that carries only those is a unit that talks, not a silent one |
| `ecu_write` | `hal_status_t (*)(void *ctx, const hal_ecu_sup_t *sup)` |  | Send the supervision of both engine control units on the lane's engine bus (may be NULL on a platform without one) |
| `ecu_read` | `hal_status_t (*)(void *ctx, azos_u8 eng, azos_u8 ch, hal_ecu_status_t *out)` |  | Status of one engine control unit channel (eng 0..1, ch 0 A, 1 B; may be NULL): HAL_E_INVALID when status 1 or status 2 is not fresh or not valid |

**`hal_t`**: A HAL instance: operations and their context.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `ops` | `const hal_ops_t *` |  | Operations |
| `ctx` | `void *` |  | Platform context |

#### `hal/include/hal_vis_report.h`

**`hal_vis_obst_t`**: One sensed obstacle: a box standing on the ground, as the vision computer measured it in the pictures given by hal_vis_report_t::seq.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `id` | `azos_u8` |  | Identity kept from picture to picture, 1 to 255 |
| `conf` | `azos_u8` | percent | Confidence: mean evidence of its map cells |
| `flags` | `azos_u8` |  | HAL_VIS_OF_\* bits |
| `age` | `azos_u8` |  | Pictures it has been reported in, this one included (saturates at 255) |
| `pos` | `hal_geo_t` |  | Centre of its footprint, WGS-84 |
| `half_len` | `azos_f32` | m | Half length along hdg_deg |
| `half_wid` | `azos_f32` | m | Half width across hdg_deg |
| `hdg_deg` | `azos_f32` |  | Direction of the length axis from true north, deg, 0 to below 180 |
| `top` | `azos_f32` | m | Top above mean sea level |

**`hal_vis_report_t`**: The sensed-obstacle report.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `version` | `azos_u8` |  | Layout version, HAL_VIS_RPT_VERSION |
| `status` | `azos_u8` |  | HAL_VIS_ST_\* bits |
| `n` | `azos_u8` |  | Obstacles used, 0 to HAL_VIS_OBST_MAX |
| `pad` | `azos_u8` |  | Alignment (zero, not sent) |
| `count` | `azos_u32` |  | Message counter: one more in every message (wraps) |
| `seq` | `azos_u32` |  | Frame counter of the camera pair of the pictures the obstacles come from (0: none yet) |
| `t_ms` | `azos_u32` | ms | Exposure of those pictures on the vision computer's clock (wraps) |
| `age_ms` | `azos_u16` | ms | From that exposure to the sending of this message (saturates) |
| `pad2` | `azos_u16` |  | Alignment (zero, not sent) |
| `obst` | `hal_vis_obst_t[HAL_VIS_OBST_MAX]` |  | Obstacles, nearest first; unused entries zero |
| `crc` | `azos_u32` |  | CRC-32 of the serialised fields (vis_icd_crc) |

#### `hal/include/hal_vision.h`

**`hal_vis_calib_t`**: Calibration of one camera, from the calibration memory of the camera pair: the pinhole model with Brown-Conrady distortion and the place of the camera on the aircraft.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `width` | `azos_u16` |  | Picture size, px |
| `height` | `azos_u16` |  | Picture size, px |
| `fx` | `azos_f32` |  | Focal lengths, px |
| `fy` | `azos_f32` |  | Focal lengths, px |
| `cx` | `azos_f32` |  | Principal point, px |
| `cy` | `azos_f32` |  | Principal point, px |
| `k1` | `azos_f32` |  | Radial distortion |
| `k2` | `azos_f32` |  | Radial distortion |
| `p1` | `azos_f32` |  | Tangential distortion |
| `p2` | `azos_f32` |  | Tangential distortion |
| `pos` | `azos_f32[HAL_VIS_AXES]` | m | Optical centre in body axes from the aircraft reference point |
| `rot` | `azos_f32[HAL_VIS_AXES]` | rad | Rotation vector from the nominal to the as-built camera axes |
| `tilt` | `azos_f32` | rad | Nominal optical axis below the body x axis |

**`hal_vis_frame_t`**: One picture of a camera, as the frame grabber holds it.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `px` | `const azos_u8 *` |  | width x height pixels, row by row from the top; valid until the next frame_read of this camera. NULL when there is no picture |
| `seq` | `azos_u32` |  | Frame counter of the camera pair; the two pictures of one exposure carry the same number |
| `t_us` | `azos_u64` | us | Time of the exposure on the vision computer's own clock (the frame grabber latches it at the exposure strobe) |
| `exp_ms` | `azos_f32` | ms | Exposure time |
| `gain` | `azos_f32` |  | Sensor gain |

**`hal_vis_lid_cal_t`**: Calibration record of the obstacle lidar (docs/design/night-sensing.md section 4).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `cols` | `azos_u16` |  | Beams across and down |
| `rows` | `azos_u16` |  | Beams across and down |
| `step` | `azos_f32` | rad | Angle between two beams, also a beam's width |
| `pos` | `azos_f32[HAL_VIS_AXES]` | m | Optical centre in body axes from the aircraft reference point |
| `rot` | `azos_f32[HAL_VIS_AXES]` | rad | Rotation vector from the nominal to the as-built lidar axes |
| `tilt` | `azos_f32` | rad | Nominal boresight below the body x axis |
| `r0` | `azos_f32` | m | Range at which a surface of reflectance rho_ref filling a beam square to it gives the detection threshold, at night in clear air |
| `rho_ref` | `azos_f32` |  | That reference reflectance |
| `bg_k` | `azos_f32` |  | Rise of the threshold in full daylight (background 1) |

**`hal_vis_echo_t`**: One echo of a lidar beam.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `range` | `azos_u16` |  | Range in HAL_VIS_LID_LSB_M (0: no echo) |
| `amp` | `azos_u8` |  | Strength above the threshold, HAL_VIS_LID_AMP_PER_DB codes per dB (HAL_VIS_LID_AMP_SAT: saturated) |
| `spare` | `azos_u8` |  | 0 |

**`hal_vis_beam_t`**: The echoes of one beam: the first (nearest) and the last (farthest); the same echo twice when there was only one, both empty when there was none.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `first` | `hal_vis_echo_t` |  | Nearest echo |
| `last` | `hal_vis_echo_t` |  | Farthest echo |

**`hal_vis_scan_t`**: One scan of the obstacle lidar. The lidar takes a scan at every frame sync of the cameras and gives every point at the sync's time, its own motion during the scan taken out.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `beam` | `const hal_vis_beam_t *` |  | cols x rows beams, row by row from the top; valid until the next lidar_read. NULL when there is no scan |
| `seq` | `azos_u32` |  | Scan counter of the lidar |
| `t_us` | `azos_u64` | us | Time of the frame sync it belongs to, on the vision computer's own clock (latched as the cameras' exposure is) |
| `sigma` | `azos_f32` |  | Extinction of the air at the lidar's wavelength, as the lidar measures it from its own near-range return, 1/m |
| `bg` | `azos_f32` |  | Background light the receiver measures (1: a clear noon, 0: night) |
| `bit` | `azos_u8` |  | The lidar's own continuous built-in test: 0 passed, else a failure |

**`hal_vis_nav_t`**: Navigation data of one source, each value as its ARINC 429 word last carried it.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `phi` | `azos_f32` | rad | Roll, pitch and true heading (0..2 pi) |
| `theta` | `azos_f32` | rad | Roll, pitch and true heading (0..2 pi) |
| `psi` | `azos_f32` | rad | Roll, pitch and true heading (0..2 pi) |
| `pos` | `hal_geo_t` |  | Position, WGS-84 |
| `alt` | `azos_f32` | m | Altitude above mean sea level |
| `vel_n` | `azos_f32` | m/s | Velocity north, east and down |
| `vel_e` | `azos_f32` | m/s | Velocity north, east and down |
| `vel_d` | `azos_f32` | m/s | Velocity north, east and down |
| `height` | `azos_f32` | m | Radio height above the ground |
| `valid` | `azos_u8` |  | HAL_VIS_NAV_\* bits |

**`hal_vis_ops_t`**: HAL operations of the vision computer. Every operation takes the platform context.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `calib_read` | `hal_status_t (*)(void *ctx, azos_u8 eye, hal_vis_calib_t *out)` |  | Read the calibration of a camera. HAL_E_INVALID when the memory's check fails |
| `frame_read` | `hal_status_t (*)(void *ctx, azos_u8 eye, hal_vis_frame_t *out)` |  | Give the newest complete picture of a camera. HAL_E_INVALID when the camera sends none |
| `nav_read` | `hal_status_t (*)(void *ctx, azos_u8 src, hal_vis_nav_t *out)` |  | Read the navigation data of a source; valid tells which parts are fresh |
| `lid_calib_read` | `hal_status_t (*)(void *ctx, hal_vis_lid_cal_t *out)` |  | Read the calibration record of the obstacle lidar. HAL_E_INVALID when its check fails |
| `lid_read` | `hal_status_t (*)(void *ctx, hal_vis_scan_t *out)` |  | Give the newest complete scan of the obstacle lidar. HAL_E_INVALID when it sends none |
| `link_send` | `hal_status_t (*)(void *ctx, azos_u8 lane, const azos_u8 *bytes, azos_u16 len)` |  | Send one report to a lane: the driver frames the bytes (HDLC, address HAL_VIS_LINK_ADDR, channel HAL_VIS_LINK_CH, CRC-32 FCS: avionics-buses.md section 12) and queues the frame for the RS-422 transmitter. HAL_E_HW when the transmitter cannot take it |

**`hal_vis_t`**: A vision HAL instance: operations and their context.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `ops` | `const hal_vis_ops_t *` |  | Operations |
| `ctx` | `void *` |  | Platform context |

#### `kernel/include/azos/azos.h`

**`azos_hm_rule_t`**: Health-monitor policy for one error class.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `action` | `azos_action_t` |  | Action once the threshold is reached |
| `threshold` | `azos_u8` |  | Occurrences before the action applies; earlier ones are logged |

**`azos_partition_cfg_t`**: Static configuration of a partition.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `name` | `const azos_char *` |  | Name for logs and telemetry |
| `dal` | `azos_char` |  | Design assurance level, 'A' to 'E' |
| `window_mask` | `azos_u16` |  | Bit t: tick t of every minor frame is this partition's |
| `init` | `azos_partition_init_fn` |  | Initialisation hook, may be NULL |
| `arg` | `void *` |  | Argument of the hook |
| `hm` | `const azos_hm_rule_t *` |  | AZOS_ERR_COUNT rules, or NULL for the module rules |

**`azos_process_cfg_t`**: Static configuration of a time-triggered process (one schedule-table entry).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `name` | `const azos_char *` |  | Name for logs and telemetry |
| `partition` | `azos_u8` |  | Owning partition index |
| `entry` | `azos_process_fn` |  | Entry point |
| `arg` | `void *` |  | Argument of the entry point |
| `minor_mask` | `azos_u16` |  | Bit m set: released in minor frame m |
| `tick` | `azos_u8` |  | Tick of the minor frame at which it is released |
| `major_period` | `azos_u8` |  | Released every major_period major frames (1 = every one) |
| `major_phase` | `azos_u8` |  | Major frame, modulo the period, in which it is released |
| `budget_us` | `azos_u32` |  | Execution-time budget per release |
| `critical` | `azos_bool` |  | Must complete every release for the watchdog to be serviced |
| `stack_bytes` | `azos_u32` |  | Stack budget per release in bytes; 0: measured, not checked |

**`azos_slack_cfg_t`**: Static configuration of a slack (background) process.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `name` | `const azos_char *` |  | Name for logs and telemetry |
| `partition` | `azos_u8` |  | Owning partition index |
| `step` | `azos_slack_fn` |  | One bounded step of work |
| `arg` | `void *` |  | Argument of the step function |

**`azos_port_cfg_t`**: Static configuration of a communication port.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `name` | `const azos_char *` |  | Name for logs |
| `kind` | `azos_port_kind_t` |  | Sampling or queuing |
| `src_partition` | `azos_u8` |  | Only partition allowed to write |
| `dst_partition` | `azos_u8` |  | Only partition allowed to read |
| `msg_size` | `azos_u16` |  | Largest message in bytes |
| `depth` | `azos_u16` |  | Queuing: messages held. Sampling: ignored |
| `refresh_us` | `azos_u32` |  | Sampling: age after which a message is stale |

**`azos_schedule_cfg_t`**: Static configuration of a module schedule (ARINC 653 Part 2). A schedule selects the schedule-table entries and slack processes that run and the tick windows of the partitions.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `name` | `const azos_char *` |  | Name for logs and telemetry |
| `processes` | `azos_u64` |  | Bit i (AZOS_PROC_BIT): schedule-table entry i is released |
| `slack` | `azos_u16` |  | Bit s: slack process s runs |
| `windows` | `const azos_u16 *` |  | n_partitions window masks, or NULL for the partition table's |
| `warm_start` | `azos_u16` |  | Bit p: partition p is warm-started when this schedule starts |

**`azos_region_cfg_t`**: Static configuration of a memory region owned by a partition.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `name` | `const azos_char *` |  | Name for logs |
| `base` | `void *` |  | First byte |
| `size` | `azos_u32` |  | Length in bytes |
| `owner` | `azos_u8` |  | Partition with read and write access |
| `readers` | `azos_u16` |  | Bit p: partition p may also read the region |

**`azos_config_t`**: Complete static configuration of an AZOS instance.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `partitions` | `const azos_partition_cfg_t *` |  | Partition table |
| `n_partitions` | `azos_u8` |  | Entries in the partition table |
| `processes` | `const azos_process_cfg_t *` |  | Schedule table, in release order |
| `n_processes` | `azos_u8` |  | Entries in the schedule table |
| `slack` | `const azos_slack_cfg_t *` |  | Slack process table, may be NULL |
| `n_slack` | `azos_u8` |  | Entries in the slack table |
| `ports` | `const azos_port_cfg_t *` |  | Port table, may be NULL |
| `n_ports` | `azos_u8` |  | Entries in the port table |
| `module_hm` | `const azos_hm_rule_t *` |  | AZOS_ERR_COUNT rules for the module |
| `hm_callback` | `azos_hm_callback_fn` |  | Application notification, may be NULL |
| `hm_arg` | `void *` |  | Argument of the notification |
| `format` | `azos_u16` |  | Must equal AZOS_CONFIG_FORMAT |
| `ident` | `const azos_char *` |  | Configuration part number, may be NULL |
| `schedules` | `const azos_schedule_cfg_t *` |  | Schedules, NULL: one implicit |
| `n_schedules` | `azos_u8` |  | Entries in the schedule list |
| `initial_schedule` | `azos_u8` |  | Schedule active at start |
| `schedule_authority` | `azos_u16` |  | Bit p: p may change schedule |
| `regions` | `const azos_region_cfg_t *` |  | Memory region table, may be NULL |
| `n_regions` | `azos_u8` |  | Entries in the region table |
| `cbit` | `azos_u8` |  | AZOS_CBIT_MASK_\* tests run in slack time |
| `module_id` | `azos_u8` |  | Lane (module) number, 0 to AZOS_MAX_MODULE_ID |
| `faults` | `const azos_fault_def_t *` |  | Application fault catalogue, may be NULL |
| `n_faults` | `azos_u16` |  | Entries in the application catalogue |
| `fault_authority` | `azos_u16` |  | Bit p: partition p may clear or erase faults |

**`azos_port_t`**: Processor port: the only hardware AZOS uses. The services after ctx are optional (NULL when the processor has no such hardware or the port does not model it).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `exec_clock_us` | `azos_u32 (*)(void *ctx)` | us | Execution-time clock (wraps) |
| `wdg_kick` | `void (*)(void *ctx)` |  | Service the hardware watchdog |
| `module_reset` | `void (*)(void *ctx, azos_error_t cause)` |  | Request a module reset |
| `crit_enter` | `azos_u32 (*)(void *ctx)` |  | Disable interrupts, return key |
| `crit_exit` | `void (*)(void *ctx, azos_u32 key)` |  | Restore interrupts |
| `ctx` | `void *` |  | Port context |
| `mpu_switch` | `void (*)(void *ctx, azos_u8 partition, const azos_region_cfg_t *regions, azos_u8 n_regions)` |  | Program the memory protection unit for a partition (AZOS_NO_PARTITION: supervisor) |
| `stack_paint` | `void (*)(void *ctx, azos_u32 bytes)` |  | Prepare a stack measurement of up to bytes bytes (0: the port's default window) |
| `stack_used` | `azos_u32 (*)(void *ctx)` |  | Stack bytes used since paint |
| `image` | `azos_bool (*)(void *ctx, const void **base, azos_u32 *len)` |  | Give the code image to check: first byte and length. False when unknown |
| `ram_read` | `azos_u32 (*)(void *ctx, const void *addr)` |  | RAM test read of one word |
| `ram_write` | `void (*)(void *ctx, void *addr, azos_u32 value)` |  | RAM test write of one word |
| `nvm_read` | `azos_bool (*)(void *ctx, azos_u32 offset, void *data, azos_u32 len)` |  | Read bytes of the non-volatile memory given to the fault log. False on failure |
| `nvm_write` | `azos_bool (*)(void *ctx, azos_u32 offset, const void *data, azos_u32 len)` |  | Write bytes of the non-volatile memory given to the fault log. False on failure |
| `nvm_bytes` | `azos_u32` |  | Bytes of that memory (0: none) |
| `ref_clock_us` | `azos_u64 (*)(void *ctx)` | us | Reference clock independent of the tick |
| `wdg_age_us` | `azos_u32 (*)(void *ctx)` |  | Time since the last service |
| `trap_count` | `azos_u32 (*)(void *ctx)` |  | Unexpected traps taken since power-up |
| `tick_age_us` | `azos_u32 (*)(void *ctx)` |  | Real time since the present tick was released (the tick timer's count), us; NULL: the frame deadline is not monitored |
| `deadline_us` | `azos_u32` | us | Frame deadline: largest tick age at the end of a tick's work (0: AZOS_TICK_US) |

**`azos_process_stats_t`**: Run-time statistics of a process.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `releases` | `azos_u32` |  | Completed releases |
| `overruns` | `azos_u32` |  | Releases that exceeded the budget |
| `last_us` | `azos_u32` |  | Execution time of the last release |
| `max_us` | `azos_u32` |  | Largest execution time |
| `done_in_major` | `azos_u16` |  | Releases completed in the current major frame |
| `expected` | `azos_u16` |  | Releases due in the current major frame |
| `missed` | `azos_u32` |  | Major frames in which a release was missed |
| `enabled` | `azos_bool` |  | Released by the schedule |
| `min_us` | `azos_u32` |  | Smallest execution time (0 before the first release) |
| `total_us` | `azos_u64` |  | Sum of execution times; average = total_us / releases |
| `stack_last` | `azos_u32` |  | Stack bytes used by the last release (0: not measured) |
| `stack_max` | `azos_u32` |  | Largest stack use of a release (high-water mark) |

**`azos_partition_state_t`**: Run-time state of a partition.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `mode` | `azos_part_mode_t` |  | Operating mode |
| `err_count` | `azos_u8[AZOS_ERR_COUNT]` |  | Errors since the last start, saturating |
| `restarts` | `azos_u32` |  | Warm starts |
| `restart_pending` | `azos_bool` |  | Warm start at the end of the tick |
| `busy_us` | `azos_u32` |  | Processor time used in this major frame |
| `cpu_pct10` | `azos_u32` |  | Share of the last major frame, 0.1 % |
| `cpu_max_pct10` | `azos_u32` |  | Largest share of a major frame, 0.1 % |

**`azos_schedule_status_t`**: Module schedule status (ARINC 653 GET_MODULE_SCHEDULE_STATUS).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `current` | `azos_u8` |  | Active schedule |
| `next` | `azos_u8` |  | Schedule from the next major frame on (current if none) |
| `count` | `azos_u8` |  | Schedules configured (an implicit schedule counts as one) |
| `switches` | `azos_u32` |  | Schedule changes since start |
| `last_switch_major` | `azos_u32` |  | Major frame in which the last change took effect |

**`azos_cbit_result_t`**: Result of one CBIT test (one row of the CBIT results table).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `period_ticks` | `azos_u16` |  | Shortest interval between two steps, ticks |
| `verdict` | `azos_u8` |  | azos_cbit_verdict_t |
| `last_run_us` | `azos_u64` |  | AZOS time of the last step |
| `runs` | `azos_u32` |  | Steps run |
| `fails` | `azos_u32` |  | Failures detected |
| `cycles` | `azos_u32` |  | Full-coverage cycles completed |
| `cycle_us` | `azos_u32` | us | AZOS time taken by the last full-coverage cycle |
| `coverage` | `azos_u32` |  | Bytes (RAM, code, configuration) or checks of one cycle |
| `last_detail` | `azos_s32` |  | Detail of the last failure (0 before any) |

**`azos_ident_t`**: Identification of the running software and configuration.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `kernel_version` | `const azos_char *` |  | AZOS_VERSION |
| `config_ident` | `const azos_char *` |  | Configuration part number, or "" when none is given |
| `config_crc` | `azos_u32` |  | CRC-32 of the configuration tables at initialisation |
| `image_crc` | `azos_u32` |  | CRC-32 of the code image at boot (0: no image) |

**`azos_port_state_t`**: Run-time state of a port.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `offset` | `azos_u16` |  | Start of the buffer in the pool |
| `len` | `azos_u16` |  | Sampling: length of the current message |
| `stamp_us` | `azos_u32` |  | Sampling: time of the last write |
| `written` | `azos_bool` |  | Sampling: a message has been written |
| `head` | `azos_u16` |  | Queuing: index of the oldest message |
| `count` | `azos_u16` |  | Queuing: messages held |
| `overflows` | `azos_u32` |  | Queuing: messages discarded |
| `writes` | `azos_u32` |  | Messages written |

**`azos_log_entry_t`**: Health-monitor event log entry.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `major` | `azos_u32` |  | Major frame count |
| `minor` | `azos_u8` |  | Minor frame |
| `tick` | `azos_u8` |  | Tick |
| `partition` | `azos_u8` |  | Partition, or AZOS_NO_PARTITION |
| `process` | `azos_u8` |  | Process index, or 0xFF |
| `error` | `azos_error_t` |  | Error class |
| `action` | `azos_action_t` |  | Action applied |
| `detail` | `azos_u32` |  | Error-specific detail |
| `code` | `azos_u16` |  | Fault code of the detection point (azos_faults.h) |

**`azos_cbit_state_t`**: Progress of the CBIT tests. Private to AZOS.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `next` | `azos_u8` |  | Test considered first at the next step |
| `cycle_start_us` | `azos_u64[AZOS_CBIT_COUNT]` |  | Start of each test's current cycle |
| `ram_area` | `azos_u8` |  | RAM area under test (0: the instance) |
| `ram_offset` | `azos_u32` |  | Word offset in that area |
| `code_offset` | `azos_u32` |  | Byte offset in the code image |
| `code_crc` | `azos_u32` |  | Running CRC of the code cycle |
| `code_ref` | `azos_u32` |  | CRC of the code image at initialisation |
| `code_bytes` | `azos_u32` |  | Length of the code image (0: none) |
| `cfg_table` | `azos_u32` |  | Configuration table being checked |
| `cfg_offset` | `azos_u32` |  | Byte offset in that table |
| `cfg_crc` | `azos_u32` |  | Running CRC of the configuration cycle |
| `tmr_valid` | `azos_bool` |  | A timer reference point is held |
| `tmr_ref_us` | `azos_u64` |  | Reference clock at that point |
| `tmr_tick_us` | `azos_u64` |  | AZOS time at that point |
| `wdg_services` | `azos_u32` |  | Watchdog services seen |
| `wdg_last_us` | `azos_u64` |  | AZOS time of the last service |
| `wdg_interval_us` | `azos_u32` |  | Interval between the last two services |
| `trap_valid` | `azos_bool` |  | A trap count is held |
| `trap_seen` | `azos_u32` |  | Trap count at the last check |
| `cpu_inject` | `azos_u8` |  | Check forced to fail at the next CPU test |
| `cycle_failed` | `azos_u8` |  | Bit n: test n failed in its current cycle |
| `res` | `azos_cbit_result_t[AZOS_CBIT_COUNT]` |  | Results table |

**`azos_site_t`**: Where a fault was detected: file, line and function. Filled by AZOS_SITE.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `file` | `azos_u16` |  | File ID (azos_files.h) |
| `line` | `azos_u16` |  | Line |
| `function` | `const azos_char *` |  | Function name (__func__) |

**`azos_fault_record_t`**: Fault record: where and when a fault was detected.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `time_us` | `azos_u64` | us | AZOS time since power-up |
| `code` | `azos_u16` |  | Fault code (catalogue) |
| `severity` | `azos_u8` |  | azos_severity_t, from the catalogue |
| `source` | `azos_u16` |  | Lane (4 bits), partition (4 bits), process (8 bits) |
| `file` | `azos_u16` |  | File ID |
| `function` | `const azos_char *` |  | Function name in RAM records; NULL in records from NVM |
| `function_crc` | `azos_u16` |  | CRC-16 of the function name |
| `line` | `azos_u16` |  | Line |
| `detail` | `azos_s32` |  | Fault-specific value (catalogue) |
| `crc` | `azos_u16` |  | CRC-16 of the encoded record |

**`azos_fault_active_t`**: Entry of the active-fault table: one fault code at one source.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `code` | `azos_u16` |  | Fault code (0: free entry) |
| `source` | `azos_u16` |  | Fault source |
| `active` | `azos_bool` |  | Detected and not cleared since |
| `severity` | `azos_u8` |  | Severity of the fault |
| `occurrences` | `azos_u32` |  | Detections, including those while active |
| `first_us` | `azos_u64` |  | AZOS time of the first detection |
| `last_us` | `azos_u64` |  | AZOS time of the last detection |

**`azos_fault_status_t`**: Fault log status.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `records` | `azos_u32` |  | Records ever written to the RAM log |
| `held` | `azos_u32` |  | Records held in the RAM log |
| `overflows` | `azos_u32` |  | Records overwritten before being read out |
| `repeats` | `azos_u32` |  | Detections not logged because the fault was active |
| `active` | `azos_u32` |  | Active faults |
| `worst_active` | `azos_u8` |  | Highest severity of the active faults (INFO if none) |
| `nvm_depth` | `azos_u32` |  | Records the NVM log holds (0: no NVM) |
| `nvm_records` | `azos_u32` |  | Records ever written to the NVM log |
| `nvm_pending` | `azos_u32` |  | RAM records not yet written to NVM |
| `nvm_errors` | `azos_u32` |  | Failed NVM writes |
| `nvm_lost` | `azos_u32` |  | Records overwritten in RAM before reaching NVM |

**`azos_fault_log_t`**: Fault log state. Private to AZOS.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `log` | `azos_fault_record_t[AZOS_FAULT_LOG_DEPTH]` |  | RAM log (circular) |
| `total` | `azos_u32` |  | Records ever written |
| `overflows` | `azos_u32` |  | Records overwritten |
| `repeats` | `azos_u32` |  | Detections while active |
| `active` | `azos_fault_active_t[AZOS_FAULT_ACTIVE_MAX]` |  | Active-fault table |
| `n_active` | `azos_u32` |  | Active entries |
| `overflow_active` | `azos_bool` |  | Log overflow fault active |
| `full_active` | `azos_bool` |  | Active-table full fault active |
| `nvm_depth` | `azos_u32` |  | Slots of the NVM log (0: none) |
| `nvm_written` | `azos_u32` |  | Records ever written to NVM |
| `nvm_next` | `azos_u32` |  | RAM record to write next |
| `nvm_errors` | `azos_u32` |  | Failed NVM writes |
| `nvm_lost` | `azos_u32` |  | Records lost before NVM |

**`struct azos`**: AZOS instance. Allocate statically; contents are private to AZOS.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `guard_head` | `azos_u32` |  | AZOS_GUARD_PATTERN |
| `cfg` | `const azos_config_t *` |  | Configuration |
| `port` | `const azos_port_t *` |  | Processor port |
| `state` | `azos_state_t` |  | Kernel state |
| `config_crc` | `azos_u32` |  | CRC of the tables at init |
| `ticks` | `azos_u64` |  | Ticks since start |
| `major` | `azos_u32` |  | Major frames since start |
| `minor` | `azos_u8` |  | Current minor frame |
| `tick` | `azos_u8` |  | Current tick |
| `pending` | `volatile azos_u32` |  | Ticks signalled, not run |
| `busy` | `volatile azos_bool` |  | Tick work in progress |
| `current_partition` | `azos_u8` |  | Running partition |
| `current_process` | `azos_u8` |  | Running process |
| `slack_next` | `azos_u8` |  | Next slack process |
| `minor_busy_us` | `azos_u32` |  | Busy time in this minor frame |
| `util_last_pct10` | `azos_u32` |  | Last minor frame load, 0.1 % |
| `util_max_pct10` | `azos_u32` |  | Largest minor frame load |
| `frame_overruns` | `azos_u32` |  | Frame overruns detected |
| `deadline_misses` | `azos_u32` |  | Frame deadlines missed |
| `wdg_kicks` | `azos_u32` |  | Watchdog services |
| `proc` | `azos_process_stats_t[AZOS_MAX_PROCESSES]` |  | Process statistics |
| `part` | `azos_partition_state_t[AZOS_MAX_PARTITIONS]` |  | Partition states |
| `ports` | `azos_port_state_t[AZOS_MAX_PORTS]` |  | Port states |
| `pool` | `azos_u8[AZOS_PORT_POOL_BYTES]` |  | Port buffers |
| `module_err_count` | `azos_u8[AZOS_ERR_COUNT]` |  | Module-level error counts |
| `log` | `azos_log_entry_t[AZOS_LOG_DEPTH]` |  | Event log |
| `log_total` | `azos_u32` |  | Entries ever written |
| `sched` | `azos_u8` |  | Active module schedule |
| `sched_next` | `azos_u8` |  | Schedule from next major frame |
| `sched_switches` | `azos_u32` |  | Schedule changes since start |
| `sched_switch_major` | `azos_u32` |  | Major frame of the last change |
| `mpu_partition` | `azos_u8` |  | Partition the MPU is set for |
| `mpu_switches` | `azos_u32` |  | MPU reprogrammings |
| `cbit` | `azos_cbit_state_t` |  | Continuous built-in tests |
| `flog` | `azos_fault_log_t` |  | Fault log |
| `self` | `azos_t *` |  | This instance, set by azos_init |
| `guard_tail` | `azos_u32` |  | AZOS_GUARD_PATTERN |

**`azos_mem_access_t`**: Memory accessor used by the RAM test, so tests can model faulty memory.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `read` | `azos_u32 (*)(void *ctx, azos_u32 index)` |  | Read one word |
| `write` | `void (*)(void *ctx, azos_u32 index, azos_u32 value)` |  | Write one word |
| `ctx` | `void *` |  | Accessor context |

#### `kernel/include/azos/azos_faults.h`

**`azos_fault_def_t`**: One catalogue entry.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `code` | `azos_u16` |  | Fault code |
| `severity` | `azos_u8` |  | azos_severity_t |
| `name` | `const azos_char *` |  | Symbolic name |
| `meaning` | `const azos_char *` |  | Meaning and content of the detail field |

#### `kernel/include/azos/azos_files.h`

**`azos_file_def_t`**: One entry of the file table.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `id` | `azos_u16` |  | File ID |
| `path` | `const azos_char *` |  | Path from the repository root |

#### `sim/actuator.h`

**`mce_fault_t`**: Injected failures of one MCE channel.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `on` | `bool[MCE_F_COUNT]` |  | Failure present, by mce_fault_id_t |
| `isense_bias` | `double` |  | Current sensor bias, A |
| `overtemp_rate` | `double` |  | Electronics heating rate, K/s |

**`mce_chan_t`**: One MCE channel: its electronics, coil and firmware.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `powered` | `bool` |  | Channel supply on (the lane's power) |
| `i` | `double` |  | Coil branch current, A |
| `i_b` | `double` |  | Power-stage output current, A |
| `v_b` | `double` | V | Power-stage output voltage |
| `i_peak` | `double` |  | Largest \|i_b\| in the present cycle, A |
| `vbus` | `double` | V | Supply voltage |
| `t_coil` | `double` | deg C | Coil temperature |
| `t_elec` | `double` | deg C | Electronics temperature |
| `isolated` | `bool` |  | Power stage isolated (supply switch open, bridge off) |
| `k_driven` | `bool` |  | This step: bridge driving the coil |
| `k_vfac` | `double` |  | This step: Thevenin voltage factor and resistance, total loop resistance, R-L decay per substep |
| `k_rth` | `double` |  | This step: Thevenin voltage factor and resistance, total loop resistance, R-L decay per substep |
| `k_rt` | `double` |  | This step: Thevenin voltage factor and resistance, total loop resistance, R-L decay per substep |
| `k_decay` | `double` |  | This step: Thevenin voltage factor and resistance, total loop resistance, R-L decay per substep |
| `k_grt` | `double` |  | This step: 1 / k_rt and 1 / switch resistance, S |
| `k_grds` | `double` |  | This step: 1 / k_rt and 1 / switch resistance, S |
| `lvdt_a` | `double` |  | Ram LVDT secondary A after demodulation (normalised, sum 1) |
| `lvdt_b` | `double` |  | Ram LVDT secondary B after demodulation |
| `lvdt_cal` | `double` |  | Calibration offset of this channel's ram LVDT, normalised |
| `inner_cal` | `double` |  | Calibration offset of this channel's spool LVDT, rated openings |
| `state` | `uint8_t` |  | HAL_MCE_ST_\* |
| `bit` | `uint32_t` |  | HAL_MCE_BIT_\* word |
| `halt_t` | `double` | s | Time since the processor halted |
| `have_cmd` | `bool` |  | A command was accepted since the last self-test |
| `rx_data` | `uint8_t[BP_CAN_DATA_MAX]` |  | CAN controller mailbox: latest servo command frame |
| `rx_dlc` | `uint8_t` |  | Its length |
| `rx_new` | `bool` |  | The mailbox holds a frame the firmware has not read |
| `e2e_rx` | `e2e_rx_t` |  | End-to-end receiver of the servo commands |
| `e2e_tx` | `e2e_tx_t[ACT_STS_FRAMES]` |  | Alive counters of status frames 1 and 2 |
| `cmd_age` | `double` | s | Time since the last accepted command |
| `bad` | `uint8_t` |  | Consecutive invalid command frames |
| `cmd_engage` | `bool` |  | Engage request of the last accepted command |
| `cmd_reset` | `bool` |  | Reset request of the last accepted command |
| `discrete` | `bool` |  | Lane engage discrete closed |
| `pos_cmd` | `double` |  | Position command tracked, normalised |
| `pos_meas` | `double` |  | Ram LVDT reading, normalised |
| `inner_dem` | `double` |  | Spool demand (rated openings) or speed demand (rad/s) |
| `inner_meas` | `double` |  | Last spool reading (rated openings) or speed (rad/s) |
| `vel_f` | `double` |  | Filtered spool velocity, rated openings/s |
| `i_dem` | `double` |  | Current demand, A (dither included) |
| `i_ctl` | `double` |  | Control current sensor reading, A |
| `i_mon` | `double` |  | Monitor current sensor reading, A |
| `cur_f` | `double` |  | Reported current: control sensor filtered over a dither period, A |
| `integ` | `double` | V | Current-loop integrator |
| `v_cmd` | `double` | V | Bridge voltage demand |
| `test_t` | `double` | s | Time into the self-test |
| `test_imax` | `double` |  | Largest current seen in the self-test pulse, A |
| `dither_t` | `double` | s | Dither phase time |
| `iabs_f` | `double` |  | Filtered \|current\|, A |
| `idem_f` | `double` |  | Filtered \|current demand\|, A |
| `isense_f` | `double` |  | Filtered control - monitor current, A |
| `r_num` | `double` |  | Resistance estimator: filtered (v - back-EMF) i |
| `r_den` | `double` |  | Resistance estimator: filtered i^2 |
| `on_t` | `double` | s | Time since the power stage was enabled |
| `jam_ref` | `double` |  | Ram position when the jam condition began, normalised |
| `tm_lvdt` | `double` | s | Persistence timers |
| `tm_open` | `double` | s | Persistence timers |
| `tm_short` | `double` | s | Persistence timers |
| `tm_isense` | `double` | s | Persistence timers |
| `tm_oc` | `double` | s | Persistence timers |
| `tm_vout` | `double` | s | Persistence timers |
| `tm_temp` | `double` | s | Persistence timers |
| `tm_jam` | `double` | s | Persistence timers |
| `iccl_age` | `double[ACT_CH]` | s | Time since the heartbeat of each channel on the intra-actuator link |
| `bk_mode` | `bool` |  | Backup mode: the channel follows the backup control unit (latched until its reset) |
| `bk_have` | `bool` |  | A command frame of the backup link was taken since power-up |
| `bk_age` | `double` | s | Time since the last one |
| `bk_pos` | `double` |  | Its position command for this actuator, normalised |
| `bk_engage` | `bool` |  | Its engage flag |
| `bk_reset` | `bool` |  | Its reset flag |
| `bk_fault` | `bool` |  | Its fault flag: the unit reports itself degraded |
| `bk_seq` | `uint8_t` |  | Its sequence number |
| `bk_nolane_t` | `double` | s | Time the channel's lane has not driven it |
| `lane_drv` | `bool` |  | The channel's lane drives it: relay closed, fresh intact commands with the engage flag, no latched failure of the channel, not in backup mode. True also while a low supply keeps the power stage off: the lane is there |
| `mon_ctr` | `uint8_t` |  | Lane command frames taken since power-up (wraps): the counter of the monitor tap frame |
| `mon_have` | `bool` |  | A status frame of the lane's monitor was taken since power-up |
| `mon_age` | `double` | s | Time since the last one |
| `mon_flags` | `uint8_t` |  | Its flags: heard bits, MON_STS_F_OK, MON_STS_F_TRIP |
| `mon_seq` | `uint8_t` |  | Its sequence number |
| `echo_on` | `bool` |  | Fault injection: the command echo of the status is echo, not the command taken |
| `echo` | `double` |  | That echo |
| `seq` | `uint16_t` |  | Status computations since power-up (0: none yet) |
| `st` | `hal_mce_status_t` |  | Status of the last cycle (state, discretes, link, BIT, position, command, current) |

**`act_unit_t`**: One actuator.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `kind` | `act_kind_t` |  | Technology |
| `x` | `double` |  | Ram (rod) position, normalised |
| `xdot` | `double` |  | Ram speed, normalised 1/s |
| `load` | `double` | N | External load along the rod (positive pushes towards extension) |
| `azimuth` | `double` | rad | Position of the servo round the swashplate (vibratory load phase) |
| `xs` | `double` | m | Primary slide position (metering opening) |
| `vs` | `double` | m/s | Primary slide speed |
| `xsec` | `double` | m | Secondary slide displacement |
| `xj` | `double` | m | Primary slide opening relative to the secondary when it jammed |
| `spool_jammed` | `bool` |  | The primary slide is jammed in the secondary |
| `bypass` | `bool[HAL_HYD]` |  | Bypass valve of each half open |
| `dp` | `double[HAL_HYD]` | bar | Load pressure of each half |
| `w` | `double` | rad/s | Motor speed |
| `ch` | `mce_chan_t[ACT_CH]` |  | MCE channels |
| `f_spool_jam` | `bool` |  | Injected: primary spool jam (EHSA) |
| `f_bypass` | `bool[HAL_HYD]` |  | Injected: bypass valve stuck open (EHSA) |
| `cf` | `mce_fault_t[ACT_CH]` |  | Injected channel failures |

**`act_sys_t`**: All actuators.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `u` | `act_unit_t[ACT_N]` |  | Actuators |
| `psi_rotor` | `double` | rad | Main-rotor azimuth (vibratory loads) |
| `rng` | `uint32_t` |  | Random state (sensor noise) |
| `lvdt_hook` | `act_lvdt_hook_t` |  | Optional LVDT error model (sensor-noise package), or NULL |
| `lvdt_hook_ctx` | `void *` |  | Its context |
| `discrete` | `bool[ACT_CH]` |  | Engage discrete of each lane |
| `supply` | `double[ACT_CH]` | V | Supply voltage of each lane's channels (the bus that feeds the lane) |
| `bk_switch` | `bool` |  | Guarded BACKUP FCS switch closed (hardwired to every channel) |

#### `sim/advice.h`

**`advice_cause_t`**: An injected failure that is the direct cause of an alert.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `pattern` | `const char *` |  | Words of the failure as the status lists it; "\*" is any word |
| `why` | `const char *` |  | The why to use with it ("" : the entry's own) |

**`advice_fault_ref_t`**: A fault code whose record raises an alert.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `code` | `uint16_t` |  | FCS fault code (fcs_fault_t) |
| `detail_lo` | `int` |  | First detail that counts (ADVICE_FAULT_ANY: every detail) |
| `detail_hi` | `int` |  | Last detail that counts |

**`advice_value_t`**: A live value worth showing with an alert.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `label` | `const char *` |  | Short name |
| `signal` | `const char *` |  | Signal of the simulator's schema |
| `unit` | `const char *` |  | Unit |
| `kind` | `uint8_t` |  | ADVICE_LIMIT_\* |
| `limit` | `double` |  | The limit (a parameter of the database) |

**`advice_entry_t`**: The advice of one crew-alerting message.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `message` | `const char *` |  | Text of the message, as the CAS table has it |
| `why` | `const char *` |  | What the aircraft has detected |
| `step` | `const char *[ADVICE_STEPS_MAX]` |  | What the pilot does, in order |
| `n_steps` | `uint8_t` |  |  |
| `source` | `const char *` |  | Where the procedure comes from |
| `cause` | `const advice_cause_t *` |  | Injected failures that name the cause |
| `n_cause` | `uint8_t` |  |  |
| `fault` | `const advice_fault_ref_t *` |  | Fault records that raise it |
| `n_fault` | `uint8_t` |  |  |
| `value` | `const advice_value_t *` |  | Live values |
| `n_value` | `uint8_t` |  |  |
| `follows` | `const uint8_t *` |  | Messages this alert is a consequence of (fcs_cas_t) |
| `n_follows` | `uint8_t` |  |  |

**`advice_cas_t`**: One active crew alert.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `msg` | `uint8_t` |  | Message number (fcs_cas_t) |
| `level` | `uint8_t` |  | fcs_cas_level_t |
| `unack` | `bool` |  | Not yet acknowledged |

**`advice_fault_t`**: One active fault record of the source lane.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `code` | `uint16_t` |  | FCS fault code |
| `detail` | `uint8_t` |  | Its detail |

**`advice_in_t`**: What the guidance looks at, each step.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `ok` | `bool` |  | The source lane's telemetry is valid |
| `cas` | `const advice_cas_t *` |  | Active crew alerts |
| `n_cas` | `int` |  |  |
| `injected` | `const char *const *` |  | Texts of the injected failures (status "injected") |
| `n_injected` | `int` |  |  |
| `faults` | `const advice_fault_t *` |  | Active fault records |
| `n_faults` | `int` |  |  |
| `eng_sw` | `uint8_t[HAL_ENGINES]` |  | Engine switches (HAL_ENG_SW_\*) |
| `eng_state` | `uint8_t[HAL_ENGINES]` |  | Engine states (fcs_eng_state_t) |
| `maint` | `bool` |  | Maintenance mode is active |
| `ap` | `uint16_t` |  | Engaged autopilot modes (AP_\*) |
| `law` | `uint8_t` |  | Active control law (fcs_law_t) |
| `phase` | `uint8_t` |  | Flight phase (fcs_phase_t) |
| `wow` | `bool` |  | On the ground |
| `vel_ok` | `bool` |  | Velocity valid |
| `att_ok` | `bool` |  | Attitude valid |
| `alt_ok` | `bool` |  | Altitude valid |
| `gs` | `double` | m/s | Ground speed |
| `fms_why` | `const char *` |  | Why the mission is not engaged ("" or NULL: no reason) |
| `buttons` | `uint32_t` |  | Cockpit buttons pressed since the last step (HAL_BTN_\*) |

**`advice_note_t`**: A state note.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `level` | `const char *` |  | Event level: "NOTE" or "REFUSED" |
| `text` | `char[ADVICE_NOTE_TEXT]` |  |  |

**`advice_out_t`**: The notes of one step.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `note` | `advice_note_t[ADVICE_NOTES_MAX]` |  |  |
| `n` | `int` |  |  |

**`advice_pending_t`**: A mode button waiting for its result.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `btn` | `uint32_t` |  | HAL_BTN_\* |
| `due` | `double` | s | When the mode must be engaged |

**`advice_t`**: State of the guidance.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `init` | `bool` |  | A baseline of the aircraft state was taken |
| `born` | `uint32_t[ADVICE_MSG_MAX]` |  | Order in which each active message came on (0: off) |
| `count` | `uint32_t` |  | Messages that came on so far |
| `current` | `int` |  | Message to read now, -1 none |
| `unack` | `int` |  | Unacknowledged warnings and cautions |
| `eng_sw` | `uint8_t[HAL_ENGINES]` |  | Switches in the last step |
| `phase` | `uint8_t` |  | Flight phase in the last step |
| `eng_word` | `int[HAL_ENGINES]` |  | State word of each engine as last seen |
| `eng_pend` | `int[HAL_ENGINES]` |  | Word waiting to be noted, -1 none |
| `eng_pend_t` | `double[HAL_ENGINES]` | s | Since when |
| `sw_check` | `bool[HAL_ENGINES]` |  | A switch was moved up: check that the engine starts |
| `sw_t` | `double[HAL_ENGINES]` | s | When |
| `ap_noted` | `uint16_t` |  | Autopilot modes of the last note |
| `ap_last` | `uint16_t` |  | Modes in the last step |
| `ap_t` | `double` | s | Since when they are the same |
| `btn_t` | `double` | s | Last autopilot button press |
| `pend` | `advice_pending_t[ADVICE_PENDING_MAX]` |  |  |
| `n_pend` | `int` |  |  |

**`advice_crash_t`**: What is known about a crash.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `crashed` | `bool` |  | The aircraft has crashed |
| `reason` | `const char *` |  | The model's reason ("Hard landing (4.2 m/s)") |
| `collided` | `bool` |  | It hit an obstacle |
| `obstacle` | `unsigned` |  | Which one (its id) |
| `hit_text` | `const char *` |  | The obstacle hit in words ("main rotor hit obstacle 1 (cyl)") |
| `agl` | `double` | m | Height above the ground |
| `n` | `double` | m north and east of the origin | Position |
| `e` | `double` | m north and east of the origin | Position |
| `hdg_deg` | `double` | deg | Heading |
| `pos_max` | `double` | m | Largest \|n\| and \|e\| the start command takes |
| `ig_ground` | `bool` |  | The image generator's scenery sets the ground |
| `terrain` | `bool` |  | A terrain grid is loaded |

#### `sim/app_host.h`

**`app_monitor_t`**: One monitor, in virtual-screen pixels.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `x` | `int` |  | Rectangle |
| `y` | `int` |  | Rectangle |
| `w` | `int` |  | Rectangle |
| `h` | `int` |  | Rectangle |
| `primary` | `bool` |  | The primary monitor |
| `device` | `int` |  | Number of its device name \\\\.\\DISPLAYn (sort key) |

**`app_settings_t`**: The app settings (APP_SETTINGS_FILE).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `unreal_monitor` | `int` |  | 1..n, 0 = choose (the primary) |
| `telemetry_monitor` | `int` |  | 1..n, 0 = choose (another than Unreal's) |
| `sound` | `bool` |  | Unreal's sound on (off: -nosound) |
| `world` | `app_world_t` |  | Scenery of the IG: cesium (default) or google (opt-in) |
| `advice` | `bool` |  | The advice card of the newest alert is shown (`ui advice`) |

**`app_ig_proc_t`**: The IG process started by the app host.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `running` | `bool` |  | Started and not seen to exit |
| `handle` | `uintptr_t` |  | Process handle (Windows), 0 in tests |
| `pid` | `unsigned long` |  | Process ID |
| `monitor` | `int` |  | Monitor it was put on (1-based) |
| `world` | `app_world_t` |  | World it was started with |
| `cigi_port` | `int` |  | UDP port it listens on |
| `editor` | `bool` |  | The editor's game mode (false: the packaged build) |

**`app_tag_t`**: App window awaited to be given the AZOS taskbar identity.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `used` | `bool` |  |  |
| `title` | `char[APP_TITLE_MAX]` |  | Exact window title (the page's title) |
| `deadline` | `double` | s | Wall time after which it is no longer looked for |

**`app_host_t`**: State of the app host.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `port` | `uint16_t` |  | The simulator's HTTP port, 0 before it listens |
| `pid` | `unsigned long` |  | The simulator's process ID |
| `by_app` | `bool` |  | Started by the AZOS app (--app): app quit stops it |
| `quit` | `bool` |  | app quit asked for: the simulator stops |
| `close_pages` | `bool` |  | app quit asked for: tell the pages to close (sitl_main) |
| `root` | `char[APP_PATH_MAX]` |  | Ground station folder, absolute |
| `repo` | `char[APP_PATH_MAX]` |  | Repository: the folder above it |
| `settings_path` | `char[APP_PATH_MAX]` |  | APP_SETTINGS_FILE in the ground station folder |
| `instance_path` | `char[APP_PATH_MAX]` |  | APP_INSTANCE_FILE next to the NVM folder ("" = none) |
| `set` | `app_settings_t` |  |  |
| `mon` | `app_monitor_t[APP_MONITORS_MAX]` |  |  |
| `n_mon` | `int` |  |  |
| `next_mon_t` | `double` |  | Next monitor enumeration, wall time s |
| `ig` | `app_ig_proc_t` |  |  |
| `tag` | `app_tag_t[APP_TAG_PENDING]` |  |  |
| `next_tag_t` | `double` |  | Next search for awaited windows, wall time s |
| `browser` | `char[APP_PATH_MAX]` |  | Edge or Chrome executable ("" = default browser) |
| `msg` | `char[APP_MSG_MAX]` |  | Last action, for the launcher |
| `launch` | `app_launch_fn` |  | Process launcher (the real one by default) |
| `launch_ctx` | `void *` |  |  |
| `no_windows` | `bool` |  | Tests: never look for or move real windows |
| `help` | `bool` |  | The controls and help card is shown (`ui help`) |
| `clients` | `unsigned` |  | Ground station connections now (set by the simulator loop) |
| `alone_t0` | `double` |  | Wall time since which nothing watches this simulator (0: not yet) |

#### `sim/app_tables.h`

**`app_page_def_t`**: A page `ui open` knows.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `name` | `const char *` |  | Name in `ui open &lt;name>` |
| `title` | `const char *` |  | Window title: the page's title |
| `path` | `const char *` |  | Address path, with its query |

**`app_browser_def_t`**: Where a browser is installed: an environment variable holding a folder, and the path in it.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `env` | `const char *` |  |  |
| `rel` | `const char *` |  |  |

**`app_guid_t`**: A GUID, laid out as the Windows GUID structure.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `d1` | `unsigned long` |  |  |
| `d2` | `unsigned short` |  |  |
| `d3` | `unsigned short` |  |  |
| `d4` | `unsigned char[8]` |  | The last eight bytes (RFC 4122) |

#### `sim/aural.h`

**`aural_cas_t`**: One active crew-alert message as the sequencer sees it.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `msg` | `uint8_t` |  | Message number (fcs_cas_t) |
| `level` | `uint8_t` |  | fcs_cas_level_t: CAS_WARNING, CAS_CAUTION or CAS_ADVISORY |
| `unack` | `bool` |  | Not yet acknowledged |

**`aural_t`**: Sequencer state.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `seq` | `uint32_t` |  | Alerts so far; the last one is kind, msg |
| `kind` | `aural_kind_t` |  | Kind of the last alert |
| `msg` | `uint8_t` |  | Its message number |
| `last_t` | `double` | s | When it was sounded (negative: never) |
| `warn_t` | `double` | s | When the repeating warning was last sounded |
| `warn_msg` | `int` |  | The repeating warning's message number, -1 none |
| `said` | `uint32_t[AURAL_MSG_WORDS]` |  | Cautions sounded while they stay active and unacknowledged |

#### `sim/bcu_host.h`

**`bcu_host_t`**: The unit's computer.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `bcu` | `bcu_t` |  | The unit's software data |
| `io` | `bcu_io_t` |  | Its device registers |
| `powered` | `bool` |  | Its power supply delivers |
| `ticks` | `uint32_t` |  | Simulator steps since its last frame |
| `fault` | `uint8_t` |  | bcu_host_fault_t |
| `sw` | `bool` |  | Guarded BACKUP FCS switch closed (cockpit) |
| `reset_left` | `double` | s | Time BACKUP RESET stays pressed |
| `gyro_bias` | `double[BCU_GYROS]` | deg/s | Bias of each gyro |
| `incept_off` | `double[BCU_AXES]` |  | Offset of each inceptor sensor, of full travel |
| `rng` | `nz_rng_t` |  | Random state of its sensor errors |
| `log_seen` | `uint16_t` |  | Fault records already shown as events |
| `tx_seen` | `uint8_t` |  | Command frames already sent |
| `engaged` | `bool` |  | Its "engaged" discrete output |
| `acked` | `bool` |  | The crew acknowledged the BACKUP FCS warning |
| `seq_err` | `uint8_t` |  | Sequence number of the erroneous frames |

#### `sim/bit_json.h`

**`bit_run_t`**: Results of one kind of BIT (power-up or initiated) of one lane.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `last` | `uint8_t` |  | Status when last seen (fcs_bit_status_t) |
| `runs` | `uint32_t` |  | Runs completed (PASS or FAIL) since the simulator started |
| `fails` | `uint32_t` |  | Runs that ended with FAIL |
| `t` | `double` | s | Simulator time of the last result (negative: none yet) |

**`bit_fault_t`**: One FCS fault (code and detail) of one lane.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `code` | `uint16_t` |  | fcs_fault_t (16 bits) |
| `detail` | `uint8_t` |  | Detail |
| `active` | `bool` |  | Active when last seen |
| `logged` | `bool` |  | Queued for the lane's NVM fault log when last seen |
| `n` | `uint32_t` |  | Activations seen |
| `t` | `double` | s | Simulator time of the last activation |

**`bit_lane_t`**: One lane.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `boots` | `uint32_t` |  | Boots of the lane when last seen |
| `pbit` | `bit_run_t` |  | Power-up BIT |
| `ibit` | `bit_run_t` |  | Initiated BIT |
| `cbit_runs` | `uint32_t` |  | Releases of the FCS CBIT process when last seen |
| `cbit_t` | `double` | s | Simulator time of its last release seen (negative: none) |
| `f` | `bit_fault_t[BIT_FAULTS_MAX]` |  | Faults seen since the simulator started |
| `n` | `uint8_t` |  | Entries used |

**`bit_chan_t`**: One MCE channel.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `bit` | `uint32_t` |  | BIT word when last seen (HAL_MCE_BIT_\*) |
| `seq` | `uint16_t` |  | Status counter when last seen |
| `fails` | `uint32_t` |  | BIT bits that came on since the simulator started |
| `t_fail` | `double` | s | Simulator time of the last one (negative: none) |
| `t_run` | `double` | s | Simulator time of the channel's last status word (negative: none) |

**`bit_track_t`**: What the simulator tracks for the BIT view.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `lane` | `bit_lane_t[HAL_LANES]` |  | Lanes |
| `mce` | `bit_chan_t[ACT_N][ACT_CH]` |  | MCE channels by actuator and lane |

#### `sim/camera.h`

**`cam_lens_t`**: Lens and mounting of one camera as built: also the calibration record of the vision computer.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `fx` | `double` |  | Focal lengths, px |
| `fy` | `double` |  | Focal lengths, px |
| `cx` | `double` |  | Principal point, px (pixel centres at whole numbers) |
| `cy` | `double` |  | Principal point, px (pixel centres at whole numbers) |
| `k1` | `double` |  | Radial distortion (Brown-Conrady), on the squared and fourth-power radius |
| `k2` | `double` |  | Radial distortion (Brown-Conrady), on the squared and fourth-power radius |
| `p1` | `double` |  | Tangential distortion |
| `p2` | `double` |  | Tangential distortion |
| `pos` | `double[AX_N]` | m | Position in body axes from the reference point |
| `rot` | `double[AX_N]` | rad | Rotation vector from the nominal camera axes to the real ones, in camera axes (x right, y down, z forward) |

**`cam_view_t`**: Where one camera is and how it is turned at an exposure.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `pos` | `double[AX_N]` | m | North, east, down |
| `r` | `double[AX_N][AX_N]` |  | r[i][j]: component i (north, east, down) of camera axis j (x right, y down, z forward) |

**`cam_scene_t`**: The scene at one exposure: everything the picture depends on.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `view` | `cam_view_t[CAM_EYES]` |  | The two cameras |
| `lens` | `cam_lens_t[CAM_EYES]` |  | Their lenses |
| `obst` | `sim_obst_t[HAL_OBST_MAX]` |  | Obstacles of the world, the hidden ones included |
| `n_obst` | `uint8_t` |  | Obstacles used |
| `sun` | `double[AX_N]` |  | Unit vector to the sun: north, east, down |
| `sun_el` | `double` | rad | Sun elevation |
| `illum` | `double` |  | Light on the ground relative to a clear noon (1) |
| `direct` | `double` |  | Share of that light that comes straight from the sun |
| `sigma` | `double` |  | Extinction of the air, 1/m (visibility, rain, cloud) |
| `cover` | `double` |  | Cloud cover 0..1 |
| `cloud_h` | `double` | m | Cloud base above the origin's elevation |
| `deck` | `bool` |  | The cloud layer is above the cameras and drawn |
| `rain` | `double` |  | Rain 0..1 |
| `sky_hor` | `double` |  | Sky radiance at the horizon and overhead (1: a white surface lying in the light on the ground) |
| `sky_zen` | `double` |  | Sky radiance at the horizon and overhead (1: a white surface lying in the light on the ground) |
| `cloud_l` | `double` |  | Radiance of the cloud base |

**`cam_hit_t`**: One surface in front of a pixel.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `t` | `float` | m | Distance along the optical axis |
| `cov` | `float` | 0..1 | Share of the pixel it covers |
| `a` | `float` | m | Where on the surface (texture coordinates) |
| `b` | `float` | m | Where on the surface (texture coordinates) |
| `lit` | `float` |  | Light falling on it (1: as on the ground) |
| `inc` | `float` | 0..1 | Cosine of the angle between the line of sight and its normal |
| `ob` | `uint8_t` |  | Obstacle index + 1 (0: none) |
| `face` | `uint8_t` |  | Face of the obstacle (texture offset) |

**`cam_layer_t`**: One obstacle surface in a pixel, ready to be laid over what is behind it.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `t` | `float` | m | Distance along the optical axis |
| `cov` | `float` | 0..1 | Share of the pixel it covers |
| `rad` | `float` |  | Its radiance, seen through the air |
| `ob` | `uint8_t` |  | Obstacle index + 1 (0: none) |

**`cam_obst_view_t`**: One obstacle as one camera sees it in one frame.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `o` | `float[AX_N]` | m | Camera position in the obstacle's axes: along, across, up from its centre on the origin's level |
| `x0` | `int` |  | Pixels that may show it (x1 &lt; x0: not in the picture) |
| `x1` | `int` |  | Pixels that may show it (x1 &lt; x0: not in the picture) |
| `y0` | `int` |  | Pixels that may show it (x1 &lt; x0: not in the picture) |
| `y1` | `int` |  | Pixels that may show it (x1 &lt; x0: not in the picture) |
| `c_row` | `int` |  | Row drawn last |
| `c_on` | `bool` |  | It was met at pixel centres of that row |
| `c_first` | `int` |  | First and last of those pixels |
| `c_last` | `int` |  | First and last of those pixels |
| `p_row` | `int` |  | Row whose lower border was searched last |
| `p_on` | `bool` |  | It was met on that row's lower border |
| `pa` | `float` |  | Stretch of that border it was met on, px |
| `pb` | `float` |  | Stretch of that border it was met on, px |
| `fine` | `bool` |  | It may be thinner than a pixel: searched at CAM_FINE_SUB positions per pixel |

**`cam_ctx_t`**: Working data of the renderer for one camera and one frame.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `eye` | `int` |  | CAM_LEFT or CAM_RIGHT |
| `x` | `float[AX_N]` |  | Camera axes: north, east, down components |
| `y` | `float[AX_N]` |  | Camera axes: north, east, down components |
| `z` | `float[AX_N]` |  | Camera axes: north, east, down components |
| `alt` | `float` | m | Camera height above the origin's elevation |
| `tex_n` | `float` | m | Camera north and east inside the fine texture's period |
| `tex_e` | `float` | m | Camera north and east inside the fine texture's period |
| `mac_n` | `float` | m | The same inside the coarse texture's period |
| `mac_e` | `float` | m | The same inside the coarse texture's period |
| `cld_n` | `float` | m | The same inside the cloud texture's period |
| `cld_e` | `float` | m | The same inside the cloud texture's period |
| `inv_f` | `float` | rad | 1 / focal length: the angle one pixel covers |
| `sigma` | `float` |  | Extinction of the air, 1/m |
| `sky_hor` | `float` |  | Sky and cloud radiances of the scene |
| `sky_zen` | `float` |  | Sky and cloud radiances of the scene |
| `cloud_l` | `float` |  | Sky and cloud radiances of the scene |
| `cloud_thr` | `float` |  | Texture value above which the cloud layer is cloud |
| `cloud_up` | `float` | m | Height of the cloud base above the camera |
| `deck` | `bool` |  | The cloud layer is drawn |
| `sun` | `float[AX_N]` |  | Unit vector to the sun: north, east, down |
| `sun_sin` | `float` |  | Sine of the sun's elevation, not below CAM_SUN_SIN_MIN |
| `direct` | `float` |  | Share of the light that comes straight from the sun |
| `glare` | `bool` |  | The sun shines into the lens |
| `terrain` | `bool` |  | The ground is the terrain map below (false: flat at ground) |
| `ground` | `float` | m | Flat ground height above the origin's elevation |
| `fwd` | `float[AX_H]` |  | Level axes of the terrain map: forward and right (north, east) |
| `right` | `float[AX_H]` |  | Level axes of the terrain map: forward and right (north, east) |
| `u0` | `float` |  | Tangents of the map's first column and first row |
| `v0` | `float` |  | Tangents of the map's first column and first row |
| `inv_du` | `float` |  | Columns and rows per unit tangent |
| `inv_dv` | `float` |  | Columns and rows per unit tangent |
| `nu` | `int` |  | Columns and rows in use |
| `nv` | `int` |  | Columns and rows in use |
| `q` | `float[CAM_LVL_NU*CAM_LVL_NV]` |  | 1 / forward distance to the terrain, 1/m (0: sky), row-major |
| `vh` | `float[CAM_LVL_NU]` |  | Tangent of the skyline in each column |
| `qh` | `float[CAM_LVL_NU]` |  | 1 / forward distance of the skyline in each column, 1/m |
| `ob` | `cam_obst_view_t[HAL_OBST_MAX]` |  | The obstacles as this camera sees them |
| `rn` | `float[CAM_RAY_ROWS][CAM_W+1]` |  | Rows above, in work and below: north component of each pixel's ray |
| `re` | `float[CAM_RAY_ROWS][CAM_W+1]` |  | Their east components |
| `rd` | `float[CAM_RAY_ROWS][CAM_W+1]` |  | Their down components |
| `tg` | `float[CAM_W]` | m | Row in work: distance to the ground along the optical axis |
| `cg` | `float[CAM_W]` |  | Row in work: share of the pixel below the skyline |
| `lay` | `cam_layer_t[CAM_LAYERS][CAM_W]` |  | Row in work: the nearest obstacle surfaces of each pixel |
| `span` | `cam_hit_t[CAM_W]` |  | Row in work: one obstacle's surface at each pixel centre |

**`cam_frame_t`**: One stereo frame as the cameras deliver it.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `seq` | `uint32_t` |  | Frame counter (1 and up; 0: no frame yet) |
| `t_us` | `uint64_t` | us | Simulation time of the exposure |
| `valid` | `bool[CAM_EYES]` |  | The camera delivered a picture |
| `exp_ms` | `float` | ms | Exposure time |
| `gain` | `float` |  | Analogue gain |
| `mean` | `float[CAM_EYES]` | 0..255 | Mean grey level of each picture |
| `px` | `uint8_t[CAM_EYES][CAM_W*CAM_H]` |  | Grey levels, row-major, row 0 at the top |
| `view` | `cam_view_t[CAM_EYES]` |  | Truth: the cameras at the exposure (for evaluation only; the vision computer is not given it) |

**`sim_camera_t`**: The camera pair.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `on` | `bool` |  | Powered |
| `fault` | `uint8_t[CAM_EYES]` |  | cam_fault_t of each camera |
| `noise` | `double` |  | Scale of the sensor noise (1: nominal, 0: none) |
| `busy` | `bool` |  | A frame is being drawn |
| `phase` | `uint32_t` |  | Steps since its exposure |
| `unit` | `uint32_t` |  | Next piece of work of the frame being drawn |
| `scene` | `cam_scene_t` |  | Its latched scene |
| `ctx` | `cam_ctx_t` |  | Renderer working data (one camera at a time) |
| `frame` | `cam_frame_t[CAM_BUFFERS]` |  | Delivered frame and frame in work |
| `cur` | `uint8_t` |  | Index of the delivered frame |
| `seq` | `uint32_t` |  | Frames exposed since power-on |
| `ev` | `double` |  | Exposure setting: log2 of exposure time x gain relative to CAM_EXP_MIN_MS at gain 1 |
| `ev_set` | `bool` |  | ev holds a metered value |
| `rng` | `uint32_t` |  | Pixel noise generator of the frame in work |
| `sum_dn` | `double` |  | Sum of the grey levels of the picture in work |
| `sig` | `float[CAM_DN_LEVELS]` |  | Noise of each grey level at the present exposure, grey levels |
| `dn_gain` | `float` |  | Grey levels per unit radiance at the present exposure |
| `work_ms` | `double` | ms | Processor time spent on the frame in work (status only) |
| `frame_ms` | `double` | ms | Processor time the last frame took (status only) |
| `slice_ms` | `double` | ms | Longest piece of work of the last frame (status only) |
| `slice_max` | `double` | ms | Longest piece of work of the frame in work |

#### `sim/cigi.h`

**`cigi_ig_ctrl_t`**: IG Control (host to IG, first packet of every host message).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `database` | `int8_t` |  | Database Number (0 = no load) |
| `ig_mode` | `uint8_t` |  | CIGI_IG_MODE_\* |
| `timestamp_valid` | `bool` |  | Timestamp holds a valid value |
| `extrapolation` | `bool` |  | Extrapolation/Interpolation Enable |
| `minor_version` | `uint8_t` |  | Minor version (decoded; the encoder writes CIGI_MINOR_VERSION) |
| `host_frame` | `uint32_t` |  | Host Frame Number |
| `timestamp` | `uint32_t` |  | 10 us ticks |
| `last_ig_frame` | `uint32_t` |  | IG Frame Number of the last Start of Frame received |

**`cigi_entity_ctrl_t`**: Entity Control. Top-level entity: geodetic position, attitude from local north-east-down.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `entity_id` | `uint16_t` |  |  |
| `state` | `uint8_t` |  | CIGI_ENTITY_\* |
| `attach` | `bool` |  |  |
| `collision` | `bool` |  |  |
| `inherit_alpha` | `bool` |  |  |
| `clamp` | `uint8_t` |  | Ground/Ocean Clamp (0 none) |
| `anim_dir` | `bool` |  |  |
| `anim_loop` | `bool` |  |  |
| `anim_state` | `uint8_t` |  |  |
| `extrapolation` | `bool` |  | Linear Extrapolation/Interpolation Enable |
| `alpha` | `uint8_t` |  | 0 transparent .. 255 opaque |
| `entity_type` | `uint16_t` |  |  |
| `parent_id` | `uint16_t` |  |  |
| `roll` | `float` |  | deg |
| `pitch` | `float` |  | deg |
| `yaw` | `float` |  | deg |
| `lat` | `double` |  | deg, deg, m above mean sea level (or offsets, m, for children) |
| `lon` | `double` |  | deg, deg, m above mean sea level (or offsets, m, for children) |
| `alt` | `double` |  | deg, deg, m above mean sea level (or offsets, m, for children) |

**`cigi_component_ctrl_t`**: Component Control.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `component_id` | `uint16_t` |  |  |
| `instance_id` | `uint16_t` |  |  |
| `component_class` | `uint8_t` |  | CIGI_CLASS_\* |
| `component_state` | `uint8_t` |  |  |
| `data` | `uint32_t[CIGI_COMPONENT_WORDS]` |  |  |

**`cigi_artpart_ctrl_t`**: Articulated Part Control.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `entity_id` | `uint16_t` |  |  |
| `part_id` | `uint8_t` |  |  |
| `part_enable` | `bool` |  |  |
| `x_enable` | `bool` |  |  |
| `y_enable` | `bool` |  |  |
| `z_enable` | `bool` |  |  |
| `roll_enable` | `bool` |  |  |
| `pitch_enable` | `bool` |  |  |
| `yaw_enable` | `bool` |  |  |
| `x` | `float` |  | m |
| `y` | `float` |  | m |
| `z` | `float` |  | m |
| `roll` | `float` |  | deg |
| `pitch` | `float` |  | deg |
| `yaw` | `float` |  | deg |

**`cigi_rate_ctrl_t`**: Rate Control.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `entity_id` | `uint16_t` |  |  |
| `part_id` | `uint8_t` |  |  |
| `apply_to_part` | `bool` |  |  |
| `local` | `bool` |  | Coordinate System: false = world/parent, true = local |
| `x_rate` | `float` |  | m/s |
| `y_rate` | `float` |  | m/s |
| `z_rate` | `float` |  | m/s |
| `roll_rate` | `float` |  | deg/s |
| `pitch_rate` | `float` |  | deg/s |
| `yaw_rate` | `float` |  | deg/s |

**`cigi_celestial_ctrl_t`**: Celestial Sphere Control. Hour and Minute are UTC.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `hour` | `uint8_t` |  |  |
| `minute` | `uint8_t` |  |  |
| `ephemeris` | `bool` |  |  |
| `sun` | `bool` |  |  |
| `moon` | `bool` |  |  |
| `stars` | `bool` |  |  |
| `date_valid` | `bool` |  |  |
| `date` | `uint32_t` |  | MMDDYYYY as a number |
| `star_intensity` | `float` |  | % |

**`cigi_atmos_ctrl_t`**: Atmosphere Control.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `model_enable` | `bool` |  |  |
| `humidity` | `uint8_t` |  | % |
| `air_temp` | `float` |  | deg C |
| `visibility` | `float` |  | m |
| `wind_h` | `float` |  | m/s (vertical positive up) |
| `wind_v` | `float` |  | m/s (vertical positive up) |
| `wind_dir` | `float` |  | deg true, the direction the wind blows from |
| `pressure` | `float` |  | hPa |

**`cigi_weather_ctrl_t`**: Weather Control.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `region_id` | `uint16_t` |  | Entity ID / Region ID |
| `layer_id` | `uint8_t` |  | CIGI_LAYER_\* |
| `humidity` | `uint8_t` |  | % |
| `enable` | `bool` |  |  |
| `scud` | `bool` |  |  |
| `random_winds` | `bool` |  |  |
| `lightning` | `bool` |  |  |
| `cloud_type` | `uint8_t` |  | CIGI_CLOUD_\* |
| `scope` | `uint8_t` |  | CIGI_SCOPE_\* |
| `severity` | `uint8_t` | 0..5 |  |
| `air_temp` | `float` |  | deg C |
| `visibility` | `float` |  | m |
| `scud_freq` | `float` |  | % |
| `coverage` | `float` |  | % |
| `base` | `float` |  | m above mean sea level |
| `thickness` | `float` |  | m |
| `transition` | `float` |  | m |
| `wind_h` | `float` |  | m/s |
| `wind_v` | `float` |  | m/s |
| `wind_dir` | `float` |  | deg, from |
| `pressure` | `float` |  | hPa |
| `aerosol` | `float` |  | g/m^3 |

**`cigi_view_ctrl_t`**: View Control.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `view_id` | `uint16_t` |  |  |
| `group_id` | `uint8_t` |  |  |
| `x_enable` | `bool` |  |  |
| `y_enable` | `bool` |  |  |
| `z_enable` | `bool` |  |  |
| `roll_enable` | `bool` |  |  |
| `pitch_enable` | `bool` |  |  |
| `yaw_enable` | `bool` |  |  |
| `entity_id` | `uint16_t` |  |  |
| `x` | `float` |  | m, entity body axes (x forward, y right, z down) |
| `y` | `float` |  | m, entity body axes (x forward, y right, z down) |
| `z` | `float` |  | m, entity body axes (x forward, y right, z down) |
| `roll` | `float` |  | deg |
| `pitch` | `float` |  | deg |
| `yaw` | `float` |  | deg |

**`cigi_view_def_t`**: View Definition.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `view_id` | `uint16_t` |  |  |
| `group_id` | `uint8_t` |  |  |
| `near_enable` | `bool` |  |  |
| `far_enable` | `bool` |  |  |
| `left_enable` | `bool` |  |  |
| `right_enable` | `bool` |  |  |
| `top_enable` | `bool` |  |  |
| `bottom_enable` | `bool` |  |  |
| `mirror` | `uint8_t` |  |  |
| `pixel_replication` | `uint8_t` |  |  |
| `orthographic` | `bool` |  | Projection Type |
| `reorder` | `bool` |  |  |
| `view_type` | `uint8_t` |  |  |
| `near_m` | `float` |  | m |
| `far_m` | `float` |  | m |
| `left` | `float` |  | deg (left and bottom negative) |
| `right` | `float` |  | deg (left and bottom negative) |
| `top` | `float` |  | deg (left and bottom negative) |
| `bottom` | `float` |  | deg (left and bottom negative) |

**`cigi_hot_req_t`**: HAT/HOT Request.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `hot_id` | `uint16_t` |  |  |
| `request_type` | `uint8_t` |  | CIGI_HOT_TYPE_\* |
| `coord` | `uint8_t` |  | CIGI_HOT_COORD_\* |
| `update_period` | `uint8_t` |  | 0 = one response |
| `entity_id` | `uint16_t` |  |  |
| `lat` | `double` | m) | deg, deg, m above mean sea level (or entity offsets |
| `lon` | `double` | m) | deg, deg, m above mean sea level (or entity offsets |
| `alt` | `double` | m) | deg, deg, m above mean sea level (or entity offsets |

**`cigi_sof_t`**: Start of Frame (IG to host, first packet of every IG message).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `database` | `int8_t` |  |  |
| `ig_status` | `uint8_t` |  |  |
| `ig_mode` | `uint8_t` |  |  |
| `timestamp_valid` | `bool` |  |  |
| `earth_model_host` | `bool` |  | Earth Reference Model: false = WGS84 |
| `minor_version` | `uint8_t` |  |  |
| `ig_frame` | `uint32_t` |  |  |
| `timestamp` | `uint32_t` |  | 10 us ticks |
| `last_host_frame` | `uint32_t` |  |  |

**`cigi_hot_resp_t`**: HAT/HOT Response.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `hot_id` | `uint16_t` |  |  |
| `valid` | `bool` |  |  |
| `response_type` | `uint8_t` |  | 0 HAT or CIGI_HOT_TYPE_HOT |
| `host_frame_lsn` | `uint8_t` |  |  |
| `height` | `double` |  | m (HOT: terrain above mean sea level) |

**`cigi_hot_xresp_t`**: HAT/HOT Extended Response.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `hot_id` | `uint16_t` |  |  |
| `valid` | `bool` |  |  |
| `host_frame_lsn` | `uint8_t` |  |  |
| `hat` | `double` |  | m |
| `hot` | `double` |  | m |
| `material` | `uint32_t` |  |  |
| `normal_az` | `float` |  | deg |
| `normal_el` | `float` |  | deg |

**`cigi_coll_seg_def_t`**: Collision Detection Segment Definition (host to IG): a line on an entity the IG tests against its scenery. Body axes of the entity: x forward, y right, z down, m.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `entity_id` | `uint16_t` |  |  |
| `segment_id` | `uint8_t` |  |  |
| `enable` | `bool` |  | Segment Enable |
| `x1` | `float` | m | Start of the segment |
| `y1` | `float` | m | Start of the segment |
| `z1` | `float` | m | Start of the segment |
| `x2` | `float` | m | End of the segment |
| `y2` | `float` | m | End of the segment |
| `z2` | `float` | m | End of the segment |
| `material_mask` | `uint32_t` |  | Materials the segment is tested against (bit mask) |

**`cigi_coll_seg_notif_t`**: Collision Detection Segment Notification (IG to host): a segment touches something.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `entity_id` | `uint16_t` |  |  |
| `segment_id` | `uint8_t` |  |  |
| `entity_hit` | `bool` |  | Collision Type: false = non-entity (the scenery), true = an entity |
| `contacted_id` | `uint16_t` |  | Contacted Entity ID (when entity_hit) |
| `material` | `uint32_t` |  | Material Code of the surface touched |
| `distance` | `float` | m | Intersection Distance from the segment's start |

**`cigi_event_t`**: Event Notification (IG to host): an event of the IG with three data words.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `event_id` | `uint16_t` |  |  |
| `data` | `uint32_t[CIGI_EVENT_WORDS]` |  |  |

**`cigi_packet_t`**: One decoded packet. known is false for packets outside the subset (skipped by size).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `id` | `uint8_t` |  |  |
| `size` | `uint8_t` |  |  |
| `known` | `bool` |  |  |
| `u` | `union {...}` |  |  |

**`cigi_writer_t`**: Message being written.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `buf` | `uint8_t *` |  |  |
| `cap` | `size_t` |  |  |
| `len` | `size_t` |  |  |
| `overflow` | `bool` |  | A packet did not fit (it was not written) |

**`cigi_reader_t`**: Message being read.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `msg` | `const uint8_t *` |  |  |
| `len` | `size_t` |  |  |
| `pos` | `size_t` |  |  |
| `little_endian` | `bool` |  | The sender wrote little-endian fields |

#### `sim/drivetrain.h`

**`dt_faults_t`**: Injected failures.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `leak_kgh` | `double` | kg/h | Main tank leak (0 = none) |
| `boost_fail` | `bool[HELI_ENGINES]` |  | Supply-tank boost pump failed |
| `xfer_fail` | `bool[HELI_ENGINES]` |  | Transfer pump failed |
| `filter_clog` | `bool[HELI_ENGINES]` |  | Fuel filter clogging (contaminated fuel) |
| `starve` | `bool[HELI_ENGINES]` |  | Feed line to the engine blocked (starvation) |
| `oil_leak` | `bool[HELI_ENGINES]` |  | Engine oil leak |
| `oil_hot` | `bool[HELI_ENGINES]` |  | Engine oil cooler failed |
| `mgb_oil_loss` | `bool` |  | Main gearbox oil pressure lost (pump or leak) |
| `chip_eng` | `bool[HELI_ENGINES]` |  | Debris on an engine chip detector (bearing distress) |
| `chip_mgb` | `bool` |  | Debris on the main gearbox chip detector |
| `chip_tgb` | `bool` |  | Debris on the tail gearbox chip detector |
| `freewheel` | `bool[HELI_ENGINES]` |  | Freewheel slipping: engine power not transmitted |
| `vib_mr` | `bool` |  | Main rotor out of track or damaged (1/rev) |
| `vib_tr` | `bool` |  | Tail drive shaft hanger bearing failing |

**`drivetrain_t`**: Model state.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `load_kg` | `double` | kg | Fuel load put on board at a start |
| `f` | `dt_faults_t` |  | Injected failures |
| `rng` | `uint32_t` |  | Sensor noise generator |
| `lane_bias` | `double[HAL_LANES][DT_BIAS_N]` |  | Per-lane calibration errors: flowmeters, probes (sigma units) |
| `tank` | `double[HAL_FUEL_TANKS]` | kg | Fuel per tank (HAL_TANK_\*) |
| `xfer_kgh` | `double[HELI_ENGINES]` | kg/h | Transfer flow into each supply tank |
| `ff_kgh` | `double[HELI_ENGINES]` | kg/h | Fuel flow to each engine |
| `fuel_press` | `double[HELI_ENGINES]` | bar | Engine-inlet fuel pressure |
| `clog` | `double[HELI_ENGINES]` |  | Filter clogging, 0 clean .. 1 bypassing |
| `starve_t` | `double[HELI_ENGINES]` | s | Time with no fuel reaching the feed line |
| `fuel_out` | `bool[HELI_ENGINES]` |  | Engine starved (no combustion possible) |
| `used_kg` | `double` | kg | Fuel burned since the start |
| `leaked_kg` | `double` | kg | Fuel leaked since the start |
| `n2` | `double[HELI_ENGINES]` | % | Power-turbine speed |
| `engaged` | `bool[HELI_ENGINES]` |  | Freewheel engaged (N2 locked to the rotor) |
| `oil_qty` | `double[HELI_ENGINES]` |  | Engine oil contents, l |
| `oil_temp` | `double[HELI_ENGINES]` | deg C | Engine oil temperature |
| `oil_press` | `double[HELI_ENGINES]` | bar | Engine oil pressure |
| `dry_t` | `double[HELI_ENGINES]` | s | Time run without oil pressure |
| `eng_distress` | `double[HELI_ENGINES]` | 0..1 | Bearing distress after a chip |
| `bearing_failed` | `bool[HELI_ENGINES]` |  | Bearing failed (oil lost) |
| `seized` | `bool[HELI_ENGINES]` |  | Engine seized (no combustion, no rotation) |
| `mgb_press` | `double` | bar | Main gearbox oil pressure |
| `mgb_temp` | `double` | deg C | Main gearbox oil temperature |
| `tgb_temp` | `double` | deg C | Tail gearbox oil temperature |
| `mgb_tq` | `double` | % of the twin-engine limit | Main gearbox input torque |
| `mgb_distress` | `double` | 0..1 | Main gearbox distress after a chip |
| `tgb_distress` | `double` | 0..1 | Tail gearbox distress after a chip |
| `mgb_pump_failed` | `bool` |  | Main gearbox oil pump lost after the distress |
| `mgb_failed` | `bool` |  | Main gearbox failed: no drive to either rotor |
| `tgb_failed` | `bool` |  | Tail gearbox failed: no drive to the tail rotor |
| `vib_1r` | `double` |  | Vibration, in/s |
| `vib_nr` | `double` |  | Vibration, in/s |
| `vib_tr` | `double` |  | Vibration, in/s |
| `tr_shaft_t` | `double` | s | Time since the tail shaft bearing started to fail |
| `tr_shaft_failed` | `bool` |  | Tail drive shaft failed |
| `rbrk_lever` | `bool` |  | Lever applied (cockpit) |
| `rbrk_apply` | `double` |  | Pad application, 0 released .. 1 applied |
| `rbrk_nm` | `double` | N m | Brake torque on the main rotor shaft |
| `rbrk_temp` | `double` | deg C | Disc temperature |
| `rbrk_oat` | `double` | deg C | Outside air temperature at the last step |
| `rbrk_energy_j` | `double` |  | Energy taken by the brake since the start, J |
| `rbrk_nr_applied` | `double` | % | Rotor speed when last applied |
| `rbrk_damaged` | `bool` |  | Disc and pads overheated: inspection needed |
| `rbrk_failed` | `bool` |  | Pads destroyed: no brake torque |

#### `sim/ecu_host.h`

**`ecu_lamps_t`**: Lamps of the engine annunciator (hard-wired, no software).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `fuel_rev` | `bool` |  | ENG n FUEL REV: lit by the position switch of the transfer valve |
| `ecu` | `bool` |  | ENG n ECU: lit by the caution discrete of either channel of the unit |
| `test` | `bool` |  | A channel of the unit holds its TEST discrete (reversion test running) |
| `hold` | `bool` |  | The master caution input of the FUEL REV lamp is held off (test, on the ground, bounded) |
| `test_us` | `uint32_t` | us | Time the TEST discrete has been held |

**`ecu_chan_t`**: One channel of an engine control unit and its computer.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `ecu` | `ecu_t` |  | The channel's software data |
| `io` | `ecu_io_t` |  | Its device registers |
| `powered` | `bool` |  | Powered |
| `ticks` | `uint32_t` |  | Simulator steps since its last frame |
| `fault` | `uint8_t` |  | ecu_host_fault_t |
| `wdg_ok` | `bool` |  | Its watchdog has not bitten |
| `wdg_last` | `uint8_t` |  | Watchdog output at the last frame |
| `wdg_same` | `uint32_t` |  | Frames without a toggle |
| `log_seen` | `uint16_t` |  | Fault records already shown as events |
| `sts_seen` | `uint32_t[ECU_STS_MSGS]` |  | Status payloads already sent |
| `xch_seen` | `uint32_t` |  | Cross-channel frames already passed to the partner |
| `xeng_seen` | `uint32_t` |  | Cross-engine frames already passed to the other unit |
| `mode_seen` | `uint8_t` |  | Mode last shown as an event |
| `booted` | `bool` |  | It has powered up since the simulator start |

**`ecu_host_t`**: The engine control units.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `ch` | `ecu_chan_t[HAL_ENGINES][ECU_CHANNELS]` |  | [engine][A, B] |
| `sel` | `uint8_t[HAL_ENGINES]` |  | Channel the selection hardware has in control |
| `authority` | `bool` |  | The units drive the fuel metering units (the default; "ecu authority off": the lanes do, for comparison) |
| `fmv` | `double[HAL_ENGINES]` | 0..1 | Fuel metering valve position (what is metered) |
| `rev` | `bool[HAL_ENGINES]` |  | Transfer valve of each fuel metering unit on its reversion governor |
| `fmu_fault` | `uint8_t[HAL_ENGINES]` |  | fmu_fault_t |
| `lamp` | `ecu_lamps_t[HAL_ENGINES]` |  | The engine annunciator |
| `master_caution` | `bool` |  | The engine annunciator's input of MASTER CAUTION |
| `tested` | `bool[HAL_ENGINES]` |  | The simulator started with this engine running: its start, and the reversion test in it, are taken as done |
| `driven` | `bool[HAL_ENGINES]` |  | A channel has driven this engine's metering unit since the simulator start |
| `start_us` | `uint32_t[HAL_ENGINES]` | us | Time since the simulator start while no channel has driven yet (saturating at the grace time) |

**`ecu_host_stats_t`**: Comparison of the units with the lanes since the last ecu_host_stats_take(), over every world.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `frames` | `unsigned` |  | Frames of a channel in control with the engine delivering power |
| `max_dwf` | `double` |  | Largest \|fuel demand of the unit - fuel metered\| |
| `sum_dwf` | `double` |  | Sum of \|fuel demand of the unit - fuel metered\| |
| `over` | `unsigned` |  | Frames with the difference above ECUH_SHADOW_WF_TOL |
| `changeovers` | `unsigned` |  | Changes of the selection hardware |
| `autonomous` | `unsigned` |  | Frames of a channel in control governing alone |
| `reversion` | `unsigned` |  | Frames of the units with a metering unit on its reversion governor (authority on) |
| `first` | `char[ECUH_STATS_LINE]` |  | The first disagreement: engine, channel, values, time |

**`ecu_host_exceed_t`**: Exceedances of the active limits (AEO, or OEI in the OEI state) with a unit governing, since the process started, over every world (verification only).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `over` | `double[ECUX_N]` | deg C | Largest value above the active limit: %, % (0: never above) |
| `longest_s` | `double[ECUX_N]` | s | Longest time continuously above the active limit |
| `alert_s` | `double[ECUX_N]` |  | Longest time continuously above the limit plus the transient band (torque: ECU_TQ_TRANS_BAND; N1 and TOT: none) |
| `lane_faults` | `unsigned` |  | Bit q: a lane logged its exceedance fault of quantity q (FLT_ENG_OVERTORQUE, FLT_ENG_N1_HIGH, FLT_ENG_OVERTEMP) |

#### `sim/elec.h`

**`elec_consumer_def_t`**: Feed of one consumer: the row of the feed table (docs/design/electrical-power.md section 2).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `name` | `const char *` |  | Name on the synoptic and in the feed table |
| `key` | `const char *` |  | Signal name: elec.c.&lt;key> |
| `bus` | `uint8_t` |  | Bus that feeds it (elec_bus_t) |
| `via` | `uint8_t` |  | Contactor between the bus and the consumer, EL_K_COUNT when direct |
| `amps` | `double` |  | Load at ELEC_V_NOM, A |
| `holdup_s` | `double` | s | Hold-up time of its power supply (0: none) |

**`elec_t`**: The model.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `sw_bat` | `bool` |  | BAT MSTR on |
| `sw_gen` | `bool[EL_GENS]` |  | GEN 1, GEN 2 on |
| `sw_tie` | `bool[EL_GENS]` |  | BUS TIE 1, 2 in NORM (false: OFF) |
| `sw_shed_emer` | `bool` |  | SHED BUS in EMERG (false: NORM) |
| `sw_epu` | `bool` |  | External power connected and selected |
| `f_gen` | `bool[EL_GENS]` |  | Generator failed (no output) |
| `f_short` | `bool[EL_BUS_COUNT]` |  | Bus shorted to ground |
| `f_bat` | `bool` |  | Battery open circuit |
| `f_tie_open` | `bool[EL_GENS]` |  | Bus tie contactor stuck open |
| `intr_s` | `double[EL_BUS_COUNT]` | s | Injected power interrupt: time left with the bus cut off |
| `k_cmd` | `bool[EL_K_COUNT]` |  | Commanded closed by the control logic |
| `k_on` | `bool[EL_K_COUNT]` |  | Closed |
| `k_trip` | `bool[EL_K_COUNT]` |  | Tripped by its protection: held open until a reset |
| `k_t` | `double[EL_K_COUNT]` | s | Time since the command differs from the state |
| `trip_t` | `double[EL_K_COUNT]` | s | Protection timer |
| `uv_t` | `double[EL_GENS]` | s | Bus tie second-stage (undervoltage) timers |
| `gen_ready` | `bool[EL_GENS]` |  | Generator turning fast enough to deliver |
| `gen_mode` | `uint8_t[EL_GENS]` |  | elec_src_mode_t of each generator |
| `bat_mode` | `uint8_t` |  | elec_src_mode_t of the battery (LIMIT: charge current limited) |
| `d_on` | `bool[EL_FEEDS]` |  | Feeder diode conducting |
| `soc` | `double` | 0..1 | Battery state of charge |
| `v` | `double[EL_BUS_COUNT]` | V | Bus voltages |
| `gen_a` | `double[EL_GENS]` |  | Generator currents, A |
| `bat_a` | `double` |  | Battery current, A (positive: discharging) |
| `epu_a` | `double` |  | External power current, A |
| `tie_a` | `double[EL_GENS]` |  | Bus tie currents, A (positive: from the DC bus to the battery bus) |
| `feed_a` | `double[EL_FEEDS]` |  | Essential bus feeder currents, A |
| `load_a` | `double[EL_BUS_COUNT]` |  | Load current drawn from each bus, A |
| `solves` | `int` |  | Solutions of the network in the last step |
| `c_on` | `bool[EL_C_COUNT]` |  | Power supply output on |
| `c_hold` | `double[EL_C_COUNT]` | s | Hold-up time left |
| `c_start` | `double[EL_C_COUNT]` | s | Time the input has been good while off |
| `t` | `double` | s | Model time |

#### `sim/geo_start.h`

**`geo_spot_t`**: The start spot of a geo origin.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `found` | `bool` |  | The origin is the reference point of an airport that has a spot |
| `n` | `double` | m | The spot from the origin (the simulator's north and east) |
| `e` | `double` | m | The spot from the origin (the simulator's north and east) |
| `hdg` | `double` | deg from the simulator's north | Heading there (along the runway) |
| `name` | `char[GEO_SPOT_TEXT]` |  | "KLAX RWY 7L" |

#### `sim/gtiles.h`

**`gtiles_entry_t`**: One day or month of the usage file.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `key` | `char[GTILES_KEY_MAX]` |  | "YYYY-MM-DD" or "YYYY-MM" |
| `n` | `double` |  | Requests counted |

**`gtiles_usage_t`**: The usage file in memory, most recent entry first.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `days` | `gtiles_entry_t[GTILES_KEEP_DAYS]` |  | UTC days |
| `n_days` | `int` |  | Days used |
| `months` | `gtiles_entry_t[GTILES_KEEP_MONTHS]` |  | UTC months |
| `n_months` | `int` |  | Months used |

**`gtiles_caps_t`**: Caps from local_config.json.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `monthly` | `int` |  | Requests per UTC month (0: Google 3D disabled) |
| `daily` | `int` |  | Requests per UTC day, GTILES_NO_CAP for none (0: disabled) |
| `note` | `char[GTILES_NOTE_MAX]` |  | Why a value was not used (invalid field), or "" |

#### `sim/heli.h`

**`heli_engine_t`**: Engine state of the model.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `n1` | `double` | % | Gas generator speed |
| `tot` | `double` | deg C | Turbine outlet temperature |
| `power` | `double` | W | Shaft power |
| `torque` | `double` | % of maximum continuous | Torque |
| `oil` | `double` | bar | Oil pressure |
| `lit` | `bool` |  | Combustion |

**`heli_in_t`**: Inputs to the model for one step.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `act_cmd` | `double[HELI_ACTS]` |  | Servo command (-1..1) when driven |
| `act_driven` | `bool` |  | At least one lane drives the servos |
| `act_external` | `bool` |  | Servo positions are set by the actuator model (sim/actuator.c): only the hydraulic supply is modelled here |
| `wf` | `double[HELI_ENGINES]` |  | Fuel demand 0..1 |
| `fuel_valve` | `bool[HELI_ENGINES]` |  | Engine fuel shut-off valve open |
| `ignition` | `bool[HELI_ENGINES]` |  | Engine igniters on |
| `starter` | `bool[HELI_ENGINES]` |  | Engine starter motor engaged |
| `aux_pump` | `bool` |  | Electric pump on hydraulic system 1 |
| `flameout` | `bool[HELI_ENGINES]` |  | Fault: no combustion possible |
| `hotstart` | `bool[HELI_ENGINES]` |  | Fault: over-fuelling during start |
| `hungstart` | `bool[HELI_ENGINES]` |  | Fault: gas generator stalls below idle during start |
| `hyd_fail` | `bool[HELI_HYD_SYSTEMS]` |  | Fault: hydraulic system lost |
| `act_fault` | `uint8_t[HELI_ACTS]` |  | Servo failure, heli_act_fault_t (HELI_ACTF_\*) |
| `wind_from_deg` | `double` |  | Wind direction (from) |
| `wind_speed` | `double` | m/s | Wind speed |
| `turbulence` | `double` | 0..1 | Turbulence intensity |
| `wind_extra` | `double[AX_N]` |  | Wind added to the mean wind (gusts, microburst), NED m/s |
| `sigma` | `double` |  | Air density / ISA sea level (0 = 1) |
| `delta` | `double` |  | Static pressure / ISA sea level (0 = 1) |
| `theta` | `double` |  | Temperature / ISA sea level (0 = 1) |
| `tr_drive_fail` | `bool` |  | Fault: tail rotor drive shaft failed (the tail rotor runs down: no thrust) |
| `mass` | `double` |  | Aircraft mass, kg (0 = the reference HELI_MASS); fuel burn |
| `drive_lost` | `bool[HELI_ENGINES]` |  | Engine power not reaching the rotor (freewheel slipping, main gearbox failed); its torque reads zero |
| `rotor_brake_nm` | `double` | N m | Rotor brake torque on the main rotor shaft (drivetrain.c) |
| `terrain` | `const terrain_t *` |  | Ground heights about the origin; NULL: flat ground at height 0 |

**`heli_t`**: Model state and outputs.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `t` | `double` | s | Time |
| `pos` | `double[AX_N]` | m | North, east, down |
| `vel` | `double[AX_N]` | m/s | Body velocity u, v, w |
| `phi` | `double` | rad | Euler angles |
| `theta` | `double` | rad | Euler angles |
| `psi` | `double` | rad | Euler angles |
| `p` | `double` | rad/s | Body rates |
| `q` | `double` | rad/s | Body rates |
| `r` | `double` | rad/s | Body rates |
| `omega` | `double` | rad/s | Rotor speed |
| `tr_spd` | `double` |  | Tail rotor speed over its geared speed: 1 driven, running down to 0 after a drive failure |
| `beta_f` | `double` | rad | Disc tilt forward and right relative to the shaft |
| `beta_r` | `double` | rad | Disc tilt forward and right relative to the shaft |
| `vi` | `double` | m/s | Main rotor induced velocity |
| `act` | `double[HELI_ACTS]` |  | Servo positions |
| `hyd` | `double[HELI_HYD_SYSTEMS]` | bar | Hydraulic pressure |
| `eng` | `heli_engine_t[HELI_ENGINES]` |  | Engines |
| `gust` | `double[AX_N]` | m/s NED | Turbulence |
| `rng` | `uint32_t` |  | Random state |
| `skid_anchor` | `double[HELI_SKID_POINTS][AX_N]` |  | On terrain: where each skid sticks (static friction), NED m |
| `skid_stuck` | `bool[HELI_SKID_POINTS]` |  | On terrain: skid_anchor is valid (skid in contact) |
| `wind` | `double[AX_N]` | m/s | Total wind NED |
| `acc` | `double[AX_N]` | m/s^2 | Specific force, body |
| `vel_ned` | `double[AX_N]` |  | Velocity NED |
| `thrust` | `double` | N | Rotor thrusts |
| `tr_thrust` | `double` | N | Rotor thrusts |
| `power_req` | `double` | W | Rotor shaft power |
| `power_tr` | `double` | W | Tail rotor share of power_req |
| `coll_deg` | `double` | deg | Blade pitch |
| `lon_deg` | `double` | deg | Blade pitch |
| `lat_deg` | `double` | deg | Blade pitch |
| `tr_deg` | `double` | deg | Blade pitch |
| `coning` | `double` | rad | Main rotor coning angle |
| `cts` | `double` |  | Main rotor blade loading C_T / sigma delivered |
| `stall` | `double` |  | Main rotor stall depth (loading beyond the onset over the boundary; 0 unstalled) |
| `tr_sat` | `double` |  | Tail rotor thrust asked over its stall limit |
| `ground_force` | `double` | N | Skid normal force |
| `wow` | `bool` |  | Skids loaded |
| `crashed` | `bool` |  | Crash detected (model frozen) |
| `crash_reason` | `char[HELI_CRASH_TEXT]` |  | Why |
| `tas` | `double` |  | True airspeed |

**`heli_start_t`**: Start condition: anywhere, at any heading, speed and vertical speed.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `n` | `double` | m | Position |
| `e` | `double` | m | Position |
| `height` | `double` | m; 0 = on the skids | Height of the reference point above the ground |
| `hdg_deg` | `double` | deg | Heading |
| `speed` | `double` | m/s | Ground speed along the heading |
| `vs` | `double` |  | Vertical speed, m/s, positive up |
| `rotor` | `bool` |  | On the ground: rotor at 100 % and engines running (always in the air) |

#### `sim/ig_geo.h`

**`ig_geo_origin_t`**: Geographic origin of the simulator's north and east.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `lat` | `double` |  | deg, WGS84 |
| `lon` | `double` |  | deg, WGS84 |
| `elev` | `double` |  | m above mean sea level |
| `radius` | `double` | m | Gaussian radius of curvature at lat (set by ig_geo_set_origin) |

#### `sim/ig_host.h`

**`ig_hull_seg_t`**: One collision detection segment of the hull: body axes x forward, y right, z down, m.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `a` | `float[AX_N]` |  | Start and end |
| `b` | `float[AX_N]` |  | Start and end |
| `part` | `uint8_t` |  | ig_hull_part_t |
| `mask` | `uint32_t` |  | Scenery it is tested against (IG_MAT_\*) |

**`ig_hot_ask_t`**: One ownship terrain request, kept to match its answer (frame number's 4 low bits).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `used` | `bool` |  | Sent and not answered |
| `frame` | `uint32_t` |  | Host frame it went in |
| `n` | `double` | m about the origin | Point (ahead of the aircraft by its lead) |
| `e` | `double` | m about the origin | Point (ahead of the aircraft by its lead) |
| `start` | `uint32_t` |  | world_t start_serial when it was asked |
| `skids` | `double` | m above the origin's elevation | Bottom of the skids there |
| `air` | `bool` |  | The aircraft was in the air (skids not loaded) |

**`ig_aural_t`**: One aural alert for the image generator (sim/aural.c chooses it).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `seq` | `uint32_t` |  | Alerts so far (a new number: play it) |
| `kind` | `uint8_t` |  | 0 none, 1 warning, 2 caution |
| `msg` | `uint8_t` |  | Crew-alert message number |
| `text` | `char[IG_AURAL_TEXT_MAX]` |  | Its text (the clip's name comes from it) |
| `warning_on` | `bool` |  | An unacknowledged warning repeats |

**`ig_hot_query_t`**: One terrain query ("hot &lt;n> &lt;e>").

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `used` | `bool` |  | Slot holds a query |
| `answered` | `bool` |  | The IG answered |
| `valid` | `bool` |  | The answer has a height |
| `n` | `double` | m | Point |
| `e` | `double` | m | Point |
| `msl` | `double` | m above mean sea level | Terrain height |

**`ig_host_t`**: Link state.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `enabled` | `bool` |  | A socket is open and frames are sent |
| `sock` | `uintptr_t` |  | UDP socket (platform handle) |
| `peer_ip` | `uint32_t` |  | IG address (network byte order) |
| `peer_port` | `uint16_t` |  | IG port |
| `local_port` | `uint16_t` |  | Port the host receives on |
| `addr_text` | `char[IG_ADDR_TEXT_MAX]` |  | "host:port" as given |
| `host_frame` | `uint32_t` |  | Next Host Frame Number |
| `next_frame_t` | `double` | s | Wall time of the next frame |
| `have_last_us` | `bool` |  | last_us is valid |
| `last_us` | `uint64_t` | us | Simulation time of the previous frame |
| `mr_azimuth_rad` | `double` |  | Main rotor azimuth (blade 1), direction of rotation |
| `tr_azimuth_rad` | `double` |  | Fenestron azimuth |
| `tx_time` | `double[IG_TX_HISTORY]` |  | Wall time each recent frame was sent |
| `frame_overflow` | `bool` |  | The last frame did not fit (packets left out) |
| `env_dirty` | `bool` |  | Send weather / view in the next frame |
| `view_dirty` | `bool` |  | Send weather / view in the next frame |
| `sof_seen` | `bool` |  | A Start of Frame arrived since connect |
| `connected` | `bool` |  | Start of Frame within IG_LINK_TIMEOUT_S |
| `ig_frame` | `uint32_t` |  | Last IG Frame Number |
| `ig_mode` | `uint8_t` |  | From the last Start of Frame |
| `ig_status` | `uint8_t` |  | From the last Start of Frame |
| `last_sof_t` | `double` |  | Wall time of the last Start of Frame |
| `fps` | `double` | Hz | IG frame rate |
| `fps_t0` | `double` |  | Start of the averaging window |
| `fps_count` | `uint32_t` |  | Frames in the window |
| `latency_s` | `double` | s | Host frame sent to its Start of Frame answer |
| `latency_valid` | `bool` |  | (IG as seen through Start of Frame) |
| `tx_msgs` | `uint32_t` |  | (counters) |
| `rx_msgs` | `uint32_t` |  | (counters) |
| `tx_errors` | `uint32_t` |  | (counters) |
| `rx_errors` | `uint32_t` |  | (counters) |
| `malformed` | `uint32_t` |  | (counters) |
| `unknown_hot` | `uint32_t` |  | (counters) |
| `foreign` | `uint32_t` |  | (counters) |
| `overflows` | `uint32_t` |  | (counters) |
| `fail_seen` | `uint32_t[IG_FAIL_COUNT]` |  | Occurrences of each failure kind (report throttling) |
| `origin` | `ig_geo_origin_t` |  | Geodetic origin of north and east |
| `geo_followed` | `bool` |  | geo_lat/lon/elev hold the world's geo origin last adopted |
| `geo_lat` | `double` | deg | Latitude of the world geo origin last adopted |
| `geo_lon` | `double` | deg | Longitude of the world geo origin last adopted |
| `geo_elev` | `double` | m MSL | Elevation of the world geo origin last adopted |
| `geoid_known` | `bool` |  | geoid_m holds the geoid separation at the origin |
| `geoid_m` | `double` | m | Geoid above the ellipsoid at the origin |
| `view` | `ig_view_mode_t` |  | (settings) |
| `fov_deg` | `double` |  | Horizontal field of view |
| `tower_n` | `double` | m about the origin | Tower eye |
| `tower_e` | `double` | m about the origin | Tower eye |
| `tower_h` | `double` | m about the origin | Tower eye |
| `light` | `ig_light_mode_t[IG_LIGHT_COUNT]` |  | (settings) |
| `search_pan_deg` | `double` |  | (settings) |
| `search_tilt_deg` | `double` |  | (settings) |
| `date_set` | `bool` |  | Date given ("ig date"); otherwise today |
| `date_year` | `int` |  | (settings) |
| `date_month` | `int` |  | (settings) |
| `date_day` | `int` |  | (settings) |
| `glance_pad` | `unsigned` |  | Glance-at-the-panel presses on the controller (D-pad left), set by the simulator loop |
| `glance_cmd` | `unsigned` |  | "ig glance" commands |
| `glance_sent` | `unsigned` |  | Glance count in the last Glance component sent |
| `http_port` | `uint16_t` |  | The simulator's web server (display pages), 0 = none: sent to the IG in the System web server component |
| `view_serial` | `uint32_t` |  | Views chosen by the host (View Mode word F): the IG takes each |
| `view_pad` | `unsigned` |  | Camera taps on the controller (R1), set by the simulator loop |
| `view_pad_seen` | `unsigned` |  | Taps already turned into a view |
| `view_wait` | `uint32_t` |  | IG states still to ignore after a host view command (IG_VIEW_ACK_MSGS) |
| `look_x` | `double` |  | R1 + right stick, -1..1, set by the simulator loop |
| `look_y` | `double` |  | R1 + right stick, -1..1, set by the simulator loop |
| `look_sent` | `bool` |  | The last Look component sent was not at rest |
| `menu_count` | `uint32_t[IG_MENU_KEYS]` |  | Controller menu presses (pad_sim_menu_counts), set by the loop |
| `menu_toggle` | `uint32_t` |  | Menu open or close requests of the host (OPTIONS, "ig menu") |
| `menu_cmd` | `uint32_t[IG_MENU_KEYS]` |  | Menu presses of the "ig menu &lt;key>" command, added to the controller's |
| `menu_sent` | `uint32_t[IG_MENU_KEYS]` |  | Counters in the last Menu Input component sent |
| `aural` | `ig_aural_t` |  | Aural alert to play (set by the simulator loop) |
| `aural_sent` | `uint32_t` |  | seq in the last Aural component sent |
| `guide` | `bool` |  | The simulator has the pilot guidance (overlay page, ui help, ui advice): set by its loop |
| `advice_on` | `bool` |  | Alert advice is shown on the overlay (set by the simulator loop) |
| `help_on` | `bool` |  | The controls and help card is shown (set by the simulator loop) |
| `ig_state_seen` | `bool` |  | An IG state event arrived since connect |
| `ig_menu_open` | `bool` |  | The IG's menu is open (kept when the link is lost) |
| `ig_menu_avail` | `bool` |  | The IG has a menu |
| `ig_sound_on` | `bool` |  | The IG plays sound: it plays the aural alerts |
| `ig_volume` | `double` | 0..1 | Its volume |
| `ig_view` | `int` |  | Its view, -1 unknown |
| `ig_req_serial` | `uint32_t` |  | Serial of the last IG request seen |
| `menu_was_open` | `bool` |  | ig_menu_open at the last poll |
| `menu_paused` | `bool` |  | The link paused the simulation, for the menu or a start check (it resumes it when neither is left) |
| `cmd` | `char[IG_CMD_QUEUE][IG_CMD_MAX]` |  | Commands for the simulator (ig_host_pop_command) |
| `cmd_head` | `uint32_t` |  | (the IG's own state (IG state event)) |
| `cmd_count` | `uint32_t` |  | (the IG's own state (IG state event)) |
| `ground_off` | `bool` |  | "ig ground off": the simulator keeps its own terrain |
| `ask` | `ig_hot_ask_t[IG_HOT_ASKS]` |  | Ownship requests by frame number (4 low bits) |
| `ground_valid` | `bool` |  | ground_corr holds an answer of this connection and start |
| `ground_start` | `uint32_t` |  | world_t start_serial ground_valid belongs to |
| `ground_corr` | `double` | m | IG terrain minus the simulator's at the last answer |
| `ground_answers` | `uint32_t` |  | Answers used for the ground |
| `hot_valid` | `bool` |  | hot_msl holds a recent answer |
| `hot_msl` | `double` | m above mean sea level | Terrain under the aircraft |
| `hot_t` | `double` |  | Wall time of the answer |
| `hot_answers` | `uint32_t` |  | Answers received |
| `hot_invalid_reported` | `bool` |  | "No terrain" reported (once until a valid answer) |
| `query` | `ig_hot_query_t[IG_HOT_QUERIES]` |  | (terrain answers) |
| `next_query` | `uint32_t` |  | Slot of the next query |
| `hull` | `ig_hull_seg_t[IG_HULL_SEG_MAX]` |  | Collision detection segments (ig_host_init) |
| `hull_n` | `uint8_t` |  | Segments used |
| `hull_next` | `uint8_t` |  | Next segment definition to send |
| `hull_burst` | `uint8_t` |  | Definitions still to send at once (an IG connected) |
| `collide_off` | `bool` |  | "ig collide off": contacts and the terrain check do nothing |
| `ig_solid` | `bool` |  | The IG reports contacts and checks start spots (IG state) |
| `ig_no_scenery` | `bool` |  | The IG's scenery did not load where the aircraft is (IG state) |
| `obst_rev` | `uint32_t` |  | Revision of the obstacle set last sent in full |
| `obst_next` | `uint32_t` |  | Next slot to send (0 .. IG_OBST_SLOTS - 1) |
| `obst_burst` | `uint32_t` |  | Slots still to send at once (the set changed, an IG connected) |
| `obst_gone` | `uint8_t[IG_OBST_SLOTS]` |  | Destroyed sends left of a slot no longer used |
| `dest_on` | `bool` |  | The destination marker is sent |
| `dest_n` | `double` | m from the origin | Where |
| `dest_e` | `double` | m from the origin | Where |
| `ig_obst_drawn` | `uint32_t` |  | Obstacles the IG draws (IG state) |
| `ig_dest_drawn` | `bool` |  | The IG draws the destination marker (IG state) |
| `route_on` | `bool` |  | A route is sent (its points are route_pt) |
| `route_serial` | `uint32_t` |  | Route serial: one more for each new set of points sent |
| `route_crc` | `uint32_t` |  | CRC of the path last sent (the change test) |
| `route_id` | `uint32_t` |  | Upload number of its route |
| `route_n` | `uint8_t` |  | Its points |
| `route_ref_lat` | `double` | deg | The reference point in the IG's frame (from the origin) |
| `route_ref_lon` | `double` | deg | The reference point in the IG's frame (from the origin) |
| `route_origin` | `ig_geo_origin_t` |  | The IG origin the points were converted with |
| `route_next` | `uint32_t` |  | Next point to send |
| `route_burst` | `uint32_t` |  | Points still to send at once (a new route, an IG connected) |
| `ig_route_drawn` | `uint32_t` |  | Route points the IG draws (IG state) |
| `ig_route_on` | `bool` |  | The IG's "Show route" is on (IG state) |
| `viscam_pad` | `unsigned` |  | Vision camera presses on the controller (R3), set by the simulator loop |
| `viscam_cmd` | `unsigned` |  | "ig camera" commands |
| `ig_viscam_on` | `bool` |  | The IG shows the vision camera inset (IG state) |
| `sens_seq` | `uint32_t` |  | Report counter of the sensed boxes last sent in full |
| `sens_next` | `uint32_t` |  | Next sensed box slot to send |
| `sens_burst` | `uint32_t` |  | Slots still to send at once (a new report, an IG connected) |
| `sens_gone` | `uint8_t[HAL_VIS_OBST_MAX]` |  | Destroyed sends left of a slot no longer used |
| `coll_armed` | `bool` |  | The hull has been clear since the start: a contact counts |
| `coll_clear_t` | `double` |  | Wall time since which the hull is clear (or the start) |
| `coll_start` | `uint32_t` |  | world_t start_serial coll_clear_t belongs to |
| `coll_told` | `bool` |  | "touches the scenery at the start" reported for this start |
| `coll_checked` | `bool` |  | The start check found this start's spot clear and nothing was touched since |
| `coll_p0` | `double[AX_N]` |  | Position at which the start check found the spot clear, m (north, east; the third is the height above the ground there) |
| `coll_frame0` | `uint32_t` |  | Host frame of the start: the IG's reports of older frames are of the place before |
| `ig_echo` | `uint32_t` |  | Last host frame the IG had read when it sent its last message |
| `terrain_t0` | `double` |  | Wall time the present rotor contact with the terrain began |
| `terrain_t` | `double` |  | Wall time of its last report (-1: none) |
| `contacts` | `uint32_t` |  | Contact reports received |
| `below` | `uint32_t` |  | Terrain answers in a row with the skids under the terrain |
| `scenery_crashes` | `uint32_t` |  | Flights ended by the scenery (contact or under the terrain) |
| `spot_off` | `bool` |  | "ig spot off": starts are not checked |
| `spot_need` | `bool` |  | The present start (or IG) has not been checked |
| `spot_pending` | `bool` |  | The simulation waits for the IG's answer |
| `spot_own` | `bool` |  | The present start is a move of the check itself |
| `spot_serial` | `uint32_t` |  | Check asked of the IG (Simulation state, Data 2) |
| `spot_start` | `uint32_t` |  | world_t start_serial last looked at |
| `spot_start_seen` | `bool` |  | spot_start is valid |
| `spot_t0` | `double` |  | Wall time the check was asked |
| `spot_moves` | `uint8_t` |  | Moves made for this start |
| `spot_moved` | `bool` |  | This start was moved (Simulation state flag, until the next) |
| `spot_dist` | `double` | m | By how far |
| `spot_result` | `uint8_t` |  | Last answer taken (ig_spot_result_t) |
| `home_valid` | `bool` |  | home_hdg holds the heading of a ground start at this origin |
| `home_hdg` | `double` | deg | Heading of the last ground start at the origin |
| `pid` | `uint32_t` |  | This simulator's process ID (set by the loop), told to the IG |
| `own_sock` | `uintptr_t` |  | Owner port socket while this link holds the IG |
| `own_port` | `uint16_t` |  | The IG's owner port on this computer |
| `own` | `bool` |  | This simulator holds the IG on this computer |
| `own_wait` | `bool` |  | The holder was asked to let go: no frames until it did or IG_OWNER_WAIT_S |
| `own_t0` | `double` |  | Wall time of that request |
| `own_try_t` | `double` |  | Wall time of the next attempt to take the owner port |
| `taken` | `bool` |  | Another simulator took the IG from this one |
| `taken_port` | `uint16_t` |  | Its web server port |
| `taken_pid` | `uint32_t` |  | Its process ID |
| `quitting` | `bool` |  | The IG asked to quit: its menu no longer pauses |
| `paused` | `bool` |  | (simulation state given to ig_host_poll) |
| `speed` | `double` |  | (simulation state given to ig_host_poll) |
| `now_s` | `double` |  | Wall time of the present poll or message |

#### `sim/lidar.h`

**`lid_scene_t`**: The scene of one scan, latched at its frame sync.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `view` | `cam_view_t` |  | Where the lidar is and how it is turned (as built) |
| `obst` | `sim_obst_t[HAL_OBST_MAX]` |  | Obstacles of the world, the hidden ones included |
| `n_obst` | `uint8_t` |  | Obstacles used |
| `ob_c0` | `int[HAL_OBST_MAX]` |  | Columns that may show each obstacle (c1 &lt; c0: none) |
| `ob_c1` | `int[HAL_OBST_MAX]` |  | Columns that may show each obstacle (c1 &lt; c0: none) |
| `ob_r0` | `int[HAL_OBST_MAX]` |  | Rows that may show it |
| `ob_r1` | `int[HAL_OBST_MAX]` |  | Rows that may show it |
| `sun` | `double[AX_N]` |  | Unit vector to the sun: north, east, down |
| `sun_el` | `double` | rad | Sun elevation |
| `sigma` | `double` |  | Extinction at 1.55 um, 1/m |
| `bg` | `double` |  | Background light, 1: a clear noon |
| `rain` | `double` |  | Rain 0..1 |
| `r_max` | `double` | m | Range beyond which nothing can give an echo |

**`sim_lidar_t`**: The obstacle lidar.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `enabled` | `bool` |  | Switched on (`lidar on`, the default): powered with the vision computer |
| `on` | `bool` |  | Powered now |
| `fault` | `uint8_t` |  | lid_fault_t |
| `busy` | `bool` |  | A scan is being drawn |
| `phase` | `uint32_t` |  | Steps since its sync |
| `col` | `int` |  | Next column to draw |
| `scene` | `lid_scene_t` |  | Its latched scene |
| `beam` | `hal_vis_beam_t[2][LID_ROWS*LID_COLS]` |  | Delivered scan and scan in work |
| `cur` | `uint8_t` |  | Index of the delivered scan |
| `seq` | `uint32_t` |  | Scans taken since power-on |
| `t_us` | `uint64_t` | us | Sync of the scan in work, simulation time |
| `rng` | `uint32_t` |  | Noise generator of the scan in work |
| `d_seq` | `uint32_t` |  | Its counter (0: none yet) |
| `d_t_us` | `uint64_t` | us | Its sync, simulation time |
| `d_sigma` | `double` |  | Extinction the lidar measured, 1/m |
| `d_bg` | `double` |  | Background it measured |
| `d_bit` | `uint8_t` |  | Its built-in test result (0: passed) |
| `d_valid` | `bool` |  | It was delivered (not failed) |
| `d_echoes` | `uint32_t` |  | Beams with an echo |
| `d_obst` | `uint32_t` |  | Beams whose first echo is an obstacle of the world |
| `d_wire` | `uint32_t` |  | Beams whose first echo is a wire |
| `d_rain` | `uint32_t` |  | Beams whose first echo is a rain drop |
| `n_echoes` | `uint32_t` |  | The same, being counted for the scan in work |
| `n_obst` | `uint32_t` |  | The same, being counted for the scan in work |
| `n_wire` | `uint32_t` |  | The same, being counted for the scan in work |
| `n_rain` | `uint32_t` |  | The same, being counted for the scan in work |
| `work_ms` | `double` | ms | Processor time of the scan in work (status) |
| `scan_ms` | `double` | ms | Processor time the last scan took (status) |

#### `sim/mon_host.h`

**`mon_unit_t`**: One lane's monitor computer.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `mon` | `mon_t` |  | The monitor's software data |
| `io` | `mon_io_t` |  | Its device registers |
| `powered` | `bool` |  | Powered (with its lane) |
| `ticks` | `uint32_t` |  | Simulator steps since its last frame |
| `fault` | `uint8_t` |  | mon_host_fault_t |
| `closed` | `bool` |  | Relay contact closed (latching: kept without power) |
| `wdg_ok` | `bool` |  | Its watchdog has not bitten |
| `wdg_last` | `uint8_t` |  | Watchdog output at the last frame |
| `wdg_same` | `uint32_t` |  | Frames without a toggle |
| `osc` | `double` |  | Oscillator count, fractional |
| `log_seen` | `uint16_t` |  | Fault records already shown as events |
| `tx_seen` | `uint8_t` |  | Status frames already sent |
| `frozen` | `uint8_t[HAL_ACTS][MON_TAP_BYTES]` |  | Tap frames kept for the "frozen" failure |
| `e_prev` | `double[MON_AXES]` |  | Measurement: meas - center of the last frame |
| `e_have` | `bool[MON_AXES]` |  | Measurement: e_prev is from a checked frame |

**`mon_host_stats_t`**: Margins measured since the last mon_host_stats_take(), over every monitor of every world.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `peak` | `double[MON_AXES]` |  | Largest deviation as a share of the band edge on its side |
| `rate` | `double[MON_AXES]` |  | Largest change of the deviation in a frame as a share of MON_RATE_MAX |
| `count` | `unsigned[MON_AXES]` |  | Largest confirmation count |
| `trips` | `unsigned` |  | Trips |
| `first` | `char[MONH_STATS_LINE]` |  | The first trip: lane, axis, reason, time |

#### `sim/noise.h`

**`nz_rng_t`**: One random stream: xorshift64\* with a cached second Gaussian (polar method).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `s` | `uint64_t` |  | Generator state (never 0) |
| `spare` | `double` |  | Second Gaussian of the last pair |
| `have_spare` | `bool` |  | spare is valid |

**`nz_biquad_t`**: Second-order IIR section (direct form I).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `b0` | `double` |  | Coefficients (a0 = 1) |
| `b1` | `double` |  | Coefficients (a0 = 1) |
| `b2` | `double` |  | Coefficients (a0 = 1) |
| `a1` | `double` |  | Coefficients (a0 = 1) |
| `a2` | `double` |  | Coefficients (a0 = 1) |
| `x1` | `double` |  | Past inputs and outputs |
| `x2` | `double` |  | Past inputs and outputs |
| `y1` | `double` |  | Past inputs and outputs |
| `y2` | `double` |  | Past inputs and outputs |
| `primed` | `bool` |  | State initialised to the first input |

#### `sim/obstacles.h`

**`sim_obst_t`**: One obstacle of the world.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `id` | `uint16_t` |  | Number shown to the user (1 and up, not reused until a clear) |
| `shape` | `uint8_t` |  | obs_shape_t |
| `group` | `uint8_t` |  | Channel number (0: not part of a channel) |
| `lat` | `double` | deg WGS84 | Centre |
| `lon` | `double` | deg WGS84 | Centre |
| `half_len` | `double` | m | Half length along the heading (cylinder: radius) |
| `half_wid` | `double` | m | Half width across the heading (cylinder: radius) |
| `hdg` | `double` | deg | Heading of the length axis from the simulator's north (0 to 360) |
| `bottom_msl` | `double` | m | Bottom above mean sea level |
| `top_msl` | `double` | m | Top above mean sea level |
| `n` | `double` | m | Centre in the simulator frame for the present origin |
| `e` | `double` | m | Centre in the simulator frame for the present origin |
| `bottom` | `double` | m | Bottom and top above the origin's elevation |
| `top` | `double` | m | Bottom and top above the origin's elevation |
| `ground` | `double` | m | Ground under the centre above the origin's elevation |
| `c` | `double` |  | Cosine and sine of the heading |
| `s` | `double` |  | Cosine and sine of the heading |
| `hidden` | `bool` |  | In the world (it is drawn, seen by the cameras and can be hit) but not sent to the flight computers with the route: they have to see it |

**`sim_channel_t`**: A channel: two walls along a centreline, with an optional roof.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `g` | `uint8_t` |  | Group number of its walls and roof (1 and up) |
| `roof` | `bool` |  | A roof spans the gap and the walls (a tunnel) |
| `lat1` | `double` | deg | Start of the centreline |
| `lon1` | `double` | deg | Start of the centreline |
| `lat2` | `double` | deg | End of the centreline |
| `lon2` | `double` | deg | End of the centreline |
| `gap` | `double` | m | Clear width between the walls |
| `thick` | `double` | m | Thickness of each wall |
| `bottom_msl` | `double` | m | Bottom of the walls above mean sea level |
| `top_msl` | `double` | m | Top of the walls and of the roof above mean sea level |
| `hidden` | `bool` |  | Its walls and roof are hidden obstacles (sim_obst_t hidden) |

**`obs_check_t`**: A scenario check and its result.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `kind` | `uint8_t` |  | obs_check_kind_t |
| `pending` | `bool` |  | Shown but not required: what it checks is not implemented yet |
| `radius` | `double` | m | Landing check: largest distance from the destination |
| `res` | `uint8_t` |  | obs_check_res_t |
| `text` | `char[OBS_TEXT]` |  | The result in words |

**`sim_obstacles_t`**: The obstacles of the world and what the aircraft did near them.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `o` | `sim_obst_t[HAL_OBST_MAX]` |  | Obstacles, the walls and roofs of channels included |
| `n` | `uint8_t` |  | Obstacles used |
| `ch` | `sim_channel_t[OBS_CHANNELS_MAX]` |  | Channels |
| `n_ch` | `uint8_t` |  | Channels used |
| `next_id` | `uint16_t` |  | Last obstacle number given |
| `know` | `bool` |  | The flight computers are sent the obstacles |
| `rev` | `uint32_t` |  | Changes to the set (the ground station redraws) |
| `up_rev` | `uint32_t` |  | rev of the set last uploaded with a route |
| `up_id` | `uint16_t[HAL_OBST_MAX]` |  | Obstacle numbers in the order last uploaded (the planner's obstacle index + 1 names them) |
| `n_up` | `uint8_t` |  | Obstacles last uploaded |
| `org_lat` | `double` |  | Origin the local values were worked out for |
| `org_lon` | `double` |  | Origin the local values were worked out for |
| `org_elev` | `double` |  | Origin the local values were worked out for |
| `org_ok` | `bool` |  | org_\* are set |
| `dir` | `char[OBS_PATH_TEXT]` |  | Folder of the saved sets |
| `sets` | `char[OBS_SETS_MAX][OBS_NAME_TEXT]` |  | Saved sets found in it |
| `n_sets` | `uint8_t` |  | Saved sets found |
| `step` | `uint32_t` |  | Steps since the last collision check |
| `period` | `uint32_t` |  | Steps between two checks now |
| `collided` | `bool` |  | The aircraft hit an obstacle since the start |
| `crashed` | `bool` |  | The aircraft crashed (an obstacle or anything else) since the start |
| `hit` | `char[OBS_TEXT]` |  | What happened |
| `hit_id` | `uint16_t` |  | Obstacle hit (0: none) |
| `closest` | `double` | m | Clearance from the aircraft to the closest obstacle (NaN: none) |
| `closest_id` | `uint16_t` |  | That obstacle (0: none) |
| `airborne` | `bool` |  | The aircraft has been airborne since the start |
| `checks` | `obs_check_t[OBS_CHECKS_MAX]` |  | Checks of the running scenario |
| `n_checks` | `uint8_t` |  | Checks used |

#### `sim/pad.h`

**`pad_raw_t`**: Raw controller state, normalised like the Gamepad API.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `ax` | `double[PAD_AX_COUNT]` |  | Sticks -1..1 (y positive down), triggers 0..1 |
| `buttons` | `uint32_t` |  | Bit i: button i (PAD_BTN_\*) pressed |

**`pad_cue_t`**: Voted tactile cue as seen by the inceptor (from the lanes' HAL cue output).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `valid` | `bool` |  | Cue valid |
| `stop` | `double` | 0..1 | Collective soft stop (1 none) |
| `detent` | `double` | 0..1 | Collective detent (negative none) |
| `shaker` | `double` | 0..1 | Shaker level |
| `src` | `uint8_t` |  | Shaker sources (HAL_CUE_SRC_\*) |
| `stop_src` | `uint8_t` |  | Soft-stop limit (HAL_CUE_STOP_\*) |
| `oei` | `bool` |  | Soft stop at the OEI limits |

**`pad_map_t`**: Mapping state.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `lon` | `double` |  | Inceptors (cyclic -1..1, lever 0..1, pedals -1..1) |
| `lat` | `double` |  | Inceptors (cyclic -1..1, lever 0..1, pedals -1..1) |
| `coll` | `double` |  | Inceptors (cyclic -1..1, lever 0..1, pedals -1..1) |
| `ped` | `double` |  | Inceptors (cyclic -1..1, lever 0..1, pedals -1..1) |
| `active` | `bool` |  | The controller has control |
| `have_ref` | `bool` |  | ref holds the resting axes |
| `ref` | `double[PAD_AX_STICKS]` |  | Stick axes when another source took control |
| `prev` | `uint32_t` |  | Buttons in the last step |
| `fresh` | `bool` |  | Next step is the first with this controller |
| `down_t` | `double` | s | Time D-pad down has been held |
| `down_done` | `bool` |  | The hold acted (or the button was held at connect) |
| `backup_t` | `double` | s | Time Create [View] has been held |
| `backup_done` | `bool` |  | That hold acted (or the button was held at connect) |
| `rbrk_t` | `double` | s | Time L3 has been held |
| `rbrk_done` | `bool` |  | That hold acted (or the button was held at connect) |
| `in_detent` | `bool` |  | Lever in the detent band in the last step |
| `r1_look` | `bool` |  | R1 is held and the right stick has moved: a look, not a tap |
| `rx_hold` | `double` |  | Right stick x when R1 went down (held for the pedals) |

**`pad_map_out_t`**: Mapping result of one step.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `act` | `bool[PAD_ACT_COUNT]` |  | Actions |
| `took_control` | `bool` |  | The controller took control in this step |
| `detent_click` | `bool` |  | The lever entered the detent band |
| `stop_push` | `double` | 0..1 | How far the lever is pushed into the soft stop |
| `look_x` | `double` |  | R1 held: right stick after the dead zone, -1..1 (y up positive): the image generator's camera turns; 0 otherwise |
| `look_y` | `double` |  | R1 held: right stick after the dead zone, -1..1 (y up positive): the image generator's camera turns; 0 otherwise |

**`pad_hin_t`**: Inputs of the feedback model (from the simulation).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `acc` | `double[PAD_VEC]` | m/s^2 | Specific force, body axes |
| `nr` | `double` | fraction of 100 % | Rotor speed |
| `tas` | `double` | m/s | True airspeed |
| `gs` | `double` | m/s | Ground speed |
| `hdot` | `double` | m/s up | Vertical speed |
| `ct_sigma` | `double` |  | Blade loading CT / solidity |
| `mu` | `double` |  | Advance ratio |
| `turb_vel` | `double[PAD_VEC]` | m/s | Turbulence and gust velocity |
| `wow` | `bool` |  | Skids loaded |
| `crashed` | `bool` |  | Crash |
| `n1` | `double[PAD_ENGINES]` | % | Gas generator speed |
| `lit` | `bool[PAD_ENGINES]` |  | Combustion |
| `eng_on` | `bool[PAD_ENGINES]` |  | Engine switch not OFF |
| `vib_1r` | `double` |  | Drive-train vibration, in/s (HUMS signals or own estimate) |
| `vib_nr` | `double` |  | Drive-train vibration, in/s (HUMS signals or own estimate) |
| `vib_tr` | `double` |  | Drive-train vibration, in/s (HUMS signals or own estimate) |
| `tr_drive_fail` | `bool` |  | Tail rotor drive failed |
| `hyd_fail` | `bool[PAD_HYD]` |  | Hydraulic systems failed |
| `act_jam` | `bool` |  | A servo jammed |
| `cue` | `pad_cue_t` |  | Voted tactile cue |
| `stop_push` | `double` | 0..1 | Lever pushed into the soft stop (mapping) |
| `detent_click` | `bool` |  | Lever entered the detent (mapping) |
| `master_warning` | `bool` |  | MASTER WARNING lit |
| `master_caution` | `bool` |  | MASTER CAUTION lit |
| `lane_engaged` | `bool[PAD_LANES]` |  | Servo engage relays of lanes A, B, C |
| `ap_engaged` | `bool` |  | An autopilot mode is engaged |
| `test` | `bool` |  | Play the test pattern now |

**`pad_trig_t`**: A trigger effect.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `data` | `uint8_t[PAD_TRIG_BYTES]` |  | DualSense effect block (mode first) |
| `desc` | `char[PAD_TEXT_LEN]` |  | Description (ground station) |

**`pad_hout_t`**: Feedback output.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `lo` | `double` | 0..1 | Rumble levels after the intensity |
| `hi` | `double` | 0..1 | Rumble levels after the intensity |
| `fx` | `double[PAD_FX_COUNT]` |  | Level of each effect before the intensity (ground station) |
| `trig` | `pad_trig_t[PAD_TRIGGERS]` |  | Left and right trigger effects |
| `trig_rumble` | `double[PAD_TRIGGERS]` | 0..1 | Trigger rumble for controllers without adaptive triggers |
| `rgb` | `uint8_t[PAD_RGB]` |  | Lightbar |
| `player` | `uint8_t` |  | Player LEDs (bits 0..4) |
| `mute` | `bool` |  | Mute LED |
| `pattern` | `int` |  | Pattern playing (PAD_PAT_\*), -1 none |

**`pad_play_t`**: A playing pattern.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `id` | `int` |  | PAD_PAT_\*, -1 free |
| `t` | `double` | s | Time into it |
| `gain` | `double` |  | Level factor |

**`pad_settings_t`**: Feedback settings.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `intensity` | `double` | 0..1 | Master intensity |
| `fx` | `bool[PAD_FX_COUNT]` |  | Effect switches |
| `out` | `bool[PAD_OUT_COUNT]` |  | Output switches |
| `coll_mode` | `int` |  | PAD_COLL_\* |
| `pedal_feel` | `int` | 1..8 | Pedal trigger resistance, 0 off |
| `calm` | `uint8_t[PAD_RGB]` |  | Lightbar colour without alerts |
| `native` | `bool` |  | Use the native controller |
| `select` | `char[PAD_NAME_LEN]` |  | Preferred controller name ("" first found) |

**`pad_haptics_t`**: Feedback model state.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `az_prev` | `double` |  | Accelerations in the last step |
| `ay_prev` | `double` |  | Accelerations in the last step |
| `az_hp` | `double` |  | High-passed accelerations |
| `ay_hp` | `double` |  | High-passed accelerations |
| `seat_lo` | `double` |  | Seat envelopes |
| `seat_hi` | `double` |  | Seat envelopes |
| `psi` | `double` | rad | Rotor azimuth |
| `noise` | `double[PAD_NOISES]` |  | Filtered noise (buffet) |
| `rng` | `uint32_t` |  | Noise generator |
| `turb_prev` | `double[PAD_VEC]` |  | Turbulence velocity in the last step |
| `turb_env` | `double` |  | Turbulence envelope |
| `t` | `double` | s | Time |
| `click_t` | `double` | s | Time left of the detent click |
| `td` | `double` |  | Touchdown bump envelope |
| `init` | `bool` |  | Previous values held |
| `wow_prev` | `bool` |  |  |
| `crashed_prev` | `bool` |  |  |
| `tr_prev` | `bool` |  |  |
| `jam_prev` | `bool` |  |  |
| `test_prev` | `bool` |  |  |
| `hyd_prev` | `bool[PAD_HYD]` |  |  |
| `lit_prev` | `bool[PAD_ENGINES]` |  |  |
| `hdot_prev` | `double` |  | Vertical speed in the last airborne step |
| `play` | `pad_play_t[PAD_PAT_SLOTS]` |  |  |

**`pad_dev_t`**: A controller found by the backend.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `id` | `uint32_t` |  | Backend identifier |
| `name` | `char[PAD_NAME_LEN]` |  | Name |
| `type` | `char[PAD_TEXT_LEN]` |  | Type (PS5, PS4, XBOX, ...) |

**`pad_open_t`**: Capabilities and connection of the open controller.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `open` | `bool` |  | A controller is open |
| `dev` | `pad_dev_t` |  | Which |
| `conn` | `char[PAD_TEXT_LEN]` |  | Connection (usb, bluetooth) |
| `rumble` | `bool` |  | Capabilities (ds5: adaptive triggers, mute LED) |
| `rgb` | `bool` |  | Capabilities (ds5: adaptive triggers, mute LED) |
| `player` | `bool` |  | Capabilities (ds5: adaptive triggers, mute LED) |
| `trig_rumble` | `bool` |  | Capabilities (ds5: adaptive triggers, mute LED) |
| `ds5` | `bool` |  | Capabilities (ds5: adaptive triggers, mute LED) |

#### `sim/pad_sim.h`

**`pad_req_t`**: Requests to the simulator main loop.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `pause_toggle` | `bool` |  | OPTIONS pressed |

#### `sim/pad_tables.h`

**`pad_step_t`**: One step of a rumble pattern.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `s` | `double` | s | Duration |
| `lo` | `double` | 0..1 | Low-frequency motor level |
| `hi` | `double` | 0..1 | High-frequency motor level |

**`pad_pattern_def_t`**: A rumble pattern.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `name` | `const char *` |  | Name (ground station) |
| `steps` | `const pad_step_t *` |  | Steps |
| `n` | `int` |  | Number of steps |

#### `sim/route_plan_types.h`

**`plan_profile_t`**: A stretch of the planned vertical profile against the terrain under it.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `done` | `bool` |  | Checked: the terrain grids hold the stretch |
| `margin` | `double` | m | Least height of the profile above the surface the terrain must stay under (negative: terrain in the way) |
| `at_km` | `double` |  | Where: km from the departure (climb-out) or from the landing point (descent) |
| `terrain` | `double` | m above mean sea level | The terrain there |
| `alt` | `double` | m above mean sea level | The profile there |
| `len_km` | `double` |  | Length of the stretch checked, km |

**`plan_perf_t`**: One flight condition trimmed on the helicopter model.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `done` | `bool` |  | Computed |
| `trim` | `bool` |  | The model holds the condition |
| `alt` | `double` | m above mean sea level | Altitude |
| `tas` | `double` | m/s | True airspeed |
| `vs` | `double` | m/s | Vertical speed |
| `torque` | `double` | % | Torque of each engine |
| `power_kw` | `double` | kW | Shaft power required, both engines |
| `avail_kw` | `double` | kW | Power available at the engine limits there, both engines |
| `margin` | `double` | % of the power available | Power margin (negative: not enough) |
| `ff_kgh` | `double` | kg/h | Fuel flow, both engines |

**`plan_fuel_t`**: The fuel of a route.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `done` | `bool` |  | Computed: every condition it needs was trimmed |
| `taxi_kg` | `double` | kg | Start, taxi and take-off allowance |
| `trip_kg` | `double` | kg | The en-route legs: cruise at the planned speed and level in the forecast wind, and the extra of the climbs |
| `app_kg` | `double` | kg | The leg to the landing point, the hover and the landing |
| `reserve_kg` | `double` | kg | Final reserve: FMS_FUEL_RESERVE_S at the last cruise's fuel flow |
| `required_kg` | `double` | kg | The four together |
| `onboard_kg` | `double` | kg | Usable fuel on board now |
| `margin_kg` | `double` | kg | On board less required (negative: short) |
| `landing_kg` | `double` | kg | Usable fuel at the landing as planned |
| `time_s` | `double` | s | Flight time planned |
| `reserve_min` | `double` |  | The final reserve as a time, min |
| `ok` | `bool` |  | Done and not short |

**`plan_leg_t`**: One leg: from the waypoint before (the aircraft for the first) to waypoint k.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `len_m` | `double` | m | Length |
| `course` | `double` | deg | Course in the simulator's frame |
| `spd` | `double` | m/s | Ground speed planned |
| `level` | `double` | m above mean sea level | Altitude it is flown at |
| `entry` | `double` | m above mean sea level | Altitude it is entered at |
| `level_land` | `double` | m above mean sea level | Altitude of its end waypoint (the landing point's on the landing leg) |
| `land` | `bool` |  | The leg to the landing point: the approach, no en-route minimum |
| `cover` | `double` | 0..1 | Part of its corridor the terrain grids hold |
| `has_msa` | `bool` |  | A minimum safe altitude could be given (corridor covered, not the approach) |
| `terrain` | `double` | m above mean sea level | Highest terrain of the piece that sets the minimum |
| `t_n` | `double` | m north and east of the origin | Where it is |
| `t_e` | `double` | m north and east of the origin | Where it is |
| `t_lat` | `double` | deg | The same |
| `t_lon` | `double` | deg | The same |
| `mountainous` | `bool` |  | That piece is in a mountainous area |
| `clearance` | `double` | m | Clearance added there |
| `msa` | `double` | m above mean sea level | Minimum safe altitude |
| `low` | `bool` |  | Flown or entered below it |
| `climb_m` | `double` | m | Distance flown climbing from the entry altitude to the level |
| `climb_short` | `bool` |  | That is more than the leg |
| `cruise` | `plan_perf_t` |  | Cruise at the level and the planned speed |
| `fuel_kg` | `double` |  | Fuel of the leg, kg (cruise for its length, and the extra of its climb) |

**`route_plan_t`**: The plan of a route.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `token` | `uint32_t` |  | Number given with the request (the ground station matches its plan) |
| `valid` | `bool` |  | A plan was made |
| `n` | `uint8_t` |  | Legs (waypoints of the route) |
| `leg` | `plan_leg_t[HAL_ROUTE_MAX]` |  |  |
| `dist_m` | `double` | m | Length of the route |
| `terrain` | `bool` |  | Any terrain grid is loaded |
| `covered` | `bool` |  | Every en-route leg has its minimum (the grids hold its corridor) |
| `safe` | `bool` |  | Covered, and no leg flown or entered below its minimum |
| `worst` | `int` |  | The leg farthest below its minimum, -1: none |
| `short_m` | `double` | m | By how much |
| `msa_max` | `double` | m above mean sea level | The highest minimum of the route |
| `climb` | `plan_profile_t` |  | Climb-out from the departure |
| `descent` | `plan_profile_t` |  | Descent and approach to the landing point |
| `ga_done` | `bool` |  | The go-around terrain minimum was found: the grids hold its area |
| `ga_msa` | `double` |  | Go-around terrain minimum, m above mean sea level (sent as the landing point's minimum safe altitude, HLR-FCS-343) |
| `ga_terrain` | `double` | m above mean sea level | Highest terrain under the racetracks |
| `ga_half_m` | `double` | m | Half width of the area checked either side of the final |
| `climb_grad` | `double` |  | Climb gradient planned on the first leg, m/m: the FMS's climb rate over its climb speed (the leg's speed when that is lower) |
| `mass_kg` | `double` | kg | Mass the performance was computed at |
| `oat_c` | `double` | deg C | Air temperature at the field |
| `hover_dep` | `plan_perf_t` |  | Hover out of ground effect at the departure |
| `hover_dest` | `plan_perf_t` |  | The same at the landing point |
| `climb_low` | `plan_perf_t` |  | Climb at the FMS's rate and climb speed leaving the departure |
| `climb_top` | `plan_perf_t` |  | The same arriving at the highest level |
| `climb_spd` | `double` | m/s | Ground speed of the climb on the first leg |
| `fuel` | `plan_fuel_t` |  | Fuel required against the fuel on board |
| `perf_ok` | `bool` |  | Every condition trims with at least RPL_MARGIN_MIN of power margin |
| `spd_ok` | `double` |  | When the cruise or the climb does not: the highest ground speed, in steps of RPL_SPD_STEP below the fastest leg's, at which the cruise at the lowest and at the highest level and the climb to the highest do, m/s (0: none, or not needed) |

#### `sim/scenario.h`

**`scn_event_t`**: A command at a time after the release (t2 > t: a random time in t..t2).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `t` | `double` | s | Time after the aircraft release |
| `t2` | `double` | s | Latest time; when larger than t the command runs at a random time in t..t2 |
| `cmd` | `char[SCN_CMD]` |  | Simulator command |

**`scenario_t`**: One scenario.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `id` | `char[SCN_ID_TEXT]` |  | File name without the extension |
| `name` | `char[SCN_NAME_TEXT]` |  | Title |
| `category` | `char[SCN_CATEGORY_TEXT]` |  | Group in the ground station |
| `desc` | `char[SCN_DESC_TEXT]` |  | What happens and what to do |
| `order` | `int` |  | Position in its category (default 50) |
| `start` | `heli_start_t` |  | Start condition |
| `n_env` | `int` |  | env, geo and obs lines (before the start) |
| `env` | `char[SCN_LINES][SCN_CMD]` |  | Setup commands run before the start (env and geo lines) |
| `n_checks` | `int` |  | Checks of the outcome |
| `checks` | `obs_check_t[OBS_CHECKS_MAX]` |  |  |
| `n_ev` | `int` |  | Commands after the release |
| `ev` | `scn_event_t[SCN_LINES]` |  | Timed commands after the release |

#### `sim/sensors.h`

**`noise_cfg_t`**: Settings.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `level` | `uint8_t` |  | nz_level_t |
| `scale` | `double[NZ_COUNT]` |  | Per-group multiplier (1 = as the level says) |
| `seed` | `uint32_t` |  | Base seed |

**`sens_lane_t`**: One lane's sensors. Values named u_\* are unit constants drawn once per seed (N(0,1) or U(-1,1)); random processes are kept normalised (unit sigma) and scaled at the output, so a change of level takes effect at once.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `rng` | `nz_rng_t[NZ_COUNT]` |  | Run-time random streams |
| `next` | `double[NZ_COUNT]` | s | Next output sample of the held sensors |
| `u_imu_sf` | `double[IMU_CH_N]` |  | (unit constants) |
| `u_imu_mis` | `double[IMU_MIS_N]` |  | (unit constants) |
| `u_imu_tc` | `double[IMU_CH_N]` |  | (unit constants) |
| `u_mount_gain` | `double` |  | (unit constants) |
| `u_mount_phase` | `double` |  | (unit constants) |
| `u_ahrs_dev` | `double[HDG_DEV_N]` |  | (unit constants) |
| `u_ahrs_k` | `double` |  | (unit constants) |
| `u_ps_lag` | `double` |  | (unit constants) |
| `u_ps_pe` | `double` |  | (unit constants) |
| `u_ps_side` | `double` |  | (unit constants) |
| `u_ps_bias` | `double` |  | (unit constants) |
| `u_ps_tc` | `double` |  | (unit constants) |
| `u_dw_ps` | `double` |  | (unit constants) |
| `u_dp0` | `double` |  | (unit constants) |
| `u_pt_pe` | `double` |  | (unit constants) |
| `u_dw_v` | `double` |  | (unit constants) |
| `u_tat_cal` | `double` |  | (unit constants) |
| `u_mag_hard` | `double[AX_N]` |  | (unit constants) |
| `u_mag_soft` | `double[SOFT_N]` |  | (unit constants) |
| `u_ra_sf` | `double` |  | (unit constants) |
| `u_ra_off` | `double` |  | (unit constants) |
| `u_gn_lat` | `double` |  | (unit constants) |
| `u_tot_tau` | `double[HAL_ENGINES]` |  | (unit constants) |
| `u_tot_cal` | `double[HAL_ENGINES]` |  | (unit constants) |
| `u_tot_cjc` | `double[HAL_ENGINES]` |  | (unit constants) |
| `u_tq_off` | `double[HAL_ENGINES]` |  | (unit constants) |
| `u_inc_off` | `double[INC_N]` |  | (unit constants) |
| `u_hyd_off` | `double[HAL_HYD]` |  | (unit constants) |
| `u_bus_off` | `double` |  | (unit constants) |
| `u_bay_rise` | `double` |  | (unit constants) |
| `imu_to` | `double[IMU_CH_N]` |  | Turn-on biases (normalised) |
| `ahrs_lvl` | `double[AX_H]` |  | Levelling errors, roll and pitch (normalised) |
| `imu_bi` | `double[IMU_CH_N]` |  | (processes) |
| `imu_rrw` | `double[IMU_CH_N]` |  | (processes) |
| `imu_lp` | `nz_biquad_t[IMU_CH_N]` |  | (processes) |
| `imu_slow_next` | `double` |  | (processes) |
| `ahrs_gm` | `double[AX_N]` |  | (processes) |
| `ahrs_dyn` | `double[AX_H]` |  | (processes) |
| `ahrs_out` | `hal_ahrs_t` |  | (processes) |
| `ps_line` | `double` |  | Pressures at the transducers (after the line lags), Pa |
| `pt_line` | `double` |  | Pressures at the transducers (after the line lags), Pa |
| `dw_ps` | `double` |  | Downwash and water-in-line processes (normalised) |
| `dw_v` | `double` |  | Downwash and water-in-line processes (normalised) |
| `water` | `double` |  | Downwash and water-in-line processes (normalised) |
| `ice` | `double` |  | Pitot ice blockage 0..1 |
| `tat_f` | `double` | deg C | TAT probe sensing element temperature |
| `air_primed` | `bool` |  | (processes) |
| `ps_frozen` | `double` |  | Pressures trapped by a blockage, Pa |
| `pt_frozen` | `double` |  | Pressures trapped by a blockage, Pa |
| `air_out` | `hal_air_t` |  | (processes) |
| `mag_elec` | `double[AX_N]` |  | (processes) |
| `mag_out` | `hal_mag_t` |  | (processes) |
| `ra_out` | `hal_radalt_t` |  | (processes) |
| `ra_ok` | `bool` |  | (processes) |
| `ra_drop_until` | `double` |  | (processes) |
| `gn_rx` | `double[AX_N]` |  | (processes) |
| `gn_mp` | `double[AX_N]` |  | (processes) |
| `gn_out` | `hal_gnss_t` |  | (processes) |
| `gn_pend` | `hal_gnss_t` |  | (processes) |
| `gn_release` | `double` |  | (processes) |
| `gn_pending` | `bool` |  | (processes) |
| `gn_ok` | `bool` |  | (processes) |
| `gn_fix` | `bool` |  | A fix has been output since power-on (no fix: invalid) |
| `gn_epoch_seen` | `uint32_t` |  | (processes) |
| `gn_outage_until` | `double` |  | (processes) |
| `gn_next_outage` | `double` |  | (processes) |
| `tot_f` | `double[HAL_ENGINES]` |  | (processes) |
| `tot_primed` | `bool` |  | (processes) |
| `eng_out` | `hal_engine_sens_t[HAL_ENGINES]` |  | (processes) |
| `hyd_out` | `double[HAL_HYD]` |  | (processes) |
| `bus_out` | `double` | V | Error of the supply voltage measurement |
| `emi_until` | `double[INC_N]` |  | (processes) |
| `emi_val` | `double[INC_N]` |  | (processes) |
| `t_bay` | `double` |  | (processes) |
| `t_imu` | `double` |  | (processes) |
| `next_thermal` | `double` |  | (processes) |
| `overtemp` | `double` | deg C | Extra IMU temperature of the over-temperature fault |
| `powered` | `bool` |  | Sensor power (follows the lane power switch) |
| `f_pitot` | `uint8_t` |  | (injected raw-sensor faults) |
| `f_static` | `uint8_t` |  | (injected raw-sensor faults) |
| `f_tat` | `uint8_t` |  | (injected raw-sensor faults) |
| `f_mag` | `uint8_t` |  | (injected raw-sensor faults) |
| `f_imu` | `uint8_t` |  | (injected raw-sensor faults) |
| `f_pitot_new` | `bool` |  | (injected raw-sensor faults) |
| `f_static_new` | `bool` |  | (injected raw-sensor faults) |
| `f_tat_new` | `bool` |  | (injected raw-sensor faults) |
| `f_mag_new` | `bool` |  | (injected raw-sensor faults) |
| `tat_frozen` | `double` |  | (injected raw-sensor faults) |
| `mag_frozen` | `hal_mag_t` |  | (injected raw-sensor faults) |
| `btn_t` | `double[SENS_BTN_EDGES]` |  | (buttons) |
| `btn_b` | `uint32_t[SENS_BTN_EDGES]` |  | (buttons) |
| `n_btn` | `uint8_t` |  | (buttons) |

**`sens_world_t`**: Sensor environment shared by the lanes, and the settings.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `cfg` | `noise_cfg_t` |  |  |
| `rng` | `nz_rng_t` |  | Common stream (environment) |
| `t` | `double` | s | Time of the last common update |
| `rotor_az` | `double` | rad | Main-rotor azimuth |
| `s1` | `double` |  | sin and cos of 1, 4 and 8 times the azimuth |
| `c1` | `double` |  | sin and cos of 1, 4 and 8 times the azimuth |
| `s4` | `double` |  | sin and cos of 1, 4 and 8 times the azimuth |
| `c4` | `double` |  | sin and cos of 1, 4 and 8 times the azimuth |
| `s8` | `double` |  | sin and cos of 1, 4 and 8 times the azimuth |
| `c8` | `double` |  | sin and cos of 1, 4 and 8 times the azimuth |
| `a4` | `double` | g | 4/rev vertical vibration amplitude (environment gain applied) |
| `a1` | `double` |  | 1/rev imbalance factor (environment gain and NR applied) |
| `vib_mod` | `double` |  | Amplitude modulation (normalised) |
| `trem_ph` | `double` |  | Tremor phase (rad), frequency wander and modulation (normalised) |
| `trem_f` | `double` |  | Tremor phase (rad), frequency wander and modulation (normalised) |
| `trem_mod` | `double` |  | Tremor phase (rad), frequency wander and modulation (normalised) |
| `gn_common` | `double[AX_N]` |  | GNSS common-mode error (normalised) |
| `gn_next_epoch` | `double` | s | Next GNSS epoch |
| `gn_epoch_t` | `double` | s | Time of the last epoch |
| `gn_epoch` | `uint32_t` |  | Epoch counter |
| `gn_truth` | `double[GN_TRUTH_N]` |  | Truth at the last epoch: N, E, alt, vN, vE, vD |
| `gn_agl` | `double` | m | Height above ground at the last epoch |
| `ah` | `double[AX_H]` | m/s^2 | Smoothed horizontal acceleration, heading frame (fwd, right) |
| `vel_prev` | `double[AX_H]` | m/s | NED horizontal velocity at the last step |
| `uair` | `double` | m/s | Airspeed along the body x axis (this step) |
| `beta` | `double` | rad | Sideslip (this step) |
| `moisture` | `bool` |  | Visible moisture at the aircraft (cloud or rain) |
| `primed` | `bool` |  | Common state initialised |
| `lane` | `sens_lane_t[HAL_LANES]` |  | Per-lane sensors |

#### `sim/server.h`

**`server_cb_t`**: Callbacks from server_poll.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `on_open` | `void (*)(void *ctx, int client)` |  | WebSocket opened |
| `on_text` | `void (*)(void *ctx, int client, const char *text)` |  | Text message received |
| `ctx` | `void *` |  | Passed to the callbacks |
| `on_app` | `int (*)(void *ctx, const char *method, const char *body, char *out, size_t out_size)` |  | A request to the app endpoint (SRV_APP_URL) from this computer: write the JSON answer to out and return the HTTP status. NULL: the endpoint answers 503 |

#### `sim/terrain.h`

**`terrain_patch_t`**: A further grid for the same origin (a patch along a route).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `offset` | `double` |  | Added to its stored heights (file elev - origin elevation in use) |
| `spacing` | `double` | m | Grid spacing |
| `n0` | `double` | m | Position of grid point (0, 0) |
| `e0` | `double` | m | Position of grid point (0, 0) |
| `nx` | `int` |  | Columns (east) and rows (north) |
| `ny` | `int` |  | Columns (east) and rows (north) |
| `h` | `float *` |  | Heights, row-major, row 0 south (owned, malloc) |

**`terrain_dir_report_t`**: What terrain_load_dir found and loaded.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `found` | `int` |  | Grid files made for the origin |
| `loaded` | `int` |  | Of them loaded |
| `refused` | `int` |  | Of them not loaded: unreadable, or over the limits |
| `skipped` | `int` |  | Files in the folder that are no grids (corrupt or unreadable) |
| `err` | `char[TERRAIN_FIND_PATH_LEN]` |  | The first refusal ("" without) |

**`terrain_t`**: A terrain grid, or flat ground when not loaded.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `loaded` | `bool` |  | A grid is present |
| `lat` | `double` | deg | Origin the grid was made for |
| `lon` | `double` | deg | Origin the grid was made for |
| `elev` | `double` | m above MSL | Elevation the stored heights are relative to |
| `offset` | `double` |  | Added to every stored height (file elev - origin elevation in use) |
| `spacing` | `double` | m | Grid spacing |
| `n0` | `double` | m | Position of grid point (0, 0) |
| `e0` | `double` | m | Position of grid point (0, 0) |
| `nx` | `int` |  | Columns (east) and rows (north) |
| `ny` | `int` |  | Columns (east) and rows (north) |
| `h` | `float *` |  | Heights, row-major, row 0 south (owned, malloc) |
| `h_min` | `double` | m | Lowest and highest height in the grid (with offset) |
| `h_max` | `double` | m | Lowest and highest height in the grid (with offset) |
| `path` | `char[TERRAIN_PATH_LEN]` |  | File it came from ("" when made in memory) |
| `corr` | `double` | m; 0 without an image generator | Added to every height: the image generator's ground minus this grid's under the aircraft (sim/ig_host.c, slewed in world_step) |
| `corr_on` | `bool` |  | corr is in use: the ground is the terrain path even without a grid |
| `patch` | `terrain_patch_t *` |  | Further grids for the origin, checked after this one (owned, malloc) |
| `n_patch` | `int` |  | Their number |
| `points` | `size_t` |  | Heights held in all the grids |

**`terrain_corridor_t`**: The ground in a corridor round a line (terrain_corridor).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `h_max` | `double` |  | Highest ground found, m above the origin's elevation (without the image generator's correction); 0 when nothing is covered |
| `h_min` | `double` | m | Lowest ground found |
| `n_max` | `double` | m north and east of the origin | Where the highest ground is |
| `e_max` | `double` | m north and east of the origin | Where the highest ground is |
| `samples` | `long` |  | Points of the corridor looked at |
| `covered` | `long` |  | Of them inside a grid: only these have a height |

#### `sim/terrain_job.h`

**`terrain_job_t`**: The job.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `state` | `tj_state_t` |  |  |
| `done` | `int` |  | Steps finished and in all (patches) |
| `total` | `int` |  | Steps finished and in all (patches) |
| `text` | `char[TJ_TEXT_LEN]` |  | The last line of progress, the result or the reason of a failure |
| `log` | `char[TJ_PATH_LEN]` |  | The tool's log file |
| `cmd` | `char[TJ_CMD_LEN]` |  | The command it was started with |
| `pos` | `long` |  | Bytes of the log read |
| `line` | `char[TJ_LINE_LEN]` |  | A line of the log being read |
| `line_n` | `size_t` |  | Its length so far |
| `handle` | `uintptr_t` |  | The process (a handle on Windows, the process number elsewhere) |
| `saw_done` | `bool` |  | The log holds the DONE line |
| `runs` | `uint32_t` |  | Jobs started |
| `lat` | `double` | deg | Origin the grids are for |
| `lon` | `double` | deg | Origin the grids are for |

#### `sim/vision_unit.h`

**`svu_link_t`**: One link to a lane: transmitter, wire and the monitor's decoding of it.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `tx` | `uint8_t[SVU_TX_BYTES]` |  | Bytes queued in the transmitter, oldest first |
| `tx_n` | `uint16_t` |  | Bytes queued |
| `fault` | `uint8_t` |  | svu_link_fault_t |
| `bytes` | `uint32_t` |  | Bytes put on the wire |
| `mon` | `hdlc_rx_t` |  | Monitor deframer |
| `good` | `uint32_t` |  | Reports the monitor decoded and accepted |
| `bad` | `uint32_t` |  | Frames the monitor refused (framing, address or vis_icd_decode) |
| `last_err` | `uint8_t` |  | vis_icd_result_t of the last refused report (0: framing or address) |
| `rpt` | `hal_vis_report_t` |  | Last accepted report |
| `rpt_us` | `uint64_t` | us | Simulation time it ended on the wire (0: none) |

**`sim_vision_t`**: The simulated vision unit.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `on` | `bool` |  | Powered |
| `running` | `bool` |  | AZOS started and not reset |
| `boots` | `uint32_t` |  | Starts since the simulator started |
| `boot_at_us` | `uint64_t` |  | Simulation time of the next start (after a reset) |
| `calib_fail` | `bool` |  | Injected: the calibration memory fails its check |
| `nav_fault` | `uint8_t[HAL_VIS_NAV_SOURCES]` |  | svu_nav_fault_t of each source |
| `nav_bias_deg` | `double[HAL_VIS_NAV_SOURCES]` | deg | Heading bias of SVU_NAV_HDG |
| `nav` | `hal_vis_nav_t[HAL_VIS_NAV_SOURCES]` |  | What each source's words carry now |
| `wdg_kicks_seen` | `uint32_t` |  | Watchdog services counted |
| `last_kick_us` | `uint64_t` |  | Simulation time of the last service |
| `host` | `azos_port_host_t` |  | Host processor port state |
| `port` | `azos_port_t` |  | Processor port |
| `os` | `azos_t` |  | The unit's AZOS instance |
| `hal` | `hal_vis_t` |  | Its HAL: k_ops and the world |
| `app` | `vis_app_t` |  | The vision application |
| `px` | `uint8_t[HAL_VIS_EYES][CAM_W*CAM_H]` |  | Frame grabber: the newest picture of each camera |
| `grab_seq` | `uint32_t[HAL_VIS_EYES]` |  | Its frame counter (0: none) |
| `grab_us` | `uint64_t[HAL_VIS_EYES]` | us | Its exposure, simulation time |
| `grab_exp_ms` | `float` | ms | Exposure time of the newest pair |
| `grab_gain` | `float` |  | Its gain |
| `lid_beam` | `hal_vis_beam_t[HAL_VIS_LID_BEAMS]` |  | Lidar input: the newest scan |
| `lid_seq` | `uint32_t` |  | Its counter (0: none) |
| `lid_us` | `uint64_t` | us | Its frame sync, simulation time |
| `lid_sigma` | `double` |  | Extinction it measured, 1/m |
| `lid_bg` | `double` |  | Background it measured |
| `lid_bit` | `uint8_t` |  | Its built-in test result |
| `link` | `svu_link_t[HAL_LANES]` |  | The links to the lanes |
| `corrupt_count` | `uint32_t` |  | Bytes since the last corrupted one |
| `cpu_ms` | `double` | ms | Processor time of the unit's ticks over the last picture (status) |
| `cpu_acc_ms` | `double` |  | The same, being summed |
| `cpu_seq` | `uint32_t` |  | Frame counter of the picture being summed |
| `ghost_until_us` | `uint64_t` |  | Injected false detection: added to the reports until then (0: none) |
| `ghost_n` | `double` | m | Its centre in the simulator's frame |
| `ghost_e` | `double` | m | Its centre in the simulator's frame |
| `ghost_s` | `double` | s | Its duration as commanded |
| `ghost_conf` | `uint8_t` | percent | Its confidence (SVU_GHOST_CONF unless commanded) |
| `ghost_sent` | `uint32_t` |  | Reports it was added to (all links) |
| `ghost_seq0` | `uint32_t` |  | Frame counter of the first picture it was added to (0: none yet) |
| `ghost_on_s` | `double` |  | It comes and goes: in the reports for on, out for off, in turn (0: always in) |
| `ghost_off_s` | `double` |  | It comes and goes: in the reports for on, out for off, in turn (0: always in) |
| `ghost_blink_us` | `uint64_t` |  | When that started |

#### `sim/wmm.h`

**`wmm_field_t`**: The field at one place and date.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `x` | `double` |  | North, east and down components, nT |
| `y` | `double` |  | North, east and down components, nT |
| `z` | `double` |  | North, east and down components, nT |
| `h` | `double` |  | Horizontal intensity and total intensity, nT |
| `f` | `double` |  | Horizontal intensity and total intensity, nT |
| `decl` | `double` |  | Declination (magnetic variation), rad, east positive |
| `incl` | `double` |  | Inclination, rad, down positive |

#### `sim/world.h`

**`sensor_fault_t`**: One sensor fault.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `mode` | `uint8_t` |  | FM_\* |
| `value` | `double` |  | Bias, noise level, drift rate |
| `t0` | `double` |  | Injection time |
| `frozen` | `bool` |  | Freeze captured |

**`sim_lane_t`**: One lane on the backplane.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `powered` | `bool` |  | Lane powered: its power switch on and its power supply delivering |
| `sw` | `bool` |  | Lane power switch (after the hold-up reservoir: OFF cuts the lane at once) |
| `run` | `uint8_t` |  | LP_\* |
| `boot_at_ms` | `uint64_t` |  | Backplane time of the next boot |
| `boots` | `uint32_t` |  | Boots since simulator start |
| `os` | `azos_t` |  | AZOS instance |
| `host` | `azos_port_host_t` |  | Host port |
| `port` | `azos_port_t` |  | Port table |
| `io` | `hal_sitl_io_t` |  | Device registers |
| `hal` | `hal_t` |  | HAL bound to the registers |
| `fcs` | `fcs_lane_t` |  | Flight control software |
| `kicks_seen` | `uint32_t` |  | Watchdog services seen |
| `last_kick_ms` | `uint64_t` |  | Time of the last service |
| `relay` | `bool` |  | Servo engage relay closed (hardware) |
| `forced_open` | `bool` |  | Relay opened by the other lanes' 2oo3 disconnect |
| `lane_fault` | `uint8_t` |  | LF_\* |
| `sf` | `sensor_fault_t[SF_COUNT]` |  | Sensor faults |
| `frozen` | `hal_sitl_io_t` |  | Values captured for freeze faults |
| `tlm` | `fcs_bus_msg_t` |  | Latest telemetry frame |
| `tlm_ok` | `bool` |  | Telemetry received since boot |
| `tlm_count` | `uint32_t` |  | Telemetry frames seen |
| `drive` | `double[HELI_ACTS]` |  | Servo drive actually applied by this lane |
| `nvm_saved_ms` | `uint64_t` |  | Last NVM save |
| `bias_seed` | `double[WORLD_BIAS_SEEDS]` |  | Per-lane sensor calibration offsets |
| `engaged_prev` | `bool` |  | Engagement in the previous step (events) |
| `state_prev` | `uint8_t` |  | Lane state in the previous step (events) |
| `ccdl_sent` | `uint32_t[HAL_CCDL_CHANNELS]` |  | Messages already delivered, by channel |
| `boot_ms` | `uint64_t` |  | Time of the last boot |

**`cockpit_t`**: Cockpit as set by the pilot.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `lon` | `double` |  | Inceptors |
| `lat` | `double` |  | Inceptors |
| `coll` | `double` |  | Inceptors |
| `ped` | `double` |  | Inceptors |
| `eng_sw` | `uint8_t[HELI_ENGINES]` |  | Engine switches |
| `maint_sw` | `bool` |  | Maintenance switch |
| `rbrk` | `bool` |  | Rotor brake lever applied |
| `direct_sw` | `bool` |  | Direct law |
| `buttons` | `uint32_t` |  | Buttons waiting to be latched in each lane |
| `sel_hdg_deg` | `double` |  | Selections |
| `sel_alt` | `double` |  | Selections |
| `sel_spd` | `double` |  | Selections |
| `wp_n` | `double` |  | Selections |
| `wp_e` | `double` |  | Selections |

**`world_event_t`**: An event for the ground station (ring of WORLD_EVENTS in world_t).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `t` | `double` | s | Simulation time of the event |
| `level` | `char[WORLD_EVENT_LEVEL_LEN]` |  | Event level: INFO, WARN or ALERT |
| `text` | `char[WORLD_EVENT_TEXT_LEN]` |  | Event text |

**`world_reply_t`**: A maintenance reply line for the ground station (ring of WORLD_REPLIES in world_t).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `lane` | `uint8_t` |  | Lane that sent the reply (0..2) |
| `text` | `char[HAL_MAINT_MAX]` |  | Reply line |

**`world_env_t`**: Weather beyond the mean wind (world_t wind_from, wind_speed, turb).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `shear` | `double` |  | Wind profile exponent: wind at height h is the wind x (h / 10 m)^shear |
| `gust_amp` | `double` | m/s | Discrete gusts: largest peak (0 = none) |
| `gust_period` | `double` | s | Mean time between gusts |
| `oat` | `double` | deg C | Outside air temperature at the field |
| `elev` | `double` | m | Field elevation |
| `vis` | `double` | m | Visibility (display and camera) |
| `cloud_base` | `double` | m | Cloud base above the field (display and camera) |
| `cloud_cover` | `double` |  | Cloud cover 0..1 (display and camera) |
| `rain` | `double` |  | Rain 0..1 (display and camera) |
| `hour` | `double` |  | Local time of day, h (display and camera) |
| `mb_on` | `bool` |  | A microburst is present |
| `mb_n` | `double` | m | Microburst centre |
| `mb_e` | `double` | m | Microburst centre |
| `mb_radius` | `double` | m | Downdraft core radius |
| `mb_speed` | `double` | m/s | Peak downdraft |
| `gust_t` | `double` | s | Time into the present gust (&lt; 0: between gusts) |
| `gust_len` | `double` |  | Present gust and the next |
| `gust_peak` | `double` |  | Present gust and the next |
| `gust_to` | `double` |  | Present gust and the next |
| `gust_vert` | `double` |  | Present gust and the next |
| `gust_next` | `double` |  | Present gust and the next |
| `sigma` | `double` |  | Atmosphere at the aircraft (ratios to ISA sea level) |
| `delta` | `double` |  | Atmosphere at the aircraft (ratios to ISA sea level) |
| `theta` | `double` |  | Atmosphere at the aircraft (ratios to ISA sea level) |

**`world_sched_t`**: A command waiting for its time (scenario events and the "at" command).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `t` | `double` |  | Due time: simulation s, or s after release while not armed |
| `armed` | `bool` |  | t is absolute (false: relative to the aircraft release) |
| `cmd` | `char[WORLD_CMD_LEN]` |  | Simulator command |

**`sim_wpt_t`**: A waypoint of the mission data loader, as entered or as uploaded (sim/mission.c).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `lat` | `double` | deg WGS-84 | Position |
| `lon` | `double` | deg WGS-84 | Position |
| `n` | `double` | m | The same in the simulator's frame (north and east of the origin) |
| `e` | `double` | m | The same in the simulator's frame (north and east of the origin) |
| `alt` | `double` |  | Altitude, m: above the origin elevation, or above mean sea level (msl) |
| `msl` | `bool` |  | alt is above mean sea level |
| `spd` | `double` | m/s | Ground speed on the leg to it |
| `msa` | `double` |  | Minimum safe altitude of the leg to it, m above mean sea level; NAN: none declared |
| `type` | `uint8_t` |  | HAL_WPT_\* |

**`sim_route_t`**: A route of the mission data loader in the simulator's frame and units.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `n` | `uint8_t` |  | Waypoints |
| `elev` | `double` | m above MSL | Reference (origin) elevation the uploaded route carries |
| `wpt` | `sim_wpt_t[HAL_ROUTE_MAX]` |  | Waypoints; uploaded: alt above elev (msl false) |

**`world_mission_t`**: Mission data loader: the flight-management route sent to the lanes (sim/mission.c).

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `draft` | `sim_route_t` |  | Route being entered (route add, route addgeo) |
| `up` | `hal_route_t` |  | Route uploaded to the lanes (WGS-84, scaled integers) |
| `loc` | `sim_route_t` |  | The uploaded route in the simulator's frame and units |
| `uploaded` | `bool` |  | A route has been uploaded |
| `next_id` | `uint32_t` |  | Last upload number used |
| `corrupt` | `uint8_t` |  | Lane bits whose copy carries a corrupted CRC (fault injection) |
| `obst_up` | `hal_obstacles_t` |  | Obstacle list uploaded with the route (same upload number; empty when the flight computers are not told of the obstacles) |
| `obst_corrupt` | `uint8_t` |  | Lane bits whose copy of the obstacle list carries a corrupted CRC (fault injection) |
| `msa_on` | `bool` |  | `route terrain on`: the upload carries the minimum safe altitude of every leg (sim/route_plan.h) and is refused without terrain data |
| `plan` | `route_plan_t` |  | The last plan made: of the draft (`route plan`) or of the upload |
| `up_plan` | `route_plan_t` |  | The plan of the uploaded route, made at its upload |
| `terrain_km` | `double` |  | Length of the uploaded route from the aircraft, km |
| `terrain_off_km` | `double` |  | Of it, off the simulator's terrain grids (sim/terrain.h), km |

**`world_t`**: Whole simulation.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `steps` | `uint64_t` |  | Steps since start (backplane ticks) |
| `us` | `uint64_t` | us | Backplane time |
| `ms` | `uint64_t` |  | Backplane time, whole ms (us / 1000) |
| `realtime` | `bool` |  | The backplane runs in real time (azos_sitl): each lane's tick is released at a host time (azos_port_host_t release_us) and its frame deadline is watched. Off in the tests, which run as fast as they can |
| `lane` | `sim_lane_t[HAL_LANES]` |  | Lanes |
| `heli` | `heli_t` |  | Aircraft |
| `hin` | `heli_in_t` |  | Aircraft inputs and faults |
| `ck` | `cockpit_t` |  | Cockpit |
| `hold` | `bool` |  | Aircraft frozen until the lanes engage (air resets) |
| `hold_until_ms` | `uint64_t` |  | Latest release of the hold |
| `rng` | `uint32_t` |  | Sensor noise |
| `hyd_fail` | `bool[HELI_HYD_SYSTEMS]` |  | Hydraulic faults |
| `eng_flameout` | `bool[HELI_ENGINES]` |  | Engine faults |
| `eng_hotstart` | `bool[HELI_ENGINES]` |  | Engine faults |
| `eng_hungstart` | `bool[HELI_ENGINES]` |  | Engine fault: hung start |
| `eng_blowout` | `int[HELI_ENGINES]` |  | Transient flame-out: steps left with no combustion |
| `annunc` | `hal_annunc_t` |  | Cockpit annunciators as lit by the lanes |
| `act_fault` | `uint8_t[HELI_ACTS]` |  | Injected servo failure of each actuator: heli_act_fault_t (HELI_ACTF_NONE, HELI_ACTF_JAM, HELI_ACTF_SLOW; heli.h) |
| `acts` | `act_sys_t` |  | Actuators and their MCE channels (sim/actuator.c) |
| `wind_from` | `double` |  | Environment: mean wind at 10 m and turbulence |
| `wind_speed` | `double` |  | Environment: mean wind at 10 m and turbulence |
| `turb` | `double` |  | Environment: mean wind at 10 m and turbulence |
| `env` | `world_env_t` |  | Weather and atmosphere |
| `tr_drive_fail` | `bool` |  | Fault: tail rotor drive |
| `dt` | `drivetrain_t` |  | Drive train, engine oil and fuel system (drivetrain.h) |
| `elec` | `elec_t` |  | Electrical power system (elec.h) |
| `bcu` | `bcu_host_t` |  | Backup control unit and its computer (bcu_host.h) |
| `mon` | `mon_unit_t[HAL_LANES]` |  | Lane monitors and their computers, one per lane (mon_host.h) |
| `ecu` | `ecu_host_t` |  | Engine control units and their computers (ecu_host.h) |
| `mon_reset_left` | `double` | s | Time MON RESET stays pressed |
| `fmu_hold` | `double[HELI_ENGINES]` |  | Last fuel demand a lane gave each fuel metering unit |
| `fmu_reversion` | `bool` |  | A fuel metering unit gets no fuel demand: it governs by itself |
| `sw_off_us` | `uint32_t[HELI_ENGINES]` | us | Time each engine switch has been out of IDLE and FLY (saturating at the valve's hold time) |
| `common_fault` | `uint8_t` |  | CF_\*: common software fault of the three lanes |
| `common_cmd` | `double[HELI_ACTS]` |  | Servo commands frozen when it began |
| `common_t0` | `double` |  | When it began, simulation s |
| `common_rate` | `double` | 1/s | CF_RAMP: runaway of the forward servo command |
| `sched` | `world_sched_t[WORLD_SCHED]` |  | Timed commands |
| `n_sched` | `uint32_t` |  | Timed commands waiting |
| `vis_auto` | `bool` |  | The vision computer (with the cameras and the lidar) is powered from the start and whenever no scenario runs: the interactive simulator's default (sitl_main.c). A scenario switches it itself. False in the tests |
| `scn_active` | `bool` |  | A scenario is running |
| `scn_id` | `char[WORLD_SCN_ID_LEN]` |  | Its identifier |
| `scn_name` | `char[WORLD_SCN_NAME_LEN]` |  | Its name |
| `scn_t0` | `double` |  | Its time zero (aircraft release), simulation s; &lt; 0 before |
| `nvm_dir` | `char[WORLD_DIR_LEN]` |  | Where lane NVM files are kept ("" for none) |
| `ev` | `world_event_t[WORLD_EVENTS]` |  | Event ring |
| `ev_head` | `uint32_t` |  | Ring state (count = total written) |
| `ev_count` | `uint32_t` |  | Ring state (count = total written) |
| `rep` | `world_reply_t[WORLD_REPLIES]` |  | Reply ring |
| `rep_head` | `uint32_t` |  | Ring state (count = total written) |
| `rep_count` | `uint32_t` |  | Ring state (count = total written) |
| `gnss_hold_t` | `double` |  | Last GNSS update |
| `gnss_truth` | `hal_gnss_t` |  | GNSS sample (10 Hz) |
| `crash_reported` | `bool` |  | Crash event sent |
| `fcs_src` | `uint8_t` |  | Lane used for FCS telemetry |
| `epoch_ms` | `uint64_t` |  | Start of frame 0 of the lanes (frame alignment) |
| `resets` | `uint32_t` |  | Simulator resets (schema resend) |
| `btn_seen` | `uint32_t` |  | Cockpit buttons pressed (HAL_BTN_\*) since the pilot guidance last looked (sim/sitl_main.c, sim/advice.h) |
| `mis` | `world_mission_t` |  | Mission data loader |
| `geo_lat` | `double` | deg WGS84 | Origin |
| `geo_lon` | `double` | deg WGS84 | Origin |
| `geo_elev` | `double` |  | Origin elevation, m above MSL; "env reset" restores the field elevation to it |
| `geo_name` | `char[WORLD_GEO_NAME_LEN]` |  | Origin name ("" when none was given) |
| `mag_ned` | `double[AX_N]` |  | Earth's magnetic field at the aircraft (WMM2025) along the simulator's north, east and down axes, nT |
| `mag_var` | `double` | rad east of true north | Magnetic variation (declination) at the aircraft |
| `geo_conv` | `double` |  | True bearing of the simulator's north axis at the aircraft, rad (grid convergence: 0 at the origin). A true heading is the simulator's heading plus it |
| `terrain` | `terrain_t` |  | Terrain about the origin; flat ground at height 0 when not loaded |
| `terrain_dir` | `char[WORLD_DIR_LEN]` |  | Folder searched for a grid after "geo origin" ("" for none) |
| `tj` | `terrain_job_t` |  | Terrain grids being built along a route (sim/terrain_job.h) |
| `tj_next` | `double` | s | Clock time of the next look at that job |
| `www_root` | `char[WORLD_DIR_LEN]` |  | The ground-station folder: the terrain tool is next to it ("" when not known) |
| `off_grid` | `bool` |  | The aircraft is outside the terrain grid (reported once) |
| `ground_ig` | `bool` |  | The image generator's terrain sets the ground (sim/ig_host.c): terrain.corr is slewed to ground_ig_corr; otherwise to 0 |
| `ground_ig_corr` | `double` | m | IG terrain minus the simulator's terrain under the aircraft |
| `start_serial` | `uint32_t` |  | Counts world_start: a ground answer names the start it belongs to |
| `start_ms` | `uint64_t` | ms | Backplane time of the last start |
| `ground_snap` | `bool` |  | No ground answer since the start yet: the first is taken at once |
| `bus` | `sim_buses_t` |  | Avionics buses and their devices (sim/devices) |
| `sens` | `sens_world_t` |  | Sensor error models and their settings (sim/sensors.h) |
| `obs` | `sim_obstacles_t` |  | Obstacles, collisions and scenario checks (sim/obstacles.h) |
| `cam` | `sim_camera_t` |  | Forward stereo camera pair and its renderer (sim/camera.h) |
| `vis` | `sim_vision_t` |  | Vision computer: obstacle detection with the cameras (sim/vision_unit.h) |
| `lid` | `sim_lidar_t` |  | Obstacle lidar, read by the vision computer (sim/lidar.h) |

<!-- END GENERATED: structs -->

### Constants

<!-- BEGIN GENERATED: constants (tools/gen_glossary.py; edits here are overwritten) -->

Generated from 225 files: every `#define` at file level (include guards and macros defined inside functions are left out). *Value* is the text in the source; *Evaluates to* is its value worked out from the other constants (blank when the script cannot evaluate it). 3943 constants.

#### `apps/fcs/include/fcs_act.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `FCS_ACTF_LOST` | `1u` |  |  | No status; cause unknown |
| `FCS_ACTF_HALT` | `(FCS_ACTF_LOST << 1u)` | `2` |  | No status and silent on the cross-channel link: halted |
| `FCS_ACTF_BUS` | `(FCS_ACTF_HALT << 1u)` | `4` |  | No status but alive on the cross-channel link: bus lost |
| `FCS_ACTF_INVALID` | `(FCS_ACTF_BUS << 1u)` | `8` |  | Status words fail their check word |
| `FCS_ACTF_FFIGHT` | `(FCS_ACTF_INVALID << 1u)` | `16` |  | Fights the other channels |
| `FCS_ACTF_DISENGAGE` | `(FCS_ACTF_FFIGHT << 1u)` | `32` |  | Commanded off by its lane (latched until an FCC reset) |
| `FCS_ACTU_JAM` | `1u` |  |  | Ram jammed |
| `FCS_ACTU_SPOOL` | `(FCS_ACTU_JAM << 1u)` | `2` |  | Main control valve primary slide jammed (secondary slide moved) |
| `FCS_ACTU_BYP1` | `(FCS_ACTU_SPOOL << 1u)` | `4` |  | Bypass of half 1 open with system 1 pressurised |
| `FCS_ACTU_BYP2` | `(FCS_ACTU_BYP1 << 1u)` | `8` |  | Bypass of half 2 open with system 2 pressurised |
| `FCS_ACTU_NOCHAN` | `(FCS_ACTU_BYP2 << 1u)` | `16` |  | No channel engaged while this lane is engaged |
| `FCS_ACTU_UNPOWERED` | `(FCS_ACTU_NOCHAN << 1u)` | `32` |  | Both halves bypassed: no hydraulic power |

#### `apps/fcs/include/fcs_act_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `FCS_ACT_STALE_FRAMES` | `3u` |  |  | Frames without a fresh, intact MCE status before the channel counts as lost |
| `FCS_ACT_BAD_FRAMES` | `3u` |  |  | Consecutive status frames rejected by their end-to-end check before the status counts as invalid |
| `FCS_ACT_DETAIL_STRIDE` | `16u` |  |  | Fault detail of a channel: actuator \* FCS_ACT_DETAIL_STRIDE + lane |
| `FCS_ACT_COUNT_MAX` | `255u` |  | frames | Largest value of the saturating frame counters |
| `FCS_ACT_RESET_FRAMES` | `4u` |  | frames | Frames the reset request is held after an FCC reset |
| `FCS_ACT_SOLO_NONE` | `0xFFu` | `255` |  | Value of msg_health_to_fcs_t::act_solo when no channel test runs |
| `FCS_ACT_RATED_DDV_A` | `2.0f` |  |  | Rated current of a DDV coil channel, A |
| `FCS_ACT_RATED_EMA_A` | `12.0f` |  |  | Rated current of an EMA winding-set channel, A |
| `FCS_ACT_EQ_GAIN_DDV` | `0.03f` |  |  | Equalisation gain, normalised command per A of current above the median per s, 1/(A s) |
| `FCS_ACT_EQ_GAIN_EMA` | `0.0028f` |  |  | Equalisation gain (EMA): 362 A per unit of command, 1 s time constant, 1/(A s) |
| `FCS_ACT_EQ_LIMIT` | `0.01f` |  |  | Largest equalisation offset, normalised |
| `FCS_ACT_FF_LIMIT` | `0.5f` |  | fraction of the rated current | Force-fight limit: own channel current minus the median |
| `FCS_ACT_FF_MIN_CH` | `2u` |  |  | Engaged channels needed to compare currents (force-fight level and equalisation), count |
| `FCS_ACT_FF_SPREAD` | `0.5f` |  |  | Force-fight level of an actuator as a fraction of the spread of its engaged channels' currents |
| `FCS_ACT_FF_FRAMES` | `FCS_FRAMES(500u)` |  | frames | Force-fight persistence before the own channel is disengaged (500 ms) |
| `FCS_ACT_PCT` | `100.0f` |  | % | Percent per unit |
| `FCS_ACT_PCT_MAX` | `255.0f` |  | % | Largest force-fight level reported, percent |
| `FCS_ACT_BYPASS_BAR` | `100.0f` |  | bar | System pressure above which an open bypass valve is uncommanded |
| `FCS_ACT_UNIT_FRAMES` | `FCS_FRAMES(200u)` |  | frames | Persistence of the bypass and no-channel monitors (200 ms) |
| `FCS_ACT_MA_PER_A` | `1000.0f` |  |  | Current scale of the records, mA per A |
| `FCS_ACT_REC_STATE` | `0u` |  | bytes | Byte of the channel state (FCS_CH_\*) in a channel record |
| `FCS_ACT_REC_FLAGS` | `1u` |  | bytes | Byte of the lane flags (FCS_ACTF_\*) in a channel record |
| `FCS_ACT_REC_XALIVE` | `2u` |  | bytes | Byte of the cross-channel link bits in a channel record |
| `FCS_ACT_REC_DISC` | `3u` |  | bytes | Byte of the discretes (HAL_MCE_DISC_\*) in a channel record |
| `FCS_ACT_REC_BIT` | `4u` |  | bytes | First byte of the BIT word (16 bits, little-endian) in a channel record |
| `FCS_ACT_REC_CURRENT` | `6u` |  | bytes | First byte of the current (signed 16 bits in mA, little-endian) in a channel record |
| `FCS_ACT_UNIT_EQ` | `0u` |  | bytes | First byte of the equalisation offset (signed 16 bits, FCS_ACT_EQ_SCALE) in an actuator record |
| `FCS_ACT_UNIT_FF` | `2u` |  | bytes | Byte of the force-fight level (percent) in an actuator record |
| `FCS_ACT_UNIT_FLAGS` | `3u` |  | bytes | Byte of the actuator flags (FCS_ACTU_\*) in an actuator record |
| `FCS_ACT_EQ_SCALE` | `10000.0f` |  |  | Equalisation scale of the records, 1e-4 per unit, 1/unit |
| `FCS_ACT_I16_MAX` | `32767.0f` |  |  | Limits of a signed 16-bit record field, counts |
| `FCS_ACT_I16_MIN` | `(-32767.0f)` |  |  | Limits of a signed 16-bit record field, counts |
| `FCS_ACT_IBIT_SLOT_FRAMES` | `FCS_FRAMES(1500u)` |  | frames | IBIT channel test: time each lane's channels drive alone (1.5 s) |
| `FCS_ACT_IBIT_CHECK_FRAMES` | `FCS_FRAMES(1200u)` |  | frames | IBIT channel test: frames at the start of a slot before the position is checked (1.2 s) |
| `FCS_ACT_IBIT_STROKE` | `0.3f` |  |  | IBIT channel test: stroke commanded with one lane's channels alone, normalised |
| `FCS_ACT_IBIT_TOL` | `0.1f` |  |  | IBIT channel test: position tolerance, normalised |
| `FCS_ACT_IBIT_PROGRESS` | `80u` |  | % | IBIT progress shown during the channel test, percent, plus the lane in test |

#### `apps/fcs/include/fcs_bit_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `FCS_BIT_PBIT_STEP_FRAMES` | `FCS_FRAMES(120u)` |  | frames | Frames each power-up BIT step takes (120 ms) |
| `FCS_BIT_PBIT_WAIT_FRAMES` | `FCS_FRAMES(3000u)` |  | frames | Frames to wait at power-up for the CCDL links to the other lanes, then for the own sensors to be valid (3 s each) |
| `FCS_BIT_CCDL_ALL` | `((1u << HAL_LANES) - 1u)` | `7` |  | Link bits of msg_fcs_status_t::ccdl_ok (one per lane) when the CCDL links to all lanes are up |
| `FCS_BIT_NVM_TEST_ADDR` | `(HAL_NVM_SIZE - 8u)` | `8184` | bytes | NVM address of the power-up BIT test word: the last 8 bytes of the NVM |
| `FCS_BIT_NVM_PATTERN` | `0xA5C30F96u` | `2781024150` |  | First pattern of the NVM write and read-back test; the second is its complement |
| `FCS_BIT_KAT_CRC_CHECK` | `0xCBF43926u` | `3421780262` |  | CRC-32 of the ASCII string "123456789" (the check value of the algorithm) |
| `FCS_BIT_KAT_WORD` | `0x5A5A5A5Au` | `1515870810` |  | Operand of the exclusive-or and shift tests |
| `FCS_BIT_KAT_WORD_INV` | `0xA5A5A5A5u` | `2779096485` |  | Known answer of FCS_BIT_KAT_WORD exclusive-or all ones |
| `FCS_BIT_KAT_SHIFT` | `4u` |  | bits | Shift of the shift tests |
| `FCS_BIT_KAT_WORD_SHR` | `0x05A5A5A5u` | `94741925` |  | Known answer of FCS_BIT_KAT_WORD shifted right by FCS_BIT_KAT_SHIFT |
| `FCS_BIT_KAT_WORD_SHL` | `0xA5A5A5A0u` | `2779096480` |  | Known answer of FCS_BIT_KAT_WORD shifted left by FCS_BIT_KAT_SHIFT (32 bits) |
| `FCS_BIT_KAT_MUL_A` | `12345u` |  |  | First factor of the multiply and divide tests |
| `FCS_BIT_KAT_MUL_B` | `6789u` |  |  | Second factor of the multiply and divide tests |
| `FCS_BIT_KAT_PRODUCT` | `83810205u` |  |  | Known answer of FCS_BIT_KAT_MUL_A times FCS_BIT_KAT_MUL_B |
| `FCS_BIT_KAT_F` | `1.5f` |  |  | Operand of the single-precision tests |
| `FCS_BIT_KAT_F_MUL` | `2.0f` |  |  | Factor of the single-precision multiply test |
| `FCS_BIT_KAT_F_PRODUCT` | `3.0f` |  |  | Known answer of FCS_BIT_KAT_F times FCS_BIT_KAT_F_MUL |
| `FCS_BIT_KAT_F_ADD` | `2.5f` |  |  | Addend of the single-precision divide test, 1 / (FCS_BIT_KAT_F + FCS_BIT_KAT_F_ADD) |
| `FCS_BIT_KAT_F_RECIP` | `0.25f` |  |  | Known answer of 1 / (FCS_BIT_KAT_F + FCS_BIT_KAT_F_ADD) |
| `FCS_BIT_IBIT_PRESS_BAR` | `150.0f` |  | bar | Hydraulic pressure a system must reach in the IBIT pressure step |
| `FCS_BIT_IBIT_PRESS_FRAMES` | `FCS_FRAMES(3000u)` |  | frames | Time allowed for the IBIT pressure step (3 s) |
| `FCS_BIT_IBIT_STROKE_N` | `3u` |  |  | Positions of each servo in the IBIT stroke test (FCS_BIT_IBIT_STROKE_POS), count |
| `FCS_BIT_IBIT_STROKE_POS` | `{ 0.5f, -0.5f, 0.0f }` |  |  | Positions of the IBIT stroke test, normalised (+0.5, -0.5, then back to neutral) |
| `FCS_BIT_IBIT_STROKE_FRAMES` | `FCS_FRAMES(1200u)` |  | frames | Frames each servo position is held in the IBIT stroke test (1.2 s) |
| `FCS_BIT_IBIT_STROKE_TOL` | `0.1f` |  |  | Servo position tolerance of the IBIT stroke test, normalised |
| `FCS_BIT_IBIT_OPEN_FRAMES` | `FCS_FRAMES(300u)` |  | frames | Frames the engage relay is commanded open in the IBIT engage step (0.3 s) |
| `FCS_BIT_IBIT_CLOSED_FRAMES` | `FCS_FRAMES(1800u)` |  | frames | Frames from the start of the IBIT engage step to the check that the relay is closed again (1.8 s) |
| `FCS_BIT_PROG_PRESSURE` | `5u` |  | % | IBIT progress during the pressure step |
| `FCS_BIT_PROG_STROKE` | `10u` |  | % | IBIT progress at the start of the stroke step |
| `FCS_BIT_PROG_STROKE_SPAN` | `(FCS_ACT_IBIT_PROGRESS - FCS_BIT_PROG_STROKE)` | `70` | % | IBIT progress added over the stroke step |
| `FCS_BIT_PROG_ENGAGE` | `85u` |  | % | IBIT progress during the engage step |
| `FCS_BIT_PROG_MEMORY` | `95u` |  | % | IBIT progress during the memory step |
| `FCS_BIT_PROG_DONE` | `100u` |  | % | IBIT progress at the end, passed or failed |

#### `apps/fcs/include/fcs_ccdl_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `FCS_CCDL_VERSION` | `8u` |  |  | Layout version in byte 0 of every message |
| `FCS_CCDL_RA_NCD` | `0x8000u` | `32768` |  | Bit of the sensor message's validity word: this lane's radar altimeter sends no computed data (HAL_E_NCD); its valid bit (SG_RADALT) is then clear |
| `FCS_CCDL_TYPE_SENSORS` | `0x53u` | `83` |  | Message type in byte 1: lane sensor message (channel 0), ASCII 'S' |
| `FCS_CCDL_TYPE_COMMANDS` | `0x43u` | `67` |  | Message type in byte 1: lane command message (channel 1), ASCII 'C' |
| `FCS_CCDL_HDR_BYTES` | `8u` |  | bytes | Header: version, type, lane, lane state (one byte each), sequence number |
| `FCS_CCDL_CRC_BYTES` | `4u` |  | bytes | Trailer: CRC-32 of every byte before it, little-endian |
| `FCS_CCDL_OFF_VERSION` | `0u` |  |  | Byte offsets of the header fields |
| `FCS_CCDL_OFF_TYPE` | `1u` |  |  | Byte offsets of the header fields |
| `FCS_CCDL_OFF_LANE` | `2u` |  |  | Byte offsets of the header fields |
| `FCS_CCDL_SENS_PAYLOAD` | `241u` |  | bytes | Payload of the sensor message: validity (2), IMU (31), AHRS (12), air data (32), radar altimeter (4), GNSS (28), inceptors (16), rotor (4), engines (32), magnetometer (12), servo positions (16), hydraulics (8), bus voltage (4), selections (12), selected waypoint (8), buttons (4), discretes (8), route upload (8) bytes |
| `FCS_CCDL_SENS_BYTES` | `(FCS_CCDL_HDR_BYTES + FCS_CCDL_SENS_PAYLOAD + FCS_CCDL_CRC_BYTES)` | `253` | bytes | Whole sensor message |
| `FCS_CCDL_CMD_PAYLOAD` | `161u` |  |  | Payload of the command message: state bytes and modes (6), servo commands (16), integrators (16), guidance states (44), position-hold reference (8), cue bytes (3), cue values (12), MCE channel records (32), FMS state (10), obstacle list and path (13), tail rotor drive flags (1) bytes |
| `FCS_CCDL_CMD_BYTES` | `(FCS_CCDL_HDR_BYTES + FCS_CCDL_CMD_PAYLOAD + FCS_CCDL_CRC_BYTES)` | `173` | bytes | Whole command message |
| `FCS_CCDL_INTEG_N` | `4u` |  |  | Control-law integrators carried in the command message |
| `FCS_CCDL_SEL_N` | `3u` |  |  | Cockpit selections carried in the sensor message, count |
| `FCS_CCDL_SEQ_HALF` | `0x80000000u` | `2147483648` |  | A counter less than this ahead of the last accepted one (modulo 2^32) is newer |
| `FCS_CCDL_REJ_HOLD` | `16u` |  | frames | Frames a rejected-message indication is held for fault management |
| `FCS_CCDL_DETAIL_STRIDE` | `16u` |  |  | Fault detail of a rejected message: channel \* stride + sending lane |

#### `apps/fcs/include/fcs_claw_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `CLAW_KTH` | `3.3f` |  |  | Pitch attitude gain, 1/rad |
| `CLAW_KITH` | `1.0f` |  |  | Pitch attitude integral gain, 1/(rad s) |
| `CLAW_KQ` | `1.43f` |  | s/rad | Pitch rate damping |
| `CLAW_KPH` | `2.41f` |  |  | Roll attitude gain, 1/rad |
| `CLAW_KIPH` | `0.7f` |  |  | Roll attitude integral gain, 1/(rad s) |
| `CLAW_KP` | `0.535f` |  | s/rad | Roll rate damping |
| `CLAW_KR` | `1.0f` |  | s/rad | Yaw rate gain |
| `CLAW_KIR` | `1.5f` |  |  | Yaw rate integral gain, 1/rad |
| `CLAW_KPED_FF` | `0.6f` |  |  | Collective-to-pedal feedforward, pedal per unit collective above CLAW_COLL_MID |
| `CLAW_COLL_MID` | `0.5f` |  |  | Collective at which the pedal feedforward is zero (the middle of the 0 .. 1 travel) |
| `CLAW_INT_ATT` | `0.8f` |  |  | Pitch and roll integrator limit (fraction of the cyclic authority) |
| `CLAW_INT_YAW` | `0.8f` |  |  | Yaw integrator limit (fraction of the pedal authority) |
| `CLAW_KH` | `0.06f` |  | s/m | Vertical-speed gain (collective per m/s of error) |
| `CLAW_KIH` | `0.04f` |  |  | Vertical-speed integral gain, 1/m |
| `CLAW_HV_ERR_MAX` | `4.0f` |  | m/s | Largest vertical-speed error used by the heave loop |
| `CLAW_GROUND_RAMP` | `0.25f` |  | 1/s | Collective ramp added on the ground while a climb is commanded (take-off) |
| `CLAW_FLAT_PITCH` | `0.05f` |  |  | Ground collective (flat pitch), and the heave integrator after a reset |
| `CLAW_GROUND_SLEW` | `0.3f` |  | 1/s | Rate at which the ground heave mode (HV_GROUND) moves the collective to flat pitch |
| `CLAW_NR_REF` | `100.0f` |  | % | Rotor speed the collective governs to in autorotation (HV_NR_GOV) |
| `CLAW_KNR` | `0.005f` |  |  | Autorotation rotor-speed gain (collective per % of NR error), 1/% |
| `CLAW_KINR` | `0.00539f` |  |  | Autorotation rotor-speed integral gain, 1/(% s) |
| `CLAW_KQR` | `0.8f` |  | s/rad | DEGRADED pitch-rate gain |
| `CLAW_KIQR` | `1.0f` |  |  | DEGRADED pitch-rate integral gain (the integral of a rate error is an attitude error: a centred stick holds the attitude), 1/rad |
| `CLAW_KPR` | `0.4f` |  | s/rad | DEGRADED roll-rate gain |
| `CLAW_KIPR` | `0.8f` |  |  | DEGRADED roll-rate integral gain, 1/rad |
| `CLAW_KDIR` | `0.6f` |  |  | DIRECT-law stick gain, also the pedal gain on the ground |
| `CLAW_KQD` | `0.5f` |  | s/rad | DIRECT-law pitch damping |
| `CLAW_KPD` | `0.3f` |  | s/rad | DIRECT-law roll damping |
| `CLAW_KRD` | `0.5f` |  | s/rad | DIRECT-law yaw damping |
| `CLAW_GROUND_STICK` | `0.3f` |  |  | Cyclic authority on the ground in NORMAL law (axis per unit stick) |
| `CLAW_THETA_REF_RATE` | `0.349f` |  | rad/s | Largest rate of the pitch attitude reference given to the NORMAL law in flight (10 deg/s) |
| `CLAW_PHI_REF_RATE` | `0.524f` |  | rad/s | Largest rate of the roll attitude reference given to the NORMAL law in flight (20 deg/s) |
| `CLAW_AUG_LON` | `0.12f` |  |  | Largest augmentation of the pitch axis: NORMAL or DEGRADED output minus direct law minus trim, 1 |
| `CLAW_AUG_LAT` | `0.12f` |  |  | Largest augmentation of the roll axis, 1 |
| `CLAW_AUG_PED` | `0.4f` |  |  | Largest augmentation of the yaw axis, 1 |
| `CLAW_AUG_WQ` | `1.719f` |  | s/rad | Widening of the pitch augmentation on the side that opposes the pitch rate (0.03 per deg/s) |
| `CLAW_AUG_WP` | `1.719f` |  | s/rad | Widening of the roll augmentation on the side that opposes the roll rate (0.03 per deg/s) |
| `CLAW_AUG_WR` | `1.719f` |  | s/rad | Widening of the yaw augmentation on the side that opposes the yaw rate (0.03 per deg/s) |
| `CLAW_AUG_KC` | `1.5f` |  |  | Widening of the pitch and roll augmentation per unit of collective away from the followed collective, 1 |
| `CLAW_AUG_TC` | `3.0f` |  | s | Time constant with which the envelope follows the collective |
| `CLAW_ENV_CYC` | `0.14f` |  |  | Half-width of the band of the lane monitor the pitch and roll outputs are kept in |
| `CLAW_ENV_RATE` | `0.035f` |  | 1/s | Rate at which the lanes follow their pitch and roll outputs (the monitor's trim) |
| `CLAW_ENV_ARM` | `2100u` |  | ms | Time in NORMAL or DEGRADED law in flight before the lanes keep to the monitor's band |
| `CLAW_TRIM_RATE` | `0.035f` |  | 1/s | Largest rate of the pitch and roll integrators (the trim) in NORMAL and DEGRADED laws |
| `CLAW_TRIM_RATE_YAW` | `0.2f` |  | 1/s | Largest rate of the yaw integrator in NORMAL and DEGRADED laws |
| `CLAW_COLL_SCALE` | `2.0f` |  |  | Collective 0 .. 1 to the symmetric -1 .. 1: z0 = CLAW_MIX_COLL (CLAW_COLL_SCALE u_coll - 1) |
| `CLAW_MIX_COLL` | `0.6f` |  |  | Travel of the three swashplate servos per unit symmetric collective (z0) |
| `CLAW_MIX_CYC` | `0.4f` |  |  | Servo travel per unit cyclic axis: forward servo against the longitudinal axis, left and right servos with and against the lateral axis |
| `CLB_ONE` | `65536` |  |  | 1.0 in Q16.16 (16 fractional bits) |
| `CLB_HALF_LSB` | `(CLB_ONE / 2)` | `32768` |  | Half a Q16.16 step of a 64-bit product (2^15), added before the floor division to round to nearest |
| `CLB_SCALE` | `((azos_f32)CLB_ONE)` |  |  | Q16.16 scale for the conversion of the inputs and outputs (q_from, q_to) |
| `CLB_SCALE_D` | `((azos_f64)CLB_ONE)` |  |  | Q16.16 scale in double precision, for the constants built at compile time (Q() in claw_b.c) |
| `CLB_ROUND` | `0.5f` |  |  | Half a step, added (or taken off below zero) before the conversion to an integer rounds to nearest |
| `CLB_ROUND_D` | `0.5` |  |  | CLB_ROUND in double precision, for the constants built at compile time |
| `CLB_SAT` | `2147483520.0f` |  |  | Scaled input from which q_from saturates to the azos_s32 range |
| `CLB_DT` | `((azos_f64)AZOS_MINOR_US * 1.0e-6)` |  | s | Frame period in double precision, folded into lane B's integral gains and fader at compile time |
| `CLC_TUSTIN` | `0.5f` |  |  | Weight of each of the two error samples of the trapezoidal (Tustin) step: x += ki dt (e + e_prev) CLC_TUSTIN |
| `CLC_HEAVE_STEP_LIM` | `2.0f` |  |  | Limit of lane C's heave Tustin step before the 0 .. 1 clamp |

#### `apps/fcs/include/fcs_core_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `FCS_RATE_HZ` | `(1000000u / AZOS_MINOR_US)` | `160` | Hz | Rate of the full-rate processes, which run every minor frame (160) |
| `FCS_DT` | `((azos_f32)AZOS_MINOR_US * 1.0e-6f)` |  | s | Period of the full-rate processes (6.25 ms) |
| `FCS_DT_HALF` | `(2.0f * FCS_DT)` |  | s | Period of the half-rate processes, which run in alternate minor frames (12.5 ms) |
| `FCS_FRAMES(ms)` | `((((azos_u32)(ms) * 1000u) + (AZOS_MINOR_US / 2u)) / AZOS_MINOR_US)` |  | frames | Full-rate frames in a time given in milliseconds, to the nearest frame |
| `FCS_HALF_FRAMES(ms)` | `((((azos_u32)(ms) * 1000u) + AZOS_MINOR_US) / (2u * AZOS_MINOR_US))` |  | frames | Half-rate frames in a time given in milliseconds, to the nearest frame |
| `FCS_G` | `9.80665f` |  | m/s^2 | Gravity |
| `FCS_PI` | `3.14159265f` |  |  | Pi |
| `FCS_D2R` | `(FCS_PI / 180.0f)` | `0.0174533` | rad/deg | Degrees to radians |
| `FCS_MAINT_NR_MAX` | `5.0f` |  | % | Rotor speed below which maintenance mode, rigging and the initiated BIT are allowed |
| `FCS_ACT_REC_BYTES` | `8u` |  | bytes | Serialised record of one MCE channel (fcs_act.c) |
| `FCS_ACT_UNIT_BYTES` | `4u` |  | bytes | Serialised record of one actuator (fcs_act.c) |
| `FCS_BUS_MAGIC` | `0x415A4F53u` | `1096437587` |  | Marker of a telemetry frame on the display data bus (fcs_bus_msg_t::magic) |
| `FCS_BUS_PAD_BYTES` | `3u` |  | bytes | Alignment bytes after the sending lane in a telemetry frame (fcs_bus_msg_t::pad) |
| `FCS_CLAW_STATE_BYTES` | `256u` |  | bytes | Size of a control-law state (largest implementation, apps/fcs/lanes) |
| `FCS_CAS_MAX` | `16u` |  |  | Largest number of crew-alerting messages shown at once, count |
| `FCS_FAULTS_MAX` | `48u` |  |  | Largest number of faults tracked at once by partition P2, count |
| `FCS_TLM_BACKUP_LINK` | `2u` |  |  | Telemetry: bit of msg_tlm_fcs_t backup that says the backup link is heard (bit 0: backup mode) |
| `FCS_CBIT_PERSIST_MAX` | `20u` |  |  | Persistence counters of the CBIT monitors of partition P2 (fcs_p2_t::persist), count |
| `FCS_LOG_PENDING_MAX` | `8u` |  |  | Faults waiting to be written to the NVM fault log (fcs_p2_t::pending), count |
| `FCS_SCRUB_WORDS` | `16u` |  |  | 32-bit words of the P2 RAM test region (fcs_p2_t::scrub), words |
| `FCS_SLACK_MAX` | `2u` |  |  | Slack processes a lane can configure (fcs_lane_t::slack), count |
| `FCS_NVM_AZOS_LOG_ADDR` | `6400u` |  | bytes | NVM address of the AZOS fault log window |

#### `apps/fcs/include/fcs_cue_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `CUE_TQF_PER_TOT` | `0.003f` |  |  | Torque equivalent of 1 deg C of TOT margin, fraction of the present torque per deg C, 1/deg C |
| `CUE_TQF_PER_N1` | `0.05f` |  |  | Torque equivalent of 1 % of N1 margin, fraction of the present torque per %: engine power goes as ((N1c - 62) / 38)^1.8 in the model, so dP / P = 1.8 / (N1c - 62) = 0.047 to 0.054 per % from 100 to 95 % corrected N1, 1/% |
| `CUE_W_PER_TQ` | `4107.0f` |  | W | Shaft power of one engine per % torque at 100 % rotor speed (HELI_P_TQ100 / 100) (410.7 kW / 100 %) |
| `CUE_WEIGHT_N` | `26478.0f` |  | N | Nominal gross weight, N (2700 kg x 9.80665 m/s^2) |
| `CUE_K_CLIMB_HOVER` | `2.0f` |  |  | Climb rate per unit of excess power over weight in a hover, (m/s)/(W/N): momentum theory, dP/dVc = W/2, (m/s)/(W/N) |
| `CUE_K_CLIMB_FWD` | `1.0f` |  |  | Climb rate per unit of excess power over weight in forward flight, (m/s)/(W/N): dP/dVc = W, (m/s)/(W/N) |
| `CUE_V_CLIMB_FWD` | `23.0f` |  | m/s | Airspeed from which the forward-flight climb sensitivity applies |
| `CUE_COLL_PER_W` | `8.5e-7f` |  |  | Collective lever travel per W of rotor power in a hover, 1/W |
| `CUE_STOP_TAU` | `0.5f` |  | s | Time constant of the soft-stop position filter |
| `CUE_NR_REF` | `100.0f` |  | % | Rotor speed for full shaft power per % torque |
| `CUE_TRIM_HDOT` | `0.5f` |  | m/s | Largest vertical speed at which the trim collective is learned |
| `CUE_TRIM_PHI` | `(10.0f * FCS_D2R)` | `0.174533` | rad | Largest bank at which the trim collective is learned |
| `CUE_TRIM_TAU` | `2.0f` |  | s | Time constant of the trim collective filter |
| `CUE_ENV_ONSET` | `0.9f` |  |  | Fraction of an attitude limit at which the shaker starts |
| `CUE_ENV_OVER` | `(3.0f * FCS_D2R)` | `0.0523599` | rad | Attitude beyond the limit at which the shaker is at full level |
| `CUE_PHI_LIM_DIRECT` | `(45.0f * FCS_D2R)` | `0.785398` | rad | Bank envelope without protection (DEGRADED and DIRECT laws) |
| `CUE_THETA_LIM_DIRECT` | `(30.0f * FCS_D2R)` | `0.523599` | rad | Pitch envelope without protection (DEGRADED and DIRECT laws) |
| `CUE_VNE_ONSET` | `76.0f` |  | m/s | Airspeed at which the speed shaker starts |
| `CUE_VNE` | `79.7f` |  | m/s | Never-exceed speed (indicated airspeed at mean sea level): full speed shaker |
| `CUE_IAS_VALID` | `15.0f` |  | m/s | Lowest airspeed at which the airspeed is used |
| `CUE_NR_ONSET` | `97.0f` |  | % | Rotor speed at which the low-rotor shaker starts |
| `CUE_NR_FULL` | `90.0f` |  | % | Rotor speed at which the low-rotor shaker is at full level |
| `CUE_VRS_SINK_ONSET` | `4.0f` |  | m/s | Descent rate at which the vortex-ring shaker starts |
| `CUE_VRS_SINK_FULL` | `7.0f` |  | m/s | Descent rate of full vortex-ring shaker |
| `CUE_VRS_SPD_FULL` | `6.0f` |  | m/s | Speed (airspeed when usable, else ground speed) below which the vortex-ring risk is full |
| `CUE_VRS_SPD_CLEAR` | `12.0f` |  | m/s | Speed (airspeed when usable, else ground speed) above which the wake is swept clear: no vortex-ring risk |
| `CUE_VRS_MIN_AGL` | `10.0f` |  | m | Height above ground below which the vortex-ring shaker is inhibited (landing) |
| `CUE_BYTE_BITS` | `8u` |  | bits | Bits of a cue flag byte voted bit by bit |

#### `apps/fcs/include/fcs_drivetrain_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `FCS_DRV_N1_MON` | `60.0f` |  | % | N1 at or above which a running engine's oil pressure is monitored |
| `FCS_DRV_ENG_OIL_P_MIN` | `1.3f` |  | bar | Lowest engine oil pressure while running |
| `FCS_DRV_ENG_OIL_P_MS` | `2000u` |  | ms | Persistence of the engine oil pressure monitor |
| `FCS_DRV_ENG_OIL_T_MAX` | `115.0f` |  | deg C | Highest engine oil temperature |
| `FCS_DRV_TEMP_MS` | `2000u` |  | ms | Persistence of the oil, gearbox and fuel pressure and temperature monitors |
| `FCS_DRV_CHIP_MS` | `1000u` |  | ms | Persistence of the chip detector monitors |
| `FCS_DRV_N2_HIGH` | `110.0f` |  | % | N2 above which the overspeed alert is given |
| `FCS_DRV_N2_HIGH_MS` | `200u` |  | ms | Persistence of the N2 alert |
| `FCS_DRV_N2_TRIP` | `118.0f` |  | % | N2 at which the overspeed protection shuts the engine down |
| `FCS_DRV_N2_TRIP_MS` | `10u` |  | ms | Persistence of the overspeed trip |
| `FCS_DRV_N2_TOP` | `108.0f` |  | % | N2 above which the N2 topping loop reduces the fuel |
| `FCS_DRV_K_N2_TOP` | `0.008f` |  |  | Gain of the N2 topping loop, fuel demand per % of N2 above FCS_DRV_N2_TOP, 1/% |
| `FCS_DRV_FREEWHEEL_SPLIT` | `5.0f` |  | % | N2 above the rotor speed that shows a slipping freewheel while running |
| `FCS_DRV_FREEWHEEL_MS` | `500u` |  | ms | Persistence of the freewheel monitor |
| `FCS_DRV_FUEL_P_MIN` | `0.5f` |  | bar | Lowest engine-inlet fuel pressure while running |
| `FCS_DRV_FUEL_P_MS` | `1000u` |  | ms | Persistence of the fuel pressure monitor |
| `FCS_DRV_DISCRETE_MS` | `2000u` |  | ms | Persistence of the filter, pump and transfer pump discretes |
| `FCS_DRV_XFER_MAIN_MIN` | `15.0f` |  | kg | Main-tank fuel above which a transfer pump must deliver |
| `FCS_DRV_LOW_LEVEL_MS` | `10000u` |  | ms | Persistence of the supply-tank low-level switches |
| `FCS_DRV_NR_DRIVEN` | `70.0f` |  | % | Rotor speed above which the gearbox oil pump is driven and its pressure monitored |
| `FCS_DRV_MGB_OIL_P_MIN` | `1.5f` |  | bar | Lowest main gearbox oil pressure |
| `FCS_DRV_MGB_OIL_T_MAX` | `110.0f` |  | deg C | Highest main gearbox oil temperature |
| `FCS_DRV_TGB_OIL_T_MAX` | `110.0f` |  | deg C | Highest tail gearbox oil temperature |
| `FCS_DRV_VIB_1R_MAX` | `0.5f` |  |  | Highest main rotor 1/rev vibration, in/s |
| `FCS_DRV_VIB_NR_MAX` | `1.0f` |  |  | Highest main rotor blade-passage vibration, in/s |
| `FCS_DRV_VIB_TR_MAX` | `0.75f` |  |  | Highest tail drive shaft vibration, in/s |
| `FCS_DRV_VIB_MS` | `5000u` |  | ms | Persistence of the vibration monitors |
| `FCS_DRV_FUEL_LOW_KG` | `50.0f` |  | kg | Fuel on board below which FUEL LOW is given |
| `FCS_DRV_FUEL_LOW_MS` | `10000u` |  | ms | Persistence of the low-fuel quantity monitor |
| `FCS_DRV_UNUSABLE_KG` | `3.0f` |  | kg | Fuel that cannot be used (left in the tanks and lines) |
| `FCS_DRV_QTY_TAU_S` | `5.0f` |  | s | Time constant of the fuel quantity filter |
| `FCS_DRV_BURN_TAU_S` | `10.0f` |  | s | Time constant of the fuel flow (burn) filter |
| `FCS_DRV_BURN_MIN_KGH` | `20.0f` |  | kg/h | Burn below which no endurance is computed |
| `FCS_DRV_ENDURANCE_MAX_MIN` | `999.0f` |  |  | Largest endurance reported, min |
| `FCS_DRV_QTY_MAX_KG` | `600.0f` |  | kg | Fuel per tank above which a quantity reading is out of range |
| `FCS_DRV_QTY_MIN_KG` | `(-5.0f)` |  | kg | Fuel per tank below which a quantity reading is out of range |
| `FCS_DRV_LEAK_WINDOW_S` | `15.0f` |  | s | Length of one window of the leak monitor |
| `FCS_DRV_LEAK_WINDOWS` | `3u` |  |  | Windows in a row with an excess loss that confirm a leak |
| `FCS_DRV_LEAK_KGH` | `60.0f` |  | kg/h | Loss in excess of the measured burn that counts as a leak |
| `FCS_DRV_S_PER_H` | `3600.0f` |  | s/h | Seconds per hour |
| `FCS_DRV_S_PER_MIN` | `60.0f` |  | s/min | Seconds per minute |
| `FCS_DRV_WF_MAX` | `1.0f` |  | 0..1 | Largest fuel demand: the N2 topping loop gives this when it does not limit |
| `FCS_DRV_LATCHED_MS` | `0u` |  | ms | Persistence of a detection already confirmed elsewhere (the overspeed trip, latched at full rate; the leak, confirmed over several windows) |
| `FCS_DRV_N2_MIN` | `(-5.0f)` |  | % | N2 reading range |
| `FCS_DRV_N2_MAX` | `160.0f` |  | % | N2 reading range |
| `FCS_DRV_FF_MIN` | `(-5.0f)` |  | kg/h | Fuel flow reading range |
| `FCS_DRV_FF_MAX` | `400.0f` |  | kg/h | Fuel flow reading range |
| `FCS_DRV_PRESS_MIN` | `(-0.5f)` |  | bar | Pressure reading range |
| `FCS_DRV_PRESS_MAX` | `10.0f` |  | bar | Pressure reading range |
| `FCS_DRV_TEMP_MIN` | `(-60.0f)` |  | deg C | Temperature reading range |
| `FCS_DRV_TEMP_MAX` | `200.0f` |  | deg C | Temperature reading range |
| `FCS_DRV_TQ_MIN` | `(-10.0f)` |  | % | Torque reading range |
| `FCS_DRV_TQ_MAX` | `200.0f` |  | % | Torque reading range |
| `FCS_DRV_VIB_MIN` | `(-0.1f)` |  |  | Vibration reading range, in/s |
| `FCS_DRV_VIB_MAX` | `10.0f` |  |  | Vibration reading range, in/s |
| `FCS_DRV_TR_SPD_DIFF` | `15.0f` |  | % | Tail gearbox output speed below the rotor speed by more than this: drive lost |
| `FCS_DRV_TR_SPD_MS` | `100u` |  | ms | Persistence of the tail gearbox speed monitor |
| `FCS_DRV_TR_SPD_MIN` | `0.0f` |  | % | Tail gearbox speed reading range |
| `FCS_DRV_TR_SPD_MAX` | `150.0f` |  | % | Tail gearbox speed reading range |

#### `apps/fcs/include/fcs_elec_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `ELC_BUS_OFF_V` | `16.0f` |  | V | Bus voltage below which a bus is off |
| `ELC_BAT_DISCH_A` | `2.0f` |  |  | Battery current above which the battery is discharging, A |
| `ELC_BAT_CAP_AH` | `40.0f` |  |  | Battery capacity used for the endurance, Ah |
| `ELC_SOC_RESERVE` | `10.0f` |  | % | State of charge taken as not usable |
| `ELC_ENDURANCE_LOW_MIN` | `5.0f` |  |  | Battery endurance below which BATT LOW is raised, min |
| `ELC_ENDURANCE_MAX_MIN` | `999.0f` |  |  | Largest endurance reported, min |
| `ELC_ENDURANCE_NONE` | `(-1.0f)` |  |  | Endurance reported while the battery is not the only source, min |
| `ELC_MIN_PER_H` | `60.0f` |  |  | Minutes per hour, min/h |
| `ELC_PCT` | `100.0f` |  | % | Percent of a ratio of 1 |
| `ELC_PERSIST_DATA` | `FCS_HALF_FRAMES(1000u)` |  | frames | Electrical data missing or invalid, 1 s |
| `ELC_PERSIST_GEN` | `FCS_HALF_FRAMES(1000u)` |  | frames | Generator off line with its engine running, 1 s |
| `ELC_PERSIST_BUS` | `FCS_HALF_FRAMES(500u)` |  | frames | Bus off, 0.5 s |
| `ELC_PERSIST_BATT` | `FCS_HALF_FRAMES(1000u)` |  | frames | Battery only, battery low, battery off line or bus tie open, 1 s |
| `ELC_PERSIST_DISCH` | `FCS_HALF_FRAMES(10000u)` |  | frames | Battery discharging with a generator on line, 10 s |

#### `apps/fcs/include/fcs_engine_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `FCS_ENG_N1_FUEL_ON` | `12.0f` |  | % | N1 at which ignition and fuel are switched on during a start (CRANK to LIGHTOFF) |
| `FCS_ENG_N1_STARTER_OFF` | `50.0f` |  | % | N1 above which the starter is cut out in ACCEL |
| `FCS_ENG_N1_IDLE_REACHED` | `66.0f` |  | % | N1 at which a start or relight is complete (to IDLE or FLY), and at or above which an engine found running is taken over |
| `FCS_ENG_TOT_LIGHTOFF` | `300.0f` |  | deg C | TOT above which light-off is seen (LIGHTOFF to ACCEL) |
| `FCS_ENG_TOT_START_MAX` | `819.0f` |  | deg C | TOT limit during a start: above it the start aborts (HOT) |
| `FCS_ENG_N1_HUNG_RISE` | `1.0f` |  | % | Smallest N1 rise in a hung-start window (FCS_ENG_HUNG_FRAMES) of ACCEL |
| `FCS_ENG_CRANK_FRAMES` | `FCS_FRAMES(15000u)` |  | frames | Time allowed for the starter to bring N1 to FCS_ENG_N1_FUEL_ON (15 s) |
| `FCS_ENG_LIGHTOFF_FRAMES` | `FCS_FRAMES(10000u)` |  | frames | Time allowed for light-off after fuel on (10 s) |
| `FCS_ENG_HUNG_FRAMES` | `FCS_FRAMES(10000u)` |  | frames | Hung-start window: N1 is checked once per window of ACCEL (10 s) |
| `FCS_ENG_START_FRAMES` | `FCS_FRAMES(45000u)` |  | frames | Time allowed for a whole start, from CRANK (45 s) |
| `FCS_ENG_MOTOR_FRAMES` | `FCS_FRAMES(10000u)` |  | frames | Dry motoring after an aborted start (10 s) |
| `FCS_ENG_WF_START` | `0.12f` |  |  | Fuel demand at light-off |
| `FCS_ENG_WF_START_RAMP` | `0.02f` |  | 1/s | Rise of the start fuel demand in LIGHTOFF and ACCEL |
| `FCS_ENG_ACCEL_N1_IDLE` | `60.0f` |  | % | N1 above which ACCEL steers the fuel toward the idle N1 instead of ramping it |
| `FCS_ENG_ACCEL_IDLE_GAIN` | `10.0f` |  |  | Multiplier of FCS_ENG_K_IDLE_P for the steering toward the idle N1 in ACCEL |
| `FCS_ENG_N1_IDLE_REF` | `70.0f` |  | % | Ground-idle N1, the reference of the idle governor |
| `FCS_ENG_K_IDLE_P` | `0.01f` |  |  | Idle governor proportional gain, fuel per % of N1, 1/% |
| `FCS_ENG_K_IDLE_I` | `0.02f` |  |  | Idle governor integral gain, fuel per % of N1 per second, 1/(% s) |
| `FCS_ENG_IDLE_INT_MIN` | `0.1f` |  |  | Lower limit of the idle governor integrator, fuel |
| `FCS_ENG_IDLE_INT_MAX` | `0.6f` |  |  | Upper limit of the idle governor integrator, fuel |
| `FCS_ENG_WF_RESUME_IDLE` | `0.3f` |  |  | Fuel demand when control of an engine found running is resumed with the switch at IDLE |
| `FCS_ENG_NR_REF` | `100.0f` |  | % | Governed rotor speed |
| `FCS_ENG_NR_RAMP` | `5.0f` |  | %/s | Rise of the governor reference at rotor run-up |
| `FCS_ENG_NR_DOT_TAU` | `0.05f` |  | s | Time constant of the rotor speed rate filter |
| `FCS_ENG_K_GOV_P` | `0.03f` |  |  | Governor proportional gain, fuel per % of NR, 1/% |
| `FCS_ENG_K_GOV_I` | `0.04f` |  |  | Governor integral gain, fuel per % of NR per second, 1/(% s) |
| `FCS_ENG_K_GOV_D` | `0.02f` |  | s/% | Governor rotor-speed-rate damping, fuel per %/s of reference rate minus rotor speed rate |
| `FCS_ENG_GOV_INT_MAX` | `0.5f` |  |  | Limit of the governor integrator, plus or minus, fuel |
| `FCS_ENG_WF_FF0` | `0.47f` |  |  | Fuel feedforward at flat pitch |
| `FCS_ENG_WF_FF1` | `0.36f` |  |  | Fuel feedforward per unit of collective axis command |
| `FCS_ENG_WF_ACC` | `0.5f` |  | 1/s | Largest rise of the fuel demand while running |
| `FCS_ENG_WF_DEC` | `0.8f` |  | 1/s | Largest fall of the fuel demand while running |
| `FCS_ENG_WF_MIN_RUN` | `0.18f` |  |  | Least fuel demand while running (flame-out protection) |
| `FCS_ENG_N1_FLT_IDLE` | `65.0f` |  | % | Flight-idle N1: the least N1 governed in FLY and OEI |
| `FCS_ENG_K_LIM` | `0.004f` |  |  | Topping-loop gain, fuel per unit of scaled exceedance (torque in %) |
| `FCS_ENG_LIM_N1_SCALE` | `2.0f` |  |  | Scale of an N1 error for the N1 topping and flight-idle loops, 1/% |
| `FCS_ENG_LIM_TOT_SCALE` | `0.1f` |  |  | Scale of a TOT error for the TOT topping loop, 1/deg C |
| `FCS_ENG_LIM_TQ_SCALE` | `0.25f` |  |  | Scale of a torque error for the torque topping loop, 1/% |
| `FCS_ENG_AEO_N1_MAX` | `100.0f` |  | % | N1 limit, all engines operating (take-off rating) |
| `FCS_ENG_AEO_TOT_MAX` | `897.0f` |  | deg C | TOT limit, all engines operating (take-off rating) |
| `FCS_ENG_AEO_TQ_MAX` | `78.0f` |  | % | Torque limit of each engine, all engines operating (transmission take-off limit) |
| `FCS_ENG_OEI_N1_MAX` | `105.0f` |  | % | N1 limit, one engine inoperative (30-second rating) |
| `FCS_ENG_OEI_TOT_MAX` | `1024.0f` |  | deg C | TOT limit, one engine inoperative (30-second rating) |
| `FCS_ENG_OEI_TQ_MAX` | `128.0f` |  | % | Torque limit, one engine inoperative (30-second rating) |
| `FCS_ENG_TQ_MARGIN_NONE` | `100.0f` |  | % | Torque margin published to P0 when no engine delivers power |
| `FCS_ENG_OVERTORQUE_MARGIN` | `2.0f` |  | % | Torque above the active limit before an over-torque is reported |
| `FCS_ENG_OEI_EXIT_SHARE` | `0.8f` |  |  | Torque of the other engine, fraction of this engine's, at which OEI ends |
| `FCS_ENG_OEI_SPLIT_SHARE` | `0.5f` |  |  | Torque of the other engine, fraction of this engine's, below which a split arms OEI |
| `FCS_ENG_OEI_SPLIT_TQ` | `25.0f` |  | % | Own torque above which a split is judged |
| `FCS_ENG_OEI_SPLIT_N1` | `5.0f` |  | % | Shortfall of the other engine's N1 that confirms a split |
| `FCS_ENG_K_SHARE` | `0.002f` |  |  | Torque-sharing gain, fuel per % of torque difference, 1/% |
| `FCS_ENG_SHARE_MAX` | `0.05f` |  |  | Largest torque-sharing fuel increase |
| `FCS_ENG_SHARE_N1_MIN` | `75.0f` |  | % | N1 of the other engine below which sharing stops |
| `FCS_ENG_K_SHARE_I` | `0.004f` |  |  | Torque-matching integral gain, fuel per % of torque per second, 1/(% s) |
| `FCS_ENG_SHARE_DIFF_MAX` | `20.0f` |  | % | Largest torque difference used by the torque-matching integral |
| `FCS_ENG_N1_RUNNING_MIN` | `55.0f` |  | % | N1 below which a running engine has failed |
| `FCS_ENG_FAIL_FRAMES` | `FCS_FRAMES(300u)` |  | frames | Persistence of a low N1 before the engine has failed (0.3 s) |
| `FCS_ENG_ECU_HOLD_FRAMES` | `FCS_FRAMES(100u)` |  | frames | Time without a status from a channel in control of an engine control unit before the lane publishes the engine state of its own model (100 ms) |
| `FCS_ENG_RELIGHT_FRAMES` | `FCS_FRAMES(10000u)` |  | frames | Time allowed for an automatic relight (10 s) |
| `FCS_ENG_N1_RELIGHT_MIN` | `15.0f` |  | % | N1 below which a relight without the starter is given up |
| `FCS_ENG_WF_RELIGHT` | `0.3f` |  |  | Fuel demand at the start of an automatic relight |
| `FCS_ENG_WF_RELIGHT_RAMP` | `0.1f` |  | 1/s | Rise of the relight fuel demand |
| `FCS_ENG_WF_RELIGHT_MAX` | `0.6f` |  |  | Largest relight fuel demand |
| `FCS_ENG_N1_STOPPED` | `8.0f` |  | % | N1 below which a shut-down engine has stopped (SHUTDOWN to OFF) |

#### `apps/fcs/include/fcs_envelope_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `FCS_LEVER_DETENT_POS` | `0.5f` |  | 0..1 | Lever position of the centre of the hold detent (zero vertical-speed command) |
| `FCS_LEVER_DETENT` | `0.05f` |  |  | Half-width of the hold detent, lever 0..1 |
| `FCS_LEVER_CLIMB_MAX` | `7.5f` |  | m/s | Climb rate commanded with the lever fully up |
| `FCS_LEVER_DESC_MAX` | `5.0f` |  | m/s | Descent rate commanded with the lever fully down |
| `FCS_ENV_THETA_LIM_TRC` | `(20.0f * FCS_D2R)` | `0.349066` | rad | Pitch attitude limit at low speed (translational-rate command) |
| `FCS_ENV_THETA_LIM_FWD` | `(25.0f * FCS_D2R)` | `0.436332` | rad | Pitch attitude limit in forward flight |
| `FCS_ENV_PHI_LIM_TRC` | `(20.0f * FCS_D2R)` | `0.349066` | rad | Bank limit at low speed |
| `FCS_ENV_PHI_LIM_FWD` | `(35.0f * FCS_D2R)` | `0.610865` | rad | Bank limit in forward flight |

#### `apps/fcs/include/fcs_fault_log.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `FCS_FAULT_KCODE(code)` | `((azos_u16)(AZOS_FAULT_APP_FIRST + (azos_u16)(code)))` |  |  | Code of an FCS catalogue entry in the AZOS fault log (application range of azos_faults.h) |
| `FCS_FAULT(p2, code, detail)` | `fcs_fault_report((p2), (code), (detail), AZOS_TRUE, AZOS_SITE)` |  |  | The fault (code, detail) is detected here |
| `FCS_FAULT_CLEAR(p2, code, detail)` | `fcs_fault_report((p2), (code), (detail), AZOS_FALSE, AZOS_SITE)` |  |  | The fault (code, detail) is no longer detected here |
| `FCS_FAULT_IF(p2, code, detail, active)` | `fcs_fault_report((p2), (code), (detail), (active), AZOS_SITE)` |  |  | The monitor of the fault (code, detail) ran here: detected when active is true |
| `FCS_FAULT_EVENT(p2, code, detail)` | `fcs_fault_event((p2), (code), (detail), AZOS_SITE)` |  |  | A one-shot event (code, detail) was detected here: detection record, no clear record |

#### `apps/fcs/include/fcs_faults.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `FCS_FAULTS(X)` | `X(FLT_PBIT_CPU, 1u, AZOS_SEV_CAUTION, "PBIT: processor test failed") X(FLT_PBIT_RAM, 2u, AZOS_SEV_CAUTION, "PBIT: RAM test failed") X(FLT_PBIT_ROM, 3u, AZOS_SEV_CAUTION, "PBIT: program CRC wrong") X(FLT_PBIT_NVM, 4u, AZOS_SEV_CAUTION, "PBIT: NVM test failed") X(FLT_PBIT_WDG, 5u, AZOS_SEV_CAUTION, "PBIT: watchdog test failed") X(FLT_PBIT_CONFIG, 6u, AZOS_SEV_CAUTION, "PBIT: AZOS configuration CRC wrong") X(FLT_PBIT_IO, 7u, AZOS_SEV_CAUTION, "PBIT: input/output wrap-around test failed") X(FLT_PBIT_CCDL, 8u, AZOS_SEV_CAUTION, "PBIT: a CCDL partner did not answer within 3 s (recorded, not a failure)") X(FLT_PBIT_SENSORS, 9u, AZOS_SEV_CAUTION, "PBIT: one of this lane's own IMU, AHRS, inceptor, rotor-speed or servo-position sensors " "was not valid within 3 s") X(FLT_FAULT_CLEARED, 10u, AZOS_SEV_INFO, "A fault written to the fault log since power-up is no longer detected") X(FLT_SENSOR, 20u, AZOS_SEV_ADVISORY, "Sensor") X(FLT_INPUT, 21u, AZOS_SEV_CAUTION, "Input") X(FLT_CCDL_LINK, 30u, AZOS_SEV_CAUTION, "CCDL link") X(FLT_LANE_VOTED_OUT, 31u, AZOS_SEV_CAUTION, "Lane voted out") X(FLT_LANE_WRAP, 32u, AZOS_SEV_CAUTION, "Output wrap") X(FLT_LANE_MISCOMPARE, 33u, AZOS_SEV_CAUTION, "This lane's command miscompared with the vote") X(FLT_OS_BUDGET, 40u, AZOS_SEV_CAUTION, "OS budget") X(FLT_OS_OVERRUN, 41u, AZOS_SEV_CAUTION, "AZOS frame overrun") X(FLT_OS_SEQUENCE, 42u, AZOS_SEV_CAUTION, "AZOS sequence error (a critical process missed its release)") X(FLT_OS_OTHER, 43u, AZOS_SEV_CAUTION, "Other AZOS health-monitor error (detail: error class)") X(FLT_ACT_TRACK, 50u, AZOS_SEV_CAUTION, "Servo tracking") X(FLT_HYD_LOW, 55u, AZOS_SEV_CAUTION, "Hyd press low") X(FLT_POWER_LOW, 56u, AZOS_SEV_CAUTION, "Lane supply voltage below 22 V") X(FLT_ENG_FAIL, 60u, AZOS_SEV_WARNING, "Engine fail") X(FLT_ENG_START_ABORT, 61u, AZOS_SEV_CAUTION, "Engine start aborted (detail: engine)") X(FLT_ENG_OVERTEMP, 62u, AZOS_SEV_CAUTION, "TOT above its limit (detail: engine)") X(FLT_ENG_OVERTORQUE, 63u, AZOS_SEV_CAUTION, "Torque above its limit plus 2 % (detail: engine)") X(FLT_ENG_N1_HIGH, 64u, AZOS_SEV_CAUTION, "N1 above its limit (detail: engine)") X(FLT_ENG_FLAMEOUT, 65u, AZOS_SEV_WARNING, "Engine flameout") X(FLT_NR_LOW, 70u, AZOS_SEV_WARNING, "Rotor speed below 97 % in flight (85 % with no engine delivering power)") X(FLT_NR_HIGH, 71u, AZOS_SEV_WARNING, "Rotor speed above 106 %") X(FLT_LAW_DEGRADED, 80u, AZOS_SEV_CAUTION, "Control law DEGRADED") X(FLT_LAW_DIRECT, 81u, AZOS_SEV_WARNING, "Control law DIRECT") X(FLT_IBIT_FAIL, 90u, AZOS_SEV_ADVISORY, "IBIT fail") X(FLT_CUE_WRITE, 91u, AZOS_SEV_CAUTION, "Inceptor cue output rejected by the HAL") X(FLT_CUE_ENG_DATA, 92u, AZOS_SEV_CAUTION, "Collective soft stop without valid engine data") X(FLT_CUE_NAV_DATA, 93u, AZOS_SEV_CAUTION, "Envelope shaker without valid attitude") X(FLT_MCE_CMD_TIMEOUT, 100u, AZOS_SEV_CAUTION, "MCE channel lost its commands (latched by the MCE)") X(FLT_MCE_CMD_INVALID, 101u, AZOS_SEV_CAUTION, "MCE channel received invalid commands") X(FLT_MCE_LVDT, 102u, AZOS_SEV_CAUTION, "MCE channel ram LVDT failed") X(FLT_MCE_COIL_OPEN, 103u, AZOS_SEV_CAUTION, "Coil or winding open") X(FLT_MCE_COIL_SHORT, 104u, AZOS_SEV_CAUTION, "Coil or winding shorted") X(FLT_MCE_PWR_STAGE, 105u, AZOS_SEV_CAUTION, "Power stage failed (stuck on, over-current)") X(FLT_MCE_ISENSE, 106u, AZOS_SEV_CAUTION, "Current sensors disagree") X(FLT_MCE_OVERTEMP, 107u, AZOS_SEV_CAUTION, "Coil or electronics over temperature") X(FLT_MCE_UNDERVOLT, 108u, AZOS_SEV_CAUTION, "Channel supply low") X(FLT_MCE_HALT, 109u, AZOS_SEV_CAUTION, "MCE processor halted (silent on the bus and the cross-channel link)") X(FLT_MCE_BUS_LOSS, 110u, AZOS_SEV_CAUTION, "Actuator bus to the MCE channel lost (channel alive on the link)") X(FLT_MCE_STATUS_INVALID, 111u, AZOS_SEV_CAUTION, "MCE status words fail their check word") X(FLT_MCE_NO_STATUS, 112u, AZOS_SEV_CAUTION, "No MCE status, cause unknown (no other lane's view)") X(FLT_MCE_PBIT, 113u, AZOS_SEV_CAUTION, "MCE self-test failed at power-up or reset") X(FLT_MCE_TEMP_WARN, 114u, AZOS_SEV_CAUTION, "Coil or electronics temperature high") X(FLT_ACT_RAM_JAM, 120u, AZOS_SEV_WARNING, "Ram jammed") X(FLT_ACT_SPOOL_JAM, 121u, AZOS_SEV_WARNING, "Main control valve primary slide jammed") X(FLT_ACT_BYPASS1, 122u, AZOS_SEV_CAUTION, "Bypass valve of ram half 1 open with system 1 pressure") X(FLT_ACT_BYPASS2, 123u, AZOS_SEV_CAUTION, "Bypass valve of ram half 2 open with system 2 pressure") X(FLT_ACT_FORCE_FIGHT, 124u, AZOS_SEV_CAUTION, "Own channel fights the others: disengaged by the FCC") X(FLT_ACT_NO_CHANNEL, 125u, AZOS_SEV_WARNING, "No engaged channel while the lanes are engaged") X(FLT_ACT_IBIT_CHANNEL, 126u, AZOS_SEV_CAUTION, "IBIT: an actuator does not follow one lane's channel alone") X(FLT_FMS_ROUTE_CRC, 130u, AZOS_SEV_CAUTION, "Route upload: CRC mismatch") X(FLT_FMS_ROUTE_COUNT, 131u, AZOS_SEV_CAUTION, "Route upload: waypoint count") X(FLT_FMS_ROUTE_VALUE, 132u, AZOS_SEV_CAUTION, "Route upload: value out of range") X(FLT_FMS_ROUTE_TYPE, 133u, AZOS_SEV_CAUTION, "Route upload: unknown waypoint type") X(FLT_FMS_ROUTE_LAND, 134u, AZOS_SEV_CAUTION, "Route upload: landing point missing or not last") X(FLT_FMS_ROUTE_LEG, 135u, AZOS_SEV_CAUTION, "Route upload: leg too short") X(FLT_FMS_ROUTE_FINAL, 136u, AZOS_SEV_CAUTION, "Route upload: final leg too short") X(FLT_FMS_ROUTE_MISMATCH, 137u, AZOS_SEV_CAUTION, "Lanes disagree on the route") X(FLT_FMS_SEQUENCE, 138u, AZOS_SEV_CAUTION, "Leg sequencing error") X(FLT_FMS_UNSTABLE, 139u, AZOS_SEV_CAUTION, "Unstable approach, go-around") X(FLT_FMS_GA_LIMIT, 140u, AZOS_SEV_CAUTION, "Go-around limit reached") X(FLT_FMS_BANK_LIMIT, 141u, AZOS_SEV_CAUTION, "Bank command at its limit") X(FLT_FMS_PATH_LIMIT, 142u, AZOS_SEV_CAUTION, "Vertical path not held") X(FLT_FMS_NAV_LOST, 143u, AZOS_SEV_CAUTION, "Navigation invalid in a mission") X(FLT_FMS_NAV_RANGE, 144u, AZOS_SEV_CAUTION, "Navigation data not finite") X(FLT_FMS_ELEV, 145u, AZOS_SEV_CAUTION, "Radar ground elevation differs from the flight-plan aerodrome elevation") X(FLT_ENG_OIL_PRESS, 150u, AZOS_SEV_WARNING, "Engine oil pressure low while running") X(FLT_ENG_OIL_TEMP, 151u, AZOS_SEV_CAUTION, "Engine oil temperature high") X(FLT_ENG_CHIP, 152u, AZOS_SEV_CAUTION, "Engine chip detector bridged") X(FLT_ENG_N2_HIGH, 153u, AZOS_SEV_WARNING, "N2 above the overspeed alert limit") X(FLT_ENG_OSP_TRIP, 154u, AZOS_SEV_WARNING, "N2 overspeed trip: the engine was shut down") X(FLT_ENG_FREEWHEEL, 155u, AZOS_SEV_CAUTION, "N2 above the rotor speed while running: freewheel slipping") X(FLT_FUEL_PRESS, 156u, AZOS_SEV_CAUTION, "Engine-inlet fuel pressure low while running") X(FLT_FUEL_FILTER, 157u, AZOS_SEV_CAUTION, "Fuel filter impending bypass") X(FLT_FUEL_PUMP, 158u, AZOS_SEV_CAUTION, "Supply-tank boost pump of this side not delivering") X(FLT_FUEL_XFER, 159u, AZOS_SEV_CAUTION, "Transfer pump of this side not delivering with fuel in the main tank") X(FLT_FUEL_LOW_LEVEL, 160u, AZOS_SEV_CAUTION, "Supply-tank low-level switch of this side closed") X(FLT_ENG_MON_INVALID, 161u, AZOS_SEV_CAUTION, "Engine monitoring sensors reported invalid") X(FLT_ENG_MON_RANGE, 162u, AZOS_SEV_CAUTION, "Engine monitoring reading out of range") X(FLT_MGB_OIL_PRESS, 170u, AZOS_SEV_WARNING, "Main gearbox oil pressure low with the rotor driven") X(FLT_MGB_OIL_TEMP, 171u, AZOS_SEV_WARNING, "Main gearbox oil temperature high") X(FLT_MGB_CHIP, 172u, AZOS_SEV_CAUTION, "Main gearbox chip detector bridged") X(FLT_TGB_CHIP, 173u, AZOS_SEV_CAUTION, "Tail gearbox chip detector bridged") X(FLT_TGB_OIL_TEMP, 174u, AZOS_SEV_CAUTION, "Tail gearbox oil temperature high") X(FLT_VIB_MR_1R, 175u, AZOS_SEV_CAUTION, "Main rotor once-per-revolution vibration high") X(FLT_VIB_MR_NR, 176u, AZOS_SEV_CAUTION, "Main rotor blade-passage vibration high") X(FLT_VIB_TR_SHAFT, 177u, AZOS_SEV_CAUTION, "Tail drive shaft vibration high") X(FLT_FUEL_LOW_QTY, 178u, AZOS_SEV_CAUTION, "Fuel on board below the low-fuel quantity") X(FLT_FUEL_LEAK, 179u, AZOS_SEV_CAUTION, "Fuel on board falling faster than the engines burn it") X(FLT_DT_SENS_INVALID, 180u, AZOS_SEV_CAUTION, "Transmission sensors reported invalid") X(FLT_DT_SENS_RANGE, 181u, AZOS_SEV_CAUTION, "Transmission reading out of range") X(FLT_FUEL_SENS_INVALID, 182u, AZOS_SEV_CAUTION, "Fuel system sensors reported invalid") X(FLT_FUEL_SENS_RANGE, 183u, AZOS_SEV_CAUTION, "Fuel quantity reading out of range") X(FLT_RBRK_START, 184u, AZOS_SEV_CAUTION, "Rotor brake applied with an engine switch not at OFF: start inhibited (detail: engine)") X(FLT_RBRK_ENG_RUN, 185u, AZOS_SEV_CAUTION, "Rotor brake applied with an engine starting or running (detail: engine)") X(FLT_RBRK_NR_HIGH, 186u, AZOS_SEV_CAUTION, "Rotor brake applied above 50 % rotor speed or in flight") X(FLT_SENSOR_INVALID, 200u, AZOS_SEV_ADVISORY, "Sensor invalid indication persisted") X(FLT_IMU_STATUS, 201u, AZOS_SEV_CAUTION, "IMU status word reports a failure or saturation") X(FLT_IMU_TEMP, 202u, AZOS_SEV_CAUTION, "IMU temperature outside its operating range") X(FLT_IMU_STUCK, 203u, AZOS_SEV_CAUTION, "IMU output frozen while the other IMUs change") X(FLT_IMU_SELFTEST, 204u, AZOS_SEV_CAUTION, "IMU self-test failed") X(FLT_PRESS_RANGE, 205u, AZOS_SEV_CAUTION, "Raw static or impact pressure out of range") X(FLT_PITOT_HEAT, 206u, AZOS_SEV_CAUTION, "Pitot heater current low") X(FLT_TAT_HEAT, 207u, AZOS_SEV_CAUTION, "Air temperature probe heater current low") X(FLT_TAT_RANGE, 208u, AZOS_SEV_CAUTION, "Air temperature probe reading out of range") X(FLT_TAT_MISCOMPARE, 209u, AZOS_SEV_CAUTION, "Air temperature probe disagrees with the others") X(FLT_MAG_RANGE, 210u, AZOS_SEV_CAUTION, "Magnetometer field strength out of range") X(FLT_MAG_STUCK, 211u, AZOS_SEV_CAUTION, "Magnetometer output frozen while the others change") X(FLT_COND_FILTER, 212u, AZOS_SEV_CAUTION, "A conditioning filter produced a non-finite output and was reset") X(FLT_NOTCH_SCHED, 213u, AZOS_SEV_CAUTION, "Rotor speed invalid: rotor notch filters not scheduled") X(FLT_INCEPT_SPIKE, 214u, AZOS_SEV_CAUTION, "Inceptor spikes above the allowed rate") X(FLT_BTN_STUCK, 215u, AZOS_SEV_CAUTION, "A push button reported pressed continuously") X(FLT_AIRSPEED_UNREL, 216u, AZOS_SEV_ADVISORY, "Airspeed disagrees with GNSS ground speed and estimated wind") X(FLT_BARO_ALT_UNREL, 217u, AZOS_SEV_ADVISORY, "Pressure altitude disagrees with GNSS altitude") X(FLT_BARO_VS_UNREL, 218u, AZOS_SEV_ADVISORY, "Pressure vertical speed disagrees with GNSS vertical speed") X(FLT_HDG_DISAGREE, 219u, AZOS_SEV_CAUTION, "Magnetic heading disagrees with the AHRS heading") X(FLT_NAV_GNSS_REJECT, 220u, AZOS_SEV_ADVISORY, "GNSS rejected by the navigation innovation gate") X(FLT_NAV_RESET, 221u, AZOS_SEV_CAUTION, "Navigation filter diverged and was reset") X(FLT_OS_DEADLINE, 230u, AZOS_SEV_CAUTION, "AZOS frame deadline missed in real time") X(FLT_CCDL_LENGTH, 300u, AZOS_SEV_CAUTION, "CCDL message of the wrong length for its channel") X(FLT_CCDL_CRC, 301u, AZOS_SEV_CAUTION, "CCDL message CRC-32 wrong") X(FLT_CCDL_VERSION, 302u, AZOS_SEV_CAUTION, "CCDL message layout version unknown") X(FLT_CCDL_TYPE, 303u, AZOS_SEV_CAUTION, "CCDL message type not that of its channel") X(FLT_CCDL_LANE, 304u, AZOS_SEV_CAUTION, "CCDL message lane field not the sending lane") X(FLT_FMS_DISAGREE, 305u, AZOS_SEV_CAUTION, "Lanes' FMS state (active route, leg, phase) disagree") X(FLT_FMS_OBST_CRC, 310u, AZOS_SEV_CAUTION, "Obstacle list refused by the FMS: CRC mismatch") X(FLT_FMS_OBST_VALUE, 311u, AZOS_SEV_CAUTION, "Obstacle list refused by the FMS: count, shape, position, size, heading or height") X(FLT_FMS_OBST_MISMATCH, 312u, AZOS_SEV_CAUTION, "Lanes disagree on the obstacle list") X(FLT_FMS_OBST_MISSING, 313u, AZOS_SEV_CAUTION, "No agreed obstacle list for the loaded route") X(FLT_FMS_PLAN_GOAL, 314u, AZOS_SEV_CAUTION, "No path: a waypoint or the landing column is inside an obstacle's margin") X(FLT_FMS_NO_PATH, 315u, AZOS_SEV_CAUTION, "No path round or over the obstacles") X(FLT_FMS_PROXIMITY, 316u, AZOS_SEV_CAUTION, "Aircraft closer to an obstacle than the proximity limit") X(FLT_FMS_GA_BLOCKED, 317u, AZOS_SEV_CAUTION, "Go-around blocked by an obstacle: hover") X(FLT_LAW_GND_SPEED, 240u, AZOS_SEV_ADVISORY, "Forward-flight mode selected on ground speed less the last wind: no usable airspeed") X(FLT_TR_DRIVE_FAIL, 241u, AZOS_SEV_WARNING, "Tail rotor drive failure: gearbox speed below the rotor speed and the yaw not " "answering, in two lanes") X(FLT_TR_SPEED_LOW, 242u, AZOS_SEV_WARNING, "Tail gearbox output speed below the rotor speed") X(FLT_TR_AUTOROT, 243u, AZOS_SEV_CAUTION, "Engines commanded to idle by the flight computers: automatic autorotative landing") X(FLT_TR_NO_HOVER, 244u, AZOS_SEV_ADVISORY, "Hover modes not available: tail rotor drive failed in flight") X(FLT_TR_SPD_UNCONFIRMED, 245u, AZOS_SEV_ADVISORY, "Tail gearbox speed low for 3 s without a yaw disturbance: speed sensing suspected") X(FLT_FMS_ROUTE_TERRAIN, 260u, AZOS_SEV_CAUTION, "Route upload: a leg below its minimum safe altitude") X(FLT_FMS_BELOW_MSA, 261u, AZOS_SEV_CAUTION, "Below the minimum safe altitude of the active leg") X(FLT_FMS_FUEL_DEST, 262u, AZOS_SEV_CAUTION, "Fuel predicted at the destination below the final reserve") X(FLT_ELEC_DATA, 340u, AZOS_SEV_CAUTION, "Electrical power monitor data missing or invalid for 1 s") X(FLT_ELEC_GEN_OFF, 341u, AZOS_SEV_CAUTION, "Generator off line with its engine running for 1 s") X(FLT_ELEC_BUS_OFF, 342u, AZOS_SEV_CAUTION, "Bus voltage below 16 V for 0.5 s") X(FLT_ELEC_BATT_ONLY, 343u, AZOS_SEV_WARNING, "No generator on line and the battery discharging, in flight or with an engine running, " "for 1 s") X(FLT_ELEC_BATT_LOW, 344u, AZOS_SEV_WARNING, "On battery only with less than 5 min of endurance for 1 s") X(FLT_ELEC_BATT_OFF, 345u, AZOS_SEV_CAUTION, "Battery not connected to the battery bus for 1 s") X(FLT_ELEC_BATT_DISCH, 346u, AZOS_SEV_CAUTION, "Battery discharging with a generator or external power on line for 10 s") X(FLT_ELEC_TIE_OPEN, 347u, AZOS_SEV_ADVISORY, "Bus tie open for 1 s") X(FLT_PWR_INTERRUPT, 350u, AZOS_SEV_CAUTION, "Lane supply interrupted and back within the hold-up time: ridden through") X(FLT_PWR_SHUTDOWN, 351u, AZOS_SEV_CAUTION, "Lane supply lost for 150 ms: the lane disengaged and announced its power-down") X(FLT_PWR_LANE_AWAY, 352u, AZOS_SEV_CAUTION, "Another lane announced its power-down and has not rejoined") X(FLT_PWR_REJOIN, 353u, AZOS_SEV_CAUTION, "A lane re-engaged by itself after a power loss") X(FLT_PWR_REJOIN_LIMIT, 354u, AZOS_SEV_CAUTION, "A lane lost its power PWR_REJOIN_MAX times: its next power-down is a lane failure") X(FLT_BACKUP_ACTIVE, 360u, AZOS_SEV_WARNING, "The backup control unit flies the aircraft: an MCE channel of the lane is in backup " "mode") X(FLT_BACKUP_UNAVAIL, 361u, AZOS_SEV_CAUTION, "The backup control unit is not heard by the MCE channels of the lane for 1 s") X(FLT_MON_TRIP, 370u, AZOS_SEV_CAUTION, "A lane monitor has tripped: the lane's command stayed outside its band and the lane is " "cut off") X(FLT_MON_FAIL, 371u, AZOS_SEV_CAUTION, "A lane monitor is not able to check for 1 s: the lane has no protection against a " "common wrong command") X(FLT_ENGAGE_RB, 372u, AZOS_SEV_ADVISORY, "The engage relay of this lane reads other than the lane commands it: failed open, " "welded, or opened by a cause the lane does not know") X(FLT_VIS_FAIL, 280u, AZOS_SEV_CAUTION, "No valid sensed-obstacle report agreed by the lanes for 1 s, once one has been seen or " "10 s after the unit's first report: the vision computer, its cameras or its links have " "failed, or it cannot see") X(FLT_VIS_LINK, 281u, AZOS_SEV_ADVISORY, "This lane's link from the vision computer has carried no accepted report for 0.5 s, " "once one has been heard") X(FLT_VIS_REPORT, 282u, AZOS_SEV_ADVISORY, "A report on this lane's link from the vision computer was refused (held 2 s)") X(FLT_VIS_VOTE, 283u, AZOS_SEV_ADVISORY, "The lanes have offered different sensed-obstacle reports with the same counter, or kept " "different sensed obstacles, for 1 s") X(FLT_VIS_IMPLAUSIBLE, 284u, AZOS_SEV_ADVISORY, "A sensed obstacle was refused as implausible: too far from the aircraft, too small or " "too large, or its top too far from the ground (held 2 s)") X(FLT_VIS_AHEAD, 285u, AZOS_SEV_CAUTION, "A sensed obstacle is ahead within 15 s on the ground track, or the FMS is avoiding one " "(and for 3 s after)") X(FLT_VIS_FULL, 286u, AZOS_SEV_CAUTION, "A sensed obstacle kept by the lanes did not fit in the obstacle map: the FMS holds a " "hover") X(FLT_FMS_GA_STRAIGHT, 380u, AZOS_SEV_CAUTION, "No go-around racetrack is clear of the obstacles or the terrain: the FMS climbs " "straight ahead to a safe altitude and hovers there") X(FLT_FMS_GA_OTHER, 381u, AZOS_SEV_ADVISORY, "The first go-around racetrack (to the right, the re-entry fix 3 km out) is not clear: " "another is flown") X(FLT_FMS_GA_NO_TERRAIN, 382u, AZOS_SEV_ADVISORY, "Go-around flown without a terrain check: the route declares no go-around terrain " "minimum (manual route, or terrain check off)") X(FLT_HGT_INVALID, 385u, AZOS_SEV_CAUTION, "Height above ground declared invalid: no radar altimeter tracks and the height without " "the radar does not confirm them out of range") X(FLT_RA_NO_TRACK, 386u, AZOS_SEV_ADVISORY, "Radar altimeter without a track where the height without the radar is within its range " "(logged for maintenance; the crew sees HEIGHT INVALID)") X(FLT_ECU_FUEL_REV, 400u, AZOS_SEV_CAUTION, "A fuel metering unit is on its hydromechanical reversion governor: no channel of the " "engine control unit drives it") X(FLT_ECU_REV_FAIL, 401u, AZOS_SEV_CAUTION, "The pre-flight test of a fuel metering unit's reversion failed") X(FLT_ECU_CHANNEL, 402u, AZOS_SEV_CAUTION, "A channel of an engine control unit is not healthy or not heard: the unit has no " "standby") X(FLT_ECU_NO_LANE, 403u, AZOS_SEV_CAUTION, "An engine control unit hears no lane and governs alone, while this lane hears it") X(FLT_ECU_REV_UNTESTED, 404u, AZOS_SEV_ADVISORY, "FLY selected on the ground and the reversion of the fuel metering unit has not been " "tested since the unit's power-up") X(FLT_VIS_LIDAR, 390u, AZOS_SEV_CAUTION, "No valid sensed-obstacle report with the lidar agreed by the lanes for 1 s, once one " "has been seen or 10 s after the unit's first report: the obstacle lidar is lost, " "failed, switched off or sees too short in the weather") X(FLT_VIS_RESTART, 392u, AZOS_SEV_ADVISORY, "The vision computer started again: after no accepted report for 0.5 s this lane's link " "carried 3 good reports in a row with message counters rising by 1 behind the last one " "accepted, and the lane took up the new sequence (held 2 s)") X(FLT_VIS_NO_REPORT, 391u, AZOS_SEV_ADVISORY, "No report of the vision computer agreed by the lanes for 1 s, once a frame of it has " "come: the unit is silent or every report is refused (layout version, CRC, length); held " "as VISION FAIL is")` |  |  | The codes above as X(name, code, severity, text), for tables of names and severities (severity on the AZOS scale of azos_faults.h) |
| `FCS_FAULTS_MAINT(X)` | `X(FLT_PBIT_CPU, 1u, "PBIT CPU") X(FLT_PBIT_RAM, 2u, "PBIT RAM") X(FLT_PBIT_ROM, 3u, "PBIT ROM CRC") X(FLT_PBIT_NVM, 4u, "PBIT NVM") X(FLT_PBIT_WDG, 5u, "PBIT WATCHDOG") X(FLT_PBIT_CONFIG, 6u, "PBIT CONFIG CRC") X(FLT_PBIT_IO, 7u, "PBIT IO WRAP") X(FLT_PBIT_CCDL, 8u, "PBIT CCDL") X(FLT_PBIT_SENSORS, 9u, "PBIT SENSORS") X(FLT_FAULT_CLEARED, 10u, "FAULT CLEARED") X(FLT_SENSOR, 20u, "SENSOR") X(FLT_INPUT, 21u, "INPUT") X(FLT_CCDL_LINK, 30u, "CCDL LINK") X(FLT_LANE_VOTED_OUT, 31u, "LANE VOTED OUT") X(FLT_LANE_WRAP, 32u, "OUTPUT WRAP") X(FLT_LANE_MISCOMPARE, 33u, "LANE MISCOMPARE") X(FLT_OS_BUDGET, 40u, "OS BUDGET") X(FLT_OS_OVERRUN, 41u, "OS FRAME OVERRUN") X(FLT_OS_SEQUENCE, 42u, "OS SEQUENCE") X(FLT_OS_OTHER, 43u, "OS ERROR") X(FLT_ACT_TRACK, 50u, "SERVO TRACKING") X(FLT_HYD_LOW, 55u, "HYD PRESS LOW") X(FLT_POWER_LOW, 56u, "POWER LOW") X(FLT_ENG_FAIL, 60u, "ENGINE FAIL") X(FLT_ENG_START_ABORT, 61u, "START ABORT") X(FLT_ENG_OVERTEMP, 62u, "ENGINE TOT") X(FLT_ENG_OVERTORQUE, 63u, "ENGINE TORQUE") X(FLT_ENG_N1_HIGH, 64u, "ENGINE N1") X(FLT_ENG_FLAMEOUT, 65u, "ENGINE FLAMEOUT") X(FLT_NR_LOW, 70u, "ROTOR LOW") X(FLT_NR_HIGH, 71u, "ROTOR HIGH") X(FLT_LAW_DEGRADED, 80u, "LAW DEGRADED") X(FLT_LAW_DIRECT, 81u, "LAW DIRECT") X(FLT_IBIT_FAIL, 90u, "IBIT FAIL") X(FLT_CUE_WRITE, 91u, "INCEPTOR CUE OUTPUT") X(FLT_CUE_ENG_DATA, 92u, "CUE ENGINE DATA") X(FLT_CUE_NAV_DATA, 93u, "CUE NAV DATA") X(FLT_MCE_CMD_TIMEOUT, 100u, "MCE CMD TIMEOUT") X(FLT_MCE_CMD_INVALID, 101u, "MCE CMD INVALID") X(FLT_MCE_LVDT, 102u, "MCE LVDT") X(FLT_MCE_COIL_OPEN, 103u, "MCE COIL OPEN") X(FLT_MCE_COIL_SHORT, 104u, "MCE COIL SHORT") X(FLT_MCE_PWR_STAGE, 105u, "MCE POWER STAGE") X(FLT_MCE_ISENSE, 106u, "MCE CURRENT SENSOR") X(FLT_MCE_OVERTEMP, 107u, "MCE OVERTEMP") X(FLT_MCE_UNDERVOLT, 108u, "MCE UNDERVOLT") X(FLT_MCE_HALT, 109u, "MCE HALT") X(FLT_MCE_BUS_LOSS, 110u, "MCE BUS LOSS") X(FLT_MCE_STATUS_INVALID, 111u, "MCE STATUS INVALID") X(FLT_MCE_NO_STATUS, 112u, "MCE NO STATUS") X(FLT_MCE_PBIT, 113u, "MCE SELF-TEST") X(FLT_MCE_TEMP_WARN, 114u, "MCE TEMP HIGH") X(FLT_ACT_RAM_JAM, 120u, "ACT RAM JAM") X(FLT_ACT_SPOOL_JAM, 121u, "ACT SPOOL JAM") X(FLT_ACT_BYPASS1, 122u, "ACT BYPASS 1 OPEN") X(FLT_ACT_BYPASS2, 123u, "ACT BYPASS 2 OPEN") X(FLT_ACT_FORCE_FIGHT, 124u, "ACT FORCE FIGHT") X(FLT_ACT_NO_CHANNEL, 125u, "ACT NO CHANNEL") X(FLT_ACT_IBIT_CHANNEL, 126u, "ACT IBIT CHANNEL") X(FLT_FMS_ROUTE_CRC, 130u, "FMS ROUTE CRC") X(FLT_FMS_ROUTE_COUNT, 131u, "FMS ROUTE COUNT") X(FLT_FMS_ROUTE_VALUE, 132u, "FMS ROUTE VALUE") X(FLT_FMS_ROUTE_TYPE, 133u, "FMS ROUTE TYPE") X(FLT_FMS_ROUTE_LAND, 134u, "FMS ROUTE LANDING") X(FLT_FMS_ROUTE_LEG, 135u, "FMS ROUTE LEG") X(FLT_FMS_ROUTE_FINAL, 136u, "FMS ROUTE FINAL") X(FLT_FMS_ROUTE_MISMATCH, 137u, "FMS ROUTE MISMATCH") X(FLT_FMS_SEQUENCE, 138u, "FMS SEQUENCING") X(FLT_FMS_UNSTABLE, 139u, "FMS UNSTABLE APPROACH") X(FLT_FMS_GA_LIMIT, 140u, "FMS GO-AROUND LIMIT") X(FLT_FMS_BANK_LIMIT, 141u, "FMS BANK LIMIT") X(FLT_FMS_PATH_LIMIT, 142u, "FMS PATH LIMIT") X(FLT_FMS_NAV_LOST, 143u, "FMS NAV INVALID") X(FLT_FMS_NAV_RANGE, 144u, "FMS NAV RANGE") X(FLT_FMS_ELEV, 145u, "FMS FIELD ELEVATION") X(FLT_ENG_OIL_PRESS, 150u, "ENG OIL PRESS") X(FLT_ENG_OIL_TEMP, 151u, "ENG OIL TEMP") X(FLT_ENG_CHIP, 152u, "ENG CHIP") X(FLT_ENG_N2_HIGH, 153u, "ENG N2 OVERSPEED") X(FLT_ENG_OSP_TRIP, 154u, "ENG OVERSPEED TRIP") X(FLT_ENG_FREEWHEEL, 155u, "FREEWHEEL SLIP") X(FLT_FUEL_PRESS, 156u, "FUEL PRESS") X(FLT_FUEL_FILTER, 157u, "FUEL FILTER") X(FLT_FUEL_PUMP, 158u, "FUEL BOOST PUMP") X(FLT_FUEL_XFER, 159u, "FUEL XFER PUMP") X(FLT_FUEL_LOW_LEVEL, 160u, "FUEL LOW LEVEL") X(FLT_ENG_MON_INVALID, 161u, "ENG MON SENSOR INVALID") X(FLT_ENG_MON_RANGE, 162u, "ENG MON RANGE") X(FLT_MGB_OIL_PRESS, 170u, "MGB OIL PRESS") X(FLT_MGB_OIL_TEMP, 171u, "MGB OIL TEMP") X(FLT_MGB_CHIP, 172u, "MGB CHIP") X(FLT_TGB_CHIP, 173u, "TGB CHIP") X(FLT_TGB_OIL_TEMP, 174u, "TGB OIL TEMP") X(FLT_VIB_MR_1R, 175u, "VIB MR 1/REV") X(FLT_VIB_MR_NR, 176u, "VIB MR N/REV") X(FLT_VIB_TR_SHAFT, 177u, "VIB TR SHAFT") X(FLT_FUEL_LOW_QTY, 178u, "FUEL LOW QTY") X(FLT_FUEL_LEAK, 179u, "FUEL LEAK") X(FLT_DT_SENS_INVALID, 180u, "DT SENSOR INVALID") X(FLT_DT_SENS_RANGE, 181u, "DT SENSOR RANGE") X(FLT_FUEL_SENS_INVALID, 182u, "FUEL SENSOR INVALID") X(FLT_FUEL_SENS_RANGE, 183u, "FUEL QTY RANGE") X(FLT_RBRK_START, 184u, "RBRK START") X(FLT_RBRK_ENG_RUN, 185u, "RBRK ENG RUN: inspect the brake disc and pads") X(FLT_RBRK_NR_HIGH, 186u, "RBRK NR HIGH: maintenance assessment of the brake (AAIB-28975)") X(FLT_SENSOR_INVALID, 200u, "SENSOR INVALID") X(FLT_IMU_STATUS, 201u, "IMU STATUS") X(FLT_IMU_TEMP, 202u, "IMU TEMP") X(FLT_IMU_STUCK, 203u, "IMU FROZEN") X(FLT_IMU_SELFTEST, 204u, "IMU SELF-TEST") X(FLT_PRESS_RANGE, 205u, "PITOT-STATIC RANGE") X(FLT_PITOT_HEAT, 206u, "PITOT HEAT") X(FLT_TAT_HEAT, 207u, "TAT PROBE HEAT") X(FLT_TAT_RANGE, 208u, "TAT PROBE RANGE") X(FLT_TAT_MISCOMPARE, 209u, "TAT PROBE MISCOMPARE") X(FLT_MAG_RANGE, 210u, "MAG FIELD RANGE") X(FLT_MAG_STUCK, 211u, "MAG FROZEN") X(FLT_COND_FILTER, 212u, "INPUT FILTER RESET") X(FLT_NOTCH_SCHED, 213u, "ROTOR NOTCH UNSCHEDULED") X(FLT_INCEPT_SPIKE, 214u, "INCEPTOR SPIKES") X(FLT_BTN_STUCK, 215u, "BUTTON STUCK") X(FLT_AIRSPEED_UNREL, 216u, "AIRSPEED UNRELIABLE") X(FLT_BARO_ALT_UNREL, 217u, "BARO ALT UNRELIABLE") X(FLT_BARO_VS_UNREL, 218u, "BARO VS UNRELIABLE") X(FLT_HDG_DISAGREE, 219u, "HEADING DISAGREE") X(FLT_NAV_GNSS_REJECT, 220u, "NAV GNSS REJECTED") X(FLT_NAV_RESET, 221u, "NAV FILTER RESET") X(FLT_OS_DEADLINE, 230u, "OS DEADLINE") X(FLT_CCDL_LENGTH, 300u, "CCDL MSG LENGTH") X(FLT_CCDL_CRC, 301u, "CCDL MSG CRC") X(FLT_CCDL_VERSION, 302u, "CCDL MSG VERSION") X(FLT_CCDL_TYPE, 303u, "CCDL MSG TYPE") X(FLT_CCDL_LANE, 304u, "CCDL MSG LANE") X(FLT_FMS_DISAGREE, 305u, "FMS LANE DISAGREE") X(FLT_FMS_OBST_CRC, 310u, "FMS OBST CRC") X(FLT_FMS_OBST_VALUE, 311u, "FMS OBST VALUE") X(FLT_FMS_OBST_MISMATCH, 312u, "FMS OBST MISMATCH") X(FLT_FMS_OBST_MISSING, 313u, "FMS OBST MISSING") X(FLT_FMS_PLAN_GOAL, 314u, "FMS PLAN WPT BLOCKED") X(FLT_FMS_NO_PATH, 315u, "FMS NO PATH") X(FLT_FMS_PROXIMITY, 316u, "FMS OBST PROXIMITY") X(FLT_FMS_GA_BLOCKED, 317u, "FMS GA BLOCKED") X(FLT_LAW_GND_SPEED, 240u, "LAW ON GND SPEED") X(FLT_TR_DRIVE_FAIL, 241u, "TR DRIVE FAIL") X(FLT_TR_SPEED_LOW, 242u, "TR SPEED LOW") X(FLT_TR_AUTOROT, 243u, "TR AUTOROTATION") X(FLT_TR_NO_HOVER, 244u, "TR NO HOVER") X(FLT_TR_SPD_UNCONFIRMED, 245u, "TR SPEED UNCONFIRMED") X(FLT_FMS_ROUTE_TERRAIN, 260u, "FMS ROUTE TERRAIN") X(FLT_FMS_BELOW_MSA, 261u, "FMS BELOW MSA") X(FLT_FMS_FUEL_DEST, 262u, "FMS FUEL DEST") X(FLT_ELEC_DATA, 340u, "ELEC DATA") X(FLT_ELEC_GEN_OFF, 341u, "ELEC GEN OFF") X(FLT_ELEC_BUS_OFF, 342u, "ELEC BUS OFF") X(FLT_ELEC_BATT_ONLY, 343u, "ELEC BATT ONLY") X(FLT_ELEC_BATT_LOW, 344u, "ELEC BATT LOW") X(FLT_ELEC_BATT_OFF, 345u, "ELEC BATT OFF") X(FLT_ELEC_BATT_DISCH, 346u, "ELEC BATT DISCH") X(FLT_ELEC_TIE_OPEN, 347u, "ELEC TIE OPEN") X(FLT_PWR_INTERRUPT, 350u, "PWR INTERRUPT") X(FLT_PWR_SHUTDOWN, 351u, "PWR SHUTDOWN") X(FLT_PWR_LANE_AWAY, 352u, "PWR LANE AWAY") X(FLT_PWR_REJOIN, 353u, "PWR REJOIN") X(FLT_PWR_REJOIN_LIMIT, 354u, "PWR REJOIN LIMIT") X(FLT_BACKUP_ACTIVE, 360u, "BACKUP ACTIVE") X(FLT_BACKUP_UNAVAIL, 361u, "BACKUP UNAVAILABLE") X(FLT_MON_TRIP, 370u, "MON TRIP") X(FLT_MON_FAIL, 371u, "MON FAIL") X(FLT_ENGAGE_RB, 372u, "ENGAGE RELAY") X(FLT_VIS_FAIL, 280u, "VISION FAIL") X(FLT_VIS_LINK, 281u, "VISION LINK") X(FLT_VIS_REPORT, 282u, "VISION REPORT") X(FLT_VIS_VOTE, 283u, "VISION VOTE") X(FLT_VIS_IMPLAUSIBLE, 284u, "VISION IMPLAUSIBLE") X(FLT_VIS_AHEAD, 285u, "OBSTACLE AHEAD") X(FLT_VIS_FULL, 286u, "VISION MAP FULL") X(FLT_FMS_GA_STRAIGHT, 380u, "FMS GA STRAIGHT") X(FLT_FMS_GA_OTHER, 381u, "FMS GA OTHER SIDE") X(FLT_FMS_GA_NO_TERRAIN, 382u, "FMS GA TERRAIN NOT CHECKED") X(FLT_HGT_INVALID, 385u, "HEIGHT INVALID") X(FLT_RA_NO_TRACK, 386u, "RADALT NO TRACK") X(FLT_ECU_FUEL_REV, 400u, "ENG FUEL REV") X(FLT_ECU_REV_FAIL, 401u, "ENG REV FAIL") X(FLT_ECU_CHANNEL, 402u, "ENG ECU CHANNEL") X(FLT_ECU_NO_LANE, 403u, "ENG ECU NO LANE") X(FLT_ECU_REV_UNTESTED, 404u, "ENG REV UNTESTED") X(FLT_VIS_LIDAR, 390u, "LIDAR FAIL") X(FLT_VIS_RESTART, 392u, "VISION RESTART") X(FLT_VIS_NO_REPORT, 391u, "VISION NO REPORT")` |  |  | The codes above as X(name, code, maintenance message): the name the maintenance port, the maintenance page and the bus monitor show (maint in faults/fcs.ini) |

#### `apps/fcs/include/fcs_filter_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `FCP_PI` | `3.14159265f` |  |  | pi |
| `FCP_P0` | `101325.0f` |  |  | ISA sea-level pressure, Pa |
| `FCP_A0` | `340.294f` |  | m/s | ISA sea-level speed of sound |
| `FCP_T0_K` | `288.15f` |  |  | ISA sea-level temperature, K |
| `FCP_C_TO_K` | `273.15f` |  |  | Celsius to kelvin, K |
| `FCP_R_AIR` | `287.05287f` |  |  | Specific gas constant of dry air, J/(kg K) |
| `FCP_GAMMA` | `1.4f` |  |  | Ratio of specific heats |
| `FCP_RHO0` | `1.225f` |  | kg/m^3 | ISA sea-level density |
| `FCP_ST_A` | `0.2f` |  |  | Saint-Venant: (gamma - 1) / 2 |
| `FCP_ST_E` | `3.5f` |  |  | Saint-Venant: gamma / |
| `FCP_ST_INV_E` | `0.2857143f` |  |  | 1 / FCP_ST_E = 2/7 |
| `FCP_ST_K` | `5.0f` |  |  | 2 / |
| `FCP_ISA_H_K` | `44330.77f` |  | m | ISA troposphere: h = K (1 - (p/p0)^N) |
| `FCP_ISA_H_N` | `0.1902632f` |  |  | ISA troposphere exponent R L / g |
| `FCP_ISA_RHO_N` | `0.2349690f` |  |  | ISA troposphere density exponent 1 / (g / (L R) - 1) |
| `FCP_ISA_H_INV_N` | `5.255876f` |  |  | 1 / FCP_ISA_H_N: p / p0 = (1 - h / K)^5.255876 |
| `FCP_ISA_LAPSE` | `0.0065f` |  |  | ISA troposphere temperature lapse rate, K/m |
| `FCP_ISA_RATIO_MIN` | `0.5f` |  |  | Lowest 1 - h / K used (h about 22 km), keeps powf in range |
| `FCP_ISA_RATIO_MAX` | `1.2f` |  |  | Highest 1 - h / K used |
| `FCP_TS_MIN_K` | `180.0f` |  |  | Lowest static temperature used, K |
| `FCP_TS_MAX_K` | `350.0f` |  |  | Highest static temperature used, K |
| `FCP_TAT_RECOVERY` | `0.98f` |  |  | Air temperature probe recovery factor |
| `FCP_BLADES` | `4.0f` |  |  | Main-rotor blades: notch at the 4/rev blade-passage frequency |
| `FCP_ROTOR_HZ_100` | `6.605f` |  | Hz | Rotor frequency at 100 % NR (41.5 rad/s) |
| `FCP_NR_FULL` | `100.0f` |  | % | NR of FCP_ROTOR_HZ_100 |
| `FCP_NOTCH_NR_MIN` | `50.0f` |  | % | Below this NR the notch is bypassed (no rotor vibration to remove) |
| `FCP_NOTCH_Q` | `3.0f` |  |  | Notch quality factor: -3 dB width f0/3 (8.8 Hz at 26.4 Hz), 2.2 deg lag at 3 Hz |
| `FCP_ACC_LP_HZ` | `10.0f` |  | Hz | Accelerometer 2nd-order Butterworth low-pass |
| `FCP_FS_HZ` | `((azos_f32)FCS_RATE_HZ)` |  | Hz | Filter sample rate (FCS frame) |
| `FCP_TUSTIN_K` | `(2.0f * FCP_FS_HZ)` |  | 1/s | Constant 2/T of the bilinear (Tustin) transform s = (2/T) (z - 1) / (z + 1) at the filter sample rate (TOT lead compensation) |
| `FCP_NYQ_MARGIN` | `0.45f` |  |  | Highest notch frequency as a fraction of the sample rate |
| `FCP_BW_Q` | `0.70710678f` |  |  | Butterworth quality factor 1/sqrt(2) |
| `FCP_EVENT_HOLD` | `FCS_FRAMES(1000u)` |  | frames | Frames a one-frame event (filter reset) stays reported, so the 40 Hz fault process sees it (1 s) |
| `FCP_NR_STARTUP` | `FCS_FRAMES(1000u)` |  | frames | Frames after start before an invalid rotor speed is reported (1 s) |
| `FCP_TOT_TAU` | `0.6f` |  | s | TOT thermocouple time constant cancelled by the lead compensation |
| `FCP_TOT_LEAD_F` | `0.05f` |  | s | Lead-compensation filter time constant |
| `FCP_STICK_LP_HZ` | `8.0f` |  | Hz | Inceptor 2nd-order low-pass |
| `FCP_SPIKE_THR` | `0.02f` |  | fraction of half-span | A sample this far from both neighbours, in the same direction, is a spike (10x tremor, 1 % of span) |
| `FCP_SPIKE_WINDOW` | `FCS_FRAMES(1000u)` |  | frames | Spike-rate window (1 s) |
| `FCP_SPIKE_MAX` | `8u` |  |  | More spikes than this in a window: intermittent inceptor sensor, count |
| `FCP_STICK_DB` | `0.05f` |  | fraction | Cyclic and pedal dead band |
| `FCP_STICK_HYST` | `0.01f` |  |  | Hysteresis above the dead band to leave the centre |
| `FCP_DETENT` | `0.05f` |  |  | Collective detent half-width around mid lever |
| `FCP_DETENT_HYST` | `0.01f` |  |  | Hysteresis to leave the detent |
| `FCP_LEVER_MID` | `0.5f` |  |  | Collective detent centre |
| `FCP_BTNS` | `16u` |  |  | Buttons in the button word, count |
| `FCP_BTN_LOCKOUT` | `FCS_FRAMES(350u)` |  | frames | Frames a button is ignored after an accepted press |
| `FCP_BTN_STUCK` | `FCS_FRAMES(5000u)` |  | frames | Frames pressed without a break before the button counts as stuck (5 s) |
| `FCP_IMU_TEMP_MIN` | `(-40.0f)` |  | deg C | Lowest operating IMU temperature |
| `FCP_IMU_TEMP_MAX` | `85.0f` |  | deg C | Highest operating IMU temperature |
| `FCP_IMU_TEMP_PERSIST` | `FCS_FRAMES(1000u)` |  | frames | Over-temperature persistence (1 s) |
| `FCP_IMU_STATUS_BAD` | `(HAL_IMU_ST_GYRO_SAT \| HAL_IMU_ST_ACC_SAT \| HAL_IMU_ST_BIT_FAIL)` |  |  | Status bits that invalidate the IMU data |
| `FCP_IMU_N` | `6u` |  |  | IMU values: p, q, r, ax, ay, az, count |
| `FCP_IMU_ACC0` | `3u` |  |  | Index of the first acceleration, count |
| `FCP_MAG_N` | `3u` |  |  | Magnetometer values: bx, by, bz, count |
| `FCP_INC_N` | `4u` |  |  | Inceptors: lon, lat, coll, ped, count |
| `FCP_MEDIAN_HIST` | `2u` |  |  | Past raw samples kept per inceptor for the spike filter (fcs_cond_t::stick_hist), count |
| `FCP_IMU_STUCK` | `FCS_FRAMES(100u)` |  | frames | Identical raw IMU frames, while the vote changes, that mean a frozen IMU (100 ms) |
| `FCP_MAG_STUCK` | `FCS_FRAMES(1000u)` |  | frames | Identical raw magnetometer frames, while the vote changes, that mean a frozen sensor |
| `FCP_MOVE_RATE` | `1.0e-4f` |  | rad/s | Voted rate change per frame that counts as motion |
| `FCP_MOVE_ACC` | `1.0e-3f` |  | m/s^2 | Voted acceleration change per frame that counts as motion |
| `FCP_MOVE_MAG` | `1.0f` |  |  | Voted field change per frame that counts as motion, nT |
| `FCP_PS_MIN` | `10000.0f` |  |  | Lowest plausible static pressure, Pa |
| `FCP_PS_MAX` | `110000.0f` |  |  | Highest plausible static pressure, Pa |
| `FCP_QC_MIN` | `(-500.0f)` |  |  | Lowest plausible impact pressure, Pa |
| `FCP_QC_MAX` | `20000.0f` |  |  | Highest plausible impact pressure, Pa |
| `FCP_PRESS_PERSIST` | `FCS_FRAMES(100u)` |  | frames | Pressure out-of-range persistence (100 ms) |
| `FCP_RATE_TAU` | `0.5f` |  | s | Pressure vertical-speed filter time constant |
| `FCP_TAT_MIN` | `(-70.0f)` |  | deg C | Lowest plausible air temperature probe reading |
| `FCP_TAT_MAX` | `100.0f` |  | deg C | Highest plausible air temperature probe reading |
| `FCP_HEAT_MIN_A` | `1.0f` |  |  | Probe heater current below which the heater has failed, A |
| `FCP_HEAT_PERSIST` | `FCS_FRAMES(2000u)` |  | frames | Heater-current persistence (2 s) |
| `FCP_MAG_F_NOM` | `49500.0f` |  |  | Expected field strength at the operating area, nT |
| `FCP_MAG_F_TOL` | `0.3f` |  | fraction | Allowed field-strength deviation |
| `FCP_MAG_RANGE_PERSIST` | `FCS_FRAMES(1000u)` |  | frames | Field-strength persistence (1 s) |
| `FCP_RADALT_THR_K` | `0.06f` |  | fraction | Radar-altimeter miscompare threshold growth with height (2 x 3 sigma of 0.5 % scale error, high level) |
| `FCP_AIR_LOWSPEED` | `15.0f` |  | m/s | Below this voted airspeed the airspeed and pressure vertical-speed miscompares are not counted (rotor downwash) |
| `FCP_MAG_THR` | `4000.0f` |  |  | Magnetometer miscompare threshold per axis, nT |
| `FCP_TAT_THR` | `5.0f` |  | deg C | Air temperature probe miscompare threshold |
| `FCP_TAT_PERSIST` | `FCS_FRAMES(10000u)` |  | frames | Air temperature probe miscompare persistence (10 s) |
| `FCP_INVALID_PERSIST` | `{ FCS_FRAMES(100u), FCS_FRAMES(100u), FCS_FRAMES(500u), FCS_FRAMES(2000u), FCS_FRAMES(5000u), FCS_FRAMES(100u), FCS_FRAMES(100u), FCS_FRAMES(500u), FCS_FRAMES(500u), FCS_FRAMES(100u), FCS_FRAMES(1000u) }` |  | frames | Persistence of a sensor's invalid indication before it is reported, frames, by sensor group: IMU, AHRS 100 ms; air data 0.5 s; radar altimeter 2 s (dropouts at the range limit and in steep bank); GNSS 5 s (short outages); inceptors, rotor speed, LVDTs 100 ms; engines 0.5 s; magnetometer 1 s |
| `FCP_ENG_TOT_PERSIST` | `FCS_HALF_FRAMES(1000u)` |  | half-rate frames | TOT above the limit for 1 s (thermocouple noise and lag), monitor frames |
| `FCP_ENG_TQ_PERSIST` | `FCS_HALF_FRAMES(500u)` |  | half-rate frames | Torque above the limit for 0.5 s, monitor frames |
| `FCP_ENG_N1_PERSIST` | `FCS_HALF_FRAMES(500u)` |  | half-rate frames | N1 above the limit for 0.5 s, monitor frames |
| `FCP_ECU_REV_PERSIST` | `FCS_HALF_FRAMES(50u)` |  | half-rate frames | The transfer valve of a fuel metering unit reported on its reversion governor for 50 ms, monitor frames, before ENG n FUEL REV |
| `FCP_ECU_SILENT_PERSIST` | `FCS_HALF_FRAMES(500u)` |  | half-rate frames | No status from either channel of the unit of a running engine for 0.5 s, monitor frames, before ENG n FUEL REV |
| `FCP_ECU_CH_PERSIST` | `FCS_HALF_FRAMES(1000u)` |  | half-rate frames | A channel of a unit not healthy or not heard for 1 s, monitor frames, before ENG n ECU |
| `FCP_ECU_LANES_PERSIST` | `FCS_HALF_FRAMES(1000u)` |  | half-rate frames | The channel in control reporting that it hears no lane for 1 s, monitor frames, before ENG n ECU |
| `FCP_ECU_UNTESTED_PERSIST` | `FCS_HALF_FRAMES(500u)` |  | half-rate frames | FLY selected on the ground with a running engine and no reversion test passed for 0.5 s, monitor frames, before ENG n REV UNTESTED |
| `FCP_ECU_TEST_HOLD` | `FCS_HALF_FRAMES(4000u)` |  | half-rate frames | Longest time the report "reversion test running" keeps ENG n FUEL REV off, on the ground (4 s), monitor frames |

#### `apps/fcs/include/fcs_fms.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `FMS_GA_TERRAIN` | `AZOS_U8_MAX` | `255` |  | Detail of FMS_FLT_GA_STRAIGHT and FMS_FLT_GA_BLOCKED when the terrain is in the way |

#### `apps/fcs/include/fcs_fms_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `FMS_DT` | `((azos_f32)AZOS_MAJOR_US * 1.0e-6f)` |  | s | FMS period |
| `FMS_STEPS(ms)` | `((((azos_u32)(ms) * 1000u) + (AZOS_MAJOR_US / 2u)) / AZOS_MAJOR_US)` |  |  | Number of FMS steps in ms milliseconds |
| `FMS_POS_MAX` | `GEO_FRAME_MAX` | `4e+06` | m | Largest distance of a waypoint from the route's reference point, and longest leg |
| `FMS_CM` | `0.01f` |  | m | Metres of one unit of the uploaded altitudes (cm) and metres per second of one unit of the uploaded speeds (cm/s) |
| `FMS_ALT_MIN` | `(-500.0f)` |  | m | Lowest waypoint or origin altitude above mean sea level |
| `FMS_ALT_MAX` | `6000.0f` |  | m | Highest waypoint or origin altitude above mean sea level |
| `FMS_SPD_MIN` | `5.0f` |  | m/s | Lowest leg speed |
| `FMS_SPD_MAX` | `75.0f` |  | m/s | Highest leg speed |
| `FMS_LEG_MIN` | `50.0f` |  | m | Shortest leg between two consecutive waypoints |
| `FMS_FINAL_MIN` | `500.0f` |  | m | Shortest final leg (to the landing point), m: room to settle on the approach |
| `FMS_AGREE_MS` | `1000u` |  | ms | Time a valid upload may wait for the other lanes to agree before it is rejected |
| `FMS_CRC_POLY` | `0xEDB88320u` | `3988292384` |  | Route CRC-32: reflected polynomial |
| `FMS_CRC_INIT` | `0xFFFFFFFFu` | `4294967295` |  | Route CRC-32: initial register value and final exclusive-or |
| `FMS_CRC_BITS` | `8u` |  | bits | Route CRC-32: bits per byte processed |
| `FMS_BYTE_MASK` | `0xFFu` | `255` |  | Mask of the least significant byte of a word, mask |
| `FMS_DISC_MS` | `2000u` |  | ms | AP DISCONNECT annunciation after the FMS drops itself |
| `FMS_L1_PER_V` | `4.5f` |  | s | L1 distance per m/s of ground speed, s: zeta T / pi with damping 0.707 and period 20 s |
| `FMS_L1_MIN` | `60.0f` |  | m | Shortest L1 distance |
| `FMS_L1_GAIN` | `2.0f` |  |  | Lateral acceleration gain of the L1 law (a = K V^2 sin(eta) / L1), dimensionless |
| `FMS_PHI_MAX` | `(30.0f * 0.0174532925f)` | `0.523599` | rad | Largest bank command of the FMS |
| `FMS_PHI_TURN` | `(20.0f * 0.0174532925f)` | `0.349066` | rad | Bank used to plan fly-by turns |
| `FMS_PHI_RATE` | `(10.0f * 0.0174532925f)` | `0.174533` | rad/s | Bank-command rate limit |
| `FMS_TURN_MAX` | `(120.0f * 0.0174532925f)` | `2.0944` | rad | Largest track change flown as a fly-by turn; larger changes are flown over |
| `FMS_TURN_MIN` | `(1.0f * 0.0174532925f)` | `0.0174533` | rad | Smallest track change flown as a turn; smaller changes are sequenced at the waypoint |
| `FMS_ICPT_FRAC` | `0.70710678f` |  |  | Cross-track error, as a fraction of L1, beyond which the path is intercepted at 45 deg |
| `FMS_ARC_AHEAD_MAX` | `1.5707963f` |  | rad | Largest angle around a turn's centre between the aircraft and its reference point |
| `FMS_TURN_V_MIN` | `10.0f` |  | m/s | Lowest speed used to plan a turn |
| `FMS_TURN_LEAD_FRAC` | `0.5f` |  |  | Largest fraction of either adjacent leg taken by a fly-by turn's lead distance |
| `FMS_K_XT` | `0.2f` |  | 1/s | Low-speed cross-track gain: lateral speed per m of cross-track error |
| `FMS_VXT_MAX` | `3.0f` |  | m/s | Low-speed cross-track speed limit |
| `FMS_K_H` | `0.25f` |  | 1/s | Altitude-error gain of the vertical path |
| `FMS_T_LOOK` | `2.0f` |  | s | Look-ahead used for the vertical feed-forward |
| `FMS_CLIMB_MAX` | `4.0f` |  | m/s | Largest climb rate in forward flight |
| `FMS_CLIMB_HOVER` | `1.5f` |  | m/s | Climb rate allowed in the hover (rising linearly to FMS_CLIMB_MAX at FMS_CLIMB_V) |
| `FMS_CLIMB_V` | `15.0f` |  | m/s | Ground speed from which the full climb rate is allowed |
| `FMS_CLIMB_OEI` | `1.0f` |  | m/s | Largest climb rate with one engine inoperative |
| `FMS_DESC_MAX` | `4.0f` |  | m/s | Largest descent rate |
| `FMS_TAN_DESC` | `0.0699268f` |  | m/m | Gradient of en-route descents (4 deg) |
| `FMS_TAN_APP` | `0.1227846f` |  | m/m | Gradient of the final approach glide path (7 deg) |
| `FMS_HOVER_HGT` | `15.0f` |  | m | Hover height above the landing point at the end of the approach |
| `FMS_FLOOR_HGT` | `15.0f` |  | m | Lowest height above the ground of the vertical path (radar height floor) |
| `FMS_D_FAF` | `2000.0f` |  | m | Distance of the final approach fix from the landing point |
| `FMS_CRZ_CAPTURE` | `5.0f` |  | m | CLIMB becomes CRUISE within this distance below the altitude target |
| `FMS_CRZ_LEAVE` | `30.0f` |  | m | CRUISE becomes CLIMB more than this distance below the altitude target |
| `FMS_DESC_MARGIN` | `1.0f` |  | m | The altitude target counts as a descent this far below the leg level |
| `FMS_V_APP` | `25.0f` |  | m/s | Approach ground speed at the final approach fix |
| `FMS_A_SLOW` | `0.3f` |  | m/s^2 | Deceleration before the final approach fix |
| `FMS_A_FIN` | `0.4f` |  | m/s^2 | Deceleration to the hover on the final approach and at hover points |
| `FMS_K_STOP` | `0.35f` |  | 1/s | Speed per m of distance close to a stop (position-capture gain) |
| `FMS_V_OEI` | `35.0f` |  | m/s | Safe single-engine speed (close to the minimum-power speed) |
| `FMS_CAPTURE_D` | `3.0f` |  | m | Distance from a hover or landing point that counts as over it |
| `FMS_CAPTURE_GS` | `1.5f` |  | m/s | Ground speed below which a hover or landing point can be captured |
| `FMS_DWELL_MS` | `10000u` |  | ms | Hover time at a hover point |
| `FMS_LAND_DH` | `3.0f` |  | m | Landing hover: largest height error before AUTO LAND |
| `FMS_LAND_GS` | `0.7f` |  | m/s | Landing hover: largest ground speed before AUTO LAND |
| `FMS_LAND_STABLE_MS` | `3000u` |  | ms | Landing hover: time stable before AUTO LAND |
| `FMS_LAND_WAIT_MS` | `20000u` |  | ms | Landing hover: AUTO LAND after this time even if not yet stable |
| `FMS_LAND_WAIT_D` | `5.0f` |  | m | Landing hover: largest distance from the landing point for the late AUTO LAND |
| `FMS_LAND_VS_OEI` | `0.4f` |  | m/s | Descent rate to touchdown with one engine inoperative (FMS descent instead of AUTO LAND, whose step to its descent rate would leave no torque margin) |
| `FMS_LAND_VS_RAMP` | `0.05f` |  | m/s^2 | Rate of change of the vertical-speed command of that descent |
| `FMS_ETA_LAND` | `25.0f` |  | s | Time allowed for touchdown and landing hover in the time estimate |
| `FMS_ETA_FRAC` | `0.5f` |  |  | Fraction of the leg speed below which the ground speed is not used for the time estimate |
| `FMS_ETA_V_MIN` | `5.0f` |  | m/s | Lowest speed used for the time estimate |
| `FMS_GATE_HGT` | `150.0f` |  | m | Gates are monitored below this height above the landing point (decision height) |
| `FMS_GATE_D_MIN` | `60.0f` |  | m | Gates are no longer monitored this close to the landing point (final deceleration) |
| `FMS_GATE_H_MIN` | `10.0f` |  | m | Smallest glide-path gate (altitude off the path) |
| `FMS_GATE_H_K` | `0.15f` |  |  | Glide-path gate per m of height above the landing point |
| `FMS_GATE_V_FAST` | `8.0f` |  | m/s | Gate on ground speed above the target |
| `FMS_GATE_V_SLOW` | `10.0f` |  | m/s | Gate on ground speed below the target |
| `FMS_GATE_XT` | `40.0f` |  | m | Gate on cross-track error |
| `FMS_GATE_MS` | `2000u` |  | ms | Time outside a gate before a go-around |
| `FMS_MA_HGT` | `150.0f` |  | m | Missed-approach height above the landing point |
| `FMS_MA_SPD` | `30.0f` |  | m/s | Missed-approach ground speed |
| `FMS_MA_CAPTURE` | `20.0f` |  | m | The climb-out ends this close below the missed-approach altitude |
| `FMS_FIX_DIST` | `3000.0f` |  | m | Distance of the re-entry fix before the landing point on the final track |
| `FMS_FIX_SPD` | `35.0f` |  | m/s | Ground speed to the re-entry fix |
| `FMS_GA_MAX` | `2u` |  |  | Go-arounds flown with a new approach; after more, the FMS hovers at the missed-approach altitude and leaves the landing to the pilot, count |
| `FMS_LIM_MS` | `3000u` |  | ms | Bank command at its limit for this long reports a guidance limit |
| `FMS_LIM_XT` | `50.0f` |  | m | The bank limit is monitored only this close to the path (leg line or turn arc) |
| `FMS_PEERS` | `2u` |  |  | Largest number of other lanes whose route status is compared, count |
| `FMS_EQ_MIN_PEERS` | `2u` |  |  | Other lanes that must agree among themselves before a lane takes their mission state, count |
| `FMS_EQ_MS` | `250u` |  | ms | Time a lane alone may differ from the agreeing other lanes before it takes their active leg and phase |
| `FMS_DISAGREE_MS` | `1000u` |  | ms | Time another lane may disagree on the active route, leg or phase (after equalisation) before the disagreement is reported |
| `FMS_BUDGET_US` | `300u` |  | us | Execution budget of the FMS process |
| `FMS_U32_BYTES` | `4u` |  | bytes | Bytes in a serialised 32-bit field of the route CRC |
| `NAV_K_GND` | `0.5f` |  | 1/s | Gain of the filter on the ground elevation learned from the radar altimeter |
| `FMS_ELEV_NEAR` | `500.0f` |  | m | Distance from the departure (route origin) or the landing point within which the ground under the aircraft is taken to be that aerodrome |
| `FMS_ELEV_TOL` | `30.0f` |  | m | Largest difference between the radar-learned ground elevation and the aerodrome elevation |
| `FMS_ELEV_MS` | `2000u` |  | ms | Time the difference must persist to trip the monitor |
| `FMS_PATH_DEV_MAX` | `60.0f` |  | m | Altitude off the vertical path in descent or approach that reports a guidance limit |
| `FMS_SEQ_OVERSHOOT` | `200.0f` |  | m | Overshoot past a hover or landing point that reports a sequencing error |
| `FMS_V_CLIMB` | `50.0f` |  | m/s | Climb speed: the speed target is not above it while the mission climbs to its altitude target |
| `FMS_V_DESC` | `50.0f` |  | m/s | Descent speed: the speed target is not above it in DESCENT and APPROACH |
| `FMS_CLIMB_BAND` | `50.0f` |  | m | The mission is climbing when its altitude target is more than this above the aircraft |
| `FMS_CLIMB_BAND_OFF` | `15.0f` |  | m | The climb has ended when the altitude target is less than this above the aircraft |
| `FMS_ACCEL_CRZ` | `0.25f` |  | m/s2 | Rate at which the speed target above the climb speed is granted, and taken back |
| `FMS_ACCEL_UP_LO` | `5.0f` |  | m | The speed target above the climb speed rises while the altitude target is less than this above the aircraft |
| `FMS_ACCEL_UP_HI` | `15.0f` |  | m | The speed target above the climb speed falls while the altitude target is more than this above the aircraft |
| `FMS_MSA_TOL` | `30.0f` |  | m | Height below the minimum safe altitude at which the aircraft is reported below it |
| `FMS_MSA_MS` | `3000u` |  | ms | Time below the minimum safe altitude before it is reported |
| `FMS_MSA_CLIMB_GRAD` | `0.033f` |  | m/m | Gradient of the climb-out line, from the place and altitude at which the mission started, below which the en-route minimum does not apply yet |
| `FMS_EPS_D` | `0.1f` |  | m | Smallest distance used for a unit vector |
| `FMS_FUEL_RESERVE_S` | `1800.0f` |  | s | Final reserve: the fuel for this time at the present burn must be on board at the destination |
| `FMS_FUEL_MS` | `30000u` |  | ms | Time the predicted fuel at the destination is below the final reserve before it is reported |
| `FMS_FUEL_HYST` | `5.0f` |  | kg | The fuel caution clears when the prediction is this much above the final reserve |
| `FMS_S_PER_H` | `3600.0f` |  | s/h | Seconds in an hour (fuel burn is in kg/h) |

#### `apps/fcs/include/fcs_geo_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `GEO_CODE_RAD` | `1.46291808e-9f` |  | rad | Angle of one position code (pi / 2^31) |
| `GEO_WGS84_B` | `6356752.3f` |  | m | WGS-84 semi-minor axis b = a sqrt(1 - e^2) |
| `GEO_WGS84_E2` | `0.00669437999f` |  |  | WGS-84 first eccentricity squared |
| `GEO_LAT_MAX` | `1061826702` |  |  | Largest latitude of a position used, north or south (89 deg), codes |
| `GEO_COS_MIN` | `0.0174524f` |  |  | Smallest cosine of the latitude in the metres of a longitude code (fcs_geo_scale) |
| `GEO_LAT_POLE` | `1073741824` |  |  | Latitude code of the north pole (90 deg, 2^30 codes), codes |
| `GEO_CODE_LIMIT` | `2147483520.0f` |  |  | Largest code difference converted from single precision to a 32-bit integer, codes |
| `GEO_INV_ITER` | `4u` |  |  | Newton steps of the latitude of a frame point (fcs_frame_geo), count |
| `GEO_TINY` | `1.0e-30f` |  |  | Sine of an angular distance below which two positions are taken as the same point |
| `GEO_FRAME_MAX` | `4.0e6f` |  | m | Largest distance of a point from the centre of a frame |

#### `apps/fcs/include/fcs_guid_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `GUI_VEL_TAU` | `1.0f` |  | s | Time constant of the velocity command model |
| `GUI_VEL_ACC_LIM` | `2.0f` |  | m/s^2 | Largest acceleration of the velocity command model |
| `GUI_KV` | `0.5f` |  | 1/s | Velocity loop gain |
| `GUI_KIV` | `0.08f` |  | 1/s^2 | Velocity loop integral gain |
| `GUI_VINT_MAX` | `2.5f` |  | m/s^2 | Velocity integrator limit (anti-windup) |
| `GUI_ACAH_PITCH_DEG` | `15.0f` |  | deg | Pitch command at full aft cyclic without valid velocity (attitude command, attitude hold) |
| `GUI_ACAH_BANK_DEG` | `20.0f` |  | deg | Bank command at full lateral cyclic without valid velocity |
| `GUI_TRC_VX_MAX` | `18.0f` |  | m/s | Forward speed target at full longitudinal cyclic (translational-rate command) |
| `GUI_TRC_VY_MAX` | `8.0f` |  | m/s | Sideways speed target at full lateral cyclic |
| `GUI_TRC_TAIL_DEAD` | `3.0f` |  | m/s | Tail-wind component (ground speed along the heading less the voted airspeed) below which the translational-rate speed range is not extended |
| `GUI_TRC_TAIL_GAIN` | `2.0f` |  |  | Extension of the forward speed range per m/s of tail-wind component above GUI_TRC_TAIL_DEAD, up to the whole component |
| `GUI_TRC_TAIL_MAX` | `30.0f` |  | m/s | Largest extension of the forward speed range |
| `GUI_TRC_TAIL_TAU` | `2.0f` |  | s | Time constant of the filter of the tail-wind component |
| `GUI_K_NAV` | `0.3f` |  | 1/s | Low-speed NAV: speed toward the waypoint per metre of distance (at most the selected speed) |
| `GUI_NAV_DIST_MIN` | `0.1f` |  | m | Distance to the waypoint below which no direction toward it is computed |
| `GUI_WP_CAPTURE` | `3.0f` |  | m | Distance at which low-speed NAV changes to HOVER with the position held at the waypoint |
| `GUI_KPOS` | `0.35f` |  | 1/s | Position hold gain (velocity target per metre of position error) |
| `GUI_POS_VMAX` | `5.0f` |  | m/s | Largest velocity target of position hold |
| `GUI_PHOLD_GS` | `0.5f` |  | m/s | Ground speed below which position hold engages at the present position |
| `GUI_PHOLD_GS_HOVER` | `1.0f` |  | m/s | Ground speed below which position hold engages with HOVER |
| `GUI_AH_DECEL` | `1.5f` |  | m/s^2 | Deceleration of HOVER (automatic hover), and the rate at which it winds the speed reference down in forward flight |
| `GUI_SPD_MAX` | `75.0f` |  | m/s | Largest speed reference |
| `GUI_SPD_ACC_STICK` | `2.5f` |  | m/s^2 | Speed reference change per unit longitudinal stick (speed beep) |
| `GUI_SPD_ACC_AP` | `1.5f` |  | m/s^2 | Speed reference change rate of SPD, NAV and the FMS |
| `GUI_NAV_DECEL` | `0.8f` |  | m/s^2 | Forward-flight NAV: deceleration that brings the speed down to stop at GUI_NAV_STOP_DIST before the waypoint |
| `GUI_NAV_2DECEL` | `(2.0f * GUI_NAV_DECEL)` | `1.6` | m/s^2 | Twice GUI_NAV_DECEL: the NAV speed target is sqrt(GUI_NAV_2DECEL x (distance - GUI_NAV_STOP_DIST)) |
| `GUI_NAV_STOP_DIST` | `40.0f` |  | m | Distance before the waypoint at which the forward-flight NAV speed target reaches zero |
| `GUI_NAV_DIST_MAX` | `1.0e6f` |  | m | Largest distance used for the forward-flight NAV speed target |
| `GUI_VY_INT_DECAY` | `0.99f` |  |  | Decay per frame of the lateral velocity integrator in forward flight (1 % per frame) |
| `GUI_HDG_CAPTURE_BANK` | `(5.0f * FCS_D2R)` | `0.0872665` | rad | Bank below which forward-flight heading hold engages at the present heading |
| `GUI_K_PSI_PHI` | `2.0f` |  | rad/rad | Forward-flight heading hold: bank command per radian of heading error |
| `GUI_PHI_HDG_LIM` | `(20.0f * FCS_D2R)` | `0.349066` | rad | Largest bank command of heading hold |
| `GUI_K_PSI_I` | `0.08f` |  | 1/s | Integral gain of forward-flight heading hold (heading error to bank trim) |
| `GUI_PSI_I_BAND` | `(5.0f * 0.0174532925f)` | `0.0872665` | rad | Heading error within which the bank trim integrates |
| `GUI_PHI_TRIM_MAX` | `(5.0f * 0.0174532925f)` | `0.0872665` | rad | Largest bank trim of forward-flight heading hold |
| `GUI_V_COORD_MIN` | `10.0f` |  | m/s | Smallest speed used to turn a lateral acceleration into a turn rate |
| `GUI_K_AY` | `1.0f` |  | 1/s | Bandwidth of the filter on the lateral specific force used for turn coordination |
| `GUI_BETA_V_MIN` | `10.0f` |  | m/s | Ground speed above which the nose is turned toward the ground track |
| `GUI_K_BETA` | `0.2f` |  | 1/s | Track-minus-heading (sideslip over the ground) to yaw rate |
| `GUI_R_BETA` | `(3.0f * 0.0174532925f)` | `0.0523599` | rad/s | Largest yaw rate added to turn the nose toward the ground track |
| `GUI_R_PEDAL_FWD` | `(10.0f * FCS_D2R)` | `0.174533` | rad/s | Yaw rate added at full pedal in forward flight |
| `GUI_R_PEDAL` | `(30.0f * FCS_D2R)` | `0.523599` | rad/s | Yaw rate at full pedal at low speed and in DEGRADED law |
| `GUI_HDG_CAPTURE_RATE` | `(3.0f * FCS_D2R)` | `0.0523599` | rad/s | Yaw rate below which low-speed heading hold engages at the present heading |
| `GUI_K_PSI_R` | `1.5f` |  | 1/s | Low-speed heading hold: yaw rate per radian of heading error |
| `GUI_R_HDG_LIM` | `(20.0f * FCS_D2R)` | `0.349066` | rad/s | Largest yaw-rate command of low-speed heading hold |
| `GUI_NAV_HDG_DIST` | `10.0f` |  | m | Distance to the waypoint beyond which low-speed NAV sets the held heading to the bearing |
| `GUI_AUTO_TO_RATE` | `1.5f` |  | m/s | Climb rate of AUTO T/O |
| `GUI_AUTO_TO_HEIGHT` | `10.0f` |  | m | Height above ground at which AUTO T/O changes to altitude hold |
| `GUI_AUTOLAND_HEIGHT` | `5.0f` |  | m | Height above ground below which AUTO LAND descends at GUI_AUTOLAND_SINK_LOW |
| `GUI_AUTOLAND_SINK` | `1.0f` |  | m/s | Descent rate of AUTO LAND above GUI_AUTOLAND_HEIGHT |
| `GUI_AUTOLAND_SINK_LOW` | `0.5f` |  | m/s | Descent rate of AUTO LAND below GUI_AUTOLAND_HEIGHT or without a valid height above ground |
| `GUI_K_ALT` | `0.6f` |  | 1/s | Altitude hold gain (vertical-speed command per metre of altitude error) |
| `GUI_ALT_RATE_LIM` | `3.0f` |  | m/s | Largest vertical-speed command of ALT (capture of the selected altitude) |
| `GUI_ALT_HOLD_RATE_LIM` | `2.0f` |  | m/s | Largest vertical-speed command of altitude hold with the lever in the detent |
| `GUI_ALT_CAPTURE_HDOT` | `0.5f` |  | m/s | Vertical speed below which altitude hold engages with the lever in the detent |
| `GUI_DESC_MIN` | `0.5f` |  | m/s | Descent-rate limit at the ground |
| `GUI_DESC_PER_AGL` | `0.2f` |  | 1/s | Increase of the descent-rate limit per metre of height above ground (up to the lever full-down rate) |
| `GUI_AR_LEVER_GAIN` | `1.2f` |  |  | Collective bias per unit lever above the detent in autorotation |
| `GUI_AR_CUSHION_AGL` | `5.0f` |  | m | Height above ground below which the cushion is added outside NORMAL law |
| `GUI_AR_CUSHION` | `0.35f` |  |  | Collective bias of the cushion outside NORMAL law |
| `GUI_AR_V_GLIDE` | `30.0f` |  | m/s | Airspeed of the automatic autorotative glide |
| `GUI_AR_ACCEL_AGL` | `120.0f` |  | m | Height above ground above which an aircraft slower than the glide speed accelerates to it |
| `GUI_AR_FLARE_T` | `3.74f` |  | s | Time to the ground at the present rate of descent at which the flare begins |
| `GUI_AR_FLARE_AGL` | `32.4f` |  | m | Greatest height above ground at which the flare begins |
| `GUI_AR_FLARE_VX` | `8.5f` |  | m/s | Ground speed along the heading above which the flare is flown, and below which it ends |
| `GUI_AR_FLARE_THETA` | `(23.0f * FCS_D2R)` | `0.401426` | rad | Nose-up pitch command of the flare |
| `GUI_AR_CUSH_AGL` | `36.4f` |  | m | Height above ground below which the cushion of the automatic autorotative landing may begin |
| `GUI_AR_COLL_RATE` | `0.55f` |  | 1/s | Fastest rise of the collective in the automatic autorotative landing |
| `GUI_AR_SINK_MIN` | `1.0f` |  | m/s | Least rate of descent used for the time left to the level-off height in the flare |
| `GUI_AR_TGO_MIN` | `0.5f` |  | s | Least time left to the level-off height used for the deceleration of the flare |
| `GUI_AR_THETA_RATE` | `(9.4f * FCS_D2R)` | `0.164061` | rad/s | Rate at which the pitch command of the flare and of the landing attitude is reached |
| `GUI_AR_LEVEL_AGL` | `5.74f` |  | m | Height above ground below which the flare ends and the landing attitude is held |
| `GUI_AR_LAND_THETA` | `(5.0f * FCS_D2R)` | `0.0872665` | rad | Nose-up pitch held for the touchdown, and the largest pitch command below GUI_AR_LEVEL_AGL |
| `GUI_AR_TD_SINK` | `0.85f` |  | m/s | Rate of descent of the cushion profile at the ground |
| `GUI_AR_DECEL` | `3.46f` |  | m/s^2 | Deceleration of the cushion profile: rate of descent allowed at a height h is sqrt(GUI_AR_TD_SINK^2 + 2 GUI_AR_DECEL h) |
| `GUI_AR_CUSH_MARGIN` | `0.0f` |  | m/s | The cushion begins when the rate of descent is within this of the cushion profile |
| `GUI_AR_KP` | `0.211f` |  | s/m | Cushion: collective per m/s of rate of descent above the profile |
| `GUI_AR_KI` | `0.0525f` |  |  | Cushion: collective per second per m/s of rate of descent above the profile, 1/m |
| `GUI_AR_INT_MAX` | `0.6f` |  |  | Limit of the cushion integral |
| `GUI_AR_DECEL_HOV` | `1.5f` |  | m/s^2 | Deceleration of the cushion profile of a landing without a flare (entered in the low-speed law) |
| `GUI_AR_ENTRY_RATE` | `3.0f` |  | 1/s | Rate at which the collective comes down in the entry to autorotation |
| `GUI_AR_ENTRY_NR_OVER` | `2.0f` |  | % | Predicted rotor speed above the reference that ends the entry before the rotor has drooped |
| `GUI_AR_NR_LEAD` | `0.8f` |  | s | Time ahead at the present rotor speed rate for the rotor speed the autorotation collective governs (the predicted rotor speed) |
| `GUI_AR_KP_NR` | `0.035f` |  |  | Collective per percent of predicted rotor speed error in autorotation, 1/% |
| `GUI_AR_KI_NR` | `0.00539f` |  |  | Collective per second per percent of predicted rotor speed error in autorotation, 1/(% s) |
| `GUI_AR_SPD_RATE` | `2.5f` |  | m/s^2 | Rate at which the speed reference comes down to the glide speed after the entry (it goes up at GUI_SPD_ACC_AP) |
| `GUI_AR_WIND_MIN` | `3.0f` |  | m/s | Estimated wind above which the autorotative glide turns into the wind |
| `GUI_AR_TURN_RATE` | `(6.0f * FCS_D2R)` | `0.10472` | rad/s | Rate of the heading reference in the turn into the wind of the autorotative glide |
| `GUI_AR_TURN_AGL` | `60.0f` |  | m | Height above ground below which the autorotative glide turns no further |
| `GUI_AR_ENTRY_NZ` | `1.0f` |  | g | Load factor held in the entry to autorotation at 100 % rotor speed, scaled with the square of the rotor speed |
| `GUI_AR_ENTRY_KNZ` | `(20.0f * FCS_D2R)` | `0.349066` | rad/ | Pitch command rate per g of load factor below GUI_AR_ENTRY_NZ in the entry (s g) |
| `GUI_AR_ENTRY_THETA` | `(20.0f * FCS_D2R)` | `0.349066` | rad | Largest pitch command, nose up or down, of the entry to autorotation |
| `GUI_AR_ENTRY_LEAD` | `(4.0f * FCS_D2R)` | `0.0698132` | rad | Largest difference between the pitch command of the entry and the pitch attitude |
| `GUI_AR_ENTRY_KV` | `(1.0f * FCS_D2R)` | `0.0174533` | rad/ | Nose-up step of the pitch command at the start of the entry per m/s of airspeed above the glide speed (m/s) |
| `GUI_AR_ENTRY_FLARE` | `(15.0f * FCS_D2R)` | `0.261799` | rad | Largest nose-up step of the pitch command at the start of the entry |
| `GUI_AR_NR_FLARE` | `102.0f` |  | % | Rotor speed the autorotation collective holds after the flare begins, at the glide speed |
| `GUI_AR_NR_FLARE_DV` | `15.0f` |  | m/s | Ground speed above the glide speed over which the flare rotor speed falls back to CLAW_NR_REF |
| `GUI_AR_NR_REF_RATE` | `4.0f` |  | %/s | Rate of change of the rotor speed the autorotation collective holds |
| `GUI_AR_HOLD_AGL` | `11.8f` |  | m | Height above ground below which, in the low-speed law, the cushion begins at once (the collective is held, not lowered for rotor speed) |
| `GUI_AR_E_NEG` | `1.5f` |  | m/s | Largest rate of descent below the cushion profile that lowers the cushion collective |
| `GUI_AR_FLOOR` | `4.96f` |  | m | Height above ground at which the cushion profile ends during the flare |
| `GUI_AR_FLOOR_RATE` | `2.0f` |  | m/s | Rate at which the end of the cushion profile comes down to the ground after the flare |
| `GUI_AR_V_FLOOR` | `1.78f` |  | m/s | Rate of descent of the cushion profile at GUI_AR_FLOOR during the flare |
| `GUI_AR_V_FINAL` | `1.92f` |  | m/s | Largest rate of descent of the cushion profile after a flare |
| `GUI_AR_THETA_RATE_DN` | `(10.8f * FCS_D2R)` | `0.188496` | rad/s | Rate at which the tilt of the autorotative landing comes back down toward level |
| `GUI_AR_TAIL_RATE` | `(109.8f * FCS_D2R)` | `1.91637` | rad/s | Pitch rate down the tail clearance counts on to bring the attitude back before the ground |
| `GUI_AR_TAIL_ARM` | `7.0f` |  | m | Distance of the tail stinger behind the reference point (tail clearance of the pitch command) |
| `GUI_AR_TAIL_MARGIN` | `0.6f` |  | m | Height above ground kept under the tail stinger by the pitch limit |
| `GUI_AR_TAIL_LEAD` | `0.386f` |  | s | Time ahead at the present rate of descent for which the tail clearance is computed |
| `GUI_AR_TAIL_SIN_MAX` | `0.4f` |  | rad | Largest pitch command the tail clearance allows (no limit above it) |
| `GUI_RATE_PITCH_DEG` | `20.0f` |  | deg/s | Pitch rate command at full aft cyclic in DEGRADED law (nose up) |
| `GUI_RATE_ROLL_DEG` | `40.0f` |  | deg/s | Roll rate command at full lateral cyclic in DEGRADED law |
| `GUI_TQ_MARGIN_LIM` | `15.0f` |  | % | Engine torque margin below which the collective limit follows the present collective |
| `GUI_K_TQ_COLL` | `0.0005f` |  |  | Collective the limit allows above the present collective per % of torque margin, per frame, 1/% |
| `GUI_TQ_LANE_TOP_MARGIN` | `2.9f` |  | % | Torque margin the lanes' own engine control left at the torque limit: the working point the collective limit (GUI_K_TQ_COLL, GUI_TQ_MARGIN_LIM) was tuned at |
| `GUI_TQ_UNIT_TOP_MARGIN` | `0.5f` |  | % | Torque margin the engine control units leave at the torque limit |
| `GUI_NR_DROOP` | `98.0f` |  | % | Rotor speed below which, airborne and outside autorotation, the collective limit lowers |
| `GUI_K_NR_COLL` | `0.0002f` |  |  | Collective the limit takes off per % of rotor speed below GUI_NR_DROOP, per frame, 1/% |
| `GUI_COLL_MAX_MIN` | `0.05f` |  |  | Lowest collective limit |
| `GUI_AR_TRK_GS_MIN` | `3.0f` |  | m/s | Ground speed above which the flare tilts the rotor against the ground velocity instead of along the heading |
| `GUI_AR_SLIDE_GS` | `2.0f` |  | m/s | Ground speed above which, on the skids after an automatic autorotative landing, the attitude loops stay closed |
| `GUI_AR_SLIDE_COLL_RATE` | `0.25f` |  | 1/s | Rate at which the collective comes down in the slide after an autorotative landing |
| `GUI_AR_SLIDE_FRAMES` | `FCS_FRAMES(8000u)` |  | frames | Longest time the attitude loops stay closed on the ground after the landing (8 s) |

#### `apps/fcs/include/fcs_health_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `FLR_DETAIL_SCALE` | `256u` |  |  | Weight of the fault code in the detail of an FLT_FAULT_CLEARED record |
| `FLR_OCC_SCALE` | `(FLR_DETAIL_SCALE * 32768u)` | `8388608` |  | Weight of the occurrence count in the detail of an FLT_FAULT_CLEARED record |
| `FLR_OCC_MAX` | `255u` |  |  | Largest occurrence count written in an FLT_FAULT_CLEARED record (the count saturates there), count |
| `HLT_HYD_LOW_BAR` | `100.0f` |  | bar | Hydraulic pressure below which a driven system is low, and above which servo tracking is monitored |
| `HLT_HYD_DRIVEN_NR` | `60.0f` |  | % | Rotor speed above which the gearbox-driven pumps must give pressure (hydraulic-low monitor armed) |
| `HLT_BUS_LOW_V` | `22.0f` |  | V | Lane supply voltage below which the FCC power is low |
| `HLT_NR_LOW` | `97.0f` |  | % | Rotor speed below which, airborne with an engine delivering power, the rotor-low fault is set |
| `HLT_NR_LOW_OFF` | `85.0f` |  | % | Rotor speed below which, airborne with no engine delivering power, the rotor-low fault is set |
| `HLT_NR_HIGH` | `106.0f` |  | % | Rotor speed above which the rotor-high fault is set |
| `HLT_ACT_TRACK_ERR` | `0.15f` |  |  | Servo tracking error (position against the voted command, fraction of the -1 .. 1 travel) that counts as a fault |
| `HLT_PERSIST_HYD` | `FCS_HALF_FRAMES(200u)` |  | frames | Persistence of a hydraulic-low condition, 0.2 s in 80 Hz runs of the CBIT process |
| `HLT_PERSIST_POWER` | `FCS_HALF_FRAMES(200u)` |  | frames | Persistence of a bus-low condition, 0.2 s in 80 Hz runs |
| `HLT_PERSIST_MON` | `FCS_HALF_FRAMES(1000u)` |  | frames | Persistence of "a lane monitor is not able to check", 1 s in 80 Hz runs |
| `HLT_PERSIST_BACKUP` | `FCS_HALF_FRAMES(1000u)` |  | frames | Persistence of "the backup control unit is not heard", 1 s in 80 Hz runs |
| `HLT_PERSIST_NR_LOW` | `FCS_HALF_FRAMES(500u)` |  | frames | Persistence of a rotor-low condition, 0.5 s in 80 Hz runs |
| `HLT_PERSIST_NR_HIGH` | `FCS_HALF_FRAMES(200u)` |  | frames | Persistence of a rotor-high condition, 0.2 s in 80 Hz runs |
| `HLT_PERSIST_ACT` | `FCS_HALF_FRAMES(500u)` |  | frames | Persistence of a servo tracking error, 0.5 s in 80 Hz runs |
| `HLT_PERSIST_RELAY` | `FCS_HALF_FRAMES(100u)` |  | frames | Persistence of a disagreement between this lane's engaged state and the engage discrete its MCE channels see, 0.1 s in 80 Hz runs |
| `HLT_PERSIST_RBRK` | `FCS_HALF_FRAMES(500u)` |  | frames | Persistence of the rotor brake applied with an engine running or the rotor above HLT_RBRK_NR_MAX, 0.5 s in 80 Hz runs |
| `HLT_RBRK_NR_MAX` | `50.0f` |  | % | Highest rotor speed at which the rotor brake may be applied (above it: FLT_RBRK_NR_HIGH) |
| `CAS_OFF_DELAY` | `FCS_HALF_FRAMES(1000u)` |  | frames | Runs a crew alert stays listed after its condition has cleared, 1 s in 80 Hz runs |
| `HLT_GROUP_DETAIL` | `16u` |  |  | Weight of the group in the detail of a sensor or input fault: group \* HLT_GROUP_DETAIL + lane |
| `HLT_SCRUB_WORDS` | `16u` |  |  | Words of the background RAM test region (March C- in slack time), words |

#### `apps/fcs/include/fcs_lane.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `FCS_NVM_AZOS_LOG_BYTES` | `(AZOS_FAULT_NVM_HDR_BYTES + (AZOS_FAULT_NVM_DEPTH_MAX * AZOS_FAULT_REC_BYTES))` | `1680` | bytes | Bytes of the AZOS fault log window: a header and AZOS_FAULT_NVM_DEPTH_MAX records |

#### `apps/fcs/include/fcs_lane_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `LNP_P0_TICKS` | `0x001Fu` | `31` |  | Ticks of partition P0 FCS: 0 to 4 |
| `LNP_P1_TICKS` | `0x0060u` | `96` |  | Ticks of partition P1 ENGINE: 5 and 6 |
| `LNP_P2_TICKS` | `0x0180u` | `384` |  | Ticks of partition P2 HEALTH: 7 and 8 |
| `LNP_P3_TICKS` | `0x0200u` | `512` |  | Ticks of partition P3 IO: 9 |
| `LNP_HM_SEQUENCE_RESET` | `2u` |  |  | Sequence errors (a critical process missed a run) before P0, P1 or the module reset the lane, count |
| `LNP_HM_APPLICATION_RESTART` | `3u` |  |  | Application errors of P2 or P3 before the partition is restarted, count |
| `LNP_MASK_EVEN` | `0x5555u` | `21845` |  | Bit pattern of the even minor frames of a major frame (0, 2, ...), cut to AZOS_MINORS_PER_MAJOR |
| `LNP_MASK_ODD` | `0xAAAAu` | `43690` |  | Bit pattern of the odd minor frames of a major frame (1, 3, ...), cut to AZOS_MINORS_PER_MAJOR |
| `LNP_TICK_INPUT` | `0u` |  |  | Tick of the input process (P0), tick |
| `LNP_TICK_VOTE` | `1u` |  |  | Tick of the vote process (P0), tick |
| `LNP_TICK_NAV` | `1u` |  |  | Tick of the navigation process (P0), after the vote of the same tick, tick |
| `LNP_TICK_MODES` | `2u` |  |  | Tick of the modes process (P0), tick |
| `LNP_TICK_GUIDANCE` | `2u` |  |  | Tick of the guidance process (P0), after the modes of the same tick, tick |
| `LNP_TICK_CLAW` | `3u` |  |  | Tick of the control-law process (P0), tick |
| `LNP_TICK_OUTPUT` | `4u` |  |  | Tick of the output process (P0), tick |
| `LNP_TICK_ENGINE` | `5u` |  |  | Tick of the engine-control process (P1), tick |
| `LNP_TICK_ENG_MON` | `6u` |  |  | Tick of the engine-monitoring process (P1), tick |
| `LNP_TICK_HEALTH` | `7u` |  |  | Tick of the continuous-BIT, fault-management and OS-health processes (P2), tick |
| `LNP_TICK_BIT` | `8u` |  |  | Tick of the BIT and maintenance process (P2), tick |
| `LNP_TICK_IO` | `9u` |  |  | Tick of the telemetry and maintenance I/O processes (P3), tick |
| `LNP_BUDGET_INPUT_US` | `300u` |  | us | Budget of the input process |
| `LNP_BUDGET_VOTE_US` | `300u` |  | us | Budget of the vote process |
| `LNP_BUDGET_NAV_US` | `250u` |  | us | Budget of the navigation process |
| `LNP_BUDGET_MODES_US` | `250u` |  | us | Budget of the modes process |
| `LNP_BUDGET_GUIDANCE_US` | `300u` |  | us | Budget of the guidance process |
| `LNP_BUDGET_CLAW_US` | `500u` |  | us | Budget of the control-law process |
| `LNP_BUDGET_OUTPUT_US` | `500u` |  | us | Budget of the output process |
| `LNP_BUDGET_ENGINE_US` | `500u` |  | us | Budget of the engine-control process |
| `LNP_BUDGET_ENG_MON_US` | `400u` |  | us | Budget of the engine-monitoring process |
| `LNP_BUDGET_CBIT_US` | `350u` |  | us | Budget of the continuous-BIT process |
| `LNP_BUDGET_FAULTS_US` | `350u` |  | us | Budget of the fault-management process |
| `LNP_BUDGET_BIT_US` | `500u` |  | us | Budget of the BIT and maintenance process |
| `LNP_BUDGET_IO_US` | `500u` |  | us | Budget of the telemetry and of the maintenance I/O process |
| `LNP_BUDGET_OS_HEALTH_US` | `250u` |  | us | Budget of the OS health check |
| `LNP_REFRESH_CTRL_US` | `30000u` |  | us | Refresh period of the sampling ports between P0 and P1 (fcs_to_eng, eng_to_fcs) |
| `LNP_REFRESH_STATUS_US` | `50000u` |  | us | Refresh period of the status, health and telemetry sampling ports (fcs_status, eng_status, health_to_fcs, health_to_eng, tlm_fcs, tlm_eng) |
| `LNP_REFRESH_TLM_HEALTH_US` | `100000u` |  | us | Refresh period of the tlm_health sampling port (P2 to P3) |
| `LNP_MAINT_REQ_DEPTH` | `4u` |  |  | Depth of the maint_req queuing port (P3 to P2), command lines, count |
| `LNP_MAINT_RSP_DEPTH` | `48u` |  |  | Depth of the maint_rsp queuing port (P2 to P3), reply lines, count |
| `LNP_PROC_STACK_BYTES` | `8192u` |  | bytes | Stack budget of every process (host stack, measured by the host port) |

#### `apps/fcs/include/fcs_maint_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `LOG_MAGIC` | `0x4C465A41u` | `1279679041` |  | Fault-log header marker |
| `LOG_VERSION` | `3u` |  |  | Fault-log format version: 3, byte-wise records with 16-bit fault codes and the site of the detection (source, file, function-name CRC, line) |
| `LOG_VERSION_V1` | `1u` |  |  | Format version 1 (8-bit fault codes, records as laid out in RAM): at power-up its power-cycle count and sequence number are kept and its records erased |
| `LOG_VERSION_V2` | `2u` |  |  | Format version 2 (20-byte records without the site of the detection): at power-up its power-cycle count and sequence number are kept and its records erased |
| `LOG_HDR_ADDR` | `0u` |  |  | NVM address of the fault-log header |
| `LOG_HDR_BYTES` | `20u` |  | bytes | Header: marker (4), version (2), record count (2), head (2), power cycles (2), next sequence number (4) and CRC-32 of these (4) bytes, little-endian |
| `LOG_REC_ADDR` | `64u` |  |  | NVM address of the first fault record |
| `LOG_REC_BYTES` | `28u` |  | bytes | Record: sequence number (4), time since power-up in 10 ms (4), power cycle (2), fault code (2), detail, flight phase, law and lane (1 each), source (2), file ID (2), function-name CRC (2), line (2) and CRC-32 of these (4) bytes, little-endian |
| `LOG_CAP` | `200u` |  |  | Fault records held, count |
| `LOG_LIST` | `20u` |  |  | Records listed by the faultlog command |
| `LOG_US_PER_CS` | `10000u` |  | us | Time stamp unit of a record: 10 ms per count |
| `LOG_CS_PER_S` | `100u` |  |  | Time stamp counts per second, count |
| `FCS_DETAIL_ANY` | `0xFFu` | `255` |  | Fault detail that matches any detail when asking whether a fault is active |
| `MNT_STATUS_FAULT_LINES` | `(LNP_MAINT_RSP_DEPTH - 4u)` | `44` |  | Fault lines of the status reply at most, count |
| `MNT_LINES_PER_FRAME` | `8u` |  |  | Reply lines that the maintenance I/O process (P3) passes to the maintenance port per run, count |
| `MNT_RIG_NONE` | `0xFFu` | `255` |  | Actuator index meaning that no actuator is being rigged |
| `MNT_DEC_BASE` | `10u` |  |  | Base of the decimal numbers in the replies |
| `MNT_U32_DIGITS` | `10u` |  |  | Decimal digits of the largest azos_u32 (4294967295), count |
| `MNT_DIGIT_STR` | `2u` |  | bytes | Characters of a one-digit string: the digit and the terminator |
| `MNT_F3_SCALE` | `1000u` |  |  | Scale of a number written with three decimals (put_f3) |
| `MNT_F3_MAX` | `999999.0f` |  |  | Largest magnitude written with three decimals; larger values are written as this |
| `MNT_ROUND_HALF` | `0.5f` |  |  | Added before the conversion to an integer, which truncates, to round to the nearest |
| `MNT_DEC_STEP` | `0.1f` |  |  | Weight of the first decimal of a number typed in a command (parse_num); each further decimal is MNT_DEC_STEP times smaller |
| `MNT_HEX_DIGITS` | `8u` |  |  | Hexadecimal digits of an azos_u32 (put_x), count |
| `MNT_HEX16_DIGITS` | `4u` |  |  | Hexadecimal digits of an azos_u16 (put_x): the function-name CRC of a fault record, count |
| `MNT_HEX_PREFIX` | `2u` |  |  | Characters of the hexadecimal prefix "0x", count |
| `MNT_NIBBLE_BITS` | `4u` |  | bits | Bits of one hexadecimal digit |
| `MNT_NIBBLE_MASK` | `0xFu` | `15` |  | Mask of one hexadecimal digit |
| `MNT_CMD_CHARS` | `16u` |  | bytes | Buffer of the command word of a maintenance line, with its terminator |
| `MNT_ACT_CHARS` | `8u` |  | bytes | Buffer of the actuator word of the rig command, with its terminator |
| `MNT_NUM_CHARS` | `16u` |  | bytes | Buffer of the position word of the rig command, with its terminator |

#### `apps/fcs/include/fcs_modes_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `MOD_FWD_ENTER` | `15.0f` |  | m/s | Voted calibrated airspeed above which the forward-flight mode is entered (ground speed along the heading when air data are not usable) |
| `MOD_FWD_EXIT` | `10.0f` |  | m/s | Voted calibrated airspeed below which the forward-flight mode is left (ground speed along the heading when air data are not usable) |
| `MOD_FWD_GS_ENTER` | `5.0f` |  | m/s | Ground speed along the heading that the forward-flight mode also needs to be entered on airspeed |
| `MOD_FWD_GS_EXIT` | `2.0f` |  | m/s | Ground speed along the heading below which the forward-flight mode is left whatever the airspeed |
| `MOD_LOW_HEIGHT` | `3.0f` |  | m | Height above ground that ends take-off and below which a descent is a landing |
| `MOD_LAND_SINK` | `(-0.2f)` |  | m/s | Vertical speed (up positive) below which the aircraft counts as descending for the landing phase |
| `MOD_NR_RUN` | `95.0f` |  | % | Rotor speed at which the ground idle phase becomes ground run |
| `MOD_NR_STOPPED` | `10.0f` |  | % | Rotor speed below which the rotor counts as stopped (shutdown ends) |
| `MOD_PL_TQ` | `5.0f` |  | % | Torque below which an engine counts as giving no power for the power loss detection |
| `MOD_PL_TQ_CLEAR` | `20.0f` |  | % | Torque of an engine above which a power loss not confirmed by the engine states is cleared |
| `MOD_PL_NR` | `98.0f` |  | % | Rotor speed below which a rotor speed decay (MOD_PL_NRDOT) with no engine torque is a power loss |
| `MOD_PL_NRDOT` | `2.0f` |  | %/s | Rotor speed decay (filtered rate, negative) needed below MOD_PL_NR |
| `MOD_PL_NR_FAST` | `99.5f` |  | % | Rotor speed below which a fast rotor speed decay (MOD_PL_NRDOT_FAST) with no engine torque is a power loss |
| `MOD_PL_NRDOT_FAST` | `6.0f` |  | %/s | Rotor speed decay (filtered rate, negative) needed below MOD_PL_NR_FAST |
| `MOD_PL_TAU` | `0.05f` |  | s | Time constant of the rotor speed rate filter of the power loss detection |
| `MOD_PL_FRAMES` | `FCS_FRAMES(50u)` |  | frames | Frames the power loss condition must hold before the power loss is declared, 0.1 s |
| `MOD_PL_CONFIRM_FRAMES` | `FCS_FRAMES(3000u)` |  | frames | Time within which the engine states must confirm a power loss, 3 s |
| `MOD_AP_DISC_FRAMES` | `FCS_FRAMES(2000u)` |  | frames | Time the AP DISCONNECT advisory is shown after a reversion, 2 s |
| `MOD_AUTOLAND_GS_MAX` | `5.0f` |  | m/s | Largest ground speed at which AUTO LAND is accepted |

#### `apps/fcs/include/fcs_nav_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `FNP_DELAY` | `16u` |  | frames | GNSS delay compensation |
| `FNP_KV` | `0.8f` |  | 1/s | Velocity correction from the velocity innovation |
| `FNP_KPV` | `0.1f` |  | 1/s^2 | Velocity correction from the position innovation |
| `FNP_KP` | `0.5f` |  | 1/s | Position correction from the position innovation |
| `FNP_GATE_POS` | `30.0f` |  | m | GNSS position innovation gate |
| `FNP_GATE_VEL` | `5.0f` |  | m/s | GNSS velocity innovation gate |
| `FNP_REJECT_RESET` | `FCS_FRAMES(2000u)` |  | frames | Frames of continuous rejection before the filter is reset to the GNSS |
| `FNP_REJECT_REPORT` | `FCS_FRAMES(1000u)` |  | frames | Frames of continuous rejection before it is reported |
| `FNP_COAST` | `FCS_FRAMES(5000u)` |  | frames | Inertial coasting allowed without GNSS (5 s) |
| `FNP_SETTLE` | `FCS_FRAMES(5000u)` |  | frames | Consecutive frames using the GNSS before the filter counts as settled |
| `FNP_FINITE_MAX` | `1.0e6f` |  |  | Filter states beyond this magnitude count as diverged |
| `FNP_ANCHOR_D` | `500.0f` |  | m | Distance north, south, east or west of the navigation anchor at which the anchor is moved to the aircraft |
| `FNP_K_HDOT` | `1.2f` |  | 1/s | Vertical-speed correction from the vertical-speed innovation |
| `FNP_K_ALT` | `0.8f` |  | 1/s | Altitude correction from the altitude innovation |
| `FNP_BARO_TAU` | `60.0f` |  | s | Barometric-minus-GNSS altitude bias estimator time constant |
| `FNP_BARO_INIT` | `FCS_FRAMES(1000u)` |  | frames | Frames with GNSS and air data valid before the barometric bias is initialised (1 s) |
| `FNP_RADALT_MAX` | `400.0f` |  | m | Largest radar-altimeter height used |
| `FNP_RA_OOR_MIN` | `600.0f` |  | m | Least height above ground at which a radar altimeter's no computed data is confirmed out of range: the voted radar height of another radar that tracks, or the height above ground without the radar when none tracks |
| `FNP_HGT_PERSIST` | `FCS_FRAMES(2000u)` |  | frames | Time for which no radar tracks and the height without the radar does not confirm the radars out of range before the height above ground is declared invalid (2 s) |
| `FNP_HGT_HYST` | `20.0f` |  | m | Hysteresis above FNP_RA_OOR_MIN of the height without the radar that ends a declaration of an invalid height above ground |
| `FNP_HGT_ATT` | `0.436f` |  | rad | Bank or pitch beyond which a radar altimeter without a track is expected (its beam misses the ground) and does not count toward declaring the height above ground invalid |
| `FNP_HGT_BEAM_HOLD` | `FCS_FRAMES(10000u)` |  | frames | Longest time for which an attitude beyond FNP_HGT_ATT keeps the height without the radar in use while no radar tracks (10 s); after it the height is declared invalid as within the beam |
| `FNP_V_ALIGN` | `FCS_FRAMES(1000u)` |  | frames | Frames before a vertical filter started on an unbiased pressure altitude is valid |
| `FNP_RA_AID_MAX` | `50.0f` |  | m | Radar-aided altitude below this radar height |
| `FNP_GROUND_TAU` | `30.0f` |  | s | Ground elevation estimator time constant at and above FNP_GROUND_SPEED |
| `FNP_GROUND_SPEED` | `10.0f` |  | m/s | Ground speed below which the ground elevation time constant grows as 1 / speed |
| `FNP_RA_STALE` | `FCS_FRAMES(2000u)` |  | frames | Frames without radar aiding after which the ground elevation estimate restarts (2 s) |
| `FNP_WIND_TAU` | `60.0f` |  | s | Wind estimator time constant |
| `FNP_WIND_TAS_MIN` | `15.0f` |  | m/s | Wind estimated only above this true airspeed |
| `FNP_WIND_FREEZE` | `5.0f` |  | m/s | Wind estimate frozen while airspeed and predicted airspeed differ by more than this |
| `FNP_IAS_CHECK_MIN` | `20.0f` |  | m/s | Airspeed checked when the measured or predicted airspeed exceeds this |
| `FNP_IAS_DIFF` | `10.0f` |  | m/s | Airspeed minus (GNSS velocity - wind) beyond this is a disagreement |
| `FNP_IAS_PERSIST` | `FCS_FRAMES(3000u)` |  | frames | Disagreement persistence before airspeed is unreliable (3 s) |
| `FNP_CLEAR_PERSIST` | `FCS_FRAMES(10000u)` |  | frames | Agreement persistence before an unreliable declaration clears (10 s) |
| `FNP_BARO_ALT_DIFF` | `60.0f` |  | m | Pressure altitude minus bias minus GNSS altitude beyond this is a disagreement |
| `FNP_BARO_VS_DIFF` | `3.0f` |  | m/s | Pressure vertical speed minus GNSS vertical speed: fixed part |
| `FNP_BARO_VS_REL` | `0.2f` |  |  | ... plus this fraction of the GNSS vertical speed |
| `FNP_BARO_PERSIST` | `FCS_FRAMES(5000u)` |  | frames | Barometric disagreement persistence (5 s) |
| `FNP_HDG_DIFF` | `0.1745329f` |  | rad | Magnetic minus AHRS heading beyond this is a disagreement |
| `FNP_HDG_PERSIST` | `FCS_FRAMES(5000u)` |  | frames | Heading disagreement persistence (5 s) |
| `FNP_MAG_ATT_MAX` | `0.7f` |  | rad | Magnetic heading computed only below this bank and pitch |
| `FNP_SLIP_MASS` | `2700.0f` |  | kg | Aircraft mass used to turn the lateral specific force into a side force |
| `FNP_SLIP_TR_K` | `250.0f` |  | N/deg | Tail rotor thrust per degree of blade pitch at 100 % rotor speed and sea-level density |
| `FNP_SLIP_NR_REF` | `100.0f` |  | % | Rotor speed at which the tail rotor thrust constants are given |
| `FNP_SLIP_TR_KV` | `120.0f` |  | N s/m | Tail rotor thrust lost per m/s of sideways airspeed at the tail, at 100 % rotor speed and sea-level density |
| `FNP_SLIP_TR_PITCH0` | `7.0f` |  | deg | Tail rotor blade pitch with the tail actuator at mid-travel |
| `FNP_SLIP_TR_RANGE` | `18.0f` |  | deg | Tail rotor blade pitch removed per unit of tail actuator position (nose-right pedal lowers the pitch) |
| `FNP_SLIP_TR_ARM` | `6.0f` |  | m | Distance of the tail rotor behind the reference point (sideways airspeed at the tail from the yaw rate) |
| `FNP_SLIP_TR_SHARE` | `0.853f` |  |  | Share of the tail rotor thrust that remains as side force on the aircraft |
| `FNP_SLIP_FIN_SA` | `4.41f` |  | m^2 | Side force of the fin per unit of dynamic pressure and radian of sideslip (area 1.26 m^2 x lift slope 3.5 /rad) |
| `FNP_SLIP_FIN_B0` | `0.1396f` |  | rad | Sideslip of zero side force of the fin (camber and incidence, 8 deg): at zero sideslip the fin pushes to the right and carries anti-torque |
| `FNP_SLIP_V0` | `15.0f` |  | m/s | Calibrated airspeed below which the lateral specific force is not used for the sideslip |
| `FNP_SLIP_V1` | `25.0f` |  | m/s | Calibrated airspeed from which the lateral specific force is used in full |
| `FNP_SLIP_AY_TAU` | `1.0f` |  | s | Time constant of the filter of the side-force balance (lateral specific force, tail rotor pitch, yaw rate) |
| `FNP_SLIP_TAU` | `5.0f` |  | s | Time constant with which the cross-heading wind follows the sideslip measured from the side force |
| `FNP_SLIP_MAX` | `0.35f` |  | rad | Largest sideslip the side-force balance reports |
| `FNP_SLIP_DEN_MIN` | `500.0f` |  | N/rad | Smallest side force per radian of sideslip for which the balance is solved |
| `FNP_SLIP_SIGMA_MIN` | `0.4f` |  |  | Smallest density ratio used for the tail rotor thrust |
| `FNP_SLIP_SIGMA_MAX` | `1.3f` |  |  | Largest density ratio used for the tail rotor thrust |
| `FNP_SLIP_FUS_S` | `8.0f` |  | m^2 | Side area of the fuselage: its side force is dynamic pressure x this x sideslip x \|sideslip\| |
| `FNP_SLIP_CQ_MIN` | `1.0f` |  | N/rad^2 | Smallest quadratic coefficient for which the quadratic balance is solved |
| `FNP_SLIP_FOUR` | `4.0f` |  |  | Factor 4 of the discriminant of the quadratic side-force balance |

#### `apps/fcs/include/fcs_plan_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `PLN_OBST_MAX` | `32u` |  |  | Largest number of obstacles in the obstacle map, count |
| `PLN_POLY_MAX` | `8u` |  |  | Vertices of the polygon that stands for one inflated obstacle, count |
| `PLN_NODES` | `((PLN_OBST_MAX * PLN_POLY_MAX) + 2u)` | `258` |  | Nodes of one search: every polygon vertex, the start and the goal, count |
| `PLN_PATH_MAX` | `48u` |  |  | Points of the planned path (route waypoints and avoidance points), count |
| `PLN_MARGIN` | `25.0f` |  | m | Lateral safety margin added round every obstacle |
| `PLN_V_CLR` | `15.0f` |  | m | Vertical clearance added above every obstacle top |
| `PLN_ALT_MAX` | `300.0f` |  | m | Highest altitude, above the route origin elevation, to which the planner climbs over obstacles |
| `PLN_NODE_OFS` | `2.0f` |  | m | Distance by which a search node is placed outside its polygon vertex |
| `PLN_TOUCH` | `0.05f` |  | m | Length of a segment inside a polygon below which the segment only touches it |
| `PLN_EPS_DEN` | `1.0e-6f` |  | m | Projection of a segment on an edge normal below which the segment is parallel to the edge |
| `PLN_OCT_SEC` | `1.0823922f` |  |  | Ratio of the vertex radius to the inscribed radius of a regular octagon, 1 / cos 22.5 deg |
| `PLN_OCT_CHAMFER` | `0.41421356f` |  |  | Corner cut of the octagon round an inflated box, tan 22.5 deg (sqrt 2 - 1) of the margin |
| `PLN_OCT_STEP` | `(FCS_PI / 4.0f)` | `0.785398` | rad | Angle between two vertices of the octagon |
| `PLN_AVOID_SPD` | `20.0f` |  | m/s | Largest ground speed on a leg to an avoidance point |
| `PLN_SLOW_D` | `600.0f` |  | m | Distance before the first avoidance point of a leg where the speed is reduced |
| `PLN_CLIMB_K` | `0.75f` |  |  | Fraction of the FMS climb rate counted on when a climb over an obstacle is planned |
| `PLN_CLIMB_W` | `2.0f` |  | m/m | Cost, in metres of path, of each metre climbed above the leg level (and descended again) |
| `PLN_PT_MIN` | `5.0f` |  | m | Distance below which two consecutive path points are merged |
| `PLN_FINAL_LEN` | `500.0f` |  | m | Length of the straight final approach kept clear before the landing point |
| `PLN_FINAL_DIRS` | `12u` |  |  | Final approach directions tried: along the last leg, into the wind, then every PLN_FINAL_STEP, count |
| `PLN_FINAL_STEP` | `(FCS_PI / 6.0f)` | `0.523599` | rad | Angle between two final approach directions tried |
| `PLN_WIND_MIN` | `3.0f` |  | m/s | Wind speed above which the into-wind final is tried second |
| `PLN_LAND_RING` | `100.0f` |  | m | Distance round the landing point whose obstacles set the height of a steep approach |
| `PLN_STEEP_HGT` | `30.0f` |  | m | Lowest height above the landing point of the point where a steep approach starts its vertical descent |
| `PLN_OPS_STEP` | `3000u` |  |  | Planner operations per FMS step, count |
| `PLN_OPS_MAX` | `6000000u` |  |  | Planner operations after which a plan is abandoned, count |
| `PLN_UNIT_OPS` | `(PLN_NODES * 2u)` | `516` |  | Most operations one unit of planner work does, count |
| `PLN_INF` | `1.0e30f` |  | m | Path cost of a node not reached |
| `PLN_START_Q` | `1.0f` |  | m | Step to which the start position and altitude of a plan are rounded |
| `PLN_LEAD_S` | `2.5f` |  | s | Time ahead, at the present ground velocity, of the lead-in point a plan in forward flight starts from |
| `PLN_VEL_Q` | `1.0f` |  | m/s | Step to which the ground velocity giving the lead-in point is rounded |
| `PLN_WIND_Q` | `1.0f` |  | m/s | Step to which the wind components given to the planner are rounded |
| `PLN_OBST_WAIT_MS` | `3000u` |  | ms | Longest wait, after a route is loaded, for the obstacle list of that route |
| `PLN_JOIN_D` | `10.0f` |  | m | Largest distance between the present position and the start of the path when the mission starts |
| `PLN_PROX_D` | `15.0f` |  | m | Horizontal distance from an obstacle below which the OBSTACLE caution comes on |
| `PLN_PROX_V` | `10.0f` |  | m | Height above an obstacle's top below which it counts for the OBSTACLE caution |
| `PLN_PROX_CUE` | `0.5f` |  |  | Shaker level at the proximity distance PLN_PROX_D, rising to 1 at the obstacle |
| `PLN_STEEP_VS` | `1.5f` |  | m/s | Largest descent rate of the vertical descent of a steep approach |
| `PLN_GA_LEN` | `1500.0f` |  | m | Longest climb-out of a go-around before its first turn |
| `PLN_GA_FIX_NEAR` | `2000.0f` |  | m | Distance before the landing point of the nearer re-entry fix of a go-around |
| `PLN_GA_ARC_N` | `12u` |  |  | Pieces of a go-around half circle checked against the obstacles, count |
| `PLN_TLM_PAGE` | `8u` |  |  | Path points in one telemetry frame, count |
| `PLN_TLM_HOLD_MS` | `500u` |  | ms | Time each page of the path stays in the telemetry |

#### `apps/fcs/include/fcs_power_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `PWR_INT_V` | `16.0f` |  | V | Supply voltage below which the lane takes its supply as interrupted |
| `PWR_HOLDUP_MS` | `200u` |  | ms | Hold-up time of the lane power supply at full load |
| `PWR_SHUTDOWN_MS` | `150u` |  | ms | Length of a supply interrupt after which the lane shuts down in order |
| `PWR_SHUTDOWN_FRAMES` | `FCS_FRAMES(PWR_SHUTDOWN_MS)` |  | frames | PWR_SHUTDOWN_MS in 160 Hz frames |
| `PWR_REJOIN_MAX` | `3u` |  |  | Automatic rejoins of a lane after a power loss that the other lanes accept, count |

#### `apps/fcs/include/fcs_tail_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `TRF_YAW_ERR` | `(4.0f * FCS_D2R)` | `0.0698132` | rad/s | Yaw rate above its command beyond which the yaw counts as disturbed |
| `TRF_YAW_ERR_STRONG` | `(15.0f * FCS_D2R)` | `0.261799` | rad/s | The same for the detection without the tail gearbox speed |
| `TRF_PED_DELTA` | `0.12f` |  |  | Tail servo travel to the nose-left side of its reference with which the yaw counts as commanded against |
| `TRF_PED_DELTA_STRONG` | `0.4f` |  |  | The same for the detection without the tail gearbox speed |
| `TRF_PED_STOP` | `0.9f` |  |  | Tail servo position beyond which it counts as at the nose-left stop |
| `TRF_PED_TAU` | `2.0f` |  | s | Time constant of the tail servo reference (its trim position) |
| `TRF_YAW_FRAMES` | `FCS_FRAMES(100u)` |  | frames | Persistence of the yaw evidence (100 ms) |
| `TRF_STRONG_FRAMES` | `FCS_FRAMES(400u)` |  | frames | Persistence of the strong yaw evidence (400 ms) |
| `TRF_ONLY_FRAMES` | `FCS_FRAMES(3000u)` |  | frames | Time of speed evidence without yaw evidence after which the speed sensing is suspected (3 s) |
| `TRF_VOTE_MIN` | `2u` |  |  | Lanes that must detect the failure for the latch, lanes |
| `TRF_V_LO` | `52.0f` |  | m/s | Lowest airspeed of the speed reference after the failure |
| `TRF_V_HI` | `65.0f` |  | m/s | Highest airspeed of the speed reference after the failure |
| `TRF_V_IDLE` | `36.0f` |  | m/s | Airspeed below which the engines are commanded to idle at once |
| `TRF_BETA_LIM` | `(14.0f * FCS_D2R)` | `0.244346` | rad | Sideslip beyond which the collective is lowered |
| `TRF_K_BETA_COLL` | `0.006f` |  |  | Collective taken off per frame and radian of sideslip beyond TRF_BETA_LIM, 1/rad |
| `TRF_COLL_UP` | `0.0005f` |  |  | Collective the limit lets through per frame after the failure |
| `TRF_TRK_GS_MIN` | `10.0f` |  | m/s | Ground speed above which the ground track is held after the failure |
| `TRF_AP_DISC_FRAMES` | `FCS_FRAMES(2000u)` |  | frames | Time AP DISCONNECT is shown when the failure drops autopilot modes (2 s) |
| `TRF_GATE_SINK` | `9.0f` |  | m/s | Rate of descent of the autorotative glide used to place its start |
| `TRF_GATE_K` | `0.75f` |  |  | Share of the present ground speed that the glide keeps on average |
| `TRF_GATE_D0` | `100.0f` |  | m | Distance added for the flare and the last metres |
| `TRF_GATE_AGL` | `100.0f` |  | m | Height above ground below which a mission does not descend under power after the failure |
| `TRF_AGL_FLOOR` | `40.0f` |  | m | Height above ground below which, with the failure latched under power, the autorotative landing is started whatever the mode |

#### `apps/fcs/include/fcs_types.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `FCS_VERSION` | `"AZOS-FCS 1.1.0"` |  |  | FCS software part number and version |
| `FCS_ACT_CCDL_BYTES` | `(HAL_ACTS * FCS_ACT_REC_BYTES)` | `32` | bytes | CCDL: this lane's channel of each actuator |
| `FCS_ACT_VIEW_BYTES` | `(HAL_ACTS * ((HAL_LANES * FCS_ACT_REC_BYTES) + FCS_ACT_UNIT_BYTES))` | `112` | bytes | Status and telemetry: every channel and actuator as this lane sees them |

#### `apps/fcs/include/fcs_util_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `UTL_TWO_PI` | `(2.0f * FCS_PI)` | `6.28319` | rad | One turn, the period of the angle wrapping |
| `UTL_FINITE_MAX` | `3.0e38f` |  |  | Magnitude from which a value counts as not finite (fcs_finite) |
| `UTL_HALF` | `0.5f` |  |  | Weight of each of two values in their mean (the vote of two lanes, the collective servo position from the left and right servos) |

#### `apps/fcs/include/fcs_vis_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `FVS_TRK_MAX` | `16u` |  |  | Vision identities followed at once, count |
| `FVS_BOX_MAX` | `8u` |  |  | Sensed obstacles the lanes keep and put in the obstacle map, count |
| `FVS_FRESH_MS` | `150u` |  | ms | Time a lane offers its last accepted report to the vote after it arrived |
| `FVS_AGE_MAX_MS` | `400u` |  | ms | Report refused when its pictures were exposed longer ago than this when it was sent |
| `FVS_LINK_MS` | `500u` |  | ms | Own link without an accepted new report this long, once the vision computer has been heard: VIS LINK |
| `FVS_FAIL_MS` | `1000u` |  | ms | The stale-data timeout: no valid voted report of a new picture this long, once one has been seen (or the unit has talked for FVS_START_MS), sets VISION FAIL |
| `FVS_FAIL_OK_MS` | `300u` |  | ms | VISION FAIL ends only while valid reports of new pictures come at most this far apart |
| `FVS_FAIL_CLEAR_MS` | `2000u` |  | ms | and has done so for this long |
| `FVS_FAIL_MIN_ON_MS` | `5000u` |  | ms | VISION FAIL, once set, stays at least this long |
| `FVS_FAIL_MIN_OFF_MS` | `2000u` |  | ms | VISION FAIL, once ended, is not set again for at least this long |
| `FVS_START_MS` | `10000u` |  | ms | A unit whose reports have never been valid this long after its first one has failed (VISION FAIL) |
| `FVS_VOTE_MS` | `1000u` |  | ms | Lanes offering reports without a majority this long: VIS VOTE |
| `FVS_CONFIRM_MS` | `300u` |  | ms | An identity must have been in the voted reports for this long before the lanes act on it |
| `FVS_CONFIRM_N` | `3u` |  |  | and in at least this many of its pictures, count |
| `FVS_DROP_MS` | `1000u` |  | ms | An identity not yet acted on is forgotten when not seen for this long |
| `FVS_RESYNC_N` | `3u` |  | frames | Good reports in a row, their message counters rising by exactly 1, that make a lane take up a new sequence of counters once it has accepted none for FVS_LINK_MS: the unit started again |
| `FVS_HOLD_MS` | `2000u` |  | ms | A refused report or obstacle keeps its maintenance fault this long; VIS LINK and VIS VOTE end only when their condition has been false this long |
| `FVS_PLACE_MAX_M` | `700.0f` |  | m | A sensed obstacle whose centre is farther from the aircraft is refused as implausible |
| `FVS_HALF_MIN_M` | `0.5f` |  | m | Smallest half length or half width of a plausible sensed obstacle |
| `FVS_HALF_MAX_M` | `600.0f` |  | m | Largest half length or half width of a plausible sensed obstacle |
| `FVS_TOP_LOW_M` | `50.0f` |  | m | A sensed obstacle whose top is more than this below the ground under the aircraft is refused as implausible |
| `FVS_TOP_HIGH_M` | `1500.0f` |  | m | and whose top is more than this above it |
| `FVS_SEE_M` | `200.0f` |  | m | Range within which the vision computer reports an obstacle in view in any weather and light it calls valid |
| `FVS_SEE_HALF_DEG` | `20.0f` |  | deg | An obstacle counts as in view when its centre is within this angle of the heading |
| `FVS_SEE_LATE_MS` | `1500u` |  | ms | A first sighting is much nearer than expected when the obstacle had been in view within FVS_SEE_M for this long before it |
| `FVS_WAY_MS` | `250u` |  | ms | The aircraft's position and heading are recorded this often for the test |
| `FVS_WAY_N` | `((FVS_SEE_LATE_MS / FVS_WAY_MS) + 1u)` | `7` |  | Records kept: the present one and those of the last FVS_SEE_LATE_MS, count |
| `FVS_PIC_MS` | `100u` |  | ms | The vision computer's picture period: each more picture asked of an identity is this much more time |
| `FVS_CLOSE_STEP_M` | `70.0f` |  | m | A first sighting much nearer than expected must be counted in one more picture, and wait FVS_PIC_MS more, for each this much its centre is inside FVS_SEE_M |
| `FVS_CLOSE_EXTRA_N` | `2u` |  |  | Most pictures asked beyond FVS_CONFIRM_N, count |
| `FVS_CLOSE_CONF_ON` | `60u` |  | % | An identity first sighted much nearer than expected is believed only on a report whose confidence is at least this |
| `FVS_CLOSE_CONF_OFF` | `50u` |  | % | and its count starts again on a report whose confidence is below this; in between, the picture counts but does not make it believed |
| `FVS_GROW_TOL_M` | `3.0f` |  | m | A kept obstacle's box grows to hold the newly reported box when that passes it by more than this |
| `FVS_OPEN_TOP_M` | `300.0f` |  | m | Added to the top of an obstacle whose top was not seen (above the picture) |
| `FVS_KEEP_M` | `2000.0f` |  | m | A kept sensed obstacle is forgotten once its centre is this far from the aircraft |
| `FVS_AHEAD_S` | `15.0f` |  | s | OBSTACLE AHEAD: a kept obstacle within this time along the ground track |
| `FVS_AHEAD_D_M` | `15.0f` |  | m | and passing closer than this beside its footprint |
| `FVS_AHEAD_H_M` | `15.0f` |  | m | and with the aircraft lower than this above its top |
| `FVS_AHEAD_V` | `3.0f` |  | m/s | Ground speed below which no obstacle counts as ahead |
| `FVS_AHEAD_HYST_M` | `5.0f` |  | m | Once an obstacle is ahead, the test goes on with FVS_AHEAD_D_M and FVS_AHEAD_H_M this much larger |
| `FVS_AHEAD_HYST_S` | `2.0f` |  | s | and with FVS_AHEAD_S this much longer |
| `FVS_AHEAD_V_HYST` | `1.0f` |  | m/s | and with FVS_AHEAD_V this much lower |
| `FVS_AHEAD_HOLD_MS` | `3000u` |  | ms | OBSTACLE AHEAD ends only when its condition has been false this long |
| `FVS_AHEAD_MIN_ON_MS` | `5000u` |  | ms | OBSTACLE AHEAD, once set, stays at least this long |
| `FVS_AHEAD_MIN_OFF_MS` | `2000u` |  | ms | OBSTACLE AHEAD, once ended, is not set again for at least this long |
| `FVS_STOP_DECEL` | `1.5f` |  | m/s^2 | Deceleration counted on to stop: that of the automatic hover the hold engages |
| `FVS_STOP_REACT_S` | `1.0f` |  | s | Time from the hold to the deceleration counted on to stop |
| `FVS_STOP_BUF_M` | `30.0f` |  | m | Added to the stopping distance: the hold starts while the obstacle's margin is farther than the stop plus this |
| `FVS_LOOK_M` | `3000.0f` |  | m | Distance along the path flown checked against the kept obstacles |
| `FVS_CLIP_MIN_M` | `1.0f` |  | m | A path leg crosses an obstacle's margin when more than this of it lies inside |
| `FVS_MSG_TYPE` | `0x56u` | `86` |  | Message type in byte 1: lane vision message (channel 2), ASCII 'V' |
| `FVS_MSG_OBST_BYTES` | `28u` |  | bytes | One obstacle in the message: identity, confidence, flags, age (one byte each), latitude and longitude codes, half length, half width, heading and top |
| `FVS_MSG_FIXED` | `19u` |  | bytes | Payload before and after the obstacles: offered (1), message counter (4), frame counter (4), exposure (4), status (1), obstacle count (1), kept set CRC (4) |
| `FVS_MSG_PAYLOAD` | `(FVS_MSG_FIXED + (HAL_VIS_OBST_MAX * FVS_MSG_OBST_BYTES))` | `243` | bytes | Payload of the vision message |
| `FVS_MSG_BYTES` | `(FCS_CCDL_HDR_BYTES + FVS_MSG_PAYLOAD + FCS_CCDL_CRC_BYTES)` | `255` | bytes | Whole vision message |
| `FVS_BOX_BYTES` | `26u` |  | bytes | One kept obstacle serialised for the set CRC: latitude and longitude codes, half length, half width, heading, top, identity, open |
| `FVS_TLM_HOLD_MS` | `500u` |  | ms | Each kept obstacle is given in the telemetry for this long, in turn |

#### `apps/fcs/include/fcs_vote_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `VOT_MEDIAN_VALUES` | `3u` |  |  | Used values voted by their median (mid-value select), count |
| `VOT_MEAN_VALUES` | `(VOT_MEDIAN_VALUES - 1u)` | `2` |  | Used values voted by their mean (one lane of the triplex excluded), count |
| `VOT_MONITOR_VALUES` | `VOT_MEDIAN_VALUES` | `3` |  | Used values needed to monitor a sensor group or input, that is to count a lane's miscompares with the vote, count |
| `VOT_GROUP_MAX` | `7u` |  |  | Largest number of values in a sensor group (GNSS: seven), count |
| `VOT_ENG_SW_ROUND` | `0.25f` |  |  | Added to the voted engine-switch position before it is truncated to a position |
| `VOT_BUTTON_BITS` | `16u` |  | bits | Bits of the button word voted one by one (bit-wise majority) |
| `VOT_BUTTON_MASK` | `((1u << VOT_BUTTON_BITS) - 1u)` | `65535` |  | The voted bits of the button word |
| `VOT_SENSOR_PERSIST` | `FCS_FRAMES(100u)` |  | frames | Consecutive miscompare frames before a sensor, or a monitored input value, is latched failed (100 ms, 16 frames) |
| `VOT_DISCRETE_PERSIST` | `FCS_FRAMES(1000u)` |  | frames | Consecutive miscompare frames before a lane's discrete, engine switch or button word is latched failed (1 s, 160 frames) |
| `VOT_THR_RATE` | `0.06f` |  | rad/s | Miscompare threshold of the IMU body rates p, q, r |
| `VOT_THR_ACCEL` | `2.0f` |  | m/s^2 | Miscompare threshold of the IMU accelerations ax, ay, az |
| `VOT_THR_ATT` | `0.06f` |  | rad | Miscompare threshold of the AHRS bank and pitch angles |
| `VOT_THR_HDG` | `0.10f` |  | rad | Miscompare threshold of the AHRS heading (compared on the circle) |
| `VOT_THR_IAS` | `4.0f` |  | m/s | Miscompare threshold of the indicated airspeed |
| `VOT_THR_BARO_ALT` | `20.0f` |  | m | Miscompare threshold of the barometric altitude |
| `VOT_THR_BARO_RATE` | `2.5f` |  | m/s | Miscompare threshold of the barometric vertical speed |
| `VOT_THR_RADALT` | `4.0f` |  | m | Miscompare threshold of the radar-altimeter height near the ground (it grows with height by FCP_RADALT_THR_K) |
| `VOT_THR_GNSS_POS` | `20.0f` |  | m | Miscompare threshold of the GNSS position north, east and altitude |
| `VOT_THR_GNSS_MVAR` | `0.01745329f` |  | rad | Miscompare threshold of the GNSS magnetic variation (1 deg) |
| `VOT_THR_GNSS_VEL` | `1.5f` |  | m/s | Miscompare threshold of the GNSS velocities north, east and down |
| `VOT_THR_INCEPT` | `0.08f` |  |  | Miscompare threshold of the inceptor positions (fraction of full travel) |
| `VOT_THR_NR` | `3.0f` |  | % | Miscompare threshold of the rotor speed |
| `VOT_THR_N1` | `4.0f` |  | % | Miscompare threshold of an engine's gas-generator speed N1 |
| `VOT_THR_TOT` | `40.0f` |  | degC | Miscompare threshold of an engine's turbine outlet temperature |
| `VOT_THR_TORQUE` | `6.0f` |  | % | Miscompare threshold of an engine's torque |
| `VOT_THR_OIL` | `1.5f` |  | bar | Miscompare threshold of an engine's oil pressure |
| `VOT_THR_LVDT` | `0.08f` |  | fraction of the -1 .. 1 travel) | Miscompare threshold of the servo positions (LVDTs |
| `VOT_THR_HYD` | `20.0f` |  | bar | Miscompare threshold of the hydraulic pressures |
| `VOT_THR_SEL_HDG` | `0.035f` |  | rad | Miscompare threshold of the selected heading (2 deg) |
| `VOT_THR_SEL_ALT` | `5.0f` |  | m | Miscompare threshold of the selected altitude |
| `VOT_THR_SEL_SPD` | `1.0f` |  | m/s | Miscompare threshold of the selected speed |
| `VOT_THR_SEL_WP` | `5.0f` |  | m | Miscompare threshold of the waypoint position north and east |
| `VOT_WOW_DEBOUNCE` | `FCS_FRAMES(50u)` |  | frames | Frames a new voted weight-on-wheels state must be steady before it is taken, both ways (50 ms) |
| `VOT_SWITCH_DEBOUNCE` | `FCS_FRAMES(50u)` |  | frames | Frames a new voted DIRECT LAW or maintenance switch state must be steady before it is taken, both ways (50 ms) |
| `VOT_ENG_SW_DEBOUNCE` | `FCS_FRAMES(100u)` |  | frames | Frames a new voted engine switch position must be steady before it is taken (100 ms) |
| `VOT_CCDL_STALE_LIMIT` | `FCS_FRAMES(30u)` |  | frames | Consecutive stale frames before a CCDL link is declared down (30 ms, 5 frames) |
| `VOT_OUTPUT_THRESHOLD` | `0.06f` |  |  | Servo command difference from the vote that counts as a miscompare (fraction of the -1 .. 1 travel) |
| `VOT_OUTPUT_PERSIST` | `FCS_FRAMES(50u)` |  | frames | Consecutive miscompare frames before a lane puts another lane in its ballot, or counts its own fault (50 ms, 8 frames) |
| `VOT_COMPARE_MIN` | `2u` |  |  | Used commands needed to count output miscompares, count |
| `VOT_BALLOTS_OUT` | `(HAL_LANES - 1u)` | `2` |  | Ballots from fresh command messages that vote a lane out, count |
| `VOT_WRAP_THRESHOLD` | `0.05f` |  |  | Difference between the servo drive read back and the command sent that counts as a wrap-around fault (fraction of the -1 .. 1 travel) |
| `VOT_WRAP_PERSIST` | `FCS_FRAMES(30u)` |  | frames | Consecutive wrap-around fault frames before the lane counts its own fault and disengages (30 ms, 5 frames) |
| `VOT_REENGAGE_FRAMES` | `FCS_FRAMES(1000u)` |  | frames | Frames of agreement with the vote needed to engage after a reset or start, while another lane is engaged (1 s, 160 frames) |
| `VOT_EQUALIZE_MIN` | `2u` |  |  | Used lanes needed to set the control-law integrators (and, while disengaged, the guidance states) to their vote, count |

#### `apps/fcs/lanes/claw_a.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `A_FADE` | `(1.0f - FCS_DT)` |  |  | Transition fader decay per frame (1 s time constant) |
| `ENV_ARM_FRAMES` | `FCS_FRAMES(CLAW_ENV_ARM)` |  | frames (160 Hz) | Frames in NORMAL or DEGRADED law in flight before the outputs keep to the monitor's band |

#### `apps/fcs/lanes/claw_b.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `Q_ONE` | `CLB_ONE` | `65536` | Q16.16 | 1.0 in Q16.16 |
| `Q(x)` | `((q16_t)(((x) * CLB_SCALE_D) + (((x) >= 0.0) ? CLB_ROUND_D : -CLB_ROUND_D)))` |  |  | Constant to Q16.16, rounded to nearest at compile time |
| `QP(g)` | `Q((azos_f64)(g))` |  | Q16.16 | Q16.16 value of an azos_f32 parameter |
| `QP_DT(g)` | `Q((azos_f64)(g) * CLB_DT)` |  | Q16.16 | Q16.16 value of an azos_f32 integral gain or rate times the frame period CLB_DT |
| `B_KTH` | `QP(CLAW_KTH)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_KITH_DT` | `QP_DT(CLAW_KITH)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_KQ` | `QP(CLAW_KQ)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_KPH` | `QP(CLAW_KPH)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_KIPH_DT` | `QP_DT(CLAW_KIPH)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_KP` | `QP(CLAW_KP)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_KR` | `QP(CLAW_KR)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_KIR_DT` | `QP_DT(CLAW_KIR)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_KPED_FF` | `QP(CLAW_KPED_FF)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_KH` | `QP(CLAW_KH)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_KIH_DT` | `QP_DT(CLAW_KIH)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_RAMP_DT` | `QP_DT(CLAW_GROUND_RAMP)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_FLAT` | `QP(CLAW_FLAT_PITCH)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_GROUND_STEP` | `QP_DT(CLAW_GROUND_SLEW)` |  | Q16.16 | Largest ground-collective change per frame (0.3 /s times the frame period) |
| `B_KNR` | `QP(CLAW_KNR)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_KINR_DT` | `QP_DT(CLAW_KINR)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_KQR` | `QP(CLAW_KQR)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_KIQR_DT` | `QP_DT(CLAW_KIQR)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_KPR` | `QP(CLAW_KPR)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_KIPR_DT` | `QP_DT(CLAW_KIPR)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_KDIR` | `QP(CLAW_KDIR)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_KQD` | `QP(CLAW_KQD)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_KPD` | `QP(CLAW_KPD)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_KRD` | `QP(CLAW_KRD)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_INT_ATT` | `QP(CLAW_INT_ATT)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_INT_YAW` | `QP(CLAW_INT_YAW)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_AUG_LON` | `QP(CLAW_AUG_LON)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_AUG_LAT` | `QP(CLAW_AUG_LAT)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_AUG_PED` | `QP(CLAW_AUG_PED)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_AUG_WQ` | `QP(CLAW_AUG_WQ)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_AUG_WP` | `QP(CLAW_AUG_WP)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_AUG_WR` | `QP(CLAW_AUG_WR)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_TRIM_STEP` | `QP_DT(CLAW_TRIM_RATE)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_TRIM_STEP_YAW` | `QP_DT(CLAW_TRIM_RATE_YAW)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_AUG_KC` | `QP(CLAW_AUG_KC)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_C_ALPHA` | `Q((azos_f64)CLB_DT / (azos_f64)CLAW_AUG_TC)` |  | Q16.16 | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_ENV_CYC` | `QP(CLAW_ENV_CYC)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_ENV_STEP` | `QP_DT(CLAW_ENV_RATE)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_ENV_ARM` | `FCS_FRAMES(CLAW_ENV_ARM)` |  | frames (160 Hz) | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_FADE` | `Q(1.0 - CLB_DT)` |  | Q16.16 | Lane B copy of A_FADE: Transition fader decay per frame (1 s time constant) |
| `B_HV_ERR_MAX` | `QP(CLAW_HV_ERR_MAX)` |  |  | (Gains of the common control-law specification (fcs_claw_params.h), in Q16.16) |
| `B_GROUND_STICK` | `QP(CLAW_GROUND_STICK)` |  | Q16.16 | Cyclic gain on the ground (0.3 of flight authority) |
| `B_MIX_C` | `QP(CLAW_MIX_COLL)` |  | Q16.16 | Collective gain of the swashplate mixing (0.6) |
| `B_MIX_CYC` | `QP(CLAW_MIX_CYC)` |  | Q16.16 | Cyclic gain of the swashplate mixing (0.4) |
| `B_HALF` | `QP(CLAW_COLL_MID)` |  | Q16.16 | 0.5: collective at which the pedal feedforward is zero |
| `B_HUNDRED` | `QP(CLAW_NR_REF)` |  | Q16.16 | 100 %: governed rotor speed in NR_GOV |

#### `apps/fcs/lanes/claw_c.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `MIX_Z` | `(CLAW_COLL_SCALE * CLAW_MIX_COLL)` | `1.2` |  | Servo travel per unit collective axis: z0 = MIX_Z u_coll - CLAW_MIX_COLL |

#### `apps/fcs/src/fcs_act_health.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `AZOS_FILE_ID` | `AZOS_FILE_FCS_ACT_HEALTH` |  |  |  |
| `ACT_DETAIL(a, k)` | `((azos_u8)(((a) * FCS_ACT_DETAIL_STRIDE) + (k)))` |  |  | Fault detail of a channel |

#### `apps/fcs/src/fcs_bit.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `AZOS_FILE_ID` | `AZOS_FILE_FCS_BIT` |  |  |  |

#### `apps/fcs/src/fcs_cond.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `AZOS_FILE_ID` | `AZOS_FILE_FCS_COND` |  |  |  |

#### `apps/fcs/src/fcs_drivetrain.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `AZOS_FILE_ID` | `AZOS_FILE_FCS_DRIVETRAIN` |  |  |  |

#### `apps/fcs/src/fcs_elec.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `AZOS_FILE_ID` | `AZOS_FILE_FCS_ELEC` |  |  |  |

#### `apps/fcs/src/fcs_guidance.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `DETENT` | `FCS_LEVER_DETENT` | `0.05` |  | Collective detent half-width |
| `LEVER_UP` | `(FCS_LEVER_DETENT_POS + DETENT)` | `0.55` |  | Top of the collective detent |
| `LEVER_DOWN` | `(FCS_LEVER_DETENT_POS - DETENT)` | `0.45` |  | Bottom of the collective detent |
| `THETA_LIM_TRC` | `FCS_ENV_THETA_LIM_TRC` | `0.349066` |  | Pitch limit at low speed |
| `THETA_LIM_FWD` | `FCS_ENV_THETA_LIM_FWD` | `0.436332` |  | Pitch limit in forward flight |
| `PHI_LIM_TRC` | `FCS_ENV_PHI_LIM_TRC` | `0.349066` |  | Bank limit at low speed |
| `PHI_LIM_FWD` | `FCS_ENV_PHI_LIM_FWD` | `0.610865` |  | Bank limit in forward flight |
| `CLIMB_MAX` | `FCS_LEVER_CLIMB_MAX` | `7.5` | m/s | Full-lever climb rate |
| `DESC_MAX` | `FCS_LEVER_DESC_MAX` | `5.0` | m/s | Full-down-lever descent rate |

#### `apps/fcs/src/fcs_health.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `AZOS_FILE_ID` | `AZOS_FILE_FCS_HEALTH` |  |  |  |
| `FCS_KDEF(name, code, sev, text)` | `{ FCS_FAULT_KCODE(code), (azos_u8)(sev), #name, (text) },` |  |  | The FCS catalogue as the application catalogue of AZOS, each code at FCS_FAULT_KCODE |
| `FCS_KFITS(name, code, sev, text)` | `AZOS_STATIC_ASSERT((code) <= (AZOS_FAULT_APP_LAST - AZOS_FAULT_APP_FIRST), kfits_##name); AZOS_STATIC_ASSERT((code) < (FLR_OCC_SCALE / FLR_DETAIL_SCALE), kclr_##name);` |  |  | Every FCS code lies in the application range of AZOS once placed there, and fits the code field of an FLT_FAULT_CLEARED detail |
| `FCS_KCOUNT` | `(sizeof(k_catalogue) / sizeof(k_catalogue[0]))` |  |  | Entries of the FCS catalogue |

#### `apps/fcs/src/fcs_lane.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `ALL_PROCS` | `((azos_u64)((AZOS_PROC_BIT(PROC_COUNT)) - 1u))` |  |  | Every schedule-table entry of the lane |
| `ALL` | `((azos_u16)((1u << AZOS_MINORS_PER_MAJOR) - 1u))` |  |  | Every minor frame (160 Hz) |
| `EVEN` | `((azos_u16)(LNP_MASK_EVEN & ALL))` |  |  | Even minor frames (80 Hz) |
| `ODD` | `((azos_u16)(LNP_MASK_ODD & ALL))` |  |  | Odd minor frames (80 Hz) |
| `MAJOR` | `0x0001u` | `1` |  | First minor frame of the major frame only (40 Hz, a major-frame process) |

#### `apps/fcs/src/fcs_maint.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `FCS_MAINT_NAME(sym, code, maint)` | `{ (azos_u16)(code), (maint) },` |  |  | Expand an FCS_FAULTS_MAINT entry into a fault_name_t initialiser |
| `FAULT_NAMES` | `((azos_size)(sizeof(k_fault_names) / sizeof(k_fault_names[0])))` |  |  | Entries of k_fault_names |
| `HEALTH_NAMES` | `((azos_u32)HEALTH_FAILED + 1u)` |  |  | Names of the lane health, one per fcs_health_t value |

#### `apps/fcs/src/fcs_plan.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `NO_NODE` | `AZOS_U16_MAX` | `65535` |  | No node |

#### `apps/fcs/src/fcs_tail.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `AZOS_FILE_ID` | `AZOS_FILE_FCS_TAIL` |  |  |  |

#### `apps/fcs/src/fcs_vis.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `FVS_ST_CAMS` | `((azos_u8)((azos_u32)HAL_VIS_ST_CAM_L \| (azos_u32)HAL_VIS_ST_CAM_R \| (azos_u32)HAL_VIS_ST_ALIGN))` |  |  | Status bits that together make the cameras available (the telemetry's FVS_TLM_CAMS) |

#### `apps/fcs/src/fcs_vote.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `SG_AIR_ALT` | `1u` |  |  | Index of the pressure altitude in the air-data group |

#### `apps/vision/include/vis_app.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `VIS_FAULT_KCODE(code)` | `((azos_u16)(AZOS_FAULT_APP_FIRST + (azos_u16)(code)))` |  |  | Code of a vision catalogue entry in the AZOS fault log (application range of azos_faults.h) |

#### `apps/vision/include/vis_faults.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `VIS_FAULTS(X)` | `X(VIS_FLT_CALIB, 1u, AZOS_SEV_CAUTION, "Camera calibration not read or not accepted") X(VIS_FLT_CAM_LOST, 2u, AZOS_SEV_CAUTION, "Camera sends no picture") X(VIS_FLT_CAM_FROZEN, 3u, AZOS_SEV_CAUTION, "Camera picture frozen") X(VIS_FLT_CAM_FLAT, 4u, AZOS_SEV_CAUTION, "Camera picture without contrast") X(VIS_FLT_CAM_PAIR, 5u, AZOS_SEV_CAUTION, "Pictures of the two cameras are not of one exposure") X(VIS_FLT_ALIGN, 6u, AZOS_SEV_CAUTION, "Camera pair out of alignment") X(VIS_FLT_NAV_SOURCE, 7u, AZOS_SEV_ADVISORY, "Navigation source without attitude, position or height") X(VIS_FLT_NAV_DISAGREE, 8u, AZOS_SEV_CAUTION, "Navigation sources disagree") X(VIS_FLT_NAV_LOST, 9u, AZOS_SEV_CAUTION, "No navigation for a picture's exposure") X(VIS_FLT_PORT, 10u, AZOS_SEV_CAUTION, "Partition port service failed") X(VIS_FLT_PACE, 11u, AZOS_SEV_CAUTION, "Obstacle list not recent") X(VIS_FLT_LINK, 12u, AZOS_SEV_CAUTION, "Link to a lane did not take the report") X(VIS_FLT_ENCODE, 13u, AZOS_SEV_CAUTION, "Report could not be serialised") X(VIS_FLT_LID_CALIB, 14u, AZOS_SEV_CAUTION, "Lidar calibration not read or not accepted") X(VIS_FLT_LID_LOST, 15u, AZOS_SEV_CAUTION, "No scan from the obstacle lidar") X(VIS_FLT_LID_FROZEN, 16u, AZOS_SEV_CAUTION, "Obstacle lidar scan frozen") X(VIS_FLT_LID_BLOOM, 17u, AZOS_SEV_CAUTION, "Obstacle lidar receiver saturated (bloomed)") X(VIS_FLT_LID_BLIND, 18u, AZOS_SEV_CAUTION, "Obstacle lidar window obscured") X(VIS_FLT_LID_BIT, 19u, AZOS_SEV_CAUTION, "Obstacle lidar built-in test failed") X(VIS_FLT_LID_REACH, 20u, AZOS_SEV_ADVISORY, "Obstacle lidar reach short (weather)")` |  |  | The codes above as X(name, code, severity, text), for tables of names and severities (severity on the AZOS scale of azos_faults.h) |
| `VIS_FAULTS_MAINT(X)` | `X(VIS_FLT_CALIB, 1u, "VIS CALIBRATION") X(VIS_FLT_CAM_LOST, 2u, "VIS CAMERA LOST") X(VIS_FLT_CAM_FROZEN, 3u, "VIS CAMERA FROZEN") X(VIS_FLT_CAM_FLAT, 4u, "VIS CAMERA NO CONTRAST") X(VIS_FLT_CAM_PAIR, 5u, "VIS CAMERA PAIR") X(VIS_FLT_ALIGN, 6u, "VIS CAMERA ALIGNMENT") X(VIS_FLT_NAV_SOURCE, 7u, "VIS NAV SOURCE") X(VIS_FLT_NAV_DISAGREE, 8u, "VIS NAV DISAGREE") X(VIS_FLT_NAV_LOST, 9u, "VIS NAV LOST") X(VIS_FLT_PORT, 10u, "VIS PORT") X(VIS_FLT_PACE, 11u, "VIS PACE") X(VIS_FLT_LINK, 12u, "VIS LINK") X(VIS_FLT_ENCODE, 13u, "VIS REPORT ENCODE") X(VIS_FLT_LID_CALIB, 14u, "VIS LIDAR CALIBRATION") X(VIS_FLT_LID_LOST, 15u, "VIS LIDAR LOST") X(VIS_FLT_LID_FROZEN, 16u, "VIS LIDAR FROZEN") X(VIS_FLT_LID_BLOOM, 17u, "VIS LIDAR BLOOM") X(VIS_FLT_LID_BLIND, 18u, "VIS LIDAR WINDOW") X(VIS_FLT_LID_BIT, 19u, "VIS LIDAR BIT") X(VIS_FLT_LID_REACH, 20u, "VIS LIDAR REACH")` |  |  | The codes above as X(name, code, maintenance message): the name the maintenance port, the maintenance page and the bus monitor show (maint in faults/vision.ini) |

#### `apps/vision/include/vis_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `VIS_W` | `480u` |  |  | Width of a rectified picture, px |
| `VIS_H` | `270u` |  |  | Height of a rectified picture, px |
| `VIS_PIX` | `(VIS_W * VIS_H)` | `129600` |  | Pixels of a picture, count |
| `VIS_HW` | `240u` |  |  | Width of the half-size pictures (VIS_W / 2), px |
| `VIS_HH` | `135u` |  |  | Height of the half-size pictures (VIS_H / 2), px |
| `VIS_HPIX` | `(VIS_HW * VIS_HH)` | `32400` |  | Pixels of a half-size picture, count |
| `VIS_AXES` | `3u` |  |  | Components of a vector in space, count |
| `VIS_F_PX` | `500.0f` |  |  | Focal length of the rectified pictures, px |
| `VIS_CX` | `239.5f` |  |  | Principal point x of the rectified pictures: the middle of the picture, px |
| `VIS_CY` | `134.5f` |  |  | Principal point y of the rectified pictures: the middle of the picture, px |
| `VIS_HALF` | `0.5f` |  |  | One half: rounding to the nearest and the middle of a cell |
| `VIS_TWO` | `2.0f` |  |  | Two: factor of the tangential terms of the lens model (hal_vis_calib_t) |
| `VIS_LUT_FRAC_BITS` | `7u` |  | bits | Bits of each interpolation fraction in a table entry |
| `VIS_LUT_POS_SHIFT` | `14u` |  | bits | Shift of the source pixel index in a table entry, and of the interpolated value (2 x VIS_LUT_FRAC_BITS) |
| `VIS_LUT_ONE` | `128u` |  |  | One whole pixel in units of the fractions (2^VIS_LUT_FRAC_BITS) |
| `VIS_LUT_MASK` | `127u` |  |  | Mask of one fraction (VIS_LUT_ONE - 1) |
| `VIS_LUT_NONE` | `0xFFFFFFFFu` | `4294967295` |  | Table entry of a rectified pixel that has no four source pixels round it |
| `VIS_LUT_ROUND` | `8192u` |  |  | Half of the product of two fractions' units (2^(VIS_LUT_POS_SHIFT - 1)): rounds the interpolation to the nearest |
| `VIS_GREY` | `128u` |  |  | Grey level of a rectified pixel without a source pixel, DN |
| `VIS_BASE_MIN` | `0.1f` |  | m | Smallest distance between the two optical centres accepted from the calibrations |
| `VIS_ROT_EPS` | `1.0e-9f` |  | rad | Rotation angle below which a rotation vector is taken as none |
| `VIS_RECT_MIN` | `64u` |  |  | Smallest width and height of the area where both rectified pictures are complete, px |
| `VIS_PRE_CAP` | `31` |  |  | Largest horizontal gradient of the prefilter, either sign; the prefiltered value is the gradient plus VIS_PRE_CAP, DN |
| `VIS_SOBEL_MID` | `2` |  |  | Weight of the middle row of the Sobel kernel |
| `VIS_HALF_TAPS_ROUND` | `2u` |  |  | Half of the four pixels averaged to make a half-size pixel: rounds the mean |
| `VIS_HALF_SHIFT` | `2u` |  | bits | Shift that divides the sum of four pixels by four |
| `VIS_HALF_STEP` | `2u` |  |  | Size ratio of two pyramid levels |
| `VIS_WIN_R` | `4u` |  |  | Half size of the matching window: (2 VIS_WIN_R + 1)^2 pixels, px |
| `VIS_LEVELS` | `3u` |  |  | Picture sizes matched: full, half and quarter, count |
| `VIS_ND_MAX` | `18u` |  |  | Most disparities searched at one size, count |
| `VIS_QW` | `120u` |  |  | Width of the quarter-size pictures (VIS_HW / 2), px |
| `VIS_QH` | `67u` |  |  | Height of the quarter-size pictures (VIS_HH / 2), px |
| `VIS_QPIX` | `(VIS_QW * VIS_QH)` | `8040` |  | Pixels of a quarter-size picture, count |
| `VIS_SUB` | `16` |  |  | Sub-pixel steps of a disparity: disparities are kept in 1/16 px, 1/px |
| `VIS_SUB_HALF` | `8` |  |  | Half a pixel in sub-pixel steps: the largest correction of the fit, 1/px |
| `VIS_COST_INF` | `0x7FFF` | `32767` |  | Window cost of a disparity not searched |
| `VIS_TEX_MIN` | `324` |  |  | Smallest texture of a window (sum of absolute prefiltered values) for a match, DN |
| `VIS_HZ_K` | `2` |  |  | Weight of the horizontal gradient in the edge-direction picture: a pixel counts \|vertical Sobel\| - VIS_HZ_K x \|horizontal Sobel\| |
| `VIS_HZ_MAX` | `0` |  |  | Largest sum of the edge-direction picture over a window for a match, DN |
| `VIS_SNR_NUM` | `3` |  |  | Numerator of the noise check: a match needs VIS_SNR_DEN x texture at least VIS_SNR_NUM x best cost |
| `VIS_SNR_DEN` | `2` |  |  | Denominator of the noise check |
| `VIS_UNIQ_NUM` | `18` |  |  | Numerator of the uniqueness check: the second best cost (more than a pixel away) must be above VIS_UNIQ_NUM / VIS_UNIQ_DEN x the best |
| `VIS_UNIQ_DEN` | `10` |  |  | Denominator of the uniqueness check |
| `VIS_LR_MAX` | `1` |  |  | Largest difference between the left and the right picture's best match (left-right check), px |
| `VIS_DISP_NONE` | `(-1)` |  |  | Disparity of a pixel without a match |
| `VIS_UW` | `640u` |  |  | Level columns of the table: directions across the field of view, VIS_F_PX to a unit of tangent, count |
| `VIS_UC` | `319.5f` |  |  | Level column of the straight-ahead direction |
| `VIS_BINS` | `72u` |  |  | Disparity bins of each level column, count |
| `VIS_BIN_SEGS` | `3u` |  |  | Stretches of the disparity bins, each with its own bin width, count |
| `VIS_BIN_START` | `{ 0, 128, 384 }` |  |  | First level disparity of each stretch, 1/VIS_SUB px, 1/px |
| `VIS_BIN_SHIFT` | `{ 2u, 4u, 5u }` |  | bits | Shift of the disparity (1/VIS_SUB px) to its bin in each stretch: bin widths 1/4, 1 and 2 px |
| `VIS_BIN_FIRST` | `{ 0, 32, 48 }` |  |  | First bin of each stretch, count |
| `VIS_BIN_SIGMA` | `{ 0.12f, 0.25f, 0.5f }` |  |  | Disparity sigma of a sighting in each stretch, px |
| `VIS_CF_MIN` | `0.3f` |  |  | Smallest level forward part of a pixel's ray for the table |
| `VIS_D_MIN16` | `19` |  |  | Smallest level disparity of a sighting, 1/VIS_SUB px, 1/px |
| `VIS_GND_BASE_M` | `3.0f` |  | m | Height above the ground under which a pixel is ground, at the aircraft |
| `VIS_GND_SLOPE` | `0.03f` |  |  | Increase of that height with distance (3 %) |
| `VIS_GND_DERR_PX` | `0.35f` |  |  | Disparity error taken into that height: the height error of 0.35 px at the pixel's distance, px |
| `VIS_FLOAT_BASE_M` | `10.0f` |  | m | Height of a sighting's bottom above the ground and above the line of sight of the picture's lower border in its direction beyond which it is refused as floating (fixed part) |
| `VIS_FLOAT_REL` | `0.03f` |  |  | The same, part growing with the sighting's forward distance |
| `VIS_UP_MAX_M` | `60.0f` |  | m | Highest point above the aircraft counted |
| `VIS_Z_MIN_M` | `8.0f` |  | m | Nearest forward distance counted (and faded) |
| `VIS_SLOPE_ONE` | `8192.0f` |  |  | Units of a slope (up over forward) code in the table, 1/- |
| `VIS_ROW_NONE` | `0xFFFFu` | `65535` |  | First row of a cell without pixels |
| `VIS_CELL_COUNT_MAX` | `2000u` |  |  | Largest pixel count of a cell of the table, count |
| `VIS_CELL_MIN` | `6u` |  |  | Smallest number of pixels of a sighting (a run of bins with those next to it), count |
| `VIS_RES_BINS` | `32u` |  |  | Bins of the ground residual histogram (measured less predicted ground disparity), count |
| `VIS_RES_LSB_PX` | `0.25f` |  |  | Width of a residual bin, px |
| `VIS_RES_SPAN_PX` | `4.0f` |  |  | Residual of the first bin (less than 0): the histogram spans -4 to +4 px, px |
| `VIS_RES_DG_MIN` | `1.5f` |  |  | Smallest predicted ground disparity whose pixels go into the residual histogram, px |
| `VIS_HITS_MAX` | `4u` |  |  | Most sightings taken from one level column, nearest first, count |
| `VIS_GEO_CODE_RAD` | `1.46291808e-9f` |  | rad | Angle of one position code (pi / 2^31) |
| `VIS_GEO_B` | `6356752.3f` |  | m | Polar semi-minor axis term of the WGS-84 meridian radius: radius of curvature numerator a (1 - e^2) |
| `VIS_GEO_E2` | `0.00669437999f` |  |  | First eccentricity squared of WGS-84 |
| `VIS_GEO_COS_MIN` | `0.01f` |  |  | Smallest cosine of the latitude used for the east scale |
| `VIS_GEO_CODE_LIMIT` | `2.0e9f` |  |  | Largest step of position codes added at once, count |
| `VIS_PI` | `3.14159265f` |  | rad | Pi |
| `VIS_TWO_PI` | `6.28318531f` |  | rad | Two pi: one turn |
| `VIS_DEG_PER_RAD` | `57.2957795f` |  | deg | Degrees of one radian |
| `VIS_BIG` | `1.0e9f` |  | m | Start value of the extents of a group of cells (larger than any map) |
| `VIS_PERCENT` | `100u` |  | % | Percent of a whole |
| `VIS_US_PER_MS` | `1000u` |  | us | Microseconds of a millisecond |
| `VIS_US_PER_S` | `1.0e6f` |  | us | Microseconds of a second |
| `VIS_MAP_N` | `512u` |  |  | Cells of the map along north and along east, count |
| `VIS_MAP_SHIFT` | `9u` |  | bits | Shift of a row number to a cell index (log2 VIS_MAP_N) |
| `VIS_MAP_MASK` | `511u` |  |  | Mask of a ring cell number (VIS_MAP_N - 1) |
| `VIS_MAP_HALF` | `256u` |  |  | Cells from the aircraft to the window's edge (VIS_MAP_N / 2), count |
| `VIS_MAP_CELLS` | `(VIS_MAP_N * VIS_MAP_N)` | `262144` |  | Cells of the map, count |
| `VIS_MAP_CELL_M` | `4.0f` |  | m | Side of a map cell |
| `VIS_MAP_CLEAR_ROWS` | `64u` |  |  | Rows emptied in one release after a reset, count |
| `VIS_MAP_JUMP` | `64` |  |  | Move of the aircraft between two pictures, in cells, above which the map is reset, count |
| `VIS_MAP_JOIN` | `2u` |  |  | Cells within which two confirmed cells are one obstacle, count |
| `VIS_EV_HIT` | `40u` |  |  | Evidence a cell gains when a sighting's line passes it, count |
| `VIS_EV_MAX` | `240u` |  |  | Largest evidence of a cell, count |
| `VIS_EV_CONF` | `120u` |  |  | Evidence of a confirmed cell, count |
| `VIS_EV_KEEP` | `60u` |  |  | Evidence that keeps a cell confirmed when it was in an obstacle at the last extraction, count |
| `VIS_EV_FADE` | `10u` |  |  | Evidence lost per picture by a cell in view in a column without sighting, nearer than VIS_FREE_RANGE_M, count |
| `VIS_BAND_MAX_M` | `40.0f` |  | m | Largest half length of the band of cells a sighting marks along its line |
| `VIS_BAND_STEP_M` | `2.0f` |  | m | Step along a sighting's line |
| `VIS_ALT_LSB_M` | `0.25f` |  | m | Unit of a cell's top |
| `VIS_TOP_PULL` | `4` |  |  | Fraction of the way a cell's top moves to a new sighting's (1/VIS_TOP_PULL), count |
| `VIS_FREE_RANGE_M` | `300.0f` |  | m | Distance up to which a column without sighting clears what it shows |
| `VIS_EV_CLEAR` | `40u` |  |  | Evidence lost per picture by a cell nearer than the column's nearest sighting (seen through), count |
| `VIS_EV_SLOW` | `8u` |  |  | Evidence lost per picture by a cell hidden behind a sighting or beyond VIS_FREE_RANGE_M, count |
| `VIS_FADE_K` | `1.0f` |  |  | Sigmas of the nearest sighting within which a cell is neither seen through nor hidden |
| `VIS_FADE_MARGIN_M` | `4.0f` |  | m | Margin added to that band |
| `VIS_LABELS_MAX` | `512u` |  |  | Most group labels of one extraction, count |
| `VIS_OBJ_MAX` | `8u` |  |  | Most obstacles taken out of the map (the nearest), count |
| `VIS_BOX_ANGLES` | `12u` |  |  | Box directions tried for each group: every 15 deg, count |
| `VIS_CELLS_MAX` | `65535u` |  |  | Largest cell count of an obstacle as kept, count |
| `VIS_ID_MAX` | `255u` |  |  | Largest obstacle identity, count |
| `VIS_ID_GATE_M` | `12.0f` |  | m | Distance beyond the larger half length within which an obstacle keeps the identity of one of the picture before |
| `VIS_OPEN_ROWS` | `24u` |  |  | Picture rows from the top in which a sighting's top counts as not seen, count |
| `VIS_AGE_MAX` | `255u` |  |  | Largest age of an obstacle (pictures), count |
| `VIS_SAMPLE_STEP` | `7u` |  |  | Step of the pixels sampled for the picture checks, px |
| `VIS_SIG_MUL` | `31u` |  |  | Multiplier of the signature of the sampled pixels |
| `VIS_FLAT_DN` | `3.0f` |  |  | Smallest spread (standard deviation) of the sampled grey levels of a picture with contrast, DN |
| `VIS_AL_NX` | `8u` |  |  | Alignment patches across the picture, count |
| `VIS_AL_NY` | `3u` |  |  | Alignment patches down the picture, count |
| `VIS_AL_PATCHES` | `(VIS_AL_NX * VIS_AL_NY)` | `24` |  | Alignment patches of a picture pair, count |
| `VIS_AL_X0` | `48u` |  |  | Column of the first alignment patch's centre, px |
| `VIS_AL_XSTEP` | `52u` |  |  | Columns between alignment patches, px |
| `VIS_AL_Y0` | `50u` |  |  | Row of the first alignment patch's centre, px |
| `VIS_AL_YSTEP` | `80u` |  |  | Rows between alignment patches, px |
| `VIS_AL_R` | `4u` |  |  | Half size of an alignment patch: 9 x 9 pixels, px |
| `VIS_AL_DX` | `32u` |  |  | Largest disparity searched for an alignment patch, px |
| `VIS_AL_DY` | `6u` |  |  | Rows searched up and down for an alignment patch, px |
| `VIS_AL_TOL` | `1` |  |  | Row offset of a patch's best match taken as aligned, px |
| `VIS_AL_TEX_MIN` | `400u` |  |  | Smallest sum of absolute differences of neighbouring pixels down the columns of a patch for it to be tested, DN |
| `VIS_AL_GAIN_NUM` | `7u` |  |  | Numerator of the alignment margin: an offset patch's best cost is below VIS_AL_GAIN_NUM / VIS_AL_GAIN_DEN of the best in its own row |
| `VIS_AL_GAIN_DEN` | `10u` |  |  | Denominator of the alignment margin |
| `VIS_AL_MIN_TESTED` | `6u` |  |  | Fewest tested patches for an alignment verdict, count |
| `VIS_Q_RECT` | `30u` |  |  | Rows of both pictures rectified in one release, count |
| `VIS_Q_PRE` | `68u` |  |  | Rows of both pictures prefiltered, or of disparities placed in the table, in one release, count |
| `VIS_Q_ALIGN` | `4u` |  |  | Alignment patches checked in one release, count |
| `VIS_Q_MATCH` | `{ 6u, 6u, 17u }` |  |  | Rows matched in one release at the full, half and quarter size, count |
| `VIS_Q_SIGHT` | `160u` |  |  | Level columns of sightings added to the map in one release, count |
| `VIS_Q_MAP` | `128u` |  |  | Map rows of a map stage in one release, count |
| `VIS_LV_ND` | `{ 8u, 14u, 18u }` |  |  | Disparities searched at the full, half and quarter size, count |
| `VIS_LV_DMIN` | `{ 0, 6, 24 }` |  |  | Smallest full-size disparity for which a match of the full, half and quarter size is kept, px |
| `VIS_P0_TICKS` | `0x01FFu` | `511` |  | Tick window of partition SENSE: ticks 0 to 8 of every minor frame |
| `VIS_P1_TICKS` | `0x0200u` | `512` |  | Tick window of partition REPORT: tick 9 of every minor frame |
| `VIS_TICK_INPUT` | `0u` |  |  | Tick of the input process, tick |
| `VIS_TICK_STEP_FIRST` | `1u` |  |  | Tick of the first step process; the others follow one tick each, tick |
| `VIS_STEPS` | `8u` |  |  | Step processes (one release of pipeline work each, every minor frame), count |
| `VIS_TICK_REPORT` | `9u` |  |  | Tick of the report process, tick |
| `VIS_BUDGET_INPUT_US` | `200u` |  | us | Execution budget of the input process |
| `VIS_BUDGET_STEP_US` | `500u` |  | us | Execution budget of a step process |
| `VIS_BUDGET_REPORT_US` | `200u` |  | us | Execution budget of the report process |
| `VIS_STACK_BYTES` | `8192u` |  | bytes | Stack budget of each process |
| `VIS_REFRESH_SENSE_US` | `12500u` |  | us | Refresh period of the port SENSE to REPORT |
| `VIS_HM_SEQUENCE_RESET` | `2u` |  |  | Missed critical releases before the module is reset, count |
| `VIS_HM_APPLICATION_RESTART` | `3u` |  |  | Application errors before a partition is restarted, count |
| `VIS_MODULE_ID` | `3u` |  |  | Module identity in the vision computer's fault records |
| `VIS_NAV_RING` | `64u` |  |  | Readings of the navigation history, count |
| `VIS_NAV_GAP_US` | `12500u` |  | us | Time after the newest reading within which an exposure takes it as it is |
| `VIS_NAV_CARRY_MAX_US` | `500000u` |  | us | Longest time a source's position is carried forward with its velocity |
| `VIS_NAV_ATT_TOL_RAD` | `0.0349f` |  | rad | Largest difference of the two sources' roll or pitch (2 deg) |
| `VIS_NAV_HDG_TOL_RAD` | `0.0524f` |  | rad | Largest difference of the two sources' headings (3 deg) |
| `VIS_NAV_POS_TOL_M` | `30.0f` |  | m | Largest distance between the two sources' positions |
| `VIS_NAV_HGT_TOL_M` | `10.0f` |  | m | Smallest tolerance of the two sources' heights |
| `VIS_NAV_HGT_TOL_REL` | `0.1f` |  |  | Tolerance of the heights as a share of the larger one |
| `VIS_CAM_TIMEOUT_US` | `300000u` |  | us | Time without a new picture after which a camera is lost |
| `VIS_CHK_BAD_N` | `2u` |  |  | Bad results in a row that make a camera or the alignment check bad, count |
| `VIS_CHK_GOOD_N` | `3u` |  |  | Good results in a row that make it good again, count |
| `VIS_ALIGN_DETAIL_SCALE` | `256u` |  |  | Scale of the offset patches in the detail of VIS_FLT_ALIGN |
| `VIS_CALIB_REJECTED` | `2u` |  |  | Detail of VIS_FLT_CALIB when the calibrations were read but refused |
| `VIS_PACE_MAX_US` | `400000u` |  | us | Oldest exposure of an obstacle list taken as recent |
| `VIS_RPT_RANGE_MAX_M` | `400.0f` |  | m | Farthest range (to the obstacle's near side) at which an obstacle is reported |
| `VIS_RPT_AGE_MIN` | `3u` |  |  | Pictures in a row an obstacle must have kept its identity before it is reported, count |
| `VIS_Q_LGND` | `54u` |  |  | Columns of the lidar's scan whose ground and obstacle echoes are found in one release, count |
| `VIS_Q_LSIGHT` | `54u` |  |  | Columns of the lidar's scan whose kept echoes are added to the map in one release, count |
| `VIS_LID_STEP_MIN` | `0.0017f` |  | rad | Smallest beam step a lidar calibration may give |
| `VIS_LID_STEP_MAX` | `0.0087f` |  | rad | Largest beam step a lidar calibration may give |
| `VIS_LID_WINDOW_M` | `1.0f` |  | m | Echoes nearer than this are the lidar's own window (dirt, ice, water), not the world |
| `VIS_LID_DUAL_M` | `1.0f` |  | m | A beam's first echo is taken as an echo of its own only when it is at least this much nearer than the last |
| `VIS_LID_GND_FIRST` | `0.15f` |  |  | Largest slope from the ground under the aircraft to the first ground echo of a column |
| `VIS_LID_SLOPE` | `0.7f` |  |  | Largest slope between a ground echo and the next one up the column |
| `VIS_LID_GND_TOL_M` | `1.0f` |  | m | Height tolerance of a ground echo against the slope rules |
| `VIS_LID_OBST_BASE_M` | `2.0f` |  | m | An echo that is not ground is an obstacle echo when it stands more than this above the column's ground ... |
| `VIS_LID_OBST_REL` | `0.03f` |  |  | ... plus this part of its range |
| `VIS_LID_NB_BASE_M` | `2.0f` |  | m | A neighbour agrees with an obstacle echo when it has an obstacle echo this near in range ... |
| `VIS_LID_NB_REL` | `0.01f` |  |  | ... plus this part of the range |
| `VIS_LID_NB_NEAR_M` | `60.0f` |  | m | Range below which an obstacle echo needs VIS_LID_NB_NEAR_N agreeing neighbours (beyond, VIS_LID_NB_FAR_N) |
| `VIS_LID_NB_NEAR_N` | `2u` |  |  | Agreeing neighbours an obstacle echo nearer than VIS_LID_NB_NEAR_M needs, count |
| `VIS_LID_NB_FAR_N` | `1u` |  |  | Agreeing neighbours a farther obstacle echo needs, count |
| `VIS_LID_RAIN_M` | `50.0f` |  | m | Obstacle echoes nearer than this that are left out are counted as rain |
| `VIS_LID_SIGMA_M` | `1.0f` |  | m | Sigma of a lidar sighting's distance for the map and its fading |
| `VIS_LID_SIG_MUL` | `31u` |  |  | Multiplier of the scan signature (frozen-scan check) |
| `VIS_LID_TIMEOUT_US` | `300000u` |  | us | Time without a new scan after which the lidar is lost |
| `VIS_LID_ECHO_MIN` | `64u` |  |  | Beams with an echo a scan needs before it can be called frozen, count |
| `VIS_LID_SAT_SHARE` | `0.8f` |  |  | Share of the echoes saturated above which the scan is bloomed |
| `VIS_LID_BLIND_SHARE` | `0.5f` |  |  | Share of the beams with the window's echo first above which the lidar is blind |
| `VIS_REACH_WIRE_DIA_M` | `0.025f` |  | m | Diameter of the reference wire whose reach is the lidar's measure of the weather |
| `VIS_REACH_WIRE_RHO` | `0.4f` |  |  | Reflectance of the reference wire at 1.55 um |
| `VIS_REACH_ITER` | `20u` |  |  | Halvings of the search for the reach, count |
| `VIS_REACH_SHORT_M` | `200.0f` |  | m | Reach of the reference wire below which the lidar does not see far enough (LIDAR not reported) |
| `VIS_REACH_OK_M` | `250.0f` |  | m | Reach at or above which the lidar sees far enough again |
| `VIS_REACH_SHORT_US` | `1000000u` |  | us | Time the reach must stay short before the lidar is taken as not seeing far enough |
| `VIS_REACH_OK_US` | `3000000u` |  | us | Time the reach must stay long enough before the lidar is taken as seeing far enough again |
| `VIS_LIGHT_LOW_EG` | `120.0f` |  | ms | Exposure times gain at or above which the light is low for the cameras |
| `VIS_LIGHT_DAY_EG` | `64.0f` |  | ms | Exposure times gain at or below which the light is good again |
| `VIS_LIGHT_LOW_US` | `1000000u` |  | us | Time the light must stay low before the cameras are left out (when the lidar is used) |
| `VIS_LIGHT_DAY_US` | `3000000u` |  | us | Time the light must stay good before the cameras are used again |
| `VIS_SYNC_WAIT_US` | `30000u` |  | us | Time a picture pair (or a scan) waits for the scan (or pair) of its frame sync |
| `VIS_LID_GND_RUN_M` | `0.2f` |  | m | An echo is also ground when the next beam up its column hits at least this much farther away, rising no steeper than VIS_LID_SLOPE: the surface goes away from the lidar |
| `VIS_LID_RUN_GAP` | `3u` |  |  | Beams without an echo the ground run rule looks past, up a column, for the next echo, from an echo at least VIS_LID_RAIN_M away |
| `VIS_LID_SHADOW_HALF_M` | `30.0f` |  | m | Half the depth behind a kept lidar echo taken as occupied until it is seen: each echo marks the map from VIS_LID_SIGMA_M before it to twice this plus VIS_LID_SIGMA_M behind it |

#### `apps/vision/src/vis_app.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `AZOS_FILE_ID` | `AZOS_FILE_VIS_APP` |  |  |  |
| `NAV_ALL` | `((azos_u8)((azos_u32)HAL_VIS_NAV_ATT \| (azos_u32)HAL_VIS_NAV_POS \| (azos_u32)HAL_VIS_NAV_HGT))` |  |  | The three validity bits a navigation source needs |
| `ST_SENSE` | `((azos_u8)((azos_u32)HAL_VIS_ST_CAM_L \| (azos_u32)HAL_VIS_ST_CAM_R \| (azos_u32)HAL_VIS_ST_ALIGN \| (azos_u32)HAL_VIS_ST_NAV \| (azos_u32)HAL_VIS_ST_LIDAR))` |  |  | Status bits the sensing partition sets |
| `ST_BASE` | `((azos_u8)((azos_u32)HAL_VIS_ST_NAV \| (azos_u32)HAL_VIS_ST_PACE))` |  |  | Status bits that make a report valid with either sensor |
| `ST_CAMS` | `((azos_u8)((azos_u32)HAL_VIS_ST_CAM_L \| (azos_u32)HAL_VIS_ST_CAM_R \| (azos_u32)HAL_VIS_ST_ALIGN))` |  |  | Status bits of the cameras that together make them usable |
| `ALL_MINORS` | `((azos_u16)((1u << AZOS_MINORS_PER_MAJOR) - 1u))` |  |  | Every minor frame |
| `MAJOR` | `0x0001u` | `1` |  | First minor frame of the major frame only (40 Hz) |
| `VIS_KBIT(name, code, sev, text)` | `AZOS_STATIC_ASSERT((code) < AZOS_U32_BITS, name##_has_a_bit);` |  |  | Every fault code has a bit in the application's fault state |
| `VIS_KDEF(name, code, sev, text)` | `{ VIS_FAULT_KCODE(code), (azos_u8)(sev), #name, (text) },` |  |  | The catalogue in the form AZOS takes as an application catalogue |
| `VIS_KCOUNT` | `(sizeof(k_catalogue) / sizeof(k_catalogue[0]))` |  |  |  |
| `VIS_FAULT_IF(os, state, code, detail, active)` | `fault_edge((os), (state), (code), (azos_s32)(detail), (active), AZOS_SITE)` |  |  | The monitor of a fault ran here: recorded when it is detected after it was last not detected |

#### `hal/include/hal.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `HAL_MCE_BIT_CMD_TIMEOUT` | `(1u << HAL_MCE_BITNO_CMD_TIMEOUT)` |  |  | Engaged with no fresh, intact command for 25 ms |
| `HAL_MCE_BIT_CMD_INVALID` | `(1u << HAL_MCE_BITNO_CMD_INVALID)` |  |  | Consecutive commands failing the check word or range |
| `HAL_MCE_BIT_LVDT` | `(1u << HAL_MCE_BITNO_LVDT)` |  |  | Ram LVDT sum (demodulation) check failed |
| `HAL_MCE_BIT_COIL_OPEN` | `(1u << HAL_MCE_BITNO_COIL_OPEN)` |  |  | Coil or winding open: the current does not follow its demand |
| `HAL_MCE_BIT_COIL_SHORT` | `(1u << HAL_MCE_BITNO_COIL_SHORT)` |  |  | Coil or winding short: resistance estimate too low |
| `HAL_MCE_BIT_PWR_STAGE` | `(1u << HAL_MCE_BITNO_PWR_STAGE)` |  |  | Power stage output disagrees with demand, or over-current |
| `HAL_MCE_BIT_ISENSE` | `(1u << HAL_MCE_BITNO_ISENSE)` |  |  | Control and monitor current sensors disagree |
| `HAL_MCE_BIT_OVERTEMP` | `(1u << HAL_MCE_BITNO_OVERTEMP)` |  |  | Coil or electronics above its limit: shut down |
| `HAL_MCE_BIT_TEMP_WARN` | `(1u << HAL_MCE_BITNO_TEMP_WARN)` |  |  | Coil or electronics temperature high (warning) |
| `HAL_MCE_BIT_UNDERVOLT` | `(1u << HAL_MCE_BITNO_UNDERVOLT)` |  |  | Supply below its minimum: power stage inhibited |
| `HAL_MCE_BIT_JAM` | `(1u << HAL_MCE_BITNO_JAM)` |  |  | Ram does not move with every engaged channel saturated the same way |
| `HAL_MCE_BIT_SEC_SLIDE` | `(1u << HAL_MCE_BITNO_SEC_SLIDE)` |  |  | Secondary slide displaced: primary spool jammed (DDV) |
| `HAL_MCE_BIT_PBIT` | `(1u << HAL_MCE_BITNO_PBIT)` |  |  | The self-test failed (with the failing monitor's bit) |
| `HAL_MCE_BIT_FAILING` | `(HAL_MCE_BIT_CMD_TIMEOUT \| HAL_MCE_BIT_CMD_INVALID \| HAL_MCE_BIT_LVDT \| HAL_MCE_BIT_COIL_OPEN \| HAL_MCE_BIT_COIL_SHORT \| HAL_MCE_BIT_PWR_STAGE \| HAL_MCE_BIT_ISENSE \| HAL_MCE_BIT_OVERTEMP \| HAL_MCE_BIT_PBIT)` |  |  | Bits that put the channel in HAL_MCE_ST_FAILED (the others are reported only) |
| `HAL_MCE_DISC_BYPASS1` | `1u` |  |  | Bypass valve of ram half 1 (hydraulic system 1) open |
| `HAL_MCE_DISC_BYPASS2` | `(HAL_MCE_DISC_BYPASS1 << 1u)` | `2` |  | Bypass valve of ram half 2 (hydraulic system 2) open |
| `HAL_MCE_DISC_ENGAGE_IN` | `(HAL_MCE_DISC_BYPASS2 << 1u)` | `4` |  | The lane's engage discrete is seen closed |
| `HAL_MCE_DISC_EMA` | `(HAL_MCE_DISC_ENGAGE_IN << 1u)` | `8` |  | Electromechanical actuator (no hydraulics, no spool) |
| `HAL_MCE_DISC_BACKUP` | `(HAL_MCE_DISC_EMA << 1u)` | `16` |  | Backup mode: the channel follows the backup control unit, not its lane |
| `HAL_MCE_DISC_BK_LINK` | `(HAL_MCE_DISC_BACKUP << 1u)` | `32` |  | Backup available: the channel receives valid command frames from the backup control unit, which reports no fault and does not claim the actuator from a driving lane |
| `HAL_MCE_DISC_MON_OK` | `(HAL_MCE_DISC_BK_LINK << 1u)` | `64` |  | The lane's monitor is heard, is able to check and hears this channel's read-back |
| `HAL_MCE_DISC_MON_TRIP` | `(HAL_MCE_DISC_MON_OK << 1u)` | `128` |  | The lane's monitor reports that it has tripped (its relay is open) |

#### `hal/include/hal_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `HAL_LANES` | `3u` |  |  | Number of lanes of the flight control computer, count |
| `HAL_ACTS` | `4u` |  |  | Number of flight-control servo actuators (HAL_ACT_\*), count |
| `HAL_ENGINES` | `2u` |  |  | Number of engines, count |
| `HAL_ECU_CHANNELS` | `2u` |  |  | Channels of each engine control unit (A, B), count |
| `HAL_HYD` | `2u` |  |  | Number of hydraulic systems, count |
| `HAL_FUEL_TANKS` | `3u` |  |  | Number of fuel tanks: the main tank and one supply tank per engine (HAL_TANK_\*), count |
| `HAL_NVM_SIZE` | `8192u` |  | bytes | Bytes of non-volatile memory available to the application |
| `HAL_CCDL_MAX` | `256u` |  | bytes | Largest cross-channel data link message |
| `HAL_CCDL_CHANNELS` | `3u` |  |  | Number of cross-channel data link channels, count |
| `HAL_BUS_MAX` | `1024u` |  | bytes | Largest data-bus (telemetry) message |
| `HAL_MAINT_MAX` | `96u` |  | bytes | Largest maintenance-port message (text line, terminating NUL included) |
| `HAL_ROUTE_MAX` | `16u` |  |  | Largest number of waypoints in a flight-management route, count |
| `HAL_ROUTE_MSA_NONE` | `AZOS_S32_MIN` | `-2147483648` |  | Minimum safe altitude of a waypoint's leg when the loader declares none (hal_wpt_t::msa_cm), cm |
| `HAL_OBST_MAX` | `32u` |  |  | Largest number of obstacles in an obstacle list from the mission data loader, count |
| `HAL_WORD_PAD_BYTES` | `3u` |  | bytes | Padding after a single byte that ends a 32-bit word (hal_wpt_t, hal_route_t, hal_obstacles_t) |
| `HAL_OBST_PAD_BYTES` | `2u` |  | bytes | Padding after the two bytes (kind, group) that start an obstacle (hal_obst_t) |

#### `hal/include/hal_vision_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `HAL_VIS_EYES` | `2u` |  |  | Cameras of the pair, count |
| `HAL_VIS_AXES` | `3u` |  |  | Components of a vector in space, count |
| `HAL_VIS_NAV_SOURCES` | `2u` |  |  | Navigation sources the vision computer receives, count |
| `HAL_VIS_W` | `480u` |  |  | Width of a camera picture, px |
| `HAL_VIS_H` | `270u` |  |  | Height of a camera picture, px |
| `HAL_VIS_LID_COLS` | `160u` |  |  | Beams across a lidar scan (columns), count |
| `HAL_VIS_LID_ROWS` | `96u` |  |  | Beams down a lidar scan (rows), count |
| `HAL_VIS_LID_BEAMS` | `(HAL_VIS_LID_COLS * HAL_VIS_LID_ROWS)` | `15360` |  | Beams of a lidar scan, count |
| `HAL_VIS_LID_LSB_M` | `0.05f` |  | m | Range of one count of an echo's range word (a 16-bit word spans 3276 m) |
| `HAL_VIS_LID_AMP_PER_DB` | `4.0f` |  |  | Strength code of an echo per dB above the detection threshold, 1/dB |
| `HAL_VIS_LID_AMP_SAT` | `255u` |  |  | Strength code of a saturated echo, code |
| `HAL_VIS_OBST_MAX` | `8u` |  |  | Obstacles in one report, count |
| `HAL_VIS_RPT_VERSION` | `2u` |  |  | Layout version of the report (2: status bit 7 is the obstacle lidar's, HAL_VIS_ST_LIDAR; a version-1 report is refused) |
| `HAL_VIS_RPT_HDR_BYTES` | `17u` |  | bytes | Serialised header: version, message counter, frame counter, exposure, age, status, count |
| `HAL_VIS_RPT_REC_BYTES` | `28u` |  | bytes | Serialised obstacle: identity, confidence, flags, age, latitude, longitude, half length, half width, heading, top |
| `HAL_VIS_RPT_CRC_BYTES` | `4u` |  | bytes | Serialised CRC-32 |
| `HAL_VIS_RPT_N_BYTE` | `16u` |  | bytes | Offset of the obstacle count in the serialised header |
| `HAL_VIS_RPT_MAX_BYTES` | `(HAL_VIS_RPT_HDR_BYTES + (HAL_VIS_OBST_MAX * HAL_VIS_RPT_REC_BYTES) + HAL_VIS_RPT_CRC_BYTES)` | `245` | bytes | Longest serialised report (245 bytes) |
| `HAL_VIS_LAT_MAX` | `1073741824` |  |  | Latitude code of the poles (90 deg = 2^30 codes of pi / 2^31 rad) |
| `HAL_VIS_SIZE_MAX` | `1500.0f` |  | m | Largest half length or half width of a sensed obstacle |
| `HAL_VIS_HDG_MAX` | `180.0f` |  | deg | Heading of the length axis: from 0 to below this (a box is the same turned by 180 deg) |
| `HAL_VIS_TOP_MIN` | `(-1000.0f)` |  | m | Lowest top of a sensed obstacle above mean sea level |
| `HAL_VIS_TOP_MAX` | `10000.0f` |  | m | Highest top of a sensed obstacle above mean sea level |
| `HAL_VIS_CONF_MAX` | `100u` |  | % | Largest confidence |
| `HAL_VIS_LINK_ADDR` | `0xB0u` | `176` |  | HDLC address of the vision computer's frames |
| `HAL_VIS_LINK_CH` | `0u` |  |  | HDLC channel of the report |
| `HAL_VIS_LINK_BPS` | `1000000u` |  |  | Bit rate of the vision computer's RS-422 link to each lane, bit/s |

#### `kernel/include/azos/azos.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `AZOS_VERSION` | `"1.1.0"` |  |  | AZOS version string |
| `AZOS_NO_PARTITION` | `AZOS_U8_MAX` | `255` |  | Partition identifier used when no partition is running |
| `AZOS_PROC_BIT(i)` | `((azos_u64)1u << (i))` |  |  | Bit of schedule-table entry i in a schedule's process set |
| `AZOS_CBIT_MASK_RAM` | `(1u << AZOS_CBIT_RAM)` |  |  | CBIT selection bits (azos_config_t.cbit): bit n selects test n |
| `AZOS_CBIT_MASK_CODE` | `(1u << AZOS_CBIT_CODE)` |  |  | CBIT selection bits (azos_config_t.cbit): bit n selects test n |
| `AZOS_CBIT_MASK_CONFIG` | `(1u << AZOS_CBIT_CONFIG)` |  |  | CBIT selection bits (azos_config_t.cbit): bit n selects test n |
| `AZOS_CBIT_MASK_CPU` | `(1u << AZOS_CBIT_CPU)` |  |  | CBIT selection bits (azos_config_t.cbit): bit n selects test n |
| `AZOS_CBIT_MASK_TIMER` | `(1u << AZOS_CBIT_TIMER)` |  |  | CBIT selection bits (azos_config_t.cbit): bit n selects test n |
| `AZOS_CBIT_MASK_WDG` | `(1u << AZOS_CBIT_WDG)` |  |  | CBIT selection bits (azos_config_t.cbit): bit n selects test n |
| `AZOS_CBIT_MASK_STACK` | `(1u << AZOS_CBIT_STACK)` |  |  | CBIT selection bits (azos_config_t.cbit): bit n selects test n |
| `AZOS_CBIT_MASK_TRAP` | `(1u << AZOS_CBIT_TRAP)` |  |  | CBIT selection bits (azos_config_t.cbit): bit n selects test n |
| `AZOS_CBIT_MASK_ALL` | `((1u << AZOS_CBIT_COUNT) - 1u)` |  |  | CBIT selection bits (azos_config_t.cbit): bit n selects test n |
| `AZOS_SITE` | `(&(const azos_site_t){ (azos_u16)AZOS_FILE_ID, (azos_u16)__LINE__, __func__ })` |  |  | Site of the call, for the fault log: this file's ID (each file defines AZOS_FILE_ID once, see azos_files.h), the line and the function name. Deviation D7 of the coding standard |
| `AZOS_FAULT(os, code, detail)` | `azos_fault_raise((os), (code), (detail), AZOS_SITE)` |  |  | Record a fault detected here, attributed to the running partition and process |
| `AZOS_HM_REPORT(os, error, detail)` | `azos_hm_report_at((os), (error), (detail), AZOS_SITE)` |  |  | Report an error to the health monitor from here (azos_hm_report with the call site) |

#### `kernel/include/azos/azos_cbit_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `AZOS_CBIT_RAM_AREA_SHIFT` | `24u` |  | bits | Position of the RAM area index in the detail of an AZOS_FLT_CBIT_RAM record |
| `AZOS_CBIT_RAM_OFFSET_MASK` | `0x00FFFFFFu` | `16777215` |  | Bits of the byte offset in the detail of an AZOS_FLT_CBIT_RAM record |
| `AZOS_CBIT_WDG_MIN_SERVICES` | `2u` |  |  | Watchdog services seen before the service interval is checked, count |
| `AZOS_CBIT_STACK_GUARDS` | `2u` |  |  | Guard words of the AZOS instance counted in the stack test coverage, count |
| `AZOS_KAT_X` | `0x12345678u` | `305419896` |  | First 32-bit integer operand |
| `AZOS_KAT_Y` | `0x9ABCDEF0u` | `2596069104` |  | Second 32-bit integer operand |
| `AZOS_KAT_CHECKER_A` | `0xAAAAAAAAu` | `2863311530` |  | Checkerboard word of the register check (odd bits set) |
| `AZOS_KAT_CHECKER_B` | `0x55555555u` | `1431655765` |  | Checkerboard word of the register check (even bits set), complement of AZOS_KAT_CHECKER_A |
| `AZOS_KAT_ORDER_WORD` | `0x01020304u` | `16909060` |  | Word whose first byte in memory shows the processor's byte order |
| `AZOS_KAT_ORDER_LSB` | `0x04u` | `4` |  | Least significant byte of AZOS_KAT_ORDER_WORD (first in memory when little-endian) |
| `AZOS_KAT_ORDER_MSB` | `0x01u` | `1` |  | Most significant byte of AZOS_KAT_ORDER_WORD (first in memory when big-endian) |
| `AZOS_KAT_SN` | `(-7)` |  |  | Signed dividend |
| `AZOS_KAT_SD` | `2` |  |  | Signed divisor |
| `AZOS_KAT_QA` | `0x0123456789ABCDEFuLL` | `81985529216486895` |  | First 64-bit operand |
| `AZOS_KAT_QB` | `0xFEDCBA9876543211uLL` | `18364758544493064721` |  | Second 64-bit operand, 2^64 - AZOS_KAT_QA |
| `AZOS_KAT_FA` | `1.5f` |  |  | First binary32 operand |
| `AZOS_KAT_FB` | `2.25f` |  |  | Second binary32 operand |
| `AZOS_KAT_DA` | `10.0` |  |  | First binary64 operand |
| `AZOS_KAT_DB` | `4.0` |  |  | Second binary64 operand |
| `AZOS_KAT_SHIFT_NIBBLE` | `4u` |  | bits | Short shift of check 4 |
| `AZOS_KAT_SHIFT_BYTE` | `8u` |  | bits | Byte shift of check 4 |
| `AZOS_KAT_ROTATE` | `13u` |  | bits | Left rotation of check 5 |
| `AZOS_KAT_SHIFT_WIDE` | `36u` |  | bits | 64-bit right shift across the word boundary of check 10 |
| `AZOS_KAT_SHIFT_MID` | `20u` |  | bits | 64-bit left shift of check 10 |
| `AZOS_KAT_DIV3` | `3u` |  |  | Divisor of checks 8 and 11 |
| `AZOS_KAT_MOD7` | `7u` |  |  | Divisor of the remainder of check 8 |
| `AZOS_KAT_POW2_32` | `0x100000000uLL` | `4294967296` |  | 2^32, divisor of the 64-bit remainder of check 11 |
| `AZOS_KAT_TRUNC_SCALE` | `1.25` |  |  | Factor of the binary64 to integer conversion of check 13 |
| `AZOS_KAT_DENORMAL_SCALE` | `0.5f` |  |  | Factor that takes the smallest normal number into the denormal range (check 14) |
| `AZOS_KAT_DENORMAL_UNSCALE` | `2.0f` |  |  | Inverse of AZOS_KAT_DENORMAL_SCALE: brings the denormal back to the smallest normal |
| `AZOS_KAT_DENORMAL_SCALE64` | `0.5` |  |  | binary64 counterpart of AZOS_KAT_DENORMAL_SCALE |
| `AZOS_KAT_DENORMAL_UNSCALE64` | `2.0` |  |  | binary64 counterpart of AZOS_KAT_DENORMAL_UNSCALE |
| `AZOS_KAT_OVERFLOW_SCALE` | `2.0f` |  |  | Factor that takes AZOS_F32_MAX to infinity (check 15) |
| `AZOS_KAT_X_PLUS_Y` | `0xACF13568u` | `2901489000` |  | AZOS_KAT_X + AZOS_KAT_Y modulo 2^32 |
| `AZOS_KAT_Y_MINUS_X` | `0x88888878u` | `2290649208` |  | AZOS_KAT_Y - AZOS_KAT_X |
| `AZOS_KAT_X_AND_Y` | `0x12345670u` | `305419888` |  | AZOS_KAT_X AND AZOS_KAT_Y |
| `AZOS_KAT_X_OR_Y` | `0x9ABCDEF8u` | `2596069112` |  | AZOS_KAT_X OR AZOS_KAT_Y |
| `AZOS_KAT_X_XOR_Y` | `0x88888888u` | `2290649224` |  | AZOS_KAT_X XOR AZOS_KAT_Y |
| `AZOS_KAT_NOT_X` | `0xEDCBA987u` | `3989547399` |  | NOT AZOS_KAT_X |
| `AZOS_KAT_U32_MSB` | `0x80000000u` | `2147483648` |  | One shifted to bit 31 |
| `AZOS_KAT_X_SHL` | `0x23456780u` | `591751040` |  | AZOS_KAT_X shifted left by AZOS_KAT_SHIFT_NIBBLE |
| `AZOS_KAT_X_SHR` | `0x00123456u` | `1193046` |  | AZOS_KAT_X shifted right by AZOS_KAT_SHIFT_BYTE |
| `AZOS_KAT_X_ROTL` | `0x8ACF0246u` | `2328822342` |  | AZOS_KAT_X rotated left by AZOS_KAT_ROTATE |
| `AZOS_KAT_ONES_SQUARED` | `0xFFFFFFFE00000001uLL` | `18446744065119617025` |  | (2^32 - 1) x (2^32 - 1), the full 64-bit product |
| `AZOS_KAT_X_TIMES_Y` | `0x242D2080u` | `606937216` |  | AZOS_KAT_X x AZOS_KAT_Y modulo 2^32 |
| `AZOS_KAT_ONES_DIV3` | `0x55555555u` | `1431655765` |  | (2^32 - 1) / AZOS_KAT_DIV3 |
| `AZOS_KAT_ONES_MOD7` | `3u` |  |  | (2^32 - 1) modulo AZOS_KAT_MOD7 |
| `AZOS_KAT_SN_DIV_SD` | `(-3)` |  |  | AZOS_KAT_SN / AZOS_KAT_SD, truncated toward zero |
| `AZOS_KAT_SN_MOD_SD` | `(-1)` |  |  | AZOS_KAT_SN % AZOS_KAT_SD (sign of the dividend) |
| `AZOS_KAT_QA_SHR` | `0x123456uLL` | `1193046` |  | AZOS_KAT_QA shifted right by AZOS_KAT_SHIFT_WIDE |
| `AZOS_KAT_QA_SHL` | `0x56789ABCDEF00000uLL` | `6230900220451880960` |  | AZOS_KAT_QA shifted left by AZOS_KAT_SHIFT_MID modulo 2^64 |
| `AZOS_KAT_U64_DIV_ONES` | `0x100000001uLL` | `4294967297` |  | (2^64 - 1) / (2^32 - 1) |
| `AZOS_KAT_QA_LOW` | `0x89ABCDEFuLL` | `2309737967` |  | AZOS_KAT_QA modulo 2^32 |
| `AZOS_KAT_FA_TIMES_FB` | `3.375f` |  |  | AZOS_KAT_FA x AZOS_KAT_FB |
| `AZOS_KAT_FA_PLUS_FB` | `3.75f` |  |  | AZOS_KAT_FA + AZOS_KAT_FB |
| `AZOS_KAT_FB_MINUS_FA` | `0.75f` |  |  | AZOS_KAT_FB - AZOS_KAT_FA |
| `AZOS_KAT_FB_DIV_FA` | `1.5f` |  |  | AZOS_KAT_FB / AZOS_KAT_FA |
| `AZOS_KAT_DA_DIV_DB` | `2.5` |  |  | AZOS_KAT_DA / AZOS_KAT_DB |
| `AZOS_KAT_DA_TIMES_DB` | `40.0` |  |  | AZOS_KAT_DA x AZOS_KAT_DB |
| `AZOS_KAT_DA_MINUS_DB` | `6.0` |  |  | AZOS_KAT_DA - AZOS_KAT_DB |
| `AZOS_KAT_TRUNC_RESULT` | `12` |  |  | AZOS_KAT_DA x AZOS_KAT_TRUNC_SCALE (12.5) converted to an integer (truncation) |

#### `kernel/include/azos/azos_fault_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `AZOS_FAULT_HAL_FIRST` | `0x1000u` | `4096` |  | First code of the HAL catalogue; codes below belong to the kernel |
| `AZOS_FAULT_APP_FIRST` | `0x2000u` | `8192` |  | First code of the flight software catalogue |
| `AZOS_FAULT_APP_LAST` | `0x7FFFu` | `32767` |  | Last code of the flight software catalogue |
| `AZOS_FAULT_UNKNOWN_SEV` | `AZOS_SEV_WARNING` |  |  | Severity given to a fault whose code is in no catalogue |
| `AZOS_FLT_REPORTED_FIRST` | `0x0080u` | `128` |  | Code of an error reported through azos_hm_report: this plus the error class |
| `AZOS_FLT_DETAIL_WRITE` | `0x100u` | `256` |  | Detail flag of a memory fault: the refused access was a write |
| `AZOS_FLT_DETAIL_GUARD` | `0x100u` | `256` |  | Detail flag of a CBIT stack fault: a guard word, not a process, failed |
| `AZOS_FLT_NO_REGION` | `0xFFu` | `255` |  | Region detail of a memory fault when no region is involved |
| `AZOS_SRC_LANE_SHIFT` | `12u` |  |  | Bit position of the lane (module) number in a fault source, bit |
| `AZOS_SRC_PART_SHIFT` | `8u` |  |  | Bit position of the partition in a fault source, bit |
| `AZOS_SRC_NIBBLE` | `0x0Fu` | `15` |  | Mask of the lane and partition parts of a fault source, after the shift |
| `AZOS_SRC_PROC_MASK` | `0xFFu` | `255` |  | Mask of the process part of a fault source, mask |
| `AZOS_SRC_NO_PART` | `0x0Fu` | `15` |  | Partition part of a fault source when no partition was running |
| `AZOS_MAX_MODULE_ID` | `15u` |  |  | Largest lane (module) number |
| `AZOS_FAULT_REC_BYTES` | `26u` |  | bytes | Encoded record, little-endian, 26 bytes: |
| `AZOS_FAULT_REC_CRC_BYTES` | `24u` |  | bytes | Bytes of an encoded record covered by its CRC |
| `AZOS_FAULT_REC_TIME` | `0u` |  |  | Byte offsets of the encoded record fields |
| `AZOS_FAULT_REC_CODE` | `8u` |  |  | Byte offsets of the encoded record fields |
| `AZOS_FAULT_REC_SEV` | `10u` |  |  | Byte offsets of the encoded record fields |
| `AZOS_FAULT_REC_RESERVED` | `11u` |  |  | Byte offsets of the encoded record fields |
| `AZOS_FAULT_REC_SOURCE` | `12u` |  |  | Byte offsets of the encoded record fields |
| `AZOS_FAULT_REC_FILE` | `14u` |  |  | Byte offsets of the encoded record fields |
| `AZOS_FAULT_REC_FUNC` | `16u` |  |  | Byte offsets of the encoded record fields |
| `AZOS_FAULT_REC_LINE` | `18u` |  |  | Byte offsets of the encoded record fields |
| `AZOS_FAULT_REC_DETAIL` | `20u` |  |  | Byte offsets of the encoded record fields |
| `AZOS_FAULT_REC_CRC` | `24u` |  |  | Byte offsets of the encoded record fields |
| `AZOS_FAULT_NVM_HDR_BYTES` | `16u` |  | bytes | Header of the fault log in non-volatile memory, little-endian, 16 bytes: magic (0-3), format (4-5), depth in records (6-7), records ever written (8-11), 0 (12-13), CRC-16 of bytes 0-13 (14-15) |
| `AZOS_FAULT_NVM_HDR_MAGIC` | `0u` |  |  | Header of the fault log in non-volatile memory, little-endian, 16 bytes: magic (0-3), format (4-5), depth in records (6-7), records ever written (8-11), 0 (12-13), CRC-16 of bytes 0-13 (14-15) |
| `AZOS_FAULT_NVM_HDR_FORMAT` | `4u` |  |  | Header of the fault log in non-volatile memory, little-endian, 16 bytes: magic (0-3), format (4-5), depth in records (6-7), records ever written (8-11), 0 (12-13), CRC-16 of bytes 0-13 (14-15) |
| `AZOS_FAULT_NVM_HDR_DEPTH` | `6u` |  |  | Header of the fault log in non-volatile memory, little-endian, 16 bytes: magic (0-3), format (4-5), depth in records (6-7), records ever written (8-11), 0 (12-13), CRC-16 of bytes 0-13 (14-15) |
| `AZOS_FAULT_NVM_HDR_WRITTEN` | `8u` |  |  | Header of the fault log in non-volatile memory, little-endian, 16 bytes: magic (0-3), format (4-5), depth in records (6-7), records ever written (8-11), 0 (12-13), CRC-16 of bytes 0-13 (14-15) |
| `AZOS_FAULT_NVM_HDR_RESERVED` | `12u` |  |  | Header of the fault log in non-volatile memory, little-endian, 16 bytes: magic (0-3), format (4-5), depth in records (6-7), records ever written (8-11), 0 (12-13), CRC-16 of bytes 0-13 (14-15) |
| `AZOS_FAULT_NVM_HDR_CRC` | `14u` |  |  | Header of the fault log in non-volatile memory, little-endian, 16 bytes: magic (0-3), format (4-5), depth in records (6-7), records ever written (8-11), 0 (12-13), CRC-16 of bytes 0-13 (14-15) |
| `AZOS_FAULT_NVM_MAGIC` | `0x4B465A41u` | `1262901825` |  | Magic number of the header |
| `AZOS_FAULT_NVM_FORMAT` | `1u` |  |  | Format of the non-volatile fault log |
| `AZOS_CRC16_INIT` | `0xFFFFu` | `65535` |  | CRC-16/CCITT-FALSE: polynomial 0x1021, initial value 0xFFFF, no reflection, no final XOR |
| `AZOS_CRC16_POLY` | `0x1021u` | `4129` |  | CRC-16/CCITT-FALSE: polynomial 0x1021, initial value 0xFFFF, no reflection, no final XOR |
| `AZOS_FAULT_NAME_MAX` | `64u` |  |  | Longest function name covered by the name CRC, characters, count |

#### `kernel/include/azos/azos_faults.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `AZOS_FAULT_ENUM(name, code, sev, text)` | `name = (code),` |  |  | Expand a catalogue entry into an enumeration constant |
| `AZOS_FAULT_DEF(name, code, sev, text)` | `{ (code), (azos_u8)(sev), #name, (text) },` |  |  | Expand a catalogue entry into an azos_fault_def_t initialiser |
| `AZOS_KERNEL_FAULTS(X)` | `X(AZOS_FLT_FRAME_OVERRUN, 0x0001u, AZOS_SEV_CAUTION, "Tick arrived before the previous tick's work finished. Detail: ticks pending.") X(AZOS_FLT_BUDGET, 0x0002u, AZOS_SEV_CAUTION, "Process exceeded its execution budget. Detail: execution time, us.") X(AZOS_FLT_SEQUENCE, 0x0003u, AZOS_SEV_WARNING, "Critical process missed releases in a major frame. Detail: releases missed.") X(AZOS_FLT_STACK, 0x0004u, AZOS_SEV_WARNING, "Process used more stack than its budget. Detail: bytes used.") X(AZOS_FLT_DEADLINE, 0x0005u, AZOS_SEV_CAUTION, "Tick's work ended after the frame deadline, real time. Detail: tick age at the end, us.") X(AZOS_FLT_PORT_ACCESS, 0x0010u, AZOS_SEV_WARNING, "Partition used a port it does not own. Detail: port index.") X(AZOS_FLT_PORT_OVERFLOW, 0x0011u, AZOS_SEV_ADVISORY, "Queuing port full; message discarded. Detail: port index.") X(AZOS_FLT_MEM_BUFFER, 0x0020u, AZOS_SEV_WARNING, "Service buffer outside the caller's memory rights. Detail: region, +0x100 for a write.") X(AZOS_FLT_MEM_FAULT, 0x0021u, AZOS_SEV_WARNING, "Memory protection fault signalled by the port. Detail: region, +0x100 for a write.") X(AZOS_FLT_CONFIG_CHECK, 0x0030u, AZOS_SEV_FATAL, "Configuration tables changed (on-demand check). Detail: CRC found.") X(AZOS_FLT_CBIT_RAM, 0x0040u, AZOS_SEV_FATAL, "CBIT RAM March test failed. Detail: area index x 2^24 + byte offset of the word.") X(AZOS_FLT_CBIT_CODE, 0x0041u, AZOS_SEV_FATAL, "CBIT code image CRC differs from the boot reference. Detail: CRC found.") X(AZOS_FLT_CBIT_CONFIG, 0x0042u, AZOS_SEV_FATAL, "CBIT configuration CRC differs from the one at initialisation. Detail: CRC found.") X(AZOS_FLT_CBIT_CPU, 0x0043u, AZOS_SEV_FATAL, "CBIT processor known-answer test failed. Detail: number of the first failing check.") X(AZOS_FLT_CBIT_TIMER, 0x0044u, AZOS_SEV_WARNING, "CBIT tick time drifted from the port's reference clock. Detail: drift, us.") X(AZOS_FLT_CBIT_WDG, 0x0045u, AZOS_SEV_WARNING, "CBIT watchdog serviced outside its window, or not seen by the watchdog. Detail: us.") X(AZOS_FLT_CBIT_STACK, 0x0046u, AZOS_SEV_WARNING, "CBIT stack high-water mark above budget (detail: process) or guard word lost (0x100+).") X(AZOS_FLT_CBIT_TRAP, 0x0047u, AZOS_SEV_WARNING, "CBIT unexpected processor traps counted by the port. Detail: new traps.") X(AZOS_FLT_LOG_OVERFLOW, 0x0060u, AZOS_SEV_ADVISORY, "Fault log full; oldest record overwritten. Detail: records overwritten so far.") X(AZOS_FLT_ACTIVE_FULL, 0x0061u, AZOS_SEV_ADVISORY, "Active-fault table full; fault logged without de-duplication. Detail: its code.") X(AZOS_FLT_CODE_UNKNOWN, 0x0062u, AZOS_SEV_CAUTION, "Fault code in no catalogue. Detail: the code.") X(AZOS_FLT_NVM_WRITE, 0x0063u, AZOS_SEV_CAUTION, "Fault record could not be written to non-volatile memory. Detail: NVM offset.") X(AZOS_FLT_NVM_LOST, 0x0064u, AZOS_SEV_ADVISORY, "Fault records overwritten before reaching non-volatile memory. Detail: records lost.") X(AZOS_FLT_REPORTED_BUDGET, 0x0080u, AZOS_SEV_CAUTION, "Budget error reported through azos_hm_report. Detail: as reported.") X(AZOS_FLT_REPORTED_FRAME, 0x0081u, AZOS_SEV_CAUTION, "Frame overrun reported through azos_hm_report. Detail: as reported.") X(AZOS_FLT_REPORTED_ACCESS, 0x0082u, AZOS_SEV_WARNING, "Access error reported through azos_hm_report. Detail: as reported.") X(AZOS_FLT_REPORTED_OVERFLOW, 0x0083u, AZOS_SEV_ADVISORY, "Port overflow reported through azos_hm_report. Detail: as reported.") X(AZOS_FLT_REPORTED_SEQUENCE, 0x0084u, AZOS_SEV_WARNING, "Sequence error reported through azos_hm_report. Detail: as reported.") X(AZOS_FLT_REPORTED_APPLICATION, 0x0085u, AZOS_SEV_CAUTION, "Application error reported through azos_hm_report. Detail: as reported.") X(AZOS_FLT_REPORTED_NUMERIC, 0x0086u, AZOS_SEV_CAUTION, "Numeric error reported through azos_hm_report. Detail: as reported.") X(AZOS_FLT_REPORTED_HARDWARE, 0x0087u, AZOS_SEV_FATAL, "Hardware error reported through azos_hm_report. Detail: as reported.") X(AZOS_FLT_REPORTED_CONFIG, 0x0088u, AZOS_SEV_FATAL, "Configuration error reported through azos_hm_report. Detail: as reported.") X(AZOS_FLT_REPORTED_MEMORY, 0x0089u, AZOS_SEV_WARNING, "Memory error reported through azos_hm_report. Detail: as reported.") X(AZOS_FLT_REPORTED_STACK, 0x008Au, AZOS_SEV_WARNING, "Stack error reported through azos_hm_report. Detail: as reported.") X(AZOS_FLT_REPORTED_IMAGE, 0x008Bu, AZOS_SEV_FATAL, "Code image error reported through azos_hm_report. Detail: as reported.") X(AZOS_FLT_INIT_PORT, 0x0100u, AZOS_SEV_WARNING, "azos_init refused a missing port or one without an execution clock, watchdog or module " "reset service; the instance stays uninitialised. Detail: 0.") X(AZOS_FLT_INIT_CONFIG, 0x0101u, AZOS_SEV_WARNING, "azos_init refused the configuration; the instance stays uninitialised. Detail: first " "check that failed (1 identification, 2 partitions, 3 processes, 4 tables, 5 schedules, " "6 regions, 7 fault catalogue).") X(AZOS_FLT_START_STATE, 0x0102u, AZOS_SEV_ADVISORY, "azos_start called when the instance is not READY. Detail: kernel state.") X(AZOS_FLT_PROCESS_STATS, 0x0103u, AZOS_SEV_ADVISORY, "azos_process_stats called without an output or for a process not configured. Detail: " "process index.") X(AZOS_FLT_PROCESS_ENABLE, 0x0104u, AZOS_SEV_ADVISORY, "azos_process_enable called for a process not configured. Detail: process index.") X(AZOS_FLT_PROCESS_CRITICAL, 0x0105u, AZOS_SEV_WARNING, "Request to disable a critical process refused. Detail: process index.") X(AZOS_FLT_PART_RESTART_PARAM, 0x0110u, AZOS_SEV_ADVISORY, "azos_partition_restart called for a partition not configured. Detail: partition index.") X(AZOS_FLT_PART_RESTART_ACCESS, 0x0111u, AZOS_SEV_WARNING, "Partition asked to restart another partition. Detail: partition index.") X(AZOS_FLT_PART_STOP_PARAM, 0x0112u, AZOS_SEV_ADVISORY, "azos_partition_stop called for a partition not configured. Detail: partition index.") X(AZOS_FLT_PART_STOP_ACCESS, 0x0113u, AZOS_SEV_WARNING, "Partition asked to stop another partition. Detail: partition index.") X(AZOS_FLT_SCHED_SET_PARAM, 0x0118u, AZOS_SEV_ADVISORY, "azos_schedule_set called for a schedule not configured. Detail: schedule index.") X(AZOS_FLT_SCHED_SET_ACCESS, 0x0119u, AZOS_SEV_WARNING, "Partition without schedule-change authority asked for a module schedule. Detail: " "schedule index.") X(AZOS_FLT_SCHED_SET_STATE, 0x011Au, AZOS_SEV_ADVISORY, "azos_schedule_set called while the instance is HALTED. Detail: schedule index.") X(AZOS_FLT_SCHED_STATUS, 0x011Bu, AZOS_SEV_ADVISORY, "azos_schedule_status called without an output. Detail: 0.") X(AZOS_FLT_PORT_PARAM, 0x0120u, AZOS_SEV_ADVISORY, "Port service called for a port not configured or without a buffer. Detail: port index.") X(AZOS_FLT_PORT_KIND, 0x0121u, AZOS_SEV_ADVISORY, "Sampling service called for a queuing port, or a queuing service for a sampling port. " "Detail: port index.") X(AZOS_FLT_PORT_WRITE_SIZE, 0x0122u, AZOS_SEV_ADVISORY, "Sampling message empty or longer than the port's message size. Detail: length, bytes.") X(AZOS_FLT_PORT_READ_SIZE, 0x0123u, AZOS_SEV_ADVISORY, "Sampling read buffer smaller than the message held. Detail: message length, bytes.") X(AZOS_FLT_PORT_STALE, 0x0124u, AZOS_SEV_ADVISORY, "Sampling message older than the port's refresh period. Detail: port index.") X(AZOS_FLT_PORT_SEND_SIZE, 0x0125u, AZOS_SEV_ADVISORY, "Queuing message empty or longer than the port's message size. Detail: length, bytes.") X(AZOS_FLT_PORT_RECEIVE_SIZE, 0x0126u, AZOS_SEV_ADVISORY, "Queuing receive buffer smaller than the oldest message; the message stays queued. " "Detail: message length, bytes.") X(AZOS_FLT_MEM_CHECK_PARAM, 0x0130u, AZOS_SEV_ADVISORY, "azos_mem_check called with a NULL address or a zero length. Detail: length, bytes.") X(AZOS_FLT_LOG_READ_PARAM, 0x0140u, AZOS_SEV_ADVISORY, "azos_fault_read called without an output. Detail: age asked for.") X(AZOS_FLT_LOG_READ_AGE, 0x0141u, AZOS_SEV_ADVISORY, "azos_fault_read asked for a record older than the records held. Detail: age asked for.") X(AZOS_FLT_LOG_RECORD_CRC, 0x0142u, AZOS_SEV_CAUTION, "Fault record in RAM does not match its CRC. Detail: age of the record.") X(AZOS_FLT_LOG_STATUS_PARAM, 0x0143u, AZOS_SEV_ADVISORY, "azos_fault_status called without an output. Detail: 0.") X(AZOS_FLT_LOG_ACTIVE_PARAM, 0x0144u, AZOS_SEV_ADVISORY, "azos_fault_active_read called without an output or for an index past the active-fault " "table. Detail: index.") X(AZOS_FLT_LOG_CLEAR_ACCESS, 0x0145u, AZOS_SEV_WARNING, "Caller without fault authority asked to clear a fault. Detail: its code.") X(AZOS_FLT_LOG_CLEAR_UNKNOWN, 0x0146u, AZOS_SEV_ADVISORY, "Request to clear a fault that has no entry in the active-fault table. Detail: its code.") X(AZOS_FLT_LOG_CLEAR_ALL_ACCESS, 0x0147u, AZOS_SEV_WARNING, "Caller without fault authority asked to clear every fault. Detail: 0.") X(AZOS_FLT_LOG_FLUSH_NO_NVM, 0x0148u, AZOS_SEV_ADVISORY, "azos_fault_flush called without non-volatile memory for the log. Detail: 0.") X(AZOS_FLT_LOG_FLUSH_INCOMPLETE, 0x0149u, AZOS_SEV_CAUTION, "Fault records still pending after a flush. Detail: records pending.") X(AZOS_FLT_LOG_ERASE_ACCESS, 0x014Au, AZOS_SEV_WARNING, "Caller without fault authority asked to erase the fault log. Detail: 0.") X(AZOS_FLT_LOG_NVM_READ_PARAM, 0x014Bu, AZOS_SEV_ADVISORY, "azos_fault_nvm_read called without an output. Detail: age asked for.") X(AZOS_FLT_LOG_NVM_READ_NO_NVM, 0x014Cu, AZOS_SEV_ADVISORY, "azos_fault_nvm_read called without non-volatile memory for the log. Detail: age asked " "for.") X(AZOS_FLT_LOG_NVM_READ_AGE, 0x014Du, AZOS_SEV_ADVISORY, "azos_fault_nvm_read asked for a record older than the records held. Detail: age asked " "for.") X(AZOS_FLT_LOG_NVM_READ_FAIL, 0x014Eu, AZOS_SEV_CAUTION, "Non-volatile memory read of a fault record failed. Detail: NVM offset, bytes.") X(AZOS_FLT_LOG_NVM_RECORD_CRC, 0x014Fu, AZOS_SEV_CAUTION, "Fault record in non-volatile memory does not match its CRC. Detail: age of the record.") X(AZOS_FLT_HM_LOG_READ_PARAM, 0x0150u, AZOS_SEV_ADVISORY, "azos_log_read called without an output. Detail: age asked for.") X(AZOS_FLT_HM_LOG_READ_AGE, 0x0151u, AZOS_SEV_ADVISORY, "azos_log_read asked for an event older than the events held. Detail: age asked for.") X(AZOS_FLT_IDENT_PARAM, 0x0158u, AZOS_SEV_ADVISORY, "azos_ident called without an output. Detail: 0.") X(AZOS_FLT_CBIT_RESULT_PARAM, 0x0159u, AZOS_SEV_ADVISORY, "azos_cbit_result called without an output or for a test that does not exist. Detail: " "test number.") X(AZOS_FLT_CBIT_INJECT_PARAM, 0x015Au, AZOS_SEV_ADVISORY, "azos_cbit_cpu_inject called for a processor check that does not exist. Detail: check " "number.")` |  |  | Kernel catalogue: X(name, code, severity, meaning) |

#### `kernel/include/azos/azos_files.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `AZOS_FILE_TABLE(X)` | `X(AZOS_FILE_UNKNOWN, 0x0000u, "?") X(AZOS_FILE_KERNEL_CORE, 0x0001u, "kernel/src/azos_core.c") X(AZOS_FILE_KERNEL_HM, 0x0002u, "kernel/src/azos_hm.c") X(AZOS_FILE_KERNEL_INTEGRITY, 0x0003u, "kernel/src/azos_integrity.c") X(AZOS_FILE_KERNEL_PARTITION, 0x0004u, "kernel/src/azos_partition.c") X(AZOS_FILE_KERNEL_PORTS, 0x0005u, "kernel/src/azos_ports.c") X(AZOS_FILE_KERNEL_SCHEDULE, 0x0006u, "kernel/src/azos_schedule.c") X(AZOS_FILE_KERNEL_MEMORY, 0x0007u, "kernel/src/azos_memory.c") X(AZOS_FILE_KERNEL_FAULTS, 0x0008u, "kernel/src/azos_faults.c") X(AZOS_FILE_KERNEL_CBIT, 0x0009u, "kernel/src/azos_cbit.c") X(AZOS_FILE_PORT_HOST, 0x0020u, "ports/host/azos_port_host.c") X(AZOS_FILE_HAL_SITL, 0x0030u, "hal/sitl/hal_sitl.c") X(AZOS_FILE_FCS_BIT, 0x0040u, "apps/fcs/src/fcs_bit.c") X(AZOS_FILE_FCS_CONTROL, 0x0041u, "apps/fcs/src/fcs_control.c") X(AZOS_FILE_FCS_ENGINE, 0x0042u, "apps/fcs/src/fcs_engine.c") X(AZOS_FILE_FCS_GUIDANCE, 0x0043u, "apps/fcs/src/fcs_guidance.c") X(AZOS_FILE_FCS_HEALTH, 0x0044u, "apps/fcs/src/fcs_health.c") X(AZOS_FILE_FCS_IO, 0x0045u, "apps/fcs/src/fcs_io.c") X(AZOS_FILE_FCS_LANE, 0x0046u, "apps/fcs/src/fcs_lane.c") X(AZOS_FILE_FCS_MAINT, 0x0047u, "apps/fcs/src/fcs_maint.c") X(AZOS_FILE_FCS_MODES, 0x0048u, "apps/fcs/src/fcs_modes.c") X(AZOS_FILE_FCS_NAV, 0x0049u, "apps/fcs/src/fcs_nav.c") X(AZOS_FILE_FCS_P0_IO, 0x004Au, "apps/fcs/src/fcs_p0_io.c") X(AZOS_FILE_FCS_UTIL, 0x004Bu, "apps/fcs/src/fcs_util.c") X(AZOS_FILE_FCS_VOTE, 0x004Cu, "apps/fcs/src/fcs_vote.c") X(AZOS_FILE_FCS_ACT, 0x004Du, "apps/fcs/src/fcs_act.c") X(AZOS_FILE_FCS_ACT_HEALTH, 0x004Eu, "apps/fcs/src/fcs_act_health.c") X(AZOS_FILE_FCS_CCDL, 0x004Fu, "apps/fcs/src/fcs_ccdl.c") X(AZOS_FILE_FCS_COND, 0x0050u, "apps/fcs/src/fcs_cond.c") X(AZOS_FILE_FCS_CUE, 0x0051u, "apps/fcs/src/fcs_cue.c") X(AZOS_FILE_FCS_DRIVETRAIN, 0x0052u, "apps/fcs/src/fcs_drivetrain.c") X(AZOS_FILE_FCS_FMS, 0x0053u, "apps/fcs/src/fcs_fms.c") X(AZOS_FILE_FCS_SER, 0x0054u, "apps/fcs/src/fcs_ser.c") X(AZOS_FILE_FCS_ELEC, 0x0058u, "apps/fcs/src/fcs_elec.c") X(AZOS_FILE_FCS_TAIL, 0x005Au, "apps/fcs/src/fcs_tail.c") X(AZOS_FILE_FCS_CLAW_A, 0x0060u, "apps/fcs/lanes/claw_a.c") X(AZOS_FILE_FCS_CLAW_B, 0x0061u, "apps/fcs/lanes/claw_b.c") X(AZOS_FILE_FCS_CLAW_C, 0x0062u, "apps/fcs/lanes/claw_c.c") X(AZOS_FILE_TEST_AZOS_OS, 0x0080u, "tests/unit/test_azos_os.c") X(AZOS_FILE_TEST_FCS_FAULTS, 0x0081u, "tests/unit/test_fcs_faults.c") X(AZOS_FILE_VIS_APP, 0x0090u, "apps/vision/src/vis_app.c")` |  |  | Source files: X(enumeration name, file ID, path from the repository root) |
| `AZOS_FILE_ENUM(name, id, path)` | `name = (id),` |  |  | Expand a file table entry into an enumeration constant |
| `AZOS_FILE_ROW(name, id, path)` | `{ (id), (path) },` |  |  | Expand a file table entry into an azos_file_def_t initialiser |

#### `kernel/include/azos/azos_limits.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `AZOS_TICK_US` | `625u` |  | us | Length of one tick in microseconds [can be overridden with -DAZOS_TICK_US=...] |
| `AZOS_TICKS_PER_MINOR` | `10u` |  |  | Ticks in one minor frame [can be overridden with -DAZOS_TICKS_PER_MINOR=...] |
| `AZOS_MINORS_PER_MAJOR` | `4u` |  |  | Minor frames in one major frame [can be overridden with -DAZOS_MINORS_PER_MAJOR=...] |
| `AZOS_MAX_PARTITIONS` | `8u` |  |  | Largest number of partitions in a configuration, count [can be overridden with -DAZOS_MAX_PARTITIONS=...] |
| `AZOS_MAX_PROCESSES` | `32u` |  |  | Largest number of time-triggered processes in a configuration, count [can be overridden with -DAZOS_MAX_PROCESSES=...] |
| `AZOS_MAX_SLACK` | `8u` |  |  | Largest number of slack (background) processes in a configuration, count [can be overridden with -DAZOS_MAX_SLACK=...] |
| `AZOS_MAX_PORTS` | `32u` |  |  | Largest number of communication ports in a configuration, count [can be overridden with -DAZOS_MAX_PORTS=...] |
| `AZOS_PORT_POOL_BYTES` | `16384u` |  | bytes | Bytes of static storage shared by all port buffers [can be overridden with -DAZOS_PORT_POOL_BYTES=...] |
| `AZOS_LOG_DEPTH` | `64u` |  |  | Entries in the health-monitor event log, count [can be overridden with -DAZOS_LOG_DEPTH=...] |
| `AZOS_SLACK_LIMIT_US` | `440u` |  | us | Part of each tick, in microseconds, after which no slack process is started (70 %) [can be overridden with -DAZOS_SLACK_LIMIT_US=...] |
| `AZOS_MAX_SCHEDULES` | `4u` |  |  | Largest number of module schedules in a configuration, count [can be overridden with -DAZOS_MAX_SCHEDULES=...] |
| `AZOS_MAX_REGIONS` | `16u` |  |  | Largest number of memory regions in a configuration, count [can be overridden with -DAZOS_MAX_REGIONS=...] |
| `AZOS_CBIT_CRC_BYTES` | `128u` |  | bytes | Bytes covered by one step of a CBIT CRC check [can be overridden with -DAZOS_CBIT_CRC_BYTES=...] |
| `AZOS_CBIT_RAM_WORDS` | `16u` |  |  | 32-bit words covered by one step of the CBIT RAM test [can be overridden with -DAZOS_CBIT_RAM_WORDS=...] |
| `AZOS_CBIT_PERIOD_RAM` | `1u` |  |  | Shortest interval between two steps of each CBIT test, in ticks [can be overridden with -DAZOS_CBIT_PERIOD_RAM=...] |
| `AZOS_CBIT_PERIOD_CODE` | `1u` |  |  | Shortest interval between two steps of each CBIT test, in ticks [can be overridden with -DAZOS_CBIT_PERIOD_CODE=...] |
| `AZOS_CBIT_PERIOD_CONFIG` | `2u` |  |  | Shortest interval between two steps of each CBIT test, in ticks [can be overridden with -DAZOS_CBIT_PERIOD_CONFIG=...] |
| `AZOS_CBIT_PERIOD_CPU` | `40u` |  |  | Shortest interval between two steps of each CBIT test, in ticks [can be overridden with -DAZOS_CBIT_PERIOD_CPU=...] |
| `AZOS_CBIT_PERIOD_TIMER` | `40u` |  |  | Shortest interval between two steps of each CBIT test, in ticks [can be overridden with -DAZOS_CBIT_PERIOD_TIMER=...] |
| `AZOS_CBIT_PERIOD_WDG` | `40u` |  |  | Shortest interval between two steps of each CBIT test, in ticks [can be overridden with -DAZOS_CBIT_PERIOD_WDG=...] |
| `AZOS_CBIT_PERIOD_STACK` | `160u` |  |  | Shortest interval between two steps of each CBIT test, in ticks [can be overridden with -DAZOS_CBIT_PERIOD_STACK=...] |
| `AZOS_CBIT_PERIOD_TRAP` | `160u` |  |  | Shortest interval between two steps of each CBIT test, in ticks [can be overridden with -DAZOS_CBIT_PERIOD_TRAP=...] |
| `AZOS_CBIT_TIMER_TOL_US` | `625u` |  | us | Largest difference between tick time and the port's reference clock over one check [can be overridden with -DAZOS_CBIT_TIMER_TOL_US=...] |
| `AZOS_FAULT_LOG_DEPTH` | `64u` |  |  | Records held by the fault log in RAM, count [can be overridden with -DAZOS_FAULT_LOG_DEPTH=...] |
| `AZOS_FAULT_ACTIVE_MAX` | `32u` |  |  | Entries of the active-fault table, count [can be overridden with -DAZOS_FAULT_ACTIVE_MAX=...] |
| `AZOS_MAX_APP_FAULTS` | `512u` |  |  | Largest number of entries of an application fault catalogue, count [can be overridden with -DAZOS_MAX_APP_FAULTS=...] |
| `AZOS_FAULT_NVM_DEPTH_MAX` | `64u` |  |  | Largest number of records of the fault log in non-volatile memory, count [can be overridden with -DAZOS_FAULT_NVM_DEPTH_MAX=...] |
| `AZOS_STACK_GUARD_BYTES` | `64u` |  | bytes | Bytes of stack painted beyond a process's stack budget, so that an overrun is seen [can be overridden with -DAZOS_STACK_GUARD_BYTES=...] |
| `AZOS_GUARD_PATTERN` | `0x5AFEC0DEu` | `1526644958` |  | Pattern of the guard words at both ends of the AZOS instance |
| `AZOS_CBIT_WDG_MIN_US` | `(AZOS_MAJOR_US / 2u)` | `12500` | us | Watchdog service window: shortest and longest interval between two services |
| `AZOS_CBIT_WDG_MAX_US` | `(AZOS_MAJOR_US * 2u)` | `50000` | us | Watchdog service window: shortest and longest interval between two services |
| `AZOS_CBIT_WORD_BYTES` | `4u` |  | bytes | Bytes of one RAM test word |
| `AZOS_CBIT_CPU_CHECKS` | `16u` |  |  | Number of known-answer checks of the CBIT processor test, count |
| `AZOS_MARCH_ZERO` | `0x00000000u` | `0` |  | Word patterns of the March C- test |
| `AZOS_MARCH_ONE` | `0xFFFFFFFFu` | `4294967295` |  | Word patterns of the March C- test |
| `AZOS_PORT_SLOT_HEADER` | `2u` |  | bytes | Bytes of the length field that precedes each queuing-port message slot |
| `AZOS_CFG_FIXED_TABLES` | `8u` |  |  | Configuration tables covered by the configuration CRC before the per-partition ones |
| `AZOS_MINOR_US` | `(AZOS_TICK_US * AZOS_TICKS_PER_MINOR)` | `6250` | us | Microseconds in one minor frame |
| `AZOS_MAJOR_US` | `(AZOS_MINOR_US * AZOS_MINORS_PER_MAJOR)` | `25000` | us | Microseconds in one major frame |
| `AZOS_MINOR_MASK_ALL` | `((azos_u16)((1u << AZOS_MINORS_PER_MAJOR) - 1u))` |  |  | Bits of a minor-frame mask that name existing minor frames |
| `AZOS_TICK_MASK_ALL` | `((azos_u16)((1u << AZOS_TICKS_PER_MINOR) - 1u))` |  |  | Bits of a window mask that name existing ticks |
| `AZOS_CONFIG_FORMAT` | `2u` |  |  | Configuration format accepted by this kernel (azos_config_t.format) |
| `AZOS_PCT10_FULL` | `1000u` |  |  | A whole processor in tenths of a percent: the scale of the loads and partition shares, 0.1 % |
| `AZOS_RAM_TEST_INVALID` | `(-2)` |  |  | azos_ram_test result for a NULL accessor, a missing read or write function or zero words |
| `AZOS_FAULT_FLUSH_MAX` | `(AZOS_FAULT_LOG_DEPTH + 2u)` | `66` |  | Most NVM record writes one azos_fault_flush tries, count |

#### `kernel/include/azos/azos_types.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `AZOS_TRUE` | `((azos_bool)1)` |  |  | Boolean values |
| `AZOS_FALSE` | `((azos_bool)0)` |  |  | Boolean values |
| `AZOS_U8_MAX` | `0xFFu` | `255` |  | Integer limits |
| `AZOS_U16_MAX` | `0xFFFFu` | `65535` |  | Integer limits |
| `AZOS_U32_MAX` | `0xFFFFFFFFu` | `4294967295` |  | Integer limits |
| `AZOS_U64_MAX` | `0xFFFFFFFFFFFFFFFFu` | `18446744073709551615` |  | Integer limits |
| `AZOS_S8_MAX` | `127` |  |  | Integer limits |
| `AZOS_S8_MIN` | `(-127 - 1)` | `-128` |  | Integer limits |
| `AZOS_S16_MAX` | `32767` |  |  | Integer limits |
| `AZOS_S16_MIN` | `(-32767 - 1)` | `-32768` |  | Integer limits |
| `AZOS_S32_MAX` | `2147483647` |  |  | Integer limits |
| `AZOS_S32_MIN` | `(-2147483647 - 1)` | `-2147483648` |  | Integer limits |
| `AZOS_S64_MAX` | `9223372036854775807` |  |  | Integer limits |
| `AZOS_S64_MIN` | `(-9223372036854775807 - 1)` | `-9223372036854775808` |  | Integer limits |
| `AZOS_U8_BITS` | `8u` |  |  | Bits of each unsigned integer type (shift counts, bit masks, byte assembly) |
| `AZOS_U16_BITS` | `16u` |  |  | Bits of each unsigned integer type (shift counts, bit masks, byte assembly) |
| `AZOS_U32_BITS` | `32u` |  |  | Bits of each unsigned integer type (shift counts, bit masks, byte assembly) |
| `AZOS_U64_BITS` | `64u` |  |  | Bits of each unsigned integer type (shift counts, bit masks, byte assembly) |
| `AZOS_F32_MAX` | `3.40282347e+38f` |  |  | Floating-point limits: largest finite value, smallest normal value and the difference between 1 and the next value |
| `AZOS_F32_MIN` | `1.17549435e-38f` |  |  | Floating-point limits: largest finite value, smallest normal value and the difference between 1 and the next value |
| `AZOS_F32_EPS` | `1.19209290e-7f` |  |  | Floating-point limits: largest finite value, smallest normal value and the difference between 1 and the next value |
| `AZOS_F64_MAX` | `1.7976931348623157e+308` |  |  | Floating-point limits: largest finite value, smallest normal value and the difference between 1 and the next value |
| `AZOS_F64_MIN` | `2.2250738585072014e-308` |  |  | Floating-point limits: largest finite value, smallest normal value and the difference between 1 and the next value |
| `AZOS_F64_EPS` | `2.2204460492503131e-16` |  |  | Floating-point limits: largest finite value, smallest normal value and the difference between 1 and the next value |
| `AZOS_PTR_BYTES` | `AZOS_PORT_PTR_BYTES` |  | bytes | Bytes of an object address |
| `AZOS_LITTLE_ENDIAN` | `AZOS_PORT_LITTLE` |  |  | Byte orders, and the processor's (from the port) |
| `AZOS_BIG_ENDIAN` | `AZOS_PORT_BIG` |  |  | Byte orders, and the processor's (from the port) |
| `AZOS_ENDIAN` | `AZOS_PORT_ENDIAN` |  |  | Byte orders, and the processor's (from the port) |
| `AZOS_STATIC_ASSERT(cond, name)` | `typedef azos_char azos_static_assert_##name[(cond) ? 1 : -1]` |  |  | Compile-time check (C99 has no static_assert): an array type of negative size when the constant condition is false stops the build |

#### `sim/actuator.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `ACT_N` | `HELI_ACTS` | `4` |  | Actuators: the servos of the aircraft model (HELI_ACT_\*) |

#### `sim/actuator_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `ACT_SUBSTEPS` | `8` |  |  | Substeps of the electrical, spool and motor dynamics per 625 us world step |
| `ACT_EPS` | `1.0e-9` |  |  | Smallest divisor used to avoid a division by zero |
| `ACT_GAUSS_N` | `4` |  |  | Uniform samples summed for a fast approximately normal random number |
| `ACT_GAUSS_SCALE` | `1.7320508075688772` |  |  | Scale of that sum (sqrt(12 / ACT_GAUSS_N)) for unit variance |
| `ACT_STS_FRAMES` | `2` |  |  | MCE status frames sent per actuator command period |
| `ACT_GAUSS_MEAN` | `2.0` |  |  | Mean of that sum |
| `ACT_PERCENT` | `100.0` |  |  | Fraction to percent |
| `ACT_UNI_SCALE` | `1.7320508075688772` |  |  | Scale of a uniform random number on [-1, 1) to unit variance |
| `ACT_U32_SCALE` | `2.3283064365386963e-10` |  |  | Scale of a 32-bit random integer to [0, 1) |
| `ACT_XS_A` | `13` |  |  | Shifts of the xorshift32 generator, bit |
| `ACT_XS_B` | `17` |  |  | Shifts of the xorshift32 generator, bit |
| `ACT_XS_C` | `5` |  |  | Shifts of the xorshift32 generator, bit |
| `EHSA_STROKE_M` | `0.045` |  | m | Half stroke, m: normalised position 1 = 45 mm from mid stroke |
| `EHSA_AREA_M2` | `6.0e-4` |  | m^2 | Piston area of each tandem half |
| `EHSA_VMAX` | `2.0` |  |  | No-load rate at rated spool opening and nominal pressure, normalised 1/s (90 mm/s) |
| `EHSA_P_NOM_BAR` | `207.0` |  | bar | Nominal supply pressure |
| `EHSA_BYPASS_OPEN_BAR` | `60.0` |  | bar | Supply pressure below which the spring-loaded bypass valve of a half opens |
| `EHSA_BYPASS_DAMP` | `4.0e5` |  | N s/m | Damping of a ram with both halves bypassed (back-driven through the bypass orifices) |
| `EHSA_SLOW_RATE` | `0.15` |  |  | Rate of the "slow" fault (filter clogged, binding), normalised 1/s |
| `ACT_PA_PER_BAR` | `1.0e5` |  | bar | Pascals per bar, Pa/bar |
| `DDV_STROKE_M` | `0.5e-3` |  | m | Rated spool opening |
| `DDV_STOP` | `1.15` |  |  | Spool mechanical stop, multiple of the rated opening |
| `DDV_MASS` | `0.06` |  | kg | Moving mass (spool and armature) |
| `DDV_SPRING` | `4.0e4` |  | N/m | Centring spring rate |
| `DDV_FLOWFORCE` | `6.0e3` |  | N/m | Steady flow-force gradient at nominal pressure |
| `DDV_DAMP` | `30.0` |  | N s/m | Viscous damping of the spool |
| `DDV_KF` | `12.0` |  | N/A | Force constant of one coil |
| `DDV_R20` | `8.0` |  |  | Coil resistance at 20 deg C, ohm |
| `DDV_L` | `6.0e-3` |  |  | Coil inductance, H |
| `DDV_IMAX` | `2.0` |  |  | MCE current limit per coil, A |
| `DDV_SEC_PRELOAD` | `15.0` |  | N | Breakout preload of the jam-tolerant secondary slide |
| `DDV_SEC_SPRING` | `4.0e4` |  | N/m | Spring rate of the secondary slide cartridge |
| `DDV_SEC_SWITCH_M` | `0.05e-3` |  | m | Secondary-slide displacement switch threshold |
| `EMA_STROKE_M` | `0.030` |  | m: normalised position 1 = 30 mm | Half stroke |
| `EMA_LEAD_M` | `0.005` |  | m per revolution | Ball-screw lead |
| `EMA_GEAR` | `4.0` |  |  | Gearbox reduction, motor turns per screw turn |
| `EMA_EFF` | `0.85` |  |  | Mechanical efficiency of gearbox and screw |
| `EMA_KT` | `0.05` |  | N m/A | Torque constant of one winding set |
| `EMA_R20` | `0.6` |  |  | Winding-set resistance at 20 deg C (q-axis equivalent), ohm |
| `EMA_L` | `1.2e-3` |  |  | Winding-set inductance (q-axis), H |
| `EMA_J` | `3.0e-5` |  | kg m^2 | Rotor and reflected load inertia |
| `EMA_COULOMB` | `0.01` |  | N m | Coulomb friction at the motor |
| `EMA_VISC` | `2.0e-5` |  | N m s/rad | Viscous friction at the motor |
| `EMA_FRIC_V` | `2.0` |  | rad/s | Speed below which Coulomb friction is ramped (numerical) |
| `EMA_IMAX` | `12.0` |  |  | MCE current limit per winding set, A |
| `EMA_SLOW_RATE` | `0.15` |  |  | Rate of the "slow" fault (binding screw), normalised 1/s |
| `EMA_VMAX` | `2.0` |  |  | Largest speed demand of the EMA position loop, normalised 1/s |
| `LOAD_MR_BASE_N` | `600.0` |  | N | Main-rotor servo load at 100 % rotor speed with no thrust |
| `LOAD_MR_PER_KN` | `120.0` |  | N | Main-rotor servo load per kN of rotor thrust |
| `LOAD_MR_STIFF_N` | `1500.0` |  | N per normalised unit | Main-rotor servo load gradient with servo position (propeller moment) |
| `LOAD_MR_VIB_FRAC` | `0.10` |  | fraction of the steady load | 4/rev vibratory servo load |
| `LOAD_MR_BLADES` | `4.0` |  |  | Blades of the main rotor |
| `ACT_N_PER_KN` | `1000.0` |  | N/kN | Newtons per kN |
| `LOAD_TR_STIFF_N` | `800.0` |  | N per normalised unit | Tail-rotor actuator load gradient (propeller moment towards flat pitch) |
| `LOAD_TR_FLAT_POS` | `0.389` |  |  | Tail-rotor actuator position of flat pitch |
| `LOAD_AZ_LEFT_RAD` | `1.5707963267948966` |  | rad | Position of the LEFT and RIGHT servos round the swashplate from FWD |
| `LOAD_AZ_RIGHT_RAD` | `(-1.5707963267948966)` |  | rad | Position of the LEFT and RIGHT servos round the swashplate from FWD |
| `LOAD_OMEGA0` | `41.5` |  |  | Nominal rotor speed, rad/s (heli.c OMEGA0), for the speed-squared scaling of rotor loads |
| `MCE_VBUS` | `28.0` |  | V | Nominal channel supply |
| `MCE_CLAMP_OHM` | `30.0` |  |  | Resistance of the freewheel clamp seen by a coil when its power stage is isolated, ohm |
| `MCE_RDS_OHM` | `0.05` |  |  | On-resistance of the power stage (two switches in series), ohm |
| `MCE_IDLE_W` | `1.5` |  | W | Fixed losses of the channel electronics |
| `MCE_T_AMB` | `40.0` |  | deg C | Ambient temperature in the actuator bay |
| `DDV_COIL_CTH` | `25.0` |  |  | Coil thermal capacity, J/K |
| `DDV_COIL_RTH` | `3.0` |  |  | Coil thermal resistance to ambient, K/W |
| `EMA_COIL_CTH` | `150.0` |  |  | Winding-set thermal capacity, J/K |
| `EMA_COIL_RTH` | `0.8` |  |  | Winding-set thermal resistance to ambient, K/W |
| `MCE_ELEC_CTH` | `60.0` |  |  | Electronics (power stage) thermal capacity, J/K |
| `MCE_ELEC_RTH` | `1.2` |  |  | Electronics thermal resistance to ambient, K/W |
| `ACT_ALPHA_CU` | `0.00393` |  |  | Temperature coefficient of copper resistance, 1/K |
| `ACT_T_REF` | `20.0` |  | deg C | Reference temperature of the coil resistances |
| `MCE_CUR_WC` | `5027.0` |  |  | Current-loop crossover, rad/s (800 Hz): the PI zero cancels the coil pole |
| `MCE_DDV_POS_KP` | `33.0` |  |  | DDV ram loop: spool demand (rated openings) per unit position error |
| `MCE_DDV_SPOOL_DEM_MAX` | `1.6` |  |  | Largest spool demand, rated openings |
| `MCE_DDV_SPOOL_KP` | `1.0` |  |  | DDV spool loop proportional gain, A per rated opening of spool error |
| `MCE_DDV_SPOOL_KD` | `1.0e-3` |  |  | DDV spool loop velocity gain, A per rated opening per s |
| `MCE_DDV_SPOOL_VTAU` | `2.0e-4` |  | s | DDV spool velocity filter time constant |
| `MCE_EMA_POS_KP` | `40.0` |  | 1/s | EMA position loop: speed demand per unit position error |
| `MCE_EMA_SPEED_KP` | `0.06` |  |  | EMA speed loop proportional gain, A per rad/s |
| `MCE_DDV_DITHER_A` | `0.05` |  |  | Dither current added to the demand (coil continuity and resistance monitors), A, DDV |
| `MCE_EMA_DITHER_A` | `0.3` |  |  | Dither current, A, EMA |
| `MCE_DITHER_PERIOD` | `0.005` |  | s | Dither period |
| `MCE_TEST_I_FRAC` | `0.1` |  | fraction of the current limit | Self-test current |
| `MCE_CUR_REPORT_TAU` | `0.005` |  | s | Filter of the reported current (removes the dither) |
| `MCE_CMD_TIMEOUT` | `0.025` |  | s | Command timeout: an engaged channel with no fresh, intact command for this long latches CMD_TIMEOUT |
| `MCE_BACKUP_TIMEOUT` | `0.025` |  | s | Backup link timeout: a channel without a new, intact command frame of the backup control unit for this long does not hear it |
| `MCE_MON_TIMEOUT` | `0.025` |  | s | Monitor link timeout: a channel without a new, intact status frame of its lane's monitor for this long does not report the monitor able to check (nor tripped) |
| `MCE_BACKUP_LANE_DELAY` | `0.02` |  | s | Time a channel's own lane must not have driven it before it follows an engaged backup control unit without the guarded switch |
| `MCE_CMD_BAD_LIMIT` | `4u` |  |  | Consecutive invalid command frames (end-to-end check or range) that latch CMD_INVALID |
| `MCE_LVDT_SUM_TOL` | `0.15` |  | fraction of nominal | LVDT secondary-sum tolerance |
| `MCE_LVDT_SUM_MIN` | `0.01` |  | fraction | Smallest LVDT secondary sum used to compute a position (open-winding guard) |
| `MCE_LVDT_TAU` | `5.0e-4` |  | s | LVDT demodulator filter time constant |
| `MCE_LVDT_PERSIST` | `0.002` |  | s | LVDT sum monitor persistence |
| `MCE_DDV_OPEN_IMIN` | `0.012` |  |  | Open coil: smallest filtered \|current demand\| for the test, A |
| `MCE_EMA_OPEN_IMIN` | `0.1` |  |  | Same, A |
| `MCE_OPEN_IFRAC` | `0.3` |  |  | Open coil: filtered \|current\| below this fraction of the filtered \|demand\| |
| `MCE_ITRACK_TAU` | `0.002` |  | s | Current monitor filter time constant |
| `MCE_COIL_PERSIST` | `0.010` |  | s | Open-coil and short-coil monitor persistence |
| `MCE_RSHORT_FRAC` | `0.4` |  |  | Resistance estimate below this fraction of the expected resistance means a short |
| `MCE_REST_TAU` | `0.01` |  | s | Resistance estimator filter time constant |
| `MCE_REST_SETTLE` | `0.03` |  | s | Time after the power stage is enabled before the short monitor is armed |
| `MCE_DDV_REST_I2` | `4.0e-4` |  |  | Smallest filtered current squared for a resistance estimate, A^2 |
| `MCE_EMA_REST_I2` | `1.0e-2` |  |  | Smallest filtered current squared for a resistance estimate, A^2 |
| `MCE_DDV_ISENSE_TOL` | `0.15` |  |  | Control/monitor current sensor disagreement, A |
| `MCE_EMA_ISENSE_TOL` | `1.5` |  |  | Control/monitor current sensor disagreement, A |
| `MCE_ISENSE_PERSIST` | `0.010` |  | s | Current sensor monitor persistence |
| `MCE_DDV_INOISE` | `0.002` |  |  | Current sensor noise, A rms (DDV): 0.1 % of the 2 A range |
| `MCE_EMA_INOISE` | `0.02` |  |  | Current sensor noise, A rms (EMA): 0.17 % of the 12 A range |
| `MCE_OVERCURRENT` | `1.25` |  |  | Over-current trip, multiple of the current limit |
| `MCE_OVERCURRENT_PERSIST` | `0.0005` |  | s | Over-current persistence |
| `MCE_VOUT_TOL` | `0.3` |  | fraction of the supply | Power-stage output monitor: measured minus demanded voltage |
| `MCE_VOUT_PERSIST` | `0.002` |  | s | Power-stage output monitor persistence |
| `MCE_TCOIL_WARN` | `160.0` |  | deg C | Coil temperature warning |
| `MCE_TCOIL_LIMIT` | `180.0` |  | deg C | Coil temperature limit |
| `MCE_TELEC_WARN` | `110.0` |  | deg C | Electronics temperature warning |
| `MCE_TELEC_LIMIT` | `125.0` |  | deg C | Electronics temperature limit |
| `MCE_TEMP_PERSIST` | `0.05` |  | s | Over-temperature persistence |
| `MCE_UNDERVOLT` | `18.0` |  | V | Supply under-voltage limit |
| `MCE_WDG_TIMEOUT` | `0.010` |  | s | MCE hardware watchdog: a halted processor has its power stage isolated after this |
| `MCE_ICCL_TIMEOUT` | `0.005` |  | s | Intra-actuator cross-channel link heartbeat timeout |
| `MCE_JAM_ERR` | `0.02` |  |  | Jam monitor: position error, normalised |
| `MCE_JAM_MOVE` | `0.005` |  |  | Jam monitor: largest ram movement over the persistence time for a jam, normalised |
| `MCE_JAM_CMD_AGREE` | `0.02` |  |  | Jam monitor: largest difference between the commands of the engaged channels, normalised |
| `MCE_JAM_PERSIST` | `0.10` |  | s | Jam monitor persistence |
| `MCE_SELFTEST_TIME` | `0.10` |  | s | Duration of the power-up and reset self-test |
| `MCE_TEST_I_MIN` | `0.5` |  |  | Self-test coil pulse: the measured current must reach this fraction of the test current |
| `MCE_LVDT_NOISE` | `3.0e-4` |  |  | LVDT noise, normalised rms |
| `MCE_LVDT_CAL_SD` | `1.5e-3` |  |  | Standard deviation of each channel's LVDT calibration offset, normalised |
| `MCE_SPOOL_CAL_SD` | `0.01` |  |  | Standard deviation of each channel's spool LVDT calibration offset, rated openings |
| `MCE_SPOOL_NOISE` | `5.0e-4` |  |  | Spool LVDT noise, rated openings rms (0.25 um) |
| `MCE_SPEED_NOISE` | `0.5` |  | rad/s rms | Resolver speed noise |
| `MCE_VBUS_NOISE` | `0.05` |  | V rms | Supply voltage noise |
| `ACT_FLT_DDV_SHORT_OHM` | `0.5` |  |  | Coil short: resistance of the short across the coil terminals, ohm |
| `ACT_FLT_EMA_SHORT_OHM` | `0.05` |  |  | Winding short: resistance of the short across the winding-set terminals, ohm |
| `ACT_FLT_DDV_ISENSE_BIAS` | `0.5` |  |  | Current sensor bias injected by default, A |
| `ACT_FLT_EMA_ISENSE_BIAS` | `5.0` |  |  | Current sensor bias injected by default, A |
| `ACT_FLT_OVERTEMP_RATE` | `20.0` |  |  | Over-temperature failure: heating rate of the power stage injected by default, K/s |
| `ACT_LVDT_K` | `0.5` |  |  | LVDT secondary amplitudes per unit of the excitation: a = K (1 + x), b = K (1 - x), so that a + b is constant and a - b is the position x (-1 .. 1) |
| `ACT_FIGHT_MIN_CH` | `2u` |  |  | Channels that must be driving before a force fight is measured, count |
| `ACT_FIGHT_K` | `0.5` |  |  | Force fight: this fraction of the spread of the channel currents, so that two channels driving +i and -i fight with i |
| `MCE_DITHER_DUTY` | `0.5` |  |  | Fraction of the dither period spent at +d (a symmetric square wave) |
| `MCE_SELFTEST_SPLIT` | `0.5` |  |  | Fraction of the power-up self test spent driving positive current (the rest negative) |

#### `sim/advice.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `N_MODES` | `((int)(sizeof(k_modes) / sizeof(k_modes[0])))` |  |  |  |
| `ADVICE_FAULT_NAME(name, code, maint)` | `{ (uint16_t)(code), (maint) },` |  |  | Maintenance message of every FCS fault code (faults/fcs.ini) |
| `N_FAULT_NAMES` | `((int)(sizeof(k_fault_names) / sizeof(k_fault_names[0])))` |  |  |  |

#### `sim/advice_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `ADVICE_STEPS_MAX` | `3u` |  |  | Most steps of the "do" of one alert, count |
| `ADVICE_MSG_MAX` | `128u` |  |  | Message numbers the advice tracks (the flight computers' CAS_COUNT must be at or below), count |
| `ADVICE_WHY_TEXT` | `280u` |  | bytes | Longest "why" of an alert as served: the sentence of the database and the cause in brackets, with its terminating zero |
| `ADVICE_ITEM_JSON` | `2048u` |  | bytes | Buffer for the advice of one alert as JSON (why, do, source, cause, fault, live values) |
| `ADVICE_INJ_MAX` | `128u` |  |  | Most injected failures listed in the status and looked at for the cause of an alert, count |
| `ADVICE_STATUS_JSON` | `3072u` |  | bytes | Buffer for the "advice" object of the status (the alert to read now with its advice) |
| `ADVICE_STEP_HZ` | `20.0` |  | Hz | Rate at which the simulator looks at the alerts and the aircraft state for the advice and the state notes |
| `ADVICE_FAULT_ANY` | `(-1)` |  |  | Detail of a fault of an advice entry that stands for any detail |
| `ADVICE_NOTE_TEXT` | `112u` |  | bytes | Longest state note, with its terminating zero (at most WORLD_EVENT_TEXT_LEN) |
| `ADVICE_NOTES_MAX` | `6u` |  |  | Most notes one step can give, count |
| `ADVICE_ENG_MERGE_S` | `1.5` |  | s | Time one engine's change waits for the same change of the other engine, so that both give one note ("ENGINES: FLY") |
| `ADVICE_AP_SETTLE_S` | `0.4` |  | s | Time the engaged autopilot modes must stay the same before their change is noted |
| `ADVICE_REFUSE_S` | `0.8` |  | s | Time after a mode button within which the mode must be engaged, else the press is noted as refused with the reason |
| `ADVICE_ENG_REFUSE_S` | `2.0` |  | s | Time after an engine switch is moved up within which the engine must leave OFF, ABORT or FAILED, else the note says why it did not start |
| `ADVICE_PENDING_MAX` | `8u` |  |  | Mode button presses waiting for their result at once, count |
| `ADVICE_BTN_AGAIN_S` | `3.0` |  | s | Time after AP OFF within which the autopilot going off is taken as the pilot's own choice (no reason is given in the note) |
| `ADVICE_CRASH_GROUND_AGL_M` | `8.0` |  | m | Height above the ground at or below which a crash without an obstacle hit is a contact with the ground (above it: a failure in flight) |
| `ADVICE_AGAIN_HEIGHT_M` | `30.0` |  | m | Height above the ground of the hover of "fly again from here" |
| `ADVICE_CRASH_JSON` | `1024u` |  | bytes | Buffer for the crash record as JSON |
| `ADVICE_CMD_TEXT` | `120u` |  | bytes | Longest command of a "fly again" choice, with its terminating zero |

#### `sim/advice_table.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `ADVICE_ENTRIES` | `103u` |  |  | Entries of advice_table, in the order of the CAS table (fcs_cas_t) |

#### `sim/app_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `APP_PAGE_COUNT` | `5` |  |  | Pages "ui open" knows: launcher, telemetry, groundstation, mission, scenarios, count |
| `APP_TITLE_MAX` | `64` |  | bytes | Longest window title of an app page, with its terminating NUL |
| `APP_URL_MAX` | `160` |  | bytes | Longest address of an app page (http://localhost:&lt;port>/&lt;page>?&lt;query>), with its NUL |
| `APP_PATH_MAX` | `520` |  | bytes | Longest file path the app host builds (browser, profile, IG executable, settings), with its NUL |
| `APP_CMDLINE_MAX` | `4096` |  | bytes | Longest command line the app host starts (browser or image generator), with its NUL |
| `APP_LAUNCHER_W` | `820` |  |  | Width of the launcher window, px |
| `APP_LAUNCHER_H` | `860` |  |  | Height of the launcher window, px |
| `APP_LAUNCHER_MARGIN` | `2` |  |  | The launcher window is centred: (monitor size - window size) / APP_LAUNCHER_MARGIN from the monitor's corner, count |
| `APP_TAG_TIMEOUT_S` | `30.0` |  | s | How long the app host looks for a new app window to give it the AZOS taskbar identity |
| `APP_TAG_POLL_S` | `0.25` |  | s | Period of the search for new app windows while one is awaited |
| `APP_TAG_PENDING` | `8` |  |  | App windows awaited at once, count |
| `APP_AUMID` | `"Azouz2K21.AZOS"` |  |  | Application User Model ID of the AZOS Start-menu shortcut and of the app windows, so the taskbar groups them under the pinned AZOS entry (tools/app/install.ps1 uses the same) |
| `APP_WINDOW_CLASS` | `"Chrome_WidgetWin_1"` |  |  | Window class of a Chromium (Edge, Chrome) top-level window: only such windows are tagged or raised |
| `APP_PROFILE_DIR` | `"AZOS\\browser"` |  |  | Browser profile of the app windows, under %LOCALAPPDATA%: the user's own browser profile is left alone, and the windows open without tabs, address bar or first-run pages |
| `APP_ENV_PROFILE` | `"AZOS_BROWSER_PROFILE"` |  |  | Environment variable that gives another browser profile folder (tests) |
| `APP_ENV_BROWSER` | `"AZOS_BROWSER"` |  |  | Environment variable that names the browser executable (Edge or Chrome) to use |
| `APP_SETTINGS_FILE` | `"app_settings.json"` |  |  | The app settings, in the ground station folder next to local_config.json (gitignored) |
| `APP_INSTANCE_FILE` | `"sitl_instance.json"` |  |  | The running simulator's process ID and port, next to its NVM folder (beside geo_origin.cfg), for the Start-menu starter; removed when the simulator stops |
| `APP_PORT_FIRST` | `8090` |  |  | First HTTP port the simulator started by the AZOS app (--app) tries when --port is not given |
| `APP_PORT_COUNT` | `10` |  |  | HTTP ports tried by the simulator started by the AZOS app, from APP_PORT_FIRST up (8090 to 8099); tools/app/azos_app.pyw looks for a running simulator on 8080 to 8099, count |
| `APP_FILE_MAX` | `2048` |  | bytes | Largest settings file read |
| `APP_JSON_MAX` | `3072` |  | bytes | Largest "app" object of the status message (settings, monitors, IG process) |
| `APP_MSG_MAX` | `200` |  | bytes | Longest last-action message of the app host shown by the launcher |
| `APP_MONITORS_MAX` | `8` |  |  | Monitors listed; a monitor number is 1 to this, count |
| `APP_MONITOR_POLL_S` | `5.0` |  | s | Period of the monitor enumeration (a monitor plugged in or out appears in the list) |
| `APP_DECIMAL` | `10` |  |  | Base of the numbers in monitor device names and command arguments |
| `APP_CIGI_PORT_DEFAULT` | `47100` |  |  | UDP port the IG listens on for CIGI when started by the app (CigiPort in the IG's DefaultGame.ini) |
| `APP_PORT_MAX` | `65535` |  |  | Highest UDP or TCP port number |
| `APP_IG_HOST` | `"127.0.0.1"` |  |  | Address the simulator sends CIGI to after starting the IG on this computer |
| `APP_ENV_IG_PACKAGE` | `"AZOS_IG_PACKAGE"` |  |  | Environment variable of the packaged IG folder (as ig/unreal/run_ig.bat) |
| `APP_IG_PACKAGE_DEFAULT` | `"D:\\AzosIG\\package"` |  |  | Packaged IG folder when AZOS_IG_PACKAGE is not set (ig/unreal/build.ps1, run_ig.bat) |
| `APP_IG_PACKAGE_EXE` | `"Windows\\AzosIG.exe"` |  |  | The packaged IG's executable in its folder |
| `APP_IG_PACKAGE_USER` | `"user"` |  |  | The packaged IG's user folder (-userdir) in its folder, as run_ig.bat |
| `APP_ENV_UE_DIR` | `"AZOS_UE_DIR"` |  |  | Environment variable of the Unreal Engine folder (as run_ig.bat) |
| `APP_UE_DIR_DEFAULT` | `"D:\\Epic Games\\UE_5.8"` |  |  | Unreal Engine folder when AZOS_UE_DIR is not set |
| `APP_UE_EDITOR_EXE` | `"Engine\\Binaries\\Win64\\UnrealEditor.exe"` |  |  | The editor executable in the engine folder (the IG runs in its game mode, -game) |
| `APP_ENV_WORK_DIR` | `"AZOS_WORK_DIR"` |  |  | Environment variable of the IG's work folder (caches, project user folder; as run_ig.bat) |
| `APP_WORK_DIR_DEFAULT` | `"D:\\AzosIG"` |  |  | IG work folder when AZOS_WORK_DIR is not set (ig/unreal/setup.ps1) |
| `APP_UPROJECT` | `"ig\\unreal\\AzosIG\\AzosIG.uproject"` |  |  | The IG's Unreal project in the repository |
| `APP_QUIT_LINGER_S` | `0.5` |  | s | After app quit, how long the simulator keeps serving so the app windows get the quit message before it stops |
| `APP_ORPHAN_QUIT_S` | `120.0` |  | s | A simulator started by the AZOS app quits after this long with no window, no ground station and no IG |

#### `sim/app_tables.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `APP_WORLD_NAMES` | `3` |  |  | Worlds the IG may be started with |

#### `sim/aural.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `LEVEL_CAUTION` | `((uint8_t)CAS_CAUTION)` |  |  | The level of a caution as the flight computers number it (fcs_cas_level_t) |

#### `sim/aural_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `AURAL_REPEAT_S` | `5.0` |  | s | A warning not yet acknowledged sounds again after this time |
| `AURAL_GAP_S` | `2.5` |  | s | Shortest time from one alert to the next, so that they do not talk over each other |
| `AURAL_MSG_MAX` | `128u` |  |  | Message numbers the sequencer tracks (the flight computers' CAS_COUNT must be below), count |
| `AURAL_BITS_PER_WORD` | `32u` |  | bits | Bits in one word of the sounded-caution set |
| `AURAL_MSG_WORDS` | `(AURAL_MSG_MAX / AURAL_BITS_PER_WORD)` | `4` |  | Words of the sounded-caution set, count |

#### `sim/bcu_host_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `BCUH_TICKS_PER_FRAME` | `8u` |  |  | Simulator steps per frame of the backup control unit, steps |
| `BCUH_RESET_HOLD_S` | `1.0` |  | s | Time the BACKUP RESET button stays pressed after the "bcu reset" command |
| `BCUH_SEED` | `0xBC01u` | `48129` |  | Seed of the unit's sensor errors |
| `BCUH_ROUND` | `0.5` |  |  | Rounding to the nearest count |
| `BCUH_GYRO_BIAS_DPS` | `0.2` |  | deg/s | Bias of a backup rate gyro, 1 sigma |
| `BCUH_GYRO_NOISE_DPS` | `0.05` |  | deg/s | Noise of a backup rate gyro per sample, 1 sigma |
| `BCUH_INCEPT_OFFSET` | `0.003` |  |  | Offset of a backup inceptor sensor, of full travel, 1 sigma |
| `BCUH_INCEPT_NOISE` | `0.0005` |  |  | Noise of a backup inceptor sensor per sample, of full travel, 1 sigma |
| `BCUH_GYRO_FAIL_STATUS` | `1u` |  |  | Status word of the gyro unit with the injected failure |

#### `sim/bit_json.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `N_OF(a)` | `(sizeof(a) / sizeof((a)[0]))` |  |  | Number of elements of an array |

#### `sim/bit_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `BIT_FAULTS_MAX` | `96u` |  |  | FCS faults (code and detail) tracked per lane since the simulator started |
| `BIT_BUS_RECS` | `8u` |  |  | Latest bus CBIT fault records of each lane in the status message |
| `BIT_FCS_CODES` | `512u` |  |  | FCS fault codes looked up for the name catalogue |
| `BIT_STATUS_MAX` | `49152u` |  |  | Bytes of the "bit" object of the status message |
| `BIT_CONFIG_MAX` | `12288u` |  |  | Bytes of the {"type":"bit_config"} message |

#### `sim/cam_render.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `CAM_N_OF(a)` | `(sizeof(a) / sizeof((a)[0]))` |  |  |  |

#### `sim/camera.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `CAM_N_OF(a)` | `(sizeof(a) / sizeof((a)[0]))` |  |  |  |
| `CAM_ROW_UNITS` | `((CAM_H + CAM_ROWS_PER_STEP - 1) / CAM_ROWS_PER_STEP)` | `34` |  | Pieces of work of one frame: for each camera its preparation and its rows, then the finish |
| `CAM_EYE_UNITS` | `(1 + CAM_ROW_UNITS)` | `35` |  | Pieces of work of one frame: for each camera its preparation and its rows, then the finish |
| `CAM_UNITS` | `(CAM_EYES * CAM_EYE_UNITS + 1)` |  |  | Pieces of work of one frame: for each camera its preparation and its rows, then the finish |

#### `sim/camera_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `CAM_W` | `480` |  |  | Width of each camera's picture, px |
| `CAM_H` | `270` |  |  | Height of each camera's picture, px |
| `CAM_F_PX` | `500.0` |  |  | Nominal focal length of both cameras, px |
| `CAM_BASELINE_M` | `2.0` |  | m | Distance between the two cameras |
| `CAM_POS_X_M` | `2.0` |  | m | Cameras ahead of the reference point, body x |
| `CAM_POS_Z_M` | `0.9` |  | m | Cameras below the reference point, body z (down positive) |
| `CAM_TILT_DEG` | `3.0` |  | deg | Optical axes below the body x axis |
| `CAM_BUFFERS` | `2` |  |  | Frames held: the one delivered and the one in work, count |
| `CAM_LENS_FX` | `{ 500.0, 501.2 }` |  |  | Focal length along x of each camera, px |
| `CAM_LENS_FY` | `{ 500.0, 501.2 }` |  |  | Focal length along y of each camera, px |
| `CAM_LENS_CX` | `{ 241.3, 237.4 }` |  |  | Principal point x of each camera (the middle of the picture is 239.5), px |
| `CAM_LENS_CY` | `{ 133.3, 135.4 }` |  |  | Principal point y of each camera (the middle of the picture is 134.5), px |
| `CAM_LENS_K1` | `{ -0.120, -0.118 }` |  |  | Radial distortion k1 of each camera (on the squared radius) |
| `CAM_LENS_K2` | `{ 0.030, 0.029 }` |  |  | Radial distortion k2 of each camera (on the fourth power of the radius) |
| `CAM_LENS_P1` | `{ 0.0004, -0.0003 }` |  |  | Tangential distortion p1 of each camera |
| `CAM_LENS_P2` | `{ -0.0002, 0.0005 }` |  |  | Tangential distortion p2 of each camera |
| `CAM_MOUNT_RX_DEG` | `{ 0.0, -0.10 }` |  | deg | Mounting error of each camera about its x axis (right): the picture moves up or down |
| `CAM_MOUNT_RY_DEG` | `{ 0.0, 0.15 }` |  | deg | Mounting error of each camera about its y axis (down): the picture moves sideways |
| `CAM_MOUNT_RZ_DEG` | `{ 0.0, 0.08 }` |  | deg | Mounting error of each camera about its optical axis |
| `CAM_UNDIST_ITER` | `12` |  |  | Fixed-point steps that invert the lens distortion for the ray table, count |
| `CAM_VIGNETTE` | `0.25` |  |  | Vignetting: the light at a pixel is 1 / (1 + CAM_VIGNETTE r^2)^2 of that on the axis, r the tangent of the ray's angle |
| `CAM_SHIFT_DEG` | `0.5` |  | deg | Turn of a camera about its x and y axes with the failure shift (knocked out of alignment) |
| `CAM_PERIOD_STEPS` | `160u` |  |  | Simulation steps between two exposures (160 steps: 10 frames a second), steps |
| `CAM_LATENCY_STEPS` | `96u` |  |  | Simulation steps from the exposure to the delivery of the frame (96 steps: 60 ms), steps |
| `CAM_ROWS_PER_STEP` | `8` |  |  | Rows of one camera drawn in one simulation step, rows |
| `CAM_DN_LEVELS` | `256` |  |  | Grey levels of a pixel (8 bits), count |
| `CAM_BLACK_DN` | `4.0` |  |  | Black level: grey level of a pixel without light, DN |
| `CAM_DN_PER_E` | `0.0255` |  |  | Grey levels per electron at gain 1, DN/e- |
| `CAM_READ_NOISE_E` | `3.0` |  |  | Read noise of a pixel, e- |
| `CAM_DN_PER_MS` | `900.0` |  | ms | Grey levels per millisecond of exposure at gain 1 for unit radiance (a white surface lying in the light of a clear noon), DN/ms |
| `CAM_EXP_MIN_MS` | `0.02` |  | ms | Shortest exposure time |
| `CAM_EXP_MAX_MS` | `8.0` |  | ms | Longest exposure time |
| `CAM_GAIN_MAX` | `16.0` |  |  | Largest analogue gain (24 dB) |
| `CAM_AE_TARGET_DN` | `90.0` |  |  | Mean grey level above black the automatic exposure aims at, DN |
| `CAM_AE_RATE` | `0.5` |  |  | Share of the exposure error (in stops) corrected from one frame to the next |
| `CAM_AE_START_RAD` | `0.25` |  |  | Mean radiance the exposure of the first frame is set for |
| `CAM_AE_MEAN_MIN` | `0.5` |  |  | Smallest mean grey level the automatic exposure divides by (a black picture), DN |
| `CAM_ILLUM_MIN` | `1.0e-9` |  |  | Smallest light the exposure of the first frame is worked out for |
| `CAM_NOISE_SEED` | `20261201uLL` |  |  | Seed of the pixel noise and of the rain streaks |
| `CAM_GAUSS_LUT` | `4096` |  |  | Standard normal numbers in the pixel noise table, count |
| `CAM_GAUSS_DROP` | `20` |  | bits | Low bits dropped from the 32-bit random number that picks an entry of the noise table |
| `CAM_NOISE_SCALE_MAX` | `10.0` |  |  | Largest noise scale of the command cam noise |
| `CAM_BLIND_T` | `0.03` |  |  | Share of the scene a blinded camera still sees (failure blind) |
| `CAM_BLIND_L` | `2.0` |  |  | Radiance of the veil over the picture of a blinded camera |
| `CAM_SUN_LAT_DEG` | `47.0` |  | deg | Latitude for the sun's path |
| `CAM_SUN_DEC_DEG` | `15.0` |  | deg | Declination of the sun (early May) |
| `CAM_NOON_H` | `12.0` |  |  | Local solar time of the sun's highest point, h |
| `CAM_DEG_PER_H` | `15.0` |  | deg/h | Hour angle the sun moves in one hour |
| `CAM_LUX_EL_DEG` | `{ -18.0, -12.0, -6.0, 0.0, 6.0, 20.0, 60.0 }` |  | deg | Sun elevations of the daylight table |
| `CAM_LUX_LOG10` | `{ -3.0, -2.1, 0.53, 2.6, 4.0, 4.7, 5.0 }` |  |  | Decimal logarithm of the light on the ground at each elevation of CAM_LUX_EL_DEG, log10(lx) |
| `CAM_TEN` | `10.0` |  |  | Base of the decimal logarithm of the daylight table |
| `CAM_CLOUD_DIM` | `0.7` |  |  | Share of the daylight a full cloud cover takes away |
| `CAM_RAIN_DIM` | `0.5` |  |  | Share of the daylight the heaviest rain takes away |
| `CAM_DIRECT_MAX` | `0.8` |  |  | Sun's share of the light on the ground on a clear day with a high sun (the rest comes from the sky) |
| `CAM_DIRECT_EL_DEG` | `15.0` |  | deg | Sun elevation above which its share of the light is CAM_DIRECT_MAX; below, it falls smoothly to none at the horizon |
| `CAM_SUN_SIN_MIN` | `0.1` |  |  | Smallest sine of the sun's elevation in the light on a wall (a sun on the horizon) |
| `CAM_KOSCHMIEDER` | `3.912` |  |  | Extinction times visibility: the contrast of a black object against the horizon falls to 2 % at the visibility |
| `CAM_VIS_MIN_M` | `10.0` |  | m | Smallest visibility the extinction is worked out for |
| `CAM_RAIN_EXT` | `0.0035` |  |  | Extinction added by the heaviest rain (rain 1): a visibility of 1100 m in the rain alone, 1/m |
| `CAM_RAIN_STREAKS` | `220.0` |  |  | Rain streaks in one picture in the heaviest rain, count |
| `CAM_RAIN_LEN_MIN` | `4` |  |  | Shortest rain streak, px |
| `CAM_RAIN_LEN_RANGE` | `10.0` |  |  | Spread of the rain streak lengths above the shortest, px |
| `CAM_RAIN_STREAK_DN` | `22.0` |  |  | Grey levels a streak adds in the heaviest rain, DN |
| `CAM_CLOUD_MIN_COVER` | `0.02` |  |  | Cloud cover below which no cloud layer is drawn |
| `CAM_CLOUD_IN_COVER` | `0.5` |  |  | Cloud cover from which an aircraft above the cloud base is in cloud |
| `CAM_CLOUD_VIS_M` | `80.0` |  | m | Visibility inside cloud |
| `CAM_CLOUD_TEXEL_M` | `24.0` |  | m | Size of a texel of the cloud layer's texture (it repeats every 6 km) |
| `CAM_CLOUD_COVER` | `{ 0.0, 0.1, 0.25, 0.5, 0.75, 0.9, 1.0 }` |  |  | Cloud covers of the cloud threshold table |
| `CAM_CLOUD_THR` | `{ 3.5, 1.28, 0.674, 0.0, -0.674, -1.28, -3.5 }` |  |  | Value of the cloud texture (in standard deviations) above which there is cloud, at each cover of CAM_CLOUD_COVER |
| `CAM_CLOUD_SOFT` | `0.5` |  |  | Width of the texture values over which a cloud's edge fades |
| `CAM_SKY_HOR` | `0.30` |  |  | Radiance of a clear sky at the horizon (1: a white surface lying in the light on the ground); the radiance at the horizon is also the colour of haze and fog |
| `CAM_SKY_ZEN` | `0.12` |  |  | Radiance of a clear sky overhead |
| `CAM_SKY_OVERCAST` | `0.43` |  |  | Radiance of the sky under a full cloud cover at the horizon and between the clouds; with the cover the sky goes from the clear values to this one |
| `CAM_SKY_K` | `0.15` |  |  | Sine of the elevation at which the sky is halfway from the horizon's radiance to the zenith's |
| `CAM_CLOUD_L` | `0.60` |  |  | Radiance of the base of scattered cloud |
| `CAM_CLOUD_L_OVERCAST` | `1.0` |  |  | Radiance of the base of a full cloud cover, seen from below |
| `CAM_HAZE_DEPTH_M` | `300.0` |  | m | Depth of the hazy layer of air over the aircraft through which the sky is seen |
| `CAM_GLARE_K` | `24.0` |  |  | Radiance of the sun's disc as the lens spreads it, times the sun's share of the light |
| `CAM_GLARE_A0` | `1.5e-4` |  |  | 1 - cosine of the angle from the sun at which the glare is half the disc's (1 deg) |
| `CAM_GLARE_MAX_DEG` | `75.0` |  | deg | Angle between the sun and the optical axis beyond which no glare is drawn (the sun is behind the lens hood) |
| `CAM_FAR_M` | `40000.0` |  | m | Farthest terrain drawn |
| `CAM_FAR_VIS` | `2.0` |  |  | Visibilities beyond which terrain is not drawn (0.04 % of its contrast is left) |
| `CAM_FOG_LUT` | `1024` |  |  | Steps of the table of exp(-x), count |
| `CAM_FOG_X_MAX` | `12.0` |  |  | Extinction lengths at the end of the table of exp(-x): 6e-6 of the light is left |
| `CAM_LUT_GUARD` | `2` |  |  | Entries after the last step of a table, read when blending at its end, count |
| `CAM_FOG_SKIP` | `0.004` |  |  | Share of the light left below which the ground's texture is not worked out (under one grey level) |
| `CAM_TEX_SIZE` | `256` |  |  | Side of the fractal texture (a power of two); it repeats after that many texels, texels |
| `CAM_TEX_LEVELS` | `7` |  |  | Levels of the texture: each half the side of the one before (256 down to 4 texels), count |
| `CAM_TEX_TEXELS` | `(CAM_TEX_SIZE * CAM_TEX_SIZE * 2)` | `131072` |  | Storage of the texture with its coarser levels (4/3 of the finest, rounded up), texels |
| `CAM_TEX_OCTAVES` | `7` |  |  | Octaves of value noise in the texture: 2, 4 .. 128 lattice cells across it, count |
| `CAM_TEX_CELLS0` | `2` |  |  | Lattice cells across the texture in its coarsest octave, count |
| `CAM_TEX_LACUNARITY` | `2` |  |  | Ratio of the lattice of one octave to the one before |
| `CAM_TEX_PERSIST` | `0.8` |  |  | Amplitude of one octave relative to the one before |
| `CAM_TEX_SEED` | `7919uLL` |  |  | Seed of the texture's lattice values and of the panel brightness table |
| `CAM_TEX_TEXEL_M` | `0.25` |  | m | Size of a texel of the fine texture on the ground and on concrete (it repeats every 64 m) |
| `CAM_MACRO_TEXEL_M` | `6.0` |  | m | Size of a texel of the coarse ground texture: fields and patches (it repeats every 1.5 km) |
| `CAM_GROUND_ALBEDO` | `0.22` |  |  | Mean albedo of the ground |
| `CAM_GROUND_TEX` | `0.22` |  |  | Contrast of the fine ground texture (standard deviation relative to the mean) |
| `CAM_GROUND_MACRO` | `0.30` |  |  | Contrast of the coarse ground texture |
| `CAM_CONCRETE_ALBEDO` | `0.50` |  |  | Mean albedo of an obstacle's concrete |
| `CAM_CONCRETE_TEX` | `0.10` |  |  | Contrast of the concrete's texture |
| `CAM_ALBEDO_MIN` | `0.02` |  |  | Smallest albedo after the textures |
| `CAM_PANEL_W_M` | `8.0` |  | m | Width of a concrete panel |
| `CAM_PANEL_H_M` | `4.0` |  | m | Height of a concrete panel (a storey) |
| `CAM_PANEL_VAR` | `0.08` |  |  | Largest difference of a panel's albedo from the mean (each panel is a little lighter or darker) |
| `CAM_PANEL_LUT` | `256u` |  |  | Entries of the panel brightness table, count |
| `CAM_HASH_A` | `73u` |  |  | Multiplier of the panel's column in the index of the panel brightness table (a prime) |
| `CAM_HASH_B` | `151u` |  |  | Multiplier of the panel's row in that index (a prime) |
| `CAM_HASH_C` | `31u` |  |  | Multiplier of the obstacle's number in that index (a prime) |
| `CAM_JOINT_W_M` | `0.15` |  | m | Width of the joints between panels |
| `CAM_JOINT_DARK` | `0.5` |  |  | Share of the light a joint takes away |
| `CAM_FACE_SHIFT_M` | `37.3` |  | m | Shift of the texture from one face of an obstacle to the next, so that no two faces look the same |
| `CAM_OBST_SHIFT_M` | `11.7` |  | m | Shift of the texture from one obstacle to the next |
| `CAM_FACE_DIRECT_MAX` | `3.0` |  |  | Largest light of the sun on a wall relative to its light on the ground (a low sun facing the wall) |
| `CAM_FACE_SKY` | `0.5` |  |  | Share of the sky's light a wall receives (it sees half the sky) |
| `CAM_FACE_BOUNCE` | `0.11` |  |  | Light the ground throws back on a wall or under a roof, relative to the light on the ground (half the ground's albedo) |
| `CAM_INC_MIN` | `0.05` |  |  | Smallest cosine of incidence when the size a pixel covers on a surface is worked out (3 deg from grazing) |
| `CAM_HALF` | `0.5` |  |  | Half: half a pixel, the middle of two values, half the baseline |
| `CAM_QUARTER` | `0.25` |  |  | A quarter: the mean of 2 x 2 texels |
| `CAM_TWO` | `2.0` |  |  | Two: the tangential terms of the Brown-Conrady model, the smoothstep 3 t^2 - 2 t^3, a full size from a half size |
| `CAM_HERMITE_3` | `3.0` |  |  | Three: the smoothstep 3 t^2 - 2 t^3 |
| `CAM_NEAR_M` | `0.2` |  | m | Nearest distance along the optical axis at which anything is drawn |
| `CAM_T_SKY` | `1.0e9` |  | m | Distance that stands for the sky in the depth map |
| `CAM_DIR_EPS` | `1.0e-6` |  |  | Component of a ray's direction below which the ray runs along a surface |
| `CAM_ROT_EPS` | `1.0e-12` |  | rad | Rotation vector shorter than which no rotation is applied |
| `CAM_LAYERS` | `2` |  |  | Obstacle surfaces kept for each pixel: the nearest and the next (seen beside the first's edge), count |
| `CAM_BOX_CORNERS` | `8` |  |  | Corners of an obstacle's box, count |
| `CAM_CORNER_U` | `1` |  |  | Bit of a corner's number: at the far end of the length |
| `CAM_CORNER_V` | `2` |  | V | Bit of a corner's number: at the far side of the width |
| `CAM_CORNER_Z` | `4` |  |  | Bit of a corner's number: at the top |
| `CAM_BBOX_PAD_PX` | `2.0` |  |  | Pixels added round the corners of an obstacle in the picture (its edges bow between the corners through the lens), px |
| `CAM_FINE_PX` | `3.0` |  |  | Apparent size below which an obstacle is searched between the pixel centres, px |
| `CAM_FINE_SUB` | `4` |  |  | Places per pixel at which an obstacle thinner than a pixel is searched, count |
| `CAM_EDGE_ITER` | `6` |  |  | Halvings that find where an obstacle's outline crosses a row: 1/64 pixel, count |
| `CAM_LVL_NU` | `384` |  |  | Most columns of the terrain map, count |
| `CAM_LVL_NV` | `288` |  |  | Most rows of the terrain map, count |
| `CAM_LVL_F_PX` | `250.0` |  |  | Columns and rows of the terrain map per unit tangent: half the cameras' focal length, px |
| `CAM_LVL_CELL` | `2` |  |  | Points of a cell of the terrain map along one axis (and of a step between two neighbours), count |
| `CAM_LVL_BORDER_STEP` | `16` |  |  | Pixels between the border rays that size the terrain map, px |
| `CAM_LVL_DX_MIN` | `0.05` |  |  | Smallest forward component of a ray on the terrain map (87 deg from the heading) |
| `CAM_LVL_STEP_MIN_M` | `1.0` |  | m | Shortest step of the march over the terrain, and its first distance |
| `CAM_LVL_STEP_REL` | `0.04` |  |  | Step of the march over the terrain as a share of the distance |
| `CAM_LVL_EDGE` | `0.25` |  |  | Relative difference of two neighbours of the terrain map beyond which they are two surfaces (a ridge in front of far ground) and are not blended |
| `CAM_STREAM_MAGIC` | `"AZCM"` |  |  | First four bytes of a picture message |
| `CAM_STREAM_VERSION` | `1` |  |  | Layout of the picture message |
| `CAM_STREAM_HEAD` | `32` |  | bytes | Bytes of the picture message before the grey levels |
| `CAM_STREAM_F_VALID` | `0x1` | `1` |  | Flag of the picture message: the camera delivered a picture |
| `CAM_STREAM_F_ON` | `0x2` | `2` |  | Flag of the picture message: the cameras are switched on |
| `CAM_STREAM_BACKLOG` | `(2u * 1024u * 1024u)` | `2097152` | bytes | Unsent bytes of a watching client above which a picture is not queued for it |
| `CAM_STREAM_WATCHERS` | `8` |  |  | Clients that can watch the picture at one time, count |
| `CAM_JSON_MAX` | `640u` |  | bytes | Size of the camera JSON object of the status message |

#### `sim/cigi_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `CIGI_MAJOR_VERSION` | `3u` |  |  | Major version |
| `CIGI_MINOR_VERSION` | `3u` |  |  | Minor version 3 = CIGI 3.3 |
| `CIGI_MAGIC` | `0x8000u` | `32768` |  | Byte-swap magic number as written by the sender |
| `CIGI_MAGIC_SWAPPED` | `0x0080u` | `128` |  | The magic number read with the wrong byte order |
| `CIGI_HEADER_BYTES` | `2u` |  | bytes | Packet ID and Packet Size |
| `CIGI_US_PER_TICK` | `10u` |  | us | Microseconds per timestamp tick |
| `CIGI_COMPONENT_WORDS` | `6u` |  |  | Component Data words in a Component Control packet, count |
| `CIGI_VERSION_OFFSET` | `2u` |  | bytes | Byte of the major version in IG Control / Start of Frame |
| `CIGI_MAGIC_OFFSET` | `6u` |  | bytes | First byte of the magic number in IG Control / Start of Frame |
| `CIGI_ID_IG_CTRL` | `1u` |  |  | Packet ID of IG Control |
| `CIGI_ID_ENTITY_CTRL` | `2u` |  |  | Packet ID of Entity Control |
| `CIGI_ID_COMPONENT_CTRL` | `4u` |  |  | Packet ID of Component Control |
| `CIGI_ID_ARTPART_CTRL` | `6u` |  |  | Packet ID of Articulated Part Control |
| `CIGI_ID_RATE_CTRL` | `8u` |  |  | Packet ID of Rate Control |
| `CIGI_ID_CELESTIAL_CTRL` | `9u` |  |  | Packet ID of Celestial Sphere Control |
| `CIGI_ID_ATMOS_CTRL` | `10u` |  |  | Packet ID of Atmosphere Control |
| `CIGI_ID_WEATHER_CTRL` | `12u` |  |  | Packet ID of Weather Control |
| `CIGI_ID_VIEW_CTRL` | `16u` |  |  | Packet ID of View Control |
| `CIGI_ID_VIEW_DEF` | `21u` |  |  | Packet ID of View Definition |
| `CIGI_ID_HOT_REQ` | `24u` |  |  | Packet ID of HAT/HOT Request |
| `CIGI_ID_SOF` | `101u` |  |  | Packet ID of Start of Frame |
| `CIGI_ID_HOT_RESP` | `102u` |  |  | Packet ID of HAT/HOT Response |
| `CIGI_ID_HOT_XRESP` | `103u` |  |  | Packet ID of HAT/HOT Extended Response |
| `CIGI_ID_COLL_SEG_DEF` | `22u` |  |  | Packet ID of Collision Detection Segment Definition (host to IG) |
| `CIGI_ID_COLL_SEG_NOTIF` | `113u` |  |  | Packet ID of Collision Detection Segment Notification (IG to host) |
| `CIGI_ID_EVENT` | `116u` |  |  | Packet ID of Event Notification (IG to host) |
| `CIGI_SIZE_IG_CTRL` | `24u` |  | bytes | Size of the IG Control packet |
| `CIGI_SIZE_ENTITY_CTRL` | `48u` |  | bytes | Size of the Entity Control packet |
| `CIGI_SIZE_COMPONENT_CTRL` | `32u` |  | bytes | Size of the Component Control packet |
| `CIGI_SIZE_ARTPART_CTRL` | `32u` |  | bytes | Size of the Articulated Part Control packet |
| `CIGI_SIZE_RATE_CTRL` | `32u` |  | bytes | Size of the Rate Control packet |
| `CIGI_SIZE_CELESTIAL_CTRL` | `16u` |  | bytes | Size of the Celestial Sphere Control packet |
| `CIGI_SIZE_ATMOS_CTRL` | `32u` |  | bytes | Size of the Atmosphere Control packet |
| `CIGI_SIZE_WEATHER_CTRL` | `56u` |  | bytes | Size of the Weather Control packet |
| `CIGI_SIZE_VIEW_CTRL` | `32u` |  | bytes | Size of the View Control packet |
| `CIGI_SIZE_VIEW_DEF` | `32u` |  | bytes | Size of the View Definition packet |
| `CIGI_SIZE_HOT_REQ` | `32u` |  | bytes | Size of the HAT/HOT Request packet |
| `CIGI_SIZE_SOF` | `24u` |  | bytes | Size of the Start of Frame packet |
| `CIGI_SIZE_HOT_RESP` | `16u` |  | bytes | Size of the HAT/HOT Response packet |
| `CIGI_SIZE_HOT_XRESP` | `40u` |  | bytes | Size of the HAT/HOT Extended Response packet |
| `CIGI_SIZE_COLL_SEG_DEF` | `40u` |  | bytes | Size of the Collision Detection Segment Definition packet |
| `CIGI_SIZE_COLL_SEG_NOTIF` | `16u` |  | bytes | Size of the Collision Detection Segment Notification packet |
| `CIGI_SIZE_EVENT` | `16u` |  | bytes | Size of the Event Notification packet |
| `CIGI_EVENT_WORDS` | `3u` |  |  | Event Data words of an Event Notification, words |
| `CIGI_BITS_PER_BYTE` | `8u` |  | bits | Bits per byte |
| `CIGI_BYTE_MASK` | `0xFFu` | `255` |  | Mask of one byte, mask |
| `CIGI_U16_BYTES` | `2u` |  | bytes | Bytes of a 16-bit field |
| `CIGI_U32_BYTES` | `4u` |  | bytes | Bytes of a 32-bit field |
| `CIGI_U64_BYTES` | `8u` |  | bytes | Bytes of a 64-bit field |
| `CIGI_U32_BITS` | `32u` |  | bits | Bits of a 32-bit field |
| `CIGI_FLAG_MASK` | `0x01u` | `1` |  | One-bit field, mask |
| `CIGI_2BIT_MASK` | `0x03u` | `3` |  | Two-bit field, mask |
| `CIGI_3BIT_MASK` | `0x07u` | `7` |  | Three-bit field, mask |
| `CIGI_4BIT_MASK` | `0x0Fu` | `15` |  | Four-bit field, mask |
| `CIGI_6BIT_MASK` | `0x3Fu` | `63` |  | Six-bit field, mask |
| `CIGI_MODE_SHIFT` | `0u` |  |  | IG Mode, 2 bits, bit |
| `CIGI_TSVALID_SHIFT` | `2u` |  |  | Timestamp Valid, bit |
| `CIGI_IGC_EXTRAP_SHIFT` | `3u` |  |  | IG Control: Extrapolation/Interpolation Enable, bit |
| `CIGI_SOF_ERM_SHIFT` | `3u` |  |  | Start of Frame: Earth Reference Model, bit |
| `CIGI_MINOR_SHIFT` | `4u` |  |  | Minor Version, 4 bits, bit |
| `CIGI_ENT_STATE_SHIFT` | `0u` |  |  | Entity State, 2 bits, bit |
| `CIGI_ENT_ATTACH_SHIFT` | `2u` |  |  | Entity Control: Attach State, bit |
| `CIGI_ENT_COLLISION_SHIFT` | `3u` |  |  | Entity Control: Collision Detection Enable, bit |
| `CIGI_ENT_INHERIT_SHIFT` | `4u` |  |  | Entity Control: Inherit Alpha, bit |
| `CIGI_ENT_CLAMP_SHIFT` | `5u` |  |  | Ground/Ocean Clamp, 2 bits, bit |
| `CIGI_ENT_ANIM_DIR_SHIFT` | `0u` |  |  | Entity Control byte 5, bit |
| `CIGI_ENT_ANIM_LOOP_SHIFT` | `1u` |  |  | Entity Control byte 5, bit |
| `CIGI_ENT_ANIM_STATE_SHIFT` | `2u` |  |  | Animation State, 2 bits, bit |
| `CIGI_ENT_EXTRAP_SHIFT` | `4u` |  |  | Linear Extrapolation/Interpolation Enable, bit |
| `CIGI_ART_ENABLE_SHIFT` | `0u` |  |  | Articulated Part Enable, bit |
| `CIGI_ART_X_SHIFT` | `1u` |  |  | Articulated Part Control: X Offset Enable, bit |
| `CIGI_ART_Y_SHIFT` | `2u` |  |  | Articulated Part Control: Y Offset Enable, bit |
| `CIGI_ART_Z_SHIFT` | `3u` |  |  | Articulated Part Control: Z Offset Enable, bit |
| `CIGI_ART_ROLL_SHIFT` | `4u` |  |  | Articulated Part Control: Roll Enable, bit |
| `CIGI_ART_PITCH_SHIFT` | `5u` |  |  | Articulated Part Control: Pitch Enable, bit |
| `CIGI_ART_YAW_SHIFT` | `6u` |  |  | Articulated Part Control: Yaw Enable, bit |
| `CIGI_VIEW_X_SHIFT` | `0u` |  |  | View Control: X Offset Enable; the others follow, bit |
| `CIGI_VIEW_Y_SHIFT` | `1u` |  |  | View Control: Y Offset Enable, bit |
| `CIGI_VIEW_Z_SHIFT` | `2u` |  |  | View Control: Z Offset Enable, bit |
| `CIGI_VIEW_ROLL_SHIFT` | `3u` |  |  | View Control: Roll Enable, bit |
| `CIGI_VIEW_PITCH_SHIFT` | `4u` |  |  | View Control: Pitch Enable, bit |
| `CIGI_VIEW_YAW_SHIFT` | `5u` |  |  | View Control: Yaw Enable, bit |
| `CIGI_RATE_PART_SHIFT` | `0u` |  |  | Apply to Articulated Part, bit |
| `CIGI_RATE_LOCAL_SHIFT` | `1u` |  |  | Coordinate System, bit |
| `CIGI_CEL_EPHEMERIS_SHIFT` | `0u` |  |  | Celestial Sphere Control byte 4, bit |
| `CIGI_CEL_SUN_SHIFT` | `1u` |  |  | Celestial Sphere Control byte 4, bit |
| `CIGI_CEL_MOON_SHIFT` | `2u` |  |  | Celestial Sphere Control byte 4, bit |
| `CIGI_CEL_STARS_SHIFT` | `3u` |  |  | Celestial Sphere Control byte 4, bit |
| `CIGI_CEL_DATE_VALID_SHIFT` | `4u` |  |  | Celestial Sphere Control byte 4, bit |
| `CIGI_WX_ENABLE_SHIFT` | `0u` |  |  | Weather Control byte 6 and byte 7, bit |
| `CIGI_WX_SCUD_SHIFT` | `1u` |  |  | Weather Control byte 6 and byte 7, bit |
| `CIGI_WX_RANDOM_WINDS_SHIFT` | `2u` |  |  | Weather Control byte 6 and byte 7, bit |
| `CIGI_WX_LIGHTNING_SHIFT` | `3u` |  |  | Weather Control byte 6 and byte 7, bit |
| `CIGI_WX_CLOUD_TYPE_SHIFT` | `4u` |  |  | Cloud Type, 4 bits, bit |
| `CIGI_WX_SCOPE_SHIFT` | `0u` |  |  | Scope, 2 bits, bit |
| `CIGI_WX_SEVERITY_SHIFT` | `2u` |  |  | Severity, 3 bits, bit |
| `CIGI_VDEF_NEAR_SHIFT` | `0u` |  |  | View Definition byte 5 and byte 6, bit |
| `CIGI_VDEF_FAR_SHIFT` | `1u` |  |  | View Definition byte 5 and byte 6, bit |
| `CIGI_VDEF_LEFT_SHIFT` | `2u` |  |  | View Definition byte 5 and byte 6, bit |
| `CIGI_VDEF_RIGHT_SHIFT` | `3u` |  |  | View Definition byte 5 and byte 6, bit |
| `CIGI_VDEF_TOP_SHIFT` | `4u` |  |  | View Definition byte 5 and byte 6, bit |
| `CIGI_VDEF_BOTTOM_SHIFT` | `5u` |  |  | View Definition byte 5 and byte 6, bit |
| `CIGI_VDEF_MIRROR_SHIFT` | `6u` |  |  | Mirror Mode, 2 bits, bit |
| `CIGI_VDEF_PIXREP_SHIFT` | `0u` |  |  | Pixel Replication Mode, 3 bits, bit |
| `CIGI_VDEF_PROJ_SHIFT` | `3u` |  |  | Projection Type, bit |
| `CIGI_VDEF_REORDER_SHIFT` | `4u` |  |  | Reorder, bit |
| `CIGI_VDEF_TYPE_SHIFT` | `5u` |  |  | View Type, 3 bits, bit |
| `CIGI_HOTQ_TYPE_SHIFT` | `0u` |  |  | Request Type, 2 bits, bit |
| `CIGI_HOTQ_COORD_SHIFT` | `2u` |  |  | Coordinate System, bit |
| `CIGI_HOTR_VALID_SHIFT` | `0u` |  |  | HAT/HOT Response byte 4 and HAT/HOT Extended Response byte 4, bit |
| `CIGI_HOTR_TYPE_SHIFT` | `1u` |  |  | Response Type, bit |
| `CIGI_HOTR_LSN_SHIFT` | `4u` |  |  | Host Frame Number LSN, 4 bits, bit |
| `CIGI_IG_MODE_OPERATE` | `1u` |  |  | IG Mode value Operate |
| `CIGI_ENTITY_ACTIVE` | `1u` |  |  | Entity State value Active |
| `CIGI_ENTITY_DESTROYED` | `2u` |  |  | Entity State value Destroyed: the IG removes the entity |
| `CIGI_CLAMP_NON_CONFORMAL` | `1u` |  |  | Ground/Ocean Clamp value Non-Conformal: the IG puts the entity on its terrain, attitude as sent |
| `CIGI_HOT_TYPE_HOT` | `1u` |  |  | HAT/HOT Request Type value HOT |
| `CIGI_HOT_TYPE_EXTENDED` | `2u` |  |  | HAT/HOT Request Type value Extended |
| `CIGI_HOT_COORD_GEODETIC` | `0u` |  |  | HAT/HOT Request Coordinate System value Geodetic |
| `CIGI_HOT_COORD_ENTITY` | `1u` |  |  | HAT/HOT Request Coordinate System value Entity |
| `CIGI_CLASS_ENTITY` | `0u` |  |  | Component Class value Entity |
| `CIGI_CLASS_VIEW` | `1u` |  |  | Component Class value View |
| `CIGI_CLASS_SYSTEM` | `13u` |  |  | Component Class value System |
| `CIGI_LAYER_CLOUD1` | `1u` |  |  | Weather layer identifier Cloud 1 |
| `CIGI_LAYER_RAIN` | `4u` |  |  | Weather layer identifier Rain |
| `CIGI_CLOUD_NONE` | `0u` |  |  | Cloud Type value None |
| `CIGI_CLOUD_CUMULONIMBUS` | `6u` |  |  | Cloud Type value Cumulonimbus |
| `CIGI_CLOUD_CUMULUS` | `7u` |  |  | Cloud Type value Cumulus |
| `CIGI_CLOUD_NIMBOSTRATUS` | `8u` |  |  | Cloud Type value Nimbostratus |
| `CIGI_CLOUD_STRATOCUMULUS` | `9u` |  |  | Cloud Type value Stratocumulus |
| `CIGI_CLOUD_STRATUS` | `10u` |  |  | Cloud Type value Stratus |
| `CIGI_SCOPE_GLOBAL` | `0u` |  |  | Weather Scope value Global |
| `CIGI_SEVERITY_MAX` | `5u` |  |  | Largest weather Severity |
| `CIGI_DATE_MONTH_SCALE` | `1000000u` |  |  | Date = month x 1000000 + day x 10000 + year: weight of the month |
| `CIGI_DATE_DAY_SCALE` | `10000u` |  |  | Weight of the day in the Date |

#### `sim/commands.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `N_OF(a)` | `((int)(sizeof(a) / sizeof((a)[0])))` |  |  | Number of elements of an array |

#### `sim/commands_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `CMD_LINE_MAX` | `512` |  | bytes | Longest command line the interpreter takes, with its terminating NUL (longer text is cut) |
| `CMD_TOKENS_MAX` | `16` |  |  | Most words of a command (more are ignored), count |
| `CMD_ARG1` | `2` |  |  | Position of the first argument, after the verb and its object (`sel hdg &lt;deg>`, `env wind &lt;from> ...`) |
| `CMD_ARG2` | `(CMD_ARG1 + 1)` | `3` |  | Position of the second argument |
| `CMD_ARG3` | `(CMD_ARG2 + 1)` | `4` |  | Position of the third argument |
| `CMD_WORDS_NOARG` | `(CMD_ARG1)` | `2` |  | Words of a command with a verb and an object only (`fault clear`, `sim pause`), count |
| `CMD_WORDS_1ARG` | `(CMD_ARG2)` | `3` |  | Words of a command with one argument after its object, count |
| `CMD_WORDS_2ARG` | `(CMD_ARG3)` | `4` |  | Words of a command with two arguments after its object, count |
| `CMD_WORDS_3ARG` | `(CMD_ARG3 + 1)` | `5` |  | Words of a command with three arguments after its object, count |
| `CMD_TIME_TEXT` | `32` |  | bytes | Longest first time of a time window (`at T1..T2`), with its terminating NUL |
| `CMD_AT_COMMAND` | `(CMD_ARG1)` | `2` |  | Position of the first word of the timed command in `at &lt;s> &lt;command>` |
| `CMD_AT_WORDS_MIN` | `(CMD_AT_COMMAND + 1)` | `3` |  | Fewest words of an at command: at, the time and a one-word command, count |
| `CMD_ENG_NAME_DIGIT` | `3` |  |  | Position of the engine number in the words eng1 and eng2 (`sw eng1 FLY`, `fault chip eng2 on`) |
| `CMD_IN_LON` | `1` |  |  | Position of the longitudinal stick in `in &lt;lon> &lt;lat> &lt;coll> &lt;ped>` |
| `CMD_IN_LAT` | `(CMD_IN_LON + 1)` | `2` |  | Position of the lateral stick in `in` |
| `CMD_IN_COLL` | `(CMD_IN_LAT + 1)` | `3` |  | Position of the collective in `in` |
| `CMD_IN_PED` | `(CMD_IN_COLL + 1)` | `4` |  | Position of the pedals in `in` |
| `CMD_IN_WORDS` | `(CMD_IN_PED + 1)` | `5` |  | Words of an `in` command, count |
| `CMD_SEL_ALT_MIN_M` | `(-400.0)` |  | m | Lowest selected altitude (`sel alt`) |
| `CMD_SEL_ALT_MAX_M` | `6000.0` |  | m | Highest selected altitude (`sel alt`) |
| `CMD_SEL_SPD_MAX_MPS` | `75.0` |  | m/s | Highest selected speed (`sel spd`) |
| `CMD_SIM_SPEED_MIN` | `0.25` |  |  | Slowest simulation speed of `sim speed` (times real time) |
| `CMD_SIM_SPEED_MAX` | `4.0` |  |  | Fastest simulation speed of `sim speed` (times real time) |
| `CMD_FAULT_UNIT` | `(CMD_ARG1)` | `2` |  | Position of the unit, lane or engine number in `fault &lt;system> &lt;unit> &lt;mode> [value]` |
| `CMD_FAULT_MODE` | `(CMD_FAULT_UNIT + 1)` | `3` |  | Position of the failure mode in `fault &lt;system> &lt;unit> &lt;mode> [value]` |
| `CMD_FAULT_VALUE` | `(CMD_FAULT_MODE + 1)` | `4` |  | Position of the optional value in `fault &lt;system> &lt;unit> &lt;mode> [value]` |
| `CMD_FAULT_WORDS` | `(CMD_FAULT_VALUE)` | `4` |  | Words of a failure command without its value, count |
| `CMD_FAULT_WORDS_VALUE` | `(CMD_FAULT_VALUE + 1)` | `5` |  | Words of a failure command with its value, count |
| `CMD_MCE_LANE` | `(CMD_FAULT_UNIT + 1)` | `3` |  | Position of the lane in `fault mce &lt;act> &lt;lane> &lt;failure> [value]` |
| `CMD_MCE_FAILURE` | `(CMD_MCE_LANE + 1)` | `4` |  | Position of the failure in `fault mce &lt;act> &lt;lane> &lt;failure> [value]` |
| `CMD_MCE_VALUE` | `(CMD_MCE_FAILURE + 1)` | `5` |  | Position of the optional value in `fault mce &lt;act> &lt;lane> &lt;failure> [value]` |
| `CMD_MCE_WORDS` | `(CMD_MCE_VALUE)` | `5` |  | Words of an MCE failure command without its value, count |
| `CMD_MCE_WORDS_VALUE` | `(CMD_MCE_VALUE + 1)` | `6` |  | Words of an MCE failure command with its value, count |
| `CMD_FAULT_OS_TOKENS` | `(CMD_FAULT_WORDS_VALUE)` | `5` |  | Words of "fault os &lt;lane> overrun &lt;us>" and "fault os &lt;lane> stall &lt;us>", count |
| `CMD_FAULT_OS_WHAT` | `(CMD_FAULT_MODE)` | `3` |  | Position of the injection's name (trap, cpu, overrun, stall) in "fault os &lt;lane> ..." |
| `CMD_FAULT_OS_VALUE` | `(CMD_FAULT_VALUE)` | `4` |  | Position of the value in "fault os &lt;lane> &lt;what> &lt;value>" |
| `CMD_COMMON_RAMP_DEF` | `0.05` |  | 1/s | Runaway of the forward servo command of "fault common ramp" when no rate is given, half strokes per second |
| `CMD_COMMON_RAMP_MAX` | `2.0` |  | 1/s | Largest runaway rate "fault common ramp" takes |
| `CMD_FAULT_OS_MAX_US` | `1000000` |  | us | Largest processor time (overrun) or real time (stall) injected |
| `CMD_ENG_BLOWOUT_DIV` | `5u` |  | 1/s | Divisor of one second giving the length of an injected engine blow-out (1/5 s = 0.2 s of simulation steps) |
| `CMD_WIND_MAX_MPS` | `40.0` |  | m/s | Strongest mean wind (`env wind`) |
| `CMD_SHEAR_MAX` | `0.5` |  |  | Largest wind shear exponent (`env shear`, power law from 10 m) |
| `CMD_SHEAR_RATIO` | `10.0` |  |  | Ratio of the heights compared in the shear message: wind at 100 m over the wind at the 10 m reference height |
| `CMD_GUST_MAX_MPS` | `25.0` |  | m/s | Strongest gust peak (`env gust`) |
| `CMD_GUST_PERIOD_MAX_S` | `120.0` |  | s | Longest mean interval between gusts (`env gust`) |
| `CMD_VIS_MIN_M` | `50.0` |  | m | Lowest visibility (`env vis`) |
| `CMD_VIS_MAX_M` | `50000.0` |  | m | Highest visibility (`env vis`) |
| `CMD_CLOUD_BASE_MIN_M` | `30.0` |  | m | Lowest cloud base above the field (`env cloud`) |
| `CMD_CLOUD_BASE_MAX_M` | `6000.0` |  | m | Highest cloud base above the field (`env cloud`) |
| `CMD_OAT_MIN_C` | `(-50.0)` |  | degC | Lowest outside air temperature at the field (`env temp`) |
| `CMD_OAT_MAX_C` | `55.0` |  | degC | Highest outside air temperature at the field (`env temp`) |
| `CMD_MB_ARG_DIST` | `(CMD_ARG2)` | `3` |  | Position of the distance in `env microburst ahead &lt;distance m> [radius] [downdraft]` |
| `CMD_MB_OPTIONS` | `(CMD_ARG3)` | `4` |  | Position of the first optional argument (the core radius) of `env microburst` |
| `CMD_MB_OPTIONS_MAX` | `2` |  |  | Optional arguments of `env microburst`: core radius and peak downdraft, count |
| `CMD_MB_DIST_MAX_M` | `20000.0` |  | m | Farthest microburst placed ahead (`env microburst ahead`) |
| `CMD_MB_RADIUS_M` | `400.0` |  | m | Core radius of a microburst when none is given |
| `CMD_MB_RADIUS_MIN_M` | `100.0` |  | m | Smallest microburst core radius |
| `CMD_MB_RADIUS_MAX_M` | `2000.0` |  | m | Largest microburst core radius |
| `CMD_MB_SPEED_MPS` | `6.0` |  | m/s | Peak downdraft of a microburst when none is given |
| `CMD_MB_SPEED_MAX_MPS` | `25.0` |  | m/s | Strongest microburst downdraft |
| `CMD_TURN_DEG` | `360.0` |  | deg | Degrees in a full turn |
| `CMD_H_PER_DAY` | `24.0` |  |  | Hours in a day, h |
| `CMD_MIN_PER_H` | `60.0` |  |  | Minutes per hour, min/h |
| `CMD_PCT` | `100.0` |  | % | Percent in one |
| `CMD_MS_PER_S` | `1000.0` |  | ms/s | Milliseconds per second |
| `CMD_M_PER_KM` | `1000.0` |  | m/km | Metres per kilometre |
| `CMD_POINTS_PER_M` | `1000000.0` |  | m | Heights per million, for the terrain event, points/M |
| `CMD_DA_SCALE_M` | `44330.8` |  | m | Height scale of the density altitude: sea-level temperature over the lapse rate, T0 / L = 288.15 K / 0.0065 K/m |
| `CMD_DA_EXPONENT` | `0.234969` |  |  | Exponent of the density ratio in the density altitude: 1 / (g / (R L) - 1) = 1 / 4.25588 |
| `CMD_DA_SIGMA_MIN` | `0.05` |  |  | Smallest density ratio used for the density altitude |
| `CMD_TERRAIN_ERR_TEXT` | `256` |  | bytes | Size of the error text of a terrain grid that does not load |
| `CMD_GEO_NAME` | `(CMD_ARG3 + 1)` | `5` |  | Position of the first word of the name in `geo origin &lt;lat> &lt;lon> &lt;elev m> [name]` |
| `CMD_BREEZY_WIND_FROM_DEG` | `270.0` |  | deg | Preset breezy: wind direction (from) |
| `CMD_BREEZY_WIND_MPS` | `8.0` |  | m/s | Preset breezy: mean wind speed |
| `CMD_BREEZY_TURB` | `0.15` |  |  | Preset breezy: turbulence |
| `CMD_BREEZY_SHEAR` | `0.14` |  |  | Preset breezy: shear exponent |
| `CMD_GUSTY_WIND_FROM_DEG` | `250.0` |  | deg | Preset gusty: wind direction (from) |
| `CMD_GUSTY_WIND_MPS` | `12.0` |  | m/s | Preset gusty: mean wind speed |
| `CMD_GUSTY_TURB` | `0.35` |  |  | Preset gusty: turbulence |
| `CMD_GUSTY_SHEAR` | `0.14` |  |  | Preset gusty: shear exponent |
| `CMD_GUSTY_GUST_MPS` | `8.0` |  | m/s | Preset gusty: gust peak |
| `CMD_GUSTY_GUST_PERIOD_S` | `6.0` |  | s | Preset gusty: mean interval between gusts |
| `CMD_GUSTY_CLOUD_COVER` | `0.6` |  |  | Preset gusty: cloud cover |
| `CMD_GUSTY_CLOUD_BASE_M` | `900.0` |  | m | Preset gusty: cloud base above the field |
| `CMD_STORM_WIND_FROM_DEG` | `230.0` |  | deg | Preset storm: wind direction (from) |
| `CMD_STORM_WIND_MPS` | `16.0` |  | m/s | Preset storm: mean wind speed |
| `CMD_STORM_TURB` | `0.6` |  |  | Preset storm: turbulence |
| `CMD_STORM_SHEAR` | `0.16` |  |  | Preset storm: shear exponent |
| `CMD_STORM_GUST_MPS` | `10.0` |  | m/s | Preset storm: gust peak |
| `CMD_STORM_GUST_PERIOD_S` | `5.0` |  | s | Preset storm: mean interval between gusts |
| `CMD_STORM_VIS_M` | `3000.0` |  | m | Preset storm: visibility |
| `CMD_STORM_CLOUD_BASE_M` | `400.0` |  | m | Preset storm: cloud base above the field |
| `CMD_STORM_CLOUD_COVER` | `0.95` |  |  | Preset storm: cloud cover |
| `CMD_STORM_RAIN` | `0.8` |  |  | Preset storm: rain (0 .. 1) |
| `CMD_STORM_HOUR` | `17.0` |  |  | Preset storm: local time, h |
| `CMD_HOT_HIGH_OAT_C` | `30.0` |  | degC | Preset hot_high: outside air temperature at the field |
| `CMD_HOT_HIGH_ELEV_M` | `2000.0` |  | m | Preset hot_high: field elevation |
| `CMD_HOT_HIGH_WIND_FROM_DEG` | `200.0` |  | deg | Preset hot_high: wind direction (from) |
| `CMD_HOT_HIGH_WIND_MPS` | `3.0` |  | m/s | Preset hot_high: mean wind speed |
| `CMD_FOG_VIS_M` | `400.0` |  | m | Preset fog: visibility |
| `CMD_FOG_CLOUD_BASE_M` | `120.0` |  | m | Preset fog: cloud base above the field |
| `CMD_FOG_OAT_C` | `8.0` |  | degC | Preset fog: outside air temperature at the field |
| `CMD_FOG_WIND_FROM_DEG` | `90.0` |  | deg | Preset fog: wind direction (from) |
| `CMD_FOG_WIND_MPS` | `2.0` |  | m/s | Preset fog: mean wind speed |
| `CMD_FOG_HOUR` | `8.0` |  |  | Preset fog: local time, h |
| `CMD_NIGHT_HOUR` | `22.5` |  |  | Preset night: local time, h |
| `CMD_NIGHT_OAT_C` | `10.0` |  | degC | Preset night: outside air temperature at the field |
| `CMD_NIGHT_CLOUD_COVER` | `0.1` |  |  | Preset night: cloud cover |
| `CMD_COLD_OAT_C` | `(-25.0)` |  | degC | Preset cold: outside air temperature at the field |
| `CMD_COLD_WIND_FROM_DEG` | `340.0` |  | deg | Preset cold: wind direction (from) |
| `CMD_COLD_WIND_MPS` | `6.0` |  | m/s | Preset cold: mean wind speed |
| `CMD_COLD_CLOUD_COVER` | `0.3` |  |  | Preset cold: cloud cover |
| `CMD_ROTOR_RUN_NR` | `50.0` |  | % | Rotor speed above which the aircraft on the ground is put back with its rotor turning after new terrain is loaded |

#### `sim/drivetrain_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `DT_ISA_T0_K` | `PHYS_T0_K` | `288.15` |  | ISA sea-level temperature (PHYS_T0_K), K |
| `DT_C_TO_K` | `PHYS_C_TO_K` | `273.15` |  | Celsius to kelvin offset (PHYS_C_TO_K), K |
| `DT_MASS_REF_KG` | `HELI_MASS` | `2700.0` | kg | Mass with the default fuel load |
| `DT_FUEL_DEFAULT_KG` | `(DT_MAIN_CAP_KG + 2.0 * DT_SUPPLY_CAP_KG)` | `560.0` | kg | Default fuel load (full tanks) |
| `DT_ZFM_KG` | `(DT_MASS_REF_KG - DT_FUEL_DEFAULT_KG)` | `2140.0` | kg | Zero-fuel mass (crew, payload and empty aircraft) |
| `DT_MAIN_CAP_KG` | `500.0` |  | kg | Main tank capacity |
| `DT_SUPPLY_CAP_KG` | `30.0` |  | kg | Capacity of each supply tank (one per engine) |
| `DT_LOW_LEVEL_KG` | `20.0` |  | kg | Fuel in a supply tank below which its low-level switch closes |
| `DT_MAIN_UNUSABLE_KG` | `1.0` |  | kg | Fuel in the main tank below which the transfer pumps are uncovered (no delivery) |
| `DT_XFER_CAP_KGH` | `300.0` |  | kg/h | Delivery of one transfer pump (main tank to its supply tank) |
| `DT_LEAK_DEFAULT_KGH` | `150.0` |  | kg/h | Default leak rate of the main tank for "fault fuel main leak" |
| `DT_LEAK_MAX_KGH` | `2000.0` |  | kg/h | Largest leak rate accepted by the command |
| `DT_FF_MAX_KGH` | `200.0` |  | kg/h | Fuel mass flow at full fuel demand (wf = 1) |
| `DT_BOOST_PRESS_BAR` | `1.2` |  | bar gauge | Engine-inlet fuel pressure with the boost pump running and a clean filter |
| `DT_SUCTION_PRESS_BAR` | `0.25` |  | bar gauge | Engine-inlet fuel pressure with the boost pump failed (engine-driven pump suction feed) |
| `DT_SUCTION_DELTA_MIN` | `0.692` |  |  | Static pressure ratio below which suction feed cannot keep the engine fed (vapour) |
| `DT_FILTER_DP_CLEAN` | `0.05` |  | bar | Pressure drop across a clean fuel filter |
| `DT_FILTER_DP_BYPASS` | `0.45` |  | bar | Filter differential pressure at which the bypass valve opens |
| `DT_FILTER_DP_IMPENDING` | `0.35` |  | bar | Filter differential pressure that closes the impending-bypass switch |
| `DT_FILTER_CLOG_S` | `40.0` |  | s | Time for a clogging filter to go from clean to bypass |
| `DT_FUEL_PRESS_TAU_S` | `0.3` |  | s | Engine-inlet fuel pressure time constant |
| `DT_STARVE_DELAY_S` | `3.0` |  | s | Time an engine keeps running on the fuel left in its feed line after the feed stops |
| `DT_NR_MAX_FRAC` | `1.2` |  |  | Largest rotor (or N1) speed ratio used in the pump-pressure and temperature laws |
| `DT_OMEGA0` | `HELI_OMEGA0` | `41.36` | rad/s | Rotor speed at 100 % |
| `DT_PT_INERTIA` | `25.0` |  | kg m^2 | Power-turbine inertia referred to rotor speed |
| `DT_PT_DRAG_W` | `6000.0` |  | W | Power absorbed by an unloaded power turbine at 100 % (windage and bearings) |
| `DT_N2_MAX` | `160.0` |  | % | Highest power-turbine speed the model reaches |
| `DT_OIL_PRESS_PER_N1` | `4.5` |  | bar | Engine oil pressure per unit N1 (pressure at N1 100 %) |
| `DT_OIL_QTY_FULL_L` | `6.0` |  |  | Oil tank contents when full, l |
| `DT_OIL_QTY_LOW_L` | `3.0` |  |  | Oil contents below which the pump starts to draw air and pressure falls, l |
| `DT_OIL_QTY_EMPTY_L` | `1.5` |  |  | Oil contents at which the pump delivers no pressure, l |
| `DT_OIL_LEAK_LPM` | `2.0` |  |  | Default oil leak rate for "fault oil 1\|2 leak", l/min |
| `DT_OIL_LEAK_N1` | `10.0` |  | % | N1 above which the engine is turning fast enough for the leak to be pressure driven |
| `DT_OIL_T_VISC` | `100.0` |  | deg C | Oil temperature above which the pressure falls (viscosity) |
| `DT_OIL_P_TEMP_COEF` | `0.01` |  | fraction per deg C | Fall of oil pressure per deg C above DT_OIL_T_VISC |
| `DT_OIL_P_TEMP_MIN` | `0.5` |  |  | Lowest pressure fraction from the viscosity effect |
| `DT_OIL_PRESS_TAU_S` | `0.5` |  | s | Oil pressure time constant |
| `DT_OIL_T_RISE_IDLE` | `35.0` |  | deg C | Oil temperature rise above outside air at idle |
| `DT_OIL_T_RISE_POWER` | `15.0` |  | deg C | Further oil temperature rise at DT_OIL_P_REF_W of engine power |
| `DT_OIL_P_REF_W` | `250000.0` |  | W | Engine power for DT_OIL_T_RISE_POWER |
| `DT_OIL_T_IDLE_N1` | `60.0` |  | % | N1 at which the idle temperature rise is fully reached |
| `DT_OIL_T_COOLER_FAIL` | `70.0` |  | deg C | Extra oil temperature rise with the oil cooler failed ("fault oil 1\|2 hot") |
| `DT_OIL_T_DISTRESS` | `25.0` |  | deg C | Extra oil temperature rise from a distressed bearing at full distress |
| `DT_OIL_T_DRY` | `60.0` |  | deg C | Extra oil temperature rise when the oil has run out (no flow, friction heat) |
| `DT_OIL_T_TAU_S` | `120.0` |  | s | Oil temperature time constant with the engine running |
| `DT_OIL_T_TAU_COOL_S` | `900.0` |  | s | Oil temperature time constant with the engine stopped (cooling) |
| `DT_OIL_P_DRY_BAR` | `0.3` |  | bar | Oil pressure below which the bearings run dry |
| `DT_OIL_DRY_RUN_S` | `60.0` |  | s | Time a running engine survives without oil pressure before its bearings seize |
| `DT_OIL_DRY_N1` | `50.0` |  | % | N1 above which a dry engine is loaded enough to wear its bearings |
| `DT_ENG_CHIP_FAIL_S` | `900.0` |  | s | Time from a bridged engine chip detector to bearing failure if the engine is kept running |
| `DT_MGB_PRESS_BAR` | `4.0` |  | bar gauge | Main gearbox oil pressure at 100 % rotor speed |
| `DT_MGB_PRESS_LOSS` | `0.05` |  |  | Pressure fraction left after "fault oil mgb loss" (pump or leak) |
| `DT_MGB_PRESS_TAU_S` | `1.0` |  | s | Main gearbox oil pressure time constant |
| `DT_MGB_T_RISE_IDLE` | `38.0` |  | deg C | Main gearbox oil temperature rise above outside air at 100 % rotor speed, no load |
| `DT_MGB_T_RISE_POWER` | `10.0` |  | deg C | Further rise at DT_MGB_P_REF_W of transmitted power |
| `DT_MGB_P_REF_W` | `500000.0` |  | W | Transmitted power for the temperature rises |
| `DT_MGB_T_TAU_S` | `600.0` |  | s | Main gearbox oil temperature time constant with oil pressure |
| `DT_MGB_T_DRY_RISE` | `300.0` |  | deg C | Equilibrium temperature rise without oil pressure at DT_MGB_P_REF_W, added to the no-load rise |
| `DT_MGB_T_DRY_TAU_S` | `1200.0` |  | s | Main gearbox temperature time constant without oil pressure |
| `DT_MGB_T_SEIZE` | `160.0` |  | deg C | Main gearbox oil temperature at which the gearbox fails and the drive is lost |
| `DT_MGB_T_DISTRESS` | `20.0` |  | deg C | Extra main gearbox temperature rise at full bearing distress |
| `DT_MGB_CHIP_FAIL_S` | `1800.0` |  | s | Time from a bridged main gearbox chip detector to the loss of its oil pump |
| `DT_TGB_T_RISE_IDLE` | `20.0` |  | deg C | Tail gearbox oil temperature rise above outside air at 100 % rotor speed |
| `DT_TGB_T_RISE_POWER` | `15.0` |  | deg C | Further rise at DT_MGB_P_REF_W of main rotor power |
| `DT_TGB_T_TAU_S` | `300.0` |  | s | Tail gearbox temperature time constant |
| `DT_TGB_T_DISTRESS` | `90.0` |  | deg C | Extra tail gearbox temperature rise at full bearing distress |
| `DT_TGB_CHIP_FAIL_S` | `1200.0` |  | s | Time from a bridged tail gearbox chip detector to the loss of the tail rotor drive |
| `DT_P_MCP_W` | `HELI_P_TQ100` | `410700.0` | W | Shaft power of one engine at 100 % torque, the torque scale (HELI_P_TQ100) |
| `DT_VIB_1R_BASE` | `0.08` |  |  | Main rotor 1/rev vibration of a well-tracked rotor, in/s |
| `DT_VIB_1R_SPEED` | `0.05` |  |  | 1/rev growth at DT_VIB_V_REF of airspeed, in/s |
| `DT_VIB_1R_FAULT` | `0.6` |  |  | 1/rev added by a damaged or out-of-track blade ("fault vib mr on"), in/s |
| `DT_VIB_NR_BASE` | `0.15` |  |  | Blade-passage (4/rev) vibration in the hover, in/s |
| `DT_VIB_NR_TRANS` | `0.2` |  |  | 4/rev peak added in transition (blade-vortex interaction), in/s |
| `DT_VIB_V_TRANS` | `10.0` |  | m/s | Airspeed of the transition peak |
| `DT_VIB_TRANS_WIDTH` | `5.0` |  | m/s | Width of the transition peak |
| `DT_VIB_NR_SPEED` | `0.35` |  |  | 4/rev growth at DT_VIB_V_REF of airspeed, in/s |
| `DT_VIB_V_REF` | `70.0` |  | m/s | Reference airspeed of the vibration growth |
| `DT_VIB_TR_BASE` | `0.1` |  |  | Tail drive shaft vibration with healthy hanger bearings, in/s |
| `DT_VIB_TR_GROWTH` | `0.006` |  |  | Growth of tail shaft vibration with a failing hanger bearing ("fault vib tr on"), in/s per s |
| `DT_VIB_TR_FAIL` | `2.5` |  |  | Tail shaft vibration at which the shaft fails and the tail rotor drive is lost, in/s |
| `DT_VIB_TR_DISTRESS` | `0.5` |  |  | Tail shaft vibration added at full tail gearbox distress, in/s |
| `DT_SN_N2` | `0.05` |  | % | N2 sensor noise (1 sigma) |
| `DT_SN_FF` | `0.5` |  | kg/h | Fuel flowmeter noise (1 sigma) |
| `DT_SB_FF` | `0.01` |  | fraction of reading | Fuel flowmeter calibration error per lane (1 sigma) |
| `DT_SN_PRESS` | `0.01` |  | bar | Fuel pressure transducer noise (1 sigma) |
| `DT_SN_TEMP` | `0.3` |  | deg C | Temperature probe noise (1 sigma) |
| `DT_SN_MGB_PRESS` | `0.02` |  | bar | Gearbox oil pressure transducer noise (1 sigma) |
| `DT_SN_TQ` | `0.2` |  | % | Torque noise (1 sigma) |
| `DT_SN_VIB` | `0.01` |  |  | Vibration amplitude noise (1 sigma), in/s |
| `DT_SN_QTY` | `0.3` |  | kg | Fuel quantity probe noise (1 sigma) |
| `DT_SB_QTY` | `0.01` |  | fraction of reading | Fuel quantity probe calibration error per lane (1 sigma) |
| `DT_RNG_SEED` | `0x5EED1234u` | `1592594996` |  | Random-number seed of the model's own sensor noise |
| `DT_RBRK_Q_MAX_NM` | `350.0` |  | N m | Rotor brake torque on the main rotor shaft, lever fully applied, cold disc |
| `DT_RBRK_APPLY_TAU_S` | `0.5` |  | s | Time constant of the brake pads following the lever (cable and spring box) |
| `DT_RBRK_DISC_J_PER_K` | `540.0` |  |  | Heat capacity of the brake disc and pads, J/K |
| `DT_RBRK_COOL_TAU_S` | `600.0` |  | s | Time constant of the brake disc cooling to the outside air |
| `DT_RBRK_T_FADE` | `400.0` |  | deg C | Disc temperature above which the brake starts to fade |
| `DT_RBRK_T_FADE_END` | `700.0` |  | deg C | Disc temperature at which the fade reaches DT_RBRK_FADE_MIN |
| `DT_RBRK_FADE_MIN` | `0.3` |  |  | Fraction of the brake torque left when fully faded |
| `DT_RBRK_T_DAMAGE` | `350.0` |  | deg C | Disc temperature at which the disc and pads are damaged (latched until repaired) |
| `DT_RBRK_DAMAGED_FRAC` | `0.6` |  |  | Fraction of the brake torque left once the disc and pads are damaged (glazed) |
| `DT_RBRK_T_FAIL` | `650.0` |  | deg C | Disc temperature at which the pads are destroyed: the brake gives no torque |
| `DT_RBRK_NR_LIMIT` | `50.0` |  | % | Highest rotor speed at which the brake may be applied in normal use (event when above) |
| `DT_RBRK_APPLIED` | `0.05` |  |  | Pad application above which the brake counts as applied (events, signals) |
| `DT_NR_TURNING` | `50.0` |  | % | Rotor speed above which the gearboxes turn under load (chip distress grows) |
| `DT_NR_STOPPED` | `10.0` |  | % | Rotor speed below which the gearboxes are stopped (they cool to the outside air; an engine that is not lit counts as engaged) |
| `DT_PT_OMEGA_MIN_FRAC` | `0.05` |  | fraction of DT_OMEGA0 | Lowest power-turbine speed used in its acceleration (no division by a stopped turbine) |
| `DT_SUPPLY_TANKS` | `2` |  |  | Supply tanks, one per engine (HAL_TANK_SUPPLY1, HAL_TANK_SUPPLY2); fuel loaded goes to them first in equal shares, count |
| `DT_INJ_TEXT` | `40` |  | bytes | Longest text of an injected failure (drivetrain_injected), with its terminating zero |
| `DT_INJ_MAX` | `32` |  |  | Most injected failures listed at once, count |

#### `sim/ecu_host_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `ECUH_TICKS_PER_FRAME` | `8u` |  |  | Simulator steps per frame of an engine control unit channel, steps |
| `ECUH_WDG_FRAMES` | `3u` |  | frames | Frames without a toggle of the watchdog output after which a channel's watchdog bites |
| `ECUH_PMA_N1` | `40.0` |  | % | N1 above which the engine's permanent-magnet alternator powers both channels of its unit |
| `ECUH_STATS_LINE` | `96u` |  |  | Length of the text of the first disagreement kept by the shadow statistics, characters |
| `ECUH_SHADOW_WF_TOL` | `0.05` |  |  | Fuel demand difference between the unit in control and the lanes counted as a disagreement in shadow mode, 1 |
| `ECUH_TEST_HOLD_MS` | `4000u` |  | ms | Longest time the TEST discrete of a channel keeps the ENG n FUEL REV lamp from lighting MASTER CAUTION (on the ground only): the timer of the engine annunciator |
| `ECUH_START_GRACE_MS` | `300u` |  | ms | After a simulator start with an engine running: time its fuel metering unit holds its flow without reverting while the channels of its unit come up |
| `ECUH_LANE_SCAN` | `20u` |  | frames | Frames of a channel between two looks at the lanes' fault logs for an engine exceedance fault (the exceedance survey of the test suite) |

#### `sim/elec.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `N_OF(a)` | `((int)(sizeof(a) / sizeof((a)[0])))` |  |  |  |

#### `sim/elec_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `ELEC_S_PER_H` | `3600.0` |  | s/h | Seconds per hour |
| `ELEC_PCT` | `100.0` |  | % | Percent of a ratio of 1 |
| `ELEC_MS_PER_S` | `1000.0` |  | ms/s | Milliseconds per second |
| `ELEC_MIN_PER_H` | `60.0` |  |  | Minutes per hour, min/h |
| `ELEC_SOLVE_ITERS` | `8` |  |  | Most solutions of the network per step while the diodes and the source limits settle, count |
| `ELEC_G_LEAK` | `1.0e-6` |  |  | Leak conductance of every bus to ground, S |
| `ELEC_V_NOM` | `28.0` |  | V | Nominal system voltage |
| `ELEC_GEN_V` | `28.0` |  | V | Regulated generator voltage |
| `ELEC_GEN_R` | `0.004` |  |  | Generator and feeder resistance, ohm |
| `ELEC_GEN_I_RATED` | `160.0` |  |  | Rated generator current, A |
| `ELEC_GEN_I_LIMIT` | `240.0` |  |  | Generator current limit, A |
| `ELEC_GEN_CUTIN_N1` | `50.0` |  | % | Gas-generator speed above which a generator can come on line |
| `ELEC_GEN_CUTOUT_N1` | `45.0` |  | % | Gas-generator speed below which a generator drops off line |
| `ELEC_GEN_TRIP_S` | `0.1` |  | s | Time in current limit with its bus below ELEC_UV_V after which a generator contactor trips |
| `ELEC_BAT_CAP_AH` | `40.0` |  |  | Battery capacity, Ah |
| `ELEC_BAT_V_FULL` | `25.6` |  | V | Open-circuit voltage at full charge |
| `ELEC_BAT_V_KNEE` | `23.6` |  | V | Open-circuit voltage at the knee of the discharge curve |
| `ELEC_BAT_SOC_KNEE` | `0.1` |  |  | State of charge at the knee |
| `ELEC_BAT_V_EMPTY` | `18.0` |  | V | Open-circuit voltage when empty |
| `ELEC_BAT_R` | `0.02` |  |  | Battery internal resistance, ohm |
| `ELEC_BAT_CHARGE_MAX_A` | `40.0` |  |  | Largest charging current, A |
| `ELEC_BAT_TAPER` | `0.2` |  |  | Charge missing below which the charging current tapers: the limit is ELEC_BAT_CHARGE_MAX_A times (1 - state of charge) / ELEC_BAT_TAPER, at most ELEC_BAT_CHARGE_MAX_A |
| `ELEC_BAT_CHARGE_EFF` | `0.9` |  |  | Charge efficiency |
| `ELEC_BAT_SOC_START` | `0.95` |  |  | State of charge at a simulator start |
| `ELEC_BAT_TRIP_A` | `500.0` |  |  | Battery discharge current that trips the battery contactor, A |
| `ELEC_BAT_TRIP_S` | `0.06` |  | s | Time above ELEC_BAT_TRIP_A before the battery contactor trips |
| `ELEC_EPU_V` | `28.0` |  | V | External power unit voltage |
| `ELEC_EPU_R` | `0.005` |  |  | External power unit and cable resistance, ohm |
| `ELEC_R_TIE` | `0.002` |  |  | Resistance of a bus tie contactor and its cables, ohm |
| `ELEC_R_FEED` | `0.01` |  |  | Resistance of an essential bus feeder (diode slope and cable), ohm |
| `ELEC_V_DIODE` | `0.4` |  | V | Forward drop of a feeder diode |
| `ELEC_R_SHORT` | `0.005` |  |  | Resistance of an injected bus short to ground, ohm |
| `ELEC_UV_V` | `16.0` |  | V | Bus voltage below which a bus is taken as collapsed |
| `ELEC_TIE_TRIP_A` | `400.0` |  |  | Bus tie current that trips the tie (first stage), A |
| `ELEC_TIE_TRIP_S` | `0.02` |  | s | Time above ELEC_TIE_TRIP_A before a bus tie trips |
| `ELEC_TIE_UV_TRIP_S` | `0.05` |  | s | Time with a tied bus below ELEC_UV_V and a source in its limit before the bus ties open (second stage) |
| `ELEC_FEED_TRIP_A` | `100.0` |  |  | Essential bus feeder current that trips the feeder, A |
| `ELEC_FEED_TRIP_S` | `0.02` |  | s | Time above ELEC_FEED_TRIP_A before a feeder trips |
| `ELEC_CONTACTOR_S` | `0.01` |  | s | Time a contactor takes to open or close |
| `ELEC_PSU_MIN_V` | `16.0` |  | V | Input voltage below which a power supply runs on its hold-up energy |
| `ELEC_PSU_START_V` | `18.0` |  | V | Input voltage needed to start a power supply |
| `ELEC_PSU_START_S` | `0.02` |  | s | Time the input must stay above ELEC_PSU_START_V before a power supply starts |
| `ELEC_FCC_HOLDUP_S` | `0.2` |  | s | Hold-up time of a flight computer lane (computer, its sensor set and the logic of its MCE channels) |
| `ELEC_DISP_HOLDUP_S` | `0.05` |  | s | Hold-up time of a display |
| `ELEC_PSU_RECHARGE_S` | `1.0` |  | s | Time to recharge an empty hold-up reservoir |
| `ELEC_LOAD_LANE_A` | `8.0` |  |  | One flight computer lane with its sensor set and its four MCE channels, A |
| `ELEC_LOAD_BCU_A` | `4.0` |  |  | Backup control unit with its rate gyros and inceptor sensors, A |
| `ELEC_LOAD_PFD_A` | `3.0` |  |  | Primary flight display, A |
| `ELEC_LOAD_ND_A` | `3.0` |  |  | Navigation display, A |
| `ELEC_LOAD_ENG_A` | `3.0` |  |  | Engine and vehicle display, A |
| `ELEC_LOAD_CAS_A` | `2.0` |  |  | Caution and advisory display, A |
| `ELEC_LOAD_STBY_A` | `1.0` |  |  | Standby instrument, A |
| `ELEC_LOAD_ESS_A` | `12.0` |  |  | Other essential loads: radios, audio, engine control units, warning unit, A |
| `ELEC_LOAD_MAIN_A` | `16.0` |  |  | Other loads of DC BUS 1 or of DC BUS 2: fuel pumps, probe heating, lights, A |
| `ELEC_LOAD_SHED_A` | `25.0` |  |  | Loads of one shed bus: cabin, mission equipment, landing light, A |
| `ELEC_INTR_MAX_MS` | `60000.0` |  | ms | Longest injected power interrupt |
| `ELEC_SOC_CMD_MAX` | `100.0` |  | % | Largest state of charge the "elec soc" command takes |
| `ELEC_CMD_WORDS_SW` | `4` |  |  | Words of "elec sw &lt;switch> &lt;position>", count |
| `ELEC_CMD_WORDS_FAULT` | `5` |  |  | Words of "fault elec &lt;unit> &lt;n> &lt;mode>", count |
| `ELEC_CMD_UNIT` | `2` |  |  | Word of the unit in "fault elec &lt;unit> &lt;n> &lt;mode>" and of the sub-command in "elec &lt;sub> ..." |
| `ELEC_CMD_WHICH` | `3` |  |  | Word of the unit number or name |
| `ELEC_CMD_MODE` | `4` |  |  | Word of the failure mode or value |
| `ELEC_CMD_WORDS_SOC` | `3` |  |  | Words of "elec soc &lt;percent>" and "elec reset" plus one, count |
| `ELEC_NAME_LEN` | `16` |  | bytes | Longest name of a bus, contactor or consumer with its terminator |

#### `sim/gtiles_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `GTILES_DIR_WINDOWS` | `"AzosIG"` |  |  | Folder of the usage file under %LOCALAPPDATA% (Windows), shared with the Unreal IG |
| `GTILES_DIR_XDG` | `"azos"` |  |  | Folder of the usage file under $XDG_STATE_HOME, or under $HOME/GTILES_HOME_STATE |
| `GTILES_HOME_STATE` | `".local/state"` |  |  | State folder under the home folder when $XDG_STATE_HOME is not set |
| `GTILES_FILE_NAME` | `"google_tiles_usage.json"` |  |  | Name of the usage file |
| `GTILES_TMP_SUFFIX` | `".tmp"` |  |  | Suffix of the temporary file written before it is renamed over the usage file |
| `GTILES_FORMAT_VERSION` | `1` |  |  | Format version written in the file |
| `GTILES_KEEP_DAYS` | `62` |  |  | UTC days kept in the file ("days"), most recent first |
| `GTILES_KEEP_MONTHS` | `24` |  |  | UTC months kept in the file ("months"), most recent first |
| `GTILES_FILE_MAX` | `16384u` |  | bytes | Largest usage file read |
| `GTILES_DAY_CHARS` | `10u` |  |  | Characters of a day key "YYYY-MM-DD" and of a month key "YYYY-MM", count |
| `GTILES_MONTH_CHARS` | `7u` |  |  | Characters of a day key "YYYY-MM-DD" and of a month key "YYYY-MM", count |
| `GTILES_KEY_MAX` | `12u` |  |  | Room for a day key and its terminating NUL |
| `GTILES_PATH_MAX` | `520u` |  |  | Longest path of the usage file and of the settings file |
| `GTILES_TRIES` | `20` |  |  | Attempts to read or replace the usage file while another program (the IG) holds it |
| `GTILES_RETRY_MS` | `10u` |  | ms | ... and the wait between two attempts |
| `GTILES_NS_PER_MS` | `1000000L` |  | ms | Nanoseconds per millisecond, ns/ms |
| `GTILES_JSON_U_DIGITS` | `4` |  |  | Hexadecimal digits of a JSON \\u escape, count |
| `GTILES_JSON_DEPTH` | `16` |  |  | Deepest nesting of JSON values skipped |
| `GTILES_NOTE_MAX` | `160u` |  |  | Room for a note about the caps |
| `GTILES_MONTHLY_CAP_DEFAULT` | `900` |  |  | Monthly cap when "googleTilesMonthlyCap" is absent: below Google's 1,000 free requests a month |
| `GTILES_NO_CAP` | `(-1)` |  |  | No daily cap |
| `GTILES_CAP_MAX` | `2147483647.0` |  |  | Largest cap accepted |
| `GTILES_FIELD_MONTHLY` | `"googleTilesMonthlyCap"` |  |  | Field names in local_config.json |
| `GTILES_FIELD_DAILY` | `"googleTilesDailyCap"` |  |  | Field names in local_config.json |
| `GTILES_URL` | `"/api/google-tiles"` |  |  | Path of the endpoint: GET reads the counts and caps, POST {"delta": n} adds n requests |
| `GTILES_BODY_MAX` | `1024u` |  | bytes | Largest request body accepted |
| `GTILES_DELTA_MAX` | `100000.0` |  |  | Largest delta accepted in one POST |
| `GTILES_REPLY_MAX` | `640u` |  | bytes | Largest answer |
| `GTILES_HOST_LOCALHOST` | `"localhost:"` |  |  | Host headers accepted |
| `GTILES_HOST_LOOPBACK` | `"127.0.0.1:"` |  |  | Host headers accepted |
| `GTILES_ORIGIN_LOCALHOST` | `"http://" GTILES_HOST_LOCALHOST` |  |  | Origin headers accepted |
| `GTILES_ORIGIN_LOOPBACK` | `"http://" GTILES_HOST_LOOPBACK` |  |  | Origin headers accepted |
| `GTILES_HTTP_OK` | `(SRV_HTTP_OK)` | `200` |  | HTTP status of the endpoint for success (GET, or POST accepted) |
| `GTILES_HTTP_BAD_REQUEST` | `(SRV_HTTP_BAD_REQUEST)` | `400` |  | HTTP status of the endpoint for a malformed POST body |
| `GTILES_HTTP_FORBIDDEN` | `(SRV_HTTP_FORBIDDEN)` | `403` |  | HTTP status of the endpoint for a request from a page of another site |
| `GTILES_HTTP_NOT_ALLOWED` | `(SRV_HTTP_NOT_ALLOWED)` | `405` |  | HTTP status of the endpoint for a method other than GET or POST |
| `GTILES_HTTP_TOO_LARGE` | `(SRV_HTTP_TOO_LARGE)` | `413` |  | HTTP status of the endpoint for a body over GTILES_BODY_MAX |
| `GTILES_HTTP_UNAVAILABLE` | `(SRV_HTTP_UNAVAILABLE)` | `503` |  | HTTP status of the endpoint when there is no folder for the usage file, or the file cannot be read or written |

#### `sim/heli_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `HELI_ACTS` | `4` |  |  | Servo actuators in the model: swashplate forward, left, right, and tail rotor, count |
| `HELI_ENGINES` | `2` |  |  | Engines in the model, count |
| `HELI_HYD_SYSTEMS` | `2` |  |  | Hydraulic systems (each servo is a tandem ram, one half on each system), count |
| `HELI_CRASH_TEXT` | `64` |  | bytes | Size of the crash reason text, with its terminating zero |
| `HELI_MASS` | `2700.0` |  | kg | Reference aircraft mass (when the inputs give none) |
| `HELI_IXX` | `1800.0` |  | kg m^2 | Roll moment of inertia |
| `HELI_IYY` | `7000.0` |  | kg m^2 | Pitch moment of inertia |
| `HELI_IZZ` | `6000.0` |  | kg m^2 | Yaw moment of inertia |
| `HELI_SKID_POINTS` | `4` |  |  | Skid contact points: front and rear cross tube on each skid, count |
| `HELI_SKID_X_FWD` | `1.4` |  | m | Front skid contact points ahead of the reference point |
| `HELI_SKID_X_AFT` | `(-1.6)` |  | m | Rear skid contact points (behind the reference point, so negative) |
| `HELI_SKID_Y` | `1.1` |  | m | Skids left and right of the centre line (half the skid track) |
| `HELI_SKID_Z` | `1.6` |  | m | Skid contact points below the reference point |
| `HELI_REST_HEIGHT` | `1.534` |  | m | Height of the reference point above flat ground with the aircraft resting on its skids (the zero of the height above ground and of the radar altimeter) |
| `HELI_STINGER_X` | `(-7.0)` |  | m | Tail stinger (lowest point of the tail) behind the reference point |
| `HELI_STINGER_Z` | `0.7` |  | m | Tail stinger below the reference point: touches the ground at about 10 deg nose up |
| `HELI_NOSE_X` | `2.4` |  | m | Nose (lowest point of the cabin front) ahead of the reference point |
| `HELI_NOSE_Z` | `1.2` |  | m | Nose below the reference point |
| `HELI_N_BLADES` | `4` |  |  | Main rotor blades, count |
| `HELI_R_MR` | `5.1` |  | m | Main rotor radius |
| `HELI_A_MR` | `(PHYS_PI * HELI_R_MR * HELI_R_MR)` | `81.7128` | m^2 | Main rotor disc area pi R^2 |
| `HELI_SIGMA` | `0.0724` |  |  | Main rotor solidity N c / (pi R) |
| `HELI_A_LIFT` | `5.6` |  |  | Blade lift-curve slope, 1/rad |
| `HELI_CD0` | `0.011` |  |  | Blade profile drag coefficient |
| `HELI_CD2` | `38.66` |  |  | Rise of the mean blade profile drag with the thrust coefficient: delta = HELI_CD0 + HELI_CD2 C_T^2 |
| `HELI_OMEGA0` | `41.36` |  | rad/s | Main rotor speed at 100 % NR |
| `HELI_LOCK` | `7.35` |  |  | Blade Lock number gamma = rho a c R^4 / I_b |
| `HELI_K_HUB` | `114600.0` |  | N m/rad | Hub moment stiffness per radian of disc tilt at 100 % NR (scaled with NR^2) |
| `HELI_HUB_Z` | `(-1.5)` |  | m | Hub position on the body z axis: 1.5 m above the reference point (z down, so negative) |
| `HELI_KAPPA` | `1.15` |  |  | Induced power factor of momentum theory; also the hover value of Johnson's vortex-ring fit |
| `HELI_COLL_MAX_DEG` | `18.0` |  | deg | Collective pitch at full collective (0 at minimum) |
| `HELI_LON_MAX_DEG` | `10.9` |  | deg | Longitudinal cyclic at full stick |
| `HELI_LAT_MAX_DEG` | `7.5` |  | deg | Lateral cyclic at full stick |
| `HELI_I_ROTOR` | `1150.0` |  | kg m^2 | Polar moment of inertia of the rotor and drive train about the shaft |
| `HELI_TAU_INFLOW` | `0.1` |  | s | Dynamic-inflow time constant |
| `HELI_CT_MIN` | `(-0.004)` |  |  | Lowest thrust coefficient (blade stall is not modelled) |
| `HELI_CT_MAX` | `0.02` |  |  | Highest thrust coefficient: a numerical guard above the stall boundary (blade stall: HELI_CTS_MAX0) |
| `HELI_CTS_MAX0` | `0.153` |  |  | Stall boundary of the main rotor in the hover: the largest mean blade loading C_T / sigma |
| `HELI_CTS_MAX_MU` | `0.11` |  |  | Fall of the stall boundary C_T / sigma per unit of advance ratio (retreating-blade stall) |
| `HELI_CTS_MAX_MIN` | `0.08` |  |  | Lowest stall boundary C_T / sigma at any advance ratio |
| `HELI_CTS_ONSET` | `0.85` |  |  | Stall onset as a share of the stall boundary: below it the blade-element thrust is used unchanged |
| `HELI_STALL_DROP` | `0.25` |  |  | Thrust lost in deep stall: share of the stall-limited thrust lost when the loading asked is twice the boundary |
| `HELI_CD_STALL_K` | `5.0` |  |  | Rise of the mean profile drag coefficient with the square of the blade loading asked beyond the stall onset |
| `HELI_STALL_M_K` | `0.15` |  |  | Retreating-blade stall moment per unit stall depth past the boundary, times T R (pitch up and roll left) |
| `HELI_STALL_M_DEPTH_MAX` | `0.5` |  |  | Stall depth past the boundary beyond which the retreating-blade stall moment grows no more |
| `HELI_STALL_MU_REF` | `0.2` |  |  | Advance ratio at which the stall moment reaches its full value (none in the hover) |
| `HELI_STALL_DEPTH_MAX` | `2.0` |  |  | Largest stall depth of the model output and the stall moment |
| `HELI_STALL_OVER_MAX` | `0.1` |  |  | Largest blade loading C_T / sigma beyond the stall onset counted in the stall profile drag |
| `HELI_PROFILE_K` | `4.65` |  |  | Factor of the advance ratio in the profile power, P0 = sigma Cd0 / 8 rho A (Omega R)^3 (1 + K mu^2) |
| `HELI_FLAP_K` | `16.0` |  |  | Numerator of the first-order flapping terms: disc time constant 16 / (gamma Omega) and lag of the disc behind a pitching or rolling shaft (16 / gamma) q / Omega |
| `HELI_FLAP_CROSS` | `1.0` |  |  | Gyroscopic cross-coupling of the tip-path plane: off-axis tilt per body rate over rotor speed |
| `HELI_BETA_MAX` | `0.25` |  | rad | Largest steady disc tilt relative to the shaft |
| `HELI_TAU_FLAP_MIN` | `0.02` |  | s | Shortest flapping time constant (the integration step is 625 us) |
| `HELI_TAU_FLAP_MAX` | `0.2` |  | s | Longest flapping time constant (rotor slowing down) |
| `HELI_OMEGA_MIN_AERO` | `5.0` |  | rad/s | Smallest rotor speed used in the flapping and torque terms (no division by a stopped rotor) |
| `HELI_CONING_MIN_RAD` | `(-0.05)` |  | rad | Lower limit of the coning output |
| `HELI_CONING_MAX_RAD` | `0.15` |  | rad | Upper limit of the coning output |
| `HELI_CONING_NR_FADE` | `0.3` |  |  | Rotor speed / 100 % below which the coning output fades to zero |
| `HELI_SWASH_COLL` | `0.6` |  |  | Servo travel from mid to full or minimum collective |
| `HELI_SWASH_CYC` | `0.4` |  |  | Servo travel for full cyclic (forward servo for longitudinal, left and right servos in opposition for lateral) |
| `HELI_SWASH_DIFF` | `(2.0 * HELI_SWASH_CYC)` | `0.8` |  | Difference between the left and right servos at full lateral cyclic |
| `HELI_VI_START` | `11.0` |  | m/s | First guess of the induced velocity for an air start (about the hover value sqrt(T / (2 rho A)) = 11.5 m/s at 2700 kg) |
| `HELI_VI_MIN` | `0.1` |  | m/s | Smallest start value of the inflow iteration |
| `HELI_VH0_MIN` | `0.05` |  | m/s | Hover induced velocity below which the rotor is taken as unloaded (no inflow) |
| `HELI_INFLOW_ITER` | `10` |  |  | Newton iterations of the momentum-theory inflow per evaluation, count |
| `HELI_INFLOW_D_MIN` | `0.05` |  | m/s | Smallest resultant velocity at the disc in the inflow iteration (no division by zero) |
| `HELI_INFLOW_DF_MIN` | `0.2` |  |  | Smallest derivative of the inflow residual (keeps the Newton step bounded) |
| `HELI_INFLOW_RELAX` | `0.7` |  |  | Relaxation of the Newton step of the inflow iteration |
| `HELI_INFLOW_MAX_K` | `4.0` |  |  | Largest inflow in units of the hover induced velocity (plus 1 m/s) |
| `HELI_VRS_XC` | `0.75` |  |  | Edgewise ratio Vx / vh above which the baseline inflow is momentum theory (point C) |
| `HELI_VRS_ZA` | `(-1.5)` |  |  | Climb ratio Vz / vh where the baseline cubic leaves the helicopter branch (point A) |
| `HELI_VRS_ZB` | `(-2.1)` |  |  | Climb ratio Vz / vh where the baseline cubic joins the windmill branch (point B) |
| `HELI_VRS_Z_SHIFT` | `0.2` |  |  | Shift of points A and B with (Vx / VxC)^2 |
| `HELI_VRS_ZB_BLEND` | `0.7` |  |  | Blend of point B toward A above Vx = VxC / 2 |
| `HELI_VRS_XM` | `0.95` |  |  | Edgewise ratio Vx / vh at which the vortex ring state ends (point M) |
| `HELI_VRS_ZD` | `(-0.2)` |  |  | Climb ratio where the vortex-ring increment starts (point D) |
| `HELI_VRS_ZN` | `(-0.45)` |  |  | Climb ratio of the inflow minimum, upper edge of the unstable region (point N) |
| `HELI_VRS_NN` | `0.85` |  |  | Net inflow (Vz + v) / vh at point N |
| `HELI_VRS_ZX` | `(-1.5)` |  |  | Climb ratio of the inflow maximum, lower edge of the unstable region (point X) |
| `HELI_VRS_NX` | `1.25` |  |  | Net inflow (Vz + v) / vh at point X |
| `HELI_VRS_ZE` | `(-2.0)` |  |  | Climb ratio where the increment returns to zero (point E) |
| `HELI_VRS_EXP_N` | `0.2` |  |  | Exponent of the shape of the boundary at N with Vx |
| `HELI_VRS_EXP_X` | `1.5` |  |  | Exponent of the shape of the boundary at X with Vx |
| `HELI_VRS_EXP_M` | `6.0` |  | m | Exponent of the fade of the increment with Vx / VxM |
| `HELI_VRS_F` | `1.0` |  |  | Factor on the vortex-ring increment (f of Johnson's model) |
| `HELI_VRS_V0_HELI` | `1.5` |  |  | Start of the Newton iteration above the helicopter-branch root, scaled with vh |
| `HELI_VRS_ITER` | `20` |  |  | Newton iterations of the momentum equation of the vortex-ring model, count |
| `HELI_VRS_EPS` | `1e-6` |  |  | Smallest divisor of the vortex-ring model |
| `HELI_IGE_H_MAX_R` | `4.0` |  |  | Hub height, in rotor radii, above which there is no ground effect, R |
| `HELI_IGE_HAYDEN_A` | `0.9926` |  |  | Hayden's ground effect: induced power IGE / OGE = 1 / (A + B (2R / z)^2), constant A |
| `HELI_IGE_HAYDEN_B` | `0.0379` |  |  | Hayden's ground effect: constant B |
| `HELI_IGE_H_MIN` | `0.6` |  | m | Smallest hub height used in the ground-effect term (no division by zero below the ground) |
| `HELI_IGE_K_MAX` | `0.5` |  |  | Largest reduction of the inflow in ground effect |
| `HELI_L_TR` | `6.0` |  | m | Tail rotor arm behind the reference point |
| `HELI_Z_TR` | `(-1.0)` |  | m | Tail rotor position on the body z axis: 1 m above the reference point (z down, so negative) |
| `HELI_K_TR` | `250.0` |  | N/deg | Tail rotor thrust per degree of blade pitch at 100 % NR |
| `HELI_KV_TR` | `120.0` |  | N s/m | Tail rotor thrust lost per m/s of sideways air through the duct, at 100 % NR |
| `HELI_A_TR` | `0.785` |  | m^2 | Tail rotor (duct) disc area |
| `HELI_TR_PITCH0` | `7.0` |  | deg | Tail rotor pitch with the tail servo centred |
| `HELI_TR_PITCH_RANGE` | `18.0` |  | deg | Tail rotor pitch change from centre to full tail servo |
| `HELI_TR_KAPPA` | `1.2` |  |  | Induced power factor of the tail rotor |
| `HELI_TR_P0` | `8000.0` |  | W | Tail rotor profile power at 100 % NR (scaled with NR^3) |
| `HELI_TR_RUNDOWN_S` | `0.4` |  | s | Time constant with which the tail rotor runs down behind a failed drive shaft |
| `HELI_TR_T_MAX` | `3800.0` |  | N | Stall limit of the Fenestron thrust at 100 % rotor speed in ISA sea-level air (either direction) |
| `HELI_TR_T_ONSET` | `0.85` |  |  | Fenestron stall onset as a share of its thrust limit |
| `HELI_TR_P_STALL_K` | `20.0` |  |  | Rise of the Fenestron profile power with the square of the thrust asked beyond the stall onset (share of the limit) |
| `HELI_TR_T_EPS` | `1.0` |  | N | Thrust limit below which the Fenestron stall is not applied (fan stopped) |
| `HELI_FX_AREA` | `1.4` |  | m^2 | Fuselage drag area, forward |
| `HELI_FY_AREA` | `8.0` |  | m^2 | Fuselage drag area, sideways |
| `HELI_FZ_AREA` | `10.0` |  | m^2 | Fuselage drag area, vertical |
| `HELI_YAW_DRAG_K` | `630.0` |  | N m s^2/rad^2 | Yaw damping of the fuselage, tail boom and fin turning in still air: yaw moment -K r \|r\| at ISA sea-level density |
| `HELI_S_HS` | `1.35` |  | m^2 | Horizontal stabiliser area |
| `HELI_L_HS` | `5.5` |  | m | Horizontal stabiliser arm behind the reference point |
| `HELI_HS_DOWNWASH` | `0.4` |  |  | Downwash gradient at the horizontal stabiliser in forward flight (d epsilon / d alpha) |
| `HELI_FUS_K_M` | `6.0` |  | m^3 | Fuselage pitching moment per dynamic pressure, M = K q sin(2 alpha) / 2 (Munk moment, unstable) |
| `HELI_FUS_K_N` | `12.0` |  | m^3 | Fuselage yawing moment per dynamic pressure, N = -K q sin(2 beta) / 2 (Munk moment, unstable) |
| `HELI_S_VF` | `1.26` |  | m^2 | Vertical fin area |
| `HELI_VF_CAMBER_DEG` | `8.0` |  | deg | Sideslip of zero side force of the fin (camber and incidence): it carries anti-torque in forward flight |
| `HELI_L_VF` | `6.0` |  | m | Vertical fin arm behind the reference point |
| `HELI_A_SURF` | `3.5` |  |  | Lift-curve slope of the stabiliser and fin, 1/rad |
| `HELI_SURF_V0` | `5.0` |  | m/s | Airspeed above which the stabiliser and fin start to act (below it they sit in the downwash) |
| `HELI_SURF_FADE_V` | `10.0` |  | m/s | Airspeed band over which the stabiliser and fin fade in (full effect from 15 m/s) |
| `HELI_SURF_ALPHA_MAX` | `0.4` |  | rad | Largest angle of attack or sideslip of the stabiliser and fin (stall) |
| `HELI_P_ACC` | `15000.0` |  | W | Accessory power (gearbox, pumps, generators) at 100 % NR |
| `HELI_NR_ACC_MAX` | `1.2` |  |  | Rotor speed / 100 % above which the accessory power stops growing |
| `HELI_OMEGA_ENG_MIN_FRAC` | `0.35` |  |  | Smallest rotor speed, as a fraction of 100 % NR, used to turn engine power into shaft torque (an engine starting against a stopped rotor) |
| `HELI_Q_FRIC0` | `20.0` |  | N m | Drive-train friction torque at rest |
| `HELI_Q_FRIC_K` | `2.0` |  | N m s/rad | Drive-train friction torque per rad/s of rotor speed |
| `HELI_OMEGA_STOP` | `0.5` |  | rad/s | Rotor speed below which friction holds a rotor that the engines do not drive |
| `HELI_P_ENG_REF` | `480000.0` |  | W | Engine power at N1 100 % (sea level, ISA) |
| `HELI_P_MCP` | `432000.0` |  | W | Maximum continuous power rating of one engine |
| `HELI_P_TQ100` | `410700.0` |  | W | Shaft power of one engine at 100 % torque and 100 % NR (the torque scale) |
| `HELI_N1_IDLE` | `62.0` |  | % | Gas generator speed of ground idle: the power map gives zero power there, and hot and hung starts act below it |
| `HELI_N1_P_SPAN` | `(PHYS_PERCENT - HELI_N1_IDLE)` | `38.0` | % | Gas generator speed span from ground idle to 100 %, over which the power map rises to HELI_P_ENG_REF |
| `HELI_ENG_X_MAX` | `1.4` |  |  | Largest normalised gas generator speed of the power map (N1 about 115 %) |
| `HELI_ENG_P_EXP` | `1.8` |  |  | Exponent of the power map P = P_ref x^n, x = (N1 - idle) / (100 - idle) |
| `HELI_ENG_P_HI_SLOPE` | `1.22` |  |  | Slope of the power over (N1 - idle) / span above the take-off point, in units of the take-off power |
| `HELI_ENG_P_RATIO_MAX` | `1.8` |  |  | Largest power ratio P / P_ref given to the inverse power map (about HELI_ENG_X_MAX^n) |
| `HELI_N1_WF0` | `33.0` |  | % | Steady corrected N1 at zero fuel demand of the fuel map N1 = a + b wf |
| `HELI_N1_PER_WF` | `81.0` |  | % | Steady corrected N1 per unit of fuel demand (slope of the fuel map) |
| `HELI_N1_MAX` | `112.0` |  | % | Largest steady gas generator speed (overspeed protection of the engine control) |
| `HELI_ENG_LIGHT_WF` | `0.02` |  |  | Smallest fuel demand for light-off |
| `HELI_ENG_LIGHT_N1` | `10.0` |  | % | Smallest gas generator speed for light-off |
| `HELI_ENG_FLAMEOUT_WF` | `0.03` |  |  | Fuel demand below which a lit engine flames out (above the light-off value: hysteresis) |
| `HELI_STARTER_N1_ADD` | `15.0` |  | % | Gas generator speed the starter adds to a lit engine (assisted acceleration) |
| `HELI_STARTER_N1` | `25.0` |  | % | Gas generator speed the starter holds an unlit engine at (dry motoring) |
| `HELI_HUNG_N1` | `45.0` |  | % | Gas generator speed a hung start stagnates at (below ground idle) |
| `HELI_N1_TAU_UP_LIT` | `0.5` |  | s | Gas generator acceleration time constant, lit |
| `HELI_N1_TAU_UP_UNLIT` | `2.0` |  | s | Gas generator acceleration time constant on the starter, unlit |
| `HELI_N1_TAU_DN_LIT` | `0.7` |  | s | Gas generator deceleration time constant, lit |
| `HELI_N1_TAU_DN_UNLIT` | `3.0` |  | s | Gas generator run-down time constant, unlit |
| `HELI_TOT_BASE` | `300.0` |  | deg C | Corrected turbine outlet temperature at zero fuel demand of the map TOT = a + b wc sqrt(100 / N1c) |
| `HELI_TOT_GAIN` | `600.0` |  | deg C | Corrected turbine outlet temperature per unit of corrected fuel flow at 100 % N1 |
| `HELI_TOT_HI_N1` | `88.1` |  | % | Corrected N1 above which the TOT rises steeply toward the rating limits |
| `HELI_TOT_HI_K` | `0.713` |  | deg C/%^2 | Quadratic TOT rise above HELI_TOT_HI_N1 |
| `HELI_TOT_N1C_MIN` | `15.0` |  | % | Smallest corrected N1 in the temperature map (no division by a stopped gas generator) |
| `HELI_TOT_HOTSTART` | `600.0` |  | deg C | Extra turbine outlet temperature of an injected hot start below ground idle |
| `HELI_TOT_TAU_LIT` | `1.2` |  | s | Turbine outlet temperature lag, lit |
| `HELI_TOT_TAU_COOL` | `6.0` |  | s | Turbine outlet temperature cooling time constant, unlit |
| `HELI_OIL_P100` | `4.5` |  | bar | Engine oil pressure at 100 % N1 (proportional to N1) |
| `HELI_ACT_RATE` | `2.0` |  | 1/s | Servo rate limit with both hydraulic systems (full travel is 2) |
| `HELI_ACT_TAU` | `0.025` |  | s | Servo time constant |
| `HELI_HYD_NOMINAL` | `207.0` |  | bar | Hydraulic pressure delivered by the gearbox pumps at speed |
| `HELI_PUMP_NR0` | `30.0` |  | % | Rotor speed at which the gearbox pumps start to build pressure |
| `HELI_PUMP_NR_SPAN` | `30.0` |  | % | Rotor speed band over which the pump pressure rises to nominal (nominal from 60 % NR) |
| `HELI_AUX_PUMP_BAR` | `180.0` |  | bar | Pressure the electric auxiliary pump holds system 1 at (IBIT, rigging) |
| `HELI_HYD_TAU` | `0.3` |  | s | Hydraulic pressure time constant |
| `HELI_HYD_MIN_BAR` | `100.0` |  | bar | Pressure above which a hydraulic system powers its half of the servos |
| `HELI_HYD_SHARE` | `0.5` |  |  | Share of the servo rate of one hydraulic system (two systems give the full rate) |
| `HELI_ACT_RATE_ONE_SYS` | `0.6` |  |  | Servo rate factor with one hydraulic system (a tandem ram moves faster than half rate on one system: the other half bypasses) |
| `HELI_ACT_SLOW_RATE` | `0.15` |  | 1/s | Rate limit of a servo with the injected "slow" fault |
| `HELI_SKID_K` | `100000.0` |  | N/m | Skid contact stiffness per contact point |
| `HELI_SKID_C` | `8000.0` |  | N s/m | Skid contact damping per contact point |
| `HELI_SKID_MU` | `0.6` |  |  | Skid friction coefficient (sliding) |
| `HELI_SKID_CT` | `20000.0` |  | N s/m | Skid friction slope at low sliding speed |
| `HELI_SKID_VT_MIN` | `1e-6` |  | m/s | Sliding speed below which a skid on flat ground has no friction direction |
| `HELI_FRICTION_EPS` | `1e-9` |  | N | Friction force below which a skid on terrain is not scaled to the friction limit |
| `HELI_WOW_N` | `1000.0` |  | N | Skid normal force above which the skids are loaded (weight on wheels) |
| `HELI_TURB_SIGMA` | `2.5` |  | m/s | Horizontal turbulence standard deviation at intensity 1 |
| `HELI_TURB_TAU_H` | `3.0` |  | s | Correlation time of the horizontal turbulence |
| `HELI_TURB_TAU_V` | `1.5` |  | s | Correlation time of the vertical turbulence |
| `HELI_TURB_V_RATIO` | `0.5` |  |  | Vertical turbulence standard deviation as a fraction of the horizontal one |
| `HELI_QS_ITER` | `60` |  |  | Iterations of inflow and flapping towards their steady values in each trim evaluation, count |
| `HELI_QS_RELAX` | `0.5` |  |  | Relaxation of the inflow towards its target in each of those iterations |
| `HELI_TRIM_ITER` | `40` |  |  | Newton iterations of the trim, count |
| `HELI_TRIM_DX` | `1e-4` |  |  | Perturbation of each trim variable for the numerical Jacobian |
| `HELI_TRIM_STEP_MAX` | `0.1` |  |  | Largest change of a trim variable in one Newton iteration |
| `HELI_TRIM_TOL` | `0.05` |  | m/s^2 | Largest residual (acceleration, or scaled angular acceleration) of a successful trim |
| `HELI_TRIM_M_SCALE` | `10.0` |  | m | Weight of the angular-acceleration residuals against the linear ones in the trim |
| `HELI_TRIM_PIVOT_MIN` | `1e-12` |  |  | Smallest pivot of the trim Jacobian (singular below) |
| `HELI_TRIM_COLL0` | `0.52` |  |  | First guess of the collective (hover trim, control-law-design.md 8.11) |
| `HELI_TRIM_FWD_V` | `10.0` |  | m/s | Ground speed above which the trim starts from the forward-flight guess |
| `HELI_TRIM_COLL0_FWD` | `0.45` |  |  | First guess of the collective in forward flight |
| `HELI_TRIM_LON0_FWD` | `0.2` |  |  | First guess of the longitudinal cyclic in forward flight |
| `HELI_TRIM_THETA0_FWD` | `(-0.05)` |  | rad | First guess of the pitch attitude in forward flight |
| `HELI_COS_THETA_MIN` | `0.05` |  |  | Smallest \|cos theta\| in the Euler-angle kinematics (no division by zero at 90 deg pitch) |
| `HELI_HOVER_HEIGHT` | `30.0` |  | m | Height of the hover reset |
| `HELI_CRUISE_HEIGHT` | `300.0` |  | m | Height of the cruise reset |
| `HELI_CRUISE_SPEED` | `40.0` |  | m/s | Speed of the cruise reset (about the speed of least power, trim table) |
| `HELI_START_GS_MAX` | `10.0` |  | m/s | Start speeds up to this are ground speeds (the flight control system holds ground speed there); above it they are airspeeds along the heading |
| `HELI_GROUND_COLL` | `0.05` |  |  | Collective servo setting on the ground (flat pitch) |
| `HELI_GROUND_PED` | `0.3` |  |  | Pedal servo setting on the ground (about the anti-torque of flat pitch) |
| `HELI_RNG_SEED` | `0x2545F491u` | `625341585` |  | Seed of the turbulence generator (any value except 0) |
| `HELI_CRASH_VZ` | `3.5` |  | m/s | Touchdown sink rate above which the landing is a crash |
| `HELI_CRASH_GS` | `15.0` |  | m/s | Touchdown ground speed above which the landing is a crash |
| `HELI_CRASH_ATT_DEG` | `20.0` |  | deg | Bank or pitch at touchdown above which the landing is a crash |
| `HELI_ROLLOVER_DEG` | `18.0` |  | deg | Bank on the ground above which the aircraft rolls over (dynamic rollover) |
| `HELI_ROTOR_CLEAR` | `0.3` |  | m | Rotor tip clearance above the ground below which the main rotor strikes |
| `HELI_CRASH_NR_MIN` | `10.0` |  | % | Rotor speed above which a tip touching the ground is a rotor strike |
| `HELI_CRASH_SINK` | `0.5` |  | m | Depth of the reference point below the ground that is a ground impact |
| `HELI_VMAX_STRUCT` | `95.0` |  | m/s | True airspeed above which the structure fails (well above the VNE of the class, about 80 m/s) |
| `HELI_NZ_MAX` | `3.5` |  | g | Airborne load factor above which the aircraft is overstressed |
| `HELI_NZ_MIN` | `(-1.0)` |  | g | Airborne load factor below which the aircraft is overstressed |
| `HELI_NR_OVERSPEED` | `125.0` |  | % | Rotor speed above which the rotor fails (overspeed) |

#### `sim/ig_host.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `IG_SOCK_BAD` | `INVALID_SOCKET` |  |  | [when _WIN32 is defined] |
| `IG_SOCK_BAD` | `(-1)` |  |  | [otherwise (#else of _WIN32)] |

#### `sim/ig_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `IG_PI` | `3.14159265358979323846` |  |  | (Units and mathematics) |
| `IG_DEG_PER_RAD` | `(180.0 / IG_PI)` | `57.2958` | deg/rad | (Units and mathematics) |
| `IG_RAD_PER_DEG` | `(IG_PI / 180.0)` | `0.0174533` | rad/deg | (Units and mathematics) |
| `IG_TWO_PI` | `(2.0 * IG_PI)` | `6.28319` | rad | (Units and mathematics) |
| `IG_FULL_CIRCLE_DEG` | `360.0` |  | deg | (Units and mathematics) |
| `IG_HALF_CIRCLE_DEG` | `180.0` |  | deg | (Units and mathematics) |
| `IG_LON_WRAP_OFFSET_DEG` | `540.0` |  | deg | geo.js: ((lon + 540) % 360) - 180 |
| `IG_S_PER_US` | `1.0e-6` |  | s/us | (Units and mathematics) |
| `IG_US_PER_MS` | `1000uLL` |  | us/ms | Microseconds per millisecond (the start of the simulation time in the IG Control timestamp) |
| `IG_MS_PER_S` | `1000.0` |  | ms/s | (Units and mathematics) |
| `IG_PERCENT` | `100.0` |  |  | (Units and mathematics) |
| `IG_HALF` | `0.5` |  |  | (Units and mathematics) |
| `IG_G_MPS2` | `9.80665` |  | m/s^2 | (Units and mathematics) |
| `IG_WGS84_A_M` | `6378137.0` |  | m | (Geodesy) |
| `IG_WGS84_F` | `(1.0 / 298.257223563)` | `0.00335281` |  | (Geodesy) |
| `IG_WGS84_E2` | `(IG_WGS84_F * (2.0 - IG_WGS84_F))` | `0.00669438` |  | First eccentricity squared |
| `IG_GEO_TINY_ANGLE_RAD` | `1.0e-12` |  | rad | Below this the point is the origin |
| `IG_GEO_TINY_DIST_M` | `1.0e-6` |  | m | Below this the point is the origin |
| `IG_GEO_CONVERGENCE_STEP_M` | `100.0` |  | m | Step north used to find the grid convergence |
| `IG_DEFAULT_ORIGIN_LAT_DEG` | `52.0` |  | deg | geo.js DEFAULT_ORIGIN |
| `IG_DEFAULT_ORIGIN_LON_DEG` | `5.0` |  | deg | (Geodesy) |
| `IG_DEFAULT_ORIGIN_ELEV_M` | `0.0` |  | m | (Geodesy) |
| `IG_LAT_LIMIT_DEG` | `90.0` |  | deg | (Geodesy) |
| `IG_ELEV_MIN_M` | `(-500.0)` |  | m | (Geodesy) |
| `IG_ELEV_MAX_M` | `9000.0` |  | m | (Geodesy) |
| `IG_PORT_MAX` | `65535L` |  |  | (Network) |
| `IG_DECIMAL` | `10` |  |  | Number base of ports in the command text |
| `IG_MSG_MAX_BYTES` | `1400u` |  | bytes | Largest message: one Ethernet frame less IP and UDP headers |
| `IG_RX_BUF_BYTES` | `2048u` |  | bytes | Receive buffer |
| `IG_RX_MAX_PER_POLL` | `64u` |  |  | Messages read per poll at most |
| `IG_ADDR_TEXT_MAX` | `96u` |  |  | "host:port" text |
| `IG_HOST_TEXT_MAX` | `80u` |  |  | Host name or address |
| `IG_WINSOCK_MAJOR` | `2u` |  |  | Winsock version requested |
| `IG_WINSOCK_MINOR` | `2u` |  |  | (Network) |
| `IG_REPORT_EVERY` | `600u` |  |  | Repeated link failures: event for the first and then every 600th |
| `IG_FRAME_HZ` | `60.0` |  | Hz | Entity, rates and articulated parts every frame |
| `IG_COMPONENT_EVERY` | `6u` |  | frames | Components (lights, engines, rotor, system, view mode): 10 Hz |
| `IG_COMPONENT_PHASE` | `1u` |  | frames | (Rates) |
| `IG_HOT_EVERY` | `2u` |  | frames | HOT requests: 30 Hz |
| `IG_HOT_PHASE` | `0u` |  | frames | (Rates) |
| `IG_ENV_EVERY` | `60u` |  | frames | Celestial, atmosphere, weather: 1 Hz |
| `IG_ENV_PHASE` | `2u` |  | frames | (Rates) |
| `IG_VIEW_EVERY` | `60u` |  | frames | View definition and control: 1 Hz |
| `IG_VIEW_PHASE` | `3u` |  | frames | (Rates) |
| `IG_WEB_EVERY` | `60u` |  |  | System web server component (the simulator's HTTP port): 1 Hz |
| `IG_WEB_PHASE` | `5u` |  |  | (Rates) |
| `IG_LINK_TIMEOUT_S` | `1.0` |  | s | No Start of Frame for this long: IG disconnected |
| `IG_FPS_WINDOW_S` | `1.0` |  |  | IG frame-rate averaging window |
| `IG_TX_HISTORY` | `64u` |  |  | Send times kept for the round-trip latency |
| `IG_HOT_STALE_S` | `2.0` |  |  | A HOT answer older than this is no longer used |
| `IG_OWNSHIP_ID` | `0u` |  |  | (Identifiers) |
| `IG_OWNSHIP_TYPE` | `135u` |  |  | Entity type of the light twin in the IG's model table |
| `IG_VIEW_ID` | `0u` |  |  | (Identifiers) |
| `IG_VIEW_GROUP` | `0u` |  |  | (Identifiers) |
| `IG_DATABASE` | `0` |  |  | Global (round-earth) database: no load requests |
| `IG_PART_MR_HUB` | `1u` |  | deg | Yaw = rotor azimuth (blade 1 over the tail = 0) |
| `IG_PART_MR_BLADE1` | `2u` |  | deg | Blades 1..4: roll = pitch, pitch = flap, yaw = lead-lag |
| `IG_PART_SWASHPLATE` | `6u` |  | deg | z = -rise (m), roll = right side down, pitch = front up |
| `IG_PART_SERVO_FWD` | `7u` |  | m | Servo rams fwd, left, right, tail: x = extension |
| `IG_PART_TR_HUB` | `11u` |  | deg | Yaw = fan azimuth |
| `IG_PART_TR_BLADES` | `12u` |  | deg | Roll = fan blade pitch |
| `IG_PART_CYCLIC` | `13u` |  | deg | Pitch = stick forward, roll = stick right |
| `IG_PART_COLLECTIVE` | `14u` |  | deg | Pitch = lever up |
| `IG_PART_PEDALS` | `15u` |  | m | x = right pedal forward |
| `IG_PART_SKIDS` | `16u` |  | m | z = gear travel relative to the fuselage (down positive) |
| `IG_PART_SEARCHLIGHT` | `17u` |  | deg | Yaw = pan right, pitch = tilt up |
| `IG_COMP_NAV_LIGHTS` | `1u` |  |  | Components of the ownship |
| `IG_COMP_STROBE` | `2u` |  |  | Components of the ownship |
| `IG_COMP_LANDING_LIGHT` | `3u` |  |  | Components of the ownship |
| `IG_COMP_SEARCHLIGHT` | `4u` |  |  | Components of the ownship |
| `IG_COMP_ENGINE1` | `5u` |  |  | Engine 2 is IG_COMP_ENGINE1 + 1 |
| `IG_COMP_ROTOR` | `7u` |  |  | (Identifiers) |
| `IG_COMP_SYS_ORIGIN` | `1u` |  |  | Components of the system (class System) and of the view |
| `IG_COMP_SYS_STATE` | `2u` |  |  | Components of the system (class System) and of the view |
| `IG_COMP_SYS_WEB` | `3u` |  |  | System component: the simulator's web server (State 1, Component Data 1 = its HTTP port), so the IG finds the display pages |
| `IG_COMP_VIEW_MODE` | `1u` |  |  | Components of the system (class System) and of the view |
| `IG_COMP_VIEW_GLANCE` | `2u` |  |  | View component: the cockpit view's glance at the panel (Component Data 1 = the glance presses, 2-6 = the glance look) |
| `IG_WORD_A` | `0u` |  |  | Component Data 1 |
| `IG_WORD_B` | `1u` |  |  | (Identifiers) |
| `IG_WORD_C` | `2u` |  |  | (Identifiers) |
| `IG_WORD_D` | `3u` |  |  | (Identifiers) |
| `IG_WORD_E` | `4u` |  |  | (Identifiers) |
| `IG_WORD_F` | `5u` |  |  | (Identifiers) |
| `IG_ACT_FWD` | `0u` |  |  | Servo order in the model |
| `IG_ACT_LEFT` | `1u` |  |  | Servo order in the model |
| `IG_ACT_RIGHT` | `2u` |  |  | Servo order in the model |
| `IG_ACT_TAIL` | `3u` |  |  | Servo order in the model |
| `IG_ALPHA_OPAQUE` | `255u` |  |  | Entity alpha |
| `IG_COS_MIN` | `1.0e-3` |  |  | Euler rates: cos(pitch) kept above this |
| `IG_NUM_TEXT_MAX` | `32u` |  |  | One number in the status text |
| `IG_HOT_ID_OWNSHIP` | `0u` |  |  | HOT requests |
| `IG_HOT_QUERIES` | `8u` |  |  | Point queries kept ("hot &lt;n> &lt;e>"); identifiers 1..8, count |
| `IG_MR_BLADES` | `4u` |  |  | (Rotor and drive geometry) |
| `IG_OMEGA_NOMINAL_RAD_S` | `41.5` |  |  | 100 % rotor speed |
| `IG_TR_GEAR_RATIO` | `9.07` |  |  | Fenestron to main rotor speed: the one value of the simulator, the ground station (visual_config.js TR_RATIO), the Unreal IG (AzosIG.h TrGearRatio) and the mock IG (tools/mock_cigi_ig.py TR_GEAR); tools/check_rules.py --check keeps them equal |
| `IG_NR_TURNING_PCT` | `5.0` |  | % | Rotor component "turning" above this rotor speed |
| `IG_CONING_AT_1G_DEG` | `2.5` |  | deg | Coning with thrust = weight at 100 % |
| `IG_CONING_MIN_DEG` | `(-2.0)` |  | deg | (Rotor and drive geometry) |
| `IG_CONING_MAX_DEG` | `8.0` |  | deg | (Rotor and drive geometry) |
| `IG_DROOP_DEG` | `1.5` |  | deg | Static droop of a stopped blade |
| `IG_LAG_AT_MCP_DEG` | `1.2` |  | deg | Blade lag behind the hub at maximum continuous power |
| `IG_MCP_W` | `HELI_P_MCP` | `432000.0` | W | Maximum continuous power of one engine, the scale of the blade lead-lag animation |
| `IG_MASS_KG` | `2700.0` |  | kg | Mass of the model |
| `IG_SERVO_STROKE_M` | `0.045` |  | m | Main servo extension at command +1 |
| `IG_TAIL_SERVO_STROKE_M` | `0.030` |  | m | Tail servo extension at command +1 |
| `IG_SWASH_FWD_ARM_M` | `0.25` |  | m | Forward servo ahead of the mast |
| `IG_SWASH_AFT_ARM_M` | `0.125` |  | m | Left and right servos behind the mast |
| `IG_SWASH_SIDE_ARM_M` | `0.2165` |  | m | Left and right servos either side of the centre line |
| `IG_CYCLIC_TRAVEL_DEG` | `12.0` |  | deg | Stick angle at full deflection |
| `IG_COLLECTIVE_TRAVEL_DEG` | `20.0` |  | deg | Lever angle from bottom to top |
| `IG_PEDAL_TRAVEL_M` | `0.08` |  | m | Pedal travel at full deflection |
| `IG_SKID_STIFFNESS_N_PER_M` | `400000.0` |  | m | Four contact points of 100 kN/m |
| `IG_SKID_TRAVEL_MAX_M` | `0.15` |  | m | (Rotor and drive geometry) |
| `IG_EYE_X_M` | `1.42` |  | m | Pilot's design eye (right-hand seat) ahead of the reference point |
| `IG_EYE_Y_M` | `0.38` |  | m | Pilot's eye right of the centre line (right-hand seat) |
| `IG_EYE_Z_M` | `(-0.18)` |  | m | Pilot's eye above the reference point (body z is down) |
| `IG_FOV_DEFAULT_DEG` | `96.01` |  | deg | Horizontal field of view: the cockpit view's resting look |
| `IG_VIEW_YAW_DEG` | `0.0` |  | deg | Cockpit view's resting look: yaw right of the nose (View Control) |
| `IG_VIEW_PITCH_DEG` | `(-12.0)` |  | deg | Cockpit view's resting look: pitch above the aircraft's nose (View Control) |
| `IG_GLANCE_YAW_DEG` | `(-15.0)` |  | deg | Glance at the panel: yaw right of the nose (15 deg left, toward the panel centre) |
| `IG_GLANCE_PITCH_DEG` | `(-24.0)` |  | deg | Glance at the panel: pitch above the nose (all five displays in view) |
| `IG_GLANCE_FOV_DEG` | `96.01` |  | deg | Glance at the panel: horizontal field of view |
| `IG_GLANCE_TIME_S` | `0.6` |  | s | Glance at the panel: eased in and out over this time (smoothstep) |
| `IG_GLANCE_HOLD_S` | `0.35` |  | s | Glance key (the IG's P) held this long or longer: the glance ends on release |
| `IG_FOV_MIN_DEG` | `20.0` |  | deg | (Views) |
| `IG_FOV_MAX_DEG` | `150.0` |  | deg | (Views) |
| `IG_NEAR_M` | `0.05` |  | m | (Views) |
| `IG_FAR_M` | `300000.0` |  | m | (Views) |
| `IG_TOWER_N_M` | `(-250.0)` |  | m | Default tower eye about the origin |
| `IG_TOWER_E_M` | `180.0` |  | m | (Views) |
| `IG_TOWER_HEIGHT_M` | `25.0` |  | m | Above the origin's elevation |
| `IG_SEARCH_PAN_DEFAULT_DEG` | `0.0` |  | deg | (Views) |
| `IG_SEARCH_TILT_DEFAULT_DEG` | `(-20.0)` |  | deg | (Views) |
| `IG_SEARCH_PAN_LIMIT_DEG` | `120.0` |  | deg | (Views) |
| `IG_SEARCH_TILT_MIN_DEG` | `(-90.0)` |  | deg | (Views) |
| `IG_SEARCH_TILT_MAX_DEG` | `10.0` |  | deg | (Views) |
| `IG_LANDING_LIGHT_HEIGHT_M` | `150.0` |  | m | Landing light on below this height with the rotor turning |
| `IG_LANDING_LIGHT_NR_PCT` | `50.0` |  | % | (Lights) |
| `IG_QNH_HPA` | `1013.25` |  |  | (Weather and time), hPa |
| `IG_HUMIDITY_DRY_PCT` | `50.0` |  | % | Humidity with no rain and good visibility |
| `IG_HUMIDITY_WET_PCT` | `95.0` |  | % | Humidity in rain or fog |
| `IG_FOG_VIS_M` | `1000.0` |  | m | Visibility below which the air counts as fog |
| `IG_CLOUD_THICK_MIN_M` | `300.0` |  | m | Cloud layer thickness at no cover |
| `IG_CLOUD_THICK_PER_COVER_M` | `1500.0` |  | m | ... plus this times the cover |
| `IG_CLOUD_TRANSITION_M` | `150.0` |  | m | (Weather and time) |
| `IG_CLOUD_VIS_M` | `60.0` |  | m | Visibility inside the cloud |
| `IG_COVER_OVERCAST` | `0.875` |  |  | 7 oktas and more: stratus |
| `IG_COVER_BROKEN` | `0.5` |  |  | 4 oktas and more: stratocumulus; less: cumulus |
| `IG_RAIN_HEAVY` | `0.7` |  |  | Rain above this under broken cloud: cumulonimbus |
| `IG_HOURS_PER_DAY` | `24.0` |  |  | (Weather and time), h/day |
| `IG_MINUTES_PER_HOUR` | `60.0` |  |  | (Weather and time), min/h |
| `IG_DEG_PER_HOUR` | `15.0` |  | deg/h | Earth rotation: local mean solar time = UTC + lon / 15 |
| `IG_TM_YEAR_BASE` | `1900` |  |  | struct tm years |
| `IG_TM_MONTH_BASE` | `1` |  |  | struct tm months start at 0 |
| `IG_NOON_H` | `12` |  |  | Hour used when normalising a date |
| `IG_YEAR_MIN` | `1900` |  |  | (Weather and time) |
| `IG_YEAR_MAX` | `2200` |  |  | (Weather and time) |
| `IG_MONTHS` | `12` |  |  | (Weather and time), count |
| `IG_DAYS_MAX` | `31` |  |  | (Weather and time), count |
| `IG_DATE_FIELDS` | `3` |  |  | yyyy-mm-dd, count |
| `IG_CMD_MAX` | `256u` |  |  | Command line copy |
| `IG_CMD_TOKENS` | `8u` |  |  | (Text) |
| `IG_STATUS_JSON_MAX` | `1536u` |  |  | Status object for the ground station |
| `IG_ARGS_SUB` | `2` |  |  | "ig &lt;sub>", "hot" + 1 |
| `IG_ARGS_SUB1` | `3` |  |  | "ig &lt;sub> &lt;a>" |
| `IG_ARGS_SUB2` | `4` |  |  | "ig &lt;sub> &lt;a> &lt;b>", "hot &lt;n> &lt;e>" is IG_ARGS_SUB1 |
| `IG_ARGS_SUB3` | `5` |  |  | "ig &lt;sub> &lt;a> &lt;b> &lt;c>" |
| `IG_TOK_A` | `2` |  |  | Token of the first argument of "ig &lt;sub>" |
| `IG_TOK_B` | `3` |  |  | (Text) |
| `IG_TOK_C` | `4` |  |  | (Text) |
| `IG_TOK_HOT_N` | `1` |  |  | "hot &lt;n> &lt;e>" |
| `IG_TOK_HOT_E` | `2` |  |  | (Text) |
| `IG_NED_DOWN` | `2u` |  |  | Down component of a north-east-down vector |
| `IG_COMP_SYS_AURAL` | `4u` |  |  | System component: the aural alert to play (State: 0 none, 1 warning, 2 caution; Data 1 = alerts so far, 2 = message number, 3 = 1 while an unacknowledged warning repeats, 4 = 1 when the IG plays the alerts) |
| `IG_COMP_SYS_MENU` | `5u` |  |  | System component: the controller's presses for the IG menu (Data 1 = open or close, 2 = up, 3 = down, 4 = select, 5 = back, 6 = left in the low 16 bits and right in the high 16 bits) |
| `IG_COMP_SYS_AURAL_TEXT` | `6u` |  |  | System component: the text of the aural alert (Data 1 to 6: up to 24 ASCII characters, 4 a word, first character in the high byte) |
| `IG_COMP_VIEW_LOOK` | `3u` |  |  | View component: the controller's look (State 1 while turning; Data 1 = right stick x, 2 = right stick y, -1..1, 3 = full-deflection rate deg/s) |
| `IG_EVENT_STATE` | `1u` |  |  | Event Notification identifier of the IG state event (IG to host, in every IG message) |
| `IG_EVT_WORD_FLAGS` | `0u` |  |  | IG state event: Event Data 1 holds the flags and the view |
| `IG_EVT_WORD_VOLUME` | `1u` |  |  | IG state event: Event Data 2 holds the volume (float 0..1) |
| `IG_EVT_WORD_REQUEST` | `2u` |  |  | IG state event: Event Data 3 holds the latest request (serial in the low 16 bits, code in bits 16..23) |
| `IG_EVT_MENU_OPEN` | `1u` |  |  | IG state flag: the menu is open |
| `IG_EVT_SOUND_ON` | `2u` |  |  | IG state flag: the IG plays sound (and the aural alerts) |
| `IG_EVT_MENU_AVAIL` | `4u` |  |  | IG state flag: the IG has a menu (OPTIONS opens it) |
| `IG_EVT_VIEW_SHIFT` | `8u` |  | bits | IG state flags: the IG's view (0..4) in bits 8..11 |
| `IG_EVT_VIEW_MASK` | `15u` |  |  | IG state flags: mask of the view after the shift |
| `IG_MENU_KEYS` | `7u` |  |  | Menu counters: open or close, up, down, select, back, left, right (the order of PAD_MENU_\*), count |
| `IG_MENU_KEY_TOGGLE` | `0u` |  |  | Menu counter of open or close (OPTIONS) |
| `IG_MENU_KEY_UP` | `1u` |  |  | Menu counter of up (D-pad up) |
| `IG_MENU_KEY_DOWN` | `2u` |  |  | Menu counter of down (D-pad down) |
| `IG_MENU_KEY_SELECT` | `3u` |  |  | Menu counter of select (cross) |
| `IG_MENU_KEY_BACK` | `4u` |  |  | Menu counter of back (circle) |
| `IG_MENU_KEY_LEFT` | `5u` |  |  | Menu counter of left (D-pad left) |
| `IG_MENU_KEY_RIGHT` | `6u` |  |  | Menu counter of right (D-pad right) |
| `IG_U16_MASK` | `65535u` |  |  | Low 16 bits of a data word |
| `IG_U16_BITS` | `16u` |  | bits | Bits of a half word |
| `IG_U8_MASK` | `255u` |  |  | Low 8 bits |
| `IG_CHARS_PER_WORD` | `4u` |  |  | ASCII characters in a component data word, count |
| `IG_BITS_PER_CHAR` | `8u` |  | bits | Bits of a character |
| `IG_AURAL_TEXT_MAX` | `25u` |  | bytes | Aural alert text with its terminating zero (24 characters fit the six data words) |
| `IG_CMD_QUEUE` | `8u` |  |  | Commands the IG can have waiting for the simulator (ig_host_pop_command), count |
| `IG_HOT_ASKS` | `16u` |  |  | Ownship terrain requests kept to match their answers: one per value of the 4-bit Host Frame Number LSN of the HOT response, count |
| `IG_VIEW_ACK_MSGS` | `30u` |  |  | IG messages after a view command of the host in which an older view of the IG's is not followed (about 0.5 s at 60 Hz), count |
| `IG_LOOK_RATE_DEG_S` | `90.0` |  | deg/s | Camera turn rate of the controller's look at full right-stick deflection |
| `IG_GROUND_MSL_MIN_M` | `(-500.0)` |  | m | Lowest IG terrain answer used as the ground (below: no terrain, the last answer holds) |
| `IG_GROUND_MSL_MAX_M` | `9000.0` |  | m | Highest IG terrain answer used as the ground |
| `IG_HOT_LEAD_MAX_S` | `0.2` |  | s | Longest lead of the terrain request ahead of the aircraft (its velocity times the round trip and half the request period) |
| `IG_HULL_SEG_MAX` | `40u` |  |  | Collision detection segments of the hull at most (Segment ID is 8 bits), count |
| `IG_HULL_SIDES_CABIN` | `6u` |  |  | Lines along the fuselage capsule, on its surface, count |
| `IG_HULL_SIDES_BOOM` | `4u` |  |  | Lines along the tail boom capsule, on its surface, count |
| `IG_HULL_SPOKES_MR` | `4u` |  |  | Diameters of the main rotor disc, count |
| `IG_HULL_RIM_MR` | `12u` |  |  | Chords round the edge of the main rotor disc, count |
| `IG_HULL_SPOKES_TR` | `2u` |  |  | Diameters of the tail rotor disc, count |
| `IG_MAT_TERRAIN` | `1u` |  |  | Material Mask bit and Material Code of the terrain |
| `IG_MAT_BUILDING` | `2u` |  |  | Material Mask bit and Material Code of a building |
| `IG_COLL_ARM_S` | `2.0` |  | s | After a start, and after an IG connects, a contact with the scenery counts once the hull has been clear of it for this long |
| `IG_COLL_ARM_MOVE_M` | `3.0` |  | m | After a start check that found the spot clear, a contact with the scenery counts as soon as the aircraft has moved this far from the checked spot |
| `IG_COLL_TERRAIN_S` | `0.3` |  | s | A rotor contact with the terrain counts when it lasts this long |
| `IG_COLL_GAP_S` | `0.2` |  | s | A terrain contact that stops for this long starts afresh |
| `IG_BELOW_TOL_M` | `3.0` |  | m | Skids this far under the terrain the IG draws, in the air: the aircraft is in the picture's ground |
| `IG_BELOW_COUNT` | `3u` |  |  | Terrain answers in a row with the skids under the drawn terrain before the flight ends as a crash (0.1 s at 30 Hz), count |
| `IG_SPOT_WAIT_S` | `45.0` |  | s | The simulator waits this long for the IG to check a start spot, then starts where it is |
| `IG_SPOT_MOVES_MAX` | `3u` |  |  | Moves to a clear spot for one start at most, count |
| `IG_SPOT_NEW_MS` | `2000u` |  | ms | A start counts as new for the start check for this long (simulation time); later only an aircraft on the ground is checked when an IG connects |
| `IG_SPOT_ORIGIN_M` | `1.0` |  | m | A ground start this near the origin is at the start location: its heading is kept for "fly again from the start location" |
| `IG_EVENT_SPOT` | `2u` |  |  | Event Notification identifier of the start check answer (IG to host) |
| `IG_SPOT_RESULT_SHIFT` | `16u` |  |  | Start check answer, Event Data 1: the result above the 16-bit serial, bit |
| `IG_SPOT_REASON_SHIFT` | `24u` |  |  | Start check answer, Event Data 1: the reason above the result, bit |
| `IG_COMP_SYS_CRASH_TEXT` | `7u` |  |  | System component: why the aircraft crashed (State 1 = it hit something, 2 = another crash; Instance ID = part 0 to 2 of the text; Data 1 to 6 = 24 ASCII characters, 4 a word, first character in the high byte) |
| `IG_CRASH_HIT` | `1u` |  |  | Crash text State: the aircraft hit an obstacle, a building or the terrain (COLLISION) |
| `IG_CRASH_OTHER` | `2u` |  |  | Crash text State: any other crash (CRASHED) |
| `IG_CRASH_TEXT_PARTS` | `3u` |  |  | Crash text components sent together (24 characters each), count |
| `IG_TEXT_CHARS` | `24u` |  | bytes | Characters in the six data words of a text component |
| `IG_SCENE_PHASE` | `3u` |  | frames | Frame phase of the 10 Hz crash text: f % IG_COMPONENT_EVERY == IG_SCENE_PHASE |
| `IG_STATE_FLAG_GROUND` | `1u` |  |  | Simulation state component, Data 3 bit 0: the aircraft is on the ground (skids loaded) |
| `IG_STATE_FLAG_CHECK` | `2u` |  |  | Simulation state component, Data 3 bit 1: the simulator waits for the start check (the IG hides the picture) |
| `IG_STATE_FLAG_MOVED` | `4u` |  |  | Simulation state component, Data 3 bit 2: this start was moved to a clear spot (Data 5: how far) |
| `IG_STATE_FLAG_SIM_GROUND` | `8u` |  |  | Simulation state component, Data 3 bit 3: Data 4 holds the simulator's ground under the aircraft (the IG draws it where it has no terrain) |
| `IG_EVT_SOLID` | `32u` |  |  | IG state flags, bit 5: the IG reports contacts of the hull with its scenery and checks start spots |
| `IG_EVT_NO_SCENERY` | `64u` |  |  | IG state flags, bit 6: the IG's scenery did not load where the aircraft is (network): it draws flat ground at the simulator's height (status ig.no_scenery, the overlay page's note) |
| `IG_SPOT_AIR_M` | `1.0` |  | m | Skids higher than this above the ground: the aircraft is in the air for the start check |
| `IG_COMP_SYS_AIDS` | `8u` |  |  | System component: pilot aids (State 1; Data 1 = engaged autopilot modes, the flight computers' AP_\* bits; Data 2 = IG_AIDS_FLAG_\* bits) |
| `IG_AIDS_PHASE` | `5u` |  | frames | Frame phase of the 10 Hz pilot aids component: f % IG_COMPONENT_EVERY == IG_AIDS_PHASE |
| `IG_AIDS_FLAG_REQUESTS` | `1u` |  |  | Pilot aids, Data 2 bit 0: the simulator takes the engine switch and autopilot requests of the IG's menu (an older one does not: the IG leaves those rows out) |
| `IG_AIDS_FLAG_FCS` | `2u` |  |  | Pilot aids, Data 2 bit 1: Data 1 holds the autopilot modes of the flight computers (their telemetry is coming) |
| `IG_AIDS_FLAG_GUIDE` | `4u` |  |  | Pilot aids, Data 2 bit 2: the simulator has the pilot guidance (overlay page, ui help and ui advice): the IG offers its help and advice rows |
| `IG_AIDS_FLAG_ADVICE` | `8u` |  |  | Pilot aids, Data 2 bit 3: alert advice is shown on the overlay (ui advice on) |
| `IG_AIDS_FLAG_HELP` | `16u` |  |  | Pilot aids, Data 2 bit 4: the controls and help card is shown on the overlay (ui help on) |
| `IG_AIDS_FLAG_MASTER_WARNING` | `32u` |  |  | Pilot aids, Data 2 bit 5: the cockpit's MASTER WARNING lamp is lit (the IG flashes it) |
| `IG_AIDS_FLAG_MASTER_CAUTION` | `64u` |  |  | Pilot aids, Data 2 bit 6: the cockpit's MASTER CAUTION lamp is lit |
| `IG_ENG_SW_GIVEN` | `1u` |  |  | Engine components, Data 4 = the engine control switch position (HAL_ENG_SW_\*: 0 OFF, 1 IDLE, 2 FLY) + this; 0: not given (an older simulator) |
| `IG_ENG_STATE_GIVEN` | `1u` |  |  | Engine components, Data 5 = the engine control state of the flight computers (fcs_eng_state_t: 0 OFF, 1 CRANK, 2 LIGHTOFF, 3 ACCEL, 4 IDLE, 5 FLY, 6 OEI, 7 RELIGHT, 8 SHUTDOWN, 9 MOTOR, 10 ABORT, 11 FAILED) + this; 0: not known (no flight computer telemetry, or an older simulator) |
| `IG_OBST_ENTITY_BASE` | `1000u` |  |  | Entity ID of the first obstacle: obstacle k of the set (0 to HAL_OBST_MAX - 1) is entity IG_OBST_ENTITY_BASE + k |
| `IG_OBST_TYPE_BASE` | `200u` |  |  | Entity Type of a block; cylinder, wall and roof follow (the type is this plus the shape, obs_shape_t) |
| `IG_DEST_ENTITY_ID` | `1100u` |  |  | Entity ID of the mission destination marker |
| `IG_DEST_TYPE` | `210u` |  |  | Entity Type of the mission destination marker |
| `IG_COMP_OBST_SHAPE` | `20u` |  |  | Entity component of an obstacle entity (Instance ID = its Entity ID): its shape (State) and sizes (Data 1 = half length m, 2 = half width m, 3 = height m, floats; 4 = flags; 5 = obstacle number and channel group; 6 = radius of the simulator's Earth sphere m, float) |
| `IG_OBST_FLAG_GROUNDED` | `1u` |  |  | Obstacle shape, Data 4 bit 0: the obstacle stands on the ground (the IG draws it down to its terrain) |
| `IG_OBST_FLAG_HIDDEN` | `2u` |  |  | Obstacle shape, Data 4 bit 1: the obstacle is hidden from the flight computers (the IG draws it all the same) |
| `IG_OBST_GROUP_SHIFT` | `16u` |  |  | Obstacle shape, Data 5: the channel group above the 16-bit obstacle number, bit |
| `IG_OBST_GROUNDED_M` | `5.0` |  | m | An obstacle whose bottom is less than this above the simulator's ground under its centre stands on the ground |
| `IG_COMP_SYS_OBST` | `9u` |  |  | System component: the obstacle set (Data 1 = revision, 2 = obstacles, 3 = obstacle number of the proximity alert, 4 = obstacle number hit, 5 = flags: bit 0 a destination is marked) |
| `IG_SET_FLAG_DEST` | `1u` |  |  | Obstacle set, Data 5 bit 0: the destination marker entity is active |
| `IG_OBST_SLOTS` | `33u` |  |  | Entity slots the obstacles take turns in: one per obstacle of the set (HAL_OBST_MAX, 32), and the destination marker |
| `IG_FILL_STEADY` | `1u` |  |  | Obstacle slots sent in every frame when nothing changed (all 33 in 0.55 s: a late IG has them within a second), count |
| `IG_OBST_GONE_SENDS` | `3u` |  |  | An obstacle slot no longer used is sent as destroyed this many times (each pass of the slots), then left alone |
| `IG_EVT_DEST_DRAWN` | `16u` |  |  | IG state flags, bit 4: the IG draws the destination marker |
| `IG_EVT_OBST_SHIFT` | `16u` |  |  | IG state flags, bits 16-23: obstacles the IG draws, bit |
| `IG_EVT_OBST_MASK` | `255u` |  |  | IG state flags: mask of the obstacle count after the shift |
| `IG_COMP_SYS_ROUTE` | `10u` |  |  | System component: the FMS route (State 1: a route is sent; Data 1-2 = latitude and 3-4 = longitude of its reference point, deg, doubles; 5 = route serial; 6 = points, active point, path state and flags) |
| `IG_COMP_SYS_ROUTE_PT` | `11u` |  |  | System component, Instance ID = the point (0 .. PLN_PATH_MAX - 1): one point of the route (Data 1 = latitude and 2 = longitude from the reference point, deg, floats; 3 = altitude m MSL; 4 = fly-by turn radius m, 0 none; 5 = type, flags and route waypoint; 6 = route serial) |
| `IG_ROUTE_ACTIVE_SHIFT` | `8u` |  |  | Route, Data 6: the active point (the point the FMS flies to; point 0 straight from the aircraft) in bits 8-15, above the point count in bits 0-7, bit |
| `IG_ROUTE_STATE_SHIFT` | `16u` |  |  | Route, Data 6: the path state (fcs_path_state_t: 0 OFF, 1 PLANNING, 2 READY, 3 FAILED, 4 HOLD) in bits 16-23, bit |
| `IG_ROUTE_FLAGS_SHIFT` | `24u` |  |  | Route, Data 6: the flags (IG_ROUTE_FLAG_\*) in bits 24-31, bit |
| `IG_ROUTE_FLAG_ENGAGED` | `1u` |  |  | Route flags, bit 0: the FMS mode is engaged |
| `IG_ROUTE_FLAG_UNDERWAY` | `2u` |  |  | Route flags, bit 1: the mission is under way (take-off to landing): the active point is the one flown to |
| `IG_ROUTE_FLAG_TURN` | `4u` |  |  | Route flags, bit 2: the aircraft flies the fly-by turn at the point before the active one |
| `IG_ROUTE_FLAG_REPLAN` | `8u` |  |  | Route flags, bit 3: the points sent are the last complete path while a new one is planned or arrives |
| `IG_RPT_FLAGS_SHIFT` | `8u` |  |  | Route point, Data 5: the planner's flags (PLN_F_\*) in bits 8-15, above the waypoint type (HAL_WPT_\*) in bits 0-7, bit |
| `IG_RPT_WPT_SHIFT` | `16u` |  |  | Route point, Data 5: the route waypoint the point is, or leads to, in bits 16-23, bit |
| `IG_ROUTE_FILL_STEADY` | `1u` |  |  | Route points sent in every frame when nothing changed (all 48 in 0.8 s: an IG that missed one has it within a second), count |
| `IG_DEG_PER_GEO_CODE` | `8.381903171539307e-8` |  | deg | Degrees of one position code of a WGS-84 position (hal_geo_t): 180 / 2^31 |
| `IG_CM_PER_M` | `100.0` |  | m | Centimetres in a metre (the route's reference elevation is in cm), cm/m |
| `IG_COMP_SYS_VISION` | `12u` |  |  | System component: the vision computer's latest report (Data 1 = flags, 2 = report status bits HAL_VIS_ST_\*, 3 = obstacles reported, 4 = report counter, 5 = picture frame counter, 6 = age of the picture ms) |
| `IG_VIS_FLAG_ON` | `1u` |  |  | Vision report, Data 1 bit 0: the vision computer is powered |
| `IG_VIS_FLAG_REPORT` | `2u` |  |  | Vision report, Data 1 bit 1: a report has arrived on a link to the lanes (Data 2 to 6 are its) |
| `IG_VIS_FLAG_CAMERAS` | `4u` |  |  | Vision report, Data 1 bit 2: the cameras are powered |
| `IG_SENSED_ENTITY_BASE` | `1200u` |  |  | Entity ID of the first sensed box: obstacle k of the vision computer's report (0 to HAL_VIS_OBST_MAX - 1) is entity IG_SENSED_ENTITY_BASE + k |
| `IG_SENSED_TYPE` | `220u` |  |  | Entity Type of a sensed box (the IG draws it over the vision camera's picture, not in the world) |
| `IG_COMP_SENSED_BOX` | `21u` |  |  | Entity component of a sensed box (Instance ID = its Entity ID): State = flags; Data 1 = half length m, 2 = half width m, 3 = height m (floats); 4 = identity, confidence % and age; 5 = picture frame counter of the report |
| `IG_SENSED_FLAG_OPEN` | `1u` |  |  | Sensed box State bit 0: its top was not seen (it is at least the height given) |
| `IG_SENSED_FLAG_NEW` | `2u` |  |  | Sensed box State bit 1: first reported with this picture |
| `IG_SENSED_CONF_SHIFT` | `8u` |  |  | Sensed box, Data 4: the confidence % in bits 8-15, above the identity in bits 0-7, bit |
| `IG_SENSED_AGE_SHIFT` | `16u` |  |  | Sensed box, Data 4: the pictures it has been reported in, bits 16-23, bit |
| `IG_SENSED_MIN_HEIGHT_M` | `1.0` |  | m | Least height of a sensed box sent (its top below the ground under it, where the IG's terrain and the simulator's differ) |
| `IG_VISCAM_VIEW_ID` | `1u` |  |  | View ID (component Instance ID) of the vision camera: the left camera of the forward stereo pair (view 0 is the pilot's) |
| `IG_COMP_VIEW_VISCAM` | `4u` |  | frames per second | View component of the vision camera: State 1 the cameras are powered; Data 1-3 = place x forward, y right, z down m from the reference point, 4 = pitch deg (up positive), 5 = focal length px (floats), 6 = width px (bits 0-11), height px (bits 12-23) (bits 24-31) |
| `IG_COMP_VIEW_VISCAM_PRESS` | `5u` |  |  | View component of the vision camera: Data 1 = presses that show or hide the IG's vision camera inset (controller R3 and "ig camera"), counted since the start |
| `IG_VISCAM_SIZE_MASK` | `4095u` |  |  | Vision camera, Data 6: mask of the width and of the height (12 bits each) |
| `IG_VISCAM_H_SHIFT` | `12u` |  |  | Vision camera, Data 6: the height in pixels in bits 12-23, bit |
| `IG_VISCAM_FPS_SHIFT` | `24u` |  |  | Vision camera, Data 6: the frames per second in bits 24-31, bit |
| `IG_EVT_ROUTE_ON` | `8u` |  |  | IG state flags, bit 3: the IG's "Show route" is on (it draws the route the host sends) |
| `IG_EVT_VISCAM_ON` | `128u` |  |  | IG state flags, bit 7: the IG shows the vision camera inset |
| `IG_EVT_ROUTE_SHIFT` | `24u` |  |  | IG state flags, bits 24-31: route points the IG draws, bit |
| `IG_EVT_ROUTE_MASK` | `255u` |  |  | IG state flags: mask of the route point count after the shift |
| `IG_OWNER_PORT_OFFSET` | `1000u` |  |  | The owner port of an IG on this computer: the IG's UDP port plus this (minus when that passes 65535) |
| `IG_OWNER_WAIT_S` | `1.0` |  | s | How long a simulator taking the IG waits for the one that has it to let go before it sends anyway |
| `IG_OWNER_RETRY_S` | `0.1` |  | s | Interval of the attempts to take the owner port while another simulator holds it |
| `IG_OWNER_MSG_MAX` | `64u` |  | bytes | Largest owner message read or written ("AZOS-IG-RELEASE &lt;port> &lt;pid> &lt;IG address> &lt;IG port>") |
| `IG_OWNER_RELEASE` | `"AZOS-IG-RELEASE"` |  |  | First word of the message that asks the simulator holding an IG to let go of it |
| `IG_MENU_RELEASE_S` | `10.0` |  | s | The IG silent this long with its menu open (killed, hung): the menu's pause is given back |

#### `sim/lidar_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `LID_COLS` | `160` |  |  | Beams across the scan (columns), count |
| `LID_ROWS` | `96` |  |  | Beams down the scan (rows), count |
| `LID_STEP_DEG` | `0.25` |  | deg | Angle between two beams, across and down; also the beam's square footprint |
| `LID_TILT_DEG` | `3.0` |  | deg | Nominal boresight below the body x axis |
| `LID_POS_X_M` | `2.0` |  | m | Optical centre ahead of the reference point (body x) |
| `LID_POS_Z_M` | `0.7` |  | m | Optical centre below the reference point (body z) |
| `LID_ROT_X_DEG` | `0.05` |  | deg | Mounting error of the unit about its x axis (right), as built |
| `LID_ROT_Y_DEG` | `(-0.04)` |  | deg | Mounting error about its y axis (down), as built |
| `LID_ROT_Z_DEG` | `0.03` |  | deg | Mounting error about its z axis (along the boresight), as built |
| `LID_R0_M` | `2000.0` |  | m | Range at which a 10 % Lambertian surface square to the beam gives the detection threshold, without extinction or daylight |
| `LID_RHO_REF` | `0.1` |  |  | Reflectance of the reference surface of LID_R0_M, 1 |
| `LID_RHO_GROUND` | `0.25` |  |  | Reflectance of the ground at 1.55 um, 1 |
| `LID_RHO_CONCRETE` | `0.3` |  |  | Reflectance of the obstacles' concrete at 1.55 um, 1 |
| `LID_RHO_WIRE` | `0.4` |  |  | Reflectance of a weathered aluminium conductor at 1.55 um, 1 |
| `LID_BG_K` | `0.5` |  |  | Rise of the detection threshold in full daylight (light 1, a clear noon): the sun's background noise, 1 |
| `LID_SAT_DB` | `50.0` |  |  | Return above the threshold at which the receiver saturates (intensity code 255), dB |
| `LID_INT_PER_DB` | `4.0` |  |  | Intensity code per dB above the threshold (code 255: saturated), 1/dB |
| `LID_RANGE_MIN_M` | `3.0` |  | m | Range gate: echoes nearer are not reported (but the window's own echo when it is obscured) |
| `LID_RANGE_MAX_M` | `3000.0` |  | m | Farthest range reported (the range word's span at 0.05 m: 3276 m) |
| `LID_RANGE_NOISE_M` | `0.05` |  | m | Range noise of an echo, one sigma |
| `LID_SUB` | `3` |  |  | Sub-rays across and down a beam for the obstacles (LID_SUB^2 a beam): the share of the beam an obstacle covers, count |
| `LID_LAMBDA_RATIO` | `2.818` |  |  | Wavelength over that of visibility (1550 nm / 550 nm), for the Kim haze model, 1 |
| `LID_KIM_VIS_HI_M` | `6000.0` |  | m | Visibility above which haze extinction scales with the wavelength to the power -1.3 (Kim): 1.55 um sees through haze about four times farther than the eye |
| `LID_KIM_Q_HI` | `1.3` |  |  | Exponent of the Kim model above LID_KIM_VIS_HI_M, 1 |
| `LID_KIM_VIS_LO_M` | `500.0` |  | m | Visibility below which fog's extinction is the same at every wavelength (q = 0); from there to 1 km q = V - 0.5 (V in km), from 1 to 6 km q = 0.16 V + 0.34 |
| `LID_EXT_ERR` | `0.05` |  |  | Error of the unit's own measure of the extinction (from the backscatter of its near range), relative, 1 |
| `LID_SUN_DEG` | `1.0` |  | deg | A beam within this of the sun gets no echo: the sun fills the receiver |
| `LID_RAIN_P` | `0.03` |  |  | Share of the beams with an echo from rain drops in the heaviest rain (rain 1), scaled by the rain, 1 |
| `LID_RAIN_NEAR_M` | `4.0` |  | m | Nearest range of a rain echo |
| `LID_RAIN_FAR_M` | `50.0` |  | m | Farthest range of a rain echo (beyond, a drop's echo is below the threshold) |
| `LID_RAIN_RHO` | `0.0001` |  |  | Reflectance of the drops a beam meets, as a surface filling it, 1 |
| `LID_PERIOD_STEPS` | `160u` |  |  | Simulation steps between two scans (10 a second), at the cameras' exposure: one frame sync triggers both, steps |
| `LID_LATENCY_STEPS` | `96u` |  |  | From the scan's reference time to its delivery (60 ms, as the cameras), steps |
| `LID_COLS_PER_STEP` | `2` |  |  | Columns of the scan drawn in one simulation step, count |
| `LID_BLOOM_SPREAD` | `2` |  |  | Failure bloom: each echo spreads to the empty beams this far either side, every echo saturated, beams |
| `LID_WINDOW_M` | `0.3` |  | m | Failure blind: the obscured window's own echo, given in every beam |
| `LID_BLIND_LEAK` | `0.1` |  |  | Failure blind: share of the beams that still see past the window, as a last echo, 1 |
| `LID_OBST_SURFS` | `2` |  |  | Obstacle surfaces kept per beam: the nearest with the sub-rays within LID_RES_M of it, then the nearest of the rest with all the rest, count |
| `LID_RES_M` | `1.5` |  | m | Range resolution: surfaces of a beam nearer together than this give one echo |
| `LID_SLOPE_MAX` | `1.0` |  |  | Steepest terrain the ground search allows for: a step is the height above the ground over the ray's descent plus this (45 deg), 1 |
| `LID_MARCH_MIN_M` | `1.0` |  | m | Shortest step of the ground search (a ridge thinner than this may be stepped over) |
| `LID_MARCH_MAX_M` | `50.0` |  | m | Longest step of the ground search |
| `LID_MARCH_REUSE` | `0.9` |  |  | A row's ground search starts at this times the ground range of the row below it, 1 |
| `LID_BISECT` | `8` |  |  | Halvings of the last step of the ground search (a 50 m step to 0.2 m), count |
| `LID_NEAR_Z_M` | `0.5` |  | m | An obstacle with a corner nearer the lidar's plane than this is searched for in every beam |
| `LID_CORNER_STEP` | `2` |  |  | Step from -1 to 1 over an obstacle's corners along and across it, count |
| `LID_DIR_EPS` | `1.0e-9` |  |  | A direction component below this is taken as parallel, 1 |
| `LID_BIG` | `1.0e9` |  | m | Larger than any range |
| `LID_SEED` | `1550u` |  |  | Seed of the lidar's noise, mixed with the scan counter and the column |
| `LID_JSON_MAX` | `512` |  | bytes | Largest "lidar" object of the status message |
| `LID_HALF` | `0.5` |  |  | One half, 1 |
| `LID_TWO` | `2.0` |  |  | Two: the light goes out and back, 1 |
| `LID_TEN` | `10.0` |  |  | Decibels per decade of power, 1 |
| `LID_M_PER_KM` | `1000.0` |  | m/km | Metres in a kilometre (the Kim model's visibility is in km) |
| `LID_KIM_A` | `0.16` |  |  | Kim model from 1 to 6 km: q = LID_KIM_A V + LID_KIM_B, 1/km |
| `LID_KIM_B` | `0.34` |  |  | Kim model from 1 to 6 km, constant term, 1 |
| `LID_KIM_C` | `0.5` |  |  | Kim model from 0.5 to 1 km: q = V - LID_KIM_C, km |

#### `sim/mission_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `SIM_MISSION_JSON_MAX` | `32768u` |  | bytes | Size of the mission JSON object written by sim_mission_json |
| `SIM_MISSION_CRC_FLIP` | `1u` |  |  | Bit flipped in a lane's route CRC by `route corrupt` |
| `SIM_MISSION_WPT_TEXT` | `128` |  | bytes | Longest waypoint text of `route load` (n,e,alt,spd,type) |
| `SIM_MISSION_REASON_MAX` | `160` |  | bytes | Longest route-status reason in the mission JSON |
| `SIM_MISSION_R2D` | `(180.0 / 3.14159265358979)` | `57.2958` | deg/rad | Degrees per radian |
| `SIM_MISSION_DEG_TURN` | `360.0` |  | deg | Degrees in a full turn |
| `SIM_MISSION_ARG` | `2` |  |  | Position of the first argument in a `route` command |
| `SIM_MISSION_ENGAGE_DELAY_S` | `0.5` |  | s | "route engage" with the game controller: from putting its lever in the detent to the FMS button |
| `SIM_MISSION_TERRAIN_STEP_M` | `500.0` |  | m | An uploaded route is checked against the simulator's terrain grids every this many metres |
| `SIM_MISSION_TERRAIN_MID` | `0.5` |  |  | Fraction along each checked piece of a route where the terrain grids are looked up (its middle) |
| `SIM_MISSION_M_PER_KM` | `1000.0` |  | m/km | Metres per kilometre |
| `SIM_MISSION_CM_PER_M` | `100.0` |  | m | Units of the uploaded altitudes (cm) and speeds (cm/s) per metre (per m/s), cm/m |
| `SIM_MISSION_S32_MIN` | `(-2147483648.0)` |  |  | Lowest value of a signed 32-bit field of the route |
| `SIM_MISSION_S32_MAX` | `2147483647.0` |  |  | Highest value of a signed 32-bit field of the route |
| `SIM_MISSION_U16_MAX` | `65535.0` |  |  | Highest value of the 16-bit speed field of the route (655.35 m/s) |
| `SIM_MISSION_U32_MAX` | `4294967295.0` |  |  | Highest number of a plan request (`route plan &lt;number>`) |
| `SIM_MISSION_PERCENT` | `100.0` |  | % | Per cent of a ratio |
| `SIM_MISSION_DETENT_TOL` | `0.01` |  |  | "route engage" leaves the game controller's lever alone when it is this close to the detent |

#### `sim/mon_host_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `MONH_TICKS_PER_FRAME` | `8u` |  |  | Simulator steps per frame of a lane monitor, steps |
| `MONH_WDG_FRAMES` | `3u` |  | frames | Frames without a toggle of the watchdog output after which the monitor's watchdog bites |
| `MONH_CLOCK_FAULT` | `0.85` |  |  | Oscillator counts per frame, as a share of the nominal, while the "clock" failure is injected |
| `MONH_RESET_HOLD_S` | `1.0` |  | s | Time the MON RESET button stays pressed after the "mon reset" command |
| `MONH_ROUND` | `0.5` |  |  | Added before floor() to round a value to the nearest count, count |
| `MONH_STATS_LINE` | `256u` |  |  | Longest line of the margin statistics (AZOS_MON_STATS), chars |

#### `sim/noise_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `NZP_PI` | `PHYS_PI` | `3.14159` |  | pi (the simulator value, PHYS_PI) |
| `NZP_D2R` | `(NZP_PI / 180.0)` | `0.0174533` | rad/deg | Degrees to radians |
| `NZP_G` | `PHYS_G0` | `9.80665` | m/s^2 | Standard gravity (PHYS_G0) |
| `NZP_RHO0` | `PHYS_RHO0` | `1.225` | kg/m^3 | ISA sea-level density (PHYS_RHO0) |
| `NZP_ISA_T0_K` | `PHYS_T0_K` | `288.15` |  | ISA sea-level temperature (PHYS_T0_K), K |
| `NZP_C_TO_K` | `PHYS_C_TO_K` | `273.15` |  | Celsius to kelvin offset (PHYS_C_TO_K), K |
| `NZP_FT` | `0.3048` |  | m | Foot |
| `NZP_MG` | `(1.0e-3 * NZP_G)` | `0.00980665` | m/s^2 | Milli-g (1e-3 NZP_G) |
| `NZP_PER_HOUR` | `(1.0 / 3600.0)` | `0.000277778` |  | Per hour to per second, h/s |
| `NZP_SQRT_HOUR` | `60.0` |  |  | sqrt(3600 s): unit/sqrt(h) to unit/sqrt(s), sqrt(s/h) |
| `NZP_UNIFORM_SPAN` | `SIM_U11_SPAN` | `2.0` |  | U(0,1) to U(-1,1): 2u - 1 |
| `NZP_UNIFORM_SHIFT` | `1.0` |  |  | U(0,1) to U(-1,1): 2u - 1 |
| `NZP_STEP_HZ` | `1600.0` |  | Hz | Simulator step (AZOS tick) |
| `NZP_SEED_DEFAULT` | `1u` |  |  | Default noise seed |
| `NZP_SEED_TAG_UNIT` | `0x554E4954u` | `1431193940` |  | Seed stream tag: unit constants |
| `NZP_SEED_TAG_RUN` | `0x52554E30u` | `1381322288` |  | Seed stream tag: run-time noise |
| `NZP_SEED_TAG_COMMON` | `0x434F4D4Du` | `1129270605` |  | Seed stream tag: shared environment |
| `NZP_IMU_SLOW_DT` | `0.01` |  | s | Update period of the IMU bias processes |
| `NZP_SCALE_MAX` | `10.0` |  |  | Largest per-sensor scale accepted by "noise" |
| `NZP_HIGH_RANDOM` | `2.5` |  |  | Level "high": multiplier on white noise and random processes |
| `NZP_HIGH_ENV` | `2.0` |  |  | Level "high": multiplier on environmental disturbances |
| `NZP_HIGH_CAL` | `1.5` |  |  | Level "high": multiplier on calibration constants (biases, scale factors, misalignment, offsets): units at the edge of their specification |
| `NZP_THERMAL_DT` | `1.0` |  | s | Thermal model update period |
| `NZP_BAY_RISE_C` | `22.0` |  | deg C | Powered bay temperature above OAT |
| `NZP_BAY_RISE_SPREAD_C` | `4.0` |  | deg C | Lane-to-lane spread of the rise (uniform +/-) |
| `NZP_BAY_TAU` | `900.0` |  | s | Bay thermal time constant |
| `NZP_IMU_SELF_HEAT_C` | `8.0` |  | deg C | IMU internal rise above the bay |
| `NZP_IMU_TAU` | `300.0` |  | s | IMU thermal time constant |
| `NZP_T_CAL_C` | `25.0` |  | deg C | Calibration reference temperature |
| `NZP_IMU_FILTER_HZ` | `66.0` |  | Hz | Internal -3 dB filter |
| `NZP_GYRO_ARW` | `(0.15 * NZP_D2R / NZP_SQRT_HOUR)` | `4.36332e-05` | rad/sqrt | ARW 0.15 deg/sqrt(h) (datasheet) (s) |
| `NZP_GYRO_BI` | `(0.3 * NZP_D2R * NZP_PER_HOUR)` | `1.45444e-06` | rad/s | Bias instability 0.3 deg/h (datasheet) |
| `NZP_GYRO_BI_TAU` | `300.0` |  | s | Correlation time of the bias-instability process |
| `NZP_GYRO_RRW` | `(0.02 * NZP_D2R * NZP_PER_HOUR / NZP_SQRT_HOUR)` | `1.61605e-09` | rad/s/sqrt | Rate random walk 0.02 deg/h/sqrt(h) (assumed) (s) |
| `NZP_GYRO_TURNON` | `(5.0 * NZP_D2R * NZP_PER_HOUR)` | `2.42407e-05` | rad/s | Turn-on bias 1 sigma 5 deg/h (assumed) |
| `NZP_GYRO_TC` | `(0.1 * NZP_D2R * NZP_PER_HOUR)` | `4.84814e-07` | rad/s/K | Residual bias tempco 1 sigma 0.1 deg/h/K (assumed, within the +/-10 deg/h rms gradient spec) |
| `NZP_GYRO_SF` | `500.0e-6` |  |  | Scale-factor accuracy +/-500 ppm (datasheet), bound |
| `NZP_GYRO_MIS` | `1.0e-3` |  | rad | Misalignment +/-1 mrad (datasheet), bound |
| `NZP_GYRO_RANGE` | `(400.0 * NZP_D2R)` | `6.98132` | rad/s | Input range +/-400 deg/s (datasheet) |
| `NZP_GYRO_LSB` | `(0.22 * NZP_D2R * NZP_PER_HOUR)` | `1.06659e-06` | rad/s | Output resolution 0.22 deg/h (datasheet) |
| `NZP_ACC_VRW` | `(0.07 / NZP_SQRT_HOUR)` | `0.00116667` | m/s/sqrt | VRW 0.07 m/s/sqrt(h) (datasheet) (s) |
| `NZP_ACC_BI` | `(0.05 * NZP_MG)` | `0.000490333` | m/s^2 | Bias instability 0.05 mg (datasheet) |
| `NZP_ACC_BI_TAU` | `300.0` |  | s | Correlation time of the accelerometer bias process |
| `NZP_ACC_TURNON` | `(0.75 * NZP_MG)` | `0.00735499` | m/s^2 | Turn-on bias 1 sigma 0.75 mg (assumed, within the +/-2 mg rms gradient spec) |
| `NZP_ACC_TC` | `(0.02 * NZP_MG)` | `0.000196133` | m/s^2/K | Residual bias tempco 1 sigma 0.02 mg/K (assumed) |
| `NZP_ACC_SF` | `300.0e-6` |  | fraction | Scale-factor error bound 300 ppm (assumed) |
| `NZP_ACC_MIS` | `1.0e-3` |  | rad | Misalignment +/-1 mrad (datasheet), bound |
| `NZP_ACC_RANGE` | `(10.0 * NZP_G)` | `98.0665` | m/s^2 | Input range +/-10 g (STIM300 10 g variant) |
| `NZP_ACC_LSB` | `(2.0e-6 * NZP_G)` | `1.96133e-05` | m/s^2 | Output resolution about 2 micro-g (assumed from 24-bit output) |
| `NZP_ALLAN_GM_PEAK` | `0.62` |  |  | Peak Allan deviation of a Gauss-Markov process / its sigma |
| `NZP_BLADES` | `4.0` |  |  | Main-rotor blades: dominant vibration at 4/rev |
| `NZP_HARM2` | `2.0` |  |  | Second blade-passage harmonic (8/rev) multiple of N/rev |
| `NZP_VIB_POINTS` | `10` |  |  | Points of the 4/rev level table |
| `NZP_VIB_SPEEDS` | `{ 0.0, 5.0, 10.0, 15.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0 }` |  | m/s | True airspeed of the 4/rev level table |
| `NZP_VIB_LEVELS` | `{ 0.05, 0.07, 0.10, 0.12, 0.10, 0.05, 0.04, 0.05, 0.07, 0.10 }` |  |  | 4/rev vertical acceleration amplitude at the IMU, g: hover, transition peak near 15 m/s, minimum in cruise, rising at high speed |
| `NZP_VIB_GROUND_G` | `0.03` |  | g | 4/rev level on the skids at 100 % NR |
| `NZP_VIB_NR_MIN` | `20.0` |  | % | No rotor vibration below this NR |
| `NZP_VIB_NR_REF` | `100.0` |  | % | Reference NR of the table |
| `NZP_VIB_X_RATIO` | `0.35` |  |  | Longitudinal / vertical 4/rev amplitude |
| `NZP_VIB_Y_RATIO` | `0.45` |  |  | Lateral / vertical 4/rev amplitude |
| `NZP_VIB_X_PHASE` | `(40.0 * NZP_D2R)` | `0.698132` | rad | Longitudinal phase relative to vertical |
| `NZP_VIB_Y_PHASE` | `(-70.0 * NZP_D2R)` | `-1.22173` | rad | Lateral phase relative to vertical |
| `NZP_VIB_8REV_RATIO` | `0.3` |  |  | 8/rev / 4/rev amplitude |
| `NZP_VIB_1REV_Y_G` | `0.015` |  | g | 1/rev lateral (rotor imbalance after track and balance, ~0.2 in/s) |
| `NZP_VIB_1REV_Z_G` | `0.007` |  | g | 1/rev vertical |
| `NZP_VIB_ANG_REF_G` | `0.08` |  | g | 4/rev level at which the angular amplitudes below apply |
| `NZP_VIB_ANG_PQ` | `(0.25 * NZP_D2R)` | `0.00436332` | rad/s | 4/rev roll and pitch rate amplitude |
| `NZP_VIB_ANG_R` | `(0.08 * NZP_D2R)` | `0.00139626` | rad/s | 4/rev yaw rate amplitude |
| `NZP_VIB_MOD_SIGMA` | `0.15` |  |  | Relative amplitude modulation (beating), 1 sigma |
| `NZP_VIB_MOD_TAU` | `2.0` |  | s | Modulation correlation time |
| `NZP_MOUNT_GAIN_SPREAD` | `0.15` |  | fraction | Lane IMU mount transmissibility spread (uniform +/-) |
| `NZP_MOUNT_PHASE_SPREAD` | `(15.0 * NZP_D2R)` | `0.261799` | rad | Lane IMU mount phase spread at 4/rev (uniform +/-) |
| `NZP_AHRS_HZ` | `100.0` |  | Hz | Output rate |
| `NZP_AHRS_LEVEL` | `(0.15 * NZP_D2R)` | `0.00261799` | rad | Levelling error per power-on, 1 sigma |
| `NZP_AHRS_GM` | `(0.05 * NZP_D2R)` | `0.000872665` | rad | Slow attitude wander, 1 sigma |
| `NZP_AHRS_GM_TAU` | `60.0` |  | s | Wander correlation time |
| `NZP_AHRS_DYN_K` | `0.05` |  | rad/rad | Erection error per unit horizontal accel/g |
| `NZP_AHRS_DYN_SPREAD` | `0.3` |  | fraction | Lane spread of the erection gain (uniform +/-) |
| `NZP_AHRS_DYN_TAU` | `30.0` |  | s | Erection time constant |
| `NZP_AHRS_ACC_TAU` | `1.0` |  | s | Smoothing of the horizontal acceleration |
| `NZP_AHRS_WHITE` | `(0.01 * NZP_D2R)` | `0.000174533` | rad | Attitude output noise, 1 sigma |
| `NZP_AHRS_DEV_A` | `(0.3 * NZP_D2R)` | `0.00523599` | rad | Residual compass deviation, constant term, 1 sigma |
| `NZP_AHRS_DEV_BC` | `(0.4 * NZP_D2R)` | `0.00698132` | rad | Residual compass deviation, one-cycle terms, 1 sigma |
| `NZP_AHRS_MAG_GM` | `(0.3 * NZP_D2R)` | `0.00523599` | rad | Magnetic disturbance, 1 sigma |
| `NZP_AHRS_MAG_TAU` | `20.0` |  | s | Magnetic disturbance correlation time |
| `NZP_AHRS_HDG_WHITE` | `(0.02 * NZP_D2R)` | `0.000349066` | rad | Heading output noise, 1 sigma |
| `NZP_AHRS_LSB` | `(180.0 / 32768.0 * NZP_D2R)` | `9.58738e-05` | rad | ARINC 429 BNR attitude resolution (15 bits for 180 deg) |
| `NZP_AIR_HZ` | `32.0` |  | Hz | Output rate of the pressure and temperature words |
| `NZP_HALF` | `0.5` |  |  | Dynamic pressure q = 1/2 rho V^2 |
| `NZP_AIR_HO_V` | `120.0` |  | m/s | "fault air hardover": airspeed read |
| `NZP_AIR_HO_DH` | `2000.0` |  | m | "fault air hardover": altitude error |
| `NZP_RA_HZ` | `50.0` |  | Hz | Output rate |
| `NZP_RA_SKID` | `HELI_REST_HEIGHT` | `1.534` | m | Radar altimeter antenna height above the ground with the aircraft on its skids (HELI_REST_HEIGHT) |
| `NZP_RA_COS_MIN` | `0.3` |  |  | Smallest cos(phi) cos(theta) of the slant-range model |
| `NZP_RA_SF` | `0.005` |  | fraction | Scale error per unit, 1 sigma |
| `NZP_RA_OFFSET` | `0.1` |  | m | Zero offset per unit, 1 sigma |
| `NZP_RA_WHITE0` | `0.05` |  | m | Noise at zero height, 1 sigma |
| `NZP_RA_WHITE_K` | `0.004` |  | fraction of height | Noise growth with height, 1 sigma |
| `NZP_RA_LSB` | `(0.125 * NZP_FT)` | `0.0381` | m | Radio-height resolution 0.125 ft (ARINC 429 label 164) |
| `NZP_RA_MAX` | `762.0` |  | m | Maximum range 2500 ft |
| `NZP_RA_DROP_H` | `600.0` |  | m | Dropouts start this far up the range |
| `NZP_RA_ATT_MAX` | `(40.0 * NZP_D2R)` | `0.698132` | rad | No track beyond this bank or pitch |
| `NZP_RA_DROP_ATT` | `(25.0 * NZP_D2R)` | `0.436332` | rad | Dropouts start at this bank or pitch |
| `NZP_RA_DROP_RATE` | `2.0` |  | 1/s | Dropout rate at the edge of the envelope |
| `NZP_RA_DROP_MIN` | `0.1` |  | s | Shortest dropout |
| `NZP_RA_DROP_MAX` | `0.6` |  | s | Longest dropout |
| `NZP_GNSS_EPOCH` | `0.1` |  | s | Navigation epoch 10 Hz |
| `NZP_GNSS_COMMON_H` | `1.0` |  | m | Common-mode horizontal error (atmosphere, ephemeris), 1 sigma per axis |
| `NZP_GNSS_COMMON_V` | `2.0` |  | m | Common-mode vertical error, 1 sigma |
| `NZP_GNSS_COMMON_TAU` | `300.0` |  | s | Common-mode correlation time |
| `NZP_GNSS_RX_H` | `0.4` |  | m | Receiver horizontal error, 1 sigma per axis |
| `NZP_GNSS_RX_V` | `0.8` |  | m | Receiver vertical error, 1 sigma |
| `NZP_GNSS_RX_TAU` | `30.0` |  | s | Receiver error correlation time |
| `NZP_GNSS_WHITE_H` | `0.1` |  | m | Epoch-to-epoch horizontal noise, 1 sigma |
| `NZP_GNSS_WHITE_V` | `0.2` |  | m | Epoch-to-epoch vertical noise, 1 sigma |
| `NZP_GNSS_VEL_H` | `0.05` |  | m/s | Horizontal velocity noise, 1 sigma |
| `NZP_GNSS_VEL_V` | `0.1` |  | m/s | Vertical velocity noise, 1 sigma |
| `NZP_GNSS_MP_HEIGHT` | `20.0` |  | m | Ground multipath below this height |
| `NZP_GNSS_MP_H` | `1.0` |  | m | Multipath horizontal error at the ground, 1 sigma |
| `NZP_GNSS_MP_V` | `1.5` |  | m | Multipath vertical error at the ground, 1 sigma |
| `NZP_GNSS_MP_TAU` | `5.0` |  | s | Multipath correlation time |
| `NZP_GNSS_MP_VEL` | `0.1` |  | m/s | Multipath velocity noise at the ground, 1 sigma |
| `NZP_GNSS_LAT_MIN` | `0.030` |  | s | Shortest output latency after the epoch |
| `NZP_GNSS_LAT_MAX` | `0.080` |  | s | Longest output latency after the epoch |
| `NZP_GNSS_OUTAGE_MEAN` | `900.0` |  | s | Mean time between outages per receiver |
| `NZP_GNSS_OUTAGE_MIN` | `0.5` |  | s | Shortest outage |
| `NZP_GNSS_OUTAGE_MAX` | `3.0` |  | s | Longest outage |
| `NZP_GNSS_POS_LSB` | `0.01` |  | m | Position resolution |
| `NZP_ENG_HZ` | `50.0` |  | Hz | Engine data rate |
| `NZP_N1_WHITE` | `0.03` |  | % | N1 pickup jitter, 1 sigma |
| `NZP_N1_LSB` | `0.01` |  | % | N1 resolution |
| `NZP_TOT_TAU` | `0.6` |  | s | TOT thermocouple time constant |
| `NZP_TOT_TAU_SPREAD` | `0.03` |  | fraction | Lane spread of the time constant (uniform +/-) |
| `NZP_TOT_CAL` | `0.0025` |  | fraction of reading | Thermocouple calibration error, 1 sigma |
| `NZP_TOT_CJC` | `0.5` |  | deg C | Cold-junction compensation error, 1 sigma |
| `NZP_TOT_CJC_TC` | `0.02` |  | deg C/K | Cold-junction error per kelvin of bay temperature from calibration |
| `NZP_TOT_WHITE` | `0.5` |  | deg C | TOT noise, 1 sigma |
| `NZP_TOT_LSB` | `0.25` |  | deg C | TOT resolution |
| `NZP_TQ_WHITE` | `0.3` |  | % | Torque noise, 1 sigma |
| `NZP_TQ_OFFSET` | `0.3` |  | % | Torque offset per channel, 1 sigma |
| `NZP_TQ_LSB` | `0.1` |  | % | Torque resolution |
| `NZP_OIL_WHITE` | `0.02` |  | bar | Oil pressure noise, 1 sigma |
| `NZP_OIL_LSB` | `0.01` |  | bar | Oil pressure resolution |
| `NZP_NR_WHITE` | `0.015` |  | % | Rotor speed pickup jitter, 1 sigma |
| `NZP_NR_LSB` | `0.01` |  | % | Rotor speed resolution |
| `NZP_LVDT_WHITE` | `0.001` |  |  | Position noise, 1 sigma, position units |
| `NZP_P0` | `101325.0` |  |  | ISA sea-level pressure, Pa |
| `NZP_GAMMA` | `1.4` |  |  | Ratio of specific heats of air |
| `NZP_R_AIR` | `287.05287` |  |  | Specific gas constant of dry air, J/(kg K) |
| `NZP_ST_A` | `0.2` |  |  | Saint-Venant: (gamma - 1) / 2 |
| `NZP_ST_E` | `3.5` |  |  | Saint-Venant: gamma / |
| `NZP_PS_BIAS` | `6.0` |  |  | Static transducer bias, 1 sigma, Pa |
| `NZP_PS_TC` | `0.25` |  |  | Static transducer bias tempco, 1 sigma, Pa/K |
| `NZP_PS_WHITE` | `0.25` |  |  | Static pressure noise, 1 sigma, Pa |
| `NZP_P_LSB` | `0.1` |  |  | Pressure resolution, Pa |
| `NZP_PS_LAG` | `0.25` |  | s | Static line pneumatic lag |
| `NZP_PS_LAG_SPREAD` | `0.05` |  | s | Lane spread of the static lag (uniform +/-) |
| `NZP_PT_LAG` | `0.1` |  | s | Pitot line pneumatic lag |
| `NZP_PS_PE` | `0.01` |  | fraction of impact pressure | Static-source position error, 1 sigma |
| `NZP_PS_BETA` | `0.05` |  | fraction of impact pressure | Residual static error per radian of sideslip of a cross-plumbed left/right port pair (port asymmetry), 1 sigma |
| `NZP_DP_WHITE` | `1.5` |  |  | Impact-pressure noise, 1 sigma, Pa |
| `NZP_DP_OFFSET` | `2.0` |  |  | Impact-pressure zero offset, 1 sigma, Pa |
| `NZP_PITOT_PE` | `0.01` |  | fraction | Pitot airspeed position error, 1 sigma |
| `NZP_DW_SPEED` | `15.0` |  | m/s | Rotor downwash affects the pitot-static system below this airspeed |
| `NZP_DW_NR` | `50.0` |  | % | Downwash present above this NR |
| `NZP_DW_PS_BIAS` | `18.0` |  |  | Hover static error per port, 1 sigma, Pa |
| `NZP_DW_PS_GM` | `7.0` |  |  | Hover static fluctuation, 1 sigma, Pa |
| `NZP_DW_PS_TAU` | `1.5` |  | s | Hover static fluctuation correlation time |
| `NZP_DW_V_BIAS` | `2.0` |  | m/s | Hover pitot error per probe, 1 sigma |
| `NZP_DW_V_GM` | `3.0` |  | m/s | Hover pitot fluctuation, 1 sigma |
| `NZP_DW_V_TAU` | `0.5` |  | s | Hover pitot fluctuation correlation time |
| `NZP_PITOT_HEAT_A` | `4.0` |  |  | Pitot heater current, A |
| `NZP_HEAT_WHITE_A` | `0.05` |  |  | Heater current measurement noise, 1 sigma, A |
| `NZP_ICE_SAT_C` | `5.0` |  | deg C | Icing possible below this static air temperature |
| `NZP_ICE_RAIN` | `0.05` |  |  | Rain intensity (0..1) counted as visible moisture |
| `NZP_ICE_CLOUD` | `0.5` |  |  | Cloud cover (0..1) counted as visible moisture inside the cloud |
| `NZP_ICE_RATE` | `(1.0 / 60.0)` | `0.0166667` | fraction of full blockage per s | Ice growth on an unheated probe |
| `NZP_ICE_MELT` | `(1.0 / 20.0)` | `0.05` | fraction per s | Ice loss when heated or out of icing |
| `NZP_BLOCK_TAU` | `2.0` |  | s | Leak time constant of a blocked line with the drain open |
| `NZP_WATER_LAG` | `2.0` |  | s | Pitot line lag with water in the line |
| `NZP_WATER_GM` | `50.0` |  |  | Water-in-line pressure disturbance, 1 sigma, Pa |
| `NZP_WATER_TAU` | `5.0` |  | s | Water-in-line disturbance correlation time |
| `NZP_TAT_RECOVERY` | `0.98` |  |  | Recovery factor |
| `NZP_TAT_DHE_C` | `1.0` |  | deg C | De-icing heater error at zero speed |
| `NZP_TAT_DHE_MACH` | `0.3` |  |  | Mach number at which the heater error has vanished |
| `NZP_TAT_CAL` | `0.1` |  | deg C | RTD calibration error, 1 sigma |
| `NZP_TAT_WHITE` | `0.05` |  | deg C | TAT noise, 1 sigma |
| `NZP_TAT_LAG` | `2.0` |  | s | Probe time constant |
| `NZP_TAT_LSB` | `0.25` |  | deg C | TAT resolution 0.25 deg C |
| `NZP_TAT_HEAT_A` | `2.0` |  |  | TAT probe heater current, A |
| `NZP_TAT_OPEN_C` | `500.0` |  | deg C | Reading of an open-circuit RTD (input clamps high) |
| `NZP_TAT_ICE_C` | `0.0` |  | deg C | An iced probe reads the ice temperature |
| `NZP_MAG_HARD` | `100.0` |  |  | Residual hard iron after compensation, 1 sigma per axis, nT |
| `NZP_MAG_SOFT` | `0.01` |  | fraction | Residual soft iron after compensation, 1 sigma per term |
| `NZP_MAG_ELEC` | `50.0` |  |  | Disturbance from electrical loads, 1 sigma per axis, nT |
| `NZP_MAG_ELEC_TAU` | `10.0` |  | s | Electrical disturbance correlation time |
| `NZP_MAG_HEATER_NT` | `30.0` |  |  | Field of the pitot heater current at the sensor, nT per A along z |
| `NZP_MAG_ROTOR` | `30.0` |  |  | 1/rev rotor disturbance, amplitude, nT |
| `NZP_MAG_WHITE` | `5.0` |  |  | Sensor noise, 1 sigma, nT |
| `NZP_MAG_LSB` | `6.7` |  |  | Resolution 67 micro-gauss, nT |
| `NZP_MAG_HZ` | `50.0` |  | Hz | Output rate |
| `NZP_MAG_BIAS_FAULT` | `5000.0` |  |  | "fault mag bias": a magnetised part near the sensor, nT |
| `NZP_IMU_TEMP_MAX` | `85.0` |  | deg C | Upper operating temperature |
| `NZP_IMU_TEMP_MIN` | `(-40.0)` |  | deg C | Lower operating temperature |
| `NZP_IMU_OVERTEMP_RATE` | `0.5` |  | deg C/s | Temperature ramp of the over-temperature fault |
| `NZP_IMU_TEMP_LSB` | `0.01` |  | deg C | Temperature resolution |
| `NZP_INC_R` | `5000.0` |  |  | Potentiometer resistance, ohm |
| `NZP_INC_BW` | `157.0` |  | Hz | Noise bandwidth of the 100 Hz RC input filter (pi/2 x 100 Hz) |
| `NZP_INC_VEXC` | `10.0` |  | V | Potentiometer excitation |
| `NZP_INC_BITS` | `12.0` |  | bits | ADC resolution |
| `NZP_INC_ADC_NOISE` | `0.5` |  |  | ADC input noise, 1 sigma, LSB |
| `NZP_INC_REF_NOISE` | `10.0e-6` |  | fraction of reading | ADC reference noise, 1 sigma |
| `NZP_INC_OFFSET` | `0.003` |  | fraction of span | Rigging offset per lane, 1 sigma |
| `NZP_INC_EMI_RATE` | `0.02` |  | 1/s | EMI spike rate per channel |
| `NZP_INC_EMI_MIN` | `0.01` |  | fraction of span | Smallest spike |
| `NZP_INC_EMI_MAX` | `0.05` |  | fraction of span | Largest spike |
| `NZP_INC_EMI_LEN` | `(1.0 / 160.0)` | `0.00625` | s | Spike duration: one FCS sample (6.25 ms) |
| `NZP_TREMOR_HZ` | `10.0` |  | Hz | Physiological tremor centre frequency |
| `NZP_TREMOR_HZ_SIGMA` | `0.7` |  | Hz | Tremor frequency wander, 1 sigma |
| `NZP_TREMOR_HZ_TAU` | `3.0` |  | s | Tremor frequency correlation time |
| `NZP_TREMOR_HZ_MIN` | `8.0` |  | Hz | Tremor band lower edge |
| `NZP_TREMOR_HZ_MAX` | `12.0` |  | Hz | Tremor band upper edge |
| `NZP_TREMOR_CYCLIC` | `0.002` |  | fraction of half-span | Tremor at the cyclic, amplitude |
| `NZP_TREMOR_PEDAL` | `0.001` |  |  | Tremor at the pedals, amplitude |
| `NZP_TREMOR_COLL` | `0.0005` |  |  | Tremor at the collective, amplitude |
| `NZP_TREMOR_MOD_SIGMA` | `0.5` |  | fraction | Tremor amplitude modulation, 1 sigma |
| `NZP_TREMOR_MOD_TAU` | `1.0` |  | s | Tremor amplitude modulation correlation time |
| `NZP_TREMOR_LAT_PHASE` | `(NZP_PI / 3.0)` | `1.0472` | rad | Phase of the lateral tremor relative to longitudinal |
| `NZP_BIODYN` | `0.0015` |  |  | 4/rev biodynamic feedthrough at the cyclic at NZP_VIB_ANG_REF_G, amplitude |
| `NZP_BTN_SKEW` | `0.001` |  | s | Largest make-time skew between the poles of one button |
| `NZP_BTN_BOUNCE_MIN_N` | `1` |  |  | Fewest extra make edges on press, count |
| `NZP_BTN_BOUNCE_MAX_N` | `4` |  |  | Most extra make edges on press, count |
| `NZP_BTN_BOUNCE_T0` | `0.0003` |  | s | Earliest bounce edge after the make |
| `NZP_BTN_BOUNCE_T1` | `0.008` |  | s | Latest bounce edge after the make |
| `NZP_BTN_HOLD_MIN` | `0.08` |  | s | Shortest press |
| `NZP_BTN_HOLD_MAX` | `0.25` |  | s | Longest press |
| `NZP_BTN_RELEASE_P` | `0.5` |  |  | Probability of re-make edges on release |
| `NZP_BTN_RELEASE_MAX_N` | `2` |  |  | Most re-make edges on release, count |
| `NZP_BTN_RELEASE_T1` | `0.003` |  | s | Latest re-make edge after the release |
| `SENS_BTN_EDGES` | `32` |  |  | Pending button edges kept per lane (the make, bounce and release edges of presses not yet latched), count |
| `NZP_HYD_WHITE` | `0.5` |  | bar | Pressure transducer noise, 1 sigma |
| `NZP_HYD_OFFSET` | `1.0` |  | bar | Pressure transducer offset, 1 sigma |
| `NZP_BUS_WHITE` | `0.05` |  | V | Bus voltage measurement noise, 1 sigma |
| `NZP_BUS_OFFSET` | `0.1` |  | V | Bus voltage measurement offset, 1 sigma |

#### `sim/obstacles.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `OBS_N_OF(a)` | `(sizeof(a) / sizeof((a)[0]))` |  |  |  |
| `KB(k)` | `((uint32_t)1u << (uint32_t)(k))` |  |  |  |
| `KS_POS` | `(KB(K_N) \| KB(K_E) \| KB(K_LAT) \| KB(K_LON))` |  |  | Groups of keys |
| `KS_ENDS` | `(KB(K_N1) \| KB(K_E1) \| KB(K_N2) \| KB(K_E2) \| KB(K_LAT1) \| KB(K_LON1) \| KB(K_LAT2) \| KB(K_LON2))` |  |  | Groups of keys |
| `KS_HEIGHTS` | `(KB(K_HEIGHT) \| KB(K_BASE) \| KB(K_BOTTOM_MSL) \| KB(K_TOP_MSL))` |  |  | Groups of keys |
| `KS_SHIFT` | `(KB(K_DN) \| KB(K_DE))` |  |  | Groups of keys |
| `OBS_ALLOWED_CHANNEL` | `OBS_SHAPE_COUNT` |  |  | Index of a channel's entry in k_allowed |

#### `sim/obstacles_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `OBS_CHANNELS_MAX` | `16` |  |  | Channels in the world at one time (each is two walls and an optional roof), count |
| `OBS_JSON_MAX` | `16384u` |  | bytes | Size of the obstacles JSON object of the status message |
| `OBS_NAME_TEXT` | `48` |  | bytes | Longest name of a saved obstacle set, terminating NUL included |
| `OBS_SETS_MAX` | `64` |  |  | Saved obstacle sets listed in the status message, count |
| `OBS_PATH_TEXT` | `512` |  | bytes | Longest folder or file path of a saved obstacle set |
| `OBS_LINE_TEXT` | `256` |  | bytes | Longest line of a saved obstacle set or of an obs command |
| `OBS_TEXT` | `160` |  | bytes | Longest description of a collision or of a check result |
| `OBS_FILE_MAX` | `16384` |  | bytes | Largest saved obstacle set file read |
| `OBS_TOKENS` | `24` |  |  | Words of an obs command, count |
| `OBS_EXT` | `".obs"` |  |  | File name extension of a saved obstacle set |
| `OBS_DIR_DEFAULT` | `"obstacles"` |  |  | Folder of the saved obstacle sets when the simulator is not given --obstacles |
| `OBS_HALF` | `0.5` |  |  | Ratio of a half length to a length (and of a midpoint to the sum of two points) |
| `OBS_HALF_MIN_M` | `0.5` |  | m | Smallest half length, half width or radius of an obstacle |
| `OBS_HALF_MAX_M` | `5000.0` |  | m | Largest half length, half width or radius of an obstacle |
| `OBS_POS_MAX_M` | `4000000.0` |  | m | Largest distance of an obstacle centre from the origin, north or east, uploaded |
| `OBS_HEIGHT_MAX_M` | `3000.0` |  | m | Largest top of an obstacle above the ground at its centre |
| `OBS_HEIGHT_DEFAULT_M` | `60.0` |  | m | Height of a block, cylinder or wall when none is given |
| `OBS_WIRE_DIA_M` | `0.025` |  | m | Diameter of a wire when none is given |
| `OBS_WIRE_DIA_MIN_M` | `0.003` |  | m | Thinnest wire |
| `OBS_WIRE_DIA_MAX_M` | `0.2` |  | m | Thickest wire (thicker: a block or a wall) |
| `OBS_WIRE_HEIGHT_M` | `25.0` |  | m | Height of a wire's top above the ground when none is given |
| `OBS_WALL_THICK_M` | `3.0` |  | m | Thickness of a wall when none is given |
| `OBS_CHANNEL_GAP_M` | `90.0` |  | m | Gap between the walls of a channel when none is given |
| `OBS_CHANNEL_GAP_MIN_M` | `2.0` |  | m | Smallest gap of a channel |
| `OBS_CHANNEL_THICK_M` | `5.0` |  | m | Thickness of a channel's walls when none is given |
| `OBS_CHANNEL_HEIGHT_M` | `100.0` |  | m | Height of a channel's walls when none is given |
| `OBS_ROOF_THICK_M` | `3.0` |  | m | Thickness of a channel's roof (the roof's top is the walls' top) |
| `OBS_DANGER_MARGIN_M` | `25.0` |  | m | Danger margin drawn round the obstacles when the planner does not report its own |
| `OBS_CHECK_STEPS` | `8u` |  |  | Simulation steps between two collision checks near an obstacle (8 steps: 200 Hz), steps |
| `OBS_FAR_STEPS` | `40u` |  |  | Simulation steps between two collision checks when every obstacle is farther than OBS_BROAD_M from the reference point (40 steps: 40 Hz), steps |
| `OBS_BROAD_M` | `12.0` |  | m | Distance from the reference point to the nearest obstacle beyond which the checks run at the far rate (OBS_FAR_STEPS) |
| `OBS_GOLDEN_ITER` | `26u` |  |  | Golden-section steps of each distance search (along a capsule's axis; across a rotor disc, nested), count |
| `OBS_GOLDEN_INV` | `0.6180339887498949` |  |  | Inverse of the golden ratio, (sqrt(5) - 1) / 2: the golden-section search keeps this share of its interval at each step |
| `OBS_CABIN_R_M` | `1.0` |  | m | Radius of the cabin capsule, from the nose to the aft skid cross tube |
| `OBS_CABIN_Z_M` | `0.2` |  | m | Height of the cabin capsule's axis on the body z axis (down positive) |
| `OBS_SKID_R_M` | `0.1` |  | m | Radius of each skid tube capsule |
| `OBS_BOOM_R_M` | `0.4` |  | m | Radius of the tail boom capsule, from the aft cross tube to the stinger |
| `OBS_BOOM_Z_M` | `(-0.2)` |  | m | Height of the tail boom's front end on the body z axis (down positive) |
| `OBS_TR_R_M` | `0.6` |  | m | Radius of the tail rotor capsule (ducted rotor with its shroud), at the tail rotor arm |
| `OBS_FIN_TOP_Z_M` | `(-2.2)` |  | m | Top of the vertical fin above the tail rotor on the body z axis (down positive) |
| `OBS_AIRBORNE_M` | `3.0` |  | m | Height of the skids above the ground that counts as airborne for the landing check |
| `OBS_STOPPED_MPS` | `1.0` |  | m/s | Ground speed below which a landed aircraft counts as stopped for the landing check |
| `OBS_CHECKS_MAX` | `8` |  |  | Checks of one scenario, count |
| `OBS_LANDED_R_MAX_M` | `10000.0` |  | m | Largest radius of a landing check |

#### `sim/os_json.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `PICK(names, i)` | `pick((names), (unsigned)(sizeof(names) / sizeof((names)[0])), (unsigned)(i))` |  |  |  |

#### `sim/pad_params.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `N_OF(a)` | `((int)(sizeof(a) / sizeof((a)[0])))` |  |  |  |

#### `sim/pad_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `PAD_DEAD` | `0.12` |  | fraction of travel | Stick dead zone |
| `PAD_TRIG_DEAD` | `0.05` |  | fraction of travel | Trigger dead zone |
| `PAD_FINE` | `0.35` |  |  | Stick and pedal gain with L1 held |
| `PAD_COLL_RATE` | `0.5` |  | 1/s | Collective lever travel per second at full right-stick deflection |
| `PAD_TAKEOVER` | `0.25` |  |  | Axis movement from its resting position that gives the controller control |
| `PAD_RBRK_HOLD_S` | `1.0` |  | s | L3 hold time before the rotor brake lever moves (applied or released) |
| `PAD_BACKUP_HOLD_S` | `2.0` |  | s | Create [View] hold time before the guarded BACKUP FCS switch closes |
| `PAD_ENG_DOWN_HOLD_S` | `1.0` |  | s | D-pad down hold time before the engine switches step down |
| `PAD_LEVER_DETENT` | `0.5` |  | 0..1 | Collective lever position of the hold detent |
| `PAD_TRIG_PRESSED` | `0.12` |  |  | Trigger travel above which L2 / R2 count as pressed buttons |
| `PAD_STOP_RATE_FACTOR` | `0.25` |  | fraction | Lever rate kept while pushing up beyond the soft stop |
| `PAD_STOP_PUSH_RANGE` | `0.05` |  | 0..1 | Lever travel beyond the soft stop at which the push cue is at full level |
| `PAD_DETENT_BAND` | `0.025` |  | 0..1 | Half-width of the detent band on the lever |
| `PAD_DETENT_RATE_FACTOR` | `0.3` |  | fraction | Lever rate kept inside the detent band |
| `PAD_POLL_HZ` | `200.0` |  | Hz | Controller poll rate |
| `PAD_FEEDBACK_HZ` | `100.0` |  | Hz | Feedback computation rate |
| `PAD_RUMBLE_HZ` | `50.0` |  | Hz | Rumble update rate |
| `PAD_RUMBLE_MS` | `200u` |  | ms | Duration of each rumble command |
| `PAD_RUMBLE_EPS` | `0.01` |  | 0..1 | Rumble level change that is sent at once |
| `PAD_MSG_HZ` | `30.0` |  | Hz | Ground station "pad" message rate |
| `PAD_DT_MAX` | `0.1` |  | s | Largest step of the feedback model |
| `PAD_SDL_AXIS_MAX` | `32767.0` |  |  | Raw axis scale of SDL |
| `PAD_SDL_RUMBLE_MAX` | `65535.0` |  |  | Rumble scale of SDL |
| `PAD_PULSE_MS` | `300u` |  | ms | Test pulse: duration |
| `PAD_PULSE_LEVEL` | `0.25` |  | 0..1 | Test pulse: low and high motor level |
| `PAD_PROBE_SETTLE_MS` | `600u` |  | ms | Probe: time for the backend to find the controllers |
| `PAD_PROBE_TAIL_MS` | `100u` |  | ms | Probe: time after the pulse before the reset |
| `PAD_TEST_S` | `1.5` |  | s | `pad test`: duration of the demonstration (rumble pattern, trigger resistance, lightbar) |
| `PAD_TEST_TRIG_STRENGTH` | `6` |  |  | `pad test`: trigger resistance (1..8) |
| `PAD_MSG_LEN` | `4096` |  | bytes | Length of the ground station "pad" message |
| `PAD_CMD_WORDS_1` | `2` |  |  | Words read by `pad &lt;sub> &lt;arg>` |
| `PAD_CMD_WORDS_2` | `3` |  |  | Words read by `pad &lt;sub> &lt;arg1> &lt;arg2>` |
| `PAD_MAX_DEVS` | `8` |  |  | Most controllers listed, count |
| `PAD_NAME_LEN` | `64` |  |  | Length of a controller name |
| `PAD_TEXT_LEN` | `24` |  |  | Length of a short text |
| `PAD_ERR_LEN` | `160` |  |  | Length of an error text |
| `PAD_VEC` | `3` |  |  | Vector components (x, y, z) |
| `PAD_Z` | `2` |  |  | Index of the z (down) component |
| `PAD_ENGINES` | `2` |  |  | Engines |
| `PAD_HYD` | `2` |  |  | Hydraulic systems |
| `PAD_LANES` | `3` |  |  | Flight control lanes |
| `PAD_TRIGGERS` | `2` |  |  | Triggers |
| `PAD_RIGHT` | `1` |  |  | Index of the right trigger |
| `PAD_NOISES` | `2` |  |  | Filtered noise signals of the buffet |
| `PAD_PAT_SLOTS` | `4` |  |  | Concurrent rumble patterns |
| `PAD_G` | `9.80665` |  | m/s^2 | Standard gravity |
| `PAD_ROTOR_R` | `5.1` |  | m | Main rotor radius |
| `PAD_ROTOR_SIGMA` | `0.075` |  |  | Main rotor solidity |
| `PAD_OMEGA0` | `41.5` |  | rad/s | Main rotor speed at 100 % |
| `PAD_RHO0` | `1.225` |  | kg/m^3 | Sea-level air density |
| `PAD_VH` | `11.5` |  | m/s | Hover induced velocity |
| `PAD_TWO_PI` | `6.283185307179586` |  | rad | Two pi |
| `PAD_PCT` | `100.0` |  | % | Percent per unit |
| `PAD_SEAT_HP_HZ` | `0.5` |  | Hz | Seat vibration: high-pass corner of the accelerations |
| `PAD_SEAT_K_VERT` | `0.18` |  |  | Seat vibration: low motor level per m/s^2 of high-passed vertical acceleration |
| `PAD_SEAT_K_LAT` | `0.12` |  |  | Seat vibration: high motor level per m/s^2 of high-passed lateral acceleration |
| `PAD_SEAT_TAU` | `0.08` |  | s | Seat vibration: envelope decay time constant |
| `PAD_VIB_1R_BASE` | `0.08` |  |  | Own drive-train estimate: 1/rev vibration at rest, in/s |
| `PAD_VIB_1R_SPEED` | `0.05` |  |  | Own estimate: 1/rev growth at PAD_VIB_V_REF, in/s |
| `PAD_VIB_NR_BASE` | `0.15` |  |  | Own estimate: N/rev vibration at rest, in/s |
| `PAD_VIB_NR_SPEED` | `0.35` |  |  | Own estimate: N/rev growth at PAD_VIB_V_REF and 1 g, in/s |
| `PAD_VIB_V_REF` | `70.0` |  | m/s | Own estimate: reference airspeed of the growth terms |
| `PAD_VIB_V_MAX` | `1.5` |  |  | Own estimate: largest airspeed ratio used |
| `PAD_MS_PER_S` | `1000.0` |  | ms/s | Milliseconds per second |
| `PAD_VIB_TR_BASE` | `0.1` |  |  | Own estimate: tail drive vibration, in/s |
| `PAD_K_1R` | `0.6` |  |  | Motor level per in/s of 1/rev vibration |
| `PAD_K_NR` | `0.35` |  |  | Motor level per in/s of N/rev vibration |
| `PAD_K_TR` | `0.3` |  |  | Motor level per in/s of tail drive vibration |
| `PAD_ETL_V` | `11.5` |  | m/s | Translational lift shudder: centre airspeed |
| `PAD_ETL_HALF` | `3.5` |  | m/s | Translational lift shudder: half-width |
| `PAD_ETL_LEVEL` | `0.35` |  |  | Translational lift shudder: peak low motor level |
| `PAD_VRS_ONSET` | `0.35` |  |  | Vortex ring buffet: descent onset, fraction of PAD_VH (0.35 vh, 4 m/s) |
| `PAD_VRS_FULL` | `0.75` |  | fraction of PAD_VH | Vortex ring buffet: full descent (0.75 vh) |
| `PAD_VRS_SPD_FULL` | `0.3` |  | fraction of PAD_VH | Vortex ring buffet: airspeed below which it is full |
| `PAD_VRS_SPD_CLEAR` | `0.9` |  | fraction of PAD_VH | Vortex ring buffet: airspeed above which there is none |
| `PAD_VRS_LEVEL` | `0.8` |  |  | Vortex ring buffet: peak level |
| `PAD_BUFFET_TAU` | `0.05` |  | s | Buffet noise filter time constant |
| `PAD_STALL_CT0` | `0.13` |  |  | Retreating blade stall: blade loading limit CT/sigma at zero advance ratio |
| `PAD_STALL_CT_MU` | `0.15` |  |  | Retreating blade stall: limit reduction per unit advance ratio |
| `PAD_STALL_MU_MIN` | `0.2` |  |  | Retreating blade stall: advance ratio below which there is none |
| `PAD_STALL_ONSET` | `0.9` |  | fraction of the limit | Retreating blade stall: onset |
| `PAD_STALL_FULL` | `1.1` |  | fraction of the limit | Retreating blade stall: full |
| `PAD_STALL_LEVEL` | `0.8` |  |  | Retreating blade stall: peak level |
| `PAD_TURB_K` | `0.06` |  |  | Turbulence: high motor level per m/s^2 of change of the turbulence and gust velocity |
| `PAD_ENG_WHINE` | `0.12` |  |  | Engine start: high motor whine at idle N1 |
| `PAD_ENG_IDLE_N1` | `62.0` |  | % | Engine start: N1 of ground idle |
| `PAD_RUNUP_NR` | `0.45` |  | fraction of NR | Rotor run-up: centre of the shake hump |
| `PAD_RUNUP_HALF` | `0.15` |  | fraction of NR | Rotor run-up: half-width of the hump |
| `PAD_RUNUP_LEVEL` | `0.3` |  |  | Rotor run-up: hump level |
| `PAD_NR_TURNING` | `0.1` |  | fraction | Rotor turning: NR above which the rotor vibration is felt |
| `PAD_TD_K` | `0.3` |  |  | Touchdown: level per m/s of sink rate |
| `PAD_TD_MIN` | `0.15` |  |  | Touchdown: smallest level |
| `PAD_TD_HARD` | `2.5` |  | m/s | Hard landing: sink rate |
| `PAD_SLIDE_K` | `0.08` |  |  | Ground slide: high motor level per m/s of ground speed on the skids |
| `PAD_SLIDE_MIN` | `0.3` |  | m/s | Ground slide: ground speed below which there is none |
| `PAD_FLAMEOUT_N1` | `50.0` |  | % | Engine flame-out pattern: N1 above which a loss of combustion is a flame-out |
| `PAD_CLICK_LO` | `0.2` |  |  | Detent click: low and high motor level |
| `PAD_CLICK_HI` | `0.6` |  |  | Detent click: high motor level |
| `PAD_CLICK_S` | `0.035` |  | s | Detent click: duration |
| `PAD_STOP_KNOCK_HZ` | `8.0` |  | Hz | Soft stop knock: rate |
| `PAD_STOP_LO` | `0.3` |  |  | Soft stop knock: low motor level at the start of the push and its growth to full push |
| `PAD_STOP_LO_GROW` | `0.4` |  |  | Soft stop knock: growth to full push |
| `PAD_SHAKER_HZ` | `10.0` |  | Hz | Shaker: rattle rate |
| `PAD_SHAKER_HI` | `0.35` |  |  | Shaker: high motor level at onset |
| `PAD_SHAKER_GROW` | `0.55` |  |  | Shaker: growth to full |
| `PAD_SHAKER_LO_SHARE` | `0.3` |  |  | Shaker: low motor share of the level |
| `PAD_HALF` | `0.5` |  |  | Half of a cycle |
| `PAD_MOTOR_DEADBAND` | `0.03` |  |  | Rumble below this level is sent as 0 |
| `PAD_RNG_A` | `1664525u` |  |  | Noise generator: multiplier and increment |
| `PAD_RNG_C` | `1013904223u` |  |  | Noise generator: increment |
| `PAD_RNG_SEED` | `12345u` |  |  | Noise generator: seed |
| `PAD_RNG_SHIFT` | `8u` |  |  | Noise generator: low bits dropped, bit |
| `PAD_RNG_SCALE` | `(1.0 / 16777216.0)` | `5.96046e-08` |  | Noise generator: scale of the remaining 24 bits to 0..1 |
| `PAD_TRIG_BYTES` | `11` |  | bytes | Bytes of a trigger effect block |
| `PAD_TRIG_ZONES` | `10` |  |  | Trigger zones |
| `PAD_TRIG_STRENGTH_MAX` | `8` |  |  | Largest trigger effect strength (1..8) |
| `PAD_TRIG_BITS` | `3` |  | bits | Bits per zone strength in the packed field |
| `PAD_BYTE_BITS` | `8` |  | bits | Bits in a byte |
| `PAD_TRIG_MODE_OFF` | `0x05u` | `5` |  | Effect mode: off |
| `PAD_TRIG_MODE_FEEDBACK` | `0x21u` | `33` |  | Effect mode: resistance with a strength per zone |
| `PAD_TRIG_MODE_VIBRATION` | `0x26u` | `38` |  | Effect mode: vibration with an amplitude per zone and a frequency |
| `PAD_TRIG_FREQ_BYTE` | `9` |  |  | Vibration effect: byte of the frequency |
| `PAD_TRIG_ZONE_BYTE` | `1` |  |  | Byte of the zone mask (two bytes, little-endian) in a trigger effect |
| `PAD_TRIG_FORCE_BYTE` | `3` |  |  | Byte of the packed strengths (four bytes, little-endian) in a trigger effect |
| `PAD_TRIG_FORCE_BYTES` | `4` |  | bytes | Bytes of the packed strengths |
| `PAD_TRIG_SHAKER_HZ` | `25u` |  | Hz | Trigger vibration frequency for the shaker |
| `PAD_TRIG_STOP_STRENGTH` | `8` |  |  | Soft stop strength (1..8) on a collective trigger |
| `PAD_TRIG_DETENT_STRENGTH` | `5` |  |  | Detent strength (1..8) on a collective trigger |
| `PAD_DS5_SIZE` | `47` |  | bytes | DualSense effects packet (SDL_SendGamepadEffect): size |
| `PAD_DS5_ENABLE1` | `0` |  |  | Byte: enable bits 1 |
| `PAD_DS5_ENABLE2` | `1` |  |  | Byte: enable bits 2 |
| `PAD_DS5_MIC_LED` | `8` |  |  | Byte: mute LED mode |
| `PAD_DS5_RIGHT_TRIG` | `10` |  |  | Byte: right trigger effect |
| `PAD_DS5_LEFT_TRIG` | `21` |  |  | Byte: left trigger effect |
| `PAD_DS5_PLAYER` | `43` |  |  | Byte: player LEDs |
| `PAD_DS5_EN_RIGHT` | `0x04u` | `4` |  | Enable bit: right trigger effect |
| `PAD_DS5_EN_LEFT` | `0x08u` | `8` |  | Enable bit: left trigger effect |
| `PAD_DS5_EN_MIC` | `0x01u` | `1` |  | Enable bit: mute LED |
| `PAD_DS5_EN_PLAYER` | `0x10u` | `16` |  | Enable bit: player LEDs |
| `PAD_MW_FLASH_HZ` | `2.0` |  | Hz | MASTER WARNING lightbar flash rate |
| `PAD_PLAYER_LANE_A` | `0x02u` | `2` |  | Player LED of lane A, B, C |
| `PAD_PLAYER_LANE_B` | `0x04u` | `4` |  | Player LED of lane B |
| `PAD_PLAYER_LANE_C` | `0x08u` | `8` |  | Player LED of lane C |
| `PAD_RGB` | `3` |  |  | Colour channels |
| `PAD_INTENSITY_DEFAULT` | `0.7` |  | 0..1 | Default master intensity |
| `PAD_PEDAL_FEEL_DEFAULT` | `2` |  |  | Default pedal trigger resistance |
| `PAD_SETTINGS_FILE` | `"controller.cfg"` |  |  | Settings file name in the NVM folder |
| `PAD_LINE_LEN` | `160` |  |  | Longest settings line |
| `PAD_PATH_LEN` | `260` |  |  | Longest path |
| `PAD_VIRT_PRESS_S` | `0.1` |  | s | How long "pad press &lt;button>" holds the button when no time is given |
| `PAD_VIRT_HOLD_MAX_S` | `60.0` |  | s | Longest press of "pad press &lt;button> &lt;s>" |

#### `sim/pad_settings.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `FX_PREFIX` | `"fx."` |  |  |  |
| `OUT_PREFIX` | `"out."` |  |  |  |

#### `sim/pad_sim.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `N_SW` | `((int)(sizeof(sim_sw_names) / sizeof(sim_sw_names[0])))` |  |  |  |

#### `sim/phys_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `PHYS_PI` | `3.14159265358979323846` |  |  | pi |
| `PHYS_TWO_PI` | `(2.0 * PHYS_PI)` | `6.28319` | rad | One revolution |
| `PHYS_D2R` | `(PHYS_PI / 180.0)` | `0.0174533` | rad/deg | Degrees to radians |
| `PHYS_DEG_REV` | `360.0` |  | deg | Degrees in one revolution (headings are wrapped to 0 .. 360) |
| `PHYS_DEG_HALF_REV` | `180.0` |  | deg | Degrees in half a revolution (the wind blows towards its direction "from" + 180 deg) |
| `PHYS_PERCENT` | `100.0` |  | % | Per cent of a ratio of 1 (rotor speed, gas generator speed, torque) |
| `PHYS_S_PER_US` | `1.0e-6` |  | s/us | Microseconds to seconds |
| `PHYS_MS_PER_S` | `1000.0` |  | ms/s | Milliseconds in one second |
| `PHYS_US_PER_MS` | `1000u` |  | us/ms | Microseconds in one millisecond (integer times of the backplane) |
| `PHYS_US_PER_S` | `1000000u` |  | us/s | Microseconds in one second (integer times of the backplane) |
| `PHYS_S_PER_MIN` | `60.0` |  | s/min | Seconds in one minute |
| `PHYS_S_PER_H` | `3600.0` |  | s/h | Seconds in one hour |
| `PHYS_G0` | `9.80665` |  | m/s^2 | Standard acceleration of gravity |
| `PHYS_RHO0` | `1.225` |  | kg/m^3 | ISA air density at mean sea level |
| `PHYS_T0_K` | `288.15` |  |  | ISA temperature at mean sea level, K |
| `PHYS_C_TO_K` | `273.15` |  |  | Kelvin temperature of 0 deg C, K |
| `PHYS_T0_C` | `(PHYS_T0_K - PHYS_C_TO_K)` | `15.0` | deg C | ISA temperature at mean sea level in degrees Celsius |
| `PHYS_LAPSE` | `0.0065` |  |  | ISA temperature gradient of the troposphere (temperature falls 6.5 K per km), K/m |
| `PHYS_K_BOLTZMANN` | `1.380649e-23` |  |  | Boltzmann constant (exact since the 2019 redefinition of the SI units), J/K |
| `PHYS_ISA_DELTA_K` | `2.25577e-5` |  |  | Coefficient of the troposphere pressure ratio delta = (1 - k h)^n, 1/m |
| `PHYS_ISA_DELTA_EXP` | `5.25588` |  |  | Exponent of the troposphere pressure ratio delta = (1 - k h)^n |
| `SIM_XS32_A` | `13` |  | bits | First left shift of the 32-bit xorshift generator (x ^= x &lt;&lt; a) |
| `SIM_XS32_B` | `17` |  | bits | Right shift of the 32-bit xorshift generator (x ^= x >> b) |
| `SIM_XS32_C` | `5` |  | bits | Second left shift of the 32-bit xorshift generator (x ^= x &lt;&lt; c) |
| `SIM_XS32_DROP` | `8` |  | bits | Low bits of the 32-bit state dropped to make a uniform number: the top 24 bits are kept |
| `SIM_XS32_SCALE` | `16777216.0` |  |  | 2^24: the kept 24 bits divided by it give a uniform number in [0, 1) |
| `SIM_XS32_MID` | `0.5` |  |  | Offset of the kept 24 bits to the middle of their interval, so that the uniform number is in (0, 1) and never 0 (drivetrain.c) |
| `SIM_UNIFORM_MID` | `0.5` |  |  | Middle of the unit interval: u - SIM_UNIFORM_MID is uniform in -0.5 .. 0.5 for u uniform in 0 .. 1 |
| `SIM_U11_SPAN` | `2.0` |  |  | Width of the interval -1 .. 1: SIM_U11_SPAN u - 1 is uniform in -1 .. 1 for u uniform in 0 .. 1 |
| `SIM_GAUSS_U_MIN` | `1e-12` |  |  | Added to the uniform number before its logarithm in the Box-Muller transform (no log(0)) |
| `SIM_BOX_MULLER_K` | `2.0` |  |  | Factor of the Box-Muller transform z = sqrt(-K ln u1) cos(2 pi u2), and of its polar form z = u sqrt(-K ln s / s) |
| `SIM_SM64_GAMMA` | `0x9E3779B97F4A7C15uLL` | `11400714819323198485` |  | Increment of the splitmix64 generator (2^64 divided by the golden ratio, odd) |
| `SIM_SM64_SHIFT1` | `30` |  | bits | First right shift of the splitmix64 finaliser |
| `SIM_SM64_MUL1` | `0xBF58476D1CE4E5B9uLL` | `13787848793156543929` |  | First multiplier of the splitmix64 finaliser |
| `SIM_SM64_SHIFT2` | `27` |  | bits | Second right shift of the splitmix64 finaliser |
| `SIM_SM64_MUL2` | `0x94D049BB133111EBuLL` | `10723151780598845931` |  | Second multiplier of the splitmix64 finaliser |
| `SIM_SM64_SHIFT3` | `31` |  | bits | Last right shift of the splitmix64 finaliser |
| `SIM_STREAM_TAG` | `0x5EED5EEDu` | `1592614637` |  | Second word mixed with the seed of a stream (nz_seed) |
| `SIM_XS64_A` | `12` |  | bits | First right shift of the xorshift64\* generator (x ^= x >> a) |
| `SIM_XS64_B` | `25` |  | bits | Left shift of the xorshift64\* generator (x ^= x &lt;&lt; b) |
| `SIM_XS64_C` | `27` |  | bits | Second right shift of the xorshift64\* generator (x ^= x >> c) |
| `SIM_XS64_MUL` | `0x2545F4914F6CDD1DuLL` | `2685821657736338717` |  | Output multiplier of the xorshift64\* generator |
| `SIM_XS64_STATE0` | `SIM_XS64_MUL` | `2685821657736338717` |  | State used when a seed mixes to 0 (the generator state must never be 0) |
| `SIM_XS64_DROP` | `11` |  | bits | Low bits dropped from the 64-bit output, keeping the 53 bits of a binary64 mantissa |
| `SIM_XS64_SCALE` | `9007199254740992.0` |  |  | 2^53: the kept 53 bits divided by it give a uniform number in [0, 1) |
| `SIM_ROUND_HALF` | `0.5` |  |  | Half a step: floor(x / lsb + SIM_ROUND_HALF) rounds x to the nearest step (quantisation) |

#### `sim/route_plan.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `PUT(...)` | `do { int r_ = snprintf(out + k, (k < size) ? size - k : 0u, __VA_ARGS__); if (r_ > 0) k += (size_t)r_; } while (0)` |  |  | (---- Report -----------------------------------------------------------------------------------) |

#### `sim/route_plan_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `RPL_CORRIDOR_M` | `8000.0` |  | m | Distance either side of a leg (and round the waypoints between legs) in which the highest terrain sets the leg's minimum safe altitude |
| `RPL_CLR_M` | `300.0` |  | m | Clearance above the highest terrain of the corridor, outside mountainous areas |
| `RPL_CLR_MTN_M` | `600.0` |  | m | Clearance above the highest terrain of the corridor over high terrain and in mountainous areas |
| `RPL_RELIEF_M` | `900.0` |  | m | Change of terrain elevation that makes an area mountainous |
| `RPL_CHUNK_M` | `9250.0` |  | m | Length of the pieces of a leg whose corridor is searched for the highest and lowest terrain |
| `RPL_STEP_M` | `60.0` |  | m | Spacing of the points of the corridor looked at, along and across the leg |
| `RPL_COVER_MIN` | `0.995` |  |  | Part of a leg's corridor the terrain grids must hold for the leg to be given a minimum safe altitude |
| `RPL_MSA_ROUND_M` | `10.0` |  | m | A minimum safe altitude is rounded up to a multiple of this |
| `RPL_TERM_CORRIDOR_M` | `1000.0` |  | m | Distance either side of the climb-out and of the approach path in which the terrain is checked against them |
| `RPL_DEP_MOC` | `0.008` |  | m/m | Clearance of the climb-out above the terrain, per metre flown from the departure |
| `RPL_TERM_CLR_M` | `150.0` |  | m | Largest clearance asked under the climb-out and the approach path |
| `RPL_APP_CLR_FRAC` | `0.5` |  |  | Clearance asked under the approach path, as a part of its height above the landing point |
| `RPL_DEP_SKIP_M` | `1000.0` |  | m | Distance from the departure at which the check of the climb-out begins |
| `RPL_APP_SKIP_M` | `300.0` |  | m | Distance from the landing point at which the check of the approach path begins |
| `RPL_PROFILE_STEP_M` | `250.0` |  | m | Length of the pieces of the climb-out and of the approach checked against the terrain |
| `RPL_GA_CLR_M` | `50.0` |  | m | Clearance over the highest terrain under the go-around racetracks, for the go-around terrain minimum |
| `RPL_GA_WIND_MS` | `20.0` |  | m/s | Wind assumed for the size of the go-around racetracks whose terrain is checked |
| `RPL_PERF_HEIGHT_M` | `300.0` |  | m | Height above the model's ground at which the cruise and the climb are trimmed |
| `RPL_HOVER_HEIGHT_M` | `30.0` |  | m | Height above the ground of the hover trimmed at the departure and at the destination |
| `RPL_MARGIN_MIN` | `5.0` |  | % | Smallest power margin (power available less power required, % of the available) for a flight condition to count as flyable |
| `RPL_M_PER_KM` | `1000.0` |  | m/km | Metres per kilometre |
| `RPL_W_PER_KW` | `1000.0` |  | W/kW | Watts per kilowatt |
| `RPL_SPD_STEP` | `5.0` |  | m/s | Step in which a slower cruise speed is tried when the power does not allow the planned one |
| `RPL_SPD_MIN` | `30.0` |  | m/s | Lowest cruise speed tried when the power does not allow the planned one |
| `RPL_FUEL_TO_S` | `180.0` |  | s | Start, taxi and take-off allowance: this time at the fuel flow of the hover at the departure |
| `RPL_FUEL_LAND_S` | `120.0` |  | s | Landing allowance: this time at the fuel flow of the hover at the destination |
| `RPL_S_PER_H` | `3600.0` |  | s/h | Seconds in an hour |
| `RPL_S_PER_MIN` | `60.0` |  | s/min | Seconds in a minute |
| `RPL_HALF_DIV` | `2.0` |  |  | Divisor of a mean of two values |

#### `sim/scenario_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `SCN_MAX` | `64` |  |  | Scenarios in the library (more files are not loaded), count |
| `SCN_LINES` | `40` |  |  | Setup lines (env, geo) and timed events of one scenario, each, count |
| `SCN_CMD` | `128` |  | bytes | Longest command of a scenario line or of a timed command, with its terminating NUL |
| `SCN_ID_TEXT` | `40` |  | bytes | Longest scenario identifier (file name without .scn), with its terminating NUL |
| `SCN_NAME_TEXT` | `96` |  | bytes | Longest title, with its terminating NUL |
| `SCN_CATEGORY_TEXT` | `24` |  | bytes | Longest category (group in the ground station), with its terminating NUL |
| `SCN_DESC_TEXT` | `480` |  | bytes | Longest description (desc lines joined), with its terminating NUL |
| `SCN_LINE_TEXT` | `512` |  | bytes | Longest line of a scenario file, with its terminating NUL (a longer line is an error) |
| `SCN_TOKENS` | `24` |  |  | Most words of a scenario line (more are ignored), count |
| `SCN_FILE_MAX` | `32768` |  | bytes | Largest scenario file read (the rest is ignored) |
| `SCN_PATH_TEXT` | `512` |  | bytes | Longest path of a scenario file, with its terminating NUL |
| `SCN_ERR_TEXT` | `160` |  | bytes | Size of the error text of a scenario that does not parse |
| `SCN_KEY_TEXT` | `16` |  | bytes | Longest key of a start condition (n, e, height, hdg, speed, vs), with its terminating NUL |
| `SCN_TIME_TEXT` | `32` |  | bytes | Longest first time of a time window (`at T1..T2`), with its terminating NUL |
| `SCN_JOIN_EXTRA` | `2u` |  | bytes | Room each word needs when words are joined into a command, besides its own characters: the separating space and the terminating NUL |
| `SCN_EXT` | `".scn"` |  |  | File name extension of a scenario file |
| `SCN_ORDER_DEFAULT` | `50` |  |  | Position of a scenario in its category when the file has no order line |
| `SCN_ORDER_MAX` | `999.0` |  |  | Largest position given by an order line |
| `SCN_ORDER_WORDS` | `2` |  |  | Words of an order line: order and the position, count |
| `SCN_AT_COMMAND` | `2` |  |  | Position of the first word of the command in an `at &lt;time> &lt;command>` line |
| `SCN_AT_WORDS_MIN` | `(SCN_AT_COMMAND + 1)` | `3` |  | Fewest words of an at line: at, the time and a one-word command, count |
| `SCN_TIME_MAX_S` | `36000.0` |  | s | Latest time of a timed command after the release |
| `SCN_RANK_OTHER` | `99` |  |  | Sort rank of a category that is not one of the known ones (Normal, Emergencies, Systems, Weather, Training): after them |
| `SCN_AIR_HEIGHT_M` | `30.0` |  | m | Height of an air start without height= |
| `SCN_POS_MAX_M` | `2000000.0` |  | m | Largest distance north (n=) or east (e=) of a start from the origin |
| `SCN_TURN_DEG` | `360.0` |  | deg | Degrees in a full turn (hdg= is wrapped to 0 .. 360) |
| `SCN_HEIGHT_MIN_M` | `3.0` |  | m | Lowest height of an air start (height=) |
| `SCN_HEIGHT_MAX_M` | `3000.0` |  | m | Highest height of an air start (height=) |
| `SCN_SPEED_MAX_MPS` | `75.0` |  | m/s | Highest speed of an air start (speed=) |
| `SCN_VS_MAX_MPS` | `8.0` |  | m/s | Largest vertical speed of an air start (vs=), up or down |

#### `sim/server.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `SOCK_BAD` | `INVALID_SOCKET` |  |  | Invalid socket value of the platform [when _WIN32 is defined] |
| `sock_close` | `closesocket` |  |  | Socket close function of the platform [when _WIN32 is defined] |
| `SOCK_BAD` | `(-1)` |  |  | Invalid socket value of the platform [otherwise (#else of _WIN32)] |
| `sock_close` | `close` |  |  | Socket close function of the platform [otherwise (#else of _WIN32)] |

#### `sim/server_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `SERVER_MAX_CLIENTS` | `32` |  |  | Largest number of simultaneous connections (WebSockets and HTTP requests), count |
| `SRV_LISTEN_BACKLOG` | `(SERVER_MAX_CLIENTS)` | `32` |  | Connections the operating system queues before the server accepts them (listen backlog), count |
| `SRV_DEFAULT_PORT` | `8080` |  |  | TCP port of the ground station when --port is not given (http://localhost:8080/) |
| `SRV_PORT_SEARCH` | `20` |  |  | Ports tried, from SRV_DEFAULT_PORT up, when --port is not given and the default port is in use, count |
| `SRV_APP_URL` | `"/api/app"` |  |  | Path of the app endpoint: GET the instance (process ID, port), POST "open &lt;page>" (ui open) |
| `SRV_APP_REPLY_MAX` | `512` |  | bytes | Largest answer of the app endpoint |
| `SRV_IN_MAX` | `(64u * 1024u)` | `65536` | bytes | Receive buffer of each connection: one HTTP request (header and body) or the WebSocket frames not processed yet |
| `SRV_MSG_MAX` | `(64u * 1024u)` | `65536` | bytes | Longest WebSocket message kept after joining its fragments (the rest is dropped) |
| `SRV_OUT_INITIAL` | `65536u` |  | bytes | First size of a connection's send buffer; it doubles when a message does not fit |
| `SRV_OUT_GROWTH` | `2u` |  |  | Factor by which a send buffer grows when a message does not fit |
| `SRV_OUT_DROP` | `(8u * 1024u * 1024u)` | `8388608` | bytes | Unsent data above which a WebSocket client that does not read is dropped |
| `SRV_ROOT_TEXT` | `512` |  | bytes | Longest path of the folder served (--root), with its terminating NUL |
| `SRV_URL_TEXT` | `512` |  | bytes | Longest URL path of a request kept, with its terminating NUL |
| `SRV_FILE_PATH` | `(SRV_ROOT_TEXT + SRV_URL_TEXT)` | `1024` | bytes | Longest file path served: the root folder followed by the URL path |
| `SRV_HEADER_TEXT` | `256` |  | bytes | Size of the response header of a file or of an error |
| `SRV_METHOD_TEXT` | `8` |  | bytes | Longest HTTP method word kept, with its terminating NUL (GET, POST, OPTIONS) |
| `SRV_REQUEST_FIELDS` | `2` |  |  | Fields read from the request line: the method and the URL, count |
| `SRV_WS_KEY_TEXT` | `128` |  | bytes | Longest Sec-WebSocket-Key header value kept, with its terminating NUL |
| `SRV_UPGRADE_TEXT` | `64` |  | bytes | Longest Upgrade header value kept, with its terminating NUL |
| `SRV_ACCEPT_INPUT` | `256` |  | bytes | Size of the text hashed for Sec-WebSocket-Accept: the client's key followed by SRV_WS_GUID |
| `SRV_ACCEPT_TEXT` | `64` |  | bytes | Size of the Sec-WebSocket-Accept value: the base64 text of a SHA-1 digest (28 characters) and its terminating NUL |
| `SRV_RESPONSE_TEXT` | `256` |  | bytes | Size of the 101 Switching Protocols response |
| `SRV_MS_PER_S` | `1000` |  | ms/s | Milliseconds per second |
| `SRV_US_PER_MS` | `1000` |  | us/ms | Microseconds per millisecond |
| `SRV_WINSOCK_MAJOR` | `2` |  |  | Major version of the Windows Sockets interface requested from WSAStartup |
| `SRV_WINSOCK_MINOR` | `2` |  |  | Minor version of the Windows Sockets interface requested from WSAStartup |
| `SRV_HTTP_OK` | `200` |  |  | HTTP status OK: the request succeeded |
| `SRV_HTTP_BAD_REQUEST` | `400` |  |  | HTTP status Bad Request: the request is malformed |
| `SRV_HTTP_FORBIDDEN` | `403` |  |  | HTTP status Forbidden: a path outside the served folder, or an API request from another site |
| `SRV_HTTP_NOT_FOUND` | `404` |  |  | HTTP status Not Found: no such file |
| `SRV_HTTP_NOT_ALLOWED` | `405` |  |  | HTTP status Method Not Allowed: a method other than GET for a file |
| `SRV_HTTP_TOO_LARGE` | `413` |  |  | HTTP status Content Too Large: a request body over GTILES_BODY_MAX |
| `SRV_HTTP_HEADER_TOO_LARGE` | `431` |  |  | HTTP status Request Header Fields Too Large: a request header that fills SRV_IN_MAX |
| `SRV_HTTP_UNAVAILABLE` | `503` |  |  | HTTP status Service Unavailable: the endpoint cannot serve the request now |
| `SRV_WS_FIN` | `0x80` | `128` |  | FIN bit of header byte 0: last fragment of a message |
| `SRV_WS_OPCODE_MASK` | `0x0F` | `15` |  | Opcode bits of header byte 0 |
| `SRV_WS_MASKED` | `0x80` | `128` |  | MASK bit of header byte 1: the payload is masked (every client-to-server frame) |
| `SRV_WS_LEN_MASK` | `0x7Fu` | `127` |  | Payload length bits of header byte 1 |
| `SRV_WS_LEN16` | `126u` |  |  | Payload length code for a 16-bit extended length; shorter payloads have their length in the 7 bits |
| `SRV_WS_LEN64` | `127u` |  |  | Payload length code for a 64-bit extended length |
| `SRV_WS_LEN16_LIMIT` | `65536u` |  | bytes | Payload lengths below this fit the 16-bit extended length |
| `SRV_WS_HEAD` | `2u` |  | bytes | Bytes of the basic frame header (header bytes 0 and 1) |
| `SRV_WS_EXT16_BYTES` | `2u` |  | bytes | Bytes of the 16-bit extended length |
| `SRV_WS_EXT64_BYTES` | `8u` |  | bytes | Bytes of the 64-bit extended length |
| `SRV_WS_HEAD16` | `(SRV_WS_HEAD + SRV_WS_EXT16_BYTES)` | `4` | bytes | Bytes of a frame header with a 16-bit extended length (without masking key) |
| `SRV_WS_HEAD64` | `(SRV_WS_HEAD + SRV_WS_EXT64_BYTES)` | `10` | bytes | Bytes of a frame header with a 64-bit extended length (without masking key): the longest header the server sends |
| `SRV_WS_MASK_BYTES` | `4u` |  | bytes | Bytes of the masking key of a client frame |
| `SRV_WS_CLOSE_ECHO` | `2u` |  | bytes | Bytes of a close frame's payload echoed in the reply: the 2-byte status code |
| `SRV_WS_OP_CONT` | `0x0` | `0` |  | WebSocket opcode: continuation frame |
| `SRV_WS_OP_TEXT` | `0x1` | `1` |  | WebSocket opcode: text frame |
| `SRV_WS_OP_BINARY` | `0x2` | `2` |  | WebSocket opcode: binary frame |
| `SRV_WS_OP_CLOSE` | `0x8` | `8` |  | WebSocket opcode: connection close |
| `SRV_WS_OP_PING` | `0x9` | `9` |  | WebSocket opcode: ping |
| `SRV_WS_OP_PONG` | `0xA` | `10` |  | WebSocket opcode: pong |
| `SRV_WS_GUID` | `"258EAFA5-E914-47DA-95CA-C5AB0DC85B11"` |  |  | GUID appended to the client's key before hashing it for Sec-WebSocket-Accept |
| `SRV_SHA1_DIGEST` | `20u` |  | bytes | Bytes of a SHA-1 message digest (160 bits) |
| `SRV_SHA1_WORDS` | `5` |  |  | 32-bit words of the SHA-1 hash value (H0 to H4), count |
| `SRV_SHA1_H` | `{ 0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0 }` |  |  | Initial hash value H0 to H4 |
| `SRV_SHA1_K` | `{ 0x5A827999, 0x6ED9EBA1, 0x8F1BBCDC, 0xCA62C1D6 }` |  |  | Round constants, one per stage of SRV_SHA1_STAGE_ROUNDS rounds |
| `SRV_SHA1_BLOCK` | `64u` |  | bytes | Bytes of a message block (512 bits) |
| `SRV_SHA1_BLOCK_WORDS` | `16` |  |  | 32-bit words of a message block, count |
| `SRV_SHA1_LEN_BYTES` | `8u` |  | bytes | Bytes of the message length (in bits) at the end of the padded message |
| `SRV_SHA1_PAD` | `0x80u` | `128` |  | First padding byte: a 1 bit, then zeros |
| `SRV_SHA1_WORD_BYTES` | `4u` |  | bytes | Bytes of a word (big-endian) |
| `SRV_SHA1_WORD_BITS` | `32` |  | bits | Bits of a word |
| `SRV_SHA1_ROUNDS` | `80` |  |  | Rounds of the compression function, and words of the message schedule, count |
| `SRV_SHA1_STAGE_ROUNDS` | `20` |  |  | Rounds of each stage (same function and round constant), count |
| `SRV_SHA1_PARITY_FIRST` | `(SRV_SHA1_STAGE_ROUNDS)` | `20` |  | First round of the first Parity stage (rounds 20 to 39) |
| `SRV_SHA1_MAJ_FIRST` | `(2 * SRV_SHA1_STAGE_ROUNDS)` | `40` |  | First round of the Maj stage (rounds 40 to 59) |
| `SRV_SHA1_MAJ_END` | `(3 * SRV_SHA1_STAGE_ROUNDS)` | `60` |  | First round after the Maj stage (the second Parity stage, rounds 60 to 79) |
| `SRV_SHA1_TAP_A` | `3` |  |  | Message schedule: W(t) uses W(t - 3), words |
| `SRV_SHA1_TAP_B` | `8` |  |  | Message schedule: W(t) uses W(t - 8), words |
| `SRV_SHA1_TAP_C` | `14` |  |  | Message schedule: W(t) uses W(t - 14), words |
| `SRV_SHA1_TAP_D` | `16` |  |  | Message schedule: W(t) uses W(t - 16), words |
| `SRV_SHA1_ROT_A` | `5` |  | bits | Left rotation of the working variable a in a round |
| `SRV_SHA1_ROT_B` | `30` |  | bits | Left rotation of the working variable b in a round |
| `SRV_B64_IN_BYTES` | `3u` |  | bytes | Bytes encoded by each group of characters |
| `SRV_B64_OUT_CHARS` | `4u` |  |  | Characters of each group, count |
| `SRV_B64_BITS` | `6` |  | bits | Bits encoded by each character |
| `SRV_B64_MASK` | `63u` |  |  | Mask of the bits of one character (2^6 - 1) |

#### `sim/sitl_main.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `k_sw` | `sim_sw_names` |  |  | Alias of sim_sw_names (engine switch names) |
| `k_act` | `sim_act_names` |  |  | Alias of sim_act_names (actuator names) |
| `k_lane_fault` | `sim_lane_fault_names` |  |  | Alias of sim_lane_fault_names (lane fault names) |
| `N_OF(a)` | `((int)(sizeof(a) / sizeof((a)[0])))` |  |  | Number of elements of an array |
| `S(name, unit, v)` | `sig(s, name, unit, grp, NULL, 0, (v))` |  |  | Add one signal (name, unit, value) to the schema or to a frame |
| `SE(name, tab, v)` | `sig(s, name, "", grp, tab, N_OF(tab), (v))` |  |  | Add one enumerated signal (name, name table, value) |
| `k_common_fault` | `sim_common_fault_names` |  |  |  |

#### `sim/status_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `ST_FRAME_HZ` | `30.0` |  | Hz | Rate of the frame messages (every signal's value) to the ground station |
| `ST_STATUS_HZ` | `4.0` |  | Hz | Rate of the status messages (modes, lanes, faults, weather, OS view) |
| `ST_BUS_HZ` | `5.0` |  | Hz | Rate of the bus monitor messages while the BUS tab watches a lane |
| `ST_MAX_STEPS` | `400u` |  |  | Most simulation steps run in one pass of the main loop, count |
| `ST_DT_MAX_S` | `0.1` |  | s | Longest real time counted between two passes of the main loop |
| `ST_S_PER_NS` | `1e-09` |  | s/ns | Seconds per nanosecond (POSIX clock) |
| `ST_MS_PER_S` | `1000.0` |  | ms/s | Milliseconds per second |
| `ST_EXIT_USAGE` | `2` |  |  | Exit status of azos_sitl for a wrong command line or an unknown --scenario |
| `ST_PATH_TEXT` | `260` |  | bytes | Longest folder path azos_sitl creates for the lane NVM, with its terminating NUL |
| `ST_URL_TEXT` | `64` |  | bytes | Size of the ground station address opened in the browser (http://localhost:&lt;port>/) |
| `ST_SHELL_TEXT` | `128` |  | bytes | Size of the command that opens the browser on Linux and macOS |
| `ST_CMD_TOKENS` | `12` |  |  | Words of a ground station command looked at by the main loop's own commands (sim, scn list); the whole line goes on to sim_command (CMD_TOKENS_MAX words), count |
| `ST_NUM_FIXED_ABOVE` | `1.0e5` |  |  | Values from this size up are sent with two decimals instead of six significant digits |
| `ST_JSON_INITIAL` | `(128u * 1024u)` | `131072` | bytes | First size of the message buffer (it doubles when a message does not fit) |
| `ST_JSON_GROWTH` | `2u` |  |  | Factor by which the message buffer grows |
| `ST_JSON_CTRL_END` | `0x20u` | `32` |  | First character code that a JSON string may hold unescaped; codes below are written as \\u00XX |
| `ST_SIGNAL_NAME_TEXT` | `48` |  | bytes | Longest signal name built in the schema (act.&lt;actuator>.&lt;channel>.&lt;field>), with its terminating NUL |
| `ST_GROUP_TEXT` | `24` |  | bytes | Size of a signal group name built for each lane ("Raw sensors A") |
| `ST_LANE_GROUP_TEXT` | `8` |  | bytes | Size of the signal group name of a lane ("Lane A") |
| `ST_INJECTED_TEXT` | `96` |  | bytes | Size of one line of the status message's list of injected failures |
| `ST_RIG_TEXT` | `32` |  | bytes | Size of the rigging text of the status message (actuator and position) |
| `ST_CBIT_JSON` | `32768` |  | bytes | Size of the bus CBIT list of the status message (busmon_cbit_json) |
| `ST_NOISE_JSON` | `2048` |  | bytes | Size of the sensor noise settings of the status message (sensors_json) |
| `ST_PI` | `3.14159265358979323846` |  |  | Pi |
| `ST_DEG_PER_RAD` | `(180.0 / ST_PI)` | `57.2958` | deg/rad | Degrees per radian (angles are sent in degrees) |
| `ST_TURN_DEG` | `360.0` |  | deg | Degrees in a full turn |
| `ST_WRAP_OFFSET_DEG` | `(2.0 * ST_TURN_DEG)` | `720.0` | deg | Two full turns added to a heading before it is wrapped to 0 .. 360 deg, so that fmod sees a positive angle for any heading down to -720 deg |
| `ST_G0` | `9.80665` |  | m/s^2 | Standard acceleration of gravity (load factor nz in g) |
| `ST_ISA_LAPSE_K_PER_M` | `0.0065` |  | m | Temperature lapse rate of the ISA troposphere (outside air temperature at the aircraft from the temperature at the field), K/m |
| `ST_KILO` | `1000.0` |  | W to kW) | SI prefix kilo (N to kN |
| `ST_PCT10_PER_PCT` | `10.0` |  |  | Tenths of a percent per percent (lane CPU load in the telemetry, cpu_pct10) |
| `ST_WF_TO_KGH` | `DT_FF_MAX_KGH` | `200.0` | kg/h | Fuel flow shown for a fuel demand (wf) of 1 of the FCS engine telemetry |
| `ST_BYPASS1_BIT` | `1` |  |  | Bit of bypass valve 1 in the signal act.&lt;actuator>.bypass |
| `ST_BYPASS2_BIT` | `2` |  |  | Bit of bypass valve 2 in the signal act.&lt;actuator>.bypass |
| `OS_JSON_CAP` | `(128u * 1024u)` | `131072` | bytes | Size of each OS view text buffer (os_config message, os array of the status message) |
| `OS_JSON_FAULTS` | `12u` |  |  | Records of each lane's RAM fault log given in the status message, count |
| `OS_JSON_NVM_FAULTS` | `6u` |  |  | Records of each lane's NVM fault log (kept across resets) given in the status message, count |
| `OS_JSON_HASH_MUL` | `31u` |  |  | Multiplier of the hash of the lanes' boot counts and run states that tells when to resend the OS tables |

#### `sim/terrain_job.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `TJ_PYTHON` | `TJ_PYTHON_WIN` |  |  | The interpreter started when AZOS_PYTHON does not name one [when _WIN32 is defined] |
| `TJ_PYTHON` | `TJ_PYTHON_POSIX` |  |  | The interpreter started when AZOS_PYTHON does not name one [otherwise (#else of _WIN32)] |

#### `sim/terrain_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `TERRAIN_MAGIC` | `"AZOSTER1"` |  |  | File signature, 8 characters, first bytes of every grid file |
| `TERRAIN_MAGIC_LEN` | `8` |  | bytes | Length of the signature |
| `TERRAIN_F64_SIZE` | `8` |  | bytes | Size of a double field of the header (IEEE 754 binary64, little-endian) |
| `TERRAIN_U32_SIZE` | `4` |  | bytes | Size of a uint32 field of the header (little-endian) |
| `TERRAIN_H_SIZE` | `4u` |  | bytes | Size of one height after the header (IEEE 754 binary32, little-endian) |
| `TERRAIN_OFS_LAT` | `TERRAIN_MAGIC_LEN` | `8` | bytes | Header offset: Origin latitude (double, deg WGS 84) |
| `TERRAIN_OFS_LON` | `(TERRAIN_OFS_LAT + TERRAIN_F64_SIZE)` | `16` | bytes | Header offset: Origin longitude (double, deg WGS 84) |
| `TERRAIN_OFS_ELEV` | `(TERRAIN_OFS_LON + TERRAIN_F64_SIZE)` | `24` | bytes | Header offset: Elevation the heights are relative to (double, m above MSL) |
| `TERRAIN_OFS_SPACING` | `(TERRAIN_OFS_ELEV + TERRAIN_F64_SIZE)` | `32` | bytes | Header offset: Grid spacing (double, m) |
| `TERRAIN_OFS_N0` | `(TERRAIN_OFS_SPACING + TERRAIN_F64_SIZE)` | `40` | bytes | Header offset: North of grid point (0, 0) (double, m) |
| `TERRAIN_OFS_E0` | `(TERRAIN_OFS_N0 + TERRAIN_F64_SIZE)` | `48` | bytes | Header offset: East of grid point (0, 0) (double, m) |
| `TERRAIN_OFS_NX` | `(TERRAIN_OFS_E0 + TERRAIN_F64_SIZE)` | `56` | bytes | Header offset: Columns, eastward (uint32) |
| `TERRAIN_OFS_NY` | `(TERRAIN_OFS_NX + TERRAIN_U32_SIZE)` | `60` | bytes | Header offset: Rows, northward (uint32) |
| `TERRAIN_HEADER` | `(TERRAIN_OFS_NY + TERRAIN_U32_SIZE)` | `64` | bytes | Header size: signature, 6 doubles, 2 uint32; the heights follow |
| `TERRAIN_FILE_LAT_MAX` | `90.0` |  | deg | Largest latitude magnitude a grid file may give (a larger one is a bad header) |
| `TERRAIN_FILE_LON_MAX` | `180.0` |  | deg | Largest longitude magnitude a grid file may give (a larger one is a bad header) |
| `TERRAIN_PATH_LEN` | `200` |  | bytes | Size of the file name kept with a loaded grid, with its terminating zero |
| `TERRAIN_FIND_PATH_LEN` | `400` |  | bytes | Size of a candidate path (folder, file name, terminating zero) while searching a folder |
| `TERRAIN_CELL_POINTS` | `2` |  |  | Grid points of one cell along an axis: the last cell of a side of n points starts at point n - TERRAIN_CELL_POINTS, points |
| `TERRAIN_H_SENTINEL` | `1e30` |  | m | Start of the search for the lowest and highest grid height (beyond any real height) |
| `TERRAIN_EXT` | `".azt"` |  |  | File name extension of grid files searched in the terrain folder |
| `TERRAIN_MAX_POINTS` | `4000` |  |  | Largest grid side accepted, points |
| `TERRAIN_MAX_GRIDS` | `256` |  |  | Most grids loaded for one origin: the origin's grid and the patches along routes, grids |
| `TERRAIN_MAX_TOTAL_POINTS` | `32000000` |  |  | Most heights held in all the grids of an origin together, points |
| `TERRAIN_MIN_POINTS` | `2` |  |  | Smallest grid side accepted, points |
| `TERRAIN_MIN_SPACING_M` | `1.0` |  | m | Finest grid spacing accepted |
| `TERRAIN_MAX_SPACING_M` | `10000.0` |  | m | Coarsest grid spacing accepted |
| `TERRAIN_ORIGIN_TOL_DEG` | `1e-4` |  | deg | A grid belongs to an origin when its origin is within this |
| `TERRAIN_DEFAULT_DIR` | `"terrain_cache"` |  |  | Default folder searched for a grid after "geo origin" |
| `GEO_DEFAULT_LAT` | `52.0` |  | deg: the simulator's own pad | Default origin latitude |
| `GEO_DEFAULT_LON` | `5.0` |  | deg | Default origin longitude |
| `GEO_DEFAULT_NAME` | `"AZOS pad"` |  |  | Default origin name |
| `GEO_START_LAT` | `47.46380` |  | deg | Latitude of the simulator's start location when no origin was saved (sim/geo_start.c): Seattle-Tacoma (KSEA) |
| `GEO_START_LON` | `(-122.30800)` |  | deg | Longitude of the start location when no origin was saved |
| `GEO_START_ELEV_M` | `132.0` |  | m | Field elevation of the start location when no origin was saved |
| `GEO_START_NAME` | `"KSEA"` |  |  | Name of the start location when no origin was saved |
| `GEO_SAVE_FILE` | `"geo_origin.cfg"` |  |  | File, next to the NVM folder, that keeps the last geo origin the user set, as a "geo origin" command line; read at the next start |
| `GEO_SPOT_FILE` | `"data/airport_spots.txt"` |  |  | Table of airport start spots in the ground station folder (tools/gen_airport_spots.py): a helipad, or the low end of the longest runway, of each airport that has one with coordinates |
| `GEO_SPOT_ARP_M` | `30.0` |  | m | A geo origin this near an airport's reference point is that airport: a start at the origin is a start on the airport's spot (sim/geo_start.c) |
| `GEO_SPOT_TEXT` | `32u` |  | bytes | Name of a start spot with its terminating zero ("KLAX RWY 7L") |
| `GEO_SPOT_LINE_MAX` | `160u` |  | bytes | Longest line of the start spot table |
| `GEO_SPOT_FIELDS` | `8` |  |  | Fields of a line of the start spot table, count |
| `GEO_SPOT_DIRS` | `8u` |  |  | Compass points used to say where a start spot is from the reference point, count |
| `GEO_MAX_LAT_DEG` | `89.0` |  | deg | Largest origin latitude accepted |
| `GEO_MAX_LON_DEG` | `180.0` |  | deg | Largest origin longitude magnitude accepted |
| `GEO_MIN_ELEV_M` | `(-500.0)` |  | m above MSL | Lowest origin elevation accepted |
| `GEO_MAX_ELEV_M` | `9000.0` |  | m above MSL | Highest origin elevation accepted |
| `GEO_ENV_ELEV_MIN_M` | `(-400.0)` |  | m | Field elevation range of the atmosphere model ("env elev"), m: the origin elevation is clamped to it |
| `GEO_ENV_ELEV_MAX_M` | `5000.0` |  | m | Field elevation range of the atmosphere model ("env elev"), m: the origin elevation is clamped to it |
| `GS_LOCAL_CONFIG_URL` | `"/local_config.json"` |  |  | URL of the optional, gitignored ground-station settings file |
| `TERRAIN_SKID_KT` | `60000.0` |  | N/m | Tangential stiffness of a stuck skid (static friction spring) |
| `TERRAIN_ROTOR_CHECK_POINTS` | `8` |  |  | Points round the main rotor disc edge checked against the ground for a rotor strike |
| `TJ_TOOL` | `"tools/build_terrain.py"` |  |  | The terrain tool, relative to the folder that holds the ground-station folder |
| `TJ_PYTHON_WIN` | `"python"` |  |  | Python 3 interpreter started on Windows when AZOS_PYTHON is not set |
| `TJ_PYTHON_POSIX` | `"python3"` |  |  | Python 3 interpreter started on other systems when AZOS_PYTHON is not set |
| `TJ_ENV_PYTHON` | `"AZOS_PYTHON"` |  |  | Environment variable that names the Python 3 interpreter |
| `TJ_ENV_TOOL` | `"AZOS_TERRAIN_TOOL"` |  |  | Environment variable that names the terrain tool (a test puts a stand-in there) |
| `TJ_LOG_NAME` | `"build_terrain.log"` |  |  | The tool's progress file in the terrain folder |
| `TJ_TEXT_LEN` | `200` |  | bytes | Room for a line of progress or the reason of a failure |
| `TJ_PATH_LEN` | `512` |  | bytes | Room for the path of the tool and of its log |
| `TJ_CMD_LEN` | `4096` |  | bytes | Room for the command that starts the tool |
| `TJ_LINE_LEN` | `512` |  | bytes | Room for one line of the tool's log |
| `TJ_PROGRESS_FIELDS` | `2` |  |  | Numbers of a PROGRESS line: steps done and in all, count |
| `TJ_EXIT_NO_EXEC` | `127` |  |  | Exit status of a shell that did not find the program |
| `TJ_EXIT_NO_PYTHON` | `9009` |  |  | Exit status of the Windows command processor that did not find the program |
| `TJ_POLL_S` | `0.5` |  | s | Time between two looks at the tool's progress |
| `TJ_ROUTE_POINT_LEN` | `40` |  | bytes | Room for one point "lat,lon/" of the route given to the tool |
| `TJ_START_OFF_M` | `50.0` |  | m | The aircraft farther than this from the origin is a point of the route given to the terrain tool |

#### `sim/vision_unit.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `SVU_FAULT_NAME(name, code, text)` | `[code] = text,` |  |  | Maintenance names of the vision faults, by code ("" for a code without a fault) |

#### `sim/vision_unit_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `SVU_TX_BYTES` | `(2u * BP_HDLC_WIRE_MAX)` |  | bytes | Bytes a link's transmitter queue holds |
| `SVU_LINK_BYTES_STEP` | `(HAL_VIS_LINK_BPS / 16000u)` | `62` | bytes | Bytes a link puts on its wire in one simulation step |
| `SVU_CORRUPT_EVERY` | `13u` |  |  | Bytes between two flipped bits on a corrupting link, count |
| `SVU_ROLL_BIAS_DEG` | `{ 0.10, -0.08 }` |  | deg | Roll error of each source |
| `SVU_PITCH_BIAS_DEG` | `{ -0.06, 0.09 }` |  | deg | Pitch error of each source |
| `SVU_HDG_BIAS_DEG` | `{ 0.25, -0.30 }` |  | deg | True heading error of each source |
| `SVU_GNSS_ERR_N_M` | `{ 1.5, -1.0 }` |  | m | North position error of each source |
| `SVU_GNSS_ERR_E_M` | `{ -1.0, 2.0 }` |  | m | East position error of each source |
| `SVU_GNSS_PERIOD_STEPS` | `160u` |  |  | Steps between two position updates of a source (10 Hz), steps |
| `SVU_GNSS_PHASE_STEPS` | `80u` |  |  | Steps by which source 2 updates after source 1, steps |
| `SVU_RADALT_MAX_M` | `760.0` |  | m | Highest height a source's radar altimeter gives (2500 ft) |
| `SVU_NAV_BIAS_MAX_DEG` | `180.0` |  | deg | Largest heading bias the command takes |
| `SVU_REBOOT_DELAY_MS` | `200u` |  | ms | Time from a reset of the unit to its start |
| `SVU_FAULT_ITEMS` | `(1 + HAL_VIS_NAV_SOURCES + HAL_LANES + 1)` | `7` |  | Injected failure items of the status message: the calibration, each source, each link, the false detection, count |
| `SVU_GHOST_ID` | `250u` |  |  | Identity of the false obstacle added to the reports (`vision ghost`) |
| `SVU_GHOST_HALF_M` | `10.0` |  | m | Half length and half width of the false obstacle |
| `SVU_GHOST_HEIGHT_M` | `120.0` |  | m | Height of the false obstacle's top above the ground under it |
| `SVU_GHOST_CONF` | `70u` |  | percent | Confidence given with the false obstacle when the command gives none |
| `SVU_GHOST_RANGE_MAX_M` | `2000.0` |  | m | Largest distance ahead the command takes |
| `SVU_GHOST_S_MAX` | `3600.0` |  | s | Longest time the command takes |
| `SVU_JSON_MAX` | `4096u` |  | bytes | Largest vision object of the status message |
| `SVU_DEG_PER_CODE` | `8.381903171539307e-8` |  | deg | Degrees of one position code (180 / 2^31) |
| `SVU_BOX_SIDES` | `2` |  |  | Sides of a box along each axis (and halves in a whole), count |
| `SVU_DEG_TURN` | `360.0` |  | deg | Degrees of a turn |

#### `sim/wmm_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `WMM_EPOCH` | `2025.0` |  |  | Epoch of the coefficients (decimal year), year |
| `WMM_VALID_YEARS` | `5.0` |  |  | Years after the epoch for which the model is valid (2025.0 to 2030.0), year |
| `WMM_N_MAX` | `12` |  |  | Highest degree of the expansion, count |
| `WMM_N_TERMS` | `(WMM_N_MAX * (WMM_N_MAX + 3) / 2)` | `90` |  | Number of (n, m) terms, n = 1..WMM_N_MAX, m = 0..n, count |
| `WMM_RE_M` | `6371200.0` |  | m | Geomagnetic reference radius |
| `WMM_WGS84_A_M` | `6378137.0` |  | m | WGS 84 semi-major axis |
| `WMM_WGS84_INV_F` | `298.257223563` |  |  | WGS 84 inverse flattening |
| `WMM_LEGENDRE_K` | `2.0` |  |  | The 2 of the Legendre recursions (2n - 1) and of the Schmidt normalisation sqrt(2 (n - m)! / (n + m)!) |
| `WMM_S_PER_YEAR` | `31557600.0` |  | s | Seconds of a decimal year (Julian year of 365.25 days), to turn a date into a decimal year |
| `WMM_COS_LAT_MIN` | `1.0e-10` |  |  | Smallest cosine of the geocentric latitude the east component is divided by |
| `WMM_UNIX_EPOCH_YEAR` | `1970.0` |  |  | Decimal year of the host clock's zero (1 January 1970 UTC), year |
| `WMM_G` | `{ -29351.8, -1410.8, -2556.6, 2951.1, 1649.3, 1361.0, -2404.1, 1243.8, 453.6, 895.0, 799.5, 55.7, -281.1, 12.1, -233.2, 368.9, 187.2, -138.7, -142.0, 20.9, 64.4, 63.8, 76.9, -115.7, -40.9, 14.9, -60.7, 79.5, -77.0, -8.8, 59.3, 15.8, 2.5, -11.1, 14.2, 23.2, 10.8, -17.5, 2.0, -21.7, 16.9, 15.0, -16.8, 0.9, 4.6, 7.8, 3.0, -0.2, -2.5, -13.1, 2.4, 8.6, -8.7, -12.9, -1.3, -6.4, 0.2, 2.0, -1.0, -0.6, -0.9, 1.5, 0.9, -2.7, -3.9, 2.9, -1.5, -2.5, 2.4, -0.6, -0.1, -0.6, -0.1, 1.1, -1.0, -0.2, 2.6, -2.0, -0.2, 0.3, 1.2, -1.3, 0.6, 0.6, 0.5, -0.1, -0.4, -0.2, -1.3, -0.7 }` |  |  | Main-field coefficient g(n, m) at the epoch, nT |
| `WMM_H` | `{ 0.0, 4545.4, 0.0, -3133.6, -815.1, 0.0, -56.6, 237.5, -549.5, 0.0, 278.6, -133.9, 212.0, -375.6, 0.0, 45.4, 220.2, -122.9, 43.0, 106.1, 0.0, -18.4, 16.8, 48.8, -59.8, 10.9, 72.7, 0.0, -48.9, -14.4, -1.0, 23.4, -7.4, -25.1, -2.3, 0.0, 7.1, -12.6, 11.4, -9.7, 12.7, 0.7, -5.2, 3.9, 0.0, -24.8, 12.2, 8.3, -3.3, -5.2, 7.2, -0.6, 0.8, 10.0, 0.0, 3.3, 0.0, 2.4, 5.3, -9.1, 0.4, -4.2, -3.8, 0.9, -9.1, 0.0, 0.0, 2.9, -0.6, 0.2, 0.5, -0.3, -1.2, -1.7, -2.9, -1.8, -2.3, 0.0, -1.3, 0.7, 1.0, -1.4, -0.0, 0.6, -0.1, 0.8, 0.1, -1.0, 0.1, 0.2 }` |  |  | Main-field coefficient h(n, m) at the epoch (0 for m = 0), nT |
| `WMM_GDOT` | `{ 12.0, 9.7, -11.6, -5.2, -8.0, -1.3, -4.2, 0.4, -15.6, -1.6, -2.4, -6.0, 5.6, -7.0, 0.6, 1.4, 0.0, 0.6, 2.2, 0.9, -0.2, -0.4, 0.9, 1.2, -0.9, 0.3, 0.9, -0.0, -0.1, -0.1, 0.5, -0.1, -0.8, -0.8, 0.8, -0.1, 0.2, 0.0, 0.5, -0.1, 0.3, 0.2, -0.0, 0.2, -0.0, -0.1, 0.1, 0.3, -0.3, 0.0, 0.3, -0.1, 0.1, -0.1, 0.1, 0.0, 0.1, 0.1, -0.0, -0.3, 0.0, -0.1, -0.1, -0.0, -0.0, 0.0, -0.0, 0.0, 0.0, 0.0, -0.1, 0.0, -0.0, -0.1, -0.1, -0.1, -0.1, 0.0, 0.0, -0.0, -0.0, -0.0, -0.0, 0.1, -0.0, 0.0, 0.0, -0.1, -0.0, -0.1 }` |  |  | Secular variation of g(n, m), nT/year |
| `WMM_HDOT` | `{ 0.0, -21.5, 0.0, -27.7, -12.1, 0.0, 4.0, -0.3, -4.1, 0.0, -1.1, 4.1, 1.6, -4.4, 0.0, -0.5, 2.2, 0.4, 1.7, 1.9, 0.0, 0.3, -1.6, -0.4, 0.9, 0.7, 0.9, 0.0, 0.6, 0.5, -0.8, 0.0, -1.0, 0.6, -0.2, 0.0, -0.2, 0.5, -0.4, 0.4, -0.5, -0.6, 0.3, 0.2, 0.0, -0.3, 0.3, -0.3, 0.3, 0.2, -0.1, -0.2, 0.4, 0.1, 0.0, 0.0, -0.0, -0.2, 0.1, -0.1, 0.1, 0.0, -0.1, 0.2, -0.0, 0.0, -0.0, 0.1, -0.0, 0.1, -0.0, -0.0, 0.1, -0.0, 0.0, 0.0, 0.0, 0.0, -0.0, 0.0, -0.1, 0.1, -0.0, -0.0, -0.0, 0.0, -0.0, -0.0, 0.0, -0.1 }` |  |  | Secular variation of h(n, m) (0 for m = 0), nT/year |

#### `sim/world.c`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `VOTE_MAJORITY(k, n)` | `((2u * (k)) >= (n))` |  |  | rules: allow MAGIC -- majority: 2 k >= n |

#### `sim/world.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `WORLD_STEP_US` | `AZOS_TICK_US` | `625` | us | Simulation step: one AZOS tick of every lane |
| `WORLD_STEPS_PER_S` | `(PHYS_US_PER_S / WORLD_STEP_US)` | `1600` |  | Simulation steps per second (1600) |

#### `sim/world_params.h`

| Name | Value | Evaluates to | Unit | Meaning |
|---|---|---|---|---|
| `WORLD_FMU_REV_GAIN` | `3.0` |  |  | Reversion governor of a fuel metering unit: fuel demand added per unit of power turbine underspeed (0.03 of the fuel demand range per 1 % of speed) while no lane commands the engine, 1/1 |
| `WORLD_FMU_REV_WF_MIN` | `0.25` |  |  | Reversion governor: lowest fuel demand (the engine is not put out by an overspeed) |
| `WORLD_FMU_NULL_WF` | `0.05` |  |  | Fuel metered when no coil is energised and the transfer valve is stuck in the normal position (injected failure): the metering valve at the null of its torque motor |
| `WORLD_SOV_HOLD_MS` | `100u` |  | ms | Time the engine switch must stay out of IDLE and FLY before its own contact closes the fuel shut-off valve, whatever the engine control unit commands (the hold time of the valve's solenoid) |
| `WORLD_WDG_TIMEOUT_MS` | `250u` |  | ms | Lane watchdog: time without a service before the lane is reset |
| `WORLD_REBOOT_DELAY_MS` | `200u` |  | ms | Delay from a lane reset to its reboot (then aligned to a major frame) |
| `WORLD_ROM_CRC` | `0x5EEDC0DEu` | `1592639710` |  | Program CRC the simulated lanes report to the PBIT program-memory test |
| `WORLD_RNG_SEED` | `0x1234567u` | `19088743` |  | Seed of the backplane random generator (sensor calibration offsets, fault noise, gusts) |
| `WORLD_BIAS_SEEDS` | `8` |  |  | Per-lane sensor calibration offsets drawn at start (one per sensor group), count |
| `WORLD_ENGAGE_EVENT_MS` | `50u` |  | ms | Time after a start during which servo engage and disengage events are not reported |
| `WORLD_HOLD_MAX_MS` | `8000u` |  | ms | Longest hold of the aircraft after an air or rotor-running start while the lanes engage |
| `WORLD_NVM_SAVE_MS` | `2000u` |  | ms | Period of the lane NVM saves to files |
| `WORLD_EVENTS` | `32` |  |  | Events kept in the ring for the ground station, count |
| `WORLD_EVENT_LEVEL_LEN` | `8` |  | bytes | Size of an event level text ("INFO", "WARN", "ALERT"), with its terminating zero |
| `WORLD_EVENT_TEXT_LEN` | `120` |  | bytes | Size of an event text, with its terminating zero |
| `WORLD_REPLIES` | `128` |  |  | Maintenance reply lines kept in the ring for the ground station, count |
| `WORLD_SCHED` | `64` |  |  | Timed commands waiting at most (scenario events and the "at" command), count |
| `WORLD_CMD_LEN` | `128` |  | bytes | Size of a timed command, with its terminating zero |
| `WORLD_SCN_ID_LEN` | `40` |  | bytes | Size of a scenario identifier, with its terminating zero |
| `WORLD_SCN_NAME_LEN` | `96` |  | bytes | Size of a scenario name, with its terminating zero |
| `WORLD_DIR_LEN` | `200` |  | bytes | Size of a folder name (lane NVM files, terrain grids), with its terminating zero |
| `WORLD_PATH_LEN` | `260` |  | bytes | Size of a file path (folder, file name and terminating zero) |
| `WORLD_GEO_NAME_LEN` | `64` |  | bytes | Size of the geo origin name, with its terminating zero |
| `WORLD_GUST_PERIOD_DEF` | `8.0` |  | s | Mean time between discrete gusts (when gusts are switched on) |
| `WORLD_VIS_DEF` | `20000.0` |  | m | Visibility (display and camera) |
| `WORLD_CLOUD_BASE_DEF` | `1500.0` |  | m | Cloud base above the field (display and camera) |
| `WORLD_CLOUD_COVER_DEF` | `0.25` |  |  | Cloud cover (display and camera) |
| `WORLD_HOUR_DEF` | `12.0` |  |  | Local time of day (display and camera), h |
| `WORLD_MB_RADIUS_DEF` | `400.0` |  | m | Microburst downdraft core radius |
| `WORLD_MB_SPEED_DEF` | `6.0` |  | m/s | Microburst peak downdraft |
| `WORLD_ATM_BASE_MIN` | `0.2` |  |  | Lowest base 1 - k h of the pressure-ratio power (about 13 km pressure altitude) |
| `WORLD_ATM_BASE_MAX` | `1.2` |  |  | Highest base 1 - k h of the pressure-ratio power (far below sea level) |
| `WORLD_WIND_REF_H` | `10.0` |  | m | Height of the reported mean wind |
| `WORLD_SHEAR_H_MAX` | `300.0` |  | m | Top of the surface layer: above it the wind no longer grows with height |
| `WORLD_SHEAR_EXP_MAX` | `0.5` |  |  | Largest exponent of the wind profile (h / 10 m)^n |
| `WORLD_SHEAR_FACTOR_MAX` | `2.5` |  |  | Largest factor of the 10 m wind given by the profile |
| `WORLD_GUST_LEN_MIN` | `1.5` |  | s | Shortest gust |
| `WORLD_GUST_LEN_RANGE` | `2.5` |  | s | Spread of the gust length (uniform, from the shortest) |
| `WORLD_GUST_PEAK_MIN` | `0.5` |  |  | Smallest gust peak as a fraction of the set amplitude |
| `WORLD_GUST_PEAK_RANGE` | `0.5` |  |  | Spread of the gust peak as a fraction of the set amplitude (uniform, from the smallest) |
| `WORLD_GUST_DIR_RANGE` | `60.0` |  | deg | Spread of the gust direction about downwind (uniform, plus or minus half of it) |
| `WORLD_GUST_VERT_RANGE` | `0.4` |  |  | Spread of the vertical gust as a fraction of the peak (uniform, plus or minus half of it) |
| `WORLD_GUST_GAP_MIN` | `0.5` |  | s | Shortest gap between gusts, and shortest mean period |
| `WORLD_MB_RADIUS_MIN` | `50.0` |  | m | Smallest core radius used (no division by zero) |
| `WORLD_MB_DOWN_H` | `150.0` |  | m | Height above the ground over which the downdraft grows from zero to its peak |
| `WORLD_MB_OUT_K` | `1.5` |  |  | Peak radial outflow as a multiple of the peak downdraft |
| `WORLD_MB_OUT_H` | `400.0` |  | m | Height scale of the exponential decay of the outflow |
| `WORLD_MB_OUT_MIN` | `0.4` |  |  | Outflow factor at the ground (the wall jet is slowed by friction) |
| `WORLD_MB_OUT_RISE_H` | `50.0` |  | m | Height scale of the outflow factor near the ground, WORLD_MB_OUT_MIN + h / WORLD_MB_OUT_RISE_H, at most 1 (reached 30 m above the ground) |
| `WORLD_SEL_ALT_DEF` | `30.0` |  | m | Selected altitude at simulator start |
| `WORLD_SEL_SPD_DEF` | `20.0` |  | m/s | Selected speed at simulator start, and after a start at a speed up to WORLD_SEL_SPD_MIN |
| `WORLD_SEL_SPD_MIN` | `10.0` |  | m/s | Start speed above which it becomes the selected speed (a slower start is a hover start and selects WORLD_SEL_SPD_DEF) |
| `WORLD_WP_N_DEF` | `500.0` |  | m | Selected waypoint north of the origin at simulator start |
| `WORLD_COLL_AIR` | `0.5` |  |  | Cockpit collective after an air start (mid; the flight control system holds the aircraft) |
| `WORLD_MSG_TOL_VS` | `0.1` |  | m/s | Vertical speed below which a start is reported as a plain hover |
| `WORLD_MSG_TOL_HDG` | `0.5` |  | deg | Heading below which a start is reported as a plain hover |
| `WORLD_MSG_TOL_POS` | `0.5` |  | m | Distance from the origin (north and east) below which a start is reported as a plain hover |
| `WORLD_FAULT_DEFAULTS` | `{ 20.0, 10.0, 20.0, 20.0, 50.0, 0.3, 0.3, 10.0 }` |  |  | Default fault magnitude of each sensor group (SF_\*), in ground-station units: IMU deg/s, AHRS deg, air data m and m/s, radar altimeter m, GNSS m, inceptors and LVDTs in their -1 .. 1 range, NR % |
| `WORLD_GNSS_VEL_FAULT_H` | `0.1f` |  |  | Horizontal GNSS velocity offset per metre of a position fault (bias, noise and drift), (m/s)/m |
| `WORLD_GNSS_VEL_FAULT_V` | `0.05f` |  | V | Vertical GNSS velocity offset per metre of a position fault (bias, noise and drift), (m/s)/m |
| `WORLD_HO_IMU_RATE` | `2.0f` |  | rad/s | Body rates of the IMU hard-over fault (all three axes) |
| `WORLD_GEO_HALF_TURN_DEG` | `180.0` |  | deg | Half a turn: the angle of 2^31 position codes |
| `WORLD_GEO_CODES_HALF_TURN` | `2147483648.0` |  |  | Position codes in half a turn (2^31): the GNSS position code of the buses, pi / 2^31 rad a code, codes |
| `WORLD_GEO_COS_MIN` | `0.0174524` |  |  | Smallest cosine of the latitude in the metres of a longitude code (cos 89 deg, the origins stop there) |
| `WORLD_HO_GNSS_N` | `5000.0f` |  | m | North position jump of the GNSS hard-over fault |
| `WORLD_HO_GNSS_ALT` | `3000.0f` |  | m | Altitude jump of the GNSS hard-over fault |
| `WORLD_HO_GNSS_VN` | `90.0f` |  | m/s | North velocity of the GNSS hard-over fault |
| `WORLD_HO_NR` | `130.0f` |  | % | Rotor speed of the NR sensor hard-over fault |
| `WORLD_GROUND_CORR_RATE_WOW_MPS` | `0.5` |  | m/s | Slew of the image generator's ground correction with weight on the skids |
| `WORLD_GROUND_SNAP_S` | `30.0` |  | s | After a start, the image generator's first ground answer within this time is taken at once, the aircraft moving with the ground |
| `WORLD_GROUND_CORR_RATE_AIR_MPS` | `60.0` |  | m/s | Slew of the image generator's ground correction in the air |

#### Same name, different values

These names are local to each file but mean different things; read the file you are in.

| Name | Values |
|---|---|
| `AZOS_FILE_ID` | `AZOS_FILE_FCS_ACT_HEALTH` in `apps/fcs/src/fcs_act_health.c`; `AZOS_FILE_FCS_BIT` in `apps/fcs/src/fcs_bit.c`; `AZOS_FILE_FCS_COND` in `apps/fcs/src/fcs_cond.c`; `AZOS_FILE_FCS_DRIVETRAIN` in `apps/fcs/src/fcs_drivetrain.c`; `AZOS_FILE_FCS_ELEC` in `apps/fcs/src/fcs_elec.c`; `AZOS_FILE_FCS_HEALTH` in `apps/fcs/src/fcs_health.c`; `AZOS_FILE_FCS_TAIL` in `apps/fcs/src/fcs_tail.c`; `AZOS_FILE_VIS_APP` in `apps/vision/src/vis_app.c` |

<!-- END GENERATED: constants -->

### Enumerations

<!-- BEGIN GENERATED: enums (tools/gen_glossary.py; edits here are overwritten) -->

Generated from 138 headers: 192 enumerations with 1490 members. A member without a value in the source has the previous value plus one.

#### `apps/fcs/include/fcs_act.h`

**(unnamed `enum`)**: FCS view of an MCE channel (fcs_act_chan_t::state).

| Member | Value | Meaning |
|---|---|---|
| `FCS_CH_NO_DATA` | `0` | No information (the owning lane is silent). |
| `FCS_CH_TEST` | `1` | Self-test (HAL_MCE_ST_TEST). |
| `FCS_CH_STANDBY` | `2` | Standby (HAL_MCE_ST_STANDBY). |
| `FCS_CH_ENGAGED` | `3` | Engaged (HAL_MCE_ST_ENGAGED). |
| `FCS_CH_FAILED` | `4` | Failed (HAL_MCE_ST_FAILED). |
| `FCS_CH_LOST` | `5` | The owning lane receives no valid status. |

#### `apps/fcs/include/fcs_ccdl.h`

**`fcs_ccdl_result_t`**: Result of the checks of a received message, in the order they are made.

| Member | Value | Meaning |
|---|---|---|
| `FCS_CCDL_OK` | `0` | Accepted. |
| `FCS_CCDL_E_LENGTH` | `1` | Length is not that of the channel's message. |
| `FCS_CCDL_E_CRC` | `2` | CRC-32 trailer does not match. |
| `FCS_CCDL_E_VERSION` | `3` | Layout version unknown. |
| `FCS_CCDL_E_TYPE` | `4` | Message type is not that of the channel. |
| `FCS_CCDL_E_LANE` | `5` | Lane field is not the sending lane. |
| `FCS_CCDL_RESULTS` | `6` |  |

#### `apps/fcs/include/fcs_cond.h`

**(unnamed `enum`)**: Indices of the IMU values in the conditioning arrays (FCP_IMU_N, accelerations from FCP_IMU_ACC0).

| Member | Value | Meaning |
|---|---|---|
| `CND_IMU_P` | `0` |  |
| `CND_IMU_Q` | `1` |  |
| `CND_IMU_R` | `2` |  |
| `CND_IMU_AX` | `3` |  |
| `CND_IMU_AY` | `4` |  |
| `CND_IMU_AZ` | `5` |  |

**(unnamed `enum`)**: Indices of the inceptors in the conditioning arrays (FCP_INC_N).

| Member | Value | Meaning |
|---|---|---|
| `CND_INC_LON` | `0` |  |
| `CND_INC_LAT` | `1` |  |
| `CND_INC_COLL` | `2` |  |
| `CND_INC_PED` | `3` |  |

**(unnamed `enum`)**: Indices of the magnetometer axes in the conditioning arrays (FCP_MAG_N).

| Member | Value | Meaning |
|---|---|---|
| `CND_MAG_X` | `0` |  |
| `CND_MAG_Y` | `1` |  |
| `CND_MAG_Z` | `2` |  |

#### `apps/fcs/include/fcs_cue.h`

**(unnamed `enum`)**: Flags of a lane's cue in its command message (ccdl_cmd_msg_t::cue_flags).

| Member | Value | Meaning |
|---|---|---|
| `CUE_FLAG_VALID` | `1 (0x1)` | Cue computed from valid data (hal_inceptor_cue_t::valid). |
| `CUE_FLAG_OEI` | `2 (0x2)` | Soft stop at the OEI limits (hal_inceptor_cue_t::oei). |

**(unnamed `enum`)**: Tactile cue faults reported to P2 (msg_fcs_status_t::cue_fault).

| Member | Value | Meaning |
|---|---|---|
| `CUE_FLT_WRITE` | `1 (0x1)` | The HAL rejected the cue output (FLT_CUE_WRITE). |
| `CUE_FLT_ENG` | `2 (0x2)` | Soft stop without valid engine data (FLT_CUE_ENG_DATA). |
| `CUE_FLT_NAV` | `4 (0x4)` | Shaker without valid attitude or air data (FLT_CUE_NAV_DATA). |

#### `apps/fcs/include/fcs_dt_types.h`

**`fcs_dt_eng_det_t`**: Per-engine detections: bit numbers of fcs_dt_status_t::eng. Each has its own fault code.

| Member | Value | Meaning |
|---|---|---|
| `DTE_OIL_PRESS` | `0` | Engine oil pressure low while running. |
| `DTE_OIL_TEMP` | `1` | Engine oil temperature high. |
| `DTE_CHIP` | `2` | Engine chip detector bridged. |
| `DTE_N2_HIGH` | `3` | N2 above the overspeed alert limit. |
| `DTE_OSP_TRIP` | `4` | N2 overspeed trip: the engine was shut down. |
| `DTE_FREEWHEEL` | `5` | N2 above the rotor speed while running: freewheel slipping. |
| `DTE_FUEL_PRESS` | `6` | Engine-inlet fuel pressure low while running. |
| `DTE_FUEL_FILTER` | `7` | Fuel filter impending bypass. |
| `DTE_FUEL_PUMP` | `8` | Supply-tank boost pump of this side not delivering. |
| `DTE_XFER_PUMP` | `9` | Transfer pump of this side not delivering with fuel in the main tank. |
| `DTE_LOW_LEVEL` | `10` | Supply-tank low-level switch of this side closed. |
| `DTE_SENS_INVALID` | `11` | Engine monitoring sensors reported invalid. |
| `DTE_SENS_RANGE` | `12` | Engine monitoring reading out of range. |
| `DTE_COUNT` | `13` | Number of members (not a value) |

**`fcs_dt_sys_det_t`**: Aircraft detections: bit numbers of fcs_dt_status_t::sys. Each has its own fault code.

| Member | Value | Meaning |
|---|---|---|
| `DTS_MGB_OIL_PRESS` | `0` | Main gearbox oil pressure low with the rotor driven. |
| `DTS_MGB_OIL_TEMP` | `1` | Main gearbox oil temperature high. |
| `DTS_MGB_CHIP` | `2` | Main gearbox chip detector bridged. |
| `DTS_TGB_CHIP` | `3` | Tail gearbox chip detector bridged. |
| `DTS_TGB_OIL_TEMP` | `4` | Tail gearbox oil temperature high. |
| `DTS_VIB_1R` | `5` | Main rotor once-per-revolution vibration high. |
| `DTS_VIB_NR` | `6` | Main rotor blade-passage vibration high. |
| `DTS_VIB_TR` | `7` | Tail drive shaft vibration high. |
| `DTS_FUEL_LOW` | `8` | Fuel on board below the low-fuel quantity. |
| `DTS_FUEL_LEAK` | `9` | Fuel on board falling faster than the engines burn it. |
| `DTS_DT_SENS_INVALID` | `10` | Transmission sensors reported invalid. |
| `DTS_DT_SENS_RANGE` | `11` | Transmission reading out of range. |
| `DTS_FUEL_SENS_INVALID` | `12` | Fuel system sensors reported invalid. |
| `DTS_FUEL_SENS_RANGE` | `13` | Fuel quantity reading out of range. |
| `DTS_TR_SPEED` | `14` | Tail gearbox output speed below the rotor speed: tail rotor drive lost. |
| `DTS_COUNT` | `15` | Number of members (not a value) |

**(unnamed `enum`)**: Discrete bits of fcs_dt_tlm_t::discretes, each the next one up.

| Member | Value | Meaning |
|---|---|---|
| `DTD_CHIP_ENG1` | `1` | Engine 1 chip detector. |
| `DTD_CHIP_ENG2` | `2 (0x2)` | Engine 2 chip detector. |
| `DTD_CHIP_MGB` | `4 (0x4)` | Main gearbox chip detector. |
| `DTD_CHIP_TGB` | `8 (0x8)` | Tail gearbox chip detector. |
| `DTD_BYPASS1` | `16 (0x10)` | Engine 1 fuel filter impending bypass. |
| `DTD_BYPASS2` | `32 (0x20)` | Engine 2 fuel filter impending bypass. |
| `DTD_BOOST1` | `64 (0x40)` | Boost pump 1 delivering. |
| `DTD_BOOST2` | `128 (0x80)` | Boost pump 2 delivering. |
| `DTD_XFER1` | `256 (0x100)` | Transfer pump 1 delivering. |
| `DTD_XFER2` | `512 (0x200)` | Transfer pump 2 delivering. |
| `DTD_LOW1` | `1024 (0x400)` | Supply tank 1 low-level switch. |
| `DTD_LOW2` | `2048 (0x800)` | Supply tank 2 low-level switch. |

**(unnamed `enum`)**: Vibration channels of fcs_dt_tlm_t::vib.

| Member | Value | Meaning |
|---|---|---|
| `DT_VIB_1R` | `0` | Main rotor once per revolution. |
| `DT_VIB_NR` | `1` | Main rotor blade passage (4/rev). |
| `DT_VIB_TR` | `2` | Tail drive shaft. |
| `DT_VIB_COUNT` | `3` | Number of members (not a value) |

#### `apps/fcs/include/fcs_elec.h`

**`fcs_elec_mon_t`**: Monitors of the electrical power system: indices of fcs_elec_t::det and bit numbers of fcs_elec_tlm_t::det.

| Member | Value | Meaning |
|---|---|---|
| `ELC_M_DATA` | `0` | Electrical data missing or invalid (FLT_ELEC_DATA). |
| `ELC_M_GEN1` | `1` | Generator 1 off line with engine 1 running (FLT_ELEC_GEN_OFF, 0). |
| `ELC_M_GEN2` | `2` | Generator 2 off line with engine 2 running (FLT_ELEC_GEN_OFF, 1). |
| `ELC_M_BUS1` | `3` | DC BUS 1 off (FLT_ELEC_BUS_OFF, 0). |
| `ELC_M_BUS2` | `4` | DC BUS 2 off (FLT_ELEC_BUS_OFF, 1). |
| `ELC_M_ESS` | `5` | Essential bus off (FLT_ELEC_BUS_OFF, 2). |
| `ELC_M_BATT_ONLY` | `6` | The battery is the only source (FLT_ELEC_BATT_ONLY). |
| `ELC_M_BATT_LOW` | `7` | On battery only with little endurance left (FLT_ELEC_BATT_LOW). |
| `ELC_M_BATT_OFF` | `8` | Battery not connected (FLT_ELEC_BATT_OFF). |
| `ELC_M_BATT_DISCH` | `9` | Battery discharging with a generator on line (FLT_ELEC_BATT_DISCH). |
| `ELC_M_TIE1` | `10` | Bus tie 1 open (FLT_ELEC_TIE_OPEN, 0). |
| `ELC_M_TIE2` | `11` | Bus tie 2 open (FLT_ELEC_TIE_OPEN, 1). |
| `ELC_M_COUNT` | `12` | Number of members (not a value) |

#### `apps/fcs/include/fcs_faults.h`

**`fcs_fault_t`**: Fault codes recorded in the fault log.

| Member | Value | Meaning |
|---|---|---|
| `FLT_NONE` | `0` | No fault. |
| `FLT_PBIT_CPU` | `1` | PBIT: processor test failed. |
| `FLT_PBIT_RAM` | `2` | PBIT: RAM test failed. |
| `FLT_PBIT_ROM` | `3` | PBIT: program CRC wrong. |
| `FLT_PBIT_NVM` | `4` | PBIT: NVM test failed. |
| `FLT_PBIT_WDG` | `5` | PBIT: watchdog test failed. |
| `FLT_PBIT_CONFIG` | `6` | PBIT: AZOS configuration CRC wrong. |
| `FLT_PBIT_IO` | `7` | PBIT: input/output wrap-around test failed. |
| `FLT_PBIT_CCDL` | `8` | PBIT: a CCDL partner did not answer within 3 s (recorded, not a failure). |
| `FLT_PBIT_SENSORS` | `9` | PBIT: one of this lane's own IMU, AHRS, inceptor, rotor-speed or servo-position sensors was not valid within 3 s. |
| `FLT_FAULT_CLEARED` | `10` | A fault written to the fault log since power-up is no longer detected. Detail: occurrences of the fault since P2 started (saturated at 255) \* 8388608 + its code \* 256 + its detail (FLR_OCC_SCALE, FLR_DETAIL_SCALE). |
| `FLT_SENSOR` | `20` | Sensor. Detail: group \* 16 + lane. |
| `FLT_INPUT` | `21` | Input. Detail: input \* 16 + lane. |
| `FLT_CCDL_LINK` | `30` | CCDL link. Detail: lane. |
| `FLT_LANE_VOTED_OUT` | `31` | Lane voted out. Detail: lane. |
| `FLT_LANE_WRAP` | `32` | Output wrap. Detail: actuator. |
| `FLT_LANE_MISCOMPARE` | `33` | This lane's command miscompared with the vote. |
| `FLT_OS_BUDGET` | `40` | OS budget. Detail: process. |
| `FLT_OS_OVERRUN` | `41` | AZOS frame overrun. |
| `FLT_OS_SEQUENCE` | `42` | AZOS sequence error (a critical process missed its release). |
| `FLT_OS_OTHER` | `43` | Other AZOS health-monitor error (detail: error class). |
| `FLT_ACT_TRACK` | `50` | Servo tracking. Detail: actuator. |
| `FLT_HYD_LOW` | `55` | Hyd press low. Detail: system. |
| `FLT_POWER_LOW` | `56` | Lane supply voltage below 22 V. Detail: lane. |
| `FLT_ENG_FAIL` | `60` | Engine fail. Detail: engine. |
| `FLT_ENG_START_ABORT` | `61` | Engine start aborted (detail: engine). |
| `FLT_ENG_OVERTEMP` | `62` | TOT above its limit (detail: engine). |
| `FLT_ENG_OVERTORQUE` | `63` | Torque above its limit plus 2 % (detail: engine). |
| `FLT_ENG_N1_HIGH` | `64` | N1 above its limit (detail: engine). |
| `FLT_ENG_FLAMEOUT` | `65` | Engine flameout. Detail: engine. |
| `FLT_NR_LOW` | `70` | Rotor speed below 97 % in flight (85 % with no engine delivering power). |
| `FLT_NR_HIGH` | `71` | Rotor speed above 106 %. |
| `FLT_LAW_DEGRADED` | `80` | Control law DEGRADED. |
| `FLT_LAW_DIRECT` | `81` | Control law DIRECT. |
| `FLT_IBIT_FAIL` | `90` | IBIT fail. Detail: step. |
| `FLT_CUE_WRITE` | `91` | Inceptor cue output rejected by the HAL. Detail: lane. |
| `FLT_CUE_ENG_DATA` | `92` | Collective soft stop without valid engine data. Detail: lane. |
| `FLT_CUE_NAV_DATA` | `93` | Envelope shaker without valid attitude. Detail: lane. |
| `FLT_MCE_CMD_TIMEOUT` | `100` | MCE channel lost its commands (latched by the MCE). |
| `FLT_MCE_CMD_INVALID` | `101` | MCE channel received invalid commands. |
| `FLT_MCE_LVDT` | `102` | MCE channel ram LVDT failed. |
| `FLT_MCE_COIL_OPEN` | `103` | Coil or winding open. |
| `FLT_MCE_COIL_SHORT` | `104` | Coil or winding shorted. |
| `FLT_MCE_PWR_STAGE` | `105` | Power stage failed (stuck on, over-current). |
| `FLT_MCE_ISENSE` | `106` | Current sensors disagree. |
| `FLT_MCE_OVERTEMP` | `107` | Coil or electronics over temperature. |
| `FLT_MCE_UNDERVOLT` | `108` | Channel supply low. |
| `FLT_MCE_HALT` | `109` | MCE processor halted (silent on the bus and the cross-channel link). |
| `FLT_MCE_BUS_LOSS` | `110` | Actuator bus to the MCE channel lost (channel alive on the link). |
| `FLT_MCE_STATUS_INVALID` | `111` | MCE status words fail their check word. |
| `FLT_MCE_NO_STATUS` | `112` | No MCE status, cause unknown (no other lane's view). |
| `FLT_MCE_PBIT` | `113` | MCE self-test failed at power-up or reset. |
| `FLT_MCE_TEMP_WARN` | `114` | Coil or electronics temperature high. |
| `FLT_ACT_RAM_JAM` | `120` | Ram jammed. Detail: actuator. |
| `FLT_ACT_SPOOL_JAM` | `121` | Main control valve primary slide jammed. Detail: actuator. |
| `FLT_ACT_BYPASS1` | `122` | Bypass valve of ram half 1 open with system 1 pressure. Detail: actuator. |
| `FLT_ACT_BYPASS2` | `123` | Bypass valve of ram half 2 open with system 2 pressure. Detail: actuator. |
| `FLT_ACT_FORCE_FIGHT` | `124` | Own channel fights the others: disengaged by the FCC. |
| `FLT_ACT_NO_CHANNEL` | `125` | No engaged channel while the lanes are engaged. Detail: actuator. |
| `FLT_ACT_IBIT_CHANNEL` | `126` | IBIT: an actuator does not follow one lane's channel alone. |
| `FLT_FMS_ROUTE_CRC` | `130` | Route upload: CRC mismatch. |
| `FLT_FMS_ROUTE_COUNT` | `131` | Route upload: waypoint count. Detail: count. |
| `FLT_FMS_ROUTE_VALUE` | `132` | Route upload: value out of range. Detail: waypoint. |
| `FLT_FMS_ROUTE_TYPE` | `133` | Route upload: unknown waypoint type. Detail: waypoint. |
| `FLT_FMS_ROUTE_LAND` | `134` | Route upload: landing point missing or not last. Detail: waypoint. |
| `FLT_FMS_ROUTE_LEG` | `135` | Route upload: leg too short. Detail: waypoint. |
| `FLT_FMS_ROUTE_FINAL` | `136` | Route upload: final leg too short. Detail: waypoint. |
| `FLT_FMS_ROUTE_MISMATCH` | `137` | Lanes disagree on the route. Detail: lane bits. |
| `FLT_FMS_SEQUENCE` | `138` | Leg sequencing error. Detail: waypoint. |
| `FLT_FMS_UNSTABLE` | `139` | Unstable approach, go-around. Detail: gate bits. |
| `FLT_FMS_GA_LIMIT` | `140` | Go-around limit reached. Detail: go-arounds. |
| `FLT_FMS_BANK_LIMIT` | `141` | Bank command at its limit. Detail: waypoint. |
| `FLT_FMS_PATH_LIMIT` | `142` | Vertical path not held. Detail: waypoint. |
| `FLT_FMS_NAV_LOST` | `143` | Navigation invalid in a mission. |
| `FLT_FMS_NAV_RANGE` | `144` | Navigation data not finite. |
| `FLT_FMS_ELEV` | `145` | Radar ground elevation differs from the flight-plan aerodrome elevation. Detail: 1 departure, 2 destination. |
| `FLT_ENG_OIL_PRESS` | `150` | Engine oil pressure low while running. |
| `FLT_ENG_OIL_TEMP` | `151` | Engine oil temperature high. |
| `FLT_ENG_CHIP` | `152` | Engine chip detector bridged. |
| `FLT_ENG_N2_HIGH` | `153` | N2 above the overspeed alert limit. |
| `FLT_ENG_OSP_TRIP` | `154` | N2 overspeed trip: the engine was shut down. |
| `FLT_ENG_FREEWHEEL` | `155` | N2 above the rotor speed while running: freewheel slipping. |
| `FLT_FUEL_PRESS` | `156` | Engine-inlet fuel pressure low while running. |
| `FLT_FUEL_FILTER` | `157` | Fuel filter impending bypass. |
| `FLT_FUEL_PUMP` | `158` | Supply-tank boost pump of this side not delivering. |
| `FLT_FUEL_XFER` | `159` | Transfer pump of this side not delivering with fuel in the main tank. |
| `FLT_FUEL_LOW_LEVEL` | `160` | Supply-tank low-level switch of this side closed. |
| `FLT_ENG_MON_INVALID` | `161` | Engine monitoring sensors reported invalid. |
| `FLT_ENG_MON_RANGE` | `162` | Engine monitoring reading out of range. |
| `FLT_MGB_OIL_PRESS` | `170` | Main gearbox oil pressure low with the rotor driven. |
| `FLT_MGB_OIL_TEMP` | `171` | Main gearbox oil temperature high. |
| `FLT_MGB_CHIP` | `172` | Main gearbox chip detector bridged. |
| `FLT_TGB_CHIP` | `173` | Tail gearbox chip detector bridged. |
| `FLT_TGB_OIL_TEMP` | `174` | Tail gearbox oil temperature high. |
| `FLT_VIB_MR_1R` | `175` | Main rotor once-per-revolution vibration high. |
| `FLT_VIB_MR_NR` | `176` | Main rotor blade-passage vibration high. |
| `FLT_VIB_TR_SHAFT` | `177` | Tail drive shaft vibration high. |
| `FLT_FUEL_LOW_QTY` | `178` | Fuel on board below the low-fuel quantity. |
| `FLT_FUEL_LEAK` | `179` | Fuel on board falling faster than the engines burn it. |
| `FLT_DT_SENS_INVALID` | `180` | Transmission sensors reported invalid. |
| `FLT_DT_SENS_RANGE` | `181` | Transmission reading out of range. |
| `FLT_FUEL_SENS_INVALID` | `182` | Fuel system sensors reported invalid. |
| `FLT_FUEL_SENS_RANGE` | `183` | Fuel quantity reading out of range. |
| `FLT_RBRK_START` | `184` | Rotor brake applied with an engine switch not at OFF: start inhibited (detail: engine). |
| `FLT_RBRK_ENG_RUN` | `185` | Rotor brake applied with an engine starting or running (detail: engine). |
| `FLT_RBRK_NR_HIGH` | `186` | Rotor brake applied above 50 % rotor speed or in flight. |
| `FLT_SENSOR_INVALID` | `200` | Sensor invalid indication persisted. Detail: group \* 16 + lane. |
| `FLT_IMU_STATUS` | `201` | IMU status word reports a failure or saturation. Detail: lane. |
| `FLT_IMU_TEMP` | `202` | IMU temperature outside its operating range. Detail: lane. |
| `FLT_IMU_STUCK` | `203` | IMU output frozen while the other IMUs change. Detail: lane. |
| `FLT_IMU_SELFTEST` | `204` | IMU self-test failed. Detail: lane. |
| `FLT_PRESS_RANGE` | `205` | Raw static or impact pressure out of range. Detail: lane. |
| `FLT_PITOT_HEAT` | `206` | Pitot heater current low. Detail: lane. |
| `FLT_TAT_HEAT` | `207` | Air temperature probe heater current low. Detail: lane. |
| `FLT_TAT_RANGE` | `208` | Air temperature probe reading out of range. Detail: lane. |
| `FLT_TAT_MISCOMPARE` | `209` | Air temperature probe disagrees with the others. Detail: lane. |
| `FLT_MAG_RANGE` | `210` | Magnetometer field strength out of range. Detail: lane. |
| `FLT_MAG_STUCK` | `211` | Magnetometer output frozen while the others change. Detail: lane. |
| `FLT_COND_FILTER` | `212` | A conditioning filter produced a non-finite output and was reset. Detail: lane. |
| `FLT_NOTCH_SCHED` | `213` | Rotor speed invalid: rotor notch filters not scheduled. Detail: lane. |
| `FLT_INCEPT_SPIKE` | `214` | Inceptor spikes above the allowed rate. Detail: lane. |
| `FLT_BTN_STUCK` | `215` | A push button reported pressed continuously. Detail: 0. |
| `FLT_AIRSPEED_UNREL` | `216` | Airspeed disagrees with GNSS ground speed and estimated wind. Detail: 0. |
| `FLT_BARO_ALT_UNREL` | `217` | Pressure altitude disagrees with GNSS altitude. Detail: 0. |
| `FLT_BARO_VS_UNREL` | `218` | Pressure vertical speed disagrees with GNSS vertical speed. Detail: 0. |
| `FLT_HDG_DISAGREE` | `219` | Magnetic heading disagrees with the AHRS heading. Detail: 0. |
| `FLT_NAV_GNSS_REJECT` | `220` | GNSS rejected by the navigation innovation gate. Detail: 0. |
| `FLT_NAV_RESET` | `221` | Navigation filter diverged and was reset. Detail: 0. |
| `FLT_OS_DEADLINE` | `230` | AZOS frame deadline missed in real time. Detail: error class. |
| `FLT_CCDL_LENGTH` | `300` | CCDL message of the wrong length for its channel. |
| `FLT_CCDL_CRC` | `301` | CCDL message CRC-32 wrong. |
| `FLT_CCDL_VERSION` | `302` | CCDL message layout version unknown. |
| `FLT_CCDL_TYPE` | `303` | CCDL message type not that of its channel. |
| `FLT_CCDL_LANE` | `304` | CCDL message lane field not the sending lane. |
| `FLT_FMS_DISAGREE` | `305` | Lanes' FMS state (active route, leg, phase) disagree. Detail: lane bits. |
| `FLT_FMS_OBST_CRC` | `310` | Obstacle list refused by the FMS: CRC mismatch. |
| `FLT_FMS_OBST_VALUE` | `311` | Obstacle list refused by the FMS: count, shape, position, size, heading or height. Detail: obstacle. |
| `FLT_FMS_OBST_MISMATCH` | `312` | Lanes disagree on the obstacle list. Detail: lane bits. |
| `FLT_FMS_OBST_MISSING` | `313` | No agreed obstacle list for the loaded route. |
| `FLT_FMS_PLAN_GOAL` | `314` | No path: a waypoint or the landing column is inside an obstacle's margin. Detail: waypoint. |
| `FLT_FMS_NO_PATH` | `315` | No path round or over the obstacles. Detail: waypoint. |
| `FLT_FMS_PROXIMITY` | `316` | Aircraft closer to an obstacle than the proximity limit. Detail: obstacle. |
| `FLT_FMS_GA_BLOCKED` | `317` | Go-around blocked by an obstacle: hover. Detail: obstacle. |
| `FLT_LAW_GND_SPEED` | `240` | Forward-flight mode selected on ground speed less the last wind: no usable airspeed. Detail: 0. |
| `FLT_TR_DRIVE_FAIL` | `241` | Tail rotor drive failure: gearbox speed below the rotor speed and the yaw not answering, in two lanes. Detail: 0. |
| `FLT_TR_SPEED_LOW` | `242` | Tail gearbox output speed below the rotor speed. Detail: 0. |
| `FLT_TR_AUTOROT` | `243` | Engines commanded to idle by the flight computers: automatic autorotative landing. Detail: 0. |
| `FLT_TR_NO_HOVER` | `244` | Hover modes not available: tail rotor drive failed in flight. Detail: 0. |
| `FLT_TR_SPD_UNCONFIRMED` | `245` | Tail gearbox speed low for 3 s without a yaw disturbance: speed sensing suspected. Detail: 0. |
| `FLT_FMS_ROUTE_TERRAIN` | `260` | Route upload: a leg below its minimum safe altitude. Detail: waypoint. |
| `FLT_FMS_BELOW_MSA` | `261` | Below the minimum safe altitude of the active leg. Detail: waypoint. |
| `FLT_FMS_FUEL_DEST` | `262` | Fuel predicted at the destination below the final reserve. Detail: none. |
| `FLT_ELEC_DATA` | `340` | Electrical power monitor data missing or invalid for 1 s. Detail: 0. |
| `FLT_ELEC_GEN_OFF` | `341` | Generator off line with its engine running for 1 s. Detail: generator (0, 1). |
| `FLT_ELEC_BUS_OFF` | `342` | Bus voltage below 16 V for 0.5 s. Detail: bus (0 DC BUS 1, 1 DC BUS 2, 2 ESS BUS). |
| `FLT_ELEC_BATT_ONLY` | `343` | No generator on line and the battery discharging, in flight or with an engine running, for 1 s. Detail: 0. |
| `FLT_ELEC_BATT_LOW` | `344` | On battery only with less than 5 min of endurance for 1 s. Detail: 0. |
| `FLT_ELEC_BATT_OFF` | `345` | Battery not connected to the battery bus for 1 s. Detail: 0. |
| `FLT_ELEC_BATT_DISCH` | `346` | Battery discharging with a generator or external power on line for 10 s. Detail: 0. |
| `FLT_ELEC_TIE_OPEN` | `347` | Bus tie open for 1 s. Detail: bus tie (0, 1). |
| `FLT_PWR_INTERRUPT` | `350` | Lane supply interrupted and back within the hold-up time: ridden through. Detail: length of the interrupt, frames of 6.25 ms (saturated at 255). |
| `FLT_PWR_SHUTDOWN` | `351` | Lane supply lost for 150 ms: the lane disengaged and announced its power-down. Detail: lane. |
| `FLT_PWR_LANE_AWAY` | `352` | Another lane announced its power-down and has not rejoined. Detail: lane. |
| `FLT_PWR_REJOIN` | `353` | A lane re-engaged by itself after a power loss. Detail: lane. |
| `FLT_PWR_REJOIN_LIMIT` | `354` | A lane lost its power PWR_REJOIN_MAX times: its next power-down is a lane failure. Detail: lane. |
| `FLT_BACKUP_ACTIVE` | `360` | The backup control unit flies the aircraft: an MCE channel of the lane is in backup mode. Detail: lane. |
| `FLT_BACKUP_UNAVAIL` | `361` | The backup control unit is not heard by the MCE channels of the lane for 1 s. Detail: lane. |
| `FLT_MON_TRIP` | `370` | A lane monitor has tripped: the lane's command stayed outside its band and the lane is cut off. Detail: lane whose monitor tripped. |
| `FLT_MON_FAIL` | `371` | A lane monitor is not able to check for 1 s: the lane has no protection against a common wrong command. Detail: lane whose monitor it is. |
| `FLT_ENGAGE_RB` | `372` | The engage relay of this lane reads other than the lane commands it: failed open, welded, or opened by a cause the lane does not know. Detail: lane. |
| `FLT_VIS_FAIL` | `280` | No valid sensed-obstacle report agreed by the lanes for 1 s, once one has been seen or 10 s after the unit's first report: the vision computer, its cameras or its links have failed, or it cannot see. Detail: status bits of the last report voted (HAL_VIS_ST_\*). |
| `FLT_VIS_LINK` | `281` | This lane's link from the vision computer has carried no accepted report for 0.5 s, once one has been heard. Detail: none. |
| `FLT_VIS_REPORT` | `282` | A report on this lane's link from the vision computer was refused (held 2 s). Detail: reason: 1-10 the report check (vis_icd_result_t), 11 counter not advancing, 12 pictures too old in a report that says valid, 13 not given by the HAL. |
| `FLT_VIS_VOTE` | `283` | The lanes have offered different sensed-obstacle reports with the same counter, or kept different sensed obstacles, for 1 s. Detail: disagreeing lanes, bit per lane. |
| `FLT_VIS_IMPLAUSIBLE` | `284` | A sensed obstacle was refused as implausible: too far from the aircraft, too small or too large, or its top too far from the ground (held 2 s). Detail: its identity. |
| `FLT_VIS_AHEAD` | `285` | A sensed obstacle is ahead within 15 s on the ground track, or the FMS is avoiding one (and for 3 s after). Detail: kept sensed obstacle. |
| `FLT_VIS_FULL` | `286` | A sensed obstacle kept by the lanes did not fit in the obstacle map: the FMS holds a hover. Detail: sensed obstacles left out. |
| `FLT_FMS_GA_STRAIGHT` | `380` | No go-around racetrack is clear of the obstacles or the terrain: the FMS climbs straight ahead to a safe altitude and hovers there. Detail: first obstacle in the way of a racetrack (255: the terrain). |
| `FLT_FMS_GA_OTHER` | `381` | The first go-around racetrack (to the right, the re-entry fix 3 km out) is not clear: another is flown. Detail: way flown (2 left, 3 right with the nearer fix, 4 left with the nearer fix). |
| `FLT_FMS_GA_NO_TERRAIN` | `382` | Go-around flown without a terrain check: the route declares no go-around terrain minimum (manual route, or terrain check off). Detail: none. |
| `FLT_HGT_INVALID` | `385` | Height above ground declared invalid: no radar altimeter tracks and the height without the radar does not confirm them out of range. Detail: 1: no height without the radar (no flight plan, no ground learned); 2: the height without the radar below FNP_RA_OOR_MIN (HGT_WHY_NOREF, HGT_WHY_LOW). |
| `FLT_RA_NO_TRACK` | `386` | Radar altimeter without a track where the height without the radar is within its range (logged for maintenance; the crew sees HEIGHT INVALID). Detail: lane whose radar altimeter sends no computed data. |
| `FLT_ECU_FUEL_REV` | `400` | A fuel metering unit is on its hydromechanical reversion governor: no channel of the engine control unit drives it. Detail: engine (0 ENG 1, 1 ENG 2). |
| `FLT_ECU_REV_FAIL` | `401` | The pre-flight test of a fuel metering unit's reversion failed. Detail: engine (0 ENG 1, 1 ENG 2). |
| `FLT_ECU_CHANNEL` | `402` | A channel of an engine control unit is not healthy or not heard: the unit has no standby. Detail: engine (0 ENG 1, 1 ENG 2). |
| `FLT_ECU_NO_LANE` | `403` | An engine control unit hears no lane and governs alone, while this lane hears it. Detail: engine (0 ENG 1, 1 ENG 2). |
| `FLT_ECU_REV_UNTESTED` | `404` | FLY selected on the ground and the reversion of the fuel metering unit has not been tested since the unit's power-up. Detail: engine (0 ENG 1, 1 ENG 2). |
| `FLT_VIS_LIDAR` | `390` | No valid sensed-obstacle report with the lidar agreed by the lanes for 1 s, once one has been seen or 10 s after the unit's first report: the obstacle lidar is lost, failed, switched off or sees too short in the weather. Detail: status bits of the last report voted (HAL_VIS_ST_\*). |
| `FLT_VIS_RESTART` | `392` | The vision computer started again: after no accepted report for 0.5 s this lane's link carried 3 good reports in a row with message counters rising by 1 behind the last one accepted, and the lane took up the new sequence (held 2 s). Detail: new sequences taken up since the lane started (at most 255). |
| `FLT_VIS_NO_REPORT` | `391` | No report of the vision computer agreed by the lanes for 1 s, once a frame of it has come: the unit is silent or every report is refused (layout version, CRC, length); held as VISION FAIL is. Detail: reason of the last refusal on this lane's link while one is held (as FLT_VIS_REPORT), 0 when the link is silent. |

#### `apps/fcs/include/fcs_fms.h`

**`fcs_fms_flt_t`**: Detection points of the FMS. Each is reported as its own fault (FLT_FMS_\* in fcs_types.h) through the FCS status message to the fault management of P2.

| Member | Value | Meaning |
|---|---|---|
| `FMS_FLT_ROUTE_CRC` | `0` | Upload rejected: CRC mismatch. |
| `FMS_FLT_ROUTE_COUNT` | `1` | Upload rejected: waypoint count. detail: count. |
| `FMS_FLT_ROUTE_VALUE` | `2` | Upload rejected: value not finite or out of range. detail: waypoint. |
| `FMS_FLT_ROUTE_TYPE` | `3` | Upload rejected: unknown waypoint type. detail: waypoint. |
| `FMS_FLT_ROUTE_LAND` | `4` | Upload rejected: landing point missing or not last. detail: waypoint. |
| `FMS_FLT_ROUTE_LEG` | `5` | Upload rejected: leg too short. detail: waypoint. |
| `FMS_FLT_ROUTE_FINAL` | `6` | Upload rejected: final leg too short. detail: waypoint. |
| `FMS_FLT_ROUTE_MISMATCH` | `7` | Lanes disagree on the route. detail: disagreeing lane bits. |
| `FMS_FLT_SEQUENCE` | `8` | Leg sequencing error. detail: active waypoint. |
| `FMS_FLT_UNSTABLE` | `9` | Unstable approach: go-around. detail: gate bits (FMS_GATE_\*). |
| `FMS_FLT_GA_LIMIT` | `10` | Go-around limit reached: hover hold. detail: go-arounds. |
| `FMS_FLT_BANK_LIMIT` | `11` | Guidance limit: bank command saturated. detail: active waypoint. |
| `FMS_FLT_PATH_LIMIT` | `12` | Guidance limit: vertical path not held. detail: active waypoint. |
| `FMS_FLT_NAV_LOST` | `13` | Navigation data invalid with FMS engaged: FMS dropped. |
| `FMS_FLT_NAV_RANGE` | `14` | Navigation data not finite: FMS step skipped. |
| `FMS_FLT_ELEV` | `15` | Ground elevation from the radar altimeter differs from the flight-plan aerodrome elevation. detail: 1 departure, 2 destination. |
| `FMS_FLT_DISAGREE` | `16` | Lanes disagree on the active route, leg or phase. detail: lane bits. |
| `FMS_FLT_OBST_CRC` | `17` | Obstacle list refused: CRC mismatch. |
| `FMS_FLT_OBST_VALUE` | `18` | Obstacle list refused: count, shape, position, size, heading or height. detail: obstacle. |
| `FMS_FLT_OBST_MISMATCH` | `19` | Lanes disagree on the obstacle list. detail: disagreeing lane bits. |
| `FMS_FLT_OBST_MISSING` | `20` | No agreed obstacle list for the loaded route in PLN_OBST_WAIT_MS. |
| `FMS_FLT_PLAN_GOAL` | `21` | No path: a waypoint or the landing column is inside an obstacle's margin. detail: waypoint. |
| `FMS_FLT_NO_PATH` | `22` | No path round or over the obstacles (or path too long, or the work limit). detail: waypoint. |
| `FMS_FLT_PROXIMITY` | `23` | Closer to an obstacle than PLN_PROX_D. detail: obstacle. |
| `FMS_FLT_GA_BLOCKED` | `24` | Go-around climb-out blocked by an obstacle (or the rest of the go-around by a sensed one found during it): hover. detail: obstacle. |
| `FMS_FLT_ROUTE_TERRAIN` | `25` | Upload rejected: a leg below its minimum safe altitude. detail: waypoint. |
| `FMS_FLT_BELOW_MSA` | `26` | In a mission, below the minimum safe altitude of the active leg. detail: waypoint. |
| `FMS_FLT_FUEL_DEST` | `27` | Fuel predicted at the destination below the final reserve. |
| `FMS_FLT_GA_STRAIGHT` | `28` | No go-around racetrack clear: climb straight ahead to a safe altitude and hover there. detail: obstacle, FMS_GA_TERRAIN for the terrain. |
| `FMS_FLT_GA_OTHER` | `29` | The first go-around racetrack tried was not clear: another is flown. detail: the way flown (FMS_GA_\*). |
| `FMS_FLT_GA_NO_TERRAIN` | `30` | Go-around flown without a terrain check: the route declares no go-around terrain minimum. |
| `FMS_FLT_COUNT` | `31` | Number of members (not a value) |

**(unnamed `enum`)**: Ways of a go-around (fcs_fms_t::ga_way), in the order they are tried (fcs_fms_ga_plan).

| Member | Value | Meaning |
|---|---|---|
| `FMS_GA_NONE` | `0` | No go-around planned. |
| `FMS_GA_RIGHT` | `1` | Racetrack to the right, the re-entry fix FMS_FIX_DIST out. |
| `FMS_GA_LEFT` | `2` | Racetrack to the left, the same fix. |
| `FMS_GA_RIGHT_NEAR` | `3` | Racetrack to the right, the re-entry fix PLN_GA_FIX_NEAR out. |
| `FMS_GA_LEFT_NEAR` | `4` | Racetrack to the left, that fix. |
| `FMS_GA_STRAIGHT` | `5` | No racetrack clear: straight ahead to a safe altitude, then hover. |
| `FMS_GA_BLOCKED` | `6` | The climb-out blocked: hover where the go-around began, climbing. |

**(unnamed `enum`)**: Segments of a go-around flown (fcs_fms_t::ga_seg).

| Member | Value | Meaning |
|---|---|---|
| `FMS_GA_SEG_NONE` | `0` | Not flying a go-around's segments (hover, or no go-around). |
| `FMS_GA_SEG_CLIMB` | `1` | Climb-out straight ahead along the final track. |
| `FMS_GA_SEG_TURN1` | `2` | First half circle, onto the outbound leg. |
| `FMS_GA_SEG_OUT` | `3` | Outbound leg, parallel to the final track. |
| `FMS_GA_SEG_TURN2` | `4` | Second half circle, onto the final track at the re-entry fix. |

**(unnamed `enum`)**: Gate bits of the unstable-approach fault detail.

| Member | Value | Meaning |
|---|---|---|
| `FMS_GATE_PATH` | `1 (0x1)` | Off the glide path. |
| `FMS_GATE_FAST` | `2 (0x2)` | Too fast. |
| `FMS_GATE_SLOW` | `4 (0x4)` | Too slow. |
| `FMS_GATE_TRACK` | `8 (0x8)` | Off the final track. |

**(unnamed `enum`)**: Aerodrome of an elevation-monitor trip (detail of FMS_FLT_ELEV).

| Member | Value | Meaning |
|---|---|---|
| `FMS_ELEV_AT_DEP` | `1` | The departure (route origin). |
| `FMS_ELEV_AT_DEST` | `2` | The destination (landing point). |

**`fcs_fms_phase_t`**: Mission phases.

| Member | Value | Meaning |
|---|---|---|
| `FMS_PREFLIGHT` | `0` | Route loaded or not; mission not started. |
| `FMS_TAKEOFF` | `1` | Automatic vertical take-off (AUTO T/O). |
| `FMS_CLIMB` | `2` | Climbing to the altitude of the active leg. |
| `FMS_CRUISE` | `3` | Level en route. |
| `FMS_DESCENT` | `4` | Past the top of descent, on the descent path. |
| `FMS_APPROACH` | `5` | On the final approach to the landing point. |
| `FMS_LANDING` | `6` | Hover above the landing point, then AUTO LAND. |
| `FMS_LANDED` | `7` | On the ground at the end of the mission. |
| `FMS_GO_AROUND` | `8` | Missed approach: climb out and come back to the approach. |
| `FMS_PHASE_COUNT` | `9` | Number of members (not a value) |

**`fcs_route_stat_t`**: Status of the latest route upload: validation, then cross-lane agreement.

| Member | Value | Meaning |
|---|---|---|
| `ROUTE_NONE` | `0` | No route uploaded. |
| `ROUTE_OK` | `1` | Valid and the same in every healthy lane: loaded. |
| `ROUTE_PENDING` | `2` | Valid here; waiting for the other lanes to agree. |
| `ROUTE_E_CRC` | `3` | The CRC does not match the contents. |
| `ROUTE_E_COUNT` | `4` | No waypoint, or more than HAL_ROUTE_MAX. |
| `ROUTE_E_VALUE` | `5` | A value is not finite or is out of range. |
| `ROUTE_E_TYPE` | `6` | Unknown waypoint type. |
| `ROUTE_E_LAND` | `7` | The landing point is not the last waypoint, or there is none. |
| `ROUTE_E_LEG` | `8` | Two consecutive waypoints closer than FMS_LEG_MIN. |
| `ROUTE_E_FINAL` | `9` | The final approach leg is shorter than FMS_FINAL_MIN. |
| `ROUTE_E_MISMATCH` | `10` | The healthy lanes hold different routes. |
| `ROUTE_E_TERRAIN` | `11` | A leg is flown, or entered, below its minimum safe altitude. |
| `ROUTE_STAT_COUNT` | `12` | Number of members (not a value) |

**`fcs_fms_why_t`**: Why the FMS mode is not engaged after the crew tried (fcs_fms_tlm_t::why).

| Member | Value | Meaning |
|---|---|---|
| `FMS_WHY_NONE` | `0` | Engaged, disengaged by the crew, or never tried. |
| `FMS_WHY_ROUTE` | `1` | The FMS button was refused: no route available (route_stat says why). |
| `FMS_WHY_LAW` | `2` | Refused or dropped: the control law is not NORMAL. |
| `FMS_WHY_NAV` | `3` | Refused: no valid velocity or attitude. |
| `FMS_WHY_COLL` | `4` | Dropped: the collective lever is out of its detent. |
| `FMS_WHY_CYCLIC` | `5` | Dropped: the cyclic is out of its dead band. |
| `FMS_WHY_PEDALS` | `6` | Dropped: the pedals are out of their dead band. |
| `FMS_WHY_COUNT` | `7` | Number of members (not a value) |

**`fcs_path_state_t`**: State of the path flown (fcs_fms_tlm_t::path_state).

| Member | Value | Meaning |
|---|---|---|
| `PATH_OFF` | `0` | No route loaded. |
| `PATH_PLANNING` | `1` | Waiting for the obstacle list of the loaded route, or planning. |
| `PATH_READY` | `2` | Path ready (the route itself when there is no obstacle). |
| `PATH_FAILED` | `3` | No path: obstacle list missing or refused, or no way round or over. |
| `PATH_HOLD` | `4` | Hovering with the FMS engaged: no path, or stopped close to an obstacle. |
| `PATH_STATE_COUNT` | `5` | Number of members (not a value) |

**(unnamed `enum`)**: Why the FMS holds a hover on its own (fcs_fms_t::ph_hold).

| Member | Value | Meaning |
|---|---|---|
| `FMS_PH_NONE` | `0` | No hold. |
| `FMS_PH_PLAN` | `1` | Planning from the present position at the start of the mission. |
| `FMS_PH_NOPATH` | `2` | No path for the loaded route. |
| `FMS_PH_PROX` | `3` | Closer to an obstacle than PLN_PROX_D. |

**(unnamed `enum`)**: Flag bits of fcs_fms_tlm_t::flags.

| Member | Value | Meaning |
|---|---|---|
| `FMS_F_ENGAGED` | `1 (0x1)` | FMS mode engaged. |
| `FMS_F_AVAIL` | `2 (0x2)` | FMS mode can be engaged now. |
| `FMS_F_OEI` | `4 (0x4)` | One engine inoperative: OEI speed and climb limits. |
| `FMS_F_TURN` | `8 (0x8)` | Flying a fly-by turn. |
| `FMS_F_GATES` | `16 (0x10)` | Stabilised-approach gates monitored. |
| `FMS_F_UNSTABLE` | `32 (0x20)` | Approach outside a gate now. |
| `FMS_F_HOLD` | `64 (0x40)` | Hovering over a hover point, or after the last go-around. |
| `FMS_F_FIX` | `128 (0x80)` | Flying to the go-around re-entry fix. |

**(unnamed `enum`)**: Flag bits of fcs_fms_tlm_t::flags2.

| Member | Value | Meaning |
|---|---|---|
| `FMS_F2_MSA` | `1 (0x1)` | The active leg has a minimum safe altitude (msa). |
| `FMS_F2_BELOW_MSA` | `2 (0x2)` | Below the minimum that applies now (min_alt), tolerance and time passed. |
| `FMS_F2_FUEL` | `4 (0x4)` | fuel_dest and fuel_res are a prediction. |
| `FMS_F2_FUEL_LOW` | `8 (0x8)` | The prediction is below the final reserve, time passed. |
| `FMS_F2_GA_LEFT` | `16 (0x10)` | The go-around racetrack is to the left. |
| `FMS_F2_GA_NEAR` | `32 (0x20)` | Its re-entry fix is PLN_GA_FIX_NEAR out. |
| `FMS_F2_GA_STRAIGHT` | `64 (0x40)` | Go-around straight ahead to a safe altitude (no racetrack clear). |
| `FMS_F2_GA_NO_TERR` | `128 (0x80)` | The go-around's terrain was not checked (no minimum declared). |

#### `apps/fcs/include/fcs_lane.h`

**(unnamed `enum`)**: Partition indices.

| Member | Value | Meaning |
|---|---|---|
| `PART_FCS` | `0` | P0, flight control (DAL A) |
| `PART_ENGINE` | `1` | P1, engine control (DAL A) |
| `PART_HEALTH` | `2` | P2, health monitoring, BIT and maintenance (DAL B) |
| `PART_IO` | `3` | P3, telemetry and maintenance input/output (DAL D) |
| `PART_COUNT` | `4` | Number of members (not a value) |

**(unnamed `enum`)**: Process indices (schedule table order).

| Member | Value | Meaning |
|---|---|---|
| `PROC_INPUT` | `0` |  |
| `PROC_VOTE` | `1` |  |
| `PROC_NAV` | `2` |  |
| `PROC_MODES` | `3` |  |
| `PROC_GUIDANCE` | `4` |  |
| `PROC_CLAW` | `5` |  |
| `PROC_OUTPUT` | `6` |  |
| `PROC_ENGINE` | `7` |  |
| `PROC_ENG_MON` | `8` |  |
| `PROC_CBIT` | `9` |  |
| `PROC_FAULTS` | `10` |  |
| `PROC_BIT` | `11` |  |
| `PROC_TELEMETRY` | `12` |  |
| `PROC_MAINT_IO` | `13` |  |
| `PROC_OS_HEALTH` | `14` |  |
| `PROC_FMS` | `15` |  |
| `PROC_COUNT` | `16` | Number of members (not a value) |

**(unnamed `enum`)**: Module schedule indices.

| Member | Value | Meaning |
|---|---|---|
| `SCHED_FLIGHT` | `0` |  |
| `SCHED_MAINT` | `1` |  |
| `SCHED_COUNT` | `2` | Number of members (not a value) |

**(unnamed `enum`)**: Port indices.

| Member | Value | Meaning |
|---|---|---|
| `PORT_FCS_TO_ENG` | `0` |  |
| `PORT_ENG_TO_FCS` | `1` |  |
| `PORT_FCS_STATUS` | `2` |  |
| `PORT_ENG_STATUS` | `3` |  |
| `PORT_HEALTH_TO_FCS` | `4` |  |
| `PORT_HEALTH_TO_ENG` | `5` |  |
| `PORT_TLM_FCS` | `6` |  |
| `PORT_TLM_ENG` | `7` |  |
| `PORT_TLM_HEALTH` | `8` |  |
| `PORT_MAINT_REQ` | `9` |  |
| `PORT_MAINT_RSP` | `10` |  |
| `PORT_COUNT` | `11` | Number of members (not a value) |

**(unnamed `enum`)**: Exceedance monitors of an engine (fcs_engine_t::exc_n).

| Member | Value | Meaning |
|---|---|---|
| `EXC_TOT` | `0` |  |
| `EXC_TQ` | `1` |  |
| `EXC_N1` | `2` |  |
| `EXC_COUNT` | `3` | Number of members (not a value) |

**(unnamed `enum`)**: Persistence counters of the engine control unit monitoring (monitor frames).

| Member | Value | Meaning |
|---|---|---|
| `EUP_REV` | `0` |  |
| `EUP_SILENT` | `1` |  |
| `EUP_CHANNEL` | `2` |  |
| `EUP_NO_LANE` | `3` |  |
| `EUP_UNTESTED` | `4` |  |
| `EUP_COUNT` | `5` | Number of members (not a value) |

#### `apps/fcs/include/fcs_obst.h`

**(unnamed `enum`)**: Obstacle kinds (the values of the obstacle list, HAL_OBST_\*).

| Member | Value | Meaning |
|---|---|---|
| `FCS_OBST_BOX` | `0` | Box: half length along the heading, half width across. |
| `FCS_OBST_CYLINDER` | `1` | Vertical cylinder: radius = half length. |

#### `apps/fcs/include/fcs_plan.h`

**(unnamed `enum`)**: Flags of a path point.

| Member | Value | Meaning |
|---|---|---|
| `PLN_F_START` | `1 (0x1)` | The start of the path: the present position or the departure. |
| `PLN_F_AVOID` | `2 (0x2)` | Point added by the planner round an obstacle. |
| `PLN_F_CLIMB` | `4 (0x4)` | Point at the raised altitude of a climb over obstacles. |
| `PLN_F_HOLD` | `8 (0x8)` | Last point of a climb: no descent toward later points before it. |
| `PLN_F_FINAL` | `16 (0x10)` | Start of the straight final approach chosen by the planner. |
| `PLN_F_STEEP` | `32 (0x20)` | Hover above the landing point, then a vertical descent to it. |
| `PLN_F_SLOW` | `64 (0x40)` | Where the speed falls to PLN_AVOID_SPD before an avoidance point. |

**`fcs_plan_state_t`**: Planner state.

| Member | Value | Meaning |
|---|---|---|
| `PLN_IDLE` | `0` | No plan. |
| `PLN_BUSY` | `1` | Planning. |
| `PLN_DONE` | `2` | Path ready. |
| `PLN_FAILED` | `3` | No path: see fcs_plan_err_t. |
| `PLN_STATE_COUNT` | `4` | Number of members (not a value) |

**`fcs_plan_err_t`**: Why a plan failed.

| Member | Value | Meaning |
|---|---|---|
| `PLN_E_NONE` | `0` | No failure. |
| `PLN_E_GOAL` | `1` | A waypoint (or the landing point's descent column) is inside an obstacle's margin. |
| `PLN_E_NO_PATH` | `2` | No path round or over the obstacles to a waypoint. |
| `PLN_E_FULL` | `3` | The path needs more than PLN_PATH_MAX points. |
| `PLN_E_WORK` | `4` | More than PLN_OPS_MAX operations. |
| `PLN_E_COUNT` | `5` | Number of members (not a value) |

#### `apps/fcs/include/fcs_power.h`

**`fcs_pwr_state_t`**: State of this lane's supply.

| Member | Value | Meaning |
|---|---|---|
| `FCS_PWR_OK` | `0` | Supply present. |
| `FCS_PWR_INTERRUPT` | `1` | Supply lost: the lane runs on its hold-up energy, all functions kept. |
| `FCS_PWR_DOWN` | `2` | Supply lost for PWR_SHUTDOWN_MS: the lane has disengaged and announced it. |

#### `apps/fcs/include/fcs_types.h`

**`fcs_phase_t`**: Flight phase.

| Member | Value | Meaning |
|---|---|---|
| `PH_POWER_UP` | `0` | Value at boot, before the first frame of the modes process |
| `PH_PBIT` | `1` | Power-up BIT running |
| `PH_GROUND_OFF` | `2` | On the ground, no engine running, rotor stopped (NR 10 % or less) |
| `PH_MAINTENANCE` | `3` | Maintenance mode active |
| `PH_ENGINE_START` | `4` | On the ground, an engine is starting |
| `PH_GROUND_IDLE` | `5` | On the ground, an engine running, NR below 95 % |
| `PH_GROUND_RUN` | `6` | On the ground, an engine running, NR 95 % or more |
| `PH_TAKEOFF` | `7` | Airborne after a ground phase, until 3 m above the ground |
| `PH_HOVER` | `8` | Airborne at low speed (not in forward-flight mode) |
| `PH_FORWARD_FLIGHT` | `9` | Airborne in forward-flight mode |
| `PH_LANDING` | `10` | Below 3 m and descending faster than 0.2 m/s |
| `PH_AUTOROTATION` | `11` | Airborne with no engine delivering power |
| `PH_SHUTDOWN` | `12` | On the ground, no engine running, rotor still turning (NR above 10 %) |
| `PH_PBIT_FAIL` | `13` | Power-up BIT failed |
| `PH_COUNT` | `14` | Number of members (not a value) |

**`fcs_law_t`**: Control law.

| Member | Value | Meaning |
|---|---|---|
| `LAW_NORMAL` | `0` | Full law: attitude command in pitch and roll, yaw-rate command |
| `LAW_DEGRADED` | `1` | Attitude lost: rate command in pitch and roll, lever drives the collective |
| `LAW_DIRECT` | `2` | Body rates lost or pilot selection: stick to servo, rate damping when rates are valid |
| `LAW_COUNT` | `3` | Number of members (not a value) |

**`fcs_axis_mode_t`**: Pitch and roll axis modes. The autorotation flare is not a mode of its own: it keeps the pitch mode and bounds the pitch command (LLR-FCS-GUI-019).

| Member | Value | Meaning |
|---|---|---|
| `AX_GROUND` | `0` | On the ground: 0.3 of the cyclic authority, integrators held at zero |
| `AX_TRC` | `1` | Translational rate command: the stick commands ground velocity |
| `AX_ACAH` | `2` | Attitude command, attitude hold (low speed without velocity data) |
| `AX_SPEED` | `3` | Forward flight, pitch: holds the speed reference |
| `AX_ATTITUDE` | `4` | Forward flight, roll: the stick commands bank; heading hold when centred |
| `AX_RATE` | `5` | DEGRADED law: the stick commands pitch or roll rate |
| `AX_DIRECT` | `6` | DIRECT law |
| `AX_MAINT` | `7` | Maintenance phase |
| `AX_COUNT` | `8` | Number of members (not a value) |

**`fcs_yaw_mode_t`**: Yaw axis modes.

| Member | Value | Meaning |
|---|---|---|
| `YAW_GROUND` | `0` | On the ground: the pedals drive the tail rotor directly |
| `YAW_HDG_HOLD` | `1` | Heading hold |
| `YAW_RATE` | `2` | The pedals command yaw rate |
| `YAW_COORD` | `3` | Forward flight: turn coordination plus a pedal yaw rate |
| `YAW_DIRECT` | `4` | DIRECT law |
| `YAW_COUNT` | `5` | Number of members (not a value) |

**`fcs_heave_mode_t`**: Heave (collective) axis modes.

| Member | Value | Meaning |
|---|---|---|
| `HV_GROUND` | `0` | Collective moves to flat pitch (0.05) at 0.3 per second |
| `HV_ALT_HOLD` | `1` | Altitude hold, through the vertical-speed loop |
| `HV_VSPEED` | `2` | Vertical-speed command from the lever or an autopilot mode |
| `HV_NR_GOV` | `3` | Autorotation: the collective governs rotor speed to 100 % |
| `HV_DIRECT` | `4` | The lever drives the collective |
| `HV_COUNT` | `5` | Number of members (not a value) |

**(unnamed `enum`)**: Autopilot modes (bits, in order).

| Member | Value | Meaning |
|---|---|---|
| `AP_ALT` | `1` | ALT: fly to and hold the selected altitude |
| `AP_HDG` | `2 (0x2)` | HDG: fly the selected heading |
| `AP_SPD` | `4 (0x4)` | SPD: fly the selected speed |
| `AP_NAV` | `8 (0x8)` | NAV: fly to the selected waypoint and hover over it |
| `AP_HOVER` | `16 (0x10)` | HOVER: slow down and hold the position |
| `AP_AUTO_TO` | `32 (0x20)` | AUTO T/O: climb at 1.5 m/s to a 10 m hover |
| `AP_AUTO_LAND` | `64 (0x40)` | AUTO LAND: descend at 1 m/s, 0.5 m/s below 5 m, until touchdown |
| `AP_FMS` | `128 (0x80)` | Flight management: automatic mission along the loaded route. |

**`fcs_hover_phase_t`**: Automatic hover phase, for the flight-mode annunciator.

| Member | Value | Meaning |
|---|---|---|
| `HOVER_NONE` | `0` | HOVER not engaged, or on the ground. |
| `HOVER_DECEL` | `1` | Slowing down to a hover. |
| `HOVER_HOLD` | `2` | Holding the hover position. |

**`fcs_eng_state_t`**: Engine control state. CRANK, LIGHTOFF and ACCEL are the phases of a start.

| Member | Value | Meaning |
|---|---|---|
| `ENG_OFF` | `0` | Fuel off, engine stopped. |
| `ENG_CRANK` | `1` | Starter turns the engine; no fuel yet. |
| `ENG_LIGHTOFF` | `2` | Starter, ignition and start fuel; waiting for combustion. |
| `ENG_ACCEL` | `3` | Lit; accelerating to ground idle. |
| `ENG_IDLE` | `4` | Ground idle, N1 governed. |
| `ENG_FLY` | `5` | Rotor speed governed, sharing the load. |
| `ENG_OEI` | `6` | Flying with the other engine out: higher limits. |
| `ENG_RELIGHT` | `7` | Automatic relight after a flame-out in flight. |
| `ENG_SHUTDOWN` | `8` | Fuel off, running down. |
| `ENG_MOTOR` | `9` | Dry motoring after an aborted start: starter only, purges fuel. |
| `ENG_ABORT` | `10` | Start aborted; waits for the switch to OFF. |
| `ENG_FAILED` | `11` | Failure latched; waits for the switch to OFF. |
| `ENG_STATE_COUNT` | `12` | Number of members (not a value) |

**`fcs_abort_t`**: Reason of the last start abort.

| Member | Value | Meaning |
|---|---|---|
| `ABORT_NONE` | `0` | No abort. |
| `ABORT_SWITCH` | `1` | Switch returned to OFF during the start. |
| `ABORT_CRANK` | `2` | Starter did not reach light-off speed. |
| `ABORT_NO_LIGHT` | `3` | No light-off after fuel on. |
| `ABORT_HOT` | `4` | Temperature limit exceeded (hot start). |
| `ABORT_HUNG` | `5` | N1 stopped rising before idle (hung start). |
| `ABORT_TIMEOUT` | `6` | Start took too long. |
| `ABORT_COUNT` | `7` | Number of members (not a value) |

**`fcs_lane_state_t`**: Lane state.

| Member | Value | Meaning |
|---|---|---|
| `LS_OFF` | `0` | Not running: reported by the other lanes for a lane whose messages are not fresh |
| `LS_BOOT` | `1` | Booting: an observer's state (simulator status); the flight software never sets it |
| `LS_PBIT` | `2` | Power-up BIT running |
| `LS_OPERATE` | `3` | Operating; may engage |
| `LS_FAILED` | `4` | A self-detected fault is latched; outputs disengaged until an FCC reset |
| `LS_HALTED` | `5` | Processor halted: an observer's state (simulator status); the flight software never sets it |
| `LS_COUNT` | `6` | Number of members (not a value) |

**`fcs_health_t`**: Health summary.

| Member | Value | Meaning |
|---|---|---|
| `HEALTH_OK` | `0` | No fault active |
| `HEALTH_DEGRADED` | `1` | At least one fault active |
| `HEALTH_FAILED` | `2` | Power-up BIT failed or the lane is FAILED |

**`fcs_bit_status_t`**: Built-in test status.

| Member | Value | Meaning |
|---|---|---|
| `BIT_IDLE` | `0` | Not run |
| `BIT_RUNNING` | `1` | In progress |
| `BIT_PASS` | `2` | Passed |
| `BIT_FAIL` | `3` | Failed |

**`fcs_sensor_group_t`**: Sensor groups voted across lanes.

| Member | Value | Meaning |
|---|---|---|
| `SG_IMU` | `0` | Body rates p, q, r and specific forces ax, ay, az |
| `SG_AHRS` | `1` | Roll, pitch and heading |
| `SG_AIR` | `2` | Indicated airspeed, pressure altitude and its rate |
| `SG_RADALT` | `3` | Radar altitude |
| `SG_GNSS` | `4` | Position (north, east, altitude) and velocity (north, east, down) |
| `SG_INCEPT` | `5` | Pilot inceptors: cyclic, collective lever, pedals |
| `SG_NR` | `6` | Rotor speed |
| `SG_ENG1` | `7` | Engine 1 N1, TOT, torque and oil pressure |
| `SG_ENG2` | `8` | Engine 2 N1, TOT, torque and oil pressure |
| `SG_LVDT` | `9` | Servo position feedback |
| `SG_MAG` | `10` |  |
| `SG_COUNT` | `11` | Number of members (not a value) |

**`fcs_input_t`**: Cross-lane inputs outside the sensor groups: values, cockpit selections and discretes.

| Member | Value | Meaning |
|---|---|---|
| `IN_HYD1` | `0` | Hydraulic system 1 pressure |
| `IN_HYD2` | `1` | Hydraulic system 2 pressure |
| `IN_BUS` | `2` | Electrical bus voltage |
| `IN_SEL_HDG` | `3` | Selected heading |
| `IN_SEL_ALT` | `4` | Selected altitude |
| `IN_SEL_SPD` | `5` | Selected speed |
| `IN_SEL_WPN` | `6` | Waypoint north |
| `IN_SEL_WPE` | `7` | Waypoint east |
| `IN_WOW` | `8` | Weight on wheels |
| `IN_MAINT_SW` | `9` | Maintenance switch |
| `IN_DIRECT_SW` | `10` | Direct-law switch |
| `IN_ENG_SW1` | `11` | Engine 1 control switch |
| `IN_ENG_SW2` | `12` | Engine 2 control switch |
| `IN_BUTTONS` | `13` | Cockpit button word |
| `IN_RBRK_SW` | `14` | Rotor brake lever |
| `IN_COUNT` | `15` | Number of members (not a value) |

**`fcs_cas_level_t`**: Crew-alerting levels.

| Member | Value | Meaning |
|---|---|---|
| `CAS_NONE` | `0` | No alert |
| `CAS_ADVISORY` | `1` | Advisory (cyan): no master lamp |
| `CAS_CAUTION` | `2` | Caution (amber): MASTER CAUTION |
| `CAS_WARNING` | `3` | Warning (red): MASTER WARNING and aural alert |

**`fcs_cas_t`**: Crew-alerting messages. Text and level are in fcs_cas_table().

| Member | Value | Meaning |
|---|---|---|
| `CAS_ENG1_FAIL` | `0` | Warning "ENG 1 FAIL" (from k_cas in fcs_lane.c) |
| `CAS_ENG2_FAIL` | `1` | Warning "ENG 2 FAIL" (from k_cas in fcs_lane.c) |
| `CAS_ROTOR_LOW` | `2` | Warning "ROTOR LOW" (from k_cas in fcs_lane.c) |
| `CAS_ROTOR_HIGH` | `3` | Warning "ROTOR HIGH" (from k_cas in fcs_lane.c) |
| `CAS_FCS_DIRECT` | `4` | Warning "FCS DIRECT" (from k_cas in fcs_lane.c) |
| `CAS_DUAL_ENG_OUT` | `5` | Warning "DUAL ENG OUT" (from k_cas in fcs_lane.c) |
| `CAS_FCS_DEGRADED` | `6` | Caution "FCS DEGRADED" (from k_cas in fcs_lane.c) |
| `CAS_LANE_A` | `7` | Caution "FCC LANE A" (from k_cas in fcs_lane.c) |
| `CAS_LANE_B` | `8` | Caution "FCC LANE B" (from k_cas in fcs_lane.c) |
| `CAS_LANE_C` | `9` | Caution "FCC LANE C" (from k_cas in fcs_lane.c) |
| `CAS_HYD1` | `10` | Caution "HYD 1 PRESS" (from k_cas in fcs_lane.c) |
| `CAS_HYD2` | `11` | Caution "HYD 2 PRESS" (from k_cas in fcs_lane.c) |
| `CAS_OEI` | `12` | Caution "OEI" (from k_cas in fcs_lane.c) |
| `CAS_ENG1_OVERTEMP` | `13` | Caution "ENG 1 TOT HIGH" (from k_cas in fcs_lane.c) |
| `CAS_ENG2_OVERTEMP` | `14` | Caution "ENG 2 TOT HIGH" (from k_cas in fcs_lane.c) |
| `CAS_ENG1_OVERTQ` | `15` | Caution "ENG 1 OVERTORQUE" (from k_cas in fcs_lane.c) |
| `CAS_ENG2_OVERTQ` | `16` | Caution "ENG 2 OVERTORQUE" (from k_cas in fcs_lane.c) |
| `CAS_ACT_FAIL` | `17` | Caution "ACTUATOR" (from k_cas in fcs_lane.c) |
| `CAS_AHRS_FAIL` | `18` | Caution "AHRS FAIL" (from k_cas in fcs_lane.c) |
| `CAS_IMU_FAIL` | `19` | Caution "IMU FAIL" (from k_cas in fcs_lane.c) |
| `CAS_ENG1_START_ABORT` | `20` | Caution "ENG 1 START ABORT" (from k_cas in fcs_lane.c) |
| `CAS_ENG2_START_ABORT` | `21` | Caution "ENG 2 START ABORT" (from k_cas in fcs_lane.c) |
| `CAS_POWER` | `22` | Caution "FCC POWER" (from k_cas in fcs_lane.c) |
| `CAS_GNSS_FAIL` | `23` | Advisory "GNSS FAIL" (from k_cas in fcs_lane.c) |
| `CAS_RADALT_FAIL` | `24` | Advisory "RADALT FAIL" (from k_cas in fcs_lane.c) |
| `CAS_AIR_FAIL` | `25` | Advisory "AIR DATA FAIL" (from k_cas in fcs_lane.c) |
| `CAS_SENSOR_DEGRADED` | `26` | Advisory "SENSOR DEGRADED" (from k_cas in fcs_lane.c) |
| `CAS_MAINT_MODE` | `27` | Advisory "MAINT MODE" (from k_cas in fcs_lane.c) |
| `CAS_IBIT` | `28` | Advisory "IBIT IN PROGRESS" (from k_cas in fcs_lane.c) |
| `CAS_ENG1_START` | `29` | Advisory "ENG 1 STARTING" (from k_cas in fcs_lane.c) |
| `CAS_ENG2_START` | `30` | Advisory "ENG 2 STARTING" (from k_cas in fcs_lane.c) |
| `CAS_AP_DISC` | `31` | Advisory "AP DISCONNECT" (from k_cas in fcs_lane.c) |
| `CAS_FCC_FAULT_LOGGED` | `32` | Advisory "FCC FAULT LOGGED" (from k_cas in fcs_lane.c) |
| `CAS_ENG1_RELIGHT` | `33` | Advisory "ENG 1 RELIGHT" (from k_cas in fcs_lane.c) |
| `CAS_ENG2_RELIGHT` | `34` | Advisory "ENG 2 RELIGHT" (from k_cas in fcs_lane.c) |
| `CAS_ENG1_OIL_PRESS` | `35` | Drive train, engine oil and fuel (fcs_drivetrain.c) |
| `CAS_ENG2_OIL_PRESS` | `36` | Warning "ENG 2 OIL PRESS" (from k_cas in fcs_lane.c) |
| `CAS_MGB_OIL_PRESS` | `37` | Warning "MGB OIL PRESS" (from k_cas in fcs_lane.c) |
| `CAS_MGB_OIL_TEMP` | `38` | Warning "MGB OIL TEMP" (from k_cas in fcs_lane.c) |
| `CAS_ENG1_OVSPD` | `39` | Warning "ENG 1 OVERSPEED" (from k_cas in fcs_lane.c) |
| `CAS_ENG2_OVSPD` | `40` | Warning "ENG 2 OVERSPEED" (from k_cas in fcs_lane.c) |
| `CAS_ENG1_OIL_TEMP` | `41` | Caution "ENG 1 OIL TEMP" (from k_cas in fcs_lane.c) |
| `CAS_ENG2_OIL_TEMP` | `42` | Caution "ENG 2 OIL TEMP" (from k_cas in fcs_lane.c) |
| `CAS_ENG1_CHIP` | `43` | Caution "ENG 1 CHIP" (from k_cas in fcs_lane.c) |
| `CAS_ENG2_CHIP` | `44` | Caution "ENG 2 CHIP" (from k_cas in fcs_lane.c) |
| `CAS_MGB_CHIP` | `45` | Caution "MGB CHIP" (from k_cas in fcs_lane.c) |
| `CAS_TGB_CHIP` | `46` | Caution "TGB CHIP" (from k_cas in fcs_lane.c) |
| `CAS_TGB_OIL_TEMP` | `47` | Caution "TGB OIL TEMP" (from k_cas in fcs_lane.c) |
| `CAS_FUEL_LOW` | `48` | Caution "FUEL LOW" (from k_cas in fcs_lane.c) |
| `CAS_FUEL1_PRESS` | `49` | Caution "FUEL 1 PRESS" (from k_cas in fcs_lane.c) |
| `CAS_FUEL2_PRESS` | `50` | Caution "FUEL 2 PRESS" (from k_cas in fcs_lane.c) |
| `CAS_FUEL1_FILTER` | `51` | Caution "FUEL 1 FILTER" (from k_cas in fcs_lane.c) |
| `CAS_FUEL2_FILTER` | `52` | Caution "FUEL 2 FILTER" (from k_cas in fcs_lane.c) |
| `CAS_FUEL1_PUMP` | `53` | Caution "FUEL 1 PUMP" (from k_cas in fcs_lane.c) |
| `CAS_FUEL2_PUMP` | `54` | Caution "FUEL 2 PUMP" (from k_cas in fcs_lane.c) |
| `CAS_XFER_PUMP` | `55` | Caution "XFER PUMP" (from k_cas in fcs_lane.c) |
| `CAS_FUEL_LEAK` | `56` | Caution "FUEL LEAK" (from k_cas in fcs_lane.c) |
| `CAS_VIBRATION` | `57` | Caution "VIBRATION" (from k_cas in fcs_lane.c) |
| `CAS_ACT_FWD_FAIL` | `58` | Warning "ACT FWD FAIL" (from k_cas in fcs_lane.c) |
| `CAS_ACT_LEFT_FAIL` | `59` | Warning "ACT LEFT FAIL" (from k_cas in fcs_lane.c) |
| `CAS_ACT_RIGHT_FAIL` | `60` | Warning "ACT RIGHT FAIL" (from k_cas in fcs_lane.c) |
| `CAS_ACT_TAIL_FAIL` | `61` | Warning "ACT TAIL FAIL" (from k_cas in fcs_lane.c) |
| `CAS_ACT_FWD_DEG` | `62` | by HAL_ACT_\* |
| `CAS_ACT_LEFT_DEG` | `63` | Caution "ACT LEFT DEGRADED" (from k_cas in fcs_lane.c) |
| `CAS_ACT_RIGHT_DEG` | `64` | Caution "ACT RIGHT DEGRADED" (from k_cas in fcs_lane.c) |
| `CAS_ACT_TAIL_DEG` | `65` | Caution "ACT TAIL DEGRADED" (from k_cas in fcs_lane.c) |
| `CAS_FMS_DISAGREE` | `66` | The lanes' flight-management states disagree (FLT_FMS_DISAGREE). |
| `CAS_OBSTACLE` | `67` | Closer to an obstacle than PLN_PROX_D (FLT_FMS_PROXIMITY). |
| `CAS_FMS_NO_PATH` | `68` | No path round the obstacles for the loaded route. |
| `CAS_FCS_GND_SPEED` | `69` | Forward-flight mode selected without air data (FLT_LAW_GND_SPEED). |
| `CAS_GEN1_DISCON` | `70` | Electrical power system (fcs_elec.c) |
| `CAS_GEN2_DISCON` | `71` | Caution "GEN 2 DISCON" (from k_cas in fcs_lane.c) |
| `CAS_BUS1_OFF` | `72` | Caution "DC BUS 1 OFF" (from k_cas in fcs_lane.c) |
| `CAS_BUS2_OFF` | `73` | Caution "DC BUS 2 OFF" (from k_cas in fcs_lane.c) |
| `CAS_ESS_OFF` | `74` | Caution "ESS BUS OFF" (from k_cas in fcs_lane.c) |
| `CAS_BATT_ONLY` | `75` | Warning "BATT ONLY" (from k_cas in fcs_lane.c) |
| `CAS_BATT_LOW` | `76` | Warning "BATT LOW" (from k_cas in fcs_lane.c) |
| `CAS_BATT_DISCON` | `77` | Caution "BATT DISCON" (from k_cas in fcs_lane.c) |
| `CAS_BATT_DISCH` | `78` | Caution "BATT DISCH" (from k_cas in fcs_lane.c) |
| `CAS_BUS_TIE_OPEN` | `79` | Advisory "BUS TIE OPEN" (from k_cas in fcs_lane.c) |
| `CAS_BELOW_MSA` | `80` | In a mission, below the minimum safe altitude of the leg (FLT_FMS_BELOW_MSA). |
| `CAS_TAIL_ROTOR` | `81` | Tail rotor drive failure (FLT_TR_DRIVE_FAIL, FLT_TR_SPEED_LOW). |
| `CAS_HOVER_UNAVAIL` | `82` | Tail rotor drive failed in flight: no hover modes. |
| `CAS_AUTOROT_LAND` | `83` | Engines at idle by the flight computers: automatic autorotative landing. |
| `CAS_BACKUP_FCS` | `84` | The backup control unit flies the aircraft (FLT_BACKUP_ACTIVE). |
| `CAS_BACKUP_FAIL` | `85` | The backup control unit is not heard: no backup (FLT_BACKUP_UNAVAIL). |
| `CAS_DEST_FUEL` | `86` | Fuel predicted at the destination below the final reserve (FLT_FMS_FUEL_DEST). |
| `CAS_OBST_AHEAD` | `87` | A sensed obstacle ahead, the FMS avoiding one or one left out of its map (FLT_VIS_AHEAD, latched). |
| `CAS_VISION_FAIL` | `88` | No valid sensed-obstacle report (FLT_VIS_FAIL). |
| `CAS_MON_TRIP` | `89` | A lane monitor has tripped: that lane is cut off (FLT_MON_TRIP). |
| `CAS_MON_FAIL` | `90` | A lane monitor is not able to check (FLT_MON_FAIL). |
| `CAS_FMS_GA_STRAIGHT` | `91` | No go-around racetrack clear: straight ahead to a safe altitude, then hover (FLT_FMS_GA_STRAIGHT). |
| `CAS_HGT_INVALID` | `92` | Height above ground declared invalid: no radar tracks (FLT_HGT_INVALID). |
| `CAS_LIDAR_FAIL` | `93` | No valid sensed-obstacle report with the lidar (FLT_VIS_LIDAR). |
| `CAS_ENG1_FUEL_REV` | `94` | Engine control units (docs/design/engine-control-units.md section 8.1) |
| `CAS_ENG2_FUEL_REV` | `95` | The fuel metering unit is on its reversion governor (FLT_ECU_FUEL_REV). |
| `CAS_ENG1_REV_FAIL` | `96` | Caution "ENG 1 REV FAIL" (from k_cas in fcs_lane.c) |
| `CAS_ENG2_REV_FAIL` | `97` | The pre-flight test of the reversion failed (FLT_ECU_REV_FAIL). |
| `CAS_ENG1_ECU` | `98` | Caution "ENG 1 ECU" (from k_cas in fcs_lane.c) |
| `CAS_ENG2_ECU` | `99` | A channel of the unit lost, or the unit hears no lane (FLT_ECU_CHANNEL, FLT_ECU_NO_LANE). |
| `CAS_ENG1_REV_UNTESTED` | `100` | Advisory "ENG 1 REV UNTESTED" (from k_cas in fcs_lane.c) |
| `CAS_ENG2_REV_UNTESTED` | `101` | FLY selected on the ground without a tested reversion (FLT_ECU_REV_UNTESTED). |
| `CAS_ROTOR_BRAKE` | `102` | Rotor brake applied with an engine on or the rotor fast (FLT_RBRK_\*). |
| `CAS_COUNT` | `103` | Number of members (not a value) |

**(unnamed `enum`)**: Lane-local conditioning detections (msg_fcs_status_t::cond_faults bits, in order).

| Member | Value | Meaning |
|---|---|---|
| `CF_IMU_STATUS` | `1` |  |
| `CF_IMU_TEMP` | `2 (0x2)` |  |
| `CF_IMU_STUCK` | `4 (0x4)` |  |
| `CF_IMU_SELFTEST` | `8 (0x8)` |  |
| `CF_PRESS_RANGE` | `16 (0x10)` |  |
| `CF_PITOT_HEAT` | `32 (0x20)` |  |
| `CF_TAT_HEAT` | `64 (0x40)` |  |
| `CF_TAT_RANGE` | `128 (0x80)` |  |
| `CF_MAG_RANGE` | `256 (0x100)` |  |
| `CF_MAG_STUCK` | `512 (0x200)` |  |
| `CF_FILTER` | `1024 (0x400)` |  |
| `CF_NOTCH_SCHED` | `2048 (0x800)` |  |
| `CF_INCEPT_SPIKE` | `4096 (0x1000)` |  |

**(unnamed `enum`)**: Navigation and cross-lane detections (msg_fcs_status_t::nav_faults bits, in order).

| Member | Value | Meaning |
|---|---|---|
| `NF_AIRSPEED` | `1` |  |
| `NF_BARO_ALT` | `2 (0x2)` |  |
| `NF_BARO_VS` | `4 (0x4)` |  |
| `NF_HDG` | `8 (0x8)` |  |
| `NF_GNSS_REJECT` | `16 (0x10)` |  |
| `NF_RESET` | `32 (0x20)` |  |
| `NF_BTN_STUCK` | `64 (0x40)` |  |
| `NF_LAW_GS` | `128 (0x80)` | Forward-flight mode selected without air data (ground speed less the last wind). |
| `NF_HGT_NOREF` | `256 (0x100)` | Height above ground declared invalid: no radar tracks, no height without the radar. |
| `NF_HGT_LOW` | `512 (0x200)` | Height above ground declared invalid: no radar tracks, the height without the radar below FNP_RA_OOR_MIN. |

**(unnamed `enum`)**: Detail of FLT_HGT_INVALID: why the height above ground is declared invalid.

| Member | Value | Meaning |
|---|---|---|
| `HGT_WHY_NOREF` | `1` | No height without the radar (no flight plan, no ground learned). |
| `HGT_WHY_LOW` | `2` | The height without the radar is below FNP_RA_OOR_MIN. |

**(unnamed `enum`)**: Tail rotor drive monitor and response (ccdl_cmd_msg_t::tail, msg_fcs_status_t::tail, msg_tlm_fcs_t::tail bits, in order).

| Member | Value | Meaning |
|---|---|---|
| `TLB_EV_SPD` | `1` | This lane: tail gearbox speed below the rotor speed (P1). |
| `TLB_EV_YAW` | `2 (0x2)` | This lane: the yaw does not answer the tail rotor command. |
| `TLB_DET` | `4 (0x4)` | This lane detects the drive failure. |
| `TLB_FAIL` | `8 (0x8)` | Drive failure latched (voted across the lanes). |
| `TLB_IDLE` | `16 (0x10)` | Engines commanded to idle: automatic autorotative landing. |
| `TLB_NO_HOVER` | `32 (0x20)` | Airborne with the failure: HOVER, AUTO T/O and AUTO LAND to a hover not available. |
| `TLB_SPD_ONLY` | `64 (0x40)` | Speed evidence not confirmed by the yaw response (sensor suspected). |

**(unnamed `enum`)**: Raw-sensor flags of a lane sensor message (ccdl_sensor_msg_t::raw_ok).

| Member | Value | Meaning |
|---|---|---|
| `RAW_TAT_OK` | `1 (0x1)` |  |

**(unnamed `enum`)**: CCDL channels.

| Member | Value | Meaning |
|---|---|---|
| `CCDL_CH_SENSORS` | `0` | Channel 0: sensor message, sent by the input process |
| `CCDL_CH_COMMANDS` | `1` | Channel 1: command message, sent by the control-law process |
| `CCDL_CH_VISION` | `2` |  |
| `CCDL_CHANNELS` | `3` |  |

**(unnamed `enum`)**: Axis indices of fcs_claw_out_t::axis.

| Member | Value | Meaning |
|---|---|---|
| `AXIS_COLL` | `0` | Collective, 0..1 |
| `AXIS_LON` | `1` | Longitudinal cyclic, -1..1 (nose-down positive) |
| `AXIS_LAT` | `2` | Lateral cyclic, -1..1 (right positive) |
| `AXIS_PED` | `3` | Pedal (tail rotor), -1..1 (right positive) |
| `AXIS_COUNT` | `4` | Number of members (not a value) |

**(unnamed `enum`)**: Integrator indices of fcs_claw_out_t::integ and ccdl_cmd_msg_t::integ.

| Member | Value | Meaning |
|---|---|---|
| `INT_PITCH` | `0` | Pitch integrator |
| `INT_ROLL` | `1` | Roll integrator |
| `INT_YAW` | `2` | Yaw integrator |
| `INT_HEAVE` | `3` | Heave (collective) integrator |
| `INT_COUNT` | `4` | Number of members (not a value) |

**(unnamed `enum`)**: Autopilot selections (ccdl_sensor_msg_t::sel, fcs_voted_t::sel, msg_tlm_fcs_t::sel).

| Member | Value | Meaning |
|---|---|---|
| `SEL_HDG` | `0` | Selected heading, rad. |
| `SEL_ALT` | `1` | Selected altitude, m. |
| `SEL_SPD` | `2` | Selected speed, m/s. |
| `SEL_COUNT` | `3` | Number of members (not a value) |

**(unnamed `enum`)**: Guidance states carried in the command message for equalisation (ccdl_cmd_msg_t::guid).

| Member | Value | Meaning |
|---|---|---|
| `GEQ_VX_INT` | `0` | Forward velocity-loop integrator. |
| `GEQ_VY_INT` | `1` | Lateral velocity-loop integrator. |
| `GEQ_VX_CMD` | `2` | Forward velocity command. |
| `GEQ_VY_CMD` | `3` | Lateral velocity command. |
| `GEQ_ALT_REF` | `4` | Altitude reference. |
| `GEQ_PSI_REF` | `5` | Heading reference (an angle). |
| `GEQ_SPD_REF` | `6` | Forward speed reference. |
| `GEQ_RA_GROUND` | `7` | Navigation: ground elevation under the aircraft, m (slow state). |
| `GEQ_BARO_BIAS` | `8` | Navigation: barometric bias, m (slow state). |
| `GEQ_WIND_N` | `9` | Navigation: wind toward north, m/s (slow state). |
| `GEQ_WIND_E` | `10` | Navigation: wind toward east, m/s (slow state). |
| `GEQ_COUNT` | `11` | Number of members (not a value) |

**(unnamed `enum`)**: Tactile cue values carried in the command message for the vote (ccdl_cmd_msg_t::cue).

| Member | Value | Meaning |
|---|---|---|
| `CUE_V_STOP` | `0` | Collective soft-stop lever position. |
| `CUE_V_DETENT` | `1` | Collective detent lever position (negative: none). |
| `CUE_V_SHAKER` | `2` | Shaker level. |
| `CUE_V_COUNT` | `3` | Number of members (not a value) |

**`fcs_settle_id_t`**: Voted switches taken only when steady (fcs_vote.c settle, docs/design/robustness.md).

| Member | Value | Meaning |
|---|---|---|
| `SET_WOW` | `0` | Weight on wheels. |
| `SET_MAINT` | `1` | Maintenance switch. |
| `SET_DIRECT` | `2` | DIRECT LAW switch. |
| `SET_ENG1` | `3` | Engine 1 switch. |
| `SET_ENG2` | `4` | Engine 2 switch. |
| `SET_RBRK` | `5` | Rotor brake lever. |
| `SET_COUNT` | `6` | Number of members (not a value) |

**`fcs_arl_stage_t`**: Stage of the automatic autorotative landing (fcs_arl_t::stage).

| Member | Value | Meaning |
|---|---|---|
| `ARL_OFF` | `0` | Not in autorotation (or not in NORMAL law). |
| `ARL_GLIDE` | `1` | Glide at the glide airspeed, the collective governing rotor speed. |
| `ARL_FLARE` | `2` | Flare: nose up to lose ground speed and rate of descent. |
| `ARL_LEVEL` | `3` | Landing attitude, the cushion profile to touchdown. |
| `ARL_STAGE_COUNT` | `4` | Number of members (not a value) |

**`fcs_agl_src_t`**: Source of the height above ground.

| Member | Value | Meaning |
|---|---|---|
| `AGL_NONE` | `0` | No estimate: radar out of range, no flight plan, nothing learned. |
| `AGL_RADAR` | `1` | Radar altimeter. |
| `AGL_PLAN` | `2` | Altitude minus the flight-plan aerodrome elevation. |
| `AGL_HELD` | `3` | Altitude minus the last ground elevation learned from the radar. |
| `AGL_INVALID` | `4` | Declared invalid (LLR-FCS-NAV-351): no radar tracks and the height without the radar does not confirm the radars out of range. |
| `AGL_SRC_COUNT` | `5` | Number of members (not a value) |

**(unnamed `enum`)**: An engine control unit as partition P1 sees it (msg_eng_status_t::ecu bits, in order).

| Member | Value | Meaning |
|---|---|---|
| `EUB_HEARD` | `1` | A channel of the unit sends a valid status. |
| `EUB_FUEL_REV` | `2 (0x2)` | The fuel metering unit is on its reversion governor. |
| `EUB_REV_FAIL` | `4 (0x4)` | The pre-flight test of the reversion failed (on the ground). |
| `EUB_CHANNEL` | `8 (0x8)` | A channel of the unit is not healthy or not heard. |
| `EUB_NO_LANE` | `16 (0x10)` | The channel in control hears no lane. |
| `EUB_UNTESTED` | `32 (0x20)` | FLY selected on the ground and no test passed since the unit's power-up. |
| `EUB_TEST` | `64 (0x40)` | The reversion test runs and its hold-off is in use. |

#### `apps/fcs/include/fcs_vis.h`

**`fcs_vis_flt_t`**: Faults of the vision use (bit f of fcs_vis_faults_t::active).

| Member | Value | Meaning |
|---|---|---|
| `FVS_FLT_FAIL` | `0` | VISION FAIL (latched): no valid voted report of a new picture for FVS_FAIL_MS once one was seen or the unit has talked (a frame on the link, accepted or refused, or a voted report) for FVS_START_MS. detail: status bits of the last voted report. |
| `FVS_FLT_LINK` | `1` | This lane's link silent for FVS_LINK_MS once heard (ends FVS_HOLD_MS after it is not). |
| `FVS_FLT_REPORT` | `2` | A report on this lane's link refused. detail: fcs_vis_refuse_t. |
| `FVS_FLT_VOTE` | `3` | The lanes disagree on the report or on the kept obstacles for FVS_VOTE_MS (ends FVS_HOLD_MS after they agree). detail: lane bits. |
| `FVS_FLT_IMPLAUSIBLE` | `4` | A sensed obstacle refused as implausible. detail: its identity. |
| `FVS_FLT_AHEAD` | `5` | OBSTACLE AHEAD (latched): a kept obstacle ahead, the flight management avoiding one, or one left out of the map. detail: kept obstacle. |
| `FVS_FLT_FULL` | `6` | A kept obstacle did not fit in the obstacle map: the flight management holds. detail: obstacles left out. |
| `FVS_FLT_LIDAR` | `7` | LIDAR FAIL (latched): no valid voted report of a new picture with the lidar bit for FVS_FAIL_MS once one was seen or the unit has talked for FVS_START_MS. detail: status bits of the last voted report. |
| `FVS_FLT_NOREP` | `8` | No report voted for FVS_FAIL_MS once the unit has talked (latched as VISION FAIL is): it is silent or every report is refused. LIDAR FAIL is not shown with it. detail: reason of the refusal held on this lane's link (fcs_vis_refuse_t), 0 when silent. |
| `FVS_FLT_RESTART` | `9` | The unit started again: this lane's link took up a new sequence of message counters (held FVS_HOLD_MS). detail: how many since the lane started (saturates). |
| `FVS_FLT_COUNT` | `10` | Number of members (not a value) |

**`fcs_vis_refuse_t`**: Why a report was refused (detail of FVS_FLT_REPORT): the vis_icd_result_t codes 1 to 10, then these.

| Member | Value | Meaning |
|---|---|---|
| `FVS_REF_COUNTER` | `VIS_ICD_E_CONF + 1` | The message counter did not advance. |
| `FVS_REF_AGE` | `0` | Its pictures were older than FVS_AGE_MAX_MS. |
| `FVS_REF_BIG` | `1` | Longer than a report. |
| `FVS_REF_FRAME` | `2` | Refused by the HAL before the lane saw it (the link's frame check, address, length): only as the detail of FVS_FLT_NOREP. |

**(unnamed `enum`)**: Telemetry: the summary and one kept obstacle per frame, in turn.

| Member | Value | Meaning |
|---|---|---|
| `FVS_TLM_SEEN` | `1` | A valid voted report has been seen (the unit is fitted). |
| `FVS_TLM_FAIL` | `2 (0x2)` | VISION FAIL. |
| `FVS_TLM_AHEAD` | `4 (0x4)` | OBSTACLE AHEAD. |
| `FVS_TLM_VALID` | `8 (0x8)` | The last voted report was valid. |
| `FVS_TLM_CAMS` | `16 (0x10)` | The last voted report had both camera bits and the alignment bit: the cameras are available. |
| `FVS_TLM_LIDAR` | `32 (0x20)` | It had the lidar bit: the lidar is available. |
| `FVS_TLM_LFAIL` | `64 (0x40)` | LIDAR FAIL as the crew is told: not while no report is voted (FVS_FLT_NOREP). |

#### `apps/vision/include/vis_app.h`

**(unnamed `enum`)**: Partitions.

| Member | Value | Meaning |
|---|---|---|
| `VIS_PART_SENSE` | `0` | P0: pictures to obstacles. |
| `VIS_PART_REPORT` | `1` | P1: the report to the lanes. |
| `VIS_PART_COUNT` | `2` | Number of members (not a value) |

**(unnamed `enum`)**: Schedule-table entries, in release order.

| Member | Value | Meaning |
|---|---|---|
| `VIS_PROC_INPUT` | `0` | Navigation history, pictures, checks, port. |
| `VIS_PROC_STEP_FIRST` | `1` | First of the VIS_STEPS step processes. |
| `VIS_PROC_REPORT` | `9` | The report to the lanes. |
| `VIS_PROC_COUNT` | `10` | Number of members (not a value) |

**(unnamed `enum`)**: Ports.

| Member | Value | Meaning |
|---|---|---|
| `VIS_PORT_SENSE` | `0` | Sampling, SENSE to REPORT: vis_msg_sense_t. |
| `VIS_PORT_COUNT` | `1` | Number of members (not a value) |

**(unnamed `enum`)**: Bits of vis_msg_sense_t::used.

| Member | Value | Meaning |
|---|---|---|
| `VIS_USED_CAMS` | `1` | The cameras' sightings. |
| `VIS_USED_LIDAR` | `2 (0x2)` | The lidar's. |

**`vis_nav_why_t`**: Why the navigation could not be used (vis_sense_t::nav_why, the detail of VIS_FLT_NAV_DISAGREE).

| Member | Value | Meaning |
|---|---|---|
| `VIS_NAV_GOOD` | `0` | Usable. |
| `VIS_NAV_NONE` | `1` | No source has attitude, position and height. |
| `VIS_NAV_ATT` | `2` | The two sources' roll or pitch differ by more than VIS_NAV_ATT_TOL_RAD. |
| `VIS_NAV_HDG` | `3` | Their headings differ by more than VIS_NAV_HDG_TOL_RAD. |
| `VIS_NAV_POS` | `4` | Their positions are more than VIS_NAV_POS_TOL_M apart. |
| `VIS_NAV_HGT` | `5` | Their heights differ by more than the tolerance (VIS_NAV_HGT_TOL_M, VIS_NAV_HGT_TOL_REL). |
| `VIS_NAV_OLD` | `6` | No reading brackets the exposure (it is older than the history or after the newest reading). |

#### `apps/vision/include/vis_faults.h`

**`vis_fault_t`**: Fault codes recorded in the fault log.

| Member | Value | Meaning |
|---|---|---|
| `VIS_FLT_NONE` | `0` | No fault. |
| `VIS_FLT_CALIB` | `1` | Camera calibration not read or not accepted. Detail: 0: the left camera's calibration memory failed its check; 1: the right one's; 2: the calibrations were read but do not give a rectification (vis_rect_init). |
| `VIS_FLT_CAM_LOST` | `2` | Camera sends no picture. Detail: Camera: 0 left, 1 right. |
| `VIS_FLT_CAM_FROZEN` | `3` | Camera picture frozen. Detail: Camera: 0 left, 1 right. |
| `VIS_FLT_CAM_FLAT` | `4` | Camera picture without contrast. Detail: Camera: 0 left, 1 right. |
| `VIS_FLT_CAM_PAIR` | `5` | Pictures of the two cameras are not of one exposure. Detail: Frame counter of the right picture less that of the left one. |
| `VIS_FLT_ALIGN` | `6` | Camera pair out of alignment. Detail: Patches matched best in another row \* 256 + patches tested. |
| `VIS_FLT_NAV_SOURCE` | `7` | Navigation source without attitude, position or height. Detail: Source: 0 installation 1, 1 installation 2. |
| `VIS_FLT_NAV_DISAGREE` | `8` | Navigation sources disagree. Detail: vis_nav_why_t: 2 roll or pitch, 3 heading, 4 position, 5 height. |
| `VIS_FLT_NAV_LOST` | `9` | No navigation for a picture's exposure. Detail: vis_nav_why_t: 1 no source usable, 2 to 5 the sources disagree, 6 no reading brackets the exposure. |
| `VIS_FLT_PORT` | `10` | Partition port service failed. Detail: azos_status_t of the service. |
| `VIS_FLT_PACE` | `11` | Obstacle list not recent. Detail: Age of the obstacle list, ms (saturated at 65535; 65535 also when there is none). |
| `VIS_FLT_LINK` | `12` | Link to a lane did not take the report. Detail: Lane: 0 A, 1 B, 2 C. |
| `VIS_FLT_ENCODE` | `13` | Report could not be serialised. Detail: Obstacle count of the report. |
| `VIS_FLT_LID_CALIB` | `14` | Lidar calibration not read or not accepted. Detail: 0: the lidar's calibration memory failed its check; 1: the record was read but does not fit the scan (vis_lid_init). |
| `VIS_FLT_LID_LOST` | `15` | No scan from the obstacle lidar. Detail: 1 when a scan had come since the start, 0 when none ever came. |
| `VIS_FLT_LID_FROZEN` | `16` | Obstacle lidar scan frozen. Detail: Beams with an echo in the frozen scan. |
| `VIS_FLT_LID_BLOOM` | `17` | Obstacle lidar receiver saturated (bloomed). Detail: Beams with a saturated echo, percent of the beams with an echo. |
| `VIS_FLT_LID_BLIND` | `18` | Obstacle lidar window obscured. Detail: Beams whose first echo is the window, percent of the scan. |
| `VIS_FLT_LID_BIT` | `19` | Obstacle lidar built-in test failed. Detail: The lidar's BIT code. |
| `VIS_FLT_LID_REACH` | `20` | Obstacle lidar reach short (weather). Detail: Reach of the reference wire, m. |

#### `apps/vision/include/vis_lidar.h`

**(unnamed `enum`)**: Bits of a beam's class (vis_lidar_t::cls).

| Member | Value | Meaning |
|---|---|---|
| `VIS_LC_ECHO` | `1` | The beam has an echo. |
| `VIS_LC_GROUND` | `2 (0x2)` | Its last echo is ground. |
| `VIS_LC_LAST` | `4 (0x4)` | Its last echo is an obstacle echo. |
| `VIS_LC_FIRST` | `8 (0x8)` | Its first echo, nearer than the last, is an obstacle echo. |
| `VIS_LC_KEPT` | `16 (0x10)` | One of its obstacle echoes was kept (its neighbours agree). |

**(unnamed `enum`)**: Bits of a scan's own check (vis_lid_check).

| Member | Value | Meaning |
|---|---|---|
| `VIS_LCHK_FROZEN` | `1` | The same echoes as the scan before. |
| `VIS_LCHK_BLOOM` | `2 (0x2)` | Most echoes saturated: the receiver is dazzled. |
| `VIS_LCHK_BLIND` | `4 (0x4)` | Most beams see the window: it is obscured. |

#### `apps/vision/include/vis_map.h`

**(unnamed `enum`)**: Bits of a map cell's flags and of an obstacle's flags.

| Member | Value | Meaning |
|---|---|---|
| `VIS_F_HIT` | `1` | Cell: seen in the present picture. |
| `VIS_F_OPEN` | `2 (0x2)` | The top was not in the picture: it is at least the value given. |
| `VIS_F_NEW` | `4 (0x4)` | Obstacle: first reported with this picture. |

#### `apps/vision/include/vis_mon.h`

**(unnamed `enum`)**: Bits of a camera's picture check (vis_pipe_t::cam).

| Member | Value | Meaning |
|---|---|---|
| `VIS_CAM_FROZEN` | `1` | Same signature as the camera's last picture. |
| `VIS_CAM_FLAT` | `2 (0x2)` | Spread of the grey levels below VIS_FLAT_DN. |

#### `apps/vision/include/vis_pipe.h`

**`vis_stage_t`**: Stages of the work on a pair of pictures, in order.

| Member | Value | Meaning |
|---|---|---|
| `VIS_ST_IDLE` | `0` | No picture in work. |
| `VIS_ST_RECT` | `1` | Rectify both pictures. |
| `VIS_ST_PRE` | `2` | Prefilter the full-size pictures. |
| `VIS_ST_ALIGN` | `3` | Check that the rows of the two pictures agree. |
| `VIS_ST_PYR` | `4` | Half-size and quarter-size pictures and their prefilter. |
| `VIS_ST_MATCH` | `5` | Match, the coarsest size first. |
| `VIS_ST_CELLS` | `6` | Place the matched pixels and take the ground away. |
| `VIS_ST_LGND` | `7` | The lidar's ground and obstacle echoes, and the scan's own check. |
| `VIS_ST_PLACE` | `8` | Move the map's window to the aircraft. |
| `VIS_ST_SIGHT` | `9` | Add the cameras' sightings to the map. |
| `VIS_ST_LSIGHT` | `10` | Add the lidar's kept echoes to the map. |
| `VIS_ST_FADE` | `11` | Let unseen cells fade. |
| `VIS_ST_LABEL` | `12` | Join the confirmed cells. |
| `VIS_ST_GROUP` | `13` | Sum and measure the groups and take the obstacles out. |
| `VIS_ST_COUNT` | `14` | Number of stages. |

**(unnamed `enum`)**: Picture sizes the matcher works on: each half the one before.

| Member | Value | Meaning |
|---|---|---|
| `VIS_LV_FULL` | `0` | VIS_W x VIS_H: the far distances. |
| `VIS_LV_HALF` | `1` | VIS_HW x VIS_HH: the middle distances. |
| `VIS_LV_QUARTER` | `2` | VIS_QW x VIS_QH: the near distances. |

**(unnamed `enum`)**: Steps of the stage that makes the smaller pictures.

| Member | Value | Meaning |
|---|---|---|
| `VIS_PYR_CLEAR` | `0` | Clear the disparity picture. |
| `VIS_PYR_HALF` | `1` | Half-size pictures. |
| `VIS_PYR_HPRE` | `2` | Their prefilter. |
| `VIS_PYR_QUARTER` | `3` | Quarter-size pictures. |
| `VIS_PYR_QPRE` | `4` | Their prefilter. |

**`vis_outcome_t`**: How the work on the last picture ended.

| Member | Value | Meaning |
|---|---|---|
| `VIS_OUT_NONE` | `0` | No picture finished yet. |
| `VIS_OUT_MAPPED` | `1` | Its sightings went into the map and the obstacles were taken out. |
| `VIS_OUT_CAMERA` | `2` | Stopped after the picture check: a picture frozen or without contrast. |
| `VIS_OUT_ALIGN` | `3` | Stopped after the alignment check: the pair does not fit its calibration. |
| `VIS_OUT_NOFIX` | `4` | Stopped after matching: where the aircraft was is not known. |
| `VIS_OUT_PLACE` | `5` | Stopped: the map's window could not be placed (being emptied, or a jump). |
| `VIS_OUT_LIDAR` | `6` | Stopped: no camera pair was used and the scan's echoes could not be. |

#### `apps/vision/include/vis_rect.h`

**(unnamed `enum`)**: Axis indices of a vector and of a matrix.

| Member | Value | Meaning |
|---|---|---|
| `VIS_AX_X` | `0` | x. |
| `VIS_AX_Y` | `1` | y. |
| `VIS_AX_Z` | `2` | z. |

#### `hal/include/hal.h`

**(unnamed `enum`)**: Actuator indices.

| Member | Value | Meaning |
|---|---|---|
| `HAL_ACT_FWD` | `0` | Swashplate forward servo. |
| `HAL_ACT_LEFT` | `1` | Swashplate left servo. |
| `HAL_ACT_RIGHT` | `2` | Swashplate right servo. |
| `HAL_ACT_TAIL` | `3` | Tail-rotor pitch servo. |

**(unnamed `enum`)**: Fuel tank indices of hal_fuel_t::qty. Supply tank 1 feeds engine 1, supply tank 2 engine 2.

| Member | Value | Meaning |
|---|---|---|
| `HAL_TANK_MAIN` | `0` | Main tank: transfer pumps feed the supply tanks from it. |
| `HAL_TANK_SUPPLY1` | `1` | Supply tank of engine 1. |
| `HAL_TANK_SUPPLY2` | `2` | Supply tank of engine 2. |

**(unnamed `enum`)**: Engine control switch positions.

| Member | Value | Meaning |
|---|---|---|
| `HAL_ENG_SW_OFF` | `0` | Engine off. |
| `HAL_ENG_SW_IDLE` | `1` | Start and run at ground idle. |
| `HAL_ENG_SW_FLY` | `2` | Governed flight. |

**(unnamed `enum`)**: Cockpit pushbuttons, latched until read: each the next bit up from the one before.

| Member | Value | Meaning |
|---|---|---|
| `HAL_BTN_AP_ALT` | `1` | Altitude hold. |
| `HAL_BTN_AP_HDG` | `2 (0x2)` | Heading select. |
| `HAL_BTN_AP_SPD` | `4 (0x4)` | Speed select. |
| `HAL_BTN_AP_NAV` | `8 (0x8)` | Waypoint navigation. |
| `HAL_BTN_HOVER` | `16 (0x10)` | Hover hold. |
| `HAL_BTN_AUTO_TO` | `32 (0x20)` | Automatic take-off. |
| `HAL_BTN_AUTO_LAND` | `64 (0x40)` | Automatic landing. |
| `HAL_BTN_AP_OFF` | `128 (0x80)` | Cancel autopilot modes. |
| `HAL_BTN_FCC_RESET` | `256 (0x100)` | Re-engage lanes after a fault. |
| `HAL_BTN_IBIT` | `512 (0x200)` | Start initiated built-in test. |
| `HAL_BTN_MW_ACK` | `1024 (0x400)` | MASTER WARNING lamp pressed: acknowledge warnings. |
| `HAL_BTN_MC_ACK` | `2048 (0x800)` | MASTER CAUTION lamp pressed: acknowledge cautions. |
| `HAL_BTN_FMS` | `4096 (0x1000)` | Flight management: engage or disengage the FMS mode. |

**(unnamed `enum`)**: Flight-management waypoint types.

| Member | Value | Meaning |
|---|---|---|
| `HAL_WPT_FLYBY` | `0` | Turn onto the next leg before the waypoint (turn anticipation). |
| `HAL_WPT_FLYOVER` | `1` | Overfly the waypoint, then turn onto the next leg. |
| `HAL_WPT_HOVER` | `2` | Stop and hover over the waypoint, then go on. |
| `HAL_WPT_LAND` | `3` | Landing point: approach, hover above it and land (last waypoint). |
| `HAL_WPT_COUNT` | `4` | Number of waypoint types. |

**(unnamed `enum`)**: Obstacle shapes (hal_obst_t::kind).

| Member | Value | Meaning |
|---|---|---|
| `HAL_OBST_BOX` | `0` | Box: a vertical prism on a rectangle (a wall is a thin box). |
| `HAL_OBST_CYLINDER` | `1` | Vertical cylinder of radius half_len. |
| `HAL_OBST_KIND_COUNT` | `2` | Number of shapes. |

**`hal_status_t`**: Status of a HAL service.

| Member | Value | Meaning |
|---|---|---|
| `HAL_OK` | `0` | Data valid / request done. |
| `HAL_E_INVALID` | `1` | Device reports invalid data or is not present. |
| `HAL_E_PARAM` | `2` | Bad argument. |
| `HAL_E_HW` | `3` | Hardware failure. |
| `HAL_E_NCD` | `4` | The device works but has no measurement: no computed data (a radar altimeter out of track, above its range). |

**(unnamed `enum`)**: IMU status word bits (hal_imu_t.status): each the next bit up from the one before.

| Member | Value | Meaning |
|---|---|---|
| `HAL_IMU_ST_GYRO_SAT` | `1` | A gyro is outside its input range. |
| `HAL_IMU_ST_ACC_SAT` | `2 (0x2)` | An accelerometer is outside its input range. |
| `HAL_IMU_ST_TEMP` | `4 (0x4)` | Sensor temperature outside the operating range. |
| `HAL_IMU_ST_BIT_FAIL` | `8 (0x8)` | Internal continuous BIT failed. |

**(unnamed `enum`)**: IMU self-test result (hal_imu_t.self_test).

| Member | Value | Meaning |
|---|---|---|
| `HAL_IMU_ST_NOT_RUN` | `0` |  |
| `HAL_IMU_ST_PASS` | `1` |  |
| `HAL_IMU_ST_FAIL` | `2` |  |

**(unnamed `enum`)**: MCE channel states (hal_mce_status_t::state).

| Member | Value | Meaning |
|---|---|---|
| `HAL_MCE_ST_TEST` | `0` | Power-up or reset self-test running; power stage off. |
| `HAL_MCE_ST_STANDBY` | `1` | Healthy, power stage off (engage discrete open or not requested). |
| `HAL_MCE_ST_ENGAGED` | `2` | Closing the position loop on the actuator. |
| `HAL_MCE_ST_FAILED` | `3` | A latched fault: power stage isolated until a reset. |

**(unnamed `enum`)**: Bit numbers of the MCE built-in-test word, in the order of the monitor table (docs/design/actuators-mce.md section 4).

| Member | Value | Meaning |
|---|---|---|
| `HAL_MCE_BITNO_CMD_TIMEOUT` | `0` | HAL_MCE_BIT_CMD_TIMEOUT. |
| `HAL_MCE_BITNO_CMD_INVALID` | `1` | HAL_MCE_BIT_CMD_INVALID. |
| `HAL_MCE_BITNO_LVDT` | `2` | HAL_MCE_BIT_LVDT. |
| `HAL_MCE_BITNO_COIL_OPEN` | `3` | HAL_MCE_BIT_COIL_OPEN. |
| `HAL_MCE_BITNO_COIL_SHORT` | `4` | HAL_MCE_BIT_COIL_SHORT. |
| `HAL_MCE_BITNO_PWR_STAGE` | `5` | HAL_MCE_BIT_PWR_STAGE. |
| `HAL_MCE_BITNO_ISENSE` | `6` | HAL_MCE_BIT_ISENSE. |
| `HAL_MCE_BITNO_OVERTEMP` | `7` | HAL_MCE_BIT_OVERTEMP. |
| `HAL_MCE_BITNO_TEMP_WARN` | `8` | HAL_MCE_BIT_TEMP_WARN. |
| `HAL_MCE_BITNO_UNDERVOLT` | `9` | HAL_MCE_BIT_UNDERVOLT. |
| `HAL_MCE_BITNO_JAM` | `10` | HAL_MCE_BIT_JAM. |
| `HAL_MCE_BITNO_SEC_SLIDE` | `11` | HAL_MCE_BIT_SEC_SLIDE. |
| `HAL_MCE_BITNO_PBIT` | `12` | HAL_MCE_BIT_PBIT. |

**(unnamed `enum`)**: Buses reported by the aircraft's electrical power monitor (hal_elec_t::bus_volts).

| Member | Value | Meaning |
|---|---|---|
| `HAL_ELEC_BUS1` | `0` | DC BUS 1 (generator 1). |
| `HAL_ELEC_BUS2` | `1` | DC BUS 2 (generator 2). |
| `HAL_ELEC_ESS` | `2` | Essential bus. |
| `HAL_ELEC_BUS_COUNT` | `3` | Number of buses reported. |

**(unnamed `enum`)**: Electrical power status bits (hal_elec_t::status): each the next bit up from the one before, in the order of the electrical status message (docs/icd/avionics-buses.md).

| Member | Value | Meaning |
|---|---|---|
| `HAL_ELEC_ST_GEN1` | `1` | Generator 1 on line. |
| `HAL_ELEC_ST_GEN2` | `2 (0x2)` | Generator 2 on line. |
| `HAL_ELEC_ST_BAT` | `4 (0x4)` | Battery connected to the battery bus. |
| `HAL_ELEC_ST_TIE1` | `8 (0x8)` | Bus tie 1 closed (DC BUS 1 to the battery bus). |
| `HAL_ELEC_ST_TIE2` | `16 (0x10)` | Bus tie 2 closed (DC BUS 2 to the battery bus). |
| `HAL_ELEC_ST_SHED1` | `32 (0x20)` | Shed bus 1 connected. |
| `HAL_ELEC_ST_SHED2` | `64 (0x40)` | Shed bus 2 connected. |
| `HAL_ELEC_ST_EPU` | `128 (0x80)` | External power connected. |
| `HAL_ELEC_ST_TRIP` | `256 (0x100)` | A contactor is held open by its protection. |

**(unnamed `enum`)**: Conditions that drive the inceptor shaker (hal_inceptor_cue_t::shaker_src bits).

| Member | Value | Meaning |
|---|---|---|
| `HAL_CUE_SRC_BANK` | `1 (0x1)` | Bank angle at the envelope limit. |
| `HAL_CUE_SRC_PITCH` | `2 (0x2)` | Pitch attitude at the envelope limit. |
| `HAL_CUE_SRC_SPEED` | `4 (0x4)` | Airspeed at the never-exceed speed. |
| `HAL_CUE_SRC_NR_LOW` | `8 (0x8)` | Rotor speed low. |
| `HAL_CUE_SRC_VRS` | `16 (0x10)` | Vortex-ring state risk. |
| `HAL_CUE_SRC_OBST` | `32 (0x20)` | Obstacle proximity. |

**(unnamed `enum`)**: Engine limit that places the collective soft stop (hal_inceptor_cue_t::stop_src).

| Member | Value | Meaning |
|---|---|---|
| `HAL_CUE_STOP_NONE` | `0` | No soft stop (no engine delivers power, or on the ground). |
| `HAL_CUE_STOP_TORQUE` | `1` | Torque limit. |
| `HAL_CUE_STOP_TOT` | `2` | Turbine outlet temperature limit. |
| `HAL_CUE_STOP_N1` | `3` | Gas-generator speed limit. |

#### `hal/include/hal_vis_report.h`

**(unnamed `enum`)**: Status bits of hal_vis_report_t::status: each the next bit up from the one before.

| Member | Value | Meaning |
|---|---|---|
| `HAL_VIS_ST_CAM_L` | `1` | Left camera healthy: pictures coming, not frozen, with contrast. |
| `HAL_VIS_ST_CAM_R` | `2 (0x2)` | Right camera healthy. |
| `HAL_VIS_ST_ALIGN` | `4 (0x4)` | The pictures fit the calibration (rows of the two pictures agree). |
| `HAL_VIS_ST_NAV` | `8 (0x8)` | Attitude, position and height known and the two sources agree. |
| `HAL_VIS_ST_PACE` | `16 (0x10)` | Pictures processed at the camera rate: the list is recent. |
| `HAL_VIS_ST_VALID` | `32 (0x20)` | NAV and PACE, and either both cameras and ALIGN or LIDAR: the obstacle list may be used. |
| `HAL_VIS_ST_MORE` | `64 (0x40)` | More obstacles were found than the report holds (the nearest are sent). |
| `HAL_VIS_ST_LIDAR` | `128 (0x80)` | Obstacle lidar healthy, its scans used, and it sees far enough (version 2). |

**(unnamed `enum`)**: Flag bits of hal_vis_obst_t::flags: each the next bit up from the one before.

| Member | Value | Meaning |
|---|---|---|
| `HAL_VIS_OF_OPEN` | `1` | The top was not seen (above the picture): it is at least the value given. |
| `HAL_VIS_OF_NEW` | `2 (0x2)` | First reported with this picture. |

#### `hal/include/hal_vision.h`

**(unnamed `enum`)**: Cameras of the pair (index of the frame and calibration services).

| Member | Value | Meaning |
|---|---|---|
| `HAL_VIS_LEFT` | `0` | Left camera: the reference picture. |
| `HAL_VIS_RIGHT` | `1` | Right camera. |

**(unnamed `enum`)**: Navigation sources (index of the navigation service): sensor installations 1 and 2.

| Member | Value | Meaning |
|---|---|---|
| `HAL_VIS_NAV_1` | `0` | AHRS 1, GNSS 1 and radar altimeter 1. |
| `HAL_VIS_NAV_2` | `1` | AHRS 2, GNSS 2 and radar altimeter 2. |

**(unnamed `enum`)**: Validity bits of hal_vis_nav_t::valid: each the next bit up from the one before.

| Member | Value | Meaning |
|---|---|---|
| `HAL_VIS_NAV_ATT` | `1` | Attitude and heading valid. |
| `HAL_VIS_NAV_POS` | `2 (0x2)` | Position, altitude and velocity valid. |
| `HAL_VIS_NAV_HGT` | `4 (0x4)` | Radio height valid. |

#### `kernel/include/azos/azos.h`

**`azos_cbit_id_t`**: Continuous built-in tests (CBIT), run by AZOS in slack time.

| Member | Value | Meaning |
|---|---|---|
| `AZOS_CBIT_RAM` | `0` | Transparent March C- test of the AZOS instance and the regions. |
| `AZOS_CBIT_CODE` | `1` | CRC-32 of the code image against the reference taken at boot. |
| `AZOS_CBIT_CONFIG` | `2` | CRC-32 of the configuration tables against initialisation. |
| `AZOS_CBIT_CPU` | `3` | Known-answer tests of the integer unit, FPU and registers. |
| `AZOS_CBIT_TIMER` | `4` | Tick time against the port's reference clock. |
| `AZOS_CBIT_WDG` | `5` | Watchdog service interval and the watchdog's own view. |
| `AZOS_CBIT_STACK` | `6` | Stack high-water marks against budgets; instance guard words. |
| `AZOS_CBIT_TRAP` | `7` | Unexpected processor traps counted by the port. |
| `AZOS_CBIT_COUNT` | `8` | Number of CBIT tests. |

**`azos_cbit_verdict_t`**: Verdict of a CBIT test.

| Member | Value | Meaning |
|---|---|---|
| `AZOS_CBIT_NOT_RUN` | `0` | No complete check yet. |
| `AZOS_CBIT_PASS` | `1` | Last complete check passed. |
| `AZOS_CBIT_FAIL` | `2` | Last complete check failed. |
| `AZOS_CBIT_UNAVAILABLE` | `3` | Not selected, or the port lacks what the test needs. |

**`azos_status_t`**: Return status of AZOS services.

| Member | Value | Meaning |
|---|---|---|
| `AZOS_OK` | `0` | Success. |
| `AZOS_E_PARAM` | `1` | Invalid argument. |
| `AZOS_E_CONFIG` | `2` | Invalid configuration. |
| `AZOS_E_STATE` | `3` | Service not allowed in the current state. |
| `AZOS_E_ACCESS` | `4` | Caller's partition may not use this object. |
| `AZOS_E_FULL` | `5` | Queue full; message discarded. |
| `AZOS_E_EMPTY` | `6` | No message available. |
| `AZOS_E_SIZE` | `7` | Message larger than the port allows. |
| `AZOS_E_STALE` | `8` | Sampling message older than its refresh period. |
| `AZOS_E_CRC` | `9` | Stored data failed its CRC check. |

**`azos_state_t`**: Kernel state.

| Member | Value | Meaning |
|---|---|---|
| `AZOS_STATE_UNINIT` | `0` | Not initialised. |
| `AZOS_STATE_READY` | `1` | Configuration validated, not started. |
| `AZOS_STATE_RUNNING` | `2` | Dispatching. |
| `AZOS_STATE_HALTED` | `3` | Stopped after a module-level reset request. |

**`azos_part_mode_t`**: Partition operating mode.

| Member | Value | Meaning |
|---|---|---|
| `AZOS_PART_IDLE` | `0` | Stopped; processes are not released. |
| `AZOS_PART_COLD_START` | `1` | Initialising after power-up. |
| `AZOS_PART_WARM_START` | `2` | Initialising after a restart. |
| `AZOS_PART_NORMAL` | `3` | Processes released by the schedule. |

**`azos_start_t`**: Kind of partition start passed to the partition initialisation hook.

| Member | Value | Meaning |
|---|---|---|
| `AZOS_START_COLD` | `0` | First start after power-up. |
| `AZOS_START_WARM` | `1` | Restart by the health monitor or the application. |

**`azos_error_t`**: Error classes handled by the health monitor.

| Member | Value | Meaning |
|---|---|---|
| `AZOS_ERR_BUDGET` | `0` | Process exceeded its execution budget. |
| `AZOS_ERR_FRAME_OVERRUN` | `1` | Tick arrived before the previous tick's work finished. |
| `AZOS_ERR_ACCESS` | `2` | Partition used a port it does not own. |
| `AZOS_ERR_PORT_OVERFLOW` | `3` | Queuing port full. |
| `AZOS_ERR_SEQUENCE` | `4` | Critical process missed a scheduled release. |
| `AZOS_ERR_APPLICATION` | `5` | Error reported by the application. |
| `AZOS_ERR_NUMERIC` | `6` | Numeric error reported by the application. |
| `AZOS_ERR_HARDWARE` | `7` | Hardware error reported by the port or HAL. |
| `AZOS_ERR_CONFIG_CRC` | `8` | Configuration tables changed after start. |
| `AZOS_ERR_MEMORY` | `9` | Partition accessed memory outside its rights. |
| `AZOS_ERR_STACK` | `10` | Process used more stack than its budget. |
| `AZOS_ERR_IMAGE` | `11` | Code image changed after its first background check. |
| `AZOS_ERR_COUNT` | `12` | Number of error classes. |

**`azos_action_t`**: Recovery actions of the health monitor.

| Member | Value | Meaning |
|---|---|---|
| `AZOS_ACT_IGNORE` | `0` | Count only. |
| `AZOS_ACT_LOG` | `1` | Count and record in the event log. |
| `AZOS_ACT_RESTART_PARTITION` | `2` | Log, then warm-start the partition. |
| `AZOS_ACT_STOP_PARTITION` | `3` | Log, then set the partition to IDLE. |
| `AZOS_ACT_RESET_MODULE` | `4` | Log, then request a module reset and halt. |

**`azos_port_kind_t`**: Kind of communication port.

| Member | Value | Meaning |
|---|---|---|
| `AZOS_PORT_SAMPLING` | `0` | Holds the latest message. |
| `AZOS_PORT_QUEUING` | `1` | First-in first-out queue of messages. |

#### `kernel/include/azos/azos_faults.h`

**`azos_severity_t`**: Fault severity.

| Member | Value | Meaning |
|---|---|---|
| `AZOS_SEV_INFO` | `0` | Information only. |
| `AZOS_SEV_ADVISORY` | `1` | Degradation without immediate effect. |
| `AZOS_SEV_CAUTION` | `2` | Degradation that needs attention. |
| `AZOS_SEV_WARNING` | `3` | Loss of a function or of protection. |
| `AZOS_SEV_FATAL` | `4` | Loss of the module. |
| `AZOS_SEV_COUNT` | `5` | Number of severities. |

**(unnamed `enum`)**: Kernel fault codes.

| Member | Value | Meaning |
|---|---|---|

#### `kernel/include/azos/azos_files.h`

**(unnamed `enum`)**: File identities.

| Member | Value | Meaning |
|---|---|---|

#### `sim/actuator.h`

**(unnamed `enum`)**: MCE channels of an actuator, one per lane; ACT_CH is their count.

| Member | Value | Meaning |
|---|---|---|
| `ACT_CH_A` | `0` |  |
| `ACT_CH_B` | `1` |  |
| `ACT_CH_C` | `2` |  |
| `ACT_CH` | `3` |  |

**`act_kind_t`**: Actuator technology.

| Member | Value | Meaning |
|---|---|---|
| `ACT_KIND_EHSA` | `0` |  |
| `ACT_KIND_EMA` | `1` |  |

**`mce_fault_id_t`**: Injectable failures of one MCE channel (the "fault mce" command).

| Member | Value | Meaning |
|---|---|---|
| `MCE_F_COIL_OPEN` | `0` | Coil (DDV) or winding set (EMA) open circuit. |
| `MCE_F_COIL_SHORT` | `1` | Short across the coil or winding terminals. |
| `MCE_F_STUCK_ON` | `2` | Power stage stuck on at full supply voltage (runaway drive). |
| `MCE_F_HALT` | `3` | MCE processor halted. |
| `MCE_F_BUS` | `4` | MCE lost its actuator bus (no commands in, no status out). |
| `MCE_F_LVDT` | `5` | One secondary winding of the ram LVDT open. |
| `MCE_F_ISENSE` | `6` | Bias on the control current sensor. |
| `MCE_F_OVERTEMP` | `7` | Power-stage cooling lost: electronics heat up. |
| `MCE_F_COUNT` | `8` | Number of members (not a value) |

#### `sim/advice.h`

**(unnamed `enum`)**: Kinds of limit of a live value.

| Member | Value | Meaning |
|---|---|---|
| `ADVICE_LIMIT_NONE` | `0` |  |
| `ADVICE_LIMIT_MIN` | `1` |  |
| `ADVICE_LIMIT_MAX` | `2` |  |

#### `sim/app_host.h`

**`app_page_t`**: Pages `ui open` knows (APP_PAGE_COUNT).

| Member | Value | Meaning |
|---|---|---|
| `APP_PAGE_LAUNCHER` | `0` |  |
| `APP_PAGE_TELEMETRY` | `1` |  |
| `APP_PAGE_GROUNDSTATION` | `2` |  |
| `APP_PAGE_MISSION` | `3` |  |
| `APP_PAGE_SCENARIOS` | `4` |  |

**`app_world_t`**: Worlds the IG may be started with (APP_WORLDS).

| Member | Value | Meaning |
|---|---|---|
| `APP_WORLD_CESIUM` | `0` |  |
| `APP_WORLD_GOOGLE` | `1` |  |
| `APP_WORLD_FLAT` | `2` |  |

#### `sim/aural.h`

**`aural_kind_t`**: Kinds of alert (wire values of the IG Aural component state).

| Member | Value | Meaning |
|---|---|---|
| `AURAL_NONE` | `0` |  |
| `AURAL_WARNING` | `1` |  |
| `AURAL_CAUTION` | `2` |  |

#### `sim/bcu_host.h`

**`bcu_host_fault_t`**: Injected failures of the unit.

| Member | Value | Meaning |
|---|---|---|
| `BCUF_NONE` | `0` |  |
| `BCUF_HALT` | `1` | Its processor halts: no command frame any more. |
| `BCUF_GYRO` | `2` | Its gyro unit reports a failure (status word). |
| `BCUF_INCEPT` | `3` | Its inceptor converter stops (no new conversion). |
| `BCUF_ERRONEOUS` | `4` | It sends engaged command frames with every servo hard over, whatever its software computes. |
| `BCUF_COUNT` | `5` | Number of members (not a value) |

#### `sim/camera.h`

**(unnamed `enum`)**: The two cameras.

| Member | Value | Meaning |
|---|---|---|
| `CAM_LEFT` | `0` |  |
| `CAM_RIGHT` | `1` |  |
| `CAM_EYES` | `2` |  |

**`cam_fault_t`**: Injected camera failures (`cam fault`).

| Member | Value | Meaning |
|---|---|---|
| `CAM_FAULT_NONE` | `0` | Healthy. |
| `CAM_FAULT_FAIL` | `1` | No picture: the camera sends nothing (its valid flag is false). |
| `CAM_FAULT_FREEZE` | `2` | The last picture is sent again and again, the frame counter running. |
| `CAM_FAULT_BLIND` | `3` | Flooded with stray light (fouled or dazzled lens): almost no contrast. |
| `CAM_FAULT_SHIFT` | `4` | Knocked out of alignment by CAM_SHIFT_DEG: the calibration no longer fits. |
| `CAM_FAULT_COUNT` | `5` | Number of members (not a value) |

**(unnamed `enum`)**: Rows of rays the renderer holds: the row above the one in work, that row, the row below.

| Member | Value | Meaning |
|---|---|---|
| `CAM_RAY_UP` | `0` |  |
| `CAM_RAY_MID` | `1` |  |
| `CAM_RAY_DOWN` | `2` |  |
| `CAM_RAY_ROWS` | `3` |  |

**(unnamed `enum`)**: What a pixel shows (truth map of the renderer).

| Member | Value | Meaning |
|---|---|---|
| `CAM_ID_SKY` | `0` | Sky or cloud. |
| `CAM_ID_GROUND` | `1` | Terrain. |
| `CAM_ID_OBST` | `2` | CAM_ID_OBST + i: obstacle i of the latched scene. |

#### `sim/cigi.h`

**`cigi_status_t`**: Result of an encoder or decoder call. Each failure has its own code and text.

| Member | Value | Meaning |
|---|---|---|
| `CIGI_OK` | `0` | Done. |
| `CIGI_END` | `1` | No more packets in the message. |
| `CIGI_E_SHORT` | `2` | The message ends inside a packet header or inside a packet. |
| `CIGI_E_SIZE` | `3` | A packet's size field is wrong for its identifier (or below 2). |
| `CIGI_E_FIRST` | `4` | The first packet is neither IG Control nor Start of Frame. |
| `CIGI_E_VERSION` | `5` | The major version is not 3. |
| `CIGI_E_MAGIC` | `6` | The byte-swap magic number is neither 8000h nor 0080h. |
| `CIGI_E_OVERFLOW` | `7` | The encoder's buffer has no room for the packet. |

#### `sim/drivetrain.h`

**(unnamed `enum`)**: Per-lane calibration errors of the drive-train sensors (sigma units).

| Member | Value | Meaning |
|---|---|---|
| `DT_BIAS_FF` | `0` |  |
| `DT_BIAS_QTY` | `1` |  |
| `DT_BIAS_N` | `2` |  |

#### `sim/ecu_host.h`

**`ecu_host_fault_t`**: Injected failures of a channel.

| Member | Value | Meaning |
|---|---|---|
| `ECUF_NONE` | `0` |  |
| `ECUF_HALT` | `1` | Its processor halts: its watchdog drops its outputs. |
| `ECUF_N1` | `2` | Its N1 input reports a wire break. |
| `ECUF_N2` | `3` | Its N2 input reports a wire break. |
| `ECUF_LEVER` | `4` | Its collective lever input reports a wire break. |
| `ECUF_XCH` | `5` | Its cross-channel link is cut (both ways). |
| `ECUF_XENG` | `6` | Its cross-engine link is cut (both ways). |
| `ECUF_BUS` | `7` | Its engine bus transceivers are dead: it hears no lane and no lane hears it. |
| `ECUF_SWITCH` | `8` | Both contacts of its engine switch input read closed. |
| `ECUF_COIL` | `9` | Its coil is open: no current flows. |
| `ECUF_RX` | `10` | Its engine bus receivers are dead: it hears no lane, the lanes still hear it. |
| `ECUF_COUNT` | `11` | Number of members (not a value) |

**`fmu_fault_t`**: Injected failures of a fuel metering unit.

| Member | Value | Meaning |
|---|---|---|
| `FMUF_NONE` | `0` |  |
| `FMUF_STUCK` | `1` | Its transfer valve is stuck in the normal position: no reversion, the metering valve falls to its null. |
| `FMUF_HELD` | `2` | Its transfer valve stays on the reversion governor once it has gone there. |
| `FMUF_LINE` | `3` | The line of its position switch is open: no report to the units, the lanes or the lamp. |
| `FMUF_COUNT` | `4` | Number of members (not a value) |

**(unnamed `enum`)**: Engine limits watched while a unit governs (FLY or OEI): torque, N1, TOT.

| Member | Value | Meaning |
|---|---|---|
| `ECUX_TQ` | `0` |  |
| `ECUX_N1` | `1` |  |
| `ECUX_TOT` | `2` |  |
| `ECUX_N` | `3` |  |

#### `sim/elec.h`

**`elec_bus_t`**: Buses (nodes of the network).

| Member | Value | Meaning |
|---|---|---|
| `EL_BUS_1` | `0` |  |
| `EL_BUS_2` | `1` |  |
| `EL_BUS_BATT` | `2` |  |
| `EL_BUS_ESS` | `3` |  |
| `EL_BUS_COUNT` | `4` | Number of members (not a value) |

**(unnamed `enum`)**: Generators.

| Member | Value | Meaning |
|---|---|---|
| `EL_GEN_1` | `0` |  |
| `EL_GEN_2` | `1` |  |
| `EL_GENS` | `2` |  |

**(unnamed `enum`)**: Essential bus feeders: from DC BUS 1, from DC BUS 2 and from the battery bus (EBC).

| Member | Value | Meaning |
|---|---|---|
| `EL_FEED_1` | `0` |  |
| `EL_FEED_2` | `1` |  |
| `EL_FEED_BATT` | `2` |  |
| `EL_FEEDS` | `3` |  |

**`elec_contactor_t`**: Contactors.

| Member | Value | Meaning |
|---|---|---|
| `EL_K_GC1` | `0` | Generator 1 contactor: GEN 1 to DC BUS 1. |
| `EL_K_GC2` | `1` | Generator 2 contactor: GEN 2 to DC BUS 2. |
| `EL_K_BTC1` | `2` | Bus tie contactor 1: DC BUS 1 to BATT BUS. |
| `EL_K_BTC2` | `3` | Bus tie contactor 2: DC BUS 2 to BATT BUS. |
| `EL_K_BC` | `4` | Battery contactor: battery to BATT BUS. |
| `EL_K_EF1` | `5` | Essential bus feeder from DC BUS 1 (diode). |
| `EL_K_EF2` | `6` | Essential bus feeder from DC BUS 2 (diode). |
| `EL_K_EBC` | `7` | Essential bus contactor: BATT BUS to ESS BUS (diode). |
| `EL_K_SBC1` | `8` | Shed bus contactor 1: DC BUS 1 to SHED BUS 1. |
| `EL_K_SBC2` | `9` | Shed bus contactor 2: DC BUS 2 to SHED BUS 2. |
| `EL_K_EPU` | `10` | External power contactor: EPU to BATT BUS. |
| `EL_K_COUNT` | `11` | Number of members (not a value) |

**`elec_consumer_t`**: Consumers. The first HAL_LANES are the flight computer lanes, in lane order.

| Member | Value | Meaning |
|---|---|---|
| `EL_C_LANE_A` | `0` | Lane A: computer, sensor set A, MCE channel A of each actuator. |
| `EL_C_LANE_B` | `1` | Lane B. |
| `EL_C_LANE_C` | `2` | Lane C. |
| `EL_C_BCU` | `3` | Backup control unit with its gyros and inceptor sensors. |
| `EL_C_PFD` | `4` | Primary flight display. |
| `EL_C_ND` | `5` | Navigation display. |
| `EL_C_ENG` | `6` | Engine and vehicle display. |
| `EL_C_CAS` | `7` | Caution and advisory display. |
| `EL_C_STBY` | `8` | Standby instrument. |
| `EL_C_ESS` | `9` | Other essential loads. |
| `EL_C_MAIN1` | `10` | Other loads of DC BUS 1. |
| `EL_C_MAIN2` | `11` | Other loads of DC BUS 2. |
| `EL_C_SHED1` | `12` | Shed bus 1 loads. |
| `EL_C_SHED2` | `13` | Shed bus 2 loads. |
| `EL_C_COUNT` | `14` | Number of members (not a value) |

**`elec_src_mode_t`**: How a source is working in the present solution of the network.

| Member | Value | Meaning |
|---|---|---|
| `EL_SRC_OFF` | `0` | Not conducting (reverse biased, or charge not accepted). |
| `EL_SRC_VOLT` | `1` | Voltage source behind its resistance. |
| `EL_SRC_LIMIT` | `2` | At its current limit. |

#### `sim/heli.h`

**(unnamed `enum`)**: Indices of the model's 3-vectors and 3x3 matrices: x, y, z of the body axes or north, east, down. AX_N is the number of axes; AX_H the number of horizontal axes (x and y).

| Member | Value | Meaning |
|---|---|---|
| `AX_X` | `0` |  |
| `AX_Y` | `1` |  |
| `AX_Z` | `2` |  |
| `AX_N` | `3` |  |
| `AX_H` | `2` |  |

**(unnamed `enum`)**: Servo indices of the act arrays, in the order of the HAL (HAL_ACT_\*).

| Member | Value | Meaning |
|---|---|---|
| `HELI_ACT_FWD` | `0` |  |
| `HELI_ACT_LEFT` | `1` |  |
| `HELI_ACT_RIGHT` | `2` |  |
| `HELI_ACT_TAIL` | `3` |  |

**`heli_act_fault_t`**: Servo failure codes: world_t act_fault, set by `fault act &lt;act> jam\|slow` (sim/commands.c) and copied to heli_in_t act_fault every step, read by this model and sim/actuator.c. The one list of these codes; world.h includes this header.

| Member | Value | Meaning |
|---|---|---|
| `HELI_ACTF_NONE` | `0` | No failure. |
| `HELI_ACTF_JAM` | `1` | The ram seizes where it is. |
| `HELI_ACTF_SLOW` | `2` | The ram rate is limited (HELI_ACT_SLOW_RATE, EHSA_SLOW_RATE, EMA_SLOW_RATE). |

**`heli_reset_t`**: Reset conditions.

| Member | Value | Meaning |
|---|---|---|
| `HELI_RESET_GROUND` | `0` | On the ground, engines off |
| `HELI_RESET_HOVER` | `1` | Trimmed hover at 30 m |
| `HELI_RESET_CRUISE` | `2` | Trimmed cruise at 300 m and 40 m/s |

#### `sim/ig_host.h`

**`ig_view_mode_t`**: Camera views of the IG (wire values 0..4, View Mode component state).

| Member | Value | Meaning |
|---|---|---|
| `IG_VIEW_COCKPIT` | `0` |  |
| `IG_VIEW_CHASE` | `1` |  |
| `IG_VIEW_ORBIT` | `2` |  |
| `IG_VIEW_TOWER` | `3` |  |
| `IG_VIEW_FREE` | `4` |  |
| `IG_VIEW_COUNT` | `5` | Number of members (not a value) |

**`ig_light_t`**: Aircraft lights.

| Member | Value | Meaning |
|---|---|---|
| `IG_LIGHT_NAV` | `0` |  |
| `IG_LIGHT_STROBE` | `1` |  |
| `IG_LIGHT_LANDING` | `2` |  |
| `IG_LIGHT_SEARCH` | `3` |  |
| `IG_LIGHT_COUNT` | `4` | Number of members (not a value) |

**`ig_light_mode_t`**: Light switch: automatic, forced on or forced off.

| Member | Value | Meaning |
|---|---|---|
| `IG_LIGHT_AUTO` | `0` |  |
| `IG_LIGHT_ON` | `1` |  |
| `IG_LIGHT_OFF` | `2` |  |

**`ig_sys_state_t`**: Simulation state sent to the IG (wire values 0..2, System State component state).

| Member | Value | Meaning |
|---|---|---|
| `IG_SYS_RUNNING` | `0` |  |
| `IG_SYS_PAUSED` | `1` |  |
| `IG_SYS_CRASHED` | `2` |  |

**`ig_fail_t`**: Failure kinds, each reported with its own text and throttled on its own.

| Member | Value | Meaning |
|---|---|---|
| `IG_FAIL_BAD_MSG` | `0` |  |
| `IG_FAIL_NOT_SOF` | `1` |  |
| `IG_FAIL_BAD_PACKET` | `2` |  |
| `IG_FAIL_UNKNOWN_HOT` | `3` |  |
| `IG_FAIL_REFUSED` | `4` |  |
| `IG_FAIL_TOO_BIG` | `5` |  |
| `IG_FAIL_RECV` | `6` |  |
| `IG_FAIL_FOREIGN` | `7` |  |
| `IG_FAIL_SEND` | `8` |  |
| `IG_FAIL_OVERFLOW` | `9` |  |
| `IG_FAIL_COUNT` | `10` | Number of members (not a value) |

**`ig_req_t`**: Requests of the IG (IG request in the IG state event, docs/icd/cigi-ig.md). From IG_REQ_ENG_UP on: the pilot aids of the IG's menu (engine switches, autopilot, help and advice on the overlay).

| Member | Value | Meaning |
|---|---|---|
| `IG_REQ_NONE` | `0` |  |
| `IG_REQ_OPEN_TELEMETRY` | `1` |  |
| `IG_REQ_OPEN_GROUNDSTATION` | `2` |  |
| `IG_REQ_OPEN_MISSION` | `3` |  |
| `IG_REQ_OPEN_LAUNCHER` | `4` |  |
| `IG_REQ_ACK` | `5` |  |
| `IG_REQ_QUIT` | `6` |  |
| `IG_REQ_FLY_HERE` | `7` |  |
| `IG_REQ_FLY_START` | `8` |  |
| `IG_REQ_ENG_UP` | `9` |  |
| `IG_REQ_ENG_DOWN` | `10` |  |
| `IG_REQ_AP_HOVER` | `11` |  |
| `IG_REQ_AP_ALT` | `12` |  |
| `IG_REQ_AP_HDG` | `13` |  |
| `IG_REQ_AP_SPD` | `14` |  |
| `IG_REQ_AUTO_TO` | `15` |  |
| `IG_REQ_AUTO_LAND` | `16` |  |
| `IG_REQ_AP_OFF` | `17` |  |
| `IG_REQ_MISSION` | `18` |  |
| `IG_REQ_HELP` | `19` |  |
| `IG_REQ_ADVICE_ON` | `20` |  |
| `IG_REQ_ADVICE_OFF` | `21` |  |
| `IG_REQ_COUNT` | `22` | Number of members (not a value) |

**`ig_hull_part_t`**: Parts of the hull, as the collision model names them (sim/obstacles.c).

| Member | Value | Meaning |
|---|---|---|
| `IG_HULL_FUSELAGE` | `0` |  |
| `IG_HULL_BOOM` | `1` |  |
| `IG_HULL_FIN` | `2` |  |
| `IG_HULL_SKID_LEFT` | `3` |  |
| `IG_HULL_SKID_RIGHT` | `4` |  |
| `IG_HULL_TAIL_ROTOR` | `5` |  |
| `IG_HULL_MAIN_ROTOR` | `6` |  |
| `IG_HULL_PARTS` | `7` |  |

**`ig_spot_result_t`**: Answers of the IG's start check (Event IG_EVENT_SPOT, result field).

| Member | Value | Meaning |
|---|---|---|
| `IG_SPOT_CHECKING` | `0` |  |
| `IG_SPOT_CLEAR` | `1` |  |
| `IG_SPOT_MOVE` | `2` |  |
| `IG_SPOT_NONE_FOUND` | `3` |  |
| `IG_SPOT_NOT_CHECKED` | `4` |  |
| `IG_SPOT_RESULTS` | `5` |  |

**`ig_spot_why_t`**: Why a start spot is not clear (start check answer, reason field).

| Member | Value | Meaning |
|---|---|---|
| `IG_SPOT_WHY_NONE` | `0` |  |
| `IG_SPOT_WHY_INSIDE` | `1` |  |
| `IG_SPOT_WHY_NEAR` | `2` |  |
| `IG_SPOT_WHY_UNEVEN` | `3` |  |
| `IG_SPOT_WHY_BELOW` | `4` |  |
| `IG_SPOT_WHYS` | `5` |  |

#### `sim/lidar.h`

**`lid_fault_t`**: Injected failures of the lidar.

| Member | Value | Meaning |
|---|---|---|
| `LID_FAULT_NONE` | `0` | Working. |
| `LID_FAULT_FAIL` | `1` | No scan delivered. |
| `LID_FAULT_FREEZE` | `2` | The last scan's echoes delivered again with new counters. |
| `LID_FAULT_BLOOM` | `3` | Every echo saturated and spread to the empty beams beside it. |
| `LID_FAULT_BLIND` | `4` | Window obscured: its echo first in every beam, a few beams see past it. |
| `LID_FAULT_BIT` | `5` | The lidar's own test reports a failure; its scans still come. |
| `LID_FAULT_COUNT` | `6` | Number of members (not a value) |

#### `sim/mon_host.h`

**`mon_host_fault_t`**: Injected failures of a monitor.

| Member | Value | Meaning |
|---|---|---|
| `MONF_NONE` | `0` |  |
| `MONF_HALT` | `1` | Its processor halts: no status frame, its watchdog disables the trip coil. |
| `MONF_FROZEN` | `2` | Its tap receivers repeat the last frame of each channel (a frozen read-back). |
| `MONF_GYRO` | `3` | The lane's gyro messages repeat (sequence number stuck) at its receiver. |
| `MONF_CLOCK` | `4` | Its frame clock runs fast against the oscillator. |
| `MONF_RELAY` | `5` | Its relay is welded closed: the trip coil cannot open it. |
| `MONF_COUNT` | `6` | Number of members (not a value) |

#### `sim/obstacles.h`

**`obs_shape_t`**: What the user drew (the editor and the saved sets keep it; the HAL list has boxes and cylinders).

| Member | Value | Meaning |
|---|---|---|
| `OBS_SHAPE_BLOCK` | `0` | Box. |
| `OBS_SHAPE_CYL` | `1` | Vertical cylinder. |
| `OBS_SHAPE_WALL` | `2` | Thin box between two points (also each wall of a channel). |
| `OBS_SHAPE_ROOF` | `3` | Roof of a channel. |
| `OBS_SHAPE_WIRE` | `4` | Wire (power line, cable) between two points: a box as thin as its diameter, hanging at its height (top) above the ground. |
| `OBS_SHAPE_COUNT` | `5` | Number of members (not a value) |

**`obs_check_kind_t`**: A scenario check (scenario files: `check no_collision [pending]`, `check landed &lt;m> [pending]`).

| Member | Value | Meaning |
|---|---|---|
| `OBS_CHECK_NO_COLLISION` | `0` |  |
| `OBS_CHECK_LANDED` | `1` |  |
| `OBS_CHECK_KIND_COUNT` | `2` | Number of members (not a value) |

**`obs_check_res_t`**: Result of a check.

| Member | Value | Meaning |
|---|---|---|
| `OBS_RES_WAIT` | `0` |  |
| `OBS_RES_PASS` | `1` |  |
| `OBS_RES_FAIL` | `2` |  |
| `OBS_RES_COUNT` | `3` | Number of members (not a value) |

#### `sim/pad.h`

**(unnamed `enum`)**: Buttons: W3C Gamepad standard-mapping indices (the same numbers as input.js PAD).

| Member | Value | Meaning |
|---|---|---|
| `PAD_BTN_CROSS` | `0` |  |
| `PAD_BTN_CIRCLE` | `1` |  |
| `PAD_BTN_SQUARE` | `2` |  |
| `PAD_BTN_TRIANGLE` | `3` |  |
| `PAD_BTN_L1` | `4` |  |
| `PAD_BTN_R1` | `5` |  |
| `PAD_BTN_L2` | `6` |  |
| `PAD_BTN_R2` | `7` |  |
| `PAD_BTN_SHARE` | `8` |  |
| `PAD_BTN_OPTIONS` | `9` |  |
| `PAD_BTN_L3` | `10` |  |
| `PAD_BTN_R3` | `11` |  |
| `PAD_BTN_UP` | `12` |  |
| `PAD_BTN_DOWN` | `13` |  |
| `PAD_BTN_LEFT` | `14` |  |
| `PAD_BTN_RIGHT` | `15` |  |
| `PAD_BTN_PS` | `16` |  |
| `PAD_BTN_TOUCHPAD` | `17` |  |
| `PAD_BTN_COUNT` | `18` | Number of members (not a value) |

**(unnamed `enum`)**: Axes in pad_raw_t::ax (Gamepad API order; triggers last).

| Member | Value | Meaning |
|---|---|---|
| `PAD_AX_LX` | `0` |  |
| `PAD_AX_LY` | `1` |  |
| `PAD_AX_RX` | `2` |  |
| `PAD_AX_RY` | `3` |  |
| `PAD_AX_STICKS` | `4` |  |
| `PAD_AX_L2` | `4` |  |
| `PAD_AX_R2` | `5` |  |
| `PAD_AX_COUNT` | `6` | Number of members (not a value) |

**(unnamed `enum`)**: Controller actions (one step).

| Member | Value | Meaning |
|---|---|---|
| `PAD_ACT_HOVER` | `0` | cross: btn hover. |
| `PAD_ACT_AP_OFF` | `1` | circle: btn ap_off. |
| `PAD_ACT_ACK` | `2` | square: btn mw_ack and mc_ack. |
| `PAD_ACT_CAMERA` | `3` | R1 tapped (released without looking): next camera (ground station and image generator). |
| `PAD_ACT_PAUSE` | `4` | OPTIONS: the image generator's menu (it pauses), or pause or resume. |
| `PAD_ACT_ENG_UP` | `5` | D-pad up: each engine switch one step up. |
| `PAD_ACT_ENG_DOWN` | `6` | D-pad down held on the ground: each engine switch one step down. |
| `PAD_ACT_GLANCE` | `7` | D-pad left: glance at the panel and back (ground station cockpit view). |
| `PAD_ACT_AP_NEXT` | `8` | D-pad right: the next autopilot mode ("ap next", sim/commands.c). |
| `PAD_ACT_BACKUP` | `9` | Create [View] held: close the guarded BACKUP FCS switch (the hold is the guard). |
| `PAD_ACT_VISCAM` | `10` | R3 (right stick click): show or hide the image generator's vision camera inset. |
| `PAD_ACT_RBRK` | `11` | L3 (left stick click) held: move the rotor brake lever. |
| `PAD_ACT_COUNT` | `12` | Number of members (not a value) |

**(unnamed `enum`)**: How the collective lever is flown.

| Member | Value | Meaning |
|---|---|---|
| `PAD_COLL_STICK` | `0` | Right stick Y = lever rate (input.js); triggers = pedals. |
| `PAD_COLL_R2` | `1` | R2 = lever position; right stick X = pedals. |
| `PAD_COLL_COUNT` | `2` | Number of members (not a value) |

**(unnamed `enum`)**: Menu keys of the image generator's menu, in the order of the counters sent to it.

| Member | Value | Meaning |
|---|---|---|
| `PAD_MENU_TOGGLE` | `0` | OPTIONS: open or close the menu. |
| `PAD_MENU_UP` | `1` | D-pad up. |
| `PAD_MENU_DOWN` | `2` | D-pad down. |
| `PAD_MENU_SELECT` | `3` | Cross. |
| `PAD_MENU_BACK` | `4` | Circle. |
| `PAD_MENU_LEFT` | `5` | D-pad left. |
| `PAD_MENU_RIGHT` | `6` | D-pad right. |
| `PAD_MENU_KEYS` | `7` |  |

**(unnamed `enum`)**: Feedback effects with their own switch (settings key in pad_fx_names).

| Member | Value | Meaning |
|---|---|---|
| `PAD_FX_SEAT` | `0` | Seat vibration: high-passed vertical and lateral acceleration. |
| `PAD_FX_ROTOR` | `1` | Rotor 1/rev and N/rev. |
| `PAD_FX_DRIVE` | `2` | Drive train (tail drive). |
| `PAD_FX_ETL` | `3` | Translational lift shudder. |
| `PAD_FX_VRS` | `4` | Vortex ring buffet. |
| `PAD_FX_STALL` | `5` | Retreating blade stall buffet. |
| `PAD_FX_TURB` | `6` | Turbulence and gusts. |
| `PAD_FX_ENGINE` | `7` | Engine start and rotor run-up. |
| `PAD_FX_GROUND` | `8` | Touchdown, hard landing, ground slide. |
| `PAD_FX_FAIL` | `9` | Failure patterns. |
| `PAD_FX_STOP` | `10` | Collective soft stop. |
| `PAD_FX_DETENT` | `11` | Collective detent. |
| `PAD_FX_SHAKER` | `12` | Cyclic and pedal shaker. |
| `PAD_FX_COUNT` | `13` | Number of members (not a value) |

**(unnamed `enum`)**: Output switches (settings keys in pad_out_names).

| Member | Value | Meaning |
|---|---|---|
| `PAD_OUT_TRIGGERS` | `0` |  |
| `PAD_OUT_LIGHTBAR` | `1` |  |
| `PAD_OUT_PLAYER` | `2` |  |
| `PAD_OUT_MUTE` | `3` |  |
| `PAD_OUT_COUNT` | `4` | Number of members (not a value) |

**(unnamed `enum`)**: Rumble patterns (pad_patterns).

| Member | Value | Meaning |
|---|---|---|
| `PAD_PAT_FLAMEOUT` | `0` |  |
| `PAD_PAT_TR_DRIVE` | `1` |  |
| `PAD_PAT_HYD` | `2` |  |
| `PAD_PAT_JAM` | `3` |  |
| `PAD_PAT_LIGHTOFF` | `4` |  |
| `PAD_PAT_HARD_LANDING` | `5` |  |
| `PAD_PAT_CRASH` | `6` |  |
| `PAD_PAT_TEST` | `7` |  |
| `PAD_PAT_COUNT` | `8` | Number of members (not a value) |

**(unnamed `enum`)**: Lightbar colours (pad_colours).

| Member | Value | Meaning |
|---|---|---|
| `PAD_COL_CALM` | `0` |  |
| `PAD_COL_CAUTION` | `1` |  |
| `PAD_COL_WARNING` | `2` |  |
| `PAD_COL_WARNING_DIM` | `3` |  |
| `PAD_COL_EXIT` | `4` |  |
| `PAD_COL_COUNT` | `5` | Number of members (not a value) |

**(unnamed `enum`)**: Backend events.

| Member | Value | Meaning |
|---|---|---|
| `PAD_EV_NONE` | `0` |  |
| `PAD_EV_ADDED` | `1` |  |
| `PAD_EV_REMOVED` | `2` |  |
| `PAD_EV_LOST` | `3` |  |

#### `sim/sensors.h`

**`nz_group_t`**: Sensor groups of the noise settings.

| Member | Value | Meaning |
|---|---|---|
| `NZ_IMU` | `0` |  |
| `NZ_AHRS` | `1` |  |
| `NZ_AIR` | `2` |  |
| `NZ_RADALT` | `3` |  |
| `NZ_GNSS` | `4` |  |
| `NZ_INCEPT` | `5` |  |
| `NZ_LVDT` | `6` |  |
| `NZ_NR` | `7` |  |
| `NZ_ENG` | `8` |  |
| `NZ_HYD` | `9` |  |
| `NZ_BTN` | `10` |  |
| `NZ_VIB` | `11` |  |
| `NZ_MAG` | `12` |  |
| `NZ_TAT` | `13` |  |
| `NZ_COUNT` | `14` | Number of members (not a value) |

**`nz_level_t`**: Noise levels.

| Member | Value | Meaning |
|---|---|---|
| `NZ_OFF` | `0` |  |
| `NZ_NOMINAL` | `1` |  |
| `NZ_HIGH` | `2` |  |
| `NZ_LEVELS` | `3` |  |

**`nz_cat_t`**: Error-term categories: each has its own multiplier at level "high".

| Member | Value | Meaning |
|---|---|---|
| `NZC_RANDOM` | `0` |  |
| `NZC_ENV` | `1` |  |
| `NZC_CAL` | `2` |  |
| `NZC_COUNT` | `3` | Number of members (not a value) |

**`pitot_fault_t`**: Raw-sensor failure modes injected with "fault pitot\|static\|tat\|mag\|imu_hw".

| Member | Value | Meaning |
|---|---|---|
| `PF_NONE` | `0` |  |
| `PF_BLOCKED` | `1` |  |
| `PF_BLOCKED_SEALED` | `2` |  |
| `PF_HEATER` | `3` |  |
| `PF_WATER` | `4` |  |
| `PF_COUNT` | `5` | Number of members (not a value) |

**`static_fault_t`**

| Member | Value | Meaning |
|---|---|---|
| `STF_NONE` | `0` |  |
| `STF_BLOCKED` | `1` |  |
| `STF_COUNT` | `2` | Number of members (not a value) |

**`tat_fault_t`**

| Member | Value | Meaning |
|---|---|---|
| `TF_NONE` | `0` |  |
| `TF_HEATER` | `1` |  |
| `TF_OPEN` | `2` |  |
| `TF_STUCK` | `3` |  |
| `TF_COUNT` | `4` | Number of members (not a value) |

**`mag_fault_t`**

| Member | Value | Meaning |
|---|---|---|
| `MF_NONE` | `0` |  |
| `MF_STUCK` | `1` |  |
| `MF_BIAS` | `2` |  |
| `MF_INVALID` | `3` |  |
| `MF_COUNT` | `4` | Number of members (not a value) |

**`imu_hw_fault_t`**

| Member | Value | Meaning |
|---|---|---|
| `IF_NONE` | `0` |  |
| `IF_STATUS` | `1` |  |
| `IF_OVERTEMP` | `2` |  |
| `IF_SELFTEST` | `3` |  |
| `IF_COUNT` | `4` | Number of members (not a value) |

**`sens_fault_kind_t`**: Raw-sensor fault kinds (the sensor word of the fault command; sensors_fault_text).

| Member | Value | Meaning |
|---|---|---|
| `SFK_PITOT` | `0` |  |
| `SFK_STATIC` | `1` |  |
| `SFK_TAT` | `2` |  |
| `SFK_MAG` | `3` |  |
| `SFK_IMU_HW` | `4` |  |
| `SENS_FAULT_KINDS` | `5` |  |

**(unnamed `enum`)**: IMU channels: body rates p, q, r, then specific forces ax, ay, az (the accelerometer triad starts at IMU_AX).

| Member | Value | Meaning |
|---|---|---|
| `IMU_P` | `0` |  |
| `IMU_Q` | `1` |  |
| `IMU_R` | `2` |  |
| `IMU_AX` | `3` |  |
| `IMU_AY` | `4` |  |
| `IMU_AZ` | `5` |  |
| `IMU_CH_N` | `6` |  |

**(unnamed `enum`)**: IMU misalignment unit constants: the two cross-axis terms of each axis of a triad.

| Member | Value | Meaning |
|---|---|---|
| `IMU_MIS_PER_AXIS` | `AX_N - 1` |  |
| `IMU_MIS_N` | `AX_N * IMU_MIS_PER_AXIS` |  |

**(unnamed `enum`)**: AHRS heading deviation unit constants: error A + B sin(psi) + C cos(psi).

| Member | Value | Meaning |
|---|---|---|
| `HDG_DEV_A` | `0` |  |
| `HDG_DEV_B` | `1` |  |
| `HDG_DEV_C` | `2` |  |
| `HDG_DEV_N` | `3` |  |

**(unnamed `enum`)**: Magnetometer soft-iron unit constants (symmetric matrix): the diagonal, then the off-diagonal terms.

| Member | Value | Meaning |
|---|---|---|
| `SOFT_XX` | `0` |  |
| `SOFT_YY` | `1` |  |
| `SOFT_ZZ` | `2` |  |
| `SOFT_XY` | `3` |  |
| `SOFT_XZ` | `4` |  |
| `SOFT_YZ` | `5` |  |
| `SOFT_N` | `6` |  |

**(unnamed `enum`)**: GNSS truth at an epoch: position north, east, altitude, then velocity north, east, down (each part indexed with AX_X..AX_Z).

| Member | Value | Meaning |
|---|---|---|
| `GN_TRUTH_POS` | `0` |  |
| `GN_TRUTH_VEL` | `AX_N` |  |
| `GN_TRUTH_N` | `GN_TRUTH_VEL + AX_N` |  |

**(unnamed `enum`)**: Pilot inceptor channels.

| Member | Value | Meaning |
|---|---|---|
| `INC_LON` | `0` |  |
| `INC_LAT` | `1` |  |
| `INC_COLL` | `2` |  |
| `INC_PED` | `3` |  |
| `INC_N` | `4` |  |

#### `sim/terrain.h`

**`terrain_find_t`**: Outcome of terrain_find.

| Member | Value | Meaning |
|---|---|---|
| `TERRAIN_FOUND` | `0` | A grid for the origin was found. |
| `TERRAIN_NONE` | `1` | The folder holds no grid for the origin. |
| `TERRAIN_NO_FOLDER` | `2` | The folder cannot be read (missing, or no folder configured). |

#### `sim/terrain_job.h`

**`tj_state_t`**: State of the job.

| Member | Value | Meaning |
|---|---|---|
| `TJ_IDLE` | `0` | None started. |
| `TJ_RUNNING` | `1` | The tool runs. |
| `TJ_DONE` | `2` | It finished: the grids are in the folder. |
| `TJ_FAILED` | `3` | It could not be started, or stopped without finishing (text says why). |

#### `sim/vision_unit.h`

**`svu_nav_fault_t`**: Injected failures of a navigation source.

| Member | Value | Meaning |
|---|---|---|
| `SVU_NAV_OK` | `0` | As the aircraft flies (with the source's own errors). |
| `SVU_NAV_FAIL` | `1` | No validity bit. |
| `SVU_NAV_HDG` | `2` | Heading off by the given bias. |
| `SVU_NAV_COUNT` | `3` | Number of members (not a value) |

**`svu_link_fault_t`**: Injected failures of a link to a lane.

| Member | Value | Meaning |
|---|---|---|
| `SVU_LINK_OK` | `0` | Every byte arrives. |
| `SVU_LINK_OFF` | `1` | The wire is cut: nothing arrives. |
| `SVU_LINK_CORRUPT` | `2` | One bit of every SVU_CORRUPT_EVERY-th byte is flipped. |
| `SVU_LINK_COUNT` | `3` | Number of members (not a value) |

#### `sim/world.h`

**(unnamed `enum`)**: Sensor groups that can be faulted.

| Member | Value | Meaning |
|---|---|---|
| `SF_IMU` | `0` | IMU |
| `SF_AHRS` | `1` | AHRS |
| `SF_AIR` | `2` | Air data |
| `SF_RADALT` | `3` | Radar altimeter |
| `SF_GNSS` | `4` | GNSS receiver |
| `SF_INCEPT` | `5` | Inceptor sensors |
| `SF_LVDT` | `6` | Servo position sensors |
| `SF_NR` | `7` | Rotor speed sensor |
| `SF_COUNT` | `8` | Number of members (not a value) |

**(unnamed `enum`)**: Sensor fault modes.

| Member | Value | Meaning |
|---|---|---|
| `FM_NONE` | `0` | No fault |
| `FM_FREEZE` | `1` | The value freezes at the moment of injection |
| `FM_BIAS` | `2` | A fixed offset is added |
| `FM_NOISE` | `3` | Extra random noise is added |
| `FM_HARDOVER` | `4` | The value goes to an extreme |
| `FM_INVALID` | `5` | The sensor reports invalid data |
| `FM_DRIFT` | `6` | An offset grows with time |
| `FM_COUNT` | `7` | Number of members (not a value) |

**(unnamed `enum`)**: Lane processor faults.

| Member | Value | Meaning |
|---|---|---|
| `LF_NONE` | `0` | No fault |
| `LF_HALT` | `1` | The lane processor stops (the watchdog then opens its relay) |
| `LF_HARDOVER` | `2` | The lane drives the forward servo to full travel |
| `LF_BABBLE` | `3` | The lane corrupts its CCDL messages |

**(unnamed `enum`)**: Common software fault of the three primary lanes (fault injection, "fault common ...").

| Member | Value | Meaning |
|---|---|---|
| `CF_NONE` | `0` |  |
| `CF_HALT` | `1` | All three halt in the same step. |
| `CF_FREEZE` | `2` | All three keep sending the command they sent when the fault began. |
| `CF_RAMP` | `3` | As FREEZE, and the forward servo command runs away at common_rate. |
| `CF_COUNT` | `4` | Number of members (not a value) |

**(unnamed `enum`)**: Lane power and run state (backplane view).

| Member | Value | Meaning |
|---|---|---|
| `LP_OFF` | `0` | Lane power off |
| `LP_WAIT_BOOT` | `1` | Powered, waiting for its boot time |
| `LP_RUNNING` | `2` | Running |
| `LP_HALTED` | `3` | Halted |

<!-- END GENERATED: enums -->

## To be added after merge

Other work is being added in parallel. When it is merged, run `python3 tools/gen_glossary.py`
first: new constants, structures and enumerations then appear in section 12 by themselves.
Then add the terms below by hand.

- **To be added after merge: sensor noise models and input filters.** Terms such as noise
  density, bias instability, random walk, filter cut-off and group delay. See
  [noise-models.md](noise-models.md).
- **To be added after merge: avionics buses.** CAN, ARINC 429 (label, SDI, SSM), RS-422, I2C and
  SPI terms. See [../icd/avionics-buses.md](../icd/avionics-buses.md).
- **To be added after merge: flight management and missions.** Route, leg, waypoint types,
  mission terms and any new autopilot modes.
- **To be added after merge: new RTOS features.** Terms for the new kernel services.
- **To be added after merge: real-world imagery and terrain.** Terrain elevation, tiles and
  geo-reference terms.
- **To be added after merge: graphics and audio.** Terms of the ground station's rendering and
  sound.
