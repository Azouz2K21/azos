# The ground station

*Part of the [AZOS](../README.md) documentation. How to start and fly: [flying.md](flying.md).*

**Telemetry.** The SIGNALS tab charts any of the simulator's signals (aircraft truth, every
lane's flight software, engines, actuators, voting) in up to four strip charts, with freeze,
cursor read-out and CSV export. Here engine 1 has blown out in a hover at 30 m: its torque
drops to zero, engine 2 takes the load and the rotor speed holds at 100 %, and the automatic
relight brings engine 1 back within about 5 s; the attitude barely moves.

![SIGNALS tab: engine 1 blow-out and automatic relight in a hover](images/telemetry.png)

**Engines.** Each engine's state machine as the FADEC runs it, with the active state lit: both
engines in ACCEL, 9 s after their switches went to IDLE.

![ENGINES tab: engine state machines during a start](images/engines.png)

**Drive train and fuel.** The same tab shows what the flight computer reads from its monitoring
sensors: the main and supply tanks with their transfer and boost pumps, filter and low-level
lights, fuel flow, pressure, burn and endurance, N2 against NR (the needles split when a
freewheel overruns or slips), engine and gearbox oil pressures and temperatures, gearbox torque,
chip lights and rotor and tail shaft vibration, each against the flight software's limits. Here
engine 2's freewheel slipped: its N2 ran to the 118 % trip, the FADEC cut its fuel and N2 runs
down below NR, while a tail gearbox chip and a failed transfer pump are lit. The NR dial carries
the two N2 needles, and FUEL LOW on the CAS shows the endurance in minutes. A stopped engine
has no oil pressure, so its OIL P bar is grey rather than red. ROTOR BRK lights when the lanes
read the rotor brake lever applied, with the disc temperature beside it (DAMAGED or FAILED in red
after an overheat). The Rotor card has the ROTOR BRAKE OFF / ON lever (also K or L3 held 1 s).

![ENGINES tab: drive train, oil and fuel synoptic](images/drivetrain.png)

**Crew alerting.** A hydraulic failure and an engine flame-out in cruise: the flight software
lights MASTER WARNING and MASTER CAUTION, the engine tries to relight, and engine 2 goes to its
one-engine-inoperative rating. A warning is spoken until it is acknowledged, a caution once.
Click an alert for why it is on and what to do
([Help, state notes and alert advice](flying.md#help-state-notes-and-alert-advice)).

![CAS: engine 1 failed and hydraulic system 1 lost in a hover: MASTER WARNING and MASTER CAUTION lit, and the advice card of the newest alert](images/cas.png)

**Redundancy.** Lane B's processor has halted in a hover: the other two lanes find it silent,
vote it out and open its engage relay; lanes A and C keep flying, their health DEGRADED. The same
tab shows the backup control unit (armed, hearing all twelve actuator channels, with its guarded
BACKUP FCS switch, SWITCH OFF and BACKUP RESET) and the three lane monitors with the share of
their band in use; lane B's has no lane to check (MON FAIL).

![FCS tab: lane B halted, failed and disengaged; lanes A and C fly on, the backup control unit armed, lane B's monitor without a check](images/lanes.png)

**Actuators.** Each servo actuator has three Motor Control Electronics (MCE) channels, one per
lane. Each channel closes its own position and current loops and monitors itself. Here four
failures are in at once: an open coil on FWD channel A, a stuck-open bypass valve on LEFT, a
current-sensor bias on RIGHT channel C and a halted MCE on TAIL channel B. Each one is found and
alerted (ACT ... DEGRADED). The failed channels are isolated, and the remaining channels hold the
hover with under 0.5 % force fight. Design and measured detection times:
[design/actuators-mce.md](design/actuators-mce.md).

![ACTUATORS tab: four actuator failures, each isolated](images/actuators.png)

**Electrical power.** Two engine-driven generators, a battery, DC BUS 1 and DC BUS 2 tied through
the battery bus, an essential bus behind diodes and two shed buses, as on the H135. Lane A, its
sensors and its actuator channels are fed from DC BUS 1, lane B from DC BUS 2 and lane C from the
essential bus, so no single electrical failure removes more than one lane. Here DC BUS 1 has
shorted to ground: its bus tie opened in 30 ms and its generator tripped, lanes B and C rode
through the dip on the 200 ms of hold-up of their power supplies, and lane A, the engine display
and generator 1 are lost. A lane that loses its bus shuts down in order and, when the bus comes
back, restarts and re-engages by itself (2 s after a 1 s interrupt, with no step in the servo
commands). On the battery alone the flight computers show the endurance (about 30 min) with
the warning BATT ONLY. Design, feed table and measured numbers:
[design/electrical-power.md](design/electrical-power.md).

![ELEC tab: DC BUS 1 shorted to ground; lane A and the engine display are off, the others rode through](images/elec.png)

**Backup flight control.** The three lanes run the same software except for their control laws,
so one error can be in all three. A small backup control unit stands against that: its own
computer and software (<!--n:loc_backup sp-->1 256<!--/n--> lines in four files of `apps/backup`, integers only, no operating system, nothing
shared with the lanes), its own rate gyros and inceptor sensors, its own link to the actuators'
electronics, which decide whether to follow it. It has one law: stick to servo with rate
damping. It engages by itself 70 ms after no lane drives the actuators any more, or when the
pilot lifts the guard and presses **BACKUP FCS** (the only answer to three lanes that agree on a
wrong command). Here all three lanes have halted in the hover: the backup has the twelve
actuator channels, the attitude moved by 0.3 deg, the displays fed by the lanes are blank. A
scripted pilot lands it from the hover, the cruise and an approach; it is a rate-damped
helicopter with no holds, and how hard that is to fly is in
[design/backup-fcs.md](design/backup-fcs.md).

![FCS tab: the three lanes halted, the backup control unit engaged with all twelve actuator channels, BACKUP FCS warning](images/backup-fcs.png)

**Lane monitors.** Beside each lane runs a monitor of its own (`apps/monitor`: <!--n:loc_monitor_code-->754<!--/n--> lines without
comments, integers only, no operating system, nothing shared with the lanes or the backup unit),
making each lane a command/monitor pair. The monitor reads the lane's gyros and inceptors through
its own receivers, works out the direct law, and reads back from the actuators' electronics the
commands the servos actually took. When a command stays outside the band a correct lane can
command for 125 ms, it opens a relay in series with the lane's engage relay. The lanes' normal law
keeps to an envelope the monitor can compute (the direct law, a trim limited in rate, an
augmentation limited in size, attitude references limited in rate, and the monitor's own band
kept to), so the band is narrow. If the three lanes send the same wrong command, all three are
cut off and the backup control unit takes over by itself: a forward servo runaway of 0.5 half
strokes per second is in the backup's hands 0.34 s after it starts, with 1.1 deg of upset (126
deg when a pilot closes BACKUP FCS after 1.5 s), and the slow one of 0.05 per second after 1.48 s
with 7.6 deg. A drift slower than the trim or a frozen command still needs the pilot. A trip is
latched until MON RESET on the ground; a monitor that fails says so (MON FAIL) and never cuts its
lane off. No monitor trips a correct lane in any of the <!--n:cases-->690<!--/n--> test cases. The FCS tab shows the three monitors;
try the scenario "Fast runaway in the cruise, lane monitors" or FAULTS, 3 LANES RUNAWAY. Design,
margins and what the band cannot catch:
[design/lane-monitor.md](design/lane-monitor.md).

![ELEC tab on the battery alone with 17 % of charge: BATT ONLY and BATT LOW, 2 min of endurance, shed buses dropped](images/elec-battery-only.png)

**Operating system.** The OS tab of lane B after an injected trap: CBIT found it and reset the
lane, and the record is still in the lane's non-volatile fault log after the reboot. The table
and timeline show every process of the FLIGHT schedule at its tick, with budgets and measured
times. Execution times are the processor time of the simulator's thread, so other programs on
the desktop do not cause budget overruns; a lane that ends a tick more than 50 ms late in real
time logs a missed deadline ([design/os-timing.md](design/os-timing.md)).

![OS tab: schedule, major-frame timeline, CBIT results and fault log of lane B](images/os.png)

**Built-in tests.** The BIT tab puts every test of a lane in one place: the flight software's
power-up, initiated and continuous BIT (its monitors grouped by system), the AZOS kernel CBIT
(RAM, CODE, CONFIG, CPU, TIMER, WDG, STACK, TRAP), each actuator's MCE channel BIT, the sensor
monitors and the bus driver CBIT. Each test shows its status, its last run, how many times it
failed and the fault-log entries it raised. Here an open coil on FWD channel B, an invalid IMU
on lane C and a CAN bus-off on lane A are in, and lane A has been reset by a trap: its PBIT
failed on the sensor step after the reboot.

![BIT tab: flight software, kernel, MCE, sensor and bus tests of lane A](images/bit.png)

**Avionics buses.** The BUS tab shows the frames on one lane's buses with their decoded values,
the load and error count of each bus, the state and design load of both CAN controllers, the
status of every label and CAN message as the lane's HAL sees it (MESSAGES view: fresh, stale,
SSM, invalid, rejected), the continuous built-in test results of all three lanes and the HAL
fault records. It can also inject bus faults. Here lane
B's CAN bus has a bit error rate of 2e-3 and its AHRS line 1e-2. Error frames are shown in red,
the controller is error passive, and the A429 parity CBIT test has failed on lane B only.

![BUS tab: bus faults injected on lane B](images/buses.png)

**Flying in wind.** The flight computers have no sideslip sensor: they estimate the sideslip
from the lateral acceleration, with the tail rotor's side force taken out, and from the wind they
estimate. In forward flight the nose stays in the relative wind and a track is held with a crab
angle. Here the autopilot cruises east at 50 m/s with 10 m/s from the north: the heading is 090,
the green track diamond is 11 deg down wind of it, and the sideslip is half a degree (it was
11 deg while the nose followed the ground track). Under the aircraft symbol the slip ball shows
the lateral acceleration and, beside it, the estimated sideslip; the ball sits slightly left
because the aircraft flies with 2 deg of left bank against the tail rotor.

![Primary flight display in a 10 m/s cross wind: heading 090, track diamond 11 deg right, slip ball and estimated sideslip above the heading readout, wind 359/10](images/pfd-slip.png)

**Tail rotor drive failure.** When the tail rotor drive fails, the three lanes detect it within
0.4 s from two independent kinds of evidence (the tail gearbox speed against the rotor speed,
and the yaw not answering the tail rotor command), vote it, and raise TAIL ROTOR with its voice
alert. The response follows the published procedure (FAA Helicopter Flying Handbook, chapter
11). Above 36 m/s of airspeed the aircraft flies on under power on the fin: between 52 and
65 m/s with about 12 deg of sideslip, the track and the height held, and a mission continues to
its landing point. In the hover, or below that speed, the engines go to idle at once. The
landing is always an automatic autorotative landing: a glide at 30 m/s, a flare, and a run-on at
about 1.8 m/s of descent and 10 m/s over the ground. A 3 m hover ends at 1.6 m/s and a 12 m
hover at 3.2 m/s. A hover between 13 and about 280 m is inside the avoid area of the
height-velocity diagram of this model and ends in a hard landing or worse (8 m/s from 30 m).
Detection, procedure, numbers and limits are in
[design/tail-rotor-failure.md](design/tail-rotor-failure.md).

![Primary flight display 35 s after a tail rotor drive failure in cruise: heading 101, track diamond on 090, sideslip 12 deg with the slip ball at its stop, altitude held](images/pfd-tail-rotor.png)

**3D view and sound.** The aircraft is a light twin of the H135 class, and every moving part
follows the simulator's truth signals: the servo rods tilt and raise the swashplate, the pitch
links twist each blade (collective and cyclic), the blades flap and cone, the fenestron blades
change pitch with the pedals, the skids flex on landing, and in the cockpit the cyclic,
collective and pedals move with the pilot's inputs. Four cameras (**V**): chase, cockpit (drag
to look around, double-click to look ahead), orbit, and a tower observer on the ground. The
toolbar at the top right of the view sets the graphics quality (LOW, MEDIUM, HIGH; MEDIUM is
the default and is meant for a laptop's integrated GPU) and the sound. The sound is synthesized
in the browser from the same signals: rotor and blade slap, both turbines (starter, light-off,
spool), fenestron, gearbox, wind and rain, muffled in the cockpit and Doppler-shifted outside,
with the aural alerts of the CAS. It starts at the first click on the page, because browsers
allow sound only after one.

`python tools/export_heli_glb.py` writes the same model as binary glTF
(`assets/models/azos_heli.glb`) for other image generators; `docs/design/heli-model.md` lists
its articulated nodes, pivots, cockpit and display surfaces and the signals that drive them.
`display.html?d=pfd` (or `nd`, `eng`, `cas`) on the simulator's port shows one live display full
window, for a renderer that puts web pages on those surfaces
(`docs/icd/ground-station-protocol.md`).

**The same flight as the IG.** The top bar's SIM item names the simulator the page shows (web
port and PID); the Unreal IG shows the same pair. When the simulation is paused a PAUSED banner
says who paused it (the IG's menu, a page, the controller) with a RESUME button; when another
simulator has taken the IG, a banner names it with OPEN THAT ONE and TAKE IT BACK. The 3D view
draws the aircraft at the simulator's height above the ground it flies on (`sim.ground`, the IG's
terrain), and the mission map turns the aircraft symbol to its true heading, as the IG does
([gs-ig-sync.md](design/gs-ig-sync.md)).

![Orbit camera, hovering at 28 m over Seattle-Tacoma, HIGH quality](images/view-hover.png)

![Cockpit camera at 300 m over Seattle, 77 kt: pilot's eye in the right seat, live displays](images/view-cockpit.png)

![Close-up on the ground: rotor head, cabin and skids](images/view-rotor-head.png)
