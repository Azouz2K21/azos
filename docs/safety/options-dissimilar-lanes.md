# Options note: dissimilar software in the three lanes, and command/monitor pairs

| Document | Revision | Status |
|---|---|---|
| AZOS-SA-OPT-1 | Draft C | Demonstration project. Illustrative only: not reviewed by safety specialists or a certification authority. Decided by the project owner on 2026-12-02: B built ([lane-monitor.md](../design/lane-monitor.md)); C and D not now. |

## The decision

The three flight computers (lanes) run the same software, except their control laws. A mistake
in that shared software is therefore in all three at once, and voting two against one cannot
catch it. There are two well-known ways to protect against that, and they can be combined:

1. **Make the three lanes' software different** (dissimilar software, "N-version").
2. **Put a monitor beside each lane**: a second, small, separately written computer that checks
   the lane's output and cuts the lane off when it is wrong (a command/monitor pair, COM/MON).

This note says what each choice buys, what it does not, and what it costs in this project.

## Where the project stands

- Of the <!--n:loc_lanes sp-->33 784<!--/n--> lines of airborne software of a lane (kernel, port, HAL drivers and flight
  software, without the generated headers), only the control laws differ between the lanes:
  <!--n:loc_laws sp-->1 335<!--/n--> lines, <!--n:pct_laws-->4.0<!--/n--> % (978 lines before the envelope of the normal law). The other <!--n:pct_common-->96.0<!--/n--> % is the same in all three.
- The backup control unit ([backup-fcs.md](../design/backup-fcs.md): <!--n:loc_backup sp-->1 256<!--/n--> lines of its own,
  its own sensors, its own path to the actuators) covers one of the two ways a shared mistake
  can show, not the other:
  - **The three lanes stop** (halt, crash, disconnect). The backup takes the actuators by itself
    70 ms later. **Covered.**
  - **The three lanes agree on a wrong command.** Nothing on board notices. The pilot must see it
    and close the guarded BACKUP FCS switch. In the cruise, with the forward servo command
    running away at 5 % of its travel per second, the aircraft is 13 deg off its attitude when
    the switch is closed after 1.5 s, 28 deg after 2.0 s and 60 deg after 3.0 s. Near the ground
    there is no time at all. **Not covered: this is the weakest point of the design**
    ([FTA.md](FTA.md) tree 2; [verification-matrix.md](verification-matrix.md) gap G1).

## The choices

**A. Keep what is built.**
- Buys: nothing new.
- Leaves: a wrong command common to the three lanes depends on the pilot's reaction; close to
  the ground nothing protects.
- Costs: nothing.

**B. A monitor beside each lane (command/monitor pair).**
- What is built: per lane, a small second processor with its own software, written apart from the
  lanes' (integers, no operating system, the style of the backup unit). It reads the lane's own
  sensors and inceptors, works out the band a correct servo command must lie in (the direct-law
  command plus what the augmentation may add, in size and rate), and opens the lane's engage
  relay when the lane's command, read back from the motor control electronics, stays outside it.
- Buys: a lane with a wrong command is cut off without the pilot. If all three lanes send the
  same wrong command, all three are cut off and **the backup unit takes over by itself**: the
  pilot's reaction time is no longer in the chain. This closes gap G1 for errors larger than the
  band.
- Does not buy: errors smaller than the band (slow drifts within the authority): the pilot still
  flies those out. A mistake in a requirement that lane and monitor share. And a tight band
  brings false cut-offs, so the band has to be tuned with care.
- Costs: about three times the backup unit: some 700 lines of monitor software, about 15
  high-level and 40 low-level requirements, about 30 tests, a monitor model per lane in the
  simulator and one more engage path per lane. The band must be tuned against every test case
  (578 today) with no false trip. In an aircraft: three more processors.

**C. Three different flight softwares (N-version).**
- What is built: two more complete versions of the kernel, the HAL and the flight software, by
  separate teams, on different processors and compilers.
- Buys: protection against coding and compiler mistakes that are not in every version.
- Does not buy: mistakes in the requirements, which all versions share (one specification).
  Experiments found that versions written apart fail together more often than chance would say
  (Knight and Leveson, 1986), so no number can be claimed for the protection. Different
  algorithms also need wider vote thresholds, which let larger errors through.
- Costs: about 63 000 lines written and verified again, with their 1 842 requirements and
  578 tests; every later change made three times. The dissimilar control laws already show
  the price at a small scale: an equalisation function was needed to keep three different
  integrators together.

**D. The same source on three compilers and processors.**
- Buys: protection against a compiler or processor mistake.
- Does not buy: any mistake in the source code or the requirements.
- Costs: two more ports (about 760 lines each), three tool chains to keep, and the numerical
  differences between lanes to bound.

**E. An upset monitor in the backup unit** (it takes control when the aircraft departs from
normal flight).
- Buys: catches a wrong common command without new lane hardware.
- Does not buy: safety on its own. One unit could take the aircraft away from three healthy
  lanes on its own judgement: a new single point of failure for wrong control.
- Costs: little code, but it is not acceptable without B.

## Side by side

| | One lane sends a wrong command | All three lanes stop | All three lanes send the same wrong command | Compiler or processor mistake | Requirement mistake | Cost here |
|---|---|---|---|---|---|---|
| A. As built | voted out | backup, automatic | **the pilot, if in time** | no | no | none |
| B. Monitor per lane | cut off by its monitor | backup, automatic | **cut off, backup automatic** (above the band) | partly (the monitor's own code) | no, if shared | about 700 lines; 3 processors |
| C. N-version | voted out | backup, automatic | coding mistakes only | yes | no | about 63 000 lines; every change times three |
| D. Three tool chains | voted out | backup, automatic | no | yes | no | 2 ports; 3 tool chains |
| E. Monitor in the backup | voted out | backup, automatic | yes, but the backup may also take over wrongly | no | no | small; needs B |

## Recommendation

**B after the present phase; not C.** B removes the one path in the fault trees that depends on
the pilot's reaction time, with software the size of the backup unit, and reuses the backup unit
as the place the aircraft goes when all three lanes are cut off. C costs about twice the whole
programme again and still leaves the requirement mistakes, which are the more likely shared
mistakes. D may be worth its cost when real target hardware is chosen, not before. With B, the
monitors must be developed to the highest software level (A) and kept small enough to review line
by line.

**Engine control (gap G3; software FHA open item 6): decided and built, 2026-12-03.** The engine
control ran in the same three lanes and had no backup; the landings on the backup were only
possible after the simulator's fuel metering units were given an assumed reversion governor. Now
each engine has a control unit of its own and a tested reversion behind it: see the section
"Engine control without the lanes" below.

## What the owner decided (2026-12-02)

1. **B: built.** A monitor beside each lane, with its relay in series with the lane's
   ([lane-monitor.md](../design/lane-monitor.md)). What it turned out to buy is less than this
   note expected: the normal law of the lanes steps its attitude references at full authority, so
   the band had to be wide (0.6 of authority on the side that pushes the aircraft, more on the
   others) and the trip slow (0.5 s) to give no false trip in the 578 test cases. Measured:
   - a runaway from about 0.2 half strokes per second is cut off without the pilot, 0.6 to 1.5 s
     after the fault, and the backup takes over by itself, with 17 to 34 deg of upset (53 to 166
     deg when the pilot switches after 1.5 s without monitors);
   - the runaway of this note's reference (0.05/s: 13 deg at 1.5 s, 28 deg at 2 s) is **not**
     caught; nor is a frozen command or a slow drift. The pilot still removes those;
   - the scripted pilot recovers the upset at the hand-over in 2 of 6 cruise cases and in none
     in the hover or on the approach.

   Gap G1 is narrowed, not closed.
2. **Next, as a separate change: a normal law the monitor can bound. Done the same day.** The
   steps of the attitude references are rate-limited (20 and 30 deg/s), the normal law is the
   direct law plus a trim limited in rate plus an augmentation limited in size, and the lanes keep
   their pitch and roll outputs inside the monitor's band about the same follower of their output
   the monitor uses (control-law-design.md section 3.10). The band is 0.2 instead of 0.6 and the
   trip comes after 125 ms instead of 0.5 s, with no false trip in the 591 test cases. Measured:
   - every runaway of the table is caught without the pilot: the reference one (0.05/s) at 1.22
     to 1.43 s, the backup having the actuators at 1.31 to 1.48 s with 7.4 to 7.8 deg of upset;
     from 0.2/s within 0.55 s and 1.9 deg; the scripted pilot recovers all 15 cases;
   - not caught: a drift slower than the trim (0.005/s: 12.9 deg in 8 s), a frozen command, an
     error on a side the band widens (rate, stick, collective in motion);
   - the handling cost: a roll step takes 1.0 s to 90 % instead of 0.64 s (settling in 1.1 s
     instead of 3.3 s), the go-around pitches 11.6 deg instead of 22.1 deg, the hover stop
     overshoots 0.5 m/s instead of 0.34 (control-law-design.md section 3.11).
3. **C (N-version): not now.**
4. **D (three tool chains): not now; to be revisited when target hardware is chosen.**

## Engine control without the lanes (gap G3): options, G3-B with G3-A built

**The problem.** The engine control (start, fuel scheduling, rotor speed governing, limits,
one-engine-inoperative logic: `apps/fcs/src/fcs_engine.c`, 709 lines, partition P1) runs in the
same three lanes as the flight control. Whatever takes the three lanes away (a common software
error that halts them, and now also the three lane monitors tripping) takes the engine control
with it. The backup control unit flies the rotor but cannot govern it. The landings on the backup
work only because the simulator's fuel metering units were given an **assumed** reversion
governor ([backup-fcs.md](../design/backup-fcs.md) section 8, "Engines without the lanes"): without it the rotor reached 125 %
in the first landing test and a landing from a descent was not possible. No such unit is defined
for this aircraft (FHA SFC-31; software FHA open item 6).

**What any solution must give** when no lane commands the engines: rotor speed held within the
power-on limits through a landing from the cruise, a descent and the hover, both engines sharing;
fuel shut-off by the crew; no torque or temperature exceedance the crew cannot see; and the loss
of that reversion itself announced, not latent (event FMU of [FTA.md](FTA.md) is latent today).

| | What is built | Buys | Leaves | Cost here |
|---|---|---|---|---|
| **G3-A. A hydromechanical reversion in each fuel metering unit** (what the simulator assumes) | A droop governor on the power turbine speed in each unit, which takes over when the electronic fuel demand is lost; the engine switch closes the shut-off valve directly | Rotor speed governed with no software at all; nothing common with the lanes | No limits, no start, several per cent of droop; a latent failure unless tested before flight; it depends on the engine supplier | Little software: make the simulator's assumed governor a defined function with requirements, a pre-flight test and a FUEL REVERSION alert; the hardware is the supplier's |
| **G3-B. Engine control out of the lanes: one dual-channel engine control unit per engine** (a FADEC, the usual design of modern twins) | P1 moves into two units of their own; the lanes send them the collective, the power demand and the crew's selections, and each unit governs its engine by itself when the lanes are silent (collective anticipation from its own lever sensor) | Engine control independent of the flight control software, with the limits and the one-engine-inoperative logic kept | A second software product at level A; the engine to flight control interface becomes a bus; an error common to the two units' software is a new common mode (both engines) | Large: two new units; the 709 lines of `fcs_engine.c` and their parameters moved, and an interface of their own, the engine scenarios rerun against the new split; in the simulator a model of each unit |
| **G3-C. Rotor speed governing in the backup control unit** | The backup unit, when engaged, holds the rotor speed through the fuel metering units over a new link | Small, and it uses the unit that is already there when the lanes are gone | One unit governs both engines: a wrong output of it can flame out both; the unit grows beyond what can be reviewed line by line; no limits | About 300 lines and a link; the backup's own hazard (SFC-12) grows |

**Recommendation: G3-B as the design, G3-A as its reversion, G3-C not.** An engine control of its
own per engine is what removes the common mode; a hydromechanical reversion in each fuel metering
unit, if the engine supplier offers one, keeps the rotor governed even if the engine controls
fail together. G3-C puts both engines behind one small unit and makes the backup's own failure
worse.

**Status, 2026-12-03: G3 reduced, not closed.** The project owner chose G3-B with G3-A as its
reversion; both are built ([engine-control-units.md](../design/engine-control-units.md), pull
requests #101 and the one after it).

| What any solution must give | Now |
|---|---|
| Rotor speed held through a landing from the cruise, a descent and the hover with no lane | the units govern alone (AUTONOMOUS): 97.4 to 101.7 % through the three landings on the backup (96.1 to 106.9 % before, on the assumed governors) |
| Both engines sharing | cross-engine link between the units; without it OEI by droop |
| Fuel shut-off by the crew | the engine switch to its unit, and hard-wired to the shut-off valve |
| No torque or temperature exceedance the crew cannot see | the units keep the limits and the OEI logic without the lanes; on the reversion governor there are none, and ENG n FUEL REV says so (a lamp without the lanes) |
| The loss of the reversion announced, not latent | tested at every start on the ground (ENG n REV FAIL); a skipped test shows ENG n REV UNTESTED |

**The system requirement "rotor speed governing must not be lost with the flight control lanes"
is met in the simulator.** Why the gap is reduced and not closed:

1. the reversion governor, its transfer valve and the units' hardware are assumed
   ([assumed-data.md](../design/assumed-data.md)): no engine supplier's fuel control is behind
   them, and with both units lost the rotor still moves 96.3 to 106.9 % in a landing;
2. the four channels run one software. An error that stops them is answered by the reversion; an
   error that gives both engines the same wrong fuel demand is not (FTA event CM-ECU);
3. the lanes still carry the old engine control law as their model of the engine. It drives
   nothing, but it is level A code that an observer of a few lines should replace.
