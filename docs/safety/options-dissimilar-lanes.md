# Options note: dissimilar software in the three lanes, and command/monitor pairs

| Document | Revision | Status |
|---|---|---|
| AZOS-SA-OPT-1 | Draft B | Demonstration project. Illustrative only: not reviewed by safety specialists or a certification authority. For a decision by the project owner; nothing in this note is built. |

## The decision

The three flight computers (lanes) run the same software, except their control laws. A mistake
in that shared software is therefore in all three at once, and voting two against one cannot
catch it. There are two well-known ways to protect against that, and they can be combined:

1. **Make the three lanes' software different** (dissimilar software, "N-version").
2. **Put a monitor beside each lane**: a second, small, separately written computer that checks
   the lane's output and cuts the lane off when it is wrong (a command/monitor pair, COM/MON).

This note says what each choice buys, what it does not, and what it costs in this project.

## Where the project stands

- Of the 28 720 lines of airborne software of a lane (kernel, port, HAL drivers and flight
  software, without the generated headers), only the control laws differ between the lanes:
  978 lines, 3.4 %. The other 96.6 % is the same in all three.
- The backup control unit ([backup-fcs.md](../design/backup-fcs.md): 985 lines of its own,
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
  (497 today) with no false trip. In an aircraft: three more processors.

**C. Three different flight softwares (N-version).**
- What is built: two more complete versions of the kernel, the HAL and the flight software, by
  separate teams, on different processors and compilers.
- Buys: protection against coding and compiler mistakes that are not in every version.
- Does not buy: mistakes in the requirements, which all versions share (one specification).
  Experiments found that versions written apart fail together more often than chance would say
  (Knight and Leveson, 1986), so no number can be claimed for the protection. Different
  algorithms also need wider vote thresholds, which let larger errors through.
- Costs: about 57 000 lines written and verified again, with their 1 570 requirements and
  497 tests; every later change made three times. The dissimilar control laws already show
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
| C. N-version | voted out | backup, automatic | coding mistakes only | yes | no | about 57 000 lines; every change times three |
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

**Also open, whichever choice is made:** the engine control runs in the same three lanes and has
no backup (gap G3; software FHA open item 6). The landings on the backup were only possible after
the simulator's fuel metering units were given an assumed reversion governor. An engine control
that does not go with the flight control lanes should be decided together with this note.

**What the owner decides:** (1) B now, later, or not at all; (2) C, D or neither.
