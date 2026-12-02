# Options note: dissimilar software in the three lanes, and command/monitor pairs

| Document | Revision | Status |
|---|---|---|
| AZOS-SA-OPT-1 | Draft A | Demonstration project. Illustrative only: not reviewed by safety specialists or a certification authority. For a decision by the project owner; nothing in this note is built. |

**Question.** Should the whole flight software of the three lanes be made dissimilar, and should
each lane become a command/monitor pair?

**Where the project stands.** Each lane runs the same 27 200 lines of airborne software (kernel,
port, HAL drivers, flight software). Only the control laws differ by lane (float, fixed-point,
state-space): 935 lines, 3.4 %. An error anywhere in the other 96.6 % is in all three lanes. The
backup control unit ([backup-fcs.md](../design/backup-fcs.md), 985 lines of its own, own sensors,
own path to the actuators) now covers the two ways such an error can show:

- the lanes stop or disconnect: the backup engages by itself after 70 ms
  ([FTA.md](FTA.md), tree 1);
- the lanes agree on a wrong command: **nothing on board detects it**. The pilot must recognise
  it and select the backup with the guarded switch. In the cruise, with the forward servo command
  running away at 5 % of travel per second, the upset is 13 deg when the switch is closed
  after 1.5 s, 28 deg after 2.0 s and 60 deg after 3.0 s; near the ground there is no time at
  all. See [verification-matrix.md](verification-matrix.md), gap G1.
  This is the weakest point of the architecture as built ([FTA.md](FTA.md), tree 2).

| Option | What is built | What it covers | What it does not | Cost (this project) |
|---|---|---|---|---|
| **A. Stay as built** | Nothing more | Loss of the three lanes (automatic); erroneous common command if the pilot is in time | Erroneous common command near the ground or with a slow pilot; common error in the engine control (P1) | None |
| **B. Command/monitor pair in each lane** | A second, small processor per lane with its own software, written apart from the lanes' (integer arithmetic, no kernel, like the backup unit). It reads the lane's own sensors and inceptors, computes the envelope a correct servo command must lie in (direct-law command plus the authority and rate of the augmentation), and opens the lane's engage relay when the lane's command, read back from the motor control electronics, stays outside it. A lane becomes fail-passive on its own. | A lane that sends a wrong command is disconnected without the other lanes and without the pilot. A wrong command common to the three lanes disconnects all three, and the backup engages by itself: the pilot's reaction time is no longer in the path. | Errors smaller than the envelope (slow, within authority): bounded, flown out by the pilot. A wrong requirement shared by lane and monitor. Nuisance disconnects if the envelope is tight. | About 3 times the backup unit: some 700 lines of monitor software, 15 high-level and 40 low-level requirements, 30 tests; a monitor processor per lane in the simulator; one more engage path per lane; the envelope must be tuned against every scenario (442 cases today) with no nuisance trip. Hardware in an aircraft: 3 more processors. |
| **C. Three different flight softwares** (N-version) | Two more complete implementations of kernel, HAL and flight software by separate teams, on different processors and compilers | Coding and compiler errors that are not common to the versions | Requirement errors (one specification for all). Published experiments found that versions written apart fail together more often than independence predicts (Knight and Leveson, 1986), so no credit can be claimed in numbers. Wider vote thresholds for different algorithms let larger errors pass. | 2 x 27 200 lines and their 1 500 requirements and 440 tests, written and verified again; every later change made three times. The dissimilar control laws already showed the price at small scale: an equalisation function was needed to keep three different integrators together. |
| **D. Same source, three compilers and processors** | Three ports and tool chains | Compiler and processor errors | Every error in the source and the requirements | 2 more ports (764 lines each), three tool chains to keep, numerical differences between lanes to bound |
| **E. Monitor in the backup unit** that takes control when the aircraft departs | Upset detector in the backup unit | A wrong common command, without lane hardware | It would let one unit take the aircraft from three healthy lanes on its own judgement: a new single point of failure for erroneous control | Small in code; not acceptable without B |

**Recommendation.** **B, after the present phase; not C.** B removes the one path in the fault
trees that depends on the pilot's reaction time, with software of the size of the backup unit,
and it reuses the backup unit as the place the aircraft goes when all three lanes disconnect. C
costs twice the whole programme again and still leaves the requirement errors, which are the more
likely common errors. D may be worth its cost when real target hardware is chosen, not before.
With B the monitors must be developed to level A and kept simple enough to review line by line.

**Also open, whichever option is taken:** the engine control (P1) runs in the same three lanes
and has no backup (FHA of the software, open item 6). The backup landing was only possible after
the simulator's fuel metering units were given an assumed reversion governor. An engine control
that does not go with the flight control lanes should be decided with this note.
