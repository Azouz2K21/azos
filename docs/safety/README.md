# System safety assessment of the flight control system

| Document set | Revision | Status |
|---|---|---|
| AZOS-SA | Draft A | **Demonstration project. Illustrative only: not derived from an aircraft-level assessment, not reviewed by safety specialists or a certification authority.** The failure rates are assumed round figures; the installation is assumed. |

These documents assess the flight control system **as built**: three primary lanes with
dissimilar control laws, the electrical power system that feeds them
([electrical-power.md](../design/electrical-power.md)) and the independent backup control unit
([backup-fcs.md](../design/backup-fcs.md)). They follow the method of ARP4761 at the depth a
demonstration allows: qualitative, with every claim of behaviour tied to a test that can be run.
State: `develop` on 2026-12-02 (e4bb05e), with the tail rotor drive failure response (pull
request #82, merge commit 6546fbf), the backup control unit (pull request #81, f4886e2) and the
crew advice of the alerts (pull request #77). The vision computer (pull request #90) commands
nothing; it and the lanes' use of its reports (pull request #91) have their own entries in the
software FHA (F12, FC23, FC24, level C) and their own safety argument
([sensed-obstacles.md](../design/sensed-obstacles.md) section 8). They are not assessed here and
do not change these findings.

| Document | What it holds |
|---|---|
| [FHA.md](FHA.md) | Functions, failure conditions, effects and classifications at system level. The software levels stay in the software FHA ([../do178c/FHA.md](../do178c/FHA.md)) |
| [FTA.md](FTA.md) | Fault trees of the two catastrophic conditions, "loss of flight control" and "erroneous flight control", with their minimal cut sets. Rates are illustrative and marked assumed |
| [FMEA.md](FMEA.md) | Failure modes and effects of the lanes, the buses and power sources, the sensors, the actuators and their electronics, and the backup unit: 58 modes, each with its detection, its alert and the test that injects it |
| [CCA.md](CCA.md) | Common cause analysis: what the redundant parts share (software, requirements, power, the actuator electronics), zonal assumptions, particular risks |
| [verification-matrix.md](verification-matrix.md) | Every failure condition against the scenario test that shows the behaviour, with the pass criteria in numbers, and the gaps |
| [options-dissimilar-lanes.md](options-dissimilar-lanes.md) | One page for a decision: dissimilar software in the three lanes, and command/monitor pairs |

## Main findings

1. **No single failure of a lane, a bus, a generator, the battery, an actuator channel or the
   backup unit leads to a catastrophic condition.** Each is injected in a closed-loop test.
2. **The loss of all three lanes by one software error is covered**: the backup control unit
   takes the actuators 70 ms later with an attitude transient below 0.7 deg, and a scripted
   pilot lands it from the hover, the cruise and an approach.
3. **A wrong command that the three lanes agree on is caught on board unless it is slow.**
   Since 2026-12-02 a monitor beside each lane (option B of the options note,
   [lane-monitor.md](../design/lane-monitor.md)) cuts its lane off when the command leaves its
   band, and the backup takes over by itself. The normal law now keeps to an envelope the monitor
   can compute (control-law-design.md section 3.10), so the band is narrow: every runaway from the
   reference one (0.05/s) up is in the backup's hands 0.23 to 1.48 s after it starts, with 0.9 to
   7.8 deg of upset, and the scripted pilot recovers all of them, in the hover and on the
   approach too. A drift slower than the trim and a frozen command stay inside the band: there the
   pilot's guarded switch is still the only barrier, and near the ground there is no time. This
   is still the dominant cut set (gap G1, narrowed).
4. **The motor control electronics are common** to all channels and to the backup path, and hold
   the arbitration between lanes and backup: a single point for common-mode errors.
5. **The engine control no longer goes with the lanes** (gap G3, reduced 2026-12-03). Each engine
   has an engine control unit of its own, which governs alone when the lanes are silent, and a
   hydromechanical reversion in its fuel metering unit, tested at every start and announced
   ([engine-control-units.md](../design/engine-control-units.md)). Left: the units share one
   software, the reversion is assumed and not a supplier's, and the lanes still carry their old
   engine law as a model.
6. **The backup has latent failure modes** (guarded switch open, weight-on-wheels discrete
   stuck) that only a pre-flight test would find; none is built.
7. **Tail rotor drive failure**: since pull request #82 the flight software detects it in 0.30
   to 0.40 s, flies on the fin at speed and lands in autorotation by itself ([FHA.md](FHA.md)
   section 5; gap G13 closed). Its limits stay as hazards (gap G14): a failure in a hover between
   about 13 m and 280 m still ends in a hard landing or a crash, more than 5 m/s of tail wind on
   the landing track breaks the skids, there is no response in the DIRECT law, on the backup unit
   or to a stuck tail rotor control, and a false detection in the hover is a hazard of its own.
8. Found on the way and corrected: a short on the battery bus, which takes every actuator power
   stage off for 59 ms, made the first build of the backup engage with three healthy lanes.
9. Found on the way and corrected: RADALT FAIL was on for the whole of any cruise more than
   762 m above the ground, because the radar's "no computed data" above its range was taken as
   a failure. Since pull request #92 it is out of range at 600 m or more above the ground, and
   a failure is still found at any height (gap G15 closed).

The gaps are listed with what is proposed for each in
[verification-matrix.md](verification-matrix.md) section 2.
