# Known limits

*Part of the [AZOS](../README.md) documentation.*

AZOS is a demonstration, and these are the things it does not do, or does only in part, today.
Each gap of the safety assessment is listed with what is proposed for it in
[safety/verification-matrix.md](safety/verification-matrix.md) section 2.

**Flying and the flight computers**

- **Night sensing is the lidar alone.** From about 19:36 in the simulator's light the cameras'
  pictures fail their check and the obstacle lidar looks alone: to about 440 m for a 25 mm wire
  at night, less in rain and fog (137 m in fog of 300 m, when the lidar is left out and LIDAR FAIL
  comes). With the lidar off or failed at night, VISION FAIL comes on and only the uploaded
  obstacles are known. A seen wire is flown over 15 m above it, as any obstacle with a known top;
  by day the cameras still take steep ground for obstacles (the lidar does not); a vision
  computer that never sends a frame gives no caution. No radar for heavy weather; the Unreal
  image generator does not draw wires yet
  ([night-sensing.md](design/night-sensing.md) section 12).
- **The cameras look ahead only**, to about 400 m in clear air (330 m in rain). Rain can make
  false obstacles, which cost detours and holds, not safety. Flown by hand, the aircraft is not
  steered round a sensed obstacle; OBSTACLE AHEAD is the cue
  ([sensed-obstacles.md](design/sensed-obstacles.md) section 10).
- **The lane monitors miss slow drifts.** A wrong command that the three lanes agree on is cut off
  when it leaves the monitors' band; a drift slower than the trim (0.005 per second) or a frozen
  command stays inside it and is still the pilot's to find (gap G1, narrowed).
- **Engine control without the lanes** (gap G3, reduced): each engine has its own dual-channel
  engine control unit, which governs alone when the lanes are silent, and a hydromechanical
  reversion in its fuel metering unit, tested at every start. What is left: the reversion and
  the units' hardware are assumed, not a supplier's ([engine-control-units.md](design/engine-control-units.md)
  sections 9 and 11); the lanes still carry their old engine control law as a model of the engine,
  to be replaced by a small observer; and the units share one software (level A), answered only
  by the reversion.
- **Radar altimeter without a track.** When no radar altimeter tracks and neither the flight plan
  nor the ground last learned shows the aircraft at least 600 m up (no reference, or ground more
  than 162 m below it), the flight computers do not guess the height: HEIGHT INVALID comes on and
  AUTO LAND is not available until a radar tracks again; the crew lands by hand
  ([control-law-design.md](design/control-law-design.md), radar altimeter).
- **The rotor brake** is modelled on the rotor shaft only: its yaw reaction on the fuselage is
  left out, its torque and disc limits are assumed (EC175 figures), and the Unreal cockpit has no
  brake lever to show (the ENGINES tab shows it)
  ([control-law-design.md](design/control-law-design.md) section 8.7.1).
- **The lanes' obstacle map** holds at most 32 obstacles and a path of 48 points
  ([obstacle-avoidance.md](design/obstacle-avoidance.md) section 7).
- **Tail rotor drive failure** in a hover between about 13 m and 280 m still ends in a hard
  landing or a crash, and there is no response in the DIRECT law or on the backup unit (gap G14).
- **The backup control unit** has no attitude display of its own when the three lanes are lost
  (G2), latent failures that only a pre-flight test would find (G5, not built), and it shares the
  essential bus with lane C (G8). The motor control electronics' firmware is common to every
  channel and to the backup path (G4).
- **Common sensor errors.** A wrong value common to one sensor type passes the vote (G6).
- **The tests' pilot is a script**, not a person (G11); double and triple failures are flown only
  where the hazard assessment names them (G12).

**Software and process**

- It runs on a desktop computer through the host port, not on flight hardware: no memory
  protection unit, no worst-case execution time analysis, the same compiler for the lanes and the
  backup (G9). The tools are not qualified and nothing has had an independent review.
- <!--n:llr_untested-->244<!--/n--> of the <!--n:llr-->1695<!--/n--> low-level requirements are not
  named by a test (every high-level requirement is). Structural coverage was last measured on
  2026-12-01 and never for the backup unit, the lane monitors and the vision computer.
- <!--n:params_assumed-->1272<!--/n--> of the <!--n:params-->4734<!--/n--> parameters and the
  severity of <!--n:faults_assumed-->169<!--/n--> of the <!--n:faults-->460<!--/n--> fault codes are
  assumed: no document gives them ([assumed-data.md](design/assumed-data.md)).
- The AZOS app and the Unreal image generator are Windows only. GOOGLE 3D scenery is billed per
  tile request; AZOS caps it at 900 requests a month, inside Google's free 1,000.
