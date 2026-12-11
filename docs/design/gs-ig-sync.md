# The ground station and the IG show the same flight

*Part of the [AZOS design notes](README.md). Test equipment: not airborne software.*

The browser ground station (2D map, 3D view, PFD, charts) and the Unreal IG are two pictures of
one simulator. They must show the same aircraft, at the same place, attitude, height above the
ground and time. This note lists what made them differ, what was changed, the requirements that
hold it, and the comparison that checks it (`tools/gs_ig_compare.py`).

## 1 What made them differ

Each cause was reproduced with `tools/gs_ig_compare.py` against the simulator before the change
(mock IG on UDP 47150, simulator on port 8150, a cruise 450 km from the geo origin with two
turns, the IG's terrain 60 m above the simulator's own).

| # | Cause | Seen before the change |
|---|---|---|
| 1 | Two simulators fed one IG. The AZOS app starts a simulator on the first free port 8090-8099; one left from an earlier session (frozen, paused) stayed alive, and the IG took every host's datagrams. | two hosts interleaved: 240 jumps of more than 100 m between the IG's messages in 2 s; each ground station showed its own flight |
| 2 | Quitting the IG from its menu left the simulation paused (the menu's pause was kept on purpose), and nothing on the IG's picture or the ground station's view said so. An IG killed or hung with its menu open did the same. | "the simulation stays paused" after Quit; still paused 12 s after the IG went silent |
| 3 | The ground. The simulator flies on the IG's terrain (HOT answers) but dropped it after 1 s without a Start of Frame: an IG stalling while it loads moved the ground under the aircraft. The 3D view learned the simulator's ground only on the skids: an aircraft started in the air, or flying over terrain the ground station draws differently, was drawn at the wrong height. | ground 41.7 m off the IG's terrain within 3 s of silence; 3D view off by the IG's ground (60 m here), no `sim.ground` signal |
| 4 | Heading. The IG gets the true heading, `sim.psi` + the grid convergence; the mission map turned its symbol by `sim.psi`. | 3.49 deg at 450 km |
| 5 | Time. The IG Control timestamp counted from the simulator's process start, the ground station's SIM T from the last reset. | 0.79 s apart |
| 6 | Precision. Signal values went out with six significant digits: positions 100-999 km from the origin to 1 m, beyond 1000 km to 10 m. | 1.3 m between the IG's position and the ground station's |
| 7 | Identity. Nothing told which simulator a picture came from. | web server component without the PID |

What already agreed and is kept: the projection (`sim/ig_geo.c` = `groundstation/js/geo.js`),
the MSL altitude (origin elevation + `sim.alt`, worst 0.01 m), pitch and roll (to the sample
rate), the IG's height above its terrain = `sim.agl` while it answers.

## 2 What was changed

- **One simulator per IG.** A simulator that opens a link to an IG binds the IG's owner port
  `127.0.0.1:<IG port + 1000>` exclusively; a newcomer asks the holder to let go
  (`AZOS-IG-RELEASE <port> <pid> <IG address> <IG port>`), the holder closes its link and reports
  `status.ig.taken_by`.
  The IG itself follows one host at a time (another host is taken after 1 s of silence) and names
  an ignored one on the picture. The ground station shows "IG NOT FED BY THIS SIMULATOR" with OPEN
  THAT ONE and TAKE IT BACK ([cigi-ig.md](../icd/cigi-ig.md#one-simulator-per-ig)).
- **No orphans.** A simulator started by the AZOS app quits after 120 s with no window, no ground
  station and no IG (`APP_ORPHAN_QUIT_S`).
- **No silent pause.** The menu's pause is given back on Quit, on the link's close and after 10 s
  of silence with the menu open (`IG_MENU_RELEASE_S`). `status.pause.by` names who paused; the
  ground station shows a PAUSED banner with the reason and RESUME; the IG shows "SIMULATION
  PAUSED" whenever the simulation is paused outside its menu.
- **One ground.** The IG's ground correction is held while the IG is silent and dropped only when
  the link closes. The new signal `sim.ground` is the ground under the aircraft; the 3D view draws
  the aircraft at `sim.alt - sim.ground` above its own drawn ground, in the air and on the skids
  (without the signal, from an older simulator, it keeps the old fit on the skids).
- **True heading on the map.** `geo.gridConvergence(n, e)` (as `ig_geo_grid_convergence`); the
  PFD keeps `sim.psi`, the heading of the flat frame the autopilot flies.
- **One clock.** The IG Control timestamp is the simulation time since the last reset, the
  ground station's SIM T; the IG shows it with the simulator's web port and PID.
- **Precision.** Values from 100000 up go out with two decimals.

## 3 Requirements (test equipment)

| ID | Requirement | Verified by |
|---|---|---|
| TE-SYNC-001 | The IG's ownship position shall equal geo.js(`sim.pos_n`, `sim.pos_e`) at the same simulation time within 0.2 m, its altitude origin elevation + `sim.alt` within 0.5 m, its pitch and roll `sim.theta` and `sim.phi` within 0.5 deg. | `gs_ig_compare.py` flight |
| TE-SYNC-002 | The IG's yaw and the mission map's aircraft symbol shall both be `sim.psi` + the grid convergence at the aircraft, within 0.5 deg and 0.1 deg. | `gs_ig_compare.py` flight, browser |
| TE-SYNC-003 | The IG Control timestamp shall be the simulation time since the last reset, the clock of the ground station's frames. | unit `frame content`, `gs_ig_compare.py` flight |
| TE-SYNC-004 | The simulator shall send `sim.ground`, the ground it flies on under the aircraft; the 3D view shall draw the aircraft that high above its own drawn ground within 0.05 m, in the air and on the ground. | `gs_ig_compare.py` flight, browser |
| TE-SYNC-005 | The IG's ground correction shall be held while the IG is silent and the link is open. | unit `silent IG`, `gs_ig_compare.py` silence |
| TE-SYNC-006 | The pause made by the IG's menu shall be given back when the IG quits from its menu, when the link closes and when the IG has been silent for `IG_MENU_RELEASE_S` with its menu open. | unit `IG state`, `silent IG`, `gs_ig_compare.py` quit, lost |
| TE-SYNC-007 | The status shall name who paused the simulation (`pause.by`); the ground station shall show PAUSED with it and a RESUME button; the IG shall show SIMULATION PAUSED while paused outside its menu. | `gs_ig_compare.py` quit, browser; IG by inspection |
| TE-SYNC-008 | On one computer only one simulator shall feed an IG: the last one pointed at it; the other shall close its link and report the new one's port and PID; a holder that does not answer shall be overridden after `IG_OWNER_WAIT_S`. | unit `one simulator per IG`, `gs_ig_compare.py` two, browser |
| TE-SYNC-009 | The IG shall follow one host at a time and name another host that sends meanwhile. | `gs_ig_compare.py` real_ig (the packaged IG) |
| TE-SYNC-010 | The IG and the ground station shall show the simulator's web port and PID. | `gs_ig_compare.py` flight (web server component), browser |
| TE-SYNC-011 | A simulator started by the AZOS app shall quit after `APP_ORPHAN_QUIT_S` with no window, no ground station and no IG. | unit `app simulator nobody watches` |

## 4 The comparison

```
python tools/gs_ig_compare.py                      # flight, silence, quit, lost, two (ports 8150-8151, UDP 47150)
python tools/gs_ig_compare.py --only flight,browser --shots <folder>   # with the ground station in headless Edge or Chrome
python tools/gs_ig_compare.py --only real_ig --ig-exe <package>\Windows\AzosIG.exe   # the packaged IG, offscreen, on UDP 47160
```

It starts its own simulators (`--port`, `--exe`) and a mock IG (`tools/mock_cigi_ig.py`) whose
terrain is `--ridge` (60 m) above the mock's synthetic terrain, records every CIGI message and
every ground station frame, and compares them at the same simulation time. With `browser` it
opens the ground station page of the first simulator headless (its own browser profile) and reads
the 3D view, the mission map and the banners from the page. With `real_ig` it starts the packaged
IG offscreen (its own user folder), connects the simulator and sends IG Control from a second host
that ignores the owner port, as an older simulator would. `--json` writes the results.
