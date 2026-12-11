# High-fidelity graphics: the Unreal Engine image generator

*Part of the [AZOS](../README.md) documentation. What to install: [SETUP.md](SETUP.md) section 3.*

An optional image generator (IG) in Unreal Engine 5.8 draws the helicopter over the real world:
Cesium World Terrain with aerial imagery and OpenStreetMap buildings (free), or Google
Photorealistic 3D Tiles (billed per tile). The simulator drives it over CIGI 3.3 on UDP
(`docs/icd/cigi-ig.md`): position and attitude at 60 Hz with rates for extrapolation, the
articulated rotor (hub, blade flap, lead-lag and feathering, swashplate, servos), cockpit
controls, lights, engines, sun, visibility, wind, cloud and rain. The IG answers each frame and
reports the terrain height under the aircraft, which is the simulator's ground: what is seen is
what is hit, and nothing that is drawn can be flown through (below). The IG has a cockpit view with mouse head look, chase, orbit, tower and free
views, sky atmosphere, volumetric clouds and fog, rain with wet surfaces, downwash dust, heat
haze, landing light and searchlight, a rotor disc instead of strobing blades and a procedural
rotor sound. Without a Cesium ion token or a Google key it shows a flat ground.

**What you need** (about 100 GB of disk): Unreal Engine 5.8 from the Epic Games Launcher;
Visual Studio 2022 or its Build Tools with "Desktop development with C++", MSVC v143, a
Windows 10/11 SDK and the ".NET Framework 4.8 SDK" component (the editor build needs it); a GPU
with DirectX 12. `setup.ps1` keeps the project's large folders (Cesium plugin, build output,
caches, about 12 GB) in `D:\AzosIG\project` and links them into the project, and points the
engine's shader and derived-data caches (Zen) at `D:\AzosIG\Zen` and `D:\AzosIG\DDC` instead of
`%LOCALAPPDATA%` (for its own runs and `run_ig.bat`/`build.ps1`). `run_ig.bat` also starts the IG
with `-userdir=D:\AzosIG\project`, so Cesium's request cache (`cesium-request-cache.sqlite`, next
to the project otherwise) and the web browser's cache (`%LOCALAPPDATA%\UnrealEngine\AzosIG`
otherwise) stay on that drive too. `-WorkDir` chooses another place; `-Jobs 2` compiles with two
processes at a time on a computer short of memory.

**The world** is chosen by `"igWorld"` in `groundstation/local_config.json` (ignored by git), or
`-AzosWorld=` on the IG's command line:

| `igWorld` | World | Needs |
|---|---|---|
| `"cesium"` (default with a token) | Cesium World Terrain, Bing Maps Aerial imagery (Sentinel-2 if Bing is refused), Cesium OSM Buildings | a free [Cesium ion](https://ion.cesium.com) account (Community plan) and its access token in `"cesiumIonToken"` |
| `"google"` | Google Photorealistic 3D Tiles | a Google Cloud API key with the Map Tiles API in `"googleMapTilesKey"`; billed per tile (below) |
| `"flat"` (default without a token) | flat ground at the origin's elevation | nothing |

```json
{"igWorld": "cesium", "cesiumIonToken": "YOUR-ION-TOKEN", "googleMapTilesKey": "YOUR-KEY"}
```

The environment variables `AZOS_CESIUM_ION_TOKEN` and `AZOS_GOOGLE_MAP_TILES_KEY` take
precedence over the file. The token and the key are read when the IG starts and given only to the
actors it spawns: they are never written into the Unreal project (do not use the editor's
"Connect to Cesium ion"), never logged and never shown. Cesium and Unreal's HTTP module do write
request URLs into the log, so a filter in front of the IG's log file (`D:\AzosIG\project\Saved\Logs`)
and console window replaces the token, the key and any `access_token=` or `key=` URL value with
`<redacted>` in every line; the log says "Log redaction: on" with a self-test at start
(`ig/unreal/AzosIG/Source/AzosIG/Private/AzosLogRedaction.h`). Each provider's attribution
(Cesium ion, Microsoft Bing, OpenStreetMap contributors, Google) is shown at the bottom of the
picture.

**Google bills the 3D Tiles per request** (1,000 free a month, then about $6 per 1,000). The IG
counts every request it makes to `tile.googleapis.com` in the same file as the ground station
(`%LOCALAPPDATA%\AzosIG\google_tiles_usage.json`), under the same caps in `local_config.json`,
and shows the count at the bottom of the picture, above Google's attribution; at a cap it stops
the tiles and shows the flat ground with a message. See [Google 3D budget](flying.md#real-world) and
[design/google-tiles-budget.md](design/google-tiles-budget.md). One view along the
ground with Cesium's default settings takes over 1,000 requests, so the IG loads Google's tiles
with a low-tile profile (coarser detail, no preloading, nothing beyond 4 km; `Google*` keys in
`ig/unreal/AzosIG/Config/DefaultGame.ini`), and `-AzosFrozenView` loads tiles only for requested
pictures. For a test, `-GoogleTilesMonthlyCap=<n>` / `-GoogleTilesDailyCap=<n>` on the IG's
command line override the caps.

**The helicopter** is the ground station's model, read when the IG starts from
`assets/models/azos_heli.glb` (`python tools/export_heli_glb.py` writes it; a packaged IG reads
`AzosIG/Models/azos_heli.glb` next to its executable, `-AzosModel=<file>` another file). A small
reader in the IG keeps the file's node tree and pivots, so the rotor head, swashplate, pitch links,
blades, servos, fenestron, skids, cockpit controls and lamps move as `docs/design/heli-model.md`
describes. Without the file the IG draws a simple placeholder (also `-AzosModel=none`).

**The cockpit displays** are the simulator's own display pages (`display.html?d=pfd|nd|eng|cas`,
`docs/icd/ground-station-protocol.md`) on the model's `SCREEN_*` surfaces: one off-screen browser
per page (Unreal's Web Browser plugin, Chromium Embedded), drawn into a texture 30 times a second
at the page's own size (PFD 640 x 480, the others 512 x 384) and shown as a lit screen under a
slightly reflective glass; the standby shows the PFD's picture. The pages come from the
simulator's web server at the CIGI host's address, on the port the simulator gives over CIGI
(whatever `--port` it was started with; `-AzosDisplayPort=<n>` or `DisplayPort` in
`DefaultGame.ini` sets one instead). The IG asks for a page over HTTP first and shows it only when
it is the AZOS display page (title `AZOS display`), so another web server on that port (a WSL
port forward, say) leaves the screens dark. Without the simulator the screens stay dark and the IG
asks again every 5 s; they are redrawn only while
the camera is near the cockpit, and `-AzosDisplays=0` turns them off. The IG's cockpit view is
the ground station's: it rests straight ahead and 12 deg down with a 64 deg vertical field of view
(96 deg horizontal at 16:9), and P, the controller's D-pad left or `ig glance` glance at the panel,
15 deg left and 24 deg down, with all five displays in view, and back. The simulator sends the
look over CIGI, and `tools/check_rules.py --check` keeps it equal to the ground station's.

```
powershell -ExecutionPolicy Bypass -File ig\unreal\setup.ps1   # Cesium for Unreal, compile, materials
ig\unreal\run_ig.bat                                           # the IG (editor game mode or packaged)
azos_sitl --ig 127.0.0.1:47100                                 # or "ig connect 127.0.0.1:47100"
powershell -ExecutionPolicy Bypass -File ig\unreal\build.ps1   # optional: standalone build in D:\AzosIG\package
```

In the IG: Esc (or the controller's OPTIONS) opens the menu and pauses the simulation: Resume,
View, Engines, Autopilot, Controls and help, Advice of the alerts, Open telemetry window, Open
ground station, Sound and volume, Show status text, Show route, Vision camera, Quit
(mouse, arrows and Enter, or the controller's D-pad, cross and circle). Quit gives the pause back,
as closing the menu does; so does an IG that closes or stays silent for 10 s with its menu open.
Paused outside the menu (the ground station's PAUSE), the IG shows "SIMULATION PAUSED" with the
simulator's web port and PID, the same as the ground station's top bar (SIM). The IG follows one
simulator at a time: another one sending meanwhile is ignored and named on the picture; on one
computer the simulator pointed at the IG last takes it from the other
([gs-ig-sync.md](design/gs-ig-sync.md)). Keys: 1 cockpit, 2 chase,
3 orbit, 4 tower, 5 free, 0 back to the simulator's view, mouse to look, wheel to zoom, P glance
at the panel (cockpit), C back to the resting look, WASD/QE to fly the free camera, M acknowledge
the warning or caution, I the vision camera's picture (also the controller's R3), H status text
(hidden by default). The controller's R1 steps through cockpit, chase, orbit and tower; R1 held
with the right stick looks round ([controller.md](controller.md)). The IG draws the
FMS's route in the scene (white legs, the active leg magenta, a way round an obstacle amber; Show
route in the menu, on by default), and I or R3 shows what the aircraft's vision camera sees, with
the boxes of the obstacles the vision computer reports, in a picture at the bottom right
(`docs/icd/cigi-ig.md`, "Route" and "Vision camera";
pictures [before](images/ig-route-camera-before.jpg) and
[after](images/ig-route-camera-after.jpg)). Warnings and cautions are spoken in the IG while
it is connected with its sound on, else in the ground station. The simulator's ground contact follows
the terrain the IG draws (`docs/icd/cigi-ig.md`, "Ground contact"). `-AzosMonitor=<n>` (or
`Monitor` in `DefaultGame.ini`) puts the IG borderless full screen on monitor n (numbered as the
AZOS app numbers them, by their Windows device names; the IG log lists them); without `-log` the
IG has no console window and logs to `Saved\Logs\AzosIG.log`. The ground station shows the link on its
top bar and an IG card with view buttons on the WEATHER / SIM
tab; `ig view`, `ig light`, `ig search`, `ig origin`, `ig date` and `hot` control it from the
simulator's command line. The IG's origin follows `geo origin`; `ig origin` overrides it until
the geo origin changes again. `python tools/mock_cigi_ig.py --check` tests the simulator's side of
the link without the engine.

**Nothing you can see can be flown through** (`docs/icd/cigi-ig.md`, "Solid scenery"). The
buildings of the Cesium world are solid: when any part of the helicopter (fuselage, tail boom,
fin, skids, main or tail rotor) touches one, the flight ends as a collision, with the same
COLLISION banner and resets as an obstacle hit (`Collision: main rotor with a building`). A roof
is no landing place. The main rotor against a slope the IG draws is a collision too, and an
aircraft that gets under the drawn terrain in the air ends as `Ground impact`; the IG never draws
the helicopter under its terrain, not even for the frames this takes against a cliff. Where the
scenery has not loaded (a network fault leaves a hole), the IG draws a flat ground at the
simulator's height and says so for as long as it lasts. The simulator decides; the IG only reports
(`ig collide off` turns it off). `ig/unreal/tests/solid_trials.py` tries to break all of this with
the real IG and prints what happened.

**The start is always in the clear.** Starting at an airport never puts the aircraft on the
airport's reference point (at KLAX that is among the terminals): it stands on a helipad, or on the
low end of the longest runway, facing along it. After every start, reset or change of location the
IG shows "Loading scenery" until the terrain and the buildings there are loaded and it has checked
the spot (no roof overhead, nothing within the rotor disc and 3 m, even ground); a start in or
against a building is moved to the nearest clear spot, with a note that says how far. The
simulation waits meanwhile: a second or two at a place seen before, up to 25 s at a new one
(`ig spot off` turns the check off).

**A crash is unmistakable.** An impact sound, a jolt and a flash, then the crash screen over the
frozen view: CRASHED or COLLISION, the simulator's reason in words, and four choices for the
controller, the keyboard or the mouse: Fly again from here, Fly again from the start location,
Change location, Menu. A reset from the ground station closes it as well.

![The IG's crash screen after a collision with a building](images/ig-crash-screen.png)

**The menu flies the aircraft too** (`docs/icd/cigi-ig.md`, "Pilot aids"). At the first picture
a note says where to look: "OPTIONS / Esc: menu and help" (8 s). The menu has, besides the view,
sound and windows: **Engines** (right or Enter: both engine control switches a step up, OFF, IDLE,
FLY; left: a step down, on the ground only; the row shows the engines' state in the same words as
the notes, OFF, STARTING, IDLE, FLY), **Autopilot** (a page with HOVER, ALT, HDG, SPD, AUTO T/O,
AUTO LAND, the loaded mission and All off: each turns on or off as its panel button does, the
engaged ones say ON, and the flight resumes), **Controls and help** (the help card over the
picture, as F1 in a window) and **Advice of the alerts** on or off. The cockpit's engine control
switches turn to where they are (OFF, IDLE, FLY), whoever moved them, and the MASTER WARNING
(flashing) and MASTER CAUTION lamps above the PFD light as the annunciators do. The simulator's overlay
page (`overlay.html?ig=1`: the advice of the newest alert, the state notes, the help card) is
drawn over the picture in every view; `-AzosOverlay=0` turns it off.

![The IG's menu with the pilot aids rows](images/ig-menu-aids.png)

![The autopilot page of the IG's menu](images/ig-menu-autopilot.png)

![Cockpit view after a flight computer lane stopped: the MASTER CAUTION lamp lit above the PFD and the overlay's advice card (why, what to do) over the picture](images/ig-cockpit-caution-advice.png)

![Scenery that failed to load: flat ground at the simulator's height, and a note while it lasts](images/ig-scenery-not-loaded.png)

![The IG's menu over the chase view, in a hover at Seattle-Tacoma: the simulation paused](images/ig-menu.png)

![The IG's cockpit view glancing at the panel after an engine 1 flame-out in a hover: MASTER WARNING and MASTER CAUTION lit above the PFD, ENG 1 FAIL on the CAS display (spoken until acknowledged) and its advice card over the picture](images/ig-cockpit-cas.png)
