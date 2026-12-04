# Setting up AZOS: what it needs to build and run

This page lists everything AZOS needs, in the order you need it: the simulator and the ground
station first (enough to fly and to run every test), then the AZOS app, then the optional Unreal
image generator and its keys. The versions are the ones the project is built and tested with;
the scripts named here are the ones that check or install each part.

## 1 The simulator, the ground station and the tests

| What | Version used | Notes |
|---|---|---|
| Windows | Windows 11 (64-bit) | The AZOS app and the Unreal IG are Windows only. The simulator and the tests also build on Linux (below) |
| C compiler | MinGW-w64 gcc 11.2.0 (`x86_64-w64-mingw32`) | Any MinGW-w64 or MSYS2 gcc with C99 should work; `gcc` must be on the PATH. Airborne code is built with `-Werror`, so a newer gcc may report a new warning |
| Make | GNU Make 4.3 | `make` on the PATH (the MinGW or MSYS2 one). It works from cmd, PowerShell or Git Bash (`Makefile` header) |
| Shell | Git Bash (Git for Windows, git 2.33 used) | for `tools/get_sdl3.sh`, `tools/make_release.sh`, `run.sh` and the CI steps |
| Python | 3.9 or later (3.9.6 used on Windows, 3.12.3 on Ubuntu) | **Standard library only: no packages to install.** Used by the tools (trace, coding rules, generators, scenario runner, terrain and airport builders) and by the AZOS app's starter. On Windows `python` must be the real interpreter, not the Store stub |
| Browser | Microsoft Edge or Google Chrome | the ground station (WebGL2 3D view, Web Audio, Gamepad API) and the AZOS app's windows |
| Game controller (optional) | PS5 DualSense; PS4 or Xbox controllers work | by USB or Bluetooth. Keyboard works without one |
| SDL3 (optional) | 3.4.20, MinGW development archive | for the simulator to read the controller itself and drive its rumble, triggers and lights. Not in the repository (`third_party/` is ignored by git): `sh tools/get_sdl3.sh` downloads `SDL3-devel-3.4.20-mingw.tar.gz` from the SDL GitHub release, checks its pinned SHA-256 and unpacks it into `third_party/SDL3` (needs `curl` or `wget`, `tar`, `sha256sum`, all in Git Bash). `make` finds it, links it and copies `SDL3.dll` next to `azos_sitl.exe`. Without it everything builds (`make nosdl` forces that) and the browser reads the controller |
| Disk | about 0.5 GB for the repository and one build | plus `terrain_cache/` (gitignored) for real terrain: about 105 MB for KLAX to KSFO, a few MB per airport |
| Network | none to build or test | at run time the ground station's 3D world streams imagery and elevation (Esri, AWS Terrain Tiles); `tools/build_terrain.py` downloads elevation tiles; the airport list is in the repository |

Build and test, from the repository folder:

```
make -j4                 # unit tests, scenario tests, vision evaluation and the simulator (build/)
make test                # the unit cases, then the closed-loop scenarios in parallel
make params-check        # the databases and generated files in step (also runs the tool tests)
make trace               # requirements traceability
python tools/check_rules.py --check     # coding rules: 0 findings
python tools/gen_glossary.py --check    # glossary in step with the sources
make counts              # rewrite the counts the documents quote (CI: refresh_counts.py --check)
```

`BUILD=build/dev` puts a build in another folder. The scenario runner uses CPUs - 1 processes
(`SCEN_JOBS=N` to change); the whole suite takes about 20 minutes on 3 processes.

**Linux or WSL** (as the CI's second job): Ubuntu 24.04 with gcc 13.3, GNU Make 4.3 and Python
3.12 (`sudo apt install build-essential python3`). The same `make` targets work; there is no SDL3,
no AZOS app and no Unreal IG. From Windows, a WSL build of a worktree:

```
MSYS_NO_PATHCONV=1 wsl -e sh -c "cd /mnt/d/<worktree> && make -j4 BUILD=build/wsl all && build/wsl/unit_tests"
```

**Continuous integration** (`.github/workflows/ci.yml`) runs on a self-hosted runner on the
developer's PC (labels `self-hosted, Windows, X64, azos`): one job builds and tests on Windows
with gcc 11.2, the other a clean `git archive` of the commit under WSL Ubuntu with gcc 13.3.
Each runs `make -j16 all` and then `tools/ci_tests.sh`, which runs side by side the database
checks (`gen_faults`, `gen_params`, `gen_func_names`, `gen_advice`, `gen_robustness`, the tool
tests), the unit tests, the scenario cases (`make scenarios`), the trace check, the coding rules,
the glossary check, the aural clip check and (Windows job) the check of the counts the documents
quote; it prints the output of each in its own block and a table of their results and times.
Pull requests from forks do not run there.
With one runner the jobs queue.

## 2 The AZOS app (Start menu, launcher, telemetry window)

Needs the build above, Python 3.9 or later with `pythonw.exe`, and Edge or Chrome.

```
powershell -ExecutionPolicy Bypass -File tools\app\install.ps1     # AZOS in the Start menu (current user)
powershell -ExecutionPolicy Bypass -File tools\app\uninstall.ps1   # remove it
```

`install.ps1` creates `AZOS.lnk` in the current user's Start menu: it runs
`tools\app\azos_app.pyw` with `pythonw` (found through `py -3` or `python`; `-Pythonw <path>`
gives another), needs no administrator rights and installs nothing else. Run it again after
moving the repository. Pin it by hand (Start > All > AZOS > right-click > Pin to taskbar).

The starter runs `make sitl` first when `make` is on the PATH, then starts the simulator hidden
with `--app` on the first free port from **8090 to 8099** (port 8080 is left to other programs;
`run.bat` still starts on 8080 or the next free one). The simulator's output goes to `logs\`.
The launcher's settings are kept in `groundstation/app_settings.json` (gitignored).

## 3 The Unreal image generator (optional)

| What | Version | Notes |
|---|---|---|
| Unreal Engine | 5.8, from the Epic Games Launcher | found through the launcher's record, the registry, `AZOS_UE_DIR` or `-EngineDir`; `run_ig.bat` and `build.ps1` also look in `D:\Epic Games\UE_5.8` |
| Visual Studio | Visual Studio 2022 or its Build Tools | workload "Desktop development with C++", MSVC v143, a Windows 10/11 SDK, and the ".NET Framework 4.8 SDK" component (the editor build needs it) |
| Cesium for Unreal | v2.31.0 | `setup.ps1` downloads `CesiumForUnreal-58-v2.31.0.zip` from the Cesium GitHub release into the project, unless the engine already has the plugin |
| GPU | DirectX 12 | the IG draws Cesium's terrain, buildings and imagery, volumetric clouds and the cockpit displays |
| Disk | about 70 GB in all | the engine about 31 GB, Visual Studio Build Tools and the SDK 10 to 20 GB; the project's large folders (Binaries, Intermediate, Saved, DerivedDataCache, the Cesium plugin and its tile cache) live in `D:\AzosIG\project`, about 18 GB after a few weeks of use; the engine's shared caches in `D:\AzosIG\DDC` and `D:\AzosIG\Zen` grow with use (under 1 GB here); the packaged IG in `D:\AzosIG\package` is about 1.6 GB |

```
powershell -ExecutionPolicy Bypass -File ig\unreal\setup.ps1   # once: Cesium for Unreal, compile, materials
powershell -ExecutionPolicy Bypass -File ig\unreal\build.ps1   # the packaged IG in D:\AzosIG\package
ig\unreal\run_ig.bat                                           # start it (the package, else the editor's game mode)
```

`setup.ps1` needs no administrator rights. It keeps the large folders on the work drive
(`-WorkDir`, default `D:\AzosIG`) and links them into the project with directory junctions;
`-Jobs 2` compiles with two processes on a computer short of memory. The AZOS launcher's FLY IN
UNREAL starts the packaged IG (or the editor's game mode) by itself. The IG listens for the
simulator's CIGI datagrams on UDP port 47100 (`-CigiPort=<n>`); the simulator connects with
`--ig 127.0.0.1:47100` or `ig connect 127.0.0.1:47100`.

## 4 Keys: `groundstation/local_config.json`

Everything runs without any key: the ground station's default world (SATELLITE: Esri imagery on
AWS Terrain Tiles) needs none, and the IG without a token draws flat ground. Two optional keys
give real scenery. They go in `groundstation/local_config.json`, which is **ignored by git and
must never be committed, pasted or shown**:

```json
{
  "igWorld": "cesium",
  "cesiumIonToken": "<your Cesium ion access token>",
  "googleMapTilesKey": "<your Google Map Tiles API key, optional>",
  "googleTilesMonthlyCap": 900,
  "googleTilesDailyCap": 100
}
```

| Field | What it is | Where to get it | Used by |
|---|---|---|---|
| `cesiumIonToken` | A Cesium ion access token | A free Community account at <https://ion.cesium.com>, then Access Tokens (the default token, or one with the assets of Cesium World Terrain, Bing Maps Aerial and Cesium OSM Buildings) | The Unreal IG's free world: terrain, aerial imagery and OpenStreetMap buildings |
| `googleMapTilesKey` | A Google Cloud API key with the Map Tiles API enabled | Google Cloud console: a project with a billing account, *APIs & Services > Library*: enable **Map Tiles API**, then *Credentials > Create credentials > API key*; restrict it to the Map Tiles API and, for the ground station, to `http://localhost:8080/*` and `http://localhost:8090/*` to `http://localhost:8099/*` | GOOGLE 3D in the ground station and `igWorld: "google"` in the IG (Photorealistic 3D Tiles). Optional and billed |
| `igWorld` | `"cesium"`, `"google"` or `"flat"` | - | The IG's world when started by hand (`run_ig.bat`); default `"cesium"` with a token, else `"flat"`. The AZOS launcher passes its own choice (`-AzosWorld=`) |
| `googleTilesMonthlyCap`, `googleTilesDailyCap` | Caps on Google 3D Tiles requests per UTC month (default 900) and per UTC day (default none); 0 turns GOOGLE 3D off | - | The ground station and the IG, which count every request in one shared file (`%LOCALAPPDATA%\AzosIG\google_tiles_usage.json`) |

The environment variables `AZOS_CESIUM_ION_TOKEN` and `AZOS_GOOGLE_MAP_TILES_KEY` take
precedence over the file. The IG gives the token and the key only to the actors it spawns,
never writes them into the Unreal project and replaces them with `<redacted>` in its log. In the
ground station a key can instead be pasted into the World card's KEY field (kept in that
browser's storage only). A browser-side key travels in the tile requests and can be seen in the
browser's network tools: the key's restrictions are what protect it.

**The free world is the default.** The launcher's SETTINGS chooses the scenery: free Cesium
(default) or Google 3D, which shows this month's Google tile requests against the cap. Google
bills the 3D Tiles per request (1,000 free a month, then about $6 per 1,000); the monthly cap of
900 keeps a month inside the free allowance, and at a cap the ground station falls back to
SATELLITE and the IG to flat ground with a message
([google-tiles-budget.md](design/google-tiles-budget.md)).

## 5 Ports and files at run time

| What | Where |
|---|---|
| Simulator web server (ground station, WebSocket, display pages) | TCP 8080 by default with `run.bat`/`run.sh` (or the next free port; `--port N` asks for one), 8090 to 8099 when started by the AZOS app |
| Unreal IG | UDP 47100 (CIGI) |
| Simulator NVM, fault logs, kept geo origin | `build/nvm/`, `build/geo_origin.cfg` by default (`--nvm DIR`) |
| App settings, app logs | `groundstation/app_settings.json`, `logs/` (both gitignored) |
| Terrain grids | `terrain_cache/` (gitignored; `--terrain DIR`) |
| Google tile counter | `%LOCALAPPDATA%\AzosIG\google_tiles_usage.json` |
