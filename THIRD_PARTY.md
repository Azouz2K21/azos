# Third-party code and data

Code and data in this repository that come from others, and the online services the ground
station uses at run time. Each feature keeps its rows in its own block.

<!-- BEGIN geo-world: real world (airports, terrain, imagery, 3D tiles) -->
## Real world (airports, terrain, imagery, 3D tiles)

Stored in the repository:

| Name | Version | Licence | URL | Use |
|---|---|---|---|---|
| OurAirports data (`airports.csv`, `runways.csv`) | snapshot of 2026-11-30 | Public domain | https://ourairports.com/data/ | `groundstation/data/airports.json.gz` (built by `tools/build_airports.py`): airport picker, `tools/build_terrain.py --airport` |
| 3DTilesRendererJS (`3d-tiles-renderer`) | 0.5.4 | Apache-2.0 (`groundstation/vendor/3d-tiles-renderer.LICENSE`) | https://github.com/NASA-AMMOS/3DTilesRendererJS | `groundstation/vendor/3d-tiles-renderer.min.js`: TilesRenderer, GoogleCloudAuthPlugin, GLTFExtensionsPlugin for Google 3D tiles |
| three.js add-ons (GLTFLoader, DRACOLoader, BufferGeometryUtils, Pass) | r170 | MIT (`groundstation/vendor/three.LICENSE`) | https://github.com/mrdoob/three.js | bundled in `3d-tiles-renderer.min.js` |
| Draco 3D decoder, glTF WebAssembly build | as shipped with three.js r170 | Apache-2.0 (`groundstation/vendor/draco/LICENSE`) | https://github.com/google/draco | `groundstation/vendor/draco/`: decodes Google 3D tile meshes |
| EGM96 geoid (1 degree grid taken from `us_nga_egm96_15.tif`) | PROJ-data 1.x | Public domain (NGA) | https://github.com/OSGeo/PROJ-data | `groundstation/js/world/egm96.js`: mean sea level to ellipsoid heights for Google 3D tiles |

Fetched at run time by the browser or by `tools/build_terrain.py` (nothing stored in the
repository; `terrain_cache/` is gitignored). Requests carry only tile coordinates.

| Name | Version | Licence / terms | URL | Use |
|---|---|---|---|---|
| Esri World Imagery | live service | Esri terms of use; attribution "Esri, Maxar, Earthstar Geographics, and the GIS User Community" shown on the 3D view | https://www.arcgis.com/home/item.html?id=10df2279f9684e4a9f6a7f08febac2a9 | SATELLITE world imagery |
| Terrain Tiles on AWS (Mapzen terrarium) | live service | Open data; attribution to the sources (SRTM, GMTED2010, ETOPO1, NED and others) shown on the 3D view | https://registry.opendata.aws/terrain-tiles/ | elevation of the SATELLITE world, ground height under the aircraft, `tools/build_terrain.py` grids for the simulator |
| Google Photorealistic 3D Tiles (Map Tiles API) | live service | Google Maps Platform terms; needs the user's own API key; Google attribution shown while its tiles are visible | https://developers.google.com/maps/documentation/tile/3d-tiles | GOOGLE 3D world |
<!-- END geo-world -->

<!-- BEGIN controller-feedback: native game controller and feedback -->
## Native game controller and feedback

Not stored in the repository: `tools/get_sdl3.sh` downloads the pinned release into
`third_party/SDL3/` (gitignored) and checks its SHA-256. The simulator builds without it.

| Name | Version | Licence | URL | Use |
|---|---|---|---|---|
| SDL3 (Simple DirectMedia Layer), MinGW development release | 3.4.20 | zlib (`third_party/SDL3/LICENSE.txt`, shipped as `SDL3-LICENSE.txt` in the Windows release) | https://github.com/libsdl-org/SDL | `sim/pad_native.c` (built with `AZOS_HAVE_SDL`): reads the controller without a window, rumble, DualSense adaptive triggers, lightbar, player and mute LEDs; `SDL3.dll` next to `azos_sitl.exe` |

Used as a reference only, no code taken:

| Name | Version | Licence | URL | Use |
|---|---|---|---|---|
| DualSense trigger effect notes (Nielk1, `TriggerEffectGenerator`) | - | MIT | https://gist.github.com/Nielk1 | byte layout of the trigger effect modes "feedback" (0x21) and "vibration" (0x26), written anew in `sim/pad_haptics.c` with the constants in `sim/pad_params.h` |
<!-- END controller-feedback -->

<!-- BEGIN graphics-audio: 3D view, sound, glTF export -->
## 3D view, sound and glTF export

Stored in the repository:

| Name | Version | Licence | URL | Use |
|---|---|---|---|---|
| three.js core (`groundstation/vendor/three.module.min.js`) | r170 | MIT (`groundstation/vendor/three.LICENSE`) | https://github.com/mrdoob/three.js | WebGL rendering of the ground station's 3D view |
| three.js addon Sky (`groundstation/vendor/three-addons/objects/Sky.js`) | r170 | MIT (`groundstation/vendor/three-addons/LICENSE`) | https://github.com/mrdoob/three.js/tree/r170/examples/jsm/objects | physically based (Preetham) sky |
| three.js addons EffectComposer, Pass, RenderPass, ShaderPass, MaskPass, OutputPass, UnrealBloomPass (`groundstation/vendor/three-addons/postprocessing/`) | r170 | MIT (same) | https://github.com/mrdoob/three.js/tree/r170/examples/jsm/postprocessing | HIGH quality: bloom |
| three.js addon shaders Copy, Output, LuminosityHighPass (`groundstation/vendor/three-addons/shaders/`) | r170 | MIT (same) | https://github.com/mrdoob/three.js/tree/r170/examples/jsm/shaders | used by the post-processing passes |
| three.js addon GLTFExporter (`groundstation/vendor/three-addons/exporters/GLTFExporter.js`) | r170 | MIT (same) | https://github.com/mrdoob/three.js/tree/r170/examples/jsm/exporters | writes the helicopter model as glTF (`tools/export_heli_glb.py`) |
| three.js, the parts used by the wiring guide (`tools/pi_copilot/wiring/lib.js`) | r170 | MIT (`groundstation/vendor/three.LICENSE`) | https://github.com/mrdoob/three.js | draws the 3D wiring guide of the Pi Copilot panel; minified into one file |

The add-on files in `groundstation/vendor/three-addons/` are unmodified except their `'three'`
import, rewritten to the vendored `three.module.min.js` with a relative path (no import map or
bundler is used). The sound is synthesized in the browser; no recordings are used.
<!-- END graphics-audio -->
<!-- BEGIN missions: automatic missions between airports -->
## Missions (MISSION tab)

The mission planner takes its airports and runways from the OurAirports data above
(`groundstation/js/airports.js`).

Fetched at run time by the browser (nothing stored in the repository). Requests carry only tile
coordinates.

| Name | Version | Licence / terms | URL | Use |
|---|---|---|---|---|
| OpenStreetMap standard tiles | live service | Map data ODbL, cartography CC BY-SA; OSMF tile usage policy; "© OpenStreetMap contributors" shown on the map | https://tile.openstreetmap.org | `groundstation/js/mission.js`: background map of the MISSION tab |
<!-- END missions -->

<!-- BEGIN unreal-ig: Unreal Engine image generator (ig/unreal) -->
## Unreal Engine image generator (ig/unreal)

Nothing below is stored in the repository: the user installs the engine, `ig/unreal/setup.ps1`
downloads the plugin, and the tiles are streamed with the user's own key.

| Component | Version | Licence | Used by | In the repository |
|---|---|---|---|---|
| Cesium for Unreal | v2.31.0 (UE 5.8 build) | Apache-2.0 | `ig/unreal/AzosIG` (georeference, Cesium ion and Google Photorealistic 3D Tiles, sun and sky); downloaded by `ig/unreal/setup.ps1` into `ig/unreal/AzosIG/Plugins/` (ignored by git) | No |
| Unreal Engine | 5.8 | Unreal Engine EULA (not open source) | `ig/unreal/AzosIG` is a project for it; installed by the user through the Epic Games Launcher | No |
| Google Photorealistic 3D Tiles | Map Tiles API | Google Maps Platform Terms of Service; attribution shown on screen | streamed at run time with the user's own key | No |
| Cesium World Terrain, Cesium OSM Buildings (ion assets 1, 96188) | Cesium ion service | Cesium ion Terms of Service (Community plan: non-commercial use); OSM Buildings data (c) OpenStreetMap contributors, ODbL; attribution shown on screen | streamed at run time with the user's own ion token | No |
| Bing Maps Aerial / Sentinel-2 cloudless imagery (ion assets 2, 3954) | Cesium ion service | Microsoft Bing Maps terms through Cesium ion / Sentinel-2 cloudless by EOX (CC BY-NC-SA 4.0, contains modified Copernicus Sentinel data); attribution shown on screen | streamed at run time with the user's own ion token | No |
<!-- END unreal-ig -->

<!-- BEGIN magnetic-model: World Magnetic Model -->
## World Magnetic Model

Stored in the repository:

| Name | Version | Licence | URL | Use |
|---|---|---|---|---|
| World Magnetic Model WMM2025 (NOAA/NCEI and BGS), coefficient file `WMM.COF` and the test values `WMM2025_TestValues.txt` | WMM2025, valid 2025.0 to 2030.0 | Public domain (US Government work) | https://www.ncei.noaa.gov/products/world-magnetic-model | coefficients in `params/sim_wmm.ini` (generated `sim/wmm_params.h`); `sim/wmm.c` implements the model after its technical report and the public-domain reference code (the Legendre recursion of `MAG_PcupLow`): the simulated magnetometer field and the GNSS magnetic variation; five test values in `tests/unit/test_noise.c` |
<!-- END magnetic-model -->
