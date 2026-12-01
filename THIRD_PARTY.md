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
