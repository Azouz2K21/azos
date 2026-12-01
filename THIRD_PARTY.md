# Third-party code and data

Code and data in this repository that come from others, and the online services the ground
station uses at run time. Each feature keeps its rows in its own block.

<!-- BEGIN missions: automatic missions between airports -->
## Missions (MISSION tab)

Stored in the repository:

| Name | Version | Licence | URL | Use |
|---|---|---|---|---|
| OurAirports data (`airports.csv`, `runways.csv`) | snapshot of 2026-11-30 | Public domain | https://ourairports.com/data/ | `groundstation/js/airports.js`: the 11 airports of the mission planner (feet converted to metres) |

Fetched at run time by the browser (nothing stored in the repository). Requests carry only tile
coordinates.

| Name | Version | Licence / terms | URL | Use |
|---|---|---|---|---|
| OpenStreetMap standard tiles | live service | Map data ODbL, cartography CC BY-SA; OSMF tile usage policy; "© OpenStreetMap contributors" shown on the map | https://tile.openstreetmap.org | `groundstation/js/mission.js`: background map of the MISSION tab |
<!-- END missions -->
