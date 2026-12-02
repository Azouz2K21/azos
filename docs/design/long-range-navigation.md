# Long-range navigation and routes

This note explains how the flight computers navigate and fly a route of any length: what a
position is, the frames in which metres exist, the error of each step with its measured value,
and the limits that are left. The requirements are HLR-FCS-250 to HLR-FCS-255 in
[SRS-HLR.md](../do178c/SRS-HLR.md); the code is `apps/fcs/src/fcs_geo.c` (positions and frames),
`fcs_nav.c` (navigation), `fcs_fms.c` and `fcs_fms_path.c` (routes); the constants are in
`params/fcs_geo.ini`, `fcs_nav.ini` and `fcs_fms.ini` ([parameters.md](parameters.md)).

## 1 Why

Until this change every position on board was a pair of single-precision metres north and east
of one origin: the GNSS driver projected the receiver's latitude and longitude about a fixed
point, the route was uploaded in those metres, and the flight management refused a waypoint more
than 200 km from the origin (`FMS_POS_MAX`). Los Angeles to San Francisco (543 km between the
airports' reference points) could not be flown. A plane fixed at the departure has two faults
that grow with distance: it is stretched (a tangent plane 543 km from its centre is 0.12 % too
wide across the line from the centre, and its north is 2.3° from true north there), and a float
loses resolution (6 cm at 543 km, 0.5 m at 5000 km).

Now a position is a WGS-84 latitude and longitude kept as integers, and metres are computed only
from differences, in frames that are centred where they are used. Nothing on board refers to the
place the flight started from.

## 2 Positions

A position (`hal_geo_t`) is two **position codes**: 32-bit two's-complement integers of
π / 2³¹ rad each, north and east positive. This is the code of the GNSS position labels
([avionics-buses.md](../icd/avionics-buses.md) section 2), so the receiver's fix reaches the
navigation without a conversion.

| Property | Value |
|---|---|
| One latitude code | 9.3 mm |
| One longitude code | 9.3 mm × cos(latitude): 7.7 mm at 34° N |
| Range | ±90° of latitude, ±180° of longitude; a longitude difference wraps by itself at 180° (`fcs_geo_diff`) |
| Latitudes used | within 89° of the equator (`GEO_LAT_MAX`): nearer a pole the metres of a longitude code vanish |

Positions are held as codes wherever they are kept, compared, voted or sent:

| Position | Where | Form |
|---|---|---|
| GNSS fix | labels 110/120 and 111/121 → `hal_gnss_t.pos` → CCDL sensor message → vote | codes; voted in metres from the navigation anchor |
| Navigation position | `fcs_nav_t.pos` | codes (anchor plus the filter's estimate) |
| Position-hold reference | `fcs_p0_t.pos_ref`, CCDL command message | codes; equalised as a position (`fcs_geo_vote`) |
| Selected waypoint (NAV) | cockpit → CCDL sensor message → vote | codes; voted in metres from one lane's waypoint |
| Route waypoints, reference point | route segments → `hal_route_t` | codes, altitudes in cm, speeds in cm/s, under the route CRC |
| Path points (route and avoidance points) | `fcs_fms_t.gpt` | codes |

The CCDL layout version is 4: the GNSS position, the selected waypoint and the position-hold
reference changed from single-precision metres to codes (same sizes, 252 and 172 bytes).

## 3 Navigation: an anchor that follows the aircraft

The horizontal filter (`fcs_nav.c`, [noise-models.md](noise-models.md) section 4) is unchanged:
it integrates the inertial acceleration and corrects toward the GNSS position and velocity. Its
position estimate is in metres north and east of the **navigation anchor**, a position that
follows the aircraft:

- The anchor takes the first valid receiver's position (`fcs_nav_anchor`).
- Metres from the anchor are code differences times the metres of a code there:
  north = *R* Δφ, east = *R* cos φ_a Δλ, with *R* the Gaussian radius of curvature at the anchor
  (`fcs_geo_scale`). The three receivers' positions are voted in these metres, with the
  20 m miscompare threshold as before.
- When the estimate is more than 500 m north, south, east or west of the anchor
  (`FNP_ANCHOR_D`), the anchor moves by the whole number of codes nearest to the estimate and
  the same metres are taken off the estimate and off the delayed estimates (`anchor_follow`).
- The navigation position is the anchor plus the estimate, rounded to a code.

Within 500 m the plane differs from the sphere by 500 × 500 × tan φ / *R*: 3 cm at 35°, 11 cm at
70°. The estimate itself is below 1 km, so single precision resolves 0.03 mm, at any distance
from anywhere. Position hold measures its error with `fcs_nav_delta` (reference minus anchor,
minus the estimate), so the part of the estimate finer than a code is kept. The lanes may hold
different anchors (a lane restarted in flight takes its own); nothing that depends on an anchor
is sent to another lane.

The receiver gives the velocity along true north and east and the AHRS a true heading, so
velocity, heading and wind need no frame.

## 4 Frames

Where a distance or a direction is needed, a **frame** (`fcs_frame_t`) is centred on a
position: the azimuthal-equidistant projection about the centre, on the sphere of the Gaussian
radius of curvature of WGS-84 at the centre, *R* = *b* / (1 − *e*² sin² φ₀). In such a frame
the distance and the true bearing from the centre are exact on that sphere, and every great
circle through the centre is a straight line. The simulator's flat world and the ground station
use the same projection about the simulator's origin (`sim/ig_geo.c`,
`groundstation/js/geo.js`).

A frame point is computed from the code differences Δφ and Δλ (exact integers before they
become radians), never from differences of functions of whole angles (`geo_arc`):

- toward the point at the centre: (sin Δφ + 2 sin φ₀ cos φ sin²(Δλ/2), sin Δλ cos φ), a vector
  along the true bearing whose length is sin *c*;
- the same direction of travel at the point: (sin Δφ − 2 sin φ cos φ₀ sin²(Δλ/2),
  sin Δλ cos φ₀);
- *c* = 2 atan2(√*a*, √(1 − *a*)) with *a* = sin²(Δφ/2) + cos φ₀ cos φ sin²(Δλ/2).

The coordinates are *R c* along the first vector. The two vectors give the map of a velocity at
the point (`fcs_fix_vel`): the part along the great circle keeps its length, the part across it
is multiplied by *c* / sin *c*, and the frame's north is turned from true north at the point by
the convergence of the meridians. The inverse (`fcs_frame_geo`) finds the latitude by four
Newton steps of 2 cos(φ₀ + *x*/2) sin(*x*/2) = cos φ₀ sin *c* cos θ − 2 sin φ₀ sin²(*c*/2) and
the longitude from atan2(sin θ sin *c*, cos φ₀ cos *c* − sin φ₀ sin *c* cos θ).

The flight management uses two frames:

- **The frame of the route's reference point** (`fcs_fms_t.uf`). The route carries a reference
  point (the departure: the simulator's origin). The obstacle list is in this frame by
  definition, and the path planner, the obstacle proximity monitor and the path in the telemetry
  work in it, as before.
- **The flight frame** (`fcs_fms_t.lf`): centred on the active path point (the end of the leg
  being flown) and written in the coordinates of the route there (`fcs_frame_align`: the centre
  gets the coordinates it has in the route's frame, and the axes are turned to that frame's
  axes at the centre). Each step maps the aircraft's position and velocity into it
  (`flight_frame`) and the low-speed velocity and heading commands back to true north and east.
  When the active point changes, every path point and the start of the leg are projected again
  from their positions (`reframe`); a turn centre or a re-entry fix in use is carried over
  through its position.

So a leg of any length is the great circle to its end, the distance to go is the true distance,
and the geometry round the waypoint the aircraft is steering to (the turn, the approach, the
landing point) is undistorted, whatever the length of the route. For a route of a few tens of
kilometres the two frames give the same numbers (0.4 m apart 20 km from the centre of a frame
28 km from the reference point), so the coordinates in the telemetry and in the tests are those
of the route as before.

## 5 Error budget

Measured by `tests/unit/test_geo.c` against a double-precision reference written from the
textbook formulas (8 frame centres from 55° S to 78° N, including the equator at Greenwich and
the date line; 72 bearings each). The values are the larger of the two hosts of the tests
(MinGW gcc 11 on Windows, gcc 13 with glibc on Linux): their single-precision sine and cosine
differ in the last bit.

| Source | Size | Where it shows |
|---|---|---|
| Position code | 9.3 mm (rounding ±4.7 mm) | every stored position |
| Frame point (`fcs_frame_fix`), single precision | 0.8 mm at 3 km, 1.5 cm at 50 km, 8 cm at 250 km, **0.12 m at 542 km**, 0.30 m at 1000 km, 0.49 m at 2000 km, 1.4 m at 4000 km | the aircraft and the path points in a frame |
| Position of a frame point (`fcs_frame_geo`) | 6 mm within 3 km, 1.6 cm at 50 km, 0.18 m at 542 km, 0.63 m at 2000 km, 2.6 m at 4000 km | avoidance points, a re-entry fix carried to a new frame |
| Single-precision coordinate | 0.06 m at 542 km, 0.25 m from 2097 km to 4194 km | coordinates of the route far from its reference point |
| Navigation anchor plane | 3 cm at 35°, 11 cm at 70° of latitude | the filter's metres; cancels between the receiver and the estimate |
| Velocity map | 2 × 10⁻⁵ of the speed (1.5 mm/s at 75 m/s) | velocity in the flight frame |
| Great circle as a straight leg | 0.08 m over KLAX to KSFO | cross-track on a 543 km leg |
| Navigation filter in steady flight | 0.10 m at 75 m/s (unchanged) | position against the receiver |
| Earth model: sphere of the Gaussian radius, not the ellipsoid | within a frame, north distances up to 0.34 % long and east distances 0.34 % short (0.22 % at 35°): 6.7 m at 3 km from the centre, nothing at the centre | the final approach fix as seen from the landing point; leg lengths and time to go |

**Worst-case position error at 542 km from the frame centre: 0.12 m (frame arithmetic) + 0.06 m
(single-precision coordinate) + 0.005 m (code), 0.19 m in all**, against a GNSS error of about
2 m (95 %). At the end of the leg, where the aircraft arrives, the frame centre is the waypoint
and the error is that of the code.

**The three lanes.** Navigation, guidance and the flight management are the same
single-precision code in lanes A, B and C, fed by the same voted sensors: the position error
above is the same in each lane, and the lanes compute the same commands (difference 0 in the
mission flown 406 km from the reference point, `tests/scenarios/test_missions.c`). The
dissimilar control laws are below them: `fcs_claw_in_t` carries attitudes, body rates, the
vertical speed and their commands, the rotor speed and the inceptors, and no position, altitude
or distance. Lane B's Q16.16 (±32768 with 1.5 × 10⁻⁵ resolution) and lane C's state-space form
therefore see the same ranges whatever the length of the route (attitudes within ±π rad,
rates of a few rad/s, vertical speed within ±20 m/s), and the output vote thresholds are
untouched. Between lanes, positions cross the CCDL as codes: the GNSS vote compares them in
metres from the receiving lane's anchor with the 20 m threshold (`VOT_THR_GNSS_POS`), the
selected waypoint with 5 m (`VOT_THR_SEL_WP`).

The Earth model is the one item that a real aircraft would notice: the simulator's Earth is the
same sphere as the lanes' (its origin's Gaussian radius; the lanes use the radius at each frame
centre, 0.04 % apart between Los Angeles and San Francisco), so the 0.34 % does not show in the
simulator. Replacing *R* by the meridian and prime-vertical radii per axis would remove it; it
is listed as a follow-up.

## 6 Limits that are left

| Limit | Value | Reason |
|---|---|---|
| Latitude | 89° north or south (`GEO_LAT_MAX`) | the east scale of a longitude code; a route with a point beyond is refused (VALUE), the FMS drops out beyond |
| A waypoint from the route's reference point | 4000 km (`FMS_POS_MAX` = `GEO_FRAME_MAX`) | single-precision metres resolve 0.25 m up to 4194 km |
| A leg | 4000 km | the same, in the flight frame at the start of the leg |
| An obstacle from the route's reference point | 4000 km (`BP_OBST_POS_MAX`) | the same |
| Waypoints | 16 (`HAL_ROUTE_MAX`) | the route register |
| Altitudes | −500 to 6000 m above mean sea level (`FMS_ALT_MIN`, `FMS_ALT_MAX`); the field holds ±21 474 km in cm | the helicopter |
| Leg speed | 5 to 75 m/s; the field holds 655.35 m/s in cm/s | the helicopter |
| Fuel | the range of the aircraft, about 600 km | the fuel planning of the MISSION page |

No limit depends on where the flight started.

## 7 The simulator (test equipment)

The simulator's physics stay in a flat world: north and east of the origin (`geo origin`) in
double precision, heights above the origin's elevation. That world is the azimuthal-equidistant
plane about the origin, so over a long flight it must be read as a map, not as true north and
east:

- **Position.** The receivers give the WGS-84 position of the aircraft's place on the plane
  (`world_geo`), to a code.
- **Direction.** At the aircraft the plane's north axis points at the true bearing γ, the grid
  convergence (`world_t.geo_conv`, −2.36° at San Francisco from an origin at Los Angeles, −3.94°
  406 km north-west of an origin at 52° N). The receivers' velocity and the AHRS heading are
  turned by γ into true north and east; the Earth's magnetic field is turned into the plane's
  axes, so the magnetometers give the true heading minus the variation as on the Earth.
- **Magnetic variation.** The WMM2025 field and variation are computed at the aircraft at every
  GNSS epoch (10 Hz), not at the origin: 11.3° E at Los Angeles, 12.8° E at San Francisco.
- **Scale.** Distances along the line from the origin are true; across it the plane is stretched
  by *c* / sin *c*: 0.12 % at 543 km, 0.4 % at 1000 km. A start may be up to 2000 km from the
  origin (`SCN_POS_MAX_M`).
- **Curvature.** Heights are above mean sea level through the origin's elevation, on the plane
  as on the Earth; the terrain grids hold heights above mean sea level, so the ground, the radar
  altimeter and the pressure altitude do not see the Earth's curve. The ground station's 3D view
  draws the plane (the horizon is not curved); the image generator is sent latitude, longitude,
  altitude and the true heading (`sim/ig_host.c`) and draws the globe.
- **Terrain.** The grids of an origin are patches in its plane along a route
  (`tools/build_terrain.py --route`), loaded together.

`route add` takes metres of the plane and `route addgeo` latitude and longitude; both are
uploaded as position codes with the origin as the route's reference point
([ground-station-protocol.md](../icd/ground-station-protocol.md)).

## 8 Verification

| Test | What it shows |
|---|---|
| `test_geo.c`: frame points against the reference | the error table of section 5 |
| `test_geo.c`: positions of frame points and back | the inverse, to 4000 km |
| `test_geo.c`: velocity in a frame 543 km from its centre | the velocity map and its inverse; 2.29° of convergence |
| `test_geo.c`: flight frame in the coordinates of the route | 3.7 m of distortion removed 3 km round San Francisco; the great circle is the straight leg |
| `test_geo.c`: navigation far from the start | 23 anchor moves in 15 km at 75 m/s without a jump (step error under 1 cm) |
| `test_geo.c`: votes | positions across the date line; a waypoint 20 m off voted out |
| `test_geo.c`: simulator 543 km from its origin | receivers, true heading, magnetic heading and variation, image generator position |
| `test_fms.c`: route CRC, validation, terrain | the serialised route, the new limits, a leg below its minimum refused |
| `test_missions.c`: mission 406 km from the reference point | take-off to landing with −3.94° of convergence: cross-track 7 m, touchdown 0.9 m, lanes identical |
| every other mission and obstacle scenario | unchanged results near the reference point |
