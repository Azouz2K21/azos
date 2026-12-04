# The forward cameras and their renderer

The aircraft carries two cameras that look ahead. The simulator draws what they see, frame by
frame, so that the vision computer (`apps/vision`, the next step) can find obstacles nobody told
the flight computers about. This note explains the cameras, how the picture is drawn, what the
weather, the light and the sensor do to it, how long it takes, and how it is verified.

**The rule.** The picture is drawn by our own software from what the simulator already knows:
the terrain grid, the obstacles, the weather and the time of day. No map, satellite or aerial
imagery is ever read (the terms of the Google, Bing and Cesium services do not allow computer
vision on their imagery), and the Unreal image generator is not involved. The renderer is plain
C, needs no graphics hardware and no window, and gives the same picture on every computer, so
the tests run it as they run everything else.

The simulator and the ground station are **test equipment**, not airborne software: they have no
HLRs. Their requirements are the TE-CAM items of section 2 and the low-level ones TE-CAM-Lnn of
section 13, each named in the comment of the function that meets it.

| Part | Files |
|---|---|
| Camera unit: frame timing, exposure, noise, failures, commands, status | `sim/camera.c`, `sim/camera.h` |
| Renderer | `sim/cam_render.c` |
| Live picture for the ground station | `sim/cam_stream.c`, `sim/cam_stream.h` |
| Camera window | `groundstation/camera.html`, `groundstation/js/camera_view.js`, `groundstation/camera.css` |
| Constants | `params/sim_camera.ini` ([parameters.md](parameters.md)) |
| Hidden obstacles | `sim/obstacles.c` ([obstacles.md](obstacles.md)) |
| Tests | `tests/unit/test_camera.c` |
| Interface | [ground-station-protocol.md](../icd/ground-station-protocol.md#camera) |

![The camera window: the left camera's live picture with a tower and a block that were not sent
to the flight computers, in front of a wall that was](../images/camera-window.png)

## 1 What it does

- **Two cameras** under the nose, 2.0 m apart, monochrome, 480 × 270 pixels of 8 bits, 51° wide,
  exposed at the same instant ten times a second and delivered 60 ms later with a frame counter
  and the time of the exposure.
- **What is drawn.** The ground (flat, or the terrain grid), every obstacle of the world, the
  sky with its cloud layer, and the sun's glare; seen through fog, rain and cloud, by day, at
  dusk and at night; through a lens with distortion and vignetting, on a sensor with automatic
  exposure, noise and 8 bits.
- **Hidden obstacles.** An obstacle marked *hidden* stands in the world like any other, but is
  not sent to the flight computers with the route ([obstacles.md](obstacles.md)). The cameras
  see it; that is the only way the aircraft can know of it.
- **Failures.** Each camera can fail (no picture), freeze (the same picture again), be blinded
  or be knocked out of alignment.
- **For people.** The ground station's CAMERA button shows the left picture live, with its frame
  rate (section 10).

## 2 Requirements (test equipment)

| ID | Requirement | Verified by |
|---|---|---|
| TE-CAM-001 | The simulator shall model a forward stereo pair: two monochrome cameras `CAM_BASELINE_M` apart across the aircraft, `CAM_W` × `CAM_H` pixels of 8 bits each, exposed at the same instant, each with its own lens (focal length, principal point, radial and tangential distortion) and its own mounting error, and shall give the lens and mounting of each camera as its calibration data. | unit `lens model and flat ground` |
| TE-CAM-002 | A point of the world shall appear in each picture where the lens model puts it: what a pixel shows to the pixel, the outline of an obstacle to 0.15 pixel along and across the rows, and the distance to flat ground to 0.02 % of the distance. | unit `lens model and flat ground`, `an obstacle's outline to a tenth of a pixel` |
| TE-CAM-003 | The two pictures shall show one world: a point of a surface shall have the same grey level in both (7 × 7 pixels round it differ by less than 2.5 grey levels rms without noise), so that a surface is offset between the pictures by `CAM_F_PX` × `CAM_BASELINE_M` / distance pixels and nothing else. | unit `the same point in both pictures`, `an obstacle's outline ...` |
| TE-CAM-004 | With a terrain grid the pictures shall show the terrain: the distance to it within 1 % and the skyline within 2 pixels. | unit `terrain` |
| TE-CAM-005 | The weather shall act on the picture as on a real one: the contrast of a surface against the horizon shall fall with its distance d as exp(−3.912 d / visibility) within 0.04; rain shall add an extinction of `CAM_RAIN_EXT` at its heaviest, dim the light and draw streaks that differ in the two pictures; a cloud cover shall dim the light, take the sun off the surfaces and brighten the sky; an aircraft in cloud shall see `CAM_CLOUD_VIS_M`. | unit `fog, rain and cloud` |
| TE-CAM-006 | The light shall follow the sun's elevation for the time of day from noon to night (`CAM_LUX_*`), and the automatic exposure shall hold the mean grey level within 15 grey levels of its target from noon to sunset, by the exposure time up to `CAM_EXP_MAX_MS` and then by the gain up to `CAM_GAIN_MAX`; beyond, the picture shall darken down to the black level. | unit `light from noon to night, exposure and noise` |
| TE-CAM-007 | Every pixel shall carry the noise of the sensor model (shot noise of its electrons, read noise, times the gain) within 20 %, scaled by `cam noise`; the same run shall give the same pictures, bit for bit. | unit `light from noon to night ...`, `the same run gives the same pictures` |
| TE-CAM-008 | With the cameras on, a frame shall be exposed every `CAM_PERIOD_STEPS` simulation steps and delivered `CAM_LATENCY_STEPS` later with its frame counter and the time of its exposure; the drawing shall be spread over the steps between, one piece of work a step; with the cameras off nothing shall be drawn. | unit `frame rate and latency` |
| TE-CAM-009 | Each camera shall take the injected failures fail (no picture, flagged), freeze (the last picture again, the counter running), blind (contrast below 15 % of the healthy picture's) and shift (turned by `CAM_SHIFT_DEG` about two axes); `fault clear` shall remove them. | unit `failed, frozen, shifted and blinded` |
| TE-CAM-010 | The `cam` commands shall switch the cameras, inject the failures and scale the noise; any other shall be refused and change nothing; the status shall report the camera object of the ground-station protocol. | unit `commands, status and picture message` |
| TE-CAM-011 | A sun above the horizon and within `CAM_GLARE_MAX_DEG` of the optical axis shall whiten the picture round its place and veil the rest; not when an obstacle stands between it and the lens. | unit `sun glare` |
| TE-CAM-012 | Every obstacle of the world shall be drawn, the hidden ones included: blocks, cylinders, walls and roofs, as textured concrete lit by the sun and the sky, the nearest in front. | unit `hidden from the flight computers, seen by the cameras`, `an obstacle's outline ...` |
| TE-CAM-013 | Drawing one stereo frame shall take less than 15 ms of processor time over open flat ground on the reference computer, and no piece of it more than 0.5 ms, so that the simulator keeps real time; the times shall be measured and reported in the status. | unit `time of a frame` (prints the times; section 8) |
| TE-CAM-014 | The simulator shall send the left picture of every frame as a binary message of the layout of [ground-station-protocol.md](../icd/ground-station-protocol.md#camera) to the clients that asked for it with `cam watch on`, and to no other; a client that reads too slowly shall skip pictures. | unit `commands, status and picture message`, browser check |
| TE-CAM-015 | The ground station shall show the left picture live in a window with the frame counter, the pictures received per second, the exposure, the mean grey level and the drawing time, say when the cameras are off, failed or deliver nothing, switch the cameras and inject their failures. | browser check |
| TE-CAM-016 | The pictures shall be drawn from the simulator's own data only (terrain grid, obstacles, weather, time of day): the renderer shall read no file and no network, and use no graphics hardware. | review of `sim/cam_render.c` (it includes no file or network interface) |

The browser check drives headless Edge: it opens the ground station with the camera window, counts
the pictures (10 a second), places hidden obstacles and reads them back from the status and the
upload, injects a failed and a blinded camera, switches the cameras off and on, closes the window
(the pictures stop) and opens `camera.html`; it reports every console error.

## 3 The cameras: the numbers and why

| | Value | Why |
|---|---|---|
| Baseline | 2.0 m | A rigid beam under the nose, its ends 1.0 m either side of the centre line: inside the skid track (2.2 m), so the aircraft is no wider. Range grows with the baseline, and this is the widest that fits |
| Focal length | 500 px | With the baseline: 1000 px·m. A surface at distance z is offset by 1000 / z pixels between the pictures (its *disparity*) |
| Picture | 480 × 270 px, 8 bits, monochrome | 51° wide (52° with the lens distortion) and 30° high: the route ahead and a 25° turn. 130 000 pixels a camera is what the renderer and a stereo matcher can do ten times a second beside the simulation |
| Frame rate | 10 frames/s | At 40 m/s the aircraft moves 4 m between frames; five frames confirm an obstacle in half a second |
| Latency | 60 ms | Read-out and transfer of a real camera (and the time the renderer spreads its work over) |
| Tilt | 3° down | The aircraft flies 3 to 5° nose down in cruise and up to 8° nose up while it slows down: an obstacle at its own height stays in the picture from 12° nose down to 18° nose up |
| Position | 2.0 m ahead of and 0.9 m below the reference point | Under the nose: nothing of the aircraft is in the picture |
| Shutter | global, both cameras together | A moving aircraft would bend a rolling-shutter picture; two exposures at different instants would see two different worlds |

**Is that enough to stop?** The flight management slows down at 1.5 m/s². The table gives the
distance flown from the first frame that shows an obstacle to the hover, with half a second to
confirm it and half a second for the speed loop, and what the cameras give at that distance.

| Speed | Distance to stop | Disparity there | One disparity step of 0.2 px is | A 20 m wide obstacle is |
|---:|---:|---:|---:|---:|
| 20 m/s | 150 m | 6.7 px | 4.5 m | 67 px wide |
| 30 m/s | 330 m | 3.0 px | 22 m | 30 px |
| 40 m/s | 570 m | 1.75 px | 65 m | 18 px |
| 50 m/s | 880 m | 1.1 px | 155 m | 11 px |

At the 40 m/s of a mission's cruise an obstacle 20 m wide is 18 pixels wide where the aircraft
must begin to stop, and stands 1.75 px apart in the two pictures: nine times the 0.2 px a
block matcher resolves. At 50 m/s the margin is thin (1.1 px); the vision computer's evaluation
(its own design note) measures what is really detected, at which range, in which weather.

## 4 Lens and calibration

Each camera has its own lens and its own place on the beam, a little different from the nominal
ones, as two real cameras do. A point (X, Y, Z) in the camera's axes (x right, y down, z
forward) is shown at the pixel

    x = X / Z,  y = Y / Z,  r² = x² + y²
    x' = x (1 + k1 r² + k2 r⁴) + 2 p1 x y + p2 (r² + 2 x²)
    y' = y (1 + k1 r² + k2 r⁴) + p1 (r² + 2 y²) + 2 p2 x y
    u = fx x' + cx,  v = fy y' + cy          (pixel centres at whole numbers)

(the Brown-Conrady model, `cam_lens_project`). The values as built are in `params/sim_camera.ini`:

| | Left | Right |
|---|---:|---:|
| fx = fy | 500.0 px | 501.2 px |
| cx, cy | 241.3, 133.3 px | 237.4, 135.4 px |
| k1, k2 | −0.120, 0.030 | −0.118, 0.029 |
| p1, p2 | 0.0004, −0.0002 | −0.0003, 0.0005 |
| Mounting error about x, y, z | 0 (the reference) | −0.10°, 0.15°, 0.08° |

The barrel distortion moves a corner pixel 9 px; the right camera's 0.15° about its vertical axis
is 1.3 px of disparity, as much as an obstacle 770 m away. A vision computer that ignored either
would be wrong everywhere: it gets these values as its **calibration data** (`sim_camera_lens`)
and has to rectify the pictures with them. The failure `shift` turns a camera by 0.5° without
telling anybody: the calibration then no longer fits.

A lens also lets less light through off its axis: 1 / (1 + 0.25 r²)², 14 % less in the corners.

## 5 How the picture is drawn

One ray per pixel. For each camera a table holds the direction of every pixel's ray *through the
lens* (the model above inverted once, by fixed-point steps), so the distortion costs nothing per
frame and no picture is ever resampled. A frame is drawn row by row:

**Ground.** Without a terrain grid the ground is a plane: the ray meets it at the camera's
height over the ray's slope. With a grid the renderer first draws a *terrain map* for the camera:
a level picture turned to its heading, at half the camera's resolution, in which each column is a
vertical plane through the camera. Along that plane the terrain is sampled away from the camera,
in steps of 4 % of the distance (12 m at 300 m, under half a 30 m grid cell), out to two
visibilities (40 km at most), and each row's ray meets the straight line between two samples
exactly; the nearest wins, so a hill hides what is behind it. Each pixel then reads its distance
from the map, blended between the four map points round it. Two things keep the blend honest: a
map point that shows ground *behind a ridge* is marked, and is never blended with the ridge under
it; and the skyline of each column is kept exactly, so that a ridge against the sky is cut to a
fraction of a pixel and not to a map point.

**Obstacles.** A ray meets a block or a cylinder exactly (three pairs of planes, or a circle and
a pair of planes). An obstacle covers one stretch of a row; the renderer finds the pixel centres
that meet it (starting from the stretch of the row above), then the two ends of the stretch by
halving, to 1/64 pixel. A pixel is covered by the share of it the stretch overlaps. The same is
done across the rows, on the border between two rows, for the top and bottom outlines; and where
two faces of an obstacle meet inside a pixel (a corner, the rim of a roof), their two
brightnesses are blended by the share each takes. So an edge is in the right place to a tenth of
a pixel, in both pictures: a stereo matcher measures the distance of a far obstacle from its
outline, and half a pixel of error at 500 m is 125 m. An obstacle that may be thinner than a
pixel (a wall end-on, a mast far away) is searched at four places per pixel.

**Surfaces.** Ground and concrete carry a *fractal* texture fixed to the world: seven octaves
of value noise with nearly the same contrast at every scale, so that a surface has detail a few
pixels wide whether it is 30 m or 800 m away, as natural ground and weathered concrete have. A
pixel sees the texture filtered to the size of the patch it covers (the level of the texture
whose points are that size, blended with the next), the longer side of the patch when the
surface is seen at a slant: both cameras then see the same grey level at the same point, with no
shimmer. The ground adds a coarse texture (fields and patches, 6 m points); concrete has panels
8 m wide and 4 m high, each a little lighter or darker, with dark joints.

**Sky.** From the horizon's brightness to the zenith's with the elevation, seen through a 300 m
layer of the air (so that in fog the whole sky is the fog). The cloud layer is a textured plane
at the cloud base, covered in the share the weather gives, and fades into the haze toward the
horizon.

**Not drawn.** Shadows; trees, buildings, roads, water and wires (the world has none); the
helicopter itself (the cameras are mounted where they do not see it); motion blur (the longest
exposure moves the picture by under a pixel beyond 160 m); the moon, stars and lights at night.

## 6 Light and weather

Brightness is counted in units of *a white surface lying in the light on the ground*: the ground
(albedo 0.22) is 0.22, a wall in the sun 0.36, a clear sky 0.30 at the horizon and 0.12 overhead,
an overcast sky 0.43 at the horizon and 1.0 overhead (the CIE overcast sky).

| | Model |
|---|---|
| Sun | Where the 3D view's sun is for `env time` (latitude 47°, declination 15°): noon 58° up in the south, sunset at 19:07 |
| Light on the ground | By the sun's elevation, a table in lux: 100 000 at noon, 400 at sunset, 3.4 at the end of civil twilight, 0.001 at night; less 70 % under a full cloud cover and 50 % in the heaviest rain |
| Sun and sky | The sun gives 80 % of the light on a clear day with a high sun, falling to none at the horizon, under cloud and in rain; the sky gives the rest. A wall gets the sun by the slope of its rays, half the sky, and what the ground throws back |
| Fog and haze | Koschmieder: a surface at distance d keeps exp(−3.912 d / visibility) of its contrast against the horizon; the rest is the horizon's own brightness |
| Rain | Adds extinction (a visibility of 1100 m at its heaviest), dims the light, and draws up to 220 short bright streaks a picture, at different places in the two cameras |
| Cloud | A cover dims the light and takes the sun away; above the base of a layer of half cover or more the aircraft is in cloud and sees 80 m |
| Glare | A sun above the horizon within 75° of the optical axis is a white disc with a veil round it that falls with the angle: as bright as the ground 10° away. An obstacle between the sun and the lens stops it |

![Six pictures of the left camera, 400 m from a block: a clear noon; fog with 600 m visibility;
overcast; the heaviest rain; sunset; dusk half an hour later](../images/camera-weather.png)

## 7 Sensor

A grey level is radiance × light × exposure time × gain, 900 grey levels per millisecond for unit
radiance at noon, on a black level of 4.

- **Automatic exposure.** After each frame the exposure moves half way (in stops) toward a mean
  of 90 grey levels above black, by the exposure time from 20 µs to 8 ms, and beyond that by the
  gain up to 16. At noon: 0.43 ms at gain 1. At sunset: 8 ms at gain 7. Half an hour later full
  gain gives a mean of 7; at night there is the black level and nothing else.
- **Noise.** Each pixel: shot noise of its electrons (255 grey levels for 10 000 electrons at
  gain 1) plus 3 electrons of read noise, times the gain. 1.5 grey levels rms at noon, 4.2 at
  sunset. `cam noise <0..10>` scales it. The random numbers come from the frame counter and the
  camera, so a run repeated gives the same pictures bit for bit.
- **8 bits**, saturating at 255.

## 8 Frame timing and the time it takes

The simulator steps 1600 times a second in one thread and must keep real time while somebody
flies. A frame is therefore drawn in pieces:

1. On a step that is a multiple of 160, the **exposure**: the scene is latched (the two cameras'
   positions and axes, the obstacles, the sun, the weather).
2. On each of the next steps, **one piece of work**: prepare a camera (the terrain map, each
   obstacle's place in the picture), or draw and expose 8 of its rows, or finish the frame (rain
   streaks, the exposure for the next frame). 71 pieces in all.
3. 96 steps (60 ms) after the exposure, the **delivery**: the frame becomes the one the vision
   computer and the camera window read.

The picture is that of the exposure, whatever happened since; the order of the work is fixed, so
the tests (which run as fast as they can) and the real-time simulator get the same frames.

Measured on the reference computer (the developer's 8-core desktop, MinGW gcc 11 `-O2`), as
processor time of the simulator's thread (`tests/unit/test_camera.c`, case `time of a frame`,
the best of 15 to 25 frames; four runs on 2026-12-02):

| Scene | One stereo frame | Share of one processor at 10 frames/s |
|---|---:|---:|
| Open flat ground, a few obstacles | 9 to 12 ms | 9 to 12 % |
| Over a terrain grid, 400 m up | 15 to 19 ms | 15 to 19 % |
| The worst found: in a roofed channel 40 m from a wall that fills the picture | 16 to 24 ms | 16 to 24 % |

The four runs drew the same frames; the spread between them is what else the computer was doing
(other builds and tests were running on it while these were measured, so an idle computer should
be at the low end). In the running simulator, with a headless browser drawing the 3D view beside
it, the camera window showed 13 to 16 ms.

The longest piece of work is 0.2 ms over open ground in the test and 0.3 to 0.4 ms in the running
simulator, a third to two thirds of a 625 µs step. A simulation step without the cameras takes 0.05 ms, so the
simulator's thread goes from 8 % of real time to about 20 %; the 50 ms frame deadline of the lanes
([os-timing.md](os-timing.md)) is far away. The status reports both times of the last frame
(`camera.frame_ms`, `camera.slice_ms`); the camera window shows them.

In the tests the cameras are off unless a test or a scenario switches them on (`cam on`), so the
existing scenario flights cost what they did. `azos_sitl` starts with them on (`--no-camera`
starts with them off).

## 9 Failures

| `cam fault <left\|right\|both> ...` | What happens | How it shows |
|---|---|---|
| `fail` | The camera sends nothing | Its valid flag is false, its picture black |
| `freeze` | The last picture again and again | The frame counter runs, the picture does not change, not even its noise |
| `blind` | Stray light floods the sensor (a fouled or dazzled lens): 3 % of the scene under a bright veil | A uniform picture; when it is the left camera, which meters the exposure, the right one goes dark too |
| `shift` | The camera is turned 0.5° about its x and y axes | Everything is 4.4 px away from where the calibration says |
| `none` | Healthy | |

`fault clear` removes them. They are listed with the other injected faults.

## 10 Using it

| Command | Effect |
|---|---|
| `cam on` / `cam off` | Switch the cameras (the frame counter starts again) |
| `cam fault left\|right\|both none\|fail\|freeze\|blind\|shift` | Inject or remove a failure |
| `cam noise <0..10>` | Scale the sensor noise (1 nominal, 0 none) |
| `cam watch on\|off` | Ground station only: send this client the live picture |

**Camera window.** In the ground station, **CAMERA** on the top bar opens a window over the page
with the left picture, live: LIVE (or OFF, PAUSED, NO PICTURE, LEFT FAILED ...), the frame
counter and the time of the exposure, the pictures received per second, the exposure time and
gain, the mean grey level, and the time the simulator took to draw the frame. ON and OFF switch
the cameras; FAIL LEFT and RIGHT inject the failures. Drag the title to move it, SIZE for 1×,
1.5× and 2×, ↗ to put it in a window of its own (`camera.html`).

**A hidden obstacle.** On the MISSION tab tick **HIDDEN** in the Obstacles card and draw a
block, a tower, a wall or a channel: it is drawn with a dashed magenta edge and the word HIDDEN,
it is in the 3D view and in the cameras' picture, and UPLOAD leaves it out. Until the vision
computer is on board the aircraft flies into it.

**From C** (tests and tools): `sim_camera_capture` exposes and draws a frame at once and can
give, for every pixel, the true distance and what it shows (sky, ground or which obstacle):
the ground truth the vision computer's tests and evaluation compare with.

## 11 Verification

`tests/unit/test_camera.c` (13 cases). The geometry is checked against positions worked out in
the test with its own inversion of the lens model:

| Case | What it shows |
|---|---|
| lens model and flat ground | A pixel's ray goes back to the pixel within 10⁻⁶ px; banked 12° and pitched 6°, every ground pixel's distance is that of its own ray within 2 × 10⁻⁴ (measured 1 × 10⁻⁵) |
| an obstacle's outline | The edge pixel of a block 400 m away is concrete in the share the edge cuts it, within 0.12 (left, right and top edges, both cameras) |
| the same point in both pictures | 7 × 7 pixels round eight points of walls and ground differ by 0.6 to 2.3 grey levels rms between the cameras |
| terrain | On an inclined plane 1020 pixels are within 2 × 10⁻⁶ of the distance of their rays; the skyline is where the lens puts the far edge |
| fog, rain and cloud | Contrast at 400 m: 0.754, 0.471, 0.214, 0.075 of the clear day's at 5000, 2000, 1000 and 600 m visibility (Koschmieder: 0.756, 0.474, 0.217, 0.077); rain 0.248 (0.248); in cloud nothing |
| light, exposure and noise | Noon 0.43 ms gain 1 mean 94; sunset 8 ms gain 7.3 mean 94; dusk gain 16 mean 7; night mean 4. Noise 1.55 grey levels rms (model 1.54) |
| the same run gives the same pictures | Two runs: both pictures equal bit for bit |
| sun glare | White disc where the lens puts the sun, a shorter exposure into it, none behind a wall |
| frame rate and latency | 20 frames in 2 s, each delivered 60 ms after an exposure on a multiple of 100 ms, one piece of work a step |
| failed, frozen, shifted and blinded | The four failures; `shift` moves a block 4.0 px sideways and 4.5 px down |
| commands, status and picture message | Every command, the refusals, the status object, the picture message byte by byte |
| time of a frame | Section 8 |
| hidden obstacles | Left out of the upload, kept in a saved set, reported in the status, drawn by the cameras, hit by the helicopter |

## 12 Limits

- The world is what the simulator holds: ground, obstacles of two shapes, sky. A real scene has
  trees, wires, buildings, water and moving things; none is drawn, so nothing here says how a
  vision system copes with them.
- No shadows: an obstacle does not darken the ground or another obstacle.
- The ground texture is the same fractal everywhere: no roads, field edges or water lines, which
  in reality help and hinder a stereo matcher in turn.
- One pair, looking ahead: nothing is seen beside, below or behind the aircraft, and little in a
  turn tighter than the 26° half field.
- The sensor is linear and has no fixed-pattern noise, no blooming and no lens flare other than
  the veil round the sun.
- Thin things: an obstacle thinner than half a pixel across the rows (a roof slab 3 m thick
  beyond 1.5 km) can drop out of single columns.
- The lens model and the calibration data are the same numbers: a real calibration has its own
  error. `shift` is the only way to make them disagree.

## 13 Low-level requirements

Each function of `sim/cam_render.c`, `sim/camera.c` and `sim/cam_stream.c` names its requirement
in its comment. The ground station's code (`camera_view.js`) meets TE-CAM-015 as a whole and is
verified by the browser check.

| ID | Function | Requirement | Parent |
|---|---|---|---|
| TE-CAM-L01 | `uniform01` | uniform01 shall return a number in 0 .. 1 made from three integers, the same on every computer. | TE-CAM-007 |
| TE-CAM-L02 | `lattice` | lattice shall return the value in -1 .. 1 of a lattice point of a texture octave, the lattice wrapping after cells points. | TE-CAM-012 |
| TE-CAM-L03 | `tables` | tables shall make, once, the fractal texture (CAM_TEX_OCTAVES octaves of value noise, zero mean, unit rms, wrapping) with its coarser levels (each the mean of 2 x 2 texels), the table of exp(-x) and the panel brightness table. | TE-CAM-012 |
| TE-CAM-L04 | `fog` | fog shall return the share of the light that crosses x extinction lengths, exp(-x), 0 beyond CAM_FOG_X_MAX. | TE-CAM-005 |
| TE-CAM-L05 | `tex_level` | tex_level shall return one level of the texture at (u, v) texels of that level, bilinear between texel centres, wrapping. | TE-CAM-012 |
| TE-CAM-L06 | `tex` | tex shall return the fractal texture at (p, q) metres as a pixel that covers fp metres sees it: the two levels whose texels are nearest fp, blended in proportion; the finest level alone when fp is below a texel of 1 / inv_texel metres; fading to 0 (the mean) over one octave beyond the coarsest. | TE-CAM-003, TE-CAM-012 |
| TE-CAM-L07 | `ray_table` | ray_table shall hold for every pixel of a camera the undistorted ray through the lens (the Brown-Conrady model inverted by CAM_UNDIST_ITER fixed-point steps), its length and the vignetting 1 / (1 + CAM_VIGNETTE r^2)^2, and make the table again only for another lens. | TE-CAM-001, TE-CAM-002 |
| TE-CAM-L08 | `sim_camera_lens` | sim_camera_lens shall give the lens and mounting of a camera as built: the values of params/sim_camera.ini, the left camera CAM_BASELINE_M / 2 to the left of the centre line. | TE-CAM-001 |
| TE-CAM-L09 | `cam_lens_project` | cam_lens_project shall return the pixel where a lens shows a point given in camera axes (Brown-Conrady: radial k1, k2, tangential p1, p2), and false for a point nearer than CAM_NEAR_M in front of the lens or behind it. | TE-CAM-002 |
| TE-CAM-L10 | `cam_view_point` | cam_view_point shall turn a point of the world (north, east, down) into the axes of a camera (x right, y down, z forward). | TE-CAM-002 |
| TE-CAM-L11 | `mat_mul` | mat_mul shall return the product of two 3 x 3 matrices. | TE-CAM-001 |
| TE-CAM-L12 | `rot_vector` | rot_vector shall return the rotation matrix of a rotation vector (Rodrigues), the unit matrix for a vector shorter than CAM_ROT_EPS. | TE-CAM-001 |
| TE-CAM-L13 | `body_to_ned` | body_to_ned shall return the rotation from body axes to north, east and down for the aircraft's roll, pitch and heading. | TE-CAM-001 |
| TE-CAM-L14 | `clamp01` | clamp01 shall return a value limited to 0 .. 1. | TE-CAM-005 |
| TE-CAM-L15 | `table` | table shall return the value of a table of n points (x rising) at v: linear between its points and held beyond its ends. | TE-CAM-005, TE-CAM-006 |
| TE-CAM-L16 | `daylight` | daylight shall return the light on the ground relative to a clear noon for a sun elevation: the table CAM_LUX_EL_DEG, CAM_LUX_LOG10 (decimal logarithm of the lux). | TE-CAM-006 |
| TE-CAM-L17 | `cloud_threshold` | cloud_threshold shall return the value of the cloud texture above which there is cloud for a cover: the table CAM_CLOUD_COVER, CAM_CLOUD_THR (the share of a normal distribution above the threshold is the cover). | TE-CAM-005 |
| TE-CAM-L18 | `cam_scene_latch` | cam_scene_latch shall latch what the cameras see now: each camera's position and axes from the aircraft's position and attitude and its mounting (turned by CAM_SHIFT_DEG about its x and y axes with the failure CAM_FAULT_SHIFT), every obstacle of the world, the sun for the time of day (the 3D view's sun: latitude CAM_SUN_LAT_DEG, declination CAM_SUN_DEC_DEG), the light on the ground (daylight, dimmed by cloud and rain), the sun's share of it, the air's extinction (Koschmieder 3.912 / visibility, plus rain, plus cloud when the aircraft is in a layer of CAM_CLOUD_IN_COVER or more) and the sky and cloud radiances. | TE-CAM-001, TE-CAM-005, TE-CAM-006 |
| TE-CAM-L19 | `face_light` | face_light shall return the light on a vertical face whose normal has the cosine cs to the sun's bearing, relative to the light on the ground: the sun's share scaled by the slope of its rays (at most CAM_FACE_DIRECT_MAX), the sky's share seen by a wall and the light the ground throws back. | TE-CAM-006 |
| TE-CAM-L20 | `obst_hit` | obst_hit shall find where the ray of direction (dn, de, dd) from the camera meets an obstacle (a box between its bottom and top, or a vertical cylinder), exactly: the distance along the optical axis, the face, the place on it, the light on it and the cosine of incidence (left out when h is NULL); false when the ray misses it or it is behind the camera. | TE-CAM-002, TE-CAM-012 |
| TE-CAM-L21 | `box_point` | box_point shall widen a rectangle of the picture to hold the pixel where the lens shows a point given in camera axes. | TE-CAM-012 |
| TE-CAM-L22 | `obst_views` | obst_views shall work out for each obstacle the camera's position in the obstacle's axes, the pixels that may show it (its eight corners through the lens and, for an obstacle that reaches beside or behind the lens, the points where its twelve edges cross the plane CAM_NEAR_M in front of it; widened by CAM_BBOX_PAD_PX; none when it is all behind) and whether it may be thinner than CAM_FINE_PX pixels. | TE-CAM-012 |
| TE-CAM-L23 | `terrain_map` | terrain_map shall draw, on a level picture turned to the camera's heading (columns CAM_LVL_F_PX per unit tangent apart, as many as cover the camera's picture, at most CAM_LVL_NU by CAM_LVL_NV), the distance to the terrain: each column is a vertical plane, marched away from the camera in steps of CAM_LVL_STEP_REL of the distance (at least CAM_LVL_STEP_MIN_M) out to CAM_FAR_VIS visibilities (at most CAM_FAR_M); each row's ray meets the straight line between two samples exactly, nearest first; rows left over are sky. The march starts where the steepest row's ray can first reach the ground under the camera. A row whose ray passes a nearer ridge and meets ground behind it is marked (its distance is stored negative): the row below it shows another surface. The skyline of each column is kept. | TE-CAM-004 |
| TE-CAM-L24 | `row_ground` | row_ground shall give, for each pixel of the row in work, the distance to the ground along the optical axis and the share of the pixel below the skyline: on flat ground the plane's, with terrain the map's (1 / distance blended between its rows, unless the upper one is marked as ground behind a ridge, and between its columns, unless they differ by more than CAM_LVL_EDGE; the skyline blended between its columns). | TE-CAM-002, TE-CAM-004 |
| TE-CAM-L25 | `ray_row` | ray_row shall give the direction (north, east, down; 1 along the optical axis) of the ray of each pixel of a row of the picture, and one more beyond the last by the last step. | TE-CAM-002 |
| TE-CAM-L26 | `row_rays` | row_rays shall give the rays of the row in work and of the rows above and below it; beyond the picture's first and last row, a row continued by the step from its neighbour. | TE-CAM-002 |
| TE-CAM-L27 | `concrete` | concrete shall return the radiance of an obstacle's surface: concrete of albedo CAM_CONCRETE_ALBEDO with the fractal texture, panels CAM_PANEL_W_M by CAM_PANEL_H_M each a little lighter or darker (CAM_PANEL_VAR) with dark joints CAM_JOINT_W_M wide, all filtered to the size a pixel covers, in the light on the surface and seen through the air. | TE-CAM-012 |
| TE-CAM-L28 | `hit_at` | hit_at shall find where the ray at a place of the picture near the row in work (xs along the row, pixel centres at whole numbers; yo rows below the row's centre, -1 .. 1) meets an obstacle, as obst_hit. | TE-CAM-002 |
| TE-CAM-L29 | `is_at` | is_at shall tell whether the ray at a place of the picture meets an obstacle (face < 0) or meets it on that face (face >= 0). | TE-CAM-002 |
| TE-CAM-L30 | `edge` | edge shall find, on a row (yo rows below the centre of the row in work), between a place where is_at is false and one where it is true, the place where it changes, by CAM_EDGE_ITER halvings: an obstacle's outline, or the line where two of its faces meet. | TE-CAM-002 |
| TE-CAM-L31 | `edge_up` | edge_up shall find the same in the column of pixel x, between two heights (rows below the centre of the row in work). | TE-CAM-002 |
| TE-CAM-L32 | `row_scan` | row_scan shall find the first and last pixel centre of the row in work that meet an obstacle and keep the surface met at each centre between them in the row's span: from the middle of the stretch of the row before when the obstacle is met there (an obstacle covers one stretch of a row, close to the one above), else by trying every pixel that may show it; false when it is met at none. | TE-CAM-012, TE-CAM-013 |
| TE-CAM-L33 | `border_scan` | border_scan shall find the first and last pixel centre of the lower border of the row in work that meet an obstacle: near the ends first .. last of the row's own stretch when it has one (first >= 0), else by trying every pixel that may show it; false when none. | TE-CAM-002, TE-CAM-013 |
| TE-CAM-L34 | `ends` | ends shall find where an obstacle's outline crosses a row (yo rows below the centre of the row in work) beside the first and the last pixel centre that meet it, by edge; a stretch that reaches the picture's side ends half a pixel beyond it. | TE-CAM-002 |
| TE-CAM-L35 | `overlap` | overlap shall return the length a stretch xa .. xb covers of pixel x (half a pixel either side of its centre), 0 when there is no stretch. | TE-CAM-002 |
| TE-CAM-L36 | `near_rim` | near_rim shall tell whether a surface met is the top or the underside of an obstacle, or a wall within a pixel of the rim where the camera sees the top (or the underside) begin: there two faces may share the pixel one above the other. | TE-CAM-002 |
| TE-CAM-L37 | `surface` | surface shall return the radiance of the pixel x of the row in work where its centre meets an obstacle: the concrete met there, blended with the obstacle's other faces by the share of the pixel they take: beside the centre when the neighbouring pixel's centre meets another face (the corner found by edge), above or below it near a rim (found by edge_up). | TE-CAM-002, TE-CAM-012 |
| TE-CAM-L38 | `row_obstacles` | row_obstacles shall find, for each obstacle that may show on the row, the share of each pixel it covers and its radiance there, and keep for each pixel the two nearest surfaces in front of the ground. Along the row: the stretch on which the obstacle is met at the pixel centres (for an obstacle that may be thinner than a pixel and is met at none, at CAM_FINE_SUB places per pixel), each end found by edge, covers of each pixel what it overlaps. Across the rows: the same stretch on the row's upper and lower borders tells where the obstacle's outline passes between a border and the centre; edge_up finds the place, and the pixel is covered down to it or from it. | TE-CAM-002, TE-CAM-012 |
| TE-CAM-L39 | `sky` | sky shall return the radiance of the sky along a ray: from the horizon's to the zenith's with the sine of the elevation, se / (se + CAM_SKY_K), seen through a layer of the air CAM_HAZE_DEPTH_M deep (in fog the whole sky has the horizon's radiance); under a cloud layer, the cloud base where the cloud texture is above the cover's threshold (CAM_CLOUD_SOFT wide), seen through the air; the horizon's radiance below the horizon. | TE-CAM-005 |
| TE-CAM-L40 | `row_shade` | row_shade shall give each pixel of the row its radiance: the ground (albedo CAM_GROUND_ALBEDO with a fine and a coarse fractal texture, filtered to the longer side of the patch the pixel covers) seen through the air, the sky where the pixel is above the skyline, the obstacle surfaces over them by the share they cover (nothing is worked out behind a surface that covers the whole pixel), the sun's glare CAM_GLARE_K / (1 + (1 - cos angle) / CAM_GLARE_A0) when it shines into the lens, and the lens vignetting; and, when asked, the distance along the optical axis and what the pixel shows. | TE-CAM-003, TE-CAM-005, TE-CAM-011 |
| TE-CAM-L41 | `wrap` | wrap shall return a coordinate inside a texture's period, 0 .. period. | TE-CAM-003 |
| TE-CAM-L42 | `cam_render_begin` | cam_render_begin shall prepare one camera's picture of a latched scene: the tables, the camera's axes and height, its place inside the textures' periods, the air and the light, whether the sun shines into the lens (above the horizon, within CAM_GLARE_MAX_DEG of the optical axis and not behind an obstacle), the ground (the terrain map when the simulator has terrain, else the flat ground's height) and the obstacles' places. | TE-CAM-001, TE-CAM-011 |
| TE-CAM-L43 | `cam_render_rows` | cam_render_rows shall draw rows y0 to y1 - 1 of the prepared camera: rays, ground, obstacles, radiance; CAM_W values a row into rad and, when given, depth and id. | TE-CAM-002 |
| TE-CAM-L44 | `gauss_table` | gauss_table shall make, once, the table of CAM_GAUSS_LUT standard normal numbers of the pixel noise, the same on every computer. | TE-CAM-007 |
| TE-CAM-L45 | `spent_ms` | spent_ms shall return the processor time the simulator's thread has used since t0_us (a reading of the host port's processor clock), in milliseconds: other programs on the computer do not count. For the status only: the model never reads it. | TE-CAM-013 |
| TE-CAM-L46 | `sim_camera_init` | sim_camera_init shall start with the cameras off, without failures, with nominal noise and no frame. | TE-CAM-008 |
| TE-CAM-L47 | `sim_camera_restart` | sim_camera_restart shall drop the frame in work and the delivered frame and start the frame counter and the exposure again; power, failures and the noise scale stay. | TE-CAM-008 |
| TE-CAM-L48 | `sim_camera_frame` | sim_camera_frame shall return the latest delivered frame. | TE-CAM-008 |
| TE-CAM-L49 | `sim_camera_fault_clear` | sim_camera_fault_clear shall remove the injected failures of both cameras. | TE-CAM-009 |
| TE-CAM-L50 | `exposure_set` | exposure_set shall turn the exposure setting into an exposure time (up to CAM_EXP_MAX_MS) and, beyond it, an analogue gain (up to CAM_GAIN_MAX), and work out for the scene's light the grey levels per unit radiance and the noise of every grey level: shot noise of the electrons behind it plus CAM_READ_NOISE_E of read noise, times the gain and the noise scale. | TE-CAM-006, TE-CAM-007 |
| TE-CAM-L51 | `expose_rows` | expose_rows shall turn rows of radiance into grey levels: radiance times the exposure's grey levels per unit radiance, limited to full scale, plus the black level CAM_BLACK_DN and the noise of that level, rounded to 0 .. 255; a camera with the failure CAM_FAULT_BLIND sees CAM_BLIND_T of the scene under a veil of CAM_BLIND_L. The noise numbers follow one after the other from the frame's seed, row by row. | TE-CAM-007, TE-CAM-009 |
| TE-CAM-L52 | `rain_streaks` | rain_streaks shall draw CAM_RAIN_STREAKS times the rain short bright vertical streaks (drops crossing the exposure) at random places of a picture, CAM_RAIN_STREAK_DN times the rain brighter than the picture there, different in the two cameras. | TE-CAM-005 |
| TE-CAM-L53 | `frame_begin` | frame_begin shall expose a frame: latch the scene, number the frame, stamp it with the simulation time, note the cameras' true positions, set the exposure, and give a failed camera no picture and a frozen one its last picture again. | TE-CAM-008, TE-CAM-009 |
| TE-CAM-L54 | `eye_drawn` | eye_drawn shall tell whether a camera's picture is drawn for this frame: not when it has failed or is frozen. | TE-CAM-009 |
| TE-CAM-L55 | `frame_finish` | frame_finish shall end a frame: the rain streaks, and the automatic exposure for the next frame: the setting moves by CAM_AE_RATE of the base-2 logarithm of CAM_AE_TARGET_DN over the mean grey level above black of the left camera's picture (the right one's when the left draws none). | TE-CAM-006 |
| TE-CAM-L56 | `frame_unit` | frame_unit shall do one piece of work of the frame in work and time it: prepare a camera (the noise generator seeded from the frame number and the camera), draw and expose CAM_ROWS_PER_STEP of its rows, or finish the frame; false when no work is left. | TE-CAM-008, TE-CAM-013 |
| TE-CAM-L57 | `frame_deliver` | frame_deliver shall do the work left of the frame in work, make it the delivered frame and keep the processor time it took for the status. | TE-CAM-008 |
| TE-CAM-L58 | `sim_camera_step` | sim_camera_step shall, with the cameras on, expose a frame every CAM_PERIOD_STEPS simulation steps, do one piece of its work at each following step and deliver it CAM_LATENCY_STEPS after the exposure; with the cameras off it shall do nothing. | TE-CAM-008 |
| TE-CAM-L59 | `sim_camera_capture` | sim_camera_capture shall expose a frame now, draw all of it and deliver it, with the truth maps when asked, whatever the cameras' power. | TE-CAM-008 |
| TE-CAM-L60 | `find` | find shall return the index of a word in a table of names, or -1. | TE-CAM-010 |
| TE-CAM-L61 | `sim_camera_command` | sim_camera_command shall run the cam commands on, off, fault left\|right\|both none\|fail\|freeze\|blind\|shift and noise <0 .. CAM_NOISE_SCALE_MAX>, report each in an event, and return false for any other, changing nothing. | TE-CAM-010 |
| TE-CAM-L62 | `sim_camera_fault_text` | sim_camera_fault_text shall write the command words of a camera's injected failure for the status message, and return false when it has none. | TE-CAM-010 |
| TE-CAM-L63 | `sim_camera_json` | sim_camera_json shall write the camera object of the status message (docs/icd/ground-station-protocol.md), and an empty object when it does not fit. | TE-CAM-010 |
| TE-CAM-L64 | `put_le` | put_le shall write an unsigned number of n bytes, least significant byte first. | TE-CAM-014 |
| TE-CAM-L65 | `cam_stream_pack` | cam_stream_pack shall write the picture message of one camera of a frame (the layout of cam_stream.h), and return 0 when it does not fit. | TE-CAM-014 |
| TE-CAM-L66 | `cam_stream_watch` | cam_stream_watch shall add the client's connection to the watchers for `on` (once) and remove it for `off`; false for another word or when CAM_STREAM_WATCHERS already watch. | TE-CAM-014 |
| TE-CAM-L67 | `cam_stream_watchers` | cam_stream_watchers shall drop the watchers whose connection has closed and return how many are left. | TE-CAM-014 |
| TE-CAM-L68 | `cam_stream_poll` | cam_stream_poll shall send the left picture of a frame not sent yet to every watcher, leaving out a watcher with more than CAM_STREAM_BACKLOG unsent bytes (a page that draws slower than the cameras skips pictures instead of falling behind). | TE-CAM-014 |
| TE-CAM-L69 | `cam_mount_view` | cam_mount_view shall give where a sensor is and how it is turned now: mounted at pos (body axes from the reference point, m) with its nominal axes those of a camera of the given tilt below the body x axis, turned by the rotation vector rot. The obstacle lidar is placed this way. | TE-CAM-001 |
| TE-CAM-L70 | `cam_daylight` | cam_daylight shall return the light on the ground relative to a clear noon for a sun elevation, for the other sensors of the simulator (the lidar's background). | TE-CAM-006 |
