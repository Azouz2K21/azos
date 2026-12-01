# Google 3D Tiles budget

Google bills the Photorealistic 3D Tiles per tile request: 1,000 a month are free, then about
$6 per 1,000. AZOS has two clients that load them, the Unreal image generator
(`ig/unreal/`) and the browser ground station (through the simulator). Both count every request
in **one file per computer** and stop loading Google tiles when a cap is reached, so that the
free allowance is not exceeded by accident.

## 1. Caps

Both caps are read from `groundstation/local_config.json` (ignored by git), next to the key:

```json
{"googleMapTilesKey": "YOUR-KEY", "googleTilesMonthlyCap": 900, "googleTilesDailyCap": 300}
```

| Key | When absent | 0 | Otherwise |
|---|---|---|---|
| `googleTilesMonthlyCap` | 900 (under the free 1,000, with margin) | Google 3D off | tiles per calendar month (UTC) |
| `googleTilesDailyCap` | no daily limit | Google 3D off | tiles per calendar day (UTC) |

A value that is not a whole number >= 0 is ignored with a warning (the default applies). Both
caps are enforced; whichever is reached first stops Google tiles. The client then shows its
fallback world (the IG a flat ground, the browser its own terrain) and an on-screen message that
names the limit, and starts again by itself on the next UTC day or month (or when the file shows
room again, e.g. after the cap was raised and the client restarted).

The rule, before every decision:

```
month = file.months[this UTC month] + own pending delta
today = file.days[today UTC]         + own pending delta
stop  = monthlyCap == 0 or dailyCap == 0 or month >= monthlyCap or (dailyCap set and today >= dailyCap)
```

Tests may override the caps without touching `local_config.json`. The IG takes
`-GoogleTilesMonthlyCap=<n>` / `-GoogleTilesDailyCap=<n>` on its command line, else the
environment variables `AZOS_GOOGLE_TILES_MONTHLY_CAP` / `AZOS_GOOGLE_TILES_DAILY_CAP`.

## 2. The usage file

`%LOCALAPPDATA%\AzosIG\google_tiles_usage.json` (outside the repository, per Windows user):

```json
{"version":1,"days":{"2026-12-01":412,"2026-12-02":35},"months":{"2026-11":120,"2026-12":447}}
```

- Keys are UTC dates `YYYY-MM-DD` and months `YYYY-MM`; values are whole numbers of requests.
- Writers keep the newest 62 days and 24 months and drop older entries.
- The first IG format, `{"utcDate":"YYYY-MM-DD","requests":n}`, is read as that day and its
  month and rewritten in version 1 on the next write.
- A file that exists but cannot be read or parsed is never overwritten: the client keeps counting
  in memory (the caps still apply to its own count) and logs one error.

## 3. Writing it (every client)

Each client counts its own requests in a **pending delta** (in memory) and adds it to the file
at most every 2 s and when it exits:

1. Take the lock `google_tiles_usage.json.lock`: create it with "create new" (it fails while
   another client holds it); retry every 5 ms for up to 100 ms, then go on without it. A lock
   older than 5 s was left by a client that died: delete it. On Windows, open it with
   `FILE_FLAG_DELETE_ON_CLOSE` so that it disappears even if the process is killed.
2. Read the file (missing = empty).
3. Add the pending delta to today's and this month's entries.
4. Write the whole file to a temporary file in the same folder
   (`google_tiles_usage.json.<pid>.tmp`), then rename it over the old one
   (`MoveFileEx(..., MOVEFILE_REPLACE_EXISTING)`, `os.replace`); retry the rename up to 5 times,
   5 ms apart, on a sharing violation (another client is reading the file).
5. Release the lock (close and delete it).
6. On success set the pending delta to 0; on failure keep it for the next attempt.

Readers never see a half-written file, because the rename replaces it in one step. The lock
stops two writers from reading the same old totals and losing one of the deltas.

## 4. What is counted

- **Unreal IG**: every HTTP request whose URL contains `://tile.googleapis.com/` (the tileset
  root, its sub-trees and every tile), through `FHttpManager::SetRequestAddedDelegate`, which
  sees all requests Cesium for Unreal makes. Code: `ig/unreal/AzosIG/Source/AzosIG/Private/AzosTileBudget.cpp`
  and `AzosIGDirector.cpp` (caps, fallback, screen text).
- **Browser ground station**: its tile requests, reported to the simulator, which adds them to the
  same file with the same steps (see the ground station's documentation).

Every request is counted, also those Google may not bill (root and sub-tree requests, retries,
errors), so the figure is an upper bound on the bill. Requests made while a client is running
but before its next flush are in its pending delta and already count against its own caps; other
clients see them within 2 s.

## 5. On screen

The IG shows a line at the bottom of the picture, above Google's attribution:

```
Google 3D Tiles (UTC): today 212 (no cap), month 447 (cap 900)
```

and when a cap stops the tiles, in amber:

```
GOOGLE 3D TILES MONTHLY CAP REACHED (900 / 900 tiles this month, UTC; until the 1st of next month): flat ground. ...
```

The ground station's IG card and map show the same totals and caps.

## 6. Limits of the scheme

- The count is per Windows user on one computer. Two computers, or the same key used by another
  program, each count only their own requests: Google's console is the reference for the bill.
- A client that is killed loses its pending delta (at most 2 s of requests).
- Clients that do not take the lock can still lose a delta when they write at the same instant
  as another client.

## 7. Fewer tiles per view (the IG's low-tile profile)

Measured on 2026-12-01 at KSEA (ground chase view at the gate, 1920x1080, horizontal field of
view 70 deg) with Cesium for Unreal's defaults (screen-space error 16, ancestors and siblings
preloaded): the IG made **397 requests in about 4 s** and was then stopped by a 400 test cap,
before the view had loaded. By depth in Google's tile tree (plus `root.json`):

| Depth | Geometric error (m) | Sub-trees (.json) | Tiles (.glb) |
|---|---|---|---|
| 2-8 | 16,436-525,958 | 7 | 57 |
| 9-13 | 1,027-8,218 | 76 | 169 |
| 14-18 | 64-514 | 14 | 26 |
| 19-25 | 2-32 | 26 | 21 |

Only 47 tiles were finer than 1 km of geometric error; the rest were sub-tree indexes and coarse
tiles out to the horizon and beyond (bounds up to thousands of km away), which a view along the
ground takes in because Cesium does not cull below the horizon. A selection model (the traversal
re-run over the tree those requests revealed) puts the full view at about 1,500-2,000 requests
with the defaults, and gives, per view, the requests without ancestor loads (lower bounds: some
needed sub-trees were never fetched, each worth one request or more):

| View | SSE 16, no limit | SSE 32, 25 km | SSE 32, 4 km | SSE 64, 4 km |
|---|---|---|---|---|
| Ground chase at the gate | 1,026 + 269 unfetched sub-trees | 255 + 62 | 188 + 60 | 110 + 28 |
| 300 m, north to downtown (18 km) | 899 + 150 | 181 + 24 | 114 + 22 (no downtown) | 78 + 12 |

So the Google world loads with a **low-tile profile** (`[AzosIG]` in `Config/DefaultGame.ini`,
each key also on the command line):

| Key | Default | Effect |
|---|---|---|
| `GoogleScreenSpaceError` | 32 | coarser level of detail than Cesium's 16 (about half the tiles) |
| `GooglePreload` | False | no ancestors or siblings loaded ahead of need; descendants are not "kicked" for their parent (loading descendant limit 1,000,000), so only the tiles drawn in the end are requested |
| `GoogleMaxLoadKm` | 4 | tiles wholly farther than this from the camera are neither requested nor drawn (`UAzosTileExcluder`); the ground beyond stays empty. Raise it for a view of a distant city (`-GoogleMaxLoadKm=25`) |
| `GoogleSimultaneousLoads` | 8 | requests in flight (20 by default): a cap stops the loading with fewer requests already sent |
| `FrozenView` | False | `-AzosFrozenView` with `-AzosShotDir=<dir> -AzosShotEvery=0`: the tilesets load nothing except while a requested picture waits for its tiles; after the picture they stay as they are (Cesium's `SuspendUpdate`), so moving the camera to the next view costs nothing |

Cesium's fog culling stays on and holes are allowed (`ForbidHoles` off), as by default. Each
requested picture logs its own request count (`Screenshot ... HTTP requests for it n, Google m`).

**Caching.** The Map Tiles API policies forbid storing or prefetching content beyond what the
HTTP cache headers allow, and ask clients to honour `max-age`, `must-revalidate` and `private`.
Google's tiles come with `Cache-Control: private, max-age=14400, must-revalidate` (4 h), the root
with `max-age=0`. Cesium for Unreal keeps answers in its local request cache
(`cesium-request-cache.sqlite` in the project or package folder; not in git) for that lifetime
and revalidates them afterwards, so a view taken again within 4 h costs no tile requests (the
HTTP hook counts only real requests). The IG removes expired answers from the cache when it
starts. Preloading is off, so nothing is fetched ahead of need. Note that the cache file also
holds the request headers, the key among them, for as long as an answer is kept: it is a local
file like `local_config.json`, never to be shared or committed.
