#!/usr/bin/env python3
"""Build a terrain grid for the simulator (sim/terrain.h) around an origin.

Fetches elevation tiles (AWS Terrain Tiles, terrarium PNG encoding, open data:
https://registry.opendata.aws/terrain-tiles/) around the origin, resamples them onto the
simulator's flat frame (north and east from the origin, the azimuthal-equidistant projection of
groundstation/js/geo.js) and writes a grid file the simulator loads after `geo origin`:

    terrain_cache/<lat>_<lon>.azt     heights above the origin's elevation, float32

The origin's elevation is the terrain height at the origin unless --elev is given; the ground
station sends the same value with `geo origin`, so the aircraft sits on the ground at the origin.
Downloaded tiles are kept in terrain_cache/tiles/ (gitignored) and reused.

A route flown from the origin (--route) also gets patches along it, in the origin's frame:

    terrain_cache/<lat>_<lon>_n<i>_e<j>.azt   20 km squares on a lattice centred on the origin

covering 9 km either side of every leg at 60 m, beyond the origin's grid (built too when
missing): the 8 km of the minimum safe altitude of a leg (sim/route_plan.h) and a margin.
Patches already there are reused, so a second route from the same origin only adds what is
new. The simulator loads every grid made for the origin on `geo origin` (START AT), so its
ground (skids, crash detection, radar altimeter, FMS) is the real terrain along the whole flight;
off them it holds the nearest grid's edge height, and without any grid it is flat. About 0.5 MB
per patch, some 40 MB for a 540 km route, plus the elevation tiles; --out puts the grids and the
tiles elsewhere (e.g. D:/AzosIG/terrain_cache, then start the simulator with --terrain there).

The simulator runs this tool itself for the MISSION tab's BUILD TERRAIN (sim/terrain_job.c): with
--progress every step is a line "PROGRESS <done> <total> <what>" on standard output (and in the
--log file), and the last line is "DONE <text>" or "FAILED <reason>" (exit status 0 or 1). Nothing but the elevation tiles
is ever fetched, and only those missing from the tile cache: a second run needs no network.

Usage (from the repository root; Python 3 standard library only):

    python tools/build_terrain.py --airport KSEA                 airport reference point
    python tools/build_terrain.py --airport EGLL --spot 27L      a runway threshold or helipad
    python tools/build_terrain.py --lat 46.5 --lon 7.6 [--elev 1200] [--size-km 40] [--spacing 30]
    python tools/build_terrain.py --route=KLAX/KSFO              origin KLAX, patches to KSFO
    python tools/build_terrain.py --route=KPDX/45.55,-122.10/KTTD   through a point (lat,lon)

--route takes airport codes and lat,lon points separated by "/" (the first is the origin: an
airport's reference point, as the ground station's START AT); --corridor-km, --patch-km and
--route-spacing change the corridor, the patch size and their spacing.

Elevation data: Mapzen Terrain Tiles on AWS (open data). Attribution: see THIRD_PARTY.md
(SRTM, GMTED2010, ETOPO1, NED, and others; https://github.com/tilezen/joerd/blob/master/docs/attribution.md).
"""

import argparse
import gzip
import json
import math
import os
import struct
import sys
import time
import urllib.request
import zlib

TILE_URL = "https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{z}/{x}/{y}.png"
CACHE = "terrain_cache"
AIRPORTS = os.path.join("groundstation", "data", "airports.json.gz")
MAGIC = b"AZOSTER1"

WGS84_A = 6378137.0
WGS84_F = 1 / 298.257223563
WGS84_E2 = WGS84_F * (2 - WGS84_F)


def gaussian_radius(lat_deg):
    s = math.sin(math.radians(lat_deg))
    w = 1 - WGS84_E2 * s * s
    m = WGS84_A * (1 - WGS84_E2) / w ** 1.5
    n = WGS84_A / math.sqrt(w)
    return math.sqrt(m * n)


def to_geo(n, e, lat0, lon0, R):
    """Simulator north/east (m) about the origin to lat/lon (deg): as geo.js toGeo."""
    d = math.hypot(n, e)
    if d < 1e-6:
        return lat0, lon0
    brg = math.atan2(e, n)
    ang = d / R
    p1 = math.radians(lat0)
    p2 = math.asin(math.sin(p1) * math.cos(ang) + math.cos(p1) * math.sin(ang) * math.cos(brg))
    l2 = math.radians(lon0) + math.atan2(math.sin(brg) * math.sin(ang) * math.cos(p1),
                                         math.cos(ang) - math.sin(p1) * math.sin(p2))
    return math.degrees(p2), (math.degrees(l2) + 540.0) % 360.0 - 180.0


def to_local(lat, lon, lat0, lon0, R):
    """Latitude and longitude (deg) to simulator north/east (m) about the origin: as geo.js toLocal."""
    p1 = math.radians(lat0)
    p2 = math.radians(lat)
    dl = math.radians(lon - lon0)
    c = math.sin(p1) * math.sin(p2) + math.cos(p1) * math.cos(p2) * math.cos(dl)
    ang = math.acos(max(-1.0, min(1.0, c)))
    if ang < 1e-12:
        return 0.0, 0.0
    brg = math.atan2(math.sin(dl) * math.cos(p2), math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl))
    d = ang * R
    return d * math.cos(brg), d * math.sin(brg)


def great_circle(a, b, step_m, R):
    """Points (lat, lon) from a to b along the great circle, at most step_m apart, both ends included."""
    p1, l1 = math.radians(a[0]), math.radians(a[1])
    p2, l2 = math.radians(b[0]), math.radians(b[1])
    v1 = (math.cos(p1) * math.cos(l1), math.cos(p1) * math.sin(l1), math.sin(p1))
    v2 = (math.cos(p2) * math.cos(l2), math.cos(p2) * math.sin(l2), math.sin(p2))
    dot = max(-1.0, min(1.0, sum(x * y for x, y in zip(v1, v2))))
    ang = math.acos(dot)
    n = max(1, int(math.ceil(ang * R / step_m)))
    out = []
    for k in range(n + 1):
        t = k / float(n)
        if ang < 1e-12:
            v = v1
        else:
            s1 = math.sin((1 - t) * ang) / math.sin(ang)
            s2 = math.sin(t * ang) / math.sin(ang)
            v = tuple(s1 * x + s2 * y for x, y in zip(v1, v2))
        out.append((math.degrees(math.atan2(v[2], math.hypot(v[0], v[1]))), math.degrees(math.atan2(v[1], v[0]))))
    return out


def route_cells(track, corridor_m, patch_m, skip_box=None):
    """Lattice cells (i, j) of side patch_m, centred on the origin (cell (i, j) spans north
    (i - 1/2) to (i + 1/2) patch_m and east likewise), that come within corridor_m of a track point
    (north, east); cells wholly inside skip_box (n0, e0, n1, e1) left out. Sorted."""
    cells = set()
    for n, e in track:
        for i in range(int(math.floor((n - corridor_m) / patch_m + 0.5)), int(math.floor((n + corridor_m) / patch_m + 0.5)) + 1):
            for j in range(int(math.floor((e - corridor_m) / patch_m + 0.5)), int(math.floor((e + corridor_m) / patch_m + 0.5)) + 1):
                n0, n1 = (i - 0.5) * patch_m, (i + 0.5) * patch_m
                e0, e1 = (j - 0.5) * patch_m, (j + 0.5) * patch_m
                dn = max(n0 - n, 0.0, n - n1)
                de = max(e0 - e, 0.0, e - e1)
                if dn * dn + de * de > corridor_m * corridor_m:
                    continue
                if skip_box and n0 >= skip_box[0] and e0 >= skip_box[1] and n1 <= skip_box[2] and e1 <= skip_box[3]:
                    continue
                cells.add((i, j))
    return sorted(cells)


def parse_route(spec):
    """'KLAX/45.5,-122.1/KSFO' (or separated by ';' or spaces) -> ['KLAX', (45.5, -122.1), 'KSFO']."""
    out = []
    for part in spec.replace(";", "/").replace(" ", "/").split("/"):
        part = part.strip()
        if not part:
            continue
        if "," in part:
            la, lo = part.split(",", 1)
            out.append((float(la), float(lo)))
        else:
            out.append(part)
    return out


def merc_px(lat, lon, z):
    """Web Mercator pixel coordinates (256 px tiles) at zoom z."""
    s = 256.0 * (1 << z)
    x = (lon + 180.0) / 360.0 * s
    lr = math.radians(max(-85.05112878, min(85.05112878, lat)))
    y = (1.0 - math.log(math.tan(lr) + 1.0 / math.cos(lr)) / math.pi) / 2.0 * s
    return x, y


# ---------------------------------------------------------------------------------- PNG decoding


def png_rgb(data):
    """Decode an 8-bit RGB or RGBA PNG (no interlace) into (width, height, bytes per px, rows)."""
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise ValueError("not a PNG")
    pos = 8
    idat = []
    w = h = bpp = None
    while pos < len(data):
        ln, typ = struct.unpack(">I4s", data[pos:pos + 8])
        body = data[pos + 8:pos + 8 + ln]
        pos += 12 + ln
        if typ == b"IHDR":
            w, h, depth, ctype, _, _, inter = struct.unpack(">IIBBBBB", body)
            if depth != 8 or ctype not in (2, 6) or inter != 0:
                raise ValueError("unsupported PNG (depth %d, colour type %d)" % (depth, ctype))
            bpp = 3 if ctype == 2 else 4
        elif typ == b"IDAT":
            idat.append(body)
        elif typ == b"IEND":
            break
    raw = zlib.decompress(b"".join(idat))
    stride = w * bpp
    rows = []
    prev = bytearray(stride)
    p = 0
    for _ in range(h):
        f = raw[p]
        line = bytearray(raw[p + 1:p + 1 + stride])
        p += 1 + stride
        if f == 1:
            for i in range(bpp, stride):
                line[i] = (line[i] + line[i - bpp]) & 255
        elif f == 2:
            for i in range(stride):
                line[i] = (line[i] + prev[i]) & 255
        elif f == 3:
            for i in range(stride):
                left = line[i - bpp] if i >= bpp else 0
                line[i] = (line[i] + ((left + prev[i]) >> 1)) & 255
        elif f == 4:
            for i in range(stride):
                a = line[i - bpp] if i >= bpp else 0
                b = prev[i]
                c = prev[i - bpp] if i >= bpp else 0
                pa, pb, pc = abs(b - c), abs(a - c), abs(a + b - 2 * c)
                pr = a if (pa <= pb and pa <= pc) else (b if pb <= pc else c)
                line[i] = (line[i] + pr) & 255
        rows.append(line)
        prev = line
    return w, h, bpp, rows


def terrarium_heights(png):
    w, h, bpp, rows = png_rgb(png)
    out = []
    for line in rows:
        out.append([line[i] * 256.0 + line[i + 1] + line[i + 2] / 256.0 - 32768.0
                    for i in range(0, w * bpp, bpp)])
    return out


# ---------------------------------------------------------------------------------- tiles


class Tiles(object):
    def __init__(self, z, cache):
        self.z = z
        self.cache = cache
        self.tiles = {}
        self.fetched = 0

    def tile(self, x, y):
        key = (x, y)
        if key not in self.tiles:
            n = 1 << self.z
            path = os.path.join(self.cache, "tiles", "terrarium", str(self.z), str(x % n), "%d.png" % y)
            if os.path.exists(path):
                with open(path, "rb") as f:
                    data = f.read()
            else:
                url = TILE_URL.format(z=self.z, x=x % n, y=y)
                req = urllib.request.Request(url, headers={"User-Agent": "terrain-grid-builder/1"})
                for attempt in range(3):
                    try:
                        with urllib.request.urlopen(req, timeout=60) as r:
                            data = r.read()
                        break
                    except OSError:
                        if attempt == 2:
                            raise
                        time.sleep(1.0 + attempt)
                os.makedirs(os.path.dirname(path), exist_ok=True)
                with open(path, "wb") as f:
                    f.write(data)
                self.fetched += 1
            self.tiles[key] = terrarium_heights(data)
        return self.tiles[key]

    def height(self, lat, lon):
        """Bilinear height (m above mean sea level) at a point."""
        x, y = merc_px(lat, lon, self.z)
        x -= 0.5  # pixel centres
        y -= 0.5
        x0 = math.floor(x)
        y0 = math.floor(y)
        fx = x - x0
        fy = y - y0

        last = 256 * (1 << self.z) - 1

        def px(ix, iy):
            iy = max(0, min(last, iy))  # x wraps round the globe, y stops at the edges
            return self.tile(ix >> 8, iy >> 8)[iy & 255][ix & 255]

        h00 = px(x0, y0)
        h10 = px(x0 + 1, y0)
        h01 = px(x0, y0 + 1)
        h11 = px(x0 + 1, y0 + 1)
        return (1 - fy) * ((1 - fx) * h00 + fx * h10) + fy * ((1 - fx) * h01 + fx * h11)


# ---------------------------------------------------------------------------------- main


def sea_floor(origin_raw):
    """Lowest height kept, m above MSL. The elevation data holds sea-bed depths (and noise in
    them): below mean sea level is water, whose surface is at 0 m. Only when the origin itself is
    below sea level (the Dead Sea, a polder) is lower ground kept, down to 50 m below it. The
    ground station's satellite world uses the same rule (groundstation/js/world/terrarium.js)."""
    return 0.0 if origin_raw >= -1.0 else origin_raw - 50.0


def airport_spot(ident, spot):
    with gzip.open(AIRPORTS, "rt", encoding="utf-8") as f:
        doc = json.load(f)
    A, R = doc["airport"], doc["runway"]
    for row in doc["rows"]:
        if row[0].upper() == ident.upper() or (row[1] or "").upper() == ident.upper():
            a = dict(zip(A, row))
            if not spot or spot.upper() == "ARP":
                return a["lat"], a["lon"], a["ident"]
            for rw in a["runways"]:
                r = dict(zip(R, rw))
                for end in ("le", "he"):
                    if (r[end + "_ident"] or "").upper() == spot.upper() and r[end + "_lat"] is not None:
                        return r[end + "_lat"], r[end + "_lon"], "%s %s" % (a["ident"], spot.upper())
            raise SystemExit("%s has no runway end or helipad %s with coordinates" % (a["ident"], spot))
    raise SystemExit("no airport %s in %s" % (ident, AIRPORTS))


def zoom_for(spacing, lat):
    """Finest tile zoom needed for a grid spacing at a latitude (8..15)."""
    z = 8
    while z < 15 and 156543.03392 * math.cos(math.radians(lat)) / (1 << z) > spacing * 0.9:
        z += 1
    return z


def write_grid(path, lat, lon, elev, spacing, n0, e0, heights):
    ny, nx = len(heights), len(heights[0])
    tmp = path + ".part"
    with open(tmp, "wb") as f:
        f.write(MAGIC)
        f.write(struct.pack("<6d2I", lat, lon, elev, spacing, n0, e0, nx, ny))
        for row in heights:
            f.write(struct.pack("<%df" % nx, *row))
    os.replace(tmp, path)  # never a half-written grid under the real name


def read_header(path):
    """(lat, lon, elev, spacing, n0, e0, nx, ny) of a grid file, or None."""
    try:
        with open(path, "rb") as f:
            hdr = f.read(64)
    except OSError:
        return None
    if len(hdr) != 64 or hdr[:8] != MAGIC:
        return None
    return struct.unpack("<6d2I", hdr[8:])


PROGRESS = False  # --progress: one line a step for the program that runs this tool
LOG = None        # --log: the same lines appended to a file, for a program that cannot read a pipe


def report(line):
    """A line for the program that runs this tool: standard output and the --log file."""
    sys.stdout.write(line + "\n")
    sys.stdout.flush()
    if LOG:
        with open(LOG, "a", encoding="utf-8") as f:
            f.write(line + "\n")


def progress(done, total, what):
    """A step for the simulator's BUILD TERRAIN job (sim/terrain_job.c)."""
    if PROGRESS:
        report("PROGRESS %d %d %s" % (done, total, what))


def sample_grid(tiles, lat, lon, R, elev, floor, spacing, n0, e0, nx, ny, label):
    """Heights above elev on a grid in the origin's frame (row 0 south)."""
    heights = []
    t0 = time.time()
    for r in range(ny):
        north = n0 + r * spacing
        row = []
        for c in range(nx):
            la, lo = to_geo(north, e0 + c * spacing, lat, lon, R)
            row.append(max(tiles.height(la, lo), floor) - elev)
        heights.append(row)
        if not PROGRESS and (r % 100 == 0 or r == ny - 1):
            sys.stdout.write("\r  %s: row %d of %d, %d tiles downloaded" % (label, r + 1, ny, tiles.fetched))
            sys.stdout.flush()
    if not PROGRESS:
        sys.stdout.write("  %.0f s\n" % (time.time() - t0))
    return heights


def resolve(point):
    """An airport code or a (lat, lon) pair -> (lat, lon, label)."""
    if isinstance(point, tuple):
        return point[0], point[1], "%.5f %.5f" % point
    return airport_spot(point, None)


def build_route(args, ap):
    points = [resolve(p) for p in parse_route(args.route)]
    if len(points) < 2:
        ap.error("--route needs a departure and at least one more point, e.g. --route=KLAX/KSFO")
    lat, lon, label = points[0]
    if any(abs(p[0]) > 84.0 for p in points):
        ap.error("latitude beyond 84 deg: no tiles there")
    R = gaussian_radius(lat)
    spacing = max(5.0, min(500.0, args.route_spacing))
    patch_m = max(1.0, args.patch_km) * 1000.0
    patch_m = round(patch_m / spacing) * spacing  # whole cells, so neighbours share their edge points
    npts = int(round(patch_m / spacing)) + 1
    if npts > 4000:
        ap.error("a patch of %.0f km at %.0f m has more than 4000 points a side" % (patch_m / 1000.0, spacing))
    corridor_m = max(0.0, args.corridor_km) * 1000.0
    os.makedirs(args.out, exist_ok=True)

    # the origin's own grid first (finer, checked first by the simulator), when it is missing
    origin_path = os.path.join(args.out, "%.5f_%.5f.azt" % (lat, lon))
    tiles_o = Tiles(args.zoom or zoom_for(args.spacing, lat), args.out)
    raw_origin = tiles_o.height(lat, lon)
    floor = sea_floor(raw_origin)
    elev = max(raw_origin, floor) if args.elev is None else args.elev
    hdr = read_header(origin_path)
    progress(0, 1, "origin grid")
    if hdr is None:
        sp = max(5.0, min(500.0, args.spacing))
        n = max(2, min(4000, int(round(args.size_km * 1000.0 / sp)) + 1))
        half = (n - 1) * sp / 2.0
        print("origin %s: %.6f %.6f, elevation used %.1f m; its grid %d x %d at %.0f m" % (label, lat, lon, elev, n, n, sp))
        write_grid(origin_path, lat, lon, elev, sp, -half, -half,
                   sample_grid(tiles_o, lat, lon, R, elev, floor, sp, -half, -half, n, n, "origin grid"))
        hdr = read_header(origin_path)
    else:
        print("origin %s: %.6f %.6f; its grid is there (%s)" % (label, lat, lon, origin_path))
    o_sp, o_n0, o_e0, o_nx, o_ny = hdr[3], hdr[4], hdr[5], hdr[6], hdr[7]
    skip_box = (o_n0, o_e0, o_n0 + (o_ny - 1) * o_sp, o_e0 + (o_nx - 1) * o_sp)

    # the track in the origin's frame, a point every 500 m along each great-circle leg
    track = []
    length = 0.0
    for a, b in zip(points[:-1], points[1:]):
        leg = [to_local(la, lo, lat, lon, R) for la, lo in great_circle(a[:2], b[:2], 500.0, R)]
        length += sum(math.hypot(q[0] - p[0], q[1] - p[1]) for p, q in zip(leg[:-1], leg[1:]))
        track += leg
    cells = route_cells(track, corridor_m, patch_m, skip_box)
    print("route %s: %.0f km, %d patches of %.0f km at %.0f m (%d x %d points), %.0f km either side"
          % (" - ".join(p[2] for p in points), length / 1000.0, len(cells), patch_m / 1000.0, spacing, npts, npts,
             corridor_m / 1000.0))
    tiles = Tiles(args.zoom or zoom_for(spacing, lat), args.out)
    made = kept = 0
    lo_h, hi_h = float("inf"), float("-inf")
    for k, (i, j) in enumerate(cells):
        n0, e0 = (i - 0.5) * patch_m, (j - 0.5) * patch_m
        path = os.path.join(args.out, "%.5f_%.5f_n%+04d_e%+04d.azt" % (lat, lon, i, j))
        progress(k, len(cells), "patch %d of %d, %d tiles downloaded" % (k + 1, len(cells), tiles.fetched + tiles_o.fetched))
        h = read_header(path)
        if h is not None and not args.force and abs(h[3] - spacing) < 1e-6 and h[6] == npts and h[7] == npts \
                and abs(h[4] - n0) < 1e-3 and abs(h[5] - e0) < 1e-3:
            kept += 1
            continue
        heights = sample_grid(tiles, lat, lon, R, elev, floor, spacing, n0, e0, npts, npts, "patch n%+d e%+d" % (i, j))
        write_grid(path, lat, lon, elev, spacing, n0, e0, heights)
        lo_h = min(lo_h, min(min(r) for r in heights))
        hi_h = max(hi_h, max(max(r) for r in heights))
        made += 1
    size = sum(os.path.getsize(os.path.join(args.out, "%.5f_%.5f_n%+04d_e%+04d.azt" % (lat, lon, i, j))) for i, j in cells)
    print("patches: %d made, %d already there, %.1f MB in all%s; %d elevation tiles downloaded"
          % (made, kept, size / 1e6, (", new ones %.0f to %.0f m about the origin" % (lo_h, hi_h)) if made else "",
             tiles.fetched + tiles_o.fetched))
    print("in the ground station START AT %s (or: geo origin %.6f %.6f <elevation>): the simulator loads them all"
          % (label, lat, lon))
    progress(len(cells), len(cells), "done")
    if PROGRESS:
        report("DONE %d patches made, %d already there, %.0f km, %d tiles downloaded"
               % (made, kept, length / 1000.0, tiles.fetched + tiles_o.fetched))
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--airport", help="ICAO or IATA code: origin at its reference point")
    ap.add_argument("--spot", help="with --airport: runway end (e.g. 27L) or helipad (e.g. H1)")
    ap.add_argument("--lat", type=float, help="origin latitude, deg")
    ap.add_argument("--lon", type=float, help="origin longitude, deg")
    ap.add_argument("--elev", type=float, help="origin elevation, m (default: the terrain there)")
    ap.add_argument("--size-km", type=float, default=40.0, help="grid side, km (default 40)")
    ap.add_argument("--spacing", type=float, default=30.0, help="grid spacing, m (default 30)")
    ap.add_argument("--zoom", type=int, help="tile zoom 8..15 (default: finest needed for the spacing)")
    ap.add_argument("--out", default=CACHE, help="output folder (default %(default)s)")
    ap.add_argument("--route", help="patches along a route from the origin: points separated by '/', each an "
                    "airport code or lat,lon, e.g. --route=KLAX/KSFO")
    ap.add_argument("--corridor-km", type=float, default=9.0, help="--route: terrain either side of the legs, km (default 9)")
    ap.add_argument("--patch-km", type=float, default=20.0, help="--route: patch side, km (default 20)")
    ap.add_argument("--route-spacing", type=float, default=60.0, help="--route: patch spacing, m (default 60)")
    ap.add_argument("--force", action="store_true", help="--route: make the patches again even when they are there")
    ap.add_argument("--progress", action="store_true", help="one line a step for the program that runs the tool "
                    "(PROGRESS <done> <total> <what>, then DONE ... or FAILED ...)")
    ap.add_argument("--log", help="with --progress: write those lines to this file too (it is started empty)")
    args = ap.parse_args()
    global PROGRESS, LOG
    PROGRESS = args.progress
    if args.log and PROGRESS:
        LOG = args.log
        d = os.path.dirname(LOG)
        if d:
            os.makedirs(d, exist_ok=True)
        open(LOG, "w").close()
    if args.zoom:
        args.zoom = max(8, min(15, args.zoom))
    if args.route:
        if not PROGRESS:
            return build_route(args, ap)
        try:
            return build_route(args, ap)
        except SystemExit as e:  # an argument or an airport that is not known
            report("FAILED %s" % (e.code if isinstance(e.code, str) else "arguments"))
            return 1
        except (OSError, ValueError) as e:  # no network, a bad tile, or the folder cannot be written
            report("FAILED %s" % str(e).replace("\n", " "))
            return 1

    if args.airport:
        lat, lon, label = airport_spot(args.airport, args.spot)
    elif args.lat is not None and args.lon is not None:
        lat, lon, label = args.lat, args.lon, "%.5f %.5f" % (args.lat, args.lon)
    else:
        ap.error("give --airport, --lat and --lon, or --route")
    if abs(lat) > 84.0:
        ap.error("latitude beyond 84 deg: no tiles there")
    spacing = max(5.0, min(500.0, args.spacing))
    n = int(round(args.size_km * 1000.0 / spacing)) + 1
    n = max(2, min(4000, n))
    half = (n - 1) * spacing / 2.0
    z = args.zoom or zoom_for(spacing, lat)
    tiles = Tiles(z, args.out)
    R = gaussian_radius(lat)
    raw_origin = tiles.height(lat, lon)
    floor = sea_floor(raw_origin)
    origin_h = max(raw_origin, floor)
    elev = origin_h if args.elev is None else args.elev
    print("origin %s: %.6f %.6f, terrain %.1f m, elevation used %.1f m" % (label, lat, lon, origin_h, elev))
    print("grid %d x %d points at %.0f m (%.1f km), elevation tiles at zoom %d" % (n, n, spacing, 2 * half / 1000.0, z))
    heights = sample_grid(tiles, lat, lon, R, elev, floor, spacing, -half, -half, n, n, "grid")
    os.makedirs(args.out, exist_ok=True)
    path = os.path.join(args.out, "%.5f_%.5f.azt" % (lat, lon))
    write_grid(path, lat, lon, elev, spacing, -half, -half, heights)
    lo_h = min(min(r) for r in heights)
    hi_h = max(max(r) for r in heights)
    print("wrote %s: %.1f MB, heights %.0f to %.0f m about the origin" % (path, os.path.getsize(path) / 1e6, lo_h, hi_h))
    print("in the ground station pick this origin, or send: geo origin %.6f %.6f %.1f" % (lat, lon, elev))
    return 0


if __name__ == "__main__":
    sys.exit(main())
