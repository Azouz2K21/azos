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

Usage (from the repository root; Python 3 standard library only):

    python tools/build_terrain.py --airport KSEA                 airport reference point
    python tools/build_terrain.py --airport EGLL --spot 27L      a runway threshold or helipad
    python tools/build_terrain.py --lat 46.5 --lon 7.6 [--elev 1200] [--size-km 40] [--spacing 30]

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
                req = urllib.request.Request(url, headers={"User-Agent": "azos-build-terrain/1"})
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
    args = ap.parse_args()

    if args.airport:
        lat, lon, label = airport_spot(args.airport, args.spot)
    elif args.lat is not None and args.lon is not None:
        lat, lon, label = args.lat, args.lon, "%.5f %.5f" % (args.lat, args.lon)
    else:
        ap.error("give --airport or --lat and --lon")
    if abs(lat) > 84.0:
        ap.error("latitude beyond 84 deg: no tiles there")
    spacing = max(5.0, min(500.0, args.spacing))
    n = int(round(args.size_km * 1000.0 / spacing)) + 1
    n = max(2, min(4000, n))
    half = (n - 1) * spacing / 2.0
    if args.zoom:
        z = max(8, min(15, args.zoom))
    else:
        z = 8
        while z < 15 and 156543.03392 * math.cos(math.radians(lat)) / (1 << z) > spacing * 0.9:
            z += 1
    tiles = Tiles(z, args.out)
    R = gaussian_radius(lat)
    raw_origin = tiles.height(lat, lon)
    floor = sea_floor(raw_origin)
    origin_h = max(raw_origin, floor)
    elev = origin_h if args.elev is None else args.elev
    print("origin %s: %.6f %.6f, terrain %.1f m, elevation used %.1f m" % (label, lat, lon, origin_h, elev))
    print("grid %d x %d points at %.0f m (%.1f km), elevation tiles at zoom %d" % (n, n, spacing, 2 * half / 1000.0, z))
    heights = []
    t0 = time.time()
    for r in range(n):
        north = -half + r * spacing
        row = []
        for c in range(n):
            la, lo = to_geo(north, -half + c * spacing, lat, lon, R)
            row.append(max(tiles.height(la, lo), floor) - elev)
        heights.append(row)
        if r % 100 == 0 or r == n - 1:
            sys.stdout.write("\r  row %d of %d, %d tiles downloaded" % (r + 1, n, tiles.fetched))
            sys.stdout.flush()
    print("\n  %.0f s" % (time.time() - t0))
    os.makedirs(args.out, exist_ok=True)
    path = os.path.join(args.out, "%.5f_%.5f.azt" % (lat, lon))
    with open(path, "wb") as f:
        f.write(MAGIC)
        f.write(struct.pack("<6d2I", lat, lon, elev, spacing, -half, -half, n, n))
        for row in heights:
            f.write(struct.pack("<%df" % n, *row))
    lo_h = min(min(r) for r in heights)
    hi_h = max(max(r) for r in heights)
    print("wrote %s: %.1f MB, heights %.0f to %.0f m about the origin" % (path, os.path.getsize(path) / 1e6, lo_h, hi_h))
    print("in the ground station pick this origin, or send: geo origin %.6f %.6f %.1f" % (lat, lon, elev))
    return 0


if __name__ == "__main__":
    sys.exit(main())
