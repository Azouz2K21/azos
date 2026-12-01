#!/usr/bin/env python3
"""Build groundstation/data/airports.json.gz from OurAirports (public domain).

Downloads https://davidmegginson.github.io/ourairports-data/airports.csv and runways.csv (or
reads them from --src), keeps the large, medium and small airports and the heliports that have
coordinates, with their open runways, and writes one gzip-compressed compact JSON file that
groundstation/js/airports.js reads:

    {"format": "azos-airports-1", "source": "OurAirports ...", "built": "YYYY-MM-DD",
     "types": ["large_airport", "medium_airport", "small_airport", "heliport"],
     "airport": ["ident", "iata", "name", "type", "lat", "lon", "elev_m", "country",
                 "municipality", "runways"],
     "runway": ["le_ident", "he_ident", "le_lat", "le_lon", "he_lat", "he_lon",
                "heading_deg", "length_m", "width_m", "surface"],
     "rows": [[...one row per airport, fields in the order of "airport"...], ...]}

`type` is an index into "types"; `runways` is a list of rows in the order of "runway". Missing
values are null. Runway end coordinates are often missing for small airfields; the heading then
comes from the runway designator (09 -> 90 deg). Lengths and widths are metres.

Usage (from the repository root; Python 3 standard library only):

    python tools/build_airports.py                 download and build
    python tools/build_airports.py --src DIR       use airports.csv and runways.csv in DIR
"""

import argparse
import csv
import datetime
import gzip
import io
import json
import math
import os
import sys
import urllib.request

BASE = "https://davidmegginson.github.io/ourairports-data/"
TYPES = ["large_airport", "medium_airport", "small_airport", "heliport"]
FT = 0.3048
OUT = os.path.join("groundstation", "data", "airports.json.gz")


def fetch(name, src):
    if src:
        with open(os.path.join(src, name), "r", encoding="utf-8", newline="") as f:
            return f.read()
    url = BASE + name
    print("downloading", url)
    req = urllib.request.Request(url, headers={"User-Agent": "azos-build-airports/1"})
    with urllib.request.urlopen(req, timeout=120) as r:
        return r.read().decode("utf-8")


def fnum(s):
    try:
        v = float(s)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def rnd(v, dp):
    if v is None:
        return None
    r = round(v, dp)
    return int(r) if dp == 0 else r


def text(s):
    s = (s or "").strip()
    return s or None


def heading_from_ident(ident):
    """Runway designator to a heading: '09L' -> 90, '36' -> 360, 'H1' or 'N' -> None."""
    if not ident:
        return None
    digits = ""
    for ch in ident:
        if ch.isdigit():
            digits += ch
        else:
            break
    if not digits or len(digits) > 2:
        return None
    n = int(digits)
    return float(n * 10) if 1 <= n <= 36 else None


def bearing(lat1, lon1, lat2, lon2):
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def build(src):
    airports = list(csv.DictReader(io.StringIO(fetch("airports.csv", src))))
    runways = list(csv.DictReader(io.StringIO(fetch("runways.csv", src))))
    by_ref = {}
    for r in runways:
        if r.get("closed", "0").strip() == "1":
            continue
        by_ref.setdefault(r["airport_ref"], []).append(r)

    rows = []
    n_rwy = 0
    for a in airports:
        if a["type"] not in TYPES:
            continue
        lat, lon = fnum(a["latitude_deg"]), fnum(a["longitude_deg"])
        if lat is None or lon is None or abs(lat) > 90 or abs(lon) > 180:
            continue
        elev_ft = fnum(a["elevation_ft"])
        rwys = []
        for r in by_ref.get(a["id"], []):
            le, he = text(r["le_ident"]), text(r["he_ident"])
            lla = [fnum(r[k]) for k in ("le_latitude_deg", "le_longitude_deg",
                                         "he_latitude_deg", "he_longitude_deg")]
            if any(v is None for v in lla):
                lla = [None] * 4
            hdg = fnum(r["le_heading_degT"])
            if hdg is None and lla[0] is not None:
                hdg = bearing(*lla)
            if hdg is None:
                hdg = heading_from_ident(le)
            length, width = fnum(r["length_ft"]), fnum(r["width_ft"])
            rwys.append([
                le, he,
                rnd(lla[0], 6), rnd(lla[1], 6), rnd(lla[2], 6), rnd(lla[3], 6),
                rnd(hdg, 1),
                rnd(length * FT, 0) if length else None,
                rnd(width * FT, 0) if width else None,
                text(r["surface"]),
            ])
        # longest runway first: it is the one a picker offers first
        rwys.sort(key=lambda w: -(w[7] or 0))
        n_rwy += len(rwys)
        rows.append([
            a["ident"].strip(),
            text(a["iata_code"]),
            (a["name"] or "").strip(),
            TYPES.index(a["type"]),
            rnd(lat, 6), rnd(lon, 6),
            rnd(elev_ft * FT, 1) if elev_ft is not None else None,
            text(a["iso_country"]),
            text(a["municipality"]),
            rwys,
        ])
    # large first, then medium, small, heliports; alphabetical within a type
    rows.sort(key=lambda r: (r[3], r[0]))
    doc = {
        "format": "azos-airports-1",
        "source": "OurAirports (https://ourairports.com/data/), public domain",
        "built": datetime.date.today().isoformat(),
        "types": TYPES,
        "airport": ["ident", "iata", "name", "type", "lat", "lon", "elev_m", "country",
                    "municipality", "runways"],
        "runway": ["le_ident", "he_ident", "le_lat", "le_lon", "he_lat", "he_lon",
                   "heading_deg", "length_m", "width_m", "surface"],
        "rows": rows,
    }
    return doc, n_rwy


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--src", help="folder holding airports.csv and runways.csv (default: download)")
    ap.add_argument("--out", default=OUT, help="output file (default %(default)s)")
    args = ap.parse_args()
    doc, n_rwy = build(args.src)
    raw = json.dumps(doc, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
    os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
    # mtime=0: the same data gives the same bytes (no spurious changes in git)
    with open(args.out, "wb") as f:
        with gzip.GzipFile(fileobj=f, mode="wb", compresslevel=9, mtime=0) as g:
            g.write(raw)
    counts = [sum(1 for r in doc["rows"] if r[3] == i) for i in range(len(TYPES))]
    print("%d airports (%s), %d runways" % (
        len(doc["rows"]), ", ".join("%d %s" % (c, t) for c, t in zip(counts, TYPES)), n_rwy))
    print("wrote %s: %.2f MB (%.2f MB uncompressed)" % (
        args.out, os.path.getsize(args.out) / 1e6, len(raw) / 1e6))
    return 0


if __name__ == "__main__":
    sys.exit(main())
