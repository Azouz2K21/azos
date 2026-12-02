#!/usr/bin/env python3
"""Draw the AZOS app icon: a helicopter seen from the side on a dark rounded square.

Writes tools/app/azos.ico (16, 24, 32, 48, 64, 128 and 256 px, PNG-compressed entries: the
Start-menu shortcut's icon, tools/app/install.ps1) and the ground station's favicons
(groundstation/favicon-16.png, favicon-32.png, icon-192.png). Python standard library only; the
outputs are committed, so this is run only to change the icon:

    python tools/app/make_icon.py
"""
import math
import os
import struct
import sys
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
ICO_SIZES = (16, 24, 32, 48, 64, 128, 256)
FAVICONS = ((16, "favicon-16.png"), (32, "favicon-32.png"), (192, "icon-192.png"))

BG = (10, 22, 32)          # the ground station's dark panel
RIM = (42, 59, 73)
BODY = (58, 215, 245)      # the ground station's cyan
ROTOR = (241, 245, 247)    # white
GLASS = (10, 22, 32)


# ---- shapes: signed distance (negative inside), unit square, y down ---------------------------------

def rounded_rect(x, y, x0, y0, x1, y1, r):
    cx = min(max(x, x0 + r), x1 - r)
    cy = min(max(y, y0 + r), y1 - r)
    return math.hypot(x - cx, y - cy) - r


def ellipse(x, y, cx, cy, rx, ry):
    # approximate distance: good enough for anti-aliased edges of a gentle ellipse
    k = math.hypot((x - cx) / rx, (y - cy) / ry)
    return (k - 1.0) * min(rx, ry)


def capsule(x, y, ax, ay, bx, by, r):
    vx, vy = bx - ax, by - ay
    t = ((x - ax) * vx + (y - ay) * vy) / (vx * vx + vy * vy)
    t = min(max(t, 0.0), 1.0)
    return math.hypot(x - (ax + t * vx), y - (ay + t * vy)) - r


def circle(x, y, cx, cy, r):
    return math.hypot(x - cx, y - cy) - r


def layers(size):
    """(colour, distance function) back to front; small icons drop the fine detail."""
    small = size <= 24
    w = 1.0 / size  # one pixel in unit lengths: thin parts stay at least about a pixel wide
    rotor_r = max(0.028, 0.75 * w)
    out = [
        (RIM, lambda x, y: rounded_rect(x, y, 0.0, 0.0, 1.0, 1.0, 0.20)),
        (BG, lambda x, y: rounded_rect(x, y, 0.035, 0.035, 0.965, 0.965, 0.17)),
        # main rotor (blades across the top) and mast
        (ROTOR, lambda x, y: capsule(x, y, 0.10, 0.25, 0.86, 0.25, rotor_r)),
        (ROTOR, lambda x, y: capsule(x, y, 0.47, 0.25, 0.47, 0.38, max(0.03, 0.9 * w))),
        # fuselage, tail boom, fin
        (BODY, lambda x, y: ellipse(x, y, 0.42, 0.52, 0.24, 0.155)),
        (BODY, lambda x, y: capsule(x, y, 0.55, 0.50, 0.86, 0.45, max(0.045, 1.0 * w))),
        (BODY, lambda x, y: capsule(x, y, 0.86, 0.47, 0.88, 0.33, max(0.04, 1.0 * w))),
        # skids
        (ROTOR, lambda x, y: capsule(x, y, 0.20, 0.76, 0.62, 0.76, max(0.025, 0.8 * w))),
    ]
    if not small:
        out += [
            (ROTOR, lambda x, y: capsule(x, y, 0.30, 0.66, 0.28, 0.76, 0.018)),
            (ROTOR, lambda x, y: capsule(x, y, 0.52, 0.66, 0.54, 0.76, 0.018)),
            # cockpit glass
            (GLASS, lambda x, y: max(ellipse(x, y, 0.30, 0.50, 0.10, 0.08), -(x - 0.21))),
            # fenestron ring
            (GLASS, lambda x, y: circle(x, y, 0.875, 0.40, 0.035)),
        ]
    return out


def render(size, ss=None):
    """RGBA rows of the icon at size x size, anti-aliased by ss x ss samples per pixel."""
    ss = ss or (8 if size <= 48 else 4)
    lay = layers(size)
    rows = []
    for py in range(size):
        row = bytearray()
        for px in range(size):
            acc = [0.0, 0.0, 0.0, 0.0]
            for sy in range(ss):
                y = (py + (sy + 0.5) / ss) / size
                for sx in range(ss):
                    x = (px + (sx + 0.5) / ss) / size
                    col = None
                    for c, f in lay:
                        if f(x, y) <= 0.0:
                            col = c
                    if col is not None:
                        acc[0] += col[0]
                        acc[1] += col[1]
                        acc[2] += col[2]
                        acc[3] += 1.0
            n = ss * ss
            a = acc[3] / n
            if acc[3] > 0:
                row += bytes((round(acc[0] / acc[3]), round(acc[1] / acc[3]), round(acc[2] / acc[3]), round(a * 255)))
            else:
                row += b"\0\0\0\0"
        rows.append(bytes(row))
    return rows


def png(size, rows):
    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)
    raw = b"".join(b"\0" + r for r in rows)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", size, size, 8, 6, 0, 0, 0)) +
            chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))


def ico(images):
    """An .ico file of PNG-compressed images [(size, png bytes)] (Windows Vista and later)."""
    head = struct.pack("<HHH", 0, 1, len(images))
    off = len(head) + 16 * len(images)
    dirs = b""
    data = b""
    for size, blob in images:
        dim = 0 if size >= 256 else size
        dirs += struct.pack("<BBBBHHII", dim, dim, 0, 0, 1, 32, len(blob), off + len(data))
        data += blob
    return head + dirs + data


def main():
    cache = {}
    for s in sorted(set(ICO_SIZES) | {f[0] for f in FAVICONS}):
        cache[s] = png(s, render(s))
    with open(os.path.join(HERE, "azos.ico"), "wb") as f:
        f.write(ico([(s, cache[s]) for s in ICO_SIZES]))
    for s, name in FAVICONS:
        with open(os.path.join(REPO, "groundstation", name), "wb") as f:
            f.write(cache[s])
    print("wrote tools/app/azos.ico and groundstation/" + ", ".join(n for _, n in FAVICONS))
    return 0


if __name__ == "__main__":
    sys.exit(main())
