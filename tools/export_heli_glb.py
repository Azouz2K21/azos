#!/usr/bin/env python3
"""Write the ground station's helicopter model as binary glTF (assets/models/azos_heli.glb).

The model is built by the same procedural code as the 3D view (groundstation/js/heli_model.js and
cockpit.js) on the page groundstation/tools/export_heli.html, which uses the three.js
GLTFExporter. This script serves groundstation/ on a local port, opens that page in headless
Chrome, reads the result over the DevTools protocol, checks the file and the documented node
names (docs/design/heli-model.md) and writes it. Standard library only.

usage: python tools/export_heli_glb.py [--out PATH] [--chrome PATH] [--timeout S] [--list]
Chrome is found from --chrome, the CHROME environment variable, or the usual install locations.
"""
import argparse
import base64
import functools
import http.server
import json
import os
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import urllib.parse
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GS_DIR = os.path.join(ROOT, "groundstation")
PAGE = "tools/export_heli.html"
DEFAULT_OUT = os.path.join(ROOT, "assets", "models", "azos_heli.glb")
GLB_MAGIC = 0x46546C67  # 'glTF'
GLB_VERSION = 2
CHUNK_JSON = 0x4E4F534A  # 'JSON'
CHUNK_BIN = 0x004E4942  # 'BIN'
GLB_ALIGN = 4  # bytes, chunk and buffer view alignment

# articulated nodes that must be in the file (docs/design/heli-model.md); {i} = main rotor blade,
# {k} = fenestron blade, both counted from the file itself
REQUIRED = [
    "azos_heli", "heli", "fuselage", "mr_head", "mr_mast", "mr_hub",
    "mr_swash_stationary", "mr_swash_rotating",
    "mr_servo_fwd_body", "mr_servo_fwd_rod", "mr_servo_left_body", "mr_servo_left_rod",
    "mr_servo_right_body", "mr_servo_right_rod",
    "mr_blade{i}_azimuth", "mr_blade{i}_flap", "mr_blade{i}_lag", "mr_blade{i}_pitch", "mr_blade{i}",
    "mr_blade{i}_horn", "mr_blade{i}_horn_tip", "mr_pitchlink{i}",
    "tr_fan", "tr_hub", "tr_blade{k}_azimuth", "tr_blade{k}", "tr_servo_body", "tr_servo_rod",
    "skid_left", "skid_right", "skid_crosstube_front_left", "skid_crosstube_rear_right",
    "door_front_left", "door_front_right", "door_slide_left", "door_slide_right",
    "ck_cyclic_left", "ck_cyclic_right", "ck_collective_left", "ck_collective_right",
    "ck_pedal_left_l", "ck_pedal_left_r", "ck_pedal_right_l", "ck_pedal_right_r",
    "ck_panel", "ck_lamp_master_warning", "ck_lamp_master_caution", "ck_eng_switch_1", "ck_eng_switch_2",
    "ck_seat_left", "ck_seat_right", "pilot",
    "light_nav_left", "light_nav_right", "light_nav_tail", "light_beacon_top", "light_beacon_bottom",
    "light_strobe_left", "light_strobe_right", "light_landing",
]

# live display surfaces (docs/design/heli-model.md, "Cockpit"): node and material of the same name,
# texture coordinates spanning 0..1 with (0, 0) at the top-left of the picture
SCREENS = ["SCREEN_PFD", "SCREEN_ND", "SCREEN_ENG", "SCREEN_CAS", "SCREEN_STBY"]

CHROME_CANDIDATES = [
    r"C:\Program Files\Google\Chrome\Application\chrome.exe",
    r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe",
    r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
    "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
    "google-chrome", "google-chrome-stable", "chromium", "chromium-browser", "chrome",
]


def find_chrome(arg):
    for c in [arg, os.environ.get("CHROME")] + CHROME_CANDIDATES:
        if not c:
            continue
        p = c if os.path.isfile(c) else shutil.which(c)
        if p:
            return p
    sys.exit("export_heli_glb: Chrome not found; pass --chrome PATH or set CHROME")


class Handler(http.server.SimpleHTTPRequestHandler):
    """Static files with JavaScript served as such (module scripts need it on every platform)."""
    extensions_map = dict(http.server.SimpleHTTPRequestHandler.extensions_map,
                          **{".js": "text/javascript", ".mjs": "text/javascript", ".html": "text/html"})

    def log_message(self, fmt, *args):
        pass


class WebSocket:
    """Just enough of RFC 6455 for the DevTools protocol (text frames, client masking)."""

    def __init__(self, url, timeout):
        u = urllib.parse.urlparse(url)
        self.sock = socket.create_connection((u.hostname, u.port), timeout=timeout)
        key = base64.b64encode(os.urandom(16)).decode()
        self.sock.sendall(("GET %s HTTP/1.1\r\nHost: %s:%d\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                           "Sec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n"
                           % (u.path, u.hostname, u.port, key)).encode())
        head = b""
        while b"\r\n\r\n" not in head:
            d = self.sock.recv(1)
            if not d:
                raise ConnectionError("DevTools closed the connection during the handshake")
            head += d
        if b" 101 " not in head.split(b"\r\n")[0]:
            raise ConnectionError("DevTools refused the WebSocket: %r" % head[:120])
        self.buf = b""
        self.next_id = 0

    def _send(self, text):
        data = text.encode()
        mask = os.urandom(4)
        n = len(data)
        if n < 126:
            hdr = struct.pack("!BB", 0x81, 0x80 | n)
        elif n < 65536:
            hdr = struct.pack("!BBH", 0x81, 0x80 | 126, n)
        else:
            hdr = struct.pack("!BBQ", 0x81, 0x80 | 127, n)
        self.sock.sendall(hdr + mask + bytes(b ^ mask[i % 4] for i, b in enumerate(data)))

    def _need(self, n):
        while len(self.buf) < n:
            d = self.sock.recv(1 << 20)
            if not d:
                raise ConnectionError("DevTools connection closed")
            self.buf += d

    def _recv(self):
        msg = b""
        while True:
            self._need(2)
            fin = self.buf[0] & 0x80
            n = self.buf[1] & 0x7F
            hl = 2
            if n == 126:
                self._need(4)
                n = struct.unpack("!H", self.buf[2:4])[0]
                hl = 4
            elif n == 127:
                self._need(10)
                n = struct.unpack("!Q", self.buf[2:10])[0]
                hl = 10
            self._need(hl + n)
            msg += self.buf[hl:hl + n]
            self.buf = self.buf[hl + n:]
            if fin:
                return json.loads(msg)

    def call(self, method, **params):
        self.next_id += 1
        self._send(json.dumps({"id": self.next_id, "method": method, "params": params}))
        while True:
            m = self._recv()
            if m.get("id") == self.next_id:
                if "error" in m:
                    raise RuntimeError("%s: %s" % (method, m["error"]))
                return m.get("result", {})

    def evaluate(self, expr):
        r = self.call("Runtime.evaluate", expression=expr, returnByValue=True)
        if "exceptionDetails" in r:
            raise RuntimeError("page script failed: %s" % json.dumps(r["exceptionDetails"])[:400])
        return r["result"].get("value")


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def check_glb(data):
    """Validate the GLB container; return the parsed glTF JSON."""
    if len(data) < 20:
        raise ValueError("file too short for GLB")
    magic, version, length = struct.unpack("<III", data[:12])
    if magic != GLB_MAGIC or version != GLB_VERSION or length != len(data):
        raise ValueError("not a GLB 2.0 file (magic %08x version %d length %d of %d)" % (magic, version, length, len(data)))
    clen, ctype = struct.unpack("<II", data[12:20])
    if ctype != CHUNK_JSON:
        raise ValueError("first GLB chunk is not JSON")
    return json.loads(data[20:20 + clen].decode("utf-8"))


def canonical_images(data):
    """The same file for the same model: GLTFExporter adds each image to the buffer when its PNG
    encoding finishes, so their order varies from run to run. Put them in image order."""
    gltf = check_glb(data)
    clen = struct.unpack("<I", data[12:16])[0]
    off = 20 + clen
    blen, btype = struct.unpack("<II", data[off:off + 8])
    if btype != CHUNK_BIN:
        raise ValueError("second GLB chunk is not BIN")
    binc = data[off + 8:off + 8 + blen]
    views = gltf.get("bufferViews", [])
    blobs = [binc[v.get("byteOffset", 0):v.get("byteOffset", 0) + v["byteLength"]] for v in views]
    images = [im for im in gltf.get("images", []) if "bufferView" in im]
    order = list(blobs)
    for slot, im in zip(sorted(im["bufferView"] for im in images), images):
        order[slot] = blobs[im["bufferView"]]
        im["bufferView"] = slot
    out = bytearray()
    for v, blob in zip(views, order):
        out += b"\0" * (-len(out) % GLB_ALIGN)
        v["byteOffset"] = len(out)
        v["byteLength"] = len(blob)
        out += blob
    out += b"\0" * (-len(out) % GLB_ALIGN)
    gltf["buffers"][0]["byteLength"] = len(out)
    js = json.dumps(gltf, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    js += b" " * (-len(js) % GLB_ALIGN)
    total = 12 + 8 + len(js) + 8 + len(out)
    return (struct.pack("<III", GLB_MAGIC, GLB_VERSION, total) + struct.pack("<II", len(js), CHUNK_JSON) + js
            + struct.pack("<II", len(out), CHUNK_BIN) + bytes(out))


def check_names(gltf):
    names = {n.get("name") for n in gltf.get("nodes", []) if n.get("name")}
    blades = sum(1 for n in names if n.startswith("mr_blade") and n.endswith("_pitch"))
    fans = sum(1 for n in names if n.startswith("tr_blade") and n.endswith("_azimuth"))
    missing = []
    for r in REQUIRED:
        if "{i}" in r:
            want = [r.format(i=i) for i in range(blades)] or [r.format(i=0)]
        elif "{k}" in r:
            want = [r.format(k=k) for k in range(fans)] or [r.format(k=0)]
        else:
            want = [r]
        missing += [w for w in want if w not in names]
    return names, blades, fans, missing


def check_screens(gltf):
    """Problems with the screen nodes: material name and texture coordinate range."""
    nodes = {n.get("name"): n for n in gltf.get("nodes", []) if n.get("name")}
    problems = []
    for name in SCREENS:
        node = nodes.get(name)
        if node is None or "mesh" not in node:
            problems.append("%s: no mesh node" % name)
            continue
        for prim in gltf["meshes"][node["mesh"]]["primitives"]:
            mat = gltf["materials"][prim["material"]].get("name") if "material" in prim else None
            if mat != name:
                problems.append("%s: material is %r" % (name, mat))
            acc = prim.get("attributes", {}).get("TEXCOORD_0")
            if acc is None:
                problems.append("%s: no texture coordinates" % name)
                continue
            a = gltf["accessors"][acc]
            if a.get("min") != [0, 0] or a.get("max") != [1, 1]:
                problems.append("%s: texture coordinates span %s..%s, not 0..1" % (name, a.get("min"), a.get("max")))
    return problems


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--out", default=DEFAULT_OUT, help="output .glb (default assets/models/azos_heli.glb)")
    ap.add_argument("--chrome", help="Chrome or Chromium executable")
    ap.add_argument("--timeout", type=float, default=120.0, help="seconds to wait for the export")
    ap.add_argument("--list", action="store_true", help="print every named node with its parent and position")
    args = ap.parse_args()
    chrome = find_chrome(args.chrome)

    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), functools.partial(Handler, directory=GS_DIR))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    url = "http://127.0.0.1:%d/%s" % (server.server_address[1], PAGE)
    profile = tempfile.mkdtemp(prefix="azos-export-")
    dbg = free_port()
    proc = subprocess.Popen([chrome, "--headless=new", "--remote-debugging-port=%d" % dbg, "--user-data-dir=" + profile,
                             "--no-first-run", "--no-default-browser-check", "--disable-extensions", url],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        deadline = time.time() + args.timeout
        page = None
        while page is None:
            if time.time() > deadline or proc.poll() is not None:
                sys.exit("export_heli_glb: Chrome did not open the export page (%s)" % chrome)
            try:
                targets = json.load(urllib.request.urlopen("http://127.0.0.1:%d/json/list" % dbg, timeout=2))
                page = next((t for t in targets if t.get("type") == "page" and PAGE in t.get("url", "")), None)
            except OSError:
                pass
            if page is None:
                time.sleep(0.25)
        ws = WebSocket(page["webSocketDebuggerUrl"], timeout=args.timeout)
        state = "loading"
        while True:
            state = ws.evaluate("window.__heliExport ? window.__heliExport.state : 'loading'")
            if state != "loading" or time.time() > deadline:
                break
            time.sleep(0.5)
        if state != "done":
            err = ws.evaluate("window.__heliExport ? window.__heliExport.error : 'page did not start (module load error?)'")
            sys.exit("export_heli_glb: export %s: %s" % ("timed out" if state == "loading" else "failed", err))
        data = base64.b64decode(ws.evaluate("window.__heliExport.glb"))
        nodes = ws.evaluate("window.__heliExport.nodes")
    finally:
        if os.name == "nt":
            subprocess.run(["taskkill", "/F", "/T", "/PID", str(proc.pid)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        else:
            proc.kill()
        proc.wait()
        server.shutdown()
        shutil.rmtree(profile, ignore_errors=True)

    data = canonical_images(data)
    gltf = check_glb(data)
    names, blades, fans, missing = check_names(gltf)
    if missing:
        sys.exit("export_heli_glb: nodes missing from the file: %s" % ", ".join(missing))
    bad = check_screens(gltf)
    if bad:
        sys.exit("export_heli_glb: screen surfaces: %s" % "; ".join(bad))
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, "wb") as f:
        f.write(data)
    print("wrote %s: %d bytes, %d nodes (%d named), %d meshes, %d materials, %d textures; "
          "%d main rotor blades, %d fenestron blades"
          % (os.path.relpath(args.out, ROOT), len(data), len(gltf.get("nodes", [])), len(names),
             len(gltf.get("meshes", [])), len(gltf.get("materials", [])), len(gltf.get("textures", [])), blades, fans))
    if args.list:
        for n in nodes:
            print("%-32s < %-24s %s" % (n["name"], n["parent"], " ".join("%.3f" % v for v in n["pos"])))


if __name__ == "__main__":
    main()
