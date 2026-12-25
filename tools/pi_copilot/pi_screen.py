"""Paint text on the screen plugged into the Pi (its text console), no desktop needed.

    python3 pi_screen.py "any message"      shows a message in the big letters
"""
import os
import subprocess
import sys
import time

VCSA = "/dev/vcsa1"             # rows, columns, cursor, then a letter and a colour per place
WHITE, GREEN, YELLOW, RED, CYAN, GREY = 0x0F, 0x0A, 0x0E, 0x0C, 0x0B, 0x07
BIG = {"H": "#   #|#   #|#####|#   #|#   #", "I": "#####|  #  |  #  |  #  |#####",
       "!": "  #  |  #  |  #  |     |  #  ", " ": "     |     |     |     |     "}


def paint(lines, hide=False):
    """Clear the screen and show [(text, colour), ...]. Says whether it worked."""
    try:
        with open(VCSA, "r+b", buffering=0) as f:
            rows = f.read(1)[0]
            f.seek(0)
            cols = (len(b"".join(iter(lambda: f.read(4096), b""))) - 4) // (2 * rows)   # true width
            cells = bytearray()
            for r in range(rows):
                text, colour = lines[r] if r < len(lines) else ("", GREY)
                for ch in text.encode("ascii", "replace")[:cols].ljust(cols):
                    cells += bytes((ch, colour))
            f.seek(4)
            f.write(cells)
            if hide:                                    # the blinking cursor to the last corner
                f.seek(2)
                f.write(bytes((min(cols - 1, 255), rows - 1)))
        return True
    except (OSError, ValueError):
        return False


def big(word):
    return ["   " + "   ".join("".join(c * 2 for c in BIG.get(ch, BIG[" "]).split("|")[r]) for ch in word)
            for r in range(5)]


JOBS = {"idle": "Waiting. Press Start delivery on the phone", "reset": "Starting the rotor",
        "load": "Planning the route", "engage": "Handing the route to AZOS", "drop": "Dropping the box",
        "manual": "A person is flying", "done": "Finished"}


def live(s):
    """The flight as the Pi sees it: s is what the phone page gets."""
    now = "Flying to " + str(s["dest"]) if s["job"] == "fly" else JOBS.get(s["job"], "")
    line = "-" * 70
    out = [("", GREY), ("   PI COPILOT                                    Raspberry Pi Zero 2 W", CYAN),
           ("   " + line, GREY), ("   NOW:       " + now, WHITE),
           ("   HEIGHT:    %s m        SPEED: %s mph        TO GO: %s" % (
               s["alt"], s["mph"], "-" if s["togo"] is None else "%s m" % s["togo"]), GREEN),
           ("   BOX:       %s        DELIVERED: %s" % ("on board" if s["box"] else "delivered", s["done"]), YELLOW),
           ("   WARNINGS:  " + (", ".join(s["warn"]) if s["warn"] and s["job"] not in ("idle", "reset") else "none"),
            RED if s["level"] == "WARNING" and s["job"] not in ("idle", "reset") else GREY),
           ("   " + line, GREY), ("   WHAT THE PI DECIDED:", CYAN)]
    out += [("   " + t, RED if "FAIL" in t or "CRASH" in t or "broke" in t else WHITE) for t in s["log"]]
    return paint(out)


def follow(url="http://127.0.0.1:8080/state"):
    """Show a flight that is already running, until it stops."""
    import json
    import urllib.request
    try:
        while True:
            s = json.load(urllib.request.urlopen(url, timeout=5))
            if "job" in s:
                live(s)
            time.sleep(0.5)
    except OSError:
        paint([("", GREY), ("   Flight program stopped. Start fly.cmd on the PC to fly again.", WHITE)])


def build():
    """The gauges program, compiled on the Pi when it is missing or old. None if that fails."""
    here = os.path.dirname(os.path.abspath(__file__))
    src, exe = os.path.join(here, "gauges.c"), os.path.join(here, "gauges")
    try:
        if not os.path.exists("/dev/fb0"):
            return None
        if not os.path.exists(exe) or os.path.getmtime(exe) < os.path.getmtime(src):
            print("[pi] Building the gauges (a few seconds)", flush=True)
            subprocess.run(["gcc", "-O3", "-ffast-math", "-o", exe, src, "-lm"], check=True, timeout=120)
            os.utime(exe)
        return exe
    except (OSError, subprocess.SubprocessError) as e:
        print("[pi] No gauges, text only (%s)" % e, flush=True)
        return None


def feed(p, fresh):
    """One picture's worth of numbers for gauges.c. p is the copilot, or None without AZOS."""
    if p is None:
        return "begin\nnow WAITING FOR AZOS ON THE PC\nend\n"
    s = p.view()
    now = {"fly": "FLYING TO ", "load": "PLANNING THE WAY TO ", "engage": "PLANNING THE WAY TO "}.get(s["job"])
    now = now + str(s["dest"]) if now else {"idle": "CRASHED. PRESS START ON THE PHONE" if s["crashed"] else "READY. PRESS START ON THE PHONE", "manual": "YOU ARE FLYING"}.get(
        s["job"], JOBS.get(s["job"], ""))
    out = ["begin", "now " + now.upper(), "info BOX %s   DELIVERED %d" % ("ON BOARD" if s["box"] else "NONE", s["done"]),
           "area %d %d %d %d" % tuple(s["map"]), "togo %d" % (-1 if s["togo"] is None else s["togo"]), "done %d" % s["done"]]
    out += ["%s %.2f" % (k, v if abs(v) >= 0.5 or k in ("roll", "pitch", "climb") and abs(v) >= 0.05 else 0)
            for k, v in p.gauges().items()]
    if fresh or s["job"] == "reset":
        out.append("clear")
    if s["pos"] and s["job"] != "reset":
        out.append("pos %d %d" % tuple(s["pos"]))
    going = s["dest"] if s["job"] in ("load", "engage", "fly") else None
    out += ["pad %d %d %d %s" % (n, e, name == going, name) for name, (n, e) in s["pads"].items()]
    if s["job"] not in ("idle", "reset"):
        out += ["warn %s %s" % (level[0], text) for level, text in p.cas[:4]]
    out += ["log " + t for t in s["log"][-6:]]
    return "\n".join(out).encode("ascii", "replace").decode() + "\nend\n"


def run(get_pilot):
    """Gauges ten times a second; plain text if they cannot be drawn; nothing without a screen."""
    exe = build()
    if exe:
        paint([], hide=True)
        g = subprocess.Popen([exe], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        last = None
        try:
            while True:
                t, p = time.monotonic(), get_pilot()
                g.stdin.write(feed(p, p is not last))
                g.stdin.flush()
                last = p
                if not g.stdout.readline():
                    raise OSError("code %s" % g.wait())
                time.sleep(max(0.01, 0.1 - (time.monotonic() - t)))
        except (OSError, ValueError) as e:
            print("[pi] Gauges stopped (%s), text only" % e, flush=True)
    while True:
        p = get_pilot()
        if p and not live(p.view()):
            return
        time.sleep(0.5)


if __name__ == "__main__" and sys.argv[1:] == ["follow"]:
    follow()
elif __name__ == "__main__":
    out = [("", GREY)] * 2 + [(t, GREEN) for t in big("HI !")] + [("", GREY)]
    out += [("   " + t, WHITE) for t in sys.argv[1:]]
    print("painted" if paint(out) else "could not paint")
