"""Run on the PC: starts AZOS, copies the program to the Pi and lets the Pi fly.

The Pi joins through an SSH tunnel, so AZOS stays closed to the rest of the network.
    python fly.py                 the Pi flies
    python fly.py --pc            practice without the Pi (this PC plays the Pi)
"""
import argparse
import io
import os
import subprocess
import sys
import tarfile
import threading
import time
import webbrowser

import panel_link
from azos_link import Link

HERE = os.path.dirname(os.path.abspath(__file__))
AZOS = os.path.dirname(os.path.dirname(HERE))
SITL = os.path.join(AZOS, "build", "azos_sitl" + (".exe" if os.name == "nt" else ""))
PORT = 8100
KEY = os.path.join(os.path.expanduser("~"), ".ssh", "dronepi_ed25519")
SSH = ["ssh"] + (["-i", KEY] if os.path.exists(KEY) else [])     # asks for the password without it
FILES = ["azos_link.py", "pi_copilot.py", "cockpit.py", "pi_screen.py", "gauges.c", "panel.html"]


def show_azos():
    """Put the collective lever in its detent first, so the window starts with it there."""
    link = Link(port=PORT)
    for _ in range(20):
        link.send("in 0 0 0.5 0")
        time.sleep(0.05)
    webbrowser.open("http://localhost:%d/" % PORT)
    try:
        while True:
            link.recv(("none",))
    except (OSError, ConnectionError):
        pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pi", default="pilot@dronepi.local", help="user@address of the Pi")
    ap.add_argument("--pc", action="store_true", help="no Pi: run the program on this PC")
    args = ap.parse_args()

    if not os.path.exists(SITL):
        sys.exit("Build AZOS first: run.bat or make sitl")
    os.makedirs(os.path.join(HERE, "state"), exist_ok=True)
    if not args.pc:
        print("\nCopying the program to the Pi. If it asks for the Pi's password, type it (nothing shows).")
        box = io.BytesIO()
        with tarfile.open(fileobj=box, mode="w") as t:
            for name in FILES:
                t.add(os.path.join(HERE, name), name)
        cmd = SSH + [args.pi, "mkdir -p pi-azos && tar xf - -C pi-azos"]
        if subprocess.run(cmd, input=box.getvalue()).returncode != 0:
            sys.exit("\nCould not reach the Pi. Is it on, and on the same Wi-Fi? "
                     "You can use its number instead: fly.py --pi pilot@ADDRESS")

    try:
        panel_link.serve()               # in case the Arduino panel is plugged into this PC
    except OSError as e:
        print("Panel link not started: %s" % e)

    log = open(os.path.join(HERE, "state", "azos.log"), "w")
    sim = subprocess.Popen([SITL, "--port", str(PORT),
                            "--no-camera", "--no-vision",
                            "--root", os.path.join(AZOS, "groundstation"),
                            "--nvm", os.path.join(HERE, "state", "nvm")],
                           stdout=log, stderr=subprocess.STDOUT)
    try:
        time.sleep(2)
        if sim.poll() is not None:
            sys.exit("AZOS did not start. See state/azos.log")
        threading.Thread(target=show_azos, daemon=True).start()
        if args.pc:
            print("\nPhone page: http://localhost:8088   Press Ctrl+C here to stop.\n")
            run = [sys.executable, os.path.join(HERE, "pi_copilot.py"), "--web", "8088"]
        else:
            host = args.pi.split("@")[-1]
            print("\nNow open http://%s:8080 on your phone." % host)
            print("Press Ctrl+C here to stop.\n")
            run = SSH + ["-t", "-o", "ExitOnForwardFailure=yes",
                   "-R", "127.0.0.1:%d:127.0.0.1:%d" % (PORT, PORT),
                   "-R", "127.0.0.1:%d:127.0.0.1:%d" % (panel_link.PORT, panel_link.PORT),
                   args.pi, "cd pi-azos && python3 pi_copilot.py"]
        subprocess.run(run)
    except KeyboardInterrupt:
        pass
    finally:
        sim.kill()
        print("AZOS stopped.")


if __name__ == "__main__":
    main()
