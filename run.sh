#!/bin/sh
# Build the simulator and fly: starts azos_sitl and opens the ground station in the browser.
# Needs gcc (or clang) and GNU make. Extra arguments go to azos_sitl:
#   ./run.sh --reset hover        start in a hover at 30 m
#   ./run.sh --reset cruise       start in cruise at 300 m, 40 m/s
#   ./run.sh --port 8081          use another port
set -e
cd "$(dirname "$0")"
make sitl
exec ./build/azos_sitl --open "$@"
