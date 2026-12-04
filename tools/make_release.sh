#!/bin/sh
# Pack the Windows release zip of the simulator: azos_sitl.exe with SDL3.dll (native game
# controller), the ground station, the scenarios and the licences.
#
# Usage (Git Bash or MSYS2 with MinGW-w64 gcc, make and Python 3, from anywhere):
#   sh tools/make_release.sh            -> build/azos-<git describe>-windows.zip
# Fetches SDL3 first (tools/get_sdl3.sh), builds into build/release.
set -eu

ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT"
sh tools/get_sdl3.sh
make -j4 BUILD=build/release sitl
[ -f build/release/SDL3.dll ] || { echo "build/release/SDL3.dll missing: the build did not find SDL3" >&2; exit 1; }

VER=$(git describe --tags --always --dirty 2>/dev/null || echo dev)
NAME="azos-$VER-windows"
STAGE="build/release/$NAME"
rm -rf "$STAGE"
mkdir -p "$STAGE"
cp build/release/azos_sitl.exe build/release/SDL3.dll "$STAGE/"
cp -r groundstation scenarios "$STAGE/"
cp README.md LICENSE THIRD_PARTY.md "$STAGE/"
mkdir -p "$STAGE/docs"   # the pages the README sends a pilot to (their pictures are not in the archive)
cp docs/SETUP.md docs/flying.md docs/ground-station.md docs/controller.md docs/known-limits.md "$STAGE/docs/"
cp third_party/SDL3/LICENSE.txt "$STAGE/SDL3-LICENSE.txt"
printf '@echo off\r\nrem Start the simulator and open the ground station (extra arguments go to azos_sitl).\r\ncd /d "%%~dp0"\r\nazos_sitl.exe --open %%*\r\n' > "$STAGE/fly.bat"

python - "$STAGE" "build/$NAME.zip" <<'EOF'
import os, sys, zipfile
stage, out = sys.argv[1], sys.argv[2]
base = os.path.dirname(stage)
with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
    for d, _, files in os.walk(stage):
        for f in sorted(files):
            p = os.path.join(d, f)
            z.write(p, os.path.relpath(p, base))
print("wrote", out)
EOF
