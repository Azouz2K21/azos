#!/bin/sh
# Fetch the SDL3 development release for MinGW-w64 into third_party/SDL3 (git-ignored).
#
# SDL3 (https://libsdl.org, zlib licence) lets the simulator read a game controller natively,
# in the background, and drive its rumble, adaptive triggers and lights. The build uses it when
# third_party/SDL3/x86_64-w64-mingw32 exists; without it the simulator builds and runs as before
# and the browser reads the controller instead.
#
# Usage (Git Bash, MSYS2 or WSL):  sh tools/get_sdl3.sh
# Needs curl (or wget), tar and sha256sum. The archive is checked against a pinned SHA-256.
set -eu

VERSION=3.4.20
ARCHIVE="SDL3-devel-${VERSION}-mingw.tar.gz"
URL="https://github.com/libsdl-org/SDL/releases/download/release-${VERSION}/${ARCHIVE}"
SHA256=d2d3bf3fb97a90b22e908a306d7362631ef1bab229d988fe6669595dc29cd9ed

ROOT=$(cd "$(dirname "$0")/.." && pwd)
DEST="$ROOT/third_party/SDL3"
TMP="$ROOT/third_party/.sdl3-download"

if [ -f "$DEST/VERSION" ] && [ "$(cat "$DEST/VERSION")" = "$VERSION" ]; then
    echo "SDL3 $VERSION is already in $DEST"
    exit 0
fi

rm -rf "$TMP"
mkdir -p "$TMP"
echo "Downloading $URL"
if command -v curl >/dev/null 2>&1; then
    curl -fL --retry 3 -o "$TMP/$ARCHIVE" "$URL"
else
    wget -O "$TMP/$ARCHIVE" "$URL"
fi

GOT=$(sha256sum "$TMP/$ARCHIVE" | cut -d' ' -f1)
if [ "$GOT" != "$SHA256" ]; then
    echo "SHA-256 mismatch for $ARCHIVE" >&2
    echo "  expected $SHA256" >&2
    echo "  got      $GOT" >&2
    rm -rf "$TMP"
    exit 1
fi
echo "SHA-256 OK"

tar -xzf "$TMP/$ARCHIVE" -C "$TMP"
SRC="$TMP/SDL3-${VERSION}"
rm -rf "$DEST"
mkdir -p "$DEST"
cp -R "$SRC/x86_64-w64-mingw32" "$DEST/"
cp "$SRC/LICENSE.txt" "$DEST/LICENSE.txt"
cp "$SRC/README.md" "$DEST/README.md" 2>/dev/null || true
echo "$VERSION" > "$DEST/VERSION"
rm -rf "$TMP"
echo "SDL3 $VERSION installed in $DEST; run make to build the simulator with the native controller."
