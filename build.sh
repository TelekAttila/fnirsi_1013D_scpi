#!/bin/sh
# Build the scope firmware as a development or a release build.
#
# Usage: sh build.sh dev|release
#   dev      for loading into RAM over FEL: USB serial mode forced on, start guard active
#   release  for installing on the SD card: the menu decides the USB mode, no watchdog
# The result is copied to dist/ in the repository root under a name that tells which it is.
# (See DEV_BUILD in variables.h.)

case "$1" in
    dev)     FLAG=1 ;;
    release) FLAG=0 ;;
    *) echo "usage: sh build.sh dev|release" >&2; exit 1 ;;
esac

ROOT="$(cd "$(dirname "$0")" && pwd)"
SRC="$ROOT/src_v101/fnirsi_1013d_scope"
BIN="$SRC/dist/Debug/GNU_ARM-Linux/fnirsi_1013d_scope.bin"

cd "$SRC" || exit 1

# make does not notice a changed command line flag, so everything that includes variables.h is rebuilt
touch variables.h
rm -f "$BIN"
make build EXTRA_CFLAGS=-DDEV_BUILD=$FLAG > "$ROOT/build.log" 2>&1

if [ ! -f "$BIN" ] || grep -q "error:" "$ROOT/build.log"; then
    echo "build.sh: build failed, see build.log" >&2
    grep "error" "$ROOT/build.log" | head -20 >&2
    exit 1
fi

# The next plain "make build" must not mix objects of the two kinds
touch variables.h

mkdir -p "$ROOT/dist"
# The name carries the versions from variables.h, like the upstream scope images
VERSION="$(sed -n 's/^#define VERSION_STRING  *"\([^"]*\)".*/\1/p' variables.h)"
SUFFIX="$(sed -n 's/^#define VERSION_SUFFIX  *"\([^"]*\)".*/\1/p' variables.h)"
if [ -z "$VERSION" ] || [ -z "$SUFFIX" ]; then echo "build.sh: version not found in variables.h" >&2; exit 1; fi
if [ "$1" = "release" ]; then OUT="$ROOT/dist/scope $VERSION $SUFFIX.bin"; else OUT="$ROOT/dist/scope $VERSION $SUFFIX dev.bin"; fi
cp "$BIN" "$OUT" || exit 1
echo "build.sh: $1 build -> $OUT ($(wc -c < "$OUT") bytes)"
