#!/bin/sh
# One unattended development cycle for the scope over USB (run from Git Bash):
#   1. if the scope is running (serial port present), send #FEL so it restarts into FEL mode
#   2. load the freshly built firmware into RAM with xfel and start it
#   3. wait until the scope is back as a serial port
#
# Usage: sh fel_cycle.sh [COM port] [firmware file]
#   default COM6 and the development build of the v1.01 tree
# Exit code: 0 the new build answers on the serial port, 2 it did not and the scope is back
# in FEL mode (ready for another load), 1 anything else.

PORT="${1:-COM6}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
XFEL="$ROOT/tools/xfel/xfel.exe"
BIN="${2:-$ROOT/src_v101/fnirsi_1013d_scope/dist/Debug/GNU_ARM-Linux/fnirsi_1013d_scope.bin}"
SEND="$(cygpath -w "$ROOT/usb_tests/send_command.ps1")"

in_fel() { "$XFEL" version 2>/dev/null | grep -q AWUSBFEX; }

wait_for() {    # wait_for <seconds> <command...>
  limit="$1"; shift
  waited=0
  while [ "$waited" -lt "$limit" ]; do
    if "$@"; then return 0; fi
    sleep 1
    waited=$((waited + 1))
  done
  return 1
}

port_answers() {
  powershell -NoProfile -ExecutionPolicy Bypass -File "$SEND" -PortName "$PORT" -Command "#VER" 2>/dev/null | grep -q "reply to #VER: \[V"
}

if [ ! -f "$BIN" ]; then echo "fel_cycle: firmware not found: $BIN"; exit 1; fi

if ! in_fel; then
  echo "fel_cycle: scope not in FEL mode, sending #FEL on $PORT"
  # The port disappears while the reply is being read, so the sender's own error is expected
  # here; success is judged by the scope showing up in FEL mode below.
  powershell -NoProfile -ExecutionPolicy Bypass -File "$SEND" -PortName "$PORT" -Command "#FEL" >/dev/null 2>&1
  if ! wait_for 30 in_fel; then
    echo "fel_cycle: scope did not come back in FEL mode within 30 s"
    exit 1
  fi
fi

echo "fel_cycle: loading $(basename "$BIN")"
"$XFEL" write 0x7FFFFFE0 "$BIN" >/dev/null 2>&1 || { echo "fel_cycle: xfel write failed"; exit 1; }
"$XFEL" exec 0x80000000 || { echo "fel_cycle: xfel exec failed"; exit 1; }

if ! wait_for 40 port_answers; then
  # A build that hangs while starting is reset by its own watchdog and lands in FEL mode again
  if in_fel; then
    echo "fel_cycle: new build did not answer on $PORT; the scope reset itself and is back in FEL mode"
    exit 2
  fi
  echo "fel_cycle: new build does not answer on $PORT within 40 s, and the scope is not in FEL mode"
  exit 1
fi

echo "fel_cycle: new build is running and answers on $PORT"
