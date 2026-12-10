#!/bin/sh
# Capture waveform frames from the scope with sigrok-cli (rigol-ds driver).
#
# Usage: sh usb_tests/sigrok_capture.sh <COM port> <output file> [frames] [output format]
#   output format: csv (default), srzip (for PulseView), or any other sigrok-cli -O format
#
# sigrok only talks to instruments it knows, so the scope is told to present itself as a
# Rigol DS1052E for the capture ("#IDN,RIGOL") and put back afterwards ("#IDN,FNIRSI").
# sigrok-cli is expected in tools/sigrok-cli (unpacked Windows build from sigrok.org).

PORT="$1"
OUT="$2"
FRAMES="${3:-1}"
FORMAT="${4:-csv}"

if [ -z "$PORT" ] || [ -z "$OUT" ]; then
    echo "usage: sigrok_capture.sh <COM port> <output file> [frames] [output format]" >&2
    exit 1
fi

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SIGROK="$ROOT/tools/sigrok-cli/sigrok-cli.exe"

if [ ! -x "$SIGROK" ]; then
    echo "sigrok_capture: $SIGROK not found" >&2
    exit 1
fi

send() {
    powershell -NoProfile -ExecutionPolicy Bypass -File "$ROOT/usb_tests/send_command.ps1" -PortName "$PORT" -Command "$1"
}

if ! send "#IDN,RIGOL" | grep -q "#OK,IDN"; then
    echo "sigrok_capture: the scope did not answer on $PORT" >&2
    exit 1
fi

"$SIGROK" -d "rigol-ds:conn=$PORT:serialcomm=115200/8n1" --frames "$FRAMES" -O "$FORMAT" -o "$OUT"
RESULT=$?

if ! send "#IDN,FNIRSI" | grep -q "#OK,IDN"; then
    echo "sigrok_capture: could not switch the scope back to its own identity" >&2
    exit 1
fi

if [ $RESULT -ne 0 ]; then
    echo "sigrok_capture: sigrok-cli failed with exit code $RESULT" >&2
    exit $RESULT
fi

echo "sigrok_capture: saved $OUT"
