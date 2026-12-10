"""Save a screenshot of the scope through SCPI (:DISPlay:DATA?).

Usage: python scpi_screenshot.py <COM port> <output file>
The scope sends a .bmp file; any other extension is converted with Pillow.
"""
import io
import sys
import time

import pyvisa


def main():
    if len(sys.argv) != 3:
        sys.stderr.write("usage: scpi_screenshot.py <COM port> <output file>\n")
        return 1

    number = "".join(ch for ch in sys.argv[1] if ch.isdigit())
    scope = pyvisa.ResourceManager("@py").open_resource("ASRL%s::INSTR" % number)
    scope.read_termination = "\n"
    scope.write_termination = "\n"
    scope.timeout = 20000
    scope.chunk_size = 1024 * 1024

    try:
        started = time.time()
        data = scope.query_binary_values(":DISP:DATA?", datatype="B", container=bytes)
        elapsed = time.time() - started
    finally:
        scope.close()

    if data[:2] != b"BM":
        sys.stderr.write("the reply is not a bitmap file (%d bytes)\n" % len(data))
        return 1

    if sys.argv[2].lower().endswith(".bmp"):
        with open(sys.argv[2], "wb") as out:
            out.write(data)
    else:
        from PIL import Image
        Image.open(io.BytesIO(data)).convert("RGB").save(sys.argv[2])

    print("%d bytes in %.2f s -> %s" % (len(data), elapsed, sys.argv[2]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
