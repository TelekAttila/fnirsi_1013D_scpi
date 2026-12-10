"""Fetch a screenshot from the scope over its USB serial port and save it as a PNG.

Usage: python screenshot.py <COM port> <output.png>

Protocol (#SCREEN command): one header line
    #OK,SCREEN,<width>,<height>,RGB565,<byte count>
followed by exactly <byte count> raw bytes (the frame buffer, RGB565 little endian,
row by row) and a closing line "#END".
"""
import sys
import time

import serial
from PIL import Image


def main():
    if len(sys.argv) != 3:
        sys.stderr.write("usage: screenshot.py <COM port> <output.png>\n")
        return 1

    port_name, out_path = sys.argv[1], sys.argv[2]

    with serial.Serial(port_name, 115200, timeout=5) as port:
        port.dtr = True
        port.rts = True
        time.sleep(0.3)
        port.reset_input_buffer()

        started = time.time()
        port.write(b"#SCREEN\n")

        header = port.readline().decode("ascii", errors="replace").strip()
        fields = header.split(",")
        if len(fields) != 6 or fields[0] != "#OK" or fields[1] != "SCREEN" or fields[4] != "RGB565":
            sys.stderr.write("unexpected reply: %r\n" % header)
            return 1

        width, height, total = int(fields[2]), int(fields[3]), int(fields[5])
        if total != width * height * 2:
            sys.stderr.write("header size mismatch: %r\n" % header)
            return 1

        data = bytearray()
        while len(data) < total:
            block = port.read(total - len(data))
            if not block:
                sys.stderr.write("timeout: got %d of %d bytes\n" % (len(data), total))
                return 1
            data.extend(block)

        trailer = port.readline().decode("ascii", errors="replace").strip()
        if trailer != "#END":
            sys.stderr.write("missing #END after the image, got %r\n" % trailer)
            return 1

        elapsed = time.time() - started

    # RGB565 little endian -> 8 bit RGB
    image = Image.frombytes("RGB", (width, height), bytes(data), "raw", "BGR;16")
    image.save(out_path)

    print("%s: %dx%d, %d bytes in %.2f s -> %s" % (header, width, height, total, elapsed, out_path))
    return 0


if __name__ == "__main__":
    sys.exit(main())
