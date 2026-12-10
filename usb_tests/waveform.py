"""Download the captured waveform from the scope and save it as CSV in volts and seconds.

Usage: python waveform.py <COM port> <output.csv>

Protocol (#WAVE command): a header line "#OK,WAVE,NAME=value,...", then N raw sample
bytes of channel 1, N of channel 2, then the line "#END".

Volts are calculated the way the scope firmware calculates its own on-screen
measurements (fpga_read_sample_data + scope_display_voltage), with the same integer
steps:
    value = sample + DCRAW - 128
    value = (value * CAL) >> 21
    value = (value * VSF) / 10000              only when VDIV and SVDIV differ
    volts = value * MUL * 0.01 * 1000^(SCALE - 4)
Time is (index - TRIGIDX) / FS, so zero is the trigger point.
"""
import sys
import time

import serial


def c_div(a, b):
    """Integer division that truncates toward zero, as in C."""
    q = abs(a) // abs(b)
    return q if (a >= 0) == (b >= 0) else -q


def to_volts(sample, ch):
    value = sample + ch["DCRAW"] - 128
    value = (value * ch["CAL"]) >> 21
    if ch["VDIV"] != ch["SVDIV"]:
        value = c_div(value * ch["VSF"], 10000)
    return value * ch["MUL"] * 0.01 * 1000.0 ** (ch["SCALE"] - 4)


def read_exact(port, count):
    data = bytearray()
    while len(data) < count:
        block = port.read(count - len(data))
        if not block:
            raise IOError("timeout: got %d of %d bytes" % (len(data), count))
        data.extend(block)
    return bytes(data)


def fetch(port_name):
    with serial.Serial(port_name, 115200, timeout=5) as port:
        port.dtr = True
        port.rts = True
        time.sleep(0.3)
        port.reset_input_buffer()

        port.write(b"#WAVE\n")
        header = port.readline().decode("ascii", errors="replace").strip()
        fields = header.split(",")
        if fields[:2] != ["#OK", "WAVE"]:
            raise IOError("unexpected reply: %r" % header)

        info = {}
        for field in fields[2:]:
            name, _, value = field.partition("=")
            info[name] = int(value)

        count = info["N"]
        ch1_raw = read_exact(port, count)
        ch2_raw = read_exact(port, count)

        trailer = port.readline().decode("ascii", errors="replace").strip()
        if trailer != "#END":
            raise IOError("missing #END after the samples, got %r" % trailer)

    channels = []
    for prefix in ("C1", "C2"):
        channels.append({name[len(prefix):]: value for name, value in info.items() if name.startswith(prefix)})

    return header, info, channels, (ch1_raw, ch2_raw)


def main():
    if len(sys.argv) != 3:
        sys.stderr.write("usage: waveform.py <COM port> <output.csv>\n")
        return 1

    try:
        header, info, channels, raws = fetch(sys.argv[1])
    except IOError as error:
        sys.stderr.write("%s\n" % error)
        return 1

    count, rate, trigger = info["N"], info["FS"], info["TRIGIDX"]
    volts = [[to_volts(sample, ch) for sample in raw] for ch, raw in zip(channels, raws)]

    with open(sys.argv[2], "w", newline="") as out:
        out.write("# %s\n" % header)
        out.write("time_s,ch1_V,ch2_V,ch1_raw,ch2_raw\n")
        for index in range(count):
            out.write("%.9g,%.6g,%.6g,%d,%d\n" % (
                (index - trigger) / rate, volts[0][index], volts[1][index], raws[0][index], raws[1][index]))

    print(header)
    print("samples: %d per channel, sample rate %d Sa/s, time per div %.6g s, span %.6g s" % (
        count, rate, 1.0 / info["DIVHZ"], count / rate))
    for number, (ch, raw, v) in enumerate(zip(channels, raws, volts), start=1):
        print("CH%d: raw min %d max %d | volts min %.4g max %.4g avg %.4g pp %.4g | firmware's own raw min %d max %d" % (
            number, min(raw), max(raw), min(v), max(v), sum(v) / len(v), max(v) - min(v), ch["MIN"], ch["MAX"]))
        print("     firmware formula on its own min/max: Vmin %.4g Vmax %.4g" % (
            to_volts(ch["MIN"] - ch["DCRAW"], ch), to_volts(ch["MAX"] - ch["DCRAW"], ch)))
    print("saved", sys.argv[2])
    return 0


if __name__ == "__main__":
    sys.exit(main())
