"""SCPI test of the scope over PyVISA (pure Python backend, no NI-VISA needed).

Usage: python scpi_test.py <COM port, e.g. COM6>
Needs: pip install pyvisa pyvisa-py pyserial

For every setting: read it, set another value, read it back, restore the original.
Then download the waveform of both channels and print the measurements calculated from it.
Exit code 0 when every check passed.
"""
import sys
import time

import pyvisa

failures = []


def check(name, ok, detail):
    print("%s %-28s %s" % ("PASS" if ok else "FAIL", name, detail))
    if not ok:
        failures.append(name)


def no_error(scope, name):
    error = scope.query(":SYST:ERR?")
    check(name + " error queue", error.startswith("0,"), error)


def same(a, b):
    """Compare two replies, numerically when both are numbers."""
    try:
        fa, fb = float(a), float(b)
        return abs(fa - fb) <= 1e-6 * max(abs(fa), abs(fb), 1e-12)
    except ValueError:
        return a == b


def set_and_restore(scope, command, candidates):
    """candidates: (value to send, expected reply). Uses the first whose reply differs from the current one."""
    original = scope.query(command + "?")
    value, expected = next(c for c in candidates if not same(c[1], original))
    scope.write("%s %s" % (command, value))
    after = scope.query(command + "?")
    scope.write("%s %s" % (command, original))
    restored = scope.query(command + "?")
    check(command, same(after, expected) and same(restored, original),
          "before=%s set=%s after=%s restored=%s" % (original, value, after, restored))


def waveform(scope, channel, mode, expected_points):
    scope.write(":WAV:SOUR CHAN%d" % channel)
    scope.write(":WAV:MODE %s" % mode)
    preamble = [float(x) for x in scope.query(":WAV:PRE?").split(",")]
    points, xinc, xorigin, yinc, yorigin, yref = (
        int(preamble[2]), preamble[4], preamble[5], preamble[7], preamble[8], preamble[9])
    raw = scope.query_binary_values(":WAV:DATA?", datatype="B", container=list)
    volts = [(sample - yorigin - yref) * yinc for sample in raw]
    times = [xorigin + index * xinc for index in range(len(raw))]

    middle = (max(volts) + min(volts)) / 2.0
    rising = [times[i] for i in range(1, len(volts)) if volts[i - 1] < middle <= volts[i]]
    frequency = (len(rising) - 1) / (rising[-1] - rising[0]) if len(rising) > 2 else 0.0

    check("CH%d waveform %s" % (channel, mode), len(raw) == points == expected_points,
          "%d points, t0 %.4g s, dt %.3g s, raw %d..%d, Vmin %.4g Vmax %.4g Vpp %.4g, frequency %.1f Hz" % (
              len(raw), xorigin, xinc, min(raw), max(raw), min(volts), max(volts), max(volts) - min(volts), frequency))
    return volts, yinc, frequency


MEASURE_ITEMS = ("VMAX", "VMIN", "VPP", "VAVG", "VRMS", "FREQ", "PER", "PWID", "NWID", "PDUT", "NDUT")
INVALID = 9.9e37


def measurements(scope, channel, volts, step, frequency):
    """The scope's own measurements of a stopped capture, against the downloaded samples."""
    source = "CHAN%d" % channel
    values = {item: float(scope.query(":MEAS:ITEM? %s,%s" % (item, source))) for item in MEASURE_ITEMS}
    text = ", ".join("%s %s" % (item, "-" if values[item] == INVALID else "%.4g" % values[item]) for item in MEASURE_ITEMS)

    # The other spelling of the same query, and the source taken from :WAVeform:SOURce
    scope.write(":WAV:SOUR %s" % source)
    direct = [float(scope.query(":MEAS:%s? %s" % (item, source))) for item in MEASURE_ITEMS]
    implied = float(scope.query(":MEASure:VPP?"))
    forms = direct == [values[item] for item in MEASURE_ITEMS] and implied == values["VPP"]

    # The scope measures with more bits than the 8 of a downloaded sample, so allow two sample steps
    tolerance = 2.0 * abs(step)
    voltages = (abs(values["VMAX"] - max(volts)) <= tolerance and abs(values["VMIN"] - min(volts)) <= tolerance
                and abs(values["VPP"] - (values["VMAX"] - values["VMIN"])) <= tolerance
                and values["VMIN"] - tolerance <= values["VAVG"] <= values["VMAX"] + tolerance)

    if values["FREQ"] == INVALID:
        timing = all(values[item] == INVALID for item in ("PER", "PWID", "NWID", "PDUT", "NDUT"))
        timing_text = "no frequency (no signal), time items invalid too"
    else:
        timing = (abs(values["FREQ"] * values["PER"] - 1.0) < 0.02
                  and abs(values["PWID"] + values["NWID"] - values["PER"]) < 0.02 * values["PER"]
                  and abs(values["PDUT"] + values["NDUT"] - 1.0) < 0.02
                  and (frequency == 0.0 or abs(values["FREQ"] - frequency) < 0.05 * frequency))
        timing_text = "frequency from the samples %.1f Hz" % frequency

    check("CH%d measurements" % channel, forms and voltages and timing,
          "%s | both query forms equal: %s, voltages match the samples: %s, %s: %s" % (text, forms, voltages, timing_text, timing))


def main():
    if len(sys.argv) != 2:
        sys.stderr.write("usage: scpi_test.py <COM port>\n")
        return 1

    number = "".join(ch for ch in sys.argv[1] if ch.isdigit())
    manager = pyvisa.ResourceManager("@py")
    scope = manager.open_resource("ASRL%s::INSTR" % number)
    scope.read_termination = "\n"
    scope.write_termination = "\n"
    scope.timeout = 5000

    try:
        scope.write("*CLS")
        identity = scope.query("*IDN?")
        check("*IDN?", identity.startswith("FNIRSI,1013D,") and " SCPI" in identity, identity)
        check("*OPC?", scope.query("*OPC?") == "1", "")

        for channel in (1, 2):
            prefix = ":CHAN%d" % channel
            set_and_restore(scope, prefix + ":DISP", [("OFF", "0"), ("ON", "1")])
            set_and_restore(scope, prefix + ":COUP", [("AC", "AC"), ("DC", "DC")])
            set_and_restore(scope, prefix + ":PROB", [("100", "100"), ("1", "1")])
            set_and_restore(scope, prefix + ":INV", [("ON", "1"), ("OFF", "0")])
            probe = float(scope.query(prefix + ":PROB?"))
            set_and_restore(scope, prefix + ":SCAL", [("%g" % (0.5 * probe), "%g" % (0.5 * probe)),
                                                      ("%g" % (0.2 * probe), "%g" % (0.2 * probe))])

        set_and_restore(scope, ":TIM:SCAL", [("0.001", "0.001"), ("0.0005", "0.0005")])
        set_and_restore(scope, ":TIMebase:MAIN:SCALe", [("2e-3", "0.002"), ("1e-3", "0.001")])
        set_and_restore(scope, ":TRIG:EDG:SOUR", [("CHAN2", "CHAN2"), ("CHAN1", "CHAN1")])
        set_and_restore(scope, ":TRIG:EDG:SLOP", [("POS", "POS"), ("NEG", "NEG")])
        set_and_restore(scope, ":TRIG:SWE", [("NORM", "NORM"), ("AUTO", "AUTO")])
        no_error(scope, "settings")

        level = scope.query(":TRIG:EDG:LEV?")
        scope.write(":TRIG:EDG:LEV %s" % level)
        check(":TRIG:EDG:LEV", same(scope.query(":TRIG:EDG:LEV?"), level), "level %s V, unchanged when set to itself" % level)

        print("     sample rate %s Sa/s, memory depth %s, trigger status %s, trigger mode %s" % (
            scope.query(":ACQ:SRAT?"), scope.query(":ACQ:MDEP?"), scope.query(":TRIG:STAT?"), scope.query(":TRIG:MODE?")))

        # Changing the time base clears the capture buffer; give the scope time for a new capture
        time.sleep(1.5)
        scope.write(":STOP")
        check(":STOP", scope.query(":TRIG:STAT?") == "STOP", "")
        depth = int(scope.query(":ACQ:MDEP?"))
        for channel in (1, 2):
            volts, step, frequency = waveform(scope, channel, "RAW", depth)
            measurements(scope, channel, volts, step, frequency)
        waveform(scope, 1, "NORM", 1200)

        # A range of points, the way sigrok asks for them
        scope.write(":WAV:STAR 101")
        scope.write(":WAV:STOP 300")
        part = scope.query_binary_values(":WAV:DATA?", datatype="B", container=list)
        scope.write(":WAV:STAR 1")
        scope.write(":WAV:STOP 1200")
        whole = scope.query_binary_values(":WAV:DATA?", datatype="B", container=list)
        check(":WAV:STARt/:STOP", part == whole[100:300], "%d points, equal to points 101..300 of the %d" % (len(part), len(whole)))
        scope.write(":RUN")
        check(":RUN", scope.query(":TRIG:STAT?") != "STOP", "")
        no_error(scope, "waveform")

        # Acquisition: averaging and record length
        set_and_restore(scope, ":ACQ:TYPE", [("AVER", "AVER"), ("NORM", "NORM")])
        set_and_restore(scope, ":ACQ:AVER", [("8", "8"), ("4", "4")])
        scope.write(":ACQ:MDEP %d" % depth)
        check(":ACQ:MDEP", int(scope.query(":ACQ:MDEP?")) == depth, "record length %d, unchanged when set to itself" % depth)
        no_error(scope, "acquisition")
        scope.write(":ACQ:MDEP 5000")
        error = scope.query(":SYST:ERR?")
        check("record length that does not exist", error.startswith("-222"), error)
        scope.write(":CHAN2:DISP OFF")
        off = scope.query(":MEAS:VPP? CHAN2")
        scope.write(":CHAN2:DISP ON")
        check("measurement on a channel that is off", float(off) == INVALID, off)
        scope.write(":MEAS:ITEM? NOSUCH,CHAN1")
        reply = scope.read()
        error = scope.query(":SYST:ERR?")
        check("unknown measurement item", float(reply) == INVALID and error.startswith("-224"), "%s  %s" % (reply, error))

        # Error reporting
        scope.write(":NOSUCH:COMMAND 1")
        error = scope.query(":SYST:ERR?")
        check("unknown header", error.startswith("-113"), error)
        scope.write(":CHAN1:PROB 3")
        error = scope.query(":SYST:ERR?")
        check("probe out of range", error.startswith("-222"), error)
        scope.write(":CHAN3:DISP ON")
        error = scope.query(":SYST:ERR?")
        check("channel 3", error.startswith("-113"), error)
        scope.write(":CHAN1:SCAL")
        error = scope.query(":SYST:ERR?")
        check("missing parameter", error.startswith("-109"), error)
        check("error queue empty again", scope.query(":SYST:ERR?").startswith("0,"), "")

        # Several commands on one line, long forms, mixed case
        reply = scope.query(":channel1:display?;:TIMEBASE:SCALE?")
        check("two queries on one line", reply in ("0", "1"), "first reply %s, second %s" % (reply, scope.read()))
    finally:
        scope.close()

    print("%d failed" % len(failures) if failures else "all passed")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
