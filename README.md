# FNIRSI-1013D firmware with USB remote control (v1.01m5 SCPI2)

Alternative firmware for the FNIRSI-1013D tablet oscilloscope that can be controlled from a PC
over the USB cable: settings, run/stop, waveform download in volts and seconds, screenshots.

It is a fork of [Atlan4/Fnirsi1013D](https://github.com/Atlan4/Fnirsi1013D) v1.01m5, which is
itself a continuation of [pecostm32/FNIRSI_1013D_Firmware](https://github.com/pecostm32/FNIRSI_1013D_Firmware).
The scope shows `1.01m5` with `SCPI2` under it in the top right corner when this firmware runs.
`SCPI2` is the version of the remote control interface; it goes up when commands change.

> **Two lines.** `SCPI2` is the remote control on the upstream 1.01 line (this branch). The
> earlier `SCPI1` is the same on upstream v0.27t, the last version of the 0.2x line; it is the
> release `v0.27t-SCPI1` and its source is still here in `src_v027t/`. The two firmware lines do
> not read each other's saved settings: after changing from one to the other the scope starts
> with default settings.

> No one is responsible for anything, you do everything at your own risk.
> The firmware runs from the SD card inside the scope; the original FNIRSI firmware in the
> internal flash is not touched.

## What it adds

- **SCPI commands** on the scope's USB serial port, a subset of the Rigol DS1000Z command set.
  Works with [PyVISA](https://pyvisa.readthedocs.io/) and any other SCPI client.
- **sigrok support**: on request the scope presents itself as a Rigol DS1052E, so
  [sigrok-cli](https://sigrok.org/wiki/Sigrok-cli) can capture from it with the `rigol-ds` driver.
- **`#` commands**: a simple line protocol with the same functions plus development aids
  (raw screenshot, simulated touch, restart into FEL mode).
- **Waveform download with scaling data**, so samples can be converted to volts and seconds
  exactly the way the scope calculates its own on-screen measurements.
- **Measurements and averaging** (SCPI2): the scope's own measurement values (Vmax, Vpp, RMS,
  frequency, duty cycle and so on) and the averaging setting through SCPI.
- **A hands-off development loop**: build, load into RAM over USB (FEL), test, without touching
  the scope or its SD card.

Full command reference: [docs/COMMANDS.md](docs/COMMANDS.md).
Building, loading and the pitfalls found on the way: [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md).

## Quick start

The scope has to run this firmware (see [Installing](#installing)) with USB serial mode on.
It then appears on the PC as a serial port (USB ID `0483:5740`; `COM6` in the examples; the
number is whatever Windows gives it).
Baud rate and other serial settings do not matter.

```
pip install pyvisa pyvisa-py pyserial pillow
```

```python
import pyvisa

scope = pyvisa.ResourceManager("@py").open_resource("ASRL6::INSTR")   # COM6
scope.read_termination = scope.write_termination = "\n"

print(scope.query("*IDN?"))                 # FNIRSI,1013D,0,v1.01m5 SCPI2
scope.write(":CHAN1:SCAL 1")                # 1 V/div
scope.write(":TIM:SCAL 0.001")              # 1 ms/div
scope.write(":STOP")

scope.write(":WAV:SOUR CHAN1")
scope.write(":WAV:MODE RAW")                # the whole capture buffer
pre = [float(x) for x in scope.query(":WAV:PRE?").split(",")]
xinc, xorigin, yinc, yorigin, yref = pre[4], pre[5], pre[7], pre[8], pre[9]
raw = scope.query_binary_values(":WAV:DATA?", datatype="B")
volts = [(sample - yorigin - yref) * yinc for sample in raw]
times = [xorigin + i * xinc for i in range(len(raw))]   # 0 is the trigger point
scope.write(":RUN")

print(scope.query(":MEAS:FREQ? CHAN1"), scope.query(":MEAS:VPP? CHAN1"))
```

Ready-made scripts are in [`usb_tests/`](usb_tests):

| Script | What it does |
|---|---|
| `scpi_test.py <COM>` | Checks every SCPI command (set, read back, restore), waveform and error handling |
| `scpi_screenshot.py <COM> <file>` | Screenshot through SCPI (about 10 s with pyvisa-py) |
| `screenshot.py <COM> <file.png>` | Screenshot through the `#SCREEN` command (about 0.3 s) |
| `waveform.py <COM> <file.csv>` | Waveform of both channels as CSV in volts and seconds (`#WAVE`) |
| `sigrok_capture.sh <COM> <file> [frames] [format]` | Capture with sigrok-cli |
| `send_command.ps1 -Command "<text>"` | Send one command line and print the reply |
| `set_commands_test.ps1` | Checks the `#SET` commands |
| `fel_cycle.sh [COM]` | Development: load the freshly built firmware into the scope's RAM |
| `sd_install.py <COM> info\|backup\|install\|convert ...` | Look at, save or replace the firmware on the SD card over USB |

## Status

Checked on one FNIRSI-1013D with the original FNIRSI FPGA (boot loader v0.7 on the card) and
its 1 kHz calibration signal:

- The SCPI commands of the reference through PyVISA (`scpi_test.py`), the `#SET` commands,
  `#WAVE`, `#SCREEN`, `#TOUCH`.
- Voltages from the downloaded waveform equal the scope's own Vmin/Vmax/Vpp readings.
- Measurements: 1000 Hz, 1 ms period, 50 % duty; the voltage items agree with the samples.
- Screenshot through PyVISA, and a deliberately slow reader: every byte arrives.
- sigrok-cli: capturing frames.
- The release build runs from the scope's SD card.

Not checked on 1.01: the voltage accuracy against a known DC level (the test scope ran on default
settings without a baseline calibration, and the calibration signal sat about 1.2 V low with DC
coupling), setting time base and volt/div from sigrok, PulseView.

Known limits:

- Only the short time base (200 ms/div to 5 ns/div) can be set remotely, not the long (roll) one.
- The trigger level in volts and the channel offset assume that zero volts is at the channel's
  trace marker; this was not checked against a known DC level.
- Settings changed over USB are not saved to the card; after a restart the saved ones are back.
- The functions that need the FPGA image of the upstream project (record lengths above 3000
  samples, signal generator, trigger hold-off, external trigger) have no remote commands, apart
  from `:ACQuire:MDEPth`, which could only be tested with 3000 samples.
- Measurements are not available in roll mode.
- With SCPI1 on v0.27t PulseView found the scope and read its settings; capturing in its window
  was not checked. ngscopeclient was not tried.
- Starting from the SD card works: the test device runs the release build from its card, with
  the upstream boot loader v0.7 and updater v0.02r. Restarts were done through the watchdog
  (`#RESET`). The current upstream boot loader (v1.2), updater and migration tool were not tried,
  and neither was the updater on the card.
- The remote commands are handled in the main loop and while a menu waits for touch. A build
  that hangs stops answering; there is no watchdog once the first command has been received.

## Building

Needed: `arm-none-eabi-gcc` (tested with Arm GNU Toolchain 14.2.Rel1), GNU make, Python 3,
and a POSIX shell (Git Bash on Windows).

```
sh build.sh release      # for installing on the SD card  -> dist/scope v1.01m5 SCPI2.bin
sh build.sh dev          # for loading into RAM over FEL  -> dist/scope v1.01m5 SCPI2 dev.bin
```

The two kinds differ in `DEV_BUILD` (see `variables.h`):

| | Development build | Release build |
|---|---|---|
| USB | Always a serial port; the scope cannot be a USB drive | The menu setting decides |
| Start | A build started through `#FEL` that hangs while starting resets itself back into FEL mode | No watchdog |
| Settings it cannot read (other firmware line) | Uses defaults, leaves the card alone, shows no notice | Uses defaults, writes them to the card, shows a notice that waits for a touch |

A plain `make build` in the firmware folder gives a development build in
`dist/Debug/GNU_ARM-Linux/fnirsi_1013d_scope.bin`.

## Installing

**Running it without installing:** put the scope into FEL mode (FEL
button of the boot menu, or the `#FEL` command once this firmware runs) and load the build into
RAM with [xfel](https://github.com/xboot/xfel):

```
xfel write 0x7FFFFFE0 fnirsi_1013d_scope.bin
xfel exec 0x80000000
```

On Windows the FEL device needs the WinUSB driver (Zadig). After a power cycle the scope starts
whatever is on the SD card again.

**Installing on the SD card:** the card must have the boot loader layout the Atlan firmware uses
after v0.26v7: new boot loader, updater at sector 80, scope program at sector 750. The old boot
loader starts the program at sector 80, where this firmware does not fit in front of the
settings sectors. A card with an older firmware has to be converted first, either with the
[upstream transition guide](https://github.com/Atlan4/Fnirsi1013D/tree/main/Guide%20to%20firmware)
or with `sd_install.py convert` (see [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md); it replaces
the boot loader, so read that section first). This was tested with boot loader v0.7 on the
card. A card set up with the current upstream boot loader (v1.2) and migration tool was not
examined: check with `sd_install.py <COM> info` what it holds before writing to it.

The release build takes the USB mode from the scope's menu: it has to be set to serial for the
remote interface, otherwise the scope is a USB drive as before. **Coming from the 0.2x line the
saved settings are not readable for 1.01, so the first start is with defaults: USB drive mode,
and a "Load default settings value" notice that waits for a touch.** Either switch the serial
mode on in the menu afterwards, or, when installing over USB, send `#SAVE` to the development
build before the restart: it writes 1.01 settings with serial mode on.

With a card in the new layout there are two ways to put the release build on it:

- the upstream UPDATER from the boot menu, with the file named like the upstream scope images
  (`scope v1.01m5 SCPI2.bin`; not tried with this build), or
- over USB from a running copy of this firmware (for example one loaded over FEL):

  ```
  python usb_tests/sd_install.py COM6 info
  python usb_tests/sd_install.py COM6 install "dist/scope v1.01m5 SCPI2.bin" card_backup.img
  ```

  It saves the card up to the end of the program area, writes the new program with the header
  last, and reads everything back (about four minutes). It refuses to write when the card does
  not have the new layout. `#RESET` then restarts the scope from the card.

**USB serial mode:** remote control needs the USB serial mode switch in the scope's settings
turned on; it takes effect at the next start. Leave "dev mode" off: it sends a
status line over the serial port on every pass of the main loop.

## Repository layout

| Path | Content |
|---|---|
| `src_v101/fnirsi_1013d_scope/` | Scope firmware source (upstream v1.01m5 plus this fork's changes; the first commit of the folder is the unchanged upstream source) |
| `.../scpi.c`, `scpi.h` | SCPI interpreter |
| `.../remote.c`, `remote.h` | The `#` commands |
| `.../usb_interface.c`, `cdc_class.c` | Upstream USB device code, with the hook for the remote commands |
| `.../mksunxi` | Python replacement of the upstream Linux build tool |
| `src_v027t/` | The earlier SCPI1 firmware on upstream v0.27t (not built by `build.sh` any more) |
| `bootloader_src/` | Upstream boot loader source, unchanged, for reference |
| `usb_tests/` | PC-side test and helper scripts |
| `docs/` | Command reference and development notes |

## Licence and credits

GPL-3.0, like the upstream project; see [LICENSE](LICENSE).

- pecostm32: the original open source firmware for the FNIRSI-1013D.
- Atlan4: the continued firmware this fork is based on, including the USB CDC serial port.
- The SCPI command names follow the Rigol DS1000Z and DS1000E programming manuals. This project
  is not affiliated with Rigol or FNIRSI.
