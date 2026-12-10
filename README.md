# FNIRSI-1013D firmware with USB remote control (v0.27t SCPI1)

Alternative firmware for the FNIRSI-1013D tablet oscilloscope that can be controlled from a PC
over the USB cable: settings, run/stop, waveform download in volts and seconds, screenshots.

It is a fork of [Atlan4/Fnirsi1013D](https://github.com/Atlan4/Fnirsi1013D) v0.27t, which is
itself a continuation of [pecostm32/FNIRSI_1013D_Firmware](https://github.com/pecostm32/FNIRSI_1013D_Firmware).
The scope shows `0.27t` with `SCPI1` under it in the top right corner when this firmware runs.
`SCPI1` is the version of the remote control interface; it goes up when commands change.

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
- **A hands-off development loop**: build, load into RAM over USB (FEL), test, without touching
  the scope or its SD card.

Full command reference: [docs/COMMANDS.md](docs/COMMANDS.md).
Building, loading and the pitfalls found on the way: [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md).

## Quick start

The scope has to run this firmware (see [Installing](#installing)) with USB serial mode on.
It then appears on the PC as a serial port (USB ID `0483:5740`; `COM6` in the examples).
Baud rate and other serial settings do not matter.

```
pip install pyvisa pyvisa-py pyserial pillow
```

```python
import pyvisa

scope = pyvisa.ResourceManager("@py").open_resource("ASRL6::INSTR")   # COM6
scope.read_termination = scope.write_termination = "\n"

print(scope.query("*IDN?"))                 # FNIRSI,1013D,0,v0.27t SCPI1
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
```

Ready-made scripts are in [`usb_tests/`](usb_tests):

| Script | What it does |
|---|---|
| `scpi_test.py <COM>` | Checks every SCPI command (set, read back, restore), waveform and error handling |
| `scpi_screenshot.py <COM> <file>` | Screenshot through SCPI (about 10 s with pyvisa-py) |
| `screenshot.py <COM> <file.png>` | Screenshot through the `#SCREEN` command (about 1.6 s) |
| `waveform.py <COM> <file.csv>` | Waveform of both channels as CSV in volts and seconds (`#WAVE`) |
| `sigrok_capture.sh <COM> <file> [frames] [format]` | Capture with sigrok-cli |
| `send_command.ps1 -Command "<text>"` | Send one command line and print the reply |
| `set_commands_test.ps1` | Checks the `#SET` commands |
| `fel_cycle.sh [COM]` | Development: load the freshly built firmware into the scope's RAM |

## Status

Checked on one FNIRSI-1013D (boot loader v0.05 on the card) with a 1 kHz calibration signal:

- All SCPI and `#` commands listed in the reference, through PyVISA.
- Voltages from the downloaded waveform equal the scope's own Vmin/Vmax/Vpp readings.
- Time axis and trigger point: 1000 Hz measured, trigger edge within one sample of the reported index.
- sigrok-cli 0.8.0-git: scan, reading the settings, capturing frames, setting time base and volt/div.

Known limits:

- Only the short time base (200 ms/div to 5 ns/div) can be set remotely, not the long (roll) one.
- The trigger level in volts and the channel offset assume that zero volts is at the channel's
  trace marker; this was not checked against a known DC level.
- Settings changed over USB are not saved to the card; after a restart the saved ones are back.
- PulseView finds the scope and reads its settings (same driver as sigrok-cli); capturing in its
  window was not checked. ngscopeclient was not tried.
- Installing a build on the SD card through the updater was not tried with this fork yet; so far
  it has only been run by loading it into RAM (see below).
- The remote commands are handled in the main loop and while a menu waits for touch. A build
  that hangs stops answering; there is no watchdog once the first command has been received.

## Building

Needed: `arm-none-eabi-gcc` (tested with Arm GNU Toolchain 14.2.Rel1), GNU make, Python 3,
and a POSIX shell (Git Bash on Windows).

```
cd "src_v027t/v0.27t clear  usb interface kode/fnirsi_1013d_scope"
make build
```

The result is `dist/Debug/GNU_ARM-Linux/fnirsi_1013d_scope.bin`. The last step of the upstream
makefile copies the file to a folder that does not exist here; that error is harmless.

Two switches in `variables.h` decide what kind of build it is:

| Switch | 1 (as committed, for development) | 0 (for a build installed on the card) |
|---|---|---|
| `DEV_FORCE_SERIAL_MODE` | USB is always a serial port; the scope cannot be a USB drive | The menu setting decides |
| `DEV_FEL_SESSION_GUARD` | A build started through `#FEL` that hangs while starting resets itself back into FEL mode | No watchdog |

## Installing

**Running it without installing (what has been tested):** put the scope into FEL mode (FEL
button of the boot menu, or the `#FEL` command once this firmware runs) and load the build into
RAM with [xfel](https://github.com/xboot/xfel):

```
xfel write 0x7FFFFFE0 fnirsi_1013d_scope.bin
xfel exec 0x80000000
```

On Windows the FEL device needs the WinUSB driver (Zadig). After a power cycle the scope starts
whatever is on the SD card again.

**Installing on the SD card (not tried with this fork):** the scope must already run the Atlan
firmware with its boot loader and updater; follow the
[upstream guide](https://github.com/Atlan4/Fnirsi1013D/tree/main/Guide%20to%20firmware) for that.
Build with both switches above set to 0, name the file like the upstream scope images
(`scope v0.27t SCPI1.bin`), and upload it with the UPDATER from the boot menu like any upstream
`scope v*.bin`. Use a spare SD card so that the working one stays as it is.

**USB serial mode:** remote control needs the USB serial mode switch in the system settings
(other settings) turned on; it takes effect at the next start. Leave "dev mode" off: it sends a
status line over the serial port on every pass of the main loop.

## Repository layout

| Path | Content |
|---|---|
| `src_v027t/v0.27t clear  usb interface kode/fnirsi_1013d_scope/` | Scope firmware source (upstream v0.27t plus this fork's changes) |
| `.../scpi.c`, `scpi.h` | SCPI interpreter |
| `.../usb_interface.c` | USB device code and the `#` commands |
| `.../mksunxi`, `flashfilepacker` | Python replacements of the upstream Linux build tools |
| `bootloader_src/` | Upstream boot loader source, unchanged, for reference |
| `usb_tests/` | PC-side test and helper scripts |
| `docs/` | Command reference and development notes |

## Licence and credits

GPL-3.0, like the upstream project; see [LICENSE](LICENSE).

- pecostm32: the original open source firmware for the FNIRSI-1013D.
- Atlan4: the continued firmware this fork is based on, including the USB CDC serial port.
- The SCPI command names follow the Rigol DS1000Z and DS1000E programming manuals. This project
  is not affiliated with Rigol or FNIRSI.
