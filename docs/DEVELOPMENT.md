# Development notes

How to build and test changes without touching the scope, and the pitfalls found while getting there.
Everything here was done on Windows 11 with Git Bash; the paths and tools reflect that.

## Tools

| Tool | Used for | Notes |
|---|---|---|
| Arm GNU Toolchain (`arm-none-eabi-gcc` 14.2.Rel1) | Compiling | |
| GNU make, Python 3 | Build, `mksunxi` | |
| [xfel](https://github.com/xboot/xfel) 1.4.0 | Loading a build into RAM in FEL mode | Expected in `tools/xfel/xfel.exe` |
| [Zadig](https://zadig.akeo.ie/) | WinUSB driver for the FEL device | Once |
| Python packages `pyserial`, `pillow`, `pyvisa`, `pyvisa-py` | Test scripts | |
| [sigrok-cli](https://sigrok.org/wiki/Downloads) | Optional | Expected in `tools/sigrok-cli/`; the Windows installer can be unpacked with 7-Zip instead of installed |

`tools/` is not part of the repository.

## The development loop

```
sh build.sh dev          (or a plain "make build" in the firmware folder)
sh usb_tests/fel_cycle.sh COM6
python usb_tests/scpi_test.py COM6
```

`fel_cycle.sh`:

1. If the scope answers on the serial port, sends `#FEL`. The firmware writes boot choice 2 (FEL)
   into the configuration sector of the SD card and restarts; the boot loader enters FEL mode.
2. Loads the build with `xfel write 0x7FFFFFE0 <bin>` and starts it with `xfel exec 0x80000000`.
3. Waits until the new build answers `#VER`.

Exit code 0: the new build runs. 2: it did not answer, but the scope is back in FEL mode by
itself, ready for the next load. 1: anything else.

One cycle takes about 20 seconds. The very first time the scope has to be put into FEL mode by
hand (FEL button in the boot menu).

When done, send `#RESET`: the scope then runs what its card holds again.

### The start guard

With `DEV_FEL_SESSION_GUARD` (on in a development build, see `DEV_BUILD` in `variables.h`) a build that was started through `#FEL`:

- starts the hardware watchdog (16 s) in the first lines of `main()`,
- leaves boot choice 2 on the card and feeds the watchdog from the main loop,
- on the first command line from the PC (or after 30 s without one) puts the boot choice back to
  4 (boot menu) and switches the watchdog off.

A build that hangs while starting is therefore reset by the watchdog and lands in FEL mode again.

Consequences to know about:

- After a hung build the card still holds boot choice 2: the scope goes to FEL mode (black screen)
  at every power-on until a good build has been loaded and has received one command. Do not end
  a session in that state.
- A hang after the first command is not covered. Power-cycle and press FEL in the boot menu.
- Boot loader v0.05 does not clear boot choice 2 by itself; newer ones may.

### Driving the scope from tests

- `#TOUCH,x,y` taps the screen, `#SCREEN` or `:DISPlay:DATA?` returns what is shown. Together
  they allow menu functions to be tested without a person.
- Commands are also handled while a menu is open: `tp_i2c_read_status()` calls the command
  handler, because menus wait for touch in their own loops.

## SD card layout

Everything the scope starts from lies in front of the first partition of its (internal) SD card.

| Sector | New layout (Atlan after v0.26v7) | Old layout (seen on the test device: boot loader v0.05) |
|---|---|---|
| 16 | Boot loader (`eGON.BT0`); v0.7: 61 sectors | Boot loader (`eGON.BT0`, 61 sectors) |
| 80 | Updater | Scope program v0.26v7 (608 sectors) |
| 708..710 | 708 input calibration, 709 settings, 710 display configuration and, at offset 0x1F, the boot choice | Same |
| 711..713 | Firmware 1.01: decoder settings, a game score, logic analyser settings | Unused |
| 750 | Scope program; v1.01m5: 2497 sectors | Empty |
| 8192 | First partition (files) | Same |

Boot choice (boot loader v0.7): 0 scope program, 1 another program (not examined), 2 FEL mode,
3 updater; 4 and above show the boot menu, which starts the scope program after about two
seconds without a touch. (The boot loader source in `bootloader_src` is a later version, where
1 is the updater.)

A program of this firmware's size cannot go to sector 80 of an old card: it would run over the
settings sectors. That is why `sd_install.py install` only writes at sector 750 and
refuses a card that has no program there.

`sd_install.py <COM> info` and `#SDREAD` are read only and safe on any card.

### Settings of the two firmware lines

The settings sector 709 carries a version word: 0x0014 in v0.27t, 0x0015 in v1.01. Each line
rejects the other's sector, uses defaults instead **and writes them to the card at once**. So
loading a 1.01 build into RAM on a scope whose card holds v0.27t used to destroy the saved
settings, and the v0.27t on the card then started with USB serial mode off: unreachable until
someone used the touch screen. Hence, in a development build (`DEV_KEEP_FOREIGN_SETTINGS`):

- settings that cannot be read are left alone on the card,
- the "Load default settings value, touch the screen" notice is skipped. During that notice the
  firmware already answers USB commands, but its start is not finished (record length 0),
- `#SDWRITE` may write sector 709, to put settings back from a backup.

A development build still writes the settings when it is told to (`#SAVE`) or when the scope is
switched off with its power button while it runs.

The calibration sector 708 has the same format in both lines and is only written by a calibration.

### Converting an old card over USB

```
sh build.sh release
sh build.sh dev && sh usb_tests/fel_cycle.sh COM6
python usb_tests/sd_install.py COM6 convert "bootloader v0.7.bin" "updater v0.02r.bin" "dist/scope v1.01m5 SCPI2.bin" card_backup.img
```

The boot loader and updater are the upstream files from `Guide to firmware/firmware_Atlan_Peco`
(the ones published next to scope v0.27u). The command checks all three images, saves the card
up to the end of the program area, then writes and verifies the scope program, the updater and
last the boot loader. This was done once, on the test device, with the v0.27t program; the 1.01
program was later put on that card with `sd_install.py install` and boot loader v0.7 starts it.
The current upstream boot loader (v1.2) and updater (v0.06w) were not tried.

Know the risk before doing it: the boot loader is what the processor's boot ROM starts. An image
with a wrong checksum is skipped by the boot ROM, but one that is valid and hangs before it
shows its menu leaves a scope that can only be recovered by taking the SD card out and writing
the backup to it with a card reader. What speaks for v0.7 on a scope that ran v0.05: its clock
and memory initialisation code is instruction for instruction the same.

The boot loader can be tried from RAM first, without touching the card: in FEL mode write the
image to DRAM, and start it with a few instructions that switch the caches off, invalidate them
and copy it to address 0. Two things to know: the old boot loader enters FEL mode with the
instruction cache on, so without the invalidation the processor runs stale code and hangs; and
the memory initialisation call in the copy has to be replaced by a no-op, since the memory is in
use already. A boot loader that hangs in such a trial needs the scope switched off and on.

In such a trial of v0.7 its boot menu did not time out, while after a real restart from the
card it starts the scope program within about three seconds.

## Pitfalls

### The image header (`mksunxi`)

`start.s` already emits the 32 byte eGON header and the image is linked at 0x7FFFFFE0. `mksunxi`
must only fill in the length (offset 16) and the checksum (offset 12) and pad the file to a
multiple of 512 bytes. A tool that prepends a second header shifts the image by 32 bytes: code
with relative branches still runs, but every absolute reference (fonts, text, USB descriptors,
palette, handler tables) reads 32 bytes off. The symptoms were wrong colours, garbage text, no USB
enumeration, a hang when interrupts were enabled and a failing SD card mount. The Python `mksunxi`
in this repository refuses to work on an image that has no header or two of them, and reproduces
the upstream `scope v0.27u.bin` byte for byte.

Checksum: put 0x5F0A6C39 at offset 12, add up the file as little endian 32 bit words, store the sum.

### USB serial port

- **Transmit:** data is queued in a 32 KB ring and only leaves in `usb_CDC_in_ep_callback()`,
  which is called from the main loop only. Every reply has to be followed by that call.
- **Packet size:** with full 512 byte packets whole packets got lost on Windows whenever the PC
  program read slower than the scope sent (a screenshot through PyVISA never arrived complete),
  although the scope had sent every one. Replies longer than two packets therefore go out in
  511 byte packets. Short replies stay in full packets: sigrok takes a 600 point frame as
  complete only when a single read returns all of it. Both halves are needed.
- **Time limit:** upstream drops what is queued when the PC takes no packet for 100 ms. While a
  remote command is answered the limit is 3 s (`usb_cdc_tx_timeout_ms`); `#TXSTAT` counts drops.
- **Exact multiples of 512 bytes:** the Windows driver holds such a transfer back until a shorter
  packet arrives. Large replies end with a short line (`#END`, or the line feed of a SCPI block).
- **Receive:** bytes go from the interrupt handler into a buffer; the commands are run by
  `usb_CDC_service()` in the main loop, which hands lines to `remote_execute()`.
- **Mode:** serial or mass storage is a saved menu setting that takes effect at the next start.
  `DEV_FORCE_SERIAL_MODE` overrides it so that a development build is always reachable.
- **Dev mode** (menu setting) floods the port with a status line on every pass of the main loop.
  Keep it off.

### Firmware specifics

- There is no C library: no `printf`, `strcat`, `toupper`. `scpi.c` has its own number formatting
  and parsing, `libc_compat.c` supplies `strcmp` and `strncmp`. Floating point is software
  (`-mfloat-abi=soft`).
- The upstream makefile's last steps copied files around the author's folders and ran
  `sudo sunxi-fel`; they are replaced by `objcopy` and the Python `mksunxi`.
- Measurements for SCPI come from the firmware's own tile functions (`scope_display_vmax()` and
  the like); `scope_print_value()` keeps the number before it is cut to three digits.
- The source files use CRLF line ends; `.gitattributes` keeps them as they are.
- `VERSION_STRING` is also written into saved waveform files (7 bytes). The fork's mark is the
  separate `VERSION_SUFFIX` (`SCPI2`); raise its number when the remote commands change.
- The time base has to be set with `scope_set_timebase()`; writing only the FPGA time base leaves
  the sample rate unchanged.
- Probe factor and invert are software-only settings; nothing is sent to the FPGA for them.
- `:TRIGger:EDGe:LEVel` and `#SET,TLEVEL` use the screen position of the trigger level, counted
  upwards (213 is drawn at screen y 236).

### sigrok

- The `rigol-ds` driver's DS1000Z path (protocol V4) cannot work over a serial port: after
  `:WAV:DATA?` it reads without waiting and, finding nothing yet, sends the whole request again.
  The DS1000E path (protocol V2, model DS1052E) waits for the data, and that model has two
  channels like this scope. Hence the DS1052E identity.
- `sigrok-cli -l 5` prints every SCPI command it sends, which shows at once what a driver expects.

## Adding a SCPI command

1. Write a handler `static void scpi_xxx(uint32 suffix, uint8 query, const char *arg)` in `scpi.c`.
   `suffix` is the number in the header (`CHANnel2` gives 2), `query` is 1 for the `?` form.
2. Add a line to `scpi_commands[]`: the pattern uses capitals for the short form and `#` where a
   number may follow (`"CHANnel#:SCALe"`). Set the third field to 1 for an action without parameter.
3. Reply with `scpi_reply()`, `scpi_reply_int()` or `scpi_reply_float()`; report problems with
   `scpi_set_error()`.
4. Add a check to `usb_tests/scpi_test.py`.

## Not done

- Starting from the card was tested through watchdog restarts (`#RESET`, `#FEL`), not yet by
  switching the scope off and on by hand.
- The upstream updater v0.02r was written to the card and verified, but never started. The
  current upstream boot loader, updater and migration tool were not tried.
- The test scope has the original FNIRSI FPGA: nothing that needs the upstream FPGA image was run.
- `sd_install.py convert` was run once, on one device.
- The boot loader sub-project (`bootloader_src/`) is unchanged upstream code; its build tools are
  still the Linux binaries.
- The long (roll mode) time base cannot be set remotely.
