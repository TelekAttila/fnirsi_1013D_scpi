# Command reference (interface version SCPI2)

The scope is a USB serial port (CDC, USB ID `0483:5740`). Commands are text lines ending in
line feed (a carriage return before it is ignored). Baud rate settings have no effect.

Two command families share the port:

- lines starting with `#` are the [`#` commands](#-commands),
- every other line is [SCPI](#scpi-commands).

Replies end with a line feed. Binary data (waveform, screenshot) is described with each command.

Things a PC program has to allow for:

- When the port is opened the upstream firmware may send a line `#READY DSO1013D-scope <version>`
  that nobody asked for (not while the Rigol identity is on). Discard what is in the receive
  buffer before the first command.
- An empty line, the letter `p`, and a letter `a`..`k` followed by a number are test commands of
  the upstream firmware (an empty line lists some internal values and ends with `#DONE`). Do not
  send empty lines.
- A long reply (waveform, screenshot) is dropped by the scope when the PC takes none of it for
  3 seconds.

## SCPI commands

Subset of the Rigol DS1000Z command set. Rules:

- Short or long form, any case: `:CHAN1:SCAL?` is the same as `:channel1:scale?`.
- The leading colon is optional.
- Several commands on one line are separated by `;`, each written with its full path.
- A command that sets something sends no reply. Errors are collected for `:SYSTem:ERRor?`
  (only the first one since the last query is kept).
- Numbers are plain or exponent notation (`0.001`, `1e-3`); unit suffixes are not understood.
  Number replies look like `1.000000e-03`.
- `<n>` is the channel, 1 or 2.

### General

| Command | Description |
|---|---|
| `*IDN?` | `FNIRSI,1013D,0,v1.01m5 SCPI2` (or a Rigol identity, see [sigrok](#sigrok-and-the-rigol-identity)) |
| `*OPC?` | Always `1`; every command is finished before the next one is read |
| `*CLS` | Clear the stored error |
| `*ESR?`, `*STB?` | Always `0` |
| `:SYSTem:ERRor?` | `0,"No error"` or the stored error; clears it |
| `:RUN`, `:STOP` | Same as the RUN/STOP button |
| `:SINGle` | Single trigger mode: one capture, then stop |

Error codes: `-109` missing parameter, `-113` undefined header (also a channel other than 1 or 2),
`-221` settings conflict (not possible in the current mode), `-222` data out of range,
`-224` illegal parameter value.

### Channels

| Command | Values | Description |
|---|---|---|
| `:CHANnel<n>:DISPlay` | `ON` `OFF` `1` `0` | Channel on or off; query gives `1` or `0` |
| `:CHANnel<n>:COUPling` | `AC` `DC` | Input coupling |
| `:CHANnel<n>:SCALe` | volts per division | The nearest of the seven settings is taken: 5, 2.5, 1, 0.5, 0.2, 0.1, 0.05 V/div times the probe factor |
| `:CHANnel<n>:PROBe` | `0.5` `1` `10` `20` `50` `100` `1000` | Probe factor. Only changes how voltages are shown and calculated |
| `:CHANnel<n>:INVert` | `ON` `OFF` `1` `0` | Invert the trace on the screen |
| `:CHANnel<n>:OFFSet?` | query only | Volts between the trace marker and the middle of the screen, up is positive |

### Time base and acquisition

| Command | Values | Description |
|---|---|---|
| `:TIMebase:SCALe`, `:TIMebase:MAIN:SCALe` | seconds per division | Nearest setting from 200 ms/div to 5 ns/div (1-2-5 steps). While running the sample rate follows; while stopped only the displayed zoom changes |
| `:TIMebase:OFFSet?`, `:TIMebase:MAIN:OFFSet?` | query only | Time of the middle of the `NORMal` mode waveform relative to the trigger point |
| `:ACQuire:SRATe?` | query only | Sample rate in samples per second |
| `:ACQuire:MDEPth?` | query only | Samples in the capture buffer (3000) |

Added in interface version SCPI2:

| Command | Values | Description |
|---|---|---|
| `:ACQuire:TYPE` | `NORMal` `AVERages` | Averaging off or on |
| `:ACQuire:AVERages` | `2` `4` `8` `16` | Number of captures averaged. Takes effect at once while averaging is on, otherwise with `:ACQuire:TYPE AVERages`. Other numbers give error -222 |
| `:ACQuire:MDEPth` | `3000` `6000` `9000` `12000` `15000` or `16000` | Record length. Only the lengths the FPGA holds are accepted; the original FNIRSI FPGA holds 3000, so every other value gives error -222 there. Tested on the original FPGA only |

Averaging and the record length cannot be changed in roll mode (error -221).

### Measurements (SCPI2)

| Command | Description |
|---|---|
| `:MEASure:ITEM? <item>[,<source>]` | One measurement of `CHANnel1` or `CHANnel2` |
| `:MEASure:<item>? [<source>]` | The same, Rigol DS1000E style, for example `:MEASure:VPP? CHANnel2` |

Items: `VMAX`, `VMIN`, `VPP`, `VAVG`, `VRMS` in volts; `FREQuency` in hertz; `PERiod`, `PWIDth`,
`NWIDth` in seconds; `PDUTy`, `NDUTy` as a ratio (0.5 is 50 %). `VAVerage`, `PDUTycycle` and
`NDUTycycle` are accepted as other spellings.

- Without a source the channel of `:WAVeform:SOURce` is measured.
- The values are the ones the scope shows in its measurement tiles, with the full number instead
  of the three digits of the screen.
- The reply is `9.9E37` when there is nothing to measure: the channel is off, or the scope found
  no frequency for the time items. Roll mode is not supported (`9.9E37` and error -221).

### Trigger

| Command | Values | Description |
|---|---|---|
| `:TRIGger:MODE` | `EDGE` | The only trigger type |
| `:TRIGger:STATus?` | query only | `STOP`, `TD` (triggered), `AUTO` or `WAIT` |
| `:TRIGger:SWEep` | `AUTO` `NORMal` `SINGle` | Trigger mode |
| `:TRIGger:EDGe:SOURce` | `CHANnel1` `CHANnel2` | Trigger channel |
| `:TRIGger:EDGe:SLOPe` | `POSitive` `NEGative` | Trigger edge |
| `:TRIGger:EDGe:LEVel` | volts | Trigger level relative to the trigger channel's trace marker. The scope stores it as a screen position, so the step is 1/50 division |

### Waveform

| Command | Values | Description |
|---|---|---|
| `:WAVeform:SOURce` | `CHANnel1` `CHANnel2` | Channel the following commands refer to |
| `:WAVeform:MODE` | `NORMal` `RAW` (`MAXimum` = `RAW`) | `NORMal` (default): up to 1200 samples starting at the left edge of the screen. `RAW`: the whole capture buffer. Changing the mode resets `STARt`/`STOP` |
| `:WAVeform:FORMat` | `BYTE` | One unsigned byte per sample; the only format |
| `:WAVeform:POINts?` | query only | Number of points of the current mode |
| `:WAVeform:STARt`, `:WAVeform:STOP` | point number from 1 | First and last point `:WAVeform:DATA?` sends |
| `:WAVeform:PREamble?` | query only | `format,type,points,count,xincrement,xorigin,xreference,yincrement,yorigin,yreference` |
| `:WAVeform:XINCrement?` `:XORigin?` `:XREFerence?` `:YINCrement?` `:YORigin?` `:YREFerence?` | query only | The preamble values one by one |
| `:WAVeform:DATA?` | query only | Binary block: `#9`, nine digits with the byte count, the samples, line feed. The channel may be named in the query (`:WAV:DATA? CHAN2`) |
| `:WAVeform:STATus?` | query only | `IDLE,<points>` |

Conversion:

```
volts   = (sample - YORigin - YREFerence) * YINCrement
seconds = XORigin + index * XINCrement          (0 is the trigger point)
```

This is the linear form of the scope's own calculation, so results can differ from the on-screen
readings by the scope's integer rounding (well under one sample step).

`:WAVeform:BEGin`, `:WAVeform:END`, `:WAVeform:RESet`, `:WAVeform:POINts:MODE`, `:ACQuire:MEMDepth`
and `:KEY:LOCK` are accepted because Rigol software sends them; the first three and the last two
do nothing.

### Screenshot

| Command | Description |
|---|---|
| `:DISPlay:DATA?` | Binary block holding a complete `.bmp` file: 800 x 480, 16 bits per pixel (RGB565), 768070 bytes. Parameters are ignored |

### sigrok and the Rigol identity

sigrok only talks to instruments it knows. After the `#IDN,RIGOL` command the scope:

- answers `*IDN?` with `RIGOL TECHNOLOGIES,DS1052E,DS1ET000000001,00.04.02.01.00`,
- answers `:WAVeform:DATA?` in the DS1052E format: `#800000600`, then 600 bytes spread over the
  `NORMal` mode points, no line feed, with `volts = (128 - byte) * (volts per division / 25.6) - offset`.

`#IDN,FNIRSI` or a restart switches back. `usb_tests/sigrok_capture.sh` does both around a capture:

```
sh usb_tests/sigrok_capture.sh COM6 capture.csv 3
```

or by hand:

```
sigrok-cli -d rigol-ds:conn=COM6:serialcomm=115200/8n1 --frames 1 -O csv -o capture.csv
sigrok-cli -d rigol-ds:conn=COM6:serialcomm=115200/8n1 --config timebase=1ms --set
```

In this format the data covers five divisions above and below the middle of the screen with
25.6 steps per division; anything outside is clipped. For full resolution use `:WAVeform:MODE RAW`
with the normal identity. sigrok prints "Read should have been completed" after each frame; the
data is complete.

The newer DS1000Z identity was tried and does not work over a serial port: that part of the
sigrok driver sends the request again when the reply is not there at once.

## `#` commands

Replies start with `#OK` or `#ERR`. Unknown commands give `#ERR,UNKNOWN`.

### State and control

| Command | Reply | Description |
|---|---|---|
| `#STATE` | `#OK,RUN=1,TIME=16,TMODE=0,TEDGE=1,TCH=0,TLEVEL=213,CH1EN=1,CH1COUP=0,CH1VDIV=2,CH1PROBE=1,CH1INV=0,CH2EN=...` | All settings as index numbers, see the `#SET` table |
| `#RUN`, `#STOP` | `#OK,RUN` / `#OK,STOP` | Same as the RUN/STOP button; `#ERR,WAVEVIEW` in waveform view mode |
| `#SINGLE` | `#OK,SINGLE` | Single trigger mode |
| `#TOUCH,x,y[,ms]` | `#OK,TOUCH` | Touch the screen at pixel x (0..799), y (0..479) for ms milliseconds (default 100, at most 5000). Works in menus too. `#ERR,RANGE` outside the screen |
| `#IDN,RIGOL`, `#IDN,FNIRSI` | `#OK,IDN` | Choose the identity for SCPI, see above |
| `#FEL` | `#OK,FEL` | Write "start in FEL mode" to the SD card and restart. For development, see DEVELOPMENT.md |

### SD card

| Command | Reply | Description |
|---|---|---|
| `#SDREAD,sector` | `#OK,SDREAD,<sector>,<1024 hex digits>` | One sector of the SD card. Read only. `#ERR,SD_READ` on failure |
| `#FWBUF,offset,hex` | `#OK,FWBUF` | Put bytes (hex, at most 128 per line) into a 512 byte sector buffer at offset 0..511. `#ERR,FWBUF` for bad hex or an offset past the end |
| `#FWSECTOR,index,adler32` | `#OK,FWSECTOR,<index>` | Write the sector buffer as sector `index` (0..4095) of the scope program, that is card sector 750 + index, and read it back. The Adler-32 checksum (decimal) of the buffer must match. Sector 0 must carry the eGON header mark or be all zero. Errors: `#ERR,RANGE`, `#ERR,CHECKSUM`, `#ERR,HEADER`, `#ERR,SD_WRITE`, `#ERR,SD_READ`, `#ERR,VERIFY` |
| `#SDWRITE,sector,adler32` | `#OK,SDWRITE,<sector>` | Like `#FWSECTOR`, with the card sector given directly. Allowed: 16..707 (boot loader, updater) and 750..4845 (scope program). Sectors 16, 80 and 750 must get a program header or zeros. Same errors |
| `#SAVE` | `#OK,SAVE` | Save the current settings to the card, as switching the scope off does. In a development build this includes USB serial mode being on |
| `#RESET` | `#OK,RESET` | Restart the scope; the boot loader starts what the card holds |

`usb_tests/sd_install.py` uses these to install firmware. The partition table, the calibration,
settings and display configuration sectors (708..713) and the file partition cannot be written
with them; `#SAVE`, `#FEL` and the firmware itself write the settings sectors in their own way.
One exception: a development build lets `#SDWRITE` write the settings sector 709, to put back
settings from a backup.

### Diagnostics

| Command | Reply | Description |
|---|---|---|
| `#ACQSTAT` | `#OK,ACQSTAT,FPGA=1,MAX=3000,TOTAL=3000,COUNT=3000,NOF=1500,ROLL=0,VIEW=0,AVG=0` | FPGA kind (1 is the original FNIRSI one), longest record, record length values, roll mode, waveform view, averaging index |
| `#TXSTAT` | `#OK,TXSTAT,DROPPED=0` | Bytes of replies dropped since the start because the PC did not take them in time |

### Settings

All reply `#OK,SET`, or `#ERR,RANGE` where noted.

| Command | Values |
|---|---|
| `#SET,TIME,i` | Time base index 11..34: 11 = 200 ms/div, 12 = 100 ms, 13 = 50 ms, 14 = 20 ms, 15 = 10 ms, 16 = 5 ms, 17 = 2 ms, 18 = 1 ms, 19 = 500 µs, 20 = 200 µs, 21 = 100 µs, 22 = 50 µs, 23 = 20 µs, 24 = 10 µs, 25 = 5 µs, 26 = 2 µs, 27 = 1 µs, 28 = 500 ns, 29 = 200 ns, 30 = 100 ns, 31 = 50 ns, 32 = 20 ns, 33 = 10 ns, 34 = 5 ns. Other values: `#ERR,RANGE` |
| `#SET,VDIV,ch,i` | 0 = 5 V/div, 1 = 2.5 V, 2 = 1 V, 3 = 500 mV, 4 = 200 mV, 5 = 100 mV, 6 = 50 mV (at probe 1x; multiplied by the probe factor) |
| `#SET,PROBE,ch,i` | 0 = 0.5x, 1 = 1x, 2 = 10x, 3 = 20x, 4 = 50x, 5 = 100x, 6 = 1000x |
| `#SET,INV,ch,v` | 0 normal, 1 inverted |
| `#SET,COUP,ch,v` | 0 DC, 1 AC |
| `#SET,CHEN,ch,v` | 0 off, 1 on |
| `#SET,TMODE,v` | 0 auto, 1 single, 2 normal |
| `#SET,TEDGE,v` | 0 rising, 1 falling |
| `#SET,TCH,v` | 0 channel 1, 1 channel 2 |
| `#SET,TLEVEL,v` | 0..401: screen position of the trigger level, counted upwards from the bottom of the trace area |

### Waveform: `#WAVE`

Reply: a header line, then N raw sample bytes of channel 1, N of channel 2, then the line `#END`.

```
#OK,WAVE,N=3000,FS=20000,DIVHZ=200,TIME=16,LONG=0,RUN=0,TRIGIDX=1500,HAVETRIG=0,TRIGX=169,TCH=0,
C1EN=1,C1COUP=0,C1PROBE=1,C1INV=0,C1VDIV=2,C1SVDIV=2,C1CAL=3700857,C1VSF=10000,C1MUL=2000,
C1SCALE=3,C1DCRAW=84,C1POS=123,C1MIN=127,C1MAX=129,C1AVG=127,C1PP=2,C2EN=...
```

(one line; wrapped here)

| Field | Meaning |
|---|---|
| `N` | Samples per channel |
| `FS` | Sample rate, samples per second |
| `DIVHZ` | 1 / time per division |
| `TRIGIDX`, `HAVETRIG` | Index of the sample at the trigger point; 1 when the capture was triggered |
| `TRIGX` | Screen x position of the trigger point |
| `CnVDIV`, `CnSVDIV` | Displayed volt/div index and the one the capture was taken with |
| `CnCAL`, `CnVSF`, `CnMUL`, `CnSCALE`, `CnDCRAW` | Inputs of the voltage calculation below |
| `CnPOS` | Screen position of the trace marker |
| `CnMIN`, `CnMAX`, `CnAVG`, `CnPP` | The scope's own raw measurement values |

The scope's own voltage calculation, with integer steps:

```
value = sample + DCRAW - 128
value = (value * CAL) >> 21
value = (value * VSF) / 10000              only when VDIV and SVDIV differ
volts = value * MUL * 0.01 * 1000^(SCALE - 4)
time  = (index - TRIGIDX) / FS
```

`usb_tests/waveform.py` implements this.

### Screenshot: `#SCREEN`

Reply: the line `#OK,SCREEN,800,480,RGB565,768000`, then 768000 bytes (800 x 480 pixels, RGB565,
little endian, row by row from the top), then the line `#END`. `usb_tests/screenshot.py` saves it as PNG.

### Commands inherited from the v0.27t firmware

| Command | Reply |
|---|---|
| `#VER` | `V1.3.0C MOD V9B4` |
| `#INFO` | `#OK,1013D` |
| `#ECHO,text` | `#OK,text` |

`#WAV2` and `#READ` of SCPI1 were not carried over to SCPI2.
