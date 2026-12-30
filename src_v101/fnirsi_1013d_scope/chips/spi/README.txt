SPI chips for the decoder of the FNIRSI 1013D firmware (v1.01c2 and later)

Copy this folder to the SD card as \chips\spi\. In the List (protocol SPI) the Chip button chooses the chip (Off: no
names). The decoder reads one data line (CH2, or CH1 with Swap): MOSI shows the commands of the master, MISO the answers.
A frame is a group of words without a long pause of the clock (there is no CS input).

Keys (one per line, # starts a comment):
  NAME=text (up to 50 characters, v1.01c3; before up to 26), SHORT=text (7 characters)
  PINS=pkg,CH1 signal,CH1 pin,CH2 signal,CH2 pin
                          (v1.01c7) the probe connections, up to 56 characters; a pin is a number, - or module; up to 2
                          lines, e.g. PINS=SO8,SCK,6,SI,5 and PINS=SO8,SCK,6,SO,2. CH2 is the one data line the decoder
                          reads: SI / MOSI for the commands of the master, SO / MISO for the answers (ADC results,
                          thermocouple values). Shown in the decoder window as "SHORT (SO8): CH1 = SCK pin 6, CH2 = SI pin 5"
                          (Swap exchanges the channels); another form is shown as free text
  FRAME=1                 no command byte: the bytes are taken by their place in the frame (ADC, DAC, sensors)
  ORDER=BE                bytes of a value: BE (SPI default) or LE
  CMD=code,name[,address bytes[,dummy bytes]]
                          the first byte of a frame; then its address bytes (shown as "Addr = 0x...") and dummy bytes
  DATA=cmd,offset,length,name,type[,more]
                          a value in the data bytes after the command (and its address / dummy bytes); cmd * = any
                          (FRAME=1: offset counts from the first byte of the frame)
     type HEX / DEC / BIN   the value as it is
     type U / S             unsigned / signed number, then: scale,unit,shift,mask (all optional)
     type BITS              then the names of bit 7 .. bit 0 (- for none)
