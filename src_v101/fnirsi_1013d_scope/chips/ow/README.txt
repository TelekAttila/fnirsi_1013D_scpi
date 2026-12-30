1-Wire chips for the decoder of the FNIRSI 1013D firmware (v1.01c2 and later)

Copy this folder to the SD card as \chips\ow\. In the List (protocol 1-Wire) the Chip button chooses the chip:
Auto takes the chip by the family code of the ROM (Read ROM / Match ROM), Off shows no chip names.
After Skip ROM the chosen chip, or with Auto the last chip seen by its family code, is used.

Keys (one per line, # starts a comment):
  NAME=text               the name in the list (up to 50 characters, v1.01c3; before up to 26)
  SHORT=text              up to 7 characters, shown after "Family" and on the Chip button
  PINS=pkg,signal,pin     (v1.01c7) the probe connection: package, the 1-Wire signal on CH1 and its pin (a number,
                          - for none or module), e.g. PINS=TO-92,DQ,2; up to 2 lines; shown in the decoder window as
                          "SHORT (TO-92): CH1 = DQ pin 2" (CH2 with Swap); another form is shown as free text
  FAMILY=28               the family code (hex), the first byte of the ROM code
  ORDER=LE                bytes of a value: LE (1-Wire default) or BE
  CMD=code,name           a function command (hex) and its name
  DATA=cmd,offset,length,name,type[,more]
                          a value in the bytes after the command cmd: offset from 0, length 1..4 bytes
     type HEX / DEC / BIN   the value as it is
     type U / S             unsigned / signed number, then: scale,unit,shift,mask (all optional)
                            S,0.0625,C       signed x 0.0625, unit C
                            S,0.25,C,2       >> 2 first
                            U,1,,0,FFF       & 0xFFF
     type BITS              then the names of bit 7 .. bit 0 (- for none); the set bits are listed
The Info column shows the name on each byte of a value and "name = value" on its last byte.
