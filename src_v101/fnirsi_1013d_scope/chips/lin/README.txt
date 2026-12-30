LIN files for the decoder of the FNIRSI 1013D firmware (v1.01d2 and later)

Copy this folder to the SD card as \chips\lin\. In the decoder window (protocol LIN) the button in the row "Chip"
chooses the file (the Chip button of the List does the same). v1.01d7: a window with a tab per CAT= (AR6000);
Auto = the checksum version only (LIN 1.x classic / 2.x enhanced), Off = raw frames (no Info). One file per chip and configuration:
the frames (IDs) and the bits of the signals differ between them, the ID alone does not tell the configuration.

NXP AR6000 alternator regulator (data sheet Rev. 5.2, 2019), the configuration is set by OTP in the regulator:
  ar6a1 .. ar6a4   LIN1 .. LIN4 version A      ar6b1 .. ar6b4   LIN1 .. LIN4 version B
  ar6c             version C                   ar6d1i / ar6d2i  LIN1 / LIN2 version D with IEXC
  ar6e             version E                   ar6d1t / ar6d2t  LIN1 / LIN2 version D with T (temperature)
  LIN 1.3 (classic checksum) or 2.1 (enhanced) by OTP: Version Auto in the decoder window shows which one.
  LIN line on CH1 (CH2 with Swap) against ground, 10.4 or 19.2 kbit/s.
  Not linear values (the speed code, the LRC times of B / C / E) are shown as the code or by the table of the data sheet.

Keys (one per line, # starts a comment; the numbers are hex unless said otherwise):
  NAME=text               the name in the list (up to 50 characters)
  SHORT=text              up to 7 characters, shown on the Chip buttons
  CAT=text                the tab of the chip window (up to 11 characters, v1.01d7); without it "Other"
  PINS=pkg,signal,pin     the probe connection: package, the signal on CH1, its pin; up to 2 lines
  ID=id,name              a frame: the 6 bit ID (00..3F) and its name (up to 17 characters), shown on the PID row
  DATA=id,offset,length,name,type[,more]
                          a signal in the data bytes of the frame with that ID (* = any): offset from 0 (byte 1 of
                          the data sheet is 0), length 1..4 bytes (LIN: low byte first), name up to 17 characters
     id:off=val&mask      the line only when the data byte at off, with the bits of mask, is val
                          (e.g. 15:2=01&07: byte 2, bits 2..0 = 1); off must be before the signal
     type HEX / DEC / BIN   the value as it is
     type U / S             unsigned / signed number, then: scale,unit,shift,mask,offset (all optional; scale and
                            offset decimal with a dot), value = ((bytes >> shift) & mask) x scale + offset,
                            e.g. U,0.1,V,0,3F,10.6 = bits 5..0 x 0.1 V + 10.6 V
     type LIST              then shift,mask,name0/name1/... : the value (bits by shift / mask) as a name, the number
                            when the list is shorter, e.g. LIST,0,7,Bosch/Valeo/Delphi
     type BITS              then the names of bit 7 .. bit 0 (- for none): the bits that are 1
The Info column of the List shows the frame's name on the PID row and on each data byte every signal that ends in it:
"Vset 14.3 V", "Ramp 3 s, LRC off rpm 3000".
