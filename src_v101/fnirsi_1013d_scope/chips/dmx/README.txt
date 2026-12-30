DMX512 fixtures for the decoder of the FNIRSI 1013D firmware (v1.01c9 and later)

Copy this folder to the SD card as \chips\dmx\. In the List (protocol DMX) the Chip button chooses the fixture (Off: no
names); the choice is not saved with the settings (no room left), it is Off after the start. The decoder reads one line
(CH1, or CH2 with Swap): the output of an RS-485 receiver or Data+ against ground (Norm, idle high), or Data- (Inv).
DMX512 is 250 kbit/s 8N2: at least 3 samples per bit are needed (750 kSa/s and more).

Keys (one per line, # starts a comment):
  NAME=text               the name in the list (up to 50 characters)
  SHORT=text              up to 7 characters, shown on the Chip button and in the Info column
  PINS=pkg,signal,pin     the probe connection, e.g. PINS=XLR,Data+,3; up to 2 lines
  START=n                 the start address of the fixture (decimal, 1 .. 512; 1 when missing)
  CH=n,name               channel n of the fixture (decimal, from 1) and its name (up to 17 characters), up to 40 lines
The Info column of the List shows "SHORT n: name" on the slots from the start address on.
XLR pins (3 and 5 pin): 1 ground (shield), 2 Data-, 3 Data+.
