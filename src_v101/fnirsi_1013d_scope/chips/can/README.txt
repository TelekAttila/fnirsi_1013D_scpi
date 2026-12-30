CAN files for the decoder of the FNIRSI 1013D firmware (v1.01c8 and later)

Copy this folder to the SD card as \chips\can\. In the List (protocol CAN) the Chip button chooses the file (Off: no
names). The decoder reads one line (CH1, or CH2 with Swap): RX or TX of a CAN transceiver (button RX/TX in the decoder
window), or CAN_H against ground (button CAN_H: dominant is high). Classic CAN 2.0A / 2.0B and (v1.01c9) ISO CAN FD
(up to 64 data bytes, the data rate of BRS frames set in the decoder window; the older non-ISO CAN FD is not decoded).

Keys (one per line, # starts a comment):
  NAME=text               the name in the list (up to 50 characters)
  SHORT=text              up to 7 characters, shown on the Chip button
  PINS=pkg,signal,pin     the probe connection (as in \chips\spi): package, the signal on CH1, its pin (number, - or
                          module); up to 2 lines, e.g. PINS=SO8 TJA1050,RXD,4
  ID=id,name[,EXT]        a frame ID (hex) and its name; an ID above 7FF (or EXT) is a 29 bit ID
  ORDER=BE                bytes of a value: BE (default for CAN) or LE (J1939)
  DATA=id,offset,length,name,type[,more]
                          a value in the data bytes of the frames with that ID (* = any ID): offset from 0 (hex: CAN FD
                          up to 3F = byte 63), length 1..4
     id:off=val           the line only when the data byte at off has the value val (all hex), e.g. 7E8:2=0C for
                          OBD-II PID 0C; off must be before the value
     type HEX / DEC / BIN   the value as it is
     type U / S             unsigned / signed number, then: scale,unit,shift,mask (all optional), e.g. U,0.25,rpm
     type BITS              then the names of bit 7 .. bit 0 (- for none)
The Info column shows the name of the ID on the ID row and "name = value" on the last byte of each value.
v1.01d9: SIG=id,byte,bit,bits,name,U|S,scale,offset,unit   a signal by its bits (a simple DBC line):
                          byte = the first data byte (decimal, from 0), the bytes put together by ORDER (BE: the
                          first byte highest), bit = how far the value is shifted right (its lowest bit), bits = its
                          length (bit + bits up to 32); U unsigned / S signed; value x scale + offset, then the unit
                          (scale and offset decimal with a dot), e.g. SIG=3E9,0,0,16,Speed,U,0.01,0,km/h
                          shows "Speed = 52.00 km/h" on the last byte of the signal
v1.01d9: names from the List: tap the ID row (the List marks it and shows Edit name / Delete name in the title band),
                          Edit opens a keyboard and writes ID=id,name into the chosen file (no file chosen: a new
                          \chips\can\user.txt "User CAN IDs", chosen at once)
