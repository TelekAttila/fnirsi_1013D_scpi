IR files for the decoder of the FNIRSI 1013D firmware (v1.01d8 and later)

Copy this folder to the SD card as \chips\ir\ (with \chips\ir\protocols\). v1.01e1: the remote controls are no longer
here but in \ir_remotes\ in the root of the card (see its README.txt); remote files left in \chips\ir\ are not read. The IR decoder has no protocol built in:
it decodes with the files of \chips\ir\protocols. A file with an error is shown in red in the lists ("file error"
and what is wrong) and not used. The full description: ir_file_format v1.01d8.txt (next to the firmware sources).

\chips\ir\protocols\*.txt  one protocol a file (JVC, LG, NEC, NEC Ext, Panasonic, RC5, RC6, RCA, Samsung, Sharp, Sony;
                           a new one is a new file). Numbers decimal, times in us:
  NAME=Panasonic           CODING=DISTANCE (or WIDTH, MANCHESTER)
  LEADER=3456,1728         REPEAT=mark,space (optional)        BIT=432,432,1296 (mark, space 0, space 1)
  BITS=48                  ORDER=LSB                           STOP=1
  ADDR=16,8                CMD=32,8                            EXT=0,16    (start bit, length; ADDR@15=... for 15 bits)
  INVERSE=a,b,len / EQUAL=a,b,len / FIXED=pos,value            checks;  MODE=, TOGGLE=, CMDBIT=pos,shift[,INV]
  XOR=dest,len,s1,s2..     the XOR of fields (Panasonic check byte)
  MANCHESTER: HALF=t, ONE=MS / SM, DOUBLE=n (a bit of double length)

\ir_remotes\*.txt (v1.01e1)  one remote control a file (numbers hex):
  NAME=Samsung TV   SHORT=SAMTV   CAT=TV   PROTO=Samsung   ADDR=07   (NAME: maker and device, shown in the Info)
  KEY=02,Power                   KEY=07,Vol+   ...      (up to 64 keys, names up to 15 characters)

Own remote: choose the protocol (or Auto), press each key, Save the List (\protocol_log\ir\IR_...txt): the Value column has
the address and the command of each key in the Addr / Data format (HEX: 0x07 0x02). Write ADDR= and KEY= from it.

In the List: the IR button (the protocol and the remote) opens a window over the whole screen: left the protocol
(Auto: by the leader, Off: only the lengths of the marks and spaces), right the remote (Auto: the first remote with
the frame's protocol and address, "+n" in the Info when more have them; Off: no names).
The Info column shows the key's name ("Vol+ (repeat)" when held), the remote, the protocol's details and the carrier
in kHz when the probe is on the LED. The decoder window: Names (the labels above the trace with the key names),
Remote, Protocol, Trigger (Off, an address, a key: RUN stops when it comes).

The sample remotes (Arduino kit, LG, Panasonic, Philips, Samsung, Sony, Toshiba TV) are written from memory of the
public command tables, not copied from a remote database, and not checked with real remotes.
