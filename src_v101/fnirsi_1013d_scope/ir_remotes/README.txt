IR remote controls for the IR decoder of the FNIRSI 1013D firmware (v1.01e1 and later)

Copy the files of this folder to the SD card into \ir_remotes\ (the root of the card). The firmware reads them when
the List opens and writes names into them (Edit name in the List). The Makefile does not copy this folder: the copy
on the card is the one in use (names added on the scope stay there).

One remote a file (*.txt, name up to 8 characters):
  NAME=Samsung TV    the maker and the device (up to 39 characters), shown in the Info column
  SHORT=SAMTV        up to 7 characters, the IR button of the List
  CAT=TV             the tab of the remote list
  PROTO=Samsung      the NAME of a protocol file of \chips\ir\protocols
  ADDR=07            the address (hex, as the List shows it)
  KEY=02,Power       a key: its command (hex) and name (up to 15 characters); up to 64 keys

Settings > Files & USB > IR remotes: Export copies all files into \ir_export, Import merges the files of \ir_import
(new remotes added, the keys of a remote that is there added, nothing deleted; Keep / Replace / All for a key with
another name). The full description: ir_file_format v1.01e1.txt.
