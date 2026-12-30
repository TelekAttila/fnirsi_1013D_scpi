Chip files for the decoder of the FNIRSI 1013D firmware (v1.01c2 and later)

Copy this folder with its subfolders to the root of the SD card as \chips\ :
  \chips\i2c\   I2C chips   (before v1.01c2 the folder \i2c_chips\)
  \chips\ow\    1-Wire chips
  \chips\spi\   SPI chips
  \chips\can\   CAN IDs and values (v1.01c8)
  \chips\dmx\   DMX512 fixtures (v1.01c9)
  \chips\lin\   LIN chips / configurations, e.g. NXP AR6000 (v1.01d2)
  \chips\ir\    \chips\ir\protocols\ the IR protocols (v1.01d8; the IR decoder needs them); the remote controls
                are in \ir_remotes\ in the root of the card since v1.01e1 (not in this folder)
One file per chip (*.txt, name up to 8 characters). The format of each protocol is in the README.txt of its folder.
The List of the decoder reads the folder of its protocol each time it opens.
