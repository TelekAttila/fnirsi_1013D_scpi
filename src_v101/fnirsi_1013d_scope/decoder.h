//----------------------------------------------------------------------------------------------------------------------------------
//v1.01c5: the protocol decoder (I2C, UART, SPI, 1-Wire, LIN, CAN button), its List, window and chip files, moved from test.c /
//test.h without a functional change. test.h includes this file, so the callers need no change.
//----------------------------------------------------------------------------------------------------------------------------------

#ifndef DECODER_H
#define DECODER_H

#include "types.h"

//v1.01a2: I2C decoder (SDA = CH1, SCL = CH2)
extern uint8 scope_i2c_enabled;
void   scope_i2c_display(void);
uint32 scope_i2c_tap(int32 x, int32 y);
void   scope_i2c_list(void);
//v1.01a3: decoder settings
extern uint8  scope_i2c_thr_auto;
extern int32  scope_i2c_thr_mv[2];
extern uint8  scope_i2c_addr10;
extern uint8  scope_i2c_dec;
void   scope_i2c_settings_window(void);
uint16 scope_i2c_settings_word(void);
void   scope_i2c_settings_set(uint16 w, uint16 sda, uint16 scl);
void   scope_i2c_chip_name_save(uint16 *p);          //v1.01b4: the chosen chip by its name
void   scope_i2c_chip_name_load(const uint16 *p);
uint32 scope_dec_color(void);                        //v1.01b4: the colour of the chosen protocol
extern uint8 scope_dec_btn_on;                       //v1.01b6: the Decode button of CTRL switches the decoder on
void   scope_dec_trigger_after(void);                //v1.01b8: the decoder trigger (I2C NACK / address) stops RUN
uint16 scope_dec_trig_word(void);
void   scope_dec_trig_set(uint16 w);
void   scope_xc_names_save(uint16 *p);           //v1.01c2: the chosen 1-Wire / SPI chips by name
void   scope_xc_names_load(const uint16 *p);
uint16 scope_dec_flags_word(void);                 //v1.01c3: decoder flags (bit 0 labels in HEX without 0x)
void   scope_dec_flags_set(uint16 w);
//v1.01b1: UART / SPI decoders
uint16 scope_dec_settings_word(void);
uint16 scope_dec_baud_index(void);
void   scope_dec_settings_set(uint16 w, uint16 baud);
const char *scope_dec_name(void);
//v1.01b2: start settings of the decoder (Settings > Measure > Decoder)
extern uint8 scope_dec_start_on;
extern uint8 scope_dec_start_auto;
const char *scope_dec_start_name(void);
void   scope_dec_start_next(void);
uint16 scope_dec_start_word(void);
void   scope_dec_start_set(uint16 w);
//v1.01c8: CAN decoder settings (words 236..242, see variables.h)
void   scope_can_name_save(uint16 *p);
void   scope_can_name_load(const uint16 *p);
uint16 scope_can_settings_word(void);
void   scope_can_settings_set(uint16 w, uint16 idlo, uint16 idhi);
uint16 scope_can_trig_word(uint32 hi);
//v1.01c9: word 243: CAN FD data rate, DMX Inv
uint16 scope_dec_ext_word(void);
void   scope_dec_ext_set(uint16 w);

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01d0: the decoder settings in their own SD sector (raw, before the FAT partition; 708 calibration, 709 scope settings,
//710 display configuration, 711 decoder settings, 750.. the scope firmware). 256 words, one field per word:
//   0 / 1   checksum of the words 2..255 (high / low 16 bits, as sector 709)
//   2       magic 'DE' (0x4445)          3       sector version (DEC_SECTOR_VERSION)
//   4..15   common: 4 decoder on, 5 protocol (0 I2C, 1 UART, 2 SPI, 3 1-Wire, 4 LIN, 5 CAN, 6 DMX, 7 WS2812 (v1.01d2)),
//           6 on at start, 7 protocol at start (0 last, 1..8), 8 threshold Auto at start, 9 threshold Auto (1) / manual (0),
//           10 / 11 manual thresholds CH1 / CH2 in mV (signed), 12 Swap, 13 Addr format, 14 Data format (0 HEX, 1 DEC,
//           2 BIN), 15 flags (bit 0 labels in HEX with 0x, bit 1 CTRL Decode button switches on; bits 8..15 kept free
//           for Live / Watch)
//   16..31  I2C: 16 10 bit addresses, 17 chip (0 Auto, 1 Off, 2.. a file), 18..21 its SHORT name, 22 trigger (0 off,
//           1 NACK, 2 address), 23 trigger address
//   32..47  UART: 32 baud index, 33 7 bit, 34 parity (0 N, 1 E, 2 O), 35 2 stop bits, 36 inverted, 37 (v1.01e0) the
//           List: 0 bytes, 1 lines (to CR / LF) as ASCII, 2 lines as HEX
//   48..63  SPI: 48 mode, 49 LSB first, 50 16 bit, 51 chip (0 Off, 1.. a file), 52..55 its SHORT name
//   64..79  1-Wire: 64 overdrive, 65 chip (0 Auto, 1 Off, 2.. a file), 66..69 its SHORT name
//   80..95  LIN: 80 baud index, 81 version (0 Auto, 1 1.x, 2 2.x), 82 file of \chips\lin (0 Off, 1.. a file; v1.01d2),
//           83..86 its SHORT name; 87 (v1.01d7) 1: word 82 is 0 Auto (checksum version only), 1 Off (raw frames), 2.. a file
//           (0 in older sectors: word 82 as before)
//   96..127 CAN / CAN FD: 96 bit rate index, 97 FD data rate index, 98 CAN_H (1) / RX-TX (0), 99 trigger (0 off,
//           1 error, 2 ID), 100 / 101 trigger ID low 16 / high 13 bits, 102 extended ID, 103 file (0 Off, 1.. a file),
//           104..107 its SHORT name
//   128..143 DMX: 128 Inv, 129 fixture (0 Off, 1.. a file), 130..133 its SHORT name
//   144..175 Live / Watch (v1.01d1): 144 Live (List drawn again after each capture in RUN), 145 Watch view of the List;
//           146..175 free
//   176..191 WS2812 (v1.01d2): 176 order (0 GRB, 1 RGB, 2 GRBW)
//   192..207 IR (v1.01d7): 192 protocol (0 Auto, 1 Off, 2.. v1.01d8: a file of \chips\ir\protocols, 193..196 its NAME
//           (7 characters)), 197 remote (0 Auto, 1 Off, 2.. a file of \chips\ir), 198..201 its SHORT name, 202 key names
//           above the trace, 203 trigger (0 off, 1 address, 2 key), 204 its protocol choice, 205 address, 206 command
//   208..239 future protocols (16 words each), 240..255 reserve; all 0 now
//   240     (v1.01e0) the case of the name keyboard: 0 Abc, 1 ABC, 2 abc
//   241     (v1.01e8) cal_log.txt entries, 242 channels without a clean ADC stage, 244..251 the device name
#define DECODER_SETTINGS_SECTOR   711
#define DEC_SECTOR_MAGIC          0x4445
#define DEC_SECTOR_VERSION        1

#define DS_ENABLED        4
#define DS_PROTO          5
#define DS_START_ON       6
#define DS_START_PROTO    7
#define DS_START_AUTO     8
#define DS_THR_AUTO       9
#define DS_THR_CH1        10
#define DS_THR_CH2        11
#define DS_SWAP           12
#define DS_FMT_ADDR       13
#define DS_FMT_DATA       14
#define DS_FLAGS          15
#define DS_FL_HEX0X       0x0001
#define DS_FL_BTN_ON      0x0002
#define DS_I2C_ADDR10     16
#define DS_I2C_CHIP       17
#define DS_I2C_SHORT      18
#define DS_I2C_TRIG       22
#define DS_I2C_TRIGADR    23
#define DS_UART_BAUD      32
#define DS_UART_7BIT      33
#define DS_UART_PARITY    34
#define DS_UART_STOP2     35
#define DS_UART_INV       36
#define DS_UART_VIEW      37      //v1.01e0: the List: 0 bytes, 1 lines ASCII, 2 lines HEX
#define DS_SPI_MODE       48
#define DS_SPI_LSB        49
#define DS_SPI_16         50
#define DS_SPI_CHIP       51
#define DS_SPI_SHORT      52
#define DS_OW_OVERDRV     64
#define DS_OW_CHIP        65
#define DS_OW_SHORT       66
#define DS_LIN_BAUD       80
#define DS_LIN_VER        81
#define DS_LIN_CHIP       82      //v1.01d2
#define DS_LIN_SHORT      83
#define DS_LIN_MAP        87      //v1.01d7: 1 = DS_LIN_CHIP is 0 Auto, 1 Off, 2.. a file
#define DS_CAN_BAUD       96
#define DS_CAN_DBAUD      97
#define DS_CAN_INV        98
#define DS_CAN_TRIG       99
#define DS_CAN_TRIGLO     100
#define DS_CAN_TRIGHI     101
#define DS_CAN_TRIGEXT    102
#define DS_CAN_CHIP       103
#define DS_CAN_SHORT      104
#define DS_DMX_INV        128
#define DS_DMX_CHIP       129
#define DS_DMX_SHORT      130
#define DS_LIVE           144     //v1.01d1
#define DS_WATCH          145
#define DS_WS_ORDER       176     //v1.01d2
#define DS_IR_PROTO       192     //v1.01d7
#define DS_KB_CASE        240     //v1.01e0
#define DS_CAL_COUNT      241     //v1.01e8: the number of the last entry of \cal_log.txt
#define DS_ADC_DIRTY      242     //v1.01e8: bit 0 CH1, 1 CH2: no clean ADC stage at the last ADC timing calibration
#define DS_DEV_NAME       244     //v1.01e8: 244..251 the device name (16 characters, two a word)
#define DS_IR_PNAME       193     //v1.01d8
#define DS_IR_REM         197
#define DS_IR_RNAME       198
#define DS_IR_NAMES       202
#define DS_IR_TRIG        203
#define DS_IR_TRIGP       204
#define DS_IR_TRIGA       205
#define DS_IR_TRIGC       206

void   scope_dec_settings_load(void);      //at the start, after the scope settings
void   scope_dec_settings_save(void);      //with the scope settings and when the settings page closes
void   scope_dec_sector_fill(uint16 *b);
uint32 scope_dec_sector_take(const uint16 *b);
void   scope_dec_defaults(void);

//v1.01d1: Live / Watch of the List: the scope counts its captures, and does not draw the trace while the List takes them
extern uint8  dec_live;
extern uint8  dec_watch_view;
extern uint8  dec_live_capture;
extern uint32 dec_capture_seq;

//v1.01e1: Settings > Files & USB > IR remotes: Export to \ir_export, Import from \ir_import (msg of 48 characters)
uint32 scope_ir_export(char *msg);
uint32 scope_ir_import(char *msg);
uint32 scope_ir_import_check(void);                    //v1.01e2
//void   scope_msg_box(const char *l1, const char *l2);
void   scope_msg_box_c(const char *l1, const char *l2, uint32 frame, uint32 c2);     //v1.01e3
void   scope_busy_open(const char *title, const char *doing, uint32 frame);          //v1.01e5: a longer action
void   scope_busy_progress(uint32 done, uint32 total);
void   scope_busy_done(const char *result, uint32 color);
void   scope_busy_done_wait(const char *result, uint32 color, uint32 wait);     //v1.01e7
void   scope_busy_close(void);                     //v1.01e6
void   scope_busy_buffer(uint16 *buf);
uint32 scope_busy_is_open(void);

//v1.01e8: the calibrations' service (decoder.c)
const char *scope_device_name(void);
uint32 scope_device_name_edit(void);
uint32 scope_cal_count(void);
uint32 scope_sd_volume_serial(void);     //v1.01f3: the FAT volume serial of the SD card (diagnostics)
uint32 scope_adc_dirty(void);
void   scope_adc_dirty_set(uint32 mask);
void   scope_msg_box3(const char *l1, const char *l2, const char *l3, uint32 frame, uint32 c2);
void   scope_cal_log(const char *what, const char *l1, const char *l2, const char *l3);

uint32 scope_text_keyboard(const char *title, char *text, uint32 max);   //v1.01g2: full screen text keyboard, 1 = Save
extern uint8 scope_kb_allow_empty;   //v1.01h2: set before scope_text_keyboard: OK with an empty text returns 1

#endif /* DECODER_H */
