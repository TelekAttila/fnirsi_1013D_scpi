//----------------------------------------------------------------------------------------------------------------------------------
//v1.01i9: logic analyzer (test page). A Cypress FX2 analyzer (Saleae Logic clones, bare CY7C68013A boards, ...) on the
//scope's USB port in host mode (OTG Y cable with 5 V). The sigrok firmware fx2lafw is loaded from the SD card
//(\logic\fx2lafw-*.fw) into the FX2's RAM, the samples come over bulk IN EP2 into DRAM.
//Phase 1 + 2 of the plan (13. 12. 2026): detection, firmware, capture, speed test, a page to look at the data.
//
//v1.01j1: two files:
//  logic_analyzer.c          program part: buffer, FX2 and firmware, capture, Inputs, record summaries, settings (sector 713)
//  logic_analyzer_display.c  display part: the page, buttons, lists, traces, scroll bar, Decoder window, touch
//The part below "shared" is only for these two files.
//----------------------------------------------------------------------------------------------------------------------------------

#ifndef LOGIC_ANALYZER_H
#define LOGIC_ANALYZER_H

#include "types.h"
#include "usb_host.h"

uint32 la_is_fx2(uint32 vid, uint32 pid);     //1 = a known FX2 analyzer (usb_host.c, enumeration)
void   la_page(void);                         //the full screen page (main menu LA), returns at Close (logic_analyzer_display.c)

//==================================================================================================================================
//v1.01j1: shared between logic_analyzer.c and logic_analyzer_display.c

#define LA_NOINLINE __attribute__((noinline))

//v1.01l1: folders on the SD card (long names, Dusan; before \logic, \logic_log, \logic_rec - moved at the first start)
#define LA_DIR_FW        "\\logic_analyzer"           //fx2lafw-*.fw, analyzers.txt
#define LA_DIR_LOG       "\\logic_analyzer_log"       //logs of the page (logic_log_NNN.txt)
#define LA_DIR_REC       "\\logic_analyzer_rec"       //records (la_NNN.sr)
void la_dirs_move(void);                      //v1.01l1: old folders to the new names

typedef struct
{
  uint16      vid;
  uint16      pid;
  uint8       wide;         //1 = 16 channels possible
  const char *fw;           //file in \logic\ on the SD card
  const char *name;
} LA_FX2;

typedef struct
{
  UH_CAPTURE c;
  uint32     bytes;            //asked for
  uint32     want_bpms;        //bytes per ms the analyzer sends
  uint32     got_bpms;         //bytes per ms measured (first to last packet)
  uint32     percent;          //got / want
  uint32     ok;
} LA_RUN;

//Buffer and record
extern uint8        *la_buf;
extern uint32        la_buf_size;
extern uint32        la_got_bytes;
extern uint32        la_got_wide;
extern uint32        la_got_rate;

//Analyzer
extern const LA_FX2 *la_dev;
extern uint32        la_fw_ok;
extern uint32        la_fw_major;
extern uint32        la_fw_minor;
extern uint32        la_revid;
extern uint32        la_fw_wait;
extern uint32        la_uploads;
extern uint32        la_enum_seen;

//Result line
extern char          la_result[100];
extern uint32        la_result_color;

//Settings (sector 713)
#define LA_RATES        24
#define LA_SIZES        11
extern const uint32  la_rates[LA_RATES];
extern const uint32  la_sizes[LA_SIZES];      //samples
extern uint32        la_rate_i;
extern uint32        la_size_i;
extern uint32        la_wide;

//Decoder assignment (decoding itself comes in j2)
#define LA_PROTOCOLS    9
#define LA_SIGNALS      4                     //most signals of a protocol (SPI)
#define LA_NONE         0xFF
extern uint32        la_proto;                //0 .. LA_PROTOCOLS - 1
extern uint8         la_map[LA_PROTOCOLS][LA_SIGNALS];
const char *la_proto_name(uint32 p);
uint32      la_proto_signals(uint32 p);
const char *la_signal_name(uint32 p, uint32 s);
uint32      la_signal_of_channel(uint32 ch);  //signal index of the chosen protocol on this channel, LA_NONE = none

//v1.01j2: trigger (sector 713 words 50..56)
#define LA_TRIG_OFF      0
#define LA_TRIG_EDGE     1
#define LA_TRIG_PATTERN  2
#define LA_EDGE_RISE     0
#define LA_EDGE_FALL     1
#define LA_EDGE_BOTH     2
#if 0 //v1.01l2: 0, 5, 10, 25, 50, 75, 90, 95 % (Dusan)
#define LA_TRIG_PRES     6
#endif
#define LA_TRIG_PRES     8            //v1.01l2
#if 0 //v1.01k5: + without end (0)
#define LA_TRIG_WAITS    4
#endif
#define LA_TRIG_WAITS    5
#define LA_NO_TRIG       0xFFFFFFFF
extern const uint8   la_trig_pres[LA_TRIG_PRES];
extern const uint8   la_trig_waits[LA_TRIG_WAITS];
extern uint32        la_trig_mode;
extern uint32        la_trig_ch;
extern uint32        la_trig_edge;
extern uint32        la_trig_mask;
extern uint32        la_trig_value;
extern uint32        la_trig_pre_i;
extern uint32        la_trig_wait_i;
extern uint32        la_trig_pos;             //trigger sample in the record, LA_NO_TRIG = none
uint32 la_capture_trig(uint32 rate, uint32 wide, uint32 bytes, LA_RUN *r);

//v1.01j5: value format (0 HEX, 1 0xHEX, 2 DEC, 3 BIN, sector 713 word 65), shown channels (0 all, 1..16, word 66)
extern uint32        la_fmt;
extern uint32        la_show_n;
extern uint32        la_hex0x;                //v1.01j7
extern uint32        la_val_list;
char  *la_cat_val(char *d, uint32 v, uint32 bits);   //with the trigger (off: la_capture)

//v1.01j3: decoding (logic_analyzer.c), sector 713 words 60..64
#define LA_PROTO_I2C     0
#define LA_PROTO_UART    1
#define LA_PROTO_SPI     2
#if 0 //v1.01j6: all nine decoded
#define LA_PROTO_DECODED(p) ((p) <= LA_PROTO_SPI)   //the ones decoded in j3
#endif
#define LA_PROTO_DECODED(p) ((p) < LA_PROTOCOLS)
#define LA_PROTO_1WIRE   3        //v1.01j6
#define LA_PROTO_LIN     4
#define LA_PROTO_CAN     5
#define LA_PROTO_DMX     6
#define LA_PROTO_WS      7
#define LA_PROTO_IR      8

#define LA_EVT_START     1
#define LA_EVT_RESTART   2
#define LA_EVT_STOP      3
#define LA_EVT_ADDR      4        //I2C address byte (v = byte: address << 1 | R/W)
#define LA_EVT_DATA      5        //I2C data byte
#define LA_EVT_UART      6        //sig 0 RX, 1 TX
#define LA_EVT_SPI       7        //v MOSI, v2 MISO
#define LA_EVT_CS_ON     8
#define LA_EVT_CS_OFF    9
#define LA_EVT_ERROR     10       //LA_EVF_SLOW: too few samples per bit
#define LA_EVT_RESET     11       //v1.01j6: 1-Wire reset
#define LA_EVT_PRESENCE  12       //1-Wire presence pulse
#define LA_EVT_BREAK     13       //LIN / DMX break
#define LA_EVT_SYNC      14       //LIN sync byte (v)
#define LA_EVT_PID       15       //LIN protected ID (v = PID, v2 = ID)
#define LA_EVT_CANID     16       //CAN identifier (v = ID low 16 bits, v2 = ID high bits | DLC << 12), flags EXT / RTR
#define LA_EVT_CRC       17       //CAN CRC (v), LA_EVF_CRC when wrong, LA_EVF_NACK without ACK
#define LA_EVT_SLOT      18       //DMX slot (v = value, v2 = slot number, 0 = start code)
#define LA_EVT_LED       19       //WS2812 LED (v = G << 8 | R, v2 = B, sig = LED number low byte)
#define LA_EVT_IR        20       //IR NEC (v = address, v2 = command)
#define LA_EVT_IRREP     21       //IR NEC repeat

#define LA_EVF_NACK      0x01
#define LA_EVF_PARITY    0x02
#define LA_EVF_FRAME     0x04
#define LA_EVF_SHORT     0x08     //SPI word cut by CS
#define LA_EVF_SLOW      0x10
#define LA_EVF_CRC       0x20     //v1.01j6: CAN CRC / LIN checksum / IR check wrong
#define LA_EVF_EXT       0x40     //CAN extended ID
#define LA_EVF_RTR       0x80     //CAN remote frame

typedef struct
{
  uint32 s;                       //first and last sample
  uint32 e;
  uint16 v;
  uint16 v2;
  uint8  type;
  uint8  sig;
  uint8  flags;
  uint8  nu;
} LA_EV;

#define LA_EV_MAX        16384
#define LA_UART_BAUDS    17
extern LA_EV         la_ev[LA_EV_MAX];
extern uint32        la_nev;
extern uint32        la_ev_full;
extern uint32        la_dec_on;
extern uint32        la_uart_baud;            //index, 0 = Auto
extern uint32        la_uart_par;
extern uint32        la_spi_mode;
extern uint32        la_spi_lsb;
extern uint32        la_lin_baud;             //v1.01j6: index into la_lin_bauds
extern uint32        la_can_baud;             //index into la_can_bauds
extern uint32        la_fmt_addr;             //address format (0 HEX, 1 0xHEX, 2 DEC, 3 BIN)
#define LA_LIN_BAUDS     5
#define LA_CAN_BAUDS     6
extern const uint32  la_lin_bauds[LA_LIN_BAUDS];
extern const uint32  la_can_bauds[LA_CAN_BAUDS];
extern uint32        la_uart_used;
extern const uint32  la_uart_bauds[LA_UART_BAUDS];
void   la_decode(void);
uint32 la_ev_find(uint32 i);

//v1.01j4: logic_analyzer_decoders.c: colours as in the scope, I2C chips of \chips\i2c (read here, not from decoder.c)
uint32      la_proto_color(uint32 p);
void        la_chips_load(void);
const char *la_chip_name(uint32 dev);              //short name of the chip at a 7 bit address, 0 none
const char *la_chip_reg(uint32 dev, uint32 reg);   //register name, 0 none
uint32      la_chip_reg_write(uint32 dev, uint32 reg, const char *name);   //v1.01j6: name 0 = delete
extern uint32 la_chip_choice;                     //v1.01j8: 0 Auto, 1 Off, 2.. a chip
uint32      la_chip_count(void);
const char *la_chip_short_of(uint32 i);
void        la_names_load(uint32 force);          //v1.01j7: names of LIN / CAN IDs, 1-Wire / SPI commands, IR keys
const char *la_name_of(uint32 code, uint32 addr);
uint32      la_name_write(uint32 code, uint32 addr, const char *name);   //Edit name: LIN / CAN ID, IR key (0 = delete)

//v1.01j4: records on the SD card (.sr as sigrok / PulseView)
uint32 la_sr_save(char *name_out);                 //1 = saved, the file name in name_out (\logic_rec\la_NNN.sr)
uint32 la_sr_load(const char *name);               //1 = loaded (name in \logic_rec)
uint32 la_sr_list(char names[][16], uint32 max);   //the .sr files of \logic_rec, newest first
uint32 la_sr_list_dir(const char *folder, const char *ext, char names[][16], uint32 max);   //v1.01j6

//Inputs view
extern uint32        la_inp_ok;
extern uint32        la_inp_n;
extern uint32        la_inp_wide;
extern uint32        la_inp_level;
extern uint32        la_inp_edges[16];
extern uint32        la_inp_stop;             //1 = stopped after an error (the display part leaves the view)

//Record summaries for fast drawing: OR / AND per 256 and per 65536 samples, changes per column of the scroll box
#if 0 //v1.01l2: the scroll box narrower (T button)
#define LA_BAR_IN       723
#endif
#if 0 //v1.01l3: - T + wider
#define LA_BAR_IN       691          //v1.01l2: LA_BAR_W - 3 (logic_analyzer_display.c)
#endif
#define LA_BAR_IN       677          //v1.01l3: LA_BAR_W - 3 (logic_analyzer_display.c)
extern uint8         la_overview[LA_BAR_IN];

//Text helpers
uint32 la_len(const char *s);
char  *la_cat(char *d, const char *s);
char  *la_catu(char *d, uint32 v);
char  *la_cathex(char *d, uint32 v, uint32 digits);
char  *la_cat1(char *d, uint32 v10);
char  *la_cat_time(char *d, float sec);
char  *la_cat_rate(char *d, uint32 rate);
char  *la_cat_count(char *d, uint32 n);
void   la_set_result(const char *text, uint32 color);

//Program part
void   la_buf_setup(void);
void   la_settings_load(void);
void   la_settings_save(void);
uint32 la_device_poll(void);                  //1 = the state changed (redraw)
uint32 la_upload_fw(void);
uint32 la_capture(uint32 rate, uint32 wide, uint32 bytes, LA_RUN *r);
void   la_inputs_capture(void);
void   la_d0_stats(void);                     //v1.01l6: only asks for the D0 line, la_post_capture makes it in its pass
void   la_post_capture(void);                 //summaries and scroll box overview of the record
extern uint32        la_t_rotate;             //v1.01l6: ms of the last ring turn (la_capture_trig), for the times line
uint32 la_samples(void);
uint32 la_channels(void);
uint32 la_sample(uint32 i);
void   la_range(uint32 s, uint32 e, uint32 *or_v, uint32 *and_v);
#if 0 //v1.01l8: the whole DRAM is cached (mmu_setup)
void   la_summ_range(uint32 *start, uint32 *end);    //v1.01l7: summaries for the D-cache
void   la_buf_cache_range(uint32 *start, uint32 *end);     //v1.01l7: the sample buffer for the D-cache
#endif
void   la_page_start(void);                   //host on, log target, settings
void   la_page_end(void);

//v1.01k5: channel colours, names and hidden channels; two sets (0: 8 channel analyzer as the Saleae clone 0925:3881,
//1: 16 channel analyzer as the bare FX2 board 04B4:8613), sector 713 words 71..231
#define LA_COLORS        11
#define LA_COL_BLACK     10
#define LA_CHN_LEN       8                    //characters of a channel name
extern const uint32  la_palette[LA_COLORS];   //trace colours (black drawn dark grey)
extern const char   *const la_color_names[LA_COLORS];
extern uint8         la_ch_col[2][16];
extern uint8         la_ch_hide[2][16];
extern char          la_ch_uname[2][16][LA_CHN_LEN + 1];
extern uint32        la_set_last;             //set of the last connected analyzer
uint32 la_fx2_count(void);                    //v1.01k7: supported analyzers (File window)
const LA_FX2 *la_fx2_get(uint32 i);
uint32 la_fx2_is_user(const LA_FX2 *d);       //v1.01l0: 1 = from \logic\analyzers.txt
void   la_analyzers_load(void);               //v1.01l0: read \logic\analyzers.txt (made when missing)
extern uint32        la_autosave;             //v1.01l0: 1 = every record saved as .sr (More)
extern uint32        la_cap_to_trig;          //v1.01l2: 1 = after each capture the view is centred on the trigger (zoom kept)
uint32 la_set_now(void);                      //set in use: of the connected analyzer, else the last one
uint32 la_chc(uint32 ch);                     //trace colour of a channel
uint32 la_ch_black(uint32 ch);                //1 = black (label dark on a light box)
const char *la_ch_user(uint32 ch);            //user name of a channel, "" none

//v1.01k5: Capture / Stop, Delay (trigger off), wait without end, Repeat
#define LA_DELAYS        8
extern const uint8   la_delays[LA_DELAYS];    //seconds
extern uint32        la_delay_i;
extern uint32        la_repeat;               //1 = Repeat (trigger on): wait for the next trigger after each record
extern uint32        la_stop_req;             //1 = a touch stopped the capture
extern uint32        la_trig_count;           //triggers since Capture (Repeat)
extern uint8        *la_buf_base;             //start of the buffer (la_buf moves during Repeat)
extern uint8        *la_cap_dst;              //where la_capture_trig puts the record (0 = la_buf)
extern uint32        la_cap_dst_size;
extern uint32        la_cap_restarts;         //restarts after an FX2 overflow while waiting for the trigger
extern uint32        la_tr_bytes;             //last la_capture_trig: bytes of the record (in la_cap_dst)
extern uint32        la_tr_pos;               //and the trigger sample, LA_NO_TRIG = none
void   la_stop_arm(void);                     //before a capture: no stop yet, touch idle level
uint32 la_stop_check(uint32 nodata);          //1 = stop (a touch); reads the touch panel only when it cannot lose data

//Display part (called from the program part)
void   la_busy(const char *text);
void   la_progress(uint32 ms, uint32 total_ms, uint32 mode, uint32 fast);   //v1.01k7: the Stop button: 0 capture, 1 waiting
                                                                           //for the trigger, 2 after it, 3 stopping

#endif /* LOGIC_ANALYZER_H */
