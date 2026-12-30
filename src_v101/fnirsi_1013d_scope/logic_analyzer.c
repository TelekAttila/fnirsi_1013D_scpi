//----------------------------------------------------------------------------------------------------------------------------------
//v1.01i9: logic analyzer test page (main menu LA). See logic_analyzer.h.
//v1.01j1: this file is the program part (FX2, firmware, capture, Inputs, summaries, settings); the screen and the touch
//are in logic_analyzer_display.c. The i9 / j0 code of the whole page is kept at the end of this file under #if 0.
//
//fx2lafw (libsigrok src/hardware/fx2lafw, src/ezusb.c, sigrok-firmware-fx2lafw):
//  firmware: a raw binary image, written to the FX2 RAM from address 0 in 4 KB blocks with vendor request 0xA0
//            (wValue = address), the CPU held in reset by 0xA0 to 0xE600 (1 = reset, 0 = run). The FX2 then leaves the
//            bus and comes back with the same VID:PID (enumerated again by usb_host.c). 0xA0 is answered by the FX2 core,
//            also when fx2lafw hangs.
//  0xB0 IN  2 bytes: firmware version (major, minor), 0xB2 IN 1 byte: REVID (1 = FX2LP)
//  0xB1 OUT 3 bytes: start (flags, delay high, delay low); flags bit 5 = 16 bit samples, bit 6 = 48 MHz clock (else 30)
//           delay = clock / samplerate - 1 (at most 6 * 256). No stop command: a capture ends when the FX2 buffer is full
//           (nobody reads), a new start waits for that (j0: la_wait_stopped).
//  samples on bulk IN EP2 (0x82), 1 byte (D0..D7 = PB0..PB7) or 2 bytes little endian (+ D8..D15 = PD0..PD7).
//  8 channels up to 24 MS/s, 16 channels up to 12 MS/s.
//----------------------------------------------------------------------------------------------------------------------------------

#include "types.h"
#include "logic_analyzer.h"
#include "usb_host.h"
#include "usb_interface.h"
#include "generator.h"        //glog_* (the log, v1.01j0: \logic_log\)
#include "timer.h"
#include "ff.h"
#include "sd_card_interface.h"
#include "variables.h"
#include "fnirsi_1013d_scope.h"
#include "scope_functions.h"     //v1.01k3: scope_fast_write
#include "touchpanel.h"          //v1.01k5: Stop by a touch during a capture

//----------------------------------------------------------------------------------------------------------------------------------
//Buffer: the DRAM after the variables (BSS_END) up to LA_BUF_END, not in the BSS (nothing cleared at the start)

#define LA_BUF_END       0x81B00000     //below the display / touch configuration (0x81BFFC00) and the stacks (0x81FB0000)
#define LA_BUF_MAX       (16 * 1024 * 1024)

uint8  *la_buf      = 0;
uint32  la_buf_size = 0;

void la_buf_setup(void)
{
  uint32 start = (((uint32)&BSS_END) + 0xFFFF) & ~0xFFFF;
  uint32 size  = (start < LA_BUF_END) ? (LA_BUF_END - start) : 0;

  if(size > LA_BUF_MAX)
    size = LA_BUF_MAX;

  la_buf      = (uint8 *)start;
  la_buf_size = size & ~0xFFFF;
  la_buf_base = la_buf;     //v1.01k5
}

#if 0 //v1.01l8: the whole DRAM is cached (mmu_setup)
//v1.01l7: the range of the sample buffer (as la_buf_setup) for the D-cache, known before la_buf_setup runs
void la_buf_cache_range(uint32 *start, uint32 *end)
{
  uint32 s = (((uint32)&BSS_END) + 0xFFFF) & ~0xFFFF;
  uint32 size = (s < LA_BUF_END) ? (LA_BUF_END - s) : 0;

  if(size > LA_BUF_MAX)
    size = LA_BUF_MAX;

  *start = s;
  *end   = s + (size & ~0xFFFF);
}
#endif

//----------------------------------------------------------------------------------------------------------------------------------
//Known FX2 analyzers (the table of libsigrok fx2lafw/api.c)

static const LA_FX2 la_fx2_list[] =
{
  { 0x0925, 0x3881, 0, "fx2lafw-saleae-logic.fw",            "Saleae Logic (clone)" },
  { 0x04B4, 0x8613, 1, "fx2lafw-cypress-fx2.fw",             "Cypress FX2 board"    },
  { 0x1D50, 0x608C, 0, "fx2lafw-sigrok-fx2-8ch.fw",          "sigrok FX2 8ch"       },
  { 0x1D50, 0x608D, 1, "fx2lafw-sigrok-fx2-16ch.fw",         "sigrok FX2 16ch"      },
  { 0x08A9, 0x0014, 0, "fx2lafw-cwav-usbeeax.fw",            "CWAV USBee AX"        },
  { 0x08A9, 0x0015, 1, "fx2lafw-cwav-usbeedx.fw",            "CWAV USBee DX"        },
  { 0x08A9, 0x0009, 0, "fx2lafw-cwav-usbeesx.fw",            "CWAV USBee SX"        },
  { 0x08A9, 0x0005, 0, "fx2lafw-cwav-usbeezx.fw",            "CWAV USBee ZX"        },
  { 0x16D0, 0x0498, 1, "fx2lafw-braintechnology-usb-lps.fw", "Braintechnology USB-LPS" },
  { 0x1D50, 0x608F, 0, "fx2lafw-usb-c-grok.fw",              "sigrok usb-c-grok"    },     //v1.01l0 (newer sigrok-firmware-fx2lafw than 0.1.7)
};

#define LA_FX2_N   (sizeof(la_fx2_list) / sizeof(la_fx2_list[0]))

//v1.01l0: own analyzers from \logic\analyzers.txt (lines "VID:PID, 8|16, file.fw, name"), after the built in ones
#define LA_USER_MAX     16
#define LA_USER_FW      40
#define LA_USER_NAME    32

static LA_FX2 la_fx2_user[LA_USER_MAX];
static char   la_user_fw[LA_USER_MAX][LA_USER_FW];
static char   la_user_name[LA_USER_MAX][LA_USER_NAME];
static uint32 la_fx2_nuser = 0;

#if 0 //v1.01l0: + the analyzers of \logic\analyzers.txt
static const LA_FX2 *la_fx2_find(uint32 vid, uint32 pid)
{
  uint32 i;

  for(i = 0; i < LA_FX2_N; i++)
  {
    if((la_fx2_list[i].vid == vid) && (la_fx2_list[i].pid == pid))
      return(&la_fx2_list[i]);
  }

  return(0);
}

//v1.01k7: the table for the File window (supported analyzers)
uint32 la_fx2_count(void)
{
  return(LA_FX2_N);
}

const LA_FX2 *la_fx2_get(uint32 i)
{
  return((i < LA_FX2_N) ? &la_fx2_list[i] : 0);
}
#endif

//v1.01k7 / l0: the table for the More window (built in, then \logic\analyzers.txt)
uint32 la_fx2_count(void)
{
  return(LA_FX2_N + la_fx2_nuser);
}

const LA_FX2 *la_fx2_get(uint32 i)
{
  if(i < LA_FX2_N)
    return(&la_fx2_list[i]);

  i -= LA_FX2_N;

  return((i < la_fx2_nuser) ? &la_fx2_user[i] : 0);
}

uint32 la_fx2_is_user(const LA_FX2 *d)
{
  return((d >= &la_fx2_user[0]) && (d < &la_fx2_user[LA_USER_MAX]));
}

static const LA_FX2 *la_fx2_find(uint32 vid, uint32 pid)
{
  uint32 i;
  const LA_FX2 *d;

  for(i = 0; i < la_fx2_count(); i++)
  {
    d = la_fx2_get(i);

    if((d->vid == vid) && (d->pid == pid))
      return(d);
  }

  return(0);
}

//v1.01l0: read \logic\analyzers.txt; when it is missing, make it with the format and an example (commented out)
static const char la_user_help[] =
  "# Own logic analyzers for the FNIRSI 1013D (scope v1.01l0 and newer), read when the LA page opens.\r\n"
  "# Only Cypress FX2 analyzers with the sigrok firmware fx2lafw (the .fw file must be in this folder too).\r\n"
  "# One line per analyzer:  VID:PID, 8 or 16 channels, firmware file, name\r\n"
  "# Lines starting with # are comments. At most 16 analyzers. Example:\r\n"
  "# 1234:5678, 8, fx2lafw-saleae-logic.fw, My Saleae clone\r\n";

static uint32 la_hexval(const char **s, uint32 *ok)
{
  uint32 v = 0, n = 0;
  char   c;

  while((**s == ' ') || (**s == '\t'))
    (*s)++;

  while(1)
  {
    c = **s;

    if((c >= '0') && (c <= '9'))      v = (v << 4) | (c - '0');
    else if((c >= 'a') && (c <= 'f')) v = (v << 4) | (c - 'a' + 10);
    else if((c >= 'A') && (c <= 'F')) v = (v << 4) | (c - 'A' + 10);
    else break;

    (*s)++;
    n++;
  }

  *ok = (n > 0) && (n <= 4);

  return(v);
}

//A field up to the next comma (or the end of the line) without the spaces around it
static const char *la_field(const char *s, char *d, uint32 max)
{
  uint32 n = 0;

  while((*s == ' ') || (*s == '\t'))
    s++;

  while(*s && (*s != ',') && (*s != '\r') && (*s != '\n'))
  {
    if(n < (max - 1))
      d[n++] = *s;

    s++;
  }

  while(n && ((d[n - 1] == ' ') || (d[n - 1] == '\t')))
    n--;

  d[n] = 0;

  return((*s == ',') ? (s + 1) : s);
}

void la_analyzers_load(void)
{
  static char buf[4096];
  FIL    f;
  UINT   n = 0;
  const char *s, *e;
  char   ch[8];
  uint32 vid, pid, ok, ok2;
  LA_FX2 *d;

  la_fx2_nuser = 0;

  if(f_open(&f, LA_DIR_FW "\\analyzers.txt", FA_READ) != FR_OK)
  {
    f_mkdir(LA_DIR_FW);

    if(f_open(&f, LA_DIR_FW "\\analyzers.txt", FA_CREATE_NEW | FA_WRITE) == FR_OK)
    {
      f_write(&f, la_user_help, sizeof(la_user_help) - 1, &n);
      f_close(&f);
    }

    return;
  }

  f_read(&f, buf, sizeof(buf) - 1, &n);
  f_close(&f);
  buf[n] = 0;

  for(s = buf; *s && (la_fx2_nuser < LA_USER_MAX); s = e)
  {
    //The end of this line
    for(e = s; *e && (*e != '\n'); e++)
      ;

    if(*e)
      e++;

    while((*s == ' ') || (*s == '\t'))
      s++;

    if((*s == '#') || (*s == ';') || (*s == '\r') || (*s == '\n') || !*s)
      continue;

    vid = la_hexval(&s, &ok);

    if(!ok || (*s != ':'))
      continue;

    s++;
    pid = la_hexval(&s, &ok2);

    while((*s == ' ') || (*s == '\t'))
      s++;

    if(!ok2 || (*s != ','))
      continue;

    d = &la_fx2_user[la_fx2_nuser];
    s = la_field(s + 1, ch, sizeof(ch));
    s = la_field(s, la_user_fw[la_fx2_nuser], LA_USER_FW);
    la_field(s, la_user_name[la_fx2_nuser], LA_USER_NAME);

    if(!la_user_fw[la_fx2_nuser][0])
      continue;

    if(!la_user_name[la_fx2_nuser][0])
      la_cat(la_user_name[la_fx2_nuser], "own analyzer");

    d->vid  = vid;
    d->pid  = pid;
    d->wide = ((ch[0] == '1') && (ch[1] == '6')) ? 1 : 0;
    d->fw   = la_user_fw[la_fx2_nuser];
    d->name = la_user_name[la_fx2_nuser];
    la_fx2_nuser++;
  }

  if(la_fx2_nuser)
  {
    glog_begin();
    glog_s(LA_DIR_FW "\\analyzers.txt: ");
    glog_dec(la_fx2_nuser);
    glog_s(" own analyzers");
    glog_end();
  }
}

uint32 la_is_fx2(uint32 vid, uint32 pid)
{
  return(la_fx2_find(vid, pid) != 0);
}

//----------------------------------------------------------------------------------------------------------------------------------
//Settings (sector 713)

//Sample rates fx2lafw can make: 48 MHz / (n + 1) or 30 MHz / (n + 1), n <= 1536
const uint32 la_rates[LA_RATES] =
{
  20000, 25000, 50000, 100000, 125000, 200000, 250000, 400000, 500000, 800000,
  1000000, 1200000, 1500000, 2000000, 2400000, 3000000, 4000000, 4800000, 6000000, 8000000,
  10000000, 12000000, 16000000, 24000000
};

#define LA_RATE_12M     21

//Record lengths in samples: 16k .. 16M
const uint32 la_sizes[LA_SIZES] =
{
  16384, 32768, 65536, 131072, 262144, 524288, 1048576, 2097152, 4194304, 8388608, 16777216
};

uint32 la_rate_i = 19;          //8 MS/s
uint32 la_size_i = 6;           //1M samples
uint32 la_wide   = 0;           //16 channels

#define LA_MAX_SECONDS  30      //a capture is cut to this time (no way to stop it meanwhile)

//Decoder assignment
static const char *const la_proto_names[LA_PROTOCOLS] = { "I2C", "UART", "SPI", "1-Wire", "LIN", "CAN", "DMX", "WS2812", "IR" };
static const uint8 la_proto_nsig[LA_PROTOCOLS]        = { 2, 2, 4, 1, 1, 1, 1, 1, 1 };
static const char *const la_sig_names[LA_PROTOCOLS][LA_SIGNALS] =
{
  { "SDA", "SCL", "", "" },
  { "RX", "TX", "", "" },
  { "CLK", "MOSI", "MISO", "CS" },
  { "DQ", "", "", "" },
  { "LIN", "", "", "" },
  { "RX", "", "", "" },
  { "DMX", "", "", "" },
  { "DIN", "", "", "" },
  { "IR", "", "", "" },
};

uint32 la_proto = 0;
uint8  la_map[LA_PROTOCOLS][LA_SIGNALS];

//v1.01j2: trigger
#if 0 //v1.01l2: 8 steps (Dusan)
const uint8  la_trig_pres[LA_TRIG_PRES]   = { 0, 10, 25, 50, 75, 90 };   //pre-trigger in % of the record
#endif
const uint8  la_trig_pres[LA_TRIG_PRES]   = { 0, 5, 10, 25, 50, 75, 90, 95 };   //v1.01l2: pre-trigger in % of the record
//v1.01l2: index of the old table (k9..l1: 0, 10, 25, 50, 75, 90) in the new one, sector 713 word 55 without bit 15
static const uint8 la_trig_pre_old[6] = { 0, 2, 3, 4, 5, 6 };
#if 0 //v1.01k5: + 0 = without end (until Stop)
const uint8  la_trig_waits[LA_TRIG_WAITS] = { 1, 3, 10, 30 };            //longest wait in seconds
#endif
const uint8  la_trig_waits[LA_TRIG_WAITS] = { 1, 3, 10, 30, 0 };         //longest wait in seconds, 0 = until Stop

//v1.01k5: channel colours (red, blue, orange, brown, green, yellow, purple, pink, grey, white, black drawn dark grey)
const uint32 la_palette[LA_COLORS] =
{
#if 0 //v1.01k6: orange and blue stronger (Dusan)
  0x00FF3030, 0x004090FF, 0x00FF9000, 0x00C06030, 0x0000E000, 0x00FFFF00, 0x00C070FF, 0x00FF70B0, 0x00A8A8A8, 0x00FFFFFF, 0x00686868
#endif
#if 0 //v1.01l3: purple more saturated (Dusan)
  0x00FF3030, 0x002050FF, 0x00FF6A00, 0x00C06030, 0x0000E000, 0x00FFFF00, 0x00C070FF, 0x00FF70B0, 0x00A8A8A8, 0x00FFFFFF, 0x00686868
#endif
  0x00FF3030, 0x002050FF, 0x00FF6A00, 0x00C06030, 0x0000E000, 0x00FFFF00, 0x00A020FF, 0x00FF70B0, 0x00A8A8A8, 0x00FFFFFF, 0x00686868     //v1.01l3
};
const char *const la_color_names[LA_COLORS] =
{
  "Red", "Blue", "Orange", "Brown", "Green", "Yellow", "Purple", "Pink", "Grey", "White", "Black"
};

//Defaults as before k5 (resistor colour code, D0 white instead of black), the same for D8..D15
static const uint8 la_ch_col_def[8] = { 9, 3, 0, 2, 5, 4, 1, 6 };

uint8  la_ch_col[2][16];
uint8  la_ch_hide[2][16];
char   la_ch_uname[2][16][LA_CHN_LEN + 1];
uint32 la_set_last = 0;

//v1.01k5: Delay before a capture without trigger, Repeat, Stop
const uint8 la_delays[LA_DELAYS] = { 0, 1, 2, 3, 5, 10, 20, 30 };
uint32 la_delay_i      = 0;
uint32 la_repeat       = 0;
uint32 la_autosave     = 0;     //v1.01l0
uint32 la_cap_to_trig  = 0;     //v1.01l2: Capture to trigger (sector 713 word 71 bit 3)
uint32 la_stop_req     = 0;
uint32 la_trig_count   = 0;
uint8 *la_buf_base     = 0;
uint8 *la_cap_dst      = 0;
uint32 la_cap_dst_size = 0;
uint32 la_cap_restarts = 0;
uint32 la_trig_mode   = LA_TRIG_OFF;
uint32 la_trig_ch     = 0;
uint32 la_trig_edge   = LA_EDGE_RISE;
uint32 la_trig_mask   = 0;          //pattern: channels that count
uint32 la_trig_value  = 0;          //pattern: their levels
#if 0 //v1.01l2: new table
uint32 la_trig_pre_i  = 1;          //10 %
#endif
uint32 la_trig_pre_i  = 2;          //v1.01l2: 10 %
uint32 la_trig_wait_i = 2;          //10 s
uint32 la_trig_pos    = LA_NO_TRIG; //trigger sample in the record

//v1.01j5: value format of the decoders (0 HEX, 1 0xHEX, 2 DEC, 3 BIN) and the number of shown channels (0 = all)
uint32 la_fmt    = 0;
uint32 la_show_n = 0;
uint32 la_hex0x     = 0;    //v1.01j7: HEX on the traces with 0x (Decoder window), sector 713 word 70
uint32 la_hex0x_addr = 0;   //the same for the address, sector 713 word 70 bit 1
uint32 la_val_list  = 0;    //v1.01j7: 1 while the List is drawn / saved (HEX with 0x as the scope's List)

//A value in the format: bits = 7 (I2C address), 8, 16
LA_NOINLINE char *la_cat_val(char *d, uint32 v, uint32 bits)
{
  static const char hx[] = "0123456789ABCDEF";
  int32 i;

  //v1.01j7: as the scope: HEX, DEC, BIN; HEX in the List always with 0x, on the traces with 0x when la_hex0x
  if((la_fmt == 0) && (la_val_list || la_hex0x))
  {
    *d++ = '0';
    *d++ = 'x';
  }

  switch(la_fmt)
  {
    case 2:
      return(la_catu(d, v));

    case 3:
      for(i = (int32)bits - 1; i >= 0; i--)
        *d++ = ((v >> i) & 1) ? '1' : '0';

      *d = 0;
      return(d);

    case 1:
      *d++ = '0';
      *d++ = 'x';
      //fall through

    default:
      for(i = (int32)(((bits + 3) / 4) - 1); i >= 0; i--)
        *d++ = hx[(v >> (4 * i)) & 15];

      *d = 0;
      return(d);
  }
}

const char *la_proto_name(uint32 p)
{
  return((p < LA_PROTOCOLS) ? la_proto_names[p] : "");
}

uint32 la_proto_signals(uint32 p)
{
  return((p < LA_PROTOCOLS) ? la_proto_nsig[p] : 0);
}

const char *la_signal_name(uint32 p, uint32 s)
{
  return(((p < LA_PROTOCOLS) && (s < LA_SIGNALS)) ? la_sig_names[p][s] : "");
}

uint32 la_signal_of_channel(uint32 ch)
{
  uint32 s;

  for(s = 0; s < la_proto_signals(la_proto); s++)
  {
    if(la_map[la_proto][s] == ch)
      return(s);
  }

  return(LA_NONE);
}

//Sector 713: 0 magic 'LA', 1 checksum (sum of the words 2..255), 2 version 1, 3 rate, 4 length, 5 16 ch, 6 protocol,
//8 .. 8 + LA_PROTOCOLS * LA_SIGNALS - 1 channels of the signals (0xFF none), the rest 0
#define LA_SETTINGS_SECTOR   713
#define LA_SETTINGS_MAGIC    0x4C41

static uint16 la_sector[256] __attribute__((aligned(4)));

//v1.01l0: the sector as last read / written: written again only when it changed (EXIT took long, Dusan)
static uint16 la_sector_old[256] __attribute__((aligned(4)));
static uint32 la_sector_old_ok = 0;
uint32 la_settings_written = 0;     //1 = the last la_settings_save wrote the sector


static uint16 la_sector_sum(void)
{
  uint32 i, sum = 0;

  for(i = 2; i < 256; i++)
    sum += la_sector[i];

  return(sum & 0xFFFF);
}

static void la_settings_defaults(void)
{
  uint32 p, s;

  la_rate_i = 19;
  la_size_i = 6;
  la_wide   = 0;
  la_proto  = 0;

  //v1.01j2
  la_trig_mode   = LA_TRIG_OFF;
  la_trig_ch     = 0;
  la_trig_edge   = LA_EDGE_RISE;
  la_trig_mask   = 0;
  la_trig_value  = 0;
#if 0 //v1.01l2: new table
  la_trig_pre_i  = 1;
#endif
  la_trig_pre_i  = 2;       //v1.01l2: 10 %
  la_trig_wait_i = 2;

  //v1.01j3
  la_dec_on    = 1;
  la_uart_baud = 0;
  la_uart_par  = 0;
  la_spi_mode  = 0;
  la_spi_lsb   = 0;

  //Default: the signals of each protocol on D0, D1, ...
  for(p = 0; p < LA_PROTOCOLS; p++)
    for(s = 0; s < LA_SIGNALS; s++)
      la_map[p][s] = (s < la_proto_nsig[p]) ? s : LA_NONE;

  //v1.01k5: channel colours as before, no names, nothing hidden; Delay 0, Repeat off
  for(p = 0; p < 2; p++)
  {
    for(s = 0; s < 16; s++)
    {
      la_ch_col[p][s]      = la_ch_col_def[s & 7];
      la_ch_hide[p][s]     = 0;
      la_ch_uname[p][s][0] = 0;
    }
  }

  la_set_last = 0;
  la_delay_i  = 0;
  la_repeat   = 0;
  la_autosave = 0;     //v1.01l0
}

void la_settings_load(void)
{
  uint32 p, s, v;

  la_settings_defaults();

  la_sector_old_ok = 0;     //v1.01l0

  if((sd_card_read(LA_SETTINGS_SECTOR, 1, (uint8 *)la_sector) != SD_OK) || (la_sector[0] != LA_SETTINGS_MAGIC) ||
     (la_sector[1] != la_sector_sum()) || (la_sector[2] != 1))
    return;

  //v1.01l0: what is on the card (la_settings_save writes only a change)
  {
    uint32 i;

    for(i = 0; i < 256; i++)
      la_sector_old[i] = la_sector[i];

    la_sector_old_ok = 1;
  }

  if(la_sector[3] < LA_RATES) la_rate_i = la_sector[3];
  if(la_sector[4] < LA_SIZES) la_size_i = la_sector[4];
  la_wide = la_sector[5] ? 1 : 0;
  if(la_sector[6] < LA_PROTOCOLS) la_proto = la_sector[6];

  for(p = 0; p < LA_PROTOCOLS; p++)
  {
    for(s = 0; s < LA_SIGNALS; s++)
    {
      v = la_sector[8 + (p * LA_SIGNALS) + s];
      la_map[p][s] = ((v < 16) && (s < la_proto_nsig[p])) ? v : LA_NONE;
    }
  }

  //v1.01j2: trigger, words 50..56 (0 in sectors of j1 = off)
  if(la_sector[50] <= LA_TRIG_PATTERN) la_trig_mode = la_sector[50];
  if(la_sector[51] < 16) la_trig_ch = la_sector[51];
  if(la_sector[52] <= LA_EDGE_BOTH) la_trig_edge = la_sector[52];
  la_trig_mask  = la_sector[53];
  la_trig_value = la_sector[54] & la_trig_mask;
#if 0 //v1.01l2: bit 15 = index of the new table, else of the old one (6 steps)
  if(la_sector[55] < LA_TRIG_PRES) la_trig_pre_i = la_sector[55];
#endif
  if(la_sector[55] & 0x8000)
  {
    if((la_sector[55] & 0xFF) < LA_TRIG_PRES) la_trig_pre_i = la_sector[55] & 0xFF;     //v1.01l2
  }
  else if(la_sector[55] < 6)
    la_trig_pre_i = la_trig_pre_old[la_sector[55]];     //v1.01l2: settings of l1 and older
  if((la_sector[56] < LA_TRIG_WAITS) && la_sector[50]) la_trig_wait_i = la_sector[56];

  //v1.01j3: decoding, words 60..64 (word 64 bit 15 = written by j3, else the defaults)
  //v1.01j5: value format (word 65, bit 15 = written by j5), shown channels (66, 0 = all)
  if(la_sector[65] & 0x8000)
    la_fmt = la_sector[65] & 3;

  if(la_sector[66] <= 16)
    la_show_n = la_sector[66];

  //v1.01j6: LIN baud, CAN bit rate, address format (words 67..69, bit 15 = written)
  if((la_sector[67] & 0x8000) && ((la_sector[67] & 0xFF) < LA_LIN_BAUDS)) la_lin_baud = la_sector[67] & 0xFF;
  if((la_sector[68] & 0x8000) && ((la_sector[68] & 0xFF) < LA_CAN_BAUDS)) la_can_baud = la_sector[68] & 0xFF;
  if(la_sector[69] & 0x8000) la_fmt_addr = la_sector[69] & 3;

  //v1.01j7: 0xHEX (1) is HEX with the 0x option now
  if(la_sector[70] & 0x8000)
  {
    la_hex0x = la_sector[70] & 1;
    //bit 2: bit 1 is the 0x of the address; older settings: the same as the data
    la_hex0x_addr = (la_sector[70] & 4) ? ((la_sector[70] >> 1) & 1) : la_hex0x;
  }
  if(la_fmt == 1)      { la_fmt = 0;      la_hex0x = 1; }
  if(la_fmt_addr == 1) { la_fmt_addr = 0; la_hex0x_addr = 1; }

  //v1.01k5: Delay, Repeat, last set (word 71), channel colours / hidden (72..103), names (104..231)
  if(la_sector[71] & 0x8000)
  {
    uint32 set, ch, k, w;

    la_set_last = la_sector[71] & 1;
    la_repeat   = (la_sector[71] >> 1) & 1;
    la_autosave = (la_sector[71] >> 2) & 1;     //v1.01l0
    la_cap_to_trig = (la_sector[71] >> 3) & 1;  //v1.01l2
    la_delay_i  = ((la_sector[71] >> 4) & 0x0F) % LA_DELAYS;

    for(set = 0; set < 2; set++)
    {
      for(ch = 0; ch < 16; ch++)
      {
        w = la_sector[72 + (set * 16) + ch];

        if((w & 0x8000) && ((w & 0x0F) < LA_COLORS))
        {
          la_ch_col[set][ch]  = w & 0x0F;
          la_ch_hide[set][ch] = (w >> 4) & 1;
        }

        for(k = 0; k < (LA_CHN_LEN / 2); k++)
        {
          w = la_sector[104 + (set * 64) + (ch * 4) + k];
          la_ch_uname[set][ch][2 * k]     = w & 0xFF;
          la_ch_uname[set][ch][2 * k + 1] = w >> 8;
        }

        la_ch_uname[set][ch][LA_CHN_LEN] = 0;

        //Only printable characters
        for(k = 0; la_ch_uname[set][ch][k]; k++)
        {
          if((la_ch_uname[set][ch][k] < 32) || (la_ch_uname[set][ch][k] > 126))
          {
            la_ch_uname[set][ch][k] = 0;
            break;
          }
        }
      }
    }
  }

  if(la_sector[64] & 0x8000)
  {
    la_dec_on    = la_sector[64] & 1;
    la_uart_baud = (la_sector[60] < LA_UART_BAUDS) ? la_sector[60] : 0;
    la_uart_par  = (la_sector[61] <= 2) ? la_sector[61] : 0;
    la_spi_mode  = la_sector[62] & 3;
    la_spi_lsb   = la_sector[63] & 1;
  }
}

void la_settings_save(void)
{
  uint32 p, s, i;

  for(i = 0; i < 256; i++)
    la_sector[i] = 0;

  la_sector[0] = LA_SETTINGS_MAGIC;
  la_sector[2] = 1;
  la_sector[3] = la_rate_i;
  la_sector[4] = la_size_i;
  la_sector[5] = la_wide;
  la_sector[6] = la_proto;

  for(p = 0; p < LA_PROTOCOLS; p++)
    for(s = 0; s < LA_SIGNALS; s++)
      la_sector[8 + (p * LA_SIGNALS) + s] = la_map[p][s];

  //v1.01j2: trigger
  la_sector[50] = la_trig_mode;
  la_sector[51] = la_trig_ch;
  la_sector[52] = la_trig_edge;
  la_sector[53] = la_trig_mask;
  la_sector[54] = la_trig_value;
#if 0 //v1.01l2: bit 15 = index of the new table
  la_sector[55] = la_trig_pre_i;
#endif
  la_sector[55] = 0x8000 | la_trig_pre_i;     //v1.01l2
  la_sector[56] = la_trig_wait_i;

  //v1.01j3: decoding
  la_sector[60] = la_uart_baud;
  la_sector[61] = la_uart_par;
  la_sector[62] = la_spi_mode;
  la_sector[63] = la_spi_lsb;
  la_sector[67] = 0x8000 | la_lin_baud;     //v1.01j6
  la_sector[68] = 0x8000 | la_can_baud;
  la_sector[69] = 0x8000 | la_fmt_addr;
  la_sector[70] = 0x8000 | 4 | (la_hex0x_addr << 1) | la_hex0x;     //v1.01j7
  la_sector[64] = 0x8000 | la_dec_on;

  //v1.01j5: value format, shown channels
  la_sector[65] = 0x8000 | la_fmt;
  la_sector[66] = la_show_n;

  //v1.01k5: Delay, Repeat, last set, channel colours / hidden, names
#if 0 //v1.01l0: + Auto save (bit 2)
  la_sector[71] = 0x8000 | (la_set_now() & 1) | ((la_repeat & 1) << 1) | ((la_delay_i & 0x0F) << 4);
#endif
#if 0 //v1.01l2: + Capture to trigger (bit 3)
  la_sector[71] = 0x8000 | (la_set_now() & 1) | ((la_repeat & 1) << 1) | ((la_autosave & 1) << 2) | ((la_delay_i & 0x0F) << 4);
#endif
  la_sector[71] = 0x8000 | (la_set_now() & 1) | ((la_repeat & 1) << 1) | ((la_autosave & 1) << 2) | ((la_cap_to_trig & 1) << 3) | ((la_delay_i & 0x0F) << 4);     //v1.01l2

  for(p = 0; p < 2; p++)
  {
    for(s = 0; s < 16; s++)
    {
      la_sector[72 + (p * 16) + s] = 0x8000 | (la_ch_col[p][s] & 0x0F) | ((la_ch_hide[p][s] & 1) << 4);

      for(i = 0; i < (LA_CHN_LEN / 2); i++)
        la_sector[104 + (p * 64) + (s * 4) + i] = (uint8)la_ch_uname[p][s][2 * i] | ((uint8)la_ch_uname[p][s][2 * i + 1] << 8);
    }
  }

  la_sector[1] = la_sector_sum();

#if 0 //v1.01l0: only when it changed
  sd_card_write(LA_SETTINGS_SECTOR, 1, (uint8 *)la_sector);
#endif
  la_settings_written = 0;

  if(la_sector_old_ok)
  {
    for(i = 0; (i < 256) && (la_sector[i] == la_sector_old[i]); i++)
      ;

    if(i == 256)
      return;
  }

  sd_card_write(LA_SETTINGS_SECTOR, 1, (uint8 *)la_sector);
  la_settings_written = 1;

  for(i = 0; i < 256; i++)
    la_sector_old[i] = la_sector[i];

  la_sector_old_ok = 1;
}

//----------------------------------------------------------------------------------------------------------------------------------
//State

const LA_FX2 *la_dev          = 0;  //the analyzer now connected (0 = none)
uint32 la_enum_seen           = 0xFFFFFFFF;
static uint32 la_toggle_enum  = 0xFFFFFFFF;   //enumeration of the last bulk IN set up (data toggle cleared once)
uint32 la_fw_ok               = 0;  //fx2lafw answers
uint32 la_fw_major            = 0;
uint32 la_fw_minor            = 0;
uint32 la_revid               = 0;
uint32 la_uploads             = 0;  //uploads since the analyzer was plugged in (no endless retries)
uint32 la_fw_wait             = 0;  //ms tick of the upload, 0 = not waiting for the new enumeration

uint32 la_got_bytes           = 0;  //data in the buffer
uint32 la_got_wide            = 0;
uint32 la_got_rate            = 0;

char   la_result[100]         = "";
uint32 la_result_color        = 0x00FFFFFF;

//v1.01k5: the colour / name set of the connected analyzer (0 = 8 channels, 1 = 16 channels), else the last one
uint32 la_set_now(void)
{
  if(la_dev)
    la_set_last = la_dev->wide ? 1 : 0;

  return(la_set_last);
}

uint32 la_chc(uint32 ch)
{
  return(la_palette[la_ch_col[la_set_now()][ch & 15] % LA_COLORS]);
}

uint32 la_ch_black(uint32 ch)
{
  return(la_ch_col[la_set_now()][ch & 15] == LA_COL_BLACK);
}

const char *la_ch_user(uint32 ch)
{
  return(la_ch_uname[la_set_now()][ch & 15]);
}

//----------------------------------------------------------------------------------------------------------------------------------
//Small text helpers (no sprintf here)

LA_NOINLINE uint32 la_len(const char *s)
{
  uint32 n = 0;

  while(s && s[n])
    n++;

  return(n);
}

LA_NOINLINE char *la_cat(char *d, const char *s)
{
  while(s && *s)
    *d++ = *s++;

  *d = 0;
  return(d);
}

LA_NOINLINE char *la_catu(char *d, uint32 v)
{
  char   t[12];
  uint32 n = 0;

  do
  {
    t[n++] = '0' + (v % 10);
    v /= 10;
  } while(v);

  while(n)
    *d++ = t[--n];

  *d = 0;
  return(d);
}

LA_NOINLINE char *la_cathex(char *d, uint32 v, uint32 digits)
{
  static const char hex[] = "0123456789ABCDEF";
  int32 i;

  for(i = (int32)digits - 1; i >= 0; i--)
    *d++ = hex[(v >> (4 * i)) & 0x0F];

  *d = 0;
  return(d);
}

//Value with one decimal place: v10 = value * 10
LA_NOINLINE char *la_cat1(char *d, uint32 v10)
{
  d = la_catu(d, v10 / 10);
  *d++ = '.';
  *d++ = '0' + (v10 % 10);
  *d = 0;
  return(d);
}

//A time in seconds as text with a fitting unit and one decimal place
LA_NOINLINE char *la_cat_time(char *d, float sec)
{
  if(sec >= 1.0f)
    return(la_cat(la_cat1(d, (uint32)((sec * 10.0f) + 0.5f)), " s"));

  if(sec >= 0.001f)
    return(la_cat(la_cat1(d, (uint32)((sec * 10000.0f) + 0.5f)), " ms"));

  if(sec >= 0.000001f)
    return(la_cat(la_cat1(d, (uint32)((sec * 10000000.0f) + 0.5f)), " us"));

  return(la_cat(la_cat1(d, (uint32)((sec * 10000000000.0f) + 0.5f)), " ns"));
}

#if 0 //v1.01j2: units as in the scope (1MSa/s, 100KSa/s)
//A sample rate: "24 MS/s", "1.2 MS/s", "800 kS/s"
LA_NOINLINE char *la_cat_rate(char *d, uint32 rate)
{
  if(rate >= 1000000)
  {
    d = la_catu(d, rate / 1000000);

    if(rate % 1000000)
    {
      *d++ = '.';
      *d++ = '0' + ((rate / 100000) % 10);
      *d = 0;
    }

    return(la_cat(d, " MS/s"));
  }

  return(la_cat(la_catu(d, rate / 1000), " kS/s"));
}
#endif
//v1.01j2: a sample rate as in the scope: "24MSa/s", "1.2MSa/s", "800KSa/s"
LA_NOINLINE char *la_cat_rate(char *d, uint32 rate)
{
  if(rate >= 1000000)
  {
    d = la_catu(d, rate / 1000000);

    if(rate % 1000000)
    {
      *d++ = '.';
      *d++ = '0' + ((rate / 100000) % 10);
      *d = 0;
    }

    return(la_cat(d, "MSa/s"));
  }

  return(la_cat(la_catu(d, rate / 1000), "KSa/s"));
}

//A number of samples: "16k", "1M"
LA_NOINLINE char *la_cat_count(char *d, uint32 n)
{
  if(n >= 1048576)
    return(la_cat(la_catu(d, n / 1048576), "M"));

  return(la_cat(la_catu(d, n / 1024), "k"));
}

LA_NOINLINE void la_set_result(const char *text, uint32 color)
{
  uint32 i;

  for(i = 0; text[i] && (i < (sizeof(la_result) - 1)); i++)
    la_result[i] = text[i];

  la_result[i]    = 0;
  la_result_color = color;
}

//----------------------------------------------------------------------------------------------------------------------------------
//Record access

uint32 la_samples(void)
{
  return(la_got_wide ? (la_got_bytes / 2) : la_got_bytes);
}

uint32 la_channels(void)
{
  return(la_got_wide ? 16 : 8);
}

LA_NOINLINE uint32 la_sample(uint32 i)
{
  return(la_got_wide ? ((uint16 *)la_buf)[i] : la_buf[i]);
}

//Summaries: OR and AND of 256 samples (L1) and of 65536 samples (L2)
#define LA_L1_N     (LA_BUF_MAX / 256)
#define LA_L2_N     (LA_BUF_MAX / 65536)

static uint16 la_l1_or[LA_L1_N];
static uint16 la_l1_and[LA_L1_N];
static uint16 la_l2_or[LA_L2_N];
static uint16 la_l2_and[LA_L2_N];

#if 0 //v1.01l8: the whole DRAM is cached (mmu_setup)
//v1.01l7: the address range of the summaries for the D-cache (fnirsi_1013d_scope.c mmu_setup)
void la_summ_range(uint32 *start, uint32 *end)
{
  uint32 a[4] = { (uint32)la_l1_or, (uint32)la_l1_and, (uint32)la_l2_or, (uint32)la_l2_and };
  uint32 b[4] = { sizeof(la_l1_or), sizeof(la_l1_and), sizeof(la_l2_or), sizeof(la_l2_and) };
  uint32 i, s = 0xFFFFFFFF, e = 0;

  for(i = 0; i < 4; i++)
  {
    if(a[i] < s)
      s = a[i];

    if((a[i] + b[i]) > e)
      e = a[i] + b[i];
  }

  *start = s;
  *end   = e;
}
#endif

uint8 la_overview[LA_BAR_IN];

//OR and AND of the samples s .. e - 1 (blocks from the summaries where they fit whole)
LA_NOINLINE void la_range(uint32 s, uint32 e, uint32 *or_v, uint32 *and_v)
{
  uint32 o = 0, a = 0xFFFF, v;

  while(s < e)
  {
    if(!(s & 0xFFFF) && ((s + 65536) <= e))
    {
      o |= la_l2_or[s >> 16];
      a &= la_l2_and[s >> 16];
      s += 65536;
    }
    else if(!(s & 0xFF) && ((s + 256) <= e))
    {
      o |= la_l1_or[s >> 8];
      a &= la_l1_and[s >> 8];
      s += 256;
    }
    else
    {
      v = la_got_wide ? ((uint16 *)la_buf)[s] : la_buf[s];
      o |= v;
      a &= v;
      s++;
    }
  }

  *or_v  = o;
  *and_v = a;
}

//v1.01l6: D0 pulse lengths and the changing channels in the pass of la_post_capture (la_d0_stats only asks for them;
//before: an own pass with la_sample per sample, ~0.5 s at 16 M samples)
static uint32 la_d0_want = 0;
uint32 la_t_rotate = 0;

static uint32 la_d0_edges, la_d0_last, la_d0_hmin, la_d0_hmax, la_d0_lmin, la_d0_lmax;

//An edge of D0 at sample i (prev = the level before it); a whole pulse only between two edges
static void la_d0_edge(uint32 i, uint32 prev)
{
  uint32 run = i - la_d0_last;

  if(la_d0_edges)
  {
    if(prev & 1)
    {
      if(run < la_d0_hmin) la_d0_hmin = run;
      if(run > la_d0_hmax) la_d0_hmax = run;
    }
    else
    {
      if(run < la_d0_lmin) la_d0_lmin = run;
      if(run > la_d0_lmax) la_d0_lmax = run;
    }
  }

  la_d0_edges++;
  la_d0_last = i;
}

//The D0 line of the log as la_d0_stats wrote it; the changing channels = not the same in the whole record (OR xor AND)
static void la_d0_log(uint32 ch_mask)
{
  glog_begin();
  glog_s("D0: ");
  glog_dec(la_d0_edges);
  glog_s(" edges");

  if(la_d0_edges > 2)
  {
    glog_s(", high ");
    glog_dec(la_d0_hmin);
    glog_s("..");
    glog_dec(la_d0_hmax);
    glog_s(", low ");
    glog_dec(la_d0_lmin);
    glog_s("..");
    glog_dec(la_d0_lmax);
    glog_s(" samples");
  }

  glog_s(", changing channels mask ");
  glog_hex(ch_mask, la_got_wide ? 4 : 2);
  glog_s(", first bytes");
  glog_hexbytes(la_buf, (la_got_bytes < 8) ? la_got_bytes : 8);
  glog_end();
}

//After a capture: the summaries and the scroll box overview (changes per column, about log2) in one pass
LA_NOINLINE void la_post_capture(void)
{
  uint32 total = la_samples();
  uint32 nb    = (total + 255) / 256;
  uint32 b, i, s, e, o, a, v, prev, n, c, h;
  static uint32 cnt[LA_BAR_IN];
  uint32 all_or = 0, all_and = 0xFFFF, x;     //v1.01l6: for the D0 line
  uint32 d0 = la_d0_want && (total >= 2);

  la_d0_want  = 0;
  la_d0_edges = 0;
  la_d0_last  = 0;
  la_d0_hmin  = 0xFFFFFFFF;
  la_d0_hmax  = 0;
  la_d0_lmin  = 0xFFFFFFFF;
  la_d0_lmax  = 0;

  for(c = 0; c < LA_BAR_IN; c++)
    cnt[c] = 0;

  for(b = 0; b < LA_L2_N; b++)
  {
    la_l2_or[b]  = 0;
    la_l2_and[b] = 0xFFFF;
  }

  if(!total)
  {
    for(c = 0; c < LA_BAR_IN; c++)
      la_overview[c] = 1;

    return;
  }

  prev = la_sample(0);

  for(b = 0; b < nb; b++)
  {
    s = b * 256;
    e = s + 256;

    if(e > total)
      e = total;

    o = 0;
    a = 0xFFFF;
    n = 0;

#if 0 //v1.01l6: + the D0 edges (a change is rare: the test only when the sample is not the same as before)
    if(la_got_wide)
    {
      const uint16 *p = (const uint16 *)la_buf;

      for(i = s; i < e; i++)
      {
        v = p[i];
        o |= v;
        a &= v;
        n += (v != prev);
        prev = v;
      }
    }
    else
    {
      for(i = s; i < e; i++)
      {
        v = la_buf[i];
        o |= v;
        a &= v;
        n += (v != prev);
        prev = v;
      }
    }
#endif
    if(la_got_wide)
    {
      const uint16 *p = (const uint16 *)la_buf;

      for(i = s; i < e; i++)
      {
        v = p[i];
        o |= v;
        a &= v;
        x = v ^ prev;

        if(x)
        {
          n++;

          if(x & d0)
            la_d0_edge(i, prev);
        }

        prev = v;
      }
    }
    else
    {
      const uint8 *p = la_buf;

      for(i = s; i < e; i++)
      {
        v = p[i];
        o |= v;
        a &= v;
        x = v ^ prev;

        if(x)
        {
          n++;

          if(x & d0)
            la_d0_edge(i, prev);
        }

        prev = v;
      }
    }

    all_or  |= o;     //v1.01l6
    all_and &= a;

    la_l1_or[b]  = o;
    la_l1_and[b] = a;
    la_l2_or[b >> 8]  |= o;
    la_l2_and[b >> 8] &= a;

    //The block's column of the scroll box
    c = (uint32)(((uint64)s * LA_BAR_IN) / total);

    if(c >= LA_BAR_IN)
      c = LA_BAR_IN - 1;

    cnt[c] += n;
  }

  for(c = 0; c < LA_BAR_IN; c++)
  {
    n = cnt[c];
    h = 1;

    while(n && (h < 14))
    {
      n >>= 1;
      h++;
    }

    la_overview[c] = h;
  }

  //v1.01l6: the D0 line (la_d0_stats asked for it)
  if(d0)
    la_d0_log(all_or ^ (all_and & (la_got_wide ? 0xFFFF : 0xFF)));
}

//----------------------------------------------------------------------------------------------------------------------------------
//FX2: firmware

//fx2lafw answers the version request: firmware running
static uint32 la_check_fw(uint32 quiet)
{
  uint8 v[2] = { 0, 0 };
  uint8 r = 0;

  la_fw_ok = 0;

  if(usb_host_ctrl(0xC0, 0xB0, 0, 0, v, 2) != 2)
    return(0);

  la_fw_major = v[0];
  la_fw_minor = v[1];

  if(usb_host_ctrl(0xC0, 0xB2, 0, 0, &r, 1) == 1)
    la_revid = r;

  la_fw_ok = 1;

  if(quiet)
    return(1);

  glog_begin();
  glog_s("fx2lafw OK, version ");
  glog_dec(la_fw_major);
  glog_s(".");
  glog_dec(la_fw_minor);
  glog_s(", REVID ");
  glog_dec(la_revid);
  glog_s((la_revid == 1) ? " (FX2LP)" : " (FX2)");
  glog_end();

  if(la_fw_major != 1)
    glog_line("Note: sigrok expects fx2lafw version 1.x");

  //Bulk IN of the analyzer; the data toggle only after a new configuration (a new enumeration)
  usb_host_bulk_in_open(2, la_toggle_enum != usb_host_enum_count());
  la_toggle_enum = usb_host_enum_count();

  return(1);
}

//Load \logic\<fw> into the FX2 RAM and start it. 1 = sent (the FX2 then comes back as a new device)
uint32 la_upload_fw(void)
{
  FIL    f;
  UINT   n;
  char   path[64], *p;
  uint32 size, off, chunk;
  uint8  b;
  uint8 *fwb;     //v1.01l0

  if(!la_dev)
    return(0);

  p = la_cat(path, LA_DIR_FW "\\");     //v1.01l1
  la_cat(p, la_dev->fw);

  f_mkdir(LA_DIR_FW);     //v1.01l1

  if(f_open(&f, path, FA_READ) != FR_OK)
  {
    glog_begin();
    glog_s("ERROR: firmware file missing: ");
    glog_s(path);
    glog_s(" (copy it from /usr/share/sigrok-firmware/)");
    glog_end();
    la_set_result("Firmware file missing in " LA_DIR_FW "\\ (see the log)", RED_COLOR);
    return(0);
  }

  size = f_size(&f);

  if((size == 0) || (size > 0x10000) || (size > la_buf_size))
  {
    f_close(&f);
    glog_line("ERROR: firmware file size not 1 .. 65536 bytes");
    la_set_result("Firmware file has a wrong size", RED_COLOR);
    return(0);
  }

  //v1.01l0: the firmware at the end of the buffer: the record before it stays (view kept after EXIT / a new upload)
  fwb = la_buf + la_buf_size - 0x10000;

  n = 0;
#if 0 //v1.01l0: at the end of the buffer
  f_read(&f, la_buf, size, &n);
#endif
  f_read(&f, fwb, size, &n);
  f_close(&f);

  if(n != size)
  {
    glog_line("ERROR: firmware file read failed");
    la_set_result("Firmware file read failed", RED_COLOR);
    return(0);
  }

#if 0 //v1.01l0: only when the record reaches the end of the buffer
  //The data in the buffer is gone now
  la_got_bytes = 0;
  la_post_capture();
#endif
  if(la_got_bytes > (la_buf_size - 0x10000))
  {
    la_got_bytes = 0;
    la_post_capture();
  }

  glog_begin();
  glog_s("Upload ");
  glog_s(path);
  glog_s(", ");
  glog_dec(size);
  glog_s(" bytes");
  glog_end();

  //CPU in reset
  b = 1;

  if(usb_host_ctrl(0x40, 0xA0, 0xE600, 0, &b, 1) < 0)
  {
    glog_line("ERROR: FX2 CPU reset failed");
    la_set_result("FX2 CPU reset failed (see the log)", RED_COLOR);
    return(0);
  }

  for(off = 0; off < size; off += chunk)
  {
    chunk = size - off;

    if(chunk > 4096)
      chunk = 4096;

    if(usb_host_ctrl(0x40, 0xA0, off, 0, &fwb[off], chunk) < 0)     //v1.01l0: was la_buf
    {
      glog_line("ERROR: firmware write failed");
      la_set_result("Firmware write failed (see the log)", RED_COLOR);
      return(0);
    }
  }

  //CPU on: fx2lafw leaves the bus and comes back (the answer may get lost when it goes at once)
  b = 0;

  if(usb_host_ctrl(0x40, 0xA0, 0xE600, 0, &b, 1) < 0)
    glog_line("CPU start not acknowledged (normal when the FX2 leaves the bus at once)");

  glog_line("Firmware loaded, waiting for the FX2 to come back");

  la_fw_ok   = 0;
  la_fw_wait = timer0_get_ticks();
  la_set_result("Firmware loaded, waiting for the FX2 ...", YELLOW_COLOR);

  return(1);
}

//New device / firmware state, from the page loop. 1 = changed (redraw)
uint32 la_device_poll(void)
{
  uint32 changed = 0;
  uint32 state   = usb_host_state();
  const LA_FX2 *d = 0;

  //v1.01k5: while no analyzer with firmware is there, the details only into the file (one line on the screen at the end)
#if 0 //v1.01k8: the whole connection in the log window too (Dusan; the log is not shown at the start since k6)
  glog_file_only = !(la_dev && la_fw_ok);
#endif

  if((state == UH_STATE_READY) && (usb_host_device() == UH_DEV_FX2))
    d = la_fx2_find(usb_host_vidpid() >> 16, usb_host_vidpid() & 0xFFFF);

  if(d != la_dev)
  {
    la_dev = d;
    la_fw_ok = 0;
    changed = 1;

    if(!la_dev || !la_dev->wide)
      la_wide = 0;
  }

  //Unplugged: firmware again on the next plug in
  if((state == UH_STATE_WAIT) && !la_fw_wait)
    la_uploads = 0;

  //A new enumeration of an analyzer: firmware there?
  if(la_dev && (usb_host_enum_count() != la_enum_seen))
  {
    la_enum_seen = usb_host_enum_count();
    la_fw_wait   = 0;
    changed      = 1;

    if(!la_check_fw(0))
    {
      if(la_uploads == 0)
      {
        glog_line("FX2 without fx2lafw (the CTRL error above is normal): loading the firmware");
        la_uploads++;
        la_busy("Loading the firmware ...");
        la_upload_fw();
      }
      else
      {
        glog_line("ERROR: no fx2lafw answer after the upload (wrong .fw file?)");
        la_set_result("No fx2lafw answer after the upload (wrong .fw file?)", RED_COLOR);
      }
    }
    else
    {
      la_set_result("Ready: press Capture, Inputs or Speed test", GREEN_COLOR);

      //v1.01k5: one line on the screen: "Connected: 0925:3881 Saleae Logic (clone), high speed, fx2lafw 1.4, FX2LP"
      glog_file_only = 0;
      glog_begin();
      glog_s("Connected: ");
      glog_hex(usb_host_vidpid() >> 16, 4);
      glog_s(":");
      glog_hex(usb_host_vidpid() & 0xFFFF, 4);
      glog_s(" ");
      glog_s(la_dev->name);
      glog_s(usb_host_high_speed() ? ", high speed" : ", FULL SPEED (slow)");
      glog_s(", fx2lafw ");
      glog_dec(la_fw_major);
      glog_s(".");
      glog_dec(la_fw_minor);
      glog_s((la_revid == 1) ? ", FX2LP, " : ", FX2, ");
      glog_dec(la_dev->wide ? 16 : 8);
      glog_s(" ch");
      glog_end();
    }
  }

  //Did not come back
  if(la_fw_wait && ((timer0_get_ticks() - la_fw_wait) > 5000))
  {
    la_fw_wait = 0;
    changed = 1;
    glog_line("ERROR: the FX2 did not come back after the firmware upload (5 s)");
    la_set_result("FX2 did not come back after the upload", RED_COLOR);
  }

  return(changed);
}

//----------------------------------------------------------------------------------------------------------------------------------
//Capture

//Start flags and delay for a sample rate (as libsigrok command_start_acquisition). 0 = not possible
static uint32 la_start_cmd(uint32 rate, uint32 wide, uint8 *cmd)
{
  int32 delay = 0;
  uint8 flags = 0;

  if(wide && (rate > 12000000))
    return(0);

  if((48000000 % rate) == 0)
  {
    flags = 1 << 6;
    delay = (48000000 / rate) - 1;

    if(delay > (6 * 256))
      delay = 0;
  }

  if((delay == 0) && ((30000000 % rate) == 0))
  {
    flags = 0;
    delay = (30000000 / rate) - 1;
  }

  if((delay < 0) || (delay > (6 * 256)))
    return(0);

  if(wide)
    flags |= 1 << 5;

  cmd[0] = flags;
  cmd[1] = (delay >> 8) & 0xFF;
  cmd[2] = delay & 0xFF;

  return(1);
}

//fx2lafw has no stop command: before a new start no requests for the time the old rate needs to fill the FX2 buffers
//(+ ours), 8 KB (j0)
static uint32 la_last_end  = 0;
static uint32 la_last_bpms = 0;

//Where la_capture puts the data and whether it logs (Inputs: end of the buffer, no log line per capture)
static uint8 *la_cap_buf   = 0;
static uint32 la_cap_quiet = 0;
static uint32 la_cap_extra = 0;         //Inputs: 2 ms more pause

static void la_wait_stopped(void)
{
  uint32 wait;

  if(!la_last_bpms)
    return;

  wait = (8192 / la_last_bpms) + 3 + la_cap_extra;

  while((timer0_get_ticks() - la_last_end) < wait)
    ;
}

uint32 la_inp_stop = 0;

//The start command failed: what was going on, does fx2lafw still answer; if not, the firmware again
static void la_start_failed(uint32 rate, uint32 wide, uint32 bytes)
{
  uint32 since = timer0_get_ticks() - la_last_end;

  glog_begin();
  glog_s("ERROR: start command failed, CSR0=");
  glog_hex(usb_host_last_csr0(), 4);
  glog_s((usb_host_last_csr0() & 0x8000) ? " (timeout, FX2 busy)" : "");
  glog_s(", ");
  glog_dec(wide ? 16 : 8);
  glog_s(" ch, ");
  glog_dec(rate / 1000);
  glog_s("KSa/s, ");     //v1.01j2: was " kS/s, "
  glog_dec(bytes);
  glog_s(" B, ");
  glog_dec(la_last_bpms ? since : 0);
  glog_s(" ms after the last capture (");
  glog_dec(la_last_bpms);
  glog_s(" kB/s)");
  glog_s(la_cap_quiet ? ", Inputs" : "");
  glog_end();

  la_inp_stop = 1;

  if(la_check_fw(1))
  {
    glog_line("fx2lafw still answers the version request");
    la_set_result("Start refused by the FX2 (see the log)", RED_COLOR);
    return;
  }

  glog_line("fx2lafw does not answer any more: loading the firmware again");
  la_busy("FX2 hangs: loading the firmware again ...");
  la_uploads = 1;
  la_upload_fw();
}

//v1.01k5: Stop by a touch during a capture. Reading the touch panel over I2C takes ~0.15 ms; meanwhile the few KB of the
//FX2 buffer overflow at high rates. So it is read every 100 ms only when the rate allows it (up to 4 MB/s), when no data
//comes, or when the INT pin of the touch panel (PA1, a cheap GPIO read) changed.
#define LA_STOP_SAFE_BPMS  4000

static uint32 la_stop_t    = 0;
static uint32 la_stop_bpms = 0;
static uint32 la_int_idle  = 0;

//v1.01k6: "no data" only when no packet came for 20 ms. k5 took every empty look into the FIFO (between two packets, all
//the time) as no data: the touch was read over I2C every 100 ms at any rate, from 12 MSa/s the FX2 overflowed after
//~99 ms (Dusan's speed test 18. 12.)
static uint32 la_pkt_t = 0;

static uint32 la_nodata(uint32 n)
{
  uint32 t = timer0_get_ticks();

  if(n)
  {
    la_pkt_t = t;
    return(0);
  }

  return((t - la_pkt_t) > 20);
}

//v1.01k7: the progress in the Stop button every 200 ms (at high rates only the bar, straight on the screen: a few us)
static uint32 la_prog_t = 0;
static uint32 la_cap_t0 = 0;

static void la_prog_tick(uint32 total_ms, uint32 mode, uint32 since)
{
  uint32 t = timer0_get_ticks();

  if((t - la_prog_t) < 200)
    return;

  la_prog_t = t;
  la_progress(t - since, total_ms, mode, la_stop_bpms > LA_STOP_SAFE_BPMS);
}

void la_stop_arm(void)
{
  la_stop_req = 0;
  la_stop_t   = timer0_get_ticks();
  la_pkt_t    = la_stop_t;     //v1.01k6
  la_cap_t0   = la_stop_t;     //v1.01k7
  la_prog_t   = la_stop_t;
  la_int_idle = *PORT_A_DATA_REG & 2;
  havetouch   = 0;
}

uint32 la_stop_check(uint32 nodata)
{
  uint32 t, intc;

  if(la_stop_req)
    return(1);

  intc = ((*PORT_A_DATA_REG & 2) != la_int_idle);
  t    = timer0_get_ticks();

  if((t - la_stop_t) < (intc ? 20 : 100))
    return(0);

  if(!nodata && !intc && (la_stop_bpms > LA_STOP_SAFE_BPMS))
    return(0);

  la_stop_t = t;
  tp_i2c_read_status();

  if(havetouch)
  {
    la_stop_req = 1;

    //v1.01k7: at once a sign that the touch was seen (Dusan: it took a while to stop)
    la_progress(0, 0, 3, 0);
    la_busy("Stopping ...");
  }
  else if(intc)
    la_int_idle = *PORT_A_DATA_REG & 2;     //no touch: this level is the idle one

  return(la_stop_req);
}

//v1.01k5: end of a capture without trigger: the length reached or Stop
static uint32 la_cap_want = 0;

static uint32 la_cap_cb(uint32 pos, uint32 n, uint32 total)
{
  (void)pos;

  if(total >= la_cap_want)
    return(1);

  la_prog_tick(la_stop_bpms ? (la_cap_want / la_stop_bpms) : 0, 0, la_cap_t0);     //v1.01k7

#if 0 //v1.01k6: no data = no packet for 20 ms
  return(la_stop_check(n == 0));
#endif
  return(la_stop_check(la_nodata(n)));
}

//One capture. 1 = started (the result in r)
uint32 la_capture(uint32 rate, uint32 wide, uint32 bytes, LA_RUN *r)
{
  uint8  cmd[3];
  uint32 bps = wide ? 2 : 1;
  uint32 dt, ms;

  r->ok = 0;
  r->got_bpms = 0;
  r->percent = 0;
  r->bytes = bytes & ~511;
  r->want_bpms = (rate / 1000) * bps;
  r->c.bytes = 0;
  r->c.packets = 0;
  r->c.reason = UH_CAP_ERROR;
  r->c.t_first = r->c.t_last = 0;

  if(!la_dev || !la_fw_ok)
    return(0);

  if(!la_start_cmd(rate, wide, cmd))
  {
    glog_line("ERROR: sample rate not possible");
    return(0);
  }

#if 0 //v1.01k5: no cut, Capture is a Stop button now (Inputs keep it: short anyway)
  //Cut to LA_MAX_SECONDS
  if((r->bytes / r->want_bpms) > (LA_MAX_SECONDS * 1000))
    r->bytes = (r->want_bpms * LA_MAX_SECONDS * 1000) & ~511;
#endif
  if(la_cap_quiet && ((r->bytes / r->want_bpms) > (LA_MAX_SECONDS * 1000)))
    r->bytes = (r->want_bpms * LA_MAX_SECONDS * 1000) & ~511;

  ms = r->bytes / r->want_bpms;

  //The last capture must have stopped first
  la_wait_stopped();

  if(!la_cap_buf)
    la_cap_buf = la_buf;

  la_stop_bpms = r->want_bpms;     //v1.01k5

  if(!la_cap_quiet)
    la_stop_arm();

  //First request out, then the start command (no log line in between: the FX2 has only a few KB of buffer)
  usb_host_bulk_in_arm();

  if(usb_host_ctrl_quiet(0x40, 0xB1, 0, 0, cmd, 3) < 0)
  {
    la_start_failed(rate, wide, r->bytes);
    return(0);
  }

#if 0 //v1.01k5: the record into the buffer with a callback (Stop); Inputs as before
  usb_host_bulk_in_capture(la_cap_buf, r->bytes, 1000, 300, &r->c);
#endif
  if(la_cap_quiet || (la_cap_buf != la_buf))
    usb_host_bulk_in_capture(la_cap_buf, r->bytes, 1000, 300, &r->c);
  else
  {
    uint32 ring = r->bytes + 4096;     //a last packet past the end may not wrap onto the start

    if(ring > la_buf_size)
      ring = la_buf_size;

    la_cap_want = r->bytes;
    usb_host_bulk_in_ring(la_buf, ring, 1000, 300, la_cap_cb, &r->c);

    if(r->c.bytes > r->bytes)
      r->c.bytes = r->bytes;

    r->c.bytes &= ~(bps - 1);

    //Stopped: what came is the record
    if(la_stop_req && (r->c.bytes < r->bytes))
      r->c.reason = UH_CAP_STOPPED;
  }

  la_last_end  = timer0_get_ticks();
  la_last_bpms = r->want_bpms;

  if(la_cap_buf == la_buf)
  {
    la_got_bytes = r->c.bytes;
    la_got_wide  = wide;
    la_got_rate  = rate;
    la_trig_pos  = LA_NO_TRIG;     //v1.01j2
  }

  //Speed: the data after the first packet over the time from the first to the last packet
  dt = r->c.t_last - r->c.t_first;

  if((dt >= 20) && (r->c.bytes > 512))
  {
    r->got_bpms = (r->c.bytes - 512) / dt;
    r->percent  = (r->got_bpms * 100) / r->want_bpms;
  }

  r->ok = (r->c.reason == UH_CAP_FULL) && ((dt < 20) || (r->percent >= 97));

  //No log line for the Inputs view
  if(la_cap_quiet)
    return(1);

  glog_begin();
#if 0 //v1.01k5: + STOPPED
  glog_s(r->ok ? "Capture OK " : "Capture LOST ");
#endif
  glog_s(r->ok ? "Capture OK " : (la_stop_req && (r->c.reason == UH_CAP_STOPPED)) ? "Capture STOPPED " : "Capture LOST ");
  glog_dec(rate / 1000);
  glog_s("KSa/s ");     //v1.01j2: was " kS/s "
  glog_dec(wide ? 16 : 8);
  glog_s(" ch: ");
  glog_dec(r->c.bytes);
  glog_s(" / ");
  glog_dec(r->bytes);
  glog_s(" B, ");
  glog_dec(r->c.packets);
  glog_s(" packets, ");
  glog_dec(dt);
  glog_s(" ms (expected ");
  glog_dec(ms);
  glog_s("), ");
  glog_dec(r->got_bpms);
  glog_s(" of ");
  glog_dec(r->want_bpms);
  glog_s(" kB/s = ");
  glog_dec(r->percent);
  glog_s(" %");

  if(r->c.reason == UH_CAP_NODATA)
    glog_s(", ERROR no data");
  else if(la_stop_req && (r->c.reason == UH_CAP_STOPPED))
    glog_s(", stopped by a touch");     //v1.01k5
  else if(r->c.reason == UH_CAP_STOPPED)
    glog_s(", data stopped (FX2 buffer overflow?)");
  else if(r->c.reason == UH_CAP_ERROR)
  {
    glog_s(", ERROR RXCSR=");
    glog_hex(r->c.csr, 4);
  }

  glog_end();

  return(1);
}

//----------------------------------------------------------------------------------------------------------------------------------
//Inputs view: a short capture (1 MS/s, 16 KB) at the end of the buffer, without log lines (one line at the first success
//and at errors); the record of Capture stays. Per channel: the level now and the number of edges.

#define LA_INP_BYTES    16384

uint32 la_inp_ok    = 0;
uint32 la_inp_n     = 0;
uint32 la_inp_wide  = 0;
uint32 la_inp_level = 0;
uint32 la_inp_edges[16];

void la_inputs_capture(void)
{
  LA_RUN  r;
  uint32  bps = la_wide ? 2 : 1;
  uint32  was_ok = la_inp_ok;
  uint8  *b;
  uint32  i, n, v, prev, d, ch;

  la_inp_ok = 0;

  if(!la_dev || !la_fw_ok || (la_buf_size < (2 * LA_INP_BYTES)))
    return;

  b = la_buf + la_buf_size - LA_INP_BYTES;

  la_cap_buf   = b;
  la_cap_quiet = 1;
  la_cap_extra = 2;
  i = la_capture(1000000, la_wide, LA_INP_BYTES, &r);
  la_cap_buf   = la_buf;
  la_cap_quiet = 0;
  la_cap_extra = 0;

  if(!i)
    return;

  if(r.c.bytes < (bps * 2))
  {
    glog_begin();
    glog_s("ERROR: Inputs: no data (");
    glog_dec(r.c.bytes);
    glog_s(" B, reason ");
    glog_dec(r.c.reason);
    glog_s(")");
    glog_end();
    la_inp_stop = 1;
    return;
  }

  n = r.c.bytes / bps;

  for(ch = 0; ch < 16; ch++)
    la_inp_edges[ch] = 0;

  prev = la_wide ? ((uint16 *)b)[0] : b[0];

  for(i = 1; i < n; i++)
  {
    v = la_wide ? ((uint16 *)b)[i] : b[i];
    d = v ^ prev;

    for(ch = 0; d; ch++, d >>= 1)
    {
      if(d & 1)
        la_inp_edges[ch]++;
    }

    prev = v;
  }

  la_inp_level = prev;
  la_inp_n     = n;
  la_inp_wide  = la_wide;
  la_inp_ok    = 1;

  if(!was_ok)
  {
    glog_begin();
    glog_s("Inputs OK, ");
    glog_dec(la_wide ? 16 : 8);
    glog_s(" ch, levels ");
    glog_hex(la_inp_level, la_wide ? 4 : 2);
    glog_end();
  }
}

//v1.01l6: the D0 line is made by la_post_capture in its pass (called after this); here only the request
void la_d0_stats(void)
{
  la_d0_want = 1;
}

#if 0 //v1.01l6: an own pass with la_sample per sample (la_post_capture does it now)
//D0 pulse lengths of the record and the channels that change (a known square wave shows lost data as wrong lengths)
void la_d0_stats(void)
{
  uint32 total = la_samples();
  uint32 i, prev, v, run = 0, edges = 0, ch_mask = 0;
  uint32 hmin = 0xFFFFFFFF, hmax = 0, lmin = 0xFFFFFFFF, lmax = 0;

  if(total < 2)
    return;

  prev = la_sample(0);

  for(i = 1; i < total; i++)
  {
    v = la_sample(i);
    ch_mask |= v ^ prev;

    if((v ^ prev) & 1)
    {
      //A whole pulse only between two edges
      if(edges)
      {
        if(prev & 1)
        {
          if(run < hmin) hmin = run;
          if(run > hmax) hmax = run;
        }
        else
        {
          if(run < lmin) lmin = run;
          if(run > lmax) lmax = run;
        }
      }

      edges++;
      run = 0;
    }

    run++;
    prev = v;
  }

  glog_begin();
  glog_s("D0: ");
  glog_dec(edges);
  glog_s(" edges");

  if(edges > 2)
  {
    glog_s(", high ");
    glog_dec(hmin);
    glog_s("..");
    glog_dec(hmax);
    glog_s(", low ");
    glog_dec(lmin);
    glog_s("..");
    glog_dec(lmax);
    glog_s(" samples");
  }

  glog_s(", changing channels mask ");
  glog_hex(ch_mask, la_got_wide ? 4 : 2);
  glog_s(", first bytes");
  glog_hexbytes(la_buf, (la_got_bytes < 8) ? la_got_bytes : 8);
  glog_end();
}
#endif

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01j2: capture with a trigger. fx2lafw has no trigger: the data goes into the buffer as a ring, every packet is searched
//for the trigger (once the pre-trigger part is there), after it the rest of the record comes, then the ring is turned so
//the record starts at 0. No trigger within the wait time: the last samples are kept (marked as without trigger).

static uint32 tg_bps, tg_pre, tg_post, tg_found, tg_abs, tg_prev, tg_prev_ok, tg_deadline, tg_bit, tg_mask, tg_value, tg_edge;

//Is v (after prev) the trigger
static inline uint32 la_trig_hit(uint32 prev, uint32 v)
{
  if(la_trig_mode == LA_TRIG_EDGE)
  {
    if(!((prev ^ v) & tg_bit))
      return(0);

    if(tg_edge == LA_EDGE_BOTH)
      return(1);

    return((v & tg_bit) ? (tg_edge == LA_EDGE_RISE) : (tg_edge == LA_EDGE_FALL));
  }

  //Pattern: entering it
  return(((v & tg_mask) == tg_value) && ((prev & tg_mask) != tg_value));
}

#if 0 //v1.01k5: trigger also before the pre-trigger part, faster search, Stop (new below)
static uint32 la_trig_cb(uint32 pos, uint32 n, uint32 total)
{
  uint32 i, k, a0, v;

  if(!tg_found)
  {
    if(n)
    {
      k  = n / tg_bps;
      a0 = (total - n) / tg_bps;

      for(i = 0; i < k; i++)
      {
        v = (tg_bps == 2) ? ((uint16 *)&la_buf[pos])[i] : la_buf[pos + i];

        if(tg_prev_ok && ((a0 + i) >= tg_pre) && la_trig_hit(tg_prev, v))
        {
          tg_found = 1;
          tg_abs   = a0 + i;
          break;
        }

        tg_prev    = v;
        tg_prev_ok = 1;
      }
    }

    //Waited long enough
    if(!tg_found)
      return((int32)(timer0_get_ticks() - tg_deadline) >= 0);
  }

  //The rest of the record after the trigger
  return((total / tg_bps) >= (tg_abs + tg_post));
}
#endif

//v1.01k5: the trigger also before the pre-trigger part is in (j2 ignored it then: a trigger soon after Capture was lost,
//Dusan 18. 12.), whole words without a change of the trigger channels skipped at once (high rates), Stop by a touch,
//wait 0 = until Stop. The record is filled up to its length also when the trigger came early (less pre-trigger then).
static uint8 *tg_buf;
static uint32 tg_len, tg_rep_mask, tg_wait_end, tg_need;
static uint32 tg_found_t;     //v1.01k7: time of the trigger (progress)

static uint32 la_trig_cb(uint32 pos, uint32 n, uint32 total)
{
  uint32 i, k, a0, v, e, b, rep;

  if(!tg_found)
  {
    if(n)
    {
      k  = n / tg_bps;
      a0 = (total - n) / tg_bps;
      i  = 0;

      while(i < k)
      {
        //Skip the words where the trigger channels stay as the last sample (only at a word boundary)
        b = i * tg_bps;

        if(tg_prev_ok && !(((uint32)&tg_buf[pos + b]) & 3))
        {
          rep = (tg_bps == 2) ? (tg_prev * 0x00010001) : (tg_prev * 0x01010101);

          while(((b + 4) <= n) && !(((*(const uint32 *)&tg_buf[pos + b]) ^ rep) & tg_rep_mask))
            b += 4;

          i = b / tg_bps;

          if(i >= k)
            break;
        }

        //The samples of one word one by one
        e = i + (4 / tg_bps);

        if(e > k)
          e = k;

        for(; i < e; i++)
        {
          v = (tg_bps == 2) ? ((uint16 *)&tg_buf[pos])[i] : tg_buf[pos + i];

          if(tg_prev_ok && la_trig_hit(tg_prev, v))
          {
            tg_found = 1;
            tg_abs   = a0 + i;
            tg_need  = tg_abs + tg_post;
            tg_found_t = timer0_get_ticks();     //v1.01k7

            if(tg_need < tg_len)
              tg_need = tg_len;

            break;
          }

          tg_prev    = v;
          tg_prev_ok = 1;
        }

        if(tg_found)
          break;
      }
    }

    if(!tg_found)
    {
      la_prog_tick(tg_wait_end ? (tg_deadline - la_cap_t0) : 0, 1, la_cap_t0);     //v1.01k7

#if 0 //v1.01k6: no data = no packet for 20 ms
      if(la_stop_check(n == 0))
        return(1);
#endif
      if(la_stop_check(la_nodata(n)))
        return(1);

      //Waited long enough (0 = until Stop)
      return(tg_wait_end && ((int32)(timer0_get_ticks() - tg_deadline) >= 0));
    }
  }

  //The rest of the record after the trigger (Stop keeps what is there)
  if((total / tg_bps) >= tg_need)
    return(1);

  la_prog_tick(la_stop_bpms ? (((tg_need - tg_abs) * tg_bps) / la_stop_bpms) : 0, 2, tg_found_t);     //v1.01k7

#if 0 //v1.01k6: no data = no packet for 20 ms
  return(n ? 0 : la_stop_check(1));
#endif
  return(la_stop_check(la_nodata(n)));
}


//Turn the ring: the bytes from k on to the start (three reversals, in place)
static void la_reverse(uint8 *b, uint32 n)
{
  uint8 *e = b + n - 1, t;

  while(b < e)
  {
    t = *b;
    *b++ = *e;
    *e-- = t;
  }
}

static void la_rotate(uint8 *b, uint32 n, uint32 k)
{
  if(!k || (k >= n))
    return;

  la_reverse(b, k);
  la_reverse(b + k, n - k);
  la_reverse(b, n);
}

//Capture with the trigger (la_trig_mode off: a normal capture). 1 = started (the result in r, la_trig_pos)
#if 0 //v1.01k5: into la_cap_dst, restart after an overflow, Stop (new below)
uint32 la_capture_trig(uint32 rate, uint32 wide, uint32 bytes, LA_RUN *r)
{
  uint8  cmd[3];
  uint32 len, end, start, total, fill_ms, wait_ms, ring, ring_len;

  if(la_trig_mode == LA_TRIG_OFF)
    return(la_capture(rate, wide, bytes, r));

  r->ok = 0;
  r->got_bpms = 0;
  r->percent = 0;
  r->bytes = bytes & ~511;
  r->want_bpms = (rate / 1000) * (wide ? 2 : 1);
  r->c.bytes = 0;
  r->c.packets = 0;
  r->c.reason = UH_CAP_ERROR;
  r->c.t_first = r->c.t_last = 0;

  //The ring is 4 KB longer than the record: the last packet may go past the end of the record without overwriting its start
  if((r->bytes + 4096) > la_buf_size)
    r->bytes = (la_buf_size - 4096) & ~511;

  ring = r->bytes + 4096;

  if(!la_dev || !la_fw_ok || (r->bytes < 1024))
    return(0);

  if(!la_start_cmd(rate, wide, cmd))
  {
    glog_line("ERROR: sample rate not possible");
    return(0);
  }

  tg_bps     = wide ? 2 : 1;
  len        = r->bytes / tg_bps;
  tg_pre     = (uint32)(((uint64)len * la_trig_pres[la_trig_pre_i]) / 100);
  tg_post    = len - tg_pre;
  tg_found   = 0;
  tg_abs     = 0;
  tg_prev    = 0;
  tg_prev_ok = 0;
  tg_bit     = 1 << la_trig_ch;
  tg_edge    = la_trig_edge;
  tg_mask    = la_trig_mask & (wide ? 0xFFFF : 0xFF);
  tg_value   = la_trig_value & tg_mask;

  if((la_trig_mode == LA_TRIG_PATTERN) && !tg_mask)
  {
    glog_line("ERROR: trigger pattern without channels (all X)");
    la_set_result("Trigger pattern has no channels (all X)", RED_COLOR);
    return(0);
  }

  //The wait starts when the pre-trigger part is in
  fill_ms     = tg_pre / ((rate / 1000) ? (rate / 1000) : 1);
  wait_ms     = la_trig_waits[la_trig_wait_i] * 1000;
  tg_deadline = timer0_get_ticks() + fill_ms + wait_ms;

  la_wait_stopped();

  usb_host_bulk_in_arm();

  if(usb_host_ctrl_quiet(0x40, 0xB1, 0, 0, cmd, 3) < 0)
  {
    la_start_failed(rate, wide, r->bytes);
    return(0);
  }

  usb_host_bulk_in_ring(la_buf, ring, 1000, 300, la_trig_cb, &r->c);

  la_last_end  = timer0_get_ticks();
  la_last_bpms = r->want_bpms;

  //The record: len samples up to end (with the trigger at tg_pre when found); the ring turned so it starts at 0
  total    = r->c.bytes / tg_bps;
  ring_len = ring / tg_bps;
  end      = total;

  if(tg_found && (end > (tg_abs + tg_post)))
    end = tg_abs + tg_post;

  start = (end > len) ? (end - len) : 0;

  if(total > ring_len)
    la_rotate(la_buf, ring, (start % ring_len) * tg_bps);
  else if(start)
    la_rotate(la_buf, ring, start * tg_bps);

  la_got_bytes = (end - start) * tg_bps;
  la_got_wide  = wide;
  la_got_rate  = rate;
  la_trig_pos  = tg_found ? (tg_abs - start) : LA_NO_TRIG;

  r->ok = tg_found && (r->c.reason == UH_CAP_FULL);

  glog_begin();
  glog_s(tg_found ? "Trigger OK " : "NO TRIGGER ");
  glog_dec(rate / 1000);
  glog_s("KSa/s ");
  glog_dec(wide ? 16 : 8);
  glog_s(" ch: ");

  if(tg_found)
  {
    glog_s("at sample ");
    glog_dec(la_trig_pos);
    glog_s(" of ");
  }

  glog_dec(end - start);
  glog_s(" samples, ");
  glog_dec(total);
  glog_s(" received in ");
  glog_dec(r->c.t_last - r->c.t_first);
  glog_s(" ms");

  if(r->c.reason == UH_CAP_NODATA)
    glog_s(", ERROR no data");
  else if(r->c.reason == UH_CAP_STOPPED)
    glog_s(", data stopped (FX2 buffer overflow?)");
  else if(r->c.reason == UH_CAP_ERROR)
  {
    glog_s(", ERROR RXCSR=");
    glog_hex(r->c.csr, 4);
  }

  glog_end();

  return(1);
}
#endif

//v1.01k5: the record into la_cap_dst (Repeat: the other half of the buffer), the result also in la_tr_bytes / la_tr_pos;
//la_buf and la_got_* are set only when la_cap_dst is 0. An FX2 overflow while waiting for the trigger restarts the capture.
uint32 la_tr_bytes = 0;
uint32 la_tr_pos   = LA_NO_TRIG;

uint32 la_capture_trig(uint32 rate, uint32 wide, uint32 bytes, LA_RUN *r)
{
  uint8  cmd[3];
  uint32 end, start, total, fill_ms, wait_ms, ring, ring_len, size;

  la_cap_restarts = 0;
  la_tr_bytes     = 0;
  la_tr_pos       = LA_NO_TRIG;

  if(la_trig_mode == LA_TRIG_OFF)
    return(la_capture(rate, wide, bytes, r));

  tg_buf = la_cap_dst ? la_cap_dst : la_buf;
  size   = la_cap_dst ? la_cap_dst_size : la_buf_size;

  r->ok = 0;
  r->got_bpms = 0;
  r->percent = 0;
  r->bytes = bytes & ~511;
  r->want_bpms = (rate / 1000) * (wide ? 2 : 1);
  r->c.bytes = 0;
  r->c.packets = 0;
  r->c.reason = UH_CAP_ERROR;
  r->c.t_first = r->c.t_last = 0;

  //The ring is 4 KB longer than the record: the last packet may go past the end of the record without overwriting its start
  if((r->bytes + 4096) > size)
    r->bytes = (size - 4096) & ~511;

  ring = r->bytes + 4096;

  if(!la_dev || !la_fw_ok || (r->bytes < 1024))
    return(0);

  if(!la_start_cmd(rate, wide, cmd))
  {
    glog_line("ERROR: sample rate not possible");
    return(0);
  }

  tg_bps      = wide ? 2 : 1;
  tg_len      = r->bytes / tg_bps;
  tg_pre      = (uint32)(((uint64)tg_len * la_trig_pres[la_trig_pre_i]) / 100);
  tg_post     = tg_len - tg_pre;
  tg_bit      = 1 << la_trig_ch;
  tg_edge     = la_trig_edge;
  tg_mask     = la_trig_mask & (wide ? 0xFFFF : 0xFF);
  tg_value    = la_trig_value & tg_mask;
  tg_wait_end = la_trig_waits[la_trig_wait_i] != 0;

  //Trigger channels in every sample of a 32 bit word
  tg_rep_mask = (la_trig_mode == LA_TRIG_EDGE) ? tg_bit : tg_mask;
  tg_rep_mask = wide ? (tg_rep_mask * 0x00010001) : ((tg_rep_mask & 0xFF) * 0x01010101);

  if((la_trig_mode == LA_TRIG_PATTERN) && !tg_mask)
  {
    glog_line("ERROR: trigger pattern without channels (all X)");
    la_set_result("Trigger pattern has no channels (all X)", RED_COLOR);
    return(0);
  }

  //The wait: the time of the pre-trigger part + the wait time
  fill_ms     = tg_pre / ((rate / 1000) ? (rate / 1000) : 1);
  wait_ms     = la_trig_waits[la_trig_wait_i] * 1000;
  tg_deadline = timer0_get_ticks() + fill_ms + wait_ms;

  la_stop_bpms = r->want_bpms;
  la_stop_arm();

  while(1)
  {
    tg_found   = 0;
    tg_abs     = 0;
    tg_prev    = 0;
    tg_prev_ok = 0;
    tg_need    = tg_len;

    la_wait_stopped();

    usb_host_bulk_in_arm();

    if(usb_host_ctrl_quiet(0x40, 0xB1, 0, 0, cmd, 3) < 0)
    {
      la_start_failed(rate, wide, r->bytes);
      return(0);
    }

    usb_host_bulk_in_ring(tg_buf, ring, 1000, 300, la_trig_cb, &r->c);

    la_last_end  = timer0_get_ticks();
    la_last_bpms = r->want_bpms;

    //FX2 overflow while waiting (a touch read or a slow search at a high rate): start again, still waiting
    if(!tg_found && !la_stop_req && (r->c.reason == UH_CAP_STOPPED) && (la_cap_restarts < 100000) &&
       (!tg_wait_end || ((int32)(timer0_get_ticks() - tg_deadline) < 0)))
    {
      if(!la_cap_restarts)
        glog_line("FX2 buffer overflow while waiting for the trigger: capture started again");

      la_cap_restarts++;
      continue;
    }

    break;
  }

  //The record: len samples up to end (with the trigger at tg_pre when found, earlier when it came early); the ring turned
  //so it starts at 0
  total    = r->c.bytes / tg_bps;
  ring_len = ring / tg_bps;
  end      = total;

  if(tg_found && (end > tg_need))
    end = tg_need;

  start = (end > tg_len) ? (end - tg_len) : 0;

  la_t_rotate = timer0_get_ticks();     //v1.01l6: the time of the turn for the times line

  if(total > ring_len)
    la_rotate(tg_buf, ring, (start % ring_len) * tg_bps);
  else if(start)
    la_rotate(tg_buf, ring, start * tg_bps);

  la_t_rotate = timer0_get_ticks() - la_t_rotate;     //v1.01l6

  la_tr_bytes = (end - start) * tg_bps;
  la_tr_pos   = tg_found ? (tg_abs - start) : LA_NO_TRIG;

  if(!la_cap_dst)
  {
    la_got_bytes = la_tr_bytes;
    la_got_wide  = wide;
    la_got_rate  = rate;
    la_trig_pos  = la_tr_pos;
  }

  r->ok = tg_found && (r->c.reason == UH_CAP_FULL) && (end >= tg_need);

  glog_begin();
  glog_s(tg_found ? "Trigger OK " : la_stop_req ? "Trigger STOPPED " : "NO TRIGGER ");
  glog_dec(rate / 1000);
  glog_s("KSa/s ");
  glog_dec(wide ? 16 : 8);
  glog_s(" ch: ");

  if(tg_found)
  {
    glog_s("at sample ");
    glog_dec(la_tr_pos);
    glog_s(" of ");
  }

  glog_dec(end - start);
  glog_s(" samples, ");
  glog_dec(total);
  glog_s(" received in ");
  glog_dec(r->c.t_last - r->c.t_first);
  glog_s(" ms");

  if(la_cap_restarts)
  {
    glog_s(", ");
    glog_dec(la_cap_restarts);
    glog_s(" restarts");
  }

  if(la_stop_req)
    glog_s(", stopped by a touch");
  else if(r->c.reason == UH_CAP_NODATA)
    glog_s(", ERROR no data");
  else if(r->c.reason == UH_CAP_STOPPED)
    glog_s(", data stopped (FX2 buffer overflow?)");
  else if(r->c.reason == UH_CAP_ERROR)
  {
    glog_s(", ERROR RXCSR=");
    glog_hex(r->c.csr, 4);
  }

  glog_end();

  return(1);
}

#if 0 //v1.01j4: moved to logic_analyzer_decoders.c (independent of decoder.c, colours as in the scope, chip names)
//----------------------------------------------------------------------------------------------------------------------------------
//v1.01j3: decoding of the record. decoder.c works on the two analog channels of the scope (16382 samples, the scope's
//sample rates), so the analyzer has its own decoders over the whole record: I2C, UART (RX and TX), SPI (CLK, MOSI, MISO,
//CS). The events (sample from .. to, value) are sorted by time, for the band at the traces and the table.

LA_EV  la_ev[LA_EV_MAX];
uint32 la_nev       = 0;
uint32 la_ev_full   = 0;        //1 = more events than LA_EV_MAX (the rest not decoded)
uint32 la_dec_on    = 1;        //decoding on (sector 713 word 64)
uint32 la_uart_baud = 0;        //index into la_uart_bauds, 0 = Auto
uint32 la_uart_par  = 0;        //0 none, 1 even, 2 odd
uint32 la_spi_mode  = 0;        //0..3 (CPOL, CPHA)
uint32 la_spi_lsb   = 0;        //1 = LSB first
uint32 la_uart_used = 0;        //the baud rate the last UART decode used

const uint32 la_uart_bauds[LA_UART_BAUDS] =
{
  0, 300, 1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200, 230400, 250000, 460800, 500000, 921600, 1000000, 2000000
};

static void la_ev_add(uint32 type, uint32 sig, uint32 s, uint32 e, uint32 v, uint32 v2, uint32 flags)
{
  LA_EV *ev;

  if(la_nev >= LA_EV_MAX)
  {
    la_ev_full = 1;
    return;
  }

  ev = &la_ev[la_nev++];
  ev->s     = s;
  ev->e     = e;
  ev->v     = v;
  ev->v2    = v2;
  ev->type  = type;
  ev->sig   = sig;
  ev->flags = flags;
}

//I2C: START / repeated START / STOP while SCL is high, a bit at each rising SCL, 8 bits + ACK; the first byte after a
//START is the address (7 bit + R/W)
static void la_dec_i2c(uint32 sda_ch, uint32 scl_ch)
{
  uint32 n = la_samples(), i, v, d, c, pd, pc, bits = 0, byte = 0, bstart = 0, inframe = 0, first = 0;

  v  = la_sample(0);
  pd = (v >> sda_ch) & 1;
  pc = (v >> scl_ch) & 1;

  for(i = 1; i < n; i++)
  {
    v = la_sample(i);
    d = (v >> sda_ch) & 1;
    c = (v >> scl_ch) & 1;

    if(pc && c && (d != pd))
    {
      if(!d)
      {
        la_ev_add(inframe ? LA_EVT_RESTART : LA_EVT_START, 0, i, i, 0, 0, 0);
        inframe = 1;
        first   = 1;
        bits    = 0;
        byte    = 0;
      }
      else if(inframe)
      {
        la_ev_add(LA_EVT_STOP, 0, i, i, 0, 0, 0);
        inframe = 0;
      }
    }
    else if(!pc && c && inframe)
    {
      if(bits == 0)
        bstart = i;

      if(bits < 8)
      {
        byte = (byte << 1) | d;
        bits++;
      }
      else
      {
        //9th bit: ACK = 0
        la_ev_add(first ? LA_EVT_ADDR : LA_EVT_DATA, 0, bstart, i, byte, 0, d ? LA_EVF_NACK : 0);
        first = 0;
        bits  = 0;
        byte  = 0;
      }
    }

    pd = d;
    pc = c;
  }
}

//UART baud rate from the record: the shortest pulse between two edges of the line (Auto), the nearest standard rate
static uint32 la_uart_auto(uint32 ch)
{
  uint32 n = la_samples(), i, v, pv, last = 0, run, m = 0xFFFFFFFF, rate = la_got_rate, k, best = 9600;
  uint32 edges = 0;
  float  b, db, bd = 1e30f;

  pv = (la_sample(0) >> ch) & 1;

  for(i = 1; i < n; i++)
  {
    v = (la_sample(i) >> ch) & 1;

    if(v != pv)
    {
      if(edges)
      {
        run = i - last;

        if(run < m)
          m = run;
      }

      edges++;
      last = i;
      pv = v;
    }
  }

  if((edges < 3) || !m || (m == 0xFFFFFFFF))
    return(0);

  b = (float)rate / (float)m;

  for(k = 1; k < LA_UART_BAUDS; k++)
  {
    db = (b > (float)la_uart_bauds[k]) ? (b - (float)la_uart_bauds[k]) : ((float)la_uart_bauds[k] - b);
    db /= (float)la_uart_bauds[k];

    if(db < bd)
    {
      bd = db;
      best = la_uart_bauds[k];
    }
  }

  return(best);
}

//UART on one line (idle high): start bit (falling edge), 8 data bits LSB first sampled in the middle, parity, stop bit
static void la_dec_uart(uint32 ch, uint32 sig, uint32 baud)
{
  uint32 n = la_samples(), i, k, v, pv, byte, bits, fl, par;
  float  spb, t;

  if(!baud)
    return;

  spb = (float)la_got_rate / (float)baud;

  if(spb < 3.0f)
  {
    la_ev_add(LA_EVT_ERROR, sig, 0, 0, 0, 0, LA_EVF_SLOW);
    return;
  }

  bits = 8 + (la_uart_par ? 1 : 0);
  pv = (la_sample(0) >> ch) & 1;

  for(i = 1; i < n; i++)
  {
    v = (la_sample(i) >> ch) & 1;

    //Falling edge: a start bit, still low in its middle
    if(pv && !v)
    {
      t = (float)i + (spb * 0.5f);

      if(((uint32)t >= n) || ((la_sample((uint32)t) >> ch) & 1))
      {
        pv = v;
        continue;
      }

      byte = 0;
      par  = 0;
      fl   = 0;

      for(k = 0; k < bits; k++)
      {
        t += spb;

        if((uint32)t >= n)
          return;

        v = (la_sample((uint32)t) >> ch) & 1;

        if(k < 8)
          byte |= v << k;

        par ^= v;
      }

      if(la_uart_par && (par != (la_uart_par == 2)))
        fl |= LA_EVF_PARITY;

      //Stop bit high
      t += spb;

      if(((uint32)t < n) && !((la_sample((uint32)t) >> ch) & 1))
        fl |= LA_EVF_FRAME;

      la_ev_add(LA_EVT_UART, sig, i, ((uint32)t < n) ? (uint32)t : (n - 1), byte, 0, fl);

      //Go on after the stop bit (middle)
      i  = ((uint32)t < n) ? (uint32)t : n;
      pv = 1;
      continue;
    }

    pv = v;
  }
}

//SPI: a bit at the sampling edge of CLK (mode 0 / 3 rising, 1 / 2 falling), 8 bit words, CS high (when assigned) starts a
//new word; one event per word with MOSI (v) and MISO (v2)
static void la_dec_spi(uint32 clk, uint32 mosi, uint32 miso, uint32 cs)
{
  uint32 n = la_samples(), i, v, c, pc, pcs = 1, cs_lo, bits = 0, wo = 0, wi = 0, wstart = 0;
  uint32 rising = ((la_spi_mode == 0) || (la_spi_mode == 3));

  v  = la_sample(0);
  pc = (v >> clk) & 1;

  if(cs != LA_NONE)
    pcs = (v >> cs) & 1;

  for(i = 1; i < n; i++)
  {
    v = la_sample(i);
    c = (v >> clk) & 1;

    if(cs != LA_NONE)
    {
      cs_lo = !((v >> cs) & 1);

      //CS edges: a new word
      if(cs_lo != !pcs)
      {
        if(bits)
          la_ev_add(LA_EVT_SPI, 0, wstart, i, wo, wi, LA_EVF_SHORT);

        la_ev_add(cs_lo ? LA_EVT_CS_ON : LA_EVT_CS_OFF, 0, i, i, 0, 0, 0);
        bits = 0;
      }

      pcs = !cs_lo;

      if(!cs_lo)
      {
        pc = c;
        continue;
      }
    }

    if((c != pc) && (c == rising))
    {
      uint32 bo = (mosi != LA_NONE) ? ((v >> mosi) & 1) : 0;
      uint32 bi = (miso != LA_NONE) ? ((v >> miso) & 1) : 0;

      if(!bits)
      {
        wstart = i;
        wo = 0;
        wi = 0;
      }

      if(la_spi_lsb)
      {
        wo |= bo << bits;
        wi |= bi << bits;
      }
      else
      {
        wo = (wo << 1) | bo;
        wi = (wi << 1) | bi;
      }

      if(++bits == 8)
      {
        la_ev_add(LA_EVT_SPI, 0, wstart, i, wo, wi, 0);
        bits = 0;
      }
    }

    pc = c;
  }
}

//Decode the record with the chosen protocol (after a capture and when the Decoder window closes)
void la_decode(void)
{
  uint8 *m = la_map[la_proto];

  la_nev       = 0;
  la_ev_full   = 0;
  la_uart_used = 0;

  if(!la_dec_on || !la_got_bytes || (la_samples() < 16))
    return;

  //Signals on channels the record does not have do not count
  #define LA_SIG_OK(x) (((x) != LA_NONE) && ((x) < la_channels()))

  switch(la_proto)
  {
    case LA_PROTO_I2C:
      if(LA_SIG_OK(m[0]) && LA_SIG_OK(m[1]))
        la_dec_i2c(m[0], m[1]);
      break;

    case LA_PROTO_UART:
    {
      uint32 b = la_uart_bauds[la_uart_baud % LA_UART_BAUDS];
      uint32 r = LA_SIG_OK(m[0]), t = LA_SIG_OK(m[1]);

      if(!b)
        b = r ? la_uart_auto(m[0]) : (t ? la_uart_auto(m[1]) : 0);

      la_uart_used = b;

      if(r)
        la_dec_uart(m[0], 0, b);

      if(t)
        la_dec_uart(m[1], 1, b);

      //RX and TX one after the other: sort by the start (insertion, the two lists are sorted each)
      if(r && t && (la_nev > 1))
      {
        uint32 i, j;
        LA_EV  x;

        for(i = 1; i < la_nev; i++)
        {
          x = la_ev[i];

          for(j = i; (j > 0) && (la_ev[j - 1].s > x.s); j--)
            la_ev[j] = la_ev[j - 1];

          la_ev[j] = x;
        }
      }
      break;
    }

    case LA_PROTO_SPI:
      if(LA_SIG_OK(m[0]) && (LA_SIG_OK(m[1]) || LA_SIG_OK(m[2])))
        la_dec_spi(m[0], LA_SIG_OK(m[1]) ? m[1] : LA_NONE, LA_SIG_OK(m[2]) ? m[2] : LA_NONE, LA_SIG_OK(m[3]) ? m[3] : LA_NONE);
      break;
  }

  #undef LA_SIG_OK

  glog_begin();
  glog_s("Decode ");
  glog_s(la_proto_name(la_proto));
  glog_s(": ");
  glog_dec(la_nev);
  glog_s(la_ev_full ? " events (FULL, the rest not decoded)" : " events");

  if(la_proto == LA_PROTO_UART)
  {
    glog_s(", ");
    glog_dec(la_uart_used);
    glog_s(" Bd");
    glog_s(la_uart_baud ? "" : " (auto)");
  }

  glog_end();
}

//First event that ends at or after sample i (binary search on the start, the events are short)
uint32 la_ev_find(uint32 i)
{
  uint32 lo = 0, hi = la_nev, mid;

  while(lo < hi)
  {
    mid = (lo + hi) / 2;

    if(la_ev[mid].e < i)
      lo = mid + 1;
    else
      hi = mid;
  }

  return(lo);
}

#endif

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01j4: records as .sr files (sigrok / PulseView): a zip without compression with "version" (2), "metadata" (rate,
//channels, names), "logic-1-1" (the samples, 1 or 2 bytes each) and "fnirsi" (trigger, cursors, protocol; PulseView does
//not read it). Saved to \logic_rec\la_NNN.sr (NNN = highest + 1). Loading reads only such stored zips (PulseView files
//are usually compressed).

static uint32 la_crc_table[256];

static void la_crc_init(void)
{
  uint32 i, k, c;

  if(la_crc_table[1])
    return;

  for(i = 0; i < 256; i++)
  {
    c = i;

    for(k = 0; k < 8; k++)
      c = (c & 1) ? (0xEDB88320 ^ (c >> 1)) : (c >> 1);

    la_crc_table[i] = c;
  }
}

#if 0 //v1.01k3: la_crc_w (by words) for la_sr_save
static uint32 la_crc(uint32 crc, const uint8 *p, uint32 n)
{
  crc = ~crc;

  while(n--)
    crc = la_crc_table[(crc ^ *p++) & 0xFF] ^ (crc >> 8);

  return(~crc);
}
#endif

static void la_put16(uint8 *p, uint32 v)
{
  p[0] = v & 0xFF;
  p[1] = (v >> 8) & 0xFF;
}

static void la_put32(uint8 *p, uint32 v)
{
  la_put16(p, v & 0xFFFF);
  la_put16(p + 2, v >> 16);
}

static uint32 la_get16(const uint8 *p)
{
  return(p[0] | (p[1] << 8));
}

static uint32 la_get32(const uint8 *p)
{
  return(la_get16(p) | (la_get16(p + 2) << 16));
}

#define LA_ZIP_FILES    4

typedef struct
{
  const char  *name;
  const uint8 *data;
  uint32       size;
  uint32       crc;
  uint32       offset;
} LA_ZIPF;

//Number of the next \logic_rec\la_NNN.sr
static uint32 la_sr_next(void)
{
  DIR     dir;
  FILINFO fno;
  uint32  max = 0, n, k;

  f_mkdir(LA_DIR_REC);     //v1.01l1

  if(f_opendir(&dir, LA_DIR_REC) != FR_OK)
    return(1);

  while((f_readdir(&dir, &fno) == FR_OK) && fno.fname[0])
  {
    if(((fno.fname[0] | 0x20) != 'l') || ((fno.fname[1] | 0x20) != 'a') || (fno.fname[2] != '_'))
      continue;

    for(n = 0, k = 3; (fno.fname[k] >= '0') && (fno.fname[k] <= '9'); k++)
      n = (n * 10) + (fno.fname[k] - '0');

    if(n > max)
      max = n;
  }

  f_closedir(&dir);

  return(max + 1);
}

#if 0 //v1.01k3: aligned samples, one contiguous file, CRC by words (below)
uint32 la_sr_save(char *name_out)
{
  static char meta[1024];
  static char extra[160];
  LA_ZIPF  zf[LA_ZIP_FILES];
  uint8    h[64];
  FIL      f;
  UINT     w;
  char     path[48], *p;
  uint32   i, k, nch, num, off, cd, cdsize, n, done, last_pc = 101;
  uint32   ok = 1;

  if(!la_got_bytes)
  {
    la_set_result("Nothing to save: no record", RED_COLOR);
    return(0);
  }

  la_crc_init();
  nch = la_channels();

  //metadata
  p = la_cat(meta, "[global]\nsigrok version=0.5.2\n\n[device 1]\ncapturefile=logic-1\ntotal probes=");
  p = la_catu(p, nch);
  p = la_cat(p, "\nsamplerate=");
  p = la_catu(p, la_got_rate);
  p = la_cat(p, "\ntotal analog=0\n");

  for(i = 0; i < nch; i++)
  {
    uint32 sgl = la_signal_of_channel(i);

    p = la_cat(p, "probe");
    p = la_catu(p, i + 1);
    p = la_cat(p, "=");

#if 0 //v1.01j5: always D0 .. D15 as sigrok / PulseView name the fx2lafw channels
    if(sgl != LA_NONE)
      p = la_cat(p, la_signal_name(la_proto, sgl));
    else
    {
      *p++ = 'D';
      p = la_catu(p, i);
    }
#endif
    (void)sgl;
    *p++ = 'D';
    p = la_catu(p, i);

    p = la_cat(p, "\n");
  }

  p = la_cat(p, "unitsize=");
  p = la_catu(p, la_got_wide ? 2 : 1);
  la_cat(p, "\n");

  //Our extras
  p = la_cat(extra, "trigger=");
  p = la_catu(p, la_trig_pos);
  p = la_cat(p, "\nprotocol=");
  p = la_catu(p, la_proto);
  la_cat(p, "\n");

  zf[0].name = "version";   zf[0].data = (const uint8 *)"2";  zf[0].size = 1;
  zf[1].name = "metadata";  zf[1].data = (const uint8 *)meta; zf[1].size = la_len(meta);
  zf[2].name = "logic-1-1"; zf[2].data = la_buf;              zf[2].size = la_got_bytes;
  zf[3].name = "fnirsi";    zf[3].data = (const uint8 *)extra; zf[3].size = la_len(extra);

  la_busy("Saving: checksum ...");

  for(i = 0; i < LA_ZIP_FILES; i++)
    zf[i].crc = la_crc(0, zf[i].data, zf[i].size);

  num = la_sr_next();
  p = la_cat(path, LA_DIR_REC "\\la_");     //v1.01l1

  if(num < 100) *p++ = '0';
  if(num < 10)  *p++ = '0';

  p = la_catu(p, num);
  la_cat(p, ".sr");

  if(f_open(&f, path, FA_CREATE_NEW | FA_WRITE) != FR_OK)
  {
    la_set_result("Save failed: cannot create the file", RED_COLOR);
    return(0);
  }

  //Local headers and data
  off = 0;

  for(i = 0; (i < LA_ZIP_FILES) && ok; i++)
  {
    uint32 nl = la_len(zf[i].name);

    zf[i].offset = off;

    for(k = 0; k < 30; k++)
      h[k] = 0;

    la_put32(h, 0x04034B50);
    la_put16(h + 4, 10);             //version needed
    la_put32(h + 14, zf[i].crc);
    la_put32(h + 18, zf[i].size);
    la_put32(h + 22, zf[i].size);
    la_put16(h + 26, nl);

    ok = (f_write(&f, h, 30, &w) == FR_OK) && (w == 30);
    ok = ok && (f_write(&f, zf[i].name, nl, &w) == FR_OK) && (w == nl);

    //The data in 64 KB parts (progress for the samples)
    for(done = 0; ok && (done < zf[i].size); done += n)
    {
      n = zf[i].size - done;

      if(n > 65536)
        n = 65536;

      ok = (f_write(&f, zf[i].data + done, n, &w) == FR_OK) && (w == n);

      if((i == 2) && (((done * 100) / zf[i].size) != last_pc) && !((done / 65536) % 16))
      {
        char t[32];

        last_pc = (done * 100) / zf[i].size;
        la_cat(la_catu(la_cat(t, "Saving "), last_pc), " % ...");
        la_busy(t);
      }
    }

    off += 30 + nl + zf[i].size;
  }

  //Central directory
  cd = off;
  cdsize = 0;

  for(i = 0; (i < LA_ZIP_FILES) && ok; i++)
  {
    uint32 nl = la_len(zf[i].name);

    for(k = 0; k < 46; k++)
      h[k] = 0;

    la_put32(h, 0x02014B50);
    la_put16(h + 4, 20);             //made by
    la_put16(h + 6, 10);             //needed
    la_put32(h + 16, zf[i].crc);
    la_put32(h + 20, zf[i].size);
    la_put32(h + 24, zf[i].size);
    la_put16(h + 28, nl);
    la_put32(h + 42, zf[i].offset);

    ok = (f_write(&f, h, 46, &w) == FR_OK) && (w == 46);
    ok = ok && (f_write(&f, zf[i].name, nl, &w) == FR_OK) && (w == nl);
    cdsize += 46 + nl;
  }

  //End of the central directory
  for(k = 0; k < 22; k++)
    h[k] = 0;

  la_put32(h, 0x06054B50);
  la_put16(h + 8, LA_ZIP_FILES);
  la_put16(h + 10, LA_ZIP_FILES);
  la_put32(h + 12, cdsize);
  la_put32(h + 16, cd);

  ok = ok && (f_write(&f, h, 22, &w) == FR_OK) && (w == 22);

  f_close(&f);

  glog_begin();
  glog_s(ok ? "Saved " : "ERROR: save failed ");
  glog_s(path);
  glog_s(", ");
  glog_dec(la_got_bytes);
  glog_s(" B of samples");
  glog_end();

  if(name_out)
    la_cat(name_out, path + 11);     //the name without the folder

  return(ok);
}
#endif

//v1.01k3: CRC32 of the ZIP members with word reads (the same value as la_crc; without D-cache a read costs ~90 clocks)
static uint32 la_crc_w(const uint8 *p, uint32 n)
{
  uint32 crc = 0xFFFFFFFF, v;

  while(n && ((uint32)p & 3))
  {
    crc = la_crc_table[(crc ^ *p++) & 0xFF] ^ (crc >> 8);
    n--;
  }

  while(n >= 4)
  {
    v    = *(const uint32 *)p;
    crc ^= v;
    crc  = la_crc_table[crc & 0xFF] ^ (crc >> 8);
    crc  = la_crc_table[crc & 0xFF] ^ (crc >> 8);
    crc  = la_crc_table[crc & 0xFF] ^ (crc >> 8);
    crc  = la_crc_table[crc & 0xFF] ^ (crc >> 8);
    p   += 4;
    n   -= 4;
  }

  while(n--)
    crc = la_crc_table[(crc ^ *p++) & 0xFF] ^ (crc >> 8);

  return(~crc);
}

//v1.01k3: progress of the samples part ("Saving N % ...", every 1 MB)
static uint32 la_sr_pc;

static void la_sr_progress(uint32 done, uint32 total)
{
  uint32 pc = (total >> 7) ? (uint32)(((uint64)done * 100) / total) : 100;
  char   t[32];

  if(pc == la_sr_pc)
    return;

  la_sr_pc = pc;
  la_cat(la_catu(la_cat(t, "Saving "), pc), " % ...");
  la_busy(t);
}

//v1.01k3: the same .sr (ZIP, stored members version, metadata, logic-1-1, fnirsi) written in one contiguous piece with
//the sectors straight to the card (scope_fast_write): the local header of logic-1-1 gets an extra field (id 0xD935, as
//zipalign uses, zeros) so that the samples start on a sector boundary and go from la_buf with multi block commands.
//The central directory has no extra fields; ZIP readers (PulseView, unzip) skip the local one.
uint32 la_sr_save(char *name_out)
{
  static char  meta[1024];
  static char  extra[160];
  static uint8 pre[2048 + 1024];      //version, metadata, the header of the samples
  static uint8 post[1024];            //fnirsi, central directory, end record
  LA_ZIPF  zf[LA_ZIP_FILES];
  FIL      f;
  char     path[48], *p;
  uint32   i, nch, num, cd, cdsize, np, nq, pad, path_used = 0;
  uint32   ok = 1;

  if(!la_got_bytes)
  {
    la_set_result("Nothing to save: no record", RED_COLOR);
    return(0);
  }

  la_crc_init();
  nch = la_channels();

  //metadata (as before)
  p = la_cat(meta, "[global]\nsigrok version=0.5.2\n\n[device 1]\ncapturefile=logic-1\ntotal probes=");
  p = la_catu(p, nch);
  p = la_cat(p, "\nsamplerate=");
  p = la_catu(p, la_got_rate);
  p = la_cat(p, "\ntotal analog=0\n");

  for(i = 0; i < nch; i++)
  {
    p = la_cat(p, "probe");
    p = la_catu(p, i + 1);
    p = la_cat(p, "=");
#if 0 //v1.01k5: the user name of the channel when there is one (Inputs), else D0 ..
    *p++ = 'D';
    p = la_catu(p, i);
#endif
    if(la_ch_user(i)[0])
      p = la_cat(p, la_ch_user(i));
    else
    {
      *p++ = 'D';
      p = la_catu(p, i);
    }
    p = la_cat(p, "\n");
  }

  p = la_cat(p, "unitsize=");
  p = la_catu(p, la_got_wide ? 2 : 1);
  la_cat(p, "\n");

  //Our extras
  p = la_cat(extra, "trigger=");
  p = la_catu(p, la_trig_pos);
  p = la_cat(p, "\nprotocol=");
  p = la_catu(p, la_proto);
  la_cat(p, "\n");

  zf[0].name = "version";   zf[0].data = (const uint8 *)"2";  zf[0].size = 1;
  zf[1].name = "metadata";  zf[1].data = (const uint8 *)meta; zf[1].size = la_len(meta);
  zf[2].name = "logic-1-1"; zf[2].data = la_buf;              zf[2].size = la_got_bytes;
  zf[3].name = "fnirsi";    zf[3].data = (const uint8 *)extra; zf[3].size = la_len(extra);

  la_busy("Saving: checksum ...");

  for(i = 0; i < LA_ZIP_FILES; i++)
    zf[i].crc = la_crc_w(zf[i].data, zf[i].size);

  num = la_sr_next();
  p = la_cat(path, LA_DIR_REC "\\la_");     //v1.01l1

  if(num < 100) *p++ = '0';
  if(num < 10)  *p++ = '0';

  p = la_catu(p, num);
  la_cat(p, ".sr");

  if(f_open(&f, path, FA_CREATE_NEW | FA_WRITE) != FR_OK)
  {
    la_set_result("Save failed: cannot create the file", RED_COLOR);
    return(0);
  }

  //pre: local headers and data of version and metadata, the local header of the samples with the alignment field
  np = 0;

  for(i = 0; i < 3; i++)
  {
    uint32 nl = la_len(zf[i].name), k;
    uint8 *h  = &pre[np];

    zf[i].offset = np;

    for(k = 0; k < 30; k++)
      h[k] = 0;

    la_put32(h, 0x04034B50);
    la_put16(h + 4, 10);             //version needed
    la_put32(h + 14, zf[i].crc);
    la_put32(h + 18, zf[i].size);
    la_put32(h + 22, zf[i].size);
    la_put16(h + 26, nl);
    memcpy(h + 30, zf[i].name, nl);
    np += 30 + nl;

    if(i < 2)
    {
      memcpy(&pre[np], zf[i].data, zf[i].size);
      np += zf[i].size;
    }
    else
    {
      //Extra field up to the next sector boundary (at least its 4 byte header)
      pad = (512 - (np & 511)) & 511;

      if(pad < 4)
        pad += 512;

      la_put16(h + 28, pad);
      la_put16(&pre[np], 0xD935);
      la_put16(&pre[np + 2], pad - 4);

      for(k = 4; k < pad; k++)
        pre[np + k] = 0;

      np += pad;
    }
  }

  //post: fnirsi, the central directory, the end record
  zf[3].offset = np + zf[2].size;
  nq = 0;

  {
    uint32 nl = la_len(zf[3].name), k;
    uint8 *h  = post;

    for(k = 0; k < 30; k++)
      h[k] = 0;

    la_put32(h, 0x04034B50);
    la_put16(h + 4, 10);
    la_put32(h + 14, zf[3].crc);
    la_put32(h + 18, zf[3].size);
    la_put32(h + 22, zf[3].size);
    la_put16(h + 26, nl);
    memcpy(h + 30, zf[3].name, nl);
    memcpy(h + 30 + nl, zf[3].data, zf[3].size);
    nq = 30 + nl + zf[3].size;
  }

  cd = zf[3].offset + nq;
  cdsize = 0;

  for(i = 0; i < LA_ZIP_FILES; i++)
  {
    uint32 nl = la_len(zf[i].name), k;
    uint8 *h  = &post[nq];

    for(k = 0; k < 46; k++)
      h[k] = 0;

    la_put32(h, 0x02014B50);
    la_put16(h + 4, 20);             //made by
    la_put16(h + 6, 10);             //needed
    la_put32(h + 16, zf[i].crc);
    la_put32(h + 20, zf[i].size);
    la_put32(h + 24, zf[i].size);
    la_put16(h + 28, nl);
    la_put32(h + 42, zf[i].offset);
    memcpy(h + 46, zf[i].name, nl);
    nq += 46 + nl;
    cdsize += 46 + nl;
  }

  {
    uint8 *h = &post[nq];
    uint32 k;

    for(k = 0; k < 22; k++)
      h[k] = 0;

    la_put32(h, 0x06054B50);
    la_put16(h + 8, LA_ZIP_FILES);
    la_put16(h + 10, LA_ZIP_FILES);
    la_put32(h + 12, cdsize);
    la_put32(h + 16, cd);
    nq += 22;
  }

  {
    SCOPE_FWSEG sg[3] = { { pre, np }, { la_buf, zf[2].size }, { post, nq } };

    la_sr_pc = 101;
    ok = (scope_fast_write(&f, sg, 3, &path_used, la_sr_progress) == FR_OK);
  }

  f_close(&f);

  glog_begin();
  glog_s(ok ? "Saved " : "ERROR: save failed ");
  glog_s(path);
  glog_s(", ");
  glog_dec(la_got_bytes);
  glog_s(" B of samples, write path ");
  glog_dec(path_used);
  glog_end();

  if(name_out)
    la_cat(name_out, path + 11);     //the name without the folder

  return(ok);
}

//The .sr files of \logic_rec, newest (highest number) first
uint32 la_sr_list(char names[][16], uint32 max)
{
  DIR     dir;
  FILINFO fno;
  uint32  n = 0, i, j, len;
  char    t[16];

  if(f_opendir(&dir, LA_DIR_REC) != FR_OK)
    return(0);

  while((n < max) && (f_readdir(&dir, &fno) == FR_OK) && fno.fname[0])
  {
    len = la_len(fno.fname);

    if((fno.fattrib & AM_DIR) || (len < 4) || (len > 15) || (fno.fname[len - 3] != '.') || ((fno.fname[len - 2] | 0x20) != 's') ||
       ((fno.fname[len - 1] | 0x20) != 'r'))
      continue;

    la_cat(names[n++], fno.fname);
  }

  f_closedir(&dir);

  //Sort: names descending (la_NNN: the newest first)
  for(i = 1; i < n; i++)
  {
    la_cat(t, names[i]);

    for(j = i; j > 0; j--)
    {
      uint32 k = 0;

      while(names[j - 1][k] && (names[j - 1][k] == t[k]))
        k++;

      if((uint8)names[j - 1][k] >= (uint8)t[k])
        break;

      la_cat(names[j], names[j - 1]);
    }

    la_cat(names[j], t);
  }

  return(n);
}

//v1.01j6: the files of a folder with an ending (".txt"), names descending (newest first)
uint32 la_sr_list_dir(const char *folder, const char *ext, char names[][16], uint32 max)
{
  DIR     dir;
  FILINFO fno;
  uint32  n = 0, i, j, len, el = la_len(ext), k;
  char    t[16];

  if(f_opendir(&dir, folder) != FR_OK)
    return(0);

  while((n < max) && (f_readdir(&dir, &fno) == FR_OK) && fno.fname[0])
  {
    len = la_len(fno.fname);

    if((fno.fattrib & AM_DIR) || (len <= el) || (len > 15))
      continue;

    for(k = 0; (k < el) && ((fno.fname[len - el + k] | 0x20) == (ext[k] | 0x20)); k++);

    if(k < el)
      continue;

    la_cat(names[n++], fno.fname);
  }

  f_closedir(&dir);

  for(i = 1; i < n; i++)
  {
    la_cat(t, names[i]);

    for(j = i; j > 0; j--)
    {
      k = 0;

      while(names[j - 1][k] && (names[j - 1][k] == t[k]))
        k++;

      if((uint8)names[j - 1][k] >= (uint8)t[k])
        break;

      la_cat(names[j], names[j - 1]);
    }

    la_cat(names[j], t);
  }

  return(n);
}

//A key=value line of the metadata / extras
static uint32 la_meta_num(const char *t, uint32 tlen, const char *key, uint32 *v)
{
  uint32 i, k, n;

  for(i = 0; i < tlen; i++)
  {
    if((i && (t[i - 1] != '\n')))
      continue;

    for(k = 0; key[k] && ((i + k) < tlen) && (t[i + k] == key[k]); k++);

    if(key[k] || ((i + k) >= tlen) || (t[i + k] != '='))
      continue;

    for(n = 0, i += k + 1; (i < tlen) && (t[i] >= '0') && (t[i] <= '9'); i++)
      n = (n * 10) + (t[i] - '0');

    *v = n;
    return(1);
  }

  return(0);
}

uint32 la_sr_load(const char *name)
{
  static char meta[1024];
  static char extra[160];
  uint8   h[30];
  FIL     f;
  UINT    r;
  char    path[48], fname[24];
  uint32  pos = 0, size, nl, method, k, mlen = 0, elen = 0, got = 0, rate = 0, unit = 1, probes = 8, v;

  la_cat(la_cat(path, LA_DIR_REC "\\"), name);     //v1.01l1

  if(f_open(&f, path, FA_READ) != FR_OK)
  {
    la_set_result("Load failed: cannot open the file", RED_COLOR);
    return(0);
  }

  la_busy("Loading ...");

  //The local headers one after the other
  while(1)
  {
    if((f_lseek(&f, pos) != FR_OK) || (f_read(&f, h, 30, &r) != FR_OK) || (r != 30) || (la_get32(h) != 0x04034B50))
      break;

    method = la_get16(h + 8);
    size   = la_get32(h + 18);
    nl     = la_get16(h + 26);
    k      = la_get16(h + 28);

    fname[0] = 0;

    if(nl < sizeof(fname))
    {
      f_read(&f, fname, nl, &r);
      fname[nl] = 0;
    }

    f_lseek(&f, pos + 30 + nl + k);

    if(method == 0)
    {
      if(!la_len(fname))
        ;
      else if((fname[0] == 'm') && (size < sizeof(meta)))
      {
        f_read(&f, meta, size, &r);
        mlen = r;
      }
      else if((fname[0] == 'f') && (size < sizeof(extra)))
      {
        f_read(&f, extra, size, &r);
        elen = r;
      }
      else if((fname[0] == 'l') && (fname[1] == 'o') && (size <= la_buf_size))
      {
        uint32 done, n;

        for(done = 0; done < size; done += n)
        {
          n = size - done;

          if(n > 65536)
            n = 65536;

          if((f_read(&f, la_buf + done, n, &r) != FR_OK) || (r != n))
            break;
        }

        got = done;
      }
    }

    pos += 30 + nl + k + size;
  }

  f_close(&f);

  la_meta_num(meta, mlen, "samplerate", &rate);
  la_meta_num(meta, mlen, "unitsize", &unit);
  la_meta_num(meta, mlen, "total probes", &probes);

  if(!got || !rate || ((unit != 1) && (unit != 2)))
  {
    glog_begin();
    glog_s("ERROR: load ");
    glog_s(path);
    glog_s(": no stored samples / metadata (a compressed file from PulseView?)");
    glog_end();
    la_set_result("Load failed: not a .sr saved by the scope (see the log)", RED_COLOR);
    la_got_bytes = 0;
    la_post_capture();
    return(0);
  }

  la_got_bytes = got & ~(unit - 1);
  la_got_wide  = (unit == 2);
  la_got_rate  = rate;
  la_trig_pos  = LA_NO_TRIG;

  if(la_meta_num(extra, elen, "trigger", &v))
    la_trig_pos = v;

  if(la_meta_num(extra, elen, "protocol", &v) && (v < LA_PROTOCOLS))
    la_proto = v;

  glog_begin();
  glog_s("Loaded ");
  glog_s(path);
  glog_s(": ");
  glog_dec(la_got_bytes / unit);
  glog_s(" samples, ");
  glog_dec(rate / 1000);
  glog_s("KSa/s, ");
  glog_dec(probes);
  glog_s(" ch");
  glog_end();

  return(1);
}

//----------------------------------------------------------------------------------------------------------------------------------
//Page start / end: host mode, log in \logic_log\, settings

static uint32 la_was_host = 0;

//v1.01l1: the old folders (\\logic, \\logic_log, \\logic_rec) to the long names, when the new one is not there yet
static void la_dir_move(const char *old_dir, const char *new_dir)
{
  FILINFO fno;

  if((f_stat(new_dir, &fno) != FR_OK) && (f_stat(old_dir, &fno) == FR_OK) && (fno.fattrib & AM_DIR))
  {
    if(f_rename(old_dir, new_dir) == FR_OK)
    {
      glog_begin();
      glog_s("Folder ");
      glog_s(old_dir);
      glog_s(" renamed to ");
      glog_s(new_dir);
      glog_end();
    }
  }
}

void la_dirs_move(void)
{
  la_dir_move("\\logic", LA_DIR_FW);
  la_dir_move("\\logic_log", LA_DIR_LOG);
  la_dir_move("\\logic_rec", LA_DIR_REC);
}

void la_page_start(void)
{
  la_was_host = usb_host_active();

  la_dirs_move();     //v1.01l1
  la_buf_setup();
  la_settings_load();
  la_chips_load();     //v1.01j4: names of the I2C chips (\chips\i2c)
  la_analyzers_load();     //v1.01l0: \logic\analyzers.txt (before the host enumerates)

  //The log of this page into \logic_log\logic_log_NNN.txt (a new file; usb_host_start starts one too)
  glog_set_target(LA_DIR_LOG, "logic_log_");     //v1.01l1

  if(la_was_host)
    glog_session_start();

#if 0 //v1.01k8: all lines in the window
  glog_file_only = 1;     //v1.01k5: until an analyzer with firmware is there (la_device_poll)
#endif
  glog_file_only = 0;
  la_cap_buf   = la_buf;
  la_cap_quiet = 0;
  la_cap_extra = 0;
  la_last_bpms = 0;
  la_inp_stop  = 0;
  la_inp_ok    = 0;

  //Host mode (when the generator does not have it on already)
  if(!la_was_host)
    usb_host_start(115200, "8N1");

  glog_begin();
  glog_s("Logic analyzer page, buffer ");
  glog_hex((uint32)la_buf, 8);
  glog_s(" ");
  glog_dec(la_buf_size / 1024);
  glog_s(" KB");
  glog_end();

  //The analyzer may be enumerated already: check it again
  la_enum_seen = 0xFFFFFFFF;
  la_dev       = 0;
  la_fw_wait   = 0;

  if(!la_result[0])
    la_set_result("Connect an FX2 analyzer (OTG Y cable with 5 V)", 0x00A0A0A0);
}

void la_page_end(void)
{
#if 0 //v1.01l0: settings only when changed, the log written once less, the times of the steps in the log
  glog_file_only = 0;     //v1.01k5: the generator log as before
  la_settings_save();

  glog_line("Logic analyzer page closed");
  glog_flush();

  //Back to device mode when the page switched the host on
  if(!la_was_host)
    usb_host_stop();
#endif
  uint32 t0 = timer0_get_ticks(), t1, t2;

  glog_file_only = 0;     //v1.01k5: the generator log as before
  la_settings_save();
  t1 = timer0_get_ticks();

  glog_begin();
  glog_s("Logic analyzer page closed, settings ");
  glog_s(la_settings_written ? "written " : "unchanged ");
  glog_dec(t1 - t0);
  glog_s(" ms");
  glog_end();

  //Back to device mode when the page switched the host on (usb_host_stop writes the log itself)
  if(!la_was_host)
    usb_host_stop();
  else
    glog_flush();

  t2 = timer0_get_ticks();

  glog_begin();
  glog_s("EXIT times: settings ");
  glog_dec(t1 - t0);
  glog_s(" ms, USB host stop + log ");
  glog_dec(t2 - t1);
  glog_s(" ms");
  glog_end();

  //The generator log again in \gen_log\ (a new file when the host stays on)
  glog_set_target("\\gen_log", "gen_log_");

  if(la_was_host)
    glog_session_start();

  la_dev       = 0;
  la_fw_ok     = 0;
  la_enum_seen = 0xFFFFFFFF;
}


//==================================================================================================================================
#if 0 //v1.01j1: the i9 / j0 code of the whole page (one file), split into logic_analyzer.c (program) and logic_analyzer_display.c (display)
//----------------------------------------------------------------------------------------------------------------------------------
//v1.01i9: logic analyzer test page (main menu LA). See logic_analyzer.h.
//
//fx2lafw (libsigrok src/hardware/fx2lafw, src/ezusb.c):
//  firmware: a raw binary image, written to the FX2 RAM from address 0 in 4 KB blocks with vendor request 0xA0
//            (wValue = address), the CPU held in reset by 0xA0 to 0xE600 (1 = reset, 0 = run). The FX2 then leaves the
//            bus and comes back with the same VID:PID (enumerated again by usb_host.c).
//  0xB0 IN  2 bytes: firmware version (major, minor), 0xB2 IN 1 byte: REVID (1 = FX2LP)
//  0xB1 OUT 3 bytes: start (flags, delay high, delay low); flags bit 5 = 16 bit samples, bit 6 = 48 MHz clock (else 30)
//           delay = clock / samplerate - 1 (at most 6 * 256)
//  samples on bulk IN EP2 (0x82), 1 byte (D0..D7) or 2 bytes little endian (D0..D15) per sample.
//  8 channels up to 24 MS/s, 16 channels up to 12 MS/s.
//
//The sample buffer is the DRAM after the variables (BSS_END) up to LA_BUF_END: not in the BSS, so nothing is cleared at
//the start and the firmware file does not grow. Nothing else uses this area.
//----------------------------------------------------------------------------------------------------------------------------------

#include "types.h"
#include "logic_analyzer.h"
#include "usb_host.h"
#include "usb_interface.h"
#include "generator.h"        //glog_* (the log of the USB host, \gen_log\)
#include "touchpanel.h"
#include "timer.h"
#include "display_lib.h"
#include "ff.h"
#include "variables.h"
#include "fnirsi_1013d_scope.h"

#define LA_NOINLINE __attribute__((noinline))

//----------------------------------------------------------------------------------------------------------------------------------
//Buffer

#define LA_BUF_END       0x81B00000     //below the display / touch configuration (0x81BFFC00) and the stacks (0x81FB0000)
#define LA_BUF_MAX       (16 * 1024 * 1024)

static uint8  *la_buf      = 0;
static uint32  la_buf_size = 0;

static void la_buf_setup(void)
{
  uint32 start = (((uint32)&BSS_END) + 0xFFFF) & ~0xFFFF;
  uint32 size  = (start < LA_BUF_END) ? (LA_BUF_END - start) : 0;

  if(size > LA_BUF_MAX)
    size = LA_BUF_MAX;

  la_buf      = (uint8 *)start;
  la_buf_size = size & ~0xFFFF;
}

//----------------------------------------------------------------------------------------------------------------------------------
//Known FX2 analyzers (the table of libsigrok fx2lafw/api.c)

typedef struct
{
  uint16      vid;
  uint16      pid;
  uint8       wide;         //1 = 16 channels possible
  const char *fw;           //file in \logic\ on the SD card
  const char *name;
} LA_FX2;

static const LA_FX2 la_fx2_list[] =
{
  { 0x0925, 0x3881, 0, "fx2lafw-saleae-logic.fw",            "Saleae Logic (clone)" },
  { 0x04B4, 0x8613, 1, "fx2lafw-cypress-fx2.fw",             "Cypress FX2 board"    },
  { 0x1D50, 0x608C, 0, "fx2lafw-sigrok-fx2-8ch.fw",          "sigrok FX2 8ch"       },
  { 0x1D50, 0x608D, 1, "fx2lafw-sigrok-fx2-16ch.fw",         "sigrok FX2 16ch"      },
  { 0x08A9, 0x0014, 0, "fx2lafw-cwav-usbeeax.fw",            "CWAV USBee AX"        },
  { 0x08A9, 0x0015, 1, "fx2lafw-cwav-usbeedx.fw",            "CWAV USBee DX"        },
  { 0x08A9, 0x0009, 0, "fx2lafw-cwav-usbeesx.fw",            "CWAV USBee SX"        },
  { 0x08A9, 0x0005, 0, "fx2lafw-cwav-usbeezx.fw",            "CWAV USBee ZX"        },
  { 0x16D0, 0x0498, 1, "fx2lafw-braintechnology-usb-lps.fw", "Braintechnology USB-LPS" },
};

#define LA_FX2_N   (sizeof(la_fx2_list) / sizeof(la_fx2_list[0]))

static const LA_FX2 *la_fx2_find(uint32 vid, uint32 pid)
{
  uint32 i;

  for(i = 0; i < LA_FX2_N; i++)
  {
    if((la_fx2_list[i].vid == vid) && (la_fx2_list[i].pid == pid))
      return(&la_fx2_list[i]);
  }

  return(0);
}

uint32 la_is_fx2(uint32 vid, uint32 pid)
{
  return(la_fx2_find(vid, pid) != 0);
}

//----------------------------------------------------------------------------------------------------------------------------------
//Settings (RAM only in this test version)

static const uint32 la_rates[] =
{
  20000, 25000, 50000, 100000, 200000, 250000, 500000,
  1000000, 2000000, 3000000, 4000000, 6000000, 8000000, 12000000, 16000000, 24000000
};

static const char *const la_rate_names[] =
{
  "20 kS/s", "25 kS/s", "50 kS/s", "100 kS/s", "200 kS/s", "250 kS/s", "500 kS/s",
  "1 MS/s", "2 MS/s", "3 MS/s", "4 MS/s", "6 MS/s", "8 MS/s", "12 MS/s", "16 MS/s", "24 MS/s"
};

#define LA_RATES        (sizeof(la_rates) / sizeof(la_rates[0]))
#define LA_RATE_12M     13

static const uint32 la_sizes[] = { 64 * 1024, 256 * 1024, 1024 * 1024, 4 * 1024 * 1024, 16 * 1024 * 1024 };
static const char *const la_size_names[] = { "64 KB", "256 KB", "1 MB", "4 MB", "16 MB" };

#define LA_SIZES        (sizeof(la_sizes) / sizeof(la_sizes[0]))
#define LA_MAX_SECONDS  30              //a capture is cut to this time (no way to stop it meanwhile)

static uint32 la_rate_i = 12;           //8 MS/s
static uint32 la_size_i = 2;            //1 MB
static uint32 la_wide   = 0;            //16 channels

//----------------------------------------------------------------------------------------------------------------------------------
//State

static const LA_FX2 *la_dev       = 0;  //the analyzer now connected (0 = none)
static uint32 la_enum_seen        = 0xFFFFFFFF;
static uint32 la_toggle_enum      = 0xFFFFFFFF;   //enumeration of the last bulk IN set up (data toggle cleared once)
static uint32 la_fw_ok            = 0;  //fx2lafw answers
static uint32 la_fw_major         = 0;
static uint32 la_fw_minor         = 0;
static uint32 la_revid            = 0;
static uint32 la_uploads          = 0;  //uploads since the analyzer was plugged in (no endless retries)
static uint32 la_fw_wait          = 0;  //ms tick of the upload, 0 = not waiting for the new enumeration

static uint32 la_got_bytes        = 0;  //data in the buffer
static uint32 la_got_wide         = 0;
static uint32 la_got_rate         = 0;

static char   la_result[100]      = "";
static uint32 la_result_color     = WHITE_COLOR;

//----------------------------------------------------------------------------------------------------------------------------------
//Small text helpers (no sprintf here)

LA_NOINLINE static uint32 la_len(const char *s)
{
  uint32 n = 0;

  while(s && s[n])
    n++;

  return(n);
}

LA_NOINLINE static char *la_cat(char *d, const char *s)
{
  while(s && *s)
    *d++ = *s++;

  *d = 0;
  return(d);
}

LA_NOINLINE static char *la_catu(char *d, uint32 v)
{
  char   t[12];
  uint32 n = 0;

  do
  {
    t[n++] = '0' + (v % 10);
    v /= 10;
  } while(v);

  while(n)
    *d++ = t[--n];

  *d = 0;
  return(d);
}

LA_NOINLINE static char *la_cathex(char *d, uint32 v, uint32 digits)
{
  static const char hex[] = "0123456789ABCDEF";
  int32 i;

  for(i = (int32)digits - 1; i >= 0; i--)
    *d++ = hex[(v >> (4 * i)) & 0x0F];

  *d = 0;
  return(d);
}

//Value with one decimal place: v10 = value * 10
LA_NOINLINE static char *la_cat1(char *d, uint32 v10)
{
  d = la_catu(d, v10 / 10);
  *d++ = '.';
  *d++ = '0' + (v10 % 10);
  *d = 0;
  return(d);
}

//A time in seconds as text with a fitting unit and one decimal place
LA_NOINLINE static char *la_cat_time(char *d, float sec)
{
  if(sec >= 1.0f)
    return(la_cat(la_cat1(d, (uint32)((sec * 10.0f) + 0.5f)), " s"));

  if(sec >= 0.001f)
    return(la_cat(la_cat1(d, (uint32)((sec * 10000.0f) + 0.5f)), " ms"));

  if(sec >= 0.000001f)
    return(la_cat(la_cat1(d, (uint32)((sec * 10000000.0f) + 0.5f)), " us"));

  return(la_cat(la_cat1(d, (uint32)((sec * 10000000000.0f) + 0.5f)), " ns"));
}

LA_NOINLINE static void la_set_result(const char *text, uint32 color)
{
  uint32 i;

  for(i = 0; text[i] && (i < (sizeof(la_result) - 1)); i++)
    la_result[i] = text[i];

  la_result[i]    = 0;
  la_result_color = color;
}

//----------------------------------------------------------------------------------------------------------------------------------
//Screen layout

#define LA_BTN_Y        4
#define LA_BTN_H        34
#define LA_INFO_Y       44              //three lines of font_0 (16 px)
#define LA_INFO_H       17
#define LA_AREA_Y       98              //traces / log
#define LA_AREA_H       348
#if 0 //v1.01j0: wider labels (D0 CH1, D8 PD0)
#define LA_LABEL_W      44
#define LA_TRACE_X      46
#define LA_TRACE_W      750             //x 46 .. 795
#endif
#define LA_LABEL_W      60
#define LA_TRACE_X      62
#define LA_TRACE_W      734             //x 62 .. 795
#define LA_BAR_X        2               //scroll box as in the scope (scope_draw_grid)
#define LA_BAR_Y        452
#define LA_BAR_W        726
#define LA_BAR_H        20
#define LA_BAR_IN       723             //inner width
#define LA_ZOOM_Y       450
#define LA_ZOOM_H       26
#if 0 //v1.01j0: bigger - / + (font_5)
#define LA_ZOUT_X       736
#define LA_ZIN_X        770
#define LA_ZOOM_W       28
#endif
#define LA_ZOUT_X       734
#define LA_ZIN_X        768
#define LA_ZOOM_W       30

#define LA_LOG_ROWS     (LA_AREA_H / 16)
#define LA_LOG_COLS     98

//Buttons along the top
#if 0 //v1.01j0: + Inputs
#define LA_B_FW         0
#define LA_B_RATE       1
#define LA_B_SIZE       2
#define LA_B_CH         3
#define LA_B_CAPTURE    4
#define LA_B_SPEED      5
#define LA_B_VIEW       6
#define LA_B_CLOSE      7
#define LA_BUTTONS      8

static const uint16 la_btn_x[LA_BUTTONS] = {   4,  74, 202, 316, 394, 494, 602, 716 };
static const uint16 la_btn_w[LA_BUTTONS] = {  66, 124, 110,  74,  96, 104,  80,  80 };
#endif
#define LA_B_FW         0
#define LA_B_RATE       1
#define LA_B_SIZE       2
#define LA_B_CH         3
#define LA_B_INPUTS     4
#define LA_B_CAPTURE    5
#define LA_B_SPEED      6
#define LA_B_VIEW       7
#define LA_B_CLOSE      8
#define LA_BUTTONS      9

static const uint16 la_btn_x[LA_BUTTONS] = {   4,  72, 196, 302, 372, 448, 540, 642, 720 };
static const uint16 la_btn_w[LA_BUTTONS] = {  62, 118, 100,  64,  70,  86,  96,  72,  72 };

#define LA_VIEW_LOG     0               //v1.01j0: names of the views
#define LA_VIEW_TRACES  1
#define LA_VIEW_INPUTS  2               //v1.01j0: live state of the inputs

static uint32 la_view   = 0;            //0 log, 1 traces (v1.01j0: 2 inputs)
static uint32 la_first  = 0;            //first sample on the screen
static int32  la_zoom   = 6;            //>= 0: 2^zoom samples per pixel, < 0: 2^-zoom pixels per sample
static uint32 la_log_seq = 0;

//Channel colours (resistor colour code, D0 white instead of black)
static const uint32 la_ch_color[8] =
{
  0x00FFFFFF, 0x00C06030, 0x00FF3030, 0x00FF9000, 0x00FFFF00, 0x0000E000, 0x004090FF, 0x00C070FF
};

extern DISPLAYDATA displaydata;

LA_NOINLINE static uint32 la_text_w(const char *text)
{
  PFONTDATA        font = displaydata.font;
  PFONTINFORMATION info;
  uint32           w = 0;

  if(font->type != VARIABLE_WIDTH_FONT)
    return(la_len(text) * 8);

  while(*text)
  {
    info = check_char_in_vw_font(font->fontinformation, (uint16)(uint8)*text);

    if(info)
      w += info->fontmetrics[(uint8)*text - info->first_char].width;

    text++;
  }

  return(w);
}

LA_NOINLINE static void la_button(uint32 x, uint32 y, uint32 w, uint32 h, const char *text, uint32 fill, uint32 textcolor)
{
  uint32 tw;

  display_set_fg_color(fill);
  display_fill_rounded_rect(x, y, w, h, 3);
  display_set_fg_color(0x00707070);
  display_draw_rounded_rect(x, y, w, h, 3);
  display_set_font(&font_3);
  display_set_fg_color(textcolor);
  tw = la_text_w(text);
  display_text(x + ((tw < w) ? ((w - tw) / 2) : 0), y + ((h - 16) / 2), (int8 *)text);
}

//Copy a part of the off screen buffer to the screen
LA_NOINLINE static void la_show(uint32 x, uint32 y, uint32 w, uint32 h)
{
  display_set_source_buffer(displaybuffertmp);
  display_set_screen_buffer((uint16 *)maindisplaybuffer);
  display_copy_rect_to_screen(x, y, w, h);
  display_set_screen_buffer(displaybuffertmp);
}

//----------------------------------------------------------------------------------------------------------------------------------
//Drawing

static uint32 la_samples(void)
{
  return(la_got_wide ? (la_got_bytes / 2) : la_got_bytes);
}

static uint32 la_channels(void)
{
  return(la_got_wide ? 16 : 8);
}

LA_NOINLINE static uint32 la_sample(uint32 i)
{
  return(la_got_wide ? ((uint16 *)la_buf)[i] : la_buf[i]);
}

//Samples shown on the screen
static uint32 la_shown(void)
{
  if(la_zoom >= 0)
    return(LA_TRACE_W << la_zoom);

  return(LA_TRACE_W >> (-la_zoom));
}

static void la_limit_first(void)
{
  uint32 total = la_samples(), shown = la_shown();

  if(shown >= total)
    la_first = 0;
  else if(la_first > (total - shown))
    la_first = total - shown;
}

//v1.01j0: a button with the given font (- / + in font_5)
LA_NOINLINE static void la_button_f(uint32 x, uint32 y, uint32 w, uint32 h, const char *text, uint32 fill, uint32 textcolor, PFONTDATA font)
{
  uint32 tw, th;

  display_set_fg_color(fill);
  display_fill_rounded_rect(x, y, w, h, 3);
  display_set_fg_color(0x00707070);
  display_draw_rounded_rect(x, y, w, h, 3);
  display_set_font(font);
  display_set_fg_color(textcolor);
  tw = la_text_w(text);
  th = font->height;
  display_text(x + ((tw < w) ? ((w - tw) / 2) : 0), y + ((th < h) ? ((h - th) / 2) : 0), (int8 *)text);
}

//v1.01j0: channel name with the pin name on the analyzer: Saleae clone CH1..CH8, CWAV USBee D only, others PB0..PB7 / PD0..PD7
LA_NOINLINE static void la_ch_name(uint32 ch, char *t)
{
  uint32 vid = la_dev ? la_dev->vid : 0;
  char  *p = t;

  *p++ = 'D';
  p = la_catu(p, ch);

  if(vid == 0x0925)
  {
    p = la_cat(p, " CH");
    p = la_catu(p, ch + 1);
  }
  else if(vid && (vid != 0x08A9))
  {
    p = la_cat(p, (ch < 8) ? " PB" : " PD");
    p = la_catu(p, ch & 7);
  }

  *p = 0;
}

//v1.01j0: Inputs view: a short capture (1 MS/s, 32 ms) at the end of the buffer, without log lines; the record of
//Capture stays. Per channel: the level now and the number of edges (a frequency estimate).
#define LA_INP_BYTES    32768
static uint32 la_inp_tick  = 0;
static uint32 la_inp_ok    = 0;         //1 = the last short capture worked
static uint32 la_inp_n     = 0;         //samples in it
static uint32 la_inp_wide  = 0;
static uint32 la_inp_level = 0;
static uint32 la_inp_edges[16];

LA_NOINLINE static void la_draw_inputs(void);
LA_NOINLINE static void la_inputs_capture(void);

LA_NOINLINE static void la_draw_buttons(uint32 pressed)
{
  char   t[24];
  uint32 i, fill, tc;
  const char *label;

  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, 0, 799, 41);

  for(i = 0; i < LA_BUTTONS; i++)
  {
    fill  = 0x00303030;
    tc    = WHITE_COLOR;
    label = t;

    switch(i)
    {
      case LA_B_FW:      label = "Load FW"; break;
      case LA_B_RATE:    la_cat(la_cat(la_cat(t, "< "), la_rate_names[la_rate_i]), " >"); break;
      case LA_B_SIZE:    la_cat(la_cat(la_cat(t, "< "), la_size_names[la_size_i]), " >"); break;
      case LA_B_CH:      label = la_wide ? "16 ch" : "8 ch"; if(!la_dev || !la_dev->wide) tc = 0x00808080; break;
      case LA_B_INPUTS:  label = "Inputs"; fill = (la_view == LA_VIEW_INPUTS) ? 0x00004080 : 0x00303030; break;    //v1.01j0
      case LA_B_CAPTURE: label = "Capture"; fill = 0x00006000; break;
      case LA_B_SPEED:   label = "Speed test"; fill = 0x00704000; break;
#if 0 //v1.01j0: three views
      case LA_B_VIEW:    label = la_view ? "Log" : "Traces"; break;
#endif
      case LA_B_VIEW:    label = (la_view == LA_VIEW_TRACES) ? "Log" : "Traces"; break;
      default:           label = "Close"; fill = 0x00505050; break;
    }

    if(i == pressed)
    {
      fill = 0x00CCCCCC;
      tc   = BLACK_COLOR;
    }

    la_button(la_btn_x[i], LA_BTN_Y, la_btn_w[i], LA_BTN_H, label, fill, tc);
  }
}

LA_NOINLINE static void la_draw_info(void)
{
  char   t[120], *p;
  uint32 state = usb_host_state();
  uint32 bps   = la_wide ? 2 : 1;
  uint32 size  = la_sizes[la_size_i];

  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, LA_INFO_Y, 799, (3 * LA_INFO_H) + 2);
  display_set_font(&font_0);

  //Line 1: the analyzer
  p = t;

  if(la_dev)
  {
    uint32 vp = usb_host_vidpid();

    p = la_cathex(p, vp >> 16, 4);
    p = la_cat(p, ":");
    p = la_cathex(p, vp & 0xFFFF, 4);
    p = la_cat(p, " ");
    p = la_cat(p, la_dev->name);
    p = la_cat(p, usb_host_high_speed() ? ", high speed" : ", FULL SPEED (slow)");

    if(la_fw_ok)
    {
      p = la_cat(p, ", fx2lafw ");
      p = la_catu(p, la_fw_major);
      p = la_cat(p, ".");
      p = la_catu(p, la_fw_minor);
      p = la_cat(p, (la_revid == 1) ? ", FX2LP" : ", FX2");
      display_set_fg_color(GREEN_COLOR);
    }
    else
    {
      p = la_cat(p, la_fw_wait ? ", loading firmware ..." : ", no firmware");
      display_set_fg_color(ORANGE_COLOR);
    }
  }
  else if(state == UH_STATE_READY)
  {
    p = la_cat(p, "USB device connected, not an FX2 analyzer");
    display_set_fg_color(ORANGE_COLOR);
  }
  else if(state == UH_STATE_ERROR)
  {
    p = la_cat(p, "USB error (see the log), unplug and plug in again");
    display_set_fg_color(RED_COLOR);
  }
  else
  {
    p = la_cat(p, "No analyzer: connect it with the OTG Y cable with 5 V");
    display_set_fg_color(0x00A0A0A0);
  }

  display_text(4, LA_INFO_Y, (int8 *)t);

  //Line 2: the settings
  if(size > la_buf_size)
    size = la_buf_size;

  p = la_cat(t, "Rate ");
  p = la_cat(p, la_rate_names[la_rate_i]);
  p = la_cat(p, "  Size ");
  p = la_catu(p, size / 1024);
  p = la_cat(p, " KB = ");
  p = la_catu(p, size / bps);
  p = la_cat(p, " samples, ");
  p = la_cat_time(p, (float)(size / bps) / (float)la_rates[la_rate_i]);
  p = la_cat(p, "  ");
  p = la_catu(p, la_wide ? 16 : 8);
  p = la_cat(p, " ch  Buffer ");
  p = la_catu(p, la_buf_size / (1024 * 1024));
  p = la_cat(p, " MB  \\logic\\");
  display_set_fg_color(WHITE_COLOR);
  display_text(4, LA_INFO_Y + LA_INFO_H, (int8 *)t);

  //Line 3: the last result
  display_set_fg_color(la_result_color);
  display_text(4, LA_INFO_Y + (2 * LA_INFO_H), (int8 *)la_result);

  display_set_fg_color(0x00404040);
  display_draw_horz_line(LA_AREA_Y - 3, 0, 799);
}

//The log of the USB host (the same as the generator log window, file \gen_log\gen_log_NNN.txt)
LA_NOINLINE static void la_draw_log(void)
{
  char   part[LA_LOG_COLS + 1];
  uint32 i, k, n = 0;
  const char *l;

  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, LA_AREA_Y, 799, LA_AREA_H);
  display_set_font(&font_0);

  //How many lines (the newest at the bottom)
  while((n < LA_LOG_ROWS) && glog_get_line(n))
    n++;

  for(i = 0; i < n; i++)
  {
    l = glog_get_line(n - 1 - i);

    for(k = 0; (k < LA_LOG_COLS) && l[k]; k++)
      part[k] = l[k];

    part[k] = 0;

    //Errors red, results green, the rest white
    display_set_fg_color(WHITE_COLOR);

    for(k = 0; l[k]; k++)
    {
      if(((l[k] == 'E') && (l[k + 1] == 'R') && (l[k + 2] == 'R')) || ((l[k] == 'F') && (l[k + 1] == 'A') && (l[k + 2] == 'I')) ||
         ((l[k] == 'L') && (l[k + 1] == 'O') && (l[k + 2] == 'S') && (l[k + 3] == 'T')))
      {
        display_set_fg_color(RED_COLOR);
        break;
      }

      if((l[k] == ' ') && (l[k + 1] == 'O') && (l[k + 2] == 'K') && ((l[k + 3] == ' ') || (l[k + 3] == 0) || (l[k + 3] == ',')))
        display_set_fg_color(GREEN_COLOR);
    }

    display_text(4, LA_AREA_Y + 2 + (i * 16), (int8 *)part);
  }
}

//Column values of the traces: OR, AND, first and last sample of the samples in each pixel column
static uint16 la_col_or[LA_TRACE_W];
static uint16 la_col_and[LA_TRACE_W];
static uint16 la_col_last[LA_TRACE_W];
static uint16 la_col_edge[LA_TRACE_W];     //bits that change from the previous column

LA_NOINLINE static uint32 la_columns(void)
{
  uint32 total = la_samples();
  uint32 c, i, s, e, v, o, a, prev = 0, n = 0;

  for(c = 0; c < LA_TRACE_W; c++)
  {
    if(la_zoom >= 0)
    {
      s = la_first + (c << la_zoom);
      e = s + (1 << la_zoom);
    }
    else
    {
      s = la_first + (c >> (-la_zoom));
      e = s + 1;
    }

    if(s >= total)
      break;

    if(e > total)
      e = total;

    v = la_sample(s);
    o = v;
    a = v;

    if(la_got_wide)
    {
      const uint16 *b = (const uint16 *)la_buf;

      for(i = s + 1; i < e; i++)
      {
        o |= b[i];
        a &= b[i];
      }

      v = b[e - 1];
    }
    else
    {
      for(i = s + 1; i < e; i++)
      {
        o |= la_buf[i];
        a &= la_buf[i];
      }

      v = la_buf[e - 1];
    }

    la_col_edge[c] = c ? ((prev ^ la_sample(s)) & 0xFFFF) : 0;
    la_col_or[c]   = o;
    la_col_and[c]  = a;
    la_col_last[c] = v;
    prev = v;
    n = c + 1;
  }

  return(n);
}

LA_NOINLINE static void la_draw_traces(void)
{
  uint32 nch = la_channels();
  uint32 rh  = LA_AREA_H / nch;
  uint32 ncol, ch, c, bit, yh, yl, x;
  char   t[12];     //v1.01j0: 12, was 4

  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, LA_AREA_Y, 799, LA_AREA_H);

  if(!la_got_bytes)
  {
    display_set_font(&font_3);
    display_set_fg_color(0x00A0A0A0);
    display_text(260, LA_AREA_Y + 150, (int8 *)"No capture yet: press Capture");
    return;
  }

  la_limit_first();
  ncol = la_columns();

  display_set_font(&font_0);

  for(ch = 0; ch < nch; ch++)
  {
    bit = 1 << ch;
    yh  = LA_AREA_Y + (ch * rh) + 3;
    yl  = LA_AREA_Y + ((ch + 1) * rh) - 4;

    //Row separator and label
    display_set_fg_color(0x00202020);
    display_draw_horz_line(LA_AREA_Y + ((ch + 1) * rh) - 1, 0, 799);

    display_set_fg_color(la_ch_color[ch & 7]);
#if 0 //v1.01j0: with the name on the analyzer (CH1, PB0)
    t[0] = 'D';
    t[1] = (ch < 10) ? ('0' + ch) : '1';
    t[2] = (ch < 10) ? 0 : ('0' + ch - 10);
    t[3] = 0;
    display_text(6, ((yh + yl) / 2) - 8, (int8 *)t);
#endif
    la_ch_name(ch, t);
    display_set_font(&font_2);
    display_text(4, ((yh + yl) / 2) - 6, (int8 *)t);

    for(c = 0; c < ncol; c++)
    {
      x = LA_TRACE_X + c;

      if((la_col_or[c] & bit) && !(la_col_and[c] & bit))
      {
        //Changes inside the column
        display_draw_vert_line(x, yh, yl);
      }
      else
      {
        if(la_col_edge[c] & bit)
          display_draw_vert_line(x, yh, yl);
        else
          display_draw_pixel(x, (la_col_and[c] & bit) ? yh : yl);
      }
    }
  }
}

//Scroll box: per column of the box the number of changes in the part of the record (more = higher), the shown part white
static uint8 la_overview[LA_BAR_IN];

LA_NOINLINE static void la_make_overview(void)
{
  uint32 total = la_samples();
  uint32 c, i, s, e, n, prev, v, h;

  for(c = 0; c < LA_BAR_IN; c++)
  {
    s = (uint32)(((uint64)total * c) / LA_BAR_IN);
    e = (uint32)(((uint64)total * (c + 1)) / LA_BAR_IN);
    n = 0;

    if(s < total)
    {
      prev = la_sample(s);

      for(i = s + 1; i < e; i++)
      {
        v = la_sample(i);

        if(v != prev)
          n++;

        prev = v;
      }
    }

    //Height 1 .. 14 by the number of changes (roughly log2)
    h = 1;

    while(n && (h < 14))
    {
      n >>= 1;
      h++;
    }

    la_overview[c] = h;
  }
}

LA_NOINLINE static void la_draw_bar(void)
{
  uint32 total = la_samples();
  uint32 c, wx, ww, h;

  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, LA_BAR_Y - 2, 799, 480 - LA_BAR_Y + 1);

  //Frame as in the scope
  display_set_fg_color(0x00606060);
  display_draw_rect(LA_BAR_X, LA_BAR_Y, LA_BAR_W, LA_BAR_H);

  if(total && (la_view == LA_VIEW_TRACES))     //v1.01j0: only the traces view (was la_view)
  {
    uint32 shown = la_shown();

    if(shown > total)
      shown = total;

    wx = ((uint32)(((uint64)la_first * LA_BAR_IN) / total)) + 4;
    ww = (uint32)(((uint64)shown * LA_BAR_IN) / total);

    if(ww < 5)
      ww = 5;

    if(ww > LA_BAR_IN)
      ww = LA_BAR_IN;

    for(c = 0; c < LA_BAR_IN; c++)
    {
      h = la_overview[c];
      display_set_fg_color((((c + 4) >= wx) && ((c + 4) < (wx + ww))) ? GREEN_COLOR : 0x00306030);
      display_draw_vert_line(c + 4, LA_BAR_Y + 17 - h, LA_BAR_Y + 17);
    }

    display_set_fg_color(WHITE_COLOR);
    display_draw_rect(wx, LA_BAR_Y + 3, ww, 14);
  }

  //Zoom out / in
#if 0 //v1.01j0: bigger font (font_5)
  la_button(LA_ZOUT_X, LA_ZOOM_Y, LA_ZOOM_W, LA_ZOOM_H, "-", 0x00303030, la_view ? WHITE_COLOR : 0x00606060);
  la_button(LA_ZIN_X,  LA_ZOOM_Y, LA_ZOOM_W, LA_ZOOM_H, "+", 0x00303030, la_view ? WHITE_COLOR : 0x00606060);
#endif
  la_button_f(LA_ZOUT_X, LA_ZOOM_Y, LA_ZOOM_W, LA_ZOOM_H, "-", 0x00303030, (la_view == LA_VIEW_TRACES) ? WHITE_COLOR : 0x00606060, &font_5);
  la_button_f(LA_ZIN_X,  LA_ZOOM_Y, LA_ZOOM_W, LA_ZOOM_H, "+", 0x00303030, (la_view == LA_VIEW_TRACES) ? WHITE_COLOR : 0x00606060, &font_5);
}

//Position and zoom in the result line when the traces are shown
LA_NOINLINE static void la_view_text(void)
{
  char   t[100], *p;
  uint32 rate = la_got_rate ? la_got_rate : 1;
  float  px;

  if(!(la_view == LA_VIEW_TRACES) || !la_got_bytes)     //v1.01j0: only the traces view (was !la_view)
    return;

  p = la_cat(t, "Shown ");
  p = la_catu(p, la_first);
  p = la_cat(p, " / ");
  p = la_catu(p, la_samples());
  p = la_cat(p, "  ");

  if(la_zoom >= 0)
  {
    p = la_catu(p, 1 << la_zoom);
    p = la_cat(p, " samples/px = ");
    px = (float)(1 << la_zoom) / (float)rate;
  }
  else
  {
    p = la_catu(p, 1 << (-la_zoom));
    p = la_cat(p, " px/sample, 1 px = ");
    px = 1.0f / ((float)rate * (float)(1 << (-la_zoom)));
  }

  p = la_cat_time(p, px);
  p = la_cat(p, "/px, screen ");
  p = la_cat_time(p, (float)la_shown() / (float)rate);

  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, LA_INFO_Y + (2 * LA_INFO_H), 799, 16);
  display_set_font(&font_0);
  display_set_fg_color(0x00A0A0A0);
  display_text(4, LA_INFO_Y + (2 * LA_INFO_H), (int8 *)t);
}

LA_NOINLINE static void la_draw_area(void)
{
#if 0 //v1.01j0: + Inputs
  if(la_view)
    la_draw_traces();
  else
    la_draw_log();
#endif
  if(la_view == LA_VIEW_INPUTS)
    la_draw_inputs();
  else if(la_view == LA_VIEW_TRACES)
    la_draw_traces();
  else
    la_draw_log();
}

LA_NOINLINE static void la_draw_all(void)
{
  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, 0, 799, 479);

  la_draw_buttons(0xFF);
  la_draw_info();
  la_view_text();
  la_draw_area();
  la_draw_bar();

  la_show(0, 0, 800, 480);
}

//The traces with the position text and the bar (moving / zooming)
LA_NOINLINE static void la_redraw_view(void)
{
  display_set_screen_buffer(displaybuffertmp);
  la_view_text();
  la_draw_area();
  la_draw_bar();
  la_show(0, LA_INFO_Y + (2 * LA_INFO_H), 800, 480 - (LA_INFO_Y + (2 * LA_INFO_H)));
}

//A message in the result line at once (before a long wait)
LA_NOINLINE static void la_busy(const char *text)
{
  la_set_result(text, YELLOW_COLOR);
  display_set_screen_buffer(displaybuffertmp);
  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, LA_INFO_Y + (2 * LA_INFO_H), 799, 16);
  display_set_font(&font_0);
  display_set_fg_color(YELLOW_COLOR);
  display_text(4, LA_INFO_Y + (2 * LA_INFO_H), (int8 *)text);
  la_show(0, LA_INFO_Y + (2 * LA_INFO_H), 800, 17);
}

//----------------------------------------------------------------------------------------------------------------------------------
//FX2: firmware

//fx2lafw answers the version request: firmware running
LA_NOINLINE static uint32 la_check_fw(void)
{
  uint8 v[2] = { 0, 0 };
  uint8 r = 0;

  la_fw_ok = 0;

  if(usb_host_ctrl(0xC0, 0xB0, 0, 0, v, 2) != 2)
    return(0);

  la_fw_major = v[0];
  la_fw_minor = v[1];

  if(usb_host_ctrl(0xC0, 0xB2, 0, 0, &r, 1) == 1)
    la_revid = r;

  la_fw_ok = 1;

  glog_begin();
  glog_s("fx2lafw OK, version ");
  glog_dec(la_fw_major);
  glog_s(".");
  glog_dec(la_fw_minor);
  glog_s(", REVID ");
  glog_dec(la_revid);
  glog_s((la_revid == 1) ? " (FX2LP)" : " (FX2)");
  glog_end();

  if(la_fw_major != 1)
    glog_line("Note: sigrok expects fx2lafw version 1.x");

  //Bulk IN of the analyzer; the data toggle only after a new configuration (a new enumeration)
  usb_host_bulk_in_open(2, la_toggle_enum != usb_host_enum_count());
  la_toggle_enum = usb_host_enum_count();

  return(1);
}

//Load \logic\<fw> into the FX2 RAM and start it. 1 = sent (the FX2 then comes back as a new device)
LA_NOINLINE static uint32 la_upload_fw(void)
{
  FIL    f;
  UINT   n;
  char   path[64], *p;
  uint32 size, off, chunk;
  uint8  b;

  if(!la_dev)
    return(0);

  p = la_cat(path, "\\logic\\");
  la_cat(p, la_dev->fw);

  f_mkdir("\\logic");

  if(f_open(&f, path, FA_READ) != FR_OK)
  {
    glog_begin();
    glog_s("ERROR: firmware file missing: ");
    glog_s(path);
    glog_s(" (copy it from /usr/share/sigrok-firmware/)");
    glog_end();
    la_set_result("Firmware file missing in \\logic\\ (see the log)", RED_COLOR);
    return(0);
  }

  size = f_size(&f);

  if((size == 0) || (size > 0x10000) || (size > la_buf_size))
  {
    f_close(&f);
    glog_line("ERROR: firmware file size not 1 .. 65536 bytes");
    la_set_result("Firmware file has a wrong size", RED_COLOR);
    return(0);
  }

  n = 0;
  f_read(&f, la_buf, size, &n);
  f_close(&f);

  if(n != size)
  {
    glog_line("ERROR: firmware file read failed");
    la_set_result("Firmware file read failed", RED_COLOR);
    return(0);
  }

  //The data in the buffer is gone now
  la_got_bytes = 0;

  glog_begin();
  glog_s("Upload ");
  glog_s(path);
  glog_s(", ");
  glog_dec(size);
  glog_s(" bytes");
  glog_end();

  //CPU in reset
  b = 1;

  if(usb_host_ctrl(0x40, 0xA0, 0xE600, 0, &b, 1) < 0)
  {
    glog_line("ERROR: FX2 CPU reset failed");
    la_set_result("FX2 CPU reset failed (see the log)", RED_COLOR);
    return(0);
  }

  for(off = 0; off < size; off += chunk)
  {
    chunk = size - off;

    if(chunk > 4096)
      chunk = 4096;

    if(usb_host_ctrl(0x40, 0xA0, off, 0, &la_buf[off], chunk) < 0)
    {
      glog_line("ERROR: firmware write failed");
      la_set_result("Firmware write failed (see the log)", RED_COLOR);
      return(0);
    }
  }

  //CPU on: fx2lafw leaves the bus and comes back (the answer may get lost when it goes at once)
  b = 0;

  if(usb_host_ctrl(0x40, 0xA0, 0xE600, 0, &b, 1) < 0)
    glog_line("CPU start not acknowledged (normal when the FX2 leaves the bus at once)");

  glog_line("Firmware loaded, waiting for the FX2 to come back");

  return(1);
}

//New device / firmware state, from the page loop
LA_NOINLINE static uint32 la_device_poll(void)
{
  uint32 changed = 0;
  uint32 state   = usb_host_state();
  const LA_FX2 *d = 0;

  if((state == UH_STATE_READY) && (usb_host_device() == UH_DEV_FX2))
    d = la_fx2_find(usb_host_vidpid() >> 16, usb_host_vidpid() & 0xFFFF);

  if(d != la_dev)
  {
    la_dev = d;
    la_fw_ok = 0;
    changed = 1;

    if(!la_dev || !la_dev->wide)
      la_wide = 0;
  }

  //Unplugged: firmware again on the next plug in
  if((state == UH_STATE_WAIT) && !la_fw_wait)
    la_uploads = 0;

  //A new enumeration of an analyzer: firmware there?
  if(la_dev && (usb_host_enum_count() != la_enum_seen))
  {
    la_enum_seen = usb_host_enum_count();
    la_fw_wait   = 0;
    changed      = 1;

    if(!la_check_fw())
    {
      if(la_uploads == 0)
      {
        glog_line("FX2 without fx2lafw (the CTRL error above is normal): loading the firmware");
        la_uploads++;
        la_busy("Loading the firmware ...");

        if(la_upload_fw())
        {
          la_fw_wait = timer0_get_ticks();
          la_set_result("Firmware loaded, waiting for the FX2 ...", YELLOW_COLOR);
        }
      }
      else
      {
        glog_line("ERROR: no fx2lafw answer after the upload (wrong .fw file?)");
        la_set_result("No fx2lafw answer after the upload (wrong .fw file?)", RED_COLOR);
      }
    }
    else
    {
      la_set_result("Ready: press Capture or Speed test", GREEN_COLOR);
    }
  }

  //Did not come back
  if(la_fw_wait && ((timer0_get_ticks() - la_fw_wait) > 5000))
  {
    la_fw_wait = 0;
    changed = 1;
    glog_line("ERROR: the FX2 did not come back after the firmware upload (5 s)");
    la_set_result("FX2 did not come back after the upload", RED_COLOR);
  }

  return(changed);
}

//----------------------------------------------------------------------------------------------------------------------------------
//Capture

//Start flags and delay for a sample rate (as libsigrok command_start_acquisition). 0 = not possible
LA_NOINLINE static uint32 la_start_cmd(uint32 rate, uint32 wide, uint8 *cmd)
{
  int32 delay = 0;
  uint8 flags = 0;

  if(wide && (rate > 12000000))
    return(0);

  if((48000000 % rate) == 0)
  {
    flags = 1 << 6;
    delay = (48000000 / rate) - 1;

    if(delay > (6 * 256))
      delay = 0;
  }

  if((delay == 0) && ((30000000 % rate) == 0))
  {
    flags = 0;
    delay = (30000000 / rate) - 1;
  }

  if((delay < 0) || (delay > (6 * 256)))
    return(0);

  if(wide)
    flags |= 1 << 5;

  cmd[0] = flags;
  cmd[1] = (delay >> 8) & 0xFF;
  cmd[2] = delay & 0xFF;

  return(1);
}

typedef struct
{
  UH_CAPTURE c;
  uint32     bytes;            //asked for
  uint32     want_bpms;        //bytes per ms the analyzer sends
  uint32     got_bpms;         //bytes per ms measured (first to last packet)
  uint32     percent;          //got / want
  uint32     ok;
} LA_RUN;

//v1.01j0: fx2lafw has no stop command: a capture runs on until the FX2 buffer is full, and a new start waits for that.
//Reading again too soon kept the old capture running (2 MS/s after 1 MS/s with 8 channels came at 1 MS/s). So before a
//new start no requests for the time the old rate needs to fill the FX2 buffers (+ ours), 8 KB.
static uint32 la_last_end  = 0;         //ms tick of the end of the last capture
static uint32 la_last_bpms = 0;         //its bytes per ms (0 = none yet)

//v1.01j0: where la_capture puts the data and whether it logs (Inputs view: end of the buffer, no log lines)
static uint8 *la_cap_buf   = 0;
static uint32 la_cap_quiet = 0;

LA_NOINLINE static void la_wait_stopped(void)
{
  uint32 wait;

  if(!la_last_bpms)
    return;

  wait = (8192 / la_last_bpms) + 3;

  while((timer0_get_ticks() - la_last_end) < wait)
    ;
}

//One capture into the buffer. 1 = started (the result in r)
LA_NOINLINE static uint32 la_capture(uint32 rate, uint32 wide, uint32 bytes, LA_RUN *r)
{
  uint8  cmd[3];
  uint32 bps = wide ? 2 : 1;
  uint32 dt, ms;

  r->ok = 0;
  r->got_bpms = 0;
  r->percent = 0;
  r->bytes = bytes & ~511;
  r->want_bpms = (rate / 1000) * bps;

  if(!la_dev || !la_fw_ok)
    return(0);

  if(!la_start_cmd(rate, wide, cmd))
  {
    glog_line("ERROR: sample rate not possible");
    return(0);
  }

  //Cut to LA_MAX_SECONDS
  if((r->bytes / r->want_bpms) > (LA_MAX_SECONDS * 1000))
    r->bytes = (r->want_bpms * LA_MAX_SECONDS * 1000) & ~511;

  ms = r->bytes / r->want_bpms;

  //v1.01j0: the last capture must have stopped first
  la_wait_stopped();

  if(!la_cap_buf)
    la_cap_buf = la_buf;

  //First request out, then the start command (no log line in between: the FX2 has only a few KB of buffer)
  usb_host_bulk_in_arm();

  if(usb_host_ctrl_quiet(0x40, 0xB1, 0, 0, cmd, 3) < 0)
  {
    glog_line("ERROR: start command failed");
    return(0);
  }

#if 0 //v1.01j0: into la_cap_buf, the end time for the next start
  usb_host_bulk_in_capture(la_buf, r->bytes, 1000, 300, &r->c);

  la_got_bytes = r->c.bytes;
  la_got_wide  = wide;
  la_got_rate  = rate;
#endif
  usb_host_bulk_in_capture(la_cap_buf, r->bytes, 1000, 300, &r->c);

  la_last_end  = timer0_get_ticks();
  la_last_bpms = r->want_bpms;

  if(la_cap_buf == la_buf)
  {
    la_got_bytes = r->c.bytes;
    la_got_wide  = wide;
    la_got_rate  = rate;
  }

  //Speed: the data after the first packet over the time from the first to the last packet
  dt = r->c.t_last - r->c.t_first;

  if((dt >= 20) && (r->c.bytes > 512))
  {
    r->got_bpms = (r->c.bytes - 512) / dt;
    r->percent  = (r->got_bpms * 100) / r->want_bpms;
  }

  r->ok = (r->c.reason == UH_CAP_FULL) && ((dt < 20) || (r->percent >= 97));

  //v1.01j0: no log line for the Inputs view
  if(la_cap_quiet)
    return(1);

  glog_begin();
  glog_s(r->ok ? "Capture OK " : "Capture LOST ");
  glog_dec(rate / 1000);
  glog_s(" kS/s ");
  glog_dec(wide ? 16 : 8);
  glog_s(" ch: ");
  glog_dec(r->c.bytes);
  glog_s(" / ");
  glog_dec(r->bytes);
  glog_s(" B, ");
  glog_dec(r->c.packets);
  glog_s(" packets, ");
  glog_dec(dt);
  glog_s(" ms (expected ");
  glog_dec(ms);
  glog_s("), ");
  glog_dec(r->got_bpms);
  glog_s(" of ");
  glog_dec(r->want_bpms);
  glog_s(" kB/s = ");
  glog_dec(r->percent);
  glog_s(" %");

  if(r->c.reason == UH_CAP_NODATA)
    glog_s(", ERROR no data");
  else if(r->c.reason == UH_CAP_STOPPED)
    glog_s(", data stopped (FX2 buffer overflow?)");
  else if(r->c.reason == UH_CAP_ERROR)
  {
    glog_s(", ERROR RXCSR=");
    glog_hex(r->c.csr, 4);
  }

  glog_end();

  return(1);
}

//v1.01j0: Inputs view
LA_NOINLINE static void la_inputs_capture(void)
{
  LA_RUN  r;
  uint32  bps = la_wide ? 2 : 1;
  uint8  *b;
  uint32  i, n, v, prev, d, ch;

  la_inp_ok = 0;

  if(!la_dev || !la_fw_ok || (la_buf_size < (2 * LA_INP_BYTES)))
    return;

  b = la_buf + la_buf_size - LA_INP_BYTES;

  la_cap_buf   = b;
  la_cap_quiet = 1;
  i = la_capture(1000000, la_wide, LA_INP_BYTES, &r);
  la_cap_buf   = la_buf;
  la_cap_quiet = 0;

  if(!i || (r.c.bytes < (bps * 2)))
    return;

  n = r.c.bytes / bps;

  for(ch = 0; ch < 16; ch++)
    la_inp_edges[ch] = 0;

  prev = la_wide ? ((uint16 *)b)[0] : b[0];

  for(i = 1; i < n; i++)
  {
    v = la_wide ? ((uint16 *)b)[i] : b[i];
    d = v ^ prev;

    for(ch = 0; d; ch++, d >>= 1)
    {
      if(d & 1)
        la_inp_edges[ch]++;
    }

    prev = v;
  }

  la_inp_level = prev;
  la_inp_n     = n;
  la_inp_wide  = la_wide;
  la_inp_ok    = 1;
}

LA_NOINLINE static void la_draw_inputs(void)
{
  uint32 nch = la_inp_wide ? 16 : 8;
  uint32 ch, x, y, col, row, hz;
  char   t[40], *p;

  display_set_fg_color(BLACK_COLOR);
  display_fill_rect(0, LA_AREA_Y, 799, LA_AREA_H);

  if(!la_dev || !la_fw_ok)
  {
    display_set_font(&font_3);
    display_set_fg_color(0x00A0A0A0);
    display_text(220, LA_AREA_Y + 150, (int8 *)"Inputs: no analyzer with firmware");
    return;
  }

  if(!la_inp_ok)
  {
    display_set_font(&font_3);
    display_set_fg_color(0x00A0A0A0);
    display_text(300, LA_AREA_Y + 150, (int8 *)"Reading the inputs ...");
    return;
  }

  //8 rows, 16 channels in two columns
  for(ch = 0; ch < nch; ch++)
  {
    col = ch / 8;
    row = ch % 8;
    x   = 8 + (col * 396);
    y   = LA_AREA_Y + 4 + (row * 43);

    //Name
    la_ch_name(ch, t);
    display_set_font(&font_3);
    display_set_fg_color(la_ch_color[ch & 7]);
    display_text(x, y + 10, (int8 *)t);

    //State box
    if(la_inp_edges[ch])
    {
      //Pulses: edges / 2 per 32 ms
      hz = (uint32)(((uint64)la_inp_edges[ch] * 1000000) / (2 * la_inp_n));

      p = la_cat(t, "pulses ~");
      p = la_catu(p, hz);
      p = la_cat(p, " Hz");
      la_button_f(x + 80, y + 4, 290, 32, t, 0x00605000, YELLOW_COLOR, &font_3);
    }
    else if(la_inp_level & (1 << ch))
    {
      la_button_f(x + 80, y + 4, 290, 32, "1  (high)", 0x00006000, WHITE_COLOR, &font_3);
    }
    else
    {
      la_button_f(x + 80, y + 4, 290, 32, "0  (low)", 0x00303030, 0x00A0A0A0, &font_3);
    }
  }

  //Hint
  display_set_font(&font_0);
  display_set_fg_color(0x00808080);
  display_text(8, LA_AREA_Y + LA_AREA_H - 16, (int8 *)"1 MS/s, 32 ms every 0.2 s. Test: an input to GND must show 0.");
}

//D0 pulse lengths of the record (a known square wave on D0 shows lost data as wrong lengths)
LA_NOINLINE static void la_d0_stats(void)
{
  uint32 total = la_samples();
  uint32 i, prev, v, run = 0, edges = 0, ch_mask = 0;
  uint32 hmin = 0xFFFFFFFF, hmax = 0, lmin = 0xFFFFFFFF, lmax = 0;

  if(total < 2)
    return;

  prev = la_sample(0);

  for(i = 1; i < total; i++)
  {
    v = la_sample(i);
    ch_mask |= v ^ prev;

    if((v ^ prev) & 1)
    {
      //A whole pulse only between two edges
      if(edges)
      {
        if(prev & 1)
        {
          if(run < hmin) hmin = run;
          if(run > hmax) hmax = run;
        }
        else
        {
          if(run < lmin) lmin = run;
          if(run > lmax) lmax = run;
        }
      }

      edges++;
      run = 0;
    }

    run++;
    prev = v;
  }

  glog_begin();
  glog_s("D0: ");
  glog_dec(edges);
  glog_s(" edges");

  if(edges > 2)
  {
    glog_s(", high ");
    glog_dec(hmin);
    glog_s("..");
    glog_dec(hmax);
    glog_s(", low ");
    glog_dec(lmin);
    glog_s("..");
    glog_dec(lmax);
    glog_s(" samples");
  }

  glog_s(", changing channels mask ");
  glog_hex(ch_mask, la_got_wide ? 4 : 2);
  glog_s(", first bytes");
  glog_hexbytes(la_buf, (la_got_bytes < 8) ? la_got_bytes : 8);
  glog_end();
}

LA_NOINLINE static void la_result_from_run(LA_RUN *r)
{
  char t[100], *p;

  p = la_cat(t, r->ok ? "OK: " : "LOST: ");
  p = la_catu(p, r->c.bytes);
  p = la_cat(p, " B in ");
  p = la_catu(p, r->c.t_last - r->c.t_first);
  p = la_cat(p, " ms, ");
  p = la_cat1(p, r->got_bpms / 100);
  p = la_cat(p, " MB/s of ");
  p = la_cat1(p, r->want_bpms / 100);
  p = la_cat(p, " (");
  p = la_catu(p, r->percent);
  p = la_cat(p, " %)");

  if(r->c.reason == UH_CAP_NODATA)
    p = la_cat(p, " no data");
  else if(r->c.reason == UH_CAP_STOPPED)
    p = la_cat(p, " data stopped");
  else if(r->c.reason == UH_CAP_ERROR)
    p = la_cat(p, " USB error");

  la_set_result(t, r->ok ? GREEN_COLOR : RED_COLOR);
}

LA_NOINLINE static void la_do_capture(void)
{
  LA_RUN r;
  uint32 size = la_sizes[la_size_i];

  if(!la_dev || !la_fw_ok)
  {
    la_set_result("No analyzer with firmware connected", RED_COLOR);
    return;
  }

  if(size > la_buf_size)
    size = la_buf_size;

  la_busy("Capturing ...");

  if(!la_capture(la_rates[la_rate_i], la_wide, size, &r))
  {
    la_set_result("Capture not started (see the log)", RED_COLOR);
    return;
  }

  la_d0_stats();
  la_make_overview();
  la_result_from_run(&r);

  //Show the start of the record, about 2 us per pixel
  la_first = 0;
  la_zoom  = 0;

  while((la_zoom < 15) && ((la_rates[la_rate_i] >> la_zoom) > 500000))
    la_zoom++;

  la_view = 1;
}

//Speed test: rising sample rates, each for about 0.4 s
LA_NOINLINE static void la_do_speed_test(void)
{
#if 0 //v1.01j0: + 3 and 6 MS/s
  static const uint8 rates8[]  = { 7, 8, 10, 12, 13, 14, 15 };   //1, 2, 4, 8, 12, 16, 24 MS/s
  static const uint8 rates16[] = { 7, 8, 10, 11, 12, 13 };       //1, 2, 4, 6, 8, 12 MS/s
#endif
  static const uint8 rates8[]  = { 7, 8, 9, 10, 11, 12, 13, 14, 15 };   //1, 2, 3, 4, 6, 8, 12, 16, 24 MS/s
  static const uint8 rates16[] = { 7, 8, 9, 10, 11, 12, 13 };           //1, 2, 3, 4, 6, 8, 12 MS/s
  const uint8 *list = la_wide ? rates16 : rates8;
  uint32 n = la_wide ? sizeof(rates16) : sizeof(rates8);
  uint32 i, rate, bytes, best = 0, best_bpms = 0, first_bad = 0;
  char   t[100], *p;
  LA_RUN r;

  if(!la_dev || !la_fw_ok)
  {
    la_set_result("No analyzer with firmware connected", RED_COLOR);
    return;
  }

  glog_begin();
  glog_s("Speed test, ");
  glog_dec(la_wide ? 16 : 8);
  glog_s(" channels, ");
  glog_s(usb_host_high_speed() ? "high speed" : "full speed");
  glog_end();

  for(i = 0; i < n; i++)
  {
    rate  = la_rates[list[i]];
    bytes = (rate / 10) * 4 * (la_wide ? 2 : 1);   //0.4 s

    if(bytes < (256 * 1024))
      bytes = 256 * 1024;

    if(bytes > la_buf_size)
      bytes = la_buf_size;

    p = la_cat(t, "Speed test ");
    p = la_cat(p, la_rate_names[list[i]]);
    p = la_cat(p, " ... (touch = stop)");
    la_busy(t);

    if(!la_capture(rate, la_wide, bytes, &r))
      break;

    if(r.ok)
    {
      best = list[i];
      best_bpms = r.got_bpms;
    }
    else if(!first_bad)
    {
      first_bad = list[i];
    }

    //Stop by a touch
    tp_i2c_read_status();

    if(havetouch)
    {
      tp_i2c_wait_for_touch_release();
      glog_line("Speed test stopped");
      break;
    }
  }

  la_d0_stats();
  la_make_overview();

  p = la_cat(t, "Speed test: ");

  if(best)
  {
    p = la_cat(p, "OK up to ");
    p = la_cat(p, la_rate_names[best]);
    p = la_cat(p, " (");
    p = la_cat1(p, best_bpms / 100);
    p = la_cat(p, " MB/s)");
  }
  else
  {
    p = la_cat(p, "no rate OK");
  }

  if(first_bad)
  {
    p = la_cat(p, ", LOST from ");
    p = la_cat(p, la_rate_names[first_bad]);
  }

  glog_line(t);
  la_set_result(t, first_bad ? ORANGE_COLOR : GREEN_COLOR);

  la_first = 0;
  la_zoom  = 6;
  la_view  = 0;     //the log shows every step
}

//----------------------------------------------------------------------------------------------------------------------------------
//Touch

LA_NOINLINE static void la_bar_drag(void)
{
  uint32 total = la_samples();
  uint32 shown, wx, ww;
  int32  grab, first, max_first;

  if(!total || !(la_view == LA_VIEW_TRACES))     //v1.01j0 (was !la_view)
  {
    tp_i2c_wait_for_touch_release();
    return;
  }

  shown = la_shown();

  if(shown > total)
    shown = total;

  max_first = (int32)(total - shown);
  wx = ((uint32)(((uint64)la_first * LA_BAR_IN) / total)) + 4;
  ww = (uint32)(((uint64)shown * LA_BAR_IN) / total);

  if(ww < 5)
    ww = 5;

  //Grab the window where it is touched, or centre it on the touch
  if((xtouch >= wx) && (xtouch < (wx + ww)))
    grab = (int32)xtouch - (int32)wx;
  else
    grab = (int32)ww / 2;

  while(havetouch)
  {
    first = (int32)(((int64)((int32)xtouch - grab - 4) * total) / LA_BAR_IN);

    if(first < 0)
      first = 0;

    if(first > max_first)
      first = max_first;

    if((uint32)first != la_first)
    {
      la_first = (uint32)first;
      la_redraw_view();
    }

    tp_i2c_read_status();
  }
}

//Dragging the traces left / right
LA_NOINLINE static void la_trace_drag(void)
{
  int32 x0 = xtouch, dx, first0 = (int32)la_first, f;

  if(!(la_view == LA_VIEW_TRACES) || !la_got_bytes)     //v1.01j0 (was !la_view)
  {
    tp_i2c_wait_for_touch_release();
    return;
  }

  while(havetouch)
  {
    dx = (int32)xtouch - x0;

    if(la_zoom >= 0)
      f = first0 - (dx << la_zoom);
    else
      f = first0 - (dx >> (-la_zoom));

    if(f < 0)
      f = 0;

    if((uint32)f != la_first)
    {
      la_first = (uint32)f;
      la_limit_first();
      la_redraw_view();
    }

    tp_i2c_read_status();
  }
}

LA_NOINLINE static void la_zoom_step(int32 step)
{
  uint32 centre = la_first + (la_shown() / 2);
  int32  z = la_zoom + step;

  if((z < -3) || (z > 16))
    return;

  la_zoom = z;
  la_first = (centre > (la_shown() / 2)) ? (centre - (la_shown() / 2)) : 0;
  la_limit_first();
}

//Which top button (0xFF none)
static uint32 la_button_at(uint32 x, uint32 y)
{
  uint32 i;

  if(y > (LA_BTN_Y + LA_BTN_H + 4))
    return(0xFF);

  for(i = 0; i < LA_BUTTONS; i++)
  {
    if((x >= la_btn_x[i]) && (x <= (la_btn_x[i] + la_btn_w[i])))
      return(i);
  }

  return(0xFF);
}

//----------------------------------------------------------------------------------------------------------------------------------
//The page

void la_page(void)
{
  uint32 was_host = usb_host_active();
  uint32 b, x, redraw;

  la_buf_setup();

  //v1.01j0: the log of this page into \logic_log\logic_log_NNN.txt (a new file; usb_host_start starts one too)
  glog_set_target("\\logic_log", "logic_log_");

  if(was_host)
    glog_session_start();

  la_cap_buf   = la_buf;
  la_cap_quiet = 0;
  la_last_bpms = 0;

  //Host mode (when the generator does not have it on already)
  if(!was_host)
    usb_host_start(115200, "8N1");

  glog_begin();
  glog_s("Logic analyzer page, buffer ");
  glog_hex((uint32)la_buf, 8);
  glog_s(" ");
  glog_dec(la_buf_size / 1024);
  glog_s(" KB");
  glog_end();

  //The analyzer may be enumerated already: check it again
  la_enum_seen = 0xFFFFFFFF;
  la_dev       = 0;
  la_fw_wait   = 0;

  if(!la_result[0])
    la_set_result("Connect an FX2 analyzer (OTG Y cable with 5 V)", 0x00A0A0A0);

  la_log_seq = glog_get_seq();
  la_draw_all();

  while(1)
  {
    usb_host_poll();
    glog_tick();

    redraw = la_device_poll();

    //v1.01j0: Inputs view: a short capture every 200 ms
    if((la_view == LA_VIEW_INPUTS) && ((timer0_get_ticks() - la_inp_tick) >= 200))
    {
      la_inp_tick = timer0_get_ticks();
      la_inputs_capture();
      display_set_screen_buffer(displaybuffertmp);
      la_draw_inputs();
      la_show(0, LA_AREA_Y, 800, LA_AREA_H + 1);
    }

    if(redraw)
      la_draw_all();
    else if((la_view == LA_VIEW_LOG) && (glog_get_seq() != la_log_seq))     //v1.01j0 (was !la_view)
    {
      la_log_seq = glog_get_seq();
      display_set_screen_buffer(displaybuffertmp);
      la_draw_log();
      la_show(0, LA_AREA_Y, 800, LA_AREA_H + 1);
    }

    tp_i2c_read_status();

    if(!havetouch)
      continue;

    x = xtouch;
    b = la_button_at(xtouch, ytouch);

    if(b != 0xFF)
    {
      //Pressed look until released
      display_set_screen_buffer(displaybuffertmp);
      la_draw_buttons(b);
      la_show(0, 0, 800, 42);
      tp_i2c_wait_for_touch_release();

      if(b == LA_B_CLOSE)
        break;

      switch(b)
      {
        case LA_B_FW:
          if(la_dev)
          {
            la_uploads = 1;
            la_busy("Loading the firmware ...");

            if(la_upload_fw())
            {
              la_fw_ok = 0;
              la_fw_wait = timer0_get_ticks();
              la_set_result("Firmware loaded, waiting for the FX2 ...", YELLOW_COLOR);
            }
          }
          else
            la_set_result("No FX2 analyzer connected", RED_COLOR);
          break;

        case LA_B_RATE:
          //Left half lower, right half higher
          if(x < (la_btn_x[b] + (la_btn_w[b] / 2)))
            la_rate_i = la_rate_i ? (la_rate_i - 1) : 0;
          else if((la_rate_i + 1) < LA_RATES)
            la_rate_i++;

          if(la_wide && (la_rate_i > LA_RATE_12M))
            la_rate_i = LA_RATE_12M;
          break;

        case LA_B_SIZE:
          if(x < (la_btn_x[b] + (la_btn_w[b] / 2)))
            la_size_i = la_size_i ? (la_size_i - 1) : 0;
          else if(((la_size_i + 1) < LA_SIZES) && (la_sizes[la_size_i + 1] <= la_buf_size))
            la_size_i++;
          break;

        case LA_B_CH:
          if(la_dev && la_dev->wide)
          {
            la_wide ^= 1;

            if(la_wide && (la_rate_i > LA_RATE_12M))
              la_rate_i = LA_RATE_12M;
          }
          break;

        case LA_B_CAPTURE:
          la_do_capture();
          break;

        case LA_B_SPEED:
          la_do_speed_test();
          break;

        case LA_B_VIEW:
#if 0 //v1.01j0: from Inputs to the traces
          la_view ^= 1;
#endif
          la_view = (la_view == LA_VIEW_TRACES) ? LA_VIEW_LOG : LA_VIEW_TRACES;
          break;

        //v1.01j0: live state of the inputs (again = back to the log)
        case LA_B_INPUTS:
          la_view = (la_view == LA_VIEW_INPUTS) ? LA_VIEW_LOG : LA_VIEW_INPUTS;
          la_inp_tick = 0;
          break;
      }

      la_log_seq = glog_get_seq();
      la_draw_all();
      continue;
    }

    //Scroll box
    if((ytouch >= (LA_BAR_Y - 4)) && (xtouch <= (LA_BAR_X + LA_BAR_W)))
    {
      la_bar_drag();
      continue;
    }

    //Zoom
    if(ytouch >= (LA_ZOOM_Y - 4))
    {
      if((xtouch >= LA_ZOUT_X) && (xtouch < (LA_ZOUT_X + LA_ZOOM_W + 3)))
        la_zoom_step(1);
      else if(xtouch >= LA_ZIN_X)
        la_zoom_step(-1);

      if((la_view == LA_VIEW_TRACES))     //v1.01j0 (was la_view)
        la_redraw_view();

      tp_i2c_wait_for_touch_release();
      continue;
    }

    //Traces
    if((ytouch >= LA_AREA_Y) && (ytouch < (LA_AREA_Y + LA_AREA_H)))
    {
      la_trace_drag();
      continue;
    }

    tp_i2c_wait_for_touch_release();
  }

  glog_line("Logic analyzer page closed");
  glog_flush();

  //Back to device mode when the page switched the host on
  if(!was_host)
    usb_host_stop();

  //v1.01j0: the generator log again in \gen_log\ (a new file when the host stays on)
  glog_set_target("\\gen_log", "gen_log_");

  if(was_host)
    glog_session_start();

  if(la_view == LA_VIEW_INPUTS)
    la_view = LA_VIEW_LOG;

  la_dev       = 0;
  la_fw_ok     = 0;
  la_enum_seen = 0xFFFFFFFF;

  display_set_screen_buffer((uint16 *)maindisplaybuffer);
}
#endif
